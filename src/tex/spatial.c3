<*
 Multi-threaded, UV-continuity-guarded 2D spatial filter passes for kiln's material node graph.

 Evaluates compiled `TexProgram.spatial_passes` (`blur`, `sharpen`, `height_curv`, `height_ao`,
 `bevel_map`, `dir_blur`, `edge_detect`, `dilate`, `erode`, `buffer`) in topological order ahead
 of PBR surface synthesis. Separable passes, directional blur, Scharr edge detection, 16-direction
 HBAO, and bevel ray marches wrap toroidally in `tile_mode` and stop immediately at UV island
 seams, normal creases, and invalid gutters in mesh UV mode. Output is bit-identical across any
 worker thread count.
*>
module kiln::tex;

import std::math;
import std::math::vector;
import std::thread;
import kiln::kmath;

<* Owning collection of synthesized 2D spatial pass float buffers backing `EvalCtx.spatial_bufs`. *>
struct SpatialBuffers
{
	<* Owner allocator for `buffers` and every pass slice. *>
	Allocator allocator;
	<* Synthesized `[pass_count][width * height]` float buffers in topological pass order. *>
	float[][] buffers;
}

<*
 Release every spatial pass buffer owned by `self`.

 @param [&inout] self : "Spatial buffer collection to free"
*>
fn void SpatialBuffers.free(&self)
{
	if (self.allocator == null) return;
	foreach (buf : self.buffers)
	{
		if (buf.len > 0) alloc::free(self.allocator, buf);
	}
	if (self.buffers.len > 0) alloc::free(self.allocator, self.buffers);
	*self = {};
}

enum SpatialJobKind : char @local
{
	EVAL_INPUT,
	GAUSS_H,
	GAUSS_V,
	COMBINE_SHARPEN,
	COMBINE_CURV,
	HBAO_MARCH,
	BEVEL_MARCH,
	DIR_BLUR,
	EDGE_DETECT,
	DILATE_H,
	DILATE_V,
	ERODE_H,
	ERODE_V,
}

struct SpatialWorkerJob @local
{
	BakedMaps* maps;
	TexProgram* prog;
	SpatialJobKind kind;
	sz pass_idx;
	float[][] prior_bufs;
	float[] src_a;
	float[] src_b;
	float[] dst;
	float[] weights;
	int r_px;
	float strength;
	float dir_x;
	float dir_y;
	float threshold;
	float max_step_sq;
	uint y_start;
	uint y_end;
	bool filter_mat;
	uint mat_id;
}

struct SpatialDispatch @local
{
	SpatialWorkerJob[] jobs;
	Thread[] threads;
	bool[] started;
}

struct BevelDir @local
{
	float dx;
	float dy;
}

// 16 evenly-spaced 22.5-degree directions scaled so max(|dx|, |dy|) == 1, guaranteeing
// 8-connected single-texel steps that can never jump over a 1px UV seam or mortar line.
const float BEVEL_TAN_22_5 @local = 0.41421356237309504f; // tan(pi / 8) = sqrt(2) - 1

const BevelDir[16] BEVEL_DIRS @local = {
	{  1.0f,            0.0f },
	{  1.0f,            BEVEL_TAN_22_5 },
	{  1.0f,            1.0f },
	{  BEVEL_TAN_22_5,  1.0f },
	{  0.0f,            1.0f },
	{ -BEVEL_TAN_22_5,  1.0f },
	{ -1.0f,            1.0f },
	{ -1.0f,            BEVEL_TAN_22_5 },
	{ -1.0f,            0.0f },
	{ -1.0f,           -BEVEL_TAN_22_5 },
	{ -1.0f,           -1.0f },
	{ -BEVEL_TAN_22_5, -1.0f },
	{  0.0f,           -1.0f },
	{  BEVEL_TAN_22_5, -1.0f },
	{  1.0f,           -1.0f },
	{  1.0f,           -BEVEL_TAN_22_5 },
};

fn bool spatial_texel_active(SpatialWorkerJob* job, sz idx) @local @inline
{
	BakedMaps* maps = job.maps;
	if (!maps.valid[idx]) return false;
	if (job.filter_mat && idx < maps.mat_id.len && maps.mat_id[idx] != job.mat_id) return false;
	return true;
}

fn bool spatial_step_continuous(
	SpatialWorkerJob* job,
	sz prev_idx,
	sz curr_idx,
	float max_step_sq) @local @inline
{
	if (!spatial_texel_active(job, curr_idx)) return false;
	BakedMaps* maps = job.maps;
	Vec3f dp = maps.position[curr_idx] - maps.position[prev_idx];
	if (dp.dot(dp) > max_step_sq) return false;
	Vec3f n_prev = kmath::vec3f_safe_norm(maps.normal[prev_idx]);
	Vec3f n_curr = kmath::vec3f_safe_norm(maps.normal[curr_idx]);
	return n_curr.dot(n_prev) > 0.35f;
}

fn void eval_spatial_input_range(SpatialWorkerJob* job) @local
{
	BakedMaps* maps = job.maps;
	TexProgram* prog = job.prog;
	uint w = maps.width;
	uint h = maps.height;
	sz count = (sz)w * (sz)h;
	float inv_w = 1.0f / (float)w;
	float inv_h = 1.0f / (float)h;
	float[] dst = job.dst;

	for (uint y = job.y_start; y < job.y_end; y++)
	{
		float v = ((float)y + 0.5f) * inv_h;
		sz row = (sz)y * (sz)w;
		for (uint x = 0; x < w; x++)
		{
			sz idx = row + (sz)x;
			if (!spatial_texel_active(job, idx))
			{
				dst[idx] = 0.0f;
				continue;
			}

			Vec3f n = kmath::vec3f_safe_norm(maps.normal[idx]);
			if (n.dot(n) < 0.5f) n = { 0.0f, 1.0f, 0.0f };

			EvalCtx ctx = build_eval_ctx(maps, idx, count, ((float)x + 0.5f) * inv_w, v, n, job.prior_bufs);
			float val = prog.eval_spatial_input(job.pass_idx, &ctx);
			dst[idx] = math::is_finite(val) ? val : 0.0f;
		}
	}
}

fn void gauss_h_range(SpatialWorkerJob* job) @local
{
	BakedMaps* maps = job.maps;
	uint w = maps.width;
	bool tile_mode = maps.tile_mode;
	float[] src = job.src_a;
	float[] dst = job.dst;
	float[] weights = job.weights;
	int r_px = job.r_px;
	float max_step_sq = job.max_step_sq;

	for (uint y = job.y_start; y < job.y_end; y++)
	{
		sz row = (sz)y * (sz)w;
		for (uint x = 0; x < w; x++)
		{
			sz idx = row + (sz)x;
			if (!tile_mode && !spatial_texel_active(job, idx))
			{
				dst[idx] = 0.0f;
				continue;
			}

			float sum = src[idx];
			float wsum = 1.0f;

			if (tile_mode)
			{
				for (int step = 1; step <= r_px; step++)
				{
					int nxl = kmath::wrap_period_i((int)x - step, (int)w);
					int nxr = kmath::wrap_period_i((int)x + step, (int)w);
					float wt = weights[step];
					sum += (src[row + (sz)nxl] + src[row + (sz)nxr]) * wt;
					wsum += wt * 2.0f;
				}
			}
			else
			{
				sz prev = idx;
				for (int step = 1; step <= r_px; step++)
				{
					int nx = (int)x - step;
					if (nx < 0) break;
					sz curr = row + (sz)nx;
					if (!spatial_step_continuous(job, prev, curr, max_step_sq)) break;
					float wt = weights[step];
					sum += src[curr] * wt;
					wsum += wt;
					prev = curr;
				}

				prev = idx;
				for (int step = 1; step <= r_px; step++)
				{
					int nx = (int)x + step;
					if (nx >= (int)w) break;
					sz curr = row + (sz)nx;
					if (!spatial_step_continuous(job, prev, curr, max_step_sq)) break;
					float wt = weights[step];
					sum += src[curr] * wt;
					wsum += wt;
					prev = curr;
				}
			}

			dst[idx] = sum / wsum;
		}
	}
}

fn void gauss_v_range(SpatialWorkerJob* job) @local
{
	BakedMaps* maps = job.maps;
	uint w = maps.width;
	uint h = maps.height;
	bool tile_mode = maps.tile_mode;
	float[] src = job.src_a;
	float[] dst = job.dst;
	float[] weights = job.weights;
	int r_px = job.r_px;
	float max_step_sq = job.max_step_sq;

	for (uint y = job.y_start; y < job.y_end; y++)
	{
		sz row = (sz)y * (sz)w;
		for (uint x = 0; x < w; x++)
		{
			sz idx = row + (sz)x;
			if (!tile_mode && !spatial_texel_active(job, idx))
			{
				dst[idx] = 0.0f;
				continue;
			}

			float sum = src[idx];
			float wsum = 1.0f;

			if (tile_mode)
			{
				for (int step = 1; step <= r_px; step++)
				{
					int nyu = kmath::wrap_period_i((int)y - step, (int)h);
					int nyd = kmath::wrap_period_i((int)y + step, (int)h);
					float wt = weights[step];
					sum += (src[(sz)nyu * (sz)w + (sz)x] + src[(sz)nyd * (sz)w + (sz)x]) * wt;
					wsum += wt * 2.0f;
				}
			}
			else
			{
				sz prev = idx;
				for (int step = 1; step <= r_px; step++)
				{
					int ny = (int)y - step;
					if (ny < 0) break;
					sz curr = (sz)ny * (sz)w + (sz)x;
					if (!spatial_step_continuous(job, prev, curr, max_step_sq)) break;
					float wt = weights[step];
					sum += src[curr] * wt;
					wsum += wt;
					prev = curr;
				}

				prev = idx;
				for (int step = 1; step <= r_px; step++)
				{
					int ny = (int)y + step;
					if (ny >= (int)h) break;
					sz curr = (sz)ny * (sz)w + (sz)x;
					if (!spatial_step_continuous(job, prev, curr, max_step_sq)) break;
					float wt = weights[step];
					sum += src[curr] * wt;
					wsum += wt;
					prev = curr;
				}
			}

			dst[idx] = sum / wsum;
		}
	}
}

fn void combine_sharpen_range(SpatialWorkerJob* job) @local
{
	BakedMaps* maps = job.maps;
	uint w = maps.width;
	float[] raw = job.src_a;
	float[] blurred = job.src_b;
	float[] dst = job.dst;
	float strength = job.strength;

	for (uint y = job.y_start; y < job.y_end; y++)
	{
		sz row = (sz)y * (sz)w;
		for (uint x = 0; x < w; x++)
		{
			sz idx = row + (sz)x;
			if (!spatial_texel_active(job, idx))
			{
				dst[idx] = 0.0f;
				continue;
			}
			float r = raw[idx];
			dst[idx] = math::clamp(r + (r - blurred[idx]) * strength, 0.0f, 1.0f);
		}
	}
}

fn void combine_curv_range(SpatialWorkerJob* job) @local
{
	BakedMaps* maps = job.maps;
	uint w = maps.width;
	float[] fine = job.src_a;
	float[] broad = job.src_b;
	float[] dst = job.dst;
	float gain = job.strength * 4.5f;

	for (uint y = job.y_start; y < job.y_end; y++)
	{
		sz row = (sz)y * (sz)w;
		for (uint x = 0; x < w; x++)
		{
			sz idx = row + (sz)x;
			if (!spatial_texel_active(job, idx))
			{
				dst[idx] = 0.0f;
				continue;
			}
			dst[idx] = math::clamp((fine[idx] - broad[idx]) * gain, -1.0f, 1.0f);
		}
	}
}

fn void hbao_march_range(SpatialWorkerJob* job) @local
{
	BakedMaps* maps = job.maps;
	uint w = maps.width;
	uint h = maps.height;
	bool tile_mode = maps.tile_mode;
	float[] src = job.src_a;
	float[] dst = job.dst;
	int r_px = job.r_px;
	float strength = job.strength;
	float max_step_sq = job.max_step_sq;
	// Scale height slope with `r_px` so horizon angles stay resolution-independent.
	float height_scale = math::max(1.0f, 0.35f * (float)r_px);
	float inv_r_plus1 = 1.0f / (float)(r_px + 1);

	for (uint y = job.y_start; y < job.y_end; y++)
	{
		sz row = (sz)y * (sz)w;
		for (uint x = 0; x < w; x++)
		{
			sz idx = row + (sz)x;
			if (!tile_mode && !spatial_texel_active(job, idx))
			{
				dst[idx] = 0.0f;
				continue;
			}

			float h0 = src[idx];
			float sum_occ = 0.0f;

			foreach (dir : BEVEL_DIRS)
			{
				sz prev_idx = idx;
				float max_sin_h = 0.0f;
				float dir_occ = 0.0f;

				for (int step = 1; step <= r_px; step++)
				{
					int dx = (int)math::round(dir.dx * (float)step);
					int dy = (int)math::round(dir.dy * (float)step);
					int nx = (int)x + dx;
					int ny = (int)y + dy;
					sz curr_idx;
					if (tile_mode)
					{
						nx = kmath::wrap_period_i(nx, (int)w);
						ny = kmath::wrap_period_i(ny, (int)h);
						curr_idx = (sz)ny * (sz)w + (sz)nx;
					}
					else
					{
						if (nx < 0 || nx >= (int)w || ny < 0 || ny >= (int)h) break;
						curr_idx = (sz)ny * (sz)w + (sz)nx;
						if (!spatial_step_continuous(job, prev_idx, curr_idx, max_step_sq)) break;
					}
					prev_idx = curr_idx;

					float dh = src[curr_idx] - h0;
					if (dh > 0.0f)
					{
						float dist_px = math::sqrt((float)(dx * dx + dy * dy));
						float slope = (dh * height_scale) / dist_px;
						float sin_h = slope / math::sqrt(1.0f + slope * slope);
						if (sin_h > max_sin_h)
						{
							float t = (float)step * inv_r_plus1;
							float falloff = 1.0f - t * t;
							dir_occ += (sin_h - max_sin_h) * falloff;
							max_sin_h = sin_h;
						}
					}
				}

				sum_occ += dir_occ;
			}

			float avg_occ = sum_occ * (1.0f / 16.0f);
			dst[idx] = math::clamp(1.0f - avg_occ * strength * 1.35f, 0.0f, 1.0f);
		}
	}
}

fn void bevel_march_range(SpatialWorkerJob* job) @local
{
	BakedMaps* maps = job.maps;
	uint w = maps.width;
	uint h = maps.height;
	bool tile_mode = maps.tile_mode;
	float[] raw = job.src_a;
	float[] dst = job.dst;
	int r_px = job.r_px;
	float max_step_sq = job.max_step_sq;
	float max_r = (float)r_px;

	for (uint y = job.y_start; y < job.y_end; y++)
	{
		sz row = (sz)y * (sz)w;
		for (uint x = 0; x < w; x++)
		{
			sz idx = row + (sz)x;
			if (!tile_mode && !spatial_texel_active(job, idx))
			{
				dst[idx] = 0.0f;
				continue;
			}

			float center_v = raw[idx];
			if (center_v <= 0.5f)
			{
				dst[idx] = 0.0f;
				continue;
			}

			float min_d = max_r;
			foreach (dir : BEVEL_DIRS)
			{
				sz prev_idx = idx;
				float prev_v = center_v;
				float prev_d = 0.0f;

				for (int step = 1; step <= r_px && prev_d < min_d; step++)
				{
					int dx = (int)math::round(dir.dx * (float)step);
					int dy = (int)math::round(dir.dy * (float)step);
					int nx = (int)x + dx;
					int ny = (int)y + dy;
					sz curr_idx;
					if (tile_mode)
					{
						nx = kmath::wrap_period_i(nx, (int)w);
						ny = kmath::wrap_period_i(ny, (int)h);
						curr_idx = (sz)ny * (sz)w + (sz)nx;
					}
					else
					{
						if (nx < 0 || nx >= (int)w || ny < 0 || ny >= (int)h) break;
						curr_idx = (sz)ny * (sz)w + (sz)nx;
						if (!spatial_step_continuous(job, prev_idx, curr_idx, max_step_sq)) break;
					}

					float curr_d = math::sqrt((float)(dx * dx + dy * dy));
					float curr_v = raw[curr_idx];
					if (curr_v <= 0.5f)
					{
						float frac = math::clamp((prev_v - 0.5f) / math::max(1e-5f, prev_v - curr_v), 0.0f, 1.0f);
						float cross_d = prev_d + frac * (curr_d - prev_d);
						if (cross_d < min_d) min_d = cross_d;
						break;
					}

					prev_idx = curr_idx;
					prev_v = curr_v;
					prev_d = curr_d;
				}
			}

			dst[idx] = math::clamp(kmath::smoothstep_f(0.0f, max_r, min_d), 0.0f, 1.0f);
		}
	}
}

fn float sample_tile_bilinear_offset(
	float[] src,
	uint w,
	uint h,
	uint x,
	uint y,
	int ox_i,
	int oy_i,
	float tx,
	float ty) @local @inline
{
	int iw = (int)w;
	int ih = (int)h;
	int ix0 = kmath::wrap_period_i((int)x + ox_i, iw);
	int iy0 = kmath::wrap_period_i((int)y + oy_i, ih);
	int ix1 = kmath::wrap_period_i((int)x + ox_i + 1, iw);
	int iy1 = kmath::wrap_period_i((int)y + oy_i + 1, ih);

	sz r0 = (sz)iy0 * (sz)w;
	sz r1 = (sz)iy1 * (sz)w;
	float v00 = src[r0 + (sz)ix0];
	float v10 = src[r0 + (sz)ix1];
	float v01 = src[r1 + (sz)ix0];
	float v11 = src[r1 + (sz)ix1];
	float top = v00 + (v10 - v00) * tx;
	float bot = v01 + (v11 - v01) * tx;
	return top + (bot - top) * ty;
}

fn void dir_blur_range(SpatialWorkerJob* job) @local
{
	BakedMaps* maps = job.maps;
	uint w = maps.width;
	uint h = maps.height;
	bool tile_mode = maps.tile_mode;
	float[] src = job.src_a;
	float[] dst = job.dst;
	float[] weights = job.weights;
	int r_px = job.r_px;
	float ux = job.dir_x;
	float uy = job.dir_y;
	float max_step_sq = job.max_step_sq;

	// Split fractional offsets once per step so bilinear weights stay shift-invariant in `tile_mode`.
	int[65] ox_p;
	int[65] oy_p;
	float[65] tx_p;
	float[65] ty_p;
	int[65] ox_m;
	int[65] oy_m;
	float[65] tx_m;
	float[65] ty_m;
	int[65] dx_uv;
	int[65] dy_uv;

	if (tile_mode)
	{
		for (int step = 1; step <= r_px; step++)
		{
			float fp_x = (float)step * ux;
			float fp_y = (float)step * uy;
			ox_p[step] = (int)math::floor(fp_x);
			oy_p[step] = (int)math::floor(fp_y);
			tx_p[step] = fp_x - (float)ox_p[step];
			ty_p[step] = fp_y - (float)oy_p[step];

			float fm_x = -fp_x;
			float fm_y = -fp_y;
			ox_m[step] = (int)math::floor(fm_x);
			oy_m[step] = (int)math::floor(fm_y);
			tx_m[step] = fm_x - (float)ox_m[step];
			ty_m[step] = fm_y - (float)oy_m[step];
		}
	}
	else
	{
		for (int step = 1; step <= r_px; step++)
		{
			dx_uv[step] = (int)math::round(ux * (float)step);
			dy_uv[step] = (int)math::round(uy * (float)step);
		}
	}

	for (uint y = job.y_start; y < job.y_end; y++)
	{
		sz row = (sz)y * (sz)w;
		for (uint x = 0; x < w; x++)
		{
			sz idx = row + (sz)x;
			if (!tile_mode && !spatial_texel_active(job, idx))
			{
				dst[idx] = 0.0f;
				continue;
			}

			float sum = src[idx];
			float wsum = 1.0f;

			if (tile_mode)
			{
				for (int step = 1; step <= r_px; step++)
				{
					float wt = weights[step];
					float sp = sample_tile_bilinear_offset(src, w, h, x, y, ox_p[step], oy_p[step], tx_p[step], ty_p[step]);
					float sm = sample_tile_bilinear_offset(src, w, h, x, y, ox_m[step], oy_m[step], tx_m[step], ty_m[step]);
					sum += (sp + sm) * wt;
					wsum += wt * 2.0f;
				}
			}
			else
			{
				sz prev = idx;
				for (int step = 1; step <= r_px; step++)
				{
					int nx = (int)x + dx_uv[step];
					int ny = (int)y + dy_uv[step];
					if (nx < 0 || nx >= (int)w || ny < 0 || ny >= (int)h) break;
					sz curr = (sz)ny * (sz)w + (sz)nx;
					if (curr != prev && !spatial_step_continuous(job, prev, curr, max_step_sq)) break;
					float wt = weights[step];
					sum += src[curr] * wt;
					wsum += wt;
					prev = curr;
				}

				prev = idx;
				for (int step = 1; step <= r_px; step++)
				{
					int nx = (int)x - dx_uv[step];
					int ny = (int)y - dy_uv[step];
					if (nx < 0 || nx >= (int)w || ny < 0 || ny >= (int)h) break;
					sz curr = (sz)ny * (sz)w + (sz)nx;
					if (curr != prev && !spatial_step_continuous(job, prev, curr, max_step_sq)) break;
					float wt = weights[step];
					sum += src[curr] * wt;
					wsum += wt;
					prev = curr;
				}
			}

			dst[idx] = sum / wsum;
		}
	}
}

fn float sample_edge_neighbor(
	SpatialWorkerJob* job,
	float[] src,
	uint x,
	uint y,
	int sx,
	int sy,
	int stride,
	float h0,
	float max_step_sq) @local @inline
{
	BakedMaps* maps = job.maps;
	uint w = maps.width;
	uint h = maps.height;
	sz prev = (sz)y * (sz)w + (sz)x;
	for (int s = 1; s <= stride; s++)
	{
		int nx = (int)x + sx * s;
		int ny = (int)y + sy * s;
		if (nx < 0 || nx >= (int)w || ny < 0 || ny >= (int)h) return h0;
		sz curr = (sz)ny * (sz)w + (sz)nx;
		if (!spatial_step_continuous(job, prev, curr, max_step_sq)) return h0;
		prev = curr;
	}
	return src[prev];
}

fn void edge_detect_range(SpatialWorkerJob* job) @local
{
	BakedMaps* maps = job.maps;
	uint w = maps.width;
	uint h = maps.height;
	bool tile_mode = maps.tile_mode;
	float[] src = job.src_a;
	float[] dst = job.dst;
	int stride = math::clamp(job.r_px, 1, 8);
	float thresh = math::clamp(job.threshold, 0.005f, 1.0f);
	float thresh_lo = thresh * 0.35f;
	float strength = job.strength;
	float max_step_sq = job.max_step_sq;

	for (uint y = job.y_start; y < job.y_end; y++)
	{
		sz row = (sz)y * (sz)w;
		for (uint x = 0; x < w; x++)
		{
			sz idx = row + (sz)x;
			if (!tile_mode && !spatial_texel_active(job, idx))
			{
				dst[idx] = 0.0f;
				continue;
			}

			float tl;
			float t;
			float tr;
			float l;
			float r;
			float bl;
			float b;
			float br;
			if (tile_mode)
			{
				int iw = (int)w;
				int ih = (int)h;
				int xl = kmath::wrap_period_i((int)x - stride, iw);
				int xr = kmath::wrap_period_i((int)x + stride, iw);
				int yu = kmath::wrap_period_i((int)y - stride, ih);
				int yd = kmath::wrap_period_i((int)y + stride, ih);
				sz ru = (sz)yu * (sz)w;
				sz rd = (sz)yd * (sz)w;
				tl = src[ru + (sz)xl];
				t  = src[ru + (sz)x];
				tr = src[ru + (sz)xr];
				l  = src[row + (sz)xl];
				r  = src[row + (sz)xr];
				bl = src[rd + (sz)xl];
				b  = src[rd + (sz)x];
				br = src[rd + (sz)xr];
			}
			else
			{
				float h0 = src[idx];
				tl = sample_edge_neighbor(job, src, x, y, -1, -1, stride, h0, max_step_sq);
				t  = sample_edge_neighbor(job, src, x, y,  0, -1, stride, h0, max_step_sq);
				tr = sample_edge_neighbor(job, src, x, y,  1, -1, stride, h0, max_step_sq);
				l  = sample_edge_neighbor(job, src, x, y, -1,  0, stride, h0, max_step_sq);
				r  = sample_edge_neighbor(job, src, x, y,  1,  0, stride, h0, max_step_sq);
				bl = sample_edge_neighbor(job, src, x, y, -1,  1, stride, h0, max_step_sq);
				b  = sample_edge_neighbor(job, src, x, y,  0,  1, stride, h0, max_step_sq);
				br = sample_edge_neighbor(job, src, x, y,  1,  1, stride, h0, max_step_sq);
			}

			float gx = (3.0f * (tr + br) + 10.0f * r - 3.0f * (tl + bl) - 10.0f * l) * (1.0f / 32.0f);
			float gy = (3.0f * (bl + br) + 10.0f * b - 3.0f * (tl + tr) - 10.0f * t) * (1.0f / 32.0f);
			float mag = math::sqrt(gx * gx + gy * gy);
			dst[idx] = math::clamp(kmath::smoothstep_f(thresh_lo, thresh, mag) * strength, 0.0f, 1.0f);
		}
	}
}

fn void morph_h_range(SpatialWorkerJob* job, bool is_erode) @local
{
	BakedMaps* maps = job.maps;
	uint w = maps.width;
	bool tile_mode = maps.tile_mode;
	float[] src = job.src_a;
	float[] dst = job.dst;
	int r_px = job.r_px;
	float max_step_sq = job.max_step_sq;

	for (uint y = job.y_start; y < job.y_end; y++)
	{
		sz row = (sz)y * (sz)w;
		for (uint x = 0; x < w; x++)
		{
			sz idx = row + (sz)x;
			if (!tile_mode && !spatial_texel_active(job, idx))
			{
				dst[idx] = 0.0f;
				continue;
			}

			float acc = src[idx];
			if (tile_mode)
			{
				for (int step = 1; step <= r_px; step++)
				{
					int nxl = kmath::wrap_period_i((int)x - step, (int)w);
					int nxr = kmath::wrap_period_i((int)x + step, (int)w);
					float vl = src[row + (sz)nxl];
					float vr = src[row + (sz)nxr];
					if (is_erode)
					{
						acc = math::min(acc, math::min(vl, vr));
					}
					else
					{
						acc = math::max(acc, math::max(vl, vr));
					}
				}
			}
			else
			{
				sz prev = idx;
				for (int step = 1; step <= r_px; step++)
				{
					int nx = (int)x - step;
					if (nx < 0) break;
					sz curr = row + (sz)nx;
					if (!spatial_step_continuous(job, prev, curr, max_step_sq)) break;
					float v = src[curr];
					acc = is_erode ? math::min(acc, v) : math::max(acc, v);
					prev = curr;
				}

				prev = idx;
				for (int step = 1; step <= r_px; step++)
				{
					int nx = (int)x + step;
					if (nx >= (int)w) break;
					sz curr = row + (sz)nx;
					if (!spatial_step_continuous(job, prev, curr, max_step_sq)) break;
					float v = src[curr];
					acc = is_erode ? math::min(acc, v) : math::max(acc, v);
					prev = curr;
				}
			}

			dst[idx] = acc;
		}
	}
}

fn void morph_v_range(SpatialWorkerJob* job, bool is_erode) @local
{
	BakedMaps* maps = job.maps;
	uint w = maps.width;
	uint h = maps.height;
	bool tile_mode = maps.tile_mode;
	float[] src = job.src_a;
	float[] dst = job.dst;
	int r_px = job.r_px;
	float max_step_sq = job.max_step_sq;

	for (uint y = job.y_start; y < job.y_end; y++)
	{
		sz row = (sz)y * (sz)w;
		for (uint x = 0; x < w; x++)
		{
			sz idx = row + (sz)x;
			if (!tile_mode && !spatial_texel_active(job, idx))
			{
				dst[idx] = 0.0f;
				continue;
			}

			float acc = src[idx];
			if (tile_mode)
			{
				for (int step = 1; step <= r_px; step++)
				{
					int nyu = kmath::wrap_period_i((int)y - step, (int)h);
					int nyd = kmath::wrap_period_i((int)y + step, (int)h);
					float vu = src[(sz)nyu * (sz)w + (sz)x];
					float vd = src[(sz)nyd * (sz)w + (sz)x];
					if (is_erode)
					{
						acc = math::min(acc, math::min(vu, vd));
					}
					else
					{
						acc = math::max(acc, math::max(vu, vd));
					}
				}
			}
			else
			{
				sz prev = idx;
				for (int step = 1; step <= r_px; step++)
				{
					int ny = (int)y - step;
					if (ny < 0) break;
					sz curr = (sz)ny * (sz)w + (sz)x;
					if (!spatial_step_continuous(job, prev, curr, max_step_sq)) break;
					float v = src[curr];
					acc = is_erode ? math::min(acc, v) : math::max(acc, v);
					prev = curr;
				}

				prev = idx;
				for (int step = 1; step <= r_px; step++)
				{
					int ny = (int)y + step;
					if (ny >= (int)h) break;
					sz curr = (sz)ny * (sz)w + (sz)x;
					if (!spatial_step_continuous(job, prev, curr, max_step_sq)) break;
					float v = src[curr];
					acc = is_erode ? math::min(acc, v) : math::max(acc, v);
					prev = curr;
				}
			}

			dst[idx] = acc;
		}
	}
}

fn void run_spatial_job(SpatialWorkerJob* job) @local
{
	switch (job.kind)
	{
		case EVAL_INPUT:      eval_spatial_input_range(job);
		case GAUSS_H:         gauss_h_range(job);
		case GAUSS_V:         gauss_v_range(job);
		case COMBINE_SHARPEN: combine_sharpen_range(job);
		case COMBINE_CURV:    combine_curv_range(job);
		case HBAO_MARCH:      hbao_march_range(job);
		case BEVEL_MARCH:     bevel_march_range(job);
		case DIR_BLUR:        dir_blur_range(job);
		case EDGE_DETECT:     edge_detect_range(job);
		case DILATE_H:        morph_h_range(job, is_erode: false);
		case DILATE_V:        morph_v_range(job, is_erode: false);
		case ERODE_H:         morph_h_range(job, is_erode: true);
		case ERODE_V:         morph_v_range(job, is_erode: true);
	}
}

fn int spatial_worker_entry(void* raw) @local
{
	@pool_init(mem, 64 * 1024)
	{
		run_spatial_job((SpatialWorkerJob*)raw);
	};
	return 0;
}

fn void dispatch_spatial_jobs(SpatialDispatch* d) @local
{
	if (d.jobs.len <= 1)
	{
		if (d.jobs.len == 1) run_spatial_job(&d.jobs[0]);
		return;
	}

	sz spawned = d.jobs.len - 1;
	for (sz i = 0; i < spawned; i++) d.started[i] = false;

	for (sz i = 1; i < d.jobs.len; i++)
	{
		if (try d.threads[i - 1].create(&spatial_worker_entry, &d.jobs[i]))
		{
			d.started[i - 1] = true;
		}
		else
		{
			run_spatial_job(&d.jobs[i]);
		}
	}

	// Calling thread processes slice 0 while workers run slices 1..N-1.
	run_spatial_job(&d.jobs[0]);

	for (sz i = 0; i < spawned; i++)
	{
		if (d.started[i]) (void)d.threads[i].join();
	}
}

fn void fill_gaussian_weights(float[] weights, int r_px) @local
{
	float sigma = math::max(0.5f, (float)r_px * 0.45f);
	float inv_2s2 = 0.5f / (sigma * sigma);
	weights[0] = 1.0f;
	for (int i = 1; i <= r_px; i++)
	{
		weights[i] = (float)math::exp(-((float)(i * i)) * inv_2s2);
	}
}

fn void run_gaussian_blur(
	SpatialDispatch* d,
	float[] src,
	float[] tmp,
	float[] dst,
	int r_px,
	float max_step_sq) @local
{
	float[65] weights;
	fill_gaussian_weights(weights[..], r_px);
	float[] w_slice = weights[:(sz)r_px + 1];

	foreach (&j : d.jobs)
	{
		j.kind = GAUSS_H;
		j.src_a = src;
		j.dst = tmp;
		j.weights = w_slice;
		j.r_px = r_px;
		j.max_step_sq = max_step_sq;
	}
	dispatch_spatial_jobs(d);

	foreach (&j : d.jobs)
	{
		j.kind = GAUSS_V;
		j.src_a = tmp;
		j.dst = dst;
	}
	dispatch_spatial_jobs(d);
}

<*
 Evaluate every 2D UV-space spatial filter pass in `prog.spatial_passes` ahead of surface synthesis.

 Executes passes sequentially in topological order with deterministic scanline-striped
 multi-threading and UV-island continuity guards so neighboring charts never bleed. Returns an
 empty `SpatialBuffers` with zero allocations when `prog.spatial_passes` is empty.

 @param [&in] maps : "Baked 3D geometry maps"
 @param [&in] prog : "Compiled procedural PBR program"
 @param num_workers : "Worker thread count (`<= 1` runs inline on the calling thread)"
 @param texel_m : "Approximate world-space meters per texel (`> 0`)"
 @param [&inout] allocator : "Owner allocator for returned buffers and scratch storage"
 @param filter_mat : "When true, restrict evaluation and continuity to texels matching `mat_id`"
 @param mat_id : "Material slot filter when `filter_mat` is true"
 @require maps.width > 0 && maps.height > 0 : "Baked maps must have positive dimensions"
 @require maps.valid.len >= (sz)maps.width * (sz)maps.height : "Baked maps valid buffer incomplete"
 @require maps.position.len >= (sz)maps.width * (sz)maps.height : "Baked maps position buffer incomplete"
 @require maps.normal.len >= (sz)maps.width * (sz)maps.height : "Baked maps normal buffer incomplete"
 @require texel_m > 0.0f : "Texel world size must be positive"

 @return "Synthesized spatial pass buffers. Caller frees with `SpatialBuffers.free()`"
*>
fn SpatialBuffers eval_spatial_passes(
	BakedMaps* maps,
	TexProgram* prog,
	uint num_workers,
	float texel_m,
	Allocator allocator = mem,
	bool filter_mat = false,
	uint mat_id = 0)
{
	sz pass_count = prog.spatial_passes.len();
	if (pass_count == 0) return {};

	uint w = maps.width;
	uint h = maps.height;
	sz count = (sz)w * (sz)h;

	uint workers = num_workers < 1 ? 1u : num_workers;
	if (workers > h) workers = h;

	SpatialBuffers out = {
		.allocator = allocator,
		.buffers = alloc::new_array(allocator, float[], pass_count),
	};
	for (sz k = 0; k < pass_count; k++)
	{
		out.buffers[k] = alloc::new_array(allocator, float, count);
	}

	bool needs_scratch = false;
	for (sz k = 0; k < pass_count; k++)
	{
		if (prog.spatial_passes[k].op != CACHE)
		{
			needs_scratch = true;
			break;
		}
	}

	float[] raw_buf;
	float[] tmp_buf;
	if (needs_scratch)
	{
		raw_buf = alloc::new_array(allocator, float, count);
		tmp_buf = alloc::new_array(allocator, float, count);
	}
	defer if (raw_buf.len > 0) alloc::free(allocator, raw_buf);
	defer if (tmp_buf.len > 0) alloc::free(allocator, tmp_buf);
	float[] aux_buf;
	defer if (aux_buf.len > 0) alloc::free(allocator, aux_buf);

	SpatialWorkerJob[1] inline_job;
	SpatialWorkerJob[] jobs;
	Thread[] threads;
	bool[] started;
	if (workers > 1)
	{
		jobs = alloc::new_array(allocator, SpatialWorkerJob, (sz)workers);
		threads = alloc::new_array(allocator, Thread, (sz)(workers - 1));
		started = alloc::new_array(allocator, bool, (sz)(workers - 1));
	}
	else
	{
		jobs = inline_job[..];
	}
	defer if (workers > 1)
	{
		alloc::free(allocator, jobs);
		alloc::free(allocator, threads);
		alloc::free(allocator, started);
	}

	for (uint i = 0; i < workers; i++)
	{
		jobs[i] = {
			.maps = maps,
			.prog = prog,
			.y_start = (h * i) / workers,
			.y_end = (h * (i + 1)) / workers,
			.filter_mat = filter_mat,
			.mat_id = mat_id,
		};
	}

	SpatialDispatch disp = {
		.jobs = jobs,
		.threads = threads,
		.started = started,
	};

	float max_step_sq = math::max(1e-6f, (texel_m * 4.5f) * (texel_m * 4.5f));
	float max_dim = (float)math::max(w, h);

	for (sz k = 0; k < pass_count; k++)
	{
		TexSpatialPass pass = prog.spatial_passes[k];
		sz dst_slot = (sz)pass.out_slot < pass_count ? (sz)pass.out_slot : k;
		float[] out_buf = out.buffers[dst_slot];
		float[][] prior_bufs = k > 0 ? out.buffers[:k] : {};

		foreach (&j : jobs)
		{
			j.kind = EVAL_INPUT;
			j.pass_idx = k;
			j.prior_bufs = prior_bufs;
			j.dst = pass.op == CACHE ? out_buf : raw_buf;
		}
		dispatch_spatial_jobs(&disp);

		int r_px = math::clamp((int)math::round(pass.radius * max_dim / 512.0f), 1, 64);

		switch (pass.op)
		{
			case CACHE:
				break;

			case BLUR:
				run_gaussian_blur(&disp, raw_buf, tmp_buf, out_buf, r_px, max_step_sq);

			case SHARPEN:
				run_gaussian_blur(&disp, raw_buf, tmp_buf, out_buf, r_px, max_step_sq);
				foreach (&j : jobs)
				{
					j.kind = COMBINE_SHARPEN;
					j.src_a = raw_buf;
					j.src_b = out_buf;
					j.dst = out_buf;
					j.strength = pass.strength;
				}
				dispatch_spatial_jobs(&disp);

			case HEIGHT_CURV:
				run_gaussian_blur(&disp, raw_buf, tmp_buf, out_buf, r_px, max_step_sq);
				float[] fine_buf = raw_buf;
				if (r_px >= 3)
				{
					if (aux_buf.len == 0) aux_buf = alloc::new_array(allocator, float, count);
					int r_fine = math::max(1, r_px / 3);
					run_gaussian_blur(&disp, raw_buf, tmp_buf, aux_buf, r_fine, max_step_sq);
					fine_buf = aux_buf;
				}
				foreach (&j : jobs)
				{
					j.kind = COMBINE_CURV;
					j.src_a = fine_buf;
					j.src_b = out_buf;
					j.dst = out_buf;
					j.strength = pass.strength;
				}
				dispatch_spatial_jobs(&disp);

			case HEIGHT_AO:
				foreach (&j : jobs)
				{
					j.kind = HBAO_MARCH;
					j.src_a = raw_buf;
					j.dst = out_buf;
					j.r_px = r_px;
					j.strength = pass.strength;
					j.max_step_sq = max_step_sq;
				}
				dispatch_spatial_jobs(&disp);

			case BEVEL_MAP:
				foreach (&j : jobs)
				{
					j.kind = BEVEL_MARCH;
					j.src_a = raw_buf;
					j.dst = out_buf;
					j.r_px = r_px;
					j.max_step_sq = max_step_sq;
				}
				dispatch_spatial_jobs(&disp);

			case DIR_BLUR:
				float[65] dir_weights;
				fill_gaussian_weights(dir_weights[..], r_px);
				float[] dw_slice = dir_weights[:(sz)r_px + 1];
				float rad = (float)kmath::deg_to_rad((double)pass.angle);
				float ux = math::cos(rad);
				float uy = math::sin(rad);
				if (math::abs(ux) < 1e-6f) ux = 0.0f;
				if (math::abs(uy) < 1e-6f) uy = 0.0f;
				foreach (&j : jobs)
				{
					j.kind = DIR_BLUR;
					j.src_a = raw_buf;
					j.dst = out_buf;
					j.weights = dw_slice;
					j.r_px = r_px;
					j.dir_x = ux;
					j.dir_y = uy;
					j.max_step_sq = max_step_sq;
				}
				dispatch_spatial_jobs(&disp);

			case EDGE_DETECT:
				foreach (&j : jobs)
				{
					j.kind = EDGE_DETECT;
					j.src_a = raw_buf;
					j.dst = out_buf;
					j.r_px = r_px;
					j.strength = pass.strength;
					j.threshold = pass.threshold;
					j.max_step_sq = max_step_sq;
				}
				dispatch_spatial_jobs(&disp);

			case DILATE:
				foreach (&j : jobs)
				{
					j.kind = DILATE_H;
					j.src_a = raw_buf;
					j.dst = tmp_buf;
					j.r_px = r_px;
					j.max_step_sq = max_step_sq;
				}
				dispatch_spatial_jobs(&disp);
				foreach (&j : jobs)
				{
					j.kind = DILATE_V;
					j.src_a = tmp_buf;
					j.dst = out_buf;
				}
				dispatch_spatial_jobs(&disp);

			case ERODE:
				foreach (&j : jobs)
				{
					j.kind = ERODE_H;
					j.src_a = raw_buf;
					j.dst = tmp_buf;
					j.r_px = r_px;
					j.max_step_sq = max_step_sq;
				}
				dispatch_spatial_jobs(&disp);
				foreach (&j : jobs)
				{
					j.kind = ERODE_V;
					j.src_a = tmp_buf;
					j.dst = out_buf;
				}
				dispatch_spatial_jobs(&disp);
		}
	}

	return out;
}
