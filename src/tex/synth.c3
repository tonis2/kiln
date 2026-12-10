<*
 Multi-threaded CPU PBR texture synthesizer and PNG map writer.

 Evaluates a compiled `TexProgram` across baked 3D geometry maps: optional 2D spatial filter
 passes (`blur`, `sharpen`, `height_curv`, `height_ao`, `bevel_map`) run first in topological
 order, followed by two deterministic multi-threaded passes: Pass 1 evaluates surface channels
 and captures scalar micro-height; Pass 2 synthesizes texel-sharp OpenGL tangent-space normal
 maps via 2x2 UV-Jacobian Scharr differentiation on continuous interiors with centered 3D
 finite differences at UV island boundaries and seams, then packs ORM/emissive and dilates
 across UV gutters.
*>
module kiln::tex;

import std::io::path;
import std::math;
import std::math::vector;
import std::os;
import std::thread;
import image;
import image::png;
import kiln::kmath;

<* Synthesis controls for `synthesize_pbr`. *>
struct SynthOptions
{
	<* Tangent-space bump gradient multiplier (`<= 0` defaults to `1.0`). *>
	float bump_strength;
	<* Gutter dilation passes across uncovered texels (`0` defaults to `8`). *>
	uint gutter_px;
	<* Worker thread count (`0` = auto from `os::num_cpu()`). *>
	uint threads;
	<* Linear-space crevice AO grounding folded into albedo (`[0, 1]`, default `0.0`). *>
	float ao_in_albedo;
}

fn char float_to_u8(float v) @private @inline
{
	float clamped = math::clamp(v, 0.0f, 1.0f);
	return (char)math::clamp(math::floor(clamped * 255.0f + 0.5f), 0.0f, 255.0f);
}

fn uint mix_u32(uint h) @private @inline
{
	h ^= h >> 16;
	h *= 0x7feb352du;
	h ^= h >> 15;
	h *= 0x846ca68bu;
	h ^= h >> 16;
	return h;
}

// Deterministic zero-mean triangular-PDF (±1 LSB) dithering breaks 8-bit gradient banding
// while staying bit-identical across worker thread splits and preserving exact 0 / 255 endpoints.
fn char float_to_u8_dither(float v, uint x, uint y, uint salt) @private @inline
{
	float clamped = math::clamp(v, 0.0f, 1.0f);
	if (clamped <= 1e-4f) return 0;
	if (clamped >= 1.0f - 1e-4f) return 255;
	uint base = (x * 0x9e3779b1u) ^ (y * 0x85ebca77u) ^ (salt * 0xc2b2ae3du);
	uint h1 = mix_u32(base ^ 0x27d4eb2fu);
	uint h2 = mix_u32(base ^ 0x165667b1u);
	const float INV24 = 1.0f / 16777215.0f;
	float u1 = (float)(h1 >> 8) * INV24;
	float u2 = (float)(h2 >> 8) * INV24;
	float dither = (u1 - u2) * (0.95f / 255.0f);
	return (char)math::clamp(math::floor((clamped + dither) * 255.0f + 0.5f), 0.0f, 255.0f);
}

fn Vec3f combine_normals_rnm(Vec3f base, Vec3f detail) @private @inline
{
	Vec3f t = { base.x, base.y, base.z + 1.0f };
	Vec3f u = { -detail.x, -detail.y, detail.z };
	Vec3f r = t * t.dot(u) - u * t.z;
	Vec3f rn = kmath::vec3f_safe_norm(r);
	return rn.dot(rn) < 0.5f ? base : rn;
}

fn Vec3f build_fallback_tangent(Vec3f n) @private @inline
{
	Vec3f up = math::abs(n.y) < 0.99f ? (Vec3f){ 0.0f, 1.0f, 0.0f } : (Vec3f){ 1.0f, 0.0f, 0.0f };
	return kmath::vec3f_safe_norm(up.cross(n));
}

enum SynthPass : char @private
{
	SURFACE,
	NORMALS,
}

struct SynthWorkerJob @private
{
	BakedMaps* maps;
	TexProgram* prog;
	float[][] spatial_bufs;
	char[] albedo_rgba;
	char[] orm_rgb;
	char[] normal_rgb;
	Vec3f[] hdr_emissive;
	float[] height_buf;
	float[] detail_buf;
	float[] norm_str_buf;
	SynthPass pass;
	uint y_start;
	uint y_end;
	float texel_m;
	float eps_3d;
	float normal_scale;
	float ao_in_albedo;
	Vec3f inv_bbox;
	bool has_alpha;
	bool has_emissive;
	float peak_emissive;
}

fn EvalCtx build_eval_ctx(
	BakedMaps* maps,
	sz idx,
	sz count,
	float u,
	float v,
	Vec3f n,
	float[][] spatial_bufs = {}) @private @inline
{
	float curv = maps.curvature.len >= count ? math::clamp(maps.curvature[idx], -1.0f, 1.0f) : 0.0f;
	Vec3f bn = maps.bent_normal.len >= count ? kmath::vec3f_safe_norm(maps.bent_normal[idx]) : n;
	if (bn.dot(bn) < 0.5f) bn = n;
	float thick = maps.thickness.len >= count ? math::clamp(maps.thickness[idx], 0.0f, 1.0f) : 1.0f;
	float cao = maps.contact_ao.len >= count ? math::clamp(maps.contact_ao[idx], 0.0f, 1.0f) : math::clamp(maps.ao[idx], 0.0f, 1.0f);
	return {
		.pos = maps.position[idx],
		.bbox = maps.bbox_norm[idx],
		.normal = n,
		.bent_normal = bn,
		.ao = math::clamp(maps.ao[idx], 0.0f, 1.0f),
		.contact_ao = cao,
		.edge_wear = math::clamp(maps.edge_wear[idx], 0.0f, 1.0f),
		.cavity = math::clamp(maps.cavity[idx], 0.0f, 1.0f),
		.curvature = curv,
		.thickness = thick,
		.u = u,
		.v = v,
		.spatial_bufs = spatial_bufs,
		.texel_idx = idx,
		.buf_width = spatial_bufs.len > 0 ? maps.width : 0u,
		.buf_height = spatial_bufs.len > 0 ? maps.height : 0u,
		.tile_mode = maps.tile_mode,
	};
}

fn Vec3f gradient_to_tangent_normal(float dh_dt, float dh_db, float normal_scale) @private @inline
{
	float nx = math::clamp(-dh_dt * normal_scale, -4.0f, 4.0f);
	float ny = math::clamp(-dh_db * normal_scale, -4.0f, 4.0f);
	Vec3f tn = kmath::vec3f_safe_norm({ nx, ny, 1.0f });
	if (tn.dot(tn) < 0.5f) return { 0.0f, 0.0f, 1.0f };
	return tn;
}

fn bool texel_continuous(
	BakedMaps* maps,
	sz nb_idx,
	Vec3f pos_c,
	Vec3f n_c,
	float min_dist_sq,
	float max_dist_sq) @private @inline
{
	if (!maps.valid[nb_idx]) return false;
	Vec3f dp = maps.position[nb_idx] - pos_c;
	float d2 = dp.dot(dp);
	if (d2 < min_dist_sq || d2 > max_dist_sq) return false;
	Vec3f nb_n = kmath::vec3f_safe_norm(maps.normal[nb_idx]);
	return nb_n.dot(n_c) > 0.75f;
}

fn void synth_surface_range(SynthWorkerJob* job) @private
{
	BakedMaps* maps = job.maps;
	TexProgram* prog = job.prog;
	uint w = maps.width;
	uint h = maps.height;
	sz count = (sz)w * (sz)h;
	float inv_w = 1.0f / (float)w;
	float inv_h = 1.0f / (float)h;
	bool is_proc = prog.is_procedural;

	bool local_alpha = false;
	bool local_emissive = false;
	float local_peak = 0.0f;

	for (uint y = job.y_start; y < job.y_end; y++)
	{
		float v = ((float)y + 0.5f) * inv_h;
		sz row_off = (sz)y * (sz)w;

		for (uint x = 0; x < w; x++)
		{
			sz idx = row_off + (sz)x;
			sz o4 = idx * 4;
			sz o3 = idx * 3;

			if (!maps.valid[idx])
			{
				job.albedo_rgba[o4 + 0] = 0;
				job.albedo_rgba[o4 + 1] = 0;
				job.albedo_rgba[o4 + 2] = 0;
				job.albedo_rgba[o4 + 3] = 255;
				job.orm_rgb[o3 + 0] = 255;
				job.orm_rgb[o3 + 1] = 140;
				job.orm_rgb[o3 + 2] = 0;
				job.normal_rgb[o3 + 0] = 128;
				job.normal_rgb[o3 + 1] = 128;
				job.normal_rgb[o3 + 2] = 255;
				job.hdr_emissive[idx] = { 0, 0, 0 };
				if (is_proc) job.height_buf[idx] = 0.0f;
				if (job.detail_buf.len > 0) job.detail_buf[idx] = 0.0f;
				if (job.norm_str_buf.len > 0) job.norm_str_buf[idx] = 1.0f;
				continue;
			}

			Vec3f n = kmath::vec3f_safe_norm(maps.normal[idx]);
			if (n.dot(n) < 0.5f) n = { 0.0f, 1.0f, 0.0f };

			EvalCtx ctx = build_eval_ctx(maps, idx, count, ((float)x + 0.5f) * inv_w, v, n, job.spatial_bufs);
			PbrSample center = prog.eval(&ctx);

			char alpha_u8 = float_to_u8(center.alpha);
			if (alpha_u8 < 255) local_alpha = true;

			Vec3f alb = center.albedo;
			if (job.ao_in_albedo > 1e-5f)
			{
				// Only darken dielectric albedo so pure metallic F0 reflectance is never muddied.
				float dielectric = 1.0f - math::clamp(center.metallic, 0.0f, 1.0f);
				if (dielectric > 1e-5f)
				{
					float tight = math::clamp(center.ao * ctx.contact_ao, 0.0f, 1.0f);
					float broad = math::clamp(center.ao * ctx.ao, 0.0f, 1.0f);
					float eff_ao = tight * 0.72f + broad * 0.28f;
					float mul = kmath::lerp_f(1.0f, eff_ao, job.ao_in_albedo * dielectric);
					alb = {
						kmath::linear_to_srgb(kmath::srgb_to_linear(alb.x) * mul),
						kmath::linear_to_srgb(kmath::srgb_to_linear(alb.y) * mul),
						kmath::linear_to_srgb(kmath::srgb_to_linear(alb.z) * mul),
					};
				}
			}

			job.albedo_rgba[o4 + 0] = float_to_u8_dither(alb.x, x, y, 1u);
			job.albedo_rgba[o4 + 1] = float_to_u8_dither(alb.y, x, y, 2u);
			job.albedo_rgba[o4 + 2] = float_to_u8_dither(alb.z, x, y, 3u);
			job.albedo_rgba[o4 + 3] = alpha_u8;

			job.orm_rgb[o3 + 0] = float_to_u8_dither(math::clamp(center.ao * ctx.ao, 0.0f, 1.0f), x, y, 4u);
			job.orm_rgb[o3 + 1] = float_to_u8_dither(math::clamp(center.roughness, 0.02f, 1.0f), x, y, 5u);
			job.orm_rgb[o3 + 2] = float_to_u8_dither(math::clamp(center.metallic, 0.0f, 1.0f), x, y, 6u);

			if (is_proc)
			{
				job.height_buf[idx] = center.height;
				if (job.detail_buf.len > 0) job.detail_buf[idx] = center.detail_bump;
				if (job.norm_str_buf.len > 0) job.norm_str_buf[idx] = math::clamp(center.normal_strength, 0.0f, 8.0f);
			}
			else
			{
				job.normal_rgb[o3 + 0] = 128;
				job.normal_rgb[o3 + 1] = 128;
				job.normal_rgb[o3 + 2] = 255;
			}

			Vec3f hdr = center.emissive * math::max(0.0f, center.emissive_strength);
			job.hdr_emissive[idx] = hdr;
			float c_max = math::max(hdr.x, math::max(hdr.y, hdr.z));
			if (c_max > 1e-4f)
			{
				local_emissive = true;
				if (c_max > local_peak) local_peak = c_max;
				if (center.emissive_strength > local_peak) local_peak = center.emissive_strength;
			}
		}
	}

	job.has_alpha = local_alpha;
	job.has_emissive = local_emissive;
	job.peak_emissive = local_peak;
}

fn Vec3f sample_buf_normal_interior(
	float[] buf,
	sz i_l,
	sz i_r,
	sz i_u,
	sz i_d,
	bool use_scharr,
	sz i_ul,
	sz i_ur,
	sz i_dl,
	sz i_dr,
	float a,
	float bv,
	float c,
	float d,
	float inv_det,
	float scale) @private @inline
{
	float h_l = buf[i_l];
	float h_r = buf[i_r];
	float h_u = buf[i_u];
	float h_d = buf[i_d];

	float dh_du;
	float dh_dv;
	if (use_scharr)
	{
		float h_ul = buf[i_ul];
		float h_ur = buf[i_ur];
		float h_dl = buf[i_dl];
		float h_dr = buf[i_dr];
		dh_du = (3.0f * (h_ur - h_ul) + 10.0f * (h_r - h_l) + 3.0f * (h_dr - h_dl)) * (1.0f / 32.0f);
		dh_dv = (3.0f * (h_dl - h_ul) + 10.0f * (h_d - h_u) + 3.0f * (h_dr - h_ur)) * (1.0f / 32.0f);
	}
	else
	{
		dh_du = (h_r - h_l) * 0.5f;
		dh_dv = (h_d - h_u) * 0.5f;
	}

	float dh_dt = ( d * dh_du - bv * dh_dv) * inv_det;
	float dh_db = (-c * dh_du +  a * dh_dv) * inv_det;
	return gradient_to_tangent_normal(dh_dt, dh_db, scale);
}

fn Vec3f sample_buf_normal_tile_scharr(
	float[] buf,
	uint x,
	uint y,
	uint w,
	uint h,
	float inv_texel_m,
	float scale) @private @inline
{
	uint xl = (x + w - 1) % w;
	uint xr = (x + 1) % w;
	uint yu = (y + h - 1) % h;
	uint yd = (y + 1) % h;

	sz r_u = (sz)yu * (sz)w;
	sz r_c = (sz)y * (sz)w;
	sz r_d = (sz)yd * (sz)w;

	float h_ul = buf[r_u + (sz)xl];
	float h_u  = buf[r_u + (sz)x];
	float h_ur = buf[r_u + (sz)xr];
	float h_l  = buf[r_c + (sz)xl];
	float h_r  = buf[r_c + (sz)xr];
	float h_dl = buf[r_d + (sz)xl];
	float h_d  = buf[r_d + (sz)x];
	float h_dr = buf[r_d + (sz)xr];

	float dh_du = (3.0f * (h_ur - h_ul) + 10.0f * (h_r - h_l) + 3.0f * (h_dr - h_dl)) * (1.0f / 32.0f);
	float dh_dv = (3.0f * (h_dl - h_ul) + 10.0f * (h_d - h_u) + 3.0f * (h_dr - h_ur)) * (1.0f / 32.0f);

	// OpenGL tangent-space: +T runs right (+u) and +B runs up (-v).
	float dh_dt = dh_du * inv_texel_m;
	float dh_db = -dh_dv * inv_texel_m;
	return gradient_to_tangent_normal(dh_dt, dh_db, scale);
}

fn Vec3f synth_texel_normal(
	SynthWorkerJob* job,
	uint x,
	uint y,
	sz idx,
	sz count,
	float u,
	float v,
	float min_dist_sq,
	float max_dist_sq,
	float max_diag_sq,
	float min_det,
	float inv_2eps) @private
{
	float local_scale = job.normal_scale * (job.norm_str_buf.len > 0 ? job.norm_str_buf[idx] : 1.0f);
	if (local_scale <= 1e-6f) return { 0.0f, 0.0f, 1.0f };

	BakedMaps* maps = job.maps;
	uint w = maps.width;
	uint h = maps.height;
	bool has_detail = job.detail_buf.len > 0;

	if (maps.tile_mode)
	{
		float inv_texel_m = 1.0f / job.texel_m;
		Vec3f n_macro = sample_buf_normal_tile_scharr(job.height_buf, x, y, w, h, inv_texel_m, local_scale);
		if (!has_detail) return n_macro;
		Vec3f n_detail = sample_buf_normal_tile_scharr(job.detail_buf, x, y, w, h, inv_texel_m, local_scale * 1.15f);
		return combine_normals_rnm(n_macro, n_detail);
	}

	Vec3f pos_c = maps.position[idx];
	Vec3f n = kmath::vec3f_safe_norm(maps.normal[idx]);
	if (n.dot(n) < 0.5f) n = { 0.0f, 1.0f, 0.0f };

	Vec4f t4 = maps.tangent[idx];
	Vec3f t_raw = { t4.x, t4.y, t4.z };
	Vec3f t = kmath::vec3f_safe_norm(t_raw - n * n.dot(t_raw));
	if (t.dot(t) < 0.5f) t = build_fallback_tangent(n);
	float sign = t4.w < 0.0f ? -1.0f : 1.0f;
	Vec3f b = kmath::vec3f_safe_norm(n.cross(t) * sign);

	// Fast interior path: invert the local 2x2 UV->(T,B) Jacobian from continuous neighbors.
	if (x > 0 && x + 1 < w && y > 0 && y + 1 < h)
	{
		sz i_l = idx - 1;
		sz i_r = idx + 1;
		sz i_u = idx - (sz)w;
		sz i_d = idx + (sz)w;

		if (texel_continuous(maps, i_l, pos_c, n, min_dist_sq, max_dist_sq)
			&& texel_continuous(maps, i_r, pos_c, n, min_dist_sq, max_dist_sq)
			&& texel_continuous(maps, i_u, pos_c, n, min_dist_sq, max_dist_sq)
			&& texel_continuous(maps, i_d, pos_c, n, min_dist_sq, max_dist_sq))
		{
			Vec3f dp_u = (maps.position[i_r] - maps.position[i_l]) * 0.5f;
			Vec3f dp_v = (maps.position[i_d] - maps.position[i_u]) * 0.5f;
			float a = dp_u.dot(t);
			float bv = dp_u.dot(b);
			float c = dp_v.dot(t);
			float d = dp_v.dot(b);
			float det = a * d - bv * c;

			if (math::abs(det) > min_det)
			{
				sz i_ul = i_u - 1;
				sz i_ur = i_u + 1;
				sz i_dl = i_d - 1;
				sz i_dr = i_d + 1;

				bool use_scharr = texel_continuous(maps, i_ul, pos_c, n, min_dist_sq, max_diag_sq)
					&& texel_continuous(maps, i_ur, pos_c, n, min_dist_sq, max_diag_sq)
					&& texel_continuous(maps, i_dl, pos_c, n, min_dist_sq, max_diag_sq)
					&& texel_continuous(maps, i_dr, pos_c, n, min_dist_sq, max_diag_sq);

				float inv_det = 1.0f / det;
				Vec3f n_macro = sample_buf_normal_interior(
					job.height_buf, i_l, i_r, i_u, i_d, use_scharr, i_ul, i_ur, i_dl, i_dr,
					a, bv, c, d, inv_det, local_scale);
				if (!has_detail) return n_macro;

				Vec3f n_detail = sample_buf_normal_interior(
					job.detail_buf, i_l, i_r, i_u, i_d, use_scharr, i_ul, i_ur, i_dl, i_dr,
					a, bv, c, d, inv_det, local_scale * 1.15f);
				return combine_normals_rnm(n_macro, n_detail);
			}
		}
	}

	// Exact boundary / UV-seam fallback: centered 3D finite differences along (T, B).
	// Leave `spatial_bufs` empty so shifted 3D probes use `READ_BUF` pointwise fallback instead of the unshifted center texel.
	TexProgram* prog = job.prog;
	EvalCtx ctx_base = build_eval_ctx(maps, idx, count, u, v, n);

	Vec3f dt = t * job.eps_3d;
	EvalCtx ctx_tp = ctx_base;
	ctx_tp.pos = ctx_base.pos + dt;
	ctx_tp.bbox = ctx_base.bbox + dt * job.inv_bbox;
	PbrSample s_tp = prog.eval(&ctx_tp);

	EvalCtx ctx_tm = ctx_base;
	ctx_tm.pos = ctx_base.pos - dt;
	ctx_tm.bbox = ctx_base.bbox - dt * job.inv_bbox;
	PbrSample s_tm = prog.eval(&ctx_tm);

	Vec3f db = b * job.eps_3d;
	EvalCtx ctx_bp = ctx_base;
	ctx_bp.pos = ctx_base.pos + db;
	ctx_bp.bbox = ctx_base.bbox + db * job.inv_bbox;
	PbrSample s_bp = prog.eval(&ctx_bp);

	EvalCtx ctx_bm = ctx_base;
	ctx_bm.pos = ctx_base.pos - db;
	ctx_bm.bbox = ctx_base.bbox - db * job.inv_bbox;
	PbrSample s_bm = prog.eval(&ctx_bm);

	float dh_dt = (s_tp.height - s_tm.height) * inv_2eps;
	float dh_db = (s_bp.height - s_bm.height) * inv_2eps;
	Vec3f n_macro = gradient_to_tangent_normal(dh_dt, dh_db, local_scale);
	if (!has_detail) return n_macro;

	float dd_dt = (s_tp.detail_bump - s_tm.detail_bump) * inv_2eps;
	float dd_db = (s_bp.detail_bump - s_bm.detail_bump) * inv_2eps;
	Vec3f n_detail = gradient_to_tangent_normal(dd_dt, dd_db, local_scale * 1.15f);
	return combine_normals_rnm(n_macro, n_detail);
}

fn void synth_normals_range(SynthWorkerJob* job) @private
{
	BakedMaps* maps = job.maps;
	uint w = maps.width;
	uint h = maps.height;
	sz count = (sz)w * (sz)h;
	float inv_w = 1.0f / (float)w;
	float inv_h = 1.0f / (float)h;

	float min_dist = job.texel_m * 0.01f;
	float min_dist_sq = min_dist * min_dist;
	float max_dist = job.texel_m * 4.5f;
	float max_dist_sq = max_dist * max_dist;
	float max_diag_sq = max_dist_sq * 2.0f;
	float min_det = (job.texel_m * job.texel_m) * 0.01f;
	float inv_2eps = 0.5f / job.eps_3d;

	for (uint y = job.y_start; y < job.y_end; y++)
	{
		float v = ((float)y + 0.5f) * inv_h;
		sz row_off = (sz)y * (sz)w;

		for (uint x = 0; x < w; x++)
		{
			sz idx = row_off + (sz)x;
			if (!maps.valid[idx]) continue;

			Vec3f tn = synth_texel_normal(
				job, x, y, idx, count, ((float)x + 0.5f) * inv_w, v,
				min_dist_sq, max_dist_sq, max_diag_sq, min_det, inv_2eps);

			sz o3 = idx * 3;
			if (math::abs(tn.x) < 1e-5f && math::abs(tn.y) < 1e-5f && tn.z > 0.99999f)
			{
				job.normal_rgb[o3 + 0] = 128;
				job.normal_rgb[o3 + 1] = 128;
				job.normal_rgb[o3 + 2] = 255;
			}
			else
			{
				job.normal_rgb[o3 + 0] = float_to_u8_dither(tn.x * 0.5f + 0.5f, x, y, 7u);
				job.normal_rgb[o3 + 1] = float_to_u8_dither(tn.y * 0.5f + 0.5f, x, y, 8u);
				job.normal_rgb[o3 + 2] = float_to_u8_dither(tn.z * 0.5f + 0.5f, x, y, 9u);
			}
		}
	}
}

fn void run_synth_job(SynthWorkerJob* job) @private
{
	switch (job.pass)
	{
		case SURFACE: synth_surface_range(job);
		case NORMALS: synth_normals_range(job);
	}
}

fn int synth_worker_entry(void* raw) @private
{
	@pool_init(mem, 64 * 1024)
	{
		run_synth_job((SynthWorkerJob*)raw);
	};
	return 0;
}

fn void dispatch_synth_jobs(SynthWorkerJob[] jobs, SynthPass pass, Allocator allocator) @private
{
	foreach (&j : jobs) j.pass = pass;
	if (jobs.len <= 1)
	{
		if (jobs.len == 1) run_synth_job(&jobs[0]);
		return;
	}

	sz spawned_count = jobs.len - 1;
	Thread[] threads = alloc::new_array(allocator, Thread, spawned_count);
	defer alloc::free(allocator, threads);
	bool[] started = alloc::new_array(allocator, bool, spawned_count);
	defer alloc::free(allocator, started);

	for (sz i = 1; i < jobs.len; i++)
	{
		if (try threads[i - 1].create(&synth_worker_entry, &jobs[i]))
		{
			started[i - 1] = true;
		}
		else
		{
			run_synth_job(&jobs[i]);
		}
	}

	// Calling thread processes slice 0 while workers run slices 1..N-1.
	run_synth_job(&jobs[0]);

	for (sz i = 0; i < spawned_count; i++)
	{
		if (started[i]) (void)threads[i].join();
	}
}

fn void dilate_pbr_gutters(BakedPbrTextures* tex, bool[] initial_valid, uint passes, Allocator allocator) @private
{
	uint w = tex.width;
	uint h = tex.height;
	sz count = (sz)w * (sz)h;

	bool has_valid = false;
	bool has_invalid = false;
	for (sz i = 0; i < count; i++)
	{
		if (initial_valid[i]) { has_valid = true; } else { has_invalid = true; }
		if (has_valid && has_invalid) break;
	}
	if (!has_valid || !has_invalid || passes == 0) return;

	bool[] filled = alloc::new_array(allocator, bool, count);
	defer alloc::free(allocator, filled);
	filled[..] = initial_valid[:count];

	bool[] newly = alloc::new_array(allocator, bool, count);
	defer alloc::free(allocator, newly);

	char[] tmp_albedo = alloc::new_array(allocator, char, count * 4);
	defer alloc::free(allocator, tmp_albedo);
	char[] tmp_orm = alloc::new_array(allocator, char, count * 3);
	defer alloc::free(allocator, tmp_orm);
	char[] tmp_normal = alloc::new_array(allocator, char, count * 3);
	defer alloc::free(allocator, tmp_normal);
	char[] tmp_emissive;
	if (tex.has_emissive)
	{
		tmp_emissive = alloc::new_array(allocator, char, count * 3);
	}
	defer if (tmp_emissive.len > 0) alloc::free(allocator, tmp_emissive);

	for (uint pass = 0; pass < passes; pass++)
	{
		bool any_filled = false;

		for (uint y = 0; y < h; y++)
		{
			for (uint x = 0; x < w; x++)
			{
				sz idx = (sz)y * (sz)w + (sz)x;
				newly[idx] = false;
				if (filled[idx]) continue;

				uint sum_r = 0;
				uint sum_g = 0;
				uint sum_b = 0;
				uint sum_a = 0;
				uint sum_ao = 0;
				uint sum_ro = 0;
				uint sum_me = 0;
				uint sum_er = 0;
				uint sum_eg = 0;
				uint sum_eb = 0;
				Vec3f sum_n = { 0, 0, 0 };
				uint weight = 0;

				for (int dy = -1; dy <= 1; dy++)
				{
					int ny = (int)y + dy;
					if (ny < 0 || ny >= (int)h) continue;
					for (int dx = -1; dx <= 1; dx++)
					{
						if (dx == 0 && dy == 0) continue;
						int nx = (int)x + dx;
						if (nx < 0 || nx >= (int)w) continue;

						sz n_idx = (sz)ny * (sz)w + (sz)nx;
						if (!filled[n_idx]) continue;

						// Favor 4-connected neighbors over diagonals for crisper chart edges.
						uint cw = (dx == 0 || dy == 0) ? 2 : 1;
						sz n4 = n_idx * 4;
						sz n3 = n_idx * 3;
						sum_r += (uint)tex.albedo_rgba[n4 + 0] * cw;
						sum_g += (uint)tex.albedo_rgba[n4 + 1] * cw;
						sum_b += (uint)tex.albedo_rgba[n4 + 2] * cw;
						sum_a += (uint)tex.albedo_rgba[n4 + 3] * cw;

						sum_ao += (uint)tex.orm_rgb[n3 + 0] * cw;
						sum_ro += (uint)tex.orm_rgb[n3 + 1] * cw;
						sum_me += (uint)tex.orm_rgb[n3 + 2] * cw;

						Vec3f nn = {
							(float)tex.normal_rgb[n3 + 0] / 255.0f * 2.0f - 1.0f,
							(float)tex.normal_rgb[n3 + 1] / 255.0f * 2.0f - 1.0f,
							(float)tex.normal_rgb[n3 + 2] / 255.0f * 2.0f - 1.0f,
						};
						sum_n += nn * (float)cw;

						if (tex.has_emissive)
						{
							sum_er += (uint)tex.emissive_rgb[n3 + 0] * cw;
							sum_eg += (uint)tex.emissive_rgb[n3 + 1] * cw;
							sum_eb += (uint)tex.emissive_rgb[n3 + 2] * cw;
						}
						weight += cw;
					}
				}

				if (weight == 0) continue;

				sz o4 = idx * 4;
				sz o3 = idx * 3;
				uint half_w = weight / 2;
				tmp_albedo[o4 + 0] = (char)((sum_r + half_w) / weight);
				tmp_albedo[o4 + 1] = (char)((sum_g + half_w) / weight);
				tmp_albedo[o4 + 2] = (char)((sum_b + half_w) / weight);
				tmp_albedo[o4 + 3] = (char)((sum_a + half_w) / weight);

				tmp_orm[o3 + 0] = (char)((sum_ao + half_w) / weight);
				tmp_orm[o3 + 1] = (char)((sum_ro + half_w) / weight);
				tmp_orm[o3 + 2] = (char)((sum_me + half_w) / weight);

				Vec3f avg_n = kmath::vec3f_safe_norm(sum_n);
				if (avg_n.dot(avg_n) < 0.5f) avg_n = { 0.0f, 0.0f, 1.0f };
				tmp_normal[o3 + 0] = float_to_u8(avg_n.x * 0.5f + 0.5f);
				tmp_normal[o3 + 1] = float_to_u8(avg_n.y * 0.5f + 0.5f);
				tmp_normal[o3 + 2] = float_to_u8(avg_n.z * 0.5f + 0.5f);

				if (tex.has_emissive)
				{
					tmp_emissive[o3 + 0] = (char)((sum_er + half_w) / weight);
					tmp_emissive[o3 + 1] = (char)((sum_eg + half_w) / weight);
					tmp_emissive[o3 + 2] = (char)((sum_eb + half_w) / weight);
				}

				newly[idx] = true;
				any_filled = true;
			}
		}

		if (!any_filled) break;

		for (sz idx = 0; idx < count; idx++)
		{
			if (!newly[idx]) continue;
			sz o4 = idx * 4;
			sz o3 = idx * 3;
			tex.albedo_rgba[o4 : 4] = tmp_albedo[o4 : 4];
			tex.orm_rgb[o3 : 3] = tmp_orm[o3 : 3];
			tex.normal_rgb[o3 : 3] = tmp_normal[o3 : 3];
			if (tex.has_emissive) tex.emissive_rgb[o3 : 3] = tmp_emissive[o3 : 3];
			filled[idx] = true;
		}
	}
}

<*
 Synthesize 8-bit PBR texture buffers from baked 3D geometry maps and a compiled `TexProgram`.

 Output is bit-identical across any worker thread count.

 @param [&in] maps : "Baked 3D geometry maps"
 @param [&in] prog : "Compiled procedural PBR program"
 @param opts : "Bump strength, gutter dilation passes, and worker thread count"
 @param [&inout] allocator : "Owner allocator for returned pixel buffers"
 @require maps.width > 0 && maps.height > 0 : "Baked maps must have positive dimensions"
 @require maps.valid.len >= (sz)maps.width * (sz)maps.height : "Baked maps buffers incomplete"

 @return "Synthesized texture set. Caller releases with `BakedPbrTextures.free()`"
*>
fn BakedPbrTextures synthesize_pbr(
	BakedMaps* maps,
	TexProgram* prog,
	SynthOptions opts = {},
	Allocator allocator = mem)
{
	uint w = maps.width;
	uint h = maps.height;
	sz count = (sz)w * (sz)h;

	float bump_strength = opts.bump_strength > 0.0f ? opts.bump_strength : 1.0f;
	uint gutter_px = opts.gutter_px > 0 ? opts.gutter_px : 8;
	float ao_in_albedo = math::is_finite(opts.ao_in_albedo) ? math::clamp(opts.ao_in_albedo, 0.0f, 1.0f) : 0.0f;

	uint req_threads = opts.threads;
	if (req_threads == 0)
	{
		int cpus = os::num_cpu();
		req_threads = cpus > 0 ? (uint)cpus : 1;
	}
	uint num_workers = math::min(req_threads, h);
	if (num_workers < 1) num_workers = 1;

	Vec3f bs = maps.bbox_size;
	float avg_bbox = (bs.x + bs.y + bs.z) / 3.0f;
	if (avg_bbox <= 1e-6f) avg_bbox = 1.0f;
	float texel_m = maps.texel_world_size > 1e-6f
		? maps.texel_world_size
		: math::max(1e-4f, avg_bbox / (float)math::max(w, h));
	float eps_3d = math::clamp(texel_m * 0.5f, 1e-4f, 0.002f * avg_bbox);
	float normal_scale = bump_strength * math::clamp(0.06f * avg_bbox, 0.04f, 0.35f);
	Vec3f inv_bbox = {
		bs.x > 1e-6f ? 1.0f / bs.x : 0.0f,
		bs.y > 1e-6f ? 1.0f / bs.y : 0.0f,
		bs.z > 1e-6f ? 1.0f / bs.z : 0.0f,
	};

	BakedPbrTextures out = {
		.allocator = allocator,
		.width = w,
		.height = h,
		.albedo_rgba = alloc::new_array(allocator, char, count * 4),
		.orm_rgb = alloc::new_array(allocator, char, count * 3),
		.normal_rgb = alloc::new_array(allocator, char, count * 3),
		.tileable = prog.tileable || maps.tile_mode,
		.uv_scale = (prog.uv_scale.x != 0.0f || prog.uv_scale.y != 0.0f) ? prog.uv_scale : (Vec2f){ 1.0f, 1.0f },
		.uv_offset = prog.uv_offset,
		.uv_rot = prog.uv_rot,
		.ktx_hint = prog.ktx_hint,
	};

	Vec3f[] hdr_emissive = alloc::new_array(allocator, Vec3f, count);
	defer alloc::free(allocator, hdr_emissive);

	float[] height_buf;
	float[] detail_buf;
	float[] norm_str_buf;
	if (prog.is_procedural)
	{
		height_buf = alloc::new_array(allocator, float, count);
		if (prog.uses_detail_bump) detail_buf = alloc::new_array(allocator, float, count);
		if (prog.uses_normal_strength) norm_str_buf = alloc::new_array(allocator, float, count);
	}
	defer if (height_buf.len > 0) alloc::free(allocator, height_buf);
	defer if (detail_buf.len > 0) alloc::free(allocator, detail_buf);
	defer if (norm_str_buf.len > 0) alloc::free(allocator, norm_str_buf);

	SpatialBuffers sbufs;
	if (prog.spatial_passes.len() > 0)
	{
		sbufs = eval_spatial_passes(maps, prog, num_workers, texel_m, allocator);
	}
	defer sbufs.free();

	SynthWorkerJob[] jobs = alloc::new_array(allocator, SynthWorkerJob, (sz)num_workers);
	defer alloc::free(allocator, jobs);

	for (uint i = 0; i < num_workers; i++)
	{
		jobs[i] = {
			.maps = maps,
			.prog = prog,
			.spatial_bufs = sbufs.buffers,
			.albedo_rgba = out.albedo_rgba,
			.orm_rgb = out.orm_rgb,
			.normal_rgb = out.normal_rgb,
			.hdr_emissive = hdr_emissive,
			.height_buf = height_buf,
			.detail_buf = detail_buf,
			.norm_str_buf = norm_str_buf,
			.pass = SURFACE,
			.y_start = (h * i) / num_workers,
			.y_end = (h * (i + 1)) / num_workers,
			.texel_m = texel_m,
			.eps_3d = eps_3d,
			.normal_scale = normal_scale,
			.ao_in_albedo = ao_in_albedo,
			.inv_bbox = inv_bbox,
		};
	}

	// Pass 1: evaluate surface PBR channels and populate scalar height buffer.
	dispatch_synth_jobs(jobs, SURFACE, allocator);

	// Pass 2: synthesize tangent-space normal map from height buffer + seam fallback.
	if (prog.is_procedural)
	{
		dispatch_synth_jobs(jobs, NORMALS, allocator);
	}

	// Deterministic reduction over worker slices in fixed order.
	bool has_alpha = false;
	bool has_emissive = false;
	float peak_emissive = 0.0f;
	for (uint i = 0; i < num_workers; i++)
	{
		if (jobs[i].has_alpha) has_alpha = true;
		if (jobs[i].has_emissive) has_emissive = true;
		if (jobs[i].peak_emissive > peak_emissive) peak_emissive = jobs[i].peak_emissive;
	}

	out.has_alpha = has_alpha;
	out.has_emissive = has_emissive;
	if (has_emissive)
	{
		out.emissive_strength = peak_emissive > 1.0f ? peak_emissive : 1.0f;
		float inv_peak = peak_emissive > 1.0f ? (1.0f / peak_emissive) : 1.0f;
		out.emissive_rgb = alloc::new_array(allocator, char, count * 3);
		for (sz idx = 0; idx < count; idx++)
		{
			Vec3f e = hdr_emissive[idx] * inv_peak;
			sz o3 = idx * 3;
			out.emissive_rgb[o3 + 0] = float_to_u8(e.x);
			out.emissive_rgb[o3 + 1] = float_to_u8(e.y);
			out.emissive_rgb[o3 + 2] = float_to_u8(e.z);
		}
	}

	if (!maps.tile_mode)
	{
		dilate_pbr_gutters(&out, maps.valid, gutter_px, allocator);
	}
	return out;
}

<*
 Synthesize a seamless repeating 2D PBR texture set on a periodic `[0, 1)^2` tile plane.

 Evaluates periodic `*_tile` noises, patterns, toroidal spatial passes, and wrapped 3x3 Scharr
 OpenGL tangent-space normals directly without mesh geometry baking or BVH raytracing.

 @param [&in] prog : "Compiled procedural PBR program"
 @param res : "Square tile resolution in texels (`> 0`, default `512`)"
 @param opts : "Bump strength, worker thread count, and dielectric albedo AO options"
 @param [&inout] allocator : "Owner allocator for returned pixel buffers"
 @require res > 0 : "Tile resolution must be positive"

 @return "Synthesized seamless texture set. Caller releases with `BakedPbrTextures.free()`"
*>
fn BakedPbrTextures synthesize_tileable_pbr(
	TexProgram* prog,
	uint res = 512,
	SynthOptions opts = {},
	Allocator allocator = mem)
{
	BakedMaps maps;
	maps.init(res, res, allocator);
	defer maps.free();

	maps.tile_mode = true;
	maps.bbox_size = { 1.0f, 1.0f, 1.0f };
	float inv_res = 1.0f / (float)res;
	maps.texel_world_size = inv_res;

	for (uint y = 0; y < res; y++)
	{
		float v = ((float)y + 0.5f) * inv_res;
		sz row = (sz)y * (sz)res;
		for (uint x = 0; x < res; x++)
		{
			float u = ((float)x + 0.5f) * inv_res;
			sz idx = row + (sz)x;
			maps.valid[idx] = true;
			maps.position[idx] = { u, 0.0f, v };
			maps.bbox_norm[idx] = { u, 0.5f, v };
			maps.normal[idx] = { 0.0f, 1.0f, 0.0f };
			maps.bent_normal[idx] = { 0.0f, 1.0f, 0.0f };
			// `cross((0,1,0), (1,0,0)) * (+1) = (0,0,-1) = -dP/dv` matching OpenGL +G up.
			maps.tangent[idx] = { 1.0f, 0.0f, 0.0f, 1.0f };
			maps.ao[idx] = 1.0f;
			maps.contact_ao[idx] = 1.0f;
			maps.thickness[idx] = 1.0f;
		}
	}

	return synthesize_pbr(&maps, prog, opts, allocator);
}

<*
 Write synthesized PBR texture buffers as PNG files into `dir`.

 Writes `<dir>/<prefix>albedo.png`, `orm.png`, `normal.png`, and `emissive.png` (only when
 `tex.has_emissive` is true). Creates `dir` recursively if it does not yet exist.

 @param [&in] tex : "Synthesized texture buffers"
 @param [in] dir : "Output directory path"
 @param [in] prefix : "Optional filename prefix (e.g. `crate_`)"
 @require tex.width > 0 && tex.height > 0 : "Textures must have positive dimensions"
 @require dir.len > 0 : "Output directory cannot be empty"

 @return? path::mkdir!, image::png::save_file!
*>
fn void? write_pbr_maps_dir(BakedPbrTextures* tex, String dir, String prefix = "")
{
	path::mkdir(dir, recursive: true)!;

	String clean_dir = dir;
	while (clean_dir.len > 1 && (clean_dir[clean_dir.len - 1] == '/' || clean_dir[clean_dir.len - 1] == '\\'))
	{
		clean_dir = clean_dir[:clean_dir.len - 1];
	}

	@pool()
	{
		Image albedo_img = {
			.width = tex.width,
			.height = tex.height,
			.bit_depth = 8,
			.format = RGBA,
			.pixels = tex.albedo_rgba,
		};
		image::png::save_file(&albedo_img, string::tformat("%s/%s%s", clean_dir, prefix, "albedo.png"))!;

		Image orm_img = {
			.width = tex.width,
			.height = tex.height,
			.bit_depth = 8,
			.format = RGB,
			.pixels = tex.orm_rgb,
		};
		image::png::save_file(&orm_img, string::tformat("%s/%s%s", clean_dir, prefix, "orm.png"))!;

		Image normal_img = {
			.width = tex.width,
			.height = tex.height,
			.bit_depth = 8,
			.format = RGB,
			.pixels = tex.normal_rgb,
		};
		image::png::save_file(&normal_img, string::tformat("%s/%s%s", clean_dir, prefix, "normal.png"))!;

		if (tex.has_emissive && tex.emissive_rgb.len >= (sz)tex.width * (sz)tex.height * 3)
		{
			Image emissive_img = {
				.width = tex.width,
				.height = tex.height,
				.bit_depth = 8,
				.format = RGB,
				.pixels = tex.emissive_rgb,
			};
			image::png::save_file(&emissive_img, string::tformat("%s/%s%s", clean_dir, prefix, "emissive.png"))!;
		}
	};
}
