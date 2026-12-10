<*
 Pure zero-allocation 3D multi-output pattern generators, atomic value/color filters,
 and Substance-style physical blending math for kiln's material node graph.

 Every function in this file is deterministic, thread-safe, and performs zero heap
 allocations so scanline texture synthesizers can call them freely from worker threads.
*>
module kiln::tex;

import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned by `metal_f0_color` when the metal name is not in the measured PBR F0 table. *>
excuse UNKNOWN_METAL_F0;

// ---------------------------------------------------------------------------
// Shared types & enums
// ---------------------------------------------------------------------------

<* Multi-output evaluation result from a 3D procedural pattern generator. *>
struct PatternSample
{
	<* Beveled/shaped surface elevation in `[0, 1]`. *>
	float height;
	<* Interior mask in `[0, 1]` (`1` on tile/cell or inside crack, `0` in gap or outside crack). *>
	float mask;
	<* Deterministic per-cell hash in `[0, 1]`. *>
	float cell_id;
	<* Normalized distance from the nearest cell or crack border in `[0, 1]` (`0` at gap/crack, `1` at center). *>
	float edge_dist;
	<* Deterministic per-cell planar slope variation across the cell in `[-1, 1]`. *>
	float tilt;
	<* Normalized cell-local U coordinate in `[0, 1]`. *>
	float local_u;
	<* Normalized cell-local V coordinate in `[0, 1]`. *>
	float local_v;
}

<* Compositing modes for scalar and RGB material blending. *>
enum TexBlendMode : char
{
	NORMAL,
	MULTIPLY,
	SCREEN,
	OVERLAY,
	SOFT_LIGHT,
	ADD,
	SUBTRACT,
	MIN,
	MAX,
}

<* Height-channel combination modes paired with physical height-blend weights. *>
enum TexHeightBlendMode : char
{
	REPLACE,
	ADD,
	MAX,
	MIN,
}

<* Neighborhood aggregation modes for slope-blur filters. *>
enum TexSlopeBlurMode : char
{
	MIN,
	MAX,
	AVG,
}

<* Control point in an RGBA color gradient ramp, sorted ascending by `pos`. *>
struct GradientStop
{
	<* Ramp coordinate, typically in `[0, 1]`. *>
	float pos;
	<* RGBA color at `pos`, channels typically in `[0, 1]`. *>
	Vec4f color;
}

<* Control point in a 1D scalar remap curve, sorted ascending by `x`. *>
struct CurvePoint
{
	<* Input coordinate, typically in `[0, 1]`. *>
	float x;
	<* Output coordinate, typically in `[0, 1]`. *>
	float y;
}

// ---------------------------------------------------------------------------
// File-local deterministic hashes & geometry helpers
// ---------------------------------------------------------------------------

<* Mix three integer coordinates and a seed into a 32-bit hash. *>
fn uint pat_hash3_u32(int x, int y, int z, uint seed) @private @inline
{
	uint h = (uint)x * 374_761_393u
		+ (uint)y * 668_265_263u
		+ (uint)z * 2_147_483_647u
		+ seed * 1_597_334_677u;
	h = (h ^ (h >> 13)) * 1_274_126_177u;
	return h ^ (h >> 16);
}

<* Map a 3D integer hash uniformly into `[0, 1)`. *>
fn float pat_hash3_f32(int x, int y, int z, uint seed) @private @inline
{
	return (float)(pat_hash3_u32(x, y, z, seed) & 0x00FF_FFFFu) * (1.0f / 16_777_216.0f);
}

<* Map a 2D cell and triplanar plane index into `[0, 1)`. *>
fn float pat_hash2_f32(int x, int y, int plane_id, uint seed) @private @inline
{
	return pat_hash3_f32(x, y, plane_id, seed);
}

<* Euclidean floor division by a positive divisor so negative coordinates never mirror. *>
fn int pat_floor_div(int a, int b) @local @inline
{
	int q = a / b;
	int r = a % b;
	return r < 0 ? (q - 1) : q;
}

<* Compute sharpened `pow(abs(n), 4)` triplanar blend weights summing to 1. *>
fn Vec3f pat_triplanar_weights(Vec3f normal) @private @inline
{
	Vec3f an = { math::abs(normal.x), math::abs(normal.y), math::abs(normal.z) };
	float len_sq = an.dot(an);
	if (len_sq <= 1e-12f) return { 0.0f, 1.0f, 0.0f };
	an = an / math::sqrt(len_sq);
	Vec3f w = an * an;
	w = w * w;
	float sum = w.x + w.y + w.z;
	return sum > 1e-12f ? (w / sum) : (Vec3f){ 0.0f, 1.0f, 0.0f };
}

<* Nearest-two 3D jittered Voronoi query result. *>
struct PatVoronoiHit @local
{
	float d1;
	float d2;
	int cell_x;
	int cell_y;
	int cell_z;
	Vec3f offset;
}

<* Evaluate a 3x3x3 neighborhood 3D jittered Voronoi query at `p`. *>
fn PatVoronoiHit pat_voronoi_query(Vec3f p, float jitter, uint seed) @local
{
	int ix = (int)math::floor(p.x);
	int iy = (int)math::floor(p.y);
	int iz = (int)math::floor(p.z);
	float f1_sq = 1e9f;
	float f2_sq = 1e9f;
	int best_x = ix;
	int best_y = iy;
	int best_z = iz;
	Vec3f best_off = { 0.0f, 0.0f, 0.0f };

	for (int dz = -1; dz <= 1; dz++)
	{
		for (int dy = -1; dy <= 1; dy++)
		{
			for (int dx = -1; dx <= 1; dx++)
			{
				int cx = ix + dx;
				int cy = iy + dy;
				int cz = iz + dz;
				Vec3f pt = {
					(float)cx + 0.5f + (pat_hash3_f32(cx, cy, cz, seed + 11u) - 0.5f) * jitter,
					(float)cy + 0.5f + (pat_hash3_f32(cx, cy, cz, seed + 37u) - 0.5f) * jitter,
					(float)cz + 0.5f + (pat_hash3_f32(cx, cy, cz, seed + 73u) - 0.5f) * jitter,
				};
				Vec3f off = p - pt;
				float d2 = off.dot(off);
				if (d2 < f1_sq)
				{
					f2_sq = f1_sq;
					f1_sq = d2;
					best_x = cx;
					best_y = cy;
					best_z = cz;
					best_off = off;
				}
				else if (d2 < f2_sq)
				{
					f2_sq = d2;
				}
			}
		}
	}

	return {
		.d1 = math::sqrt(f1_sq),
		.d2 = math::sqrt(f2_sq),
		.cell_x = best_x,
		.cell_y = best_y,
		.cell_z = best_z,
		.offset = best_off,
	};
}

<* Compute a deterministic per-cell planar slope in `[-1, 1]` from a 3D cell offset. *>
fn float pat_cell_slope(int cx, int cy, int cz, Vec3f offset, uint seed) @local @inline
{
	Vec3f dir = kmath::vec3f_safe_norm({
		pat_hash3_f32(cx, cy, cz, seed + 311u) * 2.0f - 1.0f,
		pat_hash3_f32(cx, cy, cz, seed + 359u) * 2.0f - 1.0f,
		pat_hash3_f32(cx, cy, cz, seed + 409u) * 2.0f - 1.0f,
	});
	return math::clamp(offset.dot(dir) * 1.4f, -1.0f, 1.0f);
}

<* Evaluate one 2D triplanar tile slice with isotropic seam width and mitered bevels. *>
fn PatternSample pat_tile_2d(
	float u,
	float v,
	int plane_id,
	float ratio,
	float stagger,
	float gap,
	float bevel,
	float vary,
	uint seed) @local
{
	int row = (int)math::floor(v);
	float fv = v - (float)row;
	float shift = kmath::fract_f((float)row * stagger);
	float col_coord = u / ratio + shift;
	int col = (int)math::floor(col_coord);
	float fu = col_coord - (float)col;

	// Measure horizontal border distance in row-height units so seams have uniform physical width.
	float du_phys = math::min(fu, 1.0f - fu) * ratio;
	float dv = math::min(fv, 1.0f - fv);
	float d = math::min(du_phys, dv);
	float d_max = math::min(0.5f, 0.5f * ratio);

	float half_gap = math::min(gap * 0.5f, d_max * 0.9f);
	float bevel_w = math::min(bevel, math::max(d_max - half_gap, 0.0f));

	float mask = 1.0f;
	if (half_gap > 1e-5f)
	{
		float aa = math::min(half_gap * 0.2f, 0.004f);
		mask = kmath::smoothstep_f(half_gap - aa, half_gap + aa, d);
	}
	float profile = bevel_w > 1e-5f ? kmath::smoothstep_f(half_gap, half_gap + bevel_w, d) : mask;
	float edge_dist = math::clamp((d - half_gap) / math::max(d_max - half_gap, 1e-5f), 0.0f, 1.0f);

	float cell_id = pat_hash2_f32(col, row, plane_id, seed + 17u);
	float h_rand = pat_hash2_f32(col, row, plane_id, seed + 53u);
	float tx_rand = pat_hash2_f32(col, row, plane_id, seed + 97u) * 2.0f - 1.0f;
	float ty_rand = pat_hash2_f32(col, row, plane_id, seed + 149u) * 2.0f - 1.0f;

	float lu = fu * 2.0f - 1.0f;
	float lv = fv * 2.0f - 1.0f;
	float raw_tilt = (lu * tx_rand + lv * ty_rand) * 0.5f;
	float tilt = math::clamp(raw_tilt * vary, -1.0f, 1.0f) * mask;

	float base_elev = 1.0f - vary * 0.35f * (1.0f - h_rand);
	float tile_h = math::clamp(base_elev + raw_tilt * vary * 0.12f, 0.1f, 1.0f);
	float height = math::clamp(profile * tile_h, 0.0f, 1.0f);

	return {
		.height = height,
		.mask = math::clamp(mask, 0.0f, 1.0f),
		.cell_id = math::clamp(cell_id, 0.0f, 1.0f),
		.edge_dist = edge_dist,
		.tilt = math::clamp(tilt, -1.0f, 1.0f),
		.local_u = math::clamp(fu, 0.0f, 1.0f),
		.local_v = math::clamp(fv, 0.0f, 1.0f),
	};
}

<* Evaluate one 2D triplanar wood-plank slice with per-plank offset 3D wood grain. *>
fn PatternSample pat_plank_2d(
	float u,
	float v,
	float w_axis,
	int plane_id,
	float ratio,
	float stagger,
	float gap,
	float bevel,
	float vary,
	float grain,
	uint seed) @local
{
	int row = (int)math::floor(v);
	float fv = v - (float)row;
	float shift = kmath::fract_f((float)row * stagger);
	float col_coord = u / ratio + shift;
	int col = (int)math::floor(col_coord);
	float fu = col_coord - (float)col;

	float du_phys = math::min(fu, 1.0f - fu) * ratio;
	float dv = math::min(fv, 1.0f - fv);
	float d = math::min(du_phys, dv);
	float d_max = math::min(0.5f, 0.5f * ratio);

	float half_gap = math::min(gap * 0.5f, d_max * 0.9f);
	float bevel_w = math::min(bevel, math::max(d_max - half_gap, 0.0f));

	float mask = 1.0f;
	if (half_gap > 1e-5f)
	{
		float aa = math::min(half_gap * 0.2f, 0.004f);
		mask = kmath::smoothstep_f(half_gap - aa, half_gap + aa, d);
	}
	float profile = bevel_w > 1e-5f ? kmath::smoothstep_f(half_gap, half_gap + bevel_w, d) : mask;
	float edge_dist = math::clamp((d - half_gap) / math::max(d_max - half_gap, 1e-5f), 0.0f, 1.0f);

	float cell_id = pat_hash2_f32(col, row, plane_id, seed + 23u);
	float h_rand = pat_hash2_f32(col, row, plane_id, seed + 61u);
	float tx_rand = pat_hash2_f32(col, row, plane_id, seed + 103u) * 2.0f - 1.0f;
	float ty_rand = pat_hash2_f32(col, row, plane_id, seed + 157u) * 2.0f - 1.0f;

	float lu = fu * 2.0f - 1.0f;
	float lv = fv * 2.0f - 1.0f;
	// Planks cup and warp slightly more across their width than along their length.
	float raw_tilt = lu * tx_rand * 0.35f + lv * ty_rand * 0.65f;
	float tilt = math::clamp(raw_tilt * vary, -1.0f, 1.0f) * mask;

	float grain_delta = 0.0f;
	if (grain > 1e-5f)
	{
		// Independent 3D offset per board breaks grain continuity across butt joints and seams.
		Vec3f grain_off = {
			pat_hash2_f32(col, row, plane_id, seed + 211u) * 37.0f,
			pat_hash2_f32(col, row, plane_id, seed + 263u) * 37.0f,
			pat_hash2_f32(col, row, plane_id, seed + 317u) * 37.0f,
		};
		Vec3f gp = (Vec3f){ u * 0.8f, v * 11.0f, w_axis * 4.0f } + grain_off;
		float ring_warp = kmath::fbm3(gp * (Vec3f){ 0.5f, 0.45f, 0.5f }, 3, seed + 401u);
		float rings = 0.5f + 0.5f * math::sin((v * 8.0f + ring_warp * 5.0f) * (float)math::TAU);
		float fibers = kmath::perlin3_01((Vec3f){ u * 2.5f, v * 28.0f, w_axis * 6.0f } + grain_off, seed + 503u);
		float grain_signed = (rings * 0.55f + fibers * 0.45f) * 2.0f - 1.0f;
		grain_delta = grain_signed * grain * 0.14f;
	}

	float base_elev = 1.0f - vary * 0.25f * (1.0f - h_rand);
	float plank_h = math::clamp(base_elev + raw_tilt * vary * 0.08f + grain_delta, 0.1f, 1.0f);
	float height = math::clamp(profile * plank_h, 0.0f, 1.0f);

	return {
		.height = height,
		.mask = math::clamp(mask, 0.0f, 1.0f),
		.cell_id = math::clamp(cell_id, 0.0f, 1.0f),
		.edge_dist = edge_dist,
		.tilt = math::clamp(tilt, -1.0f, 1.0f),
		.local_u = math::clamp(fu, 0.0f, 1.0f),
		.local_v = math::clamp(fv, 0.0f, 1.0f),
	};
}

<* Compute one jittered vertical mortar joint position along a masonry course. *>
fn float pat_uneven_bricks_joint(
	int j,
	int wrow,
	int plane_id,
	int cols,
	float max_jitter,
	uint seed) @local @inline
{
	int key_j = cols > 0 ? kmath::wrap_period_i(j, cols) : j;
	float jit = (pat_hash2_f32(key_j, wrow, plane_id, seed + 29u) - 0.5f) * 2.0f * max_jitter;
	return (float)j + jit;
}

<* Evaluate one masonry brick given wrapped row, shifted column coord, and optional period `cols`. *>
fn PatternSample pat_uneven_bricks_eval(
	float u_shifted,
	float fv,
	int wrow,
	int plane_id,
	int cols,
	float eff_ratio,
	float max_jitter,
	float gap,
	float bevel,
	float vary,
	uint seed) @local
{
	// |jitter| <= 0.42 guarantees joints are strictly increasing and u_shifted falls in [j0-1, j0+2].
	int j0 = (int)math::floor(u_shifted);
	float p0 = pat_uneven_bricks_joint(j0, wrow, plane_id, cols, max_jitter, seed);
	float e_left;
	float e_right;
	int brick_idx;
	if (u_shifted < p0)
	{
		e_left = pat_uneven_bricks_joint(j0 - 1, wrow, plane_id, cols, max_jitter, seed);
		e_right = p0;
		brick_idx = j0 - 1;
	}
	else
	{
		float p1 = pat_uneven_bricks_joint(j0 + 1, wrow, plane_id, cols, max_jitter, seed);
		if (u_shifted < p1)
		{
			e_left = p0;
			e_right = p1;
			brick_idx = j0;
		}
		else
		{
			e_left = p1;
			e_right = pat_uneven_bricks_joint(j0 + 2, wrow, plane_id, cols, max_jitter, seed);
			brick_idx = j0 + 1;
		}
	}

	int w_brick = cols > 0 ? kmath::wrap_period_i(brick_idx, cols) : brick_idx;
	float bw = math::max(e_right - e_left, 1e-4f);
	float fu = math::clamp((u_shifted - e_left) / bw, 0.0f, 1.0f);
	float cfv = math::clamp(fv, 0.0f, 1.0f);

	float du_phys = math::min(u_shifted - e_left, e_right - u_shifted) * eff_ratio;
	float dv = math::min(cfv, 1.0f - cfv);
	float d = math::min(du_phys, dv);
	float d_max = math::min(0.5f, 0.5f * bw * eff_ratio);

	float half_gap = math::min(gap * 0.5f, d_max * 0.9f);
	float bevel_w = math::min(bevel, math::max(d_max - half_gap, 0.0f));

	float mask = 1.0f;
	if (half_gap > 1e-5f)
	{
		float aa = math::min(half_gap * 0.2f, 0.004f);
		mask = kmath::smoothstep_f(half_gap - aa, half_gap + aa, d);
	}
	float profile = bevel_w > 1e-5f ? kmath::smoothstep_f(half_gap, half_gap + bevel_w, d) : mask;
	float edge_dist = math::clamp((d - half_gap) / math::max(d_max - half_gap, 1e-5f), 0.0f, 1.0f);

	float cell_id = pat_hash2_f32(w_brick, wrow, plane_id, seed + 17u);
	float h_rand = pat_hash2_f32(w_brick, wrow, plane_id, seed + 53u);
	float tx_rand = pat_hash2_f32(w_brick, wrow, plane_id, seed + 97u) * 2.0f - 1.0f;
	float ty_rand = pat_hash2_f32(w_brick, wrow, plane_id, seed + 149u) * 2.0f - 1.0f;

	float lu = fu * 2.0f - 1.0f;
	float lv = cfv * 2.0f - 1.0f;
	float raw_tilt = (lu * tx_rand + lv * ty_rand) * 0.5f;
	float tilt = math::clamp(raw_tilt * vary, -1.0f, 1.0f) * mask;

	float base_elev = 1.0f - vary * 0.35f * (1.0f - h_rand);
	float tile_h = math::clamp(base_elev + raw_tilt * vary * 0.12f, 0.1f, 1.0f);
	float height = math::clamp(profile * tile_h, 0.0f, 1.0f);

	return {
		.height = height,
		.mask = math::clamp(mask, 0.0f, 1.0f),
		.cell_id = math::clamp(cell_id, 0.0f, 1.0f),
		.edge_dist = edge_dist,
		.tilt = math::clamp(tilt, -1.0f, 1.0f),
		.local_u = fu,
		.local_v = cfv,
	};
}

<* Evaluate one non-periodic 2D triplanar slice of variable-length masonry bricks. *>
fn PatternSample pat_uneven_bricks_2d(
	float u,
	float v,
	int plane_id,
	float ratio,
	float max_jitter,
	float gap,
	float bevel,
	float vary,
	uint seed) @local
{
	int row = (int)math::floor(v);
	float fv = v - (float)row;
	float shift = pat_hash2_f32(row, 0, plane_id, seed + 13u);
	float u_shifted = u / ratio + shift;
	return pat_uneven_bricks_eval(u_shifted, fv, row, plane_id, 0, ratio, max_jitter, gap, bevel, vary, seed);
}

<* Evaluate one 2D woven warp/weft slice (`per > 0` wraps indices periodically modulo `per`). *>
fn PatternSample pat_weave_2d(
	float u,
	float v,
	int plane_id,
	int per,
	float width,
	int st,
	float bevel,
	float vary,
	uint seed) @local
{
	int col = (int)math::floor(u);
	int row = (int)math::floor(v);
	float fu = u - (float)col;
	float fv = v - (float)row;

	int wcol = per > 0 ? kmath::wrap_period_i(col, per) : col;
	int wrow = per > 0 ? kmath::wrap_period_i(row, per) : row;

	// Floor division ensures over/under parity never mirrors across zero on negative coords.
	int block_c = pat_floor_div(wcol, st);
	int block_r = pat_floor_div(wrow, st);
	bool warp_over = ((block_c + block_r) & 1) == 0;

	float half_w = width * 0.5f;
	float bevel_w = math::min(bevel, half_w);
	float aa = math::min(half_w * 0.05f, 0.004f);

	float warp_d = half_w - math::abs(fu - 0.5f);
	float weft_d = half_w - math::abs(fv - 0.5f);
	float warp_mask = kmath::smoothstep_f(0.0f, aa, warp_d);
	float weft_mask = kmath::smoothstep_f(0.0f, aa, weft_d);
	float warp_prof = bevel_w > 1e-5f ? kmath::smoothstep_f(0.0f, bevel_w, warp_d) : warp_mask;
	float weft_prof = bevel_w > 1e-5f ? kmath::smoothstep_f(0.0f, bevel_w, weft_d) : weft_mask;

	// Continuous sine wave across alternating over/under blocks keeps height and slope C-infinity.
	float warp_along = ((float)(wrow - block_r * st) + fv) / (float)st;
	float weft_along = ((float)(wcol - block_c * st) + fu) / (float)st;
	float warp_sin = math::sin(warp_along * (float)math::PI);
	float weft_sin = math::sin(weft_along * (float)math::PI);
	float warp_arch = warp_over ? (0.5f + 0.5f * warp_sin) : (0.5f - 0.5f * warp_sin);
	float weft_arch = warp_over ? (0.5f - 0.5f * weft_sin) : (0.5f + 0.5f * weft_sin);
	float warp_slope = (warp_over ? 1.0f : -1.0f) * math::cos(warp_along * (float)math::PI);
	float weft_slope = (warp_over ? -1.0f : 1.0f) * math::cos(weft_along * (float)math::PI);

	// Key strand hashes along the thread's axis so each yarn has consistent ID and height.
	float warp_id = pat_hash2_f32(wcol, 0, plane_id, seed + 17u);
	float weft_id = pat_hash2_f32(0, wrow, plane_id, seed + 131u);
	float warp_hvar = 1.0f - vary * 0.20f * (1.0f - pat_hash2_f32(wcol, 1, plane_id, seed + 53u));
	float weft_hvar = 1.0f - vary * 0.20f * (1.0f - pat_hash2_f32(1, wrow, plane_id, seed + 173u));

	float h_warp = warp_prof * (0.30f + 0.70f * warp_arch) * warp_hvar;
	float h_weft = weft_prof * (0.30f + 0.70f * weft_arch) * weft_hvar;

	float height = math::clamp(math::max(h_warp, h_weft), 0.0f, 1.0f);
	float mask = math::clamp(math::max(warp_mask, weft_mask), 0.0f, 1.0f);

	bool warp_wins = (h_warp > 0.0f || h_weft > 0.0f) ? (h_warp >= h_weft) : (warp_d >= weft_d);
	float cell_id;
	float edge_dist;
	float tilt;
	float local_u;
	float local_v;
	if (warp_wins)
	{
		cell_id = warp_id;
		edge_dist = math::clamp(warp_d / math::max(half_w, 1e-5f), 0.0f, 1.0f);
		tilt = math::clamp(warp_slope * warp_mask, -1.0f, 1.0f);
		local_u = math::clamp(warp_along, 0.0f, 1.0f);
		local_v = math::clamp((fu - (0.5f - half_w)) / math::max(width, 1e-4f), 0.0f, 1.0f);
	}
	else
	{
		cell_id = weft_id;
		edge_dist = math::clamp(weft_d / math::max(half_w, 1e-5f), 0.0f, 1.0f);
		tilt = math::clamp(weft_slope * weft_mask, -1.0f, 1.0f);
		local_u = math::clamp(weft_along, 0.0f, 1.0f);
		local_v = math::clamp((fv - (0.5f - half_w)) / math::max(width, 1e-4f), 0.0f, 1.0f);
	}

	return {
		.height = height,
		.mask = mask,
		.cell_id = math::clamp(cell_id, 0.0f, 1.0f),
		.edge_dist = edge_dist,
		.tilt = tilt,
		.local_u = local_u,
		.local_v = local_v,
	};
}

<* Blend active triplanar samples while keeping `cell_id`, `local_u`, and `local_v` on the dominant axis. *>
fn PatternSample pat_combine_triplanar(
	Vec3f w,
	bool has_x,
	PatternSample sx,
	bool has_y,
	PatternSample sy,
	bool has_z,
	PatternSample sz_sample) @private @inline
{
	float w_sum = 0.0f;
	float height = 0.0f;
	float mask = 0.0f;
	float edge_dist = 0.0f;
	float tilt = 0.0f;
	float cell_id = 0.0f;
	float local_u = 0.0f;
	float local_v = 0.0f;
	float best_w = -1.0f;

	if (has_x)
	{
		w_sum += w.x;
		height += sx.height * w.x;
		mask += sx.mask * w.x;
		edge_dist += sx.edge_dist * w.x;
		tilt += sx.tilt * w.x;
		if (w.x > best_w)
		{
			best_w = w.x;
			cell_id = sx.cell_id;
			local_u = sx.local_u;
			local_v = sx.local_v;
		}
	}
	if (has_y)
	{
		w_sum += w.y;
		height += sy.height * w.y;
		mask += sy.mask * w.y;
		edge_dist += sy.edge_dist * w.y;
		tilt += sy.tilt * w.y;
		if (w.y > best_w)
		{
			best_w = w.y;
			cell_id = sy.cell_id;
			local_u = sy.local_u;
			local_v = sy.local_v;
		}
	}
	if (has_z)
	{
		w_sum += w.z;
		height += sz_sample.height * w.z;
		mask += sz_sample.mask * w.z;
		edge_dist += sz_sample.edge_dist * w.z;
		tilt += sz_sample.tilt * w.z;
		if (w.z > best_w)
		{
			cell_id = sz_sample.cell_id;
			local_u = sz_sample.local_u;
			local_v = sz_sample.local_v;
		}
	}

	float inv_w = w_sum > 1e-12f ? (1.0f / w_sum) : 1.0f;
	return {
		.height = math::clamp(height * inv_w, 0.0f, 1.0f),
		.mask = math::clamp(mask * inv_w, 0.0f, 1.0f),
		.cell_id = math::clamp(cell_id, 0.0f, 1.0f),
		.edge_dist = math::clamp(edge_dist * inv_w, 0.0f, 1.0f),
		.tilt = math::clamp(tilt * inv_w, -1.0f, 1.0f),
		.local_u = math::clamp(local_u, 0.0f, 1.0f),
		.local_v = math::clamp(local_v, 0.0f, 1.0f),
	};
}

// ---------------------------------------------------------------------------
// Multi-output 3D seamless patterns
// ---------------------------------------------------------------------------

<*
 Evaluate a triplanar staggered tile/brick/panel grid in 3D Y-up space.

 @param pos : "3D sample position"
 @param normal : "Surface normal controlling triplanar projection"
 @param scale : "Pattern frequency (rows per unit; values `<= 0` fall back to `1e-4`)"
 @param ratio : "Horizontal-to-vertical tile aspect ratio (e.g. `2.0` bricks, `1.0` squares)"
 @param stagger : "Per-row horizontal offset fraction (`0.0` grid, `0.5` running bond)"
 @param gap : "Recessed mortar/seam width clamped to `[0, 0.45]`"
 @param bevel : "Chamfer transition width from gap edge to tile face clamped to `[0, 0.45]`"
 @param vary : "Per-tile height proudness and planar tilt strength clamped to `[0, 1]`"
 @param seed : "Deterministic hash seed"

 @return "Multi-output pattern sample with all fields clamped to their documented ranges"
*>
fn PatternSample tile_grid3(
	Vec3f pos,
	Vec3f normal,
	float scale,
	float ratio,
	float stagger,
	float gap,
	float bevel,
	float vary,
	uint seed = 0)
{
	float sc = math::max(scale, 1e-4f);
	float r = math::max(ratio, 0.05f);
	float g = math::clamp(gap, 0.0f, 0.45f);
	float b = math::clamp(bevel, 0.0f, 0.45f);
	float v_amt = math::clamp(vary, 0.0f, 1.0f);

	Vec3f p = pos * sc;
	Vec3f w = pat_triplanar_weights(normal);

	// Y-up: side walls (±X, ±Z) both stack rows along Y so mortar courses align around corners.
	bool has_x = w.x > 1e-5f;
	bool has_y = w.y > 1e-5f;
	bool has_z = w.z > 1e-5f;

	PatternSample sx;
	PatternSample sy;
	PatternSample sz_sample;
	if (has_x) sx = pat_tile_2d(p.z, p.y, 0, r, stagger, g, b, v_amt, seed);
	if (has_y) sy = pat_tile_2d(p.x, p.z, 1, r, stagger, g, b, v_amt, seed);
	if (has_z) sz_sample = pat_tile_2d(p.x, p.y, 2, r, stagger, g, b, v_amt, seed);

	return pat_combine_triplanar(w, has_x, sx, has_y, sy, has_z, sz_sample);
}

<*
 Evaluate a seamless 3D isotropic jittered Voronoi cellular pattern.

 @param pos : "3D sample position"
 @param scale : "Cell frequency (cells per unit; values `<= 0` fall back to `1e-4`)"
 @param jitter : "Cell center randomization in `[0, 1]` (`0` cubic lattice, `1` full Voronoi)"
 @param gap : "Inter-cell seam width clamped to `[0, 0.45]`"
 @param bevel : "Cell edge bevel transition width clamped to `[0, 0.45]`"
 @param seed : "Deterministic hash seed"

 @return "Multi-output pattern sample with isotropic border distance, mask, height, ID, and tilt"
*>
fn PatternSample voronoi3(
	Vec3f pos,
	float scale,
	float jitter,
	float gap,
	float bevel,
	uint seed = 0)
{
	float sc = math::max(scale, 1e-4f);
	float jit = math::clamp(jitter, 0.0f, 1.0f);
	float g = math::clamp(gap, 0.0f, 0.45f);
	float b = math::clamp(bevel, 0.0f, 0.45f);

	PatVoronoiHit hit = pat_voronoi_query(pos * sc, jit, seed);
	float border = math::max(hit.d2 - hit.d1, 0.0f);

	float mask = g > 1e-5f ? kmath::smoothstep_f(g * 0.5f, g, border) : 1.0f;
	float edge_dist = math::clamp((border - g) / math::max(1.0f - g, 1e-4f), 0.0f, 1.0f);
	float bevel_profile = b > 1e-5f ? kmath::smoothstep_f(g, g + b, border) : mask;

	float cell_id = pat_hash3_f32(hit.cell_x, hit.cell_y, hit.cell_z, seed + 199u);
	float h_var = pat_hash3_f32(hit.cell_x, hit.cell_y, hit.cell_z, seed + 257u);
	float raw_tilt = pat_cell_slope(hit.cell_x, hit.cell_y, hit.cell_z, hit.offset, seed);
	float tilt = math::clamp(raw_tilt * mask, -1.0f, 1.0f);

	float dome = 0.90f + 0.10f * edge_dist;
	float cell_h = math::clamp((0.76f + 0.20f * h_var) * dome + raw_tilt * 0.08f, 0.15f, 1.0f);
	float height = math::clamp(bevel_profile * cell_h, 0.0f, 1.0f);

	return {
		.height = height,
		.mask = math::clamp(mask, 0.0f, 1.0f),
		.cell_id = math::clamp(cell_id, 0.0f, 1.0f),
		.edge_dist = edge_dist,
		.tilt = tilt,
		.local_u = math::clamp(0.5f + hit.offset.x * 0.85f, 0.0f, 1.0f),
		.local_v = math::clamp(0.5f + hit.offset.z * 0.85f, 0.0f, 1.0f),
	};
}

<*
 Evaluate triplanar staggered wood planks with per-plank offset 3D wood grain.

 @param pos : "3D sample position"
 @param normal : "Surface normal controlling triplanar projection"
 @param scale : "Plank-width frequency (planks per unit; values `<= 0` fall back to `1e-4`)"
 @param ratio : "Plank length-to-width ratio (`<= 0` defaults to `5.0`)"
 @param stagger : "Per-row butt-joint stagger fraction"
 @param gap : "Seam gap width clamped to `[0, 0.45]`"
 @param bevel : "Plank edge chamfer width clamped to `[0, 0.45]`"
 @param vary : "Per-plank elevation and planar warp strength clamped to `[0, 1]`"
 @param grain : "Fibrous 3D wood grain micro-relief strength clamped to `[0, 1]`"
 @param seed : "Deterministic hash seed"

 @return "Multi-output pattern sample with plank seams, grain height, board ID, and tilt"
*>
fn PatternSample planks3(
	Vec3f pos,
	Vec3f normal,
	float scale,
	float ratio,
	float stagger,
	float gap,
	float bevel,
	float vary,
	float grain,
	uint seed = 0)
{
	float sc = math::max(scale, 1e-4f);
	float r = ratio > 1e-4f ? math::max(ratio, 0.2f) : 5.0f;
	float g = math::clamp(gap, 0.0f, 0.45f);
	float b = math::clamp(bevel, 0.0f, 0.45f);
	float v_amt = math::clamp(vary, 0.0f, 1.0f);
	float gr_amt = math::clamp(grain, 0.0f, 1.0f);

	Vec3f p = pos * sc;
	Vec3f w = pat_triplanar_weights(normal);

	bool has_x = w.x > 1e-5f;
	bool has_y = w.y > 1e-5f;
	bool has_z = w.z > 1e-5f;

	PatternSample sx;
	PatternSample sy;
	PatternSample sz_sample;
	if (has_x) sx = pat_plank_2d(p.z, p.y, p.x, 0, r, stagger, g, b, v_amt, gr_amt, seed);
	if (has_y) sy = pat_plank_2d(p.x, p.z, p.y, 1, r, stagger, g, b, v_amt, gr_amt, seed);
	if (has_z) sz_sample = pat_plank_2d(p.x, p.y, p.z, 2, r, stagger, g, b, v_amt, gr_amt, seed);

	return pat_combine_triplanar(w, has_x, sx, has_y, sy, has_z, sz_sample);
}

<*
 Evaluate a domain-warped 3D Voronoi fracture crack network.

 @param pos : "3D sample position"
 @param scale : "Fracture cell frequency (`<= 0` falls back to `1e-4`)"
 @param width : "Crack half-falloff width clamped to `[1e-4, 0.5]`"
 @param depth : "Recessed crack depth multiplier clamped to `[0, 1]`"
 @param warp_amt : "FBM domain warp amplitude (`>= 0`)"
 @param octaves : "FBM warp octave count (clamped to `1..8`)"
 @param seed : "Deterministic hash seed"

 @return "Pattern sample where `mask` is `1` inside cracks and `height` recesses by `depth * mask`"
*>
fn PatternSample cracks3(
	Vec3f pos,
	float scale,
	float width,
	float depth,
	float warp_amt,
	int octaves,
	uint seed = 0)
{
	float sc = math::max(scale, 1e-4f);
	float w = math::clamp(width, 1e-4f, 0.5f);
	float d = math::clamp(depth, 0.0f, 1.0f);
	float warp = math::max(warp_amt, 0.0f);
	int oct = math::clamp(octaves, 1, 8);

	Vec3f p = pos * sc;
	if (warp > 1e-5f)
	{
		Vec3f q = {
			kmath::fbm3(p + (Vec3f){ 1.7f, 9.2f, 3.1f }, oct, seed + 17u) - 0.5f,
			kmath::fbm3(p + (Vec3f){ 8.3f, 2.8f, 5.4f }, oct, seed + 53u) - 0.5f,
			kmath::fbm3(p + (Vec3f){ 4.1f, 6.7f, 9.5f }, oct, seed + 97u) - 0.5f,
		};
		p = p + q * (warp * 2.0f);
	}

	PatVoronoiHit hit = pat_voronoi_query(p, 1.0f, seed);
	float border = math::max(hit.d2 - hit.d1, 0.0f);

	float mask = 1.0f - kmath::smoothstep_f(0.0f, w, border);
	float edge_dist = math::clamp(border, 0.0f, 1.0f);

	// Subtle micro-roughness concentrated on the chipped rims bordering each crack.
	float lip = kmath::smoothstep_f(0.0f, w * 0.5f, border)
		* (1.0f - kmath::smoothstep_f(w * 0.5f, w * 2.5f, border));
	float lip_rough = lip > 1e-5f
		? (lip * (kmath::perlin3_01(p * 6.0f, seed + 613u) - 0.5f) * d * 0.12f)
		: 0.0f;
	float height = math::clamp(1.0f - d * mask + lip_rough, 0.0f, 1.0f);

	float cell_id = pat_hash3_f32(hit.cell_x, hit.cell_y, hit.cell_z, seed + 199u);
	float raw_tilt = pat_cell_slope(hit.cell_x, hit.cell_y, hit.cell_z, hit.offset, seed);
	float tilt = math::clamp(raw_tilt * (1.0f - mask), -1.0f, 1.0f);

	return {
		.height = height,
		.mask = math::clamp(mask, 0.0f, 1.0f),
		.cell_id = math::clamp(cell_id, 0.0f, 1.0f),
		.edge_dist = edge_dist,
		.tilt = tilt,
		.local_u = math::clamp(0.5f + hit.offset.x * 0.85f, 0.0f, 1.0f),
		.local_v = math::clamp(0.5f + hit.offset.z * 0.85f, 0.0f, 1.0f),
	};
}

<*
 Evaluate a triplanar variable-length masonry/stonework grid in 3D Y-up space.

 @param pos : "3D sample position"
 @param normal : "Surface normal controlling triplanar projection"
 @param scale : "Course frequency (rows per unit; values `<= 0` fall back to `1e-4`)"
 @param ratio : "Average horizontal-to-vertical brick aspect ratio clamped `>= 0.1`"
 @param min_len : "Minimum relative stone length clamped to `[0.2, 1.0]`"
 @param max_len : "Maximum relative stone length clamped to `[min_len, 2.5]`"
 @param gap : "Uniform mortar width clamped to `[0, 0.45]`"
 @param bevel : "Chamfer transition width from mortar edge to brick face clamped to `[0, 0.45]`"
 @param vary : "Per-stone elevation and planar tilt strength clamped to `[0, 1]`"
 @param seed : "Deterministic hash seed"

 @return "Multi-output pattern sample with per-brick `local_u`/`local_v` in `[0, 1]`"
*>
fn PatternSample uneven_bricks3(
	Vec3f pos,
	Vec3f normal,
	float scale = 4.0f,
	float ratio = 2.0f,
	float min_len = 0.45f,
	float max_len = 1.55f,
	float gap = 0.05f,
	float bevel = 0.08f,
	float vary = 0.25f,
	uint seed = 0)
{
	float sc = math::max(scale, 1e-4f);
	float r = math::max(ratio, 0.1f);
	float lo_l = math::clamp(min_len, 0.2f, 1.0f);
	float hi_l = math::clamp(max_len, lo_l, 2.5f);
	float max_jitter = math::clamp((hi_l - lo_l) / math::max(hi_l + lo_l, 0.01f), 0.0f, 0.42f);
	float g = math::clamp(gap, 0.0f, 0.45f);
	float b = math::clamp(bevel, 0.0f, 0.45f);
	float v_amt = math::clamp(vary, 0.0f, 1.0f);

	Vec3f p = pos * sc;
	Vec3f w = pat_triplanar_weights(normal);

	bool has_x = w.x > 1e-5f;
	bool has_y = w.y > 1e-5f;
	bool has_z = w.z > 1e-5f;

	PatternSample sx;
	PatternSample sy;
	PatternSample sz_sample;
	if (has_x) sx = pat_uneven_bricks_2d(p.z, p.y, 0, r, max_jitter, g, b, v_amt, seed);
	if (has_y) sy = pat_uneven_bricks_2d(p.x, p.z, 1, r, max_jitter, g, b, v_amt, seed);
	if (has_z) sz_sample = pat_uneven_bricks_2d(p.x, p.y, 2, r, max_jitter, g, b, v_amt, seed);

	return pat_combine_triplanar(w, has_x, sx, has_y, sy, has_z, sz_sample);
}

<*
 Evaluate a triplanar woven warp/weft fabric or basket weave pattern in 3D Y-up space.

 @param pos : "3D sample position"
 @param normal : "Surface normal controlling triplanar projection"
 @param scale : "Thread frequency (strands per unit; values `<= 0` fall back to `1e-4`)"
 @param width : "Strand width fraction of a cell clamped to `[0.15, 0.98]`"
 @param stitch : "Cells per over/under span clamped to `1..4` (`1` plain weave, `2` basket)"
 @param bevel : "Cross-section rounding width clamped to `[0, 0.5]`"
 @param vary : "Per-strand elevation variation strength clamped to `[0, 1]`"
 @param seed : "Deterministic hash seed"

 @return "Multi-output pattern sample with arched strands, open gaps, and strand-aligned local UVs"
*>
fn PatternSample weave_grid3(
	Vec3f pos,
	Vec3f normal,
	float scale = 12.0f,
	float width = 0.72f,
	int stitch = 1,
	float bevel = 0.25f,
	float vary = 0.15f,
	uint seed = 0)
{
	float sc = math::max(scale, 1e-4f);
	float wd = math::clamp(width, 0.15f, 0.98f);
	int st = math::clamp(stitch, 1, 4);
	float b = math::clamp(bevel, 0.0f, 0.5f);
	float v_amt = math::clamp(vary, 0.0f, 1.0f);

	Vec3f p = pos * sc;
	Vec3f w = pat_triplanar_weights(normal);

	bool has_x = w.x > 1e-5f;
	bool has_y = w.y > 1e-5f;
	bool has_z = w.z > 1e-5f;

	PatternSample sx;
	PatternSample sy;
	PatternSample sz_sample;
	if (has_x) sx = pat_weave_2d(p.z, p.y, 0, 0, wd, st, b, v_amt, seed);
	if (has_y) sy = pat_weave_2d(p.x, p.z, 1, 0, wd, st, b, v_amt, seed);
	if (has_z) sz_sample = pat_weave_2d(p.x, p.y, 2, 0, wd, st, b, v_amt, seed);

	return pat_combine_triplanar(w, has_x, sx, has_y, sy, has_z, sz_sample);
}

// ---------------------------------------------------------------------------
// Seamless 2D-tileable ((X, Z) periodic in [0, 1)) pattern evaluators
// ---------------------------------------------------------------------------

<* Nearest-two 2D periodic jittered Voronoi query result on the `(X, Z)` torus. *>
struct PatVoronoiHit2d @local
{
	float d1;
	float d2;
	int cell_x;
	int cell_z;
	Vec2f offset;
}

<* Evaluate an exact 5x5 periodic 2D Voronoi search on `[0, per)^2` for jitter in `[0, 1]`. *>
fn PatVoronoiHit2d pat_voronoi_query_tile(float u, float v, int per, float jitter, uint seed) @local
{
	int ix = (int)math::floor(u);
	int iz = (int)math::floor(v);
	float f1_sq = 1e9f;
	float f2_sq = 1e9f;
	int best_wx = kmath::wrap_period_i(ix, per);
	int best_wz = kmath::wrap_period_i(iz, per);
	Vec2f best_off = { 0.0f, 0.0f };

	// Both F1 and F2 lie within sqrt(2) of any query point, so a 5x5 search is exact on the torus.
	for (int dz = -2; dz <= 2; dz++)
	{
		int cz = iz + dz;
		int wz = kmath::wrap_period_i(cz, per);
		for (int dx = -2; dx <= 2; dx++)
		{
			int cx = ix + dx;
			int wx = kmath::wrap_period_i(cx, per);
			float px = (float)cx + 0.5f + (pat_hash3_f32(wx, 0, wz, seed + 11u) - 0.5f) * jitter;
			float pz = (float)cz + 0.5f + (pat_hash3_f32(wx, 0, wz, seed + 73u) - 0.5f) * jitter;
			Vec2f off = { u - px, v - pz };
			float d2 = off.dot(off);
			if (d2 < f1_sq)
			{
				f2_sq = f1_sq;
				f1_sq = d2;
				best_wx = wx;
				best_wz = wz;
				best_off = off;
			}
			else if (d2 < f2_sq)
			{
				f2_sq = d2;
			}
		}
	}

	return {
		.d1 = math::sqrt(f1_sq),
		.d2 = math::sqrt(f2_sq),
		.cell_x = best_wx,
		.cell_z = best_wz,
		.offset = best_off,
	};
}

<* Compute a deterministic per-cell 2D planar slope in `[-1, 1]` from a wrapped cell offset. *>
fn float pat_cell_slope_2d(int wx, int wz, Vec2f offset, uint seed) @local @inline
{
	Vec2f dir = {
		pat_hash3_f32(wx, 0, wz, seed + 311u) * 2.0f - 1.0f,
		pat_hash3_f32(wx, 0, wz, seed + 409u) * 2.0f - 1.0f,
	};
	float len_sq = dir.dot(dir);
	if (len_sq > 1e-12f)
	{
		dir = dir / math::sqrt(len_sq);
	}
	else
	{
		dir = { 1.0f, 0.0f };
	}
	return math::clamp(offset.dot(dir) * 1.4f, -1.0f, 1.0f);
}

<*
 Evaluate a seamless 2D-tileable (`(u=pos.x, v=pos.z)` periodic modulo 1) tile/brick grid.

 Snaps row count to an integer (even when `abs(stagger) > 0.01` so running-bond stagger wraps
 cleanly across tile borders) and column count to `max(1, round(rows / ratio))`.

 @param pos : "Sample coordinate (uses `pos.x` and `pos.z` modulo 1)"
 @param scale : "Target row count across `[0, 1)` (snapped to a positive integer)"
 @param ratio : "Target horizontal-to-vertical tile aspect ratio"
 @param stagger : "Per-row horizontal offset fraction (`0.0` grid, `0.5` running bond)"
 @param gap : "Recessed mortar/seam width clamped to `[0, 0.45]`"
 @param bevel : "Chamfer transition width from gap edge to tile face clamped to `[0, 0.45]`"
 @param vary : "Per-tile elevation and planar tilt strength clamped to `[0, 1]`"
 @param seed : "Deterministic hash seed"

 @return "Periodic multi-output pattern sample clamped to documented ranges"
*>
fn PatternSample tile_grid_tile(
	Vec3f pos,
	float scale,
	float ratio,
	float stagger,
	float gap,
	float bevel,
	float vary,
	uint seed = 0)
{
	float sc = math::max(scale, 1e-4f);
	float r = math::max(ratio, 0.05f);
	float g = math::clamp(gap, 0.0f, 0.45f);
	float b = math::clamp(bevel, 0.0f, 0.45f);
	float v_amt = math::clamp(vary, 0.0f, 1.0f);

	int rows = kmath::snap_period(sc);
	if (math::abs(stagger) > 0.01f && (rows & 1) != 0) rows++;
	int cols = math::clamp((int)math::round((float)rows / r), 1, 65536);
	float eff_ratio = (float)rows / (float)cols;

	float ux = kmath::fract_f(pos.x);
	float uz = kmath::fract_f(pos.z);

	float v_scaled = uz * (float)rows;
	int row = (int)math::floor(v_scaled);
	float fv = v_scaled - (float)row;
	int wrow = kmath::wrap_period_i(row, rows);

	float shift = kmath::fract_f((float)wrow * stagger);
	float col_coord = ux * (float)cols + shift;
	int col = (int)math::floor(col_coord);
	float fu = col_coord - (float)col;
	int wcol = kmath::wrap_period_i(col, cols);

	float du_phys = math::min(fu, 1.0f - fu) * eff_ratio;
	float dv = math::min(fv, 1.0f - fv);
	float d = math::min(du_phys, dv);
	float d_max = math::min(0.5f, 0.5f * eff_ratio);

	float half_gap = math::min(g * 0.5f, d_max * 0.9f);
	float bevel_w = math::min(b, math::max(d_max - half_gap, 0.0f));

	float mask = 1.0f;
	if (half_gap > 1e-5f)
	{
		float aa = math::min(half_gap * 0.2f, 0.004f);
		mask = kmath::smoothstep_f(half_gap - aa, half_gap + aa, d);
	}
	float profile = bevel_w > 1e-5f ? kmath::smoothstep_f(half_gap, half_gap + bevel_w, d) : mask;
	float edge_dist = math::clamp((d - half_gap) / math::max(d_max - half_gap, 1e-5f), 0.0f, 1.0f);

	float cell_id = pat_hash2_f32(wcol, wrow, 1, seed + 17u);
	float h_rand = pat_hash2_f32(wcol, wrow, 1, seed + 53u);
	float tx_rand = pat_hash2_f32(wcol, wrow, 1, seed + 97u) * 2.0f - 1.0f;
	float ty_rand = pat_hash2_f32(wcol, wrow, 1, seed + 149u) * 2.0f - 1.0f;

	float lu = fu * 2.0f - 1.0f;
	float lv = fv * 2.0f - 1.0f;
	float raw_tilt = (lu * tx_rand + lv * ty_rand) * 0.5f;
	float tilt = math::clamp(raw_tilt * v_amt, -1.0f, 1.0f) * mask;

	float base_elev = 1.0f - v_amt * 0.35f * (1.0f - h_rand);
	float tile_h = math::clamp(base_elev + raw_tilt * v_amt * 0.12f, 0.1f, 1.0f);
	float height = math::clamp(profile * tile_h, 0.0f, 1.0f);

	return {
		.height = height,
		.mask = math::clamp(mask, 0.0f, 1.0f),
		.cell_id = math::clamp(cell_id, 0.0f, 1.0f),
		.edge_dist = edge_dist,
		.tilt = math::clamp(tilt, -1.0f, 1.0f),
		.local_u = math::clamp(fu, 0.0f, 1.0f),
		.local_v = math::clamp(fv, 0.0f, 1.0f),
	};
}

<*
 Evaluate a seamless 2D-tileable (`(u=pos.x, v=pos.z)` periodic modulo 1) jittered Voronoi pattern.

 @param pos : "Sample coordinate (uses `pos.x` and `pos.z` modulo 1)"
 @param scale : "Cell repeat frequency snapped to `max(1, round(scale))`"
 @param jitter : "Cell center randomization in `[0, 1]` (`0` square grid, `1` full Voronoi)"
 @param gap : "Inter-cell seam width clamped to `[0, 0.45]`"
 @param bevel : "Cell edge bevel transition width clamped to `[0, 0.45]`"
 @param seed : "Deterministic hash seed"

 @return "Periodic multi-output pattern sample with wrapped cell IDs and smooth seams"
*>
fn PatternSample voronoi_tile(
	Vec3f pos,
	float scale,
	float jitter,
	float gap,
	float bevel,
	uint seed = 0)
{
	int per = kmath::snap_period(scale);
	float fper = (float)per;
	float jit = math::clamp(jitter, 0.0f, 1.0f);
	float g = math::clamp(gap, 0.0f, 0.45f);
	float b = math::clamp(bevel, 0.0f, 0.45f);

	float u = kmath::fract_f(pos.x) * fper;
	float v = kmath::fract_f(pos.z) * fper;
	PatVoronoiHit2d hit = pat_voronoi_query_tile(u, v, per, jit, seed);
	float border = math::max(hit.d2 - hit.d1, 0.0f);

	float mask = g > 1e-5f ? kmath::smoothstep_f(g * 0.5f, g, border) : 1.0f;
	float edge_dist = math::clamp((border - g) / math::max(1.0f - g, 1e-4f), 0.0f, 1.0f);
	float bevel_profile = b > 1e-5f ? kmath::smoothstep_f(g, g + b, border) : mask;

	float cell_id = pat_hash3_f32(hit.cell_x, 0, hit.cell_z, seed + 199u);
	float h_var = pat_hash3_f32(hit.cell_x, 0, hit.cell_z, seed + 257u);
	float raw_tilt = pat_cell_slope_2d(hit.cell_x, hit.cell_z, hit.offset, seed);
	float tilt = math::clamp(raw_tilt * mask, -1.0f, 1.0f);

	float dome = 0.90f + 0.10f * edge_dist;
	float cell_h = math::clamp((0.76f + 0.20f * h_var) * dome + raw_tilt * 0.08f, 0.15f, 1.0f);
	float height = math::clamp(bevel_profile * cell_h, 0.0f, 1.0f);

	return {
		.height = height,
		.mask = math::clamp(mask, 0.0f, 1.0f),
		.cell_id = math::clamp(cell_id, 0.0f, 1.0f),
		.edge_dist = edge_dist,
		.tilt = tilt,
		.local_u = math::clamp(0.5f + hit.offset.x * 0.85f, 0.0f, 1.0f),
		.local_v = math::clamp(0.5f + hit.offset.y * 0.85f, 0.0f, 1.0f),
	};
}

<*
 Evaluate seamless 2D-tileable (`(u=pos.x, v=pos.z)` periodic modulo 1) staggered wood planks.

 Wraps plank rows and columns across integer periods with periodic anisotropic wood grain
 decorrelated per board.

 @param pos : "Sample coordinate (uses `pos.x` and `pos.z` modulo 1)"
 @param scale : "Target plank-row count across `[0, 1)` (snapped to an integer)"
 @param ratio : "Plank length-to-width ratio (`<= 0` defaults to `5.0`)"
 @param stagger : "Per-row butt-joint stagger fraction"
 @param gap : "Seam gap width clamped to `[0, 0.45]`"
 @param bevel : "Plank edge chamfer width clamped to `[0, 0.45]`"
 @param vary : "Per-plank elevation and warp strength clamped to `[0, 1]`"
 @param grain : "Periodic fibrous wood grain micro-relief strength clamped to `[0, 1]`"
 @param seed : "Deterministic hash seed"

 @return "Periodic multi-output pattern sample with plank seams, grain height, board ID, and tilt"
*>
fn PatternSample planks_tile(
	Vec3f pos,
	float scale,
	float ratio,
	float stagger,
	float gap,
	float bevel,
	float vary,
	float grain,
	uint seed = 0)
{
	float sc = math::max(scale, 1e-4f);
	float r = ratio > 1e-4f ? math::max(ratio, 0.2f) : 5.0f;
	float g = math::clamp(gap, 0.0f, 0.45f);
	float b = math::clamp(bevel, 0.0f, 0.45f);
	float v_amt = math::clamp(vary, 0.0f, 1.0f);
	float gr_amt = math::clamp(grain, 0.0f, 1.0f);

	int rows = kmath::snap_period(sc);
	if (math::abs(stagger) > 0.01f && (rows & 1) != 0) rows++;
	int cols = math::clamp((int)math::round((float)rows / r), 1, 65536);
	float eff_ratio = (float)rows / (float)cols;

	float ux = kmath::fract_f(pos.x);
	float uz = kmath::fract_f(pos.z);

	float v_scaled = uz * (float)rows;
	int row = (int)math::floor(v_scaled);
	float fv = v_scaled - (float)row;
	int wrow = kmath::wrap_period_i(row, rows);

	float shift = kmath::fract_f((float)wrow * stagger);
	float col_coord = ux * (float)cols + shift;
	int col = (int)math::floor(col_coord);
	float fu = col_coord - (float)col;
	int wcol = kmath::wrap_period_i(col, cols);

	float du_phys = math::min(fu, 1.0f - fu) * eff_ratio;
	float dv = math::min(fv, 1.0f - fv);
	float d = math::min(du_phys, dv);
	float d_max = math::min(0.5f, 0.5f * eff_ratio);

	float half_gap = math::min(g * 0.5f, d_max * 0.9f);
	float bevel_w = math::min(b, math::max(d_max - half_gap, 0.0f));

	float mask = 1.0f;
	if (half_gap > 1e-5f)
	{
		float aa = math::min(half_gap * 0.2f, 0.004f);
		mask = kmath::smoothstep_f(half_gap - aa, half_gap + aa, d);
	}
	float profile = bevel_w > 1e-5f ? kmath::smoothstep_f(half_gap, half_gap + bevel_w, d) : mask;
	float edge_dist = math::clamp((d - half_gap) / math::max(d_max - half_gap, 1e-5f), 0.0f, 1.0f);

	float cell_id = pat_hash2_f32(wcol, wrow, 1, seed + 23u);
	float h_rand = pat_hash2_f32(wcol, wrow, 1, seed + 61u);
	float tx_rand = pat_hash2_f32(wcol, wrow, 1, seed + 103u) * 2.0f - 1.0f;
	float ty_rand = pat_hash2_f32(wcol, wrow, 1, seed + 157u) * 2.0f - 1.0f;

	float lu = fu * 2.0f - 1.0f;
	float lv = fv * 2.0f - 1.0f;
	float raw_tilt = lu * tx_rand * 0.35f + lv * ty_rand * 0.65f;
	float tilt = math::clamp(raw_tilt * v_amt, -1.0f, 1.0f) * mask;

	float grain_delta = 0.0f;
	if (gr_amt > 1e-5f)
	{
		// Per-board phase offset breaks grain continuity across joints while staying periodic along X.
		Vec3f grain_off = {
			pat_hash2_f32(wcol, wrow, 1, seed + 211u),
			pat_hash2_f32(wcol, wrow, 1, seed + 263u),
			pat_hash2_f32(wcol, wrow, 1, seed + 317u),
		};
		Vec3f gp = { ux + grain_off.x, pos.y + grain_off.y, uz + grain_off.z };
		float gx_ring = (float)math::clamp(cols, 1, 256);
		float gz_ring = (float)math::clamp(rows * 4, 4, 1024);
		float ring_warp = kmath::fbm_aniso3_tile(gp, { gx_ring, gx_ring, gz_ring }, 3, seed + 401u);
		float rings = 0.5f + 0.5f * math::sin((fv * 6.0f + grain_off.z * 3.0f + ring_warp * 3.5f) * (float)math::TAU);

		float gx_fib = (float)math::clamp(cols * 2, 2, 512);
		float gz_fib = (float)math::clamp(rows * 14, 12, 2048);
		float fibers = kmath::fbm_aniso3_tile(gp, { gx_fib, gx_fib, gz_fib }, 3, seed + 503u);
		float grain_signed = (rings * 0.55f + fibers * 0.45f) * 2.0f - 1.0f;
		grain_delta = grain_signed * gr_amt * 0.14f;
	}

	float base_elev = 1.0f - v_amt * 0.25f * (1.0f - h_rand);
	float plank_h = math::clamp(base_elev + raw_tilt * v_amt * 0.08f + grain_delta, 0.1f, 1.0f);
	float height = math::clamp(profile * plank_h, 0.0f, 1.0f);

	return {
		.height = height,
		.mask = math::clamp(mask, 0.0f, 1.0f),
		.cell_id = math::clamp(cell_id, 0.0f, 1.0f),
		.edge_dist = edge_dist,
		.tilt = math::clamp(tilt, -1.0f, 1.0f),
		.local_u = math::clamp(fu, 0.0f, 1.0f),
		.local_v = math::clamp(fv, 0.0f, 1.0f),
	};
}

<*
 Evaluate a seamless 2D-tileable (`(u=pos.x, v=pos.z)` periodic modulo 1) domain-warped Voronoi fracture network.

 @param pos : "Sample coordinate (uses `pos.x` and `pos.z` modulo 1)"
 @param scale : "Fracture cell repeat frequency snapped to a positive integer"
 @param width : "Crack half-falloff width clamped to `[1e-4, 0.5]`"
 @param depth : "Recessed crack depth multiplier clamped to `[0, 1]`"
 @param warp_amt : "Periodic FBM domain warp amplitude (`>= 0`)"
 @param octaves : "FBM warp octave count (clamped to `1..8`)"
 @param seed : "Deterministic hash seed"

 @return "Periodic pattern sample where `mask` is `1` inside cracks and `height` recesses by `depth * mask`"
*>
fn PatternSample cracks_tile(
	Vec3f pos,
	float scale,
	float width,
	float depth,
	float warp_amt,
	int octaves,
	uint seed = 0)
{
	int per = kmath::snap_period(scale);
	float fper = (float)per;
	float w = math::clamp(width, 1e-4f, 0.5f);
	float d = math::clamp(depth, 0.0f, 1.0f);
	float warp = math::max(warp_amt, 0.0f);
	int oct = math::clamp(octaves, 1, 8);

	Vec3f tp = { kmath::fract_f(pos.x), pos.y, kmath::fract_f(pos.z) };
	Vec3f wp = tp;
	if (warp > 1e-5f)
	{
		float amp = (warp * 2.0f) / fper;
		float qx = kmath::fbm3_tile(tp + (Vec3f){ 0.17f, 0.92f, 0.31f }, fper, oct, seed + 17u) - 0.5f;
		float qz = kmath::fbm3_tile(tp + (Vec3f){ 0.41f, 0.67f, 0.95f }, fper, oct, seed + 97u) - 0.5f;
		wp = { tp.x + qx * amp, tp.y, tp.z + qz * amp };
	}

	float u = kmath::fract_f(wp.x) * fper;
	float v = kmath::fract_f(wp.z) * fper;
	PatVoronoiHit2d hit = pat_voronoi_query_tile(u, v, per, 1.0f, seed);
	float border = math::max(hit.d2 - hit.d1, 0.0f);

	float mask = 1.0f - kmath::smoothstep_f(0.0f, w, border);
	float edge_dist = math::clamp(border, 0.0f, 1.0f);

	float lip = kmath::smoothstep_f(0.0f, w * 0.5f, border)
		* (1.0f - kmath::smoothstep_f(w * 0.5f, w * 2.5f, border));
	float lip_rough = lip > 1e-5f
		? (lip * (kmath::perlin3_01_tile(wp, fper * 6.0f, seed + 613u) - 0.5f) * d * 0.12f)
		: 0.0f;
	float height = math::clamp(1.0f - d * mask + lip_rough, 0.0f, 1.0f);

	float cell_id = pat_hash3_f32(hit.cell_x, 0, hit.cell_z, seed + 199u);
	float raw_tilt = pat_cell_slope_2d(hit.cell_x, hit.cell_z, hit.offset, seed);
	float tilt = math::clamp(raw_tilt * (1.0f - mask), -1.0f, 1.0f);

	return {
		.height = height,
		.mask = math::clamp(mask, 0.0f, 1.0f),
		.cell_id = math::clamp(cell_id, 0.0f, 1.0f),
		.edge_dist = edge_dist,
		.tilt = tilt,
		.local_u = math::clamp(0.5f + hit.offset.x * 0.85f, 0.0f, 1.0f),
		.local_v = math::clamp(0.5f + hit.offset.y * 0.85f, 0.0f, 1.0f),
	};
}

<*
 Evaluate a seamless 2D-tileable (`(u=pos.x, v=pos.z)` periodic modulo 1) variable-length masonry grid.

 Snaps course count and column count to positive integers and wraps jittered vertical joints
 modulo `cols` for exact periodicity on all 7 output channels.

 @param pos : "Sample coordinate (uses `pos.x` and `pos.z` modulo 1)"
 @param scale : "Target course count across `[0, 1)` (snapped to a positive integer)"
 @param ratio : "Target average brick aspect ratio clamped `>= 0.1`"
 @param min_len : "Minimum relative stone length clamped to `[0.2, 1.0]`"
 @param max_len : "Maximum relative stone length clamped to `[min_len, 2.5]`"
 @param gap : "Uniform mortar width clamped to `[0, 0.45]`"
 @param bevel : "Chamfer transition width from mortar edge to brick face clamped to `[0, 0.45]`"
 @param vary : "Per-stone elevation and planar tilt strength clamped to `[0, 1]`"
 @param seed : "Deterministic hash seed"

 @return "Periodic multi-output pattern sample with exact wrap on all fields"
*>
fn PatternSample uneven_bricks_tile(
	Vec3f pos,
	float scale = 4.0f,
	float ratio = 2.0f,
	float min_len = 0.45f,
	float max_len = 1.55f,
	float gap = 0.05f,
	float bevel = 0.08f,
	float vary = 0.25f,
	uint seed = 0)
{
	float sc = math::max(scale, 1e-4f);
	float r = math::max(ratio, 0.1f);
	float lo_l = math::clamp(min_len, 0.2f, 1.0f);
	float hi_l = math::clamp(max_len, lo_l, 2.5f);
	float max_jitter = math::clamp((hi_l - lo_l) / math::max(hi_l + lo_l, 0.01f), 0.0f, 0.42f);
	float g = math::clamp(gap, 0.0f, 0.45f);
	float b = math::clamp(bevel, 0.0f, 0.45f);
	float v_amt = math::clamp(vary, 0.0f, 1.0f);

	int rows = kmath::snap_period(sc);
	int cols = math::max(1, kmath::snap_period(sc / r));
	float eff_ratio = (float)rows / (float)cols;
	float fcols = (float)cols;

	float ux = kmath::fract_f(pos.x);
	float uz = kmath::fract_f(pos.z);

	float v_scaled = uz * (float)rows;
	int row = (int)math::floor(v_scaled);
	float fv = v_scaled - (float)row;
	int wrow = kmath::wrap_period_i(row, rows);

	float shift = pat_hash2_f32(wrow, 0, 1, seed + 13u);
	float u_raw = ux * fcols + shift;
	float u_shifted = u_raw - math::floor(u_raw / fcols) * fcols;
	if (u_shifted < 0.0f || u_shifted >= fcols) u_shifted = 0.0f;

	return pat_uneven_bricks_eval(u_shifted, fv, wrow, 1, cols, eff_ratio, max_jitter, g, b, v_amt, seed);
}

<*
 Evaluate a seamless 2D-tileable (`(u=pos.x, v=pos.z)` periodic modulo 1) warp/weft weave pattern.

 Snaps the repeat period to a positive multiple of `2 * stitch` so over/under parity wraps
 seamlessly across tile edges with zero discontinuity.

 @param pos : "Sample coordinate (uses `pos.x` and `pos.z` modulo 1)"
 @param scale : "Target thread count across `[0, 1)` (snapped to a multiple of `2 * stitch`)"
 @param width : "Strand width fraction of a cell clamped to `[0.15, 0.98]`"
 @param stitch : "Cells per over/under span clamped to `1..4` (`1` plain weave, `2` basket)"
 @param bevel : "Cross-section rounding width clamped to `[0, 0.5]`"
 @param vary : "Per-strand elevation variation strength clamped to `[0, 1]`"
 @param seed : "Deterministic hash seed"

 @return "Periodic multi-output pattern sample with exact wrap on all fields"
*>
fn PatternSample weave_grid_tile(
	Vec3f pos,
	float scale = 12.0f,
	float width = 0.72f,
	int stitch = 1,
	float bevel = 0.25f,
	float vary = 0.15f,
	uint seed = 0)
{
	float sc = math::max(scale, 1e-4f);
	float wd = math::clamp(width, 0.15f, 0.98f);
	int st = math::clamp(stitch, 1, 4);
	float b = math::clamp(bevel, 0.0f, 0.5f);
	float v_amt = math::clamp(vary, 0.0f, 1.0f);

	int step = 2 * st;
	int raw_per = kmath::snap_period(sc);
	int per = math::max(1, (raw_per + st) / step) * step;
	float fper = (float)per;

	float u = kmath::fract_f(pos.x) * fper;
	float v = kmath::fract_f(pos.z) * fper;
	return pat_weave_2d(u, v, 1, per, wd, st, b, v_amt, seed);
}

// ---------------------------------------------------------------------------
// Measured physical PBR metal F0 reflectance swatches
// ---------------------------------------------------------------------------

<*
 Look up a physically measured metallic reflectance (`F0`) display sRGB color by metal name.

 Values match PhysicallyBased.info and the Adobe Substance 3D PBR Guide with `alpha = 1.0`.
 Matching is ASCII case-insensitive and supports `"aluminum"`/`"aluminium"` and
 `"chrome"`/`"chromium"`.

 @param name : "Canonical metal name (e.g. `\"gold\"`, `\"copper\"`, `\"steel\"`)"

 @return "Display sRGB RGBA `F0` color in `[0, 1]` with `a = 1.0`"
 @return? UNKNOWN_METAL_F0
*>
fn Vec4f? metal_f0_color(String name)
{
	if (name.len == 0 || name.len > 16) return UNKNOWN_METAL_F0~;
	char[16] buf;
	for (sz i = 0; i < name.len; i++)
	{
		char c = name[i];
		buf[i] = (c >= 'A' && c <= 'Z') ? (char)(c + ('a' - 'A')) : c;
	}
	String key = (String)buf[:name.len];
	switch (key)
	{
		case "gold":
			return { 255.0f / 255.0f, 227.0f / 255.0f, 157.0f / 255.0f, 1.0f };
		case "copper":
			return { 250.0f / 255.0f, 209.0f / 255.0f, 194.0f / 255.0f, 1.0f };
		case "brass":
			return { 222.0f / 255.0f, 196.0f / 255.0f, 134.0f / 255.0f, 1.0f };
		case "bronze":
			return { 217.0f / 255.0f, 179.0f / 255.0f, 128.0f / 255.0f, 1.0f };
		case "silver":
			return { 252.0f / 255.0f, 250.0f / 255.0f, 245.0f / 255.0f, 1.0f };
		case "aluminum":
		case "aluminium":
			return { 245.0f / 255.0f, 246.0f / 255.0f, 246.0f / 255.0f, 1.0f };
		case "chrome":
		case "chromium":
			return { 214.0f / 255.0f, 217.0f / 255.0f, 220.0f / 255.0f, 1.0f };
		case "steel":
			return { 204.0f / 255.0f, 207.0f / 255.0f, 210.0f / 255.0f, 1.0f };
		case "iron":
			return { 197.0f / 255.0f, 199.0f / 255.0f, 200.0f / 255.0f, 1.0f };
		case "titanium":
			return { 196.0f / 255.0f, 191.0f / 255.0f, 184.0f / 255.0f, 1.0f };
		default:
			return UNKNOWN_METAL_F0~;
	}
}

// ---------------------------------------------------------------------------
// Atomic value & color filters
// ---------------------------------------------------------------------------

<*
 Remap a scalar through input black/white points, midtone gamma (`pow(t, 1 / gamma)`),
 and output levels.

 @param v : "Input scalar value"
 @param in_low : "Input black point"
 @param in_high : "Input white point (thresholds safely when `<= in_low`)"
 @param gamma : "Midtone gamma clamped `>= 0.01` (`> 1` lifts midtones, `< 1` darkens)"
 @param out_low : "Output value mapped from input black"
 @param out_high : "Output value mapped from input white"

 @return "Remapped scalar clamped to `[0, 1]`"
*>
fn float levels_f(float v, float in_low, float in_high, float gamma, float out_low, float out_high)
{
	float span = in_high - in_low;
	float t;
	if (span <= 1e-6f)
	{
		t = v >= in_low ? 1.0f : 0.0f;
	}
	else
	{
		t = math::clamp((v - in_low) / span, 0.0f, 1.0f);
	}

	float g = math::max(gamma, 0.01f);
	float shaped = t;
	if (t > 0.0f && t < 1.0f && math::abs(g - 1.0f) > 1e-6f)
	{
		shaped = math::pow(t, 1.0f / g);
	}
	return math::clamp(kmath::lerp_f(out_low, out_high, shaped), 0.0f, 1.0f);
}

<*
 Substance-style Histogram Scan that grows a mask smoothly from black (`pos=0`) to
 white (`pos=1`) with adjustable edge hardness (`contrast`).

 @param v : "Input grayscale value"
 @param pos : "Coverage position in `[0, 1]` (`0` all black, `1` all white)"
 @param contrast : "Transition sharpness in `[0, 1]` (`0` full-range linear, `1` binary threshold)"

 @return "Scanned mask value in `[0, 1]`"
*>
fn float hist_scan_f(float v, float pos, float contrast)
{
	float p = math::clamp(pos, 0.0f, 1.0f);
	if (p <= 1e-6f) return 0.0f;
	if (p >= 1.0f - 1e-6f) return 1.0f;

	float c = math::clamp(contrast, 0.0f, 1.0f);
	float r = 1.0f - c;
	float lo = (1.0f - p) * (1.0f + r) - r;
	if (r < 1e-5f) return kmath::step_f(lo, v);
	return math::clamp((v - lo) / r, 0.0f, 1.0f);
}

<*
 Substance-style Histogram Range that compresses a `[0, 1]` input around `pos` with width `range`.

 @param v : "Input grayscale value"
 @param pos : "Target center value"
 @param range : "Output dynamic range width clamped to `[0, 1]`"

 @return "Compressed value clamped to `[0, 1]`"
*>
fn float hist_range_f(float v, float pos, float range) @inline
{
	return math::clamp(pos + (math::clamp(v, 0.0f, 1.0f) - 0.5f) * math::clamp(range, 0.0f, 1.0f), 0.0f, 1.0f);
}

<* Compute Fritsch-Carlson monotonic cubic tangent at knot `k`. *>
fn float pat_pchip_slope(CurvePoint[] stops, sz k) @local
{
	sz n = stops.len;
	if (k == 0)
	{
		float h_next = stops[1].x - stops[0].x;
		return h_next > 1e-6f ? (stops[1].y - stops[0].y) / h_next : 0.0f;
	}
	if (k == n - 1)
	{
		float h_prev = stops[k].x - stops[k - 1].x;
		return h_prev > 1e-6f ? (stops[k].y - stops[k - 1].y) / h_prev : 0.0f;
	}

	float h_prev = stops[k].x - stops[k - 1].x;
	float h_next = stops[k + 1].x - stops[k].x;
	if (h_prev <= 1e-6f || h_next <= 1e-6f) return 0.0f;

	float d_prev = (stops[k].y - stops[k - 1].y) / h_prev;
	float d_next = (stops[k + 1].y - stops[k].y) / h_next;
	if (d_prev * d_next <= 0.0f) return 0.0f;

	float w1 = 2.0f * h_next + h_prev;
	float w2 = h_next + 2.0f * h_prev;
	return (w1 + w2) / (w1 / d_prev + w2 / d_next);
}

<*
 Remap a scalar through sorted curve control points using overshoot-free monotonic
 cubic Hermite interpolation (reduces to exact linear for 2 or collinear points).

 @param v : "Input scalar value"
 @param [in] stops : "Control points sorted ascending by `x` (0 returns clamped `v`, 1 returns constant)"

 @return "Remapped value clamped to `[0, 1]`"
*>
fn float curve_remap_f(float v, CurvePoint[] stops)
{
	sz n = stops.len;
	if (n == 0) return math::clamp(v, 0.0f, 1.0f);
	if (n == 1) return math::clamp(stops[0].y, 0.0f, 1.0f);
	if (v <= stops[0].x) return math::clamp(stops[0].y, 0.0f, 1.0f);
	if (v >= stops[n - 1].x) return math::clamp(stops[n - 1].y, 0.0f, 1.0f);

	sz seg = n - 2;
	for (sz i = 0; i < n - 1; i++)
	{
		if (v <= stops[i + 1].x)
		{
			seg = i;
			break;
		}
	}

	CurvePoint a = stops[seg];
	CurvePoint b = stops[seg + 1];
	float h = b.x - a.x;
	if (h <= 1e-6f) return math::clamp(b.y, 0.0f, 1.0f);

	float d = (b.y - a.y) / h;
	if (math::abs(d) <= 1e-8f) return math::clamp(a.y, 0.0f, 1.0f);

	float m0 = pat_pchip_slope(stops, seg);
	float m1 = pat_pchip_slope(stops, seg + 1);

	// Fritsch-Carlson radius bound prevents cubic overshoot on strongly uneven knot spacing.
	float alpha = m0 / d;
	float beta = m1 / d;
	float r2 = alpha * alpha + beta * beta;
	if (r2 > 9.0f)
	{
		float tau = 3.0f / math::sqrt(r2);
		m0 = tau * alpha * d;
		m1 = tau * beta * d;
	}

	float t = math::clamp((v - a.x) / h, 0.0f, 1.0f);
	float t2 = t * t;
	float t3 = t2 * t;
	float val = (2.0f * t3 - 3.0f * t2 + 1.0f) * a.y
		+ (t3 - 2.0f * t2 + t) * h * m0
		+ (-2.0f * t3 + 3.0f * t2) * b.y
		+ (t3 - t2) * h * m1;
	return math::clamp(val, 0.0f, 1.0f);
}

<*
 Sample a multi-stop RGBA color gradient with linear interpolation and clamped endpoints.

 @param t : "Lookup coordinate along the ramp"
 @param [in] stops : "Color stops sorted ascending by `pos` (empty returns opaque black)"

 @return "Interpolated RGBA color"
*>
fn Vec4f eval_gradient(float t, GradientStop[] stops)
{
	sz n = stops.len;
	if (n == 0) return { 0.0f, 0.0f, 0.0f, 1.0f };
	if (n == 1) return stops[0].color;
	if (t <= stops[0].pos) return stops[0].color;
	if (t >= stops[n - 1].pos) return stops[n - 1].color;

	for (sz i = 0; i < n - 1; i++)
	{
		if (t <= stops[i + 1].pos)
		{
			float span = stops[i + 1].pos - stops[i].pos;
			if (span <= 1e-6f) return stops[i + 1].color;
			float u = math::clamp((t - stops[i].pos) / span, 0.0f, 1.0f);
			return stops[i].color + (stops[i + 1].color - stops[i].color) * u;
		}
	}
	return stops[n - 1].color;
}

<* Convert a single HSL hue sector offset into an RGB channel. *>
fn float pat_hue_to_rgb(float p, float q, float t) @local @inline
{
	float tt = kmath::fract_f(t);
	if (tt < 1.0f / 6.0f) return p + (q - p) * 6.0f * tt;
	if (tt < 0.5f) return q;
	if (tt < 2.0f / 3.0f) return p + (q - p) * (2.0f / 3.0f - tt) * 6.0f;
	return p;
}

<*
 Convert RGB color in `[0, 1]` to normalized HSL `(hue, saturation, lightness)` in `[0, 1]`.

 @param rgb : "Input RGB color"

 @return "Normalized HSL triple in `[0, 1]`"
*>
fn Vec3f rgb_to_hsl(Vec3f rgb)
{
	float r = math::clamp(rgb.x, 0.0f, 1.0f);
	float g = math::clamp(rgb.y, 0.0f, 1.0f);
	float b = math::clamp(rgb.z, 0.0f, 1.0f);

	float cmax = math::max(r, math::max(g, b));
	float cmin = math::min(r, math::min(g, b));
	float delta = cmax - cmin;
	float l = 0.5f * (cmax + cmin);

	if (delta <= 1e-6f) return { 0.0f, 0.0f, l };

	float denom = 1.0f - math::abs(2.0f * l - 1.0f);
	float s = denom > 1e-6f ? math::clamp(delta / denom, 0.0f, 1.0f) : 0.0f;
	float h;
	if (cmax == r)
	{
		h = (g - b) / delta + (g < b ? 6.0f : 0.0f);
	}
	else if (cmax == g)
	{
		h = (b - r) / delta + 2.0f;
	}
	else
	{
		h = (r - g) / delta + 4.0f;
	}
	return { kmath::fract_f(h / 6.0f), s, l };
}

<*
 Convert normalized HSL `(hue, saturation, lightness)` in `[0, 1]` to RGB in `[0, 1]`.

 @param hsl : "Input HSL triple (`x` hue wraps modulo 1, `y` saturation, `z` lightness)"

 @return "RGB color clamped to `[0, 1]`"
*>
fn Vec3f hsl_to_rgb(Vec3f hsl)
{
	float h = kmath::fract_f(hsl.x);
	float s = math::clamp(hsl.y, 0.0f, 1.0f);
	float l = math::clamp(hsl.z, 0.0f, 1.0f);
	if (s <= 1e-6f) return { l, l, l };

	float q = l < 0.5f ? l * (1.0f + s) : (l + s - l * s);
	float p = 2.0f * l - q;
	return {
		math::clamp(pat_hue_to_rgb(p, q, h + 1.0f / 3.0f), 0.0f, 1.0f),
		math::clamp(pat_hue_to_rgb(p, q, h), 0.0f, 1.0f),
		math::clamp(pat_hue_to_rgb(p, q, h - 1.0f / 3.0f), 0.0f, 1.0f),
	};
}

<*
 Apply additive hue (wrapping), saturation, and lightness shifts to an RGB color.

 @param rgb : "Input RGB color in `[0, 1]`"
 @param hue_shift : "Hue offset in turns (`1.0` = 360 degrees, wraps modulo 1)"
 @param sat_shift : "Additive saturation offset clamped to `[0, 1]`"
 @param light_shift : "Additive lightness offset clamped to `[0, 1]`"

 @return "Adjusted RGB color in `[0, 1]`"
*>
fn Vec3f apply_hsl(Vec3f rgb, float hue_shift, float sat_shift, float light_shift)
{
	Vec3f hsl = rgb_to_hsl(rgb);
	hsl.x = kmath::fract_f(hsl.x + hue_shift);
	hsl.y = math::clamp(hsl.y + sat_shift, 0.0f, 1.0f);
	hsl.z = math::clamp(hsl.z + light_shift, 0.0f, 1.0f);
	return hsl_to_rgb(hsl);
}

// ---------------------------------------------------------------------------
// Blending & physical height blending
// ---------------------------------------------------------------------------

<*
 Blend two normalized `[0, 1]` scalars using `mode`.

 @param mode : "Compositing operator"
 @param base : "Underlying scalar in `[0, 1]`"
 @param top : "Foreground scalar in `[0, 1]`"

 @return "Composited scalar in `[0, 1]`"
*>
fn float blend_scalar(TexBlendMode mode, float base, float top) @inline
{
	float a = math::clamp(base, 0.0f, 1.0f);
	float b = math::clamp(top, 0.0f, 1.0f);
	switch (mode)
	{
		case NORMAL:
			return b;
		case MULTIPLY:
			return a * b;
		case SCREEN:
			return 1.0f - (1.0f - a) * (1.0f - b);
		case OVERLAY:
			return a < 0.5f ? (2.0f * a * b) : (1.0f - 2.0f * (1.0f - a) * (1.0f - b));
		case SOFT_LIGHT:
			// Pegtop smooth soft-light keeps b=0.5 exact identity and stays C-infinity in [0, 1].
			return math::clamp((1.0f - 2.0f * b) * a * a + 2.0f * b * a, 0.0f, 1.0f);
		case ADD:
			return math::clamp(a + b, 0.0f, 1.0f);
		case SUBTRACT:
			return math::clamp(a - b, 0.0f, 1.0f);
		case MIN:
			return math::min(a, b);
		case MAX:
			return math::max(a, b);
	}
}

<*
 Blend two RGB colors channel-wise using `mode`.

 @param mode : "Compositing operator"
 @param base : "Underlying RGB color in `[0, 1]`"
 @param top : "Foreground RGB color in `[0, 1]`"

 @return "Composited RGB color in `[0, 1]`"
*>
fn Vec3f blend_rgb(TexBlendMode mode, Vec3f base, Vec3f top) @inline
{
	return {
		blend_scalar(mode, base.x, top.x),
		blend_scalar(mode, base.y, top.y),
		blend_scalar(mode, base.z, top.z),
	};
}

<*
 Compute a physically grounded height-blend mask weight so overlaid layers settle into
 lower crevices before covering raised ridges.

 @param h_base : "Underlying surface height in `[0, 1]`"
 @param h_top : "Overlay surface height in `[0, 1]`"
 @param mask : "Coverage mask in `[0, 1]` (`0` forces 0, `1` forces 1)"
 @param contrast : "Height boundary sharpness in `[0, 1]` (`1` crispest)"
 @param offset : "Optional height bias added to `h_top` before comparison"

 @return "Height-modulated blend weight in `[0, 1]`"
*>
fn float height_blend_weight(float h_base, float h_top, float mask, float contrast, float offset = 0.0f)
{
	float m = math::clamp(mask, 0.0f, 1.0f);
	if (m <= 1e-6f) return 0.0f;
	if (m >= 1.0f - 1e-6f) return 1.0f;

	float k = math::clamp(1.0f - contrast, 0.01f, 1.0f);
	float ha = math::clamp(h_base, 0.0f, 1.0f);
	float hb = math::clamp(h_top + offset, 0.0f, 1.0f);
	float a = ha + (1.0f - m) * (1.0f + k);
	float b = hb + m * (1.0f + k);
	return kmath::smoothstep_f(-k, k, b - a);
}

<*
 Combine underlying and overlay heights using `mode` and a blend weight `w` in `[0, 1]`.

 @param mode : "Height combination operator"
 @param h_base : "Underlying scalar height"
 @param h_top : "Overlay scalar height"
 @param w : "Blend weight clamped to `[0, 1]` (`0` always preserves `h_base`)"

 @return "Combined scalar height"
*>
fn float apply_height_blend(TexHeightBlendMode mode, float h_base, float h_top, float w) @inline
{
	float t = math::clamp(w, 0.0f, 1.0f);
	switch (mode)
	{
		case REPLACE:
			return kmath::lerp_f(h_base, h_top, t);
		case ADD:
			return h_base + h_top * t;
		case MAX:
			return kmath::lerp_f(h_base, math::max(h_base, h_top), t);
		case MIN:
			return kmath::lerp_f(h_base, math::min(h_base, h_top), t);
	}
}
