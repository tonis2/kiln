<*
 Zero-allocation 2D analytic SDF primitives, boolean/smooth operators, built-in stamp shapes,
 and periodic/triplanar `tiler` & `splatter` scatter generators for kiln's material node graph.

 Every function in this file is deterministic, thread-safe, and performs zero heap
 allocations so scanline texture synthesizers can call them freely from worker threads.
*>
module kiln::tex;

import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned by `parse_stamp_shape` when the stamp shape name is not recognized. *>
excuse UNKNOWN_STAMP_SHAPE;

// ---------------------------------------------------------------------------
// Shared scatter types & built-in stamp enum
// ---------------------------------------------------------------------------

<* Built-in 2D stamp shapes for `tiler` and `splatter` scatter patterns. *>
enum StampShape : char
{
	CIRCLE,
	BOX,
	HEX,
	RING,
	CAPSULE,
	CROSS,
	DOME,
}

<* Per-cell instance transform produced by `eval_scatter_cell` for scatter evaluation. *>
struct ScatterCellXform
{
	<* True when this instance passes density culling and covers the query point. *>
	bool active;
	<* Instance-local coordinates centered around `(0.5, 0.5)`. *>
	Vec2f local_uv;
	<* Deterministic per-instance hash in `[0, 1]`. *>
	float cell_id;
	<* Per-instance height multiplier in `[0.1, 1.0]`. *>
	float height_scale;
	<* Deterministic per-instance planar tilt across the stamp in `[-1, 1]`. *>
	float tilt;
}

<* Shared per-instance scatter tuning passed into internal scatter evaluators. *>
struct ScatterParams @private
{
	float scale;
	float pos_jitter;
	float rot_deg;
	float rot_jitter;
	float scale_jitter;
	float vary;
	float density;
}

<* Prime seed stride between triplanar scatter planes. *>
const uint SCATTER_PLANE_SEED_STEP @private = 3571u;

<* Prime seed stride between overlapping splatter layers. *>
const uint SCATTER_LAYER_SEED_STEP @private = 9973u;

<* Compute deterministic fractional `(u, v)` phase offset for one splatter layer and plane. *>
fn Vec2f scatter_layer_offset(int li, int plane_id, uint seed) @private @inline
{
	return {
		kmath::hash3_f32(li, 0, plane_id, seed + 509u),
		kmath::hash3_f32(0, li, plane_id, seed + 563u),
	};
}

<* Detailed stamp evaluation result used internally by scatter compositors. *>
struct StampDetail @local
{
	float height;
	float mask;
	float edge_dist;
}

// ---------------------------------------------------------------------------
// 2D Analytic SDF Primitives (negative inside, positive outside)
// ---------------------------------------------------------------------------

<*
 Evaluate the exact signed distance to a 2D circle centered at `(cx, cy)`.

 @param p : "2D sample coordinate"
 @param r : "Circle radius clamped `>= 0`"
 @param cx : "Center X coordinate"
 @param cy : "Center Y coordinate"

 @return "Signed distance (negative inside, `0` on boundary, positive outside)"
*>
fn float sd2d_circle(Vec2f p, float r = 0.35f, float cx = 0.5f, float cy = 0.5f)
{
	Vec2f q = p - (Vec2f){ cx, cy };
	return math::sqrt(q.dot(q)) - math::max(r, 0.0f);
}

<*
 Evaluate the exact signed distance to a 2D axis-aligned rounded box centered at `(cx, cy)`.

 @param p : "2D sample coordinate"
 @param w : "Full box width clamped `>= 0`"
 @param h : "Full box height clamped `>= 0`"
 @param round_r : "Corner rounding radius clamped to `[0, min(w, h) / 2]`"
 @param cx : "Center X coordinate"
 @param cy : "Center Y coordinate"

 @return "Signed distance (negative inside, `0` on boundary, positive outside)"
*>
fn float sd2d_box(
	Vec2f p,
	float w = 0.5f,
	float h = 0.5f,
	float round_r = 0.0f,
	float cx = 0.5f,
	float cy = 0.5f)
{
	Vec2f b = { math::max(w, 0.0f) * 0.5f, math::max(h, 0.0f) * 0.5f };
	float rr = math::clamp(round_r, 0.0f, math::min(b.x, b.y));
	Vec2f bi = { b.x - rr, b.y - rr };
	Vec2f q = { math::abs(p.x - cx) - bi.x, math::abs(p.y - cy) - bi.y };
	Vec2f qmax = { math::max(q.x, 0.0f), math::max(q.y, 0.0f) };
	return math::sqrt(qmax.dot(qmax)) + math::min(math::max(q.x, q.y), 0.0f) - rr;
}

<*
 Evaluate the exact signed distance to a regular N-sided polygon centered at `(cx, cy)`.

 Uses exact sector folding into a half-wedge so both interior and exterior distances
 are Euclidean for every side count in `3..16`.

 @param p : "2D sample coordinate"
 @param sides : "Polygon side count clamped to `3..16`"
 @param r : "Circumradius clamped `>= 0`"
 @param round_r : "Corner rounding radius clamped to `[0, apothem]`"
 @param rot_deg : "Counter-clockwise rotation in degrees"
 @param cx : "Center X coordinate"
 @param cy : "Center Y coordinate"

 @return "Signed distance (negative inside, `0` on boundary, positive outside)"
*>
fn float sd2d_polygon(
	Vec2f p,
	int sides = 6,
	float r = 0.35f,
	float round_r = 0.0f,
	float rot_deg = 0.0f,
	float cx = 0.5f,
	float cy = 0.5f)
{
	int n = math::clamp(sides, 3, 16);
	float rad_r = math::max(r, 0.0f);
	float an = (float)math::TAU / (float)n;
	float han = (float)math::PI / (float)n;
	float apothem = rad_r * math::cos(han);

	Vec2f d = p - (Vec2f){ cx, cy };
	float len_sq = d.dot(d);
	if (len_sq <= 1e-16f) return -apothem;

	float rot_rad = (float)kmath::deg_to_rad((double)rot_deg);
	float c = math::cos(rot_rad);
	float s = math::sin(rot_rad);
	Vec2f q = { d.x * c + d.y * s, -d.x * s + d.y * c };

	float a = math::atan2(q.y, q.x);
	float a_fold = math::abs(a - an * math::floor(a / an + 0.5f));
	float len = math::sqrt(len_sq);
	Vec2f pf = { len * math::cos(a_fold), len * math::sin(a_fold) };

	float rr = math::clamp(round_r, 0.0f, apothem);
	float ap_i = apothem - rr;
	float hs_i = ap_i * math::tan(han);

	float dx = pf.x - ap_i;
	if (dx <= 0.0f) return dx - rr;
	float dy = math::max(pf.y - hs_i, 0.0f);
	return math::sqrt(dx * dx + dy * dy) - rr;
}

<*
 Evaluate the exact signed distance to a 2D capsule (stadium) centered at `(cx, cy)`.

 @param p : "2D sample coordinate"
 @param len : "Interior segment length between end-cap centers clamped `>= 0`"
 @param r : "End-cap radius clamped `>= 0`"
 @param rot_deg : "Counter-clockwise rotation in degrees"
 @param cx : "Center X coordinate"
 @param cy : "Center Y coordinate"

 @return "Signed distance (negative inside, `0` on boundary, positive outside)"
*>
fn float sd2d_capsule(
	Vec2f p,
	float len = 0.4f,
	float r = 0.12f,
	float rot_deg = 0.0f,
	float cx = 0.5f,
	float cy = 0.5f)
{
	float rot_rad = (float)kmath::deg_to_rad((double)rot_deg);
	float c = math::cos(rot_rad);
	float s = math::sin(rot_rad);
	Vec2f d = p - (Vec2f){ cx, cy };
	Vec2f q = { d.x * c + d.y * s, -d.x * s + d.y * c };
	float half_len = math::max(len, 0.0f) * 0.5f;
	q.x -= math::clamp(q.x, -half_len, half_len);
	return math::sqrt(q.dot(q)) - math::max(r, 0.0f);
}

<*
 Evaluate the exact signed distance to a 2D annular ring centered at `(cx, cy)`.

 @param p : "2D sample coordinate"
 @param r : "Ring centerline radius clamped `>= 0`"
 @param width : "Total ring band thickness clamped `>= 0`"
 @param cx : "Center X coordinate"
 @param cy : "Center Y coordinate"

 @return "Signed distance (negative inside ring band, positive in center hole and outside)"
*>
fn float sd2d_ring(Vec2f p, float r = 0.35f, float width = 0.08f, float cx = 0.5f, float cy = 0.5f)
{
	Vec2f q = p - (Vec2f){ cx, cy };
	return math::abs(math::sqrt(q.dot(q)) - math::max(r, 0.0f)) - math::max(width, 0.0f) * 0.5f;
}

<*
 Evaluate the exact signed distance to a symmetric 2D plus/cross centered at `(cx, cy)`.

 @param p : "2D sample coordinate"
 @param size : "Arm half-length from center to tip clamped `>= 0`"
 @param arm : "Arm half-width clamped to `[0, size]`"
 @param round_r : "Corner rounding radius clamped to `[0, arm]`"
 @param cx : "Center X coordinate"
 @param cy : "Center Y coordinate"

 @return "Signed distance (negative inside, `0` on boundary, positive outside)"
*>
fn float sd2d_cross(
	Vec2f p,
	float size = 0.4f,
	float arm = 0.12f,
	float round_r = 0.0f,
	float cx = 0.5f,
	float cy = 0.5f)
{
	float half_len = math::max(size, 0.0f);
	float half_arm = math::clamp(arm, 0.0f, half_len);
	float rr = math::clamp(round_r, 0.0f, half_arm);
	float bl = half_len - rr;
	float ba = half_arm - rr;

	// Fold into the primary octant (q.x >= q.y >= 0) where only one arm bounds the exterior.
	Vec2f q = { math::abs(p.x - cx), math::abs(p.y - cy) };
	if (q.y > q.x) q = { q.y, q.x };

	float raw_d;
	if (q.x > bl || q.y > ba)
	{
		float dx = math::max(q.x - bl, 0.0f);
		float dy = math::max(q.y - ba, 0.0f);
		raw_d = math::sqrt(dx * dx + dy * dy);
	}
	else
	{
		float d_tip = bl - q.x;
		float d_side;
		if (q.x >= ba)
		{
			d_side = ba - q.y;
		}
		else
		{
			float dx = ba - q.x;
			float dy = ba - q.y;
			d_side = math::sqrt(dx * dx + dy * dy);
		}
		raw_d = -math::min(d_tip, d_side);
	}
	return raw_d - rr;
}

// ---------------------------------------------------------------------------
// 2D SDF Operators & Display
// ---------------------------------------------------------------------------

<*
 Exact CSG union of two signed distances (`min(a, b)`).

 @param a : "First signed distance"
 @param b : "Second signed distance"

 @return "Combined signed distance"
*>
fn float sd2d_union(float a, float b) @inline => math::min(a, b);

<*
 Exact CSG subtraction of `b` from `a` (`max(a, -b)`).

 @param a : "Base signed distance"
 @param b : "Carved signed distance"

 @return "Combined signed distance"
*>
fn float sd2d_sub(float a, float b) @inline => math::max(a, -b);

<*
 Exact CSG intersection of two signed distances (`max(a, b)`).

 @param a : "First signed distance"
 @param b : "Second signed distance"

 @return "Combined signed distance"
*>
fn float sd2d_intersect(float a, float b) @inline => math::max(a, b);

<*
 C1 quadratic polynomial smooth union of two signed distances.

 @param a : "First signed distance"
 @param b : "Second signed distance"
 @param k : "Blend radius (`<= 1e-6` reduces to exact `min(a, b)`)"

 @return "Smoothly blended minimum distance"
*>
fn float sd2d_smin(float a, float b, float k = 0.05f) @inline
{
	if (k <= 1e-6f) return math::min(a, b);
	float h = math::max(k - math::abs(a - b), 0.0f) / k;
	return math::min(a, b) - h * h * k * 0.25f;
}

<*
 C1 quadratic polynomial smooth intersection of two signed distances (`-sd2d_smin(-a, -b, k)`).

 @param a : "First signed distance"
 @param b : "Second signed distance"
 @param k : "Blend radius (`<= 1e-6` reduces to exact `max(a, b)`)"

 @return "Smoothly blended maximum distance"
*>
fn float sd2d_smax(float a, float b, float k = 0.05f) @inline => -sd2d_smin(-a, -b, k);

<*
 Convert any 2D SDF into an outline/shell of half-thickness `r` (`abs(d) - max(r, 0)`).

 @param d : "Input signed distance"
 @param r : "Outline half-thickness clamped `>= 0`"

 @return "Annular shell signed distance"
*>
fn float sd2d_annular(float d, float r = 0.05f) @inline => math::abs(d) - math::max(r, 0.0f);

<*
 Convert a 2D signed distance into a crisp beveled height profile in `[0, 1]`.

 @param d : "Signed distance (negative inside)"
 @param bevel : "Interior bevel ramp width (`<= 1e-4` renders a sharp antialiased step)"

 @return "Height value in `[0, 1]`"
*>
fn float sd2d_show(float d, float bevel = 0.05f) @inline
{
	return bevel > 1e-4f
		? kmath::smoothstep_f(0.0f, -bevel, d)
		: kmath::smoothstep_f(0.002f, -0.002f, d);
}

// ---------------------------------------------------------------------------
// Built-in Stamp Shapes
// ---------------------------------------------------------------------------

<*
 Parse a built-in stamp shape name (ASCII case-insensitive).

 Recognizes `"circle"`, `"box"`, `"hex"`/`"hexagon"`, `"ring"`, `"capsule"`, `"cross"`, and `"dome"`.

 @param [in] name : "Stamp shape name"

 @return "Parsed `StampShape` enum value"
 @return? UNKNOWN_STAMP_SHAPE
*>
fn StampShape? parse_stamp_shape(String name)
{
	if (name.len == 0 || name.len > 16) return UNKNOWN_STAMP_SHAPE~;
	char[16] buf;
	for (sz i = 0; i < name.len; i++)
	{
		char c = name[i];
		buf[i] = (c >= 'A' && c <= 'Z') ? (char)(c + ('a' - 'A')) : c;
	}
	String key = (String)buf[:name.len];
	switch (key)
	{
		case "circle":
			return CIRCLE;
		case "box":
			return BOX;
		case "hex":
		case "hexagon":
			return HEX;
		case "ring":
			return RING;
		case "capsule":
			return CAPSULE;
		case "cross":
			return CROSS;
		case "dome":
			return DOME;
		default:
			return UNKNOWN_STAMP_SHAPE~;
	}
}

<* Evaluate height, mask, and normalized interior distance for one built-in stamp shape. *>
fn StampDetail sdf2d_eval_stamp_detail(StampShape shape, Vec2f lu_lv, float bevel) @local
{
	float bev = math::max(bevel, 0.0f);
	float d = 0.0f;
	float max_depth = 0.44f;
	float max_bev = 0.44f;

	switch (shape)
	{
		case CIRCLE:
			d = sd2d_circle(lu_lv, 0.44f, 0.5f, 0.5f);
			max_depth = 0.44f;
			max_bev = 0.42f;
		case BOX:
			d = sd2d_box(lu_lv, 0.84f, 0.84f, 0.04f, 0.5f, 0.5f);
			max_depth = 0.42f;
			max_bev = 0.40f;
		case HEX:
			d = sd2d_polygon(lu_lv, 6, 0.45f, 0.02f, 0.0f, 0.5f, 0.5f);
			max_depth = 0.3897f;
			max_bev = 0.37f;
		case RING:
			d = sd2d_ring(lu_lv, 0.34f, 0.14f, 0.5f, 0.5f);
			max_depth = 0.07f;
			max_bev = 0.065f;
		case CAPSULE:
			d = sd2d_capsule(lu_lv, 0.44f, 0.20f, 0.0f, 0.5f, 0.5f);
			max_depth = 0.20f;
			max_bev = 0.19f;
		case CROSS:
			d = sd2d_cross(lu_lv, 0.42f, 0.15f, 0.02f, 0.5f, 0.5f);
			max_depth = 0.15f;
			max_bev = 0.14f;
		case DOME:
			Vec2f q = lu_lv - (Vec2f){ 0.5f, 0.5f };
			float r_norm = math::sqrt(q.dot(q)) / 0.45f;
			if (r_norm >= 1.0f) return { .height = 0.0f, .mask = 0.0f, .edge_dist = 0.0f };
			float dome = math::sqrt(math::max(0.0f, 1.0f - r_norm * r_norm));
			// Soft rim fillet keeps equator gradients finite while preserving the hemispherical crown.
			float rim = bev > 1e-4f
				? kmath::smoothstep_f(1.0f, 1.0f - math::clamp(bev, 0.02f, 0.35f), r_norm)
				: 1.0f;
			return {
				.height = math::clamp(dome * rim, 0.0f, 1.0f),
				.mask = kmath::smoothstep_f(1.0f, 0.985f, r_norm),
				.edge_dist = math::clamp(1.0f - r_norm, 0.0f, 1.0f),
			};
	}

	float eff_bev = math::min(bev, max_bev);
	float h = sd2d_show(d, eff_bev);
	float mask = eff_bev > 1e-4f
		? kmath::smoothstep_f(0.0f, -math::min(eff_bev, 0.004f), d)
		: h;
	float edge_dist = math::clamp(-d / max_depth, 0.0f, 1.0f);
	return {
		.height = math::clamp(h, 0.0f, 1.0f),
		.mask = math::clamp(mask, 0.0f, 1.0f),
		.edge_dist = edge_dist,
	};
}

<*
 Evaluate a built-in stamp shape height in `[0, 1]` on `[0, 1]^2` centered at `(0.5, 0.5)`.

 @param shape : "Built-in stamp shape"
 @param lu_lv : "Stamp-local UV coordinate in `[0, 1]^2`"
 @param bevel : "Edge bevel width clamped `>= 0`"

 @return "Stamp elevation in `[0, 1]`"
*>
fn float eval_stamp_shape(StampShape shape, Vec2f lu_lv, float bevel)
{
	return sdf2d_eval_stamp_detail(shape, lu_lv, bevel).height;
}

// ---------------------------------------------------------------------------
// Reusable Cell-Instance Scatter Transform & Compositor
// ---------------------------------------------------------------------------

<* Compute one scatter cell transform from `sp`; `per_x > 0 && per_y > 0` wraps indices periodically. *>
fn ScatterCellXform eval_scatter_cell_params(
	float u,
	float v,
	int cx,
	int cy,
	int per_x,
	int per_y,
	ScatterParams* sp,
	uint seed) @private
{
	bool periodic = per_x > 0 && per_y > 0;
	int wx = periodic ? kmath::wrap_period_i(cx, per_x) : cx;
	int wy = periodic ? kmath::wrap_period_i(cy, per_y) : cy;

	float dens = math::clamp(sp.density, 0.0f, 1.0f);
	if (dens <= 0.0f) return { .active = false };
	if (dens < 1.0f && kmath::hash3_f32(wx, wy, 0, seed + 7u) >= dens)
	{
		return { .active = false };
	}

	float jit = math::clamp(sp.pos_jitter, 0.0f, 0.45f);
	float jx = (kmath::hash3_f32(wx, wy, 0, seed + 19u) - 0.5f) * 2.0f * jit;
	float jy = (kmath::hash3_f32(wx, wy, 0, seed + 41u) - 0.5f) * 2.0f * jit;
	float center_x = (float)cx + 0.5f + jx;
	float center_y = (float)cy + 0.5f + jy;

	float base_sc = math::clamp(sp.scale, 0.05f, 1.35f);
	float sj = math::clamp(sp.scale_jitter, 0.0f, 0.9f);
	float s_rand = kmath::hash3_f32(wx, wy, 0, seed + 71u) * 2.0f - 1.0f;
	float inst_scale = math::clamp(base_sc * (1.0f + s_rand * sj), 0.05f, 1.35f);

	float r_rand = kmath::hash3_f32(wx, wy, 0, seed + 107u) * 2.0f - 1.0f;
	float ang_rad = (float)kmath::deg_to_rad((double)(sp.rot_deg + r_rand * sp.rot_jitter));
	float ca = math::cos(ang_rad);
	float sa = math::sin(ang_rad);

	float dx = (u - center_x) / inst_scale;
	float dy = (v - center_y) / inst_scale;
	Vec2f rot_d = { dx * ca + dy * sa, -dx * sa + dy * ca };
	Vec2f local_uv = { rot_d.x + 0.5f, rot_d.y + 0.5f };

	if (local_uv.x < -0.15f || local_uv.x > 1.15f || local_uv.y < -0.15f || local_uv.y > 1.15f)
	{
		return { .active = false };
	}

	float v_amt = math::clamp(sp.vary, 0.0f, 1.0f);
	float cell_id = kmath::hash3_f32(wx, wy, 0, seed + 151u);
	float h_rand = kmath::hash3_f32(wx, wy, 0, seed + 193u);
	float height_scale = 1.0f - v_amt * 0.45f * (1.0f - h_rand);

	float tx_rand = kmath::hash3_f32(wx, wy, 0, seed + 239u) * 2.0f - 1.0f;
	float ty_rand = kmath::hash3_f32(wx, wy, 0, seed + 281u) * 2.0f - 1.0f;
	float tilt = math::clamp((rot_d.x * tx_rand + rot_d.y * ty_rand) * v_amt, -1.0f, 1.0f);

	return {
		.active = true,
		.local_uv = local_uv,
		.cell_id = math::clamp(cell_id, 0.0f, 1.0f),
		.height_scale = math::clamp(height_scale, 0.1f, 1.0f),
		.tilt = tilt,
	};
}

<*
 Compute one scatter cell instance's local UV transform, ID, height multiplier, and tilt.

 Clamps `pos_jitter <= 0.45` and effective instance scale `<= 1.35` so rotated stamps fit
 strictly inside a 3x3 cell neighborhood without edge clipping.

 @param u : "Query X coordinate in cell-index space"
 @param v : "Query Y coordinate in cell-index space"
 @param cx : "Unwrapped integer cell X index"
 @param cy : "Unwrapped integer cell Y index"
 @param per_x : "Horizontal wrap period when `periodic` is true (`>= 1`)"
 @param per_y : "Vertical wrap period when `periodic` is true (`>= 1`)"
 @param periodic : "Wrap `(cx, cy)` modulo `(per_x, per_y)` for seamless tiling"
 @param scale : "Base stamp scale clamped to `[0.05, 1.35]`"
 @param pos_jitter : "Center randomization radius clamped to `[0, 0.45]`"
 @param rot_deg : "Base counter-clockwise stamp rotation in degrees"
 @param rot_jitter_deg : "Symmetric random rotation range in degrees (`[-rot_jitter, +rot_jitter]`)"
 @param scale_jitter : "Relative random scale range clamped to `[0, 0.9]`"
 @param vary : "Per-instance height and planar tilt variation clamped to `[0, 1]`"
 @param density : "Cell keep probability clamped to `[0, 1]`"
 @param seed : "Deterministic hash seed"

 @return "Active transform with local UVs in `[-0.15, 1.15]^2`, or `active = false` if culled"
*>
fn ScatterCellXform eval_scatter_cell(
	float u,
	float v,
	int cx,
	int cy,
	int per_x,
	int per_y,
	bool periodic,
	float scale,
	float pos_jitter,
	float rot_deg,
	float rot_jitter_deg,
	float scale_jitter,
	float vary,
	float density,
	uint seed)
{
	ScatterParams sp = {
		.scale = scale,
		.pos_jitter = pos_jitter,
		.rot_deg = rot_deg,
		.rot_jitter = rot_jitter_deg,
		.scale_jitter = scale_jitter,
		.vary = vary,
		.density = density,
	};
	int px = periodic ? math::max(per_x, 1) : 0;
	int py = periodic ? math::max(per_y, 1) : 0;
	return eval_scatter_cell_params(u, v, cx, cy, px, py, &sp, seed);
}

<* Composite one 3x3 scatter layer into `acc` using height-max (lighten) Z-buffering. *>
fn void sdf2d_scatter_layer(
	PatternSample* acc,
	float u,
	float v,
	int per_x,
	int per_y,
	StampShape shape,
	ScatterParams* sp,
	float bevel,
	uint seed) @local
{
	int ix = (int)math::floor(u);
	int iy = (int)math::floor(v);

	for (int dy = -1; dy <= 1; dy++)
	{
		for (int dx = -1; dx <= 1; dx++)
		{
			ScatterCellXform xf = eval_scatter_cell_params(u, v, ix + dx, iy + dy, per_x, per_y, sp, seed);
			if (!xf.active) continue;

			StampDetail detail = sdf2d_eval_stamp_detail(shape, xf.local_uv, bevel);
			if (detail.height <= 1e-6f && detail.mask <= 1e-6f) continue;

			float h = math::clamp(detail.height * xf.height_scale, 0.0f, 1.0f);
			if (detail.mask > acc.mask) acc.mask = detail.mask;
			if (h > acc.height)
			{
				acc.height = h;
				acc.cell_id = xf.cell_id;
				acc.edge_dist = detail.edge_dist;
				acc.tilt = math::clamp(xf.tilt * detail.mask, -1.0f, 1.0f);
				acc.local_u = math::clamp(xf.local_uv.x, 0.0f, 1.0f);
				acc.local_v = math::clamp(xf.local_uv.y, 0.0f, 1.0f);
			}
		}
	}
}

<* Evaluate one 2D slice of multi-layer non-periodic splatter scatter. *>
fn PatternSample sdf2d_splatter_2d(
	float u,
	float v,
	int plane_id,
	StampShape shape,
	int num_layers,
	ScatterParams* sp,
	float bevel,
	uint seed) @local
{
	PatternSample acc;
	for (int li = 0; li < num_layers; li++)
	{
		Vec2f off = scatter_layer_offset(li, plane_id, seed);
		uint layer_seed = seed + (uint)li * SCATTER_LAYER_SEED_STEP + (uint)plane_id * SCATTER_PLANE_SEED_STEP;
		sdf2d_scatter_layer(&acc, u + off.x, v + off.y, 0, 0, shape, sp, bevel, layer_seed);
	}
	return acc;
}

// ---------------------------------------------------------------------------
// Multi-Output Tiler & Splatter Pattern Generators
// ---------------------------------------------------------------------------

<*
 Evaluate a triplanar jittered 2D stamp grid (`tiler`) in 3D Y-up space.

 @param pos : "3D sample position"
 @param normal : "Surface normal controlling triplanar projection"
 @param shape : "Built-in stamp shape to place per cell"
 @param cols : "Horizontal cell frequency (`<= 0` falls back to `1e-4`)"
 @param rows : "Vertical cell frequency (`<= 0` falls back to `1e-4`)"
 @param scale : "Stamp scale clamped to `[0.05, 1.35]`"
 @param jitter : "Per-cell position jitter clamped to `[0, 0.45]`"
 @param rot_deg : "Base counter-clockwise rotation in degrees"
 @param rot_jitter : "Random rotation spread in degrees"
 @param scale_jitter : "Random relative scale spread clamped to `[0, 0.9]`"
 @param vary : "Per-stamp elevation and planar tilt strength clamped to `[0, 1]`"
 @param bevel : "Stamp edge bevel width clamped `>= 0`"
 @param seed : "Deterministic hash seed"

 @return "Multi-output pattern sample composited via 3x3 height-max Z-buffering"
*>
fn PatternSample tiler3(
	Vec3f pos,
	Vec3f normal,
	StampShape shape,
	float cols = 4.0f,
	float rows = 4.0f,
	float scale = 0.7f,
	float jitter = 0.15f,
	float rot_deg = 0.0f,
	float rot_jitter = 0.0f,
	float scale_jitter = 0.15f,
	float vary = 0.25f,
	float bevel = 0.12f,
	uint seed = 0)
{
	float cf = math::max(cols, 1e-4f);
	float rf = math::max(rows, 1e-4f);
	Vec3f w = triplanar_weights(normal);
	ScatterParams sp = {
		.scale = scale,
		.pos_jitter = jitter,
		.rot_deg = rot_deg,
		.rot_jitter = rot_jitter,
		.scale_jitter = scale_jitter,
		.vary = vary,
		.density = 1.0f,
	};

	bool has_x = w.x > 1e-5f;
	bool has_y = w.y > 1e-5f;
	bool has_z = w.z > 1e-5f;

	PatternSample sx;
	PatternSample sy;
	PatternSample sz_sample;
	if (has_x) sdf2d_scatter_layer(&sx, pos.z * cf, pos.y * rf, 0, 0, shape, &sp, bevel, seed);
	if (has_y) sdf2d_scatter_layer(&sy, pos.x * cf, pos.z * rf, 0, 0, shape, &sp, bevel, seed + SCATTER_PLANE_SEED_STEP);
	if (has_z) sdf2d_scatter_layer(&sz_sample, pos.x * cf, pos.y * rf, 0, 0, shape, &sp, bevel, seed + 2u * SCATTER_PLANE_SEED_STEP);

	return pat_combine_triplanar(w, has_x, sx, has_y, sy, has_z, sz_sample);
}

<*
 Evaluate a seamless 2D-tileable (`(u=pos.x, v=pos.z)` periodic modulo 1) stamp grid (`tiler`).

 Snaps column and row counts to positive integers and wraps 3x3 neighbor cells across the
 `[0, cols) x [0, rows)` torus for exact periodicity on all 7 output channels.

 @param pos : "Sample coordinate (uses `pos.x` and `pos.z` modulo 1)"
 @param shape : "Built-in stamp shape to place per cell"
 @param cols : "Target column count across `[0, 1)` (snapped to a positive integer)"
 @param rows : "Target row count across `[0, 1)` (snapped to a positive integer)"
 @param scale : "Stamp scale clamped to `[0.05, 1.35]`"
 @param jitter : "Per-cell position jitter clamped to `[0, 0.45]`"
 @param rot_deg : "Base counter-clockwise rotation in degrees"
 @param rot_jitter : "Random rotation spread in degrees"
 @param scale_jitter : "Random relative scale spread clamped to `[0, 0.9]`"
 @param vary : "Per-stamp elevation and planar tilt strength clamped to `[0, 1]`"
 @param bevel : "Stamp edge bevel width clamped `>= 0`"
 @param seed : "Deterministic hash seed"

 @return "Periodic multi-output pattern sample with exact wrap on all fields"
*>
fn PatternSample tiler_tile(
	Vec3f pos,
	StampShape shape,
	float cols = 4.0f,
	float rows = 4.0f,
	float scale = 0.7f,
	float jitter = 0.15f,
	float rot_deg = 0.0f,
	float rot_jitter = 0.0f,
	float scale_jitter = 0.15f,
	float vary = 0.25f,
	float bevel = 0.12f,
	uint seed = 0)
{
	int per_x = kmath::snap_period(cols);
	int per_y = kmath::snap_period(rows);
	float u = kmath::fract_f(pos.x) * (float)per_x;
	float v = kmath::fract_f(pos.z) * (float)per_y;
	ScatterParams sp = {
		.scale = scale,
		.pos_jitter = jitter,
		.rot_deg = rot_deg,
		.rot_jitter = rot_jitter,
		.scale_jitter = scale_jitter,
		.vary = vary,
		.density = 1.0f,
	};

	PatternSample acc;
	sdf2d_scatter_layer(&acc, u, v, per_x, per_y, shape, &sp, bevel, seed + SCATTER_PLANE_SEED_STEP);
	return acc;
}

<*
 Evaluate a triplanar multi-layer random stamp scatter (`splatter`) in 3D Y-up space.

 @param pos : "3D sample position"
 @param normal : "Surface normal controlling triplanar projection"
 @param shape : "Built-in stamp shape to scatter"
 @param count : "Per-layer cell density per unit (`<= 0` falls back to `1e-4`)"
 @param layers : "Overlapping scatter layer count clamped to `1..8`"
 @param density : "Per-cell stamp keep probability clamped to `[0, 1]`"
 @param scale : "Base stamp scale clamped to `[0.05, 1.35]`"
 @param rot_deg : "Base counter-clockwise rotation in degrees"
 @param rot_jitter : "Random rotation spread in degrees"
 @param scale_jitter : "Random relative scale spread clamped to `[0, 0.9]`"
 @param vary : "Per-stamp elevation and planar tilt strength clamped to `[0, 1]`"
 @param bevel : "Stamp edge bevel width clamped `>= 0`"
 @param seed : "Deterministic hash seed"

 @return "Multi-output pattern sample composited across all layers via height-max Z-buffering"
*>
fn PatternSample splatter3(
	Vec3f pos,
	Vec3f normal,
	StampShape shape,
	float count = 6.0f,
	int layers = 3,
	float density = 0.65f,
	float scale = 0.65f,
	float rot_deg = 0.0f,
	float rot_jitter = 180.0f,
	float scale_jitter = 0.35f,
	float vary = 0.35f,
	float bevel = 0.15f,
	uint seed = 0)
{
	float cf = math::max(count, 1e-4f);
	int num_layers = math::clamp(layers, 1, 8);
	Vec3f p = pos * cf;
	Vec3f w = triplanar_weights(normal);
	ScatterParams sp = {
		.scale = scale,
		.pos_jitter = 0.45f,
		.rot_deg = rot_deg,
		.rot_jitter = rot_jitter,
		.scale_jitter = scale_jitter,
		.vary = vary,
		.density = density,
	};

	bool has_x = w.x > 1e-5f;
	bool has_y = w.y > 1e-5f;
	bool has_z = w.z > 1e-5f;

	PatternSample sx;
	PatternSample sy;
	PatternSample sz_sample;
	if (has_x) sx = sdf2d_splatter_2d(p.z, p.y, 0, shape, num_layers, &sp, bevel, seed);
	if (has_y) sy = sdf2d_splatter_2d(p.x, p.z, 1, shape, num_layers, &sp, bevel, seed);
	if (has_z) sz_sample = sdf2d_splatter_2d(p.x, p.y, 2, shape, num_layers, &sp, bevel, seed);

	return pat_combine_triplanar(w, has_x, sx, has_y, sy, has_z, sz_sample);
}

<*
 Evaluate a seamless 2D-tileable (`(u=pos.x, v=pos.z)` periodic modulo 1) multi-layer stamp scatter (`splatter`).

 Snaps per-layer cell frequency to a positive integer and applies periodic phase shifts per layer
 so overlapping stamps wrap with exact `0.00e+00` error on all 7 output channels.

 @param pos : "Sample coordinate (uses `pos.x` and `pos.z` modulo 1)"
 @param shape : "Built-in stamp shape to scatter"
 @param count : "Target per-layer cell count across `[0, 1)` (snapped to a positive integer)"
 @param layers : "Overlapping scatter layer count clamped to `1..8`"
 @param density : "Per-cell stamp keep probability clamped to `[0, 1]`"
 @param scale : "Base stamp scale clamped to `[0.05, 1.35]`"
 @param rot_deg : "Base counter-clockwise rotation in degrees"
 @param rot_jitter : "Random rotation spread in degrees"
 @param scale_jitter : "Random relative scale spread clamped to `[0, 0.9]`"
 @param vary : "Per-stamp elevation and planar tilt strength clamped to `[0, 1]`"
 @param bevel : "Stamp edge bevel width clamped `>= 0`"
 @param seed : "Deterministic hash seed"

 @return "Periodic multi-output pattern sample with exact wrap on all fields"
*>
fn PatternSample splatter_tile(
	Vec3f pos,
	StampShape shape,
	float count = 6.0f,
	int layers = 3,
	float density = 0.65f,
	float scale = 0.65f,
	float rot_deg = 0.0f,
	float rot_jitter = 180.0f,
	float scale_jitter = 0.35f,
	float vary = 0.35f,
	float bevel = 0.15f,
	uint seed = 0)
{
	int per = kmath::snap_period(count);
	float fper = (float)per;
	int num_layers = math::clamp(layers, 1, 8);
	float ux = kmath::fract_f(pos.x);
	float uz = kmath::fract_f(pos.z);
	ScatterParams sp = {
		.scale = scale,
		.pos_jitter = 0.45f,
		.rot_deg = rot_deg,
		.rot_jitter = rot_jitter,
		.scale_jitter = scale_jitter,
		.vary = vary,
		.density = density,
	};

	PatternSample acc;
	for (int li = 0; li < num_layers; li++)
	{
		Vec2f off = scatter_layer_offset(li, 1, seed);
		float lu = kmath::fract_f(ux + off.x) * fper;
		float lv = kmath::fract_f(uz + off.y) * fper;
		uint layer_seed = seed + (uint)li * SCATTER_LAYER_SEED_STEP + SCATTER_PLANE_SEED_STEP;
		sdf2d_scatter_layer(&acc, lu, lv, per, per, shape, &sp, bevel, layer_seed);
	}
	return acc;
}
