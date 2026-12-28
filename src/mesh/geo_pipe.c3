<*
 Procedural curve generators, curve modifiers, oriented point-frame clouds,
 surface scattering, proximity/noise filtering, snapping, and curve-to-tube builders.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when a Geo-Pipe curve, scatter, filter, snap, or tube operation receives invalid arguments. *>
excuse INVALID_GEO_PIPE_ARGS;

<* Owned 3D polyline returned by curve generators and modifiers. *>
alias Vec3dList = List {Vec3d};

<* Owned list of 3D polylines returned by branching operators. *>
alias CurveList = List {Vec3dList};

<* Maximum segment count produced by curve generators and resamplers. *>
const int GEO_MAX_CURVE_SEGS = 2048;

<* Maximum point count emitted by `sample_curve` or `scatter_surface`. *>
const int GEO_MAX_POINTS = 65536;

<* Maximum branch curves emitted by `curve_branch`. *>
const int GEO_MAX_BRANCHES = 512;

<* How `sample_curve` and `scatter_surface` orient each point's local `(+X, +Y, +Z)` frame. *>
enum CurveAlignMode : char
{
	TANGENT,
	SURFACE,
	UP,
}

<* How `snap_points` projects points onto a target mesh surface. *>
enum SnapMode : char
{
	NEAREST,
	DROP,
}

<* Oriented 3D sample point carrying TRS transform, surface/curve basis, parameter, and optional tint. *>
struct PointFrame
{
	Vec3d pos;       // world-space position in meters
	Vec4d quat;      // unit quaternion `{ x, y, z, w }` mapping local `(+X, +Y, +Z)` to `(right, normal, tangent)`
	Vec3d euler_deg; // intrinsic XYZ Euler angles in degrees matching `quat`
	Vec3d scale;     // local non-uniform scale factors
	Vec3d normal;    // unit local `+Y` (surface or frame up direction)
	Vec3d tangent;   // unit local `+Z` (curve tangent or forward direction)
	double u;        // normalized parameter along source curve in `[0, 1]`
	double dist;     // cumulative arc length along source curve in meters
	int index;       // deterministic 0-based sample index
	bool has_color;  // true when `color` carries a per-point sRGB RGBA tint
	Vec4f color;     // display sRGB RGBA tint when `has_color` is true
}

<* Options controlling `sample_curve` spacing, multi-row layout, and orientation. *>
struct SampleCurveOpts
{
	int count;            // target samples per row (`0` = derive from `spacing`)
	double spacing;       // target arc-length spacing in meters (`> 0` overrides `count`)
	double start_u;       // normalized start fraction in `[0, 1]`
	double end_u;         // normalized end fraction in `[0, 1]`
	bool closed;          // true when curve forms a closed loop
	int rows;             // number of parallel lateral rows (`>= 1`)
	double row_spacing;   // lateral spacing between adjacent rows in meters
	double stagger;       // fraction of longitudinal step to shift odd rows (e.g. `0.5` for brick/cobble stagger)
	CurveAlignMode align; // frame alignment rule
	double offset;        // normal offset in meters along frame `+Y`
}

<* Options controlling `scatter_surface` density, Poisson spacing, and orientation. *>
struct ScatterSurfaceOpts
{
	int count;            // exact target point count (`0` = derive from `density * area`)
	double density;       // target points per square meter when `count == 0`
	double min_dist;      // minimum Poisson-disk separation in meters (`0` disables rejection)
	CurveAlignMode align; // `SURFACE` aligns `+Y` to surface normal; `UP` locks `+Y` to world up
	double offset;        // normal offset in meters along surface normal
	uint seed;            // deterministic RNG seed
}

<* Options controlling deterministic local-frame variation in `jitter_points`. *>
struct JitterPointsOpts
{
	Vec3d pos_amt;   // symmetric position jitter half-range in meters
	Vec3d rot_deg;   // symmetric Euler rotation jitter half-range in degrees
	Vec3d scale_min; // minimum per-axis multiplicative scale factor (`> 0`)
	Vec3d scale_max; // maximum per-axis multiplicative scale factor (`>= scale_min`)
	bool uniform_scale; // when true, draw one random factor for all three axes
	bool local_pos;  // when true, apply `pos_amt` along `(right, normal, tangent)`; else world XYZ
	bool has_color;  // when true, assign random tint interpolated between `color_a` and `color_b`
	Vec4f color_a;   // start sRGB RGBA tint
	Vec4f color_b;   // end sRGB RGBA tint
	uint seed;       // deterministic RNG seed
}

<* Options controlling point masking in `filter_points`. *>
struct FilterPointsOpts
{
	bool has_min_y;
	double min_y;
	bool has_max_y;
	double max_y;
	bool has_min_slope;
	double min_slope_deg;
	bool has_max_slope;
	double max_slope_deg;
	bool has_min_u;
	double min_u;
	bool has_max_u;
	double max_u;
	double prob;        // random keep probability in `[0, 1]` (default `1.0`)
	bool has_noise;     // enable 3D FBM clump mask
	double noise_scale; // spatial frequency of 3D FBM mask (`> 0`)
	double noise_min;   // minimum FBM value in `[0, 1]` to keep
	double noise_max;   // maximum FBM value in `[0, 1]` to keep
	double avoid_dist;  // minimum clearance from `avoid_mesh` / `avoid_pts` in meters
	uint seed;          // deterministic RNG / noise seed
}

<* Options controlling `snap_points` projection and normal alignment. *>
struct SnapPointsOpts
{
	SnapMode mode;       // `NEAREST` surface projection or `DROP` raycast
	Vec3d dir;           // raycast direction for `DROP` mode (default `(0, -1, 0)`)
	double lift;         // ray origin back-off along `-dir` in meters for `DROP` mode
	double max_dist;     // maximum raycast travel distance in meters (`0` = unlimited)
	double offset;       // signed offset along hit surface normal in meters
	double align_normal; // orientation blend toward hit normal in `[0, 1]`
	bool drop_misses;    // when true in `DROP` mode, discard points whose ray misses
}

<* Options controlling offshoot curve generation in `curve_branch`. *>
struct CurveBranchOpts
{
	int count;        // target number of branches (`0` = derive from `spacing`)
	double spacing;   // target arc-length spacing between branch roots (`> 0` overrides `count`)
	double start_u;   // normalized start fraction along spine in `[0, 1]`
	double end_u;     // normalized end fraction along spine in `[0, 1]`
	double len_min;   // minimum branch length in meters (`> 0`)
	double len_max;   // maximum branch length in meters (`>= len_min`)
	double angle_min; // minimum branching angle from spine tangent in degrees (`(0, 175]`)
	double angle_max; // maximum branching angle from spine tangent in degrees (`>= angle_min`)
	int segs;         // segment count per branch (`2..128`)
	double noise_amp; // gentle tangential curl/wiggle amplitude in meters
	double offset;    // signed surface normal clearance when `target != null`
	uint seed;        // deterministic RNG seed
}

<*
 Return default `SampleCurveOpts` (16 tangent-aligned samples, single row).

 @return "Default `SampleCurveOpts`"
*>
fn SampleCurveOpts sample_curve_defaults()
{
	return {
		.count = 16,
		.spacing = 0.0,
		.start_u = 0.0,
		.end_u = 1.0,
		.closed = false,
		.rows = 1,
		.row_spacing = 0.0,
		.stagger = 0.0,
		.align = TANGENT,
		.offset = 0.0,
	};
}

<*
 Return default `ScatterSurfaceOpts` (32 surface-aligned points, no minimum separation).

 @return "Default `ScatterSurfaceOpts`"
*>
fn ScatterSurfaceOpts scatter_surface_defaults()
{
	return {
		.count = 32,
		.density = 0.0,
		.min_dist = 0.0,
		.align = SURFACE,
		.offset = 0.0,
		.seed = 0,
	};
}

<*
 Return default `JitterPointsOpts` (identity variation).

 @return "Default `JitterPointsOpts`"
*>
fn JitterPointsOpts jitter_points_defaults()
{
	return {
		.pos_amt = { 0.0, 0.0, 0.0 },
		.rot_deg = { 0.0, 0.0, 0.0 },
		.scale_min = { 1.0, 1.0, 1.0 },
		.scale_max = { 1.0, 1.0, 1.0 },
		.uniform_scale = true,
		.local_pos = true,
		.has_color = false,
		.color_a = { 1.0f, 1.0f, 1.0f, 1.0f },
		.color_b = { 1.0f, 1.0f, 1.0f, 1.0f },
		.seed = 0,
	};
}

<*
 Return default `FilterPointsOpts` (keep all points).

 @return "Default `FilterPointsOpts`"
*>
fn FilterPointsOpts filter_points_defaults()
{
	return {
		.prob = 1.0,
		.noise_scale = 1.0,
		.noise_min = 0.0,
		.noise_max = 1.0,
		.avoid_dist = 0.0,
		.seed = 0,
	};
}

<*
 Return default `SnapPointsOpts` (`NEAREST` snap with full normal alignment).

 @return "Default `SnapPointsOpts`"
*>
fn SnapPointsOpts snap_points_defaults()
{
	return {
		.mode = NEAREST,
		.dir = { 0.0, -1.0, 0.0 },
		.lift = 0.25,
		.max_dist = 0.0,
		.offset = 0.0,
		.align_normal = 1.0,
		.drop_misses = true,
	};
}

<*
 Return default `CurveBranchOpts` (6 surface-hugging branches of length `0.25..0.55 m`).

 @return "Default `CurveBranchOpts`"
*>
fn CurveBranchOpts curve_branch_defaults()
{
	return {
		.count = 6,
		.spacing = 0.0,
		.start_u = 0.12,
		.end_u = 0.92,
		.len_min = 0.25,
		.len_max = 0.55,
		.angle_min = 25.0,
		.angle_max = 55.0,
		.segs = 8,
		.noise_amp = 0.02,
		.offset = 0.006,
		.seed = 0,
	};
}

<*
 Construct a `PointFrame` at `pos` with local `+Y` along `up` and local `+Z` along `forward`.

 @param pos : "World-space point position in meters"
 @param up : "Desired local `+Y` direction"
 @param forward : "Desired local `+Z` direction"
 @param u : "Normalized parameter in `[0, 1]`"
 @param dist : "Cumulative arc length in meters"
 @param index : "Deterministic 0-based index"

 @return "Orthonormalized `PointFrame`"
*>
fn PointFrame point_frame_from_axes(
	Vec3d pos,
	Vec3d up,
	Vec3d forward,
	double u = 0.0,
	double dist = 0.0,
	int index = 0)
{
	Vec3d n = kmath::vec3d_safe_norm(up);
	if (n.dot(n) <= 0.5) n = { 0.0, 1.0, 0.0 };

	Vec3d t = kmath::vec3d_safe_norm(forward - n * n.dot(forward));
	if (t.dot(t) <= 0.5)
	{
		Vec3d ref = math::abs(n.z) < 0.9 ? (Vec3d){ 0.0, 0.0, 1.0 } : (Vec3d){ 1.0, 0.0, 0.0 };
		t = kmath::vec3d_safe_norm(ref - n * n.dot(ref));
	}
	Vec3d r = kmath::vec3d_safe_norm(n.cross(t));
	t = kmath::vec3d_safe_norm(r.cross(n));

	Vec4d q = kmath::quat_from_basis(r, n, t);
	return {
		.pos = pos,
		.quat = q,
		.euler_deg = kmath::quat_to_euler_deg(q),
		.scale = { 1.0, 1.0, 1.0 },
		.normal = n,
		.tangent = t,
		.u = u,
		.dist = dist,
		.index = index,
		.has_color = false,
		.color = { 1.0f, 1.0f, 1.0f, 1.0f },
	};
}

// --- Internal helpers ---

fn Vec3d geo_axis_point(double c, double s, double h, Axis axis) @local @inline
{
	switch (axis)
	{
		case Y: return { c, h, s };
		case Z: return { c, s, h };
		case X: return { h, c, s };
	}
}

fn Vec3d[]? geo_clean_curve(Vec3d[] pts, bool closed) @local
{
	sz min_pts = closed ? 3 : 2;
	if (pts.len < min_pts) return INVALID_GEO_PIPE_ARGS~;
	foreach (p : pts)
	{
		if (!kmath::is_finite_vec3d(p)) return INVALID_GEO_PIPE_ARGS~;
	}

	Vec3d[] clean = alloc::new_array(tmem, Vec3d, pts.len);
	sz n = 0;
	foreach (p : pts)
	{
		if (n > 0 && (p - clean[n - 1]).length_sq() <= 1e-24) continue;
		clean[n++] = p;
	}
	if (closed && n > 2 && (clean[n - 1] - clean[0]).length_sq() <= 1e-20)
	{
		n--;
	}
	if (n < min_pts) return INVALID_GEO_PIPE_ARGS~;
	return clean[:n];
}

struct GeoArcSample @local
{
	Vec3d pos;
	Vec3d tangent;
	Vec3d primary;
	double s;
}

fn GeoArcSample geo_eval_arc(Vec3d[] pts, PathFrames* pf, bool closed, double target_s) @local
{
	sz n = pts.len;
	double total = pf.total_len;
	double s = target_s;
	if (closed)
	{
		s = s - math::floor(s / total) * total;
	}
	else
	{
		s = math::clamp(s, 0.0, total);
	}

	sz seg_count = closed ? n : (n - 1);
	sz seg = seg_count - 1;
	double s0 = pf.arc_s[seg];
	double s1 = closed ? total : pf.arc_s[n - 1];

	// Binary search `pf.arc_s` to find segment `[i, i+1]` containing `s`.
	if (s < pf.arc_s[n - 1])
	{
		sz lo = 0;
		sz hi = n - 1;
		while (lo + 1 < hi)
		{
			sz mid = (lo + hi) / 2;
			if (pf.arc_s[mid] <= s)
			{
				lo = mid;
			}
			else
			{
				hi = mid;
			}
		}
		seg = lo;
		s0 = pf.arc_s[lo];
		s1 = pf.arc_s[lo + 1];
	}

	sz i0 = seg;
	sz i1 = (seg + 1) % n;
	double seg_len = s1 - s0;
	double alpha = seg_len > 1e-15 ? math::clamp((s - s0) / seg_len, 0.0, 1.0) : 0.0;

	Vec3d pos = pts[i0] + (pts[i1] - pts[i0]) * alpha;
	Vec3d t_seg = kmath::vec3d_safe_norm(pts[i1] - pts[i0]);
	Vec3d t_lerp = kmath::vec3d_safe_norm(pf.tangents[i0] * (1.0 - alpha) + pf.tangents[i1] * alpha);
	Vec3d tang = t_lerp.dot(t_lerp) > 0.5 ? t_lerp : t_seg;

	Vec3d p0 = pf.primary[i0];
	Vec3d p1 = pf.primary[i1];
	if (closed && i1 == 0 && math::abs(pf.holonomy) > 1e-9)
	{
		p1 = kmath::transport_normal(p0, pf.tangents[i0], pf.tangents[0]);
	}
	Vec3d prim = kmath::vec3d_safe_norm(p0 * (1.0 - alpha) + p1 * alpha);
	prim = kmath::vec3d_safe_norm(prim - tang * tang.dot(prim));
	if (prim.dot(prim) <= 0.5)
	{
		Vec3d ref = math::abs(tang.y) < 0.9 ? (Vec3d){ 0.0, 1.0, 0.0 } : (Vec3d){ 0.0, 0.0, 1.0 };
		prim = kmath::vec3d_safe_norm(ref - tang * tang.dot(ref));
	}

	return { .pos = pos, .tangent = tang, .primary = prim, .s = s };
}

fn Vec3d geo_rotate_around_axis(Vec3d v, Vec3d axis_unit, double angle_rad) @local @inline
{
	double c = math::cos(angle_rad);
	double s = math::sin(angle_rad);
	return v * c + axis_unit.cross(v) * s + axis_unit * (axis_unit.dot(v) * (1.0 - c));
}

fn Vec3d geo_surface_hit_normal(ScSurface* surf, sz tri_idx, Vec3d bary) @local @inline
{
	TriBvhTri* tri = &surf.bvh.tris[tri_idx];
	Vec3d sn = surf.vnorms[tri.verts[0]] * bary.x
		+ surf.vnorms[tri.verts[1]] * bary.y
		+ surf.vnorms[tri.verts[2]] * bary.z;
	Vec3d unit = kmath::vec3d_safe_norm(sn);
	return unit.dot(unit) > 0.5 ? unit : tri.face_n;
}

// --- Curve Generators ---

<*
 Generate a uniformly subdivided 3D straight line polyline from `a` to `b`.

 @param a : "Start point in meters"
 @param b : "End point in meters"
 @param segs : "Number of segments (`1..GEO_MAX_CURVE_SEGS`)"
 @param [&inout] allocator : "Allocator for the returned point list"

 @return "Owned polyline of `segs + 1` points"
 @return? INVALID_GEO_PIPE_ARGS
*>
fn Vec3dList? curve_line(Vec3d a, Vec3d b, int segs = 8, Allocator allocator = mem)
{
	if (!kmath::is_finite_vec3d(a) || !kmath::is_finite_vec3d(b)
		|| segs < 1 || segs > GEO_MAX_CURVE_SEGS)
	{
		return INVALID_GEO_PIPE_ARGS~;
	}
	if ((b - a).length_sq() <= 1e-24) return INVALID_GEO_PIPE_ARGS~;

	Vec3dList out;
	out.init(allocator);
	out.reserve((sz)segs + 1);
	for (int i = 0; i <= segs; i++)
	{
		double t = (double)i / (double)segs;
		out.push(a + (b - a) * t);
	}
	return out;
}

<*
 Generate an open circular arc polyline centered at `center` perpendicular to `axis`.

 @param radius : "Arc radius in meters (`> 0`)"
 @param start_deg : "Start angle in degrees"
 @param end_deg : "End angle in degrees (must differ from `start_deg`)"
 @param segs : "Number of angular segments (`1..GEO_MAX_CURVE_SEGS`)"
 @param axis : "Axis normal to the arc plane (default `Y`)"
 @param center : "Arc center in meters"
 @param [&inout] allocator : "Allocator for the returned point list"

 @return "Owned polyline of `segs + 1` points"
 @return? INVALID_GEO_PIPE_ARGS
*>
fn Vec3dList? curve_arc(
	double radius,
	double start_deg = 0.0,
	double end_deg = 90.0,
	int segs = 16,
	Axis axis = Y,
	Vec3d center = { 0.0, 0.0, 0.0 },
	Allocator allocator = mem)
{
	if (!math::is_finite(radius) || radius <= 1e-9
		|| !math::is_finite(start_deg) || !math::is_finite(end_deg)
		|| math::abs(end_deg - start_deg) <= 1e-9
		|| segs < 1 || segs > GEO_MAX_CURVE_SEGS
		|| !kmath::is_finite_vec3d(center))
	{
		return INVALID_GEO_PIPE_ARGS~;
	}

	Vec3dList out;
	out.init(allocator);
	out.reserve((sz)segs + 1);
	double a0 = kmath::deg_to_rad(start_deg);
	double a1 = kmath::deg_to_rad(end_deg);
	for (int i = 0; i <= segs; i++)
	{
		double a = a0 + (a1 - a0) * ((double)i / (double)segs);
		out.push(center + geo_axis_point(math::cos(a) * radius, math::sin(a) * radius, 0.0, axis));
	}
	return out;
}

<*
 Generate a closed circular loop of `segs` unique vertices centered at `center` perpendicular to `axis`.

 @param radius : "Circle radius in meters (`> 0`)"
 @param segs : "Number of perimeter vertices (`3..GEO_MAX_CURVE_SEGS`)"
 @param axis : "Axis normal to the circle plane (default `Y`)"
 @param center : "Circle center in meters"
 @param [&inout] allocator : "Allocator for the returned point list"

 @return "Owned closed-loop polyline of `segs` unique points"
 @return? INVALID_GEO_PIPE_ARGS
*>
fn Vec3dList? curve_circle(
	double radius,
	int segs = 24,
	Axis axis = Y,
	Vec3d center = { 0.0, 0.0, 0.0 },
	Allocator allocator = mem)
{
	if (!math::is_finite(radius) || radius <= 1e-9
		|| segs < 3 || segs > GEO_MAX_CURVE_SEGS
		|| !kmath::is_finite_vec3d(center))
	{
		return INVALID_GEO_PIPE_ARGS~;
	}

	Vec3dList out;
	out.init(allocator);
	out.reserve((sz)segs);
	double step = (2.0 * math::PI) / (double)segs;
	for (int i = 0; i < segs; i++)
	{
		double a = step * (double)i;
		out.push(center + geo_axis_point(math::cos(a) * radius, math::sin(a) * radius, 0.0, axis));
	}
	return out;
}

<*
 Generate a helical/conical spiral polyline around `axis`, interpolating radius `r0 -> r1` and height `0 -> height`.

 @param r0 : "Start radius in meters (`>= 0`, at least one of `r0`, `r1` must be `> 0`)"
 @param r1 : "End radius in meters (`>= 0`)"
 @param height : "Total rise along `axis` in meters"
 @param turns : "Number of full revolutions (non-zero; negative reverses winding)"
 @param segs : "Number of segments (`2..GEO_MAX_CURVE_SEGS`)"
 @param axis : "Spiral axis (default `Y`)"
 @param center : "Spiral base center in meters"
 @param [&inout] allocator : "Allocator for the returned point list"

 @return "Owned polyline of `segs + 1` points"
 @return? INVALID_GEO_PIPE_ARGS
*>
fn Vec3dList? curve_spiral(
	double r0,
	double r1,
	double height,
	double turns = 2.0,
	int segs = 32,
	Axis axis = Y,
	Vec3d center = { 0.0, 0.0, 0.0 },
	Allocator allocator = mem)
{
	if (!math::is_finite(r0) || !math::is_finite(r1) || r0 < 0.0 || r1 < 0.0
		|| (r0 <= 1e-9 && r1 <= 1e-9)
		|| !math::is_finite(height)
		|| !math::is_finite(turns) || math::abs(turns) <= 1e-9
		|| segs < 2 || segs > GEO_MAX_CURVE_SEGS
		|| !kmath::is_finite_vec3d(center))
	{
		return INVALID_GEO_PIPE_ARGS~;
	}

	Vec3dList out;
	out.init(allocator);
	out.reserve((sz)segs + 1);
	double total_rad = turns * 2.0 * math::PI;
	for (int i = 0; i <= segs; i++)
	{
		double t = (double)i / (double)segs;
		double r = r0 + (r1 - r0) * t;
		double a = total_rad * t;
		out.push(center + geo_axis_point(math::cos(a) * r, math::sin(a) * r, height * t, axis));
	}
	return out;
}

// --- Curve Modifiers ---

<*
 Resample a 3D polyline uniformly by arc length using either `spacing` (meters) or `count` (points).

 @param [in] pts : "Input polyline (`>= 2` open, `>= 3` closed)"
 @param count : "Target vertex count (`0` = use `spacing`; `>= 2` open, `>= 3` closed)"
 @param spacing : "Target segment length in meters (`> 0` overrides `count`)"
 @param closed : "True when polyline forms a closed loop"
 @param [&inout] allocator : "Allocator for the returned point list"

 @return "Owned uniformly resampled polyline"
 @return? INVALID_GEO_PIPE_ARGS
*>
fn Vec3dList? curve_resample(
	Vec3d[] pts,
	int count = 0,
	double spacing = 0.0,
	bool closed = false,
	Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(spacing) || spacing < 0.0) return INVALID_GEO_PIPE_ARGS~;
	Vec3d[] clean = geo_clean_curve(pts, closed)!;
	PathFrames pf = build_path_frames(clean, closed, { 0.0, 0.0, 1.0 }) ?? INVALID_GEO_PIPE_ARGS~!;

	int segs;
	if (spacing > 0.0)
	{
		int est = (int)math::round(pf.total_len / spacing);
		int min_segs = closed ? 3 : 1;
		segs = math::clamp(est, min_segs, GEO_MAX_CURVE_SEGS);
	}
	else
	{
		int min_cnt = closed ? 3 : 2;
		if (count < min_cnt || count > GEO_MAX_CURVE_SEGS + 1) return INVALID_GEO_PIPE_ARGS~;
		segs = closed ? count : (count - 1);
	}

	Vec3d[] resampled = resample_polyline_arclen(clean, (sz)segs, closed) ?? INVALID_GEO_PIPE_ARGS~!;
	Vec3dList out;
	out.init(allocator);
	out.reserve(resampled.len);
	out.push_all(resampled);
	return out;
}

<*
 Trim a 3D polyline to the normalized arc-length interval `[start_u, end_u]` within `[0, 1]`.

 @param [in] pts : "Input polyline (`>= 2` open, `>= 3` closed)"
 @param start_u : "Normalized start fraction in `[0, 1)`"
 @param end_u : "Normalized end fraction in `(start_u, 1]`"
 @param closed : "True to measure arc length around the closing segment"
 @param [&inout] allocator : "Allocator for the returned point list"

 @return "Owned trimmed open polyline"
 @return? INVALID_GEO_PIPE_ARGS
*>
fn Vec3dList? curve_trim(
	Vec3d[] pts,
	double start_u = 0.0,
	double end_u = 1.0,
	bool closed = false,
	Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(start_u) || !math::is_finite(end_u)
		|| start_u < 0.0 || end_u > 1.0 || end_u <= start_u + 1e-9)
	{
		return INVALID_GEO_PIPE_ARGS~;
	}

	Vec3d[] clean = geo_clean_curve(pts, closed)!;
	PathFrames pf = build_path_frames(clean, closed, { 0.0, 0.0, 1.0 }) ?? INVALID_GEO_PIPE_ARGS~!;
	double s0 = start_u * pf.total_len;
	double s1 = end_u * pf.total_len;

	Vec3dList out;
	out.init(allocator);
	out.reserve(clean.len + 2);

	GeoArcSample a0 = geo_eval_arc(clean, &pf, closed, s0);
	out.push(a0.pos);

	for (sz i = 0; i < clean.len; i++)
	{
		double si = pf.arc_s[i];
		if (si > s0 + 1e-9 && si < s1 - 1e-9)
		{
			out.push(clean[i]);
		}
	}

	GeoArcSample a1 = geo_eval_arc(clean, &pf, closed, s1);
	if ((a1.pos - out[out.len() - 1]).length_sq() > 1e-20)
	{
		out.push(a1.pos);
	}
	if (out.len() < 2)
	{
		out.free();
		return INVALID_GEO_PIPE_ARGS~;
	}
	return out;
}

<*
 Offset a 3D polyline laterally by `dist` meters perpendicular to both curve tangent and `ref_up`.

 @param [in] pts : "Input polyline (`>= 2` open, `>= 3` closed)"
 @param dist : "Signed lateral offset in meters (positive shifts right of tangent when viewed from `+ref_up`)"
 @param ref_up : "Reference up direction (default `(0, 1, 0)`)"
 @param closed : "True when polyline forms a closed loop"
 @param [&inout] allocator : "Allocator for the returned point list"

 @return "Owned offset polyline"
 @return? INVALID_GEO_PIPE_ARGS
*>
fn Vec3dList? curve_offset(
	Vec3d[] pts,
	double dist,
	Vec3d ref_up = { 0.0, 1.0, 0.0 },
	bool closed = false,
	Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(dist) || !kmath::is_finite_vec3d(ref_up)) return INVALID_GEO_PIPE_ARGS~;
	Vec3d up = kmath::vec3d_safe_norm(ref_up);
	if (up.dot(up) <= 0.5) return INVALID_GEO_PIPE_ARGS~;

	Vec3d[] clean = geo_clean_curve(pts, closed)!;
	sz n = clean.len;
	Vec3dList out;
	out.init(allocator);
	out.reserve(n);

	if (math::abs(dist) <= 1e-12)
	{
		out.push_all(clean);
		return out;
	}

	for (sz i = 0; i < n; i++)
	{
		Vec3d n_prev;
		Vec3d n_next;
		bool has_prev = closed || i > 0;
		bool has_next = closed || i + 1 < n;

		if (has_prev)
		{
			Vec3d t0 = kmath::vec3d_safe_norm(clean[i] - clean[(i + n - 1) % n]);
			n_prev = kmath::vec3d_safe_norm(t0.cross(up));
		}
		if (has_next)
		{
			Vec3d t1 = kmath::vec3d_safe_norm(clean[(i + 1) % n] - clean[i]);
			n_next = kmath::vec3d_safe_norm(t1.cross(up));
		}

		Vec3d shift_dir;
		double scale = 1.0;
		if (has_prev && has_next && n_prev.dot(n_prev) > 0.5 && n_next.dot(n_next) > 0.5)
		{
			Vec3d bis = kmath::vec3d_safe_norm(n_prev + n_next);
			if (bis.dot(bis) > 0.5)
			{
				double denom = math::max(bis.dot(n_next), 0.4);
				scale = math::min(1.0 / denom, 2.5);
				shift_dir = bis;
			}
			else
			{
				shift_dir = n_next;
			}
		}
		else if (has_next && n_next.dot(n_next) > 0.5)
		{
			shift_dir = n_next;
		}
		else if (has_prev && n_prev.dot(n_prev) > 0.5)
		{
			shift_dir = n_prev;
		}
		else
		{
			shift_dir = { 1.0, 0.0, 0.0 };
		}

		out.push(clean[i] + shift_dir * (dist * scale));
	}
	return out;
}

<*
 Displace a 3D polyline organically with 3D FBM noise, optionally re-projecting onto `target` with clearance `offset`.

 @param [in] pts : "Input polyline (`>= 2` open, `>= 3` closed)"
 @param amp : "Maximum displacement amplitude in meters (`>= 0`)"
 @param freq : "Spatial frequency of 3D FBM noise (`> 0`)"
 @param octaves : "Number of FBM octaves (`1..8`)"
 @param seed : "Deterministic noise seed"
 @param [in] target : "Optional surface mesh onto which displaced stations are re-snapped (`null` for free space)"
 @param offset : "Signed normal clearance in meters when `target != null`"
 @param pin_ends : "When true on an open curve, fade displacement smoothly to zero at both endpoints"
 @param closed : "True when polyline forms a closed loop"
 @param [&inout] allocator : "Allocator for the returned point list"

 @return "Owned displaced polyline"
 @return? INVALID_GEO_PIPE_ARGS
*>
fn Vec3dList? curve_noise(
	Vec3d[] pts,
	double amp = 0.05,
	double freq = 2.0,
	int octaves = 3,
	uint seed = 0,
	PolyMesh* target = null,
	double offset = 0.004,
	bool pin_ends = false,
	bool closed = false,
	Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(amp) || amp < 0.0
		|| !math::is_finite(freq) || freq <= 1e-6
		|| octaves < 1 || octaves > 8
		|| !math::is_finite(offset))
	{
		return INVALID_GEO_PIPE_ARGS~;
	}

	Vec3d[] clean = geo_clean_curve(pts, closed)!;
	ScSurface surf;
	bool has_surf = false;
	if (target != null)
	{
		surf = sc_build_surface(target) ?? INVALID_GEO_PIPE_ARGS~!;
		has_surf = true;
	}

	sz n = clean.len;
	Vec3dList out;
	out.init(allocator);
	out.reserve(n);

	for (sz i = 0; i < n; i++)
	{
		double w = 1.0;
		if (pin_ends && !closed && n > 1)
		{
			double u = (double)i / (double)(n - 1);
			w = math::sin(u * math::PI);
		}

		Vec3d p = clean[i];
		Vec3f q = { (float)(p.x * freq), (float)(p.y * freq), (float)(p.z * freq) };
		double dx = ((double)kmath::fbm3(q + (Vec3f){ 13.1f, 0.0f, 0.0f }, octaves, seed) - 0.5) * 2.0;
		double dy = ((double)kmath::fbm3(q + (Vec3f){ 0.0f, 29.7f, 0.0f }, octaves, seed + 101) - 0.5) * 2.0;
		double dz = ((double)kmath::fbm3(q + (Vec3f){ 0.0f, 0.0f, 47.3f }, octaves, seed + 211) - 0.5) * 2.0;
		Vec3d d = (Vec3d){ dx, dy, dz } * (amp * w);

		if (has_surf)
		{
			ScSurfaceHit s0 = sc_nearest_surface(&surf, p);
			// Keep noise tangential to the surface before re-snapping so clearance stays consistent.
			Vec3d d_tan = d - s0.normal * d.dot(s0.normal);
			ScSurfaceHit s1 = sc_nearest_surface(&surf, p + d_tan);
			out.push(s1.point + s1.normal * offset);
		}
		else
		{
			out.push(p + d);
		}
	}
	return out;
}

<*
 Spawn organic offshoot curves branching off `spine`, optionally hugging `target` at clearance `offset`.

 @param [in] spine : "Parent 3D polyline (`spine.len >= 2`)"
 @param opts : "Branch density, length, angle, segment, and noise settings"
 @param [in] target : "Optional surface mesh for tendrils to crawl along (`null` for free-space branching)"
 @param [&inout] allocator : "Allocator owning the returned list and each branch polyline"

 @return "Owned list of branch polylines (caller frees each element and the outer list)"
 @return? INVALID_GEO_PIPE_ARGS
*>
fn CurveList? curve_branch(
	Vec3d[] spine,
	CurveBranchOpts opts,
	PolyMesh* target = null,
	Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(opts.spacing) || opts.spacing < 0.0
		|| !math::is_finite(opts.start_u) || !math::is_finite(opts.end_u)
		|| opts.start_u < 0.0 || opts.end_u > 1.0 || opts.end_u <= opts.start_u + 1e-6
		|| !math::is_finite(opts.len_min) || !math::is_finite(opts.len_max)
		|| opts.len_min <= 1e-6 || opts.len_max < opts.len_min
		|| !math::is_finite(opts.angle_min) || !math::is_finite(opts.angle_max)
		|| opts.angle_min <= 0.0 || opts.angle_max > 175.0 || opts.angle_max < opts.angle_min
		|| opts.segs < 2 || opts.segs > 128
		|| !math::is_finite(opts.noise_amp) || opts.noise_amp < 0.0
		|| !math::is_finite(opts.offset))
	{
		return INVALID_GEO_PIPE_ARGS~;
	}

	Vec3d[] clean = geo_clean_curve(spine, false)!;
	PathFrames pf = build_path_frames(clean, false, { 0.0, 0.0, 1.0 }) ?? INVALID_GEO_PIPE_ARGS~!;

	ScSurface surf;
	bool has_surf = false;
	if (target != null)
	{
		surf = sc_build_surface(target) ?? INVALID_GEO_PIPE_ARGS~!;
		has_surf = true;
	}

	double span_len = (opts.end_u - opts.start_u) * pf.total_len;
	int branch_count;
	if (opts.spacing > 0.0)
	{
		branch_count = math::clamp((int)math::floor(span_len / opts.spacing) + 1, 1, GEO_MAX_BRANCHES);
	}
	else
	{
		if (opts.count < 0 || opts.count > GEO_MAX_BRANCHES) return INVALID_GEO_PIPE_ARGS~;
		branch_count = opts.count;
	}

	CurveList out;
	out.init(allocator);
	defer catch
	{
		foreach (&b : out) b.free();
		out.free();
	}
	if (branch_count == 0) return out;
	out.reserve((sz)branch_count);

	long seed_l = (long)opts.seed;
	for (int bi = 0; bi < branch_count; bi++)
	{
		double frac = branch_count == 1 ? 0.5 : ((double)bi / (double)(branch_count - 1));
		double jitter_u = (kmath::det_rand((long)bi * 7 + 1, seed_l) - 0.5) * (0.4 / (double)math::max(branch_count, 2));
		double u = math::clamp(opts.start_u + (opts.end_u - opts.start_u) * frac + jitter_u, opts.start_u, opts.end_u);

		GeoArcSample root = geo_eval_arc(clean, &pf, false, u * pf.total_len);
		double r_len = kmath::det_rand((long)bi * 7 + 2, seed_l);
		double r_ang = kmath::det_rand((long)bi * 7 + 3, seed_l);
		double r_curl = kmath::det_rand((long)bi * 7 + 4, seed_l) - 0.5;
		double side = (bi % 2 == 0) ? 1.0 : -1.0;

		double blen = opts.len_min + (opts.len_max - opts.len_min) * r_len;
		double ang_rad = kmath::deg_to_rad(opts.angle_min + (opts.angle_max - opts.angle_min) * r_ang) * side;

		Vec3d cur = root.pos;
		Vec3d up_n = root.primary;
		if (has_surf)
		{
			ScSurfaceHit sh = sc_nearest_surface(&surf, cur);
			cur = sh.point + sh.normal * opts.offset;
			up_n = sh.normal;
		}

		Vec3d base_t = kmath::vec3d_safe_norm(root.tangent - up_n * up_n.dot(root.tangent));
		if (base_t.dot(base_t) <= 0.5)
		{
			Vec3d ref = math::abs(up_n.y) < 0.9 ? (Vec3d){ 0.0, 1.0, 0.0 } : (Vec3d){ 1.0, 0.0, 0.0 };
			base_t = kmath::vec3d_safe_norm(ref - up_n * up_n.dot(ref));
		}
		Vec3d dir = kmath::vec3d_safe_norm(geo_rotate_around_axis(base_t, up_n, ang_rad));
		double step_len = blen / (double)opts.segs;

		Vec3dList branch;
		branch.init(allocator);
		branch.reserve((sz)opts.segs + 1);
		branch.push(cur);

		for (int si = 1; si <= opts.segs; si++)
		{
			double curl_rad = (r_curl * 0.22 + (kmath::det_rand((long)(bi * 131 + si), seed_l) - 0.5) * 0.35)
				* (opts.noise_amp > 0.0 ? math::min(opts.noise_amp * 25.0, 1.5) : 0.0);
			dir = kmath::vec3d_safe_norm(geo_rotate_around_axis(dir, up_n, curl_rad));
			Vec3d next_p = cur + dir * step_len;

			if (has_surf)
			{
				ScSurfaceHit sh = sc_nearest_surface(&surf, next_p);
				next_p = sh.point + sh.normal * opts.offset;
				Vec3d delta = next_p - cur;
				Vec3d proj = kmath::vec3d_safe_norm(delta - sh.normal * delta.dot(sh.normal));
				if (proj.dot(proj) > 0.5) dir = proj;
				up_n = sh.normal;
			}
			else
			{
				Vec3d lateral = up_n.cross(dir);
				double wiggle = (kmath::det_rand((long)(bi * 197 + si), seed_l + 37) - 0.5) * 2.0 * opts.noise_amp;
				next_p += lateral * wiggle;
			}

			cur = next_p;
			branch.push(cur);
		}
		out.push(branch);
	}
	return out;
}

// --- Point Distribution ---

<*
 Sample oriented `PointFrame` stations uniformly along a 3D curve, with optional multi-row staggering and surface alignment.

 @param [in] pts : "Input 3D polyline (`>= 2` open, `>= 3` closed)"
 @param opts : "Spacing/count, range, multi-row, stagger, alignment, and offset options"
 @param [in] target : "Optional surface mesh used when `opts.align == SURFACE`"
 @param [&inout] allocator : "Allocator for the returned `PointFrame` list"

 @return "Owned list of oriented `PointFrame` samples"
 @return? INVALID_GEO_PIPE_ARGS
*>
fn List {PointFrame}? sample_curve(
	Vec3d[] pts,
	SampleCurveOpts opts,
	PolyMesh* target = null,
	Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(opts.spacing) || opts.spacing < 0.0
		|| !math::is_finite(opts.start_u) || !math::is_finite(opts.end_u)
		|| opts.start_u < 0.0 || opts.end_u > 1.0 || opts.end_u < opts.start_u
		|| opts.rows < 1 || opts.rows > 64
		|| !math::is_finite(opts.row_spacing)
		|| !math::is_finite(opts.stagger)
		|| !math::is_finite(opts.offset))
	{
		return INVALID_GEO_PIPE_ARGS~;
	}

	Vec3d[] clean = geo_clean_curve(pts, opts.closed)!;
	PathFrames pf = build_path_frames(clean, opts.closed, { 0.0, 0.0, 1.0 }) ?? INVALID_GEO_PIPE_ARGS~!;

	ScSurface surf;
	bool has_surf = false;
	if (target != null)
	{
		surf = sc_build_surface(target) ?? INVALID_GEO_PIPE_ARGS~!;
		has_surf = true;
	}

	double s_start = opts.start_u * pf.total_len;
	double s_end = opts.end_u * pf.total_len;
	double span = math::max(s_end - s_start, 0.0);

	int n_per_row;
	double step_s = 0.0;
	if (opts.spacing > 0.0)
	{
		if (opts.closed && opts.start_u <= 1e-9 && opts.end_u >= 1.0 - 1e-9)
		{
			n_per_row = math::max((int)math::round(span / opts.spacing), 1);
			step_s = span / (double)n_per_row;
		}
		else
		{
			n_per_row = (int)math::floor(span / opts.spacing) + 1;
			step_s = n_per_row > 1 ? (span / (double)(n_per_row - 1)) : 0.0;
		}
	}
	else
	{
		if (opts.count < 0 || opts.count > GEO_MAX_POINTS) return INVALID_GEO_PIPE_ARGS~;
		n_per_row = opts.count;
		if (opts.closed && opts.start_u <= 1e-9 && opts.end_u >= 1.0 - 1e-9)
		{
			step_s = n_per_row > 0 ? (span / (double)n_per_row) : 0.0;
		}
		else
		{
			step_s = n_per_row > 1 ? (span / (double)(n_per_row - 1)) : 0.0;
		}
	}

	if ((long)n_per_row * (long)opts.rows > (long)GEO_MAX_POINTS)
	{
		return INVALID_GEO_PIPE_ARGS~;
	}

	List {PointFrame} out;
	out.init(allocator);
	if (n_per_row == 0) return out;
	out.reserve((sz)n_per_row * (sz)opts.rows);

	int idx = 0;
	for (int row = 0; row < opts.rows; row++)
	{
		double lat_off = ((double)row - 0.5 * (double)(opts.rows - 1)) * opts.row_spacing;
		double row_shift = (row % 2 == 1) ? (opts.stagger * step_s) : 0.0;

		for (int i = 0; i < n_per_row; i++)
		{
			double s = s_start + step_s * (double)i + row_shift;
			if (!opts.closed && s > s_end + 1e-9) continue;
			if (opts.closed)
			{
				s = s - math::floor(s / pf.total_len) * pf.total_len;
			}
			else
			{
				s = math::clamp(s, s_start, s_end);
			}

			GeoArcSample sample = geo_eval_arc(clean, &pf, opts.closed, s);
			Vec3d up;
			Vec3d fwd = sample.tangent;
			switch (opts.align)
			{
				case TANGENT:
					up = sample.primary;
				case SURFACE:
					if (has_surf)
					{
						ScSurfaceHit sh = sc_nearest_surface(&surf, sample.pos);
						up = sh.normal;
					}
					else
					{
						up = sample.primary;
					}
				case UP:
					up = { 0.0, 1.0, 0.0 };
					Vec3d horiz = { fwd.x, 0.0, fwd.z };
					if (horiz.dot(horiz) > 1e-12) fwd = kmath::vec3d_safe_norm(horiz);
			}

			Vec3d side = kmath::vec3d_safe_norm(up.cross(fwd));
			Vec3d pos = sample.pos + side * lat_off;
			if (opts.align == SURFACE && has_surf)
			{
				ScSurfaceHit sh = sc_nearest_surface(&surf, pos);
				pos = sh.point + sh.normal * opts.offset;
				up = sh.normal;
			}
			else if (opts.offset != 0.0)
			{
				pos += up * opts.offset;
			}

			double u_val = pf.total_len > 1e-15 ? math::clamp(sample.s / pf.total_len, 0.0, 1.0) : 0.0;
			out.push(point_frame_from_axes(pos, up, fwd, u_val, sample.s, idx++));
		}
	}
	return out;
}

struct ScatterTri @local
{
	Vec3d p0;
	Vec3d p1;
	Vec3d p2;
	Vec3d n0;
	Vec3d n1;
	Vec3d n2;
	Vec3d face_n;
	double cdf;
}

struct GridCellKey @local
{
	long x;
	long y;
	long z;
}

fn uint GridCellKey.hash(self)
{
	ulong h = (ulong)self.x * 73856093uL ^ (ulong)self.y * 19349663uL ^ (ulong)self.z * 83492791uL;
	return (uint)kmath::splitmix64(h);
}

fn bool GridCellKey.equals(self, GridCellKey other) @operator(==)
{
	return self.x == other.x && self.y == other.y && self.z == other.z;
}

<*
 Scatter oriented `PointFrame` samples across faces of `m` matching `sel`, using area-weighted
 triangle sampling and optional 3D spatial-hash Poisson-disk spacing (`min_dist > 0`).

 @param [&in] m : "Source mesh to scatter across"
 @param sel : "Face selector restricting candidate faces"
 @param opts : "Count/density, Poisson spacing, alignment, offset, and seed options"
 @param [&inout] allocator : "Allocator for the returned `PointFrame` list"

 @return "Owned list of scattered `PointFrame` samples"
 @return? INVALID_GEO_PIPE_ARGS
*>
fn List {PointFrame}? scatter_surface(
	PolyMesh* m,
	FaceSelector sel,
	ScatterSurfaceOpts opts,
	Allocator allocator = mem) => @pool()
{
	if (m.faces.len() == 0 || m.verts.len() == 0) return INVALID_GEO_PIPE_ARGS~;
	if (!math::is_finite(opts.density) || opts.density < 0.0
		|| !math::is_finite(opts.min_dist) || opts.min_dist < 0.0
		|| !math::is_finite(opts.offset)
		|| opts.count < 0 || opts.count > GEO_MAX_POINTS)
	{
		return INVALID_GEO_PIPE_ARGS~;
	}

	List {sz} faces = select_faces(m, sel, tmem);
	if (faces.len() == 0)
	{
		List {PointFrame} empty;
		empty.init(allocator);
		return empty;
	}

	Vec3d[] verts = m.verts.array_view();
	sz n_verts = verts.len;
	sz n_faces = m.faces.len();

	// Build per-face normals and vertex->incident-face ranges so smooth normals honor `smooth_angle_deg`.
	Vec3d[] fnorms = alloc::new_array(tmem, Vec3d, n_faces);
	sz[] vf_count = alloc::new_array(tmem, sz, n_verts);
	for (sz fi = 0; fi < n_faces; fi++)
	{
		fnorms[fi] = m.face_normal(fi);
		uint[] loop = m.face_indices(fi);
		foreach (vi : loop) vf_count[vi]++;
	}
	sz[] vf_off = alloc::new_array(tmem, sz, n_verts + 1);
	for (sz vi = 0; vi < n_verts; vi++) vf_off[vi + 1] = vf_off[vi] + vf_count[vi];
	sz[] vf_cursor = alloc::new_array(tmem, sz, n_verts);
	for (sz vi = 0; vi < n_verts; vi++) vf_cursor[vi] = vf_off[vi];
	sz[] vf_list = alloc::new_array(tmem, sz, vf_off[n_verts]);
	for (sz fi = 0; fi < n_faces; fi++)
	{
		uint[] loop = m.face_indices(fi);
		foreach (vi : loop)
		{
			vf_list[vf_cursor[vi]++] = fi;
		}
	}

	sz max_ft = 0;
	foreach (fi : faces)
	{
		Face f = m.faces[fi];
		if (f.count >= 3 && f.count - 2 > max_ft) max_ft = f.count - 2;
	}
	if (max_ft == 0)
	{
		List {PointFrame} empty;
		empty.init(allocator);
		return empty;
	}

	sz[3][] face_tris = alloc::new_array(tmem, sz[3], max_ft);
	List {ScatterTri} tris;
	tris.tinit(faces.len() * 2 + 8);
	double total_area = 0.0;

	foreach (fi : faces)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len < 3) continue;
		Face f = m.faces[fi];
		bool use_smooth = f.smooth_mode == SMOOTH || (f.smooth_mode == INHERIT && m.smooth_shading);
		double ang_deg = f.smooth_mode == SMOOTH ? (double)f.smooth_angle_deg : (double)m.smooth_angle_deg;
		double cos_thresh = math::cos(kmath::deg_to_rad(math::clamp(ang_deg, 0.0, 180.0)));

		sz nt = triangulate_face_corners(verts, loop, { 0, 0, 0 }, face_tris);
		for (sz ti = 0; ti < nt; ti++)
		{
			uint[3] tri_v = {
				loop[face_tris[ti][0]],
				loop[face_tris[ti][1]],
				loop[face_tris[ti][2]],
			};
			Vec3d p0 = verts[tri_v[0]];
			Vec3d p1 = verts[tri_v[1]];
			Vec3d p2 = verts[tri_v[2]];
			Vec3d cross = (p1 - p0).cross(p2 - p0);
			double area2 = math::sqrt(cross.dot(cross));
			if (area2 <= 1e-15) continue;
			total_area += 0.5 * area2;
			Vec3d face_n = cross / area2;

			Vec3d[3] cn = { face_n, face_n, face_n };
			if (use_smooth)
			{
				for (int c = 0; c < 3; c++)
				{
					uint vi = tri_v[c];
					Vec3d acc = { 0.0, 0.0, 0.0 };
					for (sz k = vf_off[vi]; k < vf_off[vi + 1]; k++)
					{
						Vec3d an = fnorms[vf_list[k]];
						if (an.dot(face_n) >= cos_thresh - 1e-6) acc += an;
					}
					Vec3d unit = kmath::vec3d_safe_norm(acc);
					if (unit.dot(unit) > 0.5) cn[c] = unit;
				}
			}
			tris.push({
				.p0 = p0,
				.p1 = p1,
				.p2 = p2,
				.n0 = cn[0],
				.n1 = cn[1],
				.n2 = cn[2],
				.face_n = face_n,
				.cdf = total_area,
			});
		}
	}

	List {PointFrame} out;
	out.init(allocator);
	if (tris.len() == 0 || total_area <= 1e-15) return out;

	int target_count = opts.count > 0
		? opts.count
		: (int)math::round(total_area * opts.density);
	target_count = math::clamp(target_count, 0, GEO_MAX_POINTS);
	if (target_count == 0) return out;

	out.reserve((sz)target_count);

	bool use_poisson = opts.min_dist > 1e-9;
	double min_d2 = opts.min_dist * opts.min_dist;
	double inv_cell = use_poisson ? (1.0 / opts.min_dist) : 1.0;

	// Chained spatial hash using parallel head/next arrays in `tmem` for O(1) Poisson neighbor checks.
	HashMap {GridCellKey, sz} cell_head;
	sz[] next_in_cell;
	if (use_poisson)
	{
		cell_head.tinit((uint)math::min(target_count * 2 + 16, 131072));
		next_in_cell = alloc::new_array(tmem, sz, (sz)target_count);
	}

	int max_attempts = use_poisson
		? math::min(target_count * 16, 250000)
		: target_count;
	long seed_l = (long)opts.seed;
	sz tri_count = tris.len();

	for (int attempt = 0; attempt < max_attempts && (int)out.len() < target_count; attempt++)
	{
		double r_tri = kmath::det_rand((long)attempt * 5 + 0, seed_l) * total_area;
		double r1 = kmath::det_rand((long)attempt * 5 + 1, seed_l);
		double r2 = kmath::det_rand((long)attempt * 5 + 2, seed_l);
		double r_yaw = kmath::det_rand((long)attempt * 5 + 3, seed_l) * (2.0 * math::PI);

		// Binary search CDF for area-weighted triangle selection.
		sz lo = 0;
		sz hi = tri_count - 1;
		while (lo < hi)
		{
			sz mid = (lo + hi) / 2;
			if (tris[mid].cdf < r_tri)
			{
				lo = mid + 1;
			}
			else
			{
				hi = mid;
			}
		}

		ScatterTri* st = tris.get_ref(lo);
		double sr1 = math::sqrt(r1);
		double b0 = 1.0 - sr1;
		double b1 = sr1 * (1.0 - r2);
		double b2 = sr1 * r2;

		Vec3d surf_p = st.p0 * b0 + st.p1 * b1 + st.p2 * b2;
		Vec3d surf_n = kmath::vec3d_safe_norm(st.n0 * b0 + st.n1 * b1 + st.n2 * b2);
		if (surf_n.dot(surf_n) <= 0.5 || surf_n.dot(st.face_n) < 0.0) surf_n = st.face_n;
		Vec3d pos = surf_p + surf_n * opts.offset;

		if (use_poisson)
		{
			long cx = (long)math::floor(pos.x * inv_cell);
			long cy = (long)math::floor(pos.y * inv_cell);
			long cz = (long)math::floor(pos.z * inv_cell);

			bool too_close = false;
			for CELLS: (long dx = -1; dx <= 1; dx++)
			{
				for (long dy = -1; dy <= 1; dy++)
				{
					for (long dz = -1; dz <= 1; dz++)
					{
						GridCellKey key = { cx + dx, cy + dy, cz + dz };
						if (try head = cell_head.get(key))
						{
							sz cur = head;
							while (cur >= 0)
							{
								if ((out[cur].pos - pos).length_sq() < min_d2)
								{
									too_close = true;
									break CELLS;
								}
								cur = next_in_cell[cur];
							}
						}
					}
				}
			}
			if (too_close) continue;

			sz new_idx = out.len();
			GridCellKey own_key = { cx, cy, cz };
			sz prev_head = cell_head.get(own_key) ?? -1;
			next_in_cell[new_idx] = prev_head;
			cell_head.set(own_key, new_idx);
		}

		Vec3d up = (opts.align == UP) ? (Vec3d){ 0.0, 1.0, 0.0 } : surf_n;
		Vec3d b_u;
		Vec3d b_v;
		kmath::orthonormal_basis_d(up, &b_u, &b_v);
		Vec3d fwd = kmath::vec3d_safe_norm(b_u * math::cos(r_yaw) + b_v * math::sin(r_yaw));
		out.push(point_frame_from_axes(pos, up, fwd, 0.0, 0.0, (int)out.len()));
	}
	return out;
}

// --- Point Modifiers ---

<*
 Apply deterministic per-point position, local-frame rotation, scale, and color-tint jitter.

 @param [in] pts : "Input `PointFrame` array"
 @param opts : "Jitter amplitudes, scale bounds, color ramp, and seed"
 @param [&inout] allocator : "Allocator for the returned `PointFrame` list"

 @return "Owned jittered `PointFrame` list"
 @return? INVALID_GEO_PIPE_ARGS
*>
fn List {PointFrame}? jitter_points(
	PointFrame[] pts,
	JitterPointsOpts opts,
	Allocator allocator = mem)
{
	if (!kmath::is_finite_vec3d(opts.pos_amt)
		|| !kmath::is_finite_vec3d(opts.rot_deg)
		|| !kmath::is_finite_vec3d(opts.scale_min)
		|| !kmath::is_finite_vec3d(opts.scale_max)
		|| opts.scale_min.x <= 0.0 || opts.scale_min.y <= 0.0 || opts.scale_min.z <= 0.0
		|| opts.scale_max.x < opts.scale_min.x
		|| opts.scale_max.y < opts.scale_min.y
		|| opts.scale_max.z < opts.scale_min.z)
	{
		return INVALID_GEO_PIPE_ARGS~;
	}

	List {PointFrame} out;
	out.init(allocator);
	out.reserve(pts.len);
	long seed_l = (long)opts.seed;

	foreach (i, p : pts)
	{
		PointFrame q = p;
		long base = (long)i * 11;

		double jpx = (kmath::det_rand(base + 0, seed_l) - 0.5) * 2.0 * opts.pos_amt.x;
		double jpy = (kmath::det_rand(base + 1, seed_l) - 0.5) * 2.0 * opts.pos_amt.y;
		double jpz = (kmath::det_rand(base + 2, seed_l) - 0.5) * 2.0 * opts.pos_amt.z;
		if (opts.local_pos)
		{
			Vec3d right = kmath::quat_rotate_vec3d(q.quat, { 1.0, 0.0, 0.0 });
			Vec3d up = kmath::quat_rotate_vec3d(q.quat, { 0.0, 1.0, 0.0 });
			Vec3d fwd = kmath::quat_rotate_vec3d(q.quat, { 0.0, 0.0, 1.0 });
			q.pos += right * jpx + up * jpy + fwd * jpz;
		}
		else
		{
			q.pos += { jpx, jpy, jpz };
		}

		double jrx = (kmath::det_rand(base + 3, seed_l) - 0.5) * 2.0 * opts.rot_deg.x;
		double jry = (kmath::det_rand(base + 4, seed_l) - 0.5) * 2.0 * opts.rot_deg.y;
		double jrz = (kmath::det_rand(base + 5, seed_l) - 0.5) * 2.0 * opts.rot_deg.z;
		if (jrx != 0.0 || jry != 0.0 || jrz != 0.0)
		{
			Vec4d dq = kmath::quat_from_euler_deg({ jrx, jry, jrz });
			q.quat = kmath::quat_norm(kmath::quat_mul(q.quat, dq));
			q.euler_deg = kmath::quat_to_euler_deg(q.quat);
			q.normal = kmath::vec3d_safe_norm(kmath::quat_rotate_vec3d(q.quat, { 0.0, 1.0, 0.0 }));
			q.tangent = kmath::vec3d_safe_norm(kmath::quat_rotate_vec3d(q.quat, { 0.0, 0.0, 1.0 }));
		}

		if (opts.uniform_scale)
		{
			double t = kmath::det_rand(base + 6, seed_l);
			double sx = opts.scale_min.x + (opts.scale_max.x - opts.scale_min.x) * t;
			double sy = opts.scale_min.y + (opts.scale_max.y - opts.scale_min.y) * t;
			double sz_v = opts.scale_min.z + (opts.scale_max.z - opts.scale_min.z) * t;
			q.scale = { q.scale.x * sx, q.scale.y * sy, q.scale.z * sz_v };
		}
		else
		{
			double tx = kmath::det_rand(base + 6, seed_l);
			double ty = kmath::det_rand(base + 7, seed_l);
			double tz = kmath::det_rand(base + 8, seed_l);
			q.scale = {
				q.scale.x * (opts.scale_min.x + (opts.scale_max.x - opts.scale_min.x) * tx),
				q.scale.y * (opts.scale_min.y + (opts.scale_max.y - opts.scale_min.y) * ty),
				q.scale.z * (opts.scale_min.z + (opts.scale_max.z - opts.scale_min.z) * tz),
			};
		}

		if (opts.has_color)
		{
			float tc = (float)kmath::det_rand(base + 9, seed_l);
			q.color = {
				opts.color_a.x + (opts.color_b.x - opts.color_a.x) * tc,
				opts.color_a.y + (opts.color_b.y - opts.color_a.y) * tc,
				opts.color_a.z + (opts.color_b.z - opts.color_a.z) * tc,
				opts.color_a.w + (opts.color_b.w - opts.color_a.w) * tc,
			};
			q.has_color = true;
		}
		out.push(q);
	}
	return out;
}

fn bool geo_point_inside_bvh(TriBvh* bvh, Vec3d p) @local
{
	if (!bvh.bounds.contains_point(p)) return false;
	Vec3d dir = kmath::vec3d_safe_norm({ 0.7311, 0.5193, 0.4423 });
	Vec3d cur = p;
	int hits = 0;
	for (int step = 0; step < 32; step++)
	{
		TriBvhRayHit? rh = tri_bvh_raycast(bvh, cur, dir);
		if (catch rh) break;
		hits++;
		cur = rh.point + dir * 1e-5;
	}
	return (hits & 1) == 1;
}

<*
 Filter `PointFrame` samples by height, slope, curve parameter, probability, 3D FBM clump noise,
 and minimum clearance from an optional mesh or point cloud.

 @param [in] pts : "Input `PointFrame` array"
 @param opts : "Filtering thresholds and seed"
 @param [in] avoid_mesh : "Optional mesh to keep clear of by `opts.avoid_dist` (`null` if unused)"
 @param [in] avoid_pts : "Optional reference positions to keep clear of by `opts.avoid_dist`"
 @param [&inout] allocator : "Allocator for the returned `PointFrame` list"

 @return "Owned filtered `PointFrame` list"
 @return? INVALID_GEO_PIPE_ARGS
*>
fn List {PointFrame}? filter_points(
	PointFrame[] pts,
	FilterPointsOpts opts,
	PolyMesh* avoid_mesh = null,
	Vec3d[] avoid_pts = {},
	Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(opts.prob) || opts.prob < 0.0 || opts.prob > 1.0
		|| !math::is_finite(opts.avoid_dist) || opts.avoid_dist < 0.0
		|| (opts.has_noise && (!math::is_finite(opts.noise_scale) || opts.noise_scale <= 1e-6)))
	{
		return INVALID_GEO_PIPE_ARGS~;
	}

	TriBvh avoid_bvh;
	bool has_avoid_bvh = false;
	if (avoid_mesh != null && opts.avoid_dist > 0.0 && avoid_mesh.faces.len() > 0)
	{
		avoid_bvh = tri_bvh_build_mesh(avoid_mesh) ?? INVALID_GEO_PIPE_ARGS~!;
		has_avoid_bvh = true;
	}

	double avoid_d2 = opts.avoid_dist * opts.avoid_dist;
	long seed_l = (long)opts.seed;

	List {PointFrame} out;
	out.init(allocator);
	out.reserve(pts.len);

	foreach (i, p : pts)
	{
		if (opts.has_min_y && p.pos.y < opts.min_y) continue;
		if (opts.has_max_y && p.pos.y > opts.max_y) continue;
		if (opts.has_min_u && p.u < opts.min_u) continue;
		if (opts.has_max_u && p.u > opts.max_u) continue;

		if (opts.has_min_slope || opts.has_max_slope)
		{
			double ny = math::clamp(p.normal.y, -1.0, 1.0);
			double slope_deg = kmath::rad_to_deg(math::acos(ny));
			if (opts.has_min_slope && slope_deg < opts.min_slope_deg) continue;
			if (opts.has_max_slope && slope_deg > opts.max_slope_deg) continue;
		}

		if (opts.prob < 1.0 && kmath::det_rand((long)i * 3 + 1, seed_l) > opts.prob) continue;

		if (opts.has_noise)
		{
			Vec3f q = {
				(float)(p.pos.x * opts.noise_scale),
				(float)(p.pos.y * opts.noise_scale),
				(float)(p.pos.z * opts.noise_scale),
			};
			double nv = (double)kmath::fbm3(q, 3, opts.seed);
			if (nv < opts.noise_min || nv > opts.noise_max) continue;
		}

		if (has_avoid_bvh)
		{
			if (@ok(tri_bvh_nearest(&avoid_bvh, p.pos, avoid_d2))
				|| geo_point_inside_bvh(&avoid_bvh, p.pos))
			{
				continue;
			}
		}

		if (avoid_pts.len > 0 && opts.avoid_dist > 0.0)
		{
			bool too_close = false;
			foreach (ap : avoid_pts)
			{
				if ((p.pos - ap).length_sq() < avoid_d2)
				{
					too_close = true;
					break;
				}
			}
			if (too_close) continue;
		}

		PointFrame kept = p;
		kept.index = (int)out.len();
		out.push(kept);
	}
	return out;
}

<*
 Project or raycast-drop `PointFrame` samples onto `target`, optionally blending orientation toward surface normals.

 @param [in] pts : "Input `PointFrame` array"
 @param [&in] target : "Target surface mesh"
 @param opts : "Snap mode (`NEAREST` or `DROP`), ray direction, offset, and normal alignment blend"
 @param [&inout] allocator : "Allocator for the returned `PointFrame` list"

 @return "Owned snapped `PointFrame` list"
 @return? INVALID_GEO_PIPE_ARGS
*>
fn List {PointFrame}? snap_points(
	PointFrame[] pts,
	PolyMesh* target,
	SnapPointsOpts opts,
	Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(opts.offset)
		|| !math::is_finite(opts.lift) || opts.lift < 0.0
		|| !math::is_finite(opts.max_dist) || opts.max_dist < 0.0
		|| !math::is_finite(opts.align_normal) || opts.align_normal < 0.0 || opts.align_normal > 1.0
		|| !kmath::is_finite_vec3d(opts.dir))
	{
		return INVALID_GEO_PIPE_ARGS~;
	}

	Vec3d ray_dir = kmath::vec3d_safe_norm(opts.dir);
	if (opts.mode == DROP && ray_dir.dot(ray_dir) <= 0.5) return INVALID_GEO_PIPE_ARGS~;

	ScSurface surf = sc_build_surface(target) ?? INVALID_GEO_PIPE_ARGS~!;
	double ray_limit = opts.max_dist > 0.0 ? (opts.max_dist + opts.lift) : double::max;

	List {PointFrame} out;
	out.init(allocator);
	out.reserve(pts.len);

	foreach (p : pts)
	{
		Vec3d hit_p;
		Vec3d hit_n;
		switch (opts.mode)
		{
			case NEAREST:
				ScSurfaceHit sh = sc_nearest_surface(&surf, p.pos);
				hit_p = sh.point;
				hit_n = sh.normal;
			case DROP:
				Vec3d origin = p.pos - ray_dir * opts.lift;
				TriBvhRayHit? rh = tri_bvh_raycast(&surf.bvh, origin, ray_dir, ray_limit);
				if (catch rh)
				{
					if (opts.drop_misses) continue;
					PointFrame keep = p;
					keep.index = (int)out.len();
					out.push(keep);
					continue;
				}
				hit_p = rh.point;
				hit_n = geo_surface_hit_normal(&surf, rh.tri_idx, rh.bary);
				if (hit_n.dot(ray_dir) > 0.0) hit_n = -hit_n;
		}

		PointFrame q = p;
		q.pos = hit_p + hit_n * opts.offset;
		if (opts.align_normal > 0.0)
		{
			PointFrame aligned = point_frame_from_axes(q.pos, hit_n, q.tangent, q.u, q.dist, (int)out.len());
			if (opts.align_normal >= 1.0 - 1e-9)
			{
				q.quat = aligned.quat;
			}
			else
			{
				q.quat = kmath::quat_slerp(q.quat, aligned.quat, opts.align_normal);
			}
			q.euler_deg = kmath::quat_to_euler_deg(q.quat);
			q.normal = kmath::vec3d_safe_norm(kmath::quat_rotate_vec3d(q.quat, { 0.0, 1.0, 0.0 }));
			q.tangent = kmath::vec3d_safe_norm(kmath::quat_rotate_vec3d(q.quat, { 0.0, 0.0, 1.0 }));
		}
		q.index = (int)out.len();
		out.push(q);
	}
	return out;
}

<* Result of a single raycast or nearest-point query against a mesh surface. *>
struct SurfaceHitResult
{
	bool hit;
	Vec3d pos;
	Vec3d normal;
	double dist;
}

<*
 Query a mesh surface either by casting a ray (`use_ray=true`) or finding the nearest point (`use_ray=false`).

 On ray hits, `normal` preserves the outward interpolated surface normal (even when cast from inside
 a watertight shell) and `pos` is shifted by `normal * offset`.

 @param [in] target : "Surface mesh to query (`null` or empty returns a miss)"
 @param origin : "Ray origin or query point in world meters"
 @param dir : "Ray direction when `use_ray` is true"
 @param use_ray : "True for raycast mode, false for nearest-surface mode"
 @param max_dist : "Maximum distance in meters (`0` = unlimited)"
 @param offset : "Normal offset added to the returned `pos` in meters"

 @return "Hit record with `hit`, `pos`, outward `normal`, and distance `dist`"
 @return? INVALID_GEO_PIPE_ARGS
*>
fn SurfaceHitResult? query_surface_hit(
	PolyMesh* target,
	Vec3d origin,
	Vec3d dir = { 0.0, -1.0, 0.0 },
	bool use_ray = false,
	double max_dist = 0.0,
	double offset = 0.0) => @pool()
{
	if (!kmath::is_finite_vec3d(origin)
		|| !kmath::is_finite_vec3d(dir)
		|| !math::is_finite(max_dist) || max_dist < 0.0
		|| !math::is_finite(offset))
	{
		return INVALID_GEO_PIPE_ARGS~;
	}

	Vec3d ray_dir = { 0.0, 0.0, 0.0 };
	if (use_ray)
	{
		ray_dir = kmath::vec3d_safe_norm(dir);
		if (ray_dir.dot(ray_dir) <= 0.5) return INVALID_GEO_PIPE_ARGS~;
	}

	SurfaceHitResult miss = {
		.hit = false,
		.pos = origin,
		.normal = { 0.0, 1.0, 0.0 },
		.dist = 0.0,
	};
	if (target == null || target.is_empty()) return miss;

	ScSurface? surf = sc_build_surface(target);
	if (catch surf) return miss;

	if (use_ray)
	{
		double ray_limit = max_dist > 0.0 ? max_dist : double::max;
		TriBvhRayHit? rh = tri_bvh_raycast(&surf.bvh, origin, ray_dir, ray_limit);
		if (catch rh) return miss;
		Vec3d n = geo_surface_hit_normal(&surf, rh.tri_idx, rh.bary);
		return {
			.hit = true,
			.pos = rh.point + n * offset,
			.normal = n,
			.dist = rh.t,
		};
	}

	ScSurfaceHit sh = sc_nearest_surface(&surf, origin);
	double d = (sh.point - origin).length();
	if (max_dist > 0.0 && d > max_dist) return miss;
	return {
		.hit = true,
		.pos = sh.point + sh.normal * offset,
		.normal = sh.normal,
		.dist = d,
	};
}

// --- Curve-to-Tube Builder ---

<*
 Build a watertight tapered tubular mesh directly along a 3D polyline, linearly interpolating radius `r0 -> r1`.

 @param [in] pts : "3D spine polyline (`>= 2` open, `>= 3` closed)"
 @param r0 : "Start radius in meters (`> 0`)"
 @param r1 : "End radius in meters (`> 0`)"
 @param segs : "Cross-section segment count (`3..64`) used when `profile` is empty"
 @param [in] profile : "Optional closed 2D cross-section polygon"
 @param closed : "True when the spine forms a closed loop"
 @param cap_start : "Start endcap style when open"
 @param cap_end : "End endcap style when open"
 @param twist_deg : "Total roll twist in degrees along arc length"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned watertight tubular `PolyMesh`"
 @return? INVALID_GEO_PIPE_ARGS, INVALID_BUILDER_ARGS
*>
fn PolyMesh? build_curve_tube(
	Vec3d[] pts,
	double r0,
	double r1,
	int segs = 6,
	Vec2d[] profile = {},
	bool closed = false,
	LoftCapMode cap_start = FLAT,
	LoftCapMode cap_end = FLAT,
	double twist_deg = 0.0,
	Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(r0) || r0 <= 1e-6
		|| !math::is_finite(r1) || r1 <= 1e-6)
	{
		return INVALID_GEO_PIPE_ARGS~;
	}

	Vec3d[] clean = geo_clean_curve(pts, closed)!;
	PathFrames pf = build_path_frames(clean, closed, { 0.0, 0.0, 1.0 }) ?? INVALID_GEO_PIPE_ARGS~!;

	TubeStation[] stations = alloc::new_array(tmem, TubeStation, clean.len);
	for (sz i = 0; i < clean.len; i++)
	{
		double u = pf.total_len > 1e-15 ? (pf.arc_s[i] / pf.total_len) : 0.0;
		double r = r0 + (r1 - r0) * u;
		stations[i] = { .pos = clean[i], .rx = r, .rz = r, .roll_deg = 0.0 };
	}

	return build_tube(
		stations,
		segs: segs,
		profile: profile,
		closed_caps: !closed,
		closed_loop: closed,
		cap_start: cap_start,
		cap_end: cap_end,
		twist_deg: twist_deg,
		allocator: allocator);
}
