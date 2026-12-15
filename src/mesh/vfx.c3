<*
 UV-mapped procedural VFX mesh generators in native right-handed Y-up space (`1.0 = 1m`).

 Every generator populates continuous per-corner `[0, 1]^2` UVs (`m.uvs.len() == m.face_verts.len()`)
 ready for scrolling noise, gradient masks, and flipbook shaders.
*>
module kiln::mesh;

import std::collections::list;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when a VFX generator receives invalid, degenerate, or out-of-range arguments. *>
excuse INVALID_VFX_ARGS;

<* Upper safety cap on radial/ring/length subdivisions for VFX meshes. *>
const int MAX_VFX_SEGS = 256;

fn bool vfx_pos(double v) @local @inline => math::is_finite(v) && v > 0.0;

fn bool vfx_nonneg(double v) @local @inline => math::is_finite(v) && v >= 0.0;

fn void push_quad_with_uvs(
	PolyMesh* out,
	uint[4] idx,
	Vec2f[4] uvs) @local @inline
{
	out.add_face(idx[..]);
	out.uvs.push(uvs[0]);
	out.uvs.push(uvs[1]);
	out.uvs.push(uvs[2]);
	out.uvs.push(uvs[3]);
}

fn void push_tri_with_uvs(
	PolyMesh* out,
	uint[3] idx,
	Vec2f[3] uvs) @local @inline
{
	out.add_face(idx[..]);
	out.uvs.push(uvs[0]);
	out.uvs.push(uvs[1]);
	out.uvs.push(uvs[2]);
}

// Centripetal (alpha = 0.5) Catmull-Rom evaluation between `p1` and `p2` at local `u` in `[0, 1]`.
fn Vec3d vfx_catmull_rom(Vec3d p0, Vec3d p1, Vec3d p2, Vec3d p3, double u) @local
{
	double dist12 = (p2 - p1).length();
	if (dist12 <= 1e-15) return p1;

	double d12 = math::sqrt(dist12);
	double dist01 = (p1 - p0).length();
	double dist23 = (p3 - p2).length();
	double d01 = dist01 > 1e-15 ? math::sqrt(dist01) : d12;
	double d23 = dist23 > 1e-15 ? math::sqrt(dist23) : d12;

	double t0 = 0.0;
	double t1 = d01;
	double t2 = t1 + d12;
	double t3 = t2 + d23;
	double t = t1 + u * d12;

	Vec3d a1 = p0 * ((t1 - t) / (t1 - t0)) + p1 * ((t - t0) / (t1 - t0));
	Vec3d a2 = p1 * ((t2 - t) / (t2 - t1)) + p2 * ((t - t1) / (t2 - t1));
	Vec3d a3 = p2 * ((t3 - t) / (t3 - t2)) + p3 * ((t - t2) / (t3 - t2));

	Vec3d b1 = a1 * ((t2 - t) / (t2 - t0)) + a2 * ((t - t0) / (t2 - t0));
	Vec3d b2 = a2 * ((t3 - t) / (t3 - t1)) + a3 * ((t - t1) / (t3 - t1));

	return b1 * ((t2 - t) / (t2 - t1)) + b2 * ((t - t1) / (t2 - t1));
}

fn Vec3d vfx_transport_normal(Vec3d n_prev, Vec3d t_prev, Vec3d t_cur) @local
{
	Vec3d v = t_prev.cross(t_cur);
	double sin_a = v.length();
	double cos_a = math::clamp(t_prev.dot(t_cur), -1.0, 1.0);

	Vec3d n_rot = n_prev;
	if (sin_a > 1e-12)
	{
		Vec3d u = v / sin_a;
		n_rot = n_prev * cos_a
			+ u.cross(n_prev) * sin_a
			+ u * (u.dot(n_prev) * (1.0 - cos_a));
	}

	Vec3d ortho = kmath::vec3d_safe_norm(n_rot - t_cur * t_cur.dot(n_rot));
	if (ortho.length_sq() > 0.5) return ortho;

	Vec3d ref = math::abs(t_cur.y) < 0.9 ? (Vec3d){ 0, 1, 0 } : (Vec3d){ 0, 0, 1 };
	return kmath::vec3d_safe_norm(ref - t_cur * t_cur.dot(ref));
}

<*
 Create a UV-mapped ribbon strip swept along a 3D polyline using minimal-twist parallel-transport frames.

 When `segs > 0`, resamples `points` via centripetal Catmull-Rom to `segs + 1` stations; when
 `segs <= 0`, uses the deduplicated input points directly. UVs map `u` in `[0, 1]` across ribbon
 width and `v` in `[0, 1]` by true arc length along the path.

 @param [in] points : "3D path control points (`points.len >= 2`, all finite)"
 @param width : "Maximum ribbon width in meters (> 0)"
 @param twist_deg : "Cumulative twist roll in degrees along the path"
 @param taper : "Endpoint width taper in `[0, 1]` (`0` = constant width, `1` = pointed ends)"
 @param segs : "Resampling segment count (`0` uses `points` directly; `1..256` resamples)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned UV-mapped open ribbon mesh"
 @return? INVALID_VFX_ARGS
*>
fn PolyMesh? vfx_ribbon(
	Vec3d[] points,
	double width = 0.2,
	double twist_deg = 0.0,
	double taper = 0.0,
	int segs = 0,
	Allocator allocator = mem)
{
	if (points.len < 2 || !vfx_pos(width) || !math::is_finite(twist_deg)
		|| !math::is_finite(taper) || taper < 0.0 || taper > 1.0
		|| segs > MAX_VFX_SEGS)
	{
		return INVALID_VFX_ARGS~;
	}
	foreach (p : points)
	{
		if (!kmath::is_finite_vec3d(p)) return INVALID_VFX_ARGS~;
	}

	// Scratch lives on heap `mem` with `defer` so passing `allocator = tmem` never aliases an inner pool.
	Vec3d[] clean = alloc::new_array(mem, Vec3d, points.len);
	defer alloc::free(mem, clean);
	sz clean_n = 0;
	foreach (p : points)
	{
		if (clean_n > 0 && (p - clean[clean_n - 1]).length_sq() <= 1e-24) continue;
		clean[clean_n++] = p;
	}
	if (clean_n < 2) return INVALID_VFX_ARGS~;

	Vec3d[] pts;
	Vec3d[] resampled = {};
	defer if (resampled.len > 0) alloc::free(mem, resampled);

	if (segs > 0)
	{
		sz out_count = (sz)segs + 1;
		resampled = alloc::new_array(mem, Vec3d, out_count);
		sz num_spans = clean_n - 1;
		for (sz i = 0; i < out_count; i++)
		{
			if (i == 0)
			{
				resampled[0] = clean[0];
				continue;
			}
			if (i == (sz)segs)
			{
				resampled[i] = clean[clean_n - 1];
				continue;
			}
			double s = ((double)i / (double)segs) * (double)num_spans;
			sz span = (sz)math::floor(s);
			double u = s - (double)span;
			if (span >= num_spans)
			{
				span = num_spans - 1;
				u = 1.0;
			}
			if (clean_n == 2)
			{
				resampled[i] = clean[0] * (1.0 - u) + clean[1] * u;
			}
			else
			{
				Vec3d p1 = clean[span];
				Vec3d p2 = clean[span + 1];
				Vec3d p0 = span == 0 ? (p1 + (p1 - p2)) : clean[span - 1];
				Vec3d p3 = (span + 2 >= clean_n) ? (p2 + (p2 - p1)) : clean[span + 2];
				resampled[i] = vfx_catmull_rom(p0, p1, p2, p3, u);
			}
		}

		// Collapse any coincident resampled vertices before framing.
		sz rn = 0;
		for (sz i = 0; i < out_count; i++)
		{
			if (rn > 0 && (resampled[i] - resampled[rn - 1]).length_sq() <= 1e-24) continue;
			resampled[rn++] = resampled[i];
		}
		if (rn < 2) return INVALID_VFX_ARGS~;
		pts = resampled[:rn];
	}
	else
	{
		pts = clean[:clean_n];
	}

	sz n = pts.len;
	double[] arc_s = alloc::new_array(mem, double, n);
	defer alloc::free(mem, arc_s);
	arc_s[0] = 0.0;
	for (sz i = 1; i < n; i++)
	{
		arc_s[i] = arc_s[i - 1] + (pts[i] - pts[i - 1]).length();
	}
	double total_len = arc_s[n - 1];
	if (total_len <= 1e-9) return INVALID_VFX_ARGS~;

	Vec3d[] tangents = alloc::new_array(mem, Vec3d, n);
	defer alloc::free(mem, tangents);
	for (sz i = 0; i < n; i++)
	{
		if (i == 0)
		{
			tangents[i] = kmath::vec3d_safe_norm(pts[1] - pts[0]);
		}
		else if (i == n - 1)
		{
			tangents[i] = kmath::vec3d_safe_norm(pts[n - 1] - pts[n - 2]);
		}
		else
		{
			Vec3d d0 = kmath::vec3d_safe_norm(pts[i] - pts[i - 1]);
			Vec3d d1 = kmath::vec3d_safe_norm(pts[i + 1] - pts[i]);
			Vec3d avg = kmath::vec3d_safe_norm(d0 + d1);
			tangents[i] = avg.length_sq() > 0.5 ? avg : d1;
		}
		if (tangents[i].length_sq() < 0.5) return INVALID_VFX_ARGS~;
	}

	PolyMesh out;
	out.init(allocator);
	out.verts.reserve(n * 2);
	out.faces.reserve(n - 1);
	out.face_verts.reserve((n - 1) * 4);
	out.uvs.reserve((n - 1) * 4);

	Vec3d ref = math::abs(tangents[0].y) < 0.9 ? (Vec3d){ 0, 1, 0 } : (Vec3d){ 0, 0, 1 };
	Vec3d cur_n = kmath::vec3d_safe_norm(ref - tangents[0] * tangents[0].dot(ref));
	double twist_rad = kmath::deg_to_rad(twist_deg);
	double half_w = width * 0.5;

	bool point_ends = n >= 3 && taper >= 1.0 - 1e-9;
	double[] v_coord = alloc::new_array(mem, double, n);
	defer alloc::free(mem, v_coord);
	uint[] left_id = alloc::new_array(mem, uint, n);
	defer alloc::free(mem, left_id);
	uint[] right_id = alloc::new_array(mem, uint, n);
	defer alloc::free(mem, right_id);

	for (sz i = 0; i < n; i++)
	{
		if (i > 0) cur_n = vfx_transport_normal(cur_n, tangents[i - 1], tangents[i]);
		Vec3d base_side = cur_n.cross(tangents[i]);

		double v = arc_s[i] / total_len;
		v_coord[i] = v;

		if (point_ends && (i == 0 || i == n - 1))
		{
			uint tip = out.add_vert(pts[i]);
			left_id[i] = tip;
			right_id[i] = tip;
			continue;
		}

		double rot = twist_rad * v;
		Vec3d side = base_side * math::cos(rot) + cur_n * math::sin(rot);
		double w_scale = (1.0 - taper) + taper * math::sin(math::PI * v);
		if (n == 2 && w_scale < 1e-3) w_scale = 1e-3;
		double hw = half_w * w_scale;

		left_id[i] = out.add_vert(pts[i] - side * hw);
		right_id[i] = out.add_vert(pts[i] + side * hw);
	}

	for (sz i = 0; i + 1 < n; i++)
	{
		float v0 = (float)v_coord[i];
		float v1 = (float)v_coord[i + 1];
		if (point_ends && i == 0)
		{
			push_tri_with_uvs(&out, { left_id[0], left_id[1], right_id[1] }, {
				{ 0.5f, v0 },
				{ 0.0f, v1 },
				{ 1.0f, v1 },
			});
		}
		else if (point_ends && i + 1 == n - 1)
		{
			push_tri_with_uvs(&out, { left_id[i], left_id[i + 1], right_id[i] }, {
				{ 0.0f, v0 },
				{ 0.5f, v1 },
				{ 1.0f, v0 },
			});
		}
		else
		{
			push_quad_with_uvs(&out, { left_id[i], left_id[i + 1], right_id[i + 1], right_id[i] }, {
				{ 0.0f, v0 },
				{ 0.0f, v1 },
				{ 1.0f, v1 },
				{ 1.0f, v0 },
			});
		}
	}

	return out;
}

<*
 Create a curved crescent weapon-slash ribbon centered around `+Z` forward.

 Sweeps `-arc_deg / 2 .. +arc_deg / 2` around `+Y`, optionally tilted around `+Z` by `tilt_deg`.
 UVs map `u` in `[0, 1]` radially from inner to outer edge and `v` in `[0, 1]` along the sweep.

 @param radius : "Outer arc radius in meters (> 0)"
 @param arc_deg : "Total angular sweep in degrees (`(0, 360]`)"
 @param width : "Maximum radial ribbon width in meters (`(0, radius]`)"
 @param tilt_deg : "Roll tilt angle around `+Z` in degrees"
 @param taper : "Tip width taper in `[0, 1]` (`0` = uniform width, `1` = sharp points)"
 @param segs : "Sweep segments along the arc (1..256)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned UV-mapped slash mesh"
 @return? INVALID_VFX_ARGS
*>
fn PolyMesh? vfx_slash(
	double radius = 1.0,
	double arc_deg = 150.0,
	double width = 0.35,
	double tilt_deg = 0.0,
	double taper = 0.85,
	int segs = 32,
	Allocator allocator = mem)
{
	if (!vfx_pos(radius) || !vfx_pos(arc_deg) || arc_deg > 360.0
		|| !vfx_pos(width) || width > radius
		|| !math::is_finite(tilt_deg)
		|| !math::is_finite(taper) || taper < 0.0 || taper > 1.0
		|| segs < 1 || segs > MAX_VFX_SEGS)
	{
		return INVALID_VFX_ARGS~;
	}

	PolyMesh out;
	out.init(allocator);
	sz n = (sz)segs + 1;
	out.verts.reserve(n * 2);
	out.faces.reserve((sz)segs);
	out.face_verts.reserve((sz)segs * 4);
	out.uvs.reserve((sz)segs * 4);

	double arc_rad = kmath::deg_to_rad(arc_deg);
	double half_arc = arc_rad * 0.5;
	Mat4d tilt = tilt_deg != 0.0 ? kmath::mat4d_rotate_z(kmath::deg_to_rad(tilt_deg)) : kmath::mat4d_identity();
	bool use_tilt = tilt_deg != 0.0;
	bool point_ends = segs >= 2 && taper >= 1.0 - 1e-9;

	uint[MAX_VFX_SEGS + 1] in_ids;
	uint[MAX_VFX_SEGS + 1] out_ids;
	float[MAX_VFX_SEGS + 1] v_vals;

	for (int i = 0; i <= segs; i++)
	{
		double v = (double)i / (double)segs;
		v_vals[i] = (float)v;
		double theta = -half_arc + v * arc_rad;
		Vec3d dir = { math::sin(theta), 0.0, math::cos(theta) };

		if (point_ends && (i == 0 || i == segs))
		{
			Vec3d p_tip = dir * radius;
			if (use_tilt) p_tip = tilt.mul_point(p_tip);
			uint tip = out.add_vert(p_tip);
			in_ids[i] = tip;
			out_ids[i] = tip;
			continue;
		}

		double w_scale = (1.0 - taper) + taper * math::sin(math::PI * v);
		if (segs == 1 && w_scale < 1e-3) w_scale = 1e-3;
		double w_v = width * w_scale;
		double r_in = math::max(0.0, radius - w_v);

		Vec3d p_in = dir * r_in;
		Vec3d p_out = dir * radius;
		if (use_tilt)
		{
			p_in = tilt.mul_point(p_in);
			p_out = tilt.mul_point(p_out);
		}
		in_ids[i] = out.add_vert(p_in);
		out_ids[i] = out.add_vert(p_out);
	}

	for (int i = 0; i < segs; i++)
	{
		float v0 = v_vals[i];
		float v1 = v_vals[i + 1];
		if (point_ends && i == 0)
		{
			push_tri_with_uvs(&out, { in_ids[0], out_ids[1], in_ids[1] }, {
				{ 1.0f, v0 },
				{ 1.0f, v1 },
				{ 0.0f, v1 },
			});
		}
		else if (point_ends && i + 1 == segs)
		{
			push_tri_with_uvs(&out, { in_ids[i], out_ids[i], out_ids[i + 1] }, {
				{ 0.0f, v0 },
				{ 1.0f, v0 },
				{ 1.0f, v1 },
			});
		}
		else
		{
			push_quad_with_uvs(&out, { in_ids[i], out_ids[i], out_ids[i + 1], in_ids[i + 1] }, {
				{ 0.0f, v0 },
				{ 1.0f, v0 },
				{ 1.0f, v1 },
				{ 0.0f, v1 },
			});
		}
	}

	return out;
}

<*
 Create an open-ended conical/vortex shell from `y = 0` to `y = height` with optional helical twist.

 Has no end caps. Per-corner cylindrical UVs duplicate seam `u` from `0` to `1` around the
 circumference and map `v` from `0` (bottom) to `1` (top).

 @param r_bot : "Radius at `y = 0` in meters (>= 0)"
 @param r_top : "Radius at `y = height` in meters (>= 0; at least one radius > 0)"
 @param height : "Vertical height along `+Y` in meters (> 0)"
 @param twist_deg : "Helical angular twist in degrees from bottom to top"
 @param segs : "Circumferential segments (3..256)"
 @param rings : "Vertical rings (1..256)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned open UV-mapped cone/vortex mesh"
 @return? INVALID_VFX_ARGS
*>
fn PolyMesh? vfx_cone(
	double r_bot = 0.15,
	double r_top = 0.8,
	double height = 1.5,
	double twist_deg = 0.0,
	int segs = 24,
	int rings = 8,
	Allocator allocator = mem)
{
	if (!vfx_nonneg(r_bot) || !vfx_nonneg(r_top)
		|| (r_bot == 0.0 && r_top == 0.0)
		|| !vfx_pos(height) || !math::is_finite(twist_deg)
		|| segs < 3 || segs > MAX_VFX_SEGS
		|| rings < 1 || rings > MAX_VFX_SEGS)
	{
		return INVALID_VFX_ARGS~;
	}

	PolyMesh out;
	out.init(allocator);
	out.verts.reserve((sz)(rings + 1) * (sz)segs);
	out.faces.reserve((sz)rings * (sz)segs);
	out.face_verts.reserve((sz)rings * (sz)segs * 4);
	out.uvs.reserve((sz)rings * (sz)segs * 4);

	double step = (2.0 * math::PI) / (double)segs;
	double twist_rad = kmath::deg_to_rad(twist_deg);
	uint[MAX_VFX_SEGS + 1] ring_base;
	bool[MAX_VFX_SEGS + 1] ring_is_apex;
	float[MAX_VFX_SEGS + 1] v_vals;

	for (int ri = 0; ri <= rings; ri++)
	{
		double v = (double)ri / (double)rings;
		v_vals[ri] = (float)v;
		double y = height * v;
		double r = r_bot + (r_top - r_bot) * v;

		if (r <= 1e-12)
		{
			ring_is_apex[ri] = true;
			ring_base[ri] = out.add_vert({ 0.0, y, 0.0 });
			continue;
		}

		ring_is_apex[ri] = false;
		ring_base[ri] = (uint)out.verts.len();
		double twist = twist_rad * v;
		for (int j = 0; j < segs; j++)
		{
			double theta = step * (double)j + twist;
			out.add_vert({ r * math::cos(theta), y, -r * math::sin(theta) });
		}
	}

	for (int ri = 0; ri < rings; ri++)
	{
		float v0 = v_vals[ri];
		float v1 = v_vals[ri + 1];
		uint lo = ring_base[ri];
		uint hi = ring_base[ri + 1];

		if (ring_is_apex[ri])
		{
			for (int j = 0; j < segs; j++)
			{
				uint jn = (uint)((j + 1) % segs);
				float u0 = (float)j / (float)segs;
				float u1 = (float)(j + 1) / (float)segs;
				push_tri_with_uvs(&out, { lo, hi + jn, hi + (uint)j }, {
					{ (u0 + u1) * 0.5f, v0 },
					{ u1, v1 },
					{ u0, v1 },
				});
			}
		}
		else if (ring_is_apex[ri + 1])
		{
			for (int j = 0; j < segs; j++)
			{
				uint jn = (uint)((j + 1) % segs);
				float u0 = (float)j / (float)segs;
				float u1 = (float)(j + 1) / (float)segs;
				push_tri_with_uvs(&out, { lo + (uint)j, lo + jn, hi }, {
					{ u0, v0 },
					{ u1, v0 },
					{ (u0 + u1) * 0.5f, v1 },
				});
			}
		}
		else
		{
			for (int j = 0; j < segs; j++)
			{
				uint jn = (uint)((j + 1) % segs);
				float u0 = (float)j / (float)segs;
				float u1 = (float)(j + 1) / (float)segs;
				push_quad_with_uvs(&out, { lo + (uint)j, lo + jn, hi + jn, hi + (uint)j }, {
					{ u0, v0 },
					{ u1, v0 },
					{ u1, v1 },
					{ u0, v1 },
				});
			}
		}
	}

	return out;
}

<*
 Create an open annulus in the XZ plane at `y = 0` with optional shockwave dome arch.

 Polar UVs map `u` in `[0, 1]` around the circumference and `v` in `[0, 1]` from `r_inner`
 to `r_outer`. When `radial_rings >= 2`, `dome_h` arches the mid-ring (`sin(pi * v)`); when
 `radial_rings == 1`, `dome_h` lifts the outer ring.

 @param r_inner : "Inner radius in meters (>= 0)"
 @param r_outer : "Outer radius in meters (> r_inner)"
 @param dome_h : "Vertical shockwave arch height in meters"
 @param segs : "Circumferential segments (3..256)"
 @param radial_rings : "Radial divisions (1..256)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned UV-mapped open annulus mesh facing `+Y`"
 @return? INVALID_VFX_ARGS
*>
fn PolyMesh? vfx_ring(
	double r_inner = 0.4,
	double r_outer = 1.0,
	double dome_h = 0.0,
	int segs = 32,
	int radial_rings = 1,
	Allocator allocator = mem)
{
	if (!vfx_nonneg(r_inner) || !vfx_pos(r_outer) || r_inner >= r_outer
		|| !math::is_finite(dome_h)
		|| segs < 3 || segs > MAX_VFX_SEGS
		|| radial_rings < 1 || radial_rings > MAX_VFX_SEGS)
	{
		return INVALID_VFX_ARGS~;
	}

	PolyMesh out;
	out.init(allocator);
	out.verts.reserve((sz)(radial_rings + 1) * (sz)segs);
	out.faces.reserve((sz)radial_rings * (sz)segs);
	out.face_verts.reserve((sz)radial_rings * (sz)segs * 4);
	out.uvs.reserve((sz)radial_rings * (sz)segs * 4);

	double step = (2.0 * math::PI) / (double)segs;
	uint[MAX_VFX_SEGS + 1] ring_base;
	bool[MAX_VFX_SEGS + 1] ring_is_center;
	float[MAX_VFX_SEGS + 1] v_vals;

	for (int ri = 0; ri <= radial_rings; ri++)
	{
		double v = (double)ri / (double)radial_rings;
		v_vals[ri] = (float)v;
		double r = r_inner + (r_outer - r_inner) * v;
		double y = radial_rings >= 2 ? dome_h * math::sin(math::PI * v) : dome_h * v;

		if (r <= 1e-12)
		{
			ring_is_center[ri] = true;
			ring_base[ri] = out.add_vert({ 0.0, y, 0.0 });
			continue;
		}

		ring_is_center[ri] = false;
		ring_base[ri] = (uint)out.verts.len();
		for (int j = 0; j < segs; j++)
		{
			double theta = step * (double)j;
			out.add_vert({ r * math::cos(theta), y, -r * math::sin(theta) });
		}
	}

	for (int ri = 0; ri < radial_rings; ri++)
	{
		float v0 = v_vals[ri];
		float v1 = v_vals[ri + 1];
		uint r0 = ring_base[ri];
		uint r1 = ring_base[ri + 1];

		if (ring_is_center[ri])
		{
			for (int j = 0; j < segs; j++)
			{
				uint jn = (uint)((j + 1) % segs);
				float u0 = (float)j / (float)segs;
				float u1 = (float)(j + 1) / (float)segs;
				push_tri_with_uvs(&out, { r0, r1 + (uint)j, r1 + jn }, {
					{ (u0 + u1) * 0.5f, v0 },
					{ u0, v1 },
					{ u1, v1 },
				});
			}
		}
		else
		{
			for (int j = 0; j < segs; j++)
			{
				uint jn = (uint)((j + 1) % segs);
				float u0 = (float)j / (float)segs;
				float u1 = (float)(j + 1) / (float)segs;
				push_quad_with_uvs(&out, { r0 + (uint)j, r1 + (uint)j, r1 + jn, r0 + jn }, {
					{ u0, v0 },
					{ u0, v1 },
					{ u1, v1 },
					{ u1, v0 },
				});
			}
		}
	}

	return out;
}

<*
 Create a spherical energy dome sitting on `y = 0` (`height_frac == 0.5` is a hemisphere;
 `height_frac == 1.0` is a full closed sphere centered at `y = radius`).

 Open base when `height_frac < 1.0`. Spherical UVs map `u` in `[0, 1]` around azimuth and
 `v` in `[0, 1]` from north pole to base/south pole.

 @param radius : "Sphere radius in meters (> 0)"
 @param height_frac : "Latitude span fraction in `(0, 1]` (`0.5` = hemisphere, `1.0` = full sphere)"
 @param segs : "Longitude segments (3..256)"
 @param rings : "Latitude rings from north pole to base (`1..256`, or `2..256` when `height_frac == 1.0`)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned UV-mapped dome or sphere mesh"
 @return? INVALID_VFX_ARGS
*>
fn PolyMesh? vfx_dome(
	double radius = 1.0,
	double height_frac = 0.5,
	int segs = 24,
	int rings = 12,
	Allocator allocator = mem)
{
	if (!vfx_pos(radius)
		|| !math::is_finite(height_frac) || height_frac <= 0.0 || height_frac > 1.0
		|| segs < 3 || segs > MAX_VFX_SEGS
		|| rings < 1 || rings > MAX_VFX_SEGS)
	{
		return INVALID_VFX_ARGS~;
	}

	bool full_sphere = height_frac >= 1.0 - 1e-12;
	if (full_sphere && rings < 2) return INVALID_VFX_ARGS~;

	PolyMesh out;
	out.init(allocator);
	out.verts.reserve(1 + (sz)rings * (sz)segs);
	out.faces.reserve((sz)rings * (sz)segs);
	out.face_verts.reserve((sz)rings * (sz)segs * 4);
	out.uvs.reserve((sz)rings * (sz)segs * 4);

	double phi_max = full_sphere ? math::PI : (height_frac * math::PI);
	double y_offset = -radius * math::cos(phi_max);
	double step = (2.0 * math::PI) / (double)segs;

	uint north = out.add_vert({ 0.0, radius + y_offset, 0.0 });
	int body_rings = full_sphere ? (rings - 1) : rings;
	uint[MAX_VFX_SEGS + 1] ring_base;
	float[MAX_VFX_SEGS + 1] v_vals;
	v_vals[0] = 0.0f;

	for (int ri = 1; ri <= body_rings; ri++)
	{
		double frac = (double)ri / (double)rings;
		v_vals[ri] = (float)frac;
		double phi = phi_max * frac;
		double y = radius * math::cos(phi) + y_offset;
		double r = radius * math::sin(phi);

		ring_base[ri] = (uint)out.verts.len();
		for (int j = 0; j < segs; j++)
		{
			double theta = step * (double)j;
			out.add_vert({ r * math::cos(theta), y, -r * math::sin(theta) });
		}
	}

	uint south = 0;
	if (full_sphere)
	{
		v_vals[rings] = 1.0f;
		south = out.add_vert({ 0.0, 0.0, 0.0 });
	}

	// North pole triangle fan.
	uint r1 = ring_base[1];
	float v1 = v_vals[1];
	for (int j = 0; j < segs; j++)
	{
		uint jn = (uint)((j + 1) % segs);
		float u0 = (float)j / (float)segs;
		float u1 = (float)(j + 1) / (float)segs;
		push_tri_with_uvs(&out, { north, r1 + (uint)j, r1 + jn }, {
			{ (u0 + u1) * 0.5f, 0.0f },
			{ u0, v1 },
			{ u1, v1 },
		});
	}

	// Intermediate quad bands from top to bottom.
	for (int ri = 1; ri < body_rings; ri++)
	{
		uint upper = ring_base[ri];
		uint lower = ring_base[ri + 1];
		float v_hi = v_vals[ri];
		float v_lo = v_vals[ri + 1];
		for (int j = 0; j < segs; j++)
		{
			uint jn = (uint)((j + 1) % segs);
			float u0 = (float)j / (float)segs;
			float u1 = (float)(j + 1) / (float)segs;
			push_quad_with_uvs(&out, { lower + (uint)j, lower + jn, upper + jn, upper + (uint)j }, {
				{ u0, v_lo },
				{ u1, v_lo },
				{ u1, v_hi },
				{ u0, v_hi },
			});
		}
	}

	if (full_sphere)
	{
		uint last = ring_base[body_rings];
		float v_prev = v_vals[body_rings];
		for (int j = 0; j < segs; j++)
		{
			uint jn = (uint)((j + 1) % segs);
			float u0 = (float)j / (float)segs;
			float u1 = (float)(j + 1) / (float)segs;
			push_tri_with_uvs(&out, { south, last + jn, last + (uint)j }, {
				{ (u0 + u1) * 0.5f, 1.0f },
				{ u1, v_prev },
				{ u0, v_prev },
			});
		}
	}

	return out;
}

<*
 Create a single quad centered at the origin facing `+Z` with exact `[0, 1]^2` glTF UVs.

 `(0, 0)` maps to the top-left corner `(-width / 2, +height / 2, 0)` and `(1, 1)` maps to
 the bottom-right corner `(+width / 2, -height / 2, 0)`.

 @param width : "Quad width along X in meters (> 0)"
 @param height : "Quad height along Y in meters (> 0)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned UV-mapped quad mesh facing `+Z`"
 @return? INVALID_VFX_ARGS
*>
fn PolyMesh? vfx_billboard(double width = 1.0, double height = 1.0, Allocator allocator = mem)
{
	if (!vfx_pos(width) || !vfx_pos(height)) return INVALID_VFX_ARGS~;

	PolyMesh out;
	out.init(allocator);
	out.verts.reserve(4);
	out.faces.reserve(1);
	out.face_verts.reserve(4);
	out.uvs.reserve(4);

	double hw = width * 0.5;
	double hh = height * 0.5;
	out.add_vert({ -hw, -hh, 0.0 }); // 0: bottom-left
	out.add_vert({  hw, -hh, 0.0 }); // 1: bottom-right
	out.add_vert({  hw,  hh, 0.0 }); // 2: top-right
	out.add_vert({ -hw,  hh, 0.0 }); // 3: top-left

	push_quad_with_uvs(&out, { 0, 1, 2, 3 }, {
		{ 0.0f, 1.0f },
		{ 1.0f, 1.0f },
		{ 1.0f, 0.0f },
		{ 0.0f, 0.0f },
	});

	return out;
}
