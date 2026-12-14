<*
 Non-destructive mesh deformers and linear face subdivision for `PolyMesh`.

 All deformers operate in double-precision right-handed Y-up space, preserve topology,
 face materials, shading settings, and UVs, and return a new mesh owned by `allocator`.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when a deformer or subdivision receives invalid, degenerate, or out-of-range arguments. *>
excuse INVALID_DEFORM_ARGS;

<* Maximum linear subdivision levels permitted in one call. *>
const int MAX_DEFORM_SUBDIVS = 4;

<* Upper safety cap on output face count produced by linear subdivision. *>
const sz MAX_DEFORM_FACES = 200_000;

<* Maximum FBM octave count for procedural displacement. *>
const int MAX_DISPLACE_OCTAVES = 16;

struct CurveFrame @local
{
	Vec3d tangent;
	Vec3d right;
	Vec3d up;
}

fn ulong deform_edge_key(uint a, uint b) @local @inline
{
	uint lo = a < b ? a : b;
	uint hi = a < b ? b : a;
	return ((ulong)lo << 32) | (ulong)hi;
}

fn double deform_axis_get(Vec3d v, Axis axis) @local @inline
{
	switch (axis)
	{
		case X: return v.x;
		case Y: return v.y;
		case Z: return v.z;
	}
}

fn void deform_axis_set(Vec3d* v, Axis axis, double val) @local @inline
{
	switch (axis)
	{
		case X: v.x = val;
		case Y: v.y = val;
		case Z: v.z = val;
	}
}

// Cyclic right-handed perpendicular axes `(e_axis, e_perp1, e_perp2)` with det = +1.
fn void deform_perp_axes(Axis axis, Axis* perp1, Axis* perp2) @local @inline
{
	switch (axis)
	{
		case X:
			*perp1 = Y;
			*perp2 = Z;
		case Y:
			*perp1 = Z;
			*perp2 = X;
		case Z:
			*perp1 = X;
			*perp2 = Y;
	}
}

fn Vec3d deform_axis_unit(Axis axis) @local @inline
{
	switch (axis)
	{
		case X: return { 1.0, 0.0, 0.0 };
		case Y: return { 0.0, 1.0, 0.0 };
		case Z: return { 0.0, 0.0, 1.0 };
	}
}

fn Vec3d deform_scale_perp(Vec3d p, Vec3d center, Axis axis, double scale) @local @inline
{
	switch (axis)
	{
		case X: return { p.x, center.y + (p.y - center.y) * scale, center.z + (p.z - center.z) * scale };
		case Y: return { center.x + (p.x - center.x) * scale, p.y, center.z + (p.z - center.z) * scale };
		case Z: return { center.x + (p.x - center.x) * scale, center.y + (p.y - center.y) * scale, p.z };
	}
}

// Right-handed rotation around `axis` matching `kmath::mat4d_rotate_{x,y,z}`.
fn Vec3d deform_rotate_axis(Vec3d v, Axis axis, double rad) @local @inline
{
	double c = math::cos(rad);
	double s = math::sin(rad);
	switch (axis)
	{
		case X: return { v.x, c * v.y - s * v.z, s * v.y + c * v.z };
		case Y: return { c * v.x + s * v.z, v.y, -s * v.x + c * v.z };
		case Z: return { c * v.x - s * v.y, s * v.x + c * v.y, v.z };
	}
}

fn Vec3d deform_rodrigues(Vec3d v, Vec3d unit_axis, double rad) @local @inline
{
	double c = math::cos(rad);
	double s = math::sin(rad);
	return v * c + unit_axis.cross(v) * s + unit_axis * (unit_axis.dot(v) * (1.0 - c));
}

fn double deform_signed_volume(PolyMesh* m) @local
{
	double vol6 = 0.0;
	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len < 3) continue;
		Vec3d v0 = m.verts[loop[0]];
		for (sz k = 1; k + 1 < loop.len; k++)
		{
			Vec3d v1 = m.verts[loop[k]];
			Vec3d v2 = m.verts[loop[k + 1]];
			vol6 += v0.dot(v1.cross(v2));
		}
	}
	return vol6 / 6.0;
}

// One pass of midpoint + face-centroid quad subdivision, preserving topology and attributes.
fn PolyMesh subdivide_linear_once(PolyMesh* src, Allocator allocator) @local => @pool()
{
	PolyMesh out;
	out.init(allocator);
	out.smooth_shading = src.smooth_shading;
	out.smooth_angle_deg = src.smooth_angle_deg;
	out.pivot = src.pivot;
	out.copy_regions_from(src);

	if (src.verts.len() == 0 || src.faces.len() == 0) return out;

	bool has_uv = src.uvs.len() == src.face_verts.len() && src.uvs.len() > 0;

	sz next_faces = 0;
	foreach (f : src.faces)
	{
		if (f.count >= 3) next_faces += f.count;
	}

	out.verts.reserve(src.verts.len() + src.faces.len() + next_faces / 2 + 16);
	out.faces.reserve(next_faces);
	out.face_verts.reserve(next_faces * 4);
	if (has_uv) out.uvs.reserve(next_faces * 4);

	out.verts.push_all(src.verts.array_view());

	HashMap {ulong, uint} edge_mid;
	edge_mid.tinit(next_faces + 16);

	List {uint} mids;
	mids.tinit(16);
	List {Vec2f} uv_mids;
	uv_mids.tinit(16);

	foreach (f : src.faces)
	{
		if (f.count < 3) continue;

		mids.clear();
		if (has_uv) uv_mids.clear();

		Vec3d centroid = { 0, 0, 0 };
		Vec2f uv_center = { 0, 0 };

		for (sz i = 0; i < f.count; i++)
		{
			uint va = src.face_verts[f.start + i];
			uint vb = src.face_verts[f.start + (i + 1) % f.count];
			centroid += src.verts[va];

			ulong key = deform_edge_key(va, vb);
			uint mid_idx;
			if (try cached = edge_mid[key])
			{
				mid_idx = cached;
			}
			else
			{
				mid_idx = out.add_vert((src.verts[va] + src.verts[vb]) * 0.5);
				edge_mid[key] = mid_idx;
			}
			mids.push(mid_idx);

			if (has_uv)
			{
				Vec2f ua = src.uvs[f.start + i];
				Vec2f ub = src.uvs[f.start + (i + 1) % f.count];
				uv_center += ua;
				uv_mids.push((ua + ub) * 0.5f);
			}
		}

		uint center_vi = out.add_vert(centroid / (double)f.count);
		if (has_uv) uv_center /= (float)f.count;

		for (sz i = 0; i < f.count; i++)
		{
			sz prev = (i + f.count - 1) % f.count;
			uint vi = src.face_verts[f.start + i];
			sz start = out.face_verts.len();

			out.face_verts.push(vi);
			out.face_verts.push(mids[i]);
			out.face_verts.push(center_vi);
			out.face_verts.push(mids[prev]);

			if (has_uv)
			{
				out.uvs.push(src.uvs[f.start + i]);
				out.uvs.push(uv_mids[i]);
				out.uvs.push(uv_center);
				out.uvs.push(uv_mids[prev]);
			}

			out.faces.push({
				.start = start,
				.count = 4,
				.material = f.material,
				.smooth_mode = f.smooth_mode,
				.smooth_angle_deg = f.smooth_angle_deg,
				.uv_weight = f.uv_weight,
				.region_id = f.region_id,
			});
		}
	}

	if (src.edge_creases.len() > 0)
	{
		sz src_nv = src.verts.len();
		src.edge_creases.@each_entry(; entry)
		{
			uint a = (uint)(entry.key >> 32);
			uint b = (uint)entry.key;
			double w = entry.value;
			if (w > 0.0 && a != b && a < src_nv && b < src_nv)
			{
				if (try mid = edge_mid[deform_edge_key(a, b)])
				{
					out.set_edge_crease(a, mid, w);
					out.set_edge_crease(mid, b, w);
				}
				else
				{
					out.set_edge_crease(a, b, w);
				}
			}
		};
	}

	return out;
}

<*
 Linearly subdivide every face of `m` into quads by splitting edges at midpoints and faces at centroids.

 Preserves watertightness, shared edge midpoints, face materials, shading settings, UVs, and pivot.

 @param [&in] m : "Source mesh"
 @param subdivs : "Number of subdivision passes (0..4)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned subdivided mesh"
 @return? INVALID_DEFORM_ARGS
*>
fn PolyMesh? op_subdivide_linear(PolyMesh* m, int subdivs, Allocator allocator = mem)
{
	if (subdivs < 0 || subdivs > MAX_DEFORM_SUBDIVS) return INVALID_DEFORM_ARGS~;
	if (subdivs == 0 || m.verts.len() == 0 || m.faces.len() == 0) return m.clone(allocator);

	// Check projected output face count before allocating to enforce the safety cap.
	sz est_faces = 0;
	foreach (f : m.faces)
	{
		if (f.count >= 3) est_faces += f.count;
	}
	if (est_faces > MAX_DEFORM_FACES) return INVALID_DEFORM_ARGS~;
	for (int s = 1; s < subdivs; s++)
	{
		if (est_faces > MAX_DEFORM_FACES / 4) return INVALID_DEFORM_ARGS~;
		est_faces *= 4;
	}

	PolyMesh cur = subdivide_linear_once(m, allocator);
	for (int s = 1; s < subdivs; s++)
	{
		PolyMesh next = subdivide_linear_once(&cur, allocator);
		cur.free();
		cur = next;
	}
	return cur;
}

<*
 Bend `m` along `axis` in the `bend_dir` direction by `angle_deg`, preserving centerline arc length.

 @param [&in] m : "Source mesh"
 @param axis : "Longitudinal axis along which the mesh bends"
 @param bend_dir : "Direction of curvature (must differ from `axis`)"
 @param angle_deg : "Total bend angle in degrees (finite)"
 @param subdivs : "Linear subdivision passes applied before bending (0..4)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned bent mesh"
 @return? INVALID_DEFORM_ARGS
*>
fn PolyMesh? op_deform_bend(PolyMesh* m, Axis axis = Y, Axis bend_dir = X, double angle_deg = 90.0, int subdivs = 0, Allocator allocator = mem)
{
	if (axis == bend_dir || !math::is_finite(angle_deg)) return INVALID_DEFORM_ARGS~;

	PolyMesh out = op_subdivide_linear(m, subdivs, allocator)!;
	if (math::abs(angle_deg) < 1e-7 || out.verts.len() == 0) return out;

	Aabb3d box = out.aabb();
	double span = deform_axis_get(box.max, axis) - deform_axis_get(box.min, axis);
	if (span <= 1e-12) return out;

	Vec3d center = box.center();
	double c_axis = deform_axis_get(center, axis);
	double c_bend = deform_axis_get(center, bend_dir);
	double radius = span / kmath::deg_to_rad(angle_deg);

	foreach (&v : out.verts)
	{
		double s = deform_axis_get(*v, axis) - c_axis;
		double d = deform_axis_get(*v, bend_dir) - c_bend;
		double phi = s / radius;
		double sin_half = math::sin(phi * 0.5);
		double r_eff = radius - d;
		deform_axis_set(v, axis, c_axis + r_eff * math::sin(phi));
		// Use 1 - cos(phi) = 2 * sin^2(phi/2) to avoid cancellation at small angles.
		deform_axis_set(v, bend_dir, c_bend + 2.0 * radius * sin_half * sin_half + d * math::cos(phi));
	}

	return out;
}

<*
 Twist `m` around `axis` through its AABB center, rotating linearly from `-angle_deg/2` at min to `+angle_deg/2` at max.

 @param [&in] m : "Source mesh"
 @param axis : "Rotation axis"
 @param angle_deg : "Total twist angle in degrees (finite)"
 @param subdivs : "Linear subdivision passes applied before twisting (0..4)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned twisted mesh"
 @return? INVALID_DEFORM_ARGS
*>
fn PolyMesh? op_deform_twist(PolyMesh* m, Axis axis = Y, double angle_deg = 90.0, int subdivs = 0, Allocator allocator = mem)
{
	if (!math::is_finite(angle_deg)) return INVALID_DEFORM_ARGS~;

	PolyMesh out = op_subdivide_linear(m, subdivs, allocator)!;
	if (math::abs(angle_deg) < 1e-7 || out.verts.len() == 0) return out;

	Aabb3d box = out.aabb();
	double min_a = deform_axis_get(box.min, axis);
	double span = deform_axis_get(box.max, axis) - min_a;
	if (span <= 1e-12) return out;

	Vec3d center = box.center();
	double total_rad = kmath::deg_to_rad(angle_deg);

	foreach (&v : out.verts)
	{
		double t = (deform_axis_get(*v, axis) - min_a) / span;
		double rad = total_rad * (t - 0.5);
		*v = center + deform_rotate_axis(*v - center, axis, rad);
	}

	return out;
}

<*
 Taper `m` along `axis` by scaling the perpendicular axes linearly from `1.0` at min to `factor` at max.

 @param [&in] m : "Source mesh"
 @param axis : "Taper progression axis"
 @param factor : "Scale factor at the max end (> 0)"
 @param subdivs : "Linear subdivision passes applied before tapering (0..4)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned tapered mesh"
 @return? INVALID_DEFORM_ARGS
*>
fn PolyMesh? op_deform_taper(PolyMesh* m, Axis axis = Y, double factor = 0.5, int subdivs = 0, Allocator allocator = mem)
{
	if (!math::is_finite(factor) || factor <= 0.0) return INVALID_DEFORM_ARGS~;

	PolyMesh out = op_subdivide_linear(m, subdivs, allocator)!;
	if (out.verts.len() == 0) return out;

	Aabb3d box = out.aabb();
	double min_a = deform_axis_get(box.min, axis);
	double span = deform_axis_get(box.max, axis) - min_a;
	if (span <= 1e-12) return out;

	Vec3d center = box.center();
	foreach (&v : out.verts)
	{
		double t = (deform_axis_get(*v, axis) - min_a) / span;
		double scale = 1.0 + (factor - 1.0) * t;
		*v = deform_scale_perp(*v, center, axis, scale);
	}

	return out;
}

<*
 Bulge or pinch `m` along `axis` by scaling perpendicular axes by `1.0 + amount * sin(pi * t)`.

 @param [&in] m : "Source mesh"
 @param axis : "Bulge progression axis"
 @param amount : "Midpoint radial swell (> -0.95)"
 @param subdivs : "Linear subdivision passes applied before bulging (0..4)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned bulged mesh"
 @return? INVALID_DEFORM_ARGS
*>
fn PolyMesh? op_deform_bulge(PolyMesh* m, Axis axis = Y, double amount = 0.25, int subdivs = 0, Allocator allocator = mem)
{
	if (!math::is_finite(amount) || amount <= -0.95) return INVALID_DEFORM_ARGS~;

	PolyMesh out = op_subdivide_linear(m, subdivs, allocator)!;
	if (out.verts.len() == 0) return out;

	Aabb3d box = out.aabb();
	double min_a = deform_axis_get(box.min, axis);
	double span = deform_axis_get(box.max, axis) - min_a;
	if (span <= 1e-12) return out;

	Vec3d center = box.center();
	foreach (&v : out.verts)
	{
		double t = math::clamp((deform_axis_get(*v, axis) - min_a) / span, 0.0, 1.0);
		double scale = 1.0 + amount * math::sin(math::PI * t);
		*v = deform_scale_perp(*v, center, axis, scale);
	}

	return out;
}

<*
 Apply trilinear free-form deformation (FFD) mapping AABB coordinates onto eight lattice corners.

 Corner indexing follows `corners[ix | (iy << 1) | (iz << 2)]` (`0 -> min`, `1 -> max`).
 Face winding is flipped automatically if the lattice mirrors space.

 @param [&in] m : "Source mesh"
 @param corners : "Eight target lattice corners (all finite)"
 @param subdivs : "Linear subdivision passes applied before deformation (0..4)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned lattice-deformed mesh"
 @return? INVALID_DEFORM_ARGS
*>
fn PolyMesh? op_deform_lattice(PolyMesh* m, Vec3d[8] corners, int subdivs = 0, Allocator allocator = mem)
{
	foreach (c : corners)
	{
		if (!kmath::is_finite_vec3d(c)) return INVALID_DEFORM_ARGS~;
	}

	PolyMesh out = op_subdivide_linear(m, subdivs, allocator)!;
	if (out.verts.len() == 0) return out;

	double vol_before = deform_signed_volume(&out);
	Aabb3d box = out.aabb();
	Vec3d size = box.size();

	foreach (&p : out.verts)
	{
		double u = size.x > 1e-12 ? (p.x - box.min.x) / size.x : 0.5;
		double v = size.y > 1e-12 ? (p.y - box.min.y) / size.y : 0.5;
		double w = size.z > 1e-12 ? (p.z - box.min.z) / size.z : 0.5;

		Vec3d c00 = corners[0] * (1.0 - u) + corners[1] * u;
		Vec3d c10 = corners[2] * (1.0 - u) + corners[3] * u;
		Vec3d c01 = corners[4] * (1.0 - u) + corners[5] * u;
		Vec3d c11 = corners[6] * (1.0 - u) + corners[7] * u;

		Vec3d c0 = c00 * (1.0 - v) + c10 * v;
		Vec3d c1 = c01 * (1.0 - v) + c11 * v;
		*p = c0 * (1.0 - w) + c1 * w;
	}

	double vol_after = deform_signed_volume(&out);
	if (math::abs(vol_before) > 1e-12)
	{
		if (vol_before * vol_after < 0.0) out.flip_winding();
	}
	else
	{
		// Open/flat mesh fallback: inspect lattice center Jacobian orientation.
		Vec3d du = ((corners[1] - corners[0]) + (corners[3] - corners[2])
			+ (corners[5] - corners[4]) + (corners[7] - corners[6])) * 0.25;
		Vec3d dv = ((corners[2] - corners[0]) + (corners[3] - corners[1])
			+ (corners[6] - corners[4]) + (corners[7] - corners[5])) * 0.25;
		Vec3d dw = ((corners[4] - corners[0]) + (corners[5] - corners[1])
			+ (corners[6] - corners[2]) + (corners[7] - corners[3])) * 0.25;
		if (du.dot(dv.cross(dw)) < 0.0) out.flip_winding();
	}

	return out;
}

fn Vec3d curve_initial_right(Vec3d tangent, Axis axis) @local
{
	Axis p1;
	Axis p2;
	deform_perp_axes(axis, &p1, &p2);

	Vec3d ref = deform_axis_unit(p1);
	if (math::abs(tangent.dot(ref)) > 0.99) ref = deform_axis_unit(p2);

	Vec3d proj = ref - tangent * tangent.dot(ref);
	return kmath::vec3d_safe_norm(proj);
}

fn CurveFrame curve_sample_frame(CurveFrame[] frames, Vec3d[] seg_tangents, sz seg, double alpha, Axis axis) @local
{
	CurveFrame a = frames[seg];
	CurveFrame b = frames[seg + 1];

	Vec3d t_raw = a.tangent * (1.0 - alpha) + b.tangent * alpha;
	Vec3d t = t_raw.dot(t_raw) > 1e-20 ? kmath::vec3d_safe_norm(t_raw) : seg_tangents[seg];

	Vec3d r_raw = a.right * (1.0 - alpha) + b.right * alpha;
	Vec3d r_proj = r_raw - t * t.dot(r_raw);
	Vec3d r = r_proj.dot(r_proj) > 1e-20 ? kmath::vec3d_safe_norm(r_proj) : curve_initial_right(t, axis);
	Vec3d u = kmath::vec3d_safe_norm(t.cross(r));

	return { .tangent = t, .right = r, .up = u };
}

<*
 Deform `m` along a 3D polyline `path` using arc-length parameterization and parallel-transport frames.

 Normalized coordinates along `axis` map to `[0, 1]` along `path`, while perpendicular offsets
 relative to the mesh AABB center are placed along each frame's `(right, up)` basis.

 @param [&in] m : "Source mesh"
 @param [in] path : "Control polyline points (`path.len >= 2`, non-zero total length, all finite)"
 @param axis : "Source mesh axis mapped onto the curve"
 @param subdivs : "Linear subdivision passes applied before curve deformation (0..4)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned curve-deformed mesh"
 @return? INVALID_DEFORM_ARGS
*>
fn PolyMesh? op_deform_curve(PolyMesh* m, Vec3d[] path, Axis axis = Y, int subdivs = 0, Allocator allocator = mem)
{
	if (path.len < 2) return INVALID_DEFORM_ARGS~;
	foreach (pt : path)
	{
		if (!kmath::is_finite_vec3d(pt)) return INVALID_DEFORM_ARGS~;
	}

	// Validate non-zero total arc length before allocating output memory.
	double total_check = 0.0;
	for (sz i = 1; i < path.len; i++)
	{
		Vec3d diff = path[i] - path[i - 1];
		total_check += math::sqrt(diff.dot(diff));
	}
	if (total_check <= 1e-12) return INVALID_DEFORM_ARGS~;

	PolyMesh out = op_subdivide_linear(m, subdivs, allocator)!;
	if (out.verts.len() == 0) return out;

	@pool()
	{
		// Collapse consecutive duplicate control points so every segment has a unit tangent.
		List {Vec3d} pts;
		pts.tinit(path.len);
		List {double} cum_len;
		cum_len.tinit(path.len);

		pts.push(path[0]);
		cum_len.push(0.0);
		double acc_len = 0.0;

		for (sz i = 1; i < path.len; i++)
		{
			Vec3d diff = path[i] - pts[^1];
			double seg_len = math::sqrt(diff.dot(diff));
			if (seg_len <= 1e-12) continue;
			acc_len += seg_len;
			pts.push(path[i]);
			cum_len.push(acc_len);
		}

		sz n = pts.len();
		Vec3d[] seg_t = alloc::new_array(tmem, Vec3d, n - 1);
		for (sz i = 0; i + 1 < n; i++)
		{
			seg_t[i] = kmath::vec3d_safe_norm(pts[i + 1] - pts[i]);
		}

		CurveFrame[] frames = alloc::new_array(tmem, CurveFrame, n);
		frames[0].tangent = seg_t[0];
		frames[0].right = curve_initial_right(frames[0].tangent, axis);
		frames[0].up = kmath::vec3d_safe_norm(frames[0].tangent.cross(frames[0].right));

		for (sz i = 1; i < n; i++)
		{
			Vec3d ti;
			if (i + 1 < n)
			{
				Vec3d avg = seg_t[i - 1] + seg_t[i];
				ti = avg.dot(avg) > 1e-20 ? kmath::vec3d_safe_norm(avg) : seg_t[i];
			}
			else
			{
				ti = seg_t[n - 2];
			}

			Vec3d prev_t = frames[i - 1].tangent;
			Vec3d prev_r = frames[i - 1].right;
			Vec3d b = prev_t.cross(ti);
			double b_len = math::sqrt(b.dot(b));

			Vec3d ri;
			if (b_len <= 1e-12)
			{
				Vec3d proj = prev_r - ti * ti.dot(prev_r);
				ri = proj.dot(proj) > 1e-20 ? kmath::vec3d_safe_norm(proj) : curve_initial_right(ti, axis);
			}
			else
			{
				Vec3d rot_axis = b / b_len;
				double theta = math::atan2(b_len, prev_t.dot(ti));
				Vec3d r_rot = deform_rodrigues(prev_r, rot_axis, theta);
				Vec3d proj = r_rot - ti * ti.dot(r_rot);
				ri = proj.dot(proj) > 1e-20 ? kmath::vec3d_safe_norm(proj) : curve_initial_right(ti, axis);
			}

			frames[i] = {
				.tangent = ti,
				.right = ri,
				.up = kmath::vec3d_safe_norm(ti.cross(ri)),
			};
		}

		Aabb3d box = out.aabb();
		Vec3d center = box.center();
		double min_a = deform_axis_get(box.min, axis);
		double span = deform_axis_get(box.max, axis) - min_a;

		Axis perp1;
		Axis perp2;
		deform_perp_axes(axis, &perp1, &perp2);

		foreach (&v : out.verts)
		{
			double t = span > 1e-12 ? math::clamp((deform_axis_get(*v, axis) - min_a) / span, 0.0, 1.0) : 0.5;
			double s = t * acc_len;

			// Binary search for the segment containing arc length `s`.
			sz lo = 0;
			sz hi = n - 2;
			while (lo < hi)
			{
				sz mid = lo + (hi - lo) / 2;
				if (cum_len[mid + 1] < s)
				{
					lo = mid + 1;
				}
				else
				{
					hi = mid;
				}
			}

			double seg_span = cum_len[lo + 1] - cum_len[lo];
			double alpha = seg_span > 1e-12 ? math::clamp((s - cum_len[lo]) / seg_span, 0.0, 1.0) : 0.0;
			Vec3d pos = pts[lo] * (1.0 - alpha) + pts[lo + 1] * alpha;
			CurveFrame frame = curve_sample_frame(frames, seg_t, lo, alpha, axis);

			double d1 = deform_axis_get(*v - center, perp1);
			double d2 = deform_axis_get(*v - center, perp2);
			*v = pos + frame.right * d1 + frame.up * d2;
		}
	};

	return out;
}

fn double perlin_fade(double t) @private @inline
{
	return t * t * t * (t * (t * 6.0 - 15.0) + 10.0);
}

fn double perlin_lerp(double a, double b, double t) @private @inline
{
	return a + (b - a) * t;
}

fn ulong perlin_hash3(long ix, long iy, long iz, ulong seed_hash) @private @inline
{
	ulong h = kmath::splitmix64(seed_hash ^ ((ulong)ix * 0x9e3779b97f4a7c15));
	h = kmath::splitmix64(h ^ ((ulong)iy * 0xbf58476d1ce4e5b9));
	return kmath::splitmix64(h ^ ((ulong)iz * 0x94d049bb133111eb));
}

fn double perlin_grad3(ulong hash, double x, double y, double z) @private @inline
{
	switch ((int)(hash % 12))
	{
		case 0:  return  x + y;
		case 1:  return -x + y;
		case 2:  return  x - y;
		case 3:  return -x - y;
		case 4:  return  x + z;
		case 5:  return -x + z;
		case 6:  return  x - z;
		case 7:  return -x - z;
		case 8:  return  y + z;
		case 9:  return -y + z;
		case 10: return  y - z;
		default: return -y - z;
	}
}

fn double perlin_noise3d(Vec3d p, ulong seed_hash) @private
{
	double fx = math::floor(p.x);
	double fy = math::floor(p.y);
	double fz = math::floor(p.z);

	long ix = (long)fx;
	long iy = (long)fy;
	long iz = (long)fz;

	double x = p.x - fx;
	double y = p.y - fy;
	double z = p.z - fz;

	double u = perlin_fade(x);
	double v = perlin_fade(y);
	double w = perlin_fade(z);

	double n000 = perlin_grad3(perlin_hash3(ix,     iy,     iz,     seed_hash), x,       y,       z);
	double n100 = perlin_grad3(perlin_hash3(ix + 1, iy,     iz,     seed_hash), x - 1.0, y,       z);
	double n010 = perlin_grad3(perlin_hash3(ix,     iy + 1, iz,     seed_hash), x,       y - 1.0, z);
	double n110 = perlin_grad3(perlin_hash3(ix + 1, iy + 1, iz,     seed_hash), x - 1.0, y - 1.0, z);
	double n001 = perlin_grad3(perlin_hash3(ix,     iy,     iz + 1, seed_hash), x,       y,       z - 1.0);
	double n101 = perlin_grad3(perlin_hash3(ix + 1, iy,     iz + 1, seed_hash), x - 1.0, y,       z - 1.0);
	double n011 = perlin_grad3(perlin_hash3(ix,     iy + 1, iz + 1, seed_hash), x,       y - 1.0, z - 1.0);
	double n111 = perlin_grad3(perlin_hash3(ix + 1, iy + 1, iz + 1, seed_hash), x - 1.0, y - 1.0, z - 1.0);

	double nx00 = perlin_lerp(n000, n100, u);
	double nx10 = perlin_lerp(n010, n110, u);
	double nx01 = perlin_lerp(n001, n101, u);
	double nx11 = perlin_lerp(n011, n111, u);

	double nxy0 = perlin_lerp(nx00, nx10, v);
	double nxy1 = perlin_lerp(nx01, nx11, v);

	return perlin_lerp(nxy0, nxy1, w);
}

fn double perlin_fbm3d(Vec3d p, int octaves, long seed) @private
{
	double total = 0.0;
	double norm = 0.0;
	double freq = 1.0;
	double amp = 1.0;

	ulong base_seed = kmath::splitmix64((ulong)seed);

	for (int oct = 0; oct < octaves; oct++)
	{
		ulong oct_hash = kmath::splitmix64(base_seed ^ ((ulong)oct * 0x9e3779b97f4a7c15));
		// Seed-derived non-integer domain shift prevents integer-grid zeros on symmetric primitives.
		double inv53 = 1.0 / 9007199254740992.0;
		Vec3d offset = {
			(double)(kmath::splitmix64(oct_hash + 1) >> 11) * inv53 * 64.0,
			(double)(kmath::splitmix64(oct_hash + 2) >> 11) * inv53 * 64.0,
			(double)(kmath::splitmix64(oct_hash + 3) >> 11) * inv53 * 64.0,
		};

		total += amp * perlin_noise3d(p * freq + offset, oct_hash);
		norm += amp;
		freq *= 2.0;
		amp *= 0.5;
	}

	return norm > 0.0 ? total / norm : 0.0;
}

<*
 Displace every vertex of `m` along its angle-averaged vertex normal by deterministic 3D FBM noise.

 @param [&in] m : "Source mesh"
 @param amplitude : "Displacement magnitude in meters (finite)"
 @param scale : "Spatial noise frequency multiplier (> 0)"
 @param octaves : "Number of FBM noise octaves (1..16)"
 @param seed : "Deterministic noise seed"
 @param subdivs : "Linear subdivision passes applied before displacement (0..4)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned displaced mesh"
 @return? INVALID_DEFORM_ARGS
*>
fn PolyMesh? op_deform_displace(PolyMesh* m, double amplitude = 0.05, double scale = 2.0, int octaves = 3, long seed = 0, int subdivs = 0, Allocator allocator = mem)
{
	if (!math::is_finite(amplitude) || !math::is_finite(scale) || scale <= 0.0
		|| octaves < 1 || octaves > MAX_DISPLACE_OCTAVES)
	{
		return INVALID_DEFORM_ARGS~;
	}

	PolyMesh out = op_subdivide_linear(m, subdivs, allocator)!;
	if (out.verts.len() == 0 || out.faces.len() == 0 || amplitude == 0.0) return out;

	@pool()
	{
		Vec3d[] vnormals = alloc::new_array(tmem, Vec3d, out.verts.len());

		for (sz fi = 0; fi < out.faces.len(); fi++)
		{
			uint[] loop = out.face_indices(fi);
			if (loop.len < 3) continue;
			Vec3d fn_d = out.face_normal(fi);
			if (fn_d.dot(fn_d) <= 1e-20) continue;

			sz count = loop.len;
			for (sz i = 0; i < count; i++)
			{
				uint vi = loop[i];
				uint v_prev = loop[(i + count - 1) % count];
				uint v_next = loop[(i + 1) % count];

				Vec3d e1 = kmath::vec3d_safe_norm(out.verts[v_prev] - out.verts[vi]);
				Vec3d e2 = kmath::vec3d_safe_norm(out.verts[v_next] - out.verts[vi]);
				if (e1.dot(e1) <= 1e-20 || e2.dot(e2) <= 1e-20) continue;
				double angle = math::acos(math::clamp(e1.dot(e2), -1.0, 1.0));
				vnormals[vi] += fn_d * angle;
			}
		}

		for (sz vi = 0; vi < out.verts.len(); vi++)
		{
			Vec3d n = kmath::vec3d_safe_norm(vnormals[vi]);
			Vec3d p = out.verts[vi];
			double disp = amplitude * perlin_fbm3d(p * scale, octaves, seed);
			out.verts[vi] = p + n * disp;
		}
	};

	return out;
}
