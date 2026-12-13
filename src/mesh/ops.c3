<*
 Spatial transforms, alignment, pivot placement, mirroring, instancing, and merging for `PolyMesh`.
*>
module kiln::mesh;

import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when a mesh operator receives degenerate, non-finite, or out-of-range arguments. *>
excuse INVALID_OP_ARGS;

<* Upper safety cap on linear and radial array instance counts. *>
const int MAX_ARRAY_COUNT = 4096;

<* Seam snapping and vertex weld tolerance for `op_mirror` in meters. *>
const double MIRROR_WELD_EPS = 1e-7;

fn double axis_coord(Vec3d v, Axis axis) @local @inline
{
	switch (axis)
	{
		case X: return v.x;
		case Y: return v.y;
		case Z: return v.z;
	}
}

fn Vec3d axis_snap_zero(Vec3d v, Axis axis, double eps) @local @inline
{
	switch (axis)
	{
		case X: if (math::abs(v.x) <= eps) v.x = 0.0;
		case Y: if (math::abs(v.y) <= eps) v.y = 0.0;
		case Z: if (math::abs(v.z) <= eps) v.z = 0.0;
	}
	return v;
}

fn Mat4d axis_rotate_rad(Axis axis, double rad) @local @inline
{
	switch (axis)
	{
		case X: return kmath::mat4d_rotate_x(rad);
		case Y: return kmath::mat4d_rotate_y(rad);
		case Z: return kmath::mat4d_rotate_z(rad);
	}
}

fn bool face_lies_on_mirror_plane(PolyMesh* m, Face f, Axis axis, double eps) @local
{
	for (sz i = 0; i < f.count; i++)
	{
		Vec3d p = m.verts[m.face_verts[f.start + i]];
		if (math::abs(axis_coord(p, axis)) > eps) return false;
	}
	return true;
}

// Copy `m` without faces lying strictly on `axis == 0`, pruning orphaned vertices
// and snapping near-plane vertices to exact `0` so subsequent welding never misses.
fn PolyMesh clone_without_plane_faces(PolyMesh* m, Axis axis, double eps, Allocator allocator) @private
{
	PolyMesh out;
	out.init(allocator);
	out.smooth_shading = m.smooth_shading;
	out.smooth_angle_deg = m.smooth_angle_deg;
	out.pivot = m.pivot;
	out.copy_regions_from(m);
	if (m.verts.len() == 0 || m.faces.len() == 0) return out;

	bool has_uv = m.uvs.len() == m.face_verts.len() && m.uvs.len() > 0;
	int[] vmap = alloc::new_array(allocator, int, m.verts.len());
	defer alloc::free(allocator, vmap);
	foreach (&slot : vmap) *slot = -1;

	foreach (f : m.faces)
	{
		if (face_lies_on_mirror_plane(m, f, axis, eps)) continue;

		sz start = out.face_verts.len();
		for (sz i = 0; i < f.count; i++)
		{
			uint old_vi = m.face_verts[f.start + i];
			int mapped = vmap[old_vi];
			if (mapped < 0)
			{
				Vec3d p = axis_snap_zero(m.verts[old_vi], axis, eps);
				mapped = (int)out.add_vert(p);
				vmap[old_vi] = mapped;
			}
			out.face_verts.push((uint)mapped);
			if (has_uv) out.uvs.push(m.uvs[f.start + i]);
		}
		out.faces.push({
			.start = start,
			.count = f.count,
			.material = f.material,
			.smooth_mode = f.smooth_mode,
			.smooth_angle_deg = f.smooth_angle_deg,
			.uv_weight = f.uv_weight,
			.region_id = f.region_id,
		});
	}

	return out;
}

// Append `src` transformed by `xform` into `dst` (which must not alias `src`),
// preserving face materials, UVs (when every non-empty part has them), and outward winding.
fn void append_transformed(PolyMesh* dst, PolyMesh* src, Mat4d xform) @local
{
	if (src.verts.len() == 0 || src.faces.len() == 0) return;

	bool dst_empty = dst.face_verts.len() == 0;
	bool dst_has_uv = !dst_empty && dst.uvs.len() == dst.face_verts.len();
	bool src_has_uv = src.face_verts.len() > 0 && src.uvs.len() == src.face_verts.len();
	bool keep_uv = src_has_uv && (dst_empty || dst_has_uv);

	if (!keep_uv && dst.uvs.len() > 0) dst.uvs.clear();

	uint base_vert = (uint)dst.verts.len();
	dst.verts.reserve(src.verts.len());
	foreach (v : src.verts) dst.verts.push(xform.mul_point(v));

	dst.faces.reserve(src.faces.len());
	dst.face_verts.reserve(src.face_verts.len());
	if (keep_uv) dst.uvs.reserve(src.uvs.len());

	bool flip = xform.det3() < 0.0;
	foreach (f : src.faces)
	{
		sz start = dst.face_verts.len();
		if (flip)
		{
			for (sz i = f.count - 1; i >= 0; i--)
			{
				dst.face_verts.push(src.face_verts[f.start + i] + base_vert);
				if (keep_uv) dst.uvs.push(src.uvs[f.start + i]);
			}
		}
		else
		{
			for (sz i = 0; i < f.count; i++)
			{
				dst.face_verts.push(src.face_verts[f.start + i] + base_vert);
				if (keep_uv) dst.uvs.push(src.uvs[f.start + i]);
			}
		}
		FaceSmoothMode sm;
		float sa;
		src.resolve_face_shading(f, dst.smooth_shading, dst.smooth_angle_deg, &sm, &sa);
		RegionId mapped_rid = dst.remap_region_from(src, f.region_id);
		dst.faces.push({
			.start = start,
			.count = f.count,
			.material = f.material,
			.smooth_mode = sm,
			.smooth_angle_deg = sa,
			.uv_weight = f.uv_weight,
			.region_id = mapped_rid,
		});
	}
}

struct SavedWeldFace @local
{
	RegionId region_id;
	MatId material;
	FaceSmoothMode smooth_mode;
	float smooth_angle_deg;
	float uv_weight;
	sz count;
	Aabb3d box;
}

// `PolyMesh.weld_vertices` resets `Face.region_id`; restore region tags onto surviving faces.
fn void mesh_weld_preserving_regions(PolyMesh* m, double eps) @private => @pool()
{
	if (m.region_names.len() == 0 || m.faces.len() == 0)
	{
		m.weld_vertices(eps);
		return;
	}

	sz old_n = m.faces.len();
	SavedWeldFace[] saved = alloc::new_array(tmem, SavedWeldFace, old_n);
	for (sz fi = 0; fi < old_n; fi++)
	{
		Face f = m.faces[fi];
		Aabb3d box;
		for (sz k = 0; k < f.count; k++)
		{
			box.expand(m.verts[m.face_verts[f.start + k]]);
		}
		saved[fi] = {
			.region_id = f.region_id,
			.material = f.material,
			.smooth_mode = f.smooth_mode,
			.smooth_angle_deg = f.smooth_angle_deg,
			.uv_weight = f.uv_weight,
			.count = f.count,
			.box = box,
		};
	}

	m.weld_vertices(eps);

	sz new_n = m.faces.len();
	if (new_n == old_n)
	{
		for (sz fi = 0; fi < new_n; fi++)
		{
			m.faces[fi].region_id = saved[fi].region_id;
		}
		return;
	}

	double pad = eps * 2.0 + 1e-12;
	sz old_i = 0;
	for (sz new_i = 0; new_i < new_n; new_i++)
	{
		Face nf = m.faces[new_i];
		uint[] loop = m.face_indices(new_i);
		while (old_i < old_n)
		{
			SavedWeldFace sf = saved[old_i];
			bool meta_match = sf.material == nf.material
				&& sf.smooth_mode == nf.smooth_mode
				&& sf.smooth_angle_deg == nf.smooth_angle_deg
				&& sf.uv_weight == nf.uv_weight
				&& sf.count >= nf.count;
			if (meta_match && sf.box.valid)
			{
				bool verts_inside = true;
				foreach (vi : loop)
				{
					Vec3d p = m.verts[vi];
					if (p.x < sf.box.min.x - pad || p.x > sf.box.max.x + pad
						|| p.y < sf.box.min.y - pad || p.y > sf.box.max.y + pad
						|| p.z < sf.box.min.z - pad || p.z > sf.box.max.z + pad)
					{
						verts_inside = false;
						break;
					}
				}
				if (verts_inside)
				{
					m.faces[new_i].region_id = sf.region_id;
					old_i++;
					break;
				}
			}
			old_i++;
		}
	}
}

<*
 Translate `m` and its pivot in place by `(dx, dy, dz)` meters.

 @param [&inout] m : "Mesh to translate"
 @param dx : "Offset along X in meters"
 @param dy : "Offset along Y in meters"
 @param dz : "Offset along Z in meters"
 @require math::is_finite(dx) && math::is_finite(dy) && math::is_finite(dz) : "Translation must be finite"
*>
fn void op_move(PolyMesh* m, double dx, double dy, double dz)
{
	Vec3d delta = { dx, dy, dz };
	foreach (&v : m.verts) *v += delta;
	m.pivot += delta;
}

<*
 Rotate `m` around the world origin by intrinsic XYZ Euler angles in degrees (`Rz * Ry * Rx`).

 @param [&inout] m : "Mesh to rotate"
 @param rx_deg : "Rotation around X in degrees"
 @param ry_deg : "Rotation around Y in degrees"
 @param rz_deg : "Rotation around Z in degrees"
 @require math::is_finite(rx_deg) && math::is_finite(ry_deg) && math::is_finite(rz_deg) : "Rotation angles must be finite"
*>
fn void op_rot(PolyMesh* m, double rx_deg, double ry_deg, double rz_deg)
{
	m.transform(kmath::mat4d_rotate_euler_deg({ rx_deg, ry_deg, rz_deg }));
}

<*
 Scale `m` around the world origin along X, Y, and Z, flipping face winding when mirroring.

 @param [&inout] m : "Mesh to scale"
 @param scale_x : "Scale factor along X (finite, non-zero)"
 @param scale_y : "Scale factor along Y (finite, non-zero)"
 @param scale_z : "Scale factor along Z (finite, non-zero)"

 @return? INVALID_OP_ARGS
*>
fn void? op_scale(PolyMesh* m, double scale_x, double scale_y, double scale_z)
{
	if (!math::is_finite(scale_x) || !math::is_finite(scale_y) || !math::is_finite(scale_z)
		|| scale_x == 0.0 || scale_y == 0.0 || scale_z == 0.0)
	{
		return INVALID_OP_ARGS~;
	}
	m.transform(kmath::mat4d_scale({ scale_x, scale_y, scale_z }));
}

<*
 Translate `m` along `axis` so its bounding-box anchor (`MIN`, `CENTER`, or `MAX`) sits at `target`.

 @param [&inout] m : "Mesh to align"
 @param axis : "Axis along which to shift"
 @param mode : "Bounding-box anchor to align"
 @param target : "Target world coordinate along `axis`"
 @require math::is_finite(target) : "Alignment target must be finite"
*>
fn void op_align(PolyMesh* m, Axis axis, AlignMode mode, double target)
{
	Aabb3d box = m.aabb();
	if (!box.valid) return;

	double current;
	switch (mode)
	{
		case MIN:    current = axis_coord(box.min, axis);
		case CENTER: current = axis_coord(box.center(), axis);
		case MAX:    current = axis_coord(box.max, axis);
	}

	double delta = target - current;
	switch (axis)
	{
		case X: op_move(m, delta, 0.0, 0.0);
		case Y: op_move(m, 0.0, delta, 0.0);
		case Z: op_move(m, 0.0, 0.0, delta);
	}
}

<*
 Stack `m` directly on top of `base` in Y-up space (`m.min.y = base.max.y + gap`), leaving X and Z unchanged.

 @param [&inout] m : "Mesh to position"
 @param [&in] base : "Reference mesh underneath"
 @param gap : "Optional vertical clearance in meters"
 @require math::is_finite(gap) : "Gap must be finite"
*>
fn void op_on(PolyMesh* m, PolyMesh* base, double gap = 0.0)
{
	Aabb3d base_box = base.aabb();
	if (!base_box.valid) return;
	op_align(m, Y, MIN, base_box.max.y + gap);
}

<*
 Rest `m` on the horizontal plane at `y` (`m.min.y = y`).

 @param [&inout] m : "Mesh to ground"
 @param y : "Ground elevation in meters"
 @require math::is_finite(y) : "Ground plane elevation must be finite"
*>
fn void op_ground(PolyMesh* m, double y = 0.0)
{
	op_align(m, Y, MIN, y);
}

<*
 Center `m` at the origin along selected axes (X and Z by default).

 @param [&inout] m : "Mesh to center"
 @param cx : "Center along X"
 @param cy : "Center along Y"
 @param cz : "Center along Z"
*>
fn void op_center(PolyMesh* m, bool cx = true, bool cy = false, bool cz = true)
{
	Aabb3d box = m.aabb();
	if (!box.valid) return;

	Vec3d c = box.center();
	double dx = cx ? -c.x : 0.0;
	double dy = cy ? -c.y : 0.0;
	double dz = cz ? -c.z : 0.0;
	if (dx != 0.0 || dy != 0.0 || dz != 0.0) op_move(m, dx, dy, dz);
}

<*
 Set the local export origin (`m.pivot`) according to `mode`.

 @param [&inout] m : "Mesh whose pivot is updated"
 @param mode : "Pivot placement rule (`ORIGIN`, `CENTER`, `BASE`, or `CUSTOM`)"
 @param custom : "Explicit pivot coordinates when `mode == CUSTOM`"
 @require kmath::is_finite_vec3d(custom) : "Custom pivot must be finite"
*>
fn void op_set_pivot(PolyMesh* m, PivotMode mode, Vec3d custom = { 0, 0, 0 })
{
	switch (mode)
	{
		case ORIGIN:
			m.pivot = { 0, 0, 0 };
		case CENTER:
			m.pivot = m.aabb().center();
		case BASE:
			Aabb3d box = m.aabb();
			Vec3d c = box.center();
			m.pivot = box.valid ? (Vec3d){ c.x, box.min.y, c.z } : (Vec3d){ 0, 0, 0 };
		case CUSTOM:
			m.pivot = custom;
	}
}

<*
 Mirror `m` across the `axis == 0` coordinate plane.

 When `keep_original` and `weld` are both true, internal coplanar faces sitting strictly on
 the mirror plane are removed and seam vertices within `1e-7m` are welded cleanly.

 @param [&in] m : "Source mesh"
 @param axis : "Normal axis of the mirror plane (`axis == 0`)"
 @param keep_original : "Combine original and mirrored halves when true; return mirrored half only when false"
 @param weld : "Remove internal seam faces and weld vertices on the mirror plane when `keep_original` is true"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned mirrored mesh"
*>
fn PolyMesh op_mirror(PolyMesh* m, Axis axis, bool keep_original = true, bool weld = true, Allocator allocator = mem)
{
	Vec3d scale_vec = { 1, 1, 1 };
	switch (axis)
	{
		case X: scale_vec.x = -1.0;
		case Y: scale_vec.y = -1.0;
		case Z: scale_vec.z = -1.0;
	}
	Mat4d mir_mat = kmath::mat4d_scale(scale_vec);

	if (!keep_original)
	{
		PolyMesh out = m.clone(allocator);
		out.transform(mir_mat);
		return out;
	}

	PolyMesh out;
	out.init(allocator);
	out.smooth_shading = m.smooth_shading;
	out.smooth_angle_deg = m.smooth_angle_deg;
	out.pivot = m.pivot;

	if (weld)
	{
		PolyMesh cleaned = clone_without_plane_faces(m, axis, MIRROR_WELD_EPS, allocator);
		defer cleaned.free();

		append_transformed(&out, &cleaned, kmath::mat4d_identity());
		append_transformed(&out, &cleaned, mir_mat);
		mesh_weld_preserving_regions(&out, MIRROR_WELD_EPS);
	}
	else
	{
		append_transformed(&out, m, kmath::mat4d_identity());
		append_transformed(&out, m, mir_mat);
	}

	return out;
}

<*
 Duplicate `m` into a linear array of `count` copies shifted by `i * step` (`i = 0 .. count - 1`).

 @param [&in] m : "Source mesh"
 @param count : "Number of copies (1..4096)"
 @param step : "Per-copy translation offset in meters"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned combined array mesh"
 @return? INVALID_OP_ARGS
*>
fn PolyMesh? op_array(PolyMesh* m, int count, Vec3d step, Allocator allocator = mem)
{
	if (count < 1 || count > MAX_ARRAY_COUNT || !kmath::is_finite_vec3d(step))
	{
		return INVALID_OP_ARGS~;
	}

	PolyMesh out;
	out.init(allocator);
	out.smooth_shading = m.smooth_shading;
	out.smooth_angle_deg = m.smooth_angle_deg;
	out.pivot = m.pivot;
	out.verts.reserve(m.verts.len() * (sz)count);
	out.faces.reserve(m.faces.len() * (sz)count);
	out.face_verts.reserve(m.face_verts.len() * (sz)count);

	for (int i = 0; i < count; i++)
	{
		Mat4d tr = kmath::mat4d_translate(step * (double)i);
		append_transformed(&out, m, tr);
	}

	return out;
}

<*
 Duplicate `m` into `count` radially distributed copies around `axis`.

 Each copy is first shifted by `radius` along a perpendicular axis, then rotated by `i * 360 / count` degrees.

 @param [&in] m : "Source mesh"
 @param count : "Number of copies (1..4096)"
 @param radius : "Radial offset perpendicular to `axis` in meters"
 @param axis : "Axis of rotation"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned combined radial mesh"
 @return? INVALID_OP_ARGS
*>
fn PolyMesh? op_radial(PolyMesh* m, int count, double radius = 0.0, Axis axis = Y, Allocator allocator = mem)
{
	if (count < 1 || count > MAX_ARRAY_COUNT || !math::is_finite(radius))
	{
		return INVALID_OP_ARGS~;
	}

	PolyMesh out;
	out.init(allocator);
	out.smooth_shading = m.smooth_shading;
	out.smooth_angle_deg = m.smooth_angle_deg;
	out.pivot = m.pivot;
	out.verts.reserve(m.verts.len() * (sz)count);
	out.faces.reserve(m.faces.len() * (sz)count);
	out.face_verts.reserve(m.face_verts.len() * (sz)count);

	Vec3d radial_offset;
	switch (axis)
	{
		case X: radial_offset = { 0.0, radius, 0.0 };
		case Y: radial_offset = { radius, 0.0, 0.0 };
		case Z: radial_offset = { radius, 0.0, 0.0 };
	}
	Mat4d offset_mat = kmath::mat4d_translate(radial_offset);
	double angle_step = (2.0 * math::PI) / (double)count;

	for (int i = 0; i < count; i++)
	{
		Mat4d xform = axis_rotate_rad(axis, angle_step * (double)i).mul(offset_mat);
		append_transformed(&out, m, xform);
	}

	return out;
}

<*
 Concatenate `meshes` into a single `PolyMesh`, preserving face materials and the first mesh's smoothing settings.

 @param [in] meshes : "Input meshes to concatenate"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned merged mesh"
*>
fn PolyMesh op_merge(PolyMesh[] meshes, Allocator allocator = mem)
{
	PolyMesh out;
	out.init(allocator);
	if (meshes.len == 0) return out;

	out.smooth_shading = meshes[0].smooth_shading;
	out.smooth_angle_deg = meshes[0].smooth_angle_deg;
	out.pivot = meshes[0].pivot;

	Mat4d id = kmath::mat4d_identity();
	foreach (&part : meshes)
	{
		append_transformed(&out, part, id);
	}

	return out;
}
