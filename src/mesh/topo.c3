<*
 Face, shell, and planar-bisect topology modifiers for `PolyMesh`.

 All modifiers operate in double-precision right-handed Y-up space, preserve per-face
 materials, shading settings, and pivot, return a new mesh owned by `allocator`, and
 keep closed manifold inputs strictly watertight.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when a topology modifier receives non-finite, non-positive, or empty arguments. *>
excuse INVALID_TOPO_ARGS;

<* Returned when a topology modifier cannot construct valid output geometry. *>
excuse TOPO_OP_FAILED;

const double TOPO_EXTRUDE_MAX_MITER @local = 2.0;
const double TOPO_SHELL_MAX_MITER @local = 2.5;
const double TOPO_PLANE_EPS @local = 2e-8;
const double TOPO_WELD_EPS @local = 1e-8;
const double TOPO_CAP_PLANE_TOL @local = 1e-6;
const double TOPO_EPS @local = 1e-12;
const double TOPO_EAR_MIN_AREA2 @local = 2.5e-12;
const double TOPO_BRIDGE_ANGLE_EPS @local = 1e-9;

<* Copyable per-face attributes threaded across topology and bevel face creation. *>
struct FaceStyle @private
{
	MatId material;
	FaceSmoothMode smooth_mode;
	float smooth_angle_deg;
	float uv_weight;
	RegionId region_id;
}

<* Extract the copyable per-face attributes from `f`. *>
fn FaceStyle face_style_of(Face f) @private @inline
{
	return {
		.material = f.material,
		.smooth_mode = f.smooth_mode,
		.smooth_angle_deg = f.smooth_angle_deg,
		.uv_weight = f.uv_weight,
		.region_id = f.region_id,
	};
}

<* Append a face to `out` carrying all attributes from `style`. *>
fn void add_styled_face(PolyMesh* out, uint[] indices, FaceStyle style) @private @inline
{
	out.add_face(indices, style.material, style.smooth_mode, style.smooth_angle_deg, style.uv_weight, style.region_id);
}

struct TopoIndexedPt2 @local
{
	Vec2d p;
	uint id;
}

struct TopoCapEdge @local
{
	uint from;
	uint to;
	FaceStyle style;
	bool used;
}

struct TopoCapLoop @local
{
	TopoIndexedPt2[] pts;
	double area2;
	FaceStyle style;
	uint comp;
}

struct TopoBoundaryHalfEdge @local
{
	uint from;
	uint to;
	FaceStyle style;
}

// Symmetric 3x3 Jacobi eigendecomposition; columns of `evecs` hold unit eigenvectors.
fn void topo_jacobi_3x3(double[3][3] m, double[3]* evals, Vec3d[3]* evecs) @local
{
	double[3][3] a = m;
	double[3][3] v = {
		{ 1.0, 0.0, 0.0 },
		{ 0.0, 1.0, 0.0 },
		{ 0.0, 0.0, 1.0 },
	};

	for (int sweep = 0; sweep < 16; sweep++)
	{
		double off = math::abs(a[0][1]) + math::abs(a[0][2]) + math::abs(a[1][2]);
		if (off <= 1e-15) break;

		int[2][3] pairs = { { 0, 1 }, { 0, 2 }, { 1, 2 } };
		foreach (pair : pairs)
		{
			int p = pair[0];
			int q = pair[1];
			double apq = a[p][q];
			if (math::abs(apq) <= 1e-15) continue;

			double tau = (a[q][q] - a[p][p]) / (2.0 * apq);
			double t = tau >= 0.0
				? 1.0 / (tau + math::sqrt(1.0 + tau * tau))
				: -1.0 / (-tau + math::sqrt(1.0 + tau * tau));
			double c = 1.0 / math::sqrt(1.0 + t * t);
			double s = t * c;

			double app = a[p][p];
			double aqq = a[q][q];
			a[p][p] = app - t * apq;
			a[q][q] = aqq + t * apq;
			a[p][q] = 0.0;
			a[q][p] = 0.0;

			for (int r = 0; r < 3; r++)
			{
				if (r != p && r != q)
				{
					double arp = a[r][p];
					double arq = a[r][q];
					a[r][p] = c * arp - s * arq;
					a[p][r] = a[r][p];
					a[r][q] = s * arp + c * arq;
					a[q][r] = a[r][q];
				}
				double vrp = v[r][p];
				double vrq = v[r][q];
				v[r][p] = c * vrp - s * vrq;
				v[r][q] = s * vrp + c * vrq;
			}
		}
	}

	(*evals)[0] = a[0][0];
	(*evals)[1] = a[1][1];
	(*evals)[2] = a[2][2];
	(*evecs)[0] = { v[0][0], v[1][0], v[2][0] };
	(*evecs)[1] = { v[0][1], v[1][1], v[2][1] };
	(*evecs)[2] = { v[0][2], v[1][2], v[2][2] };
}

// Compute unit-distance miter offset vector `d` satisfying `d . n_i ≈ 1` for incident normals,
// solved via symmetric 3x3 pseudoinverse so repeated coplanar facets do not skew the miter.
fn Vec3d topo_compute_miter_offset(Vec3d[] normals, double max_miter) @local
{
	if (normals.len == 0) return { 0.0, 0.0, 0.0 };
	if (normals.len == 1) return normals[0];

	double[3][3] ata = {};
	Vec3d b = { 0.0, 0.0, 0.0 };
	foreach (n : normals)
	{
		ata[0][0] += n.x * n.x;
		ata[0][1] += n.x * n.y;
		ata[0][2] += n.x * n.z;
		ata[1][1] += n.y * n.y;
		ata[1][2] += n.y * n.z;
		ata[2][2] += n.z * n.z;
		b += n;
	}
	ata[1][0] = ata[0][1];
	ata[2][0] = ata[0][2];
	ata[2][1] = ata[1][2];

	Vec3d avg_n = kmath::vec3d_safe_norm(b);
	double[3] evals;
	Vec3d[3] evecs;
	topo_jacobi_3x3(ata, &evals, &evecs);

	double max_eval = math::max(evals[0], math::max(evals[1], evals[2]));
	Vec3d d = { 0.0, 0.0, 0.0 };
	if (max_eval > 1e-15)
	{
		double thresh = max_eval * 1e-5;
		for (int k = 0; k < 3; k++)
		{
			if (evals[k] > thresh)
			{
				d += evecs[k] * (evecs[k].dot(b) / evals[k]);
			}
		}
	}

	bool avg_valid = avg_n.dot(avg_n) > 0.5;
	if (!kmath::is_finite_vec3d(d) || d.dot(d) <= 1e-20 || (avg_valid && d.dot(avg_n) <= 0.1))
	{
		if (!avg_valid) return normals[0];
		double cos_sum = 0.0;
		foreach (n : normals) cos_sum += avg_n.dot(n);
		double mean_cos = cos_sum / (double)normals.len;
		double factor = mean_cos > 1e-6 ? math::min(1.0 / mean_cos, max_miter) : 1.0;
		return avg_n * factor;
	}

	double len = math::sqrt(d.dot(d));
	if (len > max_miter)
	{
		d = d * (max_miter / len);
	}
	return d;
}

// Compute per-vertex miter-compensated unit-distance offset vectors over faces where `face_mask[fi]` is true.
// Must be called inside an active `@pool()`.
fn Vec3d[] topo_compute_vertex_offsets(PolyMesh* m, bool[] face_mask, Vec3d[] fnormals, double max_miter) @local
{
	sz vert_count = m.verts.len();
	sz face_count = m.faces.len();

	// Build a compact vertex -> incident masked face adjacency list in scratch memory.
	sz[] head = alloc::new_array(tmem, sz, vert_count);
	foreach (&h : head) *h = -1;

	sz[] corner_next = alloc::new_array(tmem, sz, m.face_verts.len());
	sz[] corner_face = alloc::new_array(tmem, sz, m.face_verts.len());

	for (sz fi = 0; fi < face_count; fi++)
	{
		if (!face_mask[fi]) continue;
		if (fnormals[fi].dot(fnormals[fi]) <= 0.5) continue;
		Face f = m.faces[fi];
		for (sz k = 0; k < f.count; k++)
		{
			sz slot = f.start + k;
			uint vi = m.face_verts[slot];
			corner_next[slot] = head[vi];
			corner_face[slot] = fi;
			head[vi] = slot;
		}
	}

	Vec3d[] offsets = alloc::new_array(tmem, Vec3d, vert_count);
	List {Vec3d} incident;
	incident.tinit(16);

	for (sz vi = 0; vi < vert_count; vi++)
	{
		incident.clear();
		sz cur = head[vi];
		while (cur >= 0)
		{
			incident.push(fnormals[corner_face[cur]]);
			cur = corner_next[cur];
		}
		if (incident.len() > 0)
		{
			offsets[vi] = topo_compute_miter_offset(incident.array_view(), max_miter);
		}
	}

	return offsets;
}

<*
 Extrude all faces matched by `sel` along their miter-compensated outward normals by `dist`.

 Handles single faces, contiguous multi-face islands without internal duplicate walls,
 negative pull distances (e.g. recessed pockets after inset), and full-mesh inflation when
 every face is selected.

 @param [&in] m : "Source mesh"
 @param sel : "Face selector identifying the region to extrude"
 @param dist : "Signed extrusion distance in meters (finite)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned extruded mesh preserving materials, shading settings, and pivot"
 @return? INVALID_TOPO_ARGS
*>
fn PolyMesh? op_extrude_faces(PolyMesh* m, FaceSelector sel, double dist, Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(dist)) return INVALID_TOPO_ARGS~;
	if (m.faces.len() == 0 || m.verts.len() == 0 || math::abs(dist) < TOPO_EPS)
	{
		return m.clone(allocator);
	}

	List {sz} selected = select_faces(m, sel, tmem);
	if (selected.len() == 0) return m.clone(allocator);

	sz face_count = m.faces.len();
	sz vert_count = m.verts.len();

	bool[] is_sel = alloc::new_array(tmem, bool, face_count);
	foreach (fi : selected) is_sel[fi] = true;

	Vec3d[] fnormals = alloc::new_array(tmem, Vec3d, face_count);
	for (sz fi = 0; fi < face_count; fi++) fnormals[fi] = m.face_normal(fi);

	Vec3d[] offsets = topo_compute_vertex_offsets(m, is_sel, fnormals, TOPO_EXTRUDE_MAX_MITER);

	// Index directed half-edges of selected faces to locate selected-region boundary edges.
	HashMap {ulong, bool} sel_half_edges;
	sel_half_edges.tinit(m.face_verts.len() + 16);

	bool[] used_by_sel = alloc::new_array(tmem, bool, vert_count);
	bool[] used_by_unsel = alloc::new_array(tmem, bool, vert_count);
	bool[] on_sel_boundary = alloc::new_array(tmem, bool, vert_count);

	for (sz fi = 0; fi < face_count; fi++)
	{
		uint[] loop = m.face_indices(fi);
		if (is_sel[fi])
		{
			for (sz k = 0; k < loop.len; k++)
			{
				uint a = loop[k];
				uint b = loop[(k + 1) % loop.len];
				used_by_sel[a] = true;
				if (a != b) sel_half_edges[directed_edge_key(a, b)] = true;
			}
		}
		else
		{
			foreach (vi : loop) used_by_unsel[vi] = true;
		}
	}

	List {TopoBoundaryHalfEdge} boundary_edges;
	boundary_edges.tinit(m.face_verts.len() / 2 + 16);

	for (sz fi = 0; fi < face_count; fi++)
	{
		if (!is_sel[fi]) continue;
		uint[] loop = m.face_indices(fi);
		FaceStyle style = face_style_of(m.faces[fi]);
		for (sz k = 0; k < loop.len; k++)
		{
			uint a = loop[k];
			uint b = loop[(k + 1) % loop.len];
			if (a == b) continue;
			if (!sel_half_edges.has_key(directed_edge_key(b, a)))
			{
				boundary_edges.push({
					.from = a,
					.to = b,
					.style = style,
				});
				on_sel_boundary[a] = true;
				on_sel_boundary[b] = true;
			}
		}
	}

	int[] orig_map = alloc::new_array(tmem, int, vert_count);
	int[] extr_map = alloc::new_array(tmem, int, vert_count);
	for (sz vi = 0; vi < vert_count; vi++)
	{
		orig_map[vi] = -1;
		extr_map[vi] = -1;
	}

	PolyMesh out;
	out.init_like(m, allocator);
	out.verts.reserve(vert_count + boundary_edges.len());
	out.faces.reserve(face_count + boundary_edges.len());
	out.face_verts.reserve(m.face_verts.len() + boundary_edges.len() * 4);

	// Emit original positions only for vertices still referenced by unselected faces or walls.
	for (sz vi = 0; vi < vert_count; vi++)
	{
		if (used_by_unsel[vi] || on_sel_boundary[vi])
		{
			orig_map[vi] = (int)out.add_vert(m.verts[vi]);
		}
		if (used_by_sel[vi])
		{
			extr_map[vi] = (int)out.add_vert(m.verts[vi] + offsets[vi] * dist);
		}
	}

	List {uint} scratch;
	scratch.tinit(16);

	for (sz fi = 0; fi < face_count; fi++)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len < 3) continue;
		scratch.clear();
		if (is_sel[fi])
		{
			foreach (vi : loop) scratch.push((uint)extr_map[vi]);
		}
		else
		{
			foreach (vi : loop) scratch.push((uint)orig_map[vi]);
		}
		add_styled_face(&out, scratch.array_view(), face_style_of(m.faces[fi]));
	}

	// Stitch each selected-region boundary half-edge `(a -> b)` with `(a, b, b', a')`:
	// `a -> b` opposes the unselected neighbor's `b -> a` and `b' -> a'` opposes the moved face's `a' -> b'`.
	foreach (be : boundary_edges)
	{
		uint a = (uint)orig_map[be.from];
		uint b = (uint)orig_map[be.to];
		uint bp = (uint)extr_map[be.to];
		uint ap = (uint)extr_map[be.from];
		add_styled_face(&out, { a, b, bp, ap }, be.style);
	}

	if (m.has_uvs() && !out.is_empty() && out.uvs.len() == 0)
	{
		out.fill_default_box_uvs(1.0);
	}

	return out;
}

// Check that a candidate 2D planar inset leaves positive-area inner face and positive-area bevel quads.
fn bool topo_inset_planar_valid(Vec2d[] outer_2d, Vec2d[] inner_2d) @local
{
	sz k = outer_2d.len;
	double inner_area2 = 0.0;
	for (sz i = 0; i < k; i++)
	{
		inner_area2 += inner_2d[i].cross(inner_2d[(i + 1) % k]);
	}
	if (inner_area2 <= TOPO_EAR_MIN_AREA2) return false;

	for (sz i = 0; i < k; i++)
	{
		sz next = (i + 1) % k;
		Vec2d a = outer_2d[i];
		Vec2d b = outer_2d[next];
		Vec2d c = inner_2d[next];
		Vec2d d = inner_2d[i];
		double quad_area2 = (b - a).cross(c - a) + (c - a).cross(d - a);
		if (quad_area2 <= TOPO_EAR_MIN_AREA2) return false;
	}
	return true;
}

// Compute inward inset corner positions for face `fi` into `out_pts`, reclaiming per-face scratch via `@pool()`.
fn void topo_compute_inset_corners(
	PolyMesh* m,
	sz fi,
	Vec3d fn_unit,
	double amount,
	double depth,
	List {Vec3d}* out_pts) @local => @pool()
{
	uint[] loop = m.face_indices(fi);
	sz k = loop.len;
	Vec3d centroid = face_centroid(m, fi);

	Vec3d[] pts = alloc::new_array(tmem, Vec3d, k);
	for (sz i = 0; i < k; i++) pts[i] = m.verts[(sz)loop[i]];

	Vec3d[] edge_dir = alloc::new_array(tmem, Vec3d, k);
	Vec3d[] edge_in = alloc::new_array(tmem, Vec3d, k);
	double[] edge_len = alloc::new_array(tmem, double, k);

	for (sz i = 0; i < k; i++)
	{
		Vec3d e = pts[(i + 1) % k] - pts[i];
		double l = math::sqrt(e.dot(e));
		edge_len[i] = l;
		edge_dir[i] = l > TOPO_EPS ? (e / l) : (Vec3d){ 0.0, 0.0, 0.0 };
		edge_in[i] = kmath::vec3d_safe_norm(fn_unit.cross(edge_dir[i]));
	}

	Vec3d[] raw_off = alloc::new_array(tmem, Vec3d, k);
	for (sz i = 0; i < k; i++)
	{
		sz prev = (i + k - 1) % k;
		Vec3d n_prev = edge_in[prev];
		Vec3d n_next = edge_in[i];
		Vec3d bis = n_prev + n_next;
		double denom = bis.dot(n_prev);
		if (denom > 1e-6)
		{
			Vec3d off = bis * (amount / denom);
			double max_spike = amount * 4.0;
			double off_len = math::sqrt(off.dot(off));
			if (off_len > max_spike) off = off * (max_spike / off_len);
			raw_off[i] = off;
		}
		else
		{
			raw_off[i] = (centroid - pts[i]) * 0.95;
		}
	}

	// Uniformly scale miter offsets down whenever `amount` exceeds 95% of any edge clearance or edge collapse.
	double scale = 1.0;
	for (sz i = 0; i < k; i++)
	{
		double h = (centroid - pts[i]).dot(edge_in[i]);
		if (h > TOPO_EPS)
		{
			double limit = (0.95 * h) / amount;
			if (limit < scale) scale = limit;
		}

		sz next = (i + 1) % k;
		double shrink = -(raw_off[next] - raw_off[i]).dot(edge_dir[i]);
		if (shrink > TOPO_EPS && edge_len[i] > TOPO_EPS)
		{
			double limit = (0.95 * edge_len[i]) / shrink;
			if (limit < scale) scale = limit;
		}

		Vec3d to_c = centroid - pts[i];
		double dist_c = math::sqrt(to_c.dot(to_c));
		double off_len = math::sqrt(raw_off[i].dot(raw_off[i]));
		if (dist_c > TOPO_EPS && off_len > TOPO_EPS && raw_off[i].dot(to_c) > 0.0)
		{
			double proj = raw_off[i].dot(to_c) / dist_c;
			if (proj > 0.95 * dist_c)
			{
				double limit = (0.95 * dist_c) / proj;
				if (limit < scale) scale = limit;
			}
		}
	}
	scale = math::clamp(scale, 0.0, 1.0);

	Vec3d basis_u;
	Vec3d basis_v;
	kmath::orthonormal_basis_d(fn_unit, &basis_u, &basis_v);

	Vec2d[] outer_2d = alloc::new_array(tmem, Vec2d, k);
	Vec2d[] inner_2d = alloc::new_array(tmem, Vec2d, k);
	for (sz i = 0; i < k; i++)
	{
		Vec3d rel = pts[i] - centroid;
		outer_2d[i] = { rel.dot(basis_u), rel.dot(basis_v) };
	}

	Vec3d depth_shift = fn_unit * depth;
	double cur_scale = scale;
	for (int attempt = 0; attempt < 16; attempt++)
	{
		out_pts.clear();
		for (sz i = 0; i < k; i++)
		{
			Vec3d p_in = pts[i] + raw_off[i] * cur_scale;
			out_pts.push(p_in + depth_shift);
			Vec3d rel = p_in - centroid;
			inner_2d[i] = { rel.dot(basis_u), rel.dot(basis_v) };
		}
		if (topo_inset_planar_valid(outer_2d, inner_2d)) return;
		cur_scale *= 0.5;
	}

	// Fallback for heavily reflex faces: shrink linearly toward the face centroid.
	double max_r = 0.0;
	for (sz i = 0; i < k; i++)
	{
		double r = math::sqrt((pts[i] - centroid).dot(pts[i] - centroid));
		if (r > max_r) max_r = r;
	}
	double frac = max_r > TOPO_EPS ? math::min(amount / max_r, 0.95) : 0.5;
	out_pts.clear();
	for (sz i = 0; i < k; i++)
	{
		out_pts.push(pts[i] + (centroid - pts[i]) * frac + depth_shift);
	}
}

<*
 Inset each face matched by `sel` inward by `amount` with optional normal shift `depth`.

 Replaces each selected k-gon with its inset polygon plus `k` connecting bevel quads,
 clamping large inset distances toward the face centroid so faces never self-intersect.

 @param [&in] m : "Source mesh"
 @param sel : "Face selector identifying faces to inset"
 @param amount : "Inward perpendicular inset distance in meters (> 0)"
 @param depth : "Signed shift along each face normal in meters (`< 0` recess, `> 0` boss)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned inset mesh preserving materials, shading settings, and pivot"
 @return? INVALID_TOPO_ARGS
*>
fn PolyMesh? op_inset_faces(PolyMesh* m, FaceSelector sel, double amount, double depth = 0.0, Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(amount) || amount <= 0.0 || !math::is_finite(depth))
	{
		return INVALID_TOPO_ARGS~;
	}
	if (m.faces.len() == 0 || m.verts.len() == 0)
	{
		return m.clone(allocator);
	}

	List {sz} selected = select_faces(m, sel, tmem);
	if (selected.len() == 0) return m.clone(allocator);

	sz face_count = m.faces.len();
	bool[] is_sel = alloc::new_array(tmem, bool, face_count);
	sz extra_verts = 0;
	sz extra_faces = 0;
	foreach (fi : selected)
	{
		is_sel[fi] = true;
		extra_verts += m.faces[fi].count;
		extra_faces += m.faces[fi].count;
	}

	PolyMesh out;
	out.init_like(m, allocator);
	out.verts.reserve(m.verts.len() + extra_verts);
	out.faces.reserve(face_count + extra_faces);
	out.face_verts.reserve(m.face_verts.len() + extra_verts * 5);

	out.verts.push_all(m.verts.array_view());

	List {Vec3d} inner_pts;
	inner_pts.tinit(16);
	List {uint} inner_ids;
	inner_ids.tinit(16);

	for (sz fi = 0; fi < face_count; fi++)
	{
		uint[] loop = m.face_indices(fi);
		FaceStyle style = face_style_of(m.faces[fi]);
		if (!is_sel[fi] || loop.len < 3)
		{
			if (loop.len >= 3) add_styled_face(&out, loop, style);
			continue;
		}

		Vec3d fn_unit = m.face_normal(fi);
		if (fn_unit.dot(fn_unit) <= 0.5)
		{
			add_styled_face(&out, loop, style);
			continue;
		}

		inner_pts.clear();
		inner_pts.reserve(loop.len);
		topo_compute_inset_corners(m, fi, fn_unit, amount, depth, &inner_pts);
		inner_ids.clear();
		foreach (p : inner_pts)
		{
			inner_ids.push(out.add_vert(p));
		}

		add_styled_face(&out, inner_ids.array_view(), style);

		sz k = loop.len;
		for (sz i = 0; i < k; i++)
		{
			sz next = (i + 1) % k;
			add_styled_face(&out, { loop[i], loop[next], inner_ids[next], inner_ids[i] }, style);
		}
	}

	if (m.has_uvs() && !out.is_empty() && out.uvs.len() == 0)
	{
		out.fill_default_box_uvs(1.0);
	}

	return out;
}

<*
 Hollow a closed solid or solidify an open surface to uniform wall `thickness`.

 When `has_open_faces` is true, faces matching `open_faces` are removed and the open rim is
 stitched between the outer skin and flipped inner skin. Open meshes without `has_open_faces`
 are solidified across all existing boundary edges; closed meshes receive a flipped inner cavity.

 @param [&in] m : "Source mesh (must be non-empty)"
 @param thickness : "Wall thickness in meters (> 0)"
 @param open_faces : "Face selector for faces removed to open the shell"
 @param has_open_faces : "True to drop faces matching `open_faces` and stitch the opening rim"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned watertight shelled or solidified mesh"
 @return? INVALID_TOPO_ARGS, TOPO_OP_FAILED
*>
fn PolyMesh? op_shell(
	PolyMesh* m,
	double thickness,
	FaceSelector open_faces = {},
	bool has_open_faces = false,
	Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(thickness) || thickness <= 0.0)
	{
		return INVALID_TOPO_ARGS~;
	}
	if (m.is_empty())
	{
		return m.clone(allocator);
	}

	sz face_count = m.faces.len();
	sz vert_count = m.verts.len();

	bool[] kept = alloc::new_array(tmem, bool, face_count);
	foreach (&flag : kept) *flag = true;

	if (has_open_faces)
	{
		List {sz} dropped = select_faces(m, open_faces, tmem);
		foreach (fi : dropped) kept[fi] = false;
	}

	sz kept_count = 0;
	for (sz fi = 0; fi < face_count; fi++)
	{
		if (kept[fi] && m.faces[fi].count >= 3) kept_count++;
	}
	if (kept_count == 0) return TOPO_OP_FAILED~;

	Vec3d[] fnormals = alloc::new_array(tmem, Vec3d, face_count);
	for (sz fi = 0; fi < face_count; fi++)
	{
		if (kept[fi]) fnormals[fi] = m.face_normal(fi);
	}

	// Compute miter normals strictly from kept faces so opened rims stay flush with the cut plane.
	Vec3d[] offsets = topo_compute_vertex_offsets(m, kept, fnormals, TOPO_SHELL_MAX_MITER);

	HashMap {ulong, bool} kept_half_edges;
	kept_half_edges.tinit(m.face_verts.len() + 16);

	bool[] vert_used = alloc::new_array(tmem, bool, vert_count);
	for (sz fi = 0; fi < face_count; fi++)
	{
		if (!kept[fi]) continue;
		uint[] loop = m.face_indices(fi);
		if (loop.len < 3) continue;
		for (sz k = 0; k < loop.len; k++)
		{
			uint a = loop[k];
			uint b = loop[(k + 1) % loop.len];
			vert_used[a] = true;
			if (a != b) kept_half_edges[directed_edge_key(a, b)] = true;
		}
	}

	List {TopoBoundaryHalfEdge} rim_edges;
	rim_edges.tinit(m.face_verts.len() / 2 + 16);

	for (sz fi = 0; fi < face_count; fi++)
	{
		if (!kept[fi]) continue;
		uint[] loop = m.face_indices(fi);
		if (loop.len < 3) continue;
		FaceStyle style = face_style_of(m.faces[fi]);
		for (sz k = 0; k < loop.len; k++)
		{
			uint a = loop[k];
			uint b = loop[(k + 1) % loop.len];
			if (a == b) continue;
			if (!kept_half_edges.has_key(directed_edge_key(b, a)))
			{
				rim_edges.push({
					.from = a,
					.to = b,
					.style = style,
				});
			}
		}
	}

	int[] outer_map = alloc::new_array(tmem, int, vert_count);
	int[] inner_map = alloc::new_array(tmem, int, vert_count);
	for (sz vi = 0; vi < vert_count; vi++)
	{
		outer_map[vi] = -1;
		inner_map[vi] = -1;
	}

	PolyMesh out;
	out.init_like(m, allocator);
	out.verts.reserve(vert_count * 2);
	out.faces.reserve(kept_count * 2 + rim_edges.len());
	out.face_verts.reserve(m.face_verts.len() * 2 + rim_edges.len() * 4);

	for (sz vi = 0; vi < vert_count; vi++)
	{
		if (!vert_used[vi]) continue;
		outer_map[vi] = (int)out.add_vert(m.verts[vi]);
		inner_map[vi] = (int)out.add_vert(m.verts[vi] - offsets[vi] * thickness);
	}

	List {uint} scratch;
	scratch.tinit(16);

	// Emit kept outer faces and reversed inner faces.
	for (sz fi = 0; fi < face_count; fi++)
	{
		if (!kept[fi]) continue;
		uint[] loop = m.face_indices(fi);
		if (loop.len < 3) continue;
		FaceStyle style = face_style_of(m.faces[fi]);

		scratch.clear();
		foreach (vi : loop) scratch.push((uint)outer_map[vi]);
		add_styled_face(&out, scratch.array_view(), style);

		scratch.clear();
		for (sz k = loop.len; k > 0; k--) scratch.push((uint)inner_map[loop[k - 1]]);
		add_styled_face(&out, scratch.array_view(), style);
	}

	// Each kept-shell boundary half-edge `(u -> v)` is stitched with `(v, u, u_in, v_in)` so
	// `v -> u` opposes the outer face's `u -> v` and `u_in -> v_in` opposes the flipped inner face's `v_in -> u_in`.
	foreach (re : rim_edges)
	{
		uint u_out = (uint)outer_map[re.from];
		uint v_out = (uint)outer_map[re.to];
		uint u_in = (uint)inner_map[re.from];
		uint v_in = (uint)inner_map[re.to];
		add_styled_face(&out, { v_out, u_out, u_in, v_in }, re.style);
	}

	if (m.has_uvs() && !out.is_empty() && out.uvs.len() == 0)
	{
		out.fill_default_box_uvs(1.0);
	}

	return out;
}

// --- Planar Bisect & 2D Cut-Cap Triangulation ---

fn double topo_ring_signed_area_2d(TopoIndexedPt2[] ring) @local
{
	if (ring.len < 3) return 0.0;
	double area2 = 0.0;
	sz n = ring.len;
	for (sz i = 0; i < n; i++)
	{
		area2 += ring[i].p.cross(ring[(i + 1) % n].p);
	}
	return area2;
}

fn bool topo_points_coincide_2d(Vec2d p, Vec2d q) @local @inline
{
	return p.x == q.x && p.y == q.y;
}

fn bool topo_point_in_ring_2d(Vec2d p, TopoIndexedPt2[] ring) @local
{
	bool inside = false;
	sz n = ring.len;
	for (sz i = 0, sz j = n - 1; i < n; j = i++)
	{
		Vec2d a = ring[i].p;
		Vec2d b = ring[j].p;
		if ((a.y > p.y) != (b.y > p.y))
		{
			double ix = a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
			if (p.x < ix) inside = !inside;
		}
	}
	return inside;
}

// Boundary-inclusive triangle containment test so collinear reflex vertices block invalid ears.
fn bool topo_point_in_triangle_2d(Vec2d p, Vec2d a, Vec2d b, Vec2d c) @local
{
	double d1 = (p - a).cross(b - a);
	double d2 = (p - b).cross(c - b);
	double d3 = (p - c).cross(a - c);
	bool all_nonneg = d1 >= -TOPO_EPS && d2 >= -TOPO_EPS && d3 >= -TOPO_EPS;
	bool all_nonpos = d1 <= TOPO_EPS && d2 <= TOPO_EPS && d3 <= TOPO_EPS;
	return all_nonneg || all_nonpos;
}

// True when ray `v -> target` enters the local interior wedge of CCW corner `prev -> v -> next`.
fn bool topo_in_interior_wedge_2d(Vec2d prev, Vec2d v, Vec2d next, Vec2d target) @local
{
	Vec2d e1 = v - prev;
	Vec2d e2 = next - v;
	Vec2d d = target - v;
	double c1 = e1.cross(d);
	double c2 = e2.cross(d);
	double turn = e1.cross(e2);
	if (turn > TOPO_EPS || (math::abs(turn) <= TOPO_EPS && e1.dot(e2) >= 0.0))
	{
		return c1 >= -TOPO_EPS && c2 >= -TOPO_EPS;
	}
	return c1 >= -TOPO_EPS || c2 >= -TOPO_EPS;
}

fn void topo_insert_pt2(TopoIndexedPt2[] buf, sz* count, sz index, TopoIndexedPt2 value) @local
{
	for (sz i = *count; i > index; i--) buf[i] = buf[i - 1];
	buf[index] = value;
	*count += 1;
}

fn void topo_remove_pt2(TopoIndexedPt2[] buf, sz* count, sz index) @local
{
	for (sz i = index; i + 1 < *count; i++) buf[i] = buf[i + 1];
	*count -= 1;
}

fn void topo_splice_hole(TopoIndexedPt2[] outer, sz* outer_count, TopoIndexedPt2[] hole, sz start, sz visible) @local
{
	sz m = hole.len;
	TopoIndexedPt2 bridge_outer = outer[visible];
	TopoIndexedPt2 bridge_hole = hole[start];
	sz at = visible + 1;
	for (sz j = 0; j < m; j++)
	{
		topo_insert_pt2(outer, outer_count, at + j, hole[(start + j) % m]);
	}
	topo_insert_pt2(outer, outer_count, at + m, bridge_hole);
	topo_insert_pt2(outer, outer_count, at + m + 1, bridge_outer);
}

// Bridge one CW hole loop into a CCW outer working ring via rightward ray visibility.
fn void topo_bridge_hole(TopoIndexedPt2[] outer, sz* outer_count, TopoIndexedPt2[] hole) @local
{
	sz start = 0;
	for (sz i = 1; i < hole.len; i++)
	{
		if (hole[i].p.x > hole[start].p.x
			|| (hole[i].p.x == hole[start].p.x && hole[i].p.y > hole[start].p.y))
		{
			start = i;
		}
	}
	Vec2d m = hole[start].p;

	sz n = *outer_count;
	bool found = false;
	sz edge_at = 0;
	double crossing_x = 0.0;

	// Upward edges (`b.y > a.y`) bound the CCW interior on their left, facing the +x ray from `m`.
	for (sz i = 0; i < n; i++)
	{
		Vec2d a = outer[i].p;
		Vec2d b = outer[(i + 1) % n].p;
		if (b.y <= a.y) continue;
		if (m.y < a.y || m.y > b.y) continue;
		double t = (m.y - a.y) / (b.y - a.y);
		double ix = a.x + t * (b.x - a.x);
		if (ix <= m.x + TOPO_EPS) continue;
		if (!found || ix < crossing_x - TOPO_EPS)
		{
			found = true;
			crossing_x = ix;
			edge_at = i;
		}
	}

	if (!found)
	{
		sz nearest = 0;
		double best_d = (outer[0].p - m).length_sq();
		for (sz i = 1; i < n; i++)
		{
			double d = (outer[i].p - m).length_sq();
			if (d < best_d)
			{
				best_d = d;
				nearest = i;
			}
		}
		topo_splice_hole(outer, outer_count, hole, start, nearest);
		return;
	}

	sz idx_a = edge_at;
	sz idx_b = (edge_at + 1) % n;
	Vec2d edge_a = outer[idx_a].p;
	Vec2d edge_b = outer[idx_b].p;
	Vec2d crossing = { crossing_x, m.y };

	sz idx_p;
	if (math::abs(m.y - edge_a.y) <= TOPO_EPS)
	{
		idx_p = idx_a;
	}
	else if (math::abs(m.y - edge_b.y) <= TOPO_EPS)
	{
		idx_p = idx_b;
	}
	else if (edge_a.x > edge_b.x + TOPO_EPS)
	{
		idx_p = idx_a;
	}
	else if (edge_b.x > edge_a.x + TOPO_EPS)
	{
		idx_p = idx_b;
	}
	else
	{
		idx_p = (edge_a - m).length_sq() <= (edge_b - m).length_sq() ? idx_a : idx_b;
	}

	Vec2d p_cand = outer[idx_p].p;
	sz visible = idx_p;
	Vec2d to_p = p_cand - m;
	double best_len = to_p.length();
	double best_cos = best_len > 0.0 ? to_p.x / best_len : 1.0;
	double max_x = math::max(crossing.x, p_cand.x);

	for (sz i = 0; i < n; i++)
	{
		if (outer[i].id == outer[idx_p].id) continue;
		Vec2d v = outer[i].p;
		if (v.x < m.x - TOPO_EPS || v.x > max_x + TOPO_EPS) continue;
		if (topo_points_coincide_2d(v, m) || topo_points_coincide_2d(v, crossing) || topo_points_coincide_2d(v, p_cand))
		{
			continue;
		}
		if (!topo_point_in_triangle_2d(v, m, crossing, p_cand)) continue;

		Vec2d to_v = v - m;
		double len = to_v.length();
		if (len <= TOPO_EPS) continue;
		double cosang = to_v.x / len;
		if (cosang > best_cos + TOPO_BRIDGE_ANGLE_EPS
			|| (cosang > best_cos - TOPO_BRIDGE_ANGLE_EPS && len < best_len))
		{
			best_cos = cosang;
			best_len = len;
			visible = i;
		}
	}

	uint target_id = outer[visible].id;
	if (!topo_in_interior_wedge_2d(outer[(visible + n - 1) % n].p, outer[visible].p, outer[(visible + 1) % n].p, m))
	{
		for (sz k = 0; k < n; k++)
		{
			if (outer[k].id != target_id) continue;
			if (topo_in_interior_wedge_2d(outer[(k + n - 1) % n].p, outer[k].p, outer[(k + 1) % n].p, m))
			{
				visible = k;
				break;
			}
		}
	}

	topo_splice_hole(outer, outer_count, hole, start, visible);
}

// Ear-clip a CCW simple indexed polygon (possibly containing bridged slits and collinear edge vertices).
fn void topo_ear_clip(List {uint[3]}* out_tris, TopoIndexedPt2[] ring) @local
{
	if (ring.len < 3) return;

	TopoIndexedPt2[] pts = alloc::new_array(tmem, TopoIndexedPt2, ring.len);
	for (sz i = 0; i < ring.len; i++) pts[i] = ring[i];
	sz count = ring.len;

	while (count >= 3)
	{
		bool simplified = true;
		while (simplified && count >= 3)
		{
			simplified = false;
			for (sz i = 0; i < count; i++)
			{
				sz next = (i + 1) % count;
				if (pts[i].id == pts[next].id)
				{
					topo_remove_pt2(pts, &count, next);
					simplified = true;
					break;
				}
			}
			if (simplified || count < 4) continue;
			for (sz i = 0; i < count; i++)
			{
				sz prev = (i + count - 1) % count;
				sz next = (i + 1) % count;
				if (pts[prev].id == pts[next].id)
				{
					if (next > i)
					{
						topo_remove_pt2(pts, &count, next);
						topo_remove_pt2(pts, &count, i);
					}
					else
					{
						topo_remove_pt2(pts, &count, i);
						topo_remove_pt2(pts, &count, next);
					}
					simplified = true;
					break;
				}
			}
		}

		if (count < 3) break;
		if (count == 3)
		{
			TopoIndexedPt2 a = pts[0];
			TopoIndexedPt2 b = pts[1];
			TopoIndexedPt2 c = pts[2];
			if (a.id != b.id && b.id != c.id && c.id != a.id
				&& (b.p - a.p).cross(c.p - a.p) > TOPO_EAR_MIN_AREA2)
			{
				out_tris.push({ a.id, b.id, c.id });
			}
			break;
		}

		sz m = count;
		sz chosen = m;
		sz fallback = m;
		double fallback_area2 = 0.0;

		for (sz i = 0; i < m; i++)
		{
			sz prev = (i + m - 1) % m;
			sz next = (i + 1) % m;
			TopoIndexedPt2 a = pts[prev];
			TopoIndexedPt2 b = pts[i];
			TopoIndexedPt2 c = pts[next];
			double cross = (b.p - a.p).cross(c.p - b.p);
			if (cross <= TOPO_EAR_MIN_AREA2) continue;

			bool empty = true;
			for (sz j = 0; j < m; j++)
			{
				if (j == prev || j == i || j == next) continue;
				TopoIndexedPt2 v = pts[j];
				if (v.id == a.id || v.id == b.id || v.id == c.id) continue;
				if (topo_points_coincide_2d(v.p, a.p) || topo_points_coincide_2d(v.p, b.p) || topo_points_coincide_2d(v.p, c.p))
				{
					continue;
				}
				if (topo_point_in_triangle_2d(v.p, a.p, b.p, c.p))
				{
					empty = false;
					break;
				}
			}

			if (empty)
			{
				chosen = i;
				break;
			}

			if (fallback == m || cross < fallback_area2)
			{
				fallback = i;
				fallback_area2 = cross;
			}
		}

		if (chosen == m) chosen = fallback != m ? fallback : 0;

		sz prev = (chosen + m - 1) % m;
		sz next = (chosen + 1) % m;
		TopoIndexedPt2 a = pts[prev];
		TopoIndexedPt2 b = pts[chosen];
		TopoIndexedPt2 c = pts[next];
		if (a.id != b.id && b.id != c.id && c.id != a.id
			&& (b.p - a.p).cross(c.p - a.p) > TOPO_EAR_MIN_AREA2)
		{
			out_tris.push({ a.id, b.id, c.id });
		}
		topo_remove_pt2(pts, &count, chosen);
	}
}

fn void topo_triangulate_region(List {uint[3]}* out_tris, TopoIndexedPt2[] outer_ring, TopoIndexedPt2[][] hole_rings) @local
{
	sz total_hole_pts = 0;
	foreach (h : hole_rings) total_hole_pts += h.len;

	sz cap = outer_ring.len + total_hole_pts + hole_rings.len * 2;
	TopoIndexedPt2[] work = alloc::new_array(tmem, TopoIndexedPt2, cap);
	sz count = outer_ring.len;
	for (sz i = 0; i < outer_ring.len; i++) work[i] = outer_ring[i];

	if (hole_rings.len > 0)
	{
		double[] rightmost = alloc::new_array(tmem, double, hole_rings.len);
		sz[] order = alloc::new_array(tmem, sz, hole_rings.len);

		foreach (i, h : hole_rings)
		{
			double rx = h[0].p.x;
			foreach (pt : h)
			{
				if (pt.p.x > rx) rx = pt.p.x;
			}
			rightmost[i] = rx;
			order[i] = i;
		}

		// Sort holes descending by rightmost x so later bridges never intersect earlier ones.
		for (sz i = 1; i < order.len; i++)
		{
			sz key = order[i];
			double key_x = rightmost[key];
			sz j = i;
			while (j > 0 && rightmost[order[j - 1]] < key_x)
			{
				order[j] = order[j - 1];
				j--;
			}
			order[j] = key;
		}

		foreach (idx : order)
		{
			topo_bridge_hole(work, &count, hole_rings[idx]);
		}
	}

	topo_ear_clip(out_tris, work[:count]);
}

// Return or create the canonical plane-intersection vertex on undirected edge `(a, b)`.
fn uint topo_get_cut_vert(
	PolyMesh* m,
	PolyMesh* out,
	double[] sd,
	HashMap {ulong, uint}* cache,
	uint a,
	uint b,
	Vec3d cut_n,
	double cut_d,
	uint comp_id = 0,
	List {uint}* out_vert_comp = null) @local
{
	uint lo = a < b ? a : b;
	uint hi = a < b ? b : a;
	ulong key = undirected_edge_key(lo, hi);
	if (try cached = (*cache)[key]) return cached;

	double d_lo = sd[lo];
	double d_hi = sd[hi];
	double denom = d_lo - d_hi;
	double t = math::abs(denom) > 1e-24 ? math::clamp(d_lo / denom, 0.0, 1.0) : 0.5;
	Vec3d p = m.verts[(sz)lo] + (m.verts[(sz)hi] - m.verts[(sz)lo]) * t;
	// Project strictly onto the cut plane to eliminate interpolation drift.
	p -= cut_n * (p.dot(cut_n) - cut_d);

	uint idx = out.add_vert(p);
	if (out_vert_comp != null) out_vert_comp.push(comp_id);
	(*cache)[key] = idx;
	return idx;
}

// Choose the unused outgoing cap edge making the tightest left turn so touching outer loops
// separate and touching hole loops merge without crossings.
fn sz topo_pick_next_cap_edge(
	TopoCapEdge[] edges,
	sz[] out_head,
	sz[] out_next,
	Vec2d[] pts_2d,
	uint prev_v,
	uint cur_v) @local
{
	sz best = -1;
	double best_turn = -10.0;
	Vec2d d_in = pts_2d[cur_v] - pts_2d[prev_v];

	sz e = out_head[cur_v];
	while (e >= 0)
	{
		if (!edges[e].used)
		{
			if (best < 0)
			{
				best = e;
				Vec2d d_out = pts_2d[edges[e].to] - pts_2d[cur_v];
				best_turn = math::atan2(d_in.cross(d_out), d_in.dot(d_out));
				if (best_turn <= -math::PI + 1e-12) best_turn = math::PI;
			}
			else
			{
				Vec2d d_out = pts_2d[edges[e].to] - pts_2d[cur_v];
				double turn = math::atan2(d_in.cross(d_out), d_in.dot(d_out));
				if (turn <= -math::PI + 1e-12) turn = math::PI;
				if (turn > best_turn)
				{
					best_turn = turn;
					best = e;
				}
			}
		}
		e = out_next[e];
	}
	return best;
}

fn void topo_record_cap_loop(
	List {TopoCapLoop}* loops,
	uint[] verts,
	Vec2d[] pts_2d,
	FaceStyle style,
	uint[] vert_comp = {}) @local
{
	if (verts.len < 3) return;
	TopoIndexedPt2[] ring = alloc::new_array(tmem, TopoIndexedPt2, verts.len);
	for (sz i = 0; i < verts.len; i++)
	{
		ring[i] = { .p = pts_2d[verts[i]], .id = verts[i] };
	}
	double area2 = topo_ring_signed_area_2d(ring);
	if (math::abs(area2) <= TOPO_EAR_MIN_AREA2) return;
	uint comp = vert_comp.len > 0 ? vert_comp[verts[0]] : 0;
	loops.push({
		.pts = ring,
		.area2 = area2,
		.style = style,
		.comp = comp,
	});
}

// Mark cut-plane vertices and collect reversed open boundary half-edges lying on the cut plane.
fn void collect_cut_plane_edges(
	PolyMesh* out,
	Vec3d cut_n,
	double cut_d,
	bool[] on_plane,
	List {TopoCapEdge}* cap_edges) @local
{
	HashMap {ulong, bool} half_edges;
	half_edges.tinit(out.face_verts.len() + 16);

	for (sz fi = 0; fi < out.faces.len(); fi++)
	{
		uint[] loop = out.face_indices(fi);
		for (sz k = 0; k < loop.len; k++)
		{
			uint a = loop[k];
			uint b = loop[(k + 1) % loop.len];
			if (a != b) half_edges[directed_edge_key(a, b)] = true;
		}
	}

	sz vert_count = out.verts.len();
	for (sz vi = 0; vi < vert_count; vi++)
	{
		double dist = out.verts[vi].dot(cut_n) - cut_d;
		on_plane[vi] = math::abs(dist) <= TOPO_CAP_PLANE_TOL;
	}

	// Collect reversed boundary half-edges `(v -> u)` so cap faces oppose the clipped walls' `(u -> v)`.
	for (sz fi = 0; fi < out.faces.len(); fi++)
	{
		uint[] loop = out.face_indices(fi);
		FaceStyle style = face_style_of(out.faces[fi]);
		for (sz k = 0; k < loop.len; k++)
		{
			uint a = loop[k];
			uint b = loop[(k + 1) % loop.len];
			if (a == b) continue;
			if (!on_plane[a] || !on_plane[b]) continue;
			if (!half_edges.has_key(directed_edge_key(b, a)))
			{
				cap_edges.push({
					.from = b,
					.to = a,
					.style = style,
					.used = false,
				});
			}
		}
	}
}

// Walk cut-plane boundary edges into simple closed 2D loops via tightest-left-turn chaining.
fn void chain_cap_loops(
	sz vert_count,
	TopoCapEdge[] edge_slice,
	Vec2d[] pts_2d,
	List {TopoCapLoop}* loops,
	uint[] vert_comp = {}) @local
{
	sz[] out_head = alloc::new_array(tmem, sz, vert_count);
	foreach (&h : out_head) *h = -1;
	sz[] out_next = alloc::new_array(tmem, sz, edge_slice.len);

	for (sz ei = 0; ei < edge_slice.len; ei++)
	{
		uint u = edge_slice[ei].from;
		out_next[ei] = out_head[u];
		out_head[u] = ei;
	}

	List {uint} walk;
	walk.tinit(64);
	HashMap {uint, sz} pos_in_walk;
	pos_in_walk.tinit(64);

	for (sz start_e = 0; start_e < edge_slice.len; start_e++)
	{
		if (edge_slice[start_e].used) continue;

		walk.clear();
		pos_in_walk.clear();

		edge_slice[start_e].used = true;
		FaceStyle loop_style = edge_slice[start_e].style;
		uint v0 = edge_slice[start_e].from;
		uint cur = edge_slice[start_e].to;
		walk.push(v0);
		pos_in_walk[v0] = 0;

		sz guard = edge_slice.len + 2;
		while (guard-- > 0)
		{
			if (try hit_idx = pos_in_walk[cur])
			{
				uint[] sub = walk.array_view()[hit_idx..];
				topo_record_cap_loop(loops, sub, pts_2d, loop_style, vert_comp);

				// Trim extracted vertices from `walk` and continue if open tail remains.
				while (walk.len() > hit_idx + 1)
				{
					if (try removed = walk.pop()) (void)pos_in_walk.remove(removed);
				}
				if (hit_idx == 0) break;
				cur = walk[^1];
			}
			else
			{
				pos_in_walk[cur] = walk.len();
				walk.push(cur);
			}

			uint prev = walk.len() >= 2 ? walk[walk.len() - 2] : v0;
			sz next_e = topo_pick_next_cap_edge(edge_slice, out_head, out_next, pts_2d, prev, cur);
			if (next_e < 0) break;
			edge_slice[next_e].used = true;
			cur = edge_slice[next_e].to;
		}
	}
}

fn bool aabb3d_encloses(Aabb3d outer, Aabb3d inner, double tol) @local @inline
{
	if (!outer.valid || !inner.valid) return false;
	return outer.min.x <= inner.min.x + tol && outer.max.x >= inner.max.x - tol
		&& outer.min.y <= inner.min.y + tol && outer.max.y >= inner.max.y - tol
		&& outer.min.z <= inner.min.z + tol && outer.max.z >= inner.max.z - tol;
}

// Pair CW hole loops with their enclosing CCW outer loop, preferring matching component and
// 3D-enclosing bounds so overlapping solids never steal a cavity hole.
fn void triangulate_cap_loops(
	PolyMesh* out,
	TopoCapLoop[] loops,
	Vec2d[] pts_2d,
	sz cap_edge_count,
	uint[] vert_comp = {},
	Aabb3d[] comp_bounds = {}) @local
{
	List {sz} outers;
	outers.tinit(loops.len);
	List {sz} holes;
	holes.tinit(loops.len);

	for (sz i = 0; i < loops.len; i++)
	{
		if (loops[i].area2 > 0.0)
		{
			outers.push(i);
		}
		else
		{
			holes.push(i);
		}
	}

	if (outers.len() == 0) return;

	sz[] hole_owner = alloc::new_array(tmem, sz, holes.len());
	foreach (&o : hole_owner) *o = -1;

	for (sz hi = 0; hi < holes.len(); hi++)
	{
		TopoCapLoop hole = loops[holes[hi]];
		// Midpoint of first edge stays strictly inside the enclosing outer loop even at a shared pinch vertex.
		Vec2d sample = (hole.pts[0].p + hole.pts[1].p) * 0.5;
		sz best_outer = -1;
		int best_tier = -1;
		double best_area = 0.0;

		for (sz oi = 0; oi < outers.len(); oi++)
		{
			TopoCapLoop outer = loops[outers[oi]];
			if (outer.area2 <= -hole.area2) continue;
			if (!topo_point_in_ring_2d(sample, outer.pts)) continue;
			int tier = 0;
			if (vert_comp.len > 0 && outer.comp == hole.comp)
			{
				tier = 2;
			}
			else if ((sz)outer.comp < comp_bounds.len && (sz)hole.comp < comp_bounds.len
				&& aabb3d_encloses(comp_bounds[outer.comp], comp_bounds[hole.comp], 1e-5))
			{
				tier = 1;
			}
			if (best_outer < 0 || tier > best_tier || (tier == best_tier && outer.area2 < best_area))
			{
				best_outer = oi;
				best_tier = tier;
				best_area = outer.area2;
			}
		}
		hole_owner[hi] = best_outer;
	}

	List {TopoIndexedPt2[]} region_holes;
	region_holes.tinit(holes.len() + 1);
	List {uint[3]} cap_tris;
	cap_tris.tinit(cap_edge_count * 2 + 16);

	bool write_uv = out.uvs.len() == out.face_verts.len() && out.uvs.len() > 0;
	for (sz oi = 0; oi < outers.len(); oi++)
	{
		TopoCapLoop outer = loops[outers[oi]];
		region_holes.clear();
		for (sz hi = 0; hi < holes.len(); hi++)
		{
			if (hole_owner[hi] == oi)
			{
				region_holes.push(loops[holes[hi]].pts);
			}
		}

		cap_tris.clear();
		topo_triangulate_region(&cap_tris, outer.pts, region_holes.array_view());
		foreach (tri : cap_tris)
		{
			add_styled_face(out, tri[..], outer.style);
			if (write_uv)
			{
				for (sz k = 0; k < 3; k++)
				{
					Vec2d pt = pts_2d[tri[k]];
					out.uvs.push({ (float)pt.x, (float)pt.y });
				}
			}
		}
	}
}

// Find all cut-plane boundary edges of `out`, chain closed 2D loops, bridge holes, and add cap triangles.
// Must be called inside an active `@pool()`.
fn void topo_cap_cut_plane(
	PolyMesh* out,
	Vec3d cut_n,
	double cut_d,
	uint[] vert_comp = {},
	Aabb3d[] comp_bounds = {}) @local
{
	sz vert_count = out.verts.len();
	if (out.faces.len() == 0 || vert_count == 0) return;

	bool[] on_plane = alloc::new_array(tmem, bool, vert_count);
	List {TopoCapEdge} cap_edges;
	cap_edges.tinit(out.face_verts.len() / 2 + 16);
	collect_cut_plane_edges(out, cut_n, cut_d, on_plane, &cap_edges);
	if (cap_edges.len() < 3) return;

	Vec3d basis_u;
	Vec3d basis_v;
	kmath::orthonormal_basis_d(cut_n, &basis_u, &basis_v);

	Vec2d[] pts_2d = alloc::new_array(tmem, Vec2d, vert_count);
	for (sz vi = 0; vi < vert_count; vi++)
	{
		if (on_plane[vi])
		{
			Vec3d p = out.verts[vi];
			pts_2d[vi] = { p.dot(basis_u), p.dot(basis_v) };
		}
	}

	List {TopoCapLoop} loops;
	loops.tinit(16);
	chain_cap_loops(vert_count, cap_edges.array_view(), pts_2d, &loops, vert_comp);
	if (loops.len() == 0) return;

	triangulate_cap_loops(out, loops.array_view(), pts_2d, cap_edges.len(), vert_comp, comp_bounds);
}

<*
 Slice `m` with a plane `dot(p, n) == plane_offset`, keeping one half-space and optionally capping the cut.

 When `clear_inner` is false, keeps `dot(p, n) <= plane_offset` (removes the `+n` side).
 When `clear_inner` is true, keeps `dot(p, n) >= plane_offset` (removes the `-n` side).
 With `cap` enabled, extracts cut-plane boundary loops, pairs nested holes with their enclosing
 outer loops, and ear-clips outward-facing cap triangles so closed solids remain watertight.

 @param [&in] m : "Source mesh"
 @param plane_normal : "Non-zero plane normal vector (normalized internally)"
 @param plane_offset : "Signed offset along the normalized plane normal in meters"
 @param clear_inner : "False to keep `dot(p, n) <= plane_offset`, true to keep `dot(p, n) >= plane_offset`"
 @param cap : "True to close cut-plane boundary loops with outward-facing triangles"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned bisected mesh preserving materials, shading settings, and pivot"
 @return? INVALID_TOPO_ARGS
*>
fn PolyMesh? op_bisect(
	PolyMesh* m,
	Vec3d plane_normal,
	double plane_offset = 0.0,
	bool clear_inner = false,
	bool cap = true,
	Allocator allocator = mem) => @pool()
{
	if (!kmath::is_finite_vec3d(plane_normal) || !math::is_finite(plane_offset))
	{
		return INVALID_TOPO_ARGS~;
	}
	double nlen_sq = plane_normal.dot(plane_normal);
	if (nlen_sq <= 1e-24) return INVALID_TOPO_ARGS~;

	if (m.faces.len() == 0 || m.verts.len() == 0)
	{
		return m.clone(allocator);
	}

	Vec3d n = plane_normal / math::sqrt(nlen_sq);
	// Canonical form: keep `dot(p, cut_n) <= cut_d`, cap faces point toward `+cut_n`.
	Vec3d cut_n = clear_inner ? -n : n;
	double cut_d = clear_inner ? -plane_offset : plane_offset;

	sz vert_count = m.verts.len();
	sz face_count = m.faces.len();

	double[] sd = alloc::new_array(tmem, double, vert_count);
	ichar[] side = alloc::new_array(tmem, ichar, vert_count);
	bool has_in = false;
	bool has_out = false;

	for (sz vi = 0; vi < vert_count; vi++)
	{
		double d = m.verts[vi].dot(cut_n) - cut_d;
		sd[vi] = d;
		if (d < -TOPO_PLANE_EPS)
		{
			side[vi] = -1;
			has_in = true;
		}
		else if (d > TOPO_PLANE_EPS)
		{
			side[vi] = 1;
			has_out = true;
		}
		else
		{
			side[vi] = 0;
		}
	}

	if (!has_out) return m.clone(allocator);

	PolyMesh out;
	out.init_like(m, allocator);
	if (!has_in)
	{
		out.uvs_auto = false;
		return out;
	}

	// Track vertex-connected input components so welding never merges touching/overlapping sub-solids before capping.
	uint[] uf_parent = alloc::new_array(tmem, uint, vert_count);
	for (sz vi = 0; vi < vert_count; vi++) uf_parent[vi] = (uint)vi;
	for (sz fi = 0; fi < face_count; fi++)
	{
		uint[] loop = m.face_indices(fi);
		for (sz k = 1; k < loop.len; k++)
		{
			uf_union(uf_parent, loop[0], loop[k]);
		}
	}
	int[] root_to_comp = alloc::new_array(tmem, int, vert_count);
	foreach (&slot : root_to_comp) *slot = -1;
	uint[] in_vert_comp = alloc::new_array(tmem, uint, vert_count);
	uint comp_count = 0;
	for (sz vi = 0; vi < vert_count; vi++)
	{
		uint root = uf_find(uf_parent, (uint)vi);
		int cid = root_to_comp[root];
		if (cid < 0)
		{
			cid = (int)comp_count++;
			root_to_comp[root] = cid;
		}
		in_vert_comp[vi] = (uint)cid;
	}
	Aabb3d[] comp_bounds = {};
	List {uint} out_vert_comp;
	if (comp_count > 1)
	{
		comp_bounds = alloc::new_array(tmem, Aabb3d, (sz)comp_count);
		for (sz vi = 0; vi < vert_count; vi++)
		{
			comp_bounds[in_vert_comp[vi]].expand(m.verts[vi]);
		}
		out_vert_comp.tinit(vert_count);
	}

	int[] orig_map = alloc::new_array(tmem, int, vert_count);
	foreach (&slot : orig_map) *slot = -1;

	HashMap {ulong, uint} cut_cache;
	cut_cache.tinit(m.face_verts.len() + 16);

	bool has_uv = m.uvs.len() == m.face_verts.len() && m.uvs.len() > 0;
	out.verts.reserve(vert_count);
	out.faces.reserve(face_count);
	out.face_verts.reserve(m.face_verts.len());
	if (has_uv) out.uvs.reserve(m.uvs.len());

	List {uint} clipped;
	clipped.tinit(32);
	List {Vec2f} clipped_uv;
	clipped_uv.tinit(32);

	for (sz fi = 0; fi < face_count; fi++)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len < 3) continue;
		sz f_start = m.faces[fi].start;

		bool f_in = false;
		bool f_out = false;
		foreach (vi : loop)
		{
			if (side[vi] < 0) f_in = true;
			if (side[vi] > 0) f_out = true;
		}

		// Coplanar faces on the cut plane survive only when aligned with the kept side's outward normal.
		if (!f_in && !f_out)
		{
			if (m.face_normal(fi).dot(cut_n) <= 0.0) continue;
		}
		else if (!f_in)
		{
			continue;
		}

		clipped.clear();
		clipped_uv.clear();
		sz k = loop.len;
		for (sz i = 0; i < k; i++)
		{
			sz next_i = (i + 1) % k;
			uint cur = loop[i];
			uint nxt = loop[next_i];
			ichar s_cur = side[cur];
			ichar s_nxt = side[nxt];

			if (s_cur <= 0)
			{
				int mapped = orig_map[cur];
				if (mapped < 0)
				{
					Vec3d p = m.verts[(sz)cur];
					if (s_cur == 0) p -= cut_n * sd[cur];
					mapped = (int)out.add_vert(p);
					if (comp_count > 1) out_vert_comp.push(in_vert_comp[cur]);
					orig_map[cur] = mapped;
				}
				uint vid = (uint)mapped;
				if (clipped.len() == 0 || clipped[^1] != vid)
				{
					clipped.push(vid);
					if (has_uv) clipped_uv.push(m.uvs[f_start + i]);
				}
			}

			if ((s_cur < 0 && s_nxt > 0) || (s_cur > 0 && s_nxt < 0))
			{
				uint cid = topo_get_cut_vert(
					m,
					&out,
					sd,
					&cut_cache,
					cur,
					nxt,
					cut_n,
					cut_d,
					in_vert_comp[cur],
					comp_count > 1 ? &out_vert_comp : null
				);
				if (clipped.len() == 0 || clipped[^1] != cid)
				{
					clipped.push(cid);
					if (has_uv)
					{
						uint lo = cur < nxt ? cur : nxt;
						uint hi = cur < nxt ? nxt : cur;
						double denom = sd[lo] - sd[hi];
						double t_lo = math::abs(denom) > 1e-24 ? math::clamp(sd[lo] / denom, 0.0, 1.0) : 0.5;
						float t = (float)(cur == lo ? t_lo : 1.0 - t_lo);
						Vec2f uv0 = m.uvs[f_start + i];
						Vec2f uv1 = m.uvs[f_start + next_i];
						clipped_uv.push(uv0 + (uv1 - uv0) * t);
					}
				}
			}
		}

		while (clipped.len() > 1 && clipped[^1] == clipped[0])
		{
			(void)clipped.pop();
			if (has_uv) (void)clipped_uv.pop();
		}
		if (clipped.len() >= 3)
		{
			add_styled_face(&out, clipped.array_view(), face_style_of(m.faces[fi]));
			if (has_uv) out.uvs.push_all(clipped_uv.array_view());
		}
	}

	if (comp_count <= 1)
	{
		out.weld_vertices(TOPO_WELD_EPS);
	}
	else
	{
		out.weld_vertices_in_components(out_vert_comp.array_view(), &out_vert_comp, TOPO_WELD_EPS);
	}

	if (cap)
	{
		topo_cap_cut_plane(&out, cut_n, cut_d, comp_count > 1 ? out_vert_comp.array_view() : {}, comp_bounds);
	}

	if (out.is_empty())
	{
		out.uvs.clear();
		out.uvs_auto = false;
	}
	else if (m.has_uvs() && !out.has_uvs())
	{
		out.fill_default_box_uvs(1.0);
	}

	return out;
}
