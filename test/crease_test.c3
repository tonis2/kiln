module kiln_crease_test_helpers;

import std::collections::list;
import std::collections::set;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

<*
 Set every edge referenced by a face of `m` to `weight`.
 @param [&inout] m : "Target mesh"
 @param weight : "Crease weight in `[0, 1]`"
*>
fn void set_all_face_edges(PolyMesh* m, double weight)
{
	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		uint[] loop = m.face_indices(fi);
		for (sz k = 0; k < loop.len; k++)
		{
			m.set_edge_crease(loop[k], loop[(k + 1) % loop.len], weight);
		}
	}
}

<*
 Assert that `m` stores exactly `expected_count` nonzero crease entries, all equal to
 `expected_weight`, and that every stored entry lies on an edge of `m`.
 @param [&in] m : "Mesh to inspect"
 @param expected_weight : "Expected weight for every stored entry"
 @param expected_count : "Expected number of stored entries"
*>
fn void assert_mesh_edge_creases(PolyMesh* m, double expected_weight, sz expected_count) => @pool()
{
	test::eq(m.edge_crease_count(), expected_count);
	HashSet {ulong} seen;
	seen.tinit(expected_count * 2 + 4);
	sz marked = 0;
	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		uint[] loop = m.face_indices(fi);
		for (sz k = 0; k < loop.len; k++)
		{
			uint a = loop[k];
			uint b = loop[(k + 1) % loop.len];
			uint lo = a < b ? a : b;
			uint hi = a < b ? b : a;
			ulong key = ((ulong)lo << 32) | (ulong)hi;
			if (!seen.add(key)) continue;
			double w = m.edge_crease(a, b);
			if (w <= 0.0) continue;
			test::eq_approx(w, expected_weight, delta: 1e-12);
			marked++;
		}
	}
	test::eq(marked, expected_count);
}

<*
 Assert closed genus-0 quad topology and positive finite geometry.
 @param [&in] m : "Mesh to inspect"
 @param expected_faces : "Expected face count"
 @param expected_verts : "Expected vertex count"
*>
fn void assert_closed_quads(PolyMesh* m, sz expected_faces, sz expected_verts)
{
	MeshInvariants inv = mesh::check_invariants(m);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.genus, 0);
	test::eq(inv.faces, expected_faces);
	test::eq(inv.verts, expected_verts);
	test::eq(inv.non_manifold_edges, (sz)0);
	test::eq(inv.nan_verts, (sz)0);
	test::eq(inv.degenerate_faces, (sz)0);
	foreach (f : m.faces) test::eq(f.count, (sz)4);
}

fn ulong helper_edge_key(uint a, uint b) @inline
{
	uint lo = a < b ? a : b;
	uint hi = a < b ? b : a;
	return ((ulong)lo << 32) | (ulong)hi;
}

fn bool vec3f_in_list(List {Vec3f}* list, Vec3f v, float eps)
{
	foreach (item : *list)
	{
		Vec3f d = item - v;
		if (d.dot(d) <= eps * eps) return true;
	}
	return false;
}

fn void collect_normals_near_pos(TriMesh* tm, Vec3f pos, float eps, List {Vec3f}* out)
{
	out.clear();
	for (sz i = 0; i < tm.positions.len(); i++)
	{
		Vec3f d = tm.positions[i] - pos;
		if (d.dot(d) <= eps * eps)
		{
			Vec3f n = tm.normals[i];
			if (!vec3f_in_list(out, n, 1e-4f)) out.push(n);
		}
	}
}

fn void assert_creased_edges_all_match(PolyMesh* m, double expected_w, sz expected_count)
{
	assert_mesh_edge_creases(m, expected_w, expected_count);
}

module kiln_crease_test @test;

import std::collections::list;
import std::collections::set;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;
import kiln_crease_test_helpers;

fn void test_edge_crease_api_clone_and_clear()
{
	PolyMesh m = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer m.free();

	test::eq(m.edge_crease_count(), (sz)0);
	test::eq_approx(m.edge_crease(0, 1), 0.0, delta: 1e-15);

	PolyMesh plain = m.clone(mem);
	defer plain.free();
	test::eq(plain.edge_crease_count(), (sz)0);
	test::eq(plain.verts.len(), m.verts.len());
	test::eq(plain.faces.len(), m.faces.len());

	m.set_edge_crease(0, 1, 0.25);
	test::eq(m.edge_crease_count(), (sz)1);
	test::eq_approx(m.edge_crease(0, 1), 0.25, delta: 1e-15);
	test::eq_approx(m.edge_crease(1, 0), 0.25, delta: 1e-15);

	// Undirected key updates replace the entry rather than duplicating it.
	m.set_edge_crease(1, 0, 0.75);
	test::eq(m.edge_crease_count(), (sz)1);
	test::eq_approx(m.edge_crease(0, 1), 0.75, delta: 1e-15);

	// Finite out-of-range weights clamp; NaN clears.
	m.set_edge_crease(0, 2, 2.5);
	test::eq(m.edge_crease_count(), (sz)2);
	test::eq_approx(m.edge_crease(2, 0), 1.0, delta: 1e-15);
	m.set_edge_crease(0, 2, -3.0);
	test::eq(m.edge_crease_count(), (sz)1);
	test::eq_approx(m.edge_crease(0, 2), 0.0, delta: 1e-15);
	m.set_edge_crease(0, 3, 0.5);
	m.set_edge_crease(0, 3, double::nan);
	test::eq_approx(m.edge_crease(0, 3), 0.0, delta: 1e-15);

	// Invalid or degenerate endpoints are ignored.
	m.set_edge_crease(0, 0, 0.5);
	m.set_edge_crease(100, 101, 0.5);
	m.set_edge_crease(uint::max, 0, 0.5);
	test::eq(m.edge_crease_count(), (sz)1);
	test::eq_approx(m.edge_crease(100, 101), 0.0, delta: 1e-15);
	test::eq_approx(m.edge_crease(0, 0), 0.0, delta: 1e-15);

	PolyMesh copy = m.clone(mem);
	defer copy.free();
	test::eq(copy.edge_crease_count(), (sz)1);
	test::eq_approx(copy.edge_crease(0, 1), 0.75, delta: 1e-15);

	m.set_edge_crease(0, 1, 0.1);
	test::eq_approx(copy.edge_crease(0, 1), 0.75, delta: 1e-15);
	test::eq_approx(m.edge_crease(0, 1), 0.1, delta: 1e-15);

	// Weight zero removes the entry, and clear resets the whole table.
	m.set_edge_crease(0, 1, 0.0);
	test::eq(m.edge_crease_count(), (sz)0);
	m.set_edge_crease(0, 1, 0.4);
	m.clear_edge_creases();
	test::eq(m.edge_crease_count(), (sz)0);
	test::eq_approx(m.edge_crease(0, 1), 0.0, delta: 1e-15);

	// Mesh clear drops topology-bound crease data as well.
	m.set_edge_crease(0, 1, 0.4);
	m.clear();
	test::eq(m.edge_crease_count(), (sz)0);
}

fn void test_polymesh_append_and_weld_remap_creases()
{
	PolyMesh a = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer a.free();
	PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer b.free();

	a.set_edge_crease(0, 1, 0.3);
	b.set_edge_crease(0, 1, 0.8);
	b.set_edge_crease(1, 2, 0.6);
	a.append(&b);

	test::eq(a.edge_crease_count(), (sz)3);
	test::eq_approx(a.edge_crease(0, 1), 0.3, delta: 1e-15);
	test::eq_approx(a.edge_crease(8, 9), 0.8, delta: 1e-15);
	test::eq_approx(a.edge_crease(9, 10), 0.6, delta: 1e-15);

	// Weld remaps old endpoint indices onto the welded vertex table.
	PolyMesh w;
	w.init(mem);
	defer w.free();
	uint v0 = w.add_vert({ 0.0, 0.0, 0.0 });
	uint v1 = w.add_vert({ 1.0, 0.0, 0.0 });
	uint v2 = w.add_vert({ 1.0, 1.0, 0.0 });
	uint v3 = w.add_vert({ 0.0, 1.0, 0.0 });
	uint duplicate = w.add_vert({ 0.0, 0.0, 0.0 });
	w.add_face({ v0, v1, v2, v3 });
	w.set_edge_crease(v1, duplicate, 0.7);
	w.set_edge_crease(v1, v2, 0.4);
	w.weld_vertices();
	test::eq(w.edge_crease_count(), (sz)2);
	test::eq_approx(w.edge_crease(0, 1), 0.7, delta: 1e-15);
	test::eq_approx(w.edge_crease(1, 2), 0.4, delta: 1e-15);
}

fn void test_weighted_subsurf_cube_roundness_blend()
{
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer cube.free();

	PolyMesh smooth_ref = mesh::op_subsurf(&cube, levels: 2, crease: false)!!;
	defer smooth_ref.free();
	PolyMesh sharp_ref = mesh::op_subsurf(&cube, levels: 2, crease: true, crease_angle_deg: 45.0)!!;
	defer sharp_ref.free();

	MeshInvariants inv_smooth = mesh::check_invariants(&smooth_ref);
	MeshInvariants inv_sharp = mesh::check_invariants(&sharp_ref);
	test::eq_approx(inv_sharp.volume, 1.0, delta: 1e-9);
	test::eq_approx(inv_sharp.surface_area, 6.0, delta: 1e-9);
	test::gt(inv_sharp.volume, inv_smooth.volume);
	kiln_crease_test_helpers::assert_mesh_edge_creases(&smooth_ref, 0.0, 0);
	kiln_crease_test_helpers::assert_mesh_edge_creases(&sharp_ref, 1.0, 48);

	double[5] weights = { 0.0, 0.25, 0.5, 0.75, 1.0 };
	double[5] extents;
	double[5] volumes;

	for (sz wi = 0; wi < weights.len; wi++)
	{
		double w = weights[wi];
		PolyMesh cage = cube.clone(mem);
		kiln_crease_test_helpers::set_all_face_edges(&cage, w);
		test::eq(cage.edge_crease_count(), w > 0.0 ? (sz)12 : (sz)0);

		PolyMesh sub = mesh::op_subsurf(&cage, levels: 2, crease: false)!!;
		cage.free();

		kiln_crease_test_helpers::assert_closed_quads(&sub, 96, 98);
		MeshInvariants inv = mesh::check_invariants(&sub);
		extents[wi] = inv.bounds.size().x;
		volumes[wi] = inv.volume;

		if (w <= 0.0)
		{
			kiln_crease_test_helpers::assert_mesh_edge_creases(&sub, 0.0, 0);
		}
		else
		{
			// 12 source edges -> 24 level-1 children -> 48 level-2 children.
			kiln_crease_test_helpers::assert_mesh_edge_creases(&sub, w, 48);
		}
		sub.free();
	}

	// Weight 0 equals smooth Catmull-Clark; weight 1 equals dihedral auto-crease.
	test::eq_approx(extents[0], inv_smooth.bounds.size().x, delta: 1e-12);
	test::eq_approx(volumes[0], inv_smooth.volume, delta: 1e-12);
	test::eq_approx(extents[4], inv_sharp.bounds.size().x, delta: 1e-12);
	test::eq_approx(volumes[4], inv_sharp.volume, delta: 1e-12);

	// Partial weights sit strictly between the smooth and crisp shapes.
	test::gt(extents[1], extents[0]);
	test::gt(extents[2], extents[1]);
	test::gt(extents[3], extents[2]);
	test::gt(extents[4], extents[3]);
	test::gt(volumes[1], volumes[0]);
	test::gt(volumes[2], volumes[1]);
	test::gt(volumes[3], volumes[2]);
	test::gt(volumes[4], volumes[3]);
	test::gt(extents[2], extents[0]);
	test::lt(extents[2], extents[4]);
}

fn void test_weighted_subsurf_multilevel_propagation()
{
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer cube.free();
	kiln_crease_test_helpers::set_all_face_edges(&cube, 0.6);

	PolyMesh l1 = mesh::op_subsurf(&cube, levels: 1, crease: false)!!;
	defer l1.free();
	kiln_crease_test_helpers::assert_closed_quads(&l1, 24, 26);
	kiln_crease_test_helpers::assert_mesh_edge_creases(&l1, 0.6, 24);

	PolyMesh chained = mesh::op_subsurf(&l1, levels: 1, crease: false)!!;
	defer chained.free();
	kiln_crease_test_helpers::assert_closed_quads(&chained, 96, 98);
	kiln_crease_test_helpers::assert_mesh_edge_creases(&chained, 0.6, 48);

	PolyMesh direct = mesh::op_subsurf(&cube, levels: 2, crease: false)!!;
	defer direct.free();
	kiln_crease_test_helpers::assert_closed_quads(&direct, 96, 98);
	kiln_crease_test_helpers::assert_mesh_edge_creases(&direct, 0.6, 48);

	// Stored child weights make level-by-level subdivision match one multi-level call.
	test::eq(chained.verts.len(), direct.verts.len());
	for (sz i = 0; i < direct.verts.len(); i++)
	{
		Vec3d a = chained.verts[i];
		Vec3d b = direct.verts[i];
		test::eq_approx(a.x, b.x, delta: 1e-12);
		test::eq_approx(a.y, b.y, delta: 1e-12);
		test::eq_approx(a.z, b.z, delta: 1e-12);
	}
}

fn void test_weighted_subsurf_preserves_metadata_uvs_and_regions()
{
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer cube.free();

	String[6] tags = { "neg_x", "pos_x", "neg_y", "pos_y", "neg_z", "pos_z" };
	for (sz i = 0; i < cube.faces.len(); i++)
	{
		cube.faces[i].material = (MatId)(i + 1);
		cube.faces[i].region_id = cube.intern_region(tags[i]);
	}
	cube.smooth_shading = false;
	cube.smooth_angle_deg = 27.5f;
	cube.pivot = { 0.1, -0.2, 0.3 };
	cube.uvs.clear();
	cube.uvs_auto = false;
	for (sz i = 0; i < cube.face_verts.len(); i++)
	{
		cube.uvs.push({ (float)(i % 4) * 0.25f, (float)(i / 4) * 0.1f });
	}
	kiln_crease_test_helpers::set_all_face_edges(&cube, 0.5);

	PolyMesh sub = mesh::op_subsurf(&cube, levels: 2, crease: false)!!;
	defer sub.free();
	kiln_crease_test_helpers::assert_closed_quads(&sub, 96, 98);
	kiln_crease_test_helpers::assert_mesh_edge_creases(&sub, 0.5, 48);

	test::eq(sub.smooth_shading, false);
	test::eq_approx(sub.smooth_angle_deg, 27.5f, delta: 1e-6);
	test::eq_approx(sub.pivot.x, 0.1, delta: 1e-12);
	test::eq_approx(sub.pivot.y, -0.2, delta: 1e-12);
	test::eq_approx(sub.pivot.z, 0.3, delta: 1e-12);
	test::eq(sub.uvs.len(), sub.face_verts.len());
	test::eq(sub.region_names.len(), (sz)6);

	sz[7] mat_counts;
	sz[7] region_counts;
	foreach (f : sub.faces)
	{
		sz mat = (sz)f.material;
		sz rid = (sz)f.region_id;
		test::gt(mat, (sz)0);
		test::le(mat, (sz)6);
		test::eq(rid, mat);
		test::eq(sub.region_name(f.region_id), tags[mat - 1]);
		mat_counts[mat]++;
		region_counts[rid]++;
	}
	for (sz i = 1; i <= 6; i++)
	{
		test::eq(mat_counts[i], (sz)16);
		test::eq(region_counts[i], (sz)16);
	}
}

fn void test_weighted_subsurf_invalid_and_no_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;

		// Invalid endpoints and degenerate weights do not add entries.
		cube.set_edge_crease(0, 0, 0.5);
		cube.set_edge_crease(32, 33, 0.5);
		cube.set_edge_crease(0, 1, -2.0);
		cube.set_edge_crease(0, 1, double::nan);
		test::eq(cube.edge_crease_count(), (sz)0);
		test::eq_approx(cube.edge_crease(32, 33), 0.0, delta: 1e-15);

		// Clamp high/infinite weights and overwrite cleanly.
		cube.set_edge_crease(0, 1, 3.0);
		test::eq_approx(cube.edge_crease(0, 1), 1.0, delta: 1e-15);
		cube.set_edge_crease(0, 1, double::inf);
		test::eq_approx(cube.edge_crease(0, 1), 1.0, delta: 1e-15);
		cube.set_edge_crease(0, 1, 0.35);
		test::eq(cube.edge_crease_count(), (sz)1);

		PolyMesh copy = cube.clone(&tracker);
		test::eq(copy.edge_crease_count(), (sz)1);
		test::eq_approx(copy.edge_crease(0, 1), 0.35, delta: 1e-15);

		kiln_crease_test_helpers::set_all_face_edges(&cube, 0.4);
		PolyMesh sub = mesh::op_subsurf(&cube, levels: 2, crease: false, allocator: &tracker)!!;
		test::eq(sub.faces.len(), (sz)96);
		kiln_crease_test_helpers::assert_mesh_edge_creases(&sub, 0.4, 48);

		test::@error(mesh::op_subsurf(&cube, levels: 0, allocator: &tracker), mesh::INVALID_SUBSURF_ARGS);

		PolyMesh plane = mesh::prim_plane(2.0, 2.0, 2, 2, allocator: &tracker)!!;
		PolyMesh plane_sub = mesh::op_subsurf(&plane, levels: 1, allocator: &tracker)!!;
		// Boundary sharpness is implicit and must not pollute explicit crease storage.
		test::eq(plane_sub.edge_crease_count(), (sz)0);

		plane_sub.free();
		plane.free();
		sub.free();
		copy.free();
		cube.free();
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_crease_splits_triangulated_normals_cube_and_cylinder()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		// 1. Smooth cube (120 deg threshold): uncreased and weight < 0.5 stay smooth; weight >= 0.5 splits normals.
		PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		defer cube.free();
		cube.uvs.clear();
		cube.uvs_auto = false;
		cube.set_smooth(120.0f);

		TriMesh smooth_tri = cube.triangulate(&tracker);
		test::eq(smooth_tri.positions.len(), (sz)8);
		smooth_tri.free();

		List {UndirectedEdge} top_rim = mesh::select_face_boundary_edges(&cube, { .kind = TOP }, &tracker);
		defer top_rim.free();
		test::eq(top_rim.len(), (sz)4);

		foreach (e : top_rim) cube.set_edge_crease(e.a, e.b, 0.25);
		TriMesh sub_thresh_tri = cube.triangulate(&tracker);
		test::eq(sub_thresh_tri.positions.len(), (sz)8);
		sub_thresh_tri.free();

		foreach (e : top_rim) cube.set_edge_crease(e.a, e.b, 0.8);
		TriMesh split_tri = cube.triangulate(&tracker);
		defer split_tri.free();
		// 4 split top-face verts + 4 top-side verts + 4 smooth bottom verts = 12.
		test::eq(split_tri.positions.len(), (sz)12);

		List {Vec3f} corner_norms;
		corner_norms.init(&tracker, 8);
		defer corner_norms.free();
		kiln_crease_test_helpers::collect_normals_near_pos(&split_tri, { 0.5f, 0.5f, 0.5f }, 1e-4f, &corner_norms);
		test::eq(corner_norms.len(), (sz)2);
		test::eq(kiln_crease_test_helpers::vec3f_in_list(&corner_norms, { 0.0f, 1.0f, 0.0f }, 1e-4f), true);
		float inv_sqrt2 = (float)(1.0 / math::sqrt(2.0));
		test::eq(kiln_crease_test_helpers::vec3f_in_list(&corner_norms, { inv_sqrt2, 0.0f, inv_sqrt2 }, 1e-4f), true);

		// Bottom corners remain smoothly averaged across all 3 incident faces.
		kiln_crease_test_helpers::collect_normals_near_pos(&split_tri, { 0.5f, -0.5f, 0.5f }, 1e-4f, &corner_norms);
		test::eq(corner_norms.len(), (sz)1);
		float inv_sqrt3 = (float)(1.0 / math::sqrt(3.0));
		test::eq(kiln_crease_test_helpers::vec3f_in_list(&corner_norms, { inv_sqrt3, -inv_sqrt3, inv_sqrt3 }, 1e-4f), true);

		// 2. Smooth 16-sided cylinder: creasing one vertical seam at exact threshold 0.5 splits that seam
		//    while uncreased side edges stay smoothly welded.
		PolyMesh cyl = mesh::prim_cyl(0.5, 1.0, 16, Y, &tracker)!!;
		defer cyl.free();
		mesh::op_set_faces_smooth(&cyl, { .kind = SIDES }, 60.0f);
		mesh::op_set_faces_flat(&cyl, { .kind = TOP });
		mesh::op_set_faces_flat(&cyl, { .kind = BOTTOM });

		List {UndirectedEdge} cyl_edges = mesh::select_edges(&cyl, { .kind = VERTICAL }, &tracker);
		defer cyl_edges.free();
		UndirectedEdge seam_e = cyl_edges[0];
		double best_x = -double::max;
		foreach (e : cyl_edges)
		{
			double mx = 0.5 * (cyl.verts[e.a].x + cyl.verts[e.b].x);
			if (mx > best_x)
			{
				best_x = mx;
				seam_e = e;
			}
		}
		cyl.set_edge_crease(seam_e.a, seam_e.b, (double)mesh::CREASE_SHARP_NORMAL_THRESHOLD);

		TriMesh cyl_tri = cyl.triangulate(&tracker);
		defer cyl_tri.free();
		Vec3f seam_top_pos = kmath::vec3d_to_f(cyl.verts[seam_e.a]);
		if (cyl.verts[seam_e.b].y > cyl.verts[seam_e.a].y) seam_top_pos = kmath::vec3d_to_f(cyl.verts[seam_e.b]);
		kiln_crease_test_helpers::collect_normals_near_pos(&cyl_tri, seam_top_pos, 1e-4f, &corner_norms);
		// Flat top cap (+Y) + 2 distinct side normals across the creased vertical seam = 3 normals.
		test::eq(corner_norms.len(), (sz)3);

		// Opposite uncreased vertical edge keeps 1 smooth side normal (+ 1 flat top cap = 2).
		Vec3f smooth_top_pos = { -seam_top_pos.x, seam_top_pos.y, -seam_top_pos.z };
		kiln_crease_test_helpers::collect_normals_near_pos(&cyl_tri, smooth_top_pos, 1e-4f, &corner_norms);
		test::eq(corner_norms.len(), (sz)2);

		// 3. 2-ring flared cylinder with middle horizontal ring creased: no diagonal normal bleed across ring.
		PolyMesh cut_cyl = mesh::op_loop_cut(&cyl, { 0.0, 0.0, 0.5 }, { 0.0, 1.0, 0.0 }, 1, 0.0, false, false, { .kind = ALL }, &tracker)!!;
		defer cut_cyl.free();
		cut_cyl.clear_edge_creases();
		// Taper top vertices slightly inward and shift middle ring outward to make upper vs lower slopes distinct.
		for (sz vi = 0; vi < cut_cyl.verts.len(); vi++)
		{
			Vec3d p = cut_cyl.verts[vi];
			if (math::abs(p.y) < 1e-6)
			{
				cut_cyl.verts[vi] = { p.x * 1.25, p.y, p.z * 1.25 };
			}
		}
		List {UndirectedEdge} all_cut_edges = mesh::extract_edges(&cut_cyl, &tracker);
		defer all_cut_edges.free();
		foreach (e : all_cut_edges)
		{
			if (math::abs(cut_cyl.verts[e.a].y) < 1e-6 && math::abs(cut_cyl.verts[e.b].y) < 1e-6)
			{
				cut_cyl.set_edge_crease(e.a, e.b, 0.75);
			}
		}
		TriMesh ring_tri = cut_cyl.triangulate(&tracker);
		defer ring_tri.free();
		// Pick a vertex on the middle ring y=0: upper ring slopes inward (n.y > 0) and lower slopes outward (n.y < 0).
		Vec3f mid_pos = {};
		for (sz vi = 0; vi < cut_cyl.verts.len(); vi++)
		{
			if (math::abs(cut_cyl.verts[vi].y) < 1e-6)
			{
				mid_pos = kmath::vec3d_to_f(cut_cyl.verts[vi]);
				break;
			}
		}
		kiln_crease_test_helpers::collect_normals_near_pos(&ring_tri, mid_pos, 1e-4f, &corner_norms);
		test::eq(corner_norms.len(), (sz)2);
		test::gt(math::abs(corner_norms[0].y - corner_norms[1].y), 0.3f);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_creases_survive_character_pipeline_ops()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		defer box.free();
		mesh::op_set_faces_tag(&box, { .kind = TOP }, "top_cap");
		mesh::op_set_faces_tag(&box, { .kind = FRONT }, "front_panel");

		List {UndirectedEdge} top_edges = mesh::select_face_boundary_edges(&box, { .kind = TOP }, &tracker);
		defer top_edges.free();
		test::eq(top_edges.len(), (sz)4);
		foreach (e : top_edges) box.set_edge_crease(e.a, e.b, 0.8);
		test::eq(box.edge_crease_count(), (sz)4);

		// 1. op_loop_cut: unsplit creases survive and split creased edges propagate onto all child sub-edges.
		PolyMesh cut_y = mesh::op_loop_cut(&box, { 0.5, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, 1, 0.0, false, false, { .kind = ALL }, &tracker)!!;
		defer cut_y.free();
		kiln_crease_test_helpers::assert_creased_edges_all_match(&cut_y, 0.8, 4);

		PolyMesh cut_x = mesh::op_loop_cut(&box, { 0.0, 0.5, 0.0 }, { 1.0, 0.0, 0.0 }, 2, 0.0, false, false, { .kind = ALL }, &tracker)!!;
		defer cut_x.free();
		// 2 edges along X split into 3 sub-edges each (6) + 2 unsplit edges along Z (2) = 8 creased edges.
		kiln_crease_test_helpers::assert_creased_edges_all_match(&cut_x, 0.8, 8);

		// 2. op_shape_ring: preserves creases identically.
		PolyMesh shaped = mesh::op_shape_ring(
			&cut_y, { 0.0, 0.0, 0.0 }, { 1.2, 1.2 }, { 0.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 },
			0.6, 1, false, { .kind = ALL }, &tracker)!!;
		defer shaped.free();
		kiln_crease_test_helpers::assert_creased_edges_all_match(&shaped, 0.8, 4);

		// 3. op_extract (solid=false and solid=true): preserves source creases onto outer & inner shells.
		FaceSelector armor_sel = mesh::make_tag_selector("top_cap|front_panel")!!;
		PolyMesh open_shell = mesh::op_extract(&box, {
			.faces = armor_sel,
			.offset = 0.02,
			.thickness = 0.0,
			.border_smooth = 0,
			.flare = 0.0,
			.solid = false,
		}, &tracker)!!;
		defer open_shell.free();
		kiln_crease_test_helpers::assert_creased_edges_all_match(&open_shell, 0.8, 4);

		PolyMesh solid_shell = mesh::op_extract(&box, {
			.faces = armor_sel,
			.offset = 0.02,
			.thickness = 0.01,
			.border_smooth = 0,
			.flare = 0.0,
			.solid = true,
		}, &tracker)!!;
		defer solid_shell.free();
		kiln_crease_test_helpers::assert_creased_edges_all_match(&solid_shell, 0.8, 8);

		// 4. op_shrinkwrap_ex: preserves creases on both strength=0 and active projection + relax_iters.
		PolyMesh target = mesh::prim_sphere(0.8, 16, 12, &tracker)!!;
		defer target.free();
		PolyMesh wrapped0 = mesh::op_shrinkwrap_ex(&box, &target, {
			.offset = 0.0,
			.mode = NEAREST_SURFACE,
			.strength = 0.0,
			.faces = { .kind = ALL },
		}, &tracker)!!;
		defer wrapped0.free();
		kiln_crease_test_helpers::assert_creased_edges_all_match(&wrapped0, 0.8, 4);

		PolyMesh wrapped = mesh::op_shrinkwrap_ex(&box, &target, {
			.offset = 0.0,
			.mode = NEAREST_SURFACE,
			.strength = 0.75,
			.faces = { .kind = ALL },
			.relax_iters = 2,
		}, &tracker)!!;
		defer wrapped.free();
		kiln_crease_test_helpers::assert_creased_edges_all_match(&wrapped, 0.8, 4);

		// 5. Sculpt ops (brush subdivs=0 & subdivs=1, stroke, filter, displace_proj) preserve & subdivide creases.
		SculptBrushParams bp = mesh::default_sculpt_brush_params();
		bp.at = { 0.0, 0.5, 0.0 };
		bp.radius = 0.4;
		bp.amount = 0.05;
		bp.subdivs = 0;
		PolyMesh brushed0 = mesh::op_sculpt_brush(&box, bp, &tracker)!!;
		defer brushed0.free();
		kiln_crease_test_helpers::assert_creased_edges_all_match(&brushed0, 0.8, 4);

		bp.subdivs = 1;
		PolyMesh brushed1 = mesh::op_sculpt_brush(&box, bp, &tracker)!!;
		defer brushed1.free();
		kiln_crease_test_helpers::assert_creased_edges_all_match(&brushed1, 0.8, 8);

		PolyMesh stroked = brushed1.clone(&tracker);
		defer stroked.free();
		Vec3d[2] stroke_pts = { { -0.3, 0.5, 0.0 }, { 0.3, 0.5, 0.0 } };
		SculptStrokeParams sp = mesh::default_sculpt_stroke_params();
		sp.radius = 0.25;
		sp.amount = 0.02;
		mesh::op_sculpt_stroke(&stroked, stroke_pts[..], sp)!!;
		kiln_crease_test_helpers::assert_creased_edges_all_match(&stroked, 0.8, 8);

		PolyMesh filtered = brushed1.clone(&tracker);
		defer filtered.free();
		MeshFilterParams fp = mesh::default_mesh_filter_params();
		fp.kind = SMOOTH;
		fp.strength = 0.4;
		fp.iters = 2;
		mesh::op_mesh_filter(&filtered, fp)!!;
		kiln_crease_test_helpers::assert_creased_edges_all_match(&filtered, 0.8, 8);

		float[16] hgrid = {
			0.5f, 0.5f, 0.5f, 0.5f,
			0.5f, 0.8f, 0.8f, 0.5f,
			0.5f, 0.8f, 0.8f, 0.5f,
			0.5f, 0.5f, 0.5f, 0.5f,
		};
		DisplaceProjParams dp = mesh::default_displace_proj_params();
		dp.pos = { 0.0, 0.5, 0.0 };
		dp.dir = { 0.0, 1.0, 0.0 };
		dp.up = { 0.0, 0.0, -1.0 };
		dp.size = { 1.0, 1.0 };
		dp.depth = 0.05;
		dp.subdivs = 1;
		PolyMesh projected = mesh::op_displace_proj_grid(&box, hgrid[..], 4, 4, dp, &tracker)!!;
		defer projected.free();
		kiln_crease_test_helpers::assert_creased_edges_all_match(&projected, 0.8, 8);

		// 6. Deform ops (subdivs=0 and subdivs=1): preserve and subdivide creases.
		PolyMesh tapered0 = mesh::op_deform_taper(&box, Y, 0.6, 0, &tracker)!!;
		defer tapered0.free();
		kiln_crease_test_helpers::assert_creased_edges_all_match(&tapered0, 0.8, 4);

		PolyMesh twisted1 = mesh::op_deform_twist(&box, Y, 30.0, 1, &tracker)!!;
		defer twisted1.free();
		kiln_crease_test_helpers::assert_creased_edges_all_match(&twisted1, 0.8, 8);

		PolyMesh bent1 = mesh::op_deform_bend(&box, Y, X, 25.0, 1, &tracker)!!;
		defer bent1.free();
		kiln_crease_test_helpers::assert_creased_edges_all_match(&bent1, 0.8, 8);

		PolyMesh bulged0 = mesh::op_deform_bulge(&box, Y, 0.2, 0, &tracker)!!;
		defer bulged0.free();
		kiln_crease_test_helpers::assert_creased_edges_all_match(&bulged0, 0.8, 4);

		Vec3d[8] lat_corners = {
			{ -0.5, -0.5, -0.5 }, { 0.5, -0.5, -0.5 },
			{ -0.5,  0.5, -0.5 }, { 0.5,  0.5, -0.5 },
			{ -0.5, -0.5,  0.5 }, { 0.5, -0.5,  0.5 },
			{ -0.6,  0.6,  0.6 }, { 0.6,  0.6,  0.6 },
		};
		PolyMesh lattice1 = mesh::op_deform_lattice(&box, lat_corners, 1, &tracker)!!;
		defer lattice1.free();
		kiln_crease_test_helpers::assert_creased_edges_all_match(&lattice1, 0.8, 8);

		PolyMesh displaced1 = mesh::op_deform_displace(&box, 0.02, 2.0, 2, 42, 1, &tracker)!!;
		defer displaced1.free();
		kiln_crease_test_helpers::assert_creased_edges_all_match(&displaced1, 0.8, 8);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_select_face_boundary_edges_regions_and_islands()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		defer box.free();
		mesh::op_set_faces_tag(&box, { .kind = TOP }, "cap");

		// Single tagged face on a box has 4 boundary edges.
		FaceSelector cap_sel = mesh::make_tag_selector("cap")!!;
		List {UndirectedEdge} cap_bnd = mesh::select_face_boundary_edges(&box, cap_sel, &tracker);
		defer cap_bnd.free();
		test::eq(cap_bnd.len(), (sz)4);
		foreach (e : cap_bnd)
		{
			test::eq_approx(box.verts[e.a].y, 0.5, delta: 1e-12);
			test::eq_approx(box.verts[e.b].y, 0.5, delta: 1e-12);
		}

		// Adjacent 2-face island (TOP + FRONT): 6 perimeter edges and 0 shared interior edge.
		FaceSelector two_sel = mesh::face_sel_or({ .kind = TOP }, { .kind = FRONT })!!;
		List {UndirectedEdge} two_bnd = mesh::select_face_boundary_edges(&box, two_sel, &tracker);
		defer two_bnd.free();
		test::eq(two_bnd.len(), (sz)6);
		foreach (e : two_bnd)
		{
			bool both_top_front = box.verts[e.a].y > 0.0 && box.verts[e.a].z > 0.0
				&& box.verts[e.b].y > 0.0 && box.verts[e.b].z > 0.0;
			test::eq(both_top_front, false);
		}

		// Closed box with ALL faces has zero boundary edges; missing tag has zero edges.
		List {UndirectedEdge} closed_bnd = mesh::select_face_boundary_edges(&box, { .kind = ALL }, &tracker);
		defer closed_bnd.free();
		test::eq(closed_bnd.len(), (sz)0);

		FaceSelector miss_sel = mesh::make_tag_selector("missing")!!;
		List {UndirectedEdge} miss_bnd = mesh::select_face_boundary_edges(&box, miss_sel, &tracker);
		defer miss_bnd.free();
		test::eq(miss_bnd.len(), (sz)0);

		// Open mesh (2x2 plane) with ALL returns exact 8 outer boundary edges.
		PolyMesh plane = mesh::prim_plane(2.0, 2.0, 2, 2, &tracker)!!;
		defer plane.free();
		List {UndirectedEdge} plane_bnd = mesh::select_face_boundary_edges(&plane, { .kind = ALL }, &tracker);
		defer plane_bnd.free();
		test::eq(plane_bnd.len(), (sz)8);
		foreach (e : plane_bnd) test::eq(e.is_boundary, true);

		// Multi-face island on a sphere: every boundary edge separates matched vs unmatched face.
		PolyMesh sphere = mesh::prim_sphere(1.0, 12, 8, &tracker)!!;
		defer sphere.free();
		Aabb3d dome_box = { .valid = true, .min = { -2.0, 0.25, -2.0 }, .max = { 2.0, 2.0, 2.0 } };
		mesh::op_set_faces_tag(&sphere, { .kind = BY_BOX, .box = dome_box }, "dome");
		FaceSelector dome_sel = mesh::make_tag_selector("dome")!!;
		List {sz} dome_faces = mesh::select_faces(&sphere, dome_sel, &tracker);
		defer dome_faces.free();
		test::gt(dome_faces.len(), (sz)12);

		bool[] is_dome = alloc::new_array(&tracker, bool, sphere.faces.len());
		defer alloc::free(&tracker, is_dome);
		foreach (fi : dome_faces) is_dome[fi] = true;

		List {UndirectedEdge} dome_bnd = mesh::select_face_boundary_edges(&sphere, dome_sel, &tracker);
		defer dome_bnd.free();
		test::eq(dome_bnd.len(), (sz)12);
		foreach (e : dome_bnd)
		{
			test::eq(e.is_boundary, false);
			test::ne(is_dome[e.face_a], is_dome[e.face_b]);
		}
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
