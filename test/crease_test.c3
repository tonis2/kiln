module kiln_crease_test_helpers;

import std::collections::set;
import std::core::test;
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

module kiln_crease_test @test;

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
