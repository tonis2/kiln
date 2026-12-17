module kiln_subsurf_test @test;

import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

fn void test_subsurf_unit_cube_levels()
{
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer cube.free();

	// Level 1: 24 quads, 26 verts, watertight genus-0, symmetric shrinkage toward sphere.
	PolyMesh s1 = mesh::op_subsurf(&cube, levels: 1)!!;
	defer s1.free();

	MeshInvariants inv1 = mesh::check_invariants(&s1);
	test::eq(inv1.ok, true);
	test::eq(inv1.watertight, true);
	test::eq(inv1.consistent_winding, true);
	test::eq(inv1.genus, 0);
	test::eq(inv1.faces, 24);
	test::eq(inv1.verts, 26);
	test::eq(inv1.nan_verts, 0);
	test::eq(inv1.degenerate_faces, 0);
	foreach (f : s1.faces) test::eq(f.count, 4);

	// Exact Catmull-Clark level-1 corner positions on [-0.5, 0.5]^3: (+/- 5/18, +/- 5/18, +/- 5/18).
	double corner = 5.0 / 18.0;
	for (sz i = 0; i < 8; i++)
	{
		Vec3d v = s1.verts[i];
		test::eq_approx(math::abs(v.x), corner, delta: 1e-12);
		test::eq_approx(math::abs(v.y), corner, delta: 1e-12);
		test::eq_approx(math::abs(v.z), corner, delta: 1e-12);
	}

	// Symmetric bounds around origin and volume strictly shrunk below 1.0.
	Vec3d sz1 = inv1.bounds.size();
	test::eq_approx(sz1.x, sz1.y, delta: 1e-12);
	test::eq_approx(sz1.y, sz1.z, delta: 1e-12);
	test::eq_approx(inv1.bounds.min.x, -inv1.bounds.max.x, delta: 1e-12);
	test::eq_approx(inv1.bounds.min.y, -inv1.bounds.max.y, delta: 1e-12);
	test::eq_approx(inv1.bounds.min.z, -inv1.bounds.max.z, delta: 1e-12);
	test::lt(inv1.volume, 1.0);
	test::gt(inv1.volume, 0.4);

	// Level 2: 96 quads, watertight genus-0.
	PolyMesh s2 = mesh::op_subsurf(&cube, levels: 2)!!;
	defer s2.free();

	MeshInvariants inv2 = mesh::check_invariants(&s2);
	test::eq(inv2.ok, true);
	test::eq(inv2.watertight, true);
	test::eq(inv2.genus, 0);
	test::eq(inv2.faces, 96);
	test::eq(inv2.verts, 98);
	foreach (f : s2.faces) test::eq(f.count, 4);

	Vec3d sz2 = inv2.bounds.size();
	test::eq_approx(sz2.x, sz2.y, delta: 1e-12);
	test::eq_approx(sz2.y, sz2.z, delta: 1e-12);
	test::lt(inv2.volume, inv1.volume);

	// Level 3: 384 quads, watertight genus-0.
	PolyMesh s3 = mesh::op_subsurf(&cube, levels: 3)!!;
	defer s3.free();

	MeshInvariants inv3 = mesh::check_invariants(&s3);
	test::eq(inv3.ok, true);
	test::eq(inv3.watertight, true);
	test::eq(inv3.genus, 0);
	test::eq(inv3.faces, 384);
	test::eq(inv3.verts, 386);
	foreach (f : s3.faces) test::eq(f.count, 4);

	Vec3d sz3 = inv3.bounds.size();
	test::eq_approx(sz3.x, sz3.y, delta: 1e-12);
	test::eq_approx(sz3.y, sz3.z, delta: 1e-12);
	test::lt(inv3.volume, inv2.volume);
	test::gt(inv3.volume, 0.3);
}

fn void test_subsurf_creased_cube_preserves_corners_and_volume()
{
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer cube.free();

	sz[3] expected_faces = { 24, 96, 384 };
	for (int lv = 1; lv <= 3; lv++)
	{
		PolyMesh sub = mesh::op_subsurf(&cube, levels: lv, crease: true, crease_angle_deg: 45.0)!!;
		defer sub.free();

		MeshInvariants inv = mesh::check_invariants(&sub);
		test::eq(inv.ok, true);
		test::eq(inv.watertight, true);
		test::eq(inv.genus, 0);
		test::eq(inv.faces, expected_faces[lv - 1]);
		test::eq_approx(inv.volume, 1.0, delta: 1e-9);
		test::eq_approx(inv.surface_area, 6.0, delta: 1e-9);

		test::eq_approx(inv.bounds.min.x, -0.5, delta: 1e-9);
		test::eq_approx(inv.bounds.max.x,  0.5, delta: 1e-9);
		test::eq_approx(inv.bounds.min.y, -0.5, delta: 1e-9);
		test::eq_approx(inv.bounds.max.y,  0.5, delta: 1e-9);
		test::eq_approx(inv.bounds.min.z, -0.5, delta: 1e-9);
		test::eq_approx(inv.bounds.max.z,  0.5, delta: 1e-9);

		// All 8 original box corners remain pinned at (+/-0.5, +/-0.5, +/-0.5).
		for (sz i = 0; i < 8; i++)
		{
			Vec3d orig = cube.verts[i];
			Vec3d cur = sub.verts[i];
			test::eq_approx(cur.x, orig.x, delta: 1e-12);
			test::eq_approx(cur.y, orig.y, delta: 1e-12);
			test::eq_approx(cur.z, orig.z, delta: 1e-12);
		}
	}

	// Threshold above 90 degrees leaves cube edges uncreased and matches smooth subdivision.
	PolyMesh smooth = mesh::op_subsurf(&cube, levels: 2, crease: false)!!;
	defer smooth.free();
	PolyMesh high_thresh = mesh::op_subsurf(&cube, levels: 2, crease: true, crease_angle_deg: 95.0)!!;
	defer high_thresh.free();

	test::eq_approx(
		mesh::check_invariants(&high_thresh).volume,
		mesh::check_invariants(&smooth).volume,
		delta: 1e-12);
}

fn void test_subsurf_mixed_ngon_cylinder()
{
	PolyMesh cyl = mesh::prim_cyl(1.0, 2.0, 24)!!;
	defer cyl.free();

	// Smooth subdivision turns 24 quads + two 24-gon caps into 144 quads (146 verts).
	PolyMesh s1 = mesh::op_subsurf(&cyl, levels: 1)!!;
	defer s1.free();

	MeshInvariants inv1 = mesh::check_invariants(&s1);
	test::eq(inv1.ok, true);
	test::eq(inv1.watertight, true);
	test::eq(inv1.consistent_winding, true);
	test::eq(inv1.genus, 0);
	test::eq(inv1.faces, 144);
	test::eq(inv1.verts, 146);
	foreach (f : s1.faces) test::eq(f.count, 4);

	PolyMesh s2 = mesh::op_subsurf(&cyl, levels: 2)!!;
	defer s2.free();

	MeshInvariants inv2 = mesh::check_invariants(&s2);
	test::eq(inv2.ok, true);
	test::eq(inv2.watertight, true);
	test::eq(inv2.genus, 0);
	test::eq(inv2.faces, 576);
	foreach (f : s2.faces) test::eq(f.count, 4);

	// Creased cylinder keeps sharp 90-deg cap rims at y = +/-1.0 while smoothing 15-deg side walls.
	PolyMesh c2 = mesh::op_subsurf(&cyl, levels: 2, crease: true, crease_angle_deg: 45.0)!!;
	defer c2.free();

	MeshInvariants inv_c2 = mesh::check_invariants(&c2);
	test::eq(inv_c2.ok, true);
	test::eq(inv_c2.watertight, true);
	test::eq(inv_c2.genus, 0);
	test::eq(inv_c2.faces, 576);
	test::eq_approx(inv_c2.bounds.min.y, -1.0, delta: 1e-9);
	test::eq_approx(inv_c2.bounds.max.y,  1.0, delta: 1e-9);
	test::lt(inv2.bounds.size().y, 2.0);
}

fn void test_subsurf_open_plane()
{
	PolyMesh plane = mesh::prim_plane(2.0, 2.0, 2, 2)!!;
	defer plane.free();

	PolyMesh p1 = mesh::op_subsurf(&plane, levels: 1)!!;
	defer p1.free();

	MeshInvariants inv1 = mesh::check_invariants(&p1);
	test::eq(inv1.watertight, false);
	test::eq(inv1.consistent_winding, true);
	test::eq(inv1.non_manifold_edges, 0);
	test::eq(inv1.nan_verts, 0);
	test::eq(inv1.degenerate_faces, 0);
	test::eq(inv1.faces, 16);
	test::eq(inv1.verts, 25);
	test::eq(inv1.boundary_edges, 16);

	foreach (v : p1.verts) test::eq_approx(v.y, 0.0, delta: 1e-12);
	for (sz fi = 0; fi < p1.faces.len(); fi++)
	{
		test::eq(p1.faces[fi].count, 4);
		Vec3d n = p1.face_normal(fi);
		test::eq_approx(n.x, 0.0, delta: 1e-12);
		test::eq_approx(n.y, 1.0, delta: 1e-12);
		test::eq_approx(n.z, 0.0, delta: 1e-12);
	}

	// Level 2 also stays flat with clean boundary loop and zero NaNs.
	PolyMesh p2 = mesh::op_subsurf(&plane, levels: 2)!!;
	defer p2.free();

	MeshInvariants inv2 = mesh::check_invariants(&p2);
	test::eq(inv2.consistent_winding, true);
	test::eq(inv2.non_manifold_edges, 0);
	test::eq(inv2.nan_verts, 0);
	test::eq(inv2.degenerate_faces, 0);
	test::eq(inv2.faces, 64);
	test::eq(inv2.verts, 81);
	test::eq(inv2.boundary_edges, 32);
	foreach (v : p2.verts) test::eq_approx(v.y, 0.0, delta: 1e-12);
}

fn void test_subsurf_dart_crease_pins_vertex()
{
	// 5-triangle fan around interior vertex v0 = (0, 0, 0): edge (v0, v1) folds by ~70 deg
	// while all other interior edges around v0 stay below 45 deg, creating a k == 1 dart at v0.
	PolyMesh m;
	m.init(mem);
	defer m.free();

	uint v0 = m.add_vert({  0.0, 0.0,  0.0 }); // interior dart vertex
	uint v1 = m.add_vert({  1.0, 0.0,  0.0 }); // +X crease endpoint
	uint v2 = m.add_vert({  0.0, 0.7,  1.0 }); // +Z lifted
	uint v3 = m.add_vert({ -1.0, 0.0,  0.5 }); // -X +Z flat
	uint v4 = m.add_vert({ -1.0, 0.0, -0.5 }); // -X -Z flat
	uint v5 = m.add_vert({  0.0, 0.7, -1.0 }); // -Z lifted

	m.add_face({ v0, v2, v1 }); // f0
	m.add_face({ v0, v3, v2 }); // f1
	m.add_face({ v0, v4, v3 }); // f2
	m.add_face({ v0, v5, v4 }); // f3
	m.add_face({ v0, v1, v5 }); // f4

	// Confirm exactly one interior edge (f0/f4) exceeds 45 degrees.
	Vec3d[5] n;
	for (sz i = 0; i < 5; i++) n[i] = m.face_normal(i);
	double a04 = kmath::rad_to_deg(math::acos(math::clamp(n[0].dot(n[4]), -1.0, 1.0)));
	test::gt(a04, 45.0);
	for (sz i = 0; i < 4; i++)
	{
		double a = kmath::rad_to_deg(math::acos(math::clamp(n[i].dot(n[i + 1]), -1.0, 1.0)));
		test::lt(a, 45.0);
	}

	// Uncreased: v0 pulls upward toward the lifted neighbors.
	PolyMesh smooth = mesh::op_subsurf(&m, levels: 2, crease: false)!!;
	defer smooth.free();
	test::gt(smooth.verts[0].y, 0.05);

	// Creased: v0 has k == 1 incident creased edge (dart) so it stays pinned at (0, 0, 0).
	PolyMesh creased = mesh::op_subsurf(&m, levels: 2, crease: true, crease_angle_deg: 45.0)!!;
	defer creased.free();
	test::eq_approx(creased.verts[0].x, 0.0, delta: 1e-12);
	test::eq_approx(creased.verts[0].y, 0.0, delta: 1e-12);
	test::eq_approx(creased.verts[0].z, 0.0, delta: 1e-12);
	test::eq(mesh::check_invariants(&creased).nan_verts, 0);
}

fn void test_subsurf_materials_metadata_uvs_and_multishell()
{
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer cube.free();

	// Assign distinct material ids 1..6 to each of the 6 cube faces.
	for (sz i = 0; i < cube.faces.len(); i++)
	{
		cube.faces[i].material = (MatId)(i + 1);
	}
	cube.smooth_shading = false;
	cube.smooth_angle_deg = 27.5f;
	cube.pivot = { 0.1, -0.2, 0.3 };

	// Attach per-corner UVs matching face_verts.
	cube.uvs.clear();
	cube.uvs_auto = false;
	for (sz i = 0; i < cube.face_verts.len(); i++)
	{
		cube.uvs.push({ (float)(i % 4) * 0.25f, (float)(i / 4) * 0.1f });
	}

	PolyMesh s2 = mesh::op_subsurf(&cube, levels: 2)!!;
	defer s2.free();

	// Metadata preserved.
	test::eq(s2.smooth_shading, false);
	test::eq_approx(s2.smooth_angle_deg, 27.5f, delta: 1e-6);
	test::eq_approx(s2.pivot.x,  0.1, delta: 1e-12);
	test::eq_approx(s2.pivot.y, -0.2, delta: 1e-12);
	test::eq_approx(s2.pivot.z,  0.3, delta: 1e-12);

	// UVs preserved with exact per-corner count.
	test::eq(s2.uvs.len(), s2.face_verts.len());

	// Each of the 6 parent faces expands into 16 child quads carrying its exact MatId.
	sz[7] mat_counts;
	foreach (f : s2.faces)
	{
		test::gt((uint)f.material, 0u);
		test::le((uint)f.material, 6u);
		mat_counts[(sz)f.material]++;
	}
	for (sz m = 1; m <= 6; m++) test::eq(mat_counts[m], 16);

	// Multi-shell mesh (two disconnected unit cubes) subdivides cleanly and stays watertight.
	PolyMesh a = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer a.free();
	PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer b.free();
	foreach (&v : b.verts) v.x += 5.0;
	a.append(&b);

	PolyMesh multi = mesh::op_subsurf(&a, levels: 1)!!;
	defer multi.free();

	MeshInvariants inv_m = mesh::check_invariants(&multi);
	test::eq(inv_m.ok, true);
	test::eq(inv_m.watertight, true);
	test::eq(inv_m.genus, 0);
	test::eq(inv_m.faces, 48);
	test::eq(inv_m.verts, 52);

	PolyMesh single = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer single.free();
	PolyMesh single_s1 = mesh::op_subsurf(&single, levels: 1)!!;
	defer single_s1.free();
	test::eq_approx(inv_m.volume, 2.0 * mesh::check_invariants(&single_s1).volume, delta: 1e-9);
}

fn void test_subsurf_invalid_args_limits_and_no_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
	PolyMesh empty;
	empty.init(&tracker);

	// Invalid levels (0, -1, 6), empty mesh, and invalid crease angles.
	test::@error(mesh::op_subsurf(&cube, levels: 0, allocator: &tracker), mesh::INVALID_SUBSURF_ARGS);
	test::@error(mesh::op_subsurf(&cube, levels: -1, allocator: &tracker), mesh::INVALID_SUBSURF_ARGS);
	test::@error(mesh::op_subsurf(&cube, levels: 6, allocator: &tracker), mesh::INVALID_SUBSURF_ARGS);
	test::@error(mesh::op_subsurf(&empty, levels: 1, allocator: &tracker), mesh::INVALID_SUBSURF_ARGS);
	test::@error(mesh::op_subsurf(&cube, levels: 1, crease: true, crease_angle_deg: -5.0, allocator: &tracker), mesh::INVALID_SUBSURF_ARGS);
	test::@error(mesh::op_subsurf(&cube, levels: 1, crease: true, crease_angle_deg: 185.0, allocator: &tracker), mesh::INVALID_SUBSURF_ARGS);
	test::@error(mesh::op_subsurf(&cube, levels: 1, crease: true, crease_angle_deg: double::nan, allocator: &tracker), mesh::INVALID_SUBSURF_ARGS);

	// Exceeding MAX_SUBSURF_FACES (1024 quads -> 4^4 * 1024 = 262,144 > 250,000).
	PolyMesh torus = mesh::prim_torus(2.0, 0.5, 32, 32, Y, &tracker)!!;
	test::@error(mesh::op_subsurf(&torus, levels: 4, allocator: &tracker), mesh::SUBSURF_LIMIT_EXCEEDED);

	// Happy paths (single-level, multi-level smooth, multi-level creased) also leak zero bytes.
	PolyMesh s1 = mesh::op_subsurf(&cube, levels: 1, allocator: &tracker)!!;
	s1.free();

	PolyMesh s3 = mesh::op_subsurf(&cube, levels: 3, crease: false, allocator: &tracker)!!;
	s3.free();

	PolyMesh c3 = mesh::op_subsurf(&cube, levels: 3, crease: true, crease_angle_deg: 45.0, allocator: &tracker)!!;
	c3.free();

	// Genus-1 torus subdivides cleanly with genus preserved and zero leaks.
	PolyMesh t1 = mesh::op_subsurf(&torus, levels: 1, allocator: &tracker)!!;
	MeshInvariants inv_t = mesh::check_invariants(&t1);
	test::eq(inv_t.ok, true);
	test::eq(inv_t.genus, 1);
	test::eq(inv_t.faces, 4096);
	t1.free();

	torus.free();
	empty.free();
	cube.free();

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}
