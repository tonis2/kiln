module kiln_bevel_test @test;

import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

macro void @assert_watertight(MeshInvariants inv, int expected_genus = 0)
{
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.boundary_edges, 0);
	test::eq(inv.non_manifold_edges, 0);
	test::eq(inv.nan_verts, 0);
	test::eq(inv.degenerate_faces, 0);
	test::eq(inv.genus, expected_genus);
	test::gt(inv.volume, 0.0);
}

fn void test_bevel_box_all_chamfer_volume()
{
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer cube.free();

	double w = 0.08;
	PolyMesh beveled = mesh::op_bevel_edges(&cube, { .kind = ALL }, w, segs: 1)!!;
	defer beveled.free();

	MeshInvariants inv = mesh::check_invariants(&beveled);
	@assert_watertight(inv, 0);
	test::eq(inv.verts, 24);
	test::eq(inv.faces, 26);

	// Exact analytic volume of a unit cube chamfered on all 12 edges by width w:
	// each edge removes a prism of 0.5*w^2*(1 - 2w); each w^3 corner cube retains a
	// tetrahedron of w^3/6, removing 5*w^3/6 per corner -> 1 - 6*w^2 + (16/3)*w^3.
	double expected_vol = 1.0 - 12.0 * (0.5 * w * w * (1.0 - 2.0 * w)) - 8.0 * (5.0 * w * w * w / 6.0);
	test::lt(inv.volume, 1.0);
	test::eq_approx(inv.volume, expected_vol, delta: 1e-9);

	// Bounds remain [-0.5, 0.5]^3 because the 6 original face centers remain on the +/-0.5 planes.
	test::eq_approx(inv.bounds.min.x, -0.5, delta: 1e-12);
	test::eq_approx(inv.bounds.max.x,  0.5, delta: 1e-12);
	test::eq_approx(inv.bounds.min.y, -0.5, delta: 1e-12);
	test::eq_approx(inv.bounds.max.y,  0.5, delta: 1e-12);
	test::eq_approx(inv.bounds.min.z, -0.5, delta: 1e-12);
	test::eq_approx(inv.bounds.max.z,  0.5, delta: 1e-12);
}

fn void test_bevel_box_all_round_fillet_segs()
{
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer cube.free();

	double w = 0.08;
	PolyMesh b1 = mesh::op_bevel_edges(&cube, { .kind = ALL }, w, segs: 1)!!;
	defer b1.free();
	double vol1 = mesh::check_invariants(&b1).volume;

	double prev_vol = vol1;
	int[3] seg_counts = { 2, 3, 4 };
	sz[3] expected_faces = { 62, 114, 182 };
	sz[3] expected_verts = { 48, 80, 120 };

	foreach (idx, segs : seg_counts)
	{
		PolyMesh b = mesh::op_bevel_edges(&cube, { .kind = ALL }, w, segs: segs)!!;
		defer b.free();

		MeshInvariants inv = mesh::check_invariants(&b);
		@assert_watertight(inv, 0);
		test::eq(inv.faces, expected_faces[idx]);
		test::eq(inv.verts, expected_verts[idx]);

		// Rounded quadratic-Bezier fillets bulge outward past the flat chamfer, so volume grows
		// smoothly above the chamfered cube while remaining strictly below 1.0.
		test::gt(inv.volume, prev_vol);
		test::lt(inv.volume, 1.0);
		prev_vol = inv.volume;

		// Chamfer plane sits at |x|+|y|+|z| = 1.5 - 2*w; rounded Bezier fillet points bulge
		// strictly outside the chamfer plane while staying strictly inside the sharp corner (1.5).
		bool found_rounded_corner = false;
		foreach (v : b.verts)
		{
			double l1 = math::abs(v.x) + math::abs(v.y) + math::abs(v.z);
			if (l1 > 1.5 - 2.0 * w + 1e-4 && l1 < 1.5 - 1e-4) found_rounded_corner = true;
		}
		test::eq(found_rounded_corner, true);
	}
}

fn void test_bevel_box_vertical_preserves_height()
{
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer cube.free();

	double w = 0.1;

	PolyMesh b1 = mesh::op_bevel_edges(&cube, { .kind = VERTICAL }, w, segs: 1)!!;
	defer b1.free();
	MeshInvariants inv1 = mesh::check_invariants(&b1);
	@assert_watertight(inv1, 0);
	test::eq_approx(inv1.bounds.min.y, -0.5, delta: 1e-12);
	test::eq_approx(inv1.bounds.max.y,  0.5, delta: 1e-12);
	test::eq_approx(inv1.bounds.size().y, 1.0, delta: 1e-12);
	// Exact volume: height 1.0 times chamfered unit square (1 - 4 * 0.5 * w^2).
	test::eq_approx(inv1.volume, 1.0 - 2.0 * w * w, delta: 1e-9);

	PolyMesh b3 = mesh::op_bevel_edges(&cube, { .kind = VERTICAL }, w, segs: 3)!!;
	defer b3.free();
	MeshInvariants inv3 = mesh::check_invariants(&b3);
	@assert_watertight(inv3, 0);
	test::eq(inv3.verts, 32);
	test::eq(inv3.faces, 18);
	test::eq_approx(inv3.bounds.min.y, -0.5, delta: 1e-12);
	test::eq_approx(inv3.bounds.max.y,  0.5, delta: 1e-12);
	test::eq_approx(inv3.bounds.size().y, 1.0, delta: 1e-12);
	test::gt(inv3.volume, inv1.volume);
	test::lt(inv3.volume, 1.0);
}

fn void test_bevel_box_top_rim_keeps_sharp_bottom()
{
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer cube.free();

	double w = 0.08;
	int[2] seg_counts = { 1, 2 };

	foreach (segs : seg_counts)
	{
		PolyMesh b = mesh::op_bevel_edges(&cube, { .kind = TOP_RIM }, w, segs: segs)!!;
		defer b.free();

		MeshInvariants inv = mesh::check_invariants(&b);
		@assert_watertight(inv, 0);
		test::lt(inv.volume, 1.0);

		// Bottom face must stay an exact 1x1 sharp square at y = -0.5.
		Aabb3d bot_box;
		sz bot_verts = 0;
		foreach (v : b.verts)
		{
			if (math::abs(v.y + 0.5) < 1e-9)
			{
				bot_box.expand(v);
				bot_verts++;
			}
		}
		test::eq(bot_verts, 4);
		test::eq_approx(bot_box.min.x, -0.5, delta: 1e-12);
		test::eq_approx(bot_box.max.x,  0.5, delta: 1e-12);
		test::eq_approx(bot_box.min.z, -0.5, delta: 1e-12);
		test::eq_approx(bot_box.max.z,  0.5, delta: 1e-12);

		// Top face shrinks inward by w on all sides: (1 - 2w) x (1 - 2w) at y = +0.5.
		Aabb3d top_box;
		foreach (v : b.verts)
		{
			if (math::abs(v.y - 0.5) < 1e-9) top_box.expand(v);
		}
		test::eq_approx(top_box.size().x, 1.0 - 2.0 * w, delta: 1e-9);
		test::eq_approx(top_box.size().z, 1.0 - 2.0 * w, delta: 1e-9);
	}
}

fn void test_bevel_box_all_selectors()
{
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer cube.free();

	EdgeSelectorKind[7] kinds = {
		ALL, VERTICAL, HORIZONTAL, TOP_RIM, BOTTOM_RIM, OUTER_RIM, SHARP
	};

	foreach (kind : kinds)
	{
		for (int segs = 1; segs <= 2; segs++)
		{
			PolyMesh b = mesh::op_bevel_edges(&cube, { .kind = kind }, 0.08, segs: segs)!!;
			defer b.free();
			MeshInvariants inv = mesh::check_invariants(&b);
			@assert_watertight(inv, 0);
			test::lt(inv.volume, 1.0);
		}
	}
}

fn void test_bevel_cylinder_top_rim_and_sharp()
{
	PolyMesh cyl = mesh::prim_cyl(0.5, 1.0, segs: 24)!!;
	defer cyl.free();
	double orig_vol = mesh::check_invariants(&cyl).volume;

	PolyMesh top = mesh::op_bevel_edges(&cyl, { .kind = TOP_RIM }, 0.06, segs: 2)!!;
	defer top.free();
	MeshInvariants inv_top = mesh::check_invariants(&top);
	@assert_watertight(inv_top, 0);
	test::lt(inv_top.volume, orig_vol);
	test::eq_approx(inv_top.bounds.min.y, -0.5, delta: 1e-12);
	test::eq_approx(inv_top.bounds.max.y,  0.5, delta: 1e-12);

	PolyMesh sharp = mesh::op_bevel_edges(&cyl, { .kind = SHARP }, 0.06, segs: 2)!!;
	defer sharp.free();
	MeshInvariants inv_sharp = mesh::check_invariants(&sharp);
	@assert_watertight(inv_sharp, 0);
	// SHARP on a 24-seg cylinder selects both 90-deg rims (top + bottom), removing twice as much volume.
	test::lt(inv_sharp.volume, inv_top.volume);
}

fn void test_bevel_high_valence_cone_apex()
{
	PolyMesh cone = mesh::prim_cone(0.5, 0.0, 1.0, segs: 6)!!;
	defer cone.free();
	double orig_vol = mesh::check_invariants(&cone).volume;

	int[4] seg_counts = { 1, 2, 3, 4 };
	foreach (segs : seg_counts)
	{
		PolyMesh b = mesh::op_bevel_edges(&cone, { .kind = ALL }, 0.05, segs: segs)!!;
		defer b.free();

		MeshInvariants inv = mesh::check_invariants(&b);
		@assert_watertight(inv, 0);
		test::lt(inv.volume, orig_vol);
		test::lt(inv.bounds.max.y, 0.5);
	}
}

fn void test_bevel_oversized_width_clamps_safely()
{
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer cube.free();

	int[3] seg_counts = { 1, 2, 3 };
	foreach (segs : seg_counts)
	{
		PolyMesh b = mesh::op_bevel_edges(&cube, { .kind = ALL }, 10.0, segs: segs)!!;
		defer b.free();
		MeshInvariants inv = mesh::check_invariants(&b);
		@assert_watertight(inv, 0);
		test::lt(inv.volume, 1.0);
	}

	// Oversized width on a pointed cone (narrow triangles + valence-6 apex) also clamps safely.
	PolyMesh cone = mesh::prim_cone(0.5, 0.0, 1.0, segs: 6)!!;
	defer cone.free();

	PolyMesh bc1 = mesh::op_bevel_edges(&cone, { .kind = ALL }, 10.0, segs: 1)!!;
	defer bc1.free();
	@assert_watertight(mesh::check_invariants(&bc1), 0);

	PolyMesh bc2 = mesh::op_bevel_edges(&cone, { .kind = ALL }, 10.0, segs: 2)!!;
	defer bc2.free();
	@assert_watertight(mesh::check_invariants(&bc2), 0);
}

fn void test_bevel_k1_high_valence_triangulated_cap()
{
	// Build a unit cube whose top face is split into two triangles so two top corners
	// have valence 4 with k == 1 when only VERTICAL edges are beveled.
	PolyMesh m;
	m.init(mem);
	defer m.free();

	m.add_vert({ -0.5, -0.5, -0.5 }); // 0
	m.add_vert({  0.5, -0.5, -0.5 }); // 1
	m.add_vert({  0.5,  0.5, -0.5 }); // 2
	m.add_vert({ -0.5,  0.5, -0.5 }); // 3
	m.add_vert({ -0.5, -0.5,  0.5 }); // 4
	m.add_vert({  0.5, -0.5,  0.5 }); // 5
	m.add_vert({  0.5,  0.5,  0.5 }); // 6
	m.add_vert({ -0.5,  0.5,  0.5 }); // 7

	m.add_face({ 4, 5, 6, 7 }); // +Z
	m.add_face({ 1, 0, 3, 2 }); // -Z
	m.add_face({ 5, 1, 2, 6 }); // +X
	m.add_face({ 0, 4, 7, 3 }); // -X
	m.add_face({ 7, 6, 3 });    // +Y tri 1 (diagonal 6-3 gives v=6 and v=3 valence 4)
	m.add_face({ 6, 2, 3 });    // +Y tri 2
	m.add_face({ 0, 1, 5, 4 }); // -Y

	@assert_watertight(mesh::check_invariants(&m), 0);

	for (int segs = 1; segs <= 3; segs++)
	{
		PolyMesh b = mesh::op_bevel_edges(&m, { .kind = VERTICAL }, 0.1, segs: segs)!!;
		defer b.free();
		MeshInvariants inv = mesh::check_invariants(&b);
		@assert_watertight(inv, 0);
		test::eq_approx(inv.bounds.size().y, 1.0, delta: 1e-12);
	}
}

fn void test_bevel_preserves_metadata_materials_and_torus_genus()
{
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer cube.free();

	for (sz i = 0; i < cube.faces.len(); i++)
	{
		cube.faces[i].material = (MatId)(i + 1);
	}
	cube.smooth_shading = false;
	cube.smooth_angle_deg = 22.5f;
	cube.pivot = { 0.2, -0.3, 0.4 };

	PolyMesh b = mesh::op_bevel_edges(&cube, { .kind = ALL }, 0.08, segs: 2)!!;
	defer b.free();

	@assert_watertight(mesh::check_invariants(&b), 0);
	test::eq(b.smooth_shading, false);
	test::eq_approx(b.smooth_angle_deg, 22.5f, delta: 1e-6);
	test::eq_approx(b.pivot.x,  0.2, delta: 1e-12);
	test::eq_approx(b.pivot.y, -0.3, delta: 1e-12);
	test::eq_approx(b.pivot.z,  0.4, delta: 1e-12);

	// Every face inherits a valid material id from the original cube faces (1..6).
	bool[7] seen;
	foreach (f : b.faces)
	{
		test::gt((uint)f.material, 0u);
		test::le((uint)f.material, 6u);
		seen[(sz)f.material] = true;
	}
	for (sz id = 1; id <= 6; id++) test::eq(seen[id], true);

	// Empty mesh and non-matching selector clone cleanly.
	PolyMesh empty;
	empty.init(mem);
	defer empty.free();
	PolyMesh empty_out = mesh::op_bevel_edges(&empty, { .kind = ALL }, 0.05, segs: 1)!!;
	defer empty_out.free();
	test::eq(empty_out.faces.len(), 0);

	PolyMesh no_match = mesh::op_bevel_edges(&cube, { .kind = BOUNDARY }, 0.05, segs: 2)!!;
	defer no_match.free();
	test::eq(no_match.verts.len(), cube.verts.len());
	test::eq(no_match.faces.len(), cube.faces.len());
	test::eq(no_match.smooth_shading, false);

	// Genus-1 torus beveled on ALL edges preserves genus == 1.
	PolyMesh torus = mesh::prim_torus(1.0, 0.3, major_segs: 12, minor_segs: 8)!!;
	defer torus.free();
	PolyMesh bt = mesh::op_bevel_edges(&torus, { .kind = ALL }, 0.03, segs: 2)!!;
	defer bt.free();
	@assert_watertight(mesh::check_invariants(&bt), 1);
}

fn void test_bevel_invalid_args_and_no_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
	PolyMesh cyl = mesh::prim_cyl(0.5, 1.0, segs: 16, allocator: &tracker)!!;
	PolyMesh cone = mesh::prim_cone(0.5, 0.0, 1.0, segs: 6, allocator: &tracker)!!;

	test::@error(mesh::op_bevel_edges(&cube, { .kind = ALL }, 0.0, segs: 1, allocator: &tracker), mesh::INVALID_BEVEL_ARGS);
	test::@error(mesh::op_bevel_edges(&cube, { .kind = ALL }, -0.05, segs: 1, allocator: &tracker), mesh::INVALID_BEVEL_ARGS);
	test::@error(mesh::op_bevel_edges(&cube, { .kind = ALL }, double::nan, segs: 1, allocator: &tracker), mesh::INVALID_BEVEL_ARGS);
	test::@error(mesh::op_bevel_edges(&cube, { .kind = ALL }, double::inf, segs: 1, allocator: &tracker), mesh::INVALID_BEVEL_ARGS);
	test::@error(mesh::op_bevel_edges(&cube, { .kind = ALL }, 0.08, segs: 0, allocator: &tracker), mesh::INVALID_BEVEL_ARGS);
	test::@error(mesh::op_bevel_edges(&cube, { .kind = ALL }, 0.08, segs: -2, allocator: &tracker), mesh::INVALID_BEVEL_ARGS);
	test::@error(mesh::op_bevel_edges(&cube, { .kind = ALL }, 0.08, segs: 17, allocator: &tracker), mesh::INVALID_BEVEL_ARGS);

	// Happy paths across k=1, k=2, k=3, k>=4 and no-match clone must leak zero bytes.
	PolyMesh b1 = mesh::op_bevel_edges(&cube, { .kind = ALL }, 0.08, segs: 3, allocator: &tracker)!!;
	b1.free();
	PolyMesh b2 = mesh::op_bevel_edges(&cube, { .kind = VERTICAL }, 0.1, segs: 3, allocator: &tracker)!!;
	b2.free();
	PolyMesh b3 = mesh::op_bevel_edges(&cyl, { .kind = TOP_RIM }, 0.06, segs: 2, allocator: &tracker)!!;
	b3.free();
	PolyMesh b4 = mesh::op_bevel_edges(&cone, { .kind = ALL }, 0.05, segs: 3, allocator: &tracker)!!;
	b4.free();
	PolyMesh b5 = mesh::op_bevel_edges(&cube, { .kind = BOUNDARY }, 0.05, segs: 1, allocator: &tracker)!!;
	b5.free();

	cone.free();
	cyl.free();
	cube.free();

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_bevel_concave_l_prism_and_selectors()
{
	// Extruded L-shaped prism in XZ with a 270-degree concave inner vertical crease at (1, y, 1).
	PolyMesh m;
	m.init(mem);
	defer m.free();

	double[2][6] prof = {
		{ 0.0, 2.0 },
		{ 2.0, 2.0 },
		{ 2.0, 1.0 },
		{ 1.0, 1.0 }, // reflex inner corner
		{ 1.0, 0.0 },
		{ 0.0, 0.0 },
	};

	for (sz i = 0; i < 6; i++) m.add_vert({ prof[i][0], -0.5, prof[i][1] }); // 0..5 bottom
	for (sz i = 0; i < 6; i++) m.add_vert({ prof[i][0],  0.5, prof[i][1] }); // 6..11 top

	// Top (+Y CCW) and bottom (-Y CCW) L-shaped n-gon caps.
	m.add_face({ 6, 7, 8, 9, 10, 11 });
	m.add_face({ 5, 4, 3, 2, 1, 0 });
	for (uint i = 0; i < 6; i++)
	{
		uint j = (i + 1) % 6;
		m.add_face({ i, j, 6 + j, 6 + i });
	}

	MeshInvariants base_inv = mesh::check_invariants(&m);
	@assert_watertight(base_inv, 0);
	test::eq_approx(base_inv.volume, 3.0, delta: 1e-12);

	EdgeSelectorKind[4] kinds = { ALL, VERTICAL, OUTER_RIM, SHARP };
	foreach (kind : kinds)
	{
		for (int segs = 1; segs <= 2; segs++)
		{
			PolyMesh b = mesh::op_bevel_edges(&m, { .kind = kind }, 0.08, segs: segs)!!;
			defer b.free();
			@assert_watertight(mesh::check_invariants(&b), 0);
		}
	}
}

fn void test_bevel_frustum_spheres_max_segs_and_open_plane()
{
	// Slanted frustum across multiple selectors.
	PolyMesh frustum = mesh::prim_cone(0.6, 0.3, 1.0, segs: 8)!!;
	defer frustum.free();
	EdgeSelectorKind[5] f_kinds = { ALL, TOP_RIM, BOTTOM_RIM, VERTICAL, SHARP };
	foreach (kind : f_kinds)
	{
		PolyMesh b = mesh::op_bevel_edges(&frustum, { .kind = kind }, 0.04, segs: 2)!!;
		defer b.free();
		@assert_watertight(mesh::check_invariants(&b), 0);
	}

	// UV sphere (valence-12 poles + valence-4 equator) and icosphere (valence 5 and 6).
	PolyMesh uv = mesh::prim_sphere(1.0, segs: 12, rings: 6)!!;
	defer uv.free();
	PolyMesh uv_b = mesh::op_bevel_edges(&uv, { .kind = ALL }, 0.03, segs: 2)!!;
	defer uv_b.free();
	@assert_watertight(mesh::check_invariants(&uv_b), 0);

	PolyMesh ico = mesh::prim_icosphere(1.0, subdiv: 1)!!;
	defer ico.free();
	PolyMesh ico_b = mesh::op_bevel_edges(&ico, { .kind = ALL }, 0.03, segs: 2)!!;
	defer ico_b.free();
	@assert_watertight(mesh::check_invariants(&ico_b), 0);

	// Maximum segment count (segs = MAX_BEVEL_SEGS = 16) on box and cone.
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer cube.free();
	PolyMesh b16 = mesh::op_bevel_edges(&cube, { .kind = ALL }, 0.1, segs: mesh::MAX_BEVEL_SEGS)!!;
	defer b16.free();
	@assert_watertight(mesh::check_invariants(&b16), 0);

	PolyMesh cone = mesh::prim_cone(0.5, 0.0, 1.0, segs: 6)!!;
	defer cone.free();
	PolyMesh c16 = mesh::op_bevel_edges(&cone, { .kind = ALL }, 0.06, segs: mesh::MAX_BEVEL_SEGS)!!;
	defer c16.free();
	@assert_watertight(mesh::check_invariants(&c16), 0);

	// Open plane does not crash and stays clean with zero NaNs or non-manifold edges.
	PolyMesh plane = mesh::prim_plane(2.0, 2.0, segs_x: 2, segs_z: 2)!!;
	defer plane.free();
	PolyMesh pb = mesh::op_bevel_edges(&plane, { .kind = ALL }, 0.1, segs: 2)!!;
	defer pb.free();
	MeshInvariants inv_p = mesh::check_invariants(&pb);
	test::eq(inv_p.non_manifold_edges, 0);
	test::eq(inv_p.nan_verts, 0);
	test::eq(inv_p.degenerate_faces, 0);
	test::eq(inv_p.consistent_winding, true);

	// Chained bevel (chamfer then round-fillet the valence-4 chamfer corners) stays watertight.
	PolyMesh cham = mesh::op_bevel_edges(&cube, { .kind = ALL }, 0.1, segs: 1)!!;
	defer cham.free();
	PolyMesh chained = mesh::op_bevel_edges(&cham, { .kind = ALL }, 0.02, segs: 2)!!;
	defer chained.free();
	@assert_watertight(mesh::check_invariants(&chained), 0);
}
