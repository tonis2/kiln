module kiln_builders_test @test;

import std::collections::list;
import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

macro void @assert_valid_solid(PolyMesh* m, int expected_genus)
{
	MeshInvariants inv = mesh::check_invariants(m);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.boundary_edges, 0);
	test::eq(inv.non_manifold_edges, 0);
	test::eq(inv.nan_verts, 0);
	test::eq(inv.degenerate_faces, 0);
	test::gt(inv.volume, 0.0);
	test::eq(inv.genus, expected_genus);
}

fn void test_eval_bezier_endpoints_symmetry_and_degree()
{
	// Cubic symmetric arch in XY.
	Vec3d[4] ctrl = {
		{ -2.0, 0.0, 0.0 },
		{ -1.0, 3.0, 0.0 },
		{  1.0, 3.0, 0.0 },
		{  2.0, 0.0, 0.0 },
	};
	List {Vec3d} pts = mesh::eval_bezier(&ctrl, 24)!!;
	defer pts.free();

	test::eq(pts.len(), 25);
	test::eq_approx(pts[0].x, -2.0, delta: 1e-12);
	test::eq_approx(pts[0].y,  0.0, delta: 1e-12);
	test::eq_approx(pts[^1].x, 2.0, delta: 1e-12);
	test::eq_approx(pts[^1].y, 0.0, delta: 1e-12);

	// Exact symmetry: pts[i] mirrors pts[24 - i] across x = 0.
	for (sz i = 0; i <= 12; i++)
	{
		Vec3d a = pts[i];
		Vec3d b = pts[24 - i];
		test::eq_approx(a.x, -b.x, delta: 1e-12);
		test::eq_approx(a.y,  b.y, delta: 1e-12);
		test::eq_approx(a.z,  b.z, delta: 1e-12);
	}
	// Cubic midpoint at t = 0.5: (P0 + 3*P1 + 3*P2 + P3) / 8 = (0, 2.25, 0).
	test::eq_approx(pts[12].x, 0.0, delta: 1e-12);
	test::eq_approx(pts[12].y, 2.25, delta: 1e-12);

	// Linear degree-1 and quartic degree-4 curves.
	Vec3d[2] line = { { 0, 0, 0 }, { 4, 2, -2 } };
	List {Vec3d} lpts = mesh::eval_bezier(&line, 4)!!;
	defer lpts.free();
	test::eq(lpts.len(), 5);
	test::eq_approx(lpts[2].x, 2.0, delta: 1e-12);
	test::eq_approx(lpts[2].y, 1.0, delta: 1e-12);
	test::eq_approx(lpts[2].z, -1.0, delta: 1e-12);

	Vec3d[5] quartic = {
		{ 0, 0, 0 }, { 1, 2, 0 }, { 2, 0, 1 }, { 3, 2, 0 }, { 4, 0, 0 },
	};
	List {Vec3d} qpts = mesh::eval_bezier(&quartic, 16)!!;
	defer qpts.free();
	test::eq(qpts.len(), 17);
	test::eq_approx(qpts[0].x, 0.0, delta: 1e-12);
	test::eq_approx(qpts[^1].x, 4.0, delta: 1e-12);

	Vec3d[1] too_short = { { 0, 0, 0 } };
	Vec3d[2] bad_nan = { { 0, 0, 0 }, { double::nan, 1, 0 } };
	test::@error(mesh::eval_bezier(&too_short, 8), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::eval_bezier(&ctrl, 0), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::eval_bezier(&ctrl, 257), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::eval_bezier(&bad_nan, 8), mesh::INVALID_BUILDER_ARGS);
}

fn void test_eval_spline_open_and_closed()
{
	// Open symmetric 3-point spline; segs divisible by 2 spans hits every control point exactly.
	Vec3d[3] open_ctrl = {
		{ -2.0, 0.0, 0.0 },
		{  0.0, 1.5, 0.0 },
		{  2.0, 0.0, 0.0 },
	};
	List {Vec3d} open = mesh::eval_spline(&open_ctrl, 24, false)!!;
	defer open.free();

	test::eq(open.len(), 25);
	test::eq_approx(open[0].x, -2.0, delta: 1e-12);
	test::eq_approx(open[12].x, 0.0, delta: 1e-12);
	test::eq_approx(open[12].y, 1.5, delta: 1e-12);
	test::eq_approx(open[24].x, 2.0, delta: 1e-12);

	for (sz i = 0; i <= 12; i++)
	{
		test::eq_approx(open[i].x, -open[24 - i].x, delta: 1e-12);
		test::eq_approx(open[i].y,  open[24 - i].y, delta: 1e-12);
	}

	// Closed 4-point symmetric square loop in XZ; segs = 32 hits all 4 control points.
	Vec3d[4] loop_ctrl = {
		{  1.0, 0.0,  0.0 },
		{  0.0, 0.0,  1.0 },
		{ -1.0, 0.0,  0.0 },
		{  0.0, 0.0, -1.0 },
	};
	List {Vec3d} closed = mesh::eval_spline(&loop_ctrl, 32, true)!!;
	defer closed.free();

	test::eq(closed.len(), 32);
	test::eq_approx(closed[0].x,  1.0, delta: 1e-12);
	test::eq_approx(closed[8].z,  1.0, delta: 1e-12);
	test::eq_approx(closed[16].x, -1.0, delta: 1e-12);
	test::eq_approx(closed[24].z, -1.0, delta: 1e-12);

	// Exact analytical midpoint radius for uniform 4-point Catmull-Rom: (5/8) * sqrt(2).
	double expected_r4 = (5.0 / 8.0) * math::sqrt(2.0);
	double r4 = closed[4].length();
	test::eq_approx(r4, expected_r4, delta: 1e-12);
	test::eq_approx(closed[12].length(), expected_r4, delta: 1e-12);
	test::eq_approx(closed[20].length(), expected_r4, delta: 1e-12);
	test::eq_approx(closed[28].length(), expected_r4, delta: 1e-12);

	// Minimal 2-point spline and coincident interior control points produce finite points.
	Vec3d[2] two_pts = { { 0, 0, 0 }, { 2, 4, 6 } };
	List {Vec3d} lin = mesh::eval_spline(&two_pts, 4, false)!!;
	defer lin.free();
	test::eq(lin.len(), 5);
	test::eq_approx(lin[2].x, 1.0, delta: 1e-12);
	test::eq_approx(lin[2].y, 2.0, delta: 1e-12);
	test::eq_approx(lin[2].z, 3.0, delta: 1e-12);

	Vec3d[4] dup_mid = { { 0, 0, 0 }, { 1, 1, 0 }, { 1, 1, 0 }, { 2, 0, 0 } };
	List {Vec3d} safe_pts = mesh::eval_spline(&dup_mid, 12, false)!!;
	defer safe_pts.free();
	foreach (p : safe_pts) test::eq(kmath::is_finite_vec3d(p), true);

	// Trailing closing duplicate is tolerated cleanly.
	Vec3d[5] loop_dup = {
		{  1.0, 0.0,  0.0 },
		{  0.0, 0.0,  1.0 },
		{ -1.0, 0.0,  0.0 },
		{  0.0, 0.0, -1.0 },
		{  1.0, 0.0,  0.0 },
	};
	List {Vec3d} closed2 = mesh::eval_spline(&loop_dup, 32, true)!!;
	defer closed2.free();
	test::eq(closed2.len(), 32);
	test::eq_approx((closed[4] - closed2[4]).length(), 0.0, delta: 1e-12);

	Vec3d[1] one_pt = { { 0, 0, 0 } };
	test::@error(mesh::eval_spline(&one_pt, 8), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::eval_spline(&open_ctrl, 0), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::eval_spline(&open_ctrl, 257), mesh::INVALID_BUILDER_ARGS);
}

fn void test_extrude2d_concave_l_shape_and_axes()
{
	// L-shape of area = 3*3 - 2*2 = 5.0, given in CW order to verify auto-normalization.
	Vec2d[6] l_cw = {
		{ 0.0, 0.0 },
		{ 0.0, 3.0 },
		{ 1.0, 3.0 },
		{ 1.0, 1.0 },
		{ 3.0, 1.0 },
		{ 3.0, 0.0 },
	};

	Axis[3] axes = { Axis.Y, Axis.Z, Axis.X };
	foreach (ax : axes)
	{
		PolyMesh m = mesh::build_extrude2d(&l_cw, 0.5, 2.5, {}, ax)!!;
		defer m.free();

		@assert_valid_solid(&m, 0);
		MeshInvariants inv = mesh::check_invariants(&m);
		test::eq_approx(inv.volume, 5.0 * 2.0, delta: 1e-9);
		// Surface area: 2 * 5 (caps) + 12 * 2 (perimeter * height) = 34.0.
		test::eq_approx(inv.surface_area, 34.0, delta: 1e-9);

		switch (ax)
		{
			case Y:
				test::eq_approx(inv.bounds.min.y, 0.5, delta: 1e-9);
				test::eq_approx(inv.bounds.max.y, 2.5, delta: 1e-9);
				test::eq_approx(inv.bounds.max.x, 3.0, delta: 1e-9);
				test::eq_approx(inv.bounds.max.z, 3.0, delta: 1e-9);
			case Z:
				test::eq_approx(inv.bounds.min.z, 0.5, delta: 1e-9);
				test::eq_approx(inv.bounds.max.z, 2.5, delta: 1e-9);
				test::eq_approx(inv.bounds.max.x, 3.0, delta: 1e-9);
				test::eq_approx(inv.bounds.max.y, 3.0, delta: 1e-9);
			case X:
				test::eq_approx(inv.bounds.min.x, 0.5, delta: 1e-9);
				test::eq_approx(inv.bounds.max.x, 2.5, delta: 1e-9);
				test::eq_approx(inv.bounds.max.z, 3.0, delta: 1e-9);
				test::eq_approx(inv.bounds.max.y, 3.0, delta: 1e-9);
		}
	}

	// Reversed heights (h0 > h1) swap cleanly.
	PolyMesh swapped = mesh::build_extrude2d(&l_cw, 3.0, 1.0)!!;
	defer swapped.free();
	@assert_valid_solid(&swapped, 0);
	MeshInvariants inv_s = mesh::check_invariants(&swapped);
	test::eq_approx(inv_s.volume, 10.0, delta: 1e-9);
	test::eq_approx(inv_s.bounds.min.y, 1.0, delta: 1e-9);
	test::eq_approx(inv_s.bounds.max.y, 3.0, delta: 1e-9);

	// Invalid arguments.
	Vec2d[2] two_pts = { { 0, 0 }, { 1, 0 } };
	Vec2d[3] collinear = { { 0, 0 }, { 1, 0 }, { 2, 0 } };
	test::@error(mesh::build_extrude2d(&two_pts, 0.0, 1.0), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::build_extrude2d(&l_cw, 1.0, 1.0), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::build_extrude2d(&collinear, 0.0, 1.0), mesh::INVALID_BUILDER_ARGS);
}

fn void test_extrude2d_one_and_two_holes_same_height()
{
	// 4x4 outer wall with centered 2x2 hole (passed CCW to verify hole reversal).
	Vec2d[4] sq_outer = { { 0, 0 }, { 4, 0 }, { 4, 4 }, { 0, 4 } };
	Vec2d[4] sq_hole = { { 1, 1 }, { 3, 1 }, { 3, 3 }, { 1, 3 } };
	Vec2d[][1] one_hole = { &sq_hole };

	PolyMesh wall1 = mesh::build_extrude2d(&sq_outer, 0.0, 0.5, &one_hole, Axis.Z)!!;
	defer wall1.free();

	@assert_valid_solid(&wall1, 1);
	MeshInvariants inv1 = mesh::check_invariants(&wall1);
	// Area = 16 - 4 = 12, depth = 0.5 => volume = 6.0.
	test::eq_approx(inv1.volume, 6.0, delta: 1e-9);
	// Surface area = 2 * 12 + (16 + 8) * 0.5 = 36.0.
	test::eq_approx(inv1.surface_area, 36.0, delta: 1e-9);

	// 10x4 wall with TWO 2x2 windows at the exact same height (collinear bridging ray stress case).
	Vec2d[4] wide_wall = { { 0, 0 }, { 10, 0 }, { 10, 4 }, { 0, 4 } };
	Vec2d[4] win_left = { { 1, 1 }, { 3, 1 }, { 3, 3 }, { 1, 3 } };
	Vec2d[4] win_right = { { 6, 1 }, { 8, 1 }, { 8, 3 }, { 6, 3 } };
	Vec2d[][2] two_holes = { &win_left, &win_right };

	PolyMesh wall2 = mesh::build_extrude2d(&wide_wall, 0.0, 0.4, &two_holes, Axis.Z)!!;
	defer wall2.free();

	@assert_valid_solid(&wall2, 2);
	MeshInvariants inv2 = mesh::check_invariants(&wall2);
	// Area = 40 - 4 - 4 = 32, depth = 0.4 => volume = 12.8.
	test::eq_approx(inv2.volume, 12.8, delta: 1e-9);

	// Also verify Y-axis extrusion with 2 vertically stacked holes (shared bridge target vertex case).
	Vec2d[4] tall_wall = { { 0, 0 }, { 10, 0 }, { 10, 10 }, { 0, 10 } };
	Vec2d[4] h_bot = { { 4, 2 }, { 7, 2 }, { 7, 5 }, { 4, 5 } };
	Vec2d[4] h_top = { { 4, 7 }, { 6, 7 }, { 6, 9 }, { 4, 9 } };
	Vec2d[][2] stacked_holes = { &h_bot, &h_top };

	PolyMesh wall_y = mesh::build_extrude2d(&tall_wall, -1.0, 1.0, &stacked_holes, Axis.Y)!!;
	defer wall_y.free();

	@assert_valid_solid(&wall_y, 2);
	MeshInvariants inv_y = mesh::check_invariants(&wall_y);
	// Area = 100 - 9 - 4 = 87, height = 2.0 => volume = 174.0.
	test::eq_approx(inv_y.volume, 174.0, delta: 1e-9);
}

fn void test_lathe_vase_torus_partial_and_reversed()
{
	// Vase with radius=0 bottom pole and open top cap.
	Vec2d[5] vase_prof = {
		{ 0.0, 0.0 },
		{ 0.5, 0.0 },
		{ 0.7, 0.5 },
		{ 0.4, 1.0 },
		{ 0.5, 1.3 },
	};
	PolyMesh vase = mesh::build_lathe(&vase_prof, 32)!!;
	defer vase.free();

	@assert_valid_solid(&vase, 0);
	MeshInvariants inv_v = mesh::check_invariants(&vase);
	// 1 shared bottom pole + 4 rings * 32 = 129 vertices.
	test::eq(inv_v.verts, 1 + 4 * 32);
	test::eq_approx(inv_v.bounds.min.y, 0.0, delta: 1e-9);
	test::eq_approx(inv_v.bounds.max.y, 1.3, delta: 1e-9);

	// Reversed profile (top-to-bottom) must auto-correct to identical positive volume.
	Vec2d[5] vase_rev = {
		{ 0.5, 1.3 },
		{ 0.4, 1.0 },
		{ 0.7, 0.5 },
		{ 0.5, 0.0 },
		{ 0.0, 0.0 },
	};
	PolyMesh vase2 = mesh::build_lathe(&vase_rev, 32)!!;
	defer vase2.free();
	@assert_valid_solid(&vase2, 0);
	test::eq_approx(mesh::check_invariants(&vase2).volume, inv_v.volume, delta: 1e-9);

	// Torus-like closed square profile (genus == 1).
	Vec2d[5] torus_prof = {
		{ 1.5, -0.5 },
		{ 2.5, -0.5 },
		{ 2.5,  0.5 },
		{ 1.5,  0.5 },
		{ 1.5, -0.5 },
	};
	PolyMesh torus = mesh::build_lathe(&torus_prof, 48, 360.0, Axis.Y)!!;
	defer torus.free();
	@assert_valid_solid(&torus, 1);
	MeshInvariants inv_t = mesh::check_invariants(&torus);
	// Exact Pappus volume for R=2, square area=1 is 2*pi*R*A = 4*pi (within polygonization tolerance).
	double expected_torus_vol = 4.0 * math::PI;
	test::eq_approx(inv_t.volume, expected_torus_vol, delta: expected_torus_vol * 0.01);

	// Partial 180-degree revolve of an open cylinder profile must be watertight with half cylinder volume.
	Vec2d[2] cyl_prof = { { 1.0, 0.0 }, { 1.0, 2.0 } };
	PolyMesh half_cyl = mesh::build_lathe(&cyl_prof, 32, 180.0, Axis.Y)!!;
	defer half_cyl.free();
	@assert_valid_solid(&half_cyl, 0);
	double expected_half_vol = math::PI; // 0.5 * pi * r^2 * h = 0.5 * pi * 1 * 2
	test::eq_approx(mesh::check_invariants(&half_cyl).volume, expected_half_vol, delta: expected_half_vol * 0.01);

	// Partial 180-degree revolve of vase profile and closed torus profile.
	PolyMesh half_vase = mesh::build_lathe(&vase_prof, 24, 180.0, Axis.X)!!;
	defer half_vase.free();
	@assert_valid_solid(&half_vase, 0);
	test::eq_approx(mesh::check_invariants(&half_vase).volume, inv_v.volume * 0.5, delta: inv_v.volume * 0.02);

	PolyMesh half_torus = mesh::build_lathe(&torus_prof, 24, 180.0, Axis.Z)!!;
	defer half_torus.free();
	@assert_valid_solid(&half_torus, 0);
	test::eq_approx(mesh::check_invariants(&half_torus).volume, expected_torus_vol * 0.5, delta: expected_torus_vol * 0.02);

	// Invalid args.
	Vec2d[2] neg_r = { { -0.1, 0.0 }, { 1.0, 1.0 } };
	Vec2d[2] flat_disk = { { 0.0, 0.0 }, { 1.0, 0.0 } };
	test::@error(mesh::build_lathe(&neg_r, 16), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::build_lathe(&flat_disk, 16), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::build_lathe(&vase_prof, 2), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::build_lathe(&vase_prof, 257), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::build_lathe(&vase_prof, 16, 0.0), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::build_lathe(&vase_prof, 16, 361.0), mesh::INVALID_BUILDER_ARGS);
}

fn void test_loft_frustum_mixed_counts_and_closed_loop()
{
	// Tapered square frustum via build_loft_2d: bottom 2x2 (area 4), top 1x1 (area 1), height 3.
	// Exact frustum volume = h/3 * (A1 + A2 + sqrt(A1*A2)) = 1 * (4 + 1 + 2) = 7.0.
	Vec2d[4] sq_bot = { { -1, -1 }, { 1, -1 }, { 1, 1 }, { -1, 1 } };
	// Deliberately rotate & reverse the top ring to verify cyclic alignment and reversal handling.
	Vec2d[4] sq_top = { { 0.5, 0.5 }, { 0.5, -0.5 }, { -0.5, -0.5 }, { -0.5, 0.5 } };
	double[2] heights = { 0.0, 3.0 };
	Vec2d[][2] frustum_profs = { &sq_bot, &sq_top };

	PolyMesh frustum = mesh::build_loft_2d(&heights, &frustum_profs, Axis.Y)!!;
	defer frustum.free();
	@assert_valid_solid(&frustum, 0);
	MeshInvariants inv_f = mesh::check_invariants(&frustum);
	test::eq_approx(inv_f.volume, 7.0, delta: 1e-9);

	// Mixed-count loft: 4-point square to 8-point octagon.
	Vec2d[8] oct;
	for (int i = 0; i < 8; i++)
	{
		double a = (double)i * (2.0 * math::PI / 8.0);
		oct[i] = { math::cos(a), math::sin(a) };
	}
	Vec2d[][2] mixed_profs = { &sq_bot, &oct };
	double[2] mixed_h = { 0.0, 2.0 };
	PolyMesh mixed = mesh::build_loft_2d(&mixed_h, &mixed_profs, Axis.Y)!!;
	defer mixed.free();
	@assert_valid_solid(&mixed, 0);
	MeshInvariants inv_m = mesh::check_invariants(&mixed);
	test::eq_approx(inv_m.bounds.min.y, 0.0, delta: 1e-9);
	test::eq_approx(inv_m.bounds.max.y, 2.0, delta: 1e-9);

	// Concave L-shape lofted along Z verifies ear-clipped caps.
	Vec2d[6] l_bot = { { 0, 0 }, { 2, 0 }, { 2, 1 }, { 1, 1 }, { 1, 2 }, { 0, 2 } };
	Vec2d[6] l_top = { { 0, 0 }, { 2, 0 }, { 2, 1 }, { 1, 1 }, { 1, 2 }, { 0, 2 } };
	Vec2d[][2] l_profs = { &l_bot, &l_top };
	double[2] l_h = { -1.0, 1.0 };
	PolyMesh l_loft = mesh::build_loft_2d(&l_h, &l_profs, Axis.Z)!!;
	defer l_loft.free();
	@assert_valid_solid(&l_loft, 0);
	test::eq_approx(mesh::check_invariants(&l_loft).volume, 3.0 * 2.0, delta: 1e-9);

	// Closed 3D loft loop (16 rings arranged in a torus -> genus == 1).
	const sz RING_COUNT = 16;
	const sz TUBE_SEGS = 8;
	Vec3d[TUBE_SEGS][RING_COUNT] ring_storage;
	Vec3d[][RING_COUNT] ring_views;
	double major_r = 2.0;
	double minor_r = 0.4;
	for (sz i = 0; i < RING_COUNT; i++)
	{
		double u = (2.0 * math::PI * (double)i) / (double)RING_COUNT;
		Vec3d radial = { math::cos(u), 0.0, -math::sin(u) };
		Vec3d center = radial * major_r;
		for (sz j = 0; j < TUBE_SEGS; j++)
		{
			double v = (2.0 * math::PI * (double)j) / (double)TUBE_SEGS;
			ring_storage[i][j] = center + radial * (minor_r * math::cos(v)) + (Vec3d){ 0.0, minor_r * math::sin(v), 0.0 };
		}
		ring_views[i] = &ring_storage[i];
	}

	PolyMesh loop_mesh = mesh::build_loft(&ring_views, false, true)!!;
	defer loop_mesh.free();
	@assert_valid_solid(&loop_mesh, 1);

	// Invalid args.
	double[3] mismatch_h = { 0.0, 1.0, 2.0 };
	test::@error(mesh::build_loft_2d(&mismatch_h, &frustum_profs), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::build_loft(ring_views[:2], false, true), mesh::INVALID_BUILDER_ARGS);
}

fn void test_sweep_bezier_pipe_twisted_horn_and_closed_ring()
{
	// 12-gon circular cross-section.
	const sz CIRC_N = 12;
	Vec2d[CIRC_N] circle;
	for (sz i = 0; i < CIRC_N; i++)
	{
		double a = (2.0 * math::PI * (double)i) / (double)CIRC_N;
		circle[i] = { 0.2 * math::cos(a), 0.2 * math::sin(a) };
	}

	// Curved Bezier pipe sweeping over a vertical arch (exercises Bishop frame with zero gimbal flip).
	Vec3d[4] arch_ctrl = {
		{ 0.0, 0.0, 0.0 },
		{ 0.0, 3.0, 0.0 },
		{ 3.0, 3.0, 0.0 },
		{ 3.0, 0.0, 0.0 },
	};
	List {Vec3d} arch_path = mesh::eval_bezier(&arch_ctrl, 24)!!;
	defer arch_path.free();

	PolyMesh pipe = mesh::build_sweep(&circle, arch_path.array_view())!!;
	defer pipe.free();
	@assert_valid_solid(&pipe, 0);

	// Tapered and twisted horn (scale_end = 0.2, twist_deg = 180) with rectangular profile.
	Vec2d[4] rect_prof = { { -0.3, -0.15 }, { 0.3, -0.15 }, { 0.3, 0.15 }, { -0.3, 0.15 } };
	Vec3d[4] horn_ctrl = {
		{ 0.0, 0.0, 0.0 },
		{ 0.5, 1.0, 0.0 },
		{ 1.2, 2.0, 0.6 },
		{ 2.0, 2.5, 1.2 },
	};
	List {Vec3d} horn_path = mesh::eval_bezier(&horn_ctrl, 24)!!;
	defer horn_path.free();

	PolyMesh horn = mesh::build_sweep(&rect_prof, horn_path.array_view(), 0.2, 180.0, false)!!;
	defer horn.free();
	@assert_valid_solid(&horn, 0);

	// Verify end ring cross-section radius shrunk by 0.2 relative to start ring.
	Vec3d start_center = { 0, 0, 0 };
	Vec3d end_center = { 0, 0, 0 };
	sz last_base = (horn_path.len() - 1) * 4;
	for (sz k = 0; k < 4; k++)
	{
		start_center += horn.verts[k];
		end_center += horn.verts[last_base + k];
	}
	start_center *= 0.25;
	end_center *= 0.25;
	double r_start = (horn.verts[0] - start_center).length();
	double r_end = (horn.verts[last_base] - end_center).length();
	test::eq_approx(r_end / r_start, 0.2, delta: 1e-6);

	// Closed square ring sweep (4-point mitered frame -> genus == 1).
	Vec2d[4] sq_prof = { { -0.15, -0.15 }, { 0.15, -0.15 }, { 0.15, 0.15 }, { -0.15, 0.15 } };
	Vec3d[4] sq_path = {
		{ -1.0, 0.0, -1.0 },
		{  1.0, 0.0, -1.0 },
		{  1.0, 0.0,  1.0 },
		{ -1.0, 0.0,  1.0 },
	};
	PolyMesh sq_ring = mesh::build_sweep(&sq_prof, &sq_path, 1.0, 0.0, true)!!;
	defer sq_ring.free();
	@assert_valid_solid(&sq_ring, 1);

	// Closed non-planar 3D spline loop (tests Bishop holonomy closure -> genus == 1).
	Vec3d[4] wave_ctrl = {
		{  2.0,  0.4,  0.0 },
		{  0.0, -0.4,  2.0 },
		{ -2.0,  0.4,  0.0 },
		{  0.0, -0.4, -2.0 },
	};
	List {Vec3d} wave_path = mesh::eval_spline(&wave_ctrl, 32, true)!!;
	defer wave_path.free();
	PolyMesh wave_ring = mesh::build_sweep(&sq_prof, wave_path.array_view(), 1.0, 0.0, true)!!;
	defer wave_ring.free();
	@assert_valid_solid(&wave_ring, 1);

	// Invalid args.
	test::@error(mesh::build_sweep(&sq_prof, arch_path.array_view(), 0.0), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::build_sweep(&sq_prof, arch_path.array_view(), -1.0), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::build_sweep(&sq_prof, sq_path[:2], 1.0, 0.0, true), mesh::INVALID_BUILDER_ARGS);
}

fn void test_builders_tracking_allocator_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Vec3d[3] bctrl = { { 0, 0, 0 }, { 1, 2, 0 }, { 2, 0, 0 } };
		List {Vec3d} bp = mesh::eval_bezier(&bctrl, 16, &tracker)!!;
		defer bp.free();

		List {Vec3d} sp = mesh::eval_spline(&bctrl, 16, false, &tracker)!!;
		defer sp.free();

		Vec2d[4] outer = { { 0, 0 }, { 4, 0 }, { 4, 4 }, { 0, 4 } };
		Vec2d[4] hole = { { 1, 1 }, { 3, 1 }, { 3, 3 }, { 1, 3 } };
		Vec2d[][1] holes = { &hole };
		PolyMesh ex = mesh::build_extrude2d(&outer, 0.0, 1.0, &holes, Axis.Y, &tracker)!!;
		defer ex.free();

		Vec2d[4] vase_p = { { 0.0, 0.0 }, { 0.6, 0.0 }, { 0.8, 0.5 }, { 0.5, 1.0 } };
		PolyMesh la = mesh::build_lathe(&vase_p, 16, 360.0, Axis.Y, &tracker)!!;
		defer la.free();

		PolyMesh la_part = mesh::build_lathe(&vase_p, 16, 180.0, Axis.Y, &tracker)!!;
		defer la_part.free();

		Vec2d[4] top_p = { { 0.5, 0.5 }, { 3.5, 0.5 }, { 3.5, 3.5 }, { 0.5, 3.5 } };
		double[2] hs = { 0.0, 2.0 };
		Vec2d[][2] lps = { &outer, &top_p };
		PolyMesh lo = mesh::build_loft_2d(&hs, &lps, Axis.Y, true, &tracker)!!;
		defer lo.free();

		Vec2d[4] sw_p = { { -0.1, -0.1 }, { 0.1, -0.1 }, { 0.1, 0.1 }, { -0.1, 0.1 } };
		PolyMesh sw = mesh::build_sweep(&sw_p, bp.array_view(), 0.5, 90.0, false, &tracker)!!;
		defer sw.free();

		// Error paths must also free all intermediate allocations cleanly.
		Vec2d[2] bad_lathe = { { 0.0, 0.0 }, { 1.0, 0.0 } };
		test::@error(mesh::build_lathe(&bad_lathe, 8, 360.0, Axis.Y, &tracker), mesh::INVALID_BUILDER_ARGS);

		double[2] same_h = { 1.0, 1.0 };
		test::@error(mesh::build_loft_2d(&same_h, &lps, Axis.Y, true, &tracker), mesh::INVALID_BUILDER_ARGS);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_extrude2d_adversarial_holes_and_collinear()
{
	// 3 holes at the exact same height (genus == 3).
	Vec2d[4] long_wall = { { 0, 0 }, { 14, 0 }, { 14, 4 }, { 0, 4 } };
	Vec2d[4] w1 = { { 1, 1 }, { 3, 1 }, { 3, 3 }, { 1, 3 } };
	Vec2d[4] w2 = { { 6, 1 }, { 8, 1 }, { 8, 3 }, { 6, 3 } };
	Vec2d[4] w3 = { { 10, 1 }, { 12, 1 }, { 12, 3 }, { 10, 3 } };
	Vec2d[][3] three_holes = { &w1, &w2, &w3 };

	PolyMesh m3 = mesh::build_extrude2d(&long_wall, 0.0, 0.5, &three_holes, Axis.Z)!!;
	defer m3.free();
	@assert_valid_solid(&m3, 3);
	// Area = 56 - 3*4 = 44, depth = 0.5 => volume = 22.0.
	test::eq_approx(mesh::check_invariants(&m3).volume, 22.0, delta: 1e-9);

	// 2x2 grid of 4 holes (genus == 4).
	Vec2d[4] plate = { { 0, 0 }, { 10, 0 }, { 10, 10 }, { 0, 10 } };
	Vec2d[4] g1 = { { 1, 1 }, { 3, 1 }, { 3, 3 }, { 1, 3 } };
	Vec2d[4] g2 = { { 6, 1 }, { 8, 1 }, { 8, 3 }, { 6, 3 } };
	Vec2d[4] g3 = { { 1, 6 }, { 3, 6 }, { 3, 8 }, { 1, 8 } };
	Vec2d[4] g4 = { { 6, 6 }, { 8, 6 }, { 8, 8 }, { 6, 8 } };
	Vec2d[][4] grid_holes = { &g1, &g2, &g3, &g4 };

	PolyMesh m4 = mesh::build_extrude2d(&plate, 0.0, 1.0, &grid_holes, Axis.Y)!!;
	defer m4.free();
	@assert_valid_solid(&m4, 4);
	test::eq_approx(mesh::check_invariants(&m4).volume, 100.0 - 16.0, delta: 1e-9);

	// Concave L-shape outer with a hole whose rightward ray hits the L's reflex step.
	Vec2d[6] l_outer = { { 0, 0 }, { 6, 0 }, { 6, 2 }, { 3, 2 }, { 3, 6 }, { 0, 6 } };
	Vec2d[4] l_hole = { { 1, 1 }, { 2, 1 }, { 2, 4 }, { 1, 4 } };
	Vec2d[][1] l_holes = { &l_hole };

	PolyMesh ml = mesh::build_extrude2d(&l_outer, 0.0, 2.0, &l_holes, Axis.Z)!!;
	defer ml.free();
	@assert_valid_solid(&ml, 1);
	// L area = 6*6 - 3*4 = 24, hole area = 3 => net 21 * 2 = 42.
	test::eq_approx(mesh::check_invariants(&ml).volume, 42.0, delta: 1e-9);

	// Slanted diamond outer with slanted diamond hole (tests x >= m.x slanted ray crossing).
	Vec2d[4] d_outer = { { 0, -4 }, { 4, 0 }, { 0, 4 }, { -4, 0 } };
	Vec2d[4] d_hole = { { 0, -1 }, { 1, 0 }, { 0, 1 }, { -1, 0 } };
	Vec2d[][1] d_holes = { &d_hole };

	PolyMesh md = mesh::build_extrude2d(&d_outer, 0.0, 1.0, &d_holes, Axis.X)!!;
	defer md.free();
	@assert_valid_solid(&md, 1);
	// Outer diamond area = 32, inner = 2 => volume = 30.
	test::eq_approx(mesh::check_invariants(&md).volume, 30.0, delta: 1e-9);

	// Collinear midpoints + repeated closing vertex simplify cleanly with valid TriMesh.
	Vec2d[7] poly_collinear = {
		{ 0, 0 }, { 2, 0 }, { 4, 0 }, { 4, 4 }, { 2, 4 }, { 0, 4 }, { 0, 0 },
	};
	PolyMesh mc = mesh::build_extrude2d(&poly_collinear, 0.0, 1.0)!!;
	defer mc.free();
	@assert_valid_solid(&mc, 0);
	test::eq_approx(mesh::check_invariants(&mc).volume, 16.0, delta: 1e-9);

	TriMesh tm = mc.triangulate(mem);
	defer tm.free();
	test::gt(tm.indices.len(), 0);
	foreach (n : tm.normals)
	{
		test::eq_approx(n.length(), 1.0f, delta: 1e-5f);
	}
}

fn void test_lathe_adversarial_profiles()
{
	// Spindle with both endpoints at r == 0 (full 360 and partial 120).
	Vec2d[3] spindle = { { 0.0, 0.0 }, { 1.0, 1.0 }, { 0.0, 2.0 } };
	PolyMesh sp_full = mesh::build_lathe(&spindle, 32, 360.0)!!;
	defer sp_full.free();
	@assert_valid_solid(&sp_full, 0);

	PolyMesh sp_part = mesh::build_lathe(&spindle, 16, 120.0)!!;
	defer sp_part.free();
	@assert_valid_solid(&sp_part, 0);
	test::eq_approx(mesh::check_invariants(&sp_part).volume, mesh::check_invariants(&sp_full).volume / 3.0, delta: 0.05);

	// Hollow concave chalice profile (non-monotonic y) at 360 and 180 cutaway.
	Vec2d[9] chalice = {
		{ 0.0,  0.0  },
		{ 0.5,  0.0  },
		{ 0.5,  0.1  },
		{ 0.1,  0.15 },
		{ 0.1,  0.8  },
		{ 0.6,  1.5  },
		{ 0.5,  1.5  },
		{ 0.08, 0.9  },
		{ 0.0,  0.9  },
	};
	PolyMesh ch_full = mesh::build_lathe(&chalice, 24, 360.0)!!;
	defer ch_full.free();
	@assert_valid_solid(&ch_full, 0);

	PolyMesh ch_half = mesh::build_lathe(&chalice, 16, 180.0)!!;
	defer ch_half.free();
	@assert_valid_solid(&ch_half, 0);
	test::eq_approx(mesh::check_invariants(&ch_half).volume, mesh::check_invariants(&ch_full).volume * 0.5, delta: 0.05);

	// Axis-closed profile (closing edge lies on r == 0) at 360 and 180.
	Vec2d[5] axis_closed = {
		{ 0.0, 0.0 }, { 1.0, 0.0 }, { 1.0, 2.0 }, { 0.0, 2.0 }, { 0.0, 0.0 },
	};
	PolyMesh ac_full = mesh::build_lathe(&axis_closed, 32, 360.0)!!;
	defer ac_full.free();
	@assert_valid_solid(&ac_full, 0);

	PolyMesh ac_half = mesh::build_lathe(&axis_closed, 16, 180.0)!!;
	defer ac_half.free();
	@assert_valid_solid(&ac_half, 0);

	// Concave closed L-shaped torus profile at 360 (genus 1) and 180 (genus 0), minimal segs = 3.
	Vec2d[7] l_torus = {
		{ 1.5, 0.0 }, { 2.5, 0.0 }, { 2.5, 0.3 }, { 1.8, 0.3 }, { 1.8, 1.0 }, { 1.5, 1.0 }, { 1.5, 0.0 },
	};
	PolyMesh lt_full = mesh::build_lathe(&l_torus, 3, 360.0)!!;
	defer lt_full.free();
	@assert_valid_solid(&lt_full, 1);

	PolyMesh lt_half = mesh::build_lathe(&l_torus, 8, 180.0)!!;
	defer lt_half.free();
	@assert_valid_solid(&lt_half, 0);
}

fn void test_loft_adversarial_mixed_and_open()
{
	// 4 sections with mixed point counts: 3 -> 4 -> 6 -> 8 along X.
	Vec2d[3] tri = { { 1, 0 }, { -0.5, 0.866 }, { -0.5, -0.866 } };
	Vec2d[4] sq = { { 1, -1 }, { 1, 1 }, { -1, 1 }, { -1, -1 } };
	Vec2d[6] hex;
	for (int i = 0; i < 6; i++)
	{
		double a = (2.0 * math::PI * (double)i) / 6.0;
		hex[i] = { math::cos(a), math::sin(a) };
	}
	Vec2d[8] oct;
	for (int i = 0; i < 8; i++)
	{
		double a = (2.0 * math::PI * (double)i) / 8.0;
		oct[i] = { 0.8 * math::cos(a), 0.8 * math::sin(a) };
	}

	double[4] hx = { 0.0, 1.0, 2.0, 3.0 };
	Vec2d[][4] profs = { &tri, &sq, &hex, &oct };
	PolyMesh m = mesh::build_loft_2d(&hx, &profs, Axis.X)!!;
	defer m.free();
	@assert_valid_solid(&m, 0);

	// Open tube (closed_caps = false, closed_loop = false): clean 2-manifold with 2*4 boundary edges.
	double[2] h2 = { 0.0, 2.0 };
	Vec2d[][2] p2 = { &sq, &sq };
	PolyMesh tube = mesh::build_loft_2d(&h2, &p2, Axis.Y, false)!!;
	defer tube.free();
	MeshInvariants inv_t = mesh::check_invariants(&tube);
	test::eq(inv_t.boundary_edges, 8);
	test::eq(inv_t.non_manifold_edges, 0);
	test::eq(inv_t.consistent_winding, true);
	test::eq(inv_t.degenerate_faces, 0);

	// Minimal 3-ring closed loft loop (triangular torus -> genus == 1).
	Vec3d[4][3] tri_rings;
	Vec3d[][3] tri_views;
	for (sz i = 0; i < 3; i++)
	{
		double u = (2.0 * math::PI * (double)i) / 3.0;
		Vec3d rad = { math::cos(u), 0.0, -math::sin(u) };
		Vec3d c = rad * 2.0;
		tri_rings[i][0] = c + rad * 0.3 + (Vec3d){ 0, -0.3, 0 };
		tri_rings[i][1] = c + rad * 0.3 + (Vec3d){ 0,  0.3, 0 };
		tri_rings[i][2] = c - rad * 0.3 + (Vec3d){ 0,  0.3, 0 };
		tri_rings[i][3] = c - rad * 0.3 + (Vec3d){ 0, -0.3, 0 };
		tri_views[i] = &tri_rings[i];
	}
	PolyMesh tri_torus = mesh::build_loft(&tri_views, false, true)!!;
	defer tri_torus.free();
	@assert_valid_solid(&tri_torus, 1);
}

fn void test_sweep_adversarial_vertical_helix_twist_and_concave()
{
	// Straight vertical +Y and -Y paths (tangent parallel to canonical up vector).
	Vec2d[4] sq = { { -0.5, -0.5 }, { 0.5, -0.5 }, { 0.5, 0.5 }, { -0.5, 0.5 } };
	Vec3d[2] up_path = { { 0, 0, 0 }, { 0, 3, 0 } };
	Vec3d[2] down_path = { { 0, 3, 0 }, { 0, 0, 0 } };

	PolyMesh up = mesh::build_sweep(&sq, &up_path)!!;
	defer up.free();
	@assert_valid_solid(&up, 0);
	test::eq_approx(mesh::check_invariants(&up).volume, 3.0, delta: 1e-9);

	PolyMesh down = mesh::build_sweep(&sq, &down_path)!!;
	defer down.free();
	@assert_valid_solid(&down, 0);
	test::eq_approx(mesh::check_invariants(&down).volume, 3.0, delta: 1e-9);

	// 3D helix sweep with 360-degree twist.
	const sz HELIX_N = 32;
	Vec3d[HELIX_N] helix;
	for (sz i = 0; i < HELIX_N; i++)
	{
		double t = (double)i / (double)(HELIX_N - 1);
		double a = 2.0 * math::PI * t;
		helix[i] = { 1.5 * math::cos(a), 3.0 * t, 1.5 * math::sin(a) };
	}
	Vec2d[4] small_sq = { { -0.1, -0.1 }, { 0.1, -0.1 }, { 0.1, 0.1 }, { -0.1, 0.1 } };
	PolyMesh helix_m = mesh::build_sweep(&small_sq, &helix, 0.5, 360.0, false)!!;
	defer helix_m.free();
	@assert_valid_solid(&helix_m, 0);

	// Closed ring with 90-degree twist on 4-fold symmetric square profile (Moebius-like genus 1).
	const sz RING_N = 32;
	Vec3d[RING_N] circle_path;
	for (sz i = 0; i < RING_N; i++)
	{
		double a = (2.0 * math::PI * (double)i) / (double)RING_N;
		circle_path[i] = { 2.0 * math::cos(a), 0.0, 2.0 * math::sin(a) };
	}
	PolyMesh twisted_ring = mesh::build_sweep(&small_sq, &circle_path, 1.0, 90.0, true)!!;
	defer twisted_ring.free();
	@assert_valid_solid(&twisted_ring, 1);

	// Concave L-shaped profile swept along a curved 3D Bezier curve (ear-clipped tilted caps).
	Vec2d[6] l_prof = { { 0, 0 }, { 0.3, 0 }, { 0.3, 0.1 }, { 0.1, 0.1 }, { 0.1, 0.3 }, { 0, 0.3 } };
	Vec3d[4] curve_ctrl = { { 0, 0, 0 }, { 0, 1.5, 0.5 }, { 1.5, 2.0, 1.0 }, { 2.0, 0.5, 2.0 } };
	List {Vec3d} cpath = mesh::eval_bezier(&curve_ctrl, 20)!!;
	defer cpath.free();

	PolyMesh l_sweep = mesh::build_sweep(&l_prof, cpath.array_view())!!;
	defer l_sweep.free();
	@assert_valid_solid(&l_sweep, 0);
}

fn void test_lathe_hollow_concave_and_same_y_collar()
{
	// Pole-terminated concave barrel profile must remain watertight (genus 0) with zero rim cap at y = 0.8.
	Vec2d[6] hollow_barrel = {
		{ 0.0, 0.0 },
		{ 0.3, 0.0 },
		{ 0.3, 0.8 },
		{ 0.24, 0.8 },
		{ 0.24, 0.6 },
		{ 0.0, 0.6 },
	};
	int segs = 24;
	PolyMesh barrel = mesh::build_lathe(&hollow_barrel, segs, 360.0)!!;
	defer barrel.free();
	@assert_valid_solid(&barrel, 0);

	double expected_barrel_vol = segs * 0.5 * math::sin(2.0 * math::PI / (double)segs)
		* (0.3 * 0.3 * 0.8 - 0.24 * 0.24 * 0.2);
	test::eq_approx(mesh::check_invariants(&barrel).volume, expected_barrel_vol, delta: 1e-6);

	for (sz fi = 0; fi < barrel.faces.len(); fi++)
	{
		uint[] loop = barrel.face_indices(fi);
		Vec3d c = { 0.0, 0.0, 0.0 };
		bool all_rim = true;
		foreach (vi : loop)
		{
			Vec3d p = barrel.verts[vi];
			c += p;
			if (math::abs(p.y - 0.8) > 1e-6) all_rim = false;
		}
		c /= (double)loop.len;
		double r = math::sqrt(c.x * c.x + c.z * c.z);
		if (all_rim) test::ge(r, 0.23);
	}

	// Open hollow collar whose first and last points share the same Y (0.0) without repeating the first point.
	Vec2d[4] collar_prof = {
		{ 0.3, 0.0 },
		{ 0.3, 0.8 },
		{ 0.24, 0.8 },
		{ 0.24, 0.0 },
	};
	double expected_collar_vol = segs * 0.5 * math::sin(2.0 * math::PI / (double)segs)
		* (0.3 * 0.3 - 0.24 * 0.24) * 0.8;

	PolyMesh collar = mesh::build_lathe(&collar_prof, segs, 360.0)!!;
	defer collar.free();
	@assert_valid_solid(&collar, 1);
	test::eq_approx(mesh::check_invariants(&collar).volume, expected_collar_vol, delta: 1e-6);

	double inner_apothem = 0.24 * math::cos(math::PI / (double)segs);
	for (sz fi = 0; fi < collar.faces.len(); fi++)
	{
		uint[] loop = collar.face_indices(fi);
		Vec3d c = { 0.0, 0.0, 0.0 };
		foreach (vi : loop) c += collar.verts[vi];
		c /= (double)loop.len;
		double r = math::sqrt(c.x * c.x + c.z * c.z);
		test::ge(r, inner_apothem - 1e-6);
	}

	double expected_half_collar_vol = segs * 0.5 * math::sin(math::PI / (double)segs)
		* (0.3 * 0.3 - 0.24 * 0.24) * 0.8;
	PolyMesh half_collar = mesh::build_lathe(&collar_prof, segs, 180.0)!!;
	defer half_collar.free();
	@assert_valid_solid(&half_collar, 0);
	test::eq_approx(mesh::check_invariants(&half_collar).volume, expected_half_collar_vol, delta: 1e-6);
}
