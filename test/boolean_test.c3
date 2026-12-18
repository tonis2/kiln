module kiln_boolean_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

macro MeshInvariants @assert_valid_manifold(PolyMesh* m)
{
	MeshInvariants inv = mesh::check_invariants(m);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.boundary_edges, (sz)0);
	test::eq(inv.non_manifold_edges, (sz)0);
	test::eq(inv.nan_verts, (sz)0);
	test::eq(inv.degenerate_faces, (sz)0);
	return inv;
}

// --- 1. Basic overlapping boxes ---

fn void test_box_union_overlapping()
{
	PolyMesh a = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer a.free();
	PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer b.free();
	mesh::op_move(&b, 0.5, 0.0, 0.0);

	PolyMesh out = mesh::op_bool_union(&a, &b)!!;
	defer out.free();

	MeshInvariants inv = @assert_valid_manifold(&out);
	test::eq(inv.genus, 0);
	test::eq_approx(inv.volume, 1.5, delta: 1e-7);
	test::eq_approx(inv.surface_area, 8.0, delta: 1e-7);
}

fn void test_box_subtract_overlapping()
{
	PolyMesh a = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer a.free();
	PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer b.free();
	mesh::op_move(&b, 0.5, 0.2, 0.3);

	// Overlap box: 0.5 x 0.8 x 0.7 = 0.28.
	PolyMesh out = mesh::op_bool_subtract(&a, &b)!!;
	defer out.free();

	MeshInvariants inv = @assert_valid_manifold(&out);
	test::eq(inv.genus, 0);
	test::eq_approx(inv.volume, 1.0 - 0.28, delta: 1e-7);
}

fn void test_box_intersect_overlapping()
{
	PolyMesh a = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer a.free();
	PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer b.free();
	mesh::op_move(&b, 0.5, 0.2, 0.3);

	PolyMesh out = mesh::op_bool_intersect(&a, &b)!!;
	defer out.free();

	MeshInvariants inv = @assert_valid_manifold(&out);
	test::eq(inv.genus, 0);
	test::eq(inv.faces, (sz)6);
	test::eq_approx(inv.volume, 0.28, delta: 1e-7);
}

// --- 2. Coplanar face torture tests ---

fn void test_coplanar_flush_union_side_by_side()
{
	PolyMesh a = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer a.free();
	mesh::op_move(&a, 0.5, 0.5, 0.5); // [0,1] x [0,1] x [0,1]

	PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer b.free();
	mesh::op_move(&b, 1.5, 0.5, 0.5); // [1,2] x [0,1] x [0,1]

	PolyMesh out = mesh::op_bool_union(&a, &b)!!;
	defer out.free();

	MeshInvariants inv = @assert_valid_manifold(&out);
	test::eq(inv.genus, 0);
	test::eq(inv.faces, (sz)6);
	test::eq(inv.verts, (sz)8);
	test::eq_approx(inv.volume, 2.0, delta: 1e-7);
	test::eq_approx(inv.surface_area, 10.0, delta: 1e-7);
	foreach (f : out.faces) test::eq(f.count, (sz)4);
}

fn void test_coplanar_flush_subtract_side_by_side()
{
	PolyMesh a = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer a.free();
	mesh::op_move(&a, 0.5, 0.5, 0.5);

	PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer b.free();
	mesh::op_move(&b, 1.5, 0.5, 0.5);

	PolyMesh out = mesh::op_bool_subtract(&a, &b)!!;
	defer out.free();

	MeshInvariants inv = @assert_valid_manifold(&out);
	test::eq(inv.genus, 0);
	test::eq(inv.faces, (sz)6);
	test::eq_approx(inv.volume, 1.0, delta: 1e-7);
}

fn void test_coplanar_flush_intersect_side_by_side()
{
	PolyMesh a = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer a.free();
	mesh::op_move(&a, 0.5, 0.5, 0.5);

	PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer b.free();
	mesh::op_move(&b, 1.5, 0.5, 0.5);

	PolyMesh out = mesh::op_bool_intersect(&a, &b)!!;
	defer out.free();

	test::eq(out.faces.len(), (sz)0);
}

fn void test_coplanar_l_notch_cut()
{
	// Base [0,2]^3 minus [1,2] x [1,2] x [0,2] shares 4 coplanar planes (+X, +Y, +Z, -Z).
	PolyMesh base = mesh::prim_box(2.0, 2.0, 2.0)!!;
	defer base.free();
	mesh::op_move(&base, 1.0, 1.0, 1.0);

	PolyMesh notch = mesh::prim_box(1.0, 1.0, 2.0)!!;
	defer notch.free();
	mesh::op_move(&notch, 1.5, 1.5, 1.0);

	PolyMesh out = mesh::op_bool_subtract(&base, &notch)!!;
	defer out.free();

	MeshInvariants inv = @assert_valid_manifold(&out);
	test::eq(inv.genus, 0);
	test::eq_approx(inv.volume, 6.0, delta: 1e-7);
	test::eq_approx(inv.surface_area, 22.0, delta: 1e-7);
}

fn void test_coplanar_step_cut_aligned()
{
	// Base [-1,1] x [0,1] x [-1,1] minus [0,1] x [0.5,1] x [-1,1].
	PolyMesh base = mesh::prim_box(2.0, 1.0, 2.0)!!;
	defer base.free();
	mesh::op_move(&base, 0.0, 0.5, 0.0);

	PolyMesh step = mesh::prim_box(1.0, 0.5, 2.0)!!;
	defer step.free();
	mesh::op_move(&step, 0.5, 0.75, 0.0);

	PolyMesh out = mesh::op_bool_subtract(&base, &step)!!;
	defer out.free();

	MeshInvariants inv = @assert_valid_manifold(&out);
	test::eq(inv.genus, 0);
	test::eq_approx(inv.volume, 3.0, delta: 1e-7);
}

fn void test_coplanar_window_slot_shared_front_back()
{
	// Wall [-1,1] x [-1,1] x [-0.5,0.5] minus slot [-0.4,0.4] x [-0.4,0.4] x [-0.5,0.5].
	PolyMesh wall = mesh::prim_box(2.0, 2.0, 1.0)!!;
	defer wall.free();
	PolyMesh slot = mesh::prim_box(0.8, 0.8, 1.0)!!;
	defer slot.free();

	PolyMesh out = mesh::op_bool_subtract(&wall, &slot)!!;
	defer out.free();

	MeshInvariants inv = @assert_valid_manifold(&out);
	test::eq(inv.genus, 1);
	test::eq_approx(inv.volume, 4.0 - 0.64, delta: 1e-7);
}

fn void test_coplanar_identical_boxes()
{
	PolyMesh a = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer a.free();
	PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer b.free();

	PolyMesh u = mesh::op_bool_union(&a, &b)!!;
	defer u.free();
	MeshInvariants inv_u = @assert_valid_manifold(&u);
	test::eq(inv_u.faces, (sz)6);
	test::eq_approx(inv_u.volume, 1.0, delta: 1e-7);

	PolyMesh inter = mesh::op_bool_intersect(&a, &b)!!;
	defer inter.free();
	MeshInvariants inv_i = @assert_valid_manifold(&inter);
	test::eq(inv_i.faces, (sz)6);
	test::eq_approx(inv_i.volume, 1.0, delta: 1e-7);

	PolyMesh diff = mesh::op_bool_subtract(&a, &b)!!;
	defer diff.free();
	test::eq(diff.faces.len(), (sz)0);
}

fn void test_coplanar_half_overlapping_slab()
{
	// `box(2,1,2) | cut(box(1,1,1))` sharing BOTH top & bottom planes (`y = ±0.5`).
	PolyMesh slab = mesh::prim_box(2.0, 1.0, 2.0)!!;
	defer slab.free();

	// Centered cut (shares top & bottom, opens genus-1 square hole).
	PolyMesh c1 = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer c1.free();
	PolyMesh out1 = mesh::op_bool_subtract(&slab, &c1)!!;
	defer out1.free();
	MeshInvariants inv1 = @assert_valid_manifold(&out1);
	test::eq(inv1.genus, 1);
	test::eq_approx(inv1.volume, 3.0, delta: 1e-7);

	// Edge-straddling half-overlap cut (shares top & bottom, cuts a 0.5 x 1 x 1 bite from +X edge).
	PolyMesh c2 = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer c2.free();
	mesh::op_move(&c2, 1.0, 0.0, 0.0);
	PolyMesh out2 = mesh::op_bool_subtract(&slab, &c2)!!;
	defer out2.free();
	MeshInvariants inv2 = @assert_valid_manifold(&out2);
	test::eq(inv2.genus, 0);
	test::eq_approx(inv2.volume, 3.5, delta: 1e-7);
}

// --- 3. Cylinder-in-box holes & flanges ---

fn void test_cyl_through_hole_in_box()
{
	PolyMesh plate = mesh::prim_box(2.0, 0.4, 2.0)!!;
	defer plate.free();
	PolyMesh hole = mesh::prim_cyl(0.3, 1.0, 24, Y)!!;
	defer hole.free();

	double cyl_vol = mesh::check_invariants(&hole).volume;
	double expected_cut = cyl_vol * (0.4 / 1.0);

	PolyMesh out = mesh::op_bool_subtract(&plate, &hole)!!;
	defer out.free();

	MeshInvariants inv = @assert_valid_manifold(&out);
	test::eq(inv.genus, 1);
	test::eq_approx(inv.volume, 1.6 - expected_cut, delta: 1e-5);
}

fn void test_cyl_flush_caps_through_hole()
{
	// Cylinder caps are exactly coplanar with top and bottom of the box!
	PolyMesh plate = mesh::prim_box(2.0, 0.4, 2.0)!!;
	defer plate.free();
	PolyMesh hole = mesh::prim_cyl(0.3, 0.4, 24, Y)!!;
	defer hole.free();

	double expected_cut = mesh::check_invariants(&hole).volume;

	PolyMesh out = mesh::op_bool_subtract(&plate, &hole)!!;
	defer out.free();

	MeshInvariants inv = @assert_valid_manifold(&out);
	test::eq(inv.genus, 1);
	test::eq_approx(inv.volume, 1.6 - expected_cut, delta: 1e-5);
}

fn void test_cyl_blind_recessed_pocket()
{
	PolyMesh block = mesh::prim_box(2.0, 1.0, 2.0)!!;
	defer block.free();
	PolyMesh pocket = mesh::prim_cyl(0.4, 0.8, 24, Y)!!;
	defer pocket.free();
	// Top of block is y = +0.5; pocket spans y in [0.0, 0.8], cutting depth 0.5.
	mesh::op_move(&pocket, 0.0, 0.4, 0.0);

	double expected_cut = mesh::check_invariants(&pocket).volume * (0.5 / 0.8);

	PolyMesh out = mesh::op_bool_subtract(&block, &pocket)!!;
	defer out.free();

	MeshInvariants inv = @assert_valid_manifold(&out);
	test::eq(inv.genus, 0);
	test::eq_approx(inv.volume, 4.0 - expected_cut, delta: 1e-5);
}

fn void test_cyl_horizontal_cross_bores()
{
	PolyMesh block = mesh::prim_box(2.0, 2.0, 2.0)!!;
	defer block.free();

	PolyMesh bore_x = mesh::prim_cyl(0.35, 3.0, 20, X)!!;
	defer bore_x.free();

	PolyMesh bore_z = mesh::prim_cyl(0.35, 3.0, 20, Z)!!;
	defer bore_z.free();

	PolyMesh step1 = mesh::op_bool_subtract(&block, &bore_x)!!;
	defer step1.free();
	MeshInvariants inv1 = @assert_valid_manifold(&step1);
	test::eq(inv1.genus, 1);

	PolyMesh step2 = mesh::op_bool_subtract(&step1, &bore_z)!!;
	defer step2.free();
	MeshInvariants inv2 = @assert_valid_manifold(&step2);
	// Two orthogonal intersecting tunnels produce 4 openings joined internally -> genus 3.
	test::eq(inv2.genus, 3);
	test::lt(inv2.volume, inv1.volume);
	test::gt(inv2.volume, 6.0);
}

fn void test_cyl_union_boss_on_box()
{
	PolyMesh plate = mesh::prim_box(2.0, 0.4, 2.0)!!;
	defer plate.free();
	PolyMesh boss = mesh::prim_cyl(0.4, 1.0, 24, Y)!!;
	defer boss.free();

	double boss_vol = mesh::check_invariants(&boss).volume;
	double expected = 1.6 + boss_vol * (0.6 / 1.0);

	PolyMesh out = mesh::op_bool_union(&plate, &boss)!!;
	defer out.free();

	MeshInvariants inv = @assert_valid_manifold(&out);
	test::eq(inv.genus, 0);
	test::eq_approx(inv.volume, expected, delta: 1e-5);
}

// --- 4. Curved-on-curved CSG ---

fn void test_perp_cylinders_t_pipe_union()
{
	PolyMesh main_pipe = mesh::prim_cyl(0.4, 2.0, 20, Y)!!;
	defer main_pipe.free();
	PolyMesh branch = mesh::prim_cyl(0.32, 1.2, 18, X)!!;
	defer branch.free();
	mesh::op_move(&branch, 0.6, 0.0, 0.0);

	PolyMesh out = mesh::op_bool_union(&main_pipe, &branch)!!;
	defer out.free();

	MeshInvariants inv = @assert_valid_manifold(&out);
	test::eq(inv.genus, 0);
	double v_main = mesh::check_invariants(&main_pipe).volume;
	double v_branch = mesh::check_invariants(&branch).volume;
	test::gt(inv.volume, v_main);
	test::lt(inv.volume, v_main + v_branch);
}

fn void test_perp_cylinders_cross_pipe_equal_radius()
{
	PolyMesh cy = mesh::prim_cyl(0.4, 2.0, 20, Y)!!;
	defer cy.free();
	PolyMesh cx = mesh::prim_cyl(0.4, 2.0, 20, X)!!;
	defer cx.free();

	PolyMesh out = mesh::op_bool_union(&cy, &cx)!!;
	defer out.free();

	MeshInvariants inv = @assert_valid_manifold(&out);
	test::eq(inv.genus, 0);
	// Analytic bicylinder (Steinmetz) intersection volume = (16/3) * r^3.
	double v_cy = mesh::check_invariants(&cy).volume;
	double v_cx = mesh::check_invariants(&cx).volume;
	double steinmetz = (16.0 / 3.0) * 0.4 * 0.4 * 0.4;
	test::eq_approx(inv.volume, v_cy + v_cx - steinmetz, delta: 0.03);
}

fn void test_perp_cylinders_hollow_t_bore()
{
	PolyMesh outer_y = mesh::prim_cyl(0.5, 2.0, 20, Y)!!;
	defer outer_y.free();
	PolyMesh outer_x = mesh::prim_cyl(0.45, 1.4, 18, X)!!;
	defer outer_x.free();
	mesh::op_move(&outer_x, 0.7, 0.0, 0.0);

	PolyMesh shell = mesh::op_bool_union(&outer_y, &outer_x)!!;
	defer shell.free();
	@assert_valid_manifold(&shell);

	PolyMesh bore_y = mesh::prim_cyl(0.3, 2.4, 20, Y)!!;
	defer bore_y.free();
	PolyMesh bore_x = mesh::prim_cyl(0.25, 1.8, 18, X)!!;
	defer bore_x.free();
	mesh::op_move(&bore_x, 0.9, 0.0, 0.0);

	PolyMesh bored1 = mesh::op_bool_subtract(&shell, &bore_y)!!;
	defer bored1.free();
	MeshInvariants inv1 = @assert_valid_manifold(&bored1);
	test::eq(inv1.genus, 1);

	PolyMesh bored2 = mesh::op_bool_subtract(&bored1, &bore_x)!!;
	defer bored2.free();
	MeshInvariants inv2 = @assert_valid_manifold(&bored2);
	// Three open pipe ends meeting at one central junction -> genus 2.
	test::eq(inv2.genus, 2);
	test::lt(inv2.volume, inv1.volume);
}

fn void test_sphere_minus_box_and_box_minus_sphere()
{
	// Sphere minus box slicing off one side.
	PolyMesh sp = mesh::prim_sphere(1.0, 20, 14)!!;
	defer sp.free();
	PolyMesh box = mesh::prim_box(1.5, 2.5, 2.5)!!;
	defer box.free();
	mesh::op_move(&box, 0.75, 0.0, 0.0); // x in [0, 1.5] cuts exact +X hemisphere

	double sp_vol = mesh::check_invariants(&sp).volume;
	PolyMesh hemi = mesh::op_bool_subtract(&sp, &box)!!;
	defer hemi.free();
	MeshInvariants inv_h = @assert_valid_manifold(&hemi);
	test::eq(inv_h.genus, 0);
	test::eq_approx(inv_h.volume, sp_vol * 0.5, delta: 1e-4);

	// Box minus sphere creating a spherical dimple on top.
	PolyMesh block = mesh::prim_box(2.0, 2.0, 2.0)!!;
	defer block.free();
	PolyMesh dimple_sp = mesh::prim_sphere(0.6, 20, 14)!!;
	defer dimple_sp.free();
	mesh::op_move(&dimple_sp, 0.0, 1.0, 0.0); // centered on top face y = 1.0

	double dsp_vol = mesh::check_invariants(&dimple_sp).volume;
	PolyMesh dimpled = mesh::op_bool_subtract(&block, &dimple_sp)!!;
	defer dimpled.free();
	MeshInvariants inv_d = @assert_valid_manifold(&dimpled);
	test::eq(inv_d.genus, 0);
	test::eq_approx(inv_d.volume, 8.0 - 0.5 * dsp_vol, delta: 1e-4);
}

fn void test_box_intersect_sphere_rounded_dice()
{
	PolyMesh box = mesh::prim_box(1.5, 1.5, 1.5)!!;
	defer box.free();
	PolyMesh sp = mesh::prim_sphere(0.95, 20, 14)!!;
	defer sp.free();

	PolyMesh dice = mesh::op_bool_intersect(&box, &sp)!!;
	defer dice.free();

	MeshInvariants inv = @assert_valid_manifold(&dice);
	test::eq(inv.genus, 0);
	double v_box = mesh::check_invariants(&box).volume;
	double v_sp = mesh::check_invariants(&sp).volume;
	test::lt(inv.volume, v_box);
	test::lt(inv.volume, v_sp);
	test::gt(inv.volume, 2.5);
}

fn void test_torus_minus_box()
{
	PolyMesh torus = mesh::prim_torus(1.0, 0.3, 24, 12, Y)!!;
	defer torus.free();
	PolyMesh cutter = mesh::prim_box(1.5, 1.2, 3.0)!!;
	defer cutter.free();
	mesh::op_move(&cutter, 0.75, 0.0, 0.0); // chops +X half of torus into a C-ring

	double torus_vol = mesh::check_invariants(&torus).volume;
	PolyMesh cring = mesh::op_bool_subtract(&torus, &cutter)!!;
	defer cring.free();

	MeshInvariants inv = @assert_valid_manifold(&cring);
	test::eq(inv.genus, 0);
	test::eq_approx(inv.volume, torus_vol * 0.5, delta: 1e-3);
}

// --- 5. Multi-hole batch chunking (`op_bool_batch`) ---

fn void test_batch_flange_8_bolt_holes()
{
	PolyMesh flange = mesh::prim_cyl(2.0, 0.3, 32, Y)!!;
	defer flange.free();
	PolyMesh bolt = mesh::prim_cyl(0.15, 0.8, 16, Y)!!;
	defer bolt.free();

	double flange_vol = mesh::check_invariants(&flange).volume;
	double one_hole_vol = mesh::check_invariants(&bolt).volume * (0.3 / 0.8);

	Vec3d[8] offsets;
	for (int i = 0; i < 8; i++)
	{
		double ang = (2.0 * math::PI * (double)i) / 8.0;
		offsets[i] = { 1.4 * math::cos(ang), 0.0, 1.4 * math::sin(ang) };
	}

	PolyMesh out = mesh::op_bool_batch(&flange, &bolt, offsets[..], SUBTRACT)!!;
	defer out.free();

	MeshInvariants inv = @assert_valid_manifold(&out);
	test::eq(inv.genus, 8);
	test::eq_approx(inv.volume, flange_vol - 8.0 * one_hole_vol, delta: 1e-4);
}

fn void test_batch_overlapping_cutters_multi_chunk()
{
	PolyMesh block = mesh::prim_box(4.0, 1.0, 2.0)!!;
	defer block.free();
	PolyMesh cutter = mesh::prim_box(1.0, 1.6, 1.0)!!;
	defer cutter.free();

	// Four overlapping slots along X: x in [-1.5, 1.5] total width 3.0 -> forces >= 2 disjoint batches.
	Vec3d[4] offsets = {
		{ -1.0, 0.0, 0.0 },
		{ -0.4, 0.0, 0.0 },
		{  0.4, 0.0, 0.0 },
		{  1.0, 0.0, 0.0 },
	};

	PolyMesh out = mesh::op_bool_batch(&block, &cutter, offsets[..], SUBTRACT)!!;
	defer out.free();

	MeshInvariants inv = @assert_valid_manifold(&out);
	// Merged slot spans x in [-1.5, 1.5] (width 3.0), z in [-0.5, 0.5] (depth 1.0), y in [-0.5, 0.5] (h 1.0).
	test::eq(inv.genus, 1);
	test::eq_approx(inv.volume, 8.0 - 3.0, delta: 1e-6);
}

fn void test_batch_3x2_window_grid_wall()
{
	PolyMesh wall = mesh::prim_box(6.0, 4.0, 0.4)!!;
	defer wall.free();
	PolyMesh win = mesh::prim_box(0.8, 0.8, 1.0)!!;
	defer win.free();

	Vec3d[6] offsets = {
		{ -1.8, -0.9, 0.0 },
		{  0.0, -0.9, 0.0 },
		{  1.8, -0.9, 0.0 },
		{ -1.8,  0.9, 0.0 },
		{  0.0,  0.9, 0.0 },
		{  1.8,  0.9, 0.0 },
	};

	PolyMesh out = mesh::op_bool_batch(&wall, &win, offsets[..], SUBTRACT)!!;
	defer out.free();

	MeshInvariants inv = @assert_valid_manifold(&out);
	test::eq(inv.genus, 6);
	test::eq_approx(inv.volume, 9.6 - 6.0 * (0.8 * 0.8 * 0.4), delta: 1e-6);
}

fn void test_batch_empty_offsets_and_union_bosses()
{
	PolyMesh plate = mesh::prim_box(3.0, 0.4, 3.0)!!;
	defer plate.free();
	PolyMesh boss = mesh::prim_box(0.4, 0.8, 0.4)!!;
	defer boss.free();

	Vec3d[] empty_offs = {};
	PolyMesh cloned = mesh::op_bool_batch(&plate, &boss, empty_offs, SUBTRACT)!!;
	defer cloned.free();
	test::eq(cloned.faces.len(), plate.faces.len());
	test::eq_approx(mesh::check_invariants(&cloned).volume, 3.6, delta: 1e-9);

	Vec3d[4] offs = {
		{ -0.8, 0.4, -0.8 },
		{  0.8, 0.4, -0.8 },
		{ -0.8, 0.4,  0.8 },
		{  0.8, 0.4,  0.8 },
	};
	PolyMesh studded = mesh::op_bool_batch(&plate, &boss, offs[..], UNION)!!;
	defer studded.free();
	MeshInvariants inv = @assert_valid_manifold(&studded);
	test::eq(inv.genus, 0);
	// Each boss extends from y = 0.0 to y = 0.8; top 0.6 protrudes above plate top y = 0.2.
	test::eq_approx(inv.volume, 3.6 + 4.0 * (0.4 * 0.6 * 0.4), delta: 1e-6);
}

// --- 6. Nested hollow shell, chained ops, multi-material, downstream bevel ---

fn void test_nested_hollow_shell()
{
	PolyMesh outer = mesh::prim_box(2.0, 2.0, 2.0)!!;
	defer outer.free();
	PolyMesh inner = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer inner.free();

	PolyMesh hollow = mesh::op_bool_subtract(&outer, &inner)!!;
	defer hollow.free();

	MeshInvariants inv = @assert_valid_manifold(&hollow);
	test::eq(inv.genus, 0);
	test::eq_approx(inv.volume, 7.0, delta: 1e-7);
	test::eq_approx(inv.surface_area, 30.0, delta: 1e-7);
}

fn void test_chained_union_then_subtract()
{
	PolyMesh a = mesh::prim_box(2.0, 0.6, 1.0)!!;
	defer a.free();
	PolyMesh b = mesh::prim_box(1.0, 0.6, 2.0)!!;
	defer b.free();
	PolyMesh c = mesh::prim_cyl(0.25, 1.2, 20, Y)!!;
	defer c.free();

	PolyMesh ab = mesh::op_bool_union(&a, &b)!!;
	defer ab.free();
	MeshInvariants inv_ab = @assert_valid_manifold(&ab);
	test::eq_approx(inv_ab.volume, 1.8, delta: 1e-6);

	PolyMesh abc = mesh::op_bool_subtract(&ab, &c)!!;
	defer abc.free();
	MeshInvariants inv_abc = @assert_valid_manifold(&abc);
	test::eq(inv_abc.genus, 1);
	double cut_vol = mesh::check_invariants(&c).volume * (0.6 / 1.2);
	test::eq_approx(inv_abc.volume, 1.8 - cut_vol, delta: 1e-5);
}

fn void test_multi_material_preservation()
{
	PolyMesh block = mesh::prim_box(2.0, 0.5, 2.0)!!;
	defer block.free();
	block.set_material((MatId)1);

	PolyMesh cyl = mesh::prim_cyl(0.3, 1.0, 24, Y)!!;
	defer cyl.free();
	cyl.set_material((MatId)2);

	PolyMesh out = mesh::op_bool_subtract(&block, &cyl)!!;
	defer out.free();
	MeshInvariants inv = @assert_valid_manifold(&out);
	test::eq(inv.genus, 1);

	double area_mat1 = 0.0;
	double area_mat2 = 0.0;
	sz count_mat1 = 0;
	sz count_mat2 = 0;

	for (sz fi = 0; fi < out.faces.len(); fi++)
	{
		MatId m = out.faces[fi].material;
		double area = out.face_area(fi);
		if (m == (MatId)1)
		{
			area_mat1 += area;
			count_mat1++;
		}
		else if (m == (MatId)2)
		{
			area_mat2 += area;
			count_mat2++;
		}
		else
		{
			test::eq(m, (MatId)1); // unexpected material id
		}
	}

	test::gt(count_mat1, (sz)0);
	test::gt(count_mat2, (sz)0);
	// Inner bore wall area = 24 * chord * 0.5 = 24 * (2 * 0.3 * sin(pi/24)) * 0.5.
	double expected_wall = 24.0 * (2.0 * 0.3 * math::sin(math::PI / 24.0)) * 0.5;
	test::eq_approx(area_mat2, expected_wall, delta: 1e-5);
	test::gt(area_mat1, 10.0);
}

fn void test_boolean_to_bevel_l_bracket()
{
	PolyMesh base = mesh::prim_box(2.0, 2.0, 1.0)!!;
	defer base.free();
	mesh::op_move(&base, 1.0, 1.0, 0.5);

	PolyMesh notch = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer notch.free();
	mesh::op_move(&notch, 1.5, 1.5, 0.5);

	PolyMesh bracket = mesh::op_bool_subtract(&base, &notch)!!;
	defer bracket.free();
	MeshInvariants inv_b = @assert_valid_manifold(&bracket);
	test::eq(inv_b.genus, 0);
	test::eq_approx(inv_b.volume, 3.0, delta: 1e-7);

	EdgeSelector sharp = { .kind = SHARP, .sharp_deg = 30.0 };
	PolyMesh beveled = mesh::op_bevel_edges(&bracket, sharp, 0.03, 2)!!;
	defer beveled.free();

	MeshInvariants inv_bev = @assert_valid_manifold(&beveled);
	test::eq(inv_bev.genus, 0);
	test::lt(inv_bev.volume, inv_b.volume);
	test::gt(inv_bev.volume, 2.9);
}

fn void test_rotated_arbitrary_angle_inclusion_exclusion()
{
	PolyMesh a = mesh::prim_box(1.4, 1.1, 0.9)!!;
	defer a.free();
	mesh::op_rot(&a, 27.0, 41.0, 19.0);

	PolyMesh b = mesh::prim_box(1.2, 1.3, 1.0)!!;
	defer b.free();
	mesh::op_rot(&b, -33.0, 52.0, 11.0);
	mesh::op_move(&b, 0.35, -0.2, 0.25);

	double va = mesh::check_invariants(&a).volume;
	double vb = mesh::check_invariants(&b).volume;

	PolyMesh u = mesh::op_bool_union(&a, &b)!!;
	defer u.free();
	MeshInvariants inv_u = @assert_valid_manifold(&u);

	PolyMesh s = mesh::op_bool_subtract(&a, &b)!!;
	defer s.free();
	MeshInvariants inv_s = @assert_valid_manifold(&s);

	PolyMesh inter = mesh::op_bool_intersect(&a, &b)!!;
	defer inter.free();
	MeshInvariants inv_i = @assert_valid_manifold(&inter);

	// Exact inclusion-exclusion identities:
	test::eq_approx(inv_u.volume + inv_i.volume, va + vb, delta: 1e-7);
	test::eq_approx(inv_s.volume + inv_i.volume, va, delta: 1e-7);
}

// --- 7. Disjoint fast path, containment, options, errors, primitives, TrackingAllocator ---

fn void test_disjoint_fast_path()
{
	PolyMesh a = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer a.free();
	a.smooth_shading = false;
	a.smooth_angle_deg = 25.0f;
	a.pivot = { 0.1, 0.2, 0.3 };

	PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer b.free();
	mesh::op_move(&b, 5.0, 0.0, 0.0);

	PolyMesh u = mesh::op_bool_union(&a, &b)!!;
	defer u.free();
	MeshInvariants inv_u = @assert_valid_manifold(&u);
	test::eq_approx(inv_u.volume, 2.0, delta: 1e-9);
	test::eq(u.smooth_shading, false);
	test::eq_approx(u.pivot.x, 0.1, delta: 1e-9);

	PolyMesh s = mesh::op_bool_subtract(&a, &b)!!;
	defer s.free();
	MeshInvariants inv_s = @assert_valid_manifold(&s);
	test::eq_approx(inv_s.volume, 1.0, delta: 1e-9);
	test::eq(s.faces.len(), (sz)6);

	PolyMesh inter = mesh::op_bool_intersect(&a, &b)!!;
	defer inter.free();
	test::eq(inter.faces.len(), (sz)0);
	test::eq(inter.smooth_shading, false);
	test::eq_approx(inter.smooth_angle_deg, 25.0f, delta: 1e-6);
	test::eq_approx(inter.pivot.z, 0.3, delta: 1e-9);
}

fn void test_containment_a_inside_b()
{
	PolyMesh small = mesh::prim_box(0.5, 0.5, 0.5)!!;
	defer small.free();
	PolyMesh big = mesh::prim_box(2.0, 2.0, 2.0)!!;
	defer big.free();

	PolyMesh u = mesh::op_bool_union(&small, &big)!!;
	defer u.free();
	MeshInvariants inv_u = @assert_valid_manifold(&u);
	test::eq_approx(inv_u.volume, 8.0, delta: 1e-7);

	PolyMesh s = mesh::op_bool_subtract(&small, &big)!!;
	defer s.free();
	test::eq(s.faces.len(), (sz)0);

	PolyMesh inter = mesh::op_bool_intersect(&small, &big)!!;
	defer inter.free();
	MeshInvariants inv_i = @assert_valid_manifold(&inter);
	test::eq_approx(inv_i.volume, 0.125, delta: 1e-7);
}

fn void test_containment_b_inside_a()
{
	PolyMesh big = mesh::prim_box(2.0, 2.0, 2.0)!!;
	defer big.free();
	PolyMesh small = mesh::prim_box(0.5, 0.5, 0.5)!!;
	defer small.free();

	PolyMesh u = mesh::op_bool_union(&big, &small)!!;
	defer u.free();
	MeshInvariants inv_u = @assert_valid_manifold(&u);
	test::eq_approx(inv_u.volume, 8.0, delta: 1e-7);

	PolyMesh s = mesh::op_bool_subtract(&big, &small)!!;
	defer s.free();
	MeshInvariants inv_s = @assert_valid_manifold(&s);
	test::eq_approx(inv_s.volume, 7.875, delta: 1e-7);

	PolyMesh inter = mesh::op_bool_intersect(&big, &small)!!;
	defer inter.free();
	MeshInvariants inv_i = @assert_valid_manifold(&inter);
	test::eq_approx(inv_i.volume, 0.125, delta: 1e-7);
}

fn void test_options_no_coplanar_merge_and_metadata()
{
	PolyMesh a = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer a.free();
	a.smooth_shading = false;
	a.smooth_angle_deg = 17.5f;
	a.pivot = { -0.5, 0.25, 1.0 };

	PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer b.free();
	mesh::op_move(&b, 0.5, 0.0, 0.0);

	BoolOptions raw_opts = {
		.merge_coplanar = false,
		.coplanar_tol_deg = 0.5,
		.require_watertight_input = true,
	};
	PolyMesh raw = mesh::op_boolean(&a, &b, UNION, raw_opts)!!;
	defer raw.free();

	MeshInvariants inv = @assert_valid_manifold(&raw);
	test::eq_approx(inv.volume, 1.5, delta: 1e-7);
	test::gt(raw.faces.len(), (sz)6); // unmerged triangles
	test::eq(raw.smooth_shading, false);
	test::eq_approx(raw.smooth_angle_deg, 17.5f, delta: 1e-6);
	test::eq_approx(raw.pivot.x, -0.5, delta: 1e-9);
	test::eq_approx(raw.pivot.y, 0.25, delta: 1e-9);
	test::eq_approx(raw.pivot.z, 1.0, delta: 1e-9);
}

fn void test_error_invalid_and_non_manifold_inputs()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();

	PolyMesh empty;
	empty.init(mem);
	defer empty.free();

	PolyMesh u_eb = mesh::op_bool_union(&empty, &box)!!;
	defer u_eb.free();
	MeshInvariants inv_ueb = @assert_valid_manifold(&u_eb);
	test::eq_approx(inv_ueb.volume, 1.0, delta: 1e-7);

	PolyMesh u_be = mesh::op_bool_union(&box, &empty)!!;
	defer u_be.free();
	MeshInvariants inv_ube = @assert_valid_manifold(&u_be);
	test::eq_approx(inv_ube.volume, 1.0, delta: 1e-7);

	PolyMesh d_be = mesh::op_bool_subtract(&box, &empty)!!;
	defer d_be.free();
	MeshInvariants inv_dbe = @assert_valid_manifold(&d_be);
	test::eq_approx(inv_dbe.volume, 1.0, delta: 1e-7);

	PolyMesh d_eb = mesh::op_bool_subtract(&empty, &box)!!;
	defer d_eb.free();
	test::eq(d_eb.is_empty(), true);

	PolyMesh i_eb = mesh::op_bool_intersect(&empty, &box)!!;
	defer i_eb.free();
	test::eq(i_eb.is_empty(), true);

	BoolOptions bad_opts = {
		.merge_coplanar = true,
		.coplanar_tol_deg = -1.0,
		.require_watertight_input = true,
	};
	test::@error(mesh::op_boolean(&box, &box, UNION, bad_opts), mesh::CSG_INVALID_INPUT);

	PolyMesh plane = mesh::prim_plane(2.0, 2.0, 2, 2)!!;
	defer plane.free();
	test::@error(mesh::op_bool_subtract(&box, &plane), mesh::CSG_NON_MANIFOLD_INPUT);
	test::@error(mesh::op_bool_union(&plane, &box), mesh::CSG_NON_MANIFOLD_INPUT);

	PolyMesh flipped = box.clone(mem);
	defer flipped.free();
	flipped.flip_winding();
	test::@error(mesh::op_bool_union(&box, &flipped), mesh::CSG_NON_MANIFOLD_INPUT);

	Vec3d[1] nan_off = { { double::nan, 0.0, 0.0 } };
	test::@error(mesh::op_bool_batch(&box, &box, nan_off[..], SUBTRACT), mesh::CSG_INVALID_INPUT);
	Vec3d[1] ok_off = { { 0.0, 0.0, 0.0 } };
	test::@error(mesh::op_bool_batch(&box, &plane, ok_off[..], SUBTRACT), mesh::CSG_NON_MANIFOLD_INPUT);
}

fn void test_cone_and_icosphere_csg()
{
	PolyMesh cone = mesh::prim_cone(0.8, 0.0, 1.5, 24, Y)!!;
	defer cone.free();
	PolyMesh slicer = mesh::prim_box(2.0, 1.0, 2.0)!!;
	defer slicer.free();
	mesh::op_move(&slicer, 0.0, 0.75, 0.0); // chops top half of cone (y >= 0.25)

	PolyMesh frustum = mesh::op_bool_subtract(&cone, &slicer)!!;
	defer frustum.free();
	MeshInvariants inv_f = @assert_valid_manifold(&frustum);
	test::eq(inv_f.genus, 0);
	test::lt(inv_f.volume, mesh::check_invariants(&cone).volume);
	test::gt(inv_f.volume, 0.0);

	PolyMesh ico = mesh::prim_icosphere(1.0, 2)!!;
	defer ico.free();
	PolyMesh cyl = mesh::prim_cyl(0.5, 3.0, 20, Y)!!;
	defer cyl.free();

	PolyMesh bead = mesh::op_bool_subtract(&ico, &cyl)!!;
	defer bead.free();
	MeshInvariants inv_b = @assert_valid_manifold(&bead);
	test::eq(inv_b.genus, 1);

	PolyMesh core = mesh::op_bool_intersect(&ico, &cyl)!!;
	defer core.free();
	MeshInvariants inv_c = @assert_valid_manifold(&core);
	test::eq(inv_c.genus, 0);
	test::eq_approx(inv_b.volume + inv_c.volume, mesh::check_invariants(&ico).volume, delta: 1e-5);
}

fn void test_tracking_allocator_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		PolyMesh a = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		defer a.free();
		PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		defer b.free();
		mesh::op_move(&b, 0.5, 0.0, 0.0);

		PolyMesh u = mesh::op_bool_union(&a, &b, &tracker)!!;
		defer u.free();
		@assert_valid_manifold(&u);

		PolyMesh s = mesh::op_bool_subtract(&a, &b, &tracker)!!;
		defer s.free();
		@assert_valid_manifold(&s);

		PolyMesh inter = mesh::op_bool_intersect(&a, &b, &tracker)!!;
		defer inter.free();
		@assert_valid_manifold(&inter);

		// Empty result path (identical subtract).
		PolyMesh empty_sub = mesh::op_bool_subtract(&a, &a, &tracker)!!;
		defer empty_sub.free();
		test::eq(empty_sub.faces.len(), (sz)0);

		// Disjoint fast path.
		PolyMesh far = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		defer far.free();
		mesh::op_move(&far, 4.0, 0.0, 0.0);
		PolyMesh dis_u = mesh::op_bool_union(&a, &far, &tracker)!!;
		defer dis_u.free();
		PolyMesh dis_i = mesh::op_bool_intersect(&a, &far, &tracker)!!;
		defer dis_i.free();

		// Batch with both disjoint and overlapping chunks.
		PolyMesh plate = mesh::prim_box(3.0, 0.4, 2.0, &tracker)!!;
		defer plate.free();
		PolyMesh hole = mesh::prim_cyl(0.25, 1.0, 16, Y, &tracker)!!;
		defer hole.free();
		Vec3d[3] offs = {
			{ -0.8, 0.0, 0.0 },
			{ -0.5, 0.0, 0.0 }, // overlaps first hole -> 2nd batch
			{  0.8, 0.0, 0.0 },
		};
		PolyMesh batched = mesh::op_bool_batch(&plate, &hole, offs[..], SUBTRACT, &tracker)!!;
		defer batched.free();
		MeshInvariants inv_bat = @assert_valid_manifold(&batched);
		test::eq(inv_bat.genus, 2);

		// Error path under tracker.
		PolyMesh open = mesh::prim_plane(1.0, 1.0, 1, 1, &tracker)!!;
		defer open.free();
		test::@error(mesh::op_bool_union(&a, &open, &tracker), mesh::CSG_NON_MANIFOLD_INPUT);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

// --- 8. Extra stress & scale-invariance tests ---

fn void test_coplanar_inverted_t_flush_union()
{
	// Base [0,2] x [0,1] x [0,1] union stem [0.5,1.5] x [1,2] x [0,1]:
	// shares front (z=1), back (z=0) same-normal and flush seam (y=1) opposite-normal.
	PolyMesh base = mesh::prim_box(2.0, 1.0, 1.0)!!;
	defer base.free();
	mesh::op_move(&base, 1.0, 0.5, 0.5);

	PolyMesh stem = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer stem.free();
	mesh::op_move(&stem, 1.0, 1.5, 0.5);

	PolyMesh out = mesh::op_bool_union(&base, &stem)!!;
	defer out.free();

	MeshInvariants inv = @assert_valid_manifold(&out);
	test::eq(inv.genus, 0);
	test::eq_approx(inv.volume, 3.0, delta: 1e-7);
	test::eq_approx(inv.surface_area, 14.0, delta: 1e-7);
}

fn void test_coplanar_opposite_diagonals_rotated()
{
	// Triangulate box A and box B with opposite face diagonals on every quad face, then overlap coplanarly.
	PolyMesh a_quad = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer a_quad.free();
	PolyMesh a;
	a.init(mem);
	defer a.free();
	a.verts.push_all(a_quad.verts.array_view());
	for (sz fi = 0; fi < a_quad.faces.len(); fi++)
	{
		uint[] l = a_quad.face_indices(fi);
		a.add_face({ l[0], l[1], l[2] });
		a.add_face({ l[0], l[2], l[3] });
	}

	PolyMesh b;
	b.init(mem);
	defer b.free();
	b.verts.push_all(a_quad.verts.array_view());
	for (sz fi = 0; fi < a_quad.faces.len(); fi++)
	{
		uint[] l = a_quad.face_indices(fi);
		b.add_face({ l[0], l[1], l[3] });
		b.add_face({ l[1], l[2], l[3] });
	}
	mesh::op_move(&b, 0.4, 0.0, 0.0);

	PolyMesh u = mesh::op_bool_union(&a, &b)!!;
	defer u.free();
	MeshInvariants inv_u = @assert_valid_manifold(&u);
	test::eq(inv_u.faces, (sz)6);
	test::eq_approx(inv_u.volume, 1.4, delta: 1e-7);

	PolyMesh s = mesh::op_bool_subtract(&a, &b)!!;
	defer s.free();
	MeshInvariants inv_s = @assert_valid_manifold(&s);
	test::eq(inv_s.faces, (sz)6);
	test::eq_approx(inv_s.volume, 0.4, delta: 1e-7);

	PolyMesh inter = mesh::op_bool_intersect(&a, &b)!!;
	defer inter.free();
	MeshInvariants inv_i = @assert_valid_manifold(&inter);
	test::eq(inv_i.faces, (sz)6);
	test::eq_approx(inv_i.volume, 0.6, delta: 1e-7);
}

fn void test_edge_touching_boxes_subtract_intersect()
{
	PolyMesh a = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer a.free();
	mesh::op_move(&a, 0.5, 0.5, 0.5);

	PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer b.free();
	mesh::op_move(&b, 1.5, 1.5, 0.5); // shares only 1D edge x=1, y=1, z in [0,1]

	PolyMesh s = mesh::op_bool_subtract(&a, &b)!!;
	defer s.free();
	MeshInvariants inv_s = @assert_valid_manifold(&s);
	test::eq_approx(inv_s.volume, 1.0, delta: 1e-7);

	PolyMesh inter = mesh::op_bool_intersect(&a, &b)!!;
	defer inter.free();
	test::eq(inter.faces.len(), (sz)0);
}

fn void test_three_axis_menger_cross_bores()
{
	PolyMesh cube = mesh::prim_box(2.0, 2.0, 2.0)!!;
	defer cube.free();
	PolyMesh cx = mesh::prim_cyl(0.4, 3.0, 16, X)!!;
	defer cx.free();
	PolyMesh cy = mesh::prim_cyl(0.4, 3.0, 16, Y)!!;
	defer cy.free();
	PolyMesh cz = mesh::prim_cyl(0.4, 3.0, 16, Z)!!;
	defer cz.free();

	PolyMesh s1 = mesh::op_bool_subtract(&cube, &cx)!!;
	defer s1.free();
	test::eq(@assert_valid_manifold(&s1).genus, 1);

	PolyMesh s2 = mesh::op_bool_subtract(&s1, &cy)!!;
	defer s2.free();
	test::eq(@assert_valid_manifold(&s2).genus, 3);

	PolyMesh s3 = mesh::op_bool_subtract(&s2, &cz)!!;
	defer s3.free();
	MeshInvariants inv3 = @assert_valid_manifold(&s3);
	// Six circular openings connected through one central cavity -> genus 5.
	test::eq(inv3.genus, 5);
	test::lt(inv3.volume, mesh::check_invariants(&s2).volume);
	test::gt(inv3.volume, 5.0);
}

fn void test_concave_ngon_input_mesh()
{
	// Construct a closed L-prism whose front and back faces are genuine concave 6-gons.
	PolyMesh lprism;
	lprism.init(mem);
	defer lprism.free();

	// 2D L-profile: (0,0)-(2,0)-(2,1)-(1,1)-(1,2)-(0,2), extruded along z in [0, 1].
	lprism.add_vert({ 0, 0, 0 }); // 0
	lprism.add_vert({ 2, 0, 0 }); // 1
	lprism.add_vert({ 2, 1, 0 }); // 2
	lprism.add_vert({ 1, 1, 0 }); // 3 (reflex corner)
	lprism.add_vert({ 1, 2, 0 }); // 4
	lprism.add_vert({ 0, 2, 0 }); // 5

	lprism.add_vert({ 0, 0, 1 }); // 6
	lprism.add_vert({ 2, 0, 1 }); // 7
	lprism.add_vert({ 2, 1, 1 }); // 8
	lprism.add_vert({ 1, 1, 1 }); // 9 (reflex corner)
	lprism.add_vert({ 1, 2, 1 }); // 10
	lprism.add_vert({ 0, 2, 1 }); // 11

	lprism.add_face({ 6, 7, 8, 9, 10, 11 }); // +Z concave 6-gon
	lprism.add_face({ 5, 4, 3, 2, 1, 0 });   // -Z concave 6-gon
	for (uint i = 0; i < 6; i++)
	{
		uint ni = (i + 1) % 6;
		lprism.add_face({ i, ni, 6 + ni, 6 + i });
	}
	test::eq(mesh::check_invariants(&lprism).ok, true);

	PolyMesh bore = mesh::prim_cyl(0.3, 2.0, 20, Z)!!;
	defer bore.free();
	mesh::op_move(&bore, 0.5, 0.5, 0.5);

	PolyMesh out = mesh::op_bool_subtract(&lprism, &bore)!!;
	defer out.free();

	MeshInvariants inv = @assert_valid_manifold(&out);
	test::eq(inv.genus, 1);
	double cut = mesh::check_invariants(&bore).volume * 0.5;
	test::eq_approx(inv.volume, 3.0 - cut, delta: 1e-5);
}

fn void test_small_and_large_scale_invariance()
{
	// Tiny 1cm precision part.
	PolyMesh tiny_box = mesh::prim_box(0.01, 0.004, 0.01)!!;
	defer tiny_box.free();
	PolyMesh tiny_cyl = mesh::prim_cyl(0.002, 0.01, 16, Y)!!;
	defer tiny_cyl.free();
	double tc_cut = mesh::check_invariants(&tiny_cyl).volume * (0.004 / 0.01);

	PolyMesh tiny_out = mesh::op_bool_subtract(&tiny_box, &tiny_cyl)!!;
	defer tiny_out.free();
	MeshInvariants inv_t = @assert_valid_manifold(&tiny_out);
	test::eq(inv_t.genus, 1);
	test::eq_approx(inv_t.volume, 4.0e-7 - tc_cut, delta: 1e-10);

	// Large 100m architectural scale.
	PolyMesh big_box = mesh::prim_box(100.0, 10.0, 100.0)!!;
	defer big_box.free();
	PolyMesh big_cut = mesh::prim_box(20.0, 10.0, 20.0)!!;
	defer big_cut.free();

	PolyMesh big_out = mesh::op_bool_subtract(&big_box, &big_cut)!!;
	defer big_out.free();
	MeshInvariants inv_b = @assert_valid_manifold(&big_out);
	test::eq(inv_b.genus, 1);
	test::eq_approx(inv_b.volume, 100000.0 - 4000.0, delta: 1e-3);
}

fn void test_capsule_and_default_op_boolean()
{
	PolyMesh cap = mesh::prim_capsule(0.4, 1.0, 20, 6, Y)!!;
	defer cap.free();
	PolyMesh box = mesh::prim_box(1.0, 0.6, 1.0)!!;
	defer box.free();

	PolyMesh u = mesh::op_boolean(&cap, &box, UNION)!!;
	defer u.free();
	MeshInvariants inv_u = @assert_valid_manifold(&u);
	test::eq(inv_u.genus, 0);

	PolyMesh s = mesh::op_boolean(&box, &cap, SUBTRACT)!!;
	defer s.free();
	MeshInvariants inv_s = @assert_valid_manifold(&s);
	test::eq(inv_s.genus, 1);
}

fn void test_csg_planar_cap_delaunay_retriangulation()
{
	// Subtract a 48-seg cylinder from a 66 m x 24 m slab (both centered hole and edge notch)
	// and verify the top planar cap has no ultra-skinny grazing fan slivers.
	PolyMesh slab = mesh::prim_box(66.0, 0.35, 24.0)!!;
	defer slab.free();

	PolyMesh cyl_center = mesh::prim_cyl(8.0, 2.0, 48, Y)!!;
	defer cyl_center.free();

	PolyMesh holed = mesh::op_bool_subtract(&slab, &cyl_center)!!;
	defer holed.free();
	MeshInvariants inv_h = @assert_valid_manifold(&holed);
	test::eq(inv_h.genus, 1);

	double min_top_angle_deg = 180.0;
	sz top_tris = 0;
	for (sz fi = 0; fi < holed.faces.len(); fi++)
	{
		Vec3d n = holed.face_normal(fi);
		if (n.y < 0.99) continue;
		uint[] loop = holed.face_indices(fi);
		test::eq(loop.len, (sz)3);
		top_tris++;
		for (sz k = 0; k < 3; k++)
		{
			Vec3d p = holed.verts[loop[k]];
			Vec3d e1 = holed.verts[loop[(k + 1) % 3]] - p;
			Vec3d e2 = holed.verts[loop[(k + 2) % 3]] - p;
			double denom = e1.length() * e2.length();
			test::gt(denom, 1e-12);
			double cos_a = math::clamp(e1.dot(e2) / denom, -1.0, 1.0);
			double ang_deg = math::acos(cos_a) * (180.0 / math::PI);
			if (ang_deg < min_top_angle_deg) min_top_angle_deg = ang_deg;
		}
	}
	// Verify Delaunay optimality (zero non-Delaunay interior diagonals) and balanced corner fans.
	test::gt(top_tris, (sz)40);
	test::gt(min_top_angle_deg, 0.3);

	// Check every shared interior top-cap edge satisfies the empty-circumcircle Delaunay criterion.
	sz[4] corner_deg;
	for (sz i = 0; i < holed.faces.len(); i++)
	{
		if (holed.face_normal(i).y < 0.99) continue;
		uint[] li = holed.face_indices(i);
		foreach (vi : li)
		{
			Vec3d p = holed.verts[vi];
			if (math::abs(p.x) > 32.5 && math::abs(p.z) > 11.5)
			{
				sz cid = (sz)(p.x > 0.0 ? 1 : 0) + (sz)(p.z > 0.0 ? 2 : 0);
				corner_deg[cid]++;
			}
		}
		for (sz j = i + 1; j < holed.faces.len(); j++)
		{
			if (holed.face_normal(j).y < 0.99) continue;
			uint[] lj = holed.face_indices(j);
			for (sz ei = 0; ei < 3; ei++)
			{
				uint a = li[ei];
				uint b = li[(ei + 1) % 3];
				uint c = li[(ei + 2) % 3];
				for (sz ej = 0; ej < 3; ej++)
				{
					if (lj[ej] == b && lj[(ej + 1) % 3] == a)
					{
						uint d = lj[(ej + 2) % 3];
						// In XZ plane, +Y normal corresponds to CCW in (x, -z).
						Vec2d pa = { holed.verts[a].x, -holed.verts[a].z };
						Vec2d pb = { holed.verts[b].x, -holed.verts[b].z };
						Vec2d pc = { holed.verts[c].x, -holed.verts[c].z };
						Vec2d pd = { holed.verts[d].x, -holed.verts[d].z };
						if (kmath::orient2d(pc, pa, pd) > 1e-9 && kmath::orient2d(pd, pb, pc) > 1e-9)
						{
							test::le(kmath::incircle2d(pa, pb, pc, pd), 1e-6);
						}
					}
				}
			}
		}
	}
	foreach (deg : corner_deg) test::ge(deg, (sz)10);

	PolyMesh cyl_notch = mesh::prim_cyl(8.0, 2.0, 48, Y)!!;
	defer cyl_notch.free();
	mesh::op_move(&cyl_notch, 0.0, 0.0, 12.0);

	PolyMesh notched = mesh::op_bool_subtract(&slab, &cyl_notch)!!;
	defer notched.free();
	MeshInvariants inv_n = @assert_valid_manifold(&notched);
	test::eq(inv_n.genus, 0);

	double min_notch_angle_deg = 180.0;
	sz[4] notch_corner_deg;
	for (sz fi = 0; fi < notched.faces.len(); fi++)
	{
		Vec3d n = notched.face_normal(fi);
		if (n.y < 0.99) continue;
		uint[] loop = notched.face_indices(fi);
		for (sz k = 0; k < 3; k++)
		{
			Vec3d p = notched.verts[loop[k]];
			if (math::abs(p.x) > 32.5 && math::abs(p.z) > 11.5)
			{
				sz cid = (sz)(p.x > 0.0 ? 1 : 0) + (sz)(p.z > 0.0 ? 2 : 0);
				notch_corner_deg[cid]++;
			}
			Vec3d e1 = notched.verts[loop[(k + 1) % 3]] - p;
			Vec3d e2 = notched.verts[loop[(k + 2) % 3]] - p;
			double denom = e1.length() * e2.length();
			test::gt(denom, 1e-12);
			double cos_a = math::clamp(e1.dot(e2) / denom, -1.0, 1.0);
			double ang_deg = math::acos(cos_a) * (180.0 / math::PI);
			if (ang_deg < min_notch_angle_deg) min_notch_angle_deg = ang_deg;
		}
	}
	test::gt(min_notch_angle_deg, 0.3);
	// All four outer corners participate in the retriangulated cap (before CDT, front corners had only 1 tri).
	foreach (deg : notch_corner_deg) test::ge(deg, (sz)4);
}
