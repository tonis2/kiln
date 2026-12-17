module kiln_topo_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

fn void test_extrude_faces_box()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();
	box.smooth_shading = false;
	box.smooth_angle_deg = 22.5f;
	box.pivot = { 0.1, -0.2, 0.3 };
	for (sz i = 0; i < box.faces.len(); i++) box.faces[i].material = (MatId)(i + 1);

	// Positive extrude of TOP face increases height and volume by `dist`.
	double dist = 0.75;
	PolyMesh ext = mesh::op_extrude_faces(&box, { .kind = TOP }, dist)!!;
	defer ext.free();

	MeshInvariants inv = mesh::check_invariants(&ext);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.boundary_edges, (sz)0);
	test::eq(inv.non_manifold_edges, (sz)0);
	test::eq(inv.degenerate_faces, (sz)0);
	test::eq(inv.genus, 0);
	test::eq(inv.verts, (sz)12);
	test::eq(inv.faces, (sz)10);
	test::eq_approx(inv.volume, 1.0 + dist, delta: 1e-9);
	test::eq_approx(inv.bounds.min.y, -0.5, delta: 1e-9);
	test::eq_approx(inv.bounds.max.y, 0.5 + dist, delta: 1e-9);
	test::eq_approx(inv.bounds.size().y, 1.0 + dist, delta: 1e-9);

	// Metadata and per-face materials survive; extruded top and its 4 side walls inherit top's MatId (5).
	test::eq(ext.smooth_shading, false);
	test::eq_approx(ext.smooth_angle_deg, 22.5f, delta: 1e-6);
	test::eq_approx(ext.pivot.x, 0.1, delta: 1e-9);
	test::eq_approx(ext.pivot.y, -0.2, delta: 1e-9);
	test::eq_approx(ext.pivot.z, 0.3, delta: 1e-9);
	sz top_mat_count = 0;
	foreach (f : ext.faces)
	{
		if (f.material == (MatId)5) top_mat_count++;
	}
	test::eq(top_mat_count, (sz)5);

	// Extruding ALL faces offsets every vertex cleanly with miter compensation (`1.2^3 = 1.728`).
	PolyMesh inflated = mesh::op_extrude_faces(&box, { .kind = ALL }, 0.1)!!;
	defer inflated.free();
	MeshInvariants inv_all = mesh::check_invariants(&inflated);
	test::eq(inv_all.ok, true);
	test::eq(inv_all.verts, (sz)8);
	test::eq(inv_all.faces, (sz)6);
	test::eq(inv_all.genus, 0);
	test::eq_approx(inv_all.volume, 1.2 * 1.2 * 1.2, delta: 1e-9);

	// Extruding SIDES expands X and Z symmetrically by `2 * 0.2`.
	PolyMesh wide = mesh::op_extrude_faces(&box, { .kind = SIDES }, 0.2)!!;
	defer wide.free();
	MeshInvariants inv_sides = mesh::check_invariants(&wide);
	test::eq(inv_sides.ok, true);
	test::eq(inv_sides.genus, 0);
	test::eq_approx(inv_sides.volume, 1.4 * 1.0 * 1.4, delta: 1e-9);

	// Zero distance and empty selection clone cleanly without error.
	PolyMesh noop_zero = mesh::op_extrude_faces(&box, { .kind = TOP }, 0.0)!!;
	defer noop_zero.free();
	test::eq(noop_zero.faces.len(), box.faces.len());
	test::eq_approx(mesh::check_invariants(&noop_zero).volume, 1.0, delta: 1e-9);

	PolyMesh noop_empty = mesh::op_extrude_faces(&box, { .kind = BY_MAT, .material = 99 }, 0.5)!!;
	defer noop_empty.free();
	test::eq(noop_empty.faces.len(), box.faces.len());

	// Non-finite distances are rejected.
	test::@error(mesh::op_extrude_faces(&box, { .kind = TOP }, double::nan), mesh::INVALID_TOPO_ARGS);
	test::@error(mesh::op_extrude_faces(&box, { .kind = TOP }, double::inf), mesh::INVALID_TOPO_ARGS);
	test::@error(mesh::op_extrude_faces(&box, { .kind = TOP }, -double::inf), mesh::INVALID_TOPO_ARGS);
}

fn void test_extrude_faces_negative_pocket()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();

	// Flat inset creates a 0.6 x 0.6 inner face on TOP (`amount = 0.2`, `depth = 0`).
	PolyMesh inset = mesh::op_inset_faces(&box, { .kind = TOP }, 0.2, 0.0)!!;
	defer inset.free();
	test::eq(mesh::check_invariants(&inset).ok, true);

	// Select only the inner top face via BY_BOX around the top center and extrude inward by -0.35.
	Aabb3d inner_box = {
		.min = { -0.1, 0.45, -0.1 },
		.max = {  0.1, 0.55,  0.1 },
		.valid = true,
	};
	PolyMesh pocket = mesh::op_extrude_faces(&inset, { .kind = BY_BOX, .box = inner_box }, -0.35)!!;
	defer pocket.free();

	MeshInvariants inv = mesh::check_invariants(&pocket);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.boundary_edges, (sz)0);
	test::eq(inv.non_manifold_edges, (sz)0);
	test::eq(inv.degenerate_faces, (sz)0);
	test::eq(inv.genus, 0);

	// Exact reduced volume: `1.0 - (0.6 * 0.6 * 0.35) = 0.874`.
	test::eq_approx(inv.volume, 1.0 - 0.6 * 0.6 * 0.35, delta: 1e-9);
	test::eq_approx(inv.bounds.max.y, 0.5, delta: 1e-9);
}

fn void test_extrude_faces_multi_face_island()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();

	// Linearly subdivided box has 4 contiguous TOP faces sharing 4 internal edges and 1 interior center vertex.
	PolyMesh sub1 = mesh::op_subdivide_linear(&box, 1)!!;
	defer sub1.free();

	PolyMesh ext1 = mesh::op_extrude_faces(&sub1, { .kind = TOP }, 0.5)!!;
	defer ext1.free();

	MeshInvariants inv1 = mesh::check_invariants(&ext1);
	test::eq(inv1.ok, true);
	test::eq(inv1.watertight, true);
	test::eq(inv1.consistent_winding, true);
	test::eq(inv1.non_manifold_edges, (sz)0);
	test::eq(inv1.boundary_edges, (sz)0);
	test::eq(inv1.genus, 0);
	// 24 original faces + 8 outer perimeter walls (NO internal walls between the 4 TOP faces).
	test::eq(inv1.faces, (sz)32);
	// 26 original verts + 8 duplicated perimeter verts (interior top center vertex is moved, not orphaned).
	test::eq(inv1.verts, (sz)34);
	test::eq_approx(inv1.volume, 1.5, delta: 1e-9);
	test::eq_approx(inv1.bounds.max.y, 1.0, delta: 1e-9);

	// 2-level subdivision (16 TOP faces, 16 perimeter edges, 9 strictly interior vertices).
	PolyMesh sub2 = mesh::op_subdivide_linear(&box, 2)!!;
	defer sub2.free();

	PolyMesh ext2 = mesh::op_extrude_faces(&sub2, { .kind = TOP }, 0.25)!!;
	defer ext2.free();

	MeshInvariants inv2 = mesh::check_invariants(&ext2);
	test::eq(inv2.ok, true);
	test::eq(inv2.non_manifold_edges, (sz)0);
	test::eq(inv2.genus, 0);
	test::eq(inv2.faces, (sz)(96 + 16));
	test::eq_approx(inv2.volume, 1.25, delta: 1e-9);
}

fn void test_inset_faces()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();
	box.smooth_shading = false;
	box.smooth_angle_deg = 40.0f;
	box.pivot = { 0.2, 0.3, 0.4 };
	box.set_material(3);

	// Flat inset (`depth = 0`) preserves exact volume 1.0 and replaces 1 quad with 1 inner quad + 4 bevel quads.
	PolyMesh flat = mesh::op_inset_faces(&box, { .kind = TOP }, 0.2, 0.0)!!;
	defer flat.free();

	MeshInvariants inv_flat = mesh::check_invariants(&flat);
	test::eq(inv_flat.ok, true);
	test::eq(inv_flat.genus, 0);
	test::eq(inv_flat.faces, (sz)10);
	test::eq(inv_flat.verts, (sz)12);
	test::eq_approx(inv_flat.volume, 1.0, delta: 1e-9);
	test::eq(flat.smooth_shading, false);
	test::eq_approx(flat.smooth_angle_deg, 40.0f, delta: 1e-6);
	test::eq_approx(flat.pivot.z, 0.4, delta: 1e-9);
	foreach (f : flat.faces) test::eq(f.material, (MatId)3);

	// Frustum volume for outer base 1.0x1.0, inner base 0.6x0.6, height 0.15:
	// `V = (0.15 / 3) * (1.0 + 0.36 + 0.6) = 0.098`.
	double frustum_vol = (0.15 / 3.0) * (1.0 + 0.36 + 0.6);

	PolyMesh recessed = mesh::op_inset_faces(&box, { .kind = TOP }, 0.2, -0.15)!!;
	defer recessed.free();
	MeshInvariants inv_rec = mesh::check_invariants(&recessed);
	test::eq(inv_rec.ok, true);
	test::eq(inv_rec.genus, 0);
	test::eq_approx(inv_rec.volume, 1.0 - frustum_vol, delta: 1e-9);

	PolyMesh raised = mesh::op_inset_faces(&box, { .kind = TOP }, 0.2, 0.15)!!;
	defer raised.free();
	MeshInvariants inv_raise = mesh::check_invariants(&raised);
	test::eq(inv_raise.ok, true);
	test::eq(inv_raise.genus, 0);
	test::eq_approx(inv_raise.volume, 1.0 + frustum_vol, delta: 1e-9);
	test::eq_approx(inv_raise.bounds.max.y, 0.65, delta: 1e-9);

	// ALL faces inset with positive depth: 6 frustums added cleanly (`6 * 5 = 30` faces).
	PolyMesh all_inset = mesh::op_inset_faces(&box, { .kind = ALL }, 0.2, 0.15)!!;
	defer all_inset.free();
	MeshInvariants inv_all = mesh::check_invariants(&all_inset);
	test::eq(inv_all.ok, true);
	test::eq(inv_all.genus, 0);
	test::eq(inv_all.faces, (sz)30);
	test::eq_approx(inv_all.volume, 1.0 + 6.0 * frustum_vol, delta: 1e-9);

	// Large inset amount clamps cleanly at <= 95% toward centroid without inverting or degenerating.
	PolyMesh clamped = mesh::op_inset_faces(&box, { .kind = TOP }, 10.0, 0.05)!!;
	defer clamped.free();
	MeshInvariants inv_clamp = mesh::check_invariants(&clamped);
	test::eq(inv_clamp.ok, true);
	test::eq(inv_clamp.degenerate_faces, (sz)0);
	test::gt(inv_clamp.volume, 1.0);

	// N-gon cylinder top cap inset stays watertight.
	PolyMesh cyl = mesh::prim_cyl(0.5, 1.0, 20)!!;
	defer cyl.free();
	PolyMesh cyl_in = mesh::op_inset_faces(&cyl, { .kind = TOP }, 0.1, -0.1)!!;
	defer cyl_in.free();
	MeshInvariants inv_cyl = mesh::check_invariants(&cyl_in);
	test::eq(inv_cyl.ok, true);
	test::eq(inv_cyl.genus, 0);

	// Invalid arguments.
	test::@error(mesh::op_inset_faces(&box, { .kind = TOP }, 0.0), mesh::INVALID_TOPO_ARGS);
	test::@error(mesh::op_inset_faces(&box, { .kind = TOP }, -0.1), mesh::INVALID_TOPO_ARGS);
	test::@error(mesh::op_inset_faces(&box, { .kind = TOP }, double::nan), mesh::INVALID_TOPO_ARGS);
	test::@error(mesh::op_inset_faces(&box, { .kind = TOP }, 0.1, double::inf), mesh::INVALID_TOPO_ARGS);
}

fn void test_shell()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();
	box.smooth_shading = false;
	box.smooth_angle_deg = 20.0f;
	box.pivot = { -0.1, 0.0, 0.2 };
	box.set_material(4);

	// Open-top box with `thickness = 0.1`:
	// inner cavity is `(1 - 0.2) x (1 - 0.1) x (1 - 0.2) = 0.8 * 0.9 * 0.8 = 0.576`,
	// so exact hollow volume = `1.0 - 0.576 = 0.424`.
	PolyMesh cup_box = mesh::op_shell(&box, 0.1, open_faces: { .kind = TOP }, has_open_faces: true)!!;
	defer cup_box.free();

	MeshInvariants inv_cup = mesh::check_invariants(&cup_box);
	test::eq(inv_cup.ok, true);
	test::eq(inv_cup.watertight, true);
	test::eq(inv_cup.consistent_winding, true);
	test::eq(inv_cup.boundary_edges, (sz)0);
	test::eq(inv_cup.non_manifold_edges, (sz)0);
	test::eq(inv_cup.genus, 0);
	test::eq_approx(inv_cup.volume, 0.424, delta: 1e-9);
	test::eq(cup_box.smooth_shading, false);
	test::eq_approx(cup_box.smooth_angle_deg, 20.0f, delta: 1e-6);
	test::eq_approx(cup_box.pivot.z, 0.2, delta: 1e-9);
	foreach (f : cup_box.faces) test::eq(f.material, (MatId)4);

	// Open-top cylinder cup stays watertight with accurate wall and floor thickness.
	PolyMesh cyl = mesh::prim_cyl(0.5, 1.2, 24)!!;
	defer cyl.free();
	MeshInvariants inv_cyl0 = mesh::check_invariants(&cyl);

	PolyMesh cyl_cup = mesh::op_shell(&cyl, 0.08, open_faces: { .kind = TOP }, has_open_faces: true)!!;
	defer cyl_cup.free();
	MeshInvariants inv_cyl_cup = mesh::check_invariants(&cyl_cup);
	test::eq(inv_cyl_cup.ok, true);
	test::eq(inv_cyl_cup.watertight, true);
	test::eq(inv_cyl_cup.consistent_winding, true);
	test::eq(inv_cyl_cup.genus, 0);
	test::lt(inv_cyl_cup.volume, inv_cyl0.volume);
	test::gt(inv_cyl_cup.volume, 0.0);

	// Solidifying an open `prim_plane(2, 2)` yields a watertight slab of exact volume `2 * 2 * thickness`.
	PolyMesh plane = mesh::prim_plane(2.0, 2.0, 2, 2)!!;
	defer plane.free();
	double slab_t = 0.15;
	PolyMesh slab = mesh::op_shell(&plane, slab_t)!!;
	defer slab.free();

	MeshInvariants inv_slab = mesh::check_invariants(&slab);
	test::eq(inv_slab.ok, true);
	test::eq(inv_slab.watertight, true);
	test::eq(inv_slab.consistent_winding, true);
	test::eq(inv_slab.genus, 0);
	test::eq_approx(inv_slab.volume, 2.0 * 2.0 * slab_t, delta: 1e-9);
	test::eq_approx(inv_slab.bounds.min.y, -slab_t, delta: 1e-9);
	test::eq_approx(inv_slab.bounds.max.y, 0.0, delta: 1e-9);

	// Closed box without `has_open_faces` adds a flipped inner cavity (`1.0 - 0.8^3 = 0.488`).
	PolyMesh hollow = mesh::op_shell(&box, 0.1)!!;
	defer hollow.free();
	MeshInvariants inv_hol = mesh::check_invariants(&hollow);
	test::eq(inv_hol.ok, true);
	test::eq(inv_hol.watertight, true);
	test::eq(inv_hol.genus, 0);
	test::eq_approx(inv_hol.volume, 1.0 - 0.8 * 0.8 * 0.8, delta: 1e-9);

	// Empty input returns empty mesh; invalid arguments and degenerate all-open shell fail cleanly.
	PolyMesh empty;
	empty.init(mem);
	defer empty.free();
	PolyMesh empty_shell = mesh::op_shell(&empty, 0.1)!!;
	defer empty_shell.free();
	test::eq(empty_shell.is_empty(), true);
	test::@error(mesh::op_shell(&box, 0.0), mesh::INVALID_TOPO_ARGS);
	test::@error(mesh::op_shell(&box, -0.05), mesh::INVALID_TOPO_ARGS);
	test::@error(mesh::op_shell(&box, double::nan), mesh::INVALID_TOPO_ARGS);
	test::@error(mesh::op_shell(&box, 0.1, open_faces: { .kind = ALL }, has_open_faces: true), mesh::TOPO_OP_FAILED);
}

fn void test_bisect_box()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();
	box.smooth_shading = false;
	box.smooth_angle_deg = 15.0f;
	box.pivot = { 0.5, 0.25, -0.5 };
	box.set_material(7);

	// Horizontal slice at y = 0 keeping bottom half (`clear_inner = false`).
	PolyMesh bot = mesh::op_bisect(&box, { 0.0, 1.0, 0.0 }, 0.0, clear_inner: false, cap: true)!!;
	defer bot.free();
	MeshInvariants inv_bot = mesh::check_invariants(&bot);
	test::eq(inv_bot.ok, true);
	test::eq(inv_bot.watertight, true);
	test::eq(inv_bot.genus, 0);
	test::eq_approx(inv_bot.volume, 0.5, delta: 1e-9);
	test::eq_approx(inv_bot.bounds.min.y, -0.5, delta: 1e-9);
	test::eq_approx(inv_bot.bounds.max.y, 0.0, delta: 1e-9);
	test::eq(bot.smooth_shading, false);
	test::eq_approx(bot.smooth_angle_deg, 15.0f, delta: 1e-6);
	test::eq_approx(bot.pivot.x, 0.5, delta: 1e-9);
	foreach (f : bot.faces) test::eq(f.material, (MatId)7);

	// Horizontal slice at y = 0 keeping top half (`clear_inner = true`).
	PolyMesh top = mesh::op_bisect(&box, { 0.0, 2.0, 0.0 }, 0.0, clear_inner: true, cap: true)!!;
	defer top.free();
	MeshInvariants inv_top = mesh::check_invariants(&top);
	test::eq(inv_top.ok, true);
	test::eq(inv_top.genus, 0);
	test::eq_approx(inv_top.volume, 0.5, delta: 1e-9);
	test::eq_approx(inv_top.bounds.min.y, 0.0, delta: 1e-9);
	test::eq_approx(inv_top.bounds.max.y, 0.5, delta: 1e-9);

	// Offset plane (`y = 0.25`): lower 75% vs upper 25%.
	PolyMesh low75 = mesh::op_bisect(&box, { 0.0, 1.0, 0.0 }, 0.25, clear_inner: false, cap: true)!!;
	defer low75.free();
	test::eq(mesh::check_invariants(&low75).ok, true);
	test::eq_approx(mesh::check_invariants(&low75).volume, 0.75, delta: 1e-9);

	PolyMesh high25 = mesh::op_bisect(&box, { 0.0, 1.0, 0.0 }, 0.25, clear_inner: true, cap: true)!!;
	defer high25.free();
	test::eq(mesh::check_invariants(&high25).ok, true);
	test::eq_approx(mesh::check_invariants(&high25).volume, 0.25, delta: 1e-9);

	// Diagonal slice `(1, 1, 0)` passing directly through existing edges/vertices (`ON` vertices).
	PolyMesh diag_lo = mesh::op_bisect(&box, { 1.0, 1.0, 0.0 }, 0.0, clear_inner: false, cap: true)!!;
	defer diag_lo.free();
	MeshInvariants inv_dlo = mesh::check_invariants(&diag_lo);
	test::eq(inv_dlo.ok, true);
	test::eq(inv_dlo.genus, 0);
	test::eq_approx(inv_dlo.volume, 0.5, delta: 1e-9);

	PolyMesh diag_hi = mesh::op_bisect(&box, { 1.0, 1.0, 0.0 }, 0.0, clear_inner: true, cap: true)!!;
	defer diag_hi.free();
	MeshInvariants inv_dhi = mesh::check_invariants(&diag_hi);
	test::eq(inv_dhi.ok, true);
	test::eq(inv_dhi.genus, 0);
	test::eq_approx(inv_dhi.volume, 0.5, delta: 1e-9);

	// Diagonal hexagonal slice `(1, 1, 1)` through origin has exact volume 0.5.
	PolyMesh hex_cut = mesh::op_bisect(&box, { 1.0, 1.0, 1.0 }, 0.0, clear_inner: false, cap: true)!!;
	defer hex_cut.free();
	MeshInvariants inv_hex = mesh::check_invariants(&hex_cut);
	test::eq(inv_hex.ok, true);
	test::eq(inv_hex.genus, 0);
	test::eq_approx(inv_hex.volume, 0.5, delta: 1e-9);

	// Uncapped bisect leaves 4 open boundary edges around the cut rim.
	PolyMesh open_bot = mesh::op_bisect(&box, { 0.0, 1.0, 0.0 }, 0.0, clear_inner: false, cap: false)!!;
	defer open_bot.free();
	MeshInvariants inv_open = mesh::check_invariants(&open_bot);
	test::eq(inv_open.watertight, false);
	test::eq(inv_open.boundary_edges, (sz)4);
	test::eq(inv_open.non_manifold_edges, (sz)0);

	// Subdivided box sliced at y = 0 keeps collinear boundary vertices without T-junctions.
	PolyMesh sub = mesh::op_subdivide_linear(&box, 2)!!;
	defer sub.free();
	PolyMesh sub_cut = mesh::op_bisect(&sub, { 0.0, 1.0, 0.0 }, 0.0, clear_inner: false, cap: true)!!;
	defer sub_cut.free();
	MeshInvariants inv_sub = mesh::check_invariants(&sub_cut);
	test::eq(inv_sub.ok, true);
	test::eq(inv_sub.genus, 0);
	test::eq_approx(inv_sub.volume, 0.5, delta: 1e-9);

	// Plane completely missing mesh: keeps entire mesh on kept side, returns empty on cleared side.
	PolyMesh kept_all = mesh::op_bisect(&box, { 0.0, 1.0, 0.0 }, 5.0, clear_inner: false, cap: true)!!;
	defer kept_all.free();
	test::eq(kept_all.faces.len(), box.faces.len());
	test::eq_approx(mesh::check_invariants(&kept_all).volume, 1.0, delta: 1e-9);

	PolyMesh cleared_all = mesh::op_bisect(&box, { 0.0, 1.0, 0.0 }, 5.0, clear_inner: true, cap: true)!!;
	defer cleared_all.free();
	test::eq(cleared_all.faces.len(), (sz)0);
	test::eq(cleared_all.verts.len(), (sz)0);
	test::eq(cleared_all.smooth_shading, false);

	// Invalid plane arguments.
	test::@error(mesh::op_bisect(&box, { 0.0, 0.0, 0.0 }, 0.0), mesh::INVALID_TOPO_ARGS);
	test::@error(mesh::op_bisect(&box, { double::nan, 1.0, 0.0 }, 0.0), mesh::INVALID_TOPO_ARGS);
	test::@error(mesh::op_bisect(&box, { 0.0, 1.0, 0.0 }, double::inf), mesh::INVALID_TOPO_ARGS);
}

fn void test_bisect_torus_and_hollow_shell()
{
	// Vertical slice through a genus-1 torus produces 2 disjoint circular caps and genus 0.
	PolyMesh torus = mesh::prim_torus(1.0, 0.3, 32, 16)!!;
	defer torus.free();
	MeshInvariants inv_torus = mesh::check_invariants(&torus);
	test::eq(inv_torus.ok, true);
	test::eq(inv_torus.genus, 1);

	PolyMesh half_torus = mesh::op_bisect(&torus, { 1.0, 0.0, 0.0 }, 0.0, clear_inner: false, cap: true)!!;
	defer half_torus.free();
	MeshInvariants inv_ht = mesh::check_invariants(&half_torus);
	test::eq(inv_ht.ok, true);
	test::eq(inv_ht.watertight, true);
	test::eq(inv_ht.consistent_winding, true);
	test::eq(inv_ht.non_manifold_edges, (sz)0);
	test::eq(inv_ht.genus, 0);
	test::eq_approx(inv_ht.volume, inv_torus.volume * 0.5, delta: 1e-5);

	// Horizontal slice through torus produces an annular cap (outer ring + inner hole) with genus 1.
	PolyMesh ring_half = mesh::op_bisect(&torus, { 0.0, 1.0, 0.0 }, 0.0, clear_inner: false, cap: true)!!;
	defer ring_half.free();
	MeshInvariants inv_rh = mesh::check_invariants(&ring_half);
	test::eq(inv_rh.ok, true);
	test::eq(inv_rh.watertight, true);
	test::eq(inv_rh.genus, 1);
	test::eq_approx(inv_rh.volume, inv_torus.volume * 0.5, delta: 1e-5);

	// Slicing a hollow shelled box produces a cut cap with an inner hole.
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();
	PolyMesh cup = mesh::op_shell(&box, 0.1, open_faces: { .kind = TOP }, has_open_faces: true)!!;
	defer cup.free();

	// Bottom half of hollow cup (`y <= 0`): closed floor + annular rim cap (`0.5 - 0.8 * 0.4 * 0.8 = 0.244`).
	PolyMesh cup_bot = mesh::op_bisect(&cup, { 0.0, 1.0, 0.0 }, 0.0, clear_inner: false, cap: true)!!;
	defer cup_bot.free();
	MeshInvariants inv_cb = mesh::check_invariants(&cup_bot);
	test::eq(inv_cb.ok, true);
	test::eq(inv_cb.watertight, true);
	test::eq(inv_cb.consistent_winding, true);
	test::eq(inv_cb.genus, 0);
	test::eq_approx(inv_cb.volume, 0.5 - 0.8 * 0.4 * 0.8, delta: 1e-9);

	// Top half of hollow cup (`y >= 0`): square hollow tube with genus 1 (`0.5 - 0.8 * 0.5 * 0.8 = 0.18`).
	PolyMesh cup_top = mesh::op_bisect(&cup, { 0.0, 1.0, 0.0 }, 0.0, clear_inner: true, cap: true)!!;
	defer cup_top.free();
	MeshInvariants inv_ct = mesh::check_invariants(&cup_top);
	test::eq(inv_ct.ok, true);
	test::eq(inv_ct.watertight, true);
	test::eq(inv_ct.consistent_winding, true);
	test::eq(inv_ct.genus, 1);
	test::eq_approx(inv_ct.volume, 0.5 - 0.8 * 0.5 * 0.8, delta: 1e-9);

	// Closed hollow box sliced diagonally at `(1, 1, 0)` caps outer loop with inner cavity hole.
	PolyMesh closed_hollow = mesh::op_shell(&box, 0.1)!!;
	defer closed_hollow.free();
	PolyMesh diag_hollow = mesh::op_bisect(&closed_hollow, { 1.0, 1.0, 0.0 }, 0.0, clear_inner: false, cap: true)!!;
	defer diag_hollow.free();
	MeshInvariants inv_dh = mesh::check_invariants(&diag_hollow);
	test::eq(inv_dh.ok, true);
	test::eq(inv_dh.watertight, true);
	test::eq(inv_dh.genus, 0);
	test::eq_approx(inv_dh.volume, (1.0 - 0.8 * 0.8 * 0.8) * 0.5, delta: 1e-9);

	// Off-center oblique torus slice cutting through quad interiors stays watertight.
	PolyMesh oblique_torus = mesh::op_bisect(&torus, { 1.0, 0.25, 0.15 }, 0.13, clear_inner: false, cap: true)!!;
	defer oblique_torus.free();
	MeshInvariants inv_ot = mesh::check_invariants(&oblique_torus);
	test::eq(inv_ot.ok, true);
	test::eq(inv_ot.watertight, true);
	test::eq(inv_ot.non_manifold_edges, (sz)0);
	test::eq(inv_ot.genus, 0);
}

fn void test_topo_complex_pipelines_and_edge_cases()
{
	// 1. Stepped tower: inset -> extrude -> bisect EXACTLY coplanar with the shoulder (`y = 0.5`).
	PolyMesh base = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer base.free();
	PolyMesh stepped = mesh::op_inset_faces(&base, { .kind = TOP }, 0.15, 0.0)!!;
	defer stepped.free();
	Aabb3d center_top = { .min = { -0.1, 0.45, -0.1 }, .max = { 0.1, 0.55, 0.1 }, .valid = true };
	PolyMesh tower = mesh::op_extrude_faces(&stepped, { .kind = BY_BOX, .box = center_top }, 0.4)!!;
	defer tower.free();
	test::eq(mesh::check_invariants(&tower).ok, true);
	test::eq_approx(mesh::check_invariants(&tower).volume, 1.0 + 0.7 * 0.7 * 0.4, delta: 1e-9);

	// Slicing below `y = 0.5` keeps the shoulder rim and caps the tower footprint -> volume 1.0.
	PolyMesh below_shoulder = mesh::op_bisect(&tower, { 0.0, 1.0, 0.0 }, 0.5, clear_inner: false, cap: true)!!;
	defer below_shoulder.free();
	MeshInvariants inv_bs = mesh::check_invariants(&below_shoulder);
	test::eq(inv_bs.ok, true);
	test::eq(inv_bs.genus, 0);
	test::eq_approx(inv_bs.volume, 1.0, delta: 1e-9);

	// Slicing above `y = 0.5` discards the flat shoulder flange and caps the tower base -> volume `0.7^2 * 0.4`.
	PolyMesh above_shoulder = mesh::op_bisect(&tower, { 0.0, 1.0, 0.0 }, 0.5, clear_inner: true, cap: true)!!;
	defer above_shoulder.free();
	MeshInvariants inv_as = mesh::check_invariants(&above_shoulder);
	test::eq(inv_as.ok, true);
	test::eq(inv_as.genus, 0);
	test::eq_approx(inv_as.volume, 0.7 * 0.7 * 0.4, delta: 1e-9);

	// 2. Nested concentric shells (outer shell + inner solid island) bisected at y = 0.
	PolyMesh nested = mesh::op_shell(&base, 0.1)!!;
	defer nested.free();
	PolyMesh core = mesh::prim_box(0.4, 0.4, 0.4)!!;
	defer core.free();
	nested.append(&core);
	PolyMesh nested_half = mesh::op_bisect(&nested, { 0.0, 1.0, 0.0 }, 0.0, clear_inner: false, cap: true)!!;
	defer nested_half.free();
	MeshInvariants inv_nh = mesh::check_invariants(&nested_half);
	test::eq(inv_nh.ok, true);
	test::eq(inv_nh.watertight, true);
	test::eq(inv_nh.genus, 0);
	test::eq_approx(inv_nh.volume, 0.5 * (1.0 - 0.8 * 0.8 * 0.8 + 0.4 * 0.4 * 0.4), delta: 1e-9);

	// 3. Multiple holes inside one outer cap loop: outer box enclosing two separate inner cavities.
	PolyMesh two_hole = mesh::prim_box(2.0, 1.0, 1.0)!!;
	defer two_hole.free();
	PolyMesh cav1 = mesh::prim_box(0.4, 0.8, 0.6)!!;
	defer cav1.free();
	cav1.transform(kmath::mat4d_translate({ -0.45, 0.0, 0.0 }));
	cav1.flip_winding();
	PolyMesh cav2 = mesh::prim_box(0.4, 0.8, 0.6)!!;
	defer cav2.free();
	cav2.transform(kmath::mat4d_translate({ 0.45, 0.0, 0.0 }));
	cav2.flip_winding();
	two_hole.append(&cav1);
	two_hole.append(&cav2);

	PolyMesh two_hole_cut = mesh::op_bisect(&two_hole, { 0.0, 1.0, 0.0 }, 0.0, clear_inner: false, cap: true)!!;
	defer two_hole_cut.free();
	MeshInvariants inv_2h = mesh::check_invariants(&two_hole_cut);
	test::eq(inv_2h.ok, true);
	test::eq(inv_2h.watertight, true);
	test::eq(inv_2h.genus, 0);
	test::eq_approx(inv_2h.volume, 0.5 * (2.0 - 2.0 * (0.4 * 0.8 * 0.6)), delta: 1e-9);

	// 4. Curved multi-face extrude, icosphere inset/shell, and high-aspect-ratio clamped inset.
	PolyMesh sphere = mesh::prim_sphere(1.0, 16, 12)!!;
	defer sphere.free();
	PolyMesh sp_ext = mesh::op_extrude_faces(&sphere, { .kind = TOP }, 0.15)!!;
	defer sp_ext.free();
	test::eq(mesh::check_invariants(&sp_ext).ok, true);

	PolyMesh ico = mesh::prim_icosphere(1.0, 1)!!;
	defer ico.free();
	PolyMesh ico_in = mesh::op_inset_faces(&ico, { .kind = ALL }, 0.08, 0.05)!!;
	defer ico_in.free();
	test::eq(mesh::check_invariants(&ico_in).ok, true);

	PolyMesh ico_bowl = mesh::op_shell(&ico, 0.08, open_faces: { .kind = TOP }, has_open_faces: true)!!;
	defer ico_bowl.free();
	test::eq(mesh::check_invariants(&ico_bowl).ok, true);
	test::eq(mesh::check_invariants(&ico_bowl).genus, 0);

	PolyMesh strip = mesh::prim_box(10.0, 1.0, 1.0)!!;
	defer strip.free();
	PolyMesh strip_in = mesh::op_inset_faces(&strip, { .kind = TOP }, 0.8, 0.1)!!;
	defer strip_in.free();
	MeshInvariants inv_strip = mesh::check_invariants(&strip_in);
	test::eq(inv_strip.ok, true);
	test::eq(inv_strip.degenerate_faces, (sz)0);

	// 5. Open plane bisect with cap enabled clips cleanly without crashing or adding degenerate caps.
	PolyMesh open_plane = mesh::prim_plane(2.0, 2.0, 2, 2)!!;
	defer open_plane.free();
	PolyMesh half_plane = mesh::op_bisect(&open_plane, { 1.0, 0.0, 0.0 }, 0.0, clear_inner: false, cap: true)!!;
	defer half_plane.free();
	MeshInvariants inv_hp = mesh::check_invariants(&half_plane);
	test::eq(inv_hp.non_manifold_edges, (sz)0);
	test::eq(inv_hp.degenerate_faces, (sz)0);
	test::eq_approx(inv_hp.surface_area, 2.0, delta: 1e-9);
}

fn void test_topo_tracking_allocator_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		defer box.free();

		PolyMesh ext = mesh::op_extrude_faces(&box, { .kind = TOP }, 0.5, &tracker)!!;
		defer ext.free();

		PolyMesh ext_noop = mesh::op_extrude_faces(&box, { .kind = BY_MAT, .material = 42 }, 0.5, &tracker)!!;
		defer ext_noop.free();

		PolyMesh ins = mesh::op_inset_faces(&box, { .kind = ALL }, 0.15, -0.05, &tracker)!!;
		defer ins.free();

		PolyMesh ins_noop = mesh::op_inset_faces(&box, { .kind = BY_MAT, .material = 42 }, 0.15, 0.0, &tracker)!!;
		defer ins_noop.free();

		PolyMesh shl = mesh::op_shell(&box, 0.1, open_faces: { .kind = TOP }, has_open_faces: true, allocator: &tracker)!!;
		defer shl.free();

		PolyMesh bis = mesh::op_bisect(&shl, { 0.0, 1.0, 0.0 }, 0.0, false, true, &tracker)!!;
		defer bis.free();

		PolyMesh bis_keep = mesh::op_bisect(&box, { 0.0, 1.0, 0.0 }, 5.0, false, true, &tracker)!!;
		defer bis_keep.free();

		PolyMesh bis_drop = mesh::op_bisect(&box, { 0.0, 1.0, 0.0 }, 5.0, true, true, &tracker)!!;
		defer bis_drop.free();

		PolyMesh torus = mesh::prim_torus(1.0, 0.3, 20, 12, Y, &tracker)!!;
		defer torus.free();
		PolyMesh bis_torus = mesh::op_bisect(&torus, { 1.0, 0.0, 0.0 }, 0.0, false, true, &tracker)!!;
		defer bis_torus.free();

		// Exercise error paths with the tracking allocator to ensure zero leaks on failure.
		test::@error(mesh::op_extrude_faces(&box, { .kind = TOP }, double::nan, &tracker), mesh::INVALID_TOPO_ARGS);
		test::@error(mesh::op_inset_faces(&box, { .kind = TOP }, 0.0, 0.0, &tracker), mesh::INVALID_TOPO_ARGS);
		test::@error(mesh::op_shell(&box, -0.1, {}, false, &tracker), mesh::INVALID_TOPO_ARGS);
		test::@error(mesh::op_shell(&box, 0.1, { .kind = ALL }, true, &tracker), mesh::TOPO_OP_FAILED);
		test::@error(mesh::op_bisect(&box, { 0.0, 0.0, 0.0 }, 0.0, false, true, &tracker), mesh::INVALID_TOPO_ARGS);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_bisect_preserves_and_interpolates_uvs()
{
	// Project glTF top-down box UVs onto a slab, then slice twice diagonally (hip roof pattern).
	PolyMesh slab = mesh::prim_box(4.0, 0.2, 2.0)!!;
	defer slab.free();
	mesh::op_move(&slab, 0.0, 0.1, 1.0);
	mesh::op_uv_project(&slab, BOX, scale: 0.5, flip_v: true)!!;
	test::eq(slab.uvs.len(), slab.face_verts.len());

	PolyMesh cut1 = mesh::op_bisect(&slab, { 1.0, 0.0, -1.0 }, 0.0, clear_inner: false, cap: true)!!;
	defer cut1.free();
	test::eq(cut1.uvs.len(), cut1.face_verts.len());
	test::gt(cut1.uvs.len(), (sz)0);
	test::eq(mesh::check_invariants(&cut1).watertight, true);

	// Second diagonal bisect must preserve UVs through consecutive cuts as well.
	PolyMesh cut2 = mesh::op_bisect(&cut1, { -1.0, 0.0, -1.0 }, 0.0, clear_inner: false, cap: true)!!;
	defer cut2.free();
	test::eq(cut2.uvs.len(), cut2.face_verts.len());
	test::gt(cut2.uvs.len(), (sz)0);
	test::eq(mesh::check_invariants(&cut2).watertight, true);

	// Verify top face (+Y) kept exact interpolated UVs: u = 0.5 * x, v = +0.5 * z.
	bool saw_top = false;
	for (sz fi = 0; fi < cut2.faces.len(); fi++)
	{
		Vec3d n = cut2.face_normal(fi);
		if (n.y < 0.99) continue;
		saw_top = true;
		Face f = cut2.faces[fi];
		for (sz ci = 0; ci < f.count; ci++)
		{
			Vec3d p = cut2.verts[cut2.face_verts[f.start + ci]];
			Vec2f uv = cut2.uvs[f.start + ci];
			test::eq_approx((double)uv.x, p.x * 0.5, delta: 1e-5);
			test::eq_approx((double)uv.y, p.z * 0.5, delta: 1e-5);
		}
	}
	test::eq(saw_top, true);

	// Uncapped bisect also preserves exact per-corner UV count.
	PolyMesh open_cut = mesh::op_bisect(&slab, { 1.0, 0.0, 0.0 }, 0.25, clear_inner: true, cap: false)!!;
	defer open_cut.free();
	test::eq(open_cut.uvs.len(), open_cut.face_verts.len());
	test::gt(open_cut.uvs.len(), (sz)0);
}
