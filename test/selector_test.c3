module kiln_selector_test @test;

import std::collections::list;
import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

macro PolyMesh make_l_bracket(Allocator allocator = mem)
{
	// 6-vertex L-profile in XY (`x in [0, 2], y in [0, 2]` minus `[1, 2] x [1, 2]`)
	// extruded across `z in [-0.5, 0.5]`. Inner concave crease connects verts 3 and 9.
	PolyMesh m;
	m.init(allocator);

	// Front ring (`z = +0.5`), CCW looking from +Z.
	m.add_vert({ 0.0, 0.0,  0.5 }); // 0
	m.add_vert({ 2.0, 0.0,  0.5 }); // 1
	m.add_vert({ 2.0, 1.0,  0.5 }); // 2
	m.add_vert({ 1.0, 1.0,  0.5 }); // 3 (inner concave corner)
	m.add_vert({ 1.0, 2.0,  0.5 }); // 4
	m.add_vert({ 0.0, 2.0,  0.5 }); // 5

	// Back ring (`z = -0.5`).
	m.add_vert({ 0.0, 0.0, -0.5 }); // 6
	m.add_vert({ 2.0, 0.0, -0.5 }); // 7
	m.add_vert({ 2.0, 1.0, -0.5 }); // 8
	m.add_vert({ 1.0, 1.0, -0.5 }); // 9 (inner concave corner)
	m.add_vert({ 1.0, 2.0, -0.5 }); // 10
	m.add_vert({ 0.0, 2.0, -0.5 }); // 11

	m.add_face({ 0, 1, 2, 3, 4, 5 });    // +Z concave L-face
	m.add_face({ 11, 10, 9, 8, 7, 6 });  // -Z concave L-face
	for (uint i = 0; i < 6; i++)
	{
		uint j = (i + 1) % 6;
		m.add_face({ 6 + i, 6 + j, j, i });
	}

	return m;
}

macro PolyMesh make_recessed_pocket_box(Allocator allocator = mem)
{
	// Outer box `[-1, 1]^3` with a top recessed square pocket `[-0.5, 0.5] x [0.5, 1.0] x [-0.5, 0.5]`.
	PolyMesh m;
	m.init(allocator);

	// Outer bottom (`y = -1`): 0..3
	m.add_vert({ -1.0, -1.0, -1.0 }); // 0
	m.add_vert({  1.0, -1.0, -1.0 }); // 1
	m.add_vert({  1.0, -1.0,  1.0 }); // 2
	m.add_vert({ -1.0, -1.0,  1.0 }); // 3

	// Outer top (`y = +1`): 4..7
	m.add_vert({ -1.0,  1.0, -1.0 }); // 4
	m.add_vert({  1.0,  1.0, -1.0 }); // 5
	m.add_vert({  1.0,  1.0,  1.0 }); // 6
	m.add_vert({ -1.0,  1.0,  1.0 }); // 7

	// Pocket lip (`y = +1`): 8..11
	m.add_vert({ -0.5,  1.0, -0.5 }); // 8
	m.add_vert({  0.5,  1.0, -0.5 }); // 9
	m.add_vert({  0.5,  1.0,  0.5 }); // 10
	m.add_vert({ -0.5,  1.0,  0.5 }); // 11

	// Pocket floor (`y = +0.5`): 12..15
	m.add_vert({ -0.5,  0.5, -0.5 }); // 12
	m.add_vert({  0.5,  0.5, -0.5 }); // 13
	m.add_vert({  0.5,  0.5,  0.5 }); // 14
	m.add_vert({ -0.5,  0.5,  0.5 }); // 15

	// Bottom cap (-Y).
	m.add_face({ 0, 1, 2, 3 });

	// Four outer walls.
	m.add_face({ 1, 0, 4, 5 }); // -Z back
	m.add_face({ 2, 1, 5, 6 }); // +X right
	m.add_face({ 3, 2, 6, 7 }); // +Z front
	m.add_face({ 0, 3, 7, 4 }); // -X left

	// Four coplanar top rim trapezoids (+Y).
	m.add_face({ 5, 4, 8, 9 });
	m.add_face({ 6, 5, 9, 10 });
	m.add_face({ 7, 6, 10, 11 });
	m.add_face({ 4, 7, 11, 8 });

	// Four inner pocket walls (normals point inward into the pocket).
	m.add_face({ 9, 8, 12, 13 });   // +Z into pocket
	m.add_face({ 10, 9, 13, 14 });  // -X into pocket
	m.add_face({ 11, 10, 14, 15 }); // -Z into pocket
	m.add_face({ 8, 11, 15, 12 });  // +X into pocket

	// Pocket floor (+Y).
	m.add_face({ 15, 14, 13, 12 });

	return m;
}

macro bool edge_list_contains(edges, uint u, uint v)
{
	uint a = u < v ? u : v;
	uint b = u < v ? v : u;
	foreach (e : edges)
	{
		if (e.a == a && e.b == b) return true;
	}
	return false;
}

fn void test_parse_face_selectors()
{
	test::eq(mesh::parse_face_selector("all")!!.kind, FaceSelectorKind.ALL);
	test::eq(mesh::parse_face_selector("TOP")!!.kind, FaceSelectorKind.TOP);
	test::eq(mesh::parse_face_selector("Bottom")!!.kind, FaceSelectorKind.BOTTOM);
	test::eq(mesh::parse_face_selector("front")!!.kind, FaceSelectorKind.FRONT);
	test::eq(mesh::parse_face_selector("BACK")!!.kind, FaceSelectorKind.BACK);
	test::eq(mesh::parse_face_selector("Left")!!.kind, FaceSelectorKind.LEFT);
	test::eq(mesh::parse_face_selector("RIGHT")!!.kind, FaceSelectorKind.RIGHT);
	test::eq(mesh::parse_face_selector("SiDeS")!!.kind, FaceSelectorKind.SIDES);

	test::@error(mesh::parse_face_selector(""), mesh::INVALID_SELECTOR);
	test::@error(mesh::parse_face_selector("up"), mesh::INVALID_SELECTOR);
	test::@error(mesh::parse_face_selector("top_rim"), mesh::INVALID_SELECTOR);
	test::@error(mesh::parse_face_selector(" top"), mesh::INVALID_SELECTOR);
	test::@error(mesh::parse_face_selector("by_normal"), mesh::INVALID_SELECTOR);
}

fn void test_parse_edge_selectors()
{
	test::eq(mesh::parse_edge_selector("all")!!.kind, EdgeSelectorKind.ALL);
	test::eq(mesh::parse_edge_selector("VERTICAL")!!.kind, EdgeSelectorKind.VERTICAL);
	test::eq(mesh::parse_edge_selector("Horizontal")!!.kind, EdgeSelectorKind.HORIZONTAL);
	test::eq(mesh::parse_edge_selector("top_rim")!!.kind, EdgeSelectorKind.TOP_RIM);
	test::eq(mesh::parse_edge_selector("BOTTOM_RIM")!!.kind, EdgeSelectorKind.BOTTOM_RIM);
	test::eq(mesh::parse_edge_selector("Outer_Rim")!!.kind, EdgeSelectorKind.OUTER_RIM);
	test::eq(mesh::parse_edge_selector("boundary")!!.kind, EdgeSelectorKind.BOUNDARY);

	EdgeSelector sharp_def = mesh::parse_edge_selector("sharp")!!;
	test::eq(sharp_def.kind, EdgeSelectorKind.SHARP);
	test::eq_approx(sharp_def.sharp_deg, 30.0, delta: 1e-9);

	EdgeSelector sharp_45 = mesh::parse_edge_selector("SHARP:45")!!;
	test::eq(sharp_45.kind, EdgeSelectorKind.SHARP);
	test::eq_approx(sharp_45.sharp_deg, 45.0, delta: 1e-9);

	EdgeSelector sharp_frac = mesh::parse_edge_selector("Sharp:22.5")!!;
	test::eq(sharp_frac.kind, EdgeSelectorKind.SHARP);
	test::eq_approx(sharp_frac.sharp_deg, 22.5, delta: 1e-9);

	EdgeSelector sharp_180 = mesh::parse_edge_selector("sharp:180")!!;
	test::eq(sharp_180.kind, EdgeSelectorKind.SHARP);
	test::eq_approx(sharp_180.sharp_deg, 180.0, delta: 1e-9);

	test::@error(mesh::parse_edge_selector(""), mesh::INVALID_SELECTOR);
	test::@error(mesh::parse_edge_selector("top"), mesh::INVALID_SELECTOR);
	test::@error(mesh::parse_edge_selector("sharp:"), mesh::INVALID_SELECTOR);
	test::@error(mesh::parse_edge_selector("sharp:0"), mesh::INVALID_SELECTOR);
	test::@error(mesh::parse_edge_selector("sharp:-5"), mesh::INVALID_SELECTOR);
	test::@error(mesh::parse_edge_selector("sharp:181"), mesh::INVALID_SELECTOR);
	test::@error(mesh::parse_edge_selector("sharp:abc"), mesh::INVALID_SELECTOR);
	test::@error(mesh::parse_edge_selector("sharp:nan"), mesh::INVALID_SELECTOR);
	test::@error(mesh::parse_edge_selector("sharp:inf"), mesh::INVALID_SELECTOR);
	test::@error(mesh::parse_edge_selector("sharp: 45"), mesh::INVALID_SELECTOR);
	test::@error(mesh::parse_edge_selector("sharp:45 "), mesh::INVALID_SELECTOR);
}

fn void test_face_selectors_on_box()
{
	PolyMesh box = mesh::prim_box(2.0, 4.0, 6.0)!!;
	defer box.free();

	List {sz} all = mesh::select_faces(&box, { .kind = ALL });
	defer all.free();
	test::eq(all.len(), 6);

	List {sz} top = mesh::select_faces(&box, mesh::parse_face_selector("top")!!);
	defer top.free();
	test::eq(top.len(), 1);
	Vec3d c_top = mesh::face_centroid(&box, top[0]);
	test::eq_approx(c_top.x, 0.0, delta: 1e-9);
	test::eq_approx(c_top.y, 2.0, delta: 1e-9);
	test::eq_approx(c_top.z, 0.0, delta: 1e-9);

	List {sz} bot = mesh::select_faces(&box, { .kind = BOTTOM });
	defer bot.free();
	test::eq(bot.len(), 1);
	test::eq_approx(mesh::face_centroid(&box, bot[0]).y, -2.0, delta: 1e-9);

	List {sz} front = mesh::select_faces(&box, { .kind = FRONT });
	defer front.free();
	test::eq(front.len(), 1);
	test::eq_approx(mesh::face_centroid(&box, front[0]).z, 3.0, delta: 1e-9);

	List {sz} back = mesh::select_faces(&box, { .kind = BACK });
	defer back.free();
	test::eq(back.len(), 1);
	test::eq_approx(mesh::face_centroid(&box, back[0]).z, -3.0, delta: 1e-9);

	List {sz} right = mesh::select_faces(&box, { .kind = RIGHT });
	defer right.free();
	test::eq(right.len(), 1);
	test::eq_approx(mesh::face_centroid(&box, right[0]).x, 1.0, delta: 1e-9);

	List {sz} left = mesh::select_faces(&box, { .kind = LEFT });
	defer left.free();
	test::eq(left.len(), 1);
	test::eq_approx(mesh::face_centroid(&box, left[0]).x, -1.0, delta: 1e-9);

	List {sz} sides = mesh::select_faces(&box, { .kind = SIDES });
	defer sides.free();
	test::eq(sides.len(), 4);
	foreach (fi : sides)
	{
		test::ne(fi, top[0]);
		test::ne(fi, bot[0]);
	}

	// BY_NORMAL: unnormalized direction with default 30-deg tolerance matches +Y top only.
	List {sz} by_up = mesh::select_faces(&box, { .kind = BY_NORMAL, .normal = { 0, 5, 0 } });
	defer by_up.free();
	test::eq(by_up.len(), 1);
	test::eq(by_up[0], top[0]);

	// Diagonal direction `(1, 1, 0)` is 45 deg from both +X and +Y.
	List {sz} diag_50 = mesh::select_faces(&box, { .kind = BY_NORMAL, .normal = { 1, 1, 0 }, .angle_deg = 50.0 });
	defer diag_50.free();
	test::eq(diag_50.len(), 2);

	List {sz} diag_40 = mesh::select_faces(&box, { .kind = BY_NORMAL, .normal = { 1, 1, 0 }, .angle_deg = 40.0 });
	defer diag_40.free();
	test::eq(diag_40.len(), 0);

	List {sz} zero_n = mesh::select_faces(&box, { .kind = BY_NORMAL, .normal = { 0, 0, 0 }, .angle_deg = 90.0 });
	defer zero_n.free();
	test::eq(zero_n.len(), 0);

	// BY_BOX: match upper centroid only.
	Aabb3d upper;
	upper.expand({ -2.0, 0.5, -4.0 });
	upper.expand({  2.0, 3.0,  4.0 });
	List {sz} in_upper = mesh::select_faces(&box, { .kind = BY_BOX, .box = upper });
	defer in_upper.free();
	test::eq(in_upper.len(), 1);
	test::eq(in_upper[0], top[0]);

	// BY_BOX: struct literal with min/max (without explicit `.valid = true`) matches equatorial side centroids.
	List {sz} in_mid = mesh::select_faces(&box, {
		.kind = BY_BOX,
		.box = { .min = { -2.0, -0.1, -4.0 }, .max = { 2.0, 0.1, 4.0 } },
	});
	defer in_mid.free();
	test::eq(in_mid.len(), 4);

	// BY_BOX: default empty Aabb3d matches nothing.
	List {sz} empty_box = mesh::select_faces(&box, { .kind = BY_BOX });
	defer empty_box.free();
	test::eq(empty_box.len(), 0);
}

fn void test_edge_selectors_on_box()
{
	PolyMesh box = mesh::prim_box(1.0, 2.0, 3.0)!!;
	defer box.free();

	List {UndirectedEdge} edges = mesh::extract_edges(&box);
	defer edges.free();
	test::eq(edges.len(), 12);
	foreach (e : edges)
	{
		test::lt(e.a, e.b);
		test::ge(e.face_a, 0);
		test::ge(e.face_b, 0);
		test::eq(e.is_boundary, false);
		test::eq(e.is_non_manifold, false);
		test::eq_approx(e.dihedral_deg, 90.0, delta: 1e-6);
	}

	// Extraction order is deterministic across repeated calls.
	List {UndirectedEdge} edges2 = mesh::extract_edges(&box);
	defer edges2.free();
	test::eq(edges2.len(), edges.len());
	for (sz i = 0; i < edges.len(); i++)
	{
		test::eq(edges[i].a, edges2[i].a);
		test::eq(edges[i].b, edges2[i].b);
		test::eq(edges[i].face_a, edges2[i].face_a);
		test::eq(edges[i].face_b, edges2[i].face_b);
	}

	List {UndirectedEdge} all = mesh::select_edges(&box, { .kind = ALL });
	defer all.free();
	test::eq(all.len(), 12);

	List {UndirectedEdge} vert = mesh::select_edges(&box, { .kind = VERTICAL });
	defer vert.free();
	test::eq(vert.len(), 4);

	List {UndirectedEdge} horiz = mesh::select_edges(&box, { .kind = HORIZONTAL });
	defer horiz.free();
	test::eq(horiz.len(), 8);

	List {UndirectedEdge} top_rim = mesh::select_edges(&box, { .kind = TOP_RIM });
	defer top_rim.free();
	test::eq(top_rim.len(), 4);

	List {UndirectedEdge} bot_rim = mesh::select_edges(&box, { .kind = BOTTOM_RIM });
	defer bot_rim.free();
	test::eq(bot_rim.len(), 4);

	List {UndirectedEdge} outer_rim = mesh::select_edges(&box, { .kind = OUTER_RIM });
	defer outer_rim.free();
	test::eq(outer_rim.len(), 12);

	List {UndirectedEdge} sharp_def = mesh::select_edges(&box, { .kind = SHARP });
	defer sharp_def.free();
	test::eq(sharp_def.len(), 12);

	List {UndirectedEdge} sharp_90 = mesh::select_edges(&box, mesh::parse_edge_selector("sharp:90")!!);
	defer sharp_90.free();
	test::eq(sharp_90.len(), 12);

	List {UndirectedEdge} sharp_95 = mesh::select_edges(&box, mesh::parse_edge_selector("sharp:95")!!);
	defer sharp_95.free();
	test::eq(sharp_95.len(), 0);

	List {UndirectedEdge} boundary = mesh::select_edges(&box, { .kind = BOUNDARY });
	defer boundary.free();
	test::eq(boundary.len(), 0);
}

fn void test_cylinder_selectors_and_sharp_threshold()
{
	const int SEGS = 24;
	PolyMesh cyl = mesh::prim_cyl(1.0, 2.0, SEGS)!!;
	defer cyl.free();

	List {sz} top = mesh::select_faces(&cyl, { .kind = TOP });
	defer top.free();
	test::eq(top.len(), 1);

	List {sz} bot = mesh::select_faces(&cyl, { .kind = BOTTOM });
	defer bot.free();
	test::eq(bot.len(), 1);

	List {sz} sides = mesh::select_faces(&cyl, { .kind = SIDES });
	defer sides.free();
	test::eq(sides.len(), SEGS);

	List {UndirectedEdge} all = mesh::extract_edges(&cyl);
	defer all.free();
	test::eq(all.len(), SEGS * 3);

	List {UndirectedEdge} top_rim = mesh::select_edges(&cyl, { .kind = TOP_RIM });
	defer top_rim.free();
	test::eq(top_rim.len(), SEGS);

	List {UndirectedEdge} bot_rim = mesh::select_edges(&cyl, { .kind = BOTTOM_RIM });
	defer bot_rim.free();
	test::eq(bot_rim.len(), SEGS);

	List {UndirectedEdge} vert = mesh::select_edges(&cyl, { .kind = VERTICAL });
	defer vert.free();
	test::eq(vert.len(), SEGS);
	foreach (e : vert)
	{
		test::eq_approx(e.dihedral_deg, 360.0 / (double)SEGS, delta: 1e-6);
	}

	List {UndirectedEdge} horiz = mesh::select_edges(&cyl, { .kind = HORIZONTAL });
	defer horiz.free();
	test::eq(horiz.len(), SEGS * 2);

	// Side edges are 15 deg, cap edges are 90 deg.
	List {UndirectedEdge} sharp_30 = mesh::select_edges(&cyl, mesh::parse_edge_selector("sharp")!!);
	defer sharp_30.free();
	test::eq(sharp_30.len(), SEGS * 2);

	List {UndirectedEdge} sharp_10 = mesh::select_edges(&cyl, mesh::parse_edge_selector("sharp:10")!!);
	defer sharp_10.free();
	test::eq(sharp_10.len(), SEGS * 3);

	List {UndirectedEdge} outer = mesh::select_edges(&cyl, { .kind = OUTER_RIM });
	defer outer.free();
	test::eq(outer.len(), SEGS * 2);

	// 8-segment cylinder has exact 45-degree side creases and 90-degree cap rims.
	PolyMesh oct = mesh::prim_cyl(1.0, 2.0, 8)!!;
	defer oct.free();

	List {UndirectedEdge} oct_45 = mesh::select_edges(&oct, mesh::parse_edge_selector("sharp:45")!!);
	defer oct_45.free();
	test::eq(oct_45.len(), 24);

	List {UndirectedEdge} oct_50 = mesh::select_edges(&oct, mesh::parse_edge_selector("sharp:50")!!);
	defer oct_50.free();
	test::eq(oct_50.len(), 16);
}

fn void test_plane_boundary_and_coplanar_edges()
{
	PolyMesh plane1 = mesh::prim_plane(2.0, 2.0, 1, 1)!!;
	defer plane1.free();

	List {UndirectedEdge} e1 = mesh::extract_edges(&plane1);
	defer e1.free();
	test::eq(e1.len(), 4);
	foreach (e : e1)
	{
		test::eq(e.is_boundary, true);
		test::eq(e.is_non_manifold, false);
		test::eq(e.face_b, -1);
		test::eq_approx(e.dihedral_deg, 0.0, delta: 1e-6);
	}

	List {UndirectedEdge} b1 = mesh::select_edges(&plane1, { .kind = BOUNDARY });
	defer b1.free();
	test::eq(b1.len(), 4);

	List {UndirectedEdge} top_rim1 = mesh::select_edges(&plane1, { .kind = TOP_RIM });
	defer top_rim1.free();
	test::eq(top_rim1.len(), 4);

	List {UndirectedEdge} outer1 = mesh::select_edges(&plane1, { .kind = OUTER_RIM });
	defer outer1.free();
	test::eq(outer1.len(), 4);

	List {UndirectedEdge} sharp1 = mesh::select_edges(&plane1, { .kind = SHARP });
	defer sharp1.free();
	test::eq(sharp1.len(), 0);

	// 2x2 subdivided plane has 8 outer boundary edges and 4 coplanar interior edges.
	PolyMesh plane2 = mesh::prim_plane(2.0, 2.0, 2, 2)!!;
	defer plane2.free();

	List {UndirectedEdge} b2 = mesh::select_edges(&plane2, { .kind = BOUNDARY });
	defer b2.free();
	test::eq(b2.len(), 8);

	List {UndirectedEdge} top_rim2 = mesh::select_edges(&plane2, { .kind = TOP_RIM });
	defer top_rim2.free();
	test::eq(top_rim2.len(), 8);

	List {UndirectedEdge} outer2 = mesh::select_edges(&plane2, { .kind = OUTER_RIM });
	defer outer2.free();
	test::eq(outer2.len(), 8);

	List {UndirectedEdge} sharp2 = mesh::select_edges(&plane2, { .kind = SHARP });
	defer sharp2.free();
	test::eq(sharp2.len(), 0);

	// Flipped plane faces -Y -> bottom_rim instead of top_rim.
	plane1.flip_winding();
	List {UndirectedEdge} bot_rim_flipped = mesh::select_edges(&plane1, { .kind = BOTTOM_RIM });
	defer bot_rim_flipped.free();
	test::eq(bot_rim_flipped.len(), 4);

	List {UndirectedEdge} top_rim_flipped = mesh::select_edges(&plane1, { .kind = TOP_RIM });
	defer top_rim_flipped.free();
	test::eq(top_rim_flipped.len(), 0);
}

fn void test_outer_rim_convex_vs_concave()
{
	// 1. Extruded L-bracket: 18 sharp 90-deg edges, 17 convex outer + 1 concave inner crease (3, 9).
	PolyMesh l = make_l_bracket();
	defer l.free();

	MeshInvariants l_inv = mesh::check_invariants(&l);
	test::eq(l_inv.ok, true);
	test::eq(l_inv.edges, 18);

	List {UndirectedEdge} l_sharp = mesh::select_edges(&l, { .kind = SHARP });
	defer l_sharp.free();
	test::eq(l_sharp.len(), 18);
	test::eq(edge_list_contains(l_sharp, 3, 9), true);

	List {UndirectedEdge} l_outer = mesh::select_edges(&l, { .kind = OUTER_RIM });
	defer l_outer.free();
	test::eq(l_outer.len(), 17);
	test::eq(edge_list_contains(l_outer, 3, 9), false);

	// 2. Box with recessed top pocket: 28 edges = 4 coplanar top diagonals + 16 convex + 8 concave.
	PolyMesh pocket = make_recessed_pocket_box();
	defer pocket.free();

	MeshInvariants p_inv = mesh::check_invariants(&pocket);
	test::eq(p_inv.ok, true);
	test::eq(p_inv.genus, 0);
	test::eq(p_inv.edges, 28);

	List {UndirectedEdge} p_sharp = mesh::select_edges(&pocket, { .kind = SHARP });
	defer p_sharp.free();
	test::eq(p_sharp.len(), 24);

	List {UndirectedEdge} p_outer = mesh::select_edges(&pocket, { .kind = OUTER_RIM });
	defer p_outer.free();
	test::eq(p_outer.len(), 16);

	// Concave pocket vertical corners and floor edges must be excluded from OUTER_RIM.
	test::eq(edge_list_contains(p_outer, 8, 12), false);
	test::eq(edge_list_contains(p_outer, 9, 13), false);
	test::eq(edge_list_contains(p_outer, 10, 14), false);
	test::eq(edge_list_contains(p_outer, 11, 15), false);
	test::eq(edge_list_contains(p_outer, 12, 13), false);
	test::eq(edge_list_contains(p_outer, 13, 14), false);
	test::eq(edge_list_contains(p_outer, 14, 15), false);
	test::eq(edge_list_contains(p_outer, 15, 12), false);

	// Convex outer box edges and pocket lip edges must be included.
	test::eq(edge_list_contains(p_outer, 4, 5), true);
	test::eq(edge_list_contains(p_outer, 0, 4), true);
	test::eq(edge_list_contains(p_outer, 8, 9), true);
}

fn void test_non_manifold_edge_detection()
{
	PolyMesh m;
	m.init(mem);
	defer m.free();

	// Three fins meeting along edge (0, 1).
	m.add_vert({ 0, 0, 0 });  // 0
	m.add_vert({ 0, 1, 0 });  // 1
	m.add_vert({ 1, 1, 0 });  // 2
	m.add_vert({ 1, 0, 0 });  // 3
	m.add_vert({ -1, 1, 0 }); // 4
	m.add_vert({ -1, 0, 0 }); // 5
	m.add_vert({ 0, 1, 1 });  // 6
	m.add_vert({ 0, 0, 1 });  // 7

	m.add_face({ 0, 3, 2, 1 });
	m.add_face({ 0, 1, 4, 5 });
	m.add_face({ 0, 1, 6, 7 });

	List {UndirectedEdge} edges = mesh::extract_edges(&m);
	defer edges.free();
	test::eq(edges.len(), 10);

	sz non_manifold_count = 0;
	sz boundary_count = 0;
	foreach (e : edges)
	{
		if (e.a == 0 && e.b == 1)
		{
			test::eq(e.is_non_manifold, true);
			test::eq(e.is_boundary, false);
			non_manifold_count++;
		}
		else
		{
			test::eq(e.is_non_manifold, false);
			test::eq(e.is_boundary, true);
			boundary_count++;
		}
	}
	test::eq(non_manifold_count, 1);
	test::eq(boundary_count, 9);
}

fn void test_op_set_faces_material_and_by_mat()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();

	mesh::op_set_faces_material(&box, { .kind = TOP }, 1);
	mesh::op_set_faces_material(&box, { .kind = BOTTOM }, 2);
	mesh::op_set_faces_material(&box, { .kind = FRONT }, 3);

	List {sz} m0 = mesh::select_faces(&box, { .kind = BY_MAT, .material = 0 });
	defer m0.free();
	test::eq(m0.len(), 3);

	List {sz} m1 = mesh::select_faces(&box, { .kind = BY_MAT, .material = 1 });
	defer m1.free();
	test::eq(m1.len(), 1);

	List {sz} m2 = mesh::select_faces(&box, { .kind = BY_MAT, .material = 2 });
	defer m2.free();
	test::eq(m2.len(), 1);

	List {sz} m3 = mesh::select_faces(&box, { .kind = BY_MAT, .material = 3 });
	defer m3.free();
	test::eq(m3.len(), 1);

	List {sz} m99 = mesh::select_faces(&box, { .kind = BY_MAT, .material = 99 });
	defer m99.free();
	test::eq(m99.len(), 0);

	// Reassigning all sides overwrites front without touching top or bottom.
	mesh::op_set_faces_material(&box, { .kind = SIDES }, 4);

	List {sz} m4 = mesh::select_faces(&box, { .kind = BY_MAT, .material = 4 });
	defer m4.free();
	test::eq(m4.len(), 4);

	List {sz} m3_after = mesh::select_faces(&box, { .kind = BY_MAT, .material = 3 });
	defer m3_after.free();
	test::eq(m3_after.len(), 0);

	List {sz} m1_after = mesh::select_faces(&box, { .kind = BY_MAT, .material = 1 });
	defer m1_after.free();
	test::eq(m1_after.len(), 1);
}

fn void test_empty_mesh_and_no_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		PolyMesh empty;
		empty.init(&tracker);
		defer empty.free();

		List {sz} ef = mesh::select_faces(&empty, { .kind = ALL }, &tracker);
		defer ef.free();
		test::eq(ef.len(), 0);

		List {UndirectedEdge} ee = mesh::extract_edges(&empty, &tracker);
		defer ee.free();
		test::eq(ee.len(), 0);

		List {UndirectedEdge} es = mesh::select_edges(&empty, { .kind = OUTER_RIM }, &tracker);
		defer es.free();
		test::eq(es.len(), 0);

		mesh::op_set_faces_material(&empty, { .kind = TOP }, 1);
	}
	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);

	{
		PolyMesh cyl = mesh::prim_cyl(0.5, 1.5, 16, Y, &tracker)!!;
		defer cyl.free();

		mesh::op_set_faces_material(&cyl, mesh::parse_face_selector("top")!!, 2);
		mesh::op_set_faces_material(&cyl, mesh::parse_face_selector("sides")!!, 3);

		List {sz} f_mat = mesh::select_faces(&cyl, { .kind = BY_MAT, .material = 3 }, &tracker);
		defer f_mat.free();
		test::eq(f_mat.len(), 16);

		List {sz} f_norm = mesh::select_faces(&cyl, { .kind = BY_NORMAL, .normal = { 0, 1, 0 }, .angle_deg = 20.0 }, &tracker);
		defer f_norm.free();
		test::eq(f_norm.len(), 1);

		List {UndirectedEdge} e_all = mesh::extract_edges(&cyl, &tracker);
		defer e_all.free();
		test::eq(e_all.len(), 48);

		List {UndirectedEdge} e_sharp = mesh::select_edges(&cyl, mesh::parse_edge_selector("sharp:45")!!, &tracker);
		defer e_sharp.free();
		test::eq(e_sharp.len(), 32);

		List {UndirectedEdge} e_outer = mesh::select_edges(&cyl, mesh::parse_edge_selector("outer_rim")!!, &tracker);
		defer e_outer.free();
		test::eq(e_outer.len(), 32);

		PolyMesh pocket = make_recessed_pocket_box(&tracker);
		defer pocket.free();

		List {UndirectedEdge} p_outer = mesh::select_edges(&pocket, { .kind = OUTER_RIM }, &tracker);
		defer p_outer.free();
		test::eq(p_outer.len(), 16);

		// Verify `tmem` works cleanly inside an outer `@pool()` without heap leaks.
		@pool()
		{
			List {sz} t_faces = mesh::select_faces(&cyl, { .kind = SIDES }, tmem);
			test::eq(t_faces.len(), 16);

			List {UndirectedEdge} t_edges = mesh::extract_edges(&cyl, tmem);
			test::eq(t_edges.len(), 48);

			List {UndirectedEdge} t_rim = mesh::select_edges(&cyl, { .kind = TOP_RIM }, tmem);
			test::eq(t_rim.len(), 16);
		};
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_sloped_edges_on_cones()
{
	// Shallow cone (r=2, h=1): slant |dy|/len ~= 0.447 -> neither VERTICAL (>0.7) nor HORIZONTAL (<0.3).
	PolyMesh shallow = mesh::prim_cone(2.0, 0.0, 1.0, 8)!!;
	defer shallow.free();

	List {UndirectedEdge} s_vert = mesh::select_edges(&shallow, { .kind = VERTICAL });
	defer s_vert.free();
	test::eq(s_vert.len(), 0);

	List {UndirectedEdge} s_horiz = mesh::select_edges(&shallow, { .kind = HORIZONTAL });
	defer s_horiz.free();
	test::eq(s_horiz.len(), 8);

	List {UndirectedEdge} s_bot = mesh::select_edges(&shallow, { .kind = BOTTOM_RIM });
	defer s_bot.free();
	test::eq(s_bot.len(), 8);

	// Steep cone (r=0.5, h=2): slant |dy|/len ~= 0.970 -> VERTICAL.
	PolyMesh steep = mesh::prim_cone(0.5, 0.0, 2.0, 8)!!;
	defer steep.free();

	List {UndirectedEdge} st_vert = mesh::select_edges(&steep, { .kind = VERTICAL });
	defer st_vert.free();
	test::eq(st_vert.len(), 8);

	List {UndirectedEdge} st_horiz = mesh::select_edges(&steep, { .kind = HORIZONTAL });
	defer st_horiz.free();
	test::eq(st_horiz.len(), 8);
}
