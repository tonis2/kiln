module kiln::lint_collider_test @test;

import std::core::mem;
import std::core::test;
import std::io::file;
import std::math;
import std::math::vector;
import gltf;
import kiln::glb;
import kiln::kmath;
import kiln::mesh;
import kiln::tex;

macro PolyMesh make_grounded_box(double w, double h, double d, double dx = 0.0, double dy = 0.0, double dz = 0.0)
{
	PolyMesh box = mesh::prim_box(w, h, d, mem)!!;
	mesh::op_ground(&box);
	if (dx != 0.0 || dy != 0.0 || dz != 0.0) mesh::op_move(&box, dx, dy, dz);
	return box;
}

// Watertight 2m x 2m x 1m concave L-prism resting on y = 0 with 0.6m-thick arms.
macro PolyMesh make_concave_l_prism()
{
	PolyMesh m;
	m.init(mem);

	double[2][6] pts = {
		{ 0.0, 0.0 },
		{ 2.0, 0.0 },
		{ 2.0, 0.6 },
		{ 0.6, 0.6 },
		{ 0.6, 2.0 },
		{ 0.0, 2.0 },
	};

	// Front ring (0..5) at z = +0.5, back ring (6..11) at z = -0.5.
	for (sz i = 0; i < 6; i++) m.add_vert({ pts[i][0], pts[i][1], 0.5 });
	for (sz i = 0; i < 6; i++) m.add_vert({ pts[i][0], pts[i][1], -0.5 });

	// Front (+Z) split into two convex quads.
	m.add_face({ 0, 1, 2, 3 });
	m.add_face({ 0, 3, 4, 5 });
	// Back (-Z).
	m.add_face({ 6, 9, 8, 7 });
	m.add_face({ 6, 11, 10, 9 });
	// Perimeter walls.
	for (uint i = 0; i < 6; i++)
	{
		uint j = (i + 1) % 6;
		m.add_face({ i, 6 + i, 6 + j, j });
	}

	return m;
}

macro bool has_issue(SceneLintReport* rep, String part, String code)
{
	foreach (&iss : rep.issues)
	{
		if (iss.part == part && iss.code == code) return true;
	}
	return false;
}

macro bool has_pair_issue(SceneLintReport* rep, String a, String b, String code)
{
	foreach (&iss : rep.issues)
	{
		if (iss.code != code) continue;
		if ((iss.part == a && iss.other_part == b) || (iss.part == b && iss.other_part == a)) return true;
	}
	return false;
}

// ============================================================================
// Part 1: Assembly Lint Tests
// ============================================================================

fn void test_lint_flush_stacked_boxes_contact()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	PolyMesh base = make_grounded_box(1.0, 1.0, 1.0);
	PolyMesh top = make_grounded_box(1.0, 1.0, 1.0, dy: 1.0);
	PolyMesh cap = make_grounded_box(0.5, 0.3, 0.5, dy: 2.0);
	scene.set_part("base", base);
	scene.set_part("top", top);
	scene.set_part("cap", cap);

	SceneLintReport rep = mesh::lint_scene(&scene);
	defer rep.free();

	test::eq(rep.total_parts, 3);
	test::eq(rep.issues.len(), 0);
	test::eq(rep.parts[0].grounded, true);
	test::eq(rep.parts[0].supported, true);
	test::eq(rep.parts[1].grounded, false);
	test::eq(rep.parts[1].supported, true);
	test::eq(rep.parts[2].grounded, false);
	test::eq(rep.parts[2].supported, true);

	test::eq(rep.relations.len(), 2);
	foreach (&rel : rep.relations)
	{
		test::eq(rel.kind, ContactKind.CONTACT);
		test::eq_approx(rel.distance, 0.0, delta: 1e-4);
		test::eq_approx(rel.penetration, 0.0, delta: 1e-6);
	}

	// Single-part filter on `top` still sees full neighbor support graph and reports 0 issues.
	LintOptions only_top = mesh::default_lint_options();
	only_top.part_name = "top";
	SceneLintReport rep_top = mesh::lint_scene(&scene, only_top);
	defer rep_top.free();
	test::eq(rep_top.issues.len(), 0);
}

fn void test_lint_intersecting_boxes()
{
	// Case A: identical footprint overlapping by 0.2m along Y (catches coplanar-side containment).
	mesh::Scene scene_a;
	scene_a.init(mem);
	defer scene_a.free();

	scene_a.set_part("lower", make_grounded_box(1.0, 1.0, 1.0));
	scene_a.set_part("upper", make_grounded_box(1.0, 1.0, 1.0, dy: 0.8));

	SceneLintReport rep_a = mesh::lint_scene(&scene_a);
	defer rep_a.free();

	test::eq(rep_a.relations.len(), 1);
	test::eq(rep_a.relations[0].kind, ContactKind.INTERSECTING);
	test::eq_approx(rep_a.relations[0].distance, 0.0, delta: 1e-6);
	test::gt(rep_a.relations[0].penetration, 0.15);
	test::eq(has_pair_issue(&rep_a, "lower", "upper", "intersecting"), true);
	test::eq(rep_a.parts[1].supported, true);

	// Case B: smaller box piercing transversely into a wider base by 0.2m.
	mesh::Scene scene_b;
	scene_b.init(mem);
	defer scene_b.free();

	scene_b.set_part("base", make_grounded_box(2.0, 1.0, 2.0));
	scene_b.set_part("peg", make_grounded_box(0.4, 1.0, 0.4, dy: 0.8));

	SceneLintReport rep_b = mesh::lint_scene(&scene_b);
	defer rep_b.free();

	test::eq(rep_b.relations.len(), 1);
	test::eq(rep_b.relations[0].kind, ContactKind.INTERSECTING);
	test::eq_approx(rep_b.relations[0].penetration, 0.2, delta: 0.02);
	test::eq(has_pair_issue(&rep_b, "base", "peg", "intersecting"), true);
}

fn void test_lint_near_gap_boxes()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	scene.set_part("base", make_grounded_box(1.0, 1.0, 1.0));
	scene.set_part("handle", make_grounded_box(0.4, 0.4, 0.4, dy: 1.01));

	SceneLintReport rep = mesh::lint_scene(&scene);
	defer rep.free();

	test::eq(rep.relations.len(), 1);
	test::eq(rep.relations[0].kind, ContactKind.NEAR_GAP);
	test::eq_approx(rep.relations[0].distance, 0.01, delta: 1e-3);
	test::eq_approx(rep.relations[0].penetration, 0.0, delta: 1e-6);

	test::eq(rep.parts[0].supported, true);
	test::eq(rep.parts[1].supported, false);
	test::eq(has_pair_issue(&rep, "base", "handle", "near_gap"), true);
	test::eq(has_issue(&rep, "handle", "floating"), true);
}

fn void test_lint_contained_box_intersecting()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	scene.set_part("outer", make_grounded_box(2.0, 2.0, 2.0));
	scene.set_part("inner", make_grounded_box(0.4, 0.4, 0.4, dy: 0.8));

	SceneLintReport rep = mesh::lint_scene(&scene);
	defer rep.free();

	test::eq(rep.relations.len(), 1);
	test::eq(rep.relations[0].kind, ContactKind.INTERSECTING);
	test::eq_approx(rep.relations[0].distance, 0.0, delta: 1e-6);
	test::gt(rep.relations[0].penetration, 0.5);
	test::eq(has_pair_issue(&rep, "outer", "inner", "intersecting"), true);
	test::eq(rep.parts[1].supported, true);
}

fn void test_lint_far_floating_and_topology()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	scene.set_part("base", make_grounded_box(1.0, 1.0, 1.0));
	scene.set_part("floater", make_grounded_box(0.5, 0.5, 0.5, dy: 5.0));
	PolyMesh sheet = mesh::prim_plane(1.0, 1.0, allocator: mem)!!;
	scene.set_part("sheet", sheet);

	SceneLintReport rep = mesh::lint_scene(&scene);
	defer rep.free();

	// `floater` is 4m away so no pairwise relation involves it.
	foreach (&rel : rep.relations)
	{
		test::ne(rel.part_a, "floater");
		test::ne(rel.part_b, "floater");
	}
	test::eq(has_issue(&rep, "floater", "floating"), true);
	test::eq(has_issue(&rep, "sheet", "non_watertight"), true);
	test::eq(has_issue(&rep, "sheet", "zero_volume"), true);
	test::eq(has_issue(&rep, "base", "floating"), false);
}

fn void test_lint_budget_draw_calls_and_uv_metrics()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId mat_a = scene.upsert_material({ .name = "wood", .base_color = { 0.6f, 0.4f, 0.2f, 1.0f }, .roughness = 0.7f });
	MatId mat_b = scene.upsert_material({ .name = "iron", .base_color = { 0.3f, 0.3f, 0.35f, 1.0f }, .metallic = 1.0f, .roughness = 0.4f });
	MatId mat_c = scene.upsert_material({ .name = "brass", .base_color = { 0.8f, 0.7f, 0.2f, 1.0f }, .metallic = 1.0f, .roughness = 0.3f });

	PolyMesh p1 = make_grounded_box(1.0, 1.0, 1.0);
	p1.set_material(mat_a);
	p1.faces[0].material = mat_b;
	mesh::op_uv_unwrap(&p1)!!;

	// Second box has overlapping unit-square UVs on all 6 faces (coverage = 6.0 > 1.05).
	PolyMesh p2 = make_grounded_box(1.0, 1.0, 1.0, dx: 1.0);
	p2.set_material(mat_b);
	p2.faces[0].material = mat_c;
	foreach (f : p2.faces)
	{
		p2.uvs.push({ 0.0f, 0.0f });
		p2.uvs.push({ 1.0f, 0.0f });
		p2.uvs.push({ 1.0f, 1.0f });
		p2.uvs.push({ 0.0f, 1.0f });
	}

	scene.set_part("p1", p1);
	scene.set_part("p2", p2);

	SceneLintReport rep = mesh::lint_scene(&scene);
	defer rep.free();

	test::eq(rep.total_parts, 2);
	test::eq(rep.total_verts, 16);
	test::eq(rep.total_tris, 24);
	test::eq(rep.draw_calls, 4);
	test::eq(rep.unique_materials, 3);

	test::eq(rep.parts[0].material_count, 2);
	test::eq(rep.parts[0].has_uvs, true);
	test::gt(rep.parts[0].uv_coverage, 0.1);
	test::le(rep.parts[0].uv_coverage, 1.05);
	test::gt(rep.parts[0].texel_density_hint, 0.0);
	test::eq(has_issue(&rep, "p1", "uv_overlap"), false);

	test::eq(rep.parts[1].material_count, 2);
	test::eq(rep.parts[1].has_uvs, true);
	test::eq_approx(rep.parts[1].uv_coverage, 6.0, delta: 1e-4);
	test::eq_approx(rep.parts[1].texel_density_hint, 1.0, delta: 1e-4);
	test::eq(has_issue(&rep, "p2", "uv_overlap"), true);
}

// ============================================================================
// Part 2: Collider GLB Export + glTF Roundtrip Tests
// ============================================================================

fn void test_parse_collider_mode_and_labels()
{
	test::eq(glb::parse_collider_mode("none")!!, ColliderMode.NONE);
	test::eq(glb::parse_collider_mode("BOX")!!, ColliderMode.BOX);
	test::eq(glb::parse_collider_mode("sphere")!!, ColliderMode.SPHERE);
	test::eq(glb::parse_collider_mode("Capsule")!!, ColliderMode.CAPSULE);
	test::eq(glb::parse_collider_mode("convex")!!, ColliderMode.CONVEX);
	test::eq(glb::parse_collider_mode("hull")!!, ColliderMode.CONVEX);
	test::eq(glb::parse_collider_mode("coacd")!!, ColliderMode.COACD);
	test::eq(glb::parse_collider_mode("mesh")!!, ColliderMode.MESH);
	test::eq(glb::parse_collider_mode("auto")!!, ColliderMode.AUTO);
	test::@error(glb::parse_collider_mode("banana"), glb::INVALID_COLLIDER_MODE);

	test::eq(ColliderMode.NONE.label(), "none");
	test::eq(ColliderMode.BOX.label(), "box");
	test::eq(ColliderMode.SPHERE.label(), "sphere");
	test::eq(ColliderMode.CAPSULE.label(), "capsule");
	test::eq(ColliderMode.CONVEX.label(), "convex");
	test::eq(ColliderMode.COACD.label(), "coacd");
	test::eq(ColliderMode.MESH.label(), "mesh");
	test::eq(ColliderMode.AUTO.label(), "auto");
}

fn void test_collider_export_none_and_implicit_shapes()
{
	// Grounded 1.0 x 2.0 x 0.6 box with pivot at origin -> local bounds [-0.5..0.5, 0..2, -0.3..0.3],
	// local center = (0, 1.0, 0) -> requires a child collider node offset by (0, 1.0, 0)!
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	PolyMesh crate = make_grounded_box(1.0, 2.0, 0.6, dx: 2.0, dz: -1.0);
	crate.pivot = { 2.0, 0.0, -1.0 };
	scene.set_part("crate", crate);

	// 1. NONE emits zero colliders and zero shapes.
	String path_none = "/tmp/kiln_col_none.glb";
	defer (void)file::delete(path_none);
	GlbExportStats st_none = glb::export_glb(&scene, path_none, { .collider_mode = NONE })!!;
	test::eq(st_none.colliders, 0);
	test::eq(st_none.collider_meshes, 0);
	{
		GltfStream s = gltf::open(path_none)!!;
		defer s.close();
		test::eq(s.gltf.colliders.len(), 0);
		test::eq(s.gltf.shapes.len(), 0);
	}

	// 2. BOX: child node offset (0, 1.0, 0), shape size (1.0, 2.0, 0.6), exact world AABB.
	String path_box = "/tmp/kiln_col_box.glb";
	defer (void)file::delete(path_box);
	GlbExportStats st_box = glb::export_glb(&scene, path_box, { .collider_mode = BOX })!!;
	test::eq(st_box.nodes, 1);
	test::eq(st_box.meshes, 1);
	test::eq(st_box.colliders, 1);
	test::eq(st_box.collider_meshes, 0);
	{
		GltfStream s = gltf::open(path_box)!!;
		defer s.close();
		gltf::Gltf* doc = &s.gltf;
		test::eq(doc.shapes.len(), 1);
		test::eq(doc.colliders.len(), 1);
		test::eq(doc.nodes.len(), 2);

		gltf::Node vis = doc.nodes[0];
		gltf::Node col_node = doc.nodes[1];
		test::eq(vis.name, "crate");
		test::eq(vis.has_mesh(), true);
		test::eq(vis.has_collider(), false);
		test::eq(vis.children.len(), 1);
		test::eq(vis.children[0], 1u);

		test::eq(col_node.name, "crate.collider");
		test::eq(col_node.has_mesh(), false);
		test::eq(col_node.has_collider(), true);
		test::eq_approx(col_node.translation.x, 0.0f, delta: 1e-5);
		test::eq_approx(col_node.translation.y, 1.0f, delta: 1e-5);
		test::eq_approx(col_node.translation.z, 0.0f, delta: 1e-5);

		gltf::Collider col = doc.colliders[(uint)col_node.collider];
		test::eq(col.has_shape(), true);
		test::eq(col.has_mesh(), false);
		gltf::Shape sh = doc.shapes[(uint)col.shape];
		test::eq(sh.type, gltf::ShapeType.BOX);
		test::eq_approx(sh.size.x, 1.0f, delta: 1e-5);
		test::eq_approx(sh.size.y, 2.0f, delta: 1e-5);
		test::eq_approx(sh.size.z, 0.6f, delta: 1e-5);

		gltf::Aabb wb = doc.collider_aabb(1);
		test::eq_approx(wb.min.x, 1.5f, delta: 1e-4);
		test::eq_approx(wb.max.x, 2.5f, delta: 1e-4);
		test::eq_approx(wb.min.y, 0.0f, delta: 1e-4);
		test::eq_approx(wb.max.y, 2.0f, delta: 1e-4);
		test::eq_approx(wb.min.z, -1.3f, delta: 1e-4);
		test::eq_approx(wb.max.z, -0.7f, delta: 1e-4);
	}

	// 3. SPHERE: radius = sqrt(0.5^2 + 1.0^2 + 0.3^2) = sqrt(1.34).
	String path_sphere = "/tmp/kiln_col_sphere.glb";
	defer (void)file::delete(path_sphere);
	GlbExportStats st_sp = glb::export_glb(&scene, path_sphere, { .collider_mode = SPHERE })!!;
	test::eq(st_sp.colliders, 1);
	{
		GltfStream s = gltf::open(path_sphere)!!;
		defer s.close();
		gltf::Gltf* doc = &s.gltf;
		test::eq(doc.shapes.len(), 1);
		test::eq(doc.colliders.len(), 1);
		gltf::Shape sh = doc.shapes[0];
		test::eq(sh.type, gltf::ShapeType.SPHERE);
		test::eq_approx(sh.radius, (float)math::sqrt(1.34), delta: 1e-4);
	}

	// 4. CAPSULE: radius = max(1.0, 0.6) * 0.5 = 0.5, height = max(0, 2.0 - 1.0) = 1.0.
	String path_cap = "/tmp/kiln_col_capsule.glb";
	defer (void)file::delete(path_cap);
	GlbExportStats st_cap = glb::export_glb(&scene, path_cap, { .collider_mode = CAPSULE })!!;
	test::eq(st_cap.colliders, 1);
	{
		GltfStream s = gltf::open(path_cap)!!;
		defer s.close();
		gltf::Gltf* doc = &s.gltf;
		test::eq(doc.shapes.len(), 1);
		test::eq(doc.colliders.len(), 1);
		gltf::Shape sh = doc.shapes[0];
		test::eq(sh.type, gltf::ShapeType.CAPSULE);
		test::eq_approx(sh.radius_top, 0.5f, delta: 1e-5);
		test::eq_approx(sh.radius_bottom, 0.5f, delta: 1e-5);
		test::eq_approx(sh.height, 1.0f, delta: 1e-5);
	}

	// 5. Centered pivot box attaches BOX collider directly on visual node (no child node needed).
	mesh::Scene centered;
	centered.init(mem);
	defer centered.free();
	PolyMesh cbox = make_grounded_box(1.0, 1.0, 1.0);
	mesh::op_set_pivot(&cbox, PivotMode.CENTER);
	centered.set_part("cbox", cbox);

	String path_cbox = "/tmp/kiln_col_centered_box.glb";
	defer (void)file::delete(path_cbox);
	(void)glb::export_glb(&centered, path_cbox, { .collider_mode = BOX })!!;
	{
		GltfStream s = gltf::open(path_cbox)!!;
		defer s.close();
		test::eq(s.gltf.nodes.len(), 1);
		test::eq(s.gltf.nodes[0].has_collider(), true);
		test::eq(s.gltf.shapes.len(), 1);
	}
}

fn void test_collider_export_convex_mesh_and_auto_convex()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();
	scene.set_part("box", make_grounded_box(1.0, 1.0, 1.0));

	// 1. CONVEX: collision-only hull mesh, not referenced by any visual node.
	String path_convex = "/tmp/kiln_col_convex.glb";
	defer (void)file::delete(path_convex);
	GlbExportStats st_cvx = glb::export_glb(&scene, path_convex, { .collider_mode = CONVEX })!!;
	test::eq(st_cvx.nodes, 1);
	test::eq(st_cvx.meshes, 1);
	test::eq(st_cvx.colliders, 1);
	test::eq(st_cvx.collider_meshes, 1);
	{
		GltfStream s = gltf::open(path_convex)!!;
		defer s.close();
		s.load_all_buffers()!!;
		gltf::Gltf* doc = &s.gltf;
		test::eq(doc.nodes.len(), 1);
		test::eq(doc.meshes.len(), 2);
		test::eq(doc.colliders.len(), 1);

		gltf::Node node = doc.nodes[0];
		test::eq(node.mesh, 0);
		test::eq(node.has_collider(), true);

		gltf::Collider col = doc.colliders[(uint)node.collider];
		test::eq(col.convex_hull, true);
		test::eq(col.has_mesh(), true);
		test::eq(col.has_shape(), false);
		test::ne(col.mesh, node.mesh);

		// Verify no visual node draws the collision mesh.
		foreach (n : doc.nodes) test::ne(n.mesh, col.mesh);

		gltf::Mesh hull_mesh = doc.meshes[(uint)col.mesh];
		test::eq(hull_mesh.primitives.len(), 1);
		gltf::Accessor pos = doc.accessors[hull_mesh.primitives[0].attributes["POSITION"]!!];
		gltf::Accessor idx = doc.accessors[hull_mesh.primitives[0].attributes["indices"]!!];
		test::ge(pos.count, 12u);
		test::ge(idx.count, 12u);
	}

	// 2. MESH: exact triangle collider referencing visual mesh, convex_hull = false.
	String path_mesh = "/tmp/kiln_col_mesh.glb";
	defer (void)file::delete(path_mesh);
	GlbExportStats st_mesh = glb::export_glb(&scene, path_mesh, { .collider_mode = MESH })!!;
	test::eq(st_mesh.colliders, 1);
	test::eq(st_mesh.collider_meshes, 0);
	{
		GltfStream s = gltf::open(path_mesh)!!;
		defer s.close();
		gltf::Gltf* doc = &s.gltf;
		test::eq(doc.nodes.len(), 1);
		test::eq(doc.meshes.len(), 1);
		test::eq(doc.colliders.len(), 1);
		gltf::Collider col = doc.colliders[(uint)doc.nodes[0].collider];
		test::eq(col.mesh, doc.nodes[0].mesh);
		test::eq(col.convex_hull, false);
		test::eq(col.has_shape(), false);
	}

	// 3. AUTO on convex box -> single convex hull collider.
	String path_auto = "/tmp/kiln_col_auto_box.glb";
	defer (void)file::delete(path_auto);
	GlbExportStats st_auto = glb::export_glb(&scene, path_auto, { .collider_mode = AUTO })!!;
	test::eq(st_auto.colliders, 1);
	test::eq(st_auto.collider_meshes, 1);
	{
		GltfStream s = gltf::open(path_auto)!!;
		defer s.close();
		test::eq(s.gltf.colliders.len(), 1);
		test::eq(s.gltf.colliders[0].convex_hull, true);
		test::eq(s.gltf.colliders[0].has_mesh(), true);
	}
}

fn void test_collider_export_coacd_and_auto_concave()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	PolyMesh lshape = make_concave_l_prism();
	MeshInvariants inv = mesh::check_invariants(&lshape);
	test::eq(inv.ok, true);
	scene.set_part("bracket", lshape);

	ColliderMode[2] modes = { COACD, AUTO };
	String[2] paths = { "/tmp/kiln_col_coacd_l.glb", "/tmp/kiln_col_auto_l.glb" };

	for (sz mi = 0; mi < 2; mi++)
	{
		defer (void)file::delete(paths[mi]);
		GlbExportStats stats = glb::export_glb(&scene, paths[mi], { .collider_mode = modes[mi] })!!;
		test::eq(stats.nodes, 1);
		test::eq(stats.meshes, 1);
		test::ge(stats.colliders, 2);
		test::eq(stats.collider_meshes, stats.colliders);

		GltfStream s = gltf::open(paths[mi])!!;
		defer s.close();
		s.load_all_buffers()!!;
		gltf::Gltf* doc = &s.gltf;

		test::ge(doc.colliders.len(), 2);
		test::eq(doc.colliders.len(), stats.colliders);

		// Exactly one visual node (`bracket`) with children holding the convex hull colliders.
		sz visual_nodes = 0;
		foreach (n : doc.nodes)
		{
			if (n.has_mesh()) visual_nodes++;
		}
		test::eq(visual_nodes, 1);

		gltf::Node parent = doc.nodes[0];
		test::eq(parent.name, "bracket");
		test::eq(parent.mesh, 0);
		test::eq(parent.children.len(), doc.colliders.len());

		foreach (child_idx : parent.children)
		{
			gltf::Node child = doc.nodes[child_idx];
			test::eq(child.has_mesh(), false);
			test::eq(child.has_collider(), true);
			gltf::Collider col = doc.colliders[(uint)child.collider];
			test::eq(col.convex_hull, true);
			test::eq(col.has_mesh(), true);
			test::eq(col.has_shape(), false);
			test::ne(col.mesh, parent.mesh);

			gltf::Mesh hm = doc.meshes[(uint)col.mesh];
			test::eq(hm.primitives.len(), 1);
			gltf::Accessor pos = doc.accessors[hm.primitives[0].attributes["POSITION"]!!];
			gltf::Accessor idx = doc.accessors[hm.primitives[0].attributes["indices"]!!];
			test::ge(pos.count, 12u);
			test::ge(idx.count, 12u);
		}
	}
}

fn void test_collider_export_baked_merged()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	scene.set_part("a", make_grounded_box(1.0, 1.0, 1.0));
	scene.set_part("b", make_grounded_box(1.0, 1.0, 1.0, dx: 1.0));

	tex::SceneBakeOptions bopts = {
		.bake = { .res = 32, .disable_ao = true, .gutter_px = 1 },
		.merge_all = false,
	};
	tex::BakedScene baked = tex::bake_scene(&scene, null, bopts, null, mem)!!;
	defer baked.free();

	String path = "/tmp/kiln_col_baked_merged.glb";
	defer (void)file::delete(path);
	GlbExportStats stats = glb::export_glb(&scene, path, {
		.merge_all = true,
		.baked = &baked,
		.collider_mode = BOX,
	})!!;
	test::eq(stats.nodes, 1);
	test::eq(stats.colliders, 1);

	GltfStream s = gltf::open(path)!!;
	defer s.close();
	test::eq(s.gltf.shapes.len(), 1);
	test::eq(s.gltf.colliders.len(), 1);
	test::eq(s.gltf.shapes[0].type, gltf::ShapeType.BOX);
	test::eq_approx(s.gltf.shapes[0].size.x, 2.0f, delta: 1e-4);
	test::eq_approx(s.gltf.shapes[0].size.y, 1.0f, delta: 1e-4);
	test::eq_approx(s.gltf.shapes[0].size.z, 1.0f, delta: 1e-4);

	gltf::Aabb wb = s.gltf.collider_aabb(1);
	test::eq_approx(wb.min.x, -0.5f, delta: 1e-4);
	test::eq_approx(wb.max.x, 1.5f, delta: 1e-4);
	test::eq_approx(wb.min.y, 0.0f, delta: 1e-4);
	test::eq_approx(wb.max.y, 1.0f, delta: 1e-4);
	test::eq_approx(wb.min.z, -0.5f, delta: 1e-4);
	test::eq_approx(wb.max.z, 0.5f, delta: 1e-4);
}

fn void test_lint_concave_notch_and_edge_cases()
{
	// 1. Box inside the empty notch of the concave L-prism's AABB: NO relation, marked floating!
	mesh::Scene notch_empty;
	notch_empty.init(mem);
	defer notch_empty.free();
	notch_empty.set_part("bracket", make_concave_l_prism());
	notch_empty.set_part("in_notch", make_grounded_box(0.4, 0.4, 0.4, dx: 1.3, dy: 1.1));

	SceneLintReport rep_notch = mesh::lint_scene(&notch_empty);
	defer rep_notch.free();
	test::eq(rep_notch.relations.len(), 0);
	test::eq(rep_notch.parts[1].supported, false);
	test::eq(has_issue(&rep_notch, "in_notch", "floating"), true);

	// 2. Box resting flush on the L-prism inner shelf (y = 0.6): CONTACT, supported, 0 issues!
	mesh::Scene notch_contact;
	notch_contact.init(mem);
	defer notch_contact.free();
	notch_contact.set_part("bracket", make_concave_l_prism());
	notch_contact.set_part("block", make_grounded_box(0.4, 0.4, 0.4, dx: 1.1, dy: 0.6));

	SceneLintReport rep_nc = mesh::lint_scene(&notch_contact);
	defer rep_nc.free();
	test::eq(rep_nc.relations.len(), 1);
	test::eq(rep_nc.relations[0].kind, ContactKind.CONTACT);
	test::eq(rep_nc.parts[1].supported, true);
	test::eq(rep_nc.issues.len(), 0);

	// 3. Box sinking 0.05m into the L-prism inner shelf (y = 0.55): INTERSECTING!
	mesh::Scene notch_pierce;
	notch_pierce.init(mem);
	defer notch_pierce.free();
	notch_pierce.set_part("bracket", make_concave_l_prism());
	notch_pierce.set_part("peg", make_grounded_box(0.4, 0.4, 0.4, dx: 1.1, dy: 0.55));

	SceneLintReport rep_np = mesh::lint_scene(&notch_pierce);
	defer rep_np.free();
	test::eq(rep_np.relations.len(), 1);
	test::eq(rep_np.relations[0].kind, ContactKind.INTERSECTING);
	test::eq_approx(rep_np.relations[0].penetration, 0.05, delta: 0.01);

	// 4. Sub-millimeter overlap (0.4mm < 1mm penetration_eps) stays CONTACT, not INTERSECTING,
	//    even when parts carry distinct non-zero export pivots.
	mesh::Scene sub_mm;
	sub_mm.init(mem);
	defer sub_mm.free();
	PolyMesh b0 = make_grounded_box(1.0, 1.0, 1.0);
	mesh::op_set_pivot(&b0, PivotMode.BASE);
	PolyMesh b1 = make_grounded_box(1.0, 1.0, 1.0, dy: 0.9996);
	mesh::op_set_pivot(&b1, PivotMode.CENTER);
	sub_mm.set_part("b0", b0);
	sub_mm.set_part("b1", b1);

	SceneLintReport rep_sub = mesh::lint_scene(&sub_mm);
	defer rep_sub.free();
	test::eq(rep_sub.relations.len(), 1);
	test::eq(rep_sub.relations[0].kind, ContactKind.CONTACT);
	test::eq(rep_sub.issues.len(), 0);

	// 5. Single origin-centered box has 0 issues; submerged part beside grounded part emits `disjoint`;
	//    NaN vertex / degenerate face emit errors without crashing BVH build.
	mesh::Scene single;
	single.init(mem);
	defer single.free();
	single.set_part("origin_box", mesh::prim_box(1.0, 1.0, 1.0, mem)!!);
	SceneLintReport rep_single = mesh::lint_scene(&single);
	defer rep_single.free();
	test::eq(rep_single.issues.len(), 0);

	mesh::Scene misc;
	misc.init(mem);
	defer misc.free();
	misc.set_part("floor", make_grounded_box(1.0, 1.0, 1.0));
	misc.set_part("submerged", make_grounded_box(0.5, 0.5, 0.5, dy: -2.0));
	PolyMesh bad = make_grounded_box(0.5, 0.5, 0.5, dx: 4.0);
	bad.verts[0].x = double::nan;
	misc.set_part("bad_nan", bad);

	SceneLintReport rep_misc = mesh::lint_scene(&misc);
	defer rep_misc.free();
	test::eq(has_issue(&rep_misc, "submerged", "disjoint"), true);
	test::eq(has_issue(&rep_misc, "bad_nan", "nan_verts"), true);
}

fn void test_collider_export_shape_dedup_multipart()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	scene.set_part("crate_a", make_grounded_box(1.0, 1.0, 1.0, dx: 0.0));
	scene.set_part("crate_b", make_grounded_box(1.0, 1.0, 1.0, dx: 3.0));

	String path = "/tmp/kiln_col_dedup_box.glb";
	defer (void)file::delete(path);
	GlbExportStats stats = glb::export_glb(&scene, path, { .collider_mode = BOX })!!;
	test::eq(stats.nodes, 2);
	test::eq(stats.colliders, 2);

	GltfStream s = gltf::open(path)!!;
	defer s.close();
	test::eq(s.gltf.colliders.len(), 2);
	// Identical 1x1x1 boxes deduplicate to a single KHR_implicit_shapes entry.
	test::eq(s.gltf.shapes.len(), 1);
}

fn void test_lint_and_collider_export_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		mesh::Scene scene;
		scene.init(&tracker);
		defer scene.free();

		scene.set_part("base", make_grounded_box(1.0, 1.0, 1.0));
		scene.set_part("top", make_grounded_box(0.8, 0.8, 0.8, dy: 0.9));
		scene.set_part("near", make_grounded_box(0.4, 0.4, 0.4, dx: 0.71));
		scene.set_part("bracket", make_concave_l_prism());

		SceneLintReport rep = mesh::lint_scene(&scene, mesh::default_lint_options(), &tracker);
		test::eq(rep.total_parts, 4);
		test::gt(rep.relations.len(), 0);
		rep.free();

		ColliderMode[7] modes = { NONE, BOX, SPHERE, CAPSULE, CONVEX, COACD, AUTO };
		foreach (i, mode : modes)
		{
			String path = string::tformat("/tmp/kiln_leak_col_%d.glb", i);
			defer (void)file::delete(path);
			GlbExportStats st = glb::export_glb(&scene, path, { .collider_mode = mode })!!;
			test::gt(st.bytes, 0);
		}
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
