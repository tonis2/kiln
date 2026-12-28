module kiln::lint_collider_test @test;

import std::core::mem;
import std::core::test;
import std::io::file;
import std::math;
import std::math::vector;
import gltf;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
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
	p2.uvs.clear();
	p2.uvs_auto = false;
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
	test::eq(mesh::parse_collider_mode("none")!!, mesh::ColliderMode.NONE);
	test::eq(mesh::parse_collider_mode("BOX")!!, mesh::ColliderMode.BOX);
	test::eq(mesh::parse_collider_mode("sphere")!!, mesh::ColliderMode.SPHERE);
	test::eq(mesh::parse_collider_mode("Capsule")!!, mesh::ColliderMode.CAPSULE);
	test::eq(mesh::parse_collider_mode("convex")!!, mesh::ColliderMode.CONVEX);
	test::eq(mesh::parse_collider_mode("hull")!!, mesh::ColliderMode.CONVEX);
	test::eq(mesh::parse_collider_mode("quickhull")!!, mesh::ColliderMode.CONVEX);
	test::eq(mesh::parse_collider_mode("QuickHull")!!, mesh::ColliderMode.CONVEX);
	test::eq(mesh::parse_collider_mode("mesh")!!, mesh::ColliderMode.MESH);
	test::@error(mesh::parse_collider_mode("coacd"), mesh::INVALID_COLLIDER_MODE);
	test::@error(mesh::parse_collider_mode("auto"), mesh::INVALID_COLLIDER_MODE);
	test::@error(mesh::parse_collider_mode("banana"), mesh::INVALID_COLLIDER_MODE);

	test::eq(mesh::ColliderMode.NONE.label(), "none");
	test::eq(mesh::ColliderMode.BOX.label(), "box");
	test::eq(mesh::ColliderMode.SPHERE.label(), "sphere");
	test::eq(mesh::ColliderMode.CAPSULE.label(), "capsule");
	test::eq(mesh::ColliderMode.CONVEX.label(), "convex");
	test::eq(mesh::ColliderMode.MESH.label(), "mesh");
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

fn void test_collider_export_convex_and_mesh()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();
	scene.set_part("box", make_grounded_box(1.0, 1.0, 1.0));

	// 1. CONVEX (QuickHull): collision-only hull mesh, not referenced by any visual node.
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
}

fn void test_lang_collider_authored_mixed_parts_and_override()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`p_box     = box(1.0, 2.0, 0.6) | ground() | collider("box")
p_sphere  = sphere(0.5) | move(2.0, 0.5, 0.0) | collider(mode="sphere")
p_capsule = collider(cyl(0.3, 1.4) | move(4.0, 0.7, 0.0), "capsule")
p_hull    = collider(icosphere(0.45, subdiv=1) | move(6.0, 0.45, 0.0), mode="quickhull")
p_mesh    = box(0.8, 0.8, 0.8) | move(8.0, 0.4, 0.0) | collider("mesh")
p_none    = box(0.5, 0.5, 0.5) | move(10.0, 0.25, 0.0) | collider("box") | collider("none")
p_default = box(0.5, 0.5, 0.5) | move(12.0, 0.25, 0.0)
`;
	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	// Verify lint report exposes each part's authored collider.
	SceneLintReport rep = mesh::lint_scene(&ev.scene);
	defer rep.free();
	test::eq(rep.parts.len(), (sz)7);
	test::eq(rep.parts[0].collider, mesh::ColliderMode.BOX);
	test::eq(rep.parts[1].collider, mesh::ColliderMode.SPHERE);
	test::eq(rep.parts[2].collider, mesh::ColliderMode.CAPSULE);
	test::eq(rep.parts[3].collider, mesh::ColliderMode.CONVEX);
	test::eq(rep.parts[4].collider, mesh::ColliderMode.MESH);
	test::eq(rep.parts[5].collider, mesh::ColliderMode.NONE);
	test::eq(rep.parts[6].collider, mesh::ColliderMode.NONE);

	// Default export (`collider_mode = NONE`) emits exact authored colliders and omits `none` parts.
	String path_authored = "/tmp/kiln_col_authored_mixed.glb";
	defer (void)file::delete(path_authored);
	GlbExportStats st = glb::export_glb(&ev.scene, path_authored)!!;
	test::eq(st.nodes, (sz)7);
	test::eq(st.meshes, (sz)7);
	test::eq(st.colliders, (sz)5);
	test::eq(st.collider_meshes, (sz)1);

	{
		GltfStream s = gltf::open(path_authored)!!;
		defer s.close();
		s.load_all_buffers()!!;
		gltf::Gltf* doc = &s.gltf;
		test::eq(doc.colliders.len(), (sz)5);
		test::eq(doc.shapes.len(), (sz)3);
		test::eq(doc.meshes.len(), (sz)8); // 7 visual + 1 quickhull collision-only

		bool saw_box = false;
		bool saw_sphere = false;
		bool saw_capsule = false;
		bool saw_hull = false;
		bool saw_trimesh = false;

		foreach (ni, n : doc.nodes)
		{
			if (n.name == "p_none" || n.name == "p_default")
			{
				test::eq(n.has_collider(), false);
				test::eq(n.children.len(), (sz)0);
			}
			if (n.name == "p_box.collider")
			{
				gltf::Collider col = doc.colliders[(uint)n.collider];
				test::eq(doc.shapes[(uint)col.shape].type, gltf::ShapeType.BOX);
				saw_box = true;
			}
			else if (n.name == "p_sphere.collider")
			{
				gltf::Collider col = doc.colliders[(uint)n.collider];
				test::eq(doc.shapes[(uint)col.shape].type, gltf::ShapeType.SPHERE);
				saw_sphere = true;
			}
			else if (n.name == "p_capsule.collider")
			{
				gltf::Collider col = doc.colliders[(uint)n.collider];
				test::eq(doc.shapes[(uint)col.shape].type, gltf::ShapeType.CAPSULE);
				saw_capsule = true;
			}
			else if (n.name == "p_hull")
			{
				test::eq(n.has_collider(), true);
				gltf::Collider col = doc.colliders[(uint)n.collider];
				test::eq(col.convex_hull, true);
				test::eq(col.has_mesh(), true);
				test::ne(col.mesh, n.mesh);
				foreach (vn : doc.nodes) test::ne(vn.mesh, col.mesh);
				saw_hull = true;
			}
			else if (n.name == "p_mesh")
			{
				test::eq(n.has_collider(), true);
				gltf::Collider col = doc.colliders[(uint)n.collider];
				test::eq(col.convex_hull, false);
				test::eq(col.mesh, n.mesh);
				saw_trimesh = true;
			}
		}

		test::eq(saw_box, true);
		test::eq(saw_sphere, true);
		test::eq(saw_capsule, true);
		test::eq(saw_hull, true);
		test::eq(saw_trimesh, true);
	}

	// Explicit export override replaces every part's collider (including `none` parts).
	String path_override = "/tmp/kiln_col_override_sphere.glb";
	defer (void)file::delete(path_override);
	GlbExportStats st_ovr = glb::export_glb(&ev.scene, path_override, { .collider_mode = SPHERE })!!;
	test::eq(st_ovr.colliders, (sz)7);
	test::eq(st_ovr.collider_meshes, (sz)0);
	{
		GltfStream s = gltf::open(path_override)!!;
		defer s.close();
		test::eq(s.gltf.colliders.len(), (sz)7);
		foreach (col : s.gltf.colliders)
		{
			test::eq(col.has_shape(), true);
			test::eq(s.gltf.shapes[(uint)col.shape].type, gltf::ShapeType.SPHERE);
		}
	}
}

fn void test_lang_collider_preservation_macros_and_rollback()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`material iron = pbr(color="#778088", rough=0.4, metal=0.9)
def crate_piece(s=1.0) = box(s, s, s) | collider("box") | bevel(all, 0.05)

from_macro = crate_piece(1.0)
  | move(0.5, 0.0, 0.0)
  | rot(0, 15, 0)
  | scale(1.0, 1.2, 1.0)
  | mat(iron)
  | ground()

from_ops = box(1.0, 1.0, 1.0)
  | collider("capsule")
  | inset(top, 0.1, depth=-0.05)
  | extrude(top, 0.2)
  | subdivide(1)
  | bend(axis=y, dir=x, angle=15)
  | cut(cyl(0.15, 2.0))
  | decimate(0.8)

from_convex = box(0.6) | collider("hull") | mirror(x)
cleared     = from_macro | collider("none")
`;
	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	test::eq(ev.scene.find_part("from_macro")!!.mesh.collider, mesh::ColliderMode.BOX);
	test::eq(ev.scene.find_part("from_ops")!!.mesh.collider, mesh::ColliderMode.CAPSULE);
	test::eq(ev.scene.find_part("from_convex")!!.mesh.collider, mesh::ColliderMode.CONVEX);
	test::eq(ev.scene.find_part("cleared")!!.mesh.collider, mesh::ColliderMode.NONE);

	// Scene.clone preserves collider metadata.
	mesh::Scene cloned = ev.scene.clone(mem);
	defer cloned.free();
	test::eq(cloned.find_part("from_macro")!!.mesh.collider, mesh::ColliderMode.BOX);
	test::eq(cloned.find_part("from_ops")!!.mesh.collider, mesh::ColliderMode.CAPSULE);

	// Checkpoint / rollback / undo & transactional rollback on invalid modes (`coacd`, `auto`).
	ev.checkpoint("v1")!!;

	lang::EvalResult r_coacd = ev.eval(`from_macro = from_macro | collider("coacd")`);
	test::eq(r_coacd.ok, false);
	test::eq(r_coacd.error.contains("coacd"), true);
	r_coacd.free();
	test::eq(ev.scene.find_part("from_macro")!!.mesh.collider, mesh::ColliderMode.BOX);

	lang::EvalResult r_auto = ev.eval(`from_macro = from_macro | collider("auto")`);
	test::eq(r_auto.ok, false);
	r_auto.free();
	test::eq(ev.scene.find_part("from_macro")!!.mesh.collider, mesh::ColliderMode.BOX);

	lang::EvalResult r_mut = ev.eval(`from_macro = from_macro | collider("sphere")`);
	assert(r_mut.ok, "%s", r_mut.error);
	r_mut.free();
	test::eq(ev.scene.find_part("from_macro")!!.mesh.collider, mesh::ColliderMode.SPHERE);

	ev.rollback("v1")!!;
	test::eq(ev.scene.find_part("from_macro")!!.mesh.collider, mesh::ColliderMode.BOX);
	ev.undo()!!;
	test::eq(ev.scene.find_part("from_macro")!!.mesh.collider, mesh::ColliderMode.SPHERE);
}

fn void test_lang_collider_merged_compound_unbaked_and_baked()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	// `base` is centered at the world origin (0,0,0) to verify compound merged colliders
	// always emit dedicated child nodes and never overwrite each other on the merged root.
	String script =
`base   = box(2.0, 0.4, 1.0) | collider("box")
pillar = cyl(0.25, 1.2) | move(0.6, 0.8, 0.0) | collider("capsule")
dome   = icosphere(0.4, subdiv=1) | move(-0.6, 0.6, 0.0) | collider("quickhull")
trim   = box(0.3, 0.3, 0.3) | move(0.0, 0.35, 0.3) | collider("mesh")
decal  = box(0.1, 0.1, 0.1) | move(0.0, 0.25, -0.3)
`;
	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	tex::BakedScene baked_parts = tex::bake_scene(
		&ev.scene, null,
		{ .bake = { .res = 32, .disable_ao = true, .gutter_px = 1 }, .merge_all = false },
		null, mem
	)!!;
	defer baked_parts.free();

	tex::BakedScene baked_merged = tex::bake_scene(
		&ev.scene, null,
		{ .bake = { .res = 32, .disable_ao = true, .gutter_px = 1 }, .merge_all = true },
		null, mem
	)!!;
	defer baked_merged.free();

	GlbExportOptions[3] cases = {
		{ .merge_all = true },
		{ .merge_all = true, .baked = &baked_parts },
		{ .merge_all = true, .baked = &baked_merged },
	};
	String[3] paths = {
		"/tmp/kiln_col_compound_unbaked.glb",
		"/tmp/kiln_col_compound_baked_parts.glb",
		"/tmp/kiln_col_compound_baked_merged.glb",
	};

	for (sz ci = 0; ci < 3; ci++)
	{
		defer (void)file::delete(paths[ci]);
		GlbExportStats stats = glb::export_glb(&ev.scene, paths[ci], cases[ci])!!;
		test::eq(stats.nodes, (sz)1);
		test::eq(stats.meshes, (sz)1);
		test::eq(stats.colliders, (sz)4);
		test::eq(stats.collider_meshes, (sz)2); // dome (convex) + trim (mesh)

		GltfStream s = gltf::open(paths[ci])!!;
		defer s.close();
		s.load_all_buffers()!!;
		gltf::Gltf* doc = &s.gltf;

		test::eq(doc.colliders.len(), (sz)4);
		test::eq(doc.shapes.len(), (sz)2); // BOX + CAPSULE
		test::eq(doc.meshes.len(), (sz)3); // 1 visual + 2 collision-only

		gltf::Node root = doc.nodes[0];
		test::eq(root.has_mesh(), true);
		test::eq(root.has_collider(), false);
		test::eq(root.children.len(), (sz)4);

		sz body_colliders = 0;
		bool saw_base = false;
		bool saw_pillar = false;
		bool saw_dome = false;
		bool saw_trim = false;

		doc.@each_collider_for_body(0; gltf::Collider col, uint col_idx, gltf::Node node, uint node_idx)
		{
			body_colliders++;
			test::eq(node.has_mesh(), false);
			switch (node.name)
			{
				case "base.collider":
					test::eq(col.has_shape(), true);
					test::eq(doc.shapes[(uint)col.shape].type, gltf::ShapeType.BOX);
					gltf::Aabb bb = doc.collider_aabb(node_idx);
					test::eq_approx(bb.min.x, -1.0f, delta: 1e-4);
					test::eq_approx(bb.max.x,  1.0f, delta: 1e-4);
					test::eq_approx(bb.min.y, -0.2f, delta: 1e-4);
					test::eq_approx(bb.max.y,  0.2f, delta: 1e-4);
					test::eq_approx(bb.min.z, -0.5f, delta: 1e-4);
					test::eq_approx(bb.max.z,  0.5f, delta: 1e-4);
					saw_base = true;
				case "pillar.collider":
					test::eq(col.has_shape(), true);
					gltf::Shape sh = doc.shapes[(uint)col.shape];
					test::eq(sh.type, gltf::ShapeType.CAPSULE);
					test::eq_approx(sh.radius_top, 0.25f, delta: 1e-3);
					test::eq_approx(sh.height, 0.7f, delta: 1e-3);
					test::eq_approx(node.translation.x, 0.6f, delta: 1e-4);
					test::eq_approx(node.translation.y, 0.8f, delta: 1e-4);
					saw_pillar = true;
				case "dome.collider":
					test::eq(col.has_mesh(), true);
					test::eq(col.convex_hull, true);
					test::ne(col.mesh, root.mesh);
					saw_dome = true;
				case "trim.collider":
					test::eq(col.has_mesh(), true);
					test::eq(col.convex_hull, false);
					test::ne(col.mesh, root.mesh);
					saw_trim = true;
				default:
					assert(false, "Unexpected compound collider node '%s'", node.name);
			}
		};

		test::eq(body_colliders, (sz)4);
		test::eq(saw_base, true);
		test::eq(saw_pillar, true);
		test::eq(saw_dome, true);
		test::eq(saw_trim, true);
	}

	// Explicit override under `--merge` emits 1 single collider instead of compound children.
	String path_ovr = "/tmp/kiln_col_compound_override.glb";
	defer (void)file::delete(path_ovr);
	GlbExportStats st_ovr = glb::export_glb(&ev.scene, path_ovr, { .merge_all = true, .collider_mode = BOX })!!;
	test::eq(st_ovr.nodes, (sz)1);
	test::eq(st_ovr.colliders, (sz)1);
	test::eq(st_ovr.collider_meshes, (sz)0);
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

		mesh::ColliderMode[6] modes = { NONE, BOX, SPHERE, CAPSULE, CONVEX, MESH };
		foreach (i, mode : modes)
		{
			String path = string::tformat("/tmp/kiln_leak_col_%d.glb", i);
			defer (void)file::delete(path);
			GlbExportStats st = glb::export_glb(&scene, path, { .collider_mode = mode })!!;
			test::gt(st.bytes, 0);
		}

		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();
		lang::EvalResult res = ev.eval(
`a = box(1, 1, 1) | ground() | collider("box")
b = cyl(0.3, 1.0) | move(1.5, 0.5, 0) | collider("capsule")
c = icosphere(0.4, subdiv=1) | move(-1.5, 0.4, 0) | collider("quickhull")
d = box(0.4, 0.4, 0.4) | move(0, 0.2, 1.2) | collider("mesh")
`);
		assert(res.ok, "%s", res.error);
		res.free();

		String p_sep = "/tmp/kiln_leak_lang_col_sep.glb";
		String p_mrg = "/tmp/kiln_leak_lang_col_mrg.glb";
		defer (void)file::delete(p_sep);
		defer (void)file::delete(p_mrg);
		GlbExportStats st_sep = glb::export_glb(&ev.scene, p_sep)!!;
		test::eq(st_sep.colliders, (sz)4);
		GlbExportStats st_mrg = glb::export_glb(&ev.scene, p_mrg, { .merge_all = true })!!;
		test::eq(st_mrg.colliders, (sz)4);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_lint_dense_detail_flags_tiny_high_poly_pieces()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	// A 1 m crate with a separate (unwelded) 2 cm, 32x16 sphere merged in: the sphere is a tiny
	// piece with ~1000x the crate's triangle density and most of the part's triangles.
	PolyMesh crate = make_grounded_box(1.0, 1.0, 1.0);
	PolyMesh knob = mesh::prim_sphere(0.02, 32, 16)!!;
	defer knob.free();
	mesh::op_move(&knob, 0.0, 0.5, 0.52);
	crate.append(&knob);
	scene.set_part("crate", crate);

	SceneLintReport rep = mesh::lint_scene(&scene);
	defer rep.free();
	sz dense = 0;
	foreach (iss : rep.issues)
	{
		if (iss.code != "dense_detail") continue;
		dense++;
		test::eq(iss.severity, "info");
		test::eq(iss.part, "crate");
	}
	test::eq(dense, 1);

	// The same knob at 6x4 segments (36 tris) stays under the minimum triangle count.
	scene.free();
	scene.init(mem);
	PolyMesh crate2 = make_grounded_box(1.0, 1.0, 1.0);
	PolyMesh knob2 = mesh::prim_sphere(0.02, 6, 4)!!;
	defer knob2.free();
	mesh::op_move(&knob2, 0.0, 0.5, 0.52);
	crate2.append(&knob2);
	scene.set_part("crate", crate2);
	SceneLintReport rep2 = mesh::lint_scene(&scene);
	defer rep2.free();
	foreach (iss : rep2.issues) test::ne(iss.code, "dense_detail");
}

macro Vec3f hex_srgb(String hex)
{
	Vec4f rgba = kmath::parse_hex_color(hex)!!;
	return { rgba.x, rgba.y, rgba.z };
}

fn void test_lint_emissive_saturation_hint()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		// 1. Impure bright HDR red (#ff2238 x 2.6): triggers info hint once per material,
		//    attached to the first matching visible part, and obeys `opts.part_name`.
		{
			mesh::Scene scene;
			scene.init(&tracker);
			defer scene.free();

			MatId ruby = scene.upsert_material({
				.name = "chest_ruby",
				.base_color = { 0.4f, 0.05f, 0.08f, 1.0f },
				.roughness = 0.2f,
				.emissive = hex_srgb("#ff2238"),
				.emissive_strength = 2.6f,
			});

			PolyMesh gem_a = make_grounded_box(0.5, 0.5, 0.5, dx: 0.0);
			gem_a.set_material(ruby);
			PolyMesh gem_b = make_grounded_box(0.5, 0.5, 0.5, dx: 1.5);
			gem_b.set_material(ruby);
			PolyMesh plain = make_grounded_box(0.5, 0.5, 0.5, dx: 3.0);

			scene.set_part("gem_a", gem_a);
			scene.set_part("gem_b", gem_b);
			scene.set_part("plain", plain);

			SceneLintReport rep = mesh::lint_scene(&scene, mesh::default_lint_options(), &tracker);
			defer rep.free();
			test::eq(rep.issues.len(), (sz)1);
			test::eq(rep.issues[0].code, "emissive_saturation");
			test::eq(rep.issues[0].severity, "info");
			test::eq(rep.issues[0].part, "gem_a");
			test::eq(rep.issues[0].message.contains("chest_ruby"), true);

			// Filtering to `gem_b` attaches the single hint to `gem_b`.
			LintOptions only_b = mesh::default_lint_options();
			only_b.part_name = "gem_b";
			SceneLintReport rep_b = mesh::lint_scene(&scene, only_b, &tracker);
			defer rep_b.free();
			test::eq(rep_b.issues.len(), (sz)1);
			test::eq(rep_b.issues[0].code, "emissive_saturation");
			test::eq(rep_b.issues[0].severity, "info");
			test::eq(rep_b.issues[0].part, "gem_b");

			// Filtering to `plain` (default material) emits zero emissive hints.
			LintOptions only_plain = mesh::default_lint_options();
			only_plain.part_name = "plain";
			SceneLintReport rep_plain = mesh::lint_scene(&scene, only_plain, &tracker);
			defer rep_plain.free();
			test::eq(rep_plain.issues.len(), (sz)0);
		}

		// 2. Strong saturation washout (#ff4466 x 4.0 and zero-hue-shift #ff6666 x 6.0).
		{
			mesh::Scene scene;
			scene.init(&tracker);
			defer scene.free();

			MatId wash_a = scene.upsert_material({
				.name = "neon_rose",
				.base_color = { 0.8f, 0.2f, 0.3f, 1.0f },
				.roughness = 0.3f,
				.emissive = hex_srgb("#ff4466"),
				.emissive_strength = 4.0f,
			});
			MatId wash_b = scene.upsert_material({
				.name = "coral_wash",
				.base_color = { 0.8f, 0.3f, 0.3f, 1.0f },
				.roughness = 0.3f,
				.emissive = hex_srgb("#ff6666"),
				.emissive_strength = 6.0f,
			});

			PolyMesh pa = make_grounded_box(0.5, 0.5, 0.5, dx: 0.0);
			pa.set_material(wash_a);
			PolyMesh pb = make_grounded_box(0.5, 0.5, 0.5, dx: 1.5);
			pb.set_material(wash_b);
			scene.set_part("pa", pa);
			scene.set_part("pb", pb);

			SceneLintReport rep = mesh::lint_scene(&scene, mesh::default_lint_options(), &tracker);
			defer rep.free();
			test::eq(rep.issues.len(), (sz)2);
			test::eq(has_issue(&rep, "pa", "emissive_saturation"), true);
			test::eq(has_issue(&rep, "pb", "emissive_saturation"), true);
			foreach (&iss : rep.issues) test::eq(iss.severity, "info");
		}

		// 3. Zero false positives: pure primary HDR red, SDR emissive, warm white HDR lamp,
		//    hidden part, unused material, and non-finite/zero strength.
		{
			mesh::Scene scene;
			scene.init(&tracker);
			defer scene.free();

			MatId pure_red = scene.upsert_material({
				.name = "pure_red",
				.base_color = { 0.5f, 0.0f, 0.0f, 1.0f },
				.roughness = 0.3f,
				.emissive = hex_srgb("#ff0000"),
				.emissive_strength = 5.0f,
			});
			MatId sdr_red = scene.upsert_material({
				.name = "sdr_red",
				.base_color = { 0.5f, 0.0f, 0.05f, 1.0f },
				.roughness = 0.3f,
				.emissive = hex_srgb("#8c0010"),
				.emissive_strength = 1.0f,
			});
			MatId warm_lamp = scene.upsert_material({
				.name = "warm_lamp",
				.base_color = { 0.9f, 0.8f, 0.7f, 1.0f },
				.roughness = 0.3f,
				.emissive = hex_srgb("#ffe0b0"),
				.emissive_strength = 5.0f,
			});
			MatId hidden_mat = scene.upsert_material({
				.name = "hidden_ruby",
				.base_color = { 0.5f, 0.1f, 0.1f, 1.0f },
				.roughness = 0.3f,
				.emissive = hex_srgb("#ff2238"),
				.emissive_strength = 2.6f,
			});
			(void)scene.upsert_material({
				.name = "unused_ruby",
				.base_color = { 0.5f, 0.1f, 0.1f, 1.0f },
				.roughness = 0.3f,
				.emissive = hex_srgb("#ff2238"),
				.emissive_strength = 3.5f,
			});
			MatId zero_str = scene.upsert_material({
				.name = "disabled_glow",
				.base_color = { 0.5f, 0.1f, 0.1f, 1.0f },
				.roughness = 0.3f,
				.emissive = hex_srgb("#ff2238"),
				.emissive_strength = 0.0f,
			});
			MatId nan_str = scene.upsert_material({
				.name = "nan_glow",
				.base_color = { 0.5f, 0.1f, 0.1f, 1.0f },
				.roughness = 0.3f,
				.emissive = hex_srgb("#ff2238"),
				.emissive_strength = float::nan,
			});

			PolyMesh p_pure = make_grounded_box(0.5, 0.5, 0.5, dx: 0.0);
			p_pure.set_material(pure_red);
			PolyMesh p_sdr = make_grounded_box(0.5, 0.5, 0.5, dx: 1.5);
			p_sdr.set_material(sdr_red);
			PolyMesh p_lamp = make_grounded_box(0.5, 0.5, 0.5, dx: 3.0);
			p_lamp.set_material(warm_lamp);
			PolyMesh p_hidden = make_grounded_box(0.5, 0.5, 0.5, dx: 4.5);
			p_hidden.set_material(hidden_mat);
			PolyMesh p_zero = make_grounded_box(0.5, 0.5, 0.5, dx: 6.0);
			p_zero.set_material(zero_str);
			PolyMesh p_nan = make_grounded_box(0.5, 0.5, 0.5, dx: 7.5);
			p_nan.set_material(nan_str);

			scene.set_part("p_pure", p_pure);
			scene.set_part("p_sdr", p_sdr);
			scene.set_part("p_lamp", p_lamp);
			scene.set_part("p_hidden", p_hidden, hidden: true);
			scene.set_part("p_zero", p_zero);
			scene.set_part("p_nan", p_nan);

			SceneLintReport rep = mesh::lint_scene(&scene, mesh::default_lint_options(), &tracker);
			defer rep.free();
			test::eq(rep.issues.len(), (sz)0);
		}
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_is_intra_group_pair()
{
	test::eq(mesh::is_intra_group_pair("path_cobbles", "plaza_cobbles"), false);
	test::eq(mesh::is_intra_group_pair("cottage/roof", "plaza_cobbles"), false);
	test::eq(mesh::is_intra_group_pair("plaza_cobbles", "cottage/roof"), false);
	test::eq(mesh::is_intra_group_pair("door/frame", "door/panel"), true);
	test::eq(mesh::is_intra_group_pair("cottage/door/frame", "cottage/door/panel"), true);
	test::eq(mesh::is_intra_group_pair("cottage/door/frame", "cottage/roof"), true);
	test::eq(mesh::is_intra_group_pair("tree/canopy", "cottage/roof"), false);
	test::eq(mesh::is_intra_group_pair("/foo", "/bar"), false);
	test::eq(mesh::is_intra_group_pair("", "a/b"), false);
}

fn void test_parse_contacts_mode_and_labels()
{
	test::eq(mesh::parse_contacts_mode("all")!!, mesh::ContactsMode.ALL);
	test::eq(mesh::parse_contacts_mode("ALL")!!, mesh::ContactsMode.ALL);
	test::eq(mesh::parse_contacts_mode("cross-group")!!, mesh::ContactsMode.CROSS_GROUP);
	test::eq(mesh::parse_contacts_mode("CROSS-GROUP")!!, mesh::ContactsMode.CROSS_GROUP);
	test::eq(mesh::parse_contacts_mode("cross_group")!!, mesh::ContactsMode.CROSS_GROUP);
	test::eq(mesh::parse_contacts_mode("summary")!!, mesh::ContactsMode.SUMMARY);
	test::eq(mesh::parse_contacts_mode("Summary")!!, mesh::ContactsMode.SUMMARY);
	test::@error(mesh::parse_contacts_mode(""), mesh::INVALID_CONTACTS_MODE);
	test::@error(mesh::parse_contacts_mode("none"), mesh::INVALID_CONTACTS_MODE);
	test::@error(mesh::parse_contacts_mode("banana"), mesh::INVALID_CONTACTS_MODE);

	test::eq(mesh::ContactsMode.ALL.label(), "all");
	test::eq(mesh::ContactsMode.CROSS_GROUP.label(), "cross-group");
	test::eq(mesh::ContactsMode.SUMMARY.label(), "summary");
}

fn void test_lint_contacts_mode_modular_groups()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		mesh::Scene scene;
		scene.init(&tracker);
		defer scene.free();

		// Modular cottage group: intra-group contact chain (base -> roof -> chimney) plus
		// intentional intra-group overlap (`cottage/door/frame` vs `cottage/door/panel`).
		SceneGroup door;
		door.init(&tracker);
		door.add_mesh("frame", make_grounded_box(0.8, 0.8, 0.2, dz: 1.2));
		door.add_mesh("panel", make_grounded_box(0.6, 0.7, 0.2, dz: 1.25));

		SceneGroup cottage;
		cottage.init(&tracker);
		cottage.add_mesh("base", make_grounded_box(2.0, 1.0, 2.0));
		cottage.add_mesh("roof", make_grounded_box(2.2, 0.5, 2.2, dy: 1.0));
		cottage.add_mesh("chimney", make_grounded_box(0.3, 0.4, 0.3, dx: -0.6, dy: 1.5));
		cottage.add_group("door", door);
		scene.set_group("cottage", cottage);

		// Tree group whose canopy rests on trunk (intra-group contact) and pokes cottage/roof (cross-group overlap).
		SceneGroup tree;
		tree.init(&tracker);
		tree.add_mesh("trunk", make_grounded_box(0.4, 1.1, 0.4, dx: 1.8));
		tree.add_mesh("canopy", make_grounded_box(1.4, 0.8, 1.4, dx: 1.6, dy: 1.1));
		scene.set_group("tree", tree);

		// Overlapping root parts (`path_cobbles` vs `plaza_cobbles`).
		scene.set_part("path_cobbles", make_grounded_box(1.0, 0.1, 1.0, dx: 0.0, dz: 4.0));
		scene.set_part("plaza_cobbles", make_grounded_box(1.0, 0.1, 1.4, dx: 0.6, dz: 4.0));

		// 1. ALL (default): reports both intra-group and cross-group intersecting issues
		//    plus visible top-face z_fighting on the coplanar `path_cobbles` / `plaza_cobbles` slabs.
		SceneLintReport rep_all = mesh::lint_scene(&scene, mesh::default_lint_options(), &tracker);
		defer rep_all.free();
		test::eq(rep_all.relations.len(), (sz)6);
		test::eq(rep_all.issues.len(), (sz)4);
		test::eq(has_pair_issue(&rep_all, "cottage/door/frame", "cottage/door/panel", "intersecting"), true);
		test::eq(has_pair_issue(&rep_all, "cottage/roof", "tree/canopy", "intersecting"), true);
		test::eq(has_pair_issue(&rep_all, "path_cobbles", "plaza_cobbles", "intersecting"), true);
		test::eq(has_pair_issue(&rep_all, "path_cobbles", "plaza_cobbles", "z_fighting"), true);

		// 2. CROSS_GROUP: suppresses `cottage/door/frame` vs `cottage/door/panel` from issues,
		//    keeps cross-group defects, retains full relations, and preserves intra-group support.
		LintOptions opts_cg = mesh::default_lint_options();
		opts_cg.contacts_mode = CROSS_GROUP;
		SceneLintReport rep_cg = mesh::lint_scene(&scene, opts_cg, &tracker);
		defer rep_cg.free();
		test::eq(rep_cg.relations.len(), (sz)6);
		test::eq(rep_cg.issues.len(), (sz)3);
		test::eq(has_pair_issue(&rep_cg, "cottage/door/frame", "cottage/door/panel", "intersecting"), false);
		test::eq(has_pair_issue(&rep_cg, "cottage/roof", "tree/canopy", "intersecting"), true);
		test::eq(has_pair_issue(&rep_cg, "path_cobbles", "plaza_cobbles", "intersecting"), true);
		test::eq(has_pair_issue(&rep_cg, "path_cobbles", "plaza_cobbles", "z_fighting"), true);

		bool found_chimney = false;
		bool found_canopy = false;
		foreach (&p : rep_cg.parts)
		{
			if (p.name == "cottage/chimney")
			{
				found_chimney = true;
				test::eq(p.grounded, false);
				test::eq(p.supported, true);
			}
			if (p.name == "tree/canopy")
			{
				found_canopy = true;
				test::eq(p.grounded, false);
				test::eq(p.supported, true);
			}
		}
		test::eq(found_chimney, true);
		test::eq(found_canopy, true);

		// 3. SUMMARY: keeps full relations and all lint issues as normal.
		LintOptions opts_sum = mesh::default_lint_options();
		opts_sum.contacts_mode = SUMMARY;
		SceneLintReport rep_sum = mesh::lint_scene(&scene, opts_sum, &tracker);
		defer rep_sum.free();
		test::eq(rep_sum.relations.len(), (sz)6);
		test::eq(rep_sum.issues.len(), (sz)4);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_lint_z_fighting_intra_and_inter_part()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		// 1. Intra-part coplanar overlap (merged roof slab + front bargeboard sharing z=+0.5 with different materials).
		{
			mesh::Scene s;
			s.init(&tracker);
			defer s.free();
			MatId tile_id = s.upsert_material({ .name = "tile", .base_color = { 0.7f, 0.3f, 0.2f, 1.0f }, .roughness = 0.7f });
			MatId wood_id = s.upsert_material({ .name = "wood", .base_color = { 0.4f, 0.25f, 0.15f, 1.0f }, .roughness = 0.8f });

			PolyMesh slab = mesh::prim_box(1.0, 0.2, 1.0, &tracker)!!;
			defer slab.free();
			mesh::op_ground(&slab);
			mesh::op_move(&slab, 0.0, 1.0, 0.0);
			slab.set_material(tile_id);

			PolyMesh barge = mesh::prim_box(0.8, 0.16, 0.08, &tracker)!!;
			defer barge.free();
			mesh::op_ground(&barge);
			mesh::op_move(&barge, 0.0, 1.02, 0.46); // front face at z = +0.50 (coplanar with slab!)
			barge.set_material(wood_id);

			PolyMesh merged = mesh::op_merge({ slab, barge }, &tracker);
			s.set_part("dormer", merged);

			SceneLintReport rep = mesh::lint_scene(&s, mesh::default_lint_options(), &tracker);
			defer rep.free();
			test::eq(has_issue(&rep, "dormer", "z_fighting"), true);

			bool saw_cross_mat = false;
			foreach (&iss : rep.issues)
			{
				if (iss.code == "z_fighting" && iss.message.contains("cross-material")) saw_cross_mat = true;
			}
			test::eq(saw_cross_mat, true);
		}

		// 2. Same bargeboard recessed by 2 cm behind slab front face (z=+0.48 vs z=+0.50): zero z_fighting.
		{
			mesh::Scene s;
			s.init(&tracker);
			defer s.free();

			PolyMesh slab = mesh::prim_box(1.0, 0.2, 1.0, &tracker)!!;
			defer slab.free();
			mesh::op_ground(&slab);
			mesh::op_move(&slab, 0.0, 1.0, 0.0);

			PolyMesh barge = mesh::prim_box(0.8, 0.16, 0.08, &tracker)!!;
			defer barge.free();
			mesh::op_ground(&barge);
			mesh::op_move(&barge, 0.0, 0.88, 0.44); // front at z=+0.48, tucked under slab

			PolyMesh merged = mesh::op_merge({ slab, barge }, &tracker);
			s.set_part("dormer_clean", merged);

			SceneLintReport rep = mesh::lint_scene(&s, mesh::default_lint_options(), &tracker);
			defer rep.free();
			test::eq(has_issue(&rep, "dormer_clean", "z_fighting"), false);
		}

		// 3. Inter-part near-coplanar overlap (0.8 mm <= 1.5 mm) vs separated (4 mm > 1.5 mm) vs adjacent (zero area).
		{
			mesh::Scene s;
			s.init(&tracker);
			defer s.free();

			PolyMesh wall = mesh::prim_box(2.0, 2.0, 0.2, &tracker)!!;
			mesh::op_ground(&wall);
			PolyMesh near_trim = mesh::prim_box(0.5, 0.5, 0.1, &tracker)!!;
			mesh::op_ground(&near_trim);
			mesh::op_move(&near_trim, 0.0, 0.5, 0.0508); // front at z = +0.1008 (0.8 mm proud of wall front z=+0.10)
			PolyMesh far_trim = mesh::prim_box(0.5, 0.5, 0.1, &tracker)!!;
			mesh::op_ground(&far_trim);
			mesh::op_move(&far_trim, 0.6, 0.5, 0.054); // front at z = +0.104 (4 mm proud)
			PolyMesh neighbor = mesh::prim_box(2.0, 2.0, 0.2, &tracker)!!;
			mesh::op_ground(&neighbor);
			mesh::op_move(&neighbor, 2.0, 0.0, 0.0); // coplanar front, adjacent edge only (zero overlap area)

			s.set_part("wall", wall);
			s.set_part("near_trim", near_trim);
			s.set_part("far_trim", far_trim);
			s.set_part("neighbor", neighbor);

			SceneLintReport rep = mesh::lint_scene(&s, mesh::default_lint_options(), &tracker);
			defer rep.free();
			test::eq(has_pair_issue(&rep, "wall", "near_trim", "z_fighting"), true);
			test::eq(has_pair_issue(&rep, "wall", "far_trim", "z_fighting"), false);
			test::eq(has_pair_issue(&rep, "wall", "neighbor", "z_fighting"), false);
		}

		// 4. Opposite-facing flush contact on single-sided meshes does NOT z-fight,
		//    while an open double-sided card flush on a visible top face DOES.
		{
			mesh::Scene s;
			s.init(&tracker);
			defer s.free();
			MatId ds_id = s.upsert_material({ .name = "foliage", .base_color = { 0.3f, 0.6f, 0.2f, 1.0f }, .roughness = 0.8f, .double_sided = true });

			PolyMesh a = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
			mesh::op_ground(&a);
			PolyMesh card;
			card.init(&tracker);
			// Downward-facing (-Y) double-sided quad flush on box top (y = 1.0), open air above.
			card.add_vert({ -0.3, 1.0, -0.3 });
			card.add_vert({  0.3, 1.0, -0.3 });
			card.add_vert({  0.3, 1.0,  0.3 });
			card.add_vert({ -0.3, 1.0,  0.3 });
			card.add_face({ 0, 1, 2, 3 });
			card.set_material(ds_id);

			s.set_part("ds_bot", a);
			s.set_part("ds_card", card);

			SceneLintReport rep = mesh::lint_scene(&s, mesh::default_lint_options(), &tracker);
			defer rep.free();
			test::eq(has_pair_issue(&rep, "ds_bot", "ds_card", "z_fighting"), true);
		}
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_lint_tiled_uvs_and_zfighting_material_severity()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		mesh::Scene s;
		s.init(&tracker);
		defer s.free();

		MatId wood_id = s.upsert_material({ .name = "wood", .base_color = { 0.4f, 0.25f, 0.15f, 1.0f }, .roughness = 0.8f });
		MatId plaster_id = s.upsert_material({ .name = "plaster", .base_color = { 0.88f, 0.85f, 0.78f, 1.0f }, .roughness = 0.9f });

		// 1. Tiled box-projected UVs outside [0, 1] downgrade uv_overlap from warning to info,
		//    whereas unit-square overlapping UVs remain warning.
		PolyMesh road = mesh::prim_box(12.0, 0.2, 6.0, &tracker)!!;
		mesh::op_ground(&road);
		mesh::op_uv_project(&road, BOX, scale: 0.5)!!;
		road.set_material(plaster_id);
		s.set_part("tiled_road", road);

		PolyMesh stacked = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		mesh::op_ground(&stacked);
		mesh::op_move(&stacked, 10.0, 0.0, 0.0);
		stacked.uvs.clear();
		stacked.uvs_auto = false;
		foreach (f : stacked.faces)
		{
			stacked.uvs.push({ 0.0f, 0.0f });
			stacked.uvs.push({ 1.0f, 0.0f });
			stacked.uvs.push({ 1.0f, 1.0f });
			stacked.uvs.push({ 0.0f, 1.0f });
		}
		stacked.set_material(wood_id);
		s.set_part("stacked_uv", stacked);

		// 2. Same-material flush timber post/beam joint -> z_fighting with severity "info".
		PolyMesh post = mesh::prim_box(0.2, 2.0, 0.2, &tracker)!!;
		mesh::op_ground(&post);
		mesh::op_move(&post, -10.0, 0.0, 0.0);
		post.set_material(wood_id);
		s.set_part("post", post);

		PolyMesh beam = mesh::prim_box(1.0, 0.2, 0.2, &tracker)!!;
		mesh::op_ground(&beam);
		mesh::op_move(&beam, -9.6, 1.4, 0.0); // front/back faces coplanar with post, same wood_id
		beam.set_material(wood_id);
		s.set_part("beam", beam);

		// 3. Cross-material flush plaster/timber overlap -> z_fighting with severity "warning".
		PolyMesh wall = mesh::prim_box(2.0, 2.0, 0.2, &tracker)!!;
		mesh::op_ground(&wall);
		mesh::op_move(&wall, -10.0, 0.0, 6.0);
		wall.set_material(plaster_id);
		s.set_part("wall_plaster", wall);

		PolyMesh trim = mesh::prim_box(0.4, 0.4, 0.2, &tracker)!!;
		mesh::op_ground(&trim);
		mesh::op_move(&trim, -10.0, 0.8, 6.0); // coplanar front/back with wall_plaster, different mat
		trim.set_material(wood_id);
		s.set_part("trim_wood", trim);

		SceneLintReport rep = mesh::lint_scene(&s, mesh::default_lint_options(), &tracker);
		defer rep.free();

		String tiled_sev = "";
		String stacked_sev = "";
		String same_zf_sev = "";
		String cross_zf_sev = "";
		foreach (&iss : rep.issues)
		{
			if (iss.code == "uv_overlap" && iss.part == "tiled_road") tiled_sev = iss.severity;
			if (iss.code == "uv_overlap" && iss.part == "stacked_uv") stacked_sev = iss.severity;
			if (iss.code == "z_fighting"
				&& ((iss.part == "post" && iss.other_part == "beam") || (iss.part == "beam" && iss.other_part == "post")))
			{
				same_zf_sev = iss.severity;
			}
			if (iss.code == "z_fighting"
				&& ((iss.part == "wall_plaster" && iss.other_part == "trim_wood")
					|| (iss.part == "trim_wood" && iss.other_part == "wall_plaster")))
			{
				cross_zf_sev = iss.severity;
			}
		}

		test::eq(tiled_sev, "info");
		test::eq(stacked_sev, "warning");
		test::eq(same_zf_sev, "info");
		test::eq(cross_zf_sev, "warning");
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_lint_z_fighting_same_material_uv_and_vcolor_mismatch()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		mesh::Scene s;
		s.init(&tracker);
		defer s.free();

		MatId trim_id = s.upsert_material({ .name = "iron_trim", .base_color = { 0.4f, 0.4f, 0.42f, 1.0f }, .roughness = 0.5f });
		MatId flat_id = s.upsert_material({ .name = "flat_wood", .base_color = { 0.5f, 0.35f, 0.2f, 1.0f }, .roughness = 0.8f });

		// 1. Same textured trim material with perpendicular/shifted UVs at overlapping corner -> warning.
		PolyMesh bar_a = mesh::prim_box(1.0, 0.05, 0.12, &tracker)!!;
		bar_a.uvs.clear();
		bar_a.uvs_auto = false;
		foreach (f : bar_a.faces)
		{
			bar_a.uvs.push({ 0.0f, 0.0f });
			bar_a.uvs.push({ 1.0f, 0.0f });
			bar_a.uvs.push({ 1.0f, 0.25f });
			bar_a.uvs.push({ 0.0f, 0.25f });
		}
		bar_a.set_material(trim_id);

		PolyMesh bar_b = mesh::prim_box(0.12, 0.05, 1.0, &tracker)!!;
		mesh::op_move(&bar_b, 0.44, 0.0, 0.44);
		bar_b.uvs.clear();
		bar_b.uvs_auto = false;
		foreach (f : bar_b.faces)
		{
			bar_b.uvs.push({ 0.15f, 0.50f });
			bar_b.uvs.push({ 0.65f, 0.50f });
			bar_b.uvs.push({ 0.65f, 0.75f });
			bar_b.uvs.push({ 0.15f, 0.75f });
		}
		bar_b.set_material(trim_id);

		PolyMesh corner = bar_a.clone(&tracker);
		corner.append(&bar_b);
		bar_a.free();
		bar_b.free();
		s.set_part("trim_corner", corner);

		// 2. Same textured material with identical UVs modulo 1 -> info.
		PolyMesh tile_a = mesh::prim_box(1.0, 0.1, 1.0, &tracker)!!;
		mesh::op_move(&tile_a, 5.0, 0.0, 0.0);
		tile_a.uvs.clear();
		tile_a.uvs_auto = false;
		foreach (f : tile_a.faces)
		{
			tile_a.uvs.push({ 0.0f, 0.0f });
			tile_a.uvs.push({ 1.0f, 0.0f });
			tile_a.uvs.push({ 1.0f, 1.0f });
			tile_a.uvs.push({ 0.0f, 1.0f });
		}
		tile_a.set_material(trim_id);

		PolyMesh tile_b = tile_a.clone(&tracker);
		for (sz i = 0; i < tile_b.uvs.len(); i++) tile_b.uvs[i] = tile_b.uvs[i] + (Vec2f){ 1.0f, 2.0f };
		PolyMesh same_uv = tile_a.clone(&tracker);
		same_uv.append(&tile_b);
		tile_a.free();
		tile_b.free();
		s.set_part("same_uv_tiles", same_uv);

		// 3. Same untextured material with differing TINT vertex colors -> warning.
		PolyMesh tint_a = mesh::prim_box(1.0, 0.1, 1.0, &tracker)!!;
		mesh::op_move(&tint_a, -5.0, 0.0, 0.0);
		tint_a.set_material(flat_id);
		tint_a.vcolor_mode = TINT;
		tint_a.vcolors.clear();
		for (sz i = 0; i < tint_a.verts.len(); i++) tint_a.vcolors.push({ 0.8f, 0.6f, 0.4f, 1.0f });

		PolyMesh tint_b = tint_a.clone(&tracker);
		tint_b.vcolors.clear();
		for (sz i = 0; i < tint_b.verts.len(); i++) tint_b.vcolors.push({ 0.2f, 0.2f, 0.2f, 1.0f });
		PolyMesh diff_tint = tint_a.clone(&tracker);
		diff_tint.append(&tint_b);
		tint_a.free();
		tint_b.free();
		s.set_part("diff_tint_overlap", diff_tint);

		@pool()
		{
			bool[] tex_flags = alloc::new_array(tmem, bool, s.materials.len());
			tex_flags[(sz)trim_id] = true;
			mesh::LintOptions opts = mesh::default_lint_options();
			opts.textured_mats = tex_flags;

			mesh::SceneLintReport rep = mesh::lint_scene(&s, opts, &tracker);
			defer rep.free();

			String trim_sev = "";
			String trim_msg = "";
			String same_uv_sev = "";
			String tint_sev = "";
			foreach (&iss : rep.issues)
			{
				if (iss.code != "z_fighting") continue;
				if (iss.part == "trim_corner")
				{
					trim_sev = iss.severity;
					trim_msg = iss.message;
				}
				else if (iss.part == "same_uv_tiles")
				{
					same_uv_sev = iss.severity;
				}
				else if (iss.part == "diff_tint_overlap")
				{
					tint_sev = iss.severity;
				}
			}

			test::eq(trim_sev, "warning");
			test::eq(trim_msg.contains("mismatched UV/color"), true);
			test::eq(same_uv_sev, "info");
			test::eq(tint_sev, "warning");
		};
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_lint_zfight_multi_clusters_and_instanced_ground_support()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		// 1. Multi-cluster z_fighting reports multiple coordinates & material tags.
		mesh::Scene s;
		s.init(&tracker);
		defer s.free();

		MatId red_mat = s.upsert_material({ .name = "trim_red", .base_color = { 0.8f, 0.1f, 0.1f, 1.0f }, .metallic = 0.0f, .roughness = 0.5f });
		MatId blue_mat = s.upsert_material({ .name = "trim_blue", .base_color = { 0.1f, 0.1f, 0.8f, 1.0f }, .metallic = 0.0f, .roughness = 0.5f });

		PolyMesh multi;
		multi.init(&tracker);
		double[3] xs = { -2.5, 0.0, 2.5 };
		foreach (x : xs)
		{
			PolyMesh a = mesh::prim_box(0.10, 0.10, 0.10, &tracker)!!;
			defer a.free();
			a.set_material(red_mat);
			mesh::op_move(&a, x, 0.05, 0.0);
			multi.append(&a);

			PolyMesh b = mesh::prim_box(0.10, 0.10, 0.10, &tracker)!!;
			defer b.free();
			b.set_material(blue_mat);
			mesh::op_move(&b, x, 0.05, 0.0005);
			multi.append(&b);
		}
		s.set_part("multi_zf", multi);

		mesh::SceneLintReport rep = mesh::lint_scene(&s, mesh::default_lint_options(), &tracker);
		defer rep.free();
		String zf_msg = "";
		foreach (&iss : rep.issues)
		{
			if (iss.code == "z_fighting" && iss.part == "multi_zf") zf_msg = iss.message;
		}
		test::eq(zf_msg.contains("other clusters:"), true);
		test::eq(zf_msg.contains("-2."), true);
		test::eq(zf_msg.contains("2."), true);
		test::eq(zf_msg.contains("[trim_red/trim_blue]"), true);

		// 2. Grounded GPU instances transitively support chassis -> lightbar while a real floater still warns.
		mesh::Scene s2;
		s2.init(&tracker);
		defer s2.free();

		PolyMesh wheel_proto = mesh::prim_box(0.25, 0.6, 0.6, &tracker)!!;
		defer wheel_proto.free();
		mesh::op_move(&wheel_proto, 0.0, 0.3, 0.0); // grounded at y=0, top y=0.6
		mesh::ProtoId wpid = s2.intern_mesh_prototype(&wheel_proto, "wheel");

		mesh::SceneInstanceSet wheels;
		wheels.init(&tracker, wpid);
		double[2] wx = { -0.8, 0.8 };
		double[2] wz = { -1.0, 1.0 };
		foreach (x : wx)
		{
			foreach (z : wz)
			{
				mesh::InstanceTransform tr = mesh::instance_transform_identity();
				tr.translation = { x, 0.0, z };
				wheels.transforms.push(tr);
			}
		}
		s2.set_instance_set("wheels", wheels);

		PolyMesh chassis = mesh::prim_box(1.9, 0.5, 2.6, &tracker)!!;
		mesh::op_move(&chassis, 0.0, 0.85, 0.0); // min.y=0.60 touches wheel tops flush
		s2.set_part("chassis", chassis);

		PolyMesh lightbar = mesh::prim_box(0.8, 0.15, 0.25, &tracker)!!;
		mesh::op_move(&lightbar, 0.0, 1.175, 0.0); // min.y=1.10 rests on chassis max.y=1.10
		s2.set_part("lightbar", lightbar);

		PolyMesh real_floater = mesh::prim_box(0.3, 0.3, 0.3, &tracker)!!;
		mesh::op_move(&real_floater, 0.0, 2.5, 0.0);
		s2.set_part("floater", real_floater);

		mesh::SceneLintReport rep2 = mesh::lint_scene(&s2, mesh::default_lint_options(), &tracker);
		defer rep2.free();

		test::eq(has_issue(&rep2, "chassis", "floating"), false);
		test::eq(has_issue(&rep2, "lightbar", "floating"), false);
		test::eq(has_issue(&rep2, "floater", "floating"), true);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
