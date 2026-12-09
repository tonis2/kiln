module kiln_phase4_test @test;

import std::collections::object;
import std::core::mem::allocators;
import std::core::test;
import std::encoding::json;
import std::io::file;
import std::math;
import gltf;
import image;
import image::png;
import mcp;
import kiln::glb;
import kiln::lang;
import kiln::mesh;
import kiln::preview;
import kiln::server;
import kiln::tex;

macro double p4_ngon_cyl_vol(double r, double h, int segs)
{
	return 0.5 * (double)segs * r * r * math::sin(2.0 * math::PI / (double)segs) * h;
}

macro void p4_assert_valid_png(char[] bytes, uint expect_w, uint expect_h)
{
	test::gt(bytes.len, (sz)32);
	test::eq(bytes[0], (char)0x89);
	test::eq(bytes[1], 'P');
	test::eq(bytes[2], 'N');
	test::eq(bytes[3], 'G');
	image::Image img = image::png::load_bytes(bytes, mem)!!;
	defer img.free();
	if (expect_w > 0) test::eq(img.width, expect_w);
	if (expect_h > 0) test::eq(img.height, expect_h);
}

// 1. Mechanical Mounting Flange: beveled square plate with center bore + 6 batched bolt holes -> genus 7.
fn void test_mechanical_mounting_flange()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`plate = box(1.6, 0.2, 1.6) | bevel(vertical, 0.18, segs=3)
flange = box(1.6, 0.2, 1.6)
  | bevel(vertical, 0.18, segs=3)
  | cut(cyl(0.32, 0.6))
  | cut(cyl(0.08, 0.6), at=[(cos(rad(i * 60)) * 0.56, 0, sin(rad(i * 60)) * 0.56) for i in range(6)])
`;

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	MeshInvariants plate_inv = mesh::check_invariants(&ev.scene.find_part("plate")!!.mesh);
	MeshInvariants flange_inv = mesh::check_invariants(&ev.scene.find_part("flange")!!.mesh);

	test::eq(plate_inv.ok, true);
	test::eq(flange_inv.ok, true);
	test::eq(flange_inv.watertight, true);
	test::eq(flange_inv.consistent_winding, true);
	test::eq(flange_inv.boundary_edges, (sz)0);
	test::eq(flange_inv.non_manifold_edges, (sz)0);
	test::eq(flange_inv.genus, 7);

	double expected_vol = plate_inv.volume
		- p4_ngon_cyl_vol(0.32, 0.2, 24)
		- 6.0 * p4_ngon_cyl_vol(0.08, 0.2, 24);
	test::eq_approx(flange_inv.volume, expected_vol, delta: 1e-3);
}

// 2. Sci-Fi Windowed Bulkhead Wall: 3 batched arched window cutouts + 4 unioned pillars + recessed panel.
fn void test_scifi_windowed_bulkhead_wall()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`arch_win = box(0.76, 0.72, 0.8)
  | add(cyl(0.38, 0.8, segs=16, axis=z), at=(0, 0.36, 0))

bulkhead = box(5.6, 2.4, 0.30)
  | cut(arch_win, at=[(-1.6, 0.05, 0), (0.0, 0.05, 0), (1.6, 0.05, 0)])
  | add(box(0.24, 2.4, 0.42), at=[(-2.55, 0, 0), (-0.80, 0, 0), (0.80, 0, 0), (2.55, 0, 0)])
  | cut(box(0.44, 0.36, 0.16), at=(0.0, -0.78, 0.15))
`;

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	MeshInvariants win_inv = mesh::check_invariants(&ev.scene.find_part("arch_win")!!.mesh);
	MeshInvariants wall_inv = mesh::check_invariants(&ev.scene.find_part("bulkhead")!!.mesh);

	test::eq(win_inv.ok, true);
	test::eq(wall_inv.ok, true);
	test::eq(wall_inv.watertight, true);
	test::eq(wall_inv.consistent_winding, true);
	test::eq(wall_inv.boundary_edges, (sz)0);
	test::eq(wall_inv.non_manifold_edges, (sz)0);
	test::eq(wall_inv.genus, 3);

	double wall_base = 5.6 * 2.4 * 0.30;
	double windows_cut = 3.0 * win_inv.volume * (0.30 / 0.80);
	double pillars_add = 4.0 * 0.24 * 2.4 * (0.42 - 0.30);
	double panel_recess = 0.44 * 0.36 * 0.08;
	double expected_vol = wall_base - windows_cut + pillars_add - panel_recess;
	test::eq_approx(wall_inv.volume, expected_vol, delta: 2e-3);
}

// 3. Hollow Pipe T-Junction, Symmetric Cross-Pipe, and Cross-Bore Block.
fn void test_hollow_pipe_t_junction_and_cross_bore_block()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`t_pipe = cyl(0.40, 2.0, segs=20)
  | add(cyl(0.32, 1.2, segs=20, axis=x), at=(0.50, 0, 0))
  | cut(cyl(0.24, 2.4, segs=20))
  | cut(cyl(0.18, 1.4, segs=20, axis=x), at=(0.55, 0, 0))

cross_pipe = cyl(0.40, 2.0, segs=20)
  | add(cyl(0.36, 2.0, segs=20, axis=x))
  | cut(cyl(0.24, 2.4, segs=20))
  | cut(cyl(0.20, 2.4, segs=20, axis=x))

cross_block = box(1.4, 1.4, 1.4)
  | cut(cyl(0.32, 2.0, segs=20))
  | cut(cyl(0.32, 2.0, segs=20, axis=x))
`;

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	MeshInvariants t_inv = mesh::check_invariants(&ev.scene.find_part("t_pipe")!!.mesh);
	test::eq(t_inv.ok, true);
	test::eq(t_inv.watertight, true);
	test::eq(t_inv.consistent_winding, true);
	test::eq(t_inv.genus, 2);
	test::gt(t_inv.volume, 0.5);
	test::lt(t_inv.volume, 1.2);

	MeshInvariants cp_inv = mesh::check_invariants(&ev.scene.find_part("cross_pipe")!!.mesh);
	test::eq(cp_inv.ok, true);
	test::eq(cp_inv.watertight, true);
	test::eq(cp_inv.consistent_winding, true);
	test::eq(cp_inv.genus, 3);
	test::gt(cp_inv.volume, 0.6);
	test::lt(cp_inv.volume, 1.4);

	MeshInvariants cb_inv = mesh::check_invariants(&ev.scene.find_part("cross_block")!!.mesh);
	test::eq(cb_inv.ok, true);
	test::eq(cb_inv.watertight, true);
	test::eq(cb_inv.consistent_winding, true);
	test::eq(cb_inv.genus, 3);
	// Block volume 1.4^3 = 2.744 minus two intersecting bores (each ~0.443, overlap ~0.165 -> ~2.02).
	test::gt(cb_inv.volume, 1.85);
	test::lt(cb_inv.volume, 2.20);
}

// 4. Rounded Dice (`box | intersect(sphere)`) + L-Bracket (`box | cut(box) | bevel(sharp, ...)`).
fn void test_rounded_dice_and_beveled_l_bracket()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`dice = box(1.0, 1.0, 1.0) | intersect(sphere(0.68, segs=24, rings=16))

l_raw = box(1.2, 1.2, 0.4)
  | cut(box(0.8, 0.8, 0.8), at=(0.3, 0.3, 0))

l_bracket = box(1.2, 1.2, 0.4)
  | cut(box(0.8, 0.8, 0.8), at=(0.3, 0.3, 0))
  | bevel(sharp, 0.04, segs=2)
`;

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	MeshInvariants dice_inv = mesh::check_invariants(&ev.scene.find_part("dice")!!.mesh);
	test::eq(dice_inv.ok, true);
	test::eq(dice_inv.watertight, true);
	test::eq(dice_inv.genus, 0);
	test::gt(dice_inv.volume, 0.80);
	test::lt(dice_inv.volume, 0.99);
	test::eq_approx(dice_inv.bounds.size().x, 1.0, delta: 1e-4);
	test::eq_approx(dice_inv.bounds.size().y, 1.0, delta: 1e-4);
	test::eq_approx(dice_inv.bounds.size().z, 1.0, delta: 1e-4);

	MeshInvariants raw_inv = mesh::check_invariants(&ev.scene.find_part("l_raw")!!.mesh);
	test::eq(raw_inv.ok, true);
	test::eq(raw_inv.genus, 0);
	// Box [-0.6,0.6]^2 x 0.4 minus overlap [-0.1,0.6]^2 x 0.4 = 0.576 - 0.196 = 0.380.
	test::eq_approx(raw_inv.volume, 0.38, delta: 1e-4);

	MeshInvariants brk_inv = mesh::check_invariants(&ev.scene.find_part("l_bracket")!!.mesh);
	test::eq(brk_inv.ok, true);
	test::eq(brk_inv.watertight, true);
	test::eq(brk_inv.consistent_winding, true);
	test::eq(brk_inv.genus, 0);
	test::gt(brk_inv.volume, 0.34);
	test::lt(brk_inv.volume, raw_inv.volume);
}

// 5. Full Phase 4 + Phase 3 Pipeline: CSG flange + procedural material -> bake -> .glb round-trip -> preview PNG.
fn void test_phase4_plus_phase3_csg_bake_glb_preview()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`material copper_hex = preset("weathered_copper", rust=0.55)
  | hex(scale=12, gap=0.06)

flange = box(1.6, 0.2, 1.6)
  | bevel(vertical, 0.18, segs=3)
  | cut(cyl(0.32, 0.6, segs=20))
  | cut(cyl(0.08, 0.6, segs=12), at=[(cos(rad(i * 60)) * 0.56, 0, sin(rad(i * 60)) * 0.56) for i in range(6)])
  | ground()
  | mat(copper_hex)
`;

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), (sz)0);
	test::eq(ev.scene.parts.len(), (sz)1);

	ScenePart* flange_part = ev.scene.find_part("flange")!!;
	MeshInvariants inv = mesh::check_invariants(&flange_part.mesh);
	test::eq(inv.ok, true);
	test::eq(inv.genus, 7);

	// Bake at res=64, ao_samples=8 via tex::bake_scene.
	tex::BakedScene baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{ .bake = { .res = 64, .ao_samples = 8 } },
		&ev.bake_cache,
		mem
	)!!;
	defer baked.free();
	test::eq(baked.parts.len(), (sz)1);

	// Export baked CSG flange to /tmp/kiln_p4_flange.glb and clean up on defer.
	String glb_path = "/tmp/kiln_p4_flange.glb";
	defer (void)file::delete(glb_path);

	GlbExportStats stats = glb::export_glb(&ev.scene, glb_path, { .baked = &baked })!!;
	test::eq(stats.nodes, (sz)1);
	test::eq(stats.meshes, (sz)1);
	test::eq(stats.materials, (sz)1);
	test::gt(stats.triangles, (sz)0);
	test::gt(stats.bytes, (sz)0);

	// Open back with gltf::open and verify attributes & PBR textures.
	GltfStream stream = gltf::open(glb_path)!!;
	defer stream.close();
	stream.load_all_buffers()!!;
	stream.load_all_images()!!;

	test::eq(stream.gltf.meshes.len(), (sz)1);
	test::eq(stream.gltf.materials.len(), (sz)1);
	test::gt(stream.gltf.meshes[0].primitives.len(), (sz)0);
	foreach (&prim : stream.gltf.meshes[0].primitives)
	{
		gltf::Accessor pos_acc = stream.gltf.accessors[prim.attributes["POSITION"]!!];
		gltf::Accessor uv_acc = stream.gltf.accessors[prim.attributes["TEXCOORD_0"]!!];
		gltf::Accessor tan_acc = stream.gltf.accessors[prim.attributes["TANGENT"]!!];
		test::gt(pos_acc.count, 0u);
		test::eq(uv_acc.count, pos_acc.count);
		test::eq(tan_acc.count, pos_acc.count);
	}
	gltf::Material gmat = stream.gltf.materials[0];
	test::ge(gmat.baseColorTexture.source, 0);
	test::ge(gmat.normalTexture.source, 0);
	test::ge(gmat.occlusionTexture.source, 0);
	test::eq(gmat.occlusionTexture.source, gmat.metallicRoughnessTexture.source);

	// Render with preview::render_scene_png and verify a valid 128x128 PNG.
	char[] png_bytes = preview::render_scene_png(
		&ev.scene,
		{ .view = ISO, .width = 128, .height = 128, .baked = &baked },
		mem
	)!!;
	defer alloc::free(mem, png_bytes);
	p4_assert_valid_png(png_bytes, 128u, 128u);
}

// 6. Non-manifold rejection + transactional rollback keeps prior scene state intact.
fn void test_non_manifold_rejection_and_rollback()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult setup = ev.eval(
`keep_var = 42
anchor = box(1.0, 1.0, 1.0) | ground()
`);
	defer setup.free();
	assert(setup.ok, "%s", setup.error);
	test::eq(ev.scene.parts.len(), (sz)1);

	// Open plane input must fail with clear message and roll back earlier statements in the same script.
	EvalResult bad_cut = ev.eval(
`anchor = box(5.0, 5.0, 5.0)
extra_temp = box(0.4)
keep_var = 99
broken = plane(1, 1) | cut(box(1, 1, 1))
`);
	defer bad_cut.free();
	test::eq(bad_cut.ok, false);
	test::eq(bad_cut.error.contains("boolean requires watertight manifold meshes"), true);

	// Prior scene part and variable must be untouched; mid-script mutations rolled back.
	test::eq(ev.scene.parts.len(), (sz)1);
	test::@error(ev.scene.find_part("extra_temp"), mesh::PART_NOT_FOUND);
	test::@error(ev.scene.find_part("broken"), mesh::PART_NOT_FOUND);
	MeshInvariants anchor_inv = mesh::check_invariants(&ev.scene.find_part("anchor")!!.mesh);
	test::eq(anchor_inv.ok, true);
	test::eq_approx(anchor_inv.volume, 1.0, delta: 1e-6);

	EvalResult check_var = ev.eval(`ok_check = box(keep_var == 42 ? 1.0 : 2.0)`);
	defer check_var.free();
	assert(check_var.ok, "%s", check_var.error);
	test::eq_approx(mesh::check_invariants(&ev.scene.find_part("ok_check")!!.mesh).volume, 1.0, delta: 1e-6);

	// Secondary operand non-manifold check for add() and intersect() too.
	EvalResult bad_add = ev.eval(`x = box(1, 1, 1) | add(plane(1, 1))`);
	defer bad_add.free();
	test::eq(bad_add.ok, false);
	test::eq(bad_add.error.contains("boolean requires watertight manifold meshes"), true);

	EvalResult bad_inter = ev.eval(`x = box(1, 1, 1) | intersect(plane(1, 1))`);
	defer bad_inter.free();
	test::eq(bad_inter.ok, false);
	test::eq(bad_inter.error.contains("boolean requires watertight manifold meshes"), true);
}

// 7. Operator aliases, direct calls, string part names, `merge_coplanar`, `simplify_coplanar`,
//    sequential `intersect(..., at=[...])`, per-face materials, and progressive spec topics.
fn void test_boolean_aliases_options_materials_and_spec()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`material steel = pbr(color="#889098", rough=0.35, metal=0.9)
material brass = pbr(color="#c89e48", rough=0.30, metal=0.9)

cutter_part = box(0.4, 1.2, 0.4) | mat(brass)

# Direct call & aliases: union, subtract, diff, common
u_direct = union(box(1.0, 1.0, 1.0), box(1.0, 1.0, 1.0), at=(0.5, 0, 0))
s_str = box(1.0, 0.6, 1.0) | mat(steel) | subtract("cutter_part")
d_pipe = box(1.0, 1.0, 1.0) | diff(box(0.5, 2.0, 0.5))
c_seq = box(1.0, 1.0, 1.0) | common(box(1.0, 1.0, 1.0), at=[(0.2, 0, 0), (-0.2, 0, 0)])

# Empty batch list returns base unchanged
noop_cut = box(1.0, 1.0, 1.0) | cut(box(0.5), at=[])

# merge_coplanar=false followed by explicit simplify_coplanar / merge_coplanar
raw_u = box(1.0, 1.0, 1.0) | add(box(1.0, 1.0, 1.0), at=(0.5, 0, 0), merge_coplanar=false)
simp_u = raw_u | simplify_coplanar(tol=0.5)
simp_direct = merge_coplanar(raw_u, 0.5)
`;

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	// Union of two 1x1x1 cubes shifted by 0.5 -> 1.5 x 1.0 x 1.0 -> volume 1.5.
	MeshInvariants u_inv = mesh::check_invariants(&ev.scene.find_part("u_direct")!!.mesh);
	test::eq(u_inv.ok, true);
	test::eq_approx(u_inv.volume, 1.5, delta: 1e-4);

	// Subtraction using string part name preserves both steel (outer) and brass (cut cavity) materials.
	PolyMesh* s_mesh = &ev.scene.find_part("s_str")!!.mesh;
	MeshInvariants s_inv = mesh::check_invariants(s_mesh);
	test::eq(s_inv.ok, true);
	test::eq(s_inv.genus, 1);
	test::eq_approx(s_inv.volume, 1.0 * 0.6 * 1.0 - 0.4 * 0.6 * 0.4, delta: 1e-4);

	MatId steel_id = ev.scene.find_material("steel")!!;
	MatId brass_id = ev.scene.find_material("brass")!!;
	bool saw_steel = false;
	bool saw_brass = false;
	foreach (f : s_mesh.faces)
	{
		if (f.material == steel_id) saw_steel = true;
		if (f.material == brass_id) saw_brass = true;
	}
	test::eq(saw_steel, true);
	test::eq(saw_brass, true);

	// diff alias: genus 1, volume 1.0 - 0.25 = 0.75.
	MeshInvariants d_inv = mesh::check_invariants(&ev.scene.find_part("d_pipe")!!.mesh);
	test::eq(d_inv.ok, true);
	test::eq(d_inv.genus, 1);
	test::eq_approx(d_inv.volume, 0.75, delta: 1e-4);

	// Sequential intersection with shifted boxes at +0.2 and -0.2 -> X in [-0.3, 0.3] -> 0.6 x 1.0 x 1.0.
	MeshInvariants c_inv = mesh::check_invariants(&ev.scene.find_part("c_seq")!!.mesh);
	test::eq(c_inv.ok, true);
	test::eq_approx(c_inv.volume, 0.6, delta: 1e-4);

	// Empty batch `at=[]` preserves base box intact.
	MeshInvariants noop_inv = mesh::check_invariants(&ev.scene.find_part("noop_cut")!!.mesh);
	test::eq(noop_inv.ok, true);
	test::eq_approx(noop_inv.volume, 1.0, delta: 1e-6);

	// merge_coplanar=false leaves raw triangulation; simplify_coplanar reduces face count cleanly.
	PolyMesh* raw_m = &ev.scene.find_part("raw_u")!!.mesh;
	PolyMesh* simp_m = &ev.scene.find_part("simp_u")!!.mesh;
	PolyMesh* simp_d = &ev.scene.find_part("simp_direct")!!.mesh;
	MeshInvariants raw_inv = mesh::check_invariants(raw_m);
	MeshInvariants simp_inv = mesh::check_invariants(simp_m);
	MeshInvariants simpd_inv = mesh::check_invariants(simp_d);
	test::eq(raw_inv.ok, true);
	test::eq(simp_inv.ok, true);
	test::eq(simpd_inv.ok, true);
	test::lt(simp_m.faces.len(), raw_m.faces.len());
	test::eq(simp_d.faces.len(), simp_m.faces.len());
	test::eq_approx(simp_inv.volume, 1.5, delta: 1e-4);

	// Progressive spec topics: "booleans", "csg", "core", "modeling", and unknown fallback.
	String bool_spec = lang::get_spec("booleans");
	String csg_spec = lang::get_spec("csg");
	test::eq(bool_spec, csg_spec);
	test::eq(bool_spec.contains("add("), true);
	test::eq(bool_spec.contains("cut("), true);
	test::eq(bool_spec.contains("intersect("), true);
	test::eq(bool_spec.contains("simplify_coplanar("), true);
	test::eq(lang::get_spec("core").contains("booleans"), true);
	test::eq(lang::get_spec("modeling").contains("simplify_coplanar("), true);
	test::eq(lang::get_spec("nonexistent").contains("booleans"), true);

	// Verify MCP `inspect(topic="booleans")` returns the booleans spec.
	server::ServerHost host = { .evaluator = &ev };
	mcp::Server srv = server::new_mcp_server(&host);
	String resp_str = srv.handle_message(
		`{"jsonrpc":"2.0","id":401,"method":"tools/call","params":{"name":"inspect","arguments":{"topic":"booleans"}}}`
	);
	defer alloc::free(mem, resp_str);
	Object* rpc = json::parse(mem, resp_str)!!;
	defer rpc.free();
	String mcp_doc = rpc.get("result")!!.get("content")!!.get_at(0).get_string("text")!!;
	test::eq(mcp_doc, bool_spec);
}

// 8. Zero leaks under TrackingAllocator across all CSG ops, batching, simplification, and rollback.
fn void test_phase4_tracking_allocator_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		EvalResult r1 = ev.eval(
`base = box(1.4, 0.2, 1.4) | bevel(vertical, 0.14, segs=2)
flange = base
  | cut(cyl(0.25, 0.5, segs=16))
  | cut(cyl(0.07, 0.5, segs=10), at=[(cos(rad(i * 90)) * 0.45, 0, sin(rad(i * 90)) * 0.45) for i in range(4)])
bosses = box(1.2, 0.3, 1.2) | add(cyl(0.12, 0.4, segs=12), at=[(-0.35, 0.15, 0), (0.35, 0.15, 0)])
dice = box(1.0) | intersect(sphere(0.68, segs=16, rings=10))
seq_inter = box(1.0) | intersect(box(1.0), at=[(0.2, 0, 0), (-0.2, 0, 0)])
empty_inter = box(1.0) | intersect(box(1.0), at=[(5.0, 0, 0), (10.0, 0, 0)])
raw_u = union(box(1.0), "base", merge_coplanar=false) | simplify_coplanar(0.5)
`);
		assert(r1.ok, "%s", r1.error);
		r1.free();

		ev.checkpoint("csg_v1")!!;

		// Non-manifold failure must roll back cleanly without leaking.
		EvalResult r_bad = ev.eval(
`tmp = box(1.0) | add(cyl(0.2, 1.4, segs=12))
bad = plane(1, 1) | cut(box(1, 1, 1))
`);
		test::eq(r_bad.ok, false);
		r_bad.free();

		// Mutate, rollback, undo, and reset.
		EvalResult r2 = ev.eval(`extra = box(0.8) | diff(box(0.4, 1.2, 0.4))`);
		assert(r2.ok, "%s", r2.error);
		r2.free();

		ev.rollback("csg_v1")!!;
		ev.undo()!!;
		ev.reset();

		EvalResult r3 = ev.eval(`final_box = box(1.0) | cut(box(0.4, 1.5, 0.4)) | bevel(sharp, 0.03)`);
		assert(r3.ok, "%s", r3.error);
		r3.free();
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
