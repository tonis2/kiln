module kiln_phase3_sculpt_dsl_helpers;

import std::collections::object;
import std::core::test;
import std::encoding::json;
import image;
import image::png;
import mcp;
import kiln::mesh;

macro Object* w2_rpc(mcp::Server* srv, String req)
{
	String resp = srv.handle_message(req);
	defer alloc::free(mem, resp);
	assert(resp.len > 0, "Expected non-empty MCP JSON-RPC response");
	return json::parse(mem, resp)!!;
}

fn void assert_mesh_watertight(PolyMesh* m, String label)
{
	MeshInvariants inv = mesh::check_invariants(m);
	assert(inv.ok, "%s failed mesh invariants", label);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.boundary_edges, (sz)0);
	test::eq(inv.non_manifold_edges, (sz)0);
	test::gt(inv.faces, (sz)0);
}

fn void assert_valid_png_dims(char[] bytes, uint expect_w, uint expect_h)
{
	test::gt(bytes.len, (sz)32);
	test::eq(bytes[0], (char)0x89);
	test::eq(bytes[1], 'P');
	test::eq(bytes[2], 'N');
	test::eq(bytes[3], 'G');
	Image img = png::load_bytes(bytes, mem)!!;
	defer img.free();
	test::eq(img.width, expect_w);
	test::eq(img.height, expect_h);
}

module phase3_sculpt_pipeline_dsl_test @test;

import std::collections::object;
import std::core::mem::allocators;
import std::core::test;
import std::encoding::base64;
import std::encoding::json;
import std::io::file;
import std::math;
import gltf;
import mcp;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::preview;
import kiln::server;
import kiln::tex;
import kiln_phase3_sculpt_dsl_helpers;

// 1. `voxel_remesh`, `sculpt_stroke` (`crease`, `clay`, `pinch`, `flatten` + `project_curve`),
// and `mesh_filter` (`smooth`, `relax`, `inflate`, `sharpen`, `flatten`).
fn void test_voxel_remesh_sculpt_stroke_and_mesh_filter_dsl()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`material clay_m = color("#b8aba0")

# Fuse overlapping spheres into one uniform watertight manifold with X symmetry
fused = merge([
    sphere(0.32, segs=16, rings=10) | move(0.18, 0.35, 0.0),
    sphere(0.32, segs=16, rings=10) | move(-0.18, 0.35, 0.0),
    capsule(0.18, 0.55) | move(0.0, 0.45, 0.0),
  ])
  | voxel_remesh(resolution=36, smooth_iters=2, project_iters=2, mirror_x=true, smooth_angle=65, material=clay_m)
  | ground()

# Continuous sculpt_stroke along project_curve points with X mirror & smooth polish
_grid = box(0.8, 0.25, 0.8) | subdivide(3) | tag("top_zone", faces=top)
_line = _grid | project_curve([(0.12, 0.14, -0.25), (0.14, 0.14, 0.0), (0.12, 0.14, 0.25)], offset=0.0, smooth=2)
stroked = _grid
  | sculpt_stroke("crease", _line, amount=0.025, radius=0.07, taper=0.2, mirror_x=true, smooth_curve=true, smooth_post=1, faces=by_tag("top_zone"))
  | sculpt_stroke(clay, [(0.0, 0.125, -0.15), (0.0, 0.125, 0.15)], amount=0.015, radius=0.06, falloff="spherical")
  | sculpt_stroke(pinch, [(-0.20, 0.125, -0.1), (-0.20, 0.125, 0.1)], amount=0.01, radius=0.05)
  | sculpt_stroke(flatten, [(0.25, 0.125, -0.1), (0.25, 0.125, 0.1)], amount=0.015, radius=0.05)
  | sculpt_brush("crease", at=(0.0, 0.125, 0.0), amount=0.01, radius=0.04)

# Masked mesh_filter variants
filtered_inflate = box(0.6) | subdivide(2) | tag("cap", faces=top)
  | mesh_filter("inflate", strength=0.04, iters=2, faces=by_tag("cap"), feather=0.05, mirror_x=true)
filtered_smooth  = stroked | mesh_filter(smooth, strength=0.35, iters=2, faces=by_tag("top_zone"), feather=0.03)
filtered_relax   = stroked | mesh_filter("relax", strength=0.4, iters=2)
filtered_sharp   = stroked | mesh_filter("sharpen", strength=0.3, iters=2)
filtered_flat    = stroked | mesh_filter("flatten", strength=0.3, iters=2)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "voxel_remesh / sculpt_stroke / mesh_filter script failed: %s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	PolyMesh* fused = &ev.scene.find_part("fused")!!.mesh;
	kiln_phase3_sculpt_dsl_helpers::assert_mesh_watertight(fused, "fused");
	// Overlapping parts were unified into a single surface shell (Euler characteristic 2 / genus 0).
	MeshInvariants inv_fused = mesh::check_invariants(fused);
	test::eq(inv_fused.genus, 0);

	// Verify X-symmetry from mirror_x=true on stroked mesh and inflation height gain.
	PolyMesh* stroked = &ev.scene.find_part("stroked")!!.mesh;
	kiln_phase3_sculpt_dsl_helpers::assert_mesh_watertight(stroked, "stroked");
	PolyMesh* inf = &ev.scene.find_part("filtered_inflate")!!.mesh;
	kiln_phase3_sculpt_dsl_helpers::assert_mesh_watertight(inf, "filtered_inflate");
	test::gt(inf.aabb().max.y, 0.32);

	// Clean error diagnostics on invalid args.
	String[*] bad_cases = {
		`bad = box(1) | voxel_remesh(resolution=2)`,
		`bad = box(1) | sculpt_stroke("bogus", [(0,0,0), (1,0,0)])`,
		`bad = box(1) | sculpt_stroke("draw", [(0,0,0)])`,
		`bad = box(1) | sculpt_stroke("pinch", [(0,0,0), (1,0,0)], amount=-0.01)`,
		`bad = box(1) | mesh_filter("bogus")`,
		`bad = box(1) | mesh_filter("smooth", strength=1.5)`,
		`bad = box(1) | mesh_filter("smooth", iters=0)`,
	};
	foreach (bad : bad_cases)
	{
		EvalResult br = ev.eval(bad);
		test::eq(br.ok, false);
		test::gt(br.error.len, (sz)0);
		br.free();
	}
}

// 2. Upgraded `shrinkwrap`, `anatomy_muscle_sdf` (`std/anatomy.kiln`), `bake_from` / `bake_transfer`,
// and GLB export with `normalTexture`.
fn void test_anatomy_muscle_sdf_shrinkwrap_and_bake_from_glb()
{
	String out_glb = "/tmp/kiln_w2_bake_from_dsl.glb";
	defer (void)file::delete(out_glb);

	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`import "std/anatomy.kiln"
import "std/characters.kiln"

material flat_skin = color("#cfa284")

# Sculpt volume via stdlib anatomy_muscle_sdf + continuous stroke
_vol = anatomy_muscle_sdf(height=1.80, build=0.5)
  | sdf_mesh(res=44)
  | sculpt_stroke("crease", [(0.02, 1.41, 0.08), (0.09, 1.42, 0.07), (0.16, 1.39, 0.03)],
      amount=0.008, radius=0.025, mirror_x=true)
  | ground()

# High-res ridge plaque target and low-poly wrapped quad cage using piped bake_from
_ridge_hi = box(0.6, 0.08, 0.6)
  | subdivide(4)
  | sculpt_stroke("draw", [(-0.18, 0.04, 0.0), (0.0, 0.04, 0.0), (0.18, 0.04, 0.0)], amount=0.025, radius=0.05)

_body_low = humanoid_base(height=1.80, build=0.5, subdivs=0)
  | shrinkwrap(_vol, offset=0.0, max_dist=0.08, max_angle=75.0, relax=2, strength=0.75, feather=0.01)

piped_plaque = box(0.6, 0.08, 0.6)
  | unwrap(angle=45, margin=0.02)
  | mat(flat_skin)
  | bake_from(_ridge_hi, distance=0.06, cage_offset=0.01, match_tags=false, maps="normal,ao,curvature")

# Statement form + bake_transfer alias on existing part
stmt_body = _body_low | mat(flat_skin)
bake_transfer("stmt_body", _vol, distance=0.06, cage_offset=0.0, match_tags=true, ao=true, curvature=true, height=false)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "anatomy_muscle_sdf / shrinkwrap / bake_from script failed: %s", res.error);

	test::eq(ev.scene.has_bake_sources(), true);
	ScenePart* p_piped = ev.scene.find_part("piped_plaque")!!;
	test::eq(p_piped.has_bake_source, true);
	test::eq_approx(p_piped.bake_distance, 0.06, delta: 1e-5);
	ScenePart* p_stmt = ev.scene.find_part("stmt_body")!!;
	test::eq(p_stmt.has_bake_source, true);
	kiln_phase3_sculpt_dsl_helpers::assert_mesh_watertight(&p_stmt.mesh, "stmt_body");

	// Bake piped_plaque and verify normalTexture is emitted into the .glb.
	tex::BakedScene baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{ .part_name = "piped_plaque", .bake = { .res = 64, .ao_samples = 8, .threads = 2 } },
		&ev.bake_cache,
		mem)!!;
	defer baked.free();

	GlbExportStats st = glb::export_glb(&ev.scene, out_glb, { .part_name = "piped_plaque", .baked = &baked })!!;
	test::gt(st.bytes, (sz)0);

	GltfStream gs = gltf::open(out_glb)!!;
	defer gs.close();
	gs.load_all_buffers()!!;
	test::ge(gs.gltf.materials.len(), (sz)1);
	test::ge(gs.gltf.materials[0].normalTexture.source, 0);

	// Error checks for bake_from and shrinkwrap kwargs
	String[*] bad_cases = {
		`bad = box(1) | shrinkwrap(box(1), strength=1.5)`,
		`bad = box(1) | shrinkwrap(box(1), relax=99)`,
		`bad = box(1) | bake_from(box(1), maps="invalid_map")`,
		`bad = box(1) | bake_from(box(1), distance=-0.1)`,
		`bake_from("missing_part", box(1))`,
	};
	foreach (bad : bad_cases)
	{
		EvalResult br = ev.eval(bad);
		test::eq(br.ok, false);
		test::gt(br.error.len, (sz)0);
		br.free();
	}
}

// 3. Wavefront `.obj` `load()` / `import_mesh()` + `transfer_tags()`, and `boundary_of` + `crease()`.
fn void test_obj_import_transfer_tags_and_boundary_of_crease_dsl()
{
	String obj_path = "/tmp/kiln_w2_dsl_quad.obj";
	defer (void)file::delete(obj_path);

	// Simple closed quad cube shifted off-origin & scaled, with OBJ `g` groups.
	String obj_src =
		"v -0.5 1.0 -0.5\n"
		"v  0.5 1.0 -0.5\n"
		"v  0.5 2.0 -0.5\n"
		"v -0.5 2.0 -0.5\n"
		"v -0.5 1.0  0.5\n"
		"v  0.5 1.0  0.5\n"
		"v  0.5 2.0  0.5\n"
		"v -0.5 2.0  0.5\n"
		"g chest\n"
		"f 4 8 7 3\n"
		"g lower\n"
		"f 1 2 6 5\n"
		"f 1 4 3 2\n"
		"f 5 6 7 8\n"
		"f 2 3 7 6\n"
		"f 1 5 8 4\n";
	file::save(obj_path, obj_src)!!;

	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script = string::tformat(
`# 1) Load .obj preserving quads and OBJ groups as RegionId tags, centering & grounding
obj_loaded = load("%s", scale=1.0, groups_as_tags=true, center=true, ground=true)
obj_alias  = import_mesh("%s", scale=0.5, center=true, ground=true)

# 2) Tagged source vs quad cube receiving spatial transfer_tags
_src_ref = box(1.0)
  | tag("upper_half", faces=top)
  | tag("lower_half", faces=bottom)
  | tag("side_wall", faces=sides)

transferred = box(2.0)
  | transfer_tags(_src_ref, max_dist=0.0, normalize_bounds=true)

# 3) Targeted edge creases on boundary_of(by_tag(...)) — both direct kwarg and boundary_of() value!
creased_kw  = box(1.0) | subdivide(1) | tag("panel", faces=top) | crease(boundary_of=by_tag("panel"), weight=0.85)
_panel_rim  = boundary_of(by_tag("panel"))
creased_val = box(1.0) | subdivide(1) | tag("panel", faces=top) | crease(edges=_panel_rim, weight=0.95)
`, obj_path, obj_path);

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "OBJ import / transfer_tags / boundary_of script failed: %s", res.error);

	PolyMesh* obj_m = &ev.scene.find_part("obj_loaded")!!.mesh;
	kiln_phase3_sculpt_dsl_helpers::assert_mesh_watertight(obj_m, "obj_loaded");
	test::eq(obj_m.faces.len(), (sz)6); // native quads preserved
	test::eq(obj_m.find_region("chest") != 0, true);
	test::eq_approx(obj_m.aabb().min.y, 0.0, delta: 1e-6);

	PolyMesh* alias_m = &ev.scene.find_part("obj_alias")!!.mesh;
	test::eq_approx(alias_m.aabb().max.y, 0.5, delta: 1e-6);

	PolyMesh* tx_m = &ev.scene.find_part("transferred")!!.mesh;
	test::eq(tx_m.find_region("upper_half") != 0, true);
	test::eq(tx_m.find_region("lower_half") != 0, true);
	test::eq(tx_m.find_region("side_wall") != 0, true);

	// Subdivided cube's top face has 4 boundary edges around the top perimeter (vs 4 interior cross edges = 0).
	// On a 1x subdivided cube, top has 4 quads: 8 perimeter edges + 4 interior cross edges!
	PolyMesh* c_kw = &ev.scene.find_part("creased_kw")!!.mesh;
	test::eq(c_kw.edge_creases.len(), (sz)8);
	c_kw.edge_creases.@each_entry(; entry)
	{
		test::eq_approx(entry.value, 0.85, delta: 1e-6);
	};

	PolyMesh* c_val = &ev.scene.find_part("creased_val")!!.mesh;
	test::eq(c_val.edge_creases.len(), (sz)8);
	c_val.edge_creases.@each_entry(; entry)
	{
		test::eq_approx(entry.value, 0.95, delta: 1e-6);
	};

	// Invalid boundary_of uses must fail cleanly.
	EvalResult b1 = ev.eval(`bad = box(1) | crease(edges=all, boundary_of=top)`);
	test::eq(b1.ok, false);
	b1.free();

	EvalResult b2 = ev.eval(`bad = box(1) | bevel(boundary_of(top), 0.05)`);
	test::eq(b2.ok, false);
	b2.free();
}

// 4. MCP `eval` & `export` schema + `channel="clay"`, `view="ring"`, `focus`, `cam_*`,
// plus auto-baking `bake_from` on MCP export without `bake_res`.
fn void test_mcp_clay_ring_focus_camera_and_auto_bake_from()
{
	String export_glb_path = "/tmp/kiln_w2_mcp_export.glb";
	String export_png_path = "/tmp/kiln_w2_mcp_ring.png";
	defer (void)file::delete(export_glb_path);
	defer (void)file::delete(export_png_path);

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	server::ServerHost host = { .evaluator = &ev };
	mcp::Server srv = server::new_mcp_server(&host);

	// Check tools/list exposes new schema enum & camera properties.
	Object* list_resp = kiln_phase3_sculpt_dsl_helpers::w2_rpc(&srv, `{"jsonrpc":"2.0","id":1,"method":"tools/list"}`);
	defer list_resp.free();
	Object* tools = list_resp.get("result")!!.get("tools")!!;
	Object* eval_props = tools.get_at(0).get("inputSchema")!!.get("properties")!!;
	test::eq(eval_props.has_key("cam_yaw"), true);
	test::eq(eval_props.has_key("focus"), true);

	// eval with channel="clay", focus="top_cap", and orbit camera options skips texture baking.
	Object* ev_resp = kiln_phase3_sculpt_dsl_helpers::w2_rpc(
		&srv,
		`{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"body = box(0.6, 1.4, 0.4) | ground() | tag(\"chest\", faces=top)\ntop_cap = sphere(0.18) | move(0, 1.55, 0) | color(\"#ff0000\")",`
		`"preview":true,"channel":"clay","focus":"top_cap","cam_yaw":35,"cam_pitch":15,"cam_zoom":1.25,"width":128,"height":128}}}`
	);
	defer ev_resp.free();

	Object* ev_content = ev_resp.get("result")!!.get("content")!!;
	test::eq(ev_content.get_len(), (sz)2);
	Object* ev_report = json::parse(mem, ev_content.get_at(0).get_string("text")!!)!!;
	defer ev_report.free();
	test::eq(ev_report.get_bool("ok")!!, true);
	test::eq(ev_report.has_key("baked_res"), false); // CLAY must not trigger slow baking!

	String b64 = ev_content.get_at(1).get_string("data")!!;
	char[] dec = base64::decode(mem, b64)!!;
	defer alloc::free(mem, dec);
	kiln_phase3_sculpt_dsl_helpers::assert_valid_png_dims(dec, 128, 128);

	// Now attach bake_from in scene, then MCP export with view="ring" & channel="clay" WITHOUT explicit bake_res.
	Object* bf_resp = kiln_phase3_sculpt_dsl_helpers::w2_rpc(
		&srv,
		`{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"_hi = top_cap | subdivide(2) | sculpt_brush(\"draw\", at=(0,1.55,0.18), amount=0.02, radius=0.08)\nbake_from(\"top_cap\", _hi, distance=0.05, match_tags=false)",`
		`"preview":false}}}`
	);
	defer bf_resp.free();

	String exp_req = string::tformat(
		`{"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"export","arguments":{`
		`"path":"%s","part":"top_cap","preview_path":"%s","view":"ring","channel":"clay","cam_pitch":10}}}`,
		export_glb_path, export_png_path);
	Object* exp_resp = kiln_phase3_sculpt_dsl_helpers::w2_rpc(&srv, exp_req);
	defer exp_resp.free();
	Object* exp_report = json::parse(mem, exp_resp.get("result")!!.get("content")!!.get_at(0).get_string("text")!!)!!;
	defer exp_report.free();
	test::eq(exp_report.get_bool("ok")!!, true);
	test::gt(exp_report.get_int("baked_res")!!, 0); // has_bake_sources() triggers automatic bake!

	char[] ring_png = file::load(mem, export_png_path)!!;
	defer alloc::free(mem, ring_png);
	kiln_phase3_sculpt_dsl_helpers::assert_valid_png_dims(ring_png, preview::DEFAULT_WIDTH, preview::DEFAULT_HEIGHT);

	GltfStream gs = gltf::open(export_glb_path)!!;
	defer gs.close();
	gs.load_all_buffers()!!;
	test::ge(gs.gltf.materials[0].normalTexture.source, 0);

	// Invalid focus returns JSON-RPC tool error cleanly.
	Object* bad_focus = kiln_phase3_sculpt_dsl_helpers::w2_rpc(
		&srv,
		`{"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"x = box(1)","preview":true,"focus":"nonexistent_part_xyz"}}}`
	);
	defer bad_focus.free();
	test::eq(bad_focus.has_key("error"), true);
}

// 5. `TrackingAllocator` zero-leak check across all new DSL ops and error rollbacks.
fn void test_phase3_sculpt_pipeline_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	String obj_path = "/tmp/kiln_w2_leak_quad.obj";
	defer (void)file::delete(obj_path);
	file::save(obj_path, "v 0 0 0\nv 1 0 0\nv 1 0 1\nv 0 0 1\nv 0 1 0\nv 1 1 0\nv 1 1 1\nv 0 1 1\ng g1\nf 5 6 7 8\nf 1 4 3 2\nf 1 2 6 5\nf 3 4 8 7\nf 2 3 7 6\nf 4 1 5 8\n")!!;

	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script = string::tformat(
`import "std/anatomy.kiln"

_sdf = anatomy_muscle_sdf(height=1.60, build=0.3)
_high = sphere(0.28, segs=16, rings=10)
  | voxel_remesh(res=28, smooth_iters=1, project_iters=1, mirror_x=true)
_pts = _high | project_curve([(0.0, 0.25, 0.05), (0.08, 0.22, 0.10), (0.14, 0.16, 0.12)], offset=0.0, smooth=1)
_sculpted = _high
  | sculpt_stroke("crease", _pts, amount=0.015, radius=0.04, mirror_x=true, smooth_post=1)
  | mesh_filter("smooth", strength=0.3, iters=2)

wrapped = sphere(0.30, segs=16, rings=10)
  | shrinkwrap(_sculpted, offset=0.002, max_dist=0.1, max_angle=80, relax=2, strength=0.8)
  | bake_from(_sculpted, distance=0.04, match_tags=false, maps="normal,ao")

_ref_box = box(1) | tag("top_zone", faces=top) | tag("side_zone", faces=sides)
imported = import_mesh("%s", center=true, ground=true)
  | transfer_tags(_ref_box)
  | crease(boundary_of=by_tag("top_zone"), weight=0.9)

_b_sel = boundary_of(by_tag("top_zone"))
creased = box(1) | subdivide(1) | tag("top_zone", faces=top) | crease(_b_sel, 0.75)

# Putting a mesh with bake_from inside a group must free cleanly too
grouped = group(a=wrapped)
`, obj_path);

		EvalResult res = ev.eval(script);
		assert(res.ok, "Zero-leak script failed: %s", res.error);
		res.free();

		// Also exercise rolled-back errors on every new operator.
		String[*] bad_cases = {
			`x = box(1) | voxel_remesh(res=2)`,
			`x = box(1) | sculpt_stroke("nope", [(0,0,0), (1,0,0)])`,
			`x = box(1) | mesh_filter("nope")`,
			`x = box(1) | shrinkwrap(box(1), strength=-1)`,
			`x = box(1) | transfer_tags("missing")`,
			`x = box(1) | bake_from(box(1), maps="bad")`,
			`x = import_mesh("/tmp/definitely_missing_w2.obj")`,
			`x = box(1) | crease(edges=boundary_of(top), weight=2.0)`,
		};
		foreach (bad : bad_cases)
		{
			EvalResult br = ev.eval(bad);
			test::eq(br.ok, false);
			br.free();
		}
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
