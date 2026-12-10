<*
 End-to-end Phase 5 integration tests covering the SDF sculpting DSL, QEM mesh decimation,
 `import` + `std/` macro libraries (`hardware`, `arch`, `organic`), upgraded MCP `inspect(lint=true)`
 and `export(collider=...)`, the `examples/golem.kiln` showcase, and zero-leak tracking.
*>
module kiln::phase5_test @test;

import std::collections::object;
import std::core::mem::allocators;
import std::core::test;
import std::encoding::json;
import std::io::file;
import std::io::path;
import std::math;
import gltf;
import mcp;
import kiln::glb;
import kiln::lang;
import kiln::mesh;
import kiln::server;
import kiln::tex;

<*
 Assert that a scene part exists and satisfies all watertight 2-manifold topology invariants.

 @param [&in] ev : "Evaluator owning the scene"
 @param [in] name : "Part name to verify"
 @param expected_genus : "Expected topological genus (default 0)"

 @return "Computed `MeshInvariants` for further volume/bounds checks"
*>
macro MeshInvariants p5_check_part(Evaluator* ev, String name, int expected_genus = 0)
{
	ScenePart* part = ev.scene.find_part(name)!!;
	MeshInvariants inv = mesh::check_invariants(&part.mesh);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.boundary_edges, (sz)0);
	test::eq(inv.non_manifold_edges, (sz)0);
	test::eq(inv.degenerate_faces, (sz)0);
	test::eq(inv.nan_verts, (sz)0);
	test::eq(inv.genus, expected_genus);
	test::gt(inv.volume, 0.0);
	return inv;
}

<*
 Send a JSON-RPC request string to an in-process MCP server and parse its JSON response.

 @param [&inout] srv : "Configured MCP server"
 @param [in] req : "JSON-RPC request payload"

 @return "Owned parsed JSON root object; release with `.free()`"
*>
macro Object* p5_rpc_call(mcp::Server* srv, String req)
{
	String resp = srv.handle_message(req);
	defer alloc::free(mem, resp);
	assert(resp.len > 0, "Expected non-empty JSON-RPC response");
	return json::parse(mem, resp)!!;
}

<*
 Extract the first text content payload from a successful MCP `tools/call` response.

 @param [&in] rpc_resp : "Parsed JSON-RPC response object"

 @return "Borrowed text payload owned by `rpc_resp`"
*>
macro String p5_text_payload(Object* rpc_resp)
{
	Object* result = rpc_resp.get("result")!!;
	Object* content = result.get("content")!!;
	Object* first = content.get_at(0);
	test::eq(first.get_string("type")!!, "text");
	return first.get_string("text")!!;
}

// ============================================================================
// 1. SDF DSL: All 9 Primitives + Volume & Genus Verification
// ============================================================================

fn void test_sdf_dsl_all_nine_primitives()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`p_sphere   = sdf_sphere(0.6) | sdf_mesh(res=36)
p_box      = sdf_box(1.0, 0.8, 0.6) | sdf_mesh(res=36)
p_rbox     = sdf_round_box(1.0, 0.8, 0.6, r=0.10) | sdf_mesh(res=36)
p_cap_y    = sdf_capsule(0.24, 0.70) | sdf_mesh(res=36)
p_cap_ab   = sdf_capsule((-0.3, -0.2, 0.0), (0.3, 0.25, 0.1), 0.18) | to_mesh(res=36)
p_torus    = sdf_torus(0.55, 0.18) | sculpt(res=42)
p_ellip    = sdf_ellipsoid(0.7, 0.45, 0.55) | sdf_mesh(res=36)
p_cone     = sdf_cone(0.45, 0.90) | sdf_mesh(res=36)
p_frustum  = sdf_cone(0.45, 0.20, 0.85) | sdf_mesh(res=36)
p_cyl      = sdf_cyl(0.35, 0.90) | sdf_mesh(res=36)
p_hemi     = sdf_sphere(0.6) | intersect(sdf_plane((0, -1, 0), 0.0)) | sdf_mesh(res=38)
`;

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	// Sphere: 4/3 * pi * 0.6^3
	MeshInvariants inv_sp = p5_check_part(&ev, "p_sphere", 0);
	double vol_sp = (4.0 / 3.0) * math::PI * 0.6 * 0.6 * 0.6;
	test::eq_approx(inv_sp.volume, vol_sp, delta: vol_sp * 0.04);

	// Box: 1.0 * 0.8 * 0.6 = 0.48
	MeshInvariants inv_bx = p5_check_part(&ev, "p_box", 0);
	test::eq_approx(inv_bx.volume, 0.48, delta: 0.48 * 0.04);

	// Round box: strictly smaller than box of same outer dimensions
	MeshInvariants inv_rbx = p5_check_part(&ev, "p_rbox", 0);
	test::lt(inv_rbx.volume, inv_bx.volume);
	test::gt(inv_rbx.volume, 0.38);

	// Vertical capsule: pi*r^2*h + 4/3*pi*r^3
	MeshInvariants inv_capy = p5_check_part(&ev, "p_cap_y", 0);
	double vol_capy = math::PI * 0.24 * 0.24 * 0.70 + (4.0 / 3.0) * math::PI * 0.24 * 0.24 * 0.24;
	test::eq_approx(inv_capy.volume, vol_capy, delta: vol_capy * 0.05);

	// 3D segment capsule (via to_mesh alias)
	MeshInvariants inv_capab = p5_check_part(&ev, "p_cap_ab", 0);
	double seg_len = math::sqrt(0.6 * 0.6 + 0.45 * 0.45 + 0.1 * 0.1);
	double vol_capab = math::PI * 0.18 * 0.18 * seg_len + (4.0 / 3.0) * math::PI * 0.18 * 0.18 * 0.18;
	test::eq_approx(inv_capab.volume, vol_capab, delta: vol_capab * 0.05);

	// Torus (via sculpt alias): genus 1, volume 2 * pi^2 * R * r^2
	MeshInvariants inv_tor = p5_check_part(&ev, "p_torus", 1);
	double vol_tor = 2.0 * math::PI * math::PI * 0.55 * 0.18 * 0.18;
	test::eq_approx(inv_tor.volume, vol_tor, delta: vol_tor * 0.06);

	// Ellipsoid: 4/3 * pi * rx * ry * rz
	MeshInvariants inv_el = p5_check_part(&ev, "p_ellip", 0);
	double vol_el = (4.0 / 3.0) * math::PI * 0.7 * 0.45 * 0.55;
	test::eq_approx(inv_el.volume, vol_el, delta: vol_el * 0.05);

	// Pointed cone: 1/3 * pi * r^2 * h
	MeshInvariants inv_co = p5_check_part(&ev, "p_cone", 0);
	double vol_co = (1.0 / 3.0) * math::PI * 0.45 * 0.45 * 0.90;
	test::eq_approx(inv_co.volume, vol_co, delta: vol_co * 0.06);

	// Truncated frustum cone: 1/3 * pi * h * (r1^2 + r1*r2 + r2^2)
	MeshInvariants inv_fr = p5_check_part(&ev, "p_frustum", 0);
	double vol_fr = (1.0 / 3.0) * math::PI * 0.85 * (0.45 * 0.45 + 0.45 * 0.20 + 0.20 * 0.20);
	test::eq_approx(inv_fr.volume, vol_fr, delta: vol_fr * 0.06);

	// Cylinder: pi * r^2 * h
	MeshInvariants inv_cy = p5_check_part(&ev, "p_cyl", 0);
	double vol_cy = math::PI * 0.35 * 0.35 * 0.90;
	test::eq_approx(inv_cy.volume, vol_cy, delta: vol_cy * 0.05);

	// Hemisphere via sdf_plane: half sphere volume and min.y >= -0.02
	MeshInvariants inv_he = p5_check_part(&ev, "p_hemi", 0);
	test::eq_approx(inv_he.volume, vol_sp * 0.5, delta: vol_sp * 0.04);
	test::eq_approx(inv_he.bounds.min.y, 0.0, delta: 0.02);
}

// ============================================================================
// 2. SDF DSL: Combinators, Overloads (`k=`, `at=`), and Spatial Modifiers
// ============================================================================

fn void test_sdf_dsl_combinators_and_modifiers()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`# Smooth combinators & overloaded CSG with k= and at= (single + list comprehension)
blended = sdf_sphere(0.45)
  | smin(sdf_sphere(0.35), k=0.14, at=(0.45, 0, 0))
  | sdf_mesh(res=36)

hole_block = sdf_box(1.2, 0.5, 1.2)
  | cut(sdf_cyl(0.18, 1.0), k=0.03, at=[(-0.30, 0, 0), (0.30, 0, 0)])
  | sdf_mesh(res=42)

smax_lens = sdf_sphere(0.6)
  | smax(sdf_sphere(0.6), k=0.04, at=(0.45, 0, 0))
  | sdf_mesh(res=36)

# Direct-call SDF combinator + ssub
direct_sub = ssub(sdf_box(1.0), sdf_sphere(0.55), k=0.04, at=(0, 0.45, 0))
  | sdf_mesh(res=36)

# Spatial modifiers: move, rot, scale, mirror(x)
mirrored = sdf_capsule((0.35, -0.25, 0), (0.55, 0.35, 0.1), 0.16)
  | rot(0, 10, 0)
  | scale(1.0, 1.1, 1.0)
  | move(0, 0.1, 0)
  | mirror(x)
  | smin(sdf_box(0.55, 0.30, 0.30), k=0.08)
  | sdf_mesh(res=38)

# Shell (hollow open bowl), sdf_round, and ridged/smooth sdf_displace
base_sphere = sdf_sphere(0.50) | sdf_mesh(res=36)
rounded_box = sdf_box(0.60) | sdf_round(0.08) | sdf_mesh(res=36)
raw_box     = sdf_box(0.60) | sdf_mesh(res=36)

hollow_bowl = sdf_sphere(0.55)
  | shell(0.09)
  | ssub(sdf_plane((0, -1, 0), 0.05), k=0.01)
  | sdf_mesh(res=42)

disp_smooth = sdf_sphere(0.55) | sdf_displace(amp=0.06, freq=3.0, octaves=3, seed=5, ridged=false) | sdf_mesh(res=36)
disp_ridged = sdf_sphere(0.55) | displace(amp=0.05, freq=2.8, octaves=3, seed=9, ridged=true) | sdf_mesh(res=36)
`;

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	MeshInvariants inv_bl = p5_check_part(&ev, "blended", 0);
	test::gt(inv_bl.bounds.max.x, 0.75);

	// Two disjoint vertical bores through the block -> genus 2.
	MeshInvariants inv_hb = p5_check_part(&ev, "hole_block", 2);
	test::lt(inv_hb.volume, 1.2 * 0.5 * 1.2);

	MeshInvariants inv_lens = p5_check_part(&ev, "smax_lens", 0);
	test::lt(inv_lens.volume, (4.0 / 3.0) * math::PI * 0.6 * 0.6 * 0.6 * 0.5);

	MeshInvariants inv_dsub = p5_check_part(&ev, "direct_sub", 0);
	test::lt(inv_dsub.volume, 1.0);

	// Mirrored SDF must be symmetric across X = 0.
	MeshInvariants inv_mir = p5_check_part(&ev, "mirrored", 0);
	test::eq_approx(inv_mir.bounds.min.x, -inv_mir.bounds.max.x, delta: 0.03);

	// sdf_round inflates outward so volume exceeds raw box.
	MeshInvariants inv_raw = p5_check_part(&ev, "raw_box", 0);
	MeshInvariants inv_rnd = p5_check_part(&ev, "rounded_box", 0);
	test::gt(inv_rnd.volume, inv_raw.volume);

	// Hollow hemispherical bowl has strictly less volume than a solid hemisphere.
	MeshInvariants inv_base = p5_check_part(&ev, "base_sphere", 0);
	MeshInvariants inv_bowl = p5_check_part(&ev, "hollow_bowl", 0);
	test::lt(inv_bowl.volume, inv_base.volume * 0.65);

	p5_check_part(&ev, "disp_smooth", 0);
	p5_check_part(&ev, "disp_ridged", 0);
}

// ============================================================================
// 3. Decimate DSL: Positional Ratio/Target, Kwargs, UV & Material Preservation
// ============================================================================

fn void test_decimate_dsl_modes_uvs_and_materials()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`material mat_top = pbr(color="#aa4422", rough=0.5, metal=0.1)
material mat_bot = pbr(color="#2244aa", rough=0.4, metal=0.8)

src_sphere = icosphere(0.8, subdiv=3)
dec_ratio  = src_sphere | decimate(0.4)
dec_target = src_sphere | decimate(200)
dec_kwargs = src_sphere | decimate(target_tris=180, max_error=0.05, preserve_boundary=true, angle=40)

uv_multi_src = icosphere(0.8, subdiv=3)
  | mat(mat_bot)
  | mat(mat_top, faces=by_normal((0, 1, 0), angle=75))
  | unwrap()

uv_multi_dec = uv_multi_src | decimate(0.5, preserve_uv=true, preserve_materials=true)
`;

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	MeshInvariants inv_src = p5_check_part(&ev, "src_sphere", 0);
	MeshInvariants inv_rat = p5_check_part(&ev, "dec_ratio", 0);
	MeshInvariants inv_tgt = p5_check_part(&ev, "dec_target", 0);
	MeshInvariants inv_kw  = p5_check_part(&ev, "dec_kwargs", 0);

	// Positional ratio 0.4 reduces tris close to 40% while preserving volume.
	test::lt(inv_rat.tris, inv_src.tris);
	test::le(inv_rat.tris, (sz)((double)inv_src.tris * 0.45));
	test::eq_approx(inv_rat.volume, inv_src.volume, delta: inv_src.volume * 0.05);

	// Positional target 200 hits ~200 tris.
	test::le(inv_tgt.tris, (sz)204);
	test::ge(inv_tgt.tris, (sz)150);

	// Keyword target_tris=180 respects budget.
	test::le(inv_kw.tris, (sz)184);
	test::gt(inv_kw.tris, (sz)50);

	// UV + multi-material preservation across unwrap() | decimate(0.5).
	PolyMesh* uvm_src = &ev.scene.find_part("uv_multi_src")!!.mesh;
	PolyMesh* uvm_dec = &ev.scene.find_part("uv_multi_dec")!!.mesh;
	MeshInvariants inv_uvm = p5_check_part(&ev, "uv_multi_dec", 0);
	test::lt(inv_uvm.tris, uvm_src.faces.len());
	test::eq(uvm_dec.uvs.len(), uvm_dec.face_verts.len());
	test::gt(uvm_dec.uvs.len(), (sz)0);

	MatId id_top = ev.scene.find_material("mat_top")!!;
	MatId id_bot = ev.scene.find_material("mat_bot")!!;
	bool saw_top = false;
	bool saw_bot = false;
	foreach (f : uvm_dec.faces)
	{
		if (f.material == id_top) saw_top = true;
		if (f.material == id_bot) saw_bot = true;
	}
	test::eq(saw_top, true);
	test::eq(saw_bot, true);
}

// ============================================================================
// 4. `import` of All 3 `std/` Libraries & Invariants of Every Macro (22 total)
// ============================================================================

fn void test_std_libraries_all_macros_watertight()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`import "std/hardware.kiln"
import "std/arch.kiln"
import "std/organic.kiln"

# std/hardware.kiln (8 macros)
hw_bolt    = hex_bolt()
hw_rivet   = rivet()
hw_washer  = washer()
hw_nut     = hex_nut()
hw_bracket = bracket_l()
hw_handle  = handle_bar()
hw_latch   = crate_latch()
hw_wheel   = wheel()

# std/arch.kiln (7 macros)
ar_plank   = plank()
ar_beam    = beam()
ar_column  = column_pillar()
ar_arch    = arch_block()
ar_stairs  = stair_flight()
ar_window  = window_frame()
ar_battle  = battlement()

# std/organic.kiln (7 macros)
or_boulder = rock_boulder(res=28, target_tris=400)
or_crag    = rock_crag(res=28, target_tris=450)
or_mush    = mushroom(res=28, target_tris=400)
or_trunk   = tree_trunk(res=30, target_tris=550)
or_canopy  = canopy_cluster(res=28, target_tris=450)
or_spire   = crystal_spire()
or_cluster = crystal_cluster()
`;

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	// Hardware (8)
	p5_check_part(&ev, "hw_bolt", 0);
	p5_check_part(&ev, "hw_rivet", 0);
	p5_check_part(&ev, "hw_washer", 1);
	p5_check_part(&ev, "hw_nut", 1);
	p5_check_part(&ev, "hw_bracket", 0);
	p5_check_part(&ev, "hw_handle", 0);
	p5_check_part(&ev, "hw_latch", 0);
	p5_check_part(&ev, "hw_wheel", 0);

	// Arch (7)
	p5_check_part(&ev, "ar_plank", 0);
	p5_check_part(&ev, "ar_beam", 0);
	p5_check_part(&ev, "ar_column", 0);
	p5_check_part(&ev, "ar_arch", 0);
	p5_check_part(&ev, "ar_stairs", 0);
	p5_check_part(&ev, "ar_window", 4);
	p5_check_part(&ev, "ar_battle", 0);

	// Organic (7)
	p5_check_part(&ev, "or_boulder", 0);
	p5_check_part(&ev, "or_crag", 0);
	p5_check_part(&ev, "or_mush", 0);
	p5_check_part(&ev, "or_trunk", 0);
	p5_check_part(&ev, "or_canopy", 0);
	p5_check_part(&ev, "or_spire", 0);
	p5_check_part(&ev, "or_cluster", 0);
}

// ============================================================================
// 5. Nested Relative Imports, Circular Import Rollback, & MCP Sandbox Guard
// ============================================================================

fn void test_import_nested_circular_and_mcp_sandbox()
{
	String root_dir = "/tmp/kiln_p5_imp_root";
	String sub_dir  = "/tmp/kiln_p5_imp_root/sub";
	String leaf_p   = "/tmp/kiln_p5_imp_root/sub/leaf.kiln";
	String mid_p    = "/tmp/kiln_p5_imp_root/mid.kiln";
	String cyc_a    = "/tmp/kiln_p5_imp_root/cyc_a.kiln";
	String cyc_b    = "/tmp/kiln_p5_imp_root/cyc_b.kiln";
	String out_p    = "/tmp/kiln_p5_outside_secret.kiln";

	path::mkdir(sub_dir, recursive: true)!!;
	defer
	{
		(void)file::delete(leaf_p);
		(void)file::delete(mid_p);
		(void)file::delete(cyc_a);
		(void)file::delete(cyc_b);
		(void)file::delete(out_p);
		(void)path::rmdir(sub_dir);
		(void)path::rmdir(root_dir);
	}

	file::save(leaf_p, "def leaf_cube(s=0.4) = box(s, s, s)\n")!!;
	file::save(mid_p, "import \"sub/leaf.kiln\"\ndef stacked_pair(s=0.4) = leaf_cube(s) | add(leaf_cube(s * 0.5), at=(0, s * 0.5, 0))\n")!!;
	file::save(cyc_a, "import \"cyc_b.kiln\"\n_a = box(1)\n")!!;
	file::save(cyc_b, "import \"cyc_a.kiln\"\n_b = box(1)\n")!!;
	file::save(out_p, "def forbidden_fn() = box(1)\n")!!;

	// A. Nested relative import (root -> mid.kiln -> sub/leaf.kiln).
	{
		Evaluator ev;
		ev.init(mem);
		defer ev.free();
		ev.set_base_dir(root_dir);

		EvalResult ok_res = ev.eval("import \"mid.kiln\"\nkeep_me = stacked_pair(0.6)\n");
		defer ok_res.free();
		assert(ok_res.ok, "%s", ok_res.error);
		p5_check_part(&ev, "keep_me", 0);

		// B. Circular import fails cleanly and rolls back transactionally.
		EvalResult cyc_res = ev.eval("transient_part = box(0.2)\nimport \"cyc_a.kiln\"\n");
		defer cyc_res.free();
		test::eq(cyc_res.ok, false);
		test::eq(cyc_res.error.contains("Circular import"), true);
		test::eq(@ok(ev.scene.find_part("keep_me")), true);
		test::eq(@ok(ev.scene.find_part("transient_part")), false);
	}

	// C. MCP root_dir sandbox blocks outside/traversal imports while allowing std/ and inside imports.
	{
		Evaluator ev;
		ev.init(mem);
		defer ev.free();

		server::ServerHost host;
		host.init(&ev, root_dir);
		mcp::Server srv = server::new_mcp_server(&host);

		// Traversal outside root must fail.
		Object* r_trav = p5_rpc_call(
			&srv,
			`{"jsonrpc":"2.0","id":501,"method":"tools/call","params":{"name":"eval","arguments":{`
			`"code":"import \"../kiln_p5_outside_secret.kiln\"\nx = forbidden_fn()","preview":false}}}`
		);
		defer r_trav.free();
		Object* d_trav = json::parse(mem, p5_text_payload(r_trav))!!;
		defer d_trav.free();
		test::eq(d_trav.get_bool("ok")!!, false);

		// Absolute path outside root must fail.
		Object* r_abs = p5_rpc_call(
			&srv,
			`{"jsonrpc":"2.0","id":502,"method":"tools/call","params":{"name":"eval","arguments":{`
			`"code":"import \"/tmp/kiln_p5_outside_secret.kiln\"\nx = forbidden_fn()","preview":false}}}`
		);
		defer r_abs.free();
		Object* d_abs = json::parse(mem, p5_text_payload(r_abs))!!;
		defer d_abs.free();
		test::eq(d_abs.get_bool("ok")!!, false);

		// std/ import IS permitted even inside sandbox.
		Object* r_std = p5_rpc_call(
			&srv,
			`{"jsonrpc":"2.0","id":503,"method":"tools/call","params":{"name":"eval","arguments":{`
			`"code":"import \"std/hardware.kiln\"\nbolt = hex_bolt() | ground()","preview":false}}}`
		);
		defer r_std.free();
		Object* d_std = json::parse(mem, p5_text_payload(r_std))!!;
		defer d_std.free();
		test::eq(d_std.get_bool("ok")!!, true);
		p5_check_part(&ev, "bolt", 0);

		// Relative import inside sandbox root IS permitted.
		Object* r_in = p5_rpc_call(
			&srv,
			`{"jsonrpc":"2.0","id":504,"method":"tools/call","params":{"name":"eval","arguments":{`
			`"code":"import \"mid.kiln\"\ninside_obj = stacked_pair(0.5) | ground()","preview":false}}}`
		);
		defer r_in.free();
		Object* d_in = json::parse(mem, p5_text_payload(r_in))!!;
		defer d_in.free();
		test::eq(d_in.get_bool("ok")!!, true);
		p5_check_part(&ev, "inside_obj", 0);
	}
}

// ============================================================================
// 6. Upgraded MCP `inspect(lint=true)`, `inspect(topic="sculpt")`, & `export(collider=...)`
// ============================================================================

fn void test_mcp_inspect_lint_and_export_colliders()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	server::ServerHost host;
	host.init(&ev);
	mcp::Server srv = server::new_mcp_server(&host);

	// Progressive spec disclosure for "sculpt" topic.
	Object* r_spec = p5_rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":600,"method":"tools/call","params":{"name":"inspect","arguments":{"topic":"sculpt"}}}`
	);
	defer r_spec.free();
	String sculpt_doc = p5_text_payload(r_spec);
	test::eq(sculpt_doc, lang::get_spec("sculpt"));
	test::eq(sculpt_doc.contains("sdf_mesh"), true);
	test::eq(sculpt_doc.contains("decimate("), true);

	// Scene exhibiting contact, intersecting, near_gap, and floating relations.
	Object* r_eval = p5_rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":601,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"material steel = pbr(color=\"#889098\", rough=0.4, metal=0.9)\n`
		`base = box(1.2, 0.5, 1.2) | ground() | mat(steel)\n`
		`top = box(0.6, 0.4, 0.6) | on(base) | mat(steel)\n`
		`peg = box(0.3, 0.4, 0.3) | move(0.3, 0.45, 0) | mat(steel)\n`
		`hover = box(0.3, 0.2, 0.3) | on(top, gap=0.01)","preview":false}}}`
	);
	defer r_eval.free();
	Object* d_eval = json::parse(mem, p5_text_payload(r_eval))!!;
	defer d_eval.free();
	test::eq(d_eval.get_bool("ok")!!, true);

	// Call MCP inspect(lint=true) and verify summary, contacts, and lint arrays.
	Object* r_insp = p5_rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":602,"method":"tools/call","params":{"name":"inspect","arguments":{"lint":true}}}`
	);
	defer r_insp.free();
	Object* d_insp = json::parse(mem, p5_text_payload(r_insp))!!;
	defer d_insp.free();

	Object* summary = d_insp.get("summary")!!;
	test::eq(summary.get_int("parts")!!, 4);
	test::eq(summary.get_int("tris")!!, 48);
	test::eq(summary.get_int("draw_calls")!!, 4);
	test::eq(summary.get_int("materials")!!, 2);

	Object* contacts = d_insp.get("contacts")!!;
	bool saw_contact = false;
	bool saw_intersect = false;
	bool saw_near_gap = false;
	for (sz i = 0; i < contacts.get_len(); i++)
	{
		String kind = contacts.get_at(i).get_string("kind")!!;
		if (kind == "contact") saw_contact = true;
		if (kind == "intersecting") saw_intersect = true;
		if (kind == "near_gap") saw_near_gap = true;
	}
	test::eq(saw_contact, true);
	test::eq(saw_intersect, true);
	test::eq(saw_near_gap, true);

	Object* lint_arr = d_insp.get("lint")!!;
	bool saw_lint_inter = false;
	bool saw_lint_gap = false;
	bool saw_lint_float = false;
	for (sz i = 0; i < lint_arr.get_len(); i++)
	{
		String code = lint_arr.get_at(i).get_string("code")!!;
		if (code == "intersecting") saw_lint_inter = true;
		if (code == "near_gap") saw_lint_gap = true;
		if (code == "floating") saw_lint_float = true;
	}
	test::eq(saw_lint_inter, true);
	test::eq(saw_lint_gap, true);
	test::eq(saw_lint_float, true);

	// Reset and author per-part colliders in `.kiln`, inspect via MCP, export authored/compound/override, and reject coacd/auto.
	ev.reset();
	Object* r_l = p5_rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":603,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"import \"std/hardware.kiln\"\n`
		`base = box(1.0, 0.4, 1.0) | ground() | collider(\"box\")\n`
		`bracket = bracket_l(0.8, 0.8, 0.4, 0.2) | on(base) | collider(\"quickhull\")","preview":false}}}`
	);
	defer r_l.free();
	Object* d_l = json::parse(mem, p5_text_payload(r_l))!!;
	defer d_l.free();
	test::eq(d_l.get_bool("ok")!!, true);

	// MCP inspect reports per-part authored `collider` strings.
	Object* r_insp_col = p5_rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":604,"method":"tools/call","params":{"name":"inspect","arguments":{}}}`
	);
	defer r_insp_col.free();
	Object* d_insp_col = json::parse(mem, p5_text_payload(r_insp_col))!!;
	defer d_insp_col.free();
	Object* insp_parts = d_insp_col.get("parts")!!;
	test::eq(insp_parts.get_len(), (sz)2);
	test::eq(insp_parts.get_at(0).get_string("collider")!!, "box");
	test::eq(insp_parts.get_at(1).get_string("collider")!!, "convex");

	String authored_path = "/tmp/kiln_p5_mcp_authored.glb";
	String merged_path   = "/tmp/kiln_p5_mcp_merged_compound.glb";
	String qh_path       = "/tmp/kiln_p5_mcp_quickhull.glb";
	defer (void)file::delete(authored_path);
	defer (void)file::delete(merged_path);
	defer (void)file::delete(qh_path);

	// Omitting `collider` emits per-part authored colliders automatically.
	Object* r_auth = p5_rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":605,"method":"tools/call","params":{"name":"export","arguments":{`
		`"path":"/tmp/kiln_p5_mcp_authored.glb"}}}`
	);
	defer r_auth.free();
	Object* d_auth = json::parse(mem, p5_text_payload(r_auth))!!;
	defer d_auth.free();
	test::eq(d_auth.get_bool("ok")!!, true);
	test::eq(d_auth.get_int("colliders")!!, 2);
	test::eq(d_auth.get_int("collider_meshes")!!, 1);
	{
		GltfStream s = gltf::open(authored_path)!!;
		defer s.close();
		test::eq(s.gltf.colliders.len(), (sz)2);
		test::eq(s.gltf.shapes.len(), (sz)1);
		test::eq(s.gltf.shapes[0].type, gltf::ShapeType.BOX);
	}

	// Merged export without `collider` emits 1 visual mesh + 2 compound child colliders.
	Object* r_mrg = p5_rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":606,"method":"tools/call","params":{"name":"export","arguments":{`
		`"path":"/tmp/kiln_p5_mcp_merged_compound.glb","merge":true}}}`
	);
	defer r_mrg.free();
	Object* d_mrg = json::parse(mem, p5_text_payload(r_mrg))!!;
	defer d_mrg.free();
	test::eq(d_mrg.get_bool("ok")!!, true);
	test::eq(d_mrg.get_int("nodes")!!, 1);
	test::eq(d_mrg.get_int("colliders")!!, 2);
	test::eq(d_mrg.get_int("collider_meshes")!!, 1);
	{
		GltfStream s = gltf::open(merged_path)!!;
		defer s.close();
		test::eq(s.gltf.colliders.len(), (sz)2);
		test::eq(s.gltf.nodes[0].children.len(), (sz)2);
	}

	// Explicit `collider:"quickhull"` override works; `coacd` and `auto` are rejected cleanly.
	Object* r_qh = p5_rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":607,"method":"tools/call","params":{"name":"export","arguments":{`
		`"path":"/tmp/kiln_p5_mcp_quickhull.glb","collider":"quickhull"}}}`
	);
	defer r_qh.free();
	Object* d_qh = json::parse(mem, p5_text_payload(r_qh))!!;
	defer d_qh.free();
	test::eq(d_qh.get_bool("ok")!!, true);
	test::eq(d_qh.get_int("colliders")!!, 2);
	test::eq(d_qh.get_int("collider_meshes")!!, 2);

	Object* r_bad_coacd = p5_rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":608,"method":"tools/call","params":{"name":"export","arguments":{`
		`"path":"/tmp/kiln_p5_mcp_bad.glb","collider":"coacd"}}}`
	);
	defer r_bad_coacd.free();
	test::eq(r_bad_coacd.has_key("error"), true);

	Object* r_bad_auto = p5_rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":609,"method":"tools/call","params":{"name":"export","arguments":{`
		`"path":"/tmp/kiln_p5_mcp_bad.glb","collider":"auto"}}}`
	);
	defer r_bad_auto.free();
	test::eq(r_bad_auto.has_key("error"), true);
}

// ============================================================================
// 7. Showcase Verification: `examples/golem.kiln` (Invariants, Lint, Bake, GLB + Auto Colliders)
// ============================================================================

fn void test_showcase_golem_invariants_bake_and_colliders()
{
	char[] raw = file::load(mem, "examples/golem.kiln")!!;
	defer alloc::free(mem, raw);

	Evaluator ev;
	ev.init(mem);
	defer ev.free();
	ev.set_base_dir("examples");

	EvalResult res = ev.eval((String)raw);
	defer res.free();
	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	sz visible_parts = 0;
	foreach (&part : ev.scene.parts)
	{
		if (part.hidden) continue;
		visible_parts++;
		MeshInvariants inv = mesh::check_invariants(&part.mesh);
		test::eq(inv.ok, true);
		test::eq(inv.watertight, true);
		test::eq(inv.consistent_winding, true);
		test::eq(inv.boundary_edges, (sz)0);
		test::eq(inv.non_manifold_edges, (sz)0);
		test::eq(inv.degenerate_faces, (sz)0);
		test::eq(inv.nan_verts, (sz)0);
		test::gt(inv.volume, 0.0);
	}
	test::ge(visible_parts, (sz)3);

	// Assembly lint must report zero errors and zero warnings.
	SceneLintReport rep = mesh::lint_scene(&ev.scene);
	defer rep.free();
	test::eq(rep.issues.len(), (sz)0);

	// Bake procedural PBR textures at 128px and export GLB with QuickHull CONVEX colliders.
	tex::SceneBakeOptions bake_opts = {
		.bake = { .res = 128, .ao_samples = 8 },
	};
	tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, bake_opts, &ev.bake_cache, mem)!!;
	defer baked.free();

	String glb_path = "/tmp/kiln_p5_golem_showcase.glb";
	defer (void)file::delete(glb_path);

	GlbExportStats stats = glb::export_glb(
		&ev.scene,
		glb_path,
		{ .baked = &baked, .collider_mode = CONVEX }
	)!!;
	test::eq(stats.nodes, visible_parts);
	test::gt(stats.colliders, (sz)0);
	test::gt(stats.bytes, (sz)1024);

	GltfStream stream = gltf::open(glb_path)!!;
	defer stream.close();
	stream.load_all_buffers()!!;
	test::gt(stream.gltf.textures.len(), (sz)0);
	test::gt(stream.gltf.images.len(), (sz)0);
	test::gt(stream.gltf.colliders.len(), (sz)0);
}

// ============================================================================
// 8. Zero Leaks under `TrackingAllocator` across SDF, Decimate, `import`, & Rollback
// ============================================================================

fn void test_phase5_tracking_allocator_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		EvalResult r1 = ev.eval(
`import "std/hardware.kiln"
import "std/arch.kiln"
import "std/organic.kiln"

sculpted = sdf_ellipsoid(0.5, 0.4, 0.45)
  | smin(sdf_capsule((0.3, 0, 0), (0.45, 0.4, 0), 0.14) | mirror(x), k=0.10)
  | sdf_displace(amp=0.04, freq=3.0, octaves=3, seed=2, ridged=false)
  | ssub(sdf_plane((0, 1, 0), -0.32), k=0.04)
  | sdf_mesh(res=28)
  | unwrap()
  | decimate(0.5)
  | ground()

bolt = hex_bolt() | move(1.5, 0, 0)
stairs = stair_flight(steps=4) | move(-2.0, 0, 0)
boulder = rock_boulder(r=0.4, res=24, target_tris=200) | move(0, 0, 1.5)
`);
		assert(r1.ok, "%s", r1.error);
		r1.free();

		ev.checkpoint("p5_v1")!!;

		// Failing SDF extraction & missing import must roll back cleanly without leaking.
		EvalResult r_bad_imp = ev.eval(`tmp_x = box(0.5)
import "std/nonexistent_module.kiln"
`);
		test::eq(r_bad_imp.ok, false);
		r_bad_imp.free();

		EvalResult r_bad_sdf = ev.eval(`tmp_y = sdf_sphere(0.3) | sdf_mesh(res=999)`);
		test::eq(r_bad_sdf.ok, false);
		r_bad_sdf.free();

		// Mutate, rollback, undo, reset, and re-evaluate.
		EvalResult r2 = ev.eval(`extra_nut = hex_nut() | decimate(0.8)`);
		assert(r2.ok, "%s", r2.error);
		r2.free();

		ev.rollback("p5_v1")!!;
		ev.undo()!!;
		ev.reset();

		EvalResult r3 = ev.eval(`final_blob = sdf_torus(0.4, 0.14) | sdf_mesh(res=28) | decimate(300)`);
		assert(r3.ok, "%s", r3.error);
		r3.free();
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
