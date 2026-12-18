module kiln_mcp_test @test;

import std::core::test;
import std::collections::object;
import std::encoding::base64;
import std::encoding::json;
import std::io::file;
import std::io::path;
import gltf;
import mcp;
import kiln::lang;
import kiln::mesh;
import kiln::server;

macro Object* rpc_call(mcp::Server* srv, String req)
{
	String resp = srv.handle_message(req);
	defer alloc::free(mem, resp);
	assert(resp.len > 0, "Expected non-empty JSON-RPC response");
	return json::parse(mem, resp)!!;
}

macro String get_text_payload(Object* rpc_resp)
{
	Object* result = rpc_resp.get("result")!!;
	Object* content = result.get("content")!!;
	Object* first = content.get_at(0);
	test::eq(first.get_string("type")!!, "text");
	return first.get_string("text")!!;
}

fn void test_initialize_and_tools_list()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	server::ServerHost host = { .evaluator = &ev };
	mcp::Server srv = server::new_mcp_server(&host);

	Object* init_resp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2024-11-05","clientInfo":{"name":"test","version":"1"}}}`
	);
	defer init_resp.free();

	Object* init_res = init_resp.get("result")!!;
	test::eq(init_res.get_string("protocolVersion")!!, "2024-11-05");
	Object* info = init_res.get("serverInfo")!!;
	test::eq(info.get_string("name")!!, "kiln");
	test::eq(info.get_string("version")!!, server::KILN_VERSION);

	Object* list_resp = rpc_call(&srv, `{"jsonrpc":"2.0","id":2,"method":"tools/list"}`);
	defer list_resp.free();

	Object* tools = list_resp.get("result")!!.get("tools")!!;
	test::eq(tools.get_len(), 4);
	test::eq(tools.get_at(0).get_string("name")!!, "eval");
	test::eq(tools.get_at(1).get_string("name")!!, "inspect");
	test::eq(tools.get_at(2).get_string("name")!!, "export");
	test::eq(tools.get_at(3).get_string("name")!!, "tx");

	for (sz i = 0; i < 4; i++)
	{
		Object* tool = tools.get_at(i);
		test::gt(tool.get_string("description")!!.len, 0);
		test::eq(tool.get("inputSchema")!!.get_string("type")!!, "object");
	}
	Object* inspect_props = tools.get_at(1).get("inputSchema")!!.get("properties")!!;
	test::eq(inspect_props.has_key("contacts"), true);
}

fn void test_eval_multipart_with_preview_and_source_alias()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	server::ServerHost host = { .evaluator = &ev };
	mcp::Server srv = server::new_mcp_server(&host);

	Object* resp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":10,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"material wood = preset(\"oak_wood\")\nbody = box(1.0, 0.6, 0.8) | ground() | mat(wood)\nlid = box(1.04, 0.08, 0.84) | on(body) | mat(wood)",`
		`"preview":true,"view":"quad","width":128,"height":128}}}`
	);
	defer resp.free();

	Object* content = resp.get("result")!!.get("content")!!;
	test::eq(content.get_len(), 2);

	// Block 0: JSON text report.
	Object* text_blk = content.get_at(0);
	test::eq(text_blk.get_string("type")!!, "text");
	Object* report = json::parse(mem, text_blk.get_string("text")!!)!!;
	defer report.free();

	test::eq(report.get_bool("ok")!!, true);
	test::eq(report.has_key("error"), false);

	Object* modified = report.get("modified")!!;
	test::eq(modified.get_len(), 2);
	test::eq(modified.get_string_at(0)!!, "body");
	test::eq(modified.get_string_at(1)!!, "lid");

	Object* parts = report.get("parts")!!;
	test::eq(parts.get_len(), 2);
	Object* p0 = parts.get_at(0);
	test::eq(p0.get_string("name")!!, "body");
	test::gt(p0.get_int("verts")!!, 0);
	test::gt(p0.get_int("tris")!!, 0);
	test::eq(p0.get_bool("watertight")!!, true);
	Object* sz0 = p0.get("size")!!;
	test::eq(sz0.get_len(), 3);
	test::eq_approx(sz0.get_float_at(0)!!, 1.0, delta: 1e-4);
	test::eq_approx(sz0.get_float_at(1)!!, 0.6, delta: 1e-4);
	test::eq_approx(sz0.get_float_at(2)!!, 0.8, delta: 1e-4);

	// Block 1: base64 PNG image with valid `\x89PNG` signature.
	Object* img_blk = content.get_at(1);
	test::eq(img_blk.get_string("type")!!, "image");
	test::eq(img_blk.get_string("mimeType")!!, "image/png");
	String b64 = img_blk.get_string("data")!!;
	test::gt(b64.len, 32);

	char[] decoded = base64::decode(mem, b64)!!;
	defer alloc::free(mem, decoded);
	test::gt(decoded.len, 8);
	test::eq(decoded[0], (char)0x89);
	test::eq(decoded[1], 'P');
	test::eq(decoded[2], 'N');
	test::eq(decoded[3], 'G');

	// `source` alias with `preview: false` returns only the text report block.
	Object* resp2 = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":11,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"source":"knob = sphere(0.06, segs=12, rings=8) | on(lid)","preview":false}}}`
	);
	defer resp2.free();

	Object* content2 = resp2.get("result")!!.get("content")!!;
	test::eq(content2.get_len(), 1);
	Object* report2 = json::parse(mem, content2.get_at(0).get_string("text")!!)!!;
	defer report2.free();
	test::eq(report2.get_bool("ok")!!, true);
	test::eq(report2.get("parts")!!.get_len(), 3);
}

fn void test_eval_invalid_syntax_rolls_back()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	server::ServerHost host = { .evaluator = &ev };
	mcp::Server srv = server::new_mcp_server(&host);

	Object* ok_resp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":20,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"base = box(1, 1, 1) | ground()","preview":false}}}`
	);
	defer ok_resp.free();

	// Syntax error must return ok:false, non-empty error, and keep prior scene intact.
	Object* bad_resp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":21,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"base = box(9, 9, 9)\nbroken = box(1, +","preview":false}}}`
	);
	defer bad_resp.free();

	Object* report = json::parse(mem, get_text_payload(bad_resp))!!;
	defer report.free();

	test::eq(report.get_bool("ok")!!, false);
	test::gt(report.get_string("error")!!.len, 0);
	test::eq(report.get("modified")!!.get_len(), 0);
	test::eq(report.get("parts")!!.get_len(), 1);
	test::eq(report.get("parts")!!.get_at(0).get_string("name")!!, "base");

	// Runtime error mid-script must also roll back `base` to its 1x1x1 dimensions.
	Object* rt_resp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":22,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"base = box(5, 5, 5) | ground()\noops = unknown_fn()","preview":false}}}`
	);
	defer rt_resp.free();

	Object* rt_report = json::parse(mem, get_text_payload(rt_resp))!!;
	defer rt_report.free();

	test::eq(rt_report.get_bool("ok")!!, false);
	test::gt(rt_report.get_string("error")!!.len, 0);
	Object* base_size = rt_report.get("parts")!!.get_at(0).get("size")!!;
	test::eq_approx(base_size.get_float_at(0)!!, 1.0, delta: 1e-4);
}

fn void test_inspect_invariants_lint_and_topic()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	server::ServerHost host = { .evaluator = &ev };
	mcp::Server srv = server::new_mcp_server(&host);

	Object* build_resp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":30,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"base = box(1, 0.5, 1) | ground()\ncap = box(0.6, 0.2, 0.6) | on(base)\nfloater = box(0.2, 0.2, 0.2) | move(0, 2.5, 0)\nsheet = plane(1, 1)","preview":false}}}`
	);
	defer build_resp.free();

	Object* insp_resp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":31,"method":"tools/call","params":{"name":"inspect","arguments":{"lint":true}}}`
	);
	defer insp_resp.free();

	Object* data = json::parse(mem, get_text_payload(insp_resp))!!;
	defer data.free();

	Object* parts = data.get("parts")!!;
	test::eq(parts.get_len(), 4);

	Object* base = parts.get_at(0);
	test::eq(base.get_string("name")!!, "base");
	test::eq(base.get_int("verts")!!, 8);
	test::eq(base.get_int("faces")!!, 6);
	test::eq(base.get_int("tris")!!, 12);
	test::eq(base.get_int("edges")!!, 12);
	test::eq(base.get_bool("watertight")!!, true);
	test::eq(base.get_bool("consistent_winding")!!, true);
	test::eq(base.get_int("boundary_edges")!!, 0);
	test::eq(base.get_int("non_manifold_edges")!!, 0);
	test::eq(base.get_int("genus")!!, 0);
	test::eq_approx(base.get_float("volume")!!, 0.5, delta: 1e-4);
	test::eq_approx(base.get_float("surface_area")!!, 4.0, delta: 1e-4);
	test::eq(base.get("min")!!.get_len(), 3);
	test::eq(base.get("max")!!.get_len(), 3);
	test::eq(base.get("size")!!.get_len(), 3);
	test::eq(base.get("center")!!.get_len(), 3);
	test::eq(base.get("pivot")!!.get_len(), 3);

	Object* mats = data.get("materials")!!;
	test::ge(mats.get_len(), 1);
	test::eq(mats.get_at(0).get_string("name")!!, "default");

	Object* lint = data.get("lint")!!;
	bool saw_floating = false;
	bool saw_non_watertight = false;
	bool saw_zero_vol = false;
	for (sz i = 0; i < lint.get_len(); i++)
	{
		Object* item = lint.get_at(i);
		String pname = item.get_string("part")!!;
		String code = item.get_string("code")!!;
		test::ne(pname, "base");
		test::ne(pname, "cap");
		if (pname == "floater" && code == "floating") saw_floating = true;
		if (pname == "sheet" && code == "non_watertight") saw_non_watertight = true;
		if (pname == "sheet" && code == "zero_volume") saw_zero_vol = true;
	}
	test::eq(saw_floating, true);
	test::eq(saw_non_watertight, true);
	test::eq(saw_zero_vol, true);

	// Single-part inspect without lint omits `lint` key.
	Object* one_resp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":32,"method":"tools/call","params":{"name":"inspect","arguments":{"part":"base"}}}`
	);
	defer one_resp.free();
	Object* one_data = json::parse(mem, get_text_payload(one_resp))!!;
	defer one_data.free();
	test::eq(one_data.get("parts")!!.get_len(), 1);
	test::eq(one_data.has_key("lint"), false);

	// Topic lookup returns `.kiln` spec documentation directly.
	Object* spec_resp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":33,"method":"tools/call","params":{"name":"inspect","arguments":{"topic":"modeling"}}}`
	);
	defer spec_resp.free();
	String spec_text = get_text_payload(spec_resp);
	test::eq(spec_text, lang::get_spec("modeling"));

	// Direct `format_inspect_json` works cleanly with `tmem` inside `@pool()`.
	@pool()
	{
		String tmp_json = server::format_inspect_json(&ev.scene, "base", true, tmem);
		Object* parsed = json::parse(mem, tmp_json)!!;
		defer parsed.free();
		test::eq(parsed.get("parts")!!.get_len(), 1);
		test::eq(parsed.get("lint")!!.get_len(), 0);
	};
}

fn void test_export_glb_preview_and_root_sandbox()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	server::ServerHost host = { .evaluator = &ev };
	mcp::Server srv = server::new_mcp_server(&host);

	Object* build_resp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":40,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"material iron = preset(\"cast_iron\")\nbody = box(1, 0.5, 1) | ground() | mat(iron)\ntop = cyl(0.25, 0.4, segs=12) | on(body) | mat(iron)","preview":false}}}`
	);
	defer build_resp.free();

	String glb_path = "/tmp/kiln_mcp_test.glb";
	String png_path = "/tmp/kiln_mcp_test.png";
	(void)file::delete(glb_path);
	(void)file::delete(png_path);

	Object* exp_resp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":41,"method":"tools/call","params":{"name":"export","arguments":{`
		`"path":"/tmp/kiln_mcp_test.glb","preview_path":"/tmp/kiln_mcp_test.png","view":"iso"}}}`
	);
	defer exp_resp.free();

	Object* exp_data = json::parse(mem, get_text_payload(exp_resp))!!;
	defer exp_data.free();
	test::eq(exp_data.get_bool("ok")!!, true);
	test::eq(exp_data.get_string("path")!!, glb_path);
	test::eq(exp_data.get_int("nodes")!!, 2);
	test::eq(exp_data.get_int("meshes")!!, 2);
	test::gt(exp_data.get_int("primitives")!!, 0);
	test::eq(exp_data.get_int("materials")!!, 1);
	test::gt(exp_data.get_int("vertices")!!, 0);
	test::gt(exp_data.get_int("triangles")!!, 0);
	test::gt(exp_data.get_int("bytes")!!, 0);

	test::eq(file::exists(glb_path), true);
	test::eq((long)exp_data.get_int("bytes")!!, file::get_size(glb_path)!!);

	GltfStream stream = gltf::open(glb_path)!!;
	defer stream.close();
	stream.load_all_buffers()!!;
	test::eq(stream.gltf.nodes.len(), 2);
	test::eq(stream.gltf.meshes.len(), 2);

	test::eq(file::exists(png_path), true);
	char[] png_bytes = file::load(mem, png_path)!!;
	defer alloc::free(mem, png_bytes);
	test::gt(png_bytes.len, 8);
	test::eq(png_bytes[0], (char)0x89);
	test::eq(png_bytes[1], 'P');
	test::eq(png_bytes[2], 'N');
	test::eq(png_bytes[3], 'G');

	// Verify fused `eval` with `export_path` and `merge: true`.
	String merged_path = "/tmp/kiln_mcp_eval_merged.glb";
	(void)file::delete(merged_path);
	Object* eval_exp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":42,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"cap = box(0.2, 0.1, 0.2) | on(top)","preview":false,"export_path":"/tmp/kiln_mcp_eval_merged.glb","merge":true}}}`
	);
	defer eval_exp.free();

	Object* eval_data = json::parse(mem, get_text_payload(eval_exp))!!;
	defer eval_data.free();
	test::eq(eval_data.get_bool("ok")!!, true);
	Object* exported = eval_data.get("exported")!!;
	test::eq(exported.get_string("path")!!, merged_path);
	test::eq(exported.get_int("nodes")!!, 1);
	test::eq(exported.get_int("meshes")!!, 1);

	GltfStream mstream = gltf::open(merged_path)!!;
	defer mstream.close();
	test::eq(mstream.gltf.nodes.len(), 1);

	// Verify `root_dir` sandbox blocks traversal and outside absolute paths, but permits relative paths inside root.
	server::ServerHost jailed_host = { .evaluator = &ev, .root_dir = "/tmp" };
	mcp::Server jailed_srv = server::new_mcp_server(&jailed_host);

	Object* esc1 = rpc_call(
		&jailed_srv,
		`{"jsonrpc":"2.0","id":43,"method":"tools/call","params":{"name":"export","arguments":{"path":"../escape.glb"}}}`
	);
	defer esc1.free();
	test::eq(esc1.has_key("error"), true);

	Object* esc2 = rpc_call(
		&jailed_srv,
		`{"jsonrpc":"2.0","id":44,"method":"tools/call","params":{"name":"export","arguments":{"path":"/var/tmp/kiln_outside.glb"}}}`
	);
	defer esc2.free();
	test::eq(esc2.has_key("error"), true);

	String safe_path = "/tmp/kiln_mcp_sandbox_ok.glb";
	(void)file::delete(safe_path);
	Object* ok_jailed = rpc_call(
		&jailed_srv,
		`{"jsonrpc":"2.0","id":45,"method":"tools/call","params":{"name":"export","arguments":{"path":"kiln_mcp_sandbox_ok.glb"}}}`
	);
	defer ok_jailed.free();
	Object* ok_jailed_data = json::parse(mem, get_text_payload(ok_jailed))!!;
	defer ok_jailed_data.free();
	test::eq(ok_jailed_data.get_bool("ok")!!, true);
	String got_path = ok_jailed_data.get_string("path")!!;
	@pool()
	{
		Path got_norm = path::tnew(got_path)!!;
		Path want_norm = path::tnew(safe_path)!!;
		test::eq((String)got_norm, (String)want_norm);
	};
	test::eq(file::exists(safe_path), true);
}

fn void test_tx_checkpoint_rollback_undo_reset()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	server::ServerHost host = { .evaluator = &ev };
	mcp::Server srv = server::new_mcp_server(&host);

	Object* r1 = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":50,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"a = box(1, 1, 1) | ground()","preview":false}}}`
	);
	defer r1.free();

	// Save checkpoint "v1" at 1 part.
	Object* cp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":51,"method":"tools/call","params":{"name":"tx","arguments":{"action":"checkpoint","tag":"v1"}}}`
	);
	defer cp.free();
	Object* cp_data = json::parse(mem, get_text_payload(cp))!!;
	defer cp_data.free();
	test::eq(cp_data.get_bool("ok")!!, true);
	test::eq(cp_data.get_string("action")!!, "checkpoint");
	test::eq(cp_data.get_int("part_count")!!, 1);

	// Mutate scene to 2 parts.
	Object* r2 = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":52,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"b = box(0.4, 0.4, 0.4) | on(a)","preview":false}}}`
	);
	defer r2.free();
	test::eq(ev.scene.parts.len(), 2);

	// Roll back to "v1" -> 1 part ("b" gone).
	Object* rb = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":53,"method":"tools/call","params":{"name":"tx","arguments":{"action":"rollback","tag":"v1"}}}`
	);
	defer rb.free();
	Object* rb_data = json::parse(mem, get_text_payload(rb))!!;
	defer rb_data.free();
	test::eq(rb_data.get_bool("ok")!!, true);
	test::eq(rb_data.get_string("action")!!, "rollback");
	test::eq(rb_data.get_int("part_count")!!, 1);
	test::@error(ev.scene.find_part("b"), mesh::PART_NOT_FOUND);

	// Undo the rollback -> 2 parts restored ("b" back).
	Object* u1 = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":54,"method":"tools/call","params":{"name":"tx","arguments":{"action":"undo"}}}`
	);
	defer u1.free();
	Object* u1_data = json::parse(mem, get_text_payload(u1))!!;
	defer u1_data.free();
	test::eq(u1_data.get_bool("ok")!!, true);
	test::eq(u1_data.get_string("action")!!, "undo");
	test::eq(u1_data.get_int("part_count")!!, 2);

	// Undo the second eval -> back to 1 part.
	Object* u2 = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":55,"method":"tools/call","params":{"name":"tx","arguments":{"action":"undo"}}}`
	);
	defer u2.free();
	Object* u2_data = json::parse(mem, get_text_payload(u2))!!;
	defer u2_data.free();
	test::eq(u2_data.get_int("part_count")!!, 1);

	// Reset clears the scene completely.
	Object* rst = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":56,"method":"tools/call","params":{"name":"tx","arguments":{"action":"reset"}}}`
	);
	defer rst.free();
	Object* rst_data = json::parse(mem, get_text_payload(rst))!!;
	defer rst_data.free();
	test::eq(rst_data.get_bool("ok")!!, true);
	test::eq(rst_data.get_string("action")!!, "reset");
	test::eq(rst_data.get_int("part_count")!!, 0);

	// Rollback to missing tag and undo on empty stack return JSON-RPC errors.
	Object* bad_rb = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":57,"method":"tools/call","params":{"name":"tx","arguments":{"action":"rollback","tag":"missing"}}}`
	);
	defer bad_rb.free();
	test::eq(bad_rb.has_key("error"), true);

	Object* bad_undo = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":58,"method":"tools/call","params":{"name":"tx","arguments":{"action":"undo"}}}`
	);
	defer bad_undo.free();
	test::eq(bad_undo.has_key("error"), true);
}

macro bool json_lint_has_pair(Object* lint_arr, String a, String b, String code)
{
	for (sz i = 0; i < lint_arr.get_len(); i++)
	{
		Object* item = lint_arr.get_at(i);
		if (item.get_string("code")!! != code) continue;
		String pa = item.get_string("part")!!;
		String pb = item.has_key("other_part") ? item.get_string("other_part")!! : "";
		if ((pa == a && pb == b) || (pa == b && pb == a)) return true;
	}
	return false;
}

fn void test_inspect_contacts_modes_and_summary()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	server::ServerHost host = { .evaluator = &ev };
	mcp::Server srv = server::new_mcp_server(&host);

	Object* build_resp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":70,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"_base = box(2.0, 1.0, 2.0) | ground()\n`
		`_roof = box(2.2, 0.5, 2.2) | on(_base)\n`
		`_chimney = box(0.3, 0.4, 0.3) | on(_roof) | move(-0.6, 0, 0)\n`
		`_frame = box(0.8, 0.8, 0.2) | ground() | move(0, 0, 1.2)\n`
		`_panel = box(0.6, 0.7, 0.2) | ground() | move(0, 0, 1.25)\n`
		`_door = group(frame=_frame, panel=_panel)\n`
		`cottage = group(base=_base, roof=_roof, chimney=_chimney, door=_door)\n`
		`_trunk = box(0.4, 1.1, 0.4) | ground() | move(1.8, 0, 0)\n`
		`_canopy = box(1.4, 0.8, 1.4) | on(_trunk) | move(1.6, 0, 0)\n`
		`tree = group(trunk=_trunk, canopy=_canopy)\n`
		`path_cobbles = box(1.0, 0.1, 1.0) | ground() | move(0, 0, 4)\n`
		`plaza_cobbles = box(1.0, 0.1, 1.4) | ground() | move(0.6, 0, 4)\n`
		`curb = box(0.4, 0.1, 0.4) | ground() | move(1.31, 0, 4)","preview":false}}}`
	);
	defer build_resp.free();
	Object* build_data = json::parse(mem, get_text_payload(build_resp))!!;
	defer build_data.free();
	test::eq(build_data.get_bool("ok")!!, true);

	// 1. `lint: true` (default `contacts: "all"`): emits full contacts_summary, all 7 contacts, and all 4 lint issues.
	Object* all_resp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":71,"method":"tools/call","params":{"name":"inspect","arguments":{"lint":true}}}`
	);
	defer all_resp.free();
	Object* all_data = json::parse(mem, get_text_payload(all_resp))!!;
	defer all_data.free();

	Object* all_sum = all_data.get("contacts_summary")!!;
	test::eq(all_sum.get_int("total")!!, 7);
	test::eq(all_sum.get_int("contact")!!, 3);
	test::eq(all_sum.get_int("intersecting")!!, 3);
	test::eq(all_sum.get_int("near_gap")!!, 1);
	test::eq(all_sum.get_int("intra_group")!!, 4);
	test::eq(all_sum.get_int("cross_group")!!, 3);
	test::eq(all_sum.get_int("cross_group_intersecting")!!, 2);
	test::eq(all_sum.get_int("cross_group_near_gap")!!, 1);
	test::eq(all_data.get("contacts")!!.get_len(), (sz)7);
	Object* all_lint = all_data.get("lint")!!;
	test::eq(all_lint.get_len(), (sz)5);
	test::eq(json_lint_has_pair(all_lint, "cottage/door/frame", "cottage/door/panel", "intersecting"), true);
	test::eq(json_lint_has_pair(all_lint, "cottage/roof", "tree/canopy", "intersecting"), true);
	test::eq(json_lint_has_pair(all_lint, "path_cobbles", "plaza_cobbles", "intersecting"), true);
	test::eq(json_lint_has_pair(all_lint, "path_cobbles", "plaza_cobbles", "z_fighting"), true);
	test::eq(json_lint_has_pair(all_lint, "plaza_cobbles", "curb", "near_gap"), true);

	// 2. `contacts: "cross-group"` without `lint`: auto-enables lint, keeps summary counts,
	//    and suppresses intra-group pairs in both `contacts` and `lint`.
	Object* cg_resp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":72,"method":"tools/call","params":{"name":"inspect","arguments":{"contacts":"cross-group"}}}`
	);
	defer cg_resp.free();
	Object* cg_data = json::parse(mem, get_text_payload(cg_resp))!!;
	defer cg_data.free();

	Object* cg_sum = cg_data.get("contacts_summary")!!;
	test::eq(cg_sum.get_int("total")!!, 7);
	test::eq(cg_sum.get_int("intra_group")!!, 4);
	test::eq(cg_sum.get_int("cross_group")!!, 3);
	test::eq(cg_sum.get_int("cross_group_intersecting")!!, 2);
	test::eq(cg_sum.get_int("cross_group_near_gap")!!, 1);

	Object* cg_contacts = cg_data.get("contacts")!!;
	test::eq(cg_contacts.get_len(), (sz)3);
	for (sz i = 0; i < cg_contacts.get_len(); i++)
	{
		Object* c = cg_contacts.get_at(i);
		test::eq(mesh::is_intra_group_pair(c.get_string("a")!!, c.get_string("b")!!), false);
	}
	Object* cg_lint = cg_data.get("lint")!!;
	test::eq(cg_lint.get_len(), (sz)4);
	test::eq(json_lint_has_pair(cg_lint, "cottage/door/frame", "cottage/door/panel", "intersecting"), false);
	test::eq(json_lint_has_pair(cg_lint, "cottage/roof", "tree/canopy", "intersecting"), true);
	test::eq(json_lint_has_pair(cg_lint, "path_cobbles", "plaza_cobbles", "intersecting"), true);
	test::eq(json_lint_has_pair(cg_lint, "path_cobbles", "plaza_cobbles", "z_fighting"), true);
	test::eq(json_lint_has_pair(cg_lint, "plaza_cobbles", "curb", "near_gap"), true);

	// 3. `contacts: "summary"` auto-enables lint, keeps `contacts_summary` & `lint`, and emits empty `contacts: []`.
	Object* sum_resp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":73,"method":"tools/call","params":{"name":"inspect","arguments":{"contacts":"summary"}}}`
	);
	defer sum_resp.free();
	Object* sum_data = json::parse(mem, get_text_payload(sum_resp))!!;
	defer sum_data.free();

	test::eq(sum_data.get("contacts_summary")!!.get_int("total")!!, 7);
	test::eq(sum_data.get("contacts")!!.get_len(), (sz)0);
	test::eq(sum_data.get("lint")!!.get_len(), (sz)5);

	// 4. Explicit `"lint": false` overrides auto-enable even when `contacts` is supplied.
	Object* nolint_resp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":74,"method":"tools/call","params":{"name":"inspect","arguments":{"contacts":"summary","lint":false}}}`
	);
	defer nolint_resp.free();
	Object* nolint_data = json::parse(mem, get_text_payload(nolint_resp))!!;
	defer nolint_data.free();
	test::eq(nolint_data.has_key("lint"), false);
	test::eq(nolint_data.has_key("contacts_summary"), false);
	test::eq(nolint_data.has_key("contacts"), false);

	// 5. Group-filtered inspect with `part: "cottage"` and `contacts: "cross-group"` filters both
	//    `contacts_summary` and `contacts` cleanly.
	Object* grp_resp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":75,"method":"tools/call","params":{"name":"inspect","arguments":{"part":"cottage","contacts":"cross-group"}}}`
	);
	defer grp_resp.free();
	Object* grp_data = json::parse(mem, get_text_payload(grp_resp))!!;
	defer grp_data.free();

	Object* grp_sum = grp_data.get("contacts_summary")!!;
	test::eq(grp_sum.get_int("total")!!, 4);
	test::eq(grp_sum.get_int("intra_group")!!, 3);
	test::eq(grp_sum.get_int("cross_group")!!, 1);
	test::eq(grp_sum.get_int("cross_group_intersecting")!!, 1);
	test::eq(grp_sum.get_int("cross_group_near_gap")!!, 0);
	test::eq(grp_data.get("contacts")!!.get_len(), (sz)1);
	test::eq(grp_data.get("lint")!!.get_len(), (sz)1);

	// 6. Invalid `contacts` mode returns a JSON-RPC error.
	Object* bad_resp = rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":76,"method":"tools/call","params":{"name":"inspect","arguments":{"contacts":"bogus"}}}`
	);
	defer bad_resp.free();
	test::eq(bad_resp.has_key("error"), true);

	// 7. Direct `format_inspect_json` helper accepts optional `ContactsMode`.
	String direct_sum = server::format_inspect_json(&ev.scene, "", true, mem, &ev.tex_programs, mesh::ContactsMode.SUMMARY);
	defer alloc::free(mem, direct_sum);
	Object* direct_obj = json::parse(mem, direct_sum)!!;
	defer direct_obj.free();
	test::eq(direct_obj.get("contacts_summary")!!.get_int("total")!!, 7);
	test::eq(direct_obj.get("contacts")!!.get_len(), (sz)0);
}
