module kiln_phase3_test @test;

import std::collections::object;
import std::core::mem::allocators;
import std::core::test;
import std::encoding::base64;
import std::encoding::json;
import std::io::file;
import std::io::path;
import std::math;
import gltf;
import image;
import image::png;
import mcp;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::preview;
import kiln::server;
import kiln::tex;

macro Object* p3_rpc_call(mcp::Server* srv, String req)
{
	String resp = srv.handle_message(req);
	defer alloc::free(mem, resp);
	assert(resp.len > 0, "Expected non-empty JSON-RPC response");
	return json::parse(mem, resp)!!;
}

macro String p3_get_text_payload(Object* rpc_resp)
{
	Object* result = rpc_resp.get("result")!!;
	Object* content = result.get("content")!!;
	Object* first = content.get_at(0);
	test::eq(first.get_string("type")!!, "text");
	return first.get_string("text")!!;
}

macro void p3_assert_valid_png(char[] bytes, uint expect_w, uint expect_h)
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

// 1. Full `.kiln` Sci-Fi Crate vertical slice:
//    Tex-Pipe compilation with hex/tuple/scalar bindings -> bake_scene with cache -> baked .glb round-trip.
fn void test_scifi_crate_end_to_end_bake_and_glb()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`# Phase 3 Sci-Fi Crate with procedural PBR Tex-Pipe materials
olive = "#434f3a"
stripe_col = (0.88, 0.38, 0.12)
wear_gain = 0.85

material crate_paint = pbr(color=olive, rough=0.46, metal=0.18, seed=7)
  | panel_lines(scale=3.0, width=0.035, depth=0.20)
  | stripe(axis=by, pos=0.68, width=0.14, color=stripe_col, rough=0.30, metal=0.08, bump=0.05)
  | layer(color="#bcc4cc", rough=0.20, metal=0.95, bump=-0.06, mask=edge_wear * wear_gain)
  | layer(color="#151412", rough=0.92, mask=cavity)
  | emissive(color="#00e5ff", strength=2.6, mask=smoothstep(0.82, 0.92, by) * (1.0 - step(0.24, abs(bx - 0.5))))

material trim_steel = preset("brushed_steel", grime=0.35, scratches=0.5)
material led_strip = pbr(color="#00e5ff", rough=0.15, metal=0.0)
  | emissive("#00e5ff", strength=3.0)

crate = box(1.0, 0.65, 0.8)
  | bevel(all, 0.04, segs=2)
  | inset(top, 0.06, depth=-0.025)
  | ground()
  | mat(crate_paint)

handles = box(0.04, 0.10, 0.22)
  | bevel(all, 0.008)
  | move(0.51, 0.36, 0)
  | mirror(x)
  | mat(trim_steel)

beacon = box(0.16, 0.04, 0.04)
  | on(crate)
  | mat(led_strip)
`;

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), (sz)0);
	test::eq(ev.scene.parts.len(), (sz)3);

	MatId crate_mat_id = ev.scene.find_material("crate_paint")!!;
	MatId steel_mat_id = ev.scene.find_material("trim_steel")!!;
	MatId led_mat_id = ev.scene.find_material("led_strip")!!;

	test::eq(ev.tex_programs.has_key(crate_mat_id), true);
	test::eq(ev.tex_programs.has_key(steel_mat_id), true);
	test::eq(ev.tex_programs.has_key(led_mat_id), true);
	test::eq(ev.tex_programs.get_ref(crate_mat_id)!!.is_procedural, true);
	test::eq(ev.tex_programs.get_ref(steel_mat_id)!!.is_procedural, true);
	test::eq(ev.tex_programs.get_ref(led_mat_id)!!.is_procedural, true);

	// Representative unbaked factors must preserve the base olive look & LED emission.
	MaterialDef crate_def = ev.scene.material_of(crate_mat_id);
	test::gt(crate_def.base_color.y, crate_def.base_color.z);
	MaterialDef led_def = ev.scene.material_of(led_mat_id);
	test::eq_approx(led_def.emissive_strength, 3.0, delta: 1e-4);

	// Bake full scene at 64x64 with 8 AO samples and verify cache reuse on second bake.
	tex::SceneBakeOptions bake_opts = {
		.bake = { .res = 64, .ao_samples = 8 },
	};
	tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, bake_opts, &ev.bake_cache, mem)!!;
	defer baked.free();
	test::eq(baked.parts.len(), (sz)3);
	test::eq(ev.bake_cache.misses, (sz)3);
	test::eq(ev.bake_cache.hits, (sz)0);

	tex::BakedScene baked_cached = tex::bake_scene(&ev.scene, &ev.tex_programs, bake_opts, &ev.bake_cache, mem)!!;
	defer baked_cached.free();
	test::eq(ev.bake_cache.hits, (sz)3);

	// Export baked .glb and verify all PBR texture slots, shared ORM, TEXCOORD_0, and TANGENT.
	String glb_path = "/tmp/kiln_phase3_scifi_crate.glb";
	defer (void)file::delete(glb_path);

	GlbExportStats stats = glb::export_glb(&ev.scene, glb_path, { .baked = &baked })!!;
	test::eq(stats.nodes, (sz)3);
	test::eq(stats.meshes, (sz)3);
	test::eq(stats.materials, (sz)3);
	test::gt(stats.bytes, (sz)0);

	GltfStream stream = gltf::open(glb_path)!!;
	defer stream.close();
	stream.load_all_buffers()!!;
	stream.load_all_images()!!;

	test::eq(stream.gltf.meshes.len(), (sz)3);
	test::eq(stream.gltf.materials.len(), (sz)3);

	foreach (&m : stream.gltf.meshes)
	{
		test::gt(m.primitives.len(), (sz)0);
		foreach (&prim : m.primitives)
		{
			gltf::Accessor pos_acc = stream.gltf.accessors[prim.attributes["POSITION"]!!];
			gltf::Accessor uv_acc = stream.gltf.accessors[prim.attributes["TEXCOORD_0"]!!];
			gltf::Accessor tan_acc = stream.gltf.accessors[prim.attributes["TANGENT"]!!];
			test::eq(uv_acc.count, pos_acc.count);
			test::eq(uv_acc.type, gltf::AccessorType.VEC2);
			test::eq(tan_acc.count, pos_acc.count);
			test::eq(tan_acc.type, gltf::AccessorType.VEC4);
			test::eq(tan_acc.data_type, gltf::DataType.FLOAT);
		}
	}

	// Verify crate (index 0) and beacon (index 2) have emissiveTexture, and all 3 share ORM.
	sz emissive_mats = 0;
	foreach (&gm : stream.gltf.materials)
	{
		test::ge(gm.baseColorTexture.source, 0);
		test::ge(gm.normalTexture.source, 0);
		test::ge(gm.occlusionTexture.source, 0);
		test::ge(gm.metallicRoughnessTexture.source, 0);
		test::eq(gm.occlusionTexture.source, gm.metallicRoughnessTexture.source);
		if (gm.emissiveTexture.source >= 0) emissive_mats++;
	}
	test::eq(emissive_mats, (sz)2);
}

// 2. Inline procedural materials in `| mat(...)` and per-face procedural materials + error propagation.
fn void test_inline_and_per_face_procedural_materials()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`base_brick = "#7c3f2c"
def tiled_block(tint) =
  box(0.8, 0.8, 0.8)
  | mat(pbr(color=tint, rough=0.4) | panel_lines(scale=4))

copper_hex = box(1.0, 1.0, 1.0)
  | ground()
  | mat(preset("weathered_copper") | hex(scale=12, gap=0.08))

brick_pillar = box(1.0, 1.4, 1.0)
  | move(2.0, 0.7, 0.0)
  | mat(preset("concrete"))
  | mat(pbr(color=base_brick, rough=0.82) | bricks(scale=6, mortar=0.08), faces=sides)

macro_tile = tiled_block("#3a5a78") | move(-2.0, 0.4, 0.0)
`;

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);
	test::eq(ev.scene.parts.len(), (sz)3);

	ScenePart* hex_p = ev.scene.find_part("copper_hex")!!;
	MatId hex_mid = hex_p.mesh.faces[0].material;
	test::ne((uint)hex_mid, 0u);
	test::eq(ev.tex_programs.has_key(hex_mid), true);
	test::eq(ev.tex_programs.get_ref(hex_mid)!!.is_procedural, true);

	// Verify per-face procedural assignment created two distinct procedural MatIds on brick_pillar.
	ScenePart* pillar = ev.scene.find_part("brick_pillar")!!;
	MatId top_mid = 0;
	MatId side_mid = 0;
	bool saw_top = false;
	bool saw_side = false;
	for (sz fi = 0; fi < pillar.mesh.faces.len(); fi++)
	{
		Vec3d n = pillar.mesh.face_normal(fi);
		MatId fid = pillar.mesh.faces[fi].material;
		if (n.y > 0.7)
		{
			top_mid = fid;
			saw_top = true;
		}
		else if (math::abs(n.y) < 0.3)
		{
			side_mid = fid;
			saw_side = true;
		}
	}
	test::eq(saw_top, true);
	test::eq(saw_side, true);
	test::ne((uint)top_mid, (uint)side_mid);
	test::eq(ev.tex_programs.has_key(top_mid), true);
	test::eq(ev.tex_programs.has_key(side_mid), true);

	// Verify macro-scoped color variable compiled inside inline procedural mat().
	ScenePart* tile = ev.scene.find_part("macro_tile")!!;
	MatId tile_mid = tile.mesh.faces[0].material;
	test::eq(ev.tex_programs.has_key(tile_mid), true);

	// Bake all 3 parts and verify multi-material brick_pillar synthesized 2 distinct texture sets.
	tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
		.bake = { .res = 64, .disable_ao = true },
	}, &ev.bake_cache, mem)!!;
	defer baked.free();
	test::eq(baked.find_part("brick_pillar")!!.textures.len(), (sz)2);

	// Invalid Tex-Pipe arguments must report the compiler diagnostic cleanly and roll back.
	EvalResult bad = ev.eval(`bad_part = box(1) | mat(pbr(color="#888") | layer(mask=missing_var + 1))`);
	defer bad.free();
	test::eq(bad.ok, false);
	test::eq(bad.error.contains("missing_var"), true);
	test::@error(ev.scene.find_part("bad_part"), mesh::PART_NOT_FOUND);
}

// 3. UV operators in `.kiln`: `unwrap`, `uv_project`, and multi-part `atlas()` with disjoint UV charts.
fn void test_uv_ops_unwrap_project_and_atlas()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`u_box = box(1.0, 1.0, 1.0) | unwrap(angle=45, margin=0.01)
u_direct = unwrap(box(0.5, 0.5, 0.5), 45, 0.02)
p_box = box(1.0, 1.0, 1.0) | uv_project("box", scale=2.0)
p_planar = box(1.0, 1.0, 1.0) | uv_project(planar, scale=1.5, axis=z)
p_cyl = cyl(0.4, 1.0, segs=16) | uv_project("cylindrical", scale=1.0, axis=y)
`;
	EvalResult r1 = ev.eval(script);
	defer r1.free();
	assert(r1.ok, "%s", r1.error);

	// Check unwrapped meshes have valid [0, 1]^2 UVs.
	PolyMesh* u_mesh = &ev.scene.find_part("u_box")!!.mesh;
	test::eq(u_mesh.uvs.len(), u_mesh.face_verts.len());
	test::gt(u_mesh.uvs.len(), (sz)0);
	foreach (uv : u_mesh.uvs)
	{
		test::ge(uv.x, 0.0f);
		test::le(uv.x, 1.0f);
		test::ge(uv.y, 0.0f);
		test::le(uv.y, 1.0f);
	}

	PolyMesh* ud_mesh = &ev.scene.find_part("u_direct")!!.mesh;
	test::eq(ud_mesh.uvs.len(), ud_mesh.face_verts.len());

	// Check box projection with scale=2.0 on unit box spans [-1, 1].
	PolyMesh* pb_mesh = &ev.scene.find_part("p_box")!!.mesh;
	test::eq(pb_mesh.uvs.len(), pb_mesh.face_verts.len());
	float min_u = float::max;
	float max_u = -float::max;
	foreach (uv : pb_mesh.uvs)
	{
		if (uv.x < min_u) min_u = uv.x;
		if (uv.x > max_u) max_u = uv.x;
	}
	test::eq_approx((double)(max_u - min_u), 2.0, delta: 1e-4);

	test::eq(ev.scene.find_part("p_planar")!!.mesh.uvs.len(), ev.scene.find_part("p_planar")!!.mesh.face_verts.len());
	test::eq(ev.scene.find_part("p_cyl")!!.mesh.uvs.len(), ev.scene.find_part("p_cyl")!!.mesh.face_verts.len());

	// Test `atlas()` packing two fresh parts into one shared non-overlapping [0, 1]^2 atlas.
	ev.reset();
	EvalResult r2 = ev.eval(
`part_a = box(1.0, 1.0, 1.0) | ground()
part_b = box(0.6, 0.6, 0.6) | move(1.5, 0.3, 0.0)
atlas()
`);
	defer r2.free();
	assert(r2.ok, "%s", r2.error);

	PolyMesh* ma = &ev.scene.find_part("part_a")!!.mesh;
	PolyMesh* mb = &ev.scene.find_part("part_b")!!.mesh;
	test::eq(ma.uvs.len(), ma.face_verts.len());
	test::eq(mb.uvs.len(), mb.face_verts.len());
	test::gt(ma.uvs.len(), (sz)0);
	test::gt(mb.uvs.len(), (sz)0);

	foreach (uv : ma.uvs)
	{
		test::ge(uv.x, 0.0f); test::le(uv.x, 1.0f);
		test::ge(uv.y, 0.0f); test::le(uv.y, 1.0f);
	}
	foreach (uv : mb.uvs)
	{
		test::ge(uv.x, 0.0f); test::le(uv.x, 1.0f);
		test::ge(uv.y, 0.0f); test::le(uv.y, 1.0f);
	}

	// Every face UV chart of part_a must be strictly disjoint from every face UV chart of part_b.
	for (sz fa = 0; fa < ma.faces.len(); fa++)
	{
		Face f1 = ma.faces[fa];
		float a_u0 = float::max; float a_u1 = -float::max;
		float a_v0 = float::max; float a_v1 = -float::max;
		for (sz k = 0; k < f1.count; k++)
		{
			Vec2f uv = ma.uvs[f1.start + k];
			if (uv.x < a_u0) a_u0 = uv.x;
			if (uv.x > a_u1) a_u1 = uv.x;
			if (uv.y < a_v0) a_v0 = uv.y;
			if (uv.y > a_v1) a_v1 = uv.y;
		}
		for (sz fb = 0; fb < mb.faces.len(); fb++)
		{
			Face f2 = mb.faces[fb];
			float b_u0 = float::max; float b_u1 = -float::max;
			float b_v0 = float::max; float b_v1 = -float::max;
			for (sz k = 0; k < f2.count; k++)
			{
				Vec2f uv = mb.uvs[f2.start + k];
				if (uv.x < b_u0) b_u0 = uv.x;
				if (uv.x > b_u1) b_u1 = uv.x;
				if (uv.y < b_v0) b_v0 = uv.y;
				if (uv.y > b_v1) b_v1 = uv.y;
			}
			bool overlap_u = (a_u0 < b_u1 - 1e-5f) && (b_u0 < a_u1 - 1e-5f);
			bool overlap_v = (a_v0 < b_v1 - 1e-5f) && (b_v0 < a_v1 - 1e-5f);
			assert(!(overlap_u && overlap_v), "Shared atlas charts from part_a and part_b overlapped");
		}
	}

	// Test explicit part-identifier list and string list forms of `atlas(...)`.
	EvalResult r3 = ev.eval(`part_c = box(0.4) | move(-2, 0.2, 0); atlas([part_a, part_c], angle=45, margin=0.02)`);
	defer r3.free();
	assert(r3.ok, "%s", r3.error);
	test::eq(ev.scene.find_part("part_c")!!.mesh.uvs.len(), ev.scene.find_part("part_c")!!.mesh.face_verts.len());

	EvalResult r4 = ev.eval(`atlas(parts=["part_a", "part_b"], margin=0.015)`);
	defer r4.free();
	assert(r4.ok, "%s", r4.error);
}

// 4. Transactional rollback of `tex_programs` on script error, checkpoint, rollback, undo, and reset.
fn void test_tex_programs_rollback_checkpoint_and_undo()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r1 = ev.eval(
`material base_steel = preset("rusted_steel", rust=0.6)
body = box(1.0) | ground() | mat(base_steel)
`);
	defer r1.free();
	assert(r1.ok, "%s", r1.error);

	MatId steel_id = ev.scene.find_material("base_steel")!!;
	test::eq(ev.tex_programs.has_key(steel_id), true);
	sz layers_before = ev.tex_programs.get_ref(steel_id)!!.layers.len();
	test::eq(layers_before, (sz)1);

	// Script error after defining a new procedural material & mutating base_steel must roll back `tex_programs`.
	EvalResult r_fail = ev.eval(
`material base_steel = pbr("#ff0000") | hex(scale=8) | stripe(axis=by, pos=0.5, width=0.2)
material rogue_tex = preset("weathered_copper") | panel_lines(scale=4)
boom = 1 / 0
`);
	defer r_fail.free();
	test::eq(r_fail.ok, false);
	test::@error(ev.scene.find_material("rogue_tex"), mesh::MATERIAL_NOT_FOUND);
	test::eq(ev.tex_programs.len(), (sz)1);
	test::eq(ev.tex_programs.get_ref(steel_id)!!.layers.len(), (sz)1);

	// Checkpoint before adding a second procedural material.
	ev.checkpoint("v1")!!;

	EvalResult r2 = ev.eval(
`material extra_copper = preset("weathered_copper") | hex(scale=10)
lid = box(0.8, 0.2, 0.8) | on(body) | mat(extra_copper)
`);
	defer r2.free();
	assert(r2.ok, "%s", r2.error);
	MatId copper_id = ev.scene.find_material("extra_copper")!!;
	test::eq(ev.tex_programs.has_key(copper_id), true);
	test::eq(ev.tex_programs.len(), (sz)2);

	// Rollback to v1 removes `extra_copper` from both scene and `tex_programs`.
	ev.rollback("v1")!!;
	test::@error(ev.scene.find_material("extra_copper"), mesh::MATERIAL_NOT_FOUND);
	test::eq(ev.tex_programs.has_key(copper_id), false);
	test::eq(ev.tex_programs.len(), (sz)1);
	test::eq(ev.tex_programs.has_key(steel_id), true);

	// Undo the rollback restores `extra_copper` and its `TexProgram`.
	ev.undo()!!;
	test::eq(ev.tex_programs.has_key(copper_id), true);
	test::eq(ev.tex_programs.len(), (sz)2);

	// Undo r2 brings `tex_programs` back to 1.
	ev.undo()!!;
	test::eq(ev.tex_programs.len(), (sz)1);

	// Bake into cache, then reset and verify both `tex_programs` and `bake_cache` are cleared.
	tex::BakedScene tmp_b = tex::bake_scene(&ev.scene, &ev.tex_programs, {
		.bake = { .res = 32, .disable_ao = true },
	}, &ev.bake_cache, mem)!!;
	tmp_b.free();
	test::gt(ev.bake_cache.geom_maps.len(), (sz)0);

	ev.reset();
	test::eq(ev.tex_programs.len(), (sz)0);
	test::eq(ev.bake_cache.geom_maps.len(), (sz)0);
}

// 5. MCP Phase 3 tools: eval(bake_res, channel), export(bake_res, maps_dir), inspect(has_uvs, procedural, topics).
fn void test_mcp_phase3_bake_channels_maps_and_inspect()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	server::ServerHost host = { .evaluator = &ev };
	mcp::Server srv = server::new_mcp_server(&host);

	// 1. Baked shaded preview via MCP `eval`.
	Object* r_shaded = p3_rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":101,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"material hull = pbr(color=\"#434f3a\", rough=0.45, metal=0.2) | panel_lines(scale=3) | layer(color=\"#c0c6cc\", rough=0.2, metal=0.95, mask=edge_wear)\ncrate = box(1.0, 0.7, 0.8) | bevel(all, 0.04) | ground() | mat(hull)",`
		`"preview":true,"view":"iso","width":96,"height":96,"bake_res":64,"ao_samples":8,"channel":"shaded"}}}`
	);
	defer r_shaded.free();

	Object* content_s = r_shaded.get("result")!!.get("content")!!;
	test::eq(content_s.get_len(), (sz)2);
	Object* report_s = json::parse(mem, content_s.get_at(0).get_string("text")!!)!!;
	defer report_s.free();
	test::eq(report_s.get_bool("ok")!!, true);
	test::eq(report_s.get_int("baked_res")!!, 64);

	char[] png_shaded = base64::decode(mem, content_s.get_at(1).get_string("data")!!)!!;
	defer alloc::free(mem, png_shaded);
	p3_assert_valid_png(png_shaded, 96u, 96u);

	// 2. Normal debug channel via MCP `eval` (tests auto-bake when channel != "shaded" and bake_res omitted!).
	Object* r_norm = p3_rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":102,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"crate = crate","preview":true,"view":"iso","width":96,"height":96,"ao_samples":4,"channel":"normal"}}}`
	);
	defer r_norm.free();

	Object* content_n = r_norm.get("result")!!.get("content")!!;
	test::eq(content_n.get_len(), (sz)2);
	Object* report_n = json::parse(mem, content_n.get_at(0).get_string("text")!!)!!;
	defer report_n.free();
	test::eq(report_n.get_bool("ok")!!, true);
	test::eq(report_n.get_int("baked_res")!!, 256);

	char[] png_norm = base64::decode(mem, content_n.get_at(1).get_string("data")!!)!!;
	defer alloc::free(mem, png_norm);
	p3_assert_valid_png(png_norm, 96u, 96u);
	assert(!mem::equals(png_shaded, png_norm), "Normal channel preview must differ from shaded preview");

	// 3. Inspect JSON reports `has_uvs` per part and `procedural` per material.
	Object* r_insp1 = p3_rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":103,"method":"tools/call","params":{"name":"inspect","arguments":{}}}`
	);
	defer r_insp1.free();
	Object* insp1 = json::parse(mem, p3_get_text_payload(r_insp1))!!;
	defer insp1.free();
	test::eq(insp1.get("parts")!!.get_at(0).get_bool("has_uvs")!!, true);
	// Material 0 is "default" (procedural=false), material 1 is "hull" (procedural=true).
	Object* mats1 = insp1.get("materials")!!;
	test::eq(mats1.get_at(0).get_bool("procedural")!!, false);
	test::eq(mats1.get_at(1).get_string("name")!!, "hull");
	test::eq(mats1.get_at(1).get_bool("procedural")!!, true);

	// Unwrap crate and verify `has_uvs` remains true with packed [0, 1]^2 UVs.
	Object* r_uv = p3_rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":104,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"crate = crate | unwrap(angle=45, margin=0.01)","preview":false}}}`
	);
	defer r_uv.free();
	Object* r_insp2 = p3_rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":105,"method":"tools/call","params":{"name":"inspect","arguments":{"part":"crate"}}}`
	);
	defer r_insp2.free();
	Object* insp2 = json::parse(mem, p3_get_text_payload(r_insp2))!!;
	defer insp2.free();
	test::eq(insp2.get("parts")!!.get_at(0).get_bool("has_uvs")!!, true);

	PolyMesh* crate_uv = &ev.scene.find_part("crate")!!.mesh;
	test::eq(crate_uv.uvs_auto, false);
	test::eq(crate_uv.uvs.len(), crate_uv.face_verts.len());
	foreach (uv : crate_uv.uvs)
	{
		test::ge(uv.x, -1e-5f);
		test::le(uv.x, 1.0f + 1e-5f);
		test::ge(uv.y, -1e-5f);
		test::le(uv.y, 1.0f + 1e-5f);
	}

	// 4. Baked MCP `export` with `maps_dir` and `preview_path` (cleaned up on defer!).
	String glb_path = "/tmp/kiln_phase3_mcp_export.glb";
	String prev_path = "/tmp/kiln_phase3_mcp_preview.png";
	String maps_dir = "/tmp/kiln_phase3_mcp_maps";
	defer
	{
		(void)file::delete(glb_path);
		(void)file::delete(prev_path);
		(void)file::delete("/tmp/kiln_phase3_mcp_maps/albedo.png");
		(void)file::delete("/tmp/kiln_phase3_mcp_maps/orm.png");
		(void)file::delete("/tmp/kiln_phase3_mcp_maps/normal.png");
		(void)file::delete("/tmp/kiln_phase3_mcp_maps/emissive.png");
		(void)path::rmdir(maps_dir);
	};

	Object* r_exp = p3_rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":106,"method":"tools/call","params":{"name":"export","arguments":{`
		`"path":"/tmp/kiln_phase3_mcp_export.glb","bake_res":64,"ao_samples":8,`
		`"maps_dir":"/tmp/kiln_phase3_mcp_maps","preview_path":"/tmp/kiln_phase3_mcp_preview.png","view":"iso","channel":"albedo"}}}`
	);
	defer r_exp.free();

	Object* exp_data = json::parse(mem, p3_get_text_payload(r_exp))!!;
	defer exp_data.free();
	test::eq(exp_data.get_bool("ok")!!, true);
	test::eq(exp_data.get_int("baked_res")!!, 64);
	test::eq(exp_data.get_string("maps_dir")!!, maps_dir);

	assert(file::exists(glb_path), "Exported baked .glb missing");
	assert(file::exists("/tmp/kiln_phase3_mcp_maps/albedo.png"), "albedo.png missing");
	assert(file::exists("/tmp/kiln_phase3_mcp_maps/orm.png"), "orm.png missing");
	assert(file::exists("/tmp/kiln_phase3_mcp_maps/normal.png"), "normal.png missing");
	assert(file::exists(prev_path), "preview PNG missing");

	char[] prev_bytes = file::load(mem, prev_path)!!;
	defer alloc::free(mem, prev_bytes);
	p3_assert_valid_png(prev_bytes, 0u, 0u);

	GltfStream stream = gltf::open(glb_path)!!;
	defer stream.close();
	stream.load_all_buffers()!!;
	test::eq(stream.gltf.materials.len(), (sz)1);
	gltf::Material gmat = stream.gltf.materials[0];
	test::ge(gmat.baseColorTexture.source, 0);
	test::ge(gmat.normalTexture.source, 0);
	test::ge(gmat.occlusionTexture.source, 0);
	test::eq(gmat.occlusionTexture.source, gmat.metallicRoughnessTexture.source);

	// 5. Inspect progressive spec topics: `presets`, `uv`, and expanded `materials`.
	Object* r_tp_presets = p3_rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":107,"method":"tools/call","params":{"name":"inspect","arguments":{"topic":"presets"}}}`
	);
	defer r_tp_presets.free();
	String presets_doc = p3_get_text_payload(r_tp_presets);
	for (int i = 0; i < tex::PresetKind::len; i++)
	{
		String pid = tex::PresetKind::from_ordinal(i).id();
		assert(presets_doc.contains(pid), "presets topic missing '%s'", pid);
	}

	Object* r_tp_uv = p3_rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":108,"method":"tools/call","params":{"name":"inspect","arguments":{"topic":"uv"}}}`
	);
	defer r_tp_uv.free();
	String uv_doc = p3_get_text_payload(r_tp_uv);
	test::eq(uv_doc.contains("unwrap("), true);
	test::eq(uv_doc.contains("uv_project("), true);
	test::eq(uv_doc.contains("atlas("), true);
	test::eq(uv_doc.contains("bake_res"), true);
	test::eq(uv_doc.contains("channel"), true);

	Object* r_tp_mats = p3_rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":109,"method":"tools/call","params":{"name":"inspect","arguments":{"topic":"materials"}}}`
	);
	defer r_tp_mats.free();
	String mats_doc = p3_get_text_payload(r_tp_mats);
	test::eq(mats_doc.contains("panel_lines"), true);
	test::eq(mats_doc.contains("edge_wear"), true);
	test::eq(mats_doc.contains("worley_edge"), true);

	// 6. Verify `root_dir` sandbox also protects `maps_dir` on eval & export.
	server::ServerHost jailed = { .evaluator = &ev, .root_dir = "/tmp" };
	mcp::Server jailed_srv = server::new_mcp_server(&jailed);
	Object* bad_maps = p3_rpc_call(
		&jailed_srv,
		`{"jsonrpc":"2.0","id":110,"method":"tools/call","params":{"name":"export","arguments":{`
		`"path":"kiln_p3_ok.glb","bake_res":32,"maps_dir":"../escape_maps"}}}`
	);
	defer bad_maps.free();
	test::eq(bad_maps.has_key("error"), true);
}

// 6. Full Phase 3 vertical slice leak verification under TrackingAllocator.
fn void test_phase3_tracking_allocator_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		EvalResult r1 = ev.eval(
`tint = "#4c5c42"
material hull = pbr(color=tint, rough=0.45, metal=0.2)
  | panel_lines(scale=3)
  | stripe(axis=by, pos=0.6, width=0.12, color="#e06020")
  | layer(color="#cccccc", rough=0.2, metal=0.95, mask=edge_wear)
  | emissive(color="#00e5ff", strength=2.0, mask=step(0.88, by))

a = box(1.0, 0.6, 0.8) | bevel(all, 0.04) | ground() | mat(hull) | unwrap(angle=45, margin=0.01)
b = box(0.4, 0.4, 0.4) | on(a) | mat(preset("weathered_copper") | hex(scale=12)) | uv_project("box", scale=2.0)
atlas([a, b], angle=45, margin=0.01)
`);
		assert(r1.ok, "%s", r1.error);
		r1.free();

		ev.checkpoint("baked_v1")!!;

		tex::BakedScene b1 = tex::bake_scene(&ev.scene, &ev.tex_programs, {
			.bake = { .res = 32, .ao_samples = 4 },
		}, &ev.bake_cache, &tracker)!!;
		b1.free();

		// Trigger cached hit as well.
		tex::BakedScene b2 = tex::bake_scene(&ev.scene, &ev.tex_programs, {
			.bake = { .res = 32, .ao_samples = 4 },
		}, &ev.bake_cache, &tracker)!!;
		b2.free();

		// Error rollback must release partial TexPrograms cleanly.
		EvalResult r_bad = ev.eval(
`material temp_m = preset("rusted_steel") | bricks(scale=5)
fail_m = box(1) | mat(pbr("#888") | layer(mask=no_such_var))
`);
		test::eq(r_bad.ok, false);
		r_bad.free();

		// Mutate, rollback, undo, and reset.
		EvalResult r2 = ev.eval(`material extra = preset("oak_wood"); c = sphere(0.2, segs=12, rings=8) | mat(extra)`);
		test::eq(r2.ok, true);
		r2.free();

		ev.rollback("baked_v1")!!;
		ev.undo()!!;
		ev.reset();

		EvalResult r3 = ev.eval(`p = box(0.5) | mat(preset("brushed_steel")) | unwrap()`);
		test::eq(r3.ok, true);
		r3.free();
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
