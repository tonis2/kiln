module kiln::atlas_bake_test @test;

import std::collections::object;
import std::core::test;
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

fn void test_single_part_multi_material_atlas_extensions_and_lods()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"material enamel {\n"
		"  g = fbm(8.0, 3, seed=11) | blur(radius=2)\n"
		"  ao_h = height_ao(g * 0.4, radius=3, strength=0.6)\n"
		"  pbr(color=\"#1a6b48\", rough=clamp(0.28 + g * 0.12, 0.15, 0.5), metal=0.0, height=g * 0.03 * ao_h)\n"
		"    | clearcoat(factor=0.85, rough=0.08)\n"
		"}\n"
		"material brass = pbr(color=\"#d4a84f\", rough=0.22, metal=1.0, height=fbm(12.0, 3, seed=22) * 0.02)\n"
		"  | anisotropy(strength=0.75, rotation=0.4)\n"
		"material glass = pbr(color=\"#f0c070\", rough=0.08, metal=0.0)\n"
		"  | transmission(factor=0.85, ior=1.52, thickness=0.025, attenuation_color=\"#a05010\", attenuation_dist=0.06, dispersion=0.03)\n"
		"  | emissive(color=\"#ffaa40\", strength=2.2)\n"
		"material flat_red = pbr(color=\"#cc2222\", rough=0.70, metal=0.0)\n"
		"prop = merge([\n"
		"  box(0.4, 0.4, 0.4) | move(-0.3, 0.2, 0.0) | mat(enamel),\n"
		"  cyl(r=0.18, h=0.4, segs=16) | move(0.3, 0.2, 0.0) | mat(brass),\n"
		"  sphere(r=0.16, segs=16, rings=10) | move(0.0, 0.56, 0.0) | mat(glass),\n"
		"  box(0.2, 0.2, 0.2) | move(0.0, 0.1, 0.35) | mat(flat_red),\n"
		"])\n";

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "Script eval failed: %s", res.error);

	BakedScene baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{
			.bake = { .res = 128, .ao_samples = 8 },
			.single_atlas = true,
			.lods = 3,
		},
		null,
		mem
	)!!;
	defer baked.free();

	test::eq(baked.single_atlas, true);
	test::eq(baked.has_shared_atlas, false);
	test::eq(baked.parts.len(), (sz)1);

	BakedPart* bp = baked.parts.get_ref(0);
	test::eq(bp.single_atlas, true);
	test::eq(bp.mat_ids.len(), (sz)1);
	test::eq(bp.textures.len(), (sz)1);
	test::eq(bp.lods.len(), (sz)2);

	// All LOD0 and LOD1..2 triangles must point to the single canonical atlas MatId.
	MatId atlas_mid = bp.mat_ids[0];
	foreach (tm : bp.tri.tri_materials) test::eq(tm, atlas_mid);
	foreach (&lod : bp.lods)
	{
		foreach (tm : lod.tri_materials) test::eq(tm, atlas_mid);
	}

	// Verify the single atlas contains distinct material regions (metallic, dielectric, clearcoat,
	// anisotropy, transmission, emissive) and zero inverted normal texels.
	BakedPbrTextures* btex = bp.textures.get_ref(0);
	test::eq(btex.width, 128u);
	test::eq(btex.height, 128u);
	test::eq(btex.has_clearcoat, true);
	test::eq(btex.has_clearcoat_texture, true);
	test::eq(btex.has_anisotropy, true);
	test::eq(btex.has_anisotropy_texture, true);
	test::eq(btex.has_transmission, true);
	test::eq(btex.has_transmission_texture, true);
	test::eq(btex.has_volume, true);
	test::eq(btex.has_emissive, true);
	test::gt(btex.emissive_strength, 1.5f);

	sz count = (sz)btex.width * (sz)btex.height;
	sz high_metal = 0;
	sz low_metal = 0;
	sz high_cc = 0;
	sz low_cc = 0;
	sz high_trans = 0;
	sz low_trans = 0;
	sz inverted_normals = 0;
	for (sz i = 0; i < count; i++)
	{
		uint m = (uint)btex.orm_rgb[i * 3 + 2];
		if (m >= 220) high_metal++;
		if (m <= 20) low_metal++;
		uint cc = (uint)btex.clearcoat_rgb[i * 3 + 0];
		if (cc >= 180) high_cc++;
		if (cc <= 10) low_cc++;
		uint tr = (uint)btex.transmission_volume_rgb[i * 3 + 0];
		if (tr >= 180) high_trans++;
		if (tr <= 10) low_trans++;
		if ((uint)btex.normal_rgb[i * 3 + 2] < 128u) inverted_normals++;
	}
	test::gt(high_metal, (sz)100);
	test::gt(low_metal, (sz)100);
	test::gt(high_cc, (sz)100);
	test::gt(low_cc, (sz)100);
	test::gt(high_trans, (sz)50);
	test::gt(low_trans, (sz)100);
	test::eq(inverted_normals, (sz)0);

	// Export quantized GLB with 3 LODs: must emit exactly 1 glTF material shared by all 3 LODs.
	String out_glb = "/tmp/kiln_atlas_single_part_test.glb";
	defer (void)file::delete(out_glb);
	GlbExportStats st = glb::export_glb(
		&ev.scene,
		out_glb,
		{ .baked = &baked, .quantize = true, .lods = 3 }
	)!!;
	test::eq(st.materials, (sz)1);
	test::eq(st.meshes, (sz)3);
	test::eq(st.primitives, (sz)3);

	GltfStream gs = gltf::open(out_glb)!!;
	defer gs.close();
	gs.load_all_buffers()!!;
	test::eq(gs.gltf.materials.len(), (sz)1);
	test::eq(gs.gltf.materials[0].name, "prop_atlas");
	test::eq(gs.gltf.meshes.len(), (sz)3);
	foreach (m : gs.gltf.meshes)
	{
		test::eq(m.primitives.len(), (sz)1);
		test::eq(m.primitives[0].attributes["material"]!!, 0);
	}

	// Software preview must render cleanly in SHADED and UV channels.
	char[] png_shaded = preview::render_scene_png(
		&ev.scene, { .view = ISO, .width = 128, .height = 128, .baked = &baked, .channel = SHADED }, mem)!!;
	defer alloc::free(mem, png_shaded);
	test::gt(png_shaded.len, (sz)256);

	char[] png_uv = preview::render_scene_png(
		&ev.scene, { .view = ISO, .width = 128, .height = 128, .baked = &baked, .channel = UV }, mem)!!;
	defer alloc::free(mem, png_uv);
	test::gt(png_uv.len, (sz)256);
}

fn void test_multi_part_shared_scene_atlas_pivots_and_single_material()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"material wood {\n"
		"  g = fbm(6.0, 3, seed=3) | blur(radius=2)\n"
		"  pbr(color=\"#7a4a24\", rough=0.65, metal=0.0, height=g * 0.02)\n"
		"}\n"
		"material iron = pbr(color=\"#3a3d42\", rough=0.35, metal=1.0, double_sided=true)\n"
		"material cloth = pbr(color=\"#2e4c7d\", rough=0.82, metal=0.0) | sheen(color=\"#88aaff\", rough=0.6)\n"
		"base = box(0.8, 0.5, 0.5) | ground() | mat(wood)\n"
		"lid = merge(box(0.8, 0.16, 0.5) | move(0, 0.58, 0) | mat(cloth), box(0.12, 0.18, 0.52) | move(0, 0.58, 0) | mat(iron)) | pivot((0, 0.5, -0.25))\n";

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "Multi-part script eval failed: %s", res.error);

	BakedScene baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{
			.bake = { .res = 128, .ao_samples = 8 },
			.single_atlas = true,
			.lods = 2,
		},
		null,
		mem
	)!!;
	defer baked.free();

	test::eq(baked.single_atlas, true);
	test::eq(baked.has_shared_atlas, true);
	test::eq(baked.parts.len(), (sz)2);
	test::eq(baked.shared_atlas.double_sided, true);
	test::eq(baked.shared_atlas.has_sheen, true);

	// Per-part pivots must be preserved intact for hinged/animated nodes!
	BakedPart* lid = baked.find_part("lid")!!;
	test::lt(math::abs(lid.pivot.y - 0.5), 1e-6);
	test::lt(math::abs(lid.pivot.z - (-0.25)), 1e-6);

	// Export multi-part GLB with 2 LODs: 4 meshes (base/lid x LOD0/1), ONLY 1 shared glTF material ("atlas")!
	String out_glb = "/tmp/kiln_atlas_multi_part_test.glb";
	defer (void)file::delete(out_glb);
	GlbExportStats st = glb::export_glb(
		&ev.scene,
		out_glb,
		{ .baked = &baked, .quantize = true, .lods = 2 }
	)!!;
	test::eq(st.materials, (sz)1);
	test::eq(st.meshes, (sz)4);
	test::eq(st.primitives, (sz)4);

	GltfStream gs = gltf::open(out_glb)!!;
	defer gs.close();
	gs.load_all_buffers()!!;
	test::eq(gs.gltf.materials.len(), (sz)1);
	test::eq(gs.gltf.materials[0].name, "atlas");
	test::eq(gs.gltf.materials[0].doubleSided, true);
	test::eq(gs.gltf.meshes.len(), (sz)4);
	foreach (m : gs.gltf.meshes)
	{
		test::eq(m.primitives.len(), (sz)1);
		test::eq(m.primitives[0].attributes["material"]!!, 0);
	}

	// write_baked_scene_maps writes one bare texture set (albedo.png, orm.png, normal.png, sheen.png).
	String map_dir = "/tmp/kiln_atlas_shared_maps_test";
	defer
	{
		(void)file::delete("/tmp/kiln_atlas_shared_maps_test/albedo.png");
		(void)file::delete("/tmp/kiln_atlas_shared_maps_test/orm.png");
		(void)file::delete("/tmp/kiln_atlas_shared_maps_test/normal.png");
		(void)file::delete("/tmp/kiln_atlas_shared_maps_test/sheen.png");
		(void)path::rmdir(map_dir);
	};
	tex::write_baked_scene_maps(&baked, map_dir, &ev.scene)!!;
	assert(file::exists("/tmp/kiln_atlas_shared_maps_test/albedo.png"), "Missing bare shared atlas albedo.png");
	assert(file::exists("/tmp/kiln_atlas_shared_maps_test/orm.png"), "Missing bare shared atlas orm.png");
	assert(file::exists("/tmp/kiln_atlas_shared_maps_test/normal.png"), "Missing bare shared atlas normal.png");

	// Preview renders multi-part shared atlas cleanly.
	char[] png_bytes = preview::render_scene_png(
		&ev.scene, { .view = ISO, .width = 128, .height = 128, .baked = &baked, .channel = SHADED }, mem)!!;
	defer alloc::free(mem, png_bytes);
	test::gt(png_bytes.len, (sz)256);
}

fn void test_atlas_mcp_eval_export_and_zero_leaks()
{
	// 1. MCP eval + export with `atlas: true` emits 1 single material.
	{
		Evaluator ev;
		ev.init(mem);
		defer ev.free();

		server::ServerHost host = { .evaluator = &ev };
		mcp::Server srv = server::new_mcp_server(&host);

		String out_eval = "/tmp/kiln_atlas_mcp_eval.glb";
		String out_export = "/tmp/kiln_atlas_mcp_export.glb";
		defer (void)file::delete(out_eval);
		defer (void)file::delete(out_export);

		String req_eval = string::tformat(
			`{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"eval","arguments":{`
			`"code":"material a = pbr(\"#aa4433\", rough=0.5)\nmaterial b = pbr(\"#3366aa\", rough=0.3, metal=0.9)\np1 = box(0.5) | ground() | mat(a)\np2 = box(0.3) | on(p1) | mat(b)",`
			`"preview":false,"bake_res":64,"atlas":true,"ao_samples":0,"export_path":"%s"}}}`,
			out_eval
		);
		String resp_eval_s = srv.handle_message(req_eval);
		defer alloc::free(mem, resp_eval_s);
		Object* resp_eval = json::parse(mem, resp_eval_s)!!;
		defer resp_eval.free();
		String txt_eval = resp_eval.get("result")!!.get("content")!!.get_at(0).get_string("text")!!;
		Object* payload_eval = json::parse(mem, txt_eval)!!;
		defer payload_eval.free();
		test::eq(payload_eval.get_bool("ok")!!, true);
		test::eq(payload_eval.get("exported")!!.get_int("materials")!!, 1);
		test::eq(payload_eval.get("exported")!!.get_int("meshes")!!, 2);

		String req_exp = string::tformat(
			`{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"export","arguments":{`
			`"path":"%s","merge":true,"atlas":true,"bake_res":64,"ao_samples":0,"quantize":true}}}`,
			out_export
		);
		String resp_exp_s = srv.handle_message(req_exp);
		defer alloc::free(mem, resp_exp_s);
		Object* resp_exp = json::parse(mem, resp_exp_s)!!;
		defer resp_exp.free();
		String txt_exp = resp_exp.get("result")!!.get("content")!!.get_at(0).get_string("text")!!;
		Object* payload_exp = json::parse(mem, txt_exp)!!;
		defer payload_exp.free();
		test::eq(payload_exp.get_bool("ok")!!, true);
		test::eq(payload_exp.get_int("materials")!!, 1);
		test::eq(payload_exp.get_int("meshes")!!, 1);
		test::eq(payload_exp.get_int("primitives")!!, 1);
	}

	// 2. Zero memory leaks under TrackingAllocator for both single-part and multi-part shared atlas bakes.
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		EvalResult r = ev.eval(
			"material m1 {\n"
			"  h = fbm(6.0, 2, seed=1) | blur(radius=1)\n"
			"  pbr(color=\"#306040\", rough=0.4, metal=0.0, height=h * 0.02) | clearcoat(factor=0.6, rough=0.1)\n"
			"}\n"
			"material m2 = pbr(color=\"#c8a050\", rough=0.25, metal=1.0)\n"
			"part_a = box(0.5) | ground() | mat(m1)\n"
			"part_b = box(0.3) | on(part_a) | mat(m2)\n"
		);
		test::eq(r.ok, true);
		r.free();

		tex::BakeCache cache;
		cache.init(&tracker);
		defer cache.free();

		BakedScene b_shared = tex::bake_scene(
			&ev.scene,
			&ev.tex_programs,
			{ .bake = { .res = 64, .ao_samples = 4 }, .single_atlas = true, .lods = 2 },
			&cache,
			&tracker
		)!!;
		test::eq(b_shared.has_shared_atlas, true);
		test::eq(b_shared.parts.len(), (sz)2);
		b_shared.free();

		BakedScene b_merged = tex::bake_scene(
			&ev.scene,
			&ev.tex_programs,
			{ .bake = { .res = 64, .ao_samples = 4 }, .merge_all = true, .single_atlas = true, .lods = 2 },
			&cache,
			&tracker
		)!!;
		test::eq(b_merged.parts.len(), (sz)1);
		test::eq(b_merged.parts[0].single_atlas, true);
		b_merged.free();
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}
