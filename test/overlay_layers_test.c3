module kiln_overlay_layers_test @test;

import std::core::mem;
import std::io::file;
import std::io::path;
import gltf;
import kiln::glb;
import kiln::lang;
import kiln::mesh;
import kiln::tex;
import kiln_image_ktx_import_helpers;

fn void overlay_exports_custom_materials_layers_and_preserves_base_height()
{
	String dir = "/tmp/kiln_overlay_layers_test";
	Path dir_p = path::new(mem, dir)!!;
	defer dir_p.free(mem);
	if (path::exists(dir_p)) (void)path::rmtree(dir_p);
	path::mkdir(dir_p, recursive: true)!!;
	defer (void)path::rmtree(dir_p);

	// Author a 2-layer three.c3 .ktx2 pack (basecolor + height in layer 0, normal + roughness in layer 1).
	String ktx_path = "/tmp/kiln_overlay_layers_test/roof.ktx2";
	char[] ktx_bytes = kiln_image_ktx_import_helpers::make_two_layer_three_ktx2(
		mem, 8, 8, { 180, 90, 60, 200 }, { 128, 128, 255, 190 });
	defer alloc::free(mem, ktx_bytes);
	file::save(ktx_path, ktx_bytes)!!;

	String src =
		"material m_roof = load_mat(\"roof.ktx2\", mode=\"uv\", uv_scale=0.52, bump_distance=0.08, tileable=true)\n"
		"  | overlay(\n"
		"      name=\"dust\",\n"
		"      color=\"#c8b08a\",\n"
		"      rough=0.94,\n"
		"      blend=\"mix\",\n"
		"      opacity=0.45,\n"
		"      mask=smoothstep(0.35, 0.75, fbm(3.0, 3)),\n"
		"      mask_uv_scale=0.16,\n"
		"      res=16\n"
		"    )\n"
		"  | overlay(\n"
		"      name=\"soot\",\n"
		"      color=lerp(\"#ffffff\", \"#3a2e24\", fbm(2.0, 3)),\n"
		"      blend=\"multiply\",\n"
		"      opacity=0.60,\n"
		"      uv_scale=0.18,\n"
		"      res=16\n"
		"    )\n"
		"material m_wall {\n"
		"  n = fbm(2.5, 3)\n"
		"  pbr(color=lerp(\"#bfa582\", \"#e2cfa8\", n), rough=0.84, tileable=true)\n"
		"    | overlay(\n"
		"        name=\"vtx_dirt\",\n"
		"        color=\"#403326\",\n"
		"        rough=0.95,\n"
		"        blend=\"multiply\",\n"
		"        opacity=0.5,\n"
		"        mask_source=\"vertex_color\",\n"
		"        mask_channel=\"g\",\n"
		"        mask_invert=true\n"
		"      )\n"
		"}\n"
		"material m_wall_extra = m_wall | overlay(name=\"extra_dust\", color=\"#d2c0a0\", opacity=0.25)\n"
		"roof_mesh = box(2, 1, 2) | mat(m_roof)\n"
		"wall_mesh = box(2, 2, 1) | move(4, 0, 0) | mat(m_wall_extra)\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	ev.set_base_dir(dir);
	lang::EvalResult er = ev.eval(src);
	defer er.free();
	assert(er.ok, "Eval failed: %s", er.error);

	MatId id_roof = ev.scene.find_material("m_roof")!!;
	MatId id_wall_extra = ev.scene.find_material("m_wall_extra")!!;
	// Direct passthrough stays active on load_mat() | overlay(...), keeping base height relief intact.
	test::eq(ev.tex_programs.get_ref(id_roof)!!.direct.enabled, true);
	test::eq(ev.tex_programs.get_ref(id_roof)!!.export_layers.len(), (sz)2);
	// Referencing m_wall preserves its overlay and appends the new one in order.
	test::eq(ev.tex_programs.get_ref(id_wall_extra)!!.export_layers.len(), (sz)2);

	BakedScene baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{ .bake = { .res = 16, .disable_ao = true } },
		null,
		mem
	)!!;
	defer baked.free();

	// Verify dynamic procedural overlay mask actually varies across texels (not stuck at pos={0,0,0}).
	BakedPbrTextures* roof_tex = baked.find_shared_texture(id_roof)!!;
	test::eq(roof_tex.export_layers.len, (sz)2);
	char min_m = 255;
	char max_m = 0;
	foreach (v : roof_tex.export_layers[0].mask_gray)
	{
		if (v < min_m) min_m = v;
		if (v > max_m) max_m = v;
	}
	test::gt((int)max_m - (int)min_m, 40);

	String glb_path = "/tmp/kiln_overlay_layers_test/out.glb";
	(void)kiln::glb::export_glb(&ev.scene, glb_path, { .baked = &baked })!!;

	gltf::GltfStream stream = gltf::open(glb_path)!!;
	defer stream.close();

	bool found_roof = false;
	bool found_wall = false;
	foreach (m : stream.gltf.materials)
	{
		if (m.layers_ext.present && m.layers_ext.heightTexture.source >= 0)
		{
			found_roof = true;
			test::eq_approx(m.layers_ext.bump.distance, 0.08, delta: 1e-4);
			test::eq(m.layers_ext.layers.len(), (sz)2);

			gltf::MaterialLayer l0 = m.layers_ext.layers[0];
			test::eq(l0.name, "dust");
			test::eq(l0.blend_mode, gltf::LayerBlendMode.MIX);
			test::eq_approx(l0.opacity, 0.45, delta: 1e-4);
			test::eq_approx(l0.roughnessFactor, 0.94, delta: 1e-4);
			test::eq_approx(l0.metallicFactor, 0.0, delta: 1e-4);
			test::eq(l0.mask.source, gltf::LayerMaskSource.TEXTURE);
			test::eq(l0.mask.channel, gltf::LayerMaskChannel.R);
			assert(l0.mask.texture.source >= 0, "Expected mask texture on dust layer");
			test::eq_approx(l0.mask.texture.scale.x, 0.16, delta: 1e-4);
			test::eq_approx(l0.mask.texture.scale.y, 0.16, delta: 1e-4);

			gltf::MaterialLayer l1 = m.layers_ext.layers[1];
			test::eq(l1.name, "soot");
			test::eq(l1.blend_mode, gltf::LayerBlendMode.MULTIPLY);
			test::eq_approx(l1.opacity, 0.60, delta: 1e-4);
			// Color-only overlay leaves glTF surface defaults untouched.
			test::eq_approx(l1.roughnessFactor, 1.0, delta: 1e-4);
			test::eq_approx(l1.metallicFactor, 1.0, delta: 1e-4);
			assert(l1.baseColorTexture.source >= 0, "Expected dynamic albedo texture on soot layer");
			test::eq_approx(l1.baseColorTexture.scale.x, 0.18, delta: 1e-4);
			test::eq_approx(l1.baseColorTexture.scale.y, 0.18, delta: 1e-4);
			test::eq(l1.mask.source, gltf::LayerMaskSource.NONE);
		}
		else if (m.layers_ext.present && m.layers_ext.layers.len() == 2)
		{
			found_wall = true;
			gltf::MaterialLayer l0 = m.layers_ext.layers[0];
			test::eq(l0.name, "vtx_dirt");
			test::eq(l0.blend_mode, gltf::LayerBlendMode.MULTIPLY);
			test::eq(l0.mask.source, gltf::LayerMaskSource.VERTEX_COLOR);
			test::eq(l0.mask.channel, gltf::LayerMaskChannel.G);
			test::eq(l0.mask.invert, true);
			test::eq_approx(l0.roughnessFactor, 0.95, delta: 1e-4);
			test::eq_approx(l0.metallicFactor, 0.0, delta: 1e-4);

			gltf::MaterialLayer l1 = m.layers_ext.layers[1];
			test::eq(l1.name, "extra_dust");
			test::eq_approx(l1.opacity, 0.25, delta: 1e-4);
		}
	}

	assert(found_roof, "Expected roof material with base height + 2 CUSTOM_materials_layers overlays");
	assert(found_wall, "Expected wall material with 2 inherited + appended CUSTOM_materials_layers overlays");
}

fn void overlay_rejects_invalid_arguments()
{
	String[3] bad_cases = {
		"material m = pbr(\"#cccccc\", tileable=true) | overlay(blend=\"bogus\")\na = box(1) | mat(m)",
		"material m = pbr(\"#cccccc\", tileable=true) | overlay(mask_source=\"bad\")\na = box(1) | mat(m)",
		"material m = pbr(\"#cccccc\", tileable=true) | overlay(unknown_arg=1)\na = box(1) | mat(m)",
	};

	foreach (src : bad_cases)
	{
		lang::Evaluator ev;
		ev.init(mem);
		defer ev.free();
		lang::EvalResult er = ev.eval(src);
		defer er.free();
		assert(!er.ok, "Expected compile failure for invalid overlay() script");
	}
}
