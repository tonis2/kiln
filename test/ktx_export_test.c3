module kiln_ktx_test_helpers;

import std::collections::object;
import std::core::test;
import std::encoding::json;
import std::io::file;
import std::math;
import gltf;
import ktx::basis;
import ktx::container;
import ktx::dfd;
import ktx::util;
import mcp;

fn Object* parse_glb_json(String path, Allocator allocator)
{
	char[] raw = file::load(allocator, path)!!;
	defer alloc::free(allocator, raw);
	assert(raw.len >= 28, "GLB file too short");
	assert(raw[:4] == "glTF", "Bad GLB magic");
	uint json_len = util::rd32(raw, 12);
	assert(raw[16:4] == "JSON", "Expected JSON chunk");
	assert((sz)20 + (sz)json_len <= raw.len, "Truncated GLB JSON chunk");
	return json::parse(allocator, (String)raw[20:(sz)json_len])!!;
}

fn bool json_array_has_string(Object* root, String key, String want)
{
	Object*? arr = root.get(key);
	if (catch arr) return false;
	for (sz i = 0; i < arr.get_len(); i++)
	{
		if (try s = arr.get_string_at(i))
		{
			if (s == want) return true;
		}
	}
	return false;
}

fn dfd::Info parse_ktx2_dfd(char[] blob)
{
	assert(blob.len >= container::HEADER_SIZE, "KTX2 blob too short");
	assert(blob[:12] == container::IDENTIFIER[..], "Bad KTX2 magic");
	uint dfd_off = util::rd32(blob, 48);
	uint dfd_len = util::rd32(blob, 52);
	assert(dfd_len > 0 && (sz)dfd_off + (sz)dfd_len <= blob.len, "Invalid KTX2 DFD bounds");
	return dfd::parse(blob[(sz)dfd_off:(sz)dfd_len])!!;
}

fn void check_ktx2_blob(
	char[] blob,
	uint expected_w,
	uint expected_h,
	bool expect_uastc,
	bool expect_srgb,
	bool expect_alpha
)
{
	basis::Info info = basis::info(blob)!!;
	test::eq(info.width, expected_w);
	test::eq(info.height, expected_h);
	test::gt(info.levels, 1u);
	test::eq(info.uastc, expect_uastc);
	test::eq(info.alpha, expect_alpha);

	dfd::Info d = parse_ktx2_dfd(blob);
	uint want_transfer = expect_srgb ? dfd::TRANSFER_SRGB : dfd::TRANSFER_LINEAR;
	test::eq(d.transfer, want_transfer);
	test::eq(d.model, expect_uastc ? dfd::MODEL_UASTC : dfd::MODEL_ETC1S);

	if (expect_uastc)
	{
		container::Texture tex = container::read(mem, blob)!!;
		defer tex.free();
		test::eq(tex.scheme, container::Scheme.ZSTD);
		test::eq(tex.level_count(), info.levels);
		dfd::Info cd = dfd::parse(tex.dfd)!!;
		test::eq(cd.transfer, want_transfer);
		test::eq(cd.model, dfd::MODEL_UASTC);
	}
}

fn void check_normal_mips_unit_length(char[] blob, uint max_level, double per_texel_delta = 0.0, double mean_delta = 0.03)
{
	basis::Info info = basis::info(blob)!!;
	uint limit = math::min(max_level, info.levels - 1);
	for (uint level = 0; level <= limit; level++)
	{
		basis::Transcoded tc = basis::transcode(mem, blob, level, 0, 0, basis::TF_RGBA32, 4)!!;
		defer alloc::free(mem, tc.data.ptr);

		sz pixels = (sz)tc.width * (sz)tc.height;
		test::eq(tc.data.len, pixels * 4);
		double sum_len = 0.0;
		for (sz i = 0; i < pixels; i++)
		{
			float nx = (float)tc.data[i * 4 + 0] * (2.0f / 255.0f) - 1.0f;
			float ny = (float)tc.data[i * 4 + 1] * (2.0f / 255.0f) - 1.0f;
			float nz = (float)tc.data[i * 4 + 2] * (2.0f / 255.0f) - 1.0f;
			float len = math::sqrt(nx * nx + ny * ny + nz * nz);
			test::gt(nz, 0.0f);
			if (per_texel_delta > 0.0)
			{
				test::eq_approx(len, 1.0f, delta: per_texel_delta);
			}
			sum_len += (double)len;
		}
		double mean_len = sum_len / (double)pixels;
		test::eq_approx(mean_len, 1.0, delta: mean_delta);
	}
}

fn gltf::Material* find_gltf_material(gltf::Gltf* doc, String name)
{
	foreach (&m : doc.materials)
	{
		if (m.name == name) return m;
	}
	return null;
}

fn Object* rpc_call(mcp::Server* srv, String req)
{
	String resp = srv.handle_message(req);
	defer alloc::free(mem, resp);
	assert(resp.len > 0, "Expected non-empty JSON-RPC response");
	return json::parse(mem, resp)!!;
}

module kiln_ktx_export_test @test;

import std::collections::object;
import std::core::mem;
import std::core::test;
import std::encoding::json;
import std::io::file;
import std::math;
import gltf;
import ktx::basis;
import mcp;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::server;
import kiln::tex;
import kiln_ktx_test_helpers;

fn void test_parse_texture_format_and_labels()
{
	test::eq(glb::parse_texture_format("png")!!, glb::TextureFormat.PNG);
	test::eq(glb::parse_texture_format("PNG")!!, glb::TextureFormat.PNG);

	test::eq(glb::parse_texture_format("ktx2")!!, glb::TextureFormat.KTX2);
	test::eq(glb::parse_texture_format("KTX2")!!, glb::TextureFormat.KTX2);
	test::eq(glb::parse_texture_format("ktx")!!, glb::TextureFormat.KTX2);
	test::eq(glb::parse_texture_format("basisu")!!, glb::TextureFormat.KTX2);
	test::eq(glb::parse_texture_format("BASIS")!!, glb::TextureFormat.KTX2);

	test::eq(glb::parse_texture_format("uastc")!!, glb::TextureFormat.KTX2_UASTC);
	test::eq(glb::parse_texture_format("UASTC")!!, glb::TextureFormat.KTX2_UASTC);
	test::eq(glb::parse_texture_format("ktx2-uastc")!!, glb::TextureFormat.KTX2_UASTC);
	test::eq(glb::parse_texture_format("KTX2_UASTC")!!, glb::TextureFormat.KTX2_UASTC);

	test::eq(glb::parse_texture_format("etc1s")!!, glb::TextureFormat.KTX2_ETC1S);
	test::eq(glb::parse_texture_format("ETC1S")!!, glb::TextureFormat.KTX2_ETC1S);
	test::eq(glb::parse_texture_format("ktx2-etc1s")!!, glb::TextureFormat.KTX2_ETC1S);
	test::eq(glb::parse_texture_format("KTX2_ETC1S")!!, glb::TextureFormat.KTX2_ETC1S);

	test::@error(glb::parse_texture_format(""), glb::INVALID_TEXTURE_FORMAT);
	test::@error(glb::parse_texture_format("webp"), glb::INVALID_TEXTURE_FORMAT);
	test::@error(glb::parse_texture_format("jpeg"), glb::INVALID_TEXTURE_FORMAT);
	test::@error(glb::parse_texture_format("bc7"), glb::INVALID_TEXTURE_FORMAT);

	test::eq(glb::TextureFormat.PNG.label(), "png");
	test::eq(glb::TextureFormat.KTX2.label(), "ktx2");
	test::eq(glb::TextureFormat.KTX2_UASTC.label(), "uastc");
	test::eq(glb::TextureFormat.KTX2_ETC1S.label(), "etc1s");
}

fn void test_ktx_hint_compile_clone_inherit_and_errors()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r = ev.eval(
`material m_auto = pbr(color="#808080", rough=0.5, ktx="auto")
material m_uastc = pbr(color="#446688", rough=0.3, ktx="UASTC")
material m_etc1s = preset("concrete", ktx="Etc1s")
material m_inherited = m_uastc | layer(color="#cc4422", mask=0.3)
material m_override = pbr(color="#222222", ktx="etc1s") | mat_blend(m_uastc, mask=0.5)
`);
	defer r.free();
	assert(r.ok, "Expected ktx hint compilation to succeed: %s", r.error);

	mesh::MatId id_auto = ev.scene.find_material("m_auto")!!;
	mesh::MatId id_uastc = ev.scene.find_material("m_uastc")!!;
	mesh::MatId id_etc1s = ev.scene.find_material("m_etc1s")!!;
	mesh::MatId id_inherited = ev.scene.find_material("m_inherited")!!;
	mesh::MatId id_override = ev.scene.find_material("m_override")!!;

	test::eq(ev.tex_programs.get_ref(id_auto)!!.ktx_hint, tex::KtxHint.AUTO);
	test::eq(ev.tex_programs.get_ref(id_uastc)!!.ktx_hint, tex::KtxHint.UASTC);
	test::eq(ev.tex_programs.get_ref(id_etc1s)!!.ktx_hint, tex::KtxHint.ETC1S);
	test::eq(ev.tex_programs.get_ref(id_inherited)!!.ktx_hint, tex::KtxHint.UASTC);
	test::eq(ev.tex_programs.get_ref(id_override)!!.ktx_hint, tex::KtxHint.ETC1S);

	// Clone preserves ktx_hint.
	tex::TexProgram cloned = ev.tex_programs.get_ref(id_uastc)!!.clone(mem);
	defer cloned.free();
	test::eq(cloned.ktx_hint, tex::KtxHint.UASTC);

	// Invalid ktx= string returns clean TEX_COMPILE_ERROR listing valid values.
	DString err;
	err.init(mem);
	defer err.free();

	lang::Program ast = lang::parse_program(`material bad = pbr(color="#888888", ktx="webp")`, mem, &err)!!;
	defer ast.free();
	lang::Stmt* stmt = ast.stmt(ast.top_stmts[0]);
	test::@error(
		tex::compile_tex_program(&ast, stmt.material.value, {}, mem, &err),
		tex::TEX_COMPILE_ERROR
	);
	String err_text = err.str_view();
	assert(err_text.contains("auto") && err_text.contains("uastc") && err_text.contains("etc1s"),
		"Expected error to mention valid ktx hints, got: %s", err_text);
}

fn void test_smart_ktx2_per_channel_hints_mips_and_transform()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r = ev.eval(
`material auto_mat = pbr(color="#4c5c42", rough=0.45, metal=0.20)
  | panel_lines(scale=3, width=0.05, depth=0.35)
  | emissive(color="#00e5ff", strength=2.5, mask=smoothstep(0.6, 0.9, by))

material hero_mat = pbr(color="#b87333", rough=0.25, metal=0.85, ktx="uastc")
  | bricks(scale=4, mortar=0.08, bump=0.25)
  | emissive(color="#ff8800", strength=1.8, mask=step(0.75, by))

material bg_mat = preset("concrete", ktx="etc1s")

material tiled_mat = pbr(color="#7a6855", rough=0.6, bump=0.2 * fbm(8, 3))
  | tile(scale=(2, 2))

material glass_mat = pbr(color="#4499cc", rough=0.15, alpha=0.5)

p_auto  = box(0.6, 0.6, 0.6) | move(-1.5, 0.3, 0) | mat(auto_mat)
p_hero  = box(0.6, 0.6, 0.6) | move(-0.5, 0.3, 0) | mat(hero_mat)
p_bg    = box(0.6, 0.6, 0.6) | move( 0.5, 0.3, 0) | mat(bg_mat)
p_tiled = box(0.6, 0.6, 0.6) | move( 1.5, 0.3, 0) | mat(tiled_mat)
p_glass = plane(0.5, 0.5)    | move( 0.0, 0.5, 1.5) | mat(glass_mat)
`);
	defer r.free();
	assert(r.ok, "Scene eval failed: %s", r.error);

	tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
		.bake = { .res = 64, .ao_samples = 4 },
		.merge_all = true,
	}, null, mem)!!;
	defer baked.free();

	String ktx_path = "/tmp/kiln_ktx2_smart_test.glb";
	defer (void)file::delete(ktx_path);

	GlbExportStats stats = glb::export_glb(&ev.scene, ktx_path, {
		.baked = &baked,
		.merge_all = true,
		.texture_format = KTX2,
		.ktx_quality = 85,
	})!!;
	test::eq(stats.materials, (sz)5);
	test::gt(stats.bytes, (sz)0);

	// Inspect raw GLB JSON extensions and texture extension structure.
	Object* doc_json = kiln_ktx_test_helpers::parse_glb_json(ktx_path, mem);
	defer doc_json.free();
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::TEXTURE_BASISU_EXTENSION),
		"extensionsUsed must include KHR_texture_basisu");
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsRequired", gltf::TEXTURE_BASISU_EXTENSION),
		"extensionsRequired must include KHR_texture_basisu");
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::TEXTURE_TRANSFORM_EXTENSION),
		"extensionsUsed must include KHR_texture_transform");

	Object* json_textures = doc_json.get("textures")!!;
	test::gt(json_textures.get_len(), (sz)0);
	for (sz i = 0; i < json_textures.get_len(); i++)
	{
		Object* tex_obj = json_textures.get_at(i);
		test::eq(tex_obj.has_key("source"), false);
		Object* ext = tex_obj.get("extensions")!!.get(gltf::TEXTURE_BASISU_EXTENSION)!!;
		test::ge(ext.get_int("source")!!, 0);
	}

	// Re-open via gltf::open and inspect every image & material.
	GltfStream stream = gltf::open(ktx_path)!!;
	defer stream.close();
	stream.load_all_buffers()!!;
	stream.load_all_images()!!;

	test::eq(stream.gltf.materials.len(), (sz)5);
	foreach (&img : stream.gltf.images)
	{
		test::eq(img.mimeType, gltf::ImageType.IMAGE_KTX2);
	}

	// 1. AUTO material: ETC1S sRGB albedo/emissive (opaque), UASTC linear normal/ORM + renormalized normal mips.
	gltf::Material* m_auto = kiln_ktx_test_helpers::find_gltf_material(&stream.gltf, "auto_mat");
	assert(m_auto != null, "Missing auto_mat");
	test::ge(m_auto.baseColorTexture.source, 0);
	test::ge(m_auto.normalTexture.source, 0);
	test::ge(m_auto.metallicRoughnessTexture.source, 0);
	test::eq(m_auto.occlusionTexture.source, m_auto.metallicRoughnessTexture.source);
	test::ge(m_auto.emissiveTexture.source, 0);

	char[] auto_alb = stream.get_image_data((uint)m_auto.baseColorTexture.source)!!;
	char[] auto_orm = stream.get_image_data((uint)m_auto.metallicRoughnessTexture.source)!!;
	char[] auto_nrm = stream.get_image_data((uint)m_auto.normalTexture.source)!!;
	char[] auto_emi = stream.get_image_data((uint)m_auto.emissiveTexture.source)!!;

	kiln_ktx_test_helpers::check_ktx2_blob(auto_alb, 64, 64, expect_uastc: false, expect_srgb: true,  expect_alpha: false);
	kiln_ktx_test_helpers::check_ktx2_blob(auto_emi, 64, 64, expect_uastc: false, expect_srgb: true,  expect_alpha: false);
	kiln_ktx_test_helpers::check_ktx2_blob(auto_nrm, 64, 64, expect_uastc: true,  expect_srgb: false, expect_alpha: false);
	kiln_ktx_test_helpers::check_ktx2_blob(auto_orm, 64, 64, expect_uastc: true,  expect_srgb: false, expect_alpha: false);

	// Verify renormalized unit-length normals across mip levels 0, 1, 2.
	kiln_ktx_test_helpers::check_normal_mips_unit_length(auto_nrm, 2);

	// 2. Hero ktx="uastc" material: albedo & emissive promoted to UASTC alongside normal & ORM.
	gltf::Material* m_hero = kiln_ktx_test_helpers::find_gltf_material(&stream.gltf, "hero_mat");
	assert(m_hero != null, "Missing hero_mat");
	kiln_ktx_test_helpers::check_ktx2_blob(stream.get_image_data((uint)m_hero.baseColorTexture.source)!!,         64, 64, expect_uastc: true, expect_srgb: true,  expect_alpha: false);
	kiln_ktx_test_helpers::check_ktx2_blob(stream.get_image_data((uint)m_hero.emissiveTexture.source)!!,          64, 64, expect_uastc: true, expect_srgb: true,  expect_alpha: false);
	kiln_ktx_test_helpers::check_ktx2_blob(stream.get_image_data((uint)m_hero.normalTexture.source)!!,            64, 64, expect_uastc: true, expect_srgb: false, expect_alpha: false);
	kiln_ktx_test_helpers::check_ktx2_blob(stream.get_image_data((uint)m_hero.metallicRoughnessTexture.source)!!, 64, 64, expect_uastc: true, expect_srgb: false, expect_alpha: false);

	// 3. Background ktx="etc1s" material: normal & ORM switched to ETC1S alongside albedo.
	gltf::Material* m_bg = kiln_ktx_test_helpers::find_gltf_material(&stream.gltf, "bg_mat");
	assert(m_bg != null, "Missing bg_mat");
	kiln_ktx_test_helpers::check_ktx2_blob(stream.get_image_data((uint)m_bg.baseColorTexture.source)!!,         64, 64, expect_uastc: false, expect_srgb: true,  expect_alpha: false);
	kiln_ktx_test_helpers::check_ktx2_blob(stream.get_image_data((uint)m_bg.normalTexture.source)!!,            64, 64, expect_uastc: false, expect_srgb: false, expect_alpha: false);
	kiln_ktx_test_helpers::check_ktx2_blob(stream.get_image_data((uint)m_bg.metallicRoughnessTexture.source)!!, 64, 64, expect_uastc: false, expect_srgb: false, expect_alpha: false);

	// 4. Tileable material: KHR_texture_transform uv_scale=(2, 2) preserved alongside KHR_texture_basisu.
	gltf::Material* m_tiled = kiln_ktx_test_helpers::find_gltf_material(&stream.gltf, "tiled_mat");
	assert(m_tiled != null, "Missing tiled_mat");
	test::eq_approx(m_tiled.baseColorTexture.scale.x, 2.0f, delta: 1e-5);
	test::eq_approx(m_tiled.baseColorTexture.scale.y, 2.0f, delta: 1e-5);
	test::eq_approx(m_tiled.normalTexture.scale.x, 2.0f, delta: 1e-5);
	test::eq_approx(m_tiled.normalTexture.scale.y, 2.0f, delta: 1e-5);
	test::eq_approx(m_tiled.metallicRoughnessTexture.scale.x, 2.0f, delta: 1e-5);
	test::eq_approx(m_tiled.metallicRoughnessTexture.scale.y, 2.0f, delta: 1e-5);
	test::eq_approx(m_tiled.occlusionTexture.scale.x, 2.0f, delta: 1e-5);
	test::eq_approx(m_tiled.occlusionTexture.scale.y, 2.0f, delta: 1e-5);
	char[] tiled_nrm = stream.get_image_data((uint)m_tiled.normalTexture.source)!!;
	kiln_ktx_test_helpers::check_ktx2_blob(stream.get_image_data((uint)m_tiled.baseColorTexture.source)!!, 64, 64, expect_uastc: false, expect_srgb: true,  expect_alpha: false);
	kiln_ktx_test_helpers::check_ktx2_blob(tiled_nrm, 64, 64, expect_uastc: true,  expect_srgb: false, expect_alpha: false);
	kiln_ktx_test_helpers::check_normal_mips_unit_length(tiled_nrm, 2, per_texel_delta: 0.10, mean_delta: 0.02);

	// 5. Semi-transparent material: alpha slice emitted on albedo only; ORM/normal remain opaque.
	gltf::Material* m_glass = kiln_ktx_test_helpers::find_gltf_material(&stream.gltf, "glass_mat");
	assert(m_glass != null, "Missing glass_mat");
	test::eq(m_glass.alphaMode, gltf::AlphaMode.BLEND);
	kiln_ktx_test_helpers::check_ktx2_blob(stream.get_image_data((uint)m_glass.baseColorTexture.source)!!,         64, 64, expect_uastc: false, expect_srgb: true,  expect_alpha: true);
	kiln_ktx_test_helpers::check_ktx2_blob(stream.get_image_data((uint)m_glass.normalTexture.source)!!,            64, 64, expect_uastc: true,  expect_srgb: false, expect_alpha: false);
	kiln_ktx_test_helpers::check_ktx2_blob(stream.get_image_data((uint)m_glass.metallicRoughnessTexture.source)!!, 64, 64, expect_uastc: true,  expect_srgb: false, expect_alpha: false);
}

fn void test_global_uastc_and_etc1s_overrides()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r = ev.eval(
`material hero = pbr(color="#c08040", rough=0.3, metal=0.7, ktx="uastc") | bricks(scale=4, bump=0.2)
material bg = preset("concrete", ktx="etc1s")
a = box(0.6) | move(-0.5, 0.3, 0) | mat(hero)
b = box(0.6) | move( 0.5, 0.3, 0) | mat(bg)
`);
	defer r.free();
	assert(r.ok, "Eval failed: %s", r.error);

	tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
		.bake = { .res = 64, .disable_ao = true },
		.merge_all = true,
	}, null, mem)!!;
	defer baked.free();

	String uastc_path = "/tmp/kiln_ktx2_all_uastc.glb";
	String etc1s_path = "/tmp/kiln_ktx2_all_etc1s.glb";
	defer (void)file::delete(uastc_path);
	defer (void)file::delete(etc1s_path);

	GlbExportStats st_uastc = glb::export_glb(&ev.scene, uastc_path, {
		.baked = &baked,
		.merge_all = true,
		.texture_format = KTX2_UASTC,
	})!!;
	GlbExportStats st_etc1s = glb::export_glb(&ev.scene, etc1s_path, {
		.baked = &baked,
		.merge_all = true,
		.texture_format = KTX2_ETC1S,
	})!!;
	test::lt(st_etc1s.bytes, st_uastc.bytes);

	// KTX2_UASTC overrides ktx="etc1s" so every single image is UASTC.
	{
		GltfStream s = gltf::open(uastc_path)!!;
		defer s.close();
		s.load_all_images()!!;
		test::eq(s.gltf.images.len(), (sz)6);
		for (uint i = 0; i < (uint)s.gltf.images.len(); i++)
		{
			test::eq(s.gltf.images[i].mimeType, gltf::ImageType.IMAGE_KTX2);
			basis::Info nfo = basis::info(s.get_image_data(i)!!)!!;
			test::eq(nfo.uastc, true);
			test::gt(nfo.levels, 1u);
		}
	}

	// KTX2_ETC1S overrides ktx="uastc" so every single image is ETC1S.
	{
		GltfStream s = gltf::open(etc1s_path)!!;
		defer s.close();
		s.load_all_images()!!;
		test::eq(s.gltf.images.len(), (sz)6);
		for (uint i = 0; i < (uint)s.gltf.images.len(); i++)
		{
			test::eq(s.gltf.images[i].mimeType, gltf::ImageType.IMAGE_KTX2);
			basis::Info nfo = basis::info(s.get_image_data(i)!!)!!;
			test::eq(nfo.uastc, false);
			test::gt(nfo.levels, 1u);
		}
	}
}

fn void test_mcp_export_and_eval_ktx2()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	server::ServerHost host = { .evaluator = &ev };
	mcp::Server srv = server::new_mcp_server(&host);

	Object* build_resp = kiln_ktx_test_helpers::rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"material steel = preset(\"brushed_steel\")\npart = box(0.8, 0.5, 0.8) | ground() | mat(steel)","preview":false}}}`
	);
	defer build_resp.free();

	String ktx_path = "/tmp/kiln_mcp_ktx2_export.glb";
	defer (void)file::delete(ktx_path);

	Object* ok_resp = kiln_ktx_test_helpers::rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"export","arguments":{`
		`"path":"/tmp/kiln_mcp_ktx2_export.glb","bake_res":64,"ao_samples":0,"textures":"ktx2","ktx_quality":80}}}`
	);
	defer ok_resp.free();
	test::eq(ok_resp.has_key("error"), false);

	Object* doc_json = kiln_ktx_test_helpers::parse_glb_json(ktx_path, mem);
	defer doc_json.free();
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsRequired", gltf::TEXTURE_BASISU_EXTENSION),
		"MCP export must require KHR_texture_basisu");

	GltfStream stream = gltf::open(ktx_path)!!;
	defer stream.close();
	stream.load_all_images()!!;
	// brushed_steel emits base_color, ORM, normal, and anisotropy (4 KTX2 images).
	test::eq(stream.gltf.images.len(), (sz)4);
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_ANISOTROPY_EXTENSION),
		"brushed_steel MCP export must emit KHR_materials_anisotropy");
	foreach (&img : stream.gltf.images)
	{
		test::eq(img.mimeType, gltf::ImageType.IMAGE_KTX2);
	}

	// Reject unsupported texture format and out-of-range ktx_quality cleanly.
	Object* bad_fmt = kiln_ktx_test_helpers::rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"export","arguments":{`
		`"path":"/tmp/kiln_mcp_ktx2_bad.glb","bake_res":64,"textures":"webp"}}}`
	);
	defer bad_fmt.free();
	test::eq(bad_fmt.has_key("error"), true);

	Object* bad_qual = kiln_ktx_test_helpers::rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"export","arguments":{`
		`"path":"/tmp/kiln_mcp_ktx2_bad.glb","bake_res":64,"textures":"ktx2","ktx_quality":150}}}`
	);
	defer bad_qual.free();
	test::eq(bad_qual.has_key("error"), true);

	// Fused eval + export_path with textures="uastc".
	String eval_uastc_path = "/tmp/kiln_mcp_eval_uastc.glb";
	defer (void)file::delete(eval_uastc_path);
	Object* eval_resp = kiln_ktx_test_helpers::rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"cap = box(0.3) | on(part) | mat(steel)","preview":false,"bake_res":64,"ao_samples":0,"merge":true,`
		`"export_path":"/tmp/kiln_mcp_eval_uastc.glb","textures":"uastc"}}}`
	);
	defer eval_resp.free();
	test::eq(eval_resp.has_key("error"), false);

	GltfStream ustream = gltf::open(eval_uastc_path)!!;
	defer ustream.close();
	ustream.load_all_images()!!;
	test::eq(ustream.gltf.images.len(), (sz)4);
	for (uint i = 0; i < (uint)ustream.gltf.images.len(); i++)
	{
		test::eq(ustream.gltf.images[i].mimeType, gltf::ImageType.IMAGE_KTX2);
		test::eq(basis::info(ustream.get_image_data(i)!!)!!.uastc, true);
	}
}

fn void test_ktx2_export_zero_leaks_under_tracking_allocator()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	String p_smart = "/tmp/kiln_ktx2_leak_smart.glb";
	String p_uastc = "/tmp/kiln_ktx2_leak_uastc.glb";
	String p_etc1s = "/tmp/kiln_ktx2_leak_etc1s.glb";
	defer (void)file::delete(p_smart);
	defer (void)file::delete(p_uastc);
	defer (void)file::delete(p_etc1s);

	mem::@scoped(&tracker)
	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		EvalResult r = ev.eval(
`material crate_m = pbr(color="#4c5c42", rough=0.45, metal=0.2)
  | panel_lines(scale=3, depth=0.2)
  | emissive(color="#00e5ff", strength=2.0, mask=step(0.8, by))
box_a = box(0.8, 0.6, 0.8) | ground() | mat(crate_m)
`);
		assert(r.ok, "Eval failed: %s", r.error);
		r.free();

		tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
			.bake = { .res = 32, .disable_ao = true },
		}, null, &tracker)!!;
		defer baked.free();

		(void)glb::export_glb(&ev.scene, p_smart, { .baked = &baked, .texture_format = KTX2, .ktx_quality = 80 })!!;
		(void)glb::export_glb(&ev.scene, p_uastc, { .baked = &baked, .texture_format = KTX2_UASTC })!!;
		(void)glb::export_glb(&ev.scene, p_etc1s, { .baked = &baked, .texture_format = KTX2_ETC1S })!!;
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_ktx2_normal_mip_renormalization()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	mesh::MatId mid = scene.upsert_material({
		.name = "checker_nrm",
		.base_color = { 0.7f, 0.7f, 0.7f, 1.0f },
		.roughness = 0.5f,
	});
	mesh::PolyMesh quad = mesh::prim_plane(1.0, 1.0, 1, 1, mem)!!;
	quad.set_material(mid);
	scene.set_part("quad", quad);

	tex::BakedScene baked = tex::bake_scene(&scene, null, {
		.bake = { .res = 32, .disable_ao = true },
	}, null, mem)!!;
	defer baked.free();

	// Overwrite normal map with alternating steep opposing unit vectors (+0.8, 0, +0.6) and (-0.8, 0, +0.6).
	// Without mipgen renormalization, a 2x2 box filter averages to (0, 0, 0.6) (length 0.60);
	// with renormalization, mip levels 1..3 stay unit-length (0, 0, 1.0).
	tex::BakedPbrTextures* btex = baked.parts[0].find_texture(mid)!!;
	for (uint y = 0; y < btex.height; y++)
	{
		for (uint x = 0; x < btex.width; x++)
		{
			sz o3 = ((sz)y * (sz)btex.width + (sz)x) * 3;
			bool pos = ((x + y) & 1u) == 0u;
			btex.normal_rgb[o3 + 0] = pos ? (char)230 : (char)25; // +0.8 / -0.8
			btex.normal_rgb[o3 + 1] = (char)128;                  //  0.0
			btex.normal_rgb[o3 + 2] = (char)204;                  // +0.6
		}
	}

	String out_path = "/tmp/kiln_ktx2_renorm_test.glb";
	defer (void)file::delete(out_path);
	(void)glb::export_glb(&scene, out_path, { .baked = &baked, .texture_format = KTX2 })!!;

	GltfStream stream = gltf::open(out_path)!!;
	defer stream.close();
	stream.load_all_images()!!;

	char[] nrm_blob = stream.get_image_data((uint)stream.gltf.materials[0].normalTexture.source)!!;
	kiln_ktx_test_helpers::check_ktx2_blob(nrm_blob, 32, 32, expect_uastc: true, expect_srgb: false, expect_alpha: false);

	// Mips 1, 2, 3 must be renormalized to unit length (0, 0, +1), NOT collapsed to length 0.60!
	for (uint level = 1; level <= 3; level++)
	{
		basis::Transcoded tc = basis::transcode(mem, nrm_blob, level, 0, 0, basis::TF_RGBA32, 4)!!;
		defer alloc::free(mem, tc.data.ptr);
		sz pixels = (sz)tc.width * (sz)tc.height;
		for (sz i = 0; i < pixels; i++)
		{
			float nx = (float)tc.data[i * 4 + 0] * (2.0f / 255.0f) - 1.0f;
			float ny = (float)tc.data[i * 4 + 1] * (2.0f / 255.0f) - 1.0f;
			float nz = (float)tc.data[i * 4 + 2] * (2.0f / 255.0f) - 1.0f;
			float len = math::sqrt(nx * nx + ny * ny + nz * nz);
			test::gt(nz, 0.95f);
			test::eq_approx(len, 1.0f, delta: 0.03);
		}
	}
}

fn void test_ktx2_sheen_clearcoat_and_clearcoat_normal()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r = ev.eval(
`material velvet_ktx = pbr(color="#3a1220", rough=0.8)
  | sheen(color="#e6b0c0", rough=mix(0.25, 0.75, u), mask=smoothstep(0.15, 0.85, v))
  | tile(scale=(2, 2))

material lacquer_ktx = pbr(color="#1a2433", rough=0.35)
  | clearcoat(factor=smoothstep(0.15, 0.85, u), rough=mix(0.05, 0.35, v), bump=0.3 * fbm(6, 3))
  | ior(1.42)
  | tile(scale=(2, 2))

p_velvet  = box(0.6) | move(-0.6, 0.3, 0) | mat(velvet_ktx)
p_lacquer = box(0.6) | move( 0.6, 0.3, 0) | mat(lacquer_ktx)
`);
	defer r.free();
	assert(r.ok, "Scene eval failed: %s", r.error);

	tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
		.bake = { .res = 64, .disable_ao = true },
		.merge_all = true,
	}, null, mem)!!;
	defer baked.free();

	String ktx_path = "/tmp/kiln_ktx2_pbr_ext_test.glb";
	defer (void)file::delete(ktx_path);

	GlbExportStats stats = glb::export_glb(&ev.scene, ktx_path, {
		.baked = &baked,
		.merge_all = true,
		.texture_format = KTX2,
		.ktx_quality = 85,
	})!!;
	test::eq(stats.materials, (sz)2);
	test::gt(stats.bytes, (sz)0);

	Object* doc_json = kiln_ktx_test_helpers::parse_glb_json(ktx_path, mem);
	defer doc_json.free();
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::TEXTURE_BASISU_EXTENSION),
		"extensionsUsed must include KHR_texture_basisu");
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsRequired", gltf::TEXTURE_BASISU_EXTENSION),
		"extensionsRequired must include KHR_texture_basisu");
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::TEXTURE_TRANSFORM_EXTENSION),
		"extensionsUsed must include KHR_texture_transform");
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_SHEEN_EXTENSION),
		"extensionsUsed must include KHR_materials_sheen");
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_CLEARCOAT_EXTENSION),
		"extensionsUsed must include KHR_materials_clearcoat");
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_IOR_EXTENSION),
		"extensionsUsed must include KHR_materials_ior");

	// Every emitted texture (core + sheen + clearcoat + clearcoat_normal) must use KHR_texture_basisu.
	// 4 (velvet) + 5 (lacquer) = 9 pre-dedup; TextureDedupCache collapses the 2 identical flat normal maps -> 8.
	Object* json_textures = doc_json.get("textures")!!;
	test::eq(json_textures.get_len(), (sz)8);
	for (sz i = 0; i < json_textures.get_len(); i++)
	{
		Object* tex_obj = json_textures.get_at(i);
		test::eq(tex_obj.has_key("source"), false);
		Object* ext = tex_obj.get("extensions")!!.get(gltf::TEXTURE_BASISU_EXTENSION)!!;
		test::ge(ext.get_int("source")!!, 0);
	}

	GltfStream stream = gltf::open(ktx_path)!!;
	defer stream.close();
	stream.load_all_buffers()!!;
	stream.load_all_images()!!;

	// 4 (velvet: albedo, orm, normal, sheen) + 5 (lacquer: albedo, orm, normal, clearcoat, clearcoat_normal), minus 1 shared flat normal map.
	test::eq(stream.gltf.images.len(), (sz)8);
	foreach (&img : stream.gltf.images)
	{
		test::eq(img.mimeType, gltf::ImageType.IMAGE_KTX2);
	}

	// 1. Velvet: ETC1S sRGB albedo, UASTC linear ORM/normal, UASTC sRGB+alpha shared sheen map.
	gltf::Material* m_velvet = kiln_ktx_test_helpers::find_gltf_material(&stream.gltf, "velvet_ktx");
	assert(m_velvet != null, "Missing velvet_ktx");
	test::eq(m_velvet.sheen.present, true);
	test::ge(m_velvet.sheen.color_texture.source, 0);
	test::eq(m_velvet.sheen.roughness_texture.source, m_velvet.sheen.color_texture.source);
	test::eq_approx(m_velvet.sheen.color_texture.scale.x, 2.0f, delta: 1e-5);
	test::eq_approx(m_velvet.sheen.color_texture.scale.y, 2.0f, delta: 1e-5);

	kiln_ktx_test_helpers::check_ktx2_blob(
		stream.get_image_data((uint)m_velvet.baseColorTexture.source)!!, 64, 64,
		expect_uastc: false, expect_srgb: true, expect_alpha: false);
	kiln_ktx_test_helpers::check_ktx2_blob(
		stream.get_image_data((uint)m_velvet.metallicRoughnessTexture.source)!!, 64, 64,
		expect_uastc: true, expect_srgb: false, expect_alpha: false);
	kiln_ktx_test_helpers::check_ktx2_blob(
		stream.get_image_data((uint)m_velvet.normalTexture.source)!!, 64, 64,
		expect_uastc: true, expect_srgb: false, expect_alpha: false);
	kiln_ktx_test_helpers::check_ktx2_blob(
		stream.get_image_data((uint)m_velvet.sheen.color_texture.source)!!, 64, 64,
		expect_uastc: true, expect_srgb: true, expect_alpha: true);

	// 2. Lacquer: UASTC linear shared clearcoat + UASTC linear renormalized clearcoat normal + IOR.
	gltf::Material* m_lacquer = kiln_ktx_test_helpers::find_gltf_material(&stream.gltf, "lacquer_ktx");
	assert(m_lacquer != null, "Missing lacquer_ktx");
	test::eq(m_lacquer.has_ior, true);
	test::eq_approx(m_lacquer.ior, 1.42f, delta: 1e-5);
	test::eq(m_lacquer.clearcoat.present, true);
	test::ge(m_lacquer.clearcoat.texture.source, 0);
	test::eq(m_lacquer.clearcoat.roughness_texture.source, m_lacquer.clearcoat.texture.source);
	test::ge(m_lacquer.clearcoat.normal_texture.source, 0);
	test::ne(m_lacquer.clearcoat.normal_texture.source, m_lacquer.clearcoat.texture.source);
	test::eq_approx(m_lacquer.clearcoat.texture.scale.x, 2.0f, delta: 1e-5);
	test::eq_approx(m_lacquer.clearcoat.normal_texture.scale.x, 2.0f, delta: 1e-5);

	kiln_ktx_test_helpers::check_ktx2_blob(
		stream.get_image_data((uint)m_lacquer.baseColorTexture.source)!!, 64, 64,
		expect_uastc: false, expect_srgb: true, expect_alpha: false);
	kiln_ktx_test_helpers::check_ktx2_blob(
		stream.get_image_data((uint)m_lacquer.metallicRoughnessTexture.source)!!, 64, 64,
		expect_uastc: true, expect_srgb: false, expect_alpha: false);
	kiln_ktx_test_helpers::check_ktx2_blob(
		stream.get_image_data((uint)m_lacquer.normalTexture.source)!!, 64, 64,
		expect_uastc: true, expect_srgb: false, expect_alpha: false);

	char[] cc_blob = stream.get_image_data((uint)m_lacquer.clearcoat.texture.source)!!;
	char[] ccn_blob = stream.get_image_data((uint)m_lacquer.clearcoat.normal_texture.source)!!;
	kiln_ktx_test_helpers::check_ktx2_blob(cc_blob, 64, 64, expect_uastc: true, expect_srgb: false, expect_alpha: false);
	kiln_ktx_test_helpers::check_ktx2_blob(ccn_blob, 64, 64, expect_uastc: true, expect_srgb: false, expect_alpha: false);
	kiln_ktx_test_helpers::check_normal_mips_unit_length(ccn_blob, 2, per_texel_delta: 0.10, mean_delta: 0.02);
}

fn void test_ktx2_anisotropy_specular_transmission_volume()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r = ev.eval(
`material aniso_ktx = pbr(color="#c0c4cc", rough=0.25, metal=0.9)
  | anisotropy(strength=smoothstep(0.1, 0.9, u), rot=mix(0, 90, v))
  | tile(scale=(2, 2))

material spec_ktx = pbr(color="#2a3548", rough=0.3)
  | specular(factor=mix(0.2, 0.9, u), color=mix("#ff6644", "#44aaff", v))
  | tile(scale=(2, 2))

material glass_ktx = pbr(color="#f0f8ff", rough=0.08)
  | transmission(factor=smoothstep(0.1, 0.9, u), ior=1.48)
  | volume(thickness=mix(0.02, 0.16, smoothstep(0.1, 0.9, v)), attenuation_color="#a0e8c0", attenuation_dist=0.5, dispersion=0.35)
  | tile(scale=(2, 2))

p_aniso = box(0.6) | move(-1.2, 0.3, 0) | mat(aniso_ktx)
p_spec  = box(0.6) | move( 0.0, 0.3, 0) | mat(spec_ktx)
p_glass = box(0.6) | move( 1.2, 0.3, 0) | mat(glass_ktx)
`);
	defer r.free();
	assert(r.ok, "Scene eval failed: %s", r.error);

	tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
		.bake = { .res = 64, .disable_ao = true },
		.merge_all = true,
	}, null, mem)!!;
	defer baked.free();

	String ktx_path = "/tmp/kiln_ktx2_phase2_ext_test.glb";
	defer (void)file::delete(ktx_path);

	GlbExportStats stats = glb::export_glb(&ev.scene, ktx_path, {
		.baked = &baked,
		.merge_all = true,
		.texture_format = KTX2,
		.ktx_quality = 85,
	})!!;
	test::eq(stats.materials, (sz)3);
	test::gt(stats.bytes, (sz)0);

	Object* doc_json = kiln_ktx_test_helpers::parse_glb_json(ktx_path, mem);
	defer doc_json.free();
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::TEXTURE_BASISU_EXTENSION),
		"extensionsUsed must include KHR_texture_basisu");
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsRequired", gltf::TEXTURE_BASISU_EXTENSION),
		"extensionsRequired must include KHR_texture_basisu");
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::TEXTURE_TRANSFORM_EXTENSION),
		"extensionsUsed must include KHR_texture_transform");
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_ANISOTROPY_EXTENSION),
		"extensionsUsed must include KHR_materials_anisotropy");
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_SPECULAR_EXTENSION),
		"extensionsUsed must include KHR_materials_specular");
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_TRANSMISSION_EXTENSION),
		"extensionsUsed must include KHR_materials_transmission");
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_VOLUME_EXTENSION),
		"extensionsUsed must include KHR_materials_volume");
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_DISPERSION_EXTENSION),
		"extensionsUsed must include KHR_materials_dispersion");
	assert(kiln_ktx_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_IOR_EXTENSION),
		"extensionsUsed must include KHR_materials_ior");

	// Every emitted texture (4 aniso + 4 spec + 4 glass = 12 pre-dedup) must use KHR_texture_basisu.
	// TextureDedupCache collapses the 3 identical flat normal maps into 1 shared image/texture -> 10.
	Object* json_textures = doc_json.get("textures")!!;
	test::eq(json_textures.get_len(), (sz)10);
	for (sz i = 0; i < json_textures.get_len(); i++)
	{
		Object* tex_obj = json_textures.get_at(i);
		test::eq(tex_obj.has_key("source"), false);
		Object* ext = tex_obj.get("extensions")!!.get(gltf::TEXTURE_BASISU_EXTENSION)!!;
		test::ge(ext.get_int("source")!!, 0);
	}

	GltfStream stream = gltf::open(ktx_path)!!;
	defer stream.close();
	stream.load_all_buffers()!!;
	stream.load_all_images()!!;

	test::eq(stream.gltf.images.len(), (sz)10);
	foreach (&img : stream.gltf.images)
	{
		test::eq(img.mimeType, gltf::ImageType.IMAGE_KTX2);
	}

	// 1. Anisotropy: ETC1S sRGB albedo, UASTC linear ORM/normal/anisotropy.
	gltf::Material* m_aniso = kiln_ktx_test_helpers::find_gltf_material(&stream.gltf, "aniso_ktx");
	assert(m_aniso != null, "Missing aniso_ktx");
	test::eq(m_aniso.anisotropy.present, true);
	test::ge(m_aniso.anisotropy.texture.source, 0);
	test::eq_approx(m_aniso.anisotropy.texture.scale.x, 2.0f, delta: 1e-5);
	test::eq_approx(m_aniso.anisotropy.texture.scale.y, 2.0f, delta: 1e-5);

	kiln_ktx_test_helpers::check_ktx2_blob(
		stream.get_image_data((uint)m_aniso.baseColorTexture.source)!!, 64, 64,
		expect_uastc: false, expect_srgb: true, expect_alpha: false);
	kiln_ktx_test_helpers::check_ktx2_blob(
		stream.get_image_data((uint)m_aniso.anisotropy.texture.source)!!, 64, 64,
		expect_uastc: true, expect_srgb: false, expect_alpha: false);

	// 2. Specular: shared RGBA map encoded as UASTC sRGB+alpha.
	gltf::Material* m_spec = kiln_ktx_test_helpers::find_gltf_material(&stream.gltf, "spec_ktx");
	assert(m_spec != null, "Missing spec_ktx");
	test::eq(m_spec.specular.present, true);
	test::ge(m_spec.specular.texture.source, 0);
	test::eq(m_spec.specular.color_texture.source, m_spec.specular.texture.source);
	test::eq_approx(m_spec.specular.texture.scale.x, 2.0f, delta: 1e-5);
	test::eq_approx(m_spec.specular.color_texture.scale.x, 2.0f, delta: 1e-5);

	kiln_ktx_test_helpers::check_ktx2_blob(
		stream.get_image_data((uint)m_spec.baseColorTexture.source)!!, 64, 64,
		expect_uastc: false, expect_srgb: true, expect_alpha: false);
	kiln_ktx_test_helpers::check_ktx2_blob(
		stream.get_image_data((uint)m_spec.specular.texture.source)!!, 64, 64,
		expect_uastc: true, expect_srgb: true, expect_alpha: true);

	// 3. Transmission + volume: ONE shared UASTC linear image between transmission and thickness + dispersion.
	gltf::Material* m_glass = kiln_ktx_test_helpers::find_gltf_material(&stream.gltf, "glass_ktx");
	assert(m_glass != null, "Missing glass_ktx");
	test::eq(m_glass.has_ior, true);
	test::eq_approx(m_glass.ior, 1.48f, delta: 1e-5);
	test::eq(m_glass.has_dispersion, true);
	test::eq_approx(m_glass.dispersion, 0.35f, delta: 1e-5);
	test::eq(m_glass.transmission.present, true);
	test::eq(m_glass.volume.present, true);
	test::ge(m_glass.transmission.texture.source, 0);
	test::eq(m_glass.volume.thickness_texture.source, m_glass.transmission.texture.source);
	test::eq_approx(m_glass.transmission.texture.scale.x, 2.0f, delta: 1e-5);
	test::eq_approx(m_glass.volume.thickness_texture.scale.x, 2.0f, delta: 1e-5);
	test::eq_approx(m_glass.volume.thickness_factor, 0.16f, delta: 1e-4);
	test::eq_approx(m_glass.volume.attenuation_distance, 0.5f, delta: 1e-4);
	test::eq_approx(m_glass.volume.attenuation_color.x, kmath::srgb_to_linear(160.0f / 255.0f), delta: 1e-4);
	test::eq_approx(m_glass.volume.attenuation_color.y, kmath::srgb_to_linear(232.0f / 255.0f), delta: 1e-4);
	test::eq_approx(m_glass.volume.attenuation_color.z, kmath::srgb_to_linear(192.0f / 255.0f), delta: 1e-4);

	kiln_ktx_test_helpers::check_ktx2_blob(
		stream.get_image_data((uint)m_glass.baseColorTexture.source)!!, 64, 64,
		expect_uastc: false, expect_srgb: true, expect_alpha: false);
	kiln_ktx_test_helpers::check_ktx2_blob(
		stream.get_image_data((uint)m_glass.transmission.texture.source)!!, 64, 64,
		expect_uastc: true, expect_srgb: false, expect_alpha: false);
}
