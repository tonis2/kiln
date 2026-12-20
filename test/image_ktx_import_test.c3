module kiln_image_ktx_import_helpers;

import std::collections::object;
import std::core::mem;
import std::encoding::json;
import std::io::file;
import std::io::path;
import image;
import image::png;
import ktx::basis;
import ktx::container;
import ktx::util;
import ktx::vk;

fn void fill_solid_rgba(char[] buf, char r, char g, char b, char a)
{
	for (sz i = 0; i < buf.len; i += 4)
	{
		buf[i + 0] = r;
		buf[i + 1] = g;
		buf[i + 2] = b;
		buf[i + 3] = a;
	}
}

fn void write_solid_png(String file_path, uint w, uint h, char r, char g, char b, char a)
{
	char[] px = alloc::new_array(mem, char, (sz)w * (sz)h * 4);
	defer alloc::free(mem, px);
	fill_solid_rgba(px, r, g, b, a);
	image::Image img = { .width = w, .height = h, .bit_depth = 8, .format = RGBA, .pixels = px };
	image::png::save_file(&img, file_path)!!;
}

fn char[] make_single_layer_ktx2(Allocator allocator, uint fmt, uint w, uint h, char r, char g, char b, char a, bool srgb)
{
	char[] px = alloc::new_array(mem, char, (sz)w * (sz)h * 4);
	defer alloc::free(mem, px);
	fill_solid_rgba(px, r, g, b, a);
	char[][1] imgs = { px };
	return basis::encode(
		allocator,
		fmt,
		imgs[..],
		w,
		h,
		D2,
		{ .quality = 90, .effort = 2, .srgb = srgb, .mipmaps = false })!!;
}

fn char[] make_vk_rgba8_ktx2(Allocator allocator, uint w, uint h, char r, char g, char b, char a)
{
	char[] px = alloc::new_array(mem, char, (sz)w * (sz)h * 4);
	defer alloc::free(mem, px);
	fill_solid_rgba(px, r, g, b, a);

	container::Texture tex = container::create(
		mem,
		{ .vk_format = vk::R8G8B8A8_UNORM, .width = w, .height = h, .level_count = 1 })!!;
	defer tex.free();
	tex.set_image(0, 0, 0, px)!!;
	return container::write(allocator, &tex)!!;
}

fn char[] make_two_layer_three_ktx2(
	Allocator allocator,
	uint w,
	uint h,
	char[4] layer0_rgba,
	char[4] layer1_rgba,
	String kv_layers = "srgb rgb=basecolor a=height; linear rgb=normal a=roughness"
)
{
	sz n = (sz)w * (sz)h * 4;
	char[] l0 = alloc::new_array(mem, char, n);
	defer alloc::free(mem, l0);
	char[] l1 = alloc::new_array(mem, char, n);
	defer alloc::free(mem, l1);
	fill_solid_rgba(l0, layer0_rgba[0], layer0_rgba[1], layer0_rgba[2], layer0_rgba[3]);
	fill_solid_rgba(l1, layer1_rgba[0], layer1_rgba[1], layer1_rgba[2], layer1_rgba[3]);

	// KTX2 text KV values include a trailing NUL byte.
	char[] kv_val = alloc::new_array(mem, char, kv_layers.len + 1);
	defer alloc::free(mem, kv_val);
	kv_val[:kv_layers.len] = kv_layers[..];
	kv_val[kv_layers.len] = 0;

	container::KvPair[1] kvs = { { .key = "three.layers", .value = kv_val } };
	char[][2] imgs = { l0, l1 };
	return basis::encode(
		allocator,
		basis::UASTC_4X4,
		imgs[..],
		w,
		h,
		ARRAY,
		{ .quality = 90, .effort = 2, .srgb = false, .mipmaps = false, .kv = kvs[..] })!!;
}

fn Object* parse_glb_json_root(String glb_path, Allocator allocator)
{
	char[] raw = file::load(allocator, glb_path)!!;
	defer alloc::free(allocator, raw);
	assert(raw.len >= 28 && raw[:4] == "glTF", "Invalid GLB header");
	uint json_len = util::rd32(raw, 12);
	assert(raw[16:4] == "JSON" && (sz)20 + (sz)json_len <= raw.len, "Invalid GLB JSON chunk");
	return json::parse(allocator, (String)raw[20:(sz)json_len])!!;
}

fn bool json_arr_contains(Object* root, String key, String want)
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

fn void ensure_clean_dir(String dir_path) => @pool()
{
	Path p = path::new(tmem, dir_path)!!;
	if (path::exists(p)) (void)path::rmtree(p);
	path::mkdir(p, recursive: true)!!;
}

fn void remove_dir_quiet(String dir_path) => @pool()
{
	if (try p = path::new(tmem, dir_path))
	{
		if (path::exists(p)) (void)path::rmtree(p);
	}
}

module kiln::image_ktx_import_test @test;

import std::collections::object;
import std::core::mem;
import std::core::test;
import std::io::file;
import std::math;
import gltf;
import image;
import ktx::basis;
import mcp;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::preview;
import kiln::server;
import kiln::tex;
import kiln_image_ktx_import_helpers;

fn void test_decode_png_ktx2_etc1s_uastc_vk_and_layers()
{
	// 1. Single-layer ETC1S KTX2 (passthrough captured)
	char[] etc1s = kiln_image_ktx_import_helpers::make_single_layer_ktx2(mem, basis::ETC1S, 8, 8, 220, 40, 30, 255, true);
	defer alloc::free(mem, etc1s);
	test::eq(tex::is_ktx2_bytes(etc1s), true);
	test::eq(tex::is_passthrough_ktx2(etc1s), true);

	TexImage img_etc = tex::decode_tex_image_bytes(etc1s, 0, mem)!!;
	defer img_etc.free();
	test::eq(img_etc.width, 8u);
	test::eq(img_etc.height, 8u);
	test::eq(img_etc.raw_ktx2.len, etc1s.len);
	test::gt((int)img_etc.rgba[0], 180);
	test::lt((int)img_etc.rgba[1], 80);

	// 2. Single-layer UASTC+Zstd KTX2 (passthrough captured)
	char[] uastc = kiln_image_ktx_import_helpers::make_single_layer_ktx2(mem, basis::UASTC_4X4, 8, 8, 30, 210, 60, 255, true);
	defer alloc::free(mem, uastc);
	TexImage img_uastc = tex::decode_tex_image_bytes(uastc, 0, mem)!!;
	defer img_uastc.free();
	test::eq(img_uastc.raw_ktx2.len, uastc.len);
	test::gt((int)img_uastc.rgba[1], 180);
	test::lt((int)img_uastc.rgba[0], 70);

	// 3. VkFormat RGBA8 KTX2 (decoded via container+codec; NOT Basis passthrough)
	char[] vk_blob = kiln_image_ktx_import_helpers::make_vk_rgba8_ktx2(mem, 4, 4, 40, 90, 235, 200);
	defer alloc::free(mem, vk_blob);
	test::eq(tex::is_passthrough_ktx2(vk_blob), false);
	TexImage img_vk = tex::decode_tex_image_bytes(vk_blob, 0, mem)!!;
	defer img_vk.free();
	test::eq(img_vk.raw_ktx2.len, (sz)0);
	test::eq(img_vk.rgba[0], (char)40);
	test::eq(img_vk.rgba[1], (char)90);
	test::eq(img_vk.rgba[2], (char)235);
	test::eq(img_vk.rgba[3], (char)200);

	// 4. Two-layer UASTC+Zstd KTX2 with `three.layers` KVD metadata
	char[] packed = kiln_image_ktx_import_helpers::make_two_layer_three_ktx2(
		mem, 8, 8, { 210, 80, 40, 64 }, { 192, 128, 224, 180 });
	defer alloc::free(mem, packed);
	test::eq(tex::is_passthrough_ktx2(packed), false);

	TexImage l0 = tex::decode_tex_image_bytes(packed, 0, mem)!!;
	defer l0.free();
	TexImage l1 = tex::decode_tex_image_bytes(packed, 1, mem)!!;
	defer l1.free();
	test::eq(l0.raw_ktx2.len, (sz)0);
	test::eq(l1.raw_ktx2.len, (sz)0);
	test::gt((int)l0.rgba[0], 170);
	test::lt((int)l0.rgba[3], 100);
	test::gt((int)l1.rgba[2], 190);
	test::gt((int)l1.rgba[3], 145);

	// Out-of-range layer & corrupt inputs fail cleanly.
	test::@error(tex::decode_tex_image_bytes(packed, 2, mem), tex::IMG_LAYER_OUT_OF_RANGE);
	char[16] garbage = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
	test::@error(tex::decode_tex_image_bytes(garbage[..], 0, mem), tex::IMG_UNSUPPORTED_FORMAT);

	// KVD metadata parsing (standard & reordered tokens)
	String kv = tex::read_ktx2_kv_string(packed, "three.layers", mem)!!;
	defer alloc::free(mem, kv);
	KtxLayerLayout lay = tex::parse_three_layers_layout(kv);
	test::eq(lay.valid, true);
	test::eq(lay.albedo.valid, true);
	test::eq(lay.albedo.layer, 0u);
	test::eq(lay.albedo_has_alpha, false);
	test::eq(lay.height.valid, true);
	test::eq(lay.height.layer, 0u);
	test::eq(lay.height.chan, 4);
	test::eq(lay.normal.valid, true);
	test::eq(lay.normal.layer, 1u);
	test::eq(lay.rough.valid, true);
	test::eq(lay.rough.layer, 1u);
	test::eq(lay.rough.chan, 4);

	KtxLayerLayout lay_alpha = tex::parse_three_layers_layout("srgb rgba=basecolor; linear rgb=orm");
	test::eq(lay_alpha.valid, true);
	test::eq(lay_alpha.albedo_has_alpha, true);
	test::eq(lay_alpha.orm.valid, true);
	test::eq(lay_alpha.orm.layer, 1u);
}

fn void test_image_nodes_ktx2_normal_flip_and_string_vars()
{
	String dir = "/tmp/kiln_img_nodes_ktx_test";
	kiln_image_ktx_import_helpers::ensure_clean_dir(dir);
	defer kiln_image_ktx_import_helpers::remove_dir_quiet(dir);

	// 2-layer KTX2: layer 0 = warm orange, layer 1 = tilted normal (128, 220, 210, 180)
	String pack_path = "/tmp/kiln_img_nodes_ktx_test/pack.ktx2";
	char[] packed = kiln_image_ktx_import_helpers::make_two_layer_three_ktx2(
		mem, 8, 8, { 230, 110, 30, 255 }, { 128, 220, 210, 180 });
	defer alloc::free(mem, packed);
	file::save(pack_path, packed)!!;

	// Use script-scope string variable + image_color + image_gray + image_normal (flip_y=false and true).
	String src =
		"tex_file = \"pack.ktx2\"\n"
		"material m_gl {\n"
		"    c = image_color(tex_file, mode=\"uv\", layer=0)\n"
		"    r = image_gray(tex_file, channel=\"a\", mode=\"uv\", layer=1)\n"
		"    n = image_normal(tex_file, mode=\"uv\", layer=1, flip_y=false)\n"
		"    pbr(color=c, rough=r, normal=n)\n"
		"}\n"
		"material m_dx {\n"
		"    c = image_color(tex_file, mode=\"uv\", layer=0)\n"
		"    n = image_normal(tex_file, mode=\"uv\", layer=1, flip_y=true)\n"
		"    pbr(color=c, rough=0.5, normal=n)\n"
		"}\n"
		"box_a = box(1) | mat(m_gl)\n"
		"box_b = box(1) | move(2, 0, 0) | mat(m_dx)\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	ev.set_base_dir(dir);
	lang::EvalResult ev_res = ev.eval(src);
	defer ev_res.free();
	assert(ev_res.ok, "Eval failed");

	MatId id_gl = ev.scene.find_material("m_gl")!!;
	MatId id_dx = ev.scene.find_material("m_dx")!!;
	TexProgram* p_gl = ev.tex_programs.get_ref(id_gl)!!;
	TexProgram* p_dx = ev.tex_programs.get_ref(id_dx)!!;

	test::eq(p_gl.uses_normal_map, true);
	test::eq(p_gl.uses_uv_images, true);
	// Same file at layers 0 and 1 => 2 unique `(path, layer)` entries (layer 1 shared by image_gray + image_normal).
	test::eq(p_gl.images.len(), (sz)2);

	EvalCtx ctx = { .pos = { 0.5f, 0.5f, 0.5f }, .normal = { 0, 1, 0 }, .u = 0.5f, .v = 0.5f };
	PbrSample s_gl = p_gl.eval(&ctx);
	PbrSample s_dx = p_dx.eval(&ctx);
	test::eq(s_gl.has_tangent_normal, true);
	test::eq(s_dx.has_tangent_normal, true);
	// Layer 1 green = 220 (> 128 => positive tangent Y); flip_y=true negates tangent Y.
	test::gt(s_gl.tangent_normal.y, 0.4f);
	test::lt(s_dx.tangent_normal.y, -0.4f);
	test::gt(s_gl.roughness, 0.55f);

	// Sandbox enforcement for image_normal and load_mat (absolute & traversal paths rejected).
	String[3] bad_scripts = {
		"material bad1 { n = image_normal(\"/tmp/kiln_img_nodes_ktx_test/pack.ktx2\"); pbr(color=\"#888\", normal=n) }",
		"material bad2 = load_mat(\"../kiln_img_nodes_ktx_test\")",
		"material bad3 = load_mat(\"/tmp/kiln_img_nodes_ktx_test/pack.ktx2\")",
	};
	DString err;
	err.init(mem);
	defer err.free();
	foreach (bsrc : bad_scripts)
	{
		lang::Program bast = lang::parse_program(bsrc, mem, &err)!!;
		defer bast.free();
		lang::ExprId mat_expr = lang::NO_EXPR;
		foreach (&st : bast.stmts)
		{
			if (st.kind == MATERIAL) { mat_expr = st.material.value; break; }
		}
		TexProgram? res = tex::compile_tex_program(&bast, mat_expr, {}, mem, &err, dir, dir);
		test::@error(res, tex::TEX_COMPILE_ERROR);
	}
}

fn void test_load_mat_single_explicit_folder_and_passthrough()
{
	String dir = "/tmp/kiln_load_mat_folder_test";
	kiln_image_ktx_import_helpers::ensure_clean_dir(dir);
	defer kiln_image_ktx_import_helpers::remove_dir_quiet(dir);

	String mat_dir = "/tmp/kiln_load_mat_folder_test/trim_pack";
	kiln_image_ktx_import_helpers::ensure_clean_dir(mat_dir);

	// Single PNG albedo test file
	kiln_image_ktx_import_helpers::write_solid_png("/tmp/kiln_load_mat_folder_test/plain.png", 8, 8, 190, 60, 40, 255);
	// Folder with both basecolor.png (blue) and basecolor.ktx2 (red) + normal.ktx2 + orm.ktx2:
	// `.ktx2` MUST take precedence over `.png` and pass through byte-for-byte verbatim!
	kiln_image_ktx_import_helpers::write_solid_png("/tmp/kiln_load_mat_folder_test/trim_pack/basecolor.png", 8, 8, 20, 40, 230, 255);
	char[] ktx_albedo = kiln_image_ktx_import_helpers::make_single_layer_ktx2(mem, basis::UASTC_4X4, 8, 8, 220, 50, 35, 255, true);
	defer alloc::free(mem, ktx_albedo);
	char[] ktx_normal = kiln_image_ktx_import_helpers::make_single_layer_ktx2(mem, basis::UASTC_4X4, 8, 8, 128, 190, 235, 255, false);
	defer alloc::free(mem, ktx_normal);
	char[] ktx_orm = kiln_image_ktx_import_helpers::make_single_layer_ktx2(mem, basis::UASTC_4X4, 8, 8, 240, 100, 210, 255, false);
	defer alloc::free(mem, ktx_orm);
	file::save("/tmp/kiln_load_mat_folder_test/trim_pack/basecolor.ktx2", ktx_albedo)!!;
	file::save("/tmp/kiln_load_mat_folder_test/trim_pack/normal.ktx2", ktx_normal)!!;
	file::save("/tmp/kiln_load_mat_folder_test/trim_pack/orm.ktx2", ktx_orm)!!;

	String src =
		"material m_single = load_mat(\"plain.png\", rough=0.72, metal=0.15, double_sided=true)\n"
		"material m_folder = load_mat(\"trim_pack\", normal_strength=1.5)\n"
		"material m_override = load_mat(\"trim_pack\", rough=0.82)\n"
		"a = box(1) | mat(m_single)\n"
		"b = box(1) | move(2, 0, 0) | mat(m_folder)\n"
		"c = box(1) | move(4, 0, 0) | mat(m_folder)\n"
		"d = box(1) | move(6, 0, 0) | mat(m_override)\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	ev.set_base_dir(dir);
	lang::EvalResult ev_res = ev.eval(src);
	defer ev_res.free();
	assert(ev_res.ok, "Eval failed");

	test::eq(tex::scene_has_direct_textures(&ev.scene, &ev.tex_programs), true);
	MatId id_single = ev.scene.find_material("m_single")!!;
	MatId id_folder = ev.scene.find_material("m_folder")!!;
	MatId id_override = ev.scene.find_material("m_override")!!;
	test::eq(ev.scene.materials[(sz)id_single].double_sided, true);

	BakedScene baked = tex::build_direct_scene(&ev.scene, &ev.tex_programs, {}, mem)!!;
	defer baked.free();

	// 1. Single PNG material omits dummy normal & ORM maps and stores scalar rough/metal factors.
	BakedPbrTextures* t_single = baked.find_shared_texture(id_single)!!;
	test::eq(t_single.omit_normal, true);
	test::eq(t_single.omit_orm, true);
	test::eq_approx(t_single.direct_roughness, 0.72, delta: 1e-3);
	test::eq_approx(t_single.direct_metallic, 0.15, delta: 1e-3);

	// 2. Folder auto-discovery preferred `.ktx2` over `.png` and captured raw KTX2 bytes verbatim.
	BakedPbrTextures* t_folder = baked.find_shared_texture(id_folder)!!;
	test::eq(t_folder.raw_albedo_ktx2.len, ktx_albedo.len);
	test::eq(t_folder.raw_normal_ktx2.len, ktx_normal.len);
	test::eq(t_folder.raw_orm_ktx2.len, ktx_orm.len);
	test::eq(t_folder.raw_albedo_ktx2 == ktx_albedo, true);
	test::eq(t_folder.raw_normal_ktx2 == ktx_normal, true);
	test::eq(t_folder.raw_orm_ktx2 == ktx_orm, true);
	test::eq_approx(t_folder.direct_normal_scale, 1.5, delta: 1e-3);

	// 3. Folder + scalar rough=0.82 override unpacked ORM cleanly (R=AO ~240, G=rough ~209, B=metal ~210) and dropped raw ORM passthrough.
	BakedPbrTextures* t_over = baked.find_shared_texture(id_override)!!;
	test::eq(t_over.raw_orm_ktx2.len, (sz)0);
	test::eq(t_over.omit_orm, false);
	test::gt((int)t_over.orm_rgb[0], 200);
	test::eq_approx((double)t_over.orm_rgb[1] / 255.0, 0.82, delta: 0.03);
	test::gt((int)t_over.orm_rgb[2], 170);

	// 4. Export `.glb` with default options: passthrough KTX2 verbatim + deduplicated shared material across b & c!
	String glb_pass = "/tmp/kiln_load_mat_folder_test/pass.glb";
	GlbExportStats st = glb::export_glb(&ev.scene, glb_pass, { .baked = &baked })!!;
	test::eq(st.materials, (sz)3); // m_single, m_folder (shared by b & c), m_override

	Object* root = kiln_image_ktx_import_helpers::parse_glb_json_root(glb_pass, mem);
	defer root.free();
	test::eq(kiln_image_ktx_import_helpers::json_arr_contains(root, "extensionsUsed", "KHR_texture_basisu"), true);

	gltf::GltfStream stream = gltf::open(glb_pass)!!;
	defer stream.close();
	stream.load_all_buffers()!!;
	stream.load_all_images()!!;
	test::eq(stream.gltf.materials.len(), (sz)3);
	// Parts b (mesh 1) and c (mesh 2) MUST reference the exact same glTF material index!
	sz mat_a = stream.gltf.meshes[0].primitives[0].attributes["material"]!!;
	sz mat_b = stream.gltf.meshes[1].primitives[0].attributes["material"]!!;
	sz mat_c = stream.gltf.meshes[2].primitives[0].attributes["material"]!!;
	test::eq(mat_b, mat_c);
	// m_single omits normal & metallicRoughness textures, keeps doubleSided=true and scalar roughness/metallic!
	gltf::Material* gm_single = &stream.gltf.materials[mat_a];
	test::eq(gm_single.doubleSided, true);
	test::ge(gm_single.baseColorTexture.source, 0);
	test::lt(gm_single.normalTexture.source, 0);
	test::lt(gm_single.metallicRoughnessTexture.source, 0);
	test::eq_approx(gm_single.roughnessFactor, 0.72, delta: 1e-3);
	test::eq_approx(gm_single.metallicFactor, 0.15, delta: 1e-3);

	// Verify verbatim byte-for-byte match of `ktx_albedo`, `ktx_normal`, and `ktx_orm` on `m_folder`!
	gltf::Material* gm_folder = &stream.gltf.materials[mat_b];
	test::ge(gm_folder.baseColorTexture.source, 0);
	test::ge(gm_folder.normalTexture.source, 0);
	test::ge(gm_folder.metallicRoughnessTexture.source, 0);
	char[] out_alb = stream.get_image_data((uint)gm_folder.baseColorTexture.source)!!;
	char[] out_nrm = stream.get_image_data((uint)gm_folder.normalTexture.source)!!;
	char[] out_orm = stream.get_image_data((uint)gm_folder.metallicRoughnessTexture.source)!!;
	test::eq(out_alb.len, ktx_albedo.len);
	test::eq(out_alb == ktx_albedo, true);
	test::eq(out_nrm.len, ktx_normal.len);
	test::eq(out_nrm == ktx_normal, true);
	test::eq(out_orm.len, ktx_orm.len);
	test::eq(out_orm == ktx_orm, true);

	// 5. Explicit `--textures png` (`disable_ktx_passthrough: true`) re-encodes everything as PNG (no KHR_texture_basisu).
	String glb_png = "/tmp/kiln_load_mat_folder_test/forced_png.glb";
	glb::export_glb(&ev.scene, glb_png, { .baked = &baked, .texture_format = PNG, .disable_ktx_passthrough = true })!!;
	Object* root_png = kiln_image_ktx_import_helpers::parse_glb_json_root(glb_png, mem);
	defer root_png.free();
	test::eq(kiln_image_ktx_import_helpers::json_arr_contains(root_png, "extensionsUsed", "KHR_texture_basisu"), false);
}

fn void test_load_mat_three_layers_ktx2_and_procedural_atlas_bake()
{
	String dir = "/tmp/kiln_load_mat_layers_atlas_test";
	kiln_image_ktx_import_helpers::ensure_clean_dir(dir);
	defer kiln_image_ktx_import_helpers::remove_dir_quiet(dir);

	// 2-layer `three.layers` KTX2 pack: layer 0 has warm roof-tile red + height=64 in alpha (NOT transparency!),
	// layer 1 has tilted tangent normal (180, 128, 235) + roughness=195 in alpha.
	char[] roof_pack = kiln_image_ktx_import_helpers::make_two_layer_three_ktx2(
		mem, 16, 16, { 195, 75, 45, 64 }, { 180, 128, 235, 195 });
	defer alloc::free(mem, roof_pack);
	file::save("/tmp/kiln_load_mat_layers_atlas_test/roof.ktx2", roof_pack)!!;

	String src =
		"material roof_direct = load_mat(\"roof.ktx2\", uv_scale=2.0)\n"
		"material roof_moss = load_mat(\"roof.ktx2\", uv_scale=2.0)\n"
		"  | layer(color=\"#3a6a2a\", rough=0.92, metal=0.0, mask=step(0.5, ny))\n"
		"material roof_baked_only = load_mat(\"roof.ktx2\", tileable=false)\n"
		"wall_a = box(1.2, 1.0, 1.2) | ground() | mat(roof_direct)\n"
		"wall_b = box(1.2, 1.0, 1.2) | move(1.6, 0, 0) | ground() | mat(roof_moss)\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	ev.set_base_dir(dir);
	lang::EvalResult ev_res = ev.eval(src);
	defer ev_res.free();
	assert(ev_res.ok, "Eval failed");

	MatId id_direct = ev.scene.find_material("roof_direct")!!;
	MatId id_moss = ev.scene.find_material("roof_moss")!!;
	MatId id_baked = ev.scene.find_material("roof_baked_only")!!;
	test::eq(ev.tex_programs.get_ref(id_direct)!!.direct.enabled, true);
	test::eq(ev.tex_programs.get_ref(id_moss)!!.direct.enabled, false);
	test::eq(ev.tex_programs.get_ref(id_moss)!!.tileable, false);
	test::eq(ev.tex_programs.get_ref(id_baked)!!.direct.enabled, false);
	test::eq(ev.tex_programs.get_ref(id_baked)!!.tileable, false);

	// 1. Direct fast path exports `roof_direct` as OPAQUE (alpha=255 despite layer 0 height=64) with unpacked normal + ORM!
	BakedScene direct_sc = tex::build_direct_scene(&ev.scene, &ev.tex_programs, {}, mem)!!;
	defer direct_sc.free();
	BakedPbrTextures* t_dir = direct_sc.find_shared_texture(id_direct)!!;
	test::eq(t_dir.albedo_rgba[3], (char)255);
	test::eq(t_dir.omit_normal, false);
	test::eq(t_dir.omit_orm, false);
	test::gt((int)t_dir.normal_rgb[0], 150);
	test::gt((int)t_dir.orm_rgb[1], 160);

	// Direct scene renders cleanly in shaded, normal, and roughness preview channels.
	image::Image img_shaded = preview::render_scene_image(
		&ev.scene, { .width = 128, .height = 128, .view = ISO, .channel = SHADED, .baked = &direct_sc }, mem)!!;
	defer img_shaded.free();
	image::Image img_norm = preview::render_scene_image(
		&ev.scene, { .width = 128, .height = 128, .view = ISO, .channel = NORMAL, .baked = &direct_sc }, mem)!!;
	defer img_norm.free();
	test::eq(img_shaded.width, 128u);
	test::eq(img_norm.width, 128u);

	// 2. Shared `--atlas` bake across `wall_a` (direct roof) + `wall_b` (procedural mossy roof) -> 1 atlas material!
	SceneBakeOptions atlas_opts = {
		.bake = { .res = 64, .disable_ao = true },
		.single_atlas = true,
	};
	BakedScene atlas_sc = tex::bake_scene(&ev.scene, &ev.tex_programs, atlas_opts, null, mem)!!;
	defer atlas_sc.free();
	test::eq(atlas_sc.has_shared_atlas, true);
	test::eq(atlas_sc.shared_atlas.width, 64u);

	// Verify the atlas captured both non-flat reprojected normals AND green moss + red roof albedo texels.
	bool saw_nonflat_normal = false;
	bool saw_green_moss = false;
	bool saw_red_roof = false;
	sz px_n = (sz)atlas_sc.shared_atlas.width * (sz)atlas_sc.shared_atlas.height;
	for (sz i = 0; i < px_n; i++)
	{
		int nr = (int)atlas_sc.shared_atlas.normal_rgb[i * 3 + 0];
		int ng = (int)atlas_sc.shared_atlas.normal_rgb[i * 3 + 1];
		if (math::abs(nr - 128) > 20 || math::abs(ng - 128) > 20) saw_nonflat_normal = true;
		int ar = (int)atlas_sc.shared_atlas.albedo_rgba[i * 4 + 0];
		int ag = (int)atlas_sc.shared_atlas.albedo_rgba[i * 4 + 1];
		int ab = (int)atlas_sc.shared_atlas.albedo_rgba[i * 4 + 2];
		if (ag > ar + 20 && ag > ab + 10) saw_green_moss = true;
		if (ar > ag + 50 && ar > ab + 50) saw_red_roof = true;
	}
	test::eq(saw_nonflat_normal, true);
	test::eq(saw_green_moss, true);
	test::eq(saw_red_roof, true);

	String glb_atlas = "/tmp/kiln_load_mat_layers_atlas_test/atlas.glb";
	GlbExportStats ast = glb::export_glb(&ev.scene, glb_atlas, { .baked = &atlas_sc })!!;
	test::eq(ast.materials, (sz)1);
	test::eq(ast.nodes, (sz)2);
}

fn void test_image_ktx_import_zero_leaks()
{
	String dir = "/tmp/kiln_img_ktx_leak_test";
	kiln_image_ktx_import_helpers::ensure_clean_dir(dir);
	defer kiln_image_ktx_import_helpers::remove_dir_quiet(dir);

	char[] ktx_col = kiln_image_ktx_import_helpers::make_single_layer_ktx2(mem, basis::UASTC_4X4, 8, 8, 200, 140, 80, 255, true);
	defer alloc::free(mem, ktx_col);
	char[] ktx_nrm = kiln_image_ktx_import_helpers::make_single_layer_ktx2(mem, basis::UASTC_4X4, 8, 8, 128, 180, 240, 255, false);
	defer alloc::free(mem, ktx_nrm);
	file::save("/tmp/kiln_img_ktx_leak_test/basecolor.ktx2", ktx_col)!!;
	file::save("/tmp/kiln_img_ktx_leak_test/normal.ktx2", ktx_nrm)!!;

	String src =
		"material m_dir = load_mat(\".\")\n"
		"material m_lay = load_mat(\".\") | layer(color=\"#336633\", rough=0.85, mask=step(0.5, by))\n"
		"p1 = box(1) | mat(m_dir)\n"
		"p2 = box(1) | move(1.5, 0, 0) | mat(m_lay)\n";

	TrackingAllocator ta;
	ta.init(mem);
	defer ta.free();
	{
		lang::Evaluator ev;
		ev.init(&ta);
		defer ev.free();
		ev.set_base_dir(dir);
		lang::EvalResult ev_res = ev.eval(src);
		defer ev_res.free();
		assert(ev_res.ok, "Eval failed");

		// Clone & free a TexProgram carrying raw_ktx2 buffers.
		MatId mid = ev.scene.find_material("m_dir")!!;
		TexProgram cloned = ev.tex_programs.get_ref(mid)!!.clone(&ta);
		defer cloned.free();

		BakedScene direct_sc = tex::build_direct_scene(&ev.scene, &ev.tex_programs, {}, &ta)!!;
		defer direct_sc.free();
		glb::export_glb(&ev.scene, "/tmp/kiln_img_ktx_leak_test/direct.glb", { .baked = &direct_sc })!!;

		image::Image pimg = preview::render_scene_image(
			&ev.scene, { .width = 64, .height = 64, .view = ISO, .channel = SHADED, .baked = &direct_sc }, &ta)!!;
		defer pimg.free();

		BakedScene baked_sc = tex::bake_scene(
			&ev.scene, &ev.tex_programs, { .bake = { .res = 32, .disable_ao = true }, .single_atlas = true }, null, &ta)!!;
		defer baked_sc.free();
		glb::export_glb(&ev.scene, "/tmp/kiln_img_ktx_leak_test/atlas.glb", { .baked = &baked_sc })!!;
	}
	test::eq(ta.allocated(), (sz)0);
}

fn void test_normal_rnm_combine_explicit_maps_image_stage_and_mcp_direct()
{
	String dir = "/tmp/kiln_img_rnm_mcp_test";
	kiln_image_ktx_import_helpers::ensure_clean_dir(dir);
	defer kiln_image_ktx_import_helpers::remove_dir_quiet(dir);

	// Author explicit individual PNG/KTX2 maps.
	kiln_image_ktx_import_helpers::write_solid_png("/tmp/kiln_img_rnm_mcp_test/alb.png", 8, 8, 180, 120, 60, 255);
	kiln_image_ktx_import_helpers::write_solid_png("/tmp/kiln_img_rnm_mcp_test/nrm.png", 8, 8, 196, 128, 224, 255);
	kiln_image_ktx_import_helpers::write_solid_png("/tmp/kiln_img_rnm_mcp_test/rgh.png", 8, 8, 160, 160, 160, 255);
	kiln_image_ktx_import_helpers::write_solid_png("/tmp/kiln_img_rnm_mcp_test/met.png", 8, 8, 200, 200, 200, 255);
	kiln_image_ktx_import_helpers::write_solid_png("/tmp/kiln_img_rnm_mcp_test/ao.png",  8, 8, 220, 220, 220, 255);
	kiln_image_ktx_import_helpers::write_solid_png("/tmp/kiln_img_rnm_mcp_test/emi.png", 8, 8, 255, 80,  20,  255);

	char[] ktx_pass = kiln_image_ktx_import_helpers::make_single_layer_ktx2(mem, basis::UASTC_4X4, 8, 8, 90, 160, 210, 255, true);
	defer alloc::free(mem, ktx_pass);
	file::save("/tmp/kiln_img_rnm_mcp_test/direct.ktx2", ktx_pass)!!;

	char[] two_layer = kiln_image_ktx_import_helpers::make_two_layer_three_ktx2(
		mem, 8, 8, { 220, 40, 40, 255 }, { 40, 220, 60, 255 });
	defer alloc::free(mem, two_layer);
	file::save("/tmp/kiln_img_rnm_mcp_test/two.ktx2", two_layer)!!;

	// 1. Explicit maps + piped `double_sided()`, RNM normal + procedural height/detail, and `image(..., mode="uv", layer=1)`.
	String src =
		"material m_explicit = load_mat(albedo=\"alb.png\", normal=\"nrm.png\", rough=\"rgh.png\", metal=\"met.png\", ao=\"ao.png\", emissive=\"emi.png\", emissive_strength=2.0) | double_sided(true)\n"
		"material m_rnm {\n"
		"    n = image_normal(\"nrm.png\", mode=\"uv\")\n"
		"    pbr(color=\"#aaaaaa\", rough=0.4, normal=n, height=0.25 * sin(u * 12.566), detail=0.15 * cos(v * 25.132))\n"
		"      | layer(color=\"#888888\", normal=image_normal(\"nrm.png\", mode=\"uv\", flip_y=true), mask=step(0.75, u))\n"
		"}\n"
		"material m_img_stage = pbr(\"#222222\", rough=0.5) | image(\"two.ktx2\", mode=\"uv\", layer=1, strength=1.0)\n"
		"a = box(1) | mat(m_explicit)\n"
		"b = plane(1, 1) | mat(m_rnm)\n"
		"c = box(1) | move(2, 0, 0) | mat(m_img_stage)\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	ev.set_base_dir(dir);
	lang::EvalResult er = ev.eval(src);
	defer er.free();
	assert(er.ok, "Eval failed: %s", er.error);

	MatId id_exp = ev.scene.find_material("m_explicit")!!;
	MatId id_rnm = ev.scene.find_material("m_rnm")!!;
	MatId id_img = ev.scene.find_material("m_img_stage")!!;
	test::eq(ev.scene.materials[(sz)id_exp].double_sided, true);
	test::eq(ev.tex_programs.get_ref(id_exp)!!.direct.enabled, true);

	// Verify `image("two.ktx2", mode="uv", layer=1)` sampled layer 1 (bright green) rather than layer 0 (red).
	EvalCtx ctx = { .pos = { 0.5f, 0.5f, 0.5f }, .normal = { 0, 1, 0 }, .u = 0.5f, .v = 0.5f };
	PbrSample simg = ev.tex_programs.get_ref(id_img)!!.eval(&ctx);
	test::gt(simg.albedo.y, 0.5f);
	test::lt(simg.albedo.x, 0.2f);

	// Bake `m_rnm` and confirm authored normal + procedural height/detail RNM produced non-uniform tilted normals.
	BakedScene b_rnm = tex::bake_scene(
		&ev.scene, &ev.tex_programs, { .bake = { .res = 32, .disable_ao = true }, .part_name = "b" }, null, mem)!!;
	defer b_rnm.free();
	BakedPbrTextures* t_rnm = b_rnm.find_texture_for(&b_rnm.parts[0], id_rnm);
	assert(t_rnm != null, "Expected baked texture for m_rnm");
	int min_nx = 255;
	int max_nx = 0;
	for (sz i = 0; i < (sz)t_rnm.width * (sz)t_rnm.height; i++)
	{
		int nx = (int)t_rnm.normal_rgb[i * 3 + 0];
		if (nx < min_nx) min_nx = nx;
		if (nx > max_nx) max_nx = nx;
	}
	test::gt(max_nx - min_nx, 15);

	// Verify explicit maps direct assembly packs R=AO(220), G=rough(160), B=metal(200) and emissive.
	BakedScene b_exp = tex::build_direct_scene(&ev.scene, &ev.tex_programs, { .part_name = "a" }, mem)!!;
	defer b_exp.free();
	BakedPbrTextures* t_exp = b_exp.find_shared_texture(id_exp)!!;
	test::eq(t_exp.omit_orm, false);
	test::eq(t_exp.omit_normal, false);
	test::eq(t_exp.has_emissive, true);
	test::eq_approx(t_exp.emissive_strength, 2.0, delta: 1e-3);
	test::eq(t_exp.orm_rgb[0], (char)220);
	test::eq(t_exp.orm_rgb[1], (char)160);
	test::eq(t_exp.orm_rgb[2], (char)200);

	// 2. MCP `eval` + `export` with `bake_res: 0` automatically exports direct passthrough KTX2,
	//    and respects `textures: "png"` override!
	lang::Evaluator mcp_ev;
	mcp_ev.init(mem);
	defer mcp_ev.free();
	mcp_ev.set_base_dir(dir);

	server::ServerHost host = { .evaluator = &mcp_ev };
	mcp::Server srv = server::new_mcp_server(&host);

	String eval_resp_s = srv.handle_message(
		`{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"material sky = load_mat(\"direct.ktx2\")\nbox_part = box(1) | mat(sky)","preview":true,"bake_res":0}}}`
	);
	defer alloc::free(mem, eval_resp_s);
	assert(eval_resp_s.contains(`"image/png"`) && !eval_resp_s.contains(`"isError":true`),
		"MCP eval direct preview failed");

	String glb_mcp_pass = "/tmp/kiln_img_rnm_mcp_test/mcp_pass.glb";
	String exp_pass_s = srv.handle_message(
		`{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"export","arguments":{`
		`"path":"/tmp/kiln_img_rnm_mcp_test/mcp_pass.glb","bake_res":0}}}`
	);
	defer alloc::free(mem, exp_pass_s);
	assert(!exp_pass_s.contains(`"error"`), "MCP direct export failed");
	Object* pass_json = kiln_image_ktx_import_helpers::parse_glb_json_root(glb_mcp_pass, mem);
	defer pass_json.free();
	test::eq(kiln_image_ktx_import_helpers::json_arr_contains(pass_json, "extensionsUsed", "KHR_texture_basisu"), true);

	String glb_mcp_png = "/tmp/kiln_img_rnm_mcp_test/mcp_png.glb";
	String exp_png_s = srv.handle_message(
		`{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"export","arguments":{`
		`"path":"/tmp/kiln_img_rnm_mcp_test/mcp_png.glb","bake_res":0,"textures":"png"}}}`
	);
	defer alloc::free(mem, exp_png_s);
	assert(!exp_png_s.contains(`"error"`), "MCP direct PNG override export failed");
	Object* png_json = kiln_image_ktx_import_helpers::parse_glb_json_root(glb_mcp_png, mem);
	defer png_json.free();
	test::eq(kiln_image_ktx_import_helpers::json_arr_contains(png_json, "extensionsUsed", "KHR_texture_basisu"), false);
}

fn void test_load_mat_alpha_mode_mask_and_direct_passthrough()
{
	String dir = "/tmp/kiln_load_mat_alpha_mode_test";
	kiln_image_ktx_import_helpers::ensure_clean_dir(dir);
	defer kiln_image_ktx_import_helpers::remove_dir_quiet(dir);

	kiln_image_ktx_import_helpers::write_solid_png("/tmp/kiln_load_mat_alpha_mode_test/leaf.png", 8, 8, 70, 130, 40, 180);

	String src =
		"material m_kw = load_mat(\"leaf.png\", double_sided=true, alpha_mode=\"mask\", alpha_cutoff=0.38)\n"
		"material m_pipe = load_mat(\"leaf.png\", double_sided=true) | alpha_mode(\"mask\") | alpha_cutoff(0.42)\n"
		"material m_op = load_mat(\"leaf.png\", alpha_mode=\"opaque\")\n"
		"a = box(1) | mat(m_kw)\n"
		"b = box(1) | move(2, 0, 0) | mat(m_pipe)\n"
		"c = box(1) | move(4, 0, 0) | mat(m_op)\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	ev.set_base_dir(dir);
	lang::EvalResult ev_res = ev.eval(src);
	defer ev_res.free();
	assert(ev_res.ok, "%s", ev_res.error);

	BakedScene baked = tex::build_direct_scene(&ev.scene, &ev.tex_programs, {}, mem)!!;
	defer baked.free();

	MatId id_kw = ev.scene.find_material("m_kw")!!;
	MatId id_pipe = ev.scene.find_material("m_pipe")!!;
	MatId id_op = ev.scene.find_material("m_op")!!;
	BakedPbrTextures* t_kw = baked.find_shared_texture(id_kw)!!;
	BakedPbrTextures* t_pipe = baked.find_shared_texture(id_pipe)!!;
	BakedPbrTextures* t_op = baked.find_shared_texture(id_op)!!;
	test::eq(t_kw.alpha_mode, mesh::AlphaMode.MASK);
	test::eq_approx(t_kw.alpha_cutoff, 0.38f, delta: 1e-4f);
	test::eq(t_pipe.alpha_mode, mesh::AlphaMode.MASK);
	test::eq_approx(t_pipe.alpha_cutoff, 0.42f, delta: 1e-4f);
	test::eq(t_op.alpha_mode, mesh::AlphaMode.OPAQUE);

	String glb_path = "/tmp/kiln_load_mat_alpha_mode_test/out.glb";
	(void)glb::export_glb(&ev.scene, glb_path, { .baked = &baked })!!;
	gltf::GltfStream s = gltf::open(glb_path)!!;
	defer s.close();

	int seen = 0;
	foreach (m : s.gltf.materials)
	{
		switch (m.name)
		{
			case "m_kw":
				test::eq(m.alphaMode, gltf::AlphaMode.MASK);
				test::eq_approx(m.alphaCutOff, 0.38f, delta: 1e-4f);
				test::eq(m.doubleSided, true);
				seen |= 1;
			case "m_pipe":
				test::eq(m.alphaMode, gltf::AlphaMode.MASK);
				test::eq_approx(m.alphaCutOff, 0.42f, delta: 1e-4f);
				test::eq(m.doubleSided, true);
				seen |= 2;
			case "m_op":
				test::eq(m.alphaMode, gltf::AlphaMode.OPAQUE);
				seen |= 4;
			default:
				break;
		}
	}
	test::eq(seen, 7);
}
