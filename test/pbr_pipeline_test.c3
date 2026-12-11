module kiln_pbr_pipeline_test_helpers;

import std::collections::map;
import std::math;
import image;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;

struct TestSceneSetup
{
	mesh::Scene scene;
	HashMap {mesh::MatId, tex::TexProgram} shaders;
	mesh::MatId crate_mat;
	mesh::MatId floor_mat;
}

fn void TestSceneSetup.free(&self)
{
	self.shaders.@each_entry(; entry)
	{
		entry.value.free();
	};
	self.shaders.free();
	self.scene.free();
}

fn TestSceneSetup build_crate_and_floor(Allocator allocator)
{
	TestSceneSetup out;
	out.scene.init(allocator);
	out.shaders.init(allocator);

	out.crate_mat = out.scene.upsert_material({
		.name = "crate_steel",
		.base_color = { 0.30f, 0.34f, 0.38f, 1.0f },
		.metallic = 0.20f,
		.roughness = 0.45f,
	});
	out.floor_mat = out.scene.upsert_material({
		.name = "concrete_floor",
		.base_color = { 0.58f, 0.57f, 0.54f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.85f,
	});

	mesh::PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0, allocator)!!;
	box.transform(kmath::mat4d_translate({ 0.0, 0.5, 0.0 }));
	mesh::PolyMesh crate = mesh::op_bevel_edges(&box, { .kind = ALL }, 0.06, 2, allocator)!!;
	box.free();
	crate.set_material(out.crate_mat);
	crate.pivot = { 0.0, 0.0, 0.0 };
	out.scene.set_part("crate", crate);

	mesh::PolyMesh floor = mesh::prim_plane(3.2, 3.2, 1, 1, allocator)!!;
	floor.set_material(out.floor_mat);
	floor.pivot = { 0.0, 0.0, 0.0 };
	out.scene.set_part("floor", floor);

	String shader_src =
		"material crate_steel = pbr(color=\"#4c5c42\", rough=0.46, metal=0.18)\n"
		"  | panel_lines(scale=3, width=0.04, depth=0.22)\n"
		"  | stripe(axis=by, pos=0.68, width=0.14, color=\"#e06020\", rough=0.30, metal=0.08, bump=0.05)\n"
		"  | layer(color=\"#b8c0c8\", rough=0.20, metal=0.95, bump=-0.06, mask=edge_wear)\n"
		"  | emissive(color=\"#00e5ff\", strength=2.4, mask=smoothstep(0.84, 0.92, by) * (1.0 - step(0.22, abs(bx - 0.5))))\n";

	DString err;
	err.init(allocator);
	defer err.free();

	lang::Program ast = lang::parse_program(shader_src, allocator, &err)!!;
	defer ast.free();

	lang::Stmt* stmt = ast.stmt(ast.top_stmts[0]);
	tex::TexProgram prog = tex::compile_tex_program(&ast, stmt.material.value, {}, allocator, &err)!!;
	out.shaders[out.crate_mat] = prog;

	return out;
}

fn bool is_studio_bg(Image* img, uint x, uint y)
{
	sz bpp = img.bytes_per_pixel();
	sz off = ((sz)y * (sz)img.width + (sz)x) * bpp;
	int r = (int)img.pixels[off + 0];
	int g = (int)img.pixels[off + 1];
	int b = (int)img.pixels[off + 2];
	return r >= 34 && r <= 60 && g >= 38 && g <= 67 && b >= 46 && b <= 80 && (b > r);
}

fn sz count_distinct_pixels(Image* a, Image* b, int threshold = 6)
{
	assert(a.width == b.width && a.height == b.height, "Image dimensions must match");
	sz bpp = a.bytes_per_pixel();
	sz total = (sz)a.width * (sz)a.height;
	sz diff = 0;
	for (sz i = 0; i < total; i++)
	{
		sz o = i * bpp;
		int dr = math::abs((int)a.pixels[o + 0] - (int)b.pixels[o + 0]);
		int dg = math::abs((int)a.pixels[o + 1] - (int)b.pixels[o + 1]);
		int db = math::abs((int)a.pixels[o + 2] - (int)b.pixels[o + 2]);
		if (dr + dg + db >= threshold) diff++;
	}
	return diff;
}

module kiln_pbr_pipeline_test @test;

import std::collections::map;
import std::core::test;
import std::io::file;
import std::io::path;
import std::math;
import gltf;
import image;
import image::png;
import kiln::glb;
import kiln::kmath;
import kiln::mesh;
import kiln::preview;
import kiln::tex;
import kiln_pbr_pipeline_test_helpers;

fn void test_bake_scene_cache_and_maps_io()
{
	TestSceneSetup setup = kiln_pbr_pipeline_test_helpers::build_crate_and_floor(mem);
	defer setup.free();

	tex::BakeCache cache;
	cache.init(mem);
	defer cache.free();

	tex::SceneBakeOptions opts = {
		.bake = { .res = 128, .ao_samples = 16 },
	};

	tex::BakedScene baked1 = tex::bake_scene(&setup.scene, &setup.shaders, opts, &cache, mem)!!;
	defer baked1.free();

	test::eq(baked1.merged, false);
	test::eq(baked1.parts.len(), (sz)2);
	test::eq(cache.misses, (sz)2);
	test::eq(cache.hits, (sz)0);
	test::eq(cache.geom_maps.len(), (sz)2);

	tex::BakedPart* crate_p = baked1.find_part("crate")!!;
	tex::BakedPart* floor_p = baked1.find_part("floor")!!;
	test::eq(crate_p.tri.uvs.len(), crate_p.tri.positions.len());
	test::eq(crate_p.tri.tangents.len(), crate_p.tri.positions.len());
	test::eq(floor_p.tri.uvs.len(), floor_p.tri.positions.len());
	test::eq(floor_p.tri.tangents.len(), floor_p.tri.positions.len());

	tex::BakedPbrTextures* crate_tex = crate_p.find_texture(setup.crate_mat)!!;
	tex::BakedPbrTextures* floor_tex = floor_p.find_texture(setup.floor_mat)!!;
	test::eq(crate_tex.width, 128u);
	test::eq(crate_tex.height, 128u);
	test::eq(crate_tex.has_emissive, true);
	test::gt(crate_tex.emissive_strength, 1.5f);
	test::eq(crate_tex.emissive_rgb.len, (sz)(128 * 128 * 3));
	test::eq(floor_tex.has_emissive, false);
	test::eq(floor_tex.emissive_rgb.len, (sz)0);

	// Cross-part contact AO on the floor directly beneath the crate must darken the center vs outer edge.
	uint floor_ao_min = 255;
	uint floor_ao_max = 0;
	for (sz i = 0; i < 128 * 128; i++)
	{
		uint ao_u8 = (uint)floor_tex.orm_rgb[i * 3 + 0];
		if (ao_u8 < floor_ao_min) floor_ao_min = ao_u8;
		if (ao_u8 > floor_ao_max) floor_ao_max = ao_u8;
	}
	test::lt(floor_ao_min, 175u);
	test::gt(floor_ao_max, 235u);

	// Second call with the same cache must hit for both parts and yield bit-identical textures.
	tex::BakedScene baked2 = tex::bake_scene(&setup.scene, &setup.shaders, opts, &cache, mem)!!;
	defer baked2.free();

	test::eq(cache.hits, (sz)2);
	test::eq(cache.misses, (sz)2);
	test::eq(cache.geom_maps.len(), (sz)2);

	tex::BakedPbrTextures* crate_tex2 = baked2.find_part("crate")!!.find_texture(setup.crate_mat)!!;
	assert(mem::equals(crate_tex.albedo_rgba, crate_tex2.albedo_rgba), "Cached bake albedo mismatch");
	assert(mem::equals(crate_tex.orm_rgb, crate_tex2.orm_rgb), "Cached bake ORM mismatch");
	assert(mem::equals(crate_tex.normal_rgb, crate_tex2.normal_rgb), "Cached bake normal mismatch");

	// Moving the floor must invalidate the occluder hash so cross-part AO re-bakes accurately.
	mesh::ScenePart* floor_scene_part = setup.scene.find_part("floor")!!;
	floor_scene_part.mesh.transform(kmath::mat4d_translate({ 0.0, -5.0, 0.0 }));

	tex::BakedScene baked3 = tex::bake_scene(&setup.scene, &setup.shaders, opts, &cache, mem)!!;
	defer baked3.free();
	test::eq(cache.misses, (sz)4);
	test::eq(cache.hits, (sz)2);

	// Write all baked scene maps to disk and verify round-trip PNG decoding.
	String map_dir = "/tmp/kiln_pbr_pipeline_maps_test";
	defer
	{
		(void)file::delete("/tmp/kiln_pbr_pipeline_maps_test/crate_crate_steel_albedo.png");
		(void)file::delete("/tmp/kiln_pbr_pipeline_maps_test/crate_crate_steel_orm.png");
		(void)file::delete("/tmp/kiln_pbr_pipeline_maps_test/crate_crate_steel_normal.png");
		(void)file::delete("/tmp/kiln_pbr_pipeline_maps_test/crate_crate_steel_emissive.png");
		(void)file::delete("/tmp/kiln_pbr_pipeline_maps_test/floor_concrete_floor_albedo.png");
		(void)file::delete("/tmp/kiln_pbr_pipeline_maps_test/floor_concrete_floor_orm.png");
		(void)file::delete("/tmp/kiln_pbr_pipeline_maps_test/floor_concrete_floor_normal.png");
		(void)file::delete("/tmp/kiln_pbr_pipeline_maps_test/floor_concrete_floor_emissive.png");
		(void)path::rmdir(map_dir);
	};

	tex::write_baked_scene_maps(&baked1, map_dir, &setup.scene)!!;
	image::Image loaded_albedo = image::png::load_file("/tmp/kiln_pbr_pipeline_maps_test/crate_crate_steel_albedo.png", mem)!!;
	defer loaded_albedo.free();
	test::eq(loaded_albedo.width, 128u);
	test::eq(loaded_albedo.height, 128u);
	assert(file::exists("/tmp/kiln_pbr_pipeline_maps_test/crate_crate_steel_emissive.png"), "Crate emissive PNG missing");
	assert(!file::exists("/tmp/kiln_pbr_pipeline_maps_test/floor_concrete_floor_emissive.png"), "Non-emissive floor should omit emissive PNG");

	// Verify lookup / missing-part error paths and skip_flat_materials option.
	test::@error(baked1.find_part("missing"), tex::BAKE_PART_NOT_FOUND);
	test::@error(crate_p.find_texture(setup.floor_mat), tex::BAKE_TEXTURE_NOT_FOUND);
	test::@error(tex::bake_scene(&setup.scene, &setup.shaders, { .part_name = "missing" }), tex::BAKE_PART_NOT_FOUND);

	tex::BakedScene skipped = tex::bake_scene(&setup.scene, &setup.shaders, {
		.bake = { .res = 64, .disable_ao = true },
		.skip_flat_materials = true,
	}, null, mem)!!;
	defer skipped.free();
	test::eq(skipped.find_part("crate")!!.textures.len(), (sz)1);
	test::eq(skipped.find_part("floor")!!.textures.len(), (sz)0);

	// Verify override_shader applies a preset across every material cleanly, and single-part bare map filenames work.
	tex::TexProgram copper = tex::tex_program_from_preset(tex::default_preset_params(WEATHERED_COPPER), mem);
	defer copper.free();
	tex::BakedScene overridden = tex::bake_scene(&setup.scene, null, {
		.bake = { .res = 64, .disable_ao = true },
		.part_name = "crate",
		.override_shader = &copper,
	}, null, mem)!!;
	defer overridden.free();
	test::eq(overridden.parts.len(), (sz)1);
	test::eq(overridden.parts[0].textures.len(), (sz)1);

	String bare_dir = "/tmp/kiln_pbr_bare_maps_test";
	defer
	{
		(void)file::delete("/tmp/kiln_pbr_bare_maps_test/albedo.png");
		(void)file::delete("/tmp/kiln_pbr_bare_maps_test/orm.png");
		(void)file::delete("/tmp/kiln_pbr_bare_maps_test/normal.png");
		(void)file::delete("/tmp/kiln_pbr_bare_maps_test/emissive.png");
		(void)path::rmdir(bare_dir);
	};
	tex::write_baked_scene_maps(&overridden, bare_dir)!!;
	assert(file::exists("/tmp/kiln_pbr_bare_maps_test/albedo.png"), "Bare albedo.png missing");
	assert(file::exists("/tmp/kiln_pbr_bare_maps_test/orm.png"), "Bare orm.png missing");
	assert(file::exists("/tmp/kiln_pbr_bare_maps_test/normal.png"), "Bare normal.png missing");
	assert(!file::exists("/tmp/kiln_pbr_bare_maps_test/emissive.png"), "Bare non-emissive should omit emissive.png");
}

fn void test_baked_glb_export_roundtrip()
{
	TestSceneSetup setup = kiln_pbr_pipeline_test_helpers::build_crate_and_floor(mem);
	defer setup.free();

	tex::BakedScene baked = tex::bake_scene(&setup.scene, &setup.shaders, {
		.bake = { .res = 128, .ao_samples = 16 },
	}, null, mem)!!;
	defer baked.free();

	String out_path = "/tmp/kiln_pbr_rt.glb";
	defer (void)file::delete(out_path);

	GlbExportStats stats = glb::export_glb(&setup.scene, out_path, { .baked = &baked })!!;
	test::eq(stats.nodes, (sz)2);
	test::eq(stats.meshes, (sz)2);
	test::eq(stats.primitives, (sz)2);
	test::eq(stats.materials, (sz)2);
	test::gt(stats.vertices, (sz)0);
	test::gt(stats.triangles, (sz)0);
	test::eq((long)stats.bytes, file::get_size(out_path)!!);

	GltfStream stream = gltf::open(out_path)!!;
	defer stream.close();
	stream.load_all_buffers()!!;
	stream.load_all_images()!!;

	test::eq(stream.gltf.nodes.len(), (sz)2);
	test::eq(stream.gltf.meshes.len(), (sz)2);
	test::eq(stream.gltf.materials.len(), (sz)2);
	test::eq(stream.gltf.samplers.len(), (sz)1);
	// Crate emits 4 textures (albedo, shared ORM, normal, emissive) + floor emits 3 = 7 total.
	test::eq(stream.gltf.textures.len(), (sz)7);
	test::eq(stream.gltf.images.len(), (sz)7);

	foreach (&mesh : stream.gltf.meshes)
	{
		test::gt(mesh.primitives.len(), (sz)0);
		foreach (&prim : mesh.primitives)
		{
			gltf::Accessor pos_acc = stream.gltf.accessors[prim.attributes["POSITION"]!!];
			gltf::Accessor norm_acc = stream.gltf.accessors[prim.attributes["NORMAL"]!!];
			gltf::Accessor uv_acc = stream.gltf.accessors[prim.attributes["TEXCOORD_0"]!!];
			gltf::Accessor tan_acc = stream.gltf.accessors[prim.attributes["TANGENT"]!!];

			test::gt(pos_acc.count, 0u);
			test::eq(norm_acc.count, pos_acc.count);
			test::eq(uv_acc.count, pos_acc.count);
			test::eq(uv_acc.type, gltf::AccessorType.VEC2);
			test::eq(tan_acc.count, pos_acc.count);
			test::eq(tan_acc.type, gltf::AccessorType.VEC4);
			test::eq(tan_acc.data_type, gltf::DataType.FLOAT);
		}
	}

	// Verify crate material PBR texture slots + shared ORM texture index + emissive.
	gltf::Material crate_gltf_mat = stream.gltf.materials[0];
	test::ge(crate_gltf_mat.baseColorTexture.source, 0);
	test::ge(crate_gltf_mat.normalTexture.source, 0);
	test::ge(crate_gltf_mat.occlusionTexture.source, 0);
	test::ge(crate_gltf_mat.metallicRoughnessTexture.source, 0);
	test::eq(crate_gltf_mat.occlusionTexture.source, crate_gltf_mat.metallicRoughnessTexture.source);
	test::ge(crate_gltf_mat.emissiveTexture.source, 0);
	test::eq_approx(crate_gltf_mat.emissiveFactor.x, 1.0f, delta: 1e-5);
	test::eq_approx(crate_gltf_mat.emissiveFactor.y, 1.0f, delta: 1e-5);
	test::eq_approx(crate_gltf_mat.emissiveFactor.z, 1.0f, delta: 1e-5);

	// Verify floor material PBR texture slots + shared ORM + no emissive.
	gltf::Material floor_gltf_mat = stream.gltf.materials[1];
	test::ge(floor_gltf_mat.baseColorTexture.source, 0);
	test::ge(floor_gltf_mat.normalTexture.source, 0);
	test::ge(floor_gltf_mat.occlusionTexture.source, 0);
	test::ge(floor_gltf_mat.metallicRoughnessTexture.source, 0);
	test::eq(floor_gltf_mat.occlusionTexture.source, floor_gltf_mat.metallicRoughnessTexture.source);
	test::eq(floor_gltf_mat.emissiveTexture.source, -1);

	// Verify every embedded image is a valid 128x128 PNG decodable by image::png::load_bytes.
	for (uint i = 0; i < (uint)stream.gltf.images.len(); i++)
	{
		test::eq(stream.gltf.images[i].mimeType, gltf::ImageType.IMAGE_PNG);
		char[] png_bytes = stream.get_image_data(i)!!;
		test::gt(png_bytes.len, (sz)32);
		image::Image decoded = image::png::load_bytes(png_bytes, mem)!!;
		defer decoded.free();
		test::eq(decoded.width, 128u);
		test::eq(decoded.height, 128u);
		// Opaque materials encode albedo as 3-channel RGB PNG.
		test::eq(decoded.format, PixelFormat.RGB);
	}

	// Verify semi-transparent baked material emits BLEND alphaMode and RGBA albedo PNG.
	mesh::Scene glass_scene;
	glass_scene.init(mem);
	defer glass_scene.free();
	mesh::MatId glass_id = glass_scene.upsert_material({
		.name = "tinted_glass",
		.base_color = { 0.3f, 0.7f, 0.9f, 0.45f },
		.roughness = 0.15f,
		.double_sided = true,
	});
	mesh::PolyMesh pane = mesh::prim_plane(1.0, 1.0, 1, 1, mem)!!;
	pane.set_material(glass_id);
	glass_scene.set_part("pane", pane);

	tex::BakedScene glass_baked = tex::bake_scene(&glass_scene, null, {
		.bake = { .res = 64, .disable_ao = true },
	}, null, mem)!!;
	defer glass_baked.free();

	String glass_path = "/tmp/kiln_pbr_glass_rt.glb";
	defer (void)file::delete(glass_path);
	(void)glb::export_glb(&glass_scene, glass_path, { .baked = &glass_baked })!!;

	GltfStream gstream = gltf::open(glass_path)!!;
	defer gstream.close();
	gstream.load_all_images()!!;
	gltf::Material gmat = gstream.gltf.materials[0];
	test::eq(gmat.alphaMode, gltf::AlphaMode.BLEND);
	test::eq(gmat.doubleSided, true);
	image::Image galb = image::png::load_bytes(gstream.get_image_data((uint)gmat.baseColorTexture.source)!!, mem)!!;
	defer galb.free();
	test::eq(galb.format, PixelFormat.RGBA);
}

fn void test_preview_shaded_and_all_debug_channels()
{
	// Verify channel parsing (case-insensitive + aliases + invalid).
	test::eq(preview::parse_channel("shaded")!!, PreviewChannel.SHADED);
	test::eq(preview::parse_channel("ALBEDO")!!, PreviewChannel.ALBEDO);
	test::eq(preview::parse_channel("Normal")!!, PreviewChannel.NORMAL);
	test::eq(preview::parse_channel("roughness")!!, PreviewChannel.ROUGHNESS);
	test::eq(preview::parse_channel("METALLIC")!!, PreviewChannel.METALLIC);
	test::eq(preview::parse_channel("ao")!!, PreviewChannel.AO);
	test::eq(preview::parse_channel("UV")!!, PreviewChannel.UV);
	test::eq(preview::parse_channel("anisotropy")!!, PreviewChannel.ANISOTROPY);
	test::eq(preview::parse_channel("specular")!!, PreviewChannel.SPECULAR);
	test::eq(preview::parse_channel("transmission")!!, PreviewChannel.TRANSMISSION);
	test::eq(preview::parse_channel("thickness")!!, PreviewChannel.THICKNESS);
	test::@error(preview::parse_channel("bogus"), preview::RENDER_INVALID_CHANNEL);
	test::@error(preview::parse_channel(""), preview::RENDER_INVALID_CHANNEL);

	TestSceneSetup setup = kiln_pbr_pipeline_test_helpers::build_crate_and_floor(mem);
	defer setup.free();

	tex::BakedScene baked = tex::bake_scene(&setup.scene, &setup.shaders, {
		.bake = { .res = 128, .ao_samples = 16 },
	}, null, mem)!!;
	defer baked.free();

	// Compare unbaked flat ISO render against baked textured + normal-mapped ISO render.
	char[] flat_png = preview::render_scene_png(&setup.scene, {
		.view = ISO,
		.width = 192,
		.height = 192,
	}, mem)!!;
	defer alloc::free(mem, flat_png);
	image::Image flat_img = image::png::load_bytes(flat_png, mem)!!;
	defer flat_img.free();

	char[] baked_iso_png = preview::render_scene_png(&setup.scene, {
		.view = ISO,
		.width = 192,
		.height = 192,
		.baked = &baked,
		.channel = SHADED,
	}, mem)!!;
	defer alloc::free(mem, baked_iso_png);
	image::Image baked_iso = image::png::load_bytes(baked_iso_png, mem)!!;
	defer baked_iso.free();
	test::eq(baked_iso.width, 192u);
	test::eq(baked_iso.height, 192u);
	test::gt(kiln_pbr_pipeline_test_helpers::count_distinct_pixels(&flat_img, &baked_iso, 10), (sz)1500);

	// Baked QUAD view renders valid 256x256 PNG with all 4 quadrants populated.
	char[] quad_png = preview::render_scene_png(&setup.scene, {
		.view = QUAD,
		.width = 256,
		.height = 256,
		.baked = &baked,
		.channel = SHADED,
	}, mem)!!;
	defer alloc::free(mem, quad_png);
	image::Image quad_img = image::png::load_bytes(quad_png, mem)!!;
	defer quad_img.free();
	test::eq(quad_img.width, 256u);
	test::eq(quad_img.height, 256u);
	uint[4] qx = { 0, 129, 0, 129 };
	uint[4] qy = { 0, 0, 129, 129 };
	for (sz q = 0; q < 4; q++)
	{
		test::eq(kiln_pbr_pipeline_test_helpers::is_studio_bg(&quad_img, qx[q] + 2, qy[q] + 2), true);
		sz q_geo = 0;
		for (uint dy = 8; dy < 118; dy++)
		{
			for (uint dx = 8; dx < 118; dx++)
			{
				if (!kiln_pbr_pipeline_test_helpers::is_studio_bg(&quad_img, qx[q] + dx, qy[q] + dy)) q_geo++;
			}
		}
		test::gt(q_geo, (sz)500);
	}

	// Render all 6 debug channels and check channel-specific properties + distinct outputs.
	PreviewChannel[6] channels = { ALBEDO, NORMAL, ROUGHNESS, METALLIC, AO, UV };
	image::Image[6] imgs;
	defer
	{
		for (sz i = 0; i < 6; i++) imgs[i].free();
	};

	for (sz ci = 0; ci < 6; ci++)
	{
		char[] png_bytes = preview::render_scene_png(&setup.scene, {
			.view = ISO,
			.width = 192,
			.height = 192,
			.part_name = "crate",
			.baked = &baked,
			.channel = channels[ci],
		}, mem)!!;
		defer alloc::free(mem, png_bytes);
		test::eq(png_bytes[0], (char)0x89);
		test::eq(png_bytes[1], 'P');
		test::eq(png_bytes[2], 'N');
		test::eq(png_bytes[3], 'G');

		imgs[ci] = image::png::load_bytes(png_bytes, mem)!!;
		test::eq(imgs[ci].width, 192u);
		test::eq(imgs[ci].height, 192u);
	}

	// ALBEDO channel must contain bright orange stripe pixels on the crate.
	sz orange_pixels = 0;
	for (uint y = 0; y < 192; y++)
	{
		for (uint x = 0; x < 192; x++)
		{
			if (kiln_pbr_pipeline_test_helpers::is_studio_bg(&imgs[0], x, y)) continue;
			sz o = ((sz)y * 192 + (sz)x) * 3;
			int r = (int)imgs[0].pixels[o + 0];
			int b = (int)imgs[0].pixels[o + 2];
			if (r > b + 80) orange_pixels++;
		}
	}
	test::gt(orange_pixels, (sz)150);

	// ROUGHNESS (2), METALLIC (3), AO (4) must output grayscale pixels with real variation.
	for (sz ci = 2; ci <= 4; ci++)
	{
		int min_v = 255;
		int max_v = 0;
		sz geo_count = 0;
		for (uint y = 0; y < 192; y++)
		{
			for (uint x = 0; x < 192; x++)
			{
				if (kiln_pbr_pipeline_test_helpers::is_studio_bg(&imgs[ci], x, y)) continue;
				sz o = ((sz)y * 192 + (sz)x) * 3;
				int r = (int)imgs[ci].pixels[o + 0];
				int g = (int)imgs[ci].pixels[o + 1];
				int b = (int)imgs[ci].pixels[o + 2];
				test::eq(r, g);
				test::eq(g, b);
				if (r < min_v) min_v = r;
				if (r > max_v) max_v = r;
				geo_count++;
			}
		}
		test::gt(geo_count, (sz)2000);
		test::gt(max_v - min_v, 25);
	}

	// NORMAL (1) must show varied world-space normal vectors (not flat).
	int nr_min = 255;
	int nr_max = 0;
	int ng_min = 255;
	int ng_max = 0;
	for (uint y = 0; y < 192; y++)
	{
		for (uint x = 0; x < 192; x++)
		{
			if (kiln_pbr_pipeline_test_helpers::is_studio_bg(&imgs[1], x, y)) continue;
			sz o = ((sz)y * 192 + (sz)x) * 3;
			int r = (int)imgs[1].pixels[o + 0];
			int g = (int)imgs[1].pixels[o + 1];
			if (r < nr_min) nr_min = r;
			if (r > nr_max) nr_max = r;
			if (g < ng_min) ng_min = g;
			if (g > ng_max) ng_max = g;
		}
	}
	test::gt(nr_max - nr_min, 80);
	test::gt(ng_max - ng_min, 80);

	// UV (5) checkerboard must exhibit frequent crisp contrast jumps between adjacent geometry pixels.
	sz uv_edges = 0;
	for (uint y = 1; y < 191; y++)
	{
		for (uint x = 1; x < 191; x++)
		{
			if (kiln_pbr_pipeline_test_helpers::is_studio_bg(&imgs[5], x, y)) continue;
			if (kiln_pbr_pipeline_test_helpers::is_studio_bg(&imgs[5], x + 1, y)) continue;
			sz o0 = ((sz)y * 192 + (sz)x) * 3;
			sz o1 = o0 + 3;
			int delta = math::abs((int)imgs[5].pixels[o0 + 0] - (int)imgs[5].pixels[o1 + 0])
				+ math::abs((int)imgs[5].pixels[o0 + 1] - (int)imgs[5].pixels[o1 + 1])
				+ math::abs((int)imgs[5].pixels[o0 + 2] - (int)imgs[5].pixels[o1 + 2]);
			if (delta > 35) uv_edges++;
		}
	}
	test::gt(uv_edges, (sz)300);

	// Every pair of debug channels must produce visibly distinct images.
	for (sz a = 0; a < 6; a++)
	{
		for (sz b = a + 1; b < 6; b++)
		{
			test::gt(kiln_pbr_pipeline_test_helpers::count_distinct_pixels(&imgs[a], &imgs[b], 12), (sz)1000);
		}
	}
}

fn void test_merge_all_baked_export()
{
	TestSceneSetup setup = kiln_pbr_pipeline_test_helpers::build_crate_and_floor(mem);
	defer setup.free();

	tex::BakedScene baked = tex::bake_scene(&setup.scene, &setup.shaders, {
		.bake = { .res = 128, .ao_samples = 16 },
		.merge_all = true,
	}, null, mem)!!;
	defer baked.free();

	test::eq(baked.merged, true);
	test::eq(baked.parts.len(), (sz)1);
	test::eq(baked.parts[0].part_name, "merged");
	test::eq(baked.parts[0].mat_ids.len(), (sz)2);
	test::eq(baked.parts[0].textures.len(), (sz)2);

	String merged_path = "/tmp/kiln_pbr_merged.glb";
	defer (void)file::delete(merged_path);

	GlbExportStats stats = glb::export_glb(&setup.scene, merged_path, {
		.merge_all = true,
		.baked = &baked,
	})!!;
	test::eq(stats.nodes, (sz)1);
	test::eq(stats.meshes, (sz)1);
	test::eq(stats.primitives, (sz)2);
	test::eq(stats.materials, (sz)2);

	GltfStream stream = gltf::open(merged_path)!!;
	defer stream.close();
	stream.load_all_buffers()!!;
	stream.load_all_images()!!;

	test::eq(stream.gltf.nodes.len(), (sz)1);
	test::eq(stream.gltf.meshes.len(), (sz)1);
	test::eq(stream.gltf.meshes[0].primitives.len(), (sz)2);
	test::eq(stream.gltf.materials.len(), (sz)2);

	foreach (&prim : stream.gltf.meshes[0].primitives)
	{
		test::eq(@ok(prim.attributes["TEXCOORD_0"]), true);
		test::eq(@ok(prim.attributes["TANGENT"]), true);
	}

	foreach (&mat : stream.gltf.materials)
	{
		test::ge(mat.baseColorTexture.source, 0);
		test::ge(mat.normalTexture.source, 0);
		test::ge(mat.occlusionTexture.source, 0);
		test::ge(mat.metallicRoughnessTexture.source, 0);
		test::eq(mat.occlusionTexture.source, mat.metallicRoughnessTexture.source);
	}

	for (uint i = 0; i < (uint)stream.gltf.images.len(); i++)
	{
		char[] png_bytes = stream.get_image_data(i)!!;
		image::Image decoded = image::png::load_bytes(png_bytes, mem)!!;
		defer decoded.free();
		test::eq(decoded.width, 128u);
		test::eq(decoded.height, 128u);
	}
}

fn void test_pbr_pipeline_zero_leaks_under_tracking_allocator()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	TestSceneSetup setup = kiln_pbr_pipeline_test_helpers::build_crate_and_floor(&tracker);

	tex::BakeCache cache;
	cache.init(&tracker);

	tex::SceneBakeOptions opts = {
		.bake = { .res = 64, .ao_samples = 8 },
	};

	tex::BakedScene baked1 = tex::bake_scene(&setup.scene, &setup.shaders, opts, &cache, &tracker)!!;
	tex::BakedScene baked2 = tex::bake_scene(&setup.scene, &setup.shaders, opts, &cache, &tracker)!!;
	test::eq(cache.hits, (sz)2);

	tex::BakedScene merged = tex::bake_scene(&setup.scene, &setup.shaders, {
		.bake = { .res = 64, .ao_samples = 8 },
		.merge_all = true,
	}, null, &tracker)!!;

	image::Image shaded = preview::render_scene_image(&setup.scene, {
		.view = ISO,
		.width = 96,
		.height = 96,
		.baked = &baked1,
		.channel = SHADED,
	}, &tracker)!!;
	shaded.free();

	char[] uv_png = preview::render_scene_png(&setup.scene, {
		.view = QUAD,
		.width = 96,
		.height = 96,
		.baked = &merged,
		.channel = UV,
	}, &tracker)!!;
	alloc::free(&tracker, uv_png);

	String tmp_glb = "/tmp/kiln_pbr_leak_rt.glb";
	defer (void)file::delete(tmp_glb);
	(void)glb::export_glb(&setup.scene, tmp_glb, { .baked = &baked1 })!!;

	merged.free();
	baked2.free();
	baked1.free();
	cache.clear();
	cache.free();
	setup.free();

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_multimaterial_per_material_full_atlas_and_cache()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mesh::Scene scene;
	scene.init(&tracker);

	mesh::MatId hull_mat = scene.upsert_material({
		.name = "hull_paint",
		.base_color = { 0.25f, 0.36f, 0.42f, 1.0f },
		.metallic = 0.15f,
		.roughness = 0.45f,
	});
	mesh::MatId latch_mat = scene.upsert_material({
		.name = "brass_latch",
		.base_color = { 0.80f, 0.58f, 0.22f, 1.0f },
		.metallic = 0.90f,
		.roughness = 0.30f,
	});
	mesh::MatId badge_mat = scene.upsert_material({
		.name = "copper_badge",
		.base_color = { 0.76f, 0.44f, 0.28f, 1.0f },
		.metallic = 0.85f,
		.roughness = 0.40f,
	});

	// Build a single 3-material assembly with heavily asymmetric surface areas (~98% / ~1% / ~1%)
	// and NO pre-existing UVs so per-material full-atlas unwrapping & baking activates automatically.
	mesh::PolyMesh assembly = mesh::prim_box(2.0, 2.0, 2.0, &tracker)!!;
	assembly.set_material(hull_mat);

	mesh::PolyMesh latch = mesh::prim_box(0.20, 0.20, 0.20, &tracker)!!;
	latch.transform(kmath::mat4d_translate({ 1.10, 0.0, 0.0 }));
	latch.set_material(latch_mat);
	assembly.append(&latch);
	latch.free();

	mesh::PolyMesh badge = mesh::prim_box(0.24, 0.08, 0.24, &tracker)!!;
	badge.transform(kmath::mat4d_translate({ 0.0, 1.04, 0.0 }));
	badge.set_material(badge_mat);
	assembly.append(&badge);
	badge.free();

	scene.set_part("assembly", assembly);

	HashMap {mesh::MatId, tex::TexProgram} shaders;
	shaders.init(&tracker);
	shaders[hull_mat] = tex::tex_program_from_preset(tex::default_preset_params(PAINTED_METAL), &tracker);
	shaders[latch_mat] = tex::tex_program_from_preset(tex::default_preset_params(BRUSHED_STEEL), &tracker);
	shaders[badge_mat] = tex::tex_program_from_preset(tex::default_preset_params(WEATHERED_COPPER), &tracker);

	tex::BakeCache cache;
	cache.init(&tracker);

	tex::SceneBakeOptions opts = {
		.bake = { .res = 128, .ao_samples = 8 },
	};

	tex::BakedScene baked1 = tex::bake_scene(&scene, &shaders, opts, &cache, &tracker)!!;
	test::eq(baked1.parts.len(), (sz)1);
	test::eq(baked1.parts[0].mat_ids.len(), (sz)3);
	test::eq(baked1.parts[0].textures.len(), (sz)3);
	test::eq(cache.misses, (sz)3);
	test::eq(cache.hits, (sz)0);

	// Verify EVERY material (including the ~1% area latch and badge) fills a large fraction of [0, 1]^2
	// and receives crisp non-flat tangent-space normals.
	tex::BakedPart* part1 = baked1.find_part("assembly")!!;
	mesh::MatId[3] mats = { hull_mat, latch_mat, badge_mat };
	sz tri_count = part1.tri.indices.len() / 3;

	foreach (mid : mats)
	{
		double uv_area = 0.0;
		float u_min = 1e9f;
		float u_max = -1e9f;
		float v_min = 1e9f;
		float v_max = -1e9f;
		for (sz ti = 0; ti < tri_count; ti++)
		{
			if (part1.tri.tri_materials[ti] != mid) continue;
			Vec2f uv0 = part1.tri.uvs[part1.tri.indices[ti * 3 + 0]];
			Vec2f uv1 = part1.tri.uvs[part1.tri.indices[ti * 3 + 1]];
			Vec2f uv2 = part1.tri.uvs[part1.tri.indices[ti * 3 + 2]];
			double tri_a = 0.5 * math::abs(
				((double)uv1.x - (double)uv0.x) * ((double)uv2.y - (double)uv0.y)
				- ((double)uv1.y - (double)uv0.y) * ((double)uv2.x - (double)uv0.x));
			uv_area += tri_a;
			Vec2f[3] pts = { uv0, uv1, uv2 };
			foreach (p : pts)
			{
				if (p.x < u_min) u_min = p.x;
				if (p.x > u_max) u_max = p.x;
				if (p.y < v_min) v_min = p.y;
				if (p.y > v_max) v_max = p.y;
			}
		}

		// In a shared atlas the ~1% latch/badge would have UV area < 0.015; per-material atlas fills > 35%.
		test::gt(uv_area, 0.35);
		test::gt(u_max - u_min, 0.50f);
		test::gt(v_max - v_min, 0.50f);

		tex::BakedPbrTextures* btex = part1.find_texture(mid)!!;
		test::eq(btex.width, 128u);
		test::eq(btex.height, 128u);
		uint nr_min = 255;
		uint nr_max = 0;
		uint ng_min = 255;
		uint ng_max = 0;
		for (sz i = 0; i < 128 * 128; i++)
		{
			uint nr = (uint)btex.normal_rgb[i * 3 + 0];
			uint ng = (uint)btex.normal_rgb[i * 3 + 1];
			uint nb = (uint)btex.normal_rgb[i * 3 + 2];
			test::gt(nb, 128u);
			if (nr < nr_min) nr_min = nr;
			if (nr > nr_max) nr_max = nr;
			if (ng < ng_min) ng_min = ng;
			if (ng > ng_max) ng_max = ng;
		}
		assert((nr_max - nr_min) > 6 || (ng_max - ng_min) > 6, "Per-material normal map should be non-flat");
	}

	// Second call with identical geometry hits the BakeCache for all 3 materials and matches bit-for-bit.
	tex::BakedScene baked2 = tex::bake_scene(&scene, &shaders, opts, &cache, &tracker)!!;
	test::eq(cache.hits, (sz)3);
	test::eq(cache.misses, (sz)3);

	tex::BakedPart* part2 = baked2.find_part("assembly")!!;
	foreach (mid : mats)
	{
		tex::BakedPbrTextures* t1 = part1.find_texture(mid)!!;
		tex::BakedPbrTextures* t2 = part2.find_texture(mid)!!;
		assert(mem::equals(t1.albedo_rgba, t2.albedo_rgba), "Cached per-material albedo mismatch");
		assert(mem::equals(t1.orm_rgb, t2.orm_rgb), "Cached per-material ORM mismatch");
		assert(mem::equals(t1.normal_rgb, t2.normal_rgb), "Cached per-material normal mismatch");
	}

	// Explicit user UVs keep backward-compatible single-atlas baking (1 geometry map entry in cache).
	mesh::ScenePart* sp = scene.find_part("assembly")!!;
	mesh::op_uv_unwrap(&sp.mesh, 45.0, 0.01)!!;

	tex::BakeCache explicit_cache;
	explicit_cache.init(&tracker);
	tex::BakedScene baked_exp1 = tex::bake_scene(&scene, &shaders, opts, &explicit_cache, &tracker)!!;
	tex::BakedScene baked_exp2 = tex::bake_scene(&scene, &shaders, opts, &explicit_cache, &tracker)!!;
	test::eq(explicit_cache.misses, (sz)1);
	test::eq(explicit_cache.hits, (sz)1);
	test::eq(baked_exp1.parts[0].textures.len(), (sz)3);

	baked_exp2.free();
	baked_exp1.free();
	explicit_cache.free();
	baked2.free();
	baked1.free();
	cache.free();
	shaders.@each_entry(; entry)
	{
		entry.value.free();
	};
	shaders.free();
	scene.free();

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
