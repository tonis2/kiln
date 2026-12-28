module kiln_issue1_export_bake_helpers;

import std::collections::object;
import std::core::mem;
import std::encoding::json;
import std::io::file;
import std::io::path;
import gltf;
import image;
import image::png;

fn void remove_tree_quiet(String dir_path) => @pool()
{
	if (try p = path::new(tmem, dir_path))
	{
		if (path::exists(p)) (void)path::rmtree(p);
	}
}

fn void ensure_clean_dir(String dir_path) => @pool()
{
	Path p = path::new(tmem, dir_path)!!;
	if (path::exists(p)) (void)path::rmtree(p);
	path::mkdir(p, recursive: true)!!;
}

fn Object* parse_glb_json(String path, Allocator allocator)
{
	char[] raw = file::load(allocator, path)!!;
	defer alloc::free(allocator, raw);
	assert(raw.len >= 28, "GLB file too short");
	assert(raw[:4] == "glTF", "Bad GLB magic");
	uint json_len = (uint)raw[12] | ((uint)raw[13] << 8) | ((uint)raw[14] << 16) | ((uint)raw[15] << 24);
	assert(raw[16:4] == "JSON", "Expected JSON chunk");
	assert((sz)20 + (sz)json_len <= raw.len, "Truncated GLB JSON chunk");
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

fn int find_gltf_material_index(gltf::Gltf* doc, String name)
{
	foreach (i, &m : doc.materials)
	{
		if (m.name == name) return (int)i;
	}
	return -1;
}

fn sz count_gltf_materials_named(gltf::Gltf* doc, String name)
{
	sz count = 0;
	foreach (&m : doc.materials)
	{
		if (m.name == name) count++;
	}
	return count;
}

fn bool has_gltf_material_with_prefix(gltf::Gltf* doc, String prefix)
{
	foreach (&m : doc.materials)
	{
		if (m.name.starts_with(prefix)) return true;
	}
	return false;
}

fn bool has_gltf_material_containing(gltf::Gltf* doc, String substr)
{
	foreach (&m : doc.materials)
	{
		if (m.name.contains(substr)) return true;
	}
	return false;
}

fn gltf::Mesh* find_gltf_mesh(gltf::Gltf* doc, String name)
{
	foreach (&m : doc.meshes)
	{
		if (m.name == name) return m;
	}
	return null;
}

fn void write_solid_png(String file_path, uint w, uint h, char r, char g, char b, char a)
{
	char[] px = alloc::new_array(mem, char, (sz)w * (sz)h * 4);
	defer alloc::free(mem, px);
	for (sz i = 0; i < px.len; i += 4)
	{
		px[i + 0] = r;
		px[i + 1] = g;
		px[i + 2] = b;
		px[i + 3] = a;
	}
	image::Image img = { .width = w, .height = h, .bit_depth = 8, .format = RGBA, .pixels = px };
	image::png::save_file(&img, file_path)!!;
}

module kiln_issue1_export_bake_test @test;

import std::collections::list;
import std::collections::object;
import std::core::mem;
import std::core::mem::allocators;
import std::core::test;
import std::io::file;
import std::math;
import gltf;
import image;
import image::png;
import ktx::basis;
import kiln::glb;
import kiln::lang;
import kiln::mesh;
import kiln::preview;
import kiln::tex;
import kiln_issue1_export_bake_helpers;

fn void test_issue1_skip_flat_and_shared_dedupe_with_batch_flat()
{
	String tex_dir = "/tmp/kiln_issue1_kit_tex";
	String out_batched = "/tmp/kiln_issue1_kit_batched.glb";
	String out_unbatched = "/tmp/kiln_issue1_kit_unbatched.glb";
	kiln_issue1_export_bake_helpers::ensure_clean_dir(tex_dir);
	defer kiln_issue1_export_bake_helpers::remove_tree_quiet(tex_dir);
	defer (void)file::delete(out_batched);
	defer (void)file::delete(out_unbatched);

	String sign_png = "/tmp/kiln_issue1_kit_tex/sign_albedo.png";
	kiln_issue1_export_bake_helpers::write_solid_png(sign_png, 8, 8, 210, 165, 90, 255);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();
		ev.set_base_dir(tex_dir);

		String script =
`material plaster    = pbr("#e8dcc8", rough=0.85, metal=0.0)
material timber     = pbr("#6b4423", rough=0.80, metal=0.0)
material roof_slate = pbr("#3d4c5c", rough=0.75, metal=0.0)
material brick      = pbr("#9c4234", rough=0.88, metal=0.0)
material cobble     = pbr("#6e7278", rough=0.90, metal=0.0)
material moss       = pbr("#4d7339", rough=0.85, metal=0.0)
material trim_ochre = pbr("#b88a36", rough=0.78, metal=0.0)

material water = pbr(color="#1d5f8a", rough=0.12, metal=0.0, ior=1.33)
  | bump(0.08 * fbm(4, 3))
  | tile(scale=1.0)

material sign_tex = load_mat("sign_albedo.png", rough=0.72, metal=0.0)

cottage_a = merge(
  box(1.0, 0.8, 1.0) | mat(plaster),
  box(1.1, 0.25, 1.1) | move(0, 0.5, 0) | mat(roof_slate),
  box(0.2, 0.6, 0.15) | move(0.3, -0.1, 0.45) | mat(timber)
)
cottage_b = merge(
  box(1.0, 0.8, 1.0) | move(2.5, 0, 0) | mat(plaster),
  box(1.1, 0.25, 1.1) | move(2.5, 0.5, 0) | mat(brick),
  box(0.2, 0.6, 0.15) | move(2.8, -0.1, 0.45) | mat(trim_ochre)
)
bridge = merge(
  box(1.8, 0.2, 0.8) | move(-2.5, 0, 0) | mat(cobble),
  box(1.8, 0.25, 0.1) | move(-2.5, 0.2, 0.35) | mat(timber),
  box(0.2, 0.2, 0.2) | move(-2.5, 0.2, -0.3) | mat(moss)
)
pond_a = merge(
  box(1.4, 0.1, 1.4) | move(0, 0, 2.5) | mat(cobble),
  box(1.4, 0.12, 0.2) | move(0, 0.04, 3.1) | mat(moss),
  box(1.0, 0.05, 1.0) | move(0, 0.06, 2.5) | mat(water)
)
pond_b = merge(
  box(1.4, 0.1, 1.4) | move(2.5, 0, 2.5) | mat(moss),
  box(1.4, 0.12, 0.2) | move(2.5, 0.04, 3.1) | mat(cobble),
  box(1.0, 0.05, 1.0) | move(2.5, 0.06, 2.5) | mat(water)
)
sign_a = box(0.4, 0.5, 0.06) | move(-1.0, 0.5, 1.5) | mat(sign_tex)
sign_b = box(0.4, 0.5, 0.06) | move(1.5, 0.5, 1.5) | mat(sign_tex)
`;
		lang::EvalResult ev_res = ev.eval(script);
		assert(ev_res.ok, "Miniature kit eval failed: %s", ev_res.error);
		ev_res.free();

		tex::BakeCache cache;
		cache.init(&tracker);
		defer cache.free();

		tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
			.bake = { .res = 64, .disable_ao = true },
			.skip_flat_materials = true,
		}, &cache, &tracker)!!;
		defer baked.free();

		// Flat-only pieces and tileable/direct-only pieces trigger zero geometry-map bakes or BVH misses.
		test::eq(cache.misses, (sz)0);
		test::eq(cache.hits, (sz)0);

		String[*] flat_only_parts = { "cottage_a", "cottage_b", "bridge" };
		foreach (pname : flat_only_parts)
		{
			tex::BakedPart* bp = baked.find_part(pname)!!;
			test::eq(bp.textures.len(), (sz)0);
		}
		tex::BakedPart* bp_pond_a = baked.find_part("pond_a")!!;
		tex::BakedPart* bp_pond_b = baked.find_part("pond_b")!!;
		tex::BakedPart* bp_sign_a = baked.find_part("sign_a")!!;
		tex::BakedPart* bp_sign_b = baked.find_part("sign_b")!!;
		test::eq(bp_pond_a.textures.len(), (sz)0);
		test::eq(bp_pond_b.textures.len(), (sz)0);
		test::eq(bp_sign_a.textures.len(), (sz)0);
		test::eq(bp_sign_b.textures.len(), (sz)0);

		mesh::MatId water_id = ev.scene.find_material("water")!!;
		mesh::MatId sign_id = ev.scene.find_material("sign_tex")!!;
		mesh::MatId plaster_id = ev.scene.find_material("plaster")!!;
		test::eq(baked.shared_materials.len(), (sz)2);
		test::eq(baked.shared_materials.has_key(water_id), true);
		test::eq(baked.shared_materials.has_key(sign_id), true);

		tex::BakedPbrTextures* shared_water = baked.find_shared_texture(water_id)!!;
		tex::BakedPbrTextures* shared_sign = baked.find_shared_texture(sign_id)!!;
		test::eq(shared_water.is_direct, false);
		test::eq(shared_sign.is_direct, true);
		test::eq(baked.find_texture_for(bp_pond_a, water_id), shared_water);
		test::eq(baked.find_texture_for(bp_pond_b, water_id), shared_water);
		test::eq(baked.find_texture_for(bp_sign_a, sign_id), shared_sign);
		test::eq(baked.find_texture_for(bp_sign_b, sign_id), shared_sign);
		assert(baked.find_texture_for(baked.find_part("cottage_a")!!, plaster_id) == null,
			"Skipped flat material must stay unbaked");

		// 1. Export with batch_flat=true and KTX2_UASTC.
		GlbExportStats st_batch = glb::export_glb(&ev.scene, out_batched, {
			.baked = &baked,
			.batch_flat = true,
			.texture_format = KTX2_UASTC,
		})!!;
		test::gt(st_batch.bytes, (sz)0);

		GltfStream stream_b = gltf::open(out_batched, &tracker)!!;
		defer stream_b.close();
		stream_b.load_all_buffers()!!;
		stream_b.load_all_images()!!;

		test::eq(kiln_issue1_export_bake_helpers::count_gltf_materials_named(&stream_b.gltf, "water"), (sz)1);
		test::eq(kiln_issue1_export_bake_helpers::count_gltf_materials_named(&stream_b.gltf, "sign_tex"), (sz)1);
		test::eq(kiln_issue1_export_bake_helpers::has_gltf_material_containing(&stream_b.gltf, "pond_a_"), false);
		test::eq(kiln_issue1_export_bake_helpers::has_gltf_material_containing(&stream_b.gltf, "pond_b_"), false);
		test::eq(kiln_issue1_export_bake_helpers::has_gltf_material_containing(&stream_b.gltf, "cottage_a_"), false);
		test::eq(kiln_issue1_export_bake_helpers::has_gltf_material_containing(&stream_b.gltf, "cottage_b_"), false);
		test::eq(kiln_issue1_export_bake_helpers::has_gltf_material_containing(&stream_b.gltf, "bridge_"), false);
		test::eq(kiln_issue1_export_bake_helpers::has_gltf_material_containing(&stream_b.gltf, "sign_a_"), false);
		test::eq(kiln_issue1_export_bake_helpers::has_gltf_material_containing(&stream_b.gltf, "sign_b_"), false);
		test::eq(kiln_issue1_export_bake_helpers::has_gltf_material_with_prefix(&stream_b.gltf, "flat_batch_r"), true);

		int water_gltf_idx = kiln_issue1_export_bake_helpers::find_gltf_material_index(&stream_b.gltf, "water");
		int sign_gltf_idx = kiln_issue1_export_bake_helpers::find_gltf_material_index(&stream_b.gltf, "sign_tex");
		test::ge(water_gltf_idx, 0);
		test::ge(sign_gltf_idx, 0);

		foreach (pname : flat_only_parts)
		{
			gltf::Mesh* gm = kiln_issue1_export_bake_helpers::find_gltf_mesh(&stream_b.gltf, pname);
			assert(gm != null, "Missing flat-only glTF mesh");
			test::eq(gm.primitives.len(), (sz)1);
			gltf::Primitive* pr = &gm.primitives[0];
			test::eq(@ok(pr.attributes.get("COLOR_0")), true);
			sz midx = pr.attributes["material"]!!;
			assert(stream_b.gltf.materials[midx].name.starts_with("flat_batch_r"),
				"Flat-only piece must use shared flat_batch_rXX material");
		}

		// Mixed parts (pond_a, pond_b) batch their 2 flat materials into COLOR_0 and share the single water material.
		String[2] pond_names = { "pond_a", "pond_b" };
		foreach (pname : pond_names)
		{
			gltf::Mesh* gm = kiln_issue1_export_bake_helpers::find_gltf_mesh(&stream_b.gltf, pname);
			assert(gm != null, "Missing pond glTF mesh");
			test::eq(gm.primitives.len(), (sz)2);
			sz color_prims = 0;
			sz water_prims = 0;
			foreach (&pr : gm.primitives)
			{
				if (@ok(pr.attributes.get("COLOR_0")))
				{
					color_prims++;
				}
				else if ((int)pr.attributes["material"]!! == water_gltf_idx)
				{
					water_prims++;
				}
			}
			test::eq(color_prims, (sz)1);
			test::eq(water_prims, (sz)1);
		}

		gltf::Mesh* gm_sign_a = kiln_issue1_export_bake_helpers::find_gltf_mesh(&stream_b.gltf, "sign_a");
		gltf::Mesh* gm_sign_b = kiln_issue1_export_bake_helpers::find_gltf_mesh(&stream_b.gltf, "sign_b");
		assert(gm_sign_a != null && gm_sign_b != null, "Missing sign meshes");
		test::eq((int)gm_sign_a.primitives[0].attributes["material"]!!, sign_gltf_idx);
		test::eq((int)gm_sign_b.primitives[0].attributes["material"]!!, sign_gltf_idx);

		// 2. Export with batch_flat=false: shared flat palette materials deduplicate by source material name.
		GlbExportStats st_unbatch = glb::export_glb(&ev.scene, out_unbatched, {
			.baked = &baked,
			.batch_flat = false,
			.texture_format = KTX2_UASTC,
		})!!;
		test::gt(st_unbatch.bytes, (sz)0);

		GltfStream stream_u = gltf::open(out_unbatched, &tracker)!!;
		defer stream_u.close();
		stream_u.load_all_buffers()!!;

		test::eq(kiln_issue1_export_bake_helpers::has_gltf_material_with_prefix(&stream_u.gltf, "flat_batch_"), false);
		test::eq(kiln_issue1_export_bake_helpers::has_gltf_material_containing(&stream_u.gltf, "cottage_a_"), false);
		test::eq(kiln_issue1_export_bake_helpers::has_gltf_material_containing(&stream_u.gltf, "cottage_b_"), false);
		test::eq(kiln_issue1_export_bake_helpers::has_gltf_material_containing(&stream_u.gltf, "pond_a_"), false);
		test::eq(kiln_issue1_export_bake_helpers::has_gltf_material_containing(&stream_u.gltf, "pond_b_"), false);
		String[*] expected_mats = {
			"plaster", "timber", "roof_slate", "brick", "cobble", "moss", "trim_ochre", "water", "sign_tex"
		};
		foreach (mname : expected_mats)
		{
			test::eq(kiln_issue1_export_bake_helpers::count_gltf_materials_named(&stream_u.gltf, mname), (sz)1);
		}
		test::eq(stream_u.gltf.materials.len(), (sz)9);

		// 3. Opting into --bake-flat (skip_flat_materials=false) bakes flat materials into per-part textures.
		tex::BakeCache cache_flat;
		cache_flat.init(&tracker);
		defer cache_flat.free();

		tex::BakedScene baked_flat = tex::bake_scene(&ev.scene, &ev.tex_programs, {
			.bake = { .res = 32, .disable_ao = true },
			.skip_flat_materials = false,
		}, &cache_flat, &tracker)!!;
		defer baked_flat.free();

		test::gt(cache_flat.misses, (sz)0);
		test::eq(baked_flat.find_part("cottage_a")!!.textures.len(), (sz)3);
		test::eq(baked_flat.find_part("cottage_b")!!.textures.len(), (sz)3);
		test::eq(baked_flat.find_part("bridge")!!.textures.len(), (sz)3);
		test::eq(baked_flat.find_part("pond_a")!!.textures.len(), (sz)2);

		// 4. bake_from(hi) on a flat material still bakes normal/AO even when skip_flat_materials=true.
		lang::Evaluator ev_bf;
		ev_bf.init(&tracker);
		defer ev_bf.free();

		lang::EvalResult bf_res = ev_bf.eval(
`material flat_skin = pbr("#cfa284", rough=0.75)
_hi = box(0.6, 0.1, 0.6)
  | subdivide(3)
  | sculpt_stroke("draw", [(-0.15, 0.05, 0), (0.0, 0.05, 0), (0.15, 0.05, 0)], amount=0.02, radius=0.06)
plaque = box(0.6, 0.1, 0.6)
  | unwrap(angle=45, margin=0.02)
  | mat(flat_skin)
  | bake_from(_hi, distance=0.06, match_tags=false, maps="normal,ao")
`);
		assert(bf_res.ok, "bake_from eval failed: %s", bf_res.error);
		bf_res.free();

		tex::BakedScene baked_bf = tex::bake_scene(&ev_bf.scene, &ev_bf.tex_programs, {
			.bake = { .res = 32, .ao_samples = 4, .threads = 1 },
			.skip_flat_materials = true,
		}, null, &tracker)!!;
		defer baked_bf.free();

		tex::BakedPart* bp_plaque = baked_bf.find_part("plaque")!!;
		test::eq(bp_plaque.textures.len(), (sz)1);
		mesh::MatId skin_id = ev_bf.scene.find_material("flat_skin")!!;
		tex::BakedPbrTextures* skin_tex = bp_plaque.find_texture(skin_id)!!;
		test::eq(skin_tex.omit_normal, false);
		test::gt(skin_tex.normal_rgb.len, (sz)0);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_issue1_standalone_material_bake_and_ktx2_maps_dir()
{
	String maps_dir = "/tmp/kiln_issue1_standalone_ktx2_maps";
	String rt_glb = "/tmp/kiln_issue1_standalone_roundtrip.glb";
	kiln_issue1_export_bake_helpers::remove_tree_quiet(maps_dir);
	defer kiln_issue1_export_bake_helpers::remove_tree_quiet(maps_dir);
	defer (void)file::delete(rt_glb);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		// 1. Material-only script with ZERO parts.
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		lang::EvalResult ev_res = ev.eval(
`material water = pbr(color="#1d5f8a", rough=0.12, metal=0.0, ior=1.33)
  | bump(0.08 * fbm(4, 3))
  | tile(scale=1.0)

material stone = pbr(color="#7a746c", rough=0.85, metal=0.0)
  | bump(0.12 * fbm(5, 3))
  | tile(scale=1.0)
`);
		assert(ev_res.ok, "Material-only eval failed: %s", ev_res.error);
		ev_res.free();
		test::eq(ev.scene.parts.len(), (sz)0);
		test::eq(ev.scene.groups.len(), (sz)0);

		// Error contracts on standalone bake.
		String[1] bad_mat = { "does_not_exist" };
		test::@error(tex::bake_materials_standalone(&ev.scene, &ev.tex_programs, bad_mat[..], 64, {}, &tracker),
			tex::BAKE_MATERIAL_NOT_FOUND);
		String[] empty_mats = {};
		test::@error(tex::bake_materials_standalone(&ev.scene, &ev.tex_programs, empty_mats, 64, {}, &tracker),
			tex::BAKE_INVALID_ARGS);

		// Bake only "water" standalone (zero parts in scene).
		String[1] only_water = { "water" };
		tex::BakedScene baked = tex::bake_materials_standalone(&ev.scene, &ev.tex_programs, only_water[..], 64, {}, &tracker)!!;
		defer baked.free();

		test::eq(baked.parts.len(), (sz)0);
		test::eq(baked.shared_materials.len(), (sz)1);

		mesh::MatId water_id = ev.scene.find_material("water")!!;
		mesh::MatId stone_id = ev.scene.find_material("stone")!!;
		tex::BakedPbrTextures* water_tex = baked.find_shared_texture(water_id)!!;
		test::eq(water_tex.width, 64u);
		test::eq(water_tex.height, 64u);
		test::eq(water_tex.albedo_rgba.len, (sz)(64 * 64 * 4));
		test::eq(water_tex.orm_rgb.len, (sz)(64 * 64 * 3));
		test::eq(water_tex.normal_rgb.len, (sz)(64 * 64 * 3));
		test::@error(baked.find_shared_texture(stone_id), tex::BAKE_TEXTURE_NOT_FOUND);

		// 2. Write KTX2 maps directly to disk (bare albedo.ktx2, orm.ktx2, normal.ktx2).
		tex::write_baked_scene_maps(&baked, maps_dir, &ev.scene, {
			.format = KTX2_UASTC,
			.ktx_quality = 80,
		})!!;

		String[3] map_files = {
			"/tmp/kiln_issue1_standalone_ktx2_maps/albedo.ktx2",
			"/tmp/kiln_issue1_standalone_ktx2_maps/orm.ktx2",
			"/tmp/kiln_issue1_standalone_ktx2_maps/normal.ktx2",
		};
		char[8] ktx2_magic = { 0xAB, 'K', 'T', 'X', ' ', '2', '0', 0xBB };
		foreach (mf : map_files)
		{
			test::eq(file::is_file(mf), true);
			char[] raw = file::load(&tracker, mf)!!;
			defer alloc::free(&tracker, raw);
			test::ge(raw.len, (sz)12);
			test::eq(raw[:8] == ktx2_magic[..], true);
			basis::Info binfo = basis::info(raw)!!;
			test::eq(binfo.width, 64u);
			test::eq(binfo.height, 64u);
			test::eq(binfo.uastc, true);
			test::gt(binfo.levels, 1u);
		}

		// 3. Round-trip written albedo.ktx2 back via load_mat("<tmp_dir>/albedo.ktx2") + build_direct_scene + export_glb.
		lang::Evaluator ev2;
		ev2.init(&tracker);
		defer ev2.free();

		String rt_script = string::tformat(
`material loaded_water = load_mat("%s/albedo.ktx2", rough=0.15)
sheet = box(1.0, 0.1, 1.0) | mat(loaded_water)
`, maps_dir);
		lang::EvalResult r2 = ev2.eval(rt_script);
		assert(r2.ok, "load_mat KTX2 round-trip eval failed: %s", r2.error);
		r2.free();

		tex::BakedScene direct = tex::build_direct_scene(&ev2.scene, &ev2.tex_programs, {}, &tracker)!!;
		defer direct.free();

		mesh::MatId loaded_id = ev2.scene.find_material("loaded_water")!!;
		tex::BakedPbrTextures* direct_tex = direct.find_shared_texture(loaded_id)!!;
		test::eq(direct_tex.is_direct, true);
		test::gt(direct_tex.raw_albedo_ktx2.len, (sz)0);

		GlbExportStats rt_stats = glb::export_glb(&ev2.scene, rt_glb, { .baked = &direct })!!;
		test::eq(rt_stats.materials, (sz)1);

		GltfStream rt_stream = gltf::open(rt_glb, &tracker)!!;
		defer rt_stream.close();
		rt_stream.load_all_buffers()!!;
		rt_stream.load_all_images()!!;
		test::eq(rt_stream.gltf.materials.len(), (sz)1);
		test::eq(rt_stream.gltf.materials[0].name, "loaded_water");
		test::eq(rt_stream.gltf.images.len(), (sz)1);
		test::eq(rt_stream.gltf.images[0].mimeType, gltf::ImageType.IMAGE_KTX2);

		char[] disk_albedo = file::load(&tracker, map_files[0])!!;
		defer alloc::free(&tracker, disk_albedo);
		char[] glb_img = rt_stream.get_image_data(0)!!;
		test::eq(glb_img.len, disk_albedo.len);
		test::eq(glb_img == disk_albedo, true);

		// 4. SceneBakeOptions.bake_materials filtering in bake_scene on a multi-procedural-material scene.
		lang::Evaluator ev_multi;
		ev_multi.init(&tracker);
		defer ev_multi.free();

		lang::EvalResult rm = ev_multi.eval(
`material water = pbr(color="#1d5f8a", rough=0.12) | bump(0.08 * fbm(4, 3)) | tile(scale=1.0)
material stone = pbr(color="#7a746c", rough=0.85) | bump(0.12 * fbm(5, 3)) | tile(scale=1.0)
pond = box(1.0, 0.1, 1.0) | mat(water)
wall = box(1.0, 1.0, 0.3) | move(2.0, 0.5, 0) | mat(stone)
`);
		assert(rm.ok, "Multi-procedural eval failed: %s", rm.error);
		rm.free();

		tex::BakedScene filtered = tex::bake_scene(&ev_multi.scene, &ev_multi.tex_programs, {
			.bake = { .res = 32, .disable_ao = true },
			.bake_materials = only_water[..],
		}, null, &tracker)!!;
		defer filtered.free();

		mesh::MatId m_water = ev_multi.scene.find_material("water")!!;
		mesh::MatId m_stone = ev_multi.scene.find_material("stone")!!;
		test::eq(filtered.shared_materials.has_key(m_water), true);
		test::eq(filtered.shared_materials.has_key(m_stone), false);
		tex::BakedPart* bp_wall = filtered.find_part("wall")!!;
		assert(filtered.find_texture_for(bp_wall, m_stone) == null,
			"Unselected procedural material must stay unbaked when bake_materials filters it out");

		test::@error(tex::bake_scene(&ev_multi.scene, &ev_multi.tex_programs, {
			.bake = { .res = 32, .disable_ao = true },
			.bake_materials = bad_mat[..],
		}, null, &tracker), tex::BAKE_MATERIAL_NOT_FOUND);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_issue1_animation_drop_warnings_and_vfx_extras()
{
	String out_unbaked = "/tmp/kiln_issue1_anim_unbaked.glb";
	String out_baked = "/tmp/kiln_issue1_anim_baked.glb";
	defer (void)file::delete(out_unbaked);
	defer (void)file::delete(out_baked);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		// 1. Export without baking: all 3 channels drop with actionable warnings and kiln_vfx is omitted.
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		lang::EvalResult ev_res = ev.eval(
`material water = pbr(color="#1d5f8a", rough=0.15)
  | bump(0.08 * fbm(4, 3))
  | tile(scale=1.0)
  | anim(scroll_uv(delta=(1, 0), duration=1.0), clip="water_flow")
material unused_mat = pbr(color="#aa3333", rough=0.7)
  | anim(fade(from=1.0, to=0.2, duration=1.0), clip="water_flow")

pond = box(2, 0.2, 2) | mat(water)
ghost_node = box(0.5) | anim(spin(axis=y, duration=1.0), clip="water_flow")
hide("ghost_node")
`);
		assert(ev_res.ok, "Anim warning eval failed: %s", ev_res.error);
		ev_res.free();

		List {String} warnings;
		warnings.init(&tracker);
		defer
		{
			foreach (w : warnings) alloc::free(&tracker, w);
			warnings.free();
		}

		GlbExportStats st_unbaked = glb::export_glb(&ev.scene, out_unbaked, {
			.warnings_out = &warnings,
		})!!;
		test::eq(st_unbaked.animations, (sz)0);
		test::eq(warnings.len(), (sz)3);

		bool saw_uv_warn = false;
		bool saw_ghost_warn = false;
		bool saw_unused_warn = false;
		foreach (w : warnings)
		{
			if (w.contains("water_flow") && w.contains("water") && (w.contains("--bake") || w.contains("load_mat")))
			{
				saw_uv_warn = true;
			}
			if (w.contains("ghost_node"))
			{
				saw_ghost_warn = true;
			}
			if (w.contains("unused_mat"))
			{
				saw_unused_warn = true;
			}
		}
		assert(saw_uv_warn, "Expected actionable UV animation drop warning mentioning water_flow, water, and --bake/load_mat");
		assert(saw_ghost_warn, "Expected dropped node animation warning mentioning ghost_node");
		assert(saw_unused_warn, "Expected dropped material animation warning mentioning unused_mat");

		Object* unbaked_json = kiln_issue1_export_bake_helpers::parse_glb_json(out_unbaked, &tracker);
		defer unbaked_json.free();
		test::eq(unbaked_json.has_key("animations"), false);
		if (try ex = unbaked_json.get("extras"))
		{
			test::eq(ex.has_key("kiln_vfx"), false);
		}

		// 2. Bake valid water_flow clip (skip_flat_materials=true) and verify 0 warnings + pointers + kiln_vfx.
		ev.reset();
		lang::EvalResult ev_res2 = ev.eval(
`material water = pbr(color="#1d5f8a", rough=0.15)
  | bump(0.08 * fbm(4, 3))
  | tile(scale=1.0)
  | anim(scroll_uv(delta=(1, 0), duration=1.0), clip="water_flow")
pond = box(2, 0.2, 2) | mat(water)
`);
		assert(ev_res2.ok, "Valid water_flow eval failed: %s", ev_res2.error);
		ev_res2.free();

		tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
			.bake = { .res = 32, .disable_ao = true },
			.skip_flat_materials = true,
		}, null, &tracker)!!;
		defer baked.free();

		List {String} warnings2;
		warnings2.init(&tracker);
		defer
		{
			foreach (w : warnings2) alloc::free(&tracker, w);
			warnings2.free();
		}

		GlbExportStats st_baked = glb::export_glb(&ev.scene, out_baked, {
			.baked = &baked,
			.warnings_out = &warnings2,
		})!!;
		test::eq(st_baked.animations, (sz)1);
		test::eq(warnings2.len(), (sz)0);

		Object* baked_json = kiln_issue1_export_bake_helpers::parse_glb_json(out_baked, &tracker);
		defer baked_json.free();
		assert(kiln_issue1_export_bake_helpers::json_arr_contains(baked_json, "extensionsUsed", gltf::ANIMATION_POINTER_EXTENSION),
			"extensionsUsed must include KHR_animation_pointer");
		assert(kiln_issue1_export_bake_helpers::json_arr_contains(baked_json, "extensionsUsed", gltf::TEXTURE_TRANSFORM_EXTENSION),
			"extensionsUsed must include KHR_texture_transform");
		Object* vfx = baked_json.get("extras")!!.get("kiln_vfx")!!;
		Object* clips = vfx.get("clips")!!;
		test::eq(clips.get_len(), (sz)1);
		test::eq(clips.get_at(0).get_string("name")!!, "water_flow");
		test::eq(clips.get_at(0).get_int("channels")!!, 1);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_issue1_auto_mkdir_glb_and_preview()
{
	String root_dir = "/tmp/kiln_issue1_mkdir_test";
	String out_glb = "/tmp/kiln_issue1_mkdir_test/a/b/out.glb";
	String out_png = "/tmp/kiln_issue1_mkdir_test/c/d/prev.png";
	kiln_issue1_export_bake_helpers::remove_tree_quiet(root_dir);
	defer kiln_issue1_export_bake_helpers::remove_tree_quiet(root_dir);

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	lang::EvalResult r = ev.eval(`crate = box(0.8, 0.8, 0.8) | color("#4c8c64")`);
	assert(r.ok, "Eval failed: %s", r.error);
	r.free();

	GlbExportStats st = glb::export_glb(&ev.scene, out_glb)!!;
	test::gt(st.bytes, (sz)0);
	test::eq(file::is_file(out_glb), true);

	GltfStream gs = gltf::open(out_glb)!!;
	defer gs.close();
	test::eq(gs.gltf.meshes.len(), (sz)1);

	preview::render_scene_to_file(&ev.scene, out_png, {
		.view = ISO,
		.width = 64,
		.height = 64,
	})!!;
	test::eq(file::is_file(out_png), true);

	image::Image img = image::png::load_file(out_png, mem)!!;
	defer img.free();
	test::eq(img.width, 64u);
	test::eq(img.height, 64u);
}

fn void test_issue1_cyl_cone_phase_dsl()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	lang::EvalResult r = ev.eval(
`cyl_0      = cyl(0.5, 1.0, segs=4)
cyl_45     = cyl(0.5, 1.0, segs=4, phase=45)
cone_45    = cone(0.5, 0, 1.0, segs=4, phase=45)
frustum_45 = cone(0.5, 0.2, 1.0, segs=4, phase_deg=45)
`);
	assert(r.ok, "cyl/cone phase eval failed: %s", r.error);
	r.free();

	// Default phase=0 places segs=4 corners on ±X and ±Z.
	PolyMesh* m_cyl0 = &ev.scene.find_part("cyl_0")!!.mesh;
	foreach (v : m_cyl0.verts)
	{
		bool on_x = math::abs(math::abs(v.x) - 0.5) < 1e-9 && math::abs(v.z) < 1e-9;
		bool on_z = math::abs(math::abs(v.z) - 0.5) < 1e-9 && math::abs(v.x) < 1e-9;
		test::eq(on_x || on_z, true);
	}

	// phase=45 aligns segs=4 square prism and pyramid corners to |x| == |z| == r * sqrt(0.5).
	double corner_half = 0.5 * math::sqrt(0.5);
	PolyMesh* m_cyl45 = &ev.scene.find_part("cyl_45")!!.mesh;
	test::eq(m_cyl45.verts.len(), (sz)8);
	foreach (v : m_cyl45.verts)
	{
		test::eq_approx(math::abs(v.x), corner_half, delta: 1e-9);
		test::eq_approx(math::abs(v.z), corner_half, delta: 1e-9);
	}

	PolyMesh* m_cone45 = &ev.scene.find_part("cone_45")!!.mesh;
	sz apex_count = 0;
	foreach (v : m_cone45.verts)
	{
		if (math::abs(v.x) < 1e-12 && math::abs(v.z) < 1e-12)
		{
			apex_count++;
			continue;
		}
		test::eq_approx(math::abs(v.x), corner_half, delta: 1e-9);
		test::eq_approx(math::abs(v.z), corner_half, delta: 1e-9);
	}
	test::eq(apex_count, (sz)1);

	// phase_deg alias works on frustum cone(0.5, 0.2, 1.0, segs=4, phase_deg=45).
	double corner_top = 0.2 * math::sqrt(0.5);
	PolyMesh* m_frustum = &ev.scene.find_part("frustum_45")!!.mesh;
	test::eq(m_frustum.verts.len(), (sz)8);
	foreach (v : m_frustum.verts)
	{
		double want = v.y > 0.0 ? corner_top : corner_half;
		test::eq_approx(math::abs(v.x), want, delta: 1e-9);
		test::eq_approx(math::abs(v.z), want, delta: 1e-9);
	}
}

fn void test_rigid_bake_dedup_and_auto_shared_materials()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	String out_glb = "/tmp/kiln_rigid_dedup_test.glb";
	defer (void)file::delete(out_glb);

	mem::@scoped(&tracker)
	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
`material tire = preset("rubber_tire")
material noisy_paint = pbr("#1a1e24", rough=0.22, metal=0.1) | bump(0.02 * fbm(36, 2))
material world_split = pbr("#aa2222", rough=0.4) | layer(color="#2222aa", mask=x > 0 ? 1.0 : 0.0)

def make_wheel() = cyl(0.35, 0.22, segs=16, axis=x) | mat(tire)

wheel_fl = make_wheel() | move( 0.8, 0.35,  1.2)
wheel_fr = make_wheel() | ry(180) | move(-0.8, 0.35,  1.2)
wheel_rl = make_wheel() | move( 0.8, 0.35, -1.2)
wheel_rr = make_wheel() | ry(180) | move(-0.8, 0.35, -1.2)

# Sideways-tipped copy must NOT alias upright wheels when using preset()
wheel_spare = make_wheel() | rx(90) | move(0.0, 0.2, -2.5)

# Two distinct parts sharing a mesh-independent procedural shader -> auto-promoted to shared_materials
hood = box(1.2, 0.15, 0.9) | move(0, 0.7, 1.0) | mat(noisy_paint)
roof = box(1.1, 0.10, 1.1) | move(0, 1.3, 0.0) | mat(noisy_paint)

# World-coordinate shader must NOT alias across shifted parts
panel_a = box(0.3, 0.3, 0.3) | move(-1.5, 0.2, 0.0) | mat(world_split)
panel_b = box(0.3, 0.3, 0.3) | move( 1.5, 0.2, 0.0) | mat(world_split)
`;
		lang::EvalResult ev_res = ev.eval(script);
		assert(ev_res.ok, "Rigid dedup eval failed: %s", ev_res.error);
		ev_res.free();

		tex::BakeCache cache;
		cache.init(&tracker);
		defer cache.free();

		tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
			.bake = { .res = 32, .ao_samples = 4 },
		}, &cache, &tracker)!!;
		defer baked.free();

		mesh::MatId tire_id = ev.scene.find_material("tire")!!;
		mesh::MatId paint_id = ev.scene.find_material("noisy_paint")!!;
		mesh::MatId world_id = ev.scene.find_material("world_split")!!;

		// 1. Mesh-independent shader auto-promoted to shared_materials (0 geometry map bakes for hood/roof).
		test::eq(baked.shared_materials.has_key(paint_id), true);
		test::eq(baked.find_part("hood")!!.textures.len(), (sz)0);
		test::eq(baked.find_part("roof")!!.textures.len(), (sz)0);

		// 2. Upright 4 wheels share 1 owned texture set on wheel_fl with prefix "wheel".
		tex::BakedPart* wfl = baked.find_part("wheel_fl")!!;
		tex::BakedPart* wfr = baked.find_part("wheel_fr")!!;
		tex::BakedPart* wrl = baked.find_part("wheel_rl")!!;
		tex::BakedPart* wrr = baked.find_part("wheel_rr")!!;
		tex::BakedPart* wsp = baked.find_part("wheel_spare")!!;
		test::eq(wfl.textures.len(), (sz)1);
		test::eq(wfr.textures.len(), (sz)0);
		test::eq(wrl.textures.len(), (sz)0);
		test::eq(wrr.textures.len(), (sz)0);
		test::eq(wfl.shared_label_prefix, "wheel");
		test::eq(@ok(wfr.find_shared_tex_ref(tire_id)), true);
		test::eq(@ok(wrl.find_shared_tex_ref(tire_id)), true);
		test::eq(@ok(wrr.find_shared_tex_ref(tire_id)), true);
		// Sideways-tipped wheel_spare must bake separately (up_preserved == false).
		test::eq(wsp.textures.len(), (sz)1);
		// World-coord panels must NOT alias.
		test::eq(baked.find_part("panel_a")!!.textures.len(), (sz)1);
		test::eq(baked.find_part("panel_b")!!.textures.len(), (sz)1);
		test::eq(@ok(baked.find_part("panel_b")!!.find_shared_tex_ref(world_id)), false);

		// Total geometry-map misses = 4 (wheel_fl + wheel_spare + panel_a + panel_b), NOT 9!
		test::eq(cache.misses, (sz)4);

		GlbExportStats st = glb::export_glb(&ev.scene, out_glb, { .baked = &baked })!!;
		test::gt(st.bytes, (sz)0);

		GltfStream stream = gltf::open(out_glb, &tracker)!!;
		defer stream.close();
		stream.load_all_buffers()!!;
		stream.load_all_images()!!;

		test::eq(kiln_issue1_export_bake_helpers::count_gltf_materials_named(&stream.gltf, "wheel_tire"), (sz)1);
		test::eq(kiln_issue1_export_bake_helpers::count_gltf_materials_named(&stream.gltf, "wheel_spare_tire"), (sz)1);
		test::eq(kiln_issue1_export_bake_helpers::count_gltf_materials_named(&stream.gltf, "noisy_paint"), (sz)1);
		test::eq(kiln_issue1_export_bake_helpers::count_gltf_materials_named(&stream.gltf, "panel_a_world_split"), (sz)1);
		test::eq(kiln_issue1_export_bake_helpers::count_gltf_materials_named(&stream.gltf, "panel_b_world_split"), (sz)1);

		String[4] wheel_names = { "wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr" };
		int wheel_mat_idx = kiln_issue1_export_bake_helpers::find_gltf_material_index(&stream.gltf, "wheel_tire");
		test::ge(wheel_mat_idx, 0);
		foreach (wn : wheel_names)
		{
			gltf::Mesh* gm = kiln_issue1_export_bake_helpers::find_gltf_mesh(&stream.gltf, wn);
			assert(gm != null, "Missing wheel mesh");
			test::eq(gm.primitives.len(), (sz)1);
			gltf::Primitive* pr = &gm.primitives[0];
			test::eq((int)pr.attributes["material"]!!, wheel_mat_idx);
			test::eq(@ok(pr.attributes.get("TEXCOORD_0")), true);
			test::eq(@ok(pr.attributes.get("TANGENT")), true);
		}
	};

	test::eq(tracker.has_leaks(), false);
}
