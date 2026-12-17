module kiln_bake_transfer_test_helpers;

import std::math;
import kiln::kmath;
import kiln::mesh;
import kiln::tex;

fn PolyMesh make_uv_quad_plane(double size = 1.0, double y_offset = 0.0, String tag = "", Allocator allocator = mem)
{
	PolyMesh p = mesh::prim_plane(size, size, 1, 1, allocator)!!;
	if (y_offset != 0.0) p.transform(kmath::mat4d_translate({ 0.0, y_offset, 0.0 }));
	// prim_plane single quad order: (-half,0,-half), (-half,0,+half), (+half,0,+half), (+half,0,-half)
	p.uvs.clear();
	p.uvs_auto = false;
	p.uvs.push({ 0.04f, 0.04f });
	p.uvs.push({ 0.04f, 0.96f });
	p.uvs.push({ 0.96f, 0.96f });
	p.uvs.push({ 0.96f, 0.04f });
	if (tag.len > 0) p.set_region_tag(tag);
	return p;
}

fn sz world_xz_to_texel(tex::BakedMaps* maps, float x, float z, double size = 1.0)
{
	float u = 0.04f + (x / (float)size + 0.5f) * 0.92f;
	float v = 0.04f + (z / (float)size + 0.5f) * 0.92f;
	int px = math::clamp((int)math::floor(u * (float)maps.width), 0, (int)maps.width - 1);
	int py = math::clamp((int)math::floor(v * (float)maps.height), 0, (int)maps.height - 1);
	return (sz)py * (sz)maps.width + (sz)px;
}

fn PolyMesh make_ridge_plane(
	int segs = 32,
	double half_w = 0.09,
	double peak_h = 0.025,
	Allocator allocator = mem)
{
	PolyMesh m = mesh::prim_plane(1.0, 1.0, segs, segs, allocator)!!;
	foreach (&v : m.verts)
	{
		double ax = math::abs(v.x);
		if (ax < half_w)
		{
			double c = math::cos(math::HALF_PI * ax / half_w);
			v.y += peak_h * c * c;
		}
	}
	return m;
}

fn PolyMesh make_groove_plane(
	int segs = 40,
	double half_w = 0.045,
	double depth = 0.032,
	Allocator allocator = mem)
{
	PolyMesh m = mesh::prim_plane(1.0, 1.0, segs, segs, allocator)!!;
	foreach (&v : m.verts)
	{
		double ax = math::abs(v.x);
		if (ax < half_w)
		{
			double c = math::cos(math::HALF_PI * ax / half_w);
			v.y -= depth * c * c;
		}
	}
	return m;
}

fn PolyMesh make_two_slab_low(Allocator allocator = mem)
{
	PolyMesh a = mesh::prim_plane(1.0, 1.0, 1, 1, allocator)!!;
	defer a.free();
	a.set_region_tag("a");
	a.uvs.clear();
	a.uvs_auto = false;
	a.uvs.push({ 0.05f, 0.10f });
	a.uvs.push({ 0.05f, 0.90f });
	a.uvs.push({ 0.45f, 0.90f });
	a.uvs.push({ 0.45f, 0.10f });

	PolyMesh b = mesh::prim_plane(1.0, 1.0, 1, 1, allocator)!!;
	defer b.free();
	b.transform(kmath::mat4d_translate({ 0.0, 0.012, 0.0 }));
	b.set_region_tag("b");
	b.uvs.clear();
	b.uvs_auto = false;
	b.uvs.push({ 0.55f, 0.10f });
	b.uvs.push({ 0.55f, 0.90f });
	b.uvs.push({ 0.95f, 0.90f });
	b.uvs.push({ 0.95f, 0.10f });

	PolyMesh combined;
	combined.init(allocator);
	combined.append(&a);
	combined.append(&b);
	return combined;
}

fn PolyMesh make_two_slab_high(Allocator allocator = mem)
{
	// Slab "a" sits flat at y = -0.008 (8 mm below low "a").
	PolyMesh a = mesh::prim_plane(1.0, 1.0, 16, 16, allocator)!!;
	defer a.free();
	a.transform(kmath::mat4d_translate({ 0.0, -0.008, 0.0 }));
	a.set_region_tag("a");

	// Slab "b" sits at y = +0.004 (4 mm above low "a", physically closer than high "a"!)
	// with a strong sinusoidal ridge wave so any cross-bake onto "a" tilts normals sharply.
	PolyMesh b = mesh::prim_plane(1.0, 1.0, 32, 32, allocator)!!;
	defer b.free();
	foreach (&v : b.verts)
	{
		v.y = 0.004 + 0.007 * math::sin(v.x * 40.0);
	}
	b.set_region_tag("b");

	PolyMesh combined;
	combined.init(allocator);
	combined.append(&a);
	combined.append(&b);
	return combined;
}

module kiln_bake_transfer_test @test;

import std::collections::map;
import std::core::mem::allocators;
import std::core::test;
import std::io::file;
import std::math;
import gltf;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;
import kiln_bake_transfer_test_helpers;

fn void test_ridge_normal_and_height_transfer()
{
	PolyMesh low = kiln_bake_transfer_test_helpers::make_uv_quad_plane();
	defer low.free();
	PolyMesh high = kiln_bake_transfer_test_helpers::make_ridge_plane(segs: 32, half_w: 0.09, peak_h: 0.025);
	defer high.free();

	tex::BakeTransferOptions tx_opts = tex::default_bake_transfer_options();
	tx_opts.distance = 0.05f;
	tx_opts.cage_offset = 0.01f;
	tx_opts.bake_height = true;
	tx_opts.ao_samples = 8;

	tex::BakeTransferResult res = tex::bake_transfer(
		&high,
		&low,
		{ .res = 128, .threads = 4 },
		tx_opts,
		mem)!!;
	defer res.free();

	test::eq(res.transfer.width, 128u);
	test::eq(res.transfer.height, 128u);
	test::eq(res.transfer.has_normal, true);
	test::eq(res.transfer.has_height, true);

	// Flank of the ridge (`x = 0.045`) has a ~24 deg slope -> strong tangent X deviation.
	sz flank_idx = kiln_bake_transfer_test_helpers::world_xz_to_texel(&res.maps, 0.045f, 0.0f);
	test::eq(res.maps.valid[flank_idx], true);
	test::eq(res.transfer.hit_valid[flank_idx], true);
	Vec3f nt_flank = res.transfer.tangent_normal[flank_idx];
	test::gt(math::abs(nt_flank.x) + math::abs(nt_flank.y), 0.20f);
	test::gt(nt_flank.z, 0.5f);

	// Ridge peak (`x = 0.0`) sits above y = 0 -> height > 0.5.
	sz peak_idx = kiln_bake_transfer_test_helpers::world_xz_to_texel(&res.maps, 0.0f, 0.0f);
	test::gt(res.transfer.transfer_height[peak_idx], 0.65f);

	// Flat outer margin (`x = -0.35`) remains near (0, 0, 1) and height ~ 0.5.
	sz flat_idx = kiln_bake_transfer_test_helpers::world_xz_to_texel(&res.maps, -0.35f, 0.0f);
	test::eq(res.maps.valid[flat_idx], true);
	Vec3f nt_flat = res.transfer.tangent_normal[flat_idx];
	test::lt(math::abs(nt_flat.x) + math::abs(nt_flat.y), 0.02f);
	test::gt(nt_flat.z, 0.99f);
	test::eq_approx(res.transfer.transfer_height[flat_idx], 0.5, delta: 0.02);

	// Multi-thread determinism check (`threads = 1` matches `threads = 4`).
	tx_opts.threads = 1;
	tex::BakeTransferResult res_t1 = tex::bake_transfer(
		&high,
		&low,
		{ .res = 128, .threads = 1 },
		tx_opts,
		mem)!!;
	defer res_t1.free();
	test::eq_approx(res.transfer.tangent_normal[flank_idx].x, res_t1.transfer.tangent_normal[flank_idx].x, delta: 1e-5);
	test::eq_approx(res.transfer.tangent_normal[flank_idx].y, res_t1.transfer.tangent_normal[flank_idx].y, delta: 1e-5);
	test::eq_approx(res.transfer.tangent_normal[flank_idx].z, res_t1.transfer.tangent_normal[flank_idx].z, delta: 1e-5);
}

fn void test_sphere_subsurf_transfer_auto_unwrap()
{
	PolyMesh low = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer low.free();
	// Subdivided high-poly creased box with a raised 6 cm dome bump on +Y top face.
	PolyMesh high = mesh::op_subsurf(&low, 3, true, allocator: mem)!!;
	defer high.free();
	foreach (&v : high.verts)
	{
		if (v.y > 0.2)
		{
			double r = math::sqrt(v.x * v.x + v.z * v.z);
			if (r < 0.25)
			{
				double c = math::cos(math::HALF_PI * r / 0.25);
				v.y += 0.06 * c * c;
			}
		}
	}

	// Low has no UVs initially; bake_transfer auto-unwraps on a scratch clone.
	tex::BakeTransferResult res = tex::bake_transfer(
		&high,
		&low,
		{ .res = 128, .threads = 4 },
		{ .distance = 0.14f, .cage_offset = 0.04f, .bake_normal = true, .bake_ao = true, .bake_curvature = true, .ao_samples = 16 },
		mem)!!;
	defer res.free();

	sz deviated = 0;
	sz hits = 0;
	for (sz i = 0; i < res.transfer.hit_valid.len; i++)
	{
		if (!res.transfer.hit_valid[i]) continue;
		hits++;
		Vec3f nt = res.transfer.tangent_normal[i];
		if (math::abs(nt.x) + math::abs(nt.y) > 0.20f) deviated++;
	}
	test::gt(hits, (sz)1000);
	test::gt(deviated, (sz)100);

	// Also verify curved low-poly sphere vs high-res displaced sphere.
	PolyMesh low_sph = mesh::prim_sphere(0.5, segs: 12, rings: 8)!!;
	defer low_sph.free();
	PolyMesh high_sph = mesh::prim_sphere(0.5, segs: 36, rings: 24)!!;
	defer high_sph.free();
	foreach (&v : high_sph.verts)
	{
		double band = math::exp(-((v.y * v.y) / 0.008));
		Vec3d dir = kmath::vec3d_safe_norm(*v);
		*v += dir * (0.025 * band);
	}
	tex::BakeTransferResult sph_res = tex::bake_transfer(
		&high_sph,
		&low_sph,
		{ .res = 128, .threads = 4 },
		{ .distance = 0.08f, .cage_offset = 0.02f, .bake_normal = true, .bake_ao = true, .bake_curvature = true, .ao_samples = 8 },
		mem)!!;
	defer sph_res.free();

	sz sph_dev = 0;
	for (sz i = 0; i < sph_res.transfer.hit_valid.len; i++)
	{
		if (!sph_res.transfer.hit_valid[i]) continue;
		Vec3f nt = sph_res.transfer.tangent_normal[i];
		if (math::abs(nt.x) + math::abs(nt.y) > 0.20f) sph_dev++;
	}
	test::gt(sph_dev, (sz)100);
}

fn void test_concave_groove_ao_and_curvature_transfer()
{
	PolyMesh low = kiln_bake_transfer_test_helpers::make_uv_quad_plane();
	defer low.free();
	PolyMesh high = kiln_bake_transfer_test_helpers::make_groove_plane(segs: 40, half_w: 0.045, depth: 0.035);
	defer high.free();

	tex::BakeTransferOptions tx_opts = tex::default_bake_transfer_options();
	tx_opts.distance = 0.06f;
	tx_opts.cage_offset = 0.015f;
	tx_opts.ao_samples = 32;

	tex::BakeTransferResult res = tex::bake_transfer(
		&high,
		&low,
		{ .res = 128, .threads = 4 },
		tx_opts,
		mem)!!;
	defer res.free();

	sz groove_idx = kiln_bake_transfer_test_helpers::world_xz_to_texel(&res.maps, 0.0f, 0.0f);
	sz flat_idx = kiln_bake_transfer_test_helpers::world_xz_to_texel(&res.maps, -0.35f, 0.0f);

	test::eq(res.transfer.hit_valid[groove_idx], true);
	test::eq(res.transfer.hit_valid[flat_idx], true);

	// Bottom of concave groove must be noticeably darker in AO and negative in curvature.
	test::lt(res.maps.ao[groove_idx], res.maps.ao[flat_idx] - 0.12f);
	test::lt(res.maps.curvature[groove_idx], -0.15f);
	test::gt(res.maps.cavity[groove_idx], 0.20f);
	test::eq_approx(res.maps.curvature[flat_idx], 0.0, delta: 0.05);
}

fn void test_match_tags_prevents_cross_bake()
{
	PolyMesh low = kiln_bake_transfer_test_helpers::make_two_slab_low();
	defer low.free();
	PolyMesh high = kiln_bake_transfer_test_helpers::make_two_slab_high();
	defer high.free();

	// With match_tags = true, slab "a" must select high "a" (flat) even though high "b" (wavy) is closer.
	tex::BakeTransferOptions opts_match = tex::default_bake_transfer_options();
	opts_match.distance = 0.03f;
	opts_match.cage_offset = 0.015f;
	opts_match.bake_ao = false;
	opts_match.bake_curvature = false;
	opts_match.match_tags = true;

	tex::BakeTransferResult res_match = tex::bake_transfer(
		&high,
		&low,
		{ .res = 128, .threads = 2 },
		opts_match,
		mem)!!;
	defer res_match.free();

	// With match_tags = false, slab "a" hits physically closer slab "b" and picks up its wavy normals.
	tex::BakeTransferOptions opts_nomatch = opts_match;
	opts_nomatch.match_tags = false;
	opts_nomatch.no_match_tags = true;

	tex::BakeTransferResult res_nomatch = tex::bake_transfer(
		&high,
		&low,
		{ .res = 128, .threads = 2 },
		opts_nomatch,
		mem)!!;
	defer res_nomatch.free();

	// Sample across left-half UV region belonging to slab "a" (u in [0.10, 0.40], v = 0.50).
	float max_dev_match = 0.0f;
	float max_dev_nomatch = 0.0f;
	uint y = 64;
	for (uint x = 14; x <= 50; x++)
	{
		sz idx = (sz)y * 128 + (sz)x;
		test::eq(res_match.transfer.hit_valid[idx], true);
		Vec3f nm = res_match.transfer.tangent_normal[idx];
		float dm = math::abs(nm.x) + math::abs(nm.y);
		if (dm > max_dev_match) max_dev_match = dm;

		Vec3f nn = res_nomatch.transfer.tangent_normal[idx];
		float dn = math::abs(nn.x) + math::abs(nn.y);
		if (dn > max_dev_nomatch) max_dev_nomatch = dn;
	}
	test::lt(max_dev_match, 0.04f);
	test::gt(max_dev_nomatch, 0.15f);
}

fn void test_scene_bake_source_pipeline_clone_cache_and_flat_material()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId skin_mat = scene.upsert_material({
		.name = "flat_clay",
		.base_color = { 0.72f, 0.68f, 0.64f, 1.0f },
		.roughness = 0.60f,
	});

	PolyMesh low = kiln_bake_transfer_test_helpers::make_uv_quad_plane();
	low.set_material(skin_mat);
	scene.set_part("body", low);

	// Missing part returns PART_NOT_FOUND; NaN distance returns INVALID_OP_ARGS.
	PolyMesh dummy_high = kiln_bake_transfer_test_helpers::make_ridge_plane(segs: 8);
	test::@error(scene.set_part_bake_source("missing", dummy_high), mesh::PART_NOT_FOUND);
	test::@error(scene.set_part_bake_source("body", dummy_high, distance: float::nan), mesh::INVALID_OP_ARGS);
	dummy_high.free();

	PolyMesh high = kiln_bake_transfer_test_helpers::make_ridge_plane(segs: 32, half_w: 0.09, peak_h: 0.025);
	scene.set_part_bake_source("body", high, distance: 0.05f, cage_offset: 0.01f)!!;
	test::eq(scene.has_bake_sources(), true);

	// Deep-clone Scene and drop original to verify independent bake_source ownership.
	mesh::Scene cloned = scene.clone(mem);
	defer cloned.free();
	test::eq(cloned.has_bake_sources(), true);
	test::eq(cloned.find_part("body")!!.has_bake_source, true);

	tex::BakeCache cache;
	cache.init(mem);
	defer cache.free();

	// Bake with NO procedural shader: flat material MUST still emit a non-flat normal map!
	tex::SceneBakeOptions bake_opts = {
		.bake = { .res = 128, .ao_samples = 16, .threads = 4 },
	};
	tex::BakedScene baked1 = tex::bake_scene(&cloned, null, bake_opts, &cache, mem)!!;
	defer baked1.free();

	test::eq(cache.misses, (sz)1);
	test::eq(cache.hits, (sz)0);
	tex::BakedPart* bp = baked1.find_part("body")!!;
	tex::BakedPbrTextures* btex = bp.find_texture(skin_mat)!!;
	test::eq(btex.omit_normal, false);
	test::eq(btex.normal_rgb.len, (sz)(128 * 128 * 3));

	sz non_flat_normals = 0;
	for (sz i = 0; i < 128 * 128; i++)
	{
		int dr = math::abs((int)btex.normal_rgb[i * 3 + 0] - 128);
		int dg = math::abs((int)btex.normal_rgb[i * 3 + 1] - 128);
		if (dr + dg > 20) non_flat_normals++;
	}
	test::gt(non_flat_normals, (sz)150);

	// Second bake_scene hits BakeCache.
	tex::BakedScene baked2 = tex::bake_scene(&cloned, null, bake_opts, &cache, mem)!!;
	defer baked2.free();
	test::eq(cache.hits, (sz)1);
	test::eq(cache.misses, (sz)1);
	tex::BakedPbrTextures* btex2 = baked2.find_part("body")!!.find_texture(skin_mat)!!;
	assert(mem::equals(btex.normal_rgb, btex2.normal_rgb), "Cached transfer normal_rgb mismatch");

	// Modifying bake_source invalidates BakeCache!
	ScenePart* sp_cloned = cloned.find_part("body")!!;
	foreach (&v : sp_cloned.bake_source.verts) v.y *= 1.4;
	tex::BakedScene baked3 = tex::bake_scene(&cloned, null, bake_opts, &cache, mem)!!;
	defer baked3.free();
	test::eq(cache.misses, (sz)2);
	test::eq(cache.hits, (sz)1);

	// Procedural shader composes cleanly with transferred macro normal via RNM.
	DString err;
	err.init(mem);
	defer err.free();
	lang::Program ast = lang::parse_program(
		"material flat_clay = pbr(color=\"#b8a898\", rough=0.55, height=fbm(24.0, 2, seed=7) * 0.015)\n",
		mem, &err)!!;
	defer ast.free();
	HashMap {MatId, tex::TexProgram} shaders;
	shaders.init(mem);
	defer
	{
		shaders.@each_entry(; entry)
		{
			entry.value.free();
		};
		shaders.free();
	}
	lang::Stmt* stmt = ast.stmt(ast.top_stmts[0]);
	shaders[skin_mat] = tex::compile_tex_program(&ast, stmt.material.value, {}, mem, &err)!!;

	tex::BakedScene baked_proc = tex::bake_scene(&cloned, &shaders, bake_opts, &cache, mem)!!;
	defer baked_proc.free();
	// Reuses geometry + transfer maps from cache even with a new shader!
	test::eq(cache.hits, (sz)2);
	tex::BakedPbrTextures* proc_tex = baked_proc.find_part("body")!!.find_texture(skin_mat)!!;
	assert(!mem::equals(proc_tex.normal_rgb, btex.normal_rgb), "RNM composition should add procedural micro-bump");

	// Clear bake source cleanly.
	test::eq(cloned.clear_part_bake_source("body"), true);
	test::eq(cloned.has_bake_sources(), false);
	test::eq(cloned.clear_part_bake_source("missing"), false);
}

fn void test_shared_atlas_and_merge_with_partial_bake_sources()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId mat_a = scene.upsert_material({ .name = "mat_a", .base_color = { 0.8f, 0.5f, 0.4f, 1.0f }, .roughness = 0.5f });
	MatId mat_b = scene.upsert_material({ .name = "mat_b", .base_color = { 0.3f, 0.4f, 0.7f, 1.0f }, .roughness = 0.4f });

	PolyMesh part_a = kiln_bake_transfer_test_helpers::make_uv_quad_plane();
	part_a.set_material(mat_a);
	scene.set_part("part_a", part_a);
	PolyMesh high_a = kiln_bake_transfer_test_helpers::make_ridge_plane(segs: 24, half_w: 0.09, peak_h: 0.025);
	scene.set_part_bake_source("part_a", high_a, distance: 0.05f, cage_offset: 0.01f)!!;

	PolyMesh part_b = mesh::prim_box(0.3, 0.3, 0.3)!!;
	part_b.transform(kmath::mat4d_translate({ 1.2, 0.15, 0.0 }));
	part_b.set_material(mat_b);
	scene.set_part("part_b", part_b);

	// Shared scene atlas mode (`single_atlas = true`) transfers part_a without corrupting part_b.
	tex::BakedScene atlas_baked = tex::bake_scene(&scene, null, {
		.bake = { .res = 128, .ao_samples = 8 },
		.single_atlas = true,
	}, null, mem)!!;
	defer atlas_baked.free();
	test::eq(atlas_baked.has_shared_atlas, true);
	test::eq(atlas_baked.shared_atlas.omit_normal, false);
	sz atlas_non_flat = 0;
	for (sz i = 0; i < 128 * 128; i++)
	{
		int dr = math::abs((int)atlas_baked.shared_atlas.normal_rgb[i * 3 + 0] - 128);
		int dg = math::abs((int)atlas_baked.shared_atlas.normal_rgb[i * 3 + 1] - 128);
		if (dr + dg > 20) atlas_non_flat++;
	}
	test::gt(atlas_non_flat, (sz)80);

	// Merge-all mode (`merge_all = true`) transfers part_a onto its merged triangles.
	tex::BakedScene merged_baked = tex::bake_scene(&scene, null, {
		.bake = { .res = 128, .ao_samples = 8 },
		.merge_all = true,
	}, null, mem)!!;
	defer merged_baked.free();
	test::eq(merged_baked.merged, true);
	tex::BakedPbrTextures* mtex = merged_baked.find_part("merged")!!.find_texture(mat_a)!!;
	test::eq(mtex.omit_normal, false);
	sz merged_non_flat = 0;
	for (sz i = 0; i < 128 * 128; i++)
	{
		int dr = math::abs((int)mtex.normal_rgb[i * 3 + 0] - 128);
		int dg = math::abs((int)mtex.normal_rgb[i * 3 + 1] - 128);
		if (dr + dg > 20) merged_non_flat++;
	}
	test::gt(merged_non_flat, (sz)80);
}

fn void test_apply_bake_transfer_error_and_idempotence()
{
	PolyMesh low = kiln_bake_transfer_test_helpers::make_uv_quad_plane();
	defer low.free();
	TriMesh low_tri = low.triangulate(mem);
	defer low_tri.free();
	mesh::compute_tangents(&low_tri);

	PolyMesh high = kiln_bake_transfer_test_helpers::make_ridge_plane(segs: 20);
	defer high.free();

	// Empty high mesh returns BAKE_INVALID_ARGS.
	PolyMesh empty_high;
	empty_high.init(mem);
	defer empty_high.free();
	tex::BakedMaps maps = tex::bake_geometry_maps(&low, &low_tri, null, { .res = 64, .disable_ao = true }, mem)!!;
	defer maps.free();
	test::@error(tex::apply_bake_transfer(&maps, &low_tri, &empty_high, tex::default_bake_transfer_options(), mem), tex::BAKE_INVALID_ARGS);

	// Calling apply_bake_transfer directly on an already-dilated BakedMaps works cleanly.
	tex::BakeTransferOptions opts = tex::default_bake_transfer_options();
	opts.distance = 0.05f;
	opts.ao_samples = 8;
	tex::TransferredMaps tx = tex::apply_bake_transfer(&maps, &low_tri, &high, opts, mem)!!;
	defer tx.free();

	sz flank = kiln_bake_transfer_test_helpers::world_xz_to_texel(&maps, 0.045f, 0.0f);
	test::eq(tx.hit_valid[flank], true);
	test::gt(math::abs(tx.tangent_normal[flank].x) + math::abs(tx.tangent_normal[flank].y), 0.20f);
}

fn void test_zero_leaks_and_glb_normal_export()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	String out_glb = "/tmp/kiln_bake_transfer_glb_test.glb";
	defer (void)file::delete(out_glb);

	{
		mesh::Scene scene;
		scene.init(&tracker);
		defer scene.free();

		MatId mat_id = scene.upsert_material({
			.name = "sculpt_clay",
			.base_color = { 0.75f, 0.70f, 0.65f, 1.0f },
			.roughness = 0.55f,
		});

		PolyMesh low = kiln_bake_transfer_test_helpers::make_uv_quad_plane(1.0, 0.0, "body", &tracker);
		low.set_material(mat_id);
		scene.set_part("body", low);

		PolyMesh high = kiln_bake_transfer_test_helpers::make_ridge_plane(segs: 24, half_w: 0.09, peak_h: 0.025, allocator: &tracker);
		high.set_region_tag("body");
		scene.set_part_bake_source("body", high, distance: 0.05f, cage_offset: 0.01f, bake_height: true)!!;

		// Standalone bake_transfer with auto-unwrap under TrackingAllocator.
		PolyMesh box_low = mesh::prim_box(0.5, 0.5, 0.5, &tracker)!!;
		defer box_low.free();
		PolyMesh box_high = mesh::op_subsurf(&box_low, 2, true, allocator: &tracker)!!;
		defer box_high.free();
		tex::BakeTransferResult btr = tex::bake_transfer(
			&box_high,
			&box_low,
			{ .res = 64, .threads = 2 },
			{ .distance = 0.08f, .ao_samples = 8, .threads = 2 },
			&tracker)!!;
		btr.free();

		mesh::Scene cloned = scene.clone(&tracker);
		defer cloned.free();

		tex::BakeCache cache;
		cache.init(&tracker);
		defer cache.free();

		tex::BakedScene baked = tex::bake_scene(&cloned, null, {
			.bake = { .res = 64, .ao_samples = 8, .threads = 2 },
		}, &cache, &tracker)!!;
		defer baked.free();

		// Export to GLB and confirm normalTexture was emitted on the flat material.
		GlbExportStats st = glb::export_glb(&cloned, out_glb, { .baked = &baked })!!;
		test::eq(st.materials, (sz)1);

		// Replacing and removing parts frees attached bake sources cleanly.
		cloned.set_part("body", mesh::prim_box(0.2, 0.2, 0.2, &tracker)!!);
		test::eq(cloned.find_part("body")!!.has_bake_source, false);
		test::eq(cloned.remove_part("body"), true);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);

	GltfStream gs = gltf::open(out_glb)!!;
	defer gs.close();
	gs.load_all_buffers()!!;
	test::eq(gs.gltf.materials.len(), (sz)1);
	test::ge(gs.gltf.materials[0].normalTexture.source, 0);
}
