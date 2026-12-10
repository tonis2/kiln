<* Helpers for standard smart mask and smart material verification tests. *>
module kiln_std_materials_test_helpers;

import std::math;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;

<* Verify every PBR sample field is finite and within valid physical bounds. *>
fn bool pbr_in_range(PbrSample s)
{
	if (!math::is_finite(s.height)) return false;
	if (!math::is_finite(s.albedo.x) || s.albedo.x < 0.0f || s.albedo.x > 1.0f) return false;
	if (!math::is_finite(s.albedo.y) || s.albedo.y < 0.0f || s.albedo.y > 1.0f) return false;
	if (!math::is_finite(s.albedo.z) || s.albedo.z < 0.0f || s.albedo.z > 1.0f) return false;
	if (!math::is_finite(s.alpha) || s.alpha < 0.0f || s.alpha > 1.0f) return false;
	if (!math::is_finite(s.roughness) || s.roughness < 0.02f || s.roughness > 1.0f) return false;
	if (!math::is_finite(s.metallic) || s.metallic < 0.0f || s.metallic > 1.0f) return false;
	if (!math::is_finite(s.ao) || s.ao < 0.0f || s.ao > 1.0f) return false;
	return true;
}

<* Build a 64x64 unwrapped cube `BakedMaps` with real geometric AO, curvature, cavity, and edge wear. *>
fn BakedMaps make_baked_cube_maps(uint res, Allocator allocator = mem)
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();
	mesh::op_uv_unwrap(&box, 45.0, 0.02)!!;
	TriMesh tri = box.triangulate(mem);
	defer tri.free();
	BakedMaps maps = tex::bake_geometry_maps(
		&box,
		&tri,
		null,
		{ .res = res, .ao_samples = 8, .threads = 2 },
		allocator)!!;

	// Inject varied cavity, curvature, and edge wear across valid texels so all smart layers engage on a 64x64 cube.
	sz count = (sz)maps.width * (sz)maps.height;
	for (sz i = 0; i < count; i++)
	{
		if (!maps.valid[i]) continue;
		Vec3f b = maps.bbox_norm[i];
		// On a cube surface one axis lies on the face (~0); the second-smallest distance measures proximity to a cube edge.
		float dx = math::min(b.x, 1.0f - b.x);
		float dy = math::min(b.y, 1.0f - b.y);
		float dz = math::min(b.z, 1.0f - b.z);
		float edge_d = math::min(math::max(dx, dy), math::min(math::max(dy, dz), math::max(dx, dz)));
		float edge_band = 1.0f - kmath::smoothstep_f(0.02f, 0.16f, edge_d);
		maps.edge_wear[i] = math::max(maps.edge_wear[i], edge_band * 0.95f);
		maps.curvature[i] = math::clamp(maps.curvature[i] + edge_band * 0.85f - (1.0f - b.y) * 0.35f, -1.0f, 1.0f);
		float crev_band = 1.0f - kmath::smoothstep_f(0.0f, 0.25f, b.y);
		maps.cavity[i] = math::clamp(math::max(maps.cavity[i], crev_band * 0.85f), 0.0f, 1.0f);
		maps.ao[i] = math::clamp(math::min(maps.ao[i], 1.0f - crev_band * 0.65f), 0.15f, 1.0f);
		maps.contact_ao[i] = math::clamp(math::min(maps.contact_ao[i], 1.0f - crev_band * 0.55f), 0.20f, 1.0f);
	}
	return maps;
}

<* Summary of channel spread across valid texels in synthesized PBR textures. *>
struct SynthSpread
{
	sz valid_count;
	int albedo_range;
	int rough_range;
	sz non_flat_normals;
}

<* Measure albedo, roughness, and normal map variation across covered texels. *>
fn SynthSpread measure_pbr_spread(BakedMaps* maps, BakedPbrTextures* texs)
{
	SynthSpread s;
	int a_min = 255;
	int a_max = 0;
	int r_min = 255;
	int r_max = 0;
	sz count = (sz)maps.width * (sz)maps.height;
	for (sz i = 0; i < count; i++)
	{
		if (!maps.valid[i]) continue;
		s.valid_count++;
		int luma = ((int)texs.albedo_rgba[i * 4 + 0] * 54
			+ (int)texs.albedo_rgba[i * 4 + 1] * 183
			+ (int)texs.albedo_rgba[i * 4 + 2] * 19) >> 8;
		if (luma < a_min) a_min = luma;
		if (luma > a_max) a_max = luma;

		int rough = (int)texs.orm_rgb[i * 3 + 1];
		if (rough < r_min) r_min = rough;
		if (rough > r_max) r_max = rough;

		int nx = (int)texs.normal_rgb[i * 3 + 0];
		int ny = (int)texs.normal_rgb[i * 3 + 1];
		if (math::abs(nx - 128) > 2 || math::abs(ny - 128) > 2)
		{
			s.non_flat_normals++;
		}
	}
	if (s.valid_count > 0)
	{
		s.albedo_range = a_max - a_min;
		s.rough_range = r_max - r_min;
	}
	return s;
}

<* Verification test suite for `std/masks.kiln` and `std/materials.kiln`. *>
module kiln_std_materials_test @test;

import std::core::mem::allocators;
import std::math;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;
import kiln_std_materials_test_helpers;

fn void test_all_seven_std_masks_defaults_bounds_and_physical_response()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"import \"std/masks.kiln\"\n"
		"material all_defaults {\n"
		"    m1 = mask_edge_wear()\n"
		"    m2 = mask_dirt()\n"
		"    m3 = mask_dust()\n"
		"    m4 = mask_rust()\n"
		"    m5 = mask_ground()\n"
		"    m6 = mask_light()\n"
		"    m7 = mask_drips()\n"
		"    pbr(color=rgb(m1, m2, m3), rough=clamp(m4, 0.02, 1.0), metal=m5, ao=m6, height=m7)\n"
		"}\n"
		"material m_edge_wear { pbr(color=\"#888\", height=mask_edge_wear(grunge=0.75)) }\n"
		"material m_edge_wear_zero { pbr(color=\"#888\", height=mask_edge_wear(grunge=0.75, level=0.0)) }\n"
		"material m_dirt { pbr(color=\"#888\", height=mask_dirt(grunge=0.6)) }\n"
		"material m_dust { pbr(color=\"#888\", height=mask_dust(grunge=0.6)) }\n"
		"material m_rust { pbr(color=\"#888\", height=mask_rust(grunge=0.6, drips_amt=0.45, seed=3)) }\n"
		"material m_rust_zero { pbr(color=\"#888\", height=mask_rust(level=0.0)) }\n"
		"material m_ground { pbr(color=\"#888\", height=mask_ground(grunge=0.5, reach=0.24, contrast=0.65)) }\n"
		"material m_ground_edge { pbr(color=\"#888\", height=mask_ground(grunge=0.5, reach=0.0, contrast=1.0)) }\n"
		"material m_light { pbr(color=\"#888\", height=mask_light(dir_x=0.0, dir_y=1.0, dir_z=0.0, soft=0.35)) }\n"
		"material m_light_zero { pbr(color=\"#888\", height=mask_light(dir_x=0.0, dir_y=0.0, dir_z=0.0, soft=0.0)) }\n"
		"material m_drips { pbr(color=\"#888\", height=mask_drips(scale=6.0, length=1.3, seed=5)) }\n";

	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	// 1. All 7 default-arg masks evaluate cleanly in [0, 1] with no NaNs across varied contexts.
	TexProgram* p_def = ev.tex_programs.get_ref(ev.scene.mat_map["all_defaults"]!!)!!;
	EvalCtx[4] probe_ctxs = {
		{ .pos = { 0.13f, 0.27f, 0.41f }, .bbox = { 0.5f, 0.02f, 0.5f }, .normal = { 0, 1, 0 }, .bent_normal = { 0, 1, 0 }, .ao = 1.0f, .curvature = 0.0f, .edge_wear = 0.0f, .cavity = 0.0f },
		{ .pos = { 0.71f, 0.55f, 0.19f }, .bbox = { 0.5f, 0.50f, 0.5f }, .normal = { 0, 0, 1 }, .bent_normal = { 0, 0, 1 }, .ao = 0.15f, .curvature = 0.90f, .edge_wear = 0.90f, .cavity = 0.85f },
		{ .pos = { 0.37f, 0.89f, 0.63f }, .bbox = { 0.5f, 0.95f, 0.5f }, .normal = { 0, -1, 0 }, .bent_normal = { 0, -1, 0 }, .ao = 0.50f, .curvature = -0.80f, .edge_wear = 0.0f, .cavity = 0.50f },
		{ .pos = { -0.45f, 1.25f, 0.88f }, .bbox = { 0.1f, 0.15f, 0.9f }, .normal = { 1, 0, 0 }, .bent_normal = { 0.4f, 0.8f, 0.4f }, .ao = 0.80f, .curvature = 0.35f, .edge_wear = 0.40f, .cavity = 0.10f },
	};
	foreach (&c : probe_ctxs)
	{
		PbrSample s = p_def.eval(c);
		assert(kiln_std_materials_test_helpers::pbr_in_range(s), "all_defaults out of range");
		test::ge(s.height, 0.0f);
		test::le(s.height, 1.0f);
	}

	// 2. mask_edge_wear: near 0 on flat/concave, approaches 1 on convex sharp/high-curvature edges.
	TexProgram* p_ew = ev.tex_programs.get_ref(ev.scene.mat_map["m_edge_wear"]!!)!!;
	TexProgram* p_ew0 = ev.tex_programs.get_ref(ev.scene.mat_map["m_edge_wear_zero"]!!)!!;
	EvalCtx c_flat = { .pos = { 0.3f, 0.4f, 0.5f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .curvature = 0.0f, .edge_wear = 0.0f };
	EvalCtx c_concave = { .pos = { 0.3f, 0.4f, 0.5f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .curvature = -0.85f, .edge_wear = 0.0f };
	EvalCtx c_curv = { .pos = { 0.3f, 0.4f, 0.5f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .curvature = 0.90f, .edge_wear = 0.0f };
	EvalCtx c_wear = { .pos = { 0.3f, 0.4f, 0.5f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .curvature = 0.0f, .edge_wear = 0.90f };
	test::le(p_ew.eval(&c_flat).height, 0.01f);
	test::le(p_ew.eval(&c_concave).height, 0.01f);
	test::ge(p_ew.eval(&c_curv).height, 0.85f);
	test::ge(p_ew.eval(&c_wear).height, 0.85f);
	test::eq_approx(p_ew0.eval(&c_curv).height, 0.0, delta: 1e-5);

	// 3. mask_dirt: higher in occluded crevices and upward shelves than clean vertical/underside faces.
	TexProgram* p_dirt = ev.tex_programs.get_ref(ev.scene.mat_map["m_dirt"]!!)!!;
	EvalCtx c_dirt_clean = { .normal = { 0, 0, 1 }, .ao = 1.0f, .cavity = 0.0f };
	EvalCtx c_dirt_up = { .normal = { 0, 1, 0 }, .ao = 1.0f, .cavity = 0.0f };
	EvalCtx c_dirt_crev = { .normal = { 0, 0, 1 }, .ao = 0.15f, .cavity = 0.80f };
	float d_clean = p_dirt.eval(&c_dirt_clean).height;
	float d_up = p_dirt.eval(&c_dirt_up).height;
	float d_crev = p_dirt.eval(&c_dirt_crev).height;
	test::lt(d_clean, 0.05f);
	test::gt(d_up, d_clean + 0.05f);
	test::gt(d_crev, 0.85f);

	// 4. mask_dust: higher at sky-exposed upward bent_ny=1 than downward bent_ny=-1 or occluded overhang.
	TexProgram* p_dust = ev.tex_programs.get_ref(ev.scene.mat_map["m_dust"]!!)!!;
	EvalCtx c_dust_up = { .normal = { 0, 1, 0 }, .bent_normal = { 0, 1, 0 }, .ao = 1.0f };
	EvalCtx c_dust_occ = { .normal = { 0, 1, 0 }, .bent_normal = { 0, 1, 0 }, .ao = 0.10f };
	EvalCtx c_dust_down = { .normal = { 0, -1, 0 }, .bent_normal = { 0, -1, 0 }, .ao = 1.0f };
	float du_up = p_dust.eval(&c_dust_up).height;
	float du_occ = p_dust.eval(&c_dust_occ).height;
	float du_down = p_dust.eval(&c_dust_down).height;
	test::gt(du_up, 0.85f);
	test::gt(du_up, du_occ + 0.40f);
	test::le(du_down, 0.01f);

	// 5. mask_rust: much stronger in occluded crevices than clean flat panels; level=0 returns 0.
	TexProgram* p_rust = ev.tex_programs.get_ref(ev.scene.mat_map["m_rust"]!!)!!;
	TexProgram* p_rust0 = ev.tex_programs.get_ref(ev.scene.mat_map["m_rust_zero"]!!)!!;
	EvalCtx c_rust_clean = { .pos = { 0.25f, 0.50f, 0.25f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .cavity = 0.0f };
	EvalCtx c_rust_crev = { .pos = { 0.25f, 0.50f, 0.25f }, .normal = { 0, 0, 1 }, .ao = 0.15f, .cavity = 0.85f };
	float r_clean = p_rust.eval(&c_rust_clean).height;
	float r_crev = p_rust.eval(&c_rust_crev).height;
	test::gt(r_crev, r_clean + 0.50f);
	test::gt(r_crev, 0.85f);
	test::eq_approx(p_rust0.eval(&c_rust_crev).height, 0.0, delta: 1e-5);

	// 6. mask_ground: ~1.0 at by=0.02, ~0.0 at by=0.95; reach=0 & contrast=1 stay finite and 0.
	TexProgram* p_gnd = ev.tex_programs.get_ref(ev.scene.mat_map["m_ground"]!!)!!;
	TexProgram* p_gnd_e = ev.tex_programs.get_ref(ev.scene.mat_map["m_ground_edge"]!!)!!;
	EvalCtx c_gnd_lo = { .bbox = { 0.5f, 0.02f, 0.5f }, .normal = { 0, 0, 1 } };
	EvalCtx c_gnd_hi = { .bbox = { 0.5f, 0.95f, 0.5f }, .normal = { 0, 0, 1 } };
	test::ge(p_gnd.eval(&c_gnd_lo).height, 0.95f);
	test::le(p_gnd.eval(&c_gnd_hi).height, 0.01f);
	float g_zero = p_gnd_e.eval(&c_gnd_lo).height;
	test::eq(math::is_finite(g_zero), true);
	test::eq_approx(g_zero, 0.0, delta: 1e-5);

	// 7. mask_light: ~1 when aligned with dir, ~0 when opposed, ~0.5 perpendicular; zero dir finite.
	TexProgram* p_lt = ev.tex_programs.get_ref(ev.scene.mat_map["m_light"]!!)!!;
	TexProgram* p_lt0 = ev.tex_programs.get_ref(ev.scene.mat_map["m_light_zero"]!!)!!;
	EvalCtx c_lt_up = { .normal = { 0, 1, 0 } };
	EvalCtx c_lt_side = { .normal = { 1, 0, 0 } };
	EvalCtx c_lt_down = { .normal = { 0, -1, 0 } };
	test::ge(p_lt.eval(&c_lt_up).height, 0.99f);
	test::eq_approx(p_lt.eval(&c_lt_side).height, 0.50, delta: 1e-4);
	test::le(p_lt.eval(&c_lt_down).height, 0.01f);
	float lt_safe = p_lt0.eval(&c_lt_up).height;
	test::eq(math::is_finite(lt_safe), true);
	test::ge(lt_safe, 0.0f);
	test::le(lt_safe, 1.0f);

	// 8. mask_drips: bounded [0, 1], exhibits spatial streak contrast, and amplifies below crevices.
	TexProgram* p_dr = ev.tex_programs.get_ref(ev.scene.mat_map["m_drips"]!!)!!;
	double sum_open = 0.0;
	double sum_crev = 0.0;
	float min_v = 2.0f;
	float max_v = -1.0f;
	for (int ix = 0; ix < 24; ix++)
	{
		for (int iy = 0; iy < 8; iy++)
		{
			Vec3f pos = { (float)ix * 0.067f + 0.05f, (float)iy * 0.11f + 0.03f, 0.21f };
			EvalCtx c_open = { .pos = pos, .normal = { 0, 0, 1 }, .ao = 1.0f, .cavity = 0.0f };
			EvalCtx c_crev = { .pos = pos, .normal = { 0, 0, 1 }, .ao = 0.20f, .cavity = 0.80f };
			float vo = p_dr.eval(&c_open).height;
			float vc = p_dr.eval(&c_crev).height;
			test::eq(math::is_finite(vo), true);
			test::eq(math::is_finite(vc), true);
			test::ge(vo, 0.0f);
			test::le(vo, 1.0f);
			test::ge(vc, 0.0f);
			test::le(vc, 1.0f);
			sum_open += (double)vo;
			sum_crev += (double)vc;
			if (vc < min_v) min_v = vc;
			if (vc > max_v) max_v = vc;
		}
	}
	test::gt(max_v - min_v, 0.35f);
	test::gt(sum_crev, sum_open + 10.0);
}

fn void test_all_six_std_smart_materials_behavior_and_composition()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"import \"std/materials.kiln\"\n"
		"material m_moss {\n"
		"    pbr(color=\"#88847c\", rough=0.40, metal=0.0, height=bx)\n"
		"      | smart_moss(amount=0.55, scale=11.0, contrast=0.80, seed=2)\n"
		"}\n"
		"material m_moss_off {\n"
		"    pbr(color=\"#88847c\", rough=0.40, metal=0.0, height=bx)\n"
		"      | smart_moss(amount=0.0)\n"
		"}\n"
		"material m_rust {\n"
		"    pbr(color=\"#8a929a\", rough=0.25, metal=0.95, height=0.45)\n"
		"      | smart_rust(amount=0.55, drips_amt=0.45, scale=10.0, contrast=0.78, seed=4)\n"
		"}\n"
		"material m_rust_off {\n"
		"    pbr(color=\"#8a929a\", rough=0.25, metal=0.95, height=0.45)\n"
		"      | smart_rust(amount=0.0)\n"
		"}\n"
		"material m_chip {\n"
		"    pbr(color=\"#224477\", rough=0.55, metal=0.0, height=0.50)\n"
		"      | smart_edge_chip(under_color=\"#d0d6dc\", under_rough=0.20, under_metal=0.95, level=0.50, contrast=0.74, seed=6)\n"
		"}\n"
		"material m_chip_def {\n"
		"    pbr(color=\"#224477\", rough=0.55, metal=0.0, height=0.50)\n"
		"      | smart_edge_chip(level=0.50, contrast=0.74, seed=6)\n"
		"}\n"
		"material m_grime {\n"
		"    pbr(color=\"#c8c4bc\", rough=0.35, metal=0.0, height=0.50)\n"
		"      | smart_grime(amount=0.55, reach=0.24, color=\"#1a1712\", seed=8)\n"
		"}\n"
		"material m_grime_off {\n"
		"    pbr(color=\"#c8c4bc\", rough=0.35, metal=0.0, height=0.50)\n"
		"      | smart_grime(amount=0.0)\n"
		"}\n"
		"material m_stone = smart_stone_wall(scale=4.0, ratio=2.0, moss=0.35, seed=7)\n"
		"material m_stone_dry = smart_stone_wall(scale=4.0, ratio=2.0, moss=0.0, seed=7)\n"
		"material m_bronze = smart_aged_bronze(patina=0.52, wear=0.50, seed=9)\n"
		"material m_bronze_dry = smart_aged_bronze(patina=0.0, wear=0.50, seed=9)\n"
		"material m_chained {\n"
		"    smart_stone_wall(scale=4.0, ratio=2.0, moss=0.30, seed=3)\n"
		"      | smart_grime(amount=0.40, reach=0.20, seed=5)\n"
		"      | smart_edge_chip(under_color=\"#d8d2c6\", under_rough=0.65, under_metal=0.0, level=0.42, seed=11)\n"
		"}\n"
		"material m_bronze_chained {\n"
		"    smart_aged_bronze(patina=0.45, wear=0.48, seed=13)\n"
		"      | smart_rust(amount=0.35, drips_amt=0.30, seed=17)\n"
		"      | smart_moss(amount=0.35, seed=19)\n"
		"      | smart_edge_chip(level=0.40, seed=23)\n"
		"      | smart_grime(amount=0.35, seed=29)\n"
		"}\n"
		"material m_stone_all_mods {\n"
		"    smart_stone_wall()\n"
		"      | smart_rust()\n"
		"      | smart_edge_chip()\n"
		"      | smart_grime()\n"
		"}\n"
		"material m_direct_moss = smart_moss(pbr(color=\"#777\", rough=0.5, height=0.2))\n";

	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	// 1. smart_moss: fills low crevices (bx=0.05) before high peaks (bx=0.95); amount=0 preserves base.
	TexProgram* p_moss = ev.tex_programs.get_ref(ev.scene.mat_map["m_moss"]!!)!!;
	TexProgram* p_moss0 = ev.tex_programs.get_ref(ev.scene.mat_map["m_moss_off"]!!)!!;
	EvalCtx c_moss_low = { .pos = { 0.33f, 0.44f, 0.22f }, .bbox = { 0.05f, 0.5f, 0.5f }, .normal = { 0, 1, 0 }, .bent_normal = { 0, 1, 0 }, .ao = 0.55f, .cavity = 0.45f };
	EvalCtx c_moss_hi  = { .pos = { 0.33f, 0.44f, 0.22f }, .bbox = { 0.95f, 0.5f, 0.5f }, .normal = { 0, 1, 0 }, .bent_normal = { 0, 1, 0 }, .ao = 1.00f, .cavity = 0.00f };
	PbrSample s_ml = p_moss.eval(&c_moss_low);
	PbrSample s_mh = p_moss.eval(&c_moss_hi);
	assert(kiln_std_materials_test_helpers::pbr_in_range(s_ml), "moss low invalid");
	assert(kiln_std_materials_test_helpers::pbr_in_range(s_mh), "moss high invalid");
	test::gt(s_ml.albedo.y, s_ml.albedo.x + 0.03f);
	test::gt(s_ml.roughness, 0.78f);
	test::lt(s_mh.roughness, s_ml.roughness - 0.15f);
	PbrSample s_m0 = p_moss0.eval(&c_moss_low);
	test::eq_approx(s_m0.roughness, 0.40, delta: 1e-4);

	// 2. smart_rust: oxidizes crevices with warm iron-oxide, high roughness, low metallic; amount=0 preserves steel.
	TexProgram* p_rust = ev.tex_programs.get_ref(ev.scene.mat_map["m_rust"]!!)!!;
	TexProgram* p_rust0 = ev.tex_programs.get_ref(ev.scene.mat_map["m_rust_off"]!!)!!;
	EvalCtx c_rust_crev = { .pos = { 0.28f, 0.37f, 0.19f }, .normal = { 0, 0, 1 }, .ao = 0.15f, .cavity = 0.85f };
	EvalCtx c_rust_flat = { .pos = { 0.28f, 0.37f, 0.19f }, .normal = { 0, 0, 1 }, .ao = 1.00f, .cavity = 0.00f };
	PbrSample s_rc = p_rust.eval(&c_rust_crev);
	PbrSample s_rf = p_rust.eval(&c_rust_flat);
	assert(kiln_std_materials_test_helpers::pbr_in_range(s_rc), "rust crevice invalid");
	test::gt(s_rc.albedo.x, s_rc.albedo.z + 0.12f);
	test::gt(s_rc.roughness, 0.75f);
	test::lt(s_rc.metallic, 0.05f);
	test::gt(s_rf.metallic, s_rc.metallic + 0.50f);
	test::eq_approx(p_rust0.eval(&c_rust_crev).metallic, 0.95, delta: 1e-4);

	// 3. smart_edge_chip: intact paint on flat areas, recessed shiny bare metal on convex edges.
	TexProgram* p_chip = ev.tex_programs.get_ref(ev.scene.mat_map["m_chip"]!!)!!;
	TexProgram* p_chip_def = ev.tex_programs.get_ref(ev.scene.mat_map["m_chip_def"]!!)!!;
	EvalCtx c_chip_flat = { .pos = { 0.41f, 0.29f, 0.33f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .curvature = 0.0f, .edge_wear = 0.0f };
	EvalCtx c_chip_edge = { .pos = { 0.41f, 0.29f, 0.33f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .curvature = 0.95f, .edge_wear = 0.95f };
	PbrSample s_cf = p_chip.eval(&c_chip_flat);
	PbrSample s_ce = p_chip.eval(&c_chip_edge);
	PbrSample s_ced = p_chip_def.eval(&c_chip_edge);
	assert(kiln_std_materials_test_helpers::pbr_in_range(s_cf), "chip flat invalid");
	assert(kiln_std_materials_test_helpers::pbr_in_range(s_ce), "chip edge invalid");
	assert(kiln_std_materials_test_helpers::pbr_in_range(s_ced), "chip default edge invalid");
	test::eq_approx(s_cf.metallic, 0.0, delta: 1e-3);
	test::eq_approx(s_cf.roughness, 0.55, delta: 1e-3);
	test::gt(s_ce.metallic, 0.85f);
	test::lt(s_ce.roughness, 0.35f);
	test::lt(s_ce.height, s_cf.height - 0.02f);
	// Default smart_edge_chip reveals bright physically-accurate raw steel F0 (`#CFD4D9`, metal=1.0).
	test::ge(s_ced.albedo.x, 0.72f);
	test::ge(s_ced.metallic, 0.95f);
	test::le(s_ced.roughness, 0.30f);

	// 4. smart_grime: multiplies/darkens and roughens ground splash and crevices; amount=0 preserves base.
	TexProgram* p_gr = ev.tex_programs.get_ref(ev.scene.mat_map["m_grime"]!!)!!;
	TexProgram* p_gr0 = ev.tex_programs.get_ref(ev.scene.mat_map["m_grime_off"]!!)!!;
	EvalCtx c_gr_clean = { .pos = { 0.22f, 0.77f, 0.41f }, .bbox = { 0.5f, 0.85f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .cavity = 0.0f };
	EvalCtx c_gr_gnd   = { .pos = { 0.22f, 0.03f, 0.41f }, .bbox = { 0.5f, 0.02f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .cavity = 0.0f };
	EvalCtx c_gr_crev  = { .pos = { 0.22f, 0.77f, 0.41f }, .bbox = { 0.5f, 0.85f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 0.15f, .cavity = 0.85f };
	PbrSample s_gc = p_gr.eval(&c_gr_clean);
	PbrSample s_gg = p_gr.eval(&c_gr_gnd);
	PbrSample s_gv = p_gr.eval(&c_gr_crev);
	test::lt(s_gg.albedo.x, s_gc.albedo.x - 0.20f);
	test::gt(s_gg.roughness, s_gc.roughness + 0.20f);
	test::lt(s_gv.albedo.x, s_gc.albedo.x - 0.20f);
	test::gt(s_gv.roughness, s_gc.roughness + 0.20f);
	test::eq_approx(p_gr0.eval(&c_gr_gnd).roughness, 0.35, delta: 1e-4);

	// 5. smart_stone_wall registers spatial HEIGHT_CURV and HEIGHT_AO anchor passes and handles moss=0 cleanly.
	TexProgram* p_stone = ev.tex_programs.get_ref(ev.scene.mat_map["m_stone"]!!)!!;
	TexProgram* p_stone_dry = ev.tex_programs.get_ref(ev.scene.mat_map["m_stone_dry"]!!)!!;
	test::eq(p_stone.spatial_passes.len(), (sz)2);
	test::eq(p_stone.spatial_passes[0].op, SpatialOpKind.HEIGHT_CURV);
	test::eq(p_stone.spatial_passes[1].op, SpatialOpKind.HEIGHT_AO);
	test::gt(p_stone.warps.len(), (sz)0);
	EvalCtx c_stone_top = { .pos = { 0.37f, 0.51f, 0.29f }, .normal = { 0, 1, 0 }, .bent_normal = { 0, 1, 0 }, .ao = 0.6f, .cavity = 0.4f };
	assert(kiln_std_materials_test_helpers::pbr_in_range(p_stone.eval(&c_stone_top)), "stone invalid");
	assert(kiln_std_materials_test_helpers::pbr_in_range(p_stone_dry.eval(&c_stone_top)), "stone dry invalid");

	// 6. smart_aged_bronze: bright physical metallic F0 on clean faces, matte dielectric teal patina in cavities, burnished edges.
	TexProgram* p_br = ev.tex_programs.get_ref(ev.scene.mat_map["m_bronze"]!!)!!;
	TexProgram* p_br_dry = ev.tex_programs.get_ref(ev.scene.mat_map["m_bronze_dry"]!!)!!;
	EvalCtx c_br_open = { .pos = { 0.31f, 0.42f, 0.17f }, .normal = { 0, 0, 1 }, .bent_normal = { 0, 0, 1 }, .ao = 1.0f, .contact_ao = 1.0f, .cavity = 0.0f, .curvature = 0.0f, .edge_wear = 0.0f };
	EvalCtx c_br_crev = { .pos = { 0.31f, 0.42f, 0.17f }, .normal = { 0, 0, 1 }, .bent_normal = { 0, 0.5f, 0.86f }, .ao = 0.12f, .contact_ao = 0.12f, .cavity = 0.90f, .curvature = -0.3f, .edge_wear = 0.0f };
	EvalCtx c_br_edge = { .pos = { 0.31f, 0.42f, 0.17f }, .normal = { 0, 0, 1 }, .bent_normal = { 0, 0, 1 }, .ao = 1.0f, .contact_ao = 1.0f, .cavity = 0.0f, .curvature = 0.95f, .edge_wear = 0.95f };
	PbrSample s_bo = p_br.eval(&c_br_open);
	PbrSample s_bc = p_br.eval(&c_br_crev);
	PbrSample s_be = p_br.eval(&c_br_edge);
	PbrSample s_bd = p_br_dry.eval(&c_br_crev);
	assert(kiln_std_materials_test_helpers::pbr_in_range(s_bo), "bronze open invalid");
	assert(kiln_std_materials_test_helpers::pbr_in_range(s_bc), "bronze crevice invalid");
	assert(kiln_std_materials_test_helpers::pbr_in_range(s_be), "bronze edge invalid");
	assert(kiln_std_materials_test_helpers::pbr_in_range(s_bd), "bronze dry crevice invalid");
	// Clean exposed bronze face has bright metallic F0 and high metalness.
	test::ge(s_bo.albedo.x, 0.65f);
	test::ge(s_bo.metallic, 0.90f);
	test::le(s_bo.roughness, 0.50f);
	// Crevice patina drops to matte dielectric teal (G > R, low metal, high roughness).
	test::gt(s_bc.albedo.y, s_bc.albedo.x + 0.05f);
	test::lt(s_bc.metallic, 0.35f);
	test::gt(s_bc.roughness, 0.70f);
	// Tight dry crevices without patina still hold dark olive-umber dielectric tarnish.
	test::lt(s_bd.metallic, 0.15f);
	test::gt(s_bd.roughness, 0.75f);
	test::lt(s_bd.albedo.x, 0.30f);
	// Convex burnished edge is bright golden metal (high metal, low roughness, brighter than base bronze).
	test::ge(s_be.metallic, 0.90f);
	test::lt(s_be.roughness, 0.25f);
	test::ge(s_be.albedo.x, 0.90f);
	test::gt(s_be.albedo.x, s_bo.albedo.x);

	// 7. Chained multi-stage smart compositions (including stacking all 4 modifiers) stay well within register budgets.
	TexProgram* p_ch1 = ev.tex_programs.get_ref(ev.scene.mat_map["m_chained"]!!)!!;
	TexProgram* p_ch2 = ev.tex_programs.get_ref(ev.scene.mat_map["m_bronze_chained"]!!)!!;
	TexProgram* p_ch3 = ev.tex_programs.get_ref(ev.scene.mat_map["m_stone_all_mods"]!!)!!;
	TexProgram* p_dir = ev.tex_programs.get_ref(ev.scene.mat_map["m_direct_moss"]!!)!!;
	assert(kiln_std_materials_test_helpers::pbr_in_range(p_ch1.eval(&c_br_edge)), "chained stone invalid");
	assert(kiln_std_materials_test_helpers::pbr_in_range(p_ch2.eval(&c_br_crev)), "chained bronze invalid");
	assert(kiln_std_materials_test_helpers::pbr_in_range(p_ch3.eval(&c_br_crev)), "stone all mods invalid");
	assert(kiln_std_materials_test_helpers::pbr_in_range(p_dir.eval(&c_moss_low)), "direct moss invalid");
}

fn void test_end_to_end_bake_scene_and_dual_imports()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"import \"std/masks.kiln\"\n"
		"import \"std/materials.kiln\"\n"
		"material wall_mat = smart_stone_wall(scale=4.0, moss=0.40, seed=3)\n"
		"material bronze_mat = smart_aged_bronze(patina=0.55, wear=0.52, seed=7) | smart_grime(amount=0.35)\n"
		"plinth = box(1.2, 0.8, 1.2) | bevel(all, 0.06, segs=1) | ground() | mat(wall_mat)\n"
		"bust = box(0.6, 0.7, 0.6) | bevel(all, 0.05, segs=1) | move(0, 1.15, 0) | mat(bronze_mat)\n"
		"cap = box(0.5, 0.2, 0.5) | move(2.0, 0.1, 0) | mat(pbr(color=\"#888\", rough=0.5) | smart_moss())\n";

	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	BakedScene baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{
			.bake = { .res = 64, .ao_samples = 8, .threads = 2 },
			.synth = { .threads = 2 },
		},
		null,
		mem)!!;
	defer baked.free();

	BakedPart* plinth = baked.find_part("plinth")!!;
	BakedPart* bust = baked.find_part("bust")!!;
	test::gt(plinth.textures.len(), (sz)0);
	test::gt(bust.textures.len(), (sz)0);
	test::eq(plinth.textures[0].width, 64u);
	test::eq(bust.textures[0].width, 64u);
}

fn void test_synthesize_pbr_64x64_and_zero_leaks_for_all_six_std_materials()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		BakedMaps maps = kiln_std_materials_test_helpers::make_baked_cube_maps(64, &tracker);
		defer maps.free();

		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"import \"std/materials.kiln\"\n"
			"material t_moss   = pbr(color=\"#6a665e\", rough=0.65, height=fbm(6, 3)) | smart_moss(amount=0.52, seed=1)\n"
			"material t_rust   = pbr(color=\"#7c848c\", rough=0.30, metal=0.92, height=0.45 + fbm(8, 2) * 0.2) | smart_rust(amount=0.52, seed=2)\n"
			"material t_chip   = pbr(color=\"#2e4e6e\", rough=0.55, metal=0.0, height=0.5 + fbm(10, 2) * 0.1) | smart_edge_chip(level=0.48, seed=3)\n"
			"material t_grime  = pbr(color=\"#b8b4aa\", rough=0.42, metal=0.0, height=0.5 + fbm(8, 2) * 0.15) | smart_grime(amount=0.50, reach=0.26, seed=4)\n"
			"material t_stone  = smart_stone_wall(scale=4.0, ratio=2.0, moss=0.38, seed=5)\n"
			"material t_bronze = smart_aged_bronze(patina=0.52, wear=0.50, seed=6)\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "%s", res.error);
		res.free();

		String[6] names = { "t_moss", "t_rust", "t_chip", "t_grime", "t_stone", "t_bronze" };
		foreach (name : names)
		{
			mesh::MatId mid = ev.scene.mat_map[name]!!;
			TexProgram* prog = ev.tex_programs.get_ref(mid)!!;
			if (name == "t_stone")
			{
				test::eq(prog.spatial_passes.len(), (sz)2);
			}

			BakedPbrTextures pbr = tex::synthesize_pbr(&maps, prog, { .threads = 2 }, &tracker);
			defer pbr.free();

			test::eq(pbr.width, 64u);
			test::eq(pbr.height, 64u);

			SynthSpread spread = kiln_std_materials_test_helpers::measure_pbr_spread(&maps, &pbr);
			test::gt(spread.valid_count, (sz)500);
			assert(spread.albedo_range >= 18, "%s albedo too flat (range=%d)", name, spread.albedo_range);
			assert(spread.rough_range >= 12, "%s roughness too flat (range=%d)", name, spread.rough_range);
			assert(spread.non_flat_normals >= 40, "%s normal map too flat (non_flat=%d)", name, spread.non_flat_normals);
		}
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_metallic_presets_pbr_physics_and_normal_strength()
{
	EvalCtx clean_ctx = { .pos = { 0.31f, 0.47f, 0.23f }, .bbox = { 0.5f, 0.5f, 0.5f }, .normal = { 0, 0, 1 }, .bent_normal = { 0, 0, 1 }, .ao = 1.0f, .contact_ao = 1.0f, .edge_wear = 0.0f, .cavity = 0.0f };
	EvalCtx worn_edge = { .pos = { 0.31f, 0.47f, 0.23f }, .bbox = { 0.5f, 0.5f, 0.5f }, .normal = { 0, 0, 1 }, .bent_normal = { 0, 0, 1 }, .ao = 1.0f, .contact_ao = 1.0f, .edge_wear = 1.0f, .cavity = 0.0f, .curvature = 0.95f };
	EvalCtx deep_cav  = { .pos = { 0.22f, 0.14f, 0.33f }, .bbox = { 0.5f, 0.10f, 0.5f }, .normal = { 0, 1, 0 }, .bent_normal = { 0, 1, 0 }, .ao = 0.15f, .contact_ao = 0.15f, .edge_wear = 0.0f, .cavity = 0.95f, .curvature = -0.6f };

	// 1. All 13 presets initialize normal_strength to 1.0 and keep detail_bump finite.
	for (int i = 0; i < PresetKind::len; i++)
	{
		PresetParams p = tex::default_preset_params(PresetKind::from_ordinal(i));
		PbrSample s = tex::eval_preset(&clean_ctx, &p);
		assert(kiln_std_materials_test_helpers::pbr_in_range(s), "Preset sample invalid");
		test::eq_approx(s.normal_strength, 1.0, delta: 1e-5);
		test::eq(math::is_finite(s.detail_bump), true);
	}

	// 2. Raw metallic presets preserve bright physical F0 (>= 0.72 sRGB luminance) and high metalness (>= 0.96).
	PresetKind[5] raw_metals = { RUSTED_STEEL, BRUSHED_STEEL, WEATHERED_COPPER, ANODIZED_ALUMINUM, CAST_IRON };
	foreach (kind : raw_metals)
	{
		PresetParams p = tex::default_preset_params(kind);
		p.rust = 0.0f;
		p.grime = 0.0f;
		// Sample an exposed metallic surface point (worn_edge guarantees exposed iron on cast_iron without mill-scale pits).
		EvalCtx* probe = (kind == CAST_IRON) ? &worn_edge : &clean_ctx;
		PbrSample s = tex::eval_preset(probe, &p);
		float luma = s.albedo.x * 0.2126f + s.albedo.y * 0.7152f + s.albedo.z * 0.0722f;
		assert(luma >= 0.72f, "Metallic preset %s raw F0 too dark (luma=%.3f)", kind.id(), luma);
		assert(s.metallic >= 0.96f, "Metallic preset %s raw metallic too low (metal=%.3f)", kind.id(), s.metallic);
	}

	// 3. Corroded/patinated cavities drop cleanly to matte dielectric (metallic < 0.20, roughness > 0.75).
	PresetParams rs = tex::default_preset_params(RUSTED_STEEL);
	rs.rust = 0.85f;
	PbrSample rs_cav = tex::eval_preset(&deep_cav, &rs);
	test::lt(rs_cav.metallic, 0.20f);
	test::gt(rs_cav.roughness, 0.75f);

	PresetParams wc = tex::default_preset_params(WEATHERED_COPPER);
	wc.rust = 0.85f;
	PbrSample wc_cav = tex::eval_preset(&deep_cav, &wc);
	test::lt(wc_cav.metallic, 0.20f);
	test::gt(wc_cav.roughness, 0.78f);

	// 4. Painted metal bare-steel edge chips expose bright physical raw steel F0 and metallic >= 0.96.
	PresetParams pm = tex::default_preset_params(PAINTED_METAL);
	pm.wear = 0.95f;
	pm.rust = 0.0f;
	PbrSample pm_edge = tex::eval_preset(&worn_edge, &pm);
	float pm_luma = pm_edge.albedo.x * 0.2126f + pm_edge.albedo.y * 0.7152f + pm_edge.albedo.z * 0.0722f;
	test::ge(pm_luma, 0.72f);
	test::ge(pm_edge.metallic, 0.96f);

	// 5. Custom color override tints metallic presets cleanly.
	PresetParams custom_cu = tex::default_preset_params(WEATHERED_COPPER);
	custom_cu.rust = 0.0f;
	custom_cu.grime = 0.0f;
	custom_cu.has_color = true;
	custom_cu.color = { 0.88f, 0.78f, 0.42f };
	PbrSample cu_s = tex::eval_preset(&clean_ctx, &custom_cu);
	test::gt(cu_s.albedo.x, cu_s.albedo.z + 0.35f);
	test::ge(cu_s.metallic, 0.96f);
}
