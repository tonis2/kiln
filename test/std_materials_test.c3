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
	if (!math::is_finite(s.sheen_color.x) || s.sheen_color.x < 0.0f || s.sheen_color.x > 1.0f) return false;
	if (!math::is_finite(s.sheen_color.y) || s.sheen_color.y < 0.0f || s.sheen_color.y > 1.0f) return false;
	if (!math::is_finite(s.sheen_color.z) || s.sheen_color.z < 0.0f || s.sheen_color.z > 1.0f) return false;
	if (!math::is_finite(s.sheen_roughness) || s.sheen_roughness < 0.0f || s.sheen_roughness > 1.0f) return false;
	if (!math::is_finite(s.clearcoat) || s.clearcoat < 0.0f || s.clearcoat > 1.0f) return false;
	if (!math::is_finite(s.clearcoat_roughness) || s.clearcoat_roughness < 0.0f || s.clearcoat_roughness > 1.0f) return false;
	if (!math::is_finite(s.clearcoat_bump)) return false;
	if (!math::is_finite(s.anisotropy) || s.anisotropy < 0.0f || s.anisotropy > 1.0f) return false;
	if (!math::is_finite(s.anisotropy_rotation)) return false;
	if (!math::is_finite(s.specular) || s.specular < 0.0f || s.specular > 1.0f) return false;
	if (!math::is_finite(s.specular_color.x) || s.specular_color.x < 0.0f || s.specular_color.x > 1.0f) return false;
	if (!math::is_finite(s.specular_color.y) || s.specular_color.y < 0.0f || s.specular_color.y > 1.0f) return false;
	if (!math::is_finite(s.specular_color.z) || s.specular_color.z < 0.0f || s.specular_color.z > 1.0f) return false;
	if (!math::is_finite(s.transmission) || s.transmission < 0.0f || s.transmission > 1.0f) return false;
	if (!math::is_finite(s.thickness) || s.thickness < 0.0f) return false;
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

<* Full-tile channel bounds and spread for synthesized tileable PBR textures. *>
struct TileablePbrStats
{
	int albedo_range;
	int rough_min;
	int rough_max;
	int rough_range;
	int metal_max;
	sz non_flat_normals;
}

<*
 Measure albedo, roughness, metalness, and normal map variation across every texel of a tileable texture.

 @param [&in] texs : "Synthesized tileable PBR textures"
 @return "Aggregate channel bounds and non-flat normal texel count"
*>
fn TileablePbrStats measure_tileable_pbr_stats(BakedPbrTextures* texs)
{
	TileablePbrStats s = { .rough_min = 255 };
	int a_min = 255;
	int a_max = 0;
	sz count = (sz)texs.width * (sz)texs.height;
	for (sz i = 0; i < count; i++)
	{
		int luma = ((int)texs.albedo_rgba[i * 4 + 0] * 54
			+ (int)texs.albedo_rgba[i * 4 + 1] * 183
			+ (int)texs.albedo_rgba[i * 4 + 2] * 19) >> 8;
		if (luma < a_min) a_min = luma;
		if (luma > a_max) a_max = luma;

		int rough = (int)texs.orm_rgb[i * 3 + 1];
		if (rough < s.rough_min) s.rough_min = rough;
		if (rough > s.rough_max) s.rough_max = rough;

		int metal = (int)texs.orm_rgb[i * 3 + 2];
		if (metal > s.metal_max) s.metal_max = metal;

		int nx = (int)texs.normal_rgb[i * 3 + 0];
		int ny = (int)texs.normal_rgb[i * 3 + 1];
		if (math::abs(nx - 128) > 2 || math::abs(ny - 128) > 2)
		{
			s.non_flat_normals++;
		}
	}
	if (count > 0)
	{
		s.albedo_range = a_max - a_min;
		s.rough_range = s.rough_max - s.rough_min;
	}
	return s;
}

<*
 Measure maximum 8-bit channel error across all texels under a half-tile toroidal shift `(u + 0.5, v + 0.5)`.

 @param [&in] prog : "Compiled tileable texture program"
 @param res : "Square texture resolution (must be even and positive)"
 @param [&out] out_alb_diff : "Maximum RGB albedo channel error"
 @param [&out] out_orm_diff : "Maximum ORM channel error"
 @param [&out] out_nrm_diff : "Maximum normal map channel error"
 @param [&inout] allocator : "Allocator for temporary synthesis buffers"
 @require res >= 2 && (res & 1) == 0 : "Resolution must be even and >= 2"
*>
fn void measure_tileable_half_shift_diffs(
	TexProgram* prog,
	uint res,
	int* out_alb_diff,
	int* out_orm_diff,
	int* out_nrm_diff,
	Allocator allocator)
{
	BakedPbrTextures orig = tex::synthesize_tileable_pbr(prog, res, { .bump_strength = 2.0f, .threads = 2 }, allocator);
	defer orig.free();

	BakedMaps shifted_maps;
	shifted_maps.init(res, res, allocator);
	defer shifted_maps.free();
	shifted_maps.tile_mode = true;
	shifted_maps.bbox_size = { 1.0f, 1.0f, 1.0f };
	float inv_res = 1.0f / (float)res;
	shifted_maps.texel_world_size = inv_res;

	for (uint y = 0; y < res; y++)
	{
		float v = kmath::fract_f(((float)y + 0.5f) * inv_res + 0.5f);
		for (uint x = 0; x < res; x++)
		{
			float u = kmath::fract_f(((float)x + 0.5f) * inv_res + 0.5f);
			sz idx = (sz)y * (sz)res + (sz)x;
			shifted_maps.valid[idx] = true;
			shifted_maps.position[idx] = { u, 0.0f, v };
			shifted_maps.bbox_norm[idx] = { u, 0.5f, v };
			shifted_maps.normal[idx] = { 0.0f, 1.0f, 0.0f };
			shifted_maps.bent_normal[idx] = { 0.0f, 1.0f, 0.0f };
			shifted_maps.tangent[idx] = { 1.0f, 0.0f, 0.0f, 1.0f };
			shifted_maps.ao[idx] = 1.0f;
			shifted_maps.contact_ao[idx] = 1.0f;
			shifted_maps.thickness[idx] = 1.0f;
		}
	}

	BakedPbrTextures shifted = tex::synthesize_pbr(&shifted_maps, prog, { .bump_strength = 2.0f, .threads = 2 }, allocator);
	defer shifted.free();

	uint half = res / 2;
	int max_alb = 0;
	int max_orm = 0;
	int max_nrm = 0;
	for (uint y = 0; y < res; y++)
	{
		uint sy = (y + half) % res;
		for (uint x = 0; x < res; x++)
		{
			uint sx = (x + half) % res;
			sz i_shift = (sz)y * (sz)res + (sz)x;
			sz i_orig = (sz)sy * (sz)res + (sz)sx;
			for (sz c = 0; c < 3; c++)
			{
				int da = math::abs((int)shifted.albedo_rgba[i_shift * 4 + c] - (int)orig.albedo_rgba[i_orig * 4 + c]);
				int do_v = math::abs((int)shifted.orm_rgb[i_shift * 3 + c] - (int)orig.orm_rgb[i_orig * 3 + c]);
				int dn = math::abs((int)shifted.normal_rgb[i_shift * 3 + c] - (int)orig.normal_rgb[i_orig * 3 + c]);
				if (da > max_alb) max_alb = da;
				if (do_v > max_orm) max_orm = do_v;
				if (dn > max_nrm) max_nrm = dn;
			}
		}
	}
	*out_alb_diff = max_alb;
	*out_orm_diff = max_orm;
	*out_nrm_diff = max_nrm;
}

<* Verification test suite for `std/masks.kiln` and `std/materials.kiln`. *>
module kiln_std_materials_test @test;

import std::core::mem::allocators;
import std::io::file;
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

fn void test_smart_oak_planks_and_woven_cloth_tileable_pbr_and_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"import \"std/materials.kiln\"\n"
			"material oak_def = smart_oak_planks()\n"
			"material oak_worn = smart_oak_planks(base_color=\"#5c3d24\", scale=6.0, ratio=3.0, gap=0.03, wear=0.65, seed=11)\n"
			"material oak_mossy = smart_oak_planks(seed=5) | smart_moss(amount=0.35, seed=9)\n"
			"material cloth_plain = smart_woven_cloth()\n"
			"material cloth_basket = smart_woven_cloth(base_color=\"#8c3830\", scale=16.0, stitch=2, wear=0.45, seed=19)\n"
			"material cloth_grimy = smart_woven_cloth(seed=7) | smart_grime(amount=0.30, seed=13)\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "%s", res.error);
		res.free();

		String[4] tile_mats = { "oak_def", "oak_worn", "cloth_plain", "cloth_basket" };
		foreach (name : tile_mats)
		{
			TexProgram* prog = ev.tex_programs.get_ref(ev.scene.mat_map[name]!!)!!;
			test::eq(prog.tileable, true);
			test::eq(prog.spatial_passes.len(), (sz)1);
			test::eq(prog.spatial_passes[0].op, SpatialOpKind.HEIGHT_AO);
			test::gt(prog.warps.len(), (sz)0);

			// Sample across the tile torus and verify valid finite dielectric PBR outputs.
			for (int iy = 0; iy < 4; iy++)
			{
				for (int ix = 0; ix < 4; ix++)
				{
					EvalCtx ctx = {
						.pos = { ((float)ix + 0.37f) * 0.25f, 0.0f, ((float)iy + 0.41f) * 0.25f },
						.bbox = { 0.5f, 0.5f, 0.5f },
						.normal = { 0.0f, 1.0f, 0.0f },
						.bent_normal = { 0.0f, 1.0f, 0.0f },
						.ao = 1.0f,
						.contact_ao = 1.0f,
						.tile_mode = true,
					};
					PbrSample s = prog.eval(&ctx);
					assert(kiln_std_materials_test_helpers::pbr_in_range(s), "%s sample invalid", name);
					test::eq_approx(s.metallic, 0.0, delta: 1e-5);
				}
			}

			BakedPbrTextures tile = tex::synthesize_tileable_pbr(prog, 64, { .bump_strength = 2.0f, .threads = 2 }, &tracker);
			defer tile.free();
			test::eq(tile.tileable, true);

			TileablePbrStats stats = kiln_std_materials_test_helpers::measure_tileable_pbr_stats(&tile);
			test::eq(stats.metal_max, 0);
			assert(stats.albedo_range >= 20, "%s albedo too flat (range=%d)", name, stats.albedo_range);
			assert(stats.rough_range >= 12, "%s roughness too flat (range=%d)", name, stats.rough_range);
			assert(stats.non_flat_normals >= 120, "%s normals too flat (non_flat=%d)", name, stats.non_flat_normals);

			if (name == "oak_def" || name == "oak_worn")
			{
				// Oak planks sit in realistic satin-to-matte wood roughness (~0.40..0.96 -> 102..245).
				test::ge(stats.rough_min, 95);
				test::le(stats.rough_max, 250);
			}
			else
			{
				// Woven cloth stays strictly matte fabric roughness (~0.74..0.98 -> 188..252).
				test::ge(stats.rough_min, 180);
				test::le(stats.rough_max, 254);
			}

			int da, do_v, dn;
			kiln_std_materials_test_helpers::measure_tileable_half_shift_diffs(prog, 64, &da, &do_v, &dn, &tracker);
			assert(da <= 2, "%s half-shift albedo seam error=%d", name, da);
			assert(do_v <= 2, "%s half-shift ORM seam error=%d", name, do_v);
			assert(dn <= 2, "%s half-shift normal seam error=%d", name, dn);
		}

		// Custom base_color visibly shifts the cloth palette (slate blue vs warm crimson) on yarn centers.
		TexProgram* p_plain = ev.tex_programs.get_ref(ev.scene.mat_map["cloth_plain"]!!)!!;
		TexProgram* p_basket = ev.tex_programs.get_ref(ev.scene.mat_map["cloth_basket"]!!)!!;
		EvalCtx plain_yarn = { .pos = { 4.5f / 18.0f, 0.0f, 4.5f / 18.0f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .tile_mode = true };
		EvalCtx basket_yarn = { .pos = { 4.5f / 16.0f, 0.0f, 4.5f / 16.0f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .tile_mode = true };
		PbrSample sp_plain = p_plain.eval(&plain_yarn);
		PbrSample sp_basket = p_basket.eval(&basket_yarn);
		test::gt(sp_plain.albedo.z, sp_plain.albedo.x);
		test::gt(sp_basket.albedo.x, sp_basket.albedo.z + 0.12f);

		// Pipeable smart modifiers compose cleanly on top of the new tileable smart materials.
		TexProgram* p_oak_moss = ev.tex_programs.get_ref(ev.scene.mat_map["oak_mossy"]!!)!!;
		TexProgram* p_cloth_grime = ev.tex_programs.get_ref(ev.scene.mat_map["cloth_grimy"]!!)!!;
		EvalCtx mod_ctx = { .pos = { 0.31f, 0.0f, 0.43f }, .bbox = { 0.5f, 0.08f, 0.5f }, .normal = { 0, 1, 0 }, .bent_normal = { 0, 1, 0 }, .ao = 0.45f, .cavity = 0.55f, .tile_mode = true };
		assert(kiln_std_materials_test_helpers::pbr_in_range(p_oak_moss.eval(&mod_ctx)), "oak_mossy invalid");
		assert(kiln_std_materials_test_helpers::pbr_in_range(p_cloth_grime.eval(&mod_ctx)), "cloth_grimy invalid");
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_diving_helmet_materials_compile_and_tileable_oak_seamless()
{
	char[] raw = file::load(mem, "examples/diving_helmet.kiln")!!;
	defer alloc::free(mem, raw);

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	ev.set_base_dir("examples");

	lang::EvalResult res = ev.eval((String)raw);
	defer res.free();
	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	String[5] mat_names = {
		"hammered_copper",
		"aged_brass",
		"brass_plaque",
		"weathered_oak",
		"ocean_glass",
	};

	EvalCtx c_open = {
		.pos = { 0.17f, 0.32f, 0.11f },
		.bbox = { 0.5f, 0.5f, 0.5f },
		.normal = { 0.0f, 0.6f, 0.8f },
		.bent_normal = { 0.0f, 0.6f, 0.8f },
		.ao = 1.0f,
		.contact_ao = 1.0f,
		.cavity = 0.0f,
		.curvature = 0.0f,
		.edge_wear = 0.0f,
	};
	EvalCtx c_crev = {
		.pos = { 0.17f, 0.32f, 0.11f },
		.bbox = { 0.5f, 0.2f, 0.5f },
		.normal = { 0.0f, 0.6f, 0.8f },
		.bent_normal = { 0.0f, 0.6f, 0.8f },
		.ao = 0.15f,
		.contact_ao = 0.10f,
		.cavity = 0.90f,
		.curvature = -0.4f,
		.edge_wear = 0.0f,
	};
	EvalCtx c_edge = {
		.pos = { 0.17f, 0.32f, 0.11f },
		.bbox = { 0.5f, 0.7f, 0.5f },
		.normal = { 0.0f, 0.6f, 0.8f },
		.bent_normal = { 0.0f, 0.6f, 0.8f },
		.ao = 1.0f,
		.contact_ao = 1.0f,
		.cavity = 0.0f,
		.curvature = 0.95f,
		.edge_wear = 0.95f,
	};

	foreach (name : mat_names)
	{
		mesh::MatId mid = ev.scene.mat_map[name]!!;
		TexProgram* prog = ev.tex_programs.get_ref(mid)!!;
		assert(kiln_std_materials_test_helpers::pbr_in_range(prog.eval(&c_open)), "%s open invalid", name);
		assert(kiln_std_materials_test_helpers::pbr_in_range(prog.eval(&c_crev)), "%s crev invalid", name);
		assert(kiln_std_materials_test_helpers::pbr_in_range(prog.eval(&c_edge)), "%s edge invalid", name);
	}

	// Verify metallic materials retain bright measured F0 & dielectric crevice tarnish/patina.
	TexProgram* p_cu = ev.tex_programs.get_ref(ev.scene.mat_map["hammered_copper"]!!)!!;
	PbrSample cu_open = p_cu.eval(&c_open);
	PbrSample cu_crev = p_cu.eval(&c_crev);
	test::ge(cu_open.albedo.x, 0.70f);
	test::ge(cu_open.metallic, 0.85f);
	test::lt(cu_crev.metallic, 0.35f);
	test::gt(cu_crev.roughness, 0.75f);

	TexProgram* p_br = ev.tex_programs.get_ref(ev.scene.mat_map["aged_brass"]!!)!!;
	PbrSample br_open = p_br.eval(&c_open);
	PbrSample br_crev = p_br.eval(&c_crev);
	test::ge(br_open.albedo.x, 0.72f);
	test::ge(br_open.metallic, 0.90f);
	test::lt(br_crev.metallic, 0.35f);
	test::gt(br_crev.roughness, 0.68f);

	TexProgram* p_pl = ev.tex_programs.get_ref(ev.scene.mat_map["brass_plaque"]!!)!!;
	test::eq(p_pl.uses_anisotropy, true);
	PbrSample pl_open = p_pl.eval(&c_open);
	PbrSample pl_crev = p_pl.eval(&c_crev);
	test::ge(pl_open.albedo.x, 0.80f);
	test::ge(pl_open.metallic, 0.95f);
	test::le(pl_open.roughness, 0.45f);
	test::eq_approx((double)pl_open.anisotropy, 0.55, delta: 0.02);
	test::lt(pl_crev.anisotropy, 0.30f);

	TexProgram* p_gl = ev.tex_programs.get_ref(ev.scene.mat_map["ocean_glass"]!!)!!;
	test::eq(p_gl.uses_transmission, true);
	test::eq(p_gl.uses_volume, true);
	test::eq(p_gl.uses_thickness, true);
	test::eq(p_gl.has_ior, true);
	test::eq_approx((double)p_gl.ior, 1.52, delta: 1e-4);
	test::eq(p_gl.has_attenuation, true);
	test::eq_approx((double)p_gl.attenuation_distance, 0.14, delta: 1e-4);
	EvalCtx c_gl_open = c_open;
	c_gl_open.thickness = 0.75f;
	PbrSample gl_open = p_gl.eval(&c_gl_open);
	PbrSample gl_crev = p_gl.eval(&c_crev);
	test::gt(gl_open.albedo.z, gl_open.albedo.x);
	test::eq_approx((double)gl_open.metallic, 0.0, delta: 1e-5);
	test::le(gl_open.roughness, 0.25f);
	test::eq_approx((double)gl_open.transmission, 0.88, delta: 0.02);
	test::eq_approx((double)gl_open.thickness, 0.06, delta: 1e-4);
	test::lt(gl_crev.transmission, 0.40f);
	test::gt(gl_crev.roughness, 0.35f);

	// Verify weathered_oak multi-board plinth uses cell_uv + horizon height_ao and tiles seamlessly.
	TexProgram* p_oak = ev.tex_programs.get_ref(ev.scene.mat_map["weathered_oak"]!!)!!;
	test::eq(p_oak.tileable, true);
	test::eq_approx(p_oak.uv_scale.x, 1.8, delta: 1e-4);
	test::eq_approx(p_oak.uv_scale.y, 1.8, delta: 1e-4);
	test::eq(p_oak.spatial_passes.len(), (sz)1);
	test::eq(p_oak.spatial_passes[0].op, SpatialOpKind.HEIGHT_AO);
	test::ge(p_oak.warps.len(), (sz)2);

	BakedPbrTextures oak_tile = tex::synthesize_tileable_pbr(p_oak, 64, { .bump_strength = 2.0f, .threads = 2 }, mem);
	defer oak_tile.free();
	TileablePbrStats oak_stats = kiln_std_materials_test_helpers::measure_tileable_pbr_stats(&oak_tile);
	test::eq(oak_stats.metal_max, 0);
	test::ge(oak_stats.albedo_range, 35);
	test::ge(oak_stats.rough_range, 20);
	test::ge(oak_stats.non_flat_normals, (sz)200);

	int da, do_v, dn;
	kiln_std_materials_test_helpers::measure_tileable_half_shift_diffs(p_oak, 64, &da, &do_v, &dn, mem);
	test::le(da, 2);
	test::le(do_v, 2);
	test::le(dn, 2);
}

fn void test_std_materials_woven_cloth_sheen_and_weathering_clearcoat_strip()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"import \"std/materials.kiln\"\n"
			"material cloth = smart_woven_cloth(base_color=\"#4b5a68\", scale=18.0, stitch=1, wear=0.25, seed=3)\n"
			"material cc_chip = pbr(color=\"#224477\", rough=0.30, metal=0.0, clearcoat=0.90, clearcoat_rough=0.06, height=0.50)\n"
			"  | smart_edge_chip(level=0.50, contrast=0.74, seed=6)\n"
			"material cc_grime = pbr(color=\"#c8c4bc\", rough=0.30, metal=0.0, clearcoat=0.90, clearcoat_rough=0.06, height=0.50)\n"
			"  | smart_grime(amount=0.55, reach=0.24, color=\"#1a1712\", seed=8)\n"
			"material cc_rust = pbr(color=\"#8a929a\", rough=0.25, metal=0.95, clearcoat=0.90, clearcoat_rough=0.06, height=0.45)\n"
			"  | smart_rust(amount=0.55, drips_amt=0.45, scale=10.0, contrast=0.78, seed=4)\n"
			"material cc_moss = pbr(color=\"#88847c\", rough=0.40, metal=0.0, clearcoat=0.90, clearcoat_rough=0.06, height=bx)\n"
			"  | smart_moss(amount=0.55, scale=11.0, contrast=0.80, seed=2)\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "%s", res.error);
		res.free();

		// 1. smart_woven_cloth synthesizes spatially varying KHR_materials_sheen with finite channels.
		TexProgram* p_cloth = ev.tex_programs.get_ref(ev.scene.mat_map["cloth"]!!)!!;
		test::eq(p_cloth.uses_sheen, true);

		bool saw_cloth_sheen = false;
		for (int iy = 0; iy < 6; iy++)
		{
			for (int ix = 0; ix < 6; ix++)
			{
				EvalCtx ctx = {
					.pos = { ((float)ix + 0.35f) / 6.0f, 0.0f, ((float)iy + 0.42f) / 6.0f },
					.bbox = { 0.5f, 0.5f, 0.5f },
					.normal = { 0, 1, 0 },
					.bent_normal = { 0, 1, 0 },
					.ao = 1.0f,
					.tile_mode = true,
				};
				PbrSample s = p_cloth.eval(&ctx);
				assert(kiln_std_materials_test_helpers::pbr_in_range(s), "smart_woven_cloth sample invalid");
				if (s.sheen_color.x > 0.15f && s.sheen_roughness > 0.20f) saw_cloth_sheen = true;
			}
		}
		test::eq(saw_cloth_sheen, true);

		BakedPbrTextures cloth_tex = tex::synthesize_tileable_pbr(p_cloth, 64, { .bump_strength = 2.0f, .threads = 2 }, &tracker);
		defer cloth_tex.free();
		test::eq(cloth_tex.has_sheen, true);
		test::eq(cloth_tex.has_sheen_texture, true);
		test::eq(cloth_tex.has_clearcoat, false);
		test::eq(cloth_tex.sheen_rgba.len, (sz)(64 * 64 * 4));

		int sr_min = 255;
		int sr_max = 0;
		int sa_min = 255;
		int sa_max = 0;
		sz px_count = (sz)cloth_tex.width * (sz)cloth_tex.height;
		for (sz i = 0; i < px_count; i++)
		{
			int r = (int)cloth_tex.sheen_rgba[i * 4 + 0];
			int a = (int)cloth_tex.sheen_rgba[i * 4 + 3];
			if (r < sr_min) sr_min = r;
			if (r > sr_max) sr_max = r;
			if (a < sa_min) sa_min = a;
			if (a > sa_max) sa_max = a;
		}
		test::ge(sr_max - sr_min, 40);
		test::ge(sa_max - sa_min, 40);

		// 2. smart_edge_chip strips clearcoat on chipped convex edges while leaving flat faces glossy.
		TexProgram* p_chip = ev.tex_programs.get_ref(ev.scene.mat_map["cc_chip"]!!)!!;
		EvalCtx c_chip_flat = { .pos = { 0.41f, 0.29f, 0.33f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .curvature = 0.0f, .edge_wear = 0.0f };
		EvalCtx c_chip_edge = { .pos = { 0.41f, 0.29f, 0.33f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .curvature = 0.95f, .edge_wear = 0.95f };
		PbrSample sc_flat = p_chip.eval(&c_chip_flat);
		PbrSample sc_edge = p_chip.eval(&c_chip_edge);
		assert(kiln_std_materials_test_helpers::pbr_in_range(sc_flat), "cc_chip flat invalid");
		assert(kiln_std_materials_test_helpers::pbr_in_range(sc_edge), "cc_chip edge invalid");
		test::ge(sc_flat.clearcoat, 0.85f);
		test::lt(sc_edge.clearcoat, 0.15f);

		// 3. smart_grime strips clearcoat on lower-Y splash and occluded crevices.
		TexProgram* p_grime = ev.tex_programs.get_ref(ev.scene.mat_map["cc_grime"]!!)!!;
		EvalCtx c_gr_clean = { .pos = { 0.22f, 0.77f, 0.41f }, .bbox = { 0.5f, 0.85f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .cavity = 0.0f };
		EvalCtx c_gr_gnd   = { .pos = { 0.22f, 0.03f, 0.41f }, .bbox = { 0.5f, 0.02f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .cavity = 0.0f };
		EvalCtx c_gr_crev  = { .pos = { 0.22f, 0.77f, 0.41f }, .bbox = { 0.5f, 0.85f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 0.15f, .cavity = 0.85f };
		PbrSample sg_clean = p_grime.eval(&c_gr_clean);
		PbrSample sg_gnd = p_grime.eval(&c_gr_gnd);
		PbrSample sg_crev = p_grime.eval(&c_gr_crev);
		assert(kiln_std_materials_test_helpers::pbr_in_range(sg_clean), "cc_grime clean invalid");
		assert(kiln_std_materials_test_helpers::pbr_in_range(sg_gnd), "cc_grime ground invalid");
		assert(kiln_std_materials_test_helpers::pbr_in_range(sg_crev), "cc_grime crevice invalid");
		test::ge(sg_clean.clearcoat, 0.85f);
		test::lt(sg_gnd.clearcoat, sg_clean.clearcoat - 0.35f);
		test::lt(sg_crev.clearcoat, sg_clean.clearcoat - 0.35f);

		// 4. smart_rust strips clearcoat in corroded crevices.
		TexProgram* p_rust = ev.tex_programs.get_ref(ev.scene.mat_map["cc_rust"]!!)!!;
		EvalCtx c_rust_flat = { .pos = { 0.28f, 0.37f, 0.19f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .cavity = 0.0f };
		EvalCtx c_rust_crev = { .pos = { 0.28f, 0.37f, 0.19f }, .normal = { 0, 0, 1 }, .ao = 0.15f, .cavity = 0.85f };
		PbrSample sr_flat = p_rust.eval(&c_rust_flat);
		PbrSample sr_crev = p_rust.eval(&c_rust_crev);
		assert(kiln_std_materials_test_helpers::pbr_in_range(sr_flat), "cc_rust flat invalid");
		assert(kiln_std_materials_test_helpers::pbr_in_range(sr_crev), "cc_rust crevice invalid");
		test::gt(sr_flat.clearcoat, sr_crev.clearcoat + 0.50f);
		test::lt(sr_crev.clearcoat, 0.15f);

		// 5. smart_moss adds velvet sheen and strips clearcoat where moss covers the surface.
		TexProgram* p_moss = ev.tex_programs.get_ref(ev.scene.mat_map["cc_moss"]!!)!!;
		EvalCtx c_moss_low = { .pos = { 0.33f, 0.44f, 0.22f }, .bbox = { 0.05f, 0.5f, 0.5f }, .normal = { 0, 1, 0 }, .bent_normal = { 0, 1, 0 }, .ao = 0.55f, .cavity = 0.45f };
		EvalCtx c_moss_hi  = { .pos = { 0.33f, 0.44f, 0.22f }, .bbox = { 0.95f, 0.5f, 0.5f }, .normal = { 0, 1, 0 }, .bent_normal = { 0, 1, 0 }, .ao = 1.00f, .cavity = 0.00f };
		PbrSample sm_low = p_moss.eval(&c_moss_low);
		PbrSample sm_hi = p_moss.eval(&c_moss_hi);
		assert(kiln_std_materials_test_helpers::pbr_in_range(sm_low), "cc_moss low invalid");
		assert(kiln_std_materials_test_helpers::pbr_in_range(sm_hi), "cc_moss hi invalid");
		test::lt(sm_low.clearcoat, 0.25f);
		test::gt(sm_hi.clearcoat, sm_low.clearcoat + 0.35f);
		test::gt(sm_low.sheen_color.y, 0.25f);
		test::gt(sm_low.sheen_roughness, 0.40f);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_builtin_presets_sheen_and_clearcoat_synthesis()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		BakedMaps maps = kiln_std_materials_test_helpers::make_baked_cube_maps(64, &tracker);
		defer maps.free();

		// 1. FABRIC preset: non-zero warm yarn sheen attenuated in grimy crevices + textured sheen map.
		PresetParams fab = tex::default_preset_params(FABRIC);
		fab.grime = 0.85f;
		EvalCtx c_fab_clean = { .pos = { 0.31f, 0.47f, 0.23f }, .bbox = { 0.5f, 0.5f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .edge_wear = 0.0f, .cavity = 0.0f };
		EvalCtx c_fab_grimy = { .pos = { 0.31f, 0.47f, 0.23f }, .bbox = { 0.5f, 0.5f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 0.10f, .edge_wear = 0.0f, .cavity = 0.95f, .curvature = -0.6f };
		PbrSample sf_clean = tex::eval_preset(&c_fab_clean, &fab);
		PbrSample sf_grimy = tex::eval_preset(&c_fab_grimy, &fab);
		assert(kiln_std_materials_test_helpers::pbr_in_range(sf_clean), "fabric clean invalid");
		assert(kiln_std_materials_test_helpers::pbr_in_range(sf_grimy), "fabric grimy invalid");
		test::gt(sf_clean.sheen_color.x, 0.20f);
		test::gt(sf_clean.sheen_color.y, 0.20f);
		test::gt(sf_clean.sheen_color.z, 0.20f);
		test::ge(sf_clean.sheen_roughness, 0.42f);
		test::le(sf_clean.sheen_roughness, 0.92f);
		test::lt(sf_grimy.sheen_color.x, sf_clean.sheen_color.x - 0.05f);

		TexProgram fab_prog = tex::tex_program_from_preset(tex::default_preset_params(FABRIC), &tracker);
		defer fab_prog.free();
		BakedPbrTextures fab_tex = tex::synthesize_pbr(&maps, &fab_prog, { .bump_strength = 2.0f, .threads = 2 }, &tracker);
		defer fab_tex.free();
		test::eq(fab_tex.has_sheen, true);
		test::eq(fab_tex.has_sheen_texture, true);
		test::eq(fab_tex.has_clearcoat, false);
		test::eq(fab_tex.sheen_rgba.len, (sz)(64 * 64 * 4));

		// 2. RALLY_PAINT preset: glossy automotive clearcoat + orange-peel normal stripped by chips and mud.
		PresetParams rp = tex::default_preset_params(RALLY_PAINT);
		rp.wear = 0.85f;
		rp.grime = 0.85f;
		EvalCtx c_rp_clean = { .pos = { 0.31f, 0.72f, 0.23f }, .bbox = { 0.5f, 0.85f, 0.5f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .edge_wear = 0.0f, .cavity = 0.0f, .curvature = 0.0f };
		EvalCtx c_rp_chip  = { .pos = { 0.31f, 0.72f, 0.23f }, .bbox = { 0.5f, 0.85f, 0.5f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .edge_wear = 1.0f, .cavity = 0.0f, .curvature = 0.95f };
		EvalCtx c_rp_mud   = { .pos = { 0.31f, 0.04f, 0.23f }, .bbox = { 0.5f, 0.02f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 0.40f, .edge_wear = 0.0f, .cavity = 0.85f, .curvature = -0.3f };
		PbrSample srp_clean = tex::eval_preset(&c_rp_clean, &rp);
		PbrSample srp_chip = tex::eval_preset(&c_rp_chip, &rp);
		PbrSample srp_mud = tex::eval_preset(&c_rp_mud, &rp);
		assert(kiln_std_materials_test_helpers::pbr_in_range(srp_clean), "rally clean invalid");
		assert(kiln_std_materials_test_helpers::pbr_in_range(srp_chip), "rally chip invalid");
		assert(kiln_std_materials_test_helpers::pbr_in_range(srp_mud), "rally mud invalid");
		test::eq_approx(srp_clean.clearcoat, 0.92, delta: 1e-4);
		test::ge(srp_clean.clearcoat_roughness, 0.04f);
		test::le(srp_clean.clearcoat_roughness, 0.45f);
		test::lt(srp_chip.clearcoat, 0.05f);
		test::eq_approx(srp_chip.clearcoat_bump, 0.0, delta: 1e-4);
		test::lt(srp_mud.clearcoat, 0.15f);

		TexProgram rp_prog = tex::tex_program_from_preset(tex::default_preset_params(RALLY_PAINT), &tracker);
		defer rp_prog.free();
		BakedPbrTextures rp_tex = tex::synthesize_pbr(&maps, &rp_prog, { .bump_strength = 2.0f, .threads = 2 }, &tracker);
		defer rp_tex.free();
		test::eq(rp_tex.has_clearcoat, true);
		test::eq(rp_tex.has_clearcoat_texture, true);
		test::eq(rp_tex.has_clearcoat_normal, true);
		test::eq(rp_tex.clearcoat_rgb.len, (sz)(64 * 64 * 3));
		test::eq(rp_tex.clearcoat_normal_rgb.len, (sz)(64 * 64 * 3));

		// 3. OAK_WOOD preset: satin varnish clearcoat stripped on worn edges and dirty crevices.
		PresetParams oak = tex::default_preset_params(OAK_WOOD);
		oak.wear = 0.85f;
		oak.grime = 0.85f;
		EvalCtx c_oak_clean = { .pos = { 0.18f, 0.50f, 0.22f }, .bbox = { 0.5f, 0.5f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .edge_wear = 0.0f, .cavity = 0.0f, .curvature = 0.0f };
		EvalCtx c_oak_worn  = { .pos = { 0.18f, 0.50f, 0.22f }, .bbox = { 0.5f, 0.5f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .edge_wear = 1.0f, .cavity = 0.0f, .curvature = 0.95f };
		EvalCtx c_oak_dirty = { .pos = { 0.18f, 0.50f, 0.22f }, .bbox = { 0.5f, 0.5f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 0.10f, .edge_wear = 0.0f, .cavity = 0.95f, .curvature = -0.6f };
		PbrSample soak_clean = tex::eval_preset(&c_oak_clean, &oak);
		PbrSample soak_worn = tex::eval_preset(&c_oak_worn, &oak);
		PbrSample soak_dirty = tex::eval_preset(&c_oak_dirty, &oak);
		assert(kiln_std_materials_test_helpers::pbr_in_range(soak_clean), "oak clean invalid");
		assert(kiln_std_materials_test_helpers::pbr_in_range(soak_worn), "oak worn invalid");
		assert(kiln_std_materials_test_helpers::pbr_in_range(soak_dirty), "oak dirty invalid");
		test::ge(soak_clean.clearcoat, 0.12f);
		test::le(soak_clean.clearcoat, 0.37f);
		test::ge(soak_clean.clearcoat_roughness, 0.18f);
		test::le(soak_clean.clearcoat_roughness, 0.55f);
		test::lt(soak_worn.clearcoat, soak_clean.clearcoat * 0.20f);
		test::lt(soak_dirty.clearcoat, soak_clean.clearcoat * 0.65f);

		TexProgram oak_prog = tex::tex_program_from_preset(tex::default_preset_params(OAK_WOOD), &tracker);
		defer oak_prog.free();
		BakedPbrTextures oak_tex = tex::synthesize_pbr(&maps, &oak_prog, { .bump_strength = 2.0f, .threads = 2 }, &tracker);
		defer oak_tex.free();
		test::eq(oak_tex.has_clearcoat, true);
		test::eq(oak_tex.has_clearcoat_texture, true);
		test::eq(oak_tex.has_clearcoat_normal, false);
		test::eq(oak_tex.has_sheen, false);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_brushed_steel_preset_anisotropy_and_crevice_strip()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		BakedMaps maps = kiln_std_materials_test_helpers::make_baked_cube_maps(64, &tracker);
		defer maps.free();

		// 1. Direct preset eval: clean steel has strong directional anisotropy (~0.68), stripped in grime/rust crevices.
		PresetParams bs = tex::default_preset_params(BRUSHED_STEEL);
		bs.grime = 0.85f;
		EvalCtx c_clean = { .pos = { 0.31f, 0.47f, 0.23f }, .bbox = { 0.5f, 0.5f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .edge_wear = 0.0f, .cavity = 0.0f };
		EvalCtx c_crev = { .pos = { 0.31f, 0.47f, 0.23f }, .bbox = { 0.5f, 0.1f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 0.10f, .edge_wear = 0.0f, .cavity = 0.95f, .curvature = -0.6f };
		PbrSample s_clean = tex::eval_preset(&c_clean, &bs);
		PbrSample s_crev = tex::eval_preset(&c_crev, &bs);
		assert(kiln_std_materials_test_helpers::pbr_in_range(s_clean), "brushed_steel clean invalid");
		assert(kiln_std_materials_test_helpers::pbr_in_range(s_crev), "brushed_steel crevice invalid");
		test::ge(s_clean.anisotropy, 0.58f);
		test::le(s_clean.anisotropy, 0.78f);
		test::eq_approx((double)s_clean.anisotropy_rotation, 0.0, delta: 1e-5);
		test::lt(s_crev.anisotropy, 0.05f);

		// Heavy rust in crevices also strips metallic anisotropy even when grime == 0.
		PresetParams bs_rust = tex::default_preset_params(BRUSHED_STEEL);
		bs_rust.grime = 0.0f;
		bs_rust.rust = 0.90f;
		bool saw_rust_strip = false;
		for (int i = 0; i < 8; i++)
		{
			EvalCtx c_r = c_crev;
			c_r.pos = { 0.15f + (float)i * 0.11f, 0.23f + (float)i * 0.07f, 0.31f };
			PbrSample sr = tex::eval_preset(&c_r, &bs_rust);
			assert(kiln_std_materials_test_helpers::pbr_in_range(sr), "brushed_steel rust invalid");
			if (sr.anisotropy < 0.05f) saw_rust_strip = true;
		}
		test::eq(saw_rust_strip, true);

		// 2. DSL `preset("brushed_steel")` synthesizes spatially varying tangent-aligned `anisotropy_rgb`.
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();
		lang::EvalResult res = ev.eval("material steel = preset(\"brushed_steel\")\n");
		assert(res.ok, "%s", res.error);
		res.free();

		TexProgram* prog = ev.tex_programs.get_ref(ev.scene.mat_map["steel"]!!)!!;
		BakedPbrTextures texs = tex::synthesize_pbr(&maps, prog, { .bump_strength = 2.0f, .threads = 2 }, &tracker);
		defer texs.free();

		test::eq(texs.has_anisotropy, true);
		test::eq(texs.has_anisotropy_texture, true);
		test::eq(texs.anisotropy_rgb.len, (sz)(64 * 64 * 3));

		int b_min = 255;
		int b_max = 0;
		sz count = (sz)maps.width * (sz)maps.height;
		for (sz i = 0; i < count; i++)
		{
			if (!maps.valid[i]) continue;
			test::eq(texs.anisotropy_rgb[i * 3 + 0], (char)255);
			test::eq(texs.anisotropy_rgb[i * 3 + 1], (char)128);
			int b_val = (int)texs.anisotropy_rgb[i * 3 + 2];
			if (b_val < b_min) b_min = b_val;
			if (b_val > b_max) b_max = b_val;
		}
		test::ge(b_max, 165);
		test::le(b_min, 25);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_std_materials_phase2_anisotropy_specular_and_showcase_ruby()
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
			"material bronze = smart_aged_bronze(patina=0.52, wear=0.50, seed=9)\n"
			"material bronze_dry = smart_aged_bronze(patina=0.0, wear=0.50, seed=9)\n"
			"material stone = smart_stone_wall(scale=4.0, ratio=2.0, moss=0.0, seed=7)\n"
			"material aniso_rust = pbr(color=metal_f0(\"steel\"), rough=0.24, metal=1.0, anisotropy=0.70, height=0.45)\n"
			"  | smart_rust(amount=0.55, drips_amt=0.45, scale=10.0, contrast=0.78, seed=4)\n"
			"material aniso_grime = pbr(color=metal_f0(\"steel\"), rough=0.24, metal=1.0, anisotropy=0.70, height=0.50)\n"
			"  | smart_grime(amount=0.55, reach=0.24, color=\"#1a1712\", seed=8)\n"
			"material aniso_moss = pbr(color=metal_f0(\"steel\"), rough=0.24, metal=1.0, anisotropy=0.70, height=bx)\n"
			"  | smart_moss(amount=0.55, scale=11.0, contrast=0.80, seed=2)\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "%s", res.error);
		res.free();

		// 1. smart_aged_bronze synthesizes brushed anisotropy stripped by crevice tarnish and verdigris patina.
		TexProgram* p_br = ev.tex_programs.get_ref(ev.scene.mat_map["bronze"]!!)!!;
		TexProgram* p_br_dry = ev.tex_programs.get_ref(ev.scene.mat_map["bronze_dry"]!!)!!;
		test::eq(p_br.uses_anisotropy, true);

		EvalCtx c_br_open = { .pos = { 0.31f, 0.42f, 0.17f }, .normal = { 0, 0, 1 }, .bent_normal = { 0, 0, 1 }, .ao = 1.0f, .contact_ao = 1.0f, .cavity = 0.0f, .curvature = 0.0f, .edge_wear = 0.0f };
		EvalCtx c_br_crev = { .pos = { 0.31f, 0.42f, 0.17f }, .normal = { 0, 0, 1 }, .bent_normal = { 0, 0.5f, 0.86f }, .ao = 0.12f, .contact_ao = 0.12f, .cavity = 0.90f, .curvature = -0.3f, .edge_wear = 0.0f };
		PbrSample s_bo = p_br.eval(&c_br_open);
		PbrSample s_bc = p_br.eval(&c_br_crev);
		PbrSample s_bd = p_br_dry.eval(&c_br_crev);
		assert(kiln_std_materials_test_helpers::pbr_in_range(s_bo), "bronze open invalid");
		assert(kiln_std_materials_test_helpers::pbr_in_range(s_bc), "bronze patina crevice invalid");
		assert(kiln_std_materials_test_helpers::pbr_in_range(s_bd), "bronze tarnish crevice invalid");
		test::ge(s_bo.anisotropy, 0.33f);
		test::lt(s_bc.anisotropy, 0.15f);
		test::lt(s_bd.anisotropy, 0.10f);

		BakedPbrTextures b_br = tex::synthesize_pbr(&maps, p_br, { .bump_strength = 2.0f, .threads = 2 }, &tracker);
		defer b_br.free();
		test::eq(b_br.has_anisotropy, true);
		test::eq(b_br.has_anisotropy_texture, true);
		test::eq(b_br.anisotropy_rgb.len, (sz)(64 * 64 * 3));
		int br_min = 255;
		int br_max = 0;
		sz count = (sz)maps.width * (sz)maps.height;
		for (sz i = 0; i < count; i++)
		{
			if (!maps.valid[i]) continue;
			int b_val = (int)b_br.anisotropy_rgb[i * 3 + 2];
			if (b_val < br_min) br_min = b_val;
			if (b_val > br_max) br_max = b_val;
		}
		test::ge(br_max, 88);
		test::le(br_min, 30);

		// 2. smart_stone_wall synthesizes spatially varying dielectric cavity specular occlusion (`has_specular == true`).
		TexProgram* p_st = ev.tex_programs.get_ref(ev.scene.mat_map["stone"]!!)!!;
		test::eq(p_st.uses_specular, true);
		BakedPbrTextures b_st = tex::synthesize_pbr(&maps, p_st, { .bump_strength = 2.0f, .threads = 2 }, &tracker);
		defer b_st.free();
		test::eq(b_st.has_specular, true);
		test::eq(b_st.has_specular_texture, true);
		test::eq(b_st.specular_rgba.len, (sz)(64 * 64 * 4));
		int sp_min = 255;
		int sp_max = 0;
		for (sz i = 0; i < count; i++)
		{
			if (!maps.valid[i]) continue;
			test::eq(b_st.specular_rgba[i * 4 + 0], (char)255);
			test::eq(b_st.specular_rgba[i * 4 + 1], (char)255);
			test::eq(b_st.specular_rgba[i * 4 + 2], (char)255);
			int a_val = (int)b_st.specular_rgba[i * 4 + 3];
			if (a_val < sp_min) sp_min = a_val;
			if (a_val > sp_max) sp_max = a_val;
		}
		test::le(sp_min, 135);
		test::ge(sp_max, 230);

		// 3. smart_rust, smart_grime, and smart_moss strip anisotropy naturally on a brushed metal base.
		TexProgram* p_rust = ev.tex_programs.get_ref(ev.scene.mat_map["aniso_rust"]!!)!!;
		EvalCtx c_rust_flat = { .pos = { 0.28f, 0.37f, 0.19f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .cavity = 0.0f };
		EvalCtx c_rust_crev = { .pos = { 0.28f, 0.37f, 0.19f }, .normal = { 0, 0, 1 }, .ao = 0.15f, .cavity = 0.85f };
		PbrSample sr_flat = p_rust.eval(&c_rust_flat);
		PbrSample sr_crev = p_rust.eval(&c_rust_crev);
		test::gt(sr_flat.anisotropy, sr_crev.anisotropy + 0.40f);
		test::lt(sr_crev.anisotropy, 0.12f);

		TexProgram* p_grime = ev.tex_programs.get_ref(ev.scene.mat_map["aniso_grime"]!!)!!;
		EvalCtx c_gr_clean = { .pos = { 0.22f, 0.77f, 0.41f }, .bbox = { 0.5f, 0.85f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .cavity = 0.0f };
		EvalCtx c_gr_gnd   = { .pos = { 0.22f, 0.03f, 0.41f }, .bbox = { 0.5f, 0.02f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .cavity = 0.0f };
		EvalCtx c_gr_crev  = { .pos = { 0.22f, 0.77f, 0.41f }, .bbox = { 0.5f, 0.85f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 0.15f, .cavity = 0.85f };
		PbrSample sg_clean = p_grime.eval(&c_gr_clean);
		PbrSample sg_gnd = p_grime.eval(&c_gr_gnd);
		PbrSample sg_crev = p_grime.eval(&c_gr_crev);
		test::ge(sg_clean.anisotropy, 0.65f);
		test::lt(sg_gnd.anisotropy, sg_clean.anisotropy - 0.25f);
		test::lt(sg_crev.anisotropy, sg_clean.anisotropy - 0.25f);

		TexProgram* p_moss = ev.tex_programs.get_ref(ev.scene.mat_map["aniso_moss"]!!)!!;
		EvalCtx c_moss_low = { .pos = { 0.33f, 0.44f, 0.22f }, .bbox = { 0.05f, 0.5f, 0.5f }, .normal = { 0, 1, 0 }, .bent_normal = { 0, 1, 0 }, .ao = 0.55f, .cavity = 0.45f };
		EvalCtx c_moss_hi  = { .pos = { 0.33f, 0.44f, 0.22f }, .bbox = { 0.95f, 0.5f, 0.5f }, .normal = { 0, 1, 0 }, .bent_normal = { 0, 1, 0 }, .ao = 1.00f, .cavity = 0.00f };
		PbrSample sm_low = p_moss.eval(&c_moss_low);
		PbrSample sm_hi = p_moss.eval(&c_moss_hi);
		test::lt(sm_low.anisotropy, 0.20f);
		test::gt(sm_hi.anisotropy, sm_low.anisotropy + 0.25f);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);

	// 4. Showcase `examples/treasure_chest.kiln` ruby compiles as refractive dispersive corundum with lazy thickness.
	char[] chest_raw = file::load(mem, "examples/treasure_chest.kiln")!!;
	defer alloc::free(mem, chest_raw);
	lang::Evaluator chest_ev;
	chest_ev.init(mem);
	defer chest_ev.free();
	chest_ev.set_base_dir("examples");
	lang::EvalResult chest_res = chest_ev.eval((String)chest_raw);
	defer chest_res.free();
	assert(chest_res.ok, "%s", chest_res.error);

	TexProgram* p_ruby = chest_ev.tex_programs.get_ref(chest_ev.scene.mat_map["ruby"]!!)!!;
	test::eq(p_ruby.uses_transmission, true);
	test::eq(p_ruby.uses_volume, true);
	test::eq(p_ruby.uses_thickness, true);
	test::eq(p_ruby.has_ior, true);
	test::eq_approx((double)p_ruby.ior, 1.77, delta: 1e-4);
	test::eq(p_ruby.has_attenuation, true);
	test::eq_approx((double)p_ruby.attenuation_distance, 0.025, delta: 1e-4);
	test::eq_approx((double)p_ruby.dispersion, 0.28, delta: 1e-4);
	EvalCtx c_ruby_thin = { .normal = { 0, 0, 1 }, .ao = 1.0f, .thickness = 0.1f };
	EvalCtx c_ruby_thick = { .normal = { 0, 0, 1 }, .ao = 1.0f, .thickness = 1.0f };
	PbrSample sr_thin = p_ruby.eval(&c_ruby_thin);
	PbrSample sr_thick = p_ruby.eval(&c_ruby_thick);
	assert(kiln_std_materials_test_helpers::pbr_in_range(sr_thin), "ruby thin invalid");
	assert(kiln_std_materials_test_helpers::pbr_in_range(sr_thick), "ruby thick invalid");
	test::eq_approx((double)sr_thick.transmission, 0.88, delta: 1e-4);
	test::eq_approx((double)sr_thick.metallic, 0.0, delta: 1e-5);
	test::eq_approx((double)sr_thin.thickness, 0.008, delta: 1e-4);
	test::eq_approx((double)sr_thick.thickness, 0.04, delta: 1e-4);
}
