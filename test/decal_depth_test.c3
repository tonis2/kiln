<* Helpers for `decal_proj` border feathering, normal falloff, companion depth/normal maps, and zero-leak tests. *>
module kiln_decal_depth_test_helpers;

import std::math;
import image;
import image::png;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;

fn void write_rgba_png(String path, uint w, uint h, char[] rgba)
{
	image::Image img = {
		.width = w,
		.height = h,
		.bit_depth = 8,
		.format = RGBA,
		.pixels = rgba,
	};
	image::png::save_file(&img, path)!!;
}

fn BakedMaps make_sphere_head_maps(Vec3d center, double radius, uint res, Allocator allocator)
{
	PolyMesh head = mesh::prim_sphere(radius, 32, 24)!!;
	defer head.free();
	mesh::op_move(&head, center.x, center.y, center.z);
	mesh::op_uv_unwrap(&head, 50.0, 0.02)!!;
	TriMesh tri = head.triangulate(mem);
	defer tri.free();
	return tex::bake_geometry_maps(
		&head,
		&tri,
		null,
		{ .res = res, .ao_samples = 8, .threads = 2 },
		allocator)!!;
}

// Build a centered front-facing `+Z` quad (`x in [-0.5, 0.5], y in [-0.5, 0.5], z = 0`) with upright UVs (`T=+X, B=+Y`).
fn BakedMaps make_centered_front_quad_maps(uint res, Allocator allocator)
{
	PolyMesh quad;
	quad.init(allocator);
	defer quad.free();
	quad.add_vert({ -0.5, -0.5, 0.0 });
	quad.add_vert({  0.5, -0.5, 0.0 });
	quad.add_vert({  0.5,  0.5, 0.0 });
	quad.add_vert({ -0.5,  0.5, 0.0 });
	quad.add_face({ 0, 1, 2, 3 });
	quad.uvs.push({ 0.0f, 1.0f });
	quad.uvs.push({ 1.0f, 1.0f });
	quad.uvs.push({ 1.0f, 0.0f });
	quad.uvs.push({ 0.0f, 0.0f });

	TriMesh tri = quad.triangulate(allocator);
	defer tri.free();
	mesh::compute_tangents(&tri);
	return tex::bake_geometry_maps(
		&quad,
		&tri,
		null,
		{ .res = res, .disable_ao = true, .no_dilation = true, .threads = 1 },
		allocator)!!;
}

fn Vec3f unpack_world_normal_at(BakedMaps* maps, BakedPbrTextures* pbr, sz idx)
{
	Vec3f tn = {
		(float)pbr.normal_rgb[idx * 3 + 0] / 255.0f * 2.0f - 1.0f,
		(float)pbr.normal_rgb[idx * 3 + 1] / 255.0f * 2.0f - 1.0f,
		(float)pbr.normal_rgb[idx * 3 + 2] / 255.0f * 2.0f - 1.0f,
	};
	Vec3f n = kmath::vec3f_safe_norm(maps.normal[idx]);
	Vec4f t4 = maps.tangent[idx];
	Vec3f t = kmath::vec3f_safe_norm((Vec3f){ t4.x, t4.y, t4.z } - n * n.dot({ t4.x, t4.y, t4.z }));
	Vec3f b = kmath::vec3f_safe_norm(n.cross(t) * (t4.w < 0.0f ? -1.0f : 1.0f));
	return kmath::vec3f_safe_norm(t * tn.x + b * tn.y + n * tn.z);
}

fn lang::ExprId first_material_expr(lang::Program* prog)
{
	foreach (sid : prog.top_stmts)
	{
		lang::Stmt st = *prog.stmt(sid);
		if (st.kind == MATERIAL) return st.material.value;
	}
	unreachable("Expected material statement in test script");
}

<* Verification test suite for `decal_proj` feathering, grazing falloff, companion depth/normal relief, and cavity AO. *>
module kiln_decal_depth_test @test;

import std::core::mem::allocators;
import std::io::file;
import std::math;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;
import kiln_decal_depth_test_helpers;

fn void test_border_fade_and_normal_falloff_expr_and_stage()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"material expr_fade {\n"
		"    m = decal_proj(1.0, pos=(0, 1.0, 0.5), dir=(0, 0, 1), size=(0.4, 0.4), depth=0.1, border_fade=0.20, normal_falloff=0.30)\n"
		"    pbr(color=\"#808080\", height=m)\n"
		"}\n"
		"material expr_clamped_bf {\n"
		"    m = decal_proj(1.0, pos=(0, 1.0, 0.5), dir=(0, 0, 1), size=(0.4, 0.4), depth=0.1, border_fade=0.90)\n"
		"    pbr(color=\"#808080\", height=m)\n"
		"}\n"
		"material expr_legacy {\n"
		"    m = decal_proj(1.0, pos=(0, 1.0, 0.5), dir=(0, 0, 1), size=(0.4, 0.4), depth=0.1)\n"
		"    pbr(color=\"#808080\", height=m)\n"
		"}\n"
		"material stage_fade {\n"
		"    pbr(color=\"#000000\", rough=0.8)\n"
		"      | decal_proj(1.0, pos=(0, 1.0, 0.5), dir=(0, 0, 1), size=(0.4, 0.4), depth=0.1, border_fade=0.20, normal_falloff=0.30, color=\"#ffffff\")\n"
		"}\n";

	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	TexProgram* p_expr = ev.tex_programs.get_ref(ev.scene.mat_map["expr_fade"]!!)!!;
	TexProgram* p_clamp = ev.tex_programs.get_ref(ev.scene.mat_map["expr_clamped_bf"]!!)!!;
	TexProgram* p_leg = ev.tex_programs.get_ref(ev.scene.mat_map["expr_legacy"]!!)!!;
	TexProgram* p_stage = ev.tex_programs.get_ref(ev.scene.mat_map["stage_fade"]!!)!!;

	// Center hit (`u=0.5, v=0.5, nd=1.0`) is full weight.
	EvalCtx c_center = { .pos = { 0.0f, 1.0f, 0.5f }, .normal = { 0.0f, 0.0f, 1.0f } };
	test::eq_approx(p_expr.eval(&c_center).height, 1.0, delta: 1e-5);
	test::eq_approx(p_stage.eval(&c_center).albedo.x, 1.0, delta: 1e-4);

	// Border fade: `size_x = 0.4` -> `u = 0.5 + x / 0.4`.
	// At `x = -0.16`, `u = 0.10` (halfway through `border_fade=0.20`) -> `smoothstep(0, 0.2, 0.1) = 0.5`.
	EvalCtx c_u_mid = { .pos = { -0.16f, 1.0f, 0.5f }, .normal = { 0.0f, 0.0f, 1.0f } };
	// At `y = 1.18`, `v = 0.95` (`edge_d = 0.05`) -> smoothly near 0, whereas legacy stays 1.0.
	EvalCtx c_v_edge = { .pos = { 0.0f, 1.18f, 0.5f }, .normal = { 0.0f, 0.0f, 1.0f } };
	test::eq_approx(p_expr.eval(&c_u_mid).height, 0.5, delta: 1e-4);
	test::eq_approx(p_stage.eval(&c_u_mid).albedo.x, 0.5, delta: 1e-4);
	float ve = p_expr.eval(&c_v_edge).height;
	test::gt(ve, 0.01f);
	test::lt(ve, 0.25f);
	test::eq_approx(p_leg.eval(&c_v_edge).height, 1.0, delta: 1e-5);

	// Clamped `border_fade=0.90` behaves as `0.50`: at `u=0.25` (`x=-0.10`), weight is `0.50`.
	EvalCtx c_clamp_mid = { .pos = { -0.10f, 1.0f, 0.5f }, .normal = { 0.0f, 0.0f, 1.0f } };
	test::eq_approx(p_clamp.eval(&c_clamp_mid).height, 0.5, delta: 1e-4);

	// Grazing angle normal_falloff=0.30: ramp spans [0.30, 0.75].
	// At `nd = 0.20` (`<= 0.30`): strictly 0 (whereas legacy `smoothstep(0, 0.25, 0.20)` is > 0.85!).
	EvalCtx c_graz = { .pos = { 0.0f, 1.0f, 0.5f }, .normal = { math::sqrt(1.0f - 0.04f), 0.0f, 0.20f } };
	EvalCtx c_nf_mid = { .pos = { 0.0f, 1.0f, 0.5f }, .normal = { math::sqrt(1.0f - 0.525f * 0.525f), 0.0f, 0.525f } };
	EvalCtx c_nf_full = { .pos = { 0.0f, 1.0f, 0.5f }, .normal = { math::sqrt(1.0f - 0.80f * 0.80f), 0.0f, 0.80f } };
	test::eq_approx(p_expr.eval(&c_graz).height, 0.0, delta: 1e-6);
	test::eq_approx(p_stage.eval(&c_graz).albedo.x, 0.0, delta: 1e-6);
	test::gt(p_leg.eval(&c_graz).height, 0.85f);
	test::eq_approx(p_expr.eval(&c_nf_mid).height, 0.5, delta: 1e-3);
	test::eq_approx(p_stage.eval(&c_nf_mid).albedo.x, 0.5, delta: 1e-3);
	test::eq_approx(p_expr.eval(&c_nf_full).height, 1.0, delta: 1e-5);
}

fn void test_sphere_head_albedo_depth_normal_and_cavity_bake()
{
	String albedo_path = "/tmp/kiln_decal_depth_test_albedo.png";
	String depth_path = "/tmp/kiln_decal_depth_test_depth.png";
	defer (void)file::delete(albedo_path);
	defer (void)file::delete(depth_path);

	const uint TEX_SZ = 64;
	char[TEX_SZ * TEX_SZ * 4] alb_px;
	char[TEX_SZ * TEX_SZ * 4] dep_px;

	for (uint y = 0; y < TEX_SZ; y++)
	{
		float fy = ((float)y + 0.5f) / (float)TEX_SZ; // 0 = top (+v), 1 = bottom (-v)
		for (uint x = 0; x < TEX_SZ; x++)
		{
			float fx = ((float)x + 0.5f) / (float)TEX_SZ;
			sz o = ((sz)y * (sz)TEX_SZ + (sz)x) * 4;

			// Distinct teal/gold portrait patch with sharp internal contrast and solid alpha.
			alb_px[o + 0] = (char)(fx > 0.5f ? 225 : 40);
			alb_px[o + 1] = (char)(fy < 0.5f ? 190 : 80);
			alb_px[o + 2] = 215;
			alb_px[o + 3] = 255;

			// Depth map: neutral 0.5 background, embossed ridge in upper half (`fy ~ 0.30`),
			// recessed valley crease in lower half (`fy ~ 0.72`).
			float d_ridge = math::abs(fy - 0.30f) / 0.10f;
			float ridge = d_ridge < 1.0f ? (1.0f - d_ridge) * 0.45f : 0.0f;
			float d_valley = math::abs(fy - 0.72f) / 0.10f;
			float valley = d_valley < 1.0f ? (1.0f - d_valley) * 0.45f : 0.0f;
			float h_val = math::clamp(0.5f + ridge - valley, 0.0f, 1.0f);
			char hv = (char)math::clamp(math::round(h_val * 255.0f), 0.0f, 255.0f);
			dep_px[o + 0] = hv;
			dep_px[o + 1] = hv;
			dep_px[o + 2] = hv;
			dep_px[o + 3] = 255;
		}
	}
	kiln_decal_depth_test_helpers::write_rgba_png(albedo_path, TEX_SZ, TEX_SZ, alb_px[..]);
	kiln_decal_depth_test_helpers::write_rgba_png(depth_path, TEX_SZ, TEX_SZ, dep_px[..]);

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"import \"std/characters.kiln\"\n"
		"material flat_base_decal {\n"
		"    pbr(color=\"#d6a584\", rough=0.78, metal=0.0)\n"
		"      | decal_proj(\"/tmp/kiln_decal_depth_test_albedo.png\",\n"
		"          pos=(0, 1.635, 0.105), dir=(0, 0, 1), up=(0, 1, 0), size=(0.15, 0.15), depth=0.12,\n"
		"          border_fade=0.15, normal_falloff=0.30,\n"
		"          height_map=\"/tmp/kiln_decal_depth_test_depth.png\", height_strength=0.15, mid=0.5, cavity_strength=0.4)\n"
		"}\n"
		"material skin_decal {\n"
		"    smart_skin(base=\"#d6a584\")\n"
		"      | decal_proj(\"/tmp/kiln_decal_depth_test_albedo.png\",\n"
		"          pos=(0, 1.635, 0.105), dir=(0, 0, 1), up=(0, 1, 0), size=(0.15, 0.15), depth=0.12,\n"
		"          border_fade=0.15, normal_falloff=0.30,\n"
		"          depth_map=\"/tmp/kiln_decal_depth_test_depth.png\", relief=0.15, cavity_strength=0.4)\n"
		"}\n";

	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	TexProgram* p_flat = ev.tex_programs.get_ref(ev.scene.mat_map["flat_base_decal"]!!)!!;
	TexProgram* p_skin = ev.tex_programs.get_ref(ev.scene.mat_map["skin_decal"]!!)!!;

	// Verify pointwise valley AO darkening directly at the crease (`fy = 0.72 -> v = 0.28 -> y = 1.635 + (0.28 - 0.5) * 0.15 = 1.602`).
	EvalCtx c_ridge = { .pos = { 0.0f, 1.665f, 0.105f }, .normal = { 0, 0, 1 }, .ao = 1.0f };
	EvalCtx c_valley = { .pos = { 0.0f, 1.602f, 0.105f }, .normal = { 0, 0, 1 }, .ao = 1.0f };
	EvalCtx c_back_pt = { .pos = { 0.0f, 1.635f, -0.105f }, .normal = { 0, 0, -1 }, .ao = 1.0f };
	PbrSample sr = p_flat.eval(&c_ridge);
	PbrSample sv = p_flat.eval(&c_valley);
	PbrSample sb = p_flat.eval(&c_back_pt);
	test::gt(sr.height, 0.05f);
	test::lt(sv.height, -0.05f);
	test::eq_approx(sr.ao, 1.0, delta: 1e-4);
	test::lt(sv.ao, 0.85f);
	test::eq_approx(sb.height, 0.0, delta: 1e-6);
	test::eq_approx(sb.ao, 1.0, delta: 1e-6);

	// Bake 128x128 sphere/head geometry maps and synthesize PBR textures.
	BakedMaps head_maps = kiln_decal_depth_test_helpers::make_sphere_head_maps({ 0.0, 1.635, 0.0 }, 0.105, 128, mem);
	defer head_maps.free();

	BakedPbrTextures tex_flat = tex::synthesize_pbr(&head_maps, p_flat, { .bump_strength = 2.0f, .threads = 2 }, mem);
	defer tex_flat.free();

	BakedPbrTextures tex_skin = tex::synthesize_pbr(&head_maps, p_skin, { .bump_strength = 2.0f, .threads = 2 }, mem);
	defer tex_skin.free();

	sz front_color_hits = 0;
	sz front_perturbed_normals = 0;
	sz grazing_checked = 0;
	sz grazing_smeared = 0;
	sz back_checked = 0;
	sz back_non_flat = 0;
	sz back_blue_tint = 0;
	sz count = (sz)head_maps.width * (sz)head_maps.height;

	for (sz i = 0; i < count; i++)
	{
		if (!head_maps.valid[i]) continue;
		Vec3f p = head_maps.position[i];
		Vec3f n = head_maps.normal[i];
		int r = (int)tex_flat.albedo_rgba[i * 4 + 0];
		int g = (int)tex_flat.albedo_rgba[i * 4 + 1];
		int b = (int)tex_flat.albedo_rgba[i * 4 + 2];
		int nx = (int)tex_flat.normal_rgb[i * 3 + 0];
		int ny = (int)tex_flat.normal_rgb[i * 3 + 1];
		int nz = (int)tex_flat.normal_rgb[i * 3 + 2];

		// Inside front decal core (`n.z > 0.78`, well within bounds).
		if (n.z > 0.78f && math::abs(p.x) < 0.045f && math::abs(p.y - 1.635f) < 0.045f)
		{
			if (b > 175) front_color_hits++;
			if (math::abs(nx - 128) > 12 || math::abs(ny - 128) > 12) front_perturbed_normals++;
		}
		// Grazing temples inside XY projection rectangle (`n.z in (0, 0.25]` < `normal_falloff=0.30`).
		else if (n.z > 0.01f && n.z <= 0.25f && math::abs(p.x) < 0.07f && math::abs(p.y - 1.635f) < 0.07f)
		{
			grazing_checked++;
			if (b > r + 10) grazing_smeared++;
		}
		// Back hemisphere (`n.z < -0.15`): strictly flat `(128, 128, 255)` normal and clean base skin `#d6a584`.
		else if (n.z < -0.15f && p.z < 0.0f)
		{
			back_checked++;
			if (nx != 128 || ny != 128 || nz != 255) back_non_flat++;
			if (b > 160) back_blue_tint++;
		}
	}

	test::gt(front_color_hits, (sz)30);
	test::gt(front_perturbed_normals, (sz)25);
	test::gt(grazing_checked, (sz)10);
	test::eq(grazing_smeared, (sz)0);
	test::gt(back_checked, (sz)100);
	test::eq(back_non_flat, (sz)0);
	test::eq(back_blue_tint, (sz)0);

	// Verify `smart_skin() | decal_proj(..., depth_map=..., relief=...)` also receives projected front colors and zero back bleed.
	sz skin_front_blue = 0;
	sz skin_back_blue = 0;
	for (sz i = 0; i < count; i++)
	{
		if (!head_maps.valid[i]) continue;
		Vec3f p = head_maps.position[i];
		Vec3f n = head_maps.normal[i];
		int r = (int)tex_skin.albedo_rgba[i * 4 + 0];
		int b = (int)tex_skin.albedo_rgba[i * 4 + 2];
		if (n.z > 0.78f && math::abs(p.x) < 0.045f && math::abs(p.y - 1.635f) < 0.045f && b > 175) skin_front_blue++;
		if (n.z < -0.15f && p.z < 0.0f && b > r + 10) skin_back_blue++;
	}
	test::gt(skin_front_blue, (sz)30);
	test::eq(skin_back_blue, (sz)0);
}

fn void test_decal_normal_map_mirror_x_flip_y_and_curved_preservation()
{
	String alb_path = "/tmp/kiln_decal_depth_test_nm_alb.png";
	String nrm_path = "/tmp/kiln_decal_depth_test_nm_map.png";
	String flat_nrm_path = "/tmp/kiln_decal_depth_test_nm_flat.png";
	defer (void)file::delete(alb_path);
	defer (void)file::delete(nrm_path);
	defer (void)file::delete(flat_nrm_path);

	const uint N = 32;
	char[N * N * 4] alb_px;
	char[N * N * 4] nrm_px;
	char[N * N * 4] flt_px;
	for (uint y = 0; y < N; y++)
	{
		for (uint x = 0; x < N; x++)
		{
			sz o = ((sz)y * (sz)N + (sz)x) * 4;
			alb_px[o + 0] = 200;
			alb_px[o + 1] = 180;
			alb_px[o + 2] = 170;
			alb_px[o + 3] = 255;

			// Tilted OpenGL tangent normal: +X tilt (`R=200 > 128`) and +Y tilt (`G=190 > 128`), outward Z (`B=235`).
			nrm_px[o + 0] = 200;
			nrm_px[o + 1] = 190;
			nrm_px[o + 2] = 235;
			nrm_px[o + 3] = 255;

			// Exact flat tangent normal `(128, 128, 255)`.
			flt_px[o + 0] = 128;
			flt_px[o + 1] = 128;
			flt_px[o + 2] = 255;
			flt_px[o + 3] = 255;
		}
	}
	kiln_decal_depth_test_helpers::write_rgba_png(alb_path, N, N, alb_px[..]);
	kiln_decal_depth_test_helpers::write_rgba_png(nrm_path, N, N, nrm_px[..]);
	kiln_decal_depth_test_helpers::write_rgba_png(flat_nrm_path, N, N, flt_px[..]);

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"material mir_norm {\n"
		"    pbr(color=\"#808080\", rough=0.6)\n"
		"      | decal_proj(\"/tmp/kiln_decal_depth_test_nm_alb.png\",\n"
		"          pos=(0.20, 0.0, 0.0), dir=(0, 0, 1), up=(0, 1, 0), size=(0.30, 0.50), depth=0.20, mirror_x=true,\n"
		"          normal_map=\"/tmp/kiln_decal_depth_test_nm_map.png\", normal_strength=1.0, normal_flip_y=false)\n"
		"}\n"
		"material mir_norm_dx {\n"
		"    pbr(color=\"#808080\", rough=0.6)\n"
		"      | decal_proj(\"/tmp/kiln_decal_depth_test_nm_alb.png\",\n"
		"          pos=(0.20, 0.0, 0.0), dir=(0, 0, 1), up=(0, 1, 0), size=(0.30, 0.50), depth=0.20, mirror_x=true,\n"
		"          normal_map=\"/tmp/kiln_decal_depth_test_nm_map.png\", normal_strength=1.0, normal_flip_y=true)\n"
		"}\n"
		"material angled_cheek {\n"
		"    pbr(color=\"#808080\", rough=0.6)\n"
		"      | decal_proj(\"/tmp/kiln_decal_depth_test_nm_alb.png\",\n"
		"          pos=(0.04, 1.50, 0.09), dir=(0.30, 0.0, 0.9539), up=(0, 1, 0), size=(0.06, 0.06), depth=0.08, mirror_x=true,\n"
		"          normal_map=\"/tmp/kiln_decal_depth_test_nm_map.png\", normal_strength=1.0)\n"
		"}\n"
		"material flat_curved {\n"
		"    pbr(color=\"#808080\", rough=0.6)\n"
		"      | decal_proj(\"/tmp/kiln_decal_depth_test_nm_alb.png\",\n"
		"          pos=(0.0, 1.50, 0.09), dir=(0, 0, 1), up=(0, 1, 0), size=(0.15, 0.15), depth=0.10,\n"
		"          normal_map=\"/tmp/kiln_decal_depth_test_nm_flat.png\", normal_strength=1.0)\n"
		"}\n"
		"material strong_norm {\n"
		"    pbr(color=\"#808080\", rough=0.6)\n"
		"      | decal_proj(\"/tmp/kiln_decal_depth_test_nm_alb.png\",\n"
		"          pos=(0.20, 0.0, 0.0), dir=(0, 0, 1), up=(0, 1, 0), size=(0.30, 0.50), depth=0.20, mirror_x=true,\n"
		"          normal_map=\"/tmp/kiln_decal_depth_test_nm_map.png\", normal_strength=2.0)\n"
		"}\n";

	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	TexProgram* p_mir = ev.tex_programs.get_ref(ev.scene.mat_map["mir_norm"]!!)!!;
	TexProgram* p_dx = ev.tex_programs.get_ref(ev.scene.mat_map["mir_norm_dx"]!!)!!;
	TexProgram* p_chk = ev.tex_programs.get_ref(ev.scene.mat_map["angled_cheek"]!!)!!;
	TexProgram* p_flt = ev.tex_programs.get_ref(ev.scene.mat_map["flat_curved"]!!)!!;
	TexProgram* p_str = ev.tex_programs.get_ref(ev.scene.mat_map["strong_norm"]!!)!!;

	test::eq(p_mir.uses_normal_map, true);
	test::eq(p_mir.uses_normal_strength, true);

	// 1. Direct evaluation of `mirror_x=true`: `-X` side flips `tangent_normal.x` while keeping `y` and `z`.
	EvalCtx p_pos = { .pos = {  0.20f, 0.0f, 0.0f }, .normal = { 0, 0, 1 } };
	EvalCtx p_neg = { .pos = { -0.20f, 0.0f, 0.0f }, .normal = { 0, 0, 1 } };
	PbrSample s_pos = p_mir.eval(&p_pos);
	PbrSample s_neg = p_mir.eval(&p_neg);
	test::eq(s_pos.has_tangent_normal, true);
	test::eq(s_neg.has_tangent_normal, true);
	test::gt(s_pos.tangent_normal.x, 0.35f);
	test::lt(s_neg.tangent_normal.x, -0.35f);
	test::eq_approx(s_neg.tangent_normal.x, (double)(-s_pos.tangent_normal.x), delta: 1e-4);
	test::eq_approx(s_neg.tangent_normal.y, s_pos.tangent_normal.y, delta: 1e-4);
	test::gt(s_pos.tangent_normal.y, 0.30f);

	// `normal_flip_y=true` negates tangent Y cleanly.
	PbrSample s_dx = p_dx.eval(&p_pos);
	test::eq_approx(s_dx.tangent_normal.y, (double)(-s_pos.tangent_normal.y), delta: 1e-4);

	// 2. Angled cheek decal (`dir=(0.30, 0, 0.9539)`): symmetric normals on `+X` and `-X` cheeks.
	EvalCtx chk_r = { .pos = {  0.04f, 1.50f, 0.09f }, .normal = {  0.30f, 0.0f, 0.9539f } };
	EvalCtx chk_l = { .pos = { -0.04f, 1.50f, 0.09f }, .normal = { -0.30f, 0.0f, 0.9539f } };
	PbrSample sc_r = p_chk.eval(&chk_r);
	PbrSample sc_l = p_chk.eval(&chk_l);
	test::gt(sc_r.tangent_normal.x, 0.35f);
	test::lt(sc_l.tangent_normal.x, -0.35f);
	test::eq_approx(sc_l.tangent_normal.x, (double)(-sc_r.tangent_normal.x), delta: 1e-3);
	test::eq_approx(sc_l.tangent_normal.y, sc_r.tangent_normal.y, delta: 1e-3);

	// 3. Flat `(128, 128, 255)` normal map on a curved surface leaves tangent normal completely flat `(0, 0, 1)`.
	EvalCtx c_curved = { .pos = { 0.03f, 1.52f, 0.09f }, .normal = { 0.35f, 0.25f, 0.9028f } };
	PbrSample s_fc = p_flt.eval(&c_curved);
	test::eq_approx(s_fc.tangent_normal.x, 0.0, delta: 0.02);
	test::eq_approx(s_fc.tangent_normal.y, 0.0, delta: 0.02);
	test::gt(s_fc.tangent_normal.z, 0.99f);

	// 4. Bake centered front quad and verify mirrored `normal_rgb` & reconstructed world normals on `+X` vs `-X`.
	const uint RES = 64;
	BakedMaps qmaps = kiln_decal_depth_test_helpers::make_centered_front_quad_maps(RES, mem);
	defer qmaps.free();
	BakedPbrTextures qb_1 = tex::synthesize_pbr(&qmaps, p_mir, { .threads = 2 }, mem);
	defer qb_1.free();
	BakedPbrTextures qb_2 = tex::synthesize_pbr(&qmaps, p_str, { .threads = 2 }, mem);
	defer qb_2.free();

	// On upright `qmaps`, x in [-0.5, 0.5]: `pos=(0.20, 0, 0)` with `size=(0.30, 0.50)` covers `[0.05, 0.35]` and `[-0.35, -0.05]`.
	// `x = 0.20` -> image col `~44`, `x = -0.20` -> image col `~19`, `y = 0.0` -> row `32`.
	sz idx_r = (sz)32 * (sz)RES + 45;
	sz idx_l = (sz)32 * (sz)RES + 19;
	sz idx_mid = (sz)32 * (sz)RES + 32; // x = 0, outside `[0.05, 0.35]`

	Vec3f wn_r = kiln_decal_depth_test_helpers::unpack_world_normal_at(&qmaps, &qb_1, idx_r);
	Vec3f wn_l = kiln_decal_depth_test_helpers::unpack_world_normal_at(&qmaps, &qb_1, idx_l);
	test::gt((int)qb_1.normal_rgb[idx_r * 3 + 0], 170);
	test::lt((int)qb_1.normal_rgb[idx_l * 3 + 0], 85);
	test::gt(wn_r.x, 0.35f);
	test::lt(wn_l.x, -0.35f);
	test::gt(wn_r.y, 0.25f);
	test::gt(wn_l.y, 0.25f);

	// Outside decal strip stays flat `(128, 128, 255)`.
	test::eq(qb_1.normal_rgb[idx_mid * 3 + 0], (char)128);
	test::eq(qb_1.normal_rgb[idx_mid * 3 + 1], (char)128);
	test::eq(qb_1.normal_rgb[idx_mid * 3 + 2], (char)255);

	// `normal_strength=2.0` increases tangent X tilt relative to `normal_strength=1.0`.
	Vec3f wn_r2 = kiln_decal_depth_test_helpers::unpack_world_normal_at(&qmaps, &qb_2, idx_r);
	test::gt(wn_r2.x, wn_r.x + 0.15f);
}

fn void test_decal_image_caching_relocation_clone_and_errors_zero_leaks()
{
	String shared_png = "/tmp/kiln_decal_depth_test_shared.png";
	String nrm_png = "/tmp/kiln_decal_depth_test_reloc_nrm.png";
	defer (void)file::delete(shared_png);
	defer (void)file::delete(nrm_png);

	char[4 * 4 * 4] px;
	char[4 * 4 * 4] npx;
	for (sz i = 0; i < 16; i++)
	{
		px[i * 4 + 0] = 210;
		px[i * 4 + 1] = 160;
		px[i * 4 + 2] = 120;
		px[i * 4 + 3] = 255;
		npx[i * 4 + 0] = 190;
		npx[i * 4 + 1] = 128;
		npx[i * 4 + 2] = 240;
		npx[i * 4 + 3] = 255;
	}
	kiln_decal_depth_test_helpers::write_rgba_png(shared_png, 4, 4, px[..]);
	kiln_decal_depth_test_helpers::write_rgba_png(nrm_png, 4, 4, npx[..]);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"material face_part {\n"
			"    pbr(color=\"#808080\", rough=0.7)\n"
			"      | decal_proj(\"/tmp/kiln_decal_depth_test_shared.png\",\n"
			"          pos=(0, 1.0, 0.5), dir=(0, 0, 1), size=(0.3, 0.3), depth=0.1,\n"
			"          border_fade=0.1, normal_falloff=0.25,\n"
			"          relief_map=\"/tmp/kiln_decal_depth_test_shared.png\", height_strength=0.2, mid=0.5, cavity_strength=0.5,\n"
			"          normal_map=\"/tmp/kiln_decal_depth_test_reloc_nrm.png\")\n"
			"}\n"
			"material empty_opt {\n"
			"    pbr(color=\"#808080\", rough=0.7)\n"
			"      | decal_proj(\"/tmp/kiln_decal_depth_test_shared.png\", pos=(0, 1.0, 0.5), size=(0.3, 0.3), height_map=\"\", normal_map=\"\")\n"
			"}\n"
			"material blended {\n"
			"    mat_blend(face_part, pbr(color=\"#ffffff\", rough=0.9), mask=0.0)\n"
			"}\n";

		lang::EvalResult res = ev.eval(script);
		defer res.free();
		assert(res.ok, "%s", res.error);

		TexProgram* p_face = ev.tex_programs.get_ref(ev.scene.mat_map["face_part"]!!)!!;
		TexProgram* p_empty = ev.tex_programs.get_ref(ev.scene.mat_map["empty_opt"]!!)!!;
		TexProgram* p_blend = ev.tex_programs.get_ref(ev.scene.mat_map["blended"]!!)!!;

		// `shared.png` used as both source and relief_map is cached once + `nrm.png` => 2 images total.
		test::eq(p_face.images.len(), (sz)2);
		test::eq(p_empty.uses_normal_map, false);
		test::eq(p_blend.uses_normal_map, true);

		TexProgram cloned = p_blend.clone(&tracker);
		defer cloned.free();

		EvalCtx probe = { .pos = { 0.0f, 1.0f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f };
		PbrSample s0 = p_face.eval(&probe);
		PbrSample s1 = p_blend.eval(&probe);
		PbrSample s2 = cloned.eval(&probe);
		test::eq_approx(s0.height, s1.height, delta: 1e-6);
		test::eq_approx(s0.height, s2.height, delta: 1e-6);
		test::eq_approx(s0.tangent_normal.x, s1.tangent_normal.x, delta: 1e-6);
		test::eq_approx(s0.tangent_normal.x, s2.tangent_normal.x, delta: 1e-6);
	}

	// Sandbox and error handling for invalid companion map paths or expression-mode misuse.
	DString err;
	err.init(mem);
	defer err.free();
	String[4] bad_cases = {
		"material b1 { pbr(\"#888\") | decal_proj(1.0, height_map=\"../escape.png\") }",
		"material b2 { pbr(\"#888\") | decal_proj(1.0, normal_map=\"missing_norm.png\") }",
		"material b3 { pbr(\"#888\") | decal_proj(1.0, height_map=123) }",
		"material b4 { m = decal_proj(1.0, height_map=\"x.png\"); pbr(\"#888\", height=m) }",
	};
	foreach (bsrc : bad_cases)
	{
		lang::Program bast = lang::parse_program(bsrc, mem, &err)!!;
		defer bast.free();
		TexProgram? bres = tex::compile_tex_program(
			&bast, kiln_decal_depth_test_helpers::first_material_expr(&bast), {}, mem, &err, "/tmp", "/tmp");
		test::@error(bres, tex::TEX_COMPILE_ERROR);
		test::gt(err.len(), (sz)0);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
