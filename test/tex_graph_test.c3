module kiln_tex_graph_test_helpers;

import std::math;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;

fn lang::ExprId first_material_expr(lang::Program* prog)
{
	assert(prog.top_stmts.len() > 0, "Expected at least one top-level statement");
	lang::Stmt* s = prog.stmt(prog.top_stmts[0]);
	if (s.kind == MATERIAL) return s.material.value;
	if (s.kind == EXPR) return s.expr.value;
	unreachable("Expected material or expression statement");
}

fn bool pbr_in_range(PbrSample s)
{
	if (!math::is_finite(s.height)) return false;
	if (s.albedo.x < 0.0f || s.albedo.x > 1.0f) return false;
	if (s.albedo.y < 0.0f || s.albedo.y > 1.0f) return false;
	if (s.albedo.z < 0.0f || s.albedo.z > 1.0f) return false;
	if (s.alpha < 0.0f || s.alpha > 1.0f) return false;
	if (s.roughness < 0.02f || s.roughness > 1.0f) return false;
	if (s.metallic < 0.0f || s.metallic > 1.0f) return false;
	if (s.ao < 0.0f || s.ao > 1.0f) return false;
	if (s.emissive.x < 0.0f || s.emissive.x > 1.0f) return false;
	if (s.emissive.y < 0.0f || s.emissive.y > 1.0f) return false;
	if (s.emissive.z < 0.0f || s.emissive.z > 1.0f) return false;
	if (s.emissive_strength < 0.0f) return false;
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

fn float average_valid_albedo_r(BakedPbrTextures* t)
{
	sz count = (sz)t.width * (sz)t.height;
	double sum = 0.0;
	sz n = 0;
	for (sz i = 0; i < count; i++)
	{
		if (t.albedo_rgba[i * 4 + 3] == 0) continue;
		sum += (double)t.albedo_rgba[i * 4 + 0] / 255.0;
		n++;
	}
	return n > 0 ? (float)(sum / (double)n) : 0.0f;
}

// Build a real baked front-facing +Z quad in [0,1]x[0,1] at z=0 with MikkTSpace tangents.
fn BakedMaps make_front_quad_maps(uint res, bool mirrored_uv, Allocator allocator)
{
	PolyMesh quad;
	quad.init(allocator);
	defer quad.free();
	quad.add_vert({ 0.0, 0.0, 0.0 });
	quad.add_vert({ 1.0, 0.0, 0.0 });
	quad.add_vert({ 1.0, 1.0, 0.0 });
	quad.add_vert({ 0.0, 1.0, 0.0 });
	quad.add_face({ 0, 1, 2, 3 });
	if (!mirrored_uv)
	{
		quad.uvs.push({ 0.0f, 1.0f });
		quad.uvs.push({ 1.0f, 1.0f });
		quad.uvs.push({ 1.0f, 0.0f });
		quad.uvs.push({ 0.0f, 0.0f });
	}
	else
	{
		quad.uvs.push({ 1.0f, 1.0f });
		quad.uvs.push({ 0.0f, 1.0f });
		quad.uvs.push({ 0.0f, 0.0f });
		quad.uvs.push({ 1.0f, 0.0f });
	}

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

// Compute mean absolute per-channel difference across wrapped X border (0 <-> w-1) vs interior X steps.
fn void measure_seam_x(char[] buf, uint w, uint h, sz stride, sz chans, double* out_border, double* out_interior)
{
	double border_sum = 0.0;
	sz border_n = 0;
	double inner_sum = 0.0;
	sz inner_n = 0;
	for (uint y = 0; y < h; y++)
	{
		sz row = (sz)y * (sz)w;
		sz i0 = (row + 0) * stride;
		sz i1 = (row + (sz)(w - 1)) * stride;
		for (sz c = 0; c < chans; c++)
		{
			border_sum += (double)math::abs((int)buf[i0 + c] - (int)buf[i1 + c]);
			border_n++;
		}
		for (uint x = 1; x < w; x++)
		{
			sz a = (row + (sz)(x - 1)) * stride;
			sz b = (row + (sz)x) * stride;
			for (sz c = 0; c < chans; c++)
			{
				inner_sum += (double)math::abs((int)buf[a + c] - (int)buf[b + c]);
				inner_n++;
			}
		}
	}
	*out_border = border_n > 0 ? border_sum / (double)border_n : 0.0;
	*out_interior = inner_n > 0 ? inner_sum / (double)inner_n : 0.0;
}

// Compute mean absolute per-channel difference across wrapped Y border (0 <-> h-1) vs interior Y steps.
fn void measure_seam_y(char[] buf, uint w, uint h, sz stride, sz chans, double* out_border, double* out_interior)
{
	double border_sum = 0.0;
	sz border_n = 0;
	double inner_sum = 0.0;
	sz inner_n = 0;
	sz r_top = 0;
	sz r_bot = (sz)(h - 1) * (sz)w;
	for (uint x = 0; x < w; x++)
	{
		sz i0 = (r_top + (sz)x) * stride;
		sz i1 = (r_bot + (sz)x) * stride;
		for (sz c = 0; c < chans; c++)
		{
			border_sum += (double)math::abs((int)buf[i0 + c] - (int)buf[i1 + c]);
			border_n++;
		}
	}
	for (uint y = 1; y < h; y++)
	{
		sz ra = (sz)(y - 1) * (sz)w;
		sz rb = (sz)y * (sz)w;
		for (uint x = 0; x < w; x++)
		{
			sz a = (ra + (sz)x) * stride;
			sz b = (rb + (sz)x) * stride;
			for (sz c = 0; c < chans; c++)
			{
				inner_sum += (double)math::abs((int)buf[a + c] - (int)buf[b + c]);
				inner_n++;
			}
		}
	}
	*out_border = border_n > 0 ? border_sum / (double)border_n : 0.0;
	*out_interior = inner_n > 0 ? inner_sum / (double)inner_n : 0.0;
}

fn String extract_glb_json_chunk(char[] glb_bytes)
{
	if (glb_bytes.len < 20) return "";
	uint json_len = (uint)glb_bytes[12]
		| ((uint)glb_bytes[13] << 8)
		| ((uint)glb_bytes[14] << 16)
		| ((uint)glb_bytes[15] << 24);
	if (20 + (sz)json_len > glb_bytes.len) return "";
	return (String)glb_bytes[20 : json_len];
}

// Measure maximum channel error across all pixels under a half-tile toroidal shift (u+0.5, v+0.5).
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

module kiln_tex_graph_test @test;

import std::collections::object;
import std::encoding::json;
import std::io::file;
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
import kiln_tex_graph_test_helpers;

fn void test_block_materials_registers_constants_and_evaluator_integration()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"base_tint = \"#cc6633\"\n"
		"rough_bias = 0.15\n"
		"material block_a {\n"
		"    scale_k = 6.0\n"
		"    c_dark = \"#202020\"\n"
		"    n = fbm(scale_k, 3)\n"
		"    n = n | levels(in_low=0.1, in_high=0.9)\n"
		"    col = base_tint | tint(c_dark, amount=n * 0.5)\n"
		"    pbr(color=col, rough=clamp(n * 0.6 + rough_bias, 0.05, 0.95), height=n)\n"
		"}\n"
		"material block_out {\n"
		"    h = clamp(by, 0, 1)\n"
		"    out = pbr(color=rgb(h, 0.5, 1.0 - h), rough=0.4, height=h)\n"
		"}\n"
		"cube = box(1) | mat({ h = clamp(by, 0, 1); pbr(color=rgb(0.2, h, 0.8), rough=0.35) })\n";

	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	mesh::MatId id_a = ev.scene.mat_map["block_a"]!!;
	mesh::MatId id_out = ev.scene.mat_map["block_out"]!!;
	TexProgram* pa = ev.tex_programs.get_ref(id_a)!!;
	TexProgram* po = ev.tex_programs.get_ref(id_out)!!;
	test::eq(pa.is_procedural, true);
	test::gt(pa.setup_ops.len(), (sz)0);
	test::eq(pa.uses_thickness, false);

	EvalCtx ctx = { .pos = { 0.25f, 0.60f, 0.35f }, .bbox = { 0.5f, 0.75f, 0.5f }, .normal = { 0, 1, 0 }, .ao = 1.0f };
	PbrSample sa = pa.eval(&ctx);
	assert(kiln_tex_graph_test_helpers::pbr_in_range(sa), "block_a sample invalid");
	test::gt(sa.albedo.x, sa.albedo.z);

	PbrSample so = po.eval(&ctx);
	test::eq_approx(so.albedo.x, 0.75, delta: 1e-4);
	test::eq_approx(so.albedo.y, 0.50, delta: 1e-4);
	test::eq_approx(so.albedo.z, 0.25, delta: 1e-4);
	test::eq_approx(so.height, 0.75, delta: 1e-4);

	// Inline block `mat({ ... })` compiled into a procedural material assigned to `cube`.
	mesh::ScenePart* cube = ev.scene.find_part("cube")!!;
	mesh::MatId cube_mid = cube.mesh.faces[0].material;
	TexProgram* pcube = ev.tex_programs.get_ref(cube_mid)!!;
	PbrSample sc = pcube.eval(&ctx);
	test::eq_approx(sc.albedo.x, 0.20, delta: 1e-4);
	test::eq_approx(sc.albedo.y, 0.75, delta: 1e-4);
	test::eq_approx(sc.albedo.z, 0.80, delta: 1e-4);

	// Invalid block material reports crisp Tex-Compiler diagnostic.
	lang::EvalResult bad = ev.eval("material broken { h = fbm(4); pbr(color=missing_color_var) }\n");
	defer bad.free();
	test::eq(bad.ok, false);
	assert(bad.error.contains("missing_color_var"), "Expected crisp tex compiler diagnostic");
}

fn void test_def_macro_expansion_piped_nested_hygiene_and_recursion_error()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"def remap_mask(v, level=0.5, contrast=0.8) {\n"
		"    v | hist_scan(pos=level, contrast=contrast)\n"
		"}\n"
		"def mask_edge_wear(curv=curvature, grunge=ridged(14, 3), level=0.5) {\n"
		"    raw = clamp(curv * 1.4, 0, 1) * (0.4 + 0.6 * grunge)\n"
		"    raw | remap_mask(level=level, contrast=0.75)\n"
		"}\n"
		"# Lexical hygiene: x inside this macro must refer to shader world X, never caller local x.\n"
		"def world_x_val(gain=1.0) = clamp(x * gain, 0, 1)\n"
		"# Material macro reading piped base twice must not alias registers.\n"
		"def dual_coat(base, tint_col=\"#22aa44\", amt=0.5) {\n"
		"    coat_a = base | layer(color=tint_col, rough=0.9, mask=1.0)\n"
		"    base | mat_blend(coat_a, mask=amt)\n"
		"}\n"
		"material m_macros {\n"
		"    x = 0.99\n"
		"    wx = world_x_val(gain=1.0)\n"
		"    wear_m = mask_edge_wear(curv=curvature, grunge=1.0, level=0.6)\n"
		"    base = pbr(color=rgb(0.2, 0.2, 0.2), rough=0.3, height=wx)\n"
		"    base | dual_coat(tint_col=\"#22cc44\", amt=0.5) | layer(color=\"#ffffff\", rough=0.1, mask=wear_m)\n"
		"}\n";

	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	mesh::MatId mid = ev.scene.mat_map["m_macros"]!!;
	TexProgram* prog = ev.tex_programs.get_ref(mid)!!;

	// Check lexical hygiene (`x = 0.15` in ctx, NOT caller's `x = 0.99`).
	EvalCtx c_clean = { .pos = { 0.15f, 0.5f, 0.2f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .curvature = 0.0f };
	EvalCtx c_edge  = { .pos = { 0.15f, 0.5f, 0.2f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .curvature = 0.9f };
	PbrSample s_clean = prog.eval(&c_clean);
	PbrSample s_edge = prog.eval(&c_edge);

	test::eq_approx(s_clean.height, 0.15, delta: 1e-4);
	// dual_coat blended 50% of #22cc44 (g ~= 0.8) onto 0.2 -> g ~= 0.5, r ~= 0.167.
	test::gt(s_clean.albedo.y, s_clean.albedo.x + 0.25f);
	test::eq_approx(s_clean.roughness, 0.60, delta: 0.02);
	// High curvature triggers nested `mask_edge_wear` -> white smooth layer.
	test::gt(s_edge.albedo.x, 0.85f);
	test::lt(s_edge.roughness, 0.20f);

	// Self-recursive macro must fail cleanly with recursion depth error.
	lang::EvalResult rec = ev.eval(
		"def bad_rec(v) = bad_rec(v)\n"
		"material bad_m = pbr(color=\"#888\", rough=bad_rec(0.5))\n");
	defer rec.free();
	test::eq(rec.ok, false);
	assert(rec.error.contains("recursion") || rec.error.contains("depth"), "Expected macro recursion diagnostic");
}

fn void test_material_reuse_merging_and_register_isolation()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"material flat_red = color(\"#cc2222\") | roughness(0.25)\n"
		"material proc_a {\n"
		"    pat = tile_grid(scale=4, gap=0.05)\n"
		"    c = pat.height | gradient([(0.0, \"#101010\"), (1.0, \"#2040a0\")])\n"
		"    pbr(color=c, rough=0.4, metal=clamp(thickness, 0, 1), height=pat.height)\n"
		"}\n"
		"material merged {\n"
		"    # Local sub-materials derived from same base must not alias each other.\n"
		"    base = pbr(color=\"#808080\", rough=0.5)\n"
		"    red_branch = base | layer(color=\"#ff0000\", mask=1.0)\n"
		"    blue_branch = base | layer(color=\"#0000ff\", mask=1.0)\n"
		"    purple = red_branch | mat_blend(blue_branch, mask=0.5)\n"
		"    # Merge external procedural proc_a (with thickness and pattern) and flat flat_red.\n"
		"    part1 = proc_a | mat_blend(flat_red, mask=step(0.5, bx))\n"
		"    part1 | mat_blend(purple, mask=step(0.5, bz))\n"
		"}\n";

	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	mesh::MatId id_merged = ev.scene.mat_map["merged"]!!;
	TexProgram* prog = ev.tex_programs.get_ref(id_merged)!!;
	// Merging `proc_a` must propagate `uses_thickness`.
	test::eq(prog.uses_thickness, true);

	// Region 1: bx=0.1, bz=0.1 -> `proc_a` (blueish, metallic = thickness = 0.72).
	EvalCtx c1 = { .pos = { 0.37f, 0.37f, 0.0f }, .bbox = { 0.1f, 0.5f, 0.1f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .thickness = 0.72f };
	PbrSample s1 = prog.eval(&c1);
	test::eq_approx(s1.metallic, 0.72, delta: 1e-3);
	test::gt(s1.albedo.z, s1.albedo.x);

	// Region 2: bx=0.9, bz=0.1 -> `flat_red` (red, rough=0.25, metal=0).
	EvalCtx c2 = { .pos = { 0.37f, 0.37f, 0.0f }, .bbox = { 0.9f, 0.5f, 0.1f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .thickness = 0.72f };
	PbrSample s2 = prog.eval(&c2);
	test::gt(s2.albedo.x, 0.75f);
	test::lt(s2.albedo.z, 0.20f);
	test::eq_approx(s2.roughness, 0.25, delta: 1e-3);

	// Region 3: bz=0.9 -> `purple` (50/50 blend of red and blue: r ~= 0.5, g ~= 0.0, b ~= 0.5).
	EvalCtx c3 = { .pos = { 0.37f, 0.37f, 0.0f }, .bbox = { 0.1f, 0.5f, 0.9f }, .normal = { 0, 0, 1 }, .ao = 1.0f };
	PbrSample s3 = prog.eval(&c3);
	test::eq_approx(s3.albedo.x, 0.50, delta: 1e-3);
	test::eq_approx(s3.albedo.y, 0.00, delta: 1e-3);
	test::eq_approx(s3.albedo.z, 0.50, delta: 1e-3);
}

fn void test_atomic_value_color_filters_blend_modes_and_noise_seeds()
{
	DString err;
	err.init(mem);
	defer err.free();

	// 1. Gradient (unsorted stops), HSL, tint, rgba, color field unpack (.r/.g/.b/.a/.luma),
	//    levels, hist_scan, hist_range, curve (unsorted stops), invert.
	{
		String src =
			"material m {\n"
			"    t = bx\n"
			"    g_col = t | gradient([(1.0, \"#ffffff\"), (0.0, \"#000000\"), (0.5, \"#ff0000\")])\n"
			"    shifted = g_col | hsl(hue=1.0 / 3.0, sat=0.0, light=0.0)\n"
			"    tinted = shifted | tint(\"#0000ff\", amount=0.5)\n"
			"    c_alpha = rgba(tinted.r, tinted.g, tinted.b, 0.65)\n"
			"    lvl = t | levels(in_low=0.2, in_high=0.8, gamma=1.0, out_low=0.1, out_high=0.9)\n"
			"    hs = t | hist_scan(pos=0.5, contrast=1.0)\n"
			"    hr = t | hist_range(pos=0.6, range=0.4)\n"
			"    crv = t | curve([(1.0, 1.0), (0.0, 0.0), (0.5, 0.75)])\n"
			"    inv = t | invert()\n"
			"    pbr(color=c_alpha, rough=clamp(lvl, 0.05, 0.95), metal=hs, ao=hr, height=crv + inv * 0.01)\n"
			"}\n";
		lang::Program ast = lang::parse_program(src, mem, &err)!!;
		defer ast.free();
		TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
		defer prog.free();

		EvalCtx c_mid = { .bbox = { 0.5f, 0.5f, 0.5f }, .normal = { 0, 1, 0 } };
		PbrSample sm = prog.eval(&c_mid);
		// At t=0.5: gradient=#ff0000 -> hue +1/3 => #00ff00 -> tint 50% #0000ff => (0, 0.5, 0.5), alpha=0.65.
		test::eq_approx(sm.albedo.x, 0.0, delta: 1e-3);
		test::eq_approx(sm.albedo.y, 0.5, delta: 1e-3);
		test::eq_approx(sm.albedo.z, 0.5, delta: 1e-3);
		test::eq_approx(sm.alpha, 0.65, delta: 1e-3);
		test::eq_approx(sm.roughness, 0.5, delta: 1e-3);
		test::eq_approx(sm.ao, 0.6, delta: 1e-3);
		// curve(0.5)=0.75 + invert(0.5)*0.01 = 0.755
		test::eq_approx(sm.height, 0.755, delta: 1e-3);

		EvalCtx c_hi = { .bbox = { 0.9f, 0.5f, 0.5f }, .normal = { 0, 1, 0 } };
		EvalCtx c_lo = { .bbox = { 0.1f, 0.5f, 0.5f }, .normal = { 0, 1, 0 } };
		test::eq_approx(prog.eval(&c_hi).metallic, 1.0, delta: 1e-4);
		test::eq_approx(prog.eval(&c_lo).metallic, 0.0, delta: 1e-4);
	}

	// 2. All 9 blend modes on BOTH scalar and color with opacity.
	{
		String[9] mode_names = { "normal", "mul", "screen", "overlay", "soft_light", "add", "sub", "min", "max" };
		TexBlendMode[9] mode_enums = { NORMAL, MULTIPLY, SCREEN, OVERLAY, SOFT_LIGHT, ADD, SUBTRACT, MIN, MAX };

		float a = 0.4f;
		float b = 0.7f;
		float op = 0.6f;
		EvalCtx ctx = { .bbox = { a, b, op }, .normal = { 0, 1, 0 } };

		for (sz i = 0; i < 9; i++)
		{
			String src = string::tformat(
				"material bm {\n"
				"    s = bx | blend(\"%s\", by, opacity=bz)\n"
				"    c = rgb(bx, bx, bx) | blend(\"%s\", rgb(by, by, by), opacity=bz)\n"
				"    pbr(color=c, height=s)\n"
				"}\n", mode_names[i], mode_names[i]);
			lang::Program ast = lang::parse_program(src, mem, &err)!!;
			defer ast.free();
			TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
			defer prog.free();

			float expected = kmath::lerp_f(a, tex::blend_scalar(mode_enums[i], a, b), op);
			PbrSample samp = prog.eval(&ctx);
			test::eq_approx(samp.height, expected, delta: 1e-4);
			test::eq_approx(samp.albedo.x, expected, delta: 1e-4);
			test::eq_approx(samp.albedo.y, expected, delta: 1e-4);
			test::eq_approx(samp.albedo.z, expected, delta: 1e-4);
		}
	}

	// 3. `seed=` keyword changes output across noises.
	{
		String src =
			"material seeds {\n"
			"    d1 = abs(perlin(5, seed=0) - perlin(5, seed=42))\n"
			"    d2 = abs(fbm(6, 3, seed=1) - fbm(6, 3, seed=99))\n"
			"    d3 = abs(ridged(6, 3, seed=2) - ridged(6, 3, seed=77))\n"
			"    d4 = abs(worley(5, seed=3) - worley(5, seed=55))\n"
			"    pbr(color=\"#888\", height=d1 + d2 + d3 + d4)\n"
			"}\n";
		lang::Program ast = lang::parse_program(src, mem, &err)!!;
		defer ast.free();
		TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
		defer prog.free();

		EvalCtx ctx = { .pos = { 0.37f, 0.51f, 0.29f }, .normal = { 0, 1, 0 } };
		test::gt(prog.eval(&ctx).height, 0.05f);
	}
}

fn void test_height_blending_in_layer_and_mat_blend()
{
	DString err;
	err.init(mem);
	defer err.free();

	// 1. `layer(..., blend="height")`: low base pockets get top color, high base ridges retain base color.
	{
		String src =
			"material hb_layer {\n"
			"    pbr(color=\"#1020cc\", rough=0.3, height=bx)\n"
			"      | layer(color=\"#cc2010\", rough=0.9, height=0.5, mask=0.5, blend=\"height\", height_contrast=0.85)\n"
			"}\n";
		lang::Program ast = lang::parse_program(src, mem, &err)!!;
		defer ast.free();
		TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
		defer prog.free();

		EvalCtx low_pocket = { .bbox = { 0.10f, 0.5f, 0.5f }, .normal = { 0, 1, 0 } };
		EvalCtx high_ridge = { .bbox = { 0.90f, 0.5f, 0.5f }, .normal = { 0, 1, 0 } };
		PbrSample s_low = prog.eval(&low_pocket);
		PbrSample s_high = prog.eval(&high_ridge);

		// Low pocket (base h=0.1 < top h=0.5) receives red rough overlay.
		test::gt(s_low.albedo.x, 0.70f);
		test::lt(s_low.albedo.z, 0.20f);
		test::gt(s_low.roughness, 0.80f);

		// High ridge (base h=0.9 > top h=0.5) retains blue smooth base.
		test::gt(s_high.albedo.z, 0.70f);
		test::lt(s_high.albedo.x, 0.20f);
		test::lt(s_high.roughness, 0.40f);
	}

	// 2. `mat_blend(..., blend="height", color_blend="normal")` + `layer(color_blend="screen", opacity=0.5)`.
	{
		String src =
			"material hb_mat {\n"
			"    stone = pbr(color=\"#203090\", rough=0.4, height=bx)\n"
			"    moss  = pbr(color=\"#208020\", rough=0.95, height=0.5)\n"
			"    stone\n"
			"      | mat_blend(moss, mask=0.5, blend=\"height\", height_contrast=0.85)\n"
			"      | layer(color=\"#ffffff\", opacity=0.5, color_blend=\"screen\", mask=by)\n"
			"}\n";
		lang::Program ast = lang::parse_program(src, mem, &err)!!;
		defer ast.free();
		TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
		defer prog.free();

		EvalCtx low_p = { .bbox = { 0.1f, 0.0f, 0.5f }, .normal = { 0, 1, 0 } };
		EvalCtx high_p = { .bbox = { 0.9f, 0.0f, 0.5f }, .normal = { 0, 1, 0 } };
		EvalCtx screened = { .bbox = { 0.9f, 1.0f, 0.5f }, .normal = { 0, 1, 0 } };

		PbrSample sl = prog.eval(&low_p);
		PbrSample sh = prog.eval(&high_p);
		PbrSample ss = prog.eval(&screened);

		test::gt(sl.albedo.y, sl.albedo.z + 0.25f);
		test::gt(sh.albedo.z, sh.albedo.y + 0.25f);
		// Screen with white at opacity=0.5 lifts luminance significantly.
		test::gt(ss.albedo.x, sh.albedo.x + 0.30f);
	}
}

fn void test_all_four_multi_output_patterns_and_inline_field_access()
{
	DString err;
	err.init(mem);
	defer err.free();

	String src =
		"material pats {\n"
		"    tg = tile_grid(scale=4.0, ratio=2.0, stagger=0.5, gap=0.05, bevel=0.08, vary=0.25, seed=7)\n"
		"    vo = voronoi(scale=4.0, jitter=0.9, gap=0.06, bevel=0.10, seed=11)\n"
		"    pl = planks(scale=3.0, ratio=5.0, stagger=0.35, gap=0.03, bevel=0.06, vary=0.30, grain=1.0, seed=13)\n"
		"    cr = cracks(scale=3.0, width=0.06, depth=0.80, warp=0.45, oct=3, seed=17)\n"
		"    inline_h = tile_grid(scale=4.0, ratio=2.0, stagger=0.5, gap=0.05, bevel=0.08, vary=0.25, seed=7).height\n"
		"    pbr(\n"
		"        color=rgb(tg.cell_id, vo.edge_dist, pl.mask),\n"
		"        rough=clamp(0.5 + tg.tilt * 0.3, 0.05, 0.95),\n"
		"        metal=cr.mask,\n"
		"        ao=vo.height,\n"
		"        height=inline_h - tg.height + pl.height * 0.5 + cr.height * 0.5\n"
		"    )\n"
		"}\n";

	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();
	TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
	defer prog.free();

	EvalCtx ctx = { .pos = { 0.37f, 0.29f, 0.61f }, .normal = { 0, 0, 1 }, .ao = 1.0f };
	PbrSample s = prog.eval(&ctx);
	assert(kiln_tex_graph_test_helpers::pbr_in_range(s), "Pattern sample out of range");

	PatternSample ref_tg = tex::tile_grid3(ctx.pos, ctx.normal, 4.0f, 2.0f, 0.5f, 0.05f, 0.08f, 0.25f, 7u);
	PatternSample ref_vo = tex::voronoi3(ctx.pos, 4.0f, 0.9f, 0.06f, 0.10f, 11u);
	PatternSample ref_pl = tex::planks3(ctx.pos, ctx.normal, 3.0f, 5.0f, 0.35f, 0.03f, 0.06f, 0.30f, 1.0f, 13u);
	PatternSample ref_cr = tex::cracks3(ctx.pos, 3.0f, 0.06f, 0.80f, 0.45f, 3, 17u);

	test::eq_approx(s.albedo.x, ref_tg.cell_id, delta: 1e-5);
	test::eq_approx(s.albedo.y, ref_vo.edge_dist, delta: 1e-5);
	test::eq_approx(s.albedo.z, ref_pl.mask, delta: 1e-5);
	test::eq_approx(s.metallic, ref_cr.mask, delta: 1e-5);
	test::eq_approx(s.ao, ref_vo.height, delta: 1e-5);
	// inline_h == tg.height so difference cancels cleanly, leaving 0.5*(pl.height + cr.height).
	test::eq_approx((double)s.height, (double)(0.5f * ref_pl.height + 0.5f * ref_cr.height), delta: 1e-5);
}

fn void test_3d_warps_dir_warp_and_slope_blur_reemit_local_bindings()
{
	DString err;
	err.init(mem);
	defer err.free();

	// 1. Critical warp_depth > 0 re-emission test:
	//    `blocks = tile_grid(scale=4)` and `slope_f = fbm(18, 4)` are local bindings;
	//    `slope_blur` MUST re-emit both at shifted `pos_stack` coordinates so min/max/avg genuinely differ!
	{
		String src =
			"material chipped {\n"
			"    blocks = tile_grid(scale=4.0, ratio=2.0, stagger=0.5, gap=0.06, bevel=0.10, seed=7)\n"
			"    slope_f = fbm(18, 4)\n"
			"    base_h = blocks.height\n"
			"    h_min = base_h | slope_blur(slope_f, intensity=0.08, samples=4, mode=\"min\")\n"
			"    h_max = base_h | slope_blur(slope_f, intensity=0.08, samples=4, mode=\"max\")\n"
			"    h_avg = base_h | slope_blur(slope_f, intensity=0.08, samples=4, mode=\"avg\")\n"
			"    pbr(color=rgb(base_h, h_min, h_max), rough=clamp(h_avg, 0.05, 0.95), height=h_min)\n"
			"}\n";
		lang::Program ast = lang::parse_program(src, mem, &err)!!;
		defer ast.free();
		TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
		defer prog.free();

		int min_diff_count = 0;
		int max_diff_count = 0;
		for (int iy = 0; iy < 12; iy++)
		{
			for (int ix = 0; ix < 12; ix++)
			{
				EvalCtx c = {
					.pos = { (float)ix * 0.041f + 0.01f, (float)iy * 0.041f + 0.01f, 0.15f },
					.normal = { 0, 0, 1 },
					.ao = 1.0f,
				};
				PbrSample s = prog.eval(&c);
				float base_h = s.albedo.x;
				float h_min = s.albedo.y;
				float h_max = s.albedo.z;
				// Base sample k=0 is included, so h_min <= base_h <= h_max always holds!
				test::le(h_min, base_h + 1e-5f);
				test::ge(h_max, base_h - 1e-5f);
				if (base_h - h_min > 0.02f) min_diff_count++;
				if (h_max - base_h > 0.02f) max_diff_count++;
			}
		}
		test::gt(min_diff_count, 5);
		test::gt(max_diff_count, 5);
	}

	// 2. Scalar warp (1-field & 3-field), dir_warp, and color slope_blur.
	{
		String src =
			"material warps {\n"
			"    stripe_x = fract(x * 4.0)\n"
			"    w1 = stripe_x | warp(fbm(8, 3), intensity=0.06)\n"
			"    w3 = stripe_x | warp(0.125, 0.0, 0.0, intensity=1.0)\n"
			"    dw = fract(y * 2.0) | dir_warp(1.0, dir=(0, -1, 0), intensity=0.25)\n"
			"    c_base = fract(x * 4.0) | gradient([(0, \"#000000\"), (1, \"#ffffff\")])\n"
			"    c_blur = c_base | slope_blur(fbm(10, 3), intensity=0.06, samples=3, mode=\"avg\")\n"
			"    pbr(color=c_blur, rough=clamp(w1, 0.05, 0.95), metal=w3, height=dw)\n"
			"}\n";
		lang::Program ast = lang::parse_program(src, mem, &err)!!;
		defer ast.free();
		TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
		defer prog.free();

		// At x=0.10, y=0.60:
		// w3 shifts x by +0.125 -> 0.225 * 4 = 0.90!
		// dw shifts y by -0.25 -> 0.35 * 2 = 0.70!
		EvalCtx c = { .pos = { 0.10f, 0.60f, 0.20f }, .normal = { 0, 0, 1 }, .ao = 1.0f };
		PbrSample s = prog.eval(&c);
		test::eq_approx(s.metallic, 0.90, delta: 1e-4);
		test::eq_approx(s.height, 0.70, delta: 1e-4);
		assert(kiln_tex_graph_test_helpers::pbr_in_range(s), "Warped color sample invalid");
	}
}

fn void test_image_gray_image_color_and_sandbox_rejection()
{
	String png_path = "/tmp/kiln_tex_graph_img_test.png";
	defer (void)file::delete(png_path);

	// 4x4 RGBA image: left half red (240, 20, 10, 255), right half blue semi-transparent (10, 40, 230, 128).
	char[4 * 4 * 4] px;
	for (uint y = 0; y < 4; y++)
	{
		for (uint x = 0; x < 4; x++)
		{
			sz o = ((sz)y * 4 + (sz)x) * 4;
			if (x < 2)
			{
				px[o + 0] = 240; px[o + 1] = 20; px[o + 2] = 10; px[o + 3] = 255;
			}
			else
			{
				px[o + 0] = 10; px[o + 1] = 40; px[o + 2] = 230; px[o + 3] = 128;
			}
		}
	}
	image::Image img = { .width = 4, .height = 4, .bit_depth = 8, .format = RGBA, .pixels = px[..] };
	image::png::save_file(&img, png_path)!!;

	DString err;
	err.init(mem);
	defer err.free();

	String src =
		"material img_nodes {\n"
		"    col_uv = image_color(\"/tmp/kiln_tex_graph_img_test.png\", scale=1.0, mode=\"uv\")\n"
		"    r_tri  = image_gray(\"/tmp/kiln_tex_graph_img_test.png\", scale=1.0, channel=\"r\", mode=\"triplanar\")\n"
		"    a_uv   = image_gray(\"/tmp/kiln_tex_graph_img_test.png\", scale=1.0, channel=\"a\", mode=\"uv\")\n"
		"    pbr(color=col_uv, rough=clamp(r_tri, 0.05, 0.95), metal=a_uv)\n"
		"}\n";
	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();
	TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
	defer prog.free();
	// Identical `(path, layer)` loads are deduplicated across nodes in the same material program.
	test::eq(prog.images.len(), (sz)1);

	EvalCtx left_c = { .pos = { 0.25f, 0.0f, 0.25f }, .normal = { 0, 1, 0 }, .u = 0.25f, .v = 0.25f };
	EvalCtx right_c = { .pos = { 0.75f, 0.0f, 0.25f }, .normal = { 0, 1, 0 }, .u = 0.75f, .v = 0.25f };
	PbrSample sl = prog.eval(&left_c);
	PbrSample sr = prog.eval(&right_c);

	test::gt(sl.albedo.x, 0.85f);
	test::lt(sl.albedo.z, 0.15f);
	test::gt(sl.roughness, 0.85f);
	test::eq_approx(sl.metallic, 1.0, delta: 0.02);

	test::gt(sr.albedo.z, 0.80f);
	test::lt(sr.albedo.x, 0.15f);
	test::lt(sr.roughness, 0.15f);
	test::eq_approx(sr.metallic, 0.50, delta: 0.03);
	test::eq_approx(sr.alpha, 0.50, delta: 0.03);

	// Sandbox enforcement for image_gray and image_color.
	String[2] bad_sandbox = {
		"material s1 { h = image_gray(\"../kiln_tex_graph_img_test.png\"); pbr(color=\"#888\", height=h) }",
		"material s2 { c = image_color(\"/tmp/kiln_tex_graph_img_test.png\"); pbr(color=c) }",
	};
	foreach (bsrc : bad_sandbox)
	{
		lang::Program bast = lang::parse_program(bsrc, mem, &err)!!;
		defer bast.free();
		TexProgram? bres = tex::compile_tex_program(
			&bast, kiln_tex_graph_test_helpers::first_material_expr(&bast), {}, mem, &err, "/tmp", "/tmp");
		test::@error(bres, tex::TEX_COMPILE_ERROR);
		test::gt(err.len(), (sz)0);
	}
}

fn void test_bent_normal_thickness_and_bake_scene_auto_thickness()
{
	// 1. Direct VM verification of bent_nx/bent_ny/bent_nz and thickness + uses_thickness flag.
	DString err;
	err.init(mem);
	defer err.free();

	String src =
		"material bt {\n"
		"    pbr(color=rgb(clamp(bent_nx, 0, 1), clamp(bent_ny, 0, 1), clamp(bent_nz, 0, 1)), metal=thickness)\n"
		"}\n";
	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();
	TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
	defer prog.free();
	test::eq(prog.uses_thickness, true);

	EvalCtx ctx = {
		.normal = { 0, 1, 0 },
		.bent_normal = { 0.3f, 0.8f, 0.5f },
		.thickness = 0.27f,
	};
	PbrSample s = prog.eval(&ctx);
	test::eq_approx(s.albedo.x, 0.30, delta: 1e-4);
	test::eq_approx(s.albedo.y, 0.80, delta: 1e-4);
	test::eq_approx(s.albedo.z, 0.50, delta: 1e-4);
	test::eq_approx(s.metallic, 0.27, delta: 1e-4);

	// 2. End-to-end `bake_scene` auto-enables thickness raycasting when `prog.uses_thickness == true`
	//    even when `opts.bake.bake_thickness == false` and `opts.bake.disable_ao == true`.
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	lang::EvalResult res = ev.eval(
		"material sss_check { pbr(color=rgb(thickness, thickness, thickness), rough=0.5) }\n"
		"thin_plate = box(1.0, 0.04, 1.0) | move(0, 0.02, 0) | mat(sss_check)\n"
		"thick_cube = box(1.0, 1.0, 1.0) | move(3.0, 0.5, 0) | mat(sss_check)\n");
	defer res.free();
	assert(res.ok, "%s", res.error);

	mesh::MatId sss_id = ev.scene.mat_map["sss_check"]!!;
	test::eq(ev.tex_programs.get_ref(sss_id)!!.uses_thickness, true);

	BakedScene baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{
			.bake = { .res = 64, .disable_ao = true, .bake_thickness = false, .threads = 2 },
			.synth = { .threads = 2 },
		},
		null,
		mem)!!;
	defer baked.free();

	BakedPart* thin_bp = baked.find_part("thin_plate")!!;
	BakedPart* thick_bp = baked.find_part("thick_cube")!!;
	float thin_avg = kiln_tex_graph_test_helpers::average_valid_albedo_r(thin_bp.find_texture(sss_id)!!);
	float thick_avg = kiln_tex_graph_test_helpers::average_valid_albedo_r(thick_bp.find_texture(sss_id)!!);
	test::gt(thick_avg, thin_avg + 0.25f);
}

fn void test_spatial_pass_descriptors_eval_input_and_pointwise_fallback()
{
	DString err;
	err.init(mem);
	defer err.free();

	String src =
		"material sp {\n"
		"    blocks = tile_grid(scale=4.0, ratio=2.0, stagger=0.5, gap=0.10, bevel=0.04, seed=3)\n"
		"    h = blocks.height\n"
		"    b = h | blur(radius=2.0)\n"
		"    sh = b | sharpen(radius=2.0, amount=1.2)\n"
		"    mc = height_curv(h, radius=4.0, strength=1.5)\n"
		"    ma = height_ao(h, radius=4.0, strength=1.5)\n"
		"    bv = blocks.mask | bevel_map(radius=3.0)\n"
		"    pbr(color=rgb(b, sh, bv), ao=ma, height=mc)\n"
		"}\n";
	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();
	TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
	defer prog.free();

	test::eq(prog.spatial_passes.len(), (sz)5);
	test::eq(prog.spatial_passes[0].op, SpatialOpKind.BLUR);
	test::eq(prog.spatial_passes[1].op, SpatialOpKind.SHARPEN);
	test::eq(prog.spatial_passes[2].op, SpatialOpKind.HEIGHT_CURV);
	test::eq(prog.spatial_passes[3].op, SpatialOpKind.HEIGHT_AO);
	test::eq(prog.spatial_passes[4].op, SpatialOpKind.BEVEL_MAP);

	// 1. Standalone pointwise fallback (empty spatial_bufs):
	//    Verify height_curv and height_ao respond across block bevel edges and crevices.
	float curv_min = 1e9f;
	float curv_max = -1e9f;
	float ao_min = 1e9f;
	for (int i = 0; i < 40; i++)
	{
		EvalCtx c = { .pos = { 0.12f, (float)i * 0.008f, 0.0f }, .normal = { 0, 0, 1 }, .ao = 1.0f };
		PbrSample s = prog.eval(&c);
		assert(kiln_tex_graph_test_helpers::pbr_in_range(s), "Fallback sample invalid");
		if (s.height < curv_min) curv_min = s.height;
		if (s.height > curv_max) curv_max = s.height;
		if (s.ao < ao_min) ao_min = s.ao;
	}
	test::gt(curv_max, 0.05f);
	test::lt(curv_min, -0.05f);
	test::lt(ao_min, 0.90f);

	// 2. Explicit `eval_spatial_input` and `ctx.spatial_bufs` lookup.
	float[1] buf0 = { 0.33f };
	float[1] buf1 = { 0.66f };
	float[1] buf2 = { 0.25f };
	float[1] buf3 = { 0.42f };
	float[1] buf4 = { 0.88f };
	float[][5] bufs = { buf0[..], buf1[..], buf2[..], buf3[..], buf4[..] };

	EvalCtx c_buf = {
		.pos = { 0.12f, 0.12f, 0.0f },
		.normal = { 0, 0, 1 },
		.ao = 1.0f,
		.spatial_bufs = bufs[..],
		.texel_idx = 0,
	};
	// Pass 1 (`sharpen`) takes `b` (stored via READ_BUF(0)) -> eval_spatial_input(1) must read buf0[0] == 0.33!
	test::eq_approx(prog.eval_spatial_input(1, &c_buf), 0.33, delta: 1e-5);

	PbrSample sb = prog.eval(&c_buf);
	test::eq_approx(sb.albedo.x, 0.33, delta: 1e-4);
	test::eq_approx(sb.albedo.y, 0.66, delta: 1e-4);
	test::eq_approx(sb.albedo.z, 0.88, delta: 1e-4);
	test::eq_approx(sb.ao, 0.42, delta: 1e-4);
	test::eq_approx(sb.height, 0.25, delta: 1e-4);
}

fn void test_direct_mat_blend_height_modes_macro_stops_and_spatial_merge()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"def custom_ramp(v, stops=[(0.0, \"#000000\"), (1.0, \"#ffffff\")], shift=0.0) {\n"
		"    v | gradient(stops) | hsl(hue=shift)\n"
		"}\n"
		"def custom_chip(h, m=\"min\") {\n"
		"    h | slope_blur(fbm(14, 3), intensity=0.06, samples=3, mode=m)\n"
		"}\n"
		"material sub_spatial {\n"
		"    p = tile_grid(scale=4, gap=0.08)\n"
		"    ch = p.height | custom_chip(m=\"min\")\n"
		"    bh = ch | blur(radius=2)\n"
		"    pbr(color=rgb(bh, bh, bh), rough=0.6, height=bh)\n"
		"}\n"
		"material combined {\n"
		"    c_lo = \"#0000ff\"\n"
		"    c_hi = \"#ff0000\"\n"
		"    ramp_c = bx | custom_ramp(stops=[(0.0, c_lo), (1.0, c_hi)])\n"
		"    m_a = pbr(color=ramp_c, rough=0.4, height=0.3)\n"
		"      | layer(color=\"#ffffff\", rough=0.5, rough_blend=\"multiply\", height=0.8, height_blend=\"max\", mask=0.5)\n"
		"    m_b = sub_spatial\n"
		"    mat_blend(m_a, m_b, mask=by, height_blend=\"add\")\n"
		"}\n";

	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	mesh::MatId cid = ev.scene.mat_map["combined"]!!;
	TexProgram* prog = ev.tex_programs.get_ref(cid)!!;
	// Merging `sub_spatial` must relocate its spatial pass and warp descriptor cleanly.
	test::eq(prog.spatial_passes.len(), (sz)1);
	test::eq(prog.warps.len(), (sz)1);

	// by=0 -> pure m_a:
	// rough: base 0.4, multiply(0.4, 0.5)=0.2, lerp(0.4, 0.2, 0.5)=0.3!
	// height: base 0.3, max(0.3, 0.8)=0.8, lerp(0.3, 0.8, 0.5)=0.55!
	EvalCtx ca = { .pos = { 0.2f, 0.3f, 0.1f }, .bbox = { 1.0f, 0.0f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f };
	PbrSample sa = prog.eval(&ca);
	test::eq_approx(sa.roughness, 0.30, delta: 1e-3);
	test::eq_approx(sa.height, 0.55, delta: 1e-3);
	// bx=1 -> ramp_c is red (1, 0, 0), blended 50% with white -> (1.0, 0.5, 0.5).
	test::eq_approx(sa.albedo.x, 1.0, delta: 1e-3);
	test::eq_approx(sa.albedo.y, 0.5, delta: 1e-3);
	test::eq_approx(sa.albedo.z, 0.5, delta: 1e-3);

	// by=1 with explicit spatial buffer for merged pass 0:
	// m_b has height=0.25, color=(0.25,0.25,0.25); height_blend="add" -> 0.55 + 0.25*1 = 0.80!
	float[1] mbuf = { 0.25f };
	float[][1] mbufs = { mbuf[..] };
	EvalCtx cb = {
		.pos = { 0.2f, 0.3f, 0.1f },
		.bbox = { 1.0f, 1.0f, 0.5f },
		.normal = { 0, 0, 1 },
		.ao = 1.0f,
		.spatial_bufs = mbufs[..],
		.texel_idx = 0,
	};
	PbrSample sb = prog.eval(&cb);
	test::eq_approx(sb.albedo.x, 0.25, delta: 1e-3);
	test::eq_approx(sb.height, 0.80, delta: 1e-3);
}

fn void test_tex_graph_zero_leaks_under_tracking_allocator()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String complex_script =
			"def mask_wear(c=curvature, g=ridged(12, 3), lvl=0.45) {\n"
			"    clamp(c * 1.5, 0, 1) * (0.4 + 0.6 * g) | hist_scan(pos=lvl, contrast=0.75)\n"
			"}\n"
			"def smart_moss(base, amt=0.5) {\n"
			"    m = clamp(bent_ny, 0, 1) * fbm(9, 4) | hist_scan(pos=amt, contrast=0.7)\n"
			"    moss_col = fbm(14, 4) | gradient([(0.0, \"#1d2d14\"), (1.0, \"#667d38\")])\n"
			"    moss_mat = pbr(color=moss_col, rough=0.9, height=0.4 + 0.2 * fbm(20, 3))\n"
			"    base | mat_blend(moss_mat, mask=m, blend=\"height\", height_contrast=0.75)\n"
			"}\n"
			"material base_steel = preset(\"brushed_steel\", scale=1.2)\n"
			"material temple_wall {\n"
			"    blocks = tile_grid(scale=4.0, ratio=2.0, stagger=0.5, gap=0.05, bevel=0.08, seed=7)\n"
			"    chipped_h = blocks.height\n"
			"      | slope_blur(fbm(18, 4), intensity=0.05, samples=4, mode=\"min\")\n"
			"      | blend(\"add\", ridged(26, 3) * 0.10)\n"
			"      | levels(in_low=0.08, in_high=0.94)\n"
			"    stone_col = chipped_h\n"
			"      | gradient([(0.0, \"#24211c\"), (0.5, \"#787268\"), (1.0, \"#aba598\")])\n"
			"      | hsl(hue=(blocks.cell_id - 0.5) * 0.03, light=(blocks.cell_id - 0.5) * 0.12)\n"
			"    micro_curv = height_curv(chipped_h, radius=3)\n"
			"    micro_ao   = height_ao(chipped_h, radius=4)\n"
			"    wear_m = mask_wear(c=curvature + micro_curv, lvl=0.45)\n"
			"    mortar = blocks.mask | invert() | hist_scan(pos=0.55, contrast=0.82)\n"
			"    base_stone = pbr(color=stone_col, rough=chipped_h | invert() | hist_range(0.78, 0.22), ao=micro_ao, height=chipped_h)\n"
			"      | layer(color=\"#393630\", rough=0.94, height=0.08, mask=mortar, blend=\"height\", height_contrast=0.85)\n"
			"      | layer(color=\"#b9b2a4\", rough=0.60, mask=wear_m, color_blend=\"screen\", opacity=0.40)\n"
			"    base_stone\n"
			"      | smart_moss(amt=0.5)\n"
			"      | mat_blend(base_steel, mask=step(0.95, by))\n"
			"}\n"
			"wall = box(2, 2, 0.5) | mat(temple_wall)\n";

		lang::EvalResult ok_res = ev.eval(complex_script);
		assert(ok_res.ok, "%s", ok_res.error);
		ok_res.free();

		mesh::MatId tw_id = ev.scene.mat_map["temple_wall"]!!;
		TexProgram* tw_prog = ev.tex_programs.get_ref(tw_id)!!;
		TexProgram cloned = tw_prog.clone(&tracker);
		EvalCtx c = { .pos = { 0.35f, 0.45f, 0.15f }, .bbox = { 0.5f, 0.5f, 0.5f }, .normal = { 0, 0, 1 }, .bent_normal = { 0, 0.8f, 0.6f }, .ao = 0.8f, .curvature = 0.3f };
		PbrSample s = cloned.eval(&c);
		assert(kiln_tex_graph_test_helpers::pbr_in_range(s), "temple_wall sample invalid");
		(void)cloned.eval_spatial_input(0, &c);
		(void)cloned.eval_spatial_input(1, &c);
		cloned.free();

		// Error paths must roll back and leak zero bytes.
		String[8] bad_scripts = {
			"material e1 { h = tile_grid(scale=4); pbr(color=\"#888\", height=h) }\n",
			"material e2 { c = 0.5 | gradient([]); pbr(color=c) }\n",
			"material e3 { s = 0.5 | curve([(x, 0.5)]); pbr(color=\"#888\", height=s) }\n",
			"material e4 { s = 0.5 | blend(\"bogus_mode\", 0.2); pbr(color=\"#888\", height=s) }\n",
			"material e5 { s = fbm(4) | slope_blur(fbm(8), mode=\"invalid\"); pbr(color=\"#888\", height=s) }\n",
			"material e6 { pbr(color=\"#888\") | layer(color=\"#fff\", blend=\"bogus\") }\n",
			"material e7 { pbr(color=\"#888\") | mat_blend(nonexistent_mat) }\n",
			"def loop_a(v) = loop_a(v)\nmaterial e8 { pbr(color=\"#888\", rough=loop_a(0.5)) }\n",
		};
		foreach (bs : bad_scripts)
		{
			lang::EvalResult br = ev.eval(bs);
			test::eq(br.ok, false);
			test::gt(br.error.len, (sz)0);
			br.free();
		}
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_opengl_green_up_normal_polarity_interior_and_seam_fallback()
{
	DString err;
	err.init(mem);
	defer err.free();

	// Smooth dome bump centered at (x=0.5, y=0.5) on a front-facing +Z quad.
	String src =
		"material dome {\n"
		"    dx = x - 0.5\n"
		"    dy = y - 0.5\n"
		"    h = clamp(1.0 - (dx * dx + dy * dy) * 3.5, 0.0, 1.0)\n"
		"    pbr(color=\"#808080\", rough=0.5, height=h)\n"
		"}\n";
	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();
	TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
	defer prog.free();

	const uint RES = 64;
	BakedMaps maps = kiln_tex_graph_test_helpers::make_front_quad_maps(RES, mirrored_uv: false, allocator: mem);
	defer maps.free();

	// 1. Interior Scharr path on upright front +Z face (T=+X, B_up=+Y, N=+Z).
	BakedPbrTextures interior = tex::synthesize_pbr(&maps, &prog, { .bump_strength = 4.0f, .gutter_px = 1, .threads = 2 }, mem);
	defer interior.free();

	// Image row y=0 is top (world y~=1); row y=63 is bottom (world y~=0).
	sz idx_top = (sz)20 * (sz)RES + 32; // world y > 0.5
	sz idx_bot = (sz)44 * (sz)RES + 32; // world y < 0.5
	sz idx_rgt = (sz)32 * (sz)RES + 44; // world x > 0.5
	sz idx_lft = (sz)32 * (sz)RES + 20; // world x < 0.5

	// True OpenGL green-up / red-right normal map polarity:
	// TOP slope tilts +Y (G > 128), BOTTOM tilts -Y (G < 128),
	// RIGHT slope tilts +X (R > 128), LEFT tilts -X (R < 128).
	uint top_g = (uint)interior.normal_rgb[idx_top * 3 + 1];
	uint bot_g = (uint)interior.normal_rgb[idx_bot * 3 + 1];
	uint rgt_r = (uint)interior.normal_rgb[idx_rgt * 3 + 0];
	uint lft_r = (uint)interior.normal_rgb[idx_lft * 3 + 0];
	test::gt(top_g, 145u);
	test::lt(bot_g, 110u);
	test::gt(rgt_r, 145u);
	test::lt(lft_r, 110u);
	test::gt((uint)interior.normal_rgb[idx_top * 3 + 2], 128u);
	test::gt((uint)interior.normal_rgb[idx_rgt * 3 + 2], 128u);

	// Reconstructed world normals point radially outward from the bump peak.
	Vec3f wn_top = kiln_tex_graph_test_helpers::unpack_world_normal_at(&maps, &interior, idx_top);
	Vec3f wn_bot = kiln_tex_graph_test_helpers::unpack_world_normal_at(&maps, &interior, idx_bot);
	Vec3f wn_rgt = kiln_tex_graph_test_helpers::unpack_world_normal_at(&maps, &interior, idx_rgt);
	Vec3f wn_lft = kiln_tex_graph_test_helpers::unpack_world_normal_at(&maps, &interior, idx_lft);
	test::gt(wn_top.y, 0.15f);
	test::lt(wn_bot.y, -0.15f);
	test::gt(wn_rgt.x, 0.15f);
	test::lt(wn_lft.x, -0.15f);

	// 2. Force 3D finite-diff seam fallback at the 4 slope texels by invalidating their cardinal neighbors.
	sz[4] probes = { idx_top, idx_bot, idx_rgt, idx_lft };
	foreach (p : probes)
	{
		maps.valid[p - 1] = false;
		maps.valid[p + 1] = false;
		maps.valid[p - (sz)RES] = false;
		maps.valid[p + (sz)RES] = false;
	}
	BakedPbrTextures seam = tex::synthesize_pbr(&maps, &prog, { .bump_strength = 4.0f, .gutter_px = 1, .threads = 2 }, mem);
	defer seam.free();

	// Seam fallback must agree with interior Scharr on both polarity and magnitude.
	test::gt((uint)seam.normal_rgb[idx_top * 3 + 1], 145u);
	test::lt((uint)seam.normal_rgb[idx_bot * 3 + 1], 110u);
	test::gt((uint)seam.normal_rgb[idx_rgt * 3 + 0], 145u);
	test::lt((uint)seam.normal_rgb[idx_lft * 3 + 0], 110u);
	test::le(math::abs((int)seam.normal_rgb[idx_top * 3 + 1] - (int)top_g), 4);
	test::le(math::abs((int)seam.normal_rgb[idx_bot * 3 + 1] - (int)bot_g), 4);
	test::le(math::abs((int)seam.normal_rgb[idx_rgt * 3 + 0] - (int)rgt_r), 4);
	test::le(math::abs((int)seam.normal_rgb[idx_lft * 3 + 0] - (int)lft_r), 4);

	// 3. Mirrored-UV front quad (T=-X, w=-1, B_up=+Y): reconstructed world normals still point radially outward.
	BakedMaps mir = kiln_tex_graph_test_helpers::make_front_quad_maps(RES, mirrored_uv: true, allocator: mem);
	defer mir.free();
	BakedPbrTextures mir_tex = tex::synthesize_pbr(&mir, &prog, { .bump_strength = 4.0f, .gutter_px = 1, .threads = 2 }, mem);
	defer mir_tex.free();

	// Under mirrored U, world x > 0.5 sits at smaller image x (20), while world y > 0.5 is still top (row 20).
	Vec3f m_top = kiln_tex_graph_test_helpers::unpack_world_normal_at(&mir, &mir_tex, idx_top);
	Vec3f m_bot = kiln_tex_graph_test_helpers::unpack_world_normal_at(&mir, &mir_tex, idx_bot);
	Vec3f m_rgt_world = kiln_tex_graph_test_helpers::unpack_world_normal_at(&mir, &mir_tex, idx_lft);
	Vec3f m_lft_world = kiln_tex_graph_test_helpers::unpack_world_normal_at(&mir, &mir_tex, idx_rgt);
	test::gt(m_top.y, 0.15f);
	test::lt(m_bot.y, -0.15f);
	test::gt(m_rgt_world.x, 0.15f);
	test::lt(m_lft_world.x, -0.15f);
}

fn void test_rnm_layered_detail_and_per_texel_normal_strength()
{
	DString err;
	err.init(mem);
	defer err.free();

	const uint RES = 64;
	BakedMaps maps = kiln_tex_graph_test_helpers::make_front_quad_maps(RES, mirrored_uv: false, allocator: mem);
	defer maps.free();

	// 1. RNM layered micro-detail preserves macro Y-ramp tilt while layering high-frequency X ripples.
	String macro_src = "material m = pbr(color=\"#808080\", rough=0.5, height=y * 0.8)\n";
	String rnm_src =
		"material m = pbr(color=\"#808080\", rough=0.5, height=y * 0.8, detail=sin(x * 24.0) * 0.08)\n"
		"  | layer(detail=cos(x * 24.0) * 0.04, mask=0.5)\n";

	lang::Program ast_m = lang::parse_program(macro_src, mem, &err)!!;
	defer ast_m.free();
	TexProgram prog_m = tex::compile_tex_program(&ast_m, kiln_tex_graph_test_helpers::first_material_expr(&ast_m), {}, mem, &err)!!;
	defer prog_m.free();
	test::eq(prog_m.uses_detail_bump, false);
	test::eq(prog_m.uses_normal_strength, false);

	lang::Program ast_r = lang::parse_program(rnm_src, mem, &err)!!;
	defer ast_r.free();
	TexProgram prog_r = tex::compile_tex_program(&ast_r, kiln_tex_graph_test_helpers::first_material_expr(&ast_r), {}, mem, &err)!!;
	defer prog_r.free();
	test::eq(prog_r.uses_detail_bump, true);
	test::eq(prog_r.uses_normal_strength, false);

	// Verify additive detail stacking in VM eval: base sin*0.08 + layer cos*0.04*0.5.
	EvalCtx ev_c = { .pos = { 0.35f, 0.50f, 0.0f }, .normal = { 0, 0, 1 } };
	float exp_detail = math::sin(0.35f * 24.0f) * 0.08f + math::cos(0.35f * 24.0f) * 0.02f;
	test::eq_approx(prog_r.eval(&ev_c).detail_bump, exp_detail, delta: 1e-5);

	BakedPbrTextures tex_m = tex::synthesize_pbr(&maps, &prog_m, { .bump_strength = 4.0f, .threads = 2 }, mem);
	defer tex_m.free();
	BakedPbrTextures tex_r = tex::synthesize_pbr(&maps, &prog_r, { .bump_strength = 4.0f, .threads = 2 }, mem);
	defer tex_r.free();

	uint r_min_m = 255;
	uint r_max_m = 0;
	uint r_min_r = 255;
	uint r_max_r = 0;
	double g_sum_m = 0.0;
	double g_sum_r = 0.0;
	sz n_samp = 0;
	for (uint x = 10; x < RES - 10; x++)
	{
		sz idx = (sz)32 * (sz)RES + (sz)x;
		uint rm = (uint)tex_m.normal_rgb[idx * 3 + 0];
		uint rr = (uint)tex_r.normal_rgb[idx * 3 + 0];
		if (rm < r_min_m) r_min_m = rm;
		if (rm > r_max_m) r_max_m = rm;
		if (rr < r_min_r) r_min_r = rr;
		if (rr > r_max_r) r_max_r = rr;
		g_sum_m += (double)tex_m.normal_rgb[idx * 3 + 1];
		g_sum_r += (double)tex_r.normal_rgb[idx * 3 + 1];
		n_samp++;
	}
	// Macro-only has virtually no R variation, while RNM combined adds strong X ripple variation
	// AND preserves the negative Y-ramp tilt (mean G clearly below 128).
	test::le(r_max_m - r_min_m, 3u);
	test::gt(r_max_r - r_min_r, 35u);
	double mean_gm = g_sum_m / (double)n_samp;
	double mean_gr = g_sum_r / (double)n_samp;
	test::lt(mean_gm, 116.0);
	test::lt(mean_gr, 118.0);
	test::le(math::abs(mean_gr - mean_gm), 4.0);

	// 2. Per-texel `normal_strength`: 2.0 produces steeper normal tilt than 0.5, and 0.0 writes exact (128,128,255).
	String str_lo_src = "material s = pbr(color=\"#808080\", height=x * 0.6, normal_strength=0.5)\n";
	String str_hi_src =
		"material s = pbr(color=\"#808080\", height=x * 0.6, normal_strength=2.0)\n"
		"  | layer(normal_strength=0.0, mask=step(0.75, by))\n";

	lang::Program ast_lo = lang::parse_program(str_lo_src, mem, &err)!!;
	defer ast_lo.free();
	TexProgram prog_lo = tex::compile_tex_program(&ast_lo, kiln_tex_graph_test_helpers::first_material_expr(&ast_lo), {}, mem, &err)!!;
	defer prog_lo.free();
	test::eq(prog_lo.uses_normal_strength, true);

	lang::Program ast_hi = lang::parse_program(str_hi_src, mem, &err)!!;
	defer ast_hi.free();
	TexProgram prog_hi = tex::compile_tex_program(&ast_hi, kiln_tex_graph_test_helpers::first_material_expr(&ast_hi), {}, mem, &err)!!;
	defer prog_hi.free();
	test::eq(prog_hi.uses_normal_strength, true);

	BakedPbrTextures tex_lo = tex::synthesize_pbr(&maps, &prog_lo, { .bump_strength = 3.0f, .threads = 2 }, mem);
	defer tex_lo.free();
	BakedPbrTextures tex_hi = tex::synthesize_pbr(&maps, &prog_hi, { .bump_strength = 3.0f, .threads = 2 }, mem);
	defer tex_hi.free();

	// Center texel (by ~= 0.5 < 0.75): hi has strength 2.0 vs lo 0.5.
	sz mid_idx = (sz)32 * (sz)RES + 32;
	int tilt_lo = math::abs((int)tex_lo.normal_rgb[mid_idx * 3 + 0] - 128);
	int tilt_hi = math::abs((int)tex_hi.normal_rgb[mid_idx * 3 + 0] - 128);
	test::gt(tilt_hi, tilt_lo * 2);

	// Upper region (row y=4 -> by > 0.75): normal_strength=0.0 yields exact flat (128, 128, 255).
	sz flat_idx = (sz)4 * (sz)RES + 32;
	test::eq(tex_hi.normal_rgb[flat_idx * 3 + 0], (char)128);
	test::eq(tex_hi.normal_rgb[flat_idx * 3 + 1], (char)128);
	test::eq(tex_hi.normal_rgb[flat_idx * 3 + 2], (char)255);

	// 3. Preset + layered `normal_strength` retains non-flat preset normals where layer mask == 0.
	String pre_src = "material p = preset(\"brushed_steel\") | layer(normal_strength=2.0, mask=step(0.9, by))\n";
	lang::Program ast_pre = lang::parse_program(pre_src, mem, &err)!!;
	defer ast_pre.free();
	TexProgram prog_pre = tex::compile_tex_program(&ast_pre, kiln_tex_graph_test_helpers::first_material_expr(&ast_pre), {}, mem, &err)!!;
	defer prog_pre.free();
	EvalCtx low_by = { .pos = { 0.25f, 0.25f, 0.0f }, .bbox = { 0.5f, 0.25f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f };
	test::eq_approx(prog_pre.eval(&low_by).normal_strength, 1.0, delta: 1e-4);
}

fn void test_ao_in_albedo_crevice_grounding_and_tpdf_dithering()
{
	DString err;
	err.init(mem);
	defer err.free();

	const uint RES = 32;
	BakedMaps maps = kiln_tex_graph_test_helpers::make_front_quad_maps(RES, mirrored_uv: false, allocator: mem);
	defer maps.free();

	// Left half unoccluded (ao=1, contact_ao=1); right half deep crevice (ao=0.5, contact_ao=0.15).
	for (uint y = 0; y < RES; y++)
	{
		for (uint x = 0; x < RES; x++)
		{
			sz idx = (sz)y * (sz)RES + (sz)x;
			if (x < RES / 2)
			{
				maps.ao[idx] = 1.0f;
				maps.contact_ao[idx] = 1.0f;
			}
			else
			{
				maps.ao[idx] = 0.50f;
				maps.contact_ao[idx] = 0.15f;
			}
		}
	}

	// Flat procedural shader (constant height=0.5) lets us verify BOTH ao_in_albedo AND exact (128,128,255) normals.
	String src = "material flat_g = pbr(color=(0.8, 0.8, 0.8), rough=0.5, metal=0.0, height=0.5)\n";
	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();
	TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
	defer prog.free();
	prog.is_procedural = true;

	BakedPbrTextures no_ao = tex::synthesize_pbr(&maps, &prog, { .ao_in_albedo = 0.0f, .threads = 1 }, mem);
	defer no_ao.free();
	BakedPbrTextures with_ao_t1 = tex::synthesize_pbr(&maps, &prog, { .ao_in_albedo = 0.5f, .threads = 1 }, mem);
	defer with_ao_t1.free();
	BakedPbrTextures with_ao_t4 = tex::synthesize_pbr(&maps, &prog, { .ao_in_albedo = 0.5f, .threads = 4 }, mem);
	defer with_ao_t4.free();

	// 1. TPDF dithering is 100% bit-identical across 1 vs 4 worker threads.
	assert(mem::equals(with_ao_t1.albedo_rgba, with_ao_t4.albedo_rgba), "Dithered albedo differs across threads");
	assert(mem::equals(with_ao_t1.orm_rgb, with_ao_t4.orm_rgb), "Dithered ORM differs across threads");
	assert(mem::equals(with_ao_t1.normal_rgb, with_ao_t4.normal_rgb), "Normal map differs across threads");

	// 2. Flat surface writes EXACT neutral (128, 128, 255) on every valid texel (no dither noise on flat normals).
	for (sz i = 0; i < (sz)RES * (sz)RES; i++)
	{
		if (!maps.valid[i]) continue;
		test::eq(with_ao_t1.normal_rgb[i * 3 + 0], (char)128);
		test::eq(with_ao_t1.normal_rgb[i * 3 + 1], (char)128);
		test::eq(with_ao_t1.normal_rgb[i * 3 + 2], (char)255);
		// Metallic=0.0 endpoint must stay exact 0 (never dithered).
		test::eq(with_ao_t1.orm_rgb[i * 3 + 2], (char)0);
	}

	// 3. Linear-space `ao_in_albedo`:
	//    ao_in_albedo=0 leaves left and right equal (~0.8 sRGB);
	//    ao_in_albedo=0.5 keeps left bright (~0.8) and darkens right crevice per exact linear sRGB math.
	sz idx_lit = (sz)16 * (sz)RES + 8;
	sz idx_crev = (sz)16 * (sz)RES + 24;
	float lit_no_ao = (float)no_ao.albedo_rgba[idx_lit * 4 + 0] / 255.0f;
	float crev_no_ao = (float)no_ao.albedo_rgba[idx_crev * 4 + 0] / 255.0f;
	float lit_ao = (float)with_ao_t1.albedo_rgba[idx_lit * 4 + 0] / 255.0f;
	float crev_ao = (float)with_ao_t1.albedo_rgba[idx_crev * 4 + 0] / 255.0f;

	test::eq_approx(lit_no_ao, 0.80, delta: 0.01);
	test::eq_approx(crev_no_ao, 0.80, delta: 0.01);
	test::eq_approx(lit_ao, 0.80, delta: 0.01);

	float eff_ao = 0.15f * 0.72f + 0.50f * 0.28f;
	float mul = kmath::lerp_f(1.0f, eff_ao, 0.5f);
	float expected_srgb = kmath::linear_to_srgb(kmath::srgb_to_linear(0.8f) * mul);
	test::lt(crev_ao, lit_ao - 0.10f);
	test::eq_approx(crev_ao, expected_srgb, delta: 0.01);

	// 4. MCP `eval` accepts `ao_in_albedo` in [0, 1] and rejects out-of-range values.
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	server::ServerHost host;
	host.init(&ev);
	mcp::Server srv = server::new_mcp_server(&host);

	String ok_resp = srv.handle_message(
		`{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"eval","arguments":{"code":"b = box(1)","preview":false,"bake_res":32,"ao_samples":4,"ao_in_albedo":0.4}}}`);
	defer alloc::free(mem, ok_resp);
	Object* ok_json = json::parse(mem, ok_resp)!!;
	defer ok_json.free();
	test::eq(ok_json.has_key("error"), false);

	String bad_resp = srv.handle_message(
		`{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"eval","arguments":{"code":"b = box(1)","preview":false,"bake_res":32,"ao_in_albedo":1.5}}}`);
	defer alloc::free(mem, bad_resp);
	Object* bad_json = json::parse(mem, bad_resp)!!;
	defer bad_json.free();
	test::eq(bad_json.has_key("error"), true);
}

fn void test_contact_ao_and_five_micro_surface_nodes_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"material wood_sub {\n"
			"    wg = wood_grain(ring_scale=16.0, pore_scale=120.0, warp=0.50, splits=0.35, seed=13)\n"
			"    inline_tone = wood_grain(16.0, 120.0, 0.50, 0.35, 13).tone\n"
			"    pbr(\n"
			"        color=rgb(wg.tone, wg.pores, wg.splits),\n"
			"        rough=clamp(0.2 + 0.6 * wg.height, 0.05, 0.95),\n"
			"        metal=clamp(inline_tone - wg.cell_id + wg.mask * 0.5, 0.0, 1.0),\n"
			"        ao=contact_ao,\n"
			"        height=wg.height,\n"
			"        detail=wg.pores * 0.05,\n"
			"        normal_strength=1.5\n"
			"    )\n"
			"}\n"
			"material micro_all {\n"
			"    fa = fbm_aniso(sx=4.0, sy=24.0, sz=10.0, oct=5, seed=7)\n"
			"    hm = hammered(scale=20.0, depth=1.2, seed=11)\n"
			"    mp = micro_pitting(scale=55.0, density=0.60, seed=17)\n"
			"    gr = grunge(scale=7.0, seed=19)\n"
			"    gs = grunge_stains(scale=7.0, seed=19)\n"
			"    base = pbr(\n"
			"        color=rgb(fa, hm, mp),\n"
			"        rough=clamp(gr, 0.05, 0.95),\n"
			"        metal=clamp(abs(gr - gs) + contact_ao * 0.5, 0.0, 1.0),\n"
			"        ao=contact_ao,\n"
			"        height=hm * 0.4 + fa * 0.2,\n"
			"        detail=mp * 0.08,\n"
			"        normal_strength=1.25\n"
			"    )\n"
			"    base | mat_blend(wood_sub, mask=step(0.5, bx))\n"
			"}\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "%s", res.error);
		res.free();

		mesh::MatId id_wood = ev.scene.mat_map["wood_sub"]!!;
		mesh::MatId id_all = ev.scene.mat_map["micro_all"]!!;
		TexProgram* pw = ev.tex_programs.get_ref(id_wood)!!;
		TexProgram* pa = ev.tex_programs.get_ref(id_all)!!;

		test::eq(pw.uses_detail_bump, true);
		test::eq(pw.uses_normal_strength, true);
		test::eq(pa.uses_detail_bump, true);
		test::eq(pa.uses_normal_strength, true);

		// Verify exact VM <-> kmath agreement on wood_grain + contact_ao.
		Vec3f p = { 0.31f, 0.47f, 0.63f };
		EvalCtx c_wood = { .pos = p, .bbox = { 0.9f, 0.5f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 0.9f, .contact_ao = 0.37f };
		PbrSample sw = pw.eval(&c_wood);
		Vec4f wg_ref = kmath::wood_grain3(p, 16.0f, 120.0f, 0.50f, 0.35f, 13u);
		test::eq_approx(sw.albedo.x, wg_ref.x, delta: 1e-5);
		test::eq_approx(sw.albedo.y, wg_ref.z, delta: 1e-5);
		test::eq_approx(sw.albedo.z, wg_ref.w, delta: 1e-5);
		test::eq_approx(sw.height, wg_ref.y, delta: 1e-5);
		test::eq_approx((double)sw.metallic, (double)(wg_ref.z * 0.5f), delta: 1e-5);
		test::eq_approx(sw.ao, 0.37, delta: 1e-5);
		test::eq_approx((double)sw.detail_bump, (double)(wg_ref.z * 0.05f), delta: 1e-5);
		test::eq_approx(sw.normal_strength, 1.5, delta: 1e-5);

		// Verify exact VM <-> kmath agreement on fbm_aniso, hammered, micro_pitting, grunge/grunge_stains, and contact_ao.
		EvalCtx c_micro = { .pos = p, .bbox = { 0.1f, 0.5f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 0.9f, .contact_ao = 0.42f };
		PbrSample sm = pa.eval(&c_micro);
		float fa_ref = kmath::fbm_aniso3(p, { 4.0f, 24.0f, 10.0f }, 5, 7u);
		float hm_ref = kmath::hammered3(p, 20.0f, 1.2f, 11u);
		float mp_ref = kmath::micro_pitting3(p, 55.0f, 0.60f, 17u);
		float gr_ref = kmath::grunge_stains3(p, 7.0f, 19u);
		test::eq_approx(sm.albedo.x, fa_ref, delta: 1e-5);
		test::eq_approx(sm.albedo.y, hm_ref, delta: 1e-5);
		test::eq_approx(sm.albedo.z, mp_ref, delta: 1e-5);
		test::eq_approx(sm.roughness, math::clamp(gr_ref, 0.05f, 0.95f), delta: 1e-5);
		// |gr - gs| == 0 so metallic == contact_ao * 0.5 == 0.21.
		test::eq_approx(sm.metallic, 0.21, delta: 1e-5);
		test::eq_approx(sm.ao, 0.42, delta: 1e-5);
		test::eq_approx((double)sm.detail_bump, (double)(mp_ref * 0.08f), delta: 1e-5);
		test::eq_approx(sm.normal_strength, 1.25, delta: 1e-5);

		// Verify bx=0.9 selects merged `wood_sub` with relocated pattern register, detail_bump, and normal_strength.
		PbrSample s_merged_wood = pa.eval(&c_wood);
		test::eq_approx(s_merged_wood.albedo.x, wg_ref.x, delta: 1e-5);
		test::eq_approx((double)s_merged_wood.detail_bump, (double)(wg_ref.z * 0.05f), delta: 1e-5);
		test::eq_approx(s_merged_wood.normal_strength, 1.5, delta: 1e-5);

		// Verify clone + full multi-threaded synthesis (with detail_buf, norm_str_buf, ao_in_albedo) leaks zero bytes.
		TexProgram cloned = pa.clone(&tracker);
		test::eq(cloned.uses_detail_bump, true);
		test::eq(cloned.uses_normal_strength, true);

		BakedMaps maps = kiln_tex_graph_test_helpers::make_front_quad_maps(32, mirrored_uv: false, allocator: &tracker);
		BakedPbrTextures out = tex::synthesize_pbr(&maps, &cloned, { .ao_in_albedo = 0.30f, .threads = 2 }, &tracker);
		out.free();
		maps.free();
		cloned.free();
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_metal_f0_compile_time_folding_and_unknown_name_error()
{
	DString err;
	err.init(mem);
	defer err.free();

	String[12] metals = {
		"gold", "brass", "copper", "bronze", "steel", "iron",
		"silver", "aluminum", "aluminium", "chrome", "chromium", "titanium",
	};

	foreach (name : metals)
	{
		String src = string::tformat(
			"material m = pbr(color=metal_f0(\"%s\"), rough=0.22, metal=1.0)\n", name);
		lang::Program ast = lang::parse_program(src, mem, &err)!!;
		defer ast.free();
		TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
		defer prog.free();

		// Compile-time constant folding: zero bytecode instructions, zero runtime cost.
		test::eq(prog.code.len(), (sz)0);
		test::eq(prog.is_procedural, false);
		test::eq(prog.layers.len(), (sz)1);
		test::eq(prog.layers[0].color_a.is_dynamic, false);

		Vec4f expected = tex::metal_f0_color(name)!!;
		Vec4f actual = prog.layers[0].color_a.const_color;
		test::eq_approx(actual.x, expected.x, delta: 1e-5);
		test::eq_approx(actual.y, expected.y, delta: 1e-5);
		test::eq_approx(actual.z, expected.z, delta: 1e-5);
		test::eq_approx(actual.w, 1.0, delta: 1e-5);
	}

	// Composes inside hsl(), gradient(), and case-insensitive names.
	{
		String src =
			"material m {\n"
			"    c1 = metal_f0(\"COPPER\") | hsl(sat=-0.05, light=0.02)\n"
			"    c2 = bx | gradient([(0.0, metal_f0(\"Brass\")), (1.0, metal_f0(\"Gold\"))])\n"
			"    pbr(color=mix(c1, c2, step(0.5, by)), rough=0.25, metal=1.0)\n"
			"}\n";
		lang::Program ast = lang::parse_program(src, mem, &err)!!;
		defer ast.free();
		TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
		defer prog.free();

		EvalCtx c_lo = { .bbox = { 0.0f, 0.9f, 0.5f }, .normal = { 0, 1, 0 } };
		EvalCtx c_hi = { .bbox = { 1.0f, 0.9f, 0.5f }, .normal = { 0, 1, 0 } };
		PbrSample s_lo = prog.eval(&c_lo);
		PbrSample s_hi = prog.eval(&c_hi);
		Vec4f brass = tex::metal_f0_color("brass")!!;
		Vec4f gold = tex::metal_f0_color("gold")!!;
		test::eq_approx(s_lo.albedo.x, brass.x, delta: 1e-4);
		test::eq_approx(s_hi.albedo.x, gold.x, delta: 1e-4);
	}

	// Unknown metal name fails with a clear compile diagnostic listing valid names.
	{
		String bad_src = "material bad = pbr(color=metal_f0(\"mithril\"), metal=1.0)\n";
		lang::Program ast = lang::parse_program(bad_src, mem, &err)!!;
		defer ast.free();
		TexProgram? res = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err);
		test::@error(res, tex::TEX_COMPILE_ERROR);
		String msg = err.str_view();
		assert(msg.contains("mithril"), "Expected unknown metal name in error: %s", msg);
		assert(msg.contains("gold") && msg.contains("titanium"), "Expected valid metal list in error: %s", msg);
	}
}

fn void test_ao_in_albedo_preserves_metallic_f0_and_darkens_dielectrics()
{
	DString err;
	err.init(mem);
	defer err.free();

	const uint RES = 32;
	BakedMaps maps = kiln_tex_graph_test_helpers::make_front_quad_maps(RES, mirrored_uv: false, allocator: mem);
	defer maps.free();

	// Left half unoccluded; right half deep crevice.
	for (uint y = 0; y < RES; y++)
	{
		for (uint x = 0; x < RES; x++)
		{
			sz idx = (sz)y * (sz)RES + (sz)x;
			if (x < RES / 2)
			{
				maps.ao[idx] = 1.0f;
				maps.contact_ao[idx] = 1.0f;
			}
			else
			{
				maps.ao[idx] = 0.40f;
				maps.contact_ao[idx] = 0.10f;
			}
		}
	}

	// 1. Pure raw metal (`metal=1.0`): `ao_in_albedo` MUST NOT darken F0 albedo at all.
	String metal_src = "material brass = pbr(color=metal_f0(\"brass\"), rough=0.22, metal=1.0)\n";
	lang::Program ast_m = lang::parse_program(metal_src, mem, &err)!!;
	defer ast_m.free();
	TexProgram prog_m = tex::compile_tex_program(&ast_m, kiln_tex_graph_test_helpers::first_material_expr(&ast_m), {}, mem, &err)!!;
	defer prog_m.free();

	BakedPbrTextures m_no_ao = tex::synthesize_pbr(&maps, &prog_m, { .ao_in_albedo = 0.0f, .threads = 2 }, mem);
	defer m_no_ao.free();
	BakedPbrTextures m_with_ao = tex::synthesize_pbr(&maps, &prog_m, { .ao_in_albedo = 0.70f, .threads = 2 }, mem);
	defer m_with_ao.free();

	assert(mem::equals(m_no_ao.albedo_rgba, m_with_ao.albedo_rgba), "Pure metallic F0 albedo must remain identical regardless of ao_in_albedo");

	sz idx_lit = (sz)16 * (sz)RES + 8;
	sz idx_crev = (sz)16 * (sz)RES + 24;
	// ORM occlusion channel still faithfully carries baked AO in crevices.
	test::gt((uint)m_with_ao.orm_rgb[idx_lit * 3 + 0], 245u);
	test::lt((uint)m_with_ao.orm_rgb[idx_crev * 3 + 0], 120u);
	test::eq(m_with_ao.orm_rgb[idx_crev * 3 + 2], (char)255);

	// 2. Pure dielectric (`metal=0.0`): `ao_in_albedo` darkens crevices strongly.
	String diel_src = "material stone = pbr(color=(0.8, 0.8, 0.8), rough=0.8, metal=0.0)\n";
	lang::Program ast_d = lang::parse_program(diel_src, mem, &err)!!;
	defer ast_d.free();
	TexProgram prog_d = tex::compile_tex_program(&ast_d, kiln_tex_graph_test_helpers::first_material_expr(&ast_d), {}, mem, &err)!!;
	defer prog_d.free();

	BakedPbrTextures d_with_ao = tex::synthesize_pbr(&maps, &prog_d, { .ao_in_albedo = 0.70f, .threads = 2 }, mem);
	defer d_with_ao.free();
	float d_lit = (float)d_with_ao.albedo_rgba[idx_lit * 4 + 0] / 255.0f;
	float d_crev = (float)d_with_ao.albedo_rgba[idx_crev * 4 + 0] / 255.0f;
	test::gt(d_lit - d_crev, 0.18f);

	// 3. Partial metal (`metal=0.5`): darkens smoothly by half the dielectric factor.
	String half_src = "material half_m = pbr(color=(0.8, 0.8, 0.8), rough=0.5, metal=0.5)\n";
	lang::Program ast_h = lang::parse_program(half_src, mem, &err)!!;
	defer ast_h.free();
	TexProgram prog_h = tex::compile_tex_program(&ast_h, kiln_tex_graph_test_helpers::first_material_expr(&ast_h), {}, mem, &err)!!;
	defer prog_h.free();

	BakedPbrTextures h_with_ao = tex::synthesize_pbr(&maps, &prog_h, { .ao_in_albedo = 0.70f, .threads = 2 }, mem);
	defer h_with_ao.free();
	float h_crev = (float)h_with_ao.albedo_rgba[idx_crev * 4 + 0] / 255.0f;
	test::gt(h_crev, d_crev + 0.05f);
	test::lt(h_crev, d_lit - 0.05f);
}

fn void test_seamless_tileable_pbr_border_continuity_and_periodic_vm()
{
	DString err;
	err.init(mem);
	defer err.free();

	// Rich tileable shader exercising wood_grain, hammered, tile_grid, height_ao, blur, and RNM detail.
	// Use gap=0.14 so mortar seams span > 2 texels at RES=64 and smooth transition across u=0/v=0 is resolved.
	String src =
		"material seamless_mix {\n"
		"    wg = wood_grain(ring_scale=6, pore_scale=24, warp=0.35, splits=0.2, seed=5)\n"
		"    tg = tile_grid(scale=4, ratio=2, stagger=0.5, gap=0.14, bevel=0.12, vary=0.25, seed=9)\n"
		"    hm = hammered(scale=6, depth=0.9, seed=13)\n"
		"    h_raw = wg.height * 0.40 + tg.height * 0.35 + hm * 0.25\n"
		"    h_soft = h_raw | blur(radius=2)\n"
		"    h_ao = height_ao(h_soft, radius=3, strength=1.2)\n"
		"    col = (wg.tone * 0.6 + tg.cell_id * tg.mask * 0.4)\n"
		"      | gradient([(0.0, \"#3a2515\"), (0.5, \"#8b5a2b\"), (1.0, \"#d4a36a\")])\n"
		"    pbr(\n"
		"        color=col,\n"
		"        rough=clamp(0.25 + 0.55 * (1.0 - hm), 0.05, 0.95),\n"
		"        metal=clamp(hm * 0.3, 0.0, 1.0),\n"
		"        ao=h_ao,\n"
		"        height=h_soft,\n"
		"        detail=wg.pores * 0.12 + fbm(8, 3) * 0.08,\n"
		"        tileable=true\n"
		"    )\n"
		"}\n";
	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();
	TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
	defer prog.free();
	test::eq(prog.tileable, true);
	test::eq(prog.uses_detail_bump, true);

	// Direct VM periodic identity check: pos=(u, 0, v) vs (u+1, 0, v+2) under tile_mode=true.
	{
		String all_noises_src =
			"material periodic_ops {\n"
			"    tg = tile_grid(scale=4, seed=1)\n"
			"    vo = voronoi(scale=4, seed=2)\n"
			"    pl = planks(scale=4, ratio=2, seed=3)\n"
			"    cr = cracks(scale=3, seed=4)\n"
			"    wg = wood_grain(ring_scale=6, pore_scale=24, seed=5)\n"
			"    s1 = perlin(4) + fbm(4, 3) + ridged(4, 3) + warped(4, 0.5)\n"
			"    s2 = worley(4) + worley_edge(4) + cell_id(4) + drips(4, 1.0)\n"
			"    s3 = brushed(4, 4, 8) + scratches(6) + fbm_aniso(4, 4, 8, 3)\n"
			"    s4 = hammered(6, 1.0) + micro_pitting(8, 0.5) + grunge(4)\n"
			"    pbr(\n"
			"        color=rgb(clamp(tg.height, 0, 1), clamp(vo.height, 0, 1), clamp(pl.height, 0, 1)),\n"
			"        rough=clamp(0.1 + 0.8 * cr.height, 0.05, 0.95),\n"
			"        metal=clamp(wg.tone, 0, 1),\n"
			"        height=(s1 + s2 + s3 + s4) * 0.05\n"
			"    )\n"
			"}\n";
		lang::Program past = lang::parse_program(all_noises_src, mem, &err)!!;
		defer past.free();
		TexProgram pprog = tex::compile_tex_program(&past, kiln_tex_graph_test_helpers::first_material_expr(&past), {}, mem, &err)!!;
		defer pprog.free();

		EvalCtx c0 = { .pos = { 0.17f, 0.0f, 0.63f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .tile_mode = true };
		EvalCtx c1 = { .pos = { 1.17f, 0.0f, 2.63f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .tile_mode = true };
		PbrSample s0 = pprog.eval(&c0);
		PbrSample s1 = pprog.eval(&c1);
		test::eq_approx(s0.albedo.x, s1.albedo.x, delta: 1e-4);
		test::eq_approx(s0.albedo.y, s1.albedo.y, delta: 1e-4);
		test::eq_approx(s0.albedo.z, s1.albedo.z, delta: 1e-4);
		test::eq_approx(s0.roughness, s1.roughness, delta: 1e-4);
		test::eq_approx(s0.metallic, s1.metallic, delta: 1e-4);
		test::eq_approx(s0.height, s1.height, delta: 1e-4);
	}

	const uint RES = 64;
	BakedPbrTextures tile_t1 = tex::synthesize_tileable_pbr(&prog, RES, { .bump_strength = 2.0f, .threads = 1 }, mem);
	defer tile_t1.free();
	BakedPbrTextures tile_t4 = tex::synthesize_tileable_pbr(&prog, RES, { .bump_strength = 2.0f, .threads = 4 }, mem);
	defer tile_t4.free();

	test::eq(tile_t1.tileable, true);
	// Bit-identical across thread counts.
	assert(mem::equals(tile_t1.albedo_rgba, tile_t4.albedo_rgba), "Tileable albedo differs across threads");
	assert(mem::equals(tile_t1.orm_rgb, tile_t4.orm_rgb), "Tileable ORM differs across threads");
	assert(mem::equals(tile_t1.normal_rgb, tile_t4.normal_rgb), "Tileable normal differs across threads");

	// Verify opposite borders transition smoothly with no seam jump across albedo, ORM, and normals.
	double bx_alb, ix_alb, by_alb, iy_alb;
	kiln_tex_graph_test_helpers::measure_seam_x(tile_t1.albedo_rgba, RES, RES, 4, 3, &bx_alb, &ix_alb);
	kiln_tex_graph_test_helpers::measure_seam_y(tile_t1.albedo_rgba, RES, RES, 4, 3, &by_alb, &iy_alb);
	test::gt(ix_alb, 0.5);
	test::lt(bx_alb, ix_alb * 1.45 + 1.5);
	test::lt(by_alb, iy_alb * 1.45 + 1.5);

	double bx_orm, ix_orm, by_orm, iy_orm;
	kiln_tex_graph_test_helpers::measure_seam_x(tile_t1.orm_rgb, RES, RES, 3, 3, &bx_orm, &ix_orm);
	kiln_tex_graph_test_helpers::measure_seam_y(tile_t1.orm_rgb, RES, RES, 3, 3, &by_orm, &iy_orm);
	test::gt(ix_orm, 0.5);
	test::lt(bx_orm, ix_orm * 1.45 + 1.5);
	test::lt(by_orm, iy_orm * 1.45 + 1.5);

	double bx_nrm, ix_nrm, by_nrm, iy_nrm;
	kiln_tex_graph_test_helpers::measure_seam_x(tile_t1.normal_rgb, RES, RES, 3, 3, &bx_nrm, &ix_nrm);
	kiln_tex_graph_test_helpers::measure_seam_y(tile_t1.normal_rgb, RES, RES, 3, 3, &by_nrm, &iy_nrm);
	test::gt(ix_nrm, 1.0);
	test::lt(bx_nrm, ix_nrm * 1.45 + 2.0);
	test::lt(by_nrm, iy_nrm * 1.45 + 2.0);

	// Exact toroidal half-tile shift invariance across ALL 64x64 pixels (moves border seam into image center).
	// Also exercises toroidal `bevel_map` alongside `blur`, `height_ao`, and wrapped Scharr RNM normals.
	BakedMaps shifted_maps;
	shifted_maps.init(RES, RES, mem);
	defer shifted_maps.free();
	shifted_maps.tile_mode = true;
	shifted_maps.bbox_size = { 1.0f, 1.0f, 1.0f };
	float inv_res = 1.0f / (float)RES;
	shifted_maps.texel_world_size = inv_res;
	uint half = RES / 2;
	for (uint y = 0; y < RES; y++)
	{
		float v = kmath::fract_f(((float)y + 0.5f) * inv_res + 0.5f);
		for (uint x = 0; x < RES; x++)
		{
			float u = kmath::fract_f(((float)x + 0.5f) * inv_res + 0.5f);
			sz idx = (sz)y * (sz)RES + (sz)x;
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
	BakedPbrTextures tile_shifted = tex::synthesize_pbr(&shifted_maps, &prog, { .bump_strength = 2.0f, .threads = 2 }, mem);
	defer tile_shifted.free();

	int max_alb_diff = 0;
	int max_orm_diff = 0;
	int max_nrm_diff = 0;
	for (uint y = 0; y < RES; y++)
	{
		uint sy = (y + half) % RES;
		for (uint x = 0; x < RES; x++)
		{
			uint sx = (x + half) % RES;
			sz i_shift = (sz)y * (sz)RES + (sz)x;
			sz i_orig = (sz)sy * (sz)RES + (sz)sx;
			for (sz c = 0; c < 3; c++)
			{
				int da = math::abs((int)tile_shifted.albedo_rgba[i_shift * 4 + c] - (int)tile_t1.albedo_rgba[i_orig * 4 + c]);
				int do_v = math::abs((int)tile_shifted.orm_rgb[i_shift * 3 + c] - (int)tile_t1.orm_rgb[i_orig * 3 + c]);
				int dn = math::abs((int)tile_shifted.normal_rgb[i_shift * 3 + c] - (int)tile_t1.normal_rgb[i_orig * 3 + c]);
				if (da > max_alb_diff) max_alb_diff = da;
				if (do_v > max_orm_diff) max_orm_diff = do_v;
				if (dn > max_nrm_diff) max_nrm_diff = dn;
			}
		}
	}
	// Difference can only come from ±1 LSB TPDF dither at distinct (x, y) pixel coords (<= 2 LSB).
	test::le(max_alb_diff, 2);
	test::le(max_orm_diff, 2);
	test::le(max_nrm_diff, 2);
}

fn void test_glb_khr_texture_transform_roundtrip_and_tileable_pipeline()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"material tiled_brass {\n"
		"    hm = hammered(scale=8, depth=0.8)\n"
		"    pbr(\n"
		"        color=metal_f0(\"brass\"),\n"
		"        rough=0.22 + 0.14 * (1 - hm),\n"
		"        metal=1.0,\n"
		"        height=hm * 0.4,\n"
		"        emissive=\"#221100\",\n"
		"        emissive_strength=0.4\n"
		"    ) | tile(scale=(2.0, 3.0), offset=(0.25, -0.5), rot=30.0)\n"
		"}\n"
		"material plain_mat = pbr(color=\"#556677\", rough=0.45, metal=0.0)\n"
		"plinth = box(1.2, 0.4, 0.8) | bevel(top_rim, 0.08, segs=1) | mat(tiled_brass)\n"
		"plain_box = box(0.6) | move(2.0, 0.0, 0.0) | mat(plain_mat)\n";

	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	mesh::MatId brass_id = ev.scene.mat_map["tiled_brass"]!!;
	TexProgram* brass_prog = ev.tex_programs.get_ref(brass_id)!!;
	test::eq(brass_prog.tileable, true);
	test::eq_approx(brass_prog.uv_scale.x, 2.0, delta: 1e-5);
	test::eq_approx(brass_prog.uv_scale.y, 3.0, delta: 1e-5);
	test::eq_approx(brass_prog.uv_offset.x, 0.25, delta: 1e-5);
	test::eq_approx(brass_prog.uv_offset.y, -0.5, delta: 1e-5);
	float expected_rot = (float)kmath::deg_to_rad(30.0);
	test::eq_approx(brass_prog.uv_rot, expected_rot, delta: 1e-5);

	// 1. Baking ONLY the tileable part skips geometry-map baking completely (cache.misses == 0).
	tex::BakeCache cache;
	cache.init(mem);
	defer cache.free();

	BakedScene tiled_baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{ .part_name = "plinth", .bake = { .res = 64, .ao_samples = 4, .threads = 2 }, .synth = { .threads = 2 } },
		&cache,
		mem)!!;
	defer tiled_baked.free();
	test::eq(cache.misses, (sz)0);
	test::eq(cache.hits, (sz)0);

	BakedPart* plinth_bp = tiled_baked.find_part("plinth")!!;
	BakedPbrTextures* plinth_tex = tiled_baked.find_texture_for(plinth_bp, brass_id);
	assert(plinth_tex != null, "Expected baked texture for tiled_brass");
	test::eq(plinth_tex.tileable, true);
	test::eq_approx(plinth_tex.uv_scale.x, 2.0, delta: 1e-5);
	test::eq_approx(plinth_tex.uv_scale.y, 3.0, delta: 1e-5);
	// World-scale box UVs generated automatically on un-UV'd tileable plinth (matches world bounds).
	test::eq(plinth_bp.tri.uvs.len(), plinth_bp.tri.positions.len());

	// Render preview with transformed + repeating UVs to verify preview sampler path.
	image::Image prev_img = preview::render_scene_image(
		&ev.scene,
		{ .view = ISO, .width = 64, .height = 64, .part_name = "plinth", .baked = &tiled_baked },
		mem)!!;
	defer prev_img.free();
	test::eq(prev_img.width, 64u);
	test::eq(prev_img.height, 64u);

	// Export transformed GLB and verify KHR_texture_transform round-trips via gltf::open.
	String tiled_glb = "/tmp/kiln_tile_transform_test.glb";
	defer (void)file::delete(tiled_glb);
	(void)glb::export_glb(&ev.scene, tiled_glb, { .part_name = "plinth", .baked = &tiled_baked })!!;

	char[] tiled_bytes = file::load(mem, tiled_glb)!!;
	defer alloc::free(mem, tiled_bytes);
	String tiled_json = kiln_tex_graph_test_helpers::extract_glb_json_chunk(tiled_bytes);
	assert(tiled_json.contains("KHR_texture_transform"), "Expected KHR_texture_transform in transformed GLB JSON");

	gltf::GltfStream tstream = gltf::open(tiled_glb)!!;
	defer tstream.close();
	test::eq(tstream.gltf.materials.len(), (sz)1);
	gltf::Material tmat = tstream.gltf.materials[0];
	gltf::TextureInfo[5] slots = {
		tmat.baseColorTexture,
		tmat.metallicRoughnessTexture,
		tmat.normalTexture,
		tmat.occlusionTexture,
		tmat.emissiveTexture,
	};
	foreach (slot : slots)
	{
		test::ge(slot.source, 0);
		test::eq_approx(slot.scale.x, 2.0, delta: 1e-4);
		test::eq_approx(slot.scale.y, 3.0, delta: 1e-4);
		test::eq_approx(slot.offset.x, 0.25, delta: 1e-4);
		test::eq_approx(slot.offset.y, -0.50, delta: 1e-4);
		test::eq_approx(slot.rotation, expected_rot, delta: 1e-4);
	}

	// 2. Non-transformed material MUST omit KHR_texture_transform from GLB.
	BakedScene plain_baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{ .part_name = "plain_box", .bake = { .res = 32, .disable_ao = true, .threads = 1 }, .synth = { .threads = 1 } },
		null,
		mem)!!;
	defer plain_baked.free();

	String plain_glb = "/tmp/kiln_plain_notransform_test.glb";
	defer (void)file::delete(plain_glb);
	(void)glb::export_glb(&ev.scene, plain_glb, { .part_name = "plain_box", .baked = &plain_baked })!!;

	char[] plain_bytes = file::load(mem, plain_glb)!!;
	defer alloc::free(mem, plain_bytes);
	String plain_json = kiln_tex_graph_test_helpers::extract_glb_json_chunk(plain_bytes);
	assert(!plain_json.contains("KHR_texture_transform"), "Non-transformed GLB must omit KHR_texture_transform");

	gltf::GltfStream pstream = gltf::open(plain_glb)!!;
	defer pstream.close();
	test::eq(pstream.gltf.materials.len(), (sz)1);
	gltf::Material pmat = pstream.gltf.materials[0];
	test::eq_approx(pmat.baseColorTexture.scale.x, 1.0, delta: 1e-5);
	test::eq_approx(pmat.baseColorTexture.scale.y, 1.0, delta: 1e-5);
	test::eq_approx(pmat.baseColorTexture.offset.x, 0.0, delta: 1e-5);
	test::eq_approx(pmat.baseColorTexture.offset.y, 0.0, delta: 1e-5);
	test::eq_approx(pmat.baseColorTexture.rotation, 0.0, delta: 1e-5);
}

fn void test_tileable_metal_f0_and_uv_transform_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"material base_gold = pbr(color=metal_f0(\"gold\"), rough=0.18, metal=1.0, height=hammered(8, 0.8))\n"
			"  | tile(scale=2.0, offset=(0.1, 0.2), rot=15)\n"
			"material derived_gold = base_gold | uv_transform(scale=(3.0, 4.0))\n"
			"material preset_tile = preset(\"oak_wood\", tileable=true, uv_scale=1.5, uv_offset=(0.0, 0.25), uv_rot=45)\n"
			"bar = box(1.0, 0.2, 0.4) | mat(derived_gold) | mat(preset_tile, faces=bottom)\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "%s", res.error);
		res.free();

		mesh::MatId dg_id = ev.scene.mat_map["derived_gold"]!!;
		TexProgram* dg = ev.tex_programs.get_ref(dg_id)!!;
		// Inherited `tileable=true`, `uv_offset`, and `uv_rot` from `base_gold`, overridden `uv_scale`.
		test::eq(dg.tileable, true);
		test::eq_approx(dg.uv_scale.x, 3.0, delta: 1e-5);
		test::eq_approx(dg.uv_scale.y, 4.0, delta: 1e-5);
		test::eq_approx(dg.uv_offset.x, 0.1, delta: 1e-5);
		test::eq_approx(dg.uv_offset.y, 0.2, delta: 1e-5);
		test::eq_approx(dg.uv_rot, (float)kmath::deg_to_rad(15.0), delta: 1e-5);

		TexProgram cloned = dg.clone(&tracker);
		test::eq(cloned.tileable, true);
		test::eq_approx(cloned.uv_scale.x, 3.0, delta: 1e-5);
		test::eq_approx(cloned.uv_rot, (float)kmath::deg_to_rad(15.0), delta: 1e-5);
		cloned.free();

		BakedScene baked = tex::bake_scene(
			&ev.scene,
			&ev.tex_programs,
			{ .bake = { .res = 32, .threads = 2 }, .synth = { .ao_in_albedo = 0.30f, .threads = 2 } },
			null,
			&tracker)!!;
		image::Image img = preview::render_scene_image(
			&ev.scene,
			{ .view = ISO, .width = 64, .height = 64, .baked = &baked },
			&tracker)!!;
		img.free();
		baked.free();
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_pattern_local_u_local_v_fields_all_patterns()
{
	DString err;
	err.init(mem);
	defer err.free();

	String src =
		"material local_uv_probe {\n"
		"    tg = tile_grid(scale=4, ratio=2, stagger=0.5, gap=0.05, bevel=0.08, vary=0.2, seed=1)\n"
		"    pl = planks(scale=4, ratio=3, stagger=0.5, gap=0.04, bevel=0.06, vary=0.2, grain=0.5, seed=2)\n"
		"    ub = uneven_bricks(scale=4, ratio=2, min_len=0.45, max_len=1.55, gap=0.05, bevel=0.08, vary=0.25, seed=3)\n"
		"    wg = weave_grid(scale=8, width=0.72, stitch=1, bevel=0.25, vary=0.15, seed=4)\n"
		"    vo = voronoi(scale=4, jitter=0.9, gap=0.05, bevel=0.08, seed=5)\n"
		"    ti = tiler(\"hex\", cols=4, rows=4, scale=0.85, jitter=0.1, seed=6)\n"
		"    sp = splatter(\"dome\", count=4, layers=3, density=0.9, scale=0.85, seed=7)\n"
		"    pbr(\n"
		"        color=rgb(tg.local_u, pl.local_v, ub.local_u),\n"
		"        rough=clamp(0.05 + 0.90 * wg.local_u, 0.05, 0.95),\n"
		"        metal=vo.local_v,\n"
		"        ao=ti.local_u,\n"
		"        height=sp.local_u + sp.local_v + tile_grid(4, 2, 0.5, 0.05, 0.08, 0.2, 1).local_v\n"
		"    )\n"
		"}\n";

	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();
	TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
	defer prog.free();

	Vec3f pos = { 0.31f, 0.0f, 0.67f };
	Vec3f nrm = { 0.0f, 1.0f, 0.0f };
	EvalCtx ctx3 = { .pos = pos, .normal = nrm, .ao = 1.0f, .tile_mode = false };
	PbrSample s3 = prog.eval(&ctx3);

	PatternSample tg3 = tex::tile_grid3(pos, nrm, 4.0f, 2.0f, 0.5f, 0.05f, 0.08f, 0.2f, 1u);
	PatternSample pl3 = tex::planks3(pos, nrm, 4.0f, 3.0f, 0.5f, 0.04f, 0.06f, 0.2f, 0.5f, 2u);
	PatternSample ub3 = tex::uneven_bricks3(pos, nrm, 4.0f, 2.0f, 0.45f, 1.55f, 0.05f, 0.08f, 0.25f, 3u);
	PatternSample wg3 = tex::weave_grid3(pos, nrm, 8.0f, 0.72f, 1, 0.25f, 0.15f, 4u);
	PatternSample vo3 = tex::voronoi3(pos, 4.0f, 0.9f, 0.05f, 0.08f, 5u);
	PatternSample ti3 = tex::tiler3(pos, nrm, HEX, 4.0f, 4.0f, 0.85f, 0.1f, 0.0f, 0.0f, 0.15f, 0.25f, 0.12f, 6u);
	PatternSample sp3 = tex::splatter3(pos, nrm, DOME, 4.0f, 3, 0.9f, 0.85f, 0.0f, 180.0f, 0.35f, 0.35f, 0.15f, 7u);

	test::eq_approx(s3.albedo.x, tg3.local_u, delta: 1e-4);
	test::eq_approx(s3.albedo.y, pl3.local_v, delta: 1e-4);
	test::eq_approx(s3.albedo.z, ub3.local_u, delta: 1e-4);
	test::eq_approx(s3.roughness, math::clamp(0.05f + 0.90f * wg3.local_u, 0.05f, 0.95f), delta: 1e-4);
	test::eq_approx(s3.metallic, vo3.local_v, delta: 1e-4);
	test::eq_approx(s3.ao, ti3.local_u, delta: 1e-4);
	test::eq_approx(s3.height, (double)(sp3.local_u + sp3.local_v + tg3.local_v), delta: 1e-4);

	// Also verify exact periodic identity for all 7 patterns under tile_mode=true.
	EvalCtx ct0 = { .pos = { 0.19f, 0.0f, 0.73f }, .normal = nrm, .ao = 1.0f, .tile_mode = true };
	EvalCtx ct1 = { .pos = { 2.19f, 0.0f, 1.73f }, .normal = nrm, .ao = 1.0f, .tile_mode = true };
	PbrSample st0 = prog.eval(&ct0);
	PbrSample st1 = prog.eval(&ct1);
	test::eq_approx(st0.albedo.x, st1.albedo.x, delta: 1e-5);
	test::eq_approx(st0.albedo.y, st1.albedo.y, delta: 1e-5);
	test::eq_approx(st0.albedo.z, st1.albedo.z, delta: 1e-5);
	test::eq_approx(st0.roughness, st1.roughness, delta: 1e-5);
	test::eq_approx(st0.metallic, st1.metallic, delta: 1e-5);
	test::eq_approx(st0.ao, st1.ao, delta: 1e-5);
	test::eq_approx(st0.height, st1.height, delta: 1e-5);
}

fn void test_upgraded_scratches_and_fibers_3d_and_tileable()
{
	DString err;
	err.init(mem);
	defer err.free();

	String src =
		"material scratches_fibers {\n"
		"    sc_def = scratches(14, seed=3)\n"
		"    sc_ex = scratches(scale=14, layers=4, length=0.60, width=0.06, waviness=0.15, angle=30, jitter=0.1, seed=7)\n"
		"    fb = fibers(scale=24, length=0.65, width=0.08, waviness=0.25, angle=15, jitter=0.2, seed=5)\n"
		"    pbr(\n"
		"        color=rgb(sc_def, sc_ex, fb),\n"
		"        rough=clamp(0.2 + 0.6 * fb, 0.05, 0.95),\n"
		"        height=sc_ex * 0.5 + fb * 0.5,\n"
		"        tileable=true\n"
		"    )\n"
		"}\n";

	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();
	TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
	defer prog.free();

	Vec3f pos = { 0.41f, 0.13f, 0.29f };
	EvalCtx c3 = { .pos = pos, .normal = { 0, 1, 0 }, .ao = 1.0f, .tile_mode = false };
	PbrSample s3 = prog.eval(&c3);
	test::eq_approx(s3.albedo.x, kmath::scratches3(pos, 14.0f, 3u), delta: 1e-5);
	test::eq_approx(s3.albedo.y, kmath::scratches3_ex(pos, 14.0f, 4, 0.60f, 0.06f, 0.15f, 30.0f, 0.1f, 7u), delta: 1e-5);
	test::eq_approx(s3.albedo.z, kmath::fibers3(pos, 24.0f, 0.65f, 0.08f, 0.25f, 15.0f, 0.2f, 5u), delta: 1e-5);

	EvalCtx ct0 = { .pos = { 0.41f, 0.0f, 0.29f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .tile_mode = true };
	EvalCtx ct1 = { .pos = { 1.41f, 0.0f, 3.29f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .tile_mode = true };
	PbrSample st0 = prog.eval(&ct0);
	PbrSample st1 = prog.eval(&ct1);
	test::eq_approx(st0.albedo.x, kmath::scratches3_tile(ct0.pos, 14.0f, 3u), delta: 1e-5);
	test::eq_approx(st0.albedo.y, kmath::scratches3_tile_ex(ct0.pos, 14.0f, 4, 0.60f, 0.06f, 0.15f, 30.0f, 0.1f, 7u), delta: 1e-5);
	test::eq_approx(st0.albedo.z, kmath::fibers3_tile(ct0.pos, 24.0f, 0.65f, 0.08f, 0.25f, 15.0f, 0.2f, 5u), delta: 1e-5);
	test::eq_approx(st0.albedo.x, st1.albedo.x, delta: 1e-5);
	test::eq_approx(st0.albedo.y, st1.albedo.y, delta: 1e-5);
	test::eq_approx(st0.albedo.z, st1.albedo.z, delta: 1e-5);

	int da, do_v, dn;
	kiln_tex_graph_test_helpers::measure_tileable_half_shift_diffs(&prog, 64, &da, &do_v, &dn, mem);
	test::le(da, 2);
	test::le(do_v, 2);
	test::le(dn, 2);
}

fn void test_uneven_bricks_and_weave_grid_compiler_and_tileable()
{
	DString err;
	err.init(mem);
	defer err.free();

	String src =
		"material stone_and_cloth {\n"
		"    ub = uneven_bricks(scale=6, ratio=2.2, min_len=0.45, max_len=1.6, gap=0.05, bevel=0.08, vary=0.3, seed=11)\n"
		"    wg = weave_grid(scale=12, width=0.72, stitch=2, bevel=0.25, vary=0.15, seed=17)\n"
		"    warped_ub = ub.height | warp(fbm(4, 2), 0.015)\n"
		"    pbr(\n"
		"        color=rgb(ub.height, ub.mask, wg.height),\n"
		"        rough=clamp(0.1 + 0.8 * wg.mask, 0.05, 0.95),\n"
		"        metal=ub.cell_id,\n"
		"        ao=wg.edge_dist,\n"
		"        height=ub.height * 0.5 + wg.height * 0.3 + warped_ub * 0.2,\n"
		"        tileable=true\n"
		"    )\n"
		"}\n";

	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();
	TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
	defer prog.free();

	Vec3f pos = { 0.23f, 0.11f, 0.58f };
	Vec3f nrm = { 0.0f, 1.0f, 0.0f };
	EvalCtx c3 = { .pos = pos, .normal = nrm, .ao = 1.0f, .tile_mode = false };
	PbrSample s3 = prog.eval(&c3);

	PatternSample ub3 = tex::uneven_bricks3(pos, nrm, 6.0f, 2.2f, 0.45f, 1.6f, 0.05f, 0.08f, 0.3f, 11u);
	PatternSample wg3 = tex::weave_grid3(pos, nrm, 12.0f, 0.72f, 2, 0.25f, 0.15f, 17u);
	test::eq_approx(s3.albedo.x, ub3.height, delta: 1e-4);
	test::eq_approx(s3.albedo.y, ub3.mask, delta: 1e-4);
	test::eq_approx(s3.albedo.z, wg3.height, delta: 1e-4);
	test::eq_approx(s3.metallic, ub3.cell_id, delta: 1e-4);
	test::eq_approx(s3.ao, wg3.edge_dist, delta: 1e-4);

	int da, do_v, dn;
	kiln_tex_graph_test_helpers::measure_tileable_half_shift_diffs(&prog, 64, &da, &do_v, &dn, mem);
	test::le(da, 2);
	test::le(do_v, 2);
	test::le(dn, 2);
}

fn void test_sdf2d_primitives_and_operators_piped_and_direct()
{
	DString err;
	err.init(mem);
	defer err.free();

	String src =
		"material sdf2d_shapes {\n"
		"    d_circ = sd_circle(r=0.30, cx=0.5, cy=0.5)\n"
		"    d_box = sd_box(w=0.45, h=0.25, round=0.04, cx=0.5, cy=0.5)\n"
		"    d_poly = sd_polygon(sides=6, r=0.28, round=0.02, rot=15, cx=0.5, cy=0.5)\n"
		"    d_cap = sd_capsule(len=0.36, r=0.08, rot=30, cx=0.5, cy=0.5)\n"
		"    d_ring = sd_ring(r=0.32, width=0.06, cx=0.5, cy=0.5)\n"
		"    d_cross = sd_cross(size=0.35, arm=0.09, round=0.01, cx=0.5, cy=0.5)\n"
		"    d_csg = d_circ | sd_smin(d_box, k=0.04) | sd_sub(sd_circle(0.10, 0.5, 0.5))\n"
		"    d_out = d_poly | sd_union(d_cap) | sd_intersect(d_cross) | sd_smax(d_ring, k=0.03) | sd_annular(r=0.03)\n"
		"    h_csg = d_csg | sd_show(bevel=0.05)\n"
		"    h_out = sd_show(d_out, bevel=0.04)\n"
		"    pbr(color=rgb(h_csg, h_out, clamp(d_ring + 0.5, 0, 1)), rough=0.4, height=h_csg, tileable=true)\n"
		"}\n";

	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();
	TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
	defer prog.free();

	Vec3f pos = { 0.58f, 0.0f, 0.44f };
	EvalCtx ctx = { .pos = pos, .normal = { 0, 1, 0 }, .ao = 1.0f, .tile_mode = true };
	PbrSample s = prog.eval(&ctx);

	Vec2f p2 = { kmath::fract_f(pos.x), kmath::fract_f(pos.z) };
	float d_circ = tex::sd2d_circle(p2, 0.30f, 0.5f, 0.5f);
	float d_box = tex::sd2d_box(p2, 0.45f, 0.25f, 0.04f, 0.5f, 0.5f);
	float d_poly = tex::sd2d_polygon(p2, 6, 0.28f, 0.02f, 15.0f, 0.5f, 0.5f);
	float d_cap = tex::sd2d_capsule(p2, 0.36f, 0.08f, 30.0f, 0.5f, 0.5f);
	float d_ring = tex::sd2d_ring(p2, 0.32f, 0.06f, 0.5f, 0.5f);
	float d_cross = tex::sd2d_cross(p2, 0.35f, 0.09f, 0.01f, 0.5f, 0.5f);
	float d_csg = tex::sd2d_sub(tex::sd2d_smin(d_circ, d_box, 0.04f), tex::sd2d_circle(p2, 0.10f, 0.5f, 0.5f));
	float d_out = tex::sd2d_annular(tex::sd2d_smax(tex::sd2d_intersect(tex::sd2d_union(d_poly, d_cap), d_cross), d_ring, 0.03f), 0.03f);
	float expected_h_csg = tex::sd2d_show(d_csg, 0.05f);
	float expected_h_out = tex::sd2d_show(d_out, 0.04f);

	test::eq_approx(s.albedo.x, expected_h_csg, delta: 1e-5);
	test::eq_approx(s.albedo.y, expected_h_out, delta: 1e-5);
	test::eq_approx(s.albedo.z, math::clamp(d_ring + 0.5f, 0.0f, 1.0f), delta: 1e-5);
	test::eq_approx(s.height, expected_h_csg, delta: 1e-5);

	// Standalone 2D SDF wraps cleanly across integer boundaries.
	EvalCtx ctx_wrap = { .pos = { pos.x + 2.0f, 0.0f, pos.z - 3.0f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .tile_mode = true };
	PbrSample sw = prog.eval(&ctx_wrap);
	test::eq_approx(sw.albedo.x, s.albedo.x, delta: 1e-5);
	test::eq_approx(sw.albedo.y, s.albedo.y, delta: 1e-5);
}

fn void test_tiler_and_splatter_builtin_and_custom_stamps_seamless()
{
	DString err;
	err.init(mem);
	defer err.free();

	String src =
		"material scatter_mix {\n"
		"    t_hex = tiler(\"hex\", cols=6, rows=6, scale=0.8, jitter=0.12, vary=0.25, bevel=0.08, seed=3)\n"
		"    s_dome = splatter(shape=\"dome\", count=6, layers=2, density=0.75, scale=0.7, seed=5)\n"
		"    t_cust = tiler(sd_box(0.55, 0.30, 0.05) | sd_show(0.06), cols=4, rows=4, scale=0.85, jitter=0.15, rot_jitter=35, seed=7)\n"
		"    s_cust = (sd_cross(0.36, 0.11, 0.02) | sd_show(0.05)) | splatter(count=6, layers=2, density=0.7, scale=0.8, seed=9)\n"
		"    inline_h = ((sd_circle(0.35) | sd_show(0.04)) | tiler(cols=4, rows=4, scale=0.8, jitter=0.1, seed=11)).height\n"
		"    pbr(\n"
		"        color=rgb(t_hex.height, s_dome.height, t_cust.height),\n"
		"        rough=clamp(0.15 + 0.70 * s_cust.height, 0.05, 0.95),\n"
		"        metal=t_cust.cell_id * t_cust.mask,\n"
		"        ao=clamp(0.5 + 0.5 * inline_h, 0, 1),\n"
		"        height=t_hex.height * 0.25 + s_dome.height * 0.25 + t_cust.height * 0.25 + s_cust.height * 0.25,\n"
		"        tileable=true\n"
		"    )\n"
		"}\n";

	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();
	TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
	defer prog.free();

	test::eq(prog.scatters.len(), (sz)3);

	// Verify built-in tiler & splatter match direct sdf2d calls and custom stamps produce non-trivial relief.
	{
		EvalCtx c3 = { .pos = { 0.33f, 0.21f, 0.57f }, .normal = { 0.577f, 0.577f, 0.577f }, .ao = 1.0f, .tile_mode = false };
		PbrSample s3 = prog.eval(&c3);
		assert(kiln_tex_graph_test_helpers::pbr_in_range(s3), "3D triplanar scatter sample out of range");
		PatternSample exp_hex3 = tex::tiler3(c3.pos, c3.normal, HEX, 6.0f, 6.0f, 0.8f, 0.12f, 0.0f, 0.0f, 0.15f, 0.25f, 0.08f, 3u);
		PatternSample exp_dome3 = tex::splatter3(c3.pos, c3.normal, DOME, 6.0f, 2, 0.75f, 0.7f, 0.0f, 180.0f, 0.35f, 0.35f, 0.15f, 5u);
		test::eq_approx(s3.albedo.x, exp_hex3.height, delta: 1e-4);
		test::eq_approx(s3.albedo.y, exp_dome3.height, delta: 1e-4);
	}

	bool saw_t_cust_hit = false;
	bool saw_s_cust_hit = false;
	bool saw_t_cust_gap = false;
	for (int iy = 0; iy < 16; iy++)
	{
		for (int ix = 0; ix < 16; ix++)
		{
			Vec3f pos = { ((float)ix + 0.5f) / 16.0f, 0.0f, ((float)iy + 0.5f) / 16.0f };
			EvalCtx c0 = { .pos = pos, .normal = { 0, 1, 0 }, .ao = 1.0f, .tile_mode = true };
			EvalCtx c1 = { .pos = { pos.x + 1.0f, 0.0f, pos.z + 2.0f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .tile_mode = true };
			PbrSample s0 = prog.eval(&c0);
			PbrSample s1 = prog.eval(&c1);

			PatternSample exp_hex = tex::tiler_tile(pos, HEX, 6.0f, 6.0f, 0.8f, 0.12f, 0.0f, 0.0f, 0.15f, 0.25f, 0.08f, 3u);
			PatternSample exp_dome = tex::splatter_tile(pos, DOME, 6.0f, 2, 0.75f, 0.7f, 0.0f, 180.0f, 0.35f, 0.35f, 0.15f, 5u);
			test::eq_approx(s0.albedo.x, exp_hex.height, delta: 1e-5);
			test::eq_approx(s0.albedo.y, exp_dome.height, delta: 1e-5);

			// Exact zero wrap error across integer shifts for both built-in and custom stamps.
			test::eq_approx(s0.albedo.z, s1.albedo.z, delta: 1e-5);
			test::eq_approx(s0.roughness, s1.roughness, delta: 1e-5);
			test::eq_approx(s0.metallic, s1.metallic, delta: 1e-5);
			test::eq_approx(s0.height, s1.height, delta: 1e-5);

			if (s0.albedo.z > 0.4f) saw_t_cust_hit = true;
			if (s0.albedo.z < 0.02f) saw_t_cust_gap = true;
			if (s0.roughness > 0.45f) saw_s_cust_hit = true;
		}
	}
	test::eq(saw_t_cust_hit, true);
	test::eq(saw_t_cust_gap, true);
	test::eq(saw_s_cust_hit, true);

	// Exact half-tile shift invariance in full PBR synthesis.
	int da, do_v, dn;
	kiln_tex_graph_test_helpers::measure_tileable_half_shift_diffs(&prog, 64, &da, &do_v, &dn, mem);
	test::le(da, 2);
	test::le(do_v, 2);
	test::le(dn, 2);

	// Unknown built-in stamp shape reports a clean compiler diagnostic.
	lang::Program bad_ast = lang::parse_program("material bad { t = tiler(\"starburst\", cols=4); pbr(height=t.height) }\n", mem, &err)!!;
	defer bad_ast.free();
	TexProgram? bad_prog = tex::compile_tex_program(&bad_ast, kiln_tex_graph_test_helpers::first_material_expr(&bad_ast), {}, mem, &err);
	test::eq(@ok(bad_prog), false);
	assert(err.str_view().contains("starburst"), "Expected unknown stamp shape diagnostic");
}

fn void test_cell_uv_scalar_color_pattern_and_plank_wood_seamless()
{
	DString err;
	err.init(mem);
	defer err.free();

	// 1. All 3 target types: scalar, color, and multi-output pattern (+ re-emission inside outer warp).
	String src =
		"material oak_planks {\n"
		"    p = planks(scale=4, ratio=2, stagger=0.5, gap=0.04, bevel=0.06, vary=0.25, grain=0.0, seed=7)\n"
		"    sc_cell = fbm(8, 3) | cell_uv(p, jitter_offset=1.0, jitter_rot=25, jitter_scale=0.15)\n"
		"    col_cell = (fbm(6, 3) | gradient([(0.0, \"#2a180a\"), (1.0, \"#d4a26a\")])) | cell_uv(p, rot=45, jitter_rot=15, jitter_offset=1.0)\n"
		"    wg = wood_grain(ring_scale=16, pore_scale=120, warp=0.4, splits=0.2, seed=11)\n"
		"      | cell_uv(p, rot=90, jitter_rot=3.0, jitter_offset=1.0, jitter_scale=0.15)\n"
		"    wg_warped = wg.tone | warp(fbm(3, 2), 0.01)\n"
		"    inline_sc = fbm(6, 2) | cell_uv(tile_grid(scale=4, ratio=1, stagger=0, gap=0.05, seed=3), jitter_offset=1.0)\n"
		"    wood_col = wg.tone | gradient([(0.0, \"#3a2210\"), (0.5, \"#7c4d25\"), (1.0, \"#c89458\")])\n"
		"    final_col = wood_col | tint(col_cell, amount=0.35)\n"
		"    pbr(\n"
		"        color=final_col,\n"
		"        rough=clamp(0.25 + 0.45 * wg.pores + 0.15 * sc_cell, 0.05, 0.95),\n"
		"        metal=clamp(wg_warped * 0.25 + inline_sc * 0.25, 0, 1),\n"
		"        height=p.height * 0.65 + wg.height * 0.35 * p.mask,\n"
		"        detail=wg.pores * 0.08 + wg.splits * 0.06,\n"
		"        tileable=true\n"
		"    )\n"
		"}\n";

	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();
	TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
	defer prog.free();

	// 2. Adjacent planks at identical local (lu, lv) MUST get distinctly different wood grain!
	String plank_probe_src =
		"material plank_probe {\n"
		"    p = planks(scale=4, ratio=2, stagger=0.0, gap=0.04, bevel=0.04, vary=0.0, grain=0.0, seed=7)\n"
		"    wg = wood_grain(ring_scale=16, pore_scale=120, warp=0.4, splits=0.2, seed=11)\n"
		"      | cell_uv(p, rot=90, jitter_rot=3.0, jitter_offset=1.0, jitter_scale=0.15)\n"
		"    sc = fbm(8, 3) | cell_uv(p, jitter_offset=1.0, jitter_rot=25)\n"
		"    cc = (fbm(6, 3) | gradient([(0.0, \"#101010\"), (1.0, \"#f0f0f0\")])) | cell_uv(p, jitter_offset=1.0)\n"
		"    pbr(color=rgb(wg.tone, sc, cc.r), rough=clamp(0.05 + 0.9 * wg.pores, 0.05, 0.95), height=wg.height, tileable=true)\n"
		"}\n";
	lang::Program past = lang::parse_program(plank_probe_src, mem, &err)!!;
	defer past.free();
	TexProgram pprog = tex::compile_tex_program(&past, kiln_tex_graph_test_helpers::first_material_expr(&past), {}, mem, &err)!!;
	defer pprog.free();

	// With scale=4, ratio=2, stagger=0: rows=4 (v step 0.25), cols=2 (u step 0.5).
	// Points (0.25, 0, 0.125) and (0.25, 0, 0.375) lie at identical local (0.5, 0.5) of two adjacent planks!
	EvalCtx p0 = { .pos = { 0.25f, 0.0f, 0.125f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .tile_mode = true };
	EvalCtx p1 = { .pos = { 0.25f, 0.0f, 0.375f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .tile_mode = true };
	PatternSample ps0 = tex::planks_tile(p0.pos, 4.0f, 2.0f, 0.0f, 0.04f, 0.04f, 0.0f, 0.0f, 7u);
	PatternSample ps1 = tex::planks_tile(p1.pos, 4.0f, 2.0f, 0.0f, 0.04f, 0.04f, 0.0f, 0.0f, 7u);
	test::eq_approx(ps0.local_u, ps1.local_u, delta: 1e-4);
	test::eq_approx(ps0.local_v, ps1.local_v, delta: 1e-4);
	test::gt((double)math::abs(ps0.cell_id - ps1.cell_id), 1e-3);

	PbrSample s_p0 = pprog.eval(&p0);
	PbrSample s_p1 = pprog.eval(&p1);
	test::gt((double)math::abs(s_p0.albedo.x - s_p1.albedo.x), 1e-3);
	test::gt((double)math::abs(s_p0.albedo.y - s_p1.albedo.y), 1e-3);
	test::gt((double)math::abs(s_p0.albedo.z - s_p1.albedo.z), 1e-3);

	// 3. Exact seamless toroidal continuity: direct VM periodic identity across integer shifts
	// AND full 64x64 half-tile shift invariance across albedo, ORM, and Scharr RNM normals.
	EvalCtx wrap_a = { .pos = { 0.005f, 0.0f, 0.995f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .tile_mode = true };
	EvalCtx wrap_b = { .pos = { 1.005f, 0.0f, 1.995f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .tile_mode = true };
	PbrSample sw_a = prog.eval(&wrap_a);
	PbrSample sw_b = prog.eval(&wrap_b);
	test::eq_approx(sw_a.albedo.x, sw_b.albedo.x, delta: 1e-5);
	test::eq_approx(sw_a.albedo.y, sw_b.albedo.y, delta: 1e-5);
	test::eq_approx(sw_a.albedo.z, sw_b.albedo.z, delta: 1e-5);
	test::eq_approx(sw_a.roughness, sw_b.roughness, delta: 1e-5);
	test::eq_approx(sw_a.height, sw_b.height, delta: 1e-5);

	int da, do_v, dn;
	kiln_tex_graph_test_helpers::measure_tileable_half_shift_diffs(&prog, 64, &da, &do_v, &dn, mem);
	test::le(da, 2);
	test::le(do_v, 2);
	test::le(dn, 2);

	// Verify within-plank continuity right across the wrapped X tile border:
	// With rows=4, cols=2, stagger=0.5, odd rows (y=16..31, y=48..63) span continuously across x=63 <-> x=0,
	// so their wrapped border step must stay smooth and match interior within-plank steps!
	BakedPbrTextures tile = tex::synthesize_tileable_pbr(&prog, 64, { .bump_strength = 2.0f, .threads = 2 }, mem);
	defer tile.free();
	double odd_wrap_x = 0.0;
	double odd_inner_x = 0.0;
	sz odd_n = 0;
	for (uint y = 18; y < 30; y++)
	{
		sz i0 = ((sz)y * 64 + 0) * 4;
		sz i63 = ((sz)y * 64 + 63) * 4;
		sz im0 = ((sz)y * 64 + 5) * 4;
		sz im1 = ((sz)y * 64 + 6) * 4;
		for (sz c = 0; c < 3; c++)
		{
			odd_wrap_x += (double)math::abs((int)tile.albedo_rgba[i0 + c] - (int)tile.albedo_rgba[i63 + c]);
			odd_inner_x += (double)math::abs((int)tile.albedo_rgba[im0 + c] - (int)tile.albedo_rgba[im1 + c]);
			odd_n++;
		}
	}
	odd_wrap_x /= (double)odd_n;
	odd_inner_x /= (double)odd_n;
	test::lt(odd_wrap_x, odd_inner_x * 2.0 + 2.5);

	// 4. Verify `vm.local_coords = true` disables `fract_f` wrap ghosts for SDFs evaluated inside `cell_uv`.
	String no_ghost_src =
		"material no_ghost {\n"
		"    p = tile_grid(scale=2, ratio=1, stagger=0, gap=0.02, bevel=0.02, vary=0, seed=1)\n"
		"    h = (sd_circle(r=0.25, cx=0.5, cy=0.5) | sd_show(0.02)) | cell_uv(p, jitter_offset=0.0, scale=2.0)\n"
		"    pbr(color=rgb(h, h, h), rough=0.5, height=h, tileable=true)\n"
		"}\n";
	lang::Program ng_ast = lang::parse_program(no_ghost_src, mem, &err)!!;
	defer ng_ast.free();
	TexProgram ng_prog = tex::compile_tex_program(&ng_ast, kiln_tex_graph_test_helpers::first_material_expr(&ng_ast), {}, mem, &err)!!;
	defer ng_prog.free();

	// With scale=2.0 in cell_uv, local_u=0.05 maps to ru=(0.05-0.5)*2+0.5 = -0.40 (outside [0,1]).
	// Without local_coords, fract(-0.40)=0.60 would falsely land INSIDE the circle (ghost)!
	// With local_coords=true, raw distance from (0.5, 0.5) is ~0.90 > 0.25, so height MUST be 0.
	EvalCtx c_center = { .pos = { 0.25f, 0.0f, 0.25f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .tile_mode = true };
	EvalCtx c_corner = { .pos = { 0.04f, 0.0f, 0.25f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .tile_mode = true };
	test::gt(ng_prog.eval(&c_center).height, 0.9f);
	test::eq_approx(ng_prog.eval(&c_corner).height, 0.0, delta: 1e-4);

	// 5. Verify direct (non-piped) `cell_uv(target, pat, ...)` matches piped `target | cell_uv(pat, ...)` across all 3 types.
	String direct_vs_pipe_src =
		"material direct_cell_uv {\n"
		"    p = planks(scale=4, ratio=2, stagger=0.5, gap=0.04, bevel=0.06, vary=0.25, grain=0.0, seed=7)\n"
		"    s_dir = cell_uv(fbm(8, 3), p, rot=30, jitter_rot=15, jitter_offset=1.0, jitter_scale=0.1, scale=1.2)\n"
		"    s_pip = fbm(8, 3) | cell_uv(p, rot=30, jitter_rot=15, jitter_offset=1.0, jitter_scale=0.1, scale=1.2)\n"
		"    c_dir = cell_uv(fbm(6, 2) | gradient([(0.0, \"#112233\"), (1.0, \"#ddeeff\")]), p, offset=0.8)\n"
		"    c_pip = (fbm(6, 2) | gradient([(0.0, \"#112233\"), (1.0, \"#ddeeff\")])) | cell_uv(p, offset=0.8)\n"
		"    w_dir = cell_uv(wood_grain(12, 80, 0.4, 0.2, 5), p, rot=90, jitter_rot=3)\n"
		"    w_pip = wood_grain(12, 80, 0.4, 0.2, 5) | cell_uv(p, rot=90, jitter_rot=3)\n"
		"    pbr(\n"
		"        color=rgb(abs(s_dir - s_pip), abs(c_dir.r - c_pip.r), abs(w_dir.tone - w_pip.tone)),\n"
		"        rough=0.5,\n"
		"        height=abs(w_dir.height - w_pip.height),\n"
		"        tileable=true\n"
		"    )\n"
		"}\n";
	lang::Program dp_ast = lang::parse_program(direct_vs_pipe_src, mem, &err)!!;
	defer dp_ast.free();
	TexProgram dp_prog = tex::compile_tex_program(&dp_ast, kiln_tex_graph_test_helpers::first_material_expr(&dp_ast), {}, mem, &err)!!;
	defer dp_prog.free();
	EvalCtx dp_ctx = { .pos = { 0.37f, 0.0f, 0.61f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .tile_mode = true };
	PbrSample dp_s = dp_prog.eval(&dp_ctx);
	test::eq_approx(dp_s.albedo.x, 0.0, delta: 1e-6);
	test::eq_approx(dp_s.albedo.y, 0.0, delta: 1e-6);
	test::eq_approx(dp_s.albedo.z, 0.0, delta: 1e-6);
	test::eq_approx(dp_s.height, 0.0, delta: 1e-6);
}

fn void test_mat_blend_clone_and_relocation_cell_uv_and_custom_scatter_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"material m_wood {\n"
			"    p = planks(scale=4, ratio=2, stagger=0.5, gap=0.04, bevel=0.05, vary=0.25, grain=0.0, seed=3)\n"
			"    wg = wood_grain(ring_scale=14, pore_scale=90, warp=0.35, splits=0.15, seed=5) | cell_uv(p, rot=90, jitter_rot=4, jitter_offset=1.0)\n"
			"    fib = fibers(scale=20, angle=0, jitter=0.3, seed=7)\n"
			"    col = wg.tone | gradient([(0.0, \"#3a2210\"), (1.0, \"#c89458\")])\n"
			"    pbr(color=col, rough=clamp(0.35 + 0.35 * wg.pores, 0.05, 0.95), height=p.height * 0.6 + wg.height * 0.3 + fib * 0.1, seed=11, tileable=true)\n"
			"}\n"
			"material m_studs {\n"
			"    sp = (sd_box(0.5, 0.3, 0.05) | sd_show(0.06)) | splatter(count=6, layers=2, scale=0.75, seed=13)\n"
			"    ub = uneven_bricks(scale=4, ratio=2, seed=17)\n"
			"    sc = scratches(scale=12, layers=3, angle=30, jitter=0.2, seed=19)\n"
			"    pbr(color=rgb(sp.height, ub.height, sc), rough=0.45, metal=sp.mask * 0.8, height=sp.height * 0.5 + ub.height * 0.5, seed=29, tileable=true)\n"
			"}\n"
			"material m_blended {\n"
			"    q = weave_grid(scale=8, stitch=1, seed=23)\n"
			"    m_wood | mat_blend(m_studs, mask=clamp(0.35 + 0.3 * q.mask, 0, 1))\n"
			"}\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "%s", res.error);
		res.free();

		mesh::MatId id_wood = ev.scene.mat_map["m_wood"]!!;
		mesh::MatId id_studs = ev.scene.mat_map["m_studs"]!!;
		mesh::MatId id_blend = ev.scene.mat_map["m_blended"]!!;
		TexProgram* p_wood = ev.tex_programs.get_ref(id_wood)!!;
		TexProgram* p_studs = ev.tex_programs.get_ref(id_studs)!!;
		TexProgram* p_blend = ev.tex_programs.get_ref(id_blend)!!;

		test::gt(p_blend.warps.len(), (sz)0);
		test::gt(p_blend.scatters.len(), (sz)0);

		// Deep clone exercises TexProgram.clone across warps & scatters.
		TexProgram cloned = p_blend.clone(&tracker);
		defer cloned.free();

		// Zero heap allocations during VM eval!
		sz alloc_before = tracker.allocated();
		EvalCtx ctx = { .pos = { 0.37f, 0.0f, 0.61f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .tile_mode = true };
		PbrSample sw = p_wood.eval(&ctx);
		PbrSample ss = p_studs.eval(&ctx);
		PbrSample sb = p_blend.eval(&ctx);
		PbrSample sc = cloned.eval(&ctx);
		test::eq(tracker.allocated(), alloc_before);

		// Verify cloned matches original bit-identically.
		test::eq_approx(sb.albedo.x, sc.albedo.x, delta: 1e-6);
		test::eq_approx(sb.albedo.y, sc.albedo.y, delta: 1e-6);
		test::eq_approx(sb.albedo.z, sc.albedo.z, delta: 1e-6);
		test::eq_approx(sb.roughness, sc.roughness, delta: 1e-6);
		test::eq_approx(sb.metallic, sc.metallic, delta: 1e-6);
		test::eq_approx(sb.height, sc.height, delta: 1e-6);

		// Verify relocated blended output matches manual lerp of independent evaluations.
		PatternSample q_s = tex::weave_grid_tile(ctx.pos, 8.0f, 0.72f, 1, 0.25f, 0.15f, 23u);
		float m = math::clamp(0.35f + 0.3f * q_s.mask, 0.0f, 1.0f);
		Vec3f exp_col = sw.albedo.lerp(ss.albedo, m);
		test::eq_approx(sb.albedo.x, exp_col.x, delta: 1e-4);
		test::eq_approx(sb.albedo.y, exp_col.y, delta: 1e-4);
		test::eq_approx(sb.albedo.z, exp_col.z, delta: 1e-4);
		test::eq_approx(sb.metallic, kmath::lerp_f(sw.metallic, ss.metallic, m), delta: 1e-4);
		test::eq_approx(sb.height, kmath::lerp_f(sw.height, ss.height, m), delta: 1e-4);

		// Verify half-tile shift invariance on the merged external material too.
		int da, do_v, dn;
		kiln_tex_graph_test_helpers::measure_tileable_half_shift_diffs(&cloned, 32, &da, &do_v, &dn, &tracker);
		test::le(da, 2);
		test::le(do_v, 2);
		test::le(dn, 2);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_sheen_and_clearcoat_fast_path_vs_textured_and_clearcoat_normal()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		BakedMaps maps = kiln_tex_graph_test_helpers::make_front_quad_maps(32, false, &tracker);
		defer maps.free();

		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"material sheen_const = pbr(color=\"#445566\", rough=0.85) | sheen(color=\"#d8ccb8\", rough=0.62)\n"
			"material sheen_var = pbr(color=\"#445566\", rough=0.85)\n"
			"  | sheen(color=\"#d8ccb8\", rough=clamp(0.45 + bx * 0.40, 0.2, 0.95), mask=smoothstep(0.1, 0.9, by))\n"
			"material cc_const = pbr(color=\"#881111\", rough=0.35, metal=0.1) | clearcoat(factor=0.85, rough=0.12)\n"
			"material cc_var = pbr(color=\"#881111\", rough=0.35, metal=0.1)\n"
			"  | clearcoat(factor=smoothstep(0.1, 0.9, bx), rough=0.06 + by * 0.30, bump=sin(x * 18.0) * 0.08)\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "%s", res.error);
		res.free();

		// 1. Constant sheen takes the zero-texture scalar fast path.
		TexProgram* p_sc = ev.tex_programs.get_ref(ev.scene.mat_map["sheen_const"]!!)!!;
		test::eq(p_sc.uses_sheen, true);
		BakedPbrTextures b_sc = tex::synthesize_pbr(&maps, p_sc, { .threads = 2 }, &tracker);
		defer b_sc.free();
		test::eq(b_sc.has_sheen, true);
		test::eq(b_sc.has_sheen_texture, false);
		test::eq(b_sc.sheen_rgba.len, (sz)0);
		test::eq_approx(b_sc.sheen_color_factor.x, 216.0 / 255.0, delta: 2e-3);
		test::eq_approx(b_sc.sheen_color_factor.y, 204.0 / 255.0, delta: 2e-3);
		test::eq_approx(b_sc.sheen_color_factor.z, 184.0 / 255.0, delta: 2e-3);
		test::eq_approx(b_sc.sheen_roughness_factor, 0.62, delta: 2e-3);

		// 2. Spatially varying sheen packs a shared RGBA sheen texture (`RGB`=color, `A`=roughness).
		TexProgram* p_sv = ev.tex_programs.get_ref(ev.scene.mat_map["sheen_var"]!!)!!;
		test::eq(p_sv.uses_sheen, true);
		BakedPbrTextures b_sv = tex::synthesize_pbr(&maps, p_sv, { .threads = 2 }, &tracker);
		defer b_sv.free();
		test::eq(b_sv.has_sheen, true);
		test::eq(b_sv.has_sheen_texture, true);
		test::eq_approx(b_sv.sheen_color_factor.x, 1.0, delta: 1e-5);
		test::eq_approx(b_sv.sheen_color_factor.y, 1.0, delta: 1e-5);
		test::eq_approx(b_sv.sheen_color_factor.z, 1.0, delta: 1e-5);
		test::eq_approx(b_sv.sheen_roughness_factor, 1.0, delta: 1e-5);
		test::eq(b_sv.sheen_rgba.len, (sz)(32 * 32 * 4));
		// On make_front_quad_maps, y=2 sits near by~0.92 (mask~1) and y=29 sits near by~0.08 (mask~0).
		sz top_o4 = ((sz)2 * 32 + 16) * 4;
		sz bot_o4 = ((sz)29 * 32 + 16) * 4;
		test::gt((int)b_sv.sheen_rgba[top_o4 + 0], 180);
		test::gt((int)b_sv.sheen_rgba[top_o4 + 3], 120);
		test::lt((int)b_sv.sheen_rgba[bot_o4 + 0], 20);
		test::lt((int)b_sv.sheen_rgba[bot_o4 + 3], 20);

		// 3. Constant clearcoat takes the zero-texture scalar fast path with no clearcoat normal map.
		TexProgram* p_cc = ev.tex_programs.get_ref(ev.scene.mat_map["cc_const"]!!)!!;
		test::eq(p_cc.uses_clearcoat, true);
		test::eq(p_cc.uses_clearcoat_bump, false);
		BakedPbrTextures b_cc = tex::synthesize_pbr(&maps, p_cc, { .threads = 2 }, &tracker);
		defer b_cc.free();
		test::eq(b_cc.has_clearcoat, true);
		test::eq(b_cc.has_clearcoat_texture, false);
		test::eq(b_cc.clearcoat_rgb.len, (sz)0);
		test::eq(b_cc.has_clearcoat_normal, false);
		test::eq(b_cc.clearcoat_normal_rgb.len, (sz)0);
		test::eq_approx(b_cc.clearcoat_factor, 0.85, delta: 2e-3);
		test::eq_approx(b_cc.clearcoat_roughness_factor, 0.12, delta: 2e-3);

		// 4. Spatially varying clearcoat + clearcoat_bump packs RG clearcoat map + tangent clearcoat normal.
		TexProgram* p_cv = ev.tex_programs.get_ref(ev.scene.mat_map["cc_var"]!!)!!;
		test::eq(p_cv.uses_clearcoat, true);
		test::eq(p_cv.uses_clearcoat_bump, true);
		BakedPbrTextures b_cv = tex::synthesize_pbr(&maps, p_cv, { .bump_strength = 2.0f, .threads = 2 }, &tracker);
		defer b_cv.free();
		test::eq(b_cv.has_clearcoat, true);
		test::eq(b_cv.has_clearcoat_texture, true);
		test::eq_approx(b_cv.clearcoat_factor, 1.0, delta: 1e-5);
		test::eq_approx(b_cv.clearcoat_roughness_factor, 1.0, delta: 1e-5);
		test::eq(b_cv.clearcoat_rgb.len, (sz)(32 * 32 * 3));
		test::eq(b_cv.has_clearcoat_normal, true);
		test::eq(b_cv.clearcoat_normal_rgb.len, (sz)(32 * 32 * 3));

		sz left_o3 = ((sz)16 * 32 + 2) * 3;
		sz right_o3 = ((sz)16 * 32 + 29) * 3;
		sz top_o3 = ((sz)2 * 32 + 16) * 3;
		sz bot_o3 = ((sz)29 * 32 + 16) * 3;
		test::lt((int)b_cv.clearcoat_rgb[left_o3 + 0], 20);
		test::gt((int)b_cv.clearcoat_rgb[right_o3 + 0], 220);
		test::gt((int)b_cv.clearcoat_rgb[top_o3 + 1], (int)b_cv.clearcoat_rgb[bot_o3 + 1] + 40);
		test::eq((int)b_cv.clearcoat_rgb[right_o3 + 2], 0);

		sz non_flat_cc = 0;
		for (sz i = 0; i < (sz)(32 * 32); i++)
		{
			int nx = (int)b_cv.clearcoat_normal_rgb[i * 3 + 0];
			int ny = (int)b_cv.clearcoat_normal_rgb[i * 3 + 1];
			if (math::abs(nx - 128) > 2 || math::abs(ny - 128) > 2) non_flat_cc++;
		}
		test::gt(non_flat_cc, (sz)100);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_ior_and_unlit_propagation_and_validation_errors()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		BakedMaps maps = kiln_tex_graph_test_helpers::make_front_quad_maps(16, false, &tracker);
		defer maps.free();

		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"material sapphire = pbr(color=\"#2244aa\", rough=0.05) | ior(1.77)\n"
			"material neon_card = pbr(color=\"#ff5500\", rough=0.80) | unlit(true)\n"
			"material default_ior = pbr(color=\"#888888\", rough=0.50) | ior(1.5)\n"
			"material flat_glass = color(\"#aaddff\") | roughness(0.05) | ior(1.77) | unlit(true)\n"
			"material blended_proc {\n"
			"    sapphire | mat_blend(neon_card, mask=0.5)\n"
			"}\n"
			"material blended_flat {\n"
			"    flat_glass | mat_blend(pbr(color=\"#333333\", rough=0.5), mask=0.5)\n"
			"}\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "%s", res.error);
		res.free();

		// 1. `ior(1.77)` propagates through TexProgram, MaterialDef, and BakedPbrTextures.
		mesh::MatId id_sap = ev.scene.mat_map["sapphire"]!!;
		TexProgram* p_sap = ev.tex_programs.get_ref(id_sap)!!;
		mesh::MaterialDef m_sap = ev.scene.material_of(id_sap);
		test::eq(p_sap.has_ior, true);
		test::eq_approx(p_sap.ior, 1.77, delta: 1e-4);
		test::eq(p_sap.unlit, false);
		test::eq(m_sap.has_ior, true);
		test::eq_approx(m_sap.ior, 1.77, delta: 1e-4);
		test::eq_approx(m_sap.effective_ior(), 1.77, delta: 1e-4);
		test::eq(m_sap.unlit, false);

		BakedPbrTextures b_sap = tex::synthesize_pbr(&maps, p_sap, { .threads = 1 }, &tracker);
		defer b_sap.free();
		test::eq(b_sap.has_ior, true);
		test::eq_approx(b_sap.ior, 1.77, delta: 1e-4);
		test::eq(b_sap.unlit, false);

		// Default IOR 1.5 suppresses `has_ior` in BakedPbrTextures to omit redundant glTF extensions.
		TexProgram* p_def_ior = ev.tex_programs.get_ref(ev.scene.mat_map["default_ior"]!!)!!;
		BakedPbrTextures b_def_ior = tex::synthesize_pbr(&maps, p_def_ior, { .threads = 1 }, &tracker);
		defer b_def_ior.free();
		test::eq(b_def_ior.has_ior, false);
		test::eq_approx(b_def_ior.ior, 1.5, delta: 1e-4);

		// 2. `unlit(true)` propagates through TexProgram, MaterialDef, and BakedPbrTextures.
		mesh::MatId id_neon = ev.scene.mat_map["neon_card"]!!;
		TexProgram* p_neon = ev.tex_programs.get_ref(id_neon)!!;
		mesh::MaterialDef m_neon = ev.scene.material_of(id_neon);
		test::eq(p_neon.unlit, true);
		test::eq(p_neon.has_ior, false);
		test::eq(m_neon.unlit, true);
		test::eq(m_neon.has_ior, false);
		test::eq_approx(m_neon.effective_ior(), 1.5, delta: 1e-4);

		BakedPbrTextures b_neon = tex::synthesize_pbr(&maps, p_neon, { .threads = 1 }, &tracker);
		defer b_neon.free();
		test::eq(b_neon.unlit, true);
		test::eq(b_neon.has_ior, false);

		// 3. Flat material modifiers populate MaterialDef and survive tex_program_from_flat.
		mesh::MatId id_flat = ev.scene.mat_map["flat_glass"]!!;
		mesh::MaterialDef m_flat = ev.scene.material_of(id_flat);
		test::eq(m_flat.has_ior, true);
		test::eq_approx(m_flat.ior, 1.77, delta: 1e-4);
		test::eq(m_flat.unlit, true);
		TexProgram p_from_flat = tex::tex_program_from_flat(m_flat, &tracker);
		defer p_from_flat.free();
		test::eq(p_from_flat.has_ior, true);
		test::eq_approx(p_from_flat.ior, 1.77, delta: 1e-4);
		test::eq(p_from_flat.unlit, true);

		// 4. `mat_blend` propagates `ior` and `unlit` from both procedural and flat inputs + clone.
		mesh::MatId id_bp = ev.scene.mat_map["blended_proc"]!!;
		TexProgram* p_bp = ev.tex_programs.get_ref(id_bp)!!;
		mesh::MaterialDef m_bp = ev.scene.material_of(id_bp);
		test::eq(p_bp.has_ior, true);
		test::eq_approx(p_bp.ior, 1.77, delta: 1e-4);
		test::eq(p_bp.unlit, true);
		test::eq(m_bp.has_ior, true);
		test::eq_approx(m_bp.ior, 1.77, delta: 1e-4);
		test::eq(m_bp.unlit, true);

		TexProgram bp_clone = p_bp.clone(&tracker);
		defer bp_clone.free();
		test::eq(bp_clone.has_ior, true);
		test::eq_approx(bp_clone.ior, 1.77, delta: 1e-4);
		test::eq(bp_clone.unlit, true);

		BakedPbrTextures b_bp = tex::synthesize_pbr(&maps, &bp_clone, { .threads = 1 }, &tracker);
		defer b_bp.free();
		test::eq(b_bp.has_ior, true);
		test::eq_approx(b_bp.ior, 1.77, delta: 1e-4);
		test::eq(b_bp.unlit, true);

		mesh::MatId id_bf = ev.scene.mat_map["blended_flat"]!!;
		TexProgram* p_bf = ev.tex_programs.get_ref(id_bf)!!;
		mesh::MaterialDef m_bf = ev.scene.material_of(id_bf);
		test::eq(p_bf.has_ior, true);
		test::eq_approx(p_bf.ior, 1.77, delta: 1e-4);
		test::eq(p_bf.unlit, true);
		test::eq(m_bf.has_ior, true);
		test::eq_approx(m_bf.ior, 1.77, delta: 1e-4);
		test::eq(m_bf.unlit, true);

		// 5. Validation errors for invalid `ior` (< 1.0 or non-constant) in both Tex-Compiler and evaluator.
		DString err;
		err.init(&tracker);
		defer err.free();

		String[4] bad_tex_ior = {
			"material b1 = pbr(color=\"#888\", ior=0.5)\n",
			"material b2 = pbr(color=\"#888\") | ior(0.95)\n",
			"material b3 = pbr(color=\"#888\", ior=1.0 + bx)\n",
			"material b4 = pbr(color=\"#888\") | ior(1.2 + fbm(4))\n",
		};
		foreach (i, src : bad_tex_ior)
		{
			err.clear();
			lang::Program ast = lang::parse_program(src, &tracker, &err)!!;
			defer ast.free();
			TexProgram? bad_p = tex::compile_tex_program(
				&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, &tracker, &err);
			test::eq(@ok(bad_p), false);
			assert(err.str_view().contains("1.0"), "Expected >= 1.0 diagnostic for: %s (got: %s)", src, err.str_view());
			if (i >= 2)
			{
				assert(err.str_view().contains("constant"), "Expected constant ior diagnostic for: %s (got: %s)", src, err.str_view());
			}

			lang::EvalResult ev_bad = ev.eval(src);
			test::eq(ev_bad.ok, false);
			assert(ev_bad.error.contains("1.0"), "Expected evaluator ior diagnostic for: %s (got: %s)", src, ev_bad.error);
			ev_bad.free();
		}

		// Flat modifier path also rejects ior < 1.0.
		lang::EvalResult flat_bad = ev.eval("material b_flat = color(\"#888\") | ior(0.5)\n");
		test::eq(flat_bad.ok, false);
		assert(flat_bad.error.contains("1.0"), "Expected flat ior >= 1.0 diagnostic (got: %s)", flat_bad.error);
		flat_bad.free();
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_anisotropy_specular_transmission_volume_dispersion_fast_path_vs_textured()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		BakedMaps maps = kiln_tex_graph_test_helpers::make_front_quad_maps(32, false, &tracker);
		defer maps.free();

		// Populate a smooth vertical thickness ramp across valid texels for peak-normalized volume tests.
		float peak_thick_in = 0.0f;
		for (uint y = 0; y < 32; y++)
		{
			float tv = 0.2f + 0.8f * ((float)y / 31.0f);
			for (uint x = 0; x < 32; x++)
			{
				sz idx = (sz)y * 32 + (sz)x;
				maps.thickness[idx] = tv;
				if (maps.valid[idx] && tv > peak_thick_in) peak_thick_in = tv;
			}
		}

		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"material aniso_const = pbr(color=metal_f0(\"steel\"), rough=0.22, metal=1.0) | anisotropy(strength=0.72, rot=45.0)\n"
			"material aniso_var = pbr(color=metal_f0(\"steel\"), rough=0.22, metal=1.0)\n"
			"  | anisotropy(strength=smoothstep(0.1, 0.9, bx), rot=by * 90.0)\n"
			"material spec_default = pbr(color=\"#556677\", rough=0.40) | specular(factor=1.0, color=\"#ffffff\")\n"
			"material spec_const = pbr(color=\"#556677\", rough=0.40) | specular(factor=0.55, color=\"#cc8866\", ior=1.6)\n"
			"material spec_var = pbr(color=\"#556677\", rough=0.40)\n"
			"  | specular(factor=smoothstep(0.1, 0.9, bx), color=rgb(0.4 + by * 0.6, 0.5, 0.8))\n"
			"material glass_const = pbr(color=\"#eef8ff\", rough=0.04, metal=0.0)\n"
			"  | transmission(factor=0.90, ior=1.52)\n"
			"  | volume(thickness=0.05, attenuation_color=\"#2080a0\", attenuation_dist=0.25)\n"
			"  | dispersion(0.18)\n"
			"material gem_var = pbr(color=\"#f0c0c8\", rough=0.04, metal=0.0)\n"
			"  | transmission(factor=smoothstep(0.1, 0.9, bx), ior=1.77, thickness=thickness * 0.40, attenuation_color=\"#b50820\", attenuation_dist=0.03, dispersion=0.28)\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "%s", res.error);
		res.free();

		// 1. Constant anisotropy takes the zero-texture scalar fast path with degrees -> radians conversion.
		TexProgram* p_ac = ev.tex_programs.get_ref(ev.scene.mat_map["aniso_const"]!!)!!;
		test::eq(p_ac.uses_anisotropy, true);
		BakedPbrTextures b_ac = tex::synthesize_pbr(&maps, p_ac, { .threads = 2 }, &tracker);
		defer b_ac.free();
		test::eq(b_ac.has_anisotropy, true);
		test::eq(b_ac.has_anisotropy_texture, false);
		test::eq(b_ac.anisotropy_rgb.len, (sz)0);
		test::eq_approx((double)b_ac.anisotropy_strength, 0.72, delta: 2e-3);
		test::eq_approx((double)b_ac.anisotropy_rotation, kmath::deg_to_rad(45.0), delta: 2e-3);

		// 2. Spatially varying anisotropy packs unit-length RG tangent direction + B strength.
		TexProgram* p_av = ev.tex_programs.get_ref(ev.scene.mat_map["aniso_var"]!!)!!;
		test::eq(p_av.uses_anisotropy, true);
		BakedPbrTextures b_av = tex::synthesize_pbr(&maps, p_av, { .threads = 2 }, &tracker);
		defer b_av.free();
		test::eq(b_av.has_anisotropy, true);
		test::eq(b_av.has_anisotropy_texture, true);
		test::eq_approx((double)b_av.anisotropy_strength, 1.0, delta: 1e-5);
		test::eq_approx((double)b_av.anisotropy_rotation, 0.0, delta: 1e-5);
		test::eq(b_av.anisotropy_rgb.len, (sz)(32 * 32 * 3));
		for (sz i = 0; i < (sz)(32 * 32); i++)
		{
			if (!maps.valid[i]) continue;
			float dx = (float)b_av.anisotropy_rgb[i * 3 + 0] / 255.0f * 2.0f - 1.0f;
			float dy = (float)b_av.anisotropy_rgb[i * 3 + 1] / 255.0f * 2.0f - 1.0f;
			float len = math::sqrt(dx * dx + dy * dy);
			test::eq_approx((double)len, 1.0, delta: 0.03);
		}
		sz left_o3 = ((sz)16 * 32 + 2) * 3;
		sz right_o3 = ((sz)16 * 32 + 29) * 3;
		sz top_o3 = ((sz)2 * 32 + 16) * 3;
		sz bot_o3 = ((sz)29 * 32 + 16) * 3;
		test::lt((int)b_av.anisotropy_rgb[left_o3 + 2], 20);
		test::gt((int)b_av.anisotropy_rgb[right_o3 + 2], 220);
		test::gt((int)b_av.anisotropy_rgb[bot_o3 + 0], 235);
		test::gt((int)b_av.anisotropy_rgb[top_o3 + 1], 235);

		// 3. Default specular (1.0, #ffffff) omits KHR_materials_specular cleanly.
		TexProgram* p_sd = ev.tex_programs.get_ref(ev.scene.mat_map["spec_default"]!!)!!;
		BakedPbrTextures b_sd = tex::synthesize_pbr(&maps, p_sd, { .threads = 2 }, &tracker);
		defer b_sd.free();
		test::eq(b_sd.has_specular, false);
		test::eq(b_sd.has_specular_texture, false);
		test::eq(b_sd.specular_rgba.len, (sz)0);

		// 4. Constant specular takes the zero-texture scalar fast path + optional ior.
		TexProgram* p_sc = ev.tex_programs.get_ref(ev.scene.mat_map["spec_const"]!!)!!;
		test::eq(p_sc.uses_specular, true);
		BakedPbrTextures b_sc = tex::synthesize_pbr(&maps, p_sc, { .threads = 2 }, &tracker);
		defer b_sc.free();
		test::eq(b_sc.has_specular, true);
		test::eq(b_sc.has_specular_texture, false);
		test::eq(b_sc.specular_rgba.len, (sz)0);
		test::eq_approx((double)b_sc.specular_factor, 0.55, delta: 2e-3);
		test::eq_approx((double)b_sc.specular_color_factor.x, 204.0 / 255.0, delta: 2e-3);
		test::eq_approx((double)b_sc.specular_color_factor.y, 136.0 / 255.0, delta: 2e-3);
		test::eq_approx((double)b_sc.specular_color_factor.z, 102.0 / 255.0, delta: 2e-3);
		test::eq(b_sc.has_ior, true);
		test::eq_approx((double)b_sc.ior, 1.6, delta: 1e-4);

		// 5. Spatially varying specular packs shared RGBA (`RGB`=specular color, `A`=specular factor).
		TexProgram* p_sv = ev.tex_programs.get_ref(ev.scene.mat_map["spec_var"]!!)!!;
		BakedPbrTextures b_sv = tex::synthesize_pbr(&maps, p_sv, { .threads = 2 }, &tracker);
		defer b_sv.free();
		test::eq(b_sv.has_specular, true);
		test::eq(b_sv.has_specular_texture, true);
		test::eq_approx((double)b_sv.specular_factor, 1.0, delta: 1e-5);
		test::eq_approx((double)b_sv.specular_color_factor.x, 1.0, delta: 1e-5);
		test::eq_approx((double)b_sv.specular_color_factor.y, 1.0, delta: 1e-5);
		test::eq_approx((double)b_sv.specular_color_factor.z, 1.0, delta: 1e-5);
		test::eq(b_sv.specular_rgba.len, (sz)(32 * 32 * 4));
		sz left_o4 = ((sz)16 * 32 + 2) * 4;
		sz right_o4 = ((sz)16 * 32 + 29) * 4;
		sz top_o4 = ((sz)2 * 32 + 16) * 4;
		sz bot_o4 = ((sz)29 * 32 + 16) * 4;
		test::lt((int)b_sv.specular_rgba[left_o4 + 3], 20);
		test::gt((int)b_sv.specular_rgba[right_o4 + 3], 220);
		test::gt((int)b_sv.specular_rgba[top_o4 + 0], 220);
		test::lt((int)b_sv.specular_rgba[bot_o4 + 0], 130);

		// 6. Constant transmission + volume + dispersion takes the zero-texture fast path without triggering thickness baking.
		TexProgram* p_gc = ev.tex_programs.get_ref(ev.scene.mat_map["glass_const"]!!)!!;
		test::eq(p_gc.uses_transmission, true);
		test::eq(p_gc.uses_volume, true);
		test::eq(p_gc.uses_thickness, false);
		BakedPbrTextures b_gc = tex::synthesize_pbr(&maps, p_gc, { .threads = 2 }, &tracker);
		defer b_gc.free();
		test::eq(b_gc.has_transmission, true);
		test::eq(b_gc.has_transmission_texture, false);
		test::eq_approx((double)b_gc.transmission_factor, 0.90, delta: 2e-3);
		test::eq(b_gc.has_volume, true);
		test::eq(b_gc.has_thickness_texture, false);
		test::eq_approx((double)b_gc.thickness_factor, 0.05, delta: 1e-4);
		test::eq_approx((double)b_gc.attenuation_distance, 0.25, delta: 1e-4);
		test::eq_approx((double)b_gc.attenuation_color.x, 32.0 / 255.0, delta: 2e-3);
		test::eq_approx((double)b_gc.attenuation_color.y, 128.0 / 255.0, delta: 2e-3);
		test::eq_approx((double)b_gc.attenuation_color.z, 160.0 / 255.0, delta: 2e-3);
		test::eq_approx((double)b_gc.dispersion, 0.18, delta: 1e-4);
		test::eq(b_gc.transmission_volume_rgb.len, (sz)0);

		// 7. Spatially varying transmission + raytraced `thickness` packs shared `transmission_volume_rgb` and peak-normalizes `thickness_factor`.
		TexProgram* p_gv = ev.tex_programs.get_ref(ev.scene.mat_map["gem_var"]!!)!!;
		test::eq(p_gv.uses_transmission, true);
		test::eq(p_gv.uses_volume, true);
		test::eq(p_gv.uses_thickness, true);
		BakedPbrTextures b_gv = tex::synthesize_pbr(&maps, p_gv, { .threads = 2 }, &tracker);
		defer b_gv.free();
		test::eq(b_gv.has_transmission, true);
		test::eq(b_gv.has_transmission_texture, true);
		test::eq_approx((double)b_gv.transmission_factor, 1.0, delta: 1e-5);
		test::eq(b_gv.has_volume, true);
		test::eq(b_gv.has_thickness_texture, true);
		test::eq_approx((double)b_gv.thickness_factor, (double)(peak_thick_in * 0.40f), delta: 2e-3);
		test::eq(b_gv.has_ior, true);
		test::eq_approx((double)b_gv.ior, 1.77, delta: 1e-4);
		test::eq_approx((double)b_gv.attenuation_distance, 0.03, delta: 1e-4);
		test::eq_approx((double)b_gv.dispersion, 0.28, delta: 1e-4);
		test::eq(b_gv.transmission_volume_rgb.len, (sz)(32 * 32 * 3));
		test::lt((int)b_gv.transmission_volume_rgb[left_o3 + 0], 20);
		test::gt((int)b_gv.transmission_volume_rgb[right_o3 + 0], 220);
		test::lt((int)b_gv.transmission_volume_rgb[top_o3 + 1], 90);
		test::gt((int)b_gv.transmission_volume_rgb[bot_o3 + 1], 220);
		test::eq((int)b_gv.transmission_volume_rgb[bot_o3 + 2], 0);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_phase2_mat_blend_propagation_and_validation_errors()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"material proc_metal = pbr(color=metal_f0(\"steel\"), rough=0.20, metal=1.0)\n"
			"  | anisotropy(strength=0.80, rot=60.0)\n"
			"  | specular(factor=0.50, color=\"#aaccff\")\n"
			"material proc_gem = pbr(color=\"#f0b8c0\", rough=0.04, metal=0.0)\n"
			"  | transmission(factor=0.80, ior=1.77, thickness=0.06, attenuation_color=\"#b50820\", attenuation_dist=0.04, dispersion=0.25)\n"
			"material flat_gem = color(\"#cceeff\") | roughness(0.05) | transmission(0.85)\n"
			"  | volume(thickness=0.08, attenuation_color=\"#105070\", attenuation_dist=0.12)\n"
			"  | dispersion(0.22) | anisotropy(0.40, 30.0) | specular(0.60, \"#ddeeff\")\n"
			"material blend_proc {\n"
			"    proc_metal | mat_blend(proc_gem, mask=0.5)\n"
			"}\n"
			"material blend_flat {\n"
			"    flat_gem | mat_blend(pbr(color=\"#333333\", rough=0.5), mask=0.5)\n"
			"}\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "%s", res.error);
		res.free();

		EvalCtx ctx = { .pos = { 0.25f, 0.50f, 0.25f }, .normal = { 0, 1, 0 }, .ao = 1.0f };

		// 1. Procedural mat_blend propagates Phase 2 flags, constants, per-texel blends, and survives clone().
		TexProgram* p_bp = ev.tex_programs.get_ref(ev.scene.mat_map["blend_proc"]!!)!!;
		test::eq(p_bp.uses_anisotropy, true);
		test::eq(p_bp.uses_specular, true);
		test::eq(p_bp.uses_transmission, true);
		test::eq(p_bp.uses_volume, true);
		test::eq(p_bp.has_attenuation, true);
		test::eq_approx((double)p_bp.attenuation_distance, 0.04, delta: 1e-4);
		test::eq_approx((double)p_bp.dispersion, 0.25, delta: 1e-4);
		test::eq(p_bp.has_ior, true);
		test::eq_approx((double)p_bp.ior, 1.77, delta: 1e-4);

		TexProgram bp_clone = p_bp.clone(&tracker);
		defer bp_clone.free();
		test::eq(bp_clone.uses_anisotropy, true);
		test::eq(bp_clone.uses_specular, true);
		test::eq(bp_clone.uses_transmission, true);
		test::eq(bp_clone.uses_volume, true);
		test::eq(bp_clone.has_attenuation, true);
		test::eq_approx((double)bp_clone.attenuation_distance, 0.04, delta: 1e-4);
		test::eq_approx((double)bp_clone.dispersion, 0.25, delta: 1e-4);

		PbrSample s_bp = bp_clone.eval(&ctx);
		assert(kiln_tex_graph_test_helpers::pbr_in_range(s_bp), "blend_proc sample invalid");
		test::eq_approx((double)s_bp.anisotropy, 0.40, delta: 1e-4);
		test::eq_approx((double)s_bp.anisotropy_rotation, kmath::deg_to_rad(30.0), delta: 1e-4);
		test::eq(s_bp.has_specular, true);
		test::eq_approx((double)s_bp.specular, 0.75, delta: 1e-4);
		test::eq_approx((double)s_bp.transmission, 0.40, delta: 1e-4);
		test::eq_approx((double)s_bp.thickness, 0.03, delta: 1e-4);

		// 2. Flat Phase 2 material propagates through mat_blend and tex_program_from_flat.
		TexProgram* p_bf = ev.tex_programs.get_ref(ev.scene.mat_map["blend_flat"]!!)!!;
		test::eq(p_bf.uses_anisotropy, true);
		test::eq(p_bf.uses_specular, true);
		test::eq(p_bf.uses_transmission, true);
		test::eq(p_bf.uses_volume, true);
		test::eq(p_bf.has_attenuation, true);
		test::eq_approx((double)p_bf.attenuation_distance, 0.12, delta: 1e-4);
		test::eq_approx((double)p_bf.dispersion, 0.22, delta: 1e-4);

		PbrSample s_bf = p_bf.eval(&ctx);
		assert(kiln_tex_graph_test_helpers::pbr_in_range(s_bf), "blend_flat sample invalid");
		test::eq_approx((double)s_bf.anisotropy, 0.20, delta: 1e-4);
		test::eq_approx((double)s_bf.anisotropy_rotation, kmath::deg_to_rad(15.0), delta: 1e-4);
		test::eq(s_bf.has_specular, true);
		test::eq_approx((double)s_bf.specular, 0.80, delta: 1e-4);
		test::eq_approx((double)s_bf.transmission, 0.425, delta: 1e-4);
		test::eq_approx((double)s_bf.thickness, 0.04, delta: 1e-4);

		mesh::MaterialDef m_flat = ev.scene.material_of(ev.scene.mat_map["flat_gem"]!!);
		TexProgram p_from_flat = tex::tex_program_from_flat(m_flat, &tracker);
		defer p_from_flat.free();
		test::eq(p_from_flat.uses_anisotropy, true);
		test::eq(p_from_flat.uses_specular, true);
		test::eq(p_from_flat.uses_transmission, true);
		test::eq(p_from_flat.uses_volume, true);
		test::eq(p_from_flat.has_attenuation, true);
		test::eq_approx((double)p_from_flat.attenuation_distance, 0.12, delta: 1e-4);
		test::eq_approx((double)p_from_flat.dispersion, 0.22, delta: 1e-4);

		// 3. Validation errors: non-positive attenuation_dist, negative dispersion, and non-constant volume/dispersion args.
		DString err;
		err.init(&tracker);
		defer err.free();

		String[7] bad_tex_cases = {
			"material e1 = pbr(color=\"#fff\", attenuation_dist=0.0)\n",
			"material e2 = pbr(color=\"#fff\") | volume(thickness=0.1, attenuation_dist=-0.2)\n",
			"material e3 = pbr(color=\"#fff\", dispersion=-0.1)\n",
			"material e4 = pbr(color=\"#fff\") | dispersion(-0.05)\n",
			"material e5 = pbr(color=\"#fff\") | volume(thickness=0.1, attenuation_color=rgb(bx, 0.5, 0.5))\n",
			"material e6 = pbr(color=\"#fff\") | transmission(factor=0.9, attenuation_dist=0.1 + bx)\n",
			"material e7 = pbr(color=\"#fff\") | dispersion(0.1 + bx)\n",
		};
		foreach (i, src : bad_tex_cases)
		{
			err.clear();
			lang::Program ast = lang::parse_program(src, &tracker, &err)!!;
			defer ast.free();
			TexProgram? bad_p = tex::compile_tex_program(
				&ast, kiln_tex_graph_test_helpers::first_material_expr(&ast), {}, &tracker, &err);
			test::eq(@ok(bad_p), false);
			String msg = err.str_view();
			if (i <= 1)
			{
				assert(msg.contains("> 0"), "Expected > 0 diagnostic for: %s (got: %s)", src, msg);
			}
			else if (i <= 3)
			{
				assert(msg.contains(">= 0"), "Expected >= 0 diagnostic for: %s (got: %s)", src, msg);
			}
			else
			{
				assert(msg.contains("constant"), "Expected constant diagnostic for: %s (got: %s)", src, msg);
			}

			lang::EvalResult ev_bad = ev.eval(src);
			test::eq(ev_bad.ok, false);
			test::gt(ev_bad.error.len, (sz)0);
			ev_bad.free();
		}

		// Flat modifiers also reject non-positive attenuation_dist and negative dispersion.
		String[3] bad_flat_cases = {
			"material f1 = color(\"#fff\") | volume(0.1, attenuation_dist=0.0)\n",
			"material f2 = color(\"#fff\") | transmission(0.9, attenuation_dist=-0.2)\n",
			"material f3 = color(\"#fff\") | dispersion(-0.1)\n",
		};
		foreach (i, src : bad_flat_cases)
		{
			lang::EvalResult flat_bad = ev.eval(src);
			test::eq(flat_bad.ok, false);
			if (i < 2)
			{
				assert(flat_bad.error.contains("> 0"), "Expected flat > 0 diagnostic for: %s (got: %s)", src, flat_bad.error);
			}
			else
			{
				assert(flat_bad.error.contains(">= 0"), "Expected flat >= 0 diagnostic for: %s (got: %s)", src, flat_bad.error);
			}
			flat_bad.free();
		}
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
