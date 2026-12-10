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

module kiln_tex_graph_test @test;

import std::io::file;
import std::math;
import image;
import image::png;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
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
	Image img = { .width = 4, .height = 4, .bit_depth = 8, .format = RGBA, .pixels = px[..] };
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
	test::eq(prog.images.len(), (sz)3);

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
