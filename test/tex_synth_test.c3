module kiln_tex_synth_test_helpers;

import std::math;
import kiln::kmath;
import kiln::lang;
import kiln::tex;

// Build a synthetic 64x64 curved/faceted UV patch with a 4px invalid gutter border.
fn BakedMaps make_synthetic_maps(uint w, uint h, Allocator allocator)
{
	BakedMaps maps;
	maps.init(w, h, allocator);
	maps.bbox_size = { 1.0f, 1.0f, 1.0f };
	maps.mesh_hash = 0x1234_5678ul;

	uint margin = 4;
	for (uint y = 0; y < h; y++)
	{
		for (uint x = 0; x < w; x++)
		{
			sz idx = (sz)y * (sz)w + (sz)x;
			if (x < margin || x >= w - margin || y < margin || y >= h - margin)
			{
				maps.valid[idx] = false;
				continue;
			}

			float fx = (float)(x - margin) / (float)(w - margin * 2 - 1);
			float fy = (float)(y - margin) / (float)(h - margin * 2 - 1);

			// Map patch onto a gently curved vertical/angled surface in Y-up space.
			float angle = (fx - 0.5f) * 1.1f;
			float px = math::sin(angle) * 0.5f;
			float py = fy;
			float pz = math::cos(angle) * 0.5f;

			Vec3f n = kmath::vec3f_safe_norm({ math::sin(angle), (fy - 0.5f) * 0.35f, math::cos(angle) });
			Vec3f t = kmath::vec3f_safe_norm({ math::cos(angle), 0.0f, -math::sin(angle) });

			maps.position[idx] = { px, py, pz };
			maps.normal[idx] = n;
			maps.tangent[idx] = { t.x, t.y, t.z, 1.0f };
			maps.bbox_norm[idx] = { fx, fy, 0.5f };
			maps.ao[idx] = 0.55f + 0.45f * fy;
			// High edge wear near horizontal border, high cavity near bottom-center.
			float edge_dist = math::min(math::min(fx, 1.0f - fx), math::min(fy, 1.0f - fy));
			maps.edge_wear[idx] = kmath::smoothstep_f(0.18f, 0.0f, edge_dist);
			maps.cavity[idx] = kmath::smoothstep_f(0.32f, 0.0f, fy) * (1.0f - math::abs(fx - 0.5f));
			maps.valid[idx] = true;
		}
	}
	return maps;
}

fn lang::ExprId parse_single_material_expr(lang::Program* prog)
{
	assert(prog.top_stmts.len() > 0, "Expected at least one statement");
	lang::Stmt* s = prog.stmt(prog.top_stmts[0]);
	if (s.kind == MATERIAL) return s.material.value;
	if (s.kind == EXPR) return s.expr.value;
	unreachable("Expected material or expr statement");
}

fn bool sample_in_valid_pbr_range(PbrSample s)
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

module kiln_tex_synth_test @test;

import std::io::file;
import std::io::path;
import std::math;
import image;
import image::png;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;
import kiln_tex_synth_test_helpers;

fn void test_preset_parsing_and_metadata()
{
	// Round-trip all 13 canonical preset ids and descriptions.
	for (int i = 0; i < PresetKind::len; i++)
	{
		PresetKind kind = PresetKind::from_ordinal(i);
		String id = kind.id();
		test::gt(id.len, (sz)0);
		test::gt(kind.summary().len, (sz)0);
		test::eq(tex::preset_description(kind), kind.summary());
		PresetKind parsed = tex::parse_preset(id)!!;
		test::eq(parsed, kind);
	}

	// Case-insensitive, hyphen-tolerant, and required aliases.
	test::eq(tex::parse_preset("RUSTED-STEEL")!!, PresetKind.RUSTED_STEEL);
	test::eq(tex::parse_preset("rust")!!, PresetKind.RUSTED_STEEL);
	test::eq(tex::parse_preset("steel")!!, PresetKind.BRUSHED_STEEL);
	test::eq(tex::parse_preset("wood")!!, PresetKind.OAK_WOOD);
	test::eq(tex::parse_preset("copper")!!, PresetKind.WEATHERED_COPPER);
	test::eq(tex::parse_preset("brick")!!, PresetKind.STONE_BRICK);
	test::eq(tex::parse_preset("cloth")!!, PresetKind.FABRIC);
	test::eq(tex::parse_preset("paint")!!, PresetKind.PAINTED_METAL);
	test::eq(tex::parse_preset("rubber")!!, PresetKind.RUBBER_TIRE);
	test::eq(tex::parse_preset("Anodized-Aluminum")!!, PresetKind.ANODIZED_ALUMINUM);
	test::eq(tex::parse_preset("Rally-Paint")!!, PresetKind.RALLY_PAINT);
	test::eq(tex::parse_preset("Cast-Iron")!!, PresetKind.CAST_IRON);
	test::eq(tex::parse_preset("Stylized-Paint")!!, PresetKind.STYLIZED_PAINT);

	test::@error(tex::parse_preset("unobtainium"), tex::UNKNOWN_PRESET);
	test::@error(tex::parse_preset(""), tex::UNKNOWN_PRESET);
}

fn void test_all_13_presets_eval_and_ranges()
{
	EvalCtx[6] contexts = {
		{ .pos = { 0.12f, 0.08f, 0.25f }, .bbox = { 0.2f, 0.05f, 0.4f }, .normal = { 0, 1, 0 }, .ao = 0.9f, .edge_wear = 0.0f, .cavity = 0.0f },
		{ .pos = { 0.47f, 0.35f, 0.61f }, .bbox = { 0.5f, 0.35f, 0.6f }, .normal = { 1, 0, 0 }, .ao = 0.8f, .edge_wear = 0.9f, .cavity = 0.0f },
		{ .pos = { 0.83f, 0.72f, 0.19f }, .bbox = { 0.8f, 0.72f, 0.2f }, .normal = { 0, 0, 1 }, .ao = 0.3f, .edge_wear = 0.0f, .cavity = 0.95f },
		{ .pos = { -0.25f, 0.51f, 0.44f }, .bbox = { 0.3f, 0.51f, 0.5f }, .normal = { 0, 1, 0 }, .ao = 0.7f, .edge_wear = 0.4f, .cavity = 0.4f },
		{ .pos = { 0.31f, 0.92f, -0.33f }, .bbox = { 0.6f, 0.92f, 0.3f }, .normal = { 0.577f, 0.577f, 0.577f }, .ao = 1.0f, .edge_wear = 0.2f, .cavity = 0.1f },
		{ .pos = { 0.66f, 0.14f, 0.82f }, .bbox = { 0.7f, 0.14f, 0.8f }, .normal = { -1, 0, 0 }, .ao = 0.4f, .edge_wear = 0.1f, .cavity = 0.8f },
	};

	for (int i = 0; i < PresetKind::len; i++)
	{
		PresetKind kind = PresetKind::from_ordinal(i);
		PresetParams params = tex::default_preset_params(kind);

		float h_min = 1e9f;
		float h_max = -1e9f;
		foreach (&ctx : contexts)
		{
			PbrSample s = tex::eval_preset(ctx, &params);
			assert(kiln_tex_synth_test_helpers::sample_in_valid_pbr_range(s), "Preset sample out of valid PBR range");
			if (s.height < h_min) h_min = s.height;
			if (s.height > h_max) h_max = s.height;
		}
		test::gt(h_max - h_min, 0.005f);
	}

	// Verify key physical responses on smart presets.
	EvalCtx clean_ctx = { .pos = { 0.2f, 0.8f, 0.3f }, .bbox = { 0.5f, 0.85f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .edge_wear = 0.0f, .cavity = 0.0f };
	EvalCtx worn_edge = { .pos = { 0.2f, 0.8f, 0.3f }, .bbox = { 0.5f, 0.85f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .edge_wear = 1.0f, .cavity = 0.0f };
	EvalCtx deep_cav  = { .pos = { 0.2f, 0.1f, 0.3f }, .bbox = { 0.5f, 0.05f, 0.5f }, .normal = { 0, 1, 0 }, .ao = 0.2f, .edge_wear = 0.0f, .cavity = 1.0f };

	// PAINTED_METAL reveals metallic steel on sharp worn edges and drops bump height.
	PresetParams pm = tex::default_preset_params(PAINTED_METAL);
	pm.wear = 0.9f;
	PbrSample pm_clean = tex::eval_preset(&clean_ctx, &pm);
	PbrSample pm_edge = tex::eval_preset(&worn_edge, &pm);
	test::lt(pm_clean.metallic, 0.2f);
	test::gt(pm_edge.metallic, 0.5f);
	test::lt(pm_edge.height, pm_clean.height);

	// RUSTED_STEEL shifts from metallic steel to matte oxide in cavities.
	PresetParams rs = tex::default_preset_params(RUSTED_STEEL);
	rs.rust = 0.85f;
	PbrSample rs_cav = tex::eval_preset(&deep_cav, &rs);
	test::gt(rs_cav.roughness, 0.70f);
	test::lt(rs_cav.metallic, 0.35f);

	// RALLY_PAINT accumulates matte road grime near lower Y (`by = 0.05`) vs upper Y (`by = 0.85`).
	PresetParams rp = tex::default_preset_params(RALLY_PAINT);
	rp.grime = 0.9f;
	PbrSample rp_top = tex::eval_preset(&clean_ctx, &rp);
	PbrSample rp_low = tex::eval_preset(&deep_cav, &rp);
	test::gt(rp_low.roughness, rp_top.roughness + 0.3f);

	// Custom base color override works.
	PresetParams custom = tex::default_preset_params(PAINTED_METAL);
	custom.has_color = true;
	custom.color = { 0.9f, 0.1f, 0.1f };
	PbrSample pc = tex::eval_preset(&clean_ctx, &custom);
	test::gt(pc.albedo.x, pc.albedo.y + 0.4f);
}

fn void test_tex_pipe_scifi_damascus_mossy_brick()
{
	// 1. Full Sci-Fi Crate Tex-Pipe shader with color and scalar bindings.
	String scifi_src =
		"material crate = pbr(color=base_col, rough=0.45, metal=0.20)\n"
		"  | panel_lines(scale=3, width=0.03, depth=0.20)\n"
		"  | stripe(axis=by, pos=0.72, width=0.12, color=orange, rough=0.32, metal=0.10, bump=0.04)\n"
		"  | layer(color=\"#a8b0b8\", rough=0.24, metal=0.94, bump=-0.05, mask=edge_wear * (0.4 + 0.6 * ridged(10)) * wear_amt)\n"
		"  | layer(color=\"#1a1714\", rough=0.92, metal=0.0, mask=cavity * (0.5 + 0.5 * fbm(8)))\n"
		"  | emissive(color=\"#00e5ff\", strength=2.6, mask=smoothstep(0.84, 0.92, by) * (1.0 - step(0.20, abs(bx - 0.5))))\n";

	TexBinding[3] bindings = {
		{ .name = "base_col", .is_color = true, .color = { 0.24f, 0.27f, 0.30f, 1.0f } },
		{ .name = "orange", .is_color = true, .color = { 0.784f, 0.294f, 0.125f, 1.0f } },
		{ .name = "wear_amt", .is_color = false, .scalar = 0.95f },
	};

	DString err;
	err.init(mem);
	defer err.free();

	lang::Program ast = lang::parse_program(scifi_src, mem, &err)!!;
	defer ast.free();

	lang::ExprId root = kiln_tex_synth_test_helpers::parse_single_material_expr(&ast);
	TexProgram prog = tex::compile_tex_program(&ast, root, bindings[..], mem, &err)!!;
	defer prog.free();
	test::eq(prog.is_procedural, true);

	// Check stripe region (`by = 0.72`) picks up bound orange color.
	EvalCtx stripe_ctx = { .pos = { 0.15f, 0.72f, 0.15f }, .bbox = { 0.2f, 0.72f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f };
	PbrSample s_stripe = prog.eval(&stripe_ctx);
	test::gt(s_stripe.albedo.x, 0.65f);
	test::lt(s_stripe.albedo.z, 0.25f);
	test::eq_approx(s_stripe.emissive_strength, 0.0, delta: 1e-4);

	// Check edge wear reveals bare metal.
	EvalCtx wear_ctx = { .pos = { 0.15f, 0.35f, 0.15f }, .bbox = { 0.2f, 0.35f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f, .edge_wear = 1.0f };
	PbrSample s_wear = prog.eval(&wear_ctx);
	test::gt(s_wear.metallic, 0.50f);

	// Check glowing strip (`by = 0.95, bx = 0.5`) emits cyan HDR light.
	EvalCtx glow_ctx = { .pos = { 0.15f, 0.95f, 0.15f }, .bbox = { 0.5f, 0.95f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f };
	PbrSample s_glow = prog.eval(&glow_ctx);
	test::gt(s_glow.emissive_strength, 2.0f);
	test::gt(s_glow.emissive.z, 0.85f);

	// 2. Damascus + Carbon Weave + Hex shader.
	String damascus_src =
		"material blade = pbr(color=\"#40454c\", rough=0.25, metal=0.95)\n"
		"  | layer(color=\"#c5cdd6\", rough=0.18, bump=0.06, mask=sin(warped(6, 0.8) * 18.0) * 0.5 + 0.5)\n"
		"  | weave(scale=24, rough_a=0.22, rough_b=0.38, metal=0.12, bump=0.14, mask=step(0.5, by))\n"
		"  | hex(scale=12, gap=0.08, bump=0.16, mask=step(0.75, by))\n";

	lang::Program ast2 = lang::parse_program(damascus_src, mem, &err)!!;
	defer ast2.free();
	TexProgram prog2 = tex::compile_tex_program(&ast2, kiln_tex_synth_test_helpers::parse_single_material_expr(&ast2), {}, mem, &err)!!;
	defer prog2.free();

	EvalCtx blade_low = { .pos = { 0.2f, 0.2f, 0.2f }, .bbox = { 0.5f, 0.2f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f };
	EvalCtx blade_top = { .pos = { 0.2f, 0.85f, 0.2f }, .bbox = { 0.5f, 0.85f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f };
	PbrSample b_low = prog2.eval(&blade_low);
	PbrSample b_top = prog2.eval(&blade_top);
	assert(kiln_tex_synth_test_helpers::sample_in_valid_pbr_range(b_low), "Damascus low invalid");
	assert(kiln_tex_synth_test_helpers::sample_in_valid_pbr_range(b_top), "Damascus top invalid");
	test::gt(b_low.metallic, 0.85f);
	test::lt(b_top.metallic, 0.5f);

	// 3. Mossy Brick shader (`bricks` + `ny` moss).
	String brick_src =
		"material wall = pbr(color=\"#777777\", rough=0.85)\n"
		"  | bricks(scale=6, mortar=0.08, color=\"#8c3b2b\", mortar_color=\"#9e988c\", rough=0.84, bump=0.22)\n"
		"  | layer(color=\"#2d4c1e\", rough=0.94, bump=0.05, mask=clamp(ny * 0.8 + cavity * 0.6, 0, 1) * (0.4 + 0.6 * fbm(6)))\n";

	lang::Program ast3 = lang::parse_program(brick_src, mem, &err)!!;
	defer ast3.free();
	TexProgram prog3 = tex::compile_tex_program(&ast3, kiln_tex_synth_test_helpers::parse_single_material_expr(&ast3), {}, mem, &err)!!;
	defer prog3.free();

	EvalCtx brick_side = { .pos = { 0.15f, 0.08f, 0.0f }, .bbox = { 0.5f, 0.5f, 0.5f }, .normal = { 0, 0, 1 }, .ao = 1.0f };
	EvalCtx brick_top  = { .pos = { 0.15f, 0.08f, 0.0f }, .bbox = { 0.5f, 0.9f, 0.5f }, .normal = { 0, 1, 0 }, .ao = 0.7f, .cavity = 0.8f };
	PbrSample s_side = prog3.eval(&brick_side);
	PbrSample s_top  = prog3.eval(&brick_top);
	// Upward-facing moss layer should be greener than red brick side face.
	test::gt(s_top.albedo.y - s_top.albedo.x, s_side.albedo.y - s_side.albedo.x);
}

fn void test_vm_all_ops_math_noise_and_alpha()
{
	String src =
		"material test_all = preset(\"brushed_steel\", scale=1.5, seed=7)\n"
		"  | checker(scale=4, color_a=(0.8, 0.2, 0.1), color_b=\"#123\", bump=0.05, mask=0.5)\n"
		"  | bump(amount=0.08 * (perlin(4) + worley(5) + worley_edge(5) + brushed(4, 24, 24) + scratches(8)) * 0.2)\n"
		"  | coat(color=(u, v, 0.5), rough=clamp(lerp(0.1, 0.9, mix(0.2, 0.8, fract(x + 1.25))), 0.05, 0.95),\n"
		"         mask=(by > 0.2 and not (bx < 0.1) || (cavity >= 0.5 && ao <= 1.0)) ? (floor(1.8) + ceil(0.2) - abs(-1.0) - sqrt(4.0) + pow(2.0, 0.0) + min(1.0, max(0.0, cos(0.0))) - 1.0) * 0.5 : 0.0)\n"
		"  | alpha(value=0.65, mask=by > 0.5 ? 1.0 : 0.0)\n";

	DString err;
	err.init(mem);
	defer err.free();

	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();
	TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_synth_test_helpers::parse_single_material_expr(&ast), {}, mem, &err)!!;
	defer prog.free();

	EvalCtx low = { .pos = { 0.3f, 0.2f, 0.1f }, .bbox = { 0.4f, 0.3f, 0.5f }, .normal = { 0, 1, 0 }, .ao = 0.9f, .u = 0.25f, .v = 0.75f };
	EvalCtx high = { .pos = { 0.3f, 0.8f, 0.1f }, .bbox = { 0.4f, 0.8f, 0.5f }, .normal = { 0, 1, 0 }, .ao = 0.9f, .u = 0.25f, .v = 0.75f };

	PbrSample s_low = prog.eval(&low);
	PbrSample s_high = prog.eval(&high);
	assert(kiln_tex_synth_test_helpers::sample_in_valid_pbr_range(s_low), "low sample invalid");
	assert(kiln_tex_synth_test_helpers::sample_in_valid_pbr_range(s_high), "high sample invalid");
	test::eq_approx(s_low.alpha, 1.0, delta: 1e-4);
	test::eq_approx(s_high.alpha, 0.65, delta: 1e-4);

	// Verify division-by-zero, negative sqrt, modulo, and short-circuit ternary safety.
	String safe_src =
		"material safe = pbr(color=\"#888888\", rough=clamp((x % 0.5) + (0.0 ? (1.0 / 0.0) : 0.25) + sqrt(-4.0) + (1.0 / 0.0), 0.1, 0.9))\n";
	lang::Program safe_ast = lang::parse_program(safe_src, mem, &err)!!;
	defer safe_ast.free();
	TexProgram safe_prog = tex::compile_tex_program(&safe_ast, kiln_tex_synth_test_helpers::parse_single_material_expr(&safe_ast), {}, mem, &err)!!;
	defer safe_prog.free();
	EvalCtx neg_ctx = { .pos = { -0.1f, 0.0f, 0.0f }, .normal = { 0, 1, 0 }, .ao = 1.0f };
	PbrSample s_safe = safe_prog.eval(&neg_ctx);
	assert(kiln_tex_synth_test_helpers::sample_in_valid_pbr_range(s_safe), "safe expr sample invalid");
	// (-0.1 % 0.5) = 0.4 + 0.25 = 0.65
	test::eq_approx(s_safe.roughness, 0.65, delta: 1e-3);
}

fn void test_all_13_presets_synthesize_non_flat_normals()
{
	BakedMaps maps = kiln_tex_synth_test_helpers::make_synthetic_maps(24, 24, mem);
	defer maps.free();

	for (int i = 0; i < PresetKind::len; i++)
	{
		PresetKind kind = PresetKind::from_ordinal(i);
		TexProgram prog = tex::tex_program_from_preset(tex::default_preset_params(kind), mem);
		defer prog.free();

		BakedPbrTextures out = tex::synthesize_pbr(&maps, &prog, { .threads = 2 }, mem);
		defer out.free();

		uint r_min = 255;
		uint r_max = 0;
		uint g_min = 255;
		uint g_max = 0;
		for (sz idx = 0; idx < 24 * 24; idx++)
		{
			if (!maps.valid[idx]) continue;
			uint nr = (uint)out.normal_rgb[idx * 3 + 0];
			uint ng = (uint)out.normal_rgb[idx * 3 + 1];
			uint nb = (uint)out.normal_rgb[idx * 3 + 2];
			test::gt(nb, 128u);
			if (nr < r_min) r_min = nr;
			if (nr > r_max) r_max = nr;
			if (ng < g_min) g_min = ng;
			if (ng > g_max) g_max = ng;
		}
		assert((r_max - r_min) > 2 || (g_max - g_min) > 2, "Preset normal map should not be flat");
	}
}

fn void test_synthesize_64x64_determinism_channels_and_png_io()
{
	BakedMaps maps = kiln_tex_synth_test_helpers::make_synthetic_maps(64, 64, mem);
	defer maps.free();

	// 1. Procedural shader with normal bumps, ORM variation, emissive, and alpha.
	String src =
		"material crate = pbr(color=\"#3a424d\", rough=0.45, metal=0.20)\n"
		"  | panel_lines(scale=4, width=0.03, depth=0.22)\n"
		"  | stripe(axis=by, pos=0.65, width=0.14, color=\"#e05820\", rough=0.30, bump=0.06)\n"
		"  | layer(color=\"#b8c0c8\", rough=0.20, metal=0.95, bump=-0.05, mask=edge_wear * ridged(10))\n"
		"  | emissive(color=\"#00e5ff\", strength=2.5, mask=smoothstep(0.80, 0.90, by))\n"
		"  | alpha(value=0.75, mask=step(0.88, bx))\n";

	DString err;
	err.init(mem);
	defer err.free();
	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();
	TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_synth_test_helpers::parse_single_material_expr(&ast), {}, mem, &err)!!;
	defer prog.free();

	BakedPbrTextures tex_t1 = tex::synthesize_pbr(&maps, &prog, { .bump_strength = 1.0f, .gutter_px = 6, .threads = 1 }, mem);
	defer tex_t1.free();

	BakedPbrTextures tex_t4 = tex::synthesize_pbr(&maps, &prog, { .bump_strength = 1.0f, .gutter_px = 6, .threads = 4 }, mem);
	defer tex_t4.free();

	// Bit-identical across single-threaded and 4-threaded execution!
	test::eq(tex_t1.has_alpha, true);
	test::eq(tex_t1.has_emissive, true);
	test::gt(tex_t1.emissive_strength, 1.5f);
	test::eq(tex_t4.has_alpha, tex_t1.has_alpha);
	test::eq(tex_t4.has_emissive, tex_t1.has_emissive);
	test::eq(tex_t4.emissive_strength, tex_t1.emissive_strength);
	assert(mem::equals(tex_t1.albedo_rgba, tex_t4.albedo_rgba), "albedo_rgba differs between 1 and 4 threads");
	assert(mem::equals(tex_t1.orm_rgb, tex_t4.orm_rgb), "orm_rgb differs between 1 and 4 threads");
	assert(mem::equals(tex_t1.normal_rgb, tex_t4.normal_rgb), "normal_rgb differs between 1 and 4 threads");
	assert(mem::equals(tex_t1.emissive_rgb, tex_t4.emissive_rgb), "emissive_rgb differs between 1 and 4 threads");

	// Verify non-flat normal map: variation in R and G around 128, and B > 128 on all valid texels.
	uint r_min = 255;
	uint r_max = 0;
	uint g_min = 255;
	uint g_max = 0;
	uint ao_min = 255;
	uint ao_max = 0;
	uint rough_min = 255;
	uint rough_max = 0;
	uint metal_max = 0;
	for (sz idx = 0; idx < 64 * 64; idx++)
	{
		if (!maps.valid[idx]) continue;
		sz o3 = idx * 3;
		uint nr = (uint)tex_t1.normal_rgb[o3 + 0];
		uint ng = (uint)tex_t1.normal_rgb[o3 + 1];
		uint nb = (uint)tex_t1.normal_rgb[o3 + 2];
		test::gt(nb, 128u);
		if (nr < r_min) r_min = nr;
		if (nr > r_max) r_max = nr;
		if (ng < g_min) g_min = ng;
		if (ng > g_max) g_max = ng;

		uint ao_u8 = (uint)tex_t1.orm_rgb[o3 + 0];
		uint ro_u8 = (uint)tex_t1.orm_rgb[o3 + 1];
		uint me_u8 = (uint)tex_t1.orm_rgb[o3 + 2];
		if (ao_u8 < ao_min) ao_min = ao_u8;
		if (ao_u8 > ao_max) ao_max = ao_u8;
		if (ro_u8 < rough_min) rough_min = ro_u8;
		if (ro_u8 > rough_max) rough_max = ro_u8;
		if (me_u8 > metal_max) metal_max = me_u8;
	}
	test::lt(r_min, 124u);
	test::gt(r_max, 132u);
	test::lt(g_min, 124u);
	test::gt(g_max, 132u);
	test::gt(ao_max - ao_min, 40u);
	test::gt(rough_max - rough_min, 30u);
	test::gt(metal_max, 120u);

	// Verify gutter dilation filled an adjacent invalid border pixel (3, 32) with non-black albedo.
	sz gutter_idx = 32 * 64 + 3;
	test::eq(maps.valid[gutter_idx], false);
	uint g_sum = (uint)tex_t1.albedo_rgba[gutter_idx * 4 + 0]
		+ (uint)tex_t1.albedo_rgba[gutter_idx * 4 + 1]
		+ (uint)tex_t1.albedo_rgba[gutter_idx * 4 + 2];
	test::gt(g_sum, 30u);

	// 2. Non-emissive opaque flat material keeps flags false and produces flat [128, 128, 255] normals.
	MaterialDef flat_mat = mesh::default_material();
	flat_mat.roughness = 0.40f;
	flat_mat.metallic = 0.80f;
	TexProgram flat_prog = tex::tex_program_from_flat(flat_mat, mem);
	defer flat_prog.free();

	BakedPbrTextures flat_tex = tex::synthesize_pbr(&maps, &flat_prog, { .threads = 2 }, mem);
	defer flat_tex.free();
	test::eq(flat_tex.has_alpha, false);
	test::eq(flat_tex.has_emissive, false);
	test::eq(flat_tex.emissive_rgb.len, (sz)0);
	sz center_idx = 32 * 64 + 32;
	test::eq(flat_tex.normal_rgb[center_idx * 3 + 0], (char)128);
	test::eq(flat_tex.normal_rgb[center_idx * 3 + 1], (char)128);
	test::eq(flat_tex.normal_rgb[center_idx * 3 + 2], (char)255);
	test::eq_approx((double)flat_tex.orm_rgb[center_idx * 3 + 1] / 255.0, 0.40, delta: 0.02);
	test::eq_approx((double)flat_tex.orm_rgb[center_idx * 3 + 2] / 255.0, 0.80, delta: 0.02);

	// 3. PNG round-trip via write_pbr_maps_dir + image::png::load_file.
	String tmp_dir = "/tmp/kiln-tex-synth-png-test";
	defer
	{
		(void)file::delete("/tmp/kiln-tex-synth-png-test/crate_albedo.png");
		(void)file::delete("/tmp/kiln-tex-synth-png-test/crate_orm.png");
		(void)file::delete("/tmp/kiln-tex-synth-png-test/crate_normal.png");
		(void)file::delete("/tmp/kiln-tex-synth-png-test/crate_emissive.png");
		(void)path::rmdir(tmp_dir);
	};

	tex::write_pbr_maps_dir(&tex_t1, tmp_dir, "crate_")!!;

	Image img_albedo = image::png::load_file("/tmp/kiln-tex-synth-png-test/crate_albedo.png", mem)!!;
	defer img_albedo.free();
	test::eq(img_albedo.width, 64u);
	test::eq(img_albedo.height, 64u);
	test::eq(img_albedo.format, PixelFormat.RGBA);
	assert(mem::equals(img_albedo.pixels, tex_t1.albedo_rgba), "albedo PNG mismatch");

	Image img_orm = image::png::load_file("/tmp/kiln-tex-synth-png-test/crate_orm.png", mem)!!;
	defer img_orm.free();
	test::eq(img_orm.format, PixelFormat.RGB);
	assert(mem::equals(img_orm.pixels, tex_t1.orm_rgb), "orm PNG mismatch");

	Image img_normal = image::png::load_file("/tmp/kiln-tex-synth-png-test/crate_normal.png", mem)!!;
	defer img_normal.free();
	test::eq(img_normal.format, PixelFormat.RGB);
	assert(mem::equals(img_normal.pixels, tex_t1.normal_rgb), "normal PNG mismatch");

	Image img_emit = image::png::load_file("/tmp/kiln-tex-synth-png-test/crate_emissive.png", mem)!!;
	defer img_emit.free();
	test::eq(img_emit.format, PixelFormat.RGB);
	assert(mem::equals(img_emit.pixels, tex_t1.emissive_rgb), "emissive PNG mismatch");

	// Non-emissive textures should not write an emissive PNG file.
	String flat_dir = "/tmp/kiln-tex-synth-flat-png-test";
	defer
	{
		(void)file::delete("/tmp/kiln-tex-synth-flat-png-test/albedo.png");
		(void)file::delete("/tmp/kiln-tex-synth-flat-png-test/orm.png");
		(void)file::delete("/tmp/kiln-tex-synth-flat-png-test/normal.png");
		(void)file::delete("/tmp/kiln-tex-synth-flat-png-test/emissive.png");
		(void)path::rmdir(flat_dir);
	};
	tex::write_pbr_maps_dir(&flat_tex, flat_dir)!!;
	assert(!file::exists("/tmp/kiln-tex-synth-flat-png-test/emissive.png"), "Non-emissive export should omit emissive.png");
}

fn void test_zero_leaks_under_tracking_allocator()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	DString err;
	err.init(&tracker);

	// 1. Valid compile, clone, and multi-threaded synthesis.
	String good_src =
		"material m = preset(\"rusted_steel\", rust=0.7, wear=0.5, scale=1.2)\n"
		"  | stripe(axis=by, pos=0.5, width=0.1, color=\"#ff6600\")\n"
		"  | emissive(color=\"#44ffaa\", strength=1.8, mask=step(0.9, by))\n";

	lang::Program ast = lang::parse_program(good_src, &tracker, &err)!!;
	TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_synth_test_helpers::parse_single_material_expr(&ast), {}, &tracker, &err)!!;
	TexProgram cloned = prog.clone(&tracker);

	BakedMaps maps = kiln_tex_synth_test_helpers::make_synthetic_maps(32, 32, &tracker);
	BakedPbrTextures out = tex::synthesize_pbr(&maps, &cloned, { .threads = 4 }, &tracker);
	out.free();
	maps.free();
	cloned.free();
	prog.free();
	ast.free();

	// 2. Preset & flat wrappers.
	TexProgram p_prog = tex::tex_program_from_preset(tex::default_preset_params(OAK_WOOD), &tracker);
	p_prog.free();
	TexProgram f_prog = tex::tex_program_from_flat(mesh::default_material(), &tracker);
	f_prog.free();

	// 3. Compile error paths must not leak any bytecode or layer allocations.
	TexBinding[2] err_bindings = {
		{ .name = "col_var", .is_color = true, .color = { 1, 0, 0, 1 } },
		{ .name = "num_var", .is_color = false, .scalar = 0.5f },
	};
	String[10] bad_sources = {
		"material e1 = preset(\"does_not_exist\")",
		"material e2 = pbr(color=\"#nothex\")",
		"material e3 = pbr(color=\"#888\") | unknown_stage(scale=2)",
		"material e4 = pbr(color=\"#888\") | layer(mask=missing_var + 1)",
		"material e5 = pbr(color=\"#888\") | stripe(axis=bad_axis)",
		"material e6 = pbr(color=\"#888\") | layer(mask=sin(1, 2))",
		"material e7 = pbr(color=num_var)",
		"material e8 = pbr(rough=col_var)",
		"material e9 = pbr(color=(1, 2))",
		"material e10 = pbr(bogus_kwarg=1)",
	};

	foreach (src : bad_sources)
	{
		lang::Program bad_ast = lang::parse_program(src, &tracker, &err)!!;
		TexProgram? res = tex::compile_tex_program(&bad_ast, kiln_tex_synth_test_helpers::parse_single_material_expr(&bad_ast), err_bindings[..], &tracker, &err);
		assert(!@ok(res), "Expected TEX_COMPILE_ERROR for invalid shader");
		test::gt(err.len(), (sz)0);
		bad_ast.free();
	}

	err.free();

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_vm_curvature_drips_cell_id_and_vary()
{
	DString err;
	err.init(mem);
	defer err.free();

	// 1. `curvature` and `curv` alias bind directly to `ctx.curvature` in [-1, 1].
	{
		String src =
			"material m = pbr(color=\"#808080\",\n"
			"  rough=clamp(0.5 - curvature * 0.3, 0.05, 0.95),\n"
			"  metal=clamp(curv, 0, 1))\n";
		lang::Program ast = lang::parse_program(src, mem, &err)!!;
		defer ast.free();
		TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_synth_test_helpers::parse_single_material_expr(&ast), {}, mem, &err)!!;
		defer prog.free();
		test::eq(prog.is_procedural, true);

		EvalCtx pos_c = { .pos = { 0.1f, 0.2f, 0.3f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .curvature = 0.8f };
		EvalCtx zero_c = { .pos = { 0.1f, 0.2f, 0.3f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .curvature = 0.0f };
		EvalCtx neg_c = { .pos = { 0.1f, 0.2f, 0.3f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .curvature = -0.8f };

		PbrSample sp = prog.eval(&pos_c);
		PbrSample s0 = prog.eval(&zero_c);
		PbrSample sn = prog.eval(&neg_c);
		test::eq_approx(sp.roughness, 0.26, delta: 1e-4);
		test::eq_approx(sp.metallic, 0.80, delta: 1e-4);
		test::eq_approx(s0.roughness, 0.50, delta: 1e-4);
		test::eq_approx(s0.metallic, 0.00, delta: 1e-4);
		test::eq_approx(sn.roughness, 0.74, delta: 1e-4);
		test::eq_approx(sn.metallic, 0.00, delta: 1e-4);
	}

	// 2. `drips()` with 0, 1, 2, and 3 positional arguments matches `kmath::drips3`.
	{
		String[4] drip_srcs = {
			"material d0 = pbr(color=\"#808080\", height=drips())",
			"material d1 = pbr(color=\"#808080\", height=drips(6.0))",
			"material d2 = pbr(color=\"#808080\", height=drips(6.0, 1.5))",
			"material d3 = pbr(color=\"#808080\", height=drips(6.0, 1.5, 11))",
		};
		EvalCtx ctx = { .pos = { 0.37f, 0.42f, 0.19f }, .normal = { 0, 0, 1 }, .ao = 1.0f };
		float[4] expected = {
			kmath::drips3(ctx.pos, 4.0f, 1.0f, 0u),
			kmath::drips3(ctx.pos, 6.0f, 1.0f, 0u),
			kmath::drips3(ctx.pos, 6.0f, 1.5f, 0u),
			kmath::drips3(ctx.pos, 6.0f, 1.5f, 11u),
		};
		for (sz i = 0; i < 4; i++)
		{
			lang::Program ast = lang::parse_program(drip_srcs[i], mem, &err)!!;
			defer ast.free();
			TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_synth_test_helpers::parse_single_material_expr(&ast), {}, mem, &err)!!;
			defer prog.free();
			float got = prog.eval(&ctx).height;
			test::ge(got, 0.0f);
			test::le(got, 1.0f);
			test::eq_approx(got, expected[i], delta: 1e-5);
		}
	}

	// 3. `cell_id()` with 0, 1, and 2 positional arguments matches `kmath::worley_cell3(...).y`.
	{
		String[3] cell_srcs = {
			"material c0 = pbr(color=\"#808080\", height=cell_id())",
			"material c1 = pbr(color=\"#808080\", height=cell_id(5.0))",
			"material c2 = pbr(color=\"#808080\", height=cell_id(5.0, 17))",
		};
		EvalCtx ctx = { .pos = { 0.31f, 0.57f, 0.23f }, .normal = { 0, 1, 0 }, .ao = 1.0f };
		float[3] expected = {
			kmath::worley_cell3(ctx.pos * 4.0f, 0u).y,
			kmath::worley_cell3(ctx.pos * 5.0f, 0u).y,
			kmath::worley_cell3(ctx.pos * 5.0f, 17u).y,
		};
		for (sz i = 0; i < 3; i++)
		{
			lang::Program ast = lang::parse_program(cell_srcs[i], mem, &err)!!;
			defer ast.free();
			TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_synth_test_helpers::parse_single_material_expr(&ast), {}, mem, &err)!!;
			defer prog.free();
			float got = prog.eval(&ctx).height;
			test::ge(got, 0.0f);
			test::le(got, 1.0f);
			test::eq_approx(got, expected[i], delta: 1e-5);
		}
	}

	// 4. `bricks(vary=...)`: vary=0 gives uniform hue across blocks; vary=0.25 gives strong per-block variation.
	{
		String uniform_src =
			"material b0 = pbr(color=\"#555555\")\n"
			"  | bricks(scale=4, mortar=0.06, color=\"#905040\", rough=0.72, bump=0.20, vary=0.0)\n";
		String varied_src =
			"material b1 = pbr(color=\"#555555\")\n"
			"  | bricks(scale=4, mortar=0.06, color=\"#905040\", rough=0.72, bump=0.20, vary=0.25)\n";
		String default_src =
			"material b2 = pbr(color=\"#555555\")\n"
			"  | bricks(scale=4, mortar=0.06, color=\"#905040\", rough=0.72, bump=0.20)\n";

		lang::Program ast0 = lang::parse_program(uniform_src, mem, &err)!!;
		defer ast0.free();
		TexProgram p0 = tex::compile_tex_program(&ast0, kiln_tex_synth_test_helpers::parse_single_material_expr(&ast0), {}, mem, &err)!!;
		defer p0.free();

		lang::Program ast1 = lang::parse_program(varied_src, mem, &err)!!;
		defer ast1.free();
		TexProgram p1 = tex::compile_tex_program(&ast1, kiln_tex_synth_test_helpers::parse_single_material_expr(&ast1), {}, mem, &err)!!;
		defer p1.free();

		lang::Program ast2 = lang::parse_program(default_src, mem, &err)!!;
		defer ast2.free();
		TexProgram p2 = tex::compile_tex_program(&ast2, kiln_tex_synth_test_helpers::parse_single_material_expr(&ast2), {}, mem, &err)!!;
		defer p2.free();

		float ratio0_min = 1e9f;
		float ratio0_max = -1e9f;
		float ratio1_min = 1e9f;
		float ratio1_max = -1e9f;
		float ratio2_min = 1e9f;
		float ratio2_max = -1e9f;
		float r1_min = 1e9f;
		float r1_max = -1e9f;
		float h1_min = 1e9f;
		float h1_max = -1e9f;

		for (int row = 0; row < 4; row++)
		{
			float offset = ((row & 1) != 0) ? 0.5f : 0.0f;
			for (int col = 0; col < 4; col++)
			{
				float px = ((float)col + 0.5f - offset) / 2.0f;
				float py = ((float)row + 0.5f) / 4.0f;
				EvalCtx c = { .pos = { px, py, 0.0f }, .normal = { 0, 0, 1 }, .ao = 1.0f };

				PbrSample s0 = p0.eval(&c);
				PbrSample s1 = p1.eval(&c);
				PbrSample s2 = p2.eval(&c);

				float r0 = s0.albedo.x / math::max(1e-4f, s0.albedo.z);
				float r1 = s1.albedo.x / math::max(1e-4f, s1.albedo.z);
				float r2 = s2.albedo.x / math::max(1e-4f, s2.albedo.z);
				if (r0 < ratio0_min) ratio0_min = r0;
				if (r0 > ratio0_max) ratio0_max = r0;
				if (r1 < ratio1_min) ratio1_min = r1;
				if (r1 > ratio1_max) ratio1_max = r1;
				if (r2 < ratio2_min) ratio2_min = r2;
				if (r2 > ratio2_max) ratio2_max = r2;
				if (s1.roughness < r1_min) r1_min = s1.roughness;
				if (s1.roughness > r1_max) r1_max = s1.roughness;
				if (s1.height < h1_min) h1_min = s1.height;
				if (s1.height > h1_max) h1_max = s1.height;
			}
		}

		test::lt(ratio0_max - ratio0_min, 1e-3f);
		test::gt(ratio1_max - ratio1_min, 0.25f);
		test::gt(ratio2_max - ratio2_min, 0.06f);
		test::gt(r1_max - r1_min, 0.15f);
		test::gt(h1_max - h1_min, 0.02f);
	}

	// 5. `panel_lines(vary=...)`: vary=0 preserves uniform panel interiors; vary>0 modulates per panel.
	{
		String uniform_src =
			"material p0 = pbr(color=\"#606870\", rough=0.45)\n"
			"  | panel_lines(scale=3, width=0.02, vary=0.0)\n";
		String varied_src =
			"material p1 = pbr(color=\"#606870\", rough=0.45)\n"
			"  | panel_lines(scale=3, width=0.02, vary=0.20)\n";
		String default_src =
			"material p2 = pbr(color=\"#606870\", rough=0.45)\n"
			"  | panel_lines(scale=3, width=0.02)\n";

		lang::Program ast0 = lang::parse_program(uniform_src, mem, &err)!!;
		defer ast0.free();
		TexProgram p0 = tex::compile_tex_program(&ast0, kiln_tex_synth_test_helpers::parse_single_material_expr(&ast0), {}, mem, &err)!!;
		defer p0.free();

		lang::Program ast1 = lang::parse_program(varied_src, mem, &err)!!;
		defer ast1.free();
		TexProgram p1 = tex::compile_tex_program(&ast1, kiln_tex_synth_test_helpers::parse_single_material_expr(&ast1), {}, mem, &err)!!;
		defer p1.free();

		lang::Program ast2 = lang::parse_program(default_src, mem, &err)!!;
		defer ast2.free();
		TexProgram p2 = tex::compile_tex_program(&ast2, kiln_tex_synth_test_helpers::parse_single_material_expr(&ast2), {}, mem, &err)!!;
		defer p2.free();

		float a0_min = 1e9f;
		float a0_max = -1e9f;
		float a1_min = 1e9f;
		float a1_max = -1e9f;
		float a2_min = 1e9f;
		float a2_max = -1e9f;
		float r1_min = 1e9f;
		float r1_max = -1e9f;

		for (int py = 0; py < 3; py++)
		{
			for (int px = 0; px < 3; px++)
			{
				EvalCtx c = {
					.pos = { ((float)px + 0.5f) / 3.0f, ((float)py + 0.5f) / 3.0f, 0.0f },
					.normal = { 0, 0, 1 },
					.ao = 1.0f,
				};
				PbrSample s0 = p0.eval(&c);
				PbrSample s1 = p1.eval(&c);
				PbrSample s2 = p2.eval(&c);
				test::eq_approx(s0.roughness, 0.45, delta: 1e-5);
				if (s0.albedo.x < a0_min) a0_min = s0.albedo.x;
				if (s0.albedo.x > a0_max) a0_max = s0.albedo.x;
				if (s1.albedo.x < a1_min) a1_min = s1.albedo.x;
				if (s1.albedo.x > a1_max) a1_max = s1.albedo.x;
				if (s2.albedo.x < a2_min) a2_min = s2.albedo.x;
				if (s2.albedo.x > a2_max) a2_max = s2.albedo.x;
				if (s1.roughness < r1_min) r1_min = s1.roughness;
				if (s1.roughness > r1_max) r1_max = s1.roughness;
			}
		}

		test::lt(a0_max - a0_min, 1e-5f);
		test::gt(a1_max - a1_min, 0.06f);
		test::gt(a2_max - a2_min, 0.015f);
		test::gt(r1_max - r1_min, 0.08f);
	}
}

fn void test_triplanar_image_stage_sandbox_and_leaks()
{
	// Write a valid 8x8 colored high-contrast quadrant PNG:
	//   top-left (red), top-right (white), bottom-left (near-black), bottom-right (blue).
	String png_path = "/tmp/kiln_test_triplanar.png";
	defer (void)file::delete(png_path);

	char[8 * 8 * 4] pixels;
	for (uint y = 0; y < 8; y++)
	{
		for (uint x = 0; x < 8; x++)
		{
			sz o = ((sz)y * 8 + (sz)x) * 4;
			if (y < 4 && x < 4)
			{
				pixels[o + 0] = 240; pixels[o + 1] = 20; pixels[o + 2] = 20; pixels[o + 3] = 255;
			}
			else if (y < 4 && x >= 4)
			{
				pixels[o + 0] = 245; pixels[o + 1] = 245; pixels[o + 2] = 245; pixels[o + 3] = 255;
			}
			else if (y >= 4 && x < 4)
			{
				pixels[o + 0] = 15; pixels[o + 1] = 15; pixels[o + 2] = 15; pixels[o + 3] = 255;
			}
			else
			{
				pixels[o + 0] = 20; pixels[o + 1] = 30; pixels[o + 2] = 240; pixels[o + 3] = 255;
			}
		}
	}
	Image src_img = {
		.width = 8,
		.height = 8,
		.bit_depth = 8,
		.format = RGBA,
		.pixels = pixels[..],
	};
	image::png::save_file(&src_img, png_path)!!;

	// 1. Compile, evaluate triplanar projections, and synthesize non-flat bump normals.
	{
		DString err;
		err.init(mem);
		defer err.free();

		String src =
			"material m = pbr(color=\"#808080\")\n"
			"  | image(\"/tmp/kiln_test_triplanar.png\", scale=1.0, bump=0.1)\n";
		lang::Program ast = lang::parse_program(src, mem, &err)!!;
		defer ast.free();

		TexProgram prog = tex::compile_tex_program(
			&ast, kiln_tex_synth_test_helpers::parse_single_material_expr(&ast), {}, mem, &err)!!;
		defer prog.free();
		test::eq(prog.is_procedural, true);
		test::eq(prog.images.len(), (sz)1);

		// Z projection samples (p.x, -p.y): top-left is red, bottom-right is blue.
		EvalCtx z_red = { .pos = { 0.25f, -0.25f, 0.0f }, .normal = { 0, 0, 1 }, .ao = 1.0f };
		EvalCtx z_blue = { .pos = { 0.75f, -0.75f, 0.0f }, .normal = { 0, 0, 1 }, .ao = 1.0f };
		PbrSample sz_red = prog.eval(&z_red);
		PbrSample sz_blue = prog.eval(&z_blue);
		test::gt(sz_red.albedo.x, 0.85f);
		test::lt(sz_red.albedo.z, 0.15f);
		test::gt(sz_blue.albedo.z, 0.85f);
		test::lt(sz_blue.albedo.x, 0.15f);

		// Y projection samples (p.x, p.z): top-right is bright white (high height), bottom-left is dark (low height).
		EvalCtx y_white = { .pos = { 0.75f, 0.0f, 0.25f }, .normal = { 0, 1, 0 }, .ao = 1.0f };
		EvalCtx y_black = { .pos = { 0.25f, 0.0f, 0.75f }, .normal = { 0, 1, 0 }, .ao = 1.0f };
		PbrSample sy_white = prog.eval(&y_white);
		PbrSample sy_black = prog.eval(&y_black);
		test::gt(sy_white.albedo.x, 0.85f);
		test::gt(sy_white.albedo.y, 0.85f);
		test::lt(sy_black.albedo.x, 0.15f);
		test::gt(sy_white.height, sy_black.height + 0.05f);

		// X projection samples (p.z, -p.y): top-left is red.
		EvalCtx x_red = { .pos = { 0.0f, -0.25f, 0.25f }, .normal = { 1, 0, 0 }, .ao = 1.0f };
		PbrSample sx_red = prog.eval(&x_red);
		test::gt(sx_red.albedo.x, 0.85f);
		test::lt(sx_red.albedo.z, 0.15f);

		// Synthesize 32x32 PBR textures and confirm non-flat bump normals.
		BakedMaps maps = kiln_tex_synth_test_helpers::make_synthetic_maps(32, 32, mem);
		defer maps.free();
		BakedPbrTextures out = tex::synthesize_pbr(&maps, &prog, { .threads = 2 }, mem);
		defer out.free();

		uint nr_min = 255;
		uint nr_max = 0;
		uint ng_min = 255;
		uint ng_max = 0;
		for (sz i = 0; i < 32 * 32; i++)
		{
			if (!maps.valid[i]) continue;
			uint nr = (uint)out.normal_rgb[i * 3 + 0];
			uint ng = (uint)out.normal_rgb[i * 3 + 1];
			uint nb = (uint)out.normal_rgb[i * 3 + 2];
			test::gt(nb, 128u);
			if (nr < nr_min) nr_min = nr;
			if (nr > nr_max) nr_max = nr;
			if (ng < ng_min) ng_min = ng;
			if (ng > ng_max) ng_max = ng;
		}
		assert((nr_max - nr_min) > 4 || (ng_max - ng_min) > 4, "Image bump normal map should not be flat");

		// Test `tex(...)` alias with rough/metal/strength overrides.
		String alias_src =
			"material m2 = pbr(color=\"#808080\", rough=0.8, metal=0.0)\n"
			"  | tex(\"/tmp/kiln_test_triplanar.png\", scale=1.0, strength=0.5, rough=0.2, metal=0.9, mask=1.0)\n";
		lang::Program ast2 = lang::parse_program(alias_src, mem, &err)!!;
		defer ast2.free();
		TexProgram prog2 = tex::compile_tex_program(
			&ast2, kiln_tex_synth_test_helpers::parse_single_material_expr(&ast2), {}, mem, &err)!!;
		defer prog2.free();
		PbrSample s_alias = prog2.eval(&z_red);
		test::eq_approx(s_alias.roughness, 0.50, delta: 0.02);
		test::eq_approx(s_alias.metallic, 0.45, delta: 0.02);
	}

	// 2. Sandbox enforcement (direct compiler + end-to-end DSL Evaluator).
	{
		DString err;
		err.init(mem);
		defer err.free();

		// Relative path inside sandbox succeeds.
		String rel_src = "material ok = pbr(color=\"#808080\") | image(\"kiln_test_triplanar.png\", scale=1.0)";
		lang::Program rel_ast = lang::parse_program(rel_src, mem, &err)!!;
		defer rel_ast.free();
		TexProgram rel_prog = tex::compile_tex_program(
			&rel_ast, kiln_tex_synth_test_helpers::parse_single_material_expr(&rel_ast),
			{}, mem, &err, "/tmp", "/tmp")!!;
		defer rel_prog.free();
		test::eq(rel_prog.images.len(), (sz)1);

		// Parent traversal `..` is rejected cleanly under sandbox_root.
		String trav_src = "material bad1 = pbr(color=\"#808080\") | image(\"../kiln_test_triplanar.png\")";
		lang::Program trav_ast = lang::parse_program(trav_src, mem, &err)!!;
		defer trav_ast.free();
		TexProgram? trav_res = tex::compile_tex_program(
			&trav_ast, kiln_tex_synth_test_helpers::parse_single_material_expr(&trav_ast),
			{}, mem, &err, "/tmp", "/tmp");
		test::@error(trav_res, tex::TEX_COMPILE_ERROR);
		test::gt(err.len(), (sz)0);

		// Absolute path is rejected cleanly under sandbox_root.
		String abs_src = "material bad2 = pbr(color=\"#808080\") | image(\"/tmp/kiln_test_triplanar.png\")";
		lang::Program abs_ast = lang::parse_program(abs_src, mem, &err)!!;
		defer abs_ast.free();
		TexProgram? abs_res = tex::compile_tex_program(
			&abs_ast, kiln_tex_synth_test_helpers::parse_single_material_expr(&abs_ast),
			{}, mem, &err, "/tmp", "/tmp");
		test::@error(abs_res, tex::TEX_COMPILE_ERROR);
		test::gt(err.len(), (sz)0);

		// End-to-end Evaluator passes `ev.base_dir` and `ev.sandbox_root`.
		lang::Evaluator ev;
		ev.init(mem);
		defer ev.free();
		ev.set_sandbox_root("/tmp");
		ev.set_base_dir("/tmp");

		lang::EvalResult ok_res = ev.eval("material tex_ok = pbr(color=\"#808080\") | image(\"kiln_test_triplanar.png\", bump=0.1)\n");
		defer ok_res.free();
		test::eq(ok_res.ok, true);

		lang::EvalResult bad_res = ev.eval("material tex_bad = pbr(color=\"#808080\") | image(\"../etc/passwd\")\n");
		defer bad_res.free();
		test::eq(bad_res.ok, false);
		test::gt(bad_res.error.len, (sz)0);
	}

	// 3. Zero leaks under TrackingAllocator across compile, clone, synth, and error paths.
	{
		TrackingAllocator tracker;
		tracker.init(mem);
		defer tracker.free();

		DString err;
		err.init(&tracker);

		String src =
			"material m = pbr(color=\"#808080\")\n"
			"  | image(\"/tmp/kiln_test_triplanar.png\", scale=1.0, bump=0.1)\n";
		lang::Program ast = lang::parse_program(src, &tracker, &err)!!;
		TexProgram prog = tex::compile_tex_program(
			&ast, kiln_tex_synth_test_helpers::parse_single_material_expr(&ast), {}, &tracker, &err)!!;
		TexProgram cloned = prog.clone(&tracker);
		test::eq(cloned.images.len(), (sz)1);

		BakedMaps maps = kiln_tex_synth_test_helpers::make_synthetic_maps(16, 16, &tracker);
		BakedPbrTextures out = tex::synthesize_pbr(&maps, &cloned, { .threads = 2 }, &tracker);
		out.free();
		maps.free();
		cloned.free();
		prog.free();
		ast.free();

		// Error paths must also leak zero bytes.
		String[3] bad_imgs = {
			"material e1 = pbr(\"#808080\") | image(\"/tmp/kiln_missing_does_not_exist.png\")",
			"material e2 = pbr(\"#808080\") | image(\"../kiln_test_triplanar.png\")",
			"material e3 = pbr(\"#808080\") | image(123)",
		};
		foreach (bsrc : bad_imgs)
		{
			lang::Program bast = lang::parse_program(bsrc, &tracker, &err)!!;
			TexProgram? bres = tex::compile_tex_program(
				&bast, kiln_tex_synth_test_helpers::parse_single_material_expr(&bast),
				{}, &tracker, &err, "/tmp", "/tmp");
			assert(!@ok(bres), "Expected image stage compile error");
			bast.free();
		}

		err.free();
		test::eq(tracker.has_leaks(), false);
		test::eq(tracker.allocated(), (sz)0);
	}
}

fn void test_rnm_steep_normals_stay_outward() @test
{
	// Steep macro step + steep aligned detail slope must stay in the outward +Z hemisphere.
	DString err;
	err.init(mem);
	defer err.free();

	String src =
		"material steep = pbr(\n"
		"  color=\"#406050\",\n"
		"  rough=0.3,\n"
		"  metal=0.0,\n"
		"  height=smoothstep(-0.02, 0.02, x) * 1.5,\n"
		"  detail=smoothstep(-0.02, 0.02, x) * 1.5,\n"
		"  normal_strength=4.0\n"
		")\n";
	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();

	TexProgram prog = tex::compile_tex_program(
		&ast, kiln_tex_synth_test_helpers::parse_single_material_expr(&ast), {}, mem, &err)!!;
	defer prog.free();

	BakedMaps maps = kiln_tex_synth_test_helpers::make_synthetic_maps(32, 32, mem);
	defer maps.free();
	BakedPbrTextures out = tex::synthesize_pbr(&maps, &prog, { .threads = 2 }, mem);
	defer out.free();

	bool saw_steep_tilt = false;
	for (sz i = 0; i < 32 * 32; i++)
	{
		if (!maps.valid[i]) continue;
		uint nr = (uint)out.normal_rgb[i * 3 + 0];
		uint ng = (uint)out.normal_rgb[i * 3 + 1];
		uint nb = (uint)out.normal_rgb[i * 3 + 2];
		// Outward tangent hemisphere requires nz > 0 (encoded > 128).
		test::gt(nb, 128u);
		if (nr < 40u || nr > 215u || ng < 40u || ng > 215u) saw_steep_tilt = true;
	}
	assert(saw_steep_tilt, "Expected steep macro + detail normal slope near step edge");
}
