module kiln_vfx_flipbook_test_helpers;

import std::math;
import kiln::lang;
import kiln::tex;

fn TexProgram compile_test_mat(String src, Allocator allocator)
{
	DString err;
	err.init(allocator);
	defer err.free();

	lang::Program ast = lang::parse_program(src, allocator, &err)!!;
	defer ast.free();
	assert(ast.top_stmts.len() > 0, "Expected at least one statement");
	lang::Stmt* stmt = ast.stmt(ast.top_stmts[0]);
	assert(stmt.kind == MATERIAL, "Expected material statement");
	return tex::compile_tex_program(&ast, stmt.material.value, {}, allocator, &err)!!;
}

fn bool try_compile_test_mat(String src, Allocator allocator)
{
	DString err;
	err.init(allocator);
	defer err.free();

	lang::Program? ast = lang::parse_program(src, allocator, &err);
	if (catch ast) return false;
	defer ast.free();
	lang::Stmt* stmt = ast.stmt(ast.top_stmts[0]);
	TexProgram? prog = tex::compile_tex_program(&ast, stmt.material.value, {}, allocator, &err);
	if (catch prog) return false;
	prog.free();
	return true;
}

module kiln_vfx_flipbook_test @test;

import std::collections::map;
import std::core::test;
import std::math;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;
import kiln_vfx_flipbook_test_helpers;

fn void test_time_uniform_eval_shadowing_and_defaults()
{
	// 1. Default `EvalCtx.time == 0.0` during static evaluation; reacts cleanly to `time in [0, 1]`.
	TexProgram prog = kiln_vfx_flipbook_test_helpers::compile_test_mat(
		"material pulse {\n"
		"    t = time\n"
		"    pbr(color=(t, 1.0 - t, 0.5 * t), rough=0.5, alpha=1.0 - t * 0.5, unlit=true)\n"
		"}\n",
		mem);
	defer prog.free();

	test::eq(prog.is_procedural, true);

	EvalCtx ctx0 = { .pos = { 0.5f, 0.0f, 0.5f }, .normal = { 0, 1, 0 }, .ao = 1.0f };
	PbrSample s0 = prog.eval(&ctx0);
	test::eq_approx(s0.albedo.x, 0.0, delta: 1e-5);
	test::eq_approx(s0.albedo.y, 1.0, delta: 1e-5);
	test::eq_approx(s0.albedo.z, 0.0, delta: 1e-5);
	test::eq_approx(s0.alpha, 1.0, delta: 1e-5);

	EvalCtx ctx1 = { .pos = { 0.5f, 0.0f, 0.5f }, .normal = { 0, 1, 0 }, .ao = 1.0f, .time = 1.0f };
	PbrSample s1 = prog.eval(&ctx1);
	test::eq_approx(s1.albedo.x, 1.0, delta: 1e-5);
	test::eq_approx(s1.albedo.y, 0.0, delta: 1e-5);
	test::eq_approx(s1.albedo.z, 0.5, delta: 1e-5);
	test::eq_approx(s1.alpha, 0.5, delta: 1e-5);

	// 2. Normal non-flipbook tileable synthesis defaults `time` to `0.0f`.
	BakedPbrTextures tile = tex::synthesize_tileable_pbr(&prog, 16, { .threads = 1 }, mem);
	defer tile.free();
	test::eq(tile.flipbook_cols, 0u);
	test::eq(tile.flipbook_rows, 0u);
	test::lt((uint)tile.albedo_rgba[0], 3u);
	test::gt((uint)tile.albedo_rgba[1], 252u);

	// 3. Local variable named `time` shadows the built-in `time` uniform.
	TexProgram shadowed = kiln_vfx_flipbook_test_helpers::compile_test_mat(
		"material shadow {\n"
		"    time = 0.25\n"
		"    pbr(color=(time, 0.0, 0.0), unlit=true)\n"
		"}\n",
		mem);
	defer shadowed.free();

	EvalCtx ctx_hi = { .normal = { 0, 1, 0 }, .ao = 1.0f, .time = 0.9f };
	PbrSample s_shad = shadowed.eval(&ctx_hi);
	test::eq_approx(s_shad.albedo.x, 0.25, delta: 1e-5);
}

fn void test_flipbook_compiler_metadata_and_validation()
{
	TexProgram p4x4 = kiln_vfx_flipbook_test_helpers::compile_test_mat(
		"material fb4 = pbr(color=(time, 0.0, 0.0), flipbook=(4, 4), unlit=true)\n",
		mem);
	defer p4x4.free();
	test::eq(p4x4.flipbook_cols, 4u);
	test::eq(p4x4.flipbook_rows, 4u);
	test::eq(p4x4.flipbook_loop, false);
	test::eq(p4x4.tileable, true);
	test::eq_approx(p4x4.uv_scale.x, 0.25, delta: 1e-5);
	test::eq_approx(p4x4.uv_scale.y, 0.25, delta: 1e-5);

	// Scalar shorthand `flipbook=4` expands to `(4, 4)` and explicit `uv_scale` is preserved regardless of order.
	TexProgram p_short = kiln_vfx_flipbook_test_helpers::compile_test_mat(
		"material fb_s = pbr(color=(time, 0.0, 0.0), flipbook=4, flipbook_loop=true, uv_scale=(0.5, 0.25))\n",
		mem);
	defer p_short.free();
	test::eq(p_short.flipbook_cols, 4u);
	test::eq(p_short.flipbook_rows, 4u);
	test::eq(p_short.flipbook_loop, true);
	test::eq(p_short.tileable, true);
	test::eq_approx(p_short.uv_scale.x, 0.5, delta: 1e-5);
	test::eq_approx(p_short.uv_scale.y, 0.25, delta: 1e-5);

	// Explicit `uv_scale=(1.0, 1.0)` before `flipbook=(8, 4)` is not overwritten by auto flipbook scale.
	TexProgram p_rect = kiln_vfx_flipbook_test_helpers::compile_test_mat(
		"material fb_r = pbr(color=(time, 0.0, 0.0), uv_scale=(1.0, 1.0), flipbook=(8, 4))\n",
		mem);
	defer p_rect.free();
	test::eq(p_rect.flipbook_cols, 8u);
	test::eq(p_rect.flipbook_rows, 4u);
	test::eq_approx(p_rect.uv_scale.x, 1.0, delta: 1e-5);
	test::eq_approx(p_rect.uv_scale.y, 1.0, delta: 1e-5);

	// Cloning preserves flipbook metadata.
	TexProgram cloned = p_short.clone(mem);
	defer cloned.free();
	test::eq(cloned.flipbook_cols, 4u);
	test::eq(cloned.flipbook_rows, 4u);
	test::eq(cloned.flipbook_loop, true);
	test::eq(cloned.has_uv_scale, true);
	test::eq_approx(cloned.uv_scale.x, 0.5, delta: 1e-5);

	// Invalid grids are rejected cleanly.
	test::eq(kiln_vfx_flipbook_test_helpers::try_compile_test_mat(
		"material bad1 = pbr(color=(time, 0, 0), flipbook=(1, 1))\n", mem), false);
	test::eq(kiln_vfx_flipbook_test_helpers::try_compile_test_mat(
		"material bad2 = pbr(color=(time, 0, 0), flipbook=(0, 4))\n", mem), false);
	test::eq(kiln_vfx_flipbook_test_helpers::try_compile_test_mat(
		"material bad3 = pbr(color=(time, 0, 0), flipbook=(17, 2))\n", mem), false);
	test::eq(kiln_vfx_flipbook_test_helpers::try_compile_test_mat(
		"material bad4 = pbr(color=(time, 0, 0), flipbook=(2.5, 2))\n", mem), false);
}

fn void test_synthesize_flipbook_4x4_alpha_emissive_loop_and_no_bleed()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		String src_nonloop =
			"material vfx_burst {\n"
			"    r = sqrt((u - 0.5) * (u - 0.5) + (v - 0.5) * (v - 0.5))\n"
			"    rad = 0.15 + 0.25 * time\n"
			"    mask = 1.0 - smoothstep(rad - 0.04, rad + 0.04, r)\n"
			"    pbr(\n"
			"        color=(time, 1.0 - time, 0.25),\n"
			"        alpha=mask * (0.35 + 0.65 * (1.0 - time)),\n"
			"        emissive=(1.0, 0.4, 0.1),\n"
			"        emissive_strength=(0.5 + 2.5 * time) * mask,\n"
			"        height=u * (1.0 - time),\n"
			"        unlit=true,\n"
			"        flipbook=(4, 4),\n"
			"        flipbook_loop=false\n"
			"    )\n"
			"}\n";

		TexProgram prog = kiln_vfx_flipbook_test_helpers::compile_test_mat(src_nonloop, &tracker);
		defer prog.free();

		BakedPbrTextures btex = tex::synthesize_flipbook_pbr(
			&prog, res: 128, cols: 4, rows: 4, loop: false, opts: { .threads = 2 }, allocator: &tracker);
		defer btex.free();

		test::eq(btex.width, 128u);
		test::eq(btex.height, 128u);
		test::eq(btex.flipbook_cols, 4u);
		test::eq(btex.flipbook_rows, 4u);
		test::eq(btex.flipbook_loop, false);
		test::eq(btex.tileable, true);
		test::eq(btex.unlit, true);
		test::eq(btex.has_alpha, true);
		test::eq(btex.has_emissive, true);
		test::gt(btex.emissive_strength, 2.5f);
		test::eq_approx(btex.uv_scale.x, 0.25, delta: 1e-5);
		test::eq_approx(btex.uv_scale.y, 0.25, delta: 1e-5);

		// Deterministic across worker counts.
		BakedPbrTextures btex_t1 = tex::synthesize_flipbook_pbr(
			&prog, res: 128, cols: 4, rows: 4, loop: false, opts: { .threads = 1 }, allocator: &tracker);
		defer btex_t1.free();
		assert(mem::equals(btex.albedo_rgba, btex_t1.albedo_rgba), "Flipbook albedo differs across thread counts");
		assert(mem::equals(btex.normal_rgb, btex_t1.normal_rgb), "Flipbook normal differs across thread counts");
		assert(mem::equals(btex.emissive_rgb, btex_t1.emissive_rgb), "Flipbook emissive differs across thread counts");

		// Cell (0, 0) center is `(16, 16)` at `time = 0.0`; cell (3, 3) center is `(112, 112)` at `time = 1.0`.
		sz idx_f0 = (sz)16 * 128 + 16;
		sz idx_f15 = (sz)112 * 128 + 112;
		uint f0_r = (uint)btex.albedo_rgba[idx_f0 * 4 + 0];
		uint f0_g = (uint)btex.albedo_rgba[idx_f0 * 4 + 1];
		uint f0_a = (uint)btex.albedo_rgba[idx_f0 * 4 + 3];
		uint f15_r = (uint)btex.albedo_rgba[idx_f15 * 4 + 0];
		uint f15_g = (uint)btex.albedo_rgba[idx_f15 * 4 + 1];
		uint f15_a = (uint)btex.albedo_rgba[idx_f15 * 4 + 3];

		test::lt(f0_r, 5u);
		test::gt(f0_g, 250u);
		test::gt(f0_a, 240u);

		test::gt(f15_r, 250u);
		test::lt(f15_g, 5u);
		test::gt(f15_a, 75u);
		test::lt(f15_a, 105u);

		// Frame 15 has peak HDR emissive (`strength = 3.0`), while Frame 0 is dimmed (`strength = 0.5`).
		uint e0_r = (uint)btex.emissive_rgb[idx_f0 * 3 + 0];
		uint e15_r = (uint)btex.emissive_rgb[idx_f15 * 3 + 0];
		test::gt(e15_r, 240u);
		test::lt(e0_r, 60u);

		// Verify `flipbook_loop=true` evaluates frame 15 at `time = 15/16 = 0.9375` instead of `1.0`.
		String src_loop =
			"material vfx_loop {\n"
			"    pbr(color=(time, 0.0, 0.0), alpha=0.5, emissive=(time, 0.0, 0.0), unlit=true, flipbook=(4, 4), flipbook_loop=true)\n"
			"}\n";
		TexProgram prog_loop = kiln_vfx_flipbook_test_helpers::compile_test_mat(src_loop, &tracker);
		defer prog_loop.free();

		BakedPbrTextures b_loop = tex::synthesize_flipbook_pbr(
			&prog_loop, res: 64, cols: 4, rows: 4, loop: true, opts: { .threads = 2 }, allocator: &tracker);
		defer b_loop.free();
		BakedPbrTextures b_noloop = tex::synthesize_flipbook_pbr(
			&prog_loop, res: 64, cols: 4, rows: 4, loop: false, opts: { .threads = 2 }, allocator: &tracker);
		defer b_noloop.free();

		sz loop_f15 = (sz)56 * 64 + 56;
		// 15/16 * 255 = 239.06 vs 15/15 * 255 = 255.
		test::le((uint)b_loop.albedo_rgba[loop_f15 * 4 + 0], 243u);
		test::ge((uint)b_loop.albedo_rgba[loop_f15 * 4 + 0], 235u);
		test::ge((uint)b_noloop.albedo_rgba[loop_f15 * 4 + 0], 253u);

		// Verify zero cross-cell normal & spatial-pass bleed: a 2x2 flipbook cell 0 matches standalone 32x32 tile synthesis at `time=0`.
		String src_spatial =
			"material vfx_spatial {\n"
			"    ring = sd_circle(r=0.25 + 0.1 * time, cx=0.5, cy=0.5) | sd_show(0.05) | blur(radius=3)\n"
			"    pbr(color=(ring, time, 0.0), height=ring * (1.0 - time * 0.5), clearcoat=time, flipbook=(2, 2))\n"
			"}\n";
		TexProgram prog_sp = kiln_vfx_flipbook_test_helpers::compile_test_mat(src_spatial, &tracker);
		defer prog_sp.free();

		BakedPbrTextures fb_2x2 = tex::synthesize_flipbook_pbr(
			&prog_sp, res: 64, cols: 2, rows: 2, loop: false, opts: { .threads = 2 }, allocator: &tracker);
		defer fb_2x2.free();
		test::eq(fb_2x2.width, 64u);
		test::eq(fb_2x2.height, 64u);
		test::eq(fb_2x2.has_clearcoat, true);
		test::eq(fb_2x2.has_clearcoat_texture, true);

		// Compare cell 0 (x in 0..31, y in 0..31, time=0) against standalone 32x32 tileable synthesis (time=0).
		BakedPbrTextures ref_t0 = tex::synthesize_tileable_pbr(&prog_sp, 32, { .threads = 2 }, &tracker);
		defer ref_t0.free();
		for (uint y = 0; y < 32; y++)
		{
			for (uint x = 0; x < 32; x++)
			{
				sz src_i = (sz)y * 32 + (sz)x;
				sz dst_i = (sz)y * 64 + (sz)x;
				test::eq(fb_2x2.albedo_rgba[dst_i * 4 + 0], ref_t0.albedo_rgba[src_i * 4 + 0]);
				test::eq(fb_2x2.normal_rgb[dst_i * 3 + 0], ref_t0.normal_rgb[src_i * 3 + 0]);
				test::eq(fb_2x2.normal_rgb[dst_i * 3 + 1], ref_t0.normal_rgb[src_i * 3 + 1]);
				test::eq(fb_2x2.normal_rgb[dst_i * 3 + 2], ref_t0.normal_rgb[src_i * 3 + 2]);
			}
		}

		// Verify rectangular grid (4x2) produces exact integer cell dimensions (`16x32` * `4x2` = `64x64`).
		BakedPbrTextures fb_4x2 = tex::synthesize_flipbook_pbr(
			&prog_sp, res: 64, cols: 4, rows: 2, loop: false, opts: { .threads = 2 }, allocator: &tracker);
		defer fb_4x2.free();
		test::eq(fb_4x2.width, 64u);
		test::eq(fb_4x2.height, 64u);
		test::eq_approx(fb_4x2.uv_scale.x, 0.25, delta: 1e-5);
		test::eq_approx(fb_4x2.uv_scale.y, 0.50, delta: 1e-5);
	}

	test::eq(tracker.has_leaks(), false);
}

fn void test_bake_scene_flipbook_and_preserve_explicit_mesh_uvs()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"material vfx_sheet = pbr(\n"
			"    color=(time, 0.25, 1.0 - time),\n"
			"    alpha=0.2 + 0.8 * (1.0 - abs(u - 0.5) * 2.0),\n"
			"    emissive=(1.0, 0.5, 0.0),\n"
			"    emissive_strength=2.0 * (0.25 + 0.75 * time),\n"
			"    unlit=true,\n"
			"    flipbook=(4, 4)\n"
			")\n"
			"material tile_scroll = pbr(\n"
			"    color=(u, v, 0.5),\n"
			"    rough=0.4,\n"
			"    tileable=true\n"
			")\n";
		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "%s", res.error);
		res.free();

		mesh::MatId fb_mat = ev.scene.mat_map["vfx_sheet"]!!;
		mesh::MatId tile_mat = ev.scene.mat_map["tile_scroll"]!!;

		// Build a translated quad at `(3.5, 4.5, 5.5)` with explicit `[0, 1]^2` UVs.
		// World-space box UVs would produce `{3.5, 5.5}` instead of `{0.1, 0.9}`.
		mesh::PolyMesh billboard = mesh::prim_plane(1.0, 1.0, 1, 1, &tracker)!!;
		billboard.transform(kmath::mat4d_translate({ 3.5, 4.5, 5.5 }));
		billboard.uvs.clear();
		billboard.uvs_auto = false;
		billboard.uvs.push({ 0.10f, 0.20f });
		billboard.uvs.push({ 0.85f, 0.20f });
		billboard.uvs.push({ 0.85f, 0.90f });
		billboard.uvs.push({ 0.10f, 0.90f });
		billboard.set_material(tile_mat);
		ev.scene.set_part("billboard", billboard);

		mesh::PolyMesh fx_quad = mesh::prim_plane(1.0, 1.0, 1, 1, &tracker)!!;
		fx_quad.transform(kmath::mat4d_translate({ -2.0, 1.0, 3.0 }));
		fx_quad.uvs.clear();
		fx_quad.uvs_auto = false;
		fx_quad.uvs.push({ 0.0f, 0.0f });
		fx_quad.uvs.push({ 1.0f, 0.0f });
		fx_quad.uvs.push({ 1.0f, 1.0f });
		fx_quad.uvs.push({ 0.0f, 1.0f });
		fx_quad.set_material(fb_mat);
		ev.scene.set_part("fx_quad", fx_quad);

		// Also verify an untextured `prim_box` still receives fallback box UVs.
		mesh::PolyMesh raw_box = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		raw_box.uvs.clear();
		raw_box.uvs_auto = false;
		raw_box.transform(kmath::mat4d_translate({ 5.0, 0.5, 0.0 }));
		raw_box.set_material(tile_mat);
		ev.scene.set_part("raw_box", raw_box);

		tex::BakeCache cache;
		cache.init(&tracker);
		defer cache.free();

		tex::BakedScene baked = tex::bake_scene(
			&ev.scene,
			&ev.tex_programs,
			{ .bake = { .res = 64, .disable_ao = true, .threads = 2 }, .synth = { .threads = 2 } },
			&cache,
			&tracker)!!;
		defer baked.free();

		// Neither tileable nor flipbook parts trigger geometry-map raytracing.
		test::eq(cache.misses, (sz)0);

		// 1. Explicit UVs on `billboard` (`tileable=true`) are preserved verbatim!
		tex::BakedPart* bb_bp = baked.find_part("billboard")!!;
		test::eq(bb_bp.tri.uvs.len(), (sz)4);
		test::eq_approx(bb_bp.tri.uvs[0].x, 0.10, delta: 1e-5);
		test::eq_approx(bb_bp.tri.uvs[0].y, 0.20, delta: 1e-5);
		test::eq_approx(bb_bp.tri.uvs[1].x, 0.85, delta: 1e-5);
		test::eq_approx(bb_bp.tri.uvs[1].y, 0.20, delta: 1e-5);
		test::eq_approx(bb_bp.tri.uvs[2].x, 0.85, delta: 1e-5);
		test::eq_approx(bb_bp.tri.uvs[2].y, 0.90, delta: 1e-5);
		test::eq_approx(bb_bp.tri.uvs[3].x, 0.10, delta: 1e-5);
		test::eq_approx(bb_bp.tri.uvs[3].y, 0.90, delta: 1e-5);

		// 2. Explicit `[0, 1]^2` UVs on `fx_quad` (`flipbook=(4, 4)`) are preserved verbatim!
		tex::BakedPart* fx_bp = baked.find_part("fx_quad")!!;
		test::eq(fx_bp.tri.uvs.len(), (sz)4);
		for (sz i = 0; i < 4; i++)
		{
			test::ge(fx_bp.tri.uvs[i].x, -1e-5f);
			test::le(fx_bp.tri.uvs[i].x, 1.0f + 1e-5f);
			test::ge(fx_bp.tri.uvs[i].y, -1e-5f);
			test::le(fx_bp.tri.uvs[i].y, 1.0f + 1e-5f);
		}
		test::eq_approx(fx_bp.tri.uvs[0].x, 0.0, delta: 1e-5);
		test::eq_approx(fx_bp.tri.uvs[0].y, 0.0, delta: 1e-5);
		test::eq_approx(fx_bp.tri.uvs[2].x, 1.0, delta: 1e-5);
		test::eq_approx(fx_bp.tri.uvs[2].y, 1.0, delta: 1e-5);

		// 3. `bake_scene` dispatched `fx_quad` to `synthesize_flipbook_pbr`.
		tex::BakedPbrTextures* fb_tex = baked.find_texture_for(fx_bp, fb_mat);
		assert(fb_tex != null, "Expected baked flipbook texture for vfx_sheet");
		test::eq(fb_tex.flipbook_cols, 4u);
		test::eq(fb_tex.flipbook_rows, 4u);
		test::eq(fb_tex.flipbook_loop, false);
		test::eq(fb_tex.tileable, true);
		test::eq(fb_tex.has_alpha, true);
		test::eq(fb_tex.has_emissive, true);
		test::eq(fb_tex.unlit, true);
		test::eq_approx(fb_tex.uv_scale.x, 0.25, delta: 1e-5);
		test::eq_approx(fb_tex.uv_scale.y, 0.25, delta: 1e-5);

		// Frame 0 (top-left cell center `(8, 8)`) vs Frame 15 (bottom-right cell center `(56, 56)`).
		sz idx_0 = (sz)8 * 64 + 8;
		sz idx_15 = (sz)56 * 64 + 56;
		test::lt((uint)fb_tex.albedo_rgba[idx_0 * 4 + 0], 5u);
		test::gt((uint)fb_tex.albedo_rgba[idx_0 * 4 + 2], 250u);
		test::gt((uint)fb_tex.albedo_rgba[idx_15 * 4 + 0], 250u);
		test::lt((uint)fb_tex.albedo_rgba[idx_15 * 4 + 2], 5u);

		// 4. Un-UV'd `raw_box` still gets fallback box UVs generated (> 1.0 because moved to x=5).
		tex::BakedPart* box_bp = baked.find_part("raw_box")!!;
		test::eq(box_bp.tri.uvs.len(), box_bp.tri.positions.len());
		bool saw_world_u = false;
		foreach (uv : box_bp.tri.uvs)
		{
			if (uv.x > 4.0f) saw_world_u = true;
		}
		test::eq(saw_world_u, true);
	}

	test::eq(tracker.has_leaks(), false);
}
