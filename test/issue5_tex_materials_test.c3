module kiln_issue5_test_helpers;

import std::core::mem;
import std::io::file;
import std::io::path;
import image;
import image::png;
import ktx::basis;
import kiln::lang;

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

fn char[] make_solid_ktx2(Allocator allocator, uint w, uint h, char r, char g, char b, char a, bool srgb)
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
	char[][1] imgs = { px };
	return basis::encode(
		allocator,
		basis::UASTC_4X4,
		imgs[..],
		w,
		h,
		D2,
		{ .quality = 90, .effort = 2, .srgb = srgb, .mipmaps = false })!!;
}

fn void ensure_clean_dir(String dir_path) => @pool()
{
	Path p = path::new(tmem, dir_path)!!;
	if (path::exists(p)) (void)path::rmtree(p);
	path::mkdir(p, recursive: true)!!;
}

fn void remove_dir_quiet(String dir_path) => @pool()
{
	if (try p = path::new(tmem, dir_path))
	{
		if (path::exists(p)) (void)path::rmtree(p);
	}
}

fn bool warnings_contain(lang::EvalResult* res, String needle)
{
	foreach (w : res.warnings)
	{
		if (w.contains(needle)) return true;
	}
	return false;
}

module kiln::issue5_tex_materials_test @test;

import std::collections::list;
import std::core::mem;
import std::core::test;
import std::io::file;
import std::math;
import kiln::lang;
import kiln::mesh;
import kiln::tex;
import kiln_issue5_test_helpers;

fn void test_string_expr_concat_in_load_mat_and_image_nodes()
{
	String dir = "/tmp/kiln_issue5_str_expr_test";
	kiln_issue5_test_helpers::ensure_clean_dir(dir);
	defer kiln_issue5_test_helpers::remove_dir_quiet(dir);

	String sub_dir = "/tmp/kiln_issue5_str_expr_test/sub";
	kiln_issue5_test_helpers::ensure_clean_dir(sub_dir);

	// Distinct colors per file so each node verifies the exact path resolved.
	char[] ktx_roof = kiln_issue5_test_helpers::make_solid_ktx2(mem, 8, 8, 220, 60, 40, 255, true);
	defer alloc::free(mem, ktx_roof);
	file::save("/tmp/kiln_issue5_str_expr_test/roof_tile.ktx2", ktx_roof)!!;

	kiln_issue5_test_helpers::write_solid_png("/tmp/kiln_issue5_str_expr_test/sub/albedo_hd.png", 8, 8, 40, 200, 80, 255);
	kiln_issue5_test_helpers::write_solid_png("/tmp/kiln_issue5_str_expr_test/sub/albedo_sd.png", 8, 8, 80, 80, 200, 255);
	kiln_issue5_test_helpers::write_solid_png("/tmp/kiln_issue5_str_expr_test/sub/rough_map.png", 8, 8, 192, 192, 192, 255);
	kiln_issue5_test_helpers::write_solid_png("/tmp/kiln_issue5_str_expr_test/sub/norm_map.png", 8, 8, 128, 192, 255, 255);
	kiln_issue5_test_helpers::write_solid_png("/tmp/kiln_issue5_str_expr_test/sub/decal_map.png", 8, 8, 240, 180, 30, 255);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		String src =
			"_MAT_DIR = \"/tmp/kiln_issue5_str_expr_test/\"\n"
			"_SUB = \"sub\"\n"
			"_SEP = \"/\"\n"
			"_USE_HD = true\n"
			"_VARIANT = \"hd\"\n"
			"_LOD = 0\n"
			"def make_tile_mat(base_dir, fname) = load_mat(base_dir + fname, tileable=true)\n"
			"def make_nested_mat(root_dir, folder) {\n"
			"  full_dir = root_dir + folder + \"/\"\n"
			"  load_mat(albedo=full_dir + \"albedo_hd.png\", rough=full_dir + \"rough_map.png\", normal=full_dir + \"norm_map.png\")\n"
			"}\n"
			"def make_color_mat(dir) = load_mat(color=dir + \"albedo_hd.png\", mode=\"u\" + \"v\", ktx=\"u\" + \"astc\")\n"
			"material m_load_mat = load_mat(_MAT_DIR + \"roof_tile.ktx2\", tileable=true)\n"
			"material m_macro = make_tile_mat(_MAT_DIR, \"roof_\" + \"tile.ktx2\")\n"
			"material m_macro_block = make_nested_mat(_MAT_DIR, \"s\" + \"ub\")\n"
			"material m_color_kw = make_color_mat(_MAT_DIR + _SUB + \"/\")\n"
			"material m_ternary {\n"
			"  p_hd = _MAT_DIR + (_SUB + _SEP) + ((_USE_HD && !(_LOD > 1)) ? \"albedo_hd.png\" : \"albedo_sd.png\")\n"
			"  p_var = _MAT_DIR + _SUB + \"/\" + (_VARIANT == \"sd\" || (_LOD + 1) != 1 ? \"albedo_sd.png\" : \"albedo_hd.png\")\n"
			"  load_mat(albedo=p_hd, rough=p_var)\n"
			"}\n"
			"material m_img_nodes {\n"
			"  col = image_color(_MAT_DIR + _SUB + \"/albedo_\" + (_USE_HD ? \"hd\" : \"sd\") + \".png\", mode=\"uv\")\n"
			"  rgh = image_gray(_MAT_DIR + _SUB + \"/\" + \"rough_map.png\", mode=\"uv\")\n"
			"  nrm = image_normal(_MAT_DIR + _SUB + \"/\" + \"norm_map.png\", mode=\"uv\")\n"
			"  pbr(color=col, rough=rgh, normal=nrm)\n"
			"}\n"
			"material m_img_stage = pbr(\"#101010\") | image(_MAT_DIR + _SUB + \"/\" + \"albedo_sd.png\", mode=\"uv\")\n"
			"material m_decal = pbr(\"#202020\") | layer(\n"
			"  color=decal_proj(_MAT_DIR + _SUB + \"/\" + \"decal_map.png\", pos=(0, 0, 0.5), dir=(0, 0, 1), size=(2, 2), depth=2)\n"
			")\n"
			"material m_decal_stage = pbr(\"#202020\") | decal_proj(_MAT_DIR + _SUB + \"/\" + \"decal_map.png\", pos=(0, 0, 0.5), dir=(0, 0, 1), size=(2, 2), depth=2,\n"
			"  height_map=_MAT_DIR + _SUB + \"/rough_map.png\", normal_map=_MAT_DIR + _SUB + \"/norm_map.png\")\n"
			"box_inline = box(1) | mat(load_mat(_MAT_DIR + \"roof_\" + \"tile.ktx2\", tileable=true))\n";

		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		lang::EvalResult res = ev.eval(src);
		defer res.free();
		assert(res.ok, "Eval failed: %s", res.error);
		test::eq(res.warnings.len(), (sz)0);

		tex::EvalCtx ctx = {
			.pos = { 0.0f, 0.0f, 0.5f },
			.normal = { 0.0f, 0.0f, 1.0f },
			.u = 0.5f,
			.v = 0.5f,
		};

		MatId id_lm = ev.scene.find_material("m_load_mat")!!;
		tex::TexProgram* p_lm = ev.tex_programs.get_ref(id_lm)!!;
		test::eq(p_lm.direct.enabled, true);
		tex::PbrSample s_lm = p_lm.eval(&ctx);
		test::gt(s_lm.albedo.x, 0.7f);
		test::lt(s_lm.albedo.y, 0.35f);

		MatId id_mac = ev.scene.find_material("m_macro")!!;
		tex::TexProgram* p_mac = ev.tex_programs.get_ref(id_mac)!!;
		tex::PbrSample s_mac = p_mac.eval(&ctx);
		test::eq_approx(s_mac.albedo.x, s_lm.albedo.x, delta: 1e-4);

		MatId id_mb = ev.scene.find_material("m_macro_block")!!;
		tex::TexProgram* p_mb = ev.tex_programs.get_ref(id_mb)!!;
		tex::PbrSample s_mb = p_mb.eval(&ctx);
		test::gt(s_mb.albedo.y, 0.65f);
		test::eq_approx(s_mb.roughness, 192.0 / 255.0, delta: 0.02);
		test::eq(s_mb.has_tangent_normal, true);

		MatId id_ckw = ev.scene.find_material("m_color_kw")!!;
		tex::TexProgram* p_ckw = ev.tex_programs.get_ref(id_ckw)!!;
		test::eq(p_ckw.ktx_hint, tex::KtxHint.UASTC);
		tex::PbrSample s_ckw = p_ckw.eval(&ctx);
		test::gt(s_ckw.albedo.y, 0.65f);

		MatId id_tern = ev.scene.find_material("m_ternary")!!;
		tex::TexProgram* p_tern = ev.tex_programs.get_ref(id_tern)!!;
		tex::PbrSample s_tern = p_tern.eval(&ctx);
		test::gt(s_tern.albedo.y, 0.65f);

		MatId id_nodes = ev.scene.find_material("m_img_nodes")!!;
		tex::TexProgram* p_nodes = ev.tex_programs.get_ref(id_nodes)!!;
		tex::PbrSample s_nodes = p_nodes.eval(&ctx);
		test::gt(s_nodes.albedo.y, 0.65f);
		test::eq_approx(s_nodes.roughness, 192.0 / 255.0, delta: 0.02);
		test::eq(s_nodes.has_tangent_normal, true);

		MatId id_stage = ev.scene.find_material("m_img_stage")!!;
		tex::TexProgram* p_stage = ev.tex_programs.get_ref(id_stage)!!;
		tex::PbrSample s_stage = p_stage.eval(&ctx);
		test::gt(s_stage.albedo.z, 0.65f);

		MatId id_decal = ev.scene.find_material("m_decal")!!;
		tex::TexProgram* p_decal = ev.tex_programs.get_ref(id_decal)!!;
		tex::PbrSample s_decal = p_decal.eval(&ctx);
		test::gt(s_decal.albedo.x, 0.75f);
		test::lt(s_decal.albedo.z, 0.25f);

		MatId id_dstage = ev.scene.find_material("m_decal_stage")!!;
		tex::TexProgram* p_dstage = ev.tex_programs.get_ref(id_dstage)!!;
		test::eq(p_dstage.uses_normal_map, true);
		tex::PbrSample s_dstage = p_dstage.eval(&ctx);
		test::gt(s_dstage.albedo.x, 0.75f);
		test::eq(s_dstage.has_tangent_normal, true);
	}

	test::eq(tracker.allocated(), (sz)0);
}

fn void test_string_expr_depth_guard_and_invalid_concat()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		// >32 nested `+` concatenations must fail cleanly with TEX_COMPILE_ERROR and zero leaks.
		DString deep;
		deep.init(mem);
		defer deep.free();
		deep.append_string("material m = load_mat(\"a\"");
		for (int i = 0; i < 40; i++) deep.append_string(" + \"b\"");
		deep.append_string(")");

		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();
		lang::EvalResult res = ev.eval(deep.str_view());
		defer res.free();
		test::eq(res.ok, false);
	}
	test::eq(tracker.allocated(), (sz)0);

	{
		// Mixing string + number in path expression fails cleanly without leaks.
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();
		lang::EvalResult res = ev.eval("_D = \"/tmp/\"\nmaterial m = load_mat(_D + 42)\n");
		defer res.free();
		test::eq(res.ok, false);
		test::eq(res.error.contains("Expected string"), true);
	}
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_load_mesh_supports_string_concat()
{
	String dir = "/tmp/kiln_issue5_obj_load_test";
	kiln_issue5_test_helpers::ensure_clean_dir(dir);
	defer kiln_issue5_test_helpers::remove_dir_quiet(dir);

	String obj_data =
		"v 0 0 0\n"
		"v 1 0 0\n"
		"v 0 1 0\n"
		"v 0 0 1\n"
		"f 1 3 2\n"
		"f 1 2 4\n"
		"f 1 4 3\n"
		"f 2 3 4\n";
	file::save("/tmp/kiln_issue5_obj_load_test/tet.obj", obj_data)!!;

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		lang::EvalResult res = ev.eval(
			"_DIR = \"/tmp/kiln_issue5_obj_load_test/\"\n"
			"part = load(_DIR + \"tet\" + \".obj\")\n"
		);
		defer res.free();
		assert(res.ok, "load(_DIR + ...) failed: %s", res.error);
		test::eq(ev.scene.parts.len(), (sz)1);
		test::eq(ev.scene.parts[0].mesh.verts.len(), (sz)4);
		test::eq(ev.scene.parts[0].mesh.faces.len(), (sz)4);
	}
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_pbr_const_bump_warnings_and_no_false_positives()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		// 1. pbr(color=#888, height=fbm(4), bump=0.04) emits a warning mentioning normal_strength.
		lang::EvalResult r_warn = ev.eval("material m_warn = pbr(color=\"#888\", height=fbm(4), bump=0.04)\n");
		defer r_warn.free();
		assert(r_warn.ok, "Eval failed: %s", r_warn.error);
		test::eq(r_warn.warnings.len(), (sz)1);
		test::eq(kiln_issue5_test_helpers::warnings_contain(&r_warn, "normal_strength"), true);

		// Inline mat(pbr(...)) also emits the warning.
		lang::EvalResult r_inline = ev.eval("box_w = box(1) | mat(pbr(color=\"#888\", height=fbm(4), bump=0.04))\n");
		defer r_inline.free();
		assert(r_inline.ok, "Inline eval failed: %s", r_inline.error);
		test::eq(r_inline.warnings.len(), (sz)1);
		test::eq(kiln_issue5_test_helpers::warnings_contain(&r_inline, "normal_strength"), true);

		// 2. pbr(color=#888, height=fbm(4), normal_strength=0.1) emits NO warning.
		lang::EvalResult r_ns = ev.eval("material m_ns = pbr(color=\"#888\", height=fbm(4), normal_strength=0.1)\n");
		defer r_ns.free();
		assert(r_ns.ok, "Eval failed: %s", r_ns.error);
		test::eq(r_ns.warnings.len(), (sz)0);

		// 3. pbr(color=#888, height=fbm(4), bump=fbm(16) * 0.05) emits NO warning.
		lang::EvalResult r_proc = ev.eval("material m_proc = pbr(color=\"#888\", height=fbm(4), bump=fbm(16) * 0.05)\n");
		defer r_proc.free();
		assert(r_proc.ok, "Eval failed: %s", r_proc.error);
		test::eq(r_proc.warnings.len(), (sz)0);

		// 4. pbr(color=#888) | layer(color=#444, bump=0.05, mask=fbm(4) > 0.5) emits NO warning.
		lang::EvalResult r_layer = ev.eval(
			"material m_layer = pbr(color=\"#888\") | layer(color=\"#444\", bump=0.05, mask=fbm(4) > 0.5)\n"
		);
		defer r_layer.free();
		assert(r_layer.ok, "Eval failed: %s", r_layer.error);
		test::eq(r_layer.warnings.len(), (sz)0);

		// 5. Explicit bump=0.0 emits NO warning.
		lang::EvalResult r_zero = ev.eval("material m_zero = pbr(color=\"#888\", height=fbm(4), bump=0.0)\n");
		defer r_zero.free();
		assert(r_zero.ok, "Eval failed: %s", r_zero.error);
		test::eq(r_zero.warnings.len(), (sz)0);

		// 6. pbr(color=#888, bump=0.04) without height= also warns.
		lang::EvalResult r_only_bump = ev.eval("material m_only_bump = pbr(color=\"#888\", bump=0.04)\n");
		defer r_only_bump.free();
		assert(r_only_bump.ok, "Eval failed: %s", r_only_bump.error);
		test::eq(r_only_bump.warnings.len(), (sz)1);

		// 7. Failed compilation must not leak or leave stray warnings.
		lang::EvalResult r_err = ev.eval(
			"material m_bad = pbr(color=\"#888\", height=fbm(4), bump=0.04) | unknown_stage()\n"
		);
		defer r_err.free();
		test::eq(r_err.ok, false);
		test::eq(r_err.warnings.len(), (sz)0);
	}
	test::eq(tracker.allocated(), (sz)0);

	// Direct tex::compile_tex_program warning collection test (with and without compile failure).
	{
		DString err;
		err.init(&tracker);
		defer err.free();

		List {String} warns;
		warns.init(&tracker);
		defer
		{
			foreach (w : warns) alloc::free(&tracker, w);
			warns.free();
		}

		lang::Program ast_ok = lang::parse_program(
			"material m = pbr(color=\"#888\", height=fbm(4), bump=0.04)\n", &tracker, &err)!!;
		defer ast_ok.free();
		tex::TexProgram prog = tex::compile_tex_program(
			&ast_ok, ast_ok.stmt(ast_ok.top_stmts[0]).material.value,
			allocator: &tracker, err_out: &err, warnings_out: &warns, warn_alloc: &tracker)!!;
		defer prog.free();
		test::eq(warns.len(), (sz)1);
		test::eq(warns[0].contains("normal_strength"), true);

		lang::Program ast_bad = lang::parse_program(
			"material m = pbr(color=\"#888\", height=fbm(4), bump=0.04) | nonexistent_op()\n", &tracker, &err)!!;
		defer ast_bad.free();
		tex::TexProgram? bad = tex::compile_tex_program(
			&ast_bad, ast_bad.stmt(ast_bad.top_stmts[0]).material.value,
			allocator: &tracker, err_out: &err, warnings_out: &warns, warn_alloc: &tracker);
		test::@error(bad, tex::TEX_COMPILE_ERROR);
		// Failed compile must not add any extra warning.
		test::eq(warns.len(), (sz)1);
	}
	test::eq(tracker.allocated(), (sz)0);
}
