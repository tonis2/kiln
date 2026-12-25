module kiln_issue9_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::lang;
import kiln::mesh;
import kiln::server;

fn void test_lint_severity_parse_and_filter()
{
	test::eq(mesh::parse_lint_severity("info")!!, mesh::LintSeverity.INFO);
	test::eq(mesh::parse_lint_severity("INFO")!!, mesh::LintSeverity.INFO);
	test::eq(mesh::parse_lint_severity("warn")!!, mesh::LintSeverity.WARNING);
	test::eq(mesh::parse_lint_severity("Warning")!!, mesh::LintSeverity.WARNING);
	test::eq(mesh::parse_lint_severity("err")!!, mesh::LintSeverity.ERROR);
	test::eq(mesh::parse_lint_severity("ERROR")!!, mesh::LintSeverity.ERROR);
	test::@error(mesh::parse_lint_severity("fatal"), mesh::INVALID_LINT_SEVERITY);

	test::eq(mesh::lint_severity_passes("info", INFO), true);
	test::eq(mesh::lint_severity_passes("warning", INFO), true);
	test::eq(mesh::lint_severity_passes("error", INFO), true);
	test::eq(mesh::lint_severity_passes("info", WARNING), false);
	test::eq(mesh::lint_severity_passes("warning", WARNING), true);
	test::eq(mesh::lint_severity_passes("error", WARNING), true);
	test::eq(mesh::lint_severity_passes("info", ERROR), false);
	test::eq(mesh::lint_severity_passes("warning", ERROR), false);
	test::eq(mesh::lint_severity_passes("error", ERROR), true);
}

fn void test_inspect_multi_part_match_severity_and_compact()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		mesh::Scene scene;
		scene.init(&tracker);
		defer scene.free();

		// Part 1: tiled UVs -> info `uv_overlap`.
		PolyMesh road = mesh::prim_box(4.0, 0.2, 4.0, &tracker)!!;
		mesh::op_move(&road, 0.0, 0.1, 0.0);
		road.uvs_auto = false;
		scene.set_part("corner_road_a", road);

		// Part 2 & 3: intersecting boxes -> warning `intersecting`.
		PolyMesh h_a = mesh::prim_box(2.0, 2.0, 2.0, &tracker)!!;
		mesh::op_move(&h_a, 10.0, 1.0, 0.0);
		scene.set_part("corner_house_a", h_a);

		PolyMesh h_b = mesh::prim_box(2.0, 2.0, 2.0, &tracker)!!;
		mesh::op_move(&h_b, 11.5, 1.0, 0.0);
		scene.set_part("corner_house_b", h_b);

		// Part 4: open plane -> error `non_watertight`.
		PolyMesh open_p = mesh::prim_plane(1.0, 1.0, 1, 1, &tracker)!!;
		mesh::op_move(&open_p, -10.0, 0.0, 0.0);
		scene.set_part("broken_plane", open_p);

		// Part 5: unrelated distant box.
		PolyMesh far_box = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		mesh::op_move(&far_box, 50.0, 0.5, 0.0);
		scene.set_part("unrelated_box", far_box);

		// Multi-part JSON filter.
		String[2] parts = { "corner_house_a", "broken_plane" };
		server::InspectFilter f_parts = { .parts = parts[..], .min_severity = INFO };
		String j_parts = server::format_inspect_json_filtered(&scene, f_parts, true, &tracker);
		defer alloc::free(&tracker, j_parts);
		test::eq(j_parts.contains(`"corner_house_a"`), true);
		test::eq(j_parts.contains(`"broken_plane"`), true);
		test::eq(j_parts.contains(`"unrelated_box"`), false);

		// Substring match (case-insensitive) + WARNING severity suppresses INFO `uv_overlap`.
		String[1] matches = { "CORNER" };
		server::InspectFilter f_warn = { .match_substrs = matches[..], .min_severity = WARNING };
		String j_warn = server::format_inspect_json_filtered(&scene, f_warn, true, &tracker);
		defer alloc::free(&tracker, j_warn);
		test::eq(j_warn.contains(`"corner_road_a"`), true);
		test::eq(j_warn.contains(`"corner_house_a"`), true);
		test::eq(j_warn.contains(`"unrelated_box"`), false);
		test::eq(j_warn.contains(`"code":"intersecting"`), true);
		test::eq(j_warn.contains(`"code":"uv_overlap"`), false);

		// ERROR severity keeps only `non_watertight`.
		server::InspectFilter f_err = { .min_severity = ERROR };
		String compact_err = server::format_inspect_compact(&scene, f_err, true, &tracker);
		defer alloc::free(&tracker, compact_err);
		test::eq(compact_err.contains("scene: 5/5 parts"), true);
		test::eq(compact_err.contains("[ERROR] non_watertight broken_plane"), true);
		test::eq(compact_err.contains("[WARN]"), false);
		test::eq(compact_err.contains("[INFO]"), false);
		test::eq(compact_err.contains("ok=false wt=false"), true);
		test::eq(compact_err.contains("bounds=["), true);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_measure_scene_pair_distance_and_format()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		mesh::Scene scene;
		scene.init(&tracker);
		defer scene.free();

		// 1. Disjoint boxes separated by exactly 2.5m along X.
		PolyMesh a = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		mesh::op_move(&a, 0.0, 0.5, 0.0); // x in [-0.5, 0.5]
		scene.set_part("a", a);

		PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		mesh::op_move(&b, 3.5, 0.5, 0.0); // x in [3.0, 4.0]
		scene.set_part("b", b);

		mesh::MeshDistanceReport r_disj = mesh::measure_scene_pair_distance(&scene, "a", "b")!!;
		test::eq(r_disj.status, mesh::DistanceStatus.DISJOINT);
		test::eq_approx(r_disj.distance, 2.5, delta: 1e-4);
		test::eq_approx(r_disj.penetration, 0.0, delta: 1e-6);
		test::eq_approx(r_disj.point_a.x, 0.5, delta: 1e-4);
		test::eq_approx(r_disj.point_b.x, 3.0, delta: 1e-4);

		String dj = server::format_distance_report("a", "b", &r_disj, false, &tracker);
		defer alloc::free(&tracker, dj);
		test::eq(dj.contains(`"status":"disjoint"`), true);
		test::eq(dj.contains(`"delta":`), true);

		String dc = server::format_distance_report("a", "b", &r_disj, true, &tracker);
		defer alloc::free(&tracker, dc);
		test::eq(dc.contains("status: disjoint"), true);
		test::eq(dc.contains("distance=2.5m"), true);

		// 2. Touching boxes flush at x = 0.5.
		PolyMesh c = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		mesh::op_move(&c, 1.0, 0.5, 0.0); // x in [0.5, 1.5]
		scene.set_part("c", c);
		mesh::MeshDistanceReport r_touch = mesh::measure_scene_pair_distance(&scene, "a", "c")!!;
		test::eq(r_touch.status, mesh::DistanceStatus.CONTACT);
		test::eq_approx(r_touch.distance, 0.0, delta: 1e-4);

		// 3. Nested group children intersecting by 0.4m.
		mesh::SceneGroup grp;
		grp.init(&tracker);
		PolyMesh ga = mesh::prim_box(2.0, 2.0, 2.0, &tracker)!!;
		mesh::op_move(&ga, 0.0, 1.0, 10.0);
		PolyMesh gb = mesh::prim_box(2.0, 2.0, 2.0, &tracker)!!;
		mesh::op_move(&gb, 1.6, 1.0, 10.0);
		grp.add_mesh("child_a", ga);
		grp.add_mesh("child_b", gb);
		scene.set_group("grp", grp);

		mesh::MeshDistanceReport r_int = mesh::measure_scene_pair_distance(&scene, "grp/child_a", "grp/child_b")!!;
		test::eq(r_int.status, mesh::DistanceStatus.INTERSECTING);
		test::gt(r_int.penetration, 0.1);

		test::@error(mesh::measure_scene_pair_distance(&scene, "a", "missing"), mesh::PART_NOT_FOUND);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_evaluator_eval_expr_to_string()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		lang::EvalResult res = ev.eval(
			"w = 3\n"
			"cube = box(2, 4, 6) | move(1, 2, 3)\n"
		);
		test::eq(res.ok, true);
		res.free();

		String s_num = ev.eval_expr_to_string("w * 4 + 0.5", &tracker)!!;
		defer alloc::free(&tracker, s_num);
		test::eq(s_num, "12.5");

		String s_tup = ev.eval_expr_to_string("cube.center", &tracker)!!;
		defer alloc::free(&tracker, s_tup);
		test::eq(s_tup, "(1, 2, 3)");

		String s_list = ev.eval_expr_to_string("[1, 2, 3]", &tracker)!!;
		defer alloc::free(&tracker, s_list);
		test::eq(s_list, "[1, 2, 3]");

		String s_rec = ev.eval_expr_to_string("{a: 1, b: \"hi\"}", &tracker)!!;
		defer alloc::free(&tracker, s_rec);
		test::eq(s_rec, `{a: 1, b: "hi"}`);

		String s_min = ev.eval_expr_to_string("cube.min", &tracker)!!;
		defer alloc::free(&tracker, s_min);
		test::eq(s_min, "(0, 0, 0)");

		// Statements (assignments) are rejected by --print.
		test::@error(ev.eval_expr_to_string("x = 5", &tracker), lang::EVAL_ERROR);
		test::@error(ev.eval_expr_to_string("unknown_var", &tracker), lang::EVAL_ERROR);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
