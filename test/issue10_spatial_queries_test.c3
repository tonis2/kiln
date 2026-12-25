module kiln_issue10_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;

macro double @eval_num_tracked(lang::Evaluator* ev, String expr, Allocator a)
{
	String s = ev.eval_expr_to_string(expr, a)!!;
	defer alloc::free(a, s);
	return s.to_double()!!;
}

fn void test_bounds_and_face_plane_queries()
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
			"wing2 = box(4, 3, 2) | tag(\"east_wall\", faces=right) | rot(0, 17, 0) | move(10, 1.5, -5)\n"
			"grp = group(w = wing2, cap = box(1, 1, 1) | move(10, 3.5, -5))\n"
			"b_mesh = bounds(wing2)\n"
			"b_pipe = wing2 | bounds()\n"
			"b_name = bounds(\"wing2\")\n"
			"b_grp = bounds(grp)\n"
			"b_list = bounds([wing2, (20, 0, 0)])\n"
			"pl_right = face_plane(wing2, right)\n"
			"pl_tag = face_plane(wing2, tag=\"east_wall\")\n"
			"pl_grp = face_plane(grp, top)\n"
		);
		test::eq(res.ok, true);
		res.free();

		// World-space AABB checks via eval_expr_to_string.
		String b_name_min = ev.eval_expr_to_string("b_name.min", &tracker)!!;
		defer alloc::free(&tracker, b_name_min);
		String b_mesh_min = ev.eval_expr_to_string("b_mesh.min", &tracker)!!;
		defer alloc::free(&tracker, b_mesh_min);
		String b_pipe_min = ev.eval_expr_to_string("b_pipe.min", &tracker)!!;
		defer alloc::free(&tracker, b_pipe_min);
		test::eq(b_name_min, b_mesh_min);
		test::eq(b_pipe_min, b_mesh_min);

		String b_list_max_x = ev.eval_expr_to_string("b_list.max.x", &tracker)!!;
		defer alloc::free(&tracker, b_list_max_x);
		test::eq(b_list_max_x, "20");

		String b_grp_max_y = ev.eval_expr_to_string("b_grp.max.y", &tracker)!!;
		defer alloc::free(&tracker, b_grp_max_y);
		test::eq(b_grp_max_y, "4");

		// Analytic plane for right face of box(4,3,2) rotated yaw=+17 deg and moved to (10,1.5,-5).
		double rad = kmath::deg_to_rad(17.0);
		Vec3d exp_n = { math::cos(rad), 0.0, -math::sin(rad) };
		Vec3d exp_c = { 10.0 + 2.0 * math::cos(rad), 1.5, -5.0 - 2.0 * math::sin(rad) };
		double exp_d = exp_n.dot(exp_c);

		double nx = @eval_num_tracked(&ev, "pl_right.normal.x", &tracker);
		double nz = @eval_num_tracked(&ev, "pl_right.normal.z", &tracker);
		double dd = @eval_num_tracked(&ev, "pl_right.offset", &tracker);
		double tnx = @eval_num_tracked(&ev, "pl_tag.normal.x", &tracker);
		double tdd = @eval_num_tracked(&ev, "pl_tag.offset", &tracker);
		double gny = @eval_num_tracked(&ev, "pl_grp.normal.y", &tracker);
		double gdd = @eval_num_tracked(&ev, "pl_grp.offset", &tracker);
		test::eq_approx(nx, exp_n.x, delta: 1e-4);
		test::eq_approx(nz, exp_n.z, delta: 1e-4);
		test::eq_approx(dd, exp_d, delta: 1e-4);
		test::eq_approx(tnx, exp_n.x, delta: 1e-4);
		test::eq_approx(tdd, exp_d, delta: 1e-4);
		// Area-weighted top plane of grp: wing2 top (area 8, y=3) + cap top (area 1, y=4) => (24 + 4) / 9.
		test::eq_approx(gny, 1.0, delta: 1e-4);
		test::eq_approx(gdd, 28.0 / 9.0, delta: 1e-4);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_bisect_plane_and_trim_against()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		// Wing 2 rotated +17 deg + east gate aligned to x=6: infill trimmed flush between both.
		lang::EvalResult res = ev.eval(
			"wing2 = box(4, 4, 4) | tag(\"east_wall\", faces=right) | rot(0, 17, 0) | move(0, 2, 0)\n"
			"gate = box(2, 5, 8) | move(7, 2.5, 0)\n"
			"pl_w2 = face_plane(wing2, right)\n"
			"by_kw = box(8, 3, 4) | move(3, 1.5, 0) | bisect(plane=pl_w2, clear_inner=true)\n"
			"by_pos = box(8, 3, 4) | move(3, 1.5, 0) | bisect(pl_w2, true)\n"
			"infill = box(10, 3, 3) | move(3, 1.5, 0) | trim_against(wing2, right, embed=0.02) | trim_against(gate, left, embed=0.02)\n"
			"by_tag = box(10, 3, 3) | move(3, 1.5, 0) | trim_against(wing2, tag=\"east_wall\", embed=0.0)\n"
			"spaced = box(8, 2, 2) | move(5, 1.0, 0) | trim_against(gate, left, gap=0.1)\n"
			"by_pl = box(10, 3, 3) | move(3, 1.5, 0) | trim_against(plane=pl_w2, embed=0.0)\n"
			"auto_side = box(10, 3, 3) | move(6, 1.5, 0) | trim_against(wing2)\n"
		);
		test::eq(res.ok, true);
		res.free();

		double rad = kmath::deg_to_rad(17.0);
		Vec3d w2_n = { math::cos(rad), 0.0, -math::sin(rad) };
		double w2_d = 2.0;

		foreach (&p : ev.scene.parts)
		{
			if (p.name == "wing2" || p.name == "gate") continue;
			MeshInvariants inv = mesh::check_invariants(&p.mesh);
			test::eq(inv.ok, true);
			test::eq(inv.watertight, true);
			test::eq(inv.non_manifold_edges, (sz)0);
		}

		PolyMesh* infill = &ev.scene.find_part("infill")!!.mesh;
		double min_dot_w2 = double::max;
		double max_x = -double::max;
		foreach (v : infill.verts)
		{
			double d = v.dot(w2_n);
			if (d < min_dot_w2) min_dot_w2 = d;
			if (v.x > max_x) max_x = v.x;
		}
		// Embedded 0.02m into wing2's outward plane and 0.02m into gate's west face (x=6.0).
		test::eq_approx(min_dot_w2, w2_d - 0.02, delta: 1e-6);
		test::eq_approx(max_x, 6.02, delta: 1e-6);

		// `spaced` has exact 0.1m gap to `gate` measured via `measure_scene_pair_distance`.
		mesh::MeshDistanceReport d_gap = mesh::measure_scene_pair_distance(&ev.scene, "spaced", "gate")!!;
		test::eq(d_gap.status, mesh::DistanceStatus.DISJOINT);
		test::eq_approx(d_gap.distance, 0.1, delta: 1e-4);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_frame_xform_point_and_dir_roundtrip()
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
			"fr = frame(pos=(3, -1, 5), rot=(15, 37, -22), scale=(2, 0.5, 1.5))\n"
			"pt = (1.2, 0.8, -0.4)\n"
			"wp = xform_point(pt, frame=fr)\n"
			"rp = wp | xform_point(frame=fr, inverse=true)\n"
			"pts_w = [pt, (0, 1, 0)] | xform_point(frame=fr)\n"
			"d_fwd = xform_dir((0, 0, 1), rot=(15, 37, -22))\n"
			"d_back = d_fwd | xform_dir(frame=fr, inverse=true)\n"
			"ref_box = box(0.2, 0.2, 0.2) | move(pt) | scale(2, 0.5, 1.5) | rot(15, 37, -22) | move(3, -1, 5)\n"
		);
		test::eq(res.ok, true);
		res.free();

		// `xform_point` matches Kiln's own `scale | rot | move` pipeline to machine precision.
		double wpx = @eval_num_tracked(&ev, "wp.x", &tracker);
		double wpy = @eval_num_tracked(&ev, "wp.y", &tracker);
		double wpz = @eval_num_tracked(&ev, "wp.z", &tracker);
		Vec3d box_c = ev.scene.find_part("ref_box")!!.mesh.aabb().center();
		test::eq_approx(wpx, box_c.x, delta: 1e-4);
		test::eq_approx(wpy, box_c.y, delta: 1e-4);
		test::eq_approx(wpz, box_c.z, delta: 1e-4);

		// Forward + inverse roundtrip recovers original local point and direction.
		double rpx = @eval_num_tracked(&ev, "rp.x", &tracker);
		double rpy = @eval_num_tracked(&ev, "rp.y", &tracker);
		double rpz = @eval_num_tracked(&ev, "rp.z", &tracker);
		test::eq_approx(rpx, 1.2, delta: 1e-5);
		test::eq_approx(rpy, 0.8, delta: 1e-5);
		test::eq_approx(rpz, -0.4, delta: 1e-5);

		double fz_x = @eval_num_tracked(&ev, "d_fwd.x", &tracker);
		double fr_fwd_x = @eval_num_tracked(&ev, "fr.forward.x", &tracker);
		test::eq_approx(fz_x, fr_fwd_x, delta: 1e-5);

		double dbz = @eval_num_tracked(&ev, "d_back.z", &tracker);
		test::eq_approx(dbz, 1.0, delta: 1e-5);

		// Zero scale cannot be inverted.
		lang::EvalResult bad = ev.eval("bad = xform_point((1,2,3), scale=(0,1,1), inverse=true)");
		test::eq(bad.ok, false);
		bad.free();
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_spec_issue10_spatial_queries()
{
	String sel = lang::get_spec("selectors");
	test::eq(sel.contains("bounds("), true);
	test::eq(sel.contains("face_plane("), true);

	String modeling = lang::get_spec("modeling");
	test::eq(modeling.contains("trim_against("), true);
	test::eq(modeling.contains("frame("), true);
	test::eq(modeling.contains("xform_"), true);
	test::eq(modeling.contains("plane="), true);
}
