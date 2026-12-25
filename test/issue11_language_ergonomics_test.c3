module kiln_issue11_test @test;

import std::collections::list;
import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;

macro double @eval_num(lang::Evaluator* ev, String expr, Allocator a)
{
	String s = ev.eval_expr_to_string(expr, a)!!;
	defer alloc::free(a, s);
	return s.to_double()!!;
}

macro String @eval_str(lang::Evaluator* ev, String expr, Allocator a)
{
	return ev.eval_expr_to_string(expr, a)!!;
}

fn void test_mesh_add_variadic_merge_assemble_and_with()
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
			"a = box(1, 1, 1)\n"
			"b = box(1, 1, 1) | move(2, 0, 0)\n"
			"sum_m = a\n"
			"  + b\n"
			"var_m = merge(empty(), a, b)\n"
			"asm_m = assemble {\n"
			"  h = 2\n"
			"  box(1, h, 1) | move(0, 1, 0)\n"
			"  [box(0.5) | move(i, 0.25, 0) for i in range(3)]\n"
			"  if false { box(10) }\n"
			"}\n"
			"asm_empty = assemble {}\n"
			"mrg_blk = merge {\n"
			"  a\n"
			"  b\n"
			"}\n"
			"with_m = with tag(\"beam\") | move(0, 3, 0) {\n"
			"  box(2, 0.4, 0.4)\n"
			"  box(0.4, 1, 0.4) | move(0, 0.5, 0)\n"
			"}\n"
			"fr = frame(pos=(4, 1, -2), rot=(0, 30, 0))\n"
			"with_xf = with xform(fr) {\n"
			"  box(1, 2, 1)\n"
			"}\n"
			"with_sym = with sym(x) {\n"
			"  box(1, 1, 1) | move(1.5, 0, 0)\n"
			"}\n"
			"with_sdf = with move(1, 2, 3) {\n"
			"  sdf_sphere(0.5)\n"
			"} | sdf_mesh(res=16)\n"
			"with_grp = with move(0, 5, 0) {\n"
			"  group(p = box(1))\n"
			"}\n"
			"with_empty = with tag(\"empty_tag\") {\n"
			"  if false { box(1) }\n"
			"}\n"
		);
		test::eq(res.ok, true);
		res.free();

		test::eq_approx(@eval_num(&ev, "sum_m.min.x", &tracker), -0.5, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "sum_m.max.x", &tracker), 2.5, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "var_m.max.x", &tracker), 2.5, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "asm_m.max.x", &tracker), 2.25, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "asm_m.max.y", &tracker), 2.0, delta: 1e-4);
		test::eq(ev.scene.find_part("asm_empty")!!.mesh.is_empty(), true);
		test::eq(ev.scene.find_part("with_empty")!!.mesh.is_empty(), true);
		test::eq_approx(@eval_num(&ev, "mrg_blk.max.x", &tracker), 2.5, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "with_m.min.y", &tracker), 2.8, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "with_m.max.y", &tracker), 4.0, delta: 1e-4);
		test::eq(ev.scene.find_part("with_m")!!.mesh.has_region_tag("beam"), true);
		test::eq_approx(@eval_num(&ev, "with_xf.center.x", &tracker), 4.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "with_xf.center.y", &tracker), 1.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "with_xf.center.z", &tracker), -2.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "with_sym.min.x", &tracker), -2.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "with_sym.max.x", &tracker), 2.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "with_sdf.center.x", &tracker), 1.0, delta: 0.15);
		test::eq_approx(@eval_num(&ev, "with_sdf.center.y", &tracker), 2.0, delta: 0.15);
		test::eq_approx(@eval_num(&ev, "with_grp.center.y", &tracker), 5.0, delta: 1e-4);

		// Invalid bare scalar inside `assemble` errors cleanly.
		lang::EvalResult bad = ev.eval("bad_asm = assemble { 123 }");
		test::eq(bad.ok, false);
		bad.free();
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_expr_blocks_lambdas_closures_and_trailing_blocks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		// Define top-level lambdas in a separate eval call to verify program retention.
		lang::EvalResult r1 = ev.eval(
			"double_it = x => x * 2\n"
			"add_pair = (a, b=10) => a + b\n"
			"make_adder = k => (x => x + k)\n"
			"add5 = make_adder(5)\n"
			"zero_fn = () => 7\n"
			"def pairs_x(dx, body) = assemble {\n"
			"  body() | move(-dx, 0, 0)\n"
			"  body() | move(dx, 0, 0)\n"
			"}\n"
			"def on_arc(r, n, body) = assemble {\n"
			"  [body(i, i * 90) | move(cosd(i * 90) * r, 0, sind(i * 90) * r) for i in range(n)]\n"
			"}\n"
		);
		test::eq(r1.ok, true);
		r1.free();

		lang::EvalResult r2 = ev.eval(
			"nums = [{ t = i * 2; t + 1 } for i in range(4)]\n"
			"tern = true ? { v = 3; v * 4 } : 0\n"
			"piped = 6 | (x => x + 1)\n"
			"d_val = double_it(9)\n"
			"ap1 = add_pair(3)\n"
			"ap2 = add_pair(3, 4)\n"
			"cl_val = add5(11)\n"
			"z_val = zero_fn()\n"
			"posts = pairs_x(1.5) {\n"
			"  box(0.2, 2, 0.2) | move(0, 1, 0)\n"
			"  box(0.4, 0.1, 0.4) | move(0, 2, 0)\n"
			"}\n"
			"arc0 = on_arc(2, 3) {\n"
			"  box(0.5, 1, 0.5)\n"
			"}\n"
			"arc1 = on_arc(2, 3) { i, a =>\n"
			"  box(0.4, 1 + i, 0.4) | ry(a)\n"
			"}\n"
			"def shadow_test(rx) = box(1, 2, 1) | rx(90)\n"
			"sh = shadow_test(42)\n"
			"checkpoint(\"with_lam\")\n"
			"del(\"double_it\")\n"
			"rollback(\"with_lam\")\n"
			"d_after = double_it(12)\n"
		);
		test::eq(r2.ok, true);
		r2.free();

		String nums_s = @eval_str(&ev, "nums", &tracker);
		defer alloc::free(&tracker, nums_s);
		test::eq(nums_s, "[1, 3, 5, 7]");
		test::eq_approx(@eval_num(&ev, "tern", &tracker), 12.0, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "piped", &tracker), 7.0, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "d_val", &tracker), 18.0, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "ap1", &tracker), 13.0, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "ap2", &tracker), 7.0, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "cl_val", &tracker), 16.0, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "z_val", &tracker), 7.0, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "d_after", &tracker), 24.0, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "posts.min.x", &tracker), -1.7, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "posts.max.x", &tracker), 1.7, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "arc0.max.x", &tracker), 2.25, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "arc1.max.y", &tracker), 1.5, delta: 1e-4);
		// `rx=42` numeric param must not shadow the `rx()` rotation builtin.
		test::eq_approx(@eval_num(&ev, "sh.size.z", &tracker), 2.0, delta: 1e-4);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_interval_and_anchored_primitives()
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
			"b_iv = box(x=(1, 5), y=(0, 3), z=(-2, 4))\n"
			"b_mix = box(w=2, y=(0, 4), d=6, anchor=left)\n"
			"b_mm = box(min=(-1, 2, -3), max=(2, 5, 1))\n"
			"b_fn = box_bounds((0, 1, 2), (3, 4, 5))\n"
			"b_rec = box_bounds(bounds(b_iv))\n"
			"b_anc = box(2, 4, 6, anchor=\"bottom\")\n"
			"b_tup = box(2, 4, 6, anchor=(-1, -1, 1))\n"
			"c_bot = cyl(0.5, 3, anchor=bottom)\n"
			"c_x = cyl(0.5, 4, axis=x, anchor=\"left\")\n"
			"cn_top = cone(0.8, 0.2, 2, anchor=top)\n"
		);
		test::eq(res.ok, true);
		res.free();

		test::eq_approx(@eval_num(&ev, "b_iv.min.x", &tracker), 1.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "b_iv.max.x", &tracker), 5.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "b_iv.min.y", &tracker), 0.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "b_iv.max.y", &tracker), 3.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "b_iv.min.z", &tracker), -2.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "b_iv.max.z", &tracker), 4.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "b_mix.min.x", &tracker), 0.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "b_mix.max.x", &tracker), 2.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "b_mix.min.y", &tracker), 0.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "b_mix.max.y", &tracker), 4.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "b_mm.min.x", &tracker), -1.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "b_mm.max.y", &tracker), 5.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "b_fn.min.z", &tracker), 2.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "b_fn.max.z", &tracker), 5.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "b_rec.max.x", &tracker), 5.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "b_anc.min.y", &tracker), 0.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "b_anc.max.y", &tracker), 4.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "b_tup.min.x", &tracker), 0.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "b_tup.min.y", &tracker), 0.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "b_tup.max.z", &tracker), 0.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "c_bot.min.y", &tracker), 0.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "c_bot.max.y", &tracker), 3.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "c_x.min.x", &tracker), 0.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "c_x.max.x", &tracker), 4.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "cn_top.max.y", &tracker), 0.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "cn_top.min.y", &tracker), -2.0, delta: 1e-4);

		lang::EvalResult bad1 = ev.eval("x = box(x=(3, 1), y=(0, 2), z=(0, 2))");
		test::eq(bad1.ok, false);
		bad1.free();

		lang::EvalResult bad2 = ev.eval("x = box(w=2, x=(0, 2), y=(0, 2), z=(0, 2))");
		test::eq(bad2.ok, false);
		bad2.free();

		lang::EvalResult bad3 = ev.eval("x = box(x=(0, 2), y=(0, 2), z=(0, 2), anchor=bottom)");
		test::eq(bad3.ok, false);
		bad3.free();
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_tuple_arithmetic_and_destructuring()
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
			"p = (1, 2, 3)\n"
			"q = (4, 5, 6)\n"
			"t_add = p + q\n"
			"t_sub = q - p\n"
			"t_mul = p * 2\n"
			"t_lmul = 3 * (2, -1)\n"
			"t_div = (10, 20) / (2, 5)\n"
			"t_neg = -p\n"
			"t_lerp = lerp((0, 10, 20), (10, 20, 40), 0.25)\n"
			"t_lerp_v = mix((0, 0), (10, 20), (0.2, 0.5))\n"
			"px, py, pz = p\n"
			"(u, v) = (7, 9)\n"
			"_, mid, _ = (100, 200, 300)\n"
			"unpacked_blk = { a, b = (3, 8); a * b }\n"
			"comp1 = [a + b for a, b in [(1, 2), (3, 4)]]\n"
			"comp2 = [x * y for (x, y) in [(2, 5), (3, 6)]]\n"
		);
		test::eq(res.ok, true);
		res.free();

		String s_add = @eval_str(&ev, "t_add", &tracker); defer alloc::free(&tracker, s_add);
		String s_sub = @eval_str(&ev, "t_sub", &tracker); defer alloc::free(&tracker, s_sub);
		String s_mul = @eval_str(&ev, "t_mul", &tracker); defer alloc::free(&tracker, s_mul);
		String s_lmul = @eval_str(&ev, "t_lmul", &tracker); defer alloc::free(&tracker, s_lmul);
		String s_div = @eval_str(&ev, "t_div", &tracker); defer alloc::free(&tracker, s_div);
		String s_neg = @eval_str(&ev, "t_neg", &tracker); defer alloc::free(&tracker, s_neg);
		String s_lerp = @eval_str(&ev, "t_lerp", &tracker); defer alloc::free(&tracker, s_lerp);
		String s_lerpv = @eval_str(&ev, "t_lerp_v", &tracker); defer alloc::free(&tracker, s_lerpv);
		String s_c1 = @eval_str(&ev, "comp1", &tracker); defer alloc::free(&tracker, s_c1);
		String s_c2 = @eval_str(&ev, "comp2", &tracker); defer alloc::free(&tracker, s_c2);
		test::eq(s_add, "(5, 7, 9)");
		test::eq(s_sub, "(3, 3, 3)");
		test::eq(s_mul, "(2, 4, 6)");
		test::eq(s_lmul, "(6, -3)");
		test::eq(s_div, "(5, 4)");
		test::eq(s_neg, "(-1, -2, -3)");
		test::eq(s_lerp, "(2.5, 12.5, 25)");
		test::eq(s_lerpv, "(2, 10)");
		test::eq_approx(@eval_num(&ev, "px + py + pz", &tracker), 6.0, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "u + v", &tracker), 16.0, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "mid", &tracker), 200.0, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "unpacked_blk", &tracker), 24.0, delta: 1e-6);
		test::eq(s_c1, "[3, 7]");
		test::eq(s_c2, "[10, 18]");

		lang::EvalResult bad_len = ev.eval("z = (1, 2) + (1, 2, 3)");
		test::eq(bad_len.ok, false);
		bad_len.free();

		lang::EvalResult bad_div = ev.eval("z = (1, 2) / (1, 0)");
		test::eq(bad_div.ok, false);
		bad_div.free();
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_xform_axis_helpers_degree_trig_linspace_and_2d_profiles()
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
			"fr = frame(pos=(5, 2, -3), rot=(10, 35, 0), scale=(1.5, 2.0, 0.5))\n"
			"orig = box(2, 1, 3) | move(1, 0.5, 0)\n"
			"rt = orig | xform(fr) | xform(fr, inverse=true)\n"
			"pt_f = xform_point((1, 0.5, 0), frame=fr)\n"
			"box_f = box(0.2) | move(1, 0.5, 0) | xform(fr)\n"
			"grp_xf = group(a = box(1)) | xform(fr) | xform(fr, inverse=true)\n"
			"sock_xf = socket(pos=(1, 0, 0)) | xform(fr) | xform(fr, inverse=true)\n"
			"inst_xf = box(0.5) | array(2, 1, 0, 0, instanced=true) | xform(fr) | xform(fr, inverse=true)\n"
			"sdf_xf = sdf_box(1, 1, 1) | xform(fr) | xform(fr, inverse=true) | sdf_mesh(res=16)\n"
			"rot_b = box(1, 2, 4) | rx(90) | move(z=2)\n"
			"s30 = sind(30)\n"
			"c60 = cosd(60)\n"
			"t45 = tand(45)\n"
			"a45 = atan2d(1, 1)\n"
			"ls_n = linspace(0, 10, 5)\n"
			"ls_open = linspace(0, 10, 4, endpoint=false)\n"
			"ls_p = linspace((0, 0), (4, 8), 3)\n"
			"ls_0 = linspace(0, 1, 0)\n"
			"ls_1 = linspace(3, 9, 1)\n"
			"arc_open = arc2d(2, 0, 90, segs=8)\n"
			"arc_closed = arc2d(rx=2, ry=1, start=0, end=360, segs=12, closed=true)\n"
			"arc_wall = extrude2d(arc2d(3, 0, 90, segs=8) | offset2d(0.2, closed=false), 0, 2, wall=-0.4, open=true)\n"
			"arch_poly = arch2d(2, 3, segs=8)\n"
			"arch_zero = arch2d(2, 1, spring=0, segs=8)\n"
			"wall_arch = extrude2d([(-3, 0), (3, 0), (3, 4), (-3, 4)], 0, 0.5, holes=[arch2d(2, 2.5, segs=10, base_y=0.5)], axis=z)\n"
		);
		assert(res.ok, "xform/profile test failed: %s", res.error);
		res.free();

		test::eq_approx(@eval_num(&ev, "rt.min.x", &tracker), @eval_num(&ev, "orig.min.x", &tracker), delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "rt.max.y", &tracker), @eval_num(&ev, "orig.max.y", &tracker), delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "rt.max.z", &tracker), @eval_num(&ev, "orig.max.z", &tracker), delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "box_f.center.x", &tracker), @eval_num(&ev, "pt_f.x", &tracker), delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "box_f.center.y", &tracker), @eval_num(&ev, "pt_f.y", &tracker), delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "box_f.center.z", &tracker), @eval_num(&ev, "pt_f.z", &tracker), delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "grp_xf.center.x", &tracker), 0.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "grp_xf.size.x", &tracker), 1.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "inst_xf.min.x", &tracker), -0.25, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "inst_xf.max.x", &tracker), 1.25, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "sdf_xf.center.x", &tracker), 0.0, delta: 0.15);
		test::eq_approx(@eval_num(&ev, "rot_b.size.y", &tracker), 4.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "rot_b.center.z", &tracker), 2.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "s30", &tracker), 0.5, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "c60", &tracker), 0.5, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "t45", &tracker), 1.0, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "a45", &tracker), 45.0, delta: 1e-6);
		String ls_ns = @eval_str(&ev, "ls_n", &tracker); defer alloc::free(&tracker, ls_ns);
		String ls_os = @eval_str(&ev, "ls_open", &tracker); defer alloc::free(&tracker, ls_os);
		String ls_ps = @eval_str(&ev, "ls_p", &tracker); defer alloc::free(&tracker, ls_ps);
		test::eq(ls_ns, "[0, 2.5, 5, 7.5, 10]");
		test::eq(ls_os, "[0, 2.5, 5, 7.5]");
		test::eq(ls_ps, "[(0, 0), (2, 4), (4, 8)]");
		test::eq_approx(@eval_num(&ev, "len(ls_0)", &tracker), 0.0, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "ls_1[0]", &tracker), 3.0, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "len(arc_open)", &tracker), 9.0, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "len(arc_closed)", &tracker), 12.0, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "len(arch_poly)", &tracker), 11.0, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "len(arch_zero)", &tracker), 9.0, delta: 1e-6);
		test::eq(mesh::check_invariants(&ev.scene.find_part("arc_wall")!!.mesh).watertight, true);
		test::eq(mesh::check_invariants(&ev.scene.find_part("wall_arch")!!.mesh).watertight, true);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_multi_tags_and_if_else_match()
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
			"material plaster_mat { pbr(\"#cccccc\", rough=0.8) }\n"
			"material brick_mat {\n"
			"  r = if true { 0.7 } else { 0.2 }\n"
			"  pbr(\"#aa4433\", rough=r)\n"
			"}\n"
			"wall = box(4, 3, 2) | tag(\"plaster\") | add_tag(\"east_wall\", faces=right) | mat(plaster_mat, faces=by_tag(\"plaster\"))\n"
			"wall_both = wall | paint_vcolor(channel=\"r\", by=\"tag\", tag=\"east_wall\", strength=1.0)\n"
			"pl_e = face_plane(wall, tag=\"east_wall\")\n"
			"infill = box(8, 2, 1) | move(3, 0, 0) | trim_against(wall, tag=\"east_wall\", gap=0.05)\n"
			"wall_rm = wall | remove_tag(\"east_wall\", faces=all)\n"
			"wall_mrg = (wall | bevel(sharp, 0.05)) + (box(1) | move(10, 0, 0))\n"
			"grp_t = group(w = box(1) | tag(\"base\") | add_tag(\"extra\", faces=top)) | add_tag(\"grp\", faces=all)\n"
			"if_v = if false { 1 } else if true { x = 4; x * 5 } else { 9 }\n"
			"if_rec = if true { w: 2, h: 3 } else { w: 1, h: 1 }\n"
			"if_list = if true { [1, 2, 3] } else { [4, 5] }\n"
			"if_m = if true { box(1); box(1) | move(2, 0, 0) } else { box(0.5) }\n"
			"m_str = match \"b\" { \"a\" => 1, \"b\" | \"c\" => 2, _ => 3 }\n"
			"m_tup = match (1, 2) { (0, 0) => \"o\", (1, 2) => \"hit\", _ => \"no\" }\n"
			"m_blk = match 2 { 1 => box(1), 2 => { box(1); box(1) | move(3, 0, 0) } | move(0, 1, 0), _ => empty() }\n"
			"m_wild = match 99 { 1 => 10, _ => 42 }\n"
		);
		assert(res.ok, "multi_tags/if_else_match test failed: %s", res.error);
		res.free();

		PolyMesh* wall = &ev.scene.find_part("wall")!!.mesh;
		test::eq(wall.has_region_tag("plaster"), true);
		test::eq(wall.has_region_tag("east_wall"), true);
		{
			List {sz} s1 = mesh::select_faces(wall, mesh::make_tag_selector("plaster")!!, &tracker);
			defer s1.free();
			test::eq(s1.len(), (sz)6);
			List {sz} s2 = mesh::select_faces(wall, mesh::make_tag_selector("east_wall")!!, &tracker);
			defer s2.free();
			test::eq(s2.len(), (sz)1);
			FaceSelector both_sel = mesh::face_sel_and(mesh::make_tag_selector("plaster")!!, mesh::make_tag_selector("east_wall")!!)!!;
			List {sz} s3 = mesh::select_faces(wall, both_sel, &tracker);
			defer s3.free();
			test::eq(s3.len(), (sz)1);
		}

		test::eq_approx(@eval_num(&ev, "pl_e.offset", &tracker), 2.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "infill.min.x", &tracker), 2.05, delta: 1e-4);

		PolyMesh* wall_rm = &ev.scene.find_part("wall_rm")!!.mesh;
		test::eq(wall_rm.has_region_tag("plaster"), true);
		test::eq(wall_rm.has_region_tag("east_wall"), false);

		PolyMesh* wall_mrg = &ev.scene.find_part("wall_mrg")!!.mesh;
		test::eq(wall_mrg.has_region_tag("plaster"), true);
		test::eq(wall_mrg.has_region_tag("east_wall"), true);

		// Confirm paint_vcolor painted east_wall vertices (x > 0) red=1 and opposite vertices (x < 0) red=0.
		PolyMesh* wb = &ev.scene.find_part("wall_both")!!.mesh;
		test::eq(wb.has_vcolors(), true);
		foreach (vi, v : wb.verts)
		{
			if (v.x > 0.0) { test::eq_approx(wb.vcolors[vi].x, 1.0f, delta: 1e-4f); }
			else { test::eq_approx(wb.vcolors[vi].x, 0.0f, delta: 1e-4f); }
		}

		PolyMesh* gw = &ev.scene.find_group("grp_t")!!.group.children[0].mesh;
		test::eq(gw.has_region_tag("base"), true);
		test::eq(gw.has_region_tag("extra"), true);
		test::eq(gw.has_region_tag("grp"), true);

		test::eq_approx(@eval_num(&ev, "if_v", &tracker), 20.0, delta: 1e-6);
		test::eq_approx(@eval_num(&ev, "if_rec.h", &tracker), 3.0, delta: 1e-6);
		String il_s = @eval_str(&ev, "if_list", &tracker); defer alloc::free(&tracker, il_s);
		test::eq(il_s, "[1, 2, 3]");
		test::eq_approx(@eval_num(&ev, "if_m.max.x", &tracker), 2.5, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "m_str", &tracker), 2.0, delta: 1e-6);
		String mt_s = @eval_str(&ev, "m_tup", &tracker); defer alloc::free(&tracker, mt_s);
		test::eq(mt_s, "hit");
		test::eq_approx(@eval_num(&ev, "m_blk.max.x", &tracker), 3.5, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "m_blk.center.y", &tracker), 1.0, delta: 1e-4);
		test::eq_approx(@eval_num(&ev, "m_wild", &tracker), 42.0, delta: 1e-6);
		test::eq_approx((double)ev.scene.material_of(ev.scene.find_material("brick_mat")!!).roughness, 0.7, delta: 1e-3);

		lang::EvalResult bad_match = ev.eval("x = match 5 { 1 => 2, 3 => 4 }");
		test::eq(bad_match.ok, false);
		bad_match.free();

		lang::EvalResult bad_sep = ev.eval("x = box(1) | add_tag(\"a\x1fb\")");
		test::eq(bad_sep.ok, false);
		bad_sep.free();
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_spec_updates_for_issue11()
{
	String core = lang::get_spec("core");
	test::eq(core.contains("assemble {"), true);
	test::eq(core.contains("with "), true);

	String modeling = lang::get_spec("modeling");
	test::eq(modeling.contains("box_bounds("), true);
	test::eq(modeling.contains("xform("), true);
	test::eq(modeling.contains("add_tag("), true);

	String curves = lang::get_spec("curves");
	test::eq(curves.contains("arc2d("), true);
	test::eq(curves.contains("arch2d("), true);

	String selectors = lang::get_spec("selectors");
	test::eq(selectors.contains("add_tag("), true);
	test::eq(selectors.contains("remove_tag("), true);

	String exprs = lang::get_spec("expressions");
	test::eq(exprs.contains("linspace("), true);
	test::eq(exprs.contains("sind"), true);
	test::eq(exprs.contains("match "), true);
}
