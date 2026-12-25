module kiln_issue8_test @test;

import std::collections::list;
import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::server;

fn void test_bisect_merged_touching_and_overlapping_solids()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		// Stacked house assembly mimicking Ticket Square SW corner:
		// ground box + overlapping plinth + touching upper story + overlapping fascia band + roof wedge.
		PolyMesh house = mesh::prim_box(4.0, 3.0, 4.0, &tracker)!!;
		defer house.free();
		mesh::op_move(&house, 0.0, 1.5, 0.0);

		PolyMesh plinth = mesh::prim_box(4.2, 0.66, 4.2, &tracker)!!;
		defer plinth.free();
		mesh::op_move(&plinth, 0.0, 0.33, 0.0);

		PolyMesh upper = mesh::prim_box(4.4, 2.8, 4.4, &tracker)!!;
		defer upper.free();
		mesh::op_move(&upper, 0.0, 4.4, 0.0); // bottom sits flush at y = 3.0

		PolyMesh band = mesh::prim_box(4.5, 0.25, 4.5, &tracker)!!;
		defer band.free();
		mesh::op_move(&band, 0.0, 3.0, 0.0);

		PolyMesh roof = mesh::prim_wedge(4.6, 2.0, 4.6, &tracker)!!;
		defer roof.free();
		mesh::op_move(&roof, 0.0, 6.8, 0.0);

		house.append(&plinth);
		house.append(&upper);
		house.append(&band);
		house.append(&roof);

		Vec3d cut_n = kmath::vec3d_safe_norm({ -0.99863, 0.0, 0.05234 });

		PolyMesh keep_in = mesh::op_bisect(&house, cut_n, -0.35, clear_inner: true, cap: true, allocator: &tracker)!!;
		defer keep_in.free();
		MeshInvariants inv_in = mesh::check_invariants(&keep_in);
		test::eq(inv_in.ok, true);
		test::eq(inv_in.watertight, true);
		test::eq(inv_in.consistent_winding, true);
		test::eq(inv_in.boundary_edges, (sz)0);
		test::eq(inv_in.non_manifold_edges, (sz)0);

		PolyMesh keep_out = mesh::op_bisect(&house, cut_n, -0.35, clear_inner: false, cap: true, allocator: &tracker)!!;
		defer keep_out.free();
		MeshInvariants inv_out = mesh::check_invariants(&keep_out);
		test::eq(inv_out.ok, true);
		test::eq(inv_out.watertight, true);
		test::eq(inv_out.consistent_winding, true);
		test::eq(inv_out.boundary_edges, (sz)0);
		test::eq(inv_out.non_manifold_edges, (sz)0);

		// Hollow shell merged with an overlapping solid box sliced diagonally stays watertight and manifold.
		PolyMesh hollow_src = mesh::prim_box(3.0, 2.0, 3.0, &tracker)!!;
		defer hollow_src.free();
		PolyMesh hollow = mesh::op_shell(&hollow_src, 0.2, {}, false, &tracker)!!;
		defer hollow.free();
		PolyMesh overlap_solid = mesh::prim_box(1.5, 1.5, 1.5, &tracker)!!;
		defer overlap_solid.free();
		mesh::op_move(&overlap_solid, 1.0, 0.0, 0.0);
		hollow.append(&overlap_solid);

		PolyMesh hcut = mesh::op_bisect(&hollow, { 1.0, 0.0, 0.5 }, 0.1, clear_inner: false, cap: true, allocator: &tracker)!!;
		defer hcut.free();
		MeshInvariants inv_h = mesh::check_invariants(&hcut);
		test::eq(inv_h.ok, true);
		test::eq(inv_h.watertight, true);
		test::eq(inv_h.consistent_winding, true);
		test::eq(inv_h.non_manifold_edges, (sz)0);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_extrude2d_ring_cleanup_and_validation()
{
	// 1. Trig float drift duplicate seam vertex (~1e-8 m) collapses cleanly.
	Vec2d[5] drifted = {
		{ 0.0, 0.0 },
		{ 2.0, 0.0 },
		{ 2.0 + 1e-8, -1e-8 },
		{ 2.0, 1.5 },
		{ 0.0, 1.5 },
	};
	PolyMesh m_drift = mesh::build_extrude2d(drifted[..], 0.0, 1.0)!!;
	defer m_drift.free();
	MeshInvariants inv_d = mesh::check_invariants(&m_drift);
	test::eq(inv_d.ok, true);
	test::eq(inv_d.watertight, true);
	test::eq(inv_d.boundary_edges, (sz)0);
	test::eq_approx(inv_d.volume, 3.0, delta: 1e-6);

	// 2. Distinct-vertex 180-deg partial backtrack along an edge is stripped cleanly.
	Vec2d[6] hairpin = {
		{ 0.0, 0.0 },
		{ 2.5, 0.0 },
		{ 1.5, 0.0 },
		{ 2.0, 0.0 },
		{ 2.0, 1.0 },
		{ 0.0, 1.0 },
	};
	PolyMesh m_hp = mesh::build_extrude2d(hairpin[..], 0.0, 0.5)!!;
	defer m_hp.free();
	MeshInvariants inv_hp = mesh::check_invariants(&m_hp);
	test::eq(inv_hp.ok, true);
	test::eq(inv_hp.watertight, true);
	test::eq(inv_hp.boundary_edges, (sz)0);
	test::eq_approx(inv_hp.volume, 1.0, delta: 1e-9);

	// 3. Mid-ring duplicate / pinch vertex (A -> B -> C -> A -> D) and repeated-seam spike are rejected explicitly.
	Vec2d[5] pinch = {
		{ 0.0, 0.0 },
		{ 2.0, 0.0 },
		{ 2.0, 1.0 },
		{ 0.0, 0.0 },
		{ 0.0, 1.0 },
	};
	test::@error(mesh::build_extrude2d(pinch[..], 0.0, 1.0), mesh::INVALID_BUILDER_ARGS);

	Vec2d[6] seam_spike = {
		{ 0.0, 0.0 },
		{ 2.0, 0.0 },
		{ 3.0, 0.0 },
		{ 2.0, 0.0 },
		{ 2.0, 1.0 },
		{ 0.0, 1.0 },
	};
	test::@error(mesh::build_extrude2d(seam_spike[..], 0.0, 1.0), mesh::INVALID_BUILDER_ARGS);

	// 4. Self-intersecting bowtie quad is rejected explicitly.
	Vec2d[4] bowtie = {
		{ 0.0, 0.0 },
		{ 2.0, 2.0 },
		{ 2.0, 0.0 },
		{ 0.0, 2.0 },
	};
	test::@error(mesh::build_extrude2d(bowtie[..], 0.0, 1.0), mesh::INVALID_BUILDER_ARGS);
}

fn void test_offset2d_and_extrude2d_shell()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		// Closed CCW and CW squares: negative shrinks inward, positive expands outward, winding preserved.
		Vec2d[4] sq_ccw = { { 0.0, 0.0 }, { 2.0, 0.0 }, { 2.0, 2.0 }, { 0.0, 2.0 } };
		List {Vec2d} ccw_in = mesh::offset_ring_2d(sq_ccw[..], -0.15, closed: true, allocator: &tracker)!!;
		defer ccw_in.free();
		test::eq(ccw_in.len(), (sz)4);
		test::eq_approx(ccw_in[0].x, 0.15, delta: 1e-9);
		test::eq_approx(ccw_in[0].y, 0.15, delta: 1e-9);
		test::eq_approx(ccw_in[2].x, 1.85, delta: 1e-9);
		test::eq_approx(ccw_in[2].y, 1.85, delta: 1e-9);

		Vec2d[4] sq_cw = { { 0.0, 0.0 }, { 0.0, 2.0 }, { 2.0, 2.0 }, { 2.0, 0.0 } };
		List {Vec2d} cw_out = mesh::offset_ring_2d(sq_cw[..], 0.25, closed: true, allocator: &tracker)!!;
		defer cw_out.free();
		test::eq(cw_out.len(), (sz)4);
		test::eq_approx(cw_out[0].x, -0.25, delta: 1e-9);
		test::eq_approx(cw_out[0].y, -0.25, delta: 1e-9);
		test::eq_approx(cw_out[2].x, 2.25, delta: 1e-9);
		test::eq_approx(cw_out[2].y, 2.25, delta: 1e-9);

		// Open 5-sided balcony polyline offset preserves exact perpendicular thickness on chamfered edges.
		Vec2d[6] balc = {
			{ -0.78, 0.0 },
			{ -0.78, 0.42 },
			{ -0.45, 0.72 },
			{  0.45, 0.72 },
			{  0.78, 0.42 },
			{  0.78, 0.0 },
		};
		List {Vec2d} balc_off = mesh::offset_ring_2d(balc[..], 0.11, closed: false, allocator: &tracker)!!;
		defer balc_off.free();
		test::eq(balc_off.len(), (sz)6);
		// Midpoint distance to chamfer segment (1 -> 2) equals exact offset thickness 0.11.
		Vec2d seg = balc[2] - balc[1];
		Vec2d n_seg = { -seg.y / seg.length(), seg.x / seg.length() };
		test::eq_approx((balc_off[1] - balc[1]).dot(n_seg), 0.11, delta: 1e-9);
		test::eq_approx((balc_off[2] - balc[2]).dot(n_seg), 0.11, delta: 1e-9);

		// Closed shell (positive inward wall and negative outward wall) -> genus 1, exact volume.
		PolyMesh shell_pos = mesh::build_extrude2d_shell(sq_ccw[..], 0.0, 0.5, 0.15, open: false, allocator: &tracker)!!;
		defer shell_pos.free();
		MeshInvariants inv_sp = mesh::check_invariants(&shell_pos);
		test::eq(inv_sp.ok, true);
		test::eq(inv_sp.genus, 1);
		test::eq_approx(inv_sp.volume, (4.0 - 1.7 * 1.7) * 0.5, delta: 1e-9);

		PolyMesh shell_neg = mesh::build_extrude2d_shell(sq_ccw[..], 0.0, 0.5, -0.25, open: false, allocator: &tracker)!!;
		defer shell_neg.free();
		MeshInvariants inv_sn = mesh::check_invariants(&shell_neg);
		test::eq(inv_sn.ok, true);
		test::eq(inv_sn.genus, 1);
		test::eq_approx(inv_sn.volume, (2.5 * 2.5 - 4.0) * 0.5, delta: 1e-9);

		// Open 5-sided U-trough -> genus 0, watertight.
		PolyMesh trough = mesh::build_extrude2d_shell(balc[..], 0.14, 0.52, 0.11, open: true, allocator: &tracker)!!;
		defer trough.free();
		MeshInvariants inv_tr = mesh::check_invariants(&trough);
		test::eq(inv_tr.ok, true);
		test::eq(inv_tr.watertight, true);
		test::eq(inv_tr.genus, 0);

		// Over-thick closed wall collapses/inverts inner loop and is rejected.
		test::@error(mesh::build_extrude2d_shell(sq_ccw[..], 0.0, 0.5, 1.2, open: false, allocator: &tracker), mesh::INVALID_BUILDER_ARGS);

		// End-to-end .kiln DSL check for offset2d, piped offset2d, and extrude2d(..., wall=, open=).
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"sq = [(0,0), (2,0), (2,2), (0,2)]\n"
			"shrunk = offset2d(sq, -0.1)\n"
			"balc = [(-0.78,0), (-0.78,0.42), (-0.45,0.72), (0.45,0.72), (0.78,0.42), (0.78,0)]\n"
			"inner = balc | offset2d(0.11, closed=false)\n"
			"wall_closed = extrude2d(sq, 0, 0.5, wall=0.12)\n"
			"wall_open = extrude2d(balc, 0.14, 0.52, wall=0.11, open=true)\n";
		lang::EvalResult res = ev.eval(script);
		test::eq(res.ok, true);
		res.free();
		test::eq(mesh::check_invariants(&ev.scene.parts[0].mesh).ok, true);
		test::eq(mesh::check_invariants(&ev.scene.parts[0].mesh).genus, 1);
		test::eq(mesh::check_invariants(&ev.scene.parts[1].mesh).ok, true);
		test::eq(mesh::check_invariants(&ev.scene.parts[1].mesh).genus, 0);

		lang::EvalResult bad1 = ev.eval("bad1 = extrude2d([(0,0),(2,0),(2,2),(0,2)], 0, 1, holes=[[(0.5,0.5),(1.5,0.5),(1.5,1.5),(0.5,1.5)]], wall=0.1)");
		test::eq(bad1.ok, false);
		bad1.free();
		lang::EvalResult bad2 = ev.eval("bad2 = extrude2d([(0,0),(2,0),(2,2),(0,2)], 0, 1, open=true)");
		test::eq(bad2.ok, false);
		bad2.free();
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_lint_intersecting_near_pos_and_occluded_bisect_cap()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		mesh::Scene scene;
		scene.init(&tracker);
		defer scene.free();

		// 1. Transverse intersection: box B pierces box A near (10, 1, 0).
		PolyMesh a = mesh::prim_box(2.0, 2.0, 2.0, &tracker)!!;
		mesh::op_move(&a, 10.0, 1.0, 0.0);
		PolyMesh b = mesh::prim_box(0.4, 0.4, 3.0, &tracker)!!;
		mesh::op_move(&b, 10.3, 1.2, 0.5);
		scene.set_part("box_a", a);
		scene.set_part("box_b", b);

		// 2. Containment intersection: small box strictly inside larger box near (-10, 1, 0).
		PolyMesh outer_c = mesh::prim_box(2.0, 2.0, 2.0, &tracker)!!;
		mesh::op_move(&outer_c, -10.0, 1.0, 0.0);
		PolyMesh inner_c = mesh::prim_box(0.5, 0.5, 0.5, &tracker)!!;
		mesh::op_move(&inner_c, -10.0, 1.0, 0.0);
		scene.set_part("outer_c", outer_c);
		scene.set_part("inner_c", inner_c);

		// 3. Buried bisect cap occluded by a neighbor wall built from two overlapping solids
		//    (exercises signed ray-crossing winding number!).
		PolyMesh merged_cut = mesh::prim_box(2.0, 2.0, 2.0, &tracker)!!;
		mesh::op_move(&merged_cut, 0.0, 1.0, 20.0);
		PolyMesh plinth = mesh::prim_box(2.2, 0.6, 2.2, &tracker)!!;
		mesh::op_move(&plinth, 0.0, 0.3, 20.0);
		merged_cut.append(&plinth);
		PolyMesh cut_house = mesh::op_bisect(&merged_cut, { 1.0, 0.0, 0.0 }, 0.0, clear_inner: false, cap: true, allocator: &tracker)!!;
		merged_cut.free();
		plinth.free();

		PolyMesh wall = mesh::prim_box(1.0, 4.0, 4.0, &tracker)!!;
		mesh::op_move(&wall, 0.495, 2.0, 20.0);
		PolyMesh wall_core = mesh::prim_box(0.8, 3.8, 3.8, &tracker)!!;
		mesh::op_move(&wall_core, 0.495, 2.0, 20.0);
		wall.append(&wall_core);
		wall_core.free();
		scene.set_part("cut_house", cut_house);
		scene.set_part("neighbor_wall", wall);

		// 4. Exposed unoccluded overlap still emits self z_fighting.
		PolyMesh exp_a = mesh::prim_box(2.0, 0.2, 2.0, &tracker)!!;
		mesh::op_move(&exp_a, 0.0, 0.5, -20.0);
		PolyMesh exp_b = mesh::prim_box(2.0, 0.2, 2.0, &tracker)!!;
		mesh::op_move(&exp_b, 0.0, 0.5, -20.0);
		exp_a.append(&exp_b);
		exp_b.free();
		scene.set_part("exposed_zf", exp_a);

		mesh::SceneLintReport rep = mesh::lint_scene(&scene, mesh::default_lint_options(), &tracker);
		defer rep.free();

		bool saw_trans_pos = false;
		bool saw_contain_pos = false;
		foreach (&rel : rep.relations)
		{
			if (rel.kind != INTERSECTING) continue;
			if ((rel.part_a == "box_a" && rel.part_b == "box_b") || (rel.part_a == "box_b" && rel.part_b == "box_a"))
			{
				test::eq(rel.has_contact_pos, true);
				test::ge(rel.contact_pos.x, 9.0);
				test::le(rel.contact_pos.x, 11.1);
				saw_trans_pos = true;
			}
			if ((rel.part_a == "outer_c" && rel.part_b == "inner_c") || (rel.part_a == "inner_c" && rel.part_b == "outer_c"))
			{
				test::eq(rel.has_contact_pos, true);
				test::eq_approx(rel.contact_pos.x, -10.0, delta: 0.4);
				test::eq_approx(rel.contact_pos.y, 1.0, delta: 0.4);
				saw_contain_pos = true;
			}
		}
		test::eq(saw_trans_pos, true);
		test::eq(saw_contain_pos, true);

		bool saw_near_msg = false;
		bool saw_cut_house_zf = false;
		bool saw_exposed_zf = false;
		foreach (&iss : rep.issues)
		{
			if (iss.code == "intersecting" && iss.message.contains("near (")) saw_near_msg = true;
			if (iss.code == "z_fighting" && iss.part == "cut_house" && iss.other_part.len == 0) saw_cut_house_zf = true;
			if (iss.code == "z_fighting" && iss.part == "exposed_zf" && iss.other_part.len == 0) saw_exposed_zf = true;
		}
		test::eq(saw_near_msg, true);
		test::eq(saw_cut_house_zf, false);
		test::eq(saw_exposed_zf, true);

		String json = server::format_inspect_json(&scene, "", true, &tracker);
		defer alloc::free(&tracker, json);
		test::eq(json.contains(`"pos":[`), true);
		test::eq(json.contains("near ("), true);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_spec_rot_euler_order_and_offset2d()
{
	String modeling = lang::get_spec("modeling");
	test::eq(modeling.contains("Rz*Ry*Rx"), true);

	String curves = lang::get_spec("curves");
	test::eq(curves.contains("offset2d("), true);
	test::eq(curves.contains("wall="), true);
}
