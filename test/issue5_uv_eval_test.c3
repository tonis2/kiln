<*
 Tests for Issue #5 items #4 (`tag(...)` -> `by_tag(...)` error hint) and #6 (`uv_jitter`).
*>
module kiln_issue5_uv_eval_helpers;

import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

<*
 Return the minimum signed angle difference in degrees between two 2D vectors (`(-180, 180]`).
 @param a : "First 2D vector"
 @param b : "Second 2D vector"
 @return "Signed CCW angle from `a` to `b` in degrees"
*>
fn double angle_between_uv_vecs_deg(Vec2f a, Vec2f b)
{
	double ax = (double)a.x;
	double ay = (double)a.y;
	double bx = (double)b.x;
	double by = (double)b.y;
	double dot = ax * bx + ay * by;
	double det = ax * by - ay * bx;
	return math::atan2(det, dot) * (180.0 / math::PI);
}

<*
 Measure the UV centroid across all corners of faces `face_start .. face_end - 1`.
 @param [&in] m : "Source mesh with UVs"
 @param face_start : "Start face index (inclusive)"
 @param face_end : "End face index (exclusive)"
 @return "Mean UV coordinate across the face range"
*>
fn Vec2d mean_uv_range(PolyMesh* m, sz face_start, sz face_end)
{
	double su = 0.0;
	double sv = 0.0;
	sz count = 0;
	for (sz fi = face_start; fi < face_end; fi++)
	{
		Face f = m.faces[fi];
		for (sz ci = 0; ci < f.count; ci++)
		{
			Vec2f uv = m.uvs[f.start + ci];
			su += (double)uv.x;
			sv += (double)uv.y;
			count++;
		}
	}
	if (count == 0) return { 0.0, 0.0 };
	return { su / (double)count, sv / (double)count };
}

module kiln_issue5_uv_eval_test @test;

import std::core::mem;
import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;
import kiln_issue5_uv_eval_helpers;

fn void test_issue5_tag_by_tag_error_hint()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		// 1. `faces=tag("plaster")` produces the targeted `by_tag("plaster")` hint.
		{
			Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			EvalResult res = ev.eval(
				"m = box(1, 1, 1) | tag(\"plaster\", faces=top)\n"
				"bad = m | mat(color(\"#cccccc\"), faces=tag(\"plaster\"))\n"
			);
			test::eq(res.ok, false);
			test::eq(res.error.contains("'tag' first argument must be a mesh"), true);
			test::eq(res.error.contains("did you mean by_tag(\"plaster\")?"), true);
			res.free();
		}

		// 2. Standalone `s = tag("stone")` and `tag("")` and `region("stone")`.
		{
			Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			EvalResult res1 = ev.eval("s = tag(\"stone\")\n");
			test::eq(res1.ok, false);
			test::eq(res1.error.contains("did you mean by_tag(\"stone\")?"), true);
			res1.free();

			EvalResult res2 = ev.eval("s = tag(\"\")\n");
			test::eq(res2.ok, false);
			test::eq(res2.error.contains("did you mean by_tag(\"name\")?"), true);
			res2.free();

			EvalResult res3 = ev.eval("s = region(\"plaster\")\n");
			test::eq(res3.ok, false);
			test::eq(res3.error.contains("did you mean by_tag(\"plaster\")?"), true);
			res3.free();

			// Non-string first arg (`tag(123)`) must still report the plain mesh error without by_tag hint.
			EvalResult res4 = ev.eval("s = tag(123)\n");
			test::eq(res4.ok, false);
			test::eq(res4.error.contains("'tag' first argument must be a mesh"), true);
			test::eq(res4.error.contains("by_tag"), false);
			res4.free();
		}

		// 3. Normal `mesh | tag(...)`, `tag(mesh, ...)`, and `by_tag(...)` continue working identically.
		{
			Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			EvalResult res = ev.eval(
				"material m_plaster = pbr(color=\"#eae4dc\", rough=0.8)\n"
				"a = box(1, 1, 1) | tag(\"plaster\") | mat(m_plaster, faces=by_tag(\"plaster\"))\n"
				"b = tag(box(1, 1, 1), \"plaster\", faces=top) | mat(m_plaster, faces=by_tag(\"plaster\"))\n"
			);
			assert(res.ok, "Normal tag/by_tag script failed: %s", res.error);
			res.free();

			ScenePart* pa = ev.scene.find_part("a")!!;
			foreach (f : pa.mesh.faces) test::gt(f.material, (MatId)0);

			ScenePart* pb = ev.scene.find_part("b")!!;
			sz tagged_mats = 0;
			foreach (f : pb.mesh.faces)
			{
				if (f.material > 0) tagged_mats++;
			}
			test::eq(tagged_mats, (sz)1);
		}
	};

	test::eq(tracker.has_leaks(), false);
}

fn void test_issue5_uv_jitter_islands_determinism_and_order_invariance()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		// 1. Multi-island .kiln pipeline: deterministic for same seed, distinct across islands and seeds.
		{
			Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			EvalResult res = ev.eval(
				"base = [box(0.2, 0.1, 0.2) | move(i * 0.5, 0, 0) for i in range(4)] | merge()\n"
				"j_a = base | uv_jitter(offset=1.0, rot=45.0, seed=42)\n"
				"j_b = uv_jitter(base, 1.0, 45.0, 42)\n"
				"j_c = base | uv_jitter(offset=1.0, rot=45.0, seed=43)\n"
				"j_off = base | uv_jitter(offset=1.0, rot=0.0, seed=7)\n"
			);
			assert(res.ok, "uv_jitter eval failed: %s", res.error);
			res.free();

			PolyMesh* base = &ev.scene.find_part("base")!!.mesh;
			PolyMesh* ja = &ev.scene.find_part("j_a")!!.mesh;
			PolyMesh* jb = &ev.scene.find_part("j_b")!!.mesh;
			PolyMesh* jc = &ev.scene.find_part("j_c")!!.mesh;
			PolyMesh* joff = &ev.scene.find_part("j_off")!!.mesh;

			test::eq(ja.uvs.len(), base.uvs.len());
			test::eq(jb.uvs.len(), base.uvs.len());
			test::eq(ja.uvs_auto, false);

			// Exact same UVs for piped vs direct call with identical seed.
			for (sz i = 0; i < ja.uvs.len(); i++)
			{
				test::eq(ja.uvs[i].x, jb.uvs[i].x);
				test::eq(ja.uvs[i].y, jb.uvs[i].y);
			}

			// Different seed yields different UVs.
			sz seed_diffs = 0;
			for (sz i = 0; i < ja.uvs.len(); i++)
			{
				if (math::abs(ja.uvs[i].x - jc.uvs[i].x) > 1e-4f) seed_diffs++;
			}
			test::gt(seed_diffs, (sz)0);

			// Each of the 4 boxes (6 faces each) receives a distinct UV offset in [0, 1.0).
			Vec2d[4] deltas;
			for (sz k = 0; k < 4; k++)
			{
				Vec2d c0 = kiln_issue5_uv_eval_helpers::mean_uv_range(base, k * 6, (k + 1) * 6);
				Vec2d c1 = kiln_issue5_uv_eval_helpers::mean_uv_range(joff, k * 6, (k + 1) * 6);
				deltas[k] = { c1.x - c0.x, c1.y - c0.y };
				test::ge(deltas[k].x, 0.0);
				test::lt(deltas[k].x, 1.0);
				test::ge(deltas[k].y, 0.0);
				test::lt(deltas[k].y, 1.0);
			}
			for (sz a = 0; a < 4; a++)
			{
				for (sz b = a + 1; b < 4; b++)
				{
					double dx = deltas[a].x - deltas[b].x;
					double dy = deltas[a].y - deltas[b].y;
					test::gt(dx * dx + dy * dy, 1e-6);
				}
			}

			// Rigid transform check on j_a (scale=0): pairwise corner UV distances within each box stay invariant.
			for (sz k = 0; k < 4; k++)
			{
				sz c_start = k * 24;
				for (sz i = 0; i < 24; i++)
				{
					for (sz j = i + 1; j < 24; j++)
					{
						Vec2f d_orig = base.uvs[c_start + i] - base.uvs[c_start + j];
						Vec2f d_jit = ja.uvs[c_start + i] - ja.uvs[c_start + j];
						double len_orig = math::sqrt((double)(d_orig.x * d_orig.x + d_orig.y * d_orig.y));
						double len_jit = math::sqrt((double)(d_jit.x * d_jit.x + d_jit.y * d_jit.y));
						test::eq_approx(len_jit, len_orig, delta: 1e-4);
					}
				}
			}
		}

		// 2. Order invariance for distinct 3D centroids and tie-breaking for identical centroids.
		{
			PolyMesh b0 = mesh::prim_box(0.2, 0.1, 0.2, &tracker)!!;
			defer b0.free();
			PolyMesh b1 = mesh::prim_box(0.2, 0.1, 0.2, &tracker)!!;
			defer b1.free();
			mesh::op_move(&b1, 1.3, 0.0, 0.7);

			PolyMesh[2] order_01 = { b0, b1 };
			PolyMesh[2] order_10 = { b1, b0 };
			PolyMesh m01 = mesh::op_merge(order_01[..], &tracker);
			defer m01.free();
			PolyMesh m10 = mesh::op_merge(order_10[..], &tracker);
			defer m10.free();

			mesh::op_uv_jitter(&m01, offset: 1.0, rot_deg: 90.0, seed: 123)!!;
			mesh::op_uv_jitter(&m10, offset: 1.0, rot_deg: 90.0, seed: 123)!!;

			// Island 0 of m01 corresponds to island 1 of m10 (faces 6..12).
			for (sz i = 0; i < 24; i++)
			{
				test::eq_approx((double)m01.uvs[i].x, (double)m10.uvs[24 + i].x, delta: 1e-5);
				test::eq_approx((double)m01.uvs[i].y, (double)m10.uvs[24 + i].y, delta: 1e-5);
				test::eq_approx((double)m01.uvs[24 + i].x, (double)m10.uvs[i].x, delta: 1e-5);
				test::eq_approx((double)m01.uvs[24 + i].y, (double)m10.uvs[i].y, delta: 1e-5);
			}

			// Two identical boxes at the exact same centroid (0, 0, 0) still diverge via tie-breaker.
			PolyMesh[2] same_pos = { b0, b0 };
			PolyMesh dup = mesh::op_merge(same_pos[..], &tracker);
			defer dup.free();
			mesh::op_uv_jitter(&dup, offset: 1.0, seed: 5)!!;
			bool any_diff = false;
			for (sz i = 0; i < 24; i++)
			{
				if (math::abs(dup.uvs[i].x - dup.uvs[24 + i].x) > 1e-4f)
				{
					any_diff = true;
					break;
				}
			}
			test::eq(any_diff, true);
		}
	};

	test::eq(tracker.has_leaks(), false);
}

fn void test_issue5_uv_jitter_rot_step_scale_flip()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		EvalResult res = ev.eval(
			"plaza = [box(0.4, 0.1, 0.4) | move(i * 0.6, 0, 0) for i in range(16)] | merge()\n"
			"r90 = plaza | uv_jitter(offset=0.0, rot=0.0, rot_step=90.0, seed=11)\n"
			"r90_cap = plaza | uv_jitter(offset=0.0, rot=90.0, rot_step=90.0, seed=11)\n"
			"sc = plaza | uv_jitter(offset=0.0, scale=0.25, seed=19)\n"
			"fl_both = plaza | uv_jitter(offset=0.0, flip=true, seed=23)\n"
			"fl_u_only = plaza | uv_jitter(offset=0.0, flip=true, flip_v=false, seed=23)\n"
		);
		assert(res.ok, "uv_jitter transform test failed: %s", res.error);
		res.free();

		PolyMesh* plaza = &ev.scene.find_part("plaza")!!.mesh;
		PolyMesh* r90 = &ev.scene.find_part("r90")!!.mesh;
		PolyMesh* r90_cap = &ev.scene.find_part("r90_cap")!!.mesh;
		PolyMesh* sc = &ev.scene.find_part("sc")!!.mesh;
		PolyMesh* fl_both = &ev.scene.find_part("fl_both")!!.mesh;
		PolyMesh* fl_u_only = &ev.scene.find_part("fl_u_only")!!.mesh;

		bool[4] seen_quads = {};
		bool saw_neg90 = false;
		bool saw_pos90 = false;
		bool saw_flip_v = false;
		bool saw_flip_u = false;

		for (sz k = 0; k < 16; k++)
		{
			// Face 4 of each box (+Y top) has non-zero UV edge (corner 0 -> corner 1).
			Face f = plaza.faces[k * 6 + 4];
			Vec2f e_orig = plaza.uvs[f.start + 1] - plaza.uvs[f.start];
			Vec2f e_90 = r90.uvs[f.start + 1] - r90.uvs[f.start];
			Vec2f e_cap = r90_cap.uvs[f.start + 1] - r90_cap.uvs[f.start];
			Vec2f e_sc = sc.uvs[f.start + 1] - sc.uvs[f.start];

			double ang = kiln_issue5_uv_eval_helpers::angle_between_uv_vecs_deg(e_orig, e_90);
			if (ang < -1e-4) ang += 360.0;
			int q = (int)math::round(ang / 90.0) % 4;
			test::eq_approx(ang, (double)q * 90.0, delta: 1e-3);
			seen_quads[q] = true;

			double ang_cap = kiln_issue5_uv_eval_helpers::angle_between_uv_vecs_deg(e_orig, e_cap);
			int q_cap = (int)math::round(ang_cap / 90.0);
			test::eq_approx(ang_cap, (double)q_cap * 90.0, delta: 1e-3);
			test::ge(q_cap, -1);
			test::le(q_cap, 1);
			if (q_cap == -1) saw_neg90 = true;
			if (q_cap == 1) saw_pos90 = true;

			double len_orig = math::sqrt((double)(e_orig.x * e_orig.x + e_orig.y * e_orig.y));
			double len_sc = math::sqrt((double)(e_sc.x * e_sc.x + e_sc.y * e_sc.y));
			double ratio = len_sc / len_orig;
			test::ge(ratio, 0.75 - 1e-4);
			test::le(ratio, 1.25 + 1e-4);

			// Check flip=true vs flip=true, flip_v=false.
			for (sz ci = 0; ci < 24; ci++)
			{
				sz slot = k * 24 + ci;
				test::eq_approx((double)fl_u_only.uvs[slot].y, (double)plaza.uvs[slot].y, delta: 1e-5);
			}
			Vec2f e_fu = fl_u_only.uvs[f.start + 1] - fl_u_only.uvs[f.start];
			if (e_fu.x * e_orig.x < 0.0f) saw_flip_u = true;
			Face f_side = plaza.faces[k * 6];
			Vec2f side_v_orig = plaza.uvs[f_side.start + 2] - plaza.uvs[f_side.start + 1];
			Vec2f side_v_flip = fl_both.uvs[f_side.start + 2] - fl_both.uvs[f_side.start + 1];
			if (side_v_flip.y * side_v_orig.y < 0.0f) saw_flip_v = true;
		}

		int distinct_quads = 0;
		foreach (hit : seen_quads)
		{
			if (hit) distinct_quads++;
		}
		test::gt(distinct_quads, 1);
		test::eq(saw_neg90 || saw_pos90, true);
		test::eq(saw_flip_u, true);
		test::eq(saw_flip_v, true);
	};

	test::eq(tracker.has_leaks(), false);
}

fn void test_issue5_uv_jitter_selector_and_errors()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		// 1. Face selector restricts jitter to tagged island(s) and leaves others untouched.
		{
			Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			EvalResult res = ev.eval(
				"a = box(0.4, 0.2, 0.4) | tag(\"a\")\n"
				"b = box(0.4, 0.2, 0.4) | move(1.0, 0, 0) | tag(\"b\")\n"
				"both = merge(a, b)\n"
				"jit_a = both | uv_jitter(offset=1.0, rot=45.0, seed=5, faces=by_tag(\"a\"))\n"
				"jit_top = box(1, 1, 1) | uv_jitter(offset=1.0, rot=30.0, seed=3, faces=top)\n"
				"raw_top = box(1, 1, 1)\n"
				"empty_noop = empty() | uv_jitter(offset=1.0, rot=45.0, seed=1)\n"
			);
			assert(res.ok, "uv_jitter selector test failed: %s", res.error);
			res.free();

			PolyMesh* both = &ev.scene.find_part("both")!!.mesh;
			PolyMesh* jit_a = &ev.scene.find_part("jit_a")!!.mesh;

			// Faces 0..5 ("a") changed; faces 6..11 ("b") are bitwise untouched.
			bool a_changed = false;
			for (sz i = 0; i < 24; i++)
			{
				if (math::abs(jit_a.uvs[i].x - both.uvs[i].x) > 1e-4f) a_changed = true;
			}
			test::eq(a_changed, true);
			for (sz i = 24; i < 48; i++)
			{
				test::eq(jit_a.uvs[i].x, both.uvs[i].x);
				test::eq(jit_a.uvs[i].y, both.uvs[i].y);
			}

			// Selecting only `top` (face 4 in prim_box) leaves the other 5 faces untouched.
			PolyMesh* raw_top = &ev.scene.find_part("raw_top")!!.mesh;
			PolyMesh* jit_top = &ev.scene.find_part("jit_top")!!.mesh;
			for (sz fi = 0; fi < 6; fi++)
			{
				Face f = raw_top.faces[fi];
				bool diff = false;
				for (sz ci = 0; ci < f.count; ci++)
				{
					sz s = f.start + ci;
					if (jit_top.uvs[s].x != raw_top.uvs[s].x || jit_top.uvs[s].y != raw_top.uvs[s].y)
					{
						diff = true;
					}
				}
				test::eq(diff, fi == 4);
			}

			test::eq(ev.scene.find_part("empty_noop")!!.mesh.is_empty(), true);
		}

		// 2. Invalid parameter and missing-UV errors in .kiln and kernel API.
		{
			Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			String[5] bad_scripts = {
				"x = box(1) | uv_jitter(offset=-1)\n",
				"x = box(1) | uv_jitter(rot=-10)\n",
				"x = box(1) | uv_jitter(rot_step=-5)\n",
				"x = box(1) | uv_jitter(scale=1.5)\n",
				"x = box(1) | uv_jitter(scale=1.0)\n",
			};
			foreach (sc : bad_scripts)
			{
				EvalResult r = ev.eval(sc);
				test::eq(r.ok, false);
				test::eq(r.error.contains("uv_jitter()"), true);
				r.free();
			}

			EvalResult r_no_uv = ev.eval("x = sdf_sphere(0.5) | sdf_mesh(res=12) | uv_jitter()\n");
			test::eq(r_no_uv.ok, false);
			test::eq(r_no_uv.error.contains("uv_jitter() requires UVs"), true);
			r_no_uv.free();

			PolyMesh box_no_uv = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
			defer box_no_uv.free();
			box_no_uv.uvs.clear();
			test::@error(mesh::op_uv_jitter(&box_no_uv), mesh::UV_MISSING);

			PolyMesh box_ok = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
			defer box_ok.free();
			test::@error(mesh::op_uv_jitter(&box_ok, offset: -0.1), mesh::INVALID_UV_ARGS);
			test::@error(mesh::op_uv_jitter(&box_ok, offset: double::nan), mesh::INVALID_UV_ARGS);
			test::@error(mesh::op_uv_jitter(&box_ok, rot_deg: double::inf), mesh::INVALID_UV_ARGS);
			test::@error(mesh::op_uv_jitter(&box_ok, scale_var: 1.0), mesh::INVALID_UV_ARGS);
			test::@error(mesh::op_uv_jitter(&box_ok, scale_var: -0.1), mesh::INVALID_UV_ARGS);
		}
	};

	test::eq(tracker.has_leaks(), false);
}

fn void test_issue5_uv_jitter_preserved_through_tileable_bake()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		EvalResult res = ev.eval(
			"material stone = pbr(color=\"#888078\", rough=0.85, tileable=true)\n"
			"cobbles = [box(0.2, 0.1, 0.2) | move(i * 0.5, 0, 0) for i in range(4)] | merge() "
			"| uv_jitter(offset=1.0, rot_step=90, seed=7) | mat(stone)\n"
		);
		assert(res.ok, "Tileable bake eval failed: %s", res.error);
		res.free();

		PolyMesh* m = &ev.scene.find_part("cobbles")!!.mesh;
		float min_u = 1e30f;
		float max_u = -1e30f;
		foreach (uv : m.uvs)
		{
			if (uv.x < min_u) min_u = uv.x;
			if (uv.x > max_u) max_u = uv.x;
		}

		tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
			.bake = { .res = 32, .ao_samples = 0, .threads = 1 },
			.synth = { .threads = 1 },
		}, null, &tracker)!!;
		defer baked.free();

		tex::BakedPart* bp = baked.find_part("cobbles")!!;
		test::eq(bp.tri.uvs.len(), bp.tri.positions.len());
		float b_min_u = 1e30f;
		float b_max_u = -1e30f;
		foreach (uv : bp.tri.uvs)
		{
			if (uv.x < b_min_u) b_min_u = uv.x;
			if (uv.x > b_max_u) b_max_u = uv.x;
		}
		test::eq_approx((double)b_min_u, (double)min_u, delta: 1e-5);
		test::eq_approx((double)b_max_u, (double)max_u, delta: 1e-5);
	};

	test::eq(tracker.has_leaks(), false);
}
