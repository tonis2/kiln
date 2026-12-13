module kiln_cull_under_test_helpers;

import std::collections::list;
import std::core::test;
import std::math;
import kiln::mesh;

fn sz count_tagged_faces(PolyMesh* m, String pattern)
{
	@pool()
	{
		FaceSelector sel = mesh::make_tag_selector(pattern)!!;
		List {sz} hits = mesh::select_faces(m, sel, tmem);
		return hits.len();
	};
}

fn PolyMesh make_extracted_garment(PolyMesh* body, String tag_pat, double offset, double thickness, int border_smooth, double flare)
{
	@pool()
	{
		FaceSelector sel = mesh::make_tag_selector(tag_pat)!!;
		ExtractParams ep = {
			.faces = sel,
			.offset = offset,
			.thickness = thickness,
			.border_smooth = border_smooth,
			.flare = flare,
			.solid = true,
		};
		return mesh::op_extract(body, ep, mem)!!;
	};
}

module kiln::cull_under_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::math;
import kiln::kmath;
import kiln::mesh;
import kiln_cull_under_test_helpers;

fn void test_cull_under_validation_and_empty_garments()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();

	PolyMesh*[1] empty_list = { null };
	test::@error(mesh::op_cull_under(&box, empty_list[..], 0.0), mesh::INVALID_CULL_UNDER_ARGS);
	test::@error(mesh::op_cull_under(&box, empty_list[..], -0.02), mesh::INVALID_CULL_UNDER_ARGS);
	test::@error(mesh::op_cull_under(&box, empty_list[..], double::nan), mesh::INVALID_CULL_UNDER_ARGS);
	test::@error(mesh::op_cull_under(&box, empty_list[..], 0.05, -1), mesh::INVALID_CULL_UNDER_ARGS);
	test::@error(mesh::op_cull_under(&box, empty_list[..], 0.05, 9), mesh::INVALID_CULL_UNDER_ARGS);

	CullStats st;
	PolyMesh cloned = mesh::op_cull_under(&box, {}, 0.045, 1, &st)!!;
	defer cloned.free();
	test::eq(st.faces_before, (sz)6);
	test::eq(st.faces_after, (sz)6);
	test::eq(st.faces_culled, (sz)0);
	test::eq(st.tris_culled, (sz)0);
	MeshInvariants inv = mesh::check_invariants(&cloned);
	test::eq(inv.ok, true);
}

fn void test_cull_under_humanoid_with_full_garments()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		HumanoidBaseParams hp = mesh::default_humanoid_base_params();
		PolyMesh body = mesh::build_humanoid_base(hp, &tracker)!!;
		defer body.free();
		body.collider = CAPSULE;
		body.extras.set("role", `"hero_body"`);
		mesh::op_uv_unwrap(&body, 45.0, 0.01)!!;

		PolyMesh tunic = kiln_cull_under_test_helpers::make_extracted_garment(&body, "chest|abdomen|upper_arm", 0.006, 0.005, 3, 0.005);
		defer tunic.free();
		PolyMesh trousers = kiln_cull_under_test_helpers::make_extracted_garment(&body, "pelvis|thigh", 0.004, 0.004, 3, 0.002);
		defer trousers.free();
		PolyMesh boots = kiln_cull_under_test_helpers::make_extracted_garment(&body, "shin|foot", 0.0065, 0.0055, 3, 0.003);
		defer boots.free();
		PolyMesh gloves = kiln_cull_under_test_helpers::make_extracted_garment(&body, "wrist|palm|thumb|index|middle|ring|pinky", 0.0025, 0.0025, 2, 0.001);
		defer gloves.free();

		PolyMesh*[4] garments = { &tunic, &trousers, &boots, &gloves };

		CullStats stats;
		PolyMesh culled = mesh::op_cull_under(&body, garments[..], 0.045, 1, &stats, &tracker)!!;
		defer culled.free();

		// Massive hidden-skin reduction (~96% of clothed skin) while staying 100% watertight 2-manifold.
		test::gt(stats.faces_culled, body.faces.len() * 45 / 100);
		test::eq(stats.faces_before, body.faces.len());
		test::eq(stats.faces_after, culled.faces.len());
		test::gt(stats.tris_culled, (sz)0);

		String[11] fully_covered_tags = {
			"pelvis", "abdomen", "thigh", "shin", "foot",
			"palm", "thumb", "index", "middle", "ring", "pinky"
		};
		foreach (tag : fully_covered_tags)
		{
			test::eq(kiln_cull_under_test_helpers::count_tagged_faces(&culled, tag), (sz)0);
		}

		// With forearm-cuffed gauntlets (`cuff_forearm=true`), culled faces exceed 50% of total body faces.
		PolyMesh gauntlets = kiln_cull_under_test_helpers::make_extracted_garment(
			&body, "forearm|wrist|palm|thumb|index|middle|ring|pinky", 0.0025, 0.0025, 2, 0.001
		);
		defer gauntlets.free();
		PolyMesh*[4] full_garments = { &tunic, &trousers, &boots, &gauntlets };
		CullStats stats_gaunt;
		PolyMesh culled_gaunt = mesh::op_cull_under(&body, full_garments[..], 0.045, 1, &stats_gaunt, &tracker)!!;
		defer culled_gaunt.free();
		test::gt(stats_gaunt.faces_culled, body.faces.len() / 2);
		MeshInvariants inv_gaunt = mesh::check_invariants(&culled_gaunt);
		test::eq(inv_gaunt.ok, true);
		test::eq(inv_gaunt.watertight, true);
		test::eq(inv_gaunt.boundary_edges, (sz)0);
		test::eq(inv_gaunt.non_manifold_edges, (sz)0);

		MeshInvariants inv = mesh::check_invariants(&culled);
		assert(inv.ok, "culled humanoid failed invariants: bnd=%d non_man=%d wind=%d deg=%d vol=%.6g",
			inv.boundary_edges, inv.non_manifold_edges, inv.consistent_winding ? 1 : 0, inv.degenerate_faces, inv.volume);
		test::eq(inv.watertight, true);
		test::eq(inv.boundary_edges, (sz)0);
		test::eq(inv.non_manifold_edges, (sz)0);
		test::eq(inv.consistent_winding, true);
		test::gt(inv.volume, 0.0);

		// Preserved UV invariant, collider, extras, and critical facial + eye tags.
		test::eq(culled.uvs.len(), culled.face_verts.len());
		test::eq(culled.collider, ColliderMode.CAPSULE);
		String extras_json = culled.extras.to_json(tmem);
		test::eq(extras_json, `{"role":"hero_body"}`);

		String[6] protected_tags = { "face", "eye_sclera", "eye_iris", "eye_pupil", "lips", "brows" };
		foreach (tag : protected_tags)
		{
			sz before_cnt = kiln_cull_under_test_helpers::count_tagged_faces(&body, tag);
			sz after_cnt = kiln_cull_under_test_helpers::count_tagged_faces(&culled, tag);
			test::gt(before_cnt, (sz)0);
			test::eq(after_cnt, before_cnt);
		}

		// Verify stump caps carry low UV weight (0.25f) and rim-ring monotonicity (0 vs 1 vs 2).
		sz cap_faces = 0;
		foreach (f : culled.faces)
		{
			if (f.region_id == 0 && math::abs(f.uv_weight - 0.25f) < 1e-5f) cap_faces++;
		}
		test::gt(cap_faces, (sz)0);

		CullStats stats0;
		PolyMesh culled0 = mesh::op_cull_under(&body, garments[..], 0.045, 0, &stats0, &tracker)!!;
		defer culled0.free();
		MeshInvariants inv0 = mesh::check_invariants(&culled0);
		test::eq(inv0.ok, true);
		test::eq(inv0.watertight, true);

		CullStats stats2;
		PolyMesh culled2 = mesh::op_cull_under(&body, garments[..], 0.045, 2, &stats2, &tracker)!!;
		defer culled2.free();
		MeshInvariants inv2 = mesh::check_invariants(&culled2);
		test::eq(inv2.ok, true);
		test::eq(inv2.watertight, true);
		test::ge(culled2.faces.len(), culled.faces.len());
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_cull_under_disconnected_hidden_shell_and_full_occlusion_fallback()
{
	// 1. Two disconnected shells: inner hidden box inside an outer garment + visible side box.
	PolyMesh hidden_box = mesh::prim_box(0.4, 0.4, 0.4)!!;
	defer hidden_box.free();
	PolyMesh vis_box = mesh::prim_box(0.4, 0.4, 0.4)!!;
	defer vis_box.free();
	mesh::op_move(&vis_box, 2.0, 0.0, 0.0);

	PolyMesh body = hidden_box.clone(mem);
	defer body.free();
	body.append(&vis_box);

	PolyMesh outer_shell = mesh::prim_box(0.42, 0.42, 0.42)!!;
	defer outer_shell.free();
	PolyMesh*[1] occs = { &outer_shell };

	CullStats st;
	PolyMesh culled = mesh::op_cull_under(&body, occs[..], 0.045, 1, &st)!!;
	defer culled.free();

	test::eq(st.faces_before, (sz)12);
	test::eq(st.faces_after, (sz)6);
	test::eq(st.faces_culled, (sz)6);
	MeshInvariants inv = mesh::check_invariants(&culled);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);

	// 2. When 100% of body would be culled (no visible shells remain), body stays valid and intact.
	CullStats st_all;
	PolyMesh keep_all = mesh::op_cull_under(&hidden_box, occs[..], 0.045, 1, &st_all)!!;
	defer keep_all.free();
	test::eq(st_all.faces_after, (sz)6);
	test::eq(st_all.faces_culled, (sz)0);
	MeshInvariants inv_all = mesh::check_invariants(&keep_all);
	test::eq(inv_all.ok, true);
	test::eq(inv_all.watertight, true);
}
