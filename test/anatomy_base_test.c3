module kiln_anatomy_base_test_helpers;

import std::collections::list;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

fn uint uf_find_vert(uint[] parent, uint x) @local
{
	uint root = x;
	while (parent[root] != root) root = parent[root];
	while (parent[x] != root)
	{
		uint nxt = parent[x];
		parent[x] = root;
		x = nxt;
	}
	return root;
}

fn sz count_connected_shells(PolyMesh* m) => @pool()
{
	sz nv = m.verts.len();
	if (nv == 0 || m.faces.len() == 0) return 0;

	uint[] parent = alloc::new_array(tmem, uint, nv);
	bool[] used = alloc::new_array(tmem, bool, nv);
	for (sz i = 0; i < nv; i++) parent[i] = (uint)i;

	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len < 3) continue;
		uint r0 = uf_find_vert(parent, loop[0]);
		used[loop[0]] = true;
		for (sz k = 1; k < loop.len; k++)
		{
			used[loop[k]] = true;
			uint rk = uf_find_vert(parent, loop[k]);
			if (rk != r0) parent[rk] = r0;
		}
	}

	sz shells = 0;
	for (sz i = 0; i < nv; i++)
	{
		if (used[i] && uf_find_vert(parent, (uint)i) == (uint)i) shells++;
	}
	return shells;
}

fn sz count_tagged_faces(PolyMesh* m, String pattern) => @pool()
{
	FaceSelector sel = mesh::make_tag_selector(pattern)!!;
	List {sz} hits = mesh::select_faces(m, sel, tmem);
	return hits.len();
}

fn void assert_all_quads_and_manifold(PolyMesh* m, sz expected_shells, String label)
{
	MeshInvariants inv = mesh::check_invariants(m);
	assert(inv.ok, "%s failed check_invariants (bnd=%d, non_man=%d, wind=%d, nan=%d, deg=%d, vol=%.6g)",
		label, inv.boundary_edges, inv.non_manifold_edges, inv.consistent_winding ? 1 : 0,
		inv.nan_verts, inv.degenerate_faces, inv.volume);
	test::eq(inv.watertight, true);
	test::eq(inv.non_manifold_edges, (sz)0);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.nan_verts, (sz)0);
	test::eq(inv.degenerate_faces, (sz)0);
	test::gt(inv.volume, 0.0);

	foreach (f : m.faces) test::eq(f.count, (sz)4);
	test::eq(count_connected_shells(m), expected_shells);
}

fn void assert_x_symmetric(PolyMesh* m, String label, double tol = 1e-8)
{
	double tol_sq = tol * tol;
	sz n = m.verts.len();
	for (sz i = 0; i < n; i++)
	{
		Vec3d v = m.verts[i];
		Vec3d mirror_v = { -v.x, v.y, v.z };
		bool found = false;
		for (sz j = 0; j < n; j++)
		{
			if ((m.verts[j] - mirror_v).length_sq() <= tol_sq)
			{
				found = true;
				break;
			}
		}
		assert(found, "%s vertex %d (%.6f, %.6f, %.6f) lacks X-symmetric partner", label, i, v.x, v.y, v.z);
	}
}

module kiln_anatomy_base_test @test;

import std::collections::list;
import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;
import kiln_anatomy_base_test_helpers;

fn void test_hand_base_topology_sides_curl_and_tags()
{
	String[7] hand_tags = { "wrist", "palm", "thumb", "index", "middle", "ring", "pinky" };

	for (int sub = 0; sub <= 2; sub++)
	{
		HandBaseParams rp = mesh::default_hand_base_params();
		rp.side = 1;
		rp.curl = 0.0;
		rp.subdivs = sub;
		PolyMesh rh = mesh::build_hand_base(rp)!!;
		defer rh.free();

		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&rh, 1, "right_hand");
		MeshInvariants inv_r = mesh::check_invariants(&rh);
		test::eq_approx(inv_r.bounds.min.x, 0.0, delta: 0.01);
		if (sub == 0)
		{
			test::ge(inv_r.bounds.max.x, 0.180);
			test::le(inv_r.bounds.max.x, 0.196);
		}

		foreach (tag : hand_tags)
		{
			test::gt(kiln_anatomy_base_test_helpers::count_tagged_faces(&rh, tag), (sz)0);
		}

		// Left hand (`side = -1`) is an exact mirror of right hand (`side = 1`).
		HandBaseParams lp = rp;
		lp.side = -1;
		PolyMesh lh = mesh::build_hand_base(lp)!!;
		defer lh.free();
		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&lh, 1, "left_hand");
		MeshInvariants inv_l = mesh::check_invariants(&lh);
		test::eq_approx(inv_l.bounds.min.x, -inv_r.bounds.max.x, delta: 1e-9);
		test::eq_approx(inv_l.bounds.max.x, -inv_r.bounds.min.x, delta: 1e-9);
	}

	// Curling fingers (`curl = 0.9`) reduces X-extent cleanly compared to open (`curl = 0.0`).
	HandBaseParams open_p = mesh::default_hand_base_params();
	open_p.curl = 0.0;
	open_p.subdivs = 1;
	PolyMesh open_h = mesh::build_hand_base(open_p)!!;
	defer open_h.free();

	HandBaseParams fist_p = open_p;
	fist_p.curl = 0.9;
	fist_p.thumb_curl = 0.85;
	PolyMesh fist_h = mesh::build_hand_base(fist_p)!!;
	defer fist_h.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&fist_h, 1, "fist_hand");

	Aabb3d ob = open_h.aabb();
	Aabb3d fb = fist_h.aabb();
	test::lt(fb.max.x, ob.max.x - 0.03);
	test::lt(fb.min.y, ob.min.y);

	// Extreme hand slider bounds (`curl = 1.2`, `spread = -0.5` and `1.2`) remain valid 2-manifold.
	HandBaseParams ext_h = mesh::default_hand_base_params();
	ext_h.curl = 1.2;
	ext_h.spread = -0.5;
	ext_h.thumb_curl = 1.2;
	ext_h.finger_len = 1.6;
	ext_h.thick = 1.7;
	PolyMesh m_ext_h = mesh::build_hand_base(ext_h)!!;
	defer m_ext_h.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&m_ext_h, 1, "hand_extreme_curl");
}

fn void test_head_base_symmetry_eyes_ears_morphs_and_uv_weights()
{
	String[11] eye_head_tags = {
		"face", "brows", "nose", "lips", "eyelids", "ears", "scalp", "neck",
		"eye_sclera", "eye_iris", "eye_pupil",
	};

	for (int sub = 0; sub <= 2; sub++)
	{
		HeadBaseParams hp = mesh::default_head_base_params();
		hp.subdivs = sub;
		hp.include_eyes = true;
		PolyMesh h = mesh::build_head_base(hp)!!;
		defer h.free();

		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&h, 3, "head_with_eyes");
		kiln_anatomy_base_test_helpers::assert_x_symmetric(&h, "head_with_eyes");

		foreach (tag : eye_head_tags)
		{
			test::gt(kiln_anatomy_base_test_helpers::count_tagged_faces(&h, tag), (sz)0);
		}
	}

	// Verify facial faces carry UV weight 3.5f and ears carry 2.0f.
	{
		HeadBaseParams hp = mesh::default_head_base_params();
		hp.subdivs = 1;
		PolyMesh h = mesh::build_head_base(hp)!!;
		defer h.free();

		String[8] face_tags = { "face", "brows", "nose", "lips", "eyelids", "eye_sclera", "eye_iris", "eye_pupil" };
		foreach (tag : face_tags)
		{
			List {sz} faces = mesh::select_faces(&h, mesh::make_tag_selector(tag)!!);
			defer faces.free();
			test::gt(faces.len(), (sz)0);
			foreach (fi : faces) test::eq_approx(h.face_uv_weight(fi), 3.5f, delta: 1e-5f);
		}

		List {sz} ear_faces = mesh::select_faces(&h, mesh::make_tag_selector("ears")!!);
		defer ear_faces.free();
		test::gt(ear_faces.len(), (sz)0);
		foreach (fi : ear_faces) test::eq_approx(h.face_uv_weight(fi), 2.0f, delta: 1e-5f);
	}

	// Head without eyeballs has exactly 1 connected shell.
	{
		HeadBaseParams no_eyes = mesh::default_head_base_params();
		no_eyes.include_eyes = false;
		no_eyes.subdivs = 1;
		PolyMesh h1 = mesh::build_head_base(no_eyes)!!;
		defer h1.free();
		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&h1, 1, "head_no_eyes");
		kiln_anatomy_base_test_helpers::assert_x_symmetric(&h1, "head_no_eyes");
		test::eq(kiln_anatomy_base_test_helpers::count_tagged_faces(&h1, "eye_sclera"), (sz)0);
	}

	// All 3 ear styles and morph sliders (`jaw_w`, `brow`, `nose_len`, `lip_fullness`, etc.).
	HeadBaseParams p_human = mesh::default_head_base_params();
	p_human.ear_style = HUMAN;
	PolyMesh mh = mesh::build_head_base(p_human)!!;
	defer mh.free();

	HeadBaseParams p_pointed = mesh::default_head_base_params();
	p_pointed.ear_style = POINTED;
	PolyMesh mp = mesh::build_head_base(p_pointed)!!;
	defer mp.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mp, 3, "head_pointed");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&mp, "head_pointed");

	HeadBaseParams p_goblin = mesh::default_head_base_params();
	p_goblin.ear_style = GOBLIN;
	p_goblin.jaw_w = 1.25;
	p_goblin.brow = 1.1;
	p_goblin.nose_len = 1.4;
	p_goblin.lip_fullness = 1.4;
	p_goblin.eye_size = 1.2;
	p_goblin.eye_tilt = -8.0;
	PolyMesh mg = mesh::build_head_base(p_goblin)!!;
	defer mg.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mg, 3, "head_goblin");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&mg, "head_goblin");

	Aabb3d bh = mh.aabb();
	Aabb3d bp = mp.aabb();
	Aabb3d bg = mg.aabb();
	test::gt(bp.max.x - bp.min.x, bh.max.x - bh.min.x);
	test::gt(bg.max.x - bg.min.x, bp.max.x - bp.min.x);
	test::gt(bg.max.z, bh.max.z);

	// Extreme morph slider bounds stay manifold and symmetric.
	HeadBaseParams p_ext = mesh::default_head_base_params();
	p_ext.eye_size = 1.8;
	p_ext.eye_spacing = 0.7;
	p_ext.nose_w = 1.8;
	p_ext.mouth_w = 1.6;
	p_ext.cranium = 1.5;
	p_ext.neck_thick = 0.6;
	p_ext.chin = 1.0;
	p_ext.cheekbones = 1.0;
	p_ext.eye_depth = -1.0;
	p_ext.nose_bridge = 1.0;
	PolyMesh mext = mesh::build_head_base(p_ext)!!;
	defer mext.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mext, 3, "head_extreme_morphs");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&mext, "head_extreme_morphs");

	// Open-neck mode produces 18 boundary edges and 0 non-manifold edges.
	HeadBaseParams p_open = mesh::default_head_base_params();
	p_open.open_neck = true;
	p_open.subdivs = 0;
	PolyMesh hopen = mesh::build_head_base(p_open)!!;
	defer hopen.free();
	MeshInvariants iopen = mesh::check_invariants(&hopen);
	test::eq(iopen.boundary_edges, (sz)18);
	test::eq(iopen.non_manifold_edges, (sz)0);
	test::eq(iopen.consistent_winding, true);
}

fn void test_humanoid_base_poses_morphs_and_garment_extraction()
{
	// 1. Subdivs 0 and 1 across default A-pose (3 shells: body+head+hands + 2 eyeballs).
	for (int sub = 0; sub <= 1; sub++)
	{
		HumanoidBaseParams p = mesh::default_humanoid_base_params();
		p.subdivs = sub;
		PolyMesh m = mesh::build_humanoid_base(p)!!;
		defer m.free();

		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&m, 3, "humanoid_apose");
		kiln_anatomy_base_test_helpers::assert_x_symmetric(&m, "humanoid_apose");

		Aabb3d box = m.aabb();
		test::lt(math::abs(box.min.y), 1e-5);
		double h_actual = box.max.y - box.min.y;
		test::lt(math::abs(h_actual - p.height), p.height * 0.02);
	}

	// 2. Without eyes -> strictly 1 single connected watertight shell!
	{
		HumanoidBaseParams p = mesh::default_humanoid_base_params();
		p.head.include_eyes = false;
		PolyMesh m = mesh::build_humanoid_base(p)!!;
		defer m.free();
		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&m, 1, "humanoid_no_eyes");
		kiln_anatomy_base_test_helpers::assert_x_symmetric(&m, "humanoid_no_eyes");
	}

	// 3. T-pose, Relaxed pose, Muscular build, Feminine, Heavy morphs.
	HumanoidBaseParams p_t = mesh::default_humanoid_base_params();
	p_t.pose = TPOSE;
	PolyMesh mt = mesh::build_humanoid_base(p_t)!!;
	defer mt.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mt, 3, "humanoid_tpose");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&mt, "humanoid_tpose");

	HumanoidBaseParams p_r = mesh::default_humanoid_base_params();
	p_r.pose = RELAXED;
	PolyMesh mr = mesh::build_humanoid_base(p_r)!!;
	defer mr.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mr, 3, "humanoid_relaxed");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&mr, "humanoid_relaxed");

	test::gt(mt.aabb().size().x, mr.aabb().size().x + 0.3);

	HumanoidBaseParams p_musc = mesh::default_humanoid_base_params();
	p_musc.build = 0.8;
	p_musc.heavy = 0.2;
	PolyMesh mm = mesh::build_humanoid_base(p_musc)!!;
	defer mm.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mm, 3, "humanoid_muscular");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&mm, "humanoid_muscular");

	HumanoidBaseParams p_fem = mesh::default_humanoid_base_params();
	p_fem.feminine = 0.8;
	p_fem.height = 1.68;
	PolyMesh mf = mesh::build_humanoid_base(p_fem)!!;
	defer mf.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mf, 3, "humanoid_feminine");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&mf, "humanoid_feminine");
	test::lt(math::abs(mf.aabb().min.y), 1e-5);
	test::lt(math::abs(mf.aabb().size().y - 1.68), 1.68 * 0.02);

	HumanoidBaseParams p_hvy = mesh::default_humanoid_base_params();
	p_hvy.heavy = 0.6;
	PolyMesh mh = mesh::build_humanoid_base(p_hvy)!!;
	defer mh.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mh, 3, "humanoid_heavy");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&mh, "humanoid_heavy");

	// 4. Garment extraction (`op_extract`) on tunic and 5-finger gloves produces watertight 2-manifold garments.
	HumanoidBaseParams p_gar = mesh::default_humanoid_base_params();
	PolyMesh body = mesh::build_humanoid_base(p_gar)!!;
	defer body.free();

	ExtractParams tunic_p = mesh::default_extract_params(mesh::make_tag_selector("chest|abdomen")!!);
	PolyMesh tunic = mesh::op_extract(&body, tunic_p)!!;
	defer tunic.free();
	MeshInvariants t_inv = mesh::check_invariants(&tunic);
	test::eq(t_inv.ok, true);
	test::eq(t_inv.watertight, true);
	test::eq(t_inv.non_manifold_edges, (sz)0);
	test::eq(t_inv.consistent_winding, true);
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&tunic, "extracted_tunic");

	ExtractParams glove_p = mesh::default_extract_params(mesh::make_tag_selector("palm|thumb|index|middle|ring|pinky")!!);
	glove_p.offset = 0.002;
	glove_p.thickness = 0.002;
	PolyMesh gloves = mesh::op_extract(&body, glove_p)!!;
	defer gloves.free();
	MeshInvariants g_inv = mesh::check_invariants(&gloves);
	test::eq(g_inv.ok, true);
	test::eq(g_inv.watertight, true);
	test::eq(g_inv.non_manifold_edges, (sz)0);
	test::eq(g_inv.consistent_winding, true);
	test::eq(kiln_anatomy_base_test_helpers::count_connected_shells(&gloves), (sz)2);
}

fn void test_anatomy_base_errors_and_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	// Hand validation errors.
	HandBaseParams bad_hand = mesh::default_hand_base_params();
	bad_hand.scale = 0.0;
	test::@error(mesh::build_hand_base(bad_hand, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_hand = mesh::default_hand_base_params();
	bad_hand.side = 0;
	test::@error(mesh::build_hand_base(bad_hand, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_hand = mesh::default_hand_base_params();
	bad_hand.curl = 5.0;
	test::@error(mesh::build_hand_base(bad_hand, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_hand = mesh::default_hand_base_params();
	bad_hand.subdivs = 3;
	test::@error(mesh::build_hand_base(bad_hand, &tracker), mesh::INVALID_ANATOMY_ARGS);

	// Head validation errors.
	HeadBaseParams bad_head = mesh::default_head_base_params();
	bad_head.scale = -1.0;
	test::@error(mesh::build_head_base(bad_head, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_head = mesh::default_head_base_params();
	bad_head.jaw_w = 0.05;
	test::@error(mesh::build_head_base(bad_head, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_head = mesh::default_head_base_params();
	bad_head.eye_size = double::nan;
	test::@error(mesh::build_head_base(bad_head, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_head = mesh::default_head_base_params();
	bad_head.subdivs = 4;
	test::@error(mesh::build_head_base(bad_head, &tracker), mesh::INVALID_ANATOMY_ARGS);

	// Humanoid validation errors.
	HumanoidBaseParams bad_hum = mesh::default_humanoid_base_params();
	bad_hum.height = 0.1;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_hum = mesh::default_humanoid_base_params();
	bad_hum.shoulder_w = -0.4;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_hum = mesh::default_humanoid_base_params();
	bad_hum.subdivs = -1;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);

	// Parsers.
	test::eq(mesh::parse_ear_style("POINTED")!!, EarStyle.POINTED);
	test::eq(mesh::parse_ear_style("elf")!!, EarStyle.POINTED);
	test::eq(mesh::parse_ear_style("goblin")!!, EarStyle.GOBLIN);
	test::@error(mesh::parse_ear_style("unknown"), mesh::INVALID_ANATOMY_ARGS);
	test::eq(mesh::parse_humanoid_pose("a_pose")!!, HumanoidPose.APOSE);
	test::eq(mesh::parse_humanoid_pose("TPOSE")!!, HumanoidPose.TPOSE);
	test::eq(mesh::parse_humanoid_pose("natural")!!, HumanoidPose.RELAXED);
	test::@error(mesh::parse_humanoid_pose("sitting"), mesh::INVALID_ANATOMY_ARGS);

	// Happy paths leak zero bytes.
	{
		PolyMesh h = mesh::build_hand_base(allocator: &tracker)!!;
		defer h.free();
		PolyMesh hd = mesh::build_head_base(allocator: &tracker)!!;
		defer hd.free();
		PolyMesh hm = mesh::build_humanoid_base(allocator: &tracker)!!;
		defer hm.free();
	}
	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

