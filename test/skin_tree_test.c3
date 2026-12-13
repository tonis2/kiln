module kiln_skin_tree_test @test;

import std::collections::list;
import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

macro void assert_x_symmetric(PolyMesh* m, double eps = 1e-9)
{
	MeshInvariants inv = mesh::check_invariants(m);
	test::eq_approx(inv.bounds.min.x, -inv.bounds.max.x, delta: eps);

	foreach (v : m.verts)
	{
		Vec3d mirrored = { -v.x, v.y, v.z };
		bool found = false;
		foreach (u : m.verts)
		{
			Vec3d d = u - mirrored;
			if (d.dot(d) <= eps * eps)
			{
				found = true;
				break;
			}
		}
		test::eq(found, true);
	}
}

fn void test_skin_tree_isolated_and_single_bone()
{
	SkinNode[] iso = {
		{ .name = "orb", .parent = -1, .pos = { 1.0, 2.0, 3.0 }, .radii = { 0.2, 0.3, 0.1 }, .tag = "torso" },
	};

	PolyMesh m0 = mesh::build_skin_tree(iso)!!;
	defer m0.free();

	MeshInvariants inv0 = mesh::check_invariants(&m0);
	test::eq(inv0.ok, true);
	test::eq(inv0.watertight, true);
	test::eq(inv0.consistent_winding, true);
	test::eq(inv0.genus, 0);
	test::eq(inv0.nan_verts, 0);
	test::eq(inv0.degenerate_faces, 0);
	test::eq(inv0.faces, 24);
	foreach (f : m0.faces) test::eq(f.count, 4);
	test::eq_approx(inv0.bounds.min.x, 0.8, delta: 1e-9);
	test::eq_approx(inv0.bounds.max.x, 1.2, delta: 1e-9);
	test::eq_approx(inv0.bounds.min.y, 1.7, delta: 1e-9);
	test::eq_approx(inv0.bounds.max.y, 2.3, delta: 1e-9);
	test::eq_approx(inv0.bounds.min.z, 2.9, delta: 1e-9);
	test::eq_approx(inv0.bounds.max.z, 3.1, delta: 1e-9);

	List {sz} torso_faces = mesh::select_faces(&m0, mesh::make_tag_selector("torso")!!);
	defer torso_faces.free();
	test::eq(torso_faces.len(), 24);

	// 2-node vertical capsule bone across subdivisions and limb segment counts.
	SkinNode[] bone = {
		{ .name = "base", .parent = -1, .pos = { 0.0, 0.0, 0.0 }, .radii = { 0.1, 0.1, 0.1 } },
		{ .name = "tip",  .parent = 0,  .pos = { 0.0, 0.6, 0.0 }, .radii = { 0.06, 0.06, 0.06 } },
	};

	PolyMesh b0 = mesh::build_skin_tree(bone, { .subdivs = 0, .limb_segments = 1 })!!;
	defer b0.free();
	MeshInvariants ib0 = mesh::check_invariants(&b0);
	test::eq(ib0.ok, true);
	test::eq(ib0.genus, 0);
	foreach (f : b0.faces) test::eq(f.count, 4);

	PolyMesh b2 = mesh::build_skin_tree(bone, { .subdivs = 2, .limb_segments = 4 })!!;
	defer b2.free();
	MeshInvariants ib2 = mesh::check_invariants(&b2);
	test::eq(ib2.ok, true);
	test::eq(ib2.genus, 0);
	foreach (f : b2.faces) test::eq(f.count, 4);
}

fn void test_skin_tree_bent_arm_90_deg()
{
	SkinNode[] arm = {
		{ .name = "shoulder", .parent = -1, .pos = { 0.0, 0.0, 0.0 }, .radii = { 0.07, 0.07, 0.07 }, .tag = "upper_arm" },
		{ .name = "elbow",    .parent = 0,  .pos = { 0.30, 0.0, 0.0 }, .radii = { 0.055, 0.055, 0.055 }, .tag = "upper_arm" },
		{ .name = "wrist",    .parent = 1,  .pos = { 0.30, -0.28, 0.0 }, .radii = { 0.04, 0.04, 0.03 }, .roll_deg = 15.0, .tag = "forearm" },
	};

	PolyMesh cage = mesh::build_skin_tree(arm, { .subdivs = 0, .limb_segments = 2, .uv_weight = 2.5f })!!;
	defer cage.free();

	MeshInvariants inv0 = mesh::check_invariants(&cage);
	test::eq(inv0.ok, true);
	test::eq(inv0.watertight, true);
	test::eq(inv0.consistent_winding, true);
	test::eq(inv0.genus, 0);
	test::eq(inv0.nan_verts, 0);
	test::eq(inv0.degenerate_faces, 0);
	test::gt(inv0.volume, 0.002);
	foreach (f : cage.faces) test::eq(f.count, 4);
	for (sz fi = 0; fi < cage.faces.len(); fi++)
	{
		test::eq_approx(cage.face_uv_weight(fi), 2.5f, delta: 1e-5f);
	}

	PolyMesh smooth = mesh::build_skin_tree(arm, { .subdivs = 2, .limb_segments = 2, .uv_weight = 2.5f })!!;
	defer smooth.free();

	MeshInvariants inv2 = mesh::check_invariants(&smooth);
	test::eq(inv2.ok, true);
	test::eq(inv2.watertight, true);
	test::eq(inv2.consistent_winding, true);
	test::eq(inv2.genus, 0);
	test::gt(inv2.volume, 0.002);
	foreach (f : smooth.faces) test::eq(f.count, 4);

	List {sz} forearm_faces = mesh::select_faces(&smooth, mesh::make_tag_selector("forearm")!!);
	defer forearm_faces.free();
	test::gt(forearm_faces.len(), 0);
}

fn void test_skin_tree_y_branch_and_torso_x_symmetry()
{
	// 3-way symmetric Y-branch.
	SkinNode[] y_branch = {
		{ .name = "base",  .parent = -1, .pos = {  0.0, 0.0, 0.0 }, .radii = { 0.08, 0.08, 0.08 } },
		{ .name = "fork",  .parent = 0,  .pos = {  0.0, 0.3, 0.0 }, .radii = { 0.09, 0.09, 0.09 } },
		{ .name = "left",  .parent = 1,  .pos = { -0.25, 0.6, 0.0 }, .radii = { 0.05, 0.05, 0.05 } },
		{ .name = "right", .parent = 1,  .pos = {  0.25, 0.6, 0.0 }, .radii = { 0.05, 0.05, 0.05 } },
	};

	PolyMesh y0 = mesh::build_skin_tree(y_branch, { .subdivs = 0, .limb_segments = 1 })!!;
	defer y0.free();
	MeshInvariants iy0 = mesh::check_invariants(&y0);
	test::eq(iy0.ok, true);
	test::eq(iy0.genus, 0);
	assert_x_symmetric(&y0);

	PolyMesh y1 = mesh::build_skin_tree(y_branch, { .subdivs = 1, .limb_segments = 2 })!!;
	defer y1.free();
	MeshInvariants iy1 = mesh::check_invariants(&y1);
	test::eq(iy1.ok, true);
	test::eq(iy1.genus, 0);
	foreach (f : y1.faces) test::eq(f.count, 4);
	assert_x_symmetric(&y1);

	// 4-way humanoid torso hub (`waist -> chest -> { neck, l_shoulder -> l_elbow, r_shoulder -> r_elbow }`).
	SkinNode[] torso = {
		{ .name = "waist",      .parent = -1, .pos = {  0.0,  0.90, 0.0 }, .radii = { 0.14, 0.12, 0.11 }, .tag = "waist" },
		{ .name = "chest",      .parent = 0,  .pos = {  0.0,  1.30, 0.0 }, .radii = { 0.18, 0.15, 0.12 }, .tag = "chest" },
		{ .name = "neck",       .parent = 1,  .pos = {  0.0,  1.58, 0.0 }, .radii = { 0.06, 0.06, 0.06 }, .tag = "neck" },
		{ .name = "l_shoulder", .parent = 1,  .pos = { -0.24, 1.36, 0.0 }, .radii = { 0.065, 0.065, 0.065 }, .tag = "left_arm" },
		{ .name = "l_elbow",    .parent = 3,  .pos = { -0.46, 1.12, 0.05 }, .radii = { 0.05, 0.05, 0.05 }, .tag = "left_arm" },
		{ .name = "r_shoulder", .parent = 1,  .pos = {  0.24, 1.36, 0.0 }, .radii = { 0.065, 0.065, 0.065 }, .tag = "right_arm" },
		{ .name = "r_elbow",    .parent = 5,  .pos = {  0.46, 1.12, 0.05 }, .radii = { 0.05, 0.05, 0.05 }, .tag = "right_arm" },
	};

	PolyMesh t0 = mesh::build_skin_tree(torso, { .subdivs = 0, .limb_segments = 2 })!!;
	defer t0.free();
	MeshInvariants it0 = mesh::check_invariants(&t0);
	test::eq(it0.ok, true);
	test::eq(it0.genus, 0);
	assert_x_symmetric(&t0);

	PolyMesh t2 = mesh::build_skin_tree(torso, { .subdivs = 2, .limb_segments = 2 })!!;
	defer t2.free();
	MeshInvariants it2 = mesh::check_invariants(&t2);
	test::eq(it2.ok, true);
	test::eq(it2.genus, 0);
	foreach (f : t2.faces) test::eq(f.count, 4);
	assert_x_symmetric(&t2);
}

fn void test_skin_tree_five_finger_hand_and_tags()
{
	// 17-node articulated 5-finger hand (`wrist -> palm -> 5 fingers x 3 phalanges`) with natural curl.
	SkinNode[] hand = {
		{ .name = "wrist",   .parent = -1, .pos = {  0.000, 0.000,  0.000 }, .radii = { 0.028, 0.025, 0.015 }, .tag = "wrist" },
		{ .name = "palm",    .parent = 0,  .pos = {  0.000, 0.052,  0.000 }, .radii = { 0.044, 0.040, 0.016 }, .tag = "palm" },

		// Thumb (3 phalanges)
		{ .name = "thumb1",  .parent = 1,  .pos = { -0.042, 0.066,  0.012 }, .radii = { 0.011, 0.011, 0.010 }, .tag = "thumb" },
		{ .name = "thumb2",  .parent = 2,  .pos = { -0.062, 0.088,  0.022 }, .radii = { 0.009, 0.009, 0.009 }, .tag = "thumb" },
		{ .name = "thumb3",  .parent = 3,  .pos = { -0.072, 0.110,  0.032 }, .radii = { 0.007, 0.007, 0.007 }, .tag = "thumb" },

		// Index finger (3 phalanges)
		{ .name = "index1",  .parent = 1,  .pos = { -0.030, 0.106,  0.002 }, .radii = { 0.009, 0.009, 0.009 }, .tag = "index" },
		{ .name = "index2",  .parent = 5,  .pos = { -0.033, 0.140,  0.010 }, .radii = { 0.008, 0.008, 0.008 }, .tag = "index" },
		{ .name = "index3",  .parent = 6,  .pos = { -0.034, 0.166,  0.022 }, .radii = { 0.0065, 0.0065, 0.0065 }, .tag = "index" },

		// Middle finger (3 phalanges)
		{ .name = "middle1", .parent = 1,  .pos = { -0.009, 0.112,  0.000 }, .radii = { 0.009, 0.009, 0.009 }, .tag = "middle" },
		{ .name = "middle2", .parent = 8,  .pos = { -0.009, 0.150,  0.008 }, .radii = { 0.008, 0.008, 0.008 }, .tag = "middle" },
		{ .name = "middle3", .parent = 9,  .pos = { -0.009, 0.178,  0.020 }, .radii = { 0.0065, 0.0065, 0.0065 }, .tag = "middle" },

		// Ring finger (3 phalanges)
		{ .name = "ring1",   .parent = 1,  .pos = {  0.012, 0.108,  0.000 }, .radii = { 0.0085, 0.0085, 0.0085 }, .tag = "ring" },
		{ .name = "ring2",   .parent = 11, .pos = {  0.013, 0.143,  0.009 }, .radii = { 0.0075, 0.0075, 0.0075 }, .tag = "ring" },
		{ .name = "ring3",   .parent = 12, .pos = {  0.014, 0.169,  0.021 }, .radii = { 0.006, 0.006, 0.006 }, .tag = "ring" },

		// Pinky finger (3 phalanges)
		{ .name = "pinky1",  .parent = 1,  .pos = {  0.031, 0.099,  0.002 }, .radii = { 0.0075, 0.0075, 0.0075 }, .tag = "pinky" },
		{ .name = "pinky2",  .parent = 14, .pos = {  0.035, 0.128,  0.010 }, .radii = { 0.0065, 0.0065, 0.0065 }, .tag = "pinky" },
		{ .name = "pinky3",  .parent = 15, .pos = {  0.037, 0.149,  0.020 }, .radii = { 0.0055, 0.0055, 0.0055 }, .tag = "pinky" },
	};

	String[7] tags = { "wrist", "palm", "thumb", "index", "middle", "ring", "pinky" };

	for (int sub = 0; sub <= 2; sub++)
	{
		PolyMesh mesh_hand = mesh::build_skin_tree(hand, { .subdivs = sub, .limb_segments = 2 })!!;
		defer mesh_hand.free();

		MeshInvariants inv = mesh::check_invariants(&mesh_hand);
		test::eq(inv.ok, true);
		test::eq(inv.watertight, true);
		test::eq(inv.consistent_winding, true);
		test::eq(inv.non_manifold_edges, 0);
		test::eq(inv.boundary_edges, 0);
		test::eq(inv.nan_verts, 0);
		test::eq(inv.degenerate_faces, 0);
		test::eq(inv.genus, 0);
		test::gt(inv.volume, 0.0);

		if (sub >= 1)
		{
			foreach (f : mesh_hand.faces) test::eq(f.count, 4);
		}

		// Every anatomical region tag selects a non-empty face set, disjoint and partitioning all faces.
		sz[] owner = alloc::new_array(mem, sz, mesh_hand.faces.len());
		defer free(owner);
		foreach (&o : owner) *o = -1;

		sz total_tagged = 0;
		foreach (ti, t : tags)
		{
			List {sz} sel = mesh::select_faces(&mesh_hand, mesh::make_tag_selector(t)!!);
			defer sel.free();
			test::gt(sel.len(), 0);
			total_tagged += sel.len();
			foreach (fi : sel)
			{
				test::eq(owner[fi], -1);
				owner[fi] = (sz)ti;
			}
		}
		test::eq(total_tagged, mesh_hand.faces.len());
	}
}

fn void test_skin_tree_forest_spider_and_narrow_angles()
{
	// Disconnected 2-tree forest.
	SkinNode[] forest = {
		{ .parent = -1, .pos = { -1.0, 0.0, 0.0 }, .radii = { 0.1, 0.1, 0.1 }, .tag = "left" },
		{ .parent = 0,  .pos = { -1.0, 0.5, 0.0 }, .radii = { 0.08, 0.08, 0.08 }, .tag = "left" },
		{ .parent = -1, .pos = {  1.0, 0.0, 0.0 }, .radii = { 0.1, 0.1, 0.1 }, .tag = "right" },
		{ .parent = 2,  .pos = {  1.0, 0.5, 0.0 }, .radii = { 0.08, 0.08, 0.08 }, .tag = "right" },
	};
	PolyMesh fm = mesh::build_skin_tree(forest, { .subdivs = 1 })!!;
	defer fm.free();
	MeshInvariants finv = mesh::check_invariants(&fm);
	test::eq(finv.ok, true);
	test::eq(finv.watertight, true);
	test::eq(finv.genus, 0);

	// 10-way spider/cephalothorax hub (`abdomen + head + 8 legs`) including tight 10-degree fork.
	SkinNode[19] spider;
	spider[0] = { .name = "thorax",  .parent = -1, .pos = { 0.0, 0.2, 0.0 }, .radii = { 0.10, 0.06, 0.14 } };
	spider[1] = { .name = "abdomen", .parent = 0,  .pos = { 0.0, 0.24, -0.35 }, .radii = { 0.14, 0.12, 0.18 } };
	spider[2] = { .name = "head",    .parent = 0,  .pos = { 0.0, 0.20,  0.25 }, .radii = { 0.07, 0.06, 0.08 } };

	for (int leg = 0; leg < 4; leg++)
	{
		double z_off = -0.09 + 0.06 * (double)leg;
		int lk = 3 + leg * 2;
		spider[lk]     = { .parent = 0,  .pos = { -0.25, 0.26, z_off }, .radii = { 0.015, 0.015, 0.015 } };
		spider[lk + 1] = { .parent = lk, .pos = { -0.36, 0.02, z_off }, .radii = { 0.010, 0.010, 0.010 } };

		int rk = 11 + leg * 2;
		spider[rk]     = { .parent = 0,  .pos = {  0.25, 0.26, z_off }, .radii = { 0.015, 0.015, 0.015 } };
		spider[rk + 1] = { .parent = rk, .pos = {  0.36, 0.02, z_off }, .radii = { 0.010, 0.010, 0.010 } };
	}

	PolyMesh sm = mesh::build_skin_tree(spider[..], { .subdivs = 1, .limb_segments = 2 })!!;
	defer sm.free();
	MeshInvariants sinv = mesh::check_invariants(&sm);
	test::eq(sinv.ok, true);
	test::eq(sinv.watertight, true);
	test::eq(sinv.genus, 0);
	assert_x_symmetric(&sm);

	// Narrow 2-degree 3-way branch + micro-scale (2 mm radii).
	double rad2 = kmath::deg_to_rad(2.0);
	SkinNode[] narrow = {
		{ .parent = -1, .pos = { 0.0, 0.0, 0.0 }, .radii = { 0.002, 0.002, 0.002 } },
		{ .parent = 0,  .pos = { 0.0, 0.015, 0.0 }, .radii = { 0.0025, 0.0025, 0.0025 } },
		{ .parent = 1,  .pos = { -0.02 * math::sin(rad2), 0.015 + 0.02 * math::cos(rad2), 0.0 }, .radii = { 0.002, 0.002, 0.002 } },
		{ .parent = 1,  .pos = {  0.02 * math::sin(rad2), 0.015 + 0.02 * math::cos(rad2), 0.0 }, .radii = { 0.002, 0.002, 0.002 } },
	};
	PolyMesh nm = mesh::build_skin_tree(narrow, { .subdivs = 1 })!!;
	defer nm.free();
	MeshInvariants ninv = mesh::check_invariants(&nm);
	test::eq(ninv.ok, true);
	test::eq(ninv.degenerate_faces, 0);
	test::eq(ninv.genus, 0);

	// Root itself as a 3-way hub connected directly to another 4-way hub (`pelvis -> chest`), plus sharp 160-deg elbow.
	SkinNode[] multi_hub = {
		{ .name = "pelvis", .parent = -1, .pos = {  0.0, 0.9, 0.0 }, .radii = { 0.14, 0.10, 0.11 }, .tag = "pelvis" },
		{ .name = "l_leg",  .parent = 0,  .pos = { -0.15, 0.2, 0.0 }, .radii = { 0.07, 0.07, 0.07 }, .tag = "leg" },
		{ .name = "r_leg",  .parent = 0,  .pos = {  0.15, 0.2, 0.0 }, .radii = { 0.07, 0.07, 0.07 }, .tag = "leg" },
		{ .name = "chest",  .parent = 0,  .pos = {  0.0, 1.35, 0.0 }, .radii = { 0.17, 0.15, 0.12 }, .tag = "chest" },
		{ .name = "neck",   .parent = 3,  .pos = {  0.0, 1.65, 0.0 }, .radii = { 0.06, 0.06, 0.06 }, .tag = "neck" },
		{ .name = "l_arm",  .parent = 3,  .pos = { -0.35, 1.35, 0.0 }, .radii = { 0.05, 0.05, 0.05 }, .tag = "arm" },
		{ .name = "l_hand", .parent = 5,  .pos = { -0.15, 1.42, 0.0 }, .radii = { 0.04, 0.04, 0.04 }, .tag = "arm" },
		{ .name = "r_arm",  .parent = 3,  .pos = {  0.35, 1.35, 0.0 }, .radii = { 0.05, 0.05, 0.05 }, .tag = "arm" },
		{ .name = "r_hand", .parent = 7,  .pos = {  0.15, 1.42, 0.0 }, .radii = { 0.04, 0.04, 0.04 }, .tag = "arm" },
	};
	PolyMesh mh = mesh::build_skin_tree(multi_hub, { .subdivs = 3, .limb_segments = 8 })!!;
	defer mh.free();
	MeshInvariants mh_inv = mesh::check_invariants(&mh);
	test::eq(mh_inv.ok, true);
	test::eq(mh_inv.watertight, true);
	test::eq(mh_inv.consistent_winding, true);
	test::eq(mh_inv.genus, 0);
	foreach (f : mh.faces) test::eq(f.count, 4);
	assert_x_symmetric(&mh);
}

fn void test_skin_tree_errors_and_no_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	// Empty nodes.
	SkinNode[] empty = {};
	test::@error(mesh::build_skin_tree(empty, allocator: &tracker), mesh::INVALID_SKIN_TREE);

	// Invalid parent indices.
	SkinNode[] bad_parent_neg = {
		{ .parent = -2, .pos = { 0, 0, 0 }, .radii = { 0.1, 0.1, 0.1 } },
	};
	test::@error(mesh::build_skin_tree(bad_parent_neg, allocator: &tracker), mesh::INVALID_SKIN_TREE);

	SkinNode[] bad_parent_oob = {
		{ .parent = 1, .pos = { 0, 0, 0 }, .radii = { 0.1, 0.1, 0.1 } },
	};
	test::@error(mesh::build_skin_tree(bad_parent_oob, allocator: &tracker), mesh::INVALID_SKIN_TREE);

	SkinNode[] self_parent = {
		{ .parent = 0, .pos = { 0, 0, 0 }, .radii = { 0.1, 0.1, 0.1 } },
	};
	test::@error(mesh::build_skin_tree(self_parent, allocator: &tracker), mesh::INVALID_SKIN_TREE);

	// Cycles (2-node and 3-node).
	SkinNode[] cycle2 = {
		{ .parent = 1, .pos = { 0, 0, 0 }, .radii = { 0.1, 0.1, 0.1 } },
		{ .parent = 0, .pos = { 0, 1, 0 }, .radii = { 0.1, 0.1, 0.1 } },
	};
	test::@error(mesh::build_skin_tree(cycle2, allocator: &tracker), mesh::INVALID_SKIN_TREE);

	SkinNode[] cycle3 = {
		{ .parent = 2, .pos = { 0, 0, 0 }, .radii = { 0.1, 0.1, 0.1 } },
		{ .parent = 0, .pos = { 0, 1, 0 }, .radii = { 0.1, 0.1, 0.1 } },
		{ .parent = 1, .pos = { 1, 1, 0 }, .radii = { 0.1, 0.1, 0.1 } },
	};
	test::@error(mesh::build_skin_tree(cycle3, allocator: &tracker), mesh::INVALID_SKIN_TREE);

	// Zero-length bone.
	SkinNode[] zero_bone = {
		{ .parent = -1, .pos = { 0, 0, 0 }, .radii = { 0.1, 0.1, 0.1 } },
		{ .parent = 0,  .pos = { 0, 1e-7, 0 }, .radii = { 0.1, 0.1, 0.1 } },
	};
	test::@error(mesh::build_skin_tree(zero_bone, allocator: &tracker), mesh::INVALID_SKIN_TREE);

	// Negative / zero / NaN radii and non-finite coordinates.
	SkinNode[] neg_radius = {
		{ .parent = -1, .pos = { 0, 0, 0 }, .radii = { 0.1, -0.1, 0.1 } },
	};
	test::@error(mesh::build_skin_tree(neg_radius, allocator: &tracker), mesh::INVALID_SKIN_TREE);

	SkinNode[] zero_radius = {
		{ .parent = -1, .pos = { 0, 0, 0 }, .radii = { 0.1, 0.0, 0.1 } },
	};
	test::@error(mesh::build_skin_tree(zero_radius, allocator: &tracker), mesh::INVALID_SKIN_TREE);

	SkinNode[] nan_pos = {
		{ .parent = -1, .pos = { double::nan, 0, 0 }, .radii = { 0.1, 0.1, 0.1 } },
	};
	test::@error(mesh::build_skin_tree(nan_pos, allocator: &tracker), mesh::INVALID_SKIN_TREE);

	// Invalid options.
	SkinNode[] ok_nodes = {
		{ .parent = -1, .pos = { 0, 0, 0 }, .radii = { 0.1, 0.1, 0.1 }, .tag = "root" },
		{ .parent = 0,  .pos = { 0, 0.5, 0 }, .radii = { 0.1, 0.1, 0.1 }, .tag = "mid" },
		{ .parent = 1,  .pos = { -0.3, 0.8, 0 }, .radii = { 0.06, 0.06, 0.06 }, .tag = "l" },
		{ .parent = 1,  .pos = {  0.3, 0.8, 0 }, .radii = { 0.06, 0.06, 0.06 }, .tag = "r" },
	};

	test::@error(mesh::build_skin_tree(ok_nodes, { .subdivs = -1 }, &tracker), mesh::INVALID_SKIN_TREE);
	test::@error(mesh::build_skin_tree(ok_nodes, { .subdivs = 4 }, &tracker), mesh::INVALID_SKIN_TREE);
	test::@error(mesh::build_skin_tree(ok_nodes, { .limb_segments = -1 }, &tracker), mesh::INVALID_SKIN_TREE);
	test::@error(mesh::build_skin_tree(ok_nodes, { .limb_segments = 9 }, &tracker), mesh::INVALID_SKIN_TREE);
	test::@error(mesh::build_skin_tree(ok_nodes, { .uv_weight = -1.0f }, &tracker), mesh::INVALID_SKIN_TREE);
	test::@error(mesh::build_skin_tree(ok_nodes, { .uv_weight = 0.05f }, &tracker), mesh::INVALID_SKIN_TREE);
	test::@error(mesh::build_skin_tree(ok_nodes, { .uv_weight = 9.0f }, &tracker), mesh::INVALID_SKIN_TREE);
	test::@error(mesh::build_skin_tree(ok_nodes, { .uv_weight = float::nan }, &tracker), mesh::INVALID_SKIN_TREE);

	// Overlapping collinear branches on the same hub.
	SkinNode[] overlap = {
		{ .parent = -1, .pos = { 0, 0, 0 }, .radii = { 0.1, 0.1, 0.1 } },
		{ .parent = 0,  .pos = { 0, 0.5, 0 }, .radii = { 0.1, 0.1, 0.1 } },
		{ .parent = 1,  .pos = { 0, 1.0, 0 }, .radii = { 0.06, 0.06, 0.06 } },
		{ .parent = 1,  .pos = { 0, 1.5, 0 }, .radii = { 0.06, 0.06, 0.06 } },
	};
	test::@error(mesh::build_skin_tree(overlap, allocator: &tracker), mesh::INVALID_SKIN_TREE);

	// Happy paths across subdiv levels 0, 1, 2 leak zero bytes.
	PolyMesh m0 = mesh::build_skin_tree(ok_nodes, { .subdivs = 0, .limb_segments = 2 }, &tracker)!!;
	m0.free();

	PolyMesh m1 = mesh::build_skin_tree(ok_nodes, { .subdivs = 1, .limb_segments = 2 }, &tracker)!!;
	m1.free();

	PolyMesh m2 = mesh::build_skin_tree(ok_nodes, { .subdivs = 2, .limb_segments = 3 }, &tracker)!!;
	m2.free();

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}
