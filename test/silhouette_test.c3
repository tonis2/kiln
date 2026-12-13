module kiln_silhouette_helpers;

import std::collections::list;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

fn void assert_mesh_x_symmetric(PolyMesh* m, String label, double tol = 1e-8)
{
	double tol_sq = tol * tol;
	sz n = m.verts.len();
	for (sz i = 0; i < n; i++)
	{
		Vec3d v = m.verts[i];
		Vec3d mv = { -v.x, v.y, v.z };
		bool found = false;
		for (sz j = 0; j < n; j++)
		{
			if ((m.verts[j] - mv).length_sq() <= tol_sq)
			{
				found = true;
				break;
			}
		}
		assert(found, "%s vertex %d (%.6f, %.6f, %.6f) lacks X-symmetric partner", label, i, v.x, v.y, v.z);
	}
}

fn sz find_nearest_vert(PolyMesh* m, Vec3d target)
{
	sz best = 0;
	double best_d2 = double::max;
	foreach (i, v : m.verts)
	{
		Vec3d d = v - target;
		double d2 = d.dot(d);
		if (d2 < best_d2)
		{
			best_d2 = d2;
			best = i;
		}
	}
	return best;
}

// Measure X and Z spans of vertices inside `sel` within a narrow Y band `[y_center - band, y_center + band]`.
fn void slice_xz_bounds(
	PolyMesh* m,
	FaceSelector sel,
	double y_center,
	double band,
	double* out_w_x,
	double* out_w_z,
	double* out_center_z) => @pool()
{
	List {sz} faces = mesh::select_faces(m, sel, tmem);
	bool[] in_sel = alloc::new_array(tmem, bool, m.verts.len());
	foreach (fi : faces)
	{
		foreach (vi : m.face_indices(fi)) in_sel[vi] = true;
	}

	double min_x = double::max;
	double max_x = -double::max;
	double min_z = double::max;
	double max_z = -double::max;
	sz count = 0;

	for (sz vi = 0; vi < m.verts.len(); vi++)
	{
		if (!in_sel[vi]) continue;
		Vec3d p = m.verts[vi];
		if (math::abs(p.y - y_center) > band) continue;
		if (p.x < min_x) min_x = p.x;
		if (p.x > max_x) max_x = p.x;
		if (p.z < min_z) min_z = p.z;
		if (p.z > max_z) max_z = p.z;
		count++;
	}

	test::gt(count, (sz)0);
	*out_w_x = max_x - min_x;
	*out_w_z = max_z - min_z;
	*out_center_z = 0.5 * (min_z + max_z);
}

// Measure average radial distance to the local axis line through `center` over selected vertices in a band.
fn double avg_radial_to_point(PolyMesh* m, FaceSelector sel, Vec3d axis_dir, double s_target, double s_band) => @pool()
{
	List {sz} faces = mesh::select_faces(m, sel, tmem);
	bool[] in_sel = alloc::new_array(tmem, bool, m.verts.len());
	foreach (fi : faces)
	{
		foreach (vi : m.face_indices(fi)) in_sel[vi] = true;
	}

	double s_min = double::max;
	double s_max = -double::max;
	for (sz vi = 0; vi < m.verts.len(); vi++)
	{
		if (!in_sel[vi]) continue;
		double s = m.verts[vi].dot(axis_dir);
		if (s < s_min) s_min = s;
		if (s > s_max) s_max = s;
	}

	Vec3d mean = { 0, 0, 0 };
	sz count = 0;
	for (sz vi = 0; vi < m.verts.len(); vi++)
	{
		if (!in_sel[vi]) continue;
		double t = (m.verts[vi].dot(axis_dir) - s_min) / (s_max - s_min);
		if (math::abs(t - s_target) <= s_band)
		{
			mean += m.verts[vi];
			count++;
		}
	}
	test::gt(count, (sz)0);
	mean /= (double)count;

	double rad_sum = 0.0;
	for (sz vi = 0; vi < m.verts.len(); vi++)
	{
		if (!in_sel[vi]) continue;
		double t = (m.verts[vi].dot(axis_dir) - s_min) / (s_max - s_min);
		if (math::abs(t - s_target) <= s_band)
		{
			Vec3d rel = m.verts[vi] - mean;
			Vec3d perp = rel - axis_dir * rel.dot(axis_dir);
			rad_sum += math::sqrt(perp.dot(perp));
		}
	}
	return rad_sum / (double)count;
}

// Measure full cross-section spans along `u_up` and `u_fwd` on positive-X half of `sel` at normalized station `t`.
fn void measure_limb_spans_at_t(
	PolyMesh* m,
	FaceSelector sel,
	Vec3d d_limb,
	Vec3d u_up,
	Vec3d u_fwd,
	double t,
	double* out_span_up,
	double* out_span_fwd) => @pool()
{
	List {sz} faces = mesh::select_faces(m, sel, tmem);
	List {sz} pos_faces;
	pos_faces.tinit(faces.len() / 2 + 4);
	double s_min = double::max;
	double s_max = -double::max;

	foreach (fi : faces)
	{
		if (mesh::face_centroid(m, fi).x <= 0.0) continue;
		pos_faces.push(fi);
		foreach (vi : m.face_indices(fi))
		{
			double s = m.verts[vi].dot(d_limb);
			if (s < s_min) s_min = s;
			if (s > s_max) s_max = s;
		}
	}
	test::gt(pos_faces.len(), (sz)0);
	double span = s_max - s_min;
	double s_target = s_min + t * span;

	double min_u = double::max;
	double max_u = -double::max;
	double min_f = double::max;
	double max_f = -double::max;
	sz hits = 0;

	foreach (fi : pos_faces)
	{
		uint[] loop = m.face_indices(fi);
		for (sz i = 0; i < loop.len; i++)
		{
			Vec3d va = m.verts[loop[i]];
			Vec3d vb = m.verts[loop[(i + 1) % loop.len]];
			double sa = va.dot(d_limb);
			double sb = vb.dot(d_limb);
			if ((sa <= s_target && sb >= s_target) || (sb <= s_target && sa >= s_target))
			{
				double denom = sb - sa;
				double alpha = math::abs(denom) <= 1e-12 ? 0.5 : math::clamp((s_target - sa) / denom, 0.0, 1.0);
				Vec3d vh = va + (vb - va) * alpha;
				double pu = vh.dot(u_up);
				double pf = vh.dot(u_fwd);
				if (pu < min_u) min_u = pu;
				if (pu > max_u) max_u = pu;
				if (pf < min_f) min_f = pf;
				if (pf > max_f) max_f = pf;
				hits++;
			}
		}
	}
	test::gt(hits, (sz)2);
	*out_span_up = max_u - min_u;
	*out_span_fwd = max_f - min_f;
}

module kiln_silhouette_test @test;

import std::collections::list;
import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;
import kiln_silhouette_helpers;

fn void test_region_queries_aabb_centroid_and_normal()
{
	PolyMesh box = mesh::prim_box(2.0, 4.0, 6.0)!!;
	defer box.free();

	Aabb3d top_box = mesh::region_aabb(&box, { .kind = TOP });
	test::eq(top_box.valid, true);
	test::eq_approx(top_box.min.x, -1.0, delta: 1e-12);
	test::eq_approx(top_box.max.x,  1.0, delta: 1e-12);
	test::eq_approx(top_box.min.y,  2.0, delta: 1e-12);
	test::eq_approx(top_box.max.y,  2.0, delta: 1e-12);
	test::eq_approx(top_box.min.z, -3.0, delta: 1e-12);
	test::eq_approx(top_box.max.z,  3.0, delta: 1e-12);

	Vec3d top_cen = mesh::region_surface_centroid(&box, { .kind = TOP })!!;
	test::eq_approx(top_cen.x, 0.0, delta: 1e-12);
	test::eq_approx(top_cen.y, 2.0, delta: 1e-12);
	test::eq_approx(top_cen.z, 0.0, delta: 1e-12);

	Vec3d top_norm = mesh::region_surface_normal(&box, { .kind = TOP })!!;
	test::eq_approx(top_norm.x, 0.0, delta: 1e-12);
	test::eq_approx(top_norm.y, 1.0, delta: 1e-12);
	test::eq_approx(top_norm.z, 0.0, delta: 1e-12);

	// Area-weighted normal & centroid across two unequal tagged faces (area 1 at +Y, area 3 at +Z).
	PolyMesh multi;
	multi.init(mem);
	defer multi.free();
	multi.add_vert({ 0.0, 0.0, 0.0 }); // 0
	multi.add_vert({ 1.0, 0.0, 0.0 }); // 1
	multi.add_vert({ 1.0, 0.0, 1.0 }); // 2
	multi.add_vert({ 0.0, 0.0, 1.0 }); // 3
	multi.add_vert({ 0.0, 3.0, 0.0 }); // 4
	multi.add_vert({ 1.0, 3.0, 0.0 }); // 5
	multi.add_face({ 0, 3, 2, 1 }, region_id: multi.intern_region("weighted")); // +Y, area 1.0, c=(0.5, 0, 0.5)
	multi.add_face({ 0, 1, 5, 4 }, region_id: multi.intern_region("weighted")); // +Z, area 3.0, c=(0.5, 1.5, 0)

	FaceSelector w_sel = mesh::make_tag_selector("weighted")!!;
	Vec3d wc = mesh::region_surface_centroid(&multi, w_sel)!!;
	test::eq_approx(wc.x, 0.5, delta: 1e-12);
	test::eq_approx(wc.y, (1.0 * 0.0 + 3.0 * 1.5) / 4.0, delta: 1e-12);
	test::eq_approx(wc.z, (1.0 * 0.5 + 3.0 * 0.0) / 4.0, delta: 1e-12);

	Vec3d wn = mesh::region_surface_normal(&multi, w_sel)!!;
	Vec3d expected_n = kmath::vec3d_safe_norm({ 0.0, 1.0, 3.0 });
	test::eq_approx(wn.x, expected_n.x, delta: 1e-12);
	test::eq_approx(wn.y, expected_n.y, delta: 1e-12);
	test::eq_approx(wn.z, expected_n.z, delta: 1e-12);

	// Degenerate zero-area face falls back to arithmetic mean of face centroids.
	PolyMesh degen;
	degen.init(mem);
	defer degen.free();
	degen.add_vert({ 0.0, 0.0, 0.0 });
	degen.add_vert({ 2.0, 0.0, 0.0 });
	degen.add_vert({ 1.0, 0.0, 0.0 });
	degen.add_face({ 0, 1, 2 });
	Vec3d dc = mesh::region_surface_centroid(&degen, { .kind = ALL })!!;
	test::eq_approx(dc.x, 1.0, delta: 1e-12);

	// Empty selection & cancelling closed normals return INVALID_SELECTOR.
	Aabb3d none_box = mesh::region_aabb(&box, { .kind = BY_MAT, .material = 99 });
	test::eq(none_box.valid, false);
	test::@error(mesh::region_surface_centroid(&box, { .kind = BY_MAT, .material = 99 }), mesh::INVALID_SELECTOR);
	test::@error(mesh::region_surface_normal(&box, { .kind = BY_MAT, .material = 99 }), mesh::INVALID_SELECTOR);
	test::@error(mesh::region_surface_normal(&box, { .kind = ALL }), mesh::INVALID_SELECTOR);
}

fn void test_op_silhouette_scale_target_monotonic_and_symmetry()
{
	// 1. TARGET mode on a multi-ring cylinder: exact waist 0.16m at t=0.40, hip 0.28m at t=0.15, lumbar shift2, zero overshoot.
	PolyMesh cyl = mesh::prim_cyl(0.20, 1.0, 24)!!; // diameter = 0.40m, y in [-0.5, 0.5]
	defer cyl.free();
	cyl.set_material(4);
	cyl.collider = CAPSULE;
	cyl.extras.set("part", `"torso"`);
	mesh::op_uv_project(&cyl, CYLINDRICAL)!!;
	mesh::op_set_faces_tag(&cyl, { .kind = ALL }, "torso");

	// Pass curve out of order to verify internal sorting by `t` (`subdivs = 2` puts rings at t=0, 0.25, 0.50, 0.75, 1.0).
	SilhouettePoint[4] target_curve = {
		{ .t = 1.00, .w1 = 0.30, .w2 = 0.22, .shift2 = 0.01 },
		{ .t = 0.50, .w1 = 0.16, .w2 = 0.12, .shift2 = -0.025 },
		{ .t = 0.00, .w1 = 0.28, .w2 = 0.20, .shift2 = 0.0 },
		{ .t = 0.25, .w1 = 0.28, .w2 = 0.22, .shift2 = 0.005 },
	};

	PolyMesh shaped = mesh::op_silhouette(
		&cyl,
		target_curve[..],
		axis: Y,
		mode: TARGET,
		subdivs: 2)!!;
	defer shaped.free();

	MeshInvariants inv = mesh::check_invariants(&shaped);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.genus, 0);
	test::eq(shaped.faces[0].material, (MatId)4);
	test::eq(shaped.collider, ColliderMode.CAPSULE);
	test::ne(shaped.find_region("torso"), (RegionId)0);
	test::eq(shaped.uvs.len(), shaped.face_verts.len());
	kiln_silhouette_helpers::assert_mesh_x_symmetric(&shaped, "silhouette_target_cyl", 1e-10);

	// Check exact widths at t=0.25 (y=-0.25, hip 0.28m) and t=0.50 (y=0.0, waist 0.16m + shift2=-0.025).
	double hip_wx;
	double hip_wz;
	double hip_cz;
	kiln_silhouette_helpers::slice_xz_bounds(&shaped, { .kind = ALL }, -0.25, 0.01, &hip_wx, &hip_wz, &hip_cz);
	test::eq_approx(hip_wx, 0.28, delta: 1e-3);
	test::eq_approx(hip_wz, 0.22, delta: 1e-3);
	test::eq_approx(hip_cz, 0.005, delta: 1e-3);

	double waist_wx;
	double waist_wz;
	double waist_cz;
	kiln_silhouette_helpers::slice_xz_bounds(&shaped, { .kind = ALL }, 0.0, 0.01, &waist_wx, &waist_wz, &waist_cz);
	test::eq_approx(waist_wx, 0.16, delta: 1e-3);
	test::eq_approx(waist_wz, 0.12, delta: 1e-3);
	test::eq_approx(waist_cz, -0.025, delta: 1e-3);

	// Monotonic Fritsch-Carlson guarantee: across every ring of a finely subdivided mesh (subdivs=3),
	// no intermediate ring overshoots narrower than the waist minimum `0.16m`.
	PolyMesh shaped_fine = mesh::op_silhouette(
		&cyl,
		target_curve[..],
		axis: Y,
		mode: TARGET,
		subdivs: 3)!!;
	defer shaped_fine.free();
	for (int ri = 0; ri <= 8; ri++)
	{
		double ry = -0.5 + (double)ri * 0.125;
		double rwx;
		double rwz;
		double rcz;
		kiln_silhouette_helpers::slice_xz_bounds(&shaped_fine, { .kind = ALL }, ry, 0.005, &rwx, &rwz, &rcz);
		test::ge(rwx, 0.16 - 1e-6);
		test::ge(rwz, 0.12 - 1e-6);
	}

	// 2. SCALE mode + tagged region + feathering on humanoid torso.
	HumanoidBaseParams hp = mesh::default_humanoid_base_params();
	hp.subdivs = 1;
	PolyMesh body = mesh::build_humanoid_base(hp)!!;
	defer body.free();

	FaceSelector torso_sel = mesh::make_tag_selector("pelvis|abdomen|chest")!!;
	SilhouettePoint[4] hero_curve = {
		{ .t = 0.00, .w1 = 0.90, .w2 = 0.95 },
		{ .t = 0.40, .w1 = 0.72, .w2 = 0.80, .shift2 = -0.015 },
		{ .t = 0.78, .w1 = 1.24, .w2 = 1.15, .shift2 = 0.018 },
		{ .t = 1.00, .w1 = 1.00, .w2 = 1.00 },
	};
	PolyMesh hero = mesh::op_silhouette(&body, hero_curve[..], axis: Y, mode: SCALE, faces: torso_sel, feather: 0.04)!!;
	defer hero.free();

	MeshInvariants inv_h = mesh::check_invariants(&hero);
	test::eq(inv_h.ok, true);
	test::eq(inv_h.watertight, true);
	test::eq(inv_h.consistent_winding, true);
	kiln_silhouette_helpers::assert_mesh_x_symmetric(&hero, "silhouette_humanoid_hero", 1e-8);

	// Feet/head far outside feather remain untouched, while waist narrows and chest widens.
	Aabb3d foot_before = mesh::region_aabb(&body, mesh::make_tag_selector("foot")!!);
	Aabb3d foot_after = mesh::region_aabb(&hero, mesh::make_tag_selector("foot")!!);
	test::eq_approx(foot_after.size().x, foot_before.size().x, delta: 1e-12);

	Aabb3d tbox = mesh::region_aabb(&body, torso_sel);
	double y_waist = tbox.min.y + 0.40 * tbox.size().y;
	double y_chest = tbox.min.y + 0.78 * tbox.size().y;
	double bw_x;
	double bw_z;
	double bw_cz;
	double aw_x;
	double aw_z;
	double aw_cz;
	kiln_silhouette_helpers::slice_xz_bounds(&body, torso_sel, y_waist, 0.035, &bw_x, &bw_z, &bw_cz);
	kiln_silhouette_helpers::slice_xz_bounds(&hero, torso_sel, y_waist, 0.035, &aw_x, &aw_z, &aw_cz);
	test::lt(aw_x, bw_x * 0.78);

	double bc_x;
	double bc_z;
	double bc_cz;
	double ac_x;
	double ac_z;
	double ac_cz;
	kiln_silhouette_helpers::slice_xz_bounds(&body, torso_sel, y_chest, 0.035, &bc_x, &bc_z, &bc_cz);
	kiln_silhouette_helpers::slice_xz_bounds(&hero, torso_sel, y_chest, 0.035, &ac_x, &ac_z, &ac_cz);
	test::gt(ac_x, bc_x * 1.18);

	// 3. Axis X and Axis Z modes.
	PolyMesh rod_x = mesh::prim_cyl(0.10, 1.0, 16, X)!!;
	defer rod_x.free();
	SilhouettePoint[2] scale_x = { { .t = 0.0, .w1 = 2.0, .w2 = 1.0 }, { .t = 1.0, .w1 = 0.5, .w2 = 1.0 } };
	PolyMesh rod_x_out = mesh::op_silhouette(&rod_x, scale_x[..], axis: X, mode: SCALE)!!;
	defer rod_x_out.free();
	test::eq(mesh::check_invariants(&rod_x_out).ok, true);
	test::eq_approx(rod_x_out.aabb().size().y, 0.40, delta: 1e-6);

	// 4. Validation errors.
	test::@error(mesh::op_silhouette(&cyl, target_curve[:1]), mesh::INVALID_SILHOUETTE_ARGS);
	SilhouettePoint[2] dup_t = { { .t = 0.5, .w1 = 1.0, .w2 = 1.0 }, { .t = 0.5, .w1 = 1.2, .w2 = 1.2 } };
	test::@error(mesh::op_silhouette(&cyl, dup_t[..]), mesh::INVALID_SILHOUETTE_ARGS);
	SilhouettePoint[2] bad_t = { { .t = -0.1, .w1 = 1.0, .w2 = 1.0 }, { .t = 1.0, .w1 = 1.0, .w2 = 1.0 } };
	test::@error(mesh::op_silhouette(&cyl, bad_t[..]), mesh::INVALID_SILHOUETTE_ARGS);
	SilhouettePoint[2] bad_w = { { .t = 0.0, .w1 = 0.01, .w2 = 1.0 }, { .t = 1.0, .w1 = 1.0, .w2 = 1.0 } };
	test::@error(mesh::op_silhouette(&cyl, bad_w[..], mode: SCALE), mesh::INVALID_SILHOUETTE_ARGS);
	test::@error(mesh::op_silhouette(&cyl, target_curve[..], feather: 0.6), mesh::INVALID_SILHOUETTE_ARGS);
	test::@error(mesh::op_silhouette(&cyl, target_curve[..], subdivs: 4), mesh::INVALID_SILHOUETTE_ARGS);
	test::@error(mesh::op_silhouette(&cyl, target_curve[..], faces: mesh::make_tag_selector("missing")!!), mesh::INVALID_SILHOUETTE_ARGS);
}

fn void test_op_limb_profile_bilateral_arms_and_legs()
{
	// Test both T-pose and A-pose humanoid arms + legs.
	HumanoidPose[2] poses = { TPOSE, APOSE };
	foreach (pose : poses)
	{
		HumanoidBaseParams hp = mesh::default_humanoid_base_params();
		hp.pose = pose;
		hp.subdivs = 1;
		PolyMesh body = mesh::build_humanoid_base(hp)!!;
		defer body.free();

		FaceSelector arm_sel = mesh::make_tag_selector("upper_arm|forearm")!!;
		LimbProfilePoint[5] arm_curve = {
			{ .t = 0.00, .r_up = 1.00, .r_fwd = 1.00 },
			{ .t = 0.16, .r_up = 1.38, .r_fwd = 1.30 }, // deltoid bulge
			{ .t = 0.50, .r_up = 0.72, .r_fwd = 0.74 }, // elbow pinch
			{ .t = 0.74, .r_up = 1.24, .r_fwd = 1.18 }, // forearm swell
			{ .t = 1.00, .r_up = 0.85, .r_fwd = 0.88 }, // wrist taper
		};

		PolyMesh sculpted = mesh::op_limb_profile(&body, arm_curve[..], arm_sel, mirror_x: true, feather: 0.04)!!;
		defer sculpted.free();

		MeshInvariants inv = mesh::check_invariants(&sculpted);
		test::eq(inv.ok, true);
		test::eq(inv.watertight, true);
		test::eq(inv.non_manifold_edges, (sz)0);
		test::eq(inv.consistent_winding, true);
		kiln_silhouette_helpers::assert_mesh_x_symmetric(&sculpted, "limb_profile_arms", 1e-8);

		// Verify right arm (+X) deltoid bulged, elbow pinched, forearm swelled.
		FaceSelector r_arm_box = {
			.kind = BY_BOX,
			.box = { .min = { 0.05, 0.0, -1.0 }, .max = { 2.0, 2.0, 1.0 }, .valid = true },
		};
		// Filter only right arm vertices by combining tagged faces with x > 0 in a quick helper measurement.
		double ang = kmath::deg_to_rad(pose == TPOSE ? 2.0 : 36.0);
		Vec3d arm_dir = { math::cos(ang), -math::sin(ang), 0.0 };

		// Compare right-side radial averages before vs after (using x > 0 sub-bounds).
		List {sz} arm_faces = mesh::select_faces(&body, arm_sel, tmem);
		PolyMesh r_before;
		r_before.init(mem);
		defer r_before.free();
		PolyMesh r_after;
		r_after.init(mem);
		defer r_after.free();
		r_before.verts.push_all(body.verts.array_view());
		r_after.verts.push_all(sculpted.verts.array_view());
		foreach (fi : arm_faces)
		{
			if (mesh::face_centroid(&body, fi).x > 0.0)
			{
				r_before.add_face(body.face_indices(fi));
				r_after.add_face(sculpted.face_indices(fi));
			}
		}
		double delt_b = kiln_silhouette_helpers::avg_radial_to_point(&r_before, { .kind = ALL }, arm_dir, 0.16, 0.08);
		double delt_a = kiln_silhouette_helpers::avg_radial_to_point(&r_after, { .kind = ALL }, arm_dir, 0.16, 0.08);
		double elb_b  = kiln_silhouette_helpers::avg_radial_to_point(&r_before, { .kind = ALL }, arm_dir, 0.50, 0.06);
		double elb_a  = kiln_silhouette_helpers::avg_radial_to_point(&r_after, { .kind = ALL }, arm_dir, 0.50, 0.06);
		double frm_b  = kiln_silhouette_helpers::avg_radial_to_point(&r_before, { .kind = ALL }, arm_dir, 0.74, 0.06);
		double frm_a  = kiln_silhouette_helpers::avg_radial_to_point(&r_after, { .kind = ALL }, arm_dir, 0.74, 0.06);

		test::gt(delt_a, delt_b * 1.18);
		test::lt(elb_a, elb_b * 0.86);
		test::gt(frm_a, frm_b * 1.12);

		// Head stays untouched.
		Aabb3d head_b = mesh::region_aabb(&body, mesh::make_tag_selector("face")!!);
		Aabb3d head_a = mesh::region_aabb(&sculpted, mesh::make_tag_selector("face")!!);
		test::eq_approx(head_a.max.y, head_b.max.y, delta: 1e-12);
		(void)r_arm_box;
	}

	// Legs (`thigh|shin`) with calf bow_fwd < 0 and bilateral X-symmetry.
	{
		HumanoidBaseParams hp = mesh::default_humanoid_base_params();
		hp.subdivs = 1;
		PolyMesh body = mesh::build_humanoid_base(hp)!!;
		defer body.free();

		FaceSelector leg_sel = mesh::make_tag_selector("thigh|shin")!!;
		LimbProfilePoint[4] leg_curve = {
			{ .t = 0.00, .r_up = 1.00, .r_fwd = 1.00, .bow_fwd = 0.0 },
			{ .t = 0.25, .r_up = 1.25, .r_fwd = 1.20, .bow_fwd = 0.010 },
			{ .t = 0.52, .r_up = 0.85, .r_fwd = 0.88, .bow_fwd = 0.0 },
			{ .t = 0.75, .r_up = 1.22, .r_fwd = 1.25, .bow_fwd = -0.018 },
		};
		PolyMesh legs = mesh::op_limb_profile(&body, leg_curve[..], leg_sel, mirror_x: true, feather: 0.04)!!;
		defer legs.free();
		MeshInvariants inv_l = mesh::check_invariants(&legs);
		test::eq(inv_l.ok, true);
		test::eq(inv_l.watertight, true);
		kiln_silhouette_helpers::assert_mesh_x_symmetric(&legs, "limb_profile_legs", 1e-8);

		// Calf region (`t ~ 0.75`, `y ~ 0.28m`) bowed backward (`min.z` moved more negative).
		Aabb3d shin_b = mesh::region_aabb(&body, mesh::make_tag_selector("shin")!!);
		Aabb3d shin_a = mesh::region_aabb(&legs, mesh::make_tag_selector("shin")!!);
		test::lt(shin_a.min.z, shin_b.min.z - 0.008);
	}

	// Validation errors.
	PolyMesh cyl = mesh::prim_cyl(0.1, 1.0, 12)!!;
	defer cyl.free();
	LimbProfilePoint[2] bad_r = { { .t = 0.0, .r_up = 0.01, .r_fwd = 1.0 }, { .t = 1.0, .r_up = 1.0, .r_fwd = 1.0 } };
	test::@error(mesh::op_limb_profile(&cyl, bad_r[..], { .kind = ALL }), mesh::INVALID_SILHOUETTE_ARGS);
	test::@error(mesh::op_limb_profile(&cyl, bad_r[:1], { .kind = ALL }), mesh::INVALID_SILHOUETTE_ARGS);
}

fn void test_op_limb_profile_target_mode()
{
	// 1. Horizontal T-pose arms targeted to exact diameters in meters.
	HumanoidBaseParams hp = mesh::default_humanoid_base_params();
	hp.pose = TPOSE;
	hp.subdivs = 1;
	PolyMesh body = mesh::build_humanoid_base(hp)!!;
	defer body.free();

	FaceSelector arm_sel = mesh::make_tag_selector("upper_arm|forearm")!!;
	LimbProfilePoint[4] arm_target = {
		{ .t = 0.00, .r_up = 0.130, .r_fwd = 0.120 },
		{ .t = 0.25, .r_up = 0.115, .r_fwd = 0.105 },
		{ .t = 0.50, .r_up = 0.076, .r_fwd = 0.082 },
		{ .t = 0.85, .r_up = 0.064, .r_fwd = 0.068 },
	};
	PolyMesh arms_t = mesh::op_limb_profile(&body, arm_target[..], arm_sel, mirror_x: true, feather: 0.04, mode: TARGET)!!;
	defer arms_t.free();

	MeshInvariants inv_a = mesh::check_invariants(&arms_t);
	test::eq(inv_a.ok, true);
	test::eq(inv_a.watertight, true);
	test::eq(inv_a.non_manifold_edges, (sz)0);
	test::eq(inv_a.consistent_winding, true);
	kiln_silhouette_helpers::assert_mesh_x_symmetric(&arms_t, "limb_target_arms", 1e-8);

	double ang = kmath::deg_to_rad(2.0);
	Vec3d arm_d = { math::cos(ang), -math::sin(ang), 0.0 };
	Vec3d arm_fwd = { 0.0, 0.0, 1.0 };
	Vec3d arm_up = kmath::vec3d_safe_norm(arm_fwd.cross(arm_d));

	double arm_su;
	double arm_sf;
	kiln_silhouette_helpers::measure_limb_spans_at_t(&arms_t, arm_sel, arm_d, arm_up, arm_fwd, 0.25, &arm_su, &arm_sf);
	test::eq_approx(arm_su, 0.115, delta: 0.004);
	test::eq_approx(arm_sf, 0.105, delta: 0.004);

	kiln_silhouette_helpers::measure_limb_spans_at_t(&arms_t, arm_sel, arm_d, arm_up, arm_fwd, 0.50, &arm_su, &arm_sf);
	test::eq_approx(arm_su, 0.076, delta: 0.004);
	test::eq_approx(arm_sf, 0.082, delta: 0.004);

	// 2. Vertical legs (`thigh|shin`) targeted to exact diameters in meters.
	FaceSelector leg_sel = mesh::make_tag_selector("thigh|shin")!!;
	LimbProfilePoint[4] leg_target = {
		{ .t = 0.00, .r_up = 0.165, .r_fwd = 0.175 },
		{ .t = 0.25, .r_up = 0.152, .r_fwd = 0.162 },
		{ .t = 0.52, .r_up = 0.100, .r_fwd = 0.108 },
		{ .t = 0.78, .r_up = 0.112, .r_fwd = 0.120 },
	};
	PolyMesh legs_t = mesh::op_limb_profile(&body, leg_target[..], leg_sel, mirror_x: true, feather: 0.04, mode: TARGET)!!;
	defer legs_t.free();

	MeshInvariants inv_l = mesh::check_invariants(&legs_t);
	test::eq(inv_l.ok, true);
	test::eq(inv_l.watertight, true);
	test::eq(inv_l.non_manifold_edges, (sz)0);
	kiln_silhouette_helpers::assert_mesh_x_symmetric(&legs_t, "limb_target_legs", 1e-8);

	Vec3d leg_d = { 0.0, -1.0, 0.0 };
	Vec3d leg_up = { 1.0, 0.0, 0.0 };
	Vec3d leg_fwd = { 0.0, 0.0, 1.0 };

	double leg_su;
	double leg_sf;
	kiln_silhouette_helpers::measure_limb_spans_at_t(&legs_t, leg_sel, leg_d, leg_up, leg_fwd, 0.25, &leg_su, &leg_sf);
	test::eq_approx(leg_su, 0.152, delta: 0.004);
	test::eq_approx(leg_sf, 0.162, delta: 0.004);

	kiln_silhouette_helpers::measure_limb_spans_at_t(&legs_t, leg_sel, leg_d, leg_up, leg_fwd, 0.52, &leg_su, &leg_sf);
	test::eq_approx(leg_su, 0.100, delta: 0.004);
	test::eq_approx(leg_sf, 0.108, delta: 0.004);

	// 3. Domed tips (sphere/capsule poles) do not divide by zero in TARGET mode.
	PolyMesh dome = mesh::prim_sphere(0.12, 24, 16)!!;
	defer dome.free();
	LimbProfilePoint[3] dome_target = {
		{ .t = 0.0, .r_up = 0.16, .r_fwd = 0.16 },
		{ .t = 0.5, .r_up = 0.18, .r_fwd = 0.14 },
		{ .t = 1.0, .r_up = 0.12, .r_fwd = 0.12 },
	};
	PolyMesh dome_out = mesh::op_limb_profile(&dome, dome_target[..], { .kind = ALL }, mode: TARGET)!!;
	defer dome_out.free();
	MeshInvariants inv_d = mesh::check_invariants(&dome_out);
	test::eq(inv_d.ok, true);
	test::eq(inv_d.watertight, true);
	test::eq(inv_d.nan_verts, (sz)0);

	// 4. TARGET validation threshold (> 0.004) vs SCALE (> 0.02).
	LimbProfilePoint[2] thin_ok = { { .t = 0.0, .r_up = 0.01, .r_fwd = 0.01 }, { .t = 1.0, .r_up = 0.02, .r_fwd = 0.02 } };
	PolyMesh thin_out = mesh::op_limb_profile(&dome, thin_ok[..], { .kind = ALL }, mode: TARGET)!!;
	defer thin_out.free();
	test::eq(mesh::check_invariants(&thin_out).ok, true);

	LimbProfilePoint[2] too_thin = { { .t = 0.0, .r_up = 0.004, .r_fwd = 0.10 }, { .t = 1.0, .r_up = 0.10, .r_fwd = 0.10 } };
	test::@error(mesh::op_limb_profile(&dome, too_thin[..], { .kind = ALL }, mode: TARGET), mesh::INVALID_SILHOUETTE_ARGS);
}

fn void test_op_ffd_cheek_puff_chin_taper_and_sculpt_grab_centerline()
{
	// 1. 3x5x3 FFD cage with mirror_x = true puffing cheeks (+X/+Z) and tapering chin downward (-Y).
	HeadBaseParams hp = mesh::default_head_base_params();
	hp.subdivs = 1;
	hp.include_eyes = false;
	PolyMesh head = mesh::build_head_base(hp)!!;
	defer head.free();

	FaceSelector face_sel = mesh::make_tag_selector("face|lips|nose|brows|eyelids")!!;
	FfdEdit[3] edits = {
		// Puff right cheek (ix=2, iy=2, iz=1 & iz=2) -> mirrored automatically onto left cheek (ix=0).
		{ .ix = 2, .iy = 2, .iz = 1, .delta = { 0.040, 0.0, 0.015 } },
		{ .ix = 2, .iy = 2, .iz = 2, .delta = { 0.045, 0.0, 0.030 } },
		// Centerline chin edit (ix=1, iy=0, iz=2): delta.x must be zeroed for exact X-symmetry.
		{ .ix = 1, .iy = 0, .iz = 2, .delta = { 0.050, -0.025, 0.020 } },
	};

	PolyMesh ffd = mesh::op_ffd(&head, 3, 5, 3, edits[..], faces: face_sel, mirror_x: true, feather: 0.04)!!;
	defer ffd.free();

	MeshInvariants inv = mesh::check_invariants(&ffd);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.genus, 0);
	kiln_silhouette_helpers::assert_mesh_x_symmetric(&ffd, "ffd_head", 1e-8);

	// Verify both cheeks puffed outward & forward, chin dropped, and back of scalp stayed untouched.
	Aabb3d face_b = mesh::region_aabb(&head, face_sel);
	Aabb3d face_a = mesh::region_aabb(&ffd, face_sel);
	test::gt(face_a.max.x, face_b.max.x + 0.008);
	test::lt(face_a.min.x, face_b.min.x - 0.008);
	test::lt(face_a.min.y, face_b.min.y - 0.005);

	sz r_cheek_vi = kiln_silhouette_helpers::find_nearest_vert(&head, { 0.045, -0.02, 0.08 });
	sz l_cheek_vi = kiln_silhouette_helpers::find_nearest_vert(&head, { -0.045, -0.02, 0.08 });
	test::gt(ffd.verts[r_cheek_vi].x - head.verts[r_cheek_vi].x, 0.005);
	test::lt(ffd.verts[l_cheek_vi].x - head.verts[l_cheek_vi].x, -0.005);
	test::gt(ffd.verts[r_cheek_vi].z - head.verts[r_cheek_vi].z, 0.003);

	sz scalp_back_vi = kiln_silhouette_helpers::find_nearest_vert(&head, { 0.0, 0.05, -0.10 });
	test::eq_approx(ffd.verts[scalp_back_vi].z, head.verts[scalp_back_vi].z, delta: 1e-12);

	// 2. Verify op_sculpt_grab centerline (at.x == 0, mirror_x = true) does NOT double-count and keeps X-symmetry.
	PolyMesh sphere = mesh::prim_sphere(0.5, 32, 20)!!;
	defer sphere.free();
	Vec3d grab_at = { 0.0, 0.0, 0.5 };
	Vec3d grab_delta = { 0.03, 0.04, 0.08 };
	PolyMesh grabbed = mesh::op_sculpt_grab(&sphere, grab_at, grab_delta, radius: 0.25, mirror_x: true)!!;
	defer grabbed.free();

	MeshInvariants inv_g = mesh::check_invariants(&grabbed);
	test::eq(inv_g.ok, true);
	sz center_vi = kiln_silhouette_helpers::find_nearest_vert(&sphere, grab_at);
	Vec3d move_c = grabbed.verts[center_vi] - sphere.verts[center_vi];
	test::eq_approx(grabbed.verts[center_vi].x, 0.0, delta: 1e-12);
	test::eq_approx(move_c.y, 0.04, delta: 1e-6);
	test::eq_approx(move_c.z, 0.08, delta: 1e-6);
	kiln_silhouette_helpers::assert_mesh_x_symmetric(&grabbed, "sculpt_grab_at_x0", 1e-10);

	// FFD validation errors.
	test::@error(mesh::op_ffd(&head, 1, 3, 3, edits[..]), mesh::INVALID_SILHOUETTE_ARGS);
	test::@error(mesh::op_ffd(&head, 8, 3, 3, edits[..]), mesh::INVALID_SILHOUETTE_ARGS);
	FfdEdit[1] bad_idx = { { .ix = 3, .iy = 0, .iz = 0, .delta = { 0, 0, 0 } } };
	test::@error(mesh::op_ffd(&head, 3, 3, 3, bad_idx[..]), mesh::INVALID_SILHOUETTE_ARGS);
}

fn void test_silhouette_tracking_allocator_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		PolyMesh cyl = mesh::prim_cyl(0.2, 1.0, 16, allocator: &tracker)!!;
		defer cyl.free();
		mesh::op_set_faces_tag(&cyl, { .kind = ALL }, "body");

		Aabb3d box = mesh::region_aabb(&cyl, { .kind = ALL });
		test::eq(box.valid, true);
		Vec3d cen = mesh::region_surface_centroid(&cyl, { .kind = TOP })!!;
		Vec3d nrm = mesh::region_surface_normal(&cyl, { .kind = TOP })!!;
		test::gt(cen.y, 0.49);
		test::gt(nrm.y, 0.99);

		SilhouettePoint[3] sc = {
			{ .t = 0.0, .w1 = 0.30, .w2 = 0.30 },
			{ .t = 0.5, .w1 = 0.16, .w2 = 0.16 },
			{ .t = 1.0, .w1 = 0.30, .w2 = 0.30 },
		};
		PolyMesh s_out = mesh::op_silhouette(&cyl, sc[..], mode: TARGET, subdivs: 1, allocator: &tracker)!!;
		defer s_out.free();

		LimbProfilePoint[2] lc = {
			{ .t = 0.0, .r_up = 1.2, .r_fwd = 1.2 },
			{ .t = 1.0, .r_up = 0.8, .r_fwd = 0.8 },
		};
		PolyMesh l_out = mesh::op_limb_profile(&cyl, lc[..], mesh::make_tag_selector("body")!!, subdivs: 1, allocator: &tracker)!!;
		defer l_out.free();
		LimbProfilePoint[2] ltc = {
			{ .t = 0.0, .r_up = 0.25, .r_fwd = 0.25 },
			{ .t = 1.0, .r_up = 0.18, .r_fwd = 0.18 },
		};
		PolyMesh lt_out = mesh::op_limb_profile(&cyl, ltc[..], mesh::make_tag_selector("body")!!, subdivs: 1, allocator: &tracker, mode: TARGET)!!;
		defer lt_out.free();

		FfdEdit[1] fe = { { .ix = 1, .iy = 1, .iz = 1, .delta = { 0.02, 0.01, 0.03 } } };
		PolyMesh f_out = mesh::op_ffd(&cyl, 3, 3, 3, fe[..], subdivs: 1, allocator: &tracker)!!;
		defer f_out.free();

		// Error paths also free everything cleanly.
		test::@error(mesh::op_silhouette(&cyl, sc[:1], allocator: &tracker), mesh::INVALID_SILHOUETTE_ARGS);
		test::@error(mesh::op_limb_profile(&cyl, lc[:1], { .kind = ALL }, allocator: &tracker), mesh::INVALID_SILHOUETTE_ARGS);
		test::@error(mesh::op_ffd(&cyl, 9, 3, 3, fe[..], allocator: &tracker), mesh::INVALID_SILHOUETTE_ARGS);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
