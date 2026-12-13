module kiln_loop_ops_helpers;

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

fn sz count_faces_by_sides(PolyMesh* m, sz sides)
{
	sz count = 0;
	foreach (f : m.faces)
	{
		if (f.count == sides) count++;
	}
	return count;
}

fn void slice_xz_band(
	PolyMesh* m,
	double y_center,
	double band,
	double* out_wx,
	double* out_wz,
	bool pos_x_only = false)
{
	double min_x = double::max;
	double max_x = -double::max;
	double min_z = double::max;
	double max_z = -double::max;
	sz count = 0;

	foreach (v : m.verts)
	{
		if (pos_x_only && v.x <= 0.0) continue;
		if (math::abs(v.y - y_center) > band) continue;
		if (v.x < min_x) min_x = v.x;
		if (v.x > max_x) max_x = v.x;
		if (v.z < min_z) min_z = v.z;
		if (v.z > max_z) max_z = v.z;
		count++;
	}

	test::gt(count, (sz)0);
	*out_wx = max_x - min_x;
	*out_wz = max_z - min_z;
}

fn void slice_arm_yz_band(
	PolyMesh* m,
	double x_center,
	double band,
	double* out_wy,
	double* out_wz)
{
	double min_y = double::max;
	double max_y = -double::max;
	double min_z = double::max;
	double max_z = -double::max;
	sz count = 0;

	foreach (v : m.verts)
	{
		if (math::abs(v.x - x_center) > band) continue;
		if (v.y < 1.1) continue;
		if (v.y < min_y) min_y = v.y;
		if (v.y > max_y) max_y = v.y;
		if (v.z < min_z) min_z = v.z;
		if (v.z > max_z) max_z = v.z;
		count++;
	}

	test::gt(count, (sz)0);
	*out_wy = max_y - min_y;
	*out_wz = max_z - min_z;
}

module kiln_loop_ops_test @test;

import std::collections::list;
import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;
import kiln_loop_ops_helpers;

fn void test_op_loop_cut_box_and_cyl_counts_slide_and_manifold()
{
	PolyMesh box = mesh::prim_box(1.0, 2.0, 1.0)!!;
	defer box.free();

	int[3] cut_counts = { 1, 3, 5 };
	foreach (c : cut_counts)
	{
		PolyMesh vert_cut = mesh::op_loop_cut(&box, { 0.5, 0.0, 0.5 }, dir: { 0.0, 1.0, 0.0 }, cuts: c)!!;
		defer vert_cut.free();

		MeshInvariants inv = mesh::check_invariants(&vert_cut);
		test::eq(inv.ok, true);
		test::eq(inv.watertight, true);
		test::eq(inv.boundary_edges, (sz)0);
		test::eq(inv.non_manifold_edges, (sz)0);
		test::eq(inv.consistent_winding, true);
		test::eq(inv.genus, 0);
		test::eq_approx(inv.volume, 2.0, delta: 1e-10);
		test::eq(vert_cut.faces.len(), (sz)(4 * c + 6));
		test::eq(kiln_loop_ops_helpers::count_faces_by_sides(&vert_cut, 4), (sz)(4 * c + 6));

		PolyMesh horiz_cut = mesh::op_loop_cut(&box, { 0.0, 1.0, 0.5 }, dir: { 1.0, 0.0, 0.0 }, cuts: c)!!;
		defer horiz_cut.free();

		MeshInvariants inv_h = mesh::check_invariants(&horiz_cut);
		test::eq(inv_h.ok, true);
		test::eq(inv_h.watertight, true);
		test::eq(inv_h.boundary_edges, (sz)0);
		test::eq(inv_h.non_manifold_edges, (sz)0);
		test::eq(inv_h.consistent_winding, true);
		test::eq(horiz_cut.faces.len(), (sz)(4 * c + 6));
	}

	// Verify positive and negative slide shift new vertex loops monotonically along `dir`.
	PolyMesh slide_neg = mesh::op_loop_cut(&box, { 0.5, 0.0, 0.5 }, dir: { 0.0, 1.0, 0.0 }, cuts: 3, slide: -0.4)!!;
	defer slide_neg.free();
	PolyMesh slide_pos = mesh::op_loop_cut(&box, { 0.5, 0.0, 0.5 }, dir: { 0.0, 1.0, 0.0 }, cuts: 3, slide: 0.4)!!;
	defer slide_pos.free();
	test::eq(mesh::check_invariants(&slide_neg).ok, true);
	test::eq(mesh::check_invariants(&slide_pos).ok, true);

	double neg_sum_y = 0.0;
	double pos_sum_y = 0.0;
	for (sz vi = box.verts.len(); vi < slide_neg.verts.len(); vi++) neg_sum_y += slide_neg.verts[vi].y;
	for (sz vi = box.verts.len(); vi < slide_pos.verts.len(); vi++) pos_sum_y += slide_pos.verts[vi].y;
	test::lt(neg_sum_y, -0.5);
	test::gt(pos_sum_y, 0.5);

	// Cylinder vertical loop cuts (closed 24-quad ring + untouched 24-gon caps) and UV/metadata propagation.
	PolyMesh cyl = mesh::prim_cyl(0.2, 1.0, 24)!!;
	defer cyl.free();
	cyl.set_material(3);
	cyl.set_uv_weight(2.5f);
	cyl.collider = CAPSULE;
	cyl.extras.set("part", `"shaft"`);
	mesh::op_uv_project(&cyl, CYLINDRICAL)!!;
	mesh::op_set_faces_tag(&cyl, { .kind = ALL }, "shaft");

	foreach (c : cut_counts)
	{
		PolyMesh cyl_v = mesh::op_loop_cut(&cyl, { 0.2, 0.0, 0.0 }, dir: { 0.0, 1.0, 0.0 }, cuts: c)!!;
		defer cyl_v.free();

		MeshInvariants inv_c = mesh::check_invariants(&cyl_v);
		test::eq(inv_c.ok, true);
		test::eq(inv_c.watertight, true);
		test::eq(inv_c.boundary_edges, (sz)0);
		test::eq(inv_c.non_manifold_edges, (sz)0);
		test::eq(inv_c.consistent_winding, true);
		test::gt(inv_c.volume, 0.0);
		test::eq(cyl_v.faces.len(), (sz)(24 * c + 26));
		test::eq(kiln_loop_ops_helpers::count_faces_by_sides(&cyl_v, 4), (sz)(24 * (c + 1)));
		test::eq(cyl_v.faces[0].material, (MatId)3);
		test::eq_approx(cyl_v.faces[0].uv_weight, 2.5f, delta: 1e-6f);
		test::eq(cyl_v.collider, ColliderMode.CAPSULE);
		test::ne(cyl_v.find_region("shaft"), (RegionId)0);
		test::eq(cyl_v.uvs.len(), cyl_v.face_verts.len());
	}

	// Horizontal cut on 1-ring cylinder terminates on both 24-gon caps: must stay 100% T-junction-free!
	PolyMesh cyl_h_cap = mesh::op_loop_cut(&cyl, { 0.0, 0.5, 0.2 }, dir: { 1.0, 0.0, 0.0 }, cuts: 2)!!;
	defer cyl_h_cap.free();
	MeshInvariants inv_hc = mesh::check_invariants(&cyl_h_cap);
	test::eq(inv_hc.ok, true);
	test::eq(inv_hc.watertight, true);
	test::eq(inv_hc.boundary_edges, (sz)0);
	test::eq(inv_hc.non_manifold_edges, (sz)0);
	test::eq(inv_hc.consistent_winding, true);
	test::eq(cyl_h_cap.uvs.len(), cyl_h_cap.face_verts.len());
}

fn void test_op_loop_cut_smooth_vs_linear_curvature()
{
	// Multi-ring cylinder: circumferential horizontal cut bows outward with smooth=true and stays linear with smooth=false.
	PolyMesh cyl = mesh::prim_cyl(0.2, 1.0, 8)!!;
	defer cyl.free();
	PolyMesh cyl_rings = mesh::op_loop_cut(&cyl, { 0.2, 0.0, 0.0 }, dir: { 0.0, 1.0, 0.0 }, cuts: 3)!!;
	defer cyl_rings.free();

	Vec3d pick = { 0.2 * math::cos(math::PI / 8.0), 0.0, -0.2 * math::sin(math::PI / 8.0) };
	Vec3d edge_dir = { -math::sin(math::PI / 8.0), 0.0, -math::cos(math::PI / 8.0) };

	PolyMesh cyl_lin = mesh::op_loop_cut(&cyl_rings, pick, dir: edge_dir, cuts: 1, smooth: false)!!;
	defer cyl_lin.free();
	PolyMesh cyl_sm = mesh::op_loop_cut(&cyl_rings, pick, dir: edge_dir, cuts: 1, smooth: true)!!;
	defer cyl_sm.free();

	MeshInvariants inv_l = mesh::check_invariants(&cyl_lin);
	MeshInvariants inv_s = mesh::check_invariants(&cyl_sm);
	test::eq(inv_l.ok, true);
	test::eq(inv_s.ok, true);
	test::eq(inv_l.boundary_edges, (sz)0);
	test::eq(inv_s.boundary_edges, (sz)0);

	// Check new vertices on y=0 interior ring: linear chord radius is 0.2*cos(pi/8) ~ 0.1848; smooth bows closer to 0.20.
	double max_r_lin = 0.0;
	double max_r_sm = 0.0;
	for (sz vi = cyl_rings.verts.len(); vi < cyl_lin.verts.len(); vi++)
	{
		Vec3d pl = cyl_lin.verts[vi];
		Vec3d ps = cyl_sm.verts[vi];
		if (math::abs(pl.y) < 1e-6)
		{
			double rl = math::sqrt(pl.x * pl.x + pl.z * pl.z);
			double rs = math::sqrt(ps.x * ps.x + ps.z * ps.z);
			if (rl > max_r_lin) max_r_lin = rl;
			if (rs > max_r_sm) max_r_sm = rs;
		}
	}
	test::eq_approx(max_r_lin, 0.2 * math::cos(math::PI / 8.0), delta: 1e-6);
	test::gt(max_r_sm, max_r_lin + 0.008);

	// Sphere meridian & latitude loop cuts (including non-quad pole triangle termination).
	PolyMesh sph = mesh::prim_sphere(1.0, 16, 12)!!;
	defer sph.free();

	PolyMesh sph_lin = mesh::op_loop_cut(&sph, { 1.0, 0.0, 0.0 }, dir: { 0.0, 1.0, 0.0 }, cuts: 1, smooth: false)!!;
	defer sph_lin.free();
	PolyMesh sph_sm = mesh::op_loop_cut(&sph, { 1.0, 0.0, 0.0 }, dir: { 0.0, 1.0, 0.0 }, cuts: 1, smooth: true)!!;
	defer sph_sm.free();

	test::eq(mesh::check_invariants(&sph_lin).ok, true);
	test::eq(mesh::check_invariants(&sph_sm).ok, true);

	double sph_r_lin = 0.0;
	double sph_r_sm = 0.0;
	sz cnt_sph = 0;
	for (sz vi = sph.verts.len(); vi < sph_sm.verts.len(); vi++)
	{
		Vec3d pl = sph_lin.verts[vi];
		Vec3d ps = sph_sm.verts[vi];
		sph_r_lin += math::sqrt(pl.dot(pl));
		sph_r_sm += math::sqrt(ps.dot(ps));
		cnt_sph++;
	}
	test::gt(cnt_sph, (sz)0);
	sph_r_lin /= (double)cnt_sph;
	sph_r_sm /= (double)cnt_sph;
	test::lt(sph_r_lin, 0.994);
	test::gt(sph_r_sm, sph_r_lin + 0.005);

	// Open meridian loop hitting both north and south triangle fans stays 100% watertight.
	PolyMesh sph_merid = mesh::op_loop_cut(&sph, { 1.0, 0.0, 0.0 }, dir: { 0.0, 0.0, 1.0 }, cuts: 2, smooth: true)!!;
	defer sph_merid.free();
	MeshInvariants inv_sm = mesh::check_invariants(&sph_merid);
	test::eq(inv_sm.ok, true);
	test::eq(inv_sm.watertight, true);
	test::eq(inv_sm.boundary_edges, (sz)0);
	test::eq(inv_sm.non_manifold_edges, (sz)0);
}

fn void test_op_loop_cut_humanoid_torso_forearm_and_shin()
{
	HumanoidBaseParams hp = mesh::default_humanoid_base_params();
	hp.pose = TPOSE;
	hp.subdivs = 1;
	PolyMesh body = mesh::build_humanoid_base(hp)!!;
	defer body.free();
	mesh::op_uv_project(&body, BOX)!!;

	// 1. Torso waist cut at (0, 0.95, 0), dir=(0, 1, 0), cuts=3.
	PolyMesh waist_cut = mesh::op_loop_cut(&body, { 0.0, 0.95, 0.0 }, dir: { 0.0, 1.0, 0.0 }, cuts: 3, mirror_x: true)!!;
	defer waist_cut.free();

	MeshInvariants inv_w = mesh::check_invariants(&waist_cut);
	test::eq(inv_w.ok, true);
	test::eq(inv_w.watertight, true);
	test::eq(inv_w.boundary_edges, (sz)0);
	test::eq(inv_w.non_manifold_edges, (sz)0);
	test::eq(inv_w.consistent_winding, true);
	test::gt(inv_w.volume, 0.0);
	test::gt(waist_cut.faces.len(), body.faces.len() + 20);
	test::eq(waist_cut.uvs.len(), waist_cut.face_verts.len());
	test::ne(waist_cut.find_region("abdomen"), (RegionId)0);
	test::ne(waist_cut.find_region("pelvis"), (RegionId)0);
	kiln_loop_ops_helpers::assert_mesh_x_symmetric(&waist_cut, "loop_cut_waist", 1e-8);

	// 2. Mirrored T-pose forearm cut at (0.45, 1.38, 0), dir=(1, 0, 0), cuts=2, mirror_x=true.
	PolyMesh arm_cut = mesh::op_loop_cut(
		&body,
		{ 0.45, 1.38, 0.0 },
		dir: { 1.0, 0.0, 0.0 },
		cuts: 2,
		mirror_x: true)!!;
	defer arm_cut.free();

	MeshInvariants inv_a = mesh::check_invariants(&arm_cut);
	test::eq(inv_a.ok, true);
	test::eq(inv_a.watertight, true);
	test::eq(inv_a.boundary_edges, (sz)0);
	test::eq(inv_a.non_manifold_edges, (sz)0);
	test::eq(inv_a.consistent_winding, true);
	test::eq(arm_cut.uvs.len(), arm_cut.face_verts.len());
	test::ne(arm_cut.find_region("upper_arm"), (RegionId)0);
	test::ne(arm_cut.find_region("forearm"), (RegionId)0);
	kiln_loop_ops_helpers::assert_mesh_x_symmetric(&arm_cut, "loop_cut_forearm", 1e-8);

	sz arm_new_neg_x = 0;
	sz arm_new_pos_x = 0;
	for (sz vi = body.verts.len(); vi < arm_cut.verts.len(); vi++)
	{
		if (arm_cut.verts[vi].x > 0.25) arm_new_pos_x++;
		if (arm_cut.verts[vi].x < -0.25) arm_new_neg_x++;
	}
	test::gt(arm_new_pos_x, (sz)0);
	test::eq(arm_new_pos_x, arm_new_neg_x);

	// 3. Mirrored shin cut at (0.11, 0.30, 0), dir=(0, 1, 0), cuts=2, mirror_x=true.
	PolyMesh shin_cut = mesh::op_loop_cut(
		&body,
		{ 0.11, 0.30, 0.0 },
		dir: { 0.0, 1.0, 0.0 },
		cuts: 2,
		mirror_x: true,
		faces: mesh::make_tag_selector("shin")!!)!!;
	defer shin_cut.free();

	MeshInvariants inv_s = mesh::check_invariants(&shin_cut);
	test::eq(inv_s.ok, true);
	test::eq(inv_s.watertight, true);
	test::eq(inv_s.boundary_edges, (sz)0);
	test::eq(inv_s.non_manifold_edges, (sz)0);
	test::eq(inv_s.consistent_winding, true);
	test::eq(shin_cut.uvs.len(), shin_cut.face_verts.len());
	test::ne(shin_cut.find_region("shin"), (RegionId)0);
	kiln_loop_ops_helpers::assert_mesh_x_symmetric(&shin_cut, "loop_cut_shin", 1e-8);

	sz shin_new_neg_x = 0;
	sz shin_new_pos_x = 0;
	for (sz vi = body.verts.len(); vi < shin_cut.verts.len(); vi++)
	{
		if (shin_cut.verts[vi].x > 0.02) shin_new_pos_x++;
		if (shin_cut.verts[vi].x < -0.02) shin_new_neg_x++;
	}
	test::gt(shin_new_pos_x, (sz)0);
	test::eq(shin_new_pos_x, shin_new_neg_x);
}

fn void test_op_shape_ring_cylinder_and_humanoid()
{
	// 1. Cylinder slimming at y=0 after loop_cut: ends stay unchanged, center ring shrinks smoothly.
	PolyMesh cyl_raw = mesh::prim_cyl(0.20, 1.0, 24)!!;
	defer cyl_raw.free();
	cyl_raw.set_material(2);
	cyl_raw.collider = CAPSULE;
	cyl_raw.extras.set("role", `"pillar"`);
	mesh::op_uv_project(&cyl_raw, CYLINDRICAL)!!;
	mesh::op_set_faces_tag(&cyl_raw, { .kind = ALL }, "pillar");

	PolyMesh cyl = mesh::op_loop_cut(&cyl_raw, { 0.2, 0.0, 0.0 }, dir: { 0.0, 1.0, 0.0 }, cuts: 5)!!;
	defer cyl.free();

	PolyMesh cyl_slim = mesh::op_shape_ring(
		&cyl,
		{ 0.0, 0.0, 0.0 },
		scale: { 0.75, 0.80 },
		radius: 0.25,
		smooth_iters: 2)!!;
	defer cyl_slim.free();

	MeshInvariants inv_cs = mesh::check_invariants(&cyl_slim);
	test::eq(inv_cs.ok, true);
	test::eq(inv_cs.watertight, true);
	test::eq(inv_cs.boundary_edges, (sz)0);
	test::eq(inv_cs.non_manifold_edges, (sz)0);
	test::eq(cyl_slim.faces[0].material, (MatId)2);
	test::eq(cyl_slim.collider, ColliderMode.CAPSULE);
	test::ne(cyl_slim.find_region("pillar"), (RegionId)0);
	test::eq(cyl_slim.uvs.len(), cyl_slim.face_verts.len());
	kiln_loop_ops_helpers::assert_mesh_x_symmetric(&cyl_slim, "shape_ring_cyl", 1e-10);

	double mid_wx;
	double mid_wz;
	double cap_wx;
	double cap_wz;
	kiln_loop_ops_helpers::slice_xz_band(&cyl_slim, 0.0, 0.02, &mid_wx, &mid_wz);
	kiln_loop_ops_helpers::slice_xz_band(&cyl_slim, 0.5, 0.01, &cap_wx, &cap_wz);
	test::lt(mid_wx, 0.32);
	test::lt(mid_wz, 0.34);
	test::eq_approx(cap_wx, 0.40, delta: 1e-12);
	test::eq_approx(cap_wz, 0.40, delta: 1e-12);

	// 2. Humanoid waist slimming, mirrored calf fattening, and mirrored T-pose forearm thickening.
	HumanoidBaseParams hp = mesh::default_humanoid_base_params();
	hp.pose = TPOSE;
	hp.subdivs = 1;
	PolyMesh body = mesh::build_humanoid_base(hp)!!;
	defer body.free();

	// 2a. Slimming waist at (0, 1.05, 0) (waist cinch), keeping hips/chest far outside radius untouched.
	PolyMesh slim_waist = mesh::op_shape_ring(
		&body,
		{ 0.0, 1.05, 0.0 },
		scale: { 0.82, 0.85 },
		radius: 0.14,
		smooth_iters: 2)!!;
	defer slim_waist.free();

	MeshInvariants inv_sw = mesh::check_invariants(&slim_waist);
	test::eq(inv_sw.ok, true);
	test::eq(inv_sw.watertight, true);
	test::eq(inv_sw.boundary_edges, (sz)0);
	test::eq(inv_sw.non_manifold_edges, (sz)0);
	kiln_loop_ops_helpers::assert_mesh_x_symmetric(&slim_waist, "shape_ring_waist", 1e-8);

	double wb_x;
	double wb_z;
	double wa_x;
	double wa_z;
	kiln_loop_ops_helpers::slice_xz_band(&body, 1.05, 0.03, &wb_x, &wb_z);
	kiln_loop_ops_helpers::slice_xz_band(&slim_waist, 1.05, 0.03, &wa_x, &wa_z);
	test::lt(wa_x, wb_x * 0.88);
	test::lt(wa_z, wb_z * 0.90);

	// Hips (y < 0.83) and upper chest (y > 1.28) far outside radius stay unchanged.
	for (sz vi = 0; vi < body.verts.len(); vi++)
	{
		Vec3d p = body.verts[vi];
		if (p.y < 0.83 || p.y > 1.28)
		{
			Vec3d d = slim_waist.verts[vi] - p;
			test::eq_approx(d.dot(d), 0.0, delta: 1e-24);
		}
	}

	Aabb3d foot_b = mesh::region_aabb(&body, mesh::make_tag_selector("foot")!!);
	Aabb3d foot_a = mesh::region_aabb(&slim_waist, mesh::make_tag_selector("foot")!!);
	test::eq_approx(foot_a.size().x, foot_b.size().x, delta: 1e-12);

	Aabb3d head_b = mesh::region_aabb(&body, mesh::make_tag_selector("face")!!);
	Aabb3d head_a = mesh::region_aabb(&slim_waist, mesh::make_tag_selector("face")!!);
	test::eq_approx(head_a.max.y, head_b.max.y, delta: 1e-12);

	// 2b. Fattening calves at (0.11, 0.30, 0), mirror_x=true -> symmetric growth and zero cross-leg bleed.
	PolyMesh fat_calves = mesh::op_shape_ring(
		&body,
		{ 0.11, 0.30, 0.0 },
		scale: { 1.22, 1.18 },
		radius: 0.12,
		smooth_iters: 2,
		mirror_x: true,
		faces: mesh::make_tag_selector("shin")!!)!!;
	defer fat_calves.free();

	MeshInvariants inv_fc = mesh::check_invariants(&fat_calves);
	test::eq(inv_fc.ok, true);
	test::eq(inv_fc.watertight, true);
	test::eq(inv_fc.boundary_edges, (sz)0);
	test::eq(inv_fc.non_manifold_edges, (sz)0);
	kiln_loop_ops_helpers::assert_mesh_x_symmetric(&fat_calves, "shape_ring_calves", 1e-8);

	double cb_x;
	double cb_z;
	double ca_x;
	double ca_z;
	kiln_loop_ops_helpers::slice_xz_band(&body, 0.30, 0.03, &cb_x, &cb_z, pos_x_only: true);
	kiln_loop_ops_helpers::slice_xz_band(&fat_calves, 0.30, 0.03, &ca_x, &ca_z, pos_x_only: true);
	test::gt(ca_x, cb_x * 1.15);
	test::gt(ca_z, cb_z * 1.12);

	// Non-mirrored calf edit leaves opposite (-X) shin completely untouched (zero cross-gap bleed).
	PolyMesh right_calf_only = mesh::op_shape_ring(
		&body,
		{ 0.11, 0.30, 0.0 },
		scale: { 1.22, 1.18 },
		radius: 0.12,
		smooth_iters: 2,
		mirror_x: false,
		faces: mesh::make_tag_selector("shin")!!)!!;
	defer right_calf_only.free();

	for (sz vi = 0; vi < body.verts.len(); vi++)
	{
		if (body.verts[vi].x < -0.02 && body.verts[vi].y < 0.70)
		{
			Vec3d d = right_calf_only.verts[vi] - body.verts[vi];
			test::eq_approx(d.dot(d), 0.0, delta: 1e-24);
		}
	}

	// 2c. Thickening T-pose forearms at (0.55, 1.38, 0), axis=(0,0,0) auto PCA, mirror_x=true.
	PolyMesh thick_arms = mesh::op_shape_ring(
		&body,
		{ 0.55, 1.38, 0.0 },
		scale: { 1.18, 1.15 },
		axis: { 0.0, 0.0, 0.0 },
		radius: 0.10,
		smooth_iters: 2,
		mirror_x: true)!!;
	defer thick_arms.free();

	MeshInvariants inv_ta = mesh::check_invariants(&thick_arms);
	test::eq(inv_ta.ok, true);
	test::eq(inv_ta.watertight, true);
	test::eq(inv_ta.boundary_edges, (sz)0);
	test::eq(inv_ta.non_manifold_edges, (sz)0);
	kiln_loop_ops_helpers::assert_mesh_x_symmetric(&thick_arms, "shape_ring_forearms", 1e-8);

	double ab_y;
	double ab_z;
	double aa_y;
	double aa_z;
	kiln_loop_ops_helpers::slice_arm_yz_band(&body, 0.55, 0.03, &ab_y, &ab_z);
	kiln_loop_ops_helpers::slice_arm_yz_band(&thick_arms, 0.55, 0.03, &aa_y, &aa_z);
	test::gt(aa_y, ab_y * 1.12);
	test::gt(aa_z, ab_z * 1.10);

	// Torso waist/hips stay untouched when shaping forearm.
	double tw_b;
	double tz_b;
	double tw_a;
	double tz_a;
	kiln_loop_ops_helpers::slice_xz_band(&body, 1.05, 0.03, &tw_b, &tz_b);
	kiln_loop_ops_helpers::slice_xz_band(&thick_arms, 1.05, 0.03, &tw_a, &tz_a);
	test::eq_approx(tw_a, tw_b, delta: 1e-12);
	test::eq_approx(tz_a, tz_b, delta: 1e-12);
}

fn void test_loop_ops_validation_and_tracking_allocator_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		PolyMesh cyl = mesh::prim_cyl(0.2, 1.0, 16, allocator: &tracker)!!;
		defer cyl.free();
		mesh::op_uv_project(&cyl, CYLINDRICAL)!!;
		mesh::op_set_faces_tag(&cyl, { .kind = ALL }, "body");

		PolyMesh cut1 = mesh::op_loop_cut(&cyl, { 0.2, 0.0, 0.0 }, dir: { 0.0, 1.0, 0.0 }, cuts: 3, allocator: &tracker)!!;
		defer cut1.free();
		test::eq(mesh::check_invariants(&cut1).ok, true);

		// Two-pass mirrored loop cut on separated limbs via small dual-box mesh.
		PolyMesh box_r = mesh::prim_box(0.2, 0.6, 0.2, allocator: &tracker)!!;
		defer box_r.free();
		mesh::op_move(&box_r, 0.5, 0.0, 0.0);
		PolyMesh box_l = mesh::prim_box(0.2, 0.6, 0.2, allocator: &tracker)!!;
		defer box_l.free();
		mesh::op_move(&box_l, -0.5, 0.0, 0.0);
		box_r.append(&box_l);

		PolyMesh cut_mir = mesh::op_loop_cut(&box_r, { 0.5, 0.0, 0.0 }, dir: { 0.0, 1.0, 0.0 }, cuts: 2, mirror_x: true, allocator: &tracker)!!;
		defer cut_mir.free();
		test::eq(mesh::check_invariants(&cut_mir).ok, true);
		kiln_loop_ops_helpers::assert_mesh_x_symmetric(&cut_mir, "loop_cut_mir_boxes", 1e-10);

		PolyMesh shaped = mesh::op_shape_ring(
			&cut_mir,
			{ 0.5, 0.0, 0.0 },
			scale: { 1.25, 0.85 },
			shift: { 0.02, 0.0, 0.0 },
			radius: 0.25,
			smooth_iters: 2,
			mirror_x: true,
			allocator: &tracker)!!;
		defer shaped.free();
		test::eq(mesh::check_invariants(&shaped).ok, true);
		kiln_loop_ops_helpers::assert_mesh_x_symmetric(&shaped, "shape_ring_mir_boxes", 1e-10);

		// Validation errors (must also leak zero bytes).
		PolyMesh empty;
		empty.init(&tracker);
		defer empty.free();

		PolyMesh tri_ico = mesh::prim_icosphere(0.5, 0, allocator: &tracker)!!;
		defer tri_ico.free();

		test::@error(mesh::op_loop_cut(&empty, { 0, 0, 0 }, allocator: &tracker), mesh::INVALID_LOOP_OP_ARGS);
		test::@error(mesh::op_loop_cut(&cyl, { 0, 0, 0 }, dir: { 0, 0, 0 }, allocator: &tracker), mesh::INVALID_LOOP_OP_ARGS);
		test::@error(mesh::op_loop_cut(&cyl, { 0, 0, 0 }, cuts: 0, allocator: &tracker), mesh::INVALID_LOOP_OP_ARGS);
		test::@error(mesh::op_loop_cut(&cyl, { 0, 0, 0 }, cuts: mesh::MAX_LOOP_CUTS + 1, allocator: &tracker), mesh::INVALID_LOOP_OP_ARGS);
		test::@error(mesh::op_loop_cut(&cyl, { 0, 0, 0 }, slide: 0.95, allocator: &tracker), mesh::INVALID_LOOP_OP_ARGS);
		test::@error(mesh::op_loop_cut(&cyl, { 0, 0, 0 }, slide: -0.95, allocator: &tracker), mesh::INVALID_LOOP_OP_ARGS);
		test::@error(mesh::op_loop_cut(&tri_ico, { 0, 0, 0 }, allocator: &tracker), mesh::INVALID_LOOP_OP_ARGS);
		test::@error(mesh::op_loop_cut(&cyl, { 0, 0, 0 }, faces: mesh::make_tag_selector("missing")!!, allocator: &tracker), mesh::INVALID_LOOP_OP_ARGS);

		test::@error(mesh::op_shape_ring(&empty, { 0, 0, 0 }, allocator: &tracker), mesh::INVALID_LOOP_OP_ARGS);
		test::@error(mesh::op_shape_ring(&cyl, { 0, 0, 0 }, scale: { 0.05, 1.0 }, allocator: &tracker), mesh::INVALID_LOOP_OP_ARGS);
		test::@error(mesh::op_shape_ring(&cyl, { 0, 0, 0 }, scale: { 1.0, 4.5 }, allocator: &tracker), mesh::INVALID_LOOP_OP_ARGS);
		test::@error(mesh::op_shape_ring(&cyl, { 0, 0, 0 }, radius: 1e-5, allocator: &tracker), mesh::INVALID_LOOP_OP_ARGS);
		test::@error(mesh::op_shape_ring(&cyl, { 0, 0, 0 }, radius: 2.5, allocator: &tracker), mesh::INVALID_LOOP_OP_ARGS);
		test::@error(mesh::op_shape_ring(&cyl, { 0, 0, 0 }, smooth_iters: -1, allocator: &tracker), mesh::INVALID_LOOP_OP_ARGS);
		test::@error(mesh::op_shape_ring(&cyl, { 0, 0, 0 }, smooth_iters: 17, allocator: &tracker), mesh::INVALID_LOOP_OP_ARGS);
		test::@error(mesh::op_shape_ring(&cyl, { 0, 0, 0 }, faces: mesh::make_tag_selector("missing")!!, allocator: &tracker), mesh::INVALID_LOOP_OP_ARGS);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_loop_ops_open_boundary_max_cuts_and_shift()
{
	// Open grid with perpendicular `dir = Y` tests fallback seed selection and open boundary termination.
	PolyMesh grid = mesh::prim_plane(2.0, 2.0, 2, 2)!!;
	defer grid.free();

	PolyMesh grid_cut = mesh::op_loop_cut(&grid, { 0.5, 0.0, 0.5 }, dir: { 0.0, 1.0, 0.0 }, cuts: 2)!!;
	defer grid_cut.free();
	MeshInvariants inv_g = mesh::check_invariants(&grid_cut);
	test::eq(inv_g.non_manifold_edges, (sz)0);
	test::eq(inv_g.consistent_winding, true);
	test::eq(grid_cut.faces.len(), (sz)8);

	// MAX_LOOP_CUTS = 16 with slide = +0.9 and -0.9 stays strictly ordered and watertight.
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();

	PolyMesh box_max_pos = mesh::op_loop_cut(&box, { 0.5, 0.0, 0.5 }, cuts: mesh::MAX_LOOP_CUTS, slide: 0.9)!!;
	defer box_max_pos.free();
	MeshInvariants inv_mp = mesh::check_invariants(&box_max_pos);
	test::eq(inv_mp.ok, true);
	test::eq(box_max_pos.faces.len(), (sz)(4 * mesh::MAX_LOOP_CUTS + 6));

	PolyMesh box_max_neg = mesh::op_loop_cut(&box, { 0.5, 0.0, 0.5 }, cuts: mesh::MAX_LOOP_CUTS, slide: -0.9)!!;
	defer box_max_neg.free();
	test::eq(mesh::check_invariants(&box_max_neg).ok, true);

	// op_shape_ring with shift and smooth_iters=0 on cylinder ring.
	PolyMesh cyl_raw = mesh::prim_cyl(0.15, 1.0, 16)!!;
	defer cyl_raw.free();
	PolyMesh cyl = mesh::op_loop_cut(&cyl_raw, { 0.15, 0.0, 0.0 }, cuts: 3)!!;
	defer cyl.free();

	PolyMesh shifted = mesh::op_shape_ring(
		&cyl,
		{ 0.0, 0.0, 0.0 },
		scale: { 1.0, 1.0 },
		shift: { 0.0, 0.0, 0.08 },
		radius: 0.25,
		smooth_iters: 0)!!;
	defer shifted.free();
	test::eq(mesh::check_invariants(&shifted).ok, true);
	test::gt(shifted.aabb().max.z, 0.22);
	test::eq_approx(shifted.aabb().min.z, -0.15, delta: 1e-12);
}
