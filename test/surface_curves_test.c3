module kiln_sc_test_helpers;

import std::collections::list;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

fn double point_tri_dist_sq(Vec3d p, Vec3d a, Vec3d b, Vec3d c, Vec3d* out_closest)
{
	Vec3d ab = b - a;
	Vec3d ac = c - a;
	Vec3d ap = p - a;
	double d1 = ab.dot(ap);
	double d2 = ac.dot(ap);
	if (d1 <= 0.0 && d2 <= 0.0)
	{
		*out_closest = a;
		return (p - a).dot(p - a);
	}

	Vec3d bp = p - b;
	double d3 = ab.dot(bp);
	double d4 = ac.dot(bp);
	if (d3 >= 0.0 && d4 <= d3)
	{
		*out_closest = b;
		return (p - b).dot(p - b);
	}

	double vc = d1 * d4 - d3 * d2;
	if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0)
	{
		Vec3d q = a + ab * (d1 / (d1 - d3));
		*out_closest = q;
		return (p - q).dot(p - q);
	}

	Vec3d cp = p - c;
	double d5 = ab.dot(cp);
	double d6 = ac.dot(cp);
	if (d6 >= 0.0 && d5 <= d6)
	{
		*out_closest = c;
		return (p - c).dot(p - c);
	}

	double vb = d5 * d2 - d1 * d6;
	if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0)
	{
		Vec3d q = a + ac * (d2 / (d2 - d6));
		*out_closest = q;
		return (p - q).dot(p - q);
	}

	double va = d3 * d6 - d5 * d4;
	if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0)
	{
		double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
		Vec3d q = b + (c - b) * w;
		*out_closest = q;
		return (p - q).dot(p - q);
	}

	double sum = va + vb + vc;
	if (sum <= 1e-30)
	{
		Vec3d q = (a + b + c) * (1.0 / 3.0);
		*out_closest = q;
		return (p - q).dot(p - q);
	}
	double denom = 1.0 / sum;
	double v = vb * denom;
	double w = vc * denom;
	Vec3d q = a + ab * v + ac * w;
	*out_closest = q;
	return (p - q).dot(p - q);
}

// Signed distance from `p` to the nearest face of `target` using area-weighted vertex normals.
fn double signed_dist_to_mesh(Vec3d p, PolyMesh* target) => @pool()
{
	sz nv = target.verts.len();
	Vec3d[] vnorms = alloc::new_array(tmem, Vec3d, nv);
	for (sz fi = 0; fi < target.faces.len(); fi++)
	{
		uint[] loop = target.face_indices(fi);
		if (loop.len < 3) continue;
		Vec3d area_vec = { 0, 0, 0 };
		for (sz i = 0; i < loop.len; i++)
		{
			Vec3d a = target.verts[loop[i]];
			Vec3d b = target.verts[loop[(i + 1) % loop.len]];
			area_vec.x += (a.y - b.y) * (a.z + b.z);
			area_vec.y += (a.z - b.z) * (a.x + b.x);
			area_vec.z += (a.x - b.x) * (a.y + b.y);
		}
		foreach (vi : loop) vnorms[vi] += area_vec;
	}
	for (sz vi = 0; vi < nv; vi++)
	{
		Vec3d n = kmath::vec3d_safe_norm(vnorms[vi]);
		vnorms[vi] = n.dot(n) > 0.5 ? n : (Vec3d){ 0, 1, 0 };
	}

	double best_d2 = double::max;
	double best_sd = 0.0;

	for (sz fi = 0; fi < target.faces.len(); fi++)
	{
		uint[] loop = target.face_indices(fi);
		if (loop.len < 3) continue;
		Vec3d a = target.verts[loop[0]];
		Vec3d na = vnorms[loop[0]];
		for (sz k = 1; k + 1 < loop.len; k++)
		{
			Vec3d b = target.verts[loop[k]];
			Vec3d c = target.verts[loop[k + 1]];
			Vec3d nb = vnorms[loop[k]];
			Vec3d nc = vnorms[loop[k + 1]];
			Vec3d q;
			double d2 = point_tri_dist_sq(p, a, b, c, &q);
			if (d2 < best_d2)
			{
				best_d2 = d2;
				// Compute local barycentric coordinates on (a, b, c) for smooth normal interpolation.
				Vec3d v0 = b - a;
				Vec3d v1 = c - a;
				Vec3d v2 = q - a;
				double d00 = v0.dot(v0);
				double d01 = v0.dot(v1);
				double d11 = v1.dot(v1);
				double d20 = v2.dot(v0);
				double d21 = v2.dot(v1);
				double denom = d00 * d11 - d01 * d01;
				Vec3d n_interp;
				if (math::abs(denom) > 1e-24)
				{
					double v = (d11 * d20 - d01 * d21) / denom;
					double w = (d00 * d21 - d01 * d20) / denom;
					double u = 1.0 - v - w;
					n_interp = kmath::vec3d_safe_norm(na * u + nb * v + nc * w);
				}
				else
				{
					n_interp = kmath::vec3d_safe_norm((b - a).cross(c - a));
				}
				if (n_interp.dot(n_interp) <= 0.5) n_interp = (Vec3d){ 0, 1, 0 };
				best_sd = (p - q).dot(n_interp);
			}
		}
	}
	return best_sd;
}

fn sz count_faces_with_tag(PolyMesh* m, String pattern) => @pool()
{
	FaceSelector sel = mesh::make_tag_selector(pattern)!!;
	List {sz} hits = mesh::select_faces(m, sel, tmem);
	return hits.len();
}

fn void assert_hair_manifold(PolyMesh* m)
{
	MeshInvariants inv = mesh::check_invariants(m);
	test::eq(inv.watertight, true);
	test::eq(inv.boundary_edges, (sz)0);
	test::eq(inv.non_manifold_edges, (sz)0);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.nan_verts, (sz)0);
	test::eq(inv.degenerate_faces, (sz)0);
	test::gt(inv.volume, 0.0);
	test::eq(inv.ok, true);
}

fn void assert_x_symmetric(PolyMesh* m, double tol = 1e-7)
{
	double tol_sq = tol * tol;
	sz n = m.verts.len();
	for (sz i = 0; i < n; i++)
	{
		Vec3d v = m.verts[i];
		if (math::abs(v.x) < 1e-7)
		{
			test::eq_approx(v.x, 0.0, delta: 1e-12);
			continue;
		}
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
		test::eq(found, true);
	}
}

module kiln_surface_curves_test @test;

import std::collections::list;
import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;
import kiln_sc_test_helpers;

fn void test_project_curve_validation()
{
	PolyMesh empty;
	empty.init(mem);
	defer empty.free();

	PolyMesh sphere = mesh::prim_sphere(0.5, 24, 16)!!;
	defer sphere.free();

	Vec3d[3] valid_pts = { { -0.4, 0.2, 0.4 }, { 0.0, 0.3, 0.5 }, { 0.4, 0.2, 0.4 } };
	Vec3d[1] one_pt = { { 0.0, 0.5, 0.0 } };
	Vec3d[2] two_pts = { { -0.4, 0.0, 0.4 }, { 0.4, 0.0, 0.4 } };
	Vec3d[2] dup_pts = { { 0.0, 0.5, 0.0 }, { 0.0, 0.5, 0.0 } };
	Vec3d[2] nan_pts = { { 0.0, 0.5, 0.0 }, { double::nan, 0.0, 0.5 } };

	test::@error(mesh::project_curve(&empty, &valid_pts), mesh::INVALID_SURFACE_CURVE_ARGS);
	test::@error(mesh::project_curve(&sphere, &one_pt), mesh::INVALID_SURFACE_CURVE_ARGS);
	test::@error(mesh::project_curve(&sphere, &two_pts, closed: true), mesh::INVALID_SURFACE_CURVE_ARGS);
	test::@error(mesh::project_curve(&sphere, &dup_pts), mesh::INVALID_SURFACE_CURVE_ARGS);
	test::@error(mesh::project_curve(&sphere, &nan_pts), mesh::INVALID_SURFACE_CURVE_ARGS);
	test::@error(mesh::project_curve(&sphere, &valid_pts, offset: double::nan), mesh::INVALID_SURFACE_CURVE_ARGS);
	test::@error(mesh::project_curve(&sphere, &valid_pts, smooth_iters: -1), mesh::INVALID_SURFACE_CURVE_ARGS);
	test::@error(mesh::project_curve(&sphere, &valid_pts, smooth_iters: 33), mesh::INVALID_SURFACE_CURVE_ARGS);
	test::@error(mesh::project_curve(&sphere, &valid_pts, segs: -1), mesh::INVALID_SURFACE_CURVE_ARGS);
	test::@error(mesh::project_curve(&sphere, &valid_pts, segs: 513), mesh::INVALID_SURFACE_CURVE_ARGS);
}

fn void test_project_curve_sphere_open_closed_and_segs()
{
	PolyMesh sphere = mesh::prim_sphere(0.5, 32, 20)!!;
	defer sphere.free();

	// 1. Auto-subdivision of a 3-point open arc (`segs == 0`) produces >= 16 stations
	//    and enforces >= offset at every station and midpoint.
	Vec3d[3] arc_ctrl = {
		{ -0.45, -0.10, 0.35 },
		{  0.00,  0.30, 0.45 },
		{  0.45,  0.10, -0.25 },
	};
	double off = 0.012;
	List {Vec3d} arc = mesh::project_curve(&sphere, &arc_ctrl, offset: off, smooth_iters: 2, closed: false, segs: 0)!!;
	defer arc.free();
	test::ge(arc.len(), (sz)16);

	for (sz i = 0; i < arc.len(); i++)
	{
		double sd = kiln_sc_test_helpers::signed_dist_to_mesh(arc[i], &sphere);
		test::ge(sd, off - 1e-4);
		test::le(sd, off + 0.02);
		test::ge(arc[i].length(), 0.5 * 0.985 + off - 1e-3);
	}
	for (sz i = 0; i + 1 < arc.len(); i++)
	{
		Vec3d mid = (arc[i] + arc[i + 1]) * 0.5;
		double sd_mid = kiln_sc_test_helpers::signed_dist_to_mesh(mid, &sphere);
		test::ge(sd_mid, off - 1e-4);
	}

	// 2. Explicit segs > 256 (up to 512) works cleanly.
	List {Vec3d} dense = mesh::project_curve(&sphere, &arc_ctrl, offset: 0.004, smooth_iters: 1, closed: false, segs: 300)!!;
	defer dense.free();
	test::eq(dense.len(), (sz)301);

	// 3. Closed 4-point equator loop wraps seamlessly and pipes into build_sweep.
	Vec3d[4] eq_ctrl = {
		{  0.6, 0.0,  0.6 },
		{ -0.6, 0.0,  0.6 },
		{ -0.6, 0.0, -0.6 },
		{  0.6, 0.0, -0.6 },
	};
	List {Vec3d} belt_pts = mesh::project_curve(&sphere, &eq_ctrl, offset: 0.008, smooth_iters: 3, closed: true, segs: 24)!!;
	defer belt_pts.free();
	test::eq(belt_pts.len(), (sz)24);

	for (sz i = 0; i < belt_pts.len(); i++)
	{
		double sd = kiln_sc_test_helpers::signed_dist_to_mesh(belt_pts[i], &sphere);
		test::ge(sd, 0.008 - 1e-4);
		test::eq_approx(belt_pts[i].y, 0.0, delta: 0.02);

		Vec3d mid = (belt_pts[i] + belt_pts[(i + 1) % belt_pts.len()]) * 0.5;
		double sd_mid = kiln_sc_test_helpers::signed_dist_to_mesh(mid, &sphere);
		test::ge(sd_mid, 0.008 - 1e-4);
	}

	Vec2d[4] strap_prof = { { -0.004, -0.008 }, { 0.004, -0.008 }, { 0.004, 0.008 }, { -0.004, 0.008 } };
	PolyMesh belt_mesh = mesh::build_sweep(&strap_prof, belt_pts.array_view(), closed: true)!!;
	defer belt_mesh.free();
	MeshInvariants inv = mesh::check_invariants(&belt_mesh);
	test::eq(inv.ok, true);
	test::eq(inv.genus, 1);
}

fn void test_project_curve_humanoid_torso_strap_and_pelvis_belt()
{
	PolyMesh body = mesh::build_humanoid_base()!!;
	defer body.free();

	// Diagonal chest strap from front right waist to back left shoulder using just 3 points.
	Vec3d[3] strap_ctrl = {
		{  0.09, 1.08,  0.14 },
		{  0.01, 1.28,  0.16 },
		{ -0.10, 1.44, -0.12 },
	};
	double strap_off = 0.005;
	List {Vec3d} strap = mesh::project_curve(&body, &strap_ctrl, offset: strap_off, smooth_iters: 2, closed: false, segs: 0)!!;
	defer strap.free();
	test::ge(strap.len(), (sz)16);

	for (sz i = 0; i < strap.len(); i++)
	{
		double sd = kiln_sc_test_helpers::signed_dist_to_mesh(strap[i], &body);
		test::ge(sd, strap_off - 1e-4);
		test::le(sd, strap_off + 0.025);
	}
	for (sz i = 0; i + 1 < strap.len(); i++)
	{
		Vec3d mid = (strap[i] + strap[i + 1]) * 0.5;
		double sd_mid = kiln_sc_test_helpers::signed_dist_to_mesh(mid, &body);
		test::ge(sd_mid, strap_off - 1e-4);
	}

	// Pipe projected strap into build_tube to verify smooth watertight strap geometry.
	TubeStation[] stations = alloc::new_array(mem, TubeStation, strap.len());
	defer free(stations);
	foreach (i, pt : strap)
	{
		stations[i] = { .pos = pt, .rx = 0.008, .rz = 0.003 };
	}
	PolyMesh strap_mesh = mesh::build_tube(stations, segs: 6)!!;
	defer strap_mesh.free();
	kiln_sc_test_helpers::assert_hair_manifold(&strap_mesh);

	// Closed pelvis/waist belt around y = 0.96 m.
	Vec3d[4] belt_ctrl = {
		{  0.00, 0.96,  0.18 },
		{  0.22, 0.96,  0.00 },
		{  0.00, 0.96, -0.18 },
		{ -0.22, 0.96,  0.00 },
	};
	double belt_off = 0.006;
	List {Vec3d} belt = mesh::project_curve(&body, &belt_ctrl, offset: belt_off, smooth_iters: 3, closed: true, segs: 0)!!;
	defer belt.free();
	test::ge(belt.len(), (sz)16);

	double total_len = 0.0;
	for (sz i = 0; i < belt.len(); i++)
	{
		Vec3d p = belt[i];
		Vec3d q = belt[(i + 1) % belt.len()];
		total_len += (q - p).length();

		double sd = kiln_sc_test_helpers::signed_dist_to_mesh(p, &body);
		test::ge(sd, belt_off - 1e-4);

		Vec3d mid = (p + q) * 0.5;
		double sd_mid = kiln_sc_test_helpers::signed_dist_to_mesh(mid, &body);
		test::ge(sd_mid, belt_off - 1e-4);
	}
	test::gt(total_len, 0.70);
	test::lt(total_len, 1.30);
}

fn void test_hair_lock_validation()
{
	PolyMesh empty;
	empty.init(mem);
	defer empty.free();

	PolyMesh head = mesh::build_head_base()!!;
	defer head.free();

	HairLockParams base = mesh::hair_lock_defaults();
	base.root = { 0.03, 0.06, 0.085 };

	test::@error(mesh::build_hair_lock(&empty, base), mesh::INVALID_SURFACE_CURVE_ARGS);

	HairLockParams bad = base;
	bad.tip_dir = { 0, 0, 0 };
	test::@error(mesh::build_hair_lock(&head, bad), mesh::INVALID_SURFACE_CURVE_ARGS);

	bad = base;
	bad.len = 0.004;
	test::@error(mesh::build_hair_lock(&head, bad), mesh::INVALID_SURFACE_CURVE_ARGS);

	bad = base;
	bad.width = 0.002;
	test::@error(mesh::build_hair_lock(&head, bad), mesh::INVALID_SURFACE_CURVE_ARGS);

	bad = base;
	bad.thick = 0.001;
	test::@error(mesh::build_hair_lock(&head, bad), mesh::INVALID_SURFACE_CURVE_ARGS);

	bad = base;
	bad.curl = 2.1;
	test::@error(mesh::build_hair_lock(&head, bad), mesh::INVALID_SURFACE_CURVE_ARGS);

	bad = base;
	bad.flare_out = -0.15;
	test::@error(mesh::build_hair_lock(&head, bad), mesh::INVALID_SURFACE_CURVE_ARGS);

	bad = base;
	bad.taper = 1.05;
	test::@error(mesh::build_hair_lock(&head, bad), mesh::INVALID_SURFACE_CURVE_ARGS);

	bad = base;
	bad.clearance = -0.001;
	test::@error(mesh::build_hair_lock(&head, bad), mesh::INVALID_SURFACE_CURVE_ARGS);

	bad = base;
	bad.segs = 2;
	test::@error(mesh::build_hair_lock(&head, bad), mesh::INVALID_SURFACE_CURVE_ARGS);

	bad = base;
	bad.segs = 49;
	test::@error(mesh::build_hair_lock(&head, bad), mesh::INVALID_SURFACE_CURVE_ARGS);
}

fn void test_hair_lock_head_sidebang_collision_and_mirror()
{
	PolyMesh head = mesh::build_head_base()!!;
	defer head.free();

	// Forehead/sidebang lock draped straight toward the cheek and ear.
	HairLockParams hp = mesh::hair_lock_defaults();
	hp.root = { 0.042, 0.060, 0.072 };
	hp.tip_dir = { 0.05, -1.0, 0.05 };
	hp.len = 0.19;
	hp.width = 0.042;
	hp.thick = 0.015;
	hp.clearance = 0.004;
	hp.segs = 10;
	hp.mirror_x = false;

	PolyMesh lock = mesh::build_hair_lock(&head, hp)!!;
	defer lock.free();

	kiln_sc_test_helpers::assert_hair_manifold(&lock);
	test::eq(lock.smooth_shading, true);
	test::eq_approx(lock.smooth_angle_deg, 52.0f, delta: 1e-4f);
	test::eq(kiln_sc_test_helpers::count_faces_with_tag(&lock, "hair"), lock.faces.len());

	// Root vertices (ring 0: indices 0..5) sit at/inside scalp surface.
	for (sz vi = 0; vi < 6; vi++)
	{
		double sd = kiln_sc_test_helpers::signed_dist_to_mesh(lock.verts[vi], &head);
		test::le(sd, 1e-4);
	}

	// Distal vertices (rings i >= 1: indices 6..) clear cheek/ear/jaw surface by >= clearance.
	for (sz vi = 6; vi < lock.verts.len(); vi++)
	{
		double sd = kiln_sc_test_helpers::signed_dist_to_mesh(lock.verts[vi], &head);
		test::ge(sd, hp.clearance - 2e-4);
	}

	// Mirror_x = true on off-center lock doubles geometry symmetrically with 0 non-manifold edges.
	HairLockParams mp = hp;
	mp.mirror_x = true;
	PolyMesh mirrored = mesh::build_hair_lock(&head, mp)!!;
	defer mirrored.free();

	kiln_sc_test_helpers::assert_hair_manifold(&mirrored);
	kiln_sc_test_helpers::assert_x_symmetric(&mirrored);
	test::eq(mirrored.verts.len(), lock.verts.len() * 2);
	test::eq(mirrored.faces.len(), lock.faces.len() * 2);
	test::eq(kiln_sc_test_helpers::count_faces_with_tag(&mirrored, "hair"), mirrored.faces.len());

	MeshInvariants inv_single = mesh::check_invariants(&lock);
	MeshInvariants inv_mir = mesh::check_invariants(&mirrored);
	test::eq_approx(inv_mir.volume, inv_single.volume * 2.0, delta: 1e-8);

	// Center lock (`|root.x| <= 1e-5`) with mirror_x = true emits only 1 lock.
	HairLockParams cp = hp;
	cp.root = { 0.0, 0.062, 0.088 };
	cp.tip_dir = { 0.0, -1.0, 0.10 };
	cp.mirror_x = true;
	PolyMesh center_bang = mesh::build_hair_lock(&head, cp)!!;
	defer center_bang.free();
	kiln_sc_test_helpers::assert_hair_manifold(&center_bang);
	test::eq(center_bang.faces.len(), lock.faces.len());

	// Extreme taper = 1.0 (sharp tip apex), taper = 0.0 (blunt), curl +1.5 / -1.5, segs = 3 / 48.
	HairLockParams tp = hp;
	tp.taper = 1.0;
	tp.curl = 1.5;
	tp.segs = 12;
	PolyMesh sharp = mesh::build_hair_lock(&head, tp)!!;
	defer sharp.free();
	kiln_sc_test_helpers::assert_hair_manifold(&sharp);

	HairLockParams bp = hp;
	bp.taper = 0.0;
	bp.curl = -1.5;
	bp.segs = 3;
	PolyMesh blunt = mesh::build_hair_lock(&head, bp)!!;
	defer blunt.free();
	kiln_sc_test_helpers::assert_hair_manifold(&blunt);

	// Crown-rooted bang with default downward tip_dir glides around scalp without entering head.
	HairLockParams crown = mesh::hair_lock_defaults();
	crown.root = { 0.0, 0.097, 0.0 };
	PolyMesh crown_lock = mesh::build_hair_lock(&head, crown)!!;
	defer crown_lock.free();
	kiln_sc_test_helpers::assert_hair_manifold(&crown_lock);
	for (sz vi = 6; vi < crown_lock.verts.len(); vi++)
	{
		double sd = kiln_sc_test_helpers::signed_dist_to_mesh(crown_lock.verts[vi], &head);
		test::ge(sd, crown.clearance - 2e-4);
	}

	// Short dense lock and wide lock remain manifold with tucked roots and clear distal rings.
	HairLockParams short_dense = hp;
	short_dense.len = 0.015;
	short_dense.segs = 24;
	short_dense.width = 0.09;
	PolyMesh wide_short = mesh::build_hair_lock(&head, short_dense)!!;
	defer wide_short.free();
	kiln_sc_test_helpers::assert_hair_manifold(&wide_short);
	for (sz vi = 0; vi < 6; vi++)
	{
		double sd = kiln_sc_test_helpers::signed_dist_to_mesh(wide_short.verts[vi], &head);
		test::le(sd, 1e-4);
	}
	for (sz vi = 6; vi < wide_short.verts.len(); vi++)
	{
		double sd = kiln_sc_test_helpers::signed_dist_to_mesh(wide_short.verts[vi], &head);
		test::ge(sd, short_dense.clearance - 2e-4);
	}
}

fn void test_hair_lock_humanoid_temple_to_shoulder()
{
	PolyMesh body = mesh::build_humanoid_base()!!;
	defer body.free();
	Aabb3d box = body.aabb();

	// Long sidebang rooted near right forehead/temple draping across cheek, neck, and clavicle.
	HairLockParams hp = mesh::hair_lock_defaults();
	hp.root = { 0.055, box.max.y - 0.065, 0.065 };
	hp.tip_dir = { 0.05, -1.0, 0.05 };
	hp.len = 0.34;
	hp.width = 0.045;
	hp.thick = 0.016;
	hp.flare_out = 0.018;
	hp.clearance = 0.004;
	hp.segs = 16;
	hp.mirror_x = true;

	PolyMesh hair = mesh::build_hair_lock(&body, hp)!!;
	defer hair.free();

	kiln_sc_test_helpers::assert_hair_manifold(&hair);
	kiln_sc_test_helpers::assert_x_symmetric(&hair);
	test::eq(kiln_sc_test_helpers::count_faces_with_tag(&hair, "hair"), hair.faces.len());

	// Check distal vertices of the +X lock (before the mirrored half) clear body/neck/shoulder.
	sz single_verts = hair.verts.len() / 2;
	for (sz vi = 0; vi < 6; vi++)
	{
		double sd = kiln_sc_test_helpers::signed_dist_to_mesh(hair.verts[vi], &body);
		test::le(sd, 1e-4);
	}
	for (sz vi = 6; vi < single_verts; vi++)
	{
		double sd = kiln_sc_test_helpers::signed_dist_to_mesh(hair.verts[vi], &body);
		test::ge(sd, hp.clearance - 2e-4);
	}

	// Back-of-head lock draping down neck and upper back.
	HairLockParams back = mesh::hair_lock_defaults();
	back.root = { 0.03, box.max.y - 0.09, -0.09 };
	back.tip_dir = { 0.02, -1.0, 0.08 };
	back.len = 0.32;
	back.segs = 16;
	back.mirror_x = true;
	PolyMesh back_hair = mesh::build_hair_lock(&body, back)!!;
	defer back_hair.free();
	kiln_sc_test_helpers::assert_hair_manifold(&back_hair);
	kiln_sc_test_helpers::assert_x_symmetric(&back_hair);
}
