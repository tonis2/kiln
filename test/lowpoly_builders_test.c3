<*
 Phase 1 low-poly character builder and per-face shading tests:
 - `build_tube` / `.kiln` `tube(...)` (circular, elliptic, roll, custom profiles, cap modes,
   closed loops, twist, X-mirror symmetry, watertight invariants, invalid args)
 - `build_loft` / `build_loft_2d` / `.kiln` `loft(...)` (`align=false` exact vertex
   correspondence, `dome` and `point` endcaps)
 - Per-face `FaceSmoothMode` shading across `triangulate`, `merge`, `mirror`, `subsurf`,
   `subdivide`, `bevel`, `extrude`, `inset`, `shell`, `bisect`, `boolean`, `cull_contacts`,
   `decimate`, and `.kiln` `flat(faces=...)` / `smooth(angle, faces=...)`
 - Zero memory leaks under `TrackingAllocator`
*>
module kiln_lowpoly_builders_test @test;

import std::collections::list;
import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;

macro void @assert_solid(PolyMesh* m, int expected_genus)
{
	MeshInvariants inv = mesh::check_invariants(m);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.boundary_edges, (sz)0);
	test::eq(inv.non_manifold_edges, (sz)0);
	test::eq(inv.nan_verts, (sz)0);
	test::eq(inv.degenerate_faces, (sz)0);
	test::gt(inv.volume, 0.0);
	test::eq(inv.genus, expected_genus);
}

macro void @assert_x_mirrored_pair(PolyMesh* a, PolyMesh* b, double tol)
{
	test::eq(a.verts.len(), b.verts.len());
	test::eq(a.faces.len(), b.faces.len());
	foreach (va : a.verts)
	{
		Vec3d target = { -va.x, va.y, va.z };
		double best = double::max;
		foreach (vb : b.verts)
		{
			double d = (vb - target).length();
			if (d < best) best = d;
		}
		test::lt(best, tol);
	}
}

macro void @assert_self_x_symmetric(PolyMesh* m, double tol)
{
	foreach (va : m.verts)
	{
		Vec3d target = { -va.x, va.y, va.z };
		double best = double::max;
		foreach (vb : m.verts)
		{
			double d = (vb - target).length();
			if (d < best) best = d;
		}
		test::lt(best, tol);
	}
}

macro Vec3f @tri_geom_normal(TriMesh* tm, sz tri_idx)
{
	uint i0 = tm.indices[tri_idx * 3];
	uint i1 = tm.indices[tri_idx * 3 + 1];
	uint i2 = tm.indices[tri_idx * 3 + 2];
	Vec3f e1 = tm.positions[i1] - tm.positions[i0];
	Vec3f e2 = tm.positions[i2] - tm.positions[i0];
	return kmath::vec3f_safe_norm(e1.cross(e2));
}

// --- 1a. `build_tube` tests ---

fn void test_tube_circular_axis_aligned_and_volume()
{
	TubeStation[2] cyl_st = {
		{ .pos = { 0, 0, 0 }, .rx = 0.5, .rz = 0.5 },
		{ .pos = { 0, 2, 0 }, .rx = 0.5, .rz = 0.5 },
	};

	int[4] seg_counts = { 4, 6, 8, 12 };
	foreach (segs : seg_counts)
	{
		PolyMesh m = mesh::build_tube(&cyl_st, segs)!!;
		defer m.free();
		@assert_solid(&m, 0);

		double expected_vol = 0.5 * (double)segs * 0.25 * math::sin(2.0 * math::PI / (double)segs) * 2.0;
		MeshInvariants inv = mesh::check_invariants(&m);
		test::eq_approx(inv.volume, expected_vol, delta: 1e-9);
		test::eq_approx(inv.bounds.min.y, 0.0, delta: 1e-9);
		test::eq_approx(inv.bounds.max.y, 2.0, delta: 1e-9);
		@assert_self_x_symmetric(&m, 1e-12);
	}

	// `segs = 4` aligns flats with +/-X and +/-Z (half-extent = r * cos(pi/4)).
	PolyMesh sq = mesh::build_tube(&cyl_st, 4)!!;
	defer sq.free();
	double half_sq = 0.5 * math::cos(math::PI / 4.0);
	Aabb3d sq_box = sq.aabb();
	test::eq_approx(sq_box.min.x, -half_sq, delta: 1e-9);
	test::eq_approx(sq_box.max.x,  half_sq, delta: 1e-9);
	test::eq_approx(sq_box.min.z, -half_sq, delta: 1e-9);
	test::eq_approx(sq_box.max.z,  half_sq, delta: 1e-9);
}

fn void test_tube_elliptic_roll_and_custom_profile()
{
	// Anisotropic vertical leg: rx = 0.20 (X half-width), rz = 0.10 (Z half-depth).
	TubeStation[2] ell = {
		{ .pos = { 0, 0, 0 }, .rx = 0.20, .rz = 0.10 },
		{ .pos = { 0, 1, 0 }, .rx = 0.20, .rz = 0.10 },
	};
	PolyMesh em = mesh::build_tube(&ell, 16)!!;
	defer em.free();
	@assert_solid(&em, 0);
	Aabb3d eb = em.aabb();
	test::gt(eb.size().x, eb.size().z * 1.9);
	test::eq_approx(eb.size().x, 0.40 * math::cos(math::PI / 16.0), delta: 1e-6);
	test::eq_approx(eb.size().z, 0.20 * math::cos(math::PI / 16.0), delta: 1e-6);

	// Station 1 rolled by 90 degrees swaps X and Z extents at the top ring.
	TubeStation[2] rolled = {
		{ .pos = { 0, 0, 0 }, .rx = 0.20, .rz = 0.08, .roll_deg = 0.0 },
		{ .pos = { 0, 1, 0 }, .rx = 0.20, .rz = 0.08, .roll_deg = 90.0 },
	};
	PolyMesh rm = mesh::build_tube(&rolled, 8)!!;
	defer rm.free();
	@assert_solid(&rm, 0);

	// Verify top ring (verts 8..15) is wider along Z than X after 90-degree roll.
	double top_max_x = 0.0;
	double top_max_z = 0.0;
	for (sz i = 8; i < 16; i++)
	{
		if (math::abs(rm.verts[i].x) > top_max_x) top_max_x = math::abs(rm.verts[i].x);
		if (math::abs(rm.verts[i].z) > top_max_z) top_max_z = math::abs(rm.verts[i].z);
	}
	test::gt(top_max_z, top_max_x * 2.0);

	// Custom 2D diamond/wedge hair-lock profile scaled by tapered (rx, rz).
	Vec2d[4] wedge = { { 1.0, 0.0 }, { 0.0, 0.6 }, { -1.0, 0.0 }, { 0.0, -0.4 } };
	TubeStation[3] lock_st = {
		{ .pos = { 0.0, 1.0, 0.0 }, .rx = 0.08, .rz = 0.05 },
		{ .pos = { 0.0, 0.7, 0.08 }, .rx = 0.06, .rz = 0.04 },
		{ .pos = { 0.0, 0.4, 0.10 }, .rx = 0.02, .rz = 0.015 },
	};
	PolyMesh lock = mesh::build_tube(&lock_st, 8, &wedge, true, false, FLAT, POINT)!!;
	defer lock.free();
	@assert_solid(&lock, 0);
	@assert_self_x_symmetric(&lock, 1e-12);
}

fn void test_tube_cap_modes_twist_and_closed_loop()
{
	TubeStation[3] limb = {
		{ .pos = { 0, 0.0, 0 }, .rx = 0.15, .rz = 0.15 },
		{ .pos = { 0, 0.5, 0.05 }, .rx = 0.12, .rz = 0.12 },
		{ .pos = { 0, 1.0, 0 }, .rx = 0.10, .rz = 0.10 },
	};

	// FLAT, DOME, POINT, and mixed FLAT -> POINT caps.
	PolyMesh m_flat = mesh::build_tube(&limb, 8, {}, true, false, FLAT, FLAT)!!;
	defer m_flat.free();
	@assert_solid(&m_flat, 0);

	PolyMesh m_dome = mesh::build_tube(&limb, 8, {}, true, false, DOME, DOME)!!;
	defer m_dome.free();
	@assert_solid(&m_dome, 0);
	// Dome adds 2 rings + 1 apex on each end -> 2*(2*8 + 1) = 34 extra vertices.
	test::eq(m_dome.verts.len(), m_flat.verts.len() + 34);
	// Dome bounds extend below 0 by ~0.15 and above 1 by ~0.10.
	Aabb3d db = m_dome.aabb();
	test::lt(db.min.y, -0.10);
	test::gt(db.max.y,  1.07);

	PolyMesh m_point = mesh::build_tube(&limb, 8, {}, true, false, POINT, POINT)!!;
	defer m_point.free();
	@assert_solid(&m_point, 0);
	test::eq(m_point.verts.len(), m_flat.verts.len() + 2);

	PolyMesh m_mixed = mesh::build_tube(&limb, 8, {}, true, false, FLAT, POINT, 45.0)!!;
	defer m_mixed.free();
	@assert_solid(&m_mixed, 0);
	test::eq(m_mixed.verts.len(), m_flat.verts.len() + 1);
	// Start cap is FLAT (matches m_flat min.y); end cap is POINT (extends past m_flat max.y).
	test::eq_approx(m_mixed.aabb().min.y, m_flat.aabb().min.y, delta: 1e-9);
	test::gt(m_mixed.aabb().max.y, m_flat.aabb().max.y + 0.05);

	// Open uncapped tube.
	PolyMesh m_open = mesh::build_tube(&limb, 8, {}, false, false)!!;
	defer m_open.free();
	MeshInvariants open_inv = mesh::check_invariants(&m_open);
	test::eq(open_inv.watertight, false);
	test::eq(open_inv.boundary_edges, (sz)16);
	test::eq(open_inv.non_manifold_edges, (sz)0);
	test::eq(open_inv.consistent_winding, true);

	// Closed loop with varying radius (genus 1).
	TubeStation[12] ring_st;
	for (int i = 0; i < 12; i++)
	{
		double th = (2.0 * math::PI * (double)i) / 12.0;
		double r = 0.12 + 0.03 * math::cos(2.0 * th);
		ring_st[i] = {
			.pos = { 0.8 * math::cos(th), 0.1 * math::sin(2.0 * th), 0.8 * math::sin(th) },
			.rx = r,
			.rz = r * 0.8,
		};
	}
	PolyMesh loop = mesh::build_tube(&ring_st, 8, {}, true, true)!!;
	defer loop.free();
	@assert_solid(&loop, 1);

	// Closed loop with 90-degree twist on square section (genus 1).
	PolyMesh twisted_loop = mesh::build_tube(&ring_st, 4, {}, true, true, FLAT, FLAT, 90.0)!!;
	defer twisted_loop.free();
	@assert_solid(&twisted_loop, 1);
}

fn void test_tube_x_mirror_symmetry_and_invalid_args()
{
	// 1. Diagonal A-pose right arm vs left arm with anisotropic cross-section.
	TubeStation[4] arm_r = {
		{ .pos = { 0.18, 1.42,  0.00 }, .rx = 0.065, .rz = 0.055, .roll_deg =  10.0 },
		{ .pos = { 0.36, 1.24, -0.02 }, .rx = 0.055, .rz = 0.048, .roll_deg =  15.0 },
		{ .pos = { 0.52, 1.06,  0.02 }, .rx = 0.045, .rz = 0.038, .roll_deg =  10.0 },
		{ .pos = { 0.62, 0.96,  0.03 }, .rx = 0.035, .rz = 0.028, .roll_deg =   0.0 },
	};
	TubeStation[4] arm_l;
	for (sz i = 0; i < 4; i++)
	{
		arm_l[i] = {
			.pos = { -arm_r[i].pos.x, arm_r[i].pos.y, arm_r[i].pos.z },
			.rx = arm_r[i].rx,
			.rz = arm_r[i].rz,
			.roll_deg = -arm_r[i].roll_deg,
		};
	}

	int[3] arm_segs = { 3, 5, 8 };
	foreach (s : arm_segs)
	{
		PolyMesh mr = mesh::build_tube(&arm_r, s, {}, true, false, DOME, POINT)!!;
		defer mr.free();
		PolyMesh ml = mesh::build_tube(&arm_l, s, {}, true, false, DOME, POINT)!!;
		defer ml.free();
		@assert_solid(&mr, 0);
		@assert_solid(&ml, 0);
		@assert_x_mirrored_pair(&mr, &ml, 1e-12);
	}

	// 2. Near-vertical slightly angled legs with forward knee bend (+Z fallback path).
	TubeStation[3] leg_r = {
		{ .pos = { 0.10, 0.90, 0.00 }, .rx = 0.085, .rz = 0.095 },
		{ .pos = { 0.11, 0.48, 0.03 }, .rx = 0.065, .rz = 0.072 },
		{ .pos = { 0.10, 0.06, 0.00 }, .rx = 0.050, .rz = 0.055 },
	};
	TubeStation[3] leg_l;
	for (sz i = 0; i < 3; i++)
	{
		leg_l[i] = {
			.pos = { -leg_r[i].pos.x, leg_r[i].pos.y, leg_r[i].pos.z },
			.rx = leg_r[i].rx,
			.rz = leg_r[i].rz,
		};
	}
	PolyMesh lr = mesh::build_tube(&leg_r, 8, {}, true, false, DOME, FLAT)!!;
	defer lr.free();
	PolyMesh ll = mesh::build_tube(&leg_l, 8, {}, true, false, DOME, FLAT)!!;
	defer ll.free();
	@assert_solid(&lr, 0);
	@assert_solid(&ll, 0);
	@assert_x_mirrored_pair(&lr, &ll, 1e-12);

	// 3. Invalid arguments.
	TubeStation[1] one_st = { { .pos = { 0, 0, 0 }, .rx = 0.1, .rz = 0.1 } };
	TubeStation[2] bad_r = {
		{ .pos = { 0, 0, 0 }, .rx = 0.0, .rz = 0.1 },
		{ .pos = { 0, 1, 0 }, .rx = 0.1, .rz = 0.1 },
	};
	TubeStation[2] same_pos = {
		{ .pos = { 0, 0, 0 }, .rx = 0.1, .rz = 0.1 },
		{ .pos = { 0, 0, 0 }, .rx = 0.2, .rz = 0.2 },
	};
	TubeStation[2] nan_st = {
		{ .pos = { 0, 0, 0 }, .rx = 0.1, .rz = 0.1 },
		{ .pos = { double::nan, 1, 0 }, .rx = 0.1, .rz = 0.1 },
	};
	test::@error(mesh::build_tube(&one_st), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::build_tube(&bad_r), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::build_tube(&same_pos), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::build_tube(&nan_st), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::build_tube(leg_r[:2], 8, {}, true, true), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::build_tube(&leg_r, 2), mesh::INVALID_BUILDER_ARGS);
	test::@error(mesh::build_tube(&leg_r, 65), mesh::INVALID_BUILDER_ARGS);
}

// --- 1b. `build_loft` / `build_loft_2d` upgrade tests ---

fn void test_loft_align_false_and_cap_modes()
{
	// Construct two 4-point rings rotated by 90 degrees in index order:
	// `align = true` cyclically shifts ring 1 by 1 so quads stay vertical,
	// whereas `align = false` preserves exact index-to-index correspondence (0->0, 1->1, ...).
	Vec2d[4] r0 = { {  1.0,  0.2 }, { -0.2,  1.0 }, { -1.0, -0.2 }, {  0.2, -1.0 } };
	Vec2d[4] r1 = { { -0.2,  1.0 }, { -1.0, -0.2 }, {  0.2, -1.0 }, {  1.0,  0.2 } };
	double[2] hs = { 0.0, 1.0 };
	Vec2d[][2] profs = { &r0, &r1 };

	PolyMesh aligned = mesh::build_loft_2d(&hs, &profs, Axis.Y, true, mem, align: true)!!;
	defer aligned.free();
	@assert_solid(&aligned, 0);

	PolyMesh exact = mesh::build_loft_2d(&hs, &profs, Axis.Y, true, mem, align: false)!!;
	defer exact.free();
	@assert_solid(&exact, 0);

	// In `exact`, vertex 0 is `(1.0, 0, 0.2)` and vertex 4 is `(-0.2, 1, 1.0)` directly paired in quad 0.
	test::eq_approx(exact.verts[0].x,  1.0, delta: 1e-12);
	test::eq_approx(exact.verts[0].z,  0.2, delta: 1e-12);
	test::eq_approx(exact.verts[4].x, -0.2, delta: 1e-12);
	test::eq_approx(exact.verts[4].z,  1.0, delta: 1e-12);
	// In `aligned`, vertex 4 was shifted back to match vertex 0 `(1.0, 1, 0.2)`.
	test::eq_approx(aligned.verts[4].x, 1.0, delta: 1e-12);
	test::eq_approx(aligned.verts[4].z, 0.2, delta: 1e-12);

	// Test DOME, POINT, and mixed endcaps on both 2D and 3D lofts.
	Vec2d[6] hex_bot = {
		{  0.4,  0.0 }, {  0.2,  0.35 }, { -0.2,  0.35 },
		{ -0.4,  0.0 }, { -0.2, -0.35 }, {  0.2, -0.35 },
	};
	Vec2d[6] hex_top = {
		{  0.25,  0.0 }, {  0.12,  0.22 }, { -0.12,  0.22 },
		{ -0.25,  0.0 }, { -0.12, -0.22 }, {  0.12, -0.22 },
	};
	Vec2d[][2] hex_profs = { &hex_bot, &hex_top };

	PolyMesh loft_dome = mesh::build_loft_2d(&hs, &hex_profs, Axis.Y, true, mem, align: false, cap_start: DOME, cap_end: DOME)!!;
	defer loft_dome.free();
	@assert_solid(&loft_dome, 0);
	test::lt(loft_dome.aabb().min.y, -0.30);
	test::gt(loft_dome.aabb().max.y,  1.20);

	PolyMesh loft_point = mesh::build_loft_2d(&hs, &hex_profs, Axis.Y, true, mem, align: false, cap_start: FLAT, cap_end: POINT)!!;
	defer loft_point.free();
	@assert_solid(&loft_point, 0);
	test::eq_approx(loft_point.aabb().min.y, 0.0, delta: 1e-9);
	test::gt(loft_point.aabb().max.y, 1.15);
	@assert_self_x_symmetric(&loft_point, 1e-12);
}

// --- 1c. Per-face shading preservation & triangulation tests ---

fn void test_per_face_shading_merge_and_triangulate()
{
	PolyMesh sph = mesh::prim_sphere(0.5, 16, 10)!!;
	defer sph.free();
	sph.set_smooth(60.0f);

	PolyMesh bx = mesh::prim_box(0.6, 0.6, 0.6)!!;
	defer bx.free();
	mesh::op_move(&bx, 1.5, 0.0, 0.0);
	bx.set_flat();

	// Test BOTH merge orders: [sphere, box] and [box, sphere].
	PolyMesh[2] order_a = { sph, bx };
	PolyMesh[2] order_b = { bx, sph };
	PolyMesh[][2] orders = { &order_a, &order_b };

	foreach (parts : orders)
	{
		PolyMesh merged = mesh::op_merge(parts);
		defer merged.free();

		TriMesh tm = merged.triangulate(mem);
		defer tm.free();

		Vec3f piv = kmath::vec3d_to_f(merged.pivot);
		sz sph_tris = 0;
		sz box_tris = 0;
		sz tri_count = tm.indices.len() / 3;
		for (sz ti = 0; ti < tri_count; ti++)
		{
			uint i0 = tm.indices[ti * 3];
			uint i1 = tm.indices[ti * 3 + 1];
			uint i2 = tm.indices[ti * 3 + 2];
			Vec3f centroid = (tm.positions[i0] + tm.positions[i1] + tm.positions[i2]) / 3.0f + piv;
			Vec3f gn = @tri_geom_normal(&tm, ti);

			if (centroid.x < 0.75f)
			{
				// Sphere triangle: smooth radial normals match normalized world position.
				sph_tris++;
				uint[3] vids = { i0, i1, i2 };
				foreach (vi : vids)
				{
					Vec3f radial = kmath::vec3f_safe_norm(tm.positions[vi] + piv);
					test::gt(tm.normals[vi].dot(radial), 0.98f);
				}
			}
			else
			{
				// Box triangle: exact flat face normal on all 3 corners.
				box_tris++;
				test::gt(tm.normals[i0].dot(gn), 0.9999f);
				test::gt(tm.normals[i1].dot(gn), 0.9999f);
				test::gt(tm.normals[i2].dot(gn), 0.9999f);
			}
		}
		test::gt(sph_tris, (sz)0);
		test::eq(box_tris, (sz)12);
	}
}

fn void test_per_face_shading_cylinder_caps_and_mixed_smooth_angles()
{
	// 1. Cylinder with flat top/bottom caps and smooth(60) sides: no normal bleed across rim!
	PolyMesh c = mesh::prim_cyl(0.5, 1.0, 16)!!;
	defer c.free();
	mesh::op_set_faces_smooth(&c, { .kind = SIDES }, 60.0f);
	mesh::op_set_faces_flat(&c, { .kind = TOP });
	mesh::op_set_faces_flat(&c, { .kind = BOTTOM });

	TriMesh tm = c.triangulate(mem);
	defer tm.free();

	sz tri_count = tm.indices.len() / 3;
	for (sz ti = 0; ti < tri_count; ti++)
	{
		uint i0 = tm.indices[ti * 3];
		uint i1 = tm.indices[ti * 3 + 1];
		uint i2 = tm.indices[ti * 3 + 2];
		Vec3f gn = @tri_geom_normal(&tm, ti);
		uint[3] vids = { i0, i1, i2 };
		if (math::abs(gn.y) > 0.9f)
		{
			// Cap triangle: strictly vertical normal.
			foreach (vi : vids) test::gt(math::abs(tm.normals[vi].y), 0.9999f);
		}
		else
		{
			// Side triangle: strictly horizontal smooth radial normal (zero Y bleed from caps).
			foreach (vi : vids)
			{
				Vec3f p = tm.positions[vi];
				Vec3f rad_xz = kmath::vec3f_safe_norm({ p.x, 0.0f, p.z });
				test::lt(math::abs(tm.normals[vi].y), 1e-4f);
				test::gt(tm.normals[vi].dot(rad_xz), 0.999f);
			}
		}
	}

	// 2. Adjacent smooth faces with different crease angles (25 deg vs 60 deg) on a 10-sided
	// prism (36 deg dihedral between sides): boundary uses min(25, 60) = 25 -> stays crisp!
	PolyMesh p10 = mesh::prim_cyl(0.5, 1.0, 10)!!;
	defer p10.free();
	// Side faces 0..4 get smooth(60), side faces 5..9 get smooth(25), caps get flat.
	sz[5] hi_faces = { 0, 1, 2, 3, 4 };
	sz[5] lo_faces = { 5, 6, 7, 8, 9 };
	p10.set_smooth_faces(&hi_faces, 60.0f);
	p10.set_smooth_faces(&lo_faces, 25.0f);
	mesh::op_set_faces_flat(&p10, { .kind = TOP });
	mesh::op_set_faces_flat(&p10, { .kind = BOTTOM });

	TriMesh ptm = p10.triangulate(mem);
	defer ptm.free();

	// Every face in lo_faces (25 deg < 36 deg) must have exact flat geometric normals (no bleed from hi_faces!).
	Vec3f n_face5 = kmath::vec3d_to_f(p10.face_normal(5));
	bool checked_face5 = false;
	for (sz ti = 0; ti < ptm.indices.len() / 3; ti++)
	{
		Vec3f gn = @tri_geom_normal(&ptm, ti);
		if (gn.dot(n_face5) > 0.999f)
		{
			checked_face5 = true;
			test::gt(ptm.normals[ptm.indices[ti * 3]].dot(n_face5), 0.9999f);
			test::gt(ptm.normals[ptm.indices[ti * 3 + 1]].dot(n_face5), 0.9999f);
			test::gt(ptm.normals[ptm.indices[ti * 3 + 2]].dot(n_face5), 0.9999f);
		}
	}
	test::eq(checked_face5, true);
}

fn void test_per_face_shading_survives_all_mesh_ops()
{
	// Base mesh: box with top = FLAT, sides/bottom = SMOOTH(55).
	PolyMesh base = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer base.free();
	base.set_smooth(55.0f);
	mesh::op_set_faces_flat(&base, { .kind = TOP });

	// 1. mirror (shifted to +X so seam weld runs too)
	PolyMesh shifted = base.clone(mem);
	defer shifted.free();
	mesh::op_move(&shifted, 0.5, 0.0, 0.0);
	PolyMesh mir = mesh::op_mirror(&shifted, Axis.X, true, true);
	defer mir.free();
	sz mir_flat = 0;
	sz mir_smooth = 0;
	foreach (f : mir.faces)
	{
		if (f.smooth_mode == FLAT) mir_flat++;
		if (f.smooth_mode == SMOOTH && math::abs(f.smooth_angle_deg - 55.0f) < 0.01f) mir_smooth++;
	}
	test::gt(mir_flat, (sz)0);
	test::gt(mir_smooth, (sz)0);

	// 2. subsurf
	PolyMesh sub = mesh::op_subsurf(&base, 1)!!;
	defer sub.free();
	sz sub_flat = 0;
	sz sub_smooth = 0;
	foreach (f : sub.faces)
	{
		if (f.smooth_mode == FLAT) sub_flat++;
		if (f.smooth_mode == SMOOTH && math::abs(f.smooth_angle_deg - 55.0f) < 0.01f) sub_smooth++;
	}
	test::eq(sub_flat, (sz)4);
	test::eq(sub_smooth, (sz)20);

	// 3. linear subdivide
	PolyMesh lin = mesh::op_subdivide_linear(&base, 1)!!;
	defer lin.free();
	sz lin_flat = 0;
	sz lin_smooth = 0;
	foreach (f : lin.faces)
	{
		if (f.smooth_mode == FLAT) lin_flat++;
		if (f.smooth_mode == SMOOTH) lin_smooth++;
	}
	test::eq(lin_flat, (sz)4);
	test::eq(lin_smooth, (sz)20);

	// 4. bevel (chamfer segs=1 and fillet segs=2)
	PolyMesh bev1 = mesh::op_bevel_edges(&base, { .kind = ALL }, 0.1, 1)!!;
	defer bev1.free();
	PolyMesh bev2 = mesh::op_bevel_edges(&base, { .kind = ALL }, 0.1, 2)!!;
	defer bev2.free();
	sz b1_flat = 0;
	sz b1_smooth = 0;
	foreach (f : bev1.faces)
	{
		if (f.smooth_mode == FLAT) b1_flat++;
		if (f.smooth_mode == SMOOTH) b1_smooth++;
	}
	test::gt(b1_flat, (sz)0);
	test::gt(b1_smooth, (sz)0);
	sz b2_flat = 0;
	sz b2_smooth = 0;
	foreach (f : bev2.faces)
	{
		if (f.smooth_mode == FLAT) b2_flat++;
		if (f.smooth_mode == SMOOTH) b2_smooth++;
	}
	test::gt(b2_flat, (sz)0);
	test::gt(b2_smooth, (sz)0);

	// 5. extrude, inset, shell, bisect
	PolyMesh ext = mesh::op_extrude_faces(&base, { .kind = TOP }, 0.3)!!;
	defer ext.free();
	sz ext_flat = 0;
	sz ext_smooth = 0;
	foreach (f : ext.faces)
	{
		if (f.smooth_mode == FLAT) ext_flat++;
		if (f.smooth_mode == SMOOTH) ext_smooth++;
	}
	test::eq(ext_flat, (sz)5);   // top + 4 extruded walls inherit top's FLAT
	test::eq(ext_smooth, (sz)5); // original 4 sides + bottom keep SMOOTH

	PolyMesh ins = mesh::op_inset_faces(&base, { .kind = TOP }, 0.1, -0.05)!!;
	defer ins.free();
	sz ins_flat = 0;
	foreach (f : ins.faces) if (f.smooth_mode == FLAT) ins_flat++;
	test::eq(ins_flat, (sz)5);

	PolyMesh shl = mesh::op_shell(&base, 0.08, { .kind = FRONT }, true)!!;
	defer shl.free();
	sz shl_flat = 0;
	sz shl_smooth = 0;
	foreach (f : shl.faces)
	{
		if (f.smooth_mode == FLAT) shl_flat++;
		if (f.smooth_mode == SMOOTH) shl_smooth++;
	}
	test::gt(shl_flat, (sz)0);
	test::gt(shl_smooth, (sz)0);

	PolyMesh bis = mesh::op_bisect(&base, { 1, 0, 0 }, 0.0, false, true)!!;
	defer bis.free();
	sz bis_flat = 0;
	sz bis_smooth = 0;
	foreach (f : bis.faces)
	{
		if (f.smooth_mode == FLAT) bis_flat++;
		if (f.smooth_mode == SMOOTH) bis_smooth++;
	}
	test::gt(bis_flat, (sz)0);
	test::gt(bis_smooth, (sz)0);

	// 6. boolean union (with coplanar merge enabled) preserves both parts' shading
	PolyMesh other = mesh::prim_box(0.6, 0.6, 0.6)!!;
	defer other.free();
	mesh::op_move(&other, 0.4, 0.0, 0.0);
	other.set_flat();
	PolyMesh uni = mesh::op_boolean(&base, &other, UNION)!!;
	defer uni.free();
	sz uni_flat = 0;
	sz uni_smooth = 0;
	foreach (f : uni.faces)
	{
		if (f.smooth_mode == FLAT) uni_flat++;
		if (f.smooth_mode == SMOOTH && math::abs(f.smooth_angle_deg - 55.0f) < 0.01f) uni_smooth++;
	}
	test::gt(uni_flat, (sz)0);
	test::gt(uni_smooth, (sz)0);

	// 7. decimate preserves per-face shading on surviving triangles
	PolyMesh sph = mesh::prim_sphere(0.6, 20, 12)!!;
	defer sph.free();
	sph.set_smooth(60.0f);
	mesh::op_set_faces_flat(&sph, { .kind = TOP });
	PolyMesh dec = mesh::op_decimate(&sph, { .ratio = 0.5 })!!;
	defer dec.free();
	sz dec_flat = 0;
	sz dec_smooth = 0;
	foreach (f : dec.faces)
	{
		if (f.smooth_mode == FLAT) dec_flat++;
		if (f.smooth_mode == SMOOTH && math::abs(f.smooth_angle_deg - 60.0f) < 0.01f) dec_smooth++;
	}
	test::gt(dec_flat, (sz)0);
	test::gt(dec_smooth, (sz)0);

	// 8. cull_contacts preserves per-face shading on remaining faces
	PolyMesh occl = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer occl.free();
	mesh::op_move(&occl, 0.0, -1.0, 0.0);
	PolyMesh culled = base.clone(mem);
	defer culled.free();
	PolyMesh*[1] occls = { &occl };
	CullStats cstats = mesh::cull_contact_faces(&culled, &occls);
	test::eq(cstats.faces_culled, (sz)1); // bottom face culled
	sz culled_flat = 0;
	sz culled_smooth = 0;
	foreach (f : culled.faces)
	{
		if (f.smooth_mode == FLAT) culled_flat++;
		if (f.smooth_mode == SMOOTH) culled_smooth++;
	}
	test::eq(culled_flat, (sz)1);
	test::eq(culled_smooth, (sz)4);
}

// --- `.kiln` Evaluator end-to-end tests ---

fn void test_eval_tube_loft_and_per_face_shading()
{
	String script = `
		arm_r = tube([
			((0.2, 1.2, 0.0), (0.06, 0.05)),
			((0.45, 1.1, -0.02), (0.05, 0.04), 10),
			((0.7, 1.0, 0.02), 0.035, 0)
		], segs=8, cap_start="dome", cap_end="point")

		horn = tube([
			(0.0, 0.0, 0.0, 0.08),
			(0.0, 0.15, 0.04, 0.05),
			(0.0, 0.30, 0.02, 0.02)
		], segs=6, cap_start="flat", cap_end="point", twist=20)

		wedge_lock = tube(
			[((0, 0.4, 0), (0.06, 0.03)), ((0, 0.1, 0.05), (0.03, 0.015))],
			profile=[(1, 0), (0, 1), (-1, 0), (0, -0.6)],
			cap_start="flat", cap_end="point"
		)

		ring = tube([
			((0.4, 0, 0), 0.05),
			((0, 0, 0.4), 0.07),
			((-0.4, 0, 0), 0.05),
			((0, 0, -0.4), 0.07)
		], segs=6, closed_loop=true)

		head_cage = loft([
			(0.0, [(0.1, 0), (0, 0.1), (-0.1, 0), (0, -0.1)]),
			(0.2, [(0.15, 0), (0, 0.15), (-0.15, 0), (0, -0.15)])
		], align=false, cap="dome")

		char_mesh = merge(
			sphere(0.3, segs=16, rings=10) | smooth(60),
			box(0.4, 0.4, 0.4) | move(1.0, 0, 0) | flat()
		)

		drum = cyl(0.3, 0.8, segs=16) | smooth(60, faces=sides) | flat(faces=top) | flat(faces=bottom)
	`;

	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "script failed: %s", res.error);

	String[7] parts = { "arm_r", "horn", "wedge_lock", "ring", "head_cage", "char_mesh", "drum" };
	foreach (name : parts)
	{
		ScenePart* p = ev.scene.find_part(name)!!;
		int genus = name == "ring" ? 1 : 0;
		@assert_solid(&p.mesh, genus);
	}

	// Verify `char_mesh` preserved smooth(60) on sphere faces and flat on box faces.
	ScenePart* cm = ev.scene.find_part("char_mesh")!!;
	sz cm_smooth = 0;
	sz cm_flat = 0;
	foreach (f : cm.mesh.faces)
	{
		if (f.smooth_mode == SMOOTH && math::abs(f.smooth_angle_deg - 60.0f) < 0.01f) cm_smooth++;
		if (f.smooth_mode == FLAT) cm_flat++;
	}
	test::gt(cm_smooth, (sz)0);
	test::eq(cm_flat, (sz)6);

	// Verify `drum` has 2 FLAT cap faces and 16 SMOOTH(60) side faces.
	ScenePart* dr = ev.scene.find_part("drum")!!;
	sz dr_smooth = 0;
	sz dr_flat = 0;
	foreach (f : dr.mesh.faces)
	{
		if (f.smooth_mode == SMOOTH && math::abs(f.smooth_angle_deg - 60.0f) < 0.01f) dr_smooth++;
		if (f.smooth_mode == FLAT) dr_flat++;
	}
	test::eq(dr_flat, (sz)2);
	test::eq(dr_smooth, (sz)16);

	// Global `flat()` combined with explicit per-part `smooth(50)` in `merge(...)`.
	Evaluator ev2;
	ev2.init(mem);
	defer ev2.free();
	EvalResult r2 = ev2.eval(`
		flat()
		combo = merge(sphere(0.3, segs=12, rings=8) | smooth(50), box(0.3) | move(1, 0, 0))
	`);
	defer r2.free();
	assert(r2.ok, "combo failed: %s", r2.error);
	ScenePart* combo = ev2.scene.find_part("combo")!!;
	sz combo_flat = 0;
	sz combo_smooth = 0;
	for (sz fi = 0; fi < combo.mesh.faces.len(); fi++)
	{
		if (combo.mesh.face_is_smooth(fi))
		{
			combo_smooth++;
		}
		else
		{
			combo_flat++;
		}
	}
	test::eq(combo_flat, (sz)6);
	test::gt(combo_smooth, (sz)0);

	// Error cases roll back cleanly.
	String[4] bad_scripts = {
		`x = tube([((0, 0, 0), 0.1)])`,
		`x = tube([((0, 0, 0), 0.1), ((0, 1, 0), 0.1)], cap="bogus")`,
		`flat(faces=top)`,
		`smooth(faces=sides)`,
	};
	foreach (bad : bad_scripts)
	{
		Evaluator ev_bad;
		ev_bad.init(mem);
		defer ev_bad.free();
		EvalResult rb = ev_bad.eval(bad);
		defer rb.free();
		test::eq(rb.ok, false);
	}
}

// --- Zero memory leaks under TrackingAllocator ---

fn void test_phase1_tracking_allocator_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		TubeStation[3] sts = {
			{ .pos = { 0, 0, 0 }, .rx = 0.15, .rz = 0.12 },
			{ .pos = { 0.1, 0.5, 0.05 }, .rx = 0.12, .rz = 0.10, .roll_deg = 15.0 },
			{ .pos = { 0.2, 1.0, 0.0 }, .rx = 0.08, .rz = 0.08 },
		};
		PolyMesh t1 = mesh::build_tube(&sts, 8, {}, true, false, DOME, POINT, 30.0, &tracker)!!;
		defer t1.free();
		t1.set_smooth(55.0f);

		PolyMesh t2 = mesh::prim_box(0.4, 0.4, 0.4, &tracker)!!;
		defer t2.free();
		mesh::op_move(&t2, 1.0, 0.0, 0.0);
		t2.set_flat();

		PolyMesh[2] parts = { t1, t2 };
		PolyMesh merged = mesh::op_merge(&parts, &tracker);
		defer merged.free();

		PolyMesh dec = mesh::op_decimate(&merged, { .ratio = 0.6 }, &tracker)!!;
		defer dec.free();

		TriMesh tm = dec.triangulate(&tracker);
		defer tm.free();

		// Error path frees partial allocations cleanly.
		test::@error(mesh::build_tube(sts[:1], 8, {}, true, false, FLAT, FLAT, 0.0, &tracker), mesh::INVALID_BUILDER_ARGS);
	}

	test::eq(tracker.allocated(), (sz)0);
}
