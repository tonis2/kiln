module kiln_deform_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

fn void test_subdivide_linear()
{
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer cube.free();
	cube.smooth_shading = false;
	cube.smooth_angle_deg = 25.0f;
	cube.pivot = { 0.1, 0.2, 0.3 };
	for (sz i = 0; i < cube.faces.len(); i++) cube.faces[i].material = (MatId)(i % 3);
	cube.uvs.clear();
	cube.uvs_auto = false;
	for (sz i = 0; i < cube.face_verts.len(); i++) cube.uvs.push({ (float)(i % 4) * 0.25f, 0.5f });

	sz[4] expected_faces = { 6, 24, 96, 384 };
	sz[4] expected_verts = { 8, 26, 98, 386 };
	sz[4] expected_edges = { 12, 48, 192, 768 };

	for (int s = 0; s <= 3; s++)
	{
		PolyMesh sub = mesh::op_subdivide_linear(&cube, s)!!;
		defer sub.free();

		MeshInvariants inv = mesh::check_invariants(&sub);
		test::eq(inv.ok, true);
		test::eq(inv.watertight, true);
		test::eq(inv.consistent_winding, true);
		test::eq(inv.genus, 0);
		test::eq(inv.faces, expected_faces[s]);
		test::eq(inv.verts, expected_verts[s]);
		test::eq(inv.edges, expected_edges[s]);
		test::eq_approx(inv.volume, 1.0, delta: 1e-9);
		test::eq_approx(inv.surface_area, 6.0, delta: 1e-9);

		test::eq(sub.smooth_shading, false);
		test::eq_approx(sub.smooth_angle_deg, 25.0f, delta: 1e-6);
		test::eq_approx(sub.pivot.x, 0.1, delta: 1e-9);
		test::eq_approx(sub.pivot.y, 0.2, delta: 1e-9);
		test::eq_approx(sub.pivot.z, 0.3, delta: 1e-9);
		test::eq(sub.uvs.len(), sub.face_verts.len());

		// Materials from each original face survive on all derived sub-quads.
		sz[3] mat_counts = { 0, 0, 0 };
		foreach (f : sub.faces) mat_counts[(sz)f.material]++;
		test::eq(mat_counts[0], expected_faces[s] / 3);
		test::eq(mat_counts[1], expected_faces[s] / 3);
		test::eq(mat_counts[2], expected_faces[s] / 3);
	}

	// N-gon caps on a cylinder also subdivide cleanly into watertight quads.
	PolyMesh cyl = mesh::prim_cyl(0.5, 2.0, 12)!!;
	defer cyl.free();
	MeshInvariants inv_cyl0 = mesh::check_invariants(&cyl);

	PolyMesh cyl_sub = mesh::op_subdivide_linear(&cyl, 1)!!;
	defer cyl_sub.free();
	MeshInvariants inv_cyl1 = mesh::check_invariants(&cyl_sub);
	test::eq(inv_cyl1.ok, true);
	test::eq(inv_cyl1.watertight, true);
	test::eq(inv_cyl1.genus, 0);
	test::eq_approx(inv_cyl1.volume, inv_cyl0.volume, delta: 1e-9);

	// Invalid subdivision counts and face safety cap (> 200_000 faces).
	test::@error(mesh::op_subdivide_linear(&cube, -1), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_subdivide_linear(&cube, 5), mesh::INVALID_DEFORM_ARGS);

	PolyMesh dense = mesh::prim_sphere(1.0, 64, 32)!!;
	defer dense.free();
	test::@error(mesh::op_subdivide_linear(&dense, 4), mesh::INVALID_DEFORM_ARGS);
}

fn void test_deform_bend()
{
	PolyMesh beam = mesh::prim_box(0.2, 2.0, 0.2)!!;
	defer beam.free();
	beam.set_material(2);
	beam.smooth_shading = false;

	PolyMesh bent = mesh::op_deform_bend(&beam, axis: Y, bend_dir: X, angle_deg: 90.0, subdivs: 2)!!;
	defer bent.free();

	MeshInvariants inv = mesh::check_invariants(&bent);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.genus, 0);
	test::eq(bent.smooth_shading, false);
	test::eq(bent.faces[0].material, (MatId)2);

	// Centerline arc length = 2.0, angle = pi/2 => R = 4/pi.
	// Ends bend toward +X and Y extent contracts to ~2 * R * sin(pi/4).
	double r = 2.0 / math::HALF_PI;
	double expected_end_x = r * (1.0 - math::cos(math::PI * 0.25));
	double expected_end_y = r * math::sin(math::PI * 0.25);

	// Find a centerline vertex on the original bottom/top face (x=0, z=0 -> bent end).
	bool found_top_center = false;
	bool found_mid_origin = false;
	foreach (v : bent.verts)
	{
		if (math::abs(v.z) < 1e-9 && math::abs(v.y - expected_end_y) < 1e-5 && math::abs(v.x - expected_end_x) < 1e-5)
		{
			found_top_center = true;
		}
		if (math::abs(v.y) < 1e-9 && math::abs(v.x) < 1e-9)
		{
			found_mid_origin = true;
		}
	}
	test::eq(found_top_center, true);
	test::eq(found_mid_origin, true);
	test::gt(inv.bounds.max.x, 0.35);

	// Negative bend angle bends toward -X.
	PolyMesh bent_neg = mesh::op_deform_bend(&beam, axis: Y, bend_dir: X, angle_deg: -90.0, subdivs: 2)!!;
	defer bent_neg.free();
	MeshInvariants inv_neg = mesh::check_invariants(&bent_neg);
	test::eq(inv_neg.ok, true);
	test::lt(inv_neg.bounds.min.x, -0.35);

	// Near-zero and very small bend angles stay accurate and watertight.
	PolyMesh flat = mesh::op_deform_bend(&beam, axis: Y, bend_dir: X, angle_deg: 0.0, subdivs: 1)!!;
	defer flat.free();
	MeshInvariants inv_flat = mesh::check_invariants(&flat);
	test::eq(inv_flat.ok, true);
	test::eq_approx(inv_flat.volume, 0.08, delta: 1e-9);

	PolyMesh tiny_bend = mesh::op_deform_bend(&beam, axis: Y, bend_dir: X, angle_deg: 1e-5, subdivs: 1)!!;
	defer tiny_bend.free();
	MeshInvariants inv_tiny = mesh::check_invariants(&tiny_bend);
	test::eq(inv_tiny.ok, true);
	test::eq_approx(inv_tiny.volume, 0.08, delta: 1e-7);

	// Bending a cylinder along Z toward Y stays watertight.
	PolyMesh cyl = mesh::prim_cyl(0.15, 2.0, 12, Z)!!;
	defer cyl.free();
	PolyMesh bent_cyl = mesh::op_deform_bend(&cyl, axis: Z, bend_dir: Y, angle_deg: 75.0, subdivs: 1)!!;
	defer bent_cyl.free();
	MeshInvariants inv_cyl = mesh::check_invariants(&bent_cyl);
	test::eq(inv_cyl.ok, true);
	test::gt(inv_cyl.bounds.max.y, 0.25);

	// Invalid arguments.
	test::@error(mesh::op_deform_bend(&beam, axis: Y, bend_dir: Y, angle_deg: 90.0), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_bend(&beam, axis: X, bend_dir: X, angle_deg: 45.0), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_bend(&beam, axis: Z, bend_dir: Z, angle_deg: 45.0), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_bend(&beam, axis: Y, bend_dir: X, angle_deg: double::nan), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_bend(&beam, axis: Y, bend_dir: X, angle_deg: double::inf), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_bend(&beam, axis: Y, bend_dir: X, angle_deg: 90.0, subdivs: -1), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_bend(&beam, axis: Y, bend_dir: X, angle_deg: 90.0, subdivs: 5), mesh::INVALID_DEFORM_ARGS);
}

fn void test_deform_twist()
{
	PolyMesh bar = mesh::prim_box(0.5, 2.0, 0.5)!!;
	defer bar.free();

	PolyMesh twisted = mesh::op_deform_twist(&bar, axis: Y, angle_deg: 90.0, subdivs: 2)!!;
	defer twisted.free();

	MeshInvariants inv = mesh::check_invariants(&twisted);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.genus, 0);

	// Original top corner (0.25, 1.0, 0.25) rotates by +45 deg around +Y => (0.25*sqrt(2), 1.0, 0.0).
	double diag_half = 0.25 * math::sqrt(2.0);
	bool found_top_rotated = false;
	bool found_bot_rotated = false;
	foreach (v : twisted.verts)
	{
		if (math::abs(v.y - 1.0) < 1e-9 && math::abs(v.x - diag_half) < 1e-5 && math::abs(v.z) < 1e-5)
		{
			found_top_rotated = true;
		}
		// Original bottom corner (0.25, -1.0, 0.25) rotates by -45 deg around +Y => (0.0, -1.0, 0.25*sqrt(2)).
		if (math::abs(v.y + 1.0) < 1e-9 && math::abs(v.x) < 1e-5 && math::abs(v.z - diag_half) < 1e-5)
		{
			found_bot_rotated = true;
		}
	}
	test::eq(found_top_rotated, true);
	test::eq(found_bot_rotated, true);
	test::eq_approx(inv.bounds.min.y, -1.0, delta: 1e-9);
	test::eq_approx(inv.bounds.max.y,  1.0, delta: 1e-9);

	// Twist along X and Z on a box stays watertight.
	PolyMesh twist_x = mesh::op_deform_twist(&bar, axis: X, angle_deg: 60.0, subdivs: 1)!!;
	defer twist_x.free();
	test::eq(mesh::check_invariants(&twist_x).ok, true);

	PolyMesh twist_z = mesh::op_deform_twist(&bar, axis: Z, angle_deg: -60.0, subdivs: 1)!!;
	defer twist_z.free();
	test::eq(mesh::check_invariants(&twist_z).ok, true);

	// Invalid arguments.
	test::@error(mesh::op_deform_twist(&bar, axis: Y, angle_deg: double::nan), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_twist(&bar, axis: Y, angle_deg: double::inf), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_twist(&bar, axis: Y, angle_deg: 90.0, subdivs: 5), mesh::INVALID_DEFORM_ARGS);
}

fn void test_deform_taper()
{
	PolyMesh box = mesh::prim_box(2.0, 3.0, 2.0)!!;
	defer box.free();

	double factor = 0.5;
	PolyMesh tapered = mesh::op_deform_taper(&box, axis: Y, factor: factor, subdivs: 1)!!;
	defer tapered.free();

	MeshInvariants inv = mesh::check_invariants(&tapered);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.genus, 0);

	// Verify exact bottom width (2.0) and top width (factor * 2.0 = 1.0).
	double bot_min_x = double::max;
	double bot_max_x = -double::max;
	double top_min_x = double::max;
	double top_max_x = -double::max;
	double top_min_z = double::max;
	double top_max_z = -double::max;

	foreach (v : tapered.verts)
	{
		if (math::abs(v.y - (-1.5)) < 1e-9)
		{
			if (v.x < bot_min_x) bot_min_x = v.x;
			if (v.x > bot_max_x) bot_max_x = v.x;
		}
		if (math::abs(v.y - 1.5) < 1e-9)
		{
			if (v.x < top_min_x) top_min_x = v.x;
			if (v.x > top_max_x) top_max_x = v.x;
			if (v.z < top_min_z) top_min_z = v.z;
			if (v.z > top_max_z) top_max_z = v.z;
		}
	}

	double bot_width = bot_max_x - bot_min_x;
	double top_width = top_max_x - top_min_x;
	double top_depth = top_max_z - top_min_z;
	test::eq_approx(bot_width, 2.0, delta: 1e-5);
	test::eq_approx(top_width, factor * bot_width, delta: 1e-5);
	test::eq_approx(top_depth, factor * bot_width, delta: 1e-5);

	// Frustum volume = (H / 3) * W * D * (1 + f + f^2) = 1.0 * 4.0 * 1.75 = 7.0.
	test::eq_approx(inv.volume, 7.0, delta: 1e-5);

	// Tapering a cylinder along X with factor > 1 flares outward cleanly.
	PolyMesh cyl = mesh::prim_cyl(0.5, 2.0, 16, X)!!;
	defer cyl.free();
	PolyMesh flared = mesh::op_deform_taper(&cyl, axis: X, factor: 2.0, subdivs: 1)!!;
	defer flared.free();
	MeshInvariants inv_f = mesh::check_invariants(&flared);
	test::eq(inv_f.ok, true);
	test::eq_approx(inv_f.bounds.size().y, 2.0, delta: 1e-5);

	// Invalid arguments.
	test::@error(mesh::op_deform_taper(&box, axis: Y, factor: 0.0), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_taper(&box, axis: Y, factor: -0.5), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_taper(&box, axis: Y, factor: double::nan), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_taper(&box, axis: Y, factor: double::inf), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_taper(&box, axis: Y, factor: 0.5, subdivs: -1), mesh::INVALID_DEFORM_ARGS);
}

fn void test_deform_bulge()
{
	PolyMesh box = mesh::prim_box(1.0, 2.0, 1.0)!!;
	defer box.free();

	PolyMesh bulged = mesh::op_deform_bulge(&box, axis: Y, amount: 0.5, subdivs: 2)!!;
	defer bulged.free();

	MeshInvariants inv = mesh::check_invariants(&bulged);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.genus, 0);

	double end_max_x = 0.0;
	double mid_max_x = 0.0;
	foreach (v : bulged.verts)
	{
		if (math::abs(v.y - 1.0) < 1e-9 || math::abs(v.y + 1.0) < 1e-9)
		{
			if (math::abs(v.x) > end_max_x) end_max_x = math::abs(v.x);
		}
		if (math::abs(v.y) < 1e-9)
		{
			if (math::abs(v.x) > mid_max_x) mid_max_x = math::abs(v.x);
		}
	}
	test::eq_approx(end_max_x, 0.5, delta: 1e-5);
	test::eq_approx(mid_max_x, 0.75, delta: 1e-5);
	test::gt(mid_max_x, end_max_x);

	// Negative amount pinches the waist of a cylinder while staying watertight.
	PolyMesh cyl = mesh::prim_cyl(0.5, 2.0, 16, Y)!!;
	defer cyl.free();
	PolyMesh pinched = mesh::op_deform_bulge(&cyl, axis: Y, amount: -0.4, subdivs: 2)!!;
	defer pinched.free();
	MeshInvariants inv_p = mesh::check_invariants(&pinched);
	test::eq(inv_p.ok, true);

	double pinch_mid_r = 0.0;
	foreach (v : pinched.verts)
	{
		if (math::abs(v.y) < 1e-9)
		{
			double r = math::sqrt(v.x * v.x + v.z * v.z);
			if (r > pinch_mid_r) pinch_mid_r = r;
		}
	}
	test::eq_approx(pinch_mid_r, 0.3, delta: 1e-5);

	// Invalid arguments.
	Vec3d bad_origin = { double::nan, 0.0, 0.0 };
	test::@error(mesh::op_deform_bulge(&box, axis: Y, amount: -0.95), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_bulge(&box, axis: Y, amount: -1.5), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_bulge(&box, axis: Y, amount: double::nan), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_bulge(&box, axis: Y, amount: double::inf), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_bulge(&box, axis: Y, amount: 0.25, origin: &bad_origin), mesh::INVALID_DEFORM_ARGS);

	// Radial origin shifts an off-center stave outward around (0, 0, 0) instead of its own AABB center.
	PolyMesh stave = mesh::prim_box(0.2, 2.0, 0.1)!!;
	defer stave.free();
	mesh::op_move(&stave, 0.0, 1.0, 0.5);

	PolyMesh stave_default = mesh::op_deform_bulge(&stave, axis: Y, amount: 0.5, subdivs: 2)!!;
	defer stave_default.free();
	Vec3d origin = { 0.0, 0.0, 0.0 };
	PolyMesh stave_radial = mesh::op_deform_bulge(&stave, axis: Y, amount: 0.5, subdivs: 2, origin: &origin)!!;
	defer stave_radial.free();

	double def_mid_max_z = 0.0;
	double rad_mid_min_z = double::max;
	double rad_mid_max_z = 0.0;
	foreach (v : stave_default.verts)
	{
		if (math::abs(v.y - 1.0) < 1e-6 && v.z > def_mid_max_z) def_mid_max_z = v.z;
	}
	foreach (v : stave_radial.verts)
	{
		if (math::abs(v.y - 1.0) < 1e-6)
		{
			if (v.z < rad_mid_min_z) rad_mid_min_z = v.z;
			if (v.z > rad_mid_max_z) rad_mid_max_z = v.z;
		}
	}
	// Around AABB center z=0.5, z in [0.45, 0.55] scales to [0.425, 0.575].
	test::eq_approx(def_mid_max_z, 0.575, delta: 1e-5);
	// Around origin z=0.0, z in [0.45, 0.55] scales to [0.675, 0.825].
	test::eq_approx(rad_mid_min_z, 0.675, delta: 1e-5);
	test::eq_approx(rad_mid_max_z, 0.825, delta: 1e-5);
}

fn void test_deform_lattice()
{
	PolyMesh box = mesh::prim_box(2.0, 3.0, 4.0)!!;
	defer box.free();

	// Identity corners match AABB [-1,1] x [-1.5,1.5] x [-2,2] => no-op.
	Vec3d[8] identity = {
		{ -1.0, -1.5, -2.0 }, // 0: min.x, min.y, min.z
		{  1.0, -1.5, -2.0 }, // 1: max.x, min.y, min.z
		{ -1.0,  1.5, -2.0 }, // 2: min.x, max.y, min.z
		{  1.0,  1.5, -2.0 }, // 3: max.x, max.y, min.z
		{ -1.0, -1.5,  2.0 }, // 4: min.x, min.y, max.z
		{  1.0, -1.5,  2.0 }, // 5: max.x, min.y, max.z
		{ -1.0,  1.5,  2.0 }, // 6: min.x, max.y, max.z
		{  1.0,  1.5,  2.0 }, // 7: max.x, max.y, max.z
	};

	PolyMesh same = mesh::op_deform_lattice(&box, identity)!!;
	defer same.free();
	test::eq(same.verts.len(), box.verts.len());
	for (sz i = 0; i < box.verts.len(); i++)
	{
		test::eq_approx(same.verts[i].x, box.verts[i].x, delta: 1e-9);
		test::eq_approx(same.verts[i].y, box.verts[i].y, delta: 1e-9);
		test::eq_approx(same.verts[i].z, box.verts[i].z, delta: 1e-9);
	}
	MeshInvariants inv_same = mesh::check_invariants(&same);
	test::eq(inv_same.ok, true);
	test::eq_approx(inv_same.volume, 24.0, delta: 1e-9);

	// Sheared & scaled top corners (+1 in X, 1.5x in X and Z on top).
	Vec3d[8] sheared = identity;
	sheared[2] = { -1.5 + 1.0, 1.5, -3.0 };
	sheared[3] = {  1.5 + 1.0, 1.5, -3.0 };
	sheared[6] = { -1.5 + 1.0, 1.5,  3.0 };
	sheared[7] = {  1.5 + 1.0, 1.5,  3.0 };

	PolyMesh def = mesh::op_deform_lattice(&box, sheared, subdivs: 1)!!;
	defer def.free();
	MeshInvariants inv_def = mesh::check_invariants(&def);
	test::eq(inv_def.ok, true);
	test::eq(inv_def.watertight, true);
	test::eq(inv_def.genus, 0);
	test::eq_approx(inv_def.bounds.max.x, 2.5, delta: 1e-5);
	test::eq_approx(inv_def.bounds.max.z, 3.0, delta: 1e-5);
	test::eq_approx(inv_def.bounds.min.z, -3.0, delta: 1e-5);

	// Mirrored lattice (swap ix=0 and ix=1) automatically flips winding so volume stays positive.
	Vec3d[8] mirrored = {
		identity[1], identity[0],
		identity[3], identity[2],
		identity[5], identity[4],
		identity[7], identity[6],
	};

	PolyMesh mir = mesh::op_deform_lattice(&box, mirrored)!!;
	defer mir.free();
	MeshInvariants inv_mir = mesh::check_invariants(&mir);
	test::eq(inv_mir.ok, true);
	test::eq(inv_mir.watertight, true);
	test::eq_approx(inv_mir.volume, 24.0, delta: 1e-9);

	// Invalid arguments.
	Vec3d[8] bad = identity;
	bad[5].y = double::nan;
	test::@error(mesh::op_deform_lattice(&box, bad), mesh::INVALID_DEFORM_ARGS);
	bad[5].y = double::inf;
	test::@error(mesh::op_deform_lattice(&box, bad), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_lattice(&box, identity, subdivs: 5), mesh::INVALID_DEFORM_ARGS);
}

fn void test_deform_curve()
{
	PolyMesh beam = mesh::prim_box(0.2, 2.0, 0.2)!!;
	defer beam.free();

	// Straight path along +Y reproduces the original box cleanly.
	Vec3d[2] straight = { { 0.0, -1.0, 0.0 }, { 0.0, 1.0, 0.0 } };
	PolyMesh straight_out = mesh::op_deform_curve(&beam, straight[..], axis: Y, subdivs: 1)!!;
	defer straight_out.free();
	MeshInvariants inv_s = mesh::check_invariants(&straight_out);
	test::eq(inv_s.ok, true);
	test::eq_approx(inv_s.volume, 0.08, delta: 1e-6);
	test::eq_approx(inv_s.bounds.min.y, -1.0, delta: 1e-6);
	test::eq_approx(inv_s.bounds.max.y,  1.0, delta: 1e-6);

	// Reversed path along -Y still keeps right-handed outward winding.
	Vec3d[2] rev_path = { { 0.0, 1.0, 0.0 }, { 0.0, -1.0, 0.0 } };
	PolyMesh rev_out = mesh::op_deform_curve(&beam, rev_path[..], axis: Y, subdivs: 1)!!;
	defer rev_out.free();
	MeshInvariants inv_rev = mesh::check_invariants(&rev_out);
	test::eq(inv_rev.ok, true);
	test::eq_approx(inv_rev.volume, 0.08, delta: 1e-6);

	// 3D curved helical path moving across X, Y, and Z.
	Vec3d[13] helix;
	for (sz i = 0; i < 13; i++)
	{
		double t = (double)i / 12.0;
		double ang = t * math::PI;
		helix[i] = { 1.2 * math::cos(ang), 2.5 * t, 1.2 * math::sin(ang) };
	}

	PolyMesh curved = mesh::op_deform_curve(&beam, helix[..], axis: Y, subdivs: 2)!!;
	defer curved.free();
	MeshInvariants inv_c = mesh::check_invariants(&curved);
	test::eq(inv_c.ok, true);
	test::eq(inv_c.watertight, true);
	test::eq(inv_c.consistent_winding, true);
	test::eq(inv_c.genus, 0);

	// Verify vertices reach near both endpoints of the 3D helix.
	double min_dist_start = double::max;
	double min_dist_end = double::max;
	foreach (v : curved.verts)
	{
		Vec3d ds = v - helix[0];
		Vec3d de = v - helix[12];
		double d0 = math::sqrt(ds.dot(ds));
		double d1 = math::sqrt(de.dot(de));
		if (d0 < min_dist_start) min_dist_start = d0;
		if (d1 < min_dist_end) min_dist_end = d1;
	}
	test::lt(min_dist_start, 0.05);
	test::lt(min_dist_end, 0.05);

	// Cylinder deformed along the same 3D path (with a duplicated control point) stays watertight.
	Vec3d[5] s_curve = {
		{ 0.0, 0.0, 0.0 },
		{ 0.0, 0.0, 0.0 },
		{ 0.6, 1.0, 0.4 },
		{ -0.4, 2.0, 1.0 },
		{ 0.2, 3.0, 1.6 },
	};
	PolyMesh cyl = mesh::prim_cyl(0.15, 2.0, 12, X)!!;
	defer cyl.free();
	PolyMesh curved_cyl = mesh::op_deform_curve(&cyl, s_curve[..], axis: X, subdivs: 1)!!;
	defer curved_cyl.free();
	test::eq(mesh::check_invariants(&curved_cyl).ok, true);

	// Invalid arguments.
	Vec3d[] empty_path = {};
	Vec3d[1] one_pt = { { 0.0, 0.0, 0.0 } };
	Vec3d[2] zero_len = { { 1.0, 2.0, 3.0 }, { 1.0, 2.0, 3.0 } };
	Vec3d[2] nan_path = { { 0.0, 0.0, 0.0 }, { double::nan, 1.0, 0.0 } };

	test::@error(mesh::op_deform_curve(&beam, empty_path), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_curve(&beam, one_pt[..]), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_curve(&beam, zero_len[..]), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_curve(&beam, nan_path[..]), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_curve(&beam, straight[..], subdivs: 5), mesh::INVALID_DEFORM_ARGS);
}

fn void test_deform_displace()
{
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer cube.free();

	PolyMesh d1 = mesh::op_deform_displace(&cube, amplitude: 0.05, scale: 2.0, octaves: 3, seed: 42, subdivs: 2)!!;
	defer d1.free();
	PolyMesh d2 = mesh::op_deform_displace(&cube, amplitude: 0.05, scale: 2.0, octaves: 3, seed: 42, subdivs: 2)!!;
	defer d2.free();
	PolyMesh d3 = mesh::op_deform_displace(&cube, amplitude: 0.05, scale: 2.0, octaves: 3, seed: 99, subdivs: 2)!!;
	defer d3.free();

	MeshInvariants inv1 = mesh::check_invariants(&d1);
	test::eq(inv1.ok, true);
	test::eq(inv1.watertight, true);
	test::eq(inv1.consistent_winding, true);
	test::eq(inv1.genus, 0);

	MeshInvariants inv3 = mesh::check_invariants(&d3);
	test::eq(inv3.ok, true);

	// Same seed => bit-exact identical vertices.
	test::eq(d1.verts.len(), d2.verts.len());
	for (sz i = 0; i < d1.verts.len(); i++)
	{
		test::eq(d1.verts[i].x, d2.verts[i].x);
		test::eq(d1.verts[i].y, d2.verts[i].y);
		test::eq(d1.verts[i].z, d2.verts[i].z);
	}

	// Different seed => visibly different vertex positions.
	double max_seed_diff = 0.0;
	for (sz i = 0; i < d1.verts.len(); i++)
	{
		Vec3d diff = d1.verts[i] - d3.verts[i];
		double dist = math::sqrt(diff.dot(diff));
		if (dist > max_seed_diff) max_seed_diff = dist;
	}
	test::gt(max_seed_diff, 1e-3);

	// Verify vertices actually moved from the base subdivided cube and stayed bounded.
	PolyMesh base_sub = mesh::op_subdivide_linear(&cube, 2)!!;
	defer base_sub.free();
	double max_disp = 0.0;
	for (sz i = 0; i < d1.verts.len(); i++)
	{
		Vec3d diff = d1.verts[i] - base_sub.verts[i];
		double dist = math::sqrt(diff.dot(diff));
		if (dist > max_disp) max_disp = dist;
	}
	test::gt(max_disp, 1e-3);
	test::le(max_disp, 0.06);

	// Zero amplitude is a no-op.
	PolyMesh zero_amp = mesh::op_deform_displace(&cube, amplitude: 0.0, scale: 2.0, octaves: 3, seed: 7, subdivs: 1)!!;
	defer zero_amp.free();
	test::eq_approx(mesh::check_invariants(&zero_amp).volume, 1.0, delta: 1e-9);

	// Cylinder displaced stays watertight.
	PolyMesh cyl = mesh::prim_cyl(0.5, 2.0, 16)!!;
	defer cyl.free();
	PolyMesh cyl_d = mesh::op_deform_displace(&cyl, amplitude: 0.03, scale: 3.0, octaves: 4, seed: 7, subdivs: 1)!!;
	defer cyl_d.free();
	test::eq(mesh::check_invariants(&cyl_d).ok, true);

	// Invalid arguments.
	test::@error(mesh::op_deform_displace(&cube, amplitude: double::nan), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_displace(&cube, scale: 0.0), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_displace(&cube, scale: -1.0), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_displace(&cube, octaves: 0), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_displace(&cube, octaves: 17), mesh::INVALID_DEFORM_ARGS);
	test::@error(mesh::op_deform_displace(&cube, subdivs: 5), mesh::INVALID_DEFORM_ARGS);
}

fn void test_deform_tracking_allocator_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		PolyMesh box = mesh::prim_box(0.5, 2.0, 0.5, &tracker)!!;
		defer box.free();

		PolyMesh sub = mesh::op_subdivide_linear(&box, 2, &tracker)!!;
		defer sub.free();

		PolyMesh bent = mesh::op_deform_bend(&box, Y, X, 90.0, 2, &tracker)!!;
		defer bent.free();

		PolyMesh twisted = mesh::op_deform_twist(&box, Y, 120.0, 2, &tracker)!!;
		defer twisted.free();

		PolyMesh tapered = mesh::op_deform_taper(&box, Y, 0.4, 1, &tracker)!!;
		defer tapered.free();

		PolyMesh bulged = mesh::op_deform_bulge(&box, Y, 0.35, 2, &tracker)!!;
		defer bulged.free();

		Vec3d[8] corners = {
			{ -0.25, -1.0, -0.25 }, {  0.25, -1.0, -0.25 },
			{ -0.35,  1.0, -0.35 }, {  0.35,  1.0, -0.35 },
			{ -0.25, -1.0,  0.25 }, {  0.25, -1.0,  0.25 },
			{ -0.35,  1.0,  0.35 }, {  0.35,  1.0,  0.35 },
		};
		PolyMesh lat = mesh::op_deform_lattice(&box, corners, 1, &tracker)!!;
		defer lat.free();

		Vec3d[3] path = { { 0.0, 0.0, 0.0 }, { 0.5, 1.0, 0.5 }, { 0.0, 2.0, 1.0 } };
		PolyMesh crv = mesh::op_deform_curve(&box, path[..], Y, 2, &tracker)!!;
		defer crv.free();

		PolyMesh dsp = mesh::op_deform_displace(&box, 0.04, 2.5, 3, 123, 2, &tracker)!!;
		defer dsp.free();

		// Exercise error paths with the tracking allocator to ensure zero leaks on failure.
		test::@error(mesh::op_deform_bend(&box, Y, Y, 90.0, 1, &tracker), mesh::INVALID_DEFORM_ARGS);
		test::@error(mesh::op_deform_taper(&box, Y, 0.0, 1, &tracker), mesh::INVALID_DEFORM_ARGS);
		test::@error(mesh::op_deform_bulge(&box, Y, -1.0, 1, &tracker), mesh::INVALID_DEFORM_ARGS);
		test::@error(mesh::op_deform_curve(&box, path[:1], Y, 1, &tracker), mesh::INVALID_DEFORM_ARGS);
		test::@error(mesh::op_deform_displace(&box, 0.05, 0.0, 3, 0, 1, &tracker), mesh::INVALID_DEFORM_ARGS);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}
