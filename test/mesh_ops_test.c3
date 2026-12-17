module kiln_mesh_ops_test @test;

import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

fn void test_prim_box()
{
	PolyMesh b = mesh::prim_box(2.0, 3.0, 4.0)!!;
	defer b.free();

	MeshInvariants inv = mesh::check_invariants(&b);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.boundary_edges, 0);
	test::eq(inv.non_manifold_edges, 0);
	test::eq(inv.verts, 8);
	test::eq(inv.faces, 6);
	test::eq(inv.edges, 12);
	test::eq(inv.genus, 0);
	test::eq_approx(inv.volume, 24.0, delta: 1e-9);
	test::eq_approx(inv.surface_area, 52.0, delta: 1e-9);
	test::eq_approx(inv.bounds.min.x, -1.0, delta: 1e-9);
	test::eq_approx(inv.bounds.max.x,  1.0, delta: 1e-9);
	test::eq_approx(inv.bounds.min.y, -1.5, delta: 1e-9);
	test::eq_approx(inv.bounds.max.y,  1.5, delta: 1e-9);
	test::eq_approx(inv.bounds.min.z, -2.0, delta: 1e-9);
	test::eq_approx(inv.bounds.max.z,  2.0, delta: 1e-9);

	test::@error(mesh::prim_box(0.0, 1.0, 1.0), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_box(1.0, -2.0, 1.0), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_box(1.0, 1.0, double::nan), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_box(double::inf, 1.0, 1.0), mesh::INVALID_PRIMITIVE_ARGS);
}

fn void test_prim_sphere()
{
	PolyMesh s = mesh::prim_sphere(1.5, 32, 24)!!;
	defer s.free();

	MeshInvariants inv = mesh::check_invariants(&s);
	test::eq(inv.ok, true);
	test::eq(inv.genus, 0);
	test::eq(inv.verts, 2 + (24 - 1) * 32); // shared seam vertices, no duplicates
	test::eq_approx(inv.bounds.min.y, -1.5, delta: 1e-9);
	test::eq_approx(inv.bounds.max.y,  1.5, delta: 1e-9);

	double expected_vol = (4.0 / 3.0) * math::PI * 1.5 * 1.5 * 1.5;
	double expected_area = 4.0 * math::PI * 1.5 * 1.5;
	test::eq_approx(inv.volume, expected_vol, delta: expected_vol * 0.02);
	test::eq_approx(inv.surface_area, expected_area, delta: expected_area * 0.02);

	// Minimal valid UV sphere (bipyramid).
	PolyMesh low = mesh::prim_sphere(1.0, 3, 2)!!;
	defer low.free();
	MeshInvariants inv_low = mesh::check_invariants(&low);
	test::eq(inv_low.ok, true);
	test::eq(inv_low.genus, 0);

	test::@error(mesh::prim_sphere(0.0), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_sphere(-1.0), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_sphere(1.0, 2, 16), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_sphere(1.0, 24, 1), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_sphere(1.0, 257, 16), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_sphere(1.0, 24, 257), mesh::INVALID_PRIMITIVE_ARGS);
}

fn void test_prim_icosphere()
{
	sz[4] expected_verts = { 12, 42, 162, 642 };
	sz[4] expected_faces = { 20, 80, 320, 1280 };

	for (int subdiv = 0; subdiv <= 3; subdiv++)
	{
		PolyMesh ico = mesh::prim_icosphere(2.0, subdiv)!!;
		defer ico.free();

		MeshInvariants inv = mesh::check_invariants(&ico);
		test::eq(inv.ok, true);
		test::eq(inv.genus, 0);
		test::eq(inv.verts, expected_verts[subdiv]);
		test::eq(inv.faces, expected_faces[subdiv]);

		// Every vertex must sit on the sphere of radius 2.0.
		foreach (v : ico.verts)
		{
			double len = math::sqrt(v.dot(v));
			test::eq_approx(len, 2.0, delta: 1e-9);
		}

		if (subdiv == 3)
		{
			double expected_vol = (4.0 / 3.0) * math::PI * 8.0;
			test::eq_approx(inv.volume, expected_vol, delta: expected_vol * 0.01);
		}
	}

	// Max subdiv = 5 must succeed with exact topology counts and valid invariants.
	PolyMesh ico5 = mesh::prim_icosphere(1.0, 5)!!;
	defer ico5.free();
	MeshInvariants inv5 = mesh::check_invariants(&ico5);
	test::eq(inv5.ok, true);
	test::eq(inv5.genus, 0);
	test::eq(inv5.verts, 10242);
	test::eq(inv5.faces, 20480);

	test::@error(mesh::prim_icosphere(0.0, 1), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_icosphere(1.0, -1), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_icosphere(1.0, 6), mesh::INVALID_PRIMITIVE_ARGS);
}

fn void test_prim_cyl_axes()
{
	double r = 1.0;
	double h = 3.0;
	int segs = 32;
	double exact_poly_vol = 0.5 * (double)segs * r * r * math::sin(2.0 * math::PI / (double)segs) * h;

	Axis[3] axes = { X, Y, Z };
	foreach (ax : axes)
	{
		PolyMesh c = mesh::prim_cyl(r, h, segs, ax)!!;
		defer c.free();

		MeshInvariants inv = mesh::check_invariants(&c);
		test::eq(inv.ok, true);
		test::eq(inv.genus, 0);
		test::eq(inv.verts, segs * 2);
		test::eq(inv.faces, segs + 2);
		test::eq_approx(inv.volume, exact_poly_vol, delta: 1e-9);

		Vec3d sz_vec = inv.bounds.size();
		switch (ax)
		{
			case X: test::eq_approx(sz_vec.x, h, delta: 1e-9);
			case Y: test::eq_approx(sz_vec.y, h, delta: 1e-9);
			case Z: test::eq_approx(sz_vec.z, h, delta: 1e-9);
		}
	}

	test::@error(mesh::prim_cyl(0.0, 1.0), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_cyl(1.0, 0.0), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_cyl(1.0, 1.0, 2), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_cyl(1.0, 1.0, 300), mesh::INVALID_PRIMITIVE_ARGS);
}

fn void test_prim_cone_variants_and_axes()
{
	int segs = 32;
	double poly_factor = 0.5 * (double)segs * math::sin(2.0 * math::PI / (double)segs);
	Axis[3] axes = { X, Y, Z };

	foreach (ax : axes)
	{
		// Pointed top cone.
		PolyMesh pointed = mesh::prim_cone(1.5, 0.0, 3.0, segs, ax)!!;
		defer pointed.free();
		MeshInvariants inv_p = mesh::check_invariants(&pointed);
		test::eq(inv_p.ok, true);
		test::eq(inv_p.genus, 0);
		test::eq_approx(inv_p.volume, poly_factor * (1.5 * 1.5) * 3.0 / 3.0, delta: 1e-9);

		// Inverted pointed cone (r_bottom == 0, r_top > 0).
		PolyMesh inverted = mesh::prim_cone(0.0, 1.5, 3.0, segs, ax)!!;
		defer inverted.free();
		MeshInvariants inv_i = mesh::check_invariants(&inverted);
		test::eq(inv_i.ok, true);
		test::eq(inv_i.genus, 0);
		test::eq_approx(inv_i.volume, inv_p.volume, delta: 1e-9);

		// Frustum (both > 0).
		PolyMesh frustum = mesh::prim_cone(1.5, 0.5, 3.0, segs, ax)!!;
		defer frustum.free();
		MeshInvariants inv_f = mesh::check_invariants(&frustum);
		test::eq(inv_f.ok, true);
		test::eq(inv_f.genus, 0);
		double expected_frustum = poly_factor * (3.0 / 3.0) * (1.5 * 1.5 + 1.5 * 0.5 + 0.5 * 0.5);
		test::eq_approx(inv_f.volume, expected_frustum, delta: 1e-9);
	}

	test::@error(mesh::prim_cone(0.0, 0.0, 2.0), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_cone(-1.0, 1.0, 2.0), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_cone(1.0, -0.5, 2.0), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_cone(1.0, 0.0, 0.0), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_cone(1.0, 0.0, 2.0, 2), mesh::INVALID_PRIMITIVE_ARGS);
}

fn void test_prim_cyl_cone_phase()
{
	double r = 0.8;
	double h = 2.0;

	// Default phase_deg = 0.0 places vertex 0 on +X and segs=4 corners on ±X/±Z.
	PolyMesh cyl0 = mesh::prim_cyl(r, h, 4)!!;
	defer cyl0.free();
	test::eq(mesh::check_invariants(&cyl0).ok, true);
	test::eq_approx(cyl0.verts[0].x, r, delta: 1e-9);
	test::eq_approx(cyl0.verts[0].z, 0.0, delta: 1e-9);
	foreach (v : cyl0.verts)
	{
		bool on_x = math::abs(math::abs(v.x) - r) < 1e-9 && math::abs(v.z) < 1e-9;
		bool on_z = math::abs(math::abs(v.z) - r) < 1e-9 && math::abs(v.x) < 1e-9;
		test::eq(on_x || on_z, true);
	}

	PolyMesh cone0 = mesh::prim_cone(r, 0.0, h, 4)!!;
	defer cone0.free();
	test::eq(mesh::check_invariants(&cone0).ok, true);
	test::eq_approx(cone0.verts[0].x, r, delta: 1e-9);
	test::eq_approx(cone0.verts[0].z, 0.0, delta: 1e-9);
	foreach (v : cone0.verts)
	{
		if (math::abs(v.x) < 1e-12 && math::abs(v.z) < 1e-12) continue; // apex
		bool on_x = math::abs(math::abs(v.x) - r) < 1e-9 && math::abs(v.z) < 1e-9;
		bool on_z = math::abs(math::abs(v.z) - r) < 1e-9 && math::abs(v.x) < 1e-9;
		test::eq(on_x || on_z, true);
	}

	// phase_deg = 45.0 aligns segs=4 corners to |x| == |z| == r * sqrt(0.5).
	double r_top = 0.3;
	PolyMesh[4] aligned = {
		mesh::prim_cyl(r, h, 4, Y, phase_deg: 45.0)!!,
		mesh::prim_cone(r, r_top, h, 4, Y, phase_deg: 45.0)!!,
		mesh::prim_cone(r, 0.0, h, 4, Y, phase_deg: 45.0)!!,
		mesh::prim_cone(0.0, r, h, 4, Y, phase_deg: 45.0)!!,
	};
	defer foreach (&m : aligned) m.free();

	double[4] expected_vols = {
		2.0 * r * r * h,
		2.0 * (r * r + r * r_top + r_top * r_top) * h / 3.0,
		2.0 * r * r * h / 3.0,
		2.0 * r * r * h / 3.0,
	};
	int[4] expected_apices = { 0, 0, 1, 1 };

	foreach (idx, &m : aligned)
	{
		MeshInvariants inv = mesh::check_invariants(m);
		test::eq(inv.ok, true);
		test::eq(inv.watertight, true);
		test::eq(inv.consistent_winding, true);
		test::eq(inv.genus, 0);
		test::eq_approx(inv.volume, expected_vols[idx], delta: 1e-9);

		double max_half = r * math::sqrt(0.5);
		test::eq_approx(inv.bounds.min.x, -max_half, delta: 1e-9);
		test::eq_approx(inv.bounds.max.x,  max_half, delta: 1e-9);
		test::eq_approx(inv.bounds.min.z, -max_half, delta: 1e-9);
		test::eq_approx(inv.bounds.max.z,  max_half, delta: 1e-9);

		int apices = 0;
		foreach (v : m.verts)
		{
			if (math::abs(v.x) < 1e-12 && math::abs(v.z) < 1e-12)
			{
				apices++;
				continue;
			}
			double ring_r = (idx == 1 && v.y > 0.0) ? r_top : r;
			double corner = ring_r * math::sqrt(0.5);
			test::eq_approx(math::abs(v.x), corner, delta: 1e-9);
			test::eq_approx(math::abs(v.z), corner, delta: 1e-9);
		}
		test::eq(apices, expected_apices[idx]);
	}

	// Other axes remain watertight with exact square-prism bounds.
	PolyMesh cyl_x = mesh::prim_cyl(r, h, 4, X, phase_deg: 45.0)!!;
	defer cyl_x.free();
	MeshInvariants inv_x = mesh::check_invariants(&cyl_x);
	test::eq(inv_x.ok, true);
	test::eq_approx(inv_x.bounds.max.y, r * math::sqrt(0.5), delta: 1e-9);
	test::eq_approx(inv_x.bounds.max.z, r * math::sqrt(0.5), delta: 1e-9);

	PolyMesh cyl_z = mesh::prim_cyl(r, h, 4, Z, phase_deg: 45.0)!!;
	defer cyl_z.free();
	MeshInvariants inv_z = mesh::check_invariants(&cyl_z);
	test::eq(inv_z.ok, true);
	test::eq_approx(inv_z.bounds.max.x, r * math::sqrt(0.5), delta: 1e-9);
	test::eq_approx(inv_z.bounds.max.y, r * math::sqrt(0.5), delta: 1e-9);

	// Non-finite phase_deg must be rejected cleanly.
	test::@error(mesh::prim_cyl(1.0, 2.0, phase_deg: double::nan), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_cyl(1.0, 2.0, phase_deg: double::inf), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_cyl(1.0, 2.0, phase_deg: -double::inf), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_cone(1.0, 0.0, 2.0, phase_deg: double::nan), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_cone(1.0, 0.5, 2.0, phase_deg: double::inf), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_cone(0.0, 1.0, 2.0, phase_deg: -double::inf), mesh::INVALID_PRIMITIVE_ARGS);
}

fn void test_prim_torus_axes_and_genus()
{
	double major_r = 2.0;
	double minor_r = 0.5;
	double expected_vol = 2.0 * math::PI * math::PI * major_r * minor_r * minor_r;
	double expected_area = 4.0 * math::PI * math::PI * major_r * minor_r;

	Axis[3] axes = { X, Y, Z };
	foreach (ax : axes)
	{
		PolyMesh t = mesh::prim_torus(major_r, minor_r, 48, 24, ax)!!;
		defer t.free();

		MeshInvariants inv = mesh::check_invariants(&t);
		test::eq(inv.ok, true);
		test::eq(inv.genus, 1);
		test::eq_approx(inv.volume, expected_vol, delta: expected_vol * 0.02);
		test::eq_approx(inv.surface_area, expected_area, delta: expected_area * 0.02);

		Vec3d ext = inv.bounds.size();
		switch (ax)
		{
			case X:
				test::eq_approx(ext.x, 2.0 * minor_r, delta: 1e-6);
				test::eq_approx(ext.y, 2.0 * (major_r + minor_r), delta: 1e-6);
			case Y:
				test::eq_approx(ext.y, 2.0 * minor_r, delta: 1e-6);
				test::eq_approx(ext.x, 2.0 * (major_r + minor_r), delta: 1e-6);
			case Z:
				test::eq_approx(ext.z, 2.0 * minor_r, delta: 1e-6);
				test::eq_approx(ext.x, 2.0 * (major_r + minor_r), delta: 1e-6);
		}
	}

	test::@error(mesh::prim_torus(1.0, 1.0), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_torus(0.5, 1.0), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_torus(2.0, 0.0), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_torus(2.0, 0.5, 2, 16), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_torus(2.0, 0.5, 32, 2), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_torus(2.0, 0.5, 300, 16), mesh::INVALID_PRIMITIVE_ARGS);
}

fn void test_prim_capsule_and_zero_height()
{
	double r = 0.5;
	double h = 2.0;
	double expected_vol = math::PI * r * r * h + (4.0 / 3.0) * math::PI * r * r * r;

	Axis[3] axes = { X, Y, Z };
	foreach (ax : axes)
	{
		PolyMesh cap = mesh::prim_capsule(r, h, 32, 12, ax)!!;
		defer cap.free();

		MeshInvariants inv = mesh::check_invariants(&cap);
		test::eq(inv.ok, true);
		test::eq(inv.genus, 0);
		test::eq_approx(inv.volume, expected_vol, delta: expected_vol * 0.02);

		Vec3d ext = inv.bounds.size();
		switch (ax)
		{
			case X: test::eq_approx(ext.x, h + 2.0 * r, delta: 1e-9);
			case Y: test::eq_approx(ext.y, h + 2.0 * r, delta: 1e-9);
			case Z: test::eq_approx(ext.z, h + 2.0 * r, delta: 1e-9);
		}
	}

	// Zero shaft height must still produce a clean watertight sphere with zero degenerate faces.
	PolyMesh zero_h = mesh::prim_capsule(1.0, 0.0, 24, 8, Y)!!;
	defer zero_h.free();
	MeshInvariants inv_z = mesh::check_invariants(&zero_h);
	test::eq(inv_z.ok, true);
	test::eq(inv_z.genus, 0);
	test::eq(inv_z.degenerate_faces, 0);
	test::eq_approx(inv_z.bounds.size().y, 2.0, delta: 1e-9);

	// Minimal rings == 1 with h == 0, and max rings == 256 boundary check.
	PolyMesh min_cap = mesh::prim_capsule(1.0, 0.0, 6, 1, Y)!!;
	defer min_cap.free();
	test::eq(mesh::check_invariants(&min_cap).ok, true);

	PolyMesh max_rings_cap = mesh::prim_capsule(0.5, 1.0, 6, 256, Y)!!;
	defer max_rings_cap.free();
	MeshInvariants inv_max = mesh::check_invariants(&max_rings_cap);
	test::eq(inv_max.ok, true);
	test::eq(inv_max.genus, 0);

	test::@error(mesh::prim_capsule(0.0, 1.0), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_capsule(1.0, -0.1), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_capsule(1.0, 1.0, 2, 8), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_capsule(1.0, 1.0, 24, 0), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_capsule(1.0, 1.0, 24, 257), mesh::INVALID_PRIMITIVE_ARGS);
}

fn void test_prim_plane()
{
	PolyMesh p = mesh::prim_plane(4.0, 6.0, 4, 3)!!;
	defer p.free();

	MeshInvariants inv = mesh::check_invariants(&p);
	test::eq(inv.watertight, false);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.non_manifold_edges, 0);
	test::eq(inv.boundary_edges, 2 * (4 + 3));
	test::eq(inv.verts, 5 * 4);
	test::eq(inv.faces, 4 * 3);
	test::eq_approx(inv.surface_area, 24.0, delta: 1e-9);
	test::eq_approx(inv.bounds.min.y, 0.0, delta: 1e-9);
	test::eq_approx(inv.bounds.max.y, 0.0, delta: 1e-9);

	for (sz fi = 0; fi < p.faces.len(); fi++)
	{
		Vec3d n = p.face_normal(fi);
		test::eq_approx(n.x, 0.0, delta: 1e-9);
		test::eq_approx(n.y, 1.0, delta: 1e-9);
		test::eq_approx(n.z, 0.0, delta: 1e-9);
	}

	test::@error(mesh::prim_plane(0.0, 1.0), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_plane(1.0, -1.0), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_plane(1.0, 1.0, 0, 1), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_plane(1.0, 1.0, 1, 0), mesh::INVALID_PRIMITIVE_ARGS);
	test::@error(mesh::prim_plane(1.0, 1.0, 257, 1), mesh::INVALID_PRIMITIVE_ARGS);
}

fn void test_op_move_rot_scale()
{
	PolyMesh m = mesh::prim_box(1.0, 2.0, 3.0)!!;
	defer m.free();

	mesh::op_move(&m, 1.0, -2.0, 3.0);
	Aabb3d box = m.aabb();
	test::eq_approx(box.center().x,  1.0, delta: 1e-9);
	test::eq_approx(box.center().y, -2.0, delta: 1e-9);
	test::eq_approx(box.center().z,  3.0, delta: 1e-9);
	test::eq_approx(m.pivot.x,  1.0, delta: 1e-9);
	test::eq_approx(m.pivot.y, -2.0, delta: 1e-9);
	test::eq_approx(m.pivot.z,  3.0, delta: 1e-9);

	// Reset to origin and test rotation around +Y by 90 deg (X size <-> Z size).
	mesh::op_move(&m, -1.0, 2.0, -3.0);
	mesh::op_rot(&m, 0.0, 90.0, 0.0);
	Vec3d ext = m.aabb().size();
	test::eq_approx(ext.x, 3.0, delta: 1e-9);
	test::eq_approx(ext.y, 2.0, delta: 1e-9);
	test::eq_approx(ext.z, 1.0, delta: 1e-9);
	test::eq(mesh::check_invariants(&m).ok, true);

	// Positive non-uniform scale.
	mesh::op_scale(&m, 2.0, 0.5, 4.0)!!;
	MeshInvariants inv_pos = mesh::check_invariants(&m);
	test::eq(inv_pos.ok, true);
	test::eq_approx(inv_pos.volume, 6.0 * (2.0 * 0.5 * 4.0), delta: 1e-9);

	// Negative scale on 1, 2, or 3 axes must preserve positive enclosed volume.
	mesh::op_scale(&m, -1.0, 1.0, 1.0)!!;
	MeshInvariants inv_neg1 = mesh::check_invariants(&m);
	test::eq(inv_neg1.ok, true);
	test::eq_approx(inv_neg1.volume, 24.0, delta: 1e-9);

	mesh::op_scale(&m, -1.0, -1.0, 1.0)!!;
	MeshInvariants inv_neg2 = mesh::check_invariants(&m);
	test::eq(inv_neg2.ok, true);
	test::eq_approx(inv_neg2.volume, 24.0, delta: 1e-9);

	mesh::op_scale(&m, -1.0, -1.0, -1.0)!!;
	MeshInvariants inv_neg3 = mesh::check_invariants(&m);
	test::eq(inv_neg3.ok, true);
	test::eq_approx(inv_neg3.volume, 24.0, delta: 1e-9);

	test::@error(mesh::op_scale(&m, 0.0, 1.0, 1.0), mesh::INVALID_OP_ARGS);
	test::@error(mesh::op_scale(&m, 1.0, 0.0, 1.0), mesh::INVALID_OP_ARGS);
	test::@error(mesh::op_scale(&m, 1.0, 1.0, 0.0), mesh::INVALID_OP_ARGS);
	test::@error(mesh::op_scale(&m, double::nan, 1.0, 1.0), mesh::INVALID_OP_ARGS);
	test::@error(mesh::op_scale(&m, 1.0, double::inf, 1.0), mesh::INVALID_OP_ARGS);
}

fn void test_op_align_ground_on_center_pivot()
{
	PolyMesh base = mesh::prim_box(2.0, 1.0, 2.0)!!;
	defer base.free();
	mesh::op_ground(&base);
	test::eq_approx(base.aabb().min.y, 0.0, delta: 1e-9);
	test::eq_approx(base.aabb().max.y, 1.0, delta: 1e-9);

	PolyMesh top = mesh::prim_box(1.0, 0.5, 1.0)!!;
	defer top.free();
	mesh::op_move(&top, 3.0, -5.0, -2.0);
	mesh::op_on(&top, &base, 0.25);

	Aabb3d tb = top.aabb();
	test::eq_approx(tb.min.y, 1.25, delta: 1e-9);
	test::eq_approx(tb.max.y, 1.75, delta: 1e-9);
	test::eq_approx(tb.center().x,  3.0, delta: 1e-9);
	test::eq_approx(tb.center().z, -2.0, delta: 1e-9);

	// op_align across axes and modes.
	mesh::op_align(&top, X, MAX, 10.0);
	test::eq_approx(top.aabb().max.x, 10.0, delta: 1e-9);
	mesh::op_align(&top, Z, CENTER, 4.0);
	test::eq_approx(top.aabb().center().z, 4.0, delta: 1e-9);

	// op_center default (cx=true, cy=false, cz=true) preserves Y.
	mesh::op_center(&top);
	Aabb3d cb = top.aabb();
	test::eq_approx(cb.center().x, 0.0, delta: 1e-9);
	test::eq_approx(cb.min.y, 1.25, delta: 1e-9);
	test::eq_approx(cb.center().z, 0.0, delta: 1e-9);

	// op_center all axes.
	mesh::op_center(&top, true, true, true);
	test::eq_approx(top.aabb().center().y, 0.0, delta: 1e-9);

	// op_set_pivot modes.
	mesh::op_move(&top, 1.0, 2.0, 3.0);
	mesh::op_set_pivot(&top, BASE);
	test::eq_approx(top.pivot.x, 1.0, delta: 1e-9);
	test::eq_approx(top.pivot.y, 1.75, delta: 1e-9);
	test::eq_approx(top.pivot.z, 3.0, delta: 1e-9);

	mesh::op_set_pivot(&top, CENTER);
	test::eq_approx(top.pivot.x, 1.0, delta: 1e-9);
	test::eq_approx(top.pivot.y, 2.0, delta: 1e-9);
	test::eq_approx(top.pivot.z, 3.0, delta: 1e-9);

	mesh::op_set_pivot(&top, ORIGIN);
	test::eq_approx(top.pivot.x, 0.0, delta: 1e-9);
	test::eq_approx(top.pivot.y, 0.0, delta: 1e-9);
	test::eq_approx(top.pivot.z, 0.0, delta: 1e-9);

	mesh::op_set_pivot(&top, CUSTOM, { -4.0, 5.0, -6.0 });
	test::eq_approx(top.pivot.x, -4.0, delta: 1e-9);
	test::eq_approx(top.pivot.y,  5.0, delta: 1e-9);
	test::eq_approx(top.pivot.z, -6.0, delta: 1e-9);

	// Empty mesh must no-op safely on alignment and pivot ops.
	PolyMesh empty;
	empty.init(mem);
	defer empty.free();
	mesh::op_align(&empty, Y, MIN, 1.0);
	mesh::op_on(&empty, &base);
	mesh::op_on(&top, &empty);
	mesh::op_ground(&empty);
	mesh::op_center(&empty, true, true, true);
	mesh::op_set_pivot(&empty, BASE);
	test::eq_approx(empty.pivot.y, 0.0, delta: 1e-9);
}

fn void test_op_mirror_seam_and_variants()
{
	// 1. Half-box flush with x == 0 (plus tiny floating-point jitter): cap removed and seam welded.
	PolyMesh half = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer half.free();
	mesh::op_move(&half, 0.5 + 1e-10, 0.0, 0.0);

	PolyMesh welded = mesh::op_mirror(&half, X, keep_original: true, weld: true);
	defer welded.free();
	MeshInvariants inv_w = mesh::check_invariants(&welded);
	test::eq(inv_w.ok, true);
	test::eq(inv_w.genus, 0);
	test::eq(inv_w.verts, 12); // 8 + 8 - 4 shared seam vertices
	test::eq(inv_w.faces, 10); // 6 + 6 - 2 removed internal faces
	test::eq_approx(inv_w.volume, 2.0, delta: 1e-7);
	test::eq_approx(inv_w.surface_area, 10.0, delta: 1e-7);
	test::eq_approx(inv_w.bounds.min.x, -1.0, delta: 1e-7);
	test::eq_approx(inv_w.bounds.max.x,  1.0, delta: 1e-7);

	// 2. Mirror across Y and Z with flush seam.
	PolyMesh half_y = mesh::prim_cyl(0.5, 1.0, 16, Y)!!;
	defer half_y.free();
	mesh::op_ground(&half_y, 0.0);
	PolyMesh mir_y = mesh::op_mirror(&half_y, Y);
	defer mir_y.free();
	MeshInvariants inv_y = mesh::check_invariants(&mir_y);
	test::eq(inv_y.ok, true);
	test::eq(inv_y.genus, 0);
	test::eq_approx(inv_y.bounds.min.y, -1.0, delta: 1e-9);
	test::eq_approx(inv_y.bounds.max.y,  1.0, delta: 1e-9);

	PolyMesh half_z = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer half_z.free();
	mesh::op_align(&half_z, Z, MIN, 0.0);
	PolyMesh mir_z = mesh::op_mirror(&half_z, Z);
	defer mir_z.free();
	MeshInvariants inv_z = mesh::check_invariants(&mir_z);
	test::eq(inv_z.ok, true);
	test::eq(inv_z.genus, 0);
	test::eq_approx(inv_z.volume, 2.0, delta: 1e-9);

	// 3. Disjoint box away from mirror plane -> two separate watertight shells.
	PolyMesh offset = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer offset.free();
	mesh::op_move(&offset, 2.0, 0.0, 0.0);
	PolyMesh pair = mesh::op_mirror(&offset, X, keep_original: true, weld: true);
	defer pair.free();
	MeshInvariants inv_pair = mesh::check_invariants(&pair);
	test::eq(inv_pair.ok, true);
	test::eq(inv_pair.verts, 16);
	test::eq(inv_pair.faces, 12);
	test::eq_approx(inv_pair.volume, 2.0, delta: 1e-9);

	// 4. keep_original == false -> mirrored half only, outward winding preserved.
	PolyMesh only_mir = mesh::op_mirror(&offset, X, keep_original: false);
	defer only_mir.free();
	MeshInvariants inv_only = mesh::check_invariants(&only_mir);
	test::eq(inv_only.ok, true);
	test::eq(inv_only.genus, 0);
	test::eq_approx(inv_only.volume, 1.0, delta: 1e-9);
	test::eq_approx(inv_only.bounds.center().x, -2.0, delta: 1e-9);

	// 5. keep_original == true, weld == false -> both closed halves preserved separately.
	PolyMesh unwelded = mesh::op_mirror(&half, X, keep_original: true, weld: false);
	defer unwelded.free();
	MeshInvariants inv_u = mesh::check_invariants(&unwelded);
	test::eq(inv_u.ok, true);
	test::eq(inv_u.verts, 16);
	test::eq(inv_u.faces, 12);
	test::eq_approx(inv_u.volume, 2.0, delta: 1e-7);

	// 6. Open half-box (missing -X face on x == 0) stitches cleanly into closed genus-0 solid.
	PolyMesh open_half;
	open_half.init(mem);
	defer open_half.free();
	open_half.add_vert({ 0.0, -0.5, -0.5 }); // 0
	open_half.add_vert({ 1.0, -0.5, -0.5 }); // 1
	open_half.add_vert({ 1.0,  0.5, -0.5 }); // 2
	open_half.add_vert({ 0.0,  0.5, -0.5 }); // 3
	open_half.add_vert({ 0.0, -0.5,  0.5 }); // 4
	open_half.add_vert({ 1.0, -0.5,  0.5 }); // 5
	open_half.add_vert({ 1.0,  0.5,  0.5 }); // 6
	open_half.add_vert({ 0.0,  0.5,  0.5 }); // 7
	open_half.add_face({ 4, 5, 6, 7 }); // +Z
	open_half.add_face({ 1, 0, 3, 2 }); // -Z
	open_half.add_face({ 5, 1, 2, 6 }); // +X
	open_half.add_face({ 7, 6, 2, 3 }); // +Y
	open_half.add_face({ 0, 1, 5, 4 }); // -Y

	PolyMesh stitched = mesh::op_mirror(&open_half, X, keep_original: true, weld: true);
	defer stitched.free();
	MeshInvariants inv_st = mesh::check_invariants(&stitched);
	test::eq(inv_st.ok, true);
	test::eq(inv_st.genus, 0);
	test::eq_approx(inv_st.volume, 2.0, delta: 1e-9);

	// 7. Fan-triangulated mirror-plane cap with center vertex on x == 0 must prune orphan center vert.
	uint center_v = open_half.add_vert({ 0.0, 0.0, 0.0 });
	open_half.add_face({ 0, 4, center_v });
	open_half.add_face({ 4, 7, center_v });
	open_half.add_face({ 7, 3, center_v });
	open_half.add_face({ 3, 0, center_v });

	PolyMesh pruned = mesh::op_mirror(&open_half, X, keep_original: true, weld: true);
	defer pruned.free();
	MeshInvariants inv_pr = mesh::check_invariants(&pruned);
	test::eq(inv_pr.ok, true);
	test::eq(inv_pr.genus, 0);
	test::eq(inv_pr.verts, 12);
	test::eq(inv_pr.faces, 10);
}

fn void test_op_array_and_radial()
{
	PolyMesh unit = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer unit.free();
	unit.set_material(3);

	PolyMesh arr = mesh::op_array(&unit, 4, { 2.0, 0.0, 0.0 })!!;
	defer arr.free();
	MeshInvariants inv_a = mesh::check_invariants(&arr);
	test::eq(inv_a.ok, true);
	test::eq(inv_a.verts, 8 * 4);
	test::eq(inv_a.faces, 6 * 4);
	test::eq_approx(inv_a.volume, 4.0, delta: 1e-9);
	test::eq_approx(inv_a.bounds.min.x, -0.5, delta: 1e-9);
	test::eq_approx(inv_a.bounds.max.x,  6.5, delta: 1e-9);
	foreach (f : arr.faces) test::eq(f.material, (MatId)3);

	test::@error(mesh::op_array(&unit, 0, { 1, 0, 0 }), mesh::INVALID_OP_ARGS);
	test::@error(mesh::op_array(&unit, 5000, { 1, 0, 0 }), mesh::INVALID_OP_ARGS);
	test::@error(mesh::op_array(&unit, 2, { double::nan, 0, 0 }), mesh::INVALID_OP_ARGS);

	// Radial array around each axis.
	Axis[3] axes = { X, Y, Z };
	foreach (ax : axes)
	{
		PolyMesh rad = mesh::op_radial(&unit, 6, 3.0, ax)!!;
		defer rad.free();
		MeshInvariants inv_r = mesh::check_invariants(&rad);
		test::eq(inv_r.ok, true);
		test::eq(inv_r.faces, 6 * 6);
		test::eq_approx(inv_r.volume, 6.0, delta: 1e-9);
		test::eq_approx(inv_r.bounds.center().x, 0.0, delta: 1e-9);
		test::eq_approx(inv_r.bounds.center().y, 0.0, delta: 1e-9);
		test::eq_approx(inv_r.bounds.center().z, 0.0, delta: 1e-9);
	}

	// Zero-radius radial array still succeeds.
	PolyMesh rad0 = mesh::op_radial(&unit, 3, 0.0, Y)!!;
	defer rad0.free();
	test::eq(rad0.faces.len(), 18);

	test::@error(mesh::op_radial(&unit, 0, 1.0, Y), mesh::INVALID_OP_ARGS);
	test::@error(mesh::op_radial(&unit, 5000, 1.0, Y), mesh::INVALID_OP_ARGS);
	test::@error(mesh::op_radial(&unit, 4, double::inf, Y), mesh::INVALID_OP_ARGS);
}

fn void test_op_merge_materials_and_smoothing()
{
	PolyMesh a = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer a.free();
	a.set_material(1);
	a.smooth_shading = false;
	a.smooth_angle_deg = 22.5f;

	PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer b.free();
	mesh::op_move(&b, 3.0, 0.0, 0.0);
	b.set_material(2);

	PolyMesh[2] parts = { a, b };
	PolyMesh merged = mesh::op_merge(parts[..]);
	defer merged.free();

	MeshInvariants inv = mesh::check_invariants(&merged);
	test::eq(inv.ok, true);
	test::eq(inv.verts, 16);
	test::eq(inv.faces, 12);
	test::eq_approx(inv.volume, 2.0, delta: 1e-9);
	test::eq(merged.smooth_shading, false);
	test::eq_approx(merged.smooth_angle_deg, 22.5f, delta: 1e-6);

	for (sz i = 0; i < 6; i++) test::eq(merged.faces[i].material, (MatId)1);
	for (sz i = 6; i < 12; i++) test::eq(merged.faces[i].material, (MatId)2);

	// Merging empty slice yields empty mesh cleanly.
	PolyMesh[] empty_slice = {};
	PolyMesh empty_merged = mesh::op_merge(empty_slice);
	defer empty_merged.free();
	test::eq(empty_merged.verts.len(), 0);
	test::eq(empty_merged.faces.len(), 0);

	// UVs are preserved across both uniform and mixed inputs (missing sides receive default box UVs).
	a.uvs.clear();
	a.uvs_auto = false;
	for (sz i = 0; i < a.face_verts.len(); i++) a.uvs.push({ 0.25f, 0.75f });
	b.uvs.clear();
	b.uvs_auto = false;
	for (sz i = 0; i < b.face_verts.len(); i++) b.uvs.push({ 0.5f, 0.5f });
	PolyMesh[2] both_uv = { a, b };
	PolyMesh merged_uv = mesh::op_merge(both_uv[..]);
	defer merged_uv.free();
	test::eq(merged_uv.uvs.len(), merged_uv.face_verts.len());
	test::eq_approx(merged_uv.uvs[0].x, 0.25f, delta: 1e-6);
	test::eq_approx(merged_uv.uvs[^1].x, 0.5f, delta: 1e-6);

	b.uvs.clear();
	b.uvs_auto = false;
	PolyMesh[2] mixed_uv = { a, b };
	PolyMesh merged_mixed = mesh::op_merge(mixed_uv[..]);
	defer merged_mixed.free();
	test::eq(merged_mixed.uvs.len(), merged_mixed.face_verts.len());
	test::eq_approx(merged_mixed.uvs[0].x, 0.25f, delta: 1e-6);
	test::eq_approx(merged_mixed.uvs[0].y, 0.75f, delta: 1e-6);
}

fn void test_primitives_triangulate_cleanly()
{
	PolyMesh[7] solids = {
		mesh::prim_box(1, 1, 1)!!,
		mesh::prim_sphere(1, 16, 12)!!,
		mesh::prim_icosphere(1, 2)!!,
		mesh::prim_cyl(0.5, 2, 16, X)!!,
		mesh::prim_cone(1, 0, 2, 16, Z)!!,
		mesh::prim_torus(1.5, 0.4, 24, 12, Y)!!,
		mesh::prim_capsule(0.5, 1, 16, 6, Y)!!,
	};
	defer foreach (&s : solids) s.free();

	foreach (&s : solids)
	{
		TriMesh tri = s.triangulate(mem);
		defer tri.free();
		test::gt(tri.indices.len(), 0);
		test::eq(tri.positions.len(), tri.normals.len());
		foreach (n : tri.normals)
		{
			float len_sq = n.dot(n);
			test::eq_approx(len_sq, 1.0f, delta: 1e-4);
		}
	}
}
