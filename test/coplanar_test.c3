module kiln_coplanar_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

// Verify every triangle emitted by `PolyMesh.triangulate` has non-zero area and outward winding
// consistent with its source face's surface area (catches concave fan-triangulation glitches).
macro void @assert_clean_triangulation(PolyMesh* m, double expected_area)
{
	TriMesh tm = m.triangulate(mem);
	defer tm.free();

	sz tri_count = tm.indices.len() / 3;
	test::gt(tri_count, (sz)0);

	double total_area = 0.0;
	for (sz ti = 0; ti < tri_count; ti++)
	{
		uint i0 = tm.indices[ti * 3 + 0];
		uint i1 = tm.indices[ti * 3 + 1];
		uint i2 = tm.indices[ti * 3 + 2];

		Vec3d p0 = kmath::vec3f_to_d(tm.positions[i0]);
		Vec3d p1 = kmath::vec3f_to_d(tm.positions[i1]);
		Vec3d p2 = kmath::vec3f_to_d(tm.positions[i2]);

		Vec3d cross = (p1 - p0).cross(p2 - p0);
		double area = 0.5 * cross.length();
		test::gt(area, 1e-8);

		Vec3d tri_n = cross / (2.0 * area);
		Vec3d v_n = kmath::vec3d_safe_norm(
			kmath::vec3f_to_d(tm.normals[i0])
			+ kmath::vec3f_to_d(tm.normals[i1])
			+ kmath::vec3f_to_d(tm.normals[i2]));
		test::gt(tri_n.dot(v_n), 0.1);
		total_area += area;
	}
	test::eq_approx(total_area, expected_area, delta: 1e-4);
}

fn void test_triangulated_unit_cube_collapses_to_6_quads()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();

	// Split each quad face of the cube into 2 triangles (12 tris, 8 verts).
	PolyMesh tri_cube;
	tri_cube.init(mem);
	defer tri_cube.free();
	tri_cube.verts.push_all(box.verts.array_view());
	for (sz fi = 0; fi < box.faces.len(); fi++)
	{
		uint[] loop = box.face_indices(fi);
		tri_cube.add_face({ loop[0], loop[1], loop[2] }, box.faces[fi].material);
		tri_cube.add_face({ loop[0], loop[2], loop[3] }, box.faces[fi].material);
	}
	test::eq(tri_cube.faces.len(), (sz)12);
	test::eq(tri_cube.verts.len(), (sz)8);
	test::eq(mesh::check_invariants(&tri_cube).ok, true);

	PolyMesh merged = mesh::op_merge_coplanar(&tri_cube);
	defer merged.free();

	MeshInvariants inv = mesh::check_invariants(&merged);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.genus, 0);
	test::eq(inv.faces, (sz)6);
	test::eq(inv.verts, (sz)8);
	test::eq(inv.edges, (sz)12);
	test::eq_approx(inv.volume, 1.0, delta: 1e-9);
	test::eq_approx(inv.surface_area, 6.0, delta: 1e-9);

	foreach (f : merged.faces) test::eq(f.count, (sz)4);
	@assert_clean_triangulation(&merged, 6.0);
}

fn void test_subdivided_cube_collapses_back_to_6_quads_8_verts()
{
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer cube.free();
	cube.smooth_shading = false;
	cube.smooth_angle_deg = 22.5f;
	cube.pivot = { 0.2, -0.3, 0.4 };

	PolyMesh sub = mesh::op_subdivide_linear(&cube, 2)!!;
	defer sub.free();
	test::eq(sub.faces.len(), (sz)96);
	test::eq(sub.verts.len(), (sz)98);

	// Attach dummy UVs to verify topology change clears stale UVs cleanly.
	for (sz i = 0; i < sub.face_verts.len(); i++) sub.uvs.push({ 0.25f, 0.75f });

	PolyMesh merged = mesh::op_merge_coplanar(&sub);
	defer merged.free();

	MeshInvariants inv = mesh::check_invariants(&merged);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.genus, 0);
	test::eq(inv.faces, (sz)6);
	test::eq(inv.verts, (sz)8);
	test::eq(inv.edges, (sz)12);
	test::eq_approx(inv.volume, 1.0, delta: 1e-9);
	test::eq_approx(inv.surface_area, 6.0, delta: 1e-9);

	// Metadata preserved, stale UVs cleared after topology change.
	test::eq(merged.smooth_shading, false);
	test::eq_approx(merged.smooth_angle_deg, 22.5f, delta: 1e-6);
	test::eq_approx(merged.pivot.x, 0.2, delta: 1e-9);
	test::eq_approx(merged.pivot.y, -0.3, delta: 1e-9);
	test::eq_approx(merged.pivot.z, 0.4, delta: 1e-9);
	test::eq(merged.uvs.len(), (sz)0);

	// Also verify arbitrarily rotated subdivided cube collapses back cleanly to 6 quads, 8 verts.
	PolyMesh rot = sub.clone(mem);
	defer rot.free();
	rot.transform(kmath::mat4d_translate({ 1.5, -2.0, 0.7 }).mul(kmath::mat4d_rotate_euler_deg({ 37.0, 53.0, 21.0 })));

	PolyMesh rot_merged = mesh::op_merge_coplanar(&rot);
	defer rot_merged.free();
	MeshInvariants inv_rot = mesh::check_invariants(&rot_merged);
	test::eq(inv_rot.ok, true);
	test::eq(inv_rot.faces, (sz)6);
	test::eq(inv_rot.verts, (sz)8);
	test::eq_approx(inv_rot.volume, 1.0, delta: 1e-9);
	test::eq_approx(inv_rot.surface_area, 6.0, delta: 1e-9);
}

fn void test_multi_material_subdivided_cube_preserves_boundaries()
{
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer cube.free();
	PolyMesh sub = mesh::op_subdivide_linear(&cube, 2)!!;
	defer sub.free();

	// Assign MatId 1 to top half (centroid.y > 0) and MatId 2 to bottom half (centroid.y < 0).
	for (sz fi = 0; fi < sub.faces.len(); fi++)
	{
		Vec3d c = mesh::face_centroid(&sub, fi);
		sub.faces[fi].material = c.y >= 0.0 ? (MatId)1 : (MatId)2;
	}

	PolyMesh merged = mesh::op_merge_coplanar(&sub);
	defer merged.free();

	MeshInvariants inv = mesh::check_invariants(&merged);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.genus, 0);
	// Top + bottom + 4 upper side halves + 4 lower side halves = 10 quads, 12 verts.
	test::eq(inv.faces, (sz)10);
	test::eq(inv.verts, (sz)12);
	test::eq_approx(inv.volume, 1.0, delta: 1e-9);
	test::eq_approx(inv.surface_area, 6.0, delta: 1e-9);

	sz mat1_count = 0;
	sz mat2_count = 0;
	double mat1_area = 0.0;
	double mat2_area = 0.0;
	for (sz fi = 0; fi < merged.faces.len(); fi++)
	{
		if (merged.faces[fi].material == (MatId)1)
		{
			mat1_count++;
			mat1_area += merged.face_area(fi);
		}
		else if (merged.faces[fi].material == (MatId)2)
		{
			mat2_count++;
			mat2_area += merged.face_area(fi);
		}
	}
	test::eq(mat1_count, (sz)5);
	test::eq(mat2_count, (sz)5);
	test::eq_approx(mat1_area, 3.0, delta: 1e-9);
	test::eq_approx(mat2_area, 3.0, delta: 1e-9);
	@assert_clean_triangulation(&merged, 6.0);

	// Asymmetric split: only the +Z front face is split across y = 0 (MatId 1 vs 2),
	// while the other 5 faces stay MatId 0 -> neighboring +X/-X faces MUST retain the
	// equator T-junction vertex and pick a non-degenerate fan apex.
	PolyMesh asym = mesh::op_subdivide_linear(&cube, 1)!!;
	defer asym.free();
	for (sz fi = 0; fi < asym.faces.len(); fi++)
	{
		Vec3d n = asym.face_normal(fi);
		Vec3d c = mesh::face_centroid(&asym, fi);
		if (n.z > 0.9)
		{
			asym.faces[fi].material = c.y >= 0.0 ? (MatId)1 : (MatId)2;
		}
		else
		{
			asym.faces[fi].material = (MatId)0;
		}
	}

	PolyMesh asym_merged = mesh::op_merge_coplanar(&asym);
	defer asym_merged.free();
	MeshInvariants inv_asym = mesh::check_invariants(&asym_merged);
	test::eq(inv_asym.ok, true);
	test::eq(inv_asym.watertight, true);
	test::eq(inv_asym.consistent_winding, true);
	test::eq(inv_asym.genus, 0);
	test::eq(inv_asym.faces, (sz)7);
	test::eq(inv_asym.verts, (sz)10);
	test::eq_approx(inv_asym.volume, 1.0, delta: 1e-9);
	test::eq_approx(inv_asym.surface_area, 6.0, delta: 1e-9);
	@assert_clean_triangulation(&asym_merged, 6.0);
}

fn void test_concave_l_prism_and_holed_plate_subdivided()
{
	// Concave L-prism: outer area = 2*2 - 1*1 = 3.0, height = 1.0 => volume = 3.0,
	// perimeter = 2 + 1 + 1 + 1 + 1 + 2 = 8.0 => surface area = 2*3 + 8*1 = 14.0.
	Vec2d[6] l_outer = {
		{ 0.0, 0.0 },
		{ 2.0, 0.0 },
		{ 2.0, 1.0 },
		{ 1.0, 1.0 },
		{ 1.0, 2.0 },
		{ 0.0, 2.0 },
	};
	PolyMesh l_prism = mesh::build_extrude2d(l_outer[..], 0.0, 1.0, axis: Y)!!;
	defer l_prism.free();
	MeshInvariants inv_l0 = mesh::check_invariants(&l_prism);
	test::eq(inv_l0.ok, true);
	test::eq_approx(inv_l0.volume, 3.0, delta: 1e-9);

	PolyMesh l_sub = mesh::op_subdivide_linear(&l_prism, 1)!!;
	defer l_sub.free();
	test::gt(l_sub.faces.len(), (sz)40);

	PolyMesh l_merged = mesh::op_merge_coplanar(&l_sub);
	defer l_merged.free();
	MeshInvariants inv_l = mesh::check_invariants(&l_merged);
	test::eq(inv_l.ok, true);
	test::eq(inv_l.watertight, true);
	test::eq(inv_l.consistent_winding, true);
	test::eq(inv_l.genus, 0);
	test::eq(inv_l.faces, (sz)14);
	test::eq(inv_l.verts, (sz)12);
	test::eq_approx(inv_l.volume, 3.0, delta: 1e-9);
	test::eq_approx(inv_l.surface_area, 14.0, delta: 1e-9);
	@assert_clean_triangulation(&l_merged, 14.0);

	// Plate with square through-hole (genus == 1):
	// outer 2x2 (area 4.0), inner hole 0.8x0.8 (area 0.64), height 0.5.
	// volume = 0.5 * (4.0 - 0.64) = 1.68.
	// surface area = 2 * 3.36 + (8.0 + 3.2) * 0.5 = 6.72 + 5.6 = 12.32.
	Vec2d[4] plate_outer = {
		{ -1.0, -1.0 },
		{  1.0, -1.0 },
		{  1.0,  1.0 },
		{ -1.0,  1.0 },
	};
	Vec2d[4] plate_hole = {
		{ -0.4, -0.4 },
		{  0.4, -0.4 },
		{  0.4,  0.4 },
		{ -0.4,  0.4 },
	};
	Vec2d[][1] holes = { plate_hole[..] };

	PolyMesh plate = mesh::build_extrude2d(plate_outer[..], 0.0, 0.5, holes[..], axis: Y)!!;
	defer plate.free();
	MeshInvariants inv_p0 = mesh::check_invariants(&plate);
	test::eq(inv_p0.ok, true);
	test::eq(inv_p0.genus, 1);
	test::eq_approx(inv_p0.volume, 1.68, delta: 1e-9);

	PolyMesh plate_sub = mesh::op_subdivide_linear(&plate, 1)!!;
	defer plate_sub.free();
	test::gt(plate_sub.faces.len(), (sz)60);

	PolyMesh plate_merged = mesh::op_merge_coplanar(&plate_sub);
	defer plate_merged.free();
	MeshInvariants inv_p = mesh::check_invariants(&plate_merged);
	test::eq(inv_p.ok, true);
	test::eq(inv_p.watertight, true);
	test::eq(inv_p.consistent_winding, true);
	test::eq(inv_p.genus, 1);
	test::eq(inv_p.faces, (sz)24);
	test::eq(inv_p.verts, (sz)16);
	test::eq_approx(inv_p.volume, 1.68, delta: 1e-9);
	test::eq_approx(inv_p.surface_area, 12.32, delta: 1e-9);
	@assert_clean_triangulation(&plate_merged, 12.32);

	// Plate with TWO inner holes (genus == 2) subdivided once.
	Vec2d[4] hole_left = {
		{ -0.7, -0.3 },
		{ -0.2, -0.3 },
		{ -0.2,  0.3 },
		{ -0.7,  0.3 },
	};
	Vec2d[4] hole_right = {
		{ 0.2, -0.3 },
		{ 0.7, -0.3 },
		{ 0.7,  0.3 },
		{ 0.2,  0.3 },
	};
	Vec2d[][2] two_holes = { hole_left[..], hole_right[..] };

	PolyMesh plate2 = mesh::build_extrude2d(plate_outer[..], 0.0, 0.5, two_holes[..], axis: Y)!!;
	defer plate2.free();
	MeshInvariants inv_p2_orig = mesh::check_invariants(&plate2);
	test::eq(inv_p2_orig.ok, true);
	test::eq(inv_p2_orig.genus, 2);

	PolyMesh plate2_sub = mesh::op_subdivide_linear(&plate2, 1)!!;
	defer plate2_sub.free();

	PolyMesh plate2_merged = mesh::op_merge_coplanar(&plate2_sub);
	defer plate2_merged.free();
	MeshInvariants inv_p2 = mesh::check_invariants(&plate2_merged);
	test::eq(inv_p2.ok, true);
	test::eq(inv_p2.genus, 2);
	test::lt(inv_p2.faces, plate2_sub.faces.len() / 2);
	test::eq_approx(inv_p2.volume, inv_p2_orig.volume, delta: 1e-9);
	test::eq_approx(inv_p2.surface_area, inv_p2_orig.surface_area, delta: 1e-9);
	@assert_clean_triangulation(&plate2_merged, inv_p2_orig.surface_area);
}

fn void test_curved_sphere_and_cylinder_not_falsely_merged()
{
	// UV sphere: curved faces must stay untouched.
	PolyMesh sphere = mesh::prim_sphere(1.0, 24, 16)!!;
	defer sphere.free();
	MeshInvariants inv_s0 = mesh::check_invariants(&sphere);
	test::eq(inv_s0.ok, true);

	PolyMesh sphere_m = mesh::op_merge_coplanar(&sphere);
	defer sphere_m.free();
	MeshInvariants inv_s1 = mesh::check_invariants(&sphere_m);
	test::eq(inv_s1.ok, true);
	test::eq(inv_s1.faces, inv_s0.faces);
	test::eq(inv_s1.verts, inv_s0.verts);
	test::eq_approx(inv_s1.volume, inv_s0.volume, delta: 1e-9);

	// Even with a generous angular tolerance on a dense sphere, the plane distance
	// check prevents creeping across curved facets into one giant fake plane.
	PolyMesh dense_sphere = mesh::prim_sphere(1.0, 64, 32)!!;
	defer dense_sphere.free();
	MeshInvariants inv_ds0 = mesh::check_invariants(&dense_sphere);

	PolyMesh dense_m = mesh::op_merge_coplanar(&dense_sphere, normal_tol_deg: 10.0);
	defer dense_m.free();
	MeshInvariants inv_ds1 = mesh::check_invariants(&dense_m);
	test::eq(inv_ds1.ok, true);
	test::eq(inv_ds1.faces, inv_ds0.faces);
	test::eq_approx(inv_ds1.volume, inv_ds0.volume, delta: 1e-9);

	// Unsubdivided cylinder: 24 side quads + 2 caps stay completely intact (including UVs).
	PolyMesh cyl = mesh::prim_cyl(0.5, 2.0, 24)!!;
	defer cyl.free();
	for (sz i = 0; i < cyl.face_verts.len(); i++) cyl.uvs.push({ 0.5f, 0.5f });
	MeshInvariants inv_c0 = mesh::check_invariants(&cyl);
	test::eq(inv_c0.ok, true);
	test::eq(inv_c0.faces, (sz)26);

	PolyMesh cyl_m = mesh::op_merge_coplanar(&cyl);
	defer cyl_m.free();
	MeshInvariants inv_c1 = mesh::check_invariants(&cyl_m);
	test::eq(inv_c1.ok, true);
	test::eq(inv_c1.faces, (sz)26);
	test::eq(inv_c1.verts, inv_c0.verts);
	test::eq(cyl_m.uvs.len(), cyl.uvs.len());
	test::eq_approx(inv_c1.volume, inv_c0.volume, delta: 1e-9);

	// Subdivided cylinder: planar caps collapse back to 1 n-gon each and each subdivided
	// flat side quad merges back to 1 quad, while curved adjacent sides do NOT merge.
	PolyMesh cyl_sub = mesh::op_subdivide_linear(&cyl, 1)!!;
	defer cyl_sub.free();
	test::gt(cyl_sub.faces.len(), (sz)100);

	PolyMesh cyl_sub_m = mesh::op_merge_coplanar(&cyl_sub);
	defer cyl_sub_m.free();
	MeshInvariants inv_cs = mesh::check_invariants(&cyl_sub_m);
	test::eq(inv_cs.ok, true);
	test::eq(inv_cs.faces, (sz)26);
	test::eq(inv_cs.verts, (sz)48);
	test::eq_approx(inv_cs.volume, inv_c0.volume, delta: 1e-9);
	test::eq_approx(inv_cs.surface_area, inv_c0.surface_area, delta: 1e-9);
}

fn void test_open_plane_disjoint_and_trivial_meshes()
{
	// Open subdivided plane (16 quads, 25 verts) collapses to 1 quad, 4 verts.
	PolyMesh plane = mesh::prim_plane(2.0, 3.0, 4, 4)!!;
	defer plane.free();
	test::eq(plane.faces.len(), (sz)16);
	test::eq(plane.verts.len(), (sz)25);

	PolyMesh plane_m = mesh::op_merge_coplanar(&plane);
	defer plane_m.free();
	test::eq(plane_m.faces.len(), (sz)1);
	test::eq(plane_m.verts.len(), (sz)4);
	test::eq_approx(plane_m.face_area(0), 6.0, delta: 1e-9);
	test::eq_approx(plane_m.face_normal(0).y, 1.0, delta: 1e-9);

	// Single-face and empty meshes clone cleanly without error.
	PolyMesh single = mesh::op_merge_coplanar(&plane_m);
	defer single.free();
	test::eq(single.faces.len(), (sz)1);
	test::eq(single.verts.len(), (sz)4);

	PolyMesh empty;
	empty.init(mem);
	defer empty.free();
	PolyMesh empty_m = mesh::op_merge_coplanar(&empty);
	defer empty_m.free();
	test::eq(empty_m.faces.len(), (sz)0);
	test::eq(empty_m.verts.len(), (sz)0);

	// Two disjoint subdivided cubes stay two independent watertight shells.
	PolyMesh a = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer a.free();
	PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer b.free();
	b.transform(kmath::mat4d_translate({ 3.0, 0.0, 0.0 }));
	a.append(&b);

	PolyMesh ab_sub = mesh::op_subdivide_linear(&a, 1)!!;
	defer ab_sub.free();
	PolyMesh ab_m = mesh::op_merge_coplanar(&ab_sub);
	defer ab_m.free();

	MeshInvariants inv_ab = mesh::check_invariants(&ab_m);
	test::eq(inv_ab.ok, true);
	test::eq(inv_ab.faces, (sz)12);
	test::eq(inv_ab.verts, (sz)16);
	test::eq(inv_ab.genus, 0);
	test::eq_approx(inv_ab.volume, 2.0, delta: 1e-9);
}

fn void test_pinch_vertices_and_concentric_material_islands()
{
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer cube.free();

	// Case 1: Two diagonally touching interior MatId 2 holes inside one MatId 1 top face
	// (tests pinch vertex between two inner hole loops on a watertight manifold cube).
	PolyMesh sub2 = mesh::op_subdivide_linear(&cube, 2)!!;
	defer sub2.free();
	for (sz fi = 0; fi < sub2.faces.len(); fi++)
	{
		Vec3d n = sub2.face_normal(fi);
		Vec3d c = mesh::face_centroid(&sub2, fi);
		if (n.y > 0.9)
		{
			bool hole_a = c.x > -0.25 && c.x < 0.0 && c.z > -0.25 && c.z < 0.0;
			bool hole_b = c.x > 0.0 && c.x < 0.25 && c.z > 0.0 && c.z < 0.25;
			sub2.faces[fi].material = (hole_a || hole_b) ? (MatId)2 : (MatId)1;
		}
		else
		{
			sub2.faces[fi].material = (MatId)0;
		}
	}

	PolyMesh m1 = mesh::op_merge_coplanar(&sub2);
	defer m1.free();
	MeshInvariants inv1 = mesh::check_invariants(&m1);
	test::eq(inv1.ok, true);
	test::eq(inv1.watertight, true);
	test::eq(inv1.consistent_winding, true);
	test::eq(inv1.genus, 0);
	test::eq(inv1.faces, (sz)19);
	test::eq_approx(inv1.volume, 1.0, delta: 1e-9);
	test::eq_approx(inv1.surface_area, 6.0, delta: 1e-9);
	@assert_clean_triangulation(&m1, 6.0);

	// Case 2: Inner hole touching the outer boundary of a region at one pinch vertex
	// (cells (0,0) and (1,1) are MatId 2 while the other 14 top quads are MatId 1).
	PolyMesh sub2b = mesh::op_subdivide_linear(&cube, 2)!!;
	defer sub2b.free();
	for (sz fi = 0; fi < sub2b.faces.len(); fi++)
	{
		Vec3d n = sub2b.face_normal(fi);
		Vec3d c = mesh::face_centroid(&sub2b, fi);
		if (n.y > 0.9)
		{
			bool corner = c.x < -0.25 && c.z < -0.25;
			bool inner = c.x > -0.25 && c.x < 0.0 && c.z > -0.25 && c.z < 0.0;
			sub2b.faces[fi].material = (corner || inner) ? (MatId)2 : (MatId)1;
		}
		else
		{
			sub2b.faces[fi].material = (MatId)0;
		}
	}

	PolyMesh m2 = mesh::op_merge_coplanar(&sub2b);
	defer m2.free();
	MeshInvariants inv2 = mesh::check_invariants(&m2);
	test::eq(inv2.ok, true);
	test::eq(inv2.watertight, true);
	test::eq(inv2.consistent_winding, true);
	test::eq(inv2.genus, 0);
	test::eq(inv2.faces, (sz)15);
	test::eq_approx(inv2.volume, 1.0, delta: 1e-9);
	test::eq_approx(inv2.surface_area, 6.0, delta: 1e-9);
	@assert_clean_triangulation(&m2, 6.0);

	// Case 3: Top face with kept collinear T-junction vertices on ALL 4 edges
	// (no single fan apex avoids zero-area fan triangles -> must fall back to clean ear-clipping).
	PolyMesh sub2c = mesh::op_subdivide_linear(&cube, 2)!!;
	defer sub2c.free();
	for (sz fi = 0; fi < sub2c.faces.len(); fi++)
	{
		Vec3d n = sub2c.face_normal(fi);
		Vec3d c = mesh::face_centroid(&sub2c, fi);
		if (math::abs(n.y) > 0.9)
		{
			sub2c.faces[fi].material = (MatId)0;
		}
		else
		{
			// Alternate materials across every column along the perimeter so every top rim
			// vertex becomes a degree-3 material junction.
			double coord = math::abs(n.z) > 0.9 ? c.x : c.z;
			int col = (int)math::floor((coord + 0.5) * 4.0);
			sub2c.faces[fi].material = (col % 2 == 0) ? (MatId)1 : (MatId)2;
		}
	}

	PolyMesh m3 = mesh::op_merge_coplanar(&sub2c);
	defer m3.free();
	MeshInvariants inv3 = mesh::check_invariants(&m3);
	test::eq(inv3.ok, true);
	test::eq(inv3.watertight, true);
	test::eq(inv3.consistent_winding, true);
	test::eq(inv3.genus, 0);
	test::eq(inv3.faces, (sz)44);
	test::eq_approx(inv3.volume, 1.0, delta: 1e-9);
	test::eq_approx(inv3.surface_area, 6.0, delta: 1e-9);
	@assert_clean_triangulation(&m3, 6.0);

	// Case 4: Concentric nested island (Mat 1 outer frame -> Mat 2 middle frame -> Mat 1 inner square).
	PolyMesh sub3 = mesh::op_subdivide_linear(&cube, 3)!!;
	defer sub3.free();
	for (sz fi = 0; fi < sub3.faces.len(); fi++)
	{
		Vec3d n = sub3.face_normal(fi);
		Vec3d c = mesh::face_centroid(&sub3, fi);
		if (n.y > 0.9)
		{
			double r = math::max(math::abs(c.x), math::abs(c.z));
			if (r < 0.125) { sub3.faces[fi].material = (MatId)1; }
			else if (r < 0.375) { sub3.faces[fi].material = (MatId)2; }
			else { sub3.faces[fi].material = (MatId)1; }
		}
		else
		{
			sub3.faces[fi].material = (MatId)0;
		}
	}

	PolyMesh m4 = mesh::op_merge_coplanar(&sub3);
	defer m4.free();
	MeshInvariants inv4 = mesh::check_invariants(&m4);
	test::eq(inv4.ok, true);
	test::eq(inv4.watertight, true);
	test::eq(inv4.consistent_winding, true);
	test::eq(inv4.genus, 0);
	test::eq(inv4.faces, (sz)22);
	test::eq_approx(inv4.volume, 1.0, delta: 1e-9);
	test::eq_approx(inv4.surface_area, 6.0, delta: 1e-9);
	@assert_clean_triangulation(&m4, 6.0);
}

fn void test_collinear_reflex_hole_bridge_and_comb_concave()
{
	// Outer polygon has a reflex notch protruding straight into the +x ray from the hole's
	// rightmost vertex (tests collinear-safe ray visibility bridging).
	Vec2d[8] outer = {
		{ -2.0, -2.0 },
		{  2.0, -2.0 },
		{  2.0, -0.5 },
		{  0.8,  0.2 }, // reflex vertex directly on y = 0.2 ray from hole's rightmost corner!
		{  2.0,  0.9 },
		{  2.0,  2.0 },
		{ -2.0,  2.0 },
		{ -2.0,  0.0 },
	};
	Vec2d[4] hole = {
		{ -1.2, -0.4 },
		{ -0.2, -0.4 },
		{ -0.2,  0.2 }, // rightmost + topmost vertex at (-0.2, 0.2)
		{ -1.2,  0.2 },
	};
	Vec2d[][1] holes = { hole[..] };

	PolyMesh solid = mesh::build_extrude2d(outer[..], 0.0, 0.4, holes[..], axis: Y)!!;
	defer solid.free();
	MeshInvariants inv0 = mesh::check_invariants(&solid);
	test::eq(inv0.ok, true);
	test::eq(inv0.genus, 1);

	PolyMesh sub = mesh::op_subdivide_linear(&solid, 1)!!;
	defer sub.free();

	PolyMesh merged = mesh::op_merge_coplanar(&sub);
	defer merged.free();
	MeshInvariants inv1 = mesh::check_invariants(&merged);
	test::eq(inv1.ok, true);
	test::eq(inv1.watertight, true);
	test::eq(inv1.consistent_winding, true);
	test::eq(inv1.genus, 1);
	test::eq(inv1.faces, (sz)33);
	test::eq_approx(inv1.volume, inv0.volume, delta: 1e-9);
	test::eq_approx(inv1.surface_area, inv0.surface_area, delta: 1e-9);
	@assert_clean_triangulation(&merged, inv0.surface_area);

	// Arbitrarily rotated holed reflex solid still bridges and ear-clips cleanly.
	PolyMesh rot = sub.clone(mem);
	defer rot.free();
	rot.transform(kmath::mat4d_rotate_euler_deg({ 41.0, 29.0, 67.0 }));
	PolyMesh rot_m = mesh::op_merge_coplanar(&rot);
	defer rot_m.free();
	MeshInvariants inv_r = mesh::check_invariants(&rot_m);
	test::eq(inv_r.ok, true);
	test::eq(inv_r.genus, 1);
	test::eq(inv_r.faces, (sz)33);
	test::eq_approx(inv_r.volume, inv0.volume, delta: 1e-9);
	test::eq_approx(inv_r.surface_area, inv0.surface_area, delta: 1e-9);
	@assert_clean_triangulation(&rot_m, inv0.surface_area);
}

fn void test_coplanar_tracking_allocator_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		defer cube.free();

		PolyMesh sub = mesh::op_subdivide_linear(&cube, 2, &tracker)!!;
		defer sub.free();

		PolyMesh m_cube = mesh::op_merge_coplanar(&sub, 0.5, &tracker);
		defer m_cube.free();
		test::eq(m_cube.faces.len(), (sz)6);
		test::eq(m_cube.verts.len(), (sz)8);

		// Multi-material subdivided cube.
		for (sz fi = 0; fi < sub.faces.len(); fi++)
		{
			sub.faces[fi].material = mesh::face_centroid(&sub, fi).y >= 0.0 ? (MatId)1 : (MatId)2;
		}
		PolyMesh m_mat = mesh::op_merge_coplanar(&sub, 0.5, &tracker);
		defer m_mat.free();
		test::eq(m_mat.faces.len(), (sz)10);

		// Holed plate subdivided.
		Vec2d[4] outer = { { -1.0, -1.0 }, { 1.0, -1.0 }, { 1.0, 1.0 }, { -1.0, 1.0 } };
		Vec2d[4] hole = { { -0.4, -0.4 }, { 0.4, -0.4 }, { 0.4, 0.4 }, { -0.4, 0.4 } };
		Vec2d[][1] holes = { hole[..] };
		PolyMesh plate = mesh::build_extrude2d(outer[..], 0.0, 0.5, holes[..], Y, &tracker)!!;
		defer plate.free();
		PolyMesh plate_sub = mesh::op_subdivide_linear(&plate, 1, &tracker)!!;
		defer plate_sub.free();
		PolyMesh m_plate = mesh::op_merge_coplanar(&plate_sub, 0.5, &tracker);
		defer m_plate.free();
		test::eq(mesh::check_invariants(&m_plate).genus, 1);

		// Curved sphere (no-op clone path).
		PolyMesh sphere = mesh::prim_sphere(1.0, 16, 12, &tracker)!!;
		defer sphere.free();
		PolyMesh m_sphere = mesh::op_merge_coplanar(&sphere, 0.5, &tracker);
		defer m_sphere.free();
		test::eq(m_sphere.faces.len(), sphere.faces.len());

		// Open plane.
		PolyMesh plane = mesh::prim_plane(2.0, 2.0, 3, 3, &tracker)!!;
		defer plane.free();
		PolyMesh m_plane = mesh::op_merge_coplanar(&plane, 0.5, &tracker);
		defer m_plane.free();
		test::eq(m_plane.faces.len(), (sz)1);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}
