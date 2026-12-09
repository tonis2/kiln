module kiln_core_test @test;

import std::core::test;
import std::math;
import kiln::kmath;
import kiln::mesh;

fn void test_mat4_transform_and_mirror()
{
	Mat4d tr = kmath::mat4d_translate({ 1, 2, 3 });
	Vec3d p = tr.mul_point({ 4, 5, 6 });
	test::eq_approx(p.x, 5.0, delta: 1e-9);
	test::eq_approx(p.y, 7.0, delta: 1e-9);
	test::eq_approx(p.z, 9.0, delta: 1e-9);

	Mat4d ry = kmath::mat4d_rotate_euler_deg({ 0, 90, 0 });
	Vec3d r = ry.mul_point({ 1, 0, 0 });
	test::eq_approx(r.x, 0.0, delta: 1e-9);
	test::eq_approx(r.y, 0.0, delta: 1e-9);
	test::eq_approx(r.z, -1.0, delta: 1e-9);

	Mat4d mir = kmath::mat4d_scale({ -1, 1, 1 });
	test::lt(mir.det3(), 0.0);
}

fn void test_hex_color_and_det_rand()
{
	Vec4f c = kmath::parse_hex_color("#ff8000")!!;
	test::eq_approx(c.x, 1.0, delta: 1e-5);
	test::eq_approx(c.y, 128.0 / 255.0, delta: 1e-5);
	test::eq_approx(c.z, 0.0, delta: 1e-5);
	test::eq_approx(c.w, 1.0, delta: 1e-5);

	test::@error(kmath::parse_hex_color("nothex"), kmath::INVALID_HEX_COLOR);

	double r1 = kmath::det_rand(42, 7);
	double r2 = kmath::det_rand(42, 7);
	double r3 = kmath::det_rand(43, 7);
	test::eq(r1, r2);
	test::ne(r1, r3);
	test::ge(r1, 0.0);
	test::lt(r1, 1.0);
}

fn void test_unit_cube_invariants_and_triangulate()
{
	PolyMesh cube;
	cube.init(mem);
	defer cube.free();

	// 8 corners of a 1x1x1 cube centered at origin.
	cube.add_vert({ -0.5, -0.5, -0.5 }); // 0
	cube.add_vert({  0.5, -0.5, -0.5 }); // 1
	cube.add_vert({  0.5,  0.5, -0.5 }); // 2
	cube.add_vert({ -0.5,  0.5, -0.5 }); // 3
	cube.add_vert({ -0.5, -0.5,  0.5 }); // 4
	cube.add_vert({  0.5, -0.5,  0.5 }); // 5
	cube.add_vert({  0.5,  0.5,  0.5 }); // 6
	cube.add_vert({ -0.5,  0.5,  0.5 }); // 7

	// CCW outward faces in right-handed Y-up.
	cube.add_face({ 4, 5, 6, 7 }); // +Z front
	cube.add_face({ 1, 0, 3, 2 }); // -Z back
	cube.add_face({ 5, 1, 2, 6 }); // +X right
	cube.add_face({ 0, 4, 7, 3 }); // -X left
	cube.add_face({ 7, 6, 2, 3 }); // +Y top
	cube.add_face({ 0, 1, 5, 4 }); // -Y bottom

	MeshInvariants inv = mesh::check_invariants(&cube);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.boundary_edges, 0);
	test::eq(inv.non_manifold_edges, 0);
	test::eq(inv.genus, 0);
	test::eq_approx(inv.volume, 1.0, delta: 1e-9);
	test::eq_approx(inv.surface_area, 6.0, delta: 1e-9);

	// Mirror transform must preserve outward winding.
	cube.transform(kmath::mat4d_scale({ -1, 1, 1 }));
	MeshInvariants inv_mir = mesh::check_invariants(&cube);
	test::eq(inv_mir.ok, true);
	test::eq_approx(inv_mir.volume, 1.0, delta: 1e-9);

	TriMesh tri = cube.triangulate(mem);
	defer tri.free();
	test::eq(tri.indices.len(), 36);
	test::eq(tri.tri_materials.len(), 12);

	// Disjoint multi-shell mesh of two cubes still has genus 0.
	PolyMesh pair = cube.clone(mem);
	defer pair.free();
	PolyMesh second = cube.clone(mem);
	defer second.free();
	second.transform(kmath::mat4d_translate({ 5, 0, 0 }));
	pair.append(&second);
	MeshInvariants inv_pair = mesh::check_invariants(&pair);
	test::eq(inv_pair.ok, true);
	test::eq(inv_pair.genus, 0);
	test::eq_approx(inv_pair.volume, 2.0, delta: 1e-9);
}

fn void test_scene_clone_and_remove()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId steel = scene.upsert_material({ .name = "steel", .base_color = { 0.7f, 0.7f, 0.75f, 1.0f }, .metallic = 0.9f, .roughness = 0.25f });
	test::eq(scene.find_material("steel")!!, steel);

	PolyMesh m;
	m.init(mem);
	m.add_vert({ 0, 0, 0 });
	m.add_vert({ 1, 0, 0 });
	m.add_vert({ 0, 1, 0 });
	m.add_face({ 0, 1, 2 }, steel);
	scene.set_part("tri", m);

	Scene snap = scene.clone(mem);
	defer snap.free();
	test::eq(scene.remove_part("tri"), true);
	test::@error(scene.find_part("tri"), mesh::PART_NOT_FOUND);
	test::eq(snap.find_part("tri")!!.mesh.faces.len(), 1);
}
