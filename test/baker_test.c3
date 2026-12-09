module kiln_baker_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;
import kiln::tex;

// Assign non-overlapping per-face grid UVs to any quad-only mesh.
macro void assign_grid_quad_uvs(PolyMesh* m, int cols, int rows)
{
	m.uvs.clear();
	m.uvs.reserve(m.face_verts.len());
	float cw = 1.0f / (float)cols;
	float ch = 1.0f / (float)rows;
	float pad = 0.04f;

	foreach (fi, f : m.faces)
	{
		int col = (int)(fi % (sz)cols);
		int row = (int)(fi / (sz)cols);
		float u0 = ((float)col + pad) * cw;
		float u1 = ((float)col + 1.0f - pad) * cw;
		float v0 = ((float)row + pad) * ch;
		float v1 = ((float)row + 1.0f - pad) * ch;

		// Standard quad corner order `(u0,v0), (u1,v0), (u1,v1), (u0,v1)`.
		m.uvs.push({ u0, v0 });
		m.uvs.push({ u1, v0 });
		m.uvs.push({ u1, v1 });
		m.uvs.push({ u0, v1 });
		for (sz k = 4; k < f.count; k++) m.uvs.push({ u0, v0 });
	}
}

macro Vec2f grid_face_uv(int face_idx, int cols, int rows, float s, float t)
{
	float cw = 1.0f / (float)cols;
	float ch = 1.0f / (float)rows;
	float pad = 0.04f;
	int col = face_idx % cols;
	int row = face_idx / cols;
	float u0 = ((float)col + pad) * cw;
	float u1 = ((float)col + 1.0f - pad) * cw;
	float v0 = ((float)row + pad) * ch;
	float v1 = ((float)row + 1.0f - pad) * ch;
	return { u0 + (u1 - u0) * s, v0 + (v1 - v0) * t };
}

macro sz uv_to_texel(BakedMaps* maps, Vec2f uv)
{
	int x = math::clamp((int)math::floor(uv.x * (float)maps.width), 0, (int)maps.width - 1);
	int y = math::clamp((int)math::floor(uv.y * (float)maps.height), 0, (int)maps.height - 1);
	return (sz)y * (sz)maps.width + (sz)x;
}

macro PolyMesh make_uv_box(double w, double h, double d, Allocator allocator = mem)
{
	PolyMesh box = mesh::prim_box(w, h, d, allocator)!!;
	assign_grid_quad_uvs(&box, 3, 2);
	return box;
}

// Watertight 10-quad L-shaped solid with a 90-degree inner concave crease along
// `x = 1, y = 1, z in [-0.5, 0.5]` between face 6 (+Y shelf) and face 7 (+X wall).
macro PolyMesh make_uv_l_shape(Allocator allocator = mem)
{
	PolyMesh m;
	m.init(allocator);

	// Front ring (`z = +0.5`).
	m.add_vert({ 0.0, 0.0,  0.5 }); // 0
	m.add_vert({ 2.0, 0.0,  0.5 }); // 1
	m.add_vert({ 2.0, 1.0,  0.5 }); // 2
	m.add_vert({ 1.0, 1.0,  0.5 }); // 3 (inner concave corner)
	m.add_vert({ 1.0, 2.0,  0.5 }); // 4
	m.add_vert({ 0.0, 2.0,  0.5 }); // 5

	// Back ring (`z = -0.5`).
	m.add_vert({ 0.0, 0.0, -0.5 }); // 6
	m.add_vert({ 2.0, 0.0, -0.5 }); // 7
	m.add_vert({ 2.0, 1.0, -0.5 }); // 8
	m.add_vert({ 1.0, 1.0, -0.5 }); // 9 (inner concave corner)
	m.add_vert({ 1.0, 2.0, -0.5 }); // 10
	m.add_vert({ 0.0, 2.0, -0.5 }); // 11

	m.add_face({ 0, 1, 2, 3 });   // 0: +Z front lower
	m.add_face({ 0, 3, 4, 5 });   // 1: +Z front upper
	m.add_face({ 9, 8, 7, 6 });   // 2: -Z back lower
	m.add_face({ 11, 10, 9, 6 }); // 3: -Z back upper
	m.add_face({ 6, 7, 1, 0 });   // 4: -Y bottom
	m.add_face({ 7, 8, 2, 1 });   // 5: +X lower right
	m.add_face({ 8, 9, 3, 2 });   // 6: +Y inner shelf (crease along v1->v2 = 9->3, s=1)
	m.add_face({ 9, 10, 4, 3 });  // 7: +X inner wall  (crease along v3->v0 = 3->9, s=0)
	m.add_face({ 10, 11, 5, 4 }); // 8: +Y top cap
	m.add_face({ 11, 6, 0, 5 });  // 9: -X outer left

	assign_grid_quad_uvs(&m, 4, 3);
	return m;
}

macro PolyMesh make_subrect_quad(Allocator allocator = mem)
{
	PolyMesh q = mesh::prim_plane(1.0, 1.0, 1, 1, allocator)!!;
	q.uvs.push({ 0.25f, 0.25f });
	q.uvs.push({ 0.75f, 0.25f });
	q.uvs.push({ 0.75f, 0.75f });
	q.uvs.push({ 0.25f, 0.75f });
	return q;
}

fn void test_missing_uvs_and_invalid_args()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();
	TriMesh tri = box.triangulate(mem);
	defer tri.free();

	test::@error(tex::bake_geometry_maps(&box, &tri, null, { .res = 32 }), tex::BAKE_NO_UVS);

	TriMesh empty_tri;
	empty_tri.init(mem);
	defer empty_tri.free();
	test::@error(tex::bake_geometry_maps(&box, &empty_tri, null, { .res = 32 }), tex::BAKE_INVALID_ARGS);

	PolyMesh uv_box = make_uv_box(1.0, 1.0, 1.0);
	defer uv_box.free();
	TriMesh uv_tri = uv_box.triangulate(mem);
	defer uv_tri.free();
	test::@error(
		tex::bake_geometry_maps(&uv_box, &uv_tri, null, { .res = 32, .ao_radius = float::nan }),
		tex::BAKE_INVALID_ARGS);
}

fn void test_cube_on_ground_plane_contact_ao_bbox_and_edge_wear()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	// Cube seated at y = 0..1 with a non-zero custom pivot to also verify world-space alignment.
	PolyMesh cube = make_uv_box(1.0, 1.0, 1.0);
	cube.transform(kmath::mat4d_translate({ 0.0, 0.5, 0.0 }));
	cube.pivot = { 2.5, -1.25, 0.75 };
	TriMesh cube_tri = cube.triangulate(mem);
	defer cube_tri.free();

	PolyMesh floor = mesh::prim_plane(8.0, 8.0, 1, 1)!!;
	scene.set_part("cube", cube);
	scene.set_part("floor", floor);
	PolyMesh* cube_ref = &scene.find_part("cube")!!.mesh;

	BakedMaps maps = tex::bake_geometry_maps(
		cube_ref,
		&cube_tri,
		&scene,
		{ .res = 128, .ao_samples = 32, .threads = 4 })!!;
	defer maps.free();

	test::eq(maps.width, 128u);
	test::eq(maps.height, 128u);
	test::eq_approx(maps.bbox_size.x, 1.0, delta: 1e-4);
	test::eq_approx(maps.bbox_size.y, 1.0, delta: 1e-4);
	test::eq_approx(maps.bbox_size.z, 1.0, delta: 1e-4);

	// prim_box face 4 is +Y top (`y = 1.0`), face 5 is -Y bottom (`y = 0.0`).
	sz top_center = uv_to_texel(&maps, grid_face_uv(4, 3, 2, 0.5f, 0.5f));
	sz bot_center = uv_to_texel(&maps, grid_face_uv(5, 3, 2, 0.5f, 0.5f));
	test::eq(maps.valid[top_center], true);
	test::eq(maps.valid[bot_center], true);

	// Top face sees open sky; bottom face sits flush on the ground plane.
	test::gt(maps.ao[top_center], 0.9f);
	test::lt(maps.ao[bot_center], 0.25f);
	test::gt(maps.ao[top_center] - maps.ao[bot_center], 0.65f);

	// Normalized Y-up bounding-box height and world position match world coordinates despite pivot.
	test::eq_approx(maps.bbox_norm[top_center].y, 1.0, delta: 1e-3);
	test::eq_approx(maps.bbox_norm[bot_center].y, 0.0, delta: 1e-3);
	test::eq_approx(maps.position[top_center].y, 1.0, delta: 1e-3);
	test::eq_approx(maps.position[bot_center].y, 0.0, delta: 1e-3);

	// Sharp convex edges & corners have high edge_wear; face centers have near-zero edge_wear.
	sz top_edge = uv_to_texel(&maps, grid_face_uv(4, 3, 2, 0.02f, 0.5f));
	sz top_corner = uv_to_texel(&maps, grid_face_uv(4, 3, 2, 0.02f, 0.02f));
	test::eq(maps.valid[top_edge], true);
	test::eq(maps.valid[top_corner], true);
	test::gt(maps.edge_wear[top_edge], 0.5f);
	test::gt(maps.edge_wear[top_corner], 0.5f);
	test::lt(maps.edge_wear[top_center], 0.1f);
	test::lt(maps.edge_wear[bot_center], 0.1f);

	// Normal and tangent form an orthonormal basis.
	Vec3f n = maps.normal[top_center];
	Vec4f t = maps.tangent[top_center];
	Vec3f tv = { t.x, t.y, t.z };
	test::eq_approx(n.length(), 1.0, delta: 1e-4);
	test::eq_approx(tv.length(), 1.0, delta: 1e-4);
	test::eq_approx(math::abs(n.dot(tv)), 0.0, delta: 1e-4);
	test::eq_approx(math::abs(t.w), 1.0, delta: 1e-4);

	// Side face (+Z front, face 0) shows ground contact shadow near y = 0 vs open sky near y = 1.
	sz front_low = uv_to_texel(&maps, grid_face_uv(0, 3, 2, 0.5f, 0.08f));
	sz front_high = uv_to_texel(&maps, grid_face_uv(0, 3, 2, 0.5f, 0.92f));
	test::eq(maps.valid[front_low], true);
	test::eq(maps.valid[front_high], true);
	test::lt(maps.ao[front_low], maps.ao[front_high] - 0.15f);
}

fn void test_gltf_uv_origin_tangents_and_hidden_occluders()
{
	// Verify glTF 2.0 UV convention: (0,0) -> top-left (col=0, row=0), (1,1) -> bottom-right.
	PolyMesh plane = mesh::prim_plane(2.0, 2.0, 1, 1)!!;
	defer plane.free();
	// prim_plane single quad face is { v00(-1,0,-1), v01(-1,0,+1), v11(+1,0,+1), v10(+1,0,-1) }.
	plane.uvs.push({ 0.0f, 0.0f }); // (-1, 0, -1) -> top-left
	plane.uvs.push({ 0.0f, 1.0f }); // (-1, 0, +1) -> bottom-left
	plane.uvs.push({ 1.0f, 1.0f }); // (+1, 0, +1) -> bottom-right
	plane.uvs.push({ 1.0f, 0.0f }); // (+1, 0, -1) -> top-right

	TriMesh ptri = plane.triangulate(mem);
	defer ptri.free();
	// Supply explicit tangents with negative handedness to verify tangent interpolation & sign.
	for (sz i = 0; i < ptri.positions.len(); i++) ptri.tangents.push({ 0.0f, 0.0f, 1.0f, -1.0f });

	// Add a hidden blocker right above the plane: hidden parts must NOT occlude AO.
	Scene scene;
	scene.init(mem);
	defer scene.free();
	scene.set_part("plane", plane.clone(mem));
	PolyMesh blocker = mesh::prim_box(2.0, 0.2, 2.0)!!;
	blocker.transform(kmath::mat4d_translate({ 0.0, 0.15, 0.0 }));
	scene.set_part("blocker", blocker, hidden: true);

	// Also verify resolution clamping (8 -> MIN_BAKE_RES = 32).
	BakedMaps maps = tex::bake_geometry_maps(
		&plane,
		&ptri,
		&scene,
		{ .res = 8, .ao_samples = 16, .no_dilation = true })!!;
	defer maps.free();

	test::eq(maps.width, tex::MIN_BAKE_RES);
	test::eq(maps.height, tex::MIN_BAKE_RES);

	sz tl = 0;
	sz br = (sz)(maps.height - 1) * (sz)maps.width + (sz)(maps.width - 1);
	test::eq(maps.valid[tl], true);
	test::eq(maps.valid[br], true);
	test::lt(maps.position[tl].x, -0.8f);
	test::lt(maps.position[tl].z, -0.8f);
	test::gt(maps.position[br].x, 0.8f);
	test::gt(maps.position[br].z, 0.8f);

	// Explicit tangent & -1 handedness preserved.
	test::eq_approx(maps.tangent[tl].z, 1.0, delta: 1e-4);
	test::eq_approx(maps.tangent[tl].w, -1.0, delta: 1e-4);
	// Hidden blocker did not darken the plane.
	test::gt(maps.ao[tl], 0.95f);

	// Hash canonicalization: res=0 == DEFAULT_BAKE_RES and res=4096 == MAX_BAKE_RES.
	test::eq(
		tex::compute_mesh_bake_hash(&plane, { .res = 0 }),
		tex::compute_mesh_bake_hash(&plane, { .res = tex::DEFAULT_BAKE_RES }));
	test::eq(
		tex::compute_mesh_bake_hash(&plane, { .res = 4096 }),
		tex::compute_mesh_bake_hash(&plane, { .res = tex::MAX_BAKE_RES }));
}

fn void test_concave_l_shape_crease_cavity()
{
	PolyMesh lmesh = make_uv_l_shape();
	defer lmesh.free();

	MeshInvariants inv = mesh::check_invariants(&lmesh);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);

	TriMesh ltri = lmesh.triangulate(mem);
	defer ltri.free();

	BakedMaps maps = tex::bake_geometry_maps(
		&lmesh,
		&ltri,
		null,
		{ .res = 128, .ao_samples = 32, .threads = 4 })!!;
	defer maps.free();

	// Face 6 (+Y inner shelf) meets Face 7 (+X inner wall) at the concave crease `s = 1` on Face 6.
	sz crease_shelf = uv_to_texel(&maps, grid_face_uv(6, 4, 3, 0.98f, 0.5f));
	sz crease_wall = uv_to_texel(&maps, grid_face_uv(7, 4, 3, 0.02f, 0.5f));
	// Face 9 (-X outer wall) center is far from any concave crease or occlusion.
	sz outer_center = uv_to_texel(&maps, grid_face_uv(9, 4, 3, 0.5f, 0.5f));

	test::eq(maps.valid[crease_shelf], true);
	test::eq(maps.valid[crease_wall], true);
	test::eq(maps.valid[outer_center], true);

	test::gt(maps.cavity[crease_shelf], 0.65f);
	test::gt(maps.cavity[crease_wall], 0.65f);
	test::lt(maps.cavity[outer_center], 0.1f);
	// Concave crease should also have lower AO than the open outer wall.
	test::lt(maps.ao[crease_shelf], maps.ao[outer_center]);
}

fn void test_multithreaded_determinism_bit_identical()
{
	PolyMesh lmesh = make_uv_l_shape();
	defer lmesh.free();
	TriMesh ltri = lmesh.triangulate(mem);
	defer ltri.free();

	BakedMaps single = tex::bake_geometry_maps(
		&lmesh,
		&ltri,
		null,
		{ .res = 96, .ao_samples = 24, .threads = 1 })!!;
	defer single.free();

	BakedMaps multi = tex::bake_geometry_maps(
		&lmesh,
		&ltri,
		null,
		{ .res = 96, .ao_samples = 24, .threads = 4 })!!;
	defer multi.free();

	test::eq(single.mesh_hash, multi.mesh_hash);
	sz count = (sz)single.width * (sz)single.height;
	for (sz i = 0; i < count; i++)
	{
		test::eq(single.valid[i], multi.valid[i]);
		test::eq(bitcast(single.ao[i], uint), bitcast(multi.ao[i], uint));
		test::eq(bitcast(single.edge_wear[i], uint), bitcast(multi.edge_wear[i], uint));
		test::eq(bitcast(single.cavity[i], uint), bitcast(multi.cavity[i], uint));
	}
}

fn void test_uv_gutter_dilation_and_flat_plane_bbox()
{
	PolyMesh quad = make_subrect_quad();
	defer quad.free();
	TriMesh qtri = quad.triangulate(mem);
	defer qtri.free();

	// At res = 64, [0.25, 0.75] covers texels [16..47] inclusive.
	BakedMaps no_dil = tex::bake_geometry_maps(
		&quad,
		&qtri,
		null,
		{ .res = 64, .disable_ao = true, .no_dilation = true, .threads = 1 })!!;
	defer no_dil.free();

	sz inside = (sz)32 * 64 + 32;
	sz margin_1px = (sz)32 * 64 + 15; // 1 px left of chart
	sz margin_4px = (sz)32 * 64 + 12; // 4 px left of chart
	sz margin_5px = (sz)32 * 64 + 11; // 5 px left of chart
	sz far_corner = 0;

	test::eq(no_dil.valid[inside], true);
	test::eq(no_dil.valid[margin_1px], false);
	test::eq(no_dil.valid[margin_4px], false);
	test::eq(no_dil.valid[far_corner], false);

	// Zero-extent Y axis on flat plane guards bbox_norm.y with 0.5.
	test::eq_approx(no_dil.bbox_norm[inside].y, 0.5, delta: 1e-5);
	// disable_ao skips raytracing and keeps ao = 1.0.
	test::eq_approx(no_dil.ao[inside], 1.0, delta: 1e-6);

	BakedMaps dilated = tex::bake_geometry_maps(
		&quad,
		&qtri,
		null,
		{ .res = 64, .disable_ao = true, .gutter_px = 4, .threads = 1 })!!;
	defer dilated.free();

	test::eq(dilated.valid[inside], true);
	test::eq(dilated.valid[margin_1px], true);
	test::eq(dilated.valid[margin_4px], true);
	test::eq(dilated.valid[margin_5px], false);
	test::eq(dilated.valid[far_corner], false);
	test::eq_approx(dilated.normal[margin_4px].y, 1.0, delta: 1e-4);
	test::eq_approx(dilated.ao[margin_4px], 1.0, delta: 1e-5);
}

fn void test_cw_and_ccw_uv_winding_rasterize_cleanly()
{
	PolyMesh quad = make_subrect_quad();
	defer quad.free();
	// Reverse UV X to flip UV winding without changing 3D geometry.
	foreach (&uv : quad.uvs) uv.x = 1.0f - uv.x;

	TriMesh qtri = quad.triangulate(mem);
	defer qtri.free();

	BakedMaps maps = tex::bake_geometry_maps(
		&quad,
		&qtri,
		null,
		{ .res = 64, .disable_ao = true, .no_dilation = true })!!;
	defer maps.free();

	sz covered = 0;
	foreach (v : maps.valid) if (v) covered++;
	// Exact 32x32 sub-rect inside 64x64.
	test::eq(covered, 32 * 32);
}

fn void test_compute_mesh_bake_hash_sensitivity()
{
	PolyMesh box = make_uv_box(1.0, 1.0, 1.0);
	defer box.free();

	ulong h0 = tex::compute_mesh_bake_hash(&box, { .res = 128, .ao_samples = 32, .threads = 1 });
	ulong h0_repeat = tex::compute_mesh_bake_hash(&box, { .res = 128, .ao_samples = 32, .threads = 1 });
	ulong h0_threads = tex::compute_mesh_bake_hash(&box, { .res = 128, .ao_samples = 32, .threads = 8 });
	test::eq(h0, h0_repeat);
	test::eq(h0, h0_threads);

	ulong h_res = tex::compute_mesh_bake_hash(&box, { .res = 256, .ao_samples = 32 });
	ulong h_ao = tex::compute_mesh_bake_hash(&box, { .res = 128, .ao_samples = 64 });
	ulong h_sharp = tex::compute_mesh_bake_hash(&box, { .res = 128, .ao_samples = 32, .sharp_angle_deg = 20.0f });
	ulong h_gutter = tex::compute_mesh_bake_hash(&box, { .res = 128, .ao_samples = 32, .gutter_px = 4 });
	test::ne(h0, h_res);
	test::ne(h0, h_ao);
	test::ne(h0, h_sharp);
	test::ne(h0, h_gutter);

	// Mutating UVs, pivot, or vertex positions changes the hash.
	box.uvs[0].x += 0.01f;
	ulong h_uv = tex::compute_mesh_bake_hash(&box, { .res = 128, .ao_samples = 32 });
	test::ne(h0, h_uv);

	box.pivot = { 1.0, 0.0, 0.0 };
	ulong h_pivot = tex::compute_mesh_bake_hash(&box, { .res = 128, .ao_samples = 32 });
	test::ne(h_uv, h_pivot);

	box.verts[0].x -= 0.05;
	ulong h_vert = tex::compute_mesh_bake_hash(&box, { .res = 128, .ao_samples = 32 });
	test::ne(h_pivot, h_vert);
}

fn void test_zero_leaks_single_and_multithreaded()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		// Also build a multi-box merged mesh (> 16 sharp edges) to exercise the 3D EdgeAccel grid.
		PolyMesh mesh_a = make_uv_box(1.0, 1.0, 1.0, &tracker);
		defer mesh_a.free();
		PolyMesh mesh_b = make_uv_box(0.5, 0.5, 0.5, &tracker);
		defer mesh_b.free();
		mesh_b.transform(kmath::mat4d_translate({ 1.5, 0.0, 0.0 }));
		mesh_a.append(&mesh_b);

		TriMesh tri = mesh_a.triangulate(&tracker);
		defer tri.free();

		Scene scene;
		scene.init(&tracker);
		defer scene.free();
		scene.set_part("pair", mesh_a.clone(&tracker));
		scene.set_part("floor", mesh::prim_plane(6.0, 6.0, 1, 1, &tracker)!!);

		BakedMaps m1 = tex::bake_geometry_maps(
			&mesh_a,
			&tri,
			&scene,
			{ .res = 64, .ao_samples = 16, .threads = 1 },
			&tracker)!!;
		defer m1.free();

		BakedMaps m4 = tex::bake_geometry_maps(
			&mesh_a,
			&tri,
			&scene,
			{ .res = 64, .ao_samples = 16, .threads = 4 },
			&tracker)!!;
		defer m4.free();

		// Exercise error path under tracker as well.
		PolyMesh no_uv = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		defer no_uv.free();
		TriMesh no_uv_tri = no_uv.triangulate(&tracker);
		defer no_uv_tri.free();
		test::@error(tex::bake_geometry_maps(&no_uv, &no_uv_tri, null, { .res = 32 }, &tracker), tex::BAKE_NO_UVS);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}
