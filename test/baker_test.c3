module kiln_baker_test @test;

import std::collections::list;
import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;

// Assign non-overlapping per-face grid UVs to any quad-only mesh.
macro void assign_grid_quad_uvs(PolyMesh* m, int cols, int rows)
{
	m.uvs.clear();
	m.uvs_auto = false;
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

// Same 10-quad topology as `make_uv_l_shape`, but with legs `t` thick and `len` long so the
// inner concave crease at `(t, t)` sits only `t` behind the outer `-Y` (face 4) and `-X` (face 9) walls.
macro PolyMesh make_uv_thin_l(double t, double len, Allocator allocator = mem)
{
	PolyMesh m;
	m.init(allocator);
	foreach (z : (double[2]){ 0.5, -0.5 })
	{
		m.add_vert({ 0.0, 0.0, z });
		m.add_vert({ len, 0.0, z });
		m.add_vert({ len, t, z });
		m.add_vert({ t, t, z });
		m.add_vert({ t, len, z });
		m.add_vert({ 0.0, len, z });
	}
	m.add_face({ 0, 1, 2, 3 });
	m.add_face({ 0, 3, 4, 5 });
	m.add_face({ 9, 8, 7, 6 });
	m.add_face({ 11, 10, 9, 6 });
	m.add_face({ 6, 7, 1, 0 });
	m.add_face({ 7, 8, 2, 1 });
	m.add_face({ 8, 9, 3, 2 });
	m.add_face({ 9, 10, 4, 3 });
	m.add_face({ 10, 11, 5, 4 });
	m.add_face({ 11, 6, 0, 5 });
	assign_grid_quad_uvs(&m, 4, 3);
	return m;
}

macro PolyMesh make_subrect_quad(Allocator allocator = mem)
{
	PolyMesh q = mesh::prim_plane(1.0, 1.0, 1, 1, allocator)!!;
	q.uvs.clear();
	q.uvs_auto = false;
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
	box.uvs.clear();
	box.uvs_auto = false;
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
	test::@error(
		tex::bake_geometry_maps(&uv_box, &uv_tri, null, { .res = 32, .thickness_radius = float::nan }),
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
	plane.uvs.clear();
	plane.uvs_auto = false;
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

	// Hash canonicalization: res=0 == DEFAULT_BAKE_RES, MAX_BAKE_RES == 4096, and res=8192 == MAX_BAKE_RES.
	test::eq(tex::MAX_BAKE_RES, 4096u);
	test::eq(
		tex::compute_mesh_bake_hash(&plane, { .res = 0 }),
		tex::compute_mesh_bake_hash(&plane, { .res = tex::DEFAULT_BAKE_RES }));
	test::eq(
		tex::compute_mesh_bake_hash(&plane, { .res = 4096 }),
		tex::compute_mesh_bake_hash(&plane, { .res = tex::MAX_BAKE_RES }));
	test::eq(
		tex::compute_mesh_bake_hash(&plane, { .res = 8192 }),
		tex::compute_mesh_bake_hash(&plane, { .res = tex::MAX_BAKE_RES }));
	test::ne(
		tex::compute_mesh_bake_hash(&plane, { .res = 2048 }),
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

fn void test_thin_l_profile_edges_do_not_leak_through_walls()
{
	PolyMesh lmesh = make_uv_thin_l(0.02, 1.0);
	defer lmesh.free();
	test::eq(mesh::check_invariants(&lmesh).ok, true);
	TriMesh ltri = lmesh.triangulate(mem);
	defer ltri.free();

	BakedMaps maps = tex::bake_geometry_maps(
		&lmesh,
		&ltri,
		null,
		{ .res = 512, .ao_samples = 16, .threads = 4 })!!;
	defer maps.free();

	// Outer walls ~0.03 m from the outer corner lie ~0.022 m from the inner crease, through 0.02 m of material.
	sz outer_bottom = uv_to_texel(&maps, grid_face_uv(4, 4, 3, 0.03f, 0.5f));
	sz outer_left = uv_to_texel(&maps, grid_face_uv(9, 4, 3, 0.97f, 0.5f));
	sz crease_shelf = uv_to_texel(&maps, grid_face_uv(6, 4, 3, 0.98f, 0.5f));
	sz crease_wall = uv_to_texel(&maps, grid_face_uv(7, 4, 3, 0.02f, 0.5f));
	foreach (idx : (sz[4]){ outer_bottom, outer_left, crease_shelf, crease_wall }) test::eq(maps.valid[idx], true);

	test::lt(maps.cavity[outer_bottom], 0.1f);
	test::lt(maps.cavity[outer_left], 0.1f);
	test::gt(maps.cavity[crease_shelf], 0.65f);
	test::gt(maps.cavity[crease_wall], 0.65f);

	// The outer convex corner must not wear the inner faces on the far side of the wall.
	test::lt(maps.edge_wear[crease_shelf], 0.1f);
	test::lt(maps.edge_wear[crease_wall], 0.1f);
	// ...while the outer faces next to that corner keep their wear.
	sz corner_bottom = uv_to_texel(&maps, grid_face_uv(4, 4, 3, 0.004f, 0.5f));
	test::gt(maps.edge_wear[corner_bottom], 0.5f);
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
	test::eq(bitcast(single.texel_world_size, uint), bitcast(multi.texel_world_size, uint));
	sz count = (sz)single.width * (sz)single.height;
	for (sz i = 0; i < count; i++)
	{
		test::eq(single.valid[i], multi.valid[i]);
		test::eq(bitcast(single.ao[i], uint), bitcast(multi.ao[i], uint));
		test::eq(bitcast(single.contact_ao[i], uint), bitcast(multi.contact_ao[i], uint));
		test::eq(bitcast(single.bent_normal[i].x, uint), bitcast(multi.bent_normal[i].x, uint));
		test::eq(bitcast(single.bent_normal[i].y, uint), bitcast(multi.bent_normal[i].y, uint));
		test::eq(bitcast(single.bent_normal[i].z, uint), bitcast(multi.bent_normal[i].z, uint));
		test::eq(bitcast(single.thickness[i], uint), bitcast(multi.thickness[i], uint));
		test::eq(bitcast(single.edge_wear[i], uint), bitcast(multi.edge_wear[i], uint));
		test::eq(bitcast(single.cavity[i], uint), bitcast(multi.cavity[i], uint));
		test::eq(bitcast(single.curvature[i], uint), bitcast(multi.curvature[i], uint));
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
	ulong h_thick = tex::compute_mesh_bake_hash(&box, { .res = 128, .ao_samples = 32, .bake_thickness = true });
	ulong h_thick_neg = tex::compute_mesh_bake_hash(
		&box, { .res = 128, .ao_samples = 32, .bake_thickness = true, .thickness_radius = -1.0f });
	ulong h_thick_rad = tex::compute_mesh_bake_hash(
		&box, { .res = 128, .ao_samples = 32, .bake_thickness = true, .thickness_radius = 0.5f });
	test::ne(h0, h_res);
	test::ne(h0, h_ao);
	test::ne(h0, h_sharp);
	test::ne(h0, h_gutter);
	test::ne(h0, h_thick);
	test::eq(h_thick, h_thick_neg);
	test::ne(h_thick, h_thick_rad);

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
		no_uv.uvs.clear();
		no_uv.uvs_auto = false;
		TriMesh no_uv_tri = no_uv.triangulate(&tracker);
		defer no_uv_tri.free();
		test::@error(tex::bake_geometry_maps(&no_uv, &no_uv_tri, null, { .res = 32 }, &tracker), tex::BAKE_NO_UVS);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_curvature_smooth_sphere_and_beveled_box()
{
	// 1. Smooth UV sphere has zero >35 deg sharp edges yet strong positive curvature and edge_wear.
	PolyMesh sphere = mesh::prim_sphere(1.0, 24, 16)!!;
	defer sphere.free();
	mesh::op_uv_unwrap(&sphere)!!;

	@pool()
	{
		List {UndirectedEdge} edges = mesh::extract_edges(&sphere, tmem);
		foreach (e : edges)
		{
			if (!e.is_boundary) test::lt(e.dihedral_deg, 35.0);
		}
	};

	TriMesh sphere_tri = sphere.triangulate(mem);
	defer sphere_tri.free();
	BakedMaps smaps = tex::bake_geometry_maps(
		&sphere,
		&sphere_tri,
		null,
		{ .res = 96, .disable_ao = true, .no_dilation = true, .threads = 2 })!!;
	defer smaps.free();

	double sum_curv = 0.0;
	double sum_wear = 0.0;
	sz valid_n = 0;
	sz scount = (sz)smaps.width * (sz)smaps.height;
	for (sz i = 0; i < scount; i++)
	{
		if (!smaps.valid[i]) continue;
		sum_curv += (double)smaps.curvature[i];
		sum_wear += (double)smaps.edge_wear[i];
		valid_n++;
	}
	test::gt(valid_n, (sz)100);
	double avg_curv = sum_curv / (double)valid_n;
	double avg_wear = sum_wear / (double)valid_n;
	// A uniform smooth sphere has positive baseline curvature everywhere, while high-pass
	// ridge wear stays low (so smooth pillars and boulders don't register as worn sharp edges).
	test::gt(avg_curv, 0.04);
	test::lt(avg_wear, 0.15);

	// 2. Smooth 3-segment beveled box has zero >35 deg sharp edges; bevel fillets get strong
	//    positive curvature and edge_wear while flat face centers remain near zero.
	PolyMesh raw_box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer raw_box.free();
	PolyMesh beveled = mesh::op_bevel_edges(&raw_box, { .kind = ALL }, 0.12, segs: 3)!!;
	defer beveled.free();
	mesh::op_uv_unwrap(&beveled)!!;

	@pool()
	{
		List {UndirectedEdge} bedges = mesh::extract_edges(&beveled, tmem);
		foreach (e : bedges)
		{
			if (!e.is_boundary) test::lt(e.dihedral_deg, 35.0);
		}
	};

	TriMesh btri = beveled.triangulate(mem);
	defer btri.free();
	BakedMaps bmaps = tex::bake_geometry_maps(
		&beveled,
		&btri,
		null,
		{ .res = 128, .disable_ao = true, .no_dilation = true, .threads = 4 })!!;
	defer bmaps.free();

	double bevel_curv_sum = 0.0;
	double bevel_wear_sum = 0.0;
	sz bevel_n = 0;
	double flat_curv_sum = 0.0;
	double flat_wear_sum = 0.0;
	sz flat_n = 0;
	sz bcount = (sz)bmaps.width * (sz)bmaps.height;
	for (sz i = 0; i < bcount; i++)
	{
		if (!bmaps.valid[i]) continue;
		Vec3f p = bmaps.position[i];
		if (math::abs(p.y) > 0.495f && math::abs(p.x) < 0.25f && math::abs(p.z) < 0.25f)
		{
			flat_curv_sum += (double)bmaps.curvature[i];
			flat_wear_sum += (double)bmaps.edge_wear[i];
			flat_n++;
		}
		else if (math::abs(p.x) > 0.39f && math::abs(p.y) > 0.39f && math::abs(p.z) < 0.25f)
		{
			bevel_curv_sum += (double)bmaps.curvature[i];
			bevel_wear_sum += (double)bmaps.edge_wear[i];
			bevel_n++;
		}
	}
	test::gt(flat_n, (sz)20);
	test::gt(bevel_n, (sz)20);

	double bevel_curv = bevel_curv_sum / (double)bevel_n;
	double bevel_wear = bevel_wear_sum / (double)bevel_n;
	double flat_curv = flat_curv_sum / (double)flat_n;
	double flat_wear = flat_wear_sum / (double)flat_n;
	test::gt(bevel_curv, 0.45);
	test::gt(bevel_wear, 0.45);
	test::lt(math::abs(flat_curv), 0.15);
	test::lt(flat_wear, 0.05);
	test::gt(bevel_wear, flat_wear + 0.4);
}

fn void test_curvature_concave_l_shape_pocket_and_flat_plane()
{
	// 1. Flat plane produces near-zero curvature (|curv| < 0.05), edge_wear, and cavity.
	PolyMesh quad = make_subrect_quad();
	defer quad.free();
	TriMesh qtri = quad.triangulate(mem);
	defer qtri.free();
	BakedMaps qmaps = tex::bake_geometry_maps(
		&quad,
		&qtri,
		null,
		{ .res = 64, .disable_ao = true, .no_dilation = true, .threads = 1 })!!;
	defer qmaps.free();

	sz qcount = (sz)qmaps.width * (sz)qmaps.height;
	for (sz i = 0; i < qcount; i++)
	{
		if (!qmaps.valid[i]) continue;
		test::lt(math::abs(qmaps.curvature[i]), 0.05f);
		test::lt(qmaps.edge_wear[i], 0.05f);
		test::lt(qmaps.cavity[i], 0.05f);
	}

	// 2. Concave L-shape crease produces negative curvature in the crease and zero on flat outer wall.
	PolyMesh lmesh = make_uv_l_shape();
	defer lmesh.free();
	TriMesh ltri = lmesh.triangulate(mem);
	defer ltri.free();
	BakedMaps lmaps = tex::bake_geometry_maps(
		&lmesh,
		&ltri,
		null,
		{ .res = 128, .ao_samples = 16, .threads = 4 })!!;
	defer lmaps.free();

	sz crease_shelf = uv_to_texel(&lmaps, grid_face_uv(6, 4, 3, 0.98f, 0.5f));
	sz crease_wall = uv_to_texel(&lmaps, grid_face_uv(7, 4, 3, 0.02f, 0.5f));
	sz outer_center = uv_to_texel(&lmaps, grid_face_uv(9, 4, 3, 0.5f, 0.5f));
	test::lt(lmaps.curvature[crease_shelf], -0.5f);
	test::lt(lmaps.curvature[crease_wall], -0.5f);
	test::gt(lmaps.cavity[crease_shelf], 0.65f);
	test::lt(math::abs(lmaps.curvature[outer_center]), 0.05f);

	// 3. Smooth indented concave pocket (zero >35 deg sharp edges) produces negative curvature and cavity.
	PolyMesh pocket = mesh::prim_plane(2.0, 2.0, 16, 16)!!;
	defer pocket.free();
	foreach (&v : pocket.verts)
	{
		double r2 = v.x * v.x + v.z * v.z;
		v.y = -0.35 * math::exp(-r2 / (2.0 * 0.35 * 0.35));
	}
	pocket.uvs.clear();
	pocket.uvs_auto = false;
	pocket.uvs.reserve(pocket.face_verts.len());
	foreach (vi : pocket.face_verts)
	{
		Vec3d v = pocket.verts[vi];
		pocket.uvs.push({ (float)((v.x + 1.0) * 0.5), (float)((v.z + 1.0) * 0.5) });
	}

	@pool()
	{
		List {UndirectedEdge} pedges = mesh::extract_edges(&pocket, tmem);
		foreach (e : pedges)
		{
			if (!e.is_boundary) test::lt(e.dihedral_deg, 35.0);
		}
	};

	TriMesh ptri = pocket.triangulate(mem);
	defer ptri.free();
	BakedMaps pmaps = tex::bake_geometry_maps(
		&pocket,
		&ptri,
		null,
		{ .res = 128, .disable_ao = true, .no_dilation = true, .threads = 4 })!!;
	defer pmaps.free();

	sz pocket_center = uv_to_texel(&pmaps, { 0.5f, 0.5f });
	sz flat_corner = uv_to_texel(&pmaps, { 0.05f, 0.05f });
	test::eq(pmaps.valid[pocket_center], true);
	test::eq(pmaps.valid[flat_corner], true);
	test::lt(pmaps.curvature[pocket_center], -0.45f);
	test::gt(pmaps.cavity[pocket_center], 0.45f);
	test::lt(math::abs(pmaps.curvature[flat_corner]), 0.08f);
	test::lt(pmaps.cavity[flat_corner], 0.1f);
}

fn void test_material_filter_keeps_cross_material_ao_and_curvature()
{
	PolyMesh lmesh = make_uv_l_shape();
	defer lmesh.free();

	// Assign material 1 exclusively to Face 6 (+Y inner shelf) and material 2 to all other faces
	// (including Face 7, the adjacent +X inner wall that casts AO and forms the concave crease).
	foreach (fi, &f : lmesh.faces)
	{
		f.material = (fi == 6) ? (MatId)1 : (MatId)2;
	}

	ulong h_all = tex::compute_mesh_bake_hash(&lmesh, { .res = 128 });
	ulong h_m1 = tex::compute_mesh_bake_hash(&lmesh, { .res = 128, .filter_material = true, .material_filter = 1 });
	ulong h_m2 = tex::compute_mesh_bake_hash(&lmesh, { .res = 128, .filter_material = true, .material_filter = 2 });
	test::ne(h_all, h_m1);
	test::ne(h_all, h_m2);
	test::ne(h_m1, h_m2);

	TriMesh ltri = lmesh.triangulate(mem);
	defer ltri.free();

	BakedMaps mat1 = tex::bake_geometry_maps(
		&lmesh,
		&ltri,
		null,
		{
			.res = 128,
			.ao_samples = 32,
			.no_dilation = true,
			.threads = 4,
			.filter_material = true,
			.material_filter = 1,
		})!!;
	defer mat1.free();

	sz crease_shelf = uv_to_texel(&mat1, grid_face_uv(6, 4, 3, 0.98f, 0.5f));
	sz shelf_open = uv_to_texel(&mat1, grid_face_uv(6, 4, 3, 0.10f, 0.5f));
	sz crease_wall = uv_to_texel(&mat1, grid_face_uv(7, 4, 3, 0.02f, 0.5f));
	sz outer_center = uv_to_texel(&mat1, grid_face_uv(9, 4, 3, 0.5f, 0.5f));

	// Only Face 6 (material 1) was rasterized.
	test::eq(mat1.valid[crease_shelf], true);
	test::eq(mat1.valid[shelf_open], true);
	test::eq(mat1.valid[crease_wall], false);
	test::eq(mat1.valid[outer_center], false);

	// Full-mesh occluder & crease geometry still produce cross-material AO, negative curvature, and cavity.
	test::lt(mat1.ao[crease_shelf], mat1.ao[shelf_open] - 0.15f);
	test::lt(mat1.ao[crease_shelf], 0.70f);
	test::lt(mat1.curvature[crease_shelf], -0.5f);
	test::gt(mat1.cavity[crease_shelf], 0.65f);
}

fn void test_texel_world_size_scales_with_resolution()
{
	// Exact 1m x 1m quad covering [0.25, 0.75]^2 -> 32x32 texels at res=64, 64x64 at res=128.
	PolyMesh quad = make_subrect_quad();
	defer quad.free();
	TriMesh qtri = quad.triangulate(mem);
	defer qtri.free();

	BakedMaps q64 = tex::bake_geometry_maps(
		&quad, &qtri, null, { .res = 64, .disable_ao = true, .no_dilation = true })!!;
	defer q64.free();
	BakedMaps q128 = tex::bake_geometry_maps(
		&quad, &qtri, null, { .res = 128, .disable_ao = true, .no_dilation = true })!!;
	defer q128.free();

	test::gt(q64.texel_world_size, 0.0f);
	test::gt(q128.texel_world_size, 0.0f);
	test::eq_approx(q64.texel_world_size, 1.0 / 32.0, delta: 1e-4);
	test::eq_approx(q128.texel_world_size, 1.0 / 64.0, delta: 1e-4);
	test::eq_approx((double)q128.texel_world_size / (double)q64.texel_world_size, 0.5, delta: 1e-3);

	// Multi-chart box with default gutter dilation enabled still halves texel_world_size from 64 -> 128.
	PolyMesh box = make_uv_box(1.0, 1.0, 1.0);
	defer box.free();
	TriMesh btri = box.triangulate(mem);
	defer btri.free();

	BakedMaps b64 = tex::bake_geometry_maps(&box, &btri, null, { .res = 64, .disable_ao = true })!!;
	defer b64.free();
	BakedMaps b128 = tex::bake_geometry_maps(&box, &btri, null, { .res = 128, .disable_ao = true })!!;
	defer b128.free();

	test::gt(b64.texel_world_size, 0.0f);
	test::gt(b128.texel_world_size, 0.0f);
	test::eq_approx((double)b128.texel_world_size / (double)b64.texel_world_size, 0.5, delta: 0.03);
}

fn void test_bake_occluder_reuse_bit_identical_and_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Scene scene;
		scene.init(&tracker);
		defer scene.free();

		PolyMesh cube = make_uv_box(1.0, 1.0, 1.0, &tracker);
		cube.transform(kmath::mat4d_translate({ 0.0, 0.5, 0.0 }));
		foreach (fi, &f : cube.faces) f.material = (fi < 3) ? (MatId)1 : (MatId)2;

		TriMesh cube_tri = cube.triangulate(&tracker);
		defer cube_tri.free();

		scene.set_part("cube", cube);
		scene.set_part("floor", mesh::prim_plane(6.0, 6.0, 1, 1, &tracker)!!);
		PolyMesh* cube_ref = &scene.find_part("cube")!!.mesh;

		BakeOccluder occ;
		occ.init(&scene, allocator: &tracker);
		defer occ.free();

		BakeOptions opts = { .res = 64, .ao_samples = 24, .threads = 4 };
		BakedMaps direct = tex::bake_geometry_maps(cube_ref, &cube_tri, &scene, opts, &tracker)!!;
		defer direct.free();

		BakedMaps shared = tex::bake_geometry_maps_with_occluder(cube_ref, &cube_tri, &occ, opts, &tracker)!!;
		defer shared.free();

		test::eq(direct.mesh_hash, shared.mesh_hash);
		test::eq(bitcast(direct.texel_world_size, uint), bitcast(shared.texel_world_size, uint));
		sz count = (sz)direct.width * (sz)direct.height;
		for (sz i = 0; i < count; i++)
		{
			test::eq(direct.valid[i], shared.valid[i]);
			test::eq(bitcast(direct.ao[i], uint), bitcast(shared.ao[i], uint));
			test::eq(bitcast(direct.contact_ao[i], uint), bitcast(shared.contact_ao[i], uint));
			test::eq(bitcast(direct.edge_wear[i], uint), bitcast(shared.edge_wear[i], uint));
			test::eq(bitcast(direct.cavity[i], uint), bitcast(shared.cavity[i], uint));
			test::eq(bitcast(direct.curvature[i], uint), bitcast(shared.curvature[i], uint));
		}

		// Reuse the same occluder across two material-filtered bakes.
		BakeOptions m1_opts = {
			.res = 64, .ao_samples = 16, .no_dilation = true, .threads = 2,
			.filter_material = true, .material_filter = 1,
		};
		BakeOptions m2_opts = {
			.res = 64, .ao_samples = 16, .no_dilation = true, .threads = 2,
			.filter_material = true, .material_filter = 2,
		};
		BakedMaps m1 = tex::bake_geometry_maps_with_occluder(cube_ref, &cube_tri, &occ, m1_opts, &tracker)!!;
		defer m1.free();
		BakedMaps m2 = tex::bake_geometry_maps_with_occluder(cube_ref, &cube_tri, &occ, m2_opts, &tracker)!!;
		defer m2.free();

		sz m1_valid = 0;
		sz m2_valid = 0;
		for (sz i = 0; i < count; i++)
		{
			assert(!(m1.valid[i] && m2.valid[i]), "Disjoint material bakes must not overlap in UV");
			if (m1.valid[i]) m1_valid++;
			if (m2.valid[i]) m2_valid++;
		}
		test::gt(m1_valid, (sz)100);
		test::gt(m2_valid, (sz)100);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_synth_uv_jacobian_normals_rotated_and_mirrored()
{
	// Verify that Pass 2 UV-Jacobian Scharr matches the analytical MikkTSpace tangent normal
	// (and the boundary 3D finite-difference fallback) across standard, 90-deg rotated,
	// and mirrored UV islands.
	DString err;
	err.init(mem);
	defer err.free();

	String src = "material ramp = pbr(color=\"#808080\", rough=0.5) | bump(amount=x * 2.0)\n";
	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();
	lang::Stmt* s0 = ast.stmt(ast.top_stmts[0]);
	TexProgram prog = tex::compile_tex_program(&ast, s0.material.value, {}, mem, &err)!!;
	defer prog.free();

	// Expected analytical normal for T=(+1,0,0), N=(0,+1,0), dh/dT = +2.0, bump_strength = 4.0:
	// bbox_size=(1,0,1) -> avg_bbox=2/3 -> normal_scale = 4.0 * 0.04 = 0.16.
	// nx = -0.32, ny = 0.0 -> tn = normalize(-0.32, 0, 1) -> R=89, G=128, B=249.
	Vec2f[4][3] uv_layouts = {
		// Standard
		{ { 0.125f, 0.125f }, { 0.125f, 0.875f }, { 0.875f, 0.875f }, { 0.875f, 0.125f } },
		// 90-degree rotated
		{ { 0.875f, 0.125f }, { 0.125f, 0.125f }, { 0.125f, 0.875f }, { 0.875f, 0.875f } },
		// Mirrored U
		{ { 0.875f, 0.125f }, { 0.875f, 0.875f }, { 0.125f, 0.875f }, { 0.125f, 0.125f } },
	};

	foreach (layout : uv_layouts)
	{
		PolyMesh plane = mesh::prim_plane(1.0, 1.0, 1, 1)!!;
		defer plane.free();
		plane.uvs.clear();
		plane.uvs_auto = false;
		for (sz k = 0; k < 4; k++) plane.uvs.push(layout[k]);

		TriMesh ptri = plane.triangulate(mem);
		defer ptri.free();
		for (sz i = 0; i < ptri.positions.len(); i++) ptri.tangents.push({ 1.0f, 0.0f, 0.0f, 1.0f });

		BakedMaps maps = tex::bake_geometry_maps(
			&plane,
			&ptri,
			null,
			{ .res = 64, .disable_ao = true, .no_dilation = true, .threads = 2 })!!;
		defer maps.free();

		BakedPbrTextures out = tex::synthesize_pbr(&maps, &prog, { .bump_strength = 4.0f, .threads = 2 }, mem);
		defer out.free();

		// Interior texel (UV-Jacobian Scharr) and boundary texel (centered 3D finite diff).
		sz interior = (sz)32 * 64 + 32;
		sz boundary = (sz)32 * 64 + 8;
		test::eq(maps.valid[interior], true);
		test::eq(maps.valid[boundary], true);

		int ir = (int)out.normal_rgb[interior * 3 + 0];
		int ig = (int)out.normal_rgb[interior * 3 + 1];
		int ib = (int)out.normal_rgb[interior * 3 + 2];
		test::lt(math::abs(ir - 89), 2);
		test::lt(math::abs(ig - 128), 2);
		test::lt(math::abs(ib - 249), 2);

		int br = (int)out.normal_rgb[boundary * 3 + 0];
		int bg = (int)out.normal_rgb[boundary * 3 + 1];
		int bb = (int)out.normal_rgb[boundary * 3 + 2];
		test::lt(math::abs(br - 89), 2);
		test::lt(math::abs(bg - 128), 2);
		test::lt(math::abs(bb - 249), 2);
	}
}

fn void test_bent_normal_tilts_away_from_wall_and_dilates()
{
	// 2x2 horizontal floor (`x, z in [-1, +1]`) mapped to `[0.25, 0.75]^2` in UV space
	// so `+U` maps to `+X` and gutters exist outside the chart.
	PolyMesh floor = mesh::prim_plane(2.0, 2.0, 1, 1)!!;
	defer floor.free();
	floor.uvs.clear();
	floor.uvs_auto = false;
	floor.uvs.push({ 0.25f, 0.25f }); // (-1, 0, -1)
	floor.uvs.push({ 0.25f, 0.75f }); // (-1, 0, +1)
	floor.uvs.push({ 0.75f, 0.75f }); // (+1, 0, +1)
	floor.uvs.push({ 0.75f, 0.25f }); // (+1, 0, -1)

	TriMesh ftri = floor.triangulate(mem);
	defer ftri.free();

	// 1. Open unoccluded plane keeps bent_normal aligned with +Y.
	BakedMaps open = tex::bake_geometry_maps(
		&floor, &ftri, null, { .res = 64, .ao_samples = 32, .no_dilation = true, .threads = 2 })!!;
	defer open.free();

	sz center = uv_to_texel(&open, { 0.5f, 0.5f });
	test::eq(open.valid[center], true);
	test::eq_approx(open.bent_normal[center].length(), 1.0, delta: 1e-4);
	test::gt(open.bent_normal[center].y, 0.95f);
	test::lt(math::abs(open.bent_normal[center].x), 0.08f);

	// 2. Disabled AO stores smooth normal in bent_normal.
	BakedMaps no_ao = tex::bake_geometry_maps(
		&floor, &ftri, null, { .res = 64, .disable_ao = true, .no_dilation = true })!!;
	defer no_ao.free();
	test::eq_approx(no_ao.bent_normal[center].x, 0.0, delta: 1e-6);
	test::eq_approx(no_ao.bent_normal[center].y, 1.0, delta: 1e-6);
	test::eq_approx(no_ao.bent_normal[center].z, 0.0, delta: 1e-6);

	// 3. Place an occluding wall just outside the +X edge (`x in [1.05, 1.25], y in [0, 1.5]`):
	//    floor texels near the wall must tilt bent_normal toward -X (away from the wall).
	Scene scene;
	scene.init(mem);
	defer scene.free();
	scene.set_part("floor", floor.clone(mem));
	PolyMesh wall = mesh::prim_box(0.2, 1.5, 2.5)!!;
	wall.transform(kmath::mat4d_translate({ 1.15, 0.75, 0.0 }));
	scene.set_part("wall", wall);

	BakedMaps walled = tex::bake_geometry_maps(
		&floor,
		&ftri,
		&scene,
		{ .res = 64, .ao_samples = 32, .ao_radius = 1.0f, .gutter_px = 4, .threads = 2 })!!;
	defer walled.free();

	// `x = +0.75` (`0.30m` left of wall) maps to `u = 0.25 + 0.5 * (1.75 / 2.0) = 0.6875`.
	sz near_wall = uv_to_texel(&walled, { 0.6875f, 0.5f });
	// `x = -0.75` (`1.80m` left of wall, beyond ao_radius) maps to `u = 0.3125`.
	sz far_wall = uv_to_texel(&walled, { 0.3125f, 0.5f });
	// 2px right of the [16..47] UV chart is inside the 4px gutter next to the wall.
	sz right_gutter = (sz)32 * 64 + 49;

	test::eq(walled.valid[near_wall], true);
	test::eq(walled.valid[far_wall], true);
	test::eq(walled.valid[right_gutter], true);

	test::lt(walled.bent_normal[near_wall].x, -0.05f);
	test::eq_approx(walled.bent_normal[near_wall].length(), 1.0, delta: 1e-4);
	test::gt(walled.bent_normal[far_wall].y, 0.95f);
	test::gt(walled.bent_normal[far_wall].x, walled.bent_normal[near_wall].x + 0.05f);

	// Gutter dilation preserves unit-length bent_normal tilting away from the +X wall.
	test::lt(walled.bent_normal[right_gutter].x, -0.05f);
	test::eq_approx(walled.bent_normal[right_gutter].length(), 1.0, delta: 1e-4);
}

fn void test_thickness_lazy_default_slab_vs_cube_and_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		PolyMesh slab = make_uv_box(1.0, 0.06, 1.0, &tracker);
		defer slab.free();
		TriMesh slab_tri = slab.triangulate(&tracker);
		defer slab_tri.free();

		PolyMesh cube = make_uv_box(1.0, 1.0, 1.0, &tracker);
		defer cube.free();
		TriMesh cube_tri = cube.triangulate(&tracker);
		defer cube_tri.free();

		// 1. Default options skip thickness (`has_thickness == false`, all 1.0).
		BakedMaps skipped = tex::bake_geometry_maps(
			&slab, &slab_tri, null, { .res = 64, .ao_samples = 16, .threads = 2 }, &tracker)!!;
		defer skipped.free();

		test::eq(skipped.has_thickness, false);
		foreach (t : skipped.thickness) test::eq_approx(t, 1.0, delta: 1e-6);

		// 2. With bake_thickness = true, thin slab bakes much lower average thickness than thick cube.
		BakedMaps slab_maps = tex::bake_geometry_maps(
			&slab,
			&slab_tri,
			null,
			{ .res = 64, .ao_samples = 24, .bake_thickness = true, .no_dilation = true, .threads = 4 },
			&tracker)!!;
		defer slab_maps.free();

		BakedMaps cube_maps = tex::bake_geometry_maps(
			&cube,
			&cube_tri,
			null,
			{ .res = 64, .ao_samples = 24, .bake_thickness = true, .no_dilation = true, .threads = 4 },
			&tracker)!!;
		defer cube_maps.free();

		test::eq(slab_maps.has_thickness, true);
		test::eq(cube_maps.has_thickness, true);

		double slab_sum = 0.0;
		sz slab_n = 0;
		foreach (i, t : slab_maps.thickness)
		{
			assert(math::is_finite(t) && t >= 0.0f && t <= 1.0f, "Slab thickness must stay finite in [0, 1]");
			if (slab_maps.valid[i])
			{
				slab_sum += (double)t;
				slab_n++;
			}
		}

		double cube_sum = 0.0;
		sz cube_n = 0;
		foreach (i, t : cube_maps.thickness)
		{
			assert(math::is_finite(t) && t >= 0.0f && t <= 1.0f, "Cube thickness must stay finite in [0, 1]");
			if (cube_maps.valid[i])
			{
				cube_sum += (double)t;
				cube_n++;
			}
		}

		test::gt(slab_n, (sz)100);
		test::gt(cube_n, (sz)100);
		double slab_avg = slab_sum / (double)slab_n;
		double cube_avg = cube_sum / (double)cube_n;
		test::lt(slab_avg, 0.45);
		test::gt(cube_avg, 0.70);
		test::gt(cube_avg - slab_avg, 0.30);

		// 3. Thickness still bakes with 16 fallback samples even when disable_ao = true.
		BakedMaps slab_no_ao = tex::bake_geometry_maps(
			&slab,
			&slab_tri,
			null,
			{ .res = 64, .disable_ao = true, .bake_thickness = true, .no_dilation = true, .threads = 2 },
			&tracker)!!;
		defer slab_no_ao.free();

		test::eq(slab_no_ao.has_thickness, true);
		double no_ao_sum = 0.0;
		sz no_ao_n = 0;
		foreach (i, t : slab_no_ao.thickness)
		{
			if (!slab_no_ao.valid[i]) continue;
			test::eq_approx(slab_no_ao.ao[i], 1.0, delta: 1e-6);
			Vec3f bn = slab_no_ao.bent_normal[i];
			Vec3f nn = slab_no_ao.normal[i];
			test::eq_approx(bn.x, nn.x, delta: 1e-6);
			test::eq_approx(bn.y, nn.y, delta: 1e-6);
			test::eq_approx(bn.z, nn.z, delta: 1e-6);
			no_ao_sum += (double)t;
			no_ao_n++;
		}
		test::lt(no_ao_sum / (double)no_ao_n, 0.45);

		// 4. Multithreaded determinism (threads=1 vs threads=4) and UV gutter dilation for thickness.
		BakedMaps slab_t1 = tex::bake_geometry_maps(
			&slab,
			&slab_tri,
			null,
			{ .res = 64, .ao_samples = 24, .bake_thickness = true, .gutter_px = 4, .threads = 1 },
			&tracker)!!;
		defer slab_t1.free();

		BakedMaps slab_t4 = tex::bake_geometry_maps(
			&slab,
			&slab_tri,
			null,
			{ .res = 64, .ao_samples = 24, .bake_thickness = true, .gutter_px = 4, .threads = 4 },
			&tracker)!!;
		defer slab_t4.free();

		sz dilated_checked = 0;
		sz count = (sz)slab_t1.width * (sz)slab_t1.height;
		for (sz i = 0; i < count; i++)
		{
			test::eq(bitcast(slab_t1.thickness[i], uint), bitcast(slab_t4.thickness[i], uint));
			test::eq(bitcast(slab_t1.bent_normal[i].x, uint), bitcast(slab_t4.bent_normal[i].x, uint));
			test::eq(bitcast(slab_t1.bent_normal[i].y, uint), bitcast(slab_t4.bent_normal[i].y, uint));
			test::eq(bitcast(slab_t1.bent_normal[i].z, uint), bitcast(slab_t4.bent_normal[i].z, uint));
			if (!slab_maps.valid[i] && slab_t1.valid[i])
			{
				test::lt(slab_t1.thickness[i], 0.65f);
				dilated_checked++;
			}
		}
		test::gt(dilated_checked, (sz)50);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_contact_ao_tight_crevice_vs_open_face_and_zero_leaks()
{
	PbrSample def_s = tex::default_pbr_sample();
	test::eq_approx(def_s.detail_bump, 0.0, delta: 1e-6);
	test::eq_approx(def_s.normal_strength, 1.0, delta: 1e-6);

	EvalCtx ctx_check = { .contact_ao = 0.42f };
	test::eq_approx(ctx_check.contact_ao, 0.42, delta: 1e-6);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Scene scene;
		scene.init(&tracker);
		defer scene.free();

		// Floor box top face sits flush at y = 0 (`x, z in [-1, 1]`).
		PolyMesh floor = make_uv_box(2.0, 0.2, 2.0, &tracker);
		floor.transform(kmath::mat4d_translate({ 0.0, -0.1, 0.0 }));
		TriMesh floor_tri = floor.triangulate(&tracker);
		defer floor_tri.free();

		// Small resting block sits flush on top of the floor at y = 0..0.5 (`x, z in [-0.25, 0.25]`).
		PolyMesh block = make_uv_box(0.5, 0.5, 0.5, &tracker);
		block.transform(kmath::mat4d_translate({ 0.0, 0.25, 0.0 }));
		TriMesh block_tri = block.triangulate(&tracker);
		defer block_tri.free();

		scene.set_part("floor", floor);
		scene.set_part("block", block);
		PolyMesh* floor_ref = &scene.find_part("floor")!!.mesh;
		PolyMesh* block_ref = &scene.find_part("block")!!.mesh;

		// 1. Floor baked with threads = 1 vs threads = 4 must be bit-identical and finite in [0, 1].
		BakedMaps floor_t1 = tex::bake_geometry_maps(
			floor_ref,
			&floor_tri,
			&scene,
			{ .res = 96, .ao_samples = 32, .gutter_px = 4, .threads = 1 },
			&tracker)!!;
		defer floor_t1.free();

		BakedMaps floor_t4 = tex::bake_geometry_maps(
			floor_ref,
			&floor_tri,
			&scene,
			{ .res = 96, .ao_samples = 32, .gutter_px = 4, .threads = 4 },
			&tracker)!!;
		defer floor_t4.free();

		sz floor_count = (sz)floor_t1.width * (sz)floor_t1.height;
		for (sz i = 0; i < floor_count; i++)
		{
			float c1 = floor_t1.contact_ao[i];
			assert(math::is_finite(c1) && c1 >= 0.0f && c1 <= 1.0f, "contact_ao must be finite in [0, 1]");
			test::eq(bitcast(c1, uint), bitcast(floor_t4.contact_ao[i], uint));
			test::ge(c1, floor_t1.ao[i] - 1e-5f);
		}

		// Directly under the resting block on the floor top face (face 4): sharp contact drop.
		sz floor_under = uv_to_texel(&floor_t4, grid_face_uv(4, 3, 2, 0.5f, 0.5f));
		// Mid-distance on the floor (`x = 0.55`, 0.30m from block: outside contact_radius ~0.18m, inside ao_radius ~0.99m).
		sz floor_mid = uv_to_texel(&floor_t4, grid_face_uv(4, 3, 2, 0.775f, 0.5f));
		// Open far corners of the floor top face: bright unoccluded contact_ao.
		sz floor_corner_a = uv_to_texel(&floor_t4, grid_face_uv(4, 3, 2, 0.06f, 0.06f));
		sz floor_corner_b = uv_to_texel(&floor_t4, grid_face_uv(4, 3, 2, 0.94f, 0.94f));
		test::eq(floor_t4.valid[floor_under], true);
		test::eq(floor_t4.valid[floor_mid], true);
		test::eq(floor_t4.valid[floor_corner_a], true);
		test::eq(floor_t4.valid[floor_corner_b], true);
		test::lt(floor_t4.contact_ao[floor_under], 0.25f);
		test::gt(floor_t4.contact_ao[floor_mid], 0.95f);
		test::gt(floor_t4.contact_ao[floor_mid], floor_t4.ao[floor_mid] + 0.02f);
		test::gt(floor_t4.contact_ao[floor_corner_a], 0.90f);
		test::gt(floor_t4.contact_ao[floor_corner_b], 0.90f);

		// 2. disable_ao = true keeps contact_ao == 1.0 everywhere.
		BakedMaps floor_no_ao = tex::bake_geometry_maps(
			floor_ref,
			&floor_tri,
			&scene,
			{ .res = 64, .disable_ao = true, .no_dilation = true, .threads = 2 },
			&tracker)!!;
		defer floor_no_ao.free();

		foreach (c : floor_no_ao.contact_ao) test::eq_approx(c, 1.0, delta: 1e-6);

		// 3. Resting block: flush bottom contact and tight side-floor seam drop sharply while open
		//    upper faces stay bright, and dark contact_ao dilates cleanly across UV gutters.
		BakedMaps block_nodil = tex::bake_geometry_maps(
			block_ref,
			&block_tri,
			&scene,
			{ .res = 96, .ao_samples = 32, .no_dilation = true, .threads = 4 },
			&tracker)!!;
		defer block_nodil.free();

		BakedMaps block_dil = tex::bake_geometry_maps(
			block_ref,
			&block_tri,
			&scene,
			{ .res = 96, .ao_samples = 32, .gutter_px = 4, .threads = 4 },
			&tracker)!!;
		defer block_dil.free();

		// +Z side wall (face 0) bottom texel row at the floor contact seam (`t = 0.005`) vs upper wall (`t = 0.94`).
		sz side_seam = uv_to_texel(&block_nodil, grid_face_uv(0, 3, 2, 0.5f, 0.005f));
		sz side_high = uv_to_texel(&block_nodil, grid_face_uv(0, 3, 2, 0.5f, 0.94f));
		sz block_top = uv_to_texel(&block_nodil, grid_face_uv(4, 3, 2, 0.5f, 0.5f));
		sz block_bot = uv_to_texel(&block_nodil, grid_face_uv(5, 3, 2, 0.5f, 0.5f));
		test::eq(block_nodil.valid[side_seam], true);
		test::eq(block_nodil.valid[side_high], true);
		test::eq(block_nodil.valid[block_top], true);
		test::eq(block_nodil.valid[block_bot], true);
		test::lt(block_nodil.contact_ao[side_seam], block_nodil.contact_ao[side_high] - 0.12f);
		test::lt(block_nodil.contact_ao[block_bot], 0.25f);
		test::gt(block_nodil.contact_ao[side_high], 0.90f);
		test::gt(block_nodil.contact_ao[block_top], 0.90f);

		sz block_count = (sz)block_dil.width * (sz)block_dil.height;
		sz dark_gutter_texels = 0;
		for (sz i = 0; i < block_count; i++)
		{
			float cd = block_dil.contact_ao[i];
			assert(math::is_finite(cd) && cd >= 0.0f && cd <= 1.0f, "Dilated contact_ao must stay finite in [0, 1]");
			if (!block_nodil.valid[i] && block_dil.valid[i])
			{
				test::eq_approx(block_nodil.contact_ao[i], 1.0, delta: 1e-6);
				if (cd < 0.70f) dark_gutter_texels++;
			}
		}
		test::gt(dark_gutter_texels, (sz)30);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_narrow_strap_per_feature_edge_width_cap_and_override()
{
	// 1. Merged scene with a 1m cube (bbox_diag ~ 1.73m -> auto global edge_width ~ 60.6mm)
	//    and a narrow 60mm wide iron strap beside it.
	PolyMesh big = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer big.free();
	PolyMesh strap = mesh::prim_box(0.06, 0.50, 0.012)!!;
	defer strap.free();
	foreach (&v : strap.verts) v.x += 0.80;
	big.append(&strap);
	mesh::op_uv_unwrap(&big)!!;

	TriMesh tri = big.triangulate(mem);
	defer tri.free();

	BakedMaps auto_maps = tex::bake_geometry_maps(
		&big,
		&tri,
		null,
		{ .res = 512, .disable_ao = true, .no_dilation = true, .threads = 4 })!!;
	defer auto_maps.free();

	// Collect edge_wear on the strap's +Z face: center band (|x-0.80| < 0.008) vs edge band (|x-0.80| > 0.020),
	// plus the large box's +Z face near its right edge (0.47 < x < 0.49).
	double strap_center_sum = 0.0;
	sz strap_center_n = 0;
	double strap_edge_sum = 0.0;
	sz strap_edge_n = 0;
	double big_edge_sum = 0.0;
	sz big_edge_n = 0;

	sz count = (sz)auto_maps.width * (sz)auto_maps.height;
	for (sz i = 0; i < count; i++)
	{
		if (!auto_maps.valid[i]) continue;
		Vec3f p = auto_maps.position[i];
		Vec3f n = auto_maps.normal[i];
		if (n.z < 0.9f) continue;

		if (p.x > 0.70f && math::abs(p.y) < 0.15f)
		{
			float dx = math::abs(p.x - 0.80f);
			if (dx < 0.008f)
			{
				strap_center_sum += (double)auto_maps.edge_wear[i];
				strap_center_n++;
			}
			else if (dx > 0.020f)
			{
				strap_edge_sum += (double)auto_maps.edge_wear[i];
				strap_edge_n++;
			}
		}
		else if (p.x > 0.47f && p.x < 0.49f && math::abs(p.y) < 0.25f)
		{
			big_edge_sum += (double)auto_maps.edge_wear[i];
			big_edge_n++;
		}
	}
	test::gt(strap_center_n, (sz)10);
	test::gt(strap_edge_n, (sz)10);
	test::gt(big_edge_n, (sz)10);

	// Auto per-feature cap keeps the narrow strap center clean while edges and large box keep crisp wear.
	test::lt(strap_center_sum / (double)strap_center_n, 0.05);
	test::gt(strap_edge_sum / (double)strap_edge_n, 0.45);
	test::gt(big_edge_sum / (double)big_edge_n, 0.45);

	// 2. Explicit edge_width = 0.06m overrides the per-feature cap (wear reaches the 30mm strap center).
	BakedMaps wide_maps = tex::bake_geometry_maps(
		&big,
		&tri,
		null,
		{ .res = 512, .disable_ao = true, .edge_width = 0.06f, .threads = 4 })!!;
	defer wide_maps.free();

	double wide_center_sum = 0.0;
	sz wide_center_n = 0;
	for (sz i = 0; i < count; i++)
	{
		if (!wide_maps.valid[i]) continue;
		Vec3f p = wide_maps.position[i];
		Vec3f n = wide_maps.normal[i];
		if (n.z > 0.9f && p.x > 0.70f && math::abs(p.y) < 0.15f && math::abs(p.x - 0.80f) < 0.008f)
		{
			wide_center_sum += (double)wide_maps.edge_wear[i];
			wide_center_n++;
		}
	}
	test::gt(wide_center_n, (sz)10);
	test::gt(wide_center_sum / (double)wide_center_n, 0.40);

	// 3. Explicit small edge_width = 0.005m tightens wear even on the large box.
	BakedMaps tight_maps = tex::bake_geometry_maps(
		&big,
		&tri,
		null,
		{ .res = 512, .disable_ao = true, .edge_width = 0.005f, .threads = 4 })!!;
	defer tight_maps.free();

	double tight_big_sum = 0.0;
	sz tight_big_n = 0;
	for (sz i = 0; i < count; i++)
	{
		if (!tight_maps.valid[i]) continue;
		Vec3f p = tight_maps.position[i];
		Vec3f n = tight_maps.normal[i];
		if (n.z > 0.9f && p.x > 0.47f && p.x < 0.49f && math::abs(p.y) < 0.25f)
		{
			tight_big_sum += (double)tight_maps.edge_wear[i];
			tight_big_n++;
		}
	}
	test::gt(tight_big_n, (sz)10);
	test::lt(tight_big_sum / (double)tight_big_n, 0.05);

	// 4. 1-segment chamfered box preserves intended wear across its narrow bevel strips.
	PolyMesh raw = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer raw.free();
	PolyMesh chamf = mesh::op_bevel_edges(&raw, { .kind = ALL }, 0.015, segs: 1)!!;
	defer chamf.free();
	mesh::op_uv_unwrap(&chamf)!!;
	TriMesh ctri = chamf.triangulate(mem);
	defer ctri.free();

	BakedMaps cmaps = tex::bake_geometry_maps(
		&chamf,
		&ctri,
		null,
		{ .res = 256, .disable_ao = true, .no_dilation = true, .threads = 4 })!!;
	defer cmaps.free();

	double bevel_wear_sum = 0.0;
	sz bevel_n = 0;
	double flat_wear_sum = 0.0;
	sz flat_n = 0;
	sz ccount = (sz)cmaps.width * (sz)cmaps.height;
	for (sz i = 0; i < ccount; i++)
	{
		if (!cmaps.valid[i]) continue;
		Vec3f n = cmaps.normal[i];
		Vec3f p = cmaps.position[i];
		if (n.y > 0.95f && math::abs(p.x) < 0.20f && math::abs(p.z) < 0.20f)
		{
			flat_wear_sum += (double)cmaps.edge_wear[i];
			flat_n++;
		}
		else if (n.y > 0.60f && n.y < 0.80f && math::abs(n.x) > 0.60f && math::abs(p.z) < 0.20f)
		{
			bevel_wear_sum += (double)cmaps.edge_wear[i];
			bevel_n++;
		}
	}
	test::gt(bevel_n, (sz)10);
	test::gt(flat_n, (sz)20);
	// A 45-degree chamfer edge has strength = 0.25; bevel strip must retain >70% of that strength across its width.
	test::gt(bevel_wear_sum / (double)bevel_n, 0.18);
	test::lt(flat_wear_sum / (double)flat_n, 0.05);
}

fn void test_baker_respects_per_face_smooth_angle_for_concave_fold()
{
	// Two 1x1 quads meeting at a 38 deg concave fold: smooth(48) stays crease-free, flat() triggers cavity.
	double ang = 38.0 * math::PI / 180.0;
	double dy = math::sin(ang);
	double dz = math::cos(ang);

	PolyMesh m_smooth;
	m_smooth.init(mem);
	defer m_smooth.free();
	uint v0 = m_smooth.add_vert({ -0.5, 0.0, -1.0 });
	uint v1 = m_smooth.add_vert({  0.5, 0.0, -1.0 });
	uint v2 = m_smooth.add_vert({  0.5, 0.0,  0.0 });
	uint v3 = m_smooth.add_vert({ -0.5, 0.0,  0.0 });
	uint v4 = m_smooth.add_vert({  0.5, dy,   dz });
	uint v5 = m_smooth.add_vert({ -0.5, dy,   dz });
	m_smooth.add_face({ v0, v3, v2, v1 }, 0);
	m_smooth.add_face({ v3, v5, v4, v2 }, 0);
	m_smooth.set_smooth(48.0f);
	mesh::op_uv_unwrap(&m_smooth, 66.0, 0.02)!!;

	PolyMesh m_flat = m_smooth.clone(mem);
	defer m_flat.free();
	m_flat.set_flat();

	TriMesh ts = m_smooth.triangulate(mem);
	defer ts.free();
	TriMesh tf = m_flat.triangulate(mem);
	defer tf.free();

	BakeOptions opts = { .res = 128, .disable_ao = true, .no_dilation = true, .threads = 2 };
	BakedMaps ms = tex::bake_geometry_maps(&m_smooth, &ts, null, opts)!!;
	defer ms.free();
	BakedMaps mf = tex::bake_geometry_maps(&m_flat, &tf, null, opts)!!;
	defer mf.free();

	float max_cav_smooth = 0.0f;
	float max_cav_flat = 0.0f;
	sz count = (sz)ms.width * (sz)ms.height;
	for (sz i = 0; i < count; i++)
	{
		if (ms.valid[i] && ms.cavity[i] > max_cav_smooth) max_cav_smooth = ms.cavity[i];
		if (mf.valid[i] && mf.cavity[i] > max_cav_flat) max_cav_flat = mf.cavity[i];
	}
	// A 38 deg concave fold has strength = 0.25 under the default 35 deg sharp threshold when flat,
	// and produces zero sharp-edge cavity when smoothed to 48 deg.
	test::gt(max_cav_flat, 0.20f);
	test::lt(max_cav_smooth, 0.05f);
}
