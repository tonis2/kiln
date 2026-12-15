module kiln_vfx_mesh_anim_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

macro void @assert_valid_vfx_uv_mesh(PolyMesh* m)
{
	test::gt(m.verts.len(), 0);
	test::gt(m.faces.len(), 0);
	test::eq(m.uvs.len(), m.face_verts.len());

	MeshInvariants inv = mesh::check_invariants(m);
	test::eq(inv.nan_verts, 0);
	test::eq(inv.degenerate_faces, 0);
	test::eq(inv.non_manifold_edges, 0);
	test::eq(inv.consistent_winding, true);

	float min_u = float::max;
	float max_u = -float::max;
	float min_v = float::max;
	float max_v = -float::max;
	foreach (uv : m.uvs)
	{
		test::eq(math::is_finite(uv.x), true);
		test::eq(math::is_finite(uv.y), true);
		test::ge(uv.x, -1e-6f);
		test::le(uv.x, 1.0f + 1e-6f);
		test::ge(uv.y, -1e-6f);
		test::le(uv.y, 1.0f + 1e-6f);
		if (uv.x < min_u) min_u = uv.x;
		if (uv.x > max_u) max_u = uv.x;
		if (uv.y < min_v) min_v = uv.y;
		if (uv.y > max_v) max_v = uv.y;
	}
	test::eq_approx(min_u, 0.0f, delta: 1e-5f);
	test::eq_approx(max_u, 1.0f, delta: 1e-5f);
	test::eq_approx(min_v, 0.0f, delta: 1e-5f);
	test::eq_approx(max_v, 1.0f, delta: 1e-5f);

	TriMesh tri = m.triangulate(mem);
	defer tri.free();
	test::eq(tri.uvs.len(), tri.positions.len());
	mesh::compute_tangents(&tri);
	test::eq(tri.tangents.len(), tri.positions.len());
	foreach (t : tri.tangents)
	{
		test::eq(math::is_finite(t.x) && math::is_finite(t.y) && math::is_finite(t.z) && math::is_finite(t.w), true);
		float len = math::sqrt(t.x * t.x + t.y * t.y + t.z * t.z);
		test::eq_approx(len, 1.0f, delta: 1e-4f);
	}
}

fn void test_vfx_ribbon_modes_and_validation()
{
	// 1. Direct polyline (segs = 0) along +Z has +Y face normals and exact arc-length UVs.
	Vec3d[3] line = { { 0, 0, 0 }, { 0, 0, 1 }, { 0, 0, 3 } };
	PolyMesh direct = mesh::vfx_ribbon(&line, width: 0.4, twist_deg: 0.0, taper: 0.0, segs: 0)!!;
	defer direct.free();
	@assert_valid_vfx_uv_mesh(&direct);
	test::eq(direct.faces.len(), 2);
	test::eq_approx(direct.face_normal(0).y, 1.0, delta: 1e-9);
	// Midpoint at z=1 has arc length 1/3 -> v = 1/3.
	test::eq_approx(direct.uvs[1].y, 1.0f / 3.0f, delta: 1e-5f);

	// 2. Resampled Catmull-Rom curve with twist and full point taper.
	Vec3d[4] curve = { { 0, 0, 0 }, { 0.5, 0.4, 0.8 }, { -0.4, 0.9, 1.6 }, { 0.2, 1.5, 2.4 } };
	PolyMesh twisted = mesh::vfx_ribbon(&curve, width: 0.3, twist_deg: 180.0, taper: 1.0, segs: 20)!!;
	defer twisted.free();
	@assert_valid_vfx_uv_mesh(&twisted);
	test::eq(twisted.faces.len(), 20);
	test::eq(twisted.faces[0].count, 3);
	test::eq(twisted.faces[^1].count, 3);

	// 3. Linear 2-point resample with partial taper and vertical path.
	Vec3d[2] vert_pts = { { 0, 0, 0 }, { 0, 2, 0 } };
	PolyMesh resampled_2 = mesh::vfx_ribbon(&vert_pts, width: 0.5, twist_deg: 90.0, taper: 0.5, segs: 8)!!;
	defer resampled_2.free();
	@assert_valid_vfx_uv_mesh(&resampled_2);
	test::eq(resampled_2.faces.len(), 8);

	// 4. Invalid args + negative segs uses points directly.
	PolyMesh neg_segs = mesh::vfx_ribbon(&line, segs: -1)!!;
	defer neg_segs.free();
	@assert_valid_vfx_uv_mesh(&neg_segs);
	test::eq(neg_segs.faces.len(), 2);

	Vec3d[1] too_short = { { 0, 0, 0 } };
	Vec3d[2] coincident = { { 1, 2, 3 }, { 1, 2, 3 } };
	test::@error(mesh::vfx_ribbon(&too_short), mesh::INVALID_VFX_ARGS);
	test::@error(mesh::vfx_ribbon(&coincident), mesh::INVALID_VFX_ARGS);
	test::@error(mesh::vfx_ribbon(&line, width: 0.0), mesh::INVALID_VFX_ARGS);
	test::@error(mesh::vfx_ribbon(&line, taper: -0.1), mesh::INVALID_VFX_ARGS);
	test::@error(mesh::vfx_ribbon(&line, taper: 1.5), mesh::INVALID_VFX_ARGS);
	test::@error(mesh::vfx_ribbon(&line, segs: 257), mesh::INVALID_VFX_ARGS);
}

fn void test_vfx_slash_geometry_and_uvs()
{
	PolyMesh slash = mesh::vfx_slash(radius: 1.2, arc_deg: 150.0, width: 0.35, tilt_deg: 0.0, taper: 0.85, segs: 24)!!;
	defer slash.free();
	@assert_valid_vfx_uv_mesh(&slash);
	test::eq(slash.faces.len(), 24);

	Aabb3d box = slash.aabb();
	test::eq_approx(box.min.y, 0.0, delta: 1e-9);
	test::eq_approx(box.max.y, 0.0, delta: 1e-9);
	test::eq_approx(box.max.z, 1.2, delta: 1e-6);
	test::eq_approx(slash.face_normal(0).y, 1.0, delta: 1e-9);

	// Tilted sharp-tipped slash (taper = 1.0).
	PolyMesh tilted = mesh::vfx_slash(radius: 1.0, arc_deg: 180.0, width: 0.4, tilt_deg: 35.0, taper: 1.0, segs: 16)!!;
	defer tilted.free();
	@assert_valid_vfx_uv_mesh(&tilted);
	Aabb3d tbox = tilted.aabb();
	test::lt(tbox.min.y, -0.3);
	test::gt(tbox.max.y, 0.3);

	// Full 360-degree sweep with uniform width.
	PolyMesh full = mesh::vfx_slash(radius: 1.0, arc_deg: 360.0, width: 0.2, tilt_deg: 0.0, taper: 0.0, segs: 16)!!;
	defer full.free();
	@assert_valid_vfx_uv_mesh(&full);

	test::@error(mesh::vfx_slash(radius: 0.0), mesh::INVALID_VFX_ARGS);
	test::@error(mesh::vfx_slash(radius: 1.0, width: 1.5), mesh::INVALID_VFX_ARGS);
	test::@error(mesh::vfx_slash(arc_deg: 0.0), mesh::INVALID_VFX_ARGS);
	test::@error(mesh::vfx_slash(arc_deg: 361.0), mesh::INVALID_VFX_ARGS);
	test::@error(mesh::vfx_slash(segs: 0), mesh::INVALID_VFX_ARGS);
}

fn void test_vfx_cone_vortex_and_apex()
{
	PolyMesh vortex = mesh::vfx_cone(r_bot: 0.2, r_top: 0.9, height: 2.0, twist_deg: 180.0, segs: 24, rings: 8)!!;
	defer vortex.free();
	@assert_valid_vfx_uv_mesh(&vortex);

	MeshInvariants inv = mesh::check_invariants(&vortex);
	test::eq(inv.watertight, false);
	test::eq(inv.boundary_edges, 48); // Open bottom + open top rims only; seam is topologically manifold.
	test::eq_approx(inv.bounds.min.y, 0.0, delta: 1e-9);
	test::eq_approx(inv.bounds.max.y, 2.0, delta: 1e-9);

	// Verify seam column duplicates u=0 and u=1 across wrap without wrapping backwards.
	test::eq_approx(vortex.uvs[0].x, 0.0f, delta: 1e-6f);
	sz last_face_start = vortex.faces[23].start;
	test::eq_approx(vortex.uvs[last_face_start + 1].x, 1.0f, delta: 1e-6f);

	// Triangulation splits UV seam while keeping smooth normal identical across u=0 and u=1.
	TriMesh vtri = vortex.triangulate(mem);
	defer vtri.free();
	Vec3f p0 = { 0.2f, 0.0f, 0.0f };
	Vec3f n_u0;
	Vec3f n_u1;
	bool saw_u0 = false;
	bool saw_u1 = false;
	for (sz i = 0; i < vtri.positions.len(); i++)
	{
		Vec3f dp = vtri.positions[i] - p0;
		if (dp.dot(dp) < 1e-8f)
		{
			if (math::abs(vtri.uvs[i].x) < 1e-5f) { n_u0 = vtri.normals[i]; saw_u0 = true; }
			if (math::abs(vtri.uvs[i].x - 1.0f) < 1e-5f) { n_u1 = vtri.normals[i]; saw_u1 = true; }
		}
	}
	test::eq(saw_u0, true);
	test::eq(saw_u1, true);
	test::eq_approx(n_u0.x, n_u1.x, delta: 1e-5f);
	test::eq_approx(n_u0.y, n_u1.y, delta: 1e-5f);
	test::eq_approx(n_u0.z, n_u1.z, delta: 1e-5f);

	// Pointed bottom apex cone (open top only).
	PolyMesh cone_bot = mesh::vfx_cone(r_bot: 0.0, r_top: 0.6, height: 1.2, segs: 16, rings: 4)!!;
	defer cone_bot.free();
	@assert_valid_vfx_uv_mesh(&cone_bot);
	test::eq(mesh::check_invariants(&cone_bot).boundary_edges, 16);

	// Pointed top apex cone (open bottom only).
	PolyMesh cone_top = mesh::vfx_cone(r_bot: 0.6, r_top: 0.0, height: 1.2, segs: 16, rings: 4)!!;
	defer cone_top.free();
	@assert_valid_vfx_uv_mesh(&cone_top);
	test::eq(mesh::check_invariants(&cone_top).boundary_edges, 16);

	test::@error(mesh::vfx_cone(r_bot: 0.0, r_top: 0.0), mesh::INVALID_VFX_ARGS);
	test::@error(mesh::vfx_cone(height: 0.0), mesh::INVALID_VFX_ARGS);
	test::@error(mesh::vfx_cone(segs: 2), mesh::INVALID_VFX_ARGS);
	test::@error(mesh::vfx_cone(rings: 0), mesh::INVALID_VFX_ARGS);
}

fn void test_vfx_ring_and_dome_and_billboard()
{
	// 1. Flat annulus ring.
	PolyMesh ring = mesh::vfx_ring(r_inner: 0.4, r_outer: 1.0, dome_h: 0.0, segs: 24, radial_rings: 1)!!;
	defer ring.free();
	@assert_valid_vfx_uv_mesh(&ring);
	test::eq(mesh::check_invariants(&ring).boundary_edges, 48);
	test::eq_approx(ring.face_normal(0).y, 1.0, delta: 1e-9);

	// 2. Shockwave dome ring (radial_rings >= 2 arches mid ring; radial_rings == 1 lifts outer rim).
	PolyMesh ripple = mesh::vfx_ring(r_inner: 0.2, r_outer: 1.0, dome_h: 0.3, segs: 20, radial_rings: 4)!!;
	defer ripple.free();
	@assert_valid_vfx_uv_mesh(&ripple);
	Aabb3d rbox = ripple.aabb();
	test::eq_approx(rbox.min.y, 0.0, delta: 1e-9);
	test::eq_approx(rbox.max.y, 0.3, delta: 1e-9);

	PolyMesh skirt = mesh::vfx_ring(r_inner: 0.2, r_outer: 1.0, dome_h: 0.25, segs: 16, radial_rings: 1)!!;
	defer skirt.free();
	@assert_valid_vfx_uv_mesh(&skirt);
	test::eq_approx(skirt.aabb().max.y, 0.25, delta: 1e-9);

	// Filled disc when r_inner == 0.
	PolyMesh disc = mesh::vfx_ring(r_inner: 0.0, r_outer: 0.8, dome_h: 0.0, segs: 16, radial_rings: 2)!!;
	defer disc.free();
	@assert_valid_vfx_uv_mesh(&disc);
	test::eq(mesh::check_invariants(&disc).boundary_edges, 16);

	test::@error(mesh::vfx_ring(r_inner: 1.0, r_outer: 1.0), mesh::INVALID_VFX_ARGS);
	test::@error(mesh::vfx_ring(r_inner: 1.2, r_outer: 0.8), mesh::INVALID_VFX_ARGS);

	// 3. Hemisphere dome sitting on y = 0.
	PolyMesh hemi = mesh::vfx_dome(radius: 1.5, height_frac: 0.5, segs: 24, rings: 12)!!;
	defer hemi.free();
	@assert_valid_vfx_uv_mesh(&hemi);
	MeshInvariants hinv = mesh::check_invariants(&hemi);
	test::eq(hinv.watertight, false);
	test::eq(hinv.boundary_edges, 24);
	test::eq_approx(hinv.bounds.min.y, 0.0, delta: 1e-9);
	test::eq_approx(hinv.bounds.max.y, 1.5, delta: 1e-9);

	// 4. Full watertight sphere dome sitting on y = 0 (centered at y = radius).
	PolyMesh sphere = mesh::vfx_dome(radius: 0.75, height_frac: 1.0, segs: 20, rings: 10)!!;
	defer sphere.free();
	@assert_valid_vfx_uv_mesh(&sphere);
	MeshInvariants sinv = mesh::check_invariants(&sphere);
	test::eq(sinv.ok, true);
	test::eq(sinv.watertight, true);
	test::eq(sinv.genus, 0);
	test::eq_approx(sinv.bounds.min.y, 0.0, delta: 1e-9);
	test::eq_approx(sinv.bounds.max.y, 1.5, delta: 1e-9);

	test::@error(mesh::vfx_dome(radius: 0.0), mesh::INVALID_VFX_ARGS);
	test::@error(mesh::vfx_dome(height_frac: 0.0), mesh::INVALID_VFX_ARGS);
	test::@error(mesh::vfx_dome(height_frac: 1.2), mesh::INVALID_VFX_ARGS);
	test::@error(mesh::vfx_dome(height_frac: 1.0, rings: 1), mesh::INVALID_VFX_ARGS);

	// 5. Billboard quad facing +Z centered at origin with glTF top-left (0, 0) UVs.
	PolyMesh quad = mesh::vfx_billboard(width: 2.0, height: 1.0)!!;
	defer quad.free();
	@assert_valid_vfx_uv_mesh(&quad);
	test::eq(quad.verts.len(), 4);
	test::eq(quad.faces.len(), 1);
	test::eq_approx(quad.face_normal(0).z, 1.0, delta: 1e-9);
	Aabb3d qbox = quad.aabb();
	test::eq_approx(qbox.min.x, -1.0, delta: 1e-9);
	test::eq_approx(qbox.max.x,  1.0, delta: 1e-9);
	test::eq_approx(qbox.min.y, -0.5, delta: 1e-9);
	test::eq_approx(qbox.max.y,  0.5, delta: 1e-9);
	test::eq_approx(qbox.min.z,  0.0, delta: 1e-9);
	test::eq_approx(qbox.max.z,  0.0, delta: 1e-9);
	// Top-left vertex (-1, +0.5, 0) has UV (0, 0); bottom-right (+1, -0.5, 0) has UV (1, 1).
	test::eq_approx(quad.uvs[3].x, 0.0f, delta: 1e-6f);
	test::eq_approx(quad.uvs[3].y, 0.0f, delta: 1e-6f);
	test::eq_approx(quad.uvs[1].x, 1.0f, delta: 1e-6f);
	test::eq_approx(quad.uvs[1].y, 1.0f, delta: 1e-6f);

	test::@error(mesh::vfx_billboard(width: 0.0, height: 1.0), mesh::INVALID_VFX_ARGS);
	test::@error(mesh::vfx_billboard(width: 1.0, height: -1.0), mesh::INVALID_VFX_ARGS);
}

fn void test_anim_channel_sampling_slerp_and_sorting()
{
	// 1. Out-of-order add_key maintains sorted ascending order + LINEAR clamping.
	AnimChannel pos;
	pos.init(mem, NODE_TRANSLATION, "slash", LINEAR);
	defer pos.free();
	pos.add_key(2.0f, { 2.0f, 4.0f, 6.0f, 0.0f });
	pos.add_key(0.0f, { 0.0f, 0.0f, 0.0f, 0.0f });
	pos.add_key(1.0f, { 1.0f, 2.0f, 3.0f, 0.0f });

	test::eq_approx(pos.keys[0].time, 0.0f, delta: 1e-6f);
	test::eq_approx(pos.keys[1].time, 1.0f, delta: 1e-6f);
	test::eq_approx(pos.keys[2].time, 2.0f, delta: 1e-6f);

	float[4] s_pre = pos.sample(-1.0f);
	test::eq_approx(s_pre[0], 0.0f, delta: 1e-6f);
	float[4] s_mid = pos.sample(0.5f);
	test::eq_approx(s_mid[0], 0.5f, delta: 1e-6f);
	test::eq_approx(s_mid[1], 1.0f, delta: 1e-6f);
	test::eq_approx(s_mid[2], 1.5f, delta: 1e-6f);
	float[4] s_post = pos.sample(5.0f);
	test::eq_approx(s_post[0], 2.0f, delta: 1e-6f);
	test::eq_approx(s_post[2], 6.0f, delta: 1e-6f);

	// 2. STEP interpolation + direct push + sort_keys.
	AnimChannel step;
	step.init(mem, MAT_ALPHA, "fx_mat", STEP);
	defer step.free();
	step.keys.push({ .time = 1.0f, .value = { 0.25f, 0, 0, 0 } });
	step.keys.push({ .time = 0.0f, .value = { 1.0f, 0, 0, 0 } });
	step.sort_keys();
	test::eq_approx(step.sample(0.0f)[0], 1.0f, delta: 1e-6f);
	test::eq_approx(step.sample(0.99f)[0], 1.0f, delta: 1e-6f);
	test::eq_approx(step.sample(1.0f)[0], 0.25f, delta: 1e-6f);

	// 3. Shortest-path slerp for NODE_ROTATION across antipodal sign-flipped quaternions.
	Vec4f q0 = mesh::euler_deg_to_quat({ 0.0f, 0.0f, 0.0f });
	Vec4f q1_raw = mesh::euler_deg_to_quat({ 0.0f, 60.0f, 0.0f });
	// Negate q1 (-q represents identical 3D rotation on opposite hemisphere).
	Vec4f q1_neg = -q1_raw;

	// Verify euler_deg_to_quat matches kmath::quat_from_euler_deg (Rz * Ry * Rx).
	Vec4d expected_d = kmath::quat_from_euler_deg({ 15.0, 45.0, -30.0 });
	Vec4f got_f = mesh::euler_deg_to_quat({ 15.0f, 45.0f, -30.0f });
	test::eq_approx(got_f.x, (float)expected_d.x, delta: 1e-5f);
	test::eq_approx(got_f.y, (float)expected_d.y, delta: 1e-5f);
	test::eq_approx(got_f.z, (float)expected_d.z, delta: 1e-5f);
	test::eq_approx(got_f.w, (float)expected_d.w, delta: 1e-5f);

	AnimChannel rot;
	rot.init(mem, NODE_ROTATION, "slash", LINEAR);
	defer rot.free();
	rot.add_key(0.0f, { q0.x, q0.y, q0.z, q0.w });
	rot.add_key(1.0f, { q1_neg.x, q1_neg.y, q1_neg.z, q1_neg.w });

	float[4] r_mid = rot.sample(0.5f);
	Vec4f q_expected_30 = mesh::euler_deg_to_quat({ 0.0f, 30.0f, 0.0f });
	float dot_mid = math::abs(
		r_mid[0] * q_expected_30.x + r_mid[1] * q_expected_30.y +
		r_mid[2] * q_expected_30.z + r_mid[3] * q_expected_30.w);
	test::eq_approx(dot_mid, 1.0f, delta: 1e-5f);
	float qlen = math::sqrt(r_mid[0]*r_mid[0] + r_mid[1]*r_mid[1] + r_mid[2]*r_mid[2] + r_mid[3]*r_mid[3]);
	test::eq_approx(qlen, 1.0f, delta: 1e-6f);
}

fn void test_anim_clip_wrap_sample_and_scene_clone()
{
	AnimClip clip;
	clip.init(mem, "slash_vfx", duration: 0.0f, loop: true);

	AnimChannel n_pos;
	n_pos.init(mem, NODE_TRANSLATION, "blade");
	n_pos.add_key(0.0f, { 0.0f, 0.0f, 0.0f, 0.0f });
	n_pos.add_key(2.0f, { 4.0f, 0.0f, 0.0f, 0.0f });
	clip.add_channel(n_pos);

	AnimChannel n_scale;
	n_scale.init(mem, NODE_SCALE, "blade");
	n_scale.add_key(0.0f, { 1.0f, 1.0f, 1.0f, 0.0f });
	n_scale.add_key(1.0f, { 2.0f, 2.0f, 2.0f, 0.0f });
	clip.add_channel(n_scale);

	AnimChannel n_rot;
	n_rot.init(mem, NODE_ROTATION, "blade");
	n_rot.add_key(0.0f, { 0.0f, 0.0f, 0.0f, 1.0f });
	Vec4f q90 = mesh::euler_deg_to_quat({ 0.0f, 90.0f, 0.0f });
	n_rot.add_key(2.0f, { q90.x, q90.y, q90.z, q90.w });
	clip.add_channel(n_rot);

	AnimChannel m_uv;
	m_uv.init(mem, MAT_UV_OFFSET, "energy");
	m_uv.add_key(0.0f, { 0.0f, 0.0f, 0.0f, 0.0f });
	m_uv.add_key(2.0f, { 1.0f, 2.0f, 0.0f, 0.0f });
	clip.add_channel(m_uv);

	AnimChannel m_scale;
	m_scale.init(mem, MAT_UV_SCALE, "energy");
	m_scale.add_key(0.0f, { 1.0f, 1.0f, 0.0f, 0.0f });
	m_scale.add_key(2.0f, { 3.0f, 5.0f, 0.0f, 0.0f });
	clip.add_channel(m_scale);

	AnimChannel m_rot;
	m_rot.init(mem, MAT_UV_ROTATION, "energy");
	m_rot.add_key(0.0f, { 0.0f, 0.0f, 0.0f, 0.0f });
	m_rot.add_key(2.0f, { 2.0f, 0.0f, 0.0f, 0.0f });
	clip.add_channel(m_rot);

	AnimChannel m_base;
	m_base.init(mem, MAT_BASE_COLOR, "energy");
	m_base.add_key(0.0f, { 0.0f, 0.2f, 0.4f, 1.0f });
	m_base.add_key(2.0f, { 1.0f, 0.8f, 0.6f, 0.0f });
	clip.add_channel(m_base);

	AnimChannel m_alpha;
	m_alpha.init(mem, MAT_ALPHA, "energy");
	m_alpha.add_key(0.0f, { 1.0f, 0.0f, 0.0f, 0.0f });
	m_alpha.add_key(2.0f, { 0.2f, 0.0f, 0.0f, 0.0f });
	clip.add_channel(m_alpha);

	AnimChannel m_emissive;
	m_emissive.init(mem, MAT_EMISSIVE_STRENGTH, "energy");
	m_emissive.add_key(0.0f, { 1.0f, 0.0f, 0.0f, 0.0f });
	m_emissive.add_key(2.0f, { 5.0f, 0.0f, 0.0f, 0.0f });
	clip.add_channel(m_emissive);

	AnimChannel m_color;
	m_color.init(mem, MAT_EMISSIVE_COLOR, "energy");
	m_color.add_key(0.0f, { 0.0f, 0.5f, 1.0f, 0.0f });
	m_color.add_key(2.0f, { 1.0f, 0.5f, 0.0f, 0.0f });
	clip.add_channel(m_color);

	test::eq_approx(clip.effective_duration(), 2.0f, delta: 1e-6f);
	test::eq_approx(clip.wrap_time(2.5f), 0.5f, delta: 1e-6f);
	test::eq_approx(clip.wrap_time(-0.5f), 1.5f, delta: 1e-6f);
	test::eq_approx(clip.wrap_time(2.0f), 0.0f, delta: 1e-6f);

	SampledNodeTrs trs = clip.sample_node("blade", 2.5f); // wraps to 0.5s
	test::eq(trs.has_translation, true);
	test::eq(trs.has_rotation, true);
	test::eq(trs.has_scale, true);
	test::eq_approx(trs.translation.x, 1.0f, delta: 1e-6f);
	test::eq_approx(trs.scale.x, 1.5f, delta: 1e-6f);
	Vec4f q225 = mesh::euler_deg_to_quat({ 0.0f, 22.5f, 0.0f });
	test::eq_approx(math::abs(trs.rotation.dot(q225)), 1.0f, delta: 1e-5f);

	SampledMatAnim mat = clip.sample_material("energy", 3.0f); // wraps to 1.0s
	test::eq(mat.has_uv_offset, true);
	test::eq(mat.has_uv_scale, true);
	test::eq(mat.has_uv_rot, true);
	test::eq(mat.has_base_color, true);
	test::eq(mat.has_alpha, true);
	test::eq(mat.has_emissive_strength, true);
	test::eq(mat.has_emissive_color, true);
	test::eq_approx(mat.uv_offset.x, 0.5f, delta: 1e-6f);
	test::eq_approx(mat.uv_offset.y, 1.0f, delta: 1e-6f);
	test::eq_approx(mat.uv_scale.x, 2.0f, delta: 1e-6f);
	test::eq_approx(mat.uv_scale.y, 3.0f, delta: 1e-6f);
	test::eq_approx(mat.uv_rot, 1.0f, delta: 1e-6f);
	test::eq_approx(mat.base_color.x, 0.5f, delta: 1e-6f);
	test::eq_approx(mat.base_color.w, 0.5f, delta: 1e-6f);
	test::eq_approx(mat.alpha, 0.6f, delta: 1e-6f);
	test::eq_approx(mat.emissive_strength, 3.0f, delta: 1e-6f);
	test::eq_approx(mat.emissive_color.x, 0.5f, delta: 1e-6f);
	test::eq_approx(mat.emissive_color.z, 0.5f, delta: 1e-6f);

	// Unmatched target returns all false flags.
	SampledNodeTrs missing_node = clip.sample_node("energy", 0.5f);
	test::eq(missing_node.has_translation, false);
	test::eq(missing_node.has_rotation, false);
	test::eq(missing_node.has_scale, false);
	SampledMatAnim missing_mat = clip.sample_material("blade", 0.5f);
	test::eq(missing_mat.has_uv_offset, false);
	test::eq(missing_mat.has_alpha, false);

	// Non-looping clip clamps at boundaries.
	clip.loop = false;
	test::eq_approx(clip.wrap_time(-1.0f), 0.0f, delta: 1e-6f);
	test::eq_approx(clip.wrap_time(5.0f), 2.0f, delta: 1e-6f);

	// Scene add_animation, replace by name, find_animation, and deep clone isolation.
	Scene scene;
	scene.init(mem);
	defer scene.free();
	scene.add_animation(clip);

	AnimClip* found = scene.find_animation("slash_vfx")!!;
	test::eq(found.channels.len(), 10);
	test::@error(scene.find_animation("missing"), mesh::ANIMATION_NOT_FOUND);

	Scene snap = scene.clone(mem);
	defer snap.free();

	// Mutate original and replace clip in original; clone must stay isolated.
	found.channels[0].keys[1].value[0] = 99.0f;
	AnimClip replacement;
	replacement.init(mem, "slash_vfx", duration: 4.0f, loop: false);
	scene.add_animation(replacement);

	test::eq(scene.animations.len(), 1);
	test::eq_approx(scene.find_animation("slash_vfx")!!.duration, 4.0f, delta: 1e-6f);
	test::eq(scene.find_animation("slash_vfx")!!.channels.len(), 0);

	AnimClip* snap_clip = snap.find_animation("slash_vfx")!!;
	test::eq(snap_clip.channels.len(), 10);
	test::eq_approx(snap_clip.channels[0].keys[1].value[0], 4.0f, delta: 1e-6f);
}

fn void test_vfx_and_anim_no_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	@pool()
	{
		Vec3d[3] pts = { { 0, 0, 0 }, { 0.5, 0.3, 0.5 }, { 1.0, 0.0, 1.0 } };
		PolyMesh m1 = mesh::vfx_ribbon(&pts, segs: 8, allocator: &tracker)!!;
		m1.free();
		PolyMesh m2 = mesh::vfx_slash(segs: 12, allocator: &tracker)!!;
		m2.free();
		PolyMesh m3 = mesh::vfx_cone(segs: 12, rings: 4, allocator: &tracker)!!;
		m3.free();
		PolyMesh m4 = mesh::vfx_ring(segs: 12, radial_rings: 3, allocator: &tracker)!!;
		m4.free();
		PolyMesh m5 = mesh::vfx_dome(height_frac: 1.0, segs: 12, rings: 6, allocator: &tracker)!!;
		m5.free();
		PolyMesh m6 = mesh::vfx_billboard(allocator: &tracker)!!;
		m6.free();

		Scene s;
		s.init(&tracker);
		AnimClip c;
		c.init(&tracker, "fx", duration: 1.0f, loop: true);
		AnimChannel ch;
		ch.init(mem, MAT_UV_ROTATION, "mat"); // Cross-allocator re-home test.
		ch.add_key(0.0f, { 0.0f, 0, 0, 0 });
		ch.add_key(1.0f, { 3.14f, 0, 0, 0 });
		c.add_channel(ch);
		s.add_animation(c);

		Scene s2 = s.clone(&tracker);
		s2.free();
		s.free();

		// Temp-allocator safety inside @pool() for all vfx_* generators.
		PolyMesh tm1 = mesh::vfx_ribbon(&pts, segs: 8, allocator: tmem)!!;
		test::eq(tm1.faces.len(), 8);
		PolyMesh tm2 = mesh::vfx_slash(segs: 8, allocator: tmem)!!;
		test::eq(tm2.faces.len(), 8);
		PolyMesh tm3 = mesh::vfx_cone(segs: 8, rings: 2, allocator: tmem)!!;
		test::eq(tm3.faces.len(), 16);
		PolyMesh tm4 = mesh::vfx_ring(segs: 8, allocator: tmem)!!;
		test::eq(tm4.faces.len(), 8);
		PolyMesh tm5 = mesh::vfx_dome(segs: 8, rings: 4, allocator: tmem)!!;
		test::eq(tm5.faces.len(), 32);
		PolyMesh tm6 = mesh::vfx_billboard(allocator: tmem)!!;
		test::eq(tm6.faces.len(), 1);
	};

	test::eq(tracker.allocated(), 0);
}
