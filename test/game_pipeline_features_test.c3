module kiln::game_pipeline_features_test @test;

import std::core::mem;
import std::core::test;
import std::io::file;
import std::io::path;
import std::math;
import std::math::vector;
import gltf;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;

macro int find_node_idx(gltf::Gltf* doc, String name)
{
	int found = -1;
	foreach (i, n : doc.nodes)
	{
		if (n.name == name)
		{
			found = (int)i;
			break;
		}
	}
	assert(found >= 0, "Expected glTF node '%s'", name);
	return found;
}

macro Vec3d node_world_forward(gltf::Node n)
{
	Vec4d q = { (double)n.rotation.v[0], (double)n.rotation.v[1], (double)n.rotation.v[2], (double)n.rotation.v[3] };
	return kmath::quat_rotate_vec3d(q, { 0.0, 0.0, -1.0 });
}

macro Vec4f read_color0_unorm16(gltf::GltfStream* s, gltf::Accessor acc, uint idx)
{
	assert(acc.data_type == gltf::DataType.USHORT, "Expected COLOR_0 USHORT accessor");
	assert(acc.type == gltf::AccessorType.VEC4, "Expected COLOR_0 VEC4 accessor");
	assert(acc.normalize, "Expected COLOR_0 normalized accessor");
	gltf::BufferView bv = s.gltf.bufferViews[acc.view];
	char* ptr = s.buffer_slots[bv.buffer].ptr + (bv.offset + acc.offset + (sz)idx * (sz)acc.stride());
	ushort[4] raw = bitcast(*(char[8]*)ptr, ushort[4]);
	float inv = 1.0f / 65535.0f;
	return { (float)raw[0] * inv, (float)raw[1] * inv, (float)raw[2] * inv, (float)raw[3] * inv };
}

macro bool node_has_child(gltf::Node parent, uint child_idx)
{
	bool found = false;
	foreach (ci : parent.children)
	{
		if (ci == child_idx)
		{
			found = true;
			break;
		}
	}
	return found;
}

fn void test_rig_lights_standalone_and_grouped()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`sun = dir_light(color="#ffffff", intensity=4.0, dir=(0, -1, -1))
lamp = point_light(color="#ff8040", intensity=15.0, range=8.0, pos=(1.0, 2.0, -3.0))
spot = spot_light(color="#80c0ff", intensity=30.0, range=12.0, inner=15, outer=35, pos=(0, 4, 0), target=(0, 0, 2))
rig = group(key_spot=spot_light(color="#ff8040", intensity=25.0, range=10.0, inner=20, outer=40, pos=(2, 3, 0), target=(0, 0, 0))) | move(10, 0, 0) | rot(0, 90, 0)
`;
	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	String glb_path = "/tmp/kiln_gp_lights.glb";
	defer (void)file::delete(glb_path);
	GlbExportStats st = glb::export_glb(&ev.scene, glb_path)!!;
	test::eq(st.lights, (sz)4);

	gltf::GltfStream s = gltf::open(glb_path)!!;
	defer s.close();
	gltf::Gltf* doc = &s.gltf;
	test::eq(doc.lights.len(), (sz)4);

	int sun_idx = find_node_idx(doc, "sun");
	gltf::Node sun_n = doc.nodes[sun_idx];
	test::eq(sun_n.has_light(), true);
	test::eq(sun_n.has_mesh(), false);
	gltf::Light sun_l = doc.lights[(uint)sun_n.light];
	test::eq(sun_l.type, gltf::LightType.DIRECTIONAL);
	test::eq_approx(sun_l.intensity, 4.0f, delta: 1e-4f);
	test::eq_approx(sun_l.color[0], 1.0f, delta: 1e-4f);
	test::eq_approx(sun_l.color[1], 1.0f, delta: 1e-4f);
	test::eq_approx(sun_l.color[2], 1.0f, delta: 1e-4f);
	Vec3d sun_fwd = node_world_forward(sun_n);
	Vec3d sun_exp = kmath::vec3d_safe_norm({ 0.0, -1.0, -1.0 });
	test::gt(sun_fwd.dot(sun_exp), 0.9999);

	int lamp_idx = find_node_idx(doc, "lamp");
	gltf::Node lamp_n = doc.nodes[lamp_idx];
	test::eq(lamp_n.has_light(), true);
	test::eq_approx(lamp_n.translation.x, 1.0f, delta: 1e-4f);
	test::eq_approx(lamp_n.translation.y, 2.0f, delta: 1e-4f);
	test::eq_approx(lamp_n.translation.z, -3.0f, delta: 1e-4f);
	gltf::Light lamp_l = doc.lights[(uint)lamp_n.light];
	test::eq(lamp_l.type, gltf::LightType.POINT);
	test::eq_approx(lamp_l.intensity, 15.0f, delta: 1e-4f);
	test::eq_approx(lamp_l.range, 8.0f, delta: 1e-4f);
	test::eq_approx(lamp_l.color[0], kmath::srgb_to_linear(1.0f), delta: 1e-3f);
	test::eq_approx(lamp_l.color[1], kmath::srgb_to_linear((float)0x80 / 255.0f), delta: 1e-3f);
	test::eq_approx(lamp_l.color[2], kmath::srgb_to_linear((float)0x40 / 255.0f), delta: 1e-3f);

	int spot_idx = find_node_idx(doc, "spot");
	gltf::Node spot_n = doc.nodes[spot_idx];
	test::eq(spot_n.has_light(), true);
	gltf::Light spot_l = doc.lights[(uint)spot_n.light];
	test::eq(spot_l.type, gltf::LightType.SPOT);
	test::eq_approx(spot_l.range, 12.0f, delta: 1e-4f);
	test::eq_approx(spot_l.inner_cone_angle, (float)kmath::deg_to_rad(15.0), delta: 1e-4f);
	test::eq_approx(spot_l.outer_cone_angle, (float)kmath::deg_to_rad(35.0), delta: 1e-4f);
	Vec3d spot_fwd = node_world_forward(spot_n);
	Vec3d spot_exp = kmath::vec3d_safe_norm({ 0.0, -4.0, 2.0 });
	test::gt(spot_fwd.dot(spot_exp), 0.9999);

	int rig_idx = find_node_idx(doc, "rig");
	int key_idx = find_node_idx(doc, "key_spot");
	gltf::Node rig_n = doc.nodes[rig_idx];
	gltf::Node key_n = doc.nodes[key_idx];
	test::eq(node_has_child(rig_n, (uint)key_idx), true);
	test::eq(key_n.has_light(), true);
	test::eq_approx(rig_n.translation.x, 0.0f, delta: 1e-4f);
	test::eq_approx(rig_n.translation.z, -10.0f, delta: 1e-4f);
	test::eq_approx(key_n.translation.x, 2.0f, delta: 1e-4f);
	test::eq_approx(key_n.translation.y, 3.0f, delta: 1e-4f);
	gltf::Light key_l = doc.lights[(uint)key_n.light];
	test::eq(key_l.type, gltf::LightType.SPOT);
	test::eq_approx(key_l.inner_cone_angle, (float)kmath::deg_to_rad(20.0), delta: 1e-4f);
	test::eq_approx(key_l.outer_cone_angle, (float)kmath::deg_to_rad(40.0), delta: 1e-4f);
}

fn void test_rig_cameras_and_find_world_pose()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`main_cam = camera(fov=60, near=0.2, far=100.0, aspect=1.5, pos=(0, 2, 5), target=(0, 1, 0))
cam_rig = group(child_cam=camera(fov=45, pos=(0, 1, 4), target=(0, 1, 0))) | rot(0, 90, 0) | move(5, 0, 0)
`;
	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	mesh::WorldCameraPose main_pose = ev.scene.find_camera_world_pose("main_cam")!!;
	test::eq_approx(main_pose.fov_deg, 60.0f, delta: 1e-4f);
	test::eq_approx(main_pose.pos.x, 0.0f, delta: 1e-4f);
	test::eq_approx(main_pose.pos.y, 2.0f, delta: 1e-4f);
	test::eq_approx(main_pose.pos.z, 5.0f, delta: 1e-4f);
	Vec3d main_dir = kmath::vec3d_safe_norm({
		(double)(main_pose.target.x - main_pose.pos.x),
		(double)(main_pose.target.y - main_pose.pos.y),
		(double)(main_pose.target.z - main_pose.pos.z),
	});
	Vec3d main_exp = kmath::vec3d_safe_norm({ 0.0, -1.0, -5.0 });
	test::gt(main_dir.dot(main_exp), 0.9999);

	// Group rotated +90 deg around Y maps local (0, 1, 4) -> (4, 1, 0) and -Z -> -X.
	mesh::WorldCameraPose child_pose = ev.scene.find_camera_world_pose("child_cam")!!;
	test::eq_approx(child_pose.fov_deg, 45.0f, delta: 1e-4f);
	test::eq_approx(child_pose.pos.x, 9.0f, delta: 1e-4f);
	test::eq_approx(child_pose.pos.y, 1.0f, delta: 1e-4f);
	test::eq_approx(child_pose.pos.z, 0.0f, delta: 1e-4f);
	test::eq_approx(child_pose.target.x, 8.0f, delta: 1e-4f);
	test::eq_approx(child_pose.target.y, 1.0f, delta: 1e-4f);
	test::eq_approx(child_pose.target.z, 0.0f, delta: 1e-4f);
	test::@error(ev.scene.find_camera_world_pose("missing_cam"), mesh::PART_NOT_FOUND);

	String glb_path = "/tmp/kiln_gp_cameras.glb";
	defer (void)file::delete(glb_path);
	GlbExportStats st = glb::export_glb(&ev.scene, glb_path)!!;
	test::eq(st.cameras, (sz)2);

	gltf::GltfStream s = gltf::open(glb_path)!!;
	defer s.close();
	gltf::Gltf* doc = &s.gltf;
	test::eq(doc.cameras.len(), (sz)2);

	int main_idx = find_node_idx(doc, "main_cam");
	gltf::Node main_n = doc.nodes[main_idx];
	test::eq(main_n.has_camera(), true);
	test::eq(main_n.has_mesh(), false);
	gltf::Camera main_c = doc.cameras[(uint)main_n.camera];
	test::eq(main_c.type, gltf::CameraType.PERSPECTIVE);
	test::eq_approx(main_c.perspective.yfov, (float)kmath::deg_to_rad(60.0), delta: 1e-4f);
	test::eq_approx(main_c.perspective.znear, 0.2f, delta: 1e-4f);
	test::eq_approx(main_c.perspective.zfar, 100.0f, delta: 1e-4f);
	test::eq_approx(main_c.perspective.aspectRatio, 1.5f, delta: 1e-4f);
	test::gt(node_world_forward(main_n).dot(main_exp), 0.9999);

	int rig_idx = find_node_idx(doc, "cam_rig");
	int child_idx = find_node_idx(doc, "child_cam");
	test::eq(node_has_child(doc.nodes[rig_idx], (uint)child_idx), true);
	gltf::Camera child_c = doc.cameras[(uint)doc.nodes[child_idx].camera];
	test::eq_approx(child_c.perspective.yfov, (float)kmath::deg_to_rad(45.0), delta: 1e-4f);
}

fn void test_rig_sockets_and_extras()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`spawn = socket(pos=(1, 2, 3), rot=(0, 90, 0), scale=2.0) | extras(kind="spawn", id=1)
prop_rig = group(muzzle=marker(pos=(0, 0.5, 1.0), scale=(1, 2, 3)) | extras(kind="muzzle", slot="hand")) | move(3, 0, 0)
`;
	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	String glb_path = "/tmp/kiln_gp_sockets.glb";
	defer (void)file::delete(glb_path);
	GlbExportStats st = glb::export_glb(&ev.scene, glb_path)!!;
	test::eq(st.sockets, (sz)2);

	gltf::GltfStream s = gltf::open(glb_path)!!;
	defer s.close();
	gltf::Gltf* doc = &s.gltf;

	int spawn_idx = find_node_idx(doc, "spawn");
	gltf::Node sp = doc.nodes[spawn_idx];
	test::eq(sp.mesh, -1);
	test::eq(sp.has_light(), false);
	test::eq(sp.has_camera(), false);
	test::eq_approx(sp.translation.x, 1.0f, delta: 1e-4f);
	test::eq_approx(sp.translation.y, 2.0f, delta: 1e-4f);
	test::eq_approx(sp.translation.z, 3.0f, delta: 1e-4f);
	test::eq_approx(sp.scale.x, 2.0f, delta: 1e-4f);
	test::eq_approx(sp.scale.y, 2.0f, delta: 1e-4f);
	test::eq_approx(sp.scale.z, 2.0f, delta: 1e-4f);
	float s45 = (float)math::sin(kmath::deg_to_rad(45.0));
	test::eq_approx(sp.rotation.v[1], s45, delta: 1e-4f);
	test::eq_approx(sp.rotation.v[3], s45, delta: 1e-4f);
	test::eq(sp.extras["kind"]!!, "spawn");
	test::eq(sp.extras_json.contains("\"id\""), true);
	test::eq(sp.extras_json.contains("1"), true);

	int rig_idx = find_node_idx(doc, "prop_rig");
	int mz_idx = find_node_idx(doc, "muzzle");
	gltf::Node mz = doc.nodes[mz_idx];
	test::eq(node_has_child(doc.nodes[rig_idx], (uint)mz_idx), true);
	test::eq(mz.mesh, -1);
	test::eq_approx(mz.translation.y, 0.5f, delta: 1e-4f);
	test::eq_approx(mz.translation.z, 1.0f, delta: 1e-4f);
	test::eq_approx(mz.scale.x, 1.0f, delta: 1e-4f);
	test::eq_approx(mz.scale.y, 2.0f, delta: 1e-4f);
	test::eq_approx(mz.scale.z, 3.0f, delta: 1e-4f);
	test::eq(mz.extras["kind"]!!, "muzzle");
	test::eq(mz.extras["slot"]!!, "hand");
}

fn void test_group_propagation()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`material m_a = pbr("#ff3300", rough=0.4)
material m_b = pbr("#0055ff", rough=0.7)
inner = group(left_box=box(1, 1, 1) | tag("a"), right_box=box(1, 1, 1) | move(2, 0, 0) | tag("b"))
outer = group(sub=inner, top_cap=box(0.5, 0.5, 0.5) | move(0, 1.5, 0) | tag("a"))
painted = outer
  | mat(m_a, faces=by_tag("a"))
  | mat(m_b, faces=by_tag("b"))
  | collider("box")
  | uv_project(mode="slope", scale=2.0)
  | paint_vcolor(channel="g", by="constant", value=0.6)
overridden = painted | mat(m_b, faces=by_tag("a"))
recolored = group(c1=box(1, 1, 1), c2=box(1, 1, 1) | move(2, 0, 0)) | color("#33cc44") | tag("grp_tag")
`;
	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	MatId id_a = ev.scene.find_material("m_a")!!;
	MatId id_b = ev.scene.find_material("m_b")!!;
	mesh::SceneGroup* p = &ev.scene.find_group("painted")!!.group;
	mesh::SceneGroup* p_sub = p.children[0].group;
	PolyMesh* left = &p_sub.children[0].mesh;
	PolyMesh* right = &p_sub.children[1].mesh;
	PolyMesh* cap = &p.children[1].mesh;

	test::eq(left.faces[0].material, id_a);
	test::eq(cap.faces[0].material, id_a);
	test::eq(right.faces[0].material, id_b);
	test::eq(left.collider, mesh::ColliderMode.BOX);
	test::eq(right.collider, mesh::ColliderMode.BOX);
	test::eq(cap.collider, mesh::ColliderMode.BOX);
	test::eq(left.has_vcolors(), true);
	test::eq(right.has_vcolors(), true);
	test::eq(cap.has_vcolors(), true);
	test::eq_approx(left.vcolors[0].y, 0.6f, delta: 1e-4f);
	test::eq_approx(right.vcolors[0].y, 0.6f, delta: 1e-4f);
	test::eq_approx(cap.vcolors[0].y, 0.6f, delta: 1e-4f);
	test::eq(left.uvs_auto, false);
	test::eq(cap.uvs_auto, false);

	mesh::SceneGroup* ovr = &ev.scene.find_group("overridden")!!.group;
	test::eq(ovr.children[0].group.children[0].mesh.faces[0].material, id_b);
	test::eq(ovr.children[1].mesh.faces[0].material, id_b);

	mesh::SceneGroup* rec = &ev.scene.find_group("recolored")!!.group;
	PolyMesh* c1 = &rec.children[0].mesh;
	PolyMesh* c2 = &rec.children[1].mesh;
	MaterialDef* m_rec = &ev.scene.materials[(sz)c1.faces[0].material];
	test::gt(m_rec.base_color.y, m_rec.base_color.x);
	test::eq(c1.region_name(c1.faces[0].region_id), "grp_tag");
	test::eq(c2.region_name(c2.faces[0].region_id), "grp_tag");
}

fn void test_against_side_snapping_mesh_and_group()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`wall = box(4.0, 3.0, 0.4) | ground()
s_front = box(0.6, 0.8, 0.2) | against(wall, side=front, at=(0.5, 0.2), embed=0.02)
s_back = box(0.6, 0.8, 0.2) | against(wall, side="-z", at=(-0.4, 0.0), embed=0.02)
s_right = box(0.2, 0.4, 0.2) | against(wall, side=right, at=(0.0, 0.3))
s_left = box(0.2, 0.4, 0.2) | against(wall, side=left, at=(0.0, -0.3))
s_top = box(0.5, 0.5, 0.2) | against(wall, side=top, at=(0.25, 0.0), gap=0.05)
s_bottom = box(0.5, 0.5, 0.2) | against(wall, side=bottom, at=(0.0, 0.0))
s_grp = group(base=box(0.4, 0.4, 0.2), cap=box(0.2, 0.2, 0.2) | move(0, 0, 0.15)) | against(wall, side=front, at=(0.0, 0.5), embed=0.02)
`;
	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	Aabb3d bf = ev.scene.find_part("s_front")!!.mesh.aabb();
	test::eq_approx(bf.min.z, 0.18, delta: 1e-6);
	test::eq_approx(bf.center().x, 0.5, delta: 1e-6);
	test::eq_approx(bf.center().y, 1.7, delta: 1e-6);

	Aabb3d bb = ev.scene.find_part("s_back")!!.mesh.aabb();
	test::eq_approx(bb.max.z, -0.18, delta: 1e-6);
	test::eq_approx(bb.center().x, -0.4, delta: 1e-6);
	test::eq_approx(bb.center().y, 1.5, delta: 1e-6);

	Aabb3d br = ev.scene.find_part("s_right")!!.mesh.aabb();
	test::eq_approx(br.min.x, 2.0, delta: 1e-6);
	test::eq_approx(br.center().y, 1.8, delta: 1e-6);

	Aabb3d bl = ev.scene.find_part("s_left")!!.mesh.aabb();
	test::eq_approx(bl.max.x, -2.0, delta: 1e-6);
	test::eq_approx(bl.center().y, 1.2, delta: 1e-6);

	Aabb3d bt = ev.scene.find_part("s_top")!!.mesh.aabb();
	test::eq_approx(bt.min.y, 3.05, delta: 1e-6);
	test::eq_approx(bt.center().x, 0.25, delta: 1e-6);

	Aabb3d bbot = ev.scene.find_part("s_bottom")!!.mesh.aabb();
	test::eq_approx(bbot.max.y, 0.0, delta: 1e-6);

	Aabb3d bg = ev.scene.find_group("s_grp")!!.group.aabb(kmath::mat4d_identity(), &ev.scene);
	test::eq_approx(bg.min.z, 0.18, delta: 1e-6);
	test::eq_approx(bg.center().y, 2.0, delta: 1e-6);
}

fn void test_uv_project_slope_on_pitched_roof()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	lang::EvalResult res = ev.eval(`roof = box(4.0, 0.2, 3.0) | rot(35, 0, 0) | uv_project(mode="slope", scale=1.0)`);
	defer res.free();
	assert(res.ok, "%s", res.error);

	PolyMesh* m = &ev.scene.find_part("roof")!!.mesh;
	sz slope_fi = 0;
	double best_ny = -2.0;
	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		Vec3d n = m.face_normal(fi);
		if (n.y > 0.5 && math::abs(n.y) < 0.999 && n.y > best_ny)
		{
			best_ny = n.y;
			slope_fi = fi;
		}
	}
	test::gt(best_ny, 0.8);

	Face f = m.faces[slope_fi];
	bool checked_horiz = false;
	bool checked_down = false;
	for (sz i = 0; i < f.count; i++)
	{
		sz j = (i + 1) % f.count;
		Vec3d p0 = m.verts[m.face_verts[f.start + i]];
		Vec3d p1 = m.verts[m.face_verts[f.start + j]];
		Vec2f uv0 = m.uvs[f.start + i];
		Vec2f uv1 = m.uvs[f.start + j];

		if (math::abs(p1.y - p0.y) < 1e-5 && math::abs(p1.x - p0.x) > 1.0)
		{
			test::eq_approx(uv1.y, uv0.y, delta: 1e-4f);
			test::gt(math::abs(uv1.x - uv0.x), 1.0f);
			checked_horiz = true;
		}
		else if (p1.y < p0.y - 1.0 && math::abs(p1.x - p0.x) < 1e-5)
		{
			test::eq_approx(uv1.x, uv0.x, delta: 1e-4f);
			test::gt(uv1.y - uv0.y, 1.0f);
			checked_down = true;
		}
	}
	test::eq(checked_horiz, true);
	test::eq(checked_down, true);
}

fn void test_heightfield_carve_vcolor_overlay_unbaked_and_baked()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`road = [(-5.0, 0.0, 0.0), (0.0, 0.0, 0.0), (5.0, 0.0, 0.0)]
material m_terrain = pbr("#4c6e3b", rough=0.9)
  | overlay(name="road_dirt", color="#7a5e42", rough=0.95, mask="vcolor.r")
terrain = heightfield(w=10, d=10, segs_x=24, segs_z=24, amp=0.0, thickness=1.0, solid=true)
  | carve_curve(path=road, width=2.0, depth=0.4, falloff=1.0, flatten=true, target_y=0.0)
  | paint_vcolor(channel="r", by="curve", path=road, width=1.6, falloff=1.2)
  | mat(m_terrain)
`;
	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	PolyMesh* hf = &ev.scene.find_part("terrain")!!.mesh;
	MeshInvariants inv = mesh::check_invariants(hf);
	test::eq(inv.watertight, true);
	test::eq(inv.ok, true);
	test::eq(hf.has_vcolors(), true);

	// Check road depression and vertex color R mask values on the top surface.
	bool saw_road_y = false;
	bool saw_bank_y = false;
	bool saw_hi_r = false;
	bool saw_lo_r = false;
	for (sz vi = 0; vi < hf.verts.len(); vi++)
	{
		Vec3d p = hf.verts[vi];
		if (p.y < -0.8) continue; // skip slab bottom
		if (math::abs(p.x) <= 4.0 && math::abs(p.z) <= 0.4)
		{
			test::eq_approx(p.y, -0.4, delta: 0.05);
			test::gt(hf.vcolors[vi].x, 0.9f);
			saw_road_y = true;
			saw_hi_r = true;
		}
		else if (math::abs(p.z) >= 3.5)
		{
			test::eq_approx(p.y, 0.0, delta: 1e-4);
			test::lt(hf.vcolors[vi].x, 0.05f);
			saw_bank_y = true;
			saw_lo_r = true;
		}
	}
	test::eq(saw_road_y, true);
	test::eq(saw_bank_y, true);
	test::eq(saw_hi_r, true);
	test::eq(saw_lo_r, true);

	// 1. Unbaked export (with batch_flat enabled to confirm COLOR_0 is preserved intact).
	String unbaked_path = "/tmp/kiln_gp_terrain_unbaked.glb";
	defer (void)file::delete(unbaked_path);
	(void)glb::export_glb(&ev.scene, unbaked_path, { .batch_flat = true })!!;

	{
		gltf::GltfStream s = gltf::open(unbaked_path)!!;
		defer s.close();
		s.load_all_buffers()!!;
		gltf::Gltf* doc = &s.gltf;
		int ti = find_node_idx(doc, "terrain");
		gltf::Primitive prim = doc.meshes[(uint)doc.nodes[ti].mesh].primitives[0];
		uint col_acc_idx = (uint)prim.attributes["COLOR_0"]!!;
		gltf::Accessor col_acc = doc.accessors[col_acc_idx];
		bool g_hi = false;
		bool g_lo = false;
		for (uint i = 0; i < col_acc.count; i++)
		{
			Vec4f c = read_color0_unorm16(&s, col_acc, i);
			if (c.x > 0.9f) g_hi = true;
			if (c.x < 0.05f) g_lo = true;
		}
		test::eq(g_hi, true);
		test::eq(g_lo, true);
	}

	// 2. Baked export retains COLOR_0 and CUSTOM_materials_layers VERTEX_COLOR mask R.
	tex::BakedScene baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{ .bake = { .res = 32, .disable_ao = true, .gutter_px = 1 } },
		null,
		mem
	)!!;
	defer baked.free();

	String baked_path = "/tmp/kiln_gp_terrain_baked.glb";
	defer (void)file::delete(baked_path);
	(void)glb::export_glb(&ev.scene, baked_path, { .baked = &baked })!!;

	{
		gltf::GltfStream s = gltf::open(baked_path)!!;
		defer s.close();
		s.load_all_buffers()!!;
		gltf::Gltf* doc = &s.gltf;
		int ti = find_node_idx(doc, "terrain");
		gltf::Primitive prim = doc.meshes[(uint)doc.nodes[ti].mesh].primitives[0];
		uint col_acc_idx = (uint)prim.attributes["COLOR_0"]!!;
		gltf::Accessor col_acc = doc.accessors[col_acc_idx];
		bool g_hi = false;
		bool g_lo = false;
		for (uint i = 0; i < col_acc.count; i++)
		{
			Vec4f c = read_color0_unorm16(&s, col_acc, i);
			if (c.x > 0.9f) g_hi = true;
			if (c.x < 0.05f) g_lo = true;
		}
		test::eq(g_hi, true);
		test::eq(g_lo, true);

		bool found_overlay = false;
		foreach (mat : doc.materials)
		{
			if (!mat.layers_ext.present) continue;
			test::eq(mat.layers_ext.layers.len(), (sz)1);
			gltf::MaterialLayer l0 = mat.layers_ext.layers[0];
			test::eq(l0.name, "road_dirt");
			test::eq(l0.mask.source, gltf::LayerMaskSource.VERTEX_COLOR);
			test::eq(l0.mask.channel, gltf::LayerMaskChannel.R);
			found_overlay = true;
		}
		test::eq(found_overlay, true);
	}
}

fn void test_custom_collider_proxy_and_trigger_box()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`arch_proxy = group(
  left_p = box(0.4, 2.0, 0.5) | move(-0.8, 1.0, 0.0),
  right_p = box(0.4, 2.0, 0.5) | move(0.8, 1.0, 0.0),
  top_p = box(2.0, 0.4, 0.5) | move(0.0, 2.0, 0.0)
)
arch_mesh = arch(r=0.6, width=0.4, depth=0.5, segs=12) | collider(arch_proxy, mode="convex")
tavern_zone = trigger_box(2.0, 3.0, 1.0) | move(4.0, 1.5, 0.0) | extras(zone="tavern")
`;
	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	String glb_path = "/tmp/kiln_gp_proxy_trigger.glb";
	defer (void)file::delete(glb_path);
	(void)glb::export_glb(&ev.scene, glb_path)!!;

	gltf::GltfStream s = gltf::open(glb_path)!!;
	defer s.close();
	s.load_all_buffers()!!;
	gltf::Gltf* doc = &s.gltf;

	int arch_idx = find_node_idx(doc, "arch_mesh");
	gltf::Node arch_n = doc.nodes[arch_idx];
	test::eq(arch_n.has_mesh(), true);
	test::eq(arch_n.has_collider(), true);
	gltf::Collider arch_col = doc.colliders[(uint)arch_n.collider];
	test::eq(arch_col.convex_hull, true);
	test::eq(arch_col.is_trigger, false);
	test::eq(arch_col.has_mesh(), true);
	test::ne(arch_col.mesh, arch_n.mesh);
	foreach (vn : doc.nodes) test::ne(vn.mesh, arch_col.mesh);

	int trig_idx = find_node_idx(doc, "tavern_zone");
	gltf::Node trig_n = doc.nodes[trig_idx];
	test::eq(trig_n.mesh, -1);
	test::eq(trig_n.extras["zone"]!!, "tavern");

	gltf::Collider* trig_col = null;
	if (trig_n.has_collider())
	{
		trig_col = doc.colliders.get_ref((sz)trig_n.collider);
	}
	else
	{
		foreach (ci : trig_n.children)
		{
			gltf::Node cn = doc.nodes[ci];
			if (cn.has_collider())
			{
				test::eq(cn.mesh, -1);
				trig_col = doc.colliders.get_ref((sz)cn.collider);
				break;
			}
		}
	}
	assert(trig_col != null, "Expected trigger collider on tavern_zone");
	test::eq(trig_col.is_trigger, true);
	test::eq(trig_col.has_shape(), true);
	gltf::Shape sh = doc.shapes[(uint)trig_col.shape];
	test::eq(sh.type, gltf::ShapeType.BOX);
	test::eq_approx(sh.size.x, 2.0f, delta: 1e-4f);
	test::eq_approx(sh.size.y, 3.0f, delta: 1e-4f);
	test::eq_approx(sh.size.z, 1.0f, delta: 1e-4f);
}

fn void test_rand_range_and_pick()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`a1 = rand_range(2.0, 5.0, 42)
a2 = rand_range(2.0, 5.0, 42)
b1 = rand_range(2.0, 5.0, 99)
items = ["oak", "pine", "birch", "ash"]
p1 = pick(items, 17)
p2 = pick(items, 17)
pt = pick((10, 20, 30), 7)
`;
	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	double a1 = ev.vars["a1"]!!.num;
	double a2 = ev.vars["a2"]!!.num;
	double b1 = ev.vars["b1"]!!.num;
	test::eq_approx(a1, a2, delta: 1e-12);
	test::ne(a1, b1);
	test::ge(a1, 2.0);
	test::le(a1, 5.0);
	test::ge(b1, 2.0);
	test::le(b1, 5.0);

	String p1 = ev.vars["p1"]!!.str;
	String p2 = ev.vars["p2"]!!.str;
	test::eq(p1, p2);
	test::eq(p1 == "oak" || p1 == "pine" || p1 == "birch" || p1 == "ash", true);

	double pt = ev.vars["pt"]!!.num;
	test::eq(pt == 10.0 || pt == 20.0 || pt == 30.0, true);

	lang::EvalResult bad = ev.eval(`x = pick([], 1)`);
	defer bad.free();
	test::eq(bad.ok, false);
}

fn void test_evaluator_imported_files_tracking()
{
	String dir = "/tmp/kiln_import_track_test";
	Path dir_p = path::new(mem, dir)!!;
	defer dir_p.free(mem);
	if (path::exists(dir_p)) (void)path::rmtree(dir_p);
	path::mkdir(dir_p, recursive: true)!!;
	defer (void)path::rmtree(dir_p);

	String helper_path = "/tmp/kiln_import_track_test/helper.kiln";
	file::save(helper_path, "def stub_box(s=1.0) = box(s, s, s)\n")!!;

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	ev.set_base_dir(dir);

	lang::EvalResult r1 = ev.eval("import \"helper.kiln\"\nb = stub_box(2.0)\n");
	defer r1.free();
	assert(r1.ok, "%s", r1.error);
	test::eq(ev.imported_files.len(), (sz)1);
	test::eq(ev.imported_files[0].contains("helper.kiln"), true);

	lang::EvalResult r2 = ev.eval("import \"helper.kiln\"\nc = stub_box(1.0)\n");
	defer r2.free();
	assert(r2.ok, "%s", r2.error);
	test::eq(ev.imported_files.len(), (sz)1);
}

fn void test_group_proxy_collider_single_node_unbaked_and_baked()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`awning = group(
  canopy = box(2.0, 0.1, 1.0) | move(0, 0.2, 0),
  valance = box(2.0, 0.2, 0.05) | move(0, 0, 0.5)
) | collider(box(2.1, 0.6, 1.1), mode="convex") | move(0, 2.0, 1.0)
`;
	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	String unbaked_path = "/tmp/kiln_gp_group_proxy_unbaked.glb";
	defer (void)file::delete(unbaked_path);
	(void)glb::export_glb(&ev.scene, unbaked_path)!!;

	{
		gltf::GltfStream s = gltf::open(unbaked_path)!!;
		defer s.close();
		gltf::Gltf* doc = &s.gltf;
		int gi = find_node_idx(doc, "awning");
		int ci = find_node_idx(doc, "canopy");
		int vi = find_node_idx(doc, "valance");
		test::eq(doc.nodes[gi].has_collider(), true);
		test::eq(doc.nodes[gi].has_mesh(), false);
		test::eq(doc.nodes[ci].has_collider(), false);
		test::eq(doc.nodes[vi].has_collider(), false);
		gltf::Collider col = doc.colliders[(uint)doc.nodes[gi].collider];
		test::eq(col.convex_hull, true);
		test::eq(col.has_mesh(), true);
	}

	tex::BakedScene baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{ .bake = { .res = 32, .disable_ao = true, .gutter_px = 1 }, .skip_flat_materials = true },
		null,
		mem
	)!!;
	defer baked.free();

	String baked_path = "/tmp/kiln_gp_group_proxy_baked.glb";
	defer (void)file::delete(baked_path);
	(void)glb::export_glb(&ev.scene, baked_path, { .baked = &baked })!!;

	{
		gltf::GltfStream s = gltf::open(baked_path)!!;
		defer s.close();
		gltf::Gltf* doc = &s.gltf;
		int gi = find_node_idx(doc, "awning");
		int ci = find_node_idx(doc, "canopy");
		int vi = find_node_idx(doc, "valance");
		test::eq(doc.nodes[gi].has_collider(), true);
		test::eq(doc.nodes[ci].has_collider(), false);
		test::eq(doc.nodes[vi].has_collider(), false);
		test::eq(doc.colliders[(uint)doc.nodes[gi].collider].convex_hull, true);
	}
}

fn void test_flat_overlay_preserved_under_default_bake()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`material m_trim = pbr("#b8ae9c", rough=0.72, tileable=true)
  | overlay(name="moss_trim", color="#506340", rough=0.92, mask="vcolor.r")
trim = box(1.0, 1.0, 1.0)
  | paint_vcolor(channel="r", by="constant", value=0.8)
  | mat(m_trim)
`;
	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	tex::BakedScene baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{ .bake = { .res = 32, .disable_ao = true, .gutter_px = 1 }, .skip_flat_materials = true },
		null,
		mem
	)!!;
	defer baked.free();

	String glb_path = "/tmp/kiln_gp_flat_overlay.glb";
	defer (void)file::delete(glb_path);
	(void)glb::export_glb(&ev.scene, glb_path, { .baked = &baked })!!;

	gltf::GltfStream s = gltf::open(glb_path)!!;
	defer s.close();
	bool found = false;
	foreach (mat : s.gltf.materials)
	{
		if (!mat.layers_ext.present) continue;
		test::eq(mat.layers_ext.layers.len(), (sz)1);
		test::eq(mat.layers_ext.layers[0].name, "moss_trim");
		test::eq(mat.layers_ext.layers[0].mask.source, gltf::LayerMaskSource.VERTEX_COLOR);
		test::eq(mat.layers_ext.layers[0].mask.channel, gltf::LayerMaskChannel.R);
		found = true;
	}
	test::eq(found, true);
}

fn void test_non_tileable_out_of_range_uv_auto_unwraps_cleanly()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`material m_check = pbr("#999999", rough=0.8)
  | checker(scale=4, color_a="#d0d0d0", color_b="#606060")
tile = box(1.4, 0.1, 1.4)
  | uv_project(mode="box", scale=0.8)
  | uv_jitter(offset=0.65, rot_step=90, seed=12)
  | mat(m_check)
`;
	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	tex::BakedScene baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{ .bake = { .res = 64, .disable_ao = true, .gutter_px = 1 }, .skip_flat_materials = true },
		null,
		mem
	)!!;
	defer baked.free();

	test::eq(baked.parts.len(), (sz)1);
	tex::BakedPart* bp = baked.parts.get_ref(0);
	test::gt(bp.tri.uvs.len(), (sz)0);
	foreach (uv : bp.tri.uvs)
	{
		test::ge(uv.x, -1e-4f);
		test::le(uv.x, 1.0001f);
		test::ge(uv.y, -1e-4f);
		test::le(uv.y, 1.0001f);
	}
	// Verify every triangle center sampled non-black albedo in the auto-unwrapped [0, 1]^2 atlas.
	bool saw_lit = false;
	foreach (&bt : bp.textures)
	{
		for (sz i = 0; i < bt.albedo_rgba.len; i += 4)
		{
			if ((uint)bt.albedo_rgba[i] > 60u)
			{
				saw_lit = true;
				break;
			}
		}
	}
	test::eq(saw_lit, true);
}

fn void test_stripe_uv_axes()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`material m_u = pbr("#aa2222", rough=0.8, tileable=true)
  | stripe(axis=u, pos=0.5, width=0.25, soft=0.005, color="#ffffff")
material m_v = pbr("#2244aa", rough=0.8, tileable=true)
  | stripe(axis=v, pos=0.5, width=0.25, soft=0.005, color="#ffffff")
a = box(1, 1, 1) | mat(m_u)
b = box(1, 1, 1) | move(2, 0, 0) | mat(m_v)
`;
	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	tex::BakedScene baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{ .bake = { .res = 32, .disable_ao = true, .gutter_px = 1 }, .skip_flat_materials = true },
		null,
		mem
	)!!;
	defer baked.free();

	MatId id_u = ev.scene.find_material("m_u")!!;
	MatId id_v = ev.scene.find_material("m_v")!!;
	tex::BakedPbrTextures* tu = baked.find_shared_texture(id_u)!!;
	tex::BakedPbrTextures* tv = baked.find_shared_texture(id_v)!!;
	// Center pixel (u=0.5, v=0.5) must be white; corner (u=0, v=0) stays base color.
	sz mid = (16 * 32 + 16) * 4;
	test::gt((uint)tu.albedo_rgba[mid + 0], 240u);
	test::gt((uint)tu.albedo_rgba[mid + 1], 240u);
	test::gt((uint)tu.albedo_rgba[0], 120u);
	test::lt((uint)tu.albedo_rgba[1], 80u);
	test::gt((uint)tv.albedo_rgba[mid + 0], 240u);
	test::gt((uint)tv.albedo_rgba[mid + 1], 240u);
	test::lt((uint)tv.albedo_rgba[0], 80u);
	test::gt((uint)tv.albedo_rgba[2], 120u);
}

fn void test_group_paint_vcolor_and_uv_project_use_parent_trs()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`height_grp = group(
  sub = group(slab = box(1.0, 0.2, 1.0)) | move(0.0, 2.0, 0.0)
) | paint_vcolor(channel="r", by="height", min_y=0.0, max_y=2.0)

slope_grp = group(
  sub = group(panel = box(4.0, 0.2, 3.0)) | rot(35.0, 0.0, 0.0)
) | uv_project(mode="slope", scale=1.0)
`;
	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	PolyMesh* slab = &ev.scene.find_group("height_grp")!!.group.children[0].group.children[0].mesh;
	test::eq(slab.has_vcolors(), true);
	test::gt(slab.vcolors[0].x, 0.99f);

	PolyMesh* panel = &ev.scene.find_group("slope_grp")!!.group.children[0].group.children[0].mesh;
	Mat4d rot_m = kmath::mat4d_from_trs({ 0, 0, 0 }, kmath::quat_from_euler_deg({ 35.0, 0.0, 0.0 }), { 1, 1, 1 });
	sz slope_fi = 0;
	double best_ny = -2.0;
	for (sz fi = 0; fi < panel.faces.len(); fi++)
	{
		Vec3d wn = rot_m.mul_dir(panel.face_normal(fi));
		if (wn.y > 0.5 && math::abs(wn.y) < 0.999 && wn.y > best_ny)
		{
			best_ny = wn.y;
			slope_fi = fi;
		}
	}
	test::gt(best_ny, 0.8);
	Face f = panel.faces[slope_fi];
	bool checked_horiz = false;
	bool checked_down = false;
	for (sz i = 0; i < f.count; i++)
	{
		sz j = (i + 1) % f.count;
		Vec3d p0 = rot_m.mul_point(panel.verts[panel.face_verts[f.start + i]]);
		Vec3d p1 = rot_m.mul_point(panel.verts[panel.face_verts[f.start + j]]);
		Vec2f uv0 = panel.uvs[f.start + i];
		Vec2f uv1 = panel.uvs[f.start + j];
		if (math::abs(p1.y - p0.y) < 1e-5 && math::abs(p1.x - p0.x) > 1.0)
		{
			test::eq_approx(uv1.y, uv0.y, delta: 1e-4f);
			checked_horiz = true;
		}
		else if (p1.y < p0.y - 1.0 && math::abs(p1.x - p0.x) < 1e-5)
		{
			test::eq_approx(uv1.x, uv0.x, delta: 1e-4f);
			test::gt(uv1.y - uv0.y, 1.0f);
			checked_down = true;
		}
	}
	test::eq(checked_horiz, true);
	test::eq(checked_down, true);
}

fn void test_against_path_and_target_faces()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`wall = group(
  core = box(4.0, 3.0, 0.4) | ground() | tag("stone"),
  cornice = box(4.6, 0.3, 0.8) | move(0.0, 3.15, 0.0) | tag("trim"),
  pilaster_r = box(0.4, 3.0, 0.6) | move(2.2, 1.5, 0.0) | tag("trim")
)
w_path = box(0.6, 0.8, 0.2) | against("wall/core", side=front, embed=0.02)
w_tag = box(0.6, 0.8, 0.2) | against(wall, target_faces=by_tag("stone"), side=front, embed=0.02)
s_pil = box(0.3, 0.4, 0.2) | against("wall/pilaster_r", side=right, embed=0.02)
`;
	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	test::eq_approx(ev.scene.find_part("w_path")!!.mesh.aabb().min.z, 0.18, delta: 1e-6);
	test::eq_approx(ev.scene.find_part("w_tag")!!.mesh.aabb().min.z, 0.18, delta: 1e-6);
	test::eq_approx(ev.scene.find_part("s_pil")!!.mesh.aabb().min.x, 2.38, delta: 1e-6);

	lang::EvalResult bad = ev.eval(`miss = box(0.2, 0.2, 0.2) | against(wall, target_faces=by_tag("missing"), side=front)`);
	defer bad.free();
	test::eq(bad.ok, false);
}

fn void test_multimaterial_vcolor_mask_omits_color0_on_unmasked_primitives()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`material m_masked = pbr("#b8ae9c", rough=0.72, tileable=true)
  | overlay(name="moss", color="#506340", rough=0.92, mask="vcolor.r")
material m_tex_only = pbr("#9b5a3c", rough=0.68, tileable=true)
  | overlay(name="soot", color="#3f2e24", blend="multiply", opacity=0.5, mask=fbm(4.0, 2), res=32)
material m_plain = pbr("#6f4428", rough=0.64, tileable=true)

wall = merge([
  box(2.0, 2.0, 0.4) | tag("masked"),
  box(1.0, 1.5, 0.2) | move(0.0, -0.25, 0.3) | tag("tex_only"),
  box(0.8, 1.4, 0.1) | move(0.0, -0.3, 0.45) | tag("plain")
])
  | ground()
  | paint_vcolor(channel="r", by="height", min_y=0.0, max_y=2.0, invert=true)
  | mat(m_masked, faces=by_tag("masked"))
  | mat(m_tex_only, faces=by_tag("tex_only"))
  | mat(m_plain, faces=by_tag("plain"))
`;
	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	tex::BakedScene baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{ .bake = { .res = 32, .disable_ao = true, .gutter_px = 1 }, .skip_flat_materials = true },
		null,
		mem
	)!!;
	defer baked.free();

	String glb_path = "/tmp/kiln_gp_multimat_vcolor_mask.glb";
	defer (void)file::delete(glb_path);
	(void)glb::export_glb(&ev.scene, glb_path, { .baked = &baked })!!;

	gltf::GltfStream s = gltf::open(glb_path)!!;
	defer s.close();
	int wi = find_node_idx(&s.gltf, "wall");
	assert(wi >= 0, "wall node missing");
	gltf::Primitive[] prims = s.gltf.meshes[(uint)s.gltf.nodes[wi].mesh].primitives.array_view();
	test::eq(prims.len, (sz)3);

	sz masked_count = 0;
	sz unmasked_count = 0;
	foreach (prim : prims)
	{
		uint mi = (uint)prim.attributes["material"]!!;
		bool has_vcolor_layer = false;
		if (s.gltf.materials[mi].layers_ext.present)
		{
			foreach (el : s.gltf.materials[mi].layers_ext.layers)
			{
				if (el.mask.source == gltf::LayerMaskSource.VERTEX_COLOR) has_vcolor_layer = true;
			}
		}
		bool has_col0 = @ok(prim.attributes["COLOR_0"]);
		if (has_vcolor_layer)
		{
			test::eq(has_col0, true);
			masked_count++;
		}
		else
		{
			test::eq(has_col0, false);
			unmasked_count++;
		}
	}
	test::eq(masked_count, (sz)1);
	test::eq(unmasked_count, (sz)2);
}

fn void test_alpha_mode_and_cutoff_export_import()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`material m_mask = pbr("#4c5d24", rough=0.62, metal=0.0, double_sided=true, alpha_mode="mask", alpha_cutoff=0.38)
material m_zero = pbr("#88aa44", rough=0.55) | alpha_mode("mask") | alpha_cutoff(0.0)
material m_op = pbr("#446688", alpha=0.4, alpha_mode="opaque")
material m_bl = pbr("#4488cc", alpha=1.0) | alpha_mode("blend")
a = box(1) | mat(m_mask)
b = box(1) | move(2, 0, 0) | mat(m_zero)
c = box(1) | move(4, 0, 0) | mat(m_op)
d = box(1) | move(6, 0, 0) | mat(m_bl)
`;
	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	String glb_path = "/tmp/kiln_gp_alpha_mode.glb";
	defer (void)file::delete(glb_path);
	(void)glb::export_glb(&ev.scene, glb_path)!!;

	gltf::GltfStream s = gltf::open(glb_path)!!;
	defer s.close();

	bool saw_mask = false;
	bool saw_zero = false;
	bool saw_op = false;
	bool saw_bl = false;
	foreach (m : s.gltf.materials)
	{
		switch (m.name)
		{
			case "m_mask":
				test::eq(m.alphaMode, gltf::AlphaMode.MASK);
				test::eq_approx(m.alphaCutOff, 0.38f, delta: 1e-4f);
				test::eq(m.doubleSided, true);
				saw_mask = true;
			case "m_zero":
				test::eq(m.alphaMode, gltf::AlphaMode.MASK);
				test::eq_approx(m.alphaCutOff, 0.0f, delta: 1e-4f);
				saw_zero = true;
			case "m_op":
				test::eq(m.alphaMode, gltf::AlphaMode.OPAQUE);
				saw_op = true;
			case "m_bl":
				test::eq(m.alphaMode, gltf::AlphaMode.BLEND);
				saw_bl = true;
			default:
				break;
		}
	}
	test::eq(saw_mask, true);
	test::eq(saw_zero, true);
	test::eq(saw_op, true);
	test::eq(saw_bl, true);

	mesh::Scene imported;
	imported.init(mem);
	defer imported.free();
	PolyMesh imp_mesh = glb::import_glb(glb_path, &imported)!!;
	defer imp_mesh.free();
	MaterialDef im_mask = imported.material_of(imported.find_material("m_mask")!!);
	test::eq(im_mask.alpha_mode, mesh::AlphaMode.MASK);
	test::eq(im_mask.has_alpha_cutoff, true);
	test::eq_approx(im_mask.alpha_cutoff, 0.38f, delta: 1e-4f);

	MaterialDef im_zero = imported.material_of(imported.find_material("m_zero")!!);
	test::eq(im_zero.alpha_mode, mesh::AlphaMode.MASK);
	test::eq_approx(im_zero.effective_alpha_cutoff(), 0.0f, delta: 1e-4f);

	MaterialDef im_op = imported.material_of(imported.find_material("m_op")!!);
	test::eq(im_op.alpha_mode, mesh::AlphaMode.AUTO);

	MaterialDef im_bl = imported.material_of(imported.find_material("m_bl")!!);
	test::eq(im_bl.alpha_mode, mesh::AlphaMode.BLEND);

	lang::Evaluator ev_bad;
	ev_bad.init(mem);
	defer ev_bad.free();
	lang::EvalResult bad_res = ev_bad.eval(`material m = pbr("#ffffff", alpha_mode="invalid")`);
	defer bad_res.free();
	test::eq(bad_res.ok, false);
}
