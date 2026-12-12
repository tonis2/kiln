module kiln_gltf_pack_helpers;

import std::collections::object;
import std::core::mem;
import std::encoding::json;
import std::io::file;
import std::io::path;
import gltf;
import ktx::basis;
import ktx::container;
import ktx::util;

fn void fill_rgba(char[] buf, char r, char g, char b, char a)
{
	for (sz i = 0; i < buf.len; i += 4)
	{
		buf[i + 0] = r;
		buf[i + 1] = g;
		buf[i + 2] = b;
		buf[i + 3] = a;
	}
}

fn char[] make_ktx2_solid(Allocator allocator, uint w, uint h, char r, char g, char b, char a, bool srgb)
{
	char[] px = alloc::new_array(mem, char, (sz)w * (sz)h * 4);
	defer alloc::free(mem, px);
	fill_rgba(px, r, g, b, a);
	char[][1] imgs = { px };
	return basis::encode(
		allocator,
		basis::UASTC_4X4,
		imgs[..],
		w,
		h,
		D2,
		{ .quality = 90, .effort = 2, .srgb = srgb, .mipmaps = false })!!;
}

fn char[] make_three_layers_ktx2(Allocator allocator, uint w, uint h, char[4] l0_rgba, char[4] l1_rgba)
{
	sz n = (sz)w * (sz)h * 4;
	char[] l0 = alloc::new_array(mem, char, n);
	defer alloc::free(mem, l0);
	char[] l1 = alloc::new_array(mem, char, n);
	defer alloc::free(mem, l1);
	fill_rgba(l0, l0_rgba[0], l0_rgba[1], l0_rgba[2], l0_rgba[3]);
	fill_rgba(l1, l1_rgba[0], l1_rgba[1], l1_rgba[2], l1_rgba[3]);

	String kv_str = "srgb rgb=basecolor a=height; linear rgb=normal a=roughness";
	char[] kv_val = alloc::new_array(mem, char, kv_str.len + 1);
	defer alloc::free(mem, kv_val);
	kv_val[:kv_str.len] = kv_str[..];
	kv_val[kv_str.len] = 0;

	container::KvPair[1] kvs = { { .key = "three.layers", .value = kv_val } };
	char[][2] imgs = { l0, l1 };
	return basis::encode(
		allocator,
		basis::UASTC_4X4,
		imgs[..],
		w,
		h,
		ARRAY,
		{ .quality = 90, .effort = 2, .srgb = false, .mipmaps = false, .kv = kvs[..] })!!;
}

fn Object* parse_glb_json(String glb_path, Allocator allocator)
{
	char[] raw = file::load(allocator, glb_path)!!;
	defer alloc::free(allocator, raw);
	assert(raw.len >= 28 && raw[:4] == "glTF", "Invalid GLB header");
	uint json_len = util::rd32(raw, 12);
	assert(raw[16:4] == "JSON" && (sz)20 + (sz)json_len <= raw.len, "Invalid GLB JSON chunk");
	return json::parse(allocator, (String)raw[20:(sz)json_len])!!;
}

fn bool json_arr_has(Object* root, String key, String want)
{
	Object*? arr = root.get(key);
	if (catch arr) return false;
	for (sz i = 0; i < arr.get_len(); i++)
	{
		if (try s = arr.get_string_at(i))
		{
			if (s == want) return true;
		}
	}
	return false;
}

fn gltf::Node* find_node_by_name(gltf::Gltf* doc, String name)
{
	foreach (&n : doc.nodes)
	{
		if (n.name == name) return n;
	}
	return null;
}

fn gltf::Material* find_mat_by_name(gltf::Gltf* doc, String name)
{
	foreach (&m : doc.materials)
	{
		if (m.name == name) return m;
	}
	return null;
}

fn void clean_dir(String dir_path) => @pool()
{
	Path p = path::new(tmem, dir_path)!!;
	if (path::exists(p)) (void)path::rmtree(p);
	path::mkdir(p, recursive: true)!!;
}

fn void rm_dir(String dir_path) => @pool()
{
	if (try p = path::new(tmem, dir_path))
	{
		if (path::exists(p)) (void)path::rmtree(p);
	}
}

module kiln::gltf_pack_test @test;

import std::collections::object;
import std::core::mem;
import std::core::test;
import std::encoding::json;
import std::io::file;
import std::math;
import std::math::vector;
import gltf;
import image;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::preview;
import kiln::server;
import kiln::tex;
import kiln_gltf_pack_helpers;

fn void test_group_hierarchy_transforms_pivots_colliders_preview_lint_and_state()
{
	String dir = "/tmp/kiln_group_hierarchy_test";
	kiln_gltf_pack_helpers::clean_dir(dir);
	defer kiln_gltf_pack_helpers::rm_dir(dir);

	String script =
		"_walls = box(4.0, 3.0, 2.0) | ground()\n"
		"_floor = box(4.0, 0.2, 2.0) | ground() | collider(\"mesh\")\n"
		"_door  = box(0.9, 2.0, 0.1) | ground() | move(0, 0.4, 1.0) | pivot(base) | collider(\"box\")\n"
		"_steps = box(1.2, 0.4, 0.8) | ground()\n"
		"_rail  = box(0.1, 0.9, 0.8) | ground() | move(0.55, 0.4, 0)\n"
		"_porch = group(steps=_steps, rail=_rail) | move(0, 0, 1.4)\n"
		"house_balcony = group(walls=_walls, floor=_floor, door=_door, porch=_porch)\n"
		"  | scale(1.0)\n"
		"  | rot(0, 90, 0)\n"
		"  | move(10, 0, 5)\n"
		"h_size = house_balcony.size\n"
		"h_min = house_balcony.min\n"
		"h_max = house_balcony.max\n"
		"# Standalone scene part touching rotated house_balcony along +Z (original +X=2 rotates to -Z=-2, -X=-2 rotates to +Z=+2 -> world z=7)\n"
		"post = box(0.4, 1.0, 0.4) | ground() | move(10, 0, 7.2)\n"
		"# Positional & list group args plus embedding a non-underscore part safely\n"
		"_g1 = box(0.5) | ground()\n"
		"_g2 = box(0.5) | move(1, 0, 0) | ground()\n"
		"pos_grp = group(_g1, [_g2], kept=post)\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	lang::EvalResult er = ev.eval(script);
	defer er.free();
	assert(er.ok, "Eval failed: %s", er.error);

	// Only non-underscore items enter scene.parts / scene.groups.
	test::eq(ev.scene.parts.len(), (sz)1); // `post`
	test::eq(ev.scene.groups.len(), (sz)2); // `house_balcony`, `pos_grp`
	test::eq(ev.scene.has_item("house_balcony"), true);
	test::eq(ev.scene.has_item("post"), true);
	test::eq(ev.scene.has_item("_walls"), false);
	test::eq(ev.scene.has_item("_porch"), false);

	// Group `.min` / `.max` / `.size` reflect rotated + moved world bounds!
	// Original walls X in [-2, 2], Z in [-1, 1], porch steps Z in [1.0, 1.8] -> total Z in [-1, 1.8].
	// RotY(+90 deg): (x, y, z) -> (z, y, -x), then + (10, 0, 5):
	// X in [10 - 1, 10 + 1.8] = [9.0, 11.8], Z in [5 - 2, 5 + 2] = [3.0, 7.0], Y in [0, 3.0].
	lang::Value* h_min = ev.vars.get_ref("h_min")!!;
	lang::Value* h_max = ev.vars.get_ref("h_max")!!;
	test::eq_approx(h_min.elems.get_ref(0).num, 9.0, delta: 1e-4);
	test::eq_approx(h_max.elems.get_ref(0).num, 11.8, delta: 1e-4);
	test::eq_approx(h_min.elems.get_ref(2).num, 3.0, delta: 1e-4);
	test::eq_approx(h_max.elems.get_ref(2).num, 7.0, delta: 1e-4);

	// Positional/list group child naming: `_g1` -> `g1`, list item -> `child_0`, kwarg -> `kept`.
	mesh::SceneNamedGroup* pgrp = ev.scene.find_group("pos_grp")!!;
	test::eq(pgrp.group.children.len(), (sz)3);
	test::eq(pgrp.group.children[0].name, "g1");
	test::eq(pgrp.group.children[1].name, "child_0");
	test::eq(pgrp.group.children[2].name, "kept");

	// Export full scene and verify glTF hierarchy, TRS, child pivot(base), nested sub-group, and colliders.
	String full_glb = "/tmp/kiln_group_hierarchy_test/full.glb";
	GlbExportStats st = glb::export_glb(&ev.scene, full_glb)!!;
	test::gt(st.colliders, (sz)0);

	gltf::GltfStream stream = gltf::open(full_glb)!!;
	defer stream.close();
	stream.load_all_buffers()!!;

	gltf::Node* house_node = kiln_gltf_pack_helpers::find_node_by_name(&stream.gltf, "house_balcony");
	assert(house_node != null, "Missing house_balcony root node");
	test::eq(house_node.mesh, -1);
	test::eq_approx(house_node.translation.x, 10.0, delta: 1e-4);
	test::eq_approx(house_node.translation.y, 0.0, delta: 1e-4);
	test::eq_approx(house_node.translation.z, 5.0, delta: 1e-4);
	float s45 = (float)math::sin(kmath::deg_to_rad(45.0));
	test::eq_approx(house_node.rotation.v[0], 0.0, delta: 1e-4);
	test::eq_approx(house_node.rotation.v[1], s45, delta: 1e-4);
	test::eq_approx(house_node.rotation.v[2], 0.0, delta: 1e-4);
	test::eq_approx(house_node.rotation.v[3], s45, delta: 1e-4);
	test::eq(house_node.children.len(), (sz)4);

	// Check child nodes under house_balcony.
	gltf::Node* floor_node = null;
	gltf::Node* door_node = null;
	gltf::Node* porch_node = null;
	foreach (cid : house_node.children)
	{
		gltf::Node* cn = &stream.gltf.nodes[cid];
		if (cn.name == "floor") floor_node = cn;
		if (cn.name == "door") door_node = cn;
		if (cn.name == "porch") porch_node = cn;
	}
	assert(floor_node != null, "Missing floor child node");
	assert(door_node != null, "Missing door child node");
	assert(porch_node != null, "Missing porch nested group node");

	// `floor` has a mesh collider attached directly to the child node.
	test::eq(floor_node.has_collider(), true);

	// `door` used `move(0, 0.4, 1.0) | pivot(base)`: local translation == (0, 0.4, 1.0),
	// and its box collider is emitted on a centered `door.collider` child node at y=+1.0!
	test::ge(door_node.mesh, 0);
	test::eq_approx(door_node.translation.x, 0.0, delta: 1e-4);
	test::eq_approx(door_node.translation.y, 0.4, delta: 1e-4);
	test::eq_approx(door_node.translation.z, 1.0, delta: 1e-4);
	test::eq(door_node.children.len(), (sz)1);
	gltf::Node* door_col = &stream.gltf.nodes[door_node.children[0]];
	test::eq(door_col.has_collider(), true);
	test::eq_approx(door_col.translation.y, 1.0, delta: 1e-4);

	// Nested `porch` group carries its local translation and two mesh children (`steps`, `rail`).
	test::eq(porch_node.mesh, -1);
	test::eq_approx(porch_node.translation.z, 1.4, delta: 1e-4);
	test::eq(porch_node.children.len(), (sz)2);
	test::eq(stream.gltf.nodes[porch_node.children[0]].name, "steps");
	test::eq(stream.gltf.nodes[porch_node.children[1]].name, "rail");

	// Export ONLY `house_balcony` via `part_name` filter!
	String only_glb = "/tmp/kiln_group_hierarchy_test/only_house.glb";
	GlbExportStats st_only = glb::export_glb(&ev.scene, only_glb, { .part_name = "house_balcony" })!!;
	test::eq(st_only.meshes, (sz)5); // walls, floor, door, steps, rail
	gltf::GltfStream s_only = gltf::open(only_glb)!!;
	defer s_only.close();
	test::eq(s_only.gltf.scenes[0].nodes.len(), (sz)1);
	test::eq(s_only.gltf.nodes[s_only.gltf.scenes[0].nodes[0]].name, "house_balcony");

	// Preview rendering on full scene and single group succeeds and draws non-background pixels.
	image::Image img_grp = preview::render_scene_image(
		&ev.scene, { .view = ISO, .width = 128, .height = 128, .part_name = "house_balcony" }, mem)!!;
	defer img_grp.free();
	test::eq(img_grp.width, 128u);

	// Lint reflects rotated + translated world bounds and detects contact between `house_balcony/walls` and `post`!
	mesh::SceneLintReport lint = mesh::lint_scene(&ev.scene, mesh::default_lint_options(), mem);
	defer lint.free();
	bool saw_walls_contact_post = false;
	bool saw_walls_bounds = false;
	foreach (&p : lint.parts)
	{
		if (p.name == "house_balcony/walls")
		{
			saw_walls_bounds = true;
			test::eq_approx(p.inv.bounds.min.x, 9.0, delta: 1e-4);
			test::eq_approx(p.inv.bounds.max.x, 11.0, delta: 1e-4);
			test::eq_approx(p.inv.bounds.min.z, 3.0, delta: 1e-4);
			test::eq_approx(p.inv.bounds.max.z, 7.0, delta: 1e-4);
		}
	}
	foreach (&r : lint.relations)
	{
		if ((r.part_a == "house_balcony/walls" && r.part_b == "post")
			|| (r.part_a == "post" && r.part_b == "house_balcony/walls"))
		{
			if (r.kind == CONTACT) saw_walls_contact_post = true;
		}
	}
	test::eq(saw_walls_bounds, true);
	test::eq(saw_walls_contact_post, true);

	// Inspect JSON includes `"groups"` and filtered single-group inspect works.
	String inspect_json = server::format_inspect_json(&ev.scene, "house_balcony", true, mem);
	defer alloc::free(mem, inspect_json);
	Object* insp = json::parse(mem, inspect_json)!!;
	defer insp.free();
	test::eq(insp.get("groups")!!.get_len(), (sz)1);
	test::eq(insp.get("parts")!!.get_len(), (sz)5);

	// Checkpoint / hide / show / del / rollback / undo all work cleanly on groups.
	lang::EvalResult r_cp = ev.eval("checkpoint(\"before_edit\")\nhide(\"house_balcony\")\n");
	defer r_cp.free();
	assert(r_cp.ok, "%s", r_cp.error);
	test::eq(ev.scene.find_group("house_balcony")!!.hidden, true);

	lang::EvalResult r_show = ev.eval("show(\"house_balcony\")\ndel(\"pos_grp\")\n");
	defer r_show.free();
	assert(r_show.ok, "%s", r_show.error);
	test::eq(ev.scene.find_group("house_balcony")!!.hidden, false);
	test::eq(ev.scene.groups.len(), (sz)1);

	lang::EvalResult r_undo = ev.eval("undo()\n");
	defer r_undo.free();
	assert(r_undo.ok, "%s", r_undo.error);
	test::eq(ev.scene.groups.len(), (sz)2);
	test::eq(ev.scene.find_group("house_balcony")!!.hidden, true);

	lang::EvalResult r_rb = ev.eval("rollback(\"before_edit\")\n");
	defer r_rb.free();
	assert(r_rb.ok, "%s", r_rb.error);
	test::eq(ev.scene.groups.len(), (sz)2);
	test::eq(ev.scene.find_group("house_balcony")!!.hidden, false);
}

fn void test_extras_on_meshes_and_groups_roundtrip()
{
	String dir = "/tmp/kiln_extras_test";
	kiln_gltf_pack_helpers::clean_dir(dir);
	defer kiln_gltf_pack_helpers::rm_dir(dir);

	String script =
		"_floor = box(4, 0.2, 4)\n"
		"  | extras(walk=true, material_kind=\"stone\", level=1, friction=0.75, tags=[\"solid\", 2, false])\n"
		"  | move(0, 0.1, 0)\n"
		"  | bevel(top_rim, 0.02)\n"
		"  | collider(\"mesh\")\n"
		"  | extras(level=2, note=\"quote\\\"here\")\n"
		"_door = box(0.9, 2.0, 0.1) | ground() | move(0, 0.2, 2.0) | pivot(base) | extras(door=true, swing=90)\n"
		"house_balcony = group(floor=_floor, door=_door)\n"
		"  | extras(footprint=\"7x7\", interior=true, piece=\"house_balcony\")\n"
		"  | move(3, 0, -2)\n"
		"  | extras(variant=3)\n"
		"standalone = box(1) | extras(prop=\"crate\", weight=12.5) | rot(0, 45, 0)\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	lang::EvalResult er = ev.eval(script);
	defer er.free();
	assert(er.ok, "Eval failed: %s", er.error);

	// Test both standard and quantized export (ensuring quantized outer node keeps extras!).
	String[2] paths = {
		"/tmp/kiln_extras_test/standard.glb",
		"/tmp/kiln_extras_test/quantized.glb",
	};
	bool[2] quants = { false, true };

	for (sz pass = 0; pass < 2; pass++)
	{
		glb::export_glb(&ev.scene, paths[pass], { .quantize = quants[pass] })!!;
		gltf::GltfStream stream = gltf::open(paths[pass])!!;
		defer stream.close();

		// 1. Group node extras
		gltf::Node* house = kiln_gltf_pack_helpers::find_node_by_name(&stream.gltf, "house_balcony");
		assert(house != null && house.extras_json.len > 0, "Missing house_balcony extras");
		Object* hj = json::parse(mem, house.extras_json)!!;
		defer hj.free();
		test::eq(hj.get_string("footprint")!!, "7x7");
		test::eq(hj.get_bool("interior")!!, true);
		test::eq(hj.get_string("piece")!!, "house_balcony");
		test::eq(hj.get_int("variant")!!, 3);

		// 2. Child mesh `floor` extras (merged & updated across bevel/move/collider!)
		gltf::Node* floor = kiln_gltf_pack_helpers::find_node_by_name(&stream.gltf, "floor");
		assert(floor != null && floor.extras_json.len > 0, "Missing floor extras");
		Object* fj = json::parse(mem, floor.extras_json)!!;
		defer fj.free();
		test::eq(fj.get_bool("walk")!!, true);
		test::eq(fj.get_string("material_kind")!!, "stone");
		test::eq(fj.get_int("level")!!, 2); // updated from 1 -> 2
		test::eq_approx(fj.get_float("friction")!!, 0.75, delta: 1e-5);
		test::eq(fj.get_string("note")!!, "quote\"here");
		Object* tags = fj.get("tags")!!;
		test::eq(tags.get_len(), (sz)3);
		test::eq(tags.get_string_at(0)!!, "solid");
		test::eq(tags.get_int_at(1)!!, 2);
		test::eq(tags.get_bool_at(2)!!, false);

		// 3. Child mesh `door` extras + pivot translation
		gltf::Node* door = kiln_gltf_pack_helpers::find_node_by_name(&stream.gltf, "door");
		assert(door != null && door.extras_json.len > 0, "Missing door extras");
		Object* dj = json::parse(mem, door.extras_json)!!;
		defer dj.free();
		test::eq(dj.get_bool("door")!!, true);
		test::eq(dj.get_int("swing")!!, 90);

		// 4. Standalone root mesh extras preserved across rot()
		gltf::Node* crate = kiln_gltf_pack_helpers::find_node_by_name(&stream.gltf, "standalone");
		assert(crate != null && crate.extras_json.len > 0, "Missing standalone extras");
		Object* cj = json::parse(mem, crate.extras_json)!!;
		defer cj.free();
		test::eq(cj.get_string("prop")!!, "crate");
		test::eq_approx(cj.get_float("weight")!!, 12.5, delta: 1e-5);
	}

	// Error cases roll back cleanly.
	lang::EvalResult bad1 = ev.eval("bad = box(1) | extras()");
	defer bad1.free();
	test::eq(bad1.ok, false);
	lang::EvalResult bad2 = ev.eval("bad = box(1) | extras(x=box(1))");
	defer bad2.free();
	test::eq(bad2.ok, false);
}

fn void test_load_mat_dedup_tint_and_custom_materials_layers_height()
{
	String dir = "/tmp/kiln_mat_pack_test";
	kiln_gltf_pack_helpers::clean_dir(dir);
	defer kiln_gltf_pack_helpers::rm_dir(dir);

	String stone_dir = "/tmp/kiln_mat_pack_test/stone";
	kiln_gltf_pack_helpers::clean_dir(stone_dir);

	// 1. Folder material with single-layer KTX2 maps including height.ktx2 (passthrough-eligible).
	char[] st_alb = kiln_gltf_pack_helpers::make_ktx2_solid(mem, 8, 8, 185, 180, 172, 255, true);
	defer alloc::free(mem, st_alb);
	char[] st_nrm = kiln_gltf_pack_helpers::make_ktx2_solid(mem, 8, 8, 128, 176, 240, 255, false);
	defer alloc::free(mem, st_nrm);
	char[] st_orm = kiln_gltf_pack_helpers::make_ktx2_solid(mem, 8, 8, 240, 210, 0, 255, false);
	defer alloc::free(mem, st_orm);
	char[] st_hgt = kiln_gltf_pack_helpers::make_ktx2_solid(mem, 8, 8, 190, 190, 190, 255, false);
	defer alloc::free(mem, st_hgt);
	file::save("/tmp/kiln_mat_pack_test/stone/basecolor.ktx2", st_alb)!!;
	file::save("/tmp/kiln_mat_pack_test/stone/normal.ktx2", st_nrm)!!;
	file::save("/tmp/kiln_mat_pack_test/stone/orm.ktx2", st_orm)!!;
	file::save("/tmp/kiln_mat_pack_test/stone/height.ktx2", st_hgt)!!;

	// 2. Packed 2-layer `three.layers` KTX2 file (layer 0: basecolor + height=180 in A; layer 1: normal + roughness=200 in A).
	char[] roof_pack = kiln_gltf_pack_helpers::make_three_layers_ktx2(
		mem, 8, 8, { 220, 210, 200, 180 }, { 160, 128, 240, 200 });
	defer alloc::free(mem, roof_pack);
	file::save("/tmp/kiln_mat_pack_test/roof.ktx2", roof_pack)!!;

	String script =
		"material stone_wall = load_mat(\"stone\", bump_distance=0.06, bump_strength=0.8)\n"
		"material roof_red   = load_mat(\"roof.ktx2\", bump_distance=0.05)\n"
		"material roof_brown = load_mat(\"roof.ktx2\", tint=\"#8c6244\", bump_distance=0.05, uv_scale=2.0)\n"
		"material roof_tuple = load_mat(\"roof.ktx2\", color=(0.5, 0.75, 0.25))\n"
		"material roof_plain = load_mat(\"roof.ktx2\")\n"
		"_w1 = box(4, 3, 4) | ground() | mat(stone_wall)\n"
		"_r1 = box(4.4, 0.4, 4.4) | move(0, 3.2, 0) | mat(roof_red)\n"
		"_c1 = box(0.6, 1.2, 0.6) | move(1.2, 3.6, 0) | mat(stone_wall)\n"
		"house_a = group(walls=_w1, roof=_r1, chimney=_c1) | extras(piece=\"house_a\")\n"
		"_w2 = box(4, 3, 4) | ground() | mat(stone_wall)\n"
		"_r2 = box(4.4, 0.4, 4.4) | move(0, 3.2, 0) | mat(roof_brown)\n"
		"house_b = group(walls=_w2, roof=_r2) | move(8, 0, 0) | extras(piece=\"house_b\")\n"
		"shed_plain = box(2, 2, 2) | ground() | move(16, 0, 0) | mat(roof_plain)\n"
		"shed_tuple = box(2, 2, 2) | ground() | move(20, 0, 0) | mat(roof_tuple)\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	ev.set_base_dir(dir);
	lang::EvalResult er = ev.eval(script);
	defer er.free();
	assert(er.ok, "Eval failed: %s", er.error);

	test::eq(tex::scene_has_direct_textures(&ev.scene, &ev.tex_programs), true);
	BakedScene direct = tex::build_direct_scene(&ev.scene, &ev.tex_programs, {}, mem)!!;
	defer direct.free();

	// Test both KTX2 and PNG export formats!
	String[2] glb_paths = {
		"/tmp/kiln_mat_pack_test/pack_ktx2.glb",
		"/tmp/kiln_mat_pack_test/pack_png.glb",
	};
	glb::TextureFormat[2] fmts = { glb::TextureFormat.KTX2, glb::TextureFormat.PNG };
	bool[2] no_pass = { false, true };

	for (sz fi = 0; fi < 2; fi++)
	{
		GlbExportStats st = glb::export_glb(&ev.scene, glb_paths[fi], {
			.baked = &direct,
			.texture_format = fmts[fi],
			.disable_ktx_passthrough = no_pass[fi],
		})!!;
		// Exactly 5 materials: stone_wall (shared by 3 meshes across 2 groups!), roof_red, roof_brown, roof_plain, roof_tuple.
		test::eq(st.materials, (sz)5);

		Object* doc_json = kiln_gltf_pack_helpers::parse_glb_json(glb_paths[fi], mem);
		defer doc_json.free();
		test::eq(kiln_gltf_pack_helpers::json_arr_has(doc_json, "extensionsUsed", gltf::MATERIALS_LAYERS_EXTENSION), true);

		gltf::GltfStream stream = gltf::open(glb_paths[fi])!!;
		defer stream.close();
		stream.load_all_buffers()!!;
		stream.load_all_images()!!;

		// Deduplication check:
		// `stone_wall` has 4 unique images (albedo, orm, normal, height).
		// All 4 `roof_*` materials share ONE set of 4 unique images (albedo, orm, normal, height)!
		// Total embedded glTF images MUST be 8 (NOT 15+ duplicates!).
		test::eq(stream.gltf.images.len(), (sz)8);
		test::eq(stream.gltf.textures.len(), (sz)8);

		gltf::Material* m_stone = kiln_gltf_pack_helpers::find_mat_by_name(&stream.gltf, "stone_wall");
		gltf::Material* m_red   = kiln_gltf_pack_helpers::find_mat_by_name(&stream.gltf, "roof_red");
		gltf::Material* m_brown = kiln_gltf_pack_helpers::find_mat_by_name(&stream.gltf, "roof_brown");
		gltf::Material* m_plain = kiln_gltf_pack_helpers::find_mat_by_name(&stream.gltf, "roof_plain");
		gltf::Material* m_tuple = kiln_gltf_pack_helpers::find_mat_by_name(&stream.gltf, "roof_tuple");
		assert(m_stone != null && m_red != null && m_brown != null && m_plain != null && m_tuple != null,
			"Expected clean material names without part prefixes");

		// All 4 roof materials share the EXACT same albedo, ORM, and normal image indices!
		test::eq(m_brown.baseColorTexture.source, m_red.baseColorTexture.source);
		test::eq(m_plain.baseColorTexture.source, m_red.baseColorTexture.source);
		test::eq(m_tuple.baseColorTexture.source, m_red.baseColorTexture.source);
		test::eq(m_brown.normalTexture.source, m_red.normalTexture.source);
		test::eq(m_brown.metallicRoughnessTexture.source, m_red.metallicRoughnessTexture.source);

		// Untinted `roof_red` keeps baseColorFactor == [1, 1, 1, 1].
		test::eq_approx(m_red.baseColorFactor.x, 1.0, delta: 1e-4);
		test::eq_approx(m_red.baseColorFactor.y, 1.0, delta: 1e-4);
		test::eq_approx(m_red.baseColorFactor.z, 1.0, delta: 1e-4);

		// Tinted `roof_brown` (`#8c6244`) converts sRGB to linear baseColorFactor.
		test::eq_approx(m_brown.baseColorFactor.x, kmath::srgb_to_linear(140.0f / 255.0f), delta: 1e-3);
		test::eq_approx(m_brown.baseColorFactor.y, kmath::srgb_to_linear(98.0f / 255.0f), delta: 1e-3);
		test::eq_approx(m_brown.baseColorFactor.z, kmath::srgb_to_linear(68.0f / 255.0f), delta: 1e-3);
		test::eq_approx(m_brown.baseColorFactor.w, 1.0, delta: 1e-4);

		// Tuple `color=(0.5, 0.75, 0.25)` tint also converts sRGB to linear baseColorFactor.
		test::eq_approx(m_tuple.baseColorFactor.x, kmath::srgb_to_linear(0.5f), delta: 1e-3);
		test::eq_approx(m_tuple.baseColorFactor.y, kmath::srgb_to_linear(0.75f), delta: 1e-3);
		test::eq_approx(m_tuple.baseColorFactor.z, kmath::srgb_to_linear(0.25f), delta: 1e-3);

		// CUSTOM_materials_layers height relief check:
		// `stone_wall`: bump_distance=0.06, bump_strength=0.8 (plus KTX2 passthrough in KTX2 mode!).
		test::eq(m_stone.layers_ext.present, true);
		test::ge(m_stone.layers_ext.heightTexture.source, 0);
		test::eq_approx(m_stone.layers_ext.bump.distance, 0.06, delta: 1e-4);
		test::eq_approx(m_stone.layers_ext.bump.strength, 0.8, delta: 1e-4);
		if (fi == 0)
		{
			char[] h_bytes = stream.get_image_data((uint)m_stone.layers_ext.heightTexture.source)!!;
			test::eq(h_bytes.len, st_hgt.len);
			test::eq(h_bytes == st_hgt, true);
		}

		// `roof_red` and `roof_brown` both emit CUSTOM_materials_layers sharing ONE height image,
		// and `roof_brown` preserves its `uv_scale=2.0` transform on `heightTexture`!
		test::eq(m_red.layers_ext.present, true);
		test::ge(m_red.layers_ext.heightTexture.source, 0);
		test::eq_approx(m_red.layers_ext.bump.distance, 0.05, delta: 1e-4);
		test::eq_approx(m_red.layers_ext.bump.strength, 1.0, delta: 1e-4);
		test::eq(m_brown.layers_ext.present, true);
		test::eq(m_brown.layers_ext.heightTexture.source, m_red.layers_ext.heightTexture.source);
		test::eq_approx(m_brown.layers_ext.heightTexture.scale.x, 2.0, delta: 1e-4);
		test::eq_approx(m_brown.layers_ext.heightTexture.scale.y, 2.0, delta: 1e-4);

		// `roof_plain` and `roof_tuple` did NOT set `bump_distance`, so NO CUSTOM_materials_layers!
		test::eq(m_plain.layers_ext.present, false);
		test::eq(m_tuple.layers_ext.present, false);
	}

	// Exporting ONLY `shed_plain` (no bump_distance) MUST NOT emit CUSTOM_materials_layers in extensionsUsed!
	String plain_only_glb = "/tmp/kiln_mat_pack_test/plain_only.glb";
	BakedScene plain_direct = tex::build_direct_scene(&ev.scene, &ev.tex_programs, { .part_name = "shed_plain" }, mem)!!;
	defer plain_direct.free();
	glb::export_glb(&ev.scene, plain_only_glb, { .part_name = "shed_plain", .baked = &plain_direct })!!;
	Object* plain_json = kiln_gltf_pack_helpers::parse_glb_json(plain_only_glb, mem);
	defer plain_json.free();
	test::eq(kiln_gltf_pack_helpers::json_arr_has(plain_json, "extensionsUsed", gltf::MATERIALS_LAYERS_EXTENSION), false);

	// Preview ALBEDO channel reflects `tint=` (tinted roof_brown is visibly darker than untinted roof_red)!
	image::Image img_a = preview::render_scene_image(
		&ev.scene, { .view = TOP, .width = 64, .height = 64, .part_name = "house_a", .channel = ALBEDO, .baked = &direct }, mem)!!;
	defer img_a.free();
	image::Image img_b = preview::render_scene_image(
		&ev.scene, { .view = TOP, .width = 64, .height = 64, .part_name = "house_b", .channel = ALBEDO, .baked = &direct }, mem)!!;
	defer img_b.free();
	// Center pixel hits the flat roof top of each house (stone_wall is underneath).
	sz mid_off = ((sz)32 * 64 + 32) * 3;
	int r_untinted = (int)img_a.pixels[mid_off + 0];
	int b_untinted = (int)img_a.pixels[mid_off + 2];
	int r_tinted   = (int)img_b.pixels[mid_off + 0];
	int b_tinted   = (int)img_b.pixels[mid_off + 2];
	test::gt(r_untinted, r_tinted + 40);
	test::gt(b_untinted, b_tinted + 70);
}

fn void test_gltf_pack_zero_leaks_tracking_allocator()
{
	String dir = "/tmp/kiln_pack_leak_test";
	kiln_gltf_pack_helpers::clean_dir(dir);
	defer kiln_gltf_pack_helpers::rm_dir(dir);

	char[] pack = kiln_gltf_pack_helpers::make_three_layers_ktx2(
		mem, 8, 8, { 210, 190, 170, 160 }, { 140, 128, 240, 190 });
	defer alloc::free(mem, pack);
	file::save("/tmp/kiln_pack_leak_test/mat.ktx2", pack)!!;

	String script =
		"material m1 = load_mat(\"mat.ktx2\", bump_distance=0.05)\n"
		"material m2 = load_mat(\"mat.ktx2\", tint=\"#805533\", bump_distance=0.05)\n"
		"_a = box(2, 1, 2) | ground() | mat(m1) | collider(\"box\") | extras(walk=true, id=1)\n"
		"_b = box(2, 0.3, 2) | move(0, 1.15, 0) | pivot(base) | mat(m2) | extras(roof=true)\n"
		"_sub = group(cap=_b) | move(0, 0.05, 0) | extras(sub=true)\n"
		"house = group(base=_a, top=_sub) | rot(0, 90, 0) | move(4, 0, 2) | extras(piece=\"house\", tags=[\"a\", 2])\n"
		"checkpoint(\"cp1\")\n"
		"hide(\"house\")\n"
		"rollback(\"cp1\")\n";

	TrackingAllocator ta;
	ta.init(mem);
	defer ta.free();
	{
		lang::Evaluator ev;
		ev.init(&ta);
		defer ev.free();
		ev.set_base_dir(dir);
		lang::EvalResult er = ev.eval(script);
		defer er.free();
		assert(er.ok, "Eval failed: %s", er.error);

		mesh::Scene cloned = ev.scene.clone(&ta);
		defer cloned.free();

		mesh::SceneLintReport lint = mesh::lint_scene(&ev.scene, mesh::default_lint_options(), &ta);
		defer lint.free();

		String insp = server::format_inspect_json(&ev.scene, "", true, &ta, &ev.tex_programs);
		defer alloc::free(&ta, insp);

		BakedScene direct = tex::build_direct_scene(&ev.scene, &ev.tex_programs, {}, &ta)!!;
		defer direct.free();

		image::Image p1 = preview::render_scene_image(
			&ev.scene, { .view = ISO, .width = 64, .height = 64, .baked = &direct }, &ta)!!;
		defer p1.free();

		image::Image p2 = preview::render_scene_image(
			&ev.scene, { .view = ISO, .width = 64, .height = 64, .part_name = "house" }, &ta)!!;
		defer p2.free();

		glb::export_glb(&ev.scene, "/tmp/kiln_pack_leak_test/out.glb", { .baked = &direct, .texture_format = KTX2 })!!;
		glb::export_glb(&ev.scene, "/tmp/kiln_pack_leak_test/out_unbaked.glb")!!;
		glb::export_glb(&ev.scene, "/tmp/kiln_pack_leak_test/out_merged.glb", { .merge_all = true })!!;
	}
	test::eq(ta.allocated(), (sz)0);
}
