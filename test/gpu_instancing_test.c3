<*
 End-to-end verification tests for Issue #2 GPU instancing (`EXT_mesh_gpu_instancing`):
 record literals, DSL instancing operators, transactional checkpoints/rollback,
 GLB roundtrip & mesh deduplication, array/radial & GROUP prototypes,
 KHR_mesh_quantization, KTX2, colliders, LODs, animations, --merge preservation,
 software preview tinting/focus, and inspect JSON output.
*>
module kiln_gpu_instancing_helpers;

import std::collections::list;
import std::collections::object;
import std::core::test;
import std::encoding::json;
import std::io::file;
import std::math;
import std::math::vector;
import gltf;
import image;
import kiln::kmath;
import kiln::mesh;

struct PackedVec3
{
	float x;
	float y;
	float z;
}

struct PackedVec4
{
	float x;
	float y;
	float z;
	float w;
}

struct PackedI16Vec3
{
	short x;
	short y;
	short z;
}

<*
 Read a 32-bit little-endian unsigned integer from `buf` at byte offset `off`.

 @param [in] buf : "Source byte slice"
 @param off : "Starting byte offset"
 @require off + 4 <= buf.len : "Buffer offset out of bounds"

 @return "Decoded 32-bit unsigned integer"
*>
fn uint read_le32(char[] buf, sz off)
{
	return (uint)buf[off]
		| ((uint)buf[off + 1] << 8)
		| ((uint)buf[off + 2] << 16)
		| ((uint)buf[off + 3] << 24);
}

<*
 Parse the JSON chunk of a `.glb` file into an owned JSON `Object*`.

 @param [in] path : "Path to `.glb` file"
 @param [&inout] allocator : "Allocator owning the returned JSON tree"
 @require path.len > 0 : "Path cannot be empty"

 @return "Owned root JSON object; release with `free()`"
*>
fn Object* parse_glb_json(String path, Allocator allocator)
{
	char[] raw = file::load(allocator, path)!!;
	defer alloc::free(allocator, raw);
	assert(raw.len >= 28, "GLB file too short");
	assert(raw[:4] == "glTF", "Bad GLB magic");
	uint json_len = read_le32(raw, 12);
	assert(raw[16:4] == "JSON", "Expected JSON chunk");
	assert((sz)20 + (sz)json_len <= raw.len, "Truncated GLB JSON chunk");
	return json::parse(allocator, (String)raw[20:(sz)json_len])!!;
}

<*
 Return true if string array `key` on `root` contains `want`.

 @param [&in] root : "JSON object containing string array"
 @param [in] key : "Array property name"
 @param [in] want : "Target string value"

 @return "True when `want` is found"
*>
fn bool json_array_has_string(Object* root, String key, String want)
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

<*
 Find a glTF node by exact name, or return `null` if absent.

 @param [&in] doc : "Parsed glTF document"
 @param [in] name : "Node name"

 @return "Borrowed node pointer or null"
*>
fn gltf::Node* find_node(gltf::Gltf* doc, String name)
{
	foreach (&n : doc.nodes)
	{
		if (n.name == name) return n;
	}
	return null;
}

<*
 Read a `VEC3` float32 element from an accessor in `stream`.

 @param [&inout] stream : "Open glTF stream with buffers loaded"
 @param acc_idx : "Accessor index"
 @param idx : "Element index"
 @require acc_idx < stream.gltf.accessors.len() : "Accessor index out of bounds"

 @return "Decoded 3D double vector"
*>
fn Vec3d read_acc_vec3(gltf::GltfStream* stream, sz acc_idx, sz idx)
{
	gltf::Accessor acc = stream.gltf.accessors[acc_idx];
	PackedVec3 v = stream.@cast_buffer(acc, idx, PackedVec3);
	return { (double)v.x, (double)v.y, (double)v.z };
}

<*
 Read a `VEC4` float32 element from an accessor in `stream`.

 @param [&inout] stream : "Open glTF stream with buffers loaded"
 @param acc_idx : "Accessor index"
 @param idx : "Element index"
 @require acc_idx < stream.gltf.accessors.len() : "Accessor index out of bounds"

 @return "Decoded 4D double vector"
*>
fn Vec4d read_acc_vec4(gltf::GltfStream* stream, sz acc_idx, sz idx)
{
	gltf::Accessor acc = stream.gltf.accessors[acc_idx];
	PackedVec4 v = stream.@cast_buffer(acc, idx, PackedVec4);
	return { (double)v.x, (double)v.y, (double)v.z, (double)v.w };
}

<*
 Compute the local TRS `Mat4d` for a `gltf::Node`.

 @param node : "glTF node"

 @return "Node local transform matrix"
*>
fn Mat4d gltf_node_local_matrix(gltf::Node node)
{
	return kmath::mat4d_from_trs(
		kmath::vec3f_to_d(node.translation),
		{ (double)node.rotation.v[0], (double)node.rotation.v[1], (double)node.rotation.v[2], (double)node.rotation.v[3] },
		kmath::vec3f_to_d(node.scale)
	);
}

<*
 Compute the world transform matrix of `node` by walking its glTF parent chain.

 @param [&in] node : "glTF node"

 @return "Accumulated world transform matrix"
*>
fn Mat4d gltf_node_world_matrix(gltf::Node* node)
{
	Mat4d m = gltf_node_local_matrix(*node);
	gltf::Node* cur = node.parent;
	while (cur != null)
	{
		m = gltf_node_local_matrix(*cur).mul(m);
		cur = cur.parent;
	}
	return m;
}

<*
 Reconstruct the `Mat4d` for instance `inst_idx` on an `EXT_mesh_gpu_instancing` node.

 @param [&inout] stream : "Open glTF stream with buffers loaded"
 @param [&in] node : "Instanced glTF node"
 @param inst_idx : "Instance index"

 @return "Instance local TRS matrix"
*>
fn Mat4d gltf_instance_matrix(gltf::GltfStream* stream, gltf::Node* node, sz inst_idx)
{
	Vec3d t = { 0.0, 0.0, 0.0 };
	Vec4d r = { 0.0, 0.0, 0.0, 1.0 };
	Vec3d s = { 1.0, 1.0, 1.0 };
	if (try ta = node.attributes["TRANSLATION"]) t = read_acc_vec3(stream, ta, inst_idx);
	if (try ra = node.attributes["ROTATION"]) r = read_acc_vec4(stream, ra, inst_idx);
	if (try sa = node.attributes["SCALE"]) s = read_acc_vec3(stream, sa, inst_idx);
	return kmath::mat4d_from_trs(t, r, s);
}

<*
 Compute the world-space AABB of an instanced glTF node across all of its GPU instances.

 @param [&inout] stream : "Open glTF stream with buffers loaded"
 @param [&in] node : "Instanced glTF node"

 @return "Combined world-space bounding box"
*>
fn Aabb3d compute_instanced_node_world_aabb(gltf::GltfStream* stream, gltf::Node* node)
{
	assert(node.mesh >= 0, "Expected mesh on instanced node");
	sz trans_acc_idx = node.attributes["TRANSLATION"]!!;
	sz inst_count = (sz)stream.gltf.accessors[trans_acc_idx].count;
	Mat4d node_world = gltf_node_world_matrix(node);
	gltf::Mesh gm = stream.gltf.meshes[node.mesh];

	Aabb3d box;
	for (sz ii = 0; ii < inst_count; ii++)
	{
		Mat4d xform = node_world.mul(gltf_instance_matrix(stream, node, ii));
		foreach (&prim : gm.primitives)
		{
			sz pos_idx = prim.attributes["POSITION"]!!;
			gltf::Accessor pos_acc = stream.gltf.accessors[pos_idx];
			for (sz vi = 0; vi < (sz)pos_acc.count; vi++)
			{
				Vec3d lp = read_acc_vec3(stream, pos_idx, vi);
				box.expand(xform.mul_point(lp));
			}
		}
	}
	return box;
}

<*
 Assert that two `Aabb3d` boxes match within `tol` on every min/max component.

 @param a : "First bounding box"
 @param b : "Second bounding box"
 @param tol : "Maximum allowed coordinate delta in meters"
 @require tol > 0.0 : "Tolerance must be positive"
*>
fn void assert_aabb_approx(Aabb3d a, Aabb3d b, double tol)
{
	test::eq(a.valid, true);
	test::eq(b.valid, true);
	test::eq_approx(a.min.x, b.min.x, delta: tol);
	test::eq_approx(a.min.y, b.min.y, delta: tol);
	test::eq_approx(a.min.z, b.min.z, delta: tol);
	test::eq_approx(a.max.x, b.max.x, delta: tol);
	test::eq_approx(a.max.y, b.max.y, delta: tol);
	test::eq_approx(a.max.z, b.max.z, delta: tol);
}

<*
 Measure average RGB channels over non-background pixels inside a central disk.

 @param [&in] img : "Rendered RGB image"
 @param radius : "Disk radius in pixels"
 @param [&out] out_r : "Mean red channel [0..255]"
 @param [&out] out_g : "Mean green channel [0..255]"
 @param [&out] out_b : "Mean blue channel [0..255]"
 @param [&out] out_fg_count : "Count of non-background pixels"
 @require img.format == PixelFormat.RGB : "Expected RGB image"
*>
fn void measure_fg_disk_rgb(
	image::Image* img,
	int radius,
	double* out_r,
	double* out_g,
	double* out_b,
	sz* out_fg_count)
{
	double sr = 0.0;
	double sg = 0.0;
	double sb = 0.0;
	sz cnt = 0;
	int cx = (int)(img.width / 2);
	int cy = (int)(img.height / 2);
	int r2 = radius * radius;
	for (uint y = 0; y < img.height; y++)
	{
		int dy = (int)y - cy;
		for (uint x = 0; x < img.width; x++)
		{
			int dx = (int)x - cx;
			if (dx * dx + dy * dy > r2) continue;
			sz off = ((sz)y * (sz)img.width + (sz)x) * 3;
			int r = (int)img.pixels[off + 0];
			int g = (int)img.pixels[off + 1];
			int b = (int)img.pixels[off + 2];
			// Studio background gradient lies within #242830..#3a414e with b > r.
			if (r >= 34 && r <= 60 && g >= 38 && g <= 67 && b >= 46 && b <= 80 && (b > r)) continue;
			sr += (double)r;
			sg += (double)g;
			sb += (double)b;
			cnt++;
		}
	}
	*out_fg_count = cnt;
	if (cnt > 0)
	{
		*out_r = sr / (double)cnt;
		*out_g = sg / (double)cnt;
		*out_b = sb / (double)cnt;
	}
	else
	{
		*out_r = 0.0;
		*out_g = 0.0;
		*out_b = 0.0;
	}
}

<*
 Count pixels differing by more than `thresh` in any RGB channel between `a` and `b`.

 @param [&in] a : "First image"
 @param [&in] b : "Second image"
 @param thresh : "Per-channel threshold"
 @require a.width == b.width && a.height == b.height : "Images must share dimensions"

 @return "Count of differing pixels"
*>
fn sz count_diff_pixels(image::Image* a, image::Image* b, int thresh)
{
	sz diffs = 0;
	sz total = (sz)a.width * (sz)a.height;
	for (sz i = 0; i < total; i++)
	{
		sz off = i * 3;
		int dr = math::abs((int)a.pixels[off + 0] - (int)b.pixels[off + 0]);
		int dg = math::abs((int)a.pixels[off + 1] - (int)b.pixels[off + 1]);
		int db = math::abs((int)a.pixels[off + 2] - (int)b.pixels[off + 2]);
		if (dr > thresh || dg > thresh || db > thresh) diffs++;
	}
	return diffs;
}

module kiln_gpu_instancing_test @test;

import std::collections::list;
import std::collections::object;
import std::core::mem;
import std::core::mem::allocators;
import std::core::test;
import std::encoding::json;
import std::io::file;
import std::math;
import std::math::vector;
import gltf;
import image;
import ktx::basis;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::preview;
import kiln::server;
import kiln::tex;
import kiln_gpu_instancing_helpers;

// ============================================================================
// 1. Record literals, DSL instancing ops, transforms, and tx rollback
// ============================================================================

fn void test_gpu_instancing_dsl_and_tx_rollback()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		// 1a. Record literals, field/index access, comprehensions, and block vs record disambiguation.
		String rec_script =
			"empty_rec = {}\n"
			"rec = { pos: (1, 2, 3), rot: (0, 90, 0), scale: (1, 2, 1), color: \"#ff8040\" }\n"
			"str_rec = { \"pos\": (4, 5, 6), \"my-key\": 42 }\n"
			"trail_rec = { pos: (7, 8, 9), color: \"#112233\", }\n"
			"r_pos = rec.pos\n"
			"r_rot = rec.rot\n"
			"r_col = rec[\"color\"]\n"
			"s_val = str_rec[\"my-key\"]\n"
			"s_pos = str_rec[\"pos\"]\n"
			"t_pos = trail_rec.pos\n"
			"comp_tfs = [ { pos: (i * 2, 0, 0), rot: (0, i * 90, 0) } for i in range(4) ]\n"
			"blk_ret_rec = { x = 3; { pos: (x, 1, 2) } }\n"
			"rec_with_blk = { pos: { a = 2; (a, 0, 0) }, color: \"#ffffff\" }\n"
			"blk_str = { \"hello\" }\n"
			"blk_num = { v = 10; v }\n";

		lang::EvalResult r_rec = ev.eval(rec_script);
		assert(r_rec.ok, "Record literal eval failed: %s", r_rec.error);
		r_rec.free();

		test::eq(ev.vars["empty_rec"]!!.kind, lang::ValueKind.RECORD);
		test::eq(ev.vars["empty_rec"]!!.fields.len(), (sz)0);
		test::eq_approx(ev.vars["r_pos"]!!.elems.get_ref(0).num, 1.0, delta: 1e-9);
		test::eq_approx(ev.vars["r_pos"]!!.elems.get_ref(2).num, 3.0, delta: 1e-9);
		test::eq_approx(ev.vars["r_rot"]!!.elems.get_ref(1).num, 90.0, delta: 1e-9);
		test::eq(ev.vars["r_col"]!!.str, "#ff8040");
		test::eq_approx(ev.vars["s_val"]!!.num, 42.0, delta: 1e-9);
		test::eq_approx(ev.vars["s_pos"]!!.elems.get_ref(1).num, 5.0, delta: 1e-9);
		test::eq_approx(ev.vars["t_pos"]!!.elems.get_ref(0).num, 7.0, delta: 1e-9);
		test::eq(ev.vars["comp_tfs"]!!.elems.len(), (sz)4);
		test::eq(ev.vars["blk_ret_rec"]!!.kind, lang::ValueKind.RECORD);
		test::eq_approx(ev.vars["blk_ret_rec"]!!.fields.get_ref(0).val.elems.get_ref(0).num, 3.0, delta: 1e-9);
		test::eq(ev.vars["rec_with_blk"]!!.kind, lang::ValueKind.RECORD);
		test::eq_approx(ev.vars["rec_with_blk"]!!.fields.get_ref(0).val.elems.get_ref(0).num, 2.0, delta: 1e-9);
		test::eq(ev.vars["blk_str"]!!.kind, lang::ValueKind.STRING);
		test::eq(ev.vars["blk_str"]!!.str, "hello");
		test::eq_approx(ev.vars["blk_num"]!!.num, 10.0, delta: 1e-9);

		// 1b. instances/instance/array/radial on MESH and GROUP, transforms, extras, anim, properties, group children.
		String inst_script =
			"_crate = box(1, 1, 1) | ground()\n"
			"_lamp = group(pole=cyl(0.05, 1.5, segs=8) | ground(), bulb=sphere(0.15, segs=8, rings=6) | move(0, 1.5, 0))\n"
			"inst_direct = instances(_crate, comp_tfs)\n"
			"inst_piped = _crate | instances([(0, 0, 2), { pos: (2, 0, 2), rot: (0, 45, 0), scale: 0.5, color: \"#00ff00\" }])\n"
			"inst_single = instance(_crate, pos=(0, 0, -3), rot=(0, 30, 0), scale=(1, 2, 1), color=\"#ff0000\")\n"
			"inst_single_pipe = _lamp | instance({ pos: (3, 0, -3), rot: (0, 90, 0) })\n"
			"inst_pos_tuple = _crate | instance((1, 0, -2))\n"
			"arr_mesh = _crate | array(3, (2, 0, 0), instanced=true)\n"
			"rad_mesh = _crate | radial(4, r=2.0, axis=y, instanced=true)\n"
			"arr_grp = _lamp | array(3, (1.5, 0, 0), instanced=true)\n"
			"rad_grp = _lamp | radial(4, r=1.5, axis=y, instanced=true)\n"
			"moved_inst = instances(_crate, [(0, 0, 0), (2, 0, 0)]) | move(1, 2, 3) | rot(0, 90, 0) | scale(1, 2, 1) | ground(0.5) | extras(kind=\"prop\", tag=7) | anim(spin(axis=y, duration=2.0))\n"
			"m_min = moved_inst.min\n"
			"m_max = moved_inst.max\n"
			"m_size = moved_inst.size\n"
			"m_center = moved_inst.center\n"
			"m_count = moved_inst.count\n"
			"grp_with_inst = group(base=box(4, 0.2, 4) | ground(), posts=instances(_crate, [(-1, 0.2, 0), (1, 0.2, 0)]))\n";

		lang::EvalResult r_inst = ev.eval(inst_script);
		assert(r_inst.ok, "Instancing DSL eval failed: %s", r_inst.error);
		r_inst.free();

		test::eq(ev.scene.find_instance_set("inst_direct")!!.inst.transforms.len(), (sz)4);
		test::eq(ev.scene.find_instance_set("inst_piped")!!.inst.transforms.len(), (sz)2);
		test::eq(ev.scene.find_instance_set("inst_single")!!.inst.transforms.len(), (sz)1);
		test::eq(ev.scene.find_instance_set("inst_single_pipe")!!.inst.transforms.len(), (sz)1);
		test::eq(ev.scene.find_instance_set("inst_pos_tuple")!!.inst.transforms.len(), (sz)1);
		test::eq(ev.scene.find_instance_set("arr_mesh")!!.inst.transforms.len(), (sz)3);
		test::eq(ev.scene.find_instance_set("rad_mesh")!!.inst.transforms.len(), (sz)4);
		test::eq(ev.scene.find_instance_set("arr_grp")!!.inst.transforms.len(), (sz)3);
		test::eq(ev.scene.find_instance_set("rad_grp")!!.inst.transforms.len(), (sz)4);
		test::eq(ev.scene.find_prototype(ev.scene.find_instance_set("arr_grp")!!.inst.proto_id)!!.kind, mesh::ProtoKind.GROUP);
		test::eq(ev.scene.find_prototype(ev.scene.find_instance_set("rad_grp")!!.inst.proto_id)!!.kind, mesh::ProtoKind.GROUP);

		test::eq_approx(ev.vars["m_count"]!!.num, 2.0, delta: 1e-9);
		test::eq_approx(ev.vars["m_min"]!!.elems.get_ref(1).num, 0.5, delta: 1e-6);
		test::eq_approx(ev.vars["m_max"]!!.elems.get_ref(1).num, 2.5, delta: 1e-6);
		test::eq_approx(ev.vars["m_size"]!!.elems.get_ref(1).num, 2.0, delta: 1e-6);
		test::eq_approx(ev.vars["m_center"]!!.elems.get_ref(1).num, 1.5, delta: 1e-6);

		mesh::SceneNamedInstanceSet* moved_ni = ev.scene.find_instance_set("moved_inst")!!;
		test::eq(moved_ni.inst.extras.entries.len(), (sz)2);
		test::eq(moved_ni.inst.extras.entries[0].key, "kind");
		test::eq(moved_ni.inst.extras.entries[0].json_val, `"prop"`);
		test::eq(moved_ni.inst.extras.entries[1].key, "tag");
		test::eq(moved_ni.inst.extras.entries[1].json_val, "7");
		test::eq(moved_ni.inst.anims.len(), (sz)1);
		test::gt(ev.scene.animations.len(), (sz)0);

		mesh::SceneNamedGroup* grp_inst = ev.scene.find_group("grp_with_inst")!!;
		test::eq(grp_inst.group.children.len(), (sz)2);
		test::eq(grp_inst.group.children[1].kind, mesh::GroupChildKind.INSTANCES);
		test::eq(grp_inst.group.children[1].name, "posts");

		// 1c. hide / show / del on INSTANCES, and merge() rejecting INSTANCES.
		lang::EvalResult r_hs = ev.eval("hide(\"inst_direct\")\n");
		assert(r_hs.ok, "hide() failed: %s", r_hs.error);
		r_hs.free();
		test::eq(ev.scene.find_instance_set("inst_direct")!!.hidden, true);

		lang::EvalResult r_sh = ev.eval("show(\"inst_direct\")\n");
		assert(r_sh.ok, "show() failed: %s", r_sh.error);
		r_sh.free();
		test::eq(ev.scene.find_instance_set("inst_direct")!!.hidden, false);

		lang::EvalResult r_del = ev.eval("del(\"inst_piped\")\n");
		assert(r_del.ok, "del() failed: %s", r_del.error);
		r_del.free();
		test::@error(ev.scene.find_instance_set("inst_piped"), mesh::INSTANCE_NOT_FOUND);

		lang::EvalResult r_merge_err = ev.eval("bad_merge = merge(box(1), inst_direct)\n");
		test::eq(r_merge_err.ok, false);
		assert(r_merge_err.error.contains("merge()"), "Expected merge() rejection, got: %s", r_merge_err.error);
		r_merge_err.free();

		// 1d. checkpoint / rollback / undo + failed-eval atomic rollback.
		ev.checkpoint("cp_inst")!!;
		sz proto_cnt_cp = ev.scene.prototypes.len();
		sz inst_cnt_cp = ev.scene.instances.len();

		lang::EvalResult r_mut = ev.eval(
			"del(\"inst_direct\")\n"
			"new_set = instances(_crate, [(10, 0, 0), (12, 0, 0)])\n"
		);
		assert(r_mut.ok, "Mutation eval failed: %s", r_mut.error);
		r_mut.free();
		test::@error(ev.scene.find_instance_set("inst_direct"), mesh::INSTANCE_NOT_FOUND);
		test::eq(ev.scene.find_instance_set("new_set")!!.inst.transforms.len(), (sz)2);

		// Failed eval after mutating instance sets must roll back atomically to post-r_mut state.
		lang::EvalResult r_fail = ev.eval(
			"tmp_set = instances(_crate, [(50, 0, 0)])\n"
			"del(\"new_set\")\n"
			"boom = merge(box(1), tmp_set)\n"
		);
		test::eq(r_fail.ok, false);
		r_fail.free();
		test::eq(ev.scene.find_instance_set("new_set")!!.inst.transforms.len(), (sz)2);
		test::@error(ev.scene.find_instance_set("tmp_set"), mesh::INSTANCE_NOT_FOUND);

		// Rollback restores cp_inst.
		ev.rollback("cp_inst")!!;
		test::eq(ev.scene.prototypes.len(), proto_cnt_cp);
		test::eq(ev.scene.instances.len(), inst_cnt_cp);
		test::eq(ev.scene.find_instance_set("inst_direct")!!.inst.transforms.len(), (sz)4);
		test::@error(ev.scene.find_instance_set("new_set"), mesh::INSTANCE_NOT_FOUND);

		// Undo reverts the rollback back to r_mut state.
		ev.undo()!!;
		test::@error(ev.scene.find_instance_set("inst_direct"), mesh::INSTANCE_NOT_FOUND);
		test::eq(ev.scene.find_instance_set("new_set")!!.inst.transforms.len(), (sz)2);

		// Rollback again cleanly.
		ev.rollback("cp_inst")!!;
		test::eq(ev.scene.find_instance_set("inst_direct")!!.inst.transforms.len(), (sz)4);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

// ============================================================================
// 2. GLB roundtrip, mesh deduplication, attributes, and bufferView target check
// ============================================================================

fn void test_gpu_instancing_glb_roundtrip_and_dedup()
{
	String out_path = "/tmp/kiln_w4b_roundtrip_dedup.glb";
	defer (void)file::delete(out_path);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"_wall = box(0.64, 2.4, 0.2) | ground()\n"
			"north = instances(_wall, [(0, 0, 0), (1, 0, 0), (2, 0, 0)])\n"
			"south = instances(_wall, [\n"
			"  { pos: (0, 0, 4), rot: (0, 90, 0), scale: (1, 2, 1), color: \"#ff8040\" },\n"
			"  { pos: (2, 0, 4), rot: (0, 0, 0), scale: (1, 1, 1) },\n"
			"])\n"
			"east = instance(_wall, pos=(5, 0, 0))\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "Roundtrip eval failed: %s", res.error);
		res.free();

		GlbExportStats stats = glb::export_glb(&ev.scene, out_path)!!;
		test::eq(stats.meshes, (sz)1);
		test::eq(stats.nodes, (sz)3);
		test::eq(stats.instances, (sz)6);

		// Raw GLB JSON checks: extensionsUsed and NO "target" on EXT_mesh_gpu_instancing bufferViews.
		Object* doc_json = kiln_gpu_instancing_helpers::parse_glb_json(out_path, &tracker);
		defer doc_json.free();
		assert(kiln_gpu_instancing_helpers::json_array_has_string(
			doc_json, "extensionsUsed", gltf::MESH_GPU_INSTANCING_EXTENSION),
			"extensionsUsed must include EXT_mesh_gpu_instancing");

		Object* j_nodes = doc_json.get("nodes")!!;
		Object* j_accs = doc_json.get("accessors")!!;
		Object* j_bvs = doc_json.get("bufferViews")!!;
		sz inst_bv_checked = 0;
		for (sz ni = 0; ni < j_nodes.get_len(); ni++)
		{
			Object* jn = j_nodes.get_at(ni);
			if (try exts = jn.get("extensions"))
			{
				if (try gpu_ext = exts.get(gltf::MESH_GPU_INSTANCING_EXTENSION))
				{
					Object* attrs = gpu_ext.get("attributes")!!;
					attrs.map.@each(; String _k, Object* val)
					{
						int acc_idx = val.is_int() ? (int)val.i : (int)val.f;
						int bv_idx = j_accs.get_at((sz)acc_idx).get_int("bufferView")!!;
						Object* bv = j_bvs.get_at((sz)bv_idx);
						test::eq(bv.has_key("target"), false);
						inst_bv_checked++;
					};
				}
			}
		}
		test::eq(inst_bv_checked, (sz)6); // 1 (north) + 4 (south) + 1 (east)

		// Parsed glTF binary roundtrip verification.
		gltf::GltfStream stream = gltf::open(out_path, &tracker)!!;
		defer stream.close();
		stream.load_all_buffers()!!;

		test::eq(stream.gltf.meshes.len(), (sz)1);
		test::eq(stream.gltf.nodes.len(), (sz)3);

		gltf::Node* north = kiln_gpu_instancing_helpers::find_node(&stream.gltf, "north");
		gltf::Node* south = kiln_gpu_instancing_helpers::find_node(&stream.gltf, "south");
		gltf::Node* east = kiln_gpu_instancing_helpers::find_node(&stream.gltf, "east");
		assert(north != null && south != null && east != null, "Missing instanced nodes");
		test::eq(north.mesh, 0);
		test::eq(south.mesh, 0);
		test::eq(east.mesh, 0);

		// `north`: translation-only shorthand -> ONLY TRANSLATION, no ROTATION/SCALE/_COLOR_0.
		test::eq(north.attributes.len(), (sz)1);
		test::eq(@ok(north.attributes["TRANSLATION"]), true);
		test::eq(@ok(north.attributes["ROTATION"]), false);
		test::eq(@ok(north.attributes["SCALE"]), false);
		test::eq(@ok(north.attributes["_COLOR_0"]), false);
		sz n_trans_idx = north.attributes["TRANSLATION"]!!;
		test::eq(stream.gltf.accessors[n_trans_idx].count, 3u);
		Vec3d[3] want_north = { { 0.0, 0.0, 0.0 }, { 1.0, 0.0, 0.0 }, { 2.0, 0.0, 0.0 } };
		for (sz i = 0; i < 3; i++)
		{
			Vec3d got = kiln_gpu_instancing_helpers::read_acc_vec3(&stream, n_trans_idx, i);
			test::eq_approx(got.x, want_north[i].x, delta: 1e-6);
			test::eq_approx(got.y, want_north[i].y, delta: 1e-6);
			test::eq_approx(got.z, want_north[i].z, delta: 1e-6);
		}

		// `south`: TRANSLATION, ROTATION, SCALE, and _COLOR_0 (linear srgb_to_linear + white fallback).
		test::eq(south.attributes.len(), (sz)4);
		sz s_t_idx = south.attributes["TRANSLATION"]!!;
		sz s_r_idx = south.attributes["ROTATION"]!!;
		sz s_s_idx = south.attributes["SCALE"]!!;
		sz s_c_idx = south.attributes["_COLOR_0"]!!;
		test::eq(stream.gltf.accessors[s_t_idx].count, 2u);

		Vec3d st0 = kiln_gpu_instancing_helpers::read_acc_vec3(&stream, s_t_idx, 0);
		Vec3d st1 = kiln_gpu_instancing_helpers::read_acc_vec3(&stream, s_t_idx, 1);
		test::eq_approx(st0.x, 0.0, delta: 1e-6);
		test::eq_approx(st0.z, 4.0, delta: 1e-6);
		test::eq_approx(st1.x, 2.0, delta: 1e-6);
		test::eq_approx(st1.z, 4.0, delta: 1e-6);

		Vec4d sr0 = kiln_gpu_instancing_helpers::read_acc_vec4(&stream, s_r_idx, 0);
		Vec4d sr1 = kiln_gpu_instancing_helpers::read_acc_vec4(&stream, s_r_idx, 1);
		Vec4d want_q90 = kmath::quat_from_euler_deg({ 0.0, 90.0, 0.0 });
		test::eq_approx(sr0.dot(sr0), 1.0, delta: 1e-5);
		test::eq_approx(math::abs(sr0.dot(want_q90)), 1.0, delta: 1e-5);
		test::eq_approx(math::abs(sr1.w), 1.0, delta: 1e-5);

		Vec3d ss0 = kiln_gpu_instancing_helpers::read_acc_vec3(&stream, s_s_idx, 0);
		Vec3d ss1 = kiln_gpu_instancing_helpers::read_acc_vec3(&stream, s_s_idx, 1);
		test::eq_approx(ss0.x, 1.0, delta: 1e-6);
		test::eq_approx(ss0.y, 2.0, delta: 1e-6);
		test::eq_approx(ss0.z, 1.0, delta: 1e-6);
		test::eq_approx(ss1.x, 1.0, delta: 1e-6);
		test::eq_approx(ss1.y, 1.0, delta: 1e-6);
		test::eq_approx(ss1.z, 1.0, delta: 1e-6);

		Vec4d sc0 = kiln_gpu_instancing_helpers::read_acc_vec4(&stream, s_c_idx, 0);
		Vec4d sc1 = kiln_gpu_instancing_helpers::read_acc_vec4(&stream, s_c_idx, 1);
		test::eq_approx(sc0.x, (double)kmath::srgb_to_linear(1.0f), delta: 1e-5);
		test::eq_approx(sc0.y, (double)kmath::srgb_to_linear(128.0f / 255.0f), delta: 1e-5);
		test::eq_approx(sc0.z, (double)kmath::srgb_to_linear(64.0f / 255.0f), delta: 1e-5);
		test::eq_approx(sc0.w, 1.0, delta: 1e-5);
		test::eq_approx(sc1.x, 1.0, delta: 1e-5);
		test::eq_approx(sc1.y, 1.0, delta: 1e-5);
		test::eq_approx(sc1.z, 1.0, delta: 1e-5);
		test::eq_approx(sc1.w, 1.0, delta: 1e-5);

		// `east`: single instance() shorthand.
		test::eq(east.attributes.len(), (sz)1);
		sz e_trans_idx = east.attributes["TRANSLATION"]!!;
		test::eq(stream.gltf.accessors[e_trans_idx].count, 1u);
		Vec3d et0 = kiln_gpu_instancing_helpers::read_acc_vec3(&stream, e_trans_idx, 0);
		test::eq_approx(et0.x, 5.0, delta: 1e-6);
		test::eq_approx(et0.y, 0.0, delta: 1e-6);
		test::eq_approx(et0.z, 0.0, delta: 1e-6);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

// ============================================================================
// 3. Instanced array()/radial() AABB equivalence and ProtoKind.GROUP export
// ============================================================================

fn void test_gpu_instancing_array_radial_and_group_proto()
{
	String arr_glb = "/tmp/kiln_w4b_arr_inst.glb";
	String rad_glb = "/tmp/kiln_w4b_rad_inst.glb";
	String grp_glb = "/tmp/kiln_w4b_grp_proto.glb";
	defer (void)file::delete(arr_glb);
	defer (void)file::delete(rad_glb);
	defer (void)file::delete(grp_glb);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		// 3a. array(5, (1.5, 0.2, 0), instanced=true) and radial(6, r=2.0, axis=y, instanced=true)
		//     match non-instanced world AABBs to < 1e-5m while emitting 1 glTF mesh.
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			String script =
				"_b1 = box(0.6, 1.0, 0.4) | ground()\n"
				"arr_flat = _b1 | array(5, (1.5, 0.2, 0))\n"
				"arr_inst = _b1 | array(5, (1.5, 0.2, 0), instanced=true)\n"
				"_b2 = box(0.5, 0.8, 0.3) | ground()\n"
				"rad_flat = _b2 | radial(6, r=2.0, axis=y)\n"
				"rad_inst = _b2 | radial(6, r=2.0, axis=y, instanced=true)\n"
				"_b3 = box(0.5, 0.8, 0.3) | rot(10, 20, 30)\n"
				"rad_rot_flat = _b3 | radial(6, r=2.0, axis=y)\n"
				"rad_rot_inst = _b3 | radial(6, r=2.0, axis=y, instanced=true)\n";

			lang::EvalResult res = ev.eval(script);
			assert(res.ok, "Array/radial eval failed: %s", res.error);
			res.free();

			Aabb3d arr_flat_aabb = ev.scene.find_part("arr_flat")!!.mesh.aabb();
			Aabb3d arr_inst_aabb = ev.scene.find_instance_set("arr_inst")!!.inst.aabb(&ev.scene);
			kiln_gpu_instancing_helpers::assert_aabb_approx(arr_inst_aabb, arr_flat_aabb, 1e-5);

			Aabb3d rad_flat_aabb = ev.scene.find_part("rad_flat")!!.mesh.aabb();
			Aabb3d rad_inst_aabb = ev.scene.find_instance_set("rad_inst")!!.inst.aabb(&ev.scene);
			kiln_gpu_instancing_helpers::assert_aabb_approx(rad_inst_aabb, rad_flat_aabb, 1e-5);

			GlbExportStats st_arr = glb::export_glb(&ev.scene, arr_glb, { .part_name = "arr_inst" })!!;
			test::eq(st_arr.meshes, (sz)1);
			test::eq(st_arr.instances, (sz)5);

			gltf::GltfStream s_arr = gltf::open(arr_glb, &tracker)!!;
			defer s_arr.close();
			s_arr.load_all_buffers()!!;
			test::eq(s_arr.gltf.meshes.len(), (sz)1);
			gltf::Node* n_arr = kiln_gpu_instancing_helpers::find_node(&s_arr.gltf, "arr_inst");
			assert(n_arr != null && @ok(n_arr.attributes["TRANSLATION"]), "Expected EXT_mesh_gpu_instancing on arr_inst");
			Aabb3d arr_glb_aabb = kiln_gpu_instancing_helpers::compute_instanced_node_world_aabb(&s_arr, n_arr);
			kiln_gpu_instancing_helpers::assert_aabb_approx(arr_glb_aabb, arr_flat_aabb, 1e-5);

			GlbExportStats st_rad = glb::export_glb(&ev.scene, rad_glb, { .part_name = "rad_inst" })!!;
			test::eq(st_rad.meshes, (sz)1);
			test::eq(st_rad.instances, (sz)6);

			gltf::GltfStream s_rad = gltf::open(rad_glb, &tracker)!!;
			defer s_rad.close();
			s_rad.load_all_buffers()!!;
			test::eq(s_rad.gltf.meshes.len(), (sz)1);
			gltf::Node* n_rad = kiln_gpu_instancing_helpers::find_node(&s_rad.gltf, "rad_inst");
			assert(n_rad != null && @ok(n_rad.attributes["TRANSLATION"]), "Expected EXT_mesh_gpu_instancing on rad_inst");
			Aabb3d rad_glb_aabb = kiln_gpu_instancing_helpers::compute_instanced_node_world_aabb(&s_rad, n_rad);
			kiln_gpu_instancing_helpers::assert_aabb_approx(rad_glb_aabb, rad_flat_aabb, 1e-5);

			// Rotated prototype radial GLB vertex AABB also matches non-instanced vertex AABB to < 1e-5m.
			Aabb3d rad_rot_flat_aabb = ev.scene.find_part("rad_rot_flat")!!.mesh.aabb();
			GlbExportStats st_rrot = glb::export_glb(&ev.scene, rad_glb, { .part_name = "rad_rot_inst" })!!;
			test::eq(st_rrot.meshes, (sz)1);
			test::eq(st_rrot.instances, (sz)6);
			gltf::GltfStream s_rrot = gltf::open(rad_glb, &tracker)!!;
			defer s_rrot.close();
			s_rrot.load_all_buffers()!!;
			gltf::Node* n_rrot = kiln_gpu_instancing_helpers::find_node(&s_rrot.gltf, "rad_rot_inst");
			assert(n_rrot != null && @ok(n_rrot.attributes["TRANSLATION"]), "Expected EXT_mesh_gpu_instancing on rad_rot_inst");
			Aabb3d rad_rot_glb_aabb = kiln_gpu_instancing_helpers::compute_instanced_node_world_aabb(&s_rrot, n_rrot);
			kiln_gpu_instancing_helpers::assert_aabb_approx(rad_rot_glb_aabb, rad_rot_flat_aabb, 1e-5);
		}

		// 3b. ProtoKind.GROUP (multi-part lamp with local child transforms) instanced via instances(_lamp, ...).
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			String script =
				"_lamp = group(\n"
				"  post=cyl(0.06, 2.0, segs=12) | ground(),\n"
				"  arm=box(0.6, 0.08, 0.08) | move(0.3, 1.95, 0),\n"
				"  shade=cone(0.25, 0.08, 0.22, segs=12) | rot(0, 0, 15) | move(0.55, 1.85, 0)\n"
				")\n"
				"lamps = instances(_lamp, [\n"
				"  { pos: (0, 0, 0), rot: (0, 0, 0) },\n"
				"  { pos: (4, 0, 0), rot: (0, 90, 0), scale: (1, 1.5, 1), color: \"#ffddaa\" },\n"
				"  { pos: (0, 0, 5), rot: (0, 180, 0) },\n"
				"])\n";

			lang::EvalResult res = ev.eval(script);
			assert(res.ok, "Group prototype eval failed: %s", res.error);
			res.free();

			GlbExportStats st = glb::export_glb(&ev.scene, grp_glb)!!;
			// N = 3 logical placements, K = 3 leaves -> stats.instances == N (3), NOT K * N (9).
			test::eq(st.instances, (sz)3);
			test::eq(st.meshes, (sz)3);
			test::eq(st.nodes, (sz)4); // 1 parent + 3 child instanced leaf nodes

			gltf::GltfStream stream = gltf::open(grp_glb, &tracker)!!;
			defer stream.close();
			stream.load_all_buffers()!!;

			test::eq(stream.gltf.meshes.len(), (sz)3);
			test::eq(stream.gltf.nodes.len(), (sz)4);

			gltf::Node* parent = kiln_gpu_instancing_helpers::find_node(&stream.gltf, "lamps");
			assert(parent != null, "Missing parent lamps node");
			test::eq(parent.mesh, -1);
			test::eq(parent.children.len(), (sz)3);

			gltf::Node* c0 = &stream.gltf.nodes[parent.children[0]];
			gltf::Node* c1 = &stream.gltf.nodes[parent.children[1]];
			gltf::Node* c2 = &stream.gltf.nodes[parent.children[2]];
			test::eq(c0.name, "post");
			test::eq(c1.name, "arm");
			test::eq(c2.name, "shade");
			test::ge(c0.mesh, 0);
			test::ge(c1.mesh, 0);
			test::ge(c2.mesh, 0);
			test::ne(c0.mesh, c1.mesh);
			test::ne(c1.mesh, c2.mesh);

			// All sibling leaves share identical instance attribute accessor indices.
			String[4] attr_keys = { "TRANSLATION", "ROTATION", "SCALE", "_COLOR_0" };
			foreach (k : attr_keys)
			{
				sz idx0 = c0.attributes[k]!!;
				sz idx1 = c1.attributes[k]!!;
				sz idx2 = c2.attributes[k]!!;
				test::eq(idx1, idx0);
				test::eq(idx2, idx0);
			}

			// Child leaf local transforms and instance TRS combine cleanly in exported GLB.
			Aabb3d post_aabb = kiln_gpu_instancing_helpers::compute_instanced_node_world_aabb(&stream, c0);
			test::eq_approx(post_aabb.min.y, 0.0, delta: 1e-5);
			test::eq_approx(post_aabb.max.y, 3.0, delta: 1e-5);
			Aabb3d arm_aabb = kiln_gpu_instancing_helpers::compute_instanced_node_world_aabb(&stream, c1);
			test::eq_approx(arm_aabb.max.y, 1.99 * 1.5, delta: 1e-4);
		}
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

// ============================================================================
// 4. Quantization, KTX2, colliders, LODs, animations, and --merge
// ============================================================================

fn void test_gpu_instancing_quantize_ktx2_collider_lods_merge()
{
	String q_raw_glb = "/tmp/kiln_w4b_q_raw.glb";
	String q_quant_glb = "/tmp/kiln_w4b_q_quant.glb";
	String ktx_smart_glb = "/tmp/kiln_w4b_ktx_smart.glb";
	String ktx_uastc_glb = "/tmp/kiln_w4b_ktx_uastc.glb";
	String full_feat_glb = "/tmp/kiln_w4b_col_lods_anim.glb";
	String merge_mix_glb = "/tmp/kiln_w4b_merge_mixed.glb";
	String merge_only_glb = "/tmp/kiln_w4b_merge_inst_only.glb";
	defer (void)file::delete(q_raw_glb);
	defer (void)file::delete(q_quant_glb);
	defer (void)file::delete(ktx_smart_glb);
	defer (void)file::delete(ktx_uastc_glb);
	defer (void)file::delete(full_feat_glb);
	defer (void)file::delete(merge_mix_glb);
	defer (void)file::delete(merge_only_glb);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		// 4a. --quantize on instanced mesh with non-zero pivot, rotations, and non-uniform scales.
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			String script =
				"_crate = box(0.9, 1.4, 0.7) | move(0.4, 0.7, -0.3) | pivot(\"center\")\n"
				"crates = instances(_crate, [\n"
				"  { pos: (1.5, 0.2, -2.0), rot: (15, 90, -25), scale: (1.5, 0.6, 2.0) },\n"
				"  { pos: (-2.0, 1.0, 3.0), rot: (0, -45, 30), scale: (0.8, 1.7, 1.2) },\n"
				"]) | move(0.5, -0.25, 1.0) | rot(0, 30, 0) | scale(1.2, 0.9, 1.1)\n";

			lang::EvalResult res = ev.eval(script);
			assert(res.ok, "Quantize inst eval failed: %s", res.error);
			res.free();

			(void)glb::export_glb(&ev.scene, q_raw_glb)!!;
			(void)glb::export_glb(&ev.scene, q_quant_glb, { .quantize = true })!!;

			Object* q_json = kiln_gpu_instancing_helpers::parse_glb_json(q_quant_glb, &tracker);
			defer q_json.free();
			assert(kiln_gpu_instancing_helpers::json_array_has_string(
				q_json, "extensionsUsed", "KHR_mesh_quantization"),
				"Expected KHR_mesh_quantization in extensionsUsed");
			assert(kiln_gpu_instancing_helpers::json_array_has_string(
				q_json, "extensionsRequired", "KHR_mesh_quantization"),
				"Expected KHR_mesh_quantization in extensionsRequired");
			assert(kiln_gpu_instancing_helpers::json_array_has_string(
				q_json, "extensionsUsed", gltf::MESH_GPU_INSTANCING_EXTENSION),
				"Expected EXT_mesh_gpu_instancing in extensionsUsed");

			gltf::GltfStream s_raw = gltf::open(q_raw_glb, &tracker)!!;
			defer s_raw.close();
			s_raw.load_all_buffers()!!;

			gltf::GltfStream s_q = gltf::open(q_quant_glb, &tracker)!!;
			defer s_q.close();
			s_q.load_all_buffers()!!;

			gltf::Node* n_raw = kiln_gpu_instancing_helpers::find_node(&s_raw.gltf, "crates");
			gltf::Node* n_q = kiln_gpu_instancing_helpers::find_node(&s_q.gltf, "crates");
			assert(n_raw != null && n_q != null, "Missing crates node");

			gltf::Primitive prim_raw = s_raw.gltf.meshes[n_raw.mesh].primitives[0];
			gltf::Primitive prim_q = s_q.gltf.meshes[n_q.mesh].primitives[0];
			sz pos_raw_idx = prim_raw.attributes["POSITION"]!!;
			sz pos_q_idx = prim_q.attributes["POSITION"]!!;
			gltf::Accessor pos_raw_acc = s_raw.gltf.accessors[pos_raw_idx];
			gltf::Accessor pos_q_acc = s_q.gltf.accessors[pos_q_idx];

			test::eq(pos_q_acc.data_type, gltf::DataType.SHORT);
			test::eq(pos_q_acc.normalize, true);
			test::eq(s_q.gltf.bufferViews[pos_q_acc.view].byteStride, 8u);
			test::eq(pos_q_acc.count, pos_raw_acc.count);

			Mat4d raw_node_w = kiln_gpu_instancing_helpers::gltf_node_world_matrix(n_raw);
			Mat4d q_node_w = kiln_gpu_instancing_helpers::gltf_node_world_matrix(n_q);
			double max_err = 0.0;
			for (sz ii = 0; ii < 2; ii++)
			{
				Mat4d raw_m = raw_node_w.mul(kiln_gpu_instancing_helpers::gltf_instance_matrix(&s_raw, n_raw, ii));
				Mat4d q_m = q_node_w.mul(kiln_gpu_instancing_helpers::gltf_instance_matrix(&s_q, n_q, ii));
				for (sz vi = 0; vi < (sz)pos_raw_acc.count; vi++)
				{
					Vec3d wp_raw = raw_m.mul_point(kiln_gpu_instancing_helpers::read_acc_vec3(&s_raw, pos_raw_idx, vi));
					kiln_gpu_instancing_helpers::PackedI16Vec3 qp = s_q.@cast_buffer(
						pos_q_acc, vi, kiln_gpu_instancing_helpers::PackedI16Vec3);
					Vec3d q_norm = {
						math::max((double)qp.x / 32767.0, -1.0),
						math::max((double)qp.y / 32767.0, -1.0),
						math::max((double)qp.z / 32767.0, -1.0),
					};
					Vec3d wp_q = q_m.mul_point(q_norm);
					Vec3d diff = wp_q - wp_raw;
					double err = math::max(math::abs(diff.x), math::max(math::abs(diff.y), math::abs(diff.z)));
					if (err > max_err) max_err = err;
				}
			}
			test::lt(max_err, 1e-3);
		}

		// 4b. Baked --textures ktx2 / KTX2_UASTC with tileable=true material on instanced meshes.
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			String script =
				"material tile_stone = pbr(\n"
				"  color=fbm(4, 2) | gradient([(0.0, \"#405060\"), (1.0, \"#b0c0d0\")]),\n"
				"  rough=0.6,\n"
				"  bump=0.2 * fbm(4, 2),\n"
				"  tileable=true\n"
				")\n"
				"_block = box(0.8, 1.6, 0.8) | ground() | mat(tile_stone)\n"
				"row_a = instances(_block, [(0, 0, 0), (2, 0, 0)])\n"
				"row_b = instances(_block, [{ pos: (0, 0, 3), rot: (0, 45, 0), color: \"#ffaa66\" }])\n";

			lang::EvalResult res = ev.eval(script);
			assert(res.ok, "KTX2 inst eval failed: %s", res.error);
			res.free();

			tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
				.bake = { .res = 32, .ao_samples = 4, .threads = 1 },
				.synth = { .threads = 1 },
			}, null, &tracker)!!;
			defer baked.free();

			GlbExportStats st_smart = glb::export_glb(&ev.scene, ktx_smart_glb, {
				.baked = &baked,
				.texture_format = KTX2,
			})!!;
			test::eq(st_smart.meshes, (sz)1);
			test::eq(st_smart.instances, (sz)3);

			GlbExportStats st_uastc = glb::export_glb(&ev.scene, ktx_uastc_glb, {
				.baked = &baked,
				.texture_format = KTX2_UASTC,
			})!!;
			test::eq(st_uastc.meshes, (sz)1);
			test::eq(st_uastc.instances, (sz)3);

			String[2] ktx_paths = { ktx_smart_glb, ktx_uastc_glb };
			foreach (ki, kp : ktx_paths)
			{
				Object* kjson = kiln_gpu_instancing_helpers::parse_glb_json(kp, &tracker);
				defer kjson.free();
				assert(kiln_gpu_instancing_helpers::json_array_has_string(
					kjson, "extensionsUsed", gltf::MESH_GPU_INSTANCING_EXTENSION),
					"Missing EXT_mesh_gpu_instancing in KTX2 GLB");
				assert(kiln_gpu_instancing_helpers::json_array_has_string(
					kjson, "extensionsUsed", gltf::TEXTURE_BASISU_EXTENSION),
					"Missing KHR_texture_basisu in KTX2 GLB");

				gltf::GltfStream kstream = gltf::open(kp, &tracker)!!;
				defer kstream.close();
				kstream.load_all_images()!!;
				test::eq(kstream.gltf.meshes.len(), (sz)1);
				test::gt(kstream.gltf.images.len(), (sz)0);
				for (uint ii = 0; ii < (uint)kstream.gltf.images.len(); ii++)
				{
					test::eq(kstream.gltf.images[ii].mimeType, gltf::ImageType.IMAGE_KTX2);
					basis::Info binfo = basis::info(kstream.get_image_data(ii)!!)!!;
					test::eq(binfo.width, 32u);
					test::eq(binfo.height, 32u);
					if (ki == 1) test::eq(binfo.uastc, true);
				}
			}
		}

		// 4c. collider("box") + extras(kind="prop") + --lods 2 + node anim on an instanced node.
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			String script =
				"_prop = box(0.8, 1.2, 0.8) | bevel(all, 0.08, segs=2) | collider(\"box\")\n"
				"props = instances(_prop, [(0, 0, 0), (3, 0, 0)]) | extras(kind=\"prop\") | anim(spin(axis=y, duration=2.0))\n";

			lang::EvalResult res = ev.eval(script);
			assert(res.ok, "Collider/LOD/anim inst eval failed: %s", res.error);
			res.free();

			GlbExportStats st = glb::export_glb(&ev.scene, full_feat_glb, { .lods = 2, .lod_ratio = 0.5 })!!;
			test::eq(st.colliders, (sz)1);
			test::eq(st.animations, (sz)1);
			test::eq(st.instances, (sz)2);
			test::eq(st.meshes, (sz)2);

			Object* fjson = kiln_gpu_instancing_helpers::parse_glb_json(full_feat_glb, &tracker);
			defer fjson.free();
			assert(kiln_gpu_instancing_helpers::json_array_has_string(
				fjson, "extensionsUsed", gltf::MESH_GPU_INSTANCING_EXTENSION),
				"Expected EXT_mesh_gpu_instancing");
			assert(kiln_gpu_instancing_helpers::json_array_has_string(
				fjson, "extensionsUsed", gltf::RIGID_BODIES_EXTENSION),
				"Expected KHR_physics_rigid_bodies");
			assert(kiln_gpu_instancing_helpers::json_array_has_string(
				fjson, "extensionsUsed", gltf::IMPLICIT_SHAPES_EXTENSION),
				"Expected KHR_implicit_shapes");

			gltf::GltfStream stream = gltf::open(full_feat_glb, &tracker)!!;
			defer stream.close();
			stream.load_all_buffers()!!;

			gltf::Node* parent = kiln_gpu_instancing_helpers::find_node(&stream.gltf, "props");
			gltf::Node* lod0 = kiln_gpu_instancing_helpers::find_node(&stream.gltf, "props_LOD0");
			gltf::Node* lod1 = kiln_gpu_instancing_helpers::find_node(&stream.gltf, "props_LOD1");
			assert(parent != null && lod0 != null && lod1 != null, "Missing props / LOD nodes");

			test::eq(parent.mesh, -1);
			test::eq(parent.extras["kind"]!!, "prop");
			test::eq(parent.children.len(), (sz)2);

			test::eq(@ok(lod0.attributes["TRANSLATION"]), true);
			test::eq(@ok(lod1.attributes["TRANSLATION"]), true);
			test::eq(stream.gltf.accessors[lod0.attributes["TRANSLATION"]!!].count, 2u);
			test::eq(stream.gltf.accessors[lod1.attributes["TRANSLATION"]!!].count, 2u);

			test::eq(lod0.has_collider(), true);
			test::eq(stream.gltf.colliders.len(), (sz)1);
			test::eq(stream.gltf.shapes.len(), (sz)1);
			test::eq(stream.gltf.shapes[0].type, gltf::ShapeType.BOX);

			test::eq(stream.gltf.animations.len(), (sz)1);
			test::eq(stream.gltf.animations[0].channels.len(), (sz)1);
			test::eq(stream.gltf.animations[0].channels[0].target.node, parent.index);
			test::eq(stream.gltf.animations[0].channels[0].target.path, gltf::AnimationProperty.ROTATION);
		}

		// 4d. --merge (merge_all = true) on mixed scene and instanced-only scene.
		{
			// Mixed scene.
			lang::Evaluator ev_mix;
			ev_mix.init(&tracker);
			defer ev_mix.free();

			lang::EvalResult r_mix = ev_mix.eval(
				"floor = box(8, 0.2, 8) | ground()\n"
				"curb = box(8, 0.4, 0.3) | move(0, 0, 4) | ground()\n"
				"_post = box(0.3, 1.2, 0.3) | ground()\n"
				"posts = instances(_post, [(0, 0, 0), (2, 0, 0), (4, 0, 0)])\n"
			);
			assert(r_mix.ok, "Merge mixed eval failed: %s", r_mix.error);
			r_mix.free();

			List {String} mix_warnings;
			mix_warnings.init(&tracker);
			defer
			{
				foreach (w : mix_warnings) alloc::free(&tracker, w);
				mix_warnings.free();
			}
			GlbExportStats st_mix = glb::export_glb(&ev_mix.scene, merge_mix_glb, {
				.merge_all = true,
				.warnings_out = &mix_warnings,
			})!!;
			test::eq(st_mix.meshes, (sz)2);
			test::eq(st_mix.nodes, (sz)2);
			test::eq(st_mix.instances, (sz)3);
			test::eq(mix_warnings.len(), (sz)1);
			assert(mix_warnings[0].contains("EXT_mesh_gpu_instancing") && mix_warnings[0].contains("preserved 1"),
				"Unexpected merge warning: %s", mix_warnings[0]);

			gltf::GltfStream smix = gltf::open(merge_mix_glb, &tracker)!!;
			defer smix.close();
			test::eq(smix.gltf.nodes.len(), (sz)2);
			gltf::Node* posts_mix = kiln_gpu_instancing_helpers::find_node(&smix.gltf, "posts");
			assert(posts_mix != null && @ok(posts_mix.attributes["TRANSLATION"]),
				"Mixed --merge must preserve posts as EXT_mesh_gpu_instancing");

			// Instanced-only scene.
			lang::Evaluator ev_only;
			ev_only.init(&tracker);
			defer ev_only.free();

			lang::EvalResult r_only = ev_only.eval(
				"_post = box(0.3, 1.2, 0.3) | ground()\n"
				"posts = instances(_post, [(0, 0, 0), (2, 0, 0)])\n"
			);
			assert(r_only.ok, "Merge inst-only eval failed: %s", r_only.error);
			r_only.free();

			List {String} only_warnings;
			only_warnings.init(&tracker);
			defer
			{
				foreach (w : only_warnings) alloc::free(&tracker, w);
				only_warnings.free();
			}
			GlbExportStats st_only = glb::export_glb(&ev_only.scene, merge_only_glb, {
				.merge_all = true,
				.warnings_out = &only_warnings,
			})!!;
			test::eq(st_only.meshes, (sz)1);
			test::eq(st_only.nodes, (sz)1);
			test::eq(st_only.instances, (sz)2);
			test::eq(only_warnings.len(), (sz)1);
			assert(only_warnings[0].contains("EXT_mesh_gpu_instancing") && only_warnings[0].contains("preserved 1"),
				"Unexpected inst-only merge warning: %s", only_warnings[0]);

			gltf::GltfStream sonly = gltf::open(merge_only_glb, &tracker)!!;
			defer sonly.close();
			test::eq(sonly.gltf.nodes.len(), (sz)1);
			gltf::Node* posts_only = kiln_gpu_instancing_helpers::find_node(&sonly.gltf, "posts");
			assert(posts_only != null && @ok(posts_only.attributes["TRANSLATION"]),
				"Instanced-only --merge must preserve posts as EXT_mesh_gpu_instancing");
		}
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

// ============================================================================
// 5. Preview rendering (_COLOR_0 tinting + --focus) and format_inspect_json
// ============================================================================

fn void test_gpu_instancing_preview_and_inspect()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		// 5a. Unbaked and baked preview with _COLOR_0 tinting.
		{
			lang::Evaluator ev_white;
			ev_white.init(&tracker);
			defer ev_white.free();

			lang::EvalResult rw = ev_white.eval(
				"material m_tile = pbr(color=fbm(4, 2) | gradient([(0.0, \"#cccccc\"), (1.0, \"#ffffff\")]), rough=0.6, tileable=true)\n"
				"_box = box(1.2, 1.2, 1.2) | mat(m_tile)\n"
				"boxes = instances(_box, [{ pos: (-0.8, 0, 0) }, { pos: (0.8, 0, 0) }])\n"
			);
			assert(rw.ok, "Preview white eval failed: %s", rw.error);
			rw.free();

			lang::Evaluator ev_red;
			ev_red.init(&tracker);
			defer ev_red.free();

			lang::EvalResult rr = ev_red.eval(
				"material m_tile = pbr(color=fbm(4, 2) | gradient([(0.0, \"#cccccc\"), (1.0, \"#ffffff\")]), rough=0.6, tileable=true)\n"
				"_box = box(1.2, 1.2, 1.2) | mat(m_tile)\n"
				"boxes = instances(_box, [{ pos: (-0.8, 0, 0), color: \"#ff2020\" }, { pos: (0.8, 0, 0), color: \"#ff2020\" }])\n"
			);
			assert(rr.ok, "Preview red eval failed: %s", rr.error);
			rr.free();

			// Unbaked comparison.
			image::Image u_white = preview::render_scene_image(
				&ev_white.scene, { .view = FRONT, .width = 128, .height = 128 }, &tracker)!!;
			defer u_white.free();
			image::Image u_red = preview::render_scene_image(
				&ev_red.scene, { .view = FRONT, .width = 128, .height = 128 }, &tracker)!!;
			defer u_red.free();

			double uw_r;
			double uw_g;
			double uw_b;
			sz uw_cnt;
			double ur_r;
			double ur_g;
			double ur_b;
			sz ur_cnt;
			kiln_gpu_instancing_helpers::measure_fg_disk_rgb(&u_white, 56, &uw_r, &uw_g, &uw_b, &uw_cnt);
			kiln_gpu_instancing_helpers::measure_fg_disk_rgb(&u_red, 56, &ur_r, &ur_g, &ur_b, &ur_cnt);
			test::gt(uw_cnt, (sz)500);
			test::gt(ur_cnt, (sz)500);
			test::gt(kiln_gpu_instancing_helpers::count_diff_pixels(&u_white, &u_red, 8), (sz)500);
			test::gt(ur_r - ur_b, uw_r - uw_b + 30.0);

			// Baked comparison.
			tex::BakedScene b_white = tex::bake_scene(&ev_white.scene, &ev_white.tex_programs, {
				.bake = { .res = 32, .ao_samples = 4, .threads = 1 },
				.synth = { .threads = 1 },
			}, null, &tracker)!!;
			defer b_white.free();

			tex::BakedScene b_red = tex::bake_scene(&ev_red.scene, &ev_red.tex_programs, {
				.bake = { .res = 32, .ao_samples = 4, .threads = 1 },
				.synth = { .threads = 1 },
			}, null, &tracker)!!;
			defer b_red.free();

			image::Image bw_img = preview::render_scene_image(
				&ev_white.scene, { .view = FRONT, .width = 128, .height = 128, .baked = &b_white }, &tracker)!!;
			defer bw_img.free();
			image::Image br_img = preview::render_scene_image(
				&ev_red.scene, { .view = FRONT, .width = 128, .height = 128, .baked = &b_red }, &tracker)!!;
			defer br_img.free();

			double bw_r;
			double bw_g;
			double bw_b;
			sz bw_cnt;
			double br_r;
			double br_g;
			double br_b;
			sz br_cnt;
			kiln_gpu_instancing_helpers::measure_fg_disk_rgb(&bw_img, 56, &bw_r, &bw_g, &bw_b, &bw_cnt);
			kiln_gpu_instancing_helpers::measure_fg_disk_rgb(&br_img, 56, &br_r, &br_g, &br_b, &br_cnt);
			test::gt(bw_cnt, (sz)500);
			test::gt(br_cnt, (sz)500);
			test::gt(kiln_gpu_instancing_helpers::count_diff_pixels(&bw_img, &br_img, 8), (sz)500);
			test::gt(br_r - br_b, bw_r - bw_b + 30.0);
		}

		// 5b. --focus <inst_name> and server::format_inspect_json.
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			String script =
				"floor = box(40, 0.2, 40) | ground()\n"
				"_crate = box(1.2, 1.2, 1.2) | ground() | mat(color=\"#e07020\")\n"
				"crates = instances(_crate, [(12, 0, 0), (13.4, 0, 0), (14.8, 0, 0)])\n";

			lang::EvalResult res = ev.eval(script);
			assert(res.ok, "Focus/inspect eval failed: %s", res.error);
			res.free();

			image::Image full_img = preview::render_scene_image(
				&ev.scene, { .view = FRONT, .width = 128, .height = 128 }, &tracker)!!;
			defer full_img.free();

			image::Image focus_img = preview::render_scene_image(
				&ev.scene, { .view = FRONT, .width = 128, .height = 128, .focus = "crates" }, &tracker)!!;
			defer focus_img.free();

			test::gt(kiln_gpu_instancing_helpers::count_diff_pixels(&full_img, &focus_img, 8), (sz)500);
			double fc_r;
			double fc_g;
			double fc_b;
			sz fc_cnt;
			kiln_gpu_instancing_helpers::measure_fg_disk_rgb(&focus_img, 12, &fc_r, &fc_g, &fc_b, &fc_cnt);
			test::gt(fc_cnt, (sz)100);
			test::gt(fc_r, fc_b);

			test::@error(
				preview::render_scene_image(&ev.scene, { .view = FRONT, .focus = "missing_inst" }, &tracker),
				preview::RENDER_INVALID_FOCUS
			);

			// format_inspect_json includes instanced geometry bounds.
			String insp_all = server::format_inspect_json(&ev.scene, "", true, &tracker, &ev.tex_programs);
			defer alloc::free(&tracker, insp_all);
			Object* parsed_all = json::parse(&tracker, insp_all)!!;
			defer parsed_all.free();

			Object* parts_arr = parsed_all.get("parts")!!;
			test::eq(parts_arr.get_len(), (sz)2);

			bool found_crates = false;
			for (sz i = 0; i < parts_arr.get_len(); i++)
			{
				Object* po = parts_arr.get_at(i);
				if (po.get_string("name")!! == "crates")
				{
					found_crates = true;
					Object* pmin = po.get("min")!!;
					Object* pmax = po.get("max")!!;
					Object* psize = po.get("size")!!;
					test::eq_approx(pmin.get_float_at(0)!!, -0.6, delta: 1e-4);
					test::eq_approx(pmin.get_float_at(1)!!, 0.0, delta: 1e-4);
					test::eq_approx(pmax.get_float_at(0)!!, 0.6, delta: 1e-4);
					test::eq_approx(pmax.get_float_at(1)!!, 1.2, delta: 1e-4);
					test::eq_approx(psize.get_float_at(0)!!, 1.2, delta: 1e-4);
					test::eq_approx(psize.get_float_at(1)!!, 1.2, delta: 1e-4);
				}
			}
			assert(found_crates, "Expected crates in format_inspect_json parts array");

			String insp_one = server::format_inspect_json(&ev.scene, "crates", true, &tracker, &ev.tex_programs);
			defer alloc::free(&tracker, insp_one);
			Object* parsed_one = json::parse(&tracker, insp_one)!!;
			defer parsed_one.free();
			test::eq(parsed_one.get("parts")!!.get_len(), (sz)1);
			test::eq(parsed_one.get("parts")!!.get_at(0).get_string("name")!!, "crates");
		}
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
