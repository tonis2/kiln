<*
 Lossless in-place animation patcher for binary glTF 2.0 (`.glb`) files.

 Replaces or appends skeletal animation clips from a `kiln` `SceneSkeleton` into an existing
 `.glb` while preserving all meshes, morph targets, skins, joint ordering, materials, embedded
 images, extensions (such as `KHR_physics_rigid_bodies`), and unrelated animations.
*>
module kiln::glb;

import gltf;
import kiln::kmath;
import kiln::mesh;
import kiln::sandbox;
import libc;
import std::collections::list;
import std::collections::map;
import std::collections::object;
import std::encoding::json;
import std::io;
import std::io::file;
import std::io::path;
import std::math;
import std::math::matrix;
import std::math::quaternion;
import std::sort;

excuse
	PATCH_INVALID_GLB,
	PATCH_NO_SKIN,
	PATCH_SKELETON_MISSING,
	PATCH_NO_CLIPS,
	PATCH_JOINT_MISMATCH,
	PATCH_BAD_JSON,
	PATCH_IO_FAILED;

const uint GLB_PATCH_MAGIC @local = 0x46546C67;      // "glTF"
const uint GLB_PATCH_MOVEFILE_REPLACE_EXISTING @feat(WIN32) @local = 0x1;
extern fn int glb_patch_move_file_ex_w(WString existing_file, WString new_file, uint flags) @cname("MoveFileExW") @feat(WIN32) @local;
const uint GLB_PATCH_CHUNK_JSON @local = 0x4E4F534A; // "JSON"
const uint GLB_PATCH_CHUNK_BIN @local = 0x004E4942;  // "BIN\0"

<* Summary statistics returned by `patch_glb_animations` and `patch_glb_animation_bytes`. *>
struct GlbPatchAnimsStats
{
	sz clips_patched;
	sz joints_matched;
	sz total_joints;
	sz channels_written;
	sz bytes_written;
}

struct PatchTrack @local
{
	sz tgt_joint;
	mesh::AnimChannel ch;
	float track_dur;
	bool loop;
	float delay;
}

struct BuiltPatchClip @local
{
	String name;
	float[] times;
	Vec3[] translations;   // [samples * total_joints]
	Quaternionf[] rotations; // [samples * total_joints]
	sz samples;
}

fn uint read_u32_le(char[] data, sz off) @local
{
	return (uint)data[off]
		| ((uint)data[off + 1] << 8)
		| ((uint)data[off + 2] << 16)
		| ((uint)data[off + 3] << 24);
}

fn void append_u32_le(List {char}* out, uint v) @local
{
	out.push((char)(v & 0xFF));
	out.push((char)((v >> 8) & 0xFF));
	out.push((char)((v >> 16) & 0xFF));
	out.push((char)((v >> 24) & 0xFF));
}

fn void append_f32_le(List {char}* out, float v) @local
{
	uint bits = bitcast(v, uint);
	append_u32_le(out, bits);
}

fn void pad_buf_4(List {char}* out, char fill) @local
{
	while (out.len() % 4 != 0) out.push(fill);
}

fn Object* clone_json_object(Object* obj) @local
{
	if (obj == null || obj.type == void*) return object::new_null();
	if (obj.type == void) return object::new_obj(tmem);
	if (obj.type == String) return object::new_string(tmem, obj.s);
	if (obj.type == bool) return object::new_bool(obj.b);
	if (obj.is_array())
	{
		sz n = obj.get_len();
		Object* copy = object::new_array(tmem);
		for (sz i = 0; i < n; i++)
		{
			copy.push_object(clone_json_object(obj.get_at(i)));
		}
		return copy;
	}
	if (obj.is_map())
	{
		Object* copy = object::new_obj(tmem);
		foreach (key : obj.map.keys(tmem))
		{
			Object* child = obj.map.get(key) ?? null;
			copy.set(key, clone_json_object(child));
		}
		return copy;
	}
	switch (obj.type.kind)
	{
		case SIGNED_INT:
		case UNSIGNED_INT:
		case ENUM:
			return object::new_int(tmem, (int128)obj.i);
		case FLOAT:
			return object::new_float(tmem, obj.f);
		default:
			return object::new_null();
	}
}

fn void append_json_object(DString* out, Object* obj) @local
{
	if (obj == null || obj.type == void*)
	{
		out.append_string("null");
		return;
	}
	if (obj.type == void)
	{
		out.append_string("{}");
		return;
	}
	if (obj.type == String)
	{
		append_vfx_json_string(out, obj.s);
		return;
	}
	if (obj.type == bool)
	{
		out.append_string(obj.b ? "true" : "false");
		return;
	}
	if (obj.is_array())
	{
		sz n = obj.get_len();
		out.append_char('[');
		for (sz i = 0; i < n; i++)
		{
			if (i > 0) out.append_char(',');
			append_json_object(out, obj.get_at(i));
		}
		out.append_char(']');
		return;
	}
	if (obj.is_map())
	{
		String[] keys = obj.map.keys(tmem);
		out.append_char('{');
		foreach (i, key : keys)
		{
			if (i > 0) out.append_char(',');
			append_vfx_json_string(out, key);
			out.append_char(':');
			Object* child = obj.map.get(key) ?? null;
			append_json_object(out, child);
		}
		out.append_char('}');
		return;
	}
	switch (obj.type.kind)
	{
		case SIGNED_INT:
			out.appendf("%d", (int128)obj.i);
		case UNSIGNED_INT:
			out.appendf("%d", (uint128)obj.i);
		case FLOAT:
			double f = math::is_finite(obj.f) ? (obj.f == 0.0 ? 0.0 : obj.f) : 0.0;
			out.appendf("%.9g", f);
		case ENUM:
			out.appendf("%d", (int128)obj.i);
		default:
			out.append_string("null");
	}
}

fn void mark_acc_idx(Object* obj, String key, HashMap {sz, bool}* used_acc) @local
{
	if (obj == null || !obj.has_key(key)) return;
	if (try idx = obj.get_int(key))
	{
		if (idx >= 0) (*used_acc)[(sz)idx] = true;
	}
}

fn void remap_acc_idx(Object* obj, String key, HashMap {sz, sz}* acc_remap) @local
{
	if (obj == null || !obj.has_key(key)) return;
	if (try idx = obj.get_int(key))
	{
		if (idx >= 0)
		{
			if (try mapped = (*acc_remap)[(sz)idx])
			{
				obj.set(key, object::new_int(tmem, (int128)mapped));
			}
		}
	}
}

fn void remap_bv_idx(Object* obj, String key, HashMap {sz, sz}* bv_remap) @local
{
	if (obj == null || !obj.has_key(key)) return;
	if (try idx = obj.get_int(key))
	{
		if (idx >= 0)
		{
			if (try mapped = (*bv_remap)[(sz)idx])
			{
				obj.set(key, object::new_int(tmem, (int128)mapped));
			}
		}
	}
}

fn void compute_patch_node_fk(
	gltf::GltfStream* stream,
	uint ni,
	Vec3 p_pos,
	Vec3 p_scl,
	Quaternionf p_rot,
	Vec3[] out_pos,
	bool[] visited) @local
{
	if (visited[ni]) return;
	visited[ni] = true;
	gltf::Node* node = stream.gltf.nodes.get_ref((sz)ni);

	Vec3 t = node.translation;
	Quaternionf r = node.rotation.normalize();
	Vec3 s = node.scale;

	Matrix4f ident = matrix::IDENTITY4;
	bool is_id = true;
	for (usz i = 0; i < 16; i++)
	{
		if (node.matrix.m[i] != ident.m[i]) { is_id = false; break; }
	}
	if (!is_id)
	{
		Matrix4f m = node.matrix;
		Vec3 x = { m.m[0], m.m[1], m.m[2] };
		Vec3 y = { m.m[4], m.m[5], m.m[6] };
		Vec3 z = { m.m[8], m.m[9], m.m[10] };
		s = { x.length(), y.length(), z.length() };
		if (x.dot(y.cross(z)) < 0) s.x = -s.x;
		x = math::abs(s.x) > 1.0e-9f ? x / s.x : (Vec3){ 1, 0, 0 };
		y = s.y > 1.0e-9f ? y / s.y : (Vec3){ 0, 1, 0 };
		z = s.z > 1.0e-9f ? z / s.z : (Vec3){ 0, 0, 1 };
		float trace = x.x + y.y + z.z;
		if (trace > 0.0f)
		{
			float k = math::sqrt(trace + 1.0f) * 2.0f;
			r = ((Quaternionf){ .v = { (y.z - z.y) / k, (z.x - x.z) / k, (x.y - y.x) / k, 0.25f * k } }).normalize();
		}
		else if (x.x > y.y && x.x > z.z)
		{
			float k = math::sqrt(1.0f + x.x - y.y - z.z) * 2.0f;
			r = ((Quaternionf){ .v = { 0.25f * k, (y.x + x.y) / k, (z.x + x.z) / k, (y.z - z.y) / k } }).normalize();
		}
		else if (y.y > z.z)
		{
			float k = math::sqrt(1.0f + y.y - x.x - z.z) * 2.0f;
			r = ((Quaternionf){ .v = { (y.x + x.y) / k, 0.25f * k, (z.y + y.z) / k, (z.x - x.z) / k } }).normalize();
		}
		else
		{
			float k = math::sqrt(1.0f + z.z - x.x - y.y) * 2.0f;
			r = ((Quaternionf){ .v = { (z.x + x.z) / k, (z.y + y.z) / k, 0.25f * k, (x.y - y.x) / k } }).normalize();
		}
		t = { m.m[12], m.m[13], m.m[14] };
	}

	Vec3 w_pos = p_pos + p_rot.rotate_vec3(p_scl * t);
	Quaternionf w_rot = p_rot.mul(r).normalize();
	Vec3 w_scl = p_scl * s;
	out_pos[ni] = w_pos;
	foreach (uint ch : node.children)
	{
		compute_patch_node_fk(stream, ch, w_pos, w_scl, w_rot, out_pos, visited);
	}
}

fn sz append_scalar_acc(List {char}* buf, Object* bvs, Object* accs, float[] vals) @local
{
	pad_buf_4(buf, 0);
	sz off = buf.len();
	float min_v = vals[0];
	float max_v = vals[0];
	foreach (float v : vals)
	{
		if (v < min_v) min_v = v;
		if (v > max_v) max_v = v;
		append_f32_le(buf, v);
	}
	sz bv_idx = bvs.get_len();
	Object* bv = object::new_obj(tmem);
	bv.set("buffer", object::new_int(tmem, 0));
	bv.set("byteOffset", object::new_int(tmem, (int128)off));
	bv.set("byteLength", object::new_int(tmem, (int128)(vals.len * 4)));
	bvs.push_object(bv);

	sz acc_idx = accs.get_len();
	Object* acc = object::new_obj(tmem);
	acc.set("bufferView", object::new_int(tmem, (int128)bv_idx));
	acc.set("componentType", object::new_int(tmem, 5126));
	acc.set("count", object::new_int(tmem, (int128)vals.len));
	acc.set("type", object::new_string(tmem, "SCALAR"));
	Object* min_a = object::new_array(tmem);
	min_a.push_object(object::new_float(tmem, (double)min_v));
	Object* max_a = object::new_array(tmem);
	max_a.push_object(object::new_float(tmem, (double)max_v));
	acc.set("min", min_a);
	acc.set("max", max_a);
	accs.push_object(acc);
	return acc_idx;
}

fn sz append_vec3_acc(List {char}* buf, Object* bvs, Object* accs, Vec3[] vals, sz start, sz stride, sz count) @local
{
	pad_buf_4(buf, 0);
	sz off = buf.len();
	Vec3 min_v = vals[start];
	Vec3 max_v = vals[start];
	for (sz s = 0; s < count; s++)
	{
		Vec3 v = vals[s * stride + start];
		if (v.x < min_v.x) min_v.x = v.x;
		if (v.y < min_v.y) min_v.y = v.y;
		if (v.z < min_v.z) min_v.z = v.z;
		if (v.x > max_v.x) max_v.x = v.x;
		if (v.y > max_v.y) max_v.y = v.y;
		if (v.z > max_v.z) max_v.z = v.z;
		append_f32_le(buf, v.x);
		append_f32_le(buf, v.y);
		append_f32_le(buf, v.z);
	}
	sz bv_idx = bvs.get_len();
	Object* bv = object::new_obj(tmem);
	bv.set("buffer", object::new_int(tmem, 0));
	bv.set("byteOffset", object::new_int(tmem, (int128)off));
	bv.set("byteLength", object::new_int(tmem, (int128)(count * 12)));
	bvs.push_object(bv);

	sz acc_idx = accs.get_len();
	Object* acc = object::new_obj(tmem);
	acc.set("bufferView", object::new_int(tmem, (int128)bv_idx));
	acc.set("componentType", object::new_int(tmem, 5126));
	acc.set("count", object::new_int(tmem, (int128)count));
	acc.set("type", object::new_string(tmem, "VEC3"));
	Object* min_a = object::new_array(tmem);
	min_a.push_object(object::new_float(tmem, (double)min_v.x));
	min_a.push_object(object::new_float(tmem, (double)min_v.y));
	min_a.push_object(object::new_float(tmem, (double)min_v.z));
	Object* max_a = object::new_array(tmem);
	max_a.push_object(object::new_float(tmem, (double)max_v.x));
	max_a.push_object(object::new_float(tmem, (double)max_v.y));
	max_a.push_object(object::new_float(tmem, (double)max_v.z));
	acc.set("min", min_a);
	acc.set("max", max_a);
	accs.push_object(acc);
	return acc_idx;
}

fn sz append_vec4_acc(List {char}* buf, Object* bvs, Object* accs, Quaternionf[] vals, sz start, sz stride, sz count) @local
{
	pad_buf_4(buf, 0);
	sz off = buf.len();
	for (sz s = 0; s < count; s++)
	{
		Quaternionf q = vals[s * stride + start];
		append_f32_le(buf, q.v.x);
		append_f32_le(buf, q.v.y);
		append_f32_le(buf, q.v.z);
		append_f32_le(buf, q.v.w);
	}
	sz bv_idx = bvs.get_len();
	Object* bv = object::new_obj(tmem);
	bv.set("buffer", object::new_int(tmem, 0));
	bv.set("byteOffset", object::new_int(tmem, (int128)off));
	bv.set("byteLength", object::new_int(tmem, (int128)(count * 16)));
	bvs.push_object(bv);

	sz acc_idx = accs.get_len();
	Object* acc = object::new_obj(tmem);
	acc.set("bufferView", object::new_int(tmem, (int128)bv_idx));
	acc.set("componentType", object::new_int(tmem, 5126));
	acc.set("count", object::new_int(tmem, (int128)count));
	acc.set("type", object::new_string(tmem, "VEC4"));
	accs.push_object(acc);
	return acc_idx;
}

<*
 Patch skeletal animation clips from `scene` into raw `.glb` bytes, returning newly allocated `.glb` bytes.

 Matches joints by name against the target's `skin[0].joints` order, converts `kiln`'s identity-rest poses
 into the target node rest basis, compacts the BIN buffer, and preserves all meshes, morph targets, skins,
 images, extensions, and unrelated animations.

 @param [&inout] scene : "Evaluated scene carrying at least one animated skeleton"
 @param [in] target_bytes : "Raw `.glb` v2 bytes to patch"
 @param target_name : "Label used for diagnostics when parsing `target_bytes`"
 @param [out] stats_out : "Optional summary stats written on success"
 @param [&inout] allocator : "Owner allocator for returned `.glb` bytes"
 @param skel_name : "Optional skeleton name (empty selects the first skeleton in `scene`)"

 @return "Owned patched `.glb` byte slice allocated from `allocator`"
 @return? PATCH_INVALID_GLB, PATCH_NO_SKIN, PATCH_SKELETON_MISSING, PATCH_NO_CLIPS, PATCH_JOINT_MISMATCH, PATCH_BAD_JSON
*>
fn char[]? patch_glb_animation_bytes(
	mesh::Scene* scene,
	char[] target_bytes,
	String target_name = "target.glb",
	GlbPatchAnimsStats* stats_out = null,
	Allocator allocator = mem,
	String skel_name = "") => @pool()
{
	if (target_bytes.len < 20) return PATCH_INVALID_GLB~;
	if (read_u32_le(target_bytes, 0) != GLB_PATCH_MAGIC || read_u32_le(target_bytes, 4) != 2)
	{
		return PATCH_INVALID_GLB~;
	}
	uint total_len = read_u32_le(target_bytes, 8);
	if ((sz)total_len > target_bytes.len) return PATCH_INVALID_GLB~;

	char[] json_chunk = {};
	char[] bin_chunk = {};
	sz cursor = 12;
	while (cursor + 8 <= (sz)total_len)
	{
		uint clen = read_u32_le(target_bytes, cursor);
		uint ctype = read_u32_le(target_bytes, cursor + 4);
		cursor += 8;
		if (cursor + (sz)clen > (sz)total_len) return PATCH_INVALID_GLB~;
		if (ctype == GLB_PATCH_CHUNK_JSON)
		{
			json_chunk = target_bytes[cursor : (sz)clen];
		}
		else if (ctype == GLB_PATCH_CHUNK_BIN)
		{
			bin_chunk = target_bytes[cursor : (sz)clen];
		}
		cursor += (sz)clen;
	}
	while (json_chunk.len > 0 && (json_chunk[^1] == 0 || json_chunk[^1] == ' ' || json_chunk[^1] == '\n' || json_chunk[^1] == '\r' || json_chunk[^1] == '\t'))
	{
		json_chunk = json_chunk[:json_chunk.len - 1];
	}
	if (json_chunk.len == 0) return PATCH_INVALID_GLB~;

	Object*? parsed = json::tparse((String)json_chunk);
	if (catch parsed) return PATCH_BAD_JSON~;
	Object* root = parsed;
	if (root == null || !root.is_map()) return PATCH_BAD_JSON~;

	gltf::GltfStream? opened = gltf::open_bytes(target_bytes, target_name, mem);
	if (catch opened) return PATCH_INVALID_GLB~;
	gltf::GltfStream stream = opened;
	defer stream.close();

	if (stream.gltf.skins.len() == 0) return PATCH_NO_SKIN~;
	gltf::Skin tskin = stream.gltf.skins[0];
	sz tjcount = tskin.joints.len();
	if (tjcount == 0) return PATCH_NO_SKIN~;

	mesh::SceneNamedSkeleton* ns = null;
	if (skel_name.len > 0)
	{
		mesh::SceneNamedSkeleton*? found = scene.find_skeleton(skel_name);
		if (catch found) return PATCH_SKELETON_MISSING~;
		ns = found;
	}
	else
	{
		if (scene.skeletons.len() == 0) return PATCH_SKELETON_MISSING~;
		ns = scene.skeletons.get_ref(0);
	}
	mesh::SceneSkeleton* src_skel = &ns.skeleton;

	sz ncount = stream.gltf.nodes.len();
	int[] node_to_tj = alloc::new_array(tmem, int, ncount);
	foreach (&m : node_to_tj) *m = -1;
	uint[] tjnodes = alloc::new_array(tmem, uint, tjcount);
	String[] tjnames = alloc::new_array(tmem, String, tjcount);
	for (sz ti = 0; ti < tjcount; ti++)
	{
		uint ni = tskin.joints[ti];
		if ((sz)ni >= ncount) return PATCH_NO_SKIN~;
		tjnodes[ti] = ni;
		tjnames[ti] = stream.gltf.nodes.get_ref((sz)ni).name;
		node_to_tj[(sz)ni] = (int)ti;
	}

	int[] tparent = alloc::new_array(tmem, int, tjcount);
	Vec3[] trest_t = alloc::new_array(tmem, Vec3, tjcount);
	Quaternionf[] trest_r = alloc::new_array(tmem, Quaternionf, tjcount);
	for (sz ti = 0; ti < tjcount; ti++)
	{
		gltf::Node* node = stream.gltf.nodes.get_ref((sz)tjnodes[ti]);
		trest_t[ti] = node.translation;
		trest_r[ti] = node.rotation.normalize();
		int p = -1;
		gltf::Node* cur = node.parent;
		while (cur != null)
		{
			if ((sz)cur.index < ncount && node_to_tj[(sz)cur.index] >= 0)
			{
				p = node_to_tj[(sz)cur.index];
				break;
			}
			cur = cur.parent;
		}
		tparent[ti] = p;
	}

	// Accumulate target world rest rotations down the joint chain (memoized for arbitrary skin order).
	Quaternionf[] b_target = alloc::new_array(tmem, Quaternionf, tjcount);
	bool[] b_done = alloc::new_array(tmem, bool, tjcount);
	for (sz pass = 0; pass < tjcount; pass++)
	{
		bool progressed = false;
		for (sz ti = 0; ti < tjcount; ti++)
		{
			if (b_done[ti]) continue;
			int p = tparent[ti];
			if (p < 0)
			{
				b_target[ti] = trest_r[ti];
				b_done[ti] = true;
				progressed = true;
			}
			else if (b_done[(sz)p])
			{
				b_target[ti] = b_target[(sz)p].mul(trest_r[ti]).normalize();
				b_done[ti] = true;
				progressed = true;
			}
		}
		if (!progressed) break;
	}

	Vec3[] world_rest = alloc::new_array(tmem, Vec3, tjcount);
	bool used_ibm = false;
	if ((sz)tskin.inverseBindAccessor < stream.gltf.accessors.len())
	{
		gltf::Accessor ibm_acc = stream.gltf.accessors[(sz)tskin.inverseBindAccessor];
		if (ibm_acc.type == gltf::AccessorType.MAT4
			&& ibm_acc.data_type == gltf::DataType.FLOAT
			&& (sz)ibm_acc.count == tjcount
			&& (sz)ibm_acc.view < stream.gltf.bufferViews.len())
		{
			uint buf_idx = stream.gltf.bufferViews[(sz)ibm_acc.view].buffer;
			if (@ok(stream.load_buffer(buf_idx)))
			{
				bool all_ok = true;
				for (sz ti = 0; ti < tjcount; ti++)
				{
					float[16] raw_m = stream.@cast_buffer(ibm_acc, ti, float[16]);
					Matrix4f m = { .m = raw_m };
					Matrix4f? inv = m.inverse();
					if (catch inv) { all_ok = false; break; }
					Vec3 p = { inv.m[12], inv.m[13], inv.m[14] };
					if (!math::is_finite(p.x) || !math::is_finite(p.y) || !math::is_finite(p.z)) { all_ok = false; break; }
					world_rest[ti] = p;
				}
				used_ibm = all_ok;
			}
		}
	}
	if (!used_ibm)
	{
		bool[] visited = alloc::new_array(tmem, bool, ncount);
		Vec3[] node_pos = alloc::new_array(tmem, Vec3, ncount);
		for (sz ni = 0; ni < ncount; ni++)
		{
			if (stream.gltf.nodes.get_ref(ni).parent == null)
			{
				compute_patch_node_fk(&stream, (uint)ni, { 0, 0, 0 }, { 1, 1, 1 }, quaternion::IDENTITY, node_pos, visited);
			}
		}
		for (sz ti = 0; ti < tjcount; ti++) world_rest[ti] = node_pos[(sz)tjnodes[ti]];
	}

	Vec3[] rest_delta_world = alloc::new_array(tmem, Vec3, tjcount);
	for (sz ti = 0; ti < tjcount; ti++)
	{
		int p = tparent[ti];
		rest_delta_world[ti] = p >= 0 ? world_rest[ti] - world_rest[(sz)p] : world_rest[ti];
	}

	// Match target skin joints by name to the source Kiln skeleton.
	int[] tgt_to_src = alloc::new_array(tmem, int, tjcount);
	sz matched = 0;
	for (sz ti = 0; ti < tjcount; ti++)
	{
		if (try si = src_skel.joint_map[tjnames[ti]])
		{
			tgt_to_src[ti] = (int)si;
			matched++;
		}
		else
		{
			tgt_to_src[ti] = -1;
		}
	}
	if (matched == 0) return PATCH_JOINT_MISMATCH~;

	// Collect distinct clip names across matched joints in deterministic order.
	List {String} clip_names;
	clip_names.tinit(8);
	HashMap {String, bool} clip_seen;
	clip_seen.tinit(16);
	for (sz ti = 0; ti < tjcount; ti++)
	{
		if (tgt_to_src[ti] < 0) continue;
		mesh::SkeletonJoint* j = src_skel.joints.get_ref((sz)tgt_to_src[ti]);
		foreach (&b : j.anims)
		{
			String cname = b.effective_clip_name();
			if (cname.len == 0 || clip_seen.has_key(cname)) continue;
			clip_seen[cname] = true;
			clip_names.push(cname);
		}
	}
	if (clip_names.len() == 0) return PATCH_NO_CLIPS~;

	// Sample and basis-convert every clip.
	List {BuiltPatchClip} built_clips;
	built_clips.tinit(clip_names.len());
	Vec3d zero_pos = { 0.0, 0.0, 0.0 };
	Vec4d ident_rot = { 0.0, 0.0, 0.0, 1.0 };
	Vec3d ident_scale = { 1.0, 1.0, 1.0 };

	foreach (cname : clip_names)
	{
		List {PatchTrack} tracks;
		tracks.tinit(tjcount * 2);
		List {float} gathered;
		gathered.tinit(128);
		float max_dur = 0.0f;

		for (sz ti = 0; ti < tjcount; ti++)
		{
			if (tgt_to_src[ti] < 0) continue;
			mesh::SkeletonJoint* j = src_skel.joints.get_ref((sz)tgt_to_src[ti]);
			foreach (&b : j.anims)
			{
				if (b.effective_clip_name() != cname) continue;
				bool b_loop = b.effective_loop();
				mesh::AnimSpace b_space = b.effective_space();
				float src_dur = b.def.effective_duration();
				float track_dur = src_dur > 0.0f ? (src_dur / b.speed) : 0.0f;
				float end_t = b.delay + track_dur;

				foreach (&tr : b.def.tracks)
				{
					if (tr.kind != NODE_ROTATION && tr.kind != NODE_TRANSLATION) continue;
					if (tr.keys.len() == 0) continue;
					mesh::AnimChannel ch = mesh::materialize_track_channel(
						tr, "", src_dur, b_loop, b.phase, b.speed, b.delay,
						b_space, zero_pos, ident_rot, ident_scale, tmem);
					if (ch.keys.len() == 0) continue;
					if (track_dur <= 0.0f) end_t = math::max(end_t, ch.keys[^1].time);
					foreach (k : ch.keys) gathered.push(k.time);
					tracks.push({
						.tgt_joint = ti,
						.ch = ch,
						.track_dur = track_dur,
						.loop = b_loop,
						.delay = b.delay,
					});
				}
				if (end_t > max_dur) max_dur = end_t;
			}
		}
		if (tracks.len() == 0) continue;

		float[] sorted = gathered.array_view();
		sort::quicksort(sorted);
		List {float} uniq;
		uniq.tinit(sorted.len);
		foreach (float t : sorted)
		{
			if (uniq.len() == 0 || t - uniq[^1] > 1.0e-5f) uniq.push(t);
		}
		if (uniq.len() == 0) continue;
		if (uniq.len() == 1 && max_dur > 0.0f) uniq.push(max_dur);
		float[] times = uniq.array_view();
		sz samples = times.len;

		Vec3[] out_t = alloc::new_array(tmem, Vec3, samples * tjcount);
		Quaternionf[] out_r = alloc::new_array(tmem, Quaternionf, samples * tjcount);
		for (sz s = 0; s < samples; s++)
		{
			float t = times[s];
			for (sz ti = 0; ti < tjcount; ti++)
			{
				out_r[s * tjcount + ti] = quaternion::IDENTITY;
				out_t[s * tjcount + ti] = { 0, 0, 0 };
			}
			foreach (&tt : tracks)
			{
				float st = t;
				if (tt.loop && tt.delay == 0.0f && tt.track_dur > 1.0e-5f && st > tt.track_dur)
				{
					st = st - math::floor(st / tt.track_dur) * tt.track_dur;
				}
				float[4] val = mesh::sample_keyframes(tt.ch.keys.array_view(), tt.ch.kind, tt.ch.interp, st);
				if (tt.ch.kind == NODE_ROTATION)
				{
					out_r[s * tjcount + tt.tgt_joint] = ((Quaternionf){ .v = { val[0], val[1], val[2], val[3] } }).normalize();
				}
				else if (tt.ch.kind == NODE_TRANSLATION)
				{
					out_t[s * tjcount + tt.tgt_joint] = { val[0], val[1], val[2] };
				}
			}
			// Convert identity-rest pose into target node rest basis.
			for (sz ti = 0; ti < tjcount; ti++)
			{
				if (tgt_to_src[ti] < 0)
				{
					out_r[s * tjcount + ti] = trest_r[ti];
					out_t[s * tjcount + ti] = trest_t[ti];
					continue;
				}
				int p = tparent[ti];
				Quaternionf bp_inv = p >= 0 ? b_target[(sz)p].conjugate() : (Quaternionf)quaternion::IDENTITY;
				Quaternionf q_pose = out_r[s * tjcount + ti];
				Vec3 offset = out_t[s * tjcount + ti];
				out_r[s * tjcount + ti] = bp_inv.mul(q_pose).mul(b_target[ti]).normalize();
				out_t[s * tjcount + ti] = bp_inv.rotate_vec3(rest_delta_world[ti] + offset);
			}
		}

		// Align quaternion hemispheres over time so LINEAR slerp never takes the long arc.
		for (sz s = 1; s < samples; s++)
		{
			for (sz ti = 0; ti < tjcount; ti++)
			{
				Quaternionf prev = out_r[(s - 1) * tjcount + ti];
				Quaternionf cur = out_r[s * tjcount + ti];
				if (prev.v.dot(cur.v) < 0.0f) out_r[s * tjcount + ti] = -cur;
			}
		}

		built_clips.push({
			.name = cname,
			.times = times,
			.translations = out_t,
			.rotations = out_r,
			.samples = samples,
		});
	}
	if (built_clips.len() == 0) return PATCH_NO_CLIPS~;

	// Filter existing animations and preserve original order for in-place replacements.
	HashMap {String, sz} built_by_name;
	built_by_name.tinit(built_clips.len() * 2 + 4);
	foreach (i, &bc : built_clips) built_by_name[bc.name] = i;

	List {String} orig_order;
	orig_order.tinit(16);
	List {Object*} kept_anims;
	kept_anims.tinit(16);
	if (try anims = root.get("animations") && anims.is_array())
	{
		for (sz i = 0; i < anims.get_len(); i++)
		{
			Object* a = anims.get_at(i);
			String aname = a.has_key("name") ? (a.get_string("name") ?? "") : "";
			orig_order.push(aname);
			if (built_by_name.has_key(aname)) continue;
			kept_anims.push(clone_json_object(a));
		}
	}

	// Mark surviving accessors and bufferViews.
	HashMap {sz, bool} used_acc;
	used_acc.tinit(128);
	if (try meshes = root.get("meshes") && meshes.is_array())
	{
		for (sz mi = 0; mi < meshes.get_len(); mi++)
		{
			Object* m = meshes.get_at(mi);
			if (try prims = m.get("primitives") && prims.is_array())
			{
				for (sz pi = 0; pi < prims.get_len(); pi++)
				{
					Object* prim = prims.get_at(pi);
					mark_acc_idx(prim, "indices", &used_acc);
					if (try attrs = prim.get("attributes") && attrs.is_map() && attrs.type != void)
					{
						foreach (k : attrs.map.keys(tmem)) mark_acc_idx(attrs, k, &used_acc);
					}
					if (try tgts = prim.get("targets") && tgts.is_array())
					{
						for (sz ti = 0; ti < tgts.get_len(); ti++)
						{
							Object* tgt = tgts.get_at(ti);
							if (tgt.is_map() && tgt.type != void)
							{
								foreach (k : tgt.map.keys(tmem)) mark_acc_idx(tgt, k, &used_acc);
							}
						}
					}
				}
			}
		}
	}
	if (try skins = root.get("skins") && skins.is_array())
	{
		for (sz si = 0; si < skins.get_len(); si++)
		{
			mark_acc_idx(skins.get_at(si), "inverseBindMatrices", &used_acc);
		}
	}
	foreach (a : kept_anims)
	{
		if (try samps = a.get("samplers") && samps.is_array())
		{
			for (sz si = 0; si < samps.get_len(); si++)
			{
				Object* s = samps.get_at(si);
				mark_acc_idx(s, "input", &used_acc);
				mark_acc_idx(s, "output", &used_acc);
			}
		}
	}

	HashMap {sz, bool} used_bv;
	used_bv.tinit(128);
	if (try imgs = root.get("images") && imgs.is_array())
	{
		for (sz ii = 0; ii < imgs.get_len(); ii++)
		{
			Object* img = imgs.get_at(ii);
			if (try bvi = img.get_int("bufferView"))
			{
				if (bvi >= 0) used_bv[(sz)bvi] = true;
			}
		}
	}
	Object* old_accs = root.get("accessors") ?? null;
	Object* old_bvs = root.get("bufferViews") ?? null;
	sz[] acc_keys = used_acc.keys(tmem);
	sort::quicksort(acc_keys);
	foreach (ai : acc_keys)
	{
		if (old_accs == null || ai >= old_accs.get_len()) return PATCH_BAD_JSON~;
		Object* acc = old_accs.get_at(ai);
		if (try bvi = acc.get_int("bufferView"))
		{
			if (bvi >= 0) used_bv[(sz)bvi] = true;
		}
		if (try sparse = acc.get("sparse") && sparse.is_map() && sparse.type != void)
		{
			if (try si = sparse.get("indices") && si.has_key("bufferView"))
			{
				if (try bvi = si.get_int("bufferView")) if (bvi >= 0) used_bv[(sz)bvi] = true;
			}
			if (try sv = sparse.get("values") && sv.has_key("bufferView"))
			{
				if (try bvi = sv.get_int("bufferView")) if (bvi >= 0) used_bv[(sz)bvi] = true;
			}
		}
	}

	// Copy surviving bufferViews tightly into the new BIN buffer.
	List {char} new_buf;
	new_buf.tinit(bin_chunk.len + 65536);
	Object* new_bvs = object::new_array(tmem);
	HashMap {sz, sz} bv_remap;
	bv_remap.tinit(used_bv.len() * 2 + 4);
	sz[] bv_keys = used_bv.keys(tmem);
	sort::quicksort(bv_keys);
	foreach (bvi : bv_keys)
	{
		if (old_bvs == null || bvi >= old_bvs.get_len()) return PATCH_BAD_JSON~;
		Object* bv = clone_json_object(old_bvs.get_at(bvi));
		pad_buf_4(&new_buf, 0);
		sz off = (sz)(bv.get_int("byteOffset") ?? 0);
		sz blen = (sz)(bv.get_int("byteLength") ?? 0);
		if (off + blen > bin_chunk.len) return PATCH_INVALID_GLB~;
		sz new_off = new_buf.len();
		if (blen > 0) new_buf.push_all(bin_chunk[off : blen]);
		bv.set("byteOffset", object::new_int(tmem, (int128)new_off));
		bv_remap[bvi] = new_bvs.get_len();
		new_bvs.push_object(bv);
	}

	// Rebuild surviving accessors with remapped bufferViews.
	Object* new_accs = object::new_array(tmem);
	HashMap {sz, sz} acc_remap;
	acc_remap.tinit(acc_keys.len * 2 + 4);
	foreach (ai : acc_keys)
	{
		Object* acc = clone_json_object(old_accs.get_at(ai));
		remap_bv_idx(acc, "bufferView", &bv_remap);
		if (try sparse = acc.get("sparse") && sparse.is_map() && sparse.type != void)
		{
			if (try si = sparse.get("indices")) remap_bv_idx(si, "bufferView", &bv_remap);
			if (try sv = sparse.get("values")) remap_bv_idx(sv, "bufferView", &bv_remap);
		}
		acc_remap[ai] = new_accs.get_len();
		new_accs.push_object(acc);
	}

	// Remap accessor and bufferView indices in surviving JSON objects.
	if (try meshes = root.get("meshes") && meshes.is_array())
	{
		for (sz mi = 0; mi < meshes.get_len(); mi++)
		{
			Object* m = meshes.get_at(mi);
			if (try prims = m.get("primitives") && prims.is_array())
			{
				for (sz pi = 0; pi < prims.get_len(); pi++)
				{
					Object* prim = prims.get_at(pi);
					remap_acc_idx(prim, "indices", &acc_remap);
					if (try attrs = prim.get("attributes") && attrs.is_map() && attrs.type != void)
					{
						foreach (k : attrs.map.keys(tmem)) remap_acc_idx(attrs, k, &acc_remap);
					}
					if (try tgts = prim.get("targets") && tgts.is_array())
					{
						for (sz ti = 0; ti < tgts.get_len(); ti++)
						{
							Object* tgt = tgts.get_at(ti);
							if (tgt.is_map() && tgt.type != void)
							{
								foreach (k : tgt.map.keys(tmem)) remap_acc_idx(tgt, k, &acc_remap);
							}
						}
					}
				}
			}
		}
	}
	if (try skins = root.get("skins") && skins.is_array())
	{
		for (sz si = 0; si < skins.get_len(); si++)
		{
			remap_acc_idx(skins.get_at(si), "inverseBindMatrices", &acc_remap);
		}
	}
	foreach (a : kept_anims)
	{
		if (try samps = a.get("samplers") && samps.is_array())
		{
			for (sz si = 0; si < samps.get_len(); si++)
			{
				Object* s = samps.get_at(si);
				remap_acc_idx(s, "input", &acc_remap);
				remap_acc_idx(s, "output", &acc_remap);
			}
		}
	}
	if (try imgs = root.get("images") && imgs.is_array())
	{
		for (sz ii = 0; ii < imgs.get_len(); ii++)
		{
			remap_bv_idx(imgs.get_at(ii), "bufferView", &bv_remap);
		}
	}

	// Emit patched animation clips.
	Object*[] new_anim_objs = alloc::new_array(tmem, Object*, built_clips.len());
	sz channels_written = 0;
	foreach (ci, &bc : built_clips)
	{
		sz time_acc = append_scalar_acc(&new_buf, new_bvs, new_accs, bc.times);
		Object* samplers = object::new_array(tmem);
		Object* channels = object::new_array(tmem);
		for (sz ti = 0; ti < tjcount; ti++)
		{
			sz r_acc = append_vec4_acc(&new_buf, new_bvs, new_accs, bc.rotations, ti, tjcount, bc.samples);
			sz rs = samplers.get_len();
			Object* sr = object::new_obj(tmem);
			sr.set("input", object::new_int(tmem, (int128)time_acc));
			sr.set("interpolation", object::new_string(tmem, "LINEAR"));
			sr.set("output", object::new_int(tmem, (int128)r_acc));
			samplers.push_object(sr);
			Object* cr = object::new_obj(tmem);
			cr.set("sampler", object::new_int(tmem, (int128)rs));
			Object* tr_r = object::new_obj(tmem);
			tr_r.set("node", object::new_int(tmem, (int128)tjnodes[ti]));
			tr_r.set("path", object::new_string(tmem, "rotation"));
			cr.set("target", tr_r);
			channels.push_object(cr);

			sz t_acc = append_vec3_acc(&new_buf, new_bvs, new_accs, bc.translations, ti, tjcount, bc.samples);
			sz ts = samplers.get_len();
			Object* st = object::new_obj(tmem);
			st.set("input", object::new_int(tmem, (int128)time_acc));
			st.set("interpolation", object::new_string(tmem, "LINEAR"));
			st.set("output", object::new_int(tmem, (int128)t_acc));
			samplers.push_object(st);
			Object* ct = object::new_obj(tmem);
			ct.set("sampler", object::new_int(tmem, (int128)ts));
			Object* tr_t = object::new_obj(tmem);
			tr_t.set("node", object::new_int(tmem, (int128)tjnodes[ti]));
			tr_t.set("path", object::new_string(tmem, "translation"));
			ct.set("target", tr_t);
			channels.push_object(ct);
			channels_written += 2;
		}
		Object* anim_obj = object::new_obj(tmem);
		anim_obj.set("name", object::new_string(tmem, bc.name));
		anim_obj.set("samplers", samplers);
		anim_obj.set("channels", channels);
		new_anim_objs[ci] = anim_obj;
	}

	Object* final_anims = object::new_array(tmem);
	bool[] placed = alloc::new_array(tmem, bool, built_clips.len());
	sz kept_idx = 0;
	foreach (aname : orig_order)
	{
		if (try bi = built_by_name[aname])
		{
			final_anims.push_object(new_anim_objs[bi]);
			placed[bi] = true;
		}
		else
		{
			final_anims.push_object(kept_anims[kept_idx++]);
		}
	}
	foreach (ci, anim_obj : new_anim_objs)
	{
		if (!placed[ci]) final_anims.push_object(anim_obj);
	}

	Object* buffers = object::new_array(tmem);
	Object* buf0 = object::new_obj(tmem);
	buf0.set("byteLength", object::new_int(tmem, (int128)new_buf.len()));
	buffers.push_object(buf0);

	root.set("animations", final_anims);
	root.set("bufferViews", new_bvs);
	root.set("accessors", new_accs);
	root.set("buffers", buffers);

	DString json_out;
	json_out.tinit(json_chunk.len + 16384);
	append_json_object(&json_out, root);
	while (json_out.len() % 4 != 0) json_out.append_char(' ');
	pad_buf_4(&new_buf, 0);

	sz glb_total = 12 + 8 + json_out.len() + 8 + new_buf.len();
	List {char} out_list;
	out_list.tinit(glb_total);
	append_u32_le(&out_list, GLB_PATCH_MAGIC);
	append_u32_le(&out_list, 2);
	append_u32_le(&out_list, (uint)glb_total);
	append_u32_le(&out_list, (uint)json_out.len());
	append_u32_le(&out_list, GLB_PATCH_CHUNK_JSON);
	out_list.push_all((char[])json_out.str_view());
	append_u32_le(&out_list, (uint)new_buf.len());
	append_u32_le(&out_list, GLB_PATCH_CHUNK_BIN);
	out_list.push_all(new_buf.array_view());

	char[] owned = alloc::new_array(allocator, char, out_list.len());
	owned[:out_list.len()] = out_list.array_view()[:out_list.len()];
	if (stats_out != null)
	{
		*stats_out = {
			.clips_patched = built_clips.len(),
			.joints_matched = matched,
			.total_joints = tjcount,
			.channels_written = channels_written,
			.bytes_written = owned.len,
		};
	}
	return owned;
}

<*
 Atomically patch skeletal animations from `scene` into `target_path`, writing to `out_path`.

 Supports in-place patching (`out_path == target_path`) safely by writing a sibling temp file
 and renaming it over `out_path` only after the full `.glb` succeeds.

 @param [&inout] scene : "Evaluated scene carrying at least one animated skeleton"
 @param target_path : "Path to source `.glb` file to patch"
 @param out_path : "Destination `.glb` path (may equal `target_path`)"
 @param [&inout] allocator : "Scratch allocator for I/O buffers"
 @param skel_name : "Optional skeleton name (empty selects the first skeleton in `scene`)"

 @return "Summary statistics of the patched `.glb`"
 @return? PATCH_INVALID_GLB, PATCH_NO_SKIN, PATCH_SKELETON_MISSING, PATCH_NO_CLIPS, PATCH_JOINT_MISMATCH, PATCH_BAD_JSON, PATCH_IO_FAILED
*>
fn GlbPatchAnimsStats? patch_glb_animations(
	mesh::Scene* scene,
	String target_path,
	String out_path,
	Allocator allocator = mem,
	String skel_name = "")
{
	$if env::WASM:
		return PATCH_IO_FAILED~;
	$else
		char[]? raw = file::load(allocator, target_path);
		if (catch raw) return PATCH_IO_FAILED~;
		defer alloc::free(allocator, raw);

		GlbPatchAnimsStats stats;
		char[] patched = patch_glb_animation_bytes(scene, raw, target_path, &stats, allocator, skel_name)!;
		defer alloc::free(allocator, patched);

		@pool()
		{
			String dir = sandbox::path_dirname(out_path);
			if (dir.len > 0 && dir != "." && !file::is_dir(dir))
			{
				if (catch path::mkdir(dir, recursive: true)) return PATCH_IO_FAILED~;
			}
			String tmp_path = string::tformat("%s.kiln_tmp", out_path);
			File? handle = file::open(tmp_path, "wb");
			if (catch handle) return PATCH_IO_FAILED~;
			if (catch io::write_all(&handle, patched))
			{
				(void)handle.close();
				(void)file::delete(tmp_path);
				return PATCH_IO_FAILED~;
			}
			if (catch handle.close())
			{
				(void)file::delete(tmp_path);
				return PATCH_IO_FAILED~;
			}
			$if env::WIN32:
				WString? wsrc = tmp_path.to_temp_wstring();
				WString? wdst = out_path.to_temp_wstring();
				if (catch wsrc)
				{
					(void)file::delete(tmp_path);
					return PATCH_IO_FAILED~;
				}
				if (catch wdst)
				{
					(void)file::delete(tmp_path);
					return PATCH_IO_FAILED~;
				}
				// Windows libc::rename fails when destination exists; MoveFileExW replaces atomically.
				if (!glb_patch_move_file_ex_w(wsrc, wdst, GLB_PATCH_MOVEFILE_REPLACE_EXISTING))
				{
					(void)file::delete(tmp_path);
					return PATCH_IO_FAILED~;
				}
			$else
				if (libc::rename(tmp_path.zstr_tcopy(), out_path.zstr_tcopy()) != 0)
				{
					(void)file::delete(tmp_path);
					return PATCH_IO_FAILED~;
				}
			$endif
		};
		return stats;
	$endif
}
