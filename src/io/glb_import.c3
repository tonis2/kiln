<*
 Binary glTF 2.0 (`.glb` / `.gltf`) importer for `kiln`.

 Imports visual scene geometry into native right-handed Y-up `PolyMesh` meters,
 applying each node's world transform, flipping triangle winding on mirrored
 transforms, converting PBR material factors from linear back to display sRGB,
 and optionally welding split vertices into watertight manifold meshes.
*>
module kiln::glb;

import std::collections::list;
import std::collections::map;
import std::core::string;
import std::math;
import std::math::matrix;
import gltf;
import kiln::kmath;
import kiln::mesh;

<* Import failure excuses. *>
excuse IMPORT_OPEN_FAILED, IMPORT_EMPTY_MESH, IMPORT_BUDGET_EXCEEDED;

<* Upper safety limit on total triangle faces imported from one asset. *>
const sz IMPORT_MAX_FACES = 200_000;

<* Upper safety limit on scene-graph nodes visited during one import. *>
const sz IMPORT_MAX_NODES = 4_096;

<* Options controlling scale, welding, placement, region tags, material upsert, and node filtering. *>
struct GlbImportOptions
{
	double scale;           // uniform import scale (`<= 0` defaults to `1.0`)
	bool weld;              // default true: weld coincident split vertices for clean downstream ops
	double weld_eps;        // default 1e-6 (when <= 0, use 1e-6)
	bool center;            // center XZ bounding box around `X = 0, Z = 0`
	bool ground;            // shift minimum Y to `0.0`
	bool groups_as_tags;    // default true: map glTF node (or mesh) names to `RegionId` face tags
	bool import_materials;  // default true: upsert glTF PBR material factors into `scene`
	String node_name;       // empty = merge all visual nodes; non-empty = import matching node only
}

constset GltfPrimMode : sz @local
{
	TRIANGLES      = 4,
	TRIANGLE_STRIP = 5,
	TRIANGLE_FAN   = 6,
}

// Packed POD layouts match glTF buffer element sizes exactly, avoiding 16-byte Vec3 SIMD overreads.
struct PackedVec3 @local
{
	float x;
	float y;
	float z;
}

struct PackedI8Vec3 @local
{
	ichar x;
	ichar y;
	ichar z;
}

struct PackedU8Vec3 @local
{
	char x;
	char y;
	char z;
}

struct PackedI16Vec3 @local
{
	short x;
	short y;
	short z;
}

struct PackedU16Vec3 @local
{
	ushort x;
	ushort y;
	ushort z;
}

struct PackedVec2 @local
{
	float u;
	float v;
}

struct PackedI8Vec2 @local
{
	ichar u;
	ichar v;
}

struct PackedU8Vec2 @local
{
	char u;
	char v;
}

struct PackedI16Vec2 @local
{
	short u;
	short v;
}

struct PackedU16Vec2 @local
{
	ushort u;
	ushort v;
}

struct ImportNodeRef @local
{
	uint node_index;
	uint mesh_index;
}

struct PrimSpec @local
{
	gltf::Accessor pos_acc;
	gltf::Accessor idx_acc;
	gltf::Accessor uv_acc;
	bool has_indices;
	bool has_uvs;
	GltfPrimMode mode;
	sz tri_count;
	sz mat_index; // -1 when primitive uses default material
}

struct PrimEntry @local
{
	uint node_index;
	uint mesh_index;
	PrimSpec spec;
}

fn bool is_helper_node_name(String name) @local @inline
{
	if (name.starts_with("UCX_")) return true;
	if (name.len >= 5 && name[^5:4] == "_LOD" && name[^1] >= '1' && name[^1] <= '9') return true;
	return false;
}

fn bool has_named_ancestor(gltf::Node* node, String target_name) @local
{
	gltf::Node* cur = node;
	sz depth = 0;
	while (cur != null && depth < IMPORT_MAX_NODES)
	{
		if (cur.name == target_name) return true;
		cur = cur.parent;
		depth++;
	}
	return false;
}

fn bool has_helper_or_hidden_ancestor(gltf::Node* node) @local
{
	gltf::Node* cur = node;
	sz depth = 0;
	while (cur != null && depth < IMPORT_MAX_NODES)
	{
		if (!cur.visible || is_helper_node_name(cur.name)) return true;
		cur = cur.parent;
		depth++;
	}
	return false;
}

fn Mat4d mat4f_to_d(Matrix4f mf) @local @inline
{
	Mat4d out;
	for (sz i = 0; i < 16; i++) out.m[i] = (double)mf.m[i];
	return out;
}

fn sz? index_elem_bytes(gltf::DataType dt) @local
{
	switch (dt)
	{
		case CHAR:   return char::size;
		case USHORT: return ushort::size;
		case UINT:   return uint::size;
		case ICHAR:
		case SHORT:
		case FLOAT:
			return IMPORT_OPEN_FAILED~;
	}
}

fn sz? pos_elem_bytes(gltf::DataType dt) @local
{
	switch (dt)
	{
		case FLOAT:  return PackedVec3::size;
		case ICHAR:  return PackedI8Vec3::size;
		case CHAR:   return PackedU8Vec3::size;
		case SHORT:  return PackedI16Vec3::size;
		case USHORT: return PackedU16Vec3::size;
		case UINT:
			return IMPORT_OPEN_FAILED~;
	}
}

fn sz? uv_elem_bytes(gltf::DataType dt) @local
{
	switch (dt)
	{
		case FLOAT:  return PackedVec2::size;
		case ICHAR:  return PackedI8Vec2::size;
		case CHAR:   return PackedU8Vec2::size;
		case SHORT:  return PackedI16Vec2::size;
		case USHORT: return PackedU16Vec2::size;
		case UINT:
			return IMPORT_OPEN_FAILED~;
	}
}

fn float decode_snorm8(ichar v, bool normalized) @local @inline
{
	return normalized ? math::max((float)v / 127.0f, -1.0f) : (float)v;
}

fn float decode_unorm8(char v, bool normalized) @local @inline
{
	return normalized ? (float)v / 255.0f : (float)v;
}

fn float decode_snorm16(short v, bool normalized) @local @inline
{
	return normalized ? math::max((float)v / 32767.0f, -1.0f) : (float)v;
}

fn float decode_unorm16(ushort v, bool normalized) @local @inline
{
	return normalized ? (float)v / 65535.0f : (float)v;
}

fn gltf::Accessor? validated_accessor(GltfStream* stream, sz acc_idx, sz elem_bytes) @local
{
	if (acc_idx < 0 || acc_idx >= stream.gltf.accessors.len()) return IMPORT_OPEN_FAILED~;
	gltf::Accessor acc = stream.gltf.accessors[acc_idx];
	if ((sz)acc.view >= stream.gltf.bufferViews.len()) return IMPORT_OPEN_FAILED~;

	gltf::BufferView bv = stream.gltf.bufferViews[acc.view];
	if ((sz)bv.buffer >= stream.buffer_slots.len) return IMPORT_OPEN_FAILED~;

	gltf::BufferSlot* slot = &stream.buffer_slots[bv.buffer];
	if (slot.ptr == null) return IMPORT_OPEN_FAILED~;

	if (acc.count > 0)
	{
		sz stride = bv.byteStride > 0 ? (sz)bv.byteStride : (sz)acc.stride();
		if (stride < elem_bytes) return IMPORT_OPEN_FAILED~;
		sz start = acc.offset + bv.offset;
		if (start < 0 || start >= slot.len) return IMPORT_OPEN_FAILED~;
		sz avail = slot.len - start;
		if (elem_bytes > avail) return IMPORT_OPEN_FAILED~;
		if (acc.count > 1 && ((sz)acc.count - 1) > (avail - elem_bytes) / stride)
		{
			return IMPORT_OPEN_FAILED~;
		}
	}

	return acc;
}

fn uint? read_index(GltfStream* stream, gltf::Accessor acc, sz i) @local
{
	switch (acc.data_type)
	{
		case CHAR:   return (uint)stream.@cast_buffer(acc, i, char);
		case USHORT: return (uint)stream.@cast_buffer(acc, i, ushort);
		case UINT:   return stream.@cast_buffer(acc, i, uint);
		case ICHAR:
		case SHORT:
		case FLOAT:
			return IMPORT_OPEN_FAILED~;
	}
}

fn Vec3d? read_position(GltfStream* stream, gltf::Accessor acc, sz i) @local
{
	switch (acc.data_type)
	{
		case FLOAT:
			PackedVec3 p = stream.@cast_buffer(acc, i, PackedVec3);
			return { (double)p.x, (double)p.y, (double)p.z };
		case SHORT:
			PackedI16Vec3 p = stream.@cast_buffer(acc, i, PackedI16Vec3);
			return {
				(double)decode_snorm16(p.x, acc.normalize),
				(double)decode_snorm16(p.y, acc.normalize),
				(double)decode_snorm16(p.z, acc.normalize),
			};
		case USHORT:
			PackedU16Vec3 p = stream.@cast_buffer(acc, i, PackedU16Vec3);
			return {
				(double)decode_unorm16(p.x, acc.normalize),
				(double)decode_unorm16(p.y, acc.normalize),
				(double)decode_unorm16(p.z, acc.normalize),
			};
		case ICHAR:
			PackedI8Vec3 p = stream.@cast_buffer(acc, i, PackedI8Vec3);
			return {
				(double)decode_snorm8(p.x, acc.normalize),
				(double)decode_snorm8(p.y, acc.normalize),
				(double)decode_snorm8(p.z, acc.normalize),
			};
		case CHAR:
			PackedU8Vec3 p = stream.@cast_buffer(acc, i, PackedU8Vec3);
			return {
				(double)decode_unorm8(p.x, acc.normalize),
				(double)decode_unorm8(p.y, acc.normalize),
				(double)decode_unorm8(p.z, acc.normalize),
			};
		case UINT:
			return IMPORT_OPEN_FAILED~;
	}
}

fn Vec2f? read_uv(GltfStream* stream, gltf::Accessor acc, sz i) @local
{
	switch (acc.data_type)
	{
		case FLOAT:
			PackedVec2 uv = stream.@cast_buffer(acc, i, PackedVec2);
			return { uv.u, uv.v };
		case ICHAR:
			PackedI8Vec2 uv = stream.@cast_buffer(acc, i, PackedI8Vec2);
			return { decode_snorm8(uv.u, acc.normalize), decode_snorm8(uv.v, acc.normalize) };
		case CHAR:
			PackedU8Vec2 uv = stream.@cast_buffer(acc, i, PackedU8Vec2);
			return { decode_unorm8(uv.u, acc.normalize), decode_unorm8(uv.v, acc.normalize) };
		case SHORT:
			PackedI16Vec2 uv = stream.@cast_buffer(acc, i, PackedI16Vec2);
			return { decode_snorm16(uv.u, acc.normalize), decode_snorm16(uv.v, acc.normalize) };
		case USHORT:
			PackedU16Vec2 uv = stream.@cast_buffer(acc, i, PackedU16Vec2);
			return { decode_unorm16(uv.u, acc.normalize), decode_unorm16(uv.v, acc.normalize) };
		case UINT:
			return IMPORT_OPEN_FAILED~;
	}
}

fn PrimSpec? inspect_primitive(GltfStream* stream, gltf::Primitive* prim) @local
{
	PrimSpec spec = { .mat_index = -1 };

	sz raw_mode = prim.attributes["mode"] ?? (sz)GltfPrimMode.TRIANGLES;
	switch ((GltfPrimMode)raw_mode)
	{
		case TRIANGLES:
		case TRIANGLE_STRIP:
		case TRIANGLE_FAN:
			spec.mode = (GltfPrimMode)raw_mode;
		default:
			return spec;
	}

	sz? maybe_pos = prim.attributes["POSITION"];
	if (catch maybe_pos) return spec;
	if (maybe_pos < 0 || maybe_pos >= stream.gltf.accessors.len()) return IMPORT_OPEN_FAILED~;

	gltf::Accessor pos_probe = stream.gltf.accessors[maybe_pos];
	if (pos_probe.type != gltf::AccessorType.VEC3) return IMPORT_OPEN_FAILED~;
	sz pos_elem_sz = pos_elem_bytes(pos_probe.data_type)!;
	gltf::Accessor pos_acc = validated_accessor(stream, maybe_pos, pos_elem_sz)!;
	if (pos_acc.count == 0) return spec;
	spec.pos_acc = pos_acc;

	sz idx_count = (sz)pos_acc.count;
	if (try raw_idx = prim.attributes["indices"])
	{
		if (raw_idx < 0 || raw_idx >= stream.gltf.accessors.len()) return IMPORT_OPEN_FAILED~;
		gltf::Accessor probe = stream.gltf.accessors[raw_idx];
		if (probe.type != gltf::AccessorType.SCALAR) return IMPORT_OPEN_FAILED~;
		sz elem_sz = index_elem_bytes(probe.data_type)!;
		spec.idx_acc = validated_accessor(stream, raw_idx, elem_sz)!;
		spec.has_indices = true;
		idx_count = (sz)spec.idx_acc.count;
	}

	switch (spec.mode)
	{
		case TRIANGLES:
			spec.tri_count = idx_count / 3;
		case TRIANGLE_STRIP:
		case TRIANGLE_FAN:
			spec.tri_count = idx_count >= 3 ? idx_count - 2 : 0;
		default:
			spec.tri_count = 0;
	}
	if (spec.tri_count == 0) return spec;

	if (try raw_uv = prim.attributes["TEXCOORD_0"])
	{
		if (raw_uv < 0 || raw_uv >= stream.gltf.accessors.len()) return IMPORT_OPEN_FAILED~;
		gltf::Accessor probe = stream.gltf.accessors[raw_uv];
		if (probe.type == gltf::AccessorType.VEC2 && probe.count >= pos_acc.count)
		{
			sz elem_sz = uv_elem_bytes(probe.data_type)!;
			spec.uv_acc = validated_accessor(stream, raw_uv, elem_sz)!;
			spec.has_uvs = true;
		}
	}

	if (try raw_mat = prim.attributes["material"])
	{
		if (raw_mat >= 0 && raw_mat < stream.gltf.materials.len())
		{
			spec.mat_index = raw_mat;
		}
	}

	return spec;
}

fn void? collect_target_nodes(
	GltfStream* stream,
	GlbImportOptions opts,
	List {ImportNodeRef}* targets
) @local
{
	sz node_count = stream.gltf.nodes.len();
	if (node_count == 0) return;
	if (node_count > IMPORT_MAX_NODES) return IMPORT_BUDGET_EXCEEDED~;

	sz mesh_count = stream.gltf.meshes.len();
	bool filter_name = opts.node_name.len > 0;
	sz visited_nodes = 0;

	if (stream.gltf.scenes.len() > 0)
	{
		gltf::Scene* def_scene = stream.gltf.scenes.get_ref(0);
		List {uint} stack;
		stack.tinit(node_count);
		List {bool} stack_matched;
		stack_matched.tinit(node_count);
		bool[] visited = alloc::new_array(tmem, bool, node_count);

		for (sz i = def_scene.nodes.len(); i > 0; i--)
		{
			stack.push(def_scene.nodes[i - 1]);
			stack_matched.push(false);
		}

		while (stack.len() > 0)
		{
			uint node_idx = stack.pop()!!;
			bool in_match = stack_matched.pop()!!;
			if ((sz)node_idx >= node_count || visited[node_idx]) continue;
			visited[node_idx] = true;

			visited_nodes++;
			if (visited_nodes > IMPORT_MAX_NODES) return IMPORT_BUDGET_EXCEEDED~;

			gltf::Node* node = stream.gltf.nodes.get_ref(node_idx);
			if (!filter_name && (!node.visible || is_helper_node_name(node.name))) continue;

			bool matched = in_match || (filter_name && node.name == opts.node_name);
			if (node.mesh >= 0 && (sz)node.mesh < mesh_count)
			{
				if (!filter_name || matched)
				{
					targets.push({ .node_index = node_idx, .mesh_index = (uint)node.mesh });
				}
			}

			for (sz i = node.children.len(); i > 0; i--)
			{
				stack.push(node.children[i - 1]);
				stack_matched.push(matched);
			}
		}
		return;
	}

	for (uint node_idx = 0; (sz)node_idx < node_count; node_idx++)
	{
		visited_nodes++;
		if (visited_nodes > IMPORT_MAX_NODES) return IMPORT_BUDGET_EXCEEDED~;

		gltf::Node* node = stream.gltf.nodes.get_ref(node_idx);
		if (node.mesh < 0 || (sz)node.mesh >= mesh_count) continue;
		if (!filter_name && has_helper_or_hidden_ancestor(node)) continue;
		if (filter_name && !has_named_ancestor(node, opts.node_name)) continue;

		targets.push({ .node_index = node_idx, .mesh_index = (uint)node.mesh });
	}
}

fn MatId resolve_import_material(
	GltfStream* stream,
	mesh::Scene* scene,
	int[] mat_remap,
	sz gltf_mat_idx
) @local
{
	if (mat_remap[gltf_mat_idx] >= 0) return (MatId)mat_remap[gltf_mat_idx];

	gltf::Material* m = stream.gltf.materials.get_ref(gltf_mat_idx);
	String name = m.name.len > 0 ? m.name : string::tformat("glb_mat_%d", gltf_mat_idx);

	MaterialDef def = {
		.name = name,
		.base_color = {
			kmath::linear_to_srgb(m.baseColorFactor.x),
			kmath::linear_to_srgb(m.baseColorFactor.y),
			kmath::linear_to_srgb(m.baseColorFactor.z),
			math::clamp(m.baseColorFactor.w, 0.0f, 1.0f),
		},
		.metallic = math::clamp(m.metallicFactor, 0.0f, 1.0f),
		.roughness = math::clamp(m.roughnessFactor, 0.0f, 1.0f),
		.emissive = {
			kmath::linear_to_srgb(m.emissiveFactor.x),
			kmath::linear_to_srgb(m.emissiveFactor.y),
			kmath::linear_to_srgb(m.emissiveFactor.z),
		},
		.emissive_strength = m.emissiveStrength > 0.0f ? m.emissiveStrength : 1.0f,
		.double_sided = m.doubleSided,
		.ior = 1.5f,
		.has_ior = false,
		.unlit = m.unlit,
		.specular = 1.0f,
		.specular_color = { 1.0f, 1.0f, 1.0f },
		.has_specular = false,
		.attenuation_color = { 1.0f, 1.0f, 1.0f },
		.has_volume = false,
	};

	if (!m.unlit)
	{
		if (m.has_ior && math::is_finite(m.ior) && m.ior >= 0.0f)
		{
			def.has_ior = true;
			def.ior = m.ior;
		}
		if (m.sheen.present)
		{
			def.sheen_color = {
				kmath::linear_to_srgb(m.sheen.color_factor.x),
				kmath::linear_to_srgb(m.sheen.color_factor.y),
				kmath::linear_to_srgb(m.sheen.color_factor.z),
			};
			def.sheen_roughness = math::clamp(m.sheen.roughness_factor, 0.0f, 1.0f);
		}
		if (m.clearcoat.present)
		{
			def.clearcoat = math::clamp(m.clearcoat.factor, 0.0f, 1.0f);
			def.clearcoat_roughness = math::clamp(m.clearcoat.roughness_factor, 0.0f, 1.0f);
		}
		if (m.anisotropy.present)
		{
			def.anisotropy = math::clamp(m.anisotropy.strength, 0.0f, 1.0f);
			def.anisotropy_rotation = math::is_finite(m.anisotropy.rotation) ? m.anisotropy.rotation : 0.0f;
		}
		if (m.specular.present)
		{
			def.has_specular = true;
			def.specular = math::clamp(m.specular.factor, 0.0f, 1.0f);
			def.specular_color = {
				kmath::linear_to_srgb(m.specular.color_factor.x),
				kmath::linear_to_srgb(m.specular.color_factor.y),
				kmath::linear_to_srgb(m.specular.color_factor.z),
			};
		}
		if (m.transmission.present)
		{
			def.transmission = math::clamp(m.transmission.factor, 0.0f, 1.0f);
		}
		if (m.volume.present)
		{
			def.has_volume = true;
			def.thickness = math::is_finite(m.volume.thickness_factor)
				? math::max(m.volume.thickness_factor, 0.0f)
				: 0.0f;
			def.attenuation_distance = (math::is_finite(m.volume.attenuation_distance)
				&& m.volume.attenuation_distance > 0.0f)
				? m.volume.attenuation_distance
				: 0.0f;
			def.attenuation_color = {
				kmath::linear_to_srgb(m.volume.attenuation_color.x),
				kmath::linear_to_srgb(m.volume.attenuation_color.y),
				kmath::linear_to_srgb(m.volume.attenuation_color.z),
			};
		}
		if (m.has_dispersion && math::is_finite(m.dispersion) && m.dispersion >= 0.0f)
		{
			def.dispersion = m.dispersion;
		}
	}

	MatId id = scene.upsert_material(def);
	mat_remap[gltf_mat_idx] = (int)id;
	return id;
}

fn void tri_corner_slots(GltfPrimMode mode, sz t, sz* s0, sz* s1, sz* s2) @local @inline
{
	switch (mode)
	{
		case TRIANGLES:
			*s0 = t * 3;
			*s1 = t * 3 + 1;
			*s2 = t * 3 + 2;
		case TRIANGLE_STRIP:
			if ((t & 1) == 0)
			{
				*s0 = t;
				*s1 = t + 1;
				*s2 = t + 2;
			}
			else
			{
				*s0 = t;
				*s1 = t + 2;
				*s2 = t + 1;
			}
		case TRIANGLE_FAN:
			*s0 = 0;
			*s1 = t + 1;
			*s2 = t + 2;
		default:
			*s0 = 0;
			*s1 = 0;
			*s2 = 0;
	}
}

fn uint? map_prim_vert(
	GltfStream* stream,
	mesh::PolyMesh* dst,
	gltf::Accessor pos_acc,
	Mat4d xform,
	uint raw_idx,
	uint[] flat_remap,
	HashMap {uint, uint}* sparse_remap
) @local
{
	if (flat_remap.len > 0)
	{
		uint existing = flat_remap[raw_idx];
		if (existing != 0) return existing - 1;
	}
	else if (try existing = (*sparse_remap)[raw_idx])
	{
		return existing;
	}

	Vec3d raw = read_position(stream, pos_acc, (sz)raw_idx)!;
	Vec3d world_pos = xform.mul_point(raw);
	if (!kmath::is_finite_vec3d(world_pos)) return IMPORT_OPEN_FAILED~;
	uint dst_idx = dst.add_vert(world_pos);

	if (flat_remap.len > 0)
	{
		flat_remap[raw_idx] = dst_idx + 1;
	}
	else
	{
		(*sparse_remap)[raw_idx] = dst_idx;
	}
	return dst_idx;
}

fn void? append_primitive(
	GltfStream* stream,
	mesh::PolyMesh* dst,
	PrimSpec* spec,
	Mat4d xform,
	bool flip_winding,
	bool emit_uvs,
	MatId mat_id,
	mesh::RegionId region_id
) @local => @pool()
{
	uint vert_count = spec.pos_acc.count;

	// Compact referenced vertices per primitive so shared multi-material buffers leave no orphans.
	uint[] flat_remap = {};
	HashMap {uint, uint} sparse_remap;
	if ((sz)vert_count <= IMPORT_MAX_FACES * 3)
	{
		flat_remap = alloc::new_array(tmem, uint, vert_count);
	}
	else
	{
		sparse_remap.tinit(spec.tri_count * 3 + 16);
	}

	for (sz t = 0; t < spec.tri_count; t++)
	{
		sz s0;
		sz s1;
		sz s2;
		tri_corner_slots(spec.mode, t, &s0, &s1, &s2);

		uint i0 = spec.has_indices ? read_index(stream, spec.idx_acc, s0)! : (uint)s0;
		uint i1 = spec.has_indices ? read_index(stream, spec.idx_acc, s1)! : (uint)s1;
		uint i2 = spec.has_indices ? read_index(stream, spec.idx_acc, s2)! : (uint)s2;

		if (i0 >= vert_count || i1 >= vert_count || i2 >= vert_count) return IMPORT_OPEN_FAILED~;
		if (i0 == i1 || i1 == i2 || i2 == i0) continue;

		if (flip_winding)
		{
			uint tmp = i1;
			i1 = i2;
			i2 = tmp;
		}

		uint v0 = map_prim_vert(stream, dst, spec.pos_acc, xform, i0, flat_remap, &sparse_remap)!;
		uint v1 = map_prim_vert(stream, dst, spec.pos_acc, xform, i1, flat_remap, &sparse_remap)!;
		uint v2 = map_prim_vert(stream, dst, spec.pos_acc, xform, i2, flat_remap, &sparse_remap)!;

		dst.add_face({ v0, v1, v2 }, mat_id, INHERIT, 0.0f, 0.0f, region_id);
		if (emit_uvs)
		{
			dst.uvs.push(read_uv(stream, spec.uv_acc, (sz)i0)!);
			dst.uvs.push(read_uv(stream, spec.uv_acc, (sz)i1)!);
			dst.uvs.push(read_uv(stream, spec.uv_acc, (sz)i2)!);
		}
	}
}

fn mesh::PolyMesh? import_stream(
	GltfStream* stream,
	mesh::Scene* scene,
	GlbImportOptions opts,
	Allocator allocator
) @local => @pool()
{
	List {ImportNodeRef} targets;
	targets.tinit();
	collect_target_nodes(stream, opts, &targets)!;

	List {PrimEntry} entries;
	entries.tinit();
	sz total_verts = 0;
	sz total_tris = 0;
	bool all_have_uvs = true;

	foreach (t : targets)
	{
		gltf::Mesh* m = stream.gltf.meshes.get_ref(t.mesh_index);
		foreach (&prim : m.primitives)
		{
			PrimSpec spec = inspect_primitive(stream, prim)!;
			if (spec.tri_count == 0) continue;

			if (spec.tri_count > IMPORT_MAX_FACES || total_tris > IMPORT_MAX_FACES - spec.tri_count)
			{
				return IMPORT_BUDGET_EXCEEDED~;
			}
			total_tris += spec.tri_count;
			total_verts += math::min((sz)spec.pos_acc.count, spec.tri_count * 3);
			if (!spec.has_uvs) all_have_uvs = false;
			entries.push({ .node_index = t.node_index, .mesh_index = t.mesh_index, .spec = spec });
		}
	}

	if (total_tris == 0) return IMPORT_EMPTY_MESH~;

	int[] mat_remap = {};
	if (scene != null && opts.import_materials && stream.gltf.materials.len() > 0)
	{
		mat_remap = alloc::new_array(tmem, int, stream.gltf.materials.len());
		foreach (&slot : mat_remap) *slot = -1;
	}

	mesh::PolyMesh result;
	result.init(allocator);
	defer catch result.free();

	result.verts.reserve(total_verts);
	result.faces.reserve(total_tris);
	result.face_verts.reserve(total_tris * 3);
	if (all_have_uvs) result.uvs.reserve(total_tris * 3);

	double eff_scale = (math::is_finite(opts.scale) && opts.scale > 0.0) ? opts.scale : 1.0;
	Mat4d scale_mat = kmath::mat4d_scale({ eff_scale, eff_scale, eff_scale });
	uint cached_node = uint::max;
	Mat4d cached_xform = kmath::mat4d_identity();
	bool cached_flip = false;
	mesh::RegionId cached_rid = 0;

	foreach (&entry : entries)
	{
		if (entry.node_index != cached_node)
		{
			cached_node = entry.node_index;
			gltf::Node* node = stream.gltf.nodes.get_ref(entry.node_index);
			Mat4d node_xform = mat4f_to_d(node.global_matrix());
			cached_xform = eff_scale != 1.0 ? scale_mat.mul(node_xform) : node_xform;
			cached_flip = cached_xform.det3() < 0.0;
			cached_rid = 0;
			if (opts.groups_as_tags)
			{
				String tag_name = node.name.len > 0 ? node.name : stream.gltf.meshes[entry.mesh_index].name;
				if (tag_name.len > 0) cached_rid = result.intern_region(tag_name);
			}
		}

		MatId mat_id = 0;
		if (scene != null && opts.import_materials && entry.spec.mat_index >= 0)
		{
			mat_id = resolve_import_material(stream, scene, mat_remap, entry.spec.mat_index);
		}

		append_primitive(stream, &result, &entry.spec, cached_xform, cached_flip, all_have_uvs, mat_id, cached_rid)!;
	}

	if (result.faces.len() == 0) return IMPORT_EMPTY_MESH~;

	if (opts.weld)
	{
		double eps = (math::is_finite(opts.weld_eps) && opts.weld_eps > 0.0) ? opts.weld_eps : 1e-6;
		result.weld_vertices(eps);
		if (result.faces.len() == 0) return IMPORT_EMPTY_MESH~;
	}

	finalize_imported_placement(&result, opts.center, opts.ground);

	return result;
}

<*
 Import triangle geometry and optional PBR materials from a `.glb` (or `.gltf`) file.

 @param path : "Source `.glb` or `.gltf` file path"
 @param [inout] scene : "Optional scene to upsert imported PBR materials into"
 @param opts : "Vertex welding, material import, and node filter options"
 @param [&inout] allocator : "Allocator for the returned `PolyMesh`"
 @require path.len > 0 : "Import path cannot be empty"

 @return "Owned `PolyMesh` in native right-handed Y-up meters"
 @return? IMPORT_OPEN_FAILED, IMPORT_EMPTY_MESH, IMPORT_BUDGET_EXCEEDED
*>
fn mesh::PolyMesh? import_glb(
	String path,
	mesh::Scene* scene = null,
	GlbImportOptions opts = { .scale = 1.0, .weld = true, .weld_eps = 1e-6, .groups_as_tags = true, .import_materials = true },
	Allocator allocator = mem
)
{
	GltfStream? maybe_stream = gltf::open(path);
	if (catch maybe_stream) return IMPORT_OPEN_FAILED~;
	GltfStream stream = maybe_stream;
	defer stream.close();

	if (catch stream.load_all_buffers()) return IMPORT_OPEN_FAILED~;

	return import_stream(&stream, scene, opts, allocator);
}
