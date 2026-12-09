<*
 Binary glTF 2.0 (`.glb`) exporter for `kiln` scenes.

 `kiln` uses native right-handed Y-up coordinates in meters, matching glTF 2.0 directly.
 Materials are converted from display sRGB to linear light and emitted only when referenced
 by exported primitives.
*>
module kiln::glb;

import std::collections::list;
import std::io;
import std::io::file;
import std::math;
import std::math::vector;
import gltf;
import kiln::kmath;
import kiln::mesh;

<* Export failure excuses. *>
excuse EXPORT_EMPTY_SCENE, EXPORT_PART_NOT_FOUND, EXPORT_WRITE_FAILED;

<* Options controlling which parts are exported and whether they are merged. *>
struct GlbExportOptions
{
	String part_name;   // empty = export all visible parts; non-empty = export that part only
	bool merge_all;     // when true and part_name is empty, merge visible parts into one mesh/node
}

<* Summary counts of geometry and bytes written to a `.glb` file. *>
struct GlbExportStats
{
	sz nodes;       // glTF nodes emitted
	sz meshes;      // glTF meshes emitted
	sz primitives;  // glTF primitives emitted across all meshes
	sz materials;   // unique glTF materials emitted
	sz vertices;    // compacted vertices emitted across all primitives
	sz triangles;   // triangles emitted across all primitives
	sz bytes;       // `.glb` file size written to disk in bytes
}

fn MatId normalize_mat(mesh::Scene* scene, MatId id) @private @inline
{
	return (sz)id < scene.materials.len() ? id : (MatId)0;
}

fn uint resolve_material(
	GltfBuilder* builder,
	mesh::Scene* scene,
	int[] mat_remap,
	MatId id,
	GlbExportStats* stats
) @private
{
	sz key = (sz)id;
	if (mat_remap[key] >= 0) return (uint)mat_remap[key];

	MaterialDef def = scene.material_of(id);
	Vec4 base_color = {
		kmath::srgb_to_linear(def.base_color.x),
		kmath::srgb_to_linear(def.base_color.y),
		kmath::srgb_to_linear(def.base_color.z),
		math::clamp(def.base_color.w, 0.0f, 1.0f),
	};
	AlphaMode alpha_mode = base_color.w < 0.999f ? AlphaMode.BLEND : AlphaMode.OPAQUE;
	float metallic = math::clamp(def.metallic, 0.0f, 1.0f);
	float roughness = math::clamp(def.roughness, 0.0f, 1.0f);

	uint gltf_mat = builder.add_material(
		def.name,
		base_color: base_color,
		metallic: metallic,
		roughness: roughness,
		double_sided: def.double_sided,
		alpha_mode: alpha_mode
	);

	Vec3 em = {
		kmath::srgb_to_linear(def.emissive.x),
		kmath::srgb_to_linear(def.emissive.y),
		kmath::srgb_to_linear(def.emissive.z),
	};
	if (em.x > 0.0f || em.y > 0.0f || em.z > 0.0f)
	{
		// Core glTF emissiveFactor is bounded to [0, 1]; scale down by peak to keep hue for HDR values.
		float strength = def.emissive_strength > 0.0f ? def.emissive_strength : 1.0f;
		em = em * strength;
		float peak = math::max(em.x, math::max(em.y, em.z));
		if (peak > 1.0f) em = em / peak;
		em = {
			math::clamp(em.x, 0.0f, 1.0f),
			math::clamp(em.y, 0.0f, 1.0f),
			math::clamp(em.z, 0.0f, 1.0f),
		};
		builder.set_material_maps(gltf_mat, emissive_factor: em);
	}

	mat_remap[key] = (int)gltf_mat;
	stats.materials++;
	return gltf_mat;
}

fn void emit_primitive_bucket(
	GltfBuilder* builder,
	mesh::Scene* scene,
	int[] mat_remap,
	uint gltf_mesh,
	MatId mat_id,
	TriMesh* tri,
	sz[] bucket_tris,
	bool has_uvs,
	bool has_tangents,
	uint[] remap,
	uint[] seen,
	uint tag,
	GlbExportStats* stats
) @private => @pool()
{
	List {Vec3} prim_pos;
	prim_pos.tinit();
	List {Vec3} prim_norm;
	prim_norm.tinit();
	List {Vec2} prim_uv;
	if (has_uvs) prim_uv.tinit();
	List {Vec4} prim_tan;
	if (has_tangents) prim_tan.tinit();
	List {uint} prim_idx;
	prim_idx.tinit(bucket_tris.len * 3);

	foreach (ti : bucket_tris)
	{
		for (sz c = 0; c < 3; c++)
		{
			uint src = tri.indices[ti * 3 + c];
			uint dst;
			if (seen[src] == tag)
			{
				dst = remap[src];
			}
			else
			{
				dst = (uint)prim_pos.len();
				seen[src] = tag;
				remap[src] = dst;
				prim_pos.push(tri.positions[src]);
				prim_norm.push(tri.normals[src]);
				if (has_uvs) prim_uv.push(tri.uvs[src]);
				if (has_tangents) prim_tan.push(tri.tangents[src]);
			}
			prim_idx.push(dst);
		}
	}

	WriteAttribute[4] attrs;
	sz attr_count = 0;
	attrs[attr_count++] = { .name = "POSITION", .accessor = builder.add_positions(prim_pos.array_view()) };
	attrs[attr_count++] = { .name = "NORMAL", .accessor = builder.add_vec3(prim_norm.array_view()) };
	if (has_uvs)
	{
		attrs[attr_count++] = { .name = "TEXCOORD_0", .accessor = builder.add_vec2(prim_uv.array_view()) };
	}
	if (has_tangents)
	{
		attrs[attr_count++] = { .name = "TANGENT", .accessor = builder.add_vec4(prim_tan.array_view()) };
	}

	uint idx_acc = builder.add_indices(prim_idx.array_view());
	uint gltf_mat = resolve_material(builder, scene, mat_remap, mat_id, stats);
	builder.add_primitive(gltf_mesh, attrs[0:attr_count], indices: (int)idx_acc, material: (int)gltf_mat);

	stats.primitives++;
	stats.vertices += prim_pos.len();
	stats.triangles += bucket_tris.len;
}

<*
 Emit one mesh and root node from `tri`, partitioning triangles by material id.
 @require tri.normals.len() == tri.positions.len() : "Normals must match positions"
*>
fn bool emit_tri_mesh(
	GltfBuilder* builder,
	mesh::Scene* scene,
	int[] mat_remap,
	String name,
	TriMesh* tri,
	Vec3 translation,
	GlbExportStats* stats
) @private => @pool()
{
	sz vert_count = tri.positions.len();
	sz tri_count = math::min(tri.tri_materials.len(), tri.indices.len() / 3);
	if (vert_count == 0 || tri_count == 0) return false;

	bool has_uvs = tri.uvs.len() == vert_count;
	bool has_tangents = tri.tangents.len() == vert_count;

	// Discover material buckets in first-seen order and count triangles per bucket.
	List {MatId} prim_mats;
	prim_mats.tinit();
	List {sz} mat_counts;
	mat_counts.tinit();
	sz[] mat_to_bucket = alloc::new_array(tmem, sz, scene.materials.len());
	foreach (&slot : mat_to_bucket) *slot = -1;

	sz[] tri_bucket = alloc::new_array(tmem, sz, tri_count);
	for (sz ti = 0; ti < tri_count; ti++)
	{
		MatId mid = normalize_mat(scene, tri.tri_materials[ti]);
		sz bucket = mat_to_bucket[(sz)mid];
		if (bucket >= 0)
		{
			mat_counts[bucket]++;
		}
		else
		{
			bucket = prim_mats.len();
			prim_mats.push(mid);
			mat_counts.push(1);
			mat_to_bucket[(sz)mid] = bucket;
		}
		tri_bucket[ti] = bucket;
	}

	// Counting-sort triangle indices by bucket so primitive face order stays deterministic.
	sz bucket_count = prim_mats.len();
	sz[] offsets = alloc::new_array(tmem, sz, bucket_count + 1);
	for (sz b = 0; b < bucket_count; b++) offsets[b + 1] = offsets[b] + mat_counts[b];

	sz[] cursor = alloc::new_array(tmem, sz, bucket_count);
	for (sz b = 0; b < bucket_count; b++) cursor[b] = offsets[b];

	sz[] ordered_tris = alloc::new_array(tmem, sz, tri_count);
	for (sz ti = 0; ti < tri_count; ti++)
	{
		sz b = tri_bucket[ti];
		ordered_tris[cursor[b]++] = ti;
	}

	uint gltf_mesh = builder.add_mesh(name);
	uint[] remap = alloc::new_array(tmem, uint, vert_count);
	uint[] seen = alloc::new_array(tmem, uint, vert_count);

	for (sz b = 0; b < bucket_count; b++)
	{
		sz[] bucket_tris = ordered_tris[offsets[b]:mat_counts[b]];
		emit_primitive_bucket(
			builder,
			scene,
			mat_remap,
			gltf_mesh,
			prim_mats[b],
			tri,
			bucket_tris,
			has_uvs,
			has_tangents,
			remap,
			seen,
			(uint)(b + 1),
			stats
		);
	}

	uint node = builder.add_node(name, mesh: (int)gltf_mesh, translation: translation);
	builder.add_root(node);
	stats.meshes++;
	stats.nodes++;
	return true;
}

fn bool emit_scene_part(
	GltfBuilder* builder,
	mesh::Scene* scene,
	int[] mat_remap,
	ScenePart* part,
	GlbExportStats* stats
) @private => @pool()
{
	TriMesh tri = part.mesh.triangulate(tmem);
	if (tri.tri_materials.len() == 0) return false;
	Vec3 pivot = kmath::vec3d_to_f(part.mesh.pivot);
	return emit_tri_mesh(builder, scene, mat_remap, part.name, &tri, pivot, stats);
}

fn void append_part_to_merged(
	TriMesh* merged,
	ScenePart* part,
	bool* keep_uvs,
	bool* keep_tangents
) @private => @pool()
{
	TriMesh part_tri = part.mesh.triangulate(tmem);
	sz vert_count = part_tri.positions.len();
	if (vert_count == 0 || part_tri.tri_materials.len() == 0) return;

	bool has_uvs = part_tri.uvs.len() == vert_count;
	bool has_tangents = part_tri.tangents.len() == vert_count;

	if (merged.positions.len() == 0)
	{
		*keep_uvs = has_uvs;
		*keep_tangents = has_tangents;
	}
	else
	{
		// Only keep optional attributes when every merged part provides them.
		if (*keep_uvs && !has_uvs)
		{
			merged.uvs.clear();
			*keep_uvs = false;
		}
		if (*keep_tangents && !has_tangents)
		{
			merged.tangents.clear();
			*keep_tangents = false;
		}
	}

	uint base_vert = (uint)merged.positions.len();
	Vec3f offset = kmath::vec3d_to_f(part.mesh.pivot);
	foreach (pos : part_tri.positions) merged.positions.push(pos + offset);
	merged.normals.push_all(part_tri.normals.array_view());
	if (*keep_uvs) merged.uvs.push_all(part_tri.uvs.array_view());
	if (*keep_tangents) merged.tangents.push_all(part_tri.tangents.array_view());
	foreach (idx : part_tri.indices) merged.indices.push(idx + base_vert);
	merged.tri_materials.push_all(part_tri.tri_materials.array_view());
}

fn bool emit_merged_scene(
	GltfBuilder* builder,
	mesh::Scene* scene,
	int[] mat_remap,
	GlbExportStats* stats
) @private
{
	TriMesh merged;
	merged.init(mem);
	defer merged.free();

	bool keep_uvs = false;
	bool keep_tangents = false;

	foreach (&part : scene.parts)
	{
		if (part.hidden) continue;
		append_part_to_merged(&merged, part, &keep_uvs, &keep_tangents);
	}

	if (merged.tri_materials.len() == 0) return false;
	return emit_tri_mesh(builder, scene, mat_remap, "scene", &merged, { 0, 0, 0 }, stats);
}

fn void? write_glb_file(String path, char[] data) @private
{
	File? handle = file::open(path, "wb");
	if (catch handle) return EXPORT_WRITE_FAILED~;

	if (catch io::write_all(&handle, data))
	{
		(void)handle.close();
		return EXPORT_WRITE_FAILED~;
	}

	if (catch handle.close()) return EXPORT_WRITE_FAILED~;
}

<*
 Export visible scene geometry (or one named part) to a binary glTF 2.0 `.glb` file.

 @param [&in] scene : "Scene to export"
 @param path : "Destination `.glb` file path"
 @param opts : "Part filter and merge options"
 @require path.len > 0 : "Export path cannot be empty"
 @require scene.materials.len() > 0 : "Scene must be initialized"

 @return "Exported node, mesh, primitive, material, vertex, triangle, and byte counts"
 @return? EXPORT_EMPTY_SCENE, EXPORT_PART_NOT_FOUND, EXPORT_WRITE_FAILED
*>
fn GlbExportStats? export_glb(mesh::Scene* scene, String path, GlbExportOptions opts = {})
{
	GltfBuilder builder = gltf::builder(mem);
	defer builder.free();
	builder.generator = "kiln";

	int[] mat_remap = alloc::new_array(mem, int, scene.materials.len());
	defer alloc::free(mem, mat_remap);
	foreach (&slot : mat_remap) *slot = -1;

	GlbExportStats stats;

	if (opts.part_name.len > 0)
	{
		sz idx = scene.part_map[opts.part_name] ?? EXPORT_PART_NOT_FOUND~!;
		if (!emit_scene_part(&builder, scene, mat_remap, scene.parts.get_ref(idx), &stats))
		{
			return EXPORT_EMPTY_SCENE~;
		}
	}
	else if (opts.merge_all)
	{
		if (!emit_merged_scene(&builder, scene, mat_remap, &stats))
		{
			return EXPORT_EMPTY_SCENE~;
		}
	}
	else
	{
		foreach (&part : scene.parts)
		{
			if (part.hidden) continue;
			emit_scene_part(&builder, scene, mat_remap, part, &stats);
		}
		if (stats.nodes == 0) return EXPORT_EMPTY_SCENE~;
	}

	char[]? glb_bytes = builder.to_glb(mem);
	if (catch glb_bytes) return EXPORT_EMPTY_SCENE~;
	defer alloc::free(mem, glb_bytes);

	write_glb_file(path, glb_bytes)!;
	stats.bytes = glb_bytes.len;
	return stats;
}
