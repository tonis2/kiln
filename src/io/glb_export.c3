<*
 Binary glTF 2.0 (`.glb`) exporter for `kiln` scenes.

 `kiln` uses native right-handed Y-up coordinates in meters, matching glTF 2.0 directly.
 Unbaked materials are converted from display sRGB to linear light and emitted only when
 referenced by exported primitives. When a `BakedScene` is attached, per-part PBR PNG maps
 (albedo, shared ORM occlusion/metallic-roughness, OpenGL tangent-space normal, and optional
 emissive) plus `TEXCOORD_0` and MikkTSpace `TANGENT` attributes are embedded directly.
*>
module kiln::glb;

import std::collections::list;
import std::io;
import std::io::file;
import std::math;
import std::math::vector;
import gltf;
import image;
import image::png;
import kiln::kmath;
import kiln::mesh;
import kiln::tex;

<* Export failure excuses. *>
excuse EXPORT_EMPTY_SCENE, EXPORT_PART_NOT_FOUND, EXPORT_WRITE_FAILED;

<* Options controlling which parts are exported, whether they are merged, optional baked PBR maps, and colliders. *>
struct GlbExportOptions
{
	String part_name;            // empty = export all visible parts; non-empty = export that part only
	bool merge_all;              // when true and part_name is empty, merge visible parts into one mesh/node
	tex::BakedScene* baked;      // optional pre-baked PBR geometry + textures; null exports flat materials
	ColliderMode collider_mode;  // optional KHR_physics_rigid_bodies / KHR_implicit_shapes collider mode
}

<* Summary counts of geometry, colliders, and bytes written to a `.glb` file. *>
struct GlbExportStats
{
	sz nodes;            // glTF visual nodes emitted
	sz meshes;           // glTF visual meshes emitted
	sz primitives;       // glTF visual primitives emitted across all meshes
	sz materials;        // unique glTF materials emitted
	sz vertices;         // compacted visual vertices emitted across all primitives
	sz triangles;        // visual triangles emitted across all primitives
	sz colliders;        // KHR_physics_rigid_bodies colliders emitted
	sz collider_meshes;  // collision-only glTF hull meshes emitted
	sz bytes;            // `.glb` file size written to disk in bytes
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

fn uint? add_png_texture(
	GltfBuilder* builder,
	String name,
	image::Image* img,
	int sampler_idx
) @private => @pool()
{
	char[]? png_bytes = image::png::save_bytes(img, tmem);
	if (catch png_bytes) return EXPORT_WRITE_FAILED~;
	uint img_idx = builder.add_image(name, png_bytes, gltf::ImageType.IMAGE_PNG);
	return builder.add_texture(img_idx, sampler_idx);
}

fn uint? add_albedo_png_texture(
	GltfBuilder* builder,
	String name,
	tex::BakedPbrTextures* btex,
	int sampler_idx
) @private => @pool()
{
	if (btex.has_alpha)
	{
		image::Image img = {
			.width = btex.width,
			.height = btex.height,
			.bit_depth = 8,
			.format = RGBA,
			.pixels = btex.albedo_rgba,
		};
		return add_png_texture(builder, name, &img, sampler_idx);
	}

	sz pixel_count = (sz)btex.width * (sz)btex.height;
	char[] rgb = alloc::new_array(tmem, char, pixel_count * 3);
	for (sz i = 0; i < pixel_count; i++)
	{
		rgb[i * 3 + 0] = btex.albedo_rgba[i * 4 + 0];
		rgb[i * 3 + 1] = btex.albedo_rgba[i * 4 + 1];
		rgb[i * 3 + 2] = btex.albedo_rgba[i * 4 + 2];
	}
	image::Image img = {
		.width = btex.width,
		.height = btex.height,
		.bit_depth = 8,
		.format = RGB,
		.pixels = rgb,
	};
	return add_png_texture(builder, name, &img, sampler_idx);
}

fn WriteTextureRef texture_ref_transformed(uint tex_idx, tex::BakedPbrTextures* btex) @private @inline
{
	Vec2 scale = (btex.uv_scale.x != 0.0f || btex.uv_scale.y != 0.0f)
		? (Vec2){ btex.uv_scale.x, btex.uv_scale.y }
		: (Vec2){ 1.0f, 1.0f };
	return {
		.texture = (int)tex_idx,
		.rotation = btex.uv_rot,
		.offset = { btex.uv_offset.x, btex.uv_offset.y },
		.scale = scale,
	};
}

fn uint? emit_baked_material(
	GltfBuilder* builder,
	mesh::Scene* scene,
	String part_name,
	bool multi_part,
	MatId mat_id,
	tex::BakedPbrTextures* btex,
	int* sampler_idx,
	GlbExportStats* stats
) @private => @pool()
{
	if (*sampler_idx < 0)
	{
		*sampler_idx = (int)builder.add_texture_sampler();
	}
	int samp = *sampler_idx;

	MaterialDef mat_def = scene.material_of(mat_id);
	String mat_label = multi_part ? string::tformat("%s_%s", part_name, mat_def.name) : mat_def.name;
	sz pixel_count = (sz)btex.width * (sz)btex.height;

	uint albedo_tex = add_albedo_png_texture(
		builder,
		string::tformat("%s_albedo", mat_label),
		btex,
		samp)!;

	image::Image orm_img = {
		.width = btex.width,
		.height = btex.height,
		.bit_depth = 8,
		.format = RGB,
		.pixels = btex.orm_rgb,
	};
	uint orm_tex = add_png_texture(builder, string::tformat("%s_orm", mat_label), &orm_img, samp)!;

	image::Image normal_img = {
		.width = btex.width,
		.height = btex.height,
		.bit_depth = 8,
		.format = RGB,
		.pixels = btex.normal_rgb,
	};
	uint normal_tex = add_png_texture(builder, string::tformat("%s_normal", mat_label), &normal_img, samp)!;

	bool has_emissive = btex.has_emissive && btex.emissive_rgb.len >= pixel_count * 3;
	WriteTextureRef emissive_ref = gltf::NO_TEXTURE_REF;
	Vec3 emissive_factor = { 0.0f, 0.0f, 0.0f };
	if (has_emissive)
	{
		image::Image emissive_img = {
			.width = btex.width,
			.height = btex.height,
			.bit_depth = 8,
			.format = RGB,
			.pixels = btex.emissive_rgb,
		};
		uint emissive_tex = add_png_texture(
			builder,
			string::tformat("%s_emissive", mat_label),
			&emissive_img,
			samp)!;
		emissive_ref = texture_ref_transformed(emissive_tex, btex);
		emissive_factor = { 1.0f, 1.0f, 1.0f };
	}

	AlphaMode alpha_mode = btex.has_alpha ? AlphaMode.BLEND : AlphaMode.OPAQUE;
	uint gltf_mat = builder.add_material(
		mat_label,
		base_color: { 1.0f, 1.0f, 1.0f, 1.0f },
		metallic: 1.0f,
		roughness: 1.0f,
		base_color_texture: texture_ref_transformed(albedo_tex, btex),
		double_sided: mat_def.double_sided,
		alpha_mode: alpha_mode
	);

	// Occlusion (R) and metallic-roughness (G/B) share the single packed ORM texture.
	WriteTextureRef orm_ref = texture_ref_transformed(orm_tex, btex);
	builder.set_material_maps(
		gltf_mat,
		normal: texture_ref_transformed(normal_tex, btex),
		occlusion: orm_ref,
		emissive: emissive_ref,
		emissive_factor: emissive_factor,
		metallic_roughness: orm_ref
	);

	stats.materials++;
	return gltf_mat;
}

fn void emit_primitive_bucket(
	GltfBuilder* builder,
	uint gltf_mesh,
	uint gltf_mat,
	TriMesh* tri,
	Vec3 pos_offset,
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
				prim_pos.push(tri.positions[src] + pos_offset);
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
	builder.add_primitive(gltf_mesh, attrs[0:attr_count], indices: (int)idx_acc, material: (int)gltf_mat);

	stats.primitives++;
	stats.vertices += prim_pos.len();
	stats.triangles += bucket_tris.len;
}

fn sz? emit_tri_primitives(
	GltfBuilder* builder,
	mesh::Scene* scene,
	int[] mat_remap,
	uint gltf_mesh,
	TriMesh* tri,
	Vec3 pos_offset,
	tex::BakedPart* baked_part,
	bool multi_part,
	int* sampler_idx,
	GlbExportStats* stats
) @private => @pool()
{
	sz vert_count = tri.positions.len();
	sz tri_count = math::min(tri.tri_materials.len(), tri.indices.len() / 3);
	if (vert_count == 0 || tri_count == 0) return 0;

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

	uint[] remap = alloc::new_array(tmem, uint, vert_count);
	uint[] seen = alloc::new_array(tmem, uint, vert_count);

	for (sz b = 0; b < bucket_count; b++)
	{
		MatId mid = prim_mats[b];
		uint gltf_mat;
		tex::BakedPbrTextures* btex = baked_part != null ? (baked_part.find_texture(mid) ?? null) : null;
		if (btex != null)
		{
			gltf_mat = emit_baked_material(
				builder,
				scene,
				baked_part.part_name,
				multi_part,
				mid,
				btex,
				sampler_idx,
				stats)!;
		}
		else
		{
			gltf_mat = resolve_material(builder, scene, mat_remap, mid, stats);
		}

		sz[] bucket_tris = ordered_tris[offsets[b]:mat_counts[b]];
		emit_primitive_bucket(
			builder,
			gltf_mesh,
			gltf_mat,
			tri,
			pos_offset,
			bucket_tris,
			has_uvs,
			has_tangents,
			remap,
			seen,
			(uint)(b + 1),
			stats
		);
	}

	return bucket_count;
}

<*
 Emit one mesh and root node from `tri`, partitioning triangles by material id.
 @require tri.normals.len() == tri.positions.len() : "Normals must match positions"
*>
fn bool? emit_tri_mesh(
	GltfBuilder* builder,
	mesh::Scene* scene,
	int[] mat_remap,
	String name,
	TriMesh* tri,
	Vec3 translation,
	tex::BakedPart* baked_part,
	bool multi_part,
	int* sampler_idx,
	ColliderMode collider_mode,
	GlbExportStats* stats,
	uint* out_node = null
) @private
{
	sz vert_count = tri.positions.len();
	sz tri_count = math::min(tri.tri_materials.len(), tri.indices.len() / 3);
	if (vert_count == 0 || tri_count == 0) return false;

	uint gltf_mesh = builder.add_mesh(name);
	sz emitted = emit_tri_primitives(
		builder,
		scene,
		mat_remap,
		gltf_mesh,
		tri,
		{ 0, 0, 0 },
		baked_part,
		multi_part,
		sampler_idx,
		stats)!;
	if (emitted == 0) return false;

	uint node = builder.add_node(name, mesh: (int)gltf_mesh, translation: translation);
	builder.add_root(node);
	if (out_node != null) *out_node = node;
	stats.meshes++;
	stats.nodes++;
	if (collider_mode != NONE)
	{
		emit_node_collider(builder, node, (int)gltf_mesh, name, tri, collider_mode, stats);
	}
	return true;
}

fn ColliderMode resolve_collider_mode(ColliderMode override_mode, ColliderMode authored_mode) @private @inline
{
	return override_mode != NONE ? override_mode : authored_mode;
}

fn void emit_scene_part_world_collider(
	GltfBuilder* builder,
	uint parent_node,
	ScenePart* part,
	GlbExportStats* stats
) @private => @pool()
{
	if (part.mesh.collider == NONE) return;
	TriMesh tri = part.mesh.triangulate(tmem);
	if (tri.positions.len() == 0 || tri.indices.len() < 3) return;
	Vec3 offset = kmath::vec3d_to_f(part.mesh.pivot);
	if (offset.x != 0.0f || offset.y != 0.0f || offset.z != 0.0f)
	{
		foreach (&p : tri.positions) *p += offset;
	}
	emit_child_collider(builder, parent_node, part.name, &tri, part.mesh.collider, stats);
}

fn void emit_baked_part_world_collider(
	GltfBuilder* builder,
	uint parent_node,
	tex::BakedPart* part,
	GlbExportStats* stats
) @private => @pool()
{
	if (part.collider == NONE || part.tri.positions.len() == 0 || part.tri.indices.len() < 3) return;
	TriMesh world_tri;
	world_tri.init(tmem);
	Vec3 offset = kmath::vec3d_to_f(part.pivot);
	world_tri.positions.reserve(part.tri.positions.len());
	foreach (pos : part.tri.positions) world_tri.positions.push(pos + offset);
	world_tri.indices.push_all(part.tri.indices.array_view());
	emit_child_collider(builder, parent_node, part.part_name, &world_tri, part.collider, stats);
}

fn bool emit_scene_part(
	GltfBuilder* builder,
	mesh::Scene* scene,
	int[] mat_remap,
	ScenePart* part,
	ColliderMode override_mode,
	GlbExportStats* stats
) @private => @pool()
{
	TriMesh tri = part.mesh.triangulate(tmem);
	if (tri.tri_materials.len() == 0) return false;
	Vec3 pivot = kmath::vec3d_to_f(part.mesh.pivot);
	ColliderMode eff = resolve_collider_mode(override_mode, part.mesh.collider);
	int unused_sampler = -1;
	return emit_tri_mesh(
		builder, scene, mat_remap, part.name, &tri, pivot, null, false, &unused_sampler, eff, stats
	) ?? false;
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
	ColliderMode collider_mode,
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
	int unused_sampler = -1;
	uint merged_node = 0;
	bool ok = emit_tri_mesh(
		builder, scene, mat_remap, "scene", &merged, { 0, 0, 0 }, null, false, &unused_sampler, collider_mode, stats, &merged_node
	) ?? false;
	if (!ok) return false;

	if (collider_mode == NONE)
	{
		foreach (&part : scene.parts)
		{
			if (part.hidden) continue;
			emit_scene_part_world_collider(builder, merged_node, part, stats);
		}
	}
	return true;
}

fn void? emit_baked_scene(
	GltfBuilder* builder,
	mesh::Scene* scene,
	tex::BakedScene* baked,
	GlbExportOptions opts,
	int[] mat_remap,
	GlbExportStats* stats
) @private
{
	int sampler_idx = -1;
	bool multi_part = baked.parts.len() > 1;

	if (opts.part_name.len > 0)
	{
		sz idx = baked.part_map[opts.part_name] ?? EXPORT_PART_NOT_FOUND~!;
		tex::BakedPart* part = baked.parts.get_ref(idx);
		Vec3 pivot = kmath::vec3d_to_f(part.pivot);
		ColliderMode eff = resolve_collider_mode(opts.collider_mode, part.collider);
		if (!emit_tri_mesh(
			builder, scene, mat_remap, part.part_name, &part.tri, pivot, part, false, &sampler_idx, eff, stats
		)!)
		{
			return EXPORT_EMPTY_SCENE~;
		}
		return;
	}

	if (opts.merge_all && !baked.merged)
	{
		bool any_tris = false;
		foreach (&part : baked.parts)
		{
			if (part.tri.positions.len() > 0 && part.tri.tri_materials.len() > 0 && part.tri.indices.len() >= 3)
			{
				any_tris = true;
				break;
			}
		}
		if (!any_tris) return EXPORT_EMPTY_SCENE~;

		uint gltf_mesh = builder.add_mesh("merged");
		foreach (&part : baked.parts)
		{
			Vec3 offset = kmath::vec3d_to_f(part.pivot);
			(void)emit_tri_primitives(
				builder,
				scene,
				mat_remap,
				gltf_mesh,
				&part.tri,
				offset,
				part,
				multi_part,
				&sampler_idx,
				stats)!;
		}
		if (stats.primitives == 0) return EXPORT_EMPTY_SCENE~;

		uint node = builder.add_node("merged", mesh: (int)gltf_mesh, translation: { 0, 0, 0 });
		builder.add_root(node);
		stats.meshes++;
		stats.nodes++;
		if (opts.collider_mode != NONE)
		{
			TriMesh combined;
			combined.init(mem);
			defer combined.free();
			foreach (&part : baked.parts)
			{
				if (part.tri.positions.len() == 0 || part.tri.indices.len() < 3) continue;
				uint base_vert = (uint)combined.positions.len();
				Vec3 offset = kmath::vec3d_to_f(part.pivot);
				foreach (pos : part.tri.positions) combined.positions.push(pos + offset);
				foreach (idx : part.tri.indices) combined.indices.push(idx + base_vert);
			}
			emit_node_collider(builder, node, (int)gltf_mesh, "merged", &combined, opts.collider_mode, stats);
		}
		else
		{
			foreach (&part : baked.parts)
			{
				emit_baked_part_world_collider(builder, node, part, stats);
			}
		}
		return;
	}

	if (baked.merged)
	{
		foreach (&part : baked.parts)
		{
			Vec3 pivot = kmath::vec3d_to_f(part.pivot);
			uint merged_node = 0;
			bool emitted = emit_tri_mesh(
				builder, scene, mat_remap, part.part_name, &part.tri, pivot, part, false, &sampler_idx, opts.collider_mode, stats, &merged_node
			)!;
			if (emitted && opts.collider_mode == NONE)
			{
				foreach (&sp : scene.parts)
				{
					if (sp.hidden) continue;
					emit_scene_part_world_collider(builder, merged_node, sp, stats);
				}
			}
		}
		if (stats.nodes == 0) return EXPORT_EMPTY_SCENE~;
		return;
	}

	foreach (&part : baked.parts)
	{
		Vec3 pivot = kmath::vec3d_to_f(part.pivot);
		ColliderMode eff = resolve_collider_mode(opts.collider_mode, part.collider);
		(void)emit_tri_mesh(
			builder, scene, mat_remap, part.part_name, &part.tri, pivot, part, multi_part, &sampler_idx, eff, stats
		)!;
	}
	if (stats.nodes == 0) return EXPORT_EMPTY_SCENE~;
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

 When `opts.baked` is non-null, exports baked triangulated meshes with `TEXCOORD_0` and
 MikkTSpace `TANGENT` attributes plus embedded PNG PBR textures (albedo, packed ORM,
 OpenGL tangent-space normal, and optional emissive).

 @param [&in] scene : "Scene to export"
 @param path : "Destination `.glb` file path"
 @param opts : "Part filter, merge flag, optional baked PBR scene, and optional collider mode"
 @require path.len > 0 : "Export path cannot be empty"
 @require scene.materials.len() > 0 : "Scene must be initialized"

 @return "Exported node, mesh, primitive, material, vertex, triangle, collider, and byte counts"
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

	if (opts.baked != null)
	{
		emit_baked_scene(&builder, scene, opts.baked, opts, mat_remap, &stats)!;
	}
	else if (opts.part_name.len > 0)
	{
		sz idx = scene.part_map[opts.part_name] ?? EXPORT_PART_NOT_FOUND~!;
		if (!emit_scene_part(&builder, scene, mat_remap, scene.parts.get_ref(idx), opts.collider_mode, &stats))
		{
			return EXPORT_EMPTY_SCENE~;
		}
	}
	else if (opts.merge_all)
	{
		if (!emit_merged_scene(&builder, scene, mat_remap, opts.collider_mode, &stats))
		{
			return EXPORT_EMPTY_SCENE~;
		}
	}
	else
	{
		foreach (&part : scene.parts)
		{
			if (part.hidden) continue;
			emit_scene_part(&builder, scene, mat_remap, part, opts.collider_mode, &stats);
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
