<*
 Binary glTF 2.0 (`.glb`) exporter for `kiln` scenes.

 `kiln` uses native right-handed Y-up coordinates in meters, matching glTF 2.0 directly.
 Unbaked materials are converted from display sRGB to linear light and emitted only when
 referenced by exported primitives, including Khronos PBR extensions
 (`KHR_materials_emissive_strength`, `KHR_materials_sheen`, `KHR_materials_clearcoat`,
 `KHR_materials_ior`, `KHR_materials_unlit`, `KHR_materials_anisotropy`,
 `KHR_materials_specular`, `KHR_materials_transmission`, `KHR_materials_volume`, and
 `KHR_materials_dispersion`). When a `BakedScene` is attached, per-part PBR maps (albedo,
 shared ORM, OpenGL tangent-space normal, and optional emissive, sheen, clearcoat,
 clearcoat-normal, anisotropy, specular, and shared transmission/thickness maps) plus
 `TEXCOORD_0` and MikkTSpace `TANGENT` attributes are embedded as core glTF PNG or
 `KHR_texture_basisu` KTX2 textures. When `opts.quantize` is enabled, visual vertex attributes
 are encoded using `KHR_mesh_quantization` (`SHORT` positions with node TRS dequantization,
 `BYTE` normals/tangents, and `USHORT` `[0,1]` UVs).
*>
module kiln::glb;

import std::collections::list;
import std::collections::map;
import std::io;
import std::io::file;
import std::io::path;
import std::math;
import std::math::quaternion;
import std::math::vector;
import gltf;
import image;
import image::png;
import kiln::kmath;
import kiln::mesh;
import kiln::sandbox;
import kiln::tex;
import rig;

alias TriMesh @private = mesh::TriMesh;

<* Export failure excuses. *>
excuse EXPORT_EMPTY_SCENE, EXPORT_PART_NOT_FOUND, EXPORT_WRITE_FAILED, EXPORT_INVALID_ARGS;

<* Returned by `parse_texture_format` for an unrecognized format name. *>
excuse INVALID_TEXTURE_FORMAT;

<* Embedded glTF texture encoding format. *>
enum TextureFormat : char (String label_str)
{
	PNG        { "png" },   // Lossless adaptive-filtered PNG (core glTF 2.0, default)
	KTX2       { "ktx2" },  // Smart KHR_texture_basisu hybrid: ETC1S for albedo/emissive, UASTC+Zstd for linear & extension maps (respects material ktx= hint)
	KTX2_UASTC { "uastc" }, // UASTC 4x4 + Zstd for every map (highest fidelity, fast encode)
	KTX2_ETC1S { "etc1s" }, // ETC1S + BasisLZ for every map (smallest download size)
}

<*
 Parse a texture encoding format name (ASCII case-insensitive): `png`,
 `ktx2` / `ktx` / `basisu` / `basis`, `uastc` / `ktx2-uastc` / `ktx2_uastc`,
 or `etc1s` / `ktx2-etc1s` / `ktx2_etc1s`.

 @param name : "Format name string"

 @return "Parsed `TextureFormat`"
 @return? INVALID_TEXTURE_FORMAT
*>
fn TextureFormat? parse_texture_format(String name) => @pool()
{
	if (name.len == 0) return INVALID_TEXTURE_FORMAT~;
	switch (name.to_lower_tcopy())
	{
		case "png":
			return PNG;
		case "ktx2":
		case "ktx":
		case "basisu":
		case "basis":
			return KTX2;
		case "uastc":
		case "ktx2-uastc":
		case "ktx2_uastc":
			return KTX2_UASTC;
		case "etc1s":
		case "ktx2-etc1s":
		case "ktx2_etc1s":
			return KTX2_ETC1S;
		default:
			return INVALID_TEXTURE_FORMAT~;
	}
}

<*
 Return the canonical lowercase name of a `TextureFormat`.

 @param self : "Texture format"

 @return "Canonical lowercase label"
*>
fn String TextureFormat.label(self) => self.label_str;

<* glTF 2.0 vertex quantization extension name. *>
const String MESH_QUANTIZATION_EXTENSION @private = "KHR_mesh_quantization";

<* Options controlling which parts are exported, whether they are merged, optional baked PBR maps, texture encoding, quantization, and colliders. *>
struct GlbExportOptions
{
	String part_name;             // empty = export all visible parts; non-empty = export that part only
	bool merge_all;               // when true and part_name is empty, merge visible parts into one mesh/node
	tex::BakedScene* baked;       // optional pre-baked PBR geometry + textures; null exports flat materials
	ColliderMode collider_mode;   // optional KHR_physics_rigid_bodies / KHR_implicit_shapes collider mode
	TextureFormat texture_format; // embedded glTF texture format (PNG default, or KTX2 / KTX2_UASTC / KTX2_ETC1S)
	int ktx_quality;              // KTX2 encoding quality (0 = default 90; clamped 1..100 when > 0)
	bool cull_hidden;             // when true, cull 100%-covered contact faces while keeping watertight colliders
	bool quantize;                // when true, quantize vertex attributes with KHR_mesh_quantization
	uint lods;                    // 0 or 1 = LOD0 only; 2..8 = emit `<name>_LOD0.._LOD{N-1}`
	double lod_ratio;             // per-step triangle retention ratio in `[0.05, 0.95]` (`<= 0` -> `0.5`)
	bool disable_ktx_passthrough; // when true, re-encode direct `.ktx2` maps according to `texture_format` instead of verbatim passthrough
	bool batch_flat;              // when true, merge >= 2 matte opaque dielectric flat primitives per mesh via `COLOR_0`
	bool inline_external_refs;    // when true, emit preview geometry instead of glTF `files` refs when preview exists
	List {String}* warnings_out;  // optional initialized list receiving owned warning strings allocated with `warnings_out.allocator`
}

<* Summary counts of geometry, instances, colliders, and bytes written to a `.glb` file. *>
struct GlbExportStats
{
	sz nodes;            // glTF visual nodes emitted
	sz meshes;           // glTF visual meshes emitted
	sz primitives;       // glTF visual primitives emitted across all meshes
	sz materials;        // unique glTF materials emitted
	sz vertices;         // compacted visual vertices emitted across all primitives
	sz triangles;        // visual triangles emitted across all primitives
	sz instances;        // logical GPU instance placements emitted across EXT_mesh_gpu_instancing nodes
	sz colliders;        // KHR_physics_rigid_bodies colliders emitted
	sz collider_meshes;  // collision-only glTF hull meshes emitted
	sz lights;           // KHR_lights_punctual light nodes emitted
	sz cameras;          // glTF perspective camera nodes emitted
	sz sockets;          // empty attachment socket nodes emitted
	sz skins;            // glTF skin definitions emitted
	sz joints;           // glTF skeleton joint nodes emitted
	sz animations;       // glTF animation clips emitted
	sz bytes;            // `.glb` file size written to disk in bytes
}

const int MAX_PROTO_NESTING @private = 16;

struct MatAnimFlags @private
{
	bool anim_uv;
	bool anim_emissive_strength;
	bool anim_alpha;
	bool any_mat_anim;
}

struct ExportedMatInfo @private
{
	String scene_mat_name;
	String gltf_mat_name;
	uint gltf_mat_idx;
	Vec3f linear_base_rgb;
	bool has_base_tex;
	bool has_emissive_tex;
	bool has_normal_tex;
	bool has_orm_tex;
	bool has_occ_tex;
	uint flipbook_cols;
	uint flipbook_rows;
	bool flipbook_loop;
}

struct GlbExportTracker @private
{
	Allocator allocator;
	MatAnimFlags[] mat_flags;
	HashMap {String, uint} node_map;
	HashMap {String, uint} leaf_map;
	HashMap {String, sz} leaf_counts;
	HashMap {String, bool} anim_nodes;
	List {ExportedMatInfo} exported_mats;
}

fn void GlbExportTracker.init(&self, Allocator allocator, sz mat_count)
{
	*self = {};
	self.allocator = allocator;
	if (mat_count > 0)
	{
		self.mat_flags = alloc::new_array(allocator, MatAnimFlags, mat_count);
	}
	self.node_map.init(allocator);
	self.leaf_map.init(allocator);
	self.leaf_counts.init(allocator);
	self.anim_nodes.init(allocator);
	self.exported_mats.init(allocator);
}

fn void GlbExportTracker.free(&self)
{
	if (self.allocator != null)
	{
		if (self.mat_flags.len > 0) alloc::free(self.allocator, self.mat_flags);
		self.node_map.free();
		self.leaf_map.free();
		self.leaf_counts.free();
		self.anim_nodes.free();
		foreach (&em : self.exported_mats)
		{
			if (em.scene_mat_name.len > 0) alloc::free(self.allocator, em.scene_mat_name);
			if (em.gltf_mat_name.len > 0) alloc::free(self.allocator, em.gltf_mat_name);
		}
		self.exported_mats.free();
	}
	*self = {};
}

fn MatAnimFlags GlbExportTracker.flags_for(&self, MatId id) @inline
{
	if ((sz)id >= self.mat_flags.len) return {};
	return self.mat_flags[(sz)id];
}

fn bool GlbExportTracker.is_node_animated(&self, String node_path, String leaf_name = "") @inline
{
	if (node_path.len > 0 && self.anim_nodes.has_key(node_path)) return true;
	if (leaf_name.len > 0 && self.anim_nodes.has_key(leaf_name)) return true;
	return false;
}

fn void GlbExportTracker.record_node(&self, String node_path, String leaf_name, uint node_idx, bool is_top_level)
{
	if (node_path.len > 0)
	{
		if (is_top_level || !self.node_map.has_key(node_path))
		{
			self.node_map[node_path] = node_idx;
		}
	}
	if (leaf_name.len > 0 && !is_top_level)
	{
		sz prev = self.leaf_counts[leaf_name] ?? 0;
		self.leaf_counts[leaf_name] = prev + 1;
		if (prev == 0 && !self.leaf_map.has_key(leaf_name))
		{
			self.leaf_map[leaf_name] = node_idx;
		}
	}
}

fn uint? GlbExportTracker.lookup_node(&self, String target)
{
	if (target.len == 0) return NOT_FOUND~;
	if (try idx = self.node_map[target]) return idx;
	if (!target.contains_char('/') && (self.leaf_counts[target] ?? 0) == 1)
	{
		if (try idx = self.leaf_map[target]) return idx;
	}
	return NOT_FOUND~;
}

fn void GlbExportTracker.record_material(
	&self,
	String scene_mat_name,
	String gltf_mat_name,
	uint gltf_mat_idx,
	Vec3f linear_base_rgb,
	bool has_base_tex,
	bool has_emissive_tex,
	bool has_normal_tex,
	bool has_orm_tex,
	bool has_occ_tex,
	uint flipbook_cols,
	uint flipbook_rows,
	bool flipbook_loop
)
{
	self.exported_mats.push({
		.scene_mat_name = scene_mat_name.len > 0 ? scene_mat_name.copy(self.allocator) : "",
		.gltf_mat_name = gltf_mat_name.len > 0 ? gltf_mat_name.copy(self.allocator) : "",
		.gltf_mat_idx = gltf_mat_idx,
		.linear_base_rgb = linear_base_rgb,
		.has_base_tex = has_base_tex,
		.has_emissive_tex = has_emissive_tex,
		.has_normal_tex = has_normal_tex,
		.has_orm_tex = has_orm_tex,
		.has_occ_tex = has_occ_tex,
		.flipbook_cols = flipbook_cols,
		.flipbook_rows = flipbook_rows,
		.flipbook_loop = flipbook_loop,
	});
}

// Shared white matte dielectric glTF materials keyed by quantized roughness bucket (0.05 steps).
struct FlatBatchCache @private
{
	int[21] mat_by_bucket;
}

fn void FlatBatchCache.init(&self)
{
	foreach (&slot : self.mat_by_bucket) *slot = -1;
}

fn uint FlatBatchCache.resolve(
	&self,
	GltfBuilder* builder,
	float roughness,
	GlbExportStats* stats
) => @pool()
{
	int bucket = math::clamp((int)math::round(math::clamp(roughness, 0.0f, 1.0f) * 20.0f), 0, 20);
	if (self.mat_by_bucket[bucket] >= 0) return (uint)self.mat_by_bucket[bucket];

	float q_rough = (float)bucket * 0.05f;
	String name = string::tformat("flat_batch_r%02d", bucket * 5);
	uint gltf_mat = builder.add_material(
		name,
		base_color: { 1.0f, 1.0f, 1.0f, 1.0f },
		metallic: 0.0f,
		roughness: q_rough,
		double_sided: false,
		alpha_mode: gltf::AlphaMode.OPAQUE
	);
	self.mat_by_bucket[bucket] = (int)gltf_mat;
	stats.materials++;
	return gltf_mat;
}

struct EmittedProtoLeaf @private
{
	String name;
	uint gltf_mesh;
	List {uint} lod_meshes;
	QuantizeTransform qt;
	List {QuantizeTransform} lod_qts;
	Vec3d pivot;
	ColliderMode collider;
	bool collider_is_trigger;
	NodeExtras extras;
	bool has_collider_tri;
	TriMesh collider_tri;
}

fn void EmittedProtoLeaf.free(&self, Allocator allocator)
{
	if (self.name.len > 0) alloc::free(allocator, self.name);
	self.lod_meshes.free();
	self.lod_qts.free();
	self.extras.free();
	if (self.has_collider_tri) self.collider_tri.free();
	*self = {};
}

struct EmittedProto @private
{
	bool built;
	mesh::ProtoKind kind;
	mesh::ProtoKind preview_kind;
	String external_uri;
	List {EmittedProtoLeaf} leaves;
}

fn void EmittedProto.free(&self, Allocator allocator)
{
	if (self.external_uri.len > 0) alloc::free(allocator, self.external_uri);
	foreach (&leaf : self.leaves) leaf.free(allocator);
	self.leaves.free();
	*self = {};
}

struct JointNodeRef @private
{
	sz skel_idx;
	sz joint_idx;
}

struct EmittedSkeleton @private
{
	String name;              // owned by `GlbExportCtx.allocator`
	uint skin_idx;
	List {uint} joint_nodes;
	List {uint} root_nodes;
	Quaternionf[] rest_rots;  // owned by `GlbExportCtx.allocator`
	Vec3[] local_rest_deltas; // owned by `GlbExportCtx.allocator`
	int[] parents;            // owned by `GlbExportCtx.allocator`
}

fn void EmittedSkeleton.free(&self, Allocator allocator)
{
	if (self.name.len > 0) alloc::free(allocator, self.name);
	self.joint_nodes.free();
	self.root_nodes.free();
	if (self.rest_rots.len > 0) alloc::free(allocator, self.rest_rots);
	if (self.local_rest_deltas.len > 0) alloc::free(allocator, self.local_rest_deltas);
	if (self.parents.len > 0) alloc::free(allocator, self.parents);
	*self = {};
}

struct GlbExportCtx @private
{
	Allocator allocator;
	GltfBuilder* builder;
	mesh::Scene* scene;
	GlbExportOptions opts;
	TexEncodeOpts enc;
	int[] mat_remap;
	int[] shared_mat_remap;
	int shared_mat_override;
	int sampler_idx;
	TextureDedupCache dedup;
	FlatBatchCache flat_batch;
	GlbExportTracker tracker;
	EmittedProto[] proto_cache;
	List {EmittedSkeleton} emitted_skeletons;
	HashMap {String, sz} skeleton_cache;
	HashMap {uint, JointNodeRef} joint_node_map;
	HashMap {ulong, uint} part_tex_mat_cache;
	GlbExportStats stats;
}

fn void GlbExportCtx.init(
	&self,
	Allocator allocator,
	GltfBuilder* builder,
	mesh::Scene* scene,
	GlbExportOptions opts
)
{
	*self = {};
	self.allocator = allocator;
	self.builder = builder;
	self.scene = scene;
	self.opts = opts;
	self.enc = {
		.format = opts.texture_format,
		.ktx_quality = opts.ktx_quality,
		.preserve_ktx2 = !opts.disable_ktx_passthrough,
	};
	self.shared_mat_override = -1;
	self.sampler_idx = -1;

	sz mat_count = scene.materials.len();
	self.mat_remap = alloc::new_array(allocator, int, mat_count);
	foreach (&slot : self.mat_remap) *slot = -1;

	if (opts.baked != null)
	{
		self.shared_mat_remap = alloc::new_array(allocator, int, mat_count);
		foreach (&slot : self.shared_mat_remap) *slot = -1;
	}

	sz proto_count = opts.baked != null ? opts.baked.prototypes.len() : scene.prototypes.len();
	if (proto_count > 0)
	{
		self.proto_cache = alloc::new_array(allocator, EmittedProto, proto_count);
	}

	self.dedup.init(allocator);
	self.flat_batch.init();
	self.tracker.init(allocator, mat_count);
	self.emitted_skeletons.init(allocator);
	self.skeleton_cache.init(allocator);
	self.joint_node_map.init(allocator);
	self.part_tex_mat_cache.init(allocator);
}

fn void GlbExportCtx.free(&self)
{
	if (self.allocator != null)
	{
		if (self.mat_remap.len > 0) alloc::free(self.allocator, self.mat_remap);
		if (self.shared_mat_remap.len > 0) alloc::free(self.allocator, self.shared_mat_remap);
		foreach (&ep : self.proto_cache) ep.free(self.allocator);
		if (self.proto_cache.len > 0) alloc::free(self.allocator, self.proto_cache);
		foreach (&es : self.emitted_skeletons) es.free(self.allocator);
		self.emitted_skeletons.free();
		self.skeleton_cache.free();
		self.joint_node_map.free();
		self.part_tex_mat_cache.free();
		self.dedup.free();
		self.tracker.free();
	}
	*self = {};
}

fn EmittedSkeleton*? ensure_emitted_skeleton(GlbExportCtx* ctx, String skel_name) @private => @pool()
{
	if (skel_name.len == 0) return mesh::SKELETON_NOT_FOUND~;
	if (try cached = ctx.skeleton_cache[skel_name])
	{
		return ctx.emitted_skeletons.get_ref(cached);
	}

	mesh::SceneNamedSkeleton* ns = ctx.scene.find_skeleton(skel_name)!;
	mesh::SceneSkeleton* skel = &ns.skeleton;
	sz count = skel.joints.len();
	if (count == 0) return mesh::INVALID_SKELETON~;

	gltf::Bone[] bones = skel.build_gltf_bones(tmem);
	Quaternionf[] rest_rots = gltf::bone_rotations(ctx.allocator, bones);
	Vec3[] local_deltas = alloc::new_array(ctx.allocator, Vec3, count);
	int[] parents = alloc::new_array(ctx.allocator, int, count);

	for (sz i = 0; i < count; i++)
	{
		int p = skel.joints[i].parent;
		parents[i] = p;
		Vec3 pos = bones[i].position;
		local_deltas[i] = p >= 0 ? pos - bones[(sz)p].position : pos;
	}

	EmittedSkeleton es = {
		.name = ns.name.copy(ctx.allocator),
		.rest_rots = rest_rots,
		.local_rest_deltas = local_deltas,
		.parents = parents,
	};
	es.joint_nodes.init(ctx.allocator, count);
	es.root_nodes.init(ctx.allocator, 2);

	uint ibm_acc = ctx.builder.add_skeleton(bones, &es.joint_nodes, &es.root_nodes);
	foreach (r : es.root_nodes) ctx.builder.add_root(r);
	int root_skel = es.root_nodes.len() == 1 ? (int)es.root_nodes[0] : -1;
	es.skin_idx = ctx.builder.add_skin(ns.name, es.joint_nodes.array_view(), inverse_bind: (int)ibm_acc, skeleton: root_skel);

	sz skel_idx = ctx.emitted_skeletons.len();
	ctx.emitted_skeletons.push(es);
	EmittedSkeleton* stored = ctx.emitted_skeletons.get_ref(skel_idx);
	ctx.skeleton_cache[stored.name] = skel_idx;

	for (sz ji = 0; ji < count; ji++)
	{
		uint node_idx = stored.joint_nodes[ji];
		String jname = skel.joints[ji].name;
		String jpath = string::tformat("%s/%s", ns.name, jname);
		ctx.tracker.record_node(jpath, jname, node_idx, false);
		ctx.joint_node_map[node_idx] = { .skel_idx = skel_idx, .joint_idx = ji };
	}

	if (skel.has_constrained_limits())
	{
		rig::Skeleton rskel = skel.to_rig_skeleton(tmem);
		rig::JointLimitSpec[] specs = skel.to_limit_specs(tmem);
		String[] names = alloc::new_array(tmem, String, count);
		foreach (i, &j : skel.joints) names[i] = j.name;
		(void)rig::write_limits_gltf(tmem, ctx.builder, &rskel, names, specs, stored.joint_nodes.array_view(), stored.rest_rots);
	}

	ctx.stats.skins++;
	ctx.stats.joints += count;
	ctx.stats.nodes += count;
	return stored;
}

fn bool instance_has_node_binding(mesh::SceneInstanceSet* inst) @private
{
	if (inst == null) return false;
	foreach (&b : inst.anims)
	{
		foreach (&tr : b.def.tracks)
		{
			if (tr.keys.len() == 0) continue;
			if (tr.kind == NODE_TRANSLATION || tr.kind == NODE_ROTATION || tr.kind == NODE_SCALE)
			{
				return true;
			}
		}
	}
	return false;
}

fn void scan_inst_bindings_rec(
	GlbExportCtx* ctx,
	mesh::SceneGroup* grp,
	String grp_path
) @private => @pool()
{
	foreach (&c : grp.children)
	{
		String child_path = string::tformat("%s/%s", grp_path, c.name);
		switch (c.kind)
		{
			case MESH:
				break;
			case GROUP:
				if (c.group != null) scan_inst_bindings_rec(ctx, c.group, child_path);
			case INSTANCES:
				if (c.inst != null && instance_has_node_binding(c.inst))
				{
					ctx.tracker.anim_nodes[child_path] = true;
				}
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn void pre_scan_animations(GlbExportCtx* ctx) @private
{
	foreach (&clip : ctx.scene.animations)
	{
		foreach (&ch : clip.channels)
		{
			if (ch.keys.len() == 0) continue;
			switch (ch.kind)
			{
				case NODE_TRANSLATION:
				case NODE_ROTATION:
				case NODE_SCALE:
					if (ch.target_name.len > 0) ctx.tracker.anim_nodes[ch.target_name] = true;
				case MAT_UV_OFFSET:
				case MAT_UV_SCALE:
				case MAT_UV_ROTATION:
				case MAT_EMISSIVE_STRENGTH:
				case MAT_ALPHA:
				case MAT_BASE_COLOR:
				case MAT_EMISSIVE_COLOR:
					MatId? mid = ctx.scene.find_material(ch.target_name);
					if (catch mid) continue;
					if ((sz)mid >= ctx.tracker.mat_flags.len) continue;
					MatAnimFlags* f = &ctx.tracker.mat_flags[(sz)mid];
					f.any_mat_anim = true;
					if (ch.kind == MAT_UV_OFFSET || ch.kind == MAT_UV_SCALE || ch.kind == MAT_UV_ROTATION)
					{
						f.anim_uv = true;
					}
					else if (ch.kind == MAT_EMISSIVE_STRENGTH)
					{
						f.anim_emissive_strength = true;
					}
					else if (ch.kind == MAT_ALPHA || ch.kind == MAT_BASE_COLOR)
					{
						f.anim_alpha = true;
					}
			}
		}
	}

	foreach (&ni : ctx.scene.instances)
	{
		if (instance_has_node_binding(&ni.inst))
		{
			ctx.tracker.anim_nodes[ni.name] = true;
		}
	}
	foreach (&grp : ctx.scene.groups)
	{
		scan_inst_bindings_rec(ctx, &grp.group, grp.name);
	}
}

fn MatId normalize_mat(mesh::Scene* scene, MatId id) @private @inline
{
	return (sz)id < scene.materials.len() ? id : (MatId)0;
}

fn gltf::AlphaMode resolve_export_alpha_mode(
	mesh::AlphaMode mode,
	bool implicit_blend,
	bool anim_alpha
) @private
{
	if (anim_alpha) return BLEND;
	switch (mode)
	{
		case AUTO:   return implicit_blend ? BLEND : OPAQUE;
		case OPAQUE: return OPAQUE;
		case MASK:   return MASK;
		case BLEND:  return BLEND;
	}
}

fn uint resolve_material(GlbExportCtx* ctx, MatId id) @private
{
	sz key = (sz)id;
	if (ctx.mat_remap[key] >= 0) return (uint)ctx.mat_remap[key];

	GltfBuilder* builder = ctx.builder;
	MaterialDef def = ctx.scene.material_of(id);
	MatAnimFlags anim_flags = ctx.tracker.flags_for(id);
	Vec4 base_color = {
		kmath::srgb_to_linear(def.base_color.x),
		kmath::srgb_to_linear(def.base_color.y),
		kmath::srgb_to_linear(def.base_color.z),
		math::clamp(def.base_color.w, 0.0f, 1.0f),
	};
	gltf::AlphaMode alpha_mode = resolve_export_alpha_mode(def.alpha_mode, base_color.w < 0.999f, anim_flags.anim_alpha);
	float alpha_cutoff = def.effective_alpha_cutoff();
	float metallic = math::clamp(def.metallic, 0.0f, 1.0f);
	float roughness = math::clamp(def.roughness, 0.0f, 1.0f);

	uint gltf_mat = builder.add_material(
		def.name,
		base_color: base_color,
		metallic: metallic,
		roughness: roughness,
		double_sided: def.double_sided,
		alpha_mode: alpha_mode,
		alpha_cutoff: alpha_cutoff
	);

	Vec3 em = {
		kmath::srgb_to_linear(def.emissive.x),
		kmath::srgb_to_linear(def.emissive.y),
		kmath::srgb_to_linear(def.emissive.z),
	};
	if (em.x > 0.0f || em.y > 0.0f || em.z > 0.0f)
	{
		float strength = anim_flags.anim_emissive_strength
			? (def.emissive_strength >= 0.0f ? def.emissive_strength : 1.0f)
			: (def.emissive_strength > 0.0f ? def.emissive_strength : 1.0f);
		if (anim_flags.anim_emissive_strength || strength > 1.0f)
		{
			em = {
				math::clamp(em.x, 0.0f, 1.0f),
				math::clamp(em.y, 0.0f, 1.0f),
				math::clamp(em.z, 0.0f, 1.0f),
			};
			builder.set_material_maps(gltf_mat, emissive_factor: em);
			builder.set_material_emissive_strength(gltf_mat, strength, force_emit: anim_flags.anim_emissive_strength);
		}
		else
		{
			em = em * strength;
			em = {
				math::clamp(em.x, 0.0f, 1.0f),
				math::clamp(em.y, 0.0f, 1.0f),
				math::clamp(em.z, 0.0f, 1.0f),
			};
			builder.set_material_maps(gltf_mat, emissive_factor: em);
		}
	}
	else if (anim_flags.anim_emissive_strength)
	{
		float strength = def.emissive_strength >= 0.0f ? def.emissive_strength : 1.0f;
		builder.set_material_emissive_strength(gltf_mat, strength, force_emit: true);
	}

	ctx.mat_remap[key] = (int)gltf_mat;
	ctx.stats.materials++;
	ctx.tracker.record_material(
		def.name,
		def.name,
		gltf_mat,
		{ base_color.x, base_color.y, base_color.z },
		false,
		false,
		false,
		false,
		false,
		0,
		0,
		false
	);

	if (def.unlit)
	{
		// Per KHR_materials_unlit, unlit materials omit lighting extensions.
		builder.set_material_unlit(gltf_mat, true);
		return gltf_mat;
	}

	if (def.has_ior && def.ior >= 0.0f && math::abs(def.ior - 1.5f) > 1e-5f)
	{
		builder.set_material_ior(gltf_mat, def.ior);
	}
	if (def.sheen_color.x > 1e-5f || def.sheen_color.y > 1e-5f || def.sheen_color.z > 1e-5f)
	{
		Vec3 lin_sheen = {
			kmath::srgb_to_linear(def.sheen_color.x),
			kmath::srgb_to_linear(def.sheen_color.y),
			kmath::srgb_to_linear(def.sheen_color.z),
		};
		builder.set_material_sheen(
			gltf_mat,
			color_factor: lin_sheen,
			roughness_factor: math::clamp(def.sheen_roughness, 0.0f, 1.0f)
		);
	}
	if (def.clearcoat > 1e-5f)
	{
		builder.set_material_clearcoat(
			gltf_mat,
			factor: math::clamp(def.clearcoat, 0.0f, 1.0f),
			roughness_factor: math::clamp(def.clearcoat_roughness, 0.0f, 1.0f)
		);
	}
	if (def.anisotropy > 1e-5f)
	{
		float rot = math::is_finite(def.anisotropy_rotation) ? def.anisotropy_rotation : 0.0f;
		builder.set_material_anisotropy(
			gltf_mat,
			strength: math::clamp(def.anisotropy, 0.0f, 1.0f),
			rotation: rot
		);
	}
	if (def.has_specular)
	{
		Vec3 lin_sc = {
			kmath::srgb_to_linear(def.specular_color.x),
			kmath::srgb_to_linear(def.specular_color.y),
			kmath::srgb_to_linear(def.specular_color.z),
		};
		float spec_f = math::clamp(def.specular, 0.0f, 1.0f);
		if (math::abs(spec_f - 1.0f) > 1e-5f
			|| math::abs(lin_sc.x - 1.0f) > 1e-5f
			|| math::abs(lin_sc.y - 1.0f) > 1e-5f
			|| math::abs(lin_sc.z - 1.0f) > 1e-5f)
		{
			builder.set_material_specular(gltf_mat, factor: spec_f, color_factor: lin_sc);
		}
	}
	if (def.transmission > 1e-5f)
	{
		builder.set_material_transmission(gltf_mat, factor: math::clamp(def.transmission, 0.0f, 1.0f));
	}
	if (def.has_volume || def.thickness > 1e-5f || def.attenuation_distance > 1e-5f)
	{
		Vec3f att_srgb = def.effective_attenuation_color();
		Vec3 lin_ac = {
			kmath::srgb_to_linear(att_srgb.x),
			kmath::srgb_to_linear(att_srgb.y),
			kmath::srgb_to_linear(att_srgb.z),
		};
		float thick = math::is_finite(def.thickness) ? math::max(def.thickness, 0.0f) : 0.0f;
		float att_dist = (math::is_finite(def.attenuation_distance) && def.attenuation_distance > 1e-5f)
			? def.attenuation_distance
			: 0.0f;
		if (thick > 1e-5f
			|| att_dist > 1e-5f
			|| math::abs(lin_ac.x - 1.0f) > 1e-5f
			|| math::abs(lin_ac.y - 1.0f) > 1e-5f
			|| math::abs(lin_ac.z - 1.0f) > 1e-5f)
		{
			builder.set_material_volume(
				gltf_mat,
				thickness_factor: thick,
				attenuation_distance: att_dist,
				attenuation_color: lin_ac
			);
		}
	}
	if (math::is_finite(def.dispersion) && def.dispersion > 1e-5f)
	{
		builder.set_material_dispersion(gltf_mat, def.dispersion);
	}

	return gltf_mat;
}

struct TexEncodeOpts @private
{
	TextureFormat format;
	int ktx_quality;
	bool preserve_ktx2;
}

fn tex::MapWriteFormat map_write_format(TextureFormat fmt) @private @inline
{
	switch (fmt)
	{
		case PNG:        return PNG;
		case KTX2:       return KTX2;
		case KTX2_UASTC: return KTX2_UASTC;
		case KTX2_ETC1S: return KTX2_ETC1S;
	}
}

// Per-export deduplication cache for baked textures sharing identical source bytes.
struct CachedTextureEntry @private
{
	ulong hash;
	char[] src_bytes; // borrowed from persistent `BakedPbrTextures` buffer alive for the whole export
	uint width;
	uint height;
	tex::MapRole role;
	bool is_raw_ktx2;
	bool force_opaque;
	uint basis_fmt;
	int sampler_idx;
	uint tex_idx;
}

struct TextureDedupCache @private
{
	Allocator allocator;
	List {CachedTextureEntry} entries;
}

fn void TextureDedupCache.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.entries.init(allocator);
}

fn void TextureDedupCache.free(&self)
{
	if (self.allocator != null) self.entries.free();
	*self = {};
}

fn ulong hash_tex_bytes(char[] data) @private
{
	ulong h = 0xcbf29ce484222325;
	foreach (b : data)
	{
		h ^= (ulong)b;
		h *= 0x100000001b3;
	}
	return kmath::splitmix64(h ^ (ulong)data.len);
}

fn uint? TextureDedupCache.find(
	&self,
	ulong hash,
	char[] src_bytes,
	uint width,
	uint height,
	tex::MapRole role,
	bool is_raw_ktx2,
	bool force_opaque,
	uint basis_fmt,
	int sampler_idx
)
{
	foreach (&e : self.entries)
	{
		if (e.hash == hash
			&& e.width == width
			&& e.height == height
			&& e.role == role
			&& e.is_raw_ktx2 == is_raw_ktx2
			&& e.force_opaque == force_opaque
			&& e.basis_fmt == basis_fmt
			&& e.sampler_idx == sampler_idx
			&& e.src_bytes.len == src_bytes.len
			&& e.src_bytes == src_bytes)
		{
			return e.tex_idx;
		}
	}
	return NOT_FOUND~;
}

fn void TextureDedupCache.insert(
	&self,
	ulong hash,
	char[] src_bytes,
	uint width,
	uint height,
	tex::MapRole role,
	bool is_raw_ktx2,
	bool force_opaque,
	uint basis_fmt,
	int sampler_idx,
	uint tex_idx
)
{
	self.entries.push({
		.hash = hash,
		.src_bytes = src_bytes,
		.width = width,
		.height = height,
		.role = role,
		.is_raw_ktx2 = is_raw_ktx2,
		.force_opaque = force_opaque,
		.basis_fmt = basis_fmt,
		.sampler_idx = sampler_idx,
		.tex_idx = tex_idx,
	});
}

fn uint add_raw_ktx2_texture(
	GltfBuilder* builder,
	String name,
	char[] raw_ktx2,
	int sampler_idx,
	TextureDedupCache* dedup = null
) @private
{
	ulong h = 0;
	if (dedup != null)
	{
		h = hash_tex_bytes(raw_ktx2);
		if (try hit = dedup.find(h, raw_ktx2, 0, 0, ALBEDO, true, false, 0, sampler_idx))
		{
			return hit;
		}
	}
	uint img_idx = builder.add_image(name, raw_ktx2, gltf::ImageType.IMAGE_KTX2);
	builder.require_extension(gltf::TEXTURE_BASISU_EXTENSION);
	uint tex_idx = builder.add_texture(img_idx, sampler_idx, extension: gltf::TEXTURE_BASISU_EXTENSION);
	if (dedup != null)
	{
		dedup.insert(h, raw_ktx2, 0, 0, ALBEDO, true, false, 0, sampler_idx, tex_idx);
	}
	return tex_idx;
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

fn uint? add_encoded_texture(
	GltfBuilder* builder,
	String name,
	image::Image* img,
	tex::KtxHint hint,
	tex::MapRole role,
	int sampler_idx,
	TexEncodeOpts enc,
	bool force_opaque = false,
	TextureDedupCache* dedup = null,
	char[] dedup_src = {}
) @private => @pool()
{
	tex::MapWriteFormat write_fmt = map_write_format(enc.format);
	uint basis_fmt = enc.format == PNG ? 0u : tex::resolve_ktx_codec(write_fmt, hint, role);
	ulong h = 0;
	if (dedup != null && dedup_src.len > 0)
	{
		h = hash_tex_bytes(dedup_src);
		if (try hit = dedup.find(h, dedup_src, img.width, img.height, role, false, force_opaque, basis_fmt, sampler_idx))
		{
			return hit;
		}
	}

	if (enc.format == PNG)
	{
		uint tex_idx = add_png_texture(builder, name, img, sampler_idx)!;
		if (dedup != null && dedup_src.len > 0)
		{
			dedup.insert(h, dedup_src, img.width, img.height, role, false, force_opaque, basis_fmt, sampler_idx, tex_idx);
		}
		return tex_idx;
	}

	if (img.width == 0 || img.height == 0) return EXPORT_WRITE_FAILED~;
	char[]? ktx2_bytes = tex::encode_map_ktx2(
		img,
		hint,
		role,
		write_fmt,
		enc.ktx_quality,
		force_opaque: force_opaque,
		allocator: mem
	);
	if (catch ktx2_bytes) return EXPORT_WRITE_FAILED~;
	defer alloc::free(mem, ktx2_bytes);

	uint img_idx = builder.add_image(name, ktx2_bytes, gltf::ImageType.IMAGE_KTX2);
	builder.require_extension(gltf::TEXTURE_BASISU_EXTENSION);
	uint tex_idx = builder.add_texture(img_idx, sampler_idx, extension: gltf::TEXTURE_BASISU_EXTENSION);
	if (dedup != null && dedup_src.len > 0)
	{
		dedup.insert(h, dedup_src, img.width, img.height, role, false, force_opaque, basis_fmt, sampler_idx, tex_idx);
	}
	return tex_idx;
}

fn uint? add_albedo_png_texture(
	GltfBuilder* builder,
	String name,
	tex::BakedPbrTextures* btex,
	int sampler_idx,
	TextureDedupCache* dedup = null
) @private => @pool()
{
	bool force_opaque = !btex.has_alpha;
	ulong h = 0;
	if (dedup != null && btex.albedo_rgba.len > 0)
	{
		h = hash_tex_bytes(btex.albedo_rgba);
		if (try hit = dedup.find(h, btex.albedo_rgba, btex.width, btex.height, ALBEDO, false, force_opaque, 0u, sampler_idx))
		{
			return hit;
		}
	}

	uint tex_idx;
	if (btex.has_alpha)
	{
		image::Image img = {
			.width = btex.width,
			.height = btex.height,
			.bit_depth = 8,
			.format = RGBA,
			.pixels = btex.albedo_rgba,
		};
		tex_idx = add_png_texture(builder, name, &img, sampler_idx)!;
	}
	else
	{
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
		tex_idx = add_png_texture(builder, name, &img, sampler_idx)!;
	}

	if (dedup != null && btex.albedo_rgba.len > 0)
	{
		dedup.insert(h, btex.albedo_rgba, btex.width, btex.height, ALBEDO, false, force_opaque, 0u, sampler_idx, tex_idx);
	}
	return tex_idx;
}

fn uint? add_albedo_texture(
	GltfBuilder* builder,
	String name,
	tex::BakedPbrTextures* btex,
	int sampler_idx,
	TexEncodeOpts enc,
	TextureDedupCache* dedup = null
) @private
{
	if (enc.format == PNG)
	{
		return add_albedo_png_texture(builder, name, btex, sampler_idx, dedup);
	}
	image::Image img = {
		.width = btex.width,
		.height = btex.height,
		.bit_depth = 8,
		.format = RGBA,
		.pixels = btex.albedo_rgba,
	};
	return add_encoded_texture(
		builder,
		name,
		&img,
		btex.ktx_hint,
		ALBEDO,
		sampler_idx,
		enc,
		force_opaque: !btex.has_alpha,
		dedup: dedup,
		dedup_src: btex.albedo_rgba
	);
}

fn WriteTextureRef texture_ref_transformed(uint tex_idx, tex::BakedPbrTextures* btex, bool emit_transform = false) @private @inline
{
	Vec2 scale = (btex.uv_scale.x != 0.0f || btex.uv_scale.y != 0.0f)
		? (Vec2){ btex.uv_scale.x, btex.uv_scale.y }
		: (Vec2){ 1.0f, 1.0f };
	return {
		.texture = (int)tex_idx,
		.rotation = btex.uv_rot,
		.offset = { btex.uv_offset.x, btex.uv_offset.y },
		.scale = scale,
		.emit_transform = emit_transform,
	};
}

fn WriteTextureRef? add_baked_map_texture(
	GlbExportCtx* ctx,
	String mat_label,
	String suffix,
	tex::BakedPbrTextures* btex,
	char[] pixels,
	image::PixelFormat fmt,
	tex::MapRole role,
	bool emit_xform,
	char[] raw_ktx2 = {},
	bool allow_dedup = false
) @private => @pool()
{
	String tex_name = string::tformat("%s_%s", mat_label, suffix);
	TextureDedupCache* dedup = allow_dedup ? &ctx.dedup : null;
	uint tex_idx;
	if (ctx.enc.preserve_ktx2 && raw_ktx2.len > 0)
	{
		tex_idx = add_raw_ktx2_texture(ctx.builder, tex_name, raw_ktx2, ctx.sampler_idx, dedup);
	}
	else
	{
		image::Image img = {
			.width = btex.width,
			.height = btex.height,
			.bit_depth = 8,
			.format = fmt,
			.pixels = pixels,
		};
		tex_idx = add_encoded_texture(
			ctx.builder,
			tex_name,
			&img,
			btex.ktx_hint,
			role,
			ctx.sampler_idx,
			ctx.enc,
			force_opaque: false,
			dedup: dedup,
			dedup_src: allow_dedup ? pixels : {})!;
	}
	return texture_ref_transformed(tex_idx, btex, emit_xform);
}

fn WriteTextureRef? add_layer_map_texture(
	GlbExportCtx* ctx,
	String mat_label,
	sz layer_idx,
	String suffix,
	uint width,
	uint height,
	tex::KtxHint ktx_hint,
	char[] pixels,
	image::PixelFormat fmt,
	tex::MapRole role,
	Vec2f uv_scale,
	Vec2f uv_offset,
	bool emit_xform,
	char[] raw_ktx2 = {}
) @private => @pool()
{
	String tex_name = string::tformat("%s_layer%d_%s", mat_label, (int)layer_idx, suffix);
	uint tex_idx;
	if (ctx.enc.preserve_ktx2 && raw_ktx2.len > 0)
	{
		tex_idx = add_raw_ktx2_texture(ctx.builder, tex_name, raw_ktx2, ctx.sampler_idx, &ctx.dedup);
	}
	else
	{
		image::Image img = {
			.width = width,
			.height = height,
			.bit_depth = 8,
			.format = fmt,
			.pixels = pixels,
		};
		tex_idx = add_encoded_texture(
			ctx.builder,
			tex_name,
			&img,
			ktx_hint,
			role,
			ctx.sampler_idx,
			ctx.enc,
			force_opaque: false,
			dedup: &ctx.dedup,
			dedup_src: pixels)!;
	}
	Vec2 scale = (uv_scale.x != 0.0f || uv_scale.y != 0.0f)
		? (Vec2){ uv_scale.x, uv_scale.y }
		: (Vec2){ 1.0f, 1.0f };
	return {
		.texture = (int)tex_idx,
		.rotation = 0.0f,
		.offset = { uv_offset.x, uv_offset.y },
		.scale = scale,
		.emit_transform = emit_xform,
	};
}

fn gltf::LayerBlendMode map_export_blend(tex::ExportLayerBlend b) @private @inline
{
	switch (b)
	{
		case MIX:        return MIX;
		case MULTIPLY:   return MULTIPLY;
		case ADD:        return ADD;
		case SUBTRACT:   return SUBTRACT;
		case SCREEN:     return SCREEN;
		case OVERLAY:    return OVERLAY;
		case SOFT_LIGHT: return SOFT_LIGHT;
		case DIFFERENCE: return DIFFERENCE;
		case DARKEN:     return DARKEN;
		case LIGHTEN:    return LIGHTEN;
	}
}

fn gltf::LayerMaskSource map_export_mask_source(tex::ExportLayerMaskSource s) @private @inline
{
	switch (s)
	{
		case NONE:         return NONE;
		case TEXTURE:      return TEXTURE;
		case VERTEX_COLOR: return VERTEX_COLOR;
	}
}

fn gltf::LayerMaskChannel map_export_mask_channel(tex::ExportLayerMaskChannel c) @private @inline
{
	switch (c)
	{
		case R: return R;
		case G: return G;
		case B: return B;
		case A: return A;
	}
}

fn uint? emit_baked_material(
	GlbExportCtx* ctx,
	String part_name,
	bool multi_part,
	bool is_atlas,
	MatId mat_id,
	tex::BakedPbrTextures* btex
) @private => @pool()
{
	GltfBuilder* builder = ctx.builder;
	if (ctx.sampler_idx < 0)
	{
		ctx.sampler_idx = (int)builder.add_texture_sampler();
	}
	TextureDedupCache* active_dedup = &ctx.dedup;

	MaterialDef mat_def = ctx.scene.material_of(mat_id);
	MatAnimFlags anim_flags = ctx.tracker.flags_for(mat_id);
	bool emit_xform = anim_flags.anim_uv;
	String mat_label;
	if (is_atlas)
	{
		mat_label = part_name.len > 0 ? string::tformat("%s_atlas", part_name) : "atlas";
	}
	else
	{
		mat_label = multi_part ? string::tformat("%s_%s", part_name, mat_def.name) : mat_def.name;
	}
	sz pixel_count = (sz)btex.width * (sz)btex.height;

	WriteTextureRef base_color_ref = gltf::NO_TEXTURE_REF;
	if (!btex.omit_albedo)
	{
		uint albedo_tex = (ctx.enc.preserve_ktx2 && btex.raw_albedo_ktx2.len > 0)
			? add_raw_ktx2_texture(builder, string::tformat("%s_albedo", mat_label), btex.raw_albedo_ktx2, ctx.sampler_idx, active_dedup)
			: add_albedo_texture(builder, string::tformat("%s_albedo", mat_label), btex, ctx.sampler_idx, ctx.enc, active_dedup)!;
		base_color_ref = texture_ref_transformed(albedo_tex, btex, emit_xform);
	}

	bool has_orm = !btex.omit_orm && (btex.orm_rgb.len >= pixel_count * 3 || (ctx.enc.preserve_ktx2 && btex.raw_orm_ktx2.len > 0));
	WriteTextureRef orm_ref = gltf::NO_TEXTURE_REF;
	if (has_orm)
	{
		orm_ref = add_baked_map_texture(
			ctx, mat_label, "orm", btex, btex.orm_rgb, RGB, ORM, emit_xform,
			raw_ktx2: btex.raw_orm_ktx2, allow_dedup: true)!;
	}

	bool has_normal = !btex.omit_normal && (btex.normal_rgb.len >= pixel_count * 3 || (ctx.enc.preserve_ktx2 && btex.raw_normal_ktx2.len > 0));
	WriteTextureRef normal_ref = gltf::NO_TEXTURE_REF;
	float normal_scale = (btex.direct_normal_scale > 0.0f) ? btex.direct_normal_scale : 1.0f;
	if (has_normal)
	{
		normal_ref = add_baked_map_texture(
			ctx, mat_label, "normal", btex, btex.normal_rgb, RGB, NORMAL, emit_xform,
			raw_ktx2: btex.raw_normal_ktx2, allow_dedup: true)!;
	}

	bool has_emissive = btex.has_emissive && (btex.emissive_rgb.len >= pixel_count * 3 || (ctx.enc.preserve_ktx2 && btex.raw_emissive_ktx2.len > 0));
	WriteTextureRef emissive_ref = gltf::NO_TEXTURE_REF;
	Vec3 emissive_factor = { 0.0f, 0.0f, 0.0f };
	if (has_emissive)
	{
		emissive_ref = add_baked_map_texture(
			ctx, mat_label, "emissive", btex, btex.emissive_rgb, RGB, EMISSIVE, emit_xform,
			raw_ktx2: btex.raw_emissive_ktx2, allow_dedup: true)!;
		emissive_factor = { 1.0f, 1.0f, 1.0f };
	}

	mesh::AlphaMode eff_mode = (btex.alpha_mode != AUTO) ? btex.alpha_mode : mat_def.alpha_mode;
	float alpha_cutoff = btex.has_alpha_cutoff
		? math::clamp(btex.alpha_cutoff, 0.0f, 1.0f)
		: mat_def.effective_alpha_cutoff();
	gltf::AlphaMode alpha_mode = resolve_export_alpha_mode(eff_mode, btex.has_alpha, anim_flags.anim_alpha);
	float metallic_factor = has_orm ? 1.0f : math::clamp(btex.direct_metallic, 0.0f, 1.0f);
	float roughness_factor = has_orm ? 1.0f : math::clamp(btex.direct_roughness, 0.02f, 1.0f);
	Vec4 base_color_factor = { 1.0f, 1.0f, 1.0f, 1.0f };
	if (btex.has_base_color_tint)
	{
		base_color_factor = {
			kmath::srgb_to_linear(btex.base_color_tint.x),
			kmath::srgb_to_linear(btex.base_color_tint.y),
			kmath::srgb_to_linear(btex.base_color_tint.z),
			1.0f,
		};
	}
	uint gltf_mat = builder.add_material(
		mat_label,
		base_color: base_color_factor,
		metallic: metallic_factor,
		roughness: roughness_factor,
		base_color_texture: base_color_ref,
		double_sided: mat_def.double_sided || btex.double_sided,
		alpha_mode: alpha_mode,
		alpha_cutoff: alpha_cutoff
	);

	// Occlusion (R) and metallic-roughness (G/B) share the single packed ORM texture when present.
	builder.set_material_maps(
		gltf_mat,
		normal: normal_ref,
		normal_scale: normal_scale,
		occlusion: orm_ref,
		emissive: emissive_ref,
		emissive_factor: emissive_factor,
		metallic_roughness: orm_ref
	);

	if (anim_flags.anim_emissive_strength)
	{
		float est = (has_emissive && btex.emissive_strength >= 0.0f) ? btex.emissive_strength : 1.0f;
		builder.set_material_emissive_strength(gltf_mat, est, force_emit: true);
	}
	else if (has_emissive && btex.emissive_strength > 1.0f + 1e-4f)
	{
		builder.set_material_emissive_strength(gltf_mat, btex.emissive_strength);
	}

	ctx.tracker.record_material(
		mat_def.name,
		mat_label,
		gltf_mat,
		{ base_color_factor.x, base_color_factor.y, base_color_factor.z },
		!btex.omit_albedo,
		has_emissive,
		has_normal,
		has_orm,
		has_orm,
		btex.flipbook_cols,
		btex.flipbook_rows,
		btex.flipbook_loop
	);

	if (btex.unlit)
	{
		// Per KHR_materials_unlit, unlit materials omit lighting extensions and their maps.
		builder.set_material_unlit(gltf_mat, true);
		ctx.stats.materials++;
		return gltf_mat;
	}

	if (btex.has_ior && btex.ior >= 0.0f && math::abs(btex.ior - 1.5f) > 1e-5f)
	{
		builder.set_material_ior(gltf_mat, btex.ior);
	}

	if (btex.has_sheen)
	{
		if (btex.has_sheen_texture && btex.sheen_rgba.len >= pixel_count * 4)
		{
			// Preserve alpha (linear sheen roughness) alongside sRGB RGB sheen color.
			WriteTextureRef sheen_ref = add_baked_map_texture(
				ctx, mat_label, "sheen", btex, btex.sheen_rgba, RGBA, SHEEN, emit_xform, allow_dedup: true)!;
			builder.set_material_sheen(
				gltf_mat,
				color_factor: { 1.0f, 1.0f, 1.0f },
				color_texture: sheen_ref,
				roughness_factor: 1.0f,
				roughness_texture: sheen_ref
			);
		}
		else
		{
			Vec3 lin_sheen = {
				kmath::srgb_to_linear(btex.sheen_color_factor.x),
				kmath::srgb_to_linear(btex.sheen_color_factor.y),
				kmath::srgb_to_linear(btex.sheen_color_factor.z),
			};
			builder.set_material_sheen(
				gltf_mat,
				color_factor: lin_sheen,
				roughness_factor: math::clamp(btex.sheen_roughness_factor, 0.0f, 1.0f)
			);
		}
	}

	if (btex.has_clearcoat)
	{
		WriteTextureRef cc_ref = gltf::NO_TEXTURE_REF;
		float cc_factor = math::clamp(btex.clearcoat_factor, 0.0f, 1.0f);
		float cc_rough = math::clamp(btex.clearcoat_roughness_factor, 0.0f, 1.0f);
		if (btex.has_clearcoat_texture && btex.clearcoat_rgb.len >= pixel_count * 3)
		{
			cc_ref = add_baked_map_texture(
				ctx, mat_label, "clearcoat", btex, btex.clearcoat_rgb, RGB, CLEARCOAT, emit_xform, allow_dedup: true)!;
			cc_factor = 1.0f;
			cc_rough = 1.0f;
		}

		WriteTextureRef cc_norm_ref = gltf::NO_TEXTURE_REF;
		if (btex.has_clearcoat_normal && btex.clearcoat_normal_rgb.len >= pixel_count * 3)
		{
			cc_norm_ref = add_baked_map_texture(
				ctx, mat_label, "clearcoat_normal", btex, btex.clearcoat_normal_rgb, RGB, CLEARCOAT_NORMAL, emit_xform, allow_dedup: true)!;
		}

		builder.set_material_clearcoat(
			gltf_mat,
			factor: cc_factor,
			texture: cc_ref,
			roughness_factor: cc_rough,
			roughness_texture: cc_ref,
			normal_texture: cc_norm_ref,
			normal_scale: 1.0f
		);
	}

	if (btex.has_anisotropy)
	{
		if (btex.has_anisotropy_texture && btex.anisotropy_rgb.len >= pixel_count * 3)
		{
			WriteTextureRef aniso_ref = add_baked_map_texture(
				ctx, mat_label, "anisotropy", btex, btex.anisotropy_rgb, RGB, ANISOTROPY, emit_xform, allow_dedup: true)!;
			builder.set_material_anisotropy(
				gltf_mat,
				strength: 1.0f,
				rotation: 0.0f,
				texture: aniso_ref
			);
		}
		else
		{
			float rot = math::is_finite(btex.anisotropy_rotation) ? btex.anisotropy_rotation : 0.0f;
			builder.set_material_anisotropy(
				gltf_mat,
				strength: math::clamp(btex.anisotropy_strength, 0.0f, 1.0f),
				rotation: rot
			);
		}
	}

	if (btex.has_specular)
	{
		if (btex.has_specular_texture && btex.specular_rgba.len >= pixel_count * 4)
		{
			// Preserve alpha (linear specularFactor) alongside sRGB RGB specularColor.
			WriteTextureRef spec_ref = add_baked_map_texture(
				ctx, mat_label, "specular", btex, btex.specular_rgba, RGBA, SPECULAR, emit_xform, allow_dedup: true)!;
			builder.set_material_specular(
				gltf_mat,
				factor: 1.0f,
				texture: spec_ref,
				color_factor: { 1.0f, 1.0f, 1.0f },
				color_texture: spec_ref
			);
		}
		else
		{
			Vec3 lin_sc = {
				kmath::srgb_to_linear(btex.specular_color_factor.x),
				kmath::srgb_to_linear(btex.specular_color_factor.y),
				kmath::srgb_to_linear(btex.specular_color_factor.z),
			};
			builder.set_material_specular(
				gltf_mat,
				factor: math::clamp(btex.specular_factor, 0.0f, 1.0f),
				color_factor: lin_sc
			);
		}
	}

	WriteTextureRef tv_ref = gltf::NO_TEXTURE_REF;
	if (((btex.has_transmission && btex.has_transmission_texture)
		|| (btex.has_volume && btex.has_thickness_texture))
		&& btex.transmission_volume_rgb.len >= pixel_count * 3)
	{
		// R carries transmissionFactor and G carries normalized thicknessFactor in one shared map.
		tv_ref = add_baked_map_texture(
			ctx, mat_label, "transmission_volume", btex, btex.transmission_volume_rgb, RGB, TRANSMISSION_VOLUME, emit_xform, allow_dedup: true)!;
	}

	if (btex.has_transmission)
	{
		if (btex.has_transmission_texture && tv_ref.texture >= 0)
		{
			builder.set_material_transmission(gltf_mat, factor: 1.0f, texture: tv_ref);
		}
		else
		{
			builder.set_material_transmission(
				gltf_mat,
				factor: math::clamp(btex.transmission_factor, 0.0f, 1.0f)
			);
		}
	}

	if (btex.has_volume)
	{
		Vec3 lin_ac = {
			kmath::srgb_to_linear(btex.attenuation_color.x),
			kmath::srgb_to_linear(btex.attenuation_color.y),
			kmath::srgb_to_linear(btex.attenuation_color.z),
		};
		float thick = math::is_finite(btex.thickness_factor) ? math::max(btex.thickness_factor, 0.0f) : 0.0f;
		float att_dist = (math::is_finite(btex.attenuation_distance) && btex.attenuation_distance > 1e-5f)
			? btex.attenuation_distance
			: 0.0f;
		WriteTextureRef thick_ref = (btex.has_thickness_texture && tv_ref.texture >= 0)
			? tv_ref
			: gltf::NO_TEXTURE_REF;
		builder.set_material_volume(
			gltf_mat,
			thickness_factor: thick,
			thickness_texture: thick_ref,
			attenuation_distance: att_dist,
			attenuation_color: lin_ac
		);
	}

	if (math::is_finite(btex.dispersion) && btex.dispersion > 1e-5f)
	{
		builder.set_material_dispersion(gltf_mat, btex.dispersion);
	}

	bool has_height = btex.has_height && btex.bump_distance > 0.0f
		&& (btex.height_gray.len >= pixel_count || (ctx.enc.preserve_ktx2 && btex.raw_height_ktx2.len > 0));
	bool has_export_layers = btex.export_layers.len > 0;
	if (has_height || has_export_layers)
	{
		WriteTextureRef height_ref = gltf::NO_TEXTURE_REF;
		gltf::LayerBump base_bump = gltf::DEFAULT_LAYER_BUMP;
		if (has_height)
		{
			height_ref = add_baked_map_texture(
				ctx, mat_label, "height", btex, btex.height_gray, GRAYSCALE, HEIGHT, emit_xform,
				raw_ktx2: btex.raw_height_ktx2, allow_dedup: true)!;
			float bump_str = math::is_finite(btex.bump_strength) ? math::max(btex.bump_strength, 0.0f) : 1.0f;
			base_bump = { .strength = bump_str, .distance = btex.bump_distance };
		}
		uint stack = builder.add_material_layers(gltf_mat, height: height_ref, bump: base_bump);

		foreach (li, &el : btex.export_layers)
		{
			gltf::WriteMaterialLayer wl = gltf::material_layer(el.name);
			wl.enabled = el.enabled;
			wl.blend_mode = map_export_blend(el.blend_mode);
			wl.opacity = math::clamp(el.opacity, 0.0f, 1.0f);
			wl.baseColorFactor = {
				kmath::srgb_to_linear(el.base_color_factor.x),
				kmath::srgb_to_linear(el.base_color_factor.y),
				kmath::srgb_to_linear(el.base_color_factor.z),
				math::clamp(el.base_color_factor.w, 0.0f, 1.0f),
			};

			if (el.has_surface_factors || el.orm_rgb.len > 0)
			{
				wl.roughnessFactor = math::clamp(el.rough_factor, 0.0f, 1.0f);
				wl.metallicFactor = math::clamp(el.metal_factor, 0.0f, 1.0f);
			}

			if (el.emissive_strength > 0.0f
				&& (el.emissive_rgb.len > 0 || el.emissive_factor.x > 0.0f || el.emissive_factor.y > 0.0f || el.emissive_factor.z > 0.0f))
			{
				wl.emissiveFactor = {
					kmath::srgb_to_linear(el.emissive_factor.x) * el.emissive_strength,
					kmath::srgb_to_linear(el.emissive_factor.y) * el.emissive_strength,
					kmath::srgb_to_linear(el.emissive_factor.z) * el.emissive_strength,
				};
			}

			bool el_xform = el.has_uv_transform
				|| math::abs(el.uv_scale.x - 1.0f) > 1e-5f
				|| math::abs(el.uv_scale.y - 1.0f) > 1e-5f
				|| math::abs(el.uv_offset.x) > 1e-5f
				|| math::abs(el.uv_offset.y) > 1e-5f;
			sz el_px = (sz)el.width * (sz)el.height;

			if (el.albedo_rgba.len >= el_px * 4 && el_px > 0)
			{
				wl.baseColorTexture = add_layer_map_texture(
					ctx, mat_label, li, "albedo", el.width, el.height, btex.ktx_hint,
					el.albedo_rgba, RGBA, ALBEDO, el.uv_scale, el.uv_offset, el_xform,
					raw_ktx2: el.raw_albedo_ktx2)!;
			}
			if (el.orm_rgb.len >= el_px * 3 && el_px > 0)
			{
				wl.metallicRoughnessTexture = add_layer_map_texture(
					ctx, mat_label, li, "orm", el.width, el.height, btex.ktx_hint,
					el.orm_rgb, RGB, ORM, el.uv_scale, el.uv_offset, el_xform)!;
			}
			if (el.normal_rgb.len >= el_px * 3 && el_px > 0)
			{
				wl.normalTexture = add_layer_map_texture(
					ctx, mat_label, li, "normal", el.width, el.height, btex.ktx_hint,
					el.normal_rgb, RGB, NORMAL, el.uv_scale, el.uv_offset, el_xform,
					raw_ktx2: el.raw_normal_ktx2)!;
			}
			if (el.emissive_rgb.len >= el_px * 3 && el_px > 0)
			{
				wl.emissiveTexture = add_layer_map_texture(
					ctx, mat_label, li, "emissive", el.width, el.height, btex.ktx_hint,
					el.emissive_rgb, RGB, EMISSIVE, el.uv_scale, el.uv_offset, el_xform)!;
			}
			if (el.height_gray.len >= el_px && el_px > 0 && (el.bump_distance > 0.0f || el.height_blend > 0.0f))
			{
				wl.heightTexture = add_layer_map_texture(
					ctx, mat_label, li, "height", el.width, el.height, btex.ktx_hint,
					el.height_gray, GRAYSCALE, HEIGHT, el.uv_scale, el.uv_offset, el_xform)!;
				if (el.bump_distance > 0.0f)
				{
					wl.bump = {
						.strength = math::is_finite(el.bump_strength) ? math::max(el.bump_strength, 0.0f) : 1.0f,
						.distance = el.bump_distance,
					};
				}
				else
				{
					// Explicitly zero bump so viewers don't apply glTF's default 1m parallax relief.
					wl.bump = { .strength = 0.0f, .distance = 0.0f };
				}
			}
			wl.height_blend = el.height_blend;
			wl.height_offset = el.height_offset;
			wl.detail_strength = el.detail_strength;
			if (el.detail_gray.len >= el_px && el_px > 0)
			{
				bool detail_xform = el.has_detail_uv_transform
					|| math::abs(el.detail_uv_scale.x - 1.0f) > 1e-5f
					|| math::abs(el.detail_uv_scale.y - 1.0f) > 1e-5f
					|| math::abs(el.detail_uv_offset.x) > 1e-5f
					|| math::abs(el.detail_uv_offset.y) > 1e-5f;
				wl.detailTexture = add_layer_map_texture(
					ctx, mat_label, li, "detail", el.width, el.height, btex.ktx_hint,
					el.detail_gray, GRAYSCALE, MASK, el.detail_uv_scale, el.detail_uv_offset, detail_xform)!;
			}

			wl.mask.source = map_export_mask_source(el.mask_source);
			wl.mask.channel = map_export_mask_channel(el.mask_channel);
			wl.mask.invert = el.mask_invert;
			wl.mask.attribute = el.mask_attribute;
			if (el.mask_source == TEXTURE && el.mask_gray.len >= el_px && el_px > 0)
			{
				bool mask_xform = el.has_mask_uv_transform
					|| math::abs(el.mask_uv_scale.x - 1.0f) > 1e-5f
					|| math::abs(el.mask_uv_scale.y - 1.0f) > 1e-5f
					|| math::abs(el.mask_uv_offset.x) > 1e-5f
					|| math::abs(el.mask_uv_offset.y) > 1e-5f;
				wl.mask.texture = add_layer_map_texture(
					ctx, mat_label, li, "mask", el.width, el.height, btex.ktx_hint,
					el.mask_gray, GRAYSCALE, MASK, el.mask_uv_scale, el.mask_uv_offset, mask_xform)!;
			}

			builder.add_layer(stack, wl);
		}
	}

	ctx.stats.materials++;
	return gltf_mat;
}

// Per-mesh dequantization box mapping signed normalized int16 positions back to local meters.
struct QuantizeTransform @private
{
	bool enabled;
	Vec3 center;
	Vec3 scale;
	bool[3] flat; // true on degenerate axes (half-extent < 1e-7) so node scale stays strictly positive
}

fn short quantize_snorm16(float x) @private @inline
{
	if (!math::is_finite(x)) return 0;
	int q = (int)math::round(math::clamp(x, -1.0f, 1.0f) * 32767.0f);
	return (short)math::clamp(q, -32767, 32767);
}

fn ichar quantize_snorm8(float x) @private @inline
{
	if (!math::is_finite(x)) return 0;
	int q = (int)math::round(math::clamp(x, -1.0f, 1.0f) * 127.0f);
	return (ichar)math::clamp(q, -127, 127);
}

fn ushort quantize_unorm16(float x) @private @inline
{
	if (!math::is_finite(x)) return 0;
	int q = (int)math::round(math::clamp(x, 0.0f, 1.0f) * 65535.0f);
	return (ushort)math::clamp(q, 0, 65535);
}

fn QuantizeTransform quantize_transform_from_bounds(Vec3 pmin, Vec3 pmax) @private
{
	Vec3 center = (pmin + pmax) * 0.5f;
	Vec3 half_ext = (pmax - pmin) * 0.5f;
	QuantizeTransform qt = {
		.enabled = true,
		.center = center,
		.scale = { 1.0f, 1.0f, 1.0f },
	};
	for (sz k = 0; k < 3; k++)
	{
		if (!math::is_finite(qt.center[k])) qt.center[k] = 0.0f;
		if (!math::is_finite(half_ext[k]) || half_ext[k] < 1e-7f)
		{
			qt.scale[k] = 1.0f;
			qt.flat[k] = true;
		}
		else
		{
			qt.scale[k] = half_ext[k];
			qt.flat[k] = false;
		}
	}
	return qt;
}

fn void extend_tri_bounds(
	TriMesh* tri,
	Vec3 pos_offset,
	bool* has_bounds,
	Vec3* pmin,
	Vec3* pmax
) @private
{
	sz vert_count = tri.positions.len();
	sz tri_count = math::min(tri.tri_materials.len(), tri.indices.len() / 3);
	if (vert_count == 0 || tri_count == 0) return;
	for (sz i = 0; i < tri_count * 3; i++)
	{
		Vec3 p = tri.positions[(sz)tri.indices[i]] + pos_offset;
		if (!*has_bounds)
		{
			*pmin = p;
			*pmax = p;
			*has_bounds = true;
		}
		else
		{
			*pmin = math::min(*pmin, p);
			*pmax = math::max(*pmax, p);
		}
	}
}

fn QuantizeTransform compute_tri_quantize_transform(TriMesh* tri, Vec3 pos_offset) @private
{
	bool has_bounds = false;
	Vec3 pmin = { 0.0f, 0.0f, 0.0f };
	Vec3 pmax = { 0.0f, 0.0f, 0.0f };
	extend_tri_bounds(tri, pos_offset, &has_bounds, &pmin, &pmax);
	return quantize_transform_from_bounds(pmin, pmax);
}

fn bool uvs_fit_unorm16(Vec2[] data) @private
{
	const float EPS = 1e-5f;
	foreach (uv : data)
	{
		if (!math::is_finite(uv.x) || !math::is_finite(uv.y)) return false;
		if (uv.x < -EPS || uv.x > 1.0f + EPS || uv.y < -EPS || uv.y > 1.0f + EPS) return false;
	}
	return true;
}

fn uint add_quantized_positions(GltfBuilder* builder, Vec3[] data, QuantizeTransform qt) @private
{
	sz offset = builder.begin_view();
	short[3] qmin = { 32767, 32767, 32767 };
	short[3] qmax = { -32767, -32767, -32767 };
	foreach (p : data)
	{
		short qx = qt.flat[0] ? 0 : quantize_snorm16((p.x - qt.center.x) / qt.scale.x);
		short qy = qt.flat[1] ? 0 : quantize_snorm16((p.y - qt.center.y) / qt.scale.y);
		short qz = qt.flat[2] ? 0 : quantize_snorm16((p.z - qt.center.z) / qt.scale.z);
		if (qx < qmin[0]) qmin[0] = qx;
		if (qy < qmin[1]) qmin[1] = qy;
		if (qz < qmin[2]) qmin[2] = qz;
		if (qx > qmax[0]) qmax[0] = qx;
		if (qy > qmax[1]) qmax[1] = qy;
		if (qz > qmax[2]) qmax[2] = qz;
		builder.append_u16((ushort)qx);
		builder.append_u16((ushort)qy);
		builder.append_u16((ushort)qz);
		// 2-byte pad keeps every VEC3 SHORT element 4-byte aligned (byteStride = 8).
		builder.append_u16(0);
	}
	uint view = builder.end_view(offset, gltf::ARRAY_BUFFER_TARGET, stride: 8);
	uint acc_idx = builder.add_accessor(view, DataType.SHORT, AccessorType.VEC3, (uint)data.len, normalized: true);
	WriteAccessor* acc = builder.accessors.get_ref((sz)acc_idx);
	acc.has_bounds = true;
	if (data.len > 0)
	{
		// Per KHR_mesh_quantization, accessor min/max store the raw encoded integer bounds.
		acc.min[0] = (float)qmin[0];
		acc.min[1] = (float)qmin[1];
		acc.min[2] = (float)qmin[2];
		acc.max[0] = (float)qmax[0];
		acc.max[1] = (float)qmax[1];
		acc.max[2] = (float)qmax[2];
	}
	return acc_idx;
}

fn uint add_quantized_normals(GltfBuilder* builder, Vec3[] data) @private
{
	sz offset = builder.begin_view();
	foreach (n : data)
	{
		Vec3 u = kmath::vec3f_safe_norm(n);
		if (u.dot(u) < 0.5f) u = { 0.0f, 1.0f, 0.0f };
		// 1-byte pad keeps every VEC3 BYTE element 4-byte aligned (byteStride = 4).
		char[4] bytes = {
			(char)quantize_snorm8(u.x),
			(char)quantize_snorm8(u.y),
			(char)quantize_snorm8(u.z),
			0,
		};
		builder.bin.append_bytes(bytes[..]);
	}
	uint view = builder.end_view(offset, gltf::ARRAY_BUFFER_TARGET, stride: 4);
	return builder.add_accessor(view, DataType.ICHAR, AccessorType.VEC3, (uint)data.len, normalized: true);
}

fn uint add_quantized_tangents(GltfBuilder* builder, Vec4[] data) @private
{
	sz offset = builder.begin_view();
	foreach (t : data)
	{
		Vec3 u = kmath::vec3f_safe_norm({ t.x, t.y, t.z });
		if (u.dot(u) < 0.5f) u = { 1.0f, 0.0f, 0.0f };
		ichar w = t.w < 0.0f ? (ichar)-127 : (ichar)127;
		char[4] bytes = {
			(char)quantize_snorm8(u.x),
			(char)quantize_snorm8(u.y),
			(char)quantize_snorm8(u.z),
			(char)w,
		};
		builder.bin.append_bytes(bytes[..]);
	}
	uint view = builder.end_view(offset, gltf::ARRAY_BUFFER_TARGET);
	return builder.add_accessor(view, DataType.ICHAR, AccessorType.VEC4, (uint)data.len, normalized: true);
}

fn uint add_quantized_uvs(GltfBuilder* builder, Vec2[] data) @private
{
	if (!uvs_fit_unorm16(data))
	{
		// Preserve tiled or negative UVs outside [0, 1] without clamping.
		return builder.add_vec2(data);
	}
	sz offset = builder.begin_view();
	foreach (uv : data)
	{
		builder.append_u16(quantize_unorm16(uv.x));
		builder.append_u16(quantize_unorm16(uv.y));
	}
	uint view = builder.end_view(offset, gltf::ARRAY_BUFFER_TARGET);
	return builder.add_accessor(view, DataType.USHORT, AccessorType.VEC2, (uint)data.len, normalized: true);
}

fn bool is_batchable_flat_material(MaterialDef def) @private
{
	if (def.double_sided || def.unlit) return false;
	if (def.alpha_mode != AUTO && def.alpha_mode != OPAQUE) return false;
	if (math::clamp(def.base_color.w, 0.0f, 1.0f) < 0.999f) return false;
	if (math::clamp(def.metallic, 0.0f, 1.0f) >= 0.05f) return false;
	if (math::clamp(def.roughness, 0.0f, 1.0f) < 0.45f) return false;
	if (def.emissive.x > 0.0f || def.emissive.y > 0.0f || def.emissive.z > 0.0f) return false;
	if (def.has_ior && def.ior >= 0.0f && math::abs(def.ior - 1.5f) > 1e-5f) return false;
	if (def.sheen_color.x > 1e-5f || def.sheen_color.y > 1e-5f || def.sheen_color.z > 1e-5f) return false;
	if (def.clearcoat > 1e-5f) return false;
	if (def.anisotropy > 1e-5f) return false;
	if (def.has_specular)
	{
		float spec_f = math::clamp(def.specular, 0.0f, 1.0f);
		if (math::abs(spec_f - 1.0f) > 1e-5f
			|| math::abs(def.specular_color.x - 1.0f) > 1e-5f
			|| math::abs(def.specular_color.y - 1.0f) > 1e-5f
			|| math::abs(def.specular_color.z - 1.0f) > 1e-5f)
		{
			return false;
		}
	}
	if (def.transmission > 1e-5f) return false;
	if (def.has_volume || def.thickness > 1e-5f || def.attenuation_distance > 1e-5f) return false;
	if (math::is_finite(def.dispersion) && def.dispersion > 1e-5f) return false;
	return true;
}

fn bool bucket_has_textures(GlbExportCtx* ctx, MatId mid, tex::BakedPart* baked_part) @private
{
	if (ctx.shared_mat_override >= 0) return true;
	if (baked_part != null && (@ok(baked_part.find_texture(mid)) || @ok(baked_part.find_shared_tex_ref(mid)))) return true;
	if (ctx.opts.baked != null && @ok(ctx.opts.baked.find_shared_texture(mid))) return true;
	return false;
}

fn bool bucket_uses_vcolor_mask(GlbExportCtx* ctx, MatId mid, tex::BakedPart* baked_part) @private
{
	if (ctx.shared_mat_override >= 0) return false;
	if (baked_part != null)
	{
		if (try btex = baked_part.find_texture(mid))
		{
			foreach (&el : btex.export_layers)
			{
				if (el.mask_source == VERTEX_COLOR && (el.mask_attribute.len == 0 || el.mask_attribute == "COLOR_0")) return true;
			}
			return false;
		}
		if (try pref = baked_part.find_shared_tex_ref(mid))
		{
			if (ctx.opts.baked != null && pref.owner_part_idx < ctx.opts.baked.parts.len())
			{
				tex::BakedPart* owner = ctx.opts.baked.parts.get_ref(pref.owner_part_idx);
				if (pref.owner_tex_idx < owner.textures.len())
				{
					tex::BakedPbrTextures* obtex = owner.textures.get_ref(pref.owner_tex_idx);
					foreach (&el : obtex.export_layers)
					{
						if (el.mask_source == VERTEX_COLOR && (el.mask_attribute.len == 0 || el.mask_attribute == "COLOR_0")) return true;
					}
					return false;
				}
			}
		}
	}
	if (ctx.opts.baked != null)
	{
		if (try sbtex = ctx.opts.baked.find_shared_texture(mid))
		{
			foreach (&el : sbtex.export_layers)
			{
				if (el.mask_source == VERTEX_COLOR && (el.mask_attribute.len == 0 || el.mask_attribute == "COLOR_0")) return true;
			}
		}
	}
	return false;
}

// Core glTF 2.0 linear RGBA vertex colors encoded as normalized UNSIGNED_SHORT VEC4 (16-bit precision for dark linear values).
fn uint add_vertex_colors(GltfBuilder* builder, Vec4[] data) @private
{
	sz offset = builder.begin_view();
	foreach (c : data)
	{
		builder.append_u16(quantize_unorm16(c.x));
		builder.append_u16(quantize_unorm16(c.y));
		builder.append_u16(quantize_unorm16(c.z));
		builder.append_u16(quantize_unorm16(c.w));
	}
	uint view = builder.end_view(offset, gltf::ARRAY_BUFFER_TARGET);
	return builder.add_accessor(view, DataType.USHORT, AccessorType.VEC4, (uint)data.len, normalized: true);
}

fn sz append_base_prim_attrs(
	GltfBuilder* builder,
	WriteAttribute[] attrs,
	Vec3[] positions,
	Vec3[] normals,
	Vec2[] uvs,
	QuantizeTransform qt
) @private
{
	sz count = 0;
	if (qt.enabled)
	{
		builder.require_extension(MESH_QUANTIZATION_EXTENSION);
		attrs[count++] = { .name = "POSITION", .accessor = add_quantized_positions(builder, positions, qt) };
		attrs[count++] = { .name = "NORMAL", .accessor = add_quantized_normals(builder, normals) };
		if (uvs.len > 0)
		{
			attrs[count++] = { .name = "TEXCOORD_0", .accessor = add_quantized_uvs(builder, uvs) };
		}
	}
	else
	{
		attrs[count++] = { .name = "POSITION", .accessor = builder.add_positions(positions) };
		attrs[count++] = { .name = "NORMAL", .accessor = builder.add_vec3(normals) };
		if (uvs.len > 0)
		{
			attrs[count++] = { .name = "TEXCOORD_0", .accessor = builder.add_vec2(uvs) };
		}
	}
	return count;
}

fn void emit_batched_flat_primitive(
	GlbExportCtx* ctx,
	uint gltf_mesh,
	TriMesh* tri,
	Vec3 pos_offset,
	MatId[] prim_mats,
	sz[] offsets,
	sz[] mat_counts,
	sz[] ordered_tris,
	bool[] is_batchable,
	bool has_uvs,
	bool multiply_vcolor_tint,
	bool emit_skin,
	uint[] remap,
	uint[] seen,
	QuantizeTransform qt
) @private => @pool()
{
	sz total_tris = 0;
	for (sz b = 0; b < prim_mats.len; b++)
	{
		if (is_batchable[b]) total_tris += mat_counts[b];
	}
	if (total_tris == 0) return;

	List {Vec3} raw_pos;
	raw_pos.tinit();
	List {Vec3} raw_norm;
	raw_norm.tinit();
	List {Vec2} raw_uv;
	if (has_uvs) raw_uv.tinit();
	List {Vec4} raw_col;
	raw_col.tinit();
	List {mesh::SkinInfluence} raw_skin;
	if (emit_skin) raw_skin.tinit();
	List {uint} raw_idx;
	raw_idx.tinit(total_tris * 3);

	double weighted_rgh = 0.0;
	double total_area = 0.0;
	double tri_rgh_sum = 0.0;

	// Compact per material bucket first so vertices shared across a material seam split cleanly with zero color bleed.
	for (sz b = 0; b < prim_mats.len; b++)
	{
		if (!is_batchable[b]) continue;
		MaterialDef def = ctx.scene.material_of(prim_mats[b]);
		Vec4 lin_color = {
			kmath::srgb_to_linear(def.base_color.x),
			kmath::srgb_to_linear(def.base_color.y),
			kmath::srgb_to_linear(def.base_color.z),
			1.0f,
		};
		float rgh = math::clamp(def.roughness, 0.0f, 1.0f);
		uint tag = (uint)(b + 1);
		sz[] bucket_tris = ordered_tris[offsets[b]:mat_counts[b]];

		double bucket_area = 0.0;
		foreach (ti : bucket_tris)
		{
			uint i0 = tri.indices[ti * 3 + 0];
			uint i1 = tri.indices[ti * 3 + 1];
			uint i2 = tri.indices[ti * 3 + 2];
			Vec3 e1 = tri.positions[(sz)i1] - tri.positions[(sz)i0];
			Vec3 e2 = tri.positions[(sz)i2] - tri.positions[(sz)i0];
			Vec3 cr = e1.cross(e2);
			double area = 0.5 * math::sqrt((double)cr.dot(cr));
			if (math::is_finite(area) && area > 0.0) bucket_area += area;

			uint[3] tri_v = { i0, i1, i2 };
			foreach (src : tri_v)
			{
				uint dst;
				if (seen[src] == tag)
				{
					dst = remap[src];
				}
				else
				{
					dst = (uint)raw_pos.len();
					seen[src] = tag;
					remap[src] = dst;
					raw_pos.push(tri.positions[(sz)src] + pos_offset);
					raw_norm.push(tri.normals[(sz)src]);
					if (has_uvs) raw_uv.push(tri.uvs[(sz)src]);
					Vec4 out_col = lin_color;
					if (multiply_vcolor_tint)
					{
						Vec4 tint = tri.colors[(sz)src];
						out_col = {
							math::clamp(lin_color.x * tint.x, 0.0f, 1.0f),
							math::clamp(lin_color.y * tint.y, 0.0f, 1.0f),
							math::clamp(lin_color.z * tint.z, 0.0f, 1.0f),
							lin_color.w,
						};
					}
					raw_col.push(out_col);
					if (emit_skin) raw_skin.push(tri.skin[(sz)src]);
				}
				raw_idx.push(dst);
			}
		}

		weighted_rgh += bucket_area * (double)rgh;
		total_area += bucket_area;
		tri_rgh_sum += (double)bucket_tris.len * (double)rgh;
	}

	sz raw_vert_count = raw_pos.len();
	mesh::optimize_vertex_cache(raw_idx.array_view(), raw_vert_count);

	List {Vec3} prim_pos;
	prim_pos.tinit(raw_vert_count);
	List {Vec3} prim_norm;
	prim_norm.tinit(raw_vert_count);
	List {Vec2} prim_uv;
	if (has_uvs) prim_uv.tinit(raw_vert_count);
	List {Vec4} prim_col;
	prim_col.tinit(raw_vert_count);
	List {ushort} prim_joints;
	List {float} prim_weights;
	if (emit_skin)
	{
		prim_joints.tinit(raw_vert_count * 4);
		prim_weights.tinit(raw_vert_count * 4);
	}
	List {uint} prim_idx;
	prim_idx.tinit(raw_idx.len());

	uint[] compact_remap = alloc::new_array(tmem, uint, raw_vert_count);
	bool[] compact_seen = alloc::new_array(tmem, bool, raw_vert_count);
	foreach (v : raw_idx)
	{
		uint dst;
		if (compact_seen[v])
		{
			dst = compact_remap[v];
		}
		else
		{
			dst = (uint)prim_pos.len();
			compact_seen[v] = true;
			compact_remap[v] = dst;
			prim_pos.push(raw_pos[(sz)v]);
			prim_norm.push(raw_norm[(sz)v]);
			if (has_uvs) prim_uv.push(raw_uv[(sz)v]);
			prim_col.push(raw_col[(sz)v]);
			if (emit_skin)
			{
				mesh::SkinInfluence inf = raw_skin[(sz)v];
				for (sz s = 0; s < 4; s++)
				{
					prim_joints.push(inf.joints[s]);
					prim_weights.push(inf.weights[s]);
				}
			}
		}
		prim_idx.push(dst);
	}

	float avg_roughness = total_area > 1e-12
		? (float)(weighted_rgh / total_area)
		: (float)(tri_rgh_sum / (double)total_tris);
	uint gltf_mat = ctx.flat_batch.resolve(ctx.builder, avg_roughness, &ctx.stats);

	WriteAttribute[6] attrs;
	sz attr_count = append_base_prim_attrs(
		ctx.builder,
		attrs[..],
		prim_pos.array_view(),
		prim_norm.array_view(),
		has_uvs ? prim_uv.array_view() : (Vec2[]){},
		qt
	);
	attrs[attr_count++] = { .name = "COLOR_0", .accessor = add_vertex_colors(ctx.builder, prim_col.array_view()) };
	if (emit_skin)
	{
		attrs[attr_count++] = { .name = "JOINTS_0", .accessor = ctx.builder.add_joints(prim_joints.array_view()) };
		attrs[attr_count++] = { .name = "WEIGHTS_0", .accessor = ctx.builder.add_weights(prim_weights.array_view()) };
	}

	uint idx_acc = ctx.builder.add_indices(prim_idx.array_view());
	ctx.builder.add_primitive(gltf_mesh, attrs[0:attr_count], indices: (int)idx_acc, material: (int)gltf_mat);

	ctx.stats.primitives++;
	ctx.stats.vertices += prim_pos.len();
	ctx.stats.triangles += total_tris;
}

fn void emit_primitive_bucket(
	GlbExportCtx* ctx,
	uint gltf_mesh,
	uint gltf_mat,
	TriMesh* tri,
	Vec3 pos_offset,
	sz[] bucket_tris,
	bool has_uvs,
	bool has_tangents,
	bool has_colors,
	bool has_masks,
	bool emit_skin,
	uint[] remap,
	uint[] seen,
	uint tag,
	QuantizeTransform qt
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
	List {Vec4} prim_col;
	if (has_colors) prim_col.tinit();
	List {Vec4} prim_mask;
	if (has_masks) prim_mask.tinit();
	List {ushort} prim_joints;
	List {float} prim_weights;
	if (emit_skin)
	{
		prim_joints.tinit();
		prim_weights.tinit();
	}
	List {uint} prim_idx;
	prim_idx.tinit(bucket_tris.len * 3);

	// Cache-order the triangles first; compacting in that order then numbers vertices by
	// first use, so attribute fetches also stream sequentially.
	List {uint} src_idx;
	src_idx.tinit(bucket_tris.len * 3);
	foreach (ti : bucket_tris) src_idx.push_all(tri.indices.array_view()[ti * 3 : 3]);
	mesh::optimize_vertex_cache(src_idx.array_view(), tri.positions.len());

	foreach (src : src_idx)
	{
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
			prim_pos.push(tri.positions[(sz)src] + pos_offset);
			prim_norm.push(tri.normals[(sz)src]);
			if (has_uvs) prim_uv.push(tri.uvs[(sz)src]);
			if (has_tangents) prim_tan.push(tri.tangents[(sz)src]);
			if (has_colors) prim_col.push(tri.colors[(sz)src]);
			if (has_masks) prim_mask.push(tri.masks[(sz)src]);
			if (emit_skin)
			{
				mesh::SkinInfluence inf = tri.skin[(sz)src];
				for (sz s = 0; s < 4; s++)
				{
					prim_joints.push(inf.joints[s]);
					prim_weights.push(inf.weights[s]);
				}
			}
		}
		prim_idx.push(dst);
	}

	WriteAttribute[8] attrs;
	sz attr_count = append_base_prim_attrs(
		ctx.builder,
		attrs[..],
		prim_pos.array_view(),
		prim_norm.array_view(),
		has_uvs ? prim_uv.array_view() : (Vec2[]){},
		qt
	);
	if (has_tangents)
	{
		uint tan_acc = qt.enabled
			? add_quantized_tangents(ctx.builder, prim_tan.array_view())
			: ctx.builder.add_vec4(prim_tan.array_view());
		attrs[attr_count++] = { .name = "TANGENT", .accessor = tan_acc };
	}
	if (has_colors)
	{
		attrs[attr_count++] = { .name = "COLOR_0", .accessor = add_vertex_colors(ctx.builder, prim_col.array_view()) };
	}
	if (has_masks)
	{
		attrs[attr_count++] = { .name = "COLOR_1", .accessor = add_vertex_colors(ctx.builder, prim_mask.array_view()) };
	}
	if (emit_skin)
	{
		attrs[attr_count++] = { .name = "JOINTS_0", .accessor = ctx.builder.add_joints(prim_joints.array_view()) };
		attrs[attr_count++] = { .name = "WEIGHTS_0", .accessor = ctx.builder.add_weights(prim_weights.array_view()) };
	}

	uint idx_acc = ctx.builder.add_indices(prim_idx.array_view());
	ctx.builder.add_primitive(gltf_mesh, attrs[0:attr_count], indices: (int)idx_acc, material: (int)gltf_mat);

	ctx.stats.primitives++;
	ctx.stats.vertices += prim_pos.len();
	ctx.stats.triangles += bucket_tris.len;
}

fn uint? resolve_bucket_material(
	GlbExportCtx* ctx,
	tex::BakedPart* baked_part,
	bool multi_part,
	MatId mid,
	int[] baked_mat_remap
) @private
{
	if (ctx.shared_mat_override >= 0) return (uint)ctx.shared_mat_override;

	sz mkey = (sz)mid;
	if (baked_part != null)
	{
		foreach (ti, om : baked_part.mat_ids)
		{
			if (om != mid) continue;
			if (mkey < baked_mat_remap.len && baked_mat_remap[mkey] >= 0)
			{
				return (uint)baked_mat_remap[mkey];
			}
			tex::BakedPbrTextures* btex = baked_part.textures.get_ref(ti);
			ulong key = (ulong)(uptr)btex;
			if (try cached = ctx.part_tex_mat_cache.get(key))
			{
				if (mkey < baked_mat_remap.len) baked_mat_remap[mkey] = (int)cached;
				return cached;
			}
			String label = baked_part.shared_label_prefix.len > 0 ? baked_part.shared_label_prefix : baked_part.part_name;
			uint gltf_mat = emit_baked_material(
				ctx, label, multi_part, baked_part.single_atlas, mid, btex)!;
			ctx.part_tex_mat_cache[key] = gltf_mat;
			if (mkey < baked_mat_remap.len) baked_mat_remap[mkey] = (int)gltf_mat;
			return gltf_mat;
		}
		if (try pref = baked_part.find_shared_tex_ref(mid))
		{
			if (mkey < baked_mat_remap.len && baked_mat_remap[mkey] >= 0)
			{
				return (uint)baked_mat_remap[mkey];
			}
			if (ctx.opts.baked != null && pref.owner_part_idx < ctx.opts.baked.parts.len())
			{
				tex::BakedPart* owner = ctx.opts.baked.parts.get_ref(pref.owner_part_idx);
				if (pref.owner_tex_idx < owner.textures.len())
				{
					tex::BakedPbrTextures* obtex = owner.textures.get_ref(pref.owner_tex_idx);
					ulong key = (ulong)(uptr)obtex;
					if (try cached = ctx.part_tex_mat_cache.get(key))
					{
						if (mkey < baked_mat_remap.len) baked_mat_remap[mkey] = (int)cached;
						return cached;
					}
					String label = owner.shared_label_prefix.len > 0 ? owner.shared_label_prefix : owner.part_name;
					uint gltf_mat = emit_baked_material(
						ctx, label, multi_part, owner.single_atlas, mid, obtex)!;
					ctx.part_tex_mat_cache[key] = gltf_mat;
					if (mkey < baked_mat_remap.len) baked_mat_remap[mkey] = (int)gltf_mat;
					return gltf_mat;
				}
			}
		}
	}

	if (ctx.opts.baked != null)
	{
		if (try sbtex = ctx.opts.baked.find_shared_texture(mid))
		{
			if (mkey < ctx.shared_mat_remap.len && ctx.shared_mat_remap[mkey] >= 0)
			{
				return (uint)ctx.shared_mat_remap[mkey];
			}
			uint gltf_mat = emit_baked_material(ctx, "", false, false, mid, sbtex)!;
			if (mkey < ctx.shared_mat_remap.len) ctx.shared_mat_remap[mkey] = (int)gltf_mat;
			return gltf_mat;
		}
	}

	return resolve_material(ctx, mid);
}

fn sz? emit_tri_primitives(
	GlbExportCtx* ctx,
	uint gltf_mesh,
	TriMesh* tri,
	Vec3 pos_offset,
	tex::BakedPart* baked_part,
	bool multi_part,
	QuantizeTransform qt,
	int[] baked_mat_remap = {},
	bool emit_skin = false
) @private => @pool()
{
	sz vert_count = tri.positions.len();
	sz tri_count = math::min(tri.tri_materials.len(), tri.indices.len() / 3);
	if (vert_count == 0 || tri_count == 0) return 0;

	bool has_uvs = tri.uvs.len() == vert_count;
	bool has_tangents = tri.tangents.len() == vert_count;
	bool has_colors = tri.colors.len() == vert_count && vert_count > 0;
	bool has_masks = tri.masks.len() == vert_count && vert_count > 0;

	// Discover material buckets in first-seen order and count triangles per bucket.
	List {MatId} prim_mats;
	prim_mats.tinit();
	List {sz} mat_counts;
	mat_counts.tinit();
	sz[] mat_to_bucket = alloc::new_array(tmem, sz, ctx.scene.materials.len());
	foreach (&slot : mat_to_bucket) *slot = -1;

	sz[] tri_bucket = alloc::new_array(tmem, sz, tri_count);
	for (sz ti = 0; ti < tri_count; ti++)
	{
		MatId mid = normalize_mat(ctx.scene, tri.tri_materials[ti]);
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

	// When any bucket reads COLOR_0 as a vertex_color layer mask, omit COLOR_0 on unmasked
	// buckets so glTF 2.0 consumers don't multiply unrelated albedos by the mask channels.
	bool[] vcolor_mask_bucket = {};
	bool any_vcolor_mask_bucket = false;
	if (has_colors && bucket_count >= 2)
	{
		vcolor_mask_bucket = alloc::new_array(tmem, bool, bucket_count);
		for (sz b = 0; b < bucket_count; b++)
		{
			if (bucket_uses_vcolor_mask(ctx, prim_mats[b], baked_part))
			{
				vcolor_mask_bucket[b] = true;
				any_vcolor_mask_bucket = true;
			}
		}
	}

	bool allow_batch_flat = ctx.opts.batch_flat && bucket_count >= 2
		&& (!has_colors || any_vcolor_mask_bucket || tri.color_mode == TINT);
	bool multiply_vcolor_tint = has_colors && !any_vcolor_mask_bucket && tri.color_mode == TINT;

	bool[] is_batchable = {};
	sz batchable_count = 0;
	sz first_batchable = -1;
	if (allow_batch_flat)
	{
		is_batchable = alloc::new_array(tmem, bool, bucket_count);
		for (sz b = 0; b < bucket_count; b++)
		{
			MatId mid = prim_mats[b];
			if (!bucket_has_textures(ctx, mid, baked_part)
				&& !ctx.tracker.flags_for(mid).any_mat_anim
				&& is_batchable_flat_material(ctx.scene.material_of(mid)))
			{
				is_batchable[b] = true;
				if (first_batchable < 0) first_batchable = b;
				batchable_count++;
			}
		}
	}

	sz emitted_prims = 0;
	for (sz b = 0; b < bucket_count; b++)
	{
		if (batchable_count >= 2 && is_batchable[b])
		{
			if (b == first_batchable)
			{
				emit_batched_flat_primitive(
					ctx,
					gltf_mesh,
					tri,
					pos_offset,
					prim_mats.array_view(),
					offsets,
					mat_counts.array_view(),
					ordered_tris,
					is_batchable,
					has_uvs,
					multiply_vcolor_tint,
					emit_skin,
					remap,
					seen,
					qt
				);
				emitted_prims++;
			}
			continue;
		}

		uint gltf_mat = resolve_bucket_material(ctx, baked_part, multi_part, prim_mats[b], baked_mat_remap)!;
		sz[] bucket_tris = ordered_tris[offsets[b]:mat_counts[b]];
		bool prim_has_colors = has_colors && (!any_vcolor_mask_bucket || vcolor_mask_bucket[b]);
		emit_primitive_bucket(
			ctx,
			gltf_mesh,
			gltf_mat,
			tri,
			pos_offset,
			bucket_tris,
			has_uvs,
			has_tangents,
			prim_has_colors,
			has_masks,
			emit_skin,
			remap,
			seen,
			(uint)(b + 1),
			qt
		);
		emitted_prims++;
	}

	return emitted_prims;
}

fn void emit_watertight_node_collider(
	GltfBuilder* builder,
	uint node_idx,
	int visual_mesh_idx,
	String name,
	TriMesh* visual_tri,
	TriMesh* collider_tri,
	ColliderMode mode,
	bool quantized,
	GlbExportStats* stats,
	bool is_trigger = false,
	bool force_col_mesh = false
) @private => @pool()
{
	if (mode == NONE) return;
	TriMesh* src = collider_tri != null ? collider_tri : visual_tri;
	if (src == null || src.positions.len() == 0) return;
	// Emit a collision-only watertight unquantized trimesh when visual triangles were culled,
	// sourced from a proxy mesh, or live in quantized [-1, 1] space instead of local meters.
	bool culled_visual = collider_tri != null && collider_tri != visual_tri
		&& (visual_tri == null || collider_tri.indices.len() != visual_tri.indices.len());
	int col_visual_mesh = (quantized || force_col_mesh || culled_visual) ? -1 : visual_mesh_idx;
	if (mode == MESH && col_visual_mesh < 0)
	{
		if (try col_mesh = emit_collision_trimesh(builder, string::tformat("%s.collider", name), src, stats))
		{
			attach_mesh_collider(builder, node_idx, name, (int)col_mesh, false, DIRECT, stats, is_trigger);
		}
		return;
	}
	emit_node_collider(builder, node_idx, col_visual_mesh, name, src, mode, stats, is_trigger);
}

fn bool mesh_has_authored_collider(PolyMesh* m) @private @inline
{
	if (m == null) return false;
	if (m.collider == NONE && !m.collider_only) return false;
	return (m.verts.len() > 0 && m.faces.len() > 0)
		|| (m.collider_proxy != null && !m.collider_proxy.is_empty());
}

fn bool group_has_authored_colliders(mesh::SceneGroup* grp) @private
{
	if (grp.has_authored_collider()) return true;
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (mesh_has_authored_collider(&c.mesh)) return true;
			case GROUP:
				if (c.group != null && group_has_authored_colliders(c.group)) return true;
			case INSTANCES:
				break;
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
	return false;
}

fn bool scene_has_authored_colliders(mesh::Scene* scene) @private
{
	foreach (&part : scene.parts)
	{
		if (!part.hidden && mesh_has_authored_collider(&part.mesh))
		{
			return true;
		}
	}
	foreach (&grp : scene.groups)
	{
		if (!grp.hidden && group_has_authored_colliders(&grp.group)) return true;
	}
	return false;
}

fn bool baked_group_has_authored_colliders(tex::BakedGroup* grp) @private
{
	if (grp == null) return false;
	if (grp.collider != NONE && grp.has_collider_proxy
		&& grp.collider_proxy_tri.positions.len() > 0 && grp.collider_proxy_tri.indices.len() >= 3)
	{
		return true;
	}
	foreach (&c : grp.children)
	{
		if (c.kind == GROUP && baked_group_has_authored_colliders(c.group)) return true;
	}
	return false;
}

fn bool baked_has_authored_colliders(tex::BakedScene* baked) @private
{
	foreach (&part : baked.parts)
	{
		if (part.is_proto_leaf) continue;
		if (part.collider == NONE && !part.collider_only) continue;
		if ((part.tri.positions.len() > 0 && part.tri.indices.len() >= 3)
			|| (part.has_collider_proxy && part.collider_proxy_tri.positions.len() > 0 && part.collider_proxy_tri.indices.len() >= 3))
		{
			return true;
		}
	}
	foreach (&grp : baked.groups)
	{
		if (baked_group_has_authored_colliders(grp)) return true;
	}
	return false;
}

fn void append_group_combined_tri(TriMesh* combined, mesh::SceneGroup* grp, Mat4d parent_xform) @private => @pool()
{
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	bool has_xform = !cur.is_identity();
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (c.mesh.collider_only || c.mesh.verts.len() == 0 || c.mesh.faces.len() == 0) continue;
				PolyMesh tmp;
				PolyMesh* src = &c.mesh;
				if (has_xform)
				{
					tmp = c.mesh.clone(tmem);
					tmp.transform(cur);
					src = &tmp;
				}
				TriMesh ptri = src.triangulate(tmem);
				if (ptri.positions.len() == 0 || ptri.indices.len() < 3) continue;
				uint base_vert = (uint)combined.positions.len();
				Vec3f offset = kmath::vec3d_to_f(src.pivot);
				foreach (pos : ptri.positions) combined.positions.push(pos + offset);
				foreach (idx : ptri.indices) combined.indices.push(idx + base_vert);
			case GROUP:
				if (c.group != null) append_group_combined_tri(combined, c.group, cur);
			case INSTANCES:
				break;
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn TriMesh build_scene_combined_tri(mesh::Scene* scene, Allocator allocator) @private => @pool()
{
	TriMesh combined;
	combined.init(allocator);
	foreach (&part : scene.parts)
	{
		if (part.hidden || part.mesh.collider_only || part.mesh.verts.len() == 0 || part.mesh.faces.len() == 0) continue;
		TriMesh ptri = part.mesh.triangulate(tmem);
		if (ptri.positions.len() == 0 || ptri.indices.len() < 3) continue;
		uint base_vert = (uint)combined.positions.len();
		Vec3f offset = kmath::vec3d_to_f(part.mesh.pivot);
		foreach (pos : ptri.positions) combined.positions.push(pos + offset);
		foreach (idx : ptri.indices) combined.indices.push(idx + base_vert);
	}
	Mat4d ident = kmath::mat4d_identity();
	foreach (&grp : scene.groups)
	{
		if (grp.hidden) continue;
		append_group_combined_tri(&combined, &grp.group, ident);
	}
	return combined;
}

fn void apply_node_extras(GltfBuilder* builder, uint node_idx, mesh::NodeExtras* extras) @private => @pool()
{
	if (extras == null || extras.is_empty()) return;
	String json = extras.to_json(tmem);
	if (json.len > 0) builder.set_node_extras(node_idx, json);
}

<*
 Emit one mesh and node from `tri`, partitioning triangles by material id.
 @require tri.normals.len() == tri.positions.len() : "Normals must match positions"
*>
fn bool? emit_tri_mesh(
	GlbExportCtx* ctx,
	String name,
	TriMesh* tri,
	Vec3 translation,
	tex::BakedPart* baked_part,
	bool multi_part,
	ColliderMode collider_mode,
	uint* out_node = null,
	TriMesh* collider_tri = null,
	bool has_external_colliders = false,
	bool preserve_node_trs = false,
	int[] baked_mat_remap = {},
	int parent_node = -1,
	mesh::NodeExtras* extras = null,
	bool is_trigger = false,
	bool force_col_mesh = false
) @private
{
	sz vert_count = tri.positions.len();
	sz tri_count = math::min(tri.tri_materials.len(), tri.indices.len() / 3);
	if (vert_count == 0 || tri_count == 0) return false;

	int skin_idx = -1;
	bool emit_skin = false;
	if (tri.has_skin())
	{
		if (try es = ensure_emitted_skeleton(ctx, tri.skin_skeleton))
		{
			skin_idx = (int)es.skin_idx;
			emit_skin = true;
		}
		else
		{
			push_export_warning(
				ctx,
				string::tformat("mesh '%s' references missing skeleton '%s'; exporting unskinned", name, tri.skin_skeleton)
			);
		}
	}

	// glTF 2.0 ignores TRS on skinned mesh nodes, so keep vertices in bind-pose model space without quantization.
	QuantizeTransform qt = (ctx.opts.quantize && !emit_skin) ? compute_tri_quantize_transform(tri, { 0, 0, 0 }) : (QuantizeTransform){};
	Vec3 pos_offset = emit_skin ? translation : (Vec3){ 0, 0, 0 };

	GltfBuilder* builder = ctx.builder;
	uint gltf_mesh = builder.add_mesh(name);
	sz emitted = emit_tri_primitives(
		ctx,
		gltf_mesh,
		tri,
		pos_offset,
		baked_part,
		multi_part,
		qt,
		baked_mat_remap: baked_mat_remap,
		emit_skin: emit_skin
	)!;
	if (emitted == 0) return false;

	uint node;
	if (emit_skin)
	{
		node = builder.add_node(name, mesh: (int)gltf_mesh, skin: skin_idx);
		builder.add_root(node);
	}
	else if (qt.enabled && (collider_mode != NONE || has_external_colliders || preserve_node_trs))
	{
		// Keep the root node unscaled/unshifted so colliders and TRS animations stay in meters.
		node = builder.add_node(name, mesh: -1, translation: translation);
		uint mesh_node;
		@pool()
		{
			mesh_node = builder.add_node(
				string::tformat("%s.mesh", name),
				mesh: (int)gltf_mesh,
				translation: qt.center,
				scale: qt.scale
			);
		};
		builder.add_child(node, mesh_node);
	}
	else if (qt.enabled)
	{
		node = builder.add_node(
			name,
			mesh: (int)gltf_mesh,
			translation: translation + qt.center,
			scale: qt.scale
		);
	}
	else
	{
		node = builder.add_node(name, mesh: (int)gltf_mesh, translation: translation);
	}

	if (!emit_skin)
	{
		if (parent_node >= 0)
		{
			builder.add_child((uint)parent_node, node);
		}
		else
		{
			builder.add_root(node);
		}
	}
	apply_node_extras(builder, node, extras);
	if (out_node != null) *out_node = node;
	ctx.stats.meshes++;
	ctx.stats.nodes++;
	if (collider_mode != NONE)
	{
		emit_watertight_node_collider(
			builder, node, (int)gltf_mesh, name, tri, collider_tri, collider_mode, qt.enabled, &ctx.stats,
			is_trigger: is_trigger, force_col_mesh: force_col_mesh);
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
	if (!mesh_has_authored_collider(&part.mesh)) return;
	ColliderMode mode = part.mesh.collider != NONE ? part.mesh.collider : MESH;
	if (part.mesh.collider_proxy != null && !part.mesh.collider_proxy.is_empty())
	{
		emit_proxy_collider(
			builder, parent_node, part.name, part.mesh.collider_proxy, mode,
			part.mesh.collider_is_trigger, CHILD, stats);
		return;
	}
	TriMesh tri = part.mesh.triangulate(tmem);
	if (tri.positions.len() == 0 || tri.indices.len() < 3) return;
	Vec3 offset = kmath::vec3d_to_f(part.mesh.pivot);
	if (offset.x != 0.0f || offset.y != 0.0f || offset.z != 0.0f)
	{
		foreach (&p : tri.positions) *p += offset;
	}
	emit_child_collider(builder, parent_node, part.name, &tri, mode, stats, part.mesh.collider_is_trigger);
}

fn void emit_baked_part_world_collider(
	GltfBuilder* builder,
	uint parent_node,
	tex::BakedPart* part,
	GlbExportStats* stats
) @private => @pool()
{
	if (part.collider == NONE && !part.collider_only) return;
	ColliderMode mode = part.collider != NONE ? part.collider : MESH;
	TriMesh* src = part.has_collider_proxy ? &part.collider_proxy_tri : &part.tri;
	if (src.positions.len() == 0 || src.indices.len() < 3) return;
	TriMesh world_tri;
	world_tri.init(tmem);
	Vec3 offset = kmath::vec3d_to_f(part.pivot);
	world_tri.positions.reserve(src.positions.len());
	foreach (pos : src.positions) world_tri.positions.push(pos + offset);
	world_tri.indices.push_all(src.indices.array_view());
	emit_child_collider(builder, parent_node, part.part_name, &world_tri, mode, stats, part.collider_is_trigger);
}

fn void emit_group_world_colliders(
	GltfBuilder* builder,
	uint parent_node,
	mesh::SceneGroup* grp,
	Mat4d parent_xform,
	GlbExportStats* stats
) @private => @pool()
{
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	bool has_xform = !cur.is_identity();
	if (grp.has_authored_collider())
	{
		PolyMesh* proxy_src = grp.collider_proxy;
		PolyMesh ptmp;
		bool pcloned = false;
		defer if (pcloned) ptmp.free();
		if (has_xform)
		{
			ptmp = grp.collider_proxy.clone(mem);
			pcloned = true;
			ptmp.transform(cur);
			proxy_src = &ptmp;
		}
		emit_proxy_collider(
			builder, parent_node, "group.collider", proxy_src, grp.collider,
			grp.collider_is_trigger, CHILD, stats);
	}
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (!mesh_has_authored_collider(&c.mesh)) continue;
				PolyMesh tmp;
				bool cloned = false;
				defer if (cloned) tmp.free();
				PolyMesh* src = &c.mesh;
				if (has_xform)
				{
					tmp = c.mesh.clone(mem);
					cloned = true;
					tmp.transform(cur);
					src = &tmp;
				}
				ColliderMode mode = src.collider != NONE ? src.collider : MESH;
				if (src.collider_proxy != null && !src.collider_proxy.is_empty())
				{
					emit_proxy_collider(
						builder, parent_node, c.name, src.collider_proxy, mode,
						src.collider_is_trigger, CHILD, stats);
					continue;
				}
				TriMesh tri = src.triangulate(tmem);
				if (tri.positions.len() == 0 || tri.indices.len() < 3) continue;
				Vec3 offset = kmath::vec3d_to_f(src.pivot);
				if (offset.x != 0.0f || offset.y != 0.0f || offset.z != 0.0f)
				{
					foreach (&p : tri.positions) *p += offset;
				}
				emit_child_collider(builder, parent_node, c.name, &tri, mode, stats, src.collider_is_trigger);
			case GROUP:
				if (c.group != null) emit_group_world_colliders(builder, parent_node, c.group, cur, stats);
			case INSTANCES:
				break;
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn void emit_scene_world_colliders(GlbExportCtx* ctx, uint parent_node) @private
{
	foreach (&sp : ctx.scene.parts)
	{
		if (sp.hidden) continue;
		emit_scene_part_world_collider(ctx.builder, parent_node, sp, &ctx.stats);
	}
	Mat4d ident = kmath::mat4d_identity();
	foreach (&sg : ctx.scene.groups)
	{
		if (sg.hidden) continue;
		emit_group_world_colliders(ctx.builder, parent_node, &sg.group, ident, &ctx.stats);
	}
}

fn sz resolve_baked_extra_lods(tex::BakedPart* part, uint requested_lods) @private @inline
{
	if (part.lods.len() == 0 || requested_lods == 1) return 0;
	if (requested_lods > 1) return math::min(part.lods.len(), (sz)(requested_lods - 1));
	return part.lods.len();
}

fn TriMesh* baked_part_lod_tri(tex::BakedPart* part, sz level) @private @inline
{
	if (level == 0 || part.lods.len() == 0) return &part.tri;
	sz idx = level - 1 < part.lods.len() ? level - 1 : part.lods.len() - 1;
	return part.lods.get_ref(idx);
}

fn mesh::DecimateOptions make_lod_decimate_opts(double lod_ratio) @private @inline
{
	return {
		.ratio = lod_ratio > 0.0 ? lod_ratio : tex::DEFAULT_LOD_RATIO,
		.preserve_boundary = true,
		.preserve_uv = true,
		.preserve_materials = true,
		.sharp_angle_deg = 35.0,
		.relax_uv_seams = true,
	};
}

fn void decimate_lod_step(PolyMesh* cur_poly, mesh::DecimateOptions dec_opts) @private
{
	if (try dec = mesh::op_decimate(cur_poly, dec_opts, mem))
	{
		if (dec.faces.len() > 0 && dec.verts.len() > 0)
		{
			cur_poly.free();
			*cur_poly = dec;
		}
		else
		{
			dec.free();
		}
	}
}

fn void emit_unbaked_lods(
	GlbExportCtx* ctx,
	String base_name,
	PolyMesh* work_mesh,
	Vec3 translation,
	int parent_node = -1
) @private
{
	if (ctx.opts.lods <= 1) return;

	PolyMesh cur_poly = work_mesh.clone(mem);
	defer cur_poly.free();

	mesh::DecimateOptions dec_opts = make_lod_decimate_opts(ctx.opts.lod_ratio);

	for (uint level = 1; level < ctx.opts.lods; level++)
	{
		decimate_lod_step(&cur_poly, dec_opts);
		if (work_mesh.has_skin())
		{
			(void)mesh::op_transfer_weights(&cur_poly, work_mesh);
		}

		@pool()
		{
			TriMesh lod_tri = cur_poly.triangulate(tmem);
			if (lod_tri.tri_materials.len() > 0)
			{
				String lod_name = string::tformat("%s_LOD%d", base_name, level);
				(void)emit_tri_mesh(
					ctx,
					lod_name,
					&lod_tri,
					translation,
					null,
					false,
					NONE,
					parent_node: parent_node
				);
			}
		};
	}
}

fn uint create_anim_lod_parent(
	GlbExportCtx* ctx,
	String name,
	String node_path,
	Vec3 pivot,
	int parent_node,
	mesh::NodeExtras* extras
) @private
{
	uint anim_parent = ctx.builder.add_node(name, mesh: -1, translation: pivot);
	if (parent_node >= 0)
	{
		ctx.builder.add_child((uint)parent_node, anim_parent);
	}
	else
	{
		ctx.builder.add_root(anim_parent);
	}
	apply_node_extras(ctx.builder, anim_parent, extras);
	ctx.tracker.record_node(node_path, name, anim_parent, is_top_level: parent_node < 0);
	ctx.stats.nodes++;
	return anim_parent;
}

fn bool baked_instance_set_has_geometry(tex::BakedScene* baked, tex::BakedInstanceSet* bi) @private
{
	if (baked == null || bi == null || bi.transforms.len() == 0) return false;
	if (bi.proto_idx < 0 || bi.proto_idx >= baked.prototypes.len()) return false;
	tex::BakedPrototype* bp = baked.prototypes.get_ref(bi.proto_idx);
	if (bp.kind == EXTERNAL && bp.external_uri.len > 0) return true;
	foreach (&leaf : bp.leaves)
	{
		if (leaf.part_idx < 0 || leaf.part_idx >= baked.parts.len()) continue;
		tex::BakedPart* part = baked.parts.get_ref(leaf.part_idx);
		if (part.tri.positions.len() > 0 && math::min(part.tri.tri_materials.len(), part.tri.indices.len() / 3) > 0)
		{
			return true;
		}
	}
	return false;
}

fn bool has_non_empty_export(GlbExportCtx* ctx) @private @inline
{
	return ctx.stats.nodes > 0
		&& (ctx.stats.meshes > 0
			|| ctx.stats.instances > 0
			|| ctx.stats.colliders > 0
			|| ctx.stats.lights > 0
			|| ctx.stats.cameras > 0
			|| ctx.stats.sockets > 0
			|| ctx.stats.skins > 0);
}

fn gltf::LightType gltf_light_type(mesh::LightKind kind) @private @inline
{
	switch (kind)
	{
		case POINT:       return gltf::LightType.POINT;
		case SPOT:        return gltf::LightType.SPOT;
		case DIRECTIONAL: return gltf::LightType.DIRECTIONAL;
	}
}

fn void emit_scene_light_at(
	GlbExportCtx* ctx,
	String name,
	mesh::SceneLight* l,
	Vec3d translation,
	Vec4d rotation,
	int parent_node = -1,
	String node_path = "",
	String anim_leaf_name = ""
) @private
{
	if (l == null) return;
	Vec3 lin_color = {
		kmath::srgb_to_linear(l.color.x),
		kmath::srgb_to_linear(l.color.y),
		kmath::srgb_to_linear(l.color.z),
	};
	float intensity = (math::is_finite(l.intensity) && l.intensity >= 0.0f) ? l.intensity : 0.0f;
	float range = (math::is_finite(l.range) && l.range > 0.0f) ? l.range : 0.0f;
	float half_pi = (float)math::HALF_PI;
	float outer_rad = math::clamp((float)kmath::deg_to_rad((double)l.outer_cone_deg), 0.0f, half_pi);
	float inner_rad = math::clamp((float)kmath::deg_to_rad((double)l.inner_cone_deg), 0.0f, outer_rad);

	uint light_idx = ctx.builder.add_light(
		name,
		gltf_light_type(l.kind),
		color: lin_color,
		intensity: intensity,
		range: range,
		inner_cone_angle: inner_rad,
		outer_cone_angle: outer_rad
	);
	Vec4d nr = kmath::quat_norm(rotation);
	uint node = ctx.builder.add_node(
		name,
		mesh: -1,
		translation: kmath::vec3d_to_f(translation),
		rotation: { (float)nr.x, (float)nr.y, (float)nr.z, (float)nr.w }
	);
	ctx.builder.set_node_light(node, light_idx);
	attach_gltf_node(ctx.builder, node, parent_node);
	apply_node_extras(ctx.builder, node, &l.extras);
	String eff_path = node_path.len > 0 ? node_path : name;
	String eff_leaf = anim_leaf_name.len > 0 ? anim_leaf_name : name;
	ctx.tracker.record_node(eff_path, eff_leaf, node, is_top_level: parent_node < 0 && eff_leaf == eff_path);
	ctx.stats.nodes++;
	ctx.stats.lights++;
}

fn void emit_scene_light(
	GlbExportCtx* ctx,
	String name,
	mesh::SceneLight* l,
	int parent_node = -1,
	String node_path = "",
	String anim_leaf_name = ""
) @private
{
	if (l == null) return;
	emit_scene_light_at(ctx, name, l, l.translation, l.rotation, parent_node, node_path, anim_leaf_name);
}

fn void emit_scene_camera_at(
	GlbExportCtx* ctx,
	String name,
	mesh::SceneCamera* c,
	Vec3d translation,
	Vec4d rotation,
	int parent_node = -1,
	String node_path = "",
	String anim_leaf_name = ""
) @private
{
	if (c == null) return;
	float yfov = math::clamp((float)kmath::deg_to_rad((double)c.fov_deg), 1e-4f, (float)math::PI - 1e-4f);
	float znear = (math::is_finite(c.znear) && c.znear > 0.0f) ? c.znear : 0.05f;
	float zfar = (math::is_finite(c.zfar) && c.zfar > 0.0f) ? c.zfar : 0.0f;
	float aspect = (math::is_finite(c.aspect) && c.aspect > 0.0f) ? c.aspect : 0.0f;

	uint cam_idx = ctx.builder.add_camera(name, yfov, znear, zfar: zfar, aspect: aspect);
	Vec4d nr = kmath::quat_norm(rotation);
	uint node = ctx.builder.add_node(
		name,
		mesh: -1,
		translation: kmath::vec3d_to_f(translation),
		rotation: { (float)nr.x, (float)nr.y, (float)nr.z, (float)nr.w }
	);
	ctx.builder.set_node_camera(node, cam_idx);
	attach_gltf_node(ctx.builder, node, parent_node);
	apply_node_extras(ctx.builder, node, &c.extras);
	String eff_path = node_path.len > 0 ? node_path : name;
	String eff_leaf = anim_leaf_name.len > 0 ? anim_leaf_name : name;
	ctx.tracker.record_node(eff_path, eff_leaf, node, is_top_level: parent_node < 0 && eff_leaf == eff_path);
	ctx.stats.nodes++;
	ctx.stats.cameras++;
}

fn void emit_scene_camera(
	GlbExportCtx* ctx,
	String name,
	mesh::SceneCamera* c,
	int parent_node = -1,
	String node_path = "",
	String anim_leaf_name = ""
) @private
{
	if (c == null) return;
	emit_scene_camera_at(ctx, name, c, c.translation, c.rotation, parent_node, node_path, anim_leaf_name);
}

fn String external_ref_label(String uri) @private
{
	if (try hash = uri.index_of_char('#'))
	{
		if (hash + 1 < uri.len) return uri[hash + 1..];
	}
	sz start = 0;
	foreach (i, c : uri)
	{
		if (c == '/' || c == '\\') start = i + 1;
	}
	String base = uri[start..];
	if (try dot = base.rindex_of_char('.'))
	{
		if (dot > 0) return base[:dot];
	}
	return base;
}

fn void emit_scene_socket_at(
	GlbExportCtx* ctx,
	String name,
	mesh::SceneSocket* s,
	Vec3d translation,
	Vec4d rotation,
	Vec3d scale,
	int parent_node = -1,
	String node_path = "",
	String anim_leaf_name = ""
) @private
{
	if (s == null) return;
	Vec4d nr = kmath::quat_norm(rotation);
	uint node = ctx.builder.add_node(
		name,
		mesh: -1,
		translation: kmath::vec3d_to_f(translation),
		rotation: { (float)nr.x, (float)nr.y, (float)nr.z, (float)nr.w },
		scale: kmath::vec3d_to_f(scale)
	);
	attach_gltf_node(ctx.builder, node, parent_node);
	apply_node_extras(ctx.builder, node, &s.extras);
	String eff_path = node_path.len > 0 ? node_path : name;
	String eff_leaf = anim_leaf_name.len > 0 ? anim_leaf_name : name;
	if (s.external_uri.len > 0)
	{
		if (ctx.opts.inline_external_refs && s.preview_proto != mesh::INVALID_PROTO)
		{
			if (try ppr = ctx.scene.find_prototype(s.preview_proto))
			{
				if (ppr.kind == GROUP)
				{
					(void)emit_unbaked_group(ctx, name, &ppr.group, (int)node, parent_path: eff_path);
				}
				else if (ppr.kind == MESH && !ppr.mesh.is_empty())
				{
					emit_unbaked_mesh_node(ctx, -1, name, &ppr.mesh, parent_node: (int)node, parent_path: eff_path);
				}
			}
		}
		else
		{
			uint fidx = ctx.builder.add_file(s.external_uri, external_ref_label(s.external_uri));
			ctx.builder.set_node_file(node, fidx);
		}
	}
	ctx.tracker.record_node(eff_path, eff_leaf, node, is_top_level: parent_node < 0 && eff_leaf == eff_path);
	ctx.stats.nodes++;
	ctx.stats.sockets++;
}

fn void emit_scene_socket(
	GlbExportCtx* ctx,
	String name,
	mesh::SceneSocket* s,
	int parent_node = -1,
	String node_path = "",
	String anim_leaf_name = ""
) @private
{
	if (s == null) return;
	emit_scene_socket_at(ctx, name, s, s.translation, s.rotation, s.scale, parent_node, node_path, anim_leaf_name);
}

fn void emit_root_rig_nodes(GlbExportCtx* ctx) @private
{
	foreach (&nl : ctx.scene.lights)
	{
		if (!nl.hidden) emit_scene_light(ctx, nl.name, &nl.light);
	}
	foreach (&nc : ctx.scene.cameras)
	{
		if (!nc.hidden) emit_scene_camera(ctx, nc.name, &nc.camera);
	}
	foreach (&ns : ctx.scene.sockets)
	{
		if (!ns.hidden) emit_scene_socket(ctx, ns.name, &ns.socket);
	}
	foreach (&nsk : ctx.scene.skeletons)
	{
		if (!nsk.hidden) (void)ensure_emitted_skeleton(ctx, nsk.name);
	}
}

fn void emit_unbaked_merged_group_rig_nodes(
	GlbExportCtx* ctx,
	String grp_path,
	mesh::SceneGroup* grp,
	Mat4d parent_xform
) @private => @pool()
{
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	foreach (&c : grp.children)
	{
		String child_path = string::tformat("%s/%s", grp_path, c.name);
		switch (c.kind)
		{
			case MESH:
			case INSTANCES:
				break;
			case GROUP:
				if (c.group != null) emit_unbaked_merged_group_rig_nodes(ctx, child_path, c.group, cur);
			case LIGHT:
				if (c.light != null)
				{
					Vec3d wt;
					Vec4d wq;
					Vec3d ws;
					mat4d_decompose_trs(cur.mul(c.light.local_matrix()), &wt, &wq, &ws);
					emit_scene_light_at(ctx, child_path, c.light, wt, wq, -1, child_path, c.name);
				}
			case CAMERA:
				if (c.camera != null)
				{
					Vec3d wt;
					Vec4d wq;
					Vec3d ws;
					mat4d_decompose_trs(cur.mul(c.camera.local_matrix()), &wt, &wq, &ws);
					emit_scene_camera_at(ctx, child_path, c.camera, wt, wq, -1, child_path, c.name);
				}
			case SOCKET:
				if (c.socket != null)
				{
					Vec3d wt;
					Vec4d wq;
					Vec3d ws;
					mat4d_decompose_trs(cur.mul(c.socket.local_matrix()), &wt, &wq, &ws);
					emit_scene_socket_at(ctx, child_path, c.socket, wt, wq, ws, -1, child_path, c.name);
				}
		}
	}
}

fn void emit_baked_merged_group_rig_nodes(
	GlbExportCtx* ctx,
	tex::BakedGroup* grp,
	Mat4d parent_xform,
	String parent_path
) @private => @pool()
{
	String grp_path = parent_path.len > 0
		? string::tformat("%s/%s", parent_path, grp.name)
		: (grp.node_path.len > 0 ? grp.node_path : grp.name);
	Mat4d cur = parent_xform.mul(kmath::mat4d_from_trs(grp.translation, grp.rotation, grp.scale));
	foreach (&c : grp.children)
	{
		String child_path = string::tformat("%s/%s", grp_path, c.name);
		switch (c.kind)
		{
			case MESH:
			case INSTANCES:
				break;
			case GROUP:
				if (c.group != null) emit_baked_merged_group_rig_nodes(ctx, c.group, cur, grp_path);
			case LIGHT:
				if (c.light != null)
				{
					Vec3d wt;
					Vec4d wq;
					Vec3d ws;
					mat4d_decompose_trs(cur.mul(c.light.local_matrix()), &wt, &wq, &ws);
					emit_scene_light_at(ctx, child_path, c.light, wt, wq, -1, child_path, c.name);
				}
			case CAMERA:
				if (c.camera != null)
				{
					Vec3d wt;
					Vec4d wq;
					Vec3d ws;
					mat4d_decompose_trs(cur.mul(c.camera.local_matrix()), &wt, &wq, &ws);
					emit_scene_camera_at(ctx, child_path, c.camera, wt, wq, -1, child_path, c.name);
				}
			case SOCKET:
				if (c.socket != null)
				{
					Vec3d wt;
					Vec4d wq;
					Vec3d ws;
					mat4d_decompose_trs(cur.mul(c.socket.local_matrix()), &wt, &wq, &ws);
					emit_scene_socket_at(ctx, child_path, c.socket, wt, wq, ws, -1, child_path, c.name);
				}
		}
	}
}

fn bool group_has_exportable_children(mesh::SceneGroup* grp, mesh::Scene* scene) @private
{
	if (grp == null) return false;
	if (grp.has_authored_collider()) return true;
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if ((c.mesh.verts.len() > 0 && c.mesh.faces.len() > 0)
					|| (c.mesh.collider_only && c.mesh.collider_proxy != null && !c.mesh.collider_proxy.is_empty()))
				{
					return true;
				}
			case GROUP:
				if (c.group != null && group_has_exportable_children(c.group, scene)) return true;
			case INSTANCES:
				if (c.inst != null && c.inst.has_geometry(scene)) return true;
			case LIGHT:
				if (c.light != null) return true;
			case CAMERA:
				if (c.camera != null) return true;
			case SOCKET:
				if (c.socket != null) return true;
		}
	}
	return false;
}

fn bool baked_group_has_parts(tex::BakedScene* baked, tex::BakedGroup* grp) @private
{
	if (baked == null || grp == null) return false;
	if (grp.collider != NONE && grp.has_collider_proxy
		&& grp.collider_proxy_tri.positions.len() > 0 && grp.collider_proxy_tri.indices.len() >= 3)
	{
		return true;
	}
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (c.part_idx >= 0 && c.part_idx < baked.parts.len())
				{
					tex::BakedPart* part = baked.parts.get_ref(c.part_idx);
					if ((part.tri.positions.len() > 0 && part.tri.indices.len() >= 3)
						|| (part.collider_only && part.has_collider_proxy
							&& part.collider_proxy_tri.positions.len() > 0
							&& part.collider_proxy_tri.indices.len() >= 3))
					{
						return true;
					}
				}
			case GROUP:
				if (c.group != null && baked_group_has_parts(baked, c.group)) return true;
			case INSTANCES:
				if (c.inst_idx >= 0 && c.inst_idx < baked.instances.len())
				{
					if (baked_instance_set_has_geometry(baked, baked.instances.get_ref(c.inst_idx))) return true;
				}
			case LIGHT:
				if (c.light != null) return true;
			case CAMERA:
				if (c.camera != null) return true;
			case SOCKET:
				if (c.socket != null) return true;
		}
	}
	return false;
}

fn bool? emit_baked_part_lods(
	GlbExportCtx* ctx,
	tex::BakedPart* part,
	bool multi_part,
	ColliderMode collider_mode,
	TriMesh* collider_tri = null,
	bool has_external_colliders = false,
	uint* out_lod0_node = null,
	int parent_node = -1,
	bool record_part_node = true,
	String parent_path = ""
) @private => @pool()
{
	if (part == null) return false;

	Vec3 pivot = kmath::vec3d_to_f(part.pivot);
	String node_path = parent_path.len > 0
		? string::tformat("%s/%s", parent_path, part.part_name)
		: (part.node_path.len > 0 ? part.node_path : part.part_name);

	if (part.collider_only)
	{
		ColliderMode eff_col = collider_mode != NONE ? collider_mode : (part.collider != NONE ? part.collider : MESH);
		TriMesh* col_src = part.has_collider_proxy
			? &part.collider_proxy_tri
			: (collider_tri != null ? collider_tri : &part.tri);
		if (col_src == null || col_src.positions.len() == 0 || col_src.indices.len() < 3) return false;
		uint node = ctx.builder.add_node(part.part_name, mesh: -1, translation: pivot);
		attach_gltf_node(ctx.builder, node, parent_node);
		apply_node_extras(ctx.builder, node, &part.extras);
		if (out_lod0_node != null) *out_lod0_node = node;
		if (record_part_node)
		{
			ctx.tracker.record_node(node_path, part.part_name, node, is_top_level: parent_node < 0);
		}
		ctx.stats.nodes++;
		emit_node_collider(ctx.builder, node, -1, part.part_name, col_src, eff_col, &ctx.stats, part.collider_is_trigger);
		return true;
	}

	if (part.tri.positions.len() == 0
		|| math::min(part.tri.tri_materials.len(), part.tri.indices.len() / 3) == 0)
	{
		return false;
	}

	sz extra_lods = resolve_baked_extra_lods(part, ctx.opts.lods);

	// Cache baked material indices per BakedPart so LOD1..LOD{N-1} share LOD0's textures.
	int[] baked_mat_remap = alloc::new_array(tmem, int, ctx.scene.materials.len());
	foreach (&slot : baked_mat_remap) *slot = -1;

	String lod0_name = extra_lods > 0
		? string::tformat("%s_LOD0", part.part_name)
		: part.part_name;
	bool animated_part = record_part_node && ctx.tracker.is_node_animated(node_path, part.part_name);
	bool use_anim_lod_parent = animated_part && extra_lods > 0;

	int lod_parent = parent_node;
	Vec3 lod_translation = pivot;
	if (use_anim_lod_parent)
	{
		lod_parent = (int)create_anim_lod_parent(
			ctx, part.part_name, node_path, pivot, parent_node, &part.extras);
		lod_translation = { 0, 0, 0 };
	}

	TriMesh* eff_col_tri = part.has_collider_proxy ? &part.collider_proxy_tri : collider_tri;
	uint lod0_node = 0;
	bool ok = emit_tri_mesh(
		ctx,
		lod0_name,
		&part.tri,
		lod_translation,
		part,
		multi_part,
		collider_mode,
		out_node: &lod0_node,
		collider_tri: eff_col_tri,
		has_external_colliders: has_external_colliders,
		preserve_node_trs: animated_part && !use_anim_lod_parent,
		baked_mat_remap: baked_mat_remap,
		parent_node: lod_parent,
		extras: use_anim_lod_parent ? null : &part.extras,
		is_trigger: part.collider_is_trigger,
		force_col_mesh: part.has_collider_proxy
	)!;
	if (!ok) return false;
	if (out_lod0_node != null) *out_lod0_node = lod0_node;
	if (record_part_node && !use_anim_lod_parent)
	{
		ctx.tracker.record_node(node_path, part.part_name, lod0_node, is_top_level: parent_node < 0);
	}

	for (sz li = 0; li < extra_lods; li++)
	{
		String lod_name = string::tformat("%s_LOD%d", part.part_name, li + 1);
		(void)emit_tri_mesh(
			ctx,
			lod_name,
			part.lods.get_ref(li),
			lod_translation,
			part,
			multi_part,
			NONE,
			baked_mat_remap: baked_mat_remap,
			parent_node: lod_parent
		)!;
	}
	return true;
}

fn bool emit_unbaked_mesh_node(
	GlbExportCtx* ctx,
	sz part_idx,
	String name,
	PolyMesh* mesh_ptr,
	int parent_node = -1,
	String parent_path = "",
	Mat4d world_xform = kmath::mat4d_identity()
) @private => @pool()
{
	if (mesh_ptr == null) return false;
	bool has_proxy = mesh_ptr.collider_proxy != null && !mesh_ptr.collider_proxy.is_empty();
	if (mesh_ptr.is_empty() && !(mesh_ptr.collider_only && has_proxy)) return false;

	ColliderMode eff = resolve_collider_mode(ctx.opts.collider_mode, mesh_ptr.collider);
	Vec3 pivot = kmath::vec3d_to_f(mesh_ptr.pivot);
	String node_path = parent_path.len > 0 ? string::tformat("%s/%s", parent_path, name) : name;

	if (mesh_ptr.collider_only)
	{
		ColliderMode col_mode = eff != NONE ? eff : MESH;
		TriMesh col_tri;
		if (!has_proxy)
		{
			col_tri = mesh_ptr.triangulate(tmem);
			if (col_tri.positions.len() == 0 || col_tri.indices.len() < 3) return false;
		}
		uint node = ctx.builder.add_node(name, mesh: -1, translation: pivot);
		attach_gltf_node(ctx.builder, node, parent_node);
		apply_node_extras(ctx.builder, node, &mesh_ptr.extras);
		ctx.tracker.record_node(node_path, name, node, is_top_level: parent_node < 0);
		ctx.stats.nodes++;
		if (has_proxy)
		{
			emit_proxy_collider(
				ctx.builder, node, name, mesh_ptr.collider_proxy, col_mode,
				mesh_ptr.collider_is_trigger, DIRECT, &ctx.stats, mesh_ptr.pivot);
		}
		else
		{
			emit_node_collider(
				ctx.builder, node, -1, name, &col_tri, col_mode, &ctx.stats, mesh_ptr.collider_is_trigger);
		}
		return true;
	}

	String lod0_name = ctx.opts.lods > 1 ? string::tformat("%s_LOD0", name) : name;

	PolyMesh work_copy;
	bool cloned = false;
	defer if (cloned) work_copy.free();
	PolyMesh* work_ptr = mesh_ptr;

	TriMesh orig_tri;
	TriMesh* collider_tri = null;
	bool force_col_mesh = false;

	if (ctx.opts.cull_hidden)
	{
		work_copy = mesh_ptr.clone(mem);
		cloned = true;
		(void)mesh::cull_scene_part_contacts(ctx.scene, part_idx, &work_copy);
		if (work_copy.faces.len() == 0) return false;
		work_ptr = &work_copy;
	}

	if (eff != NONE && has_proxy)
	{
		orig_tri = mesh_ptr.collider_proxy.triangulate(tmem);
		Vec3f shift = kmath::vec3d_to_f(mesh_ptr.collider_proxy.pivot - mesh_ptr.pivot);
		if (shift.x != 0.0f || shift.y != 0.0f || shift.z != 0.0f)
		{
			foreach (&p : orig_tri.positions) *p += shift;
		}
		collider_tri = &orig_tri;
		force_col_mesh = true;
	}
	else if (ctx.opts.cull_hidden && eff != NONE)
	{
		orig_tri = mesh_ptr.triangulate(tmem);
		collider_tri = &orig_tri;
	}

	if (tex::mesh_has_world_uv_material(ctx.scene, work_ptr))
	{
		if (!cloned)
		{
			work_copy = mesh_ptr.clone(mem);
			cloned = true;
			work_ptr = &work_copy;
		}
		tex::apply_world_uv_to_mesh(ctx.scene, work_ptr, world_xform);
	}

	TriMesh tri = work_ptr.triangulate(tmem);
	if (tri.positions.len() == 0 || tri.tri_materials.len() == 0 || tri.indices.len() < 3) return false;

	bool is_animated = ctx.tracker.is_node_animated(node_path, name);
	bool use_anim_lod_parent = is_animated && ctx.opts.lods > 1;

	int lod_parent = parent_node;
	Vec3 lod_translation = pivot;
	if (use_anim_lod_parent)
	{
		lod_parent = (int)create_anim_lod_parent(
			ctx, name, node_path, pivot, parent_node, &mesh_ptr.extras);
		lod_translation = { 0, 0, 0 };
	}

	uint lod0_node = 0;
	bool ok = emit_tri_mesh(
		ctx,
		lod0_name,
		&tri,
		lod_translation,
		null,
		false,
		eff,
		out_node: &lod0_node,
		collider_tri: collider_tri,
		preserve_node_trs: is_animated && !use_anim_lod_parent,
		parent_node: lod_parent,
		extras: use_anim_lod_parent ? null : &mesh_ptr.extras,
		is_trigger: mesh_ptr.collider_is_trigger,
		force_col_mesh: force_col_mesh
	) ?? false;
	if (!ok) return false;
	if (!use_anim_lod_parent)
	{
		ctx.tracker.record_node(node_path, name, lod0_node, is_top_level: parent_node < 0);
	}

	if (ctx.opts.lods > 1)
	{
		emit_unbaked_lods(ctx, name, work_ptr, lod_translation, lod_parent);
	}
	return true;
}

fn bool emit_scene_part(GlbExportCtx* ctx, sz part_idx, ScenePart* part) @private
{
	return emit_unbaked_mesh_node(ctx, part_idx, part.name, &part.mesh);
}

struct EmittedInstAttrs @private
{
	WriteAttribute[4] attrs;
	sz count;
}

struct CachedInstAttrKey @private
{
	Vec3d pivot;
	QuantizeTransform qt;
	EmittedInstAttrs attrs;
}

// Per Khronos EXT_mesh_gpu_instancing, instance attribute bufferViews omit `"target"` (`target = -1`).
fn uint add_instance_vec3(GltfBuilder* builder, Vec3[] data) @private
{
	sz offset = builder.begin_view();
	foreach (v : data)
	{
		builder.append_f32(v.x);
		builder.append_f32(v.y);
		builder.append_f32(v.z);
	}
	return builder.add_accessor(builder.end_view(offset), DataType.FLOAT, AccessorType.VEC3, (uint)data.len);
}

fn uint add_instance_vec4(GltfBuilder* builder, Vec4[] data) @private
{
	sz offset = builder.begin_view();
	foreach (v : data)
	{
		builder.append_f32(v.x);
		builder.append_f32(v.y);
		builder.append_f32(v.z);
		builder.append_f32(v.w);
	}
	return builder.add_accessor(builder.end_view(offset), DataType.FLOAT, AccessorType.VEC4, (uint)data.len);
}

fn EmittedInstAttrs emit_instance_attributes(
	GltfBuilder* builder,
	InstanceTransform[] transforms,
	Vec3d pivot,
	QuantizeTransform qt
) @private => @pool()
{
	Vec3d center = pivot + (qt.enabled ? kmath::vec3f_to_d(qt.center) : (Vec3d){ 0.0, 0.0, 0.0 });
	Vec3d qscale = qt.enabled ? kmath::vec3f_to_d(qt.scale) : (Vec3d){ 1.0, 1.0, 1.0 };

	Vec3[] translations = alloc::new_array(tmem, Vec3, transforms.len);
	bool has_rot = false;
	bool has_scale = false;
	bool has_color = false;

	foreach (i, &tr : transforms)
	{
		Vec4d r = kmath::quat_norm(tr.rotation);
		if (!has_rot && (math::abs(r.x) > 1e-6 || math::abs(r.y) > 1e-6 || math::abs(r.z) > 1e-6
			|| math::abs(math::abs(r.w) - 1.0) > 1e-6))
		{
			has_rot = true;
		}
		Vec3d scaled_center = { tr.scale.x * center.x, tr.scale.y * center.y, tr.scale.z * center.z };
		Vec3d t_prime = tr.translation + kmath::quat_rotate_vec3d(r, scaled_center);
		translations[i] = kmath::vec3d_to_f(t_prime);

		Vec3d es = { tr.scale.x * qscale.x, tr.scale.y * qscale.y, tr.scale.z * qscale.z };
		if (!has_scale && (math::abs(es.x - 1.0) > 1e-6 || math::abs(es.y - 1.0) > 1e-6 || math::abs(es.z - 1.0) > 1e-6))
		{
			has_scale = true;
		}
		if (tr.has_color) has_color = true;
	}

	EmittedInstAttrs out = {};
	out.attrs[out.count++] = { .name = "TRANSLATION", .accessor = add_instance_vec3(builder, translations) };

	if (has_rot)
	{
		Vec4[] rotations = alloc::new_array(tmem, Vec4, transforms.len);
		foreach (i, &tr : transforms)
		{
			Vec4d r = kmath::quat_norm(tr.rotation);
			rotations[i] = { (float)r.x, (float)r.y, (float)r.z, (float)r.w };
		}
		out.attrs[out.count++] = { .name = "ROTATION", .accessor = add_instance_vec4(builder, rotations) };
	}

	if (has_scale)
	{
		Vec3[] scales = alloc::new_array(tmem, Vec3, transforms.len);
		foreach (i, &tr : transforms)
		{
			scales[i] = {
				(float)(tr.scale.x * qscale.x),
				(float)(tr.scale.y * qscale.y),
				(float)(tr.scale.z * qscale.z),
			};
		}
		out.attrs[out.count++] = { .name = "SCALE", .accessor = add_instance_vec3(builder, scales) };
	}

	if (has_color)
	{
		Vec4[] colors = alloc::new_array(tmem, Vec4, transforms.len);
		foreach (i, &tr : transforms)
		{
			if (tr.has_color)
			{
				colors[i] = {
					kmath::srgb_to_linear(tr.color.x),
					kmath::srgb_to_linear(tr.color.y),
					kmath::srgb_to_linear(tr.color.z),
					math::clamp(tr.color.w, 0.0f, 1.0f),
				};
			}
			else
			{
				colors[i] = { 1.0f, 1.0f, 1.0f, 1.0f };
			}
		}
		out.attrs[out.count++] = { .name = "_COLOR_0", .accessor = add_instance_vec4(builder, colors) };
	}

	return out;
}

fn bool vec3d_exact_eq(Vec3d a, Vec3d b) @private @inline
{
	return a.x == b.x && a.y == b.y && a.z == b.z;
}

fn bool qt_exact_eq(QuantizeTransform a, QuantizeTransform b) @private @inline
{
	if (a.enabled != b.enabled) return false;
	if (!a.enabled) return true;
	return a.center.x == b.center.x && a.center.y == b.center.y && a.center.z == b.center.z
		&& a.scale.x == b.scale.x && a.scale.y == b.scale.y && a.scale.z == b.scale.z;
}

fn EmittedInstAttrs resolve_cached_inst_attrs(
	GltfBuilder* builder,
	List {CachedInstAttrKey}* cache,
	InstanceTransform[] transforms,
	Vec3d pivot,
	QuantizeTransform qt
) @private
{
	foreach (&entry : *cache)
	{
		if (vec3d_exact_eq(entry.pivot, pivot) && qt_exact_eq(entry.qt, qt))
		{
			return entry.attrs;
		}
	}
	EmittedInstAttrs fresh = emit_instance_attributes(builder, transforms, pivot, qt);
	cache.push({ .pivot = pivot, .qt = qt, .attrs = fresh });
	return fresh;
}

fn void mat4d_decompose_trs(Mat4d mat, Vec3d* out_t, Vec4d* out_q, Vec3d* out_s) @private
{
	*out_t = { mat.m[12], mat.m[13], mat.m[14] };
	Vec3d c0 = { mat.m[0], mat.m[1], mat.m[2] };
	Vec3d c1 = { mat.m[4], mat.m[5], mat.m[6] };
	Vec3d c2 = { mat.m[8], mat.m[9], mat.m[10] };

	double sx = math::sqrt(c0.dot(c0));
	double sy = math::sqrt(c1.dot(c1));
	double sz_val = math::sqrt(c2.dot(c2));
	if (mat.det3() < 0.0)
	{
		sx = -sx;
		c0 = -c0;
	}
	*out_s = { sx, sy, sz_val };

	Vec3d ux = math::abs(sx) > 1e-12 ? c0 / sx : (Vec3d){ 1.0, 0.0, 0.0 };
	Vec3d uy = math::abs(sy) > 1e-12 ? c1 / sy : (Vec3d){ 0.0, 1.0, 0.0 };
	Vec3d uz = math::abs(sz_val) > 1e-12 ? c2 / sz_val : (Vec3d){ 0.0, 0.0, 1.0 };

	double r00 = ux.x;
	double r10 = ux.y;
	double r20 = ux.z;
	double r01 = uy.x;
	double r11 = uy.y;
	double r21 = uy.z;
	double r02 = uz.x;
	double r12 = uz.y;
	double r22 = uz.z;

	double trace = r00 + r11 + r22;
	double qx;
	double qy;
	double qz;
	double qw;
	if (trace > 0.0)
	{
		double s = 2.0 * math::sqrt(math::max(trace + 1.0, 0.0));
		if (s <= 1e-12)
		{
			*out_q = kmath::quat_identity();
			return;
		}
		qw = 0.25 * s;
		qx = (r21 - r12) / s;
		qy = (r02 - r20) / s;
		qz = (r10 - r01) / s;
	}
	else if (r00 > r11 && r00 > r22)
	{
		double s = 2.0 * math::sqrt(math::max(1.0 + r00 - r11 - r22, 0.0));
		if (s <= 1e-12)
		{
			*out_q = kmath::quat_identity();
			return;
		}
		qw = (r21 - r12) / s;
		qx = 0.25 * s;
		qy = (r01 + r10) / s;
		qz = (r02 + r20) / s;
	}
	else if (r11 > r22)
	{
		double s = 2.0 * math::sqrt(math::max(1.0 + r11 - r00 - r22, 0.0));
		if (s <= 1e-12)
		{
			*out_q = kmath::quat_identity();
			return;
		}
		qw = (r02 - r20) / s;
		qx = (r01 + r10) / s;
		qy = 0.25 * s;
		qz = (r12 + r21) / s;
	}
	else
	{
		double s = 2.0 * math::sqrt(math::max(1.0 + r22 - r00 - r11, 0.0));
		if (s <= 1e-12)
		{
			*out_q = kmath::quat_identity();
			return;
		}
		qw = (r10 - r01) / s;
		qx = (r02 + r20) / s;
		qy = (r12 + r21) / s;
		qz = 0.25 * s;
	}
	*out_q = kmath::quat_norm({ qx, qy, qz, qw });
}

fn void copy_collider_tri(TriMesh* dst, TriMesh* src, Allocator allocator) @private
{
	dst.init(allocator);
	dst.positions.push_all(src.positions.array_view());
	dst.indices.push_all(src.indices.array_view());
}

fn EmittedProtoLeaf make_emitted_proto_leaf(
	GlbExportCtx* ctx,
	String leaf_rel,
	uint gltf_mesh,
	QuantizeTransform qt0,
	Vec3d pivot,
	ColliderMode collider,
	bool collider_is_trigger,
	mesh::NodeExtras* extras,
	TriMesh* lod0_tri
) @private
{
	EmittedProtoLeaf leaf = {
		.name = leaf_rel.len > 0 ? leaf_rel.copy(ctx.allocator) : "",
		.gltf_mesh = gltf_mesh,
		.qt = qt0,
		.pivot = pivot,
		.collider = collider,
		.collider_is_trigger = collider_is_trigger,
	};
	leaf.lod_meshes.init(ctx.allocator);
	leaf.lod_qts.init(ctx.allocator);
	if (extras != null && !extras.is_empty())
	{
		leaf.extras = extras.clone(ctx.allocator);
	}
	if (resolve_collider_mode(ctx.opts.collider_mode, collider) != NONE && lod0_tri != null)
	{
		copy_collider_tri(&leaf.collider_tri, lod0_tri, ctx.allocator);
		leaf.has_collider_tri = true;
	}
	return leaf;
}

fn void? emit_unbaked_proto_leaf(
	GlbExportCtx* ctx,
	String mesh_label,
	String leaf_rel,
	PolyMesh* work_mesh,
	List {EmittedProtoLeaf}* out_leaves
) @private => @pool()
{
	if (work_mesh == null || work_mesh.is_empty()) return;

	PolyMesh wuv_copy;
	bool cloned = false;
	defer if (cloned) wuv_copy.free();
	PolyMesh* eff_mesh = work_mesh;
	if (tex::mesh_has_world_uv_material(ctx.scene, work_mesh))
	{
		wuv_copy = work_mesh.clone(mem);
		cloned = true;
		tex::apply_world_uv_to_mesh(ctx.scene, &wuv_copy);
		eff_mesh = &wuv_copy;
	}

	TriMesh lod0_tri = eff_mesh.triangulate(tmem);
	sz tri_count = math::min(lod0_tri.tri_materials.len(), lod0_tri.indices.len() / 3);
	if (lod0_tri.positions.len() == 0 || tri_count == 0) return;

	QuantizeTransform qt0 = ctx.opts.quantize
		? compute_tri_quantize_transform(&lod0_tri, { 0, 0, 0 })
		: (QuantizeTransform){};
	String lod0_name = ctx.opts.lods > 1
		? string::tformat("%s_LOD0", mesh_label)
		: mesh_label;
	uint gltf_mesh = ctx.builder.add_mesh(lod0_name);
	sz emitted = emit_tri_primitives(ctx, gltf_mesh, &lod0_tri, { 0, 0, 0 }, null, false, qt0)!;
	if (emitted == 0) return;
	ctx.stats.meshes++;

	TriMesh proxy_col_tri;
	TriMesh* leaf_col_tri = &lod0_tri;
	if (eff_mesh.collider_proxy != null && !eff_mesh.collider_proxy.is_empty())
	{
		proxy_col_tri = eff_mesh.collider_proxy.triangulate(tmem);
		Vec3f shift = kmath::vec3d_to_f(eff_mesh.collider_proxy.pivot - eff_mesh.pivot);
		if (shift.x != 0.0f || shift.y != 0.0f || shift.z != 0.0f)
		{
			foreach (&p : proxy_col_tri.positions) *p += shift;
		}
		leaf_col_tri = &proxy_col_tri;
	}
	EmittedProtoLeaf leaf = make_emitted_proto_leaf(
		ctx, leaf_rel, gltf_mesh, qt0, eff_mesh.pivot, eff_mesh.collider, eff_mesh.collider_is_trigger,
		&eff_mesh.extras, leaf_col_tri);
	defer catch leaf.free(ctx.allocator);

	if (ctx.opts.lods > 1)
	{
		PolyMesh cur_poly = eff_mesh.clone(mem);
		defer cur_poly.free();

		mesh::DecimateOptions dec_opts = make_lod_decimate_opts(ctx.opts.lod_ratio);

		for (uint level = 1; level < ctx.opts.lods; level++)
		{
			decimate_lod_step(&cur_poly, dec_opts);

			@pool()
			{
				TriMesh lod_tri = cur_poly.triangulate(tmem);
				sz lod_tris = math::min(lod_tri.tri_materials.len(), lod_tri.indices.len() / 3);
				if (lod_tri.positions.len() > 0 && lod_tris > 0)
				{
					QuantizeTransform lod_qt = ctx.opts.quantize
						? compute_tri_quantize_transform(&lod_tri, { 0, 0, 0 })
						: (QuantizeTransform){};
					String lod_name = string::tformat("%s_LOD%d", mesh_label, level);
					uint lod_mesh = ctx.builder.add_mesh(lod_name);
					sz lod_emitted = emit_tri_primitives(ctx, lod_mesh, &lod_tri, { 0, 0, 0 }, null, false, lod_qt)!;
					if (lod_emitted > 0)
					{
						ctx.stats.meshes++;
						leaf.lod_meshes.push(lod_mesh);
						leaf.lod_qts.push(lod_qt);
					}
				}
			};
		}
	}

	out_leaves.push(leaf);
}

fn void? collect_unbaked_proto_group_leaves(
	GlbExportCtx* ctx,
	String proto_label,
	mesh::SceneGroup* grp,
	Mat4d parent_xform,
	String rel_prefix,
	int depth,
	List {EmittedProtoLeaf}* out_leaves
) @private => @pool()
{
	Mat4d cur_xform = parent_xform.mul(grp.local_matrix());
	foreach (&c : grp.children)
	{
		String child_rel = rel_prefix.len > 0 ? string::tformat("%s/%s", rel_prefix, c.name) : c.name;
		switch (c.kind)
		{
			case MESH:
				if (c.mesh.verts.len() == 0 || c.mesh.faces.len() == 0) continue;
				PolyMesh work = c.mesh.clone(mem);
				defer work.free();
				if (!cur_xform.is_identity()) work.transform(cur_xform);
				// Flatten every GROUP leaf into prototype space with zero pivot so sibling leaves share instance accessors.
				work.pivot = { 0.0, 0.0, 0.0 };
				String leaf_label = string::tformat("%s/%s", proto_label, child_rel);
				emit_unbaked_proto_leaf(ctx, leaf_label, child_rel, &work, out_leaves)!;
			case GROUP:
				if (c.group != null)
				{
					collect_unbaked_proto_group_leaves(
						ctx, proto_label, c.group, cur_xform, child_rel, depth, out_leaves)!;
				}
			case INSTANCES:
				if (c.inst == null || c.inst.transforms.len() == 0 || depth >= MAX_PROTO_NESTING) continue;
				mesh::ScenePrototype*? sub_res = ctx.scene.find_prototype(c.inst.proto_id);
				if (catch sub_res) continue;
				Mat4d set_xform = cur_xform.mul(c.inst.local_matrix());
				foreach (ti, &tr : c.inst.transforms)
				{
					Mat4d inst_xform = set_xform.mul(tr.local_matrix());
					String inst_rel = c.inst.transforms.len() == 1
						? child_rel
						: string::tformat("%s#%d", child_rel, ti);
					switch (sub_res.kind)
					{
						case EXTERNAL:
							continue;
						case MESH:
							if (sub_res.mesh.verts.len() == 0 || sub_res.mesh.faces.len() == 0) continue;
							PolyMesh work = sub_res.mesh.clone(mem);
							defer work.free();
							if (!inst_xform.is_identity()) work.transform(inst_xform);
							work.pivot = { 0.0, 0.0, 0.0 };
							String leaf_label = string::tformat("%s/%s", proto_label, inst_rel);
							emit_unbaked_proto_leaf(ctx, leaf_label, inst_rel, &work, out_leaves)!;
						case GROUP:
							collect_unbaked_proto_group_leaves(
								ctx, proto_label, &sub_res.group, inst_xform, inst_rel, depth + 1, out_leaves)!;
					}
				}
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn EmittedProto*? ensure_unbaked_proto(GlbExportCtx* ctx, mesh::ProtoId proto_id) @private => @pool()
{
	if (proto_id == mesh::INVALID_PROTO || (ulong)proto_id >= (ulong)ctx.proto_cache.len) return null;
	EmittedProto* ep = &ctx.proto_cache[(sz)proto_id];
	if (ep.built) return ep;

	mesh::ScenePrototype* src_proto = ctx.scene.prototypes.get_ref((sz)proto_id);
	ep.built = true;
	ep.kind = src_proto.kind;
	ep.preview_kind = src_proto.preview_kind;
	if (src_proto.kind == EXTERNAL && src_proto.external_uri.len > 0)
	{
		ep.external_uri = src_proto.external_uri.copy(ctx.allocator);
	}
	ep.leaves.init(ctx.allocator);

	String proto_label = src_proto.name.len > 0
		? src_proto.name
		: string::tformat("proto_%d", (uint)proto_id);

	switch (src_proto.kind)
	{
		case MESH:
			if (!src_proto.mesh.is_empty())
			{
				emit_unbaked_proto_leaf(ctx, proto_label, "", &src_proto.mesh, &ep.leaves)!;
			}
		case GROUP:
			collect_unbaked_proto_group_leaves(
				ctx, proto_label, &src_proto.group, kmath::mat4d_identity(), "", 0, &ep.leaves)!;
		case EXTERNAL:
			if (ctx.opts.inline_external_refs && src_proto.has_preview)
			{
				if (src_proto.preview_kind == GROUP)
				{
					collect_unbaked_proto_group_leaves(
						ctx, proto_label, &src_proto.group, kmath::mat4d_identity(), "", 0, &ep.leaves)!;
				}
				else if (!src_proto.mesh.is_empty())
				{
					emit_unbaked_proto_leaf(ctx, proto_label, "", &src_proto.mesh, &ep.leaves)!;
				}
			}
	}
	return ep;
}

fn EmittedProto*? ensure_baked_proto(GlbExportCtx* ctx, sz proto_idx) @private => @pool()
{
	tex::BakedScene* baked = ctx.opts.baked;
	if (baked == null || proto_idx < 0 || proto_idx >= ctx.proto_cache.len) return null;
	EmittedProto* ep = &ctx.proto_cache[proto_idx];
	if (ep.built) return ep;

	tex::BakedPrototype* bproto = baked.prototypes.get_ref(proto_idx);
	ep.built = true;
	ep.kind = bproto.kind;
	if (bproto.kind == EXTERNAL && bproto.external_uri.len > 0)
	{
		ep.external_uri = bproto.external_uri.copy(ctx.allocator);
		if (try src_pr = ctx.scene.find_prototype(bproto.proto_id))
		{
			ep.preview_kind = src_pr.preview_kind;
		}
	}
	ep.leaves.init(ctx.allocator);
	if (ep.kind == EXTERNAL && !ctx.opts.inline_external_refs) return ep;

	bool multi_part = baked.parts.len() > 1;
	foreach (&bleaf : bproto.leaves)
	{
		if (bleaf.part_idx < 0 || bleaf.part_idx >= baked.parts.len()) continue;
		tex::BakedPart* bpart = baked.parts.get_ref(bleaf.part_idx);
		sz tri_count = math::min(bpart.tri.tri_materials.len(), bpart.tri.indices.len() / 3);
		if (bpart.tri.positions.len() == 0 || tri_count == 0) continue;

		sz extra_lods = resolve_baked_extra_lods(bpart, ctx.opts.lods);
		int[] baked_mat_remap = alloc::new_array(tmem, int, ctx.scene.materials.len());
		foreach (&slot : baked_mat_remap) *slot = -1;

		QuantizeTransform qt0 = ctx.opts.quantize
			? compute_tri_quantize_transform(&bpart.tri, { 0, 0, 0 })
			: (QuantizeTransform){};
		String lod0_name = extra_lods > 0
			? string::tformat("%s_LOD0", bpart.part_name)
			: bpart.part_name;
		uint gltf_mesh = ctx.builder.add_mesh(lod0_name);
		sz emitted = emit_tri_primitives(
			ctx, gltf_mesh, &bpart.tri, { 0, 0, 0 }, bpart, multi_part, qt0, baked_mat_remap: baked_mat_remap)!;
		if (emitted == 0) continue;
		ctx.stats.meshes++;

		TriMesh* leaf_col_tri = bpart.has_collider_proxy ? &bpart.collider_proxy_tri : &bpart.tri;
		EmittedProtoLeaf leaf = make_emitted_proto_leaf(
			ctx, bleaf.name, gltf_mesh, qt0, bpart.pivot, bpart.collider, bpart.collider_is_trigger,
			&bpart.extras, leaf_col_tri);
		defer catch leaf.free(ctx.allocator);

		for (sz li = 0; li < extra_lods; li++)
		{
			TriMesh* lod_tri = bpart.lods.get_ref(li);
			sz lod_tris = math::min(lod_tri.tri_materials.len(), lod_tri.indices.len() / 3);
			if (lod_tri.positions.len() == 0 || lod_tris == 0) continue;

			QuantizeTransform lod_qt = ctx.opts.quantize
				? compute_tri_quantize_transform(lod_tri, { 0, 0, 0 })
				: (QuantizeTransform){};
			String lod_name = string::tformat("%s_LOD%d", bpart.part_name, li + 1);
			uint lod_mesh = ctx.builder.add_mesh(lod_name);
			sz lod_emitted = emit_tri_primitives(
				ctx, lod_mesh, lod_tri, { 0, 0, 0 }, bpart, multi_part, lod_qt, baked_mat_remap: baked_mat_remap)!;
			if (lod_emitted > 0)
			{
				ctx.stats.meshes++;
				leaf.lod_meshes.push(lod_mesh);
				leaf.lod_qts.push(lod_qt);
			}
		}

		ep.leaves.push(leaf);
	}
	return ep;
}

fn void attach_gltf_node(GltfBuilder* builder, uint node_idx, int parent_node) @private @inline
{
	if (parent_node >= 0)
	{
		builder.add_child((uint)parent_node, node_idx);
	}
	else
	{
		builder.add_root(node_idx);
	}
}

fn bool emit_instance_set_common(
	GlbExportCtx* ctx,
	EmittedProto* ep,
	String name,
	String node_path,
	Vec3d translation,
	Vec4d rotation,
	Vec3d scale,
	mesh::NodeExtras* inst_extras,
	InstanceTransform[] transforms,
	int parent_node = -1,
	String anim_leaf_name = ""
) @private => @pool()
{
	if (ep == null || transforms.len == 0) return false;
	bool emit_as_external = ep.kind == EXTERNAL && ep.external_uri.len > 0
		&& (!ctx.opts.inline_external_refs || ep.leaves.len() == 0);
	if (!emit_as_external && ep.leaves.len() == 0) return false;

	GltfBuilder* builder = ctx.builder;
	Vec3 tr_t = kmath::vec3d_to_f(translation);
	Vec4d nr = kmath::quat_norm(rotation);
	Quaternionf q_rot = { (float)nr.x, (float)nr.y, (float)nr.z, (float)nr.w };
	Vec3 tr_s = kmath::vec3d_to_f(scale);

	String eff_leaf = anim_leaf_name.len > 0 ? anim_leaf_name : name;
	bool is_top_level = parent_node < 0 && eff_leaf == node_path;

	if (emit_as_external)
	{
		uint node = builder.add_node(name, mesh: -1, translation: tr_t, rotation: q_rot, scale: tr_s);
		attach_gltf_node(builder, node, parent_node);
		apply_node_extras(builder, node, inst_extras);
		uint fidx = builder.add_file(ep.external_uri, external_ref_label(ep.external_uri));
		builder.set_node_file(node, fidx);
		EmittedInstAttrs iattrs = emit_instance_attributes(builder, transforms, { 0.0, 0.0, 0.0 }, {});
		builder.add_instancing(node, iattrs.attrs[0:iattrs.count]);
		ctx.tracker.record_node(node_path, eff_leaf, node, is_top_level: is_top_level);
		ctx.stats.nodes++;
		ctx.stats.instances += transforms.len;
		return true;
	}

	List {CachedInstAttrKey} attr_cache;
	attr_cache.tinit();

	mesh::ProtoKind emit_kind = ep.kind == EXTERNAL ? ep.preview_kind : ep.kind;
	switch (emit_kind)
	{
		case EXTERNAL:
			return false;
		case MESH:
			EmittedProtoLeaf* leaf = ep.leaves.get_ref(0);
			sz lod_count = 1 + leaf.lod_meshes.len();

			mesh::NodeExtras merged_extras;
			mesh::NodeExtras* eff_extras = inst_extras;
			if (!leaf.extras.is_empty())
			{
				if (inst_extras != null && !inst_extras.is_empty())
				{
					merged_extras = leaf.extras.clone(tmem);
					merged_extras.merge_from(inst_extras);
					eff_extras = &merged_extras;
				}
				else
				{
					eff_extras = &leaf.extras;
				}
			}
			ColliderMode eff_col = resolve_collider_mode(ctx.opts.collider_mode, leaf.collider);

			if (lod_count == 1)
			{
				uint node = builder.add_node(
					name,
					mesh: (int)leaf.gltf_mesh,
					translation: tr_t,
					rotation: q_rot,
					scale: tr_s
				);
				attach_gltf_node(builder, node, parent_node);
				apply_node_extras(builder, node, eff_extras);
				EmittedInstAttrs iattrs = resolve_cached_inst_attrs(
					builder, &attr_cache, transforms, leaf.pivot, leaf.qt);
				builder.add_instancing(node, iattrs.attrs[0:iattrs.count]);
				if (eff_col != NONE && leaf.has_collider_tri)
				{
					emit_watertight_node_collider(
						builder, node, (int)leaf.gltf_mesh, name, &leaf.collider_tri, null,
						eff_col, leaf.qt.enabled, &ctx.stats, is_trigger: leaf.collider_is_trigger
					);
				}
				ctx.tracker.record_node(node_path, eff_leaf, node, is_top_level: is_top_level);
				ctx.stats.nodes++;
			}
			else
			{
				bool is_animated = ctx.tracker.is_node_animated(node_path, eff_leaf);
				int lod_parent = parent_node;
				Vec3 lod_t = tr_t;
				Quaternionf lod_r = q_rot;
				Vec3 lod_s = tr_s;
				if (is_animated)
				{
					uint anim_parent = builder.add_node(
						name, mesh: -1, translation: tr_t, rotation: q_rot, scale: tr_s);
					attach_gltf_node(builder, anim_parent, parent_node);
					apply_node_extras(builder, anim_parent, eff_extras);
					ctx.tracker.record_node(node_path, eff_leaf, anim_parent, is_top_level: is_top_level);
					ctx.stats.nodes++;
					lod_parent = (int)anim_parent;
					lod_t = { 0, 0, 0 };
					lod_r = { 0, 0, 0, 1 };
					lod_s = { 1, 1, 1 };
				}

				for (sz li = 0; li < lod_count; li++)
				{
					uint mesh_idx = li == 0 ? leaf.gltf_mesh : leaf.lod_meshes[li - 1];
					QuantizeTransform lqt = li == 0 ? leaf.qt : leaf.lod_qts[li - 1];
					String lod_name = string::tformat("%s_LOD%d", name, li);
					uint lod_node = builder.add_node(
						lod_name, mesh: (int)mesh_idx, translation: lod_t, rotation: lod_r, scale: lod_s);
					attach_gltf_node(builder, lod_node, lod_parent);
					EmittedInstAttrs iattrs = resolve_cached_inst_attrs(
						builder, &attr_cache, transforms, leaf.pivot, lqt);
					builder.add_instancing(lod_node, iattrs.attrs[0:iattrs.count]);
					if (li == 0)
					{
						if (!is_animated)
						{
							apply_node_extras(builder, lod_node, eff_extras);
							ctx.tracker.record_node(node_path, eff_leaf, lod_node, is_top_level: is_top_level);
						}
						if (eff_col != NONE && leaf.has_collider_tri)
						{
							emit_watertight_node_collider(
								builder, lod_node, (int)mesh_idx, name, &leaf.collider_tri, null,
								eff_col, lqt.enabled, &ctx.stats, is_trigger: leaf.collider_is_trigger
							);
						}
					}
					ctx.stats.nodes++;
				}
			}

		case GROUP:
			uint inst_node = builder.add_node(
				name, mesh: -1, translation: tr_t, rotation: q_rot, scale: tr_s);
			attach_gltf_node(builder, inst_node, parent_node);
			apply_node_extras(builder, inst_node, inst_extras);
			ctx.tracker.record_node(node_path, eff_leaf, inst_node, is_top_level: is_top_level);
			ctx.stats.nodes++;

			foreach (&leaf : ep.leaves)
			{
				sz lod_count = 1 + leaf.lod_meshes.len();
				ColliderMode eff_col = resolve_collider_mode(ctx.opts.collider_mode, leaf.collider);
				for (sz li = 0; li < lod_count; li++)
				{
					uint mesh_idx = li == 0 ? leaf.gltf_mesh : leaf.lod_meshes[li - 1];
					QuantizeTransform lqt = li == 0 ? leaf.qt : leaf.lod_qts[li - 1];
					String child_name = lod_count == 1
						? leaf.name
						: string::tformat("%s_LOD%d", leaf.name, li);
					uint leaf_node = builder.add_node(child_name, mesh: (int)mesh_idx);
					builder.add_child(inst_node, leaf_node);
					EmittedInstAttrs iattrs = resolve_cached_inst_attrs(
						builder, &attr_cache, transforms, leaf.pivot, lqt);
					builder.add_instancing(leaf_node, iattrs.attrs[0:iattrs.count]);
					if (li == 0)
					{
						apply_node_extras(builder, leaf_node, &leaf.extras);
						if (eff_col != NONE && leaf.has_collider_tri)
						{
							emit_watertight_node_collider(
								builder, leaf_node, (int)mesh_idx, leaf.name, &leaf.collider_tri, null,
								eff_col, lqt.enabled, &ctx.stats, is_trigger: leaf.collider_is_trigger
							);
						}
					}
					ctx.stats.nodes++;
				}
			}
	}

	ctx.stats.instances += transforms.len;
	return true;
}

fn bool? emit_unbaked_instance_set(
	GlbExportCtx* ctx,
	String name,
	String node_path,
	mesh::SceneInstanceSet* inst,
	int parent_node = -1,
	Mat4d ancestor_xform = kmath::mat4d_identity(),
	String anim_leaf_name = ""
) @private
{
	if (inst == null || inst.transforms.len() == 0) return false;
	EmittedProto* ep = ensure_unbaked_proto(ctx, inst.proto_id)!;
	if (ep == null || (ep.leaves.len() == 0 && ep.kind != EXTERNAL)) return false;

	Vec3d tr_t = inst.translation;
	Vec4d tr_r = inst.rotation;
	Vec3d tr_s = inst.scale;
	if (!ancestor_xform.is_identity())
	{
		Mat4d combined = ancestor_xform.mul(inst.local_matrix());
		mat4d_decompose_trs(combined, &tr_t, &tr_r, &tr_s);
	}

	return emit_instance_set_common(
		ctx,
		ep,
		name,
		node_path,
		tr_t,
		tr_r,
		tr_s,
		&inst.extras,
		inst.transforms.array_view(),
		parent_node: parent_node,
		anim_leaf_name: anim_leaf_name
	);
}

fn bool? emit_baked_instance_set_node(
	GlbExportCtx* ctx,
	tex::BakedInstanceSet* binst,
	int parent_node = -1,
	Mat4d ancestor_xform = kmath::mat4d_identity(),
	String override_name = "",
	String override_path = "",
	String anim_leaf_name = ""
) @private
{
	if (binst == null || binst.transforms.len() == 0) return false;
	EmittedProto* ep = ensure_baked_proto(ctx, binst.proto_idx)!;
	if (ep == null || (ep.leaves.len() == 0 && ep.kind != EXTERNAL)) return false;

	String name = override_name.len > 0 ? override_name : binst.name;
	String node_path = override_path.len > 0
		? override_path
		: (binst.node_path.len > 0 ? binst.node_path : name);
	Vec3d tr_t = binst.translation;
	Vec4d tr_r = binst.rotation;
	Vec3d tr_s = binst.scale;
	if (!ancestor_xform.is_identity())
	{
		Mat4d local = kmath::mat4d_from_trs(binst.translation, binst.rotation, binst.scale);
		Mat4d combined = ancestor_xform.mul(local);
		mat4d_decompose_trs(combined, &tr_t, &tr_r, &tr_s);
	}

	return emit_instance_set_common(
		ctx,
		ep,
		name,
		node_path,
		tr_t,
		tr_r,
		tr_s,
		&binst.extras,
		binst.transforms.array_view(),
		parent_node: parent_node,
		anim_leaf_name: anim_leaf_name
	);
}

fn void? emit_unbaked_merged_group_instances(
	GlbExportCtx* ctx,
	String grp_path,
	mesh::SceneGroup* grp,
	Mat4d parent_xform,
	sz* preserved_count
) @private => @pool()
{
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	foreach (&c : grp.children)
	{
		String child_path = string::tformat("%s/%s", grp_path, c.name);
		switch (c.kind)
		{
			case MESH:
				break;
			case GROUP:
				if (c.group != null)
				{
					emit_unbaked_merged_group_instances(ctx, child_path, c.group, cur, preserved_count)!;
				}
			case INSTANCES:
				if (c.inst != null && emit_unbaked_instance_set(
					ctx,
					child_path,
					child_path,
					c.inst,
					parent_node: -1,
					ancestor_xform: cur,
					anim_leaf_name: c.name
				)!)
				{
					(*preserved_count)++;
				}
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn void? emit_baked_merged_group_instances(
	GlbExportCtx* ctx,
	tex::BakedGroup* grp,
	Mat4d parent_xform,
	String parent_path,
	sz* preserved_count
) @private => @pool()
{
	tex::BakedScene* baked = ctx.opts.baked;
	String grp_path = parent_path.len > 0
		? string::tformat("%s/%s", parent_path, grp.name)
		: (grp.node_path.len > 0 ? grp.node_path : grp.name);
	Mat4d cur = parent_xform.mul(kmath::mat4d_from_trs(grp.translation, grp.rotation, grp.scale));
	foreach (&c : grp.children)
	{
		String child_path = string::tformat("%s/%s", grp_path, c.name);
		switch (c.kind)
		{
			case MESH:
				break;
			case GROUP:
				if (c.group != null)
				{
					emit_baked_merged_group_instances(ctx, c.group, cur, grp_path, preserved_count)!;
				}
			case INSTANCES:
				if (c.inst_idx >= 0 && c.inst_idx < baked.instances.len())
				{
					tex::BakedInstanceSet* binst = baked.instances.get_ref(c.inst_idx);
					if (emit_baked_instance_set_node(
						ctx,
						binst,
						parent_node: -1,
						ancestor_xform: cur,
						override_name: child_path,
						override_path: child_path,
						anim_leaf_name: c.name
					)!)
					{
						(*preserved_count)++;
					}
				}
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn void emit_merge_preserved_warning(GlbExportCtx* ctx, sz preserved_count) @private => @pool()
{
	if (preserved_count <= 0) return;
	push_export_warning(
		ctx,
		string::tformat(
			"--merge preserved %d instanced node(s) as EXT_mesh_gpu_instancing instead of flattening them",
			preserved_count
		)
	);
}

fn bool? emit_unbaked_group(
	GlbExportCtx* ctx,
	String name,
	mesh::SceneGroup* grp,
	int parent_node,
	String parent_path = "",
	Mat4d parent_xform = kmath::mat4d_identity()
) @private => @pool()
{
	if (!group_has_exportable_children(grp, ctx.scene)) return false;

	GltfBuilder* builder = ctx.builder;
	String grp_path = parent_path.len > 0 ? string::tformat("%s/%s", parent_path, name) : name;
	Mat4d cur_xform = parent_xform.mul(grp.local_matrix());
	uint gnode = builder.add_node(
		name,
		mesh: -1,
		translation: kmath::vec3d_to_f(grp.translation),
		rotation: { (float)grp.rotation.x, (float)grp.rotation.y, (float)grp.rotation.z, (float)grp.rotation.w },
		scale: kmath::vec3d_to_f(grp.scale)
	);
	if (parent_node >= 0)
	{
		builder.add_child((uint)parent_node, gnode);
	}
	else
	{
		builder.add_root(gnode);
	}
	apply_node_extras(builder, gnode, &grp.extras);
	if (grp.has_authored_collider())
	{
		emit_proxy_collider(
			builder, gnode, name, grp.collider_proxy, grp.collider,
			grp.collider_is_trigger, DIRECT, &ctx.stats);
	}
	ctx.tracker.record_node(grp_path, name, gnode, is_top_level: parent_node < 0);
	ctx.stats.nodes++;

	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				emit_unbaked_mesh_node(
					ctx, -1, c.name, &c.mesh, parent_node: (int)gnode, parent_path: grp_path, world_xform: cur_xform);
			case GROUP:
				if (c.group != null)
				{
					emit_unbaked_group(ctx, c.name, c.group, (int)gnode, parent_path: grp_path, parent_xform: cur_xform)!;
				}
			case INSTANCES:
				if (c.inst != null)
				{
					String child_path = string::tformat("%s/%s", grp_path, c.name);
					emit_unbaked_instance_set(
						ctx,
						c.name,
						child_path,
						c.inst,
						parent_node: (int)gnode,
						anim_leaf_name: c.name
					)!;
				}
			case LIGHT:
				if (c.light != null)
				{
					String child_path = string::tformat("%s/%s", grp_path, c.name);
					emit_scene_light(ctx, c.name, c.light, parent_node: (int)gnode, node_path: child_path, anim_leaf_name: c.name);
				}
			case CAMERA:
				if (c.camera != null)
				{
					String child_path = string::tformat("%s/%s", grp_path, c.name);
					emit_scene_camera(ctx, c.name, c.camera, parent_node: (int)gnode, node_path: child_path, anim_leaf_name: c.name);
				}
			case SOCKET:
				if (c.socket != null)
				{
					String child_path = string::tformat("%s/%s", grp_path, c.name);
					emit_scene_socket(ctx, c.name, c.socket, parent_node: (int)gnode, node_path: child_path, anim_leaf_name: c.name);
				}
		}
	}
	return true;
}

fn void append_mesh_to_merged(
	TriMesh* merged,
	PolyMesh* src_mesh,
	bool* keep_uvs,
	bool* keep_tangents,
	mesh::Scene* scene = null
) @private => @pool()
{
	if (src_mesh == null || src_mesh.is_empty()) return;

	PolyMesh wuv_copy;
	bool has_wuv_copy = false;
	defer if (has_wuv_copy) wuv_copy.free();
	PolyMesh* eff_mesh = src_mesh;
	if (scene != null && tex::mesh_has_world_uv_material(scene, src_mesh))
	{
		wuv_copy = src_mesh.clone(mem);
		has_wuv_copy = true;
		tex::apply_world_uv_to_mesh(scene, &wuv_copy);
		eff_mesh = &wuv_copy;
	}

	TriMesh part_tri = eff_mesh.triangulate(tmem);
	sz vert_count = part_tri.positions.len();
	if (vert_count == 0 || part_tri.tri_materials.len() == 0) return;

	bool has_uvs = part_tri.uvs.len() == vert_count;
	bool has_tangents = part_tri.tangents.len() == vert_count;
	bool has_colors = part_tri.colors.len() == vert_count;
	bool has_masks = part_tri.masks.len() == vert_count;
	Vec3f offset = kmath::vec3d_to_f(eff_mesh.pivot);

	if (merged.positions.len() == 0)
	{
		*keep_uvs = has_uvs;
		*keep_tangents = has_tangents;
	}
	else
	{
		if (!*keep_uvs && has_uvs)
		{
			// Backfill metric box UVs for earlier UV-less parts so TEXCOORD_0 stays intact across the merged mesh.
			sz existing = merged.positions.len();
			merged.uvs.reserve(existing);
			for (sz i = 0; i < existing; i++)
			{
				merged.uvs.push(tex::box_uv_from_pos_norm(
					kmath::vec3f_to_d(merged.positions[i]), kmath::vec3f_to_d(merged.normals[i])));
			}
			*keep_uvs = true;
		}
		if (*keep_tangents && !has_tangents)
		{
			merged.tangents.clear();
			*keep_tangents = false;
		}
	}

	bool merged_has_colors = merged.colors.len() > 0;
	if (!merged_has_colors && has_colors)
	{
		merged.color_mode = part_tri.color_mode;
		Vec4f fill = merged.color_mode.neutral();
		sz existing = merged.positions.len();
		merged.colors.reserve(existing);
		for (sz i = 0; i < existing; i++) merged.colors.push(fill);
		merged_has_colors = true;
	}
	else if (merged_has_colors && has_colors && part_tri.color_mode == TINT)
	{
		merged.color_mode = TINT;
	}

	bool merged_has_masks = merged.masks.len() > 0;
	if (!merged_has_masks && has_masks)
	{
		Vec4f fill = { 0.0f, 0.0f, 0.0f, 1.0f };
		sz existing = merged.positions.len();
		merged.masks.reserve(existing);
		for (sz i = 0; i < existing; i++) merged.masks.push(fill);
		merged_has_masks = true;
	}

	uint base_vert = (uint)merged.positions.len();
	bool merged_was_empty = base_vert == 0;
	bool keep_skin = false;
	if (merged_was_empty)
	{
		if (part_tri.has_skin())
		{
			if (merged.skin_skeleton.len > 0) alloc::free(merged.allocator, merged.skin_skeleton);
			merged.skin_skeleton = part_tri.skin_skeleton.copy(merged.allocator);
			keep_skin = true;
		}
		else if (merged.skin_skeleton.len > 0 || merged.skin.len() > 0)
		{
			if (merged.skin_skeleton.len > 0) alloc::free(merged.allocator, merged.skin_skeleton);
			merged.skin_skeleton = "";
			merged.skin.clear();
		}
	}
	else if (merged.has_skin() && part_tri.has_skin() && merged.skin_skeleton == part_tri.skin_skeleton)
	{
		keep_skin = true;
	}
	else if (merged.skin_skeleton.len > 0 || merged.skin.len() > 0)
	{
		if (merged.skin_skeleton.len > 0) alloc::free(merged.allocator, merged.skin_skeleton);
		merged.skin_skeleton = "";
		merged.skin.clear();
	}

	foreach (pos : part_tri.positions) merged.positions.push(pos + offset);
	if (keep_skin) merged.skin.push_all(part_tri.skin.array_view());
	merged.normals.push_all(part_tri.normals.array_view());
	if (*keep_uvs)
	{
		if (has_uvs)
		{
			merged.uvs.push_all(part_tri.uvs.array_view());
		}
		else
		{
			merged.uvs.reserve(vert_count);
			for (sz i = 0; i < vert_count; i++)
			{
				merged.uvs.push(tex::box_uv_from_pos_norm(
					kmath::vec3f_to_d(part_tri.positions[i] + offset), kmath::vec3f_to_d(part_tri.normals[i])));
			}
		}
	}
	if (*keep_tangents) merged.tangents.push_all(part_tri.tangents.array_view());
	if (merged_has_colors)
	{
		if (has_colors)
		{
			merged.colors.push_all(part_tri.colors.array_view());
		}
		else
		{
			Vec4f fill = merged.color_mode.neutral();
			merged.colors.reserve(vert_count);
			for (sz i = 0; i < vert_count; i++) merged.colors.push(fill);
		}
	}
	if (merged_has_masks)
	{
		if (has_masks)
		{
			merged.masks.push_all(part_tri.masks.array_view());
		}
		else
		{
			Vec4f fill = { 0.0f, 0.0f, 0.0f, 1.0f };
			merged.masks.reserve(vert_count);
			for (sz i = 0; i < vert_count; i++) merged.masks.push(fill);
		}
	}
	foreach (idx : part_tri.indices) merged.indices.push(idx + base_vert);
	merged.tri_materials.push_all(part_tri.tri_materials.array_view());
}

fn void append_group_to_merged_poly(
	PolyMesh* merged_poly,
	mesh::Scene* scene,
	mesh::SceneGroup* grp,
	Mat4d parent_xform,
	bool cull_hidden
) @private
{
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	bool has_xform = !cur.is_identity();
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (c.mesh.collider_only || c.mesh.verts.len() == 0 || c.mesh.faces.len() == 0) continue;
				if (has_xform || cull_hidden)
				{
					PolyMesh work = c.mesh.clone(mem);
					defer work.free();
					if (has_xform) work.transform(cur);
					if (cull_hidden)
					{
						(void)mesh::cull_scene_part_contacts(scene, -1, &work);
						if (work.faces.len() == 0) continue;
					}
					merged_poly.append(&work);
				}
				else
				{
					merged_poly.append(&c.mesh);
				}
			case GROUP:
				if (c.group != null) append_group_to_merged_poly(merged_poly, scene, c.group, cur, cull_hidden);
			case INSTANCES:
				break;
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn void append_group_to_merged_tri(
	TriMesh* merged,
	mesh::Scene* scene,
	mesh::SceneGroup* grp,
	Mat4d parent_xform,
	bool cull_hidden,
	bool* keep_uvs,
	bool* keep_tangents
) @private
{
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	bool has_xform = !cur.is_identity();
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (c.mesh.collider_only || c.mesh.verts.len() == 0 || c.mesh.faces.len() == 0) continue;
				if (has_xform || cull_hidden)
				{
					PolyMesh work = c.mesh.clone(mem);
					defer work.free();
					if (has_xform) work.transform(cur);
					if (cull_hidden)
					{
						(void)mesh::cull_scene_part_contacts(scene, -1, &work);
						if (work.faces.len() == 0) continue;
					}
					append_mesh_to_merged(merged, &work, keep_uvs, keep_tangents, scene);
				}
				else
				{
					append_mesh_to_merged(merged, &c.mesh, keep_uvs, keep_tangents, scene);
				}
			case GROUP:
				if (c.group != null)
				{
					append_group_to_merged_tri(merged, scene, c.group, cur, cull_hidden, keep_uvs, keep_tangents);
				}
			case INSTANCES:
				break;
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn bool? emit_merged_scene(GlbExportCtx* ctx) @private
{
	Mat4d ident = kmath::mat4d_identity();
	PolyMesh merged_poly;
	bool has_merged_poly = false;
	defer if (has_merged_poly) merged_poly.free();

	TriMesh lod0_tri;
	bool has_lod0_tri = false;
	defer if (has_lod0_tri) lod0_tri.free();

	String root_name = "scene";
	if (ctx.opts.lods > 1)
	{
		root_name = "scene_LOD0";
		merged_poly.init(mem);
		has_merged_poly = true;
		merged_poly.smooth_shading = ctx.scene.default_smooth;
		merged_poly.smooth_angle_deg = ctx.scene.default_smooth_angle;
		merged_poly.pivot = { 0, 0, 0 };

		foreach (part_idx, &part : ctx.scene.parts)
		{
			if (part.hidden || part.mesh.collider_only || part.mesh.verts.len() == 0 || part.mesh.faces.len() == 0) continue;
			if (ctx.opts.cull_hidden)
			{
				PolyMesh work = part.mesh.clone(mem);
				defer work.free();
				(void)mesh::cull_scene_part_contacts(ctx.scene, part_idx, &work);
				if (work.faces.len() == 0) continue;
				merged_poly.append(&work);
			}
			else
			{
				merged_poly.append(&part.mesh);
			}
		}
		foreach (&grp : ctx.scene.groups)
		{
			if (grp.hidden) continue;
			append_group_to_merged_poly(&merged_poly, ctx.scene, &grp.group, ident, ctx.opts.cull_hidden);
		}
		if (merged_poly.faces.len() > 0)
		{
			if (tex::mesh_has_world_uv_material(ctx.scene, &merged_poly))
			{
				tex::apply_world_uv_to_mesh(ctx.scene, &merged_poly);
			}

			lod0_tri = merged_poly.triangulate(mem);
			has_lod0_tri = true;
		}
		else
		{
			merged_poly.free();
			has_merged_poly = false;
		}
	}
	else
	{
		lod0_tri.init(mem);
		has_lod0_tri = true;
		bool keep_uvs = false;
		bool keep_tangents = false;

		foreach (part_idx, &part : ctx.scene.parts)
		{
			if (part.hidden || part.mesh.collider_only || part.mesh.is_empty()) continue;
			if (ctx.opts.cull_hidden)
			{
				PolyMesh work = part.mesh.clone(mem);
				defer work.free();
				(void)mesh::cull_scene_part_contacts(ctx.scene, part_idx, &work);
				if (work.faces.len() == 0) continue;
				append_mesh_to_merged(&lod0_tri, &work, &keep_uvs, &keep_tangents, ctx.scene);
			}
			else
			{
				append_mesh_to_merged(&lod0_tri, &part.mesh, &keep_uvs, &keep_tangents, ctx.scene);
			}
		}
		foreach (&grp : ctx.scene.groups)
		{
			if (grp.hidden) continue;
			append_group_to_merged_tri(&lod0_tri, ctx.scene, &grp.group, ident, ctx.opts.cull_hidden, &keep_uvs, &keep_tangents);
		}
	}

	bool has_authored_colliders = (ctx.opts.collider_mode == NONE) && scene_has_authored_colliders(ctx.scene);
	if (has_lod0_tri && lod0_tri.tri_materials.len() > 0)
	{
		bool any_part_skinned = false;
		foreach (&part : ctx.scene.parts)
		{
			if (!part.hidden && !part.mesh.collider_only && !part.mesh.is_empty() && part.mesh.has_skin())
			{
				any_part_skinned = true;
				break;
			}
		}
		if (any_part_skinned && !lod0_tri.has_skin())
		{
			push_export_warning(ctx, "merged scene mixes skinned and unskinned parts or different skeletons; exporting merged mesh unskinned");
		}
		TriMesh orig_combined;
		bool has_orig_combined = false;
		defer if (has_orig_combined) orig_combined.free();
		if (ctx.opts.cull_hidden && ctx.opts.collider_mode != NONE)
		{
			orig_combined = build_scene_combined_tri(ctx.scene, mem);
			has_orig_combined = true;
		}

		uint merged_node = 0;
		bool ok = emit_tri_mesh(
			ctx,
			root_name,
			&lod0_tri,
			{ 0, 0, 0 },
			null,
			false,
			ctx.opts.collider_mode,
			out_node: &merged_node,
			collider_tri: has_orig_combined ? &orig_combined : null,
			has_external_colliders: has_authored_colliders
		) ?? false;
		if (ok)
		{
			if (ctx.opts.collider_mode == NONE)
			{
				emit_scene_world_colliders(ctx, merged_node);
			}
			if (has_merged_poly)
			{
				emit_unbaked_lods(ctx, "scene", &merged_poly, { 0, 0, 0 });
			}
		}
	}
	else if (has_authored_colliders)
	{
		uint merged_node = ctx.builder.add_node(root_name, mesh: -1, translation: { 0, 0, 0 });
		ctx.builder.add_root(merged_node);
		ctx.stats.nodes++;
		emit_scene_world_colliders(ctx, merged_node);
	}

	sz preserved_inst = 0;
	foreach (&ni : ctx.scene.instances)
	{
		if (ni.hidden) continue;
		if (emit_unbaked_instance_set(ctx, ni.name, ni.name, &ni.inst)!) preserved_inst++;
	}
	foreach (&grp : ctx.scene.groups)
	{
		if (grp.hidden) continue;
		emit_unbaked_merged_group_instances(ctx, grp.name, &grp.group, ident, &preserved_inst)!;
	}
	if (preserved_inst > 0) emit_merge_preserved_warning(ctx, preserved_inst);

	emit_root_rig_nodes(ctx);
	foreach (&grp : ctx.scene.groups)
	{
		if (grp.hidden) continue;
		emit_unbaked_merged_group_rig_nodes(ctx, grp.name, &grp.group, ident);
	}

	return has_non_empty_export(ctx);
}

fn bool? emit_baked_merged_level(
	GlbExportCtx* ctx,
	int[] all_baked_remaps,
	sz mat_count,
	bool multi_part,
	bool use_scene_colliders,
	sz level,
	bool has_lods
) @private => @pool()
{
	GltfBuilder* builder = ctx.builder;
	tex::BakedScene* baked = ctx.opts.baked;
	String level_name = has_lods ? string::tformat("merged_LOD%d", level) : "merged";
	bool has_bounds = false;
	Vec3 pmin = { 0.0f, 0.0f, 0.0f };
	Vec3 pmax = { 0.0f, 0.0f, 0.0f };
	foreach (&part : baked.parts)
	{
		if (part.is_proto_leaf || part.collider_only) continue;
		Vec3 offset = kmath::vec3d_to_f(part.pivot);
		extend_tri_bounds(baked_part_lod_tri(part, level), offset, &has_bounds, &pmin, &pmax);
	}
	if (!has_bounds) return false;

	QuantizeTransform qt = ctx.opts.quantize
		? quantize_transform_from_bounds(pmin, pmax)
		: (QuantizeTransform){};

	uint gltf_mesh = builder.add_mesh(level_name);
	sz prims_before = ctx.stats.primitives;
	foreach (pi, &part : baked.parts)
	{
		if (part.is_proto_leaf || part.collider_only) continue;
		Vec3 offset = kmath::vec3d_to_f(part.pivot);
		int[] part_remap = all_baked_remaps[pi * mat_count : mat_count];
		(void)emit_tri_primitives(
			ctx,
			gltf_mesh,
			baked_part_lod_tri(part, level),
			offset,
			part,
			multi_part,
			qt,
			baked_mat_remap: part_remap
		)!;
	}
	if (ctx.stats.primitives == prims_before) return false;

	bool has_ext_colliders = (level == 0) && (ctx.opts.collider_mode == NONE)
		&& (use_scene_colliders ? scene_has_authored_colliders(ctx.scene) : baked_has_authored_colliders(baked));

	uint node;
	if (level == 0 && qt.enabled && (ctx.opts.collider_mode != NONE || has_ext_colliders))
	{
		node = builder.add_node(level_name, mesh: -1, translation: { 0, 0, 0 });
		uint mesh_node = builder.add_node(
			string::tformat("%s.mesh", level_name),
			mesh: (int)gltf_mesh,
			translation: qt.center,
			scale: qt.scale
		);
		builder.add_child(node, mesh_node);
	}
	else if (qt.enabled)
	{
		node = builder.add_node(level_name, mesh: (int)gltf_mesh, translation: qt.center, scale: qt.scale);
	}
	else
	{
		node = builder.add_node(level_name, mesh: (int)gltf_mesh, translation: { 0, 0, 0 });
	}
	builder.add_root(node);
	ctx.stats.meshes++;
	ctx.stats.nodes++;

	if (level != 0) return true;

	if (ctx.opts.collider_mode != NONE)
	{
		if (use_scene_colliders)
		{
			TriMesh combined = build_scene_combined_tri(ctx.scene, mem);
			defer combined.free();
			emit_watertight_node_collider(
				builder, node, (int)gltf_mesh, level_name, null, &combined, ctx.opts.collider_mode, qt.enabled, &ctx.stats
			);
		}
		else
		{
			TriMesh combined;
			combined.init(mem);
			defer combined.free();
			foreach (&part : baked.parts)
			{
				if (part.is_proto_leaf) continue;
				if (part.tri.positions.len() == 0 || part.tri.indices.len() < 3) continue;
				uint base_vert = (uint)combined.positions.len();
				Vec3 offset = kmath::vec3d_to_f(part.pivot);
				foreach (pos : part.tri.positions) combined.positions.push(pos + offset);
				foreach (idx : part.tri.indices) combined.indices.push(idx + base_vert);
			}
			emit_watertight_node_collider(
				builder, node, (int)gltf_mesh, level_name, &combined, null, ctx.opts.collider_mode, qt.enabled, &ctx.stats
			);
		}
	}
	else if (use_scene_colliders)
	{
		emit_scene_world_colliders(ctx, node);
	}
	else
	{
		foreach (&part : baked.parts)
		{
			if (part.is_proto_leaf) continue;
			emit_baked_part_world_collider(builder, node, part, &ctx.stats);
		}
		Mat4d ident = kmath::mat4d_identity();
		foreach (&grp : baked.groups)
		{
			emit_baked_group_world_colliders(builder, node, grp, ident, &ctx.stats);
		}
	}
	return true;
}

fn void emit_baked_group_world_colliders(
	GltfBuilder* builder,
	uint parent_node,
	tex::BakedGroup* grp,
	Mat4d parent_xform,
	GlbExportStats* stats
) @private => @pool()
{
	if (grp == null) return;
	Mat4d cur = parent_xform.mul(kmath::mat4d_from_trs(grp.translation, grp.rotation, grp.scale));
	if (grp.collider != NONE && grp.has_collider_proxy
		&& grp.collider_proxy_tri.positions.len() > 0 && grp.collider_proxy_tri.indices.len() >= 3)
	{
		TriMesh world_tri;
		world_tri.init(tmem);
		world_tri.positions.reserve(grp.collider_proxy_tri.positions.len());
		foreach (pos : grp.collider_proxy_tri.positions)
		{
			world_tri.positions.push(kmath::vec3d_to_f(cur.mul_point(kmath::vec3f_to_d(pos))));
		}
		world_tri.indices.push_all(grp.collider_proxy_tri.indices.array_view());
		emit_child_collider(builder, parent_node, grp.name, &world_tri, grp.collider, stats, grp.collider_is_trigger);
	}
	foreach (&c : grp.children)
	{
		if (c.kind == GROUP && c.group != null)
		{
			emit_baked_group_world_colliders(builder, parent_node, c.group, cur, stats);
		}
	}
}

fn bool? emit_baked_group(
	GlbExportCtx* ctx,
	tex::BakedGroup* grp,
	int parent_node,
	bool multi_part,
	String parent_path = ""
) @private => @pool()
{
	if (!baked_group_has_parts(ctx.opts.baked, grp)) return false;

	GltfBuilder* builder = ctx.builder;
	tex::BakedScene* baked = ctx.opts.baked;
	String grp_path = parent_path.len > 0
		? string::tformat("%s/%s", parent_path, grp.name)
		: (grp.node_path.len > 0 ? grp.node_path : grp.name);
	uint gnode = builder.add_node(
		grp.name,
		mesh: -1,
		translation: kmath::vec3d_to_f(grp.translation),
		rotation: { (float)grp.rotation.x, (float)grp.rotation.y, (float)grp.rotation.z, (float)grp.rotation.w },
		scale: kmath::vec3d_to_f(grp.scale)
	);
	if (parent_node >= 0)
	{
		builder.add_child((uint)parent_node, gnode);
	}
	else
	{
		builder.add_root(gnode);
	}
	apply_node_extras(builder, gnode, &grp.extras);
	if (grp.collider != NONE && grp.has_collider_proxy
		&& grp.collider_proxy_tri.positions.len() > 0 && grp.collider_proxy_tri.indices.len() >= 3)
	{
		emit_collider_impl(
			builder, gnode, -1, grp.name, &grp.collider_proxy_tri, grp.collider,
			DIRECT, &ctx.stats, grp.collider_is_trigger);
	}
	ctx.tracker.record_node(grp_path, grp.name, gnode, is_top_level: parent_node < 0);
	ctx.stats.nodes++;

	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (c.part_idx < 0 || c.part_idx >= baked.parts.len()) continue;
				tex::BakedPart* part = baked.parts.get_ref(c.part_idx);
				ColliderMode eff = resolve_collider_mode(ctx.opts.collider_mode, part.collider);
				(void)emit_baked_part_lods(ctx, part, multi_part, eff, parent_node: (int)gnode, parent_path: grp_path)!;
			case GROUP:
				if (c.group != null)
				{
					(void)emit_baked_group(ctx, c.group, (int)gnode, multi_part, parent_path: grp_path)!;
				}
			case INSTANCES:
				if (c.inst_idx >= 0 && c.inst_idx < baked.instances.len())
				{
					tex::BakedInstanceSet* binst = baked.instances.get_ref(c.inst_idx);
					String child_path = string::tformat("%s/%s", grp_path, c.name);
					(void)emit_baked_instance_set_node(
						ctx,
						binst,
						parent_node: (int)gnode,
						override_name: c.name,
						override_path: child_path,
						anim_leaf_name: c.name
					)!;
				}
			case LIGHT:
				if (c.light != null)
				{
					String child_path = string::tformat("%s/%s", grp_path, c.name);
					emit_scene_light(ctx, c.name, c.light, parent_node: (int)gnode, node_path: child_path, anim_leaf_name: c.name);
				}
			case CAMERA:
				if (c.camera != null)
				{
					String child_path = string::tformat("%s/%s", grp_path, c.name);
					emit_scene_camera(ctx, c.name, c.camera, parent_node: (int)gnode, node_path: child_path, anim_leaf_name: c.name);
				}
			case SOCKET:
				if (c.socket != null)
				{
					String child_path = string::tformat("%s/%s", grp_path, c.name);
					emit_scene_socket(ctx, c.name, c.socket, parent_node: (int)gnode, node_path: child_path, anim_leaf_name: c.name);
				}
		}
	}
	return true;
}

fn void? emit_baked_scene(GlbExportCtx* ctx) @private
{
	tex::BakedScene* baked = ctx.opts.baked;
	bool multi_part = baked.parts.len() > 1;
	bool use_scene_colliders = ctx.opts.cull_hidden || baked.culled;

	if (baked.has_shared_atlas)
	{
		uint shared_mat = emit_baked_material(ctx, "", false, true, baked.shared_atlas_mat, &baked.shared_atlas)!;
		ctx.shared_mat_override = (int)shared_mat;
	}

	if (ctx.opts.part_name.len > 0)
	{
		if (try idx = baked.part_map[ctx.opts.part_name])
		{
			tex::BakedPart* part = baked.parts.get_ref(idx);
			ColliderMode eff = resolve_collider_mode(ctx.opts.collider_mode, part.collider);
			TriMesh orig_tri;
			bool has_orig = false;
			defer if (has_orig) orig_tri.free();
			if (use_scene_colliders && eff != NONE)
			{
				if (try sp = ctx.scene.find_part(part.part_name))
				{
					orig_tri = sp.mesh.triangulate(mem);
					has_orig = true;
				}
			}
			if (!emit_baked_part_lods(ctx, part, false, eff, collider_tri: has_orig ? &orig_tri : null)!)
			{
				return EXPORT_EMPTY_SCENE~;
			}
			return;
		}
		if (try gidx = baked.group_map[ctx.opts.part_name])
		{
			if (!emit_baked_group(ctx, baked.groups.get_ref(gidx), -1, multi_part)!)
			{
				return EXPORT_EMPTY_SCENE~;
			}
			return;
		}
		if (try iidx = baked.instance_map[ctx.opts.part_name])
		{
			tex::BakedInstanceSet* binst = baked.instances.get_ref(iidx);
			if (!emit_baked_instance_set_node(ctx, binst)!)
			{
				return EXPORT_EMPTY_SCENE~;
			}
			return;
		}
		return EXPORT_PART_NOT_FOUND~;
	}

	if (ctx.opts.merge_all && !baked.merged)
	{
		bool has_non_proto_parts = false;
		sz max_extra = 0;
		foreach (&part : baked.parts)
		{
			if (part.is_proto_leaf) continue;
			has_non_proto_parts = true;
			sz pe = resolve_baked_extra_lods(part, ctx.opts.lods);
			if (pe > max_extra) max_extra = pe;
		}

		if (has_non_proto_parts)
		{
			sz mat_count = ctx.scene.materials.len();
			int[] all_baked_remaps = alloc::new_array(mem, int, baked.parts.len() * mat_count);
			defer alloc::free(mem, all_baked_remaps);
			foreach (&slot : all_baked_remaps) *slot = -1;

			for (sz level = 0; level <= max_extra; level++)
			{
				bool ok = emit_baked_merged_level(
					ctx, all_baked_remaps, mat_count, multi_part, use_scene_colliders, level, max_extra > 0
				)!;
				if (level == 0 && !ok) break;
			}
		}

		sz preserved_inst = 0;
		foreach (&binst : baked.instances)
		{
			if (binst.is_group_child) continue;
			if (emit_baked_instance_set_node(ctx, binst)!) preserved_inst++;
		}
		Mat4d ident = kmath::mat4d_identity();
		foreach (&grp : baked.groups)
		{
			emit_baked_merged_group_instances(ctx, grp, ident, "", &preserved_inst)!;
		}
		if (preserved_inst > 0) emit_merge_preserved_warning(ctx, preserved_inst);
		emit_root_rig_nodes(ctx);
		foreach (&grp : baked.groups)
		{
			emit_baked_merged_group_rig_nodes(ctx, grp, ident, "");
		}
		if (!has_non_empty_export(ctx)) return EXPORT_EMPTY_SCENE~;
		return;
	}

	if (baked.merged)
	{
		TriMesh orig_combined;
		bool has_orig_combined = false;
		defer if (has_orig_combined) orig_combined.free();
		if (use_scene_colliders && ctx.opts.collider_mode != NONE)
		{
			orig_combined = build_scene_combined_tri(ctx.scene, mem);
			has_orig_combined = true;
		}
		bool has_authored_colliders = (ctx.opts.collider_mode == NONE) && scene_has_authored_colliders(ctx.scene);

		foreach (&part : baked.parts)
		{
			if (part.is_proto_leaf) continue;
			uint merged_node = 0;
			bool emitted = emit_baked_part_lods(
				ctx,
				part,
				false,
				ctx.opts.collider_mode,
				collider_tri: has_orig_combined ? &orig_combined : null,
				has_external_colliders: has_authored_colliders,
				out_lod0_node: &merged_node,
				record_part_node: false
			)!;
			if (emitted && ctx.opts.collider_mode == NONE)
			{
				emit_scene_world_colliders(ctx, merged_node);
			}
		}
		sz preserved_inst = 0;
		foreach (&binst : baked.instances)
		{
			if (binst.is_group_child) continue;
			if (emit_baked_instance_set_node(ctx, binst)!) preserved_inst++;
		}
		if (preserved_inst > 0) emit_merge_preserved_warning(ctx, preserved_inst);
		emit_root_rig_nodes(ctx);
		Mat4d ident = kmath::mat4d_identity();
		foreach (&grp : ctx.scene.groups)
		{
			if (grp.hidden) continue;
			emit_unbaked_merged_group_rig_nodes(ctx, grp.name, &grp.group, ident);
		}
		if (!has_non_empty_export(ctx)) return EXPORT_EMPTY_SCENE~;
		return;
	}

	foreach (&part : baked.parts)
	{
		if (part.is_group_child || part.is_proto_leaf) continue;
		ColliderMode eff = resolve_collider_mode(ctx.opts.collider_mode, part.collider);
		TriMesh orig_tri;
		bool has_orig = false;
		defer if (has_orig) orig_tri.free();
		if (use_scene_colliders && eff != NONE)
		{
			if (try sp = ctx.scene.find_part(part.part_name))
			{
				orig_tri = sp.mesh.triangulate(mem);
				has_orig = true;
			}
		}
		(void)emit_baked_part_lods(ctx, part, multi_part, eff, collider_tri: has_orig ? &orig_tri : null)!;
	}
	foreach (&grp : baked.groups)
	{
		(void)emit_baked_group(ctx, grp, -1, multi_part)!;
	}
	foreach (&binst : baked.instances)
	{
		if (binst.is_group_child) continue;
		(void)emit_baked_instance_set_node(ctx, binst)!;
	}
	emit_root_rig_nodes(ctx);
	if (!has_non_empty_export(ctx)) return EXPORT_EMPTY_SCENE~;
}

fn void append_vfx_json_string(DString* out, String s) @private
{
	out.append_char('"');
	foreach (ch : s)
	{
		switch (ch)
		{
			case '"':  out.append_string(`\"`);
			case '\\': out.append_string(`\\`);
			case '\b': out.append_string(`\b`);
			case '\f': out.append_string(`\f`);
			case '\n': out.append_string(`\n`);
			case '\r': out.append_string(`\r`);
			case '\t': out.append_string(`\t`);
			default:
				if (ch < (char)0x20)
				{
					out.appendf(`\u%04x`, (uint)ch);
				}
				else
				{
					out.append_char(ch);
				}
		}
	}
	out.append_char('"');
}

fn void append_vfx_json_float(DString* out, float value) @private
{
	if (!math::is_finite(value))
	{
		out.append_string("0.0");
		return;
	}
	@pool()
	{
		String text = string::tformat("%.9g", value);
		out.append_string(text);
		if (!text.contains_char('.') && !text.contains_char('e') && !text.contains_char('E'))
		{
			out.append_string(".0");
		}
	};
}

fn AnimKeyframe[] sorted_channel_keys(mesh::AnimChannel* ch) @private
{
	sz n = ch.keys.len();
	AnimKeyframe[] keys = alloc::new_array(tmem, AnimKeyframe, n);
	foreach (i, k : ch.keys) keys[i] = k;
	if (n <= 1) return keys;

	bool sorted = true;
	for (sz i = 1; i < n; i++)
	{
		if (keys[i].time < keys[i - 1].time)
		{
			sorted = false;
			break;
		}
	}
	if (sorted) return keys;

	for (sz i = 1; i < n; i++)
	{
		AnimKeyframe key = keys[i];
		sz j = i;
		while (j > 0 && keys[j - 1].time > key.time)
		{
			keys[j] = keys[j - 1];
			j--;
		}
		keys[j] = key;
	}
	return keys;
}

fn Quaternionf normalize_gltf_quat(float[4] q) @private @inline
{
	Vec4d nq = kmath::quat_norm({ (double)q[0], (double)q[1], (double)q[2], (double)q[3] });
	Quaternionf out;
	out.v = { (float)nq.x, (float)nq.y, (float)nq.z, (float)nq.w };
	return out;
}

fn void emit_uv_pointer_channels(
	GltfBuilder* builder,
	uint anim_idx,
	uint samp_idx,
	ExportedMatInfo* em,
	String prop
) @private => @pool()
{
	if (em.has_base_tex)
	{
		builder.add_pointer_channel(
			anim_idx,
			samp_idx,
			string::tformat("/materials/%d/pbrMetallicRoughness/baseColorTexture/extensions/KHR_texture_transform/%s", em.gltf_mat_idx, prop)
		);
	}
	if (em.has_emissive_tex)
	{
		builder.add_pointer_channel(
			anim_idx,
			samp_idx,
			string::tformat("/materials/%d/emissiveTexture/extensions/KHR_texture_transform/%s", em.gltf_mat_idx, prop)
		);
	}
	if (em.has_normal_tex)
	{
		builder.add_pointer_channel(
			anim_idx,
			samp_idx,
			string::tformat("/materials/%d/normalTexture/extensions/KHR_texture_transform/%s", em.gltf_mat_idx, prop)
		);
	}
	if (em.has_orm_tex)
	{
		builder.add_pointer_channel(
			anim_idx,
			samp_idx,
			string::tformat("/materials/%d/pbrMetallicRoughness/metallicRoughnessTexture/extensions/KHR_texture_transform/%s", em.gltf_mat_idx, prop)
		);
	}
	if (em.has_occ_tex)
	{
		builder.add_pointer_channel(
			anim_idx,
			samp_idx,
			string::tformat("/materials/%d/occlusionTexture/extensions/KHR_texture_transform/%s", em.gltf_mat_idx, prop)
		);
	}
}

fn uint ensure_clip_animation(GlbExportCtx* ctx, String clip_name, int* anim_idx_slot) @private
{
	if (*anim_idx_slot < 0)
	{
		*anim_idx_slot = (int)ctx.builder.add_animation(clip_name);
		ctx.stats.animations++;
	}
	return (uint)*anim_idx_slot;
}

fn bool contains_exported_mat(ExportedMatInfo*[] list, uint gltf_mat_idx) @private
{
	foreach (prev : list)
	{
		if (prev.gltf_mat_idx == gltf_mat_idx) return true;
	}
	return false;
}

fn bool any_mat_has_uv_texture(ExportedMatInfo*[] mats) @private
{
	foreach (em : mats)
	{
		if (em.has_base_tex || em.has_emissive_tex || em.has_normal_tex
			|| em.has_orm_tex || em.has_occ_tex)
		{
			return true;
		}
	}
	return false;
}

struct AlphaSamplerEntry @private
{
	Vec3f rgb;
	uint sampler;
}

fn uint? find_alpha_sampler(AlphaSamplerEntry[] entries, Vec3f rgb) @private
{
	foreach (&e : entries)
	{
		if (math::abs(e.rgb.x - rgb.x) < 1e-6f
			&& math::abs(e.rgb.y - rgb.y) < 1e-6f
			&& math::abs(e.rgb.z - rgb.z) < 1e-6f)
		{
			return e.sampler;
		}
	}
	return NOT_FOUND~;
}

fn void push_export_warning(GlbExportCtx* ctx, String msg) @private
{
	List {String}* out = ctx.opts.warnings_out;
	if (out == null || msg.len == 0) return;
	foreach (prev : *out)
	{
		if (prev == msg) return;
	}
	Allocator alloc = out.is_initialized() ? out.allocator : mem;
	if (out.allocator == null) out.init(alloc);
	out.push(msg.copy(alloc));
}

fn float srgb_to_linear_deriv(float c) @private @inline
{
	float x = math::clamp(c, 0.0f, 1.0f);
	if (x <= 0.04045f) return 1.0f / 12.92f;
	return (2.4f / 1.055f) * math::pow((x + 0.055f) / 1.055f, 1.4f);
}

fn bool emit_node_anim_channel(
	GlbExportCtx* ctx,
	String clip_name,
	int* anim_idx_slot,
	mesh::AnimChannel* ch,
	AnimKeyframe[] keys,
	float[] times,
	gltf::Interpolation interp
) @private
{
	uint? node_idx = ctx.tracker.lookup_node(ch.target_name);
	if (catch node_idx)
	{
		push_export_warning(
			ctx,
			string::tformat(
				"animation '%s' targets node '%s' which is not in the exported scene (check part name, hidden state, or --merge)",
				clip_name,
				ch.target_name
			)
		);
		return false;
	}

	uint anim_idx = ensure_clip_animation(ctx, clip_name, anim_idx_slot);
	uint in_acc = ctx.builder.add_times(times);
	uint out_acc;
	gltf::AnimationProperty prop;

	bool is_joint = false;
	Quaternionf b_self = quaternion::IDENTITY;
	Quaternionf b_parent_inv = quaternion::IDENTITY;
	Vec3 rest_delta = { 0.0f, 0.0f, 0.0f };
	if (try jref = ctx.joint_node_map[node_idx])
	{
		EmittedSkeleton* es = ctx.emitted_skeletons.get_ref(jref.skel_idx);
		is_joint = true;
		b_self = es.rest_rots[jref.joint_idx];
		int p = es.parents[jref.joint_idx];
		b_parent_inv = p >= 0 ? es.rest_rots[(usz)p].conjugate() : (Quaternionf)quaternion::IDENTITY;
		rest_delta = es.local_rest_deltas[jref.joint_idx];
	}

	if (ch.kind == NODE_ROTATION)
	{
		if (interp == gltf::Interpolation.CUBICSPLINE)
		{
			Quaternionf[] rots = alloc::new_array(tmem, Quaternionf, keys.len * 3);
			foreach (ki, k : keys)
			{
				Quaternionf q_in;
				q_in.v = k.in_tangent;
				Quaternionf q_val = normalize_gltf_quat(k.value);
				Quaternionf q_out;
				q_out.v = k.out_tangent;
				if (is_joint)
				{
					q_in = b_parent_inv.mul(q_in).mul(b_self);
					q_val = b_parent_inv.mul(q_val).mul(b_self).normalize();
					q_out = b_parent_inv.mul(q_out).mul(b_self);
				}
				rots[ki * 3 + 0] = q_in;
				rots[ki * 3 + 1] = q_val;
				rots[ki * 3 + 2] = q_out;
			}
			out_acc = ctx.builder.add_rotations(rots);
		}
		else
		{
			Quaternionf[] rots = alloc::new_array(tmem, Quaternionf, keys.len);
			foreach (ki, k : keys)
			{
				Quaternionf q_val = normalize_gltf_quat(k.value);
				rots[ki] = is_joint ? b_parent_inv.mul(q_val).mul(b_self).normalize() : q_val;
			}
			out_acc = ctx.builder.add_rotations(rots);
		}
		prop = gltf::AnimationProperty.ROTATION;
	}
	else
	{
		if (interp == gltf::Interpolation.CUBICSPLINE)
		{
			Vec3[] vecs = alloc::new_array(tmem, Vec3, keys.len * 3);
			foreach (ki, k : keys)
			{
				Vec3 v_in = { k.in_tangent[0], k.in_tangent[1], k.in_tangent[2] };
				Vec3 v_val = { k.value[0], k.value[1], k.value[2] };
				Vec3 v_out = { k.out_tangent[0], k.out_tangent[1], k.out_tangent[2] };
				if (is_joint && ch.kind == NODE_TRANSLATION)
				{
					v_in = b_parent_inv * v_in;
					v_val = b_parent_inv * (rest_delta + v_val);
					v_out = b_parent_inv * v_out;
				}
				vecs[ki * 3 + 0] = v_in;
				vecs[ki * 3 + 1] = v_val;
				vecs[ki * 3 + 2] = v_out;
			}
			out_acc = ctx.builder.add_vectors(vecs);
		}
		else
		{
			Vec3[] vecs = alloc::new_array(tmem, Vec3, keys.len);
			foreach (ki, k : keys)
			{
				Vec3 v_val = { k.value[0], k.value[1], k.value[2] };
				vecs[ki] = (is_joint && ch.kind == NODE_TRANSLATION)
					? b_parent_inv * (rest_delta + v_val)
					: v_val;
			}
			out_acc = ctx.builder.add_vectors(vecs);
		}
		prop = ch.kind == NODE_TRANSLATION
			? gltf::AnimationProperty.TRANSLATION
			: gltf::AnimationProperty.SCALE;
	}
	uint samp = ctx.builder.add_sampler(anim_idx, in_acc, out_acc, interp);
	ctx.builder.add_channel(anim_idx, samp, node_idx, prop);
	return true;
}

fn bool emit_mat_anim_channel(
	GlbExportCtx* ctx,
	String clip_name,
	int* anim_idx_slot,
	mesh::AnimChannel* ch,
	AnimKeyframe[] keys,
	float[] times,
	gltf::Interpolation interp
) @private
{
	List {ExportedMatInfo*} matched;
	matched.tinit();
	foreach (&em : ctx.tracker.exported_mats)
	{
		if (em.scene_mat_name != ch.target_name) continue;
		if (!contains_exported_mat(matched.array_view(), em.gltf_mat_idx))
		{
			matched.push(em);
		}
	}
	if (matched.len() == 0)
	{
		push_export_warning(
			ctx,
			string::tformat(
				"animation '%s' targets material '%s' which is not used by any exported geometry",
				clip_name,
				ch.target_name
			)
		);
		return false;
	}

	GltfBuilder* builder = ctx.builder;
	bool is_cubic = interp == gltf::Interpolation.CUBICSPLINE;
	switch (ch.kind)
	{
		case MAT_UV_OFFSET:
		case MAT_UV_SCALE:
		case MAT_UV_ROTATION:
			if (!any_mat_has_uv_texture(matched.array_view()))
			{
				String prop_label = ch.kind == MAT_UV_OFFSET
					? "uv_offset"
					: (ch.kind == MAT_UV_SCALE ? "uv_scale" : "uv_rot");
				push_export_warning(
					ctx,
					string::tformat(
						"animation '%s' (%s) targets material '%s' which has no exported texture (no KHR_texture_transform); bake the material with --bake or use load_mat(...)",
						clip_name,
						prop_label,
						ch.target_name
					)
				);
				return false;
			}

			uint anim_idx = ensure_clip_animation(ctx, clip_name, anim_idx_slot);
			uint in_acc = builder.add_times(times);
			uint out_acc;
			String prop;
			if (ch.kind == MAT_UV_ROTATION)
			{
				if (is_cubic)
				{
					float[] rots = alloc::new_array(tmem, float, keys.len * 3);
					foreach (ki, k : keys)
					{
						rots[ki * 3 + 0] = k.in_tangent[0];
						rots[ki * 3 + 1] = k.value[0];
						rots[ki * 3 + 2] = k.out_tangent[0];
					}
					out_acc = builder.add_scalars(rots);
				}
				else
				{
					float[] rots = alloc::new_array(tmem, float, keys.len);
					foreach (ki, k : keys) rots[ki] = k.value[0];
					out_acc = builder.add_scalars(rots);
				}
				prop = "rotation";
			}
			else
			{
				if (is_cubic)
				{
					Vec2[] vecs = alloc::new_array(tmem, Vec2, keys.len * 3);
					foreach (ki, k : keys)
					{
						vecs[ki * 3 + 0] = { k.in_tangent[0], k.in_tangent[1] };
						vecs[ki * 3 + 1] = { k.value[0], k.value[1] };
						vecs[ki * 3 + 2] = { k.out_tangent[0], k.out_tangent[1] };
					}
					out_acc = builder.add_vec2_keys(vecs);
				}
				else
				{
					Vec2[] vecs = alloc::new_array(tmem, Vec2, keys.len);
					foreach (ki, k : keys) vecs[ki] = { k.value[0], k.value[1] };
					out_acc = builder.add_vec2_keys(vecs);
				}
				prop = ch.kind == MAT_UV_OFFSET ? "offset" : "scale";
			}
			uint samp = builder.add_sampler(anim_idx, in_acc, out_acc, interp);
			foreach (em : matched)
			{
				emit_uv_pointer_channels(builder, anim_idx, samp, em, prop);
			}
			return true;

		case MAT_BASE_COLOR:
			uint anim_idx = ensure_clip_animation(ctx, clip_name, anim_idx_slot);
			uint in_acc = builder.add_times(times);
			uint out_acc;
			if (is_cubic)
			{
				Vec4[] cols = alloc::new_array(tmem, Vec4, keys.len * 3);
				foreach (ki, k : keys)
				{
					float dr = srgb_to_linear_deriv(k.value[0]);
					float dg = srgb_to_linear_deriv(k.value[1]);
					float db = srgb_to_linear_deriv(k.value[2]);
					cols[ki * 3 + 0] = { k.in_tangent[0] * dr, k.in_tangent[1] * dg, k.in_tangent[2] * db, k.in_tangent[3] };
					cols[ki * 3 + 1] = {
						kmath::srgb_to_linear(k.value[0]),
						kmath::srgb_to_linear(k.value[1]),
						kmath::srgb_to_linear(k.value[2]),
						math::clamp(k.value[3], 0.0f, 1.0f),
					};
					cols[ki * 3 + 2] = { k.out_tangent[0] * dr, k.out_tangent[1] * dg, k.out_tangent[2] * db, k.out_tangent[3] };
				}
				out_acc = builder.add_vec4_keys(cols);
			}
			else
			{
				Vec4[] cols = alloc::new_array(tmem, Vec4, keys.len);
				foreach (ki, k : keys)
				{
					cols[ki] = {
						kmath::srgb_to_linear(k.value[0]),
						kmath::srgb_to_linear(k.value[1]),
						kmath::srgb_to_linear(k.value[2]),
						math::clamp(k.value[3], 0.0f, 1.0f),
					};
				}
				out_acc = builder.add_vec4_keys(cols);
			}
			uint samp = builder.add_sampler(anim_idx, in_acc, out_acc, interp);
			foreach (em : matched)
			{
				builder.add_pointer_channel(
					anim_idx,
					samp,
					string::tformat("/materials/%d/pbrMetallicRoughness/baseColorFactor", em.gltf_mat_idx)
				);
			}
			return true;

		case MAT_ALPHA:
			uint anim_idx = ensure_clip_animation(ctx, clip_name, anim_idx_slot);
			uint in_acc = builder.add_times(times);
			List {AlphaSamplerEntry} seen;
			seen.tinit();
			foreach (em : matched)
			{
				uint samp;
				if (try existing = find_alpha_sampler(seen.array_view(), em.linear_base_rgb))
				{
					samp = existing;
				}
				else
				{
					uint out_acc;
					if (is_cubic)
					{
						Vec4[] cols = alloc::new_array(tmem, Vec4, keys.len * 3);
						foreach (ki, k : keys)
						{
							cols[ki * 3 + 0] = { 0.0f, 0.0f, 0.0f, k.in_tangent[0] };
							cols[ki * 3 + 1] = {
								em.linear_base_rgb.x,
								em.linear_base_rgb.y,
								em.linear_base_rgb.z,
								math::clamp(k.value[0], 0.0f, 1.0f),
							};
							cols[ki * 3 + 2] = { 0.0f, 0.0f, 0.0f, k.out_tangent[0] };
						}
						out_acc = builder.add_vec4_keys(cols);
					}
					else
					{
						Vec4[] cols = alloc::new_array(tmem, Vec4, keys.len);
						foreach (ki, k : keys)
						{
							cols[ki] = {
								em.linear_base_rgb.x,
								em.linear_base_rgb.y,
								em.linear_base_rgb.z,
								math::clamp(k.value[0], 0.0f, 1.0f),
							};
						}
						out_acc = builder.add_vec4_keys(cols);
					}
					samp = builder.add_sampler(anim_idx, in_acc, out_acc, interp);
					seen.push({ .rgb = em.linear_base_rgb, .sampler = samp });
				}
				builder.add_pointer_channel(
					anim_idx,
					samp,
					string::tformat("/materials/%d/pbrMetallicRoughness/baseColorFactor", em.gltf_mat_idx)
				);
			}
			return true;

		case MAT_EMISSIVE_STRENGTH:
			uint anim_idx = ensure_clip_animation(ctx, clip_name, anim_idx_slot);
			uint in_acc = builder.add_times(times);
			uint out_acc;
			if (is_cubic)
			{
				float[] vals = alloc::new_array(tmem, float, keys.len * 3);
				foreach (ki, k : keys)
				{
					vals[ki * 3 + 0] = k.in_tangent[0];
					vals[ki * 3 + 1] = math::max(k.value[0], 0.0f);
					vals[ki * 3 + 2] = k.out_tangent[0];
				}
				out_acc = builder.add_scalars(vals);
			}
			else
			{
				float[] vals = alloc::new_array(tmem, float, keys.len);
				foreach (ki, k : keys) vals[ki] = math::max(k.value[0], 0.0f);
				out_acc = builder.add_scalars(vals);
			}
			uint samp = builder.add_sampler(anim_idx, in_acc, out_acc, interp);
			foreach (em : matched)
			{
				builder.add_pointer_channel(
					anim_idx,
					samp,
					string::tformat("/materials/%d/extensions/KHR_materials_emissive_strength/emissiveStrength", em.gltf_mat_idx)
				);
			}
			return true;

		case MAT_EMISSIVE_COLOR:
			uint anim_idx = ensure_clip_animation(ctx, clip_name, anim_idx_slot);
			uint in_acc = builder.add_times(times);
			uint out_acc;
			if (is_cubic)
			{
				Vec3[] vecs = alloc::new_array(tmem, Vec3, keys.len * 3);
				foreach (ki, k : keys)
				{
					float dr = srgb_to_linear_deriv(k.value[0]);
					float dg = srgb_to_linear_deriv(k.value[1]);
					float db = srgb_to_linear_deriv(k.value[2]);
					vecs[ki * 3 + 0] = { k.in_tangent[0] * dr, k.in_tangent[1] * dg, k.in_tangent[2] * db };
					vecs[ki * 3 + 1] = {
						math::max(kmath::srgb_to_linear(k.value[0]), 0.0f),
						math::max(kmath::srgb_to_linear(k.value[1]), 0.0f),
						math::max(kmath::srgb_to_linear(k.value[2]), 0.0f),
					};
					vecs[ki * 3 + 2] = { k.out_tangent[0] * dr, k.out_tangent[1] * dg, k.out_tangent[2] * db };
				}
				out_acc = builder.add_vectors(vecs);
			}
			else
			{
				Vec3[] vecs = alloc::new_array(tmem, Vec3, keys.len);
				foreach (ki, k : keys)
				{
					vecs[ki] = {
						math::max(kmath::srgb_to_linear(k.value[0]), 0.0f),
						math::max(kmath::srgb_to_linear(k.value[1]), 0.0f),
						math::max(kmath::srgb_to_linear(k.value[2]), 0.0f),
					};
				}
				out_acc = builder.add_vectors(vecs);
			}
			uint samp = builder.add_sampler(anim_idx, in_acc, out_acc, interp);
			foreach (em : matched)
			{
				builder.add_pointer_channel(
					anim_idx,
					samp,
					string::tformat("/materials/%d/emissiveFactor", em.gltf_mat_idx)
				);
			}
			return true;

		case NODE_TRANSLATION:
		case NODE_ROTATION:
		case NODE_SCALE:
			return false;
	}
}

fn void emit_vfx_extras_json(GlbExportCtx* ctx, sz[] emitted_channels) @private => @pool()
{
	List {ExportedMatInfo*} flipbooks;
	flipbooks.tinit();
	foreach (&em : ctx.tracker.exported_mats)
	{
		if (em.flipbook_cols * em.flipbook_rows <= 1) continue;
		if (!contains_exported_mat(flipbooks.array_view(), em.gltf_mat_idx))
		{
			flipbooks.push(em);
		}
	}

	sz emitted_clip_count = 0;
	foreach (cnt : emitted_channels)
	{
		if (cnt > 0) emitted_clip_count++;
	}
	if (emitted_clip_count == 0 && flipbooks.len() == 0) return;

	DString vfx;
	vfx.tinit();
	vfx.append_string(`{"clips":[`);
	sz written_clips = 0;
	foreach (ci, &clip : ctx.scene.animations)
	{
		if (ci >= emitted_channels.len || emitted_channels[ci] == 0) continue;
		if (written_clips > 0) vfx.append_char(',');
		written_clips++;
		vfx.append_string(`{"name":`);
		append_vfx_json_string(&vfx, clip.name);
		vfx.append_string(`,"duration":`);
		append_vfx_json_float(&vfx, clip.effective_duration());
		vfx.append_string(`,"loop":`);
		vfx.append_string(clip.loop ? "true" : "false");
		vfx.appendf(`,"channels":%d}`, emitted_channels[ci]);
	}
	vfx.append_string(`],"flipbooks":[`);
	foreach (fi, fb : flipbooks)
	{
		if (fi > 0) vfx.append_char(',');
		String mat_name = fb.gltf_mat_name.len > 0 ? fb.gltf_mat_name : fb.scene_mat_name;
		vfx.append_string(`{"material":`);
		append_vfx_json_string(&vfx, mat_name);
		vfx.appendf(`,"cols":%d,"rows":%d,"loop":%s}`, fb.flipbook_cols, fb.flipbook_rows, fb.flipbook_loop ? "true" : "false");
	}
	vfx.append_string("]}");
	ctx.builder.set_extra_json("kiln_vfx", vfx.str_view());
}

fn void emit_animations_and_vfx_extras(GlbExportCtx* ctx) @private => @pool()
{
	sz[] emitted_channels = ctx.scene.animations.len() > 0
		? alloc::new_array(tmem, sz, ctx.scene.animations.len())
		: {};
	foreach (ci, &clip : ctx.scene.animations)
	{
		int anim_idx_slot = -1;
		foreach (&ch : clip.channels)
		{
			if (ch.keys.len() == 0) continue;
			@pool()
			{
				AnimKeyframe[] keys = sorted_channel_keys(ch);
				float[] times = alloc::new_array(tmem, float, keys.len);
				foreach (ki, k : keys) times[ki] = k.time;

				gltf::Interpolation interp;
				switch (ch.interp)
				{
					case LINEAR:      interp = gltf::Interpolation.LINEAR;
					case STEP:        interp = gltf::Interpolation.STEP;
					case CUBICSPLINE: interp = gltf::Interpolation.CUBICSPLINE;
				}

				bool emitted = false;
				switch (ch.kind)
				{
					case NODE_TRANSLATION:
					case NODE_SCALE:
					case NODE_ROTATION:
						emitted = emit_node_anim_channel(ctx, clip.name, &anim_idx_slot, ch, keys, times, interp);
					case MAT_UV_OFFSET:
					case MAT_UV_SCALE:
					case MAT_UV_ROTATION:
					case MAT_BASE_COLOR:
					case MAT_ALPHA:
					case MAT_EMISSIVE_STRENGTH:
					case MAT_EMISSIVE_COLOR:
						emitted = emit_mat_anim_channel(ctx, clip.name, &anim_idx_slot, ch, keys, times, interp);
				}
				if (emitted) emitted_channels[ci]++;
			};
		}
	}

	emit_vfx_extras_json(ctx, emitted_channels);
}

fn void? write_glb_file(String out_path, char[] data) @private
{
	$if env::WASM:
		return EXPORT_WRITE_FAILED~;
	$else
		@pool()
		{
			String dir = sandbox::path_dirname(out_path);
			if (dir.len > 0 && dir != "." && !file::is_dir(dir))
			{
				if (catch path::mkdir(dir, recursive: true)) return EXPORT_WRITE_FAILED~;
			}
		};

		File? handle = file::open(out_path, "wb");
		if (catch handle) return EXPORT_WRITE_FAILED~;

		if (catch io::write_all(&handle, data))
		{
			(void)handle.close();
			return EXPORT_WRITE_FAILED~;
		}

		if (catch handle.close()) return EXPORT_WRITE_FAILED~;
	$endif
}

<*
 Export visible scene geometry (or one named part) to an in-memory binary glTF 2.0 `.glb` buffer.

 @param [&in] scene : "Scene to export"
 @param opts : "Part filter, merge flag, optional baked PBR scene, texture format, and collider mode"
 @param [out] stats_out : "Optional output statistics populated on success"
 @param [&inout] allocator : "Owner allocator for returned `.glb` bytes"
 @require scene.materials.len() > 0 : "Scene must be initialized"

 @return "Owned `.glb` byte slice allocated from `allocator`"
 @return? EXPORT_EMPTY_SCENE, EXPORT_PART_NOT_FOUND, EXPORT_INVALID_ARGS
*>
fn char[]? export_glb_bytes(
	mesh::Scene* scene,
	GlbExportOptions opts = {},
	GlbExportStats* stats_out = null,
	Allocator allocator = mem)
{
	if (opts.lods > tex::MAX_LOD_LEVELS) return EXPORT_INVALID_ARGS~;
	if (!math::is_finite(opts.lod_ratio)
		|| opts.lod_ratio < 0.0
		|| (opts.lod_ratio > 0.0 && (opts.lod_ratio < tex::MIN_LOD_RATIO || opts.lod_ratio > tex::MAX_LOD_RATIO)))
	{
		return EXPORT_INVALID_ARGS~;
	}

	GltfBuilder builder = gltf::builder(mem);
	defer builder.free();
	builder.generator = "kiln";

	GlbExportCtx ctx;
	ctx.init(mem, &builder, scene, opts);
	defer ctx.free();
	pre_scan_animations(&ctx);

	if (opts.baked != null)
	{
		emit_baked_scene(&ctx)!;
	}
	else if (opts.part_name.len > 0)
	{
		if (try idx = scene.part_map[opts.part_name])
		{
			if (!emit_scene_part(&ctx, idx, scene.parts.get_ref(idx)))
			{
				return EXPORT_EMPTY_SCENE~;
			}
		}
		else if (try gidx = scene.group_map[opts.part_name])
		{
			mesh::SceneNamedGroup* grp = scene.groups.get_ref(gidx);
			if (!emit_unbaked_group(&ctx, grp.name, &grp.group, -1)!)
			{
				return EXPORT_EMPTY_SCENE~;
			}
		}
		else if (try iidx = scene.instance_map[opts.part_name])
		{
			mesh::SceneNamedInstanceSet* ni = scene.instances.get_ref(iidx);
			if (!emit_unbaked_instance_set(&ctx, ni.name, ni.name, &ni.inst)!)
			{
				return EXPORT_EMPTY_SCENE~;
			}
		}
		else
		{
			return EXPORT_PART_NOT_FOUND~;
		}
	}
	else if (opts.merge_all)
	{
		if (!emit_merged_scene(&ctx)!) return EXPORT_EMPTY_SCENE~;
	}
	else
	{
		foreach (part_idx, &part : scene.parts)
		{
			if (part.hidden) continue;
			emit_scene_part(&ctx, part_idx, part);
		}
		foreach (&grp : scene.groups)
		{
			if (grp.hidden) continue;
			(void)emit_unbaked_group(&ctx, grp.name, &grp.group, -1)!;
		}
		foreach (&ni : scene.instances)
		{
			if (ni.hidden) continue;
			(void)emit_unbaked_instance_set(&ctx, ni.name, ni.name, &ni.inst)!;
		}
		emit_root_rig_nodes(&ctx);
		if (!has_non_empty_export(&ctx)) return EXPORT_EMPTY_SCENE~;
	}

	emit_animations_and_vfx_extras(&ctx);

	char[]? glb_bytes = builder.to_glb(allocator);
	if (catch glb_bytes) return EXPORT_EMPTY_SCENE~;

	ctx.stats.bytes = glb_bytes.len;
	if (stats_out != null) *stats_out = ctx.stats;
	return glb_bytes;
}

<*
 Export visible scene geometry (or one named part) to a binary glTF 2.0 `.glb` file.

 When `opts.baked` is non-null, exports baked triangulated meshes with `TEXCOORD_0` and
 MikkTSpace `TANGENT` attributes plus embedded PNG or KTX2 (`KHR_texture_basisu`) PBR textures
 (albedo, packed ORM, OpenGL tangent-space normal, and optional emissive, sheen, clearcoat,
 clearcoat-normal, anisotropy, specular, and shared transmission/thickness maps) and Khronos
 PBR material extensions.

 @param [&in] scene : "Scene to export"
 @param path : "Destination `.glb` file path"
 @param opts : "Part filter, merge flag, optional baked PBR scene, texture format, and collider mode"
 @require path.len > 0 : "Export path cannot be empty"
 @require scene.materials.len() > 0 : "Scene must be initialized"

 @return "Exported node, mesh, primitive, material, vertex, triangle, collider, and byte counts"
 @return? EXPORT_EMPTY_SCENE, EXPORT_PART_NOT_FOUND, EXPORT_WRITE_FAILED, EXPORT_INVALID_ARGS
*>
fn GlbExportStats? export_glb(mesh::Scene* scene, String path, GlbExportOptions opts = {})
{
	GlbExportStats stats;
	char[] glb_bytes = export_glb_bytes(scene, opts, &stats, mem)!;
	defer alloc::free(mem, glb_bytes);

	write_glb_file(path, glb_bytes)!;
	return stats;
}
