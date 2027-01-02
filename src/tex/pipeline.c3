<*
 End-to-end Phase 3 scene bake orchestrator and geometry-map cache.

 Ensures every target part has valid `[0, 1]^2` UVs and MikkTSpace tangents, bakes or
 reuses cached UV-space 3D geometry maps (with cross-part contact AO invalidation),
 and synthesizes per-material 8-bit PBR texture sets for `.glb` export and preview.
*>
module kiln::tex;

import std::collections::list;
import std::collections::map;
import std::io;
import std::io::path;
import std::math;
import collision;
import kiln::kmath;
import kiln::mesh;

<* Returned when scene baking finds no visible geometry, a missing part, a missing material, or an unbaked material slot. *>
excuse BAKE_EMPTY_SCENE, BAKE_PART_NOT_FOUND, BAKE_TEXTURE_NOT_FOUND, BAKE_MATERIAL_NOT_FOUND;

<*
 Hash `MatId` by its underlying `uint` so `HashMap {MatId, TexProgram}` works directly.

 @param self : "Material slot id"
 @return "32-bit hash value"
*>
fn uint mesh::MatId.hash(self) @inline => ((uint)self).hash();

<* Maximum number of LOD levels supported per part (`LOD0..LOD7`). *>
const uint MAX_LOD_LEVELS = 8;

<* Default per-step triangle retention ratio between consecutive LOD levels. *>
const double DEFAULT_LOD_RATIO = 0.5;

<* Minimum valid per-step LOD triangle retention ratio. *>
const double MIN_LOD_RATIO = 0.05;

<* Maximum valid per-step LOD triangle retention ratio. *>
const double MAX_LOD_RATIO = 0.95;

const double DEFAULT_UNWRAP_ANGLE_DEG @local = 48.0;
const double LOD_SHARP_ANGLE_DEG @local = 35.0;
// Auto gutter targets ~4 texels (one 4x4 KTX2 block) so seams stay bleed-free without
// starving small charts or wasting atlas area at 1024-4096px.
const double AUTO_GUTTER_TEXELS @local = 4.0;
const double AUTO_MARGIN_MIN @local = 0.003;
const double AUTO_MARGIN_MAX @local = 0.010;

<* Cache of baked UV-space geometry maps keyed by mesh, occluder scene, and bake-options hash. *>
struct BakeCache
{
	Allocator allocator;                 // owner of `geom_maps`, `transfer_maps`, and cached values
	HashMap {ulong, BakedMaps} geom_maps;
	HashMap {ulong, TransferredMaps} transfer_maps;
	sz hits;                             // cache hits served by `bake_scene`
	sz misses;                           // cache misses baked and inserted
}

const int MAX_PROTO_NESTING @local = 16;

<* Reference to a baked texture set owned by an earlier rigid-equivalent `BakedPart`. *>
struct BakedPartTexRef
{
	mesh::MatId mat_id;
	sz owner_part_idx;
	sz owner_tex_idx;
}

<* Triangulated part geometry with UVs, MikkTSpace tangents, and synthesized PBR textures per material. *>
struct BakedPart
{
	sz part_index;                       // index of this part inside `BakedScene.parts`
	String part_name;                    // owned by `BakedScene.allocator`
	String shared_label_prefix;          // owned by `BakedScene.allocator`; non-empty when aliased by rigid copies
	String node_path;                    // hierarchical node path (e.g. `"group/part"`), owned by `BakedScene.allocator`
	Vec3d pivot;                         // local export origin matching `part.mesh.pivot` (or `{0,0,0}` if merged)
	mesh::ColliderMode collider;         // authored physics collider copied from `part.mesh.collider`
	bool collider_is_trigger;            // authored trigger/sensor flag copied from `part.mesh.collider_is_trigger`
	bool collider_only;                  // emit collider/trigger only during glTF export (`mesh: -1`)
	bool has_collider_proxy;             // true when `collider_proxy_tri` carries an explicit proxy collider
	mesh::TriMesh collider_proxy_tri;    // triangulated proxy collider in part-local frame (`-pivot`)
	mesh::NodeExtras extras;             // optional glTF node `extras` copied from `part.mesh.extras`
	bool has_world_xform;                // true when `world_xform` carries a non-identity ancestor group transform
	Mat4d world_xform;                   // accumulated ancestor group transform when `has_world_xform` is true
	bool is_group_child;                 // true when referenced by a `BakedGroup` rather than emitted as a root node
	bool is_proto_leaf;                  // true when owned by a `BakedPrototype` rather than emitted as a root/group node
	mesh::TriMesh tri;                   // triangulated local-space LOD0 mesh with `uvs` and MikkTSpace `tangents`
	List {mesh::TriMesh} lods;           // decimated LOD1..LOD{N-1} meshes sharing `mat_ids`/`textures` (empty when `lods <= 1`)
	List {mesh::MatId} mat_ids;          // distinct material IDs synthesized for this part (1:1 with `textures`)
	List {BakedPbrTextures} textures;    // synthesized PBR texture sets matching `mat_ids`
	List {BakedPartTexRef} shared_tex_refs; // aliased texture references owned by rigid-equivalent parts
	bool single_atlas;                   // true when multiple source materials were merged into one atlas
}

<* One named child entry inside a `BakedGroup`. *>
struct BakedGroupChild
{
	String name;                // owned by `BakedScene.allocator`
	mesh::GroupChildKind kind;  // MESH, GROUP, INSTANCES, LIGHT, CAMERA, or SOCKET
	sz part_idx;                // index into `BakedScene.parts` when `kind == MESH` (`-1` if empty/culled)
	BakedGroup* group;          // owned nested sub-group when `kind == GROUP`
	sz inst_idx;                // index into `BakedScene.instances` when `kind == INSTANCES` (`-1` if empty)
	mesh::SceneLight* light;    // owned light copy when `kind == LIGHT`
	mesh::SceneCamera* camera;  // owned camera copy when `kind == CAMERA`
	mesh::SceneSocket* socket;  // owned socket copy when `kind == SOCKET`
}

<* Hierarchical glTF group node preserved through baking and direct-material assembly. *>
struct BakedGroup
{
	String name;                     // owned by `BakedScene.allocator`
	String node_path;                // hierarchical node path (e.g. `"group/sub"`), owned by `BakedScene.allocator`
	Vec3d translation;               // local glTF translation in meters
	Vec4d rotation;                  // local glTF unit quaternion `{ x, y, z, w }`
	Vec3d scale;                     // local glTF scale
	mesh::NodeExtras extras;         // optional glTF node `extras` metadata
	mesh::ColliderMode collider;     // group-level collider mode when proxy is set
	bool collider_is_trigger;        // exports as `isTrigger` when `collider != NONE`
	bool has_collider_proxy;         // true when `collider_proxy_tri` holds an owned group-level proxy mesh
	mesh::TriMesh collider_proxy_tri; // triangulated group-level collider proxy in group-local meters
	List {BakedGroupChild} children; // ordered children
}

<* One baked leaf mesh belonging to a `BakedPrototype` (1 entry for `MESH`, K entries for `GROUP`). *>
struct BakedProtoLeaf
{
	String name;  // owned by `BakedScene.allocator` ("" for MESH proto, leaf path/name for GROUP proto)
	sz part_idx;  // index into `BakedScene.parts` (`-1` if empty)
}

<* Deduplicated baked prototype shared by one or more `BakedInstanceSet`s. *>
struct BakedPrototype
{
	mesh::ProtoId proto_id;
	mesh::ProtoKind kind;
	String name;                  // owned by `BakedScene.allocator`
	String external_uri;          // owned external glTF URI when `kind == EXTERNAL`
	List {BakedProtoLeaf} leaves; // leaves baked in prototype local space
}

<* Baked instanced placement set referencing a `BakedPrototype` by index. *>
struct BakedInstanceSet
{
	String name;                               // owned by `BakedScene.allocator`
	String node_path;                          // hierarchical path (e.g. "town/walls"), owned by `BakedScene.allocator`
	sz proto_idx;                              // index into `BakedScene.prototypes` (`-1` if empty)
	Vec3d translation;
	Vec4d rotation;
	Vec3d scale;
	mesh::NodeExtras extras;
	List {mesh::InstanceTransform} transforms;
	bool is_group_child;                       // true when referenced by a `BakedGroup` rather than root
}

<* Collection of baked parts, hierarchical groups, prototypes, instances, and PBR texture sets ready for `.glb` export and GGX preview. *>
struct BakedScene
{
	Allocator allocator;                    // owner of all part names, meshes, groups, prototypes, instances, textures, and maps
	List {BakedPart} parts;                 // insertion-ordered baked parts (root parts + group leaf meshes + prototype leaves)
	HashMap {String, sz} part_map;          // root part name -> index in `parts`
	List {BakedGroup} groups;               // insertion-ordered top-level baked groups
	HashMap {String, sz} group_map;         // top-level group name -> index in `groups`
	List {BakedPrototype} prototypes;       // deduplicated baked prototypes referenced by `instances`
	List {BakedInstanceSet} instances;      // insertion-ordered instanced placement sets (root + group children)
	HashMap {String, sz} instance_map;      // root instance set name -> index in `instances`
	bool merged;                            // true when all visible non-instanced parts were merged into one baked mesh
	bool culled;                            // true when hidden contact faces were culled before baking
	bool single_atlas;                      // true when `--atlas` compacted multi-material parts into one material
	bool has_shared_atlas;                  // true when multiple parts share `shared_atlas` across the scene
	mesh::MatId shared_atlas_mat;           // canonical material slot backing `shared_atlas`
	BakedPbrTextures shared_atlas;          // scene-wide shared atlas texture set when `has_shared_atlas` is true
	HashMap {mesh::MatId, BakedPbrTextures} shared_materials; // deduplicated direct `load_mat`, tileable/flipbook, and standalone textures
}

<* Configuration for `bake_scene`. *>
struct SceneBakeOptions
{
	BakeOptions bake;                    // geometry map bake settings (res, AO, sharp edges, dilation)
	SynthOptions synth;                  // PBR synthesis settings (bump strength, gutter, threads)
	double unwrap_angle_deg;             // auto-unwrap chart angle threshold (`<= 0` -> `48.0`)
	double unwrap_margin;                // auto-unwrap UV gutter margin (`<= 0` -> ~4 texels for bake res)
	String part_name;                    // empty = bake all visible parts; non-empty = isolate that part
	bool merge_all;                      // when true and `part_name` empty, merge visible parts into `"merged"`
	bool skip_flat_materials;            // when true, skip synthesizing maps for non-procedural flat materials
	String[] bake_materials;             // empty = default behavior; non-empty = only bake listed material names
	TexProgram* override_shader;         // optional global shader overriding per-material lookup
	bool cull_hidden;                    // when true, cull 100%-covered contact faces before UV unwrap and bake
	bool single_atlas;                   // when true, bake all materials of a part into one shared UV atlas and material
	uint lods;                           // 0 or 1 = LOD0 only; 2..8 = LOD0 plus `lods - 1` decimated LOD levels
	double lod_ratio;                    // per-step triangle retention ratio in `[0.05, 0.95]` (`<= 0` -> `0.5`)
}

<*
 Initialize an empty `BakeCache` backed by `allocator`.

 @param [&out] self : "Cache to initialize"
 @param [&inout] allocator : "Owner allocator for cached geometry maps"
*>
fn void BakeCache.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.geom_maps.init(allocator);
	self.transfer_maps.init(allocator);
}

<*
 Free all cached `BakedMaps` entries while keeping the cache usable.

 @param [&inout] self : "Cache to clear"
*>
fn void BakeCache.clear(&self)
{
	if (self.allocator == null) return;
	self.geom_maps.@each_entry(; entry)
	{
		entry.value.free();
	};
	self.geom_maps.clear();
	self.transfer_maps.@each_entry(; entry)
	{
		entry.value.free();
	};
	self.transfer_maps.clear();
	self.hits = 0;
	self.misses = 0;
}

<*
 Release every cached `BakedMaps` entry and the backing hash map.

 @param [&inout] self : "Cache to free"
*>
fn void BakeCache.free(&self)
{
	if (self.allocator == null) return;
	self.geom_maps.@each_entry(; entry)
	{
		entry.value.free();
	};
	self.geom_maps.free();
	self.transfer_maps.@each_entry(; entry)
	{
		entry.value.free();
	};
	self.transfer_maps.free();
	*self = {};
}

<*
 Look up the synthesized PBR texture set for `mat_id` on `self`.

 @param [&inout] self : "Baked part to search"
 @param mat_id : "Material slot id"

 @return "Borrowed pointer to the texture set; invalid after `BakedScene.free()`"
 @return? BAKE_TEXTURE_NOT_FOUND
*>
fn BakedPbrTextures*? BakedPart.find_texture(&self, mesh::MatId mat_id)
{
	foreach (i, mid : self.mat_ids)
	{
		if (mid == mat_id) return self.textures.get_ref(i);
	}
	return BAKE_TEXTURE_NOT_FOUND~;
}

<*
 Look up an aliased baked texture reference for `mat_id` on `self`.

 @param [&inout] self : "Baked part to search"
 @param mat_id : "Material slot id"

 @return "Borrowed pointer to the alias entry; invalid after `BakedScene.free()`"
 @return? BAKE_TEXTURE_NOT_FOUND
*>
fn BakedPartTexRef*? BakedPart.find_shared_tex_ref(&self, mesh::MatId mat_id)
{
	foreach (&r : self.shared_tex_refs)
	{
		if (r.mat_id == mat_id) return r;
	}
	return BAKE_TEXTURE_NOT_FOUND~;
}

fn bool mesh_has_collider_proxy(mesh::PolyMesh* m) @local @inline
{
	return m != null && m.collider_proxy != null && !m.collider_proxy.is_empty();
}

fn void init_baked_part_collider(BakedPart* bp, mesh::PolyMesh* src_mesh, Allocator allocator) @local
{
	bp.collider = src_mesh.collider;
	bp.collider_is_trigger = src_mesh.collider_is_trigger;
	bp.collider_only = src_mesh.collider_only;
	if (mesh_has_collider_proxy(src_mesh))
	{
		mesh::TriMesh proxy_tri = src_mesh.collider_proxy.triangulate(allocator);
		Vec3f shift = kmath::vec3d_to_f(src_mesh.collider_proxy.pivot - src_mesh.pivot);
		if (shift.x != 0.0f || shift.y != 0.0f || shift.z != 0.0f)
		{
			foreach (&p : proxy_tri.positions) *p += shift;
		}
		bp.collider_proxy_tri = proxy_tri;
		bp.has_collider_proxy = true;
	}
}

fn void free_baked_part(BakedPart* self, Allocator allocator) @local
{
	if (self.part_name.len > 0) alloc::free(allocator, self.part_name);
	if (self.shared_label_prefix.len > 0) alloc::free(allocator, self.shared_label_prefix);
	if (self.node_path.len > 0) alloc::free(allocator, self.node_path);
	self.extras.free();
	self.tri.free();
	if (self.has_collider_proxy) self.collider_proxy_tri.free();
	foreach (&lod : self.lods) lod.free();
	self.lods.free();
	self.mat_ids.free();
	foreach (&tex : self.textures) tex.free();
	self.textures.free();
	self.shared_tex_refs.free();
	*self = {};
}

fn void init_baked_group_collider(BakedGroup* bg, mesh::SceneGroup* grp, Allocator allocator) @local
{
	if (!grp.has_authored_collider()) return;
	bg.collider = grp.collider;
	bg.collider_is_trigger = grp.collider_is_trigger;
	mesh::TriMesh proxy_tri = grp.collider_proxy.triangulate(allocator);
	Vec3f shift = kmath::vec3d_to_f(grp.collider_proxy.pivot);
	if (shift.x != 0.0f || shift.y != 0.0f || shift.z != 0.0f)
	{
		foreach (&p : proxy_tri.positions) *p += shift;
	}
	bg.collider_proxy_tri = proxy_tri;
	bg.has_collider_proxy = true;
}

fn void free_baked_group(BakedGroup* self, Allocator allocator) @local
{
	if (self.name.len > 0) alloc::free(allocator, self.name);
	if (self.node_path.len > 0) alloc::free(allocator, self.node_path);
	self.extras.free();
	if (self.has_collider_proxy) self.collider_proxy_tri.free();
	foreach (&c : self.children)
	{
		if (c.name.len > 0) alloc::free(allocator, c.name);
		if (c.kind == GROUP && c.group != null)
		{
			free_baked_group(c.group, allocator);
			alloc::free(allocator, c.group);
		}
		if (c.kind == LIGHT && c.light != null)
		{
			c.light.free();
			alloc::free(allocator, c.light);
		}
		if (c.kind == CAMERA && c.camera != null)
		{
			c.camera.free();
			alloc::free(allocator, c.camera);
		}
		if (c.kind == SOCKET && c.socket != null)
		{
			c.socket.free();
			alloc::free(allocator, c.socket);
		}
	}
	self.children.free();
	*self = {};
}

fn void free_baked_prototype(BakedPrototype* self, Allocator allocator) @local
{
	if (self.name.len > 0) alloc::free(allocator, self.name);
	if (self.external_uri.len > 0) alloc::free(allocator, self.external_uri);
	foreach (&leaf : self.leaves)
	{
		if (leaf.name.len > 0) alloc::free(allocator, leaf.name);
	}
	self.leaves.free();
	*self = {};
}

fn void free_baked_instance_set(BakedInstanceSet* self, Allocator allocator) @local
{
	if (self.name.len > 0) alloc::free(allocator, self.name);
	if (self.node_path.len > 0) alloc::free(allocator, self.node_path);
	self.extras.free();
	self.transforms.free();
	*self = {};
}

<*
 Initialize an empty `BakedScene` owned by `allocator`.

 @param [&out] self : "Baked scene to initialize"
 @param [&inout] allocator : "Owner allocator for parts, groups, prototypes, instances, meshes, and textures"
*>
fn void BakedScene.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.parts.init(allocator);
	self.part_map.init(allocator);
	self.groups.init(allocator);
	self.group_map.init(allocator);
	self.prototypes.init(allocator);
	self.instances.init(allocator);
	self.instance_map.init(allocator);
	self.shared_materials.init(allocator);
}

<*
 Release every baked part, group, prototype, instance set, mesh, texture set, and lookup map owned by `self`.

 @param [&inout] self : "Baked scene to free"
*>
fn void BakedScene.free(&self)
{
	if (self.allocator == null) return;
	foreach (&part : self.parts) free_baked_part(part, self.allocator);
	self.parts.free();
	self.part_map.free();
	foreach (&grp : self.groups) free_baked_group(grp, self.allocator);
	self.groups.free();
	self.group_map.free();
	foreach (&proto : self.prototypes) free_baked_prototype(proto, self.allocator);
	self.prototypes.free();
	foreach (&inst : self.instances) free_baked_instance_set(inst, self.allocator);
	self.instances.free();
	self.instance_map.free();
	if (self.has_shared_atlas) self.shared_atlas.free();
	self.shared_materials.@each_entry(; entry)
	{
		entry.value.free();
	};
	self.shared_materials.free();
	*self = {};
}

<*
 Look up a shared direct-texture set by material slot id.

 @param [&inout] self : "Baked scene to search"
 @param mat_id : "Material slot id"

 @return "Borrowed pointer to the shared texture set; invalid after `BakedScene.free()`"
 @return? BAKE_TEXTURE_NOT_FOUND
*>
fn BakedPbrTextures*? BakedScene.find_shared_texture(&self, mesh::MatId mat_id)
{
	if (try found = self.shared_materials.get_ref(mat_id)) return found;
	return BAKE_TEXTURE_NOT_FOUND~;
}

<*
 Resolve the effective texture set for `(part, mat_id)`, checking shared scene atlas,
 per-part baked textures, and deduplicated shared direct materials in priority order.

 @param [&inout] self : "Baked scene"
 @param [inout] part : "Optional baked part owning per-part textures"
 @param mat_id : "Material slot id"

 @return "Borrowed pointer to the texture set, or null when the material stays flat"
*>
fn BakedPbrTextures* BakedScene.find_texture_for(&self, BakedPart* part, mesh::MatId mat_id)
{
	if (self.has_shared_atlas) return &self.shared_atlas;
	if (part != null)
	{
		if (try pt = part.find_texture(mat_id)) return pt;
		if (try pref = part.find_shared_tex_ref(mat_id))
		{
			if (pref.owner_part_idx < self.parts.len())
			{
				BakedPart* owner = self.parts.get_ref(pref.owner_part_idx);
				if (pref.owner_tex_idx < owner.textures.len())
				{
					return owner.textures.get_ref(pref.owner_tex_idx);
				}
			}
		}
	}
	if (try st = self.shared_materials.get_ref(mat_id)) return st;
	return null;
}

<*
 Look up a baked part by name.

 @param [&inout] self : "Baked scene to search"
 @param name : "Part name"

 @return "Borrowed pointer to the baked part; invalid after `BakedScene.free()`"
 @return? BAKE_PART_NOT_FOUND
*>
fn BakedPart*? BakedScene.find_part(&self, String name)
{
	sz idx = self.part_map[name] ?? BAKE_PART_NOT_FOUND~!;
	return self.parts.get_ref(idx);
}

<*
 Look up a baked top-level group by name.

 @param [&inout] self : "Baked scene to search"
 @param name : "Group name"

 @return "Borrowed pointer to the baked group; invalid after `BakedScene.free()`"
 @return? BAKE_PART_NOT_FOUND
*>
fn BakedGroup*? BakedScene.find_group(&self, String name)
{
	sz idx = self.group_map[name] ?? BAKE_PART_NOT_FOUND~!;
	return self.groups.get_ref(idx);
}

<*
 Look up a baked prototype by source `ProtoId`.

 @param [&inout] self : "Baked scene to search"
 @param id : "Source prototype id"

 @return "Borrowed pointer to the baked prototype; invalid after `BakedScene.free()`"
 @return? BAKE_PART_NOT_FOUND
*>
fn BakedPrototype*? BakedScene.find_prototype_by_id(&self, mesh::ProtoId id)
{
	foreach (&pr : self.prototypes)
	{
		if (pr.proto_id == id) return pr;
	}
	return BAKE_PART_NOT_FOUND~;
}

<*
 Look up a baked top-level instanced placement set by name.

 @param [&inout] self : "Baked scene to search"
 @param name : "Instance set name"

 @return "Borrowed pointer to the baked instance set; invalid after `BakedScene.free()`"
 @return? BAKE_PART_NOT_FOUND
*>
fn BakedInstanceSet*? BakedScene.find_instance_set(&self, String name)
{
	sz idx = self.instance_map[name] ?? BAKE_PART_NOT_FOUND~!;
	return self.instances.get_ref(idx);
}

fn void hash_occluder_mesh(mesh::PolyMesh* m, Mat4d xform, bool has_xform, ulong* h) @local
{
	if (m.collider_only || m.verts.len() == 0 || m.faces.len() == 0) return;
	hash_u64(h, (ulong)m.verts.len());
	foreach (v : m.verts)
	{
		Vec3d p = has_xform ? xform.mul_point(v) : v;
		hash_f64(h, p.x);
		hash_f64(h, p.y);
		hash_f64(h, p.z);
	}
	hash_u64(h, (ulong)m.faces.len());
	foreach (f : m.faces)
	{
		hash_u64(h, (ulong)f.start);
		hash_u64(h, (ulong)f.count);
	}
	hash_u64(h, (ulong)m.face_verts.len());
	foreach (vi : m.face_verts) hash_u64(h, (ulong)vi);
}

fn bool is_root_part_animated(mesh::Scene* scene, mesh::ScenePart* part) @local @inline
{
	return part.mesh.has_animations() || scene.has_node_animation_at(part.name, part.name);
}

fn void hash_occluder_group(
	mesh::Scene* scene,
	String path_prefix,
	String leaf_name,
	mesh::SceneGroup* grp,
	Mat4d parent_xform,
	bool include_animated,
	ulong* h) @local => @pool()
{
	if (!include_animated && (grp.has_animations() || scene.has_node_animation_at(path_prefix, leaf_name))) return;
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	bool has_xform = !cur.is_identity();
	foreach (&c : grp.children)
	{
		String child_path = string::tformat("%s/%s", path_prefix, c.name);
		switch (c.kind)
		{
			case MESH:
				if (!include_animated && (c.mesh.has_animations() || scene.has_node_animation_at(child_path, c.name)))
				{
					continue;
				}
				hash_occluder_mesh(&c.mesh, cur, has_xform, h);
			case GROUP:
				if (c.group != null)
				{
					hash_occluder_group(scene, child_path, c.name, c.group, cur, include_animated, h);
				}
			case INSTANCES:
				// Instanced children are excluded from scene occluders: prototypes bake self-AO only.
				break;
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

// Hash visible static scene occluders so moving a neighboring static part or group invalidates
// cross-part AO cache entries while animated parts do not perturb static AO caches.
fn ulong compute_occluder_scene_hash(mesh::Scene* scene, bool include_animated = false) @local
{
	ulong h = 0xcbf29ce484222325;
	Mat4d ident = kmath::mat4d_identity();
	foreach (&part : scene.parts)
	{
		if (part.hidden) continue;
		if (!include_animated && is_root_part_animated(scene, part)) continue;
		hash_occluder_mesh(&part.mesh, ident, false, &h);
	}
	foreach (&grp : scene.groups)
	{
		if (grp.hidden) continue;
		hash_occluder_group(scene, grp.name, grp.name, &grp.group, ident, include_animated, &h);
	}
	return kmath::splitmix64(h);
}

fn bool mesh_has_valid_uvs(mesh::PolyMesh* m) @local @inline
{
	return m.uvs.len() > 0 && m.uvs.len() == m.face_verts.len();
}

fn bool mesh_uvs_in_unit_square(mesh::PolyMesh* m) @local
{
	if (!mesh_has_valid_uvs(m)) return false;
	const float EPS = 1e-4f;
	foreach (uv : m.uvs)
	{
		if (!math::is_finite(uv.x) || !math::is_finite(uv.y)) return false;
		if (uv.x < -EPS || uv.x > 1.0f + EPS || uv.y < -EPS || uv.y > 1.0f + EPS) return false;
	}
	return true;
}

enum BoxUvMode : char @local
{
	ALL,
	TILEABLE_ONLY,
	WORLD_UV_ONLY,
}

fn Vec2f sanitize_world_uv(Vec2f wuv) @local @inline
{
	return (math::is_finite(wuv.x) && math::is_finite(wuv.y) && wuv.x > 0.0f && wuv.y > 0.0f)
		? wuv : (Vec2f){ 1.0f, 1.0f };
}

<*
 Compute metric triplanar box UVs (`1 UV = 1m * scale`) from world/local position and face normal,
 matching `PolyMesh.fill_box_uvs_range` axis orientation and allowing anisotropic `(u, v)` repeats.

 @param p : "Vertex position in projection space"
 @param n : "Face normal in projection space"
 @param scale : "UV repeats per meter (`{ 1, 1 }` for 1 UV = 1m)"

 @return "Projected 2D UV coordinate"
*>
fn Vec2f box_uv_from_pos_norm(Vec3d p, Vec3d n, Vec2f scale = { 1.0f, 1.0f }) @inline
{
	double ax = math::abs(n.x);
	double ay = math::abs(n.y);
	double az = math::abs(n.z);
	double u;
	double v;
	if (ax >= ay && ax >= az)
	{
		u = (n.x >= 0.0 ? -p.z : p.z) * (double)scale.x;
		v = p.y * (double)scale.y;
	}
	else if (ay >= az)
	{
		u = p.x * (double)scale.x;
		v = (n.y >= 0.0 ? -p.z : p.z) * (double)scale.y;
	}
	else
	{
		u = (n.z >= 0.0 ? p.x : -p.x) * (double)scale.x;
		v = p.y * (double)scale.y;
	}
	return { (float)u, (float)v };
}

<*
 Compute the unit polygon face normal for `face_idx` on `m` after applying `world_xform`.

 @param [&in] m : "Source mesh"
 @param face_idx : "Polygon face index on `m`"
 @param world_xform : "Transform mapping mesh vertices into target world space"
 @require face_idx < m.faces.len() : "Face index out of bounds"

 @return "Unit face normal in target space"
*>
fn Vec3d world_face_normal(mesh::PolyMesh* m, sz face_idx, Mat4d world_xform)
{
	if (world_xform.is_identity()) return m.face_normal(face_idx);
	mesh::Face f = m.faces[face_idx];
	uint[] loop = m.face_indices(face_idx);
	Vec3d n = { 0, 0, 0 };
	for (sz ci = 0; ci < f.count; ci++)
	{
		Vec3d a = world_xform.mul_point(m.verts[(sz)loop[ci]]);
		Vec3d b = world_xform.mul_point(m.verts[(sz)loop[(ci + 1) % f.count]]);
		n.x += (a.y - b.y) * (a.z + b.z);
		n.y += (a.z - b.z) * (a.x + b.x);
		n.z += (a.x - b.x) * (a.y + b.y);
	}
	return kmath::vec3d_safe_norm(n);
}

<*
 Return true if any face with `>= 3` vertices on `m` uses a scene material with `has_world_uv` enabled.

 @param [in] scene : "Scene owning `m` and its materials"
 @param [in] m : "Mesh to inspect"

 @return "True when at least one face requests world-space UV projection"
*>
fn bool mesh_has_world_uv_material(mesh::Scene* scene, mesh::PolyMesh* m)
{
	if (scene == null || m == null || m.is_empty()) return false;
	foreach (f : m.faces)
	{
		if (f.count < 3) continue;
		mesh::MatId mid = normalize_scene_mat(scene, f.material);
		if (scene.material_of(mid).has_world_uv) return true;
	}
	return false;
}

<*
 Reproject per-corner UVs on faces whose scene material has `has_world_uv` enabled using final
 world-space coordinates (`world_xform * v`) scaled by `mat.effective_world_uv()`.

 @param [&in] scene : "Scene containing material definitions"
 @param [&inout] m : "Target mesh whose `world_uv` faces are updated"
 @param world_xform : "Accumulated node/group transform into final world coordinates"
*>
fn void apply_world_uv_to_mesh(
	mesh::Scene* scene,
	mesh::PolyMesh* m,
	Mat4d world_xform = kmath::mat4d_identity())
{
	if (scene == null || m == null || m.is_empty()) return;
	sz total = m.face_verts.len();
	if (total == 0) return;

	if (m.uvs.len() != total) m.fill_box_uvs_range(0, 1.0);

	bool has_xform = !world_xform.is_identity();
	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		mesh::Face f = m.faces[fi];
		if (f.count < 3) continue;
		mesh::MatId mid = normalize_scene_mat(scene, f.material);
		mesh::MaterialDef mat = scene.material_of(mid);
		if (!mat.has_world_uv) continue;

		Vec2f wuv = sanitize_world_uv(mat.effective_world_uv());
		Vec3d n = has_xform ? world_face_normal(m, fi, world_xform) : m.face_normal(fi);

		for (sz ci = 0; ci < f.count; ci++)
		{
			sz slot = f.start + ci;
			Vec3d p = m.verts[(sz)m.face_verts[slot]];
			if (has_xform) p = world_xform.mul_point(p);
			m.uvs[slot] = box_uv_from_pos_norm(p, n, wuv);
		}
	}
	m.uvs_auto = false;
}

fn bool resolve_material_world_uv(
	mesh::Scene* scene,
	mesh::MatId mid,
	HashMap {mesh::MatId, TexProgram}* shaders,
	Vec2f* out_scale,
	TexProgram* override_shader = null) @local
{
	if (override_shader != null)
	{
		if (override_shader.has_world_uv)
		{
			*out_scale = sanitize_world_uv(override_shader.world_uv);
			return true;
		}
		return false;
	}
	if (shaders != null)
	{
		if (try sh = shaders.get_ref(mid))
		{
			if (sh.has_world_uv)
			{
				*out_scale = sanitize_world_uv(sh.world_uv);
				return true;
			}
		}
	}
	if (scene != null)
	{
		mesh::MaterialDef mat = scene.material_of(mid);
		if (mat.has_world_uv)
		{
			*out_scale = sanitize_world_uv(mat.effective_world_uv());
			return true;
		}
	}
	return false;
}

fn void apply_box_uvs_impl(
	mesh::PolyMesh* m,
	mesh::Scene* scene,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	bool part_has_bake_source,
	BoxUvMode mode,
	bool skip_non_tileable_baked = false,
	Mat4d world_xform = kmath::mat4d_identity(),
	bool[] auto_shared_mats = {}) @local
{
	sz total_corners = m.face_verts.len();
	if (total_corners == 0 || m.faces.len() == 0) return;

	if (m.uvs.len() != total_corners)
	{
		if (mode == WORLD_UV_ONLY)
		{
			m.fill_box_uvs_range(0, 1.0);
		}
		else
		{
			m.uvs.clear();
			m.uvs.reserve(total_corners);
			for (sz i = 0; i < total_corners; i++) m.uvs.push({ 0.0f, 0.0f });
		}
	}

	bool has_xform = !world_xform.is_identity();
	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		mesh::Face f = m.faces[fi];
		if (f.count < 3) continue;

		mesh::MatId mid = scene != null ? normalize_scene_mat(scene, f.material) : (mesh::MatId)0;
		Vec2f wuv = { 1.0f, 1.0f };
		bool has_wuv = scene != null && resolve_material_world_uv(scene, mid, shaders, &wuv, opts.override_shader);

		switch (mode)
		{
			case ALL:
				break;
			case TILEABLE_ONLY:
				if (!is_material_tileable(scene, mid, shaders, opts, part_has_bake_source, auto_shared_mats)) continue;
			case WORLD_UV_ONLY:
				if (!has_wuv) continue;
				if (skip_non_tileable_baked
					&& material_needs_bake(scene, mid, shaders, opts, part_has_bake_source)
					&& !is_material_tileable(scene, mid, shaders, opts, part_has_bake_source, auto_shared_mats))
				{
					continue;
				}
		}

		bool use_world = has_wuv && has_xform;
		Vec3d n = use_world ? world_face_normal(m, fi, world_xform) : m.face_normal(fi);

		double ax = math::abs(n.x);
		double ay = math::abs(n.y);
		double az = math::abs(n.z);

		// Bias slightly toward Y so 45-degree chamfered bevels share continuous top-down (x, z) grain.
		bool use_y = ay >= ax * 0.85 && ay >= az * 0.85;
		bool use_x = !use_y && ax >= az;

		for (sz ci = 0; ci < f.count; ci++)
		{
			sz slot = f.start + ci;
			Vec3d v = m.verts[(sz)m.face_verts[slot]];
			if (use_world) v = world_xform.mul_point(v);
			float u;
			float v_coord;
			if (use_y)
			{
				u = (float)v.x;
				v_coord = (float)v.z;
			}
			else if (use_x)
			{
				u = (float)v.z;
				v_coord = (float)-v.y;
			}
			else
			{
				u = (float)v.x;
				v_coord = (float)-v.y;
			}
			m.uvs[slot] = { u * wuv.x, v_coord * wuv.y };
		}
	}
}

fn void apply_tileable_box_uvs(
	mesh::PolyMesh* m,
	mesh::Scene* scene,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	bool part_has_bake_source,
	Mat4d world_xform = kmath::mat4d_identity(),
	bool[] auto_shared_mats = {}) @local
{
	apply_box_uvs_impl(m, scene, shaders, opts, part_has_bake_source, TILEABLE_ONLY, false, world_xform, auto_shared_mats);
}

fn void apply_world_uv_box_uvs(
	mesh::PolyMesh* m,
	mesh::Scene* scene,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	bool part_has_bake_source,
	Mat4d world_xform,
	bool skip_non_tileable_baked,
	bool[] auto_shared_mats = {}) @local
{
	apply_box_uvs_impl(
		m, scene, shaders, opts, part_has_bake_source, WORLD_UV_ONLY, skip_non_tileable_baked, world_xform, auto_shared_mats);
}

fn bool mesh_needs_world_uv_pass(
	mesh::Scene* scene,
	mesh::PolyMesh* m,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	bool part_has_bake_source,
	bool skip_non_tileable_baked,
	bool skip_already_tiled,
	bool[] auto_shared_mats = {}) @local
{
	if (scene == null || m == null || m.is_empty()) return false;
	Vec2f dummy;
	foreach (f : m.faces)
	{
		if (f.count < 3) continue;
		mesh::MatId mid = normalize_scene_mat(scene, f.material);
		if (!resolve_material_world_uv(scene, mid, shaders, &dummy, opts.override_shader)) continue;
		bool is_tile = is_material_tileable(scene, mid, shaders, opts, part_has_bake_source, auto_shared_mats);
		if (skip_already_tiled && is_tile) continue;
		if (skip_non_tileable_baked
			&& material_needs_bake(scene, mid, shaders, opts, part_has_bake_source)
			&& !is_tile)
		{
			continue;
		}
		return true;
	}
	return false;
}

fn bool mesh_uses_uv_images(
	mesh::Scene* scene,
	mesh::PolyMesh* m,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	bool part_has_bake_source,
	bool[] auto_shared_mats = {}) @local
{
	if (shaders == null && opts.override_shader == null) return false;
	foreach (f : m.faces)
	{
		if (f.count < 3) continue;
		mesh::MatId mid = normalize_scene_mat(scene, f.material);
		if (!material_needs_bake(scene, mid, shaders, opts, part_has_bake_source)) continue;
		if (!opts.single_atlas && is_material_tileable(scene, mid, shaders, opts, part_has_bake_source, auto_shared_mats)) continue;
		if (opts.override_shader != null)
		{
			if (opts.override_shader.uses_uv_images) return true;
			continue;
		}
		if (shaders != null)
		{
			if (try sh = shaders.get_ref(mid))
			{
				if (sh.uses_uv_images) return true;
			}
		}
	}
	return false;
}

fn mesh::TriMesh build_src_uv_tri(
	mesh::Scene* scene,
	mesh::PolyMesh* src_mesh,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	bool part_has_bake_source,
	Mat4d world_xform,
	Allocator allocator) @local
{
	bool has_xform = !world_xform.is_identity();
	bool need_wuv = mesh_needs_world_uv_pass(scene, src_mesh, shaders, opts, part_has_bake_source, false, false);
	if (mesh_has_valid_uvs(src_mesh) && !has_xform && !need_wuv)
	{
		mesh::TriMesh st = src_mesh.triangulate(allocator);
		mesh::compute_tangents(&st);
		return st;
	}
	mesh::PolyMesh tmp = src_mesh.clone(allocator);
	defer tmp.free();
	if (!mesh_has_valid_uvs(&tmp))
	{
		apply_box_uvs_impl(&tmp, scene, shaders, opts, part_has_bake_source, ALL, false, world_xform);
	}
	else if (need_wuv)
	{
		apply_world_uv_box_uvs(&tmp, scene, shaders, opts, part_has_bake_source, world_xform, false);
	}
	if (has_xform) tmp.transform(world_xform);
	mesh::TriMesh st = tmp.triangulate(allocator);
	mesh::compute_tangents(&st);
	return st;
}

fn mesh::MatId normalize_scene_mat(mesh::Scene* scene, mesh::MatId id) @local @inline
{
	return (sz)id < scene.materials.len() ? id : (mesh::MatId)0;
}

fn void collect_static_occluder_polymesh(
	mesh::PolyMesh* pm,
	Mat4d xform,
	bool has_xform,
	List {Vec3f}* verts,
	List {collision::Triangle}* tris) @local => @pool()
{
	if (pm.collider_only || pm.verts.len() == 0 || pm.faces.len() == 0) return;

	sz max_face_tris = 0;
	foreach (f : pm.faces)
	{
		if (f.count >= 3 && f.count - 2 > max_face_tris) max_face_tris = f.count - 2;
	}
	if (max_face_tris == 0) return;
	sz[3][] face_tris = alloc::new_array(tmem, sz[3], max_face_tris);

	Vec3d[] xverts = pm.verts.array_view();
	bool flip = false;
	if (has_xform)
	{
		xverts = alloc::new_array(tmem, Vec3d, pm.verts.len());
		foreach (i, v : pm.verts) xverts[i] = xform.mul_point(v);
		flip = xform.det3() < 0.0;
	}

	uint base_v = (uint)verts.len();
	foreach (v : xverts) verts.push(kmath::vec3d_to_f(v));

	for (sz fi = 0; fi < pm.faces.len(); fi++)
	{
		mesh::Face f = pm.faces[fi];
		if (f.count < 3) continue;
		uint[] loop = pm.face_indices(fi);
		sz n_tris = mesh::triangulate_face_corners(xverts, loop, { 0, 0, 0 }, face_tris);
		for (sz ti = 0; ti < n_tris; ti++)
		{
			sz[3] t = face_tris[ti];
			if (flip)
			{
				tris.push({ base_v + loop[t[0]], base_v + loop[t[2]], base_v + loop[t[1]] });
			}
			else
			{
				tris.push({ base_v + loop[t[0]], base_v + loop[t[1]], base_v + loop[t[2]] });
			}
		}
	}
}

fn void collect_static_occluder_group(
	mesh::Scene* scene,
	String path_prefix,
	String leaf_name,
	mesh::SceneGroup* grp,
	Mat4d parent_xform,
	List {Vec3f}* verts,
	List {collision::Triangle}* tris) @local => @pool()
{
	if (grp.has_animations() || scene.has_node_animation_at(path_prefix, leaf_name)) return;
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	bool has_xform = !cur.is_identity();
	foreach (&c : grp.children)
	{
		String child_path = string::tformat("%s/%s", path_prefix, c.name);
		switch (c.kind)
		{
			case MESH:
				if (c.mesh.has_animations() || scene.has_node_animation_at(child_path, c.name)) continue;
				collect_static_occluder_polymesh(&c.mesh, cur, has_xform, verts, tris);
			case GROUP:
				if (c.group != null)
				{
					collect_static_occluder_group(scene, child_path, c.name, c.group, cur, verts, tris);
				}
			case INSTANCES:
				// Instanced children are excluded from scene occluders: prototypes bake self-AO only.
				break;
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn void init_static_scene_occluder(BakeOccluder* occ, mesh::Scene* scene, Allocator allocator) @local
{
	*occ = {};
	occ.allocator = allocator;
	occ.verts.init(allocator);
	occ.tris.init(allocator);

	Mat4d ident = kmath::mat4d_identity();
	foreach (&part : scene.parts)
	{
		if (part.hidden || is_root_part_animated(scene, part)) continue;
		collect_static_occluder_polymesh(&part.mesh, ident, false, &occ.verts, &occ.tris);
	}
	foreach (&grp : scene.groups)
	{
		if (grp.hidden) continue;
		collect_static_occluder_group(scene, grp.name, grp.name, &grp.group, ident, &occ.verts, &occ.tris);
	}
	if (occ.tris.len() > 0)
	{
		occ.bvh = collision::create_tri_bvh(occ.verts.entries, occ.tris.entries, occ.tris.len(), allocator);
	}
}

struct SeamTriSpan @local
{
	mesh::PolyMesh* src_mesh;
	sz tri_start;
	sz tri_end;
}

struct SharedOccluder @local
{
	mesh::Scene* scene;
	bool ao_enabled;
	bool include_animated;
	bool initialized;
	bool bvh_initialized;
	BakeOccluder occ;
	Allocator allocator;
}

fn BakeOccluder* SharedOccluder.acquire(
	&self,
	mesh::TriMesh* fallback_tri,
	Vec3f pivot,
	bool need_bvh = false,
	bool need_seams = false,
	mesh::PolyMesh* fallback_mesh = null)
{
	bool want_bvh = self.ao_enabled || need_bvh;
	if (!want_bvh && !need_seams) return null;
	if (!self.initialized)
	{
		self.occ = {};
		self.occ.allocator = self.allocator;
		self.occ.verts.init(self.allocator);
		self.occ.tris.init(self.allocator);
		self.initialized = true;
	}
	if (want_bvh && !self.bvh_initialized)
	{
		// Preserve an already-built lazy seam field because `init*` resets `*occ`.
		mesh::SceneContactField saved_field = self.occ.seam_field;
		HashMap {usz, int} saved_ids = self.occ.seam_mesh_ids;
		bool saved_has = self.occ.has_seam_field;
		self.occ.verts.free();
		self.occ.tris.free();
		if (self.scene != null && !self.include_animated)
		{
			init_static_scene_occluder(&self.occ, self.scene, self.allocator);
		}
		else
		{
			self.occ.init(self.scene, fallback_tri, pivot, self.allocator);
		}
		self.occ.seam_field = saved_field;
		self.occ.seam_mesh_ids = saved_ids;
		self.occ.has_seam_field = saved_has;
		self.bvh_initialized = true;
	}
	if (need_seams && !self.occ.has_seam_field)
	{
		self.occ.ensure_seam_field(self.scene, fallback_mesh);
	}
	return &self.occ;
}

fn void SharedOccluder.free(&self)
{
	if (self.initialized)
	{
		self.occ.free();
		self.initialized = false;
		self.bvh_initialized = false;
	}
}

fn bool prog_is_flipbook(TexProgram* prog) @local @inline
{
	return prog != null && (prog.flipbook_cols > 1 || prog.flipbook_rows > 1);
}

fn bool prog_is_tileable_or_flipbook(TexProgram* prog) @local @inline
{
	return prog != null && (prog.tileable || prog_is_flipbook(prog));
}

fn BakedPbrTextures synthesize_tileable_or_flipbook(
	TexProgram* prog_ptr,
	uint tile_res,
	SynthOptions synth,
	Allocator allocator) @local
{
	if (prog_ptr.direct.enabled) return synthesize_direct_pbr(prog_ptr, allocator, tile_res);
	if (prog_is_flipbook(prog_ptr))
	{
		uint cols = math::max(prog_ptr.flipbook_cols, 1u);
		uint rows = math::max(prog_ptr.flipbook_rows, 1u);
		return synthesize_flipbook_pbr(
			prog_ptr, tile_res, cols, rows, prog_ptr.flipbook_loop, synth, allocator);
	}
	return synthesize_tileable_pbr(prog_ptr, tile_res, synth, allocator);
}

fn bool material_needs_bake(
	mesh::Scene* scene,
	mesh::MatId mid,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	bool part_has_bake_source) @local
{
	if (opts.bake_materials.len > 0)
	{
		String mname = scene.material_of(mid).name;
		foreach (want : opts.bake_materials)
		{
			if (mname == want) return true;
		}
		if (shaders != null)
		{
			if (try sh = shaders.get_ref(mid))
			{
				// Keep `load_mat(...)` direct passthrough active even when filtering specific procedural materials.
				if (sh.direct.enabled) return true;
			}
		}
		return false;
	}
	if (opts.override_shader != null || opts.single_atlas || part_has_bake_source) return true;
	if (shaders != null)
	{
		if (try sh = shaders.get_ref(mid))
		{
			return sh.is_procedural || sh.direct.enabled || sh.export_layers.len() > 0 || !opts.skip_flat_materials;
		}
	}
	return !opts.skip_flat_materials;
}

fn bool is_material_auto_shared(mesh::MatId mid, bool[] auto_shared_mats) @local @inline
{
	return (sz)mid < auto_shared_mats.len && auto_shared_mats[(sz)mid];
}

fn bool prog_is_mesh_independent(TexProgram* prog) @local
{
	if (prog == null || !prog.is_procedural || prog.direct.enabled) return false;
	if (prog.export_layers.len() > 0 || prog.decals.len() > 0) return false;
	if (prog.uses_uv_images || prog.uses_thickness || prog.uses_seams) return false;

	foreach (&layer : prog.layers)
	{
		switch (layer.kind)
		{
			case BASE_PRESET:
			case DECAL_PROJ:
			case IMAGE:
			case STRIPE:
			case WEAVE:
			case CHECKER:
			case BRICKS:
			case HEX:
			case PANEL_LINES:
				return false;
			default:
				break;
		}
	}

	foreach (&ins : prog.code)
	{
		switch (ins.op)
		{
			case LOAD_X:
			case LOAD_Y:
			case LOAD_Z:
			case LOAD_BX:
			case LOAD_BY:
			case LOAD_BZ:
			case LOAD_NX:
			case LOAD_NY:
			case LOAD_NZ:
			case LOAD_BENT_NX:
			case LOAD_BENT_NY:
			case LOAD_BENT_NZ:
			case LOAD_AO:
			case LOAD_CONTACT_AO:
			case LOAD_THICKNESS:
			case LOAD_SEAM_DIST:
			case LOAD_SEAM_DOT:
			case LOAD_GROUND_DIST:
			case LOAD_SKY_EXPOSURE:
			case LOAD_EDGE_WEAR:
			case LOAD_CAVITY:
			case LOAD_CURVATURE:
			case LOAD_U:
			case LOAD_V:
			case MASK_ELLIPSOID:
			case MASK_CAPSULE:
			case EVAL_DECAL:
				return false;
			default:
				break;
		}
	}
	return true;
}

fn bool prog_allows_rigid_reuse(TexProgram* prog, bool up_preserved) @local
{
	if (prog == null || prog.decals.len() > 0 || prog.uses_seams) return false;

	foreach (&layer : prog.layers)
	{
		switch (layer.kind)
		{
			case DECAL_PROJ:
				return false;
			case BASE_PRESET:
				if (!up_preserved) return false;
			case STRIPE:
				if (layer.stripe_axis == RAW_X || layer.stripe_axis == RAW_Y || layer.stripe_axis == RAW_Z) return false;
				if (!up_preserved && layer.stripe_axis == BBOX_Y) return false;
			default:
				break;
		}
	}

	foreach (&ins : prog.code)
	{
		switch (ins.op)
		{
			case LOAD_X:
			case LOAD_Y:
			case LOAD_Z:
			case MASK_ELLIPSOID:
			case MASK_CAPSULE:
			case EVAL_DECAL:
				return false;
			case LOAD_BY:
			case LOAD_NY:
			case LOAD_BENT_NY:
				if (!up_preserved) return false;
			default:
				break;
		}
	}
	return true;
}

fn void count_mesh_mat_uses(
	mesh::Scene* scene,
	mesh::PolyMesh* m,
	bool has_bake_source,
	uint[] uses,
	bool[] blocked) @local => @pool()
{
	if (m == null || m.is_empty() || m.collider_only) return;
	bool[] seen = alloc::new_array(tmem, bool, scene.materials.len());
	foreach (f : m.faces)
	{
		if (f.count < 3) continue;
		mesh::MatId mid = normalize_scene_mat(scene, f.material);
		sz idx = (sz)mid;
		if (idx >= uses.len) continue;
		if (has_bake_source) blocked[idx] = true;
		if (!seen[idx])
		{
			seen[idx] = true;
			uses[idx]++;
		}
	}
}

fn void count_group_mat_uses(
	mesh::Scene* scene,
	mesh::SceneGroup* grp,
	uint[] uses,
	bool[] blocked) @local
{
	if (grp == null) return;
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				count_mesh_mat_uses(scene, &c.mesh, false, uses, blocked);
			case GROUP:
				if (c.group != null) count_group_mat_uses(scene, c.group, uses, blocked);
			case INSTANCES:
				if (c.inst != null && c.inst.transforms.len() > 0)
				{
					if (try pr = scene.find_prototype(c.inst.proto_id))
					{
						if (pr.kind == MESH)
						{
							count_mesh_mat_uses(scene, &pr.mesh, false, uses, blocked);
						}
						else if (pr.kind == GROUP)
						{
							count_group_mat_uses(scene, &pr.group, uses, blocked);
						}
					}
				}
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn bool[] compute_auto_shared_mats(
	mesh::Scene* scene,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	Allocator allocator) @local => @pool()
{
	if (scene == null || shaders == null || opts.single_atlas || opts.merge_all
		|| opts.part_name.len > 0 || opts.override_shader != null)
	{
		return {};
	}
	sz mat_count = scene.materials.len();
	if (mat_count == 0) return {};

	uint[] uses = alloc::new_array(tmem, uint, mat_count);
	bool[] blocked = alloc::new_array(tmem, bool, mat_count);

	foreach (&part : scene.parts)
	{
		if (part.hidden) continue;
		count_mesh_mat_uses(scene, &part.mesh, part.has_bake_source, uses, blocked);
	}
	foreach (&grp : scene.groups)
	{
		if (grp.hidden) continue;
		count_group_mat_uses(scene, &grp.group, uses, blocked);
	}
	foreach (&ni : scene.instances)
	{
		if (ni.hidden || ni.inst.transforms.len() == 0) continue;
		if (try pr = scene.find_prototype(ni.inst.proto_id))
		{
			if (pr.kind == MESH)
			{
				count_mesh_mat_uses(scene, &pr.mesh, false, uses, blocked);
			}
			else if (pr.kind == GROUP)
			{
				count_group_mat_uses(scene, &pr.group, uses, blocked);
			}
		}
	}

	bool any_shared = false;
	for (sz i = 0; i < mat_count; i++)
	{
		if (blocked[i] || uses[i] < 2) continue;
		if (try sh = shaders.get_ref((mesh::MatId)i))
		{
			if (!prog_is_tileable_or_flipbook(sh) && prog_is_mesh_independent(sh))
			{
				any_shared = true;
				break;
			}
		}
	}
	if (!any_shared) return {};

	bool[] out = alloc::new_array(allocator, bool, mat_count);
	for (sz i = 0; i < mat_count; i++)
	{
		if (blocked[i] || uses[i] < 2) continue;
		if (try sh = shaders.get_ref((mesh::MatId)i))
		{
			if (!prog_is_tileable_or_flipbook(sh) && prog_is_mesh_independent(sh))
			{
				out[i] = true;
			}
		}
	}
	return out;
}

struct RigidBakeEntry @local
{
	ulong sig_hash;
	sz part_idx;
	bool has_explicit_uvs;
	mesh::PolyMesh pre_mesh;
	Vec2f[] unwrapped_uvs;
}

fn void RigidBakeEntry.free(&self, Allocator allocator)
{
	self.pre_mesh.free();
	if (self.unwrapped_uvs.len > 0) alloc::free(allocator, self.unwrapped_uvs);
	*self = {};
}

fn Vec3d mesh_centroid(mesh::PolyMesh* m) @local
{
	sz n = m.verts.len();
	if (n == 0) return { 0.0, 0.0, 0.0 };
	Vec3d sum = { 0.0, 0.0, 0.0 };
	foreach (v : m.verts) sum += v;
	return sum * (1.0 / (double)n);
}

fn ulong compute_rigid_mesh_sig(mesh::Scene* scene, mesh::PolyMesh* m) @local
{
	ulong h = 0xcbf29ce484222325;
	bool explicit_uv = !m.uvs_auto && mesh_has_valid_uvs(m);
	hash_u64(&h, (ulong)m.verts.len());
	hash_u64(&h, (ulong)m.faces.len());
	hash_u64(&h, (ulong)m.face_verts.len());
	hash_u64(&h, explicit_uv ? 1ul : 0ul);

	Vec3d c = mesh_centroid(m);
	foreach (v : m.verts)
	{
		Vec3d d = v - c;
		double d2 = d.dot(d);
		long q = (long)math::round(d2 * 1e4);
		hash_u64(&h, (ulong)q);
	}
	foreach (fi, f : m.faces)
	{
		hash_u64(&h, (ulong)f.count);
		hash_u64(&h, (ulong)normalize_scene_mat(scene, f.material));
		hash_u64(&h, (ulong)f.smooth_mode);
		hash_f64(&h, (double)f.smooth_angle_deg);
		double perim = 0.0;
		for (sz k = 0; k < f.count; k++)
		{
			uint v0 = m.face_verts[f.start + k];
			uint v1 = m.face_verts[f.start + ((k + 1) % f.count)];
			hash_u64(&h, (ulong)v0);
			perim += (m.verts[(sz)v1] - m.verts[(sz)v0]).length();
		}
		long qp = (long)math::round(perim * 1e4);
		hash_u64(&h, (ulong)qp);
	}
	return kmath::splitmix64(h);
}

fn bool build_rh_frame(Vec3d p0, Vec3d p1, Vec3d p2, Vec3d* e0, Vec3d* e1, Vec3d* e2) @local
{
	Vec3d d1 = p1 - p0;
	double l1 = d1.length();
	if (l1 < 1e-6) return false;
	Vec3d u = d1 * (1.0 / l1);
	Vec3d n = u.cross(p2 - p0);
	double ln = n.length();
	if (ln < 1e-6) return false;
	Vec3d w = n * (1.0 / ln);
	Vec3d v = w.cross(u);
	*e0 = u;
	*e1 = v;
	*e2 = w;
	return true;
}

fn bool meshes_rigid_equivalent(
	mesh::Scene* scene,
	mesh::PolyMesh* a,
	mesh::PolyMesh* b,
	bool* out_up_preserved) @local
{
	*out_up_preserved = false;
	sz nv = a.verts.len();
	if (nv < 3 || nv != b.verts.len()) return false;
	if (a.faces.len() != b.faces.len() || a.face_verts.len() != b.face_verts.len()) return false;

	bool exp_a = !a.uvs_auto && mesh_has_valid_uvs(a);
	bool exp_b = !b.uvs_auto && mesh_has_valid_uvs(b);
	if (exp_a != exp_b) return false;

	foreach (fi, fa : a.faces)
	{
		mesh::Face fb = b.faces[fi];
		if (fa.start != fb.start || fa.count != fb.count) return false;
		if (fa.smooth_mode != fb.smooth_mode || math::abs(fa.smooth_angle_deg - fb.smooth_angle_deg) > 1e-4f) return false;
		if (normalize_scene_mat(scene, fa.material) != normalize_scene_mat(scene, fb.material)) return false;
	}
	for (sz i = 0; i < a.face_verts.len(); i++)
	{
		if (a.face_verts[i] != b.face_verts[i]) return false;
	}
	if (exp_a)
	{
		for (sz i = 0; i < a.uvs.len(); i++)
		{
			if (math::abs(a.uvs[i].x - b.uvs[i].x) > 1e-5f || math::abs(a.uvs[i].y - b.uvs[i].y) > 1e-5f)
			{
				return false;
			}
		}
	}

	Vec3d ca = mesh_centroid(a);
	Vec3d cb = mesh_centroid(b);
	const double TOL = 1e-4;

	// Pick 3 well-separated non-collinear vertices on `a`.
	sz i0 = 0;
	double best_d1 = -1.0;
	sz i1 = 1;
	for (sz i = 1; i < nv; i++)
	{
		double d = (a.verts[i] - a.verts[i0]).length_sq();
		if (d > best_d1)
		{
			best_d1 = d;
			i1 = i;
		}
	}
	double best_area = -1.0;
	sz i2 = 0;
	Vec3d d01 = a.verts[i1] - a.verts[i0];
	for (sz i = 0; i < nv; i++)
	{
		if (i == i0 || i == i1) continue;
		double ar = d01.cross(a.verts[i] - a.verts[i0]).length_sq();
		if (ar > best_area)
		{
			best_area = ar;
			i2 = i;
		}
	}

	Vec3d a0, a1, a2, b0, b1, b2;
	if (!build_rh_frame(a.verts[i0], a.verts[i1], a.verts[i2], &a0, &a1, &a2)
		|| !build_rh_frame(b.verts[i0], b.verts[i1], b.verts[i2], &b0, &b1, &b2))
	{
		// Degenerate/collinear fallback: allow pure translation only.
		for (sz i = 0; i < nv; i++)
		{
			Vec3d da = a.verts[i] - ca;
			Vec3d db = b.verts[i] - cb;
			if ((da - db).length_sq() > TOL * TOL) return false;
		}
		*out_up_preserved = true;
		return true;
	}

	// Proper rotation R = Fb * Fa^T maps local offsets of `a` into `b` without mirroring.
	double[9] rot = {
		b0.x * a0.x + b1.x * a1.x + b2.x * a2.x,
		b0.x * a0.y + b1.x * a1.y + b2.x * a2.y,
		b0.x * a0.z + b1.x * a1.z + b2.x * a2.z,
		b0.y * a0.x + b1.y * a1.x + b2.y * a2.x,
		b0.y * a0.y + b1.y * a1.y + b2.y * a2.y,
		b0.y * a0.z + b1.y * a1.z + b2.y * a2.z,
		b0.z * a0.x + b1.z * a1.x + b2.z * a2.x,
		b0.z * a0.y + b1.z * a1.y + b2.z * a2.y,
		b0.z * a0.z + b1.z * a1.z + b2.z * a2.z,
	};

	double tol_sq = TOL * TOL;
	for (sz i = 0; i < nv; i++)
	{
		Vec3d va = a.verts[i] - ca;
		Vec3d vb = b.verts[i] - cb;
		Vec3d mapped = {
			rot[0] * va.x + rot[1] * va.y + rot[2] * va.z,
			rot[3] * va.x + rot[4] * va.y + rot[5] * va.z,
			rot[6] * va.x + rot[7] * va.y + rot[8] * va.z,
		};
		if ((mapped - vb).length_sq() > tol_sq) return false;
	}

	*out_up_preserved = rot[4] > 0.999;
	return true;
}

fn String common_part_prefix(String a, String b, Allocator allocator) @local
{
	sz n = math::min(a.len, b.len);
	sz k = 0;
	while (k < n && a[k] == b[k]) k++;
	while (k > 0 && (a[k - 1] == '_' || a[k - 1] == '-' || a[k - 1] == '/')) k--;
	if (k < 2) return "";
	return a[:k].copy(allocator);
}

fn bool is_material_tileable(
	mesh::Scene* scene,
	mesh::MatId mid,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	bool part_has_bake_source,
	bool[] auto_shared_mats = {}) @local
{
	if (!material_needs_bake(scene, mid, shaders, opts, part_has_bake_source)) return false;
	if (is_material_auto_shared(mid, auto_shared_mats)) return true;
	if (opts.override_shader != null) return prog_is_tileable_or_flipbook(opts.override_shader);
	if (shaders != null)
	{
		if (try sh = shaders.get_ref(mid)) return prog_is_tileable_or_flipbook(sh);
	}
	return false;
}

fn void count_mesh_material_modes(
	mesh::Scene* scene,
	mesh::PolyMesh* m,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	bool part_has_bake_source,
	sz* out_tileable,
	sz* out_non_tileable,
	sz* out_skipped = null,
	bool[] auto_shared_mats = {}) @local => @pool()
{
	*out_tileable = 0;
	*out_non_tileable = 0;
	if (out_skipped != null) *out_skipped = 0;
	if (m.faces.len() == 0) return;
	bool[] seen = alloc::new_array(tmem, bool, scene.materials.len());
	foreach (f : m.faces)
	{
		if (f.count < 3) continue;
		mesh::MatId mid = normalize_scene_mat(scene, f.material);
		if (seen[(sz)mid]) continue;
		seen[(sz)mid] = true;
		if (!material_needs_bake(scene, mid, shaders, opts, part_has_bake_source))
		{
			if (out_skipped != null) (*out_skipped)++;
			continue;
		}
		if (is_material_tileable(scene, mid, shaders, opts, part_has_bake_source, auto_shared_mats))
		{
			(*out_tileable)++;
		}
		else
		{
			(*out_non_tileable)++;
		}
	}
}

fn bool mesh_needs_non_tileable_bake(
	mesh::Scene* scene,
	mesh::PolyMesh* m,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	bool part_has_bake_source,
	bool[] auto_shared_mats = {}) @local
{
	if (m.verts.len() == 0 || m.faces.len() == 0) return false;
	if (opts.single_atlas) return true;
	foreach (f : m.faces)
	{
		if (f.count < 3) continue;
		mesh::MatId mid = normalize_scene_mat(scene, f.material);
		if (!material_needs_bake(scene, mid, shaders, opts, part_has_bake_source)) continue;
		if (!is_material_tileable(scene, mid, shaders, opts, part_has_bake_source, auto_shared_mats)) return true;
	}
	return false;
}

fn bool proto_needs_non_tileable_bake(
	mesh::Scene* scene,
	mesh::ProtoId proto_id,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	int depth = 0) @local
{
	if (depth >= MAX_PROTO_NESTING) return false;
	mesh::ScenePrototype*? pr = scene.find_prototype(proto_id);
	if (catch pr) return false;
	switch (pr.kind)
	{
		case EXTERNAL:
			return false;
		case MESH:
			return mesh_needs_non_tileable_bake(scene, &pr.mesh, shaders, opts, false);
		case GROUP:
			return group_needs_non_tileable_bake(scene, &pr.group, shaders, opts, depth + 1);
	}
}

fn bool instance_set_needs_non_tileable_bake(
	mesh::Scene* scene,
	mesh::SceneInstanceSet* inst,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	int depth = 0) @local
{
	if (inst == null || inst.transforms.len() == 0) return false;
	return proto_needs_non_tileable_bake(scene, inst.proto_id, shaders, opts, depth);
}

fn bool group_needs_non_tileable_bake(
	mesh::Scene* scene,
	mesh::SceneGroup* grp,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	int depth = 0) @local
{
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (mesh_needs_non_tileable_bake(scene, &c.mesh, shaders, opts, false)) return true;
			case GROUP:
				if (c.group != null && group_needs_non_tileable_bake(scene, c.group, shaders, opts, depth)) return true;
			case INSTANCES:
				if (instance_set_needs_non_tileable_bake(scene, c.inst, shaders, opts, depth)) return true;
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
	return false;
}

fn bool scene_needs_non_tileable_bake(
	mesh::Scene* scene,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts) @local
{
	if (opts.part_name.len > 0)
	{
		if (try idx = scene.part_map[opts.part_name])
		{
			mesh::ScenePart* part = scene.parts.get_ref(idx);
			return mesh_needs_non_tileable_bake(scene, &part.mesh, shaders, opts, part.has_bake_source);
		}
		if (try gidx = scene.group_map[opts.part_name])
		{
			mesh::SceneNamedGroup* grp = scene.groups.get_ref(gidx);
			return group_needs_non_tileable_bake(scene, &grp.group, shaders, opts);
		}
		if (try iidx = scene.instance_map[opts.part_name])
		{
			mesh::SceneNamedInstanceSet* ni = scene.instances.get_ref(iidx);
			return instance_set_needs_non_tileable_bake(scene, &ni.inst, shaders, opts);
		}
		return false;
	}
	foreach (&part : scene.parts)
	{
		if (part.hidden) continue;
		if (mesh_needs_non_tileable_bake(scene, &part.mesh, shaders, opts, part.has_bake_source)) return true;
	}
	foreach (&grp : scene.groups)
	{
		if (grp.hidden) continue;
		if (group_needs_non_tileable_bake(scene, &grp.group, shaders, opts)) return true;
	}
	foreach (&ni : scene.instances)
	{
		if (ni.hidden) continue;
		if (instance_set_needs_non_tileable_bake(scene, &ni.inst, shaders, opts)) return true;
	}
	return false;
}

struct PartTransferSlice @local
{
	mesh::Scene* scene;
	sz part_idx;
	mesh::ScenePart* part;
	mesh::PolyMesh* work_mesh;
	sz tri_start;
	sz tri_end;
}

fn BakeTransferOptions build_part_transfer_opts(mesh::ScenePart* part, BakeOptions bake_opts) @local
{
	return {
		.distance = part.bake_distance,
		.cage_offset = part.bake_cage_offset,
		.bake_normal = part.bake_normal,
		.bake_ao = part.bake_ao && !bake_opts.disable_ao,
		.bake_curvature = part.bake_curvature,
		.bake_height = part.bake_height,
		.match_tags = part.bake_match_tags,
		.no_match_tags = !part.bake_match_tags,
		.ao_samples = bake_opts.ao_samples,
		.threads = bake_opts.threads,
		.gutter_px = bake_opts.gutter_px,
		.no_dilation = bake_opts.no_dilation,
	};
}

fn void? run_slices_transfer(
	BakedMaps* maps,
	mesh::TriMesh* tri,
	BakeOptions bake_opts,
	PartTransferSlice[] slices,
	bool[] orig_valid,
	TransferredMaps* out_tx,
	Allocator allocator) @local
{
	bool any_normal = false;
	bool any_height = false;
	foreach (s : slices)
	{
		if (s.part == null || !s.part.has_bake_source) continue;
		BakeTransferOptions tx_opts = build_part_transfer_opts(s.part, bake_opts);
		if (tx_opts.bake_normal) any_normal = true;
		if (tx_opts.bake_height) any_height = true;
	}

	out_tx.init(maps.width, maps.height, any_normal, any_height, allocator);
	defer catch out_tx.free();

	sz count = (sz)maps.width * (sz)maps.height;
	bool[] part_mask = alloc::new_array(allocator, bool, count);
	defer alloc::free(allocator, part_mask);
	mesh::RegionId[] texel_regions = alloc::new_array(allocator, mesh::RegionId, count);
	defer alloc::free(allocator, texel_regions);

	foreach (s : slices)
	{
		if (s.part == null || !s.part.has_bake_source) continue;
		BakeTransferOptions tx_opts = build_part_transfer_opts(s.part, bake_opts);

		sz slice_tris = s.tri_end > s.tri_start ? s.tri_end - s.tri_start : 0;
		if (slice_tris == 0) continue;

		mesh::RegionId[] tri_regs = (tx_opts.match_tags && s.work_mesh != null && s.work_mesh.region_names.len() > 0)
			? build_low_tri_regions(s.work_mesh, slice_tris, allocator)
			: {};
		defer if (tri_regs.len > 0) alloc::free(allocator, tri_regs);

		foreach (&b : part_mask) *b = false;
		foreach (&r : texel_regions) *r = 0;
		rasterize_tri_range_regions(
			tri,
			tri_regs,
			s.tri_start,
			s.tri_end,
			maps.width,
			maps.height,
			bake_opts.filter_material,
			bake_opts.material_filter,
			part_mask,
			texel_regions);
		for (sz i = 0; i < count; i++) part_mask[i] = part_mask[i] && orig_valid[i];

		bool part_animated = s.part != null && s.scene != null && is_root_part_animated(s.scene, s.part);
		mesh::Scene* occ_scene = (!bake_opts.disable_ao && !part_animated && s.scene != null
			&& (s.scene.parts.len() > 1 || s.scene.groups.len() > 0))
			? s.scene
			: null;
		transfer_into_maps_internal(
			maps,
			out_tx,
			&s.part.bake_source,
			tx_opts,
			part_mask,
			texel_regions,
			s.work_mesh,
			occ_scene,
			s.part_idx,
			allocator)!;
	}

	uint gutter_px = resolve_gutter(bake_opts);
	if (gutter_px > 0)
	{
		dilate_transferred_maps(out_tx, orig_valid, gutter_px, allocator);
		dilate_uv_gutters(maps, gutter_px, allocator);
	}
}

fn BakedMaps*? lookup_or_bake_maps(
	mesh::PolyMesh* work_mesh,
	mesh::TriMesh* tri,
	SharedOccluder* occluder,
	BakeOptions bake_opts,
	bool has_occluder_hash,
	ulong occluder_hash,
	BakeCache* cache,
	BakedMaps* local_maps,
	Allocator allocator,
	mesh::TriMesh* src_uv_tri = null,
	PartTransferSlice[] transfer_slices = {},
	TransferredMaps* local_transfer = null,
	TransferredMaps** out_transfer = null,
	Mat4d world_xform = kmath::mat4d_identity(),
	mesh::PolyMesh* seam_source_mesh = null,
	SeamTriSpan[] seam_spans = {}) @local
{
	if (out_transfer != null) *out_transfer = null;

	bool has_transfer = false;
	bool full_ao_override = true;
	sz total_tris = tri.indices.len() / 3;
	sz covered_tris = 0;
	foreach (s : transfer_slices)
	{
		if (s.part == null || !s.part.has_bake_source) continue;
		has_transfer = true;
		BakeTransferOptions tx_opts = build_part_transfer_opts(s.part, bake_opts);
		if (!tx_opts.bake_ao) full_ao_override = false;
		covered_tris += s.tri_end > s.tri_start ? s.tri_end - s.tri_start : 0;
	}
	if (!has_transfer || covered_tris < total_tris) full_ao_override = false;

	BakeOptions base_opts = bake_opts;
	if (has_transfer)
	{
		base_opts.no_dilation = true;
		if (full_ao_override) base_opts.disable_ao = true;
	}

	BakeOccluder* seam_occ = null;
	int[] tri_seam_ids = {};
	defer if (tri_seam_ids.len > 0) alloc::free(allocator, tri_seam_ids);
	ulong seam_span_hash = 0;
	bool has_seam_span_hash = false;
	if (base_opts.bake_seams && occluder != null)
	{
		seam_occ = occluder.acquire(tri, kmath::vec3d_to_f(work_mesh.pivot), need_bvh: false, need_seams: true, fallback_mesh: work_mesh);
		if (seam_occ != null)
		{
			if (seam_spans.len > 0)
			{
				tri_seam_ids = alloc::new_array(allocator, int, total_tris);
				foreach (&sid : tri_seam_ids) *sid = -1;
				seam_span_hash = 0xcbf29ce484222325;
				has_seam_span_hash = true;
				foreach (sp : seam_spans)
				{
					int mid = seam_occ.find_seam_mesh_id(sp.src_mesh);
					hash_u64(&seam_span_hash, (ulong)(uint)mid);
					hash_u64(&seam_span_hash, (ulong)sp.tri_start);
					hash_u64(&seam_span_hash, (ulong)sp.tri_end);
					sz s0 = math::min(sp.tri_start, total_tris);
					sz s1 = math::min(sp.tri_end, total_tris);
					for (sz ti = s0; ti < s1; ti++) tri_seam_ids[ti] = mid;
				}
			}
			else if (!base_opts.has_seam_self_id)
			{
				int sid = seam_occ.find_seam_mesh_id(seam_source_mesh != null ? seam_source_mesh : work_mesh);
				if (sid < 0) sid = seam_occ.find_seam_mesh_id(work_mesh);
				if (sid >= 0)
				{
					base_opts.has_seam_self_id = true;
					base_opts.seam_self_id = sid;
				}
			}
		}
	}

	ulong cache_key = compute_mesh_bake_hash(work_mesh, base_opts);
	if (has_seam_span_hash)
	{
		cache_key = kmath::splitmix64(cache_key ^ seam_span_hash);
	}
	if (!world_xform.is_identity())
	{
		ulong xh = 0x6c62272e07bb0142;
		foreach (elem : world_xform.m) hash_f64(&xh, elem);
		cache_key = kmath::splitmix64(cache_key ^ xh);
	}
	if (has_occluder_hash)
	{
		cache_key = kmath::splitmix64(cache_key ^ (occluder_hash * 0x9e3779b97f4a7c15));
	}
	if (src_uv_tri != null && src_uv_tri.uvs.len() > 0)
	{
		ulong sh = 0xcbf29ce484222325;
		foreach (uv : src_uv_tri.uvs)
		{
			hash_f64(&sh, (double)uv.x);
			hash_f64(&sh, (double)uv.y);
		}
		cache_key = kmath::splitmix64(cache_key ^ sh);
	}

	foreach (s : transfer_slices)
	{
		if (s.part == null || !s.part.has_bake_source) continue;
		BakeTransferOptions tx_opts = build_part_transfer_opts(s.part, bake_opts);
		ulong th = compute_transfer_hash(&s.part.bake_source, tx_opts, s.work_mesh);
		hash_u64(&th, (ulong)s.tri_start);
		hash_u64(&th, (ulong)s.tri_end);
		cache_key = kmath::splitmix64(cache_key ^ th);
	}

	bool need_bvh = !base_opts.disable_ao || base_opts.bake_thickness;
	if (cache != null)
	{
		if (has_transfer)
		{
			if (try cached = cache.geom_maps.get_ref(cache_key))
			{
				if (try cached_tx = cache.transfer_maps.get_ref(cache_key))
				{
					cache.hits++;
					if (out_transfer != null) *out_transfer = cached_tx;
					return cached;
				}
			}
		}
		else if (try cached = cache.geom_maps.get_ref(cache_key))
		{
			cache.hits++;
			return cached;
		}

		BakeOccluder* occ = occluder.acquire(
			tri, kmath::vec3d_to_f(work_mesh.pivot), need_bvh, base_opts.bake_seams, work_mesh);
		BakedMaps fresh = bake_geometry_maps_with_occluder(
			work_mesh, tri, occ, base_opts, cache.allocator, src_uv_tri, tri_seam_ids)!;
		bool fresh_owned = true;
		defer if (fresh_owned) fresh.free();

		TransferredMaps* cached_tx_ptr = null;
		if (has_transfer)
		{
			sz count = (sz)fresh.width * (sz)fresh.height;
			bool[] orig_valid = alloc::new_array(cache.allocator, bool, count);
			defer alloc::free(cache.allocator, orig_valid);
			orig_valid[..] = fresh.valid[:count];

			TransferredMaps fresh_tx;
			run_slices_transfer(&fresh, tri, bake_opts, transfer_slices, orig_valid, &fresh_tx, cache.allocator)!;
			if (try old_tx = cache.transfer_maps.get_ref(cache_key)) old_tx.free();
			cache.transfer_maps[cache_key] = fresh_tx;
			cached_tx_ptr = cache.transfer_maps.get_ref(cache_key) ?? BAKE_INVALID_ARGS~!;
		}

		if (try old_geom = cache.geom_maps.get_ref(cache_key)) old_geom.free();
		cache.geom_maps[cache_key] = fresh;
		fresh_owned = false;
		cache.misses++;
		BakedMaps* cached_geom_ptr = cache.geom_maps.get_ref(cache_key) ?? BAKE_INVALID_ARGS~!;
		if (out_transfer != null) *out_transfer = cached_tx_ptr;
		return cached_geom_ptr;
	}

	BakeOccluder* occ = occluder.acquire(
		tri, kmath::vec3d_to_f(work_mesh.pivot), need_bvh, base_opts.bake_seams, work_mesh);
	*local_maps = bake_geometry_maps_with_occluder(
		work_mesh, tri, occ, base_opts, allocator, src_uv_tri, tri_seam_ids)!;
	if (has_transfer && local_transfer != null)
	{
		sz count = (sz)local_maps.width * (sz)local_maps.height;
		bool[] orig_valid = alloc::new_array(allocator, bool, count);
		defer alloc::free(allocator, orig_valid);
		orig_valid[..] = local_maps.valid[:count];

		run_slices_transfer(local_maps, tri, bake_opts, transfer_slices, orig_valid, local_transfer, allocator)!;
		if (out_transfer != null) *out_transfer = local_transfer;
	}
	return local_maps;
}

fn TexProgram* resolve_material_program(
	mesh::Scene* scene,
	mesh::MatId mid,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	bool part_has_bake_source,
	TexProgram* flat_prog,
	bool* owns_flat,
	Allocator allocator) @local
{
	if (!material_needs_bake(scene, mid, shaders, opts, part_has_bake_source)) return null;
	if (opts.override_shader != null) return opts.override_shader;
	if (shaders != null)
	{
		if (try sh = shaders.get_ref(mid)) return sh;
	}
	*flat_prog = tex_program_from_flat(scene.material_of(mid), allocator);
	*owns_flat = true;
	return flat_prog;
}

fn bool[] build_bake_opaque_mask(
	mesh::Scene* scene,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	Allocator allocator) @local
{
	bool[] mask = mesh::scene_material_opaque_mask(scene, allocator);
	if (opts.override_shader != null && opts.override_shader.uses_transmission)
	{
		foreach (&b : mask) *b = false;
		return mask;
	}
	if (shaders != null)
	{
		for (sz i = 0; i < mask.len; i++)
		{
			if (!mask[i]) continue;
			if (try sh = shaders.get_ref((mesh::MatId)i))
			{
				if (sh.uses_transmission) mask[i] = false;
			}
		}
	}
	return mask;
}

fn void build_part_lods(
	mesh::PolyMesh* work_mesh,
	SceneBakeOptions opts,
	List {mesh::TriMesh}* out_lods,
	Allocator allocator,
	bool with_tangents = true) @local
{
	if (opts.lods <= 1) return;

	double step_ratio = opts.lod_ratio > 0.0 ? opts.lod_ratio : DEFAULT_LOD_RATIO;
	mesh::PolyMesh cur_poly = work_mesh.clone(allocator);
	defer cur_poly.free();

	mesh::DecimateOptions dec_opts = {
		.ratio = step_ratio,
		.preserve_boundary = true,
		.preserve_uv = true,
		.preserve_materials = true,
		.sharp_angle_deg = LOD_SHARP_ANGLE_DEG,
		.relax_uv_seams = true,
	};

	out_lods.reserve((sz)(opts.lods - 1));
	for (uint level = 1; level < opts.lods; level++)
	{
		if (try dec = mesh::op_decimate(&cur_poly, dec_opts, allocator))
		{
			if (dec.faces.len() > 0 && dec.verts.len() > 0)
			{
				cur_poly.free();
				cur_poly = dec;
			}
			else
			{
				dec.free();
			}
		}
		if (work_mesh.has_skin())
		{
			(void)mesh::op_transfer_weights(&cur_poly, work_mesh);
		}
		mesh::TriMesh lod_tri = cur_poly.triangulate(allocator);
		if (with_tangents) mesh::compute_tangents(&lod_tri);
		out_lods.push(lod_tri);
	}
}

struct BakeGeomTarget @local
{
	mesh::Scene* scene;
	mesh::PolyMesh* local_mesh;
	mesh::TriMesh* local_tri;
	Mat4d world_xform;
	bool has_world_xform;
	bool ready;
	mesh::PolyMesh world_mesh;
	mesh::TriMesh world_tri;
	mesh::PolyMesh* seam_source_mesh;
	SeamTriSpan[] seam_spans;
	Allocator allocator;
}

// Lazily build a world-transformed scratch mesh + TriMesh for grouped meshes so AO, thickness,
// and sharp edges bake in the same world frame as `SharedOccluder`'s BVH while `BakedPart.tri`
// stays in local space for glTF `BakedGroup` node hierarchy export.
fn void BakeGeomTarget.acquire(&self, mesh::PolyMesh** out_mesh, mesh::TriMesh** out_tri)
{
	if (!self.has_world_xform)
	{
		*out_mesh = self.local_mesh;
		*out_tri = self.local_tri;
		return;
	}
	if (!self.ready)
	{
		self.world_mesh = self.local_mesh.clone(self.allocator);
		self.world_mesh.transform(self.world_xform);
		self.world_tri = self.world_mesh.triangulate(self.allocator);
		mesh::compute_tangents(&self.world_tri);
		foreach (&raw_mid : self.world_tri.tri_materials)
		{
			*raw_mid = normalize_scene_mat(self.scene, *raw_mid);
		}
		self.ready = true;
	}
	*out_mesh = &self.world_mesh;
	*out_tri = &self.world_tri;
}

fn void BakeGeomTarget.free(&self)
{
	if (!self.ready) return;
	self.world_tri.free();
	self.world_mesh.free();
	self.ready = false;
}

fn void? validate_lod_options(SceneBakeOptions opts) @local
{
	if (opts.lods > MAX_LOD_LEVELS) return BAKE_INVALID_ARGS~;
	if (!math::is_finite(opts.lod_ratio)
		|| opts.lod_ratio < 0.0
		|| (opts.lod_ratio > 0.0 && (opts.lod_ratio < MIN_LOD_RATIO || opts.lod_ratio > MAX_LOD_RATIO)))
	{
		return BAKE_INVALID_ARGS~;
	}
}

fn bool? synthesize_atlas_for_materials(
	mesh::Scene* scene,
	mesh::MatId[] distinct,
	BakeGeomTarget* geom_target,
	SharedOccluder* occluder,
	bool has_occluder_hash,
	ulong occluder_hash,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	BakeCache* cache,
	mesh::TriMesh* src_uv_tri,
	PartTransferSlice[] transfer_slices,
	BakedPbrTextures* out_tex,
	Allocator allocator) @local
{
	sz mat_slots = scene.materials.len();
	TexProgram*[] progs_by_mat = alloc::new_array(allocator, TexProgram*, mat_slots);
	defer alloc::free(allocator, progs_by_mat);
	TexProgram[] flat_progs = alloc::new_array(allocator, TexProgram, mat_slots);
	bool[] owns_flat = alloc::new_array(allocator, bool, mat_slots);
	defer
	{
		for (sz i = 0; i < mat_slots; i++)
		{
			if (owns_flat[i]) flat_progs[i].free();
		}
		alloc::free(allocator, flat_progs);
		alloc::free(allocator, owns_flat);
	}

	bool atlas_need_thickness = opts.bake.bake_thickness;
	bool atlas_need_seams = opts.bake.bake_seams;
	bool atlas_double_sided = false;
	mesh::AlphaMode atlas_alpha_mode = AUTO;
	bool atlas_has_alpha_cutoff = false;
	float atlas_alpha_cutoff = 0.5f;
	TexProgram* fallback_prog = null;
	bool part_has_bake_source = transfer_slices.len > 0;
	foreach (mid : distinct)
	{
		TexProgram* p = resolve_material_program(
			scene, mid, shaders, opts, part_has_bake_source, &flat_progs[(sz)mid], &owns_flat[(sz)mid], allocator);
		if (p == null) continue;
		progs_by_mat[(sz)mid] = p;
		if (fallback_prog == null) fallback_prog = p;
		if (p.uses_thickness) atlas_need_thickness = true;
		if (p.uses_seams) atlas_need_seams = true;
		mesh::MaterialDef mdef = scene.material_of(mid);
		if (mdef.double_sided) atlas_double_sided = true;
		if (mdef.alpha_mode == BLEND || (mdef.alpha_mode == MASK && atlas_alpha_mode != BLEND)
			|| (mdef.alpha_mode == OPAQUE && atlas_alpha_mode == AUTO))
		{
			atlas_alpha_mode = mdef.alpha_mode;
		}
		if (mdef.has_alpha_cutoff && !atlas_has_alpha_cutoff)
		{
			atlas_has_alpha_cutoff = true;
			atlas_alpha_cutoff = mdef.alpha_cutoff;
		}
	}
	if (fallback_prog == null) return false;

	// Once atlas synthesis triggers, bake any flat materials via `tex_program_from_flat` so their
	// faces render accurately in the atlas instead of falling back to another material's shader.
	foreach (mid : distinct)
	{
		if (progs_by_mat[(sz)mid] != null) continue;
		mesh::MaterialDef mdef = scene.material_of(mid);
		flat_progs[(sz)mid] = tex_program_from_flat(mdef, allocator);
		owns_flat[(sz)mid] = true;
		progs_by_mat[(sz)mid] = &flat_progs[(sz)mid];
		if (mdef.double_sided) atlas_double_sided = true;
		if (mdef.alpha_mode == BLEND || (mdef.alpha_mode == MASK && atlas_alpha_mode != BLEND)
			|| (mdef.alpha_mode == OPAQUE && atlas_alpha_mode == AUTO))
		{
			atlas_alpha_mode = mdef.alpha_mode;
		}
		if (mdef.has_alpha_cutoff && !atlas_has_alpha_cutoff)
		{
			atlas_has_alpha_cutoff = true;
			atlas_alpha_cutoff = mdef.alpha_cutoff;
		}
	}

	mesh::PolyMesh* bake_mesh;
	mesh::TriMesh* bake_tri;
	geom_target.acquire(&bake_mesh, &bake_tri);

	BakeOptions atlas_bake = opts.bake;
	atlas_bake.filter_material = false;
	atlas_bake.bake_thickness = atlas_need_thickness;
	atlas_bake.bake_seams = atlas_need_seams;

	BakedMaps atlas_local_maps;
	defer atlas_local_maps.free();
	TransferredMaps atlas_local_transfer;
	defer atlas_local_transfer.free();
	TransferredMaps* atlas_tx_ptr = null;
	BakedMaps* maps_ptr = lookup_or_bake_maps(
		bake_mesh,
		bake_tri,
		occluder,
		atlas_bake,
		has_occluder_hash,
		occluder_hash,
		cache,
		&atlas_local_maps,
		allocator,
		src_uv_tri,
		transfer_slices,
		&atlas_local_transfer,
		&atlas_tx_ptr,
		geom_target.world_xform,
		geom_target.seam_source_mesh,
		geom_target.seam_spans)!;

	BakedPbrTextures atlas_tex = synthesize_pbr_atlas(
		maps_ptr, progs_by_mat, fallback_prog, opts.synth, allocator, atlas_tx_ptr);
	atlas_tex.double_sided = atlas_double_sided || atlas_tex.double_sided;
	if (atlas_alpha_mode == BLEND || (atlas_alpha_mode == MASK && atlas_tex.alpha_mode != BLEND)
		|| (atlas_alpha_mode == OPAQUE && atlas_tex.alpha_mode == AUTO))
	{
		atlas_tex.alpha_mode = atlas_alpha_mode;
	}
	if (atlas_has_alpha_cutoff && !atlas_tex.has_alpha_cutoff)
	{
		atlas_tex.has_alpha_cutoff = true;
		atlas_tex.alpha_cutoff = math::clamp(atlas_alpha_cutoff, 0.0f, 1.0f);
	}
	*out_tex = atlas_tex;
	return true;
}

fn void? bake_one_mesh_per_material(
	mesh::Scene* scene,
	BakedScene* baked,
	BakedPart* out,
	mesh::MatId[] distinct,
	BakeGeomTarget* geom_target,
	SharedOccluder* occluder,
	bool has_occluder_hash,
	ulong occluder_hash,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	bool part_has_bake_source,
	uint tile_res,
	BakeCache* cache,
	mesh::TriMesh* src_uv_tri,
	PartTransferSlice[] transfer_slices,
	Allocator allocator,
	bool[] auto_shared_mats = {}) @local
{
	foreach (mid : distinct)
	{
		TexProgram flat_prog;
		bool owns_flat = false;
		defer if (owns_flat) flat_prog.free();

		TexProgram* prog_ptr = resolve_material_program(
			scene, mid, shaders, opts, part_has_bake_source, &flat_prog, &owns_flat, allocator);
		if (prog_ptr == null) continue;

		if (prog_is_tileable_or_flipbook(prog_ptr) || is_material_auto_shared(mid, auto_shared_mats))
		{
			if (baked != null && opts.override_shader == null)
			{
				if (!baked.shared_materials.has_key(mid))
				{
					baked.shared_materials[mid] = synthesize_tileable_or_flipbook(prog_ptr, tile_res, opts.synth, allocator);
				}
				continue;
			}
			BakedPbrTextures textures = synthesize_tileable_or_flipbook(prog_ptr, tile_res, opts.synth, allocator);
			out.mat_ids.push(mid);
			out.textures.push(textures);
			continue;
		}

		mesh::PolyMesh* bake_mesh;
		mesh::TriMesh* bake_tri;
		geom_target.acquire(&bake_mesh, &bake_tri);

		BakeOptions mat_bake = opts.bake;
		mat_bake.filter_material = true;
		mat_bake.material_filter = mid;
		if (prog_ptr.uses_thickness) mat_bake.bake_thickness = true;
		if (prog_ptr.uses_seams) mat_bake.bake_seams = true;

		BakedMaps mat_local_maps;
		defer mat_local_maps.free();
		TransferredMaps mat_local_transfer;
		defer mat_local_transfer.free();
		TransferredMaps* mat_tx_ptr = null;
		BakedMaps* maps_ptr = lookup_or_bake_maps(
			bake_mesh,
			bake_tri,
			occluder,
			mat_bake,
			has_occluder_hash,
			occluder_hash,
			cache,
			&mat_local_maps,
			allocator,
			src_uv_tri,
			transfer_slices,
			&mat_local_transfer,
			&mat_tx_ptr,
			geom_target.world_xform,
			geom_target.seam_source_mesh,
			geom_target.seam_spans)!;

		BakedPbrTextures textures = synthesize_pbr(maps_ptr, prog_ptr, opts.synth, allocator, mat_tx_ptr);
		out.mat_ids.push(mid);
		out.textures.push(textures);
	}
}

fn void? bake_one_mesh_shared_uv(
	mesh::Scene* scene,
	BakedScene* baked,
	BakedPart* out,
	mesh::MatId[] distinct,
	BakeGeomTarget* geom_target,
	SharedOccluder* occluder,
	bool has_occluder_hash,
	ulong occluder_hash,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	bool part_has_bake_source,
	uint tile_res,
	BakeCache* cache,
	mesh::TriMesh* src_uv_tri,
	PartTransferSlice[] transfer_slices,
	Allocator allocator,
	bool[] auto_shared_mats = {}) @local
{
	bool any_material_active = false;
	bool any_non_tileable = false;
	sz non_tileable_count = 0;
	mesh::MatId single_non_tileable_mid = 0;
	bool need_thickness = opts.bake.bake_thickness;
	bool need_seams = opts.bake.bake_seams;
	foreach (mid : distinct)
	{
		if (!material_needs_bake(scene, mid, shaders, opts, part_has_bake_source)) continue;
		any_material_active = true;
		if (opts.override_shader != null)
		{
			if (!prog_is_tileable_or_flipbook(opts.override_shader))
			{
				any_non_tileable = true;
				non_tileable_count++;
				single_non_tileable_mid = mid;
				if (opts.override_shader.uses_thickness) need_thickness = true;
				if (opts.override_shader.uses_seams) need_seams = true;
			}
			continue;
		}
		if (is_material_auto_shared(mid, auto_shared_mats)) continue;
		if (shaders != null)
		{
			if (try sh = shaders.get_ref(mid))
			{
				if (!prog_is_tileable_or_flipbook(sh))
				{
					any_non_tileable = true;
					non_tileable_count++;
					single_non_tileable_mid = mid;
					if (sh.uses_thickness) need_thickness = true;
					if (sh.uses_seams) need_seams = true;
				}
				continue;
			}
		}
		any_non_tileable = true;
		non_tileable_count++;
		single_non_tileable_mid = mid;
	}
	if (!any_material_active) return;

	BakedMaps local_maps;
	defer local_maps.free();
	TransferredMaps local_transfer;
	defer local_transfer.free();
	BakedMaps* maps_ptr = null;
	TransferredMaps* tx_ptr = null;
	if (any_non_tileable)
	{
		mesh::PolyMesh* bake_mesh;
		mesh::TriMesh* bake_tri;
		geom_target.acquire(&bake_mesh, &bake_tri);

		BakeOptions shared_bake = opts.bake;
		shared_bake.bake_thickness = need_thickness;
		shared_bake.bake_seams = need_seams;
		if (non_tileable_count == 1 && distinct.len > 1)
		{
			// Avoid wasting AO raycasts or overwriting gutters with skipped flat or tileable faces.
			shared_bake.filter_material = true;
			shared_bake.material_filter = single_non_tileable_mid;
		}
		maps_ptr = lookup_or_bake_maps(
			bake_mesh,
			bake_tri,
			occluder,
			shared_bake,
			has_occluder_hash,
			occluder_hash,
			cache,
			&local_maps,
			allocator,
			src_uv_tri,
			transfer_slices,
			&local_transfer,
			&tx_ptr,
			geom_target.world_xform,
			geom_target.seam_source_mesh,
			geom_target.seam_spans)!;
	}

	foreach (mid : distinct)
	{
		TexProgram flat_prog;
		bool owns_flat = false;
		defer if (owns_flat) flat_prog.free();

		TexProgram* prog_ptr = resolve_material_program(
			scene, mid, shaders, opts, part_has_bake_source, &flat_prog, &owns_flat, allocator);
		if (prog_ptr == null) continue;

		if (prog_is_tileable_or_flipbook(prog_ptr) || is_material_auto_shared(mid, auto_shared_mats))
		{
			if (baked != null && opts.override_shader == null)
			{
				if (!baked.shared_materials.has_key(mid))
				{
					baked.shared_materials[mid] = synthesize_tileable_or_flipbook(prog_ptr, tile_res, opts.synth, allocator);
				}
				continue;
			}
			BakedPbrTextures textures = synthesize_tileable_or_flipbook(prog_ptr, tile_res, opts.synth, allocator);
			out.mat_ids.push(mid);
			out.textures.push(textures);
			continue;
		}

		BakedPbrTextures textures = synthesize_pbr(maps_ptr, prog_ptr, opts.synth, allocator, tx_ptr);
		out.mat_ids.push(mid);
		out.textures.push(textures);
	}
}

fn BakedPart? bake_one_mesh(
	mesh::Scene* scene,
	BakedScene* baked,
	sz target_part_idx,
	String part_name,
	mesh::PolyMesh* src_mesh,
	SharedOccluder* occluder,
	bool has_occluder_hash,
	ulong occluder_hash,
	HashMap {mesh::MatId, TexProgram}* shaders,
	bool[] mat_opaque,
	SceneBakeOptions opts,
	double unwrap_angle,
	double unwrap_margin,
	BakeCache* cache,
	Allocator allocator,
	Mat4d world_xform = kmath::mat4d_identity(),
	bool is_group_child = false,
	PartTransferSlice[] override_slices = {},
	String node_path = "",
	bool is_animated = false,
	bool[] auto_shared_mats = {},
	List {RigidBakeEntry}* rigid_cache = null,
	SeamTriSpan[] override_seam_spans = {}) @local
{
	bool has_proxy = mesh_has_collider_proxy(src_mesh);
	if (src_mesh == null || (src_mesh.is_empty() && !(src_mesh.collider_only && has_proxy))) return BAKE_EMPTY_SCENE~;

	if (src_mesh.collider_only)
	{
		String resolved_path = node_path.len > 0 ? node_path : part_name;
		BakedPart col_out = {
			.part_name = part_name.copy(allocator),
			.node_path = resolved_path.copy(allocator),
			.pivot = src_mesh.pivot,
			.extras = src_mesh.extras.clone(allocator),
			.has_world_xform = !world_xform.is_identity(),
			.world_xform = world_xform,
			.is_group_child = is_group_child,
			.tri = src_mesh.triangulate(allocator),
		};
		col_out.lods.init(allocator);
		col_out.mat_ids.init(allocator);
		col_out.textures.init(allocator);
		col_out.shared_tex_refs.init(allocator);
		init_baked_part_collider(&col_out, src_mesh, allocator);
		foreach (&raw_mid : col_out.tri.tri_materials) *raw_mid = normalize_scene_mat(scene, *raw_mid);
		if (col_out.tri.positions.len() == 0 && !col_out.has_collider_proxy)
		{
			free_baked_part(&col_out, allocator);
			return BAKE_EMPTY_SCENE~;
		}
		return col_out;
	}

	mesh::PolyMesh work_copy;
	bool cloned = false;
	defer if (cloned) work_copy.free();

	bool per_material_atlas = false;
	mesh::PolyMesh* work_mesh = src_mesh;

	if (opts.cull_hidden && !is_group_child)
	{
		work_copy = src_mesh.clone(allocator);
		cloned = true;
		(void)mesh::cull_scene_part_contacts(
			scene,
			target_part_idx,
			&work_copy,
			mat_opaque_override: mat_opaque
		);
		if (work_copy.faces.len() == 0 || work_copy.verts.len() == 0) return BAKE_EMPTY_SCENE~;
		work_mesh = &work_copy;
	}

	bool part_has_bake_source = (target_part_idx >= 0 && (sz)target_part_idx < scene.parts.len()
		&& scene.parts[target_part_idx].has_bake_source)
		|| override_slices.len > 0;
	sz n_tileable;
	sz n_non_tileable;
	sz n_skipped;
	count_mesh_material_modes(
		scene, work_mesh, shaders, opts, part_has_bake_source,
		&n_tileable, &n_non_tileable, &n_skipped, auto_shared_mats);
	bool any_needs_bake = n_tileable > 0 || n_non_tileable > 0;

	uint tile_res = resolve_res(opts.bake.res);
	bool has_world_xform = !world_xform.is_identity();
	String resolved_path = node_path.len > 0 ? node_path : part_name;

	// Fast path: reuse baked textures & unwrapped UVs from an earlier rigid-equivalent part.
	bool can_rigid_dedup = rigid_cache != null && baked != null && !opts.single_atlas
		&& opts.override_shader == null && !part_has_bake_source && n_non_tileable > 0
		&& !is_group_child && !has_world_xform;
	ulong rigid_sig = can_rigid_dedup ? compute_rigid_mesh_sig(scene, work_mesh) : 0;
	if (can_rigid_dedup)
	{
		foreach (&entry : *rigid_cache)
		{
			if (entry.sig_hash != rigid_sig) continue;
			if (entry.part_idx >= baked.parts.len()) continue;
			if (entry.unwrapped_uvs.len != work_mesh.face_verts.len()) continue;
			bool up_preserved = false;
			if (!meshes_rigid_equivalent(scene, &entry.pre_mesh, work_mesh, &up_preserved)) continue;

			BakedPart* owner = baked.parts.get_ref(entry.part_idx);
			// Verify every non-tileable material needing bake on this part is owned and reusable.
			bool mats_ok = true;
			@pool()
			{
				bool[] seen = alloc::new_array(tmem, bool, scene.materials.len());
				foreach (f : work_mesh.faces)
				{
					if (f.count < 3) continue;
					mesh::MatId mid = normalize_scene_mat(scene, f.material);
					if (seen[(sz)mid]) continue;
					seen[(sz)mid] = true;
					if (!material_needs_bake(scene, mid, shaders, opts, false)) continue;
					if (is_material_tileable(scene, mid, shaders, opts, false, auto_shared_mats)) continue;
					bool found_owned = false;
					foreach (om : owner.mat_ids)
					{
						if (om == mid) { found_owned = true; break; }
					}
					if (!found_owned) { mats_ok = false; break; }
					if (shaders != null)
					{
						if (try sh = shaders.get_ref(mid))
						{
							if (!prog_allows_rigid_reuse(sh, up_preserved)) { mats_ok = false; break; }
						}
					}
				}
			};
			if (!mats_ok) continue;

			if (!cloned)
			{
				work_copy = src_mesh.clone(allocator);
				cloned = true;
			}
			work_copy.uvs.clear();
			work_copy.uvs.reserve(entry.unwrapped_uvs.len);
			foreach (uv : entry.unwrapped_uvs) work_copy.uvs.push(uv);
			work_copy.uvs_auto = false;
			if (n_tileable > 0)
			{
				apply_tileable_box_uvs(&work_copy, scene, shaders, opts, false, world_xform, auto_shared_mats);
			}
			if (mesh_needs_world_uv_pass(
				scene, &work_copy, shaders, opts, false,
				skip_non_tileable_baked: true,
				skip_already_tiled: n_tileable > 0,
				auto_shared_mats: auto_shared_mats))
			{
				apply_world_uv_box_uvs(
					&work_copy, scene, shaders, opts, false, world_xform,
					skip_non_tileable_baked: true, auto_shared_mats: auto_shared_mats);
			}

			BakedPart reused = {
				.part_name = part_name.copy(allocator),
				.node_path = resolved_path.copy(allocator),
				.pivot = work_copy.pivot,
				.extras = work_copy.extras.clone(allocator),
				.has_world_xform = has_world_xform,
				.world_xform = world_xform,
				.is_group_child = is_group_child,
				.tri = work_copy.triangulate(allocator),
			};
			init_baked_part_collider(&reused, &work_copy, allocator);
			reused.lods.init(allocator);
			reused.mat_ids.init(allocator);
			reused.textures.init(allocator);
			reused.shared_tex_refs.init(allocator);
			defer catch free_baked_part(&reused, allocator);
			if (reused.tri.positions.len() == 0 || reused.tri.indices.len() < 3) return BAKE_EMPTY_SCENE~;

			mesh::compute_tangents(&reused.tri);
			build_part_lods(&work_copy, opts, &reused.lods, allocator, with_tangents: true);

			@pool()
			{
				bool[] seen = alloc::new_array(tmem, bool, scene.materials.len());
				foreach (&raw_mid : reused.tri.tri_materials)
				{
					mesh::MatId mid = normalize_scene_mat(scene, *raw_mid);
					*raw_mid = mid;
					if (seen[(sz)mid]) continue;
					seen[(sz)mid] = true;
					if (!material_needs_bake(scene, mid, shaders, opts, false)) continue;
					if (is_material_tileable(scene, mid, shaders, opts, false, auto_shared_mats))
					{
						if (!baked.shared_materials.has_key(mid))
						{
							TexProgram flat_prog;
							bool owns_flat = false;
							defer if (owns_flat) flat_prog.free();
							if (TexProgram* pp = resolve_material_program(
								scene, mid, shaders, opts, false, &flat_prog, &owns_flat, allocator))
							{
								baked.shared_materials[mid] = synthesize_tileable_or_flipbook(pp, tile_res, opts.synth, allocator);
							}
						}
						continue;
					}
					foreach (oti, om : owner.mat_ids)
					{
						if (om == mid)
						{
							reused.shared_tex_refs.push({
								.mat_id = mid,
								.owner_part_idx = entry.part_idx,
								.owner_tex_idx = oti,
							});
							break;
						}
					}
				}
			};
			foreach (&lod : reused.lods)
			{
				foreach (&raw_mid : lod.tri_materials) *raw_mid = normalize_scene_mat(scene, *raw_mid);
			}

			String cur_prefix = owner.shared_label_prefix.len > 0 ? owner.shared_label_prefix : owner.part_name;
			String next_prefix = common_part_prefix(cur_prefix, part_name, allocator);
			if (next_prefix.len > 0)
			{
				if (owner.shared_label_prefix.len > 0) alloc::free(allocator, owner.shared_label_prefix);
				owner.shared_label_prefix = next_prefix;
			}
			return reused;
		}
	}

	// Keep a clone of the pre-unwrap geometry for registering into `rigid_cache` after baking.
	mesh::PolyMesh pre_mesh_copy;
	bool saved_pre_mesh = false;
	defer if (saved_pre_mesh) pre_mesh_copy.free();
	if (can_rigid_dedup)
	{
		pre_mesh_copy = work_mesh.clone(allocator);
		saved_pre_mesh = true;
	}

	bool need_auto_unwrap = n_non_tileable > 0
		&& (work_mesh.uvs_auto || !mesh_uvs_in_unit_square(work_mesh));
	bool need_unwrap = !mesh_has_valid_uvs(work_mesh)
		|| need_auto_unwrap
		|| (opts.single_atlas && !mesh_uvs_in_unit_square(work_mesh));
	mesh::TriMesh src_uv_tri;
	bool has_src_uv_tri = false;
	defer if (has_src_uv_tri) src_uv_tri.free();

	bool ran_tileable_box_uvs = false;
	if (any_needs_bake && need_unwrap)
	{
		// Preserve authored UVs (e.g. uv_project/uv_jitter) for sampling when auto-unwrapping into [0, 1]^2.
		bool preserve_src_uv = mesh_uses_uv_images(scene, work_mesh, shaders, opts, part_has_bake_source, auto_shared_mats)
			|| (n_non_tileable > 0 && !work_mesh.uvs_auto && mesh_has_valid_uvs(work_mesh));
		if (preserve_src_uv)
		{
			src_uv_tri = build_src_uv_tri(
				scene, work_mesh, shaders, opts, part_has_bake_source, world_xform, allocator);
			has_src_uv_tri = true;
		}
		if (!cloned)
		{
			work_copy = src_mesh.clone(allocator);
			cloned = true;
		}
		if (opts.single_atlas)
		{
			// Single-atlas mode packs every face into one shared non-overlapping [0, 1]^2 UV layout.
			mesh::op_uv_unwrap(&work_copy, unwrap_angle, unwrap_margin)!;
		}
		else
		{
			if (n_non_tileable > 0)
			{
				if (n_tileable + n_non_tileable + n_skipped > 1)
				{
					foreach (&f : work_copy.faces)
					{
						f.material = normalize_scene_mat(scene, f.material);
					}
					// Pack each material independently so skipped flat materials neither steal atlas space nor waste AO rays.
					mesh::op_uv_unwrap_per_material(&work_copy, unwrap_angle, unwrap_margin)!;
					per_material_atlas = true;
				}
				else
				{
					mesh::op_uv_unwrap(&work_copy, unwrap_angle, unwrap_margin)!;
				}
			}
			if (n_tileable > 0)
			{
				apply_tileable_box_uvs(&work_copy, scene, shaders, opts, part_has_bake_source, world_xform, auto_shared_mats);
				ran_tileable_box_uvs = true;
			}
		}
		work_mesh = &work_copy;
	}

	if (!opts.single_atlas
		&& mesh_needs_world_uv_pass(
			scene, work_mesh, shaders, opts, part_has_bake_source,
			skip_non_tileable_baked: any_needs_bake,
			skip_already_tiled: ran_tileable_box_uvs,
			auto_shared_mats: auto_shared_mats))
	{
		if (!cloned)
		{
			work_copy = src_mesh.clone(allocator);
			cloned = true;
		}
		apply_world_uv_box_uvs(
			&work_copy, scene, shaders, opts, part_has_bake_source, world_xform,
			skip_non_tileable_baked: any_needs_bake,
			auto_shared_mats: auto_shared_mats);
		work_mesh = &work_copy;
	}

	BakedPart out = {
		.part_name = part_name.copy(allocator),
		.node_path = resolved_path.copy(allocator),
		.pivot = work_mesh.pivot,
		.extras = work_mesh.extras.clone(allocator),
		.has_world_xform = has_world_xform,
		.world_xform = world_xform,
		.is_group_child = is_group_child,
		.tri = work_mesh.triangulate(allocator),
	};
	init_baked_part_collider(&out, work_mesh, allocator);
	out.lods.init(allocator);
	out.mat_ids.init(allocator);
	out.textures.init(allocator);
	out.shared_tex_refs.init(allocator);
	defer catch free_baked_part(&out, allocator);

	if (out.tri.positions.len() == 0 || out.tri.indices.len() < 3) return BAKE_EMPTY_SCENE~;

	if (any_needs_bake)
	{
		// Compute MikkTSpace tangents before baking so normal-map synthesis and export share one TBN basis.
		mesh::compute_tangents(&out.tri);
	}
	build_part_lods(work_mesh, opts, &out.lods, allocator, with_tangents: any_needs_bake);

	if (!any_needs_bake)
	{
		foreach (&raw_mid : out.tri.tri_materials) *raw_mid = normalize_scene_mat(scene, *raw_mid);
		foreach (&lod : out.lods)
		{
			foreach (&raw_mid : lod.tri_materials) *raw_mid = normalize_scene_mat(scene, *raw_mid);
		}
		return out;
	}

	PartTransferSlice[1] single_slice_buf;
	PartTransferSlice[] transfer_slices = override_slices;
	if (transfer_slices.len == 0 && target_part_idx >= 0 && (sz)target_part_idx < scene.parts.len())
	{
		mesh::ScenePart* sp = scene.parts.get_ref(target_part_idx);
		if (sp.has_bake_source)
		{
			single_slice_buf[0] = {
				.scene = scene,
				.part_idx = target_part_idx,
				.part = sp,
				.work_mesh = work_mesh,
				.tri_start = 0,
				.tri_end = out.tri.indices.len() / 3,
			};
			transfer_slices = single_slice_buf[..];
		}
	}

	// Collect distinct materials in deterministic first-seen triangle order and normalize slot IDs.
	List {mesh::MatId} distinct;
	distinct.init(allocator);
	defer distinct.free();
	@pool()
	{
		bool[] seen_mat = alloc::new_array(tmem, bool, scene.materials.len());
		foreach (&raw_mid : out.tri.tri_materials)
		{
			mesh::MatId mid = normalize_scene_mat(scene, *raw_mid);
			*raw_mid = mid;
			if (!seen_mat[(sz)mid])
			{
				seen_mat[(sz)mid] = true;
				distinct.push(mid);
			}
		}
	};

	BakeGeomTarget geom_target = {
		.scene = scene,
		.local_mesh = work_mesh,
		.local_tri = &out.tri,
		.world_xform = world_xform,
		.has_world_xform = has_world_xform,
		.seam_source_mesh = src_mesh,
		.seam_spans = override_seam_spans,
		.allocator = allocator,
	};
	defer geom_target.free();
	mesh::TriMesh* src_uv_ptr = has_src_uv_tri ? &src_uv_tri : null;

	// Animated parts and prototypes (`occluder == null`) bake AO against their own local mesh only,
	// never baking frozen world shadows onto moving parts or replicated instances.
	SharedOccluder self_occ = {
		.scene = null,
		.ao_enabled = !opts.bake.disable_ao,
		.allocator = allocator,
	};
	defer self_occ.free();
	bool use_self_occ = is_animated || occluder == null;
	SharedOccluder* eff_occ = use_self_occ ? &self_occ : occluder;
	bool eff_has_occ_hash = use_self_occ ? false : has_occluder_hash;
	ulong eff_occ_hash = use_self_occ ? 0 : occluder_hash;

	if (opts.single_atlas && distinct.len() > 0)
	{
		BakedPbrTextures atlas_tex;
		if (!synthesize_atlas_for_materials(
			scene, distinct.array_view(), &geom_target, eff_occ,
			eff_has_occ_hash, eff_occ_hash, shaders, opts, cache,
			src_uv_ptr, transfer_slices, &atlas_tex, allocator)!)
		{
			return out;
		}
		mesh::MatId atlas_mid = distinct[0];
		foreach (&tm : out.tri.tri_materials) *tm = atlas_mid;
		foreach (&lod : out.lods)
		{
			foreach (&tm : lod.tri_materials) *tm = atlas_mid;
		}
		out.mat_ids.push(atlas_mid);
		out.textures.push(atlas_tex);
		out.single_atlas = distinct.len() > 1;
		return out;
	}

	if (per_material_atlas)
	{
		bake_one_mesh_per_material(
			scene, baked, &out, distinct.array_view(), &geom_target, eff_occ,
			eff_has_occ_hash, eff_occ_hash, shaders, opts, part_has_bake_source,
			tile_res, cache, src_uv_ptr, transfer_slices, allocator, auto_shared_mats)!;
	}
	else
	{
		bake_one_mesh_shared_uv(
			scene, baked, &out, distinct.array_view(), &geom_target, eff_occ,
			eff_has_occ_hash, eff_occ_hash, shaders, opts, part_has_bake_source,
			tile_res, cache, src_uv_ptr, transfer_slices, allocator, auto_shared_mats)!;
	}

	if (saved_pre_mesh && out.textures.len() > 0 && rigid_cache != null && baked != null
		&& work_mesh.uvs.len() == pre_mesh_copy.face_verts.len())
	{
		Vec2f[] uv_copy = alloc::new_array(allocator, Vec2f, work_mesh.uvs.len());
		for (sz i = 0; i < uv_copy.len; i++) uv_copy[i] = work_mesh.uvs[i];
		saved_pre_mesh = false;
		rigid_cache.push({
			.sig_hash = rigid_sig,
			.part_idx = baked.parts.len(),
			.has_explicit_uvs = !pre_mesh_copy.uvs_auto && mesh_has_valid_uvs(&pre_mesh_copy),
			.pre_mesh = pre_mesh_copy,
			.unwrapped_uvs = uv_copy,
		});
	}
	return out;
}

fn bool material_is_textured_or_procedural(
	mesh::MatId mid,
	HashMap {mesh::MatId, TexProgram}* shaders) @local
{
	if (shaders == null) return false;
	if (try sh = shaders.get_ref(mid))
	{
		return sh.is_procedural || sh.direct.enabled || sh.export_layers.len() > 0;
	}
	return false;
}

// Pack every visible part into one shared [0, 1]^2 UV atlas and synthesize a single shared
// PBR texture set while preserving each part's separate glTF node, pivot, collider, and LODs.
fn bool? bake_shared_scene_atlas(
	mesh::Scene* scene,
	BakedScene* baked,
	SharedOccluder* occ,
	bool has_occluder_hash,
	ulong occluder_hash,
	HashMap {mesh::MatId, TexProgram}* shaders,
	bool[] mat_opaque,
	SceneBakeOptions opts,
	double unwrap_angle,
	double unwrap_margin,
	BakeCache* cache,
	Allocator allocator) @local
{
	List {sz} part_indices;
	part_indices.init(allocator);
	defer part_indices.free();

	List {sz} collider_only_indices;
	collider_only_indices.init(allocator);
	defer collider_only_indices.free();

	List {mesh::PolyMesh} work_meshes;
	work_meshes.init(allocator);
	defer
	{
		foreach (&wm : work_meshes) wm.free();
		work_meshes.free();
	}

	foreach (part_idx, &part : scene.parts)
	{
		if (part.hidden) continue;
		if (part.mesh.collider_only)
		{
			if (!part.mesh.is_empty() || mesh_has_collider_proxy(&part.mesh))
			{
				collider_only_indices.push(part_idx);
			}
			continue;
		}
		if (part.mesh.verts.len() == 0 || part.mesh.faces.len() == 0) continue;
		mesh::PolyMesh wm = part.mesh.clone(allocator);
		if (opts.cull_hidden)
		{
			(void)mesh::cull_scene_part_contacts(
				scene,
				part_idx,
				&wm,
				mat_opaque_override: mat_opaque
			);
			if (wm.faces.len() == 0 || wm.verts.len() == 0)
			{
				wm.free();
				continue;
			}
		}
		foreach (&f : wm.faces) f.material = normalize_scene_mat(scene, f.material);
		part_indices.push(part_idx);
		work_meshes.push(wm);
	}

	if (work_meshes.len() == 0)
	{
		if (collider_only_indices.len() > 0) return false;
		return BAKE_EMPTY_SCENE~;
	}
	if (work_meshes.len() == 1) return false;

	bool any_src_uv = false;
	foreach (&wm : work_meshes)
	{
		if (mesh_uses_uv_images(scene, wm, shaders, opts, false))
		{
			any_src_uv = true;
			break;
		}
	}

	List {mesh::TriMesh} part_src_tris;
	part_src_tris.init(allocator);
	defer
	{
		foreach (&st : part_src_tris) st.free();
		part_src_tris.free();
	}
	if (any_src_uv)
	{
		Mat4d ident = kmath::mat4d_identity();
		foreach (&wm : work_meshes)
		{
			part_src_tris.push(build_src_uv_tri(scene, wm, shaders, opts, false, ident, allocator));
		}
	}

	bool has_textured = false;
	foreach (&wm : work_meshes)
	{
		foreach (&f : wm.faces)
		{
			if (material_is_textured_or_procedural(f.material, shaders))
			{
				has_textured = true;
				break;
			}
		}
		if (has_textured) break;
	}
	if (has_textured)
	{
		foreach (&wm : work_meshes)
		{
			foreach (&f : wm.faces)
			{
				if (f.uv_weight <= 0.0f && !material_is_textured_or_procedural(f.material, shaders))
				{
					f.uv_weight = 0.40f;
				}
			}
		}
	}

	@pool()
	{
		mesh::PolyMesh*[] ptrs = alloc::new_array(tmem, mesh::PolyMesh*, work_meshes.len());
		for (sz i = 0; i < work_meshes.len(); i++) ptrs[i] = work_meshes.get_ref(i);
		mesh::op_atlas_pack(ptrs, unwrap_angle, unwrap_margin)!;
	};

	mesh::PolyMesh combined_poly;
	combined_poly.init(allocator);
	defer combined_poly.free();
	combined_poly.smooth_shading = scene.default_smooth;
	combined_poly.smooth_angle_deg = scene.default_smooth_angle;
	combined_poly.pivot = { 0, 0, 0 };

	mesh::TriMesh combined_tri;
	combined_tri.init(allocator);
	defer combined_tri.free();

	mesh::TriMesh combined_src_tri;
	combined_src_tri.init(allocator);
	defer combined_src_tri.free();

	List {mesh::MatId} distinct;
	distinct.init(allocator);
	defer distinct.free();
	bool[] seen_mat = alloc::new_array(allocator, bool, scene.materials.len());
	defer alloc::free(allocator, seen_mat);

	List {PartTransferSlice} transfer_slices;
	transfer_slices.init(allocator);
	defer transfer_slices.free();

	List {SeamTriSpan} seam_spans;
	seam_spans.init(allocator);
	defer seam_spans.free();

	for (sz i = 0; i < work_meshes.len(); i++)
	{
		mesh::ScenePart* src_part = scene.parts.get_ref(part_indices[i]);
		mesh::PolyMesh* wm = work_meshes.get_ref(i);

		BakedPart bp = {
			.part_name = src_part.name.copy(allocator),
			.node_path = src_part.name.copy(allocator),
			.pivot = wm.pivot,
			.extras = wm.extras.clone(allocator),
			.world_xform = kmath::mat4d_identity(),
			.tri = wm.triangulate(allocator),
		};
		init_baked_part_collider(&bp, wm, allocator);
		bp.lods.init(allocator);
		bp.mat_ids.init(allocator);
		bp.textures.init(allocator);
		bp.shared_tex_refs.init(allocator);

		if (bp.tri.positions.len() == 0 || bp.tri.indices.len() < 3)
		{
			free_baked_part(&bp, allocator);
			continue;
		}

		mesh::compute_tangents(&bp.tri);
		build_part_lods(wm, opts, &bp.lods, allocator);

		combined_poly.append(wm);
		sz tri_start = combined_tri.indices.len() / 3;
		uint base_v = (uint)combined_tri.positions.len();
		Vec3f pivot_f = kmath::vec3d_to_f(bp.pivot);
		for (sz vi = 0; vi < bp.tri.positions.len(); vi++)
		{
			combined_tri.positions.push(bp.tri.positions[vi] + pivot_f);
			combined_tri.normals.push(bp.tri.normals[vi]);
			combined_tri.uvs.push(bp.tri.uvs[vi]);
			combined_tri.tangents.push(bp.tri.tangents[vi]);
		}
		foreach (idx : bp.tri.indices) combined_tri.indices.push(idx + base_v);
		sz tri_end = combined_tri.indices.len() / 3;
		seam_spans.push({
			.src_mesh = &src_part.mesh,
			.tri_start = tri_start,
			.tri_end = tri_end,
		});
		if (src_part.has_bake_source)
		{
			transfer_slices.push({
				.scene = scene,
				.part_idx = part_indices[i],
				.part = src_part,
				.work_mesh = wm,
				.tri_start = tri_start,
				.tri_end = tri_end,
			});
		}
		if (any_src_uv)
		{
			mesh::TriMesh* pst = part_src_tris.get_ref(i);
			uint src_base_v = (uint)combined_src_tri.positions.len();
			for (sz vi = 0; vi < pst.positions.len(); vi++)
			{
				combined_src_tri.positions.push(pst.positions[vi] + pivot_f);
				combined_src_tri.normals.push(pst.normals[vi]);
				combined_src_tri.uvs.push(pst.uvs[vi]);
				combined_src_tri.tangents.push(pst.tangents[vi]);
			}
			foreach (idx : pst.indices) combined_src_tri.indices.push(idx + src_base_v);
		}
		foreach (&raw_mid : bp.tri.tri_materials)
		{
			mesh::MatId mid = normalize_scene_mat(scene, *raw_mid);
			*raw_mid = mid;
			combined_tri.tri_materials.push(mid);
			if (!seen_mat[(sz)mid])
			{
				seen_mat[(sz)mid] = true;
				distinct.push(mid);
			}
		}

		sz slot = baked.parts.len();
		baked.part_map[bp.part_name] = slot;
		baked.parts.push(bp);
	}

	if (baked.parts.len() == 0 || distinct.len() == 0) return BAKE_EMPTY_SCENE~;

	BakeGeomTarget shared_target = {
		.scene = scene,
		.local_mesh = &combined_poly,
		.local_tri = &combined_tri,
		.world_xform = kmath::mat4d_identity(),
		.seam_spans = seam_spans.array_view(),
		.allocator = allocator,
	};
	BakedPbrTextures atlas_tex;
	if (!synthesize_atlas_for_materials(
		scene, distinct.array_view(), &shared_target, occ,
		has_occluder_hash, occluder_hash, shaders, opts, cache,
		any_src_uv ? &combined_src_tri : null, transfer_slices.array_view(), &atlas_tex, allocator)!)
	{
		return true;
	}

	mesh::MatId atlas_mid = distinct[0];
	foreach (&bp : baked.parts)
	{
		bp.single_atlas = true;
		foreach (&tm : bp.tri.tri_materials) *tm = atlas_mid;
		foreach (&lod : bp.lods)
		{
			foreach (&tm : lod.tri_materials) *tm = atlas_mid;
		}
	}
	baked.shared_atlas = atlas_tex;
	baked.shared_atlas_mat = atlas_mid;
	baked.has_shared_atlas = true;
	foreach (cidx : collider_only_indices)
	{
		mesh::ScenePart* sp = scene.parts.get_ref(cidx);
		BakedPart cbp = {
			.part_name = sp.name.copy(allocator),
			.node_path = sp.name.copy(allocator),
			.pivot = sp.mesh.pivot,
			.extras = sp.mesh.extras.clone(allocator),
			.world_xform = kmath::mat4d_identity(),
			.tri = sp.mesh.triangulate(allocator),
		};
		cbp.lods.init(allocator);
		cbp.mat_ids.init(allocator);
		cbp.textures.init(allocator);
		cbp.shared_tex_refs.init(allocator);
		init_baked_part_collider(&cbp, &sp.mesh, allocator);
		sz slot = baked.parts.len();
		baked.part_map[cbp.part_name] = slot;
		baked.parts.push(cbp);
	}
	return true;
}

fn void count_group_visible_meshes_ex(
	mesh::Scene* scene,
	String path_prefix,
	String leaf_name,
	mesh::SceneGroup* grp,
	bool ancestor_animated,
	sz* total_out,
	sz* static_out) @local => @pool()
{
	bool cur_animated = ancestor_animated || grp.has_animations() || scene.has_node_animation_at(path_prefix, leaf_name);
	foreach (&c : grp.children)
	{
		String child_path = string::tformat("%s/%s", path_prefix, c.name);
		switch (c.kind)
		{
			case MESH:
				if (!c.mesh.collider_only && c.mesh.verts.len() > 0 && c.mesh.faces.len() > 0)
				{
					(*total_out)++;
					if (!cur_animated && !c.mesh.has_animations() && !scene.has_node_animation_at(child_path, c.name))
					{
						(*static_out)++;
					}
				}
			case GROUP:
				if (c.group != null)
				{
					count_group_visible_meshes_ex(scene, child_path, c.name, c.group, cur_animated, total_out, static_out);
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

fn void append_group_meshes_world(
	mesh::PolyMesh* merged,
	mesh::SceneGroup* grp,
	Mat4d parent_xform,
	sz* merged_count,
	Allocator allocator,
	sz* tri_cursor = null,
	List {SeamTriSpan}* seam_spans = null) @local
{
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	bool has_xform = !cur.is_identity();
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (c.mesh.collider_only || c.mesh.verts.len() == 0 || c.mesh.faces.len() == 0) continue;
				if (has_xform)
				{
					mesh::PolyMesh tmp = c.mesh.clone(allocator);
					defer tmp.free();
					tmp.transform(cur);
					merged.append(&tmp);
				}
				else
				{
					merged.append(&c.mesh);
				}
				if (tri_cursor != null)
				{
					sz tcount = c.mesh.tri_count();
					if (seam_spans != null)
					{
						seam_spans.push({
							.src_mesh = &c.mesh,
							.tri_start = *tri_cursor,
							.tri_end = *tri_cursor + tcount,
						});
					}
					*tri_cursor += tcount;
				}
				(*merged_count)++;
			case GROUP:
				if (c.group != null)
				{
					append_group_meshes_world(merged, c.group, cur, merged_count, allocator, tri_cursor, seam_spans);
				}
			case INSTANCES:
				// Instanced children are preserved separately or flattened by `merge_all`, not merged into one PolyMesh.
				break;
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

struct ProtoBuildCtx @local
{
	mesh::Scene* scene;
	BakedScene* baked;
	HashMap {mesh::MatId, TexProgram}* shaders;
	bool[] mat_opaque;
	SceneBakeOptions opts;
	double unwrap_angle;
	double unwrap_margin;
	BakeCache* cache;
	Allocator allocator;
	bool direct_only;
}

fn ProtoBuildCtx make_proto_ctx(
	mesh::Scene* scene,
	BakedScene* baked,
	HashMap {mesh::MatId, TexProgram}* shaders,
	bool[] mat_opaque,
	SceneBakeOptions opts,
	double unwrap_angle,
	double unwrap_margin,
	BakeCache* cache,
	Allocator allocator,
	bool direct_only) @local
{
	SceneBakeOptions proto_opts = opts;
	// Prototypes never run cross-part contact culling against world-origin scene peers.
	proto_opts.cull_hidden = false;
	return {
		.scene = scene,
		.baked = baked,
		.shaders = shaders,
		.mat_opaque = mat_opaque,
		.opts = proto_opts,
		.unwrap_angle = unwrap_angle,
		.unwrap_margin = unwrap_margin,
		.cache = cache,
		.allocator = allocator,
		.direct_only = direct_only,
	};
}

fn void mat4d_decompose_trs(Mat4d mat, Vec3d* out_t, Vec4d* out_q, Vec3d* out_s) @local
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

fn BakedPart? build_proto_leaf_part(
	ProtoBuildCtx* ctx,
	String part_name,
	String node_path,
	mesh::PolyMesh* src_mesh) @local
{
	BakedPart bp;
	if (ctx.direct_only)
	{
		bp = build_direct_part(
			ctx.scene,
			ctx.baked,
			-1,
			part_name,
			src_mesh,
			ctx.shaders,
			ctx.mat_opaque,
			ctx.opts,
			ctx.allocator,
			world_xform: kmath::mat4d_identity(),
			is_group_child: false,
			node_path: node_path)!;
	}
	else
	{
		bp = bake_one_mesh(
			ctx.scene,
			ctx.baked,
			-1,
			part_name,
			src_mesh,
			null,
			false,
			0,
			ctx.shaders,
			ctx.mat_opaque,
			ctx.opts,
			ctx.unwrap_angle,
			ctx.unwrap_margin,
			ctx.cache,
			ctx.allocator,
			world_xform: kmath::mat4d_identity(),
			is_group_child: false,
			node_path: node_path,
			is_animated: false)!;
	}
	bp.is_proto_leaf = true;
	return bp;
}

fn void? bake_transformed_proto_leaf(
	ProtoBuildCtx* ctx,
	String proto_label,
	String leaf_rel,
	mesh::PolyMesh* src,
	Mat4d xform,
	List {BakedProtoLeaf}* out_leaves) @local => @pool()
{
	if (src == null || src.verts.len() == 0 || src.faces.len() == 0) return;
	mesh::PolyMesh work = src.clone(ctx.allocator);
	defer work.free();
	if (!xform.is_identity()) work.transform(xform);
	// Keep every GROUP leaf directly in prototype group space with zero pivot so all sibling
	// leaves share the exact same instance transform accessors without per-leaf offset.
	work.pivot = { 0.0, 0.0, 0.0 };
	String leaf_part_name = string::tformat("%s/%s", proto_label, leaf_rel);
	BakedPart? bp = build_proto_leaf_part(ctx, leaf_part_name, leaf_part_name, &work);
	if (catch err = bp)
	{
		if (err == BAKE_EMPTY_SCENE) return;
		return err~;
	}
	sz part_slot = ctx.baked.parts.len();
	ctx.baked.parts.push(bp);
	out_leaves.push({
		.name = leaf_rel.copy(ctx.allocator),
		.part_idx = part_slot,
	});
}

fn void? collect_proto_group_leaves(
	ProtoBuildCtx* ctx,
	String proto_label,
	mesh::SceneGroup* grp,
	Mat4d parent_xform,
	String rel_prefix,
	int depth,
	List {BakedProtoLeaf}* out_leaves) @local => @pool()
{
	Mat4d cur_xform = parent_xform.mul(grp.local_matrix());
	foreach (&c : grp.children)
	{
		String child_rel = rel_prefix.len > 0 ? string::tformat("%s/%s", rel_prefix, c.name) : c.name;
		switch (c.kind)
		{
			case MESH:
				bake_transformed_proto_leaf(ctx, proto_label, child_rel, &c.mesh, cur_xform, out_leaves)!;
			case GROUP:
				if (c.group != null)
				{
					collect_proto_group_leaves(ctx, proto_label, c.group, cur_xform, child_rel, depth, out_leaves)!;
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
							bake_transformed_proto_leaf(
								ctx, proto_label, inst_rel, &sub_res.mesh, inst_xform, out_leaves)!;
						case GROUP:
							collect_proto_group_leaves(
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

fn sz? ensure_baked_prototype(ProtoBuildCtx* ctx, mesh::ProtoId proto_id) @local => @pool()
{
	if (proto_id == mesh::INVALID_PROTO || (ulong)proto_id >= (ulong)ctx.scene.prototypes.len()) return -1;
	foreach (i, &existing : ctx.baked.prototypes)
	{
		if (existing.proto_id == proto_id) return (sz)i;
	}

	mesh::ScenePrototype* src_proto = ctx.scene.prototypes.get_ref((sz)proto_id);
	String proto_label = src_proto.name.len > 0
		? src_proto.name
		: string::tformat("proto_%d", (uint)proto_id);

	BakedPrototype bproto = {
		.proto_id = proto_id,
		.kind = src_proto.kind,
		.name = src_proto.name.len > 0 ? src_proto.name.copy(ctx.allocator) : "",
		.external_uri = (src_proto.kind == EXTERNAL && src_proto.external_uri.len > 0)
			? src_proto.external_uri.copy(ctx.allocator)
			: "",
	};
	bproto.leaves.init(ctx.allocator);
	defer catch free_baked_prototype(&bproto, ctx.allocator);

	switch (src_proto.kind)
	{
		case MESH:
			if (src_proto.mesh.verts.len() == 0 || src_proto.mesh.faces.len() == 0)
			{
				free_baked_prototype(&bproto, ctx.allocator);
				return -1;
			}
			BakedPart? bp = build_proto_leaf_part(ctx, proto_label, proto_label, &src_proto.mesh);
			if (catch err = bp)
			{
				if (err == BAKE_EMPTY_SCENE)
				{
					free_baked_prototype(&bproto, ctx.allocator);
					return -1;
				}
				return err~;
			}
			sz part_slot = ctx.baked.parts.len();
			ctx.baked.parts.push(bp);
			bproto.leaves.push({
				.name = "",
				.part_idx = part_slot,
			});
		case GROUP:
			collect_proto_group_leaves(
				ctx, proto_label, &src_proto.group, kmath::mat4d_identity(), "", 0, &bproto.leaves)!;
			if (bproto.leaves.len() == 0)
			{
				free_baked_prototype(&bproto, ctx.allocator);
				return -1;
			}
		case EXTERNAL:
			if (src_proto.external_uri.len == 0)
			{
				free_baked_prototype(&bproto, ctx.allocator);
				return -1;
			}
			if (src_proto.has_preview)
			{
				if (src_proto.preview_kind == GROUP)
				{
					collect_proto_group_leaves(
						ctx, proto_label, &src_proto.group, kmath::mat4d_identity(), "", 0, &bproto.leaves)!;
				}
				else if (src_proto.mesh.verts.len() > 0 && src_proto.mesh.faces.len() > 0)
				{
					BakedPart? bp = build_proto_leaf_part(ctx, proto_label, proto_label, &src_proto.mesh);
					if (catch err = bp)
					{
						if (err != BAKE_EMPTY_SCENE) return err~;
					}
					else
					{
						sz part_slot = ctx.baked.parts.len();
						ctx.baked.parts.push(bp);
						bproto.leaves.push({ .name = "", .part_idx = part_slot });
					}
				}
			}
	}

	sz proto_slot = ctx.baked.prototypes.len();
	ctx.baked.prototypes.push(bproto);
	return proto_slot;
}

fn sz? emit_baked_instance_set(
	ProtoBuildCtx* ctx,
	String name,
	String node_path,
	mesh::SceneInstanceSet* src_inst,
	bool is_group_child,
	bool register_root = false,
	Mat4d ancestor_xform = kmath::mat4d_identity()) @local
{
	if (src_inst == null || src_inst.transforms.len() == 0) return -1;
	sz proto_idx = ensure_baked_prototype(ctx, src_inst.proto_id)!;
	if (proto_idx < 0) return -1;

	Vec3d tr_t = src_inst.translation;
	Vec4d tr_r = src_inst.rotation;
	Vec3d tr_s = src_inst.scale;
	if (!ancestor_xform.is_identity())
	{
		Mat4d combined = ancestor_xform.mul(src_inst.local_matrix());
		mat4d_decompose_trs(combined, &tr_t, &tr_r, &tr_s);
	}

	BakedInstanceSet binst = {
		.name = name.copy(ctx.allocator),
		.node_path = node_path.copy(ctx.allocator),
		.proto_idx = proto_idx,
		.translation = tr_t,
		.rotation = tr_r,
		.scale = tr_s,
		.extras = src_inst.extras.clone(ctx.allocator),
		.is_group_child = is_group_child,
	};
	binst.transforms.init(ctx.allocator, src_inst.transforms.len());
	binst.transforms.push_all(src_inst.transforms.array_view());

	sz islot = ctx.baked.instances.len();
	ctx.baked.instances.push(binst);
	if (register_root && !ctx.baked.instance_map.has_key(binst.name))
	{
		ctx.baked.instance_map[binst.name] = islot;
	}
	return islot;
}

fn void? collect_merged_group_instances(
	ProtoBuildCtx* ctx,
	String grp_path,
	mesh::SceneGroup* grp,
	Mat4d parent_xform) @local => @pool()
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
					collect_merged_group_instances(ctx, child_path, c.group, cur)!;
				}
			case INSTANCES:
				(void)emit_baked_instance_set(
					ctx,
					child_path,
					child_path,
					c.inst,
					is_group_child: false,
					register_root: true,
					ancestor_xform: cur)!;
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn BakedGroup? bake_group_rec(
	mesh::Scene* scene,
	BakedScene* baked,
	ProtoBuildCtx* pctx,
	String group_name,
	mesh::SceneGroup* grp,
	Mat4d parent_xform,
	SharedOccluder* occ,
	bool has_occluder_hash,
	ulong occluder_hash,
	HashMap {mesh::MatId, TexProgram}* shaders,
	bool[] mat_opaque,
	SceneBakeOptions opts,
	double unwrap_angle,
	double unwrap_margin,
	BakeCache* cache,
	Allocator allocator,
	String parent_path = "",
	bool ancestor_animated = false,
	bool[] auto_shared_mats = {}) @local => @pool()
{
	String grp_path = parent_path.len > 0 ? string::tformat("%s/%s", parent_path, group_name) : group_name;
	bool cur_animated = ancestor_animated || grp.has_animations() || scene.has_node_animation_at(grp_path, group_name);
	Mat4d cur_xform = parent_xform.mul(grp.local_matrix());
	BakedGroup out = {
		.name = group_name.copy(allocator),
		.node_path = grp_path.copy(allocator),
		.translation = grp.translation,
		.rotation = grp.rotation,
		.scale = grp.scale,
		.extras = grp.extras.clone(allocator),
	};
	init_baked_group_collider(&out, grp, allocator);
	out.children.init(allocator, grp.children.len());
	defer catch free_baked_group(&out, allocator);

	foreach (&c : grp.children)
	{
		String child_path = string::tformat("%s/%s", grp_path, c.name);
		switch (c.kind)
		{
			case MESH:
				if ((c.mesh.verts.len() == 0 || c.mesh.faces.len() == 0)
					&& !(c.mesh.collider_only && mesh_has_collider_proxy(&c.mesh))) continue;
				bool mesh_animated = cur_animated || c.mesh.has_animations() || scene.has_node_animation_at(child_path, c.name);
				BakedPart? bp = bake_one_mesh(
					scene,
					baked,
					-1,
					c.name,
					&c.mesh,
					occ,
					has_occluder_hash,
					occluder_hash,
					shaders,
					mat_opaque,
					opts,
					unwrap_angle,
					unwrap_margin,
					cache,
					allocator,
					world_xform: cur_xform,
					is_group_child: true,
					node_path: child_path,
					is_animated: mesh_animated,
					auto_shared_mats: auto_shared_mats
				);
				if (catch err = bp)
				{
					if (err == BAKE_EMPTY_SCENE) continue;
					return err~;
				}
				sz slot = baked.parts.len();
				bp.part_index = slot;
				baked.parts.push(bp);
				out.children.push({
					.name = c.name.copy(allocator),
					.kind = MESH,
					.part_idx = slot,
					.inst_idx = -1,
				});
			case GROUP:
				if (c.group == null) continue;
				BakedGroup sub = bake_group_rec(
					scene,
					baked,
					pctx,
					c.name,
					c.group,
					cur_xform,
					occ,
					has_occluder_hash,
					occluder_hash,
					shaders,
					mat_opaque,
					opts,
					unwrap_angle,
					unwrap_margin,
					cache,
					allocator,
					parent_path: grp_path,
					ancestor_animated: cur_animated,
					auto_shared_mats: auto_shared_mats)!;
				BakedGroup* heap_sub = alloc::new(allocator, BakedGroup);
				*heap_sub = sub;
				out.children.push({
					.name = c.name.copy(allocator),
					.kind = GROUP,
					.part_idx = -1,
					.group = heap_sub,
					.inst_idx = -1,
				});
			case INSTANCES:
				sz islot = emit_baked_instance_set(
					pctx,
					c.name,
					child_path,
					c.inst,
					is_group_child: true)!;
				if (islot < 0) continue;
				out.children.push({
					.name = c.name.copy(allocator),
					.kind = INSTANCES,
					.part_idx = -1,
					.inst_idx = islot,
				});
			case LIGHT:
				if (c.light == null) continue;
				mesh::SceneLight* heap_light = alloc::new(allocator, mesh::SceneLight);
				*heap_light = c.light.clone(allocator);
				out.children.push({
					.name = c.name.copy(allocator),
					.kind = LIGHT,
					.part_idx = -1,
					.inst_idx = -1,
					.light = heap_light,
				});
			case CAMERA:
				if (c.camera == null) continue;
				mesh::SceneCamera* heap_cam = alloc::new(allocator, mesh::SceneCamera);
				*heap_cam = c.camera.clone(allocator);
				out.children.push({
					.name = c.name.copy(allocator),
					.kind = CAMERA,
					.part_idx = -1,
					.inst_idx = -1,
					.camera = heap_cam,
				});
			case SOCKET:
				if (c.socket == null) continue;
				mesh::SceneSocket* heap_sock = alloc::new(allocator, mesh::SceneSocket);
				*heap_sock = c.socket.clone(allocator);
				out.children.push({
					.name = c.name.copy(allocator),
					.kind = SOCKET,
					.part_idx = -1,
					.inst_idx = -1,
					.socket = heap_sock,
				});
		}
	}
	return out;
}

fn void? bake_scene_named_target(
	mesh::Scene* scene,
	BakedScene* baked,
	bool has_occluder_hash,
	ulong occluder_hash,
	HashMap {mesh::MatId, TexProgram}* shaders,
	bool[] mat_opaque,
	SceneBakeOptions opts,
	double unwrap_angle,
	double unwrap_margin,
	BakeCache* cache,
	Allocator allocator) @local
{
	SharedOccluder occ = {
		.scene = scene,
		.ao_enabled = !opts.bake.disable_ao,
		.allocator = allocator,
	};
	defer occ.free();
	ProtoBuildCtx pctx = make_proto_ctx(
		scene, baked, shaders, mat_opaque, opts, unwrap_angle, unwrap_margin, cache, allocator, direct_only: false);

	if (try idx = scene.part_map[opts.part_name])
	{
		mesh::ScenePart* part = scene.parts.get_ref(idx);
		if ((part.mesh.verts.len() == 0 || part.mesh.faces.len() == 0)
			&& !(part.mesh.collider_only && mesh_has_collider_proxy(&part.mesh))) return BAKE_EMPTY_SCENE~;

		BakedPart bp = bake_one_mesh(
			scene,
			baked,
			idx,
			part.name,
			&part.mesh,
			&occ,
			has_occluder_hash,
			occluder_hash,
			shaders,
			mat_opaque,
			opts,
			unwrap_angle,
			unwrap_margin,
			cache,
			allocator,
			node_path: part.name,
			is_animated: is_root_part_animated(scene, part))!;
		baked.part_map[bp.part_name] = 0;
		baked.parts.push(bp);
		return;
	}
	if (try gidx = scene.group_map[opts.part_name])
	{
		mesh::SceneNamedGroup* grp = scene.groups.get_ref(gidx);
		BakedGroup bg = bake_group_rec(
			scene,
			baked,
			&pctx,
			grp.name,
			&grp.group,
			kmath::mat4d_identity(),
			&occ,
			has_occluder_hash,
			occluder_hash,
			shaders,
			mat_opaque,
			opts,
			unwrap_angle,
			unwrap_margin,
			cache,
			allocator)!;
		baked.group_map[bg.name] = 0;
		baked.groups.push(bg);
		if (baked.parts.len() == 0 && baked.instances.len() == 0) return BAKE_EMPTY_SCENE~;
		return;
	}
	if (try iidx = scene.instance_map[opts.part_name])
	{
		mesh::SceneNamedInstanceSet* ni = scene.instances.get_ref(iidx);
		sz islot = emit_baked_instance_set(
			&pctx,
			ni.name,
			ni.name,
			&ni.inst,
			is_group_child: false,
			register_root: true)!;
		if (islot < 0) return BAKE_EMPTY_SCENE~;
		return;
	}
	return BAKE_PART_NOT_FOUND~;
}

fn void? bake_scene_merged(
	mesh::Scene* scene,
	BakedScene* baked,
	bool any_uses_thickness,
	bool any_uses_seams,
	ulong occluder_hash,
	HashMap {mesh::MatId, TexProgram}* shaders,
	bool[] mat_opaque,
	SceneBakeOptions opts,
	double unwrap_angle,
	double unwrap_margin,
	BakeCache* cache,
	Allocator allocator) @local
{
	mesh::PolyMesh merged;
	merged.init(allocator);
	defer merged.free();
	merged.smooth_shading = scene.default_smooth;
	merged.smooth_angle_deg = scene.default_smooth_angle;
	merged.pivot = { 0, 0, 0 };

	bool any_merge_transfer = scene.has_bake_sources();
	List {mesh::PolyMesh} merge_work_meshes;
	merge_work_meshes.init(allocator);
	defer
	{
		foreach (&wm : merge_work_meshes) wm.free();
		merge_work_meshes.free();
	}
	List {PartTransferSlice} merge_slices;
	merge_slices.init(allocator);
	defer merge_slices.free();
	List {SeamTriSpan} merge_seam_spans;
	merge_seam_spans.init(allocator);
	defer merge_seam_spans.free();
	List {sz} merge_work_idxs;
	merge_work_idxs.init(allocator);
	defer merge_work_idxs.free();

	sz merged_count = 0;
	sz tri_cursor = 0;
	foreach (part_idx, &part : scene.parts)
	{
		if (part.hidden) continue;
		if (part.mesh.collider_only || part.mesh.verts.len() == 0 || part.mesh.faces.len() == 0) continue;

		if (any_merge_transfer)
		{
			mesh::PolyMesh wm = part.mesh.clone(allocator);
			if (opts.cull_hidden)
			{
				(void)mesh::cull_scene_part_contacts(
					scene,
					part_idx,
					&wm,
					mat_opaque_override: mat_opaque
				);
				if (wm.faces.len() == 0 || wm.verts.len() == 0)
				{
					wm.free();
					continue;
				}
			}
			merged.append(&wm);
			sz part_tris = wm.tri_count();
			if (any_uses_seams)
			{
				merge_seam_spans.push({
					.src_mesh = &part.mesh,
					.tri_start = tri_cursor,
					.tri_end = tri_cursor + part_tris,
				});
			}
			sz wm_slot = merge_work_meshes.len();
			merge_work_meshes.push(wm);
			if (part.has_bake_source)
			{
				merge_work_idxs.push(wm_slot);
				merge_slices.push({
					.scene = scene,
					.part_idx = part_idx,
					.part = part,
					.tri_start = tri_cursor,
					.tri_end = tri_cursor + part_tris,
				});
			}
			tri_cursor += part_tris;
		}
		else
		{
			merged.append(&part.mesh);
			if (any_uses_seams)
			{
				sz part_tris = part.mesh.tri_count();
				merge_seam_spans.push({
					.src_mesh = &part.mesh,
					.tri_start = tri_cursor,
					.tri_end = tri_cursor + part_tris,
				});
				tri_cursor += part_tris;
			}
		}
		merged_count++;
	}
	for (sz si = 0; si < merge_slices.len(); si++)
	{
		merge_slices[si].work_mesh = merge_work_meshes.get_ref(merge_work_idxs[si]);
	}
	Mat4d ident = kmath::mat4d_identity();
	foreach (&grp : scene.groups)
	{
		if (grp.hidden) continue;
		append_group_meshes_world(
			&merged,
			&grp.group,
			ident,
			&merged_count,
			allocator,
			any_uses_seams ? &tri_cursor : null,
			any_uses_seams ? &merge_seam_spans : null);
	}

	if (merged_count > 0 && merged.faces.len() > 0)
	{
		// Keep the original unculled scene as AO/thickness/seam occluder when `cull_hidden` or seams need per-part identity.
		SharedOccluder occ = {
			.scene = (opts.cull_hidden || any_uses_seams) ? scene : null,
			.ao_enabled = !opts.bake.disable_ao,
			.include_animated = true,
			.allocator = allocator,
		};
		defer occ.free();

		SceneBakeOptions merge_opts = opts;
		if (any_merge_transfer && opts.cull_hidden) merge_opts.cull_hidden = false;
		bool merge_occ_hash = opts.cull_hidden && (!opts.bake.disable_ao || any_uses_thickness || any_uses_seams);
		ulong merge_hash = merge_occ_hash ? compute_occluder_scene_hash(scene, include_animated: true) : 0;
		BakedPart? bp = bake_one_mesh(
			scene,
			baked,
			-1,
			"merged",
			&merged,
			&occ,
			merge_occ_hash,
			merge_hash,
			shaders,
			mat_opaque,
			merge_opts,
			unwrap_angle,
			unwrap_margin,
			cache,
			allocator,
			override_slices: merge_slices.array_view(),
			node_path: "merged",
			override_seam_spans: merge_seam_spans.array_view());
		if (catch err = bp)
		{
			if (err != BAKE_EMPTY_SCENE) return err~;
		}
		else
		{
			baked.merged = true;
			baked.part_map[bp.part_name] = 0;
			baked.parts.push(bp);
		}
	}

	// Preserve visible instanced sets alongside the merged non-instanced mesh so Wave 3A
	// exports both and instanced-only scenes do not fail `--merge` with BAKE_EMPTY_SCENE.
	ProtoBuildCtx pctx = make_proto_ctx(
		scene, baked, shaders, mat_opaque, opts, unwrap_angle, unwrap_margin, cache, allocator, direct_only: false);
	foreach (&ni : scene.instances)
	{
		if (ni.hidden) continue;
		(void)emit_baked_instance_set(
			&pctx,
			ni.name,
			ni.name,
			&ni.inst,
			is_group_child: false,
			register_root: true)!;
	}
	foreach (&grp : scene.groups)
	{
		if (grp.hidden) continue;
		collect_merged_group_instances(&pctx, grp.name, &grp.group, ident)!;
	}

	if (baked.parts.len() == 0 && baked.instances.len() == 0) return BAKE_EMPTY_SCENE~;
}

<*
 Unwrap (when needed), bake 3D geometry maps (with optional cache reuse), and synthesize
 per-material PBR textures for visible parts and hierarchical groups of `scene`.

 @param [&in] scene : "Source scene containing geometry and materials"
 @param [in] shaders : "Optional map from `MatId` to compiled procedural `TexProgram`"
 @param opts : "Bake, synthesis, unwrap, filtering, merge, and override options"
 @param [inout] cache : "Optional initialized `BakeCache` for reusing geometry maps across shader tweaks"
 @param [&inout] allocator : "Owner allocator for the returned `BakedScene`"
 @require scene.materials.len() > 0 : "Scene must be initialized"

 @return "Owned `BakedScene`; release with `BakedScene.free()`"
 @return? BAKE_EMPTY_SCENE, BAKE_PART_NOT_FOUND, BAKE_MATERIAL_NOT_FOUND, BAKE_INVALID_ARGS, BAKE_NO_UVS, mesh::INVALID_UV_ARGS, mesh::UV_UNWRAP_FAILED
*>
fn BakedScene? bake_scene(
	mesh::Scene* scene,
	HashMap {mesh::MatId, TexProgram}* shaders = null,
	SceneBakeOptions opts = {},
	BakeCache* cache = null,
	Allocator allocator = mem)
{
	if (cache != null && cache.allocator == null) return BAKE_INVALID_ARGS~;
	if (!math::is_finite(opts.unwrap_angle_deg) || !math::is_finite(opts.unwrap_margin))
	{
		return BAKE_INVALID_ARGS~;
	}
	validate_lod_options(opts)!;
	foreach (mname : opts.bake_materials)
	{
		if (!scene.mat_map.has_key(mname)) return BAKE_MATERIAL_NOT_FOUND~;
	}

	uint bake_res = resolve_res(opts.bake.res);
	double auto_margin = math::clamp(AUTO_GUTTER_TEXELS / (double)bake_res, AUTO_MARGIN_MIN, AUTO_MARGIN_MAX);
	double unwrap_angle = opts.unwrap_angle_deg > 0.0 ? opts.unwrap_angle_deg : DEFAULT_UNWRAP_ANGLE_DEG;
	double unwrap_margin = opts.unwrap_margin > 0.0 ? opts.unwrap_margin : auto_margin;

	BakedScene baked;
	baked.init(allocator);
	baked.culled = opts.cull_hidden;
	baked.single_atlas = opts.single_atlas;
	defer catch baked.free();

	bool[] mat_opaque = opts.cull_hidden ? build_bake_opaque_mask(scene, shaders, opts, allocator) : {};
	defer if (mat_opaque.len > 0) alloc::free(allocator, mat_opaque);

	sz visible_non_empty = 0;
	sz static_visible_non_empty = 0;
	foreach (&part : scene.parts)
	{
		if (!part.hidden && !part.mesh.collider_only && part.mesh.verts.len() > 0 && part.mesh.faces.len() > 0)
		{
			visible_non_empty++;
			if (!is_root_part_animated(scene, part)) static_visible_non_empty++;
		}
	}
	foreach (&grp : scene.groups)
	{
		if (!grp.hidden)
		{
			count_group_visible_meshes_ex(
				scene, grp.name, grp.name, &grp.group, false, &visible_non_empty, &static_visible_non_empty);
		}
	}

	bool any_uses_thickness = opts.bake.bake_thickness
		|| (opts.override_shader != null && opts.override_shader.uses_thickness);
	bool any_uses_seams = opts.bake.bake_seams
		|| (opts.override_shader != null && opts.override_shader.uses_seams);
	if ((!any_uses_thickness || !any_uses_seams) && shaders != null)
	{
		shaders.@each_entry(; entry)
		{
			if (entry.value.uses_thickness) any_uses_thickness = true;
			if (entry.value.uses_seams) any_uses_seams = true;
		};
	}

	bool any_non_tileable_bake = scene_needs_non_tileable_bake(scene, shaders, opts);
	bool has_occluder_hash = any_non_tileable_bake
		&& (static_visible_non_empty > 1 || opts.cull_hidden)
		&& (!opts.bake.disable_ao || any_uses_thickness || any_uses_seams);
	ulong occluder_hash = has_occluder_hash ? compute_occluder_scene_hash(scene) : 0;

	if (opts.part_name.len > 0)
	{
		bake_scene_named_target(
			scene, &baked, has_occluder_hash, occluder_hash, shaders, mat_opaque,
			opts, unwrap_angle, unwrap_margin, cache, allocator)!;
		return baked;
	}

	if (opts.merge_all)
	{
		bake_scene_merged(
			scene, &baked, any_uses_thickness, any_uses_seams, occluder_hash, shaders, mat_opaque,
			opts, unwrap_angle, unwrap_margin, cache, allocator)!;
		return baked;
	}

	SharedOccluder occ = {
		.scene = scene,
		.ao_enabled = !opts.bake.disable_ao,
		.allocator = allocator,
	};
	defer occ.free();

	if (opts.single_atlas && visible_non_empty > 1 && scene.groups.len() == 0 && scene.instances.len() == 0)
	{
		if (bake_shared_scene_atlas(
			scene,
			&baked,
			&occ,
			has_occluder_hash,
			occluder_hash,
			shaders,
			mat_opaque,
			opts,
			unwrap_angle,
			unwrap_margin,
			cache,
			allocator)!)
		{
			return baked;
		}
	}

	ProtoBuildCtx pctx = make_proto_ctx(
		scene, &baked, shaders, mat_opaque, opts, unwrap_angle, unwrap_margin, cache, allocator, direct_only: false);

	bool[] auto_shared_mats = compute_auto_shared_mats(scene, shaders, opts, allocator);
	defer if (auto_shared_mats.len > 0) alloc::free(allocator, auto_shared_mats);

	List {RigidBakeEntry} rigid_cache;
	rigid_cache.init(allocator);
	defer
	{
		foreach (&re : rigid_cache) re.free(allocator);
		rigid_cache.free();
	}

	foreach (part_idx, &part : scene.parts)
	{
		if (part.hidden) continue;
		if ((part.mesh.verts.len() == 0 || part.mesh.faces.len() == 0)
			&& !(part.mesh.collider_only && mesh_has_collider_proxy(&part.mesh))) continue;

		BakedPart? bp = bake_one_mesh(
			scene,
			&baked,
			part_idx,
			part.name,
			&part.mesh,
			&occ,
			has_occluder_hash,
			occluder_hash,
			shaders,
			mat_opaque,
			opts,
			unwrap_angle,
			unwrap_margin,
			cache,
			allocator,
			node_path: part.name,
			is_animated: is_root_part_animated(scene, part),
			auto_shared_mats: auto_shared_mats,
			rigid_cache: &rigid_cache);
		if (catch err = bp)
		{
			if (err == BAKE_EMPTY_SCENE) continue;
			return err~;
		}
		sz slot = baked.parts.len();
		bp.part_index = slot;
		baked.part_map[bp.part_name] = slot;
		baked.parts.push(bp);
	}

	Mat4d ident = kmath::mat4d_identity();
	foreach (&grp : scene.groups)
	{
		if (grp.hidden) continue;
		BakedGroup bg = bake_group_rec(
			scene,
			&baked,
			&pctx,
			grp.name,
			&grp.group,
			ident,
			&occ,
			has_occluder_hash,
			occluder_hash,
			shaders,
			mat_opaque,
			opts,
			unwrap_angle,
			unwrap_margin,
			cache,
			allocator,
			auto_shared_mats: auto_shared_mats)!;
		sz gslot = baked.groups.len();
		baked.group_map[bg.name] = gslot;
		baked.groups.push(bg);
	}

	foreach (&ni : scene.instances)
	{
		if (ni.hidden) continue;
		(void)emit_baked_instance_set(
			&pctx,
			ni.name,
			ni.name,
			&ni.inst,
			is_group_child: false,
			register_root: true)!;
	}

	if (baked.parts.len() == 0 && baked.instances.len() == 0) return BAKE_EMPTY_SCENE~;
	for (sz i = 0; i < baked.parts.len(); i++) baked.parts.get_ref(i).part_index = i;
	return baked;
}

<*
 Synthesize standalone PBR texture sets for named materials without requiring scene geometry.

 Populates `BakedScene.shared_materials` for each requested material: direct `load_mat(...)`
 materials keep native-resolution passthrough maps, flipbooks synthesize multi-frame atlases,
 and procedural or flat materials evaluate on a seamless `[0, 1)^2` tile plane.

 @param [&in] scene : "Source scene containing material definitions"
 @param [in] shaders : "Optional map from `MatId` to compiled `TexProgram`"
 @param [in] material_names : "Non-empty list of material names to bake"
 @param res : "Target map resolution in texels (`0` -> `DEFAULT_BAKE_RES`)"
 @param synth : "Synthesis options (bump strength, threads, AO grounding)"
 @param [&inout] allocator : "Owner allocator for returned `BakedScene`"
 @require scene.materials.len() > 0 : "Scene must be initialized"

 @return "Owned `BakedScene` with `shared_materials` populated; release with `BakedScene.free()`"
 @return? BAKE_INVALID_ARGS, BAKE_MATERIAL_NOT_FOUND
*>
fn BakedScene? bake_materials_standalone(
	mesh::Scene* scene,
	HashMap {mesh::MatId, TexProgram}* shaders,
	String[] material_names,
	uint res = DEFAULT_BAKE_RES,
	SynthOptions synth = {},
	Allocator allocator = mem)
{
	if (material_names.len == 0) return BAKE_INVALID_ARGS~;
	foreach (mname : material_names)
	{
		if (!scene.mat_map.has_key(mname)) return BAKE_MATERIAL_NOT_FOUND~;
	}

	BakedScene baked;
	baked.init(allocator);
	defer catch baked.free();

	uint resolved_res = resolve_res(res);
	foreach (mname : material_names)
	{
		mesh::MatId mid = scene.mat_map[mname] ?? BAKE_MATERIAL_NOT_FOUND~!;
		if (baked.shared_materials.has_key(mid)) continue;

		if (shaders != null)
		{
			if (try sh = shaders.get_ref(mid))
			{
				baked.shared_materials[mid] = synthesize_tileable_or_flipbook(sh, resolved_res, synth, allocator);
				continue;
			}
		}

		TexProgram flat_prog = tex_program_from_flat(scene.material_of(mid), allocator);
		defer flat_prog.free();
		baked.shared_materials[mid] = synthesize_tileable_pbr(&flat_prog, resolved_res, synth, allocator);
	}

	return baked;
}

fn bool program_has_direct_export(TexProgram* sh) @local @inline
{
	return sh.direct.enabled || (!sh.is_procedural && sh.export_layers.len() > 0);
}

fn bool mesh_has_direct_textures(
	mesh::Scene* scene,
	mesh::PolyMesh* m,
	HashMap {mesh::MatId, TexProgram}* shaders) @local
{
	foreach (f : m.faces)
	{
		if (f.count < 3) continue;
		mesh::MatId mid = normalize_scene_mat(scene, f.material);
		if (try sh = shaders.get_ref(mid))
		{
			if (program_has_direct_export(sh)) return true;
		}
	}
	return false;
}

fn bool proto_has_direct_textures(
	mesh::Scene* scene,
	mesh::ProtoId proto_id,
	HashMap {mesh::MatId, TexProgram}* shaders,
	int depth = 0) @local
{
	if (depth >= MAX_PROTO_NESTING) return false;
	mesh::ScenePrototype*? pr = scene.find_prototype(proto_id);
	if (catch pr) return false;
	switch (pr.kind)
	{
		case MESH:
			return mesh_has_direct_textures(scene, &pr.mesh, shaders);
		case GROUP:
			return group_has_direct_textures(scene, &pr.group, shaders, depth + 1);
		case EXTERNAL:
			if (!pr.has_preview) return false;
			return pr.preview_kind == GROUP
				? group_has_direct_textures(scene, &pr.group, shaders, depth + 1)
				: mesh_has_direct_textures(scene, &pr.mesh, shaders);
	}
}

fn bool instance_set_has_direct_textures(
	mesh::Scene* scene,
	mesh::SceneInstanceSet* inst,
	HashMap {mesh::MatId, TexProgram}* shaders,
	int depth = 0) @local
{
	if (inst == null || inst.transforms.len() == 0) return false;
	return proto_has_direct_textures(scene, inst.proto_id, shaders, depth);
}

fn bool group_has_direct_textures(
	mesh::Scene* scene,
	mesh::SceneGroup* grp,
	HashMap {mesh::MatId, TexProgram}* shaders,
	int depth = 0) @local
{
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (mesh_has_direct_textures(scene, &c.mesh, shaders)) return true;
			case GROUP:
				if (c.group != null && group_has_direct_textures(scene, c.group, shaders, depth)) return true;
			case INSTANCES:
				if (instance_set_has_direct_textures(scene, c.inst, shaders, depth)) return true;
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
	return false;
}

<*
 Return true if any visible part, group, or instanced placement set (or named `part_name`)
 references an unmodified direct `load_mat(...)` material.

 @param [&in] scene : "Scene to inspect"
 @param [in] shaders : "Compiled material shader map"
 @param part_name : "Optional single part, group, or instance set filter (empty checks all visible items)"

 @return "True when at least one face uses a direct texture material"
*>
fn bool scene_has_direct_textures(
	mesh::Scene* scene,
	HashMap {mesh::MatId, TexProgram}* shaders,
	String part_name = "")
{
	if (shaders == null || shaders.len() == 0) return false;
	foreach (&part : scene.parts)
	{
		if (part_name.len > 0)
		{
			if (part.name != part_name) continue;
		}
		else if (part.hidden)
		{
			continue;
		}
		if (mesh_has_direct_textures(scene, &part.mesh, shaders)) return true;
	}
	foreach (&grp : scene.groups)
	{
		if (part_name.len > 0)
		{
			if (grp.name != part_name) continue;
		}
		else if (grp.hidden)
		{
			continue;
		}
		if (group_has_direct_textures(scene, &grp.group, shaders)) return true;
	}
	foreach (&ni : scene.instances)
	{
		if (part_name.len > 0)
		{
			if (ni.name != part_name) continue;
		}
		else if (ni.hidden)
		{
			continue;
		}
		if (instance_set_has_direct_textures(scene, &ni.inst, shaders)) return true;
	}
	return false;
}

fn BakedPart? build_direct_part(
	mesh::Scene* scene,
	BakedScene* baked,
	sz target_part_idx,
	String part_name,
	mesh::PolyMesh* src_mesh,
	HashMap {mesh::MatId, TexProgram}* shaders,
	bool[] mat_opaque,
	SceneBakeOptions opts,
	Allocator allocator,
	Mat4d world_xform = kmath::mat4d_identity(),
	bool is_group_child = false,
	String node_path = "") @local
{
	bool has_proxy = mesh_has_collider_proxy(src_mesh);
	if (src_mesh == null || (src_mesh.is_empty() && !(src_mesh.collider_only && has_proxy))) return BAKE_EMPTY_SCENE~;

	if (src_mesh.collider_only)
	{
		String resolved_path = node_path.len > 0 ? node_path : part_name;
		BakedPart col_out = {
			.part_name = part_name.copy(allocator),
			.node_path = resolved_path.copy(allocator),
			.pivot = src_mesh.pivot,
			.extras = src_mesh.extras.clone(allocator),
			.has_world_xform = !world_xform.is_identity(),
			.world_xform = world_xform,
			.is_group_child = is_group_child,
			.tri = src_mesh.triangulate(allocator),
		};
		col_out.lods.init(allocator);
		col_out.mat_ids.init(allocator);
		col_out.textures.init(allocator);
		init_baked_part_collider(&col_out, src_mesh, allocator);
		foreach (&tm : col_out.tri.tri_materials) *tm = normalize_scene_mat(scene, *tm);
		if (col_out.tri.positions.len() == 0 && !col_out.has_collider_proxy)
		{
			free_baked_part(&col_out, allocator);
			return BAKE_EMPTY_SCENE~;
		}
		return col_out;
	}

	mesh::PolyMesh work_copy;
	bool cloned = false;
	defer if (cloned) work_copy.free();
	mesh::PolyMesh* work_mesh = src_mesh;

	if (opts.cull_hidden && !is_group_child)
	{
		work_copy = src_mesh.clone(allocator);
		cloned = true;
		(void)mesh::cull_scene_part_contacts(scene, target_part_idx, &work_copy, mat_opaque_override: mat_opaque);
		if (work_copy.faces.len() == 0 || work_copy.verts.len() == 0) return BAKE_EMPTY_SCENE~;
		work_mesh = &work_copy;
	}

	bool has_direct_face = false;
	foreach (f : work_mesh.faces)
	{
		if (f.count < 3) continue;
		mesh::MatId mid = normalize_scene_mat(scene, f.material);
		if (try sh = shaders.get_ref(mid))
		{
			if (program_has_direct_export(sh))
			{
				has_direct_face = true;
				if (!baked.shared_materials.has_key(mid))
				{
					uint ov_res = opts.bake.res >= 4 ? opts.bake.res : 512u;
					if (sh.direct.enabled)
					{
						baked.shared_materials[mid] = synthesize_direct_pbr(sh, allocator, ov_res);
					}
					else
					{
						baked.shared_materials[mid] = synthesize_direct_overlay_only(scene.material_of(mid), sh, allocator, ov_res);
					}
				}
			}
		}
	}

	bool need_box = has_direct_face && !mesh_has_valid_uvs(work_mesh);
	bool need_wuv = mesh_needs_world_uv_pass(scene, work_mesh, shaders, opts, false, false, false);
	if (need_box || need_wuv)
	{
		if (!cloned)
		{
			work_copy = src_mesh.clone(allocator);
			cloned = true;
		}
		if (need_box)
		{
			apply_box_uvs_impl(&work_copy, scene, shaders, opts, false, ALL, false, world_xform);
		}
		else
		{
			apply_world_uv_box_uvs(&work_copy, scene, shaders, opts, false, world_xform, false);
		}
		work_mesh = &work_copy;
	}

	String resolved_path = node_path.len > 0 ? node_path : part_name;
	BakedPart out = {
		.part_name = part_name.copy(allocator),
		.node_path = resolved_path.copy(allocator),
		.pivot = work_mesh.pivot,
		.extras = work_mesh.extras.clone(allocator),
		.has_world_xform = !world_xform.is_identity(),
		.world_xform = world_xform,
		.is_group_child = is_group_child,
		.tri = work_mesh.triangulate(allocator),
	};
	init_baked_part_collider(&out, work_mesh, allocator);
	out.lods.init(allocator);
	out.mat_ids.init(allocator);
	out.textures.init(allocator);
	defer catch free_baked_part(&out, allocator);

	if (out.tri.positions.len() == 0 || out.tri.indices.len() < 3) return BAKE_EMPTY_SCENE~;
	foreach (&tm : out.tri.tri_materials) *tm = normalize_scene_mat(scene, *tm);
	if (has_direct_face) mesh::compute_tangents(&out.tri);
	build_part_lods(work_mesh, opts, &out.lods, allocator);
	return out;
}

fn BakedGroup? build_direct_group_rec(
	mesh::Scene* scene,
	BakedScene* baked,
	ProtoBuildCtx* pctx,
	String group_name,
	mesh::SceneGroup* grp,
	Mat4d parent_xform,
	HashMap {mesh::MatId, TexProgram}* shaders,
	bool[] mat_opaque,
	SceneBakeOptions opts,
	Allocator allocator,
	String parent_path = "") @local => @pool()
{
	String grp_path = parent_path.len > 0 ? string::tformat("%s/%s", parent_path, group_name) : group_name;
	Mat4d cur_xform = parent_xform.mul(grp.local_matrix());
	BakedGroup out = {
		.name = group_name.copy(allocator),
		.node_path = grp_path.copy(allocator),
		.translation = grp.translation,
		.rotation = grp.rotation,
		.scale = grp.scale,
		.extras = grp.extras.clone(allocator),
	};
	init_baked_group_collider(&out, grp, allocator);
	out.children.init(allocator, grp.children.len());
	defer catch free_baked_group(&out, allocator);

	foreach (&c : grp.children)
	{
		String child_path = string::tformat("%s/%s", grp_path, c.name);
		switch (c.kind)
		{
			case MESH:
				if ((c.mesh.verts.len() == 0 || c.mesh.faces.len() == 0)
					&& !(c.mesh.collider_only && mesh_has_collider_proxy(&c.mesh))) continue;
				BakedPart? bp = build_direct_part(
					scene,
					baked,
					-1,
					c.name,
					&c.mesh,
					shaders,
					mat_opaque,
					opts,
					allocator,
					world_xform: cur_xform,
					is_group_child: true,
					node_path: child_path
				);
				if (catch err = bp)
				{
					if (err == BAKE_EMPTY_SCENE) continue;
					return err~;
				}
				sz slot = baked.parts.len();
				baked.parts.push(bp);
				out.children.push({
					.name = c.name.copy(allocator),
					.kind = MESH,
					.part_idx = slot,
					.inst_idx = -1,
				});
			case GROUP:
				if (c.group == null) continue;
				BakedGroup sub = build_direct_group_rec(
					scene,
					baked,
					pctx,
					c.name,
					c.group,
					cur_xform,
					shaders,
					mat_opaque,
					opts,
					allocator,
					parent_path: grp_path)!;
				BakedGroup* heap_sub = alloc::new(allocator, BakedGroup);
				*heap_sub = sub;
				out.children.push({
					.name = c.name.copy(allocator),
					.kind = GROUP,
					.part_idx = -1,
					.group = heap_sub,
					.inst_idx = -1,
				});
			case INSTANCES:
				sz islot = emit_baked_instance_set(
					pctx,
					c.name,
					child_path,
					c.inst,
					is_group_child: true)!;
				if (islot < 0) continue;
				out.children.push({
					.name = c.name.copy(allocator),
					.kind = INSTANCES,
					.part_idx = -1,
					.inst_idx = islot,
				});
			case LIGHT:
				if (c.light == null) continue;
				mesh::SceneLight* heap_light = alloc::new(allocator, mesh::SceneLight);
				*heap_light = c.light.clone(allocator);
				out.children.push({
					.name = c.name.copy(allocator),
					.kind = LIGHT,
					.part_idx = -1,
					.inst_idx = -1,
					.light = heap_light,
				});
			case CAMERA:
				if (c.camera == null) continue;
				mesh::SceneCamera* heap_cam = alloc::new(allocator, mesh::SceneCamera);
				*heap_cam = c.camera.clone(allocator);
				out.children.push({
					.name = c.name.copy(allocator),
					.kind = CAMERA,
					.part_idx = -1,
					.inst_idx = -1,
					.camera = heap_cam,
				});
			case SOCKET:
				if (c.socket == null) continue;
				mesh::SceneSocket* heap_sock = alloc::new(allocator, mesh::SceneSocket);
				*heap_sock = c.socket.clone(allocator);
				out.children.push({
					.name = c.name.copy(allocator),
					.kind = SOCKET,
					.part_idx = -1,
					.inst_idx = -1,
					.socket = heap_sock,
				});
		}
	}
	return out;
}

<*
 Assemble a lightweight `BakedScene` for unbaked builds/previews containing direct `load_mat(...)` materials.

 Avoids BVH construction, AO raytracing, and scanline VM baking: attaches each direct material once
 in `BakedScene.shared_materials`, applies world-scale box UVs only on direct-textured meshes that
 lack explicit UVs, computes MikkTSpace tangents, and leaves all non-direct materials as flat glTF materials.

 @param [&in] scene : "Source scene"
 @param [&in] shaders : "Compiled material shader map"
 @param opts : "Part filter, merge, cull-hidden, and LOD options"
 @param [&inout] allocator : "Owner allocator for returned `BakedScene`"
 @require scene.materials.len() > 0 : "Scene must be initialized"

 @return "Owned `BakedScene`; release with `BakedScene.free()`"
 @return? BAKE_EMPTY_SCENE, BAKE_PART_NOT_FOUND, BAKE_INVALID_ARGS
*>
fn BakedScene? build_direct_scene(
	mesh::Scene* scene,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts = {},
	Allocator allocator = mem)
{
	validate_lod_options(opts)!;

	BakedScene baked;
	baked.init(allocator);
	baked.culled = opts.cull_hidden;
	defer catch baked.free();

	bool[] mat_opaque = opts.cull_hidden ? build_bake_opaque_mask(scene, shaders, opts, allocator) : {};
	defer if (mat_opaque.len > 0) alloc::free(allocator, mat_opaque);

	ProtoBuildCtx pctx = make_proto_ctx(
		scene, &baked, shaders, mat_opaque, opts, 0.0, 0.0, null, allocator, direct_only: true);

	if (opts.part_name.len > 0)
	{
		if (try idx = scene.part_map[opts.part_name])
		{
			mesh::ScenePart* part = scene.parts.get_ref(idx);
			if ((part.mesh.verts.len() == 0 || part.mesh.faces.len() == 0)
				&& !(part.mesh.collider_only && mesh_has_collider_proxy(&part.mesh))) return BAKE_EMPTY_SCENE~;
			BakedPart bp = build_direct_part(scene, &baked, idx, part.name, &part.mesh, shaders, mat_opaque, opts, allocator)!;
			baked.part_map[bp.part_name] = 0;
			baked.parts.push(bp);
			return baked;
		}
		if (try gidx = scene.group_map[opts.part_name])
		{
			mesh::SceneNamedGroup* grp = scene.groups.get_ref(gidx);
			BakedGroup bg = build_direct_group_rec(
				scene,
				&baked,
				&pctx,
				grp.name,
				&grp.group,
				kmath::mat4d_identity(),
				shaders,
				mat_opaque,
				opts,
				allocator)!;
			baked.group_map[bg.name] = 0;
			baked.groups.push(bg);
			if (baked.parts.len() == 0 && baked.instances.len() == 0) return BAKE_EMPTY_SCENE~;
			return baked;
		}
		if (try iidx = scene.instance_map[opts.part_name])
		{
			mesh::SceneNamedInstanceSet* ni = scene.instances.get_ref(iidx);
			sz islot = emit_baked_instance_set(
				&pctx,
				ni.name,
				ni.name,
				&ni.inst,
				is_group_child: false,
				register_root: true)!;
			if (islot < 0) return BAKE_EMPTY_SCENE~;
			return baked;
		}
		return BAKE_PART_NOT_FOUND~;
	}

	if (opts.merge_all)
	{
		mesh::PolyMesh merged;
		merged.init(allocator);
		defer merged.free();
		merged.smooth_shading = scene.default_smooth;
		merged.smooth_angle_deg = scene.default_smooth_angle;
		merged.pivot = { 0, 0, 0 };

		sz merged_count = 0;
		foreach (&part : scene.parts)
		{
			if (part.hidden || part.mesh.collider_only || part.mesh.verts.len() == 0 || part.mesh.faces.len() == 0) continue;
			merged.append(&part.mesh);
			merged_count++;
		}
		Mat4d ident = kmath::mat4d_identity();
		foreach (&grp : scene.groups)
		{
			if (grp.hidden) continue;
			append_group_meshes_world(&merged, &grp.group, ident, &merged_count, allocator);
		}
		if (merged_count > 0 && merged.faces.len() > 0)
		{
			BakedPart? bp = build_direct_part(
				scene, &baked, -1, "merged", &merged, shaders, mat_opaque, opts, allocator);
			if (catch err = bp)
			{
				if (err != BAKE_EMPTY_SCENE) return err~;
			}
			else
			{
				baked.merged = true;
				baked.part_map[bp.part_name] = 0;
				baked.parts.push(bp);
			}
		}

		foreach (&ni : scene.instances)
		{
			if (ni.hidden) continue;
			(void)emit_baked_instance_set(
				&pctx,
				ni.name,
				ni.name,
				&ni.inst,
				is_group_child: false,
				register_root: true)!;
		}
		foreach (&grp : scene.groups)
		{
			if (grp.hidden) continue;
			collect_merged_group_instances(&pctx, grp.name, &grp.group, ident)!;
		}

		if (baked.parts.len() == 0 && baked.instances.len() == 0) return BAKE_EMPTY_SCENE~;
		return baked;
	}

	foreach (part_idx, &part : scene.parts)
	{
		if (part.hidden) continue;
		if ((part.mesh.verts.len() == 0 || part.mesh.faces.len() == 0)
			&& !(part.mesh.collider_only && mesh_has_collider_proxy(&part.mesh))) continue;
		BakedPart? bp = build_direct_part(scene, &baked, part_idx, part.name, &part.mesh, shaders, mat_opaque, opts, allocator);
		if (catch err = bp)
		{
			if (err == BAKE_EMPTY_SCENE) continue;
			return err~;
		}
		sz slot = baked.parts.len();
		baked.part_map[bp.part_name] = slot;
		baked.parts.push(bp);
	}

	Mat4d ident = kmath::mat4d_identity();
	foreach (&grp : scene.groups)
	{
		if (grp.hidden) continue;
		BakedGroup bg = build_direct_group_rec(
			scene,
			&baked,
			&pctx,
			grp.name,
			&grp.group,
			ident,
			shaders,
			mat_opaque,
			opts,
			allocator)!;
		sz gslot = baked.groups.len();
		baked.group_map[bg.name] = gslot;
		baked.groups.push(bg);
	}

	foreach (&ni : scene.instances)
	{
		if (ni.hidden) continue;
		(void)emit_baked_instance_set(
			&pctx,
			ni.name,
			ni.name,
			&ni.inst,
			is_group_child: false,
			register_root: true)!;
	}

	if (baked.parts.len() == 0 && baked.instances.len() == 0) return BAKE_EMPTY_SCENE~;
	return baked;
}

fn String sanitize_filename_token(String raw) @local
{
	if (raw.len == 0) return "unnamed";
	char[] out = alloc::new_array(tmem, char, raw.len);
	for (sz i = 0; i < raw.len; i++)
	{
		char c = raw[i];
		bool safe = (c >= 'a' && c <= 'z')
			|| (c >= 'A' && c <= 'Z')
			|| (c >= '0' && c <= '9')
			|| c == '-' || c == '_' || c == '.';
		out[i] = safe ? c : '_';
	}
	return (String)out;
}

<*
 Write all synthesized PBR texture maps in `baked` as PNG or KTX2 files into `dir`.

 Uses bare `albedo.<ext>` / `orm.<ext>` / `normal.<ext>` / `emissive.<ext>` names when
 `baked` contains a single material across at most one part (including standalone bakes);
 otherwise writes `<mat>_*.<ext>` or `<part>_<mat>_*.<ext>`. Creates `dir` recursively if needed.

 @param [&in] baked : "Baked scene to export"
 @param [in] dir : "Destination directory path"
 @param [in] scene : "Optional source scene used to resolve material names"
 @param write_opts : "Output format (`PNG` or KTX2 variants), quality, and passthrough options"
 @require dir.len > 0 : "Output directory cannot be empty"

 @return? io::UNSUPPORTED_OPERATION, path::mkdir!, write_pbr_maps_dir!
*>
fn void? write_baked_scene_maps(
	BakedScene* baked,
	String dir,
	mesh::Scene* scene = null,
	MapWriteOptions write_opts = {}) => @pool()
{
	$if env::WASM:
		return io::UNSUPPORTED_OPERATION~;
	$else
		path::mkdir(dir, recursive: true)!;

		if (baked.has_shared_atlas)
		{
			write_pbr_maps_dir(&baked.shared_atlas, dir, "", write_opts)!;
			return;
		}

		sz total_sets = baked.shared_materials.len();
		foreach (&part : baked.parts) total_sets += part.textures.len();
		bool bare_names = baked.parts.len() <= 1 && total_sets == 1;

		baked.shared_materials.@each_entry(; entry)
		{
			mesh::MatId mid = entry.key;
			String prefix = "";
			if (!bare_names)
			{
				String mat_name = (scene != null && (sz)mid < scene.materials.len())
					? scene.material_of(mid).name
					: string::tformat("mat%d", (uint)mid);
				prefix = string::tformat("%s_", sanitize_filename_token(mat_name));
			}
			write_pbr_maps_dir(&entry.value, dir, prefix, write_opts)!;
		};

		foreach (&part : baked.parts)
		{
			String part_tok = sanitize_filename_token(part.part_name);
			for (sz i = 0; i < part.textures.len(); i++)
			{
				String prefix = "";
				if (!bare_names)
				{
					if (part.single_atlas)
					{
						prefix = string::tformat("%s_atlas_", part_tok);
					}
					else
					{
						mesh::MatId mid = part.mat_ids[i];
						String mat_name = (scene != null && (sz)mid < scene.materials.len())
							? scene.material_of(mid).name
							: string::tformat("mat%d", (uint)mid);
						prefix = string::tformat("%s_%s_", part_tok, sanitize_filename_token(mat_name));
					}
				}
				write_pbr_maps_dir(part.textures.get_ref(i), dir, prefix, write_opts)!;
			}
		}
	$endif
}
