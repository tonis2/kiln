<*
 Scene container holding named geometry parts, materials, and export defaults.

 Supports deep cloning so the evaluator can roll back cleanly on script errors
 or restore named checkpoints without aliasing mesh buffers.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import kiln::kmath;

excuse PART_NOT_FOUND, GROUP_NOT_FOUND, MATERIAL_NOT_FOUND, ANIMATION_NOT_FOUND;

<* Default neutral light-grey sRGB base color for untextured geometry. *>
const Vec4f DEFAULT_BASE_COLOR = { 0.78f, 0.78f, 0.80f, 1.0f };

<* PBR material factors stored in display sRGB (converted to linear on export/render). *>
struct MaterialDef
{
	String name;                // owned by `Scene.allocator`
	Vec4f base_color;           // display sRGB RGB + opacity alpha in [0, 1]
	float metallic;             // [0, 1]
	float roughness;            // [0, 1]
	Vec3f emissive;             // display sRGB emissive RGB in [0, 1]
	float emissive_strength;    // >= 0; values > 1 represent HDR glow
	bool double_sided;          // disable backface culling in glTF
	Vec3f sheen_color;          // display sRGB [0, 1]; {0, 0, 0} disables sheen
	float sheen_roughness;      // [0, 1]
	float clearcoat;            // [0, 1]; 0 disables clearcoat
	float clearcoat_roughness;  // [0, 1]
	float ior;                  // dielectric index of refraction when `has_ior` (>= 1.0, default 1.5)
	bool has_ior;               // true when an explicit IOR was set
	bool unlit;                 // `KHR_materials_unlit` flag
	float anisotropy;           // [0, 1]; 0 disables anisotropy
	float anisotropy_rotation;  // radians CCW from tangent
	float specular;             // [0, 1] dielectric specular factor (valid when `has_specular`, else 1.0)
	Vec3f specular_color;       // display sRGB [0, 1] dielectric F0 tint (valid when `has_specular`, else {1, 1, 1})
	bool has_specular;          // true when specular was explicitly configured
	float transmission;         // [0, 1]; 0 disables transmission
	float thickness;            // >= 0 meters (`KHR_materials_volume.thicknessFactor`)
	float attenuation_distance; // > 0 meters; <= 0 means +infinity
	Vec3f attenuation_color;    // display sRGB [0, 1] (valid when `has_volume`, else {1, 1, 1})
	bool has_volume;            // true when volume thickness or attenuation was configured
	float dispersion;           // >= 0 (`KHR_materials_dispersion.dispersion`; 0 disables)
	bool has_world_uv;          // true when world-space auto-UV box projection is enabled on this material
	Vec2f world_uv;             // repeats per final world meter when `has_world_uv` (`{1, 1}` = 1 repeat/m)
}

<*
 Return the effective dielectric index of refraction (`1.5` when unset).

 @param self : "Material definition to query"

 @return "Index of refraction (>= 1.0)"
*>
fn float MaterialDef.effective_ior(self) => self.has_ior ? self.ior : 1.5f;

<*
 Return the effective dielectric specular factor (`1.0` when unset).

 @param self : "Material definition to query"

 @return "Specular factor in `[0, 1]`"
*>
fn float MaterialDef.effective_specular(self) => self.has_specular ? self.specular : 1.0f;

<*
 Return the effective display sRGB dielectric specular color (`{1, 1, 1}` when unset).

 @param self : "Material definition to query"

 @return "Display sRGB specular color in `[0, 1]`"
*>
fn Vec3f MaterialDef.effective_specular_color(self) => self.has_specular ? self.specular_color : (Vec3f){ 1.0f, 1.0f, 1.0f };

<*
 Return the effective display sRGB volume attenuation color (`{1, 1, 1}` when unset).

 @param self : "Material definition to query"

 @return "Display sRGB attenuation color in `[0, 1]`"
*>
fn Vec3f MaterialDef.effective_attenuation_color(self) => self.has_volume ? self.attenuation_color : (Vec3f){ 1.0f, 1.0f, 1.0f };

<*
 Return the effective world-space UV repeats per final world meter (`{ 1, 1 }` when unset).

 @param self : "Material definition to query"

 @return "World-space UV repeats per final world meter"
*>
fn Vec2f MaterialDef.effective_world_uv(self) => self.has_world_uv ? self.world_uv : (Vec2f){ 1.0f, 1.0f };

<* One named part inside a `Scene`. *>
struct ScenePart
{
	String name;              // owned by `Scene.allocator`
	PolyMesh mesh;            // owned geometry
	bool hidden;              // skipped during scene export/render when true
	bool has_bake_source;     // true when `bake_source` holds an attached high-poly mesh
	PolyMesh bake_source;     // optional high-poly source geometry owned by `Scene.allocator`
	float bake_distance;      // max transfer ray search distance in meters (`<= 0` = auto)
	float bake_cage_offset;   // outward ray start offset along low smooth normal (`<= 0` = auto)
	bool bake_match_tags;     // prefer matching `RegionId` tags during transfer
	bool bake_normal;         // transfer high-poly smooth normal into tangent space
	bool bake_ao;             // raytrace high-poly hemisphere AO
	bool bake_curvature;      // transfer high-poly curvature and cavity
	bool bake_height;         // transfer normalized ray displacement height
}

<*
 Release any attached high-poly bake source owned by `self` and reset transfer settings.

 @param [&inout] self : "Scene part to clear"
*>
fn void ScenePart.clear_bake_source(&self)
{
	if (self.has_bake_source) self.bake_source.free();
	self.has_bake_source = false;
	self.bake_source = {};
	self.bake_distance = 0.0f;
	self.bake_cage_offset = 0.0f;
	self.bake_match_tags = true;
	self.bake_normal = true;
	self.bake_ao = true;
	self.bake_curvature = true;
	self.bake_height = false;
}

<* Discriminant for a child node inside a `SceneGroup`. *>
enum GroupChildKind : char
{
	MESH,
	GROUP,
}

<* One named child entry inside a `SceneGroup` (either a leaf mesh or a nested sub-group). *>
struct GroupChild
{
	String name;           // owned by parent `SceneGroup.allocator`
	GroupChildKind kind;   // MESH or GROUP
	PolyMesh mesh;         // owned geometry when `kind == MESH`
	SceneGroup* group;     // owned sub-group when `kind == GROUP`
}

<*
 Hierarchical glTF node group holding local TRS, optional `extras`, and named child meshes/groups.
*>
struct SceneGroup
{
	Allocator allocator;         // owner of `children`, child names, `extras`, `anims`, and sub-groups
	Vec3d translation;           // local glTF translation in meters
	Vec4d rotation;              // local glTF unit quaternion `{ x, y, z, w }`
	Vec3d scale;                 // local glTF scale factors
	NodeExtras extras;           // optional glTF node `extras` metadata
	List {GroupChild} children;  // insertion-ordered child meshes and nested groups
	List {NodeAnimBinding} anims; // declarative animation bindings attached to this group node
}

<* One named top-level group inside a `Scene`. *>
struct SceneNamedGroup
{
	String name;      // owned by `Scene.allocator`
	SceneGroup group; // owned node hierarchy
	bool hidden;      // skipped during scene export/render/lint when true
}

<*
 Initialize an empty `SceneGroup` with identity TRS backed by `allocator`.

 @param [&out] self : "Group to initialize"
 @param [&inout] allocator : "Owner allocator for children, names, and extras"
*>
fn void SceneGroup.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.rotation = kmath::quat_identity();
	self.scale = { 1.0, 1.0, 1.0 };
	self.extras.init(allocator);
	self.children.init(allocator);
	self.anims.init(allocator, 0);
}

<*
 Recursively release all child meshes, nested sub-groups, names, and extras owned by `self`.

 @param [&inout] self : "Group to free"
*>
fn void SceneGroup.free(&self)
{
	if (self.allocator != null)
	{
		foreach (&c : self.children)
		{
			if (c.name.len > 0) alloc::free(self.allocator, c.name);
			switch (c.kind)
			{
				case MESH:
					c.mesh.free();
				case GROUP:
					if (c.group != null)
					{
						c.group.free();
						alloc::free(self.allocator, c.group);
					}
			}
		}
		self.children.free();
		foreach (&a : self.anims) a.free();
		self.anims.free();
		self.extras.free();
	}
	*self = {};
}

<*
 Deep-copy `self` and every descendant mesh/sub-group onto `allocator`.

 @param [&in] self : "Source group"
 @param [&inout] allocator : "Owner allocator for the copy"

 @return "Independent deep copy"
*>
fn SceneGroup SceneGroup.clone(&self, Allocator allocator)
{
	SceneGroup copy;
	copy.init(allocator);
	copy.translation = self.translation;
	copy.rotation = self.rotation;
	copy.scale = self.scale;
	copy.extras.merge_from(&self.extras);
	copy.children.reserve(self.children.len());
	foreach (&c : self.children)
	{
		switch (c.kind)
		{
			case MESH:
				copy.children.push({
					.name = c.name.copy(allocator),
					.kind = MESH,
					.mesh = c.mesh.clone(allocator),
				});
			case GROUP:
				SceneGroup* sub_copy = null;
				if (c.group != null)
				{
					sub_copy = alloc::new(allocator, SceneGroup);
					*sub_copy = c.group.clone(allocator);
				}
				copy.children.push({
					.name = c.name.copy(allocator),
					.kind = GROUP,
					.group = sub_copy,
				});
		}
	}
	if (self.anims.len() > 0)
	{
		copy.anims.reserve(self.anims.len());
		foreach (&a : self.anims)
		{
			copy.anims.push(a.clone(allocator));
		}
	}
	return copy;
}

<*
 Return true if a direct child with `name` already exists in `self`.

 @param [&in] self : "Group to search"
 @param name : "Child name"

 @return "True if found"
*>
fn bool SceneGroup.has_child(&self, String name)
{
	foreach (&c : self.children)
	{
		if (c.name == name) return true;
	}
	return false;
}

<*
 Append a named child mesh to `self`, taking ownership of `mesh`.

 @param [&inout] self : "Target group"
 @param name : "Child node name (copied)"
 @param mesh : "Owned mesh moved into the group"
 @require self.allocator != null : "Group not initialized"
 @require name.len > 0 : "Child name cannot be empty"
*>
fn void SceneGroup.add_mesh(&self, String name, PolyMesh mesh)
{
	self.children.push({
		.name = name.copy(self.allocator),
		.kind = MESH,
		.mesh = mesh,
	});
}

<*
 Append a named nested sub-group to `self`, taking ownership of `sub`.

 @param [&inout] self : "Target group"
 @param name : "Child node name (copied)"
 @param sub : "Owned sub-group moved into the group"
 @require self.allocator != null : "Group not initialized"
 @require name.len > 0 : "Child name cannot be empty"
*>
fn void SceneGroup.add_group(&self, String name, SceneGroup sub)
{
	SceneGroup* heap_sub = alloc::new(self.allocator, SceneGroup);
	*heap_sub = sub;
	self.children.push({
		.name = name.copy(self.allocator),
		.kind = GROUP,
		.group = heap_sub,
	});
}

<*
 Compose `self`'s local glTF TRS into a double-precision 4x4 transform matrix (`T * R * S`).

 @param [&in] self : "Group to query"

 @return "Local 4x4 transform matrix"
*>
fn Mat4d SceneGroup.local_matrix(&self)
{
	return kmath::mat4d_from_trs(self.translation, self.rotation, self.scale);
}

<*
 Translate `self` in place by `(dx, dy, dz)` meters.

 @param [&inout] self : "Group to translate"
 @param dx : "Delta X in meters"
 @param dy : "Delta Y in meters"
 @param dz : "Delta Z in meters"
 @require math::is_finite(dx) && math::is_finite(dy) && math::is_finite(dz) : "Translation must be finite"
*>
fn void SceneGroup.move(&self, double dx, double dy, double dz)
{
	self.translation += { dx, dy, dz };
}

<*
 Rotate `self` around the parent origin by intrinsic XYZ Euler degrees (`Rz * Ry * Rx`),
 updating both local translation and quaternion rotation.

 @param [&inout] self : "Group to rotate"
 @param rx_deg : "Rotation around X in degrees"
 @param ry_deg : "Rotation around Y in degrees"
 @param rz_deg : "Rotation around Z in degrees"
 @require math::is_finite(rx_deg) && math::is_finite(ry_deg) && math::is_finite(rz_deg) : "Rotation must be finite"
*>
fn void SceneGroup.rot(&self, double rx_deg, double ry_deg, double rz_deg)
{
	Vec4d q = kmath::quat_from_euler_deg({ rx_deg, ry_deg, rz_deg });
	self.translation = kmath::quat_rotate_vec3d(q, self.translation);
	self.rotation = kmath::quat_norm(kmath::quat_mul(q, self.rotation));
}

<*
 Scale `self` around the parent origin by `(scale_x, scale_y, scale_z)`, rejecting zero or non-finite factors.

 @param [&inout] self : "Group to scale"
 @param scale_x : "Scale factor along X"
 @param scale_y : "Scale factor along Y"
 @param scale_z : "Scale factor along Z"

 @return? INVALID_OP_ARGS
*>
fn void? SceneGroup.apply_scale(&self, double scale_x, double scale_y, double scale_z)
{
	if (!math::is_finite(scale_x) || !math::is_finite(scale_y) || !math::is_finite(scale_z)
		|| scale_x == 0.0 || scale_y == 0.0 || scale_z == 0.0)
	{
		return INVALID_OP_ARGS~;
	}
	self.translation = { self.translation.x * scale_x, self.translation.y * scale_y, self.translation.z * scale_z };
	self.scale = { self.scale.x * scale_x, self.scale.y * scale_y, self.scale.z * scale_z };
}

<*
 Compute the world-space AABB of all descendant mesh vertices under `parent_xform * self.local_matrix()`.

 @param [&in] self : "Group to bound"
 @param parent_xform : "Accumulated ancestor transform matrix"

 @return "World-space bounding box (invalid when no descendant vertices exist)"
*>
fn Aabb3d SceneGroup.aabb(&self, Mat4d parent_xform = kmath::mat4d_identity())
{
	Mat4d cur = parent_xform.mul(self.local_matrix());
	Aabb3d box;
	foreach (&c : self.children)
	{
		switch (c.kind)
		{
			case MESH:
				foreach (v : c.mesh.verts)
				{
					box.expand(cur.mul_point(v));
				}
			case GROUP:
				if (c.group != null)
				{
					box.merge(c.group.aabb(cur));
				}
		}
	}
	return box;
}

<*
 Return true if `self` or any nested sub-group contains at least one non-empty mesh.

 @param [&in] self : "Group to inspect"

 @return "True when descendant geometry exists"
*>
fn bool SceneGroup.has_geometry(&self)
{
	foreach (&c : self.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (c.mesh.verts.len() > 0 && c.mesh.faces.len() > 0) return true;
			case GROUP:
				if (c.group != null && c.group.has_geometry()) return true;
		}
	}
	return false;
}

<*
 Return true if `self` has at least one animation binding attached directly to this group node.

 @param [&in] self : "Group to inspect"

 @return "True when `self.anims` is non-empty"
*>
fn bool SceneGroup.has_animations(&self) @inline => self.anims.len() > 0;

<*
 Return true if `self` or any descendant mesh/sub-group has at least one attached animation binding.

 @param [&in] self : "Group to inspect recursively"

 @return "True when any animation binding exists in this subtree"
*>
fn bool SceneGroup.has_any_animations(&self)
{
	if (self.anims.len() > 0) return true;
	foreach (&c : self.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (c.mesh.has_animations()) return true;
			case GROUP:
				if (c.group != null && c.group.has_any_animations()) return true;
		}
	}
	return false;
}

<*
 Attach a declarative animation binding to `self`, taking ownership of `binding`.

 Moves directly when `binding.allocator == self.allocator`; otherwise clones onto
 `self.allocator` and frees `binding`. Callers must not call `binding.free()` afterwards.

 @param [&inout] self : "Target group"
 @param binding : "Owned animation binding moved into `self`"
 @require self.allocator != null : "SceneGroup not initialized"
*>
fn void SceneGroup.add_anim(&self, NodeAnimBinding binding)
{
	if (binding.allocator == self.allocator)
	{
		self.anims.push(binding);
		return;
	}
	NodeAnimBinding owned = binding.clone(self.allocator);
	binding.free();
	self.anims.push(owned);
}

<* Declarative animation binding targeting a named `Scene` material. *>
struct MatAnimEntry
{
	String mat_name;         // material name owned by `Scene.allocator`
	NodeAnimBinding binding; // owned animation binding
}

<*
 Release `mat_name` (via `allocator`) and `binding` owned by `self`.

 @param [&inout] self : "Material animation entry to free"
 @param [&inout] allocator : "Owner allocator of `mat_name`"
*>
fn void MatAnimEntry.free(&self, Allocator allocator)
{
	if (allocator != null && self.mat_name.len > 0)
	{
		alloc::free(allocator, self.mat_name);
	}
	self.binding.free();
	*self = {};
}

<*
 Deep-copy `self` onto `allocator`.

 @param [&in] self : "Source entry"
 @param [&inout] allocator : "Owner allocator for the copy"

 @return "Independent deep copy"
*>
fn MatAnimEntry MatAnimEntry.clone(&self, Allocator allocator)
{
	return {
		.mat_name = self.mat_name.len > 0 ? self.mat_name.copy(allocator) : "",
		.binding = self.binding.clone(allocator),
	};
}

<* Flipbook grid dimensions inferred for a material during `Scene.materialize_animations`. *>
struct AnimFlipbookInfo
{
	int cols; // column count (`<= 0` = unknown)
	int rows; // row count (`<= 0` = unknown)
}

<* Optional callback used by `Scene.materialize_animations` to infer flipbook grid dims from a material name. *>
alias FlipbookLookupFn = fn AnimFlipbookInfo(void* ctx, String mat_name);

<* Mutable modeling scene holding insertion-ordered parts, hierarchical groups, and materials. *>
struct Scene
{
	Allocator allocator;                // owner of all strings, maps, parts, and groups
	List {MaterialDef} materials;       // slot 0 is always `"default"`
	HashMap {String, MatId} mat_map;    // material name -> slot id
	List {ScenePart} parts;             // insertion-ordered root mesh parts
	HashMap {String, sz} part_map;      // part name -> index in `parts`
	List {SceneNamedGroup} groups;      // insertion-ordered root hierarchical groups
	HashMap {String, sz} group_map;     // group name -> index in `groups`
	List {AnimClip} animations;         // insertion-ordered animation clips
	List {MatAnimEntry} mat_anims;      // declarative material animation bindings
	List {SceneClipConfig} clip_configs;// explicit per-clip duration/loop overrides
	String default_clip;                // preferred default clip name (owned, empty when unset)
	String last_part;                   // most recently created/modified part or group name (owned)
	bool default_smooth;                // scene-wide default shading
	float default_smooth_angle;         // scene-wide default crease angle in degrees
	PivotMode default_pivot;            // scene-wide default export pivot mode
}

<*
 Return the default neutral grey material definition (unowned name literal).
 @return "Default material properties"
*>
fn MaterialDef default_material()
{
	return {
		.name = "default",
		.base_color = DEFAULT_BASE_COLOR,
		.metallic = 0.0f,
		.roughness = 0.55f,
		.emissive = { 0, 0, 0 },
		.emissive_strength = 1.0f,
		.double_sided = false,
		.sheen_color = { 0, 0, 0 },
		.sheen_roughness = 0.0f,
		.clearcoat = 0.0f,
		.clearcoat_roughness = 0.0f,
		.ior = 1.5f,
		.has_ior = false,
		.unlit = false,
		.anisotropy = 0.0f,
		.anisotropy_rotation = 0.0f,
		.specular = 1.0f,
		.specular_color = { 1.0f, 1.0f, 1.0f },
		.has_specular = false,
		.transmission = 0.0f,
		.thickness = 0.0f,
		.attenuation_distance = 0.0f,
		.attenuation_color = { 1.0f, 1.0f, 1.0f },
		.has_volume = false,
		.dispersion = 0.0f,
		.has_world_uv = false,
		.world_uv = { 1.0f, 1.0f },
	};
}

<*
 Initialize an empty `Scene` with slot `0` populated as `"default"`.
 @param [&inout] self : "Scene to initialize"
 @param [&inout] allocator : "Allocator for all scene data"
*>
fn void Scene.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.materials.init(allocator);
	self.mat_map.init(allocator);
	self.parts.init(allocator);
	self.part_map.init(allocator);
	self.groups.init(allocator);
	self.group_map.init(allocator);
	self.animations.init(allocator);
	self.mat_anims.init(allocator, 0);
	self.clip_configs.init(allocator, 0);
	self.default_smooth = true;
	self.default_smooth_angle = 35.0f;
	self.default_pivot = ORIGIN;
	(void)self.upsert_material(default_material());
}

<*
 Release every part, material name, and container owned by `self`.
 @param [&inout] self : "Scene to free"
*>
fn void Scene.free(&self)
{
	foreach (&m : self.materials) alloc::free(self.allocator, m.name);
	self.materials.free();
	self.mat_map.free();

	foreach (&p : self.parts)
	{
		alloc::free(self.allocator, p.name);
		p.mesh.free();
		if (p.has_bake_source) p.bake_source.free();
	}
	self.parts.free();
	self.part_map.free();

	foreach (&g : self.groups)
	{
		alloc::free(self.allocator, g.name);
		g.group.free();
	}
	self.groups.free();
	self.group_map.free();

	foreach (&a : self.animations) a.free();
	self.animations.free();

	foreach (&ma : self.mat_anims) ma.free(self.allocator);
	self.mat_anims.free();

	foreach (&cc : self.clip_configs) cc.free();
	self.clip_configs.free();

	if (self.default_clip.len > 0) alloc::free(self.allocator, self.default_clip);
	self.default_clip = "";

	if (self.last_part.len > 0) alloc::free(self.allocator, self.last_part);
	self.last_part = "";
}

<*
 Deep-copy `self` into a new `Scene` owned by `allocator`.
 @param [&in] self : "Source scene"
 @param [&inout] allocator : "Allocator for the copy"
 @return "Independent deep copy"
*>
fn Scene Scene.clone(&self, Allocator allocator)
{
	Scene copy;
	copy.allocator = allocator;
	copy.materials.init(allocator, self.materials.len());
	copy.mat_map.init(allocator);
	copy.parts.init(allocator, self.parts.len());
	copy.part_map.init(allocator);
	copy.groups.init(allocator, self.groups.len());
	copy.group_map.init(allocator);
	copy.animations.init(allocator, self.animations.len());
	copy.mat_anims.init(allocator, self.mat_anims.len());
	copy.clip_configs.init(allocator, self.clip_configs.len());
	copy.default_clip = self.default_clip.len > 0 ? self.default_clip.copy(allocator) : "";
	copy.default_smooth = self.default_smooth;
	copy.default_smooth_angle = self.default_smooth_angle;
	copy.default_pivot = self.default_pivot;
	copy.last_part = self.last_part.len > 0 ? self.last_part.copy(allocator) : "";

	foreach (i, m : self.materials)
	{
		MaterialDef dm = m;
		dm.name = m.name.copy(allocator);
		copy.materials.push(dm);
		copy.mat_map[dm.name] = (MatId)i;
	}

	foreach (i, &p : self.parts)
	{
		ScenePart dp = {
			.name = p.name.copy(allocator),
			.mesh = p.mesh.clone(allocator),
			.hidden = p.hidden,
			.has_bake_source = p.has_bake_source,
			.bake_distance = p.bake_distance,
			.bake_cage_offset = p.bake_cage_offset,
			.bake_match_tags = p.bake_match_tags,
			.bake_normal = p.bake_normal,
			.bake_ao = p.bake_ao,
			.bake_curvature = p.bake_curvature,
			.bake_height = p.bake_height,
		};
		if (p.has_bake_source)
		{
			dp.bake_source = p.bake_source.clone(allocator);
		}
		copy.parts.push(dp);
		copy.part_map[dp.name] = i;
	}

	foreach (i, &g : self.groups)
	{
		SceneNamedGroup dg = {
			.name = g.name.copy(allocator),
			.group = g.group.clone(allocator),
			.hidden = g.hidden,
		};
		copy.groups.push(dg);
		copy.group_map[dg.name] = i;
	}

	foreach (&a : self.animations)
	{
		copy.animations.push(a.clone(allocator));
	}

	foreach (&ma : self.mat_anims)
	{
		copy.mat_anims.push(ma.clone(allocator));
	}

	foreach (&cc : self.clip_configs)
	{
		copy.clip_configs.push(cc.clone(allocator));
	}

	return copy;
}

<*
 Insert or update a material by name, returning its `MatId`. Copies `def.name`.
 @param [&inout] self : "Target scene"
 @param def : "Material definition (`def.name` is copied)"
 @require def.name.len > 0 : "Material name cannot be empty"
 @return "Material slot id"
*>
fn MatId Scene.upsert_material(&self, MaterialDef def)
{
	if (try existing = self.mat_map[def.name])
	{
		String old_name = self.materials[(sz)existing].name;
		MaterialDef updated = def;
		updated.name = old_name;
		self.materials[(sz)existing] = updated;
		return existing;
	}

	MatId id = (MatId)self.materials.len();
	MaterialDef stored = def;
	stored.name = def.name.copy(self.allocator);
	self.materials.push(stored);
	self.mat_map[stored.name] = id;
	return id;
}

<*
 Look up a material id by name.
 @param [&in] self : "Scene to query"
 @param name : "Material name"
 @return "Material slot id"
 @return? MATERIAL_NOT_FOUND
*>
fn MatId? Scene.find_material(&self, String name)
{
	return self.mat_map[name] ?? MATERIAL_NOT_FOUND~;
}

<*
 Return the material definition for `id`, falling back to slot `0` if out of range.
 @param [&in] self : "Scene to query"
 @param id : "Material slot id"
 @return "Material definition value"
*>
fn MaterialDef Scene.material_of(&self, MatId id)
{
	if ((sz)id < self.materials.len()) return self.materials[(sz)id];
	return self.materials[0];
}

<*
 Insert or replace a named part in `self`, taking ownership of `mesh`.
 @param [&inout] self : "Target scene"
 @param name : "Part name (copied)"
 @param mesh : "Owned mesh moved into the scene"
 @param hidden : "Mark part hidden from export/render"
 @require name.len > 0 : "Part name cannot be empty"
*>
fn void Scene.set_part(&self, String name, PolyMesh mesh, bool hidden = false)
{
	// Copy `name` up front so removing a same-named group or freeing `last_part` cannot invalidate it.
	String owned = name.copy(self.allocator);
	(void)self.remove_group(owned);
	if (try idx = self.part_map[owned])
	{
		self.parts[idx].mesh.free();
		self.parts[idx].clear_bake_source();
		self.parts[idx].mesh = mesh;
		self.parts[idx].hidden = hidden;
		alloc::free(self.allocator, owned);
		owned = self.parts[idx].name;
	}
	else
	{
		sz idx = self.parts.len();
		self.parts.push({
			.name = owned,
			.mesh = mesh,
			.hidden = hidden,
			.bake_match_tags = true,
			.bake_normal = true,
			.bake_ao = true,
			.bake_curvature = true,
		});
		self.part_map[owned] = idx;
	}

	if (!hidden)
	{
		String next_last = owned.copy(self.allocator);
		if (self.last_part.len > 0) alloc::free(self.allocator, self.last_part);
		self.last_part = next_last;
	}
	else if (self.last_part == owned)
	{
		scene_refresh_last_part(self);
	}
}

<*
 Look up a named part, returning a borrowed pointer invalid after scene mutations.
 @param [&inout] self : "Scene to search"
 @param name : "Part name"
 @return "Borrowed pointer to the part"
 @return? PART_NOT_FOUND
*>
fn ScenePart*? Scene.find_part(&self, String name)
{
	sz idx = self.part_map[name] ?? PART_NOT_FOUND~!;
	return self.parts.get_ref(idx);
}

<*
 Remove and free a named part, preserving order of remaining parts.
 @param [&inout] self : "Target scene"
 @param name : "Part name to delete"
 @return "True if the part existed and was removed"
*>
fn bool Scene.remove_part(&self, String name)
{
	sz? idx = self.part_map[name];
	if (catch idx) return false;

	bool was_last = self.last_part == name;
	(void)self.part_map.remove(name);
	alloc::free(self.allocator, self.parts[idx].name);
	self.parts[idx].mesh.free();
	self.parts[idx].clear_bake_source();
	self.parts.remove_at(idx);

	// Rebuild shifted indices.
	for (sz i = idx; i < self.parts.len(); i++)
	{
		self.part_map[self.parts[i].name] = i;
	}

	if (was_last)
	{
		scene_refresh_last_part(self);
	}
	return true;
}

<*
 Attach an owned high-poly bake source mesh `high` to the named part `name`, taking ownership
 of `high` on success (caller retains ownership if an error is returned).

 @param [&inout] self : "Target scene"
 @param name : "Existing part name"
 @param high : "High-poly bake source mesh in matching world coordinates"
 @param distance : "Max ray search distance in meters (`<= 0` = auto)"
 @param cage_offset : "Outward cage offset along low smooth normal (`<= 0` = auto)"
 @param match_tags : "Prefer matching `RegionId` face tags when both meshes carry tags"
 @param bake_normal : "Transfer high-poly smooth normals into MikkTSpace tangent space"
 @param bake_ao : "Raytrace hemisphere AO on the high-poly mesh"
 @param bake_curvature : "Transfer multi-scale curvature and cavity from the high-poly mesh"
 @param bake_height : "Record normalized signed ray displacement height around `0.5`"
 @require name.len > 0 : "Part name cannot be empty"

 @return? PART_NOT_FOUND, INVALID_OP_ARGS
*>
fn void? Scene.set_part_bake_source(
	&self,
	String name,
	PolyMesh high,
	float distance = 0.0f,
	float cage_offset = 0.0f,
	bool match_tags = true,
	bool bake_normal = true,
	bool bake_ao = true,
	bool bake_curvature = true,
	bool bake_height = false)
{
	if (!math::is_finite(distance) || !math::is_finite(cage_offset))
	{
		return INVALID_OP_ARGS~;
	}
	sz idx = self.part_map[name] ?? PART_NOT_FOUND~!;
	ScenePart* part = self.parts.get_ref(idx);
	part.clear_bake_source();
	part.has_bake_source = true;
	part.bake_source = high;
	part.bake_distance = distance;
	part.bake_cage_offset = cage_offset;
	part.bake_match_tags = match_tags;
	part.bake_normal = bake_normal;
	part.bake_ao = bake_ao;
	part.bake_curvature = bake_curvature;
	part.bake_height = bake_height;
}

<*
 Detach and free any high-poly bake source stored on the named part.

 @param [&inout] self : "Target scene"
 @param name : "Part name"

 @return "True if the named part existed"
*>
fn bool Scene.clear_part_bake_source(&self, String name)
{
	sz? maybe_idx = self.part_map[name];
	if (catch maybe_idx) return false;
	self.parts.get_ref(maybe_idx).clear_bake_source();
	return true;
}

<*
 Return true if any visible part in `self` has an attached high-poly bake source.

 @param [&in] self : "Scene to inspect"

 @return "True when at least one visible part has `has_bake_source`"
*>
fn bool Scene.has_bake_sources(&self)
{
	foreach (&p : self.parts)
	{
		if (!p.hidden && p.has_bake_source) return true;
	}
	return false;
}

fn void scene_refresh_last_part(Scene* self) @local
{
	if (self.last_part.len > 0) alloc::free(self.allocator, self.last_part);
	self.last_part = "";
	foreach_r (&g : self.groups)
	{
		if (!g.hidden)
		{
			self.last_part = g.name.copy(self.allocator);
			return;
		}
	}
	foreach_r (&p : self.parts)
	{
		if (!p.hidden)
		{
			self.last_part = p.name.copy(self.allocator);
			return;
		}
	}
}

<*
 Insert or replace a named hierarchical group in `self`, taking ownership of `group`.

 @param [&inout] self : "Target scene"
 @param name : "Group name (copied)"
 @param group : "Owned group moved into the scene"
 @param hidden : "Mark group hidden from export/render/lint"
 @require name.len > 0 : "Group name cannot be empty"
*>
fn void Scene.set_group(&self, String name, SceneGroup group, bool hidden = false)
{
	// Copy `name` up front so removing a same-named part or freeing `last_part` cannot invalidate it.
	String owned = name.copy(self.allocator);
	(void)self.remove_part(owned);
	if (try idx = self.group_map[owned])
	{
		self.groups[idx].group.free();
		self.groups[idx].group = group;
		self.groups[idx].hidden = hidden;
		alloc::free(self.allocator, owned);
		owned = self.groups[idx].name;
	}
	else
	{
		sz idx = self.groups.len();
		self.groups.push({ .name = owned, .group = group, .hidden = hidden });
		self.group_map[owned] = idx;
	}

	if (!hidden)
	{
		String next_last = owned.copy(self.allocator);
		if (self.last_part.len > 0) alloc::free(self.allocator, self.last_part);
		self.last_part = next_last;
	}
	else if (self.last_part == owned)
	{
		scene_refresh_last_part(self);
	}
}

<*
 Look up a named group, returning a borrowed pointer invalid after scene mutations.

 @param [&inout] self : "Scene to search"
 @param name : "Group name"

 @return "Borrowed pointer to the named group"
 @return? GROUP_NOT_FOUND
*>
fn SceneNamedGroup*? Scene.find_group(&self, String name)
{
	sz idx = self.group_map[name] ?? GROUP_NOT_FOUND~!;
	return self.groups.get_ref(idx);
}

<*
 Remove and free a named group, preserving order of remaining groups.

 @param [&inout] self : "Target scene"
 @param name : "Group name to delete"

 @return "True if the group existed and was removed"
*>
fn bool Scene.remove_group(&self, String name)
{
	sz? idx = self.group_map[name];
	if (catch idx) return false;

	bool was_last = self.last_part == name;
	(void)self.group_map.remove(name);
	alloc::free(self.allocator, self.groups[idx].name);
	self.groups[idx].group.free();
	self.groups.remove_at(idx);

	for (sz i = idx; i < self.groups.len(); i++)
	{
		self.group_map[self.groups[i].name] = i;
	}

	if (was_last)
	{
		scene_refresh_last_part(self);
	}
	return true;
}

<*
 Return true if a root part or root group with `name` exists in `self`.

 @param [&in] self : "Scene to query"
 @param name : "Part or group name"

 @return "True when found"
*>
fn bool Scene.has_item(&self, String name)
{
	return self.part_map.has_key(name) || self.group_map.has_key(name);
}

<*
 Set the visibility flag on a named part or group.

 @param [&inout] self : "Target scene"
 @param name : "Part or group name"
 @param hidden : "True to hide, false to show"

 @return "True if the named part or group existed"
*>
fn bool Scene.set_hidden(&self, String name, bool hidden)
{
	if (try idx = self.part_map[name])
	{
		self.parts[idx].hidden = hidden;
		if (hidden && self.last_part == name) scene_refresh_last_part(self);
		return true;
	}
	if (try idx = self.group_map[name])
	{
		self.groups[idx].hidden = hidden;
		if (hidden && self.last_part == name) scene_refresh_last_part(self);
		return true;
	}
	return false;
}

<*
 Return true if at least one visible root part or visible group contains non-empty geometry.

 @param [&in] self : "Scene to inspect"

 @return "True when visible geometry exists"
*>
fn bool Scene.has_visible_geometry(&self)
{
	foreach (&p : self.parts)
	{
		if (!p.hidden && p.mesh.verts.len() > 0 && p.mesh.faces.len() > 0) return true;
	}
	foreach (&g : self.groups)
	{
		if (!g.hidden && g.group.has_geometry()) return true;
	}
	return false;
}

<*
 Compute the combined bounding box across all visible parts and groups in `self`.
 @param [&in] self : "Scene to bound"
 @return "Combined world AABB"
*>
fn Aabb3d Scene.aabb(&self)
{
	Aabb3d box;
	foreach (&p : self.parts)
	{
		if (p.hidden) continue;
		box.merge(p.mesh.aabb());
	}
	foreach (&g : self.groups)
	{
		if (g.hidden) continue;
		box.merge(g.group.aabb());
	}
	return box;
}

<*
 Insert or replace an animation clip by name, taking ownership of `clip`.

 Moves directly when `clip.allocator == self.allocator`; otherwise clones onto `self.allocator`
 and frees `clip`. Callers must not call `clip.free()` afterwards.

 @param [&inout] self : "Target scene"
 @param clip : "Owned animation clip moved into the scene"
 @require self.allocator != null : "Scene not initialized"
 @require clip.name.len > 0 : "Animation clip name cannot be empty"
*>
fn void Scene.add_animation(&self, AnimClip clip)
{
	AnimClip owned = clip;
	if (clip.allocator != self.allocator)
	{
		owned = clip.clone(self.allocator);
		clip.free();
	}

	foreach (i, &existing : self.animations)
	{
		if (existing.name == owned.name)
		{
			existing.free();
			self.animations[i] = owned;
			return;
		}
	}
	self.animations.push(owned);
}

<*
 Look up a named animation clip, returning a borrowed pointer invalid after scene mutations.

 @param [&inout] self : "Scene to search"
 @param name : "Animation clip name"

 @return "Borrowed pointer to the animation clip"
 @return? ANIMATION_NOT_FOUND
*>
fn AnimClip*? Scene.find_animation(&self, String name)
{
	foreach (i, &a : self.animations)
	{
		if (a.name == name) return self.animations.get_ref(i);
	}
	return ANIMATION_NOT_FOUND~;
}

<*
 Attach a declarative animation binding targeting material `mat_name`, taking ownership of `binding`.

 Moves directly when `binding.allocator == self.allocator`; otherwise clones onto
 `self.allocator` and frees `binding`. Callers must not call `binding.free()` afterwards.

 @param [&inout] self : "Target scene"
 @param mat_name : "Target material name (copied)"
 @param binding : "Owned animation binding moved into `self`"
 @require self.allocator != null : "Scene not initialized"
 @require mat_name.len > 0 : "Material name cannot be empty"
*>
fn void Scene.add_mat_anim(&self, String mat_name, NodeAnimBinding binding)
{
	NodeAnimBinding owned = binding;
	if (binding.allocator != self.allocator)
	{
		owned = binding.clone(self.allocator);
		binding.free();
	}
	self.mat_anims.push({
		.mat_name = mat_name.copy(self.allocator),
		.binding = owned,
	});
}

<*
 Store or update explicit duration and/or loop overrides for clip `name`.

 @param [&inout] self : "Target scene"
 @param name : "Clip name (copied when inserting)"
 @param duration : "Explicit duration in seconds (`> 0` overrides auto duration)"
 @param has_loop : "True when `loop` explicitly overrides clip loop behavior"
 @param loop : "Explicit loop flag applied when `has_loop` is true"
 @require self.allocator != null : "Scene not initialized"
 @require name.len > 0 : "Clip name cannot be empty"
 @require math::is_finite(duration) && duration >= 0.0f : "Duration must be finite and non-negative"
*>
fn void Scene.set_clip_config(
	&self,
	String name,
	float duration = 0.0f,
	bool has_loop = false,
	bool loop = true)
{
	foreach (&cc : self.clip_configs)
	{
		if (cc.name == name)
		{
			if (duration > 0.0f) cc.duration = duration;
			if (has_loop)
			{
				cc.has_loop = true;
				cc.loop = loop;
			}
			return;
		}
	}
	SceneClipConfig cfg;
	cfg.init(self.allocator, name, duration, has_loop, loop);
	self.clip_configs.push(cfg);
}

<*
 Set the preferred default animation clip name for preview and export (`""` clears).

 @param [&inout] self : "Target scene"
 @param name : "Preferred default clip name (copied when non-empty)"
 @require self.allocator != null : "Scene not initialized"
*>
fn void Scene.set_default_clip(&self, String name)
{
	String next = name.len > 0 ? name.copy(self.allocator) : "";
	if (self.default_clip.len > 0) alloc::free(self.allocator, self.default_clip);
	self.default_clip = next;
}

<*
 Return true if any root part, group subtree, or material in `self` has an attached animation binding.

 @param [&in] self : "Scene to inspect"

 @return "True when at least one declarative binding exists"
*>
fn bool Scene.has_any_bindings(&self)
{
	if (self.mat_anims.len() > 0) return true;
	foreach (&p : self.parts)
	{
		if (p.mesh.has_animations()) return true;
	}
	foreach (&g : self.groups)
	{
		if (g.group.has_any_animations()) return true;
	}
	return false;
}

fn bool scene_group_node_has_binding(SceneGroup* grp, String rest_path) @local
{
	while (true)
	{
		if (try slash = rest_path.index_of_char('/'))
		{
			String seg = rest_path[:slash];
			String tail = rest_path[slash + 1..];
			bool found_child = false;
			foreach (&c : grp.children)
			{
				if (c.kind == GROUP && c.group != null && c.name == seg)
				{
					grp = c.group;
					rest_path = tail;
					found_child = true;
					break;
				}
			}
			if (!found_child) return false;
		}
		else
		{
			foreach (&c : grp.children)
			{
				if (c.name != rest_path) continue;
				switch (c.kind)
				{
					case MESH:  return c.mesh.has_animations();
					case GROUP: return c.group != null && c.group.has_animations();
				}
			}
			return false;
		}
	}
}

<*
 Return true if the node at `node_path` (or `leaf_name` fallback) has a `NODE_*` animation
 channel in `self.animations` or an attached declarative binding on that node.

 @param [&in] self : "Scene to inspect"
 @param node_path : "Hierarchical node path (e.g. `\"windmill/rotor\"`) or root name"
 @param leaf_name : "Leaf node name for leaf-only channel fallback"

 @return "True when the addressed node is animated"
*>
fn bool Scene.has_node_animation_at(&self, String node_path, String leaf_name)
{
	foreach (&clip : self.animations)
	{
		foreach (&ch : clip.channels)
		{
			if (ch.keys.len() == 0 || !anim_target_is_node(ch.kind)) continue;
			if (anim_target_matches(ch.target_name, node_path, leaf_name)) return true;
		}
	}

	if (!node_path.contains_char('/'))
	{
		if (try pidx = self.part_map[node_path])
		{
			if (self.parts[pidx].mesh.has_animations()) return true;
		}
		if (try gidx = self.group_map[node_path])
		{
			if (self.groups[gidx].group.has_animations()) return true;
		}
		return false;
	}

	if (try slash = node_path.index_of_char('/'))
	{
		String root = node_path[:slash];
		String rest = node_path[slash + 1..];
		if (try gidx = self.group_map[root])
		{
			return scene_group_node_has_binding(&self.groups[gidx].group, rest);
		}
	}
	return false;
}

struct PendingAnimChannel @local
{
	AnimChannel ch;
	float track_dur;
	bool loop;
	float delay;
}

struct PendingAnimClip @local
{
	String name;
	List {PendingAnimChannel} channels;
}

fn void push_scene_anim_warning(List {String}* out, String msg) @local
{
	if (out == null || msg.len == 0) return;
	foreach (prev : *out)
	{
		if (prev == msg) return;
	}
	Allocator alloc = out.is_initialized() ? out.allocator : mem;
	if (out.allocator == null) out.init(alloc);
	out.push(msg.copy(alloc));
}

fn void add_pending_anim_channel(
	List {PendingAnimClip}* clips,
	String clip_name,
	AnimChannel ch,
	float track_dur,
	bool loop,
	float delay) @local
{
	PendingAnimClip* target_clip = null;
	foreach (&pc : *clips)
	{
		if (pc.name == clip_name)
		{
			target_clip = pc;
			break;
		}
	}
	if (target_clip == null)
	{
		List {PendingAnimChannel} chs;
		chs.tinit(4);
		clips.push({
			.name = clip_name.copy(tmem),
			.channels = chs,
		});
		target_clip = clips.get_ref(clips.len() - 1);
	}
	target_clip.channels.push({
		.ch = ch,
		.track_dur = track_dur,
		.loop = loop,
		.delay = delay,
	});
}

fn void scene_materialize_binding(
	Scene* self,
	NodeAnimBinding* b,
	String target_path,
	bool is_node,
	PolyMesh* mesh_ptr,
	Vec3d rest_pos,
	Vec4d rest_rot,
	Vec3d rest_scale,
	List {PendingAnimClip}* clips,
	List {String}* warnings_out,
	FlipbookLookupFn fb_lookup,
	void* fb_ctx) @local
{
	String clip_name = b.effective_clip_name();
	bool eff_loop = b.effective_loop();
	AnimSpace eff_space = b.effective_space();
	float src_dur = b.def.effective_duration();
	if (b.def.is_flipbook && src_dur <= 0.0f) src_dur = 1.0f;
	float track_dur = src_dur > 0.0f ? (src_dur / b.speed) : 0.0f;

	bool needs_fb_synth = b.def.is_flipbook
		&& (!b.def.has_track_kind(MAT_UV_OFFSET) || b.def.flipbook_cols <= 0 || b.def.flipbook_rows <= 0);
	if (needs_fb_synth)
	{
		String mat_target = "";
		if (!is_node)
		{
			mat_target = target_path;
		}
		else if (mesh_ptr != null && mesh_ptr.faces.len() > 0)
		{
			mat_target = self.material_of(mesh_ptr.faces[0].material).name;
		}
		if (mat_target.len > 0)
		{
			int cols = b.def.flipbook_cols;
			int rows = b.def.flipbook_rows;
			if ((cols <= 0 || rows <= 0) && fb_lookup != null)
			{
				AnimFlipbookInfo fb = fb_lookup(fb_ctx, mat_target);
				if (fb.cols >= 1 && fb.rows >= 1)
				{
					cols = fb.cols;
					rows = fb.rows;
				}
			}
			if (cols <= 0 || rows <= 0)
			{
				cols = 4;
				rows = 4;
			}
			cols = math::clamp(cols, 1, 64);
			rows = math::clamp(rows, 1, 64);

			AnimTrackDef fb_track;
			fb_track.init(tmem, MAT_UV_OFFSET, STEP, STEP);
			int total = cols * rows;
			for (int fi = 0; fi < total; fi++)
			{
				int c = fi % cols;
				int r = fi / cols;
				float t = (float)((double)fi * (double)src_dur / (double)total);
				fb_track.add_key(t, { (float)c / (float)cols, (float)r / (float)rows, 0.0f, 0.0f });
			}
			if (!eff_loop && total > 0)
			{
				int lc = (total - 1) % cols;
				int lr = (total - 1) / cols;
				fb_track.add_key(src_dur, { (float)lc / (float)cols, (float)lr / (float)rows, 0.0f, 0.0f });
			}
			AnimChannel fb_ch = materialize_track_channel(
				&fb_track, mat_target, src_dur, eff_loop, b.phase, b.speed, b.delay,
				eff_space, rest_pos, rest_rot, rest_scale, self.allocator);
			add_pending_anim_channel(clips, clip_name, fb_ch, track_dur, eff_loop, b.delay);
		}
	}

	foreach (&tr : b.def.tracks)
	{
		if (needs_fb_synth && tr.kind == MAT_UV_OFFSET) continue;
		if (tr.keys.len() == 0) continue;

		bool tr_is_node = anim_target_is_node(tr.kind);
		if (tr_is_node && !is_node)
		{
			push_scene_anim_warning(
				warnings_out,
				string::tformat("material animation binding on '%s' ignores node transform track in clip '%s'", target_path, clip_name)
			);
			continue;
		}
		if (!tr_is_node && is_node)
		{
			if (mesh_ptr == null || mesh_ptr.faces.len() == 0) continue;
			List {MatId} seen_mats;
			seen_mats.tinit(4);
			foreach (f : mesh_ptr.faces)
			{
				if (!seen_mats.contains(f.material)) seen_mats.push(f.material);
			}
			foreach (mid : seen_mats)
			{
				String mname = self.material_of(mid).name;
				AnimChannel ch = materialize_track_channel(
					tr, mname, src_dur, eff_loop, b.phase, b.speed, b.delay,
					eff_space, rest_pos, rest_rot, rest_scale, self.allocator);
				add_pending_anim_channel(clips, clip_name, ch, track_dur, eff_loop, b.delay);
			}
			continue;
		}

		AnimChannel ch = materialize_track_channel(
			tr, target_path, src_dur, eff_loop, b.phase, b.speed, b.delay,
			eff_space, rest_pos, rest_rot, rest_scale, self.allocator);
		add_pending_anim_channel(clips, clip_name, ch, track_dur, eff_loop, b.delay);
	}
}

fn void scene_materialize_group_bindings(
	Scene* self,
	String path_prefix,
	SceneGroup* grp,
	List {PendingAnimClip}* clips,
	List {String}* warnings_out,
	FlipbookLookupFn fb_lookup,
	void* fb_ctx) @local
{
	foreach (&b : grp.anims)
	{
		scene_materialize_binding(
			self, b, path_prefix, true, null,
			grp.translation, grp.rotation, grp.scale,
			clips, warnings_out, fb_lookup, fb_ctx);
	}

	Vec4d ident_rot = kmath::quat_identity();
	Vec3d ident_scale = { 1.0, 1.0, 1.0 };
	foreach (&c : grp.children)
	{
		String child_path = string::tformat("%s/%s", path_prefix, c.name);
		switch (c.kind)
		{
			case MESH:
				foreach (&b : c.mesh.anims)
				{
					scene_materialize_binding(
						self, b, child_path, true, &c.mesh,
						c.mesh.pivot, ident_rot, ident_scale,
						clips, warnings_out, fb_lookup, fb_ctx);
				}
			case GROUP:
				if (c.group != null)
				{
					scene_materialize_group_bindings(
						self, child_path, c.group, clips, warnings_out, fb_lookup, fb_ctx);
				}
		}
	}
}

fn void scene_finalize_clip_channels(
	AnimClip* dst,
	PendingAnimClip* pclip,
	float target_dur,
	List {String}* warnings_out) @local
{
	foreach (&pc : pclip.channels)
	{
		if (pc.loop && pc.track_dur > 1e-5f && pc.delay == 0.0f && pc.track_dur < target_dur - 1e-4f)
		{
			if (!tile_channel_to_duration(&pc.ch, pc.track_dur, target_dur))
			{
				push_scene_anim_warning(
					warnings_out,
					string::tformat(
						"clip '%s' track on '%s' (%.3gs) does not evenly divide clip duration %.3gs",
						pclip.name, pc.ch.target_name, (double)pc.track_dur, (double)target_dur
					)
				);
			}
		}
		dst.add_channel(pc.ch);
	}
}

fn void scene_prioritize_default_clip(Scene* self) @local
{
	if (self.default_clip.len == 0 || self.animations.len() <= 1) return;
	for (sz i = 1; i < self.animations.len(); i++)
	{
		if (self.animations[i].name == self.default_clip)
		{
			AnimClip chosen = self.animations[i];
			for (sz j = i; j > 0; j--)
			{
				self.animations[j] = self.animations[j - 1];
			}
			self.animations[0] = chosen;
			return;
		}
	}
}

<*
 Rebuild generated `self.animations` clips from all declarative bindings attached to parts,
 hierarchical groups, and materials, preserving any manually-added clips (`generated == false`).

 @param [&inout] self : "Scene to materialize animations on"
 @param warnings_out : "Optional list receiving non-integer loop tiling warnings"
 @param fb_lookup : "Optional callback to infer flipbook cols/rows from material programs"
 @param fb_ctx : "Opaque context pointer forwarded to `fb_lookup`"
 @require self.allocator != null : "Scene not initialized"
*>
fn void Scene.materialize_animations(
	&self,
	List {String}* warnings_out = null,
	FlipbookLookupFn fb_lookup = null,
	void* fb_ctx = null) => @pool()
{
	// Purge previously generated clips while keeping direct C3 API clips intact.
	sz write = 0;
	for (sz i = 0; i < self.animations.len(); i++)
	{
		if (self.animations[i].generated)
		{
			self.animations[i].free();
		}
		else
		{
			if (write != i) self.animations[write] = self.animations[i];
			write++;
		}
	}
	while (self.animations.len() > write) (void)self.animations.pop();

	if (!self.has_any_bindings())
	{
		scene_prioritize_default_clip(self);
		return;
	}

	List {PendingAnimClip} clips;
	clips.tinit(4);

	Vec4d ident_rot = kmath::quat_identity();
	Vec3d ident_scale = { 1.0, 1.0, 1.0 };

	foreach (&p : self.parts)
	{
		foreach (&b : p.mesh.anims)
		{
			scene_materialize_binding(
				self, b, p.name, true, &p.mesh,
				p.mesh.pivot, ident_rot, ident_scale,
				&clips, warnings_out, fb_lookup, fb_ctx);
		}
	}

	foreach (&g : self.groups)
	{
		scene_materialize_group_bindings(
			self, g.name, &g.group, &clips, warnings_out, fb_lookup, fb_ctx);
	}

	foreach (&ma : self.mat_anims)
	{
		scene_materialize_binding(
			self, &ma.binding, ma.mat_name, false, null,
			{ 0.0, 0.0, 0.0 }, ident_rot, ident_scale,
			&clips, warnings_out, fb_lookup, fb_ctx);
	}

	foreach (&pclip : clips)
	{
		if (pclip.channels.len() == 0) continue;

		SceneClipConfig* cfg = null;
		foreach (&cc : self.clip_configs)
		{
			if (cc.name == pclip.name)
			{
				cfg = cc;
				break;
			}
		}

		float auto_dur = 0.0f;
		bool any_loop = false;
		foreach (&pc : pclip.channels)
		{
			float end_t = pc.delay + pc.track_dur;
			if (pc.track_dur <= 0.0f && pc.ch.keys.len() > 0)
			{
				end_t = math::max(end_t, pc.ch.keys[^1].time);
			}
			if (end_t > auto_dur) auto_dur = end_t;
			if (pc.loop) any_loop = true;
		}

		float clip_dur = (cfg != null && cfg.duration > 0.0f) ? cfg.duration : auto_dur;
		bool clip_loop = (cfg != null && cfg.has_loop) ? cfg.loop : any_loop;

		AnimClip* existing = null;
		foreach (&a : self.animations)
		{
			if (a.name == pclip.name)
			{
				existing = a;
				break;
			}
		}

		if (existing != null)
		{
			if (cfg != null && cfg.duration > 0.0f)
			{
				existing.duration = cfg.duration;
			}
			else if (existing.duration <= 0.0f && clip_dur > 0.0f)
			{
				existing.duration = clip_dur;
			}
			if (cfg != null && cfg.has_loop) existing.loop = cfg.loop;
			float target_dur = math::max(clip_dur, existing.effective_duration());
			scene_finalize_clip_channels(existing, pclip, target_dur, warnings_out);
			continue;
		}

		AnimClip clip;
		clip.init(self.allocator, pclip.name, clip_dur, clip_loop);
		clip.generated = true;
		scene_finalize_clip_channels(&clip, pclip, clip_dur, warnings_out);
		self.animations.push(clip);
	}

	scene_prioritize_default_clip(self);
}
