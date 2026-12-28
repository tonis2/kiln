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

excuse PART_NOT_FOUND, GROUP_NOT_FOUND, INSTANCE_NOT_FOUND, LIGHT_NOT_FOUND, CAMERA_NOT_FOUND, SOCKET_NOT_FOUND, MATERIAL_NOT_FOUND, ANIMATION_NOT_FOUND, INVALID_ALPHA_MODE;

<* glTF material alpha compositing mode (`AUTO` preserves opacity/texture inference). *>
enum AlphaMode : char (String gltf_name)
{
	AUTO   { "auto" },
	OPAQUE { "opaque" },
	MASK   { "mask" },
	BLEND  { "blend" },
}

<*
 Parse an alpha mode name (`"auto"`, `"opaque"`, `"mask"`, or `"blend"`), case-insensitive.

 @param raw : "Raw mode string"
 @return? INVALID_ALPHA_MODE

 @return "Parsed alpha mode"
*>
fn AlphaMode? parse_alpha_mode(String raw) => @pool()
{
	switch (raw.to_lower_tcopy())
	{
		case "auto":   return AUTO;
		case "opaque": return OPAQUE;
		case "mask":   return MASK;
		case "blend":  return BLEND;
		default:       return INVALID_ALPHA_MODE~;
	}
}

<* Index into `Scene.prototypes` identifying a deduplicated mesh or group prototype. *>
typedef ProtoId @constinit = uint;

<* Sentinel `ProtoId` indicating an unset or invalid prototype reference. *>
const ProtoId INVALID_PROTO = uint::max;

<* Upper safety cap on instance transforms per instanced placement set. *>
const sz MAX_INSTANCE_COUNT = 65536;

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
	AlphaMode alpha_mode;       // AUTO infers OPAQUE/BLEND from alpha; MASK uses `alpha_cutoff`
	float alpha_cutoff;         // [0, 1] cutout threshold when `has_alpha_cutoff` (else 0.5)
	bool has_alpha_cutoff;      // true when an explicit alpha cutoff was set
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
 Return the effective glTF alpha cutout threshold (`0.5` when unset).

 @param self : "Material definition to query"

 @return "Alpha cutoff in [0, 1]"
*>
fn float MaterialDef.effective_alpha_cutoff(self)
{
	return self.has_alpha_cutoff ? math::clamp(self.alpha_cutoff, 0.0f, 1.0f) : 0.5f;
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
	INSTANCES,
	LIGHT,
	CAMERA,
	SOCKET,
}

<* Punctual light classification matching glTF `KHR_lights_punctual`. *>
enum LightKind : char
{
	POINT,
	SPOT,
	DIRECTIONAL,
}

<*
 Build a unit quaternion aiming local `-Z` from `from` toward `target` with `+Y` up,
 matching glTF camera and directional/spot light conventions.

 @param from : "Origin position in parent or world space"
 @param target : "Point to look at"
 @param up : "Preferred up direction (defaults to `{ 0, 1, 0 }`)"

 @return "Unit rotation quaternion (identity when `target == from`)"
*>
fn Vec4d scene_look_at_quat(Vec3d from, Vec3d target, Vec3d up = { 0.0, 1.0, 0.0 })
{
	Vec3d forward = kmath::vec3d_safe_norm(target - from);
	if (forward.dot(forward) <= 0.5) return kmath::quat_identity();
	Vec3d z_axis = -forward;
	Vec3d ref_up = kmath::vec3d_safe_norm(up);
	if (ref_up.dot(ref_up) <= 0.5) ref_up = { 0.0, 1.0, 0.0 };
	if (math::abs(z_axis.dot(ref_up)) > 0.999) ref_up = { 0.0, 0.0, 1.0 };
	Vec3d x_axis = kmath::vec3d_safe_norm(ref_up.cross(z_axis));
	Vec3d y_axis = z_axis.cross(x_axis);
	return kmath::quat_from_basis(x_axis, y_axis, z_axis);
}

<* Punctual light node with display sRGB color, local pose, extras, and animation bindings. *>
struct SceneLight
{
	Allocator allocator;         // owner of `extras` and `anims`
	LightKind kind;              // POINT, SPOT, or DIRECTIONAL
	Vec3f color;                 // display sRGB RGB in `[0, 1]`
	float intensity;             // luminous intensity / illuminance factor
	float range;                 // cutoff distance in meters (`<= 0` = infinite)
	float inner_cone_deg;        // spot inner cone half-angle in degrees
	float outer_cone_deg;        // spot outer cone half-angle in degrees
	Vec3d translation;           // local translation in meters
	Vec4d rotation;              // local unit quaternion `{ x, y, z, w }` (aims `-Z`)
	NodeExtras extras;           // optional glTF node `extras` metadata
	List {NodeAnimBinding} anims; // declarative animation bindings attached to this light node
}

<* One named top-level light inside a `Scene`. *>
struct SceneNamedLight
{
	String name;      // owned by `Scene.allocator`
	SceneLight light; // owned light node
	bool hidden;      // skipped during scene export/render when true
}

<*
 Initialize a default white point `SceneLight` backed by `allocator`.

 @param [&out] self : "Light to initialize"
 @param [&inout] allocator : "Owner allocator for extras and animations"
*>
fn void SceneLight.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.kind = POINT;
	self.color = { 1.0f, 1.0f, 1.0f };
	self.intensity = 1.0f;
	self.range = 0.0f;
	self.inner_cone_deg = 0.0f;
	self.outer_cone_deg = 45.0f;
	self.rotation = kmath::quat_identity();
	self.extras.init(allocator);
	self.anims.init(allocator, 0);
}

<*
 Release all extras and animation bindings owned by `self`.

 @param [&inout] self : "Light to free"
*>
fn void SceneLight.free(&self)
{
	if (self.allocator != null)
	{
		foreach (&a : self.anims) a.free();
		self.anims.free();
		self.extras.free();
	}
	*self = {};
}

<*
 Deep-copy `self` onto `allocator`.

 @param [&in] self : "Source light"
 @param [&inout] allocator : "Owner allocator for the copy"

 @return "Independent deep copy"
*>
fn SceneLight SceneLight.clone(&self, Allocator allocator)
{
	SceneLight copy;
	copy.init(allocator);
	copy.kind = self.kind;
	copy.color = self.color;
	copy.intensity = self.intensity;
	copy.range = self.range;
	copy.inner_cone_deg = self.inner_cone_deg;
	copy.outer_cone_deg = self.outer_cone_deg;
	copy.translation = self.translation;
	copy.rotation = self.rotation;
	copy.extras.merge_from(&self.extras);
	if (self.anims.len() > 0)
	{
		copy.anims.reserve(self.anims.len());
		foreach (&a : self.anims) copy.anims.push(a.clone(allocator));
	}
	return copy;
}

<*
 Compose `self`'s local translation and rotation into a 4x4 transform matrix (`T * R`).

 @param [&in] self : "Light to query"

 @return "Local 4x4 transform matrix"
*>
fn Mat4d SceneLight.local_matrix(&self)
{
	return kmath::mat4d_from_trs(self.translation, self.rotation, { 1.0, 1.0, 1.0 });
}

<*
 Return true if `self` has at least one animation binding attached.

 @param [&in] self : "Light to inspect"

 @return "True when `self.anims` is non-empty"
*>
fn bool SceneLight.has_animations(&self) @inline => self.anims.len() > 0;

<*
 Attach a declarative animation binding to `self`, taking ownership of `binding`.

 Moves directly when `binding.allocator == self.allocator`; otherwise clones onto
 `self.allocator` and frees `binding`.

 @param [&inout] self : "Target light"
 @param binding : "Owned animation binding moved into `self`"
 @require self.allocator != null : "SceneLight not initialized"
*>
fn void SceneLight.add_anim(&self, NodeAnimBinding binding)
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

<*
 Retarget any implicit `"default"` animation bindings on `self` to `clip_name`.

 @param [&inout] self : "Light to update"
 @param clip_name : "Target clip name"
 @require self.allocator != null : "SceneLight not initialized"
 @require clip_name.len > 0 : "Clip name cannot be empty"
*>
fn void SceneLight.adopt_implicit_clip(&self, String clip_name)
{
	foreach (&b : self.anims) b.adopt_implicit_clip(clip_name);
}

<* Perspective camera node with vertical FOV, clip planes, optional aspect override, and local pose. *>
struct SceneCamera
{
	Allocator allocator;         // owner of `extras` and `anims`
	float fov_deg;               // vertical field of view in degrees
	float znear;                 // near clip distance in meters (> 0)
	float zfar;                  // far clip distance in meters (`<= 0` = infinite)
	float aspect;                // width/height override (`<= 0` = inherit output aspect)
	Vec3d translation;           // local translation in meters
	Vec4d rotation;              // local unit quaternion `{ x, y, z, w }` (aims `-Z`)
	NodeExtras extras;           // optional glTF node `extras` metadata
	List {NodeAnimBinding} anims; // declarative animation bindings attached to this camera node
}

<* One named top-level camera inside a `Scene`. *>
struct SceneNamedCamera
{
	String name;        // owned by `Scene.allocator`
	SceneCamera camera; // owned camera node
	bool hidden;        // skipped during scene export/render when true
}

<* World-space camera pose resolved from a root or grouped `SceneCamera`. *>
struct WorldCameraPose
{
	Vec3f pos;     // world position in meters
	Vec3f target;  // world point 1 meter along normalized forward (`-Z`)
	float fov_deg; // vertical field of view in degrees
}

<*
 Initialize a default perspective `SceneCamera` backed by `allocator`.

 @param [&out] self : "Camera to initialize"
 @param [&inout] allocator : "Owner allocator for extras and animations"
*>
fn void SceneCamera.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.fov_deg = 45.0f;
	self.znear = 0.05f;
	self.zfar = 1000.0f;
	self.aspect = 0.0f;
	self.rotation = kmath::quat_identity();
	self.extras.init(allocator);
	self.anims.init(allocator, 0);
}

<*
 Release all extras and animation bindings owned by `self`.

 @param [&inout] self : "Camera to free"
*>
fn void SceneCamera.free(&self)
{
	if (self.allocator != null)
	{
		foreach (&a : self.anims) a.free();
		self.anims.free();
		self.extras.free();
	}
	*self = {};
}

<*
 Deep-copy `self` onto `allocator`.

 @param [&in] self : "Source camera"
 @param [&inout] allocator : "Owner allocator for the copy"

 @return "Independent deep copy"
*>
fn SceneCamera SceneCamera.clone(&self, Allocator allocator)
{
	SceneCamera copy;
	copy.init(allocator);
	copy.fov_deg = self.fov_deg;
	copy.znear = self.znear;
	copy.zfar = self.zfar;
	copy.aspect = self.aspect;
	copy.translation = self.translation;
	copy.rotation = self.rotation;
	copy.extras.merge_from(&self.extras);
	if (self.anims.len() > 0)
	{
		copy.anims.reserve(self.anims.len());
		foreach (&a : self.anims) copy.anims.push(a.clone(allocator));
	}
	return copy;
}

<*
 Compose `self`'s local translation and rotation into a 4x4 transform matrix (`T * R`).

 @param [&in] self : "Camera to query"

 @return "Local 4x4 transform matrix"
*>
fn Mat4d SceneCamera.local_matrix(&self)
{
	return kmath::mat4d_from_trs(self.translation, self.rotation, { 1.0, 1.0, 1.0 });
}

<*
 Return true if `self` has at least one animation binding attached.

 @param [&in] self : "Camera to inspect"

 @return "True when `self.anims` is non-empty"
*>
fn bool SceneCamera.has_animations(&self) @inline => self.anims.len() > 0;

<*
 Attach a declarative animation binding to `self`, taking ownership of `binding`.

 Moves directly when `binding.allocator == self.allocator`; otherwise clones onto
 `self.allocator` and frees `binding`.

 @param [&inout] self : "Target camera"
 @param binding : "Owned animation binding moved into `self`"
 @require self.allocator != null : "SceneCamera not initialized"
*>
fn void SceneCamera.add_anim(&self, NodeAnimBinding binding)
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

<*
 Retarget any implicit `"default"` animation bindings on `self` to `clip_name`.

 @param [&inout] self : "Camera to update"
 @param clip_name : "Target clip name"
 @require self.allocator != null : "SceneCamera not initialized"
 @require clip_name.len > 0 : "Clip name cannot be empty"
*>
fn void SceneCamera.adopt_implicit_clip(&self, String clip_name)
{
	foreach (&b : self.anims) b.adopt_implicit_clip(clip_name);
}

<* Named empty transform node used as an attachment/mount socket in exported scenes. *>
struct SceneSocket
{
	Allocator allocator;         // owner of `external_uri`, `extras`, and `anims`
	String external_uri;         // non-empty for glTF external `files` references
	ProtoId preview_proto;       // optional preview mesh/group prototype (`INVALID_PROTO` when unset)
	Vec3d translation;           // local translation in meters
	Vec4d rotation;              // local unit quaternion `{ x, y, z, w }`
	Vec3d scale;                 // local scale factors
	NodeExtras extras;           // optional glTF node `extras` metadata
	List {NodeAnimBinding} anims; // declarative animation bindings attached to this socket node
}

<* One named top-level attachment socket inside a `Scene`. *>
struct SceneNamedSocket
{
	String name;        // owned by `Scene.allocator`
	SceneSocket socket; // owned socket node
	bool hidden;        // skipped during scene export/render when true
}

<*
 Initialize an identity `SceneSocket` backed by `allocator`.

 @param [&out] self : "Socket to initialize"
 @param [&inout] allocator : "Owner allocator for extras and animations"
*>
fn void SceneSocket.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.preview_proto = INVALID_PROTO;
	self.rotation = kmath::quat_identity();
	self.scale = { 1.0, 1.0, 1.0 };
	self.extras.init(allocator);
	self.anims.init(allocator, 0);
}

<*
 Release all strings, extras, and animation bindings owned by `self`.

 @param [&inout] self : "Socket to free"
*>
fn void SceneSocket.free(&self)
{
	if (self.allocator != null)
	{
		if (self.external_uri.len > 0) alloc::free(self.allocator, self.external_uri);
		foreach (&a : self.anims) a.free();
		self.anims.free();
		self.extras.free();
	}
	*self = {};
}

<*
 Deep-copy `self` onto `allocator`.

 @param [&in] self : "Source socket"
 @param [&inout] allocator : "Owner allocator for the copy"

 @return "Independent deep copy"
*>
fn SceneSocket SceneSocket.clone(&self, Allocator allocator)
{
	SceneSocket copy;
	copy.init(allocator);
	if (self.external_uri.len > 0) copy.external_uri = self.external_uri.copy(allocator);
	copy.preview_proto = self.preview_proto;
	copy.translation = self.translation;
	copy.rotation = self.rotation;
	copy.scale = self.scale;
	copy.extras.merge_from(&self.extras);
	if (self.anims.len() > 0)
	{
		copy.anims.reserve(self.anims.len());
		foreach (&a : self.anims) copy.anims.push(a.clone(allocator));
	}
	return copy;
}

<*
 Compose `self`'s local TRS into a 4x4 transform matrix (`T * R * S`).

 @param [&in] self : "Socket to query"

 @return "Local 4x4 transform matrix"
*>
fn Mat4d SceneSocket.local_matrix(&self)
{
	return kmath::mat4d_from_trs(self.translation, self.rotation, self.scale);
}

<*
 Return true if `self` has at least one animation binding attached.

 @param [&in] self : "Socket to inspect"

 @return "True when `self.anims` is non-empty"
*>
fn bool SceneSocket.has_animations(&self) @inline => self.anims.len() > 0;

<*
 Attach a declarative animation binding to `self`, taking ownership of `binding`.

 Moves directly when `binding.allocator == self.allocator`; otherwise clones onto
 `self.allocator` and frees `binding`.

 @param [&inout] self : "Target socket"
 @param binding : "Owned animation binding moved into `self`"
 @require self.allocator != null : "SceneSocket not initialized"
*>
fn void SceneSocket.add_anim(&self, NodeAnimBinding binding)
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

<*
 Retarget any implicit `"default"` animation bindings on `self` to `clip_name`.

 @param [&inout] self : "Socket to update"
 @param clip_name : "Target clip name"
 @require self.allocator != null : "SceneSocket not initialized"
 @require clip_name.len > 0 : "Clip name cannot be empty"
*>
fn void SceneSocket.adopt_implicit_clip(&self, String clip_name)
{
	foreach (&b : self.anims) b.adopt_implicit_clip(clip_name);
}

<* Discriminant for the asset kind stored in a `ScenePrototype`. *>
enum ProtoKind : char
{
	MESH,
	GROUP,
	EXTERNAL,
}

<* Deduplicated prototype asset owned by `Scene.prototypes`. *>
struct ScenePrototype
{
	String name;            // optional label copied onto `Scene.allocator`
	ProtoKind kind;         // MESH, GROUP, or EXTERNAL
	PolyMesh mesh;          // owned prototype/preview mesh
	SceneGroup group;       // owned prototype/preview group hierarchy
	String external_uri;    // owned external glTF URI when `kind == EXTERNAL`
	bool has_preview;       // true when an `EXTERNAL` prototype carries preview geometry
	ProtoKind preview_kind; // `MESH` or `GROUP` when `has_preview` is true
	ulong content_hash;     // structural 64-bit hash used for prototype deduplication
}

<* Per-instance local TRS placement and optional RGBA tint within a `SceneInstanceSet`. *>
struct InstanceTransform
{
	Vec3d translation; // local translation in meters relative to set frame
	Vec4d rotation;    // local unit quaternion `{ x, y, z, w }`
	Vec3d scale;       // local non-uniform scale factors
	bool has_color;    // true when `color` carries a per-instance tint (`_COLOR_0`)
	Vec4f color;       // display sRGB RGBA tint when `has_color` is true
}

<*
 Return an identity `InstanceTransform` with zero translation, identity rotation,
 unit scale, and disabled color tint.

 @return "Identity instance transform"
*>
fn InstanceTransform instance_transform_identity()
{
	return {
		.translation = { 0.0, 0.0, 0.0 },
		.rotation = kmath::quat_identity(),
		.scale = { 1.0, 1.0, 1.0 },
		.has_color = false,
		.color = { 1.0f, 1.0f, 1.0f, 1.0f },
	};
}

<*
 Compose `self`'s local TRS into a double-precision 4x4 transform matrix (`T * R * S`).

 @param [&in] self : "Instance transform to compose"

 @return "Local 4x4 transform matrix"
*>
fn Mat4d InstanceTransform.local_matrix(&self)
{
	return kmath::mat4d_from_trs(self.translation, self.rotation, self.scale);
}

<* Placement set referencing a `ScenePrototype` by `ProtoId` with an array of instance transforms. *>
struct SceneInstanceSet
{
	Allocator allocator;                 // owner of `extras`, `transforms`, and `anims`
	ProtoId proto_id;                    // index into `Scene.prototypes`, or `INVALID_PROTO`
	Vec3d translation;                   // local glTF set node translation in meters
	Vec4d rotation;                      // local glTF set node unit quaternion `{ x, y, z, w }`
	Vec3d scale;                         // local glTF set node scale factors
	NodeExtras extras;                   // optional glTF node `extras` metadata
	List {InstanceTransform} transforms; // insertion-ordered per-instance placements
	List {NodeAnimBinding} anims;        // declarative animation bindings attached to this set node
}

<* One named top-level instanced placement set inside a `Scene`. *>
struct SceneNamedInstanceSet
{
	String name;           // owned by `Scene.allocator`
	SceneInstanceSet inst; // owned instanced placement set
	bool hidden;           // skipped during scene export/render/lint when true
}

<* One named child entry inside a `SceneGroup` (mesh, nested sub-group, instance set, light, camera, or socket). *>
struct GroupChild
{
	String name;            // owned by parent `SceneGroup.allocator`
	GroupChildKind kind;    // MESH, GROUP, INSTANCES, LIGHT, CAMERA, or SOCKET
	PolyMesh mesh;          // owned geometry when `kind == MESH`
	SceneGroup* group;      // owned sub-group when `kind == GROUP`
	SceneInstanceSet* inst; // owned instance set when `kind == INSTANCES`
	SceneLight* light;      // owned light node when `kind == LIGHT`
	SceneCamera* camera;    // owned camera node when `kind == CAMERA`
	SceneSocket* socket;    // owned socket node when `kind == SOCKET`
}

<*
 Hierarchical glTF node group holding local TRS, optional `extras`, and named child meshes/groups.
*>
struct SceneGroup
{
	Allocator allocator;         // owner of `children`, child names, `extras`, `anims`, `collider_proxy`, and sub-groups
	Vec3d translation;           // local glTF translation in meters
	Vec4d rotation;              // local glTF unit quaternion `{ x, y, z, w }`
	Vec3d scale;                 // local glTF scale factors
	NodeExtras extras;           // optional glTF node `extras` metadata
	ColliderMode collider;       // group-level collider mode (attaches directly on the group node when proxy is set)
	bool collider_is_trigger;    // marks the group-level collider as a non-solid trigger volume
	PolyMesh* collider_proxy;    // optional owned group-level collider proxy mesh (null when unset)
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
				case INSTANCES:
					if (c.inst != null)
					{
						c.inst.free();
						alloc::free(self.allocator, c.inst);
					}
				case LIGHT:
					if (c.light != null)
					{
						c.light.free();
						alloc::free(self.allocator, c.light);
					}
				case CAMERA:
					if (c.camera != null)
					{
						c.camera.free();
						alloc::free(self.allocator, c.camera);
					}
				case SOCKET:
					if (c.socket != null)
					{
						c.socket.free();
						alloc::free(self.allocator, c.socket);
					}
			}
		}
		self.children.free();
		foreach (&a : self.anims) a.free();
		self.anims.free();
		self.clear_collider_proxy();
		self.extras.free();
	}
	*self = {};
}

<*
 Return true when `self` carries a non-empty group-level collider proxy mesh.

 @param [&in] self : "Group to inspect"

 @return "True if `self.collider_proxy` has geometry"
*>
fn bool SceneGroup.has_collider_proxy(&self) @inline
{
	return self.collider_proxy != null && !self.collider_proxy.is_empty();
}

<*
 Return true when `self` owns an authored group-level proxy collider.

 @param [&in] self : "Group to inspect"

 @return "True if a group-level collider should export on this node"
*>
fn bool SceneGroup.has_authored_collider(&self) @inline
{
	return self.collider != NONE && self.has_collider_proxy();
}

<*
 Replace `self.collider_proxy` with a deep copy of `proxy`, or clear it when `proxy` is null.

 @param [&inout] self : "Target group"
 @param [in] proxy : "Proxy mesh to clone, or null to clear"
 @require self.allocator != null : "Group not initialized"
*>
fn void SceneGroup.set_collider_proxy(&self, PolyMesh* proxy)
{
	if (proxy == null)
	{
		self.clear_collider_proxy();
		return;
	}
	if (proxy == self.collider_proxy) return;
	// Clone before freeing the existing proxy so self-derived inputs stay valid.
	PolyMesh* copy = alloc::new(self.allocator, PolyMesh);
	*copy = proxy.clone(self.allocator);
	self.clear_collider_proxy();
	self.collider_proxy = copy;
}

<*
 Free and clear `self.collider_proxy` if present.

 @param [&inout] self : "Target group"
*>
fn void SceneGroup.clear_collider_proxy(&self)
{
	if (self.collider_proxy == null) return;
	PolyMesh* old = self.collider_proxy;
	self.collider_proxy = null;
	old.free();
	if (self.allocator != null) alloc::free(self.allocator, old);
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
	copy.collider = self.collider;
	copy.collider_is_trigger = self.collider_is_trigger;
	if (self.collider_proxy != null) copy.set_collider_proxy(self.collider_proxy);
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
			case INSTANCES:
				SceneInstanceSet* inst_copy = null;
				if (c.inst != null)
				{
					inst_copy = alloc::new(allocator, SceneInstanceSet);
					*inst_copy = c.inst.clone(allocator);
				}
				copy.children.push({
					.name = c.name.copy(allocator),
					.kind = INSTANCES,
					.inst = inst_copy,
				});
			case LIGHT:
				SceneLight* light_copy = null;
				if (c.light != null)
				{
					light_copy = alloc::new(allocator, SceneLight);
					*light_copy = c.light.clone(allocator);
				}
				copy.children.push({
					.name = c.name.copy(allocator),
					.kind = LIGHT,
					.light = light_copy,
				});
			case CAMERA:
				SceneCamera* camera_copy = null;
				if (c.camera != null)
				{
					camera_copy = alloc::new(allocator, SceneCamera);
					*camera_copy = c.camera.clone(allocator);
				}
				copy.children.push({
					.name = c.name.copy(allocator),
					.kind = CAMERA,
					.camera = camera_copy,
				});
			case SOCKET:
				SceneSocket* socket_copy = null;
				if (c.socket != null)
				{
					socket_copy = alloc::new(allocator, SceneSocket);
					*socket_copy = c.socket.clone(allocator);
				}
				copy.children.push({
					.name = c.name.copy(allocator),
					.kind = SOCKET,
					.socket = socket_copy,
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
 Append a named instanced placement set to `self`, taking ownership of `inst`.

 Moves directly when `inst.allocator == self.allocator`; otherwise clones onto
 `self.allocator` and frees `inst`. Callers must not call `inst.free()` afterwards.

 @param [&inout] self : "Target group"
 @param name : "Child node name (copied)"
 @param inst : "Owned instance set moved into the group"
 @require self.allocator != null : "Group not initialized"
 @require name.len > 0 : "Child name cannot be empty"
*>
fn void SceneGroup.add_instances(&self, String name, SceneInstanceSet inst)
{
	SceneInstanceSet* heap_inst = alloc::new(self.allocator, SceneInstanceSet);
	if (inst.allocator == self.allocator)
	{
		*heap_inst = inst;
	}
	else
	{
		*heap_inst = inst.clone(self.allocator);
		inst.free();
	}
	self.children.push({
		.name = name.copy(self.allocator),
		.kind = INSTANCES,
		.inst = heap_inst,
	});
}

<*
 Append a named light node to `self`, taking ownership of `light`.

 Moves directly when `light.allocator == self.allocator`; otherwise clones onto
 `self.allocator` and frees `light`. Callers must not call `light.free()` afterwards.

 @param [&inout] self : "Target group"
 @param name : "Child node name (copied)"
 @param light : "Owned light moved into the group"
 @require self.allocator != null : "Group not initialized"
 @require name.len > 0 : "Child name cannot be empty"
*>
fn void SceneGroup.add_light(&self, String name, SceneLight light)
{
	SceneLight* heap_light = alloc::new(self.allocator, SceneLight);
	if (light.allocator == self.allocator)
	{
		*heap_light = light;
	}
	else
	{
		*heap_light = light.clone(self.allocator);
		light.free();
	}
	self.children.push({
		.name = name.copy(self.allocator),
		.kind = LIGHT,
		.light = heap_light,
	});
}

<*
 Append a named camera node to `self`, taking ownership of `cam`.

 Moves directly when `cam.allocator == self.allocator`; otherwise clones onto
 `self.allocator` and frees `cam`. Callers must not call `cam.free()` afterwards.

 @param [&inout] self : "Target group"
 @param name : "Child node name (copied)"
 @param cam : "Owned camera moved into the group"
 @require self.allocator != null : "Group not initialized"
 @require name.len > 0 : "Child name cannot be empty"
*>
fn void SceneGroup.add_camera(&self, String name, SceneCamera cam)
{
	SceneCamera* heap_cam = alloc::new(self.allocator, SceneCamera);
	if (cam.allocator == self.allocator)
	{
		*heap_cam = cam;
	}
	else
	{
		*heap_cam = cam.clone(self.allocator);
		cam.free();
	}
	self.children.push({
		.name = name.copy(self.allocator),
		.kind = CAMERA,
		.camera = heap_cam,
	});
}

<*
 Append a named socket node to `self`, taking ownership of `sock`.

 Moves directly when `sock.allocator == self.allocator`; otherwise clones onto
 `self.allocator` and frees `sock`. Callers must not call `sock.free()` afterwards.

 @param [&inout] self : "Target group"
 @param name : "Child node name (copied)"
 @param sock : "Owned socket moved into the group"
 @require self.allocator != null : "Group not initialized"
 @require name.len > 0 : "Child name cannot be empty"
*>
fn void SceneGroup.add_socket(&self, String name, SceneSocket sock)
{
	SceneSocket* heap_sock = alloc::new(self.allocator, SceneSocket);
	if (sock.allocator == self.allocator)
	{
		*heap_sock = sock;
	}
	else
	{
		*heap_sock = sock.clone(self.allocator);
		sock.free();
	}
	self.children.push({
		.name = name.copy(self.allocator),
		.kind = SOCKET,
		.socket = heap_sock,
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
 Compute the world-space AABB of all descendant geometry under `parent_xform * self.local_matrix()`.

 @param [&in] self : "Group to bound"
 @param parent_xform : "Accumulated ancestor transform matrix"
 @param [in] scene : "Optional scene used to resolve `INSTANCES` prototype bounds"

 @return "World-space bounding box (invalid when no descendant vertices exist)"
*>
fn Aabb3d SceneGroup.aabb(&self, Mat4d parent_xform = kmath::mat4d_identity(), Scene* scene = null)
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
					box.merge(c.group.aabb(cur, scene));
				}
			case INSTANCES:
				if (c.inst != null && scene != null)
				{
					box.merge(c.inst.aabb(scene, cur));
				}
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
	return box;
}

<*
 Return true if `self` or any nested sub-group contains at least one non-empty mesh or non-empty instance set.

 @param [&in] self : "Group to inspect"
 @param [in] scene : "Optional scene used to resolve `INSTANCES` prototype geometry"

 @return "True when descendant geometry exists"
*>
fn bool SceneGroup.has_geometry(&self, Scene* scene = null)
{
	foreach (&c : self.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (c.mesh.verts.len() > 0 && c.mesh.faces.len() > 0) return true;
			case GROUP:
				if (c.group != null && c.group.has_geometry(scene)) return true;
			case INSTANCES:
				if (c.inst != null && c.inst.has_geometry(scene)) return true;
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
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
 Return true if `self` or any descendant node has at least one attached animation binding.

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
			case INSTANCES:
				if (c.inst != null && c.inst.has_animations()) return true;
			case LIGHT:
				if (c.light != null && c.light.has_animations()) return true;
			case CAMERA:
				if (c.camera != null && c.camera.has_animations()) return true;
			case SOCKET:
				if (c.socket != null && c.socket.has_animations()) return true;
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

<*
 Retarget any implicit `"default"` animation bindings in `self` and its descendants to `clip_name`.

 @param [&inout] self : "Group hierarchy to update"
 @param clip_name : "Target clip name"
 @require self.allocator != null : "SceneGroup not initialized"
 @require clip_name.len > 0 : "Clip name cannot be empty"
*>
fn void SceneGroup.adopt_implicit_clip(&self, String clip_name)
{
	foreach (&b : self.anims) b.adopt_implicit_clip(clip_name);
	foreach (&c : self.children)
	{
		switch (c.kind)
		{
			case MESH:
				foreach (&b : c.mesh.anims) b.adopt_implicit_clip(clip_name);
			case GROUP:
				if (c.group != null) c.group.adopt_implicit_clip(clip_name);
			case INSTANCES:
				if (c.inst != null) c.inst.adopt_implicit_clip(clip_name);
			case LIGHT:
				if (c.light != null) c.light.adopt_implicit_clip(clip_name);
			case CAMERA:
				if (c.camera != null) c.camera.adopt_implicit_clip(clip_name);
			case SOCKET:
				if (c.socket != null) c.socket.adopt_implicit_clip(clip_name);
		}
	}
}

<*
 Initialize an empty `SceneInstanceSet` with identity TRS backed by `allocator`.

 @param [&out] self : "Instance set to initialize"
 @param [&inout] allocator : "Owner allocator for extras, transforms, and animations"
 @param proto_id : "Referenced prototype id in `Scene.prototypes` (defaults to `INVALID_PROTO`)"
*>
fn void SceneInstanceSet.init(&self, Allocator allocator, ProtoId proto_id = INVALID_PROTO)
{
	*self = {};
	self.allocator = allocator;
	self.proto_id = proto_id;
	self.rotation = kmath::quat_identity();
	self.scale = { 1.0, 1.0, 1.0 };
	self.extras.init(allocator);
	self.transforms.init(allocator);
	self.anims.init(allocator, 0);
}

<*
 Release all transforms, animation bindings, and extras owned by `self`.

 @param [&inout] self : "Instance set to free"
*>
fn void SceneInstanceSet.free(&self)
{
	if (self.allocator != null)
	{
		self.transforms.free();
		foreach (&a : self.anims) a.free();
		self.anims.free();
		self.extras.free();
	}
	*self = {};
}

<*
 Deep-copy `self` onto `allocator`.

 @param [&in] self : "Source instance set"
 @param [&inout] allocator : "Owner allocator for the copy"

 @return "Independent deep copy"
*>
fn SceneInstanceSet SceneInstanceSet.clone(&self, Allocator allocator)
{
	SceneInstanceSet copy;
	copy.init(allocator, self.proto_id);
	copy.translation = self.translation;
	copy.rotation = self.rotation;
	copy.scale = self.scale;
	copy.extras.merge_from(&self.extras);
	if (self.transforms.len() > 0)
	{
		copy.transforms.reserve(self.transforms.len());
		copy.transforms.push_all(self.transforms.array_view());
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
 Compose `self`'s local glTF TRS into a double-precision 4x4 transform matrix (`T * R * S`).

 @param [&in] self : "Instance set to query"

 @return "Local 4x4 transform matrix"
*>
fn Mat4d SceneInstanceSet.local_matrix(&self)
{
	return kmath::mat4d_from_trs(self.translation, self.rotation, self.scale);
}

<*
 Translate `self` in place by `(dx, dy, dz)` meters.

 @param [&inout] self : "Instance set to translate"
 @param dx : "Delta X in meters"
 @param dy : "Delta Y in meters"
 @param dz : "Delta Z in meters"
 @require math::is_finite(dx) && math::is_finite(dy) && math::is_finite(dz) : "Translation must be finite"
*>
fn void SceneInstanceSet.move(&self, double dx, double dy, double dz)
{
	self.translation += { dx, dy, dz };
}

<*
 Rotate `self` around the parent origin by intrinsic XYZ Euler degrees (`Rz * Ry * Rx`),
 updating both local translation and quaternion rotation.

 @param [&inout] self : "Instance set to rotate"
 @param rx_deg : "Rotation around X in degrees"
 @param ry_deg : "Rotation around Y in degrees"
 @param rz_deg : "Rotation around Z in degrees"
 @require math::is_finite(rx_deg) && math::is_finite(ry_deg) && math::is_finite(rz_deg) : "Rotation must be finite"
*>
fn void SceneInstanceSet.rot(&self, double rx_deg, double ry_deg, double rz_deg)
{
	Vec4d q = kmath::quat_from_euler_deg({ rx_deg, ry_deg, rz_deg });
	self.translation = kmath::quat_rotate_vec3d(q, self.translation);
	self.rotation = kmath::quat_norm(kmath::quat_mul(q, self.rotation));
}

<*
 Scale `self` around the parent origin by `(scale_x, scale_y, scale_z)`, rejecting zero or non-finite factors.

 @param [&inout] self : "Instance set to scale"
 @param scale_x : "Scale factor along X"
 @param scale_y : "Scale factor along Y"
 @param scale_z : "Scale factor along Z"

 @return? INVALID_OP_ARGS
*>
fn void? SceneInstanceSet.apply_scale(&self, double scale_x, double scale_y, double scale_z)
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
 Return true if `self` has at least one animation binding attached directly to this instance set node.

 @param [&in] self : "Instance set to inspect"

 @return "True when `self.anims` is non-empty"
*>
fn bool SceneInstanceSet.has_animations(&self) @inline => self.anims.len() > 0;

<*
 Attach a declarative animation binding to `self`, taking ownership of `binding`.

 Moves directly when `binding.allocator == self.allocator`; otherwise clones onto
 `self.allocator` and frees `binding`. Callers must not call `binding.free()` afterwards.

 @param [&inout] self : "Target instance set"
 @param binding : "Owned animation binding moved into `self`"
 @require self.allocator != null : "SceneInstanceSet not initialized"
*>
fn void SceneInstanceSet.add_anim(&self, NodeAnimBinding binding)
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

<*
 Retarget any implicit `"default"` animation bindings on `self` to `clip_name`.

 @param [&inout] self : "Instance set to update"
 @param clip_name : "Target clip name"
 @require self.allocator != null : "SceneInstanceSet not initialized"
 @require clip_name.len > 0 : "Clip name cannot be empty"
*>
fn void SceneInstanceSet.adopt_implicit_clip(&self, String clip_name)
{
	foreach (&b : self.anims) b.adopt_implicit_clip(clip_name);
}

<*
 Return true if `self` has at least one instance transform and its prototype in `scene`
 contains non-empty geometry.

 @param [&in] self : "Instance set to inspect"
 @param [in] scene : "Scene owning `self.proto_id`"

 @return "True when resolved prototype geometry and at least one instance exist"
*>
fn bool SceneInstanceSet.has_geometry(&self, Scene* scene)
{
	if (scene == null || self.transforms.len() == 0) return false;
	if (self.proto_id == INVALID_PROTO || (ulong)self.proto_id >= (ulong)scene.prototypes.len()) return false;
	ScenePrototype* pr = scene.prototypes.get_ref((sz)self.proto_id);
	switch (pr.kind)
	{
		case MESH:     return !pr.mesh.is_empty();
		case GROUP:    return pr.group.has_geometry(scene);
		case EXTERNAL: return pr.external_uri.len > 0;
	}
}

<*
 Compute the world-space AABB across all instances in `self` in O(N) time by transforming
 the 8 corners of the prototype's AABB through `parent_xform * self.local_matrix() * tr.local_matrix()`.

 @param [&in] self : "Instance set to bound"
 @param [in] scene : "Scene owning `self.proto_id`"
 @param parent_xform : "Accumulated ancestor transform matrix"

 @return "World-space bounding box (invalid when empty or prototype missing)"
*>
fn Aabb3d SceneInstanceSet.aabb(&self, Scene* scene, Mat4d parent_xform = kmath::mat4d_identity())
{
	if (scene == null || self.transforms.len() == 0) return {};
	if (self.proto_id == INVALID_PROTO || (ulong)self.proto_id >= (ulong)scene.prototypes.len()) return {};

	ScenePrototype* pr = scene.prototypes.get_ref((sz)self.proto_id);
	Aabb3d proto_box;
	switch (pr.kind)
	{
		case MESH:
			proto_box = pr.mesh.aabb();
		case GROUP:
			proto_box = pr.group.aabb(kmath::mat4d_identity(), scene);
		case EXTERNAL:
			if (!pr.has_preview) return {};
			proto_box = pr.preview_kind == GROUP
				? pr.group.aabb(kmath::mat4d_identity(), scene)
				: pr.mesh.aabb();
	}
	if (!proto_box.valid) return {};

	Vec3d[8] corners = {
		{ proto_box.min.x, proto_box.min.y, proto_box.min.z },
		{ proto_box.max.x, proto_box.min.y, proto_box.min.z },
		{ proto_box.min.x, proto_box.max.y, proto_box.min.z },
		{ proto_box.max.x, proto_box.max.y, proto_box.min.z },
		{ proto_box.min.x, proto_box.min.y, proto_box.max.z },
		{ proto_box.max.x, proto_box.min.y, proto_box.max.z },
		{ proto_box.min.x, proto_box.max.y, proto_box.max.z },
		{ proto_box.max.x, proto_box.max.y, proto_box.max.z },
	};

	Mat4d set_xform = parent_xform.mul(self.local_matrix());
	Aabb3d out;
	foreach (&tr : self.transforms)
	{
		Mat4d xform = set_xform.mul(tr.local_matrix());
		foreach (c : corners)
		{
			out.expand(xform.mul_point(c));
		}
	}
	return out;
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

<* Mutable modeling scene holding insertion-ordered parts, hierarchical groups, prototypes, instances, and materials. *>
struct Scene
{
	Allocator allocator;                    // owner of all strings, maps, parts, groups, prototypes, and instances
	List {MaterialDef} materials;           // slot 0 is always `"default"`
	HashMap {String, MatId} mat_map;        // material name -> slot id
	List {ScenePart} parts;                 // insertion-ordered root mesh parts
	HashMap {String, sz} part_map;          // part name -> index in `parts`
	List {SceneNamedGroup} groups;          // insertion-ordered root hierarchical groups
	HashMap {String, sz} group_map;         // group name -> index in `groups`
	List {ScenePrototype} prototypes;       // deduplicated mesh and group prototypes indexed by `ProtoId`
	List {SceneNamedInstanceSet} instances; // insertion-ordered root instanced placement sets
	HashMap {String, sz} instance_map;      // instance set name -> index in `instances`
	List {SceneNamedLight} lights;          // insertion-ordered root lights
	HashMap {String, sz} light_map;         // light name -> index in `lights`
	List {SceneNamedCamera} cameras;        // insertion-ordered root cameras
	HashMap {String, sz} camera_map;        // camera name -> index in `cameras`
	List {SceneNamedSocket} sockets;        // insertion-ordered root attachment sockets
	HashMap {String, sz} socket_map;        // socket name -> index in `sockets`
	List {SceneNamedSkeleton} skeletons;    // insertion-ordered named articulated skeletons
	HashMap {String, sz} skeleton_map;      // skeleton name -> index in `skeletons`
	List {AnimClip} animations;             // insertion-ordered animation clips
	List {MatAnimEntry} mat_anims;          // declarative material animation bindings
	List {SceneClipConfig} clip_configs;    // explicit per-clip duration/loop overrides
	String default_clip;                    // preferred default clip name (owned, empty when unset)
	String last_part;                       // most recently created/modified part, group, or instance set name (owned)
	bool default_smooth;                    // scene-wide default shading
	float default_smooth_angle;             // scene-wide default crease angle in degrees
	PivotMode default_pivot;                // scene-wide default export pivot mode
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
		.alpha_mode = AUTO,
		.alpha_cutoff = 0.5f,
		.has_alpha_cutoff = false,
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
	self.prototypes.init(allocator);
	self.instances.init(allocator);
	self.instance_map.init(allocator);
	self.lights.init(allocator);
	self.light_map.init(allocator);
	self.cameras.init(allocator);
	self.camera_map.init(allocator);
	self.sockets.init(allocator);
	self.socket_map.init(allocator);
	self.skeletons.init(allocator);
	self.skeleton_map.init(allocator);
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

	foreach (&ni : self.instances)
	{
		alloc::free(self.allocator, ni.name);
		ni.inst.free();
	}
	self.instances.free();
	self.instance_map.free();

	foreach (&nl : self.lights)
	{
		alloc::free(self.allocator, nl.name);
		nl.light.free();
	}
	self.lights.free();
	self.light_map.free();

	foreach (&nc : self.cameras)
	{
		alloc::free(self.allocator, nc.name);
		nc.camera.free();
	}
	self.cameras.free();
	self.camera_map.free();

	foreach (&ns : self.sockets)
	{
		alloc::free(self.allocator, ns.name);
		ns.socket.free();
	}
	self.sockets.free();
	self.socket_map.free();

	foreach (&nsk : self.skeletons)
	{
		alloc::free(self.allocator, nsk.name);
		nsk.skeleton.free();
	}
	self.skeletons.free();
	self.skeleton_map.free();

	foreach (&pr : self.prototypes)
	{
		if (pr.name.len > 0) alloc::free(self.allocator, pr.name);
		switch (pr.kind)
		{
			case MESH:
				pr.mesh.free();
			case GROUP:
				pr.group.free();
			case EXTERNAL:
				if (pr.external_uri.len > 0) alloc::free(self.allocator, pr.external_uri);
				if (pr.has_preview)
				{
					if (pr.preview_kind == GROUP) { pr.group.free(); }
					else { pr.mesh.free(); }
				}
		}
	}
	self.prototypes.free();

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
	copy.prototypes.init(allocator, self.prototypes.len());
	copy.instances.init(allocator, self.instances.len());
	copy.instance_map.init(allocator);
	copy.lights.init(allocator, self.lights.len());
	copy.light_map.init(allocator);
	copy.cameras.init(allocator, self.cameras.len());
	copy.camera_map.init(allocator);
	copy.sockets.init(allocator, self.sockets.len());
	copy.socket_map.init(allocator);
	copy.skeletons.init(allocator, self.skeletons.len());
	copy.skeleton_map.init(allocator);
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

	// Preserve prototype indices 1:1 so cloned instance sets keep valid `ProtoId` references.
	foreach (&pr : self.prototypes)
	{
		ScenePrototype dpr = {
			.name = pr.name.len > 0 ? pr.name.copy(allocator) : "",
			.kind = pr.kind,
			.has_preview = pr.has_preview,
			.preview_kind = pr.preview_kind,
			.content_hash = pr.content_hash,
		};
		switch (pr.kind)
		{
			case MESH:
				dpr.mesh = pr.mesh.clone(allocator);
			case GROUP:
				dpr.group = pr.group.clone(allocator);
			case EXTERNAL:
				if (pr.external_uri.len > 0) dpr.external_uri = pr.external_uri.copy(allocator);
				if (pr.has_preview)
				{
					if (pr.preview_kind == GROUP) { dpr.group = pr.group.clone(allocator); }
					else { dpr.mesh = pr.mesh.clone(allocator); }
				}
		}
		copy.prototypes.push(dpr);
	}

	foreach (i, &ni : self.instances)
	{
		SceneNamedInstanceSet dni = {
			.name = ni.name.copy(allocator),
			.inst = ni.inst.clone(allocator),
			.hidden = ni.hidden,
		};
		copy.instances.push(dni);
		copy.instance_map[dni.name] = i;
	}

	foreach (i, &nl : self.lights)
	{
		SceneNamedLight dnl = {
			.name = nl.name.copy(allocator),
			.light = nl.light.clone(allocator),
			.hidden = nl.hidden,
		};
		copy.lights.push(dnl);
		copy.light_map[dnl.name] = i;
	}

	foreach (i, &nc : self.cameras)
	{
		SceneNamedCamera dnc = {
			.name = nc.name.copy(allocator),
			.camera = nc.camera.clone(allocator),
			.hidden = nc.hidden,
		};
		copy.cameras.push(dnc);
		copy.camera_map[dnc.name] = i;
	}

	foreach (i, &ns : self.sockets)
	{
		SceneNamedSocket dns = {
			.name = ns.name.copy(allocator),
			.socket = ns.socket.clone(allocator),
			.hidden = ns.hidden,
		};
		copy.sockets.push(dns);
		copy.socket_map[dns.name] = i;
	}

	foreach (i, &nsk : self.skeletons)
	{
		SceneNamedSkeleton dnsk = {
			.name = nsk.name.copy(allocator),
			.skeleton = nsk.skeleton.clone(allocator),
			.hidden = nsk.hidden,
		};
		copy.skeletons.push(dnsk);
		copy.skeleton_map[dnsk.name] = i;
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
	(void)self.remove_instance_set(owned);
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

<* Borrowed lookup result returned by `Scene.find_node_by_path`. *>
struct SceneNodeRef
{
	bool is_group;      // true when `group` is active; false when `mesh` is active
	PolyMesh* mesh;     // borrowed mesh pointer (valid until scene mutates)
	SceneGroup* group;  // borrowed group pointer (valid until scene mutates)
	Mat4d parent_xform; // accumulated world transform of the owning parent group (identity for roots)
}

<*
 Look up a top-level part/group or slash-delimited child path (e.g. `"wall_assembly/core"`).

 @param [&inout] self : "Scene to search"
 @param path : "Part name, group name, or `'/'`-separated nested path"
 @return "Borrowed node reference plus its parent group transform"
 @return? PART_NOT_FOUND
*>
fn SceneNodeRef? Scene.find_node_by_path(&self, String path) => @pool()
{
	if (path.len == 0) return PART_NOT_FOUND~;
	if (!path.contains("/"))
	{
		if (try part = self.find_part(path))
		{
			return { .is_group = false, .mesh = &part.mesh, .parent_xform = kmath::mat4d_identity() };
		}
		if (try grp = self.find_group(path))
		{
			return { .is_group = true, .group = &grp.group, .parent_xform = kmath::mat4d_identity() };
		}
		return PART_NOT_FOUND~;
	}

	String[] segs = path.tsplit("/");
	if (segs.len < 2 || segs[0].len == 0) return PART_NOT_FOUND~;
	SceneNamedGroup*? root = self.find_group(segs[0]);
	if (catch root) return PART_NOT_FOUND~;

	SceneGroup* cur_grp = &root.group;
	Mat4d cur_xform = cur_grp.local_matrix();
	for (sz si = 1; si < segs.len; si++)
	{
		String seg = segs[si];
		if (seg.len == 0) return PART_NOT_FOUND~;
		bool is_last = (si == segs.len - 1);
		bool matched = false;
		foreach (&c : cur_grp.children)
		{
			if (c.name != seg) continue;
			if (is_last)
			{
				if (c.kind == MESH)
				{
					return { .is_group = false, .mesh = &c.mesh, .parent_xform = cur_xform };
				}
				if (c.kind == GROUP && c.group != null)
				{
					return { .is_group = true, .group = c.group, .parent_xform = cur_xform };
				}
				return PART_NOT_FOUND~;
			}
			if (c.kind != GROUP || c.group == null) return PART_NOT_FOUND~;
			cur_grp = c.group;
			cur_xform = cur_xform.mul(cur_grp.local_matrix());
			matched = true;
			break;
		}
		if (!matched) return PART_NOT_FOUND~;
	}
	return PART_NOT_FOUND~;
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
	foreach_r (&ni : self.instances)
	{
		if (!ni.hidden)
		{
			self.last_part = ni.name.copy(self.allocator);
			return;
		}
	}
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
	// Copy `name` up front so removing a same-named part/instance or freeing `last_part` cannot invalidate it.
	String owned = name.copy(self.allocator);
	(void)self.remove_part(owned);
	(void)self.remove_instance_set(owned);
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

const ulong PROTO_HASH_OFFSET @local = 0xcbf29ce484222325;
const ulong PROTO_HASH_PRIME @local = 0x100000001b3;

fn void proto_hash_u64(ulong* h, ulong v) @local @inline
{
	*h = kmath::splitmix64(*h ^ v);
}

fn void proto_hash_sz(ulong* h, sz v) @local @inline => proto_hash_u64(h, (ulong)v);
fn void proto_hash_bool(ulong* h, bool v) @local @inline => proto_hash_u64(h, v ? 1 : 0);
fn void proto_hash_uint(ulong* h, uint v) @local @inline => proto_hash_u64(h, (ulong)v);
fn void proto_hash_int(ulong* h, int v) @local @inline => proto_hash_u64(h, (ulong)(long)v);

fn void proto_hash_double(ulong* h, double v) @local @inline
{
	double norm = v == 0.0 ? 0.0 : v;
	proto_hash_u64(h, bitcast(norm, ulong));
}

fn void proto_hash_float(ulong* h, float v) @local @inline
{
	float norm = v == 0.0f ? 0.0f : v;
	proto_hash_u64(h, (ulong)bitcast(norm, uint));
}

fn void proto_hash_vec2f(ulong* h, Vec2f v) @local @inline
{
	proto_hash_float(h, v.x);
	proto_hash_float(h, v.y);
}

fn void proto_hash_vec3f(ulong* h, Vec3f v) @local @inline
{
	proto_hash_float(h, v.x);
	proto_hash_float(h, v.y);
	proto_hash_float(h, v.z);
}

fn void proto_hash_vec3d(ulong* h, Vec3d v) @local @inline
{
	proto_hash_double(h, v.x);
	proto_hash_double(h, v.y);
	proto_hash_double(h, v.z);
}

fn void proto_hash_vec4d(ulong* h, Vec4d v) @local @inline
{
	proto_hash_double(h, v.x);
	proto_hash_double(h, v.y);
	proto_hash_double(h, v.z);
	proto_hash_double(h, v.w);
}

fn void proto_hash_vec4f(ulong* h, Vec4f v) @local @inline
{
	proto_hash_float(h, v.x);
	proto_hash_float(h, v.y);
	proto_hash_float(h, v.z);
	proto_hash_float(h, v.w);
}

fn void proto_hash_str(ulong* h, String s) @local
{
	proto_hash_sz(h, s.len);
	ulong sh = PROTO_HASH_OFFSET;
	foreach (ch : s)
	{
		sh ^= (ulong)ch;
		sh *= PROTO_HASH_PRIME;
	}
	proto_hash_u64(h, sh);
}

fn void proto_hash_extras(ulong* h, NodeExtras* ex) @local
{
	proto_hash_sz(h, ex.entries.len());
	foreach (&e : ex.entries)
	{
		proto_hash_str(h, e.key);
		proto_hash_str(h, e.json_val);
	}
}

fn bool proto_extras_equals(NodeExtras* a, NodeExtras* b) @local
{
	if (a.entries.len() != b.entries.len()) return false;
	foreach (i, &ea : a.entries)
	{
		ExtraEntry* eb = b.entries.get_ref(i);
		if (ea.key != eb.key || ea.json_val != eb.json_val) return false;
	}
	return true;
}

fn void proto_hash_anims(ulong* h, List {NodeAnimBinding}* anims) @local
{
	proto_hash_sz(h, anims.len());
	foreach (&b : *anims)
	{
		proto_hash_str(h, b.clip_name);
		proto_hash_float(h, b.phase);
		proto_hash_float(h, b.speed);
		proto_hash_float(h, b.delay);
		proto_hash_bool(h, b.has_space_override);
		if (b.has_space_override) proto_hash_uint(h, (uint)b.space_override.ordinal);
		proto_hash_bool(h, b.has_loop_override);
		if (b.has_loop_override) proto_hash_bool(h, b.loop_override);

		proto_hash_str(h, b.def.name);
		proto_hash_float(h, b.def.duration);
		proto_hash_bool(h, b.def.loop);
		proto_hash_uint(h, (uint)b.def.space.ordinal);
		proto_hash_bool(h, b.def.is_flipbook);
		proto_hash_int(h, b.def.flipbook_cols);
		proto_hash_int(h, b.def.flipbook_rows);
		proto_hash_sz(h, b.def.tracks.len());
		foreach (&tr : b.def.tracks)
		{
			proto_hash_uint(h, (uint)tr.kind.ordinal);
			proto_hash_uint(h, (uint)tr.interp.ordinal);
			proto_hash_uint(h, (uint)tr.ease.ordinal);
			proto_hash_sz(h, tr.keys.len());
			foreach (&k : tr.keys)
			{
				proto_hash_float(h, k.time);
				for (sz ci = 0; ci < 4; ci++)
				{
					proto_hash_float(h, k.value[ci]);
					proto_hash_float(h, k.in_tangent[ci]);
					proto_hash_float(h, k.out_tangent[ci]);
				}
			}
		}
	}
}

fn bool proto_anims_equals(List {NodeAnimBinding}* a, List {NodeAnimBinding}* b) @local
{
	if (a.len() != b.len()) return false;
	foreach (i, &ba : *a)
	{
		NodeAnimBinding* bb = b.get_ref(i);
		if (ba.clip_name != bb.clip_name
			|| ba.phase != bb.phase
			|| ba.speed != bb.speed
			|| ba.delay != bb.delay
			|| ba.has_space_override != bb.has_space_override
			|| (ba.has_space_override && ba.space_override != bb.space_override)
			|| ba.has_loop_override != bb.has_loop_override
			|| (ba.has_loop_override && ba.loop_override != bb.loop_override))
		{
			return false;
		}
		AnimDef* da = &ba.def;
		AnimDef* db = &bb.def;
		if (da.name != db.name
			|| da.duration != db.duration
			|| da.loop != db.loop
			|| da.space != db.space
			|| da.is_flipbook != db.is_flipbook
			|| da.flipbook_cols != db.flipbook_cols
			|| da.flipbook_rows != db.flipbook_rows
			|| da.tracks.len() != db.tracks.len())
		{
			return false;
		}
		foreach (ti, &ta : da.tracks)
		{
			AnimTrackDef* tb = db.tracks.get_ref(ti);
			if (ta.kind != tb.kind
				|| ta.interp != tb.interp
				|| ta.ease != tb.ease
				|| ta.keys.len() != tb.keys.len())
			{
				return false;
			}
			foreach (ki, &ka : ta.keys)
			{
				AnimKeyframe* kb = tb.keys.get_ref(ki);
				if (ka.time != kb.time) return false;
				for (sz ci = 0; ci < 4; ci++)
				{
					if (ka.value[ci] != kb.value[ci]
						|| ka.in_tangent[ci] != kb.in_tangent[ci]
						|| ka.out_tangent[ci] != kb.out_tangent[ci])
					{
						return false;
					}
				}
			}
		}
	}
	return true;
}

fn ulong polymesh_struct_hash(PolyMesh* m) @local
{
	ulong h = PROTO_HASH_OFFSET;

	proto_hash_sz(&h, m.verts.len());
	foreach (v : m.verts) proto_hash_vec3d(&h, v);

	proto_hash_sz(&h, m.face_verts.len());
	foreach (vi : m.face_verts) proto_hash_uint(&h, vi);

	proto_hash_sz(&h, m.faces.len());
	foreach (&f : m.faces)
	{
		proto_hash_sz(&h, f.start);
		proto_hash_sz(&h, f.count);
		proto_hash_uint(&h, (uint)f.material);
		proto_hash_uint(&h, (uint)f.smooth_mode.ordinal);
		proto_hash_float(&h, f.smooth_angle_deg);
		proto_hash_float(&h, f.uv_weight);
		proto_hash_uint(&h, (uint)f.region_id);
	}

	proto_hash_sz(&h, m.uvs.len());
	foreach (uv : m.uvs) proto_hash_vec2f(&h, uv);

	proto_hash_bool(&h, m.uvs_auto);
	proto_hash_bool(&h, m.smooth_shading);
	proto_hash_float(&h, m.smooth_angle_deg);
	proto_hash_vec3d(&h, m.pivot);
	proto_hash_uint(&h, (uint)m.collider.ordinal);
	proto_hash_extras(&h, &m.extras);

	proto_hash_sz(&h, m.region_names.len());
	foreach (rname : m.region_names) proto_hash_str(&h, rname);

	proto_hash_sz(&h, m.edge_creases.len());
	if (m.edge_creases.len() > 0)
	{
		// Order-independent mix so HashMap capacity/bucket order never perturbs the structural hash.
		ulong crease_xor = 0;
		ulong crease_sum = 0;
		m.edge_creases.@each_entry(; entry)
		{
			ulong eh = PROTO_HASH_OFFSET;
			proto_hash_u64(&eh, entry.key);
			proto_hash_double(&eh, entry.value);
			crease_xor ^= eh;
			crease_sum += eh;
		};
		proto_hash_u64(&h, crease_xor);
		proto_hash_u64(&h, crease_sum);
	}

	proto_hash_anims(&h, &m.anims);
	return h;
}

fn bool polymesh_struct_equals(PolyMesh* a, PolyMesh* b) @local
{
	if (a == b) return true;
	if (a.verts.len() != b.verts.len()
		|| a.face_verts.len() != b.face_verts.len()
		|| a.faces.len() != b.faces.len()
		|| a.uvs.len() != b.uvs.len()
		|| a.uvs_auto != b.uvs_auto
		|| a.smooth_shading != b.smooth_shading
		|| a.smooth_angle_deg != b.smooth_angle_deg
		|| a.pivot != b.pivot
		|| a.collider != b.collider
		|| a.region_names.len() != b.region_names.len()
		|| a.edge_creases.len() != b.edge_creases.len()
		|| a.anims.len() != b.anims.len()
		|| a.extras.entries.len() != b.extras.entries.len())
	{
		return false;
	}

	foreach (i, v : a.verts)
	{
		if (v != b.verts[i]) return false;
	}
	foreach (i, vi : a.face_verts)
	{
		if (vi != b.face_verts[i]) return false;
	}
	foreach (i, &fa : a.faces)
	{
		Face* fb = b.faces.get_ref(i);
		if (fa.start != fb.start
			|| fa.count != fb.count
			|| fa.material != fb.material
			|| fa.smooth_mode != fb.smooth_mode
			|| fa.smooth_angle_deg != fb.smooth_angle_deg
			|| fa.uv_weight != fb.uv_weight
			|| fa.region_id != fb.region_id)
		{
			return false;
		}
	}
	foreach (i, uv : a.uvs)
	{
		if (uv != b.uvs[i]) return false;
	}
	foreach (i, rname : a.region_names)
	{
		if (rname != b.region_names[i]) return false;
	}
	if (!proto_extras_equals(&a.extras, &b.extras)) return false;

	if (a.edge_creases.len() > 0)
	{
		a.edge_creases.@each_entry(; entry)
		{
			if (try bv = b.edge_creases.get(entry.key))
			{
				if (entry.value != bv) return false;
			}
			else
			{
				return false;
			}
		};
	}

	return proto_anims_equals(&a.anims, &b.anims);
}

fn void proto_hash_instance_set(ulong* h, SceneInstanceSet* inst) @local
{
	proto_hash_uint(h, (uint)inst.proto_id);
	proto_hash_vec3d(h, inst.translation);
	proto_hash_vec4d(h, inst.rotation);
	proto_hash_vec3d(h, inst.scale);
	proto_hash_extras(h, &inst.extras);
	proto_hash_sz(h, inst.transforms.len());
	foreach (&tr : inst.transforms)
	{
		proto_hash_vec3d(h, tr.translation);
		proto_hash_vec4d(h, tr.rotation);
		proto_hash_vec3d(h, tr.scale);
		proto_hash_bool(h, tr.has_color);
		if (tr.has_color) proto_hash_vec4f(h, tr.color);
	}
	proto_hash_anims(h, &inst.anims);
}

fn bool instance_set_struct_equals(SceneInstanceSet* a, SceneInstanceSet* b) @local
{
	if (a == b) return true;
	if (a.proto_id != b.proto_id
		|| a.translation != b.translation
		|| a.rotation != b.rotation
		|| a.scale != b.scale
		|| a.transforms.len() != b.transforms.len()
		|| !proto_extras_equals(&a.extras, &b.extras)
		|| !proto_anims_equals(&a.anims, &b.anims))
	{
		return false;
	}
	foreach (i, &ta : a.transforms)
	{
		InstanceTransform* tb = b.transforms.get_ref(i);
		if (ta.translation != tb.translation
			|| ta.rotation != tb.rotation
			|| ta.scale != tb.scale
			|| ta.has_color != tb.has_color
			|| (ta.has_color && ta.color != tb.color))
		{
			return false;
		}
	}
	return true;
}

fn void proto_hash_light(ulong* h, SceneLight* l) @local
{
	proto_hash_uint(h, (uint)l.kind.ordinal);
	proto_hash_vec3f(h, l.color);
	proto_hash_float(h, l.intensity);
	proto_hash_float(h, l.range);
	proto_hash_float(h, l.inner_cone_deg);
	proto_hash_float(h, l.outer_cone_deg);
	proto_hash_vec3d(h, l.translation);
	proto_hash_vec4d(h, l.rotation);
	proto_hash_extras(h, &l.extras);
	proto_hash_anims(h, &l.anims);
}

fn bool light_struct_equals(SceneLight* a, SceneLight* b) @local
{
	if (a == b) return true;
	return a.kind == b.kind
		&& a.color == b.color
		&& a.intensity == b.intensity
		&& a.range == b.range
		&& a.inner_cone_deg == b.inner_cone_deg
		&& a.outer_cone_deg == b.outer_cone_deg
		&& a.translation == b.translation
		&& a.rotation == b.rotation
		&& proto_extras_equals(&a.extras, &b.extras)
		&& proto_anims_equals(&a.anims, &b.anims);
}

fn void proto_hash_camera(ulong* h, SceneCamera* c) @local
{
	proto_hash_float(h, c.fov_deg);
	proto_hash_float(h, c.znear);
	proto_hash_float(h, c.zfar);
	proto_hash_float(h, c.aspect);
	proto_hash_vec3d(h, c.translation);
	proto_hash_vec4d(h, c.rotation);
	proto_hash_extras(h, &c.extras);
	proto_hash_anims(h, &c.anims);
}

fn bool camera_struct_equals(SceneCamera* a, SceneCamera* b) @local
{
	if (a == b) return true;
	return a.fov_deg == b.fov_deg
		&& a.znear == b.znear
		&& a.zfar == b.zfar
		&& a.aspect == b.aspect
		&& a.translation == b.translation
		&& a.rotation == b.rotation
		&& proto_extras_equals(&a.extras, &b.extras)
		&& proto_anims_equals(&a.anims, &b.anims);
}

fn void proto_hash_socket(ulong* h, SceneSocket* s) @local
{
	proto_hash_str(h, s.external_uri);
	proto_hash_uint(h, (uint)s.preview_proto);
	proto_hash_vec3d(h, s.translation);
	proto_hash_vec4d(h, s.rotation);
	proto_hash_vec3d(h, s.scale);
	proto_hash_extras(h, &s.extras);
	proto_hash_anims(h, &s.anims);
}

fn bool socket_struct_equals(SceneSocket* a, SceneSocket* b) @local
{
	if (a == b) return true;
	return a.external_uri == b.external_uri
		&& a.preview_proto == b.preview_proto
		&& a.translation == b.translation
		&& a.rotation == b.rotation
		&& a.scale == b.scale
		&& proto_extras_equals(&a.extras, &b.extras)
		&& proto_anims_equals(&a.anims, &b.anims);
}

fn void proto_hash_group_into(ulong* h, SceneGroup* grp) @local
{
	proto_hash_vec3d(h, grp.translation);
	proto_hash_vec4d(h, grp.rotation);
	proto_hash_vec3d(h, grp.scale);
	proto_hash_extras(h, &grp.extras);
	proto_hash_uint(h, (uint)grp.collider.ordinal);
	proto_hash_bool(h, grp.collider_is_trigger);
	proto_hash_bool(h, grp.collider_proxy != null);
	if (grp.collider_proxy != null) proto_hash_u64(h, polymesh_struct_hash(grp.collider_proxy));
	proto_hash_sz(h, grp.children.len());
	foreach (&c : grp.children)
	{
		proto_hash_str(h, c.name);
		proto_hash_uint(h, (uint)c.kind.ordinal);
		switch (c.kind)
		{
			case MESH:
				proto_hash_u64(h, polymesh_struct_hash(&c.mesh));
			case GROUP:
				proto_hash_bool(h, c.group != null);
				if (c.group != null) proto_hash_group_into(h, c.group);
			case INSTANCES:
				proto_hash_bool(h, c.inst != null);
				if (c.inst != null) proto_hash_instance_set(h, c.inst);
			case LIGHT:
				proto_hash_bool(h, c.light != null);
				if (c.light != null) proto_hash_light(h, c.light);
			case CAMERA:
				proto_hash_bool(h, c.camera != null);
				if (c.camera != null) proto_hash_camera(h, c.camera);
			case SOCKET:
				proto_hash_bool(h, c.socket != null);
				if (c.socket != null) proto_hash_socket(h, c.socket);
		}
	}
	proto_hash_anims(h, &grp.anims);
}

fn ulong scene_group_struct_hash(SceneGroup* grp) @local
{
	ulong h = PROTO_HASH_OFFSET;
	proto_hash_group_into(&h, grp);
	return h;
}

fn bool scene_group_struct_equals(SceneGroup* a, SceneGroup* b) @local
{
	if (a == b) return true;
	if (a.translation != b.translation
		|| a.rotation != b.rotation
		|| a.scale != b.scale
		|| a.collider != b.collider
		|| a.collider_is_trigger != b.collider_is_trigger
		|| (a.collider_proxy == null) != (b.collider_proxy == null)
		|| a.children.len() != b.children.len()
		|| !proto_extras_equals(&a.extras, &b.extras)
		|| !proto_anims_equals(&a.anims, &b.anims))
	{
		return false;
	}
	if (a.collider_proxy != null && !polymesh_struct_equals(a.collider_proxy, b.collider_proxy))
	{
		return false;
	}
	foreach (i, &ca : a.children)
	{
		GroupChild* cb = b.children.get_ref(i);
		if (ca.name != cb.name || ca.kind != cb.kind) return false;
		switch (ca.kind)
		{
			case MESH:
				if (!polymesh_struct_equals(&ca.mesh, &cb.mesh)) return false;
			case GROUP:
				if ((ca.group == null) != (cb.group == null)) return false;
				if (ca.group != null && !scene_group_struct_equals(ca.group, cb.group)) return false;
			case INSTANCES:
				if ((ca.inst == null) != (cb.inst == null)) return false;
				if (ca.inst != null && !instance_set_struct_equals(ca.inst, cb.inst)) return false;
			case LIGHT:
				if ((ca.light == null) != (cb.light == null)) return false;
				if (ca.light != null && !light_struct_equals(ca.light, cb.light)) return false;
			case CAMERA:
				if ((ca.camera == null) != (cb.camera == null)) return false;
				if (ca.camera != null && !camera_struct_equals(ca.camera, cb.camera)) return false;
			case SOCKET:
				if ((ca.socket == null) != (cb.socket == null)) return false;
				if (ca.socket != null && !socket_struct_equals(ca.socket, cb.socket)) return false;
		}
	}
	return true;
}

<*
 Intern a mesh prototype in `self.prototypes`, deduplicating via structural hash and exact equality.
 Clones `src` onto `self.allocator` only on a cache miss.

 @param [&inout] self : "Target scene"
 @param [&in] src : "Source prototype mesh"
 @param name : "Optional prototype label stored on insertion (copied)"
 @require self.allocator != null : "Scene not initialized"
 @require (ulong)self.prototypes.len() < (ulong)INVALID_PROTO : "Prototype table full"

 @return "Prototype id in `self.prototypes`"
*>
fn ProtoId Scene.intern_mesh_prototype(&self, PolyMesh* src, String name = "")
{
	ulong h = polymesh_struct_hash(src);
	foreach (i, &pr : self.prototypes)
	{
		if (pr.kind == MESH && pr.content_hash == h && polymesh_struct_equals(&pr.mesh, src))
		{
			return (ProtoId)i;
		}
	}
	ProtoId id = (ProtoId)self.prototypes.len();
	self.prototypes.push({
		.name = name.len > 0 ? name.copy(self.allocator) : "",
		.kind = MESH,
		.mesh = src.clone(self.allocator),
		.content_hash = h,
	});
	return id;
}

<*
 Intern a group prototype in `self.prototypes`, deduplicating via structural hash and exact equality.
 Clones `src` onto `self.allocator` only on a cache miss.

 @param [&inout] self : "Target scene"
 @param [&in] src : "Source prototype group"
 @param name : "Optional prototype label stored on insertion (copied)"
 @require self.allocator != null : "Scene not initialized"
 @require (ulong)self.prototypes.len() < (ulong)INVALID_PROTO : "Prototype table full"

 @return "Prototype id in `self.prototypes`"
*>
fn ProtoId Scene.intern_group_prototype(&self, SceneGroup* src, String name = "")
{
	ulong h = scene_group_struct_hash(src);
	foreach (i, &pr : self.prototypes)
	{
		if (pr.kind == GROUP && pr.content_hash == h && scene_group_struct_equals(&pr.group, src))
		{
			return (ProtoId)i;
		}
	}
	ProtoId id = (ProtoId)self.prototypes.len();
	self.prototypes.push({
		.name = name.len > 0 ? name.copy(self.allocator) : "",
		.kind = GROUP,
		.group = src.clone(self.allocator),
		.content_hash = h,
	});
	return id;
}

<*
 Intern an external glTF asset reference prototype in `self.prototypes`, deduplicating
 by URI and optional preview geometry.

 @param [&inout] self : "Target scene"
 @param uri : "Non-empty glTF external file URI (copied)"
 @param preview_mesh : "Optional preview mesh when no preview group is given"
 @param preview_group : "Optional preview group (takes precedence over `preview_mesh`)"
 @param name : "Optional prototype label stored on insertion (copied)"
 @require self.allocator != null : "Scene not initialized"
 @require uri.len > 0 : "External URI cannot be empty"
 @require (ulong)self.prototypes.len() < (ulong)INVALID_PROTO : "Prototype table full"

 @return "Prototype id in `self.prototypes`"
*>
fn ProtoId Scene.intern_external_prototype(
	&self,
	String uri,
	PolyMesh* preview_mesh = null,
	SceneGroup* preview_group = null,
	String name = "")
{
	bool has_preview = preview_group != null || preview_mesh != null;
	ProtoKind pkind = preview_group != null ? GROUP : MESH;
	ulong h = PROTO_HASH_OFFSET;
	proto_hash_uint(&h, (uint)ProtoKind.EXTERNAL.ordinal);
	proto_hash_str(&h, uri);
	proto_hash_bool(&h, has_preview);
	if (has_preview)
	{
		proto_hash_uint(&h, (uint)pkind.ordinal);
		proto_hash_u64(&h, pkind == GROUP ? scene_group_struct_hash(preview_group) : polymesh_struct_hash(preview_mesh));
	}

	foreach (i, &pr : self.prototypes)
	{
		if (pr.kind != EXTERNAL || pr.content_hash != h || pr.external_uri != uri) continue;
		if (pr.has_preview != has_preview) continue;
		if (!has_preview) return (ProtoId)i;
		if (pr.preview_kind != pkind) continue;
		if (pkind == GROUP)
		{
			if (scene_group_struct_equals(&pr.group, preview_group)) return (ProtoId)i;
		}
		else if (polymesh_struct_equals(&pr.mesh, preview_mesh))
		{
			return (ProtoId)i;
		}
	}

	ProtoId id = (ProtoId)self.prototypes.len();
	ScenePrototype entry = {
		.name = name.len > 0 ? name.copy(self.allocator) : "",
		.kind = EXTERNAL,
		.external_uri = uri.copy(self.allocator),
		.has_preview = has_preview,
		.preview_kind = pkind,
		.content_hash = h,
	};
	if (has_preview)
	{
		if (pkind == GROUP)
		{
			entry.group = preview_group.clone(self.allocator);
		}
		else
		{
			entry.mesh = preview_mesh.clone(self.allocator);
		}
	}
	self.prototypes.push(entry);
	return id;
}

<*
 Look up a prototype by `id`, returning a borrowed pointer invalid after scene mutations.

 @param [&inout] self : "Scene to search"
 @param id : "Prototype id"

 @return "Borrowed pointer to the prototype"
 @return? PART_NOT_FOUND
*>
fn ScenePrototype*? Scene.find_prototype(&self, ProtoId id)
{
	if (id == INVALID_PROTO || (ulong)id >= (ulong)self.prototypes.len()) return PART_NOT_FOUND~;
	return self.prototypes.get_ref((sz)id);
}

<*
 Insert or replace a named instanced placement set in `self`, taking ownership of `inst`.

 Moves directly when `inst.allocator == self.allocator`; otherwise clones onto
 `self.allocator` and frees `inst`. Removes any same-named part or group.

 @param [&inout] self : "Target scene"
 @param name : "Instance set name (copied)"
 @param inst : "Owned instance set moved into the scene"
 @param hidden : "Mark instance set hidden from export/render/lint"
 @require name.len > 0 : "Instance set name cannot be empty"
*>
fn void Scene.set_instance_set(&self, String name, SceneInstanceSet inst, bool hidden = false)
{
	// Copy `name` up front so removing a same-named part/group or freeing `last_part` cannot invalidate it.
	String owned = name.copy(self.allocator);
	(void)self.remove_part(owned);
	(void)self.remove_group(owned);

	SceneInstanceSet stored = inst;
	if (inst.allocator != self.allocator)
	{
		stored = inst.clone(self.allocator);
		inst.free();
	}

	if (try idx = self.instance_map[owned])
	{
		self.instances[idx].inst.free();
		self.instances[idx].inst = stored;
		self.instances[idx].hidden = hidden;
		alloc::free(self.allocator, owned);
		owned = self.instances[idx].name;
	}
	else
	{
		sz idx = self.instances.len();
		self.instances.push({ .name = owned, .inst = stored, .hidden = hidden });
		self.instance_map[owned] = idx;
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
 Look up a named instanced placement set, returning a borrowed pointer invalid after scene mutations.

 @param [&inout] self : "Scene to search"
 @param name : "Instance set name"

 @return "Borrowed pointer to the named instance set"
 @return? INSTANCE_NOT_FOUND
*>
fn SceneNamedInstanceSet*? Scene.find_instance_set(&self, String name)
{
	sz idx = self.instance_map[name] ?? INSTANCE_NOT_FOUND~!;
	return self.instances.get_ref(idx);
}

<*
 Remove and free a named instanced placement set, preserving order of remaining sets.

 @param [&inout] self : "Target scene"
 @param name : "Instance set name to delete"

 @return "True if the instance set existed and was removed"
*>
fn bool Scene.remove_instance_set(&self, String name)
{
	sz? idx = self.instance_map[name];
	if (catch idx) return false;

	bool was_last = self.last_part == name;
	(void)self.instance_map.remove(name);
	alloc::free(self.allocator, self.instances[idx].name);
	self.instances[idx].inst.free();
	self.instances.remove_at(idx);

	for (sz i = idx; i < self.instances.len(); i++)
	{
		self.instance_map[self.instances[i].name] = i;
	}

	if (was_last)
	{
		scene_refresh_last_part(self);
	}
	return true;
}

<*
 Insert or replace a named light in `self`, taking ownership of `light`.

 Moves directly when `light.allocator == self.allocator`; otherwise clones onto
 `self.allocator` and frees `light`. Callers must not call `light.free()` afterwards.

 @param [&inout] self : "Target scene"
 @param name : "Light name (copied)"
 @param light : "Owned light moved into the scene"
 @param hidden : "Mark light hidden from export/render"
 @require self.allocator != null : "Scene not initialized"
 @require name.len > 0 : "Light name cannot be empty"
*>
fn void Scene.set_light(&self, String name, SceneLight light, bool hidden = false)
{
	String owned = name.copy(self.allocator);
	SceneLight stored = light;
	if (light.allocator != self.allocator)
	{
		stored = light.clone(self.allocator);
		light.free();
	}
	if (try idx = self.light_map[owned])
	{
		self.lights[idx].light.free();
		self.lights[idx].light = stored;
		self.lights[idx].hidden = hidden;
		alloc::free(self.allocator, owned);
		return;
	}
	sz idx = self.lights.len();
	self.lights.push({ .name = owned, .light = stored, .hidden = hidden });
	self.light_map[owned] = idx;
}

<*
 Look up a named light, returning a borrowed pointer invalid after scene mutations.

 @param [&inout] self : "Scene to search"
 @param name : "Light name"

 @return "Borrowed pointer to the named light"
 @return? LIGHT_NOT_FOUND
*>
fn SceneNamedLight*? Scene.find_light(&self, String name)
{
	sz idx = self.light_map[name] ?? LIGHT_NOT_FOUND~!;
	return self.lights.get_ref(idx);
}

<*
 Remove and free a named light, preserving order of remaining lights.

 @param [&inout] self : "Target scene"
 @param name : "Light name to delete"

 @return "True if the light existed and was removed"
*>
fn bool Scene.remove_light(&self, String name)
{
	sz? idx = self.light_map[name];
	if (catch idx) return false;

	(void)self.light_map.remove(name);
	alloc::free(self.allocator, self.lights[idx].name);
	self.lights[idx].light.free();
	self.lights.remove_at(idx);

	for (sz i = idx; i < self.lights.len(); i++)
	{
		self.light_map[self.lights[i].name] = i;
	}
	return true;
}

<*
 Insert or replace a named camera in `self`, taking ownership of `cam`.

 Moves directly when `cam.allocator == self.allocator`; otherwise clones onto
 `self.allocator` and frees `cam`. Callers must not call `cam.free()` afterwards.

 @param [&inout] self : "Target scene"
 @param name : "Camera name (copied)"
 @param cam : "Owned camera moved into the scene"
 @param hidden : "Mark camera hidden from export/render"
 @require self.allocator != null : "Scene not initialized"
 @require name.len > 0 : "Camera name cannot be empty"
*>
fn void Scene.set_camera(&self, String name, SceneCamera cam, bool hidden = false)
{
	String owned = name.copy(self.allocator);
	SceneCamera stored = cam;
	if (cam.allocator != self.allocator)
	{
		stored = cam.clone(self.allocator);
		cam.free();
	}
	if (try idx = self.camera_map[owned])
	{
		self.cameras[idx].camera.free();
		self.cameras[idx].camera = stored;
		self.cameras[idx].hidden = hidden;
		alloc::free(self.allocator, owned);
		return;
	}
	sz idx = self.cameras.len();
	self.cameras.push({ .name = owned, .camera = stored, .hidden = hidden });
	self.camera_map[owned] = idx;
}

<*
 Look up a named camera, returning a borrowed pointer invalid after scene mutations.

 @param [&inout] self : "Scene to search"
 @param name : "Camera name"

 @return "Borrowed pointer to the named camera"
 @return? CAMERA_NOT_FOUND
*>
fn SceneNamedCamera*? Scene.find_camera(&self, String name)
{
	sz idx = self.camera_map[name] ?? CAMERA_NOT_FOUND~!;
	return self.cameras.get_ref(idx);
}

<*
 Remove and free a named camera, preserving order of remaining cameras.

 @param [&inout] self : "Target scene"
 @param name : "Camera name to delete"

 @return "True if the camera existed and was removed"
*>
fn bool Scene.remove_camera(&self, String name)
{
	sz? idx = self.camera_map[name];
	if (catch idx) return false;

	(void)self.camera_map.remove(name);
	alloc::free(self.allocator, self.cameras[idx].name);
	self.cameras[idx].camera.free();
	self.cameras.remove_at(idx);

	for (sz i = idx; i < self.cameras.len(); i++)
	{
		self.camera_map[self.cameras[i].name] = i;
	}
	return true;
}

<*
 Insert or replace a named attachment socket in `self`, taking ownership of `sock`.

 Moves directly when `sock.allocator == self.allocator`; otherwise clones onto
 `self.allocator` and frees `sock`. Callers must not call `sock.free()` afterwards.

 @param [&inout] self : "Target scene"
 @param name : "Socket name (copied)"
 @param sock : "Owned socket moved into the scene"
 @param hidden : "Mark socket hidden from export/render"
 @require self.allocator != null : "Scene not initialized"
 @require name.len > 0 : "Socket name cannot be empty"
*>
fn void Scene.set_socket(&self, String name, SceneSocket sock, bool hidden = false)
{
	String owned = name.copy(self.allocator);
	SceneSocket stored = sock;
	if (sock.allocator != self.allocator)
	{
		stored = sock.clone(self.allocator);
		sock.free();
	}
	if (try idx = self.socket_map[owned])
	{
		self.sockets[idx].socket.free();
		self.sockets[idx].socket = stored;
		self.sockets[idx].hidden = hidden;
		alloc::free(self.allocator, owned);
		return;
	}
	sz idx = self.sockets.len();
	self.sockets.push({ .name = owned, .socket = stored, .hidden = hidden });
	self.socket_map[owned] = idx;
}

<*
 Look up a named attachment socket, returning a borrowed pointer invalid after scene mutations.

 @param [&inout] self : "Scene to search"
 @param name : "Socket name"

 @return "Borrowed pointer to the named socket"
 @return? SOCKET_NOT_FOUND
*>
fn SceneNamedSocket*? Scene.find_socket(&self, String name)
{
	sz idx = self.socket_map[name] ?? SOCKET_NOT_FOUND~!;
	return self.sockets.get_ref(idx);
}

<*
 Remove and free a named attachment socket, preserving order of remaining sockets.

 @param [&inout] self : "Target scene"
 @param name : "Socket name to delete"

 @return "True if the socket existed and was removed"
*>
fn bool Scene.remove_socket(&self, String name)
{
	sz? idx = self.socket_map[name];
	if (catch idx) return false;

	(void)self.socket_map.remove(name);
	alloc::free(self.allocator, self.sockets[idx].name);
	self.sockets[idx].socket.free();
	self.sockets.remove_at(idx);

	for (sz i = idx; i < self.sockets.len(); i++)
	{
		self.socket_map[self.sockets[i].name] = i;
	}
	return true;
}

<*
 Insert or replace a named skeleton, moving ownership into `self`.

 @param [&inout] self : "Target scene"
 @param name : "Skeleton name (copied)"
 @param skel : "Owned skeleton moved into the scene"
 @param hidden : "Mark skeleton hidden from standalone export/overlay"
 @require self.allocator != null : "Scene not initialized"
 @require name.len > 0 : "Skeleton name cannot be empty"
*>
fn void Scene.set_skeleton(&self, String name, SceneSkeleton skel, bool hidden = false)
{
	String owned = name.copy(self.allocator);
	SceneSkeleton stored = skel;
	if (skel.allocator != self.allocator)
	{
		stored = skel.clone(self.allocator);
		skel.free();
	}
	stored.set_name(owned);
	if (try idx = self.skeleton_map[owned])
	{
		self.skeletons[idx].skeleton.free();
		self.skeletons[idx].skeleton = stored;
		self.skeletons[idx].hidden = hidden;
		alloc::free(self.allocator, owned);
		return;
	}
	sz idx = self.skeletons.len();
	self.skeletons.push({ .name = owned, .skeleton = stored, .hidden = hidden });
	self.skeleton_map[owned] = idx;
}

<*
 Look up a named skeleton, returning a borrowed pointer invalid after scene mutations.

 @param [&inout] self : "Scene to search"
 @param name : "Skeleton name"

 @return "Borrowed pointer to the named skeleton"
 @return? SKELETON_NOT_FOUND
*>
fn SceneNamedSkeleton*? Scene.find_skeleton(&self, String name)
{
	sz idx = self.skeleton_map[name] ?? SKELETON_NOT_FOUND~!;
	return self.skeletons.get_ref(idx);
}

<*
 Remove and free a named skeleton, preserving insertion order of remaining skeletons.

 @param [&inout] self : "Target scene"
 @param name : "Skeleton name to delete"

 @return "True if the skeleton existed and was removed"
*>
fn bool Scene.remove_skeleton(&self, String name)
{
	sz? idx = self.skeleton_map[name];
	if (catch idx) return false;

	(void)self.skeleton_map.remove(name);
	alloc::free(self.allocator, self.skeletons[idx].name);
	self.skeletons[idx].skeleton.free();
	self.skeletons.remove_at(idx);

	for (sz i = idx; i < self.skeletons.len(); i++)
	{
		self.skeleton_map[self.skeletons[i].name] = i;
	}
	return true;
}

fn WorldCameraPose world_camera_pose_from_matrix(Mat4d world_mat, float fov_deg) @local
{
	Vec3d pos = world_mat.mul_point({ 0.0, 0.0, 0.0 });
	Vec3d fwd = kmath::vec3d_safe_norm(world_mat.mul_dir({ 0.0, 0.0, -1.0 }));
	if (fwd.dot(fwd) <= 0.5) fwd = { 0.0, 0.0, -1.0 };
	return {
		.pos = kmath::vec3d_to_f(pos),
		.target = kmath::vec3d_to_f(pos + fwd),
		.fov_deg = fov_deg,
	};
}

fn WorldCameraPose? find_camera_pose_in_group(SceneGroup* grp, Mat4d parent_xform, String name) @local
{
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case CAMERA:
				if (c.camera != null && c.name == name)
				{
					return world_camera_pose_from_matrix(cur.mul(c.camera.local_matrix()), c.camera.fov_deg);
				}
			case GROUP:
				if (c.group != null)
				{
					if (try pose = find_camera_pose_in_group(c.group, cur, name)) return pose;
				}
			case MESH:
			case INSTANCES:
			case LIGHT:
			case SOCKET:
				break;
		}
	}
	return PART_NOT_FOUND~;
}

<*
 Resolve the world-space pose of a visible camera named `name`, checking root
 `self.cameras` first and then recursing through visible `self.groups`.

 @param [&in] self : "Scene to search"
 @param name : "Camera name"

 @return "World-space position, forward target, and vertical FOV"
 @return? PART_NOT_FOUND
*>
fn WorldCameraPose? Scene.find_camera_world_pose(&self, String name)
{
	if (try idx = self.camera_map[name])
	{
		SceneNamedCamera* nc = self.cameras.get_ref(idx);
		if (!nc.hidden)
		{
			return world_camera_pose_from_matrix(nc.camera.local_matrix(), nc.camera.fov_deg);
		}
	}
	Mat4d ident = kmath::mat4d_identity();
	foreach (&g : self.groups)
	{
		if (g.hidden) continue;
		if (try pose = find_camera_pose_in_group(&g.group, ident, name)) return pose;
	}
	return PART_NOT_FOUND~;
}

<*
 Return true if a root part, root group, or root instance set with `name` exists in `self`.

 @param [&in] self : "Scene to query"
 @param name : "Part, group, or instance set name"

 @return "True when found"
*>
fn bool Scene.has_item(&self, String name)
{
	return self.part_map.has_key(name) || self.group_map.has_key(name) || self.instance_map.has_key(name);
}

<*
 Set the visibility flag on a named part, group, instance set, light, camera, or socket.

 @param [&inout] self : "Target scene"
 @param name : "Scene item name"
 @param hidden : "True to hide, false to show"

 @return "True if the named item existed"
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
	if (try idx = self.instance_map[name])
	{
		self.instances[idx].hidden = hidden;
		if (hidden && self.last_part == name) scene_refresh_last_part(self);
		return true;
	}
	if (try idx = self.light_map[name])
	{
		self.lights[idx].hidden = hidden;
		return true;
	}
	if (try idx = self.camera_map[name])
	{
		self.cameras[idx].hidden = hidden;
		return true;
	}
	if (try idx = self.socket_map[name])
	{
		self.sockets[idx].hidden = hidden;
		return true;
	}
	if (try idx = self.skeleton_map[name])
	{
		self.skeletons[idx].hidden = hidden;
		return true;
	}
	return false;
}

<*
 Return true if at least one visible root part, visible group, or visible instance set contains non-empty geometry.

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
		if (!g.hidden && g.group.has_geometry(self)) return true;
	}
	foreach (&ni : self.instances)
	{
		if (!ni.hidden && ni.inst.has_geometry(self)) return true;
	}
	return false;
}

<*
 Compute the combined bounding box across all visible parts, groups, and instance sets in `self`.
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
	Mat4d ident = kmath::mat4d_identity();
	foreach (&g : self.groups)
	{
		if (g.hidden) continue;
		box.merge(g.group.aabb(ident, self));
	}
	foreach (&ni : self.instances)
	{
		if (ni.hidden) continue;
		box.merge(ni.inst.aabb(self));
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
 Retarget all currently registered implicit `"default"` bindings in `self` to `clip_name`.

 @param [&inout] self : "Scene whose implicit bindings are retargeted"
 @param clip_name : "Target clip name"
 @require self.allocator != null : "Scene not initialized"
 @require clip_name.len > 0 : "Clip name cannot be empty"
*>
fn void Scene.adopt_implicit_clip(&self, String clip_name)
{
	foreach (&p : self.parts)
	{
		foreach (&b : p.mesh.anims) b.adopt_implicit_clip(clip_name);
	}
	foreach (&g : self.groups)
	{
		g.group.adopt_implicit_clip(clip_name);
	}
	foreach (&ni : self.instances)
	{
		ni.inst.adopt_implicit_clip(clip_name);
	}
	foreach (&nl : self.lights)
	{
		nl.light.adopt_implicit_clip(clip_name);
	}
	foreach (&nc : self.cameras)
	{
		nc.camera.adopt_implicit_clip(clip_name);
	}
	foreach (&ns : self.sockets)
	{
		ns.socket.adopt_implicit_clip(clip_name);
	}
	foreach (&nsk : self.skeletons)
	{
		nsk.skeleton.adopt_implicit_clip(clip_name);
	}
	foreach (&ma : self.mat_anims)
	{
		ma.binding.adopt_implicit_clip(clip_name);
	}
}

<*
 Return true if any root part, group subtree, instance set, light, camera, socket, or material in `self` has an attached animation binding.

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
	foreach (&ni : self.instances)
	{
		if (ni.inst.has_animations()) return true;
	}
	foreach (&nl : self.lights)
	{
		if (nl.light.has_animations()) return true;
	}
	foreach (&nc : self.cameras)
	{
		if (nc.camera.has_animations()) return true;
	}
	foreach (&ns : self.sockets)
	{
		if (ns.socket.has_animations()) return true;
	}
	foreach (&nsk : self.skeletons)
	{
		if (nsk.skeleton.has_animations()) return true;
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
					case MESH:      return c.mesh.has_animations();
					case GROUP:     return c.group != null && c.group.has_animations();
					case INSTANCES: return c.inst != null && c.inst.has_animations();
					case LIGHT:     return c.light != null && c.light.has_animations();
					case CAMERA:    return c.camera != null && c.camera.has_animations();
					case SOCKET:    return c.socket != null && c.socket.has_animations();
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
		if (try iidx = self.instance_map[node_path])
		{
			if (self.instances[iidx].inst.has_animations()) return true;
		}
		if (try lidx = self.light_map[node_path])
		{
			if (self.lights[lidx].light.has_animations()) return true;
		}
		if (try cidx = self.camera_map[node_path])
		{
			if (self.cameras[cidx].camera.has_animations()) return true;
		}
		if (try sidx = self.socket_map[node_path])
		{
			if (self.sockets[sidx].socket.has_animations()) return true;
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
		if (try sidx = self.skeleton_map[root])
		{
			if (try jidx = self.skeletons[sidx].skeleton.find_joint(rest))
			{
				return self.skeletons[sidx].skeleton.joints[jidx].anims.len() > 0;
			}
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
	bool has_implicit_clip;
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
	float delay,
	bool implicit_clip) @local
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
			.has_implicit_clip = implicit_clip,
		});
		target_clip = clips.get_ref(clips.len() - 1);
	}
	else if (implicit_clip)
	{
		target_clip.has_implicit_clip = true;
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
			add_pending_anim_channel(clips, clip_name, fb_ch, track_dur, eff_loop, b.delay, b.implicit_clip);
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
				add_pending_anim_channel(clips, clip_name, ch, track_dur, eff_loop, b.delay, b.implicit_clip);
			}
			continue;
		}

		AnimChannel ch = materialize_track_channel(
			tr, target_path, src_dur, eff_loop, b.phase, b.speed, b.delay,
			eff_space, rest_pos, rest_rot, rest_scale, self.allocator);
		add_pending_anim_channel(clips, clip_name, ch, track_dur, eff_loop, b.delay, b.implicit_clip);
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
			case INSTANCES:
				if (c.inst != null)
				{
					foreach (&b : c.inst.anims)
					{
						scene_materialize_binding(
							self, b, child_path, true, null,
							c.inst.translation, c.inst.rotation, c.inst.scale,
							clips, warnings_out, fb_lookup, fb_ctx);
					}
				}
			case LIGHT:
				if (c.light != null)
				{
					foreach (&b : c.light.anims)
					{
						scene_materialize_binding(
							self, b, child_path, true, null,
							c.light.translation, c.light.rotation, ident_scale,
							clips, warnings_out, fb_lookup, fb_ctx);
					}
				}
			case CAMERA:
				if (c.camera != null)
				{
					foreach (&b : c.camera.anims)
					{
						scene_materialize_binding(
							self, b, child_path, true, null,
							c.camera.translation, c.camera.rotation, ident_scale,
							clips, warnings_out, fb_lookup, fb_ctx);
					}
				}
			case SOCKET:
				if (c.socket != null)
				{
					foreach (&b : c.socket.anims)
					{
						scene_materialize_binding(
							self, b, child_path, true, null,
							c.socket.translation, c.socket.rotation, c.socket.scale,
							clips, warnings_out, fb_lookup, fb_ctx);
					}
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

	foreach (&ni : self.instances)
	{
		foreach (&b : ni.inst.anims)
		{
			scene_materialize_binding(
				self, b, ni.name, true, null,
				ni.inst.translation, ni.inst.rotation, ni.inst.scale,
				&clips, warnings_out, fb_lookup, fb_ctx);
		}
	}

	foreach (&nl : self.lights)
	{
		foreach (&b : nl.light.anims)
		{
			scene_materialize_binding(
				self, b, nl.name, true, null,
				nl.light.translation, nl.light.rotation, ident_scale,
				&clips, warnings_out, fb_lookup, fb_ctx);
		}
	}

	foreach (&nc : self.cameras)
	{
		foreach (&b : nc.camera.anims)
		{
			scene_materialize_binding(
				self, b, nc.name, true, null,
				nc.camera.translation, nc.camera.rotation, ident_scale,
				&clips, warnings_out, fb_lookup, fb_ctx);
		}
	}

	foreach (&ns : self.sockets)
	{
		foreach (&b : ns.socket.anims)
		{
			scene_materialize_binding(
				self, b, ns.name, true, null,
				ns.socket.translation, ns.socket.rotation, ns.socket.scale,
				&clips, warnings_out, fb_lookup, fb_ctx);
		}
	}

	foreach (&nsk : self.skeletons)
	{
		foreach (&j : nsk.skeleton.joints)
		{
			if (j.anims.len() == 0) continue;
			String joint_path = string::tformat("%s/%s", nsk.name, j.name);
			foreach (&b : j.anims)
			{
				// Keep joint channels in model-axis pose space; glTF export transforms them into bone-local frame.
				scene_materialize_binding(
					self, b, joint_path, true, null,
					{ 0.0, 0.0, 0.0 }, ident_rot, ident_scale,
					&clips, warnings_out, fb_lookup, fb_ctx);
			}
		}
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

	if (warnings_out != null && self.animations.len() > 1)
	{
		bool has_generated_default = false;
		foreach (&a : self.animations)
		{
			if (a.generated && a.name == "default")
			{
				has_generated_default = true;
				break;
			}
		}
		bool has_implicit_default = false;
		if (has_generated_default)
		{
			foreach (&pclip : clips)
			{
				if (pclip.name == "default" && pclip.has_implicit_clip && pclip.channels.len() > 0)
				{
					has_implicit_default = true;
					break;
				}
			}
		}
		if (has_implicit_default)
		{
			push_scene_anim_warning(
				warnings_out,
				"clip 'default' contains implicit animation binding(s) alongside named clip(s); call clip(\"<name>\") or pass clip=\"<name>\" to anim() to unify them"
			);
		}
	}
}
