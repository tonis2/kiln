<*
 Scene container holding named geometry parts, materials, and export defaults.

 Supports deep cloning so the evaluator can roll back cleanly on script errors
 or restore named checkpoints without aliasing mesh buffers.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import kiln::kmath;

excuse PART_NOT_FOUND, MATERIAL_NOT_FOUND;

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

<* One named part inside a `Scene`. *>
struct ScenePart
{
	String name;              // owned by `Scene.allocator`
	PolyMesh mesh;            // owned geometry
	bool hidden;              // skipped during scene export/render when true
}

<* Mutable modeling scene holding insertion-ordered parts and materials. *>
struct Scene
{
	Allocator allocator;              // owner of all strings, maps, and parts
	List {MaterialDef} materials;     // slot 0 is always `"default"`
	HashMap {String, MatId} mat_map;  // material name -> slot id
	List {ScenePart} parts;           // insertion-ordered scene parts
	HashMap {String, sz} part_map;    // part name -> index in `parts`
	String last_part;                 // most recently created/modified part name (owned)
	bool default_smooth;              // scene-wide default shading
	float default_smooth_angle;       // scene-wide default crease angle in degrees
	PivotMode default_pivot;          // scene-wide default export pivot mode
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
	}
	self.parts.free();
	self.part_map.free();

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
		};
		copy.parts.push(dp);
		copy.part_map[dp.name] = i;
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
	if (try idx = self.part_map[name])
	{
		self.parts[idx].mesh.free();
		self.parts[idx].mesh = mesh;
		self.parts[idx].hidden = hidden;
	}
	else
	{
		sz idx = self.parts.len();
		String owned = name.copy(self.allocator);
		self.parts.push({ .name = owned, .mesh = mesh, .hidden = hidden });
		self.part_map[owned] = idx;
	}

	if (!hidden)
	{
		if (self.last_part.len > 0) alloc::free(self.allocator, self.last_part);
		self.last_part = name.copy(self.allocator);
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
	sz? maybe_idx = self.part_map[name];
	if (catch maybe_idx) return false;
	sz idx = maybe_idx;

	bool was_last = self.last_part == name;
	(void)self.part_map.remove(name);
	alloc::free(self.allocator, self.parts[idx].name);
	self.parts[idx].mesh.free();
	self.parts.remove_at(idx);

	// Rebuild shifted indices.
	for (sz i = idx; i < self.parts.len(); i++)
	{
		self.part_map[self.parts[i].name] = i;
	}

	if (was_last)
	{
		if (self.last_part.len > 0) alloc::free(self.allocator, self.last_part);
		self.last_part = "";
		for (sz i = self.parts.len() - 1; i >= 0; i--)
		{
			if (!self.parts[i].hidden)
			{
				self.last_part = self.parts[i].name.copy(self.allocator);
				break;
			}
		}
	}
	return true;
}

<*
 Compute the combined bounding box across all visible parts in `self`.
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
	return box;
}
