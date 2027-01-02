<*
 Double-precision polygonal mesh (`PolyMesh`) and triangulated float render snapshot (`TriMesh`).

 Faces are stored as slices into a single flat `face_verts` buffer so n-gons survive
 modeling ops (`bevel`, `inset`, `subsurf`) without per-face heap allocations.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Index into `Scene.materials`; `0` is always the default neutral grey material. *>
typedef MatId @constinit = uint;

<* 1-based index into `PolyMesh.region_names`; `0` denotes an untagged face. *>
typedef RegionId @constinit = ushort;

<* Maximum distinct region tag names interned per `PolyMesh`. *>
const sz MAX_REGION_TAGS = 65534;

<* Internal separator joining canonical sorted multi-tag sets inside `PolyMesh.region_names`. *>
const char REGION_TAG_SEP = '\x1f';

<* Principal coordinate axis in native Y-up space. *>
enum Axis : char
{
	X,
	Y,
	Z,
}

<* Alignment anchor along an axis. *>
enum AlignMode : char
{
	MIN,
	CENTER,
	MAX,
}

<* Returned by `parse_collider_mode` for an unrecognized mode name. *>
excuse INVALID_COLLIDER_MODE;

<* Export origin placement mode for a part's glTF node. *>
enum PivotMode : char
{
	ORIGIN,
	CENTER,
	BASE,
	CUSTOM,
}

<* Authored physics collider shape emitted during `.glb` export (`NONE` = omit). *>
enum ColliderMode : char (String label_str)
{
	NONE    { "none" },
	BOX     { "box" },
	SPHERE  { "sphere" },
	CAPSULE { "capsule" },
	CONVEX  { "convex" },
	MESH    { "mesh" },
}

<*
 Parse a collider mode name (ASCII case-insensitive): `none`, `box`, `sphere`, `capsule`,
 `convex` / `quickhull` / `hull`, or `mesh`.

 @param [in] name : "Mode name string"

 @return "Parsed `ColliderMode`"
 @return? INVALID_COLLIDER_MODE
*>
fn ColliderMode? parse_collider_mode(String name) => @pool()
{
	switch (name.to_lower_tcopy())
	{
		case "none": return NONE;
		case "box": return BOX;
		case "sphere": return SPHERE;
		case "capsule": return CAPSULE;
		case "convex":
		case "hull":
		case "quickhull":
			return CONVEX;
		case "mesh": return MESH;
		default: return INVALID_COLLIDER_MODE~;
	}
}

<*
 Return the canonical lowercase name of a `ColliderMode`.

 @param self : "Collider mode"

 @return "Canonical lowercase label"
*>
fn String ColliderMode.label(self) => self.label_str;

<* Per-face normal shading override (`INHERIT` uses `PolyMesh.smooth_shading` / `smooth_angle_deg`). *>
enum FaceSmoothMode : char
{
	INHERIT,
	FLAT,
	SMOOTH,
}

<* Minimum valid per-face UV texel density weight multiplier. *>
const float MIN_UV_WEIGHT = 0.1f;

<* Maximum valid per-face UV texel density weight multiplier. *>
const float MAX_UV_WEIGHT = 8.0f;

<* Minimum explicit edge crease weight treated as a hard shading seam during triangulation. *>
const float CREASE_SHARP_NORMAL_THRESHOLD = 0.5f;

<* One polygon face slicing `PolyMesh.face_verts[start:count]`. *>
struct Face
{
	sz start;                   // first index in `PolyMesh.face_verts`
	sz count;                   // vertex count (>= 3)
	MatId material;             // material slot for this face
	FaceSmoothMode smooth_mode; // per-face shading override (`INHERIT` falls back to mesh settings)
	float smooth_angle_deg;     // crease angle in degrees when `smooth_mode == SMOOTH`
	float uv_weight;            // UV texel density multiplier (`<= 0` defaults to `1.0`)
	RegionId region_id;         // 1-based anatomical/semantic region tag (`0` = untagged)
}

<* Single key-value entry stored inside `NodeExtras`. *>
struct ExtraEntry
{
	String key;       // owned by `NodeExtras.allocator`
	String json_val;  // compact valid JSON value literal owned by `NodeExtras.allocator`
}

<* Insertion-ordered glTF node `extras` key-value map. *>
struct NodeExtras
{
	Allocator allocator;       // owner of `entries` and all stored strings
	List {ExtraEntry} entries; // unique keys in insertion order
}

<*
 Append `s` as a double-quoted JSON string literal with standard escapes into `out`.

 @param [&inout] out : "Destination dynamic string"
 @param s : "Raw UTF-8 text to quote and escape"
*>
fn void append_json_escaped_string(DString* out, String s)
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
				if ((uint)ch < 0x20u)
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

<*
 Initialize an empty `NodeExtras` map backed by `allocator`.

 @param [&out] self : "Extras map to initialize"
 @param [&inout] allocator : "Owner allocator for keys and JSON values"
*>
fn void NodeExtras.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.entries.init(allocator);
}

<*
 Release every owned key, value, and list buffer in `self`.

 @param [&inout] self : "Extras map to free"
*>
fn void NodeExtras.free(&self)
{
	if (self.allocator != null)
	{
		foreach (&e : self.entries)
		{
			if (e.key.len > 0) alloc::free(self.allocator, e.key);
			if (e.json_val.len > 0) alloc::free(self.allocator, e.json_val);
		}
		self.entries.free();
	}
	*self = {};
}

<*
 Remove all key-value entries from `self` while keeping allocated capacity.

 @param [&inout] self : "Extras map to clear"
*>
fn void NodeExtras.clear(&self)
{
	if (self.allocator != null)
	{
		foreach (&e : self.entries)
		{
			if (e.key.len > 0) alloc::free(self.allocator, e.key);
			if (e.json_val.len > 0) alloc::free(self.allocator, e.json_val);
		}
	}
	self.entries.clear();
}

<*
 Return true when `self` holds no key-value entries.

 @param [&in] self : "Extras map to inspect"

 @return "True if empty"
*>
fn bool NodeExtras.is_empty(&self) @inline => self.entries.len() == 0;

<*
 Insert or update `key` with a pre-validated compact JSON literal `json_val`.

 @param [&inout] self : "Target extras map"
 @param key : "Non-empty property key (copied)"
 @param json_val : "Compact valid JSON literal (copied)"
 @require self.allocator != null : "NodeExtras not initialized"
 @require key.len > 0 : "Extras key cannot be empty"
 @require json_val.len > 0 : "Extras JSON value cannot be empty"
*>
fn void NodeExtras.set(&self, String key, String json_val)
{
	foreach (&e : self.entries)
	{
		if (e.key == key)
		{
			String copied = json_val.copy(self.allocator);
			if (e.json_val.len > 0) alloc::free(self.allocator, e.json_val);
			e.json_val = copied;
			return;
		}
	}
	self.entries.push({
		.key = key.copy(self.allocator),
		.json_val = json_val.copy(self.allocator),
	});
}

<*
 Merge every entry from `other` into `self`, overwriting matching keys in place.

 @param [&inout] self : "Destination extras map"
 @param [&in] other : "Source extras map"
 @require self.allocator != null : "NodeExtras not initialized"
*>
fn void NodeExtras.merge_from(&self, NodeExtras* other)
{
	if (self == other) return;
	foreach (&e : other.entries)
	{
		self.set(e.key, e.json_val);
	}
}

<*
 Deep-copy `self` onto `allocator`.

 @param [&in] self : "Source extras map"
 @param [&inout] allocator : "Owner allocator for the copy"

 @return "Independent copy of `self`"
*>
fn NodeExtras NodeExtras.clone(&self, Allocator allocator)
{
	NodeExtras copy;
	copy.init(allocator);
	copy.merge_from(self);
	return copy;
}

<*
 Serialize `self` into a compact JSON object string (or `""` when empty).

 @param [&in] self : "Extras map to serialize"
 @param [&inout] allocator : "Owner allocator for the returned string"

 @return "Owned JSON object string (`""` when empty)"
*>
fn String NodeExtras.to_json(&self, Allocator allocator)
{
	if (self.entries.len() == 0) return "";
	DString out;
	out.init(allocator, 64);
	defer out.free();
	out.append_char('{');
	foreach (i, &e : self.entries)
	{
		if (i > 0) out.append_char(',');
		append_json_escaped_string(&out, e.key);
		out.append_char(':');
		out.append_string(e.json_val);
	}
	out.append_char('}');
	return out.copy_str(allocator);
}

<* Semantics of per-vertex color data stored in `vcolors` / `colors`. *>
enum VColorMode : char
{
	MASK,
	TINT,
}

<*
 Return the neutral identity color for `self` (`{ 0, 0, 0, 1 }` for `MASK`, `{ 1, 1, 1, 1 }` for `TINT`).

 @param self : "Vertex color mode"

 @return "Neutral RGBA linear vertex color"
*>
fn Vec4f VColorMode.neutral(self) @inline => self == TINT ? (Vec4f){ 1.0f, 1.0f, 1.0f, 1.0f } : (Vec4f){ 0.0f, 0.0f, 0.0f, 1.0f };

<*
 Double-precision n-gon mesh. Owns its lists through `allocator`.
*>
struct PolyMesh
{
	Allocator allocator;         // owner of all dynamic buffers
	List {Vec3d} verts;          // 3D vertices in native Y-up meters
	List {uint} face_verts;      // flat polygon loop vertex indices
	List {Face} faces;           // face descriptors into `face_verts`
	List {Vec2f} uvs;            // optional per-corner UVs (empty or matches `face_verts.len()`)
	<* Optional per-vertex RGBA linear colors (empty or matches `verts.len()`). *>
	List {Vec4f} vcolors;
	<* Semantics of `vcolors` (`MASK` default for `paint_vcolor`, `TINT` for albedo multipliers). *>
	VColorMode vcolor_mode;
	<* Optional per-vertex RGBA linear mask stream exported as `COLOR_1` (empty or matches `verts.len()`). *>
	List {Vec4f} vmasks;
	<* True when `uvs` were auto-generated (primitives/builders/backfill) rather than explicit unwrap/import. *>
	bool uvs_auto;
	bool smooth_shading;         // false = flat face normals, true = angle-weighted smooth normals
	float smooth_angle_deg;      // crease threshold in degrees when `smooth_shading` is true
	Vec3d pivot;                 // local export origin in mesh space
	<* Authored physics collider shape emitted during `.glb` export (`NONE` = omit). *>
	ColliderMode collider;
	<* Mark exported collider as a sensor/trigger volume. *>
	bool collider_is_trigger;
	<* Emit collider/trigger only during glTF export (`mesh: -1`). *>
	bool collider_only;
	<* True for generated SoftSeam deposit geometry exempted from overlap/z-fight lint warnings. *>
	bool is_seam_deposit;
	<* True for ground/terrain deformed by `seam_conform` (allows shallow contact mounds in lint). *>
	bool is_seam_conformed;
	<* Optional owned proxy mesh used to generate the exported collider; null when unused. *>
	PolyMesh* collider_proxy;
	<* Optional glTF node `extras` metadata serialized on export. *>
	NodeExtras extras;
	<* Owned unique region tag names indexed by `(sz)Face.region_id - 1`. *>
	List {String} region_names;
	<* Authored per-edge crease weights in `[0,1]` keyed by sorted vertex pair. *>
	HashMap {ulong, double} edge_creases;
	<* Declarative animation bindings attached to this mesh node. *>
	List {NodeAnimBinding} anims;
	<* Registered skeleton name when `skin` holds per-vertex weights (owned by `allocator`). *>
	String skin_skeleton;
	<* Optional per-vertex 4-bone skin influences (empty or matches `verts.len()`). *>
	List {SkinInfluence} skin;
}

<*
 Triangulated single-precision mesh ready for glTF export, software preview, or BVH build.
 Vertices are already split along flat/crease/UV seams so every vertex has one normal.
*>
struct TriMesh
{
	Allocator allocator;         // owner of all buffers
	List {Vec3f} positions;      // vertex positions in Y-up meters
	List {Vec3f} normals;        // unit vertex normals
	List {Vec2f} uvs;            // optional vertex UVs (empty if source had no UVs)
	List {Vec4f} colors;         // optional per-vertex RGBA linear colors (empty if source had no vcolors)
	VColorMode color_mode;       // semantics of `colors` (`MASK` or `TINT`)
	List {Vec4f} masks;          // optional per-vertex RGBA linear masks for COLOR_1 (empty if source had no vmasks)
	List {Vec4f} tangents;       // optional vertex tangents { tx, ty, tz, sign } populated by compute_tangents
	List {uint} indices;         // triangle indices (`3 * tri_count`)
	List {MatId} tri_materials;  // material id per triangle (`tri_count`)
	String skin_skeleton;        // owned skeleton name when `skin` is populated
	List {SkinInfluence} skin;   // optional per-vertex 4-bone influences matching `positions.len()`
}

<*
 Initialize an empty `PolyMesh` backed by `allocator`.
 @param [&inout] self : "Mesh to initialize"
 @param [&inout] allocator : "Allocator for mesh buffers"
*>
fn void PolyMesh.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.verts.init(allocator);
	self.face_verts.init(allocator);
	self.faces.init(allocator);
	self.uvs.init(allocator);
	self.vcolors.init(allocator);
	self.vmasks.init(allocator);
	self.extras.init(allocator);
	self.region_names.init(allocator);
	self.edge_creases.init(allocator, 4);
	self.anims.init(allocator, 0);
	self.skin.init(allocator, 0);
	self.smooth_shading = true;
	self.smooth_angle_deg = 35.0f;
}

<*
 Replace `self.collider_proxy` with a deep copy of `proxy`, or clear it when `proxy == null`.

 @param [&inout] self : "Target mesh"
 @param [in] proxy : "Source collider proxy mesh, or null to clear"
 @require self.allocator != null : "PolyMesh not initialized"
*>
fn void PolyMesh.set_collider_proxy(&self, PolyMesh* proxy)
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

 @param [&inout] self : "Target mesh"
*>
fn void PolyMesh.clear_collider_proxy(&self)
{
	if (self.collider_proxy == null) return;
	PolyMesh* old = self.collider_proxy;
	self.collider_proxy = null;
	old.free();
	if (self.allocator != null) alloc::free(self.allocator, old);
}

<*
 Copy mesh-level metadata (`uvs_auto`, `smooth_shading`, `smooth_angle_deg`, `pivot`, `collider`,
 `collider_is_trigger`, `collider_only`, `collider_proxy`, `extras`, `region_names`, and `anims`)
 from `src` onto `self`.

 @param [&inout] self : "Destination mesh"
 @param [&in] src : "Source mesh"
 @require self.allocator != null : "Destination PolyMesh not initialized"
*>
fn void PolyMesh.copy_meta_from(&self, PolyMesh* src)
{
	if (self == src) return;
	self.uvs_auto = src.uvs_auto;
	self.vcolor_mode = src.vcolor_mode;
	self.smooth_shading = src.smooth_shading;
	self.smooth_angle_deg = src.smooth_angle_deg;
	self.pivot = src.pivot;
	self.collider = src.collider;
	self.collider_is_trigger = src.collider_is_trigger;
	self.collider_only = src.collider_only;
	self.is_seam_deposit = src.is_seam_deposit;
	self.is_seam_conformed = src.is_seam_conformed;
	self.set_collider_proxy(src.collider_proxy);
	self.extras.clear();
	self.extras.merge_from(&src.extras);
	self.copy_regions_from(src);
	foreach (&a : self.anims) a.free();
	self.anims.clear();
	if (src.anims.len() > 0)
	{
		self.anims.reserve(src.anims.len());
		foreach (&a : src.anims)
		{
			self.anims.push(a.clone(self.allocator));
		}
	}
}

<*
 Initialize an empty `PolyMesh` backed by `allocator` with mesh-level metadata copied from `src`.

 @param [&inout] self : "Mesh to initialize"
 @param [&in] src : "Source mesh providing metadata"
 @param [&inout] allocator : "Allocator for mesh buffers"
 @require self != src : "Cannot initialize a mesh from itself"
*>
fn void PolyMesh.init_like(&self, PolyMesh* src, Allocator allocator = mem)
{
	self.init(allocator);
	self.copy_meta_from(src);
}

<*
 Release all memory owned by `self`.
 @param [&inout] self : "Mesh to free"
*>
fn void PolyMesh.free(&self)
{
	if (self.allocator != null)
	{
		foreach (name : self.region_names)
		{
			if (name.len > 0) alloc::free(self.allocator, name);
		}
		foreach (&a : self.anims) a.free();
		if (self.skin_skeleton.len > 0) alloc::free(self.allocator, self.skin_skeleton);
	}
	self.clear_collider_proxy();
	self.anims.free();
	self.skin_skeleton = "";
	self.skin.free();
	self.region_names.free();
	self.verts.free();
	self.face_verts.free();
	self.faces.free();
	self.uvs.free();
	self.vcolors.free();
	self.vmasks.free();
	self.extras.free();
	self.edge_creases.free();
}

<*
 Remove all geometry while keeping allocated capacity.
 @param [&inout] self : "Mesh to clear"
*>
fn void PolyMesh.clear(&self)
{
	if (self.allocator != null)
	{
		foreach (name : self.region_names)
		{
			if (name.len > 0) alloc::free(self.allocator, name);
		}
		if (self.skin_skeleton.len > 0) alloc::free(self.allocator, self.skin_skeleton);
	}
	self.region_names.clear();
	self.skin_skeleton = "";
	self.skin.clear();
	self.verts.clear();
	self.face_verts.clear();
	self.faces.clear();
	self.uvs.clear();
	self.vcolors.clear();
	self.vcolor_mode = MASK;
	self.vmasks.clear();
	self.uvs_auto = false;
	self.edge_creases.clear();
}

<*
 Deep-copy `self` using `allocator`.
 @param [&in] self : "Source mesh"
 @param [&inout] allocator : "Allocator for the copy"
 @return "Independent copy of `self`"
*>
fn PolyMesh PolyMesh.clone(&self, Allocator allocator)
{
	PolyMesh copy;
	copy.init_like(self, allocator);
	copy.verts.push_all(self.verts.array_view());
	copy.face_verts.push_all(self.face_verts.array_view());
	copy.faces.push_all(self.faces.array_view());
	copy.uvs.push_all(self.uvs.array_view());
	copy.vcolors.push_all(self.vcolors.array_view());
	copy.vmasks.push_all(self.vmasks.array_view());
	if (self.skin_skeleton.len > 0) copy.skin_skeleton = self.skin_skeleton.copy(allocator);
	copy.skin.push_all(self.skin.array_view());
	self.edge_creases.@each_entry(; entry)
	{
		copy.edge_creases[entry.key] = entry.value;
	};
	return copy;
}

<*
 Return true when `self` carries a complete per-vertex skin binding matching `verts`.

 @param [&in] self : "Mesh to inspect"

 @return "True when `skin_skeleton` is non-empty and `skin.len() == verts.len()`"
*>
fn bool PolyMesh.has_skin(&self) @inline
	=> self.skin_skeleton.len > 0 && self.skin.len() > 0 && self.skin.len() == self.verts.len();

<*
 Replace `self.skin_skeleton` with an owned copy of `name`.

 @param [&inout] self : "Target mesh"
 @param name : "Registered scene skeleton name"
 @require self.allocator != null : "PolyMesh not initialized"
*>
fn void PolyMesh.set_skin_skeleton(&self, String name)
{
	String copied = name.len > 0 ? name.copy(self.allocator) : "";
	if (self.skin_skeleton.len > 0) alloc::free(self.allocator, self.skin_skeleton);
	self.skin_skeleton = copied;
}

<*
 Clear any skin binding and skeleton name stored on `self`.

 @param [&inout] self : "Target mesh"
*>
fn void PolyMesh.clear_skin(&self)
{
	if (self.allocator != null && self.skin_skeleton.len > 0)
	{
		alloc::free(self.allocator, self.skin_skeleton);
	}
	self.skin_skeleton = "";
	self.skin.clear();
}

<*
 Return true if `self` has no vertices or no faces.

 @param [&in] self : "Mesh to inspect"

 @return "True when `verts` or `faces` is empty"
*>
fn bool PolyMesh.is_empty(&self) @inline => self.verts.len() == 0 || self.faces.len() == 0;

<*
 Return true when `self` carries a complete per-corner UV array matching `face_verts`.

 @param [&in] self : "Mesh to inspect"

 @return "True when `uvs` is non-empty and matches `face_verts.len()`"
*>
fn bool PolyMesh.has_uvs(&self) @inline => self.uvs.len() > 0 && self.uvs.len() == self.face_verts.len();

<*
 Return true when `self` carries a complete per-vertex color array matching `verts`.

 @param [&in] self : "Mesh to inspect"

 @return "True when `vcolors` is non-empty and matches `verts.len()`"
*>
fn bool PolyMesh.has_vcolors(&self) @inline => self.vcolors.len() > 0 && self.vcolors.len() == self.verts.len();

<*
 Return true when `self` holds one `COLOR_1` vertex mask per vertex.
 @param [&in] self : "Mesh to inspect"
 @return "True when `vmasks` is non-empty and matches `verts.len()`"
*>
fn bool PolyMesh.has_vmasks(&self) @inline => self.vmasks.len() > 0 && self.vmasks.len() == self.verts.len();

<*
 Populate metric triplanar box UVs (`1 UV = 1m * scale`, matching `op_uv_project(BOX)`)
 for faces `face_start .. self.faces.len() - 1`, resizing `self.uvs` to `self.face_verts.len()`.

 @param [&inout] self : "Target mesh"
 @param face_start : "First face index to populate (`>= 0`)"
 @param scale : "Uniform UV coordinate multiplier (`> 0`, finite)"
 @require face_start >= 0 : "Start face index must be non-negative"
 @require math::is_finite(scale) && scale > 0.0 : "Box UV scale must be finite and positive"
*>
fn void PolyMesh.fill_box_uvs_range(&self, sz face_start, double scale = 1.0)
{
	sz face_count = self.faces.len();
	sz total = self.face_verts.len();
	if (face_count == 0 || total == 0)
	{
		self.uvs.clear();
		return;
	}
	if (face_start >= face_count) return;

	sz start_fi = (face_start > 0 && self.uvs.len() < self.faces[face_start].start) ? 0 : face_start;
	while (self.uvs.len() > total) (void)self.uvs.pop();
	if (self.uvs.len() < total)
	{
		self.uvs.reserve(total - self.uvs.len());
		while (self.uvs.len() < total) self.uvs.push({ 0.0f, 0.0f });
	}

	for (sz fi = start_fi; fi < face_count; fi++)
	{
		Face f = self.faces[fi];
		if (f.count < 3) continue;
		Vec3d n = self.face_normal(fi);
		double ax = math::abs(n.x);
		double ay = math::abs(n.y);
		double az = math::abs(n.z);

		for (sz ci = 0; ci < f.count; ci++)
		{
			sz slot = f.start + ci;
			Vec3d p = self.verts[(sz)self.face_verts[slot]];
			double u;
			double v;
			if (ax >= ay && ax >= az)
			{
				u = (n.x >= 0.0 ? -p.z : p.z) * scale;
				v = p.y * scale;
			}
			else if (ay >= az)
			{
				u = p.x * scale;
				v = (n.y >= 0.0 ? -p.z : p.z) * scale;
			}
			else
			{
				u = (n.z >= 0.0 ? p.x : -p.x) * scale;
				v = p.y * scale;
			}
			self.uvs[slot] = { (float)u, (float)v };
		}
	}
}

<*
 Populate metric triplanar box UVs (`1 UV = 1m * scale`) on every face and set `uvs_auto = true`.

 @param [&inout] self : "Target mesh"
 @param scale : "Uniform UV coordinate multiplier (`> 0`, finite)"
 @require math::is_finite(scale) && scale > 0.0 : "Box UV scale must be finite and positive"
*>
fn void PolyMesh.fill_default_box_uvs(&self, double scale = 1.0)
{
	self.fill_box_uvs_range(0, scale);
	self.uvs_auto = !self.is_empty() && self.has_uvs();
}

<*
 Return true if `self` has at least one attached declarative animation binding.

 @param [&in] self : "Mesh to inspect"

 @return "True when `self.anims` is non-empty"
*>
fn bool PolyMesh.has_animations(&self) @inline => self.anims.len() > 0;

<*
 Attach a declarative animation binding to `self`, taking ownership of `binding`.

 Moves directly when `binding.allocator == self.allocator`; otherwise clones onto
 `self.allocator` and frees `binding`. Callers must not call `binding.free()` afterwards.

 @param [&inout] self : "Target mesh"
 @param binding : "Owned animation binding moved into `self`"
 @require self.allocator != null : "PolyMesh not initialized"
*>
fn void PolyMesh.add_anim(&self, NodeAnimBinding binding)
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

<* Pack an undirected vertex-index pair into a canonical 64-bit key `(min << 32) | max`. *>
fn ulong undirected_edge_key(uint a, uint b) @private @inline
{
	uint lo = a < b ? a : b;
	uint hi = a < b ? b : a;
	return ((ulong)lo << 32) | (ulong)hi;
}

<* Pack a directed half-edge `(a -> b)` into a 64-bit key `(a << 32) | b`. *>
fn ulong directed_edge_key(uint a, uint b) @private @inline => ((ulong)a << 32) | (ulong)b;

<*
 Set the undirected edge crease weight between vertices `a` and `b`, clamped to `[0, 1]`.
 A weight of `0` removes the entry; invalid or degenerate endpoints are ignored.

 @param [&inout] self : "Target mesh"
 @param a : "First vertex index"
 @param b : "Second vertex index"
 @param weight : "Crease weight (`[0, 1]`; out-of-range values clamp, NaN clears)"
*>
fn void PolyMesh.set_edge_crease(&self, uint a, uint b, double weight)
{
	if (a == b || a >= (usz)self.verts.len() || b >= (usz)self.verts.len()) return;
	double w = math::is_nan(weight) ? 0.0 : math::clamp(weight, 0.0, 1.0);
	ulong key = undirected_edge_key(a, b);
	if (w <= 0.0)
	{
		(void)self.edge_creases.remove(key);
		return;
	}
	self.edge_creases[key] = w;
}

<*
 Return the crease weight stored on the undirected edge between `a` and `b`.

 @param [&in] self : "Mesh to query"
 @param a : "First vertex index"
 @param b : "Second vertex index"

 @return "Crease weight in `[0, 1]` (`0` when unset or endpoints are invalid)"
*>
fn double PolyMesh.edge_crease(&self, uint a, uint b)
{
	if (a == b || a >= (usz)self.verts.len() || b >= (usz)self.verts.len()) return 0.0;
	if (self.edge_creases.len() == 0) return 0.0;
	if (try found = self.edge_creases.get_ref(undirected_edge_key(a, b))) return *found;
	return 0.0;
}

<*
 Remove every stored edge crease weight while keeping allocated capacity.

 @param [&inout] self : "Target mesh"
*>
fn void PolyMesh.clear_edge_creases(&self) => self.edge_creases.clear();

<*
 Return the number of stored edge crease entries.

 @param [&in] self : "Mesh to query"

 @return "Stored edge crease count"
*>
fn sz PolyMesh.edge_crease_count(&self) => self.edge_creases.len();

<*
 Append a vertex and return its index.
 @param [&inout] self : "Target mesh"
 @param p : "Vertex position in Y-up meters"
 @return "New vertex index"
*>
fn uint PolyMesh.add_vert(&self, Vec3d p)
{
	self.verts.push(p);
	return (uint)(self.verts.len() - 1);
}

<*
 Append a polygon face referencing existing vertex indices.
 @param [&inout] self : "Target mesh"
 @param [in] indices : "CCW vertex indices (`indices.len >= 3`)"
 @param mat : "Material slot id"
 @param smooth_mode : "Optional per-face shading override (`INHERIT` uses mesh settings)"
 @param smooth_angle_deg : "Per-face crease angle in degrees when `smooth_mode == SMOOTH`"
 @param uv_weight : "Optional UV texel priority weight (`<= 0` defaults to `1.0`)"
 @param region_id : "Optional 1-based region tag id (`0` = untagged)"
 @require indices.len >= 3 : "Face needs at least three vertices"
*>
fn void PolyMesh.add_face(
	&self,
	uint[] indices,
	MatId mat = 0,
	FaceSmoothMode smooth_mode = INHERIT,
	float smooth_angle_deg = 0.0f,
	float uv_weight = 0.0f,
	RegionId region_id = 0)
{
	sz start = self.face_verts.len();
	self.face_verts.push_all(indices);
	self.faces.push({
		.start = start,
		.count = indices.len,
		.material = mat,
		.smooth_mode = smooth_mode,
		.smooth_angle_deg = smooth_angle_deg,
		.uv_weight = uv_weight,
		.region_id = region_id,
	});
}

<*
 Return the borrowed slice of vertex indices belonging to `face_idx`.
 @param [&in] self : "Mesh to query"
 @param face_idx : "Face index"
 @require face_idx >= 0 && face_idx < self.faces.len() : "Face index out of range"
 @return "Borrowed slice of vertex indices; invalid after adding faces"
*>
fn uint[] PolyMesh.face_indices(&self, sz face_idx) @inline
{
	Face f = self.faces[face_idx];
	return self.face_verts.array_view()[f.start:f.count];
}

<*
 Compute the unit outward normal of `face_idx` via Newell's method (robust for n-gons).
 @param [&in] self : "Mesh to query"
 @param face_idx : "Face index"
 @require face_idx >= 0 && face_idx < self.faces.len() : "Face index out of range"
 @return "Unit normal or zero vector for degenerate faces"
*>
fn Vec3d PolyMesh.face_normal(&self, sz face_idx)
{
	uint[] loop = self.face_indices(face_idx);
	Vec3d n = { 0, 0, 0 };
	sz count = loop.len;
	for (sz i = 0; i < count; i++)
	{
		Vec3d a = self.verts[(sz)loop[i]];
		Vec3d b = self.verts[(sz)loop[(i + 1) % count]];
		n.x += (a.y - b.y) * (a.z + b.z);
		n.y += (a.z - b.z) * (a.x + b.x);
		n.z += (a.x - b.x) * (a.y + b.y);
	}
	return kmath::vec3d_safe_norm(n);
}

<*
 Compute the area of `face_idx` by projecting onto its Newell normal.
 @param [&in] self : "Mesh to query"
 @param face_idx : "Face index"
 @require face_idx >= 0 && face_idx < self.faces.len() : "Face index out of range"
 @return "Non-negative face area"
*>
fn double PolyMesh.face_area(&self, sz face_idx)
{
	uint[] loop = self.face_indices(face_idx);
	if (loop.len < 3) return 0.0;
	Vec3d sum = { 0, 0, 0 };
	Vec3d origin = self.verts[(sz)loop[0]];
	for (sz i = 1; i + 1 < loop.len; i++)
	{
		Vec3d e1 = self.verts[(sz)loop[i]] - origin;
		Vec3d e2 = self.verts[(sz)loop[i + 1]] - origin;
		sum += e1.cross(e2);
	}
	return 0.5 * std::math::sqrt(sum.dot(sum));
}

<*
 Compute the signed enclosed volume of `self` in cubic meters via fan-triangulated tetrahedra
 from the origin (positive for closed outward-wound meshes).

 @param [&in] self : "Mesh to measure"

 @return "Signed volume in cubic meters"
*>
fn double PolyMesh.signed_volume(&self)
{
	double vol6 = 0.0;
	for (sz fi = 0; fi < self.faces.len(); fi++)
	{
		uint[] loop = self.face_indices(fi);
		if (loop.len < 3) continue;
		Vec3d v0 = self.verts[(sz)loop[0]];
		for (sz k = 1; k + 1 < loop.len; k++)
		{
			Vec3d v1 = self.verts[(sz)loop[k]];
			Vec3d v2 = self.verts[(sz)loop[k + 1]];
			vol6 += v0.dot(v1.cross(v2));
		}
	}
	return vol6 / 6.0;
}

<*
 Compute the axis-aligned bounding box of all vertices in `self`.
 @param [&in] self : "Mesh to bound"
 @return "Bounding box (invalid if mesh has no vertices)"
*>
fn Aabb3d PolyMesh.aabb(&self)
{
	Aabb3d box;
	foreach (v : self.verts) box.expand(v);
	return box;
}

<*
 Count triangles produced by triangulating every polygon face.
 @param [&in] self : "Mesh to inspect"
 @return "Total triangle count"
*>
fn sz PolyMesh.tri_count(&self)
{
	sz tris = 0;
	foreach (f : self.faces)
	{
		if (f.count >= 3) tris += f.count - 2;
	}
	return tris;
}

<*
 Assign material slot `mat` to every face in `self`.
 @param [&inout] self : "Target mesh"
 @param mat : "Material slot id"
*>
fn void PolyMesh.set_material(&self, MatId mat)
{
	foreach (&f : self.faces) f.material = mat;
}

<*
 Return true when `face_idx` uses smooth shading, honoring per-face overrides.
 @param [&in] self : "Mesh to query"
 @param face_idx : "Face index"
 @require face_idx >= 0 && face_idx < self.faces.len() : "Face index out of range"
 @return "True when smooth-shaded"
*>
fn bool PolyMesh.face_is_smooth(&self, sz face_idx) @inline
{
	switch (self.faces[face_idx].smooth_mode)
	{
		case INHERIT: return self.smooth_shading;
		case FLAT:    return false;
		case SMOOTH:  return true;
	}
}

<*
 Return the effective crease threshold angle in degrees for `face_idx` (`0` when flat).
 @param [&in] self : "Mesh to query"
 @param face_idx : "Face index"
 @require face_idx >= 0 && face_idx < self.faces.len() : "Face index out of range"
 @return "Effective crease angle in degrees"
*>
fn float PolyMesh.face_smooth_angle(&self, sz face_idx) @inline
{
	Face f = self.faces[face_idx];
	switch (f.smooth_mode)
	{
		case INHERIT: return self.smooth_shading ? self.smooth_angle_deg : 0.0f;
		case FLAT:    return 0.0f;
		case SMOOTH:  return f.smooth_angle_deg;
	}
}

<*
 Resolve `f`'s effective shading override when copying from `self` into a destination mesh
 with mesh-level defaults `(dst_smooth, dst_angle)`.
 @param [&in] self : "Source mesh owning `f`"
 @param f : "Source face"
 @param dst_smooth : "Destination mesh `smooth_shading`"
 @param dst_angle : "Destination mesh `smooth_angle_deg`"
 @param [&out] out_mode : "Resolved `FaceSmoothMode`"
 @param [&out] out_angle : "Resolved smooth angle in degrees"
*>
fn void PolyMesh.resolve_face_shading(
	&self,
	Face f,
	bool dst_smooth,
	float dst_angle,
	FaceSmoothMode* out_mode,
	float* out_angle) @inline
{
	if (f.smooth_mode != INHERIT)
	{
		*out_mode = f.smooth_mode;
		*out_angle = f.smooth_angle_deg;
		return;
	}
	if (self.smooth_shading == dst_smooth && (!self.smooth_shading || self.smooth_angle_deg == dst_angle))
	{
		*out_mode = INHERIT;
		*out_angle = 0.0f;
		return;
	}
	*out_mode = self.smooth_shading ? SMOOTH : FLAT;
	*out_angle = self.smooth_shading ? self.smooth_angle_deg : 0.0f;
}

<*
 Set whole-mesh shading to flat and stamp every face as `FLAT` so shading survives merges.
 @param [&inout] self : "Target mesh"
*>
fn void PolyMesh.set_flat(&self)
{
	self.smooth_shading = false;
	foreach (&f : self.faces)
	{
		f.smooth_mode = FLAT;
		f.smooth_angle_deg = 0.0f;
	}
}

<*
 Set whole-mesh shading to smooth at `angle_deg` and stamp every face as `SMOOTH` so shading survives merges.
 @param [&inout] self : "Target mesh"
 @param angle_deg : "Crease threshold angle in degrees (`0..180`)"
 @require math::is_finite(angle_deg) && angle_deg >= 0.0f && angle_deg <= 180.0f : "Smooth angle out of range"
*>
fn void PolyMesh.set_smooth(&self, float angle_deg = 35.0f)
{
	self.smooth_shading = true;
	self.smooth_angle_deg = angle_deg;
	foreach (&f : self.faces)
	{
		f.smooth_mode = SMOOTH;
		f.smooth_angle_deg = angle_deg;
	}
}

<*
 Stamp the indexed faces as flat-shaded without altering unselected faces or mesh defaults.
 @param [&inout] self : "Target mesh"
 @param [in] faces : "Face indices to mark flat"
*>
fn void PolyMesh.set_flat_faces(&self, sz[] faces)
{
	foreach (fi : faces)
	{
		if (fi >= 0 && fi < self.faces.len())
		{
			self.faces[fi].smooth_mode = FLAT;
			self.faces[fi].smooth_angle_deg = 0.0f;
		}
	}
}

<*
 Stamp the indexed faces as smooth-shaded at `angle_deg` without altering unselected faces or mesh defaults.
 @param [&inout] self : "Target mesh"
 @param [in] faces : "Face indices to mark smooth"
 @param angle_deg : "Crease threshold angle in degrees (`0..180`)"
 @require math::is_finite(angle_deg) && angle_deg >= 0.0f && angle_deg <= 180.0f : "Smooth angle out of range"
*>
fn void PolyMesh.set_smooth_faces(&self, sz[] faces, float angle_deg = 35.0f)
{
	foreach (fi : faces)
	{
		if (fi >= 0 && fi < self.faces.len())
		{
			self.faces[fi].smooth_mode = SMOOTH;
			self.faces[fi].smooth_angle_deg = angle_deg;
		}
	}
}

<*
 Return the effective UV texel priority weight of `face_idx` (`1.0` when unset or `<= 0`).
 @param [&in] self : "Mesh to query"
 @param face_idx : "Face index"
 @require face_idx >= 0 && face_idx < self.faces.len() : "Face index out of range"
 @return "Positive UV texel density weight"
*>
fn float PolyMesh.face_uv_weight(&self, sz face_idx) @inline
{
	float w = self.faces[face_idx].uv_weight;
	return w > 0.0f ? w : 1.0f;
}

<*
 Assign UV texel priority `weight` to the listed `faces`, or to every face when `faces` is empty.
 @param [&inout] self : "Target mesh"
 @param weight : "Finite UV texel priority multiplier in `[MIN_UV_WEIGHT, MAX_UV_WEIGHT]`"
 @param [in] faces : "Optional face indices to update; empty updates every face"
 @require math::is_finite(weight) && weight >= MIN_UV_WEIGHT && weight <= MAX_UV_WEIGHT : "UV weight out of range"
*>
fn void PolyMesh.set_uv_weight(&self, float weight, sz[] faces = {})
{
	if (faces.len == 0)
	{
		foreach (&f : self.faces) f.uv_weight = weight;
		return;
	}
	sz n = self.faces.len();
	foreach (fi : faces)
	{
		if (fi >= 0 && fi < n) self.faces[fi].uv_weight = weight;
	}
}

<*
 Intern `name` into `self.region_names` and return its 1-based `RegionId` (`0` when `name` is empty).
 @param [&inout] self : "Target mesh"
 @param name : "Region tag name (`""` clears/untags)"
 @require self.allocator != null : "PolyMesh not initialized"
 @return "1-based `RegionId`, or `0` when `name` is empty or table is full"
*>
fn RegionId PolyMesh.intern_region(&self, String name)
{
	if (name.len == 0) return 0;
	RegionId existing = self.find_region(name);
	if (existing != 0) return existing;
	if (self.region_names.len() >= MAX_REGION_TAGS) return 0;
	self.region_names.push(name.copy(self.allocator));
	return (RegionId)self.region_names.len();
}

<*
 Look up `name` in `self.region_names` without allocating (`0` when absent).
 @param [&in] self : "Mesh to query"
 @param name : "Region tag name"
 @return "1-based `RegionId`, or `0` if not present"
*>
fn RegionId PolyMesh.find_region(&self, String name)
{
	if (name.len == 0) return 0;
	foreach (i, existing : self.region_names)
	{
		if (existing == name) return (RegionId)(i + 1);
	}
	return 0;
}

<*
 Return the borrowed region tag name for `id` (`""` when `id == 0` or out of range).
 @param [&in] self : "Mesh to query"
 @param id : "1-based `RegionId`"
 @return "Borrowed region name string"
*>
fn String PolyMesh.region_name(&self, RegionId id) @inline
{
	if (id == 0 || (sz)id > self.region_names.len()) return "";
	return self.region_names[(sz)id - 1];
}

<*
 Replace `self.region_names` with a deep copy of `src.region_names` so copied `Face.region_id` values remain identical.
 @param [&inout] self : "Destination mesh"
 @param [&in] src : "Source mesh"
 @require self.allocator != null : "Destination PolyMesh not initialized"
*>
fn void PolyMesh.copy_regions_from(&self, PolyMesh* src)
{
	if (self == src) return;
	foreach (name : self.region_names)
	{
		if (name.len > 0) alloc::free(self.allocator, name);
	}
	self.region_names.clear();
	if (src.region_names.len() == 0) return;
	self.region_names.reserve(src.region_names.len());
	foreach (name : src.region_names)
	{
		self.region_names.push(name.copy(self.allocator));
	}
}

<*
 Translate a `RegionId` from `src` into `self`'s region table, interning the name if needed.
 @param [&inout] self : "Destination mesh"
 @param [&in] src : "Source mesh owning `src_id`"
 @param src_id : "Source face `RegionId`"
 @return "Corresponding `RegionId` in `self` (`0` if untagged)"
*>
fn RegionId PolyMesh.remap_region_from(&self, PolyMesh* src, RegionId src_id)
{
	if (src_id == 0) return 0;
	String name = src.region_name(src_id);
	return self.intern_region(name);
}

<*
 Check whether a canonical `REGION_TAG_SEP`-delimited region entry contains exact tag `tag_name`.

 @param [in] region_str : "Single tag or canonical multi-tag string"
 @param [in] tag_name : "Exact tag atom to look for"

 @return "True when `tag_name` is non-empty and present as an atom"
*>
fn bool region_str_has_tag(String region_str, String tag_name)
{
	if (region_str.len == 0 || tag_name.len == 0) return false;
	sz start = 0;
	while (start <= region_str.len)
	{
		sz end = start;
		while (end < region_str.len && region_str[end] != REGION_TAG_SEP) end++;
		if (region_str[start : end - start] == tag_name) return true;
		if (end >= region_str.len) break;
		start = end + 1;
	}
	return false;
}

<*
 Check whether any tag atom in a canonical `REGION_TAG_SEP`-delimited region entry starts with `prefix`.

 @param [in] region_str : "Single tag or canonical multi-tag string"
 @param [in] prefix : "Prefix to match against each tag atom"

 @return "True when at least one tag atom starts with `prefix`"
*>
fn bool region_str_has_prefix(String region_str, String prefix)
{
	if (region_str.len == 0 || prefix.len == 0) return false;
	sz start = 0;
	while (start <= region_str.len)
	{
		sz end = start;
		while (end < region_str.len && region_str[end] != REGION_TAG_SEP) end++;
		if (region_str[start : end - start].starts_with(prefix)) return true;
		if (end >= region_str.len) break;
		start = end + 1;
	}
	return false;
}

fn int region_lex_cmp(String a, String b) @local
{
	sz n = a.len < b.len ? a.len : b.len;
	for (sz i = 0; i < n; i++)
	{
		if (a[i] != b[i]) return a[i] < b[i] ? -1 : 1;
	}
	if (a.len == b.len) return 0;
	return a.len < b.len ? -1 : 1;
}

<*
 Return true when region entry `id` contains exact tag `tag_name`.

 @param [&in] self : "Mesh to query"
 @param id : "1-based `RegionId`"
 @param [in] tag_name : "Tag atom to match"

 @return "True if `tag_name` is present in region `id`"
*>
fn bool PolyMesh.region_has_tag(&self, RegionId id, String tag_name)
{
	return region_str_has_tag(self.region_name(id), tag_name);
}

<*
 Return true when any face on `self` carries exact tag `tag_name`.

 @param [&in] self : "Mesh to query"
 @param [in] tag_name : "Tag atom to search for"

 @return "True if at least one face on `self` has `tag_name`"
*>
fn bool PolyMesh.has_region_tag(&self, String tag_name)
{
	if (tag_name.len == 0 || self.faces.len() == 0) return false;
	bool any_interned = false;
	foreach (entry : self.region_names)
	{
		if (region_str_has_tag(entry, tag_name)) { any_interned = true; break; }
	}
	if (!any_interned) return false;
	foreach (f : self.faces)
	{
		if (f.region_id != 0 && self.region_has_tag(f.region_id, tag_name)) return true;
	}
	return false;
}

<*
 Return the canonical `RegionId` obtained by adding `tag_name` to `current_id`'s tag set.

 @param [&inout] self : "Target mesh"
 @param current_id : "Existing 1-based `RegionId` (`0` if untagged)"
 @param [in] tag_name : "Tag atom to add (empty leaves `current_id` unchanged)"
 @require self.allocator != null : "PolyMesh not initialized"

 @return "Canonical `RegionId` containing all previous tags plus `tag_name`"
*>
fn RegionId PolyMesh.region_with_added_tag(&self, RegionId current_id, String tag_name)
{
	if (tag_name.len == 0) return current_id;
	if (current_id == 0) return self.intern_region(tag_name);
	String cur = self.region_name(current_id);
	if (cur.len == 0) return self.intern_region(tag_name);
	if (region_str_has_tag(cur, tag_name)) return current_id;

	RegionId out_id = current_id;
	@pool()
	{
		List {String} atoms;
		atoms.tinit();
		sz start = 0;
		while (start <= cur.len)
		{
			sz end = start;
			while (end < cur.len && cur[end] != REGION_TAG_SEP) end++;
			String atom = cur[start : end - start];
			if (atom.len > 0) atoms.push(atom.tcopy());
			if (end >= cur.len) break;
			start = end + 1;
		}
		atoms.push(tag_name.tcopy());

		for (sz i = 1; i < atoms.len(); i++)
		{
			String key = atoms[i];
			sz j = i;
			while (j > 0 && region_lex_cmp(atoms[j - 1], key) > 0)
			{
				atoms[j] = atoms[j - 1];
				j--;
			}
			atoms[j] = key;
		}

		DString joined;
		joined.tinit(cur.len + tag_name.len + 1);
		foreach (i, atom : atoms)
		{
			if (i > 0) joined.append_char(REGION_TAG_SEP);
			joined.append_string(atom);
		}
		out_id = self.intern_region(joined.str_view());
	};
	return out_id;
}

<*
 Return the canonical `RegionId` obtained by removing `tag_name` from `current_id`'s tag set.

 @param [&inout] self : "Target mesh"
 @param current_id : "Existing 1-based `RegionId`"
 @param [in] tag_name : "Tag atom to remove"
 @require self.allocator != null : "PolyMesh not initialized"

 @return "Canonical `RegionId` without `tag_name`, or `0` if no tags remain"
*>
fn RegionId PolyMesh.region_with_removed_tag(&self, RegionId current_id, String tag_name)
{
	if (current_id == 0 || tag_name.len == 0) return current_id;
	String cur = self.region_name(current_id);
	if (!region_str_has_tag(cur, tag_name)) return current_id;

	RegionId out_id = 0;
	@pool()
	{
		DString joined;
		joined.tinit(cur.len);
		sz start = 0;
		bool first = true;
		while (start <= cur.len)
		{
			sz end = start;
			while (end < cur.len && cur[end] != REGION_TAG_SEP) end++;
			String atom = cur[start : end - start];
			if (atom.len > 0 && atom != tag_name)
			{
				if (!first) joined.append_char(REGION_TAG_SEP);
				joined.append_string(atom);
				first = false;
			}
			if (end >= cur.len) break;
			start = end + 1;
		}
		if (!first) out_id = self.intern_region(joined.str_view());
	};
	return out_id;
}

<*
 Assign region tag `name` (`""` clears tag) to `faces`, or to every face when `faces` is empty.
 @param [&inout] self : "Target mesh"
 @param name : "Region tag name (`""` clears tags)"
 @param [in] faces : "Optional face indices to tag; empty updates every face"
*>
fn void PolyMesh.set_region_tag(&self, String name, sz[] faces = {})
{
	RegionId rid = self.intern_region(name);
	if (faces.len == 0)
	{
		foreach (&f : self.faces) f.region_id = rid;
		return;
	}
	sz n = self.faces.len();
	foreach (fi : faces)
	{
		if (fi >= 0 && fi < n) self.faces[fi].region_id = rid;
	}
}

<*
 Add region tag `name` to `faces` (or every face when `faces` is empty), preserving existing tags.

 @param [&inout] self : "Target mesh"
 @param [in] name : "Region tag atom to add (empty is a no-op)"
 @param [in] faces : "Optional face indices to update; empty updates every face"
*>
fn void PolyMesh.add_region_tag(&self, String name, sz[] faces = {}) => @pool()
{
	if (name.len == 0 || self.faces.len() == 0) return;
	sz orig_len = self.region_names.len();
	RegionId[] remap = alloc::new_array(tmem, RegionId, orig_len + 1);
	bool[] seen = alloc::new_array(tmem, bool, orig_len + 1);

	if (faces.len == 0)
	{
		foreach (&f : self.faces)
		{
			RegionId old_id = f.region_id;
			if ((sz)old_id <= orig_len)
			{
				if (!seen[(sz)old_id])
				{
					remap[(sz)old_id] = self.region_with_added_tag(old_id, name);
					seen[(sz)old_id] = true;
				}
				f.region_id = remap[(sz)old_id];
			}
			else
			{
				f.region_id = self.region_with_added_tag(old_id, name);
			}
		}
		return;
	}

	sz n = self.faces.len();
	foreach (fi : faces)
	{
		if (fi < 0 || fi >= n) continue;
		RegionId old_id = self.faces[fi].region_id;
		if ((sz)old_id <= orig_len)
		{
			if (!seen[(sz)old_id])
			{
				remap[(sz)old_id] = self.region_with_added_tag(old_id, name);
				seen[(sz)old_id] = true;
			}
			self.faces[fi].region_id = remap[(sz)old_id];
		}
		else
		{
			self.faces[fi].region_id = self.region_with_added_tag(old_id, name);
		}
	}
}

<*
 Remove region tag `name` from `faces` (or every face when `faces` is empty), preserving other tags.

 @param [&inout] self : "Target mesh"
 @param [in] name : "Region tag atom to remove (empty is a no-op)"
 @param [in] faces : "Optional face indices to update; empty updates every face"
*>
fn void PolyMesh.remove_region_tag(&self, String name, sz[] faces = {}) => @pool()
{
	if (name.len == 0 || self.faces.len() == 0 || self.region_names.len() == 0) return;
	sz orig_len = self.region_names.len();
	RegionId[] remap = alloc::new_array(tmem, RegionId, orig_len + 1);
	bool[] seen = alloc::new_array(tmem, bool, orig_len + 1);

	if (faces.len == 0)
	{
		foreach (&f : self.faces)
		{
			RegionId old_id = f.region_id;
			if (old_id == 0) continue;
			if ((sz)old_id <= orig_len)
			{
				if (!seen[(sz)old_id])
				{
					remap[(sz)old_id] = self.region_with_removed_tag(old_id, name);
					seen[(sz)old_id] = true;
				}
				f.region_id = remap[(sz)old_id];
			}
			else
			{
				f.region_id = self.region_with_removed_tag(old_id, name);
			}
		}
		return;
	}

	sz n = self.faces.len();
	foreach (fi : faces)
	{
		if (fi < 0 || fi >= n) continue;
		RegionId old_id = self.faces[fi].region_id;
		if (old_id == 0) continue;
		if ((sz)old_id <= orig_len)
		{
			if (!seen[(sz)old_id])
			{
				remap[(sz)old_id] = self.region_with_removed_tag(old_id, name);
				seen[(sz)old_id] = true;
			}
			self.faces[fi].region_id = remap[(sz)old_id];
		}
		else
		{
			self.faces[fi].region_id = self.region_with_removed_tag(old_id, name);
		}
	}
}

<*
 Reverse every face's vertex loop (flips inward/outward winding).
 @param [&inout] self : "Target mesh"
*>
fn void PolyMesh.flip_winding(&self)
{
	bool has_uvs = self.uvs.len() == self.face_verts.len() && self.uvs.len() > 0;
	foreach (f : self.faces)
	{
		for (sz i = 0; i < f.count / 2; i++)
		{
			sz a = f.start + i;
			sz b = f.start + f.count - 1 - i;
			uint tmp = self.face_verts[a];
			self.face_verts[a] = self.face_verts[b];
			self.face_verts[b] = tmp;
			if (has_uvs)
			{
				Vec2f u = self.uvs[a];
				self.uvs[a] = self.uvs[b];
				self.uvs[b] = u;
			}
		}
	}
}

<*
 Transform all vertices (and `pivot`) by `m`, flipping winding if `m` mirrors space.
 @param [&inout] self : "Mesh to transform in place"
 @param m : "4x4 affine transform"
*>
fn void PolyMesh.transform(&self, Mat4d m)
{
	foreach (&v : self.verts) *v = m.mul_point(*v);
	self.pivot = m.mul_point(self.pivot);
	if (m.det3() < 0.0) self.flip_winding();
	if (self.collider_proxy != null) self.collider_proxy.transform(m);
}

<*
 Synchronize UV buffers and `uvs_auto` on `dst` right before appending `src` faces.

 @param [&inout] dst : "Destination mesh"
 @param [&in] src : "Source mesh being appended"
 @param [&out] out_keep_uv : "Set true when `src` carries UVs to copy"
 @param [&out] out_backfill_src : "Set true when newly appended faces from `src` need box-UV backfill"
 @param [&out] out_face_start : "Starting face index in `dst` for post-append backfill"
*>
fn void prepare_append_uvs(
	PolyMesh* dst,
	PolyMesh* src,
	bool* out_keep_uv,
	bool* out_backfill_src,
	sz* out_face_start) @private
{
	bool dst_empty = dst.is_empty() || dst.face_verts.len() == 0;
	bool dst_has_uv = !dst_empty && dst.has_uvs();
	bool src_has_uv = src.has_uvs();

	*out_keep_uv = src_has_uv;
	*out_face_start = dst.faces.len();
	bool backfill_dst = !dst_empty && !dst_has_uv && src_has_uv;
	bool backfill_src = !dst_empty && dst_has_uv && !src_has_uv;
	*out_backfill_src = backfill_src;

	if (dst_empty)
	{
		if (dst.uvs.len() > 0) dst.uvs.clear();
		dst.uvs_auto = src_has_uv ? src.uvs_auto : false;
	}
	else if (dst_has_uv && src_has_uv)
	{
		dst.uvs_auto = dst.uvs_auto && src.uvs_auto;
	}
	else if (backfill_dst)
	{
		dst.fill_box_uvs_range(0, 1.0);
		dst.uvs_auto = src.uvs_auto;
	}
	else if (!backfill_src)
	{
		if (dst.uvs.len() > 0) dst.uvs.clear();
		dst.uvs_auto = false;
	}
}

<*
 Synchronize vertex-color buffers on `dst` right before appending `src` vertices.

 @param [&inout] dst : "Destination mesh"
 @param [&in] src : "Source mesh being appended"
 @param [&out] out_emit_vcolor : "Set true when `dst.vcolors` must receive one color per appended `src` vertex"
 @param [&out] out_copy_src_vcolor : "Set true when `src` provides valid `vcolors` to copy directly"
*>
fn void prepare_append_vcolors(
	PolyMesh* dst,
	PolyMesh* src,
	bool* out_emit_vcolor,
	bool* out_copy_src_vcolor) @private
{
	bool dst_empty = dst.verts.len() == 0;
	bool dst_has = !dst_empty && dst.has_vcolors();
	bool src_has = src.has_vcolors();

	if (dst_empty)
	{
		if (dst.vcolors.len() > 0) dst.vcolors.clear();
		dst.vcolor_mode = src_has ? src.vcolor_mode : MASK;
		*out_emit_vcolor = src_has;
		*out_copy_src_vcolor = src_has;
		return;
	}
	if (!dst_has && src_has)
	{
		dst.vcolor_mode = src.vcolor_mode;
		Vec4f fill = src.vcolor_mode.neutral();
		dst.vcolors.clear();
		dst.vcolors.reserve(dst.verts.len() + src.verts.len());
		for (sz i = 0; i < dst.verts.len(); i++) dst.vcolors.push(fill);
		*out_emit_vcolor = true;
		*out_copy_src_vcolor = true;
		return;
	}
	if (dst_has && src_has && (dst.vcolor_mode == TINT || src.vcolor_mode == TINT))
	{
		dst.vcolor_mode = TINT;
	}
	*out_emit_vcolor = dst_has;
	*out_copy_src_vcolor = dst_has && src_has;
}

<*
 Harmonize `COLOR_1` `vmasks` streams before appending `src` into `dst`.
 @param [&inout] dst : "Destination mesh"
 @param [&in] src : "Source mesh being appended"
 @param [&out] out_emit_vmask : "Set true when `dst.vmasks` must receive one mask per appended `src` vertex"
 @param [&out] out_copy_src_vmask : "Set true when `src` provides valid `vmasks` to copy directly"
*>
fn void prepare_append_vmasks(
	PolyMesh* dst,
	PolyMesh* src,
	bool* out_emit_vmask,
	bool* out_copy_src_vmask) @private
{
	bool dst_empty = dst.verts.len() == 0;
	bool dst_has = !dst_empty && dst.has_vmasks();
	bool src_has = src.has_vmasks();

	if (dst_empty)
	{
		if (dst.vmasks.len() > 0) dst.vmasks.clear();
		*out_emit_vmask = src_has;
		*out_copy_src_vmask = src_has;
		return;
	}
	if (!dst_has && src_has)
	{
		Vec4f fill = { 0.0f, 0.0f, 0.0f, 1.0f };
		dst.vmasks.clear();
		dst.vmasks.reserve(dst.verts.len() + src.verts.len());
		for (sz i = 0; i < dst.verts.len(); i++) dst.vmasks.push(fill);
		*out_emit_vmask = true;
		*out_copy_src_vmask = true;
		return;
	}
	*out_emit_vmask = dst_has;
	*out_copy_src_vmask = dst_has && src_has;
}

<*
 Append another mesh's vertices and faces into `self`.
 @param [&inout] self : "Destination mesh"
 @param [&in] other : "Source mesh to append"
*>
fn void PolyMesh.append(&self, PolyMesh* other)
{
	if (other.is_empty()) return;
	if (self == other)
	{
		PolyMesh tmp = other.clone(self.allocator != null ? self.allocator : mem);
		defer tmp.free();
		self.append(&tmp);
		return;
	}

	uint base_vert = (uint)self.verts.len();
	bool keep_uv;
	bool backfill_other;
	sz face_start;
	prepare_append_uvs(self, other, &keep_uv, &backfill_other, &face_start);

	bool emit_vcolor;
	bool copy_src_vcolor;
	prepare_append_vcolors(self, other, &emit_vcolor, &copy_src_vcolor);

	bool emit_vmask;
	bool copy_src_vmask;
	prepare_append_vmasks(self, other, &emit_vmask, &copy_src_vmask);

	bool dst_was_empty = self.verts.len() == 0;
	bool keep_skin = false;
	if (dst_was_empty)
	{
		if (other.has_skin())
		{
			self.set_skin_skeleton(other.skin_skeleton);
			keep_skin = true;
		}
		else
		{
			self.clear_skin();
		}
	}
	else if (self.has_skin() && other.has_skin() && self.skin_skeleton == other.skin_skeleton)
	{
		keep_skin = true;
	}
	else if (self.skin.len() > 0 || self.skin_skeleton.len > 0)
	{
		self.clear_skin();
	}

	self.verts.push_all(other.verts.array_view());
	if (keep_skin) self.skin.push_all(other.skin.array_view());
	if (emit_vcolor)
	{
		if (copy_src_vcolor)
		{
			self.vcolors.push_all(other.vcolors.array_view());
		}
		else
		{
			Vec4f fill = self.vcolor_mode.neutral();
			for (sz i = 0; i < other.verts.len(); i++) self.vcolors.push(fill);
		}
	}
	if (emit_vmask)
	{
		if (copy_src_vmask)
		{
			self.vmasks.push_all(other.vmasks.array_view());
		}
		else
		{
			Vec4f fill = { 0.0f, 0.0f, 0.0f, 1.0f };
			for (sz i = 0; i < other.verts.len(); i++) self.vmasks.push(fill);
		}
	}
	foreach (f : other.faces)
	{
		sz start = self.face_verts.len();
		for (sz i = 0; i < f.count; i++)
		{
			self.face_verts.push(other.face_verts[f.start + i] + base_vert);
			if (keep_uv)
			{
				self.uvs.push(other.uvs[f.start + i]);
			}
		}
		FaceSmoothMode sm;
		float sa;
		other.resolve_face_shading(f, self.smooth_shading, self.smooth_angle_deg, &sm, &sa);
		RegionId rid = self.remap_region_from(other, f.region_id);
		self.faces.push({
			.start = start,
			.count = f.count,
			.material = f.material,
			.smooth_mode = sm,
			.smooth_angle_deg = sa,
			.uv_weight = f.uv_weight,
			.region_id = rid,
		});
	}
	if (backfill_other)
	{
		self.fill_box_uvs_range(face_start, 1.0);
	}
	other.edge_creases.@each_entry(; entry)
	{
		uint a = (uint)(entry.key >> 32);
		uint b = (uint)entry.key;
		self.set_edge_crease(a + base_vert, b + base_vert, entry.value);
	};
}

<* Hash a 3D integer grid cell coordinate into a 64-bit spatial-bucket key. *>
fn ulong cell_hash_key(long ix, long iy, long iz) @private @inline
{
	ulong hx = (ulong)ix * 73856093;
	ulong hy = (ulong)iy * 19349663;
	ulong hz = (ulong)iz * 83492791;
	return kmath::splitmix64(hx ^ hy ^ hz);
}

fn ulong scoped_cell_key(long ix, long iy, long iz, bool scoped, uint comp) @local @inline
{
	ulong key = cell_hash_key(ix, iy, iz);
	if (!scoped) return key;
	return key ^ kmath::splitmix64((ulong)comp * 2654435761ul);
}

fn uint? find_weld_match(
	Vec3d p,
	long cx,
	long cy,
	long cz,
	double eps_sq,
	HashMap {ulong, sz}* cell_head,
	Vec3d[] new_verts,
	sz[] vert_next,
	bool scoped = false,
	uint comp = 0,
	uint[] new_comps = {}) @local
{
	for (long dx = -1; dx <= 1; dx++)
	{
		for (long dy = -1; dy <= 1; dy++)
		{
			for (long dz = -1; dz <= 1; dz++)
			{
				sz? head = cell_head.get(scoped_cell_key(cx + dx, cy + dy, cz + dz, scoped, comp));
				if (catch head) continue;
				for (sz cur = head; cur >= 0; cur = vert_next[cur])
				{
					if (scoped && new_comps[cur] != comp) continue;
					Vec3d diff = p - new_verts[cur];
					if (diff.dot(diff) <= eps_sq) return (uint)cur;
				}
			}
		}
	}
	return NOT_FOUND~;
}

fn void weld_vertices_scoped(PolyMesh* self, double eps, uint[] vert_comp, List {uint}* out_comp) @local => @pool()
{
	if (self.verts.len() == 0)
	{
		if (out_comp != null) out_comp.clear();
		return;
	}

	bool scoped = vert_comp.len > 0;
	double inv_eps = 1.0 / eps;
	bool has_vcolors = self.has_vcolors();
	bool has_vmasks = self.has_vmasks();
	bool has_skin = self.has_skin();
	List {Vec3d} new_verts;
	new_verts.tinit(self.verts.len());
	List {uint} new_comps;
	new_comps.tinit(scoped ? self.verts.len() : 0);
	List {Vec4f} new_vcolors;
	new_vcolors.tinit(has_vcolors ? self.verts.len() : 0);
	List {Vec4f} new_vmasks;
	new_vmasks.tinit(has_vmasks ? self.verts.len() : 0);
	List {SkinInfluence} new_skin;
	new_skin.tinit(has_skin ? self.verts.len() : 0);

	// Spatial hash bucket: map quantized cell -> head index in `vert_next`.
	HashMap {ulong, sz} cell_head;
	cell_head.tinit(self.verts.len() * 2 + 16);
	List {sz} vert_next;
	vert_next.tinit(self.verts.len());

	uint[] remap = alloc::new_array(tmem, uint, self.verts.len());
	double eps_sq = eps * eps;

	foreach (vi, p : self.verts)
	{
		long cx = (long)std::math::floor(p.x * inv_eps);
		long cy = (long)std::math::floor(p.y * inv_eps);
		long cz = (long)std::math::floor(p.z * inv_eps);
		uint comp = scoped ? vert_comp[vi] : 0;

		if (try matched = find_weld_match(p, cx, cy, cz, eps_sq, &cell_head, new_verts.array_view(), vert_next.array_view(), scoped, comp, new_comps.array_view()))
		{
			remap[vi] = matched;
			continue;
		}
		ulong key = scoped_cell_key(cx, cy, cz, scoped, comp);
		sz prev = cell_head[key] ?? -1;
		sz idx = new_verts.len();
		new_verts.push(p);
		if (scoped) new_comps.push(comp);
		if (has_vcolors) new_vcolors.push(self.vcolors[vi]);
		if (has_vmasks) new_vmasks.push(self.vmasks[vi]);
		if (has_skin) new_skin.push(self.skin[vi]);
		vert_next.push(prev);
		cell_head[key] = idx;
		remap[vi] = (uint)idx;
	}

	HashMap {ulong, double} remapped_creases;
	if (self.edge_creases.len() > 0)
	{
		remapped_creases.tinit(self.edge_creases.len() * 2 + 4);
		sz old_vert_count = self.verts.len();
		self.edge_creases.@each_entry(; entry)
		{
			uint old_a = (uint)(entry.key >> 32);
			uint old_b = (uint)entry.key;
			if (old_a < (usz)old_vert_count && old_b < (usz)old_vert_count)
			{
				uint a = remap[old_a];
				uint b = remap[old_b];
				if (a != b)
				{
					ulong key = undirected_edge_key(a, b);
					if (try existing = remapped_creases.get_ref(key))
					{
						if (entry.value > *existing) *existing = entry.value;
					}
					else
					{
						remapped_creases[key] = entry.value;
					}
				}
			}
		};
	}

	bool has_uvs = self.uvs.len() == self.face_verts.len() && self.uvs.len() > 0;
	List {uint} new_fverts;
	new_fverts.tinit(self.face_verts.len());
	List {Vec2f} new_uvs;
	new_uvs.tinit(has_uvs ? self.uvs.len() : 0);
	List {Face} new_faces;
	new_faces.tinit(self.faces.len());

	List {uint} scratch;
	scratch.tinit(16);
	List {Vec2f} scratch_uv;
	scratch_uv.tinit(16);

	foreach (f : self.faces)
	{
		scratch.clear();
		scratch_uv.clear();
		for (sz i = 0; i < f.count; i++)
		{
			uint v = remap[self.face_verts[f.start + i]];
			if (scratch.len() > 0 && scratch[^1] == v) continue;
			scratch.push(v);
			if (has_uvs) scratch_uv.push(self.uvs[f.start + i]);
		}
		while (scratch.len() > 1 && scratch[^1] == scratch[0])
		{
			(void)scratch.pop();
			if (has_uvs) (void)scratch_uv.pop();
		}
		if (scratch.len() < 3) continue;

		sz start = new_fverts.len();
		new_fverts.push_all(scratch.array_view());
		if (has_uvs) new_uvs.push_all(scratch_uv.array_view());
		new_faces.push({
			.start = start,
			.count = scratch.len(),
			.material = f.material,
			.smooth_mode = f.smooth_mode,
			.smooth_angle_deg = f.smooth_angle_deg,
			.uv_weight = f.uv_weight,
			.region_id = f.region_id,
		});
	}

	self.verts.clear();
	self.verts.push_all(new_verts.array_view());
	self.face_verts.clear();
	self.face_verts.push_all(new_fverts.array_view());
	self.faces.clear();
	self.faces.push_all(new_faces.array_view());
	self.uvs.clear();
	if (has_uvs) self.uvs.push_all(new_uvs.array_view());
	self.vcolors.clear();
	if (has_vcolors) self.vcolors.push_all(new_vcolors.array_view());
	self.vmasks.clear();
	if (has_vmasks) self.vmasks.push_all(new_vmasks.array_view());
	self.skin.clear();
	if (has_skin) self.skin.push_all(new_skin.array_view());
	if (remapped_creases.len() > 0 || self.edge_creases.len() > 0)
	{
		self.edge_creases.clear();
		remapped_creases.@each_entry(; entry)
		{
			self.edge_creases[entry.key] = entry.value;
		};
	}
	if (out_comp != null)
	{
		out_comp.clear();
		if (scoped) out_comp.push_all(new_comps.array_view());
	}
}

<*
 Weld coincident vertices within `eps` and drop faces that collapse below 3 distinct vertices.
 @param [&inout] self : "Mesh to weld in place"
 @param eps : "Distance tolerance in meters"
 @require eps > 0.0 : "Weld tolerance must be positive"
*>
fn void PolyMesh.weld_vertices(&self, double eps = 1e-7)
{
	weld_vertices_scoped(self, eps, {}, null);
}

<*
 Weld coincident vertices only within matching component ids and drop collapsed faces.
 @param [&inout] self : "Mesh to weld in place"
 @param [in] vert_comp : "Component id per vertex"
 @param [out] out_comp : "Optional output list receiving remapped component ids (may alias `vert_comp`)"
 @param eps : "Distance tolerance in meters"
 @require vert_comp.len == self.verts.len() : "Component array must match vertex count"
 @require eps > 0.0 : "Weld tolerance must be positive"
*>
fn void PolyMesh.weld_vertices_in_components(&self, uint[] vert_comp, List {uint}* out_comp, double eps = 1e-7)
{
	weld_vertices_scoped(self, eps, vert_comp, out_comp);
}

<*
 Initialize an empty `TriMesh` backed by `allocator`.
 @param [&inout] self : "Triangle mesh to initialize"
 @param [&inout] allocator : "Allocator for mesh buffers"
*>
fn void TriMesh.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.positions.init(allocator);
	self.normals.init(allocator);
	self.uvs.init(allocator);
	self.colors.init(allocator);
	self.masks.init(allocator);
	self.tangents.init(allocator);
	self.indices.init(allocator);
	self.tri_materials.init(allocator);
	self.skin.init(allocator, 0);
}

<*
 Release all buffers owned by `self`.
 @param [&inout] self : "Triangle mesh to free"
*>
fn void TriMesh.free(&self)
{
	if (self.allocator != null && self.skin_skeleton.len > 0)
	{
		alloc::free(self.allocator, self.skin_skeleton);
	}
	self.skin_skeleton = "";
	self.skin.free();
	self.positions.free();
	self.normals.free();
	self.uvs.free();
	self.colors.free();
	self.masks.free();
	self.tangents.free();
	self.indices.free();
	self.tri_materials.free();
}

<*
 Deep-copy `self` using `allocator`.
 @param [&in] self : "Source triangle mesh"
 @param [&inout] allocator : "Allocator for the copy"
 @return "Independent copy of `self`"
*>
fn TriMesh TriMesh.clone(&self, Allocator allocator)
{
	TriMesh copy;
	copy.init(allocator);
	copy.positions.push_all(self.positions.array_view());
	copy.normals.push_all(self.normals.array_view());
	copy.uvs.push_all(self.uvs.array_view());
	copy.colors.push_all(self.colors.array_view());
	copy.color_mode = self.color_mode;
	copy.masks.push_all(self.masks.array_view());
	copy.tangents.push_all(self.tangents.array_view());
	copy.indices.push_all(self.indices.array_view());
	copy.tri_materials.push_all(self.tri_materials.array_view());
	if (self.skin_skeleton.len > 0) copy.skin_skeleton = self.skin_skeleton.copy(allocator);
	copy.skin.push_all(self.skin.array_view());
	return copy;
}

<*
 Return true when `self` carries a complete per-vertex skin binding matching `positions`.

 @param [&in] self : "Triangle mesh to inspect"

 @return "True when `skin_skeleton` is non-empty and `skin.len() == positions.len()`"
*>
fn bool TriMesh.has_skin(&self) @inline
	=> self.skin_skeleton.len > 0 && self.skin.len() > 0 && self.skin.len() == self.positions.len();

struct TriangulateCreaseFan @local
{
	List {sz} slots;
	List {uint} prev;
	List {uint} next;
	List {bool} in_comp;
	List {sz} queue;
	List {sz} seen_faces;
}

fn bool fan_corners_share_smooth_edge(
	PolyMesh* mesh,
	uint vi,
	uint[2] edges_a,
	uint pb,
	uint nb,
	double hard_thresh) @local @inline
{
	foreach (u : edges_a)
	{
		if (u == vi || (u != pb && u != nb)) continue;
		if (mesh.edge_crease(vi, u) < hard_thresh) return true;
	}
	return false;
}

fn Vec3d triangulate_creased_corner_normal(
	PolyMesh* mesh,
	sz slot,
	uint vi,
	Vec3d fallback_n,
	sz[] vert_face_head,
	sz[] face_corner_next,
	sz[] face_corner_face,
	Vec3d[] fnormals,
	double[] face_cos,
	TriangulateCreaseFan* fan) @local
{
	fan.slots.clear();
	fan.prev.clear();
	fan.next.clear();
	sz start_idx = -1;

	for (sz cur = vert_face_head[vi]; cur >= 0; cur = face_corner_next[cur])
	{
		Face af = mesh.faces[face_corner_face[cur]];
		sz ak = cur - af.start;
		if (cur == slot) start_idx = fan.slots.len();
		fan.slots.push(cur);
		fan.prev.push(mesh.face_verts[af.start + (ak + af.count - 1) % af.count]);
		fan.next.push(mesh.face_verts[af.start + (ak + 1) % af.count]);
	}
	if (start_idx < 0) return fallback_n;

	sz m = fan.slots.len();
	fan.in_comp.clear();
	for (sz ci = 0; ci < m; ci++) fan.in_comp.push(false);
	fan.queue.clear();
	fan.in_comp[start_idx] = true;
	fan.queue.push(start_idx);

	double hard_thresh = (double)CREASE_SHARP_NORMAL_THRESHOLD;
	for (sz qh = 0; qh < fan.queue.len(); qh++)
	{
		sz ca = fan.queue[qh];
		sz fa = face_corner_face[fan.slots[ca]];
		Vec3d na = fnormals[fa];
		double cos_a = face_cos[fa];
		uint[2] edges_a = { fan.prev[ca], fan.next[ca] };

		for (sz cb = 0; cb < m; cb++)
		{
			if (fan.in_comp[cb]) continue;
			sz fb = face_corner_face[fan.slots[cb]];
			if (fb != fa && na.dot(fnormals[fb]) < math::max(cos_a, face_cos[fb])) continue;
			if (!fan_corners_share_smooth_edge(mesh, vi, edges_a, fan.prev[cb], fan.next[cb], hard_thresh)) continue;
			fan.in_comp[cb] = true;
			fan.queue.push(cb);
		}
	}

	Vec3d acc = { 0, 0, 0 };
	fan.seen_faces.clear();
	for (sz ci = 0; ci < m; ci++)
	{
		if (!fan.in_comp[ci]) continue;
		sz adj_fi = face_corner_face[fan.slots[ci]];
		if (fan.seen_faces.contains(adj_fi)) continue;
		fan.seen_faces.push(adj_fi);
		acc += fnormals[adj_fi];
	}
	Vec3d smoothed = kmath::vec3d_safe_norm(acc);
	return smoothed.dot(smoothed) > 0.5 ? smoothed : fallback_n;
}

<*
 Triangulate `self` into a render/export-ready `TriMesh` with either flat or
 crease-angle-weighted smooth vertex normals. Corners with identical position, normal, UV,
 and material share one vertex.

 @param [&in] self : "Source polygonal mesh"
 @param [&inout] allocator : "Allocator for the returned `TriMesh`"
 @return "Owned triangulated mesh"
*>
fn TriMesh PolyMesh.triangulate(&self, Allocator allocator) => @pool()
{
	TriMesh out;
	out.init(allocator);
	out.color_mode = self.vcolor_mode;
	if (self.faces.len() == 0 || self.verts.len() == 0) return out;

	bool has_uvs = self.uvs.len() == self.face_verts.len() && self.uvs.len() > 0;
	bool has_colors = self.vcolors.len() == self.verts.len() && self.vcolors.len() > 0;
	bool has_masks = self.vmasks.len() == self.verts.len() && self.vmasks.len() > 0;
	bool has_skin = self.has_skin();
	if (has_skin) out.skin_skeleton = self.skin_skeleton.copy(allocator);
	sz face_count = self.faces.len();

	// Precompute face normals and effective per-face shading once in scratch memory.
	Vec3d[] fnormals = alloc::new_array(tmem, Vec3d, face_count);
	bool[] face_smooth = alloc::new_array(tmem, bool, face_count);
	double[] face_cos = alloc::new_array(tmem, double, face_count);
	bool any_smooth = false;
	for (sz fi = 0; fi < face_count; fi++)
	{
		fnormals[fi] = self.face_normal(fi);
		bool sm = self.face_is_smooth(fi);
		face_smooth[fi] = sm;
		if (sm)
		{
			any_smooth = true;
			double ang = math::clamp((double)self.face_smooth_angle(fi), 0.0, 180.0);
			face_cos[fi] = math::cos(kmath::deg_to_rad(ang));
		}
	}

	// For smooth faces, build vertex -> incident smooth-face adjacency list.
	// Flat faces are omitted so they never average with or bleed into smooth neighbors.
	sz[] vert_face_head = {};
	sz[] face_corner_next = {};
	sz[] face_corner_face = {};

	if (any_smooth)
	{
		vert_face_head = alloc::new_array(tmem, sz, self.verts.len());
		foreach (&h : vert_face_head) *h = -1;
		face_corner_next = alloc::new_array(tmem, sz, self.face_verts.len());
		face_corner_face = alloc::new_array(tmem, sz, self.face_verts.len());

		for (sz fi = 0; fi < face_count; fi++)
		{
			if (!face_smooth[fi]) continue;
			Face f = self.faces[fi];
			for (sz k = 0; k < f.count; k++)
			{
				sz slot = f.start + k;
				uint vi = self.face_verts[slot];
				face_corner_next[slot] = vert_face_head[vi];
				face_corner_face[slot] = fi;
				vert_face_head[vi] = slot;
			}
		}
	}

	bool has_hard_creases = false;
	bool[] vert_has_hard_crease = {};
	TriangulateCreaseFan crease_fan;

	if (any_smooth && self.edge_creases.len() > 0)
	{
		sz nv = self.verts.len();
		double hard_thresh = (double)CREASE_SHARP_NORMAL_THRESHOLD;
		self.edge_creases.@each_entry(; entry)
		{
			uint ea = (uint)(entry.key >> 32);
			uint eb = (uint)entry.key;
			if (entry.value >= hard_thresh && ea != eb && ea < (usz)nv && eb < (usz)nv)
			{
				if (!has_hard_creases)
				{
					vert_has_hard_crease = alloc::new_array(tmem, bool, nv);
					has_hard_creases = true;
				}
				vert_has_hard_crease[ea] = true;
				vert_has_hard_crease[eb] = true;
			}
		};
		if (has_hard_creases)
		{
			crease_fan.slots.tinit(16);
			crease_fan.prev.tinit(16);
			crease_fan.next.tinit(16);
			crease_fan.in_comp.tinit(16);
			crease_fan.queue.tinit(16);
			crease_fan.seen_faces.tinit(16);
		}
	}

	// Corners share an output vertex when source vertex, normal, UV, and material all match, so
	// smooth surfaces export one vertex per position while hard edges and UV seams still split.
	// Each source vertex chains its output vertices; chains stay short (one per seam/crease side).
	uint[] out_head = alloc::new_array(tmem, uint, self.verts.len());
	foreach (&h : out_head) *h = uint::max;
	List {uint} out_next;
	out_next.tinit(self.face_verts.len());
	List {MatId} out_mat;
	out_mat.tinit(self.face_verts.len());
	uint[] corner_out = alloc::new_array(tmem, uint, self.face_verts.len());

	sz max_face_tris = 0;
	foreach (f : self.faces)
	{
		if (f.count >= 3 && f.count - 2 > max_face_tris) max_face_tris = f.count - 2;
	}
	sz[3][] face_tris = max_face_tris > 0 ? alloc::new_array(tmem, sz[3], max_face_tris) : {};
	Vec3d[] vert_slice = self.verts.array_view();

	for (sz fi = 0; fi < face_count; fi++)
	{
		Face f = self.faces[fi];
		if (f.count < 3) continue;
		Vec3d fn_d = fnormals[fi];

		for (sz k = 0; k < f.count; k++)
		{
			sz slot = f.start + k;
			uint vi = self.face_verts[slot];
			Vec3d n = fn_d;

			if (face_smooth[fi])
			{
				if (has_hard_creases && vert_has_hard_crease[vi])
				{
					n = triangulate_creased_corner_normal(
						self, slot, vi, fn_d, vert_face_head, face_corner_next,
						face_corner_face, fnormals, face_cos, &crease_fan);
				}
				else
				{
					double fi_cos = face_cos[fi];
					Vec3d acc = { 0, 0, 0 };
					sz cur = vert_face_head[vi];
					while (cur >= 0)
					{
						sz adj_fi = face_corner_face[cur];
						Vec3d adj_n = fnormals[adj_fi];
						double cos_thresh = math::max(fi_cos, face_cos[adj_fi]);
						if (adj_fi == fi || fn_d.dot(adj_n) >= cos_thresh)
						{
							acc += adj_n;
						}
						cur = face_corner_next[cur];
					}
					Vec3d smoothed = kmath::vec3d_safe_norm(acc);
					if (smoothed.dot(smoothed) > 0.5) n = smoothed;
				}
			}

			Vec3f nf = kmath::vec3d_to_f(n);
			Vec2f uv = has_uvs ? self.uvs[slot] : (Vec2f){};
			uint found = uint::max;
			for (uint cur = out_head[vi]; cur != uint::max; cur = out_next[(sz)cur])
			{
				if (out_mat[(sz)cur] != f.material || out.normals[(sz)cur] != nf) continue;
				if (has_uvs && out.uvs[(sz)cur] != uv) continue;
				found = cur;
				break;
			}
			if (found == uint::max)
			{
				found = (uint)out.positions.len();
				out.positions.push(kmath::vec3d_to_f(self.verts[(sz)vi] - self.pivot));
				out.normals.push(nf);
				if (has_uvs) out.uvs.push(uv);
				if (has_colors) out.colors.push(self.vcolors[(sz)vi]);
				if (has_masks) out.masks.push(self.vmasks[(sz)vi]);
				if (has_skin) out.skin.push(self.skin[(sz)vi]);
				out_mat.push(f.material);
				out_next.push(out_head[vi]);
				out_head[vi] = found;
			}
			corner_out[slot] = found;
		}

		// Triangulate polygon face using the shared 2D ear-clip + constrained Delaunay helper.
		sz n_tris = triangulate_face_corners(vert_slice, self.face_indices(fi), fn_d, face_tris);
		for (sz ti = 0; ti < n_tris; ti++)
		{
			sz[3] t = face_tris[ti];
			out.indices.push(corner_out[f.start + t[0]]);
			out.indices.push(corner_out[f.start + t[1]]);
			out.indices.push(corner_out[f.start + t[2]]);
			out.tri_materials.push(f.material);
		}
	}

	return out;
}
