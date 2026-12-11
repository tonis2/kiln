<*
 End-to-end Phase 3 scene bake orchestrator and geometry-map cache.

 Ensures every target part has valid `[0, 1]^2` UVs and MikkTSpace tangents, bakes or
 reuses cached UV-space 3D geometry maps (with cross-part contact AO invalidation),
 and synthesizes per-material 8-bit PBR texture sets for `.glb` export and preview.
*>
module kiln::tex;

import std::collections::list;
import std::collections::map;
import std::io::path;
import std::math;
import kiln::kmath;
import kiln::mesh;

<* Returned when scene baking finds no visible geometry, a missing part, or an unbaked material slot. *>
excuse BAKE_EMPTY_SCENE, BAKE_PART_NOT_FOUND, BAKE_TEXTURE_NOT_FOUND;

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

const double DEFAULT_UNWRAP_ANGLE_DEG @local = 45.0;
const double LOD_SHARP_ANGLE_DEG @local = 35.0;
// Auto gutter targets ~4 texels (one 4x4 KTX2 block) so seams stay bleed-free without
// starving small charts or wasting atlas area at 1024-4096px.
const double AUTO_GUTTER_TEXELS @local = 4.0;
const double AUTO_MARGIN_MIN @local = 0.003;
const double AUTO_MARGIN_MAX @local = 0.010;

<* Cache of baked UV-space geometry maps keyed by mesh, occluder scene, and bake-options hash. *>
struct BakeCache
{
	Allocator allocator;                 // owner of `geom_maps` and every cached `BakedMaps`
	HashMap {ulong, BakedMaps} geom_maps;
	sz hits;                             // cache hits served by `bake_scene`
	sz misses;                           // cache misses baked and inserted
}

<* Triangulated part geometry with UVs, MikkTSpace tangents, and synthesized PBR textures per material. *>
struct BakedPart
{
	String part_name;                    // owned by `BakedScene.allocator`
	Vec3d pivot;                         // world export origin matching `part.mesh.pivot` (or `{0,0,0}` if merged)
	mesh::ColliderMode collider;         // authored physics collider copied from `part.mesh.collider`
	mesh::TriMesh tri;                   // triangulated local-space LOD0 mesh with `uvs` and MikkTSpace `tangents`
	List {mesh::TriMesh} lods;           // decimated LOD1..LOD{N-1} meshes sharing `mat_ids`/`textures` (empty when `lods <= 1`)
	List {mesh::MatId} mat_ids;          // distinct material IDs synthesized for this part (1:1 with `textures`)
	List {BakedPbrTextures} textures;    // synthesized PBR texture sets matching `mat_ids`
}

<* Collection of baked parts and PBR texture sets ready for `.glb` export and GGX software preview. *>
struct BakedScene
{
	Allocator allocator;                 // owner of all part names, meshes, textures, and maps
	List {BakedPart} parts;              // insertion-ordered baked parts
	HashMap {String, sz} part_map;       // part name -> index in `parts`
	bool merged;                         // true when all visible parts were merged into one baked mesh
	bool culled;                         // true when hidden contact faces were culled before baking
}

<* Configuration for `bake_scene`. *>
struct SceneBakeOptions
{
	BakeOptions bake;                    // geometry map bake settings (res, AO, sharp edges, dilation)
	SynthOptions synth;                  // PBR synthesis settings (bump strength, gutter, threads)
	double unwrap_angle_deg;             // auto-unwrap chart angle threshold (`<= 0` -> `45.0`)
	double unwrap_margin;                // auto-unwrap UV gutter margin (`<= 0` -> ~4 texels for bake res)
	String part_name;                    // empty = bake all visible parts; non-empty = isolate that part
	bool merge_all;                      // when true and `part_name` empty, merge visible parts into `"merged"`
	bool skip_flat_materials;            // when true, skip synthesizing maps for materials absent from `shaders`
	TexProgram* override_shader;         // optional global shader overriding per-material lookup
	bool cull_hidden;                    // when true, cull 100%-covered contact faces before UV unwrap and bake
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

fn void free_baked_part(BakedPart* self, Allocator allocator) @local
{
	if (self.part_name.len > 0) alloc::free(allocator, self.part_name);
	self.tri.free();
	foreach (&lod : self.lods) lod.free();
	self.lods.free();
	self.mat_ids.free();
	foreach (&tex : self.textures) tex.free();
	self.textures.free();
	*self = {};
}

<*
 Initialize an empty `BakedScene` owned by `allocator`.

 @param [&out] self : "Baked scene to initialize"
 @param [&inout] allocator : "Owner allocator for parts, meshes, and textures"
*>
fn void BakedScene.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.parts.init(allocator);
	self.part_map.init(allocator);
}

<*
 Release every baked part, mesh, texture set, and lookup map owned by `self`.

 @param [&inout] self : "Baked scene to free"
*>
fn void BakedScene.free(&self)
{
	if (self.allocator == null) return;
	foreach (&part : self.parts) free_baked_part(part, self.allocator);
	self.parts.free();
	self.part_map.free();
	*self = {};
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

fn ulong pipe_mix_u64(ulong h, ulong v) @local @inline
{
	h ^= v;
	return h * 0x100000001b3;
}

fn ulong pipe_mix_f64(ulong h, double v) @local @inline
{
	double norm = v == 0.0 ? 0.0 : v;
	return pipe_mix_u64(h, bitcast(norm, ulong));
}

// Hash all visible scene occluders so moving a neighboring part invalidates cross-part AO cache entries.
fn ulong compute_occluder_scene_hash(mesh::Scene* scene) @local
{
	ulong h = 0xcbf29ce484222325;
	foreach (&part : scene.parts)
	{
		if (part.hidden) continue;
		mesh::PolyMesh* m = &part.mesh;
		if (m.verts.len() == 0 || m.faces.len() == 0) continue;

		h = pipe_mix_u64(h, (ulong)m.verts.len());
		foreach (v : m.verts)
		{
			h = pipe_mix_f64(h, v.x);
			h = pipe_mix_f64(h, v.y);
			h = pipe_mix_f64(h, v.z);
		}
		h = pipe_mix_u64(h, (ulong)m.faces.len());
		foreach (f : m.faces)
		{
			h = pipe_mix_u64(h, (ulong)f.start);
			h = pipe_mix_u64(h, (ulong)f.count);
		}
		h = pipe_mix_u64(h, (ulong)m.face_verts.len());
		foreach (vi : m.face_verts) h = pipe_mix_u64(h, (ulong)vi);
	}
	return kmath::splitmix64(h);
}

fn bool mesh_has_valid_uvs(mesh::PolyMesh* m) @local @inline
{
	return m.uvs.len() > 0 && m.uvs.len() == m.face_verts.len();
}

fn mesh::MatId normalize_scene_mat(mesh::Scene* scene, mesh::MatId id) @local @inline
{
	return (sz)id < scene.materials.len() ? id : (mesh::MatId)0;
}

struct SharedOccluder @local
{
	mesh::Scene* scene;
	bool ao_enabled;
	bool initialized;
	BakeOccluder occ;
	Allocator allocator;
}

fn BakeOccluder* SharedOccluder.acquire(&self, mesh::TriMesh* fallback_tri, Vec3f pivot, bool need_bvh = false)
{
	if (!self.ao_enabled && !need_bvh) return null;
	if (!self.initialized)
	{
		self.occ.init(self.scene, fallback_tri, pivot, self.allocator);
		self.initialized = true;
	}
	return &self.occ;
}

fn void SharedOccluder.free(&self)
{
	if (self.initialized)
	{
		self.occ.free();
		self.initialized = false;
	}
}

fn bool is_material_tileable(
	mesh::MatId mid,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts) @local
{
	if (opts.override_shader != null) return opts.override_shader.tileable;
	if (shaders != null && shaders.has_key(mid)) return shaders.get_ref(mid)!!.tileable;
	return false;
}

fn void count_mesh_material_modes(
	mesh::Scene* scene,
	mesh::PolyMesh* m,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	sz* out_tileable,
	sz* out_non_tileable) @local => @pool()
{
	*out_tileable = 0;
	*out_non_tileable = 0;
	if (m.faces.len() == 0) return;
	bool[] seen = alloc::new_array(tmem, bool, scene.materials.len());
	foreach (f : m.faces)
	{
		if (f.count < 3) continue;
		mesh::MatId mid = normalize_scene_mat(scene, f.material);
		if (seen[(sz)mid]) continue;
		seen[(sz)mid] = true;
		if (is_material_tileable(mid, shaders, opts))
		{
			(*out_tileable)++;
		}
		else
		{
			(*out_non_tileable)++;
		}
	}
}

fn void apply_tileable_box_uvs(
	mesh::PolyMesh* m,
	mesh::Scene* scene,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts) @local
{
	sz total_corners = m.face_verts.len();
	if (total_corners == 0 || m.faces.len() == 0) return;

	if (m.uvs.len() != total_corners)
	{
		m.uvs.clear();
		m.uvs.reserve(total_corners);
		for (sz i = 0; i < total_corners; i++) m.uvs.push({ 0.0f, 0.0f });
	}

	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		mesh::Face f = m.faces[fi];
		if (f.count < 3) continue;
		mesh::MatId mid = normalize_scene_mat(scene, f.material);
		if (!is_material_tileable(mid, shaders, opts)) continue;

		Vec3d n = m.face_normal(fi);
		double ax = math::abs(n.x);
		double ay = math::abs(n.y);
		double az = math::abs(n.z);

		// Bias slightly toward Y so 45-degree chamfered bevels share continuous top-down (x, z) grain.
		bool use_y = ay >= ax * 0.85 && ay >= az * 0.85;
		bool use_x = !use_y && ax >= az;

		for (sz ci = 0; ci < f.count; ci++)
		{
			sz slot = f.start + ci;
			Vec3d v = m.verts[m.face_verts[slot]];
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
			m.uvs[slot] = { u, v_coord };
		}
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
	Allocator allocator) @local
{
	ulong cache_key = compute_mesh_bake_hash(work_mesh, bake_opts);
	if (has_occluder_hash)
	{
		cache_key = kmath::splitmix64(cache_key ^ (occluder_hash * 0x9e3779b97f4a7c15));
	}

	bool need_bvh = !bake_opts.disable_ao || bake_opts.bake_thickness;
	if (cache != null)
	{
		if (try cached = cache.geom_maps.get_ref(cache_key))
		{
			cache.hits++;
			return cached;
		}
		BakeOccluder* occ = occluder.acquire(tri, kmath::vec3d_to_f(work_mesh.pivot), need_bvh);
		BakedMaps fresh = bake_geometry_maps_with_occluder(work_mesh, tri, occ, bake_opts, cache.allocator)!;
		cache.geom_maps[cache_key] = fresh;
		cache.misses++;
		return cache.geom_maps.get_ref(cache_key)!!;
	}

	BakeOccluder* occ = occluder.acquire(tri, kmath::vec3d_to_f(work_mesh.pivot), need_bvh);
	*local_maps = bake_geometry_maps_with_occluder(work_mesh, tri, occ, bake_opts, allocator)!;
	return local_maps;
}

fn TexProgram* resolve_material_program(
	mesh::Scene* scene,
	mesh::MatId mid,
	HashMap {mesh::MatId, TexProgram}* shaders,
	SceneBakeOptions opts,
	TexProgram* flat_prog,
	bool* owns_flat,
	Allocator allocator) @local
{
	if (opts.override_shader != null) return opts.override_shader;
	if (shaders != null && shaders.has_key(mid)) return shaders.get_ref(mid)!!;
	if (!opts.skip_flat_materials)
	{
		*flat_prog = tex_program_from_flat(scene.material_of(mid), allocator);
		*owns_flat = true;
		return flat_prog;
	}
	return null;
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

fn BakedPart? bake_one_mesh(
	mesh::Scene* scene,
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
	Allocator allocator) @local
{
	mesh::PolyMesh work_copy;
	bool cloned = false;
	defer if (cloned) work_copy.free();

	bool per_material_atlas = false;
	mesh::PolyMesh* work_mesh = src_mesh;

	if (opts.cull_hidden)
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

	if (!mesh_has_valid_uvs(work_mesh))
	{
		if (!cloned)
		{
			work_copy = src_mesh.clone(allocator);
			cloned = true;
		}
		sz n_tileable;
		sz n_non_tileable;
		count_mesh_material_modes(scene, &work_copy, shaders, opts, &n_tileable, &n_non_tileable);
		if (n_non_tileable > 0)
		{
			if (n_tileable + n_non_tileable > 1)
			{
				foreach (&f : work_copy.faces)
				{
					f.material = normalize_scene_mat(scene, f.material);
				}
				// Pack each non-tileable material independently into its own full [0, 1]^2 atlas.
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
			apply_tileable_box_uvs(&work_copy, scene, shaders, opts);
		}
		work_mesh = &work_copy;
	}

	uint tile_res = opts.bake.res > 0 ? math::clamp(opts.bake.res, MIN_BAKE_RES, MAX_BAKE_RES) : DEFAULT_BAKE_RES;

	BakedPart out = {
		.part_name = part_name.copy(allocator),
		.pivot = work_mesh.pivot,
		.collider = work_mesh.collider,
		.tri = work_mesh.triangulate(allocator),
	};
	out.lods.init(allocator);
	out.mat_ids.init(allocator);
	out.textures.init(allocator);
	defer (catch err) free_baked_part(&out, allocator);

	if (out.tri.positions.len() == 0 || out.tri.indices.len() < 3) return BAKE_EMPTY_SCENE~;

	// Compute MikkTSpace tangents before baking so normal-map synthesis and export share one TBN basis.
	mesh::compute_tangents(&out.tri);

	if (opts.lods > 1)
	{
		double step_ratio = opts.lod_ratio > 0.0 ? opts.lod_ratio : DEFAULT_LOD_RATIO;
		mesh::PolyMesh cur_poly = work_mesh.clone(allocator);
		defer cur_poly.free();

		mesh::DecimateOptions dec_opts = {
			.ratio = step_ratio,
			.preserve_boundary = true,
			.preserve_uv = true,
			.preserve_materials = true,
			.sharp_angle_deg = LOD_SHARP_ANGLE_DEG,
		};

		out.lods.reserve((sz)(opts.lods - 1));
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
			mesh::TriMesh lod_tri = cur_poly.triangulate(allocator);
			mesh::compute_tangents(&lod_tri);
			out.lods.push(lod_tri);
		}
	}

	// Collect distinct materials in deterministic first-seen triangle order.
	List {mesh::MatId} distinct;
	distinct.init(allocator);
	defer distinct.free();
	@pool()
	{
		bool[] seen_mat = alloc::new_array(tmem, bool, scene.materials.len());
		foreach (raw_mid : out.tri.tri_materials)
		{
			mesh::MatId mid = normalize_scene_mat(scene, raw_mid);
			if (!seen_mat[(sz)mid])
			{
				seen_mat[(sz)mid] = true;
				distinct.push(mid);
			}
		}
	};

	if (per_material_atlas)
	{
		foreach (mid : distinct)
		{
			TexProgram flat_prog;
			bool owns_flat = false;
			defer if (owns_flat) flat_prog.free();

			TexProgram* prog_ptr = resolve_material_program(
				scene, mid, shaders, opts, &flat_prog, &owns_flat, allocator);
			if (prog_ptr == null) continue;

			if (prog_ptr.tileable)
			{
				BakedPbrTextures textures = synthesize_tileable_pbr(prog_ptr, tile_res, opts.synth, allocator);
				out.mat_ids.push(mid);
				out.textures.push(textures);
				continue;
			}

			BakeOptions mat_bake = opts.bake;
			mat_bake.filter_material = true;
			mat_bake.material_filter = mid;
			if (prog_ptr.uses_thickness) mat_bake.bake_thickness = true;

			BakedMaps mat_local_maps;
			defer mat_local_maps.free();
			BakedMaps* maps_ptr = lookup_or_bake_maps(
				work_mesh,
				&out.tri,
				occluder,
				mat_bake,
				has_occluder_hash,
				occluder_hash,
				cache,
				&mat_local_maps,
				allocator)!;

			BakedPbrTextures textures = synthesize_pbr(maps_ptr, prog_ptr, opts.synth, allocator);
			out.mat_ids.push(mid);
			out.textures.push(textures);
		}
		return out;
	}

	bool any_material_active = false;
	bool any_non_tileable = false;
	bool need_thickness = opts.bake.bake_thickness;
	foreach (mid : distinct)
	{
		if (opts.override_shader != null)
		{
			any_material_active = true;
			if (!opts.override_shader.tileable)
			{
				any_non_tileable = true;
				if (opts.override_shader.uses_thickness) need_thickness = true;
			}
		}
		else if (shaders != null && shaders.has_key(mid))
		{
			any_material_active = true;
			TexProgram* sh = shaders.get_ref(mid)!!;
			if (!sh.tileable)
			{
				any_non_tileable = true;
				if (sh.uses_thickness) need_thickness = true;
			}
		}
		else if (!opts.skip_flat_materials)
		{
			any_material_active = true;
			any_non_tileable = true;
		}
	}
	if (!any_material_active) return out;

	BakedMaps local_maps;
	defer local_maps.free();
	BakedMaps* maps_ptr = null;
	if (any_non_tileable)
	{
		BakeOptions shared_bake = opts.bake;
		shared_bake.bake_thickness = need_thickness;
		maps_ptr = lookup_or_bake_maps(
			work_mesh,
			&out.tri,
			occluder,
			shared_bake,
			has_occluder_hash,
			occluder_hash,
			cache,
			&local_maps,
			allocator)!;
	}

	foreach (mid : distinct)
	{
		TexProgram flat_prog;
		bool owns_flat = false;
		defer if (owns_flat) flat_prog.free();

		TexProgram* prog_ptr = resolve_material_program(
			scene, mid, shaders, opts, &flat_prog, &owns_flat, allocator);
		if (prog_ptr == null) continue;

		BakedPbrTextures textures = prog_ptr.tileable
			? synthesize_tileable_pbr(prog_ptr, tile_res, opts.synth, allocator)
			: synthesize_pbr(maps_ptr, prog_ptr, opts.synth, allocator);
		out.mat_ids.push(mid);
		out.textures.push(textures);
	}

	return out;
}

<*
 Unwrap (when needed), bake 3D geometry maps (with optional cache reuse), and synthesize
 per-material PBR textures for visible parts of `scene`.

 @param [&in] scene : "Source scene containing geometry and materials"
 @param [in] shaders : "Optional map from `MatId` to compiled procedural `TexProgram`"
 @param opts : "Bake, synthesis, unwrap, filtering, merge, and override options"
 @param [inout] cache : "Optional initialized `BakeCache` for reusing geometry maps across shader tweaks"
 @param [&inout] allocator : "Owner allocator for the returned `BakedScene`"
 @require scene.materials.len() > 0 : "Scene must be initialized"

 @return "Owned `BakedScene`; release with `BakedScene.free()`"
 @return? BAKE_EMPTY_SCENE, BAKE_PART_NOT_FOUND, BAKE_INVALID_ARGS, BAKE_NO_UVS, mesh::INVALID_UV_ARGS, mesh::UV_UNWRAP_FAILED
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
	if (opts.lods > MAX_LOD_LEVELS) return BAKE_INVALID_ARGS~;
	if (!math::is_finite(opts.lod_ratio)
		|| (opts.lod_ratio > 0.0 && (opts.lod_ratio < MIN_LOD_RATIO || opts.lod_ratio > MAX_LOD_RATIO)))
	{
		return BAKE_INVALID_ARGS~;
	}

	uint bake_res = opts.bake.res > 0 ? math::clamp(opts.bake.res, MIN_BAKE_RES, MAX_BAKE_RES) : DEFAULT_BAKE_RES;
	double auto_margin = math::clamp(AUTO_GUTTER_TEXELS / (double)bake_res, AUTO_MARGIN_MIN, AUTO_MARGIN_MAX);
	double unwrap_angle = opts.unwrap_angle_deg > 0.0 ? opts.unwrap_angle_deg : DEFAULT_UNWRAP_ANGLE_DEG;
	double unwrap_margin = opts.unwrap_margin > 0.0 ? opts.unwrap_margin : auto_margin;

	BakedScene baked;
	baked.init(allocator);
	baked.culled = opts.cull_hidden;
	defer (catch err) baked.free();

	bool[] mat_opaque = opts.cull_hidden ? build_bake_opaque_mask(scene, shaders, opts, allocator) : {};
	defer if (mat_opaque.len > 0) alloc::free(allocator, mat_opaque);

	sz visible_non_empty = 0;
	foreach (&part : scene.parts)
	{
		if (!part.hidden && part.mesh.verts.len() > 0 && part.mesh.faces.len() > 0)
		{
			visible_non_empty++;
		}
	}

	bool any_uses_thickness = opts.bake.bake_thickness
		|| (opts.override_shader != null && opts.override_shader.uses_thickness);
	if (!any_uses_thickness && shaders != null)
	{
		shaders.@each_entry(; entry)
		{
			if (entry.value.uses_thickness) any_uses_thickness = true;
		};
	}

	bool has_occluder_hash = (visible_non_empty > 1 || opts.cull_hidden) && (!opts.bake.disable_ao || any_uses_thickness);
	ulong occluder_hash = has_occluder_hash ? compute_occluder_scene_hash(scene) : 0;

	if (opts.part_name.len > 0)
	{
		sz idx = scene.part_map[opts.part_name] ?? BAKE_PART_NOT_FOUND~!;
		mesh::ScenePart* part = scene.parts.get_ref(idx);
		if (part.mesh.verts.len() == 0 || part.mesh.faces.len() == 0) return BAKE_EMPTY_SCENE~;

		SharedOccluder occ = {
			.scene = scene,
			.ao_enabled = !opts.bake.disable_ao,
			.allocator = allocator,
		};
		defer occ.free();

		BakedPart bp = bake_one_mesh(
			scene,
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
			allocator)!;
		baked.part_map[bp.part_name] = 0;
		baked.parts.push(bp);
		return baked;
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
			if (part.hidden) continue;
			if (part.mesh.verts.len() == 0 || part.mesh.faces.len() == 0) continue;
			merged.append(&part.mesh);
			merged_count++;
		}
		if (merged_count == 0 || merged.faces.len() == 0) return BAKE_EMPTY_SCENE~;

		// Keep the original unculled scene as AO/thickness occluder when `cull_hidden` removes contact faces.
		SharedOccluder occ = {
			.scene = opts.cull_hidden ? scene : null,
			.ao_enabled = !opts.bake.disable_ao,
			.allocator = allocator,
		};
		defer occ.free();

		bool merge_occ_hash = opts.cull_hidden && (!opts.bake.disable_ao || any_uses_thickness);
		BakedPart bp = bake_one_mesh(
			scene,
			-1,
			"merged",
			&merged,
			&occ,
			merge_occ_hash,
			merge_occ_hash ? occluder_hash : 0,
			shaders,
			mat_opaque,
			opts,
			unwrap_angle,
			unwrap_margin,
			cache,
			allocator)!;
		baked.merged = true;
		baked.part_map[bp.part_name] = 0;
		baked.parts.push(bp);
		return baked;
	}

	SharedOccluder occ = {
		.scene = scene,
		.ao_enabled = !opts.bake.disable_ao,
		.allocator = allocator,
	};
	defer occ.free();

	foreach (part_idx, &part : scene.parts)
	{
		if (part.hidden) continue;
		if (part.mesh.verts.len() == 0 || part.mesh.faces.len() == 0) continue;

		BakedPart? bp = bake_one_mesh(
			scene,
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
			allocator);
		if (catch err = bp)
		{
			if (err == BAKE_EMPTY_SCENE && opts.cull_hidden) continue;
			return err~;
		}
		sz slot = baked.parts.len();
		baked.part_map[bp.part_name] = slot;
		baked.parts.push(bp);
	}

	if (baked.parts.len() == 0) return BAKE_EMPTY_SCENE~;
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
 Write all synthesized PBR texture maps in `baked` as PNG files into `dir`.

 Uses bare `albedo.png` / `orm.png` / `normal.png` / `emissive.png` names when `baked`
 contains a single part with a single material; otherwise writes `<part>_<mat>_*.png`.
 Creates `dir` recursively if it does not yet exist.

 @param [&in] baked : "Baked scene to export"
 @param [in] dir : "Destination directory path"
 @param [in] scene : "Optional source scene used to resolve material names"
 @require dir.len > 0 : "Output directory cannot be empty"

 @return? path::mkdir!, write_pbr_maps_dir!
*>
fn void? write_baked_scene_maps(BakedScene* baked, String dir, mesh::Scene* scene = null) => @pool()
{
	path::mkdir(dir, recursive: true)!;

	sz total_sets = 0;
	foreach (&part : baked.parts) total_sets += part.textures.len();
	bool bare_names = baked.parts.len() == 1 && total_sets == 1;

	foreach (&part : baked.parts)
	{
		String part_tok = sanitize_filename_token(part.part_name);
		for (sz i = 0; i < part.textures.len(); i++)
		{
			String prefix = "";
			if (!bare_names)
			{
				mesh::MatId mid = part.mat_ids[i];
				String mat_name = (scene != null && (sz)mid < scene.materials.len())
					? scene.material_of(mid).name
					: string::tformat("mat%d", (uint)mid);
				prefix = string::tformat("%s_%s_", part_tok, sanitize_filename_token(mat_name));
			}
			write_pbr_maps_dir(part.textures.get_ref(i), dir, prefix)!;
		}
	}
}
