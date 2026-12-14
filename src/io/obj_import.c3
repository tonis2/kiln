<*
 Wavefront `.obj` (and `.mtl`) importer and unified `.obj`/`.glb`/`.gltf` dispatcher.

 Imports geometry into native right-handed Y-up `PolyMesh` meters, preserving quads and
 general polygons natively, flipping V (`1.0 - v`) into glTF top-left UV space, mapping
 `g`/`o` groups to `PolyMesh` `RegionId` face tags, and optionally loading `.mtl` materials,
 welding coincident vertices, centering XZ, and grounding `min.y` to `0`.
*>
module kiln::glb;

import std::collections::list;
import std::collections::map;
import std::core::dstring;
import std::io::file;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

<* Options controlling Wavefront `.obj` import, scaling, welding, placement, tags, and materials. *>
struct ObjImportOptions
{
	double scale;          // uniform scale factor (`<= 0` defaults to `1.0`)
	bool weld;             // default true: weld coincident vertices while preserving region tags
	double weld_eps;       // vertex weld tolerance in meters (`<= 0` defaults to `1e-6`)
	bool center;           // default false: center XZ bounding box at `(0, 0)`
	bool ground;           // default false: shift `min.y` to `0.0`
	bool groups_as_tags;   // default true: map OBJ `g` and `o` declarations to `RegionId` face tags
	bool import_materials; // default true: upsert `usemtl` / `mtllib` materials into `scene`
}

<* Unified options for `import_mesh` supporting `.obj`, `.glb`, and `.gltf`. *>
struct MeshImportOptions
{
	double scale;          // uniform scale factor (`<= 0` defaults to `1.0`)
	bool weld;             // default true: weld coincident vertices
	double weld_eps;       // vertex weld tolerance in meters (`<= 0` defaults to `1e-6`)
	bool center;           // default false: center XZ bounding box at `(0, 0)`
	bool ground;           // default false: shift `min.y` to `0.0`
	bool groups_as_tags;   // default true (`.obj` only): map `g`/`o` names to `RegionId` face tags
	bool import_materials; // default true: import materials into `scene`
	String node_name;      // optional (`.glb`/`.gltf` only): isolate a single named node
}

<*
 Return `ObjImportOptions` populated with standard `.obj` defaults
 (`scale = 1.0`, `weld = true`, `weld_eps = 1e-6`, `groups_as_tags = true`, `import_materials = true`).

 @return "Default `.obj` import options"
*>
fn ObjImportOptions default_obj_import_options()
{
	return {
		.scale = 1.0,
		.weld = true,
		.weld_eps = 1e-6,
		.center = false,
		.ground = false,
		.groups_as_tags = true,
		.import_materials = true,
	};
}

<*
 Return `MeshImportOptions` populated with standard defaults for `.obj`/`.glb`/`.gltf` import.

 @return "Default unified mesh import options"
*>
fn MeshImportOptions default_mesh_import_options()
{
	return {
		.scale = 1.0,
		.weld = true,
		.weld_eps = 1e-6,
		.center = false,
		.ground = false,
		.groups_as_tags = true,
		.import_materials = true,
		.node_name = "",
	};
}

fn bool is_obj_space(char c) @local @inline
{
	return c == ' ' || c == '\t' || c == '\r' || c == '\v' || c == '\f';
}

fn String next_obj_token(String* cursor) @local
{
	String s = *cursor;
	sz i = 0;
	while (i < s.len && is_obj_space(s[i])) i++;
	if (i >= s.len)
	{
		*cursor = "";
		return "";
	}
	sz start = i;
	while (i < s.len && !is_obj_space(s[i])) i++;
	*cursor = i < s.len ? s[i..] : "";
	return s[start:i - start];
}

fn double? parse_obj_double(String tok) @local @inline
{
	if (tok.len == 0) return IMPORT_OPEN_FAILED~;
	double? v = tok.to_double();
	if (catch v) return IMPORT_OPEN_FAILED~;
	if (!math::is_finite(v)) return IMPORT_OPEN_FAILED~;
	return v;
}

fn sz? resolve_obj_index(String tok, sz count) @local
{
	if (tok.len == 0) return IMPORT_OPEN_FAILED~;
	long? raw = tok.to_long();
	if (catch raw) return IMPORT_OPEN_FAILED~;
	if (raw > 0)
	{
		sz idx = (sz)raw - 1;
		if (idx >= count) return IMPORT_OPEN_FAILED~;
		return idx;
	}
	if (raw < 0)
	{
		sz idx = count + (sz)raw;
		if (idx < 0 || idx >= count) return IMPORT_OPEN_FAILED~;
		return idx;
	}
	return IMPORT_OPEN_FAILED~;
}

struct ObjCornerRef @local
{
	sz vert_idx;
	bool has_uv;
	sz uv_idx;
}

fn ObjCornerRef? parse_obj_corner(String tok, sz vert_count, sz uv_count) @local
{
	if (tok.len == 0) return IMPORT_OPEN_FAILED~;

	if (try s0 = tok.index_of_char('/'))
	{
		String v_str = tok[:s0];
		sz v_idx = resolve_obj_index(v_str, vert_count)!;
		String rest = s0 + 1 < tok.len ? tok[s0 + 1..] : "";

		String vt_str = rest;
		if (try s1 = rest.index_of_char('/'))
		{
			vt_str = rest[:s1];
		}

		if (vt_str.len > 0)
		{
			sz t_idx = resolve_obj_index(vt_str, uv_count)!;
			return { .vert_idx = v_idx, .has_uv = true, .uv_idx = t_idx };
		}
		return { .vert_idx = v_idx, .has_uv = false, .uv_idx = 0 };
	}

	sz v_idx = resolve_obj_index(tok, vert_count)!;
	return { .vert_idx = v_idx, .has_uv = false, .uv_idx = 0 };
}

fn String strip_obj_comment(String line) @local @inline
{
	if (try hash_idx = line.index_of_char('#'))
	{
		return line[:hash_idx].trim();
	}
	return line.trim();
}

// Read one logical line (honoring trailing `\` line continuations and `\r\n`/`\r`/`\n`).
// Returns false at EOF. Slices `src` directly unless a continuation forces use of `scratch`.
fn bool read_logical_line(String src, sz* pos, DString* scratch, String* out_line) @local
{
	sz n = src.len;
	if (*pos >= n) return false;

	scratch.clear();
	bool used_scratch = false;

	while (*pos < n)
	{
		sz line_start = *pos;
		sz i = line_start;
		while (i < n && src[i] != '\n' && src[i] != '\r') i++;
		String seg = i > line_start ? src[line_start:i - line_start] : "";

		if (i < n && src[i] == '\r')
		{
			i++;
			if (i < n && src[i] == '\n') i++;
		}
		else if (i < n && src[i] == '\n')
		{
			i++;
		}
		*pos = i;

		// Trim trailing whitespace before checking for `\` continuation.
		sz end = seg.len;
		while (end > 0 && is_obj_space(seg[end - 1])) end--;
		if (end > 0 && seg[end - 1] == '\\' && *pos < n)
		{
			if (!used_scratch) used_scratch = true;
			if (end > 1) scratch.append_string(seg[:end - 1]);
			scratch.append_char(' ');
			continue;
		}

		if (used_scratch)
		{
			scratch.append_string(seg);
			*out_line = scratch.str_view();
		}
		else
		{
			*out_line = seg;
		}
		return true;
	}

	if (used_scratch)
	{
		*out_line = scratch.str_view();
		return true;
	}
	return false;
}

fn String resolve_sibling_path(String base_path, String rel_name) @local
{
	if (rel_name.len == 0) return "";
	if (rel_name[0] == '/' || (rel_name.len >= 2 && rel_name[1] == ':')) return rel_name;
	sz sep = -1;
	for (sz i = base_path.len; i > 0; i--)
	{
		char c = base_path[i - 1];
		if (c == '/' || c == '\\')
		{
			sep = i - 1;
			break;
		}
	}
	if (sep < 0) return rel_name;
	return string::tformat("%s%s", base_path[:sep + 1], rel_name);
}

struct MtlEntry @local
{
	MaterialDef def;
	bool has_pr;
}

fn void commit_mtl_entry(
	HashMap {String, MaterialDef}* mtls,
	MtlEntry* cur,
	bool active,
	Allocator name_alloc) @local
{
	if (!active || cur.def.name.len == 0) return;
	if (try existing = mtls.get_ref(cur.def.name))
	{
		// Keep key's owned string stable when overwriting.
		String owned_name = existing.name;
		*existing = cur.def;
		existing.name = owned_name;
		return;
	}
	MaterialDef stored = cur.def;
	stored.name = cur.def.name.copy(name_alloc);
	(*mtls)[stored.name] = stored;
}

fn bool parse_mtl_rgb(String rest, Vec3f* out) @local
{
	double? r = parse_obj_double(next_obj_token(&rest));
	if (catch r) return false;
	double g = parse_obj_double(next_obj_token(&rest)) ?? r;
	double b = parse_obj_double(next_obj_token(&rest)) ?? g;
	*out = {
		math::clamp((float)r, 0.0f, 1.0f),
		math::clamp((float)g, 0.0f, 1.0f),
		math::clamp((float)b, 0.0f, 1.0f),
	};
	return true;
}

fn void parse_mtl_file(
	String mtl_path,
	HashMap {String, MaterialDef}* mtls,
	Allocator name_alloc) @local => @pool()
{
	char[]? raw = file::load(mem, mtl_path);
	if (catch raw) return;
	defer alloc::free(mem, raw);

	String text = (String)raw;
	sz pos = 0;
	DString scratch;
	scratch.tinit(256);

	MtlEntry cur = { .def = mesh::default_material() };
	bool active = false;
	String line;

	while (read_logical_line(text, &pos, &scratch, &line))
	{
		String clean = strip_obj_comment(line);
		if (clean.len == 0) continue;

		String rest = clean;
		String cmd = next_obj_token(&rest);
		rest = rest.trim();

		switch (cmd)
		{
			case "newmtl":
				commit_mtl_entry(mtls, &cur, active, name_alloc);
				cur = { .def = mesh::default_material() };
				cur.def.name = rest.copy(tmem);
				active = rest.len > 0;
			case "Kd":
				Vec3f col;
				if (active && parse_mtl_rgb(rest, &col))
				{
					cur.def.base_color.x = col.x;
					cur.def.base_color.y = col.y;
					cur.def.base_color.z = col.z;
				}
			case "Ks":
				Vec3f spec;
				if (active && parse_mtl_rgb(rest, &spec))
				{
					cur.def.has_specular = true;
					cur.def.specular = 1.0f;
					cur.def.specular_color = spec;
				}
			case "Ke":
				Vec3f em;
				if (active && parse_mtl_rgb(rest, &em))
				{
					cur.def.emissive = em;
					if (em.x > 0.0f || em.y > 0.0f || em.z > 0.0f) cur.def.emissive_strength = 1.0f;
				}
			case "Ns":
				if (!active || cur.has_pr) continue;
				if (try ns = parse_obj_double(next_obj_token(&rest)))
				{
					float rough = math::sqrt(2.0f / (math::max((float)ns, 0.0f) + 2.0f));
					cur.def.roughness = math::clamp(rough, 0.04f, 1.0f);
				}
			case "d":
				if (!active) continue;
				if (try alpha = parse_obj_double(next_obj_token(&rest)))
				{
					cur.def.base_color.w = math::clamp((float)alpha, 0.0f, 1.0f);
				}
			case "Tr":
				if (!active) continue;
				if (try tr = parse_obj_double(next_obj_token(&rest)))
				{
					cur.def.base_color.w = math::clamp(1.0f - (float)tr, 0.0f, 1.0f);
				}
			case "Pm":
				if (!active) continue;
				if (try pm = parse_obj_double(next_obj_token(&rest)))
				{
					cur.def.metallic = math::clamp((float)pm, 0.0f, 1.0f);
				}
			case "Pr":
				if (!active) continue;
				if (try pr = parse_obj_double(next_obj_token(&rest)))
				{
					cur.def.roughness = math::clamp((float)pr, 0.0f, 1.0f);
					cur.has_pr = true;
				}
			default:
				continue;
		}
	}

	commit_mtl_entry(mtls, &cur, active, name_alloc);
}

fn void update_active_obj_region(
	mesh::PolyMesh* result,
	String cur_group,
	String cur_object,
	String* cached_tag_name,
	RegionId* cur_rid) @local @inline
{
	String tag = cur_group.len > 0 ? cur_group : cur_object;
	if (tag.len == 0)
	{
		*cached_tag_name = "";
		*cur_rid = 0;
	}
	else if (tag != *cached_tag_name)
	{
		*cached_tag_name = tag;
		*cur_rid = result.intern_region(tag);
	}
}

fn void finalize_imported_placement(mesh::PolyMesh* m, bool center, bool ground) @private @inline
{
	if (center) mesh::op_center(m, true, false, true);
	if (ground) mesh::op_ground(m, 0.0);
	if (center || ground) m.pivot = { 0.0, 0.0, 0.0 };
}

fn bool is_clear_group_token(String tok) @local @inline
{
	return tok.len == 0 || tok == "off" || tok == "null" || tok == "(null)" || tok == "default";
}

<*
 Import polygonal geometry, UVs, group/object region tags, and optional materials from a
 Wavefront `.obj` file.

 Preserves triangles, quads, and general polygons natively in `PolyMesh`, flips OBJ V
 coordinates (`1.0 - v`) into glTF top-left `(0, 0)` convention, maps `g`/`o` group names
 to `PolyMesh` `RegionId` face tags, and supports positive and negative relative indices.

 @param path : "Source `.obj` file path"
 @param [inout] scene : "Optional scene to upsert `usemtl` / `mtllib` materials into"
 @param opts : "Scale, welding, centering, grounding, tag, and material import options"
 @param [&inout] allocator : "Owner allocator for the returned `PolyMesh`"
 @require path.len > 0 : "Import path cannot be empty"

 @return "Owned `PolyMesh` in native right-handed Y-up meters"
 @return? IMPORT_OPEN_FAILED, IMPORT_EMPTY_MESH, IMPORT_BUDGET_EXCEEDED
*>
fn mesh::PolyMesh? import_obj(
	String path,
	mesh::Scene* scene = null,
	ObjImportOptions opts = default_obj_import_options(),
	Allocator allocator = mem) => @pool()
{
	char[]? raw_bytes = file::load(mem, path);
	if (catch raw_bytes) return IMPORT_OPEN_FAILED~;
	defer alloc::free(mem, raw_bytes);
	if (raw_bytes.len == 0) return IMPORT_EMPTY_MESH~;

	double eff_scale = (math::is_finite(opts.scale) && opts.scale > 0.0) ? opts.scale : 1.0;

	List {Vec3d} raw_verts;
	raw_verts.init(mem, 1024);
	defer raw_verts.free();

	List {uint} vert_remap;
	vert_remap.init(mem, 1024);
	defer vert_remap.free();

	List {Vec2f} raw_uvs;
	raw_uvs.init(mem, 1024);
	defer raw_uvs.free();

	HashMap {String, MaterialDef} mtl_defs;
	mtl_defs.init(mem, 16);
	defer
	{
		mtl_defs.@each_entry(; entry)
		{
			if (entry.value.name.len > 0) alloc::free(mem, entry.value.name);
		};
		mtl_defs.free();
	}

	HashMap {String, MatId} used_mats;
	used_mats.tinit(16);

	mesh::PolyMesh result;
	result.init(allocator);
	defer catch result.free();

	List {ObjCornerRef} corner_buf;
	corner_buf.tinit(16);
	List {uint} loop_verts;
	loop_verts.tinit(16);
	List {Vec2f} loop_uvs;
	loop_uvs.tinit(16);

	String cur_object = "";
	String cur_group = "";
	String cached_tag_name = "";
	RegionId cur_rid = 0;
	MatId cur_mat = 0;
	FaceSmoothMode cur_smooth = INHERIT;
	bool all_have_uvs = true;

	String text = (String)raw_bytes;
	sz pos = 0;
	DString scratch;
	scratch.tinit(256);
	String line;

	while (read_logical_line(text, &pos, &scratch, &line))
	{
		String clean = strip_obj_comment(line);
		if (clean.len == 0) continue;

		String rest = clean;
		String cmd = next_obj_token(&rest);
		rest = rest.trim();

		switch (cmd)
		{
			case "v":
				double x = parse_obj_double(next_obj_token(&rest))! * eff_scale;
				double y = parse_obj_double(next_obj_token(&rest))! * eff_scale;
				double z = parse_obj_double(next_obj_token(&rest))! * eff_scale;
				Vec3d p = { x, y, z };
				if (!kmath::is_finite_vec3d(p)) return IMPORT_OPEN_FAILED~;
				raw_verts.push(p);
				vert_remap.push(uint::max);

			case "vt":
				double u = parse_obj_double(next_obj_token(&rest))!;
				String v_tok = next_obj_token(&rest);
				double v = v_tok.len > 0 ? parse_obj_double(v_tok)! : 0.0;
				Vec2f uv = { (float)u, 1.0f - (float)v };
				if (!math::is_finite(uv.x) || !math::is_finite(uv.y)) return IMPORT_OPEN_FAILED~;
				raw_uvs.push(uv);

			case "vn":
				continue;

			case "s":
				String s_tok = next_obj_token(&rest);
				if (s_tok == "0" || s_tok == "off" || s_tok == "OFF")
				{
					cur_smooth = FLAT;
				}
				else if (s_tok.len > 0)
				{
					cur_smooth = INHERIT;
				}

			case "o":
				cur_object = rest.len > 0 ? rest.tcopy() : "";
				cur_group = "";
				if (opts.groups_as_tags)
				{
					update_active_obj_region(&result, cur_group, cur_object, &cached_tag_name, &cur_rid);
				}

			case "g":
				String g_tok = next_obj_token(&rest);
				cur_group = is_clear_group_token(g_tok) ? "" : g_tok.tcopy();
				if (opts.groups_as_tags)
				{
					update_active_obj_region(&result, cur_group, cur_object, &cached_tag_name, &cur_rid);
				}

			case "mtllib":
				if (opts.import_materials && scene != null && rest.len > 0)
				{
					String mtl_path = resolve_sibling_path(path, rest);
					if (mtl_path.len > 0) parse_mtl_file(mtl_path, &mtl_defs, mem);
				}

			case "usemtl":
				if (opts.import_materials && scene != null && rest.len > 0)
				{
					if (try cached_id = used_mats[rest])
					{
						cur_mat = cached_id;
					}
					else if (try mtl_def = mtl_defs[rest])
					{
						cur_mat = scene.upsert_material(mtl_def);
						used_mats[rest.tcopy()] = cur_mat;
					}
					else if (try existing_id = scene.find_material(rest))
					{
						cur_mat = existing_id;
						used_mats[rest.tcopy()] = cur_mat;
					}
					else
					{
						MaterialDef def = mesh::default_material();
						def.name = rest;
						cur_mat = scene.upsert_material(def);
						used_mats[rest.tcopy()] = cur_mat;
					}
				}

			case "f":
				if (result.faces.len() >= IMPORT_MAX_FACES) return IMPORT_BUDGET_EXCEEDED~;
				corner_buf.clear();
				sz v_cnt = raw_verts.len();
				sz uv_cnt = raw_uvs.len();
				bool face_has_uvs = true;
				while (true)
				{
					String c_tok = next_obj_token(&rest);
					if (c_tok.len == 0) break;
					ObjCornerRef cref = parse_obj_corner(c_tok, v_cnt, uv_cnt)!;
					if (!cref.has_uv) face_has_uvs = false;
					corner_buf.push(cref);
				}
				if (corner_buf.len() < 3) continue;

				loop_verts.clear();
				loop_uvs.clear();
				foreach (c : corner_buf)
				{
					uint dst_vi = vert_remap[c.vert_idx];
					if (dst_vi == uint::max)
					{
						dst_vi = result.add_vert(raw_verts[c.vert_idx]);
						vert_remap[c.vert_idx] = dst_vi;
					}
					if (loop_verts.len() > 0 && loop_verts[^1] == dst_vi) continue;
					loop_verts.push(dst_vi);
					if (all_have_uvs && face_has_uvs) loop_uvs.push(raw_uvs[c.uv_idx]);
				}
				while (loop_verts.len() > 1 && loop_verts[^1] == loop_verts[0])
				{
					(void)loop_verts.pop();
					if (loop_uvs.len() > 0) (void)loop_uvs.pop();
				}
				if (loop_verts.len() < 3) continue;

				if (!face_has_uvs && all_have_uvs)
				{
					all_have_uvs = false;
					result.uvs.clear();
				}
				if (all_have_uvs)
				{
					result.uvs.push_all(loop_uvs.array_view());
				}
				result.add_face(loop_verts.array_view(), cur_mat, cur_smooth, 0.0f, 0.0f, cur_rid);

			default:
				continue;
		}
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
 Import a mesh asset from `.obj`, `.glb`, or `.gltf` (dispatched by case-insensitive file
 extension) into native right-handed Y-up `PolyMesh` meters.

 @param path : "Source `.obj`, `.glb`, or `.gltf` file path"
 @param [inout] scene : "Optional scene to upsert imported materials into"
 @param opts : "Unified scale, welding, centering, grounding, tag, node, and material options"
 @param [&inout] allocator : "Owner allocator for the returned `PolyMesh`"
 @require path.len > 0 : "Import path cannot be empty"

 @return "Owned `PolyMesh` in native right-handed Y-up meters"
 @return? IMPORT_OPEN_FAILED, IMPORT_EMPTY_MESH, IMPORT_BUDGET_EXCEEDED
*>
fn mesh::PolyMesh? import_mesh(
	String path,
	mesh::Scene* scene = null,
	MeshImportOptions opts = default_mesh_import_options(),
	Allocator allocator = mem) => @pool()
{
	String lower = path.to_lower_tcopy();
	if (lower.ends_with(".obj"))
	{
		return import_obj(path, scene, {
			.scale = opts.scale,
			.weld = opts.weld,
			.weld_eps = opts.weld_eps,
			.center = opts.center,
			.ground = opts.ground,
			.groups_as_tags = opts.groups_as_tags,
			.import_materials = opts.import_materials,
		}, allocator);
	}
	if (lower.ends_with(".glb") || lower.ends_with(".gltf"))
	{
		return import_glb(path, scene, {
			.scale = opts.scale,
			.weld = opts.weld,
			.weld_eps = opts.weld_eps,
			.center = opts.center,
			.ground = opts.ground,
			.groups_as_tags = opts.groups_as_tags,
			.import_materials = opts.import_materials,
			.node_name = opts.node_name,
		}, allocator);
	}
	return IMPORT_OPEN_FAILED~;
}
