<*
 Semantic Y-up face and edge selectors for `PolyMesh`.

 Supports directional queries in right-handed Y-up space (`+Y` top, `-Y` bottom,
 `+Z` front, `-Z` back, `+X` right, `-X` left), normal/AABB/material filters,
 deterministic undirected edge extraction with dihedral angles, and sharp/rim/boundary edge queries.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when a face or edge selector string cannot be parsed. *>
excuse INVALID_SELECTOR;

<* Minimum dot product with a cardinal axis for directional face selectors (`~45.6` deg). *>
const double NORMAL_CARDINAL_THRESH = 0.7;

<* Minimum `|dy| / len` for `VERTICAL` edge selection (`> ~44.4` deg from horizontal). *>
const double EDGE_VERTICAL_THRESH = 0.7;

<* Maximum `|dy| / len` for `HORIZONTAL` edge selection (`< ~17.5` deg from horizontal). *>
const double EDGE_HORIZONTAL_THRESH = 0.3;

<* Default angular tolerance in degrees for `BY_NORMAL` when `angle_deg <= 0`. *>
const double DEFAULT_NORMAL_ANGLE_DEG = 30.0;

<* Default dihedral threshold in degrees for `SHARP` and `OUTER_RIM` when `sharp_deg <= 0`. *>
const double DEFAULT_SHARP_DEG = 30.0;

<* Centroid inclusion tolerance in meters for `BY_BOX`. *>
const double BOX_SELECT_EPS = 1e-9;

<* Floating-point tolerance for cosine threshold comparisons in `BY_NORMAL`. *>
const double ANGLE_COS_EPS = 1e-12;

<* Floating-point tolerance in degrees for dihedral threshold comparisons. *>
const double DIHEDRAL_EPS = 1e-9;

<* Unique undirected mesh edge with incident faces, dihedral angle, and topology flags. *>
struct UndirectedEdge
{
	uint a;               // canonical min vertex index (`a < b`)
	uint b;               // canonical max vertex index
	sz face_a;            // first incident face index
	sz face_b;            // second incident face index, or `-1` if boundary
	double dihedral_deg;  // exterior angle between face normals in `[0, 180]` degrees (`0` for boundary/coplanar)
	bool is_boundary;     // true when shared by only 1 face
	bool is_non_manifold; // true when shared by 3+ faces
}

<* Maximum byte length of an inline `BY_TAG` selector pattern (`"tag"` or `"a|b|c*"`). *>
const sz MAX_TAG_PATTERN_LEN = 127;

<* Face selection rule in native right-handed Y-up coordinates. *>
enum FaceSelectorKind : char
{
	ALL,
	TOP,
	BOTTOM,
	FRONT,
	BACK,
	LEFT,
	RIGHT,
	SIDES,
	BY_NORMAL,
	BY_BOX,
	BY_MAT,
	BY_TAG,
}

<* Parameterized face selector (plain value struct; safe to copy without heap cleanup). *>
struct FaceSelector
{
	FaceSelectorKind kind;             // selection rule
	Vec3d normal;                      // target direction for `BY_NORMAL` (normalized internally)
	double angle_deg;                  // max angle tolerance in degrees for `BY_NORMAL` (default `30.0` when `<= 0`)
	Aabb3d box;                        // world AABB for `BY_BOX` (matches face centroids inside box)
	MatId material;                    // target material slot for `BY_MAT`
	char[MAX_TAG_PATTERN_LEN] tag_buf; // inline UTF-8 tag pattern for `BY_TAG` (`|`-delimited, trailing `*` prefix match)
	char tag_len;                      // active byte count in `tag_buf`
}

<*
 Construct a `BY_TAG` `FaceSelector` from `pattern` (`"torso"`, `"chest|abdomen"`, or `"eye*"`).

 @param pattern : "Region tag name, `|`-separated list, or `*`-suffixed prefix"

 @return "Value-copyable `FaceSelector`"
 @return? INVALID_SELECTOR
*>
fn FaceSelector? make_tag_selector(String pattern)
{
	String trimmed = pattern.trim();
	if (trimmed.len == 0 || trimmed.len > MAX_TAG_PATTERN_LEN) return INVALID_SELECTOR~;
	FaceSelector sel = { .kind = BY_TAG, .tag_len = (char)trimmed.len };
	for (sz i = 0; i < trimmed.len; i++) sel.tag_buf[i] = trimmed[i];
	return sel;
}

<*
 Return the borrowed inline tag pattern string stored in `self`.

 @param [&in] self : "Selector to inspect"

 @return "Borrowed pattern slice into `self.tag_buf`"
*>
fn String FaceSelector.tag_pattern(&self) @inline
{
	sz n = (sz)self.tag_len;
	if (n <= 0) return "";
	if (n > MAX_TAG_PATTERN_LEN) n = MAX_TAG_PATTERN_LEN;
	return (String)self.tag_buf[0:n];
}

<* Edge selection rule in native right-handed Y-up coordinates. *>
enum EdgeSelectorKind : char
{
	ALL,
	VERTICAL,
	HORIZONTAL,
	TOP_RIM,
	BOTTOM_RIM,
	OUTER_RIM,
	SHARP,
	BOUNDARY,
}

<* Parameterized edge selector. *>
struct EdgeSelector
{
	EdgeSelectorKind kind; // selection rule
	double sharp_deg;      // dihedral threshold in degrees for `SHARP`/`OUTER_RIM` (default `30.0` when `<= 0`)
}

fn ulong sel_edge_key(uint a, uint b) @local @inline
{
	return ((ulong)a << 32) | (ulong)b;
}

fn double compute_dihedral_deg(Vec3d na, Vec3d nb) @local @inline
{
	if (na.dot(na) <= 0.5 || nb.dot(nb) <= 0.5) return 0.0;
	double cos_angle = math::clamp(na.dot(nb), -1.0, 1.0);
	return kmath::rad_to_deg(math::acos(cos_angle));
}

fn bool box_contains_point(Aabb3d box, Vec3d p) @local @inline
{
	return p.x >= box.min.x - BOX_SELECT_EPS && p.x <= box.max.x + BOX_SELECT_EPS
		&& p.y >= box.min.y - BOX_SELECT_EPS && p.y <= box.max.y + BOX_SELECT_EPS
		&& p.z >= box.min.z - BOX_SELECT_EPS && p.z <= box.max.z + BOX_SELECT_EPS;
}

fn bool face_matches_cardinal(Vec3d n, FaceSelectorKind kind) @local @inline
{
	if (n.dot(n) <= 0.5) return false;
	switch (kind)
	{
		case TOP:    return n.y > NORMAL_CARDINAL_THRESH;
		case BOTTOM: return n.y < -NORMAL_CARDINAL_THRESH;
		case FRONT:  return n.z > NORMAL_CARDINAL_THRESH;
		case BACK:   return n.z < -NORMAL_CARDINAL_THRESH;
		case RIGHT:  return n.x > NORMAL_CARDINAL_THRESH;
		case LEFT:   return n.x < -NORMAL_CARDINAL_THRESH;
		case SIDES:  return math::abs(n.y) <= NORMAL_CARDINAL_THRESH;
		case ALL:
		case BY_NORMAL:
		case BY_BOX:
		case BY_MAT:
		case BY_TAG:
			return false;
	}
}

// Find the directed edge vector for `(a, b)` as traversed along `face_idx`'s CCW loop.
fn Vec3d directed_edge_in_face(PolyMesh* m, sz face_idx, uint a, uint b) @local
{
	uint[] loop = m.face_indices(face_idx);
	for (sz i = 0; i < loop.len; i++)
	{
		uint u = loop[i];
		uint v = loop[(i + 1) % loop.len];
		if (u == a && v == b) return m.verts[b] - m.verts[a];
		if (u == b && v == a) return m.verts[a] - m.verts[b];
	}
	return { 0, 0, 0 };
}

// Convex edges bend away from `na` across `face_a`'s CCW half-edge, so `(na x nb) . dir > 0`.
// Using the half-edge direction avoids centroid bias on concave n-gon faces.
fn bool is_convex_edge(PolyMesh* m, UndirectedEdge e, Vec3d na, Vec3d nb) @local
{
	Vec3d dir = directed_edge_in_face(m, e.face_a, e.a, e.b);
	double triple = na.cross(nb).dot(dir);
	if (math::abs(triple) > 1e-12) return triple > 0.0;
	Vec3d ca = face_centroid(m, e.face_a);
	Vec3d cb = face_centroid(m, e.face_b);
	return (cb - ca).dot(na) < 0.0;
}

// Populate `out` with unique undirected edges in deterministic first-encounter order.
// Must be called inside an active `@pool()`.
fn void extract_edges_into(PolyMesh* m, Vec3d[] fnormals, List {UndirectedEdge}* out) @local
{
	HashMap {ulong, sz} edge_index;
	edge_index.tinit(m.face_verts.len() + 16);

	sz face_count = m.faces.len();
	for (sz fi = 0; fi < face_count; fi++)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len < 2) continue;

		for (sz k = 0; k < loop.len; k++)
		{
			uint v0 = loop[k];
			uint v1 = loop[(k + 1) % loop.len];
			if (v0 == v1) continue;

			uint a = v0 < v1 ? v0 : v1;
			uint b = v0 < v1 ? v1 : v0;
			ulong key = sel_edge_key(a, b);

			if (try idx = edge_index[key])
			{
				UndirectedEdge* e = out.get_ref(idx);
				if (e.is_boundary)
				{
					e.face_b = fi;
					e.is_boundary = false;
					e.dihedral_deg = compute_dihedral_deg(fnormals[e.face_a], fnormals[fi]);
				}
				else
				{
					e.is_non_manifold = true;
				}
			}
			else
			{
				sz idx = out.len();
				edge_index[key] = idx;
				out.push({
					.a = a,
					.b = b,
					.face_a = fi,
					.face_b = -1,
					.dihedral_deg = 0.0,
					.is_boundary = true,
					.is_non_manifold = false,
				});
			}
		}
	}
}

fn bool edge_matches_selector(PolyMesh* m, UndirectedEdge e, Vec3d[] fnormals, EdgeSelector sel) @local
{
	switch (sel.kind)
	{
		case ALL:
			return true;
		case VERTICAL:
			Vec3d d = m.verts[e.b] - m.verts[e.a];
			double len = math::sqrt(d.dot(d));
			return len > 1e-15 && (math::abs(d.y) / len) > EDGE_VERTICAL_THRESH;
		case HORIZONTAL:
			Vec3d d = m.verts[e.b] - m.verts[e.a];
			double len = math::sqrt(d.dot(d));
			return len > 1e-15 && (math::abs(d.y) / len) < EDGE_HORIZONTAL_THRESH;
		case TOP_RIM:
			bool a_top = fnormals[e.face_a].y > NORMAL_CARDINAL_THRESH;
			if (e.is_boundary) return a_top;
			bool b_top = fnormals[e.face_b].y > NORMAL_CARDINAL_THRESH;
			return a_top != b_top;
		case BOTTOM_RIM:
			bool a_bot = fnormals[e.face_a].y < -NORMAL_CARDINAL_THRESH;
			if (e.is_boundary) return a_bot;
			bool b_bot = fnormals[e.face_b].y < -NORMAL_CARDINAL_THRESH;
			return a_bot != b_bot;
		case OUTER_RIM:
			if (e.is_boundary) return true;
			double thresh = sel.sharp_deg > 0.0 ? sel.sharp_deg : DEFAULT_SHARP_DEG;
			if (!math::is_finite(thresh)) return false;
			if (e.dihedral_deg < thresh - DIHEDRAL_EPS) return false;
			return is_convex_edge(m, e, fnormals[e.face_a], fnormals[e.face_b]);
		case SHARP:
			if (e.is_boundary) return false;
			double thresh = sel.sharp_deg > 0.0 ? sel.sharp_deg : DEFAULT_SHARP_DEG;
			if (!math::is_finite(thresh)) return false;
			return e.dihedral_deg >= thresh - DIHEDRAL_EPS;
		case BOUNDARY:
			return e.is_boundary;
	}
}

<*
 Parse a case-insensitive semantic face selector name (`all`, `top`, `bottom`,
 `front`, `back`, `left`, `right`, or `sides`).

 @param [in] name : "Selector name"

 @return "Parsed face selector"
 @return? INVALID_SELECTOR
*>
fn FaceSelector? parse_face_selector(String name) => @pool()
{
	String lower = name.to_lower_tcopy();
	switch (lower)
	{
		case "all":    return { .kind = ALL };
		case "top":    return { .kind = TOP };
		case "bottom": return { .kind = BOTTOM };
		case "front":  return { .kind = FRONT };
		case "back":   return { .kind = BACK };
		case "left":   return { .kind = LEFT };
		case "right":  return { .kind = RIGHT };
		case "sides":  return { .kind = SIDES };
		default:
			if (lower.starts_with("tag:") && name.len > 4)
			{
				return make_tag_selector(name[4..])!;
			}
			if (lower.starts_with("region:") && name.len > 7)
			{
				return make_tag_selector(name[7..])!;
			}
			return INVALID_SELECTOR~;
	}
}

fn bool region_matches_pattern(String region_name, String pattern) @local
{
	if (region_name.len == 0 || pattern.len == 0) return false;
	sz start = 0;
	while (start <= pattern.len)
	{
		sz end = start;
		while (end < pattern.len && pattern[end] != '|' && pattern[end] != ',') end++;
		String tok = pattern[start:end - start].trim();
		if (tok.len > 0)
		{
			if (tok == "*") return true;
			if (tok[^1] == '*')
			{
				String prefix = tok[0:tok.len - 1];
				if (region_name.starts_with(prefix)) return true;
			}
			else if (region_name == tok)
			{
				return true;
			}
		}
		if (end >= pattern.len) break;
		start = end + 1;
	}
	return false;
}

<*
 Parse a case-insensitive semantic edge selector name (`all`, `vertical`, `horizontal`,
 `top_rim`, `bottom_rim`, `outer_rim`, `sharp`, `sharp:<deg>`, or `boundary`).

 @param [in] name : "Selector name"

 @return "Parsed edge selector"
 @return? INVALID_SELECTOR
*>
fn EdgeSelector? parse_edge_selector(String name) => @pool()
{
	String lower = name.to_lower_tcopy();
	if (lower.starts_with("sharp:"))
	{
		String deg_str = lower[6..];
		if (deg_str.len == 0 || deg_str.trim().len != deg_str.len) return INVALID_SELECTOR~;
		double deg = deg_str.to_double() ?? INVALID_SELECTOR~!;
		if (!math::is_finite(deg) || deg <= 0.0 || deg > 180.0) return INVALID_SELECTOR~;
		return { .kind = SHARP, .sharp_deg = deg };
	}

	switch (lower)
	{
		case "all":        return { .kind = ALL };
		case "vertical":   return { .kind = VERTICAL };
		case "horizontal": return { .kind = HORIZONTAL };
		case "top_rim":    return { .kind = TOP_RIM };
		case "bottom_rim": return { .kind = BOTTOM_RIM };
		case "outer_rim":  return { .kind = OUTER_RIM };
		case "sharp":      return { .kind = SHARP, .sharp_deg = DEFAULT_SHARP_DEG };
		case "boundary":   return { .kind = BOUNDARY };
		default:           return INVALID_SELECTOR~;
	}
}

<*
 Compute the arithmetic mean of the vertices belonging to `face_idx`.

 @param [&in] m : "Mesh to query"
 @param face_idx : "Face index"
 @require face_idx >= 0 && face_idx < m.faces.len() : "Face index out of range"

 @return "Face centroid in Y-up meters"
*>
fn Vec3d face_centroid(PolyMesh* m, sz face_idx)
{
	uint[] loop = m.face_indices(face_idx);
	if (loop.len == 0) return { 0, 0, 0 };
	Vec3d sum = { 0, 0, 0 };
	foreach (vi : loop) sum += m.verts[vi];
	return sum / (double)loop.len;
}

<*
 Return the indices of all faces in `m` matching `sel`, in ascending face-index order.

 @param [&in] m : "Mesh to query"
 @param sel : "Face selector criteria"
 @param [&inout] allocator : "Allocator for the returned index list"

 @return "Owned list of matching face indices; caller frees"
*>
fn List {sz} select_faces(PolyMesh* m, FaceSelector sel, Allocator allocator = mem)
{
	List {sz} out;
	out.init(allocator);
	sz face_count = m.faces.len();
	if (face_count == 0) return out;

	switch (sel.kind)
	{
		case ALL:
			out.reserve(face_count);
			for (sz fi = 0; fi < face_count; fi++) out.push(fi);
		case BY_MAT:
			for (sz fi = 0; fi < face_count; fi++)
			{
				if (m.faces[fi].material == sel.material) out.push(fi);
			}
		case BY_TAG:
			String pat = sel.tag_pattern();
			if (pat.len == 0 || m.region_names.len() == 0) return out;
			for (sz fi = 0; fi < face_count; fi++)
			{
				RegionId rid = m.faces[fi].region_id;
				if (rid != 0 && region_matches_pattern(m.region_name(rid), pat)) out.push(fi);
			}
		case BY_BOX:
			bool has_bounds = sel.box.valid
				|| sel.box.min != (Vec3d){ 0, 0, 0 }
				|| sel.box.max != (Vec3d){ 0, 0, 0 };
			if (!has_bounds
				|| !kmath::is_finite_vec3d(sel.box.min)
				|| !kmath::is_finite_vec3d(sel.box.max)
				|| sel.box.min.x > sel.box.max.x
				|| sel.box.min.y > sel.box.max.y
				|| sel.box.min.z > sel.box.max.z)
			{
				return out;
			}
			for (sz fi = 0; fi < face_count; fi++)
			{
				if (box_contains_point(sel.box, face_centroid(m, fi))) out.push(fi);
			}
		case BY_NORMAL:
			Vec3d dir = kmath::vec3d_safe_norm(sel.normal);
			if (dir.dot(dir) <= 0.5) return out;
			double angle = sel.angle_deg > 0.0 ? sel.angle_deg : DEFAULT_NORMAL_ANGLE_DEG;
			if (!math::is_finite(angle)) return out;
			double cos_thresh = math::cos(kmath::deg_to_rad(math::clamp(angle, 0.0, 180.0)));
			for (sz fi = 0; fi < face_count; fi++)
			{
				Vec3d n = m.face_normal(fi);
				if (n.dot(n) > 0.5 && n.dot(dir) >= cos_thresh - ANGLE_COS_EPS) out.push(fi);
			}
		case TOP:
		case BOTTOM:
		case FRONT:
		case BACK:
		case LEFT:
		case RIGHT:
		case SIDES:
			for (sz fi = 0; fi < face_count; fi++)
			{
				if (face_matches_cardinal(m.face_normal(fi), sel.kind)) out.push(fi);
			}
	}

	return out;
}

<*
 Extract every unique undirected edge in `m` in deterministic first-encounter order,
 computing incident face indices, dihedral angles, and boundary/non-manifold flags.

 @param [&in] m : "Mesh to inspect"
 @param [&inout] allocator : "Allocator for the returned edge list"

 @return "Owned list of unique undirected edges; caller frees"
*>
fn List {UndirectedEdge} extract_edges(PolyMesh* m, Allocator allocator = mem) => @pool()
{
	List {UndirectedEdge} out;
	out.init(allocator);
	sz face_count = m.faces.len();
	if (face_count == 0 || m.verts.len() == 0) return out;

	Vec3d[] fnormals = alloc::new_array(tmem, Vec3d, face_count);
	for (sz fi = 0; fi < face_count; fi++) fnormals[fi] = m.face_normal(fi);

	extract_edges_into(m, fnormals, &out);
	return out;
}

<*
 Select undirected edges of `m` matching `sel` in deterministic first-encounter order.

 `OUTER_RIM` matches boundary edges and convex sharp edges (`dihedral_deg >= threshold`,
 default `30` degrees), separating outer silhouettes from concave inner creases.

 @param [&in] m : "Mesh to inspect"
 @param sel : "Edge selector criteria"
 @param [&inout] allocator : "Allocator for the returned edge list"

 @return "Owned list of matching undirected edges; caller frees"
*>
fn List {UndirectedEdge} select_edges(PolyMesh* m, EdgeSelector sel, Allocator allocator = mem) => @pool()
{
	List {UndirectedEdge} out;
	out.init(allocator);
	sz face_count = m.faces.len();
	if (face_count == 0 || m.verts.len() == 0) return out;

	Vec3d[] fnormals = alloc::new_array(tmem, Vec3d, face_count);
	for (sz fi = 0; fi < face_count; fi++) fnormals[fi] = m.face_normal(fi);

	if (sel.kind == ALL)
	{
		extract_edges_into(m, fnormals, &out);
		return out;
	}

	List {UndirectedEdge} all;
	all.tinit(m.face_verts.len() / 2 + 8);
	extract_edges_into(m, fnormals, &all);

	foreach (e : all)
	{
		if (edge_matches_selector(m, e, fnormals, sel)) out.push(e);
	}
	return out;
}

<*
 Assign material slot `mat` to all faces in `m` matched by `sel`.

 @param [&inout] m : "Mesh to update in place"
 @param sel : "Face selector criteria"
 @param mat : "Target material slot id"
*>
fn void op_set_faces_material(PolyMesh* m, FaceSelector sel, MatId mat) => @pool()
{
	List {sz} matched = select_faces(m, sel, tmem);
	foreach (fi : matched)
	{
		m.faces[fi].material = mat;
	}
}

<*
 Mark all faces in `m` matched by `sel` as flat-shaded.

 @param [&inout] m : "Mesh to update in place"
 @param sel : "Face selector criteria"
*>
fn void op_set_faces_flat(PolyMesh* m, FaceSelector sel) => @pool()
{
	List {sz} matched = select_faces(m, sel, tmem);
	m.set_flat_faces(matched.array_view());
}

<*
 Mark all faces in `m` matched by `sel` as smooth-shaded with crease threshold `angle_deg`.

 @param [&inout] m : "Mesh to update in place"
 @param sel : "Face selector criteria"
 @param angle_deg : "Crease threshold angle in degrees (`0..180`)"
 @require math::is_finite(angle_deg) && angle_deg >= 0.0f && angle_deg <= 180.0f : "Smooth angle out of range"
*>
fn void op_set_faces_smooth(PolyMesh* m, FaceSelector sel, float angle_deg = 35.0f) => @pool()
{
	List {sz} matched = select_faces(m, sel, tmem);
	m.set_smooth_faces(matched.array_view(), angle_deg);
}

<*
 Assign UV texel priority `weight` to all faces in `m` matched by `sel`.

 @param [&inout] m : "Mesh to update in place"
 @param sel : "Face selector criteria"
 @param weight : "Finite UV texel priority multiplier in `[MIN_UV_WEIGHT, MAX_UV_WEIGHT]`"
 @require math::is_finite(weight) && weight >= MIN_UV_WEIGHT && weight <= MAX_UV_WEIGHT : "UV weight out of range"
*>
fn void op_set_faces_uv_weight(PolyMesh* m, FaceSelector sel, float weight) => @pool()
{
	if (sel.kind == ALL)
	{
		m.set_uv_weight(weight);
		return;
	}
	List {sz} matched = select_faces(m, sel, tmem);
	if (matched.len() > 0) m.set_uv_weight(weight, matched.array_view());
}

<*
 Assign anatomical/semantic region tag `tag_name` (`""` clears tag) to all faces in `m` matched by `sel`.

 @param [&inout] m : "Mesh to update in place"
 @param sel : "Face selector criteria"
 @param tag_name : "Region tag name (`""` clears tags)"
*>
fn void op_set_faces_tag(PolyMesh* m, FaceSelector sel, String tag_name) => @pool()
{
	if (sel.kind == ALL)
	{
		m.set_region_tag(tag_name);
		return;
	}
	List {sz} matched = select_faces(m, sel, tmem);
	if (matched.len() > 0) m.set_region_tag(tag_name, matched.array_view());
}

<*
 Compute the axis-aligned bounding box covering all vertices of faces in `m` matched by `sel`.

 @param [&in] m : "Mesh to query"
 @param sel : "Face selector criteria"

 @return "Bounding box of matched faces (invalid when zero faces match)"
*>
fn Aabb3d region_aabb(PolyMesh* m, FaceSelector sel) => @pool()
{
	Aabb3d box;
	List {sz} matched = select_faces(m, sel, tmem);
	foreach (fi : matched)
	{
		uint[] loop = m.face_indices(fi);
		foreach (vi : loop) box.expand(m.verts[vi]);
	}
	return box;
}

<*
 Compute the area-weighted surface centroid across all faces in `m` matched by `sel`.

 Falls back to the arithmetic mean of matched face centroids when total area is `<= 1e-15`.

 @param [&in] m : "Mesh to query"
 @param sel : "Face selector criteria"

 @return "Area-weighted surface centroid in Y-up meters"
 @return? INVALID_SELECTOR
*>
fn Vec3d? region_surface_centroid(PolyMesh* m, FaceSelector sel) => @pool()
{
	List {sz} matched = select_faces(m, sel, tmem);
	if (matched.len() == 0) return INVALID_SELECTOR~;

	Vec3d weighted_sum = { 0, 0, 0 };
	Vec3d mean_sum = { 0, 0, 0 };
	double total_area = 0.0;

	foreach (fi : matched)
	{
		uint[] loop = m.face_indices(fi);
		Vec3d fc = face_centroid(m, fi);
		mean_sum += fc;
		if (loop.len < 3) continue;

		Vec3d fn_d = m.face_normal(fi);
		if (fn_d.dot(fn_d) <= 0.5) continue;

		Vec3d origin = m.verts[loop[0]];
		for (sz k = 1; k + 1 < loop.len; k++)
		{
			Vec3d p1 = m.verts[loop[k]];
			Vec3d p2 = m.verts[loop[k + 1]];
			Vec3d cross_v = (p1 - origin).cross(p2 - origin);
			double tri_area = 0.5 * cross_v.dot(fn_d);
			Vec3d tri_c = (origin + p1 + p2) * (1.0 / 3.0);
			weighted_sum += tri_c * tri_area;
			total_area += tri_area;
		}
	}

	if (total_area > 1e-15) return weighted_sum / total_area;
	return mean_sum / (double)matched.len();
}

<*
 Compute the normalized area-weighted outward surface normal across all faces in `m` matched by `sel`.

 @param [&in] m : "Mesh to query"
 @param sel : "Face selector criteria"

 @return "Unit area-weighted normal vector"
 @return? INVALID_SELECTOR
*>
fn Vec3d? region_surface_normal(PolyMesh* m, FaceSelector sel) => @pool()
{
	List {sz} matched = select_faces(m, sel, tmem);
	if (matched.len() == 0) return INVALID_SELECTOR~;

	Vec3d sum = { 0, 0, 0 };
	foreach (fi : matched)
	{
		Vec3d n = m.face_normal(fi);
		double area = m.face_area(fi);
		sum += n * area;
	}

	Vec3d unit = kmath::vec3d_safe_norm(sum);
	if (unit.dot(unit) <= 0.5) return INVALID_SELECTOR~;
	return unit;
}
