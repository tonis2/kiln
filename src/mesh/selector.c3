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

<* Returned when a face or edge selector string cannot be parsed or is malformed. *>
excuse INVALID_SELECTOR;

<* Returned when a compound face selector exceeds inline RPN atom, op, or tag pool capacity. *>
excuse SELECTOR_TOO_COMPLEX;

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

<* Maximum primitive leaf atoms stored inline in a `COMPOUND` `FaceSelector`. *>
const sz MAX_FACE_SEL_ATOMS = 16;

<* Maximum RPN instructions stored inline in a `COMPOUND` `FaceSelector`. *>
const sz MAX_FACE_SEL_OPS = 32;

<* Maximum shared UTF-8 tag pool bytes stored inline in a `COMPOUND` `FaceSelector`. *>
const sz MAX_FACE_SEL_TAG_POOL = 256;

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
	COMPOUND,
}

<* RPN boolean opcode inside a `COMPOUND` `FaceSelector`. *>
enum FaceSelectorOpKind : char
{
	PUSH_ATOM,
	OP_NOT,
	OP_AND,
	OP_OR,
	OP_SUB,
}

<* One postfix instruction in a `COMPOUND` `FaceSelector` RPN program. *>
struct FaceSelectorOp
{
	FaceSelectorOpKind kind; // instruction kind
	char atom_idx;           // index into `FaceSelector.atoms` when `kind == PUSH_ATOM`
}

<* One primitive leaf selector embedded in a `COMPOUND` `FaceSelector`. *>
struct FaceSelectorAtom
{
	FaceSelectorKind kind; // primitive rule in `ALL..BY_TAG`
	Vec3d normal;          // direction for `BY_NORMAL`
	double angle_deg;      // angular tolerance in degrees for `BY_NORMAL`
	Aabb3d box;            // world AABB for `BY_BOX`
	MatId material;        // target material slot for `BY_MAT`
	ushort tag_off;        // byte offset into `FaceSelector.tag_pool` for `BY_TAG`
	char tag_len;          // active byte length in `FaceSelector.tag_pool`
}

<* Parameterized face selector (plain value struct; safe to copy without heap cleanup). *>
struct FaceSelector
{
	FaceSelectorKind kind;                      // selection rule (`COMPOUND` evaluates inline RPN `ops`)
	Vec3d normal;                               // target direction for `BY_NORMAL` (normalized internally)
	double angle_deg;                           // max angle tolerance in degrees for `BY_NORMAL` (default `30.0` when `<= 0`)
	Aabb3d box;                                 // world AABB for `BY_BOX` (matches face centroids inside box)
	MatId material;                             // target material slot for `BY_MAT`
	char[MAX_TAG_PATTERN_LEN] tag_buf;          // inline UTF-8 tag pattern for `BY_TAG` (`|`-delimited, trailing `*` prefix match)
	char tag_len;                               // active byte count in `tag_buf`
	FaceSelectorAtom[MAX_FACE_SEL_ATOMS] atoms; // leaf primitive selectors for `COMPOUND`
	char atom_count;                            // active entries in `atoms`
	FaceSelectorOp[MAX_FACE_SEL_OPS] ops;       // postfix (RPN) boolean program for `COMPOUND`
	char op_count;                              // active instructions in `ops`
	char[MAX_FACE_SEL_TAG_POOL] tag_pool;       // shared UTF-8 tag bytes sliced by `atoms[i]`
	ushort tag_pool_len;                        // active byte count in `tag_pool`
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

fn String atom_tag_pattern(FaceSelector* sel, FaceSelectorAtom atom) @local @inline
{
	sz off = (sz)atom.tag_off;
	sz len = (sz)atom.tag_len;
	sz pool_len = (sz)sel.tag_pool_len;
	if (pool_len > MAX_FACE_SEL_TAG_POOL) pool_len = MAX_FACE_SEL_TAG_POOL;
	if (len == 0 || off + len > pool_len) return "";
	return (String)sel.tag_pool[off:len];
}

fn bool compound_is_valid(FaceSelector* sel) @local @inline
{
	return sel.kind == COMPOUND
		&& sel.atom_count > 0
		&& (sz)sel.atom_count <= MAX_FACE_SEL_ATOMS
		&& sel.op_count > 0
		&& (sz)sel.op_count <= MAX_FACE_SEL_OPS
		&& (sz)sel.tag_pool_len <= MAX_FACE_SEL_TAG_POOL;
}

fn void? append_selector_into(FaceSelector* dst, FaceSelector src) @local
{
	if (src.kind != COMPOUND)
	{
		if ((sz)dst.atom_count >= MAX_FACE_SEL_ATOMS || (sz)dst.op_count >= MAX_FACE_SEL_OPS)
		{
			return SELECTOR_TOO_COMPLEX~;
		}
		FaceSelectorAtom atom = {
			.kind = src.kind,
			.normal = src.normal,
			.angle_deg = src.angle_deg,
			.box = src.box,
			.material = src.material,
		};
		if (src.kind == BY_TAG)
		{
			if ((sz)src.tag_len > MAX_TAG_PATTERN_LEN) return INVALID_SELECTOR~;
			String pat = src.tag_pattern();
			if ((sz)dst.tag_pool_len + pat.len > MAX_FACE_SEL_TAG_POOL)
			{
				return SELECTOR_TOO_COMPLEX~;
			}
			atom.tag_off = dst.tag_pool_len;
			atom.tag_len = (char)pat.len;
			for (sz i = 0; i < pat.len; i++)
			{
				dst.tag_pool[(sz)dst.tag_pool_len + i] = pat[i];
			}
			dst.tag_pool_len += (ushort)pat.len;
		}
		char idx = dst.atom_count;
		dst.atoms[idx] = atom;
		dst.atom_count++;
		dst.ops[dst.op_count] = { .kind = PUSH_ATOM, .atom_idx = idx };
		dst.op_count++;
		return;
	}

	if (!compound_is_valid(&src)) return INVALID_SELECTOR~;
	if ((sz)dst.atom_count + (sz)src.atom_count > MAX_FACE_SEL_ATOMS
		|| (sz)dst.op_count + (sz)src.op_count > MAX_FACE_SEL_OPS
		|| (sz)dst.tag_pool_len + (sz)src.tag_pool_len > MAX_FACE_SEL_TAG_POOL)
	{
		return SELECTOR_TOO_COMPLEX~;
	}

	char atom_base = dst.atom_count;
	ushort pool_base = dst.tag_pool_len;
	for (sz i = 0; i < (sz)src.tag_pool_len; i++)
	{
		dst.tag_pool[(sz)pool_base + i] = src.tag_pool[i];
	}
	dst.tag_pool_len += src.tag_pool_len;

	for (sz i = 0; i < (sz)src.atom_count; i++)
	{
		FaceSelectorAtom atom = src.atoms[i];
		if (atom.kind == COMPOUND) return INVALID_SELECTOR~;
		if (atom.kind == BY_TAG)
		{
			if ((sz)atom.tag_off + (sz)atom.tag_len > (sz)src.tag_pool_len) return INVALID_SELECTOR~;
			atom.tag_off = (ushort)(pool_base + atom.tag_off);
		}
		dst.atoms[(sz)atom_base + i] = atom;
	}
	dst.atom_count += src.atom_count;

	for (sz i = 0; i < (sz)src.op_count; i++)
	{
		FaceSelectorOp op = src.ops[i];
		if (op.kind == PUSH_ATOM)
		{
			if (op.atom_idx >= src.atom_count) return INVALID_SELECTOR~;
			op.atom_idx = (char)(atom_base + op.atom_idx);
		}
		dst.ops[(sz)dst.op_count + i] = op;
	}
	dst.op_count += src.op_count;
}

fn FaceSelector? face_sel_binary(FaceSelector a, FaceSelector b, FaceSelectorOpKind op) @local
{
	FaceSelector out = { .kind = COMPOUND };
	append_selector_into(&out, a)!;
	append_selector_into(&out, b)!;
	if ((sz)out.op_count >= MAX_FACE_SEL_OPS) return SELECTOR_TOO_COMPLEX~;
	out.ops[out.op_count] = { .kind = op };
	out.op_count++;
	return out;
}

<*
 Construct the complement (`!a`) matching every face in `0 .. face_count - 1` not matched by `a`.

 @param a : "Input face selector"

 @return "Value-copyable `COMPOUND` face selector"
 @return? INVALID_SELECTOR, SELECTOR_TOO_COMPLEX
*>
fn FaceSelector? face_sel_not(FaceSelector a)
{
	FaceSelector out = { .kind = COMPOUND };
	append_selector_into(&out, a)!;
	if ((sz)out.op_count >= MAX_FACE_SEL_OPS) return SELECTOR_TOO_COMPLEX~;
	out.ops[out.op_count] = { .kind = OP_NOT };
	out.op_count++;
	return out;
}

<*
 Construct the set intersection (`a & b`) matching faces selected by both `a` and `b`.

 @param a : "Left face selector"
 @param b : "Right face selector"

 @return "Value-copyable `COMPOUND` face selector"
 @return? INVALID_SELECTOR, SELECTOR_TOO_COMPLEX
*>
fn FaceSelector? face_sel_and(FaceSelector a, FaceSelector b)
{
	return face_sel_binary(a, b, OP_AND);
}

<*
 Construct the set union (`a + b`) matching faces selected by either `a` or `b`.

 @param a : "Left face selector"
 @param b : "Right face selector"

 @return "Value-copyable `COMPOUND` face selector"
 @return? INVALID_SELECTOR, SELECTOR_TOO_COMPLEX
*>
fn FaceSelector? face_sel_or(FaceSelector a, FaceSelector b)
{
	return face_sel_binary(a, b, OP_OR);
}

<*
 Construct the set difference (`a - b`) matching faces selected by `a` and not by `b`.

 @param a : "Left face selector"
 @param b : "Subtracted face selector"

 @return "Value-copyable `COMPOUND` face selector"
 @return? INVALID_SELECTOR, SELECTOR_TOO_COMPLEX
*>
fn FaceSelector? face_sel_sub(FaceSelector a, FaceSelector b)
{
	return face_sel_binary(a, b, OP_SUB);
}

fn FaceSelectorAtom selector_as_atom(FaceSelector* sel) @local @inline
{
	return {
		.kind = sel.kind,
		.normal = sel.normal,
		.angle_deg = sel.angle_deg,
		.box = sel.box,
		.material = sel.material,
	};
}

fn bool face_atoms_equal(FaceSelectorAtom a, String tag_a, FaceSelectorAtom b, String tag_b) @local
{
	if (a.kind != b.kind) return false;
	switch (a.kind)
	{
		case BY_NORMAL: return a.normal == b.normal && a.angle_deg == b.angle_deg;
		case BY_BOX:    return a.box.valid == b.box.valid && a.box.min == b.box.min && a.box.max == b.box.max;
		case BY_MAT:    return a.material == b.material;
		case BY_TAG:    return tag_a == tag_b;
		case COMPOUND:  return false;
		case ALL:
		case TOP:
		case BOTTOM:
		case FRONT:
		case BACK:
		case LEFT:
		case RIGHT:
		case SIDES:
			return true;
	}
}

<*
 Check structural equality between two `FaceSelector` values (including `COMPOUND` RPN programs).

 @param a : "First face selector"
 @param b : "Second face selector"

 @return "True when `a` and `b` represent the same rule or RPN op/atom sequence"
*>
fn bool face_selectors_equal(FaceSelector a, FaceSelector b)
{
	if (a.kind != b.kind) return false;
	if (a.kind != COMPOUND)
	{
		return face_atoms_equal(selector_as_atom(&a), a.tag_pattern(), selector_as_atom(&b), b.tag_pattern());
	}
	if (!compound_is_valid(&a) || !compound_is_valid(&b))
	{
		return a.atom_count == b.atom_count && a.op_count == b.op_count && a.tag_pool_len == b.tag_pool_len;
	}
	if (a.op_count != b.op_count || a.atom_count != b.atom_count) return false;
	for (sz i = 0; i < (sz)a.op_count; i++)
	{
		if (a.ops[i].kind != b.ops[i].kind) return false;
		if (a.ops[i].kind == PUSH_ATOM && a.ops[i].atom_idx != b.ops[i].atom_idx) return false;
	}
	for (sz i = 0; i < (sz)a.atom_count; i++)
	{
		FaceSelectorAtom aa = a.atoms[i];
		FaceSelectorAtom ba = b.atoms[i];
		if (!face_atoms_equal(aa, atom_tag_pattern(&a, aa), ba, atom_tag_pattern(&b, ba))) return false;
	}
	return true;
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

<* Compute the exterior dihedral angle in degrees (`[0, 180]`) between two unit face normals (`0` if degenerate). *>
fn double compute_dihedral_deg(Vec3d na, Vec3d nb) @private @inline
{
	if (na.dot(na) <= 0.5 || nb.dot(nb) <= 0.5) return 0.0;
	double cos_angle = math::clamp(na.dot(nb), -1.0, 1.0);
	return kmath::rad_to_deg(math::acos(cos_angle));
}

fn bool box_contains_point(Aabb3d box, Vec3d p) @local @inline
{
	// Callers may populate `min`/`max` without setting `valid`; `is_valid_select_box` already checked bounds.
	box.valid = true;
	return box.contains_point(p, BOX_SELECT_EPS);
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
		case COMPOUND:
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
		if (u == a && v == b) return m.verts[(sz)b] - m.verts[(sz)a];
		if (u == b && v == a) return m.verts[(sz)a] - m.verts[(sz)b];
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
			ulong key = undirected_edge_key(a, b);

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
			Vec3d d = m.verts[(sz)e.b] - m.verts[(sz)e.a];
			double len = math::sqrt(d.dot(d));
			return len > 1e-15 && (math::abs(d.y) / len) > EDGE_VERTICAL_THRESH;
		case HORIZONTAL:
			Vec3d d = m.verts[(sz)e.b] - m.verts[(sz)e.a];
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

fn bool region_atom_matches_pattern(String atom, String pattern) @local
{
	if (atom.len == 0 || pattern.len == 0) return false;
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
				if (atom.starts_with(prefix)) return true;
			}
			else if (atom == tok)
			{
				return true;
			}
		}
		if (end >= pattern.len) break;
		start = end + 1;
	}
	return false;
}

fn bool region_matches_pattern(String region_name, String pattern) @private
{
	if (region_name.len == 0 || pattern.len == 0) return false;
	sz start = 0;
	while (start <= region_name.len)
	{
		sz end = start;
		while (end < region_name.len && region_name[end] != REGION_TAG_SEP) end++;
		if (region_atom_matches_pattern(region_name[start : end - start], pattern)) return true;
		if (end >= region_name.len) break;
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
	foreach (vi : loop) sum += m.verts[(sz)vi];
	return sum / (double)loop.len;
}

fn bool is_valid_select_box(Aabb3d box) @local @inline
{
	bool has_bounds = box.valid
		|| box.min != (Vec3d){ 0, 0, 0 }
		|| box.max != (Vec3d){ 0, 0, 0 };
	return has_bounds
		&& kmath::is_finite_vec3d(box.min)
		&& kmath::is_finite_vec3d(box.max)
		&& box.min.x <= box.max.x
		&& box.min.y <= box.max.y
		&& box.min.z <= box.max.z;
}

fn bool prepare_normal_query(Vec3d normal, double angle_deg, Vec3d* dir_out, double* cos_out) @local @inline
{
	Vec3d dir = kmath::vec3d_safe_norm(normal);
	if (dir.dot(dir) <= 0.5) return false;
	double angle = angle_deg > 0.0 ? angle_deg : DEFAULT_NORMAL_ANGLE_DEG;
	if (!math::is_finite(angle)) return false;
	*dir_out = dir;
	*cos_out = math::cos(kmath::deg_to_rad(math::clamp(angle, 0.0, 180.0)));
	return true;
}

fn void eval_atom_mask(PolyMesh* m, FaceSelectorAtom atom, String tag_pat, bool[] mask) @local
{
	sz face_count = m.faces.len();
	switch (atom.kind)
	{
		case ALL:
			foreach (&b : mask) *b = true;
		case BY_MAT:
			for (sz fi = 0; fi < face_count; fi++)
			{
				if (m.faces[fi].material == atom.material) mask[fi] = true;
			}
		case BY_TAG:
			if (tag_pat.len == 0 || m.region_names.len() == 0) return;
			for (sz fi = 0; fi < face_count; fi++)
			{
				RegionId rid = m.faces[fi].region_id;
				if (rid != 0 && region_matches_pattern(m.region_name(rid), tag_pat)) mask[fi] = true;
			}
		case BY_BOX:
			if (!is_valid_select_box(atom.box)) return;
			for (sz fi = 0; fi < face_count; fi++)
			{
				if (box_contains_point(atom.box, face_centroid(m, fi))) mask[fi] = true;
			}
		case BY_NORMAL:
			Vec3d dir;
			double cos_thresh;
			if (!prepare_normal_query(atom.normal, atom.angle_deg, &dir, &cos_thresh)) return;
			for (sz fi = 0; fi < face_count; fi++)
			{
				Vec3d n = m.face_normal(fi);
				if (n.dot(n) > 0.5 && n.dot(dir) >= cos_thresh - ANGLE_COS_EPS) mask[fi] = true;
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
				if (face_matches_cardinal(m.face_normal(fi), atom.kind)) mask[fi] = true;
			}
		case COMPOUND:
			return;
	}
}

// Must run inside an active `@pool()`.
fn void eval_compound_mask(PolyMesh* m, FaceSelector* sel, bool[] out_mask) @local
{
	if (!compound_is_valid(sel)) return;
	sz face_count = m.faces.len();
	bool[][MAX_FACE_SEL_OPS] stack;
	sz sp = 0;

	for (sz i = 0; i < (sz)sel.op_count; i++)
	{
		FaceSelectorOp op = sel.ops[i];
		switch (op.kind)
		{
			case PUSH_ATOM:
				if (sp >= MAX_FACE_SEL_OPS || op.atom_idx >= sel.atom_count) return;
				bool[] buf = alloc::new_array(tmem, bool, face_count);
				FaceSelectorAtom atom = sel.atoms[op.atom_idx];
				eval_atom_mask(m, atom, atom_tag_pattern(sel, atom), buf);
				stack[sp++] = buf;
			case OP_NOT:
				if (sp < 1) return;
				bool[] top = stack[sp - 1];
				for (sz fi = 0; fi < face_count; fi++) top[fi] = !top[fi];
			case OP_AND:
				if (sp < 2) return;
				bool[] lhs = stack[sp - 2];
				bool[] rhs = stack[sp - 1];
				for (sz fi = 0; fi < face_count; fi++) lhs[fi] = lhs[fi] && rhs[fi];
				sp--;
			case OP_OR:
				if (sp < 2) return;
				bool[] lhs = stack[sp - 2];
				bool[] rhs = stack[sp - 1];
				for (sz fi = 0; fi < face_count; fi++) lhs[fi] = lhs[fi] || rhs[fi];
				sp--;
			case OP_SUB:
				if (sp < 2) return;
				bool[] lhs = stack[sp - 2];
				bool[] rhs = stack[sp - 1];
				for (sz fi = 0; fi < face_count; fi++) lhs[fi] = lhs[fi] && !rhs[fi];
				sp--;
		}
	}

	if (sp != 1) return;
	bool[] result = stack[0];
	for (sz fi = 0; fi < face_count; fi++) out_mask[fi] = result[fi];
}

<*
 Return the indices of all faces in `m` matching `sel`, in ascending face-index order.

 @param [&in] m : "Mesh to query"
 @param sel : "Face selector criteria"
 @param [&inout] allocator : "Allocator for the returned index list"

 @return "Owned list of matching face indices; caller frees"
*>
fn List {sz} select_faces(PolyMesh* m, FaceSelector sel, Allocator allocator = mem) => @pool()
{
	List {sz} out;
	out.init(allocator);
	sz face_count = m.faces.len();
	if (face_count == 0) return out;

	if (sel.kind == ALL)
	{
		out.reserve(face_count);
		for (sz fi = 0; fi < face_count; fi++) out.push(fi);
		return out;
	}

	bool[] mask = alloc::new_array(tmem, bool, face_count);
	if (sel.kind == COMPOUND)
	{
		eval_compound_mask(m, &sel, mask);
	}
	else
	{
		eval_atom_mask(m, selector_as_atom(&sel), sel.tag_pattern(), mask);
	}
	for (sz fi = 0; fi < face_count; fi++)
	{
		if (mask[fi]) out.push(fi);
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
 Select every undirected perimeter edge of faces in `m` matching `faces`.

 Includes every edge where at least one incident face matches `faces`, and either the edge
 is an open mesh boundary (`is_boundary`) or another incident face does not match `faces`.

 @param [&in] m : "Mesh to inspect"
 @param faces : "Face selector defining the target face island or region"
 @param [&inout] allocator : "Allocator for the returned edge list"

 @return "Owned list of boundary/perimeter undirected edges; caller frees"
*>
fn List {UndirectedEdge} select_face_boundary_edges(
	PolyMesh* m,
	FaceSelector faces,
	Allocator allocator = mem) => @pool()
{
	List {UndirectedEdge} out;
	out.init(allocator);
	sz face_count = m.faces.len();
	if (face_count == 0 || m.verts.len() == 0) return out;

	List {sz} matched_faces = select_faces(m, faces, tmem);
	if (matched_faces.len() == 0) return out;

	bool[] face_mask = alloc::new_array(tmem, bool, face_count);
	foreach (fi : matched_faces)
	{
		if (fi >= 0 && fi < face_count) face_mask[fi] = true;
	}

	Vec3d[] fnormals = alloc::new_array(tmem, Vec3d, face_count);
	for (sz fi = 0; fi < face_count; fi++) fnormals[fi] = m.face_normal(fi);

	List {UndirectedEdge} all;
	all.tinit(m.face_verts.len() / 2 + 8);
	extract_edges_into(m, fnormals, &all);

	bool has_non_manifold = false;
	foreach (e : all)
	{
		if (e.is_non_manifold)
		{
			has_non_manifold = true;
			break;
		}
	}

	HashMap {ulong, char} nm_state;
	if (has_non_manifold)
	{
		nm_state.tinit(m.face_verts.len() + 16);
		for (sz fi = 0; fi < face_count; fi++)
		{
			uint[] loop = m.face_indices(fi);
			if (loop.len < 2) continue;
			char bit = face_mask[fi] ? (char)1 : (char)2;
			for (sz k = 0; k < loop.len; k++)
			{
				uint v0 = loop[k];
				uint v1 = loop[(k + 1) % loop.len];
				if (v0 == v1) continue;
				ulong key = undirected_edge_key(v0, v1);
				nm_state[key] = (nm_state[key] ?? (char)0) | bit;
			}
		}
	}

	foreach (e : all)
	{
		if (e.is_non_manifold)
		{
			if ((nm_state[undirected_edge_key(e.a, e.b)] ?? (char)0) == (char)3) out.push(e);
			continue;
		}
		bool a_hit = face_mask[e.face_a];
		if (e.is_boundary)
		{
			if (a_hit) out.push(e);
			continue;
		}
		bool b_hit = e.face_b >= 0 && face_mask[e.face_b];
		if (a_hit != b_hit) out.push(e);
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
 Apply explicit crease weight `weight` to edges of `m` matched by `edge_sel`.

 When `face_sel.kind != ALL`, only edges with at least one incident face matched by
 `face_sel` are updated. Weight `0` removes crease entries on the matched edges.

 @param [&inout] m : "Mesh to update in place"
 @param edge_sel : "Edge selector criteria"
 @param face_sel : "Optional incident-face filter (`ALL` keeps every matched edge)"
 @param weight : "Crease weight in `[0, 1]` (`0` clears)"
 @require math::is_finite(weight) && weight >= 0.0 && weight <= 1.0 : "Crease weight out of range"

 @return "Number of edges that had `weight` applied"
*>
fn sz op_crease_edges(
	PolyMesh* m,
	EdgeSelector edge_sel,
	FaceSelector face_sel,
	double weight) => @pool()
{
	List {UndirectedEdge} edges = select_edges(m, edge_sel, tmem);
	if (face_sel.kind == ALL)
	{
		foreach (e : edges)
		{
			m.set_edge_crease(e.a, e.b, weight);
		}
		return edges.len();
	}

	sz face_count = m.faces.len();
	List {sz} matched_faces = select_faces(m, face_sel, tmem);
	if (matched_faces.len() == 0) return 0;

	bool[] face_mask = alloc::new_array(tmem, bool, face_count);
	foreach (fi : matched_faces) face_mask[fi] = true;

	sz applied = 0;
	foreach (e : edges)
	{
		bool hit = face_mask[e.face_a] || (e.face_b >= 0 && face_mask[e.face_b]);
		if (!hit) continue;
		m.set_edge_crease(e.a, e.b, weight);
		applied++;
	}
	return applied;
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
 Add region tag `tag_name` to all faces in `m` matched by `sel`, preserving existing tags.

 @param [&inout] m : "Mesh to update in place"
 @param sel : "Face selector criteria"
 @param [in] tag_name : "Region tag atom to add"
*>
fn void op_add_faces_tag(PolyMesh* m, FaceSelector sel, String tag_name) => @pool()
{
	if (sel.kind == ALL)
	{
		m.add_region_tag(tag_name);
		return;
	}
	List {sz} matched = select_faces(m, sel, tmem);
	if (matched.len() > 0) m.add_region_tag(tag_name, matched.array_view());
}

<*
 Remove region tag `tag_name` from all faces in `m` matched by `sel`, preserving other tags.

 @param [&inout] m : "Mesh to update in place"
 @param sel : "Face selector criteria"
 @param [in] tag_name : "Region tag atom to remove"
*>
fn void op_remove_faces_tag(PolyMesh* m, FaceSelector sel, String tag_name) => @pool()
{
	if (sel.kind == ALL)
	{
		m.remove_region_tag(tag_name);
		return;
	}
	List {sz} matched = select_faces(m, sel, tmem);
	if (matched.len() > 0) m.remove_region_tag(tag_name, matched.array_view());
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
		foreach (vi : loop) box.expand(m.verts[(sz)vi]);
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

		Vec3d origin = m.verts[(sz)loop[0]];
		for (sz k = 1; k + 1 < loop.len; k++)
		{
			Vec3d p1 = m.verts[(sz)loop[k]];
			Vec3d p2 = m.verts[(sz)loop[k + 1]];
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

<* World-space plane derived from a selected face region. *>
struct FacePlane
{
	Vec3d normal;  // unit outward area-weighted normal
	double offset; // signed plane offset `dot(normal, center)`
	Vec3d center;  // area-weighted surface centroid
}

<*
 Compute the world-space area-weighted plane `{normal, offset, center}` for faces of `m` matched
 by `sel`, optionally transformed by `xform`.

 @param [&in] m : "Source mesh"
 @param sel : "Face selector criteria"
 @param xform : "Optional transform applied to `m` before querying (default identity)"

 @return "Unit-normal world plane record"
 @return? INVALID_SELECTOR
*>
fn FacePlane? region_face_plane(
	PolyMesh* m,
	FaceSelector sel,
	Mat4d xform = kmath::mat4d_identity()
) => @pool()
{
	PolyMesh* src = m;
	PolyMesh tmp;
	if (!xform.is_identity())
	{
		tmp = m.clone(tmem);
		tmp.transform(xform);
		src = &tmp;
	}
	Vec3d n = region_surface_normal(src, sel)!;
	Vec3d c = region_surface_centroid(src, sel)!;
	return { .normal = n, .offset = n.dot(c), .center = c };
}

fn void accumulate_group_face_plane(
	SceneGroup* grp,
	FaceSelector sel,
	Mat4d parent_xform,
	Vec3d* normal_sum,
	Vec3d* center_weighted,
	double* area_total
) @local => @pool()
{
	if (grp == null) return;
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	foreach (&c : grp.children)
	{
		if (c.kind == GROUP && c.group != null)
		{
			accumulate_group_face_plane(c.group, sel, cur, normal_sum, center_weighted, area_total);
			continue;
		}
		if (c.kind != MESH || c.mesh.is_empty()) continue;

		PolyMesh* src = &c.mesh;
		PolyMesh tmp;
		if (!cur.is_identity())
		{
			tmp = c.mesh.clone(tmem);
			tmp.transform(cur);
			src = &tmp;
		}
		List {sz} matched = select_faces(src, sel, tmem);
		foreach (fi : matched)
		{
			double area = src.face_area(fi);
			if (area <= 1e-15) continue;
			Vec3d n = src.face_normal(fi);
			Vec3d fc = face_centroid(src, fi);
			*normal_sum += n * area;
			*center_weighted += fc * area;
			*area_total += area;
		}
	}
}

<*
 Compute the world-space area-weighted plane `{normal, offset, center}` across all mesh children
 of `grp` matching `sel`.

 @param [&in] grp : "Group hierarchy to query"
 @param sel : "Face selector criteria evaluated in world space"
 @param parent_xform : "Accumulated transform of enclosing parent groups (default identity)"

 @return "Unit-normal world plane record"
 @return? INVALID_SELECTOR
*>
fn FacePlane? group_face_plane(
	SceneGroup* grp,
	FaceSelector sel,
	Mat4d parent_xform = kmath::mat4d_identity()
)
{
	Vec3d normal_sum = { 0, 0, 0 };
	Vec3d center_weighted = { 0, 0, 0 };
	double area_total = 0.0;
	accumulate_group_face_plane(grp, sel, parent_xform, &normal_sum, &center_weighted, &area_total);
	if (area_total <= 1e-15) return INVALID_SELECTOR~;
	Vec3d unit = kmath::vec3d_safe_norm(normal_sum);
	if (unit.dot(unit) <= 0.5) return INVALID_SELECTOR~;
	Vec3d center = center_weighted / area_total;
	return { .normal = unit, .offset = unit.dot(center), .center = center };
}
