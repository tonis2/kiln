<*
 Triangle-level assembly lint and game-asset budget inspection using `collision.c3l`.

 Builds a world-space `collision::Mesh` and `TriBVH` per visible part, classifies
 every nearby pair as `CONTACT`, `INTERSECTING`, or `NEAR_GAP` via exact
 triangle-triangle distance, transverse interior crossing, and 3-ray parity
 containment, then solves the grounded support graph and emits structured issues.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import collision;
import kiln::kmath;
import rig;

<* Default surface distance (meters) below which non-piercing parts count as touching. *>
const double DEFAULT_CONTACT_EPS = 2e-3;

<* Default minimum overlap depth (meters) required to classify a pair as intersecting. *>
const double DEFAULT_PENETRATION_EPS = 1e-3;

<* Default maximum gap (meters) reported as a near-miss between nearby parts. *>
const double DEFAULT_NEAR_GAP_EPS = 0.02;

<* Default maximum plane separation (meters) for coplanar z-fighting detection. *>
const double DEFAULT_ZFIGHT_EPS = 1.5e-3;

// Coplanar z-fighting thresholds: parallel normals within ~3.1 deg, overlap >= 1 cm^2,
// and inscribed width (2*area/perimeter) >= 2 mm so sub-millimeter edge seams don't trigger.
const double ZFIGHT_NORMAL_COS @local = 0.9985;
const double ZFIGHT_MIN_AREA @local = 1e-4;
const double ZFIGHT_MIN_WIDTH @local = 2e-3;
const double ZFIGHT_UV_DIFF_EPS @local = 0.015;
const float ZFIGHT_VCOLOR_DIFF_EPS @local = 0.02f;

// Budget hint thresholds: a connected piece is "dense" when it has at least this many triangles
// and this many times the scene's average triangles per m^2 (e.g. 240-tri rivets on a crate).
const sz DENSE_MIN_TRIS @local = 48;
const double DENSE_FACTOR @local = 40.0;

struct DenseDetail @local
{
	sz pieces;     // connected pieces above both thresholds
	sz tris;       // triangles those pieces use
	double factor; // highest density relative to the scene average
}

// Connected pieces are vertex-connected face sets, so merged-but-separate detail (rivets, coins)
// is judged on its own rather than diluted by the part it was merged into.
fn DenseDetail find_dense_detail(PolyMesh* m, double scene_density) @local => @pool()
{
	sz nv = m.verts.len();
	if (nv == 0 || scene_density <= 0.0) return {};
	uint[] parent = alloc::new_array(tmem, uint, nv);
	foreach (i, &p : parent) *p = (uint)i;
	foreach (f : m.faces)
	{
		for (sz k = 1; k < f.count; k++)
		{
			uf_union(parent, m.face_verts[f.start], m.face_verts[f.start + k]);
		}
	}
	sz[] piece_tris = alloc::new_array(tmem, sz, nv);
	double[] piece_area = alloc::new_array(tmem, double, nv);
	foreach (fi, f : m.faces)
	{
		if (f.count < 3) continue;
		uint root = uf_find(parent, m.face_verts[f.start]);
		piece_tris[root] += f.count - 2;
		piece_area[root] += m.face_area(fi);
	}
	DenseDetail out;
	for (sz v = 0; v < nv; v++)
	{
		if (piece_tris[v] < DENSE_MIN_TRIS || piece_area[v] <= 0.0) continue;
		double factor = (double)piece_tris[v] / piece_area[v] / scene_density;
		if (factor < DENSE_FACTOR) continue;
		out.pieces++;
		out.tris += piece_tris[v];
		out.factor = math::max(out.factor, factor);
	}
	return out;
}

<* Pairwise spatial classification between two visible parts. *>
enum ContactKind : char (String label_str)
{
	CONTACT      { "contact" },
	INTERSECTING { "intersecting" },
	NEAR_GAP     { "near_gap" },
}

<*
 Return the lowercase string name of a `ContactKind`.

 @param self : "Contact classification"
 @return "Lowercase label (`contact`, `intersecting`, or `near_gap`)"
*>
fn String ContactKind.label(self) => self.label_str;

<* Returned by `parse_contacts_mode` for an unrecognized mode name. *>
excuse INVALID_CONTACTS_MODE;

<* Returned by `parse_lint_severity` for an unrecognized severity level. *>
excuse INVALID_LINT_SEVERITY;

<* Minimum diagnostic severity filter for lint output. *>
enum LintSeverity : char (String label_str, int rank)
{
	INFO    { "info", 0 },
	WARNING { "warning", 1 },
	ERROR   { "error", 2 },
}

<*
 Return the canonical lowercase name of a `LintSeverity`.

 @param self : "Severity threshold"
 @return "Lowercase label (`info`, `warning`, or `error`)"
*>
fn String LintSeverity.label(self) => self.label_str;

<*
 Parse a lint severity threshold name (ASCII case-insensitive): `info`, `warning`/`warn`, or `error`/`err`.

 @param [in] raw : "Severity name string"

 @return "Parsed `LintSeverity`"
 @return? INVALID_LINT_SEVERITY
*>
fn LintSeverity? parse_lint_severity(String raw) => @pool()
{
	switch (raw.to_lower_tcopy())
	{
		case "info": return INFO;
		case "warn":
		case "warning":
			return WARNING;
		case "err":
		case "error":
			return ERROR;
		default: return INVALID_LINT_SEVERITY~;
	}
}

<*
 Return true when diagnostic severity string `sev` meets or exceeds `min_sev`.

 @param [in] sev : "Diagnostic severity (`error`, `warning`, or `info`)"
 @param min_sev : "Minimum severity threshold"

 @return "True when `sev` passes `min_sev`"
*>
fn bool lint_severity_passes(String sev, LintSeverity min_sev)
{
	int rank = 0;
	if (sev == "error")
	{
		rank = 2;
	}
	else if (sev == "warning")
	{
		rank = 1;
	}
	return rank >= min_sev.rank;
}

<* Spatial clearance classification returned by `measure_scene_pair_distance`. *>
enum DistanceStatus : char (String label_str)
{
	DISJOINT     { "disjoint" },
	CONTACT      { "contact" },
	INTERSECTING { "intersecting" },
}

<*
 Return the lowercase label of a `DistanceStatus`.

 @param self : "Distance status"
 @return "Lowercase label (`disjoint`, `contact`, or `intersecting`)"
*>
fn String DistanceStatus.label(self) => self.label_str;

<* Exact pairwise clearance, penetration, and closest-point query result. *>
struct MeshDistanceReport
{
	DistanceStatus status; // disjoint, contact, or intersecting
	double distance;       // exact minimum surface distance in meters (0 when touching/intersecting)
	double penetration;    // estimated penetration depth in meters when intersecting, else 0
	Vec3d point_a;         // closest world point on A (or representative pierce point)
	Vec3d point_b;         // closest world point on B (or representative pierce point)
	Aabb3d bounds_a;       // world-space AABB of A
	Aabb3d bounds_b;       // world-space AABB of B
}

<* Contact reporting filter mode for `lint_scene` and `inspect` output. *>
enum ContactsMode : char (String label_str)
{
	ALL         { "all" },
	CROSS_GROUP { "cross-group" },
	SUMMARY     { "summary" },
}

<*
 Return the canonical lowercase name of a `ContactsMode`.

 @param self : "Contacts mode"
 @return "Canonical lowercase label (`all`, `cross-group`, or `summary`)"
*>
fn String ContactsMode.label(self) => self.label_str;

<*
 Parse a contacts reporting mode name (ASCII case-insensitive): `all`, `cross-group`
 (or `cross_group`), or `summary`.

 @param [in] raw : "Mode name string"

 @return "Parsed `ContactsMode`"
 @return? INVALID_CONTACTS_MODE
*>
fn ContactsMode? parse_contacts_mode(String raw) => @pool()
{
	switch (raw.to_lower_tcopy())
	{
		case "all": return ALL;
		case "cross-group":
		case "cross_group":
			return CROSS_GROUP;
		case "summary": return SUMMARY;
		default: return INVALID_CONTACTS_MODE~;
	}
}

<*
 Return true when both part names belong to the same top-level group or prototype prefix
 (i.e., share the non-empty substring before their first `'/'`).

 @param [in] part_a : "First part or hierarchical leaf path"
 @param [in] part_b : "Second part or hierarchical leaf path"

 @return "True when both paths share the same top-level group prefix"
*>
fn bool is_intra_group_pair(String part_a, String part_b)
{
	if (try slash_a = part_a.index_of_char('/'))
	{
		if (try slash_b = part_b.index_of_char('/'))
		{
			return slash_a > 0 && slash_b > 0 && part_a[:slash_a] == part_b[:slash_b];
		}
	}
	return false;
}

<* Thresholds, contact filter mode, and optional part filter for `lint_scene`. *>
struct LintOptions
{
	double contact_eps;         // <= this distance without piercing is CONTACT (default 2e-3 m)
	double penetration_eps;     // > this overlap depth is INTERSECTING (default 1e-3 m)
	double near_gap_eps;        // (contact_eps, near_gap_eps] is NEAR_GAP (default 0.02 m)
	double zfight_eps;          // <= this plane separation for overlapping coplanar tris is z_fighting (default 1.5e-3 m)
	String part_name;           // optional part filter for emitted issues; contact graph always uses all visible parts
	ContactsMode contacts_mode; // controls intra-group pairwise relation filtering in emitted issues
	bool[] textured_mats;       // optional per-MatId flags; when true, same-material coplanar UV mismatch warns
}

<*
 Return `LintOptions` populated with the default assembly lint tolerances.

 @return "Default lint options"
*>
fn LintOptions default_lint_options()
{
	return {
		.contact_eps = DEFAULT_CONTACT_EPS,
		.penetration_eps = DEFAULT_PENETRATION_EPS,
		.near_gap_eps = DEFAULT_NEAR_GAP_EPS,
		.zfight_eps = DEFAULT_ZFIGHT_EPS,
		.part_name = "",
		.contacts_mode = ALL,
	};
}

<* Per-part geometry invariants, UV coverage, and support state. *>
struct PartLintInfo
{
	sz scene_index;             // index into `Scene.parts`, or `-1` for a group child
	String name;                // part name (or `group/child` path), owned by `SceneLintReport.allocator`
	MeshInvariants inv;         // topology, volume, area, and world AABB
	Vec3d pivot;                // world-space pivot position
	sz material_count;          // distinct materials used by faces of this part
	bool has_uvs;               // true when per-corner UVs match `face_verts`
	double uv_coverage;         // sum of UV triangle areas in [0, 1]^2 when `has_uvs`
	double texel_density_hint;  // sqrt(uv_coverage / surface_area) when both are positive
	bool grounded;              // true when world bounds touch the y = 0 ground plane
	bool supported;             // true when connected to a grounded part via CONTACT/INTERSECTING
	ColliderMode collider;      // authored physics collider shape emitted during `.glb` export
}

<* Pairwise contact, intersection, or near-gap relation between two parts. *>
struct PartRelation
{
	String part_a;       // first part name, owned by `SceneLintReport.allocator`
	String part_b;       // second part name, owned by `SceneLintReport.allocator`
	ContactKind kind;    // relationship classification
	double distance;     // surface separation in meters (0.0 for intersecting or touching)
	double penetration;  // estimated max penetration depth in meters for INTERSECTING, else 0.0
	Vec3d contact_pos;   // representative world-space position of `penetration` for INTERSECTING
	bool has_contact_pos; // true when `contact_pos` is populated
}

<* One geometry, UV, or assembly diagnostic emitted by `lint_scene`. *>
struct LintIssue
{
	String part;        // subject part name, owned by `SceneLintReport.allocator`
	String other_part;  // peer part name for pairwise issues, or empty (owned when non-empty)
	String code;        // machine-readable diagnostic code, owned by `SceneLintReport.allocator`
	String severity;    // `"error"`, `"warning"`, or `"info"` (advisory hints), owned by `SceneLintReport.allocator`
	String message;     // human-readable explanation, owned by `SceneLintReport.allocator`
}

<* Complete scene lint report owning all per-part info, relations, and issues. *>
struct SceneLintReport
{
	Allocator allocator;          // owner of all lists and owned strings
	List {PartLintInfo} parts;    // visible parts in scene order
	List {PartRelation} relations; // pairwise non-disjoint relations
	List {LintIssue} issues;      // emitted diagnostics
	sz total_parts;               // visible part count
	sz total_tris;                // sum of triangulated face counts
	sz total_verts;               // sum of vertex counts
	sz draw_calls;                // sum of per-part distinct material draw buckets
	sz unique_materials;          // distinct materials referenced across all visible parts
}

<*
 Initialize an empty `SceneLintReport` backed by `allocator`.

 @param [&out] self : "Report to initialize"
 @param [&inout] allocator : "Owner allocator for all lists and strings"
*>
fn void SceneLintReport.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.parts.init(allocator);
	self.relations.init(allocator);
	self.issues.init(allocator);
}

<*
 Release all containers and owned strings in `self`.

 @param [&inout] self : "Report to free"
*>
fn void SceneLintReport.free(&self)
{
	if (self.allocator == null) return;
	foreach (&p : self.parts)
	{
		if (p.name.len > 0) alloc::free(self.allocator, p.name);
	}
	self.parts.free();

	foreach (&r : self.relations)
	{
		if (r.part_a.len > 0) alloc::free(self.allocator, r.part_a);
		if (r.part_b.len > 0) alloc::free(self.allocator, r.part_b);
	}
	self.relations.free();

	foreach (&iss : self.issues)
	{
		if (iss.part.len > 0) alloc::free(self.allocator, iss.part);
		if (iss.other_part.len > 0) alloc::free(self.allocator, iss.other_part);
		if (iss.code.len > 0) alloc::free(self.allocator, iss.code);
		if (iss.severity.len > 0) alloc::free(self.allocator, iss.severity);
		if (iss.message.len > 0) alloc::free(self.allocator, iss.message);
	}
	self.issues.free();
	*self = {};
}

struct TriMeta @local
{
	sz face_idx;
	MatId mat;
	bool double_sided;
	bool has_uv;
	bool has_vcol;
	Vec2f[3] uv;
	Vec3f[3] vcol;
}

struct LintColMesh @local
{
	collision::Mesh col;
	List {TriMeta} meta;
}

fn void LintColMesh.free(&self)
{
	self.col.free();
	self.meta.free();
}

struct ZFightHit @local
{
	bool hit;
	double area;
	double separation;
	Vec3d sample_pos;
	Vec3d edge_pos;
}

const sz ZFIGHT_MAX_CLUSTERS @local = 5;
const double ZFIGHT_CLUSTER_RADIUS_SQ @local = 0.25 * 0.25;

struct ZFightCluster @local
{
	Vec3d pos;
	double area;
	double peak_area;
	sz pairs;
	MatId mat_a;
	MatId mat_b;
	bool diff_mat;
}

struct ZFightStats @local
{
	sz pairs;
	sz diff_mat_pairs;
	sz uv_or_col_pairs;
	double total_area;
	double best_area;
	Vec3d sample_pos;
	ZFightCluster[ZFIGHT_MAX_CLUSTERS] clusters;
	sz cluster_count;
}

fn void ZFightStats.record(&self, ZFightHit hit, bool diff_mat, bool uv_or_col = false, MatId mat_a = 0, MatId mat_b = 0)
{
	self.pairs++;
	if (diff_mat)
	{
		self.diff_mat_pairs++;
	}
	else if (uv_or_col)
	{
		self.uv_or_col_pairs++;
	}
	self.total_area += hit.area;
	if (hit.area > self.best_area)
	{
		self.best_area = hit.area;
		self.sample_pos = hit.sample_pos;
	}

	sz merge_idx = self.cluster_count;
	double best_d2 = ZFIGHT_CLUSTER_RADIUS_SQ;
	for (sz i = 0; i < self.cluster_count; i++)
	{
		double d2 = (self.clusters[i].pos - hit.sample_pos).length_sq();
		if (d2 <= best_d2)
		{
			best_d2 = d2;
			merge_idx = i;
		}
	}
	if (merge_idx < self.cluster_count)
	{
		ZFightCluster* c = &self.clusters[merge_idx];
		c.pairs++;
		c.area += hit.area;
		if (hit.area > c.peak_area)
		{
			c.peak_area = hit.area;
			c.pos = hit.sample_pos;
			c.mat_a = mat_a;
			c.mat_b = mat_b;
			c.diff_mat = diff_mat;
		}
		else if (diff_mat && !c.diff_mat)
		{
			c.mat_a = mat_a;
			c.mat_b = mat_b;
			c.diff_mat = true;
		}
		return;
	}
	if (self.cluster_count < ZFIGHT_MAX_CLUSTERS)
	{
		self.clusters[self.cluster_count++] = {
			.pos = hit.sample_pos,
			.area = hit.area,
			.peak_area = hit.area,
			.pairs = 1,
			.mat_a = mat_a,
			.mat_b = mat_b,
			.diff_mat = diff_mat,
		};
		return;
	}
	sz min_idx = 0;
	for (sz i = 1; i < ZFIGHT_MAX_CLUSTERS; i++)
	{
		if (self.clusters[i].area < self.clusters[min_idx].area) min_idx = i;
	}
	if (hit.area > self.clusters[min_idx].area)
	{
		self.clusters[min_idx] = {
			.pos = hit.sample_pos,
			.area = hit.area,
			.peak_area = hit.area,
			.pairs = 1,
			.mat_a = mat_a,
			.mat_b = mat_b,
			.diff_mat = diff_mat,
		};
	}
}

struct PairZFight @local
{
	sz part_a_idx;
	sz part_b_idx;
	ZFightStats stats;
}

struct TriPairHit @local
{
	bool touches;
	bool pierces;
	double pierce_depth;
	Vec3d hit_pos;
}

struct PairResult @local
{
	bool related;
	ContactKind kind;
	double distance;
	double penetration;
	Vec3d contact_pos;
	bool has_contact_pos;
	ZFightStats zfight;
}

struct SolidOccluder @local
{
	Aabb3d bounds;
	collision::TriBVH* bvh;
}

struct ContainmentHit @local
{
	double depth;
	Vec3d pos;
}

fn double cross2d(Vec2d a, Vec2d b) @local @inline => a.x * b.y - a.y * b.x;

// Clip convex 2D polygon `src[0..src_len-1]` against the left half-plane of directed edge `e0 -> e1`.
fn sz clip_poly_halfplane(Vec2d[] src, sz src_len, Vec2d e0, Vec2d e1, Vec2d[] dst) @local
{
	if (src_len < 3) return 0;
	Vec2d edge = e1 - e0;
	sz out = 0;
	Vec2d prev = src[src_len - 1];
	double prev_d = cross2d(edge, prev - e0);
	bool prev_in = prev_d >= -1e-12;

	for (sz i = 0; i < src_len; i++)
	{
		Vec2d cur = src[i];
		double cur_d = cross2d(edge, cur - e0);
		bool cur_in = cur_d >= -1e-12;

		if (cur_in != prev_in)
		{
			double denom = prev_d - cur_d;
			if (math::abs(denom) > 1e-15 && out < dst.len)
			{
				double t = math::clamp(prev_d / denom, 0.0, 1.0);
				dst[out++] = prev + (cur - prev) * t;
			}
		}
		if (cur_in && out < dst.len)
		{
			dst[out++] = cur;
		}
		prev = cur;
		prev_d = cur_d;
		prev_in = cur_in;
	}
	return out;
}

// Detect same-facing (or double-sided) coplanar/near-coplanar triangles with non-zero 2D overlap area.
fn ZFightHit tri_tri_zfight(
	Vec3d[3] a,
	Vec3d n_a,
	bool ds_a,
	collision::TriangleVerts tb,
	bool ds_b,
	double eps
) @local
{
	Vec3d[3] b = { kmath::vec3f_to_d(tb[0]), kmath::vec3f_to_d(tb[1]), kmath::vec3f_to_d(tb[2]) };
	Vec3d n_b = kmath::vec3d_safe_norm((b[1] - b[0]).cross(b[2] - b[0]));
	if (n_b.dot(n_b) < 0.5) return {};

	double ndot = n_a.dot(n_b);
	bool both_sided = ds_a || ds_b;
	if (both_sided ? (math::abs(ndot) < ZFIGHT_NORMAL_COS) : (ndot < ZFIGHT_NORMAL_COS)) return {};

	double db0 = n_a.dot(b[0] - a[0]);
	double db1 = n_a.dot(b[1] - a[0]);
	double db2 = n_a.dot(b[2] - a[0]);
	if ((db0 > eps && db1 > eps && db2 > eps) || (db0 < -eps && db1 < -eps && db2 < -eps)) return {};

	double da0 = n_b.dot(a[0] - b[0]);
	double da1 = n_b.dot(a[1] - b[0]);
	double da2 = n_b.dot(a[2] - b[0]);
	if ((da0 > eps && da1 > eps && da2 > eps) || (da0 < -eps && da1 < -eps && da2 < -eps)) return {};

	Vec3d up = math::abs(n_a.x) < 0.9 ? (Vec3d){ 1.0, 0.0, 0.0 } : (Vec3d){ 0.0, 1.0, 0.0 };
	Vec3d u = kmath::vec3d_safe_norm(up.cross(n_a));
	Vec3d v = n_a.cross(u);

	Vec2d[3] pa = {
		{ 0.0, 0.0 },
		{ u.dot(a[1] - a[0]), v.dot(a[1] - a[0]) },
		{ u.dot(a[2] - a[0]), v.dot(a[2] - a[0]) },
	};
	if (cross2d(pa[1] - pa[0], pa[2] - pa[0]) < 1e-12) return {};

	Vec2d[9] poly_a;
	Vec2d[9] poly_b;
	poly_a[0] = { u.dot(b[0] - a[0]), v.dot(b[0] - a[0]) };
	poly_a[1] = { u.dot(b[1] - a[0]), v.dot(b[1] - a[0]) };
	poly_a[2] = { u.dot(b[2] - a[0]), v.dot(b[2] - a[0]) };
	if (cross2d(poly_a[1] - poly_a[0], poly_a[2] - poly_a[0]) < 0.0)
	{
		Vec2d tmp = poly_a[1];
		poly_a[1] = poly_a[2];
		poly_a[2] = tmp;
	}

	sz n = 3;
	n = clip_poly_halfplane(poly_a[..], n, pa[0], pa[1], poly_b[..]);
	if (n < 3) return {};
	n = clip_poly_halfplane(poly_b[..], n, pa[1], pa[2], poly_a[..]);
	if (n < 3) return {};
	n = clip_poly_halfplane(poly_a[..], n, pa[2], pa[0], poly_b[..]);
	if (n < 3) return {};

	double twice_area = 0.0;
	double perimeter = 0.0;
	Vec2d centroid_2d = { 0.0, 0.0 };
	for (sz k = 0; k < n; k++)
	{
		Vec2d p0 = poly_b[k];
		Vec2d p1 = poly_b[(k + 1) % n];
		twice_area += p0.x * p1.y - p1.x * p0.y;
		Vec2d edge = p1 - p0;
		perimeter += math::sqrt(edge.x * edge.x + edge.y * edge.y);
		centroid_2d += p0;
	}
	double area = 0.5 * math::abs(twice_area);
	if (area < ZFIGHT_MIN_AREA || perimeter <= 1e-9) return {};
	if ((2.0 * area / perimeter) < ZFIGHT_MIN_WIDTH) return {};

	centroid_2d = centroid_2d * (1.0 / (double)n);
	Vec3d sample_pos = a[0] + u * centroid_2d.x + v * centroid_2d.y;
	Vec3d edge_pos = a[0] + u * poly_b[0].x + v * poly_b[0].y;

	double sep = math::abs(n_b.dot(sample_pos - b[0]));
	if (sep > eps) return {};

	return {
		.hit = true,
		.area = area,
		.separation = sep,
		.sample_pos = sample_pos,
		.edge_pos = edge_pos,
	};
}

fn Vec3d tri_barycentric(Vec3d[3] tri, Vec3d p) @local
{
	Vec3d v0 = tri[1] - tri[0];
	Vec3d v1 = tri[2] - tri[0];
	Vec3d v2 = p - tri[0];
	double d00 = v0.dot(v0);
	double d01 = v0.dot(v1);
	double d11 = v1.dot(v1);
	double d20 = v2.dot(v0);
	double d21 = v2.dot(v1);
	double denom = d00 * d11 - d01 * d01;
	if (math::abs(denom) <= 1e-18) return { 1.0, 0.0, 0.0 };
	double v = (d11 * d20 - d01 * d21) / denom;
	double w = (d00 * d21 - d01 * d20) / denom;
	return { 1.0 - v - w, v, w };
}

fn bool uv_pair_differs(Vec2f[3] uv_a, Vec3d bc_a, Vec2f[3] uv_b, Vec3d bc_b) @local @inline
{
	double ua = (double)uv_a[0].x * bc_a.x + (double)uv_a[1].x * bc_a.y + (double)uv_a[2].x * bc_a.z;
	double va = (double)uv_a[0].y * bc_a.x + (double)uv_a[1].y * bc_a.y + (double)uv_a[2].y * bc_a.z;
	double ub = (double)uv_b[0].x * bc_b.x + (double)uv_b[1].x * bc_b.y + (double)uv_b[2].x * bc_b.z;
	double vb = (double)uv_b[0].y * bc_b.x + (double)uv_b[1].y * bc_b.y + (double)uv_b[2].y * bc_b.z;
	double du = ua - ub;
	double dv = va - vb;
	return math::abs(du - math::round(du)) > ZFIGHT_UV_DIFF_EPS
		|| math::abs(dv - math::round(dv)) > ZFIGHT_UV_DIFF_EPS;
}

fn Vec3f interp_vcol(TriMeta* m, Vec3d bc) @local @inline
{
	if (!m.has_vcol) return { 1.0f, 1.0f, 1.0f };
	return {
		(float)((double)m.vcol[0].x * bc.x + (double)m.vcol[1].x * bc.y + (double)m.vcol[2].x * bc.z),
		(float)((double)m.vcol[0].y * bc.x + (double)m.vcol[1].y * bc.y + (double)m.vcol[2].y * bc.z),
		(float)((double)m.vcol[0].z * bc.x + (double)m.vcol[1].z * bc.y + (double)m.vcol[2].z * bc.z),
	};
}

fn bool vcol_pair_differs(TriMeta* ma, Vec3d bc_a, TriMeta* mb, Vec3d bc_b) @local @inline
{
	Vec3f ca = interp_vcol(ma, bc_a);
	Vec3f cb = interp_vcol(mb, bc_b);
	return math::abs(ca.x - cb.x) > ZFIGHT_VCOLOR_DIFF_EPS
		|| math::abs(ca.y - cb.y) > ZFIGHT_VCOLOR_DIFF_EPS
		|| math::abs(ca.z - cb.z) > ZFIGHT_VCOLOR_DIFF_EPS;
}

// Detect same-material overlaps that still flicker visibly due to mismatched UVs (on textured/trim mats)
// or mismatched TINT vertex colors. Samples both overlap centroid and one overlap corner so perpendicular
// trim straps crossing at an identical center UV still trigger.
fn bool zfight_uv_or_col_mismatch(
	Vec3d[3] a,
	TriMeta* ma,
	collision::TriangleVerts tb,
	TriMeta* mb,
	ZFightHit hit,
	bool[] textured_mats
) @local
{
	bool is_tex = (sz)ma.mat < textured_mats.len && textured_mats[(sz)ma.mat];
	bool check_uv = is_tex && ma.has_uv && mb.has_uv;
	bool check_col = ma.has_vcol || mb.has_vcol;
	if (!check_uv && !check_col) return false;

	Vec3d[3] b = { kmath::vec3f_to_d(tb[0]), kmath::vec3f_to_d(tb[1]), kmath::vec3f_to_d(tb[2]) };
	Vec3d bc_a0 = tri_barycentric(a, hit.sample_pos);
	Vec3d bc_b0 = tri_barycentric(b, hit.sample_pos);
	if (check_uv && uv_pair_differs(ma.uv, bc_a0, mb.uv, bc_b0)) return true;
	if (check_col && vcol_pair_differs(ma, bc_a0, mb, bc_b0)) return true;

	Vec3d bc_a1 = tri_barycentric(a, hit.edge_pos);
	Vec3d bc_b1 = tri_barycentric(b, hit.edge_pos);
	if (check_uv && uv_pair_differs(ma.uv, bc_a1, mb.uv, bc_b1)) return true;
	if (check_col && vcol_pair_differs(ma, bc_a1, mb, bc_b1)) return true;
	return false;
}

fn bool point_inside_any_occluder(Vec3d p, SolidOccluder[] occluders) @local
{
	foreach (&occ : occluders)
	{
		if (occ.bvh != null && occ.bounds.contains_point(p) && point_inside_bvh(p, occ.bvh)) return true;
	}
	return false;
}

// Return true when a coplanar overlap is completely hidden: either resting face-down on the y=0
// ground plane, or with its front-side probe buried strictly inside a watertight solid mesh.
fn bool zfight_occluded(
	Vec3d sample_pos,
	Vec3d n_a,
	bool both_sided,
	double contact_eps,
	collision::TriBVH* solid_a,
	collision::TriBVH* solid_b,
	SolidOccluder[] extra_occluders = {}
) @local
{
	if (!both_sided && math::abs(sample_pos.y) <= contact_eps && n_a.y < -0.99) return true;
	double probe_eps = 3e-3;
	Vec3d front = sample_pos + n_a * probe_eps;
	bool front_hidden = (solid_a != null && point_inside_bvh(front, solid_a))
		|| (solid_b != null && point_inside_bvh(front, solid_b))
		|| point_inside_any_occluder(front, extra_occluders);
	if (!both_sided) return front_hidden;
	Vec3d back = sample_pos - n_a * probe_eps;
	bool back_hidden = (solid_a != null && point_inside_bvh(back, solid_a))
		|| (solid_b != null && point_inside_bvh(back, solid_b))
		|| point_inside_any_occluder(back, extra_occluders);
	return front_hidden && back_hidden;
}

// Query each triangle of a part against its own BVH to catch visible merged coplanar overlaps.
fn ZFightStats detect_self_zfighting(
	LintColMesh* lcm,
	MeshInvariants* inv,
	double contact_eps,
	double zfight_eps,
	bool[] textured_mats,
	SolidOccluder[] neighbor_occluders = {}
) @local
{
	collision::Mesh* cm = &lcm.col;
	if (cm.bvh == null || cm.triangles.len() < 2) return {};

	ZFightStats stats;
	Vec3[] verts = cm.vertices.array_view();
	TriMeta[] metas = lcm.meta.array_view();
	collision::TriBVH* solid_bvh = (inv.watertight && inv.volume > 1e-12) ? cm.bvh : null;
	float pad = (float)(zfight_eps + 1e-4);

	for (sz ti = 0; ti < cm.triangles.len(); ti++)
	{
		collision::Triangle tri_a = cm.triangles[ti];
		if (!tri_a.in_range(verts.len)) continue;
		collision::TriangleVerts ta = tri_a.verts(verts);
		Vec3d[3] a = { kmath::vec3f_to_d(ta[0]), kmath::vec3f_to_d(ta[1]), kmath::vec3f_to_d(ta[2]) };
		Vec3d n_a = kmath::vec3d_safe_norm((a[1] - a[0]).cross(a[2] - a[0]));
		if (n_a.dot(n_a) < 0.5) continue;

		TriMeta ma = metas[ti];
		collision::Aabb3 query_box = ta.aabb().grow(pad);
		bool never = false;
		cm.bvh.@walk_leaves(query_box, &never; collision::BvhNode* leaf)
		{
			for (uint k = 0; k < leaf.count; k++)
			{
				sz tj = (sz)cm.bvh.order[leaf.first + k];
				if (tj <= ti) continue;
				TriMeta mb = metas[tj];
				if (ma.face_idx == mb.face_idx) continue;

				collision::TriangleVerts tb = cm.bvh.leaf_tri(leaf, k);
				if (!tb.overlaps_aabb(query_box)) continue;

				ZFightHit hit = tri_tri_zfight(a, n_a, ma.double_sided, tb, mb.double_sided, zfight_eps);
				if (hit.hit
					&& !zfight_occluded(hit.sample_pos, n_a, ma.double_sided || mb.double_sided, contact_eps, solid_bvh, null, neighbor_occluders))
				{
					bool diff_mat = ma.mat != mb.mat;
					bool uv_col = !diff_mat && zfight_uv_or_col_mismatch(a, &ma, tb, &mb, hit, textured_mats);
					stats.record(hit, diff_mat, uv_col, ma.mat, mb.mat);
				}
			}
		};
	}

	return stats;
}

fn double tri_tri_closest_points(
	collision::TriangleVerts ta,
	collision::TriangleVerts tb,
	Vec3d* out_pa,
	Vec3d* out_pb
) @local
{
	float min_sq = float::max;
	Vec3 best_a;
	Vec3 best_b;

	for (sz k = 0; k < 3; k++)
	{
		Vec3 cp = tb.closest_point(ta[k]);
		Vec3 d = ta[k] - cp;
		float dsq = d.dot(d);
		if (dsq < min_sq)
		{
			min_sq = dsq;
			best_a = ta[k];
			best_b = cp;
		}
	}

	for (sz k = 0; k < 3; k++)
	{
		Vec3 cp = ta.closest_point(tb[k]);
		Vec3 d = tb[k] - cp;
		float dsq = d.dot(d);
		if (dsq < min_sq)
		{
			min_sq = dsq;
			best_a = cp;
			best_b = tb[k];
		}
	}

	for (sz ea = 0; ea < 3; ea++)
	{
		Vec3 a0 = ta[ea];
		Vec3 a1 = ta[(ea + 1) % 3];
		for (sz eb = 0; eb < 3; eb++)
		{
			Vec3 b0 = tb[eb];
			Vec3 b1 = tb[(eb + 1) % 3];
			Vec3 c1;
			Vec3 c2;
			collision::closest_points_segments(a0, a1, b0, b1, &c1, &c2);
			Vec3 d = c1 - c2;
			float dsq = d.dot(d);
			if (dsq < min_sq)
			{
				min_sq = dsq;
				best_a = c1;
				best_b = c2;
			}
		}
	}

	if (out_pa != null) *out_pa = kmath::vec3f_to_d(best_a);
	if (out_pb != null) *out_pb = kmath::vec3f_to_d(best_b);
	return math::sqrt((double)min_sq);
}

fn double tri_tri_distance(collision::TriangleVerts ta, collision::TriangleVerts tb) @local
{
	return tri_tri_closest_points(ta, tb, null, null);
}

fn double aabb_aabb_dist_sq(collision::Aabb3 a, collision::Aabb3 b) @local @inline
{
	double dx = 0.0;
	if (a.max.x < b.min.x) { dx = (double)(b.min.x - a.max.x); }
	else if (b.max.x < a.min.x) { dx = (double)(a.min.x - b.max.x); }
	double dy = 0.0;
	if (a.max.y < b.min.y) { dy = (double)(b.min.y - a.max.y); }
	else if (b.max.y < a.min.y) { dy = (double)(a.min.y - b.max.y); }
	double dz = 0.0;
	if (a.max.z < b.min.z) { dz = (double)(b.min.z - a.max.z); }
	else if (b.max.z < a.min.z) { dz = (double)(a.min.z - b.max.z); }
	return dx * dx + dy * dy + dz * dz;
}

fn double aabb_diag_sq(collision::Aabb3 box) @local @inline
{
	double dx = (double)(box.max.x - box.min.x);
	double dy = (double)(box.max.y - box.min.y);
	double dz = (double)(box.max.z - box.min.z);
	return dx * dx + dy * dy + dz * dz;
}

struct BvhNodePair @local
{
	uint na;
	uint nb;
	double bound_sq;
}

// Dual-BVH branch-and-bound closest-point search between two arbitrary meshes.
fn double bvh_pair_closest_points(
	collision::TriBVH* bvh_a,
	collision::TriBVH* bvh_b,
	Vec3d* out_pa,
	Vec3d* out_pb
) @local
{
	if (bvh_a == null || bvh_b == null || bvh_a.nodes.len() == 0 || bvh_b.nodes.len() == 0)
	{
		return double::max;
	}

	collision::BvhNode* nodes_a = bvh_a.nodes.entries;
	collision::BvhNode* nodes_b = bvh_b.nodes.entries;

	List {BvhNodePair} stack;
	stack.tinit(128);
	stack.push({ 0, 0, aabb_aabb_dist_sq(nodes_a[0].aabb, nodes_b[0].aabb) });

	double best_sq = double::max;
	Vec3d best_pa;
	Vec3d best_pb;

	while (stack.len() > 0)
	{
		BvhNodePair pair = stack.pop()!!;
		if (pair.bound_sq >= best_sq) continue;

		collision::BvhNode* a = &nodes_a[pair.na];
		collision::BvhNode* b = &nodes_b[pair.nb];

		if (a.is_leaf() && b.is_leaf())
		{
			for (uint i = 0; i < a.count; i++)
			{
				collision::TriangleVerts ta = bvh_a.leaf_tri(a, i);
				for (uint j = 0; j < b.count; j++)
				{
					collision::TriangleVerts tb = bvh_b.leaf_tri(b, j);
					Vec3d pa;
					Vec3d pb;
					double d = tri_tri_closest_points(ta, tb, &pa, &pb);
					double dsq = d * d;
					if (dsq < best_sq)
					{
						best_sq = dsq;
						best_pa = pa;
						best_pb = pb;
						if (best_sq <= 1e-18)
						{
							*out_pa = best_pa;
							*out_pb = best_pb;
							return 0.0;
						}
					}
				}
			}
			continue;
		}

		bool split_a = !a.is_leaf() && (b.is_leaf() || aabb_diag_sq(a.aabb) >= aabb_diag_sq(b.aabb));
		if (split_a)
		{
			uint c0 = pair.na + 1;
			uint c1 = a.first;
			double d0 = aabb_aabb_dist_sq(nodes_a[c0].aabb, b.aabb);
			double d1 = aabb_aabb_dist_sq(nodes_a[c1].aabb, b.aabb);
			if (d0 <= d1)
			{
				if (d1 < best_sq) stack.push({ c1, pair.nb, d1 });
				if (d0 < best_sq) stack.push({ c0, pair.nb, d0 });
			}
			else
			{
				if (d0 < best_sq) stack.push({ c0, pair.nb, d0 });
				if (d1 < best_sq) stack.push({ c1, pair.nb, d1 });
			}
		}
		else
		{
			uint c0 = pair.nb + 1;
			uint c1 = b.first;
			double d0 = aabb_aabb_dist_sq(a.aabb, nodes_b[c0].aabb);
			double d1 = aabb_aabb_dist_sq(a.aabb, nodes_b[c1].aabb);
			if (d0 <= d1)
			{
				if (d1 < best_sq) stack.push({ pair.na, c1, d1 });
				if (d0 < best_sq) stack.push({ pair.na, c0, d0 });
			}
			else
			{
				if (d0 < best_sq) stack.push({ pair.na, c0, d0 });
				if (d1 < best_sq) stack.push({ pair.na, c1, d1 });
			}
		}
	}

	*out_pa = best_pa;
	*out_pb = best_pb;
	return best_sq < double::max ? math::sqrt(best_sq) : double::max;
}

fn bool tri_plane_interval(
	Vec3d[3] v,
	double[3] d,
	Vec3d dir,
	double* lo,
	double* hi,
	Vec3d* out_p_lo,
	Vec3d* out_p_hi
) @local
{
	double min_t = double::max;
	double max_t = -double::max;
	Vec3d p_lo = { 0.0, 0.0, 0.0 };
	Vec3d p_hi = { 0.0, 0.0, 0.0 };
	bool has_point = false;

	for (sz k = 0; k < 3; k++)
	{
		if (math::abs(d[k]) <= 1e-9)
		{
			double s = dir.dot(v[k]);
			if (s < min_t) { min_t = s; p_lo = v[k]; }
			if (s > max_t) { max_t = s; p_hi = v[k]; }
			has_point = true;
		}

		sz next = (k + 1) % 3;
		if ((d[k] < 0.0 && d[next] > 0.0) || (d[k] > 0.0 && d[next] < 0.0))
		{
			double frac = d[k] / (d[k] - d[next]);
			Vec3d p = v[k] + (v[next] - v[k]) * frac;
			double s = dir.dot(p);
			if (s < min_t) { min_t = s; p_lo = p; }
			if (s > max_t) { max_t = s; p_hi = p; }
			has_point = true;
		}
	}

	if (!has_point) return false;
	*lo = min_t;
	*hi = max_t;
	*out_p_lo = p_lo;
	*out_p_hi = p_hi;
	return true;
}

// Non-coplanar Moller line-interval test distinguishing flush boundary touch from transverse piercing.
fn TriPairHit tri_tri_pierce_test(collision::TriangleVerts ta, collision::TriangleVerts tb, double pen_eps) @local
{
	Vec3d[3] a = { kmath::vec3f_to_d(ta[0]), kmath::vec3f_to_d(ta[1]), kmath::vec3f_to_d(ta[2]) };
	Vec3d[3] b = { kmath::vec3f_to_d(tb[0]), kmath::vec3f_to_d(tb[1]), kmath::vec3f_to_d(tb[2]) };

	Vec3d n1 = kmath::vec3d_safe_norm((a[1] - a[0]).cross(a[2] - a[0]));
	Vec3d n2 = kmath::vec3d_safe_norm((b[1] - b[0]).cross(b[2] - b[0]));
	if (n1.dot(n1) < 0.5 || n2.dot(n2) < 0.5) return {};

	double[3] da = { n2.dot(a[0] - b[0]), n2.dot(a[1] - b[0]), n2.dot(a[2] - b[0]) };
	double min_da = math::min(da[0], math::min(da[1], da[2]));
	double max_da = math::max(da[0], math::max(da[1], da[2]));
	if (min_da > 1e-7 || max_da < -1e-7) return {};

	double[3] db = { n1.dot(b[0] - a[0]), n1.dot(b[1] - a[0]), n1.dot(b[2] - a[0]) };
	double min_db = math::min(db[0], math::min(db[1], db[2]));
	double max_db = math::max(db[0], math::max(db[1], db[2]));
	if (min_db > 1e-7 || max_db < -1e-7) return {};

	Vec3d dir = n1.cross(n2);
	double dir_len_sq = dir.dot(dir);
	if (dir_len_sq < 1e-12) return {};
	dir = dir / math::sqrt(dir_len_sq);

	double t1_lo = 0.0;
	double t1_hi = 0.0;
	double t2_lo = 0.0;
	double t2_hi = 0.0;
	Vec3d p1_lo;
	Vec3d p1_hi;
	Vec3d p2_lo;
	Vec3d p2_hi;
	if (!tri_plane_interval(a, da, dir, &t1_lo, &t1_hi, &p1_lo, &p1_hi)) return {};
	if (!tri_plane_interval(b, db, dir, &t2_lo, &t2_hi, &p2_lo, &p2_hi)) return {};

	double ov_lo = math::max(t1_lo, t2_lo);
	double ov_hi = math::min(t1_hi, t2_hi);
	if (ov_hi < ov_lo - 1e-7) return {};

	TriPairHit hit = { .touches = true };
	double d1_in = -min_da;
	double d1_out = max_da;
	double d2_in = -min_db;
	double d2_out = max_db;

	if (d1_in > 1e-6 && d1_out > 1e-6 && d2_in > 1e-6 && d2_out > 1e-6 && (ov_hi - ov_lo) > 1e-6)
	{
		double d1 = math::min(d1_in, d1_out);
		double d2 = math::min(d2_in, d2_out);
		double depth = math::min(d1, d2);
		if (depth > pen_eps)
		{
			Vec3d ov_p_lo = t1_lo >= t2_lo ? p1_lo : p2_lo;
			Vec3d ov_p_hi = t1_hi <= t2_hi ? p1_hi : p2_hi;
			hit.pierces = true;
			hit.pierce_depth = depth;
			hit.hit_pos = (ov_p_lo + ov_p_hi) * 0.5;
		}
	}

	return hit;
}

fn double aabb_point_dist_sq(collision::Aabb3 box, Vec3d p) @local @inline
{
	Aabb3d box_d = {
		.min = kmath::vec3f_to_d(box.min),
		.max = kmath::vec3f_to_d(box.max),
		.valid = true,
	};
	return box_d.point_dist_sq(p);
}

// Iterative nearer-child-first BVH query returning exact distance from `p` to the mesh surface.
fn double point_to_bvh_distance(Vec3d p, collision::TriBVH* bvh) @local
{
	if (bvh == null || bvh.nodes.len() == 0) return double::max;

	collision::BvhNode* nodes = bvh.nodes.entries;
	uint[collision::BVH_STACK_DEPTH] node_stack;
	double[collision::BVH_STACK_DEPTH] dist_stack;

	double best_sq = double::max;
	Vec3 pf = kmath::vec3d_to_f(p);

	node_stack[0] = 0;
	dist_stack[0] = aabb_point_dist_sq(nodes[0].aabb, p);
	sz stack_size = 1;

	while (stack_size > 0)
	{
		--stack_size;
		if (dist_stack[stack_size] >= best_sq) continue;
		collision::BvhNode* node = &nodes[node_stack[stack_size]];

		if (node.is_leaf())
		{
			for (uint i = 0; i < node.count; i++)
			{
				collision::TriangleVerts tri = bvh.leaf_tri(node, i);
				Vec3 cp = tri.closest_point(pf);
				Vec3d diff = p - kmath::vec3f_to_d(cp);
				double dsq = diff.dot(diff);
				if (dsq < best_sq) best_sq = dsq;
			}
			continue;
		}

		uint left = (uint)(node - nodes) + 1;
		uint right = node.first;
		double dl = aabb_point_dist_sq(nodes[left].aabb, p);
		double dr = aabb_point_dist_sq(nodes[right].aabb, p);

		if (dl <= dr)
		{
			if (dr < best_sq) { node_stack[stack_size] = right; dist_stack[stack_size++] = dr; }
			if (dl < best_sq) { node_stack[stack_size] = left; dist_stack[stack_size++] = dl; }
		}
		else
		{
			if (dl < best_sq) { node_stack[stack_size] = left; dist_stack[stack_size++] = dl; }
			if (dr < best_sq) { node_stack[stack_size] = right; dist_stack[stack_size++] = dr; }
		}
	}

	return best_sq < double::max ? math::sqrt(best_sq) : double::max;
}

fn bool ray_box_hits_d(collision::Aabb3 box, Vec3d orig, Vec3d inv_dir) @local @inline
{
	double tmin = 0.0;
	double tmax = double::max;
	double[3] bmin = { (double)box.min.x, (double)box.min.y, (double)box.min.z };
	double[3] bmax = { (double)box.max.x, (double)box.max.y, (double)box.max.z };

	for (sz i = 0; i < 3; i++)
	{
		double t1 = (bmin[i] - orig[i]) * inv_dir[i];
		double t2 = (bmax[i] - orig[i]) * inv_dir[i];
		if (t1 > t2)
		{
			double tmp = t1;
			t1 = t2;
			t2 = tmp;
		}
		if (t1 > tmin) tmin = t1;
		if (t2 < tmax) tmax = t2;
		if (tmin > tmax) return false;
	}
	return tmax >= 0.0;
}

// Signed ray-triangle crossing: `det = -dir.dot(e1 x e2)`, so `det < 0` exits a CCW solid (+1)
// and `det > 0` enters one (-1), letting overlapping merged solids stay strictly inside.
fn int ray_tri_winding_d(Vec3d orig, Vec3d dir, collision::TriangleVerts tri) @local @inline
{
	Vec3d v0 = kmath::vec3f_to_d(tri[0]);
	Vec3d v1 = kmath::vec3f_to_d(tri[1]);
	Vec3d v2 = kmath::vec3f_to_d(tri[2]);

	Vec3d e1 = v1 - v0;
	Vec3d e2 = v2 - v0;
	Vec3d h = dir.cross(e2);
	double det = e1.dot(h);
	if (math::abs(det) < 1e-12) return 0;

	double inv_det = 1.0 / det;
	Vec3d s = orig - v0;
	double u = inv_det * s.dot(h);
	if (u < 0.0 || u > 1.0) return 0;

	Vec3d q = s.cross(e1);
	double v = inv_det * dir.dot(q);
	if (v < 0.0 || u + v > 1.0) return 0;

	double t = inv_det * e2.dot(q);
	if (t <= 1e-9) return 0;
	return det < 0.0 ? 1 : -1;
}

fn int count_ray_winding(collision::TriBVH* bvh, Vec3d orig, Vec3d dir) @local
{
	if (bvh == null || bvh.nodes.len() == 0) return 0;

	Vec3d inv_dir = { 1.0 / dir.x, 1.0 / dir.y, 1.0 / dir.z };
	collision::BvhNode* nodes = bvh.nodes.entries;
	uint[collision::BVH_STACK_DEPTH] stack;
	if (!ray_box_hits_d(nodes[0].aabb, orig, inv_dir)) return 0;

	stack[0] = 0;
	sz stack_size = 1;
	int winding = 0;

	while (stack_size > 0)
	{
		collision::BvhNode* node = &nodes[stack[--stack_size]];
		if (node.is_leaf())
		{
			for (uint i = 0; i < node.count; i++)
			{
				winding += ray_tri_winding_d(orig, dir, bvh.leaf_tri(node, i));
			}
			continue;
		}

		uint left = (uint)(node - nodes) + 1;
		uint right = node.first;
		if (ray_box_hits_d(nodes[right].aabb, orig, inv_dir)) stack[stack_size++] = right;
		if (ray_box_hits_d(nodes[left].aabb, orig, inv_dir)) stack[stack_size++] = left;
	}

	return winding;
}

// 3-ray skewed majority winding number handles overlapping merged solids and hollow cavities.
fn bool point_inside_bvh(Vec3d p, collision::TriBVH* bvh) @local
{
	Vec3d[3] dirs = {
		kmath::vec3d_safe_norm({ 0.731043, 0.519281, 0.440423 }),
		kmath::vec3d_safe_norm({ -0.418271, 0.803119, -0.424321 }),
		kmath::vec3d_safe_norm({ 0.321947, -0.489123, -0.810622 }),
	};

	int inside_votes = 0;
	foreach (dir : dirs)
	{
		if (count_ray_winding(bvh, p, dir) > 0) inside_votes++;
	}
	return inside_votes >= 2;
}

// Probe sample points from `src` strictly inside watertight `dst` deeper than `pen_eps`.
fn ContainmentHit check_mesh_containment(
	collision::Mesh* src,
	bool src_solid,
	collision::Mesh* dst,
	Aabb3d overlap_box,
	double pen_eps
) @local
{
	if (dst.bvh == null || src.triangles.len() == 0) return {};

	ContainmentHit best;
	double nudge = math::min(pen_eps * 0.25, 1e-4);
	Vec3[] src_verts = src.vertices.array_view();
	sz tri_count = src.triangles.len();
	sz tri_stride = tri_count > 256 ? tri_count / 256 : 1;

	for (sz ti = 0; ti < tri_count; ti += tri_stride)
	{
		collision::Triangle tri = src.triangles[ti];
		if (!tri.in_range(src_verts.len)) continue;
		collision::TriangleVerts tv = tri.verts(src_verts);
		Vec3d v0 = kmath::vec3f_to_d(tv[0]);
		Vec3d v1 = kmath::vec3f_to_d(tv[1]);
		Vec3d v2 = kmath::vec3f_to_d(tv[2]);
		Vec3d n = kmath::vec3d_safe_norm((v1 - v0).cross(v2 - v0));
		if (n.dot(n) < 0.5) continue;

		Vec3d c = (v0 + v1 + v2) * (1.0 / 3.0);
		Vec3d probe = src_solid ? (c - n * nudge) : c;
		if (!overlap_box.contains_point(probe)) continue;
		if (src_solid && !point_inside_bvh(probe, src.bvh)) continue;
		if (!point_inside_bvh(probe, dst.bvh)) continue;

		double depth = point_to_bvh_distance(probe, dst.bvh);
		if (depth > pen_eps && depth > best.depth)
		{
			best = { .depth = depth, .pos = probe };
		}
	}

	// Also check vertices of `src` inside the overlap box (catches deep corner overlaps).
	sz vert_count = src_verts.len;
	sz vert_stride = vert_count > 256 ? vert_count / 256 : 1;
	for (sz vi = 0; vi < vert_count; vi += vert_stride)
	{
		Vec3d vp = kmath::vec3f_to_d(src_verts[vi]);
		if (!overlap_box.contains_point(vp)) continue;
		if (!point_inside_bvh(vp, dst.bvh)) continue;

		double depth = point_to_bvh_distance(vp, dst.bvh);
		if (depth > pen_eps && depth > best.depth)
		{
			best = { .depth = depth, .pos = vp };
		}
	}

	return best;
}

fn PairResult classify_pair(
	LintColMesh* lcm_a,
	MeshInvariants* inv_a,
	LintColMesh* lcm_b,
	MeshInvariants* inv_b,
	double contact_eps,
	double pen_eps,
	double near_gap_eps,
	double zfight_eps,
	bool[] textured_mats,
	SolidOccluder[] extra_occluders = {}
) @local
{
	collision::Mesh* mesh_a = &lcm_a.col;
	collision::Mesh* mesh_b = &lcm_b.col;
	if (mesh_a.bvh == null || mesh_b.bvh == null) return {};
	double broad_pad = math::max(near_gap_eps, zfight_eps) + 1e-5;
	if (!inv_a.bounds.overlaps_padded(inv_b.bounds, broad_pad)) return {};

	double min_dist = double::max;
	double max_pen = 0.0;
	Vec3d pen_pos;
	bool has_pen_pos = false;
	bool penetrating = false;
	ZFightStats zfight;

	Vec3[] verts_a = mesh_a.vertices.array_view();
	TriMeta[] metas_a = lcm_a.meta.array_view();
	TriMeta[] metas_b = lcm_b.meta.array_view();
	collision::TriBVH* solid_bvh_a = (inv_a.watertight && inv_a.volume > 1e-12) ? mesh_a.bvh : null;
	collision::TriBVH* solid_bvh_b = (inv_b.watertight && inv_b.volume > 1e-12) ? mesh_b.bvh : null;
	double min_query_pad = math::max(pen_eps, zfight_eps) + 1e-4;

	foreach (ti, tri_idx : mesh_a.triangles)
	{
		if (!tri_idx.in_range(verts_a.len)) continue;
		collision::TriangleVerts ta = tri_idx.verts(verts_a);
		Vec3d[3] a = { kmath::vec3f_to_d(ta[0]), kmath::vec3f_to_d(ta[1]), kmath::vec3f_to_d(ta[2]) };
		Vec3d n_a = kmath::vec3d_safe_norm((a[1] - a[0]).cross(a[2] - a[0]));
		bool valid_na = n_a.dot(n_a) >= 0.5;
		TriMeta ma = metas_a[ti];

		double query_pad = math::min(near_gap_eps, min_dist) + 1e-4;
		if (query_pad < min_query_pad) query_pad = min_query_pad;
		collision::Aabb3 query_box = ta.aabb().grow((float)query_pad);

		bool never = false;
		mesh_b.bvh.@walk_leaves(query_box, &never; collision::BvhNode* leaf)
		{
			for (uint k = 0; k < leaf.count; k++)
			{
				collision::TriangleVerts tb = mesh_b.bvh.leaf_tri(leaf, k);
				if (!tb.overlaps_aabb(query_box)) continue;

				TriPairHit hit = tri_tri_pierce_test(ta, tb, pen_eps);
				if (hit.touches)
				{
					min_dist = 0.0;
					if (hit.pierces)
					{
						penetrating = true;
						if (hit.pierce_depth > max_pen)
						{
							max_pen = hit.pierce_depth;
							pen_pos = hit.hit_pos;
							has_pen_pos = true;
						}
					}
				}
				else if (min_dist > 0.0)
				{
					double d = tri_tri_distance(ta, tb);
					if (d < min_dist) min_dist = d;
				}

				if (valid_na)
				{
					sz tj = (sz)mesh_b.bvh.order[leaf.first + k];
					TriMeta mb = metas_b[tj];
					ZFightHit zf = tri_tri_zfight(a, n_a, ma.double_sided, tb, mb.double_sided, zfight_eps);
					if (zf.hit
						&& !zfight_occluded(zf.sample_pos, n_a, ma.double_sided || mb.double_sided, contact_eps, solid_bvh_a, solid_bvh_b, extra_occluders))
					{
						bool diff_mat = ma.mat != mb.mat;
						bool uv_col = !diff_mat && zfight_uv_or_col_mismatch(a, &ma, tb, &mb, zf, textured_mats);
						zfight.record(zf, diff_mat, uv_col, ma.mat, mb.mat);
					}
				}
			}
		};
	}

	// Containment & flush-side overlap check when AABBs overlap strictly deeper than `pen_eps`.
	Aabb3d overlap = {
		.min = {
			math::max(inv_a.bounds.min.x, inv_b.bounds.min.x),
			math::max(inv_a.bounds.min.y, inv_b.bounds.min.y),
			math::max(inv_a.bounds.min.z, inv_b.bounds.min.z),
		},
		.max = {
			math::min(inv_a.bounds.max.x, inv_b.bounds.max.x),
			math::min(inv_a.bounds.max.y, inv_b.bounds.max.y),
			math::min(inv_a.bounds.max.z, inv_b.bounds.max.z),
		},
		.valid = true,
	};

	Vec3d ov_size = overlap.max - overlap.min;
	if (!penetrating && ov_size.x > pen_eps && ov_size.y > pen_eps && ov_size.z > pen_eps)
	{
		bool solid_a = inv_a.watertight && inv_a.volume > 1e-12;
		bool solid_b = inv_b.watertight && inv_b.volume > 1e-12;

		if (solid_b)
		{
			ContainmentHit ch = check_mesh_containment(mesh_a, solid_a, mesh_b, overlap, pen_eps);
			if (ch.depth > pen_eps)
			{
				penetrating = true;
				if (ch.depth > max_pen)
				{
					max_pen = ch.depth;
					pen_pos = ch.pos;
					has_pen_pos = true;
				}
			}
		}
		if (solid_a)
		{
			ContainmentHit ch = check_mesh_containment(mesh_b, solid_b, mesh_a, overlap, pen_eps);
			if (ch.depth > pen_eps)
			{
				penetrating = true;
				if (ch.depth > max_pen)
				{
					max_pen = ch.depth;
					pen_pos = ch.pos;
					has_pen_pos = true;
				}
			}
		}
		if (!penetrating && solid_a && solid_b)
		{
			Vec3d mid = overlap.center();
			if (point_inside_bvh(mid, mesh_a.bvh) && point_inside_bvh(mid, mesh_b.bvh))
			{
				double da = point_to_bvh_distance(mid, mesh_a.bvh);
				double db = point_to_bvh_distance(mid, mesh_b.bvh);
				double depth = math::min(da, db);
				if (depth > pen_eps)
				{
					penetrating = true;
					max_pen = depth;
					pen_pos = mid;
					has_pen_pos = true;
				}
			}
		}
	}

	if (penetrating)
	{
		return {
			.related = true,
			.kind = INTERSECTING,
			.distance = 0.0,
			.penetration = max_pen,
			.contact_pos = pen_pos,
			.has_contact_pos = has_pen_pos,
			.zfight = zfight,
		};
	}
	if (min_dist <= contact_eps)
	{
		return { .related = true, .kind = CONTACT, .distance = min_dist, .penetration = 0.0, .zfight = zfight };
	}
	if (min_dist <= near_gap_eps)
	{
		return { .related = true, .kind = NEAR_GAP, .distance = min_dist, .penetration = 0.0, .zfight = zfight };
	}
	return { .zfight = zfight };
}

fn bool lint_loop_in_bounds(uint[] loop, sz vcount) @local @inline
{
	foreach (vi : loop)
	{
		if ((sz)vi >= vcount) return false;
	}
	return true;
}

// Build a world-space `LintColMesh` with per-triangle face/material metadata for BVH & z-fighting checks.
fn LintColMesh build_world_collision_mesh(Scene* scene, PolyMesh* mesh, Allocator allocator) @local
{
	LintColMesh out;
	sz est_tris = mesh.tri_count();
	out.col.init(allocator, mesh.verts.len(), est_tris);
	out.meta.init(allocator, est_tris);

	foreach (v : mesh.verts) out.col.vertices.push(kmath::vec3d_to_f(v));

	sz vcount = mesh.verts.len();
	bool mesh_has_uvs = mesh.uvs.len() > 0 && mesh.uvs.len() == mesh.face_verts.len();
	bool mesh_has_tint = mesh.vcolor_mode == TINT && mesh.vcolors.len() == vcount;
	@pool()
	{
		sz max_face_tris = 0;
		foreach (f : mesh.faces)
		{
			if (f.count >= 3 && f.count - 2 > max_face_tris) max_face_tris = f.count - 2;
		}
		sz[3][] face_tris = max_face_tris > 0 ? alloc::new_array(tmem, sz[3], max_face_tris) : {};
		Vec3d[] vert_slice = mesh.verts.array_view();

		for (sz fi = 0; fi < mesh.faces.len(); fi++)
		{
			Face f = mesh.faces[fi];
			if (f.count < 3) continue;
			MatId mid = (sz)f.material < scene.materials.len() ? f.material : (MatId)0;
			TriMeta base_tm = {
				.face_idx = fi,
				.mat = mid,
				.double_sided = scene.material_of(mid).double_sided,
			};
			uint[] loop = mesh.face_indices(fi);
			if (!lint_loop_in_bounds(loop, vcount))
			{
				uint v0 = loop[0];
				if ((sz)v0 >= vcount) continue;
				for (sz k = 1; k + 1 < f.count; k++)
				{
					uint v1 = loop[k];
					uint v2 = loop[k + 1];
					if ((sz)v1 >= vcount || (sz)v2 >= vcount) continue;
					if (v0 == v1 || v1 == v2 || v2 == v0) continue;
					TriMeta tm = base_tm;
					if (mesh_has_uvs && f.start + k + 1 < mesh.uvs.len())
					{
						tm.has_uv = true;
						tm.uv = { mesh.uvs[f.start], mesh.uvs[f.start + k], mesh.uvs[f.start + k + 1] };
					}
					if (mesh_has_tint)
					{
						tm.has_vcol = true;
						Vec4f c0 = mesh.vcolors[(sz)v0];
						Vec4f c1 = mesh.vcolors[(sz)v1];
						Vec4f c2 = mesh.vcolors[(sz)v2];
						tm.vcol = { { c0.x, c0.y, c0.z }, { c1.x, c1.y, c1.z }, { c2.x, c2.y, c2.z } };
					}
					out.col.triangles.push({ v0, v1, v2 });
					out.meta.push(tm);
				}
				continue;
			}
			sz n_tris = triangulate_face_corners(vert_slice, loop, { 0, 0, 0 }, face_tris);
			for (sz ti = 0; ti < n_tris; ti++)
			{
				sz c0_idx = face_tris[ti][0];
				sz c1_idx = face_tris[ti][1];
				sz c2_idx = face_tris[ti][2];
				uint v0 = loop[c0_idx];
				uint v1 = loop[c1_idx];
				uint v2 = loop[c2_idx];
				if (v0 == v1 || v1 == v2 || v2 == v0) continue;
				TriMeta tm = base_tm;
				if (mesh_has_uvs)
				{
					tm.has_uv = true;
					tm.uv = { mesh.uvs[f.start + c0_idx], mesh.uvs[f.start + c1_idx], mesh.uvs[f.start + c2_idx] };
				}
				if (mesh_has_tint)
				{
					tm.has_vcol = true;
					Vec4f c0 = mesh.vcolors[(sz)v0];
					Vec4f c1 = mesh.vcolors[(sz)v1];
					Vec4f c2 = mesh.vcolors[(sz)v2];
					tm.vcol = { { c0.x, c0.y, c0.z }, { c1.x, c1.y, c1.z }, { c2.x, c2.y, c2.z } };
				}
				out.col.triangles.push({ v0, v1, v2 });
				out.meta.push(tm);
			}
		}
	};

	if (out.col.vertices.len() > 0) out.col.aabb = out.col.get_aabb();
	if (out.col.triangles.len() > 0) out.col.build_bvh();
	return out;
}

fn bool mesh_has_tiled_uvs(PolyMesh* mesh) @local
{
	foreach (uv : mesh.uvs)
	{
		if (uv.x < -0.02f || uv.x > 1.02f || uv.y < -0.02f || uv.y > 1.02f) return true;
	}
	return false;
}

fn double compute_uv_coverage(PolyMesh* mesh) @local => @pool()
{
	if (mesh.uvs.len() == 0 || mesh.uvs.len() != mesh.face_verts.len()) return 0.0;
	sz max_face_tris = 0;
	foreach (f : mesh.faces)
	{
		if (f.count >= 3 && f.count - 2 > max_face_tris) max_face_tris = f.count - 2;
	}
	sz[3][] face_tris = max_face_tris > 0 ? alloc::new_array(tmem, sz[3], max_face_tris) : {};
	Vec3d[] vert_slice = mesh.verts.array_view();
	sz vcount = vert_slice.len;
	double total = 0.0;

	for (sz fi = 0; fi < mesh.faces.len(); fi++)
	{
		Face f = mesh.faces[fi];
		if (f.count < 3) continue;
		uint[] loop = mesh.face_indices(fi);
		if (!lint_loop_in_bounds(loop, vcount)) continue;
		sz n_tris = triangulate_face_corners(vert_slice, loop, { 0, 0, 0 }, face_tris);
		for (sz ti = 0; ti < n_tris; ti++)
		{
			sz[3] t = face_tris[ti];
			Vec2f u0 = mesh.uvs[f.start + t[0]];
			Vec2f u1 = mesh.uvs[f.start + t[1]];
			Vec2f u2 = mesh.uvs[f.start + t[2]];
			double e1x = (double)(u1.x - u0.x);
			double e1y = (double)(u1.y - u0.y);
			double e2x = (double)(u2.x - u0.x);
			double e2y = (double)(u2.y - u0.y);
			total += 0.5 * math::abs(e1x * e2y - e1y * e2x);
		}
	}
	return total;
}

fn void push_issue(
	SceneLintReport* report,
	String part,
	String other_part,
	String code,
	String severity,
	String message
) @local
{
	Allocator a = report.allocator;
	report.issues.push({
		.part = part.len > 0 ? part.copy(a) : "",
		.other_part = other_part.len > 0 ? other_part.copy(a) : "",
		.code = code.copy(a),
		.severity = severity.copy(a),
		.message = message.copy(a),
	});
}

// HDR emissive saturation thresholds: catches colors whose primary channel clips under ACES
// while secondary channels lift enough to visibly shift hue or wash out toward pastel/white.
const float EMISSIVE_HDR_MIN_LINEAR @local = 1.5f;
const double EMISSIVE_HUE_MIN_SAT @local = 0.35;
const double EMISSIVE_HUE_SHIFT_DEG @local = 8.0;
const double EMISSIVE_WASHOUT_MIN_SAT @local = 0.50;
const double EMISSIVE_WASHOUT_DROP @local = 0.25;

struct HueSat @local
{
	double hue; // degrees in [0, 360)
	double sat; // HSV saturation in [0, 1]
}

// Same Narkowicz ACES filmic curve used by `src/preview/render.c3`.
fn float aces_channel(float x) @local @inline
{
	if (x <= 0.0f) return 0.0f;
	if (x >= 1e6f) return 1.0f;
	float num = x * (2.51f * x + 0.03f);
	float den = x * (2.43f * x + 0.59f) + 0.14f;
	return math::clamp(num / den, 0.0f, 1.0f);
}

fn HueSat rgb_to_hue_sat(Vec3f rgb) @local
{
	double r = (double)math::clamp(rgb.x, 0.0f, 1.0f);
	double g = (double)math::clamp(rgb.y, 0.0f, 1.0f);
	double b = (double)math::clamp(rgb.z, 0.0f, 1.0f);
	double hi = math::max(r, math::max(g, b));
	double lo = math::min(r, math::min(g, b));
	double delta = hi - lo;
	if (hi <= 1e-9 || delta <= 1e-9) return { .hue = 0.0, .sat = 0.0 };

	double h;
	if (hi == r)
	{
		h = 60.0 * ((g - b) / delta);
	}
	else if (hi == g)
	{
		h = 60.0 * ((b - r) / delta + 2.0);
	}
	else
	{
		h = 60.0 * ((r - g) / delta + 4.0);
	}
	if (h < 0.0) h += 360.0;
	if (h >= 360.0) h -= 360.0;
	return { .hue = h, .sat = delta / hi };
}

fn void check_emissive_saturation(SceneLintReport* report, String part_name, MaterialDef mat) @local
{
	if (!math::is_finite(mat.emissive_strength) || mat.emissive_strength <= 0.0f) return;
	if (!math::is_finite(mat.emissive.x) || !math::is_finite(mat.emissive.y) || !math::is_finite(mat.emissive.z)) return;

	Vec3f lin = (Vec3f){
		kmath::srgb_to_linear(mat.emissive.x),
		kmath::srgb_to_linear(mat.emissive.y),
		kmath::srgb_to_linear(mat.emissive.z),
	} * mat.emissive_strength;
	float max_lin = math::max(lin.x, math::max(lin.y, lin.z));
	if (!math::is_finite(max_lin) || max_lin <= EMISSIVE_HDR_MIN_LINEAR) return;

	Vec3f out_srgb = {
		kmath::linear_to_srgb(aces_channel(lin.x)),
		kmath::linear_to_srgb(aces_channel(lin.y)),
		kmath::linear_to_srgb(aces_channel(lin.z)),
	};

	HueSat hs_in = rgb_to_hue_sat(mat.emissive);
	HueSat hs_out = rgb_to_hue_sat(out_srgb);
	double raw_dh = math::abs(hs_out.hue - hs_in.hue);
	double dh = hs_out.sat > 1e-6 ? math::min(raw_dh, 360.0 - raw_dh) : 0.0;
	double ds = hs_in.sat - hs_out.sat;

	bool hue_shift = hs_in.sat >= EMISSIVE_HUE_MIN_SAT && dh >= EMISSIVE_HUE_SHIFT_DEG;
	bool washout = hs_in.sat >= EMISSIVE_WASHOUT_MIN_SAT && ds >= EMISSIVE_WASHOUT_DROP;
	if (!hue_shift && !washout) return;

	double desat_pct = math::max(0.0, ds) * 100.0;
	String msg = string::tformat(
		"Material '%s' HDR emissive (peak linear %.2f) shifts hue by %.0f deg / desaturates %.0f%% under ACES tonemapping; lower emissive_strength or zero secondary channels to preserve color",
		mat.name,
		(double)max_lin,
		dh,
		desat_pct
	);
	push_issue(report, part_name, "", "emissive_saturation", "info", msg);
}

fn bool lint_name_matches_filter(String name, String filter) @local @inline
{
	if (filter.len == 0) return true;
	if (name == filter) return true;
	return name.len > filter.len && name.starts_with(filter) && name[filter.len] == '/';
}

struct ProtoLintTarget @local
{
	bool used;
	bool queued;
	String set_path;
	bool matched_filter;
}

fn void lint_register_proto_ref(
	ProtoLintTarget[] targets,
	List {ProtoId}* queue,
	ProtoId pid,
	String set_path,
	String part_filter
) @local
{
	if (pid == INVALID_PROTO || (ulong)pid >= (ulong)targets.len) return;
	bool matches = part_filter.len > 0 && lint_name_matches_filter(set_path, part_filter);
	ProtoLintTarget* t = &targets[(sz)pid];
	if (!t.used)
	{
		t.used = true;
		t.set_path = set_path.copy(mem);
		t.matched_filter = matches;
		if (!t.queued)
		{
			t.queued = true;
			queue.push(pid);
		}
	}
	else if (matches && !t.matched_filter)
	{
		if (t.set_path.len > 0) alloc::free(mem, t.set_path);
		t.set_path = set_path.copy(mem);
		t.matched_filter = true;
	}
}

fn void lint_collect_mesh(
	Scene* scene,
	SceneLintReport* report,
	sz scene_index,
	String display_name,
	PolyMesh* mesh_ptr,
	double contact_eps,
	bool[] scene_mat_used,
	bool[] part_mat_used,
	double* total_area,
	List {LintColMesh}* col_meshes,
	List {PolyMesh*}* part_meshes,
	List {int}* part_domains,
	int domain_id,
	Allocator allocator
) @local
{
	if (mesh_ptr == null || mesh_ptr.is_empty()) return;
	MeshInvariants inv = check_invariants(mesh_ptr);
	foreach (&slot : part_mat_used) *slot = false;
	sz mat_count = 0;
	foreach (f : mesh_ptr.faces)
	{
		if (f.count < 3) continue;
		sz mid = (sz)f.material < scene.materials.len() ? (sz)f.material : 0;
		if (!part_mat_used[mid])
		{
			part_mat_used[mid] = true;
			mat_count++;
		}
		if (!scene_mat_used[mid])
		{
			scene_mat_used[mid] = true;
			report.unique_materials++;
		}
	}

	bool has_uvs = mesh_ptr.uvs.len() > 0 && mesh_ptr.uvs.len() == mesh_ptr.face_verts.len();
	double uv_cov = has_uvs ? compute_uv_coverage(mesh_ptr) : 0.0;
	double texel_hint = (has_uvs && inv.surface_area > 0.0) ? math::sqrt(uv_cov / inv.surface_area) : 0.0;
	bool grounded = inv.bounds.valid && inv.bounds.min.y <= contact_eps && inv.bounds.max.y >= -contact_eps;

	report.parts.push({
		.scene_index = scene_index,
		.name = display_name.copy(allocator),
		.inv = inv,
		.pivot = mesh_ptr.pivot,
		.material_count = mat_count,
		.has_uvs = has_uvs,
		.uv_coverage = uv_cov,
		.texel_density_hint = texel_hint,
		.grounded = grounded,
		.supported = grounded,
		.collider = mesh_ptr.collider,
	});
	part_meshes.push(mesh_ptr);
	part_domains.push(domain_id);

	report.total_parts++;
	report.total_tris += inv.tris;
	*total_area += inv.surface_area;
	report.total_verts += inv.verts;
	report.draw_calls += mat_count;

	// Never build a BVH over non-finite coordinates.
	if (inv.nan_verts == 0 && mesh_ptr.verts.len() > 0 && mesh_ptr.faces.len() > 0)
	{
		col_meshes.push(build_world_collision_mesh(scene, mesh_ptr, mem));
	}
	else
	{
		LintColMesh empty_col;
		col_meshes.push(empty_col);
	}
}

fn void lint_collect_group(
	Scene* scene,
	SceneLintReport* report,
	String prefix,
	SceneGroup* grp,
	Mat4d parent_xform,
	double contact_eps,
	bool[] scene_mat_used,
	bool[] part_mat_used,
	double* total_area,
	List {LintColMesh}* col_meshes,
	List {PolyMesh*}* part_meshes,
	List {int}* part_domains,
	int domain_id,
	List {PolyMesh*}* owned_world_meshes,
	ProtoLintTarget[] proto_targets,
	List {ProtoId}* proto_queue,
	String part_filter,
	Allocator allocator
) @local
{
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	bool has_xform = !cur.is_identity();
	foreach (&c : grp.children)
	{
		@pool()
		{
			String child_path = string::tformat("%s/%s", prefix, c.name);
			switch (c.kind)
			{
				case MESH:
					if (c.mesh.is_empty()) continue;
					PolyMesh* mptr = &c.mesh;
					if (has_xform)
					{
						PolyMesh* world_m = alloc::new(mem, PolyMesh);
						*world_m = c.mesh.clone(mem);
						world_m.transform(cur);
						owned_world_meshes.push(world_m);
						mptr = world_m;
					}
					lint_collect_mesh(
						scene,
						report,
						-1,
						child_path,
						mptr,
						contact_eps,
						scene_mat_used,
						part_mat_used,
						total_area,
						col_meshes,
						part_meshes,
						part_domains,
						domain_id,
						allocator
					);
				case GROUP:
					if (c.group != null)
					{
						lint_collect_group(
							scene,
							report,
							child_path,
							c.group,
							cur,
							contact_eps,
							scene_mat_used,
							part_mat_used,
							total_area,
							col_meshes,
							part_meshes,
							part_domains,
							domain_id,
							owned_world_meshes,
							proto_targets,
							proto_queue,
							part_filter,
							allocator
						);
					}
				case INSTANCES:
					if (c.inst != null && c.inst.transforms.len() > 0)
					{
						lint_register_proto_ref(proto_targets, proto_queue, c.inst.proto_id, child_path, part_filter);
					}
				case LIGHT:
				case CAMERA:
				case SOCKET:
					break;
			}
		};
	}
}

struct WorldInstancePlacement @local
{
	ProtoId proto_id;
	Mat4d world_xform;
}

fn void collect_world_instance_placements_group(
	SceneGroup* grp,
	Mat4d parent_xform,
	List {WorldInstancePlacement}* out) @local
{
	if (grp == null) return;
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case GROUP:
				if (c.group != null) collect_world_instance_placements_group(c.group, cur, out);
			case INSTANCES:
				if (c.inst == null || c.inst.transforms.len() == 0) continue;
				Mat4d set_xform = cur.mul(c.inst.local_matrix());
				foreach (&tr : c.inst.transforms)
				{
					out.push({
						.proto_id = c.inst.proto_id,
						.world_xform = set_xform.mul(tr.local_matrix()),
					});
				}
			case MESH:
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn Aabb3d transform_aabb(Aabb3d box, Mat4d xform) @local
{
	if (!box.valid) return {};
	Vec3d[8] corners = {
		{ box.min.x, box.min.y, box.min.z },
		{ box.max.x, box.min.y, box.min.z },
		{ box.min.x, box.max.y, box.min.z },
		{ box.max.x, box.max.y, box.min.z },
		{ box.min.x, box.min.y, box.max.z },
		{ box.max.x, box.min.y, box.max.z },
		{ box.min.x, box.max.y, box.max.z },
		{ box.max.x, box.max.y, box.max.z },
	};
	Aabb3d out;
	foreach (c : corners) out.expand(xform.mul_point(c));
	return out;
}

// Seed ground support on domain-0 parts that contact or seat onto grounded GPU instances
// (e.g., chassis resting on instanced wheels), then callers run BFS to propagate upward.
fn void propagate_instanced_ground_support(
	Scene* scene,
	SceneLintReport* report,
	List {LintColMesh}* col_meshes,
	int[] part_domains,
	List {sz}* queue,
	bool[] domain_any_grounded,
	double contact_eps,
	double pen_eps) @local
{
	if (scene == null || scene.prototypes.len() == 0) return;

	sz vis_count = report.parts.len();
	bool any_unsupported_dom0 = false;
	for (sz i = 0; i < vis_count; i++)
	{
		if (part_domains[i] == 0 && !report.parts[i].supported && report.parts[i].inv.bounds.valid)
		{
			any_unsupported_dom0 = true;
			break;
		}
	}
	if (!any_unsupported_dom0) return;

	List {WorldInstancePlacement} placements;
	placements.tinit();
	Mat4d ident = kmath::mat4d_identity();
	foreach (&ni : scene.instances)
	{
		if (ni.hidden || ni.inst.transforms.len() == 0) continue;
		Mat4d set_xform = ni.inst.local_matrix();
		foreach (&tr : ni.inst.transforms)
		{
			placements.push({
				.proto_id = ni.inst.proto_id,
				.world_xform = set_xform.mul(tr.local_matrix()),
			});
		}
	}
	foreach (&grp : scene.groups)
	{
		if (grp.hidden) continue;
		collect_world_instance_placements_group(&grp.group, ident, &placements);
	}
	if (placements.len() == 0) return;

	sz pcount = scene.prototypes.len();
	PolyMesh[] proto_meshes = alloc::new_array(mem, PolyMesh, pcount);
	bool[] proto_ready = alloc::new_array(tmem, bool, pcount);
	Aabb3d[] proto_bounds = alloc::new_array(tmem, Aabb3d, pcount);
	defer
	{
		for (sz pi = 0; pi < pcount; pi++)
		{
			if (proto_ready[pi]) proto_meshes[pi].free();
		}
		alloc::free(mem, proto_meshes);
	}

	double pad = contact_eps + 1e-4;
	foreach (&pl : placements)
	{
		if (pl.proto_id == INVALID_PROTO || (ulong)pl.proto_id >= (ulong)pcount) continue;
		sz pi = (sz)pl.proto_id;
		if (!proto_ready[pi])
		{
			ScenePrototype* pr = scene.prototypes.get_ref(pi);
			PolyMesh local_m;
			local_m.init(mem);
			switch (pr.kind)
			{
				case EXTERNAL:
					local_m.free();
					continue;
				case MESH:
					if (!pr.mesh.is_empty()) local_m.append(&pr.mesh);
				case GROUP:
					collect_group_world_meshes(&pr.group, ident, &local_m);
			}
			if (local_m.is_empty())
			{
				local_m.free();
				continue;
			}
			proto_meshes[pi] = local_m;
			proto_bounds[pi] = local_m.aabb();
			proto_ready[pi] = true;
		}

		Aabb3d inst_box = transform_aabb(proto_bounds[pi], pl.world_xform);
		if (!inst_box.valid || inst_box.min.y > contact_eps || inst_box.max.y < -contact_eps) continue;
		domain_any_grounded[0] = true;

		bool built_col = false;
		PolyMesh world_inst;
		LintColMesh inst_col;
		MeshInvariants inst_inv;
		defer if (built_col)
		{
			inst_col.free();
			world_inst.free();
		}

		for (sz i = 0; i < vis_count; i++)
		{
			if (part_domains[i] != 0 || report.parts[i].supported) continue;
			MeshInvariants* inv_i = &report.parts.get_ref(i).inv;
			if (!inv_i.bounds.valid || !inv_i.bounds.overlaps_padded(inst_box, pad)) continue;

			if (!built_col)
			{
				world_inst = proto_meshes[pi].clone(mem);
				world_inst.transform(pl.world_xform);
				inst_inv = check_invariants(&world_inst);
				inst_col = build_world_collision_mesh(scene, &world_inst, mem);
				built_col = true;
			}

			PairResult pr = classify_pair(
				col_meshes.get_ref(i),
				inv_i,
				&inst_col,
				&inst_inv,
				contact_eps,
				pen_eps,
				contact_eps,
				DEFAULT_ZFIGHT_EPS,
				{}
			);
			if (pr.related && (pr.kind == CONTACT || pr.kind == INTERSECTING))
			{
				report.parts.get_ref(i).supported = true;
				queue.push(i);
			}
		}
	}
}

// Classify nearby visible pairs within the same coordinate domain, record relations, and
// propagate ground support via BFS. Must run inside an active `@pool()`.
fn void solve_assembly_support(
	Scene* scene,
	SceneLintReport* report,
	List {LintColMesh}* col_meshes,
	int[] part_domains,
	double contact_eps,
	double pen_eps,
	double near_gap_eps,
	double zfight_eps,
	bool[] textured_mats,
	List {PairZFight}* pair_zfights,
	sz[] domain_vis_count,
	bool[] domain_any_grounded,
	Allocator allocator
) @local
{
	sz vis_count = report.parts.len();
	List {sz}[] adj = alloc::new_array(tmem, List {sz}, vis_count);
	for (sz i = 0; i < vis_count; i++) adj[i].tinit();

	List {SolidOccluder} extra_occ;
	extra_occ.tinit();

	for (sz i = 0; i < vis_count; i++)
	{
		MeshInvariants* inv_i = &report.parts.get_ref(i).inv;
		for (sz j = i + 1; j < vis_count; j++)
		{
			// Only compare parts living in the same coordinate frame (world=0 or same GROUP prototype).
			if (part_domains[i] != part_domains[j]) continue;

			MeshInvariants* inv_j = &report.parts.get_ref(j).inv;
			extra_occ.clear();
			double broad_pad = math::max(near_gap_eps, zfight_eps) + 1e-5;
			if (inv_i.bounds.overlaps_padded(inv_j.bounds, broad_pad))
			{
				for (sz k = 0; k < vis_count; k++)
				{
					if (k == i || k == j || part_domains[k] != part_domains[i]) continue;
					MeshInvariants* inv_k = &report.parts.get_ref(k).inv;
					collision::TriBVH* bvh_k = col_meshes.get_ref(k).col.bvh;
					if (!inv_k.watertight || inv_k.volume <= 1e-12 || bvh_k == null) continue;
					if (inv_k.bounds.overlaps_padded(inv_i.bounds, 0.01) && inv_k.bounds.overlaps_padded(inv_j.bounds, 0.01))
					{
						extra_occ.push({ .bounds = inv_k.bounds, .bvh = bvh_k });
					}
				}
			}

			PairResult pr = classify_pair(
				col_meshes.get_ref(i),
				inv_i,
				col_meshes.get_ref(j),
				inv_j,
				contact_eps,
				pen_eps,
				near_gap_eps,
				zfight_eps,
				textured_mats,
				extra_occ.array_view()
			);
			if (pr.zfight.pairs > 0)
			{
				pair_zfights.push({ .part_a_idx = i, .part_b_idx = j, .stats = pr.zfight });
			}
			if (!pr.related) continue;

			report.relations.push({
				.part_a = report.parts[i].name.copy(allocator),
				.part_b = report.parts[j].name.copy(allocator),
				.kind = pr.kind,
				.distance = pr.distance,
				.penetration = pr.penetration,
				.contact_pos = pr.contact_pos,
				.has_contact_pos = pr.has_contact_pos,
			});

			if (pr.kind == CONTACT || pr.kind == INTERSECTING)
			{
				adj[i].push(j);
				adj[j].push(i);
			}
		}
	}

	List {sz} queue;
	queue.tinit(vis_count);
	for (sz i = 0; i < vis_count; i++)
	{
		int dom = part_domains[i];
		domain_vis_count[dom]++;
		if (report.parts[i].grounded)
		{
			domain_any_grounded[dom] = true;
			queue.push(i);
		}
	}

	sz head = 0;
	while (head < queue.len())
	{
		sz u = queue[head++];
		foreach (v : adj[u])
		{
			if (report.parts[v].supported) continue;
			report.parts.get_ref(v).supported = true;
			queue.push(v);
		}
	}

	// Propagate ground support from grounded GPU instances into domain-0 assemblies (e.g., wheels -> chassis -> lightbar).
	sz inst_head = queue.len();
	propagate_instanced_ground_support(
		scene, report, col_meshes, part_domains, &queue, domain_any_grounded, contact_eps, pen_eps);
	while (inst_head < queue.len())
	{
		sz u = queue[inst_head++];
		foreach (v : adj[u])
		{
			if (report.parts[v].supported) continue;
			report.parts.get_ref(v).supported = true;
			queue.push(v);
		}
	}
}

fn String zfight_mat_tag(Scene* scene, ZFightCluster* c) @local
{
	if (scene == null || !c.diff_mat) return "";
	MatId lo = c.mat_a < c.mat_b ? c.mat_a : c.mat_b;
	MatId hi = c.mat_a < c.mat_b ? c.mat_b : c.mat_a;
	String a = scene.material_of(lo).name;
	String b = scene.material_of(hi).name;
	if (a.len == 0 && b.len == 0) return "";
	return string::tformat(" [%s/%s]", a.len > 0 ? a : "mat", b.len > 0 ? b : "mat");
}

// Cross-material or UV/tint-mismatched coplanar overlaps flicker visibly (warning); identical flush joints are info.
fn String zfight_severity(ZFightStats st) @local @inline => (st.diff_mat_pairs > 0 || st.uv_or_col_pairs > 0) ? "warning" : "info";

// Format a concise human-readable z-fighting diagnostic. Must run inside an active `@pool()`.
fn String format_zfight_msg(Scene* scene, String subject, ZFightStats st) @local
{
	ZFightCluster[ZFIGHT_MAX_CLUSTERS] sorted = st.clusters;
	sz count = st.cluster_count;
	for (sz i = 1; i < count; i++)
	{
		ZFightCluster key = sorted[i];
		sz j = i;
		while (j > 0 && sorted[j - 1].area < key.area)
		{
			sorted[j] = sorted[j - 1];
			j--;
		}
		sorted[j] = key;
	}

	Vec3d primary_pos = count > 0 ? sorted[0].pos : st.sample_pos;
	String primary_mat = count > 0 ? zfight_mat_tag(scene, &sorted[0]) : "";
	DString extra;
	extra.tinit(128);
	if (count > 1)
	{
		extra.append_string("; other clusters: ");
		for (sz i = 1; i < count; i++)
		{
			if (i > 1) extra.append_string(", ");
			extra.appendf("(%.2f, %.2f, %.2f)%s", sorted[i].pos.x, sorted[i].pos.y, sorted[i].pos.z, zfight_mat_tag(scene, &sorted[i]));
		}
	}

	if (st.diff_mat_pairs > 0 && st.uv_or_col_pairs > 0)
	{
		return string::tformat(
			"%s %d overlapping coplanar triangle pair(s) (%d cross-material, %d mismatched UV/color, area=%.4gm^2, near (%.2f, %.2f, %.2f)%s%s) that may z-fight",
			subject,
			st.pairs,
			st.diff_mat_pairs,
			st.uv_or_col_pairs,
			st.total_area,
			primary_pos.x,
			primary_pos.y,
			primary_pos.z,
			primary_mat,
			extra.str_view()
		);
	}
	if (st.diff_mat_pairs > 0)
	{
		return string::tformat(
			"%s %d overlapping coplanar triangle pair(s) (%d cross-material, area=%.4gm^2, near (%.2f, %.2f, %.2f)%s%s) that may z-fight",
			subject,
			st.pairs,
			st.diff_mat_pairs,
			st.total_area,
			primary_pos.x,
			primary_pos.y,
			primary_pos.z,
			primary_mat,
			extra.str_view()
		);
	}
	if (st.uv_or_col_pairs > 0)
	{
		return string::tformat(
			"%s %d same-material overlapping coplanar triangle pair(s) (%d mismatched UV/color, area=%.4gm^2, near (%.2f, %.2f, %.2f)%s) that may z-fight",
			subject,
			st.pairs,
			st.uv_or_col_pairs,
			st.total_area,
			primary_pos.x,
			primary_pos.y,
			primary_pos.z,
			extra.str_view()
		);
	}
	return string::tformat(
		"%s %d same-material overlapping coplanar triangle pair(s) (area=%.4gm^2, near (%.2f, %.2f, %.2f)%s)",
		subject,
		st.pairs,
		st.total_area,
		primary_pos.x,
		primary_pos.y,
		primary_pos.z,
		extra.str_view()
	);
}

// Emit per-part topology, grounding, UV, z-fighting, triangle-density, and HDR emissive diagnostics.
// Must run inside an active `@pool()`.
fn void emit_part_issues(
	Scene* scene,
	SceneLintReport* report,
	List {LintColMesh}* col_meshes,
	PolyMesh*[] part_meshes,
	int[] part_domains,
	sz[] domain_vis_count,
	bool[] domain_any_grounded,
	sz mat_slots,
	double total_area,
	double contact_eps,
	double zfight_eps,
	bool[] textured_mats,
	String part_filter
) @local
{
	bool[] emissive_checked = alloc::new_array(tmem, bool, mat_slots);
	foreach (pidx, &info : report.parts)
	{
		if (!lint_name_matches_filter(info.name, part_filter)) continue;

		MeshInvariants inv = info.inv;
		PolyMesh* sp_mesh = part_meshes[pidx];
		bool is_deposit = sp_mesh != null && sp_mesh.is_seam_deposit;
		if (!is_deposit && !inv.watertight)
		{
			String msg = string::tformat(
				"Part '%s' is not watertight (boundary_edges=%d, non_manifold_edges=%d)",
				info.name,
				inv.boundary_edges,
				inv.non_manifold_edges
			);
			push_issue(report, info.name, "", "non_watertight", "error", msg);
		}
		if (inv.nan_verts > 0)
		{
			String msg = string::tformat("Part '%s' has %d non-finite vertex coordinate(s)", info.name, inv.nan_verts);
			push_issue(report, info.name, "", "nan_verts", "error", msg);
		}
		if (inv.degenerate_faces > 0)
		{
			String msg = string::tformat("Part '%s' has %d degenerate face(s)", info.name, inv.degenerate_faces);
			push_issue(report, info.name, "", "degenerate_faces", "error", msg);
		}
		if (!is_deposit && inv.volume <= 1e-12)
		{
			String msg = string::tformat("Part '%s' has zero or non-positive volume (%.6g)", info.name, inv.volume);
			push_issue(report, info.name, "", "zero_volume", "error", msg);
		}
		int dom = part_domains[pidx];
		bool check_ground = !is_deposit && ((dom == 0) || (domain_vis_count[dom] > 1 && domain_any_grounded[dom]));
		if (check_ground && inv.bounds.valid && !info.supported)
		{
			if (inv.bounds.min.y > contact_eps)
			{
				String msg = string::tformat(
					"Part '%s' is floating above ground y=0 (min.y=%.4g)",
					info.name,
					inv.bounds.min.y
				);
				push_issue(report, info.name, "", "floating", "warning", msg);
			}
			else if (domain_vis_count[dom] > 1 && domain_any_grounded[dom])
			{
				String msg = string::tformat("Part '%s' is disjoint from grounded assembly", info.name);
				push_issue(report, info.name, "", "disjoint", "warning", msg);
			}
		}
		if (sp_mesh.is_empty()) continue;
		if (info.has_uvs && !sp_mesh.uvs_auto && info.uv_coverage > 1.05)
		{
			if (mesh_has_tiled_uvs(sp_mesh))
			{
				String msg = string::tformat(
					"Part '%s' uses tiled UVs outside [0, 1] (coverage=%.3f); valid for tileable materials, run unwrap() before atlas baking",
					info.name,
					info.uv_coverage
				);
				push_issue(report, info.name, "", "uv_overlap", "info", msg);
			}
			else
			{
				String msg = string::tformat(
					"Part '%s' has overlapping UVs (coverage=%.3f > 1.0)",
					info.name,
					info.uv_coverage
				);
				push_issue(report, info.name, "", "uv_overlap", "warning", msg);
			}
		}
		if (!info.has_uvs)
		{
			bool has_wuv_mat = false;
			String wuv_mat_name = "";
			foreach (f : sp_mesh.faces)
			{
				if (f.count < 3) continue;
				MatId mid = (sz)f.material < scene.materials.len() ? f.material : (MatId)0;
				MaterialDef mat = scene.material_of(mid);
				if (mat.has_world_uv)
				{
					has_wuv_mat = true;
					wuv_mat_name = mat.name;
					break;
				}
			}
			if (has_wuv_mat)
			{
				String msg = wuv_mat_name.len > 0
					? string::tformat(
						"Part '%s' has no UVs for material '%s' with world_uv; run uv_project() or rebuild from a UV-bearing primitive",
						info.name,
						wuv_mat_name
					)
					: string::tformat(
						"Part '%s' has no UVs for a material with world_uv; run uv_project() or rebuild from a UV-bearing primitive",
						info.name
					);
				push_issue(report, info.name, "", "missing_uvs", "warning", msg);
			}
			else if (sp_mesh.uvs.len() > 0)
			{
				String msg = string::tformat(
					"Part '%s' has incomplete UVs (%d entries for %d face corners); run unwrap() or uv_project()",
					info.name,
					sp_mesh.uvs.len(),
					sp_mesh.face_verts.len()
				);
				push_issue(report, info.name, "", "missing_uvs", "warning", msg);
			}
		}
		if (total_area > 0.0)
		{
			DenseDetail dense = find_dense_detail(sp_mesh, (double)report.total_tris / total_area);
			if (dense.pieces > 0 && dense.tris * 5 >= inv.tris)
			{
				String msg = string::tformat(
					"Part '%s': %d small piece(s) use %d of %d tris (up to %.0fx the scene's triangle density); lower segs/rings (or use icosphere(r, subdiv=0)) or bake into the normal map",
					info.name,
					dense.pieces,
					dense.tris,
					inv.tris,
					dense.factor
				);
				push_issue(report, info.name, "", "dense_detail", "info", msg);
			}
		}
		List {SolidOccluder} neighbor_occluders;
		neighbor_occluders.tinit();
		for (sz j = 0; j < report.parts.len(); j++)
		{
			if (j == pidx || part_domains[j] != dom) continue;
			MeshInvariants* inv_j = &report.parts.get_ref(j).inv;
			collision::TriBVH* bvh_j = col_meshes.get_ref(j).col.bvh;
			if (!inv_j.watertight || inv_j.volume <= 1e-12 || bvh_j == null) continue;
			if (inv_j.bounds.overlaps_padded(info.inv.bounds, 0.01))
			{
				neighbor_occluders.push({ .bounds = inv_j.bounds, .bvh = bvh_j });
			}
		}
		if (!is_deposit)
		{
			ZFightStats self_zf = detect_self_zfighting(col_meshes.get_ref(pidx), &info.inv, contact_eps, zfight_eps, textured_mats, neighbor_occluders.array_view());
			if (self_zf.pairs > 0)
			{
				String subj = string::tformat("Part '%s' has", info.name);
				push_issue(report, info.name, "", "z_fighting", zfight_severity(self_zf), format_zfight_msg(scene, subj, self_zf));
			}
		}
		foreach (f : sp_mesh.faces)
		{
			if (f.count < 3) continue;
			sz mid = (sz)f.material < scene.materials.len() ? (sz)f.material : 0;
			if (emissive_checked[mid]) continue;
			emissive_checked[mid] = true;
			if (mid < scene.materials.len())
			{
				check_emissive_saturation(report, info.name, scene.materials[mid]);
			}
		}
	}
}

// Emit pairwise assembly issues once per relation touching `part_filter`.
// In `CROSS_GROUP` mode, intra-group pairs are suppressed here while still remaining
// in `report.relations` for summary counts and ground-support propagation.
// Must run inside an active `@pool()`.
fn void emit_relation_issues(
	Scene* scene,
	SceneLintReport* report,
	PolyMesh*[] part_meshes,
	PairZFight[] pair_zfights,
	String part_filter,
	ContactsMode contacts_mode
) @local
{
	HashMap {String, bool} seam_deposit_names;
	seam_deposit_names.tinit(part_meshes.len + 4);
	HashMap {String, bool} seam_conformed_names;
	seam_conformed_names.tinit(part_meshes.len + 4);
	foreach (i, pm : part_meshes)
	{
		if (pm != null && i < report.parts.len())
		{
			if (pm.is_seam_deposit) seam_deposit_names[report.parts[i].name] = true;
			if (pm.is_seam_conformed) seam_conformed_names[report.parts[i].name] = true;
		}
	}

	foreach (&rel : report.relations)
	{
		if (!lint_name_matches_filter(rel.part_a, part_filter)
			&& !lint_name_matches_filter(rel.part_b, part_filter))
		{
			continue;
		}
		if (contacts_mode == CROSS_GROUP && is_intra_group_pair(rel.part_a, rel.part_b))
		{
			continue;
		}
		switch (rel.kind)
		{
			case CONTACT:
				break;
			case INTERSECTING:
				if (seam_deposit_names.has_key(rel.part_a) || seam_deposit_names.has_key(rel.part_b))
				{
					break;
				}
				if ((seam_conformed_names.has_key(rel.part_a) || seam_conformed_names.has_key(rel.part_b))
					&& rel.penetration <= 0.12)
				{
					break;
				}
				String msg = rel.has_contact_pos
					? string::tformat(
						"Parts '%s' and '%s' intersect (penetration=%.4gm, near (%.2f, %.2f, %.2f))",
						rel.part_a,
						rel.part_b,
						rel.penetration,
						rel.contact_pos.x,
						rel.contact_pos.y,
						rel.contact_pos.z
					)
					: string::tformat(
						"Parts '%s' and '%s' intersect (penetration=%.4gm)",
						rel.part_a,
						rel.part_b,
						rel.penetration
					);
				push_issue(report, rel.part_a, rel.part_b, "intersecting", "warning", msg);
			case NEAR_GAP:
				if (seam_deposit_names.has_key(rel.part_a) || seam_deposit_names.has_key(rel.part_b))
				{
					break;
				}
				String msg = string::tformat(
					"Parts '%s' and '%s' have a small gap (distance=%.4gm)",
					rel.part_a,
					rel.part_b,
					rel.distance
				);
				push_issue(report, rel.part_a, rel.part_b, "near_gap", "warning", msg);
		}
	}
	foreach (&pzf : pair_zfights)
	{
		if ((pzf.part_a_idx < part_meshes.len && part_meshes[pzf.part_a_idx] != null && part_meshes[pzf.part_a_idx].is_seam_deposit)
			|| (pzf.part_b_idx < part_meshes.len && part_meshes[pzf.part_b_idx] != null && part_meshes[pzf.part_b_idx].is_seam_deposit))
		{
			continue;
		}
		String name_a = report.parts[pzf.part_a_idx].name;
		String name_b = report.parts[pzf.part_b_idx].name;
		if (!lint_name_matches_filter(name_a, part_filter)
			&& !lint_name_matches_filter(name_b, part_filter))
		{
			continue;
		}
		if (contacts_mode == CROSS_GROUP && is_intra_group_pair(name_a, name_b))
		{
			continue;
		}
		String subj = string::tformat("Parts '%s' and '%s' have", name_a, name_b);
		push_issue(report, name_a, name_b, "z_fighting", zfight_severity(pzf.stats), format_zfight_msg(scene, subj, pzf.stats));
	}
}

<*
 Inspect all visible parts and hierarchical groups of `scene` for topology invariants, UV budget,
 pairwise triangle-level contact/intersection/near-gap relations, and ground support.

 The contact and support graph always runs over every visible part and group child in `scene` so
 single-part or single-group filtering (`opts.part_name`) still reflects neighbors accurately.

 @param [&in] scene : "Scene to audit"
 @param opts : "Tolerances and optional part/group filter"
 @param [&inout] allocator : "Owner allocator for the returned report"

 @return "Owned lint report; release with `SceneLintReport.free`"
*>
fn SceneLintReport lint_scene(
	Scene* scene,
	LintOptions opts = default_lint_options(),
	Allocator allocator = mem
)
{
	SceneLintReport report;
	report.init(allocator);

	double contact_eps = opts.contact_eps > 0.0 ? opts.contact_eps : DEFAULT_CONTACT_EPS;
	double pen_eps = opts.penetration_eps > 0.0 ? opts.penetration_eps : DEFAULT_PENETRATION_EPS;
	double near_gap_eps = opts.near_gap_eps > 0.0 ? opts.near_gap_eps : DEFAULT_NEAR_GAP_EPS;
	if (near_gap_eps < contact_eps) near_gap_eps = contact_eps;
	double zfight_eps = opts.zfight_eps > 0.0 ? opts.zfight_eps : DEFAULT_ZFIGHT_EPS;

	List {LintColMesh} col_meshes;
	col_meshes.init(mem, scene.parts.len());
	defer
	{
		foreach (&cm : col_meshes) cm.free();
		col_meshes.free();
	}

	List {PolyMesh*} owned_world_meshes;
	owned_world_meshes.init(mem);
	defer
	{
		foreach (wm : owned_world_meshes)
		{
			wm.free();
			alloc::free(mem, wm);
		}
		owned_world_meshes.free();
	}

	@pool()
	{
		sz mat_slots = math::max(scene.materials.len(), (sz)1);
		bool[] scene_mat_used = alloc::new_array(tmem, bool, mat_slots);
		bool[] part_mat_used = alloc::new_array(tmem, bool, mat_slots);
		double total_area = 0.0;
		List {PolyMesh*} part_meshes;
		part_meshes.tinit(scene.parts.len());
		List {int} part_domains;
		part_domains.tinit(scene.parts.len());

		ProtoLintTarget[] proto_targets = scene.prototypes.len() > 0
			? alloc::new_array(tmem, ProtoLintTarget, scene.prototypes.len())
			: {};
		defer foreach (&pt : proto_targets)
		{
			if (pt.set_path.len > 0) alloc::free(mem, pt.set_path);
		}
		List {ProtoId} proto_queue;
		proto_queue.tinit(scene.prototypes.len());

		// Collect visible non-empty root parts and world-transformed group leaf meshes (domain 0).
		foreach (scene_idx, &part : scene.parts)
		{
			if (part.hidden || part.mesh.is_empty()) continue;
			lint_collect_mesh(
				scene,
				&report,
				scene_idx,
				part.name,
				&part.mesh,
				contact_eps,
				scene_mat_used,
				part_mat_used,
				&total_area,
				&col_meshes,
				&part_meshes,
				&part_domains,
				0,
				allocator
			);
		}
		Mat4d ident = kmath::mat4d_identity();
		foreach (&grp : scene.groups)
		{
			if (grp.hidden) continue;
			lint_collect_group(
				scene,
				&report,
				grp.name,
				&grp.group,
				ident,
				contact_eps,
				scene_mat_used,
				part_mat_used,
				&total_area,
				&col_meshes,
				&part_meshes,
				&part_domains,
				0,
				&owned_world_meshes,
				proto_targets,
				&proto_queue,
				opts.part_name,
				allocator
			);
		}

		foreach (&ni : scene.instances)
		{
			if (ni.hidden || ni.inst.transforms.len() == 0) continue;
			lint_register_proto_ref(proto_targets, &proto_queue, ni.inst.proto_id, ni.name, opts.part_name);
		}

		// Lint each referenced prototype once in its own local domain so N instances never
		// multiply topology/BVH checks or falsely intersect world-origin parts.
		int next_domain = 1;
		for (sz qi = 0; qi < proto_queue.len(); qi++)
		{
			ProtoId pid = proto_queue[qi];
			ScenePrototype* pr = scene.prototypes.get_ref((sz)pid);
			String set_path = proto_targets[(sz)pid].set_path;
			int dom = next_domain++;
			switch (pr.kind)
			{
				case EXTERNAL:
					continue;
				case MESH:
					if (pr.mesh.is_empty()) continue;
					lint_collect_mesh(
						scene,
						&report,
						-1,
						set_path,
						&pr.mesh,
						contact_eps,
						scene_mat_used,
						part_mat_used,
						&total_area,
						&col_meshes,
						&part_meshes,
						&part_domains,
						dom,
						allocator
					);
				case GROUP:
					lint_collect_group(
						scene,
						&report,
						set_path,
						&pr.group,
						ident,
						contact_eps,
						scene_mat_used,
						part_mat_used,
						&total_area,
						&col_meshes,
						&part_meshes,
						&part_domains,
						dom,
						&owned_world_meshes,
						proto_targets,
						&proto_queue,
						opts.part_name,
						allocator
					);
			}
		}

		if (report.parts.len() == 0) return report;

		sz[] domain_vis_count = alloc::new_array(tmem, sz, (sz)next_domain);
		bool[] domain_any_grounded = alloc::new_array(tmem, bool, (sz)next_domain);
		List {PairZFight} pair_zfights;
		pair_zfights.tinit();
		solve_assembly_support(
			scene,
			&report,
			&col_meshes,
			part_domains.array_view(),
			contact_eps,
			pen_eps,
			near_gap_eps,
			zfight_eps,
			opts.textured_mats,
			&pair_zfights,
			domain_vis_count,
			domain_any_grounded,
			allocator
		);
		emit_part_issues(
			scene,
			&report,
			&col_meshes,
			part_meshes.array_view(),
			part_domains.array_view(),
			domain_vis_count,
			domain_any_grounded,
			mat_slots,
			total_area,
			contact_eps,
			zfight_eps,
			opts.textured_mats,
			opts.part_name
		);
		emit_relation_issues(scene, &report, part_meshes.array_view(), pair_zfights.array_view(), opts.part_name, opts.contacts_mode);
		lint_rigging(scene, &report, opts.part_name);
	};

	return report;
}

fn void lint_rigging(Scene* scene, SceneLintReport* report, String filter_part) @local => @pool()
{
	if (scene == null) return;

	bool any_skinned = false;
	foreach (&part : scene.parts)
	{
		if (part.hidden || part.mesh.collider_only || part.mesh.is_empty()) continue;
		if (part.mesh.has_skin())
		{
			any_skinned = true;
			break;
		}
	}
	if (!any_skinned && scene.skeletons.len() == 0) return;

	sz skel_count = scene.skeletons.len();
	Aabb3d[] skel_bounds = skel_count > 0 ? alloc::new_array(tmem, Aabb3d, skel_count) : {};
	bool[] skel_bound_used = skel_count > 0 ? alloc::new_array(tmem, bool, skel_count) : {};
	double[][] skel_weights = skel_count > 0 ? alloc::new_array(tmem, double[], skel_count) : {};
	double[] skel_weight_tot = skel_count > 0 ? alloc::new_array(tmem, double, skel_count) : {};
	for (sz si = 0; si < skel_count; si++)
	{
		sz jc = scene.skeletons[si].skeleton.joints.len();
		if (jc > 0) skel_weights[si] = alloc::new_array(tmem, double, jc);
	}

	foreach (&part : scene.parts)
	{
		if (part.hidden || part.mesh.collider_only || part.mesh.is_empty()) continue;
		bool matches_filter = filter_part.len == 0 || part.name == filter_part;

		if (!part.mesh.has_skin())
		{
			if (any_skinned && matches_filter)
			{
				push_issue(
					report,
					part.name,
					"",
					"SKIN_UNSKINNED_SIBLING",
					"info",
					"part is unskinned in a scene that contains skinned parts"
				);
			}
			continue;
		}

		String skel_name = part.mesh.skin_skeleton;
		sz? sidx = scene.skeleton_map[skel_name];
		if (catch sidx)
		{
			if (matches_filter)
			{
				push_issue(
					report,
					part.name,
					"",
					"SKIN_MISSING_SKELETON",
					"error",
					string::tformat("references missing skeleton '%s'", skel_name)
				);
			}
			continue;
		}

		SceneSkeleton* skel = &scene.skeletons[sidx].skeleton;
		sz joint_count = skel.joints.len();
		skel_bound_used[sidx] = true;
		Aabb3d pb = part.mesh.aabb();
		if (pb.valid) skel_bounds[sidx].merge(pb);

		sz oob_count = 0;
		sz unnorm_count = 0;
		double[] w_acc = skel_weights[sidx];
		foreach (inf : part.mesh.skin)
		{
			float sum = 0.0f;
			bool bad_j = false;
			for (sz s = 0; s < 4; s++)
			{
				float w = inf.weights[s];
				if (w > 0.0f)
				{
					if ((sz)inf.joints[s] >= joint_count)
					{
						bad_j = true;
					}
					else if ((sz)inf.joints[s] < w_acc.len)
					{
						w_acc[(sz)inf.joints[s]] += (double)w;
						skel_weight_tot[sidx] += (double)w;
					}
				}
				sum += w;
			}
			if (bad_j) oob_count++;
			if (math::abs(sum - 1.0f) > 1.0e-2f) unnorm_count++;
		}

		if (oob_count > 0 && matches_filter)
		{
			push_issue(
				report,
				part.name,
				"",
				"SKIN_JOINT_OUT_OF_RANGE",
				"error",
				string::tformat("%d vertex(es) reference joint index >= %d on skeleton '%s'", oob_count, joint_count, skel_name)
			);
		}
		if (unnorm_count > 0 && matches_filter)
		{
			push_issue(
				report,
				part.name,
				"",
				"SKIN_UNNORMALIZED_WEIGHTS",
				"warning",
				string::tformat("%d vertex(es) have skin weights not summing to 1.0", unnorm_count)
			);
		}
	}

	if (filter_part.len > 0) return;

	for (sz si = 0; si < skel_count; si++)
	{
		if (!skel_bound_used[si]) continue;
		SceneNamedSkeleton* nsk = scene.skeletons.get_ref(si);
		SceneSkeleton* skel = &nsk.skeleton;
		sz jc = skel.joints.len();
		Aabb3d box = skel_bounds[si];
		double pad = box.valid ? box.diagonal() * 0.10 : 0.0;

		bool[] has_child = jc > 0 ? alloc::new_array(tmem, bool, jc) : {};
		foreach (&j : skel.joints)
		{
			if (j.parent >= 0 && (sz)j.parent < jc) has_child[(sz)j.parent] = true;
		}

		double[] w_acc = skel_weights[si];
		double w_tot = skel_weight_tot[si];
		foreach (ji, &j : skel.joints)
		{
			if (box.valid)
			{
				Vec3d p = j.position;
				if (p.x < box.min.x - pad || p.x > box.max.x + pad
					|| p.y < box.min.y - pad || p.y > box.max.y + pad
					|| p.z < box.min.z - pad || p.z > box.max.z + pad)
				{
					push_issue(
						report,
						nsk.name,
						"",
						"SKIN_JOINT_OUTSIDE_BOUNDS",
						"warning",
						string::tformat("joint '%s' sits outside bound mesh AABB (+10%% margin)", j.name)
					);
				}
			}
			if (has_child[ji] && w_tot > 0.0 && (w_acc[ji] / w_tot) < (double)rig::DEFAULT_PRUNE_SHARE)
			{
				push_issue(
					report,
					nsk.name,
					"",
					"SKIN_UNUSED_JOINT",
					"info",
					string::tformat("non-leaf joint '%s' carries < %.1f%% of total skin weight", j.name, (double)rig::DEFAULT_PRUNE_SHARE * 100.0)
				);
			}
		}
	}
}

fn void collect_group_world_meshes(SceneGroup* grp, Mat4d parent_xform, PolyMesh* out) @local
{
	if (grp == null) return;
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (!c.mesh.is_empty()) append_transformed(out, &c.mesh, cur);
			case GROUP:
				if (c.group != null) collect_group_world_meshes(c.group, cur, out);
			case INSTANCES:
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn void collect_node_world_mesh(SceneNodeRef nref, PolyMesh* out) @local
{
	if (nref.is_group)
	{
		collect_group_world_meshes(nref.group, nref.parent_xform, out);
		return;
	}
	if (nref.mesh != null && !nref.mesh.is_empty())
	{
		append_transformed(out, nref.mesh, nref.parent_xform);
	}
}

<*
 Measure exact minimum surface distance, penetration depth, and closest world-space points
 between two named scene parts or groups (supports `'/'`-delimited nested group paths).

 @param [&inout] scene : "Scene containing both target items"
 @param [in] path_a : "First part, group, or nested child path"
 @param [in] path_b : "Second part, group, or nested child path"

 @return "Exact clearance, penetration, closest world points, and world bounds"
 @return? PART_NOT_FOUND
*>
fn MeshDistanceReport? measure_scene_pair_distance(Scene* scene, String path_a, String path_b) => @pool()
{
	SceneNodeRef ref_a = scene.find_node_by_path(path_a)!;
	SceneNodeRef ref_b = scene.find_node_by_path(path_b)!;

	PolyMesh mesh_a;
	mesh_a.init(mem);
	defer mesh_a.free();
	collect_node_world_mesh(ref_a, &mesh_a);
	if (mesh_a.is_empty()) return PART_NOT_FOUND~;

	PolyMesh mesh_b;
	mesh_b.init(mem);
	defer mesh_b.free();
	collect_node_world_mesh(ref_b, &mesh_b);
	if (mesh_b.is_empty()) return PART_NOT_FOUND~;

	MeshInvariants inv_a = check_invariants(&mesh_a);
	MeshInvariants inv_b = check_invariants(&mesh_b);

	LintColMesh lcm_a = build_world_collision_mesh(scene, &mesh_a, mem);
	defer lcm_a.free();
	LintColMesh lcm_b = build_world_collision_mesh(scene, &mesh_b, mem);
	defer lcm_b.free();

	PairResult pr = classify_pair(
		&lcm_a,
		&inv_a,
		&lcm_b,
		&inv_b,
		DEFAULT_CONTACT_EPS,
		DEFAULT_PENETRATION_EPS,
		DEFAULT_NEAR_GAP_EPS,
		DEFAULT_ZFIGHT_EPS,
		{}
	);

	MeshDistanceReport out = {
		.bounds_a = inv_a.bounds,
		.bounds_b = inv_b.bounds,
	};

	if (pr.related && pr.kind == INTERSECTING)
	{
		out.status = INTERSECTING;
		out.distance = 0.0;
		out.penetration = pr.penetration;
		out.point_a = pr.contact_pos;
		out.point_b = pr.contact_pos;
		return out;
	}

	Vec3d pa;
	Vec3d pb;
	double dist = bvh_pair_closest_points(lcm_a.col.bvh, lcm_b.col.bvh, &pa, &pb);
	out.distance = dist;
	out.point_a = pa;
	out.point_b = pb;
	out.status = dist <= DEFAULT_CONTACT_EPS ? CONTACT : DISJOINT;
	return out;
}
