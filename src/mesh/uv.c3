<*
 Automatic conformal UV unwrapping (LSCM + skyline atlas packing), per-material
 full-atlas packing, parametric UV projections (box, planar, cylindrical),
 multi-mesh shared atlas packing, and MikkTSpace-style per-corner tangent generation.
*>
module kiln::mesh;

import std::bits;
import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import std::sort;
import kiln::kmath;

<* Returned when a UV operation receives invalid parameters or an unknown projection name. *>
excuse INVALID_UV_ARGS;

<* Returned when automatic UV unwrapping or atlas packing cannot produce a valid layout. *>
excuse UV_UNWRAP_FAILED;

<* Returned when a UV operation requires existing per-corner UVs on a non-empty mesh. *>
excuse UV_MISSING;

<* Parametric UV projection mode for `op_uv_project`. *>
enum UvProjection : char
{
	BOX,
	PLANAR,
	CYLINDRICAL,
	SLOPE,
}

const double UV_PLANAR_COS_THRESH @local = 0.9993908270190958; // cos(2 deg)
const double UV_MIN_SPREAD_DEG @local = 80.0;
const double UV_MAX_SPREAD_DEG @local = 84.0;
const double UV_WEIGHT_SPLIT_RATIO @local = 1.25;
const int UV_MAX_SPLIT_DEPTH @local = 7;
const int UV_PACK_BSEARCH_ITERS @local = 28;
const int PACK_GRID_WORDS @local = 4;
const int PACK_GRID_DIM @local = PACK_GRID_WORDS * 64;
const int PACK_SHAPE_BSEARCH_ITERS @local = 11;

struct SegEdge @local
{
	sz face_left;
	sz face_right;
	uint fwd_count;
	uint rev_count;
}

struct FaceAdjNode @local
{
	sz neighbor;
	sz next;
}

struct FaceAreaOrder @local
{
	sz face_idx;
	double area;
	Vec3d normal;
	Vec3d centroid;
}

struct LocalHalfEdge @local
{
	uint c0_fwd;
	uint c1_fwd;
	uint c0_rev;
	uint c1_rev;
	uint fwd_count;
	uint rev_count;
}

struct LocalTri @local
{
	uint i0;
	uint i1;
	uint i2;
	double area_3d;
}

struct LscmTri @local
{
	uint i0;
	uint i1;
	uint i2;
	double wx0;
	double wx1;
	double wy0;
	double wy1;
	double wy2;
}

struct ChartTri @local
{
	sz c0;
	sz c1;
	sz c2;
}

struct UvChart @local
{
	sz mesh_idx;
	MatId material;
	sz corner_start;
	sz corner_count;
	sz tri_start;
	sz tri_count;
	double width;
	double height;
	double area;
}

struct ChartOrder @local
{
	sz chart_idx;
	double height;
	double width;
}

alias ChartOrderCmp @local = fn int(ChartOrder, ChartOrder);

struct PackPlacement @local
{
	double origin_u;
	double origin_v;
	char rot; // 0..3 multiples of 90 deg CCW (det = +1)
}

struct SkylineSeg @local
{
	double x;
	double y;
	double w;
}

fn double uv_tri_signed_area(Vec2d a, Vec2d b, Vec2d c) @local @inline
{
	return 0.5 * ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
}

fn double uv_cross2d(Vec2d o, Vec2d a, Vec2d b) @local @inline
{
	return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

fn int cmp_face_area_desc(FaceAreaOrder a, FaceAreaOrder b) @local
{
	if (a.area > b.area) return -1;
	if (a.area < b.area) return 1;
	if (a.normal.z > b.normal.z) return -1;
	if (a.normal.z < b.normal.z) return 1;
	if (a.centroid.z > b.centroid.z) return -1;
	if (a.centroid.z < b.centroid.z) return 1;
	if (a.normal.y > b.normal.y) return -1;
	if (a.normal.y < b.normal.y) return 1;
	if (a.face_idx < b.face_idx) return -1;
	if (a.face_idx > b.face_idx) return 1;
	return 0;
}

fn int cmp_face_front_desc(FaceAreaOrder a, FaceAreaOrder b) @local
{
	if (a.normal.z > b.normal.z) return -1;
	if (a.normal.z < b.normal.z) return 1;
	if (a.centroid.z > b.centroid.z) return -1;
	if (a.centroid.z < b.centroid.z) return 1;
	if (a.normal.y > b.normal.y) return -1;
	if (a.normal.y < b.normal.y) return 1;
	if (a.area > b.area) return -1;
	if (a.area < b.area) return 1;
	if (a.face_idx < b.face_idx) return -1;
	if (a.face_idx > b.face_idx) return 1;
	return 0;
}

fn int cmp_vec2d_lex(Vec2d a, Vec2d b) @local
{
	if (a.x < b.x) return -1;
	if (a.x > b.x) return 1;
	if (a.y < b.y) return -1;
	if (a.y > b.y) return 1;
	return 0;
}

fn int cmp_chart_order_desc(ChartOrder a, ChartOrder b) @local
{
	if (a.height > b.height + 1e-12) return -1;
	if (a.height < b.height - 1e-12) return 1;
	if (a.width > b.width + 1e-12) return -1;
	if (a.width < b.width - 1e-12) return 1;
	if (a.chart_idx < b.chart_idx) return -1;
	if (a.chart_idx > b.chart_idx) return 1;
	return 0;
}

fn int cmp_chart_order_area_desc(ChartOrder a, ChartOrder b) @local
{
	double area_a = a.width * a.height;
	double area_b = b.width * b.height;
	if (area_a > area_b + 1e-12) return -1;
	if (area_a < area_b - 1e-12) return 1;
	if (a.width > b.width + 1e-12) return -1;
	if (a.width < b.width - 1e-12) return 1;
	if (a.height > b.height + 1e-12) return -1;
	if (a.height < b.height - 1e-12) return 1;
	if (a.chart_idx < b.chart_idx) return -1;
	if (a.chart_idx > b.chart_idx) return 1;
	return 0;
}

enum SkylineMetric : char
{
	MIN_TOP,
	MIN_Y_LOW,
}

fn int cmp_chart_order_width_desc(ChartOrder a, ChartOrder b) @local
{
	if (a.width > b.width + 1e-12) return -1;
	if (a.width < b.width - 1e-12) return 1;
	if (a.height > b.height + 1e-12) return -1;
	if (a.height < b.height - 1e-12) return 1;
	if (a.chart_idx < b.chart_idx) return -1;
	if (a.chart_idx > b.chart_idx) return 1;
	return 0;
}

fn int cmp_chart_order_max_side_desc(ChartOrder a, ChartOrder b) @local
{
	double max_a = math::max(a.width, a.height);
	double max_b = math::max(b.width, b.height);
	if (max_a > max_b + 1e-12) return -1;
	if (max_a < max_b - 1e-12) return 1;
	return cmp_chart_order_area_desc(a, b);
}

fn int cmp_chart_order_perim_desc(ChartOrder a, ChartOrder b) @local
{
	double perim_a = a.width + a.height;
	double perim_b = b.width + b.height;
	if (perim_a > perim_b + 1e-12) return -1;
	if (perim_a < perim_b - 1e-12) return 1;
	return cmp_chart_order_area_desc(a, b);
}

// Project chart vertices onto the plane perpendicular to `n_proj`, aligned to 2D PCA axes.
fn void project_chart_planar(
	Vec3d[] positions,
	Vec3d n_proj,
	Vec2d[] out_uv) @local
{
	Vec3d b1;
	Vec3d b2;
	kmath::orthonormal_basis_d(n_proj, &b1, &b2);

	Vec3d center = { 0.0, 0.0, 0.0 };
	foreach (p : positions) center += p;
	if (positions.len > 0) center /= (double)positions.len;

	double cxx = 0.0;
	double cxy = 0.0;
	double cyy = 0.0;
	foreach (p : positions)
	{
		Vec3d d = p - center;
		double x = d.dot(b1);
		double y = d.dot(b2);
		cxx += x * x;
		cxy += x * y;
		cyy += y * y;
	}

	double theta = 0.5 * math::atan2(2.0 * cxy, cxx - cyy);
	double ct = math::cos(theta);
	double st = math::sin(theta);
	Vec3d t1 = b1 * ct + b2 * st;
	Vec3d t2 = -b1 * st + b2 * ct;

	foreach (i, p : positions)
	{
		Vec3d d = p - center;
		out_uv[i] = { d.dot(t1), d.dot(t2) };
	}
}

fn double min_tri_normal_dot(Vec3d[] positions, LocalTri[] tris, Vec3d ref_n) @local
{
	double min_dot = 1.0;
	foreach (t : tris)
	{
		if (t.area_3d <= 1e-14) continue;
		Vec3d e1 = positions[t.i1] - positions[t.i0];
		Vec3d e2 = positions[t.i2] - positions[t.i0];
		Vec3d tn = kmath::vec3d_safe_norm(e1.cross(e2));
		if (tn.dot(tn) <= 0.5) continue;
		double d = tn.dot(ref_n);
		if (d < min_dot) min_dot = d;
	}
	return min_dot;
}

// Matrix-free evaluation of `out = (A^T A) * x` restricted to free (non-pinned) vertices.
fn void lscm_apply_ata(
	LscmTri[] tris,
	Vec2d[] x,
	Vec2d[] out,
	sz pin_a,
	sz pin_b) @local
{
	foreach (&v : out) *v = { 0.0, 0.0 };

	foreach (t : tris)
	{
		Vec2d p0 = x[t.i0];
		Vec2d p1 = x[t.i1];
		Vec2d p2 = x[t.i2];

		double r1 = (t.wx0 * p0.x + t.wx1 * p1.x) - (t.wy0 * p0.y + t.wy1 * p1.y + t.wy2 * p2.y);
		double r2 = (t.wy0 * p0.x + t.wy1 * p1.x + t.wy2 * p2.x) + (t.wx0 * p0.y + t.wx1 * p1.y);

		out[t.i0].x += t.wx0 * r1 + t.wy0 * r2;
		out[t.i0].y += -t.wy0 * r1 + t.wx0 * r2;

		out[t.i1].x += t.wx1 * r1 + t.wy1 * r2;
		out[t.i1].y += -t.wy1 * r1 + t.wx1 * r2;

		out[t.i2].x += t.wy2 * r2;
		out[t.i2].y += -t.wy2 * r1;
	}

	out[pin_a] = { 0.0, 0.0 };
	out[pin_b] = { 0.0, 0.0 };
}

fn double vec2d_slice_dot(Vec2d[] a, Vec2d[] b) @local @inline
{
	double sum = 0.0;
	for (sz i = 0; i < a.len; i++)
	{
		sum += a[i].x * b[i].x + a[i].y * b[i].y;
	}
	return sum;
}

struct BndEdge2d @local
{
	uint a;
	uint b;
	double min_x;
	double max_x;
	double min_y;
	double max_y;
}

struct CellEdgeEntry @local
{
	sz edge_idx;
	sz next;
}

fn double uv_corner_angle(Vec2d o, Vec2d a, Vec2d b) @local @inline
{
	Vec2d da = a - o;
	Vec2d db = b - o;
	double la = math::sqrt(da.dot(da));
	double lb = math::sqrt(db.dot(db));
	if (la <= 1e-15 || lb <= 1e-15) return 0.0;
	double c = math::clamp(da.dot(db) / (la * lb), -1.0, 1.0);
	return math::acos(c);
}

fn bool uv_on_segment_2d(Vec2d a, Vec2d b, Vec2d p, double eps_cross, double eps_len) @local @inline
{
	if (math::abs(uv_cross2d(a, b, p)) > eps_cross) return false;
	return p.x >= math::min(a.x, b.x) - eps_len
		&& p.x <= math::max(a.x, b.x) + eps_len
		&& p.y >= math::min(a.y, b.y) - eps_len
		&& p.y <= math::max(a.y, b.y) + eps_len;
}

fn bool uv_segs_intersect_2d(Vec2d a, Vec2d b, Vec2d c, Vec2d d, double eps_cross, double eps_len) @local
{
	double o1 = uv_cross2d(a, b, c);
	double o2 = uv_cross2d(a, b, d);
	double o3 = uv_cross2d(c, d, a);
	double o4 = uv_cross2d(c, d, b);

	if (((o1 > eps_cross && o2 < -eps_cross) || (o1 < -eps_cross && o2 > eps_cross))
		&& ((o3 > eps_cross && o4 < -eps_cross) || (o3 < -eps_cross && o4 > eps_cross)))
	{
		return true;
	}
	if (uv_on_segment_2d(a, b, c, eps_cross, eps_len)) return true;
	if (uv_on_segment_2d(a, b, d, eps_cross, eps_len)) return true;
	if (uv_on_segment_2d(c, d, a, eps_cross, eps_len)) return true;
	if (uv_on_segment_2d(c, d, b, eps_cross, eps_len)) return true;
	return false;
}

fn bool uv_point_in_tri_2d(Vec2d p, Vec2d a, Vec2d b, Vec2d c, double eps_cross) @local @inline
{
	double d1 = uv_cross2d(a, b, p);
	double d2 = uv_cross2d(b, c, p);
	double d3 = uv_cross2d(c, a, p);
	return d1 >= -eps_cross && d2 >= -eps_cross && d3 >= -eps_cross;
}

// Detect global 2D self-overlap on a locally fold-free UV chart via interior angle sum,
// boundary edge-edge intersection on a uniform grid, and multi-loop hole containment.
fn bool chart_has_2d_self_overlap(Vec2d[] uvs, LocalTri[] tris) @local => @pool()
{
	sz n_v = uvs.len;
	if (n_v < 4 || tris.len <= 1) return false;

	Vec2d min_uv = uvs[0];
	Vec2d max_uv = uvs[0];
	for (sz i = 1; i < n_v; i++)
	{
		if (uvs[i].x < min_uv.x) min_uv.x = uvs[i].x;
		if (uvs[i].y < min_uv.y) min_uv.y = uvs[i].y;
		if (uvs[i].x > max_uv.x) max_uv.x = uvs[i].x;
		if (uvs[i].y > max_uv.y) max_uv.y = uvs[i].y;
	}
	double span_x = max_uv.x - min_uv.x;
	double span_y = max_uv.y - min_uv.y;
	double diag = math::sqrt(span_x * span_x + span_y * span_y);
	if (!math::is_finite(diag) || diag <= 1e-14) return false;

	double[] angle_sum = alloc::new_array(tmem, double, n_v);
	HashMap {ulong, bool} dir_set;
	dir_set.tinit(tris.len * 3 + 16);
	List {uint[2]} dir_edges;
	dir_edges.tinit(tris.len * 3);

	foreach (t : tris)
	{
		if (t.area_3d <= 1e-14) continue;
		Vec2d p0 = uvs[t.i0];
		Vec2d p1 = uvs[t.i1];
		Vec2d p2 = uvs[t.i2];
		angle_sum[t.i0] += uv_corner_angle(p0, p1, p2);
		angle_sum[t.i1] += uv_corner_angle(p1, p2, p0);
		angle_sum[t.i2] += uv_corner_angle(p2, p0, p1);

		uint[2][3] es = { { t.i0, t.i1 }, { t.i1, t.i2 }, { t.i2, t.i0 } };
		foreach (e : es)
		{
			ulong key = ((ulong)e[0] << 32) | (ulong)e[1];
			if (!dir_set.has_key(key))
			{
				dir_set[key] = true;
				dir_edges.push(e);
			}
		}
	}

	bool[] is_bnd = alloc::new_array(tmem, bool, n_v);
	List {BndEdge2d} bnd;
	bnd.tinit(dir_edges.len() / 2 + 8);
	foreach (e : dir_edges)
	{
		ulong rev = ((ulong)e[1] << 32) | (ulong)e[0];
		if (dir_set.has_key(rev)) continue;
		is_bnd[e[0]] = true;
		is_bnd[e[1]] = true;
		Vec2d pa = uvs[e[0]];
		Vec2d pb = uvs[e[1]];
		bnd.push({
			.a = e[0],
			.b = e[1],
			.min_x = math::min(pa.x, pb.x),
			.max_x = math::max(pa.x, pb.x),
			.min_y = math::min(pa.y, pb.y),
			.max_y = math::max(pa.y, pb.y),
		});
	}

	// Interior branch points (> 2pi angle sum) always fold over adjacent triangles globally.
	for (sz v = 0; v < n_v; v++)
	{
		if (!is_bnd[v] && angle_sum[v] > 2.0 * math::PI + 0.15) return true;
	}

	if (bnd.len() == 0) return false;

	double eps_cross = 1e-11 * diag * diag;
	double eps_len = math::sqrt(eps_cross);
	int g = math::clamp((int)math::ceil(math::sqrt((double)bnd.len())), 4, 48);
	double inv_x = span_x > 1e-14 ? (double)g / span_x : 0.0;
	double inv_y = span_y > 1e-14 ? (double)g / span_y : 0.0;

	sz cell_count = (sz)g * (sz)g;
	sz[] cell_head = alloc::new_array(tmem, sz, cell_count);
	foreach (&h : cell_head) *h = -1;
	List {CellEdgeEntry} entries;
	entries.tinit(bnd.len() * 2 + 16);

	foreach (ei, e : bnd)
	{
		int x0 = math::clamp((int)math::floor((e.min_x - min_uv.x) * inv_x), 0, g - 1);
		int x1 = math::clamp((int)math::floor((e.max_x - min_uv.x) * inv_x), 0, g - 1);
		int y0 = math::clamp((int)math::floor((e.min_y - min_uv.y) * inv_y), 0, g - 1);
		int y1 = math::clamp((int)math::floor((e.max_y - min_uv.y) * inv_y), 0, g - 1);
		for (int cy = y0; cy <= y1; cy++)
		{
			sz row = (sz)cy * (sz)g;
			for (int cx = x0; cx <= x1; cx++)
			{
				sz cell = row + (sz)cx;
				sz next = cell_head[cell];
				cell_head[cell] = entries.len();
				entries.push({ .edge_idx = ei, .next = next });
			}
		}
	}

	BndEdge2d[] bnd_arr = bnd.array_view();
	for (sz cell = 0; cell < cell_count; cell++)
	{
		for (sz n1 = cell_head[cell]; n1 >= 0; n1 = entries[n1].next)
		{
			sz i = entries[n1].edge_idx;
			BndEdge2d e1 = bnd_arr[i];
			for (sz n2 = entries[n1].next; n2 >= 0; n2 = entries[n2].next)
			{
				sz j = entries[n2].edge_idx;
				if (i == j) continue;
				BndEdge2d e2 = bnd_arr[j];
				if (e1.a == e2.a || e1.a == e2.b || e1.b == e2.a || e1.b == e2.b) continue;
				if (e1.max_x < e2.min_x - eps_len || e2.max_x < e1.min_x - eps_len
					|| e1.max_y < e2.min_y - eps_len || e2.max_y < e1.min_y - eps_len)
				{
					continue;
				}
				if (uv_segs_intersect_2d(uvs[e1.a], uvs[e1.b], uvs[e2.a], uvs[e2.b], eps_cross, eps_len))
				{
					return true;
				}
			}
		}
	}

	// Safeguard multi-loop charts (e.g. planar patches with holes) against nested loop overlap.
	uint[] uf = alloc::new_array(tmem, uint, n_v);
	for (sz v = 0; v < n_v; v++) uf[v] = (uint)v;
	foreach (e : bnd_arr) uf_union(uf, e.a, e.b);

	HashMap {uint, bool} seen_roots;
	seen_roots.tinit(16);
	List {uint} loop_reps;
	loop_reps.tinit(8);
	for (sz v = 0; v < n_v; v++)
	{
		if (!is_bnd[v]) continue;
		uint r = uf_find(uf, (uint)v);
		if (!seen_roots.has_key(r))
		{
			seen_roots[r] = true;
			loop_reps.push((uint)v);
		}
	}
	if (loop_reps.len() > 1)
	{
		foreach (rep : loop_reps)
		{
			Vec2d p = uvs[rep];
			foreach (t : tris)
			{
				if (t.area_3d <= 1e-14) continue;
				if (t.i0 == rep || t.i1 == rep || t.i2 == rep) continue;
				if (uv_point_in_tri_2d(p, uvs[t.i0], uvs[t.i1], uvs[t.i2], eps_cross)) return true;
			}
		}
	}

	return false;
}

// Validate that UV coordinates are finite, positively oriented (flipping V if needed),
// and free of folded, collapsed, or globally self-overlapping triangles.
fn bool validate_and_orient_uvs(
	Vec2d[] uvs,
	LocalTri[] tris,
	double total_area_3d,
	double* out_uv_area) @local
{
	foreach (u : uvs)
	{
		if (!math::is_finite(u.x) || !math::is_finite(u.y)) return false;
	}

	double signed_area = 0.0;
	foreach (t : tris)
	{
		if (t.area_3d <= 1e-14) continue;
		signed_area += uv_tri_signed_area(uvs[t.i0], uvs[t.i1], uvs[t.i2]);
	}

	if (!math::is_finite(signed_area) || math::abs(signed_area) <= 1e-14) return false;

	if (signed_area < 0.0)
	{
		foreach (&u : uvs) u.y = -u.y;
		signed_area = -signed_area;
	}

	double min_ratio = 1e-7;
	foreach (t : tris)
	{
		if (t.area_3d <= 1e-14) continue;
		double ta = uv_tri_signed_area(uvs[t.i0], uvs[t.i1], uvs[t.i2]);
		if (ta <= 0.0) return false;
		if (total_area_3d > 1e-14)
		{
			double expected = signed_area * (t.area_3d / total_area_3d);
			if (ta < min_ratio * expected) return false;
		}
	}

	if (tris.len > 1 && chart_has_2d_self_overlap(uvs, tris)) return false;

	*out_uv_area = signed_area;
	return true;
}

// Solve Least Squares Conformal Maps via matrix-free Jacobi-preconditioned Conjugate Gradient.
// Returns true when the conformal map is finite and fold-free; false triggers planar fallback.
fn bool solve_chart_lscm(
	Vec3d[] positions,
	LocalTri[] tris,
	Vec2d[] init_uv,
	double total_area_3d,
	Vec2d[] out_uv,
	double* out_uv_area) @local => @pool()
{
	sz n_v = positions.len;
	if (n_v <= 3 || tris.len == 0) return false;

	// Pin the two vertices farthest apart along the chart's primary PCA axis.
	sz pin_a = 0;
	sz pin_b = 0;
	for (sz i = 1; i < n_v; i++)
	{
		if (init_uv[i].x < init_uv[pin_a].x
			|| (init_uv[i].x == init_uv[pin_a].x && init_uv[i].y < init_uv[pin_a].y))
		{
			pin_a = i;
		}
		if (init_uv[i].x > init_uv[pin_b].x
			|| (init_uv[i].x == init_uv[pin_b].x && init_uv[i].y > init_uv[pin_b].y))
		{
			pin_b = i;
		}
	}
	if (pin_a == pin_b) return false;

	Vec2d pin_diff = init_uv[pin_b] - init_uv[pin_a];
	if (pin_diff.dot(pin_diff) <= 1e-18) return false;

	// Build local isometric triangle frames and conformal gradient weights.
	List {LscmTri} lscm_tris;
	lscm_tris.tinit(tris.len);
	double[] diag = alloc::new_array(tmem, double, n_v);

	foreach (t : tris)
	{
		Vec3d p0 = positions[t.i0];
		Vec3d p1 = positions[t.i1];
		Vec3d p2 = positions[t.i2];
		Vec3d e1 = p1 - p0;
		double len1 = math::sqrt(e1.dot(e1));
		if (len1 <= 1e-12) continue;

		Vec3d x_ax = e1 / len1;
		Vec3d e2 = p2 - p0;
		Vec3d n_vec = e1.cross(e2);
		double area2 = math::sqrt(n_vec.dot(n_vec));
		if (area2 <= 1e-14) continue;

		Vec3d n_unit = n_vec / area2;
		Vec3d y_ax = n_unit.cross(x_ax);

		double x1 = len1;
		double x2 = e2.dot(x_ax);
		double y2 = e2.dot(y_ax);
		if (y2 <= 1e-14) continue;

		// Lévy LSCM normalization `1 / sqrt(4 * Area) = 1 / sqrt(2 * area2)` keeps energy vertex-order invariant.
		double s = 1.0 / math::sqrt(2.0 * area2);
		double wx0 = -y2 * s;
		double wx1 = y2 * s;
		double wy0 = (x2 - x1) * s;
		double wy1 = -x2 * s;
		double wy2 = x1 * s;

		lscm_tris.push({
			.i0 = t.i0,
			.i1 = t.i1,
			.i2 = t.i2,
			.wx0 = wx0,
			.wx1 = wx1,
			.wy0 = wy0,
			.wy1 = wy1,
			.wy2 = wy2,
		});

		diag[t.i0] += wx0 * wx0 + wy0 * wy0;
		diag[t.i1] += wx1 * wx1 + wy1 * wy1;
		diag[t.i2] += wy2 * wy2;
	}

	if (lscm_tris.len() == 0) return false;

	double[] inv_diag = alloc::new_array(tmem, double, n_v);
	for (sz i = 0; i < n_v; i++)
	{
		inv_diag[i] = (i == pin_a || i == pin_b || diag[i] <= 1e-24) ? 0.0 : (1.0 / diag[i]);
	}

	// Start PCG from the tangent-plane projection so orientation and scale are already close.
	for (sz i = 0; i < n_v; i++) out_uv[i] = init_uv[i];

	Vec2d[] r = alloc::new_array(tmem, Vec2d, n_v);
	Vec2d[] z = alloc::new_array(tmem, Vec2d, n_v);
	Vec2d[] p = alloc::new_array(tmem, Vec2d, n_v);
	Vec2d[] ap = alloc::new_array(tmem, Vec2d, n_v);

	LscmTri[] lt_slice = lscm_tris.array_view();
	lscm_apply_ata(lt_slice, out_uv, r, pin_a, pin_b);
	for (sz i = 0; i < n_v; i++)
	{
		r[i] = { -r[i].x, -r[i].y };
		z[i] = { r[i].x * inv_diag[i], r[i].y * inv_diag[i] };
		p[i] = z[i];
	}

	double rz = vec2d_slice_dot(r, z);
	double rz0 = rz;
	if (!math::is_finite(rz0)) return false;

	if (rz0 > 1e-24)
	{
		sz free_dof = (n_v - 2) * 2;
		sz max_iters = math::clamp(free_dof + 32, (sz)120, (sz)400);

		for (sz iter = 0; iter < max_iters; iter++)
		{
			lscm_apply_ata(lt_slice, p, ap, pin_a, pin_b);
			double pap = vec2d_slice_dot(p, ap);
			if (!math::is_finite(pap) || pap <= 1e-30) break;

			double alpha = rz / pap;
			if (!math::is_finite(alpha)) return false;

			for (sz i = 0; i < n_v; i++)
			{
				out_uv[i].x += alpha * p[i].x;
				out_uv[i].y += alpha * p[i].y;
				r[i].x -= alpha * ap[i].x;
				r[i].y -= alpha * ap[i].y;
				z[i].x = r[i].x * inv_diag[i];
				z[i].y = r[i].y * inv_diag[i];
			}

			double rz_new = vec2d_slice_dot(r, z);
			if (!math::is_finite(rz_new)) return false;
			if (rz_new <= 1e-20 * rz0 || rz_new <= 1e-28) break;

			double beta = rz_new / rz;
			for (sz i = 0; i < n_v; i++)
			{
				p[i].x = z[i].x + beta * p[i].x;
				p[i].y = z[i].y + beta * p[i].y;
			}
			rz = rz_new;
		}
	}

	return validate_and_orient_uvs(out_uv, tris, total_area_3d, out_uv_area);
}

// Rotate `uvs` by the exact minimum-area enclosing rectangle (from its 2D convex hull),
// orient landscape (`width >= height`), scale to `uv_weight`-weighted 3D area, and shift min corner to `(0, 0)`.
fn void orient_and_scale_chart(
	Vec2d[] uvs,
	double area_3d,
	double area_uv,
	double uv_weight,
	double* out_w,
	double* out_h) @local => @pool()
{
	if (uvs.len == 0)
	{
		*out_w = 0.0;
		*out_h = 0.0;
		return;
	}

	// Build 2D convex hull via Andrew's monotone chain.
	Vec2d[] sorted = alloc::new_array(tmem, Vec2d, uvs.len);
	for (sz i = 0; i < uvs.len; i++) sorted[i] = uvs[i];
	sort::quicksort(sorted, &cmp_vec2d_lex);

	List {Vec2d} uniq;
	uniq.tinit(sorted.len);
	foreach (pt : sorted)
	{
		if (uniq.len() > 0)
		{
			Vec2d d = pt - uniq[^1];
			if (d.dot(d) <= 1e-22) continue;
		}
		uniq.push(pt);
	}

	double best_ca = 1.0;
	double best_sa = 0.0;

	if (uniq.len() >= 3)
	{
		List {Vec2d} hull;
		hull.tinit(uniq.len() * 2);

		foreach (pt : uniq)
		{
			while (hull.len() >= 2 && uv_cross2d(hull[^2], hull[^1], pt) <= 0.0)
			{
				(void)hull.pop();
			}
			hull.push(pt);
		}
		sz lower_len = hull.len();
		for (sz i = uniq.len() - 2; i >= 0; i--)
		{
			Vec2d pt = uniq[i];
			while (hull.len() > lower_len && uv_cross2d(hull[^2], hull[^1], pt) <= 0.0)
			{
				(void)hull.pop();
			}
			hull.push(pt);
		}
		if (hull.len() > 1) (void)hull.pop();

		if (hull.len() >= 3)
		{
			double best_area = double::max;
			sz hlen = hull.len();
			for (sz i = 0; i < hlen; i++)
			{
				Vec2d edge = hull[(i + 1) % hlen] - hull[i];
				double elen = math::sqrt(edge.dot(edge));
				if (elen <= 1e-14) continue;
				double ca = edge.x / elen;
				double sa = edge.y / elen;

				double min_u = double::max;
				double max_u = -double::max;
				double min_v = double::max;
				double max_v = -double::max;
				foreach (hp : hull)
				{
					double ru = hp.x * ca + hp.y * sa;
					double rv = -hp.x * sa + hp.y * ca;
					if (ru < min_u) min_u = ru;
					if (ru > max_u) max_u = ru;
					if (rv < min_v) min_v = rv;
					if (rv > max_v) max_v = rv;
				}
				double box_area = (max_u - min_u) * (max_v - min_v);
				if (box_area < best_area)
				{
					best_area = box_area;
					best_ca = ca;
					best_sa = sa;
				}
			}
		}
	}

	// Apply rigid rotation (det = +1), area-normalize scaled by per-chart `uv_weight`, and translate to [0, w] x [0, h].
	double density_scale = (area_3d > 1e-16 && area_uv > 1e-16) ? math::sqrt(area_3d / area_uv) : 1.0;
	density_scale *= uv_weight;

	double min_u = double::max;
	double max_u = -double::max;
	double min_v = double::max;
	double max_v = -double::max;
	foreach (&p : uvs)
	{
		double ru = (p.x * best_ca + p.y * best_sa) * density_scale;
		double rv = (-p.x * best_sa + p.y * best_ca) * density_scale;
		p.x = ru;
		p.y = rv;
		if (ru < min_u) min_u = ru;
		if (ru > max_u) max_u = ru;
		if (rv < min_v) min_v = rv;
		if (rv > max_v) max_v = rv;
	}

	double w = max_u - min_u;
	double h = max_v - min_v;
	foreach (&p : uvs)
	{
		p.x -= min_u;
		p.y -= min_v;
	}

	// Rotate 90 deg CCW (det = +1) when taller than wide so shelves pack flatter.
	if (h > w + 1e-12)
	{
		foreach (&p : uvs)
		{
			double nu = h - p.y;
			double nv = p.x;
			p.x = nu;
			p.y = nv;
		}
		double tmp = w;
		w = h;
		h = tmp;
	}

	*out_w = w;
	*out_h = h;
}

// Split a non-disk or folding curved chart into edge-connected halves.
// Prefers a front/back split (`z = mean.z`) whenever the chart has real Z depth so the front
// (+Z) half stays one continuous island and seams tuck onto the ±X silhouette / -Z back.
fn void split_chart_and_recurse(
	PolyMesh* m,
	sz mesh_idx,
	Vec3d[] fnormals,
	double[] fareas,
	sz[] chart_faces,
	int depth,
	List {UvChart}* charts,
	List {sz}* all_slots,
	List {Vec2d}* all_uvs,
	List {ChartTri}* all_tris) @local => @pool()
{
	sz nf = chart_faces.len;
	Vec3d[] centroids = alloc::new_array(tmem, Vec3d, nf);
	Vec3d mean = { 0.0, 0.0, 0.0 };
	Vec3d min_c = { double::max, double::max, double::max };
	Vec3d max_c = { -double::max, -double::max, -double::max };
	Vec3d normal_sum = { 0.0, 0.0, 0.0 };
	double area_sum = 0.0;
	for (sz i = 0; i < nf; i++)
	{
		sz fi = chart_faces[i];
		Vec3d c = face_centroid(m, fi);
		centroids[i] = c;
		mean += c;
		if (c.x < min_c.x) min_c.x = c.x;
		if (c.y < min_c.y) min_c.y = c.y;
		if (c.z < min_c.z) min_c.z = c.z;
		if (c.x > max_c.x) max_c.x = c.x;
		if (c.y > max_c.y) max_c.y = c.y;
		if (c.z > max_c.z) max_c.z = c.z;
		double w = math::max(fareas[fi], 1e-12);
		normal_sum += fnormals[fi] * w;
		area_sum += w;
	}
	mean /= (double)nf;

	double span_x = max_c.x - min_c.x;
	double span_y = max_c.y - min_c.y;
	double span_z = max_c.z - min_c.z;
	double max_span = math::max(span_x, math::max(span_y, span_z));
	double avg_nz = area_sum > 0.0 ? math::abs(normal_sum.z / area_sum) : 0.0;

	Vec3d split_dir = { 1.0, 0.0, 0.0 };
	if (max_span > 1e-12 && span_z > 0.35 * max_span && avg_nz < 0.7)
	{
		// Split front (+Z) from back (-Z) across the z = mean.z silhouette meridian.
		split_dir = { 0.0, 0.0, 1.0 };
	}
	else
	{
		// Fallback for flat or Z-facing charts: split toward the centroid farthest from mean.
		double best_d2 = -1.0;
		for (sz i = 0; i < nf; i++)
		{
			Vec3d d = centroids[i] - mean;
			double d2 = d.dot(d);
			if (d2 > best_d2)
			{
				best_d2 = d2;
				split_dir = d;
			}
		}
		split_dir = kmath::vec3d_safe_norm(split_dir);
		if (split_dir.dot(split_dir) <= 0.5) split_dir = { 1.0, 0.0, 0.0 };
	}

	// Assign side flag 0 or 1; if degenerate, split by index midpoint.
	char[] side = alloc::new_array(tmem, char, nf);
	sz count_a = 0;
	sz count_b = 0;
	for (sz i = 0; i < nf; i++)
	{
		if ((centroids[i] - mean).dot(split_dir) >= 0.0)
		{
			side[i] = 0;
			count_a++;
		}
		else
		{
			side[i] = 1;
			count_b++;
		}
	}
	if (count_a == 0 || count_b == 0)
	{
		sz mid = nf / 2;
		for (sz i = 0; i < nf; i++) side[i] = i < mid ? 0 : 1;
	}

	// Build intra-subset face adjacency to extract connected sub-charts on each side.
	HashMap {ulong, sz} edge_owner;
	edge_owner.tinit(nf * 4 + 16);
	sz[] adj_head = alloc::new_array(tmem, sz, nf);
	foreach (&h : adj_head) *h = -1;
	List {FaceAdjNode} adj_nodes;
	adj_nodes.tinit(nf * 6 + 16);

	for (sz local_f = 0; local_f < nf; local_f++)
	{
		uint[] loop = m.face_indices(chart_faces[local_f]);
		for (sz k = 0; k < loop.len; k++)
		{
			uint v0 = loop[k];
			uint v1 = loop[(k + 1) % loop.len];
			if (v0 == v1) continue;
			ulong key = undirected_edge_key(v0, v1);
			if (try other = edge_owner[key])
			{
				if (other != local_f && side[other] == side[local_f])
				{
					adj_nodes.push({ .neighbor = other, .next = adj_head[local_f] });
					adj_head[local_f] = adj_nodes.len() - 1;
					adj_nodes.push({ .neighbor = local_f, .next = adj_head[other] });
					adj_head[other] = adj_nodes.len() - 1;
				}
			}
			else
			{
				edge_owner[key] = local_f;
			}
		}
	}

	bool[] visited = alloc::new_array(tmem, bool, nf);
	List {sz} queue;
	queue.tinit(nf);
	List {sz} sub_faces;
	sub_faces.tinit(nf);

	for (sz start = 0; start < nf; start++)
	{
		if (visited[start]) continue;
		visited[start] = true;
		queue.clear();
		sub_faces.clear();
		queue.push(start);

		sz qhead = 0;
		while (qhead < queue.len())
		{
			sz cur = queue[qhead++];
			sub_faces.push(chart_faces[cur]);
			for (sz e = adj_head[cur]; e >= 0; e = adj_nodes[e].next)
			{
				sz nb = adj_nodes[e].neighbor;
				if (!visited[nb])
				{
					visited[nb] = true;
					queue.push(nb);
				}
			}
		}

		Vec3d sub_seed = fnormals[sub_faces[0]];
		flatten_and_emit_chart(
			m, mesh_idx, fnormals, fareas,
			sub_faces.array_view(), sub_seed, depth + 1,
			charts, all_slots, all_uvs, all_tris);
	}
}

// Flatten one connected chart (planar projection or LSCM) and append its normalized UVs.
fn void flatten_and_emit_chart(
	PolyMesh* m,
	sz mesh_idx,
	Vec3d[] fnormals,
	double[] fareas,
	sz[] chart_faces,
	Vec3d seed_normal,
	int depth,
	List {UvChart}* charts,
	List {sz}* all_slots,
	List {Vec2d}* all_uvs,
	List {ChartTri}* all_tris) @local => @pool()
{
	sz nf = chart_faces.len;
	if (nf == 0) return;

	MatId chart_mat = m.faces[chart_faces[0]].material;
	sz total_corners = 0;
	sz total_tris = 0;
	sz max_face_tris = 0;
	Vec3d avg_sum = { 0.0, 0.0, 0.0 };
	double total_area_3d = 0.0;
	double uv_weight_sum = 0.0;
	double uv_weight_area = 0.0;

	foreach (fi : chart_faces)
	{
		Face f = m.faces[fi];
		if (f.count < 3) continue;
		total_corners += f.count;
		sz ftris = f.count - 2;
		total_tris += ftris;
		if (ftris > max_face_tris) max_face_tris = ftris;
		double a = fareas[fi];
		total_area_3d += a;
		double w_area = math::max(a, 1e-12);
		avg_sum += fnormals[fi] * w_area;
		double fw = math::clamp((double)m.face_uv_weight(fi), (double)MIN_UV_WEIGHT, (double)MAX_UV_WEIGHT);
		uv_weight_sum += fw * w_area;
		uv_weight_area += w_area;
	}
	if (total_corners < 3 || total_tris == 0) return;

	double chart_uv_weight = uv_weight_area > 0.0
		? math::clamp(uv_weight_sum / uv_weight_area, (double)MIN_UV_WEIGHT, (double)MAX_UV_WEIGHT)
		: 1.0;

	Vec3d n_avg = kmath::vec3d_safe_norm(avg_sum);
	if (n_avg.dot(n_avg) <= 0.5) n_avg = seed_normal;
	if (n_avg.dot(n_avg) <= 0.5) n_avg = { 0.0, 1.0, 0.0 };

	double min_dot = 1.0;
	foreach (fi : chart_faces)
	{
		double d = fnormals[fi].dot(n_avg);
		if (d < min_dot) min_dot = d;
	}
	bool is_planar = min_dot >= UV_PLANAR_COS_THRESH;

	// Build chart-local vertices by unioning corners across manifold internal edges.
	// This automatically splits any non-manifold pinch vertex touching two disconnected fans.
	sz[] corner_slots = alloc::new_array(tmem, sz, total_corners);
	uint[] corner_mesh_v = alloc::new_array(tmem, uint, total_corners);
	uint[] dsu_parent = alloc::new_array(tmem, uint, total_corners);
	for (sz i = 0; i < total_corners; i++) dsu_parent[i] = (uint)i;

	HashMap {ulong, sz} edge_idx_map;
	edge_idx_map.tinit(total_corners * 2 + 16);
	List {LocalHalfEdge} half_edges;
	half_edges.tinit(total_corners + 16);

	sz[] face_corner_off = alloc::new_array(tmem, sz, nf);
	sz cur_c = 0;
	for (sz cf = 0; cf < nf; cf++)
	{
		Face f = m.faces[chart_faces[cf]];
		face_corner_off[cf] = cur_c;
		if (f.count < 3) continue;

		for (sz k = 0; k < f.count; k++)
		{
			sz slot = f.start + k;
			corner_slots[cur_c + k] = slot;
			corner_mesh_v[cur_c + k] = m.face_verts[slot];
		}

		for (sz k = 0; k < f.count; k++)
		{
			uint c0 = (uint)(cur_c + k);
			uint c1 = (uint)(cur_c + (k + 1) % f.count);
			uint v0 = corner_mesh_v[c0];
			uint v1 = corner_mesh_v[c1];
			if (v0 == v1) continue;

			uint lo = v0 < v1 ? v0 : v1;
			ulong key = undirected_edge_key(v0, v1);
			sz ei;
			if (try existing = edge_idx_map[key])
			{
				ei = existing;
			}
			else
			{
				ei = half_edges.len();
				half_edges.push({});
				edge_idx_map[key] = ei;
			}

			LocalHalfEdge* he = &half_edges[ei];
			if (v0 == lo)
			{
				if (he.fwd_count == 0)
				{
					he.c0_fwd = c0;
					he.c1_fwd = c1;
				}
				he.fwd_count++;
			}
			else
			{
				if (he.rev_count == 0)
				{
					he.c0_rev = c0;
					he.c1_rev = c1;
				}
				he.rev_count++;
			}
		}

		cur_c += f.count;
	}

	foreach (he : half_edges)
	{
		if (he.fwd_count == 1 && he.rev_count == 1)
		{
			// v0 -> v1 on fwd pairs with v1 -> v0 on rev: c0_fwd == c1_rev (at v0), c1_fwd == c0_rev (at v1).
			uf_union(dsu_parent, he.c0_fwd, he.c1_rev);
			uf_union(dsu_parent, he.c1_fwd, he.c0_rev);
		}
	}

	sz[] root_to_lv = alloc::new_array(tmem, sz, total_corners);
	foreach (&r : root_to_lv) *r = -1;
	uint[] corner_lv = alloc::new_array(tmem, uint, total_corners);
	List {Vec3d} local_pos;
	local_pos.tinit(total_corners);

	for (sz c = 0; c < total_corners; c++)
	{
		uint root = uf_find(dsu_parent, (uint)c);
		if (root_to_lv[root] < 0)
		{
			root_to_lv[root] = local_pos.len();
			local_pos.push(m.verts[(sz)corner_mesh_v[c]]);
		}
		corner_lv[c] = (uint)root_to_lv[root];
	}

	sz n_v = local_pos.len();

	// Split curved non-disk charts (e.g. torus annuli with Euler != 1) into topological disks.
	if (!is_planar && depth < UV_MAX_SPLIT_DEPTH && nf > 2)
	{
		HashMap {ulong, bool} local_edges;
		local_edges.tinit(total_corners * 2 + 16);
		for (sz cf = 0; cf < nf; cf++)
		{
			Face f = m.faces[chart_faces[cf]];
			if (f.count < 3) continue;
			sz base = face_corner_off[cf];
			for (sz k = 0; k < f.count; k++)
			{
				uint a = corner_lv[base + k];
				uint b = corner_lv[base + (k + 1) % f.count];
				if (a != b) local_edges[undirected_edge_key(a, b)] = true;
			}
		}
		sz euler = n_v - (sz)local_edges.len() + nf;
		if (euler != 1)
		{
			split_chart_and_recurse(
				m, mesh_idx, fnormals, fareas,
				chart_faces, depth,
				charts, all_slots, all_uvs, all_tris);
			return;
		}
	}

	// Triangulate each face identically to `PolyMesh.triangulate`.
	List {LocalTri} tris;
	tris.tinit(total_tris);
	List {sz[3]} chart_tri_corners;
	chart_tri_corners.tinit(total_tris);
	sz[3][] face_tris = alloc::new_array(tmem, sz[3], max_face_tris);
	Vec3d[] pos_slice = local_pos.array_view();
	Vec3d[] mesh_verts = m.verts.array_view();

	for (sz cf = 0; cf < nf; cf++)
	{
		sz fi = chart_faces[cf];
		Face f = m.faces[fi];
		if (f.count < 3) continue;
		sz base = face_corner_off[cf];
		sz n_tris = triangulate_face_corners(mesh_verts, m.face_indices(fi), fnormals[fi], face_tris);
		for (sz ti = 0; ti < n_tris; ti++)
		{
			sz lc0 = base + face_tris[ti][0];
			sz lc1 = base + face_tris[ti][1];
			sz lc2 = base + face_tris[ti][2];
			chart_tri_corners.push({ lc0, lc1, lc2 });

			uint i0 = corner_lv[lc0];
			uint i1 = corner_lv[lc1];
			uint i2 = corner_lv[lc2];
			Vec3d e1 = pos_slice[i1] - pos_slice[i0];
			Vec3d e2 = pos_slice[i2] - pos_slice[i0];
			Vec3d cr = e1.cross(e2);
			double area_3d = 0.5 * math::sqrt(cr.dot(cr));
			tris.push({ .i0 = i0, .i1 = i1, .i2 = i2, .area_3d = area_3d });
		}
	}

	LocalTri[] tri_slice = tris.array_view();

	// Choose the safer projection normal between `n_avg` and `seed_normal` for zero-fold tangent projection.
	Vec3d n_proj = n_avg;
	if (!is_planar && seed_normal.dot(seed_normal) > 0.5)
	{
		double dot_avg = min_tri_normal_dot(pos_slice, tri_slice, n_avg);
		double dot_seed = min_tri_normal_dot(pos_slice, tri_slice, seed_normal);
		if (dot_seed > dot_avg) n_proj = seed_normal;
	}

	Vec2d[] proj_uv = alloc::new_array(tmem, Vec2d, n_v);
	project_chart_planar(pos_slice, n_proj, proj_uv);

	Vec2d[] chosen_uv = proj_uv;
	double chosen_uv_area = 0.0;
	bool valid = false;

	if (is_planar || n_v <= 3 || tri_slice.len <= 1)
	{
		valid = validate_and_orient_uvs(proj_uv, tri_slice, total_area_3d, &chosen_uv_area);
	}
	else
	{
		Vec2d[] lscm_uv = alloc::new_array(tmem, Vec2d, n_v);
		if (solve_chart_lscm(pos_slice, tri_slice, proj_uv, total_area_3d, lscm_uv, &chosen_uv_area))
		{
			chosen_uv = lscm_uv;
			valid = true;
		}
		else
		{
			valid = validate_and_orient_uvs(proj_uv, tri_slice, total_area_3d, &chosen_uv_area);
		}
	}

	// If a pathological curved chart folded under both LSCM and projection, bisect it further.
	if (!valid && nf > 1 && depth < UV_MAX_SPLIT_DEPTH)
	{
		split_chart_and_recurse(
			m, mesh_idx, fnormals, fareas,
			chart_faces, depth,
			charts, all_slots, all_uvs, all_tris);
		return;
	}

	// Ensure positive orientation even for degenerate fallback charts.
	if (!valid)
	{
		double sa = 0.0;
		foreach (t : tri_slice) sa += uv_tri_signed_area(chosen_uv[t.i0], chosen_uv[t.i1], chosen_uv[t.i2]);
		if (sa < 0.0)
		{
			foreach (&u : chosen_uv) u.y = -u.y;
			sa = -sa;
		}
		chosen_uv_area = sa;
	}

	double chart_w = 0.0;
	double chart_h = 0.0;
	orient_and_scale_chart(chosen_uv, total_area_3d, chosen_uv_area, chart_uv_weight, &chart_w, &chart_h);

	sz corner_start = all_slots.len();
	for (sz c = 0; c < total_corners; c++)
	{
		all_slots.push(corner_slots[c]);
		all_uvs.push(chosen_uv[corner_lv[c]]);
	}

	sz tri_start = all_tris.len();
	double chart_area = 0.0;
	foreach (tc : chart_tri_corners)
	{
		sz c0 = corner_start + tc[0];
		sz c1 = corner_start + tc[1];
		sz c2 = corner_start + tc[2];
		all_tris.push({ .c0 = c0, .c1 = c1, .c2 = c2 });
		chart_area += math::abs(uv_tri_signed_area((*all_uvs)[c0], (*all_uvs)[c1], (*all_uvs)[c2]));
	}

	charts.push({
		.mesh_idx = mesh_idx,
		.material = chart_mat,
		.corner_start = corner_start,
		.corner_count = total_corners,
		.tri_start = tri_start,
		.tri_count = all_tris.len() - tri_start,
		.width = chart_w,
		.height = chart_h,
		.area = chart_area,
	});
}

// Segment a single mesh into angle- and material-bounded charts, flatten each chart,
// and append its normalized UVs to the global atlas arrays.
fn void segment_and_flatten_mesh(
	PolyMesh* m,
	sz mesh_idx,
	double angle_deg,
	List {UvChart}* charts,
	List {sz}* all_slots,
	List {Vec2d}* all_uvs,
	List {ChartTri}* all_tris) @local => @pool()
{
	sz face_count = m.faces.len();
	if (face_count == 0 || m.verts.len() == 0) return;

	Vec3d[] fnormals = alloc::new_array(tmem, Vec3d, face_count);
	double[] fareas = alloc::new_array(tmem, double, face_count);
	FaceAreaOrder[] seed_order = alloc::new_array(tmem, FaceAreaOrder, face_count);

	for (sz fi = 0; fi < face_count; fi++)
	{
		fnormals[fi] = m.face_normal(fi);
		fareas[fi] = m.face_area(fi);
		seed_order[fi] = {
			.face_idx = fi,
			.area = fareas[fi],
			.normal = fnormals[fi],
			.centroid = face_centroid(m, fi),
		};
	}
	sort::quicksort(seed_order, &cmp_face_area_desc);

	// Within each near-equal-area band (e.g. symmetric rings on spheres, domes, cylinders),
	// seed front-facing (+Z) faces first so hero surfaces stay seamless and seams move to -Z.
	sz band_start = 0;
	while (band_start < face_count)
	{
		double min_band_area = seed_order[band_start].area * 0.85;
		sz band_end = band_start + 1;
		while (band_end < face_count && seed_order[band_end].area >= min_band_area)
		{
			band_end++;
		}
		if (band_end - band_start > 1)
		{
			sort::quicksort(seed_order[band_start : band_end - band_start], &cmp_face_front_desc);
		}
		band_start = band_end;
	}

	// Extract manifold-consistent shared edges.
	HashMap {ulong, uint} edge_map;
	edge_map.tinit(m.face_verts.len() + 16);
	List {SegEdge} edges;
	edges.tinit(m.face_verts.len() / 2 + 16);

	for (sz fi = 0; fi < face_count; fi++)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len < 3) continue;
		for (sz k = 0; k < loop.len; k++)
		{
			uint v0 = loop[k];
			uint v1 = loop[(k + 1) % loop.len];
			if (v0 == v1) continue;

			uint lo = v0 < v1 ? v0 : v1;
			ulong key = undirected_edge_key(v0, v1);

			uint ei;
			if (try existing = edge_map[key])
			{
				ei = existing;
			}
			else
			{
				ei = (uint)edges.len();
				edges.push({
					.face_left = -1,
					.face_right = -1,
				});
				edge_map[key] = ei;
			}

			SegEdge* e = &edges[(sz)ei];
			if (v0 == lo)
			{
				if (e.fwd_count == 0) e.face_left = fi;
				e.fwd_count++;
			}
			else
			{
				if (e.rev_count == 0) e.face_right = fi;
				e.rev_count++;
			}
		}
	}

	// Build face adjacency graph across edges meeting dihedral and material criteria.
	sz[] adj_head = alloc::new_array(tmem, sz, face_count);
	foreach (&h : adj_head) *h = -1;
	List {FaceAdjNode} adj_nodes;
	adj_nodes.tinit(edges.len() * 2 + 16);

	double cos_dihedral = math::cos(kmath::deg_to_rad(angle_deg));
	foreach (e : edges)
	{
		if (e.fwd_count != 1 || e.rev_count != 1) continue;
		if (e.face_left < 0 || e.face_right < 0 || e.face_left == e.face_right) continue;
		if (m.faces[e.face_left].material != m.faces[e.face_right].material) continue;

		// Split charts across large `uv_weight` jumps so high-priority faces never dilute into low-weight neighbors.
		double wa = math::clamp((double)m.face_uv_weight(e.face_left), (double)MIN_UV_WEIGHT, (double)MAX_UV_WEIGHT);
		double wb = math::clamp((double)m.face_uv_weight(e.face_right), (double)MIN_UV_WEIGHT, (double)MAX_UV_WEIGHT);
		if (math::max(wa, wb) > math::min(wa, wb) * UV_WEIGHT_SPLIT_RATIO) continue;

		Vec3d na = fnormals[e.face_left];
		Vec3d nb = fnormals[e.face_right];
		if (na.dot(na) <= 0.5 || nb.dot(nb) <= 0.5) continue;

		// Strict `< angle_deg`: keep sharp creases (e.g. 90 deg cube edges) split cleanly.
		if (na.dot(nb) <= cos_dihedral + 1e-9) continue;

		adj_nodes.push({ .neighbor = e.face_right, .next = adj_head[e.face_left] });
		adj_head[e.face_left] = adj_nodes.len() - 1;
		adj_nodes.push({ .neighbor = e.face_left, .next = adj_head[e.face_right] });
		adj_head[e.face_right] = adj_nodes.len() - 1;
	}

	// Cap angular spread from both seed and running chart normal so closed curved solids
	// (cylinders, spheres, tori, beveled boxes) split cleanly into fold-free open patches.
	double spread_cap = math::min(math::max(angle_deg * 1.4, UV_MIN_SPREAD_DEG), UV_MAX_SPREAD_DEG);
	double cos_spread = math::cos(kmath::deg_to_rad(spread_cap));

	bool[] visited = alloc::new_array(tmem, bool, face_count);
	List {sz} queue;
	queue.tinit(face_count);

	foreach (seed_item : seed_order)
	{
		sz seed = seed_item.face_idx;
		if (visited[seed]) continue;
		if (m.faces[seed].count < 3) continue;

		visited[seed] = true;
		queue.clear();
		queue.push(seed);

		Vec3d seed_n = fnormals[seed];
		double seed_w = math::clamp((double)m.face_uv_weight(seed), (double)MIN_UV_WEIGHT, (double)MAX_UV_WEIGHT);
		Vec3d avg_sum = seed_n * math::max(fareas[seed], 1e-12);

		sz qhead = 0;
		while (qhead < queue.len())
		{
			sz cur = queue[qhead++];
			for (sz node = adj_head[cur]; node >= 0; node = adj_nodes[node].next)
			{
				sz nb = adj_nodes[node].neighbor;
				if (visited[nb]) continue;

				double nb_w = math::clamp((double)m.face_uv_weight(nb), (double)MIN_UV_WEIGHT, (double)MAX_UV_WEIGHT);
				if (math::max(seed_w, nb_w) > math::min(seed_w, nb_w) * UV_WEIGHT_SPLIT_RATIO) continue;

				Vec3d nb_n = fnormals[nb];
				if (seed_n.dot(nb_n) < cos_spread) continue;

				Vec3d cur_avg = kmath::vec3d_safe_norm(avg_sum);
				if (cur_avg.dot(nb_n) < cos_spread) continue;

				visited[nb] = true;
				queue.push(nb);
				avg_sum += nb_n * math::max(fareas[nb], 1e-12);
			}
		}

		flatten_and_emit_chart(
			m, mesh_idx, fnormals, fareas,
			queue.array_view(), seed_n, 0,
			charts, all_slots, all_uvs, all_tris);
	}
}

// Try packing all charts at global scale `s` into `[0, bin_size]^2` using Skyline Bottom-Left.
// Each chart occupies `(s * w + m_eff, s * h + m_eff)` so actual charts get exact `m_eff` gutters.
fn bool pack_skyline_try(
	UvChart[] charts,
	ChartOrder[] order,
	double scale,
	double m_eff,
	double bin_size,
	PackPlacement[] out_placements,
	SkylineMetric metric = MIN_TOP) @local => @pool()
{
	List {SkylineSeg} sky;
	sky.tinit(charts.len * 2 + 8);
	List {SkylineSeg} next_sky;
	next_sky.tinit(charts.len * 2 + 8);
	sky.push({ .x = 0.0, .y = 0.0, .w = bin_size });

	foreach (ord : order)
	{
		sz ci = ord.chart_idx;
		UvChart ch = charts[ci];

		double best_top = double::max;
		double best_y = double::max;
		double best_x = double::max;
		double best_rw = 0.0;
		double best_rh = 0.0;
		bool best_rot = false;
		bool placed = false;

		int orient_count = math::abs(ch.width - ch.height) > 1e-9 ? 2 : 1;
		for (int rot = 0; rot < orient_count; rot++)
		{
			double rw = scale * (rot == 0 ? ch.width : ch.height) + m_eff;
			double rh = scale * (rot == 0 ? ch.height : ch.width) + m_eff;
			if (rw > bin_size + 1e-12 || rh > bin_size + 1e-12) continue;

			sz slen = sky.len();
			for (sz i = 0; i < slen; i++)
			{
				double x = sky[i].x;
				double x_end = x + rw;
				if (x_end > bin_size + 1e-12) break;

				double y_max = 0.0;
				for (sz k = i; k < slen; k++)
				{
					if (sky[k].x >= x_end - 1e-13) break;
					if (sky[k].y > y_max) y_max = sky[k].y;
				}

				double top = y_max + rh;
				if (top > bin_size + 1e-12) continue;

				bool better = false;
				if (!placed)
				{
					better = true;
				}
				else if (metric == MIN_TOP)
				{
					better = top < best_top - 1e-12
						|| (math::abs(top - best_top) <= 1e-12 && y_max < best_y - 1e-12)
						|| (math::abs(top - best_top) <= 1e-12 && math::abs(y_max - best_y) <= 1e-12 && x < best_x);
				}
				else
				{
					better = y_max < best_y - 1e-12
						|| (math::abs(y_max - best_y) <= 1e-12 && top < best_top - 1e-12)
						|| (math::abs(y_max - best_y) <= 1e-12 && math::abs(top - best_top) <= 1e-12 && x < best_x);
				}
				if (better)
				{
					placed = true;
					best_top = top;
					best_y = y_max;
					best_x = x;
					best_rw = rw;
					best_rh = rh;
					best_rot = (rot == 1);
				}
			}
		}

		if (!placed) return false;

		out_placements[ci] = {
			.origin_u = best_x + m_eff,
			.origin_v = best_y + m_eff,
			.rot = best_rot ? 1 : 0,
		};

		// Rebuild skyline with `[best_x, best_x + best_rw]` raised to `best_top`.
		double nx = best_x;
		double nx_end = best_x + best_rw;
		next_sky.clear();
		bool inserted = false;

		foreach (seg : sky)
		{
			double s0 = seg.x;
			double s1 = seg.x + seg.w;
			if (s1 <= nx + 1e-13)
			{
				next_sky.push(seg);
			}
			else if (s0 >= nx_end - 1e-13)
			{
				if (!inserted)
				{
					next_sky.push({ .x = nx, .y = best_top, .w = best_rw });
					inserted = true;
				}
				next_sky.push(seg);
			}
			else
			{
				if (s0 < nx - 1e-13)
				{
					next_sky.push({ .x = s0, .y = seg.y, .w = nx - s0 });
				}
				if (!inserted)
				{
					next_sky.push({ .x = nx, .y = best_top, .w = best_rw });
					inserted = true;
				}
				if (s1 > nx_end + 1e-13)
				{
					next_sky.push({ .x = nx_end, .y = seg.y, .w = s1 - nx_end });
				}
			}
		}
		if (!inserted)
		{
			next_sky.push({ .x = nx, .y = best_top, .w = best_rw });
		}

		sky.clear();
		foreach (seg : next_sky)
		{
			if (seg.w <= 1e-13) continue;
			if (sky.len() > 0 && math::abs(sky[^1].y - seg.y) <= 1e-12)
			{
				sky[^1].w += seg.w;
			}
			else
			{
				sky.push(seg);
			}
		}
	}

	return true;
}

fn void? validate_unwrap_args(double angle_deg, double margin) @local
{
	if (!math::is_finite(angle_deg) || angle_deg <= 0.0 || angle_deg > 180.0)
	{
		return INVALID_UV_ARGS~;
	}
	if (!math::is_finite(margin) || margin < 0.0 || margin > 0.2)
	{
		return INVALID_UV_ARGS~;
	}
}

fn double search_pack_scale(
	UvChart[] charts,
	ChartOrder[] order,
	double s_lo,
	double s_hi,
	double m_eff,
	double bin_size,
	PackPlacement[] placements,
	SkylineMetric metric = MIN_TOP) @local
{
	double lo = s_lo;
	double hi = s_hi;
	for (int iter = 0; iter < UV_PACK_BSEARCH_ITERS; iter++)
	{
		double mid = 0.5 * (lo + hi);
		if (pack_skyline_try(charts, order, mid, m_eff, bin_size, placements, metric))
		{
			lo = mid;
		}
		else
		{
			hi = mid;
		}
	}
	return lo;
}

// Orientation-preserving 90-degree CCW rotations (`det = +1`) mapping `[0, w] x [0, h]`
// onto `[0, w'] x [0, h']` without mirroring UV handedness.
fn Vec2d rotate_chart_uv(Vec2d uv, double w, double h, char rot) @local @inline
{
	switch (rot & 3)
	{
		case 1: return { h - uv.y, uv.x };
		case 2: return { w - uv.x, h - uv.y };
		case 3: return { uv.y, w - uv.x };
		default: return uv;
	}
}

// Conservatively rasterize one chart expanded by `half_pad` onto the `PACK_GRID_DIM` bitboard.
// Because every chart is expanded by `half_pad >= 0.5 * m_eff`, disjoint bitboards guarantee
// >= `m_eff` separation between any pair of triangles from different charts.
fn bool rasterize_chart_mask(
	UvChart ch,
	ChartTri[] all_tris,
	Vec2d[] all_uvs,
	double scale,
	double half_pad,
	char rot,
	ulong[] mask,
	int* out_cw,
	int* out_ch,
	int* out_ax,
	int* out_ay) @local
{
	double rw = scale * ((rot & 1) == 0 ? ch.width : ch.height);
	double rh = scale * ((rot & 1) == 0 ? ch.height : ch.width);
	int cw = (int)math::ceil((rw + 2.0 * half_pad) * (double)PACK_GRID_DIM);
	int ch_cells = (int)math::ceil((rh + 2.0 * half_pad) * (double)PACK_GRID_DIM);
	if (cw < 1) cw = 1;
	if (ch_cells < 1) ch_cells = 1;
	if (cw > PACK_GRID_DIM || ch_cells > PACK_GRID_DIM) return false;

	sz words_used = (sz)ch_cells * PACK_GRID_WORDS;
	foreach (&w : mask[:words_used]) *w = 0;

	double r = half_pad * (double)PACK_GRID_DIM;
	double s_g = scale * (double)PACK_GRID_DIM;

	for (sz ti = 0; ti < ch.tri_count; ti++)
	{
		ChartTri tri = all_tris[ch.tri_start + ti];
		Vec2d p0 = rotate_chart_uv(all_uvs[tri.c0], ch.width, ch.height, rot) * s_g + (Vec2d){ r, r };
		Vec2d p1 = rotate_chart_uv(all_uvs[tri.c1], ch.width, ch.height, rot) * s_g + (Vec2d){ r, r };
		Vec2d p2 = rotate_chart_uv(all_uvs[tri.c2], ch.width, ch.height, rot) * s_g + (Vec2d){ r, r };

		double sa = (p1.x - p0.x) * (p2.y - p0.y) - (p1.y - p0.y) * (p2.x - p0.x);
		if (sa < 0.0)
		{
			Vec2d tmp = p1;
			p1 = p2;
			p2 = tmp;
			sa = -sa;
		}

		int bx0 = math::clamp((int)math::floor(math::min(p0.x, math::min(p1.x, p2.x)) - r), 0, cw - 1);
		int bx1 = math::clamp((int)math::floor(math::max(p0.x, math::max(p1.x, p2.x)) + r), 0, cw - 1);
		int by0 = math::clamp((int)math::floor(math::min(p0.y, math::min(p1.y, p2.y)) - r), 0, ch_cells - 1);
		int by1 = math::clamp((int)math::floor(math::max(p0.y, math::max(p1.y, p2.y)) + r), 0, ch_cells - 1);

		if (sa <= 1e-10)
		{
			for (int cy = by0; cy <= by1; cy++)
			{
				sz row_off = (sz)cy * PACK_GRID_WORDS;
				for (int cx = bx0; cx <= bx1; cx++)
				{
					mask[row_off + (sz)(cx >> 6)] |= (1UL << (cx & 63));
				}
			}
			continue;
		}

		// Exact 2D SAT between the CCW triangle and the cell square expanded by `r`:
		// precompute each edge's inward normal and corner-bias constant once per triangle.
		double nx0 = -(p1.y - p0.y);
		double ny0 = p1.x - p0.x;
		double c0 = (((nx0 >= 0.0 ? 1.0 + r : -r) - p0.x) * nx0) + (((ny0 >= 0.0 ? 1.0 + r : -r) - p0.y) * ny0);
		double e0 = -1e-9 * (math::abs(nx0) + math::abs(ny0));

		double nx1 = -(p2.y - p1.y);
		double ny1 = p2.x - p1.x;
		double c1 = (((nx1 >= 0.0 ? 1.0 + r : -r) - p1.x) * nx1) + (((ny1 >= 0.0 ? 1.0 + r : -r) - p1.y) * ny1);
		double e1 = -1e-9 * (math::abs(nx1) + math::abs(ny1));

		double nx2 = -(p0.y - p2.y);
		double ny2 = p0.x - p2.x;
		double c2 = (((nx2 >= 0.0 ? 1.0 + r : -r) - p2.x) * nx2) + (((ny2 >= 0.0 ? 1.0 + r : -r) - p2.y) * ny2);
		double e2 = -1e-9 * (math::abs(nx2) + math::abs(ny2));

		for (int cy = by0; cy <= by1; cy++)
		{
			sz row_off = (sz)cy * PACK_GRID_WORDS;
			double yc0 = (double)cy * ny0 + c0;
			double yc1 = (double)cy * ny1 + c1;
			double yc2 = (double)cy * ny2 + c2;
			for (int cx = bx0; cx <= bx1; cx++)
			{
				if ((double)cx * nx0 + yc0 >= e0
					&& (double)cx * nx1 + yc1 >= e1
					&& (double)cx * nx2 + yc2 >= e2)
				{
					mask[row_off + (sz)(cx >> 6)] |= (1UL << (cx & 63));
				}
			}
		}
	}

	// Pick the densest row as the anchor so collisions reject early and empty-bit jumps skip full rows.
	int best_pop = 0;
	int ay = 0;
	int ax = 0;
	int cwords = (cw + 63) >> 6;
	for (int cy = 0; cy < ch_cells; cy++)
	{
		sz row_off = (sz)cy * PACK_GRID_WORDS;
		int pop = 0;
		for (int w = 0; w < cwords; w++) pop += mask[row_off + (sz)w].popcount();
		if (pop > best_pop)
		{
			best_pop = pop;
			ay = cy;
		}
	}
	if (best_pop == 0)
	{
		mask[0] = 1UL;
	}
	else
	{
		sz row_off = (sz)ay * PACK_GRID_WORDS;
		for (int w = 0; w < cwords; w++)
		{
			if (mask[row_off + (sz)w] != 0)
			{
				ax = (w << 6) + mask[row_off + (sz)w].ctz();
				break;
			}
		}
	}

	*out_cw = cw;
	*out_ch = ch_cells;
	*out_ax = ax;
	*out_ay = ay;
	return true;
}

fn bool bitboard_row_collides(
	ulong[] atlas,
	sz atlas_row,
	ulong[] cmask,
	sz chart_row,
	int cwords,
	int word_shift,
	int bit_shift,
	int inv_shift) @local @inline
{
	if (bit_shift == 0)
	{
		for (int w = 0; w < cwords; w++)
		{
			if ((atlas[atlas_row + (sz)(word_shift + w)] & cmask[chart_row + (sz)w]) != 0) return true;
		}
		return false;
	}
	for (int w = 0; w < cwords; w++)
	{
		ulong m = cmask[chart_row + (sz)w];
		if (m == 0) continue;
		if ((atlas[atlas_row + (sz)(word_shift + w)] & (m << bit_shift)) != 0) return true;
		if (word_shift + w + 1 < PACK_GRID_WORDS
			&& (atlas[atlas_row + (sz)(word_shift + w + 1)] & (m >> inv_shift)) != 0)
		{
			return true;
		}
	}
	return false;
}

fn bool bitboard_collides(
	ulong[] atlas,
	ulong[] cmask,
	int cwords,
	int ch_cells,
	int gx,
	int gy,
	int ay) @local @inline
{
	int word_shift = gx >> 6;
	int bit_shift = gx & 63;
	int inv_shift = 64 - bit_shift;

	if (bitboard_row_collides(
		atlas, (sz)(gy + ay) * PACK_GRID_WORDS,
		cmask, (sz)ay * PACK_GRID_WORDS,
		cwords, word_shift, bit_shift, inv_shift))
	{
		return true;
	}
	for (int r = 0; r < ch_cells; r++)
	{
		if (r == ay) continue;
		if (bitboard_row_collides(
			atlas, (sz)(gy + r) * PACK_GRID_WORDS,
			cmask, (sz)r * PACK_GRID_WORDS,
			cwords, word_shift, bit_shift, inv_shift))
		{
			return true;
		}
	}
	return false;
}

fn void bitboard_stamp(
	ulong[] atlas,
	ulong[] cmask,
	int cwords,
	int ch_cells,
	int gx,
	int gy) @local
{
	int word_shift = gx >> 6;
	int bit_shift = gx & 63;
	int inv_shift = 64 - bit_shift;

	for (int r = 0; r < ch_cells; r++)
	{
		sz a_row = (sz)(gy + r) * PACK_GRID_WORDS;
		sz c_row = (sz)r * PACK_GRID_WORDS;
		if (bit_shift == 0)
		{
			for (int w = 0; w < cwords; w++)
			{
				atlas[a_row + (sz)(word_shift + w)] |= cmask[c_row + (sz)w];
			}
		}
		else
		{
			for (int w = 0; w < cwords; w++)
			{
				ulong m = cmask[c_row + (sz)w];
				if (m == 0) continue;
				atlas[a_row + (sz)(word_shift + w)] |= (m << bit_shift);
				if (word_shift + w + 1 < PACK_GRID_WORDS)
				{
					atlas[a_row + (sz)(word_shift + w + 1)] |= (m >> inv_shift);
				}
			}
		}
	}
}

// Scan atlas rows in bottom-left order for the first non-colliding cell placement of `cur_mask`.
// The first valid row already gives the minimum possible `top = gy + ch_cells` for this orientation.
fn bool pack_shape_find_first_fit(
	ulong[] atlas,
	ulong[] cur_mask,
	int cw,
	int ch_cells,
	int ax,
	int ay,
	int max_y,
	int stride,
	int* out_gx,
	int* out_gy) @local
{
	int cwords = (cw + 63) >> 6;
	int min_bit = ax;
	int max_bit = ax + (PACK_GRID_DIM - cw);
	int w_lo = min_bit >> 6;
	int w_hi = max_bit >> 6;
	ulong lo_mask = ~0UL << (min_bit & 63);
	int hi_rem = max_bit & 63;
	ulong hi_mask = hi_rem < 63 ? ((1UL << (hi_rem + 1)) - 1UL) : ~0UL;

	for (int gy = 0; gy <= max_y; gy += stride)
	{
		sz anchor_row = (sz)(gy + ay) * PACK_GRID_WORDS;
		for (int w = w_lo; w <= w_hi; w++)
		{
			ulong empty = ~atlas[anchor_row + (sz)w];
			if (w == w_lo) empty &= lo_mask;
			if (w == w_hi) empty &= hi_mask;

			while (empty != 0)
			{
				int bit = empty.ctz();
				empty &= empty - 1;
				int gx = ((w << 6) + bit) - ax;
				if (stride > 1 && (gx & (stride - 1)) != 0) continue;
				if (bitboard_collides(atlas, cur_mask, cwords, ch_cells, gx, gy, ay)) continue;

				*out_gx = gx;
				*out_gy = gy;
				return true;
			}
		}
	}
	return false;
}

fn bool pack_shape_place_chart(
	UvChart ch,
	sz chart_count,
	ChartTri[] all_tris,
	Vec2d[] all_uvs,
	double scale,
	double half_pad,
	double inv_g,
	ulong[] atlas,
	ulong[] cur_mask,
	ulong[] best_mask,
	PackPlacement* out_placement) @local
{
	if (scale * math::max(ch.width, ch.height) + 2.0 * half_pad > 1.0 + 1e-9) return false;

	double bbox_area = ch.width * ch.height;
	bool is_rect = bbox_area <= 1e-18 || (ch.area / bbox_area) > 0.92;
	int orient_count = is_rect ? (math::abs(ch.width - ch.height) > 1e-9 ? 2 : 1) : 4;

	int best_top = PACK_GRID_DIM + 1;
	int best_y = PACK_GRID_DIM + 1;
	int best_x = PACK_GRID_DIM + 1;
	int best_cw = 0;
	int best_ch = 0;
	char best_rot = 0;
	bool placed = false;

	for (int rot = 0; rot < orient_count; rot++)
	{
		int cw;
		int ch_cells;
		int ax;
		int ay;
		if (!rasterize_chart_mask(
			ch, all_tris, all_uvs, scale, half_pad, (char)rot,
			cur_mask, &cw, &ch_cells, &ax, &ay))
		{
			continue;
		}

		int max_y = PACK_GRID_DIM - ch_cells;
		if (placed && best_top - ch_cells < max_y) max_y = best_top - ch_cells;
		if (max_y < 0) continue;

		int stride = 1;
		if (is_rect)
		{
			if (chart_count >= 32 && cw > 32 && ch_cells > 32) stride = 2;
			if (chart_count >= 64 && cw > 96 && ch_cells > 96) stride = 4;
		}

		int gx;
		int gy;
		if (!pack_shape_find_first_fit(atlas, cur_mask, cw, ch_cells, ax, ay, max_y, stride, &gx, &gy))
		{
			continue;
		}

		int top = gy + ch_cells;
		if (!placed
			|| top < best_top
			|| (top == best_top && gy < best_y)
			|| (top == best_top && gy == best_y && gx < best_x))
		{
			placed = true;
			best_top = top;
			best_y = gy;
			best_x = gx;
			best_cw = cw;
			best_ch = ch_cells;
			best_rot = (char)rot;
			sz used = (sz)ch_cells * PACK_GRID_WORDS;
			best_mask[:used] = cur_mask[:used];
		}
	}

	if (!placed) return false;
	bitboard_stamp(atlas, best_mask, (best_cw + 63) >> 6, best_ch, best_x, best_y);
	*out_placement = {
		.origin_u = (double)best_x * inv_g + half_pad,
		.origin_v = (double)best_y * inv_g + half_pad,
		.rot = best_rot,
	};
	return true;
}

// Try packing exact chart silhouettes onto a `PACK_GRID_DIM^2` bitboard so charts nest inside
// hollow frames, arches, L-brackets, and organic concavities while preserving `>= m_eff` gutters.
fn bool pack_shape_try(
	UvChart[] charts,
	ChartTri[] all_tris,
	Vec2d[] all_uvs,
	ChartOrder[] order,
	double scale,
	double m_eff,
	PackPlacement[] out_placements) @local => @pool()
{
	sz board_words = (sz)PACK_GRID_DIM * PACK_GRID_WORDS;
	ulong[] atlas = alloc::new_array(tmem, ulong, board_words);
	ulong[] cur_mask = alloc::new_array(tmem, ulong, board_words);
	ulong[] best_mask = alloc::new_array(tmem, ulong, board_words);

	double half_pad = 0.5 * m_eff + 1e-5;
	double inv_g = 1.0 / (double)PACK_GRID_DIM;

	foreach (ord : order)
	{
		sz ci = ord.chart_idx;
		if (!pack_shape_place_chart(
			charts[ci], charts.len, all_tris, all_uvs, scale, half_pad, inv_g,
			atlas, cur_mask, best_mask, &out_placements[ci]))
		{
			return false;
		}
	}

	return true;
}

// Pack `charts` into `[0, 1]^2` with gutter `margin` and scatter packed UVs into `meshes`.
fn void? pack_charts_into_unit_square(
	PolyMesh*[] meshes,
	UvChart[] charts,
	sz[] all_slots,
	Vec2d[] all_uvs,
	ChartTri[] all_tris,
	double margin) @local => @pool()
{
	sz n_charts = charts.len;
	if (n_charts == 0) return;

	ChartOrder[] best_order = alloc::new_array(tmem, ChartOrder, n_charts);
	double max_dim = 0.0;
	double sum_bbox_area = 0.0;
	double sum_tri_area = 0.0;
	double sum_perim_half = 0.0;
	for (sz i = 0; i < n_charts; i++)
	{
		UvChart c = charts[i];
		best_order[i] = { .chart_idx = i, .height = c.height, .width = c.width };
		if (c.width > max_dim) max_dim = c.width;
		if (c.height > max_dim) max_dim = c.height;
		sum_bbox_area += c.width * c.height;
		sum_tri_area += c.area;
		sum_perim_half += c.width + c.height;
	}
	sort::quicksort(best_order, &cmp_chart_order_desc);

	PackPlacement[] placements = alloc::new_array(tmem, PackPlacement, n_charts);

	// Clamp effective margin when many small or thin charts would let gutters starve the scale,
	// while keeping a clean positive gutter so charts of the same atlas never overlap.
	double m_eff = margin;
	if (n_charts > 1 && m_eff > 0.0)
	{
		double grid_slots = math::ceil(math::sqrt((double)n_charts)) + 1.0;
		double max_gutter = 0.22 / grid_slots;
		if (max_dim > 1e-12 && sum_bbox_area > 1e-18 && sum_perim_half > 1e-12)
		{
			double s_est = math::min(1.0 / max_dim, 1.0 / math::sqrt(sum_bbox_area));
			double uv_perim_half = s_est * sum_perim_half;
			if (uv_perim_half > 1e-12)
			{
				double perim_gutter = 0.30 / uv_perim_half;
				if (perim_gutter < max_gutter) max_gutter = perim_gutter;
			}
		}
		double gutter_floor = math::min(margin, 5e-4);
		if (max_gutter < gutter_floor) max_gutter = gutter_floor;
		if (m_eff > max_gutter) m_eff = max_gutter;
	}

	double bin_size = 1.0 - m_eff;
	while (m_eff > 1e-6 && !pack_skyline_try(charts, best_order, 0.0, m_eff, bin_size, placements))
	{
		m_eff *= 0.5;
		bin_size = 1.0 - m_eff;
	}
	if (!pack_skyline_try(charts, best_order, 0.0, m_eff, bin_size, placements))
	{
		m_eff = 0.0;
		bin_size = 1.0;
		if (!pack_skyline_try(charts, best_order, 0.0, m_eff, bin_size, placements))
		{
			return UV_UNWRAP_FAILED~;
		}
	}

	double s_hi = 1.0;
	if (max_dim > 1e-12)
	{
		double bound_dim = math::max(bin_size - m_eff, 0.0) / max_dim;
		double bound_area = sum_bbox_area > 1e-18 ? (bin_size / math::sqrt(sum_bbox_area)) : bound_dim;
		s_hi = math::min(bound_dim, bound_area);
	}

	SkylineMetric best_metric = MIN_TOP;
	double best_s = search_pack_scale(charts, best_order, 0.0, s_hi, m_eff, bin_size, placements, best_metric);

	// Probe alternate sort orders and placement metrics, binary-searching only if they strictly improve `best_s`.
	if (n_charts > 2 && best_s > 0.0 && best_s < s_hi * (1.0 - 1e-5))
	{
		ChartOrderCmp[4] alt_cmps = {
			&cmp_chart_order_area_desc,
			&cmp_chart_order_width_desc,
			&cmp_chart_order_max_side_desc,
			&cmp_chart_order_perim_desc,
		};
		ChartOrder[] alt_order = alloc::new_array(tmem, ChartOrder, n_charts);
		foreach (cmp : alt_cmps)
		{
			for (sz i = 0; i < n_charts; i++) alt_order[i] = best_order[i];
			sort::quicksort(alt_order, cmp);

			double probe = math::min(s_hi, best_s * (1.0 + 1e-4));
			if (!pack_skyline_try(charts, alt_order, probe, m_eff, bin_size, placements, MIN_TOP)) continue;

			double cand_s = search_pack_scale(charts, alt_order, probe, s_hi, m_eff, bin_size, placements, MIN_TOP);
			if (cand_s > best_s)
			{
				best_s = cand_s;
				best_metric = MIN_TOP;
				for (sz i = 0; i < n_charts; i++) best_order[i] = alt_order[i];
				if (best_s >= s_hi * (1.0 - 1e-5)) break;
			}
		}

		if (best_s < s_hi * (1.0 - 1e-5))
		{
			// Probe winning order first, then area_desc and max_side_desc, under MIN_Y_LOW.
			for (sz p = 0; p < 3; p++)
			{
				for (sz i = 0; i < n_charts; i++) alt_order[i] = best_order[i];
				if (p == 1) sort::quicksort(alt_order, &cmp_chart_order_area_desc);
				if (p == 2) sort::quicksort(alt_order, &cmp_chart_order_max_side_desc);

				double probe = math::min(s_hi, best_s * (1.0 + 1e-4));
				if (!pack_skyline_try(charts, alt_order, probe, m_eff, bin_size, placements, MIN_Y_LOW)) continue;

				double cand_s = search_pack_scale(charts, alt_order, probe, s_hi, m_eff, bin_size, placements, MIN_Y_LOW);
				if (cand_s > best_s)
				{
					best_s = cand_s;
					best_metric = MIN_Y_LOW;
					for (sz i = 0; i < n_charts; i++) best_order[i] = alt_order[i];
					if (best_s >= s_hi * (1.0 - 1e-5)) break;
				}
			}
		}
	}

	// Pull back a hair from Skyline's binary-search boundary so float32 rounding never causes contact.
	double s_final = best_s * (1.0 - 1e-6);
	if (!pack_skyline_try(charts, best_order, s_final, m_eff, bin_size, placements, best_metric))
	{
		s_final = best_s;
		if (!pack_skyline_try(charts, best_order, s_final, m_eff, bin_size, placements, best_metric))
		{
			return UV_UNWRAP_FAILED~;
		}
	}

	// When charts have concave/hollow waste or Skyline left room on the table, try exact-shape
	// bitboard packing with Skyline as a strict lower bound so coverage can only improve.
	double sky_cov = s_final * s_final * sum_tri_area;
	double shape_fill = sum_bbox_area > 1e-18 ? sum_tri_area / sum_bbox_area : 1.0;
	double half_pad = 0.5 * m_eff + 1e-5;
	double shape_dim_hi = max_dim > 1e-12 ? math::max(1.0 - 2.0 * half_pad, 0.0) / max_dim : 1.0;
	double shape_area_hi = sum_tri_area > 1e-18 ? 1.0 / math::sqrt(sum_tri_area) : shape_dim_hi;
	double shape_hi = math::min(shape_dim_hi, shape_area_hi);

	if (n_charts > 1
		&& s_final > 0.0
		&& sky_cov < 0.90
		&& shape_hi > s_final * 1.01
		&& (shape_fill < 0.96 || s_final < s_hi * 0.96))
	{
		ChartOrderCmp[3] shape_cmps = {
			&cmp_chart_order_area_desc,
			&cmp_chart_order_width_desc,
			&cmp_chart_order_max_side_desc,
		};
		ChartOrder[] shape_order = alloc::new_array(tmem, ChartOrder, n_charts);
		PackPlacement[] cand_placements = alloc::new_array(tmem, PackPlacement, n_charts);

		foreach (cmp : shape_cmps)
		{
			for (sz i = 0; i < n_charts; i++) shape_order[i] = best_order[i];
			sort::quicksort(shape_order, cmp);

			double probe = math::min(shape_hi, s_final * 1.01);
			if (!pack_shape_try(charts, all_tris, all_uvs, shape_order, probe, m_eff, cand_placements))
			{
				continue;
			}
			s_final = probe;
			placements[..] = cand_placements[..];

			double lo = probe;
			double hi = shape_hi;
			for (int iter = 0; iter < PACK_SHAPE_BSEARCH_ITERS; iter++)
			{
				double mid = 0.5 * (lo + hi);
				if (pack_shape_try(charts, all_tris, all_uvs, shape_order, mid, m_eff, cand_placements))
				{
					lo = mid;
					if (mid > s_final)
					{
						s_final = mid;
						placements[..] = cand_placements[..];
					}
				}
				else
				{
					hi = mid;
				}
			}
		}
	}

	for (sz ci = 0; ci < n_charts; ci++)
	{
		UvChart ch = charts[ci];
		PackPlacement pl = placements[ci];
		PolyMesh* m = meshes[ch.mesh_idx];

		for (sz k = 0; k < ch.corner_count; k++)
		{
			sz g = ch.corner_start + k;
			Vec2d ruv = rotate_chart_uv(all_uvs[g], ch.width, ch.height, pl.rot);
			float u = math::clamp((float)(pl.origin_u + s_final * ruv.x), 0.0f, 1.0f);
			float v = math::clamp((float)(pl.origin_v + s_final * ruv.y), 0.0f, 1.0f);
			m.uvs[all_slots[g]] = { u, v };
		}
	}
}

<*
 Parse a case-insensitive UV projection mode name (`box`, `planar`, `cylindrical`, or `slope`).

 @param [in] name : "Projection mode name"

 @return "Parsed projection mode"
 @return? INVALID_UV_ARGS
*>
fn UvProjection? parse_uv_projection(String name) => @pool()
{
	String lower = name.to_lower_tcopy();
	switch (lower)
	{
		case "box":         return BOX;
		case "planar":      return PLANAR;
		case "cylindrical": return CYLINDRICAL;
		case "slope":       return SLOPE;
		default:            return INVALID_UV_ARGS~;
	}
}

<*
 Compute `{ cos(deg), sin(deg) }`, snapping values within `1e-14` of `0`, `1`, or `-1`
 so axis-aligned UV rotations stay exact.

 @param deg : "CCW rotation angle in degrees"

 @return "`{ cos, sin }` unit pair"
*>
fn Vec2d uv_rot_sincos_deg(double deg)
{
	if (deg == 0.0) return { 1.0, 0.0 };
	double rad = kmath::deg_to_rad(deg);
	double ca = math::cos(rad);
	double sa = math::sin(rad);
	if (math::abs(ca) < 1e-14) ca = 0.0;
	if (math::abs(sa) < 1e-14) sa = 0.0;
	if (math::abs(ca - 1.0) < 1e-14) ca = 1.0;
	if (math::abs(ca + 1.0) < 1e-14) ca = -1.0;
	if (math::abs(sa - 1.0) < 1e-14) sa = 1.0;
	if (math::abs(sa + 1.0) < 1e-14) sa = -1.0;
	return { ca, sa };
}

<*
 Build a boolean mask of faces with `count >= 3` matching `sel` (or all valid faces
 when `sel == null || sel.kind == ALL`).

 @param [&in] m : "Mesh to inspect"
 @param [in] sel : "Optional face selector (`null` or `ALL` selects all valid faces)"
 @param [&inout] allocator : "Allocator for the returned mask slice"
 @param [&out] out_count : "Receives the number of active faces"

 @return "Boolean slice of length `m.faces.len()` (empty when `m` has no faces)"
*>
fn bool[] uv_resolve_active_faces(PolyMesh* m, FaceSelector* sel, Allocator allocator, sz* out_count)
{
	sz face_count = m.faces.len();
	*out_count = 0;
	if (face_count == 0) return {};

	bool[] active = alloc::new_array(allocator, bool, face_count);
	sz count = 0;
	if (sel == null || sel.kind == ALL)
	{
		for (sz fi = 0; fi < face_count; fi++)
		{
			if (m.faces[fi].count >= 3)
			{
				active[fi] = true;
				count++;
			}
		}
	}
	else
	{
		List {sz} matched = select_faces(m, *sel, allocator);
		defer matched.free();
		foreach (fi : matched)
		{
			if (m.faces[fi].count >= 3 && !active[fi])
			{
				active[fi] = true;
				count++;
			}
		}
	}
	*out_count = count;
	return active;
}

<*
 Collect vertex-connected islands of active faces into CSR arrays (`out_faces` and
 `out_offsets`). Scratch arrays use `tmem`, so callers should run inside `@pool()`.

 @param [&in] m : "Mesh containing faces and topology"
 @param [in] active : "Per-face mask of length `m.faces.len()`"
 @param [&inout] out_faces : "Initialized list receiving concatenated island face indices"
 @param [&inout] out_offsets : "Initialized list receiving `n_islands + 1` slice offsets"
*>
fn void uv_collect_islands(
	PolyMesh* m,
	bool[] active,
	List {sz}* out_faces,
	List {sz}* out_offsets)
{
	out_faces.clear();
	out_offsets.clear();
	out_offsets.push(0);

	sz face_count = m.faces.len();
	sz vert_count = m.verts.len();
	sz total_corners = m.face_verts.len();
	if (face_count == 0 || vert_count == 0 || total_corners == 0) return;

	// Build vertex-to-active-face incidence chains once for O(V + F + corners) traversal.
	sz[] vert_head = alloc::new_array(tmem, sz, vert_count);
	foreach (&h : vert_head) *h = -1;
	sz[] corner_next = alloc::new_array(tmem, sz, total_corners);
	sz[] corner_face = alloc::new_array(tmem, sz, total_corners);

	for (sz fi = 0; fi < face_count; fi++)
	{
		if (!active[fi]) continue;
		Face f = m.faces[fi];
		for (sz ci = 0; ci < f.count; ci++)
		{
			sz slot = f.start + ci;
			uint vi = m.face_verts[slot];
			if ((sz)vi >= vert_count) continue;
			corner_next[slot] = vert_head[vi];
			corner_face[slot] = fi;
			vert_head[vi] = slot;
		}
	}

	bool[] visited = alloc::new_array(tmem, bool, face_count);
	List {sz} queue;
	queue.tinit(face_count);

	for (sz start_fi = 0; start_fi < face_count; start_fi++)
	{
		if (!active[start_fi] || visited[start_fi]) continue;

		visited[start_fi] = true;
		queue.clear();
		queue.push(start_fi);

		for (sz qh = 0; qh < queue.len(); qh++)
		{
			sz cur = queue[qh];
			uint[] loop = m.face_indices(cur);
			foreach (vi : loop)
			{
				if ((sz)vi >= vert_count) continue;
				sz head = vert_head[vi];
				vert_head[vi] = -1;
				for (sz c = head; c >= 0; c = corner_next[c])
				{
					sz nb = corner_face[c];
					if (!visited[nb])
					{
						visited[nb] = true;
						queue.push(nb);
					}
				}
			}
		}

		foreach (fi : queue) out_faces.push(fi);
		out_offsets.push(out_faces.len());
	}
}

fn Vec2f uv_finalize_projected(
	double u,
	double v,
	Vec2d cs,
	bool do_rot,
	double su,
	double sv,
	bool flip_u,
	bool flip_v,
	Vec2d offset) @local @inline
{
	if (do_rot)
	{
		double ru = u * cs.x - v * cs.y;
		double rv = u * cs.y + v * cs.x;
		u = ru;
		v = rv;
	}
	u *= su;
	v *= sv;
	if (flip_u) u = -u;
	if (flip_v) v = -v;
	u += offset.x;
	v += offset.y;
	return { (float)u, (float)v };
}

<*
 Assign parametric UVs to active face corners of `m` using box (triplanar), planar,
 seam-corrected cylindrical, or slope projection.

 Per-corner transform order is: project in raw coordinates -> rotate CCW by `rot_deg`
 -> multiply by `(su, sv)` -> `flip_u` (`-u`) -> `flip_v` (`-v`) -> add `offset`.

 @param [&inout] m : "Mesh whose `uvs` buffer will be populated"
 @param proj : "Projection mode"
 @param scale : "Uniform UV coordinate multiplier (> 0, finite)"
 @param axis : "Principal axis for `PLANAR` and `CYLINDRICAL` projections"
 @param flip_v : "Negate V for glTF top-down texture coordinates"
 @param offset : "Additive UV coordinate offset `(du, dv)` applied after projection"
 @param scale_uv : "Optional per-axis UV scale `(su, sv)`; components `== 0` fall back to `scale`"
 @param rot_deg : "CCW rotation in degrees applied after projection (finite)"
 @param flip_u : "Negate U after scaling"
 @param [in] sel : "Optional face selector; `null` or `ALL` projects every face"

 @return? INVALID_UV_ARGS
*>
fn void? op_uv_project(
	PolyMesh* m,
	UvProjection proj,
	double scale = 1.0,
	Axis axis = Y,
	bool flip_v = false,
	Vec2d offset = { 0.0, 0.0 },
	Vec2d scale_uv = { 0.0, 0.0 },
	double rot_deg = 0.0,
	bool flip_u = false,
	FaceSelector* sel = null) => @pool()
{
	if (!math::is_finite(scale) || scale <= 0.0
		|| !math::is_finite(offset.x) || !math::is_finite(offset.y)
		|| !math::is_finite(scale_uv.x) || !math::is_finite(scale_uv.y)
		|| scale_uv.x < 0.0 || scale_uv.y < 0.0
		|| !math::is_finite(rot_deg))
	{
		return INVALID_UV_ARGS~;
	}

	double su = scale_uv.x > 0.0 ? scale_uv.x : scale;
	double sv = scale_uv.y > 0.0 ? scale_uv.y : scale;
	if (su <= 0.0 || sv <= 0.0) return INVALID_UV_ARGS~;

	sz total_corners = m.face_verts.len();
	sz face_count = m.faces.len();
	bool has_sel = sel != null && sel.kind != ALL;
	if (!has_sel)
	{
		m.uvs.clear();
		m.uvs_auto = false;
	}
	if (face_count == 0 || total_corners == 0) return;

	sz active_count = 0;
	bool[] active = uv_resolve_active_faces(m, sel, tmem, &active_count);
	if (active_count == 0) return;

	if (has_sel)
	{
		if (!m.has_uvs()) m.fill_box_uvs_range(0, 1.0);
	}
	else
	{
		m.uvs.reserve(total_corners);
		for (sz i = 0; i < total_corners; i++) m.uvs.push({ 0.0f, 0.0f });
	}

	bool do_rot = rot_deg != 0.0;
	Vec2d cs = do_rot ? uv_rot_sincos_deg(rot_deg) : (Vec2d){ 1.0, 0.0 };

	switch (proj)
	{
		case BOX:
			for (sz fi = 0; fi < face_count; fi++)
			{
				if (!active[fi]) continue;
				Face f = m.faces[fi];
				Vec3d n = m.face_normal(fi);
				double ax = math::abs(n.x);
				double ay = math::abs(n.y);
				double az = math::abs(n.z);
				for (sz ci = 0; ci < f.count; ci++)
				{
					sz slot = f.start + ci;
					Vec3d p = m.verts[(sz)m.face_verts[slot]];
					double u;
					double v;
					if (ax >= ay && ax >= az)
					{
						u = n.x >= 0.0 ? -p.z : p.z;
						v = p.y;
					}
					else if (ay >= az)
					{
						u = p.x;
						v = n.y >= 0.0 ? -p.z : p.z;
					}
					else
					{
						u = n.z >= 0.0 ? p.x : -p.x;
						v = p.y;
					}
					m.uvs[slot] = uv_finalize_projected(u, v, cs, do_rot, su, sv, flip_u, flip_v, offset);
				}
			}

		case PLANAR:
			Vec3d e_u;
			Vec3d e_v;
			switch (axis)
			{
				case X:
					e_u = { 0.0, 0.0, -1.0 };
					e_v = { 0.0, 1.0, 0.0 };
				case Y:
					e_u = { 1.0, 0.0, 0.0 };
					e_v = { 0.0, 0.0, -1.0 };
				case Z:
					e_u = { 1.0, 0.0, 0.0 };
					e_v = { 0.0, 1.0, 0.0 };
			}
			for (sz fi = 0; fi < face_count; fi++)
			{
				if (!active[fi]) continue;
				Face f = m.faces[fi];
				for (sz ci = 0; ci < f.count; ci++)
				{
					sz slot = f.start + ci;
					Vec3d p = m.verts[(sz)m.face_verts[slot]];
					m.uvs[slot] = uv_finalize_projected(p.dot(e_u), p.dot(e_v), cs, do_rot, su, sv, flip_u, flip_v, offset);
				}
			}

		case CYLINDRICAL:
			Vec3d e_r0;
			Vec3d e_r1;
			Vec3d e_ax;
			switch (axis)
			{
				case X:
					e_r0 = { 0.0, -1.0, 0.0 };
					e_r1 = { 0.0, 0.0, -1.0 };
					e_ax = { 1.0, 0.0, 0.0 };
				case Y:
					e_r0 = { 1.0, 0.0, 0.0 };
					e_r1 = { 0.0, 0.0, -1.0 };
					e_ax = { 0.0, 1.0, 0.0 };
				case Z:
					e_r0 = { 1.0, 0.0, 0.0 };
					e_r1 = { 0.0, 1.0, 0.0 };
					e_ax = { 0.0, 0.0, 1.0 };
			}

			Vec3d center;
			double max_r = 1e-6;
			if (has_sel)
			{
				Aabb3d box;
				for (sz fi = 0; fi < face_count; fi++)
				{
					if (!active[fi]) continue;
					Face f = m.faces[fi];
					for (sz ci = 0; ci < f.count; ci++)
					{
						box.expand(m.verts[(sz)m.face_verts[f.start + ci]]);
					}
				}
				center = box.center();
				for (sz fi = 0; fi < face_count; fi++)
				{
					if (!active[fi]) continue;
					Face f = m.faces[fi];
					for (sz ci = 0; ci < f.count; ci++)
					{
						Vec3d d = m.verts[(sz)m.face_verts[f.start + ci]] - center;
						double rx = d.dot(e_r0);
						double ry = d.dot(e_r1);
						double r = math::sqrt(rx * rx + ry * ry);
						if (r > max_r) max_r = r;
					}
				}
			}
			else
			{
				center = m.aabb().center();
				foreach (vp : m.verts)
				{
					Vec3d d = vp - center;
					double rx = d.dot(e_r0);
					double ry = d.dot(e_r1);
					double r = math::sqrt(rx * rx + ry * ry);
					if (r > max_r) max_r = r;
				}
			}
			double inv_circ = 1.0 / (2.0 * math::PI * max_r);

			List {double} face_u;
			face_u.tinit(32);
			List {double} face_h;
			face_h.tinit(32);
			List {double} face_rx;
			face_rx.tinit(32);
			List {double} face_ry;
			face_ry.tinit(32);
			List {bool} face_axial;
			face_axial.tinit(32);

			for (sz fi = 0; fi < face_count; fi++)
			{
				if (!active[fi]) continue;
				Face f = m.faces[fi];

				face_u.clear();
				face_h.clear();
				face_rx.clear();
				face_ry.clear();
				face_axial.clear();

				double u_min = double::max;
				double u_max = -double::max;
				sz non_axial = 0;

				for (sz ci = 0; ci < f.count; ci++)
				{
					Vec3d d = m.verts[(sz)m.face_verts[f.start + ci]] - center;
					double rx = d.dot(e_r0);
					double ry = d.dot(e_r1);
					double h = d.dot(e_ax);
					bool axial = (rx * rx + ry * ry) <= 1e-20;
					double u = axial ? 0.0 : (math::atan2(ry, rx) / (2.0 * math::PI) + 0.5);

					face_rx.push(rx);
					face_ry.push(ry);
					face_h.push(h);
					face_axial.push(axial);
					face_u.push(u);

					if (!axial)
					{
						if (u < u_min) u_min = u;
						if (u > u_max) u_max = u;
						non_axial++;
					}
				}

				if (non_axial == 0)
				{
					for (sz ci = 0; ci < f.count; ci++)
					{
						m.uvs[f.start + ci] = uv_finalize_projected(0.0, face_h[ci], cs, do_rot, su, sv, flip_u, flip_v, offset);
					}
					continue;
				}

				// Unwrap seam-straddling faces by shifting angles below 0.5 up by +1.0.
				if (u_max - u_min > 0.5)
				{
					u_min = double::max;
					u_max = -double::max;
					for (sz ci = 0; ci < f.count; ci++)
					{
						if (face_axial[ci]) continue;
						if (face_u[ci] < 0.5) face_u[ci] += 1.0;
						if (face_u[ci] < u_min) u_min = face_u[ci];
						if (face_u[ci] > u_max) u_max = face_u[ci];
					}
				}

				// Faces wrapping > 180 deg around the axis (e.g. cylinder end-cap n-gons) cannot
				// be seam-unwrapped in angle space; project planarly at matching circumferential density.
				if (u_max - u_min > 0.5)
				{
					double sign_v = m.face_normal(fi).dot(e_ax) >= 0.0 ? 1.0 : -1.0;
					for (sz ci = 0; ci < f.count; ci++)
					{
						double u = 0.5 + face_rx[ci] * inv_circ;
						double v = 0.5 + sign_v * face_ry[ci] * inv_circ;
						m.uvs[f.start + ci] = uv_finalize_projected(u, v, cs, do_rot, su, sv, flip_u, flip_v, offset);
					}
					continue;
				}

				double u_mean = 0.0;
				for (sz ci = 0; ci < f.count; ci++)
				{
					if (!face_axial[ci]) u_mean += face_u[ci];
				}
				u_mean /= (double)non_axial;

				for (sz ci = 0; ci < f.count; ci++)
				{
					double u = face_axial[ci] ? u_mean : face_u[ci];
					m.uvs[f.start + ci] = uv_finalize_projected(u, face_h[ci], cs, do_rot, su, sv, flip_u, flip_v, offset);
				}
			}

		case SLOPE:
			for (sz fi = 0; fi < face_count; fi++)
			{
				if (!active[fi]) continue;
				Face f = m.faces[fi];
				Vec3d n = m.face_normal(fi);
				Vec3d u_axis;
				Vec3d v_axis;
				if (math::abs(n.y) >= 0.999)
				{
					u_axis = { 1.0, 0.0, 0.0 };
					v_axis = { 0.0, 0.0, 1.0 };
				}
				else
				{
					// Cross with world +Y so U stays horizontal and V runs down the slope.
					u_axis = kmath::vec3d_safe_norm(((Vec3d){ 0.0, 1.0, 0.0 }).cross(n));
					v_axis = kmath::vec3d_safe_norm(n.cross(u_axis));
					if (v_axis.y > 0.0) v_axis = -v_axis;
				}
				for (sz ci = 0; ci < f.count; ci++)
				{
					sz slot = f.start + ci;
					Vec3d p = m.verts[(sz)m.face_verts[slot]];
					m.uvs[slot] = uv_finalize_projected(p.dot(u_axis), p.dot(v_axis), cs, do_rot, su, sv, flip_u, flip_v, offset);
				}
			}
	}

	m.uvs_auto = false;
}

<*
 Transform existing per-corner UVs on active faces of `m` in place around `pivot` (or the
 active corners' mean UV when `center_pivot` is true).

 Per-corner order is: subtract pivot -> multiply by `scale` and apply `flip_u`/`flip_v`
 -> rotate CCW by `rot_deg` -> add `pivot + offset`.

 @param [&inout] m : "Target mesh with existing per-corner UVs (`m.has_uvs()`)"
 @param scale : "UV scale multiplier `(su, sv)` (finite)"
 @param offset : "Additive UV translation `(du, dv)` (finite)"
 @param rot_deg : "CCW rotation in degrees around the pivot (finite)"
 @param flip_u : "Mirror U around the pivot"
 @param flip_v : "Mirror V around the pivot"
 @param pivot : "Rotation/scale/flip anchor in UV space when `center_pivot` is false (finite)"
 @param center_pivot : "Use the mean UV of active corners as the pivot"
 @param [in] sel : "Optional face selector; `null` or `ALL` transforms every face"

 @return? INVALID_UV_ARGS, UV_MISSING
*>
fn void? op_uv_transform(
	PolyMesh* m,
	Vec2d scale = { 1.0, 1.0 },
	Vec2d offset = { 0.0, 0.0 },
	double rot_deg = 0.0,
	bool flip_u = false,
	bool flip_v = false,
	Vec2d pivot = { 0.0, 0.0 },
	bool center_pivot = false,
	FaceSelector* sel = null) => @pool()
{
	if (!math::is_finite(scale.x) || !math::is_finite(scale.y)
		|| !math::is_finite(offset.x) || !math::is_finite(offset.y)
		|| !math::is_finite(rot_deg)
		|| !math::is_finite(pivot.x) || !math::is_finite(pivot.y))
	{
		return INVALID_UV_ARGS~;
	}

	sz face_count = m.faces.len();
	sz vert_count = m.verts.len();
	sz total_corners = m.face_verts.len();
	if (face_count == 0 || vert_count == 0 || total_corners == 0) return;

	if (!m.has_uvs()) return UV_MISSING~;

	sz active_count = 0;
	bool[] active = uv_resolve_active_faces(m, sel, tmem, &active_count);
	if (active_count == 0) return;

	Vec2d eff_pivot = pivot;
	if (center_pivot)
	{
		double sum_u = 0.0;
		double sum_v = 0.0;
		sz corners = 0;
		for (sz fi = 0; fi < face_count; fi++)
		{
			if (!active[fi]) continue;
			Face f = m.faces[fi];
			for (sz ci = 0; ci < f.count; ci++)
			{
				Vec2f uv = m.uvs[f.start + ci];
				sum_u += (double)uv.x;
				sum_v += (double)uv.y;
				corners++;
			}
		}
		if (corners > 0)
		{
			eff_pivot = { sum_u / (double)corners, sum_v / (double)corners };
		}
	}

	double sx = flip_u ? -scale.x : scale.x;
	double sy = flip_v ? -scale.y : scale.y;
	Vec2d cs = uv_rot_sincos_deg(rot_deg);

	for (sz fi = 0; fi < face_count; fi++)
	{
		if (!active[fi]) continue;
		Face f = m.faces[fi];
		for (sz ci = 0; ci < f.count; ci++)
		{
			sz slot = f.start + ci;
			Vec2f uv = m.uvs[slot];
			double x = ((double)uv.x - eff_pivot.x) * sx;
			double y = ((double)uv.y - eff_pivot.y) * sy;
			double rx = x * cs.x - y * cs.y;
			double ry = x * cs.y + y * cs.x;
			m.uvs[slot] = { (float)(rx + eff_pivot.x + offset.x), (float)(ry + eff_pivot.y + offset.y) };
		}
	}

	m.uvs_auto = false;
}

fn long uv_quantize_mm(double v) @local @inline
{
	if (!math::is_finite(v)) return 0;
	double scaled = math::round(v * 1000.0);
	if (scaled > 9e18) return (long)9e18;
	if (scaled < -9e18) return -(long)9e18;
	return (long)scaled;
}

fn double uv_hash_unit(ulong state, ulong stream_idx) @local @inline
{
	ulong h = kmath::splitmix64(state ^ kmath::splitmix64(stream_idx + 1));
	return (double)(h >> 11) * (1.0 / 9007199254740992.0);
}

fn void uv_jitter_island(
	PolyMesh* m,
	sz[] island_faces,
	double offset,
	double offset_v,
	double rot_deg,
	double rot_step_deg,
	double scale_var,
	uint seed,
	bool flip_u,
	bool flip_v,
	sz[] vert_stamp,
	sz stamp_id,
	HashMap {ulong, uint}* key_counts) @local
{
	Vec3d pos_sum = { 0.0, 0.0, 0.0 };
	sz unique_verts = 0;
	double sum_u = 0.0;
	double sum_v = 0.0;
	sz corner_total = 0;
	sz vert_count = m.verts.len();

	foreach (fi : island_faces)
	{
		Face f = m.faces[fi];
		for (sz ci = 0; ci < f.count; ci++)
		{
			sz slot = f.start + ci;
			uint vi = m.face_verts[slot];
			if ((sz)vi < vert_count && vert_stamp[vi] != stamp_id)
			{
				vert_stamp[vi] = stamp_id;
				pos_sum += m.verts[(sz)vi];
				unique_verts++;
			}
			Vec2f uv = m.uvs[slot];
			sum_u += (double)uv.x;
			sum_v += (double)uv.y;
			corner_total++;
		}
	}
	if (corner_total == 0) return;

	Vec3d centroid = unique_verts > 0 ? pos_sum / (double)unique_verts : (Vec3d){ 0.0, 0.0, 0.0 };
	double cu = sum_u / (double)corner_total;
	double cv = sum_v / (double)corner_total;

	// Quantized 3D centroid + topology counts keep jitter invariant to island ordering when distinct.
	long qx = uv_quantize_mm(centroid.x);
	long qy = uv_quantize_mm(centroid.y);
	long qz = uv_quantize_mm(centroid.z);
	ulong key = kmath::splitmix64((ulong)qx);
	key = kmath::splitmix64(key ^ (ulong)qy);
	key = kmath::splitmix64(key ^ (ulong)qz);
	key = kmath::splitmix64(key ^ (ulong)unique_verts);
	key = kmath::splitmix64(key ^ (ulong)island_faces.len);

	uint dup_idx = (*key_counts)[key] ?? 0;
	(*key_counts)[key] = dup_idx + 1;

	ulong seed_mix = kmath::splitmix64(((ulong)seed << 32) | (ulong)dup_idx);
	ulong rng_state = kmath::splitmix64(key ^ seed_mix);

	double du = offset > 0.0 ? offset * uv_hash_unit(rng_state, 0) : 0.0;
	double dv = offset_v > 0.0 ? offset_v * uv_hash_unit(rng_state, 1) : 0.0;

	double ang_deg = 0.0;
	double r_rot = uv_hash_unit(rng_state, 2);
	if (rot_step_deg > 0.0)
	{
		if (rot_deg > 0.0)
		{
			double ratio = rot_deg / rot_step_deg;
			long max_k = ratio > 1e12 ? (long)1e12 : (long)math::floor(ratio + 1e-9);
			long count = 2 * max_k + 1;
			long idx = (long)math::floor(r_rot * (double)count);
			if (idx >= count) idx = count - 1;
			ang_deg = (double)(idx - max_k) * rot_step_deg;
		}
		else
		{
			double ratio = 360.0 / rot_step_deg;
			long n_steps = ratio > 1e12 ? (long)1e12 : (long)math::ceil(ratio - 1e-9);
			if (n_steps < 1) n_steps = 1;
			long idx = (long)math::floor(r_rot * (double)n_steps);
			if (idx >= n_steps) idx = n_steps - 1;
			ang_deg = (double)idx * rot_step_deg;
		}
	}
	else if (rot_deg > 0.0)
	{
		ang_deg = (r_rot * 2.0 - 1.0) * rot_deg;
	}

	double sc = scale_var > 0.0
		? (1.0 - scale_var) + uv_hash_unit(rng_state, 3) * (2.0 * scale_var)
		: 1.0;
	double sx = (flip_u && uv_hash_unit(rng_state, 4) >= 0.5) ? -sc : sc;
	double sy = (flip_v && uv_hash_unit(rng_state, 5) >= 0.5) ? -sc : sc;

	if (du == 0.0 && dv == 0.0 && ang_deg == 0.0 && sx == 1.0 && sy == 1.0) return;

	Vec2d cs = uv_rot_sincos_deg(ang_deg);

	foreach (fi : island_faces)
	{
		Face f = m.faces[fi];
		for (sz ci = 0; ci < f.count; ci++)
		{
			sz slot = f.start + ci;
			Vec2f uv = m.uvs[slot];
			double x = ((double)uv.x - cu) * sx;
			double y = ((double)uv.y - cv) * sy;
			double rx = x * cs.x - y * cs.y;
			double ry = x * cs.y + y * cs.x;
			m.uvs[slot] = { (float)(rx + cu + du), (float)(ry + cv + dv) };
		}
	}
}

<*
 Deterministically offset, rotate, scale, and flip per-island UVs on `m` in place so one
 tileable material varies organically across disconnected modular pieces (cobbles, bricks, planks).

 Connected islands are vertex-connected components of active faces (`sel`, or all faces when
 `sel == null`), seeded from each island's quantized 3D centroid, topology counts, and `seed`.

 @param [&inout] m : "Target mesh with existing per-corner UVs (`m.has_uvs()`)"
 @param offset : "Maximum UV translation in `[0, offset)` along U (and V when `offset_v < 0`) (`>= 0`, finite)"
 @param rot_deg : "Maximum rotation range in degrees around each island's UV centroid (`>= 0`, finite)"
 @param rot_step_deg : "Optional discrete angle snap increment in degrees (`>= 0`, finite; `0` = continuous)"
 @param scale_var : "Relative scale jitter range `[1 - scale_var, 1 + scale_var]` (`[0, 1)`, finite)"
 @param seed : "Deterministic RNG seed"
 @param flip_u : "Randomly mirror U around each island's UV centroid with 50% probability"
 @param flip_v : "Randomly mirror V around each island's UV centroid with 50% probability"
 @param [in] sel : "Optional face selector filtering which faces participate (`null` = all faces)"
 @param offset_v : "Optional maximum V translation (`< 0` reuses `offset`; `>= 0` sets independent V range)"

 @return? INVALID_UV_ARGS, UV_MISSING
*>
fn void? op_uv_jitter(
	PolyMesh* m,
	double offset = 1.0,
	double rot_deg = 0.0,
	double rot_step_deg = 0.0,
	double scale_var = 0.0,
	uint seed = 0,
	bool flip_u = false,
	bool flip_v = false,
	FaceSelector* sel = null,
	double offset_v = -1.0) => @pool()
{
	if (!math::is_finite(offset) || offset < 0.0) return INVALID_UV_ARGS~;
	if (!math::is_finite(offset_v)) return INVALID_UV_ARGS~;
	if (!math::is_finite(rot_deg) || rot_deg < 0.0) return INVALID_UV_ARGS~;
	if (!math::is_finite(rot_step_deg) || rot_step_deg < 0.0) return INVALID_UV_ARGS~;
	if (!math::is_finite(scale_var) || scale_var < 0.0 || scale_var >= 1.0) return INVALID_UV_ARGS~;

	sz face_count = m.faces.len();
	sz vert_count = m.verts.len();
	sz total_corners = m.face_verts.len();
	if (face_count == 0 || vert_count == 0 || total_corners == 0) return;

	if (!m.has_uvs()) return UV_MISSING~;

	sz active_count = 0;
	bool[] active = uv_resolve_active_faces(m, sel, tmem, &active_count);
	if (active_count == 0) return;

	List {sz} island_faces;
	island_faces.tinit(active_count);
	List {sz} island_offsets;
	island_offsets.tinit(active_count + 1);
	uv_collect_islands(m, active, &island_faces, &island_offsets);

	sz[] vert_stamp = alloc::new_array(tmem, sz, vert_count);
	HashMap {ulong, uint} key_counts;
	key_counts.tinit(64);
	sz n_islands = island_offsets.len() - 1;

	double eff_offset_v = offset_v < 0.0 ? offset : offset_v;
	for (sz ii = 0; ii < n_islands; ii++)
	{
		sz s = island_offsets[ii];
		sz len = island_offsets[ii + 1] - s;
		uv_jitter_island(
			m, island_faces.array_view()[s : len],
			offset, eff_offset_v, rot_deg, rot_step_deg, scale_var,
			seed, flip_u, flip_v,
			vert_stamp, ii + 1, &key_counts);
	}

	m.uvs_auto = false;
}

<*
 Automatically unwrap `m` into non-overlapping, area-normalized conformal UV charts
 packed tightly inside `[0, 1]^2` with gutter padding `margin`.

 @param [&inout] m : "Mesh to unwrap in place (populates `m.uvs`)"
 @param angle_deg : "Maximum dihedral angle in degrees for chart merging (`(0, 180]`)"
 @param margin : "Gutter and border padding in UV units (`[0, 0.2]`)"

 @return? INVALID_UV_ARGS, UV_UNWRAP_FAILED
*>
fn void? op_uv_unwrap(PolyMesh* m, double angle_deg = 45.0, double margin = 0.01)
{
	PolyMesh*[1] single = { m };
	return op_atlas_pack(single[..], angle_deg, margin);
}

<*
 Automatically unwrap `m` into conformal UV charts packed independently into `[0, 1]^2`
 per distinct `MatId`, so each material fills its own full UV atlas with gutter `margin`.

 @param [&inout] m : "Mesh to unwrap in place (populates `m.uvs`)"
 @param angle_deg : "Maximum dihedral angle in degrees for chart merging (`(0, 180]`)"
 @param margin : "Gutter and border padding in UV units (`[0, 0.2]`)"

 @return? INVALID_UV_ARGS, UV_UNWRAP_FAILED
*>
fn void? op_uv_unwrap_per_material(PolyMesh* m, double angle_deg = 45.0, double margin = 0.01) => @pool()
{
	validate_unwrap_args(angle_deg, margin)!;

	m.uvs.clear();
	m.uvs_auto = false;
	if (m.faces.len() == 0 || m.verts.len() == 0) return;

	sz est_corners = m.face_verts.len();
	List {UvChart} charts;
	charts.tinit(64);
	List {sz} all_slots;
	all_slots.tinit(est_corners + 16);
	List {Vec2d} all_uvs;
	all_uvs.tinit(est_corners + 16);
	List {ChartTri} all_tris;
	all_tris.tinit(m.tri_count() + 16);

	segment_and_flatten_mesh(m, 0, angle_deg, &charts, &all_slots, &all_uvs, &all_tris);
	if (charts.len() == 0) return;

	m.uvs.reserve(est_corners);
	for (sz i = 0; i < est_corners; i++) m.uvs.push({ 0.0f, 0.0f });
	defer catch m.uvs.clear();

	PolyMesh*[1] single = { m };
	UvChart[] chart_slice = charts.array_view();
	sz[] slot_slice = all_slots.array_view();
	Vec2d[] uv_slice = all_uvs.array_view();
	ChartTri[] tri_slice = all_tris.array_view();

	// Discover distinct materials in deterministic first-seen chart order.
	HashMap {uint, sz} mat_to_group;
	mat_to_group.tinit(16);
	List {sz} group_counts;
	group_counts.tinit(16);

	foreach (ch : chart_slice)
	{
		uint key = (uint)ch.material;
		if (try g = mat_to_group[key])
		{
			group_counts[g]++;
		}
		else
		{
			mat_to_group[key] = group_counts.len();
			group_counts.push(1);
		}
	}

	sz n_groups = group_counts.len();
	if (n_groups <= 1)
	{
		pack_charts_into_unit_square(single[..], chart_slice, slot_slice, uv_slice, tri_slice, margin)!;
		return;
	}

	// Bucket charts by material while preserving first-seen order within each group.
	sz[] offsets = alloc::new_array(tmem, sz, n_groups + 1);
	sz[] cursor = alloc::new_array(tmem, sz, n_groups);
	for (sz g = 0; g < n_groups; g++)
	{
		offsets[g + 1] = offsets[g] + group_counts[g];
		cursor[g] = offsets[g];
	}

	UvChart[] grouped = alloc::new_array(tmem, UvChart, chart_slice.len);
	foreach (ch : chart_slice)
	{
		sz g = mat_to_group[(uint)ch.material] ?? 0;
		grouped[cursor[g]++] = ch;
	}

	for (sz g = 0; g < n_groups; g++)
	{
		UvChart[] sub_charts = grouped[offsets[g] : group_counts[g]];
		pack_charts_into_unit_square(single[..], sub_charts, slot_slice, uv_slice, tri_slice, margin)!;
	}
}

<*
 Unwrap every non-empty mesh in `meshes`, normalize texel density globally across all parts,
 and pack every chart together into one shared `[0, 1]^2` UV atlas with gutter `margin`.

 @param [in] meshes : "Slice of meshes to unwrap and pack into a shared atlas"
 @param angle_deg : "Maximum dihedral angle in degrees for chart merging (`(0, 180]`)"
 @param margin : "Gutter and border padding in UV units (`[0, 0.2]`)"

 @return? INVALID_UV_ARGS, UV_UNWRAP_FAILED
*>
fn void? op_atlas_pack(PolyMesh*[] meshes, double angle_deg = 45.0, double margin = 0.01) => @pool()
{
	validate_unwrap_args(angle_deg, margin)!;

	sz est_corners = 0;
	foreach (m : meshes)
	{
		if (m != null) est_corners += m.face_verts.len();
	}

	List {UvChart} charts;
	charts.tinit(64);
	List {sz} all_slots;
	all_slots.tinit(est_corners + 16);
	List {Vec2d} all_uvs;
	all_uvs.tinit(est_corners + 16);
	List {ChartTri} all_tris;
	all_tris.tinit(est_corners + 16);

	foreach (mi, m : meshes)
	{
		if (m == null) continue;
		m.uvs.clear();
		m.uvs_auto = false;
		if (m.faces.len() == 0 || m.verts.len() == 0) continue;
		segment_and_flatten_mesh(m, mi, angle_deg, &charts, &all_slots, &all_uvs, &all_tris);
	}

	if (charts.len() == 0) return;

	// Pre-allocate each mesh's `uvs` buffer and scatter its packed chart coordinates.
	foreach (m : meshes)
	{
		if (m == null || m.faces.len() == 0 || m.face_verts.len() == 0) continue;
		sz total = m.face_verts.len();
		m.uvs.reserve(total);
		for (sz i = 0; i < total; i++) m.uvs.push({ 0.0f, 0.0f });
	}
	defer catch
	{
		foreach (m : meshes)
		{
			if (m != null) m.uvs.clear();
		}
	}

	pack_charts_into_unit_square(
		meshes, charts.array_view(),
		all_slots.array_view(), all_uvs.array_view(), all_tris.array_view(), margin)!;
}

enum UvSign : char @local
{
	NONE,
	POS,
	NEG,
}

// Welded vertices can be shared by triangles whose UVs wind in opposite directions (mirrored
// UVs meeting at one point). One tangent can't carry both handednesses, so the minority side
// gets its own copy of the vertex, as MikkTSpace does.
fn void split_mirrored_uv_vertices(TriMesh* tri) @local => @pool()
{
	sz vert_count = tri.positions.len();
	sz idx_len = tri.indices.len() - tri.indices.len() % 3;
	if (vert_count == 0 || idx_len == 0) return;
	bool has_normals = tri.normals.len() == vert_count;
	bool has_colors = tri.colors.len() == vert_count;
	bool has_masks = tri.masks.len() == vert_count;
	bool has_skin = tri.has_skin();

	double[] pos_w = alloc::new_array(tmem, double, vert_count);
	double[] neg_w = alloc::new_array(tmem, double, vert_count);
	UvSign[] corner_sign = alloc::new_array(tmem, UvSign, idx_len);

	for (sz ti = 0; ti < idx_len; ti += 3)
	{
		uint[3] vids = { tri.indices[ti], tri.indices[ti + 1], tri.indices[ti + 2] };
		if ((sz)vids[0] >= vert_count || (sz)vids[1] >= vert_count || (sz)vids[2] >= vert_count) continue;
		Vec3d p0 = kmath::vec3f_to_d(tri.positions[(sz)vids[0]]);
		Vec3d dp1 = kmath::vec3f_to_d(tri.positions[(sz)vids[1]]) - p0;
		Vec3d dp2 = kmath::vec3f_to_d(tri.positions[(sz)vids[2]]) - p0;
		Vec2f uv0 = tri.uvs[(sz)vids[0]];
		double du1 = (double)tri.uvs[(sz)vids[1]].x - (double)uv0.x;
		double dv1 = (double)tri.uvs[(sz)vids[1]].y - (double)uv0.y;
		double du2 = (double)tri.uvs[(sz)vids[2]].x - (double)uv0.x;
		double dv2 = (double)tri.uvs[(sz)vids[2]].y - (double)uv0.y;
		double det = du1 * dv2 - du2 * dv1;
		if (!math::is_finite(det) || math::abs(det) <= 1e-18) continue;

		Vec3d t_dir = (dp1 * dv2 - dp2 * dv1) * (1.0 / det);
		Vec3d b_dir = (dp1 * du2 - dp2 * du1) * (1.0 / det);
		Vec3d n_face = kmath::vec3d_safe_norm(dp1.cross(dp2));
		for (sz k = 0; k < 3; k++)
		{
			Vec3d nv = has_normals
				? kmath::vec3d_safe_norm(kmath::vec3f_to_d(tri.normals[(sz)vids[k]]))
				: n_face;
			if (nv.dot(nv) <= 0.5) nv = n_face;
			bool neg = nv.cross(t_dir).dot(b_dir) < 0.0;
			corner_sign[ti + k] = neg ? UvSign.NEG : UvSign.POS;
			double[] side_w = neg ? neg_w : pos_w;
			side_w[vids[k]] += 1.0;
		}
	}

	uint[] dup = alloc::new_array(tmem, uint, vert_count);
	foreach (&d : dup) *d = uint::max;
	for (sz c = 0; c < idx_len; c++)
	{
		uint vi = tri.indices[c];
		if (corner_sign[c] == NONE || pos_w[vi] == 0.0 || neg_w[vi] == 0.0) continue;
		UvSign minority = neg_w[vi] <= pos_w[vi] ? UvSign.NEG : UvSign.POS;
		if (corner_sign[c] != minority) continue;
		if (dup[vi] == uint::max)
		{
			dup[vi] = (uint)tri.positions.len();
			tri.positions.push(tri.positions[(sz)vi]);
			if (has_normals) tri.normals.push(tri.normals[(sz)vi]);
			if (has_colors) tri.colors.push(tri.colors[(sz)vi]);
			if (has_masks) tri.masks.push(tri.masks[(sz)vi]);
			if (has_skin) tri.skin.push(tri.skin[(sz)vi]);
			tri.uvs.push(tri.uvs[(sz)vi]);
		}
		tri.indices[c] = dup[vi];
	}
}

<*
 Compute MikkTSpace-style angle-weighted orthonormal vertex tangents (`xyz` + handedness `w`)
 for `tri`, populating `tri.tangents` with `tri.positions.len()` entries. Vertices shared by
 mirrored-UV triangles are split first, so `tri` may gain vertices.

 Matches glTF 2.0 / OpenGL tangent-space handedness: glTF UVs put `(0, 0)` at top-left
 (`+V` running down the image) while OpenGL normal maps encode `+Green` pointing up (`-V`),
 so the reference bitangent is `b_dir = -dP/dv` and `B = cross(N, T) * tangent.w` aligns with
 `-dP/dv` (matching Blender's glTF MikkTSpace importer and `three.c3` `FLAG_UV_V_DOWN`).

 Falls back to a deterministic unit tangent perpendicular to `normal` with `w = +1` whenever
 UVs are absent or degenerate.

 @param [&inout] tri : "Triangulated mesh to receive vertex tangents"
*>
fn void compute_tangents(TriMesh* tri) => @pool()
{
	tri.tangents.clear();
	if (tri.uvs.len() == tri.positions.len()) split_mirrored_uv_vertices(tri);
	sz vert_count = tri.positions.len();
	if (vert_count == 0) return;

	tri.tangents.reserve(vert_count);
	bool has_normals = tri.normals.len() == vert_count;
	bool has_uvs = tri.uvs.len() == vert_count;

	if (!has_uvs || tri.indices.len() < 3)
	{
		for (sz vi = 0; vi < vert_count; vi++)
		{
			Vec3d n = has_normals
				? kmath::vec3d_safe_norm(kmath::vec3f_to_d(tri.normals[vi]))
				: (Vec3d){ 0.0, 1.0, 0.0 };
			if (n.dot(n) <= 0.5) n = { 0.0, 1.0, 0.0 };
			Vec3d t;
			Vec3d b;
			kmath::orthonormal_basis_d(n, &t, &b);
			tri.tangents.push({ (float)t.x, (float)t.y, (float)t.z, 1.0f });
		}
		return;
	}

	Vec3d[] acc_t = alloc::new_array(tmem, Vec3d, vert_count);
	Vec3d[] acc_b = alloc::new_array(tmem, Vec3d, vert_count);
	double[] acc_w = alloc::new_array(tmem, double, vert_count);

	sz idx_len = tri.indices.len();
	for (sz ti = 0; ti + 2 < idx_len; ti += 3)
	{
		uint i0 = tri.indices[ti];
		uint i1 = tri.indices[ti + 1];
		uint i2 = tri.indices[ti + 2];
		if ((sz)i0 >= vert_count || (sz)i1 >= vert_count || (sz)i2 >= vert_count) continue;

		Vec3d p0 = kmath::vec3f_to_d(tri.positions[(sz)i0]);
		Vec3d p1 = kmath::vec3f_to_d(tri.positions[(sz)i1]);
		Vec3d p2 = kmath::vec3f_to_d(tri.positions[(sz)i2]);

		Vec3d dp1 = p1 - p0;
		Vec3d dp2 = p2 - p0;

		Vec2f uv0 = tri.uvs[(sz)i0];
		Vec2f uv1 = tri.uvs[(sz)i1];
		Vec2f uv2 = tri.uvs[(sz)i2];

		double du1 = (double)uv1.x - (double)uv0.x;
		double dv1 = (double)uv1.y - (double)uv0.y;
		double du2 = (double)uv2.x - (double)uv0.x;
		double dv2 = (double)uv2.y - (double)uv0.y;

		double det = du1 * dv2 - du2 * dv1;
		if (!math::is_finite(det) || math::abs(det) <= 1e-18) continue;

		double inv_det = 1.0 / det;
		Vec3d t_dir = kmath::vec3d_safe_norm((dp1 * dv2 - dp2 * dv1) * inv_det);
		// glTF UVs run +V down from top-left while OpenGL normal maps encode +G up (-dP/dv).
		Vec3d b_dir = kmath::vec3d_safe_norm((dp1 * du2 - dp2 * du1) * inv_det);
		if (t_dir.dot(t_dir) <= 0.5 || b_dir.dot(b_dir) <= 0.5) continue;

		Vec3d e01 = kmath::vec3d_safe_norm(dp1);
		Vec3d e02 = kmath::vec3d_safe_norm(dp2);
		Vec3d e12 = kmath::vec3d_safe_norm(p2 - p1);
		if (e01.dot(e01) <= 0.5 || e02.dot(e02) <= 0.5 || e12.dot(e12) <= 0.5) continue;

		double[3] angles = {
			math::acos(math::clamp(e01.dot(e02), -1.0, 1.0)),
			math::acos(math::clamp((-e01).dot(e12), -1.0, 1.0)),
			math::acos(math::clamp((-e02).dot(-e12), -1.0, 1.0)),
		};
		uint[3] vids = { i0, i1, i2 };
		Vec3d n_face = kmath::vec3d_safe_norm(dp1.cross(dp2));

		for (sz k = 0; k < 3; k++)
		{
			double ang = angles[k];
			if (ang <= 1e-12) continue;
			uint vi = vids[k];

			Vec3d nv = has_normals
				? kmath::vec3d_safe_norm(kmath::vec3f_to_d(tri.normals[(sz)vi]))
				: n_face;
			if (nv.dot(nv) <= 0.5) nv = n_face;

			double sign = nv.cross(t_dir).dot(b_dir) < 0.0 ? -1.0 : 1.0;
			acc_t[vi] += t_dir * ang;
			acc_b[vi] += b_dir * ang;
			acc_w[vi] += sign * ang;
		}
	}

	for (sz vi = 0; vi < vert_count; vi++)
	{
		Vec3d n = has_normals
			? kmath::vec3d_safe_norm(kmath::vec3f_to_d(tri.normals[vi]))
			: (Vec3d){ 0.0, 1.0, 0.0 };
		if (n.dot(n) <= 0.5) n = { 0.0, 1.0, 0.0 };

		Vec3d t = acc_t[vi];
		Vec3d t_unit = kmath::vec3d_safe_norm(t - n * n.dot(t));
		if (!kmath::is_finite_vec3d(t_unit) || t_unit.dot(t_unit) <= 0.5)
		{
			Vec3d fb;
			Vec3d b;
			kmath::orthonormal_basis_d(n, &fb, &b);
			tri.tangents.push({ (float)fb.x, (float)fb.y, (float)fb.z, 1.0f });
			continue;
		}

		double dot_b = n.cross(t_unit).dot(acc_b[vi]);
		float w = math::abs(dot_b) > 1e-12
			? (dot_b < 0.0 ? -1.0f : 1.0f)
			: (acc_w[vi] < 0.0 ? -1.0f : 1.0f);
		tri.tangents.push({ (float)t_unit.x, (float)t_unit.y, (float)t_unit.z, w });
	}
}
