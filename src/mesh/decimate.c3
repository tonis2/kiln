<*
 Garland-Heckbert (1997) Quadric Error Metric (QEM) iterative edge-collapse mesh decimation.

 Preserves 2-manifold topology and Euler genus via the exact simplicial link condition,
 prevents triangle fold-over and zero-area faces, and protects open boundaries, material
 boundaries, UV seams, and sharp creases.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when decimation receives invalid target counts, ratio, error limit, or sharp angle. *>
excuse INVALID_DECIMATE_ARGS;

<* Spatial importance sphere scaling QEM error weights inside its radius. *>
struct DecimateFocus
{
	Vec3d center;  // world/object-space sphere center in meters
	double radius; // sphere radius in meters (> 0)
	double weight; // quadric error multiplier inside sphere (> 0, e.g. 4.0)
}

<* Configuration for Garland-Heckbert QEM mesh decimation. *>
struct DecimateOptions
{
	sz target_tris;          // explicit target triangle count (> 0 overrides `ratio`; 0 uses `ratio`)
	double ratio;            // fraction of input triangles to retain in `(0.0, 1.0]` when `target_tris == 0`
	double max_error;        // stop once cheapest collapse exceeds this quadric error (`0.0` = unlimited)
	bool preserve_boundary;  // anchor open mesh boundary edges and prevent boundary drift
	bool preserve_uv;        // penalize UV seam drift and interpolate UVs independently per seam side
	bool preserve_materials; // penalize material boundary drift and prevent deleting any material
	double sharp_angle_deg;  // dihedral angle threshold in `[0, 180]` degrees (`0` or `180` disables crease locking)
	DecimateFocus[] focus;   // optional spatial importance spheres scaling QEM error weights
	bool relax_uv_seams;     // allow interior same-material UV seam vertices to collapse with penalty instead of hard-locking
	bool symmetric;          // decimate `+X` half with X=0 seam pinning and mirror-weld back across X=0
}

const double DEC_BOUNDARY_WEIGHT @local = 100.0;
const double DEC_MATERIAL_WEIGHT @local = 50.0;
const double DEC_UV_SEAM_WEIGHT @local = 25.0;
const double DEC_UV_SEAM_RELAXED_WEIGHT @local = 4.0;
const double DEC_SHARP_WEIGHT @local = 10.0;
const double DEC_CURV_AREA_REG @local = 0.02;
const double DEC_RELAXED_SEAM_EDGE_PENALTY @local = 0.002;
const double DEC_SHARP_BREAK_EDGE_PENALTY @local = 0.004;
const double DEC_PLANAR_CORNER_DOT @local = 0.995; // ~5.7 deg: separates flat hard-surface corners from curved rims
const double DEC_STRUCTURAL_EDGE_FRAC @local = 0.15;
const double DEC_MIN_TRI_AREA @local = 1e-11;
const double DEC_MIN_NORMAL_DOT @local = 0.2;
const float DEC_UV_SEAM_EPS @local = 1e-5f;
const double DEC_SYM_PLANE_EPS @local = 1e-7; // matches `MIRROR_WELD_EPS`

<*
 Build default QEM decimation options (50% target ratio, boundary/UV/material/35-degree crease preservation).

 @return "Default decimation options"
*>
fn DecimateOptions default_decimate_options()
{
	return {
		.target_tris = 0,
		.ratio = 0.5,
		.max_error = 0.0,
		.preserve_boundary = true,
		.preserve_uv = true,
		.preserve_materials = true,
		.sharp_angle_deg = 35.0,
	};
}

// Symmetric 4x4 error quadric stored as upper-triangular entries:
// [q00, q01, q02, q03, q11, q12, q13, q22, q23, q33].
struct SymMat4 @local
{
	double[10] m;
}

fn SymMat4 sym_mat4_plane(Vec3d n, double d, double weight) @local @inline
{
	return {
		.m = {
			weight * n.x * n.x,
			weight * n.x * n.y,
			weight * n.x * n.z,
			weight * n.x * d,
			weight * n.y * n.y,
			weight * n.y * n.z,
			weight * n.y * d,
			weight * n.z * n.z,
			weight * n.z * d,
			weight * d * d,
		},
	};
}

fn SymMat4 SymMat4.add(self, SymMat4 b) @inline
{
	SymMat4 out;
	for (sz i = 0; i < 10; i++) out.m[i] = self.m[i] + b.m[i];
	return out;
}

fn double SymMat4.eval(self, Vec3d v) @inline
{
	double x = v.x;
	double y = v.y;
	double z = v.z;
	double err =
		self.m[0] * x * x + 2.0 * self.m[1] * x * y + 2.0 * self.m[2] * x * z + 2.0 * self.m[3] * x +
		self.m[4] * y * y + 2.0 * self.m[5] * y * z + 2.0 * self.m[6] * y +
		self.m[7] * z * z + 2.0 * self.m[8] * z +
		self.m[9];
	return err < 0.0 ? 0.0 : err;
}

fn bool SymMat4.solve_optimal(self, Vec3d* out_p)
{
	double m0 = self.m[0];
	double m1 = self.m[1];
	double m2 = self.m[2];
	double m3 = self.m[3];
	double m4 = self.m[4];
	double m5 = self.m[5];
	double m6 = self.m[6];
	double m7 = self.m[7];
	double m8 = self.m[8];

	double c00 = m4 * m7 - m5 * m5;
	double c01 = m2 * m5 - m1 * m7;
	double c02 = m1 * m5 - m2 * m4;
	double c11 = m0 * m7 - m2 * m2;
	double c12 = m1 * m2 - m0 * m5;
	double c22 = m0 * m4 - m1 * m1;

	double det = m0 * c00 + m1 * c01 + m2 * c02;
	double trace = m0 + m4 + m7;
	double scale = trace * trace * trace;
	// Reject near-singular grazing-plane quadrics that overshoot along shallow ridges.
	if (math::abs(det) <= 1e-6 * scale || math::abs(det) <= 1e-30) return false;

	double inv_det = -1.0 / det;
	Vec3d p = {
		(c00 * m3 + c01 * m6 + c02 * m8) * inv_det,
		(c01 * m3 + c11 * m6 + c12 * m8) * inv_det,
		(c02 * m3 + c12 * m6 + c22 * m8) * inv_det,
	};
	if (!kmath::is_finite_vec3d(p)) return false;
	*out_p = p;
	return true;
}

// Minimize `Q(0, y, z)` on the `x = 0` symmetry plane via its 2x2 YZ submatrix.
fn bool SymMat4.solve_optimal_on_x0(self, Vec3d* out_p)
{
	double m4 = self.m[4];
	double m5 = self.m[5];
	double m6 = self.m[6];
	double m7 = self.m[7];
	double m8 = self.m[8];

	double det = m4 * m7 - m5 * m5;
	double trace = m4 + m7;
	double scale = trace * trace;
	if (math::abs(det) <= 1e-6 * scale || math::abs(det) <= 1e-30) return false;

	double inv_det = -1.0 / det;
	Vec3d p = {
		0.0,
		(m7 * m6 - m5 * m8) * inv_det,
		(m4 * m8 - m5 * m6) * inv_det,
	};
	if (!kmath::is_finite_vec3d(p)) return false;
	*out_p = p;
	return true;
}

fn double SymMat4.optimal_segment_t(self, Vec3d pu, Vec3d pv) @inline
{
	Vec3d d = pv - pu;
	Vec3d ad = {
		self.m[0] * d.x + self.m[1] * d.y + self.m[2] * d.z,
		self.m[1] * d.x + self.m[4] * d.y + self.m[5] * d.z,
		self.m[2] * d.x + self.m[5] * d.y + self.m[7] * d.z,
	};
	double alpha = d.dot(ad);
	if (alpha <= 1e-24) return 0.5;

	Vec3d ap_b = {
		self.m[0] * pu.x + self.m[1] * pu.y + self.m[2] * pu.z + self.m[3],
		self.m[1] * pu.x + self.m[4] * pu.y + self.m[5] * pu.z + self.m[6],
		self.m[2] * pu.x + self.m[5] * pu.y + self.m[7] * pu.z + self.m[8],
	};
	double beta = d.dot(ap_b);
	return math::clamp(-beta / alpha, 0.0, 1.0);
}

struct WorkTri @local
{
	uint[3] v;
	Vec2f[3] uv;
	MatId mat;
	FaceSmoothMode smooth_mode;
	float smooth_angle_deg;
	float uv_weight;
	RegionId region_id;
	bool alive;
}

struct AdjNode @local
{
	sz tri;
	sz next;
}

struct InitEdge @local
{
	uint a;
	uint b;
	sz t0;
	sz t1;
	uint count;
}

struct VertEdgeInfo @local
{
	uint w;
	uint count;
	MatId mat0;
	MatId mat1;
	Vec2f uv_u0;
	Vec2f uv_w0;
	Vec2f uv_u1;
	Vec2f uv_w1;
}

struct VertStarInfo @local
{
	bool is_boundary;
	bool is_real_boundary;
	sz mat_seams;
	sz uv_seams;
}

struct HeapItem @local
{
	double cost;
	uint u;
	uint v;
	uint ver_u;
	uint ver_v;
}

struct MinHeap @local
{
	List {HeapItem} items;
}

fn bool heap_less(HeapItem a, HeapItem b) @local @inline
{
	if (a.cost != b.cost) return a.cost < b.cost;
	if (a.u != b.u) return a.u < b.u;
	return a.v < b.v;
}

fn void MinHeap.tinit(&self, sz cap)
{
	self.items.tinit(cap);
}

fn bool MinHeap.empty(&self) @inline => self.items.len() == 0;

fn void MinHeap.push(&self, HeapItem item)
{
	sz i = self.items.len();
	self.items.push(item);
	while (i > 0)
	{
		sz parent = (i - 1) / 2;
		if (!heap_less(self.items[i], self.items[parent])) break;
		HeapItem tmp = self.items[parent];
		self.items[parent] = self.items[i];
		self.items[i] = tmp;
		i = parent;
	}
}

fn HeapItem MinHeap.pop(&self)
{
	HeapItem top = self.items[0];
	sz last = self.items.len() - 1;
	if (last == 0)
	{
		(void)self.items.pop();
		return top;
	}
	self.items[0] = self.items[last];
	(void)self.items.pop();

	sz n = self.items.len();
	sz i = 0;
	while (true)
	{
		sz left = 2 * i + 1;
		if (left >= n) break;
		sz right = left + 1;
		sz best = left;
		if (right < n && heap_less(self.items[right], self.items[left])) best = right;
		if (!heap_less(self.items[best], self.items[i])) break;
		HeapItem tmp = self.items[i];
		self.items[i] = self.items[best];
		self.items[best] = tmp;
		i = best;
	}
	return top;
}

struct CandidatePos @local
{
	Vec3d pos;
	double cost;
	double seg_t;
}

struct CollapseEval @local
{
	bool valid;
	double cost;
	Vec3d pos;
	double seg_t;
	bool edge_is_uv_seam;
	Vec2f uv_u0;
	Vec2f uv_v0;
	Vec2f uv_u1;
	Vec2f uv_v1;
	sz shared_count;
	sz[2] shared_tris;
}

enum SharpKind : char @local
{
	NONE,
	CREASE,
	CORNER,
	STRUCTURAL_CORNER,
}

struct DecimateCtx @local
{
	DecimateOptions opts;
	DecimateFocus[] focus_local; // focus spheres shifted into working coordinates (`center - origin`)
	double min_extent;           // smallest positive AABB axis extent (meters), for structural corner gating
	bool has_uvs;
	bool detect_sharp;
	bool sym_x_plane;            // true during `+X` half-mesh decimation for `symmetric=true`
	Vec3d[] pos;
	SymMat4[] quadrics;
	uint[] vert_ver;
	bool[] vert_alive;
	bool[] vert_on_sym;          // vertex pinned to `x == 0` when `sym_x_plane` is active
	SharpKind[] vert_sharp;
	sz[] vert_tri_head;
	List {AdjNode} adj_nodes;
	WorkTri[] tris;
	sz live_tris;
	HashMap {ulong, bool} sharp_edges;
	HashMap {uint, sz} mat_counts;
	MinHeap heap;
	// Reusable per-evaluation scratch buffers.
	List {sz} tris_u;
	List {sz} tris_v;
	List {VertEdgeInfo} edges_u;
	List {VertEdgeInfo} edges_v;
	List {uint} ring_verts;
	List {ulong} link_edges;
}

// Evaluate combined smoothstep focus weight multiplier at `local_p` (`world_p - origin`).
fn double eval_focus_weight(DecimateFocus[] focus_local, Vec3d local_p) @local
{
	if (focus_local.len == 0) return 1.0;
	double max_boost = 1.0;
	double min_drop = 1.0;
	foreach (f : focus_local)
	{
		Vec3d d = local_p - f.center;
		double dist_sq = d.dot(d);
		double r_sq = f.radius * f.radius;
		if (dist_sq >= r_sq) continue;
		double s = kmath::smoothstep_d(0.75, 1.0, math::sqrt(dist_sq) / f.radius);
		double w = f.weight + (1.0 - f.weight) * s;
		if (w > max_boost) max_boost = w;
		if (w < min_drop) min_drop = w;
	}
	return max_boost * min_drop;
}

fn void push_unique(List {Type}* list, Type val) <Type> @local
{
	foreach (item : *list)
	{
		if (item == val) return;
	}
	list.push(val);
}

fn bool dec_uv_equal(Vec2f a, Vec2f b) @local @inline
{
	return math::abs(a.x - b.x) <= DEC_UV_SEAM_EPS && math::abs(a.y - b.y) <= DEC_UV_SEAM_EPS;
}

fn float dec_uv_dist_sq(Vec2f a, Vec2f b) @local @inline
{
	float dx = a.x - b.x;
	float dy = a.y - b.y;
	return dx * dx + dy * dy;
}

fn Vec2f dec_uv_lerp(Vec2f a, Vec2f b, double t) @local @inline
{
	if (t <= 0.0) return a;
	if (t >= 1.0) return b;
	float ft = (float)t;
	return { a.x + (b.x - a.x) * ft, a.y + (b.y - a.y) * ft };
}

fn sz tri_find_corner(WorkTri* tri, uint v) @local @inline
{
	if (tri.v[0] == v) return 0;
	if (tri.v[1] == v) return 1;
	if (tri.v[2] == v) return 2;
	return -1;
}

fn bool tri_has_directed_edge(WorkTri* tri, uint a, uint b) @local @inline
{
	return (tri.v[0] == a && tri.v[1] == b)
		|| (tri.v[1] == a && tri.v[2] == b)
		|| (tri.v[2] == a && tri.v[0] == b);
}

fn bool is_tri_edge_uv_seam(WorkTri* t0, WorkTri* t1, uint a, uint b) @local @inline
{
	sz a0 = tri_find_corner(t0, a);
	sz b0 = tri_find_corner(t0, b);
	sz a1 = tri_find_corner(t1, a);
	sz b1 = tri_find_corner(t1, b);
	if (a0 < 0 || b0 < 0 || a1 < 0 || b1 < 0) return false;
	return !dec_uv_equal(t0.uv[a0], t1.uv[a1]) || !dec_uv_equal(t0.uv[b0], t1.uv[b1]);
}

fn void add_edge_perp_penalty(DecimateCtx* ctx, uint a, uint b, Vec3d ev, Vec3d n0, Vec3d n1, double total_weight) @local
{
	double half_w = total_weight * 0.5;
	Vec3d pa = ctx.pos[a];

	Vec3d p0 = kmath::vec3d_safe_norm(ev.cross(n0));
	if (p0.dot(p0) > 0.5)
	{
		SymMat4 kp = sym_mat4_plane(p0, -p0.dot(pa), half_w);
		ctx.quadrics[a] = ctx.quadrics[a].add(kp);
		ctx.quadrics[b] = ctx.quadrics[b].add(kp);
	}

	Vec3d p1 = kmath::vec3d_safe_norm(ev.cross(n1));
	if (p1.dot(p1) > 0.5)
	{
		SymMat4 kp = sym_mat4_plane(p1, -p1.dot(pa), half_w);
		ctx.quadrics[a] = ctx.quadrics[a].add(kp);
		ctx.quadrics[b] = ctx.quadrics[b].add(kp);
	}
}

fn void record_star_edge(List {VertEdgeInfo}* edges, uint w, MatId mat, Vec2f uv_u, Vec2f uv_w) @local
{
	foreach (&e : *edges)
	{
		if (e.w == w)
		{
			if (e.count == 1)
			{
				e.mat1 = mat;
				e.uv_u1 = uv_u;
				e.uv_w1 = uv_w;
			}
			e.count++;
			return;
		}
	}
	edges.push({
		.w = w,
		.count = 1,
		.mat0 = mat,
		.uv_u0 = uv_u,
		.uv_w0 = uv_w,
	});
}

// Gather live incident triangles of `v` (pruning dead list nodes) and classify its 1-ring edges.
fn VertStarInfo collect_vert_star(DecimateCtx* ctx, uint v, List {sz}* out_tris, List {VertEdgeInfo}* out_edges) @local
{
	out_tris.clear();
	out_edges.clear();

	sz prev = -1;
	sz cur = ctx.vert_tri_head[v];
	while (cur >= 0)
	{
		sz next = ctx.adj_nodes[cur].next;
		sz ti = ctx.adj_nodes[cur].tri;
		if (!ctx.tris[ti].alive)
		{
			if (prev < 0)
			{
				ctx.vert_tri_head[v] = next;
			}
			else
			{
				ctx.adj_nodes[prev].next = next;
			}
			cur = next;
			continue;
		}

		out_tris.push(ti);
		WorkTri* tri = &ctx.tris[ti];
		sz k = tri_find_corner(tri, v);
		if (k >= 0)
		{
			sz k1 = (k + 1) % 3;
			sz k2 = (k + 2) % 3;
			record_star_edge(out_edges, tri.v[k1], tri.mat, tri.uv[k], tri.uv[k1]);
			record_star_edge(out_edges, tri.v[k2], tri.mat, tri.uv[k], tri.uv[k2]);
		}

		prev = cur;
		cur = next;
	}

	VertStarInfo info;
	foreach (&e : *out_edges)
	{
		if (e.count == 1)
		{
			info.is_boundary = true;
			if (!ctx.sym_x_plane || !ctx.vert_on_sym[v] || !ctx.vert_on_sym[e.w])
			{
				info.is_real_boundary = true;
			}
		}
		else if (e.count == 2)
		{
			if (ctx.opts.preserve_materials && e.mat0 != e.mat1) info.mat_seams++;
			if (ctx.opts.preserve_uv && ctx.has_uvs
				&& (!dec_uv_equal(e.uv_u0, e.uv_u1) || !dec_uv_equal(e.uv_w0, e.uv_w1)))
			{
				info.uv_seams++;
			}
		}
	}
	return info;
}

fn bool check_tri_list_flip(
	DecimateCtx* ctx,
	List {sz}* tri_list,
	uint moving_v,
	Vec3d cand,
	sz skip0,
	sz skip1,
	double* out_curv_reg) @local
{
	const double MIN_CROSS_SQ = 4.0 * DEC_MIN_TRI_AREA * DEC_MIN_TRI_AREA;
	const double MIN_DOT_SQ = DEC_MIN_NORMAL_DOT * DEC_MIN_NORMAL_DOT;

	double reg = 0.0;
	foreach (ti : *tri_list)
	{
		if (ti == skip0 || ti == skip1) continue;
		WorkTri* tri = &ctx.tris[ti];
		Vec3d a0 = ctx.pos[tri.v[0]];
		Vec3d b0 = ctx.pos[tri.v[1]];
		Vec3d c0 = ctx.pos[tri.v[2]];
		Vec3d old_cross = (b0 - a0).cross(c0 - a0);

		Vec3d a1 = tri.v[0] == moving_v ? cand : a0;
		Vec3d b1 = tri.v[1] == moving_v ? cand : b0;
		Vec3d c1 = tri.v[2] == moving_v ? cand : c0;
		Vec3d new_cross = (b1 - a1).cross(c1 - a1);

		double new_sq = new_cross.dot(new_cross);
		if (new_sq < MIN_CROSS_SQ || !math::is_finite(new_sq)) return false;

		double old_sq = old_cross.dot(old_cross);
		if (old_sq > 1e-30)
		{
			double d = old_cross.dot(new_cross);
			if (d <= 0.0 || d * d < MIN_DOT_SQ * old_sq * new_sq) return false;
			double cos_sq = (d * d) / (old_sq * new_sq);
			double sin_sq = 1.0 - cos_sq;
			if (sin_sq > 1e-12)
			{
				// Area^2 * sin^2(normal tilt) has m^4 units like area-weighted QEM and vanishes on flat faces.
				reg += (0.25 * new_sq) * sin_sq;
			}
		}
	}
	*out_curv_reg = reg;
	return true;
}

fn bool check_uv_seam_compat(DecimateCtx* ctx, uint u, uint v, CollapseEval* ev, double seg_t) @local
{
	if (!ctx.opts.preserve_uv || ctx.opts.relax_uv_seams || !ctx.has_uvs || !ev.edge_is_uv_seam) return true;

	sz skip0 = ev.shared_tris[0];
	sz skip1 = ev.shared_count > 1 ? ev.shared_tris[1] : -1;

	if (seg_t > 0.0)
	{
		foreach (ti : ctx.tris_u)
		{
			if (ti == skip0 || ti == skip1) continue;
			sz k = tri_find_corner(&ctx.tris[ti], u);
			if (k < 0) continue;
			Vec2f cur = ctx.tris[ti].uv[k];
			if (!dec_uv_equal(cur, ev.uv_u0) && !dec_uv_equal(cur, ev.uv_u1)) return false;
		}
	}

	if (seg_t < 1.0)
	{
		foreach (ti : ctx.tris_v)
		{
			if (ti == skip0 || ti == skip1) continue;
			sz k = tri_find_corner(&ctx.tris[ti], v);
			if (k < 0) continue;
			Vec2f cur = ctx.tris[ti].uv[k];
			if (!dec_uv_equal(cur, ev.uv_v0) && !dec_uv_equal(cur, ev.uv_v1)) return false;
		}
	}

	return true;
}

fn bool tris_have_edge(DecimateCtx* ctx, List {sz}* tri_list, uint w0, uint w1, sz skip0, sz skip1) @local
{
	foreach (ti : *tri_list)
	{
		if (ti == skip0 || ti == skip1) continue;
		if (tri_find_corner(&ctx.tris[ti], w0) >= 0 && tri_find_corner(&ctx.tris[ti], w1) >= 0)
		{
			return true;
		}
	}
	return false;
}

// Verify collapsing interior `+X` vertex `int_v` onto `x = 0` symmetry vertex `sym_v` cannot
// create an in-plane `x = 0` face or an interior `count >= 2` edge on `x = 0` (which mirrors non-manifold).
fn bool check_interior_to_sym_collapse(
	DecimateCtx* ctx,
	uint sym_v,
	uint int_v,
	List {VertEdgeInfo}* sym_edges,
	List {VertEdgeInfo}* int_edges,
	List {sz}* int_tris,
	uint[2] opp_verts,
	sz shared_count,
	sz skip0,
	sz skip1) @local
{
	foreach (&e : *int_edges)
	{
		uint w = e.w;
		if (w == sym_v || !ctx.vert_on_sym[w]) continue;

		bool is_opp = (shared_count >= 1 && w == opp_verts[0])
			|| (shared_count >= 2 && w == opp_verts[1]);
		if (!is_opp) return false;

		// Only safe when `(sym_v, w)` is an existing symmetry seam edge (`count == 1` in `+X`).
		bool seam_ok = false;
		foreach (&se : *sym_edges)
		{
			if (se.w == w)
			{
				seam_ok = (se.count == 1);
				break;
			}
		}
		if (!seam_ok) return false;
	}

	foreach (ti : *int_tris)
	{
		if (ti == skip0 || ti == skip1) continue;
		WorkTri* tri = &ctx.tris[ti];
		bool has_interior_other = false;
		for (sz k = 0; k < 3; k++)
		{
			uint w = tri.v[k];
			if (w != int_v && !ctx.vert_on_sym[w])
			{
				has_interior_other = true;
				break;
			}
		}
		if (!has_interior_other) return false;
	}
	return true;
}

struct CollapseTopo @local
{
	sz shared_count;
	sz[2] shared_tris;
	uint[2] opp_verts;
}

struct CollapsePins @local
{
	bool pin_u;
	bool pin_v;
	bool u_sym;
	bool v_sym;
	bool sharp_break;
	bool edge_is_uv_seam;
	bool edge_is_uv_dart;
	bool both_on_relaxed_uv_seam;
	Vec2f uv_u0;
	Vec2f uv_v0;
	Vec2f uv_u1;
	Vec2f uv_v1;
}

fn void expand_tri_ring_aabb(DecimateCtx* ctx, List {sz}* tri_list, Aabb3d* box) @local
{
	foreach (ti : *tri_list)
	{
		WorkTri* tri = &ctx.tris[ti];
		for (sz k = 0; k < 3; k++) box.expand(ctx.pos[tri.v[k]]);
	}
}

// Find live triangles shared by `(u, v)` and enforce 2-manifold orientation + exact simplicial link condition.
fn bool check_collapse_topology(
	DecimateCtx* ctx,
	uint u,
	uint v,
	VertStarInfo star_u,
	VertStarInfo star_v,
	CollapseTopo* out) @local
{
	*out = { .shared_tris = { -1, -1 } };
	uint fwd_dir = 0;
	uint rev_dir = 0;

	foreach (ti : ctx.tris_u)
	{
		WorkTri* tri = &ctx.tris[ti];
		if (tri_find_corner(tri, v) < 0) continue;

		if (out.shared_count >= 2) return false; // non-manifold edge (> 2 triangles)
		out.shared_tris[out.shared_count] = ti;

		for (sz k = 0; k < 3; k++)
		{
			if (tri.v[k] != u && tri.v[k] != v) out.opp_verts[out.shared_count] = tri.v[k];
		}

		if (tri_has_directed_edge(tri, u, v))
		{
			fwd_dir++;
		}
		else if (tri_has_directed_edge(tri, v, u))
		{
			rev_dir++;
		}
		out.shared_count++;
	}

	if (out.shared_count != 1 && out.shared_count != 2) return false;
	if (out.shared_count == 2 && (fwd_dir != 1 || rev_dir != 1)) return false;

	// Never collapse an isolated single triangle or pinch two boundary chains across an interior edge.
	if (out.shared_count == 1 && ctx.tris_u.len() + ctx.tris_v.len() <= 2) return false;
	if (out.shared_count == 2 && star_u.is_boundary && star_v.is_boundary) return false;

	// Vertex link condition: |N(u) ∩ N(v)| == |T(u, v)|.
	sz common_verts = 0;
	foreach (&eu : ctx.edges_u)
	{
		if (eu.w == v) continue;
		foreach (&ev_e : ctx.edges_v)
		{
			if (ev_e.w == eu.w)
			{
				common_verts++;
				break;
			}
		}
	}
	if (common_verts != out.shared_count) return false;

	// Edge link condition for closed/interior edges: forbid collapsing a 4-triangle tetrahedron shell.
	if (out.shared_count == 2
		&& tris_have_edge(ctx, &ctx.tris_u, out.opp_verts[0], out.opp_verts[1], out.shared_tris[0], out.shared_tris[1])
		&& tris_have_edge(ctx, &ctx.tris_v, out.opp_verts[0], out.opp_verts[1], out.shared_tris[0], out.shared_tris[1]))
	{
		return false;
	}

	return true;
}

// Check material, UV seam, sharp crease, and symmetry constraints, and resolve endpoint pinning.
fn bool resolve_collapse_pins(
	DecimateCtx* ctx,
	uint u,
	uint v,
	VertStarInfo star_u,
	VertStarInfo star_v,
	CollapseTopo* topo,
	double edge_len_sq,
	CollapsePins* out) @local
{
	*out = {};
	sz shared_count = topo.shared_count;
	sz[2] shared_tris = topo.shared_tris;

	// Material preservation checks.
	bool edge_is_mat_seam = shared_count == 2
		&& ctx.tris[shared_tris[0]].mat != ctx.tris[shared_tris[1]].mat;
	if (ctx.opts.preserve_materials)
	{
		if (star_u.mat_seams > 0 && star_v.mat_seams > 0 && !edge_is_mat_seam) return false;
		if (edge_is_mat_seam && star_u.mat_seams != 2 && star_v.mat_seams != 2) return false;

		// Ensure removing the shared triangles never eliminates a material completely.
		uint m0 = (uint)ctx.tris[shared_tris[0]].mat;
		if (shared_count == 1)
		{
			if ((ctx.mat_counts[m0] ?? 0) <= 1) return false;
		}
		else
		{
			uint m1 = (uint)ctx.tris[shared_tris[1]].mat;
			if (m0 == m1)
			{
				if ((ctx.mat_counts[m0] ?? 0) <= 2) return false;
			}
			else
			{
				if ((ctx.mat_counts[m0] ?? 0) <= 1 || (ctx.mat_counts[m1] ?? 0) <= 1) return false;
			}
		}
	}

	// UV seam inspection and protection.
	bool dart_u_welded = false;
	if (ctx.has_uvs)
	{
		WorkTri* t0 = &ctx.tris[shared_tris[0]];
		out.uv_u0 = t0.uv[tri_find_corner(t0, u)];
		out.uv_v0 = t0.uv[tri_find_corner(t0, v)];
		out.uv_u1 = out.uv_u0;
		out.uv_v1 = out.uv_v0;
		if (shared_count == 2)
		{
			WorkTri* t1 = &ctx.tris[shared_tris[1]];
			out.uv_u1 = t1.uv[tri_find_corner(t1, u)];
			out.uv_v1 = t1.uv[tri_find_corner(t1, v)];
			out.edge_is_uv_seam = !dec_uv_equal(out.uv_u0, out.uv_u1) || !dec_uv_equal(out.uv_v0, out.uv_v1);
			if (out.edge_is_uv_seam)
			{
				bool u_eq = dec_uv_equal(out.uv_u0, out.uv_u1);
				bool v_eq = dec_uv_equal(out.uv_v0, out.uv_v1);
				if (u_eq != v_eq)
				{
					out.edge_is_uv_dart = true;
					dart_u_welded = u_eq;
				}
			}
		}

		if (ctx.opts.preserve_uv && !ctx.opts.relax_uv_seams)
		{
			if (star_u.uv_seams > 0 && star_v.uv_seams > 0 && !out.edge_is_uv_seam) return false;
			if (out.edge_is_uv_seam)
			{
				if (star_u.uv_seams != 2 && star_v.uv_seams != 2) return false;
				// Reject dart tips where one endpoint is UV-split and the other is welded.
				if (out.edge_is_uv_dart) return false;
			}
		}
	}

	// Sharp crease protection: hard-lock only macroscopic planar corners outside relaxed LOD mode;
	// penalize curved/micro sharp collapses smoothly so noisy cavities never crush smooth domes.
	bool edge_is_sharp = ctx.detect_sharp && ctx.sharp_edges.has_key(undirected_edge_key(u, v));
	if (ctx.detect_sharp)
	{
		bool both_structural = ctx.vert_sharp[u] == STRUCTURAL_CORNER && ctx.vert_sharp[v] == STRUCTURAL_CORNER;
		if (!ctx.opts.relax_uv_seams && both_structural)
		{
			double min_struct = DEC_STRUCTURAL_EDGE_FRAC * ctx.min_extent;
			if (edge_len_sq >= min_struct * min_struct) return false;
		}
		bool cross_crease = ctx.vert_sharp[u] != NONE && ctx.vert_sharp[v] != NONE && !edge_is_sharp;
		bool two_corners = (ctx.vert_sharp[u] == CORNER || ctx.vert_sharp[u] == STRUCTURAL_CORNER)
			&& (ctx.vert_sharp[v] == CORNER || ctx.vert_sharp[v] == STRUCTURAL_CORNER);
		out.sharp_break = cross_crease || two_corners;
	}

	// Determine endpoint pinning constraints so boundaries, symmetry plane, and material seams never drift.
	out.u_sym = ctx.sym_x_plane && ctx.vert_on_sym[u];
	out.v_sym = ctx.sym_x_plane && ctx.vert_on_sym[v];

	if (ctx.sym_x_plane)
	{
		sz s0 = shared_tris[0];
		sz s1 = shared_count > 1 ? shared_tris[1] : -1;
		if (out.u_sym && !out.v_sym)
		{
			if (!check_interior_to_sym_collapse(ctx, u, v, &ctx.edges_u, &ctx.edges_v, &ctx.tris_v, topo.opp_verts, shared_count, s0, s1))
			{
				return false;
			}
			out.pin_u = true;
		}
		else if (out.v_sym && !out.u_sym)
		{
			if (!check_interior_to_sym_collapse(ctx, v, u, &ctx.edges_v, &ctx.edges_u, &ctx.tris_u, topo.opp_verts, shared_count, s0, s1))
			{
				return false;
			}
			out.pin_v = true;
		}
	}

	if (ctx.opts.preserve_boundary)
	{
		if (star_u.is_real_boundary && !star_v.is_real_boundary) out.pin_u = true;
		if (star_v.is_real_boundary && !star_u.is_real_boundary) out.pin_v = true;
	}
	if (ctx.opts.preserve_materials)
	{
		if (star_u.mat_seams > 0 && star_v.mat_seams == 0) out.pin_u = true;
		if (star_v.mat_seams > 0 && star_u.mat_seams == 0) out.pin_v = true;
		if (edge_is_mat_seam)
		{
			if (star_u.mat_seams != 2) out.pin_u = true;
			if (star_v.mat_seams != 2) out.pin_v = true;
		}
	}
	if (out.pin_u && out.pin_v) return false;

	if (ctx.opts.preserve_uv && ctx.has_uvs)
	{
		if (!ctx.opts.relax_uv_seams)
		{
			if (star_u.uv_seams > 0 && star_v.uv_seams == 0) out.pin_u = true;
			if (star_v.uv_seams > 0 && star_u.uv_seams == 0) out.pin_v = true;
			if (out.edge_is_uv_seam)
			{
				if (star_u.uv_seams != 2) out.pin_u = true;
				if (star_v.uv_seams != 2) out.pin_v = true;
			}
		}
		else
		{
			// On a dart tip, collapsing onto the welded endpoint avoids ambiguous multi-side UV updates.
			if (out.edge_is_uv_dart)
			{
				if (dart_u_welded) { out.pin_u = true; }
				else { out.pin_v = true; }
			}
			else if (!out.pin_u && !out.pin_v)
			{
				if (star_u.uv_seams > 0 && star_v.uv_seams == 0) { out.pin_u = true; }
				else if (star_v.uv_seams > 0 && star_u.uv_seams == 0) { out.pin_v = true; }
				else if (out.edge_is_uv_seam && star_u.uv_seams != 2 && star_v.uv_seams == 2) { out.pin_u = true; }
				else if (out.edge_is_uv_seam && star_v.uv_seams != 2 && star_u.uv_seams == 2) { out.pin_v = true; }
			}
			out.both_on_relaxed_uv_seam = star_u.uv_seams > 0 && star_v.uv_seams > 0;
		}
	}
	if (out.pin_u && out.pin_v) return false;

	if (ctx.detect_sharp && !out.pin_u && !out.pin_v)
	{
		if (ctx.vert_sharp[u] != NONE && ctx.vert_sharp[v] == NONE)
		{
			out.pin_u = true;
		}
		else if (ctx.vert_sharp[v] != NONE && ctx.vert_sharp[u] == NONE)
		{
			out.pin_v = true;
		}
		else if (!ctx.opts.relax_uv_seams)
		{
			if (ctx.vert_sharp[u] == STRUCTURAL_CORNER && ctx.vert_sharp[v] != STRUCTURAL_CORNER) out.pin_u = true;
			if (ctx.vert_sharp[v] == STRUCTURAL_CORNER && ctx.vert_sharp[u] != STRUCTURAL_CORNER) out.pin_v = true;
		}
	}

	return !(out.pin_u && out.pin_v);
}

// Generate QEM target position candidates sorted by lowest quadric error.
fn sz build_collapse_candidates(
	DecimateCtx* ctx,
	uint u,
	uint v,
	CollapsePins* pins,
	double edge_len_sq,
	CandidatePos[5]* cands) @local
{
	Vec3d pu = ctx.pos[u];
	Vec3d pv = ctx.pos[v];
	Vec3d edge_vec = pv - pu;
	SymMat4 q = ctx.quadrics[u].add(ctx.quadrics[v]);

	if (pins.pin_u)
	{
		(*cands)[0] = { .pos = pu, .cost = q.eval(pu), .seg_t = 0.0 };
		return 1;
	}
	if (pins.pin_v)
	{
		(*cands)[0] = { .pos = pv, .cost = q.eval(pv), .seg_t = 1.0 };
		return 1;
	}

	sz count = 0;
	Vec3d mid = (pu + pv) * 0.5;
	bool both_sym = pins.u_sym && pins.v_sym;

	// When both endpoints lie on relaxed UV seams, prefer staying on the edge segment/endpoints.
	Vec3d p_opt;
	bool has_opt = !pins.both_on_relaxed_uv_seam
		&& (both_sym ? q.solve_optimal_on_x0(&p_opt) : q.solve_optimal(&p_opt));
	if (has_opt)
	{
		Vec3d off = p_opt - mid;
		if (off.dot(off) <= 0.5625 * edge_len_sq + 1e-18)
		{
			// Keep the optimal point within the 1-ring AABB so curved surfaces never spike outward.
			Aabb3d ring_box;
			ring_box.expand(pu);
			ring_box.expand(pv);
			expand_tri_ring_aabb(ctx, &ctx.tris_u, &ring_box);
			expand_tri_ring_aabb(ctx, &ctx.tris_v, &ring_box);
			if (ring_box.contains_point(p_opt, 1e-9))
			{
				if (both_sym) p_opt.x = 0.0;
				double t_opt = edge_len_sq > 1e-24
					? math::clamp((p_opt - pu).dot(edge_vec) / edge_len_sq, 0.0, 1.0)
					: 0.5;
				(*cands)[count++] = { .pos = p_opt, .cost = q.eval(p_opt), .seg_t = t_opt };
			}
		}
	}

	double t_seg = q.optimal_segment_t(pu, pv);
	Vec3d p_seg = pu + edge_vec * t_seg;
	if (both_sym)
	{
		p_seg.x = 0.0;
		mid.x = 0.0;
	}
	(*cands)[count++] = { .pos = p_seg, .cost = q.eval(p_seg), .seg_t = t_seg };
	(*cands)[count++] = { .pos = mid, .cost = q.eval(mid), .seg_t = 0.5 };
	(*cands)[count++] = { .pos = pu, .cost = q.eval(pu), .seg_t = 0.0 };
	(*cands)[count++] = { .pos = pv, .cost = q.eval(pv), .seg_t = 1.0 };

	// Insertion-sort candidates by lowest quadric error.
	for (sz i = 1; i < count; i++)
	{
		CandidatePos key = (*cands)[i];
		sz j = i - 1;
		while (j >= 0 && (*cands)[j].cost > key.cost)
		{
			(*cands)[j + 1] = (*cands)[j];
			j--;
		}
		(*cands)[j + 1] = key;
	}
	return count;
}

fn CollapseEval evaluate_collapse(DecimateCtx* ctx, uint u, uint v) @local
{
	CollapseEval res;
	if (u == v || !ctx.vert_alive[u] || !ctx.vert_alive[v]) return res;

	VertStarInfo star_u = collect_vert_star(ctx, u, &ctx.tris_u, &ctx.edges_u);
	VertStarInfo star_v = collect_vert_star(ctx, v, &ctx.tris_v, &ctx.edges_v);

	CollapseTopo topo;
	if (!check_collapse_topology(ctx, u, v, star_u, star_v, &topo)) return res;

	Vec3d pu = ctx.pos[u];
	Vec3d pv = ctx.pos[v];
	Vec3d edge_vec = pv - pu;
	double edge_len_sq = edge_vec.dot(edge_vec);

	CollapsePins pins;
	if (!resolve_collapse_pins(ctx, u, v, star_u, star_v, &topo, edge_len_sq, &pins)) return res;

	CandidatePos[5] cands;
	sz cand_count = build_collapse_candidates(ctx, u, v, &pins, edge_len_sq, &cands);

	res.edge_is_uv_seam = pins.edge_is_uv_seam;
	res.uv_u0 = pins.uv_u0;
	res.uv_v0 = pins.uv_v0;
	res.uv_u1 = pins.uv_u1;
	res.uv_v1 = pins.uv_v1;
	res.shared_count = topo.shared_count;
	res.shared_tris = topo.shared_tris;

	sz skip0 = topo.shared_tris[0];
	sz skip1 = topo.shared_count > 1 ? topo.shared_tris[1] : -1;

	double cost_mult = 1.0;
	double extra_edge_bias = 0.0;
	if (pins.sharp_break)
	{
		cost_mult *= 4.0;
		extra_edge_bias += DEC_SHARP_BREAK_EDGE_PENALTY * edge_len_sq * edge_len_sq;
	}
	if (pins.both_on_relaxed_uv_seam)
	{
		bool straight_seam = pins.edge_is_uv_seam && star_u.uv_seams == 2 && star_v.uv_seams == 2 && !pins.edge_is_uv_dart;
		if (straight_seam)
		{
			cost_mult *= 1.5;
			extra_edge_bias += 0.25 * DEC_RELAXED_SEAM_EDGE_PENALTY * edge_len_sq * edge_len_sq;
		}
		else
		{
			cost_mult *= 3.0;
			extra_edge_bias += DEC_RELAXED_SEAM_EDGE_PENALTY * edge_len_sq * edge_len_sq;
		}
	}

	double min_int_x = 0.0;
	if (ctx.sym_x_plane && !pins.u_sym && !pins.v_sym)
	{
		min_int_x = math::min(DEC_SYM_PLANE_EPS * 2.0, math::min(pu.x, pv.x));
	}

	for (sz i = 0; i < cand_count; i++)
	{
		CandidatePos c = cands[i];
		if (!kmath::is_finite_vec3d(c.pos) || !math::is_finite(c.cost)) continue;
		if (ctx.sym_x_plane)
		{
			if (pins.u_sym || pins.v_sym)
			{
				c.pos.x = 0.0;
			}
			else if (c.pos.x <= DEC_SYM_PLANE_EPS || c.pos.x < min_int_x - 1e-12)
			{
				continue;
			}
		}
		if (!check_uv_seam_compat(ctx, u, v, &res, c.seg_t)) continue;
		double reg_u = 0.0;
		double reg_v = 0.0;
		if (!check_tri_list_flip(ctx, &ctx.tris_u, u, c.pos, skip0, skip1, &reg_u)) continue;
		if (!check_tri_list_flip(ctx, &ctx.tris_v, v, c.pos, skip0, skip1, &reg_v)) continue;

		double fw = eval_focus_weight(ctx.focus_local, c.pos);
		double curv_pen = DEC_CURV_AREA_REG * (reg_u + reg_v) * fw;
		double total_cost = c.cost * cost_mult + curv_pen + extra_edge_bias * fw;

		res.valid = true;
		res.cost = total_cost;
		res.pos = c.pos;
		res.seg_t = c.seg_t;
		return res;
	}

	return res;
}

fn void push_edge_candidate(DecimateCtx* ctx, uint a, uint b) @local
{
	uint u = a < b ? a : b;
	uint v = a < b ? b : a;
	CollapseEval ev = evaluate_collapse(ctx, u, v);
	if (!ev.valid) return;
	ctx.heap.push({
		.cost = ev.cost,
		.u = u,
		.v = v,
		.ver_u = ctx.vert_ver[u],
		.ver_v = ctx.vert_ver[v],
	});
}

fn void update_corner_uv_seam(DecimateCtx* ctx, WorkTri* tri, sz corner, Vec2f ref0, Vec2f ref1, Vec2f new0, Vec2f new1) @local
{
	Vec2f cur = tri.uv[corner];
	bool m0 = dec_uv_equal(cur, ref0);
	bool m1 = dec_uv_equal(cur, ref1);
	if (m0 && m1)
	{
		tri.uv[corner] = dec_uv_dist_sq(cur, ref0) <= dec_uv_dist_sq(cur, ref1) ? new0 : new1;
	}
	else if (m0)
	{
		tri.uv[corner] = new0;
	}
	else if (m1)
	{
		tri.uv[corner] = new1;
	}
	else if (!ctx.opts.preserve_uv)
	{
		tri.uv[corner] = new0;
	}
}

fn void execute_collapse(DecimateCtx* ctx, uint u, uint v, CollapseEval* ev) @local
{
	// 1. Kill removed triangles and update material counts.
	for (sz i = 0; i < ev.shared_count; i++)
	{
		sz ti = ev.shared_tris[i];
		ctx.tris[ti].alive = false;
		ctx.live_tris--;
		if (ctx.opts.preserve_materials)
		{
			uint mat = (uint)ctx.tris[ti].mat;
			sz cnt = ctx.mat_counts[mat] ?? 0;
			if (cnt > 0) ctx.mat_counts[mat] = cnt - 1;
		}
	}

	// 2. Merge vertex v into u.
	ctx.pos[u] = ev.pos;
	ctx.quadrics[u] = ctx.quadrics[u].add(ctx.quadrics[v]);
	if (ctx.sym_x_plane && ctx.vert_on_sym[v]) ctx.vert_on_sym[u] = true;
	ctx.vert_alive[v] = false;
	ctx.vert_ver[u]++;
	ctx.vert_ver[v]++;

	// 3. Transfer sharp edge flags from v to u.
	if (ctx.detect_sharp)
	{
		(void)ctx.sharp_edges.remove(undirected_edge_key(u, v));
		sz sc = ctx.vert_tri_head[v];
		while (sc >= 0)
		{
			sz ti = ctx.adj_nodes[sc].tri;
			sc = ctx.adj_nodes[sc].next;
			if (!ctx.tris[ti].alive) continue;
			WorkTri* tri = &ctx.tris[ti];
			for (sz k = 0; k < 3; k++)
			{
				uint w = tri.v[k];
				if (w == u || w == v) continue;
				ulong kv = undirected_edge_key(v, w);
				if (ctx.sharp_edges.has_key(kv))
				{
					(void)ctx.sharp_edges.remove(kv);
					ctx.sharp_edges[undirected_edge_key(u, w)] = true;
				}
			}
		}
		// Transfer count==1 symmetry-seam sharp edges whose sole `+X` triangle was just collapsed.
		for (sz i = 0; i < ev.shared_count; i++)
		{
			WorkTri* tri = &ctx.tris[ev.shared_tris[i]];
			for (sz k = 0; k < 3; k++)
			{
				uint opp = tri.v[k];
				if (opp == u || opp == v) continue;
				ulong kv = undirected_edge_key(v, opp);
				if (ctx.sharp_edges.has_key(kv))
				{
					(void)ctx.sharp_edges.remove(kv);
					if (ctx.sym_x_plane && ctx.vert_on_sym[u] && ctx.vert_on_sym[opp])
					{
						ctx.sharp_edges[undirected_edge_key(u, opp)] = true;
					}
				}
			}
		}
		if (ctx.vert_sharp[v].ordinal > ctx.vert_sharp[u].ordinal) ctx.vert_sharp[u] = ctx.vert_sharp[v];
	}

	Vec2f uv_new0 = { 0, 0 };
	Vec2f uv_new1 = { 0, 0 };
	if (ctx.has_uvs)
	{
		uv_new0 = dec_uv_lerp(ev.uv_u0, ev.uv_v0, ev.seg_t);
		uv_new1 = ev.edge_is_uv_seam ? dec_uv_lerp(ev.uv_u1, ev.uv_v1, ev.seg_t) : uv_new0;
	}

	// 4. Prune dead triangles from u's adjacency list and update u's corner UVs.
	sz prev = -1;
	sz cur = ctx.vert_tri_head[u];
	while (cur >= 0)
	{
		sz next = ctx.adj_nodes[cur].next;
		sz ti = ctx.adj_nodes[cur].tri;
		if (!ctx.tris[ti].alive)
		{
			if (prev < 0)
			{
				ctx.vert_tri_head[u] = next;
			}
			else
			{
				ctx.adj_nodes[prev].next = next;
			}
			cur = next;
			continue;
		}

		if (ctx.has_uvs && ev.seg_t > 0.0)
		{
			sz k = tri_find_corner(&ctx.tris[ti], u);
			if (k >= 0)
			{
				update_corner_uv_seam(ctx, &ctx.tris[ti], k, ev.uv_u0, ev.uv_u1, uv_new0, uv_new1);
			}
		}

		prev = cur;
		cur = next;
	}

	// 5. Reassign v's surviving triangles to u and splice their adjacency nodes into u's list.
	cur = ctx.vert_tri_head[v];
	while (cur >= 0)
	{
		sz next = ctx.adj_nodes[cur].next;
		sz ti = ctx.adj_nodes[cur].tri;
		if (ctx.tris[ti].alive)
		{
			sz k = tri_find_corner(&ctx.tris[ti], v);
			if (k >= 0)
			{
				ctx.tris[ti].v[k] = u;
				if (ctx.has_uvs && ev.seg_t < 1.0)
				{
					update_corner_uv_seam(ctx, &ctx.tris[ti], k, ev.uv_v0, ev.uv_v1, uv_new0, uv_new1);
				}
			}
			ctx.adj_nodes[cur].next = ctx.vert_tri_head[u];
			ctx.vert_tri_head[u] = cur;
		}
		cur = next;
	}
	ctx.vert_tri_head[v] = -1;

	// 6. Collect u's updated 1-ring vertices and link edges, then push fresh heap entries.
	ctx.ring_verts.clear();
	ctx.link_edges.clear();
	cur = ctx.vert_tri_head[u];
	while (cur >= 0)
	{
		sz ti = ctx.adj_nodes[cur].tri;
		cur = ctx.adj_nodes[cur].next;
		if (!ctx.tris[ti].alive) continue;

		WorkTri* tri = &ctx.tris[ti];
		sz k = tri_find_corner(tri, u);
		if (k < 0) continue;

		uint w1 = tri.v[(k + 1) % 3];
		uint w2 = tri.v[(k + 2) % 3];

		push_unique {uint}(&ctx.ring_verts, w1);
		push_unique {uint}(&ctx.ring_verts, w2);
		push_unique {ulong}(&ctx.link_edges, undirected_edge_key(w1, w2));
	}

	foreach (w : ctx.ring_verts) push_edge_candidate(ctx, u, w);
	foreach (lk : ctx.link_edges)
	{
		uint a = (uint)(lk >> 32);
		uint b = (uint)(lk & 0xFFFFFFFF);
		push_edge_candidate(ctx, a, b);
	}
}

fn void classify_initial_edge(
	DecimateCtx* ctx,
	InitEdge ie,
	Vec3d[] tri_normals,
	double cos_sharp,
	uint[] sharp_deg,
	bool[] nonsharp_curved) @local
{
	Vec3d ev = ctx.pos[ie.b] - ctx.pos[ie.a];
	double len_sq = ev.dot(ev);
	if (len_sq <= 1e-24) return;
	double fw = eval_focus_weight(ctx.focus_local, (ctx.pos[ie.a] + ctx.pos[ie.b]) * 0.5);

	if (ie.count == 1)
	{
		if (ctx.sym_x_plane && ctx.vert_on_sym[ie.a] && ctx.vert_on_sym[ie.b])
		{
			// Symmetry-plane seam edge: interior in the mirrored full mesh, so classify crease against its `-X` twin.
			Vec3d n0 = tri_normals[ie.t0];
			if (ctx.detect_sharp && n0.dot(n0) > 0.5)
			{
				Vec3d n1 = { -n0.x, n0.y, n0.z };
				double ndot = n0.dot(n1);
				if (ndot < cos_sharp - 1e-6)
				{
					add_edge_perp_penalty(ctx, ie.a, ie.b, ev, n0, n1, DEC_SHARP_WEIGHT * len_sq * fw);
					ctx.sharp_edges[undirected_edge_key(ie.a, ie.b)] = true;
					sharp_deg[ie.a]++;
					sharp_deg[ie.b]++;
				}
				else if (ndot < DEC_PLANAR_CORNER_DOT)
				{
					nonsharp_curved[ie.a] = true;
					nonsharp_curved[ie.b] = true;
				}
			}
			return;
		}
		if (!ctx.opts.preserve_boundary) return;
		Vec3d n_perp = kmath::vec3d_safe_norm(ev.cross(tri_normals[ie.t0]));
		if (n_perp.dot(n_perp) <= 0.5) return;
		SymMat4 kp = sym_mat4_plane(n_perp, -n_perp.dot(ctx.pos[ie.a]), DEC_BOUNDARY_WEIGHT * len_sq * fw);
		ctx.quadrics[ie.a] = ctx.quadrics[ie.a].add(kp);
		ctx.quadrics[ie.b] = ctx.quadrics[ie.b].add(kp);
		return;
	}

	if (ie.count != 2) return;

	Vec3d n0 = tri_normals[ie.t0];
	Vec3d n1 = tri_normals[ie.t1];

	if (ctx.opts.preserve_materials && ctx.tris[ie.t0].mat != ctx.tris[ie.t1].mat)
	{
		add_edge_perp_penalty(ctx, ie.a, ie.b, ev, n0, n1, DEC_MATERIAL_WEIGHT * len_sq * fw);
	}

	if (ctx.opts.preserve_uv && ctx.has_uvs && is_tri_edge_uv_seam(&ctx.tris[ie.t0], &ctx.tris[ie.t1], ie.a, ie.b))
	{
		double uv_w = ctx.opts.relax_uv_seams ? DEC_UV_SEAM_RELAXED_WEIGHT : DEC_UV_SEAM_WEIGHT;
		add_edge_perp_penalty(ctx, ie.a, ie.b, ev, n0, n1, uv_w * len_sq * fw);
	}

	if (ctx.detect_sharp && n0.dot(n0) > 0.5 && n1.dot(n1) > 0.5)
	{
		double ndot = n0.dot(n1);
		if (ndot < cos_sharp - 1e-6)
		{
			add_edge_perp_penalty(ctx, ie.a, ie.b, ev, n0, n1, DEC_SHARP_WEIGHT * len_sq * fw);
			ctx.sharp_edges[undirected_edge_key(ie.a, ie.b)] = true;
			bool sym_cross = ctx.sym_x_plane && (ctx.vert_on_sym[ie.a] != ctx.vert_on_sym[ie.b]);
			sharp_deg[ie.a] += (sym_cross && ctx.vert_on_sym[ie.a]) ? 2 : 1;
			sharp_deg[ie.b] += (sym_cross && ctx.vert_on_sym[ie.b]) ? 2 : 1;
		}
		else if (ndot < DEC_PLANAR_CORNER_DOT)
		{
			nonsharp_curved[ie.a] = true;
			nonsharp_curved[ie.b] = true;
		}
	}
}

fn void finalize_decimate_uvs(PolyMesh* out, bool auto_uv) @local
{
	if (!out.is_empty() && auto_uv)
	{
		out.fill_default_box_uvs(1.0);
	}
	else if (out.is_empty())
	{
		out.uvs.clear();
		out.uvs_auto = false;
	}
}

fn PolyMesh op_decimate_core(
	PolyMesh* mesh,
	DecimateOptions opts,
	sz goal_tris,
	bool sym_x_plane,
	Allocator allocator) @local
{
	sz input_tris = mesh.tri_count();
	PolyMesh out;
	out.init_like(mesh, allocator);
	bool auto_uv = mesh.uvs_auto;

	@pool()
	{
		sz vert_count = mesh.verts.len();
		// Auto-generated metric box UVs are not authored chart boundaries and must not lock QEM collapses.
		bool has_uvs = !auto_uv && mesh.uvs.len() == mesh.face_verts.len() && mesh.uvs.len() > 0;
		bool detect_sharp = opts.sharp_angle_deg > 0.0 && opts.sharp_angle_deg < 180.0;
		double cos_sharp = detect_sharp ? math::cos(kmath::deg_to_rad(opts.sharp_angle_deg)) : -2.0;

		// Shift working coordinates to the AABB center to preserve floating-point conditioning.
		// Keep `origin.x == 0` in symmetric mode so `ctx.pos[i].x == 0.0` is exact on the mirror plane.
		Aabb3d box = mesh.aabb();
		Vec3d origin = box.center();
		if (sym_x_plane) origin.x = 0.0;
		Vec3d box_sz = box.size();
		double diag = math::sqrt(box_sz.dot(box_sz));
		double min_ext = diag;
		if (box_sz.x > 1e-9 && box_sz.x < min_ext) min_ext = box_sz.x;
		if (box_sz.y > 1e-9 && box_sz.y < min_ext) min_ext = box_sz.y;
		if (box_sz.z > 1e-9 && box_sz.z < min_ext) min_ext = box_sz.z;

		DecimateFocus[] focus_local = {};
		if (opts.focus.len > 0)
		{
			focus_local = alloc::new_array(tmem, DecimateFocus, opts.focus.len);
			foreach (i, f : opts.focus)
			{
				focus_local[i] = {
					.center = f.center - origin,
					.radius = f.radius,
					.weight = f.weight,
				};
			}
		}

		DecimateCtx ctx;
		ctx.opts = opts;
		ctx.focus_local = focus_local;
		ctx.min_extent = min_ext;
		ctx.has_uvs = has_uvs;
		ctx.detect_sharp = detect_sharp;
		ctx.sym_x_plane = sym_x_plane;
		ctx.pos = alloc::new_array(tmem, Vec3d, vert_count);
		ctx.quadrics = alloc::new_array(tmem, SymMat4, vert_count);
		ctx.vert_ver = alloc::new_array(tmem, uint, vert_count);
		ctx.vert_alive = alloc::new_array(tmem, bool, vert_count);
		ctx.vert_on_sym = sym_x_plane ? alloc::new_array(tmem, bool, vert_count) : {};
		ctx.vert_sharp = alloc::new_array(tmem, SharpKind, vert_count);
		ctx.vert_tri_head = alloc::new_array(tmem, sz, vert_count);
		ctx.adj_nodes.tinit(input_tris * 3 + 16);
		ctx.tris = alloc::new_array(tmem, WorkTri, input_tris);
		ctx.sharp_edges.tinit(detect_sharp ? input_tris + 16 : 4);
		ctx.mat_counts.tinit(16);
		ctx.heap.tinit(input_tris * 3 + 16);
		ctx.tris_u.tinit(32);
		ctx.tris_v.tinit(32);
		ctx.edges_u.tinit(32);
		ctx.edges_v.tinit(32);
		ctx.ring_verts.tinit(32);
		ctx.link_edges.tinit(32);

		for (sz i = 0; i < vert_count; i++)
		{
			Vec3d p = mesh.verts[i] - origin;
			if (sym_x_plane && math::abs(p.x) <= DEC_SYM_PLANE_EPS)
			{
				p.x = 0.0;
				ctx.vert_on_sym[i] = true;
			}
			ctx.pos[i] = p;
			ctx.vert_alive[i] = true;
			ctx.vert_tri_head[i] = -1;
		}

		// Triangulate input polygon faces identically to `PolyMesh.triangulate`.
		sz max_face_tris = 0;
		foreach (f : mesh.faces)
		{
			if (f.count >= 3 && f.count - 2 > max_face_tris) max_face_tris = f.count - 2;
		}
		sz[3][] face_tris = max_face_tris > 0 ? alloc::new_array(tmem, sz[3], max_face_tris) : {};
		Vec3d[] vert_slice = mesh.verts.array_view();

		sz tri_len = 0;
		for (sz fi = 0; fi < mesh.faces.len(); fi++)
		{
			Face f = mesh.faces[fi];
			if (f.count < 3) continue;
			uint[] loop = mesh.face_indices(fi);
			sz n_tris = triangulate_face_corners(vert_slice, loop, { 0, 0, 0 }, face_tris);
			for (sz ti = 0; ti < n_tris; ti++)
			{
				sz[3] t = face_tris[ti];
				uint v0 = loop[t[0]];
				uint v1 = loop[t[1]];
				uint v2 = loop[t[2]];
				if (v0 == v1 || v1 == v2 || v2 == v0) continue;

				WorkTri wt = {
					.v = { v0, v1, v2 },
					.uv = {
						has_uvs ? mesh.uvs[f.start + t[0]] : (Vec2f){ 0, 0 },
						has_uvs ? mesh.uvs[f.start + t[1]] : (Vec2f){ 0, 0 },
						has_uvs ? mesh.uvs[f.start + t[2]] : (Vec2f){ 0, 0 },
					},
					.mat = f.material,
					.smooth_mode = f.smooth_mode,
					.smooth_angle_deg = f.smooth_angle_deg,
					.uv_weight = f.uv_weight,
					.region_id = f.region_id,
					.alive = true,
				};
				sz idx = tri_len++;
				ctx.tris[idx] = wt;
				if (opts.preserve_materials)
				{
					uint mat = (uint)f.material;
					ctx.mat_counts[mat] = (ctx.mat_counts[mat] ?? 0) + 1;
				}
			}
		}
		ctx.tris = ctx.tris[:tri_len];
		ctx.live_tris = tri_len;

		// Build per-vertex adjacency lists, area-weighted face quadrics, and initial edge table.
		Vec3d[] tri_normals = alloc::new_array(tmem, Vec3d, tri_len);
		HashMap {ulong, InitEdge} init_edges;
		init_edges.tinit(tri_len * 3 + 16);

		for (sz ti = 0; ti < tri_len; ti++)
		{
			WorkTri* tri = &ctx.tris[ti];
			for (sz k = 0; k < 3; k++)
			{
				uint vi = tri.v[k];
				sz node_idx = ctx.adj_nodes.len();
				ctx.adj_nodes.push({ .tri = ti, .next = ctx.vert_tri_head[vi] });
				ctx.vert_tri_head[vi] = node_idx;

				uint vj = tri.v[(k + 1) % 3];
				uint lo = vi < vj ? vi : vj;
				uint hi = vi < vj ? vj : vi;
				ulong ek = undirected_edge_key(vi, vj);
				InitEdge ie = init_edges[ek] ?? { .a = lo, .b = hi, .t0 = -1, .t1 = -1 };
				if (ie.count == 0)
				{
					ie.t0 = ti;
				}
				else if (ie.count == 1)
				{
					ie.t1 = ti;
				}
				ie.count++;
				init_edges[ek] = ie;
			}

			Vec3d p0 = ctx.pos[tri.v[0]];
			Vec3d p1 = ctx.pos[tri.v[1]];
			Vec3d p2 = ctx.pos[tri.v[2]];
			Vec3d cross = (p1 - p0).cross(p2 - p0);
			double cross_len = math::sqrt(cross.dot(cross));
			if (cross_len > 1e-15)
			{
				Vec3d n = cross / cross_len;
				tri_normals[ti] = n;
				double area = 0.5 * cross_len;
				double fw = eval_focus_weight(ctx.focus_local, (p0 + p1 + p2) * (1.0 / 3.0));
				double weight = (area > 1e-12 ? area : 1e-12) * fw;
				double d_plane = -n.dot(p0);
				SymMat4 kp = sym_mat4_plane(n, d_plane, weight);
				ctx.quadrics[tri.v[0]] = ctx.quadrics[tri.v[0]].add(kp);
				ctx.quadrics[tri.v[1]] = ctx.quadrics[tri.v[1]].add(kp);
				ctx.quadrics[tri.v[2]] = ctx.quadrics[tri.v[2]].add(kp);

				// Give `x = 0` vertices the exact mirrored `-X` twin plane so their quadrics match the full mesh.
				if (sym_x_plane)
				{
					SymMat4 kp_mir = sym_mat4_plane({ -n.x, n.y, n.z }, d_plane, weight);
					for (sz k = 0; k < 3; k++)
					{
						if (ctx.vert_on_sym[tri.v[k]])
						{
							ctx.quadrics[tri.v[k]] = ctx.quadrics[tri.v[k]].add(kp_mir);
						}
					}
				}
			}
		}

		// Classify boundary, material, UV-seam, and sharp crease edges and add penalty planes.
		uint[] sharp_deg = alloc::new_array(tmem, uint, vert_count);
		bool[] nonsharp_curved = alloc::new_array(tmem, bool, vert_count);
		init_edges.@each(; ulong _k, InitEdge ie)
		{
			classify_initial_edge(&ctx, ie, tri_normals, cos_sharp, sharp_deg, nonsharp_curved);
		};

		if (detect_sharp)
		{
			for (sz i = 0; i < vert_count; i++)
			{
				if (sharp_deg[i] >= 3)
				{
					ctx.vert_sharp[i] = nonsharp_curved[i] ? CORNER : STRUCTURAL_CORNER;
				}
				else if (sharp_deg[i] >= 1)
				{
					ctx.vert_sharp[i] = CREASE;
				}
			}
		}

		// Seed the priority queue with every valid initial edge collapse.
		init_edges.@each(; ulong _k, InitEdge ie)
		{
			push_edge_candidate(&ctx, ie.a, ie.b);
		};

		// Iteratively pop the lowest-error collapse until target or max_error is reached.
		while (ctx.live_tris > goal_tris && !ctx.heap.empty())
		{
			HeapItem item = ctx.heap.pop();
			if (!ctx.vert_alive[item.u] || !ctx.vert_alive[item.v]) continue;
			if (item.ver_u != ctx.vert_ver[item.u] || item.ver_v != ctx.vert_ver[item.v]) continue;
			if (opts.max_error > 0.0 && item.cost > opts.max_error) break;

			CollapseEval ev = evaluate_collapse(&ctx, item.u, item.v);
			if (!ev.valid) continue;

			// Re-queue if a neighbor collapse raised this edge's true cost.
			if (ev.cost > item.cost + 1e-12)
			{
				ctx.heap.push({
					.cost = ev.cost,
					.u = item.u,
					.v = item.v,
					.ver_u = ctx.vert_ver[item.u],
					.ver_v = ctx.vert_ver[item.v],
				});
				continue;
			}

			if (opts.max_error > 0.0 && ev.cost > opts.max_error) break;

			execute_collapse(&ctx, item.u, item.v, &ev);
		}

		// Compact surviving vertices and triangles into the caller-owned output mesh.
		uint[] vert_remap = alloc::new_array(tmem, uint, vert_count);
		foreach (&r : vert_remap) *r = uint::max;

		out.faces.reserve(ctx.live_tris);
		out.face_verts.reserve(ctx.live_tris * 3);
		if (has_uvs) out.uvs.reserve(ctx.live_tris * 3);

		foreach (&tri : ctx.tris)
		{
			if (!tri.alive) continue;
			uint[3] fv;
			for (sz k = 0; k < 3; k++)
			{
				uint old_v = tri.v[k];
				uint nv = vert_remap[old_v];
				if (nv == uint::max)
				{
					Vec3d wp = ctx.pos[old_v] + origin;
					if (sym_x_plane && ctx.vert_on_sym[old_v]) wp.x = 0.0;
					nv = out.add_vert(wp);
					vert_remap[old_v] = nv;
				}
				fv[k] = nv;
			}
			out.add_face(fv[..], tri.mat, tri.smooth_mode, tri.smooth_angle_deg, tri.uv_weight, tri.region_id);
			if (has_uvs)
			{
				out.uvs.push(tri.uv[0]);
				out.uvs.push(tri.uv[1]);
				out.uvs.push(tri.uv[2]);
			}
		}
	};

	finalize_decimate_uvs(&out, auto_uv);
	return out;
}

fn PolyMesh? op_decimate_symmetric(
	PolyMesh* mesh,
	DecimateOptions opts,
	sz goal_tris,
	Allocator allocator) @local
{
	PolyMesh bisected = op_bisect(mesh, { 1.0, 0.0, 0.0 }, 0.0, clear_inner: true, cap: false, allocator: allocator)!;
	defer bisected.free();

	PolyMesh half = clone_without_plane_faces(&bisected, X, DEC_SYM_PLANE_EPS, allocator);
	defer half.free();
	half.weld_vertices(DEC_SYM_PLANE_EPS);

	sz half_in_tris = half.tri_count();
	if (half.faces.len() == 0 || half.verts.len() == 0 || half_in_tris == 0)
	{
		return op_decimate_core(mesh, opts, goal_tris, false, allocator);
	}

	sz half_goal = goal_tris / 2;
	if (half_goal < 2) half_goal = 2;

	DecimateOptions half_opts = opts;
	half_opts.symmetric = false;
	half_opts.target_tris = half_goal;

	PolyMesh half_dec;
	@pool()
	{
		if (opts.focus.len > 0)
		{
			DecimateFocus[] sym_focus = alloc::new_array(tmem, DecimateFocus, opts.focus.len);
			foreach (i, f : opts.focus)
			{
				sym_focus[i] = {
					.center = { math::abs(f.center.x), f.center.y, f.center.z },
					.radius = f.radius,
					.weight = f.weight,
				};
			}
			half_opts.focus = sym_focus;
		}

		if (half_in_tris <= half_goal)
		{
			half_dec = half.clone(allocator);
		}
		else
		{
			half_dec = op_decimate_core(&half, half_opts, half_goal, true, allocator);
		}
	};
	defer half_dec.free();

	PolyMesh mirrored = op_mirror(&half_dec, X, keep_original: true, weld: true, allocator: allocator);
	mirrored.copy_meta_from(mesh);
	finalize_decimate_uvs(&mirrored, mesh.uvs_auto);
	return mirrored;
}

<*
 Decimate `mesh` via Garland-Heckbert Quadric Error Metric (QEM) iterative edge collapse.

 Preserves 2-manifoldness, Euler genus, consistent winding, and (per `opts`) open
 boundaries, material regions, UV seams, sharp creases, and exact X-mirror symmetry when
 `opts.symmetric` is true. Returns a lossless clone when `mesh` already has `<= target` triangles.

 @param [&in] mesh : "Input polygonal mesh"
 @param opts : "Decimation target and preservation options"
 @param [&inout] allocator : "Allocator for the returned decimated mesh"

 @return "Owned decimated triangle mesh"
 @return? INVALID_DECIMATE_ARGS
*>
fn PolyMesh? op_decimate(PolyMesh* mesh, DecimateOptions opts, Allocator allocator = mem)
{
	if (opts.target_tris < 0) return INVALID_DECIMATE_ARGS~;
	if (opts.target_tris == 0)
	{
		if (!math::is_finite(opts.ratio) || opts.ratio <= 0.0 || opts.ratio > 1.0)
		{
			return INVALID_DECIMATE_ARGS~;
		}
	}
	if (!math::is_finite(opts.max_error) || opts.max_error < 0.0) return INVALID_DECIMATE_ARGS~;
	if (!math::is_finite(opts.sharp_angle_deg) || opts.sharp_angle_deg < 0.0 || opts.sharp_angle_deg > 180.0)
	{
		return INVALID_DECIMATE_ARGS~;
	}
	foreach (f : opts.focus)
	{
		if (!kmath::is_finite_vec3d(f.center)
			|| !math::is_finite(f.radius) || f.radius <= 0.0
			|| !math::is_finite(f.weight) || f.weight <= 0.0)
		{
			return INVALID_DECIMATE_ARGS~;
		}
	}

	sz input_tris = mesh.tri_count();
	if (mesh.faces.len() == 0 || mesh.verts.len() == 0 || input_tris == 0)
	{
		return mesh.clone(allocator);
	}

	sz goal_tris = opts.target_tris > 0
		? opts.target_tris
		: (sz)math::round((double)input_tris * opts.ratio);
	if (goal_tris < 1) goal_tris = 1;

	if (input_tris <= goal_tris)
	{
		return mesh.clone(allocator);
	}

	if (opts.symmetric)
	{
		if (try sym_out = op_decimate_symmetric(mesh, opts, goal_tris, allocator))
		{
			return sym_out;
		}
	}

	return op_decimate_core(mesh, opts, goal_tris, false, allocator);
}
