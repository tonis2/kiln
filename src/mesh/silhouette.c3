<*
 Organic curvature, silhouette shaping, pose-invariant limb profiling, and Bernstein FFD
 cage deformation for `PolyMesh`.

 Uses overshoot-free Fritsch-Carlson monotonic cubic Hermite splines, geodesic boundary
 feathering, and medial slice centerlines while preserving watertight 2-manifold topology,
 face materials, shading, UVs, collider metadata, extras, and `RegionId` tags.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import std::sort;
import kiln::kmath;

<* Returned when `op_silhouette`, `op_limb_profile`, or `op_ffd` receives invalid arguments or empty selections. *>
excuse INVALID_SILHOUETTE_ARGS;

<* Maximum linear subdivision passes allowed before silhouette/FFD shaping. *>
const int MAX_SILHOUETTE_SUBDIVS = 3;

<* Maximum FFD lattice control points per axis (`[2, MAX_FFD_GRID]`). *>
const int MAX_FFD_GRID = 7;

const sz SILHOUETTE_SLICE_SAMPLES @local = 129;
const sz LIMB_SLICE_SAMPLES @local = 17;
const sz LIMB_SPAN_SAMPLES @local = 65;

<* Cross-section sizing interpretation for `op_silhouette` and `op_limb_profile`. *>
enum SilhouetteMode : char
{
	SCALE,  // dimensionless multipliers (`1.0` = unchanged) around local centerline/slice center
	TARGET, // target full cross-section spans/diameters in meters (`> 0`)
}

<* Control knot along a selected region's longitudinal axis for `op_silhouette`. *>
struct SilhouettePoint
{
	double t;       // normalized position `[0.0, 1.0]` along `axis` across selected region AABB
	double w1;      // scale or target full span along `perp1` (for `axis == Y`: `X` width)
	double w2;      // scale or target full span along `perp2` (for `axis == Y`: `Z` depth)
	double shift1;  // additive centerline offset in meters along `perp1`
	double shift2;  // additive centerline offset in meters along `perp2`
}

<* Proximal-to-distal cross-section control knot for `op_limb_profile`. *>
struct LimbProfilePoint
{
	double t;        // normalized proximal-to-distal position `[0.0, 1.0]` (`0` = root, `1` = tip)
	double r_up;     // thickness scale (`> 0.02`, `SCALE`) or target diameter in meters (`> 0.004`, `TARGET`) along `u_up`
	double r_fwd;    // thickness scale (`> 0.02`, `SCALE`) or target diameter in meters (`> 0.004`, `TARGET`) along `u_fwd`
	double bow_up;   // centerline curve offset in meters along limb `up`
	double bow_fwd;  // centerline curve offset in meters along limb `fwd`
}

<* Single control-lattice displacement entry for `op_ffd`. *>
struct FfdEdit
{
	int ix;      // lattice control index along X (`0 .. nx - 1`)
	int iy;      // lattice control index along Y (`0 .. ny - 1`)
	int iz;      // lattice control index along Z (`0 .. nz - 1`)
	Vec3d delta; // world-space control point offset in meters
}

struct MonotoneSpline @local
{
	double[] ts;
	double[] ys;
	double[] ms;
}

struct DistHeapNode @local
{
	double dist;
	uint vert;
}

struct LimbComponent @local
{
	Vec3d d_limb;
	Vec3d u_up;
	Vec3d u_fwd;
	double s_min;
	double span;
	Vec3d[LIMB_SLICE_SAMPLES] centers;
}

fn double sil_smoothstep(double edge0, double edge1, double x) @local @inline
{
	double denom = edge1 - edge0;
	if (math::abs(denom) < 1e-12) return x >= edge1 ? 1.0 : 0.0;
	double t = math::clamp((x - edge0) / denom, 0.0, 1.0);
	return t * t * (3.0 - 2.0 * t);
}

fn double sil_axis_get(Vec3d v, Axis axis) @local @inline
{
	switch (axis)
	{
		case X: return v.x;
		case Y: return v.y;
		case Z: return v.z;
	}
}

fn void sil_axis_set(Vec3d* v, Axis axis, double val) @local @inline
{
	switch (axis)
	{
		case X: v.x = val;
		case Y: v.y = val;
		case Z: v.z = val;
	}
}

// Natural character-shaping cross-section axes (`Y -> (X, Z)`, `X -> (Y, Z)`, `Z -> (X, Y)`).
fn void sil_perp_axes(Axis axis, Axis* perp1, Axis* perp2) @local @inline
{
	switch (axis)
	{
		case X:
			*perp1 = Y;
			*perp2 = Z;
		case Y:
			*perp1 = X;
			*perp2 = Z;
		case Z:
			*perp1 = X;
			*perp2 = Y;
	}
}

fn ulong sil_edge_key(uint a, uint b) @local @inline
{
	uint lo = a < b ? a : b;
	uint hi = a < b ? b : a;
	return ((ulong)lo << 32) | (ulong)hi;
}

fn int cmp_silhouette_pt(SilhouettePoint a, SilhouettePoint b) @local
{
	if (a.t < b.t) return -1;
	if (a.t > b.t) return 1;
	return 0;
}

fn int cmp_limb_pt(LimbProfilePoint a, LimbProfilePoint b) @local
{
	if (a.t < b.t) return -1;
	if (a.t > b.t) return 1;
	return 0;
}

// Build Fritsch-Carlson monotonic cubic Hermite tangents in `tmem` (`ts` must be strictly increasing).
fn MonotoneSpline build_monotone_spline(double[] ts, double[] ys) @local
{
	sz n = ts.len;
	double[] ms = alloc::new_array(tmem, double, n);
	double[] ds = alloc::new_array(tmem, double, n - 1);
	double[] hs = alloc::new_array(tmem, double, n - 1);

	for (sz k = 0; k + 1 < n; k++)
	{
		hs[k] = ts[k + 1] - ts[k];
		ds[k] = (ys[k + 1] - ys[k]) / hs[k];
	}

	ms[0] = ds[0];
	ms[n - 1] = ds[n - 2];

	for (sz k = 1; k + 1 < n; k++)
	{
		double d0 = ds[k - 1];
		double d1 = ds[k];
		if (d0 * d1 <= 0.0)
		{
			ms[k] = 0.0;
		}
		else
		{
			// Brodlie weighted harmonic mean preserves C^1 smoothness across uneven knot spacing.
			double w1 = 2.0 * hs[k] + hs[k - 1];
			double w2 = hs[k] + 2.0 * hs[k - 1];
			ms[k] = (w1 + w2) / (w1 / d0 + w2 / d1);
		}
	}

	// Fritsch-Carlson circle clamping (`alpha^2 + beta^2 <= 9`) eliminates overshoot on every segment.
	for (sz k = 0; k + 1 < n; k++)
	{
		double dk = ds[k];
		if (math::abs(dk) <= 1e-15)
		{
			ms[k] = 0.0;
			ms[k + 1] = 0.0;
			continue;
		}
		double alpha = math::max(ms[k] / dk, 0.0);
		double beta = math::max(ms[k + 1] / dk, 0.0);
		double r2 = alpha * alpha + beta * beta;
		if (r2 > 9.0)
		{
			double tau = 3.0 / math::sqrt(r2);
			ms[k] = tau * alpha * dk;
			ms[k + 1] = tau * beta * dk;
		}
	}

	return { .ts = ts, .ys = ys, .ms = ms };
}

fn double MonotoneSpline.eval(&self, double t)
{
	sz n = self.ts.len;
	if (t <= self.ts[0]) return self.ys[0];
	if (t >= self.ts[n - 1]) return self.ys[n - 1];

	sz lo = 0;
	sz hi = n - 2;
	while (lo < hi)
	{
		sz mid = lo + (hi - lo + 1) / 2;
		if (self.ts[mid] <= t)
		{
			lo = mid;
		}
		else
		{
			hi = mid - 1;
		}
	}

	double h = self.ts[lo + 1] - self.ts[lo];
	double u = (t - self.ts[lo]) / h;
	double u2 = u * u;
	double u3 = u2 * u;

	double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
	double h10 = u3 - 2.0 * u2 + u;
	double h01 = -2.0 * u3 + 3.0 * u2;
	double h11 = u3 - u2;

	return h00 * self.ys[lo] + h10 * h * self.ms[lo] + h01 * self.ys[lo + 1] + h11 * h * self.ms[lo + 1];
}

fn PolyMesh? sil_prepare_mesh(PolyMesh* src, int subdivs, Allocator allocator) @local
{
	if (subdivs < 0 || subdivs > MAX_SILHOUETTE_SUBDIVS) return INVALID_SILHOUETTE_ARGS~;
	if (src.verts.len() == 0 || src.faces.len() == 0) return INVALID_SILHOUETTE_ARGS~;

	PolyMesh out = op_subdivide_linear(src, subdivs, allocator) ?? INVALID_SILHOUETTE_ARGS~!;
	if (subdivs > 0)
	{
		out.collider = src.collider;
		out.extras.merge_from(&src.extras);
	}
	return out;
}

fn void heap_push_dist(List {DistHeapNode}* heap, DistHeapNode node) @local
{
	sz idx = heap.len();
	heap.push(node);
	while (idx > 0)
	{
		sz parent = (idx - 1) / 2;
		if ((*heap)[parent].dist <= (*heap)[idx].dist) break;
		DistHeapNode tmp = (*heap)[parent];
		(*heap)[parent] = (*heap)[idx];
		(*heap)[idx] = tmp;
		idx = parent;
	}
}

fn DistHeapNode heap_pop_dist(List {DistHeapNode}* heap) @local
{
	DistHeapNode top = (*heap)[0];
	sz last = heap.len() - 1;
	(*heap)[0] = (*heap)[last];
	(void)heap.pop();
	sz idx = 0;
	while (true)
	{
		sz left = idx * 2 + 1;
		sz right = left + 1;
		sz smallest = idx;
		if (left < last && (*heap)[left].dist < (*heap)[smallest].dist) smallest = left;
		if (right < last && (*heap)[right].dist < (*heap)[smallest].dist) smallest = right;
		if (smallest == idx) break;
		DistHeapNode tmp = (*heap)[idx];
		(*heap)[idx] = (*heap)[smallest];
		(*heap)[smallest] = tmp;
		idx = smallest;
	}
	return top;
}

// Compute per-vertex blend weights (`1.0` on selected faces, smooth edge-geodesic falloff over `feather`).
// When `vert_owner != null`, propagates the closest component ID into feathered neighbors.
fn void compute_feather_weights(
	PolyMesh* m,
	bool[] is_sel_vert,
	double feather,
	double[] out_weights,
	int[] vert_owner = {}) @local => @pool()
{
	sz nv = m.verts.len();
	bool any_unsel = false;
	for (sz vi = 0; vi < nv; vi++)
	{
		if (is_sel_vert[vi])
		{
			out_weights[vi] = 1.0;
		}
		else
		{
			out_weights[vi] = 0.0;
			any_unsel = true;
		}
	}

	if (!any_unsel || feather <= 1e-9) return;

	// Build deduplicated 1-ring edge CSR graph so Dijkstra walks only edges touching active regions.
	HashMap {ulong, bool} seen_edges;
	seen_edges.tinit(m.face_verts.len() + 16);
	List {uint[2]} edges;
	edges.tinit(m.face_verts.len() / 2 + 16);
	uint[] deg = alloc::new_array(tmem, uint, nv);

	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len < 2) continue;
		for (sz k = 0; k < loop.len; k++)
		{
			uint v0 = loop[k];
			uint v1 = loop[(k + 1) % loop.len];
			if (v0 == v1) continue;
			ulong key = sil_edge_key(v0, v1);
			if (seen_edges.has_key(key)) continue;
			seen_edges[key] = true;
			edges.push({ v0, v1 });
			deg[v0]++;
			deg[v1]++;
		}
	}

	sz[] adj_off = alloc::new_array(tmem, sz, nv + 1);
	sz[] adj_cur = alloc::new_array(tmem, sz, nv);
	for (sz vi = 0; vi < nv; vi++)
	{
		adj_off[vi + 1] = adj_off[vi] + (sz)deg[vi];
		adj_cur[vi] = adj_off[vi];
	}

	uint[] adj_to = alloc::new_array(tmem, uint, adj_off[nv]);
	double[] adj_len = alloc::new_array(tmem, double, adj_off[nv]);
	foreach (e : edges)
	{
		uint a = e[0];
		uint b = e[1];
		Vec3d diff = m.verts[b] - m.verts[a];
		double len = math::sqrt(diff.dot(diff));
		sz ia = adj_cur[a]++;
		sz ib = adj_cur[b]++;
		adj_to[ia] = b;
		adj_len[ia] = len;
		adj_to[ib] = a;
		adj_len[ib] = len;
	}

	double[] dist = alloc::new_array(tmem, double, nv);
	List {DistHeapNode} heap;
	heap.tinit(nv / 4 + 16);

	for (sz vi = 0; vi < nv; vi++)
	{
		if (is_sel_vert[vi])
		{
			dist[vi] = 0.0;
			// Only boundary vertices adjacent to an unselected vertex need to seed Dijkstra.
			bool touches_unsel = false;
			for (sz j = adj_off[vi]; j < adj_off[vi + 1]; j++)
			{
				if (!is_sel_vert[adj_to[j]])
				{
					touches_unsel = true;
					break;
				}
			}
			if (touches_unsel) heap_push_dist(&heap, { .dist = 0.0, .vert = (uint)vi });
		}
		else
		{
			dist[vi] = double::max;
		}
	}

	while (heap.len() > 0)
	{
		DistHeapNode cur = heap_pop_dist(&heap);
		if (cur.dist > dist[cur.vert]) continue;

		sz start = adj_off[cur.vert];
		sz end = adj_off[cur.vert + 1];
		for (sz j = start; j < end; j++)
		{
			uint nb = adj_to[j];
			if (is_sel_vert[nb]) continue;
			double nd = cur.dist + adj_len[j];
			if (nd < feather && nd < dist[nb])
			{
				dist[nb] = nd;
				if (vert_owner.len > 0) vert_owner[nb] = vert_owner[cur.vert];
				heap_push_dist(&heap, { .dist = nd, .vert = nb });
			}
		}
	}

	for (sz vi = 0; vi < nv; vi++)
	{
		if (!is_sel_vert[vi] && dist[vi] < feather)
		{
			out_weights[vi] = 1.0 - sil_smoothstep(0.0, feather, dist[vi]);
		}
	}
}

fn uint sil_uf_find(uint[] parent, uint x) @local
{
	uint root = x;
	while (parent[root] != root) root = parent[root];
	while (parent[x] != root)
	{
		uint next = parent[x];
		parent[x] = root;
		x = next;
	}
	return root;
}

// Compute principal eigenvector of a 3x3 symmetric covariance matrix via Jacobi rotations.
fn bool jacobi_principal_axis(double[3][3] cov, Vec3d* out_axis) @local
{
	double[3][3] a = cov;
	double[3][3] v = {
		{ 1.0, 0.0, 0.0 },
		{ 0.0, 1.0, 0.0 },
		{ 0.0, 0.0, 1.0 },
	};

	const int[3] PAIR_P = { 0, 0, 1 };
	const int[3] PAIR_Q = { 1, 2, 2 };

	for (int sweep = 0; sweep < 20; sweep++)
	{
		for (int pair = 0; pair < 3; pair++)
		{
			int p = PAIR_P[pair];
			int q = PAIR_Q[pair];
			double g = a[p][q];
			if (math::abs(g) <= 1e-24) continue;

			double tau = (a[q][q] - a[p][p]) / (2.0 * g);
			double t = tau >= 0.0
				? 1.0 / (tau + math::sqrt(1.0 + tau * tau))
				: -1.0 / (-tau + math::sqrt(1.0 + tau * tau));
			double c = 1.0 / math::sqrt(1.0 + t * t);
			double s = t * c;

			a[p][p] -= t * g;
			a[q][q] += t * g;
			a[p][q] = 0.0;
			a[q][p] = 0.0;

			for (int r = 0; r < 3; r++)
			{
				if (r == p || r == q) continue;
				double arp = a[r][p];
				double arq = a[r][q];
				double np = c * arp - s * arq;
				double nq = s * arp + c * arq;
				a[r][p] = np;
				a[p][r] = np;
				a[r][q] = nq;
				a[q][r] = nq;
			}

			for (int r = 0; r < 3; r++)
			{
				double vrp = v[r][p];
				double vrq = v[r][q];
				v[r][p] = c * vrp - s * vrq;
				v[r][q] = s * vrp + c * vrq;
			}
		}
	}

	int best = 0;
	if (a[1][1] > a[best][best]) best = 1;
	if (a[2][2] > a[best][best]) best = 2;
	if (a[best][best] <= 1e-18) return false;

	Vec3d axis = kmath::vec3d_safe_norm({ v[0][best], v[1][best], v[2][best] });
	if (axis.dot(axis) <= 0.5) return false;
	*out_axis = axis;
	return true;
}

// Evaluate degree-(n - 1) Bernstein basis polynomials B_{0..n-1}(t) at `t` clamped to [0, 1].
fn void eval_bernstein(int n, double t, double[] out_b) @local
{
	double u = math::clamp(t, 0.0, 1.0);
	double v = 1.0 - u;
	out_b[0] = 1.0;
	for (int k = 1; k < n; k++)
	{
		double prev = 0.0;
		for (int j = 0; j < k; j++)
		{
			double cur = out_b[j];
			out_b[j] = prev * u + cur * v;
			prev = cur;
		}
		out_b[k] = prev * u;
	}
}

<*
 Shape cross-sectional widths, depths, and centerline shifts along `axis` using an
 overshoot-free Fritsch-Carlson monotonic cubic Hermite spline.

 For `axis == Y`, `perp1` maps to `X` width and `perp2` maps to `Z` depth.
 In `SCALE` mode, `w1` and `w2` multiply cross-section radii around the slice center;
 in `TARGET` mode, `w1` and `w2` remap full cross-section spans to exact target meters.

 @param [&in] src : "Source mesh"
 @param [in] curve : "Cross-section control knots (`curve.len >= 2`, `t in [0, 1]`)"
 @param axis : "Longitudinal progression axis"
 @param mode : "`SCALE` multiplier or `TARGET` full span in meters"
 @param faces : "Face selector defining target region (`ALL` default; non-`ALL` feathers smoothly)"
 @param feather : "Boundary feather distance in meters (`[0.0, 0.5]`)"
 @param subdivs : "Linear subdivision passes applied before shaping (`0..3`)"
 @param [&inout] allocator : "Owner allocator for the returned mesh"

 @return "Owned shaped mesh preserving topology, materials, shading, UVs, metadata, and region tags"
 @return? INVALID_SILHOUETTE_ARGS
*>
fn PolyMesh? op_silhouette(
	PolyMesh* src,
	SilhouettePoint[] curve,
	Axis axis = Y,
	SilhouetteMode mode = SCALE,
	FaceSelector faces = { .kind = ALL },
	double feather = 0.04,
	int subdivs = 0,
	Allocator allocator = mem) => @pool()
{
	if (curve.len < 2 || !math::is_finite(feather) || feather < 0.0 || feather > 0.5)
	{
		return INVALID_SILHOUETTE_ARGS~;
	}

	bool all_shift1_zero = true;
	foreach (pt : curve)
	{
		if (!math::is_finite(pt.t)
			|| !math::is_finite(pt.w1)
			|| !math::is_finite(pt.w2)
			|| !math::is_finite(pt.shift1)
			|| !math::is_finite(pt.shift2)
			|| pt.t < 0.0
			|| pt.t > 1.0)
		{
			return INVALID_SILHOUETTE_ARGS~;
		}
		if (mode == SCALE)
		{
			if (pt.w1 <= 0.02 || pt.w2 <= 0.02) return INVALID_SILHOUETTE_ARGS~;
		}
		else
		{
			if (pt.w1 <= 1e-4 || pt.w2 <= 1e-4) return INVALID_SILHOUETTE_ARGS~;
		}
		if (pt.shift1 != 0.0) all_shift1_zero = false;
	}

	SilhouettePoint[] sorted = alloc::new_array(tmem, SilhouettePoint, curve.len);
	sorted[..] = curve[..];
	sort::quicksort(sorted, &cmp_silhouette_pt);
	for (sz i = 0; i + 1 < sorted.len; i++)
	{
		if (sorted[i + 1].t - sorted[i].t <= 1e-6) return INVALID_SILHOUETTE_ARGS~;
	}

	PolyMesh out = sil_prepare_mesh(src, subdivs, allocator)!;
	defer catch out.free();

	List {sz} sel_faces = select_faces(&out, faces, tmem);
	if (sel_faces.len() == 0) return INVALID_SILHOUETTE_ARGS~;

	Aabb3d reg_box;
	bool[] is_sel_vert = alloc::new_array(tmem, bool, out.verts.len());
	foreach (fi : sel_faces)
	{
		uint[] loop = out.face_indices(fi);
		foreach (vi : loop)
		{
			is_sel_vert[vi] = true;
			reg_box.expand(out.verts[vi]);
		}
	}
	if (!reg_box.valid) return INVALID_SILHOUETTE_ARGS~;

	double a_min = sil_axis_get(reg_box.min, axis);
	double a_max = sil_axis_get(reg_box.max, axis);
	double span_a = a_max - a_min;
	if (span_a <= 1e-6) return INVALID_SILHOUETTE_ARGS~;

	double[] ts = alloc::new_array(tmem, double, sorted.len);
	double[] w1s = alloc::new_array(tmem, double, sorted.len);
	double[] w2s = alloc::new_array(tmem, double, sorted.len);
	double[] s1s = alloc::new_array(tmem, double, sorted.len);
	double[] s2s = alloc::new_array(tmem, double, sorted.len);
	foreach (i, pt : sorted)
	{
		ts[i] = pt.t;
		w1s[i] = pt.w1;
		w2s[i] = pt.w2;
		s1s[i] = pt.shift1;
		s2s[i] = pt.shift2;
	}

	MonotoneSpline sp_w1 = build_monotone_spline(ts, w1s);
	MonotoneSpline sp_w2 = build_monotone_spline(ts, w2s);
	MonotoneSpline sp_s1 = build_monotone_spline(ts, s1s);
	MonotoneSpline sp_s2 = build_monotone_spline(ts, s2s);

	Axis perp1;
	Axis perp2;
	sil_perp_axes(axis, &perp1, &perp2);

	// Intersect selected face edges against evenly spaced slice planes to measure exact cross-sections.
	double[] min1 = alloc::new_array(tmem, double, SILHOUETTE_SLICE_SAMPLES);
	double[] max1 = alloc::new_array(tmem, double, SILHOUETTE_SLICE_SAMPLES);
	double[] min2 = alloc::new_array(tmem, double, SILHOUETTE_SLICE_SAMPLES);
	double[] max2 = alloc::new_array(tmem, double, SILHOUETTE_SLICE_SAMPLES);
	bool[] has_hit = alloc::new_array(tmem, bool, SILHOUETTE_SLICE_SAMPLES);
	int[] hit_cnt = alloc::new_array(tmem, int, SILHOUETTE_SLICE_SAMPLES);
	for (sz k = 0; k < SILHOUETTE_SLICE_SAMPLES; k++)
	{
		min1[k] = double::max;
		max1[k] = -double::max;
		min2[k] = double::max;
		max2[k] = -double::max;
	}

	double mean_x = 0.0;
	sz sel_vcount = 0;
	for (sz vi = 0; vi < out.verts.len(); vi++)
	{
		if (!is_sel_vert[vi]) continue;
		Vec3d v = out.verts[vi];
		mean_x += v.x;
		sel_vcount++;

		double tv = math::clamp((sil_axis_get(v, axis) - a_min) / span_a, 0.0, 1.0);
		double p1 = sil_axis_get(v, perp1);
		double p2 = sil_axis_get(v, perp2);
		sz k = (sz)math::round(tv * (double)(SILHOUETTE_SLICE_SAMPLES - 1));
		double sk = (double)k / (double)(SILHOUETTE_SLICE_SAMPLES - 1);
		if (math::abs(tv - sk) <= 1e-6)
		{
			has_hit[k] = true;
			hit_cnt[k]++;
			if (p1 < min1[k]) min1[k] = p1;
			if (p1 > max1[k]) max1[k] = p1;
			if (p2 < min2[k]) min2[k] = p2;
			if (p2 > max2[k]) max2[k] = p2;
		}
	}

	foreach (fi : sel_faces)
	{
		uint[] loop = out.face_indices(fi);
		if (loop.len < 2) continue;
		for (sz i = 0; i < loop.len; i++)
		{
			Vec3d va = out.verts[loop[i]];
			Vec3d vb = out.verts[loop[(i + 1) % loop.len]];
			double ta = (sil_axis_get(va, axis) - a_min) / span_a;
			double tb = (sil_axis_get(vb, axis) - a_min) / span_a;
			if (math::abs(tb - ta) <= 1e-9) continue;

			double t_lo = math::min(ta, tb);
			double t_hi = math::max(ta, tb);
			sz k0 = (sz)math::max((long)math::ceil((t_lo - 1e-9) * (double)(SILHOUETTE_SLICE_SAMPLES - 1)), (long)0);
			sz k1 = (sz)math::min((long)math::floor((t_hi + 1e-9) * (double)(SILHOUETTE_SLICE_SAMPLES - 1)), (long)(SILHOUETTE_SLICE_SAMPLES - 1));

			double p1a = sil_axis_get(va, perp1);
			double p1b = sil_axis_get(vb, perp1);
			double p2a = sil_axis_get(va, perp2);
			double p2b = sil_axis_get(vb, perp2);

			for (sz k = k0; k <= k1; k++)
			{
				double sk = (double)k / (double)(SILHOUETTE_SLICE_SAMPLES - 1);
				double alpha = math::clamp((sk - ta) / (tb - ta), 0.0, 1.0);
				double p1 = p1a + (p1b - p1a) * alpha;
				double p2 = p2a + (p2b - p2a) * alpha;
				has_hit[k] = true;
				hit_cnt[k]++;
				if (p1 < min1[k]) min1[k] = p1;
				if (p1 > max1[k]) max1[k] = p1;
				if (p2 < min2[k]) min2[k] = p2;
				if (p2 > max2[k]) max2[k] = p2;
			}
		}
	}

	double reg_span1 = sil_axis_get(reg_box.max, perp1) - sil_axis_get(reg_box.min, perp1);
	double reg_span2 = sil_axis_get(reg_box.max, perp2) - sil_axis_get(reg_box.min, perp2);
	double floor_s1 = math::max(reg_span1 * 0.08, 1e-4);
	double floor_s2 = math::max(reg_span2 * 0.08, 1e-4);

	double[] c1 = alloc::new_array(tmem, double, SILHOUETTE_SLICE_SAMPLES);
	double[] span1 = alloc::new_array(tmem, double, SILHOUETTE_SLICE_SAMPLES);
	double[] c2 = alloc::new_array(tmem, double, SILHOUETTE_SLICE_SAMPLES);
	double[] span2 = alloc::new_array(tmem, double, SILHOUETTE_SLICE_SAMPLES);

	bool[] valid_hit = alloc::new_array(tmem, bool, SILHOUETTE_SLICE_SAMPLES);
	sz valid_cnt = 0;
	for (sz k = 0; k < SILHOUETTE_SLICE_SAMPLES; k++)
	{
		if (has_hit[k])
		{
			double s1_k = max1[k] - min1[k];
			double s2_k = max2[k] - min2[k];
			c1[k] = 0.5 * (min1[k] + max1[k]);
			span1[k] = s1_k;
			c2[k] = 0.5 * (min2[k] + max2[k]);
			span2[k] = s2_k;
			// Reject degenerate 1-vertex tip/crotch/pole slivers so TARGET mode never explodes.
			if (hit_cnt[k] >= 4 && s1_k >= floor_s1 && s2_k >= floor_s2)
			{
				valid_hit[k] = true;
				valid_cnt++;
			}
		}
	}
	if (valid_cnt > 0)
	{
		if (mode == TARGET && faces.kind != ALL)
		{
			// On open sub-regions with limb sockets (e.g. pelvis crotch keel between thigh holes),
			// end slices can capture only a narrow bridge instead of the full cross-section ring.
			// Reject end-boundary slices (< 48% of interior median span) so feathered neighbors never spike.
			double sum_s1 = 0.0;
			double sum_s2 = 0.0;
			sz mid_n = 0;
			for (sz k = 16; k + 16 < SILHOUETTE_SLICE_SAMPLES; k++)
			{
				if (valid_hit[k])
				{
					sum_s1 += span1[k];
					sum_s2 += span2[k];
					mid_n++;
				}
			}
			if (mid_n > 0)
			{
				double ref_s1 = (sum_s1 / (double)mid_n) * 0.48;
				double ref_s2 = (sum_s2 / (double)mid_n) * 0.48;
				sz kept_n = 0;
				for (sz k = 0; k < SILHOUETTE_SLICE_SAMPLES; k++)
				{
					if (!valid_hit[k]) continue;
					bool near_end = (k < 18 || k + 18 >= SILHOUETTE_SLICE_SAMPLES);
					if (near_end && (span1[k] < ref_s1 || span2[k] < ref_s2))
					{
						valid_hit[k] = false;
					}
					else
					{
						kept_n++;
					}
				}
				if (kept_n == 0)
				{
					for (sz k = 0; k < SILHOUETTE_SLICE_SAMPLES; k++)
					{
						valid_hit[k] = has_hit[k] && hit_cnt[k] >= 4 && span1[k] >= floor_s1 && span2[k] >= floor_s2;
					}
				}
			}
		}
		has_hit[..] = valid_hit[..];
	}

	// Fill any missing slice stations from neighboring populated slices.
	for (sz k = 0; k < SILHOUETTE_SLICE_SAMPLES; k++)
	{
		if (has_hit[k]) continue;
		sz prev = k;
		while (prev > 0 && !has_hit[prev]) prev--;
		sz next = k;
		while (next + 1 < SILHOUETTE_SLICE_SAMPLES && !has_hit[next]) next++;
		if (has_hit[prev] && has_hit[next])
		{
			double u = next > prev ? (double)(k - prev) / (double)(next - prev) : 0.0;
			c1[k] = c1[prev] + (c1[next] - c1[prev]) * u;
			span1[k] = span1[prev] + (span1[next] - span1[prev]) * u;
			c2[k] = c2[prev] + (c2[next] - c2[prev]) * u;
			span2[k] = span2[prev] + (span2[next] - span2[prev]) * u;
		}
		else
		{
			sz src_k = has_hit[prev] ? prev : next;
			c1[k] = c1[src_k];
			span1[k] = span1[src_k];
			c2[k] = c2[src_k];
			span2[k] = span2[src_k];
		}
	}

	bool x_sym = false;
	if (perp1 == X && sel_vcount > 0)
	{
		mean_x /= (double)sel_vcount;
		if (math::abs(reg_box.min.x + reg_box.max.x) <= 1e-5 && math::abs(mean_x) <= 1e-5)
		{
			bool slices_sym = true;
			for (sz k = 0; k < SILHOUETTE_SLICE_SAMPLES; k++)
			{
				if (math::abs(c1[k]) > 1e-4)
				{
					slices_sym = false;
					break;
				}
			}
			if (slices_sym)
			{
				x_sym = true;
				foreach (&val : c1) *val = 0.0;
			}
		}
	}

	double[] weights = alloc::new_array(tmem, double, out.verts.len());
	if (faces.kind == ALL)
	{
		foreach (&w : weights) *w = 1.0;
	}
	else
	{
		compute_feather_weights(&out, is_sel_vert, feather, weights);
	}

	for (sz vi = 0; vi < out.verts.len(); vi++)
	{
		double w = weights[vi];
		if (w <= 0.0) continue;

		Vec3d orig = out.verts[vi];
		double tv = math::clamp((sil_axis_get(orig, axis) - a_min) / span_a, 0.0, 1.0);
		double fidx = tv * (double)(SILHOUETTE_SLICE_SAMPLES - 1);
		sz k0 = (sz)math::floor(fidx);
		if (k0 >= SILHOUETTE_SLICE_SAMPLES - 1) k0 = SILHOUETTE_SLICE_SAMPLES - 2;
		double alpha = fidx - (double)k0;

		double cur_c1 = c1[k0] + (c1[k0 + 1] - c1[k0]) * alpha;
		double cur_span1 = span1[k0] + (span1[k0 + 1] - span1[k0]) * alpha;
		double cur_c2 = c2[k0] + (c2[k0 + 1] - c2[k0]) * alpha;
		double cur_span2 = span2[k0] + (span2[k0 + 1] - span2[k0]) * alpha;

		double kw1 = sp_w1.eval(tv);
		double kw2 = sp_w2.eval(tv);
		double sh1 = sp_s1.eval(tv);
		double sh2 = sp_s2.eval(tv);

		double s1 = mode == SCALE ? kw1 : kw1 / math::max(cur_span1, floor_s1);
		double s2 = mode == SCALE ? kw2 : kw2 / math::max(cur_span2, floor_s2);

		double p1 = sil_axis_get(orig, perp1);
		double p2 = sil_axis_get(orig, perp2);
		Vec3d target = orig;
		sil_axis_set(&target, perp1, cur_c1 + (p1 - cur_c1) * s1 + sh1);
		sil_axis_set(&target, perp2, cur_c2 + (p2 - cur_c2) * s2 + sh2);

		out.verts[vi] = orig + (target - orig) * w;
		if (x_sym && all_shift1_zero && math::abs(orig.x) <= 1e-7) out.verts[vi].x = 0.0;
	}

	return out;
}

fn Vec3d limb_eval_center(LimbComponent* c, double tv) @local @inline
{
	double fidx = math::clamp(tv, 0.0, 1.0) * (double)(LIMB_SLICE_SAMPLES - 1);
	sz k0 = (sz)math::floor(fidx);
	if (k0 >= LIMB_SLICE_SAMPLES - 1) k0 = LIMB_SLICE_SAMPLES - 2;
	double alpha = fidx - (double)k0;
	return c.centers[k0] + (c.centers[k0 + 1] - c.centers[k0]) * alpha;
}

fn void measure_limb_target_spans(
	PolyMesh* m,
	List {sz} sel_faces,
	int[] vert_comp,
	LimbComponent[] comps,
	double[] out_span_up,
	double[] out_span_fwd,
	double[] out_floor_up,
	double[] out_floor_fwd) @local => @pool()
{
	sz n_total = (sz)comps.len * LIMB_SPAN_SAMPLES;
	double[] min_up = alloc::new_array(tmem, double, n_total);
	double[] max_up = alloc::new_array(tmem, double, n_total);
	double[] min_fwd = alloc::new_array(tmem, double, n_total);
	double[] max_fwd = alloc::new_array(tmem, double, n_total);
	int[] hit_cnt = alloc::new_array(tmem, int, n_total);
	bool[] has_hit = alloc::new_array(tmem, bool, n_total);

	for (sz i = 0; i < n_total; i++)
	{
		min_up[i] = double::max;
		max_up[i] = -double::max;
		min_fwd[i] = double::max;
		max_fwd[i] = -double::max;
	}

	// Capture flat end caps and rings coinciding directly with slice planes.
	for (sz vi = 0; vi < m.verts.len(); vi++)
	{
		int cid = vert_comp[vi];
		if (cid < 0) continue;
		LimbComponent* c = &comps[cid];
		Vec3d v = m.verts[vi];
		double tv = math::clamp((v.dot(c.d_limb) - c.s_min) / c.span, 0.0, 1.0);
		sz k = (sz)math::round(tv * (double)(LIMB_SPAN_SAMPLES - 1));
		double sk = (double)k / (double)(LIMB_SPAN_SAMPLES - 1);
		if (math::abs(tv - sk) <= 1e-5)
		{
			Vec3d rel = v - limb_eval_center(c, sk);
			double pu = rel.dot(c.u_up);
			double pf = rel.dot(c.u_fwd);
			sz idx = (sz)cid * LIMB_SPAN_SAMPLES + k;
			hit_cnt[idx]++;
			if (pu < min_up[idx]) min_up[idx] = pu;
			if (pu > max_up[idx]) max_up[idx] = pu;
			if (pf < min_fwd[idx]) min_fwd[idx] = pf;
			if (pf > max_fwd[idx]) max_fwd[idx] = pf;
		}
	}

	// Intersect selected face edges against cross-section slice planes along each limb axis.
	foreach (fi : sel_faces)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len < 2) continue;
		int cid = vert_comp[loop[0]];
		if (cid < 0) continue;
		LimbComponent* c = &comps[cid];

		for (sz i = 0; i < loop.len; i++)
		{
			Vec3d va = m.verts[loop[i]];
			Vec3d vb = m.verts[loop[(i + 1) % loop.len]];
			double ta = (va.dot(c.d_limb) - c.s_min) / c.span;
			double tb = (vb.dot(c.d_limb) - c.s_min) / c.span;
			if (math::abs(tb - ta) <= 1e-9) continue;

			double t_lo = math::min(ta, tb);
			double t_hi = math::max(ta, tb);
			sz k0 = (sz)math::max((long)math::ceil((t_lo - 1e-9) * (double)(LIMB_SPAN_SAMPLES - 1)), (long)0);
			sz k1 = (sz)math::min((long)math::floor((t_hi + 1e-9) * (double)(LIMB_SPAN_SAMPLES - 1)), (long)(LIMB_SPAN_SAMPLES - 1));

			for (sz k = k0; k <= k1; k++)
			{
				double sk = (double)k / (double)(LIMB_SPAN_SAMPLES - 1);
				double alpha = math::clamp((sk - ta) / (tb - ta), 0.0, 1.0);
				Vec3d v_hit = va + (vb - va) * alpha;
				Vec3d rel = v_hit - limb_eval_center(c, sk);
				double pu = rel.dot(c.u_up);
				double pf = rel.dot(c.u_fwd);
				sz idx = (sz)cid * LIMB_SPAN_SAMPLES + k;
				hit_cnt[idx]++;
				if (pu < min_up[idx]) min_up[idx] = pu;
				if (pu > max_up[idx]) max_up[idx] = pu;
				if (pf < min_fwd[idx]) min_fwd[idx] = pf;
				if (pf > max_fwd[idx]) max_fwd[idx] = pf;
			}
		}
	}

	for (int cid = 0; cid < comps.len; cid++)
	{
		sz base = (sz)cid * LIMB_SPAN_SAMPLES;
		double sum_up = 0.0;
		double sum_fwd = 0.0;
		sz valid_n = 0;

		for (sz k = 0; k < LIMB_SPAN_SAMPLES; k++)
		{
			sz idx = base + k;
			if (hit_cnt[idx] >= 4)
			{
				double su = max_up[idx] - min_up[idx];
				double sf = max_fwd[idx] - min_fwd[idx];
				if (su > 1e-4 && sf > 1e-4)
				{
					out_span_up[idx] = su;
					out_span_fwd[idx] = sf;
					has_hit[idx] = true;
					if (k >= 3 && k + 3 < LIMB_SPAN_SAMPLES)
					{
						sum_up += su;
						sum_fwd += sf;
						valid_n++;
					}
				}
			}
		}

		if (valid_n == 0)
		{
			for (sz k = 0; k < LIMB_SPAN_SAMPLES; k++)
			{
				sz idx = base + k;
				if (hit_cnt[idx] >= 2 && max_up[idx] - min_up[idx] > 1e-4 && max_fwd[idx] - min_fwd[idx] > 1e-4)
				{
					out_span_up[idx] = max_up[idx] - min_up[idx];
					out_span_fwd[idx] = max_fwd[idx] - min_fwd[idx];
					has_hit[idx] = true;
					sum_up += out_span_up[idx];
					sum_fwd += out_span_fwd[idx];
					valid_n++;
				}
			}
		}

		if (valid_n == 0)
		{
			// Fallback to full-component bounds along u_up/u_fwd if no slice captured a ring.
			double fmin_u = double::max;
			double fmax_u = -double::max;
			double fmin_f = double::max;
			double fmax_f = -double::max;
			LimbComponent* c = &comps[cid];
			for (sz vi = 0; vi < m.verts.len(); vi++)
			{
				if (vert_comp[vi] != cid) continue;
				Vec3d v = m.verts[vi];
				double tv = math::clamp((v.dot(c.d_limb) - c.s_min) / c.span, 0.0, 1.0);
				Vec3d rel = v - limb_eval_center(c, tv);
				double pu = rel.dot(c.u_up);
				double pf = rel.dot(c.u_fwd);
				if (pu < fmin_u) fmin_u = pu;
				if (pu > fmax_u) fmax_u = pu;
				if (pf < fmin_f) fmin_f = pf;
				if (pf > fmax_f) fmax_f = pf;
			}
			double fb_up = math::max(fmax_u - fmin_u, 0.004);
			double fb_fwd = math::max(fmax_f - fmin_f, 0.004);
			out_floor_up[cid] = math::max(fb_up * 0.08, 0.004);
			out_floor_fwd[cid] = math::max(fb_fwd * 0.08, 0.004);
			for (sz k = 0; k < LIMB_SPAN_SAMPLES; k++)
			{
				out_span_up[base + k] = fb_up;
				out_span_fwd[base + k] = fb_fwd;
			}
			continue;
		}

		double ref_up = sum_up / (double)valid_n;
		double ref_fwd = sum_fwd / (double)valid_n;
		out_floor_up[cid] = math::max(ref_up * 0.08, 0.004);
		out_floor_fwd[cid] = math::max(ref_fwd * 0.08, 0.004);

		// Reject domed-tip or diagonal-socket slivers so boundary slices extrapolate smoothly from full rings.
		for (sz k = 0; k < LIMB_SPAN_SAMPLES; k++)
		{
			sz idx = base + k;
			if (has_hit[idx] && (out_span_up[idx] < ref_up * 0.16 || out_span_fwd[idx] < ref_fwd * 0.16))
			{
				has_hit[idx] = false;
			}
		}

		for (sz k = 0; k < LIMB_SPAN_SAMPLES; k++)
		{
			if (has_hit[base + k]) continue;
			sz prev = k;
			while (prev > 0 && !has_hit[base + prev]) prev--;
			sz next = k;
			while (next + 1 < LIMB_SPAN_SAMPLES && !has_hit[base + next]) next++;
			if (has_hit[base + prev] && has_hit[base + next])
			{
				double u = next > prev ? (double)(k - prev) / (double)(next - prev) : 0.0;
				out_span_up[base + k] = out_span_up[base + prev] + (out_span_up[base + next] - out_span_up[base + prev]) * u;
				out_span_fwd[base + k] = out_span_fwd[base + prev] + (out_span_fwd[base + next] - out_span_fwd[base + prev]) * u;
			}
			else
			{
				sz src_k = has_hit[base + prev] ? prev : next;
				out_span_up[base + k] = has_hit[base + src_k] ? out_span_up[base + src_k] : ref_up;
				out_span_fwd[base + k] = has_hit[base + src_k] ? out_span_fwd[base + src_k] : ref_fwd;
			}
		}
	}
}

<*
 Shape anatomical limbs in any pose (T-pose, A-pose, Relaxed, or bent) around their local
 medial centerlines without flattening bends or tearing shoulder/wrist/ankle seams.

 Connected components of `faces` are oriented automatically from proximal root (`t = 0`) to
 distal tip (`t = 1`), given X-mirror-symmetric local `(u_up, u_fwd)` cross-section frames
 when `mirror_x` is true, and smoothly feathered across unselected boundaries.

 @param [&in] src : "Source mesh"
 @param [in] curve : "Proximal-to-distal limb profile knots (`curve.len >= 2`, `t in [0, 1]`)"
 @param faces : "Face selector targeting one or more limbs (e.g. `upper_arm|forearm`)"
 @param mirror_x : "Mirror local cross-section frames symmetrically across `X = 0`"
 @param feather : "Boundary feather distance in meters (`[0.0, 0.5]`)"
 @param subdivs : "Linear subdivision passes applied before shaping (`0..3`)"
 @param [&inout] allocator : "Owner allocator for the returned mesh"
 @param mode : "`SCALE` multiplier or `TARGET` full diameter in meters"

 @return "Owned limb-shaped mesh preserving topology, materials, shading, UVs, metadata, and region tags"
 @return? INVALID_SILHOUETTE_ARGS
*>
fn PolyMesh? op_limb_profile(
	PolyMesh* src,
	LimbProfilePoint[] curve,
	FaceSelector faces,
	bool mirror_x = true,
	double feather = 0.04,
	int subdivs = 0,
	Allocator allocator = mem,
	SilhouetteMode mode = SCALE) => @pool()
{
	if (curve.len < 2 || !math::is_finite(feather) || feather < 0.0 || feather > 0.5)
	{
		return INVALID_SILHOUETTE_ARGS~;
	}

	foreach (pt : curve)
	{
		if (!math::is_finite(pt.t)
			|| !math::is_finite(pt.r_up)
			|| !math::is_finite(pt.r_fwd)
			|| !math::is_finite(pt.bow_up)
			|| !math::is_finite(pt.bow_fwd)
			|| pt.t < 0.0
			|| pt.t > 1.0)
		{
			return INVALID_SILHOUETTE_ARGS~;
		}
		if (mode == SCALE)
		{
			if (pt.r_up <= 0.02 || pt.r_fwd <= 0.02) return INVALID_SILHOUETTE_ARGS~;
		}
		else
		{
			if (pt.r_up <= 0.004 || pt.r_fwd <= 0.004) return INVALID_SILHOUETTE_ARGS~;
		}
	}

	LimbProfilePoint[] sorted = alloc::new_array(tmem, LimbProfilePoint, curve.len);
	sorted[..] = curve[..];
	sort::quicksort(sorted, &cmp_limb_pt);
	for (sz i = 0; i + 1 < sorted.len; i++)
	{
		if (sorted[i + 1].t - sorted[i].t <= 1e-6) return INVALID_SILHOUETTE_ARGS~;
	}

	PolyMesh out = sil_prepare_mesh(src, subdivs, allocator)!;
	defer catch out.free();

	List {sz} sel_faces = select_faces(&out, faces, tmem);
	if (sel_faces.len() == 0) return INVALID_SILHOUETTE_ARGS~;

	sz nv = out.verts.len();
	bool[] is_sel_vert = alloc::new_array(tmem, bool, nv);
	uint[] uf_parent = alloc::new_array(tmem, uint, nv);
	for (sz vi = 0; vi < nv; vi++) uf_parent[vi] = (uint)vi;

	foreach (fi : sel_faces)
	{
		uint[] loop = out.face_indices(fi);
		if (loop.len == 0) continue;
		uint r0 = sil_uf_find(uf_parent, loop[0]);
		is_sel_vert[loop[0]] = true;
		for (sz k = 1; k < loop.len; k++)
		{
			is_sel_vert[loop[k]] = true;
			uint rk = sil_uf_find(uf_parent, loop[k]);
			if (rk != r0) uf_parent[rk] = r0;
		}
	}

	int[] vert_comp = alloc::new_array(tmem, int, nv);
	foreach (&vc : vert_comp) *vc = -1;
	HashMap {uint, int} root_to_comp;
	root_to_comp.tinit(16);
	int comp_count = 0;

	for (sz vi = 0; vi < nv; vi++)
	{
		if (!is_sel_vert[vi]) continue;
		uint root = sil_uf_find(uf_parent, (uint)vi);
		if (try cid = root_to_comp[root])
		{
			vert_comp[vi] = cid;
		}
		else
		{
			int cid = comp_count++;
			root_to_comp[root] = cid;
			vert_comp[vi] = cid;
		}
	}
	if (comp_count == 0) return INVALID_SILHOUETTE_ARGS~;

	LimbComponent[] comps = alloc::new_array(tmem, LimbComponent, comp_count);
	Vec3d[] comp_means = alloc::new_array(tmem, Vec3d, comp_count);
	sz[] comp_vcounts = alloc::new_array(tmem, sz, comp_count);

	for (sz vi = 0; vi < nv; vi++)
	{
		int cid = vert_comp[vi];
		if (cid < 0) continue;
		comp_means[cid] += out.verts[vi];
		comp_vcounts[cid]++;
	}
	for (int cid = 0; cid < comp_count; cid++)
	{
		if (comp_vcounts[cid] == 0) return INVALID_SILHOUETTE_ARGS~;
		comp_means[cid] /= (double)comp_vcounts[cid];
	}

	double[3][3][] comp_covs = alloc::new_array(tmem, double[3][3], comp_count);
	for (sz vi = 0; vi < nv; vi++)
	{
		int cid = vert_comp[vi];
		if (cid < 0) continue;
		Vec3d d = out.verts[vi] - comp_means[cid];
		comp_covs[cid][0][0] += d.x * d.x;
		comp_covs[cid][0][1] += d.x * d.y;
		comp_covs[cid][0][2] += d.x * d.z;
		comp_covs[cid][1][1] += d.y * d.y;
		comp_covs[cid][1][2] += d.y * d.z;
		comp_covs[cid][2][2] += d.z * d.z;
	}

	for (int cid = 0; cid < comp_count; cid++)
	{
		comp_covs[cid][1][0] = comp_covs[cid][0][1];
		comp_covs[cid][2][0] = comp_covs[cid][0][2];
		comp_covs[cid][2][1] = comp_covs[cid][1][2];

		Vec3d d_limb;
		if (!jacobi_principal_axis(comp_covs[cid], &d_limb)) return INVALID_SILHOUETTE_ARGS~;

		Vec3d mu = comp_means[cid];
		bool is_arm = math::abs(d_limb.x) > 0.45;
		if (is_arm)
		{
			if (mu.x >= 0.0 ? (d_limb.x < 0.0) : (d_limb.x > 0.0)) d_limb = -d_limb;
		}
		else if (d_limb.y > 0.0)
		{
			d_limb = -d_limb;
		}

		Vec3d u_fwd;
		Vec3d u_up;
		if (math::abs(d_limb.z) < 0.9)
		{
			u_fwd = kmath::vec3d_safe_norm((Vec3d){ 0.0, 0.0, 1.0 } - d_limb * d_limb.z);
			u_up = kmath::vec3d_safe_norm(u_fwd.cross(d_limb));
			if (is_arm)
			{
				if (u_up.y < 0.0) u_up = -u_up;
			}
			else if (mirror_x)
			{
				if (mu.x >= 0.0 ? (u_up.x < 0.0) : (u_up.x > 0.0)) u_up = -u_up;
			}
			else if (u_up.x < 0.0)
			{
				u_up = -u_up;
			}
		}
		else
		{
			u_up = kmath::vec3d_safe_norm((Vec3d){ 0.0, 1.0, 0.0 } - d_limb * d_limb.y);
			u_fwd = kmath::vec3d_safe_norm(d_limb.cross(u_up));
		}

		comps[cid].d_limb = d_limb;
		comps[cid].u_up = u_up;
		comps[cid].u_fwd = u_fwd;
		comps[cid].s_min = double::max;
		comps[cid].span = -double::max;
	}

	for (sz vi = 0; vi < nv; vi++)
	{
		int cid = vert_comp[vi];
		if (cid < 0) continue;
		double s = out.verts[vi].dot(comps[cid].d_limb);
		if (s < comps[cid].s_min) comps[cid].s_min = s;
		if (s > comps[cid].span) comps[cid].span = s;
	}

	for (int cid = 0; cid < comp_count; cid++)
	{
		double span = comps[cid].span - comps[cid].s_min;
		if (span <= 1e-6) return INVALID_SILHOUETTE_ARGS~;
		comps[cid].span = span;
	}

	// Build 17 Gaussian-weighted medial centerlines so bent elbows/knees deform around local joints.
	double[] slice_wsum = alloc::new_array(tmem, double, (sz)comp_count * LIMB_SLICE_SAMPLES);
	Vec3d[] slice_psum = alloc::new_array(tmem, Vec3d, (sz)comp_count * LIMB_SLICE_SAMPLES);
	const double INV_2SIG2 = 1.0 / (2.0 * 0.075 * 0.075);

	for (sz vi = 0; vi < nv; vi++)
	{
		int cid = vert_comp[vi];
		if (cid < 0) continue;
		Vec3d v = out.verts[vi];
		double tv = (v.dot(comps[cid].d_limb) - comps[cid].s_min) / comps[cid].span;
		sz base = (sz)cid * LIMB_SLICE_SAMPLES;
		for (sz k = 0; k < LIMB_SLICE_SAMPLES; k++)
		{
			double dt = tv - (double)k / (double)(LIMB_SLICE_SAMPLES - 1);
			double w = math::exp(-(dt * dt) * INV_2SIG2);
			slice_wsum[base + k] += w;
			slice_psum[base + k] += v * w;
		}
	}

	for (int cid = 0; cid < comp_count; cid++)
	{
		sz base = (sz)cid * LIMB_SLICE_SAMPLES;
		for (sz k = 0; k < LIMB_SLICE_SAMPLES; k++)
		{
			double ws = slice_wsum[base + k];
			comps[cid].centers[k] = ws > 1e-30 ? slice_psum[base + k] / ws : comp_means[cid];
		}
	}

	double[] ts = alloc::new_array(tmem, double, sorted.len);
	double[] rup_s = alloc::new_array(tmem, double, sorted.len);
	double[] rfwd_s = alloc::new_array(tmem, double, sorted.len);
	double[] bup_s = alloc::new_array(tmem, double, sorted.len);
	double[] bfwd_s = alloc::new_array(tmem, double, sorted.len);
	foreach (i, pt : sorted)
	{
		ts[i] = pt.t;
		rup_s[i] = pt.r_up;
		rfwd_s[i] = pt.r_fwd;
		bup_s[i] = pt.bow_up;
		bfwd_s[i] = pt.bow_fwd;
	}

	MonotoneSpline sp_rup = build_monotone_spline(ts, rup_s);
	MonotoneSpline sp_rfwd = build_monotone_spline(ts, rfwd_s);
	MonotoneSpline sp_bup = build_monotone_spline(ts, bup_s);
	MonotoneSpline sp_bfwd = build_monotone_spline(ts, bfwd_s);

	double[] span_up;
	double[] span_fwd;
	double[] floor_up;
	double[] floor_fwd;
	if (mode == TARGET)
	{
		span_up = alloc::new_array(tmem, double, (sz)comp_count * LIMB_SPAN_SAMPLES);
		span_fwd = alloc::new_array(tmem, double, (sz)comp_count * LIMB_SPAN_SAMPLES);
		floor_up = alloc::new_array(tmem, double, comp_count);
		floor_fwd = alloc::new_array(tmem, double, comp_count);
		measure_limb_target_spans(&out, sel_faces, vert_comp, comps, span_up, span_fwd, floor_up, floor_fwd);
	}

	double[] weights = alloc::new_array(tmem, double, nv);
	compute_feather_weights(&out, is_sel_vert, feather, weights, vert_comp);

	for (sz vi = 0; vi < nv; vi++)
	{
		double w = weights[vi];
		int cid = vert_comp[vi];
		if (w <= 0.0 || cid < 0) continue;

		LimbComponent* c = &comps[cid];
		Vec3d orig = out.verts[vi];
		double tv = math::clamp((orig.dot(c.d_limb) - c.s_min) / c.span, 0.0, 1.0);

		Vec3d center = limb_eval_center(c, tv);

		double kw_up = sp_rup.eval(tv);
		double kw_fwd = sp_rfwd.eval(tv);
		double r_up = kw_up;
		double r_fwd = kw_fwd;
		if (mode == TARGET)
		{
			double fidx = tv * (double)(LIMB_SPAN_SAMPLES - 1);
			sz k0 = (sz)math::floor(fidx);
			if (k0 >= LIMB_SPAN_SAMPLES - 1) k0 = LIMB_SPAN_SAMPLES - 2;
			double alpha = fidx - (double)k0;
			sz base = (sz)cid * LIMB_SPAN_SAMPLES;
			double cur_up = span_up[base + k0] + (span_up[base + k0 + 1] - span_up[base + k0]) * alpha;
			double cur_fwd = span_fwd[base + k0] + (span_fwd[base + k0 + 1] - span_fwd[base + k0]) * alpha;
			r_up = kw_up / math::max(cur_up, floor_up[cid]);
			r_fwd = kw_fwd / math::max(cur_fwd, floor_fwd[cid]);
		}
		double bow_up = sp_bup.eval(tv);
		double bow_fwd = sp_bfwd.eval(tv);

		Vec3d rel = orig - center;
		double ax = rel.dot(c.d_limb);
		double pu = rel.dot(c.u_up);
		double pf = rel.dot(c.u_fwd);

		Vec3d target = center + c.d_limb * ax + c.u_up * (pu * r_up + bow_up) + c.u_fwd * (pf * r_fwd + bow_fwd);
		out.verts[vi] = orig + (target - orig) * w;
		if (mirror_x && math::abs(orig.x) <= 1e-7) out.verts[vi].x = 0.0;
	}

	return out;
}

<*
 Apply an `nx * ny * nz` tensor-product Bernstein Bezier free-form deformation (FFD) cage
 over the bounding box of `faces`, smoothly feathered into adjacent unselected faces.

 When `mirror_x` is true, off-center edits automatically apply `(-delta.x, delta.y, delta.z)`
 to `(nx - 1 - ix, iy, iz)` and center-plane edits zero `delta.x` to preserve exact symmetry.

 @param [&in] src : "Source mesh"
 @param nx : "Control points along X (`2..7`)"
 @param ny : "Control points along Y (`2..7`)"
 @param nz : "Control points along Z (`2..7`)"
 @param [in] edits : "Control-lattice vertex displacements"
 @param faces : "Face selector defining FFD domain (`ALL` default; non-`ALL` feathers smoothly)"
 @param mirror_x : "Mirror control edits symmetrically across `X = 0`"
 @param feather : "Boundary feather distance in meters (`[0.0, 0.5]`)"
 @param subdivs : "Linear subdivision passes applied before deformation (`0..3`)"
 @param [&inout] allocator : "Owner allocator for the returned mesh"

 @return "Owned FFD-deformed mesh preserving topology, materials, shading, UVs, metadata, and region tags"
 @return? INVALID_SILHOUETTE_ARGS
*>
fn PolyMesh? op_ffd(
	PolyMesh* src,
	int nx,
	int ny,
	int nz,
	FfdEdit[] edits,
	FaceSelector faces = { .kind = ALL },
	bool mirror_x = false,
	double feather = 0.05,
	int subdivs = 0,
	Allocator allocator = mem) => @pool()
{
	if (nx < 2 || nx > MAX_FFD_GRID
		|| ny < 2 || ny > MAX_FFD_GRID
		|| nz < 2 || nz > MAX_FFD_GRID
		|| !math::is_finite(feather)
		|| feather < 0.0
		|| feather > 0.5)
	{
		return INVALID_SILHOUETTE_ARGS~;
	}

	foreach (e : edits)
	{
		if (e.ix < 0 || e.ix >= nx
			|| e.iy < 0 || e.iy >= ny
			|| e.iz < 0 || e.iz >= nz
			|| !kmath::is_finite_vec3d(e.delta))
		{
			return INVALID_SILHOUETTE_ARGS~;
		}
	}

	PolyMesh out = sil_prepare_mesh(src, subdivs, allocator)!;
	defer catch out.free();

	List {sz} sel_faces = select_faces(&out, faces, tmem);
	if (sel_faces.len() == 0) return INVALID_SILHOUETTE_ARGS~;

	sz nv = out.verts.len();
	bool[] is_sel_vert = alloc::new_array(tmem, bool, nv);
	Aabb3d box;
	foreach (fi : sel_faces)
	{
		uint[] loop = out.face_indices(fi);
		foreach (vi : loop)
		{
			is_sel_vert[vi] = true;
			box.expand(out.verts[vi]);
		}
	}
	if (!box.valid) return INVALID_SILHOUETTE_ARGS~;
	if (edits.len == 0) return out;

	if (mirror_x && math::abs(box.min.x + box.max.x) <= 1e-5)
	{
		double hx = math::max(math::abs(box.min.x), math::abs(box.max.x));
		box.min.x = -hx;
		box.max.x = hx;
	}

	Vec3d pad = { 1e-4, 1e-4, 1e-4 };
	box.min -= pad;
	box.max += pad;
	Vec3d size = box.max - box.min;

	Vec3d[MAX_FFD_GRID][MAX_FFD_GRID][MAX_FFD_GRID] delta_grid;
	foreach (e : edits)
	{
		Vec3d d = e.delta;
		if (mirror_x && 2 * e.ix == nx - 1) d.x = 0.0;
		delta_grid[e.ix][e.iy][e.iz] += d;
		if (mirror_x && e.ix != nx - 1 - e.ix)
		{
			int mx = nx - 1 - e.ix;
			delta_grid[mx][e.iy][e.iz] += (Vec3d){ -d.x, d.y, d.z };
		}
	}

	double[] weights = alloc::new_array(tmem, double, nv);
	if (faces.kind == ALL)
	{
		foreach (&w : weights) *w = 1.0;
	}
	else
	{
		compute_feather_weights(&out, is_sel_vert, feather, weights);
	}

	double[MAX_FFD_GRID] bx;
	double[MAX_FFD_GRID] by;
	double[MAX_FFD_GRID] bz;

	for (sz vi = 0; vi < nv; vi++)
	{
		double w_blend = weights[vi];
		if (w_blend <= 0.0) continue;

		Vec3d orig = out.verts[vi];
		double u = (orig.x - box.min.x) / size.x;
		double v = (orig.y - box.min.y) / size.y;
		double w = (orig.z - box.min.z) / size.z;

		eval_bernstein(nx, u, bx[..]);
		eval_bernstein(ny, v, by[..]);
		eval_bernstein(nz, w, bz[..]);

		Vec3d disp = { 0.0, 0.0, 0.0 };
		for (int ix = 0; ix < nx; ix++)
		{
			double wx = bx[ix];
			for (int iy = 0; iy < ny; iy++)
			{
				double wxy = wx * by[iy];
				for (int iz = 0; iz < nz; iz++)
				{
					Vec3d cd = delta_grid[ix][iy][iz];
					if (cd == (Vec3d){ 0.0, 0.0, 0.0 }) continue;
					disp += cd * (wxy * bz[iz]);
				}
			}
		}

		out.verts[vi] = orig + disp * w_blend;
		if (mirror_x && math::abs(orig.x) <= 1e-7) out.verts[vi].x = 0.0;
	}

	return out;
}
