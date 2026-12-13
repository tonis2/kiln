<*
 Surface-conforming 3D curve projection (`project_curve`) and collision-aware anime hair
 blade generation (`build_hair_lock`) over a `PolyMesh` target surface.
*>
module kiln::mesh;

import std::collections::list;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when `project_curve` or `build_hair_lock` receives invalid or out-of-range arguments. *>
excuse INVALID_SURFACE_CURVE_ARGS;

const int SC_MAX_CURVE_SEGS @local = 512;
const int SC_MAX_SMOOTH_ITERS @local = 32;
const int SC_MIN_HAIR_SEGS @local = 3;
const int SC_MAX_HAIR_SEGS @local = 48;
const sz SC_BVH_LEAF_MAX @local = 4;
const sz SC_BVH_STACK_CAP @local = 256;
const double SC_DUP_DIST_SQ @local = 1e-24;
const double SC_CLEARANCE_EPS @local = 1e-7;

<* Parameters controlling collision-aware anime hair blade generation (`build_hair_lock`). *>
struct HairLockParams
{
	Vec3d root;         // desired root anchor near scalp in world Y-up meters
	Vec3d tip_dir;      // drape direction vector (default `{ 0.0, -1.0, 0.15 }`)
	double len;         // arc length in meters (`> 0.005`, default `0.22`)
	double width;       // max blade width in meters (`> 0.002`, default `0.045`)
	double thick;       // max blade thickness in meters (`> 0.001`, default `0.016`)
	double curl;        // tip curl bend (`-2.0 .. 2.0`, `> 0` curls inward, `< 0` flips outward; default `0.0`)
	double flare_out;   // initial outward arc along scalp normal in meters (`-0.1 .. 0.3`, default `0.020`)
	double taper;       // tip width/thickness taper (`0.0 .. 1.0`, `1.0` = sharp point; default `0.88`)
	double clearance;   // minimum gap outside `target` surface in meters (`>= 0.0`, default `0.004`)
	int segs;           // longitudinal quad segments (`3 .. 48`, default `10`)
	bool mirror_x;      // when true and `|root.x| > 1e-5`, emit symmetric `+X` and `-X` locks
}

<*
 Construct `HairLockParams` with standard anime hair-blade defaults.

 @return "Default `HairLockParams`"
*>
fn HairLockParams hair_lock_defaults()
{
	return {
		.root = { 0.0, 0.0, 0.0 },
		.tip_dir = { 0.0, -1.0, 0.15 },
		.len = 0.22,
		.width = 0.045,
		.thick = 0.016,
		.curl = 0.0,
		.flare_out = 0.020,
		.taper = 0.88,
		.clearance = 0.004,
		.segs = 10,
		.mirror_x = false,
	};
}

// --- Local BVH & Smooth Barycentric Normal Helpers ---

struct ScTri @local
{
	Vec3d p0;
	Vec3d p1;
	Vec3d p2;
	Vec3d n0;
	Vec3d n1;
	Vec3d n2;
	Vec3d face_n;
	Vec3d centroid;
	Aabb3d box;
}

struct ScBvhNode @local
{
	Aabb3d box;
	sz left;
	sz right;
	sz start;
	sz count;
}

struct ScSurfaceBvh @local
{
	ScTri[] tris;
	ScBvhNode[] nodes;
	sz[] order;
}

fn Vec3d[] sc_compute_vertex_normals(PolyMesh* m) @local
{
	sz nv = m.verts.len();
	sz nf = m.faces.len();
	Vec3d[] vnorms = alloc::new_array(tmem, Vec3d, nv);

	for (sz fi = 0; fi < nf; fi++)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len < 3) continue;

		Vec3d area_vec = { 0, 0, 0 };
		for (sz i = 0; i < loop.len; i++)
		{
			Vec3d a = m.verts[loop[i]];
			Vec3d b = m.verts[loop[(i + 1) % loop.len]];
			area_vec.x += (a.y - b.y) * (a.z + b.z);
			area_vec.y += (a.z - b.z) * (a.x + b.x);
			area_vec.z += (a.x - b.x) * (a.y + b.y);
		}
		if (area_vec.dot(area_vec) <= 1e-30) continue;
		foreach (vi : loop) vnorms[vi] += area_vec;
	}

	for (sz vi = 0; vi < nv; vi++)
	{
		Vec3d n = kmath::vec3d_safe_norm(vnorms[vi]);
		if (n.dot(n) <= 0.5)
		{
			n = { 0, 1, 0 };
		}
		else if (math::abs(m.verts[vi].x) < 1e-7 && math::abs(n.x) < 1e-12)
		{
			// Eliminate 1e-16 accumulation noise on true X=0 symmetry seams.
			n.x = 0.0;
			n = kmath::vec3d_safe_norm(n);
		}
		vnorms[vi] = n;
	}

	return vnorms;
}

fn double sc_point_aabb_dist_sq(Vec3d p, Aabb3d box) @local @inline
{
	double dx = p.x < box.min.x ? box.min.x - p.x : (p.x > box.max.x ? p.x - box.max.x : 0.0);
	double dy = p.y < box.min.y ? box.min.y - p.y : (p.y > box.max.y ? p.y - box.max.y : 0.0);
	double dz = p.z < box.min.z ? box.min.z - p.z : (p.z > box.max.z ? p.z - box.max.z : 0.0);
	return dx * dx + dy * dy + dz * dz;
}

fn sz sc_bvh_build_node(
	List {ScBvhNode}* nodes,
	ScTri[] tris,
	sz[] order,
	sz start,
	sz count,
	int depth) @local
{
	Aabb3d box;
	Aabb3d cbox;
	for (sz i = 0; i < count; i++)
	{
		ScTri* t = &tris[order[start + i]];
		box.merge(t.box);
		cbox.expand(t.centroid);
	}

	sz idx = nodes.len();
	nodes.push({
		.box = box,
		.left = -1,
		.right = -1,
		.start = start,
		.count = count,
	});
	if (count <= SC_BVH_LEAF_MAX || depth >= 60) return idx;

	Vec3d ext = cbox.size();
	int axis = 0;
	if (ext.y > ext.x && ext.y >= ext.z)
	{
		axis = 1;
	}
	else if (ext.z > ext.x && ext.z > ext.y)
	{
		axis = 2;
	}

	double split = 0.5 * (cbox.min[axis] + cbox.max[axis]);
	sz mid = start;
	sz end = start + count;
	for (sz i = start; i < end; i++)
	{
		if (tris[order[i]].centroid[axis] < split)
		{
			sz tmp = order[mid];
			order[mid] = order[i];
			order[i] = tmp;
			mid++;
		}
	}

	sz left_count = mid - start;
	if (left_count == 0 || left_count == count) left_count = count / 2;

	sz left = sc_bvh_build_node(nodes, tris, order, start, left_count, depth + 1);
	sz right = sc_bvh_build_node(nodes, tris, order, start + left_count, count - left_count, depth + 1);

	ScBvhNode* node = nodes.get_ref(idx);
	node.left = left;
	node.right = right;
	node.count = 0;
	return idx;
}

fn ScSurfaceBvh? sc_build_surface_bvh(PolyMesh* target) @local
{
	if (target.verts.len() == 0 || target.faces.len() == 0) return INVALID_SURFACE_CURVE_ARGS~;

	sz max_face_tris = 0;
	foreach (f : target.faces)
	{
		if (f.count >= 3 && f.count - 2 > max_face_tris) max_face_tris = f.count - 2;
	}
	if (max_face_tris == 0) return INVALID_SURFACE_CURVE_ARGS~;

	Vec3d[] vnorms = sc_compute_vertex_normals(target);
	sz[3][] face_tris = alloc::new_array(tmem, sz[3], max_face_tris);
	Vec3d[] verts = target.verts.array_view();

	List {ScTri} tris;
	tris.tinit(target.tri_count() + 8);

	for (sz fi = 0; fi < target.faces.len(); fi++)
	{
		uint[] loop = target.face_indices(fi);
		if (loop.len < 3) continue;
		sz n_tris = triangulate_face_corners(verts, loop, { 0, 0, 0 }, face_tris);
		for (sz ti = 0; ti < n_tris; ti++)
		{
			sz[3] idx = face_tris[ti];
			uint i0 = loop[idx[0]];
			uint i1 = loop[idx[1]];
			uint i2 = loop[idx[2]];
			if (i0 == i1 || i1 == i2 || i2 == i0) continue;

			Vec3d p0 = verts[i0];
			Vec3d p1 = verts[i1];
			Vec3d p2 = verts[i2];
			Vec3d face_n = kmath::vec3d_safe_norm((p1 - p0).cross(p2 - p0));
			if (face_n.dot(face_n) <= 0.5) continue;

			Aabb3d box;
			box.expand(p0);
			box.expand(p1);
			box.expand(p2);

			tris.push({
				.p0 = p0,
				.p1 = p1,
				.p2 = p2,
				.n0 = vnorms[i0],
				.n1 = vnorms[i1],
				.n2 = vnorms[i2],
				.face_n = face_n,
				.centroid = (p0 + p1 + p2) * (1.0 / 3.0),
				.box = box,
			});
		}
	}

	if (tris.len() == 0) return INVALID_SURFACE_CURVE_ARGS~;

	sz[] order = alloc::new_array(tmem, sz, tris.len());
	for (sz i = 0; i < tris.len(); i++) order[i] = i;

	List {ScBvhNode} nodes;
	nodes.tinit(tris.len() * 2 + 2);
	(void)sc_bvh_build_node(&nodes, tris.array_view(), order, 0, tris.len(), 0);

	return {
		.tris = tris.array_view(),
		.nodes = nodes.array_view(),
		.order = order,
	};
}

// Ericson closest point on triangle `(a, b, c)` returning exact barycentric weights `(u, v, w)`.
fn Vec3d sc_closest_point_tri(
	Vec3d p,
	Vec3d a,
	Vec3d b,
	Vec3d c,
	double* out_u,
	double* out_v,
	double* out_w) @local
{
	Vec3d ab = b - a;
	Vec3d ac = c - a;
	Vec3d ap = p - a;
	double d1 = ab.dot(ap);
	double d2 = ac.dot(ap);
	if (d1 <= 0.0 && d2 <= 0.0)
	{
		*out_u = 1.0;
		*out_v = 0.0;
		*out_w = 0.0;
		return a;
	}

	Vec3d bp = p - b;
	double d3 = ab.dot(bp);
	double d4 = ac.dot(bp);
	if (d3 >= 0.0 && d4 <= d3)
	{
		*out_u = 0.0;
		*out_v = 1.0;
		*out_w = 0.0;
		return b;
	}

	double vc = d1 * d4 - d3 * d2;
	if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0)
	{
		double v = d1 / (d1 - d3);
		*out_u = 1.0 - v;
		*out_v = v;
		*out_w = 0.0;
		return a + ab * v;
	}

	Vec3d cp = p - c;
	double d5 = ab.dot(cp);
	double d6 = ac.dot(cp);
	if (d6 >= 0.0 && d5 <= d6)
	{
		*out_u = 0.0;
		*out_v = 0.0;
		*out_w = 1.0;
		return c;
	}

	double vb = d5 * d2 - d1 * d6;
	if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0)
	{
		double w = d2 / (d2 - d6);
		*out_u = 1.0 - w;
		*out_v = 0.0;
		*out_w = w;
		return a + ac * w;
	}

	double va = d3 * d6 - d5 * d4;
	if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0)
	{
		double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
		*out_u = 0.0;
		*out_v = 1.0 - w;
		*out_w = w;
		return b + (c - b) * w;
	}

	double sum = va + vb + vc;
	if (sum <= 1e-30)
	{
		*out_u = 1.0 / 3.0;
		*out_v = 1.0 / 3.0;
		*out_w = 1.0 / 3.0;
		return (a + b + c) * (1.0 / 3.0);
	}

	double denom = 1.0 / sum;
	double v = vb * denom;
	double w = vc * denom;
	double u = 1.0 - v - w;
	*out_u = u;
	*out_v = v;
	*out_w = w;
	return a + ab * v + ac * w;
}

fn Vec3d sc_interp_normal(ScTri* tri, double u, double v, double w) @local @inline
{
	Vec3d sn = tri.n0 * u + tri.n1 * v + tri.n2 * w;
	Vec3d unit = kmath::vec3d_safe_norm(sn);
	return unit.dot(unit) > 0.5 ? unit : tri.face_n;
}

fn void sc_nearest_surface(
	ScSurfaceBvh* bvh,
	Vec3d p,
	Vec3d* out_pt,
	Vec3d* out_norm) @local
{
	double best_d2 = double::max;
	Vec3d best_pt = p;
	Vec3d best_norm = { 0, 1, 0 };

	sz[SC_BVH_STACK_CAP] stack;
	sz sp = 0;
	stack[sp++] = 0;

	while (sp > 0)
	{
		ScBvhNode node = bvh.nodes[stack[--sp]];
		if (sc_point_aabb_dist_sq(p, node.box) > best_d2) continue;

		if (node.count > 0)
		{
			for (sz i = 0; i < node.count; i++)
			{
				ScTri* tri = &bvh.tris[bvh.order[node.start + i]];
				if (sc_point_aabb_dist_sq(p, tri.box) > best_d2) continue;

				double u = 0.0;
				double v = 0.0;
				double w = 0.0;
				Vec3d q = sc_closest_point_tri(p, tri.p0, tri.p1, tri.p2, &u, &v, &w);
				double d2 = (p - q).dot(p - q);
				if (d2 < best_d2)
				{
					best_d2 = d2;
					best_pt = q;
					best_norm = sc_interp_normal(tri, u, v, w);
				}
			}
			continue;
		}

		double dl = sc_point_aabb_dist_sq(p, bvh.nodes[node.left].box);
		double dr = sc_point_aabb_dist_sq(p, bvh.nodes[node.right].box);
		// Push farther child first so the closer child pops first and tightens `best_d2`.
		if (sp + 2 <= SC_BVH_STACK_CAP)
		{
			if (dl < dr)
			{
				if (dr <= best_d2) stack[sp++] = node.right;
				if (dl <= best_d2) stack[sp++] = node.left;
			}
			else
			{
				if (dl <= best_d2) stack[sp++] = node.left;
				if (dr <= best_d2) stack[sp++] = node.right;
			}
		}
	}

	*out_pt = best_pt;
	*out_norm = best_norm;
}

// --- Surface-Conforming 3D Polyline Projection ---

fn Vec3d sc_eval_catmull_rom(Vec3d p0, Vec3d p1, Vec3d p2, Vec3d p3, double u) @local
{
	double dist12 = (p2 - p1).length();
	if (dist12 <= 1e-15) return p1;

	double d12 = math::sqrt(dist12);
	double dist01 = (p1 - p0).length();
	double dist23 = (p3 - p2).length();
	double d01 = dist01 > 1e-15 ? math::sqrt(dist01) : d12;
	double d23 = dist23 > 1e-15 ? math::sqrt(dist23) : d12;

	double t0 = 0.0;
	double t1 = d01;
	double t2 = t1 + d12;
	double t3 = t2 + d23;
	double t = t1 + u * d12;

	Vec3d a1 = p0 * ((t1 - t) / (t1 - t0)) + p1 * ((t - t0) / (t1 - t0));
	Vec3d a2 = p1 * ((t2 - t) / (t2 - t1)) + p2 * ((t - t1) / (t2 - t1));
	Vec3d a3 = p2 * ((t3 - t) / (t3 - t2)) + p3 * ((t - t2) / (t3 - t2));

	Vec3d b1 = a1 * ((t2 - t) / (t2 - t0)) + a2 * ((t - t0) / (t2 - t0));
	Vec3d b2 = a2 * ((t3 - t) / (t3 - t1)) + a3 * ((t - t1) / (t3 - t1));

	return b1 * ((t2 - t) / (t2 - t1)) + b2 * ((t - t1) / (t2 - t1));
}

fn Vec3d[]? sc_resample_catmull_rom(Vec3d[] pts, int target_segs, bool closed) @local
{
	sz n = pts.len;
	sz num_spans = closed ? n : (n - 1);
	int dense_segs = math::max(target_segs * 4, (int)num_spans * 8);
	sz dense_n = closed ? (sz)dense_segs : ((sz)dense_segs + 1);
	Vec3d[] dense = alloc::new_array(tmem, Vec3d, dense_n);

	for (sz k = 0; k < dense_n; k++)
	{
		if (k == 0)
		{
			dense[0] = pts[0];
			continue;
		}
		if (!closed && k == (sz)dense_segs)
		{
			dense[k] = pts[n - 1];
			continue;
		}

		double s = ((double)k / (double)dense_segs) * (double)num_spans;
		sz span = (sz)math::floor(s);
		double u = s - (double)span;
		if (closed)
		{
			span = span % num_spans;
		}
		else if (span >= num_spans)
		{
			span = num_spans - 1;
			u = 1.0;
		}

		Vec3d p0;
		Vec3d p1;
		Vec3d p2;
		Vec3d p3;
		if (closed)
		{
			p0 = pts[(span + n - 1) % n];
			p1 = pts[span];
			p2 = pts[(span + 1) % n];
			p3 = pts[(span + 2) % n];
		}
		else
		{
			p1 = pts[span];
			p2 = pts[span + 1];
			p0 = span == 0 ? (p1 + (p1 - p2)) : pts[span - 1];
			p3 = (span + 2 >= n) ? (p2 + (p2 - p1)) : pts[span + 2];
		}
		dense[k] = sc_eval_catmull_rom(p0, p1, p2, p3, u);
	}

	double[] cum = alloc::new_array(tmem, double, (sz)dense_segs + 1);
	cum[0] = 0.0;
	for (sz k = 0; k < (sz)dense_segs; k++)
	{
		Vec3d nxt = dense[(k + 1) % dense_n];
		cum[k + 1] = cum[k] + (nxt - dense[k]).length();
	}
	double total_len = cum[dense_segs];
	if (total_len <= 1e-15) return INVALID_SURFACE_CURVE_ARGS~;

	sz out_count = closed ? (sz)target_segs : ((sz)target_segs + 1);
	Vec3d[] out = alloc::new_array(tmem, Vec3d, out_count);
	out[0] = pts[0];
	if (!closed) out[target_segs] = pts[n - 1];

	sz seg = 0;
	sz end_idx = closed ? out_count : (sz)target_segs;
	for (sz i = 1; i < end_idx; i++)
	{
		double s = total_len * ((double)i / (double)target_segs);
		while (seg + 1 < (sz)dense_segs && cum[seg + 1] < s) seg++;
		double seg_len = cum[seg + 1] - cum[seg];
		double t = seg_len > 1e-15 ? (s - cum[seg]) / seg_len : 0.0;
		Vec3d a = dense[seg];
		Vec3d b = dense[(seg + 1) % dense_n];
		out[i] = a * (1.0 - t) + b * t;
	}

	return out;
}

<*
 Project an open or closed 3D polyline onto `target` with surface-normal offset `offset`.

 Automatically subdivides short polylines (`segs == 0` and `pts.len < 16`) via centripetal
 Catmull-Rom spline to at least `max(pts.len * 4, 16)` stations so straps and belts wrap curved
 anatomy smoothly, runs tangential-snapped Laplacian smoothing, and enforces signed clearance
 `>= offset` at every station and segment midpoint.

 @param [&in] target : "Target surface mesh"
 @param [in] pts : "Input control points in world Y-up meters (`>= 2` open, `>= 3` closed)"
 @param offset : "Signed offset along target smooth surface normal in meters"
 @param smooth_iters : "Laplacian smoothing passes (`0..32`)"
 @param closed : "True to treat the curve as a closed loop"
 @param segs : "Output segment count (`0` = auto-subdivide short curves, `1..512` = Catmull-Rom resample)"
 @param [&inout] allocator : "Allocator for the returned point list"
 @require target != null : "Target mesh must not be null"

 @return "Owned list of surface-conforming 3D stations"
 @return? INVALID_SURFACE_CURVE_ARGS
*>
fn List {Vec3d}? project_curve(
	PolyMesh* target,
	Vec3d[] pts,
	double offset = 0.004,
	int smooth_iters = 2,
	bool closed = false,
	int segs = 0,
	Allocator allocator = mem) => @pool()
{
	sz min_pts = closed ? 3 : 2;
	if (target.faces.len() == 0 || target.verts.len() == 0 || pts.len < min_pts)
	{
		return INVALID_SURFACE_CURVE_ARGS~;
	}
	if (!math::is_finite(offset)
		|| smooth_iters < 0 || smooth_iters > SC_MAX_SMOOTH_ITERS
		|| segs < 0 || segs > SC_MAX_CURVE_SEGS)
	{
		return INVALID_SURFACE_CURVE_ARGS~;
	}
	foreach (p : pts)
	{
		if (!kmath::is_finite_vec3d(p)) return INVALID_SURFACE_CURVE_ARGS~;
	}

	Vec3d[] clean = alloc::new_array(tmem, Vec3d, pts.len);
	sz count = 0;
	foreach (p : pts)
	{
		if (count > 0 && (p - clean[count - 1]).length_sq() <= SC_DUP_DIST_SQ) continue;
		clean[count++] = p;
	}
	if (closed && count > 2 && (clean[count - 1] - clean[0]).length_sq() <= SC_DUP_DIST_SQ)
	{
		count--;
	}
	if (count < min_pts) return INVALID_SURFACE_CURVE_ARGS~;
	Vec3d[] clean_pts = clean[:count];

	Vec3d[] stations;
	if (segs > 0)
	{
		stations = sc_resample_catmull_rom(clean_pts, segs, closed)!;
	}
	else if (clean_pts.len < 16)
	{
		int auto_segs = math::max((int)clean_pts.len * 4, 16);
		stations = sc_resample_catmull_rom(clean_pts, auto_segs, closed)!;
	}
	else
	{
		stations = alloc::new_array(tmem, Vec3d, clean_pts.len);
		for (sz i = 0; i < clean_pts.len; i++) stations[i] = clean_pts[i];
	}

	ScSurfaceBvh bvh = sc_build_surface_bvh(target)!;
	sz m = stations.len;

	// Initial snap onto target surface + smooth normal offset.
	for (sz i = 0; i < m; i++)
	{
		Vec3d surf_p;
		Vec3d surf_n;
		sc_nearest_surface(&bvh, stations[i], &surf_p, &surf_n);
		stations[i] = surf_p + surf_n * offset;
	}

	if (smooth_iters > 0)
	{
		Vec3d[] prev = alloc::new_array(tmem, Vec3d, m);
		for (int iter = 0; iter < smooth_iters; iter++)
		{
			for (sz i = 0; i < m; i++) prev[i] = stations[i];

			for (sz i = 0; i < m; i++)
			{
				if (!closed && (i == 0 || i == m - 1)) continue;
				sz prev_i = closed ? (i + m - 1) % m : (i - 1);
				sz next_i = closed ? (i + 1) % m : (i + 1);
				Vec3d avg = (prev[prev_i] + prev[next_i]) * 0.5;
				stations[i] = prev[i] * 0.5 + avg * 0.5;
			}

			for (sz i = 0; i < m; i++)
			{
				Vec3d surf_p;
				Vec3d surf_n;
				sc_nearest_surface(&bvh, stations[i], &surf_p, &surf_n);
				stations[i] = surf_p + surf_n * offset;
			}
		}
	}

	// Enforce final signed clearance >= offset at every station and segment midpoint.
	sz seg_count = closed ? m : (m - 1);
	for (int pass = 0; pass < 8; pass++)
	{
		bool adjusted = false;

		for (sz i = 0; i < m; i++)
		{
			Vec3d surf_p;
			Vec3d surf_n;
			sc_nearest_surface(&bvh, stations[i], &surf_p, &surf_n);
			double sd = (stations[i] - surf_p).dot(surf_n);
			if (sd < offset)
			{
				stations[i] += surf_n * (offset - sd + SC_CLEARANCE_EPS);
				adjusted = true;
			}
		}

		for (sz i = 0; i < seg_count; i++)
		{
			sz j = (i + 1) % m;
			Vec3d mid = (stations[i] + stations[j]) * 0.5;
			Vec3d surf_p;
			Vec3d surf_n;
			sc_nearest_surface(&bvh, mid, &surf_p, &surf_n);
			double sd = (mid - surf_p).dot(surf_n);
			if (sd < offset)
			{
				Vec3d push = surf_n * (offset - sd + SC_CLEARANCE_EPS);
				stations[i] += push;
				stations[j] += push;
				adjusted = true;
			}
		}

		if (!adjusted) break;
	}

	List {Vec3d} out;
	out.init(allocator);
	out.reserve(m);
	out.push_all(stations);
	return out;
}

// --- Collision-Aware Anime Hair Blade Builder ---

fn bool sc_valid_hair_params(HairLockParams p) @local @inline
{
	if (!kmath::is_finite_vec3d(p.root) || !kmath::is_finite_vec3d(p.tip_dir)) return false;
	if (p.tip_dir.dot(p.tip_dir) <= 1e-24) return false;
	if (!math::is_finite(p.len) || p.len <= 0.005) return false;
	if (!math::is_finite(p.width) || p.width <= 0.002) return false;
	if (!math::is_finite(p.thick) || p.thick <= 0.001) return false;
	if (!math::is_finite(p.curl) || p.curl < -2.0 || p.curl > 2.0) return false;
	if (!math::is_finite(p.flare_out) || p.flare_out < -0.1 || p.flare_out > 0.3) return false;
	if (!math::is_finite(p.taper) || p.taper < 0.0 || p.taper > 1.0) return false;
	if (!math::is_finite(p.clearance) || p.clearance < 0.0) return false;
	if (p.segs < SC_MIN_HAIR_SEGS || p.segs > SC_MAX_HAIR_SEGS) return false;
	return true;
}

fn Vec3d sc_transport_normal(Vec3d n_prev, Vec3d t_prev, Vec3d t_cur) @local
{
	Vec3d v = t_prev.cross(t_cur);
	double sin_a = v.length();
	double cos_a = math::clamp(t_prev.dot(t_cur), -1.0, 1.0);

	Vec3d n_rot = n_prev;
	if (sin_a > 1e-12)
	{
		Vec3d u = v / sin_a;
		n_rot = n_prev * cos_a
			+ u.cross(n_prev) * sin_a
			+ u * (u.dot(n_prev) * (1.0 - cos_a));
	}

	Vec3d ortho = kmath::vec3d_safe_norm(n_rot - t_cur * t_cur.dot(n_rot));
	if (ortho.dot(ortho) > 0.5) return ortho;

	Vec3d ref = math::abs(t_cur.y) < 0.9 ? (Vec3d){ 0, 1, 0 } : (Vec3d){ 0, 0, 1 };
	return kmath::vec3d_safe_norm(ref - t_cur * t_cur.dot(ref));
}

fn Vec3d sc_rotate_around_axis(Vec3d v, Vec3d axis_unit, double angle_rad) @local @inline
{
	double c = math::cos(angle_rad);
	double s = math::sin(angle_rad);
	return v * c + axis_unit.cross(v) * s + axis_unit * (axis_unit.dot(v) * (1.0 - c));
}

// Compute blade half-width `hw` and half-thickness `ht` at normalized arc parameter `t` in `[0, 1]`.
fn void sc_hair_profile_dims(HairLockParams p, sz i, double embed, double* out_hw, double* out_ht) @local
{
	double max_hw = 0.5 * p.width;
	double max_ht = 0.5 * p.thick;
	if (i == 0)
	{
		*out_hw = max_hw * 0.45;
		*out_ht = math::min(max_ht * 0.65, embed * 0.80);
		return;
	}

	double t = (double)i / (double)p.segs;
	double tip_scale = math::max(1.0 - p.taper, 0.06);
	if (t <= 0.25)
	{
		double s = math::sin((t / 0.25) * math::HALF_PI);
		*out_hw = max_hw * (0.45 + 0.55 * s);
		*out_ht = max_ht * (0.55 + 0.45 * s);
		return;
	}

	double u = (t - 0.25) / 0.75;
	double scale = 1.0 - (1.0 - tip_scale) * math::pow(u, 1.35);
	*out_hw = max_hw * scale;
	*out_ht = max_ht * scale;
}

// Compute twist-free surface-aligned frames `(T, N, B)` along spine `centers`,
// where `N` faces outward away from `target` and `B = unit(T x N)`.
fn void sc_build_hair_frames(
	ScSurfaceBvh* bvh,
	Vec3d[] centers,
	Vec3d n_root,
	Vec3d fallback_dir,
	Vec3d[] tangents,
	Vec3d[] n_dirs,
	Vec3d[] b_dirs) @local
{
	sz n = centers.len;
	for (sz i = 0; i < n; i++)
	{
		Vec3d t;
		if (i == 0)
		{
			t = kmath::vec3d_safe_norm(centers[1] - centers[0]);
		}
		else if (i == n - 1)
		{
			t = kmath::vec3d_safe_norm(centers[n - 1] - centers[n - 2]);
		}
		else
		{
			Vec3d d0 = kmath::vec3d_safe_norm(centers[i] - centers[i - 1]);
			Vec3d d1 = kmath::vec3d_safe_norm(centers[i + 1] - centers[i]);
			Vec3d avg = kmath::vec3d_safe_norm(d0 + d1);
			t = avg.dot(avg) > 0.5 ? avg : d1;
		}
		if (t.dot(t) <= 0.5) t = fallback_dir;
		tangents[i] = t;
	}

	Vec3d n0 = kmath::vec3d_safe_norm(n_root - tangents[0] * tangents[0].dot(n_root));
	if (n0.dot(n0) <= 0.5)
	{
		n0 = kmath::vec3d_safe_norm(fallback_dir - tangents[0] * tangents[0].dot(fallback_dir));
	}
	if (n0.dot(n0) <= 0.5)
	{
		Vec3d ref = math::abs(tangents[0].z) < 0.9 ? (Vec3d){ 0, 0, 1 } : (Vec3d){ 0, 1, 0 };
		n0 = kmath::vec3d_safe_norm(ref - tangents[0] * tangents[0].dot(ref));
	}
	n_dirs[0] = n0;
	b_dirs[0] = kmath::vec3d_safe_norm(tangents[0].cross(n0));

	for (sz i = 1; i < n; i++)
	{
		Vec3d n_tr = sc_transport_normal(n_dirs[i - 1], tangents[i - 1], tangents[i]);

		Vec3d surf_p;
		Vec3d surf_n;
		sc_nearest_surface(bvh, centers[i], &surf_p, &surf_n);
		Vec3d s_perp = surf_n - tangents[i] * tangents[i].dot(surf_n);
		double sp_sq = s_perp.dot(s_perp);
		if (sp_sq > 0.0625)
		{
			Vec3d s_unit = s_perp / math::sqrt(sp_sq);
			if (s_unit.dot(n_tr) > 0.1)
			{
				Vec3d blended = kmath::vec3d_safe_norm(n_tr * 0.65 + s_unit * 0.35);
				if (blended.dot(blended) > 0.5) n_tr = blended;
			}
		}

		Vec3d b = kmath::vec3d_safe_norm(tangents[i].cross(n_tr));
		b_dirs[i] = b;
		n_dirs[i] = kmath::vec3d_safe_norm(b.cross(tangents[i]));
	}
}

fn bool sc_push_station_clearance(
	ScSurfaceBvh* bvh,
	Vec3d* center,
	Vec3d n_dir,
	Vec3d b_dir,
	double hw,
	double req_dist) @local
{
	bool moved = false;
	double[3] wing_off = { 0.0, hw, -hw };

	Vec3d c_surf_p;
	Vec3d c_surf_n;
	sc_nearest_surface(bvh, *center, &c_surf_p, &c_surf_n);
	Vec3d outward_ref = c_surf_n.dot(n_dir) > 0.1 ? c_surf_n : n_dir;

	foreach (off : wing_off)
	{
		Vec3d pt = *center + b_dir * off;
		Vec3d surf_p;
		Vec3d surf_n;
		sc_nearest_surface(bvh, pt, &surf_p, &surf_n);
		double sd = (pt - surf_p).dot(surf_n);
		if (sd < req_dist)
		{
			Vec3d push_n = surf_n.dot(outward_ref) > 0.1 ? surf_n : outward_ref;
			double denom = math::max(push_n.dot(surf_n), 0.35);
			*center += push_n * ((req_dist - sd) / denom + SC_CLEARANCE_EPS);
			moved = true;
		}
	}

	return moved;
}

fn PolyMesh? sc_build_single_hair_lock(
	ScSurfaceBvh* bvh,
	HairLockParams p,
	Allocator allocator) @local
{
	Vec3d p_surf;
	Vec3d n_root;
	sc_nearest_surface(bvh, p.root, &p_surf, &n_root);

	Vec3d d_tip = kmath::vec3d_safe_norm(p.tip_dir);
	double embed = math::min(0.0035, p.thick * 0.45);
	double seg_len = p.len / (double)p.segs;
	sz n_st = (sz)p.segs + 1;

	Vec3d[] centers = alloc::new_array(tmem, Vec3d, n_st);
	centers[0] = p_surf - n_root * embed;

	Vec3d[] tangents = alloc::new_array(tmem, Vec3d, n_st);
	Vec3d[] n_dirs = alloc::new_array(tmem, Vec3d, n_st);
	Vec3d[] b_dirs = alloc::new_array(tmem, Vec3d, n_st);
	double[] hws = alloc::new_array(tmem, double, n_st);
	double[] hts = alloc::new_array(tmem, double, n_st);
	for (sz i = 0; i < n_st; i++) sc_hair_profile_dims(p, i, embed, &hws[i], &hts[i]);

	// Build initial smooth drape arc with scalp flare, surface-gliding deflection, and distal curl.
	double flare_slope = math::clamp(p.flare_out / math::max(p.len * 0.28, 0.02), -0.8, 1.8);
	Vec3d d_tan = d_tip - n_root * d_tip.dot(n_root);
	if (d_tan.dot(d_tan) <= 1e-12)
	{
		Vec3d alt = math::abs(n_root.z) < 0.9 ? (Vec3d){ 0, 0, 1 } : (Vec3d){ 0, 1, 0 };
		d_tan = alt - n_root * alt.dot(n_root);
	}
	d_tan = kmath::vec3d_safe_norm(d_tan);

	Vec3d base_launch = d_tip.dot(n_root) < 0.0 ? d_tan : d_tip;
	Vec3d t_launch = kmath::vec3d_safe_norm(base_launch + n_root * flare_slope);
	if (t_launch.dot(t_launch) <= 0.5) t_launch = n_root;

	Vec3d curl_axis = kmath::vec3d_safe_norm(d_tip.cross(n_root));
	if (curl_axis.dot(curl_axis) <= 0.5)
	{
		Vec3d alt = math::abs(d_tip.x) < 0.9 ? (Vec3d){ 1, 0, 0 } : (Vec3d){ 0, 1, 0 };
		curl_axis = kmath::vec3d_safe_norm(d_tip.cross(alt));
	}

	Vec3d cursor = p_surf;
	for (sz i = 1; i < n_st; i++)
	{
		double t = ((double)i - 0.5) / (double)p.segs;
		Vec3d dir;
		if (t < 0.35)
		{
			double u = t / 0.35;
			double blend = u * u * (3.0 - 2.0 * u);
			dir = kmath::vec3d_safe_norm(t_launch * (1.0 - blend) + d_tip * blend);
		}
		else
		{
			dir = d_tip;
		}
		if (t > 0.25 && math::abs(p.curl) > 1e-9)
		{
			double u = (t - 0.25) / 0.75;
			// Positive curl bends toward -N_root (inward); negative curl flips toward +N_root (outward).
			double angle = -p.curl * 1.15 * math::pow(u, 1.5);
			dir = kmath::vec3d_safe_norm(sc_rotate_around_axis(dir, curl_axis, angle));
		}

		// Deflect inward-aiming segments tangentially around the scalp/body rather than diving through it.
		Vec3d cur_p;
		Vec3d cur_n;
		sc_nearest_surface(bvh, cursor, &cur_p, &cur_n);
		double cur_sd = (cursor - cur_p).dot(cur_n);
		double glide_zone = p.clearance + hts[i] + math::max(p.flare_out, 0.0) + seg_len;
		if (cur_sd < glide_zone && dir.dot(cur_n) < 0.0)
		{
			Vec3d slid = dir - cur_n * dir.dot(cur_n);
			if (slid.dot(slid) > 1e-12) dir = kmath::vec3d_safe_norm(slid);
		}
		if (dir.dot(dir) <= 0.5) dir = d_tan;

		double step_len = i == 1 ? math::max(seg_len, embed + p.clearance + hts[1]) : seg_len;
		cursor += dir * step_len;
		Vec3d nxt_p;
		Vec3d nxt_n;
		sc_nearest_surface(bvh, cursor, &nxt_p, &nxt_n);
		double nxt_sd = (cursor - nxt_p).dot(nxt_n);
		double min_sd = p.clearance + hts[i];
		if (nxt_sd < min_sd) cursor += nxt_n * (min_sd - nxt_sd + SC_CLEARANCE_EPS);
		centers[i] = cursor;
	}

	Vec3d[] smooth_buf = alloc::new_array(tmem, Vec3d, n_st);

	// 4 passes of BVH collision push-out, light interior smoothing, and arc-length enforcement.
	for (int pass = 0; pass < 4; pass++)
	{
		sc_build_hair_frames(bvh, centers, n_root, d_tip, tangents, n_dirs, b_dirs);

		for (sz i = 1; i < n_st; i++)
		{
			(void)sc_push_station_clearance(bvh, &centers[i], n_dirs[i], b_dirs[i], hws[i], p.clearance + hts[i]);
		}

		for (sz i = 0; i < n_st; i++) smooth_buf[i] = centers[i];
		for (sz i = 1; i + 1 < n_st; i++)
		{
			Vec3d avg = (centers[i - 1] + centers[i + 1]) * 0.5;
			smooth_buf[i] = centers[i] * 0.65 + avg * 0.35;
		}
		for (sz i = 1; i < n_st; i++) centers[i] = smooth_buf[i];

		for (sz i = 1; i < n_st; i++)
		{
			Vec3d step = kmath::vec3d_safe_norm(centers[i] - centers[i - 1]);
			if (step.dot(step) <= 0.5) step = d_tip;
			double target_step = i == 1 ? math::max(seg_len, embed + p.clearance + hts[1]) : seg_len;
			centers[i] = centers[i - 1] + step * target_step;
		}
	}

	// Final strict outward push so no station or lateral wing for i >= 1 penetrates within clearance.
	for (int sub = 0; sub < 6; sub++)
	{
		sc_build_hair_frames(bvh, centers, n_root, d_tip, tangents, n_dirs, b_dirs);
		bool any_moved = false;
		for (sz i = 1; i < n_st; i++)
		{
			if (sc_push_station_clearance(bvh, &centers[i], n_dirs[i], b_dirs[i], hws[i], p.clearance + hts[i]))
			{
				any_moved = true;
			}
		}
		if (!any_moved) break;
	}
	sc_build_hair_frames(bvh, centers, n_root, d_tip, tangents, n_dirs, b_dirs);

	bool sharp_apex = p.taper >= 0.99;
	sz ring_count = sharp_apex ? (n_st - 1) : n_st;

	PolyMesh out;
	out.init(allocator);
	defer (catch err) out.free();

	out.verts.reserve(ring_count * 6 + (sharp_apex ? 1 : 0));
	out.faces.reserve((sz)p.segs * 6 + 4);
	out.face_verts.reserve((sz)p.segs * 24 + 16);

	// Cross-section in (B, N) ordered so ring normal points along +T:
	// V0 = ridge crest, V5 = right upper, V4 = right edge, V3 = underside, V2 = left edge, V1 = left upper.
	double[6] prof_b = { 0.0, 0.52, 1.0, 0.0, -1.0, -0.52 };
	double[6] prof_n = { 1.0, 0.68, 0.0, -0.55, 0.0, 0.68 };

	for (sz i = 0; i < ring_count; i++)
	{
		Vec3d c = centers[i];
		Vec3d b = b_dirs[i];
		Vec3d n = n_dirs[i];
		double hw = hws[i];
		double ht = hts[i];
		for (int k = 0; k < 6; k++)
		{
			Vec3d v = c + b * (prof_b[k] * hw) + n * (prof_n[k] * ht);
			if (i == 0)
			{
				// Keep wide root wings tucked at/inside curved scalp surfaces.
				Vec3d surf_p;
				Vec3d surf_n;
				sc_nearest_surface(bvh, v, &surf_p, &surf_n);
				double sd = (v - surf_p).dot(surf_n);
				if (sd > 0.0) v = surf_p - surf_n * (0.15 * embed);
			}
			out.add_vert(v);
		}
	}

	uint apex_idx = 0;
	if (sharp_apex)
	{
		apex_idx = out.add_vert(centers[n_st - 1]);
	}

	// Longitudinal quad bands along the blade.
	for (sz i = 0; i + 1 < ring_count; i++)
	{
		uint base0 = (uint)(i * 6);
		uint base1 = (uint)((i + 1) * 6);
		for (int k = 0; k < 6; k++)
		{
			uint k0 = (uint)k;
			uint k1 = (uint)((k + 1) % 6);
			out.add_face({ base0 + k0, base0 + k1, base1 + k1, base1 + k0 });
		}
	}

	// Root cap (at station 0, facing -T) using two strictly convex symmetric quads.
	out.add_face({ 0, 5, 4, 3 });
	out.add_face({ 0, 3, 2, 1 });

	if (sharp_apex)
	{
		uint last_base = (uint)((ring_count - 1) * 6);
		for (int k = 0; k < 6; k++)
		{
			uint k0 = last_base + (uint)k;
			uint k1 = last_base + (uint)((k + 1) % 6);
			out.add_face({ k0, k1, apex_idx });
		}
	}
	else
	{
		uint tb = (uint)((ring_count - 1) * 6);
		out.add_face({ tb + 3, tb + 4, tb + 5, tb + 0 });
		out.add_face({ tb + 1, tb + 2, tb + 3, tb + 0 });
	}

	double vol6 = 0.0;
	for (sz fi = 0; fi < out.faces.len(); fi++)
	{
		uint[] loop = out.face_indices(fi);
		Vec3d v0 = out.verts[loop[0]];
		for (sz k = 1; k + 1 < loop.len; k++)
		{
			vol6 += v0.dot(out.verts[loop[k]].cross(out.verts[loop[k + 1]]));
		}
	}
	if (math::abs(vol6) <= 1e-18) return INVALID_SURFACE_CURVE_ARGS~;
	if (vol6 < 0.0) out.flip_winding();

	return out;
}

<*
 Build a scalp-rooted, collision-aware watertight anime hair blade mesh over `target`.

 Anchors the root slightly inside `target`'s scalp along its smooth normal so there is zero
 floating gap, arcs outward by `params.flare_out` before draping along `params.tip_dir` with
 optional `params.curl`, pushes stations and lateral blade wings outside `target` by
 `params.clearance + ht_i` via BVH collision relaxation, and generates a faceted 6-vertex
 anime cross-section tagged `"hair"` with `smooth_angle_deg = 52.0f`.

 @param [&in] target : "Target head or character mesh to root against and collide with"
 @param params : "Hair lock anchor, drape direction, dimensions, curl, flare, taper, clearance, segments, and X-mirroring"
 @param [&inout] allocator : "Allocator for the returned mesh"
 @require target != null : "Target mesh must not be null"

 @return "Owned watertight 2-manifold hair lock mesh"
 @return? INVALID_SURFACE_CURVE_ARGS
*>
fn PolyMesh? build_hair_lock(
	PolyMesh* target,
	HairLockParams params = hair_lock_defaults(),
	Allocator allocator = mem) => @pool()
{
	if (target.faces.len() == 0 || target.verts.len() == 0 || !sc_valid_hair_params(params))
	{
		return INVALID_SURFACE_CURVE_ARGS~;
	}

	ScSurfaceBvh bvh = sc_build_surface_bvh(target)!;

	PolyMesh out = sc_build_single_hair_lock(&bvh, params, allocator)!;
	defer (catch err) out.free();

	if (params.mirror_x && math::abs(params.root.x) > 1e-5)
	{
		sz orig_verts = out.verts.len();
		sz orig_faces = out.faces.len();
		out.verts.reserve(orig_verts * 2);
		out.faces.reserve(orig_faces * 2);
		out.face_verts.reserve(out.face_verts.len() * 2);

		for (sz vi = 0; vi < orig_verts; vi++)
		{
			Vec3d v = out.verts[vi];
			out.add_vert({ -v.x, v.y, v.z });
		}

		uint base = (uint)orig_verts;
		List {uint} rev_loop;
		rev_loop.tinit(8);
		for (sz fi = 0; fi < orig_faces; fi++)
		{
			Face f = out.faces[fi];
			uint[] loop = out.face_indices(fi);
			rev_loop.clear();
			// Keep loop[0] fixed and reverse the tail so mirrored quads preserve the same diagonal.
			rev_loop.push(base + loop[0]);
			for (sz k = loop.len; k > 1; k--)
			{
				rev_loop.push(base + loop[k - 1]);
			}
			out.add_face(rev_loop.array_view(), f.material, f.smooth_mode, f.smooth_angle_deg, f.uv_weight, f.region_id);
		}
	}

	out.set_region_tag("hair");
	out.set_smooth(52.0f);
	return out;
}
