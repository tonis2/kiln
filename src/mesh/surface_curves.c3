<*
 Surface-conforming 3D curve projection (`project_curve`), collision-aware anime hair
 blade generation (`build_hair_lock`), and shared triangle BVH queries over a `PolyMesh`.
*>
module kiln::mesh;

import std::collections::list;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when `project_curve` or `build_hair_lock` receives invalid or out-of-range arguments. *>
excuse INVALID_SURFACE_CURVE_ARGS;

<* Returned when `tri_bvh_build_mesh` receives an empty or degenerate mesh with no valid triangles. *>
excuse TRI_BVH_EMPTY @private;

<* Returned when `tri_bvh_build_mesh` detects a non-finite vertex coordinate while `check_finite` is enabled. *>
excuse TRI_BVH_NON_FINITE @private;

const int SC_MAX_CURVE_SEGS @local = 512;
const int SC_MAX_SMOOTH_ITERS @local = 32;
const int SC_MIN_HAIR_SEGS @local = 3;
const int SC_MAX_HAIR_SEGS @local = 48;
const sz TRI_BVH_LEAF_MAX @local = 4;
const sz TRI_BVH_STACK_CAP @local = 256;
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

// --- Shared Triangle BVH (`tmem`-backed) ---

<* Triangulated face primitive stored inside a `TriBvh`. *>
struct TriBvhTri @private
{
	Vec3d p0;
	Vec3d p1;
	Vec3d p2;
	Vec3d face_n;
	Vec3d centroid;
	Aabb3d box;
	uint[3] verts;
	sz face_idx;
}

<* Node in a midpoint-split triangle BVH; leaf iff `left < 0`, while `start..start+count` always spans the subtree. *>
struct TriBvhNode @private
{
	Aabb3d box;
	sz left;
	sz right;
	sz start;
	sz count;
}

<* Midpoint-split triangle BVH over a `PolyMesh`, allocated in `tmem`. *>
struct TriBvh @private
{
	TriBvhTri[] tris;
	TriBvhNode[] nodes;
	sz[] order;
	Aabb3d bounds;
}

<* Result of a `tri_bvh_nearest` query. *>
struct TriBvhHit @private
{
	sz tri_idx;
	ClosestTriHit closest;
}

<* Result of a `tri_bvh_raycast` query. *>
struct TriBvhRayHit @private
{
	sz tri_idx;
	double t;
	Vec3d point;
	Vec3d bary;
}

fn sz tri_bvh_build_node(
	List {TriBvhNode}* nodes,
	TriBvhTri[] tris,
	sz[] order,
	sz start,
	sz count,
	int depth) @local
{
	Aabb3d box;
	Aabb3d cbox;
	for (sz i = 0; i < count; i++)
	{
		TriBvhTri* t = &tris[order[start + i]];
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
	if (count <= TRI_BVH_LEAF_MAX || depth >= 60) return idx;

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

	sz left = tri_bvh_build_node(nodes, tris, order, start, left_count, depth + 1);
	sz right = tri_bvh_build_node(nodes, tris, order, start + left_count, count - left_count, depth + 1);

	TriBvhNode* node = nodes.get_ref(idx);
	node.left = left;
	node.right = right;
	// Preserve `start` and `count` on internal nodes so dipole builders can iterate subtree triangles directly.
	return idx;
}

<*
 Build a midpoint-split triangle BVH over `src` in `tmem`. Must be called inside an active `@pool()`.

 @param [&in] src : "Source mesh to triangulate and index"
 @param min_area2 : "Minimum `2 * area` threshold below which degenerate triangles are skipped"
 @param check_finite : "When true, fail with `TRI_BVH_NON_FINITE` if any referenced vertex is non-finite"

 @return "Triangle BVH backed by `tmem`"
 @return? TRI_BVH_EMPTY, TRI_BVH_NON_FINITE
*>
fn TriBvh? tri_bvh_build_mesh(
	PolyMesh* src,
	double min_area2 = 1e-15,
	bool check_finite = false) @private
{
	if (src.verts.len() == 0 || src.faces.len() == 0) return TRI_BVH_EMPTY~;

	sz max_face_tris = 0;
	foreach (f : src.faces)
	{
		if (f.count >= 3 && f.count - 2 > max_face_tris) max_face_tris = f.count - 2;
	}
	if (max_face_tris == 0) return TRI_BVH_EMPTY~;

	sz[3][] face_tris = alloc::new_array(tmem, sz[3], max_face_tris);
	Vec3d[] verts = src.verts.array_view();

	List {TriBvhTri} tris;
	tris.tinit(src.tri_count() + 8);
	Aabb3d bounds;

	for (sz fi = 0; fi < src.faces.len(); fi++)
	{
		uint[] loop = src.face_indices(fi);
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
			if (check_finite
				&& (!kmath::is_finite_vec3d(p0)
					|| !kmath::is_finite_vec3d(p1)
					|| !kmath::is_finite_vec3d(p2)))
			{
				return TRI_BVH_NON_FINITE~;
			}

			Vec3d raw_cross = (p1 - p0).cross(p2 - p0);
			double area2 = math::sqrt(raw_cross.dot(raw_cross));
			if (area2 <= min_area2) continue;

			Aabb3d box;
			box.expand(p0);
			box.expand(p1);
			box.expand(p2);
			bounds.merge(box);

			tris.push({
				.p0 = p0,
				.p1 = p1,
				.p2 = p2,
				.face_n = raw_cross / area2,
				.centroid = (p0 + p1 + p2) * (1.0 / 3.0),
				.box = box,
				.verts = { i0, i1, i2 },
				.face_idx = fi,
			});
		}
	}

	if (tris.len() == 0 || !bounds.valid) return TRI_BVH_EMPTY~;

	sz[] order = alloc::new_array(tmem, sz, tris.len());
	for (sz i = 0; i < tris.len(); i++) order[i] = i;

	List {TriBvhNode} nodes;
	nodes.tinit(tris.len() * 2 + 2);
	(void)tri_bvh_build_node(&nodes, tris.array_view(), order, 0, tris.len(), 0);

	return {
		.tris = tris.array_view(),
		.nodes = nodes.array_view(),
		.order = order,
		.bounds = bounds,
	};
}

<*
 Find the closest triangle in `bvh` strictly closer than squared distance `limit_sq` to `p`.

 @param [&in] bvh : "Triangle BVH built by `tri_bvh_build_mesh`"
 @param p : "Query point in mesh space"
 @param limit_sq : "Strict upper bound on squared distance (default `double::max`)"

 @return "Closest triangle index and Voronoi closest-point hit"
 @return? NOT_FOUND
*>
fn TriBvhHit? tri_bvh_nearest(TriBvh* bvh, Vec3d p, double limit_sq = double::max) @private
{
	if (bvh.nodes.len == 0) return NOT_FOUND~;

	double best_d2 = limit_sq;
	sz best_tri = -1;
	ClosestTriHit best_hit;

	sz[TRI_BVH_STACK_CAP] stack;
	sz sp = 0;
	stack[sp++] = 0;

	while (sp > 0)
	{
		TriBvhNode node = bvh.nodes[stack[--sp]];
		if (node.box.point_dist_sq(p) > best_d2) continue;

		if (node.left < 0)
		{
			for (sz i = 0; i < node.count; i++)
			{
				sz tri_idx = bvh.order[node.start + i];
				TriBvhTri* tri = &bvh.tris[tri_idx];
				if (tri.box.point_dist_sq(p) > best_d2) continue;

				ClosestTriHit hit = kmath::closest_point_tri(p, tri.p0, tri.p1, tri.p2);
				if (hit.dist_sq < best_d2)
				{
					best_d2 = hit.dist_sq;
					best_tri = tri_idx;
					best_hit = hit;
				}
			}
			continue;
		}

		double dl = bvh.nodes[node.left].box.point_dist_sq(p);
		double dr = bvh.nodes[node.right].box.point_dist_sq(p);
		// Push farther child first so the closer child pops first and tightens `best_d2`.
		if (sp + 2 <= TRI_BVH_STACK_CAP)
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

	if (best_tri < 0) return NOT_FOUND~;
	return { .tri_idx = best_tri, .closest = best_hit };
}

fn bool ray_aabb_hit(Aabb3d box, Vec3d orig, Vec3d inv_dir, double max_t, double* out_tmin) @local @inline
{
	double tmin = 0.0;
	double tmax = max_t;
	for (int axis = 0; axis < 3; axis++)
	{
		double t0 = (box.min[axis] - orig[axis]) * inv_dir[axis];
		double t1 = (box.max[axis] - orig[axis]) * inv_dir[axis];
		if (t0 > t1)
		{
			double tmp = t0;
			t0 = t1;
			t1 = tmp;
		}
		if (t0 > tmin) tmin = t0;
		if (t1 < tmax) tmax = t1;
		if (tmax < tmin) return false;
	}
	*out_tmin = tmin;
	return true;
}

<*
 Cast a ray `origin + t * dir` (`0 <= t <= max_t`) against `bvh` and return the nearest triangle hit.

 @param [&in] bvh : "Triangle BVH built by `tri_bvh_build_mesh`"
 @param origin : "Ray origin in mesh space"
 @param dir : "Ray direction (need not be unit length, must be non-zero)"
 @param max_t : "Upper bound on ray parameter `t` (default `double::max`)"

 @return "Nearest ray-triangle intersection"
 @return? NOT_FOUND
*>
fn TriBvhRayHit? tri_bvh_raycast(TriBvh* bvh, Vec3d origin, Vec3d dir, double max_t = double::max) @private
{
	if (bvh.nodes.len == 0 || dir.dot(dir) <= 1e-30 || max_t < 0.0) return NOT_FOUND~;

	Vec3d inv_dir = {
		math::abs(dir.x) > 1e-30 ? (1.0 / dir.x) : (dir.x >= 0.0 ? 1e30 : -1e30),
		math::abs(dir.y) > 1e-30 ? (1.0 / dir.y) : (dir.y >= 0.0 ? 1e30 : -1e30),
		math::abs(dir.z) > 1e-30 ? (1.0 / dir.z) : (dir.z >= 0.0 ? 1e30 : -1e30),
	};

	double best_t = max_t;
	sz best_tri = -1;
	Vec3d best_bary;

	double root_tmin;
	if (!ray_aabb_hit(bvh.nodes[0].box, origin, inv_dir, best_t, &root_tmin)) return NOT_FOUND~;

	sz[TRI_BVH_STACK_CAP] stack;
	sz sp = 0;
	stack[sp++] = 0;

	while (sp > 0)
	{
		TriBvhNode node = bvh.nodes[stack[--sp]];
		double node_tmin;
		if (!ray_aabb_hit(node.box, origin, inv_dir, best_t, &node_tmin)) continue;

		if (node.left < 0)
		{
			for (sz i = 0; i < node.count; i++)
			{
				sz tri_idx = bvh.order[node.start + i];
				TriBvhTri* tri = &bvh.tris[tri_idx];
				Vec3d e1 = tri.p1 - tri.p0;
				Vec3d e2 = tri.p2 - tri.p0;
				Vec3d pvec = dir.cross(e2);
				double det = e1.dot(pvec);
				if (math::abs(det) <= 1e-15) continue;

				double inv_det = 1.0 / det;
				Vec3d tvec = origin - tri.p0;
				double u = tvec.dot(pvec) * inv_det;
				if (u < -1e-9 || u > 1.0 + 1e-9) continue;

				Vec3d qvec = tvec.cross(e1);
				double v = dir.dot(qvec) * inv_det;
				if (v < -1e-9 || u + v > 1.0 + 1e-9) continue;

				double t = e2.dot(qvec) * inv_det;
				if (t >= 0.0 && t < best_t)
				{
					best_t = t;
					best_tri = tri_idx;
					double uc = math::clamp(u, 0.0, 1.0);
					double vc = math::clamp(v, 0.0, 1.0 - uc);
					best_bary = { 1.0 - uc - vc, uc, vc };
				}
			}
			continue;
		}

		double tl;
		double tr;
		bool hl = ray_aabb_hit(bvh.nodes[node.left].box, origin, inv_dir, best_t, &tl);
		bool hr = ray_aabb_hit(bvh.nodes[node.right].box, origin, inv_dir, best_t, &tr);
		if (hl && hr)
		{
			if (sp + 2 <= TRI_BVH_STACK_CAP)
			{
				if (tl < tr)
				{
					stack[sp++] = node.right;
					stack[sp++] = node.left;
				}
				else
				{
					stack[sp++] = node.left;
					stack[sp++] = node.right;
				}
			}
		}
		else if (hl && sp < TRI_BVH_STACK_CAP)
		{
			stack[sp++] = node.left;
		}
		else if (hr && sp < TRI_BVH_STACK_CAP)
		{
			stack[sp++] = node.right;
		}
	}

	if (best_tri < 0) return NOT_FOUND~;
	return {
		.tri_idx = best_tri,
		.t = best_t,
		.point = origin + dir * best_t,
		.bary = best_bary,
	};
}

// --- Smooth-Normal Surface Wrapper ---

struct ScSurface @private
{
	TriBvh bvh;
	Vec3d[] vnorms;
}

struct ScSurfaceHit @private
{
	Vec3d point;
	Vec3d normal;
}

fn ScSurface? sc_build_surface(PolyMesh* target) @private
{
	TriBvh bvh = tri_bvh_build_mesh(target) ?? INVALID_SURFACE_CURVE_ARGS~!;
	Vec3d[] vnorms = alloc::new_array(tmem, Vec3d, target.verts.len());
	compute_smooth_vertex_normals(target, vnorms);

	for (sz vi = 0; vi < vnorms.len; vi++)
	{
		Vec3d n = vnorms[vi];
		if (n.dot(n) <= 0.5)
		{
			n = { 0.0, 1.0, 0.0 };
		}
		else if (math::abs(target.verts[vi].x) < 1e-7 && math::abs(n.x) < 1e-12)
		{
			// Eliminate 1e-16 accumulation noise on true X=0 symmetry seams.
			n.x = 0.0;
			n = kmath::vec3d_safe_norm(n);
		}
		vnorms[vi] = n;
	}

	return { .bvh = bvh, .vnorms = vnorms };
}

fn ScSurfaceHit sc_nearest_surface(ScSurface* surf, Vec3d p) @private
{
	if (try hit = tri_bvh_nearest(&surf.bvh, p))
	{
		TriBvhTri* tri = &surf.bvh.tris[hit.tri_idx];
		Vec3d b = hit.closest.bary;
		Vec3d sn = surf.vnorms[tri.verts[0]] * b.x
			+ surf.vnorms[tri.verts[1]] * b.y
			+ surf.vnorms[tri.verts[2]] * b.z;
		Vec3d unit = kmath::vec3d_safe_norm(sn);
		return {
			.point = hit.closest.point,
			.normal = unit.dot(unit) > 0.5 ? unit : tri.face_n,
		};
	}
	return { .point = p, .normal = { 0.0, 1.0, 0.0 } };
}

// --- Surface-Conforming 3D Polyline Projection ---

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
 @param segs : "Output segment count (`0` = auto-subdivide short curves, `1..512` open or `3..512` closed = Catmull-Rom resample)"
 @param [&inout] allocator : "Allocator for the returned point list"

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
		|| segs < 0 || segs > SC_MAX_CURVE_SEGS
		|| (closed && segs > 0 && segs < 3))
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
		stations = resample_catmull_rom_arclen(clean_pts, (sz)segs, closed) ?? INVALID_SURFACE_CURVE_ARGS~!;
	}
	else if (clean_pts.len < 16)
	{
		int auto_segs = math::max((int)clean_pts.len * 4, 16);
		stations = resample_catmull_rom_arclen(clean_pts, (sz)auto_segs, closed) ?? INVALID_SURFACE_CURVE_ARGS~!;
	}
	else
	{
		stations = alloc::new_array(tmem, Vec3d, clean_pts.len);
		for (sz i = 0; i < clean_pts.len; i++) stations[i] = clean_pts[i];
	}

	ScSurface surf = sc_build_surface(target)!;
	sz m = stations.len;

	// Initial snap onto target surface + smooth normal offset.
	for (sz i = 0; i < m; i++)
	{
		ScSurfaceHit s = sc_nearest_surface(&surf, stations[i]);
		stations[i] = s.point + s.normal * offset;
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
				ScSurfaceHit s = sc_nearest_surface(&surf, stations[i]);
				stations[i] = s.point + s.normal * offset;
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
			ScSurfaceHit s = sc_nearest_surface(&surf, stations[i]);
			double sd = (stations[i] - s.point).dot(s.normal);
			if (sd < offset)
			{
				stations[i] += s.normal * (offset - sd + SC_CLEARANCE_EPS);
				adjusted = true;
			}
		}

		for (sz i = 0; i < seg_count; i++)
		{
			sz j = (i + 1) % m;
			Vec3d mid = (stations[i] + stations[j]) * 0.5;
			ScSurfaceHit s = sc_nearest_surface(&surf, mid);
			double sd = (mid - s.point).dot(s.normal);
			if (sd < offset)
			{
				Vec3d push = s.normal * (offset - sd + SC_CLEARANCE_EPS);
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
	ScSurface* surf,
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
		Vec3d n_tr = kmath::transport_normal(n_dirs[i - 1], tangents[i - 1], tangents[i]);

		ScSurfaceHit s = sc_nearest_surface(surf, centers[i]);
		Vec3d s_perp = s.normal - tangents[i] * tangents[i].dot(s.normal);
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
	ScSurface* surf,
	Vec3d* center,
	Vec3d n_dir,
	Vec3d b_dir,
	double hw,
	double req_dist) @local
{
	bool moved = false;
	double[3] wing_off = { 0.0, hw, -hw };

	ScSurfaceHit c_hit = sc_nearest_surface(surf, *center);
	Vec3d outward_ref = c_hit.normal.dot(n_dir) > 0.1 ? c_hit.normal : n_dir;

	foreach (off : wing_off)
	{
		Vec3d pt = *center + b_dir * off;
		ScSurfaceHit s = sc_nearest_surface(surf, pt);
		double sd = (pt - s.point).dot(s.normal);
		if (sd < req_dist)
		{
			Vec3d push_n = s.normal.dot(outward_ref) > 0.1 ? s.normal : outward_ref;
			double denom = math::max(push_n.dot(s.normal), 0.35);
			*center += push_n * ((req_dist - sd) / denom + SC_CLEARANCE_EPS);
			moved = true;
		}
	}

	return moved;
}

// Trace initial smooth drape arc with scalp flare, tangential surface gliding, and distal curl.
fn void sc_trace_hair_spine(
	ScSurface* surf,
	HairLockParams p,
	Vec3d p_surf,
	Vec3d n_root,
	Vec3d d_tip,
	double embed,
	double[] hts,
	Vec3d[] centers) @local
{
	double seg_len = p.len / (double)p.segs;
	sz n_st = centers.len;
	centers[0] = p_surf - n_root * embed;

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
		Vec3d dir = d_tip;
		if (t < 0.35)
		{
			double blend = kmath::smoothstep_d(0.0, 0.35, t);
			dir = kmath::vec3d_safe_norm(t_launch * (1.0 - blend) + d_tip * blend);
		}
		if (t > 0.25 && math::abs(p.curl) > 1e-9)
		{
			double u = (t - 0.25) / 0.75;
			// Positive curl bends toward -N_root (inward); negative curl flips toward +N_root (outward).
			double angle = -p.curl * 1.15 * math::pow(u, 1.5);
			dir = kmath::vec3d_safe_norm(sc_rotate_around_axis(dir, curl_axis, angle));
		}

		// Deflect inward-aiming segments tangentially around the scalp/body rather than diving through it.
		ScSurfaceHit cur_hit = sc_nearest_surface(surf, cursor);
		double cur_sd = (cursor - cur_hit.point).dot(cur_hit.normal);
		double glide_zone = p.clearance + hts[i] + math::max(p.flare_out, 0.0) + seg_len;
		if (cur_sd < glide_zone && dir.dot(cur_hit.normal) < 0.0)
		{
			Vec3d slid = dir - cur_hit.normal * dir.dot(cur_hit.normal);
			if (slid.dot(slid) > 1e-12) dir = kmath::vec3d_safe_norm(slid);
		}
		if (dir.dot(dir) <= 0.5) dir = d_tan;

		double step_len = i == 1 ? math::max(seg_len, embed + p.clearance + hts[1]) : seg_len;
		cursor += dir * step_len;
		ScSurfaceHit nxt_hit = sc_nearest_surface(surf, cursor);
		double nxt_sd = (cursor - nxt_hit.point).dot(nxt_hit.normal);
		double min_sd = p.clearance + hts[i];
		if (nxt_sd < min_sd) cursor += nxt_hit.normal * (min_sd - nxt_sd + SC_CLEARANCE_EPS);
		centers[i] = cursor;
	}
}

// Relax spine with BVH collision push-out, interior smoothing, and arc-length enforcement.
fn void sc_relax_hair_spine(
	ScSurface* surf,
	HairLockParams p,
	Vec3d n_root,
	Vec3d d_tip,
	double embed,
	double[] hws,
	double[] hts,
	Vec3d[] centers,
	Vec3d[] tangents,
	Vec3d[] n_dirs,
	Vec3d[] b_dirs) @local
{
	double seg_len = p.len / (double)p.segs;
	sz n_st = centers.len;
	Vec3d[] smooth_buf = alloc::new_array(tmem, Vec3d, n_st);

	for (int pass = 0; pass < 4; pass++)
	{
		sc_build_hair_frames(surf, centers, n_root, d_tip, tangents, n_dirs, b_dirs);

		for (sz i = 1; i < n_st; i++)
		{
			(void)sc_push_station_clearance(surf, &centers[i], n_dirs[i], b_dirs[i], hws[i], p.clearance + hts[i]);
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
		sc_build_hair_frames(surf, centers, n_root, d_tip, tangents, n_dirs, b_dirs);
		bool any_moved = false;
		for (sz i = 1; i < n_st; i++)
		{
			if (sc_push_station_clearance(surf, &centers[i], n_dirs[i], b_dirs[i], hws[i], p.clearance + hts[i]))
			{
				any_moved = true;
			}
		}
		if (!any_moved) break;
	}
	sc_build_hair_frames(surf, centers, n_root, d_tip, tangents, n_dirs, b_dirs);
}

// Emit the watertight 6-vertex anime cross-section mesh from relaxed spine stations and frames.
fn PolyMesh? sc_emit_hair_blade(
	ScSurface* surf,
	HairLockParams p,
	double embed,
	Vec3d[] centers,
	Vec3d[] n_dirs,
	Vec3d[] b_dirs,
	double[] hws,
	double[] hts,
	Allocator allocator) @local
{
	sz n_st = centers.len;
	bool sharp_apex = p.taper >= 0.99;
	sz ring_count = sharp_apex ? (n_st - 1) : n_st;

	PolyMesh out;
	out.init(allocator);
	defer catch out.free();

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
				ScSurfaceHit s = sc_nearest_surface(surf, v);
				double sd = (v - s.point).dot(s.normal);
				if (sd > 0.0) v = s.point - s.normal * (0.15 * embed);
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

	double vol = out.signed_volume();
	if (math::abs(vol * 6.0) <= 1e-18) return INVALID_SURFACE_CURVE_ARGS~;
	if (vol < 0.0) out.flip_winding();

	return out;
}

fn PolyMesh? sc_build_single_hair_lock(
	ScSurface* surf,
	HairLockParams p,
	Allocator allocator) @local
{
	ScSurfaceHit root_hit = sc_nearest_surface(surf, p.root);
	Vec3d d_tip = kmath::vec3d_safe_norm(p.tip_dir);
	double embed = math::min(0.0035, p.thick * 0.45);
	sz n_st = (sz)p.segs + 1;

	Vec3d[] centers = alloc::new_array(tmem, Vec3d, n_st);
	Vec3d[] tangents = alloc::new_array(tmem, Vec3d, n_st);
	Vec3d[] n_dirs = alloc::new_array(tmem, Vec3d, n_st);
	Vec3d[] b_dirs = alloc::new_array(tmem, Vec3d, n_st);
	double[] hws = alloc::new_array(tmem, double, n_st);
	double[] hts = alloc::new_array(tmem, double, n_st);
	for (sz i = 0; i < n_st; i++) sc_hair_profile_dims(p, i, embed, &hws[i], &hts[i]);

	sc_trace_hair_spine(surf, p, root_hit.point, root_hit.normal, d_tip, embed, hts, centers);
	sc_relax_hair_spine(surf, p, root_hit.normal, d_tip, embed, hws, hts, centers, tangents, n_dirs, b_dirs);
	return sc_emit_hair_blade(surf, p, embed, centers, n_dirs, b_dirs, hws, hts, allocator);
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

	ScSurface surf = sc_build_surface(target)!;
	PolyMesh out = sc_build_single_hair_lock(&surf, params, allocator)!;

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
