<*
 Mesh-to-volume voxel remeshing (`op_voxel_remesh`) for `PolyMesh`.

 Converts any closed or overlapping union of polygon meshes (e.g. overlapping muscle
 spheres, capsules, or sculpted shells) into a single watertight, uniform-density
 2-manifold triangle mesh via BVH closest-point distance, fast dipole-accelerated
 generalized winding number (`W(p) >= 0.5`), narrow-band Kuhn 6-tetrahedra Marching
 Tetrahedra, optional Taubin smoothing, and guarded surface projection.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import std::sort;
import kiln::kmath;

<* Errors returned by `op_voxel_remesh`. *>
excuse INVALID_REMESH_ARGS, REMESH_EMPTY_SURFACE, REMESH_LIMIT_EXCEEDED;

<* Minimum supported grid resolution along the longest bounding axis. *>
const int MIN_REMESH_RESOLUTION = 8;

<* Default grid resolution along the longest bounding axis when `voxel_size <= 0`. *>
const int DEFAULT_REMESH_RESOLUTION = 48;

<* Maximum supported grid resolution along the longest bounding axis. *>
const int MAX_REMESH_RESOLUTION = 256;

<* Maximum bounding-grid cells permitted when clamping tiny `voxel_size` (`192^3`). *>
const sz MAX_REMESH_VOXELS = 192 * 192 * 192;

<* Maximum active narrow-band cells permitted during block-sparse extraction. *>
const sz MAX_REMESH_ACTIVE_VOXELS = 4_000_000;

<* Safety cap on emitted triangles during remeshing. *>
const sz MAX_REMESH_TRIS = 4_000_000;

<* Maximum post-extraction Taubin smoothing iterations permitted by `op_voxel_remesh`. *>
const int MAX_REMESH_SMOOTH_ITERS = 32;

<* Maximum post-extraction relaxation + projection passes permitted by `op_voxel_remesh`. *>
const int MAX_REMESH_PROJECT_ITERS = 16;

<*
 Options controlling voxel resolution, smoothing, surface projection, X-symmetry,
 dilation/erosion offset, shading crease angle, and material for `op_voxel_remesh`.
*>
struct VoxelRemeshOptions
{
	<* Target voxel cell size in meters (`<= 0` computes `longest_aabb_extent / resolution`; clamped against grid budget). *>
	double voxel_size;
	<* Grid cells along the longest axis when `voxel_size <= 0` (`8..256`, `0` defaults to `48`). *>
	int resolution;
	<* Volume-preserving Taubin smoothing iterations on extracted surface (`0..32`, default `2`). *>
	int smooth_iters;
	<* Guarded tangential relaxation + closest-point projection passes onto input triangles (`0..16`, default `2`). *>
	int project_iters;
	<* Symmetrize the sampled SDF field via `x = abs(x)` before extraction. *>
	bool mirror_x;
	<* Optional surface dilation (`> 0`) or erosion (`< 0`) offset in meters (default `0.0`). *>
	double iso_offset;
	<* Smooth shading crease threshold in degrees stored on output `PolyMesh` (`0` defaults to `60.0`). *>
	float smooth_angle_deg;
	<* Output face material slot (`0` inherits dominant input material; `> 0` forces that material). *>
	MatId material;
}

<* Default voxel remesh options (`resolution = 48`, `smooth_iters = 2`, `project_iters = 2`, `smooth_angle_deg = 60`). *>
const VoxelRemeshOptions DEFAULT_VOXEL_REMESH_OPTIONS = {
	.voxel_size = 0.0,
	.resolution = DEFAULT_REMESH_RESOLUTION,
	.smooth_iters = 2,
	.project_iters = 2,
	.mirror_x = false,
	.iso_offset = 0.0,
	.smooth_angle_deg = 60.0f,
	.material = 0,
};

<*
 Return `VoxelRemeshOptions` pre-populated with default remeshing settings.

 @return "Default voxel remesh options"
*>
fn VoxelRemeshOptions default_voxel_remesh_options() => DEFAULT_VOXEL_REMESH_OPTIONS;

const sz REMESH_BVH_LEAF_MAX @local = 4;
const int REMESH_MACRO_BLOCK @local = 16;
const int REMESH_CACHE_X_MASK @local = 31;
const int REMESH_CACHE_Y_MASK @local = 31;
const int REMESH_CACHE_Z_MASK @local = 15;
const sz REMESH_CACHE_SIZE @local = 32 * 32 * 16;

// Kuhn 6-tetrahedra decomposition of unit cube corners `dx | (dy << 1) | (dz << 2)`.
const char[4][6] REMESH_KUHN_TETS @local = {
	{ 0, 1, 3, 7 },
	{ 0, 1, 7, 5 },
	{ 0, 2, 7, 3 },
	{ 0, 2, 6, 7 },
	{ 0, 4, 5, 7 },
	{ 0, 4, 7, 6 },
};

const char[2][6] REMESH_TET_EDGE_CORNERS @local = {
	{ 0, 1 },
	{ 0, 2 },
	{ 0, 3 },
	{ 1, 2 },
	{ 1, 3 },
	{ 2, 3 },
};

const char[16] REMESH_TET_TRI_COUNT @local = {
	0, 1, 1, 2, 1, 2, 2, 1,
	1, 2, 2, 1, 2, 1, 1, 0,
};

const char[6][16] REMESH_TET_TRI_EDGES @local = {
	{ 0, 0, 0, 0, 0, 0 },
	{ 0, 1, 2, 0, 0, 0 },
	{ 0, 4, 3, 0, 0, 0 },
	{ 1, 2, 4, 1, 4, 3 },
	{ 1, 3, 5, 0, 0, 0 },
	{ 0, 3, 5, 0, 5, 2 },
	{ 0, 4, 5, 0, 5, 1 },
	{ 2, 4, 5, 0, 0, 0 },
	{ 2, 5, 4, 0, 0, 0 },
	{ 0, 5, 4, 0, 1, 5 },
	{ 0, 5, 3, 0, 2, 5 },
	{ 1, 5, 3, 0, 0, 0 },
	{ 1, 4, 2, 1, 3, 4 },
	{ 0, 3, 4, 0, 0, 0 },
	{ 0, 2, 1, 0, 0, 0 },
	{ 0, 0, 0, 0, 0, 0 },
};

struct RemeshTri @local
{
	Vec3d p0;
	Vec3d p1;
	Vec3d p2;
	Vec3d area_vec;
	Vec3d face_n;
	Vec3d centroid;
	double area;
	Aabb3d box;
}

struct RemeshBvhNode @local
{
	Aabb3d box;
	Vec3d center;
	Vec3d area_normal;
	double radius;
	sz left;
	sz right;
	sz start;
	sz count;
}

struct RemeshCornerSlot @local
{
	uint cid_plus_one;
	double d;
}

struct RemeshGridContext @local
{
	RemeshTri[] tris;
	RemeshBvhNode[] nodes;
	sz[] order;
	Vec3d origin;
	double h;
	double iso;
	double t_min;
	int stride_y;
	int stride_z;
	bool mirror_x;
	MatId material;
}

fn double remesh_point_aabb_dist_sq(Vec3d p, Aabb3d box) @local @inline
{
	double dx = p.x < box.min.x ? box.min.x - p.x : (p.x > box.max.x ? p.x - box.max.x : 0.0);
	double dy = p.y < box.min.y ? box.min.y - p.y : (p.y > box.max.y ? p.y - box.max.y : 0.0);
	double dz = p.z < box.min.z ? box.min.z - p.z : (p.z > box.max.z ? p.z - box.max.z : 0.0);
	return dx * dx + dy * dy + dz * dz;
}

fn Vec3d remesh_closest_point_tri(Vec3d p, Vec3d a, Vec3d b, Vec3d c) @local
{
	Vec3d ab = b - a;
	Vec3d ac = c - a;
	Vec3d ap = p - a;
	double d1 = ab.dot(ap);
	double d2 = ac.dot(ap);
	if (d1 <= 0.0 && d2 <= 0.0) return a;

	Vec3d bp = p - b;
	double d3 = ab.dot(bp);
	double d4 = ac.dot(bp);
	if (d3 >= 0.0 && d4 <= d3) return b;

	double vc = d1 * d4 - d3 * d2;
	if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0)
	{
		return a + ab * (d1 / (d1 - d3));
	}

	Vec3d cp = p - c;
	double d5 = ab.dot(cp);
	double d6 = ac.dot(cp);
	if (d6 >= 0.0 && d5 <= d6) return c;

	double vb = d5 * d2 - d1 * d6;
	if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0)
	{
		return a + ac * (d2 / (d2 - d6));
	}

	double va = d3 * d6 - d5 * d4;
	if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0)
	{
		double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
		return b + (c - b) * w;
	}

	double sum = va + vb + vc;
	if (sum <= 1e-30) return (a + b + c) * (1.0 / 3.0);
	double denom = 1.0 / sum;
	double v = vb * denom;
	double w = vc * denom;
	return a + ab * v + ac * w;
}

fn sz remesh_bvh_build_node(
	List {RemeshBvhNode}* nodes,
	RemeshTri[] tris,
	sz[] order,
	sz start,
	sz count,
	int depth) @local
{
	Aabb3d box;
	Aabb3d cbox;
	Vec3d area_sum_pos = { 0.0, 0.0, 0.0 };
	Vec3d area_norm = { 0.0, 0.0, 0.0 };
	double total_area = 0.0;

	for (sz i = 0; i < count; i++)
	{
		RemeshTri* t = &tris[order[start + i]];
		box.merge(t.box);
		cbox.expand(t.centroid);
		area_sum_pos += t.centroid * t.area;
		area_norm += t.area_vec;
		total_area += t.area;
	}

	Vec3d center = total_area > 1e-24 ? (area_sum_pos / total_area) : box.center();
	double max_r2 = 0.0;
	for (sz i = 0; i < count; i++)
	{
		RemeshTri* t = &tris[order[start + i]];
		Vec3d[3] pts = { t.p0, t.p1, t.p2 };
		foreach (pt : pts)
		{
			double d2 = (pt - center).dot(pt - center);
			if (d2 > max_r2) max_r2 = d2;
		}
	}

	sz idx = nodes.len();
	nodes.push({
		.box = box,
		.center = center,
		.area_normal = area_norm,
		.radius = math::sqrt(max_r2),
		.left = -1,
		.right = -1,
		.start = start,
		.count = count,
	});
	if (count <= REMESH_BVH_LEAF_MAX || depth >= 60) return idx;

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

	sz left = remesh_bvh_build_node(nodes, tris, order, start, left_count, depth + 1);
	sz right = remesh_bvh_build_node(nodes, tris, order, start + left_count, count - left_count, depth + 1);

	RemeshBvhNode* node = nodes.get_ref(idx);
	node.left = left;
	node.right = right;
	node.count = 0;
	return idx;
}

// Compute squared distance to the closest triangle (bounded above by `limit_sq`), optionally returning
// the closest point `out_pt` and triangle outward normal `out_norm`.
fn double remesh_nearest_tri_sq(
	Vec3d p,
	double limit_sq,
	RemeshTri[] tris,
	RemeshBvhNode[] bvh,
	sz[] order,
	Vec3d* out_pt,
	Vec3d* out_norm) @local
{
	double best_d2 = limit_sq;
	Vec3d best_pt = p;
	Vec3d best_norm = { 0.0, 1.0, 0.0 };

	sz[128] stack;
	sz sp = 0;
	stack[sp++] = 0;

	while (sp > 0)
	{
		RemeshBvhNode node = bvh[stack[--sp]];
		if (remesh_point_aabb_dist_sq(p, node.box) > best_d2) continue;

		if (node.count > 0)
		{
			for (sz i = 0; i < node.count; i++)
			{
				RemeshTri* tri = &tris[order[node.start + i]];
				if (remesh_point_aabb_dist_sq(p, tri.box) > best_d2) continue;
				Vec3d q = remesh_closest_point_tri(p, tri.p0, tri.p1, tri.p2);
				double d2 = (p - q).dot(p - q);
				if (d2 < best_d2)
				{
					best_d2 = d2;
					best_pt = q;
					best_norm = tri.face_n;
				}
			}
			continue;
		}

		double dl = remesh_point_aabb_dist_sq(p, bvh[node.left].box);
		double dr = remesh_point_aabb_dist_sq(p, bvh[node.right].box);
		if (sp + 2 <= 128)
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

	if (out_pt != null) *out_pt = best_pt;
	if (out_norm != null) *out_norm = best_norm;
	return best_d2;
}

// Fast dipole-accelerated generalized winding number `W(p)` using Van Oosterom & Strackee solid angles.
// `W(p) >= 0.5` inside any union of outward-oriented closed solids (even where primitives overlap) and `~0` outside.
fn double remesh_winding_number(
	Vec3d p,
	RemeshTri[] tris,
	RemeshBvhNode[] bvh,
	sz[] order,
	double beta) @local
{
	double beta_sq = beta * beta;
	double sum_omega = 0.0;

	sz[128] stack;
	sz sp = 0;
	stack[sp++] = 0;

	while (sp > 0)
	{
		RemeshBvhNode node = bvh[stack[--sp]];
		if (node.count > 0)
		{
			for (sz i = 0; i < node.count; i++)
			{
				RemeshTri* tri = &tris[order[node.start + i]];
				Vec3d a = tri.p0 - p;
				Vec3d b = tri.p1 - p;
				Vec3d c = tri.p2 - p;
				double la = math::sqrt(a.dot(a));
				double lb = math::sqrt(b.dot(b));
				double lc = math::sqrt(c.dot(c));
				if (la <= 1e-12 || lb <= 1e-12 || lc <= 1e-12) continue;
				double det = a.dot(b.cross(c));
				if (math::abs(det) <= 1e-14 * la * lb * lc) continue;
				double denom = la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb;
				sum_omega += 2.0 * math::atan2(det, denom);
			}
			continue;
		}

		Vec3d r = node.center - p;
		double dist_sq = r.dot(r);
		if (node.radius > 0.0 && dist_sq > beta_sq * node.radius * node.radius)
		{
			double dist = math::sqrt(dist_sq);
			sum_omega += r.dot(node.area_normal) / (dist_sq * dist);
			continue;
		}

		if (sp + 2 <= 128)
		{
			stack[sp++] = node.right;
			stack[sp++] = node.left;
		}
	}

	return sum_omega / (4.0 * math::PI);
}

fn bool remesh_ray_hits_aabb(Vec3d orig, Vec3d inv_dir, Aabb3d box) @local @inline
{
	double tmin = 0.0;
	double tmax = double::max;
	double pad = 1e-9;

	for (int k = 0; k < 3; k++)
	{
		double t0 = ((box.min[k] - pad) - orig[k]) * inv_dir[k];
		double t1 = ((box.max[k] + pad) - orig[k]) * inv_dir[k];
		if (t0 > t1)
		{
			double tmp = t0;
			t0 = t1;
			t1 = tmp;
		}
		if (t0 > tmin) tmin = t0;
		if (t1 < tmax) tmax = t1;
		if (tmin > tmax) return false;
	}
	return tmax >= 0.0;
}

// Signed net crossings (`exit - entry`) along a single ray: `+1` per outward exit, `-1` per entry.
// Returns `net > 0` strictly inside any union of closed outward-oriented shells, `0` outside.
fn int remesh_ray_net_crossings(
	Vec3d orig,
	Vec3d dir,
	RemeshTri[] tris,
	RemeshBvhNode[] bvh,
	sz[] order) @local
{
	Vec3d inv_dir = { 1.0 / dir.x, 1.0 / dir.y, 1.0 / dir.z };
	if (!remesh_ray_hits_aabb(orig, inv_dir, bvh[0].box)) return 0;

	sz[128] stack;
	sz sp = 0;
	stack[sp++] = 0;
	int net = 0;

	while (sp > 0)
	{
		RemeshBvhNode node = bvh[stack[--sp]];
		if (!remesh_ray_hits_aabb(orig, inv_dir, node.box)) continue;

		if (node.count > 0)
		{
			for (sz i = 0; i < node.count; i++)
			{
				RemeshTri* tri = &tris[order[node.start + i]];
				if (!remesh_ray_hits_aabb(orig, inv_dir, tri.box)) continue;

				Vec3d e1 = tri.p1 - tri.p0;
				Vec3d e2 = tri.p2 - tri.p0;
				Vec3d pvec = dir.cross(e2);
				double det = e1.dot(pvec);
				if (math::abs(det) <= 1e-12) continue;

				double inv_det = 1.0 / det;
				Vec3d tvec = orig - tri.p0;
				double u = tvec.dot(pvec) * inv_det;
				if (u < 0.0 || u > 1.0) continue;

				Vec3d qvec = tvec.cross(e1);
				double v = dir.dot(qvec) * inv_det;
				if (v < 0.0 || u + v > 1.0) continue;

				double t = e2.dot(qvec) * inv_det;
				if (t > 1e-9)
				{
					net += dir.dot(tri.face_n) > 0.0 ? 1 : -1;
				}
			}
			continue;
		}

		if (sp + 2 <= 128)
		{
			stack[sp++] = node.right;
			stack[sp++] = node.left;
		}
	}

	return net;
}

fn bool remesh_point_is_inside(
	Vec3d q,
	RemeshTri[] tris,
	RemeshBvhNode[] bvh,
	sz[] order) @local
{
	Vec3d[3] dirs = {
		{  0.8191520442889918,  0.4321174819201431,  0.3771933910421872 },
		{ -0.3917234810294181,  0.8245192038147123, -0.4083412904182735 },
		{  0.3141592653589793, -0.4472135954999579,  0.8374511092837412 },
	};
	int inside_votes = 0;
	foreach (dir : dirs)
	{
		if (remesh_ray_net_crossings(q, dir, tris, bvh, order) > 0) inside_votes++;
	}
	if (inside_votes == 3) return true;
	if (inside_votes == 0) return false;

	double w = remesh_winding_number(q, tris, bvh, order, 2.2);
	if (w > 0.35 && w < 0.65)
	{
		w = remesh_winding_number(q, tris, bvh, order, 1e6);
	}
	return w >= 0.5;
}

fn bool remesh_nearest_exposed_tri(
	Vec3d p,
	double probe_eps,
	RemeshTri[] tris,
	RemeshBvhNode[] bvh,
	sz[] order,
	Vec3d* out_pt,
	Vec3d* out_norm) @local
{
	double best_d2 = double::max;
	Vec3d best_pt = p;
	Vec3d best_norm = { 0.0, 1.0, 0.0 };
	bool found = false;

	sz[128] stack;
	sz sp = 0;
	stack[sp++] = 0;

	while (sp > 0)
	{
		RemeshBvhNode node = bvh[stack[--sp]];
		if (remesh_point_aabb_dist_sq(p, node.box) > best_d2) continue;

		if (node.count > 0)
		{
			for (sz i = 0; i < node.count; i++)
			{
				RemeshTri* tri = &tris[order[node.start + i]];
				if (remesh_point_aabb_dist_sq(p, tri.box) > best_d2) continue;
				Vec3d q = remesh_closest_point_tri(p, tri.p0, tri.p1, tri.p2);
				double d2 = (p - q).dot(p - q);
				if (d2 < best_d2)
				{
					// Skip points lying on buried internal walls of overlapping primitives.
					if (remesh_point_is_inside(q + tri.face_n * probe_eps, tris, bvh, order)) continue;
					best_d2 = d2;
					best_pt = q;
					best_norm = tri.face_n;
					found = true;
				}
			}
			continue;
		}

		double dl = remesh_point_aabb_dist_sq(p, bvh[node.left].box);
		double dr = remesh_point_aabb_dist_sq(p, bvh[node.right].box);
		if (sp + 2 <= 128)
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

	if (!found) return false;
	*out_pt = best_pt;
	*out_norm = best_norm;
	return true;
}

fn double remesh_eval_sdf(RemeshGridContext* ctx, Vec3d pt) @local
{
	Vec3d q = ctx.mirror_x ? (Vec3d){ math::abs(pt.x), pt.y, pt.z } : pt;
	double d2 = remesh_nearest_tri_sq(q, double::max, ctx.tris, ctx.nodes, ctx.order, null, null);
	if (d2 <= 1e-20) return 0.0;
	double u = math::sqrt(d2);

	if (u > 1e-7)
	{
		return remesh_point_is_inside(q, ctx.tris, ctx.nodes, ctx.order) ? -u : u;
	}

	double w = remesh_winding_number(q, ctx.tris, ctx.nodes, ctx.order, 2.2);
	if (w > 0.35 && w < 0.65)
	{
		w = remesh_winding_number(q, ctx.tris, ctx.nodes, ctx.order, 1e6);
	}
	return w >= 0.5 ? -u : u;
}

fn double remesh_corner_eval(
	RemeshGridContext* ctx,
	RemeshCornerSlot[] cache,
	int gx, int gy, int gz,
	uint cid) @local @inline
{
	int slot = (gx & REMESH_CACHE_X_MASK)
		| ((gy & REMESH_CACHE_Y_MASK) << 5)
		| ((gz & REMESH_CACHE_Z_MASK) << 10);
	RemeshCornerSlot* entry = &cache[slot];
	uint tag = cid + 1;
	if (entry.cid_plus_one == tag) return entry.d;
	Vec3d pt = {
		ctx.origin.x + (double)gx * ctx.h,
		ctx.origin.y + (double)gy * ctx.h,
		ctx.origin.z + (double)gz * ctx.h,
	};
	double dv = remesh_eval_sdf(ctx, pt);
	entry.cid_plus_one = tag;
	entry.d = dv;
	return dv;
}

fn bool remesh_block_can_cull(RemeshGridContext* ctx, int x0, int y0, int z0, int x1, int y1, int z1) @local @inline
{
	Vec3d blk_center = {
		ctx.origin.x + (double)(x0 + x1) * 0.5 * ctx.h,
		ctx.origin.y + (double)(y0 + y1) * 0.5 * ctx.h,
		ctx.origin.z + (double)(z0 + z1) * 0.5 * ctx.h,
	};
	if (ctx.mirror_x) blk_center.x = math::abs(blk_center.x);
	double bdx = (double)(x1 - x0) * ctx.h;
	double bdy = (double)(y1 - y0) * ctx.h;
	double bdz = (double)(z1 - z0) * ctx.h;
	double half_diag = 0.5 * math::sqrt(bdx * bdx + bdy * bdy + bdz * bdz);
	double cull_r = half_diag + math::abs(ctx.iso) + ctx.h * 0.25 + 1e-6;
	double cull_sq = cull_r * cull_r;
	// If `blk_center` is farther than `cull_r` from every triangle, `|d(p)| > |iso|` everywhere in the block.
	double d2 = remesh_nearest_tri_sq(blk_center, cull_sq + 1e-9, ctx.tris, ctx.nodes, ctx.order, null, null);
	return d2 > cull_sq;
}

fn ulong remesh_pack_block_key(int bx, int by, int bz) @local @inline
{
	return ((ulong)(uint)bz << 32) | ((ulong)(uint)by << 16) | (ulong)(uint)bx;
}

fn void remesh_collect_active_blocks(
	RemeshGridContext* ctx,
	List {ulong}* out_blocks,
	int x0, int y0, int z0,
	int x1, int y1, int z1,
	int block_size) @local
{
	if (remesh_block_can_cull(ctx, x0, y0, z0, x1, y1, z1)) return;

	int sx = x1 - x0;
	int sy = y1 - y0;
	int sz_c = z1 - z0;
	while (block_size > 4)
	{
		int half = block_size / 2;
		if (sx > half || sy > half || sz_c > half) break;
		block_size = half;
	}

	if (block_size <= 4)
	{
		out_blocks.push(remesh_pack_block_key(x0, y0, z0));
		return;
	}

	int sub = block_size / 2;
	for (int bz = z0; bz < z1; bz += sub)
	{
		int bz1 = math::min(bz + sub, z1);
		for (int by = y0; by < y1; by += sub)
		{
			int by1 = math::min(by + sub, y1);
			for (int bx = x0; bx < x1; bx += sub)
			{
				int bx1 = math::min(bx + sub, x1);
				remesh_collect_active_blocks(ctx, out_blocks, bx, by, bz, bx1, by1, bz1, sub);
			}
		}
	}
}

fn ulong remesh_edge_key(uint c0, uint c1) @local @inline
{
	uint lo = c0 < c1 ? c0 : c1;
	uint hi = c0 < c1 ? c1 : c0;
	return ((ulong)lo << 32) | (ulong)hi;
}

fn uint remesh_get_or_add_edge_vert(
	PolyMesh* mesh,
	HashMap {ulong, uint}* edge_verts,
	uint c0, Vec3d p0, double d0,
	uint c1, Vec3d p1, double d1,
	double iso,
	double t_min) @local
{
	ulong key = remesh_edge_key(c0, c1);
	if (try existing = (*edge_verts)[key]) return existing;

	Vec3d a_p = p0;
	Vec3d b_p = p1;
	double a_d = d0;
	double b_d = d1;
	if (c1 < c0)
	{
		a_p = p1;
		b_p = p0;
		a_d = d1;
		b_d = d0;
	}

	double denom = b_d - a_d;
	double t = math::abs(denom) > 1e-18 ? (iso - a_d) / denom : 0.5;
	t = math::clamp(t, t_min, 1.0 - t_min);
	uint vid = mesh.add_vert(a_p + (b_p - a_p) * t);
	(*edge_verts)[key] = vid;
	return vid;
}

fn void? remesh_march_cell_tets(
	RemeshGridContext* ctx,
	PolyMesh* out,
	HashMap {ulong, uint}* edge_verts,
	Vec3d[8]* cp,
	double[8]* cd,
	uint[8]* cid) @local
{
	for (int ti = 0; ti < 6; ti++)
	{
		char[4] tc = REMESH_KUHN_TETS[ti];
		uint tmask = 0;
		for (int v = 0; v < 4; v++)
		{
			if ((*cd)[tc[v]] <= ctx.iso) tmask |= (1u << v);
		}
		int tri_n = (int)REMESH_TET_TRI_COUNT[tmask];
		if (tri_n == 0) continue;

		if (out.faces.len() + (sz)tri_n > MAX_REMESH_TRIS) return REMESH_LIMIT_EXCEEDED~;

		char[6] edges = REMESH_TET_TRI_EDGES[tmask];
		for (int k = 0; k < tri_n; k++)
		{
			uint[3] tri_v;
			for (int m = 0; m < 3; m++)
			{
				char e = edges[k * 3 + m];
				int c0 = tc[REMESH_TET_EDGE_CORNERS[e][0]];
				int c1 = tc[REMESH_TET_EDGE_CORNERS[e][1]];
				tri_v[m] = remesh_get_or_add_edge_vert(
					out, edge_verts,
					(*cid)[c0], (*cp)[c0], (*cd)[c0],
					(*cid)[c1], (*cp)[c1], (*cd)[c1],
					ctx.iso, ctx.t_min);
			}
			out.add_face(tri_v[..], ctx.material);
		}
	}
}

fn void remesh_eval_octant_corners(
	RemeshGridContext* ctx,
	RemeshCornerSlot[] cache,
	double[125]* block_d,
	char[125]* block_has,
	int bx, int by, int bz,
	int lx0, int lx1,
	int ly0, int ly1,
	int lz0, int lz1,
	int b_sy, int b_sz,
	bool* any_in,
	bool* any_out) @local
{
	for (int lz = lz0; lz <= lz1; lz++)
	{
		int gz = bz + lz;
		int gz_off = gz * ctx.stride_z;
		int bz_off = lz * b_sz;
		for (int ly = ly0; ly <= ly1; ly++)
		{
			int gy = by + ly;
			int gyz_off = gy * ctx.stride_y + gz_off;
			int byz_off = ly * b_sy + bz_off;
			for (int lx = lx0; lx <= lx1; lx++)
			{
				int bi = lx + byz_off;
				if ((*block_has)[bi] != 0) continue;
				int gx = bx + lx;
				uint cid = (uint)(gx + gyz_off);
				double dv = remesh_corner_eval(ctx, cache, gx, gy, gz, cid);
				(*block_d)[bi] = dv;
				(*block_has)[bi] = 1;
				if (dv <= ctx.iso) { *any_in = true; } else { *any_out = true; }
			}
		}
	}
}

fn void? remesh_march_block_4x4x4(
	RemeshGridContext* ctx,
	RemeshCornerSlot[] cache,
	PolyMesh* out,
	HashMap {ulong, uint}* edge_verts,
	sz* active_voxels,
	int bx, int by, int bz,
	int sx_c, int sy_c, int sz_c) @local
{
	uint oct_mask = 0xFF;
	if (sx_c > 2 || sy_c > 2 || sz_c > 2)
	{
		oct_mask = 0;
		for (int oz = 0; oz < 2; oz++)
		{
			int z0 = bz + oz * 2;
			if (z0 >= bz + sz_c) continue;
			int z1 = math::min(z0 + 2, bz + sz_c);
			for (int oy = 0; oy < 2; oy++)
			{
				int y0 = by + oy * 2;
				if (y0 >= by + sy_c) continue;
				int y1 = math::min(y0 + 2, by + sy_c);
				for (int ox = 0; ox < 2; ox++)
				{
					int x0 = bx + ox * 2;
					if (x0 >= bx + sx_c) continue;
					int x1 = math::min(x0 + 2, bx + sx_c);
					if (!remesh_block_can_cull(ctx, x0, y0, z0, x1, y1, z1))
					{
						oct_mask |= (1u << (ox | (oy << 1) | (oz << 2)));
						*active_voxels += (sz)(x1 - x0) * (sz)(y1 - y0) * (sz)(z1 - z0);
					}
				}
			}
		}
		if (oct_mask == 0) return;
	}
	else
	{
		*active_voxels += (sz)sx_c * (sz)sy_c * (sz)sz_c;
	}
	if (*active_voxels > MAX_REMESH_ACTIVE_VOXELS) return REMESH_LIMIT_EXCEEDED~;

	int cx_n = sx_c + 1;
	int cy_n = sy_c + 1;
	int b_sy = cx_n;
	int b_sz = cx_n * cy_n;

	double[125] block_d @noinit;
	char[125] block_has;
	bool any_in = false;
	bool any_out = false;

	for (int oz = 0; oz < 2; oz++)
	{
		int lz0 = oz * 2;
		if (lz0 >= sz_c) continue;
		int lz1 = math::min(lz0 + 2, sz_c);
		for (int oy = 0; oy < 2; oy++)
		{
			int ly0 = oy * 2;
			if (ly0 >= sy_c) continue;
			int ly1 = math::min(ly0 + 2, sy_c);
			for (int ox = 0; ox < 2; ox++)
			{
				int lx0 = ox * 2;
				if (lx0 >= sx_c) continue;
				if ((oct_mask & (1u << (ox | (oy << 1) | (oz << 2)))) == 0) continue;
				int lx1 = math::min(lx0 + 2, sx_c);
				remesh_eval_octant_corners(
					ctx, cache, &block_d, &block_has,
					bx, by, bz, lx0, lx1, ly0, ly1, lz0, lz1, b_sy, b_sz, &any_in, &any_out);
			}
		}
	}

	if (!any_in || !any_out) return;

	for (int lz = 0; lz < sz_c; lz++)
	{
		int gz = bz + lz;
		double z0 = ctx.origin.z + (double)gz * ctx.h;
		double z1 = ctx.origin.z + (double)(gz + 1) * ctx.h;
		int oz_bit = lz >= 2 ? 4 : 0;
		for (int ly = 0; ly < sy_c; ly++)
		{
			int gy = by + ly;
			double y0 = ctx.origin.y + (double)gy * ctx.h;
			double y1 = ctx.origin.y + (double)(gy + 1) * ctx.h;
			int oyz_bit = oz_bit | (ly >= 2 ? 2 : 0);
			for (int lx = 0; lx < sx_c; lx++)
			{
				int oct_bit = oyz_bit | (lx >= 2 ? 1 : 0);
				if ((oct_mask & (1u << oct_bit)) == 0) continue;

				int base_b = lx + ly * b_sy + lz * b_sz;
				double[8] cd = {
					block_d[base_b],
					block_d[base_b + 1],
					block_d[base_b + b_sy],
					block_d[base_b + 1 + b_sy],
					block_d[base_b + b_sz],
					block_d[base_b + 1 + b_sz],
					block_d[base_b + b_sy + b_sz],
					block_d[base_b + 1 + b_sy + b_sz],
				};

				uint cell_mask = 0;
				for (int c = 0; c < 8; c++)
				{
					if (cd[c] <= ctx.iso) cell_mask |= (1u << c);
				}
				if (cell_mask == 0 || cell_mask == 255) continue;

				int gx = bx + lx;
				double x0 = ctx.origin.x + (double)gx * ctx.h;
				double x1 = ctx.origin.x + (double)(gx + 1) * ctx.h;
				Vec3d[8] cp = {
					{ x0, y0, z0 },
					{ x1, y0, z0 },
					{ x0, y1, z0 },
					{ x1, y1, z0 },
					{ x0, y0, z1 },
					{ x1, y0, z1 },
					{ x0, y1, z1 },
					{ x1, y1, z1 },
				};

				uint base_g = (uint)(gx + gy * ctx.stride_y + gz * ctx.stride_z);
				uint[8] cid = {
					base_g,
					base_g + 1,
					base_g + (uint)ctx.stride_y,
					base_g + 1 + (uint)ctx.stride_y,
					base_g + (uint)ctx.stride_z,
					base_g + 1 + (uint)ctx.stride_z,
					base_g + (uint)ctx.stride_y + (uint)ctx.stride_z,
					base_g + 1 + (uint)ctx.stride_y + (uint)ctx.stride_z,
				};

				remesh_march_cell_tets(ctx, out, edge_verts, &cp, &cd, &cid)!;
			}
		}
	}
}

fn bool remesh_vertex_move_is_safe(
	PolyMesh* mesh,
	uint vi,
	Vec3d cand,
	sz[] vert_tri_head,
	sz[] corner_next,
	sz[] corner_tri,
	double min_cos) @local
{
	if (!kmath::is_finite_vec3d(cand)) return false;

	Vec3d old_pos = mesh.verts[vi];
	sz cur = vert_tri_head[vi];
	while (cur >= 0)
	{
		sz fi = corner_tri[cur];
		sz base = mesh.faces[fi].start;
		uint i0 = mesh.face_verts[base];
		uint i1 = mesh.face_verts[base + 1];
		uint i2 = mesh.face_verts[base + 2];

		Vec3d o0 = i0 == vi ? old_pos : mesh.verts[i0];
		Vec3d o1 = i1 == vi ? old_pos : mesh.verts[i1];
		Vec3d o2 = i2 == vi ? old_pos : mesh.verts[i2];
		Vec3d old_cross = (o1 - o0).cross(o2 - o0);
		double old_len_sq = old_cross.dot(old_cross);
		if (old_len_sq <= 0.0) return false;
		double old_len = math::sqrt(old_len_sq);
		double old_area = 0.5 * old_len;

		Vec3d n0 = i0 == vi ? cand : mesh.verts[i0];
		Vec3d n1 = i1 == vi ? cand : mesh.verts[i1];
		Vec3d n2 = i2 == vi ? cand : mesh.verts[i2];
		Vec3d new_cross = (n1 - n0).cross(n2 - n0);
		double new_len_sq = new_cross.dot(new_cross);
		if (new_len_sq <= 0.0) return false;
		double new_len = math::sqrt(new_len_sq);
		double new_area = 0.5 * new_len;

		double area_floor = math::max(MIN_FACE_AREA * 2.0, old_area * 0.1);
		if (new_area <= area_floor) return false;

		double cos_angle = old_cross.dot(new_cross) / (old_len * new_len);
		if (cos_angle <= min_cos) return false;

		cur = corner_next[cur];
	}
	return true;
}

fn Vec3d remesh_target_point_for(
	RemeshGridContext* ctx,
	Vec3d p,
	Vec3d mesh_n,
	bool* out_valid) @local
{
	Vec3d p_eval = ctx.mirror_x ? (Vec3d){ math::abs(p.x), p.y, p.z } : p;
	double probe_eps = math::max(ctx.h * 0.002, 1e-6);
	Vec3d q_hit;
	Vec3d q_norm;
	(void)remesh_nearest_tri_sq(p_eval, double::max, ctx.tris, ctx.nodes, ctx.order, &q_hit, &q_norm);
	// Only run the expensive exposed-surface BVH filter if the fastest closest point hit a buried wall.
	if (remesh_point_is_inside(q_hit + q_norm * probe_eps, ctx.tris, ctx.nodes, ctx.order))
	{
		Vec3d exp_pt;
		Vec3d exp_norm;
		if (remesh_nearest_exposed_tri(p_eval, probe_eps, ctx.tris, ctx.nodes, ctx.order, &exp_pt, &exp_norm))
		{
			q_hit = exp_pt;
			q_norm = exp_norm;
		}
	}
	if (ctx.mirror_x && p.x < 0.0)
	{
		q_hit.x = -q_hit.x;
		q_norm.x = -q_norm.x;
	}
	// Reject snaps to opposite-facing walls across thin sheets.
	if (mesh_n.dot(mesh_n) > 0.5 && mesh_n.dot(q_norm) <= 0.1)
	{
		*out_valid = false;
		return p;
	}
	*out_valid = true;
	if (ctx.iso == 0.0) return q_hit;
	double sign_iso = ctx.iso > 0.0 ? 1.0 : -1.0;
	Vec3d rel = p - q_hit;
	double rel_sq = rel.dot(rel);
	Vec3d off_dir = (rel_sq > 1e-20 && rel.dot(q_norm) * sign_iso > 0.0)
		? (rel / math::sqrt(rel_sq))
		: (q_norm * sign_iso);
	return q_hit + off_dir * math::abs(ctx.iso);
}

fn void remesh_project_surface_verts(
	PolyMesh* mesh,
	RemeshGridContext* ctx,
	int iters) @local
{
	sz n_verts = mesh.verts.len();
	sz n_faces = mesh.faces.len();
	if (n_verts == 0 || n_faces == 0 || iters <= 0) return;

	Vec3d[] orig_pos = alloc::new_array(tmem, Vec3d, n_verts);
	orig_pos[..] = mesh.verts.array_view()[..];

	sz[] vert_tri_head = alloc::new_array(tmem, sz, n_verts);
	foreach (&hd : vert_tri_head) *hd = -1;
	sz[] corner_next = alloc::new_array(tmem, sz, mesh.face_verts.len());
	sz[] corner_tri = alloc::new_array(tmem, sz, mesh.face_verts.len());

	for (sz fi = 0; fi < n_faces; fi++)
	{
		Face f = mesh.faces[fi];
		for (sz k = 0; k < f.count; k++)
		{
			sz slot = f.start + k;
			uint vi = mesh.face_verts[slot];
			corner_next[slot] = vert_tri_head[vi];
			corner_tri[slot] = fi;
			vert_tri_head[vi] = slot;
		}
	}

	double max_disp = 0.45 * ctx.h;

	for (int iter = 0; iter < iters; iter++)
	{
		for (sz vi = 0; vi < n_verts; vi++)
		{
			sz cur = vert_tri_head[vi];
			if (cur < 0) continue;

			Vec3d p = mesh.verts[vi];
			Vec3d sum = { 0.0, 0.0, 0.0 };
			Vec3d norm_acc = { 0.0, 0.0, 0.0 };
			int count = 0;
			while (cur >= 0)
			{
				sz fi = corner_tri[cur];
				sz base = mesh.faces[fi].start;
				uint i0 = mesh.face_verts[base];
				uint i1 = mesh.face_verts[base + 1];
				uint i2 = mesh.face_verts[base + 2];
				norm_acc += (mesh.verts[i1] - mesh.verts[i0]).cross(mesh.verts[i2] - mesh.verts[i0]);
				for (sz k = 0; k < 3; k++)
				{
					uint u = mesh.face_verts[base + k];
					if (u != (uint)vi)
					{
						sum += mesh.verts[u];
						count++;
					}
				}
				cur = corner_next[cur];
			}

			Vec3d mesh_n = kmath::vec3d_safe_norm(norm_acc);
			Vec3d p_smooth = p;
			if (count > 0)
			{
				Vec3d avg = sum / (double)count;
				Vec3d lap = avg - p;
				Vec3d tang = mesh_n.dot(mesh_n) > 0.5 ? (lap - mesh_n * lap.dot(mesh_n)) : lap;
				p_smooth = p + tang * 0.25;
			}

			bool valid_target = false;
			Vec3d cand = remesh_target_point_for(ctx, p_smooth, mesh_n, &valid_target);
			if (!valid_target) cand = p_smooth;
			if (ctx.mirror_x && math::abs(orig_pos[vi].x) <= 1e-7) cand.x = 0.0;

			Vec3d from_orig = cand - orig_pos[vi];
			double orig_dist = math::sqrt(from_orig.dot(from_orig));
			if (orig_dist > max_disp) cand = orig_pos[vi] + from_orig * (max_disp / orig_dist);

			if (remesh_vertex_move_is_safe(mesh, (uint)vi, cand, vert_tri_head, corner_next, corner_tri, 0.3))
			{
				mesh.verts[vi] = cand;
				continue;
			}

			// Fallback: project raw `p` without tangential relax near sharp concave seams.
			bool raw_valid = false;
			Vec3d raw_cand = remesh_target_point_for(ctx, p, mesh_n, &raw_valid);
			if (!raw_valid) continue;
			if (ctx.mirror_x && math::abs(orig_pos[vi].x) <= 1e-7) raw_cand.x = 0.0;
			Vec3d d_orig = raw_cand - orig_pos[vi];
			double d_len = math::sqrt(d_orig.dot(d_orig));
			if (d_len > max_disp) raw_cand = orig_pos[vi] + d_orig * (max_disp / d_len);
			if (remesh_vertex_move_is_safe(mesh, (uint)vi, raw_cand, vert_tri_head, corner_next, corner_tri, 0.3))
			{
				mesh.verts[vi] = raw_cand;
			}
		}
	}
}

fn MatId remesh_dominant_material(PolyMesh* src) @local
{
	if (src.faces.len() == 0) return 0;
	HashMap {MatId, double} areas;
	areas.tinit(16);
	for (sz fi = 0; fi < src.faces.len(); fi++)
	{
		MatId mat = src.faces[fi].material;
		double a = math::max(src.face_area(fi), 1e-12);
		areas[mat] = (areas[mat] ?? 0.0) + a;
	}
	MatId best_mat = 0;
	double best_area = -1.0;
	areas.@each(; MatId mat, double a)
	{
		if (a > best_area || (a == best_area && mat < best_mat))
		{
			best_area = a;
			best_mat = mat;
		}
	};
	return best_mat;
}

<*
 Convert `src` into a single watertight, uniform-density 2-manifold triangle mesh by
 sampling its signed distance field (exact BVH closest-point distance + generalized winding
 number `W(p) >= 0.5`) on a narrow-band grid and extracting via Marching Tetrahedra.

 Handles overlapping closed primitives and multi-shell assemblies (e.g. merged muscle
 spheres and capsules) cleanly, eliminating interior walls. When `opts.mirror_x` is true,
 evaluates the field symmetrically via `x = abs(x)`.

 @param [&in] src : "Source mesh or merged union of solid meshes"
 @param opts : "Voxel resolution, smoothing, projection, symmetry, offset, shading, and material options"
 @param [&inout] allocator : "Owner allocator for the returned mesh"
 @require src != null : "Source mesh must not be null"

 @return "Owned watertight triangulated `PolyMesh`"
 @return? INVALID_REMESH_ARGS, REMESH_EMPTY_SURFACE, REMESH_LIMIT_EXCEEDED
*>
fn PolyMesh? op_voxel_remesh(
	PolyMesh* src,
	VoxelRemeshOptions opts = DEFAULT_VOXEL_REMESH_OPTIONS,
	Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(opts.voxel_size)) return INVALID_REMESH_ARGS~;
	int res = opts.resolution == 0 ? DEFAULT_REMESH_RESOLUTION : opts.resolution;
	if (opts.voxel_size <= 0.0 && (res < MIN_REMESH_RESOLUTION || res > MAX_REMESH_RESOLUTION))
	{
		return INVALID_REMESH_ARGS~;
	}
	if (opts.smooth_iters < 0 || opts.smooth_iters > MAX_REMESH_SMOOTH_ITERS) return INVALID_REMESH_ARGS~;
	if (opts.project_iters < 0 || opts.project_iters > MAX_REMESH_PROJECT_ITERS) return INVALID_REMESH_ARGS~;
	if (!math::is_finite(opts.iso_offset)) return INVALID_REMESH_ARGS~;
	if (!math::is_finite(opts.smooth_angle_deg) || opts.smooth_angle_deg < 0.0f || opts.smooth_angle_deg > 180.0f)
	{
		return INVALID_REMESH_ARGS~;
	}

	if (src.verts.len() == 0 || src.faces.len() == 0) return REMESH_EMPTY_SURFACE~;

	sz max_face_tris = 0;
	foreach (f : src.faces)
	{
		if (f.count >= 3 && f.count - 2 > max_face_tris) max_face_tris = f.count - 2;
	}
	if (max_face_tris == 0) return REMESH_EMPTY_SURFACE~;

	sz[3][] face_tris = alloc::new_array(tmem, sz[3], max_face_tris);
	Vec3d[] s_verts = src.verts.array_view();

	List {RemeshTri} tris;
	tris.tinit(src.tri_count() + 8);
	Aabb3d src_box;

	for (sz fi = 0; fi < src.faces.len(); fi++)
	{
		uint[] loop = src.face_indices(fi);
		if (loop.len < 3) continue;
		sz n_tris = triangulate_face_corners(s_verts, loop, { 0, 0, 0 }, face_tris);
		for (sz ti = 0; ti < n_tris; ti++)
		{
			sz[3] idx = face_tris[ti];
			uint i0 = loop[idx[0]];
			uint i1 = loop[idx[1]];
			uint i2 = loop[idx[2]];
			if (i0 == i1 || i1 == i2 || i2 == i0) continue;

			Vec3d p0 = s_verts[i0];
			Vec3d p1 = s_verts[i1];
			Vec3d p2 = s_verts[i2];
			if (!kmath::is_finite_vec3d(p0) || !kmath::is_finite_vec3d(p1) || !kmath::is_finite_vec3d(p2))
			{
				return INVALID_REMESH_ARGS~;
			}
			Vec3d raw_cross = (p1 - p0).cross(p2 - p0);
			double area2 = math::sqrt(raw_cross.dot(raw_cross));
			if (area2 <= 1e-18) continue;

			Aabb3d box;
			box.expand(p0);
			box.expand(p1);
			box.expand(p2);
			src_box.merge(box);

			tris.push({
				.p0 = p0,
				.p1 = p1,
				.p2 = p2,
				.area_vec = raw_cross * 0.5,
				.face_n = raw_cross / area2,
				.centroid = (p0 + p1 + p2) * (1.0 / 3.0),
				.area = area2 * 0.5,
				.box = box,
			});
		}
	}

	if (tris.len() == 0 || !src_box.valid) return REMESH_EMPTY_SURFACE~;

	Vec3d bmin = src_box.min;
	Vec3d bmax = src_box.max;
	if (opts.mirror_x)
	{
		double ext_x = math::max(bmax.x, 0.0);
		if (ext_x <= 1e-12 && opts.iso_offset <= 0.0) return REMESH_EMPTY_SURFACE~;
		bmin.x = -ext_x;
		bmax.x = ext_x;
	}
	if (opts.iso_offset > 0.0)
	{
		Vec3d pad = { opts.iso_offset, opts.iso_offset, opts.iso_offset };
		bmin -= pad;
		bmax += pad;
	}

	Vec3d extent = bmax - bmin;
	double max_ext = math::max(extent.x, math::max(extent.y, extent.z));
	if (max_ext <= 1e-12) return REMESH_EMPTY_SURFACE~;

	double h = opts.voxel_size > 0.0 ? opts.voxel_size : (max_ext / (double)res);
	if (!math::is_finite(h) || h <= 0.0) return INVALID_REMESH_ARGS~;

	// Clamp tiny voxel_size against MAX_REMESH_RESOLUTION and MAX_REMESH_VOXELS so bad args never OOM.
	double min_h = max_ext / (double)MAX_REMESH_RESOLUTION;
	if (h < min_h) h = min_h;

	double cx = math::max(1.0, math::ceil(extent.x / h)) + 4.0;
	double cy = math::max(1.0, math::ceil(extent.y / h)) + 4.0;
	double cz = math::max(1.0, math::ceil(extent.z / h)) + 4.0;
	while (cx * cy * cz > (double)MAX_REMESH_VOXELS)
	{
		double ratio = (cx * cy * cz) / (double)MAX_REMESH_VOXELS;
		h *= math::pow(ratio, 1.0 / 3.0) * 1.02;
		cx = math::max(1.0, math::ceil(extent.x / h)) + 4.0;
		cy = math::max(1.0, math::ceil(extent.y / h)) + 4.0;
		cz = math::max(1.0, math::ceil(extent.z / h)) + 4.0;
	}

	int nx = (int)cx;
	int ny = (int)cy;
	int nz = (int)cz;
	if (opts.mirror_x && (nx % 2) != 0) nx++;

	Vec3d center = (bmin + bmax) * 0.5;
	Vec3d origin = center - (Vec3d){ (double)nx * 0.5 * h, (double)ny * 0.5 * h, (double)nz * 0.5 * h };

	sz[] order = alloc::new_array(tmem, sz, tris.len());
	for (sz i = 0; i < tris.len(); i++) order[i] = i;

	List {RemeshBvhNode} bvh;
	bvh.tinit(tris.len() * 2 + 2);
	(void)remesh_bvh_build_node(&bvh, tris.array_view(), order, 0, tris.len(), 0);

	MatId out_mat = opts.material != 0 ? opts.material : remesh_dominant_material(src);

	PolyMesh out;
	out.init(allocator);
	defer (catch err) out.free();

	out.smooth_shading = true;
	out.smooth_angle_deg = opts.smooth_angle_deg > 0.0f ? opts.smooth_angle_deg : 60.0f;
	out.pivot = src.pivot;
	out.collider = src.collider;
	out.extras.merge_from(&src.extras);

	RemeshGridContext ctx = {
		.tris = tris.array_view(),
		.nodes = bvh.array_view(),
		.order = order,
		.origin = origin,
		.h = h,
		.iso = opts.iso_offset,
		.t_min = math::clamp(math::max(1e-3, 2e-5 / h), 1e-3, 0.15),
		.stride_y = nx + 1,
		.stride_z = (nx + 1) * (ny + 1),
		.mirror_x = opts.mirror_x,
		.material = out_mat,
	};

	RemeshCornerSlot[] corner_cache = alloc::new_array(tmem, RemeshCornerSlot, REMESH_CACHE_SIZE);
	HashMap {ulong, uint} edge_verts;
	edge_verts.tinit((sz)(nx + ny + nz) * 64 + 256);

	List {ulong} slab_blocks;
	slab_blocks.tinit(256);

	sz active_voxels = 0;
	for (int mz = 0; mz < nz; mz += REMESH_MACRO_BLOCK)
	{
		int mz1 = math::min(mz + REMESH_MACRO_BLOCK, nz);
		slab_blocks.clear();
		for (int my = 0; my < ny; my += REMESH_MACRO_BLOCK)
		{
			int my1 = math::min(my + REMESH_MACRO_BLOCK, ny);
			for (int mx = 0; mx < nx; mx += REMESH_MACRO_BLOCK)
			{
				int mx1 = math::min(mx + REMESH_MACRO_BLOCK, nx);
				remesh_collect_active_blocks(&ctx, &slab_blocks, mx, my, mz, mx1, my1, mz1, REMESH_MACRO_BLOCK);
			}
		}
		if (slab_blocks.len() == 0) continue;
		sort::quicksort(slab_blocks.array_view());
		foreach (key : slab_blocks)
		{
			int bx = (int)(key & 0xFFFF);
			int by = (int)((key >> 16) & 0xFFFF);
			int bz = (int)((key >> 32) & 0xFFFF);
			int sx_c = math::min(4, nx - bx);
			int sy_c = math::min(4, ny - by);
			int sz_c = math::min(4, nz - bz);
			remesh_march_block_4x4x4(
				&ctx, corner_cache, &out, &edge_verts, &active_voxels,
				bx, by, bz, sx_c, sy_c, sz_c)!;
		}
	}

	if (out.faces.len() == 0) return REMESH_EMPTY_SURFACE~;

	if (opts.smooth_iters > 0)
	{
		SculptAdjacency adj_data = sculpt_build_adjacency(&out);
		bool[] is_x0 = alloc::new_array(tmem, bool, out.verts.len());
		if (opts.mirror_x)
		{
			for (sz vi = 0; vi < out.verts.len(); vi++)
			{
				if (math::abs(out.verts[vi].x) <= 1e-7) is_x0[vi] = true;
			}
		}
		sculpt_taubin_passes(out.verts.array_view(), &adj_data, {}, 0.5, opts.smooth_iters, opts.mirror_x, is_x0);
	}

	if (opts.project_iters > 0)
	{
		remesh_project_surface_verts(&out, &ctx, opts.project_iters);
	}

	return out;
}
