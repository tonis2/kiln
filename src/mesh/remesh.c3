<*
 Mesh-to-volume voxel remeshing (`op_voxel_remesh`) for `PolyMesh`.

 Converts any closed or overlapping union of polygon meshes (e.g. overlapping muscle
 spheres, capsules, or sculpted shells) into a single watertight, uniform-density
 2-manifold triangle mesh via BVH closest-point distance, fast dipole-accelerated
 generalized winding number (`W(p) >= 0.5`), narrow-band Kuhn 6-tetrahedra Marching
 Tetrahedra, optional Taubin smoothing, and guarded surface projection.
*>
module kiln::mesh;

import std::collections::map;
import std::math;
import std::math::vector;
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

const sz REMESH_BVH_STACK_CAP @local = 256;

struct RemeshDipole @private
{
	Vec3d center;
	Vec3d area_normal;
	double radius;
}

struct RemeshExposedHit @local
{
	Vec3d point;
	Vec3d normal;
}

struct RemeshFieldData @local
{
	TriBvh bvh;
	RemeshDipole[] dipoles;
	double h;
	double iso;
	bool mirror_x;
}

fn RemeshDipole[] remesh_build_dipoles(TriBvh* bvh) @private
{
	sz n_nodes = bvh.nodes.len;
	RemeshDipole[] dipoles = alloc::new_array(tmem, RemeshDipole, n_nodes);
	for (sz ni = 0; ni < n_nodes; ni++)
	{
		TriBvhNode* node = &bvh.nodes[ni];
		if (node.left < 0) continue;

		Vec3d area_sum_pos = { 0.0, 0.0, 0.0 };
		Vec3d area_norm = { 0.0, 0.0, 0.0 };
		double total_area = 0.0;
		for (sz i = 0; i < node.count; i++)
		{
			TriBvhTri* t = &bvh.tris[bvh.order[node.start + i]];
			Vec3d area_vec = (t.p1 - t.p0).cross(t.p2 - t.p0) * 0.5;
			double area = area_vec.length();
			area_sum_pos += t.centroid * area;
			area_norm += area_vec;
			total_area += area;
		}

		Vec3d center = total_area > 1e-24 ? (area_sum_pos / total_area) : node.box.center();
		double max_r2 = 0.0;
		for (sz i = 0; i < node.count; i++)
		{
			TriBvhTri* t = &bvh.tris[bvh.order[node.start + i]];
			Vec3d[3] pts = { t.p0, t.p1, t.p2 };
			foreach (pt : pts)
			{
				Vec3d d = pt - center;
				double d2 = d.dot(d);
				if (d2 > max_r2) max_r2 = d2;
			}
		}

		dipoles[ni] = {
			.center = center,
			.area_normal = area_norm,
			.radius = math::sqrt(max_r2),
		};
	}
	return dipoles;
}

// Fast dipole-accelerated generalized winding number `W(p)` using Van Oosterom & Strackee solid angles.
// `W(p) >= 0.5` inside any union of outward-oriented closed solids (even where primitives overlap) and `~0` outside.
fn double remesh_winding_number(
	Vec3d p,
	TriBvh* bvh,
	RemeshDipole[] dipoles,
	double beta) @private
{
	double beta_sq = beta * beta;
	double sum_omega = 0.0;

	sz[REMESH_BVH_STACK_CAP] stack;
	sz sp = 0;
	stack[sp++] = 0;

	while (sp > 0)
	{
		sz node_idx = stack[--sp];
		TriBvhNode node = bvh.nodes[node_idx];
		if (node.left < 0)
		{
			for (sz i = 0; i < node.count; i++)
			{
				TriBvhTri* tri = &bvh.tris[bvh.order[node.start + i]];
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

		RemeshDipole dip = dipoles[node_idx];
		Vec3d r = dip.center - p;
		double dist_sq = r.dot(r);
		if (dip.radius > 0.0 && dist_sq > beta_sq * dip.radius * dip.radius)
		{
			double dist = math::sqrt(dist_sq);
			sum_omega += r.dot(dip.area_normal) / (dist_sq * dist);
			continue;
		}

		if (sp + 2 <= REMESH_BVH_STACK_CAP)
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
		if (t0 > t1) @swap(t0, t1);
		if (t0 > tmin) tmin = t0;
		if (t1 < tmax) tmax = t1;
		if (tmin > tmax) return false;
	}
	return tmax >= 0.0;
}

// Signed net crossings (`exit - entry`) along a single ray: `+1` per outward exit, `-1` per entry.
// Returns `net > 0` strictly inside any union of closed outward-oriented shells, `0` outside.
fn int remesh_ray_net_crossings(Vec3d orig, Vec3d dir, TriBvh* bvh) @local
{
	Vec3d inv_dir = { 1.0 / dir.x, 1.0 / dir.y, 1.0 / dir.z };
	if (!remesh_ray_hits_aabb(orig, inv_dir, bvh.nodes[0].box)) return 0;

	sz[REMESH_BVH_STACK_CAP] stack;
	sz sp = 0;
	stack[sp++] = 0;
	int net = 0;

	while (sp > 0)
	{
		TriBvhNode node = bvh.nodes[stack[--sp]];
		if (!remesh_ray_hits_aabb(orig, inv_dir, node.box)) continue;

		if (node.left < 0)
		{
			for (sz i = 0; i < node.count; i++)
			{
				TriBvhTri* tri = &bvh.tris[bvh.order[node.start + i]];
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

		if (sp + 2 <= REMESH_BVH_STACK_CAP)
		{
			stack[sp++] = node.right;
			stack[sp++] = node.left;
		}
	}

	return net;
}

fn bool remesh_point_is_inside(Vec3d q, TriBvh* bvh, RemeshDipole[] dipoles) @private
{
	Vec3d[3] dirs = {
		{  0.8191520442889918,  0.4321174819201431,  0.3771933910421872 },
		{ -0.3917234810294181,  0.8245192038147123, -0.4083412904182735 },
		{  0.3141592653589793, -0.4472135954999579,  0.8374511092837412 },
	};
	int inside_votes = 0;
	foreach (dir : dirs)
	{
		if (remesh_ray_net_crossings(q, dir, bvh) > 0) inside_votes++;
	}
	if (inside_votes == 3) return true;
	if (inside_votes == 0) return false;

	double w = remesh_winding_number(q, bvh, dipoles, 2.2);
	if (w > 0.35 && w < 0.65)
	{
		w = remesh_winding_number(q, bvh, dipoles, 1e6);
	}
	return w >= 0.5;
}

fn RemeshExposedHit? remesh_nearest_exposed_tri(
	Vec3d p,
	double probe_eps,
	TriBvh* bvh,
	RemeshDipole[] dipoles) @local
{
	double best_d2 = double::max;
	RemeshExposedHit best = { .point = p, .normal = { 0.0, 1.0, 0.0 } };

	sz[REMESH_BVH_STACK_CAP] stack;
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
				TriBvhTri* tri = &bvh.tris[bvh.order[node.start + i]];
				if (tri.box.point_dist_sq(p) > best_d2) continue;
				ClosestTriHit hit = kmath::closest_point_tri(p, tri.p0, tri.p1, tri.p2);
				if (hit.dist_sq < best_d2)
				{
					// Skip points lying on buried internal walls of overlapping primitives.
					if (remesh_point_is_inside(hit.point + tri.face_n * probe_eps, bvh, dipoles)) continue;
					best_d2 = hit.dist_sq;
					best = { .point = hit.point, .normal = tri.face_n };
				}
			}
			continue;
		}

		double dl = bvh.nodes[node.left].box.point_dist_sq(p);
		double dr = bvh.nodes[node.right].box.point_dist_sq(p);
		if (sp + 2 <= REMESH_BVH_STACK_CAP)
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

	if (best_d2 == double::max) return NOT_FOUND~;
	return best;
}

fn double remesh_eval_sdf_raw(TriBvh* bvh, RemeshDipole[] dipoles, Vec3d q) @private
{
	double d2 = double::max;
	if (try hit = tri_bvh_nearest(bvh, q)) d2 = hit.closest.dist_sq;
	if (d2 <= 1e-20) return 0.0;
	double u = math::sqrt(d2);

	if (u > 1e-7)
	{
		return remesh_point_is_inside(q, bvh, dipoles) ? -u : u;
	}

	double w = remesh_winding_number(q, bvh, dipoles, 2.2);
	if (w > 0.35 && w < 0.65)
	{
		w = remesh_winding_number(q, bvh, dipoles, 1e6);
	}
	return w >= 0.5 ? -u : u;
}

fn double remesh_eval_sdf(RemeshFieldData* data, Vec3d pt) @local
{
	Vec3d q = data.mirror_x ? (Vec3d){ math::abs(pt.x), pt.y, pt.z } : pt;
	return remesh_eval_sdf_raw(&data.bvh, data.dipoles, q);
}

fn Vec3d? remesh_target_point_for(RemeshFieldData* data, Vec3d p, Vec3d mesh_n) @local
{
	Vec3d p_eval = data.mirror_x ? (Vec3d){ math::abs(p.x), p.y, p.z } : p;
	double probe_eps = math::max(data.h * 0.002, 1e-6);

	TriBvhHit hit = tri_bvh_nearest(&data.bvh, p_eval)!;
	Vec3d q_hit = hit.closest.point;
	Vec3d q_norm = data.bvh.tris[hit.tri_idx].face_n;

	// Only run the expensive exposed-surface BVH filter if the fastest closest point hit a buried wall.
	if (remesh_point_is_inside(q_hit + q_norm * probe_eps, &data.bvh, data.dipoles))
	{
		if (try exp = remesh_nearest_exposed_tri(p_eval, probe_eps, &data.bvh, data.dipoles))
		{
			q_hit = exp.point;
			q_norm = exp.normal;
		}
	}
	if (data.mirror_x && p.x < 0.0)
	{
		q_hit.x = -q_hit.x;
		q_norm.x = -q_norm.x;
	}
	// Reject snaps to opposite-facing walls across thin sheets.
	if (mesh_n.dot(mesh_n) > 0.5 && mesh_n.dot(q_norm) <= 0.1) return NOT_FOUND~;

	if (data.iso == 0.0) return q_hit;
	double sign_iso = data.iso > 0.0 ? 1.0 : -1.0;
	Vec3d rel = p - q_hit;
	double rel_sq = rel.dot(rel);
	Vec3d off_dir = (rel_sq > 1e-20 && rel.dot(q_norm) * sign_iso > 0.0)
		? (rel / math::sqrt(rel_sq))
		: (q_norm * sign_iso);
	return q_hit + off_dir * math::abs(data.iso);
}

struct RemeshMtField (MtField) @private
{
	RemeshFieldData* data;
}

fn double RemeshMtField.eval(&self, Vec3d pt) @dynamic => remesh_eval_sdf(self.data, pt);

fn bool RemeshMtField.can_cull_sphere(&self, Vec3d center, double half_diag) @dynamic
{
	Vec3d q = self.data.mirror_x ? (Vec3d){ math::abs(center.x), center.y, center.z } : center;
	double cull_r = half_diag + math::abs(self.data.iso) + self.data.h * 0.25 + 1e-6;
	double cull_sq = cull_r * cull_r;
	// If `q` is farther than `cull_r` from every triangle, `|d(p)| > |iso|` everywhere in the block.
	if (try hit = tri_bvh_nearest(&self.data.bvh, q, cull_sq + 1e-9))
	{
		return hit.closest.dist_sq > cull_sq;
	}
	return true;
}

struct RemeshMtProjector (MtProjector) @private
{
	RemeshFieldData* data;
}

fn Vec3d RemeshMtProjector.prepare_normal(&self, Vec3d _p, Vec3d mesh_n) @dynamic
{
	(void)self;
	(void)_p;
	return mesh_n;
}

fn Vec3d? RemeshMtProjector.project_primary(&self, Vec3d p_smooth, Vec3d mesh_n) @dynamic
{
	return remesh_target_point_for(self.data, p_smooth, mesh_n) ?? p_smooth;
}

fn Vec3d? RemeshMtProjector.project_fallback(&self, Vec3d p, Vec3d mesh_n) @dynamic
{
	return remesh_target_point_for(self.data, p, mesh_n);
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

	TriBvh? bvh_res = tri_bvh_build_mesh(src, 1e-18, true);
	if (catch err = bvh_res)
	{
		return err == TRI_BVH_NON_FINITE ? INVALID_REMESH_ARGS~ : REMESH_EMPTY_SURFACE~;
	}
	TriBvh bvh = bvh_res;

	Vec3d bmin = bvh.bounds.min;
	Vec3d bmax = bvh.bounds.max;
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

	RemeshDipole[] dipoles = remesh_build_dipoles(&bvh);
	MatId out_mat = opts.material != 0 ? opts.material : remesh_dominant_material(src);

	PolyMesh out;
	out.init(allocator);
	defer catch out.free();

	out.smooth_shading = true;
	out.smooth_angle_deg = opts.smooth_angle_deg > 0.0f ? opts.smooth_angle_deg : 60.0f;
	out.pivot = src.pivot;
	out.collider = src.collider;
	out.extras.merge_from(&src.extras);

	RemeshFieldData field_data = {
		.bvh = bvh,
		.dipoles = dipoles,
		.h = h,
		.iso = opts.iso_offset,
		.mirror_x = opts.mirror_x,
	};
	RemeshMtField field = { .data = &field_data };

	MtGridConfig grid_cfg = {
		.origin = origin,
		.h = h,
		.iso = opts.iso_offset,
		.t_min = math::clamp(math::max(1e-3, 2e-5 / h), 1e-3, 0.15),
		.nx = nx,
		.ny = ny,
		.nz = nz,
		.sub_cull_2x2 = true,
		.material = out_mat,
		.max_active_voxels = MAX_REMESH_ACTIVE_VOXELS,
		.max_tris = MAX_REMESH_TRIS,
	};

	if (catch mt_extract_surface(&field, grid_cfg, &out)) return REMESH_LIMIT_EXCEEDED~;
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
		RemeshMtProjector projector = { .data = &field_data };
		mt_relax_project_verts(&out, h, opts.project_iters, opts.mirror_x, &projector);
	}

	return out;
}
