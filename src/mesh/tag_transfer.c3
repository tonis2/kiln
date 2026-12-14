<*
 Spatial `RegionId` face-tag transfer between polygonal meshes via `collision::TriBVH`.

 Transfers semantic/anatomical region tags from a canonical tagged source mesh (such as
 `humanoid_base`) onto an imported or remeshed target mesh by finding the nearest tagged
 triangle on `source` for each face centroid of `target`.
*>
module kiln::mesh;

import std::collections::list;
import std::math;
import collision;
import kiln::kmath;

fn Vec3f transfer_map_point(Vec3d p, Aabb3d box, bool normalize) @local @inline
{
	if (!normalize) return kmath::vec3d_to_f(p);
	Vec3d ext = box.max - box.min;
	double nx = ext.x > 1e-12 ? (p.x - box.min.x) / ext.x : 0.5;
	double ny = ext.y > 1e-12 ? (p.y - box.min.y) / ext.y : 0.5;
	double nz = ext.z > 1e-12 ? (p.z - box.min.z) / ext.z : 0.5;
	return { (float)nx, (float)ny, (float)nz };
}

fn double transfer_aabb_dist_sq(collision::Aabb3 box, Vec3f p) @local @inline
{
	double dx = 0.0;
	if (p.x < box.min.x) { dx = (double)box.min.x - (double)p.x; }
	else if (p.x > box.max.x) { dx = (double)p.x - (double)box.max.x; }

	double dy = 0.0;
	if (p.y < box.min.y) { dy = (double)box.min.y - (double)p.y; }
	else if (p.y > box.max.y) { dy = (double)p.y - (double)box.max.y; }

	double dz = 0.0;
	if (p.z < box.min.z) { dz = (double)box.min.z - (double)p.z; }
	else if (p.z > box.max.z) { dz = (double)p.z - (double)box.max.z; }

	return dx * dx + dy * dy + dz * dz;
}

fn RegionId find_nearest_tagged_region(
	Vec3f p,
	collision::TriBVH* bvh,
	RegionId[] tri_regions,
	double limit_sq) @local
{
	if (bvh == null || bvh.nodes.len() == 0) return 0;

	collision::BvhNode* nodes = bvh.nodes.entries;
	uint[collision::BVH_STACK_DEPTH] node_stack;
	double[collision::BVH_STACK_DEPTH] dist_stack;

	double root_d = transfer_aabb_dist_sq(nodes[0].aabb, p);
	if (root_d > limit_sq) return 0;

	double best_sq = limit_sq;
	bool found = false;
	RegionId best_rid = 0;

	node_stack[0] = 0;
	dist_stack[0] = root_d;
	sz stack_size = 1;

	while (stack_size > 0)
	{
		--stack_size;
		if (dist_stack[stack_size] > best_sq) continue;
		collision::BvhNode* node = &nodes[node_stack[stack_size]];

		if (node.is_leaf())
		{
			for (uint i = 0; i < node.count; i++)
			{
				uint tri_idx = bvh.order[node.first + i];
				collision::TriangleVerts tri = bvh.leaf_tri(node, i);
				Vec3f cp = tri.closest_point(p);
				Vec3d diff = {
					(double)p.x - (double)cp.x,
					(double)p.y - (double)cp.y,
					(double)p.z - (double)cp.z,
				};
				double dsq = diff.dot(diff);
				if (dsq < best_sq || (!found && dsq <= best_sq))
				{
					best_sq = dsq;
					best_rid = tri_regions[tri_idx];
					found = true;
				}
			}
			continue;
		}

		uint left = (uint)(node - nodes) + 1;
		uint right = node.first;
		double dl = transfer_aabb_dist_sq(nodes[left].aabb, p);
		double dr = transfer_aabb_dist_sq(nodes[right].aabb, p);

		if (dl <= dr)
		{
			if (dr <= best_sq) { node_stack[stack_size] = right; dist_stack[stack_size++] = dr; }
			if (dl <= best_sq) { node_stack[stack_size] = left; dist_stack[stack_size++] = dl; }
		}
		else
		{
			if (dl <= best_sq) { node_stack[stack_size] = left; dist_stack[stack_size++] = dl; }
			if (dr <= best_sq) { node_stack[stack_size] = right; dist_stack[stack_size++] = dr; }
		}
	}

	return found ? best_rid : 0;
}

fn sz count_tagged_faces(PolyMesh* m) @local
{
	sz count = 0;
	foreach (f : m.faces)
	{
		if (f.region_id != 0) count++;
	}
	return count;
}

<*
 Transfer `RegionId` face tags from `source` onto `target` by finding the nearest tagged
 triangle on `source` for each face centroid of `target` via `collision::TriBVH`.

 When `normalize_bounds` is true, both meshes are mapped to normalized `[0, 1]^3` AABB
 coordinates before distance queries so differently-scaled or proportioned meshes still
 map corresponding regions cleanly. When `max_dist > 0`, matches farther than `max_dist`
 (in normalized space when `normalize_bounds` is true, or meters otherwise) leave the
 target face's tag unchanged.

 @param [&inout] target : "Target mesh whose face region tags are updated in place"
 @param [&in] source : "Source mesh providing tagged faces"
 @param max_dist : "Optional maximum match distance (`<= 0` allows any distance)"
 @param normalize_bounds : "True normalizes source and target AABBs to `[0, 1]^3` before matching"
 @require target != null : "Target mesh must not be null"
 @require source != null : "Source mesh must not be null"

 @return "Total number of tagged faces (`region_id != 0`) on `target`"
 @return? INVALID_OP_ARGS
*>
fn sz? op_transfer_tags(
	PolyMesh* target,
	PolyMesh* source,
	double max_dist = 0.0,
	bool normalize_bounds = true) => @pool()
{
	if (!math::is_finite(max_dist) || max_dist < 0.0) return INVALID_OP_ARGS~;
	if (target.faces.len() == 0 || target.verts.len() == 0) return 0;
	if (target == source) return count_tagged_faces(target);
	if (source.faces.len() == 0 || source.verts.len() == 0 || source.region_names.len() == 0)
	{
		return count_tagged_faces(target);
	}

	Aabb3d src_box = source.aabb();
	Aabb3d dst_box = target.aabb();
	if (!src_box.valid || !dst_box.valid) return count_tagged_faces(target);

	sz max_face_tris = 0;
	sz est_tris = 0;
	sz src_region_cap = source.region_names.len();
	foreach (f : source.faces)
	{
		if (f.region_id == 0 || (sz)f.region_id > src_region_cap || f.count < 3) continue;
		sz nt = f.count - 2;
		est_tris += nt;
		if (nt > max_face_tris) max_face_tris = nt;
	}
	if (est_tris == 0 || max_face_tris == 0) return count_tagged_faces(target);

	Vec3f[] src_verts = alloc::new_array(tmem, Vec3f, source.verts.len());
	for (sz vi = 0; vi < source.verts.len(); vi++)
	{
		Vec3d p = source.verts[vi];
		src_verts[vi] = kmath::is_finite_vec3d(p)
			? transfer_map_point(p, src_box, normalize_bounds)
			: (Vec3f){ 0.0f, 0.0f, 0.0f };
	}

	List {collision::Triangle} src_tris;
	src_tris.tinit(est_tris);
	List {RegionId} tri_regions;
	tri_regions.tinit(est_tris);
	sz[3][] face_tris = alloc::new_array(tmem, sz[3], max_face_tris);
	Vec3d[] raw_src_verts = source.verts.array_view();

	for (sz fi = 0; fi < source.faces.len(); fi++)
	{
		Face f = source.faces[fi];
		if (f.region_id == 0 || (sz)f.region_id > src_region_cap) continue;
		uint[] loop = source.face_indices(fi);
		if (loop.len < 3) continue;

		sz n_tris = triangulate_face_corners(raw_src_verts, loop, { 0, 0, 0 }, face_tris);
		for (sz ti = 0; ti < n_tris; ti++)
		{
			sz[3] idx = face_tris[ti];
			uint i0 = loop[idx[0]];
			uint i1 = loop[idx[1]];
			uint i2 = loop[idx[2]];
			if (i0 == i1 || i1 == i2 || i2 == i0) continue;
			if (!kmath::is_finite_vec3d(raw_src_verts[i0])
				|| !kmath::is_finite_vec3d(raw_src_verts[i1])
				|| !kmath::is_finite_vec3d(raw_src_verts[i2]))
			{
				continue;
			}
			src_tris.push({ i0, i1, i2 });
			tri_regions.push(f.region_id);
		}
	}

	if (src_tris.len() == 0) return count_tagged_faces(target);

	collision::TriBVH* bvh = collision::create_tri_bvh(
		src_verts.ptr,
		src_tris.entries,
		src_tris.len(),
		mem);
	defer bvh.free();

	RegionId[] src_to_dst = alloc::new_array(tmem, RegionId, src_region_cap + 1);
	double limit_sq = max_dist > 0.0 ? (max_dist * max_dist) : double::max;
	RegionId[] tri_region_slice = tri_regions.array_view();

	for (sz fi = 0; fi < target.faces.len(); fi++)
	{
		Vec3d centroid = face_centroid(target, fi);
		if (!kmath::is_finite_vec3d(centroid)) continue;
		Vec3f q = transfer_map_point(centroid, dst_box, normalize_bounds);
		RegionId best_src_rid = find_nearest_tagged_region(q, bvh, tri_region_slice, limit_sq);
		if (best_src_rid == 0) continue;

		RegionId dst_rid = src_to_dst[(sz)best_src_rid];
		if (dst_rid == 0)
		{
			dst_rid = target.remap_region_from(source, best_src_rid);
			src_to_dst[(sz)best_src_rid] = dst_rid;
		}
		target.faces[fi].region_id = dst_rid;
	}

	return count_tagged_faces(target);
}
