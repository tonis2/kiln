<*
 Exact hidden contact-face culling for `PolyMesh` and `Scene`.

 Removes faces that are 100% covered by coplanar opposite-facing faces of another solid
 (or another disconnected shell inside the same merged mesh) via exact 2D convex polygon
 subtraction in each target face's plane. Partially visible faces are never dropped,
 faces within the same connected shell never cull each other, and transparent or
 transmissive materials never act as opaque occluders.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when `op_cull_under` receives invalid depth, rim-ring count, or non-finite parameters. *>
excuse INVALID_CULL_UNDER_ARGS;

const double CULL_NORMAL_DOT_MAX @local = -0.999;
const double CULL_POLY_EPS @local = 1e-12;
const double CULL_POINT_EQ_EPS_SQ @local = 1e-22;
const double CULL_COLLINEAR_EPS @local = 1e-12;
const double CULL_TURN_EPS @local = 1e-12;
const double CULL_REMAINING_AREA_REL @local = 1e-5;
const sz CULL_MAX_FRAGMENTS @local = 256;
const sz CULL_BVH_LEAF_MAX @local = 8;
const sz CULL_BVH_MAX_DEPTH @local = 64;

<* Summary of faces and triangles removed by hidden contact-face culling. *>
struct CullStats
{
	sz faces_before; // polygon face count before culling
	sz faces_after;  // polygon face count after culling
	sz faces_culled; // polygon faces removed (`faces_before - faces_after`)
	sz tris_culled;  // polygon triangles removed (`count - 2` per culled face)
}

struct CullFaceInfo @local
{
	PolyMesh* mesh;
	sz face_idx;
	sz mesh_idx; // `0` for target mesh, `1..` for external occluders
	sz shell_id; // connected shell id inside target (`-1` for external occluders)
	Vec3d normal;
	Vec3d origin; // face centroid used for translation-invariant plane tests
	Aabb3d aabb;
	double area;
}

struct CullBvhNode @local
{
	Aabb3d bounds;
	Vec3d n_min;
	Vec3d n_max;
	sz left;  // child index for internal nodes, or start offset into `order` for leaves
	sz right; // child index for internal nodes, or `-1` for leaves
	sz count; // face count for leaves, `0` for internal nodes
}

struct CullPoly2d @local
{
	sz start;
	sz len;
	Vec2d bmin;
	Vec2d bmax;
	double area;
}

struct CullPolyPool @local
{
	List {Vec2d} pts;
	List {CullPoly2d} polys;
}

fn void CullPolyPool.tinit(&self, sz poly_cap = 32, sz pt_cap = 128)
{
	self.pts.tinit(pt_cap);
	self.polys.tinit(poly_cap);
}

fn void CullPolyPool.clear(&self)
{
	self.pts.clear();
	self.polys.clear();
}

fn void CullPolyPool.truncate(&self, sz poly_len, sz pt_len)
{
	while (self.polys.len() > poly_len) (void)self.polys.pop();
	while (self.pts.len() > pt_len) (void)self.pts.pop();
}

fn void CullPolyPool.push_poly(&self, Vec2d[] ring, double area)
{
	sz start = self.pts.len();
	Vec2d bmin = ring[0];
	Vec2d bmax = ring[0];
	foreach (p : ring)
	{
		if (p.x < bmin.x) bmin.x = p.x;
		if (p.y < bmin.y) bmin.y = p.y;
		if (p.x > bmax.x) bmax.x = p.x;
		if (p.y > bmax.y) bmax.y = p.y;
		self.pts.push(p);
	}
	self.polys.push({
		.start = start,
		.len = ring.len,
		.bmin = bmin,
		.bmax = bmax,
		.area = area,
	});
}

fn Vec2d[] CullPolyPool.slice(&self, CullPoly2d p) @inline
{
	return self.pts.array_view()[p.start:p.len];
}

fn bool cull_face_is_opaque(MatId mat, bool[] mat_opaque) @local @inline
{
	if (mat_opaque.len == 0) return true;
	sz idx = (sz)mat;
	if (idx < mat_opaque.len) return mat_opaque[idx];
	return mat_opaque[0];
}

fn bool cull_aabb2d_overlaps(Vec2d amin, Vec2d amax, Vec2d bmin, Vec2d bmax) @local @inline
{
	return amax.x >= bmin.x - 1e-12 && amin.x <= bmax.x + 1e-12
		&& amax.y >= bmin.y - 1e-12 && amin.y <= bmax.y + 1e-12;
}

// Compute unit normal, centroid, tight AABB, and area for one polygon face.
fn bool cull_compute_face_info(PolyMesh* m, sz fi, sz mesh_idx, sz shell_id, CullFaceInfo* out) @local
{
	uint[] loop = m.face_indices(fi);
	if (loop.len < 3) return false;

	Vec3d n = m.face_normal(fi);
	if (n.dot(n) <= 0.5) return false;

	double area = m.face_area(fi);
	if (area <= CULL_POLY_EPS) return false;

	Aabb3d box;
	Vec3d sum = { 0.0, 0.0, 0.0 };
	foreach (vi : loop)
	{
		Vec3d p = m.verts[(sz)vi];
		box.expand(p);
		sum += p;
	}
	*out = {
		.mesh = m,
		.face_idx = fi,
		.mesh_idx = mesh_idx,
		.shell_id = shell_id,
		.normal = n,
		.origin = sum / (double)loop.len,
		.aabb = box,
		.area = area,
	};
	return true;
}

// Compute connected shell IDs per face via undirected vertex-index edge adjacency.
fn uint[] cull_compute_shells(PolyMesh* m) @local
{
	sz nf = m.faces.len();
	uint[] parent = alloc::new_array(tmem, uint, nf);
	for (sz fi = 0; fi < nf; fi++) parent[fi] = (uint)fi;

	HashMap {ulong, uint} edge_face;
	edge_face.tinit(m.face_verts.len() + 16);

	for (sz fi = 0; fi < nf; fi++)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len < 3) continue;
		for (sz k = 0; k < loop.len; k++)
		{
			uint a = loop[k];
			uint b = loop[(k + 1) % loop.len];
			if (a == b) continue;
			ulong key = undirected_edge_key(a, b);
			if (try prev = edge_face[key])
			{
				uf_union(parent, (uint)fi, prev);
			}
			else
			{
				edge_face[key] = (uint)fi;
			}
		}
	}

	for (sz fi = 0; fi < nf; fi++) parent[fi] = uf_find(parent, (uint)fi);
	return parent;
}

// Build a flat median-split BVH with spatial AABBs and normal AABBs for fast opposite-face pruning.
fn sz cull_bvh_build_range(
	List {CullBvhNode}* nodes,
	CullFaceInfo[] occs,
	sz[] order,
	sz start,
	sz count,
	sz depth = 0) @local
{
	Aabb3d bounds;
	Aabb3d cbounds;
	Vec3d n_min = occs[order[start]].normal;
	Vec3d n_max = n_min;

	for (sz i = 0; i < count; i++)
	{
		CullFaceInfo* f = &occs[order[start + i]];
		bounds.merge(f.aabb);
		cbounds.expand(f.origin);
		n_min = math::min(n_min, f.normal);
		n_max = math::max(n_max, f.normal);
	}

	sz node_idx = nodes.len();
	nodes.push({
		.bounds = bounds,
		.n_min = n_min,
		.n_max = n_max,
		.left = start,
		.right = -1,
		.count = count,
	});

	if (count <= CULL_BVH_LEAF_MAX || depth >= CULL_BVH_MAX_DEPTH) return node_idx;

	Vec3d ext = cbounds.size();
	int axis = 0;
	if (ext.y > ext.x && ext.y >= ext.z)
	{
		axis = 1;
	}
	else if (ext.z > ext.x && ext.z > ext.y)
	{
		axis = 2;
	}

	double split = (cbounds.min[axis] + cbounds.max[axis]) * 0.5;
	sz mid = start;
	sz end = start + count;
	for (sz i = start; i < end; i++)
	{
		if (occs[order[i]].origin[axis] < split)
		{
			sz tmp = order[mid];
			order[mid] = order[i];
			order[i] = tmp;
			mid++;
		}
	}

	sz left_count = mid - start;
	if (left_count == 0 || left_count == count)
	{
		left_count = count / 2;
	}

	sz left_idx = cull_bvh_build_range(nodes, occs, order, start, left_count, depth + 1);
	sz right_idx = cull_bvh_build_range(nodes, occs, order, start + left_count, count - left_count, depth + 1);

	CullBvhNode* node = nodes.get_ref(node_idx);
	node.left = left_idx;
	node.right = right_idx;
	node.count = 0;
	return node_idx;
}

// Conservative upper bound on `(-target_normal) . n` for all normals inside `[n_min, n_max]`.
fn double cull_max_opp_normal_dot(Vec3d opp_n, Vec3d n_min, Vec3d n_max) @local @inline
{
	double bx = opp_n.x >= 0.0 ? opp_n.x * n_max.x : opp_n.x * n_min.x;
	double by = opp_n.y >= 0.0 ? opp_n.y * n_max.y : opp_n.y * n_min.y;
	double bz = opp_n.z >= 0.0 ? opp_n.z * n_max.z : opp_n.z * n_min.z;
	return bx + by + bz;
}

// Check symmetric coplanarity between opposite-facing faces `f` and `g` within `eps`.
fn bool cull_faces_coplanar_opposite(CullFaceInfo* f, CullFaceInfo* g, double eps) @local
{
	if (f.normal.dot(g.normal) > CULL_NORMAL_DOT_MAX) return false;
	if (!f.aabb.overlaps_padded(g.aabb, eps)) return false;

	// Fast translation-invariant centroid rejection before checking every vertex.
	if (math::abs(f.normal.dot(g.origin - f.origin)) > eps) return false;
	if (math::abs(g.normal.dot(f.origin - g.origin)) > eps) return false;

	uint[] g_loop = g.mesh.face_indices(g.face_idx);
	foreach (vi : g_loop)
	{
		if (math::abs(f.normal.dot(g.mesh.verts[(sz)vi] - f.origin)) > eps) return false;
	}

	uint[] f_loop = f.mesh.face_indices(f.face_idx);
	foreach (vi : f_loop)
	{
		if (math::abs(g.normal.dot(f.mesh.verts[(sz)vi] - g.origin)) > eps) return false;
	}

	return true;
}

// Remove consecutive near-duplicate vertices and redundant collinear vertices along straight edges.
fn void cull_clean_ring_2d(List {Vec2d}* ring) @local
{
	// First deduplicate consecutive vertices.
	sz write = 0;
	for (sz i = 0; i < ring.len(); i++)
	{
		Vec2d p = (*ring)[i];
		if (write > 0)
		{
			Vec2d d = p - (*ring)[write - 1];
			if (d.dot(d) <= CULL_POINT_EQ_EPS_SQ) continue;
		}
		(*ring)[write++] = p;
	}
	while (ring.len() > write) (void)ring.pop();

	while (ring.len() > 1)
	{
		Vec2d d = (*ring)[^1] - (*ring)[0];
		if (d.dot(d) > CULL_POINT_EQ_EPS_SQ) break;
		(void)ring.pop();
	}

	if (ring.len() < 3) return;

	// Strip interior collinear vertices so ear-clipping and half-plane clipping stay well conditioned.
	bool changed = true;
	while (changed && ring.len() >= 3)
	{
		changed = false;
		sz n = ring.len();
		for (sz i = 0; i < n; i++)
		{
			Vec2d prev = (*ring)[(i + n - 1) % n];
			Vec2d curr = (*ring)[i];
			Vec2d next = (*ring)[(i + 1) % n];
			Vec2d e1 = curr - prev;
			Vec2d e2 = next - curr;
			double l1 = math::sqrt(e1.dot(e1));
			double l2 = math::sqrt(e2.dot(e2));
			if (l1 <= 1e-12 || l2 <= 1e-12)
			{
				ring.remove_at(i);
				changed = true;
				break;
			}
			double sin_turn = e1.cross(e2) / (l1 * l2);
			if (math::abs(sin_turn) <= CULL_COLLINEAR_EPS && e1.dot(e2) > 0.0)
			{
				ring.remove_at(i);
				changed = true;
				break;
			}
		}
	}
}

// Project a 3D face onto `(origin, u, v)`, clean collinear/duplicate vertices, and orient CCW.
fn bool cull_project_face_ccw(
	CullFaceInfo* f,
	Vec3d origin,
	Vec3d u,
	Vec3d v,
	List {Vec2d}* out_ring,
	double* out_area) @local
{
	out_ring.clear();
	uint[] loop = f.mesh.face_indices(f.face_idx);
	if (loop.len < 3) return false;

	foreach (vi : loop)
	{
		Vec3d rel = f.mesh.verts[(sz)vi] - origin;
		out_ring.push({ rel.dot(u), rel.dot(v) });
	}
	cull_clean_ring_2d(out_ring);
	if (out_ring.len() < 3) return false;

	double area2 = poly_signed_area2(out_ring.array_view());
	if (math::abs(area2) <= 2.0 * CULL_POLY_EPS) return false;
	if (area2 < 0.0)
	{
		out_ring.reverse();
		area2 = -area2;
	}
	*out_area = 0.5 * area2;
	return true;
}

fn bool cull_is_convex_ccw(Vec2d[] pts) @local
{
	sz n = pts.len;
	if (n < 3) return false;
	for (sz i = 0; i < n; i++)
	{
		Vec2d a = pts[i];
		Vec2d b = pts[(i + 1) % n];
		Vec2d c = pts[(i + 2) % n];
		if ((b - a).cross(c - b) < -CULL_TURN_EPS) return false;
	}
	return true;
}

fn bool cull_point_in_ccw_tri(Vec2d p, Vec2d a, Vec2d b, Vec2d c) @local @inline
{
	double c0 = (b - a).cross(p - a);
	double c1 = (c - b).cross(p - b);
	double c2 = (a - c).cross(p - c);
	return c0 >= -CULL_TURN_EPS && c1 >= -CULL_TURN_EPS && c2 >= -CULL_TURN_EPS;
}

// Decompose a simple CCW 2D polygon into convex pieces (1 piece if already convex, else ear-clipped triangles).
fn bool cull_decompose_convex(Vec2d[] ring, double ring_area, CullPolyPool* out_pool, double min_area) @local
{
	if (ring.len < 3 || ring_area <= min_area) return false;

	if (cull_is_convex_ccw(ring))
	{
		out_pool.push_poly(ring, ring_area);
		return true;
	}

	sz n = ring.len;
	List {sz} active;
	active.tinit(n);
	for (sz i = 0; i < n; i++) active.push(i);

	sz saved_polys = out_pool.polys.len();
	sz saved_pts = out_pool.pts.len();

	while (active.len() > 3)
	{
		sz m = active.len();
		sz best_pos = -1;
		double best_score = -1.0;

		for (int pass = 0; pass < 2 && best_pos < 0; pass++)
		{
			double min_cross = pass == 0 ? CULL_TURN_EPS : -CULL_TURN_EPS;
			for EAR: (sz i = 0; i < m; i++)
			{
				sz ia = active[(i + m - 1) % m];
				sz ib = active[i];
				sz ic = active[(i + 1) % m];
				Vec2d a = ring[ia];
				Vec2d b = ring[ib];
				Vec2d c = ring[ic];

				double cross = (b - a).cross(c - a);
				if (cross <= min_cross) continue;

				for (sz j = 0; j < m; j++)
				{
					sz idx = active[j];
					if (idx == ia || idx == ib || idx == ic) continue;
					Vec2d pt = ring[idx];
					Vec2d da = pt - a;
					Vec2d db = pt - b;
					Vec2d dc = pt - c;
					if (da.dot(da) <= CULL_POINT_EQ_EPS_SQ
						|| db.dot(db) <= CULL_POINT_EQ_EPS_SQ
						|| dc.dot(dc) <= CULL_POINT_EQ_EPS_SQ)
					{
						continue;
					}
					if (cull_point_in_ccw_tri(pt, a, b, c)) continue EAR;
				}

				double max_e2 = math::max(
					(b - a).dot(b - a),
					math::max((c - b).dot(c - b), (a - c).dot(a - c))
				);
				double score = max_e2 > 1e-24 ? (cross / max_e2) : 0.0;
				if (best_pos < 0 || score > best_score)
				{
					best_pos = i;
					best_score = score;
				}
			}
		}

		if (best_pos < 0)
		{
			out_pool.truncate(saved_polys, saved_pts);
			return false;
		}

		sz ia = active[(best_pos + m - 1) % m];
		sz ib = active[best_pos];
		sz ic = active[(best_pos + 1) % m];
		Vec2d[3] tri = { ring[ia], ring[ib], ring[ic] };
		double tri_area = 0.5 * (tri[1] - tri[0]).cross(tri[2] - tri[0]);
		if (tri_area > min_area)
		{
			out_pool.push_poly(tri[..], tri_area);
		}
		active.remove_at(best_pos);
	}

	if (active.len() == 3)
	{
		Vec2d[3] tri = { ring[active[0]], ring[active[1]], ring[active[2]] };
		double tri_area = 0.5 * (tri[1] - tri[0]).cross(tri[2] - tri[0]);
		if (tri_area > min_area)
		{
			out_pool.push_poly(tri[..], tri_area);
		}
	}

	return out_pool.polys.len() > saved_polys;
}

// Clip a convex CCW polygon against the half-plane `(p - a) . plane_n >= 0`.
fn void cull_clip_halfplane(
	Vec2d[] poly,
	Vec2d a,
	Vec2d plane_n,
	List {Vec2d}* out) @local
{
	out.clear();
	sz n = poly.len;
	if (n < 3) return;

	Vec2d prev = poly[n - 1];
	double d_prev = (prev - a).dot(plane_n);
	bool in_prev = d_prev >= 0.0;

	for (sz i = 0; i < n; i++)
	{
		Vec2d curr = poly[i];
		double d_curr = (curr - a).dot(plane_n);
		bool in_curr = d_curr >= 0.0;

		if (in_prev != in_curr)
		{
			double denom = d_prev - d_curr;
			double t = math::abs(denom) > 1e-30 ? math::clamp(d_prev / denom, 0.0, 1.0) : 0.5;
			Vec2d inter = prev + (curr - prev) * t;
			if (out.len() == 0 || (inter - (*out)[^1]).dot(inter - (*out)[^1]) > CULL_POINT_EQ_EPS_SQ)
			{
				out.push(inter);
			}
		}
		if (in_curr)
		{
			if (out.len() == 0 || (curr - (*out)[^1]).dot(curr - (*out)[^1]) > CULL_POINT_EQ_EPS_SQ)
			{
				out.push(curr);
			}
		}

		prev = curr;
		d_prev = d_curr;
		in_prev = in_curr;
	}

	while (out.len() > 1)
	{
		Vec2d d = (*out)[^1] - (*out)[0];
		if (d.dot(d) > CULL_POINT_EQ_EPS_SQ) break;
		(void)out.pop();
	}
}

// Subtract convex CCW occluder `occ` from every polygon in `rem`, writing results into `next`.
// Returns `false` if fragment count exceeds `CULL_MAX_FRAGMENTS` (caller must conservatively keep face).
fn bool cull_subtract_convex(
	CullPolyPool* rem,
	CullPolyPool* next,
	Vec2d[] occ,
	Vec2d occ_bmin,
	Vec2d occ_bmax,
	double min_frag_area,
	List {Vec2d}* cur_buf,
	List {Vec2d}* inside_buf,
	List {Vec2d}* outside_buf) @local
{
	next.clear();
	sz occ_edges = occ.len;

	for (sz pi = 0; pi < rem.polys.len(); pi++)
	{
		CullPoly2d poly = rem.polys[pi];
		Vec2d[] p_pts = rem.slice(poly);

		if (!cull_aabb2d_overlaps(poly.bmin, poly.bmax, occ_bmin, occ_bmax))
		{
			next.push_poly(p_pts, poly.area);
			if (next.polys.len() > CULL_MAX_FRAGMENTS) return false;
			continue;
		}

		sz saved_polys = next.polys.len();
		sz saved_pts = next.pts.len();

		cur_buf.clear();
		cur_buf.push_all(p_pts);
		bool has_overlap = true;

		for (sz ei = 0; ei < occ_edges; ei++)
		{
			Vec2d ea = occ[ei];
			Vec2d eb = occ[(ei + 1) % occ_edges];
			Vec2d e = eb - ea;
			double elen = math::sqrt(e.dot(e));
			if (elen <= 1e-14) continue;

			Vec2d in_n = { -e.y / elen, e.x / elen };
			Vec2d out_n = -in_n;

			cull_clip_halfplane(cur_buf.array_view(), ea, out_n, outside_buf);
			if (outside_buf.len() >= 3)
			{
				double out_area = 0.5 * poly_signed_area2(outside_buf.array_view());
				if (out_area > min_frag_area)
				{
					next.push_poly(outside_buf.array_view(), out_area);
				}
			}

			cull_clip_halfplane(cur_buf.array_view(), ea, in_n, inside_buf);
			if (inside_buf.len() < 3)
			{
				has_overlap = false;
				break;
			}
			cur_buf.clear();
			cur_buf.push_all(inside_buf.array_view());
		}

		if (has_overlap)
		{
			double cov_area = 0.5 * poly_signed_area2(cur_buf.array_view());
			if (cov_area <= min_frag_area) has_overlap = false;
		}

		if (!has_overlap)
		{
			// Roll back fragments so non-overlapping occluders never split or bloat `rem`.
			next.truncate(saved_polys, saved_pts);
			next.push_poly(p_pts, poly.area);
		}

		if (next.polys.len() > CULL_MAX_FRAGMENTS) return false;
	}

	return true;
}

// Sort candidate occluder indices by descending face area so large covering faces exit early.
fn void cull_sort_candidates_desc(sz[] cands, CullFaceInfo[] occs) @local
{
	for (sz i = 1; i < cands.len; i++)
	{
		sz key = cands[i];
		double key_area = occs[key].area;
		sz j = i - 1;
		while (j >= 0 && occs[cands[j]].area < key_area)
		{
			cands[j + 1] = cands[j];
			j--;
		}
		cands[j + 1] = key;
	}
}

<*
 Build a per-`MatId` opacity mask from `scene.materials` (`true` iff `alpha >= 0.999`
 and `transmission <= 0.001`).

 @param [&in] scene : "Scene providing material definitions"
 @param [&inout] allocator : "Allocator owning the returned mask slice"

 @return "Owned opacity mask indexed by `MatId` (length `scene.materials.len()`)"
*>
fn bool[] scene_material_opaque_mask(Scene* scene, Allocator allocator)
{
	sz n = scene.materials.len();
	bool[] mask = alloc::new_array(allocator, bool, n);
	for (sz i = 0; i < n; i++)
	{
		MaterialDef m = scene.materials[i];
		mask[i] = m.base_color.w >= 0.999f && m.transmission <= 0.001f;
	}
	return mask;
}

// Subtract all coplanar opposite-facing candidates from `f` in its 2D plane; true when 100% covered.
fn bool cull_face_is_fully_covered(
	CullFaceInfo* f,
	sz[] candidates,
	CullFaceInfo[] occs,
	List {Vec2d}* ring_buf,
	List {Vec2d}* cur_buf,
	List {Vec2d}* inside_buf,
	List {Vec2d}* outside_buf,
	CullPolyPool* pool_a,
	CullPolyPool* pool_b,
	CullPolyPool* occ_pieces) @local
{
	Vec3d basis_u;
	Vec3d basis_v;
	kmath::orthonormal_basis_d(f.normal, &basis_u, &basis_v);

	double f_area2d = 0.0;
	if (!cull_project_face_ccw(f, f.origin, basis_u, basis_v, ring_buf, &f_area2d)) return false;
	double min_frag_area = math::min(CULL_POLY_EPS, f_area2d * 1e-8);

	CullPolyPool* rem = pool_a;
	CullPolyPool* next = pool_b;
	rem.clear();
	if (!cull_decompose_convex(ring_buf.array_view(), f_area2d, rem, min_frag_area)) return false;

	foreach (oi : candidates)
	{
		CullFaceInfo* g = &occs[oi];
		double g_area2d = 0.0;
		if (!cull_project_face_ccw(g, f.origin, basis_u, basis_v, ring_buf, &g_area2d)) continue;

		occ_pieces.clear();
		if (!cull_decompose_convex(ring_buf.array_view(), g_area2d, occ_pieces, min_frag_area)) continue;

		for (sz pi = 0; pi < occ_pieces.polys.len(); pi++)
		{
			CullPoly2d op = occ_pieces.polys[pi];
			if (!cull_subtract_convex(
				rem,
				next,
				occ_pieces.slice(op),
				op.bmin,
				op.bmax,
				min_frag_area,
				cur_buf,
				inside_buf,
				outside_buf))
			{
				return false;
			}
			CullPolyPool* swap_tmp = rem;
			rem = next;
			next = swap_tmp;
			if (rem.polys.len() == 0) return true;
		}
	}

	double rem_area = 0.0;
	foreach (p : rem.polys) rem_area += p.area;
	return rem_area <= CULL_REMAINING_AREA_REL * f_area2d;
}

<*
 Remove faces of `target` that are 100% covered by coplanar opposite-facing faces
 of another solid (`extra_occluders`) or another disconnected shell inside `target`.

 Coverage is computed via exact 2D convex polygon subtraction in each target face's plane
 so partially visible faces are never dropped. Remaining vertices are compacted and UVs,
 edge creases, shading settings, pivot, and collider are preserved.

 @param [&inout] target : "Target mesh mutated in place"
 @param [in] extra_occluders : "Optional external occluder meshes in the same world coordinate space"
 @param contact_eps : "Maximum plane distance in meters for flush coplanar contact (> 0)"
 @param cull_internal_shells : "When true, disconnected shells inside `target` may cull each other"
 @param [in] mat_opaque : "Optional per-`MatId` opacity mask; faces with `false` never act as occluders"
 @require contact_eps > 0.0 && math::is_finite(contact_eps) : "Contact epsilon must be positive and finite"

 @return "Face and triangle counts removed"
*>
fn CullStats cull_contact_faces(
	PolyMesh* target,
	PolyMesh*[] extra_occluders = {},
	double contact_eps = DEFAULT_CONTACT_EPS,
	bool cull_internal_shells = true,
	bool[] mat_opaque = {}) => @pool()
{
	sz nf = target.faces.len();
	CullStats stats = { .faces_before = nf, .faces_after = nf };
	if (nf == 0 || target.verts.len() == 0) return stats;

	Aabb3d target_aabb = target.aabb();
	if (!target_aabb.valid) return stats;

	uint[] shell_ids = cull_compute_shells(target);

	// Precompute valid target face metadata once.
	CullFaceInfo[] target_faces = alloc::new_array(tmem, CullFaceInfo, nf);
	bool[] target_valid = alloc::new_array(tmem, bool, nf);
	List {CullFaceInfo} occs;
	occs.tinit(nf + 32);

	for (sz fi = 0; fi < nf; fi++)
	{
		if (!cull_compute_face_info(target, fi, 0, (sz)shell_ids[fi], &target_faces[fi])) continue;
		target_valid[fi] = true;
		if (cull_internal_shells && cull_face_is_opaque(target.faces[fi].material, mat_opaque))
		{
			occs.push(target_faces[fi]);
		}
	}

	foreach (ei, ext : extra_occluders)
	{
		if (ext == null || ext == target || ext.verts.len() == 0 || ext.faces.len() == 0) continue;
		if (!target_aabb.overlaps_padded(ext.aabb(), contact_eps)) continue;

		sz ext_nf = ext.faces.len();
		for (sz fi = 0; fi < ext_nf; fi++)
		{
			if (!cull_face_is_opaque(ext.faces[fi].material, mat_opaque)) continue;
			CullFaceInfo info;
			if (!cull_compute_face_info(ext, fi, ei + 1, -1, &info)) continue;
			if (!target_aabb.overlaps_padded(info.aabb, contact_eps)) continue;
			occs.push(info);
		}
	}

	if (occs.len() == 0) return stats;

	// Build a flat spatial+normal BVH over all candidate occluder faces.
	sz occ_count = occs.len();
	sz[] order = alloc::new_array(tmem, sz, occ_count);
	for (sz i = 0; i < occ_count; i++) order[i] = i;

	List {CullBvhNode} bvh;
	bvh.tinit(occ_count / 2 + 16);
	(void)cull_bvh_build_range(&bvh, occs.array_view(), order, 0, occ_count);

	bool[] culled = alloc::new_array(tmem, bool, nf);

	// Reusable scratch buffers across all target faces.
	List {sz} candidates;
	candidates.tinit(32);
	List {Vec2d} ring_buf;
	ring_buf.tinit(32);
	List {Vec2d} cur_buf;
	cur_buf.tinit(32);
	List {Vec2d} inside_buf;
	inside_buf.tinit(32);
	List {Vec2d} outside_buf;
	outside_buf.tinit(32);

	CullPolyPool pool_a;
	CullPolyPool pool_b;
	CullPolyPool occ_pieces;
	pool_a.tinit(64, 256);
	pool_b.tinit(64, 256);
	occ_pieces.tinit(16, 64);

	List {sz} stack;
	stack.tinit(64);
	CullFaceInfo[] occ_slice = occs.array_view();

	for (sz fi = 0; fi < nf; fi++)
	{
		if (!target_valid[fi]) continue;
		CullFaceInfo* f = &target_faces[fi];
		Vec3d opp_n = -f.normal;

		// Query BVH for coplanar opposite-facing occluders from other shells/parts.
		candidates.clear();
		stack.clear();
		stack.push(0);
		while (try node_idx = stack.pop())
		{
			CullBvhNode* node = bvh.get_ref(node_idx);
			if (!f.aabb.overlaps_padded(node.bounds, contact_eps)) continue;
			if (cull_max_opp_normal_dot(opp_n, node.n_min, node.n_max) < -CULL_NORMAL_DOT_MAX - 1e-12)
			{
				continue;
			}
			if (node.count > 0)
			{
				for (sz i = 0; i < node.count; i++)
				{
					sz oi = order[node.left + i];
					CullFaceInfo* g = &occ_slice[oi];
					if (g.mesh_idx == 0 && g.shell_id == f.shell_id) continue;
					if (cull_faces_coplanar_opposite(f, g, contact_eps))
					{
						candidates.push(oi);
					}
				}
			}
			else
			{
				stack.push(node.right);
				stack.push(node.left);
			}
		}

		if (candidates.len() == 0) continue;
		if (candidates.len() > 1 && candidates.len() <= 64)
		{
			cull_sort_candidates_desc(candidates.array_view(), occ_slice);
		}

		if (cull_face_is_fully_covered(
			f, candidates.array_view(), occ_slice,
			&ring_buf, &cur_buf, &inside_buf, &outside_buf,
			&pool_a, &pool_b, &occ_pieces))
		{
			culled[fi] = true;
			stats.faces_culled++;
			sz fcount = target.faces[fi].count;
			if (fcount >= 3) stats.tris_culled += fcount - 2;
		}
	}

	if (stats.faces_culled == 0) return stats;
	stats.faces_after = nf - stats.faces_culled;

	// Rebuild face/vertex/UV/crease buffers in scratch and compact out unreferenced vertices.
	bool has_uvs = target.uvs.len() == target.face_verts.len() && target.uvs.len() > 0;
	sz old_vert_count = target.verts.len();
	uint[] v_remap = alloc::new_array(tmem, uint, old_vert_count);
	foreach (&slot : v_remap) *slot = uint::max;

	List {Vec3d} new_verts;
	new_verts.tinit(old_vert_count);
	List {uint} new_fverts;
	new_fverts.tinit(target.face_verts.len());
	List {Face} new_faces;
	new_faces.tinit(stats.faces_after);
	List {Vec2f} new_uvs;
	if (has_uvs) new_uvs.tinit(target.uvs.len());

	for (sz fi = 0; fi < nf; fi++)
	{
		if (culled[fi]) continue;
		Face f = target.faces[fi];
		sz start = new_fverts.len();
		for (sz k = 0; k < f.count; k++)
		{
			sz slot = f.start + k;
			uint old_vi = target.face_verts[slot];
			uint mapped = v_remap[old_vi];
			if (mapped == uint::max)
			{
				mapped = (uint)new_verts.len();
				v_remap[old_vi] = mapped;
				new_verts.push(target.verts[(sz)old_vi]);
			}
			new_fverts.push(mapped);
			if (has_uvs) new_uvs.push(target.uvs[slot]);
		}
		new_faces.push({
			.start = start,
			.count = f.count,
			.material = f.material,
			.smooth_mode = f.smooth_mode,
			.smooth_angle_deg = f.smooth_angle_deg,
			.uv_weight = f.uv_weight,
			.region_id = f.region_id,
		});
	}

	HashMap {ulong, double} remapped_creases;
	if (target.edge_creases.len() > 0)
	{
		remapped_creases.tinit(target.edge_creases.len() * 2 + 4);
		target.edge_creases.@each_entry(; entry)
		{
			uint old_a = (uint)(entry.key >> 32);
			uint old_b = (uint)entry.key;
			if (old_a < (usz)old_vert_count && old_b < (usz)old_vert_count)
			{
				uint a = v_remap[old_a];
				uint b = v_remap[old_b];
				if (a != uint::max && b != uint::max && a != b)
				{
					ulong key = undirected_edge_key(a, b);
					if (try existing = remapped_creases.get_ref(key))
					{
						if (entry.value > *existing) *existing = entry.value;
					}
					else
					{
						remapped_creases[key] = entry.value;
					}
				}
			}
		};
	}

	target.verts.clear();
	target.verts.push_all(new_verts.array_view());
	target.face_verts.clear();
	target.face_verts.push_all(new_fverts.array_view());
	target.faces.clear();
	target.faces.push_all(new_faces.array_view());
	target.uvs.clear();
	if (has_uvs) target.uvs.push_all(new_uvs.array_view());
	if (target.edge_creases.len() > 0)
	{
		target.edge_creases.clear();
		remapped_creases.@each_entry(; entry)
		{
			target.edge_creases[entry.key] = entry.value;
		};
	}

	return stats;
}

fn void cull_collect_group_occluders(
	Scene* scene,
	String path_prefix,
	String leaf_name,
	SceneGroup* grp,
	Mat4d parent_xform,
	List {PolyMesh*}* extras) @local
{
	if (grp.has_animations() || scene.has_node_animation_at(path_prefix, leaf_name)) return;

	Mat4d cur = parent_xform.mul(grp.local_matrix());
	bool has_xform = !cur.is_identity();
	foreach (&c : grp.children)
	{
		String child_path = string::tformat("%s/%s", path_prefix, c.name);
		switch (c.kind)
		{
			case MESH:
				if (c.mesh.verts.len() == 0 || c.mesh.faces.len() == 0) continue;
				if (c.mesh.has_animations() || scene.has_node_animation_at(child_path, c.name)) continue;
				if (!has_xform)
				{
					extras.push(&c.mesh);
				}
				else
				{
					PolyMesh* wm = alloc::new(tmem, PolyMesh);
					*wm = c.mesh.clone(tmem);
					wm.transform(cur);
					extras.push(wm);
				}
			case GROUP:
				if (c.group != null)
				{
					cull_collect_group_occluders(scene, child_path, c.name, c.group, cur, extras);
				}
			case INSTANCES:
				// Instanced children are excluded from peer contact culling: prototypes shouldn't cull world peers.
				break;
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

<*
 Cull hidden contact faces on `work_mesh` against peer visible parts and static groups in `scene`
 and disconnected internal shells inside `work_mesh`.

 Animated target parts/meshes and animated peer parts or group subtrees are skipped so moving
 geometry never loses faces or deletes faces on adjacent static geometry.

 When `target_part_idx >= 0`, every other static visible non-empty part and group subtree in
 `scene` acts as an external occluder. Pass `target_part_idx = -1` when `work_mesh` already merges
 all visible parts (culling happens between disconnected shells inside `work_mesh` using `scene`'s
 material opacity table).

 @param [&in] scene : "Scene providing peer parts, groups, animations, and material opacity definitions"
 @param target_part_idx : "Index of the target part in `scene.parts`, or `-1` for a merged scene mesh"
 @param [&inout] work_mesh : "Working mesh mutated in place"
 @param contact_eps : "Maximum plane distance in meters for flush coplanar contact (> 0)"
 @param [in] mat_opaque_override : "Optional precomputed per-`MatId` opacity mask; empty computes from `scene.materials`"
 @require target_part_idx >= -1 && target_part_idx < scene.parts.len() : "Part index out of range"
 @require contact_eps > 0.0 && math::is_finite(contact_eps) : "Contact epsilon must be positive and finite"

 @return "Face and triangle counts removed"
*>
fn CullStats cull_scene_part_contacts(
	Scene* scene,
	sz target_part_idx,
	PolyMesh* work_mesh,
	double contact_eps = DEFAULT_CONTACT_EPS,
	bool[] mat_opaque_override = {}) => @pool()
{
	sz nf = work_mesh.faces.len();
	if (work_mesh.has_animations())
	{
		return { .faces_before = nf, .faces_after = nf };
	}
	if (target_part_idx >= 0)
	{
		ScenePart* target = scene.parts.get_ref(target_part_idx);
		if (target.mesh.has_animations() || scene.has_node_animation_at(target.name, target.name))
		{
			return { .faces_before = nf, .faces_after = nf };
		}
	}

	bool[] mat_opaque = mat_opaque_override.len > 0
		? mat_opaque_override
		: scene_material_opaque_mask(scene, tmem);

	List {PolyMesh*} extras;
	extras.tinit(scene.parts.len() + scene.groups.len());

	if (target_part_idx >= 0)
	{
		for (sz i = 0; i < scene.parts.len(); i++)
		{
			if (i == target_part_idx) continue;
			ScenePart* peer = scene.parts.get_ref(i);
			if (peer.hidden || peer.mesh.verts.len() == 0 || peer.mesh.faces.len() == 0) continue;
			if (peer.mesh.has_animations() || scene.has_node_animation_at(peer.name, peer.name)) continue;
			extras.push(&peer.mesh);
		}

		// Top-level `scene.instances` are also omitted: prototypes are local-space assets, not placed peers.
		Mat4d ident = kmath::mat4d_identity();
		foreach (&g : scene.groups)
		{
			if (g.hidden) continue;
			cull_collect_group_occluders(scene, g.name, g.name, &g.group, ident, &extras);
		}
	}

	return cull_contact_faces(
		work_mesh,
		extra_occluders: extras.array_view(),
		contact_eps: contact_eps,
		cull_internal_shells: true,
		mat_opaque: mat_opaque
	);
}

// --- Watertight Under-Garment Body Culling (`op_cull_under`) ---

const sz CULL_UNDER_BVH_LEAF_MAX @local = 4;
const double CULL_UNDER_MIN_RAY_T @local = -0.004;

struct CullUnderTri @local
{
	Vec3d p0;
	Vec3d p1;
	Vec3d p2;
	Vec3d centroid;
	Aabb3d box;
}

struct CullUnderBvhNode @local
{
	Aabb3d bounds;
	sz left;
	sz right;
	sz start;
	sz count;
}

struct CullUnderBvh @local
{
	List {CullUnderTri} tris;
	List {CullUnderBvhNode} nodes;
	sz[] order;
}

struct CullUnderBoundaryHe @local
{
	uint from;
	uint to;
	sz src_face;
}

fn bool cull_under_ray_hits_aabb(Vec3d orig, Vec3d dir, Aabb3d box, double t_lo, double t_hi) @local @inline
{
	const double PAD = 1e-9;
	double tmin = t_lo - PAD;
	double tmax = t_hi + PAD;

	for (int k = 0; k < 3; k++)
	{
		double bmin = box.min[k] - PAD;
		double bmax = box.max[k] + PAD;
		if (math::abs(dir[k]) <= 1e-15)
		{
			if (orig[k] < bmin || orig[k] > bmax) return false;
			continue;
		}
		double inv = 1.0 / dir[k];
		double t0 = (bmin - orig[k]) * inv;
		double t1 = (bmax - orig[k]) * inv;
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
	return true;
}

fn bool cull_under_ray_hits_tri(Vec3d orig, Vec3d dir, CullUnderTri* tri, double t_lo, double t_hi) @local @inline
{
	Vec3d e1 = tri.p1 - tri.p0;
	Vec3d e2 = tri.p2 - tri.p0;
	Vec3d pvec = dir.cross(e2);
	double det = e1.dot(pvec);
	double det_scale = math::sqrt(e1.dot(e1) * e2.dot(e2));
	if (math::abs(det) <= 1e-12 * det_scale) return false;

	double inv_det = 1.0 / det;
	Vec3d tvec = orig - tri.p0;
	double u = tvec.dot(pvec) * inv_det;
	if (u < -1e-7 || u > 1.0 + 1e-7) return false;

	Vec3d qvec = tvec.cross(e1);
	double v = dir.dot(qvec) * inv_det;
	if (v < -1e-7 || (u + v) > 1.0 + 1e-7) return false;

	double t = e2.dot(qvec) * inv_det;
	return t >= t_lo - 1e-9 && t <= t_hi + 1e-9;
}

fn sz cull_under_bvh_build(
	List {CullUnderBvhNode}* nodes,
	CullUnderTri[] tris,
	sz[] order,
	sz start,
	sz count,
	sz depth = 0) @local
{
	Aabb3d bounds;
	Aabb3d cbounds;
	for (sz i = 0; i < count; i++)
	{
		CullUnderTri* t = &tris[order[start + i]];
		bounds.merge(t.box);
		cbounds.expand(t.centroid);
	}

	sz idx = nodes.len();
	nodes.push({
		.bounds = bounds,
		.left = -1,
		.right = -1,
		.start = start,
		.count = count,
	});
	if (count <= CULL_UNDER_BVH_LEAF_MAX || depth >= CULL_BVH_MAX_DEPTH) return idx;

	Vec3d ext = cbounds.size();
	int axis = 0;
	if (ext.y > ext.x && ext.y >= ext.z)
	{
		axis = 1;
	}
	else if (ext.z > ext.x && ext.z > ext.y)
	{
		axis = 2;
	}

	double split = 0.5 * (cbounds.min[axis] + cbounds.max[axis]);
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

	sz left = cull_under_bvh_build(nodes, tris, order, start, left_count, depth + 1);
	sz right = cull_under_bvh_build(nodes, tris, order, start + left_count, count - left_count, depth + 1);

	CullUnderBvhNode* node = nodes.get_ref(idx);
	node.left = left;
	node.right = right;
	node.count = 0;
	return idx;
}

fn bool cull_under_ray_hits_bvh(
	Vec3d orig,
	Vec3d dir,
	CullUnderTri[] tris,
	CullUnderBvhNode[] bvh,
	sz[] order,
	double t_lo,
	double t_hi,
	List {sz}* stack) @local
{
	stack.clear();
	stack.push(0);

	while (try node_idx = stack.pop())
	{
		CullUnderBvhNode node = bvh[node_idx];
		if (!cull_under_ray_hits_aabb(orig, dir, node.bounds, t_lo, t_hi)) continue;

		if (node.count > 0)
		{
			for (sz i = 0; i < node.count; i++)
			{
				CullUnderTri* tri = &tris[order[node.start + i]];
				if (!cull_under_ray_hits_aabb(orig, dir, tri.box, t_lo, t_hi)) continue;
				if (cull_under_ray_hits_tri(orig, dir, tri, t_lo, t_hi)) return true;
			}
		}
		else
		{
			stack.push(node.right);
			stack.push(node.left);
		}
	}

	return false;
}

fn sz cull_count_kept_edges(
	PolyMesh* body,
	sz fi,
	bool[] kept,
	HashMap {ulong, sz}* edge_head,
	sz[] edge_next,
	sz[] edge_face) @local
{
	uint[] loop = body.face_indices(fi);
	sz kept_edges = 0;
	for (sz k = 0; k < loop.len; k++)
	{
		uint a = loop[k];
		uint b = loop[(k + 1) % loop.len];
		if (a == b) continue;
		if (try head = (*edge_head)[undirected_edge_key(a, b)])
		{
			for (sz slot = head; slot >= 0; slot = edge_next[slot])
			{
				sz nb = edge_face[slot];
				if (nb != fi && kept[nb])
				{
					kept_edges++;
					break;
				}
			}
		}
	}
	return kept_edges;
}

fn PolyMesh cull_clone_with_zero_stats(PolyMesh* body, CullStats* stats_out, Allocator allocator) @local
{
	if (stats_out != null)
	{
		sz nf = body.faces.len();
		*stats_out = {
			.faces_before = nf,
			.faces_after = nf,
			.faces_culled = 0,
			.tris_culled = 0,
		};
	}
	return body.clone(allocator);
}

// Triangulate all garment shells into a flat double-precision triangle AABB-BVH in scratch memory.
fn bool cull_under_build_garment_bvh(PolyMesh*[] garments, CullUnderBvh* out) @local
{
	sz max_face_tris = 0;
	sz total_garment_tris = 0;
	foreach (gm : garments)
	{
		if (gm == null || gm.verts.len() == 0 || gm.faces.len() == 0) continue;
		total_garment_tris += gm.tri_count();
		foreach (f : gm.faces)
		{
			if (f.count >= 3 && f.count - 2 > max_face_tris) max_face_tris = f.count - 2;
		}
	}
	if (total_garment_tris == 0 || max_face_tris == 0) return false;

	sz[3][] face_tris = alloc::new_array(tmem, sz[3], max_face_tris);
	out.tris.tinit(total_garment_tris + 8);

	foreach (gm : garments)
	{
		if (gm == null || gm.verts.len() == 0 || gm.faces.len() == 0) continue;
		Vec3d[] gverts = gm.verts.array_view();
		for (sz fi = 0; fi < gm.faces.len(); fi++)
		{
			uint[] loop = gm.face_indices(fi);
			if (loop.len < 3) continue;
			sz n_tris = triangulate_face_corners(gverts, loop, { 0, 0, 0 }, face_tris);
			for (sz ti = 0; ti < n_tris; ti++)
			{
				sz[3] idx = face_tris[ti];
				Vec3d p0 = gverts[loop[idx[0]]];
				Vec3d p1 = gverts[loop[idx[1]]];
				Vec3d p2 = gverts[loop[idx[2]]];
				Vec3d cross_e = (p1 - p0).cross(p2 - p0);
				if (cross_e.dot(cross_e) <= 1e-24) continue;

				Aabb3d box;
				box.expand(p0);
				box.expand(p1);
				box.expand(p2);
				out.tris.push({
					.p0 = p0,
					.p1 = p1,
					.p2 = p2,
					.centroid = (p0 + p1 + p2) * (1.0 / 3.0),
					.box = box,
				});
			}
		}
	}

	if (out.tris.len() == 0) return false;

	out.order = alloc::new_array(tmem, sz, out.tris.len());
	for (sz i = 0; i < out.tris.len(); i++) out.order[i] = i;

	out.nodes.tinit(out.tris.len() * 2 + 2);
	(void)cull_under_bvh_build(&out.nodes, out.tris.array_view(), out.order, 0, out.tris.len());
	return true;
}

// Classify body faces as occluded by garment shells while protecting `"eye*"` region faces.
fn sz cull_under_classify_faces(
	PolyMesh* body,
	CullUnderBvh* garment_bvh,
	double max_depth,
	bool[] is_eye,
	bool[] occluded) @local
{
	CullUnderTri[] tri_slice = garment_bvh.tris.array_view();
	CullUnderBvhNode[] bvh_slice = garment_bvh.nodes.array_view();
	sz[] order = garment_bvh.order;

	List {sz} bvh_stack;
	bvh_stack.tinit(64);

	sz nf = body.faces.len();
	sz visible_count = 0;

	for (sz fi = 0; fi < nf; fi++)
	{
		String rname = body.region_name(body.faces[fi].region_id);
		if (region_str_has_prefix(rname, "eye"))
		{
			is_eye[fi] = true;
			visible_count++;
			continue;
		}

		uint[] loop = body.face_indices(fi);
		if (loop.len < 3)
		{
			visible_count++;
			continue;
		}
		Vec3d n = body.face_normal(fi);
		if (n.dot(n) <= 0.5)
		{
			visible_count++;
			continue;
		}

		Vec3d sum = { 0.0, 0.0, 0.0 };
		foreach (vi : loop) sum += body.verts[(sz)vi];
		Vec3d centroid = sum / (double)loop.len;

		if (!cull_under_ray_hits_bvh(centroid, n, tri_slice, bvh_slice, order, CULL_UNDER_MIN_RAY_T, max_depth, &bvh_stack))
		{
			visible_count++;
			continue;
		}

		sz hits = 0;
		foreach (vi : loop)
		{
			Vec3d pv = body.verts[(sz)vi] + (centroid - body.verts[(sz)vi]) * 0.05;
			if (cull_under_ray_hits_bvh(pv, n, tri_slice, bvh_slice, order, CULL_UNDER_MIN_RAY_T, max_depth, &bvh_stack))
			{
				hits++;
			}
		}

		if (hits * 2 > loop.len)
		{
			occluded[fi] = true;
		}
		else
		{
			visible_count++;
		}
	}

	return visible_count;
}

// Dilate visible faces by `keep_rim_rings` and regularize cut boundaries into disjoint simple cycles.
fn sz cull_under_regularize_kept(
	PolyMesh* body,
	bool[] is_eye,
	bool[] occluded,
	int keep_rim_rings,
	bool[] kept) @local
{
	sz nf = body.faces.len();
	sz nv = body.verts.len();
	sz total_corners = body.face_verts.len();

	sz[] vert_face_head = alloc::new_array(tmem, sz, nv);
	foreach (&h : vert_face_head) *h = -1;
	sz[] corner_next_at_vert = alloc::new_array(tmem, sz, total_corners);
	sz[] corner_face = alloc::new_array(tmem, sz, total_corners);

	HashMap {ulong, sz} edge_head;
	edge_head.tinit(total_corners + 16);
	sz[] edge_next = alloc::new_array(tmem, sz, total_corners);
	sz[] edge_face = alloc::new_array(tmem, sz, total_corners);

	sz ci = 0;
	for (sz fi = 0; fi < nf; fi++)
	{
		uint[] loop = body.face_indices(fi);
		for (sz k = 0; k < loop.len; k++)
		{
			uint a = loop[k];
			uint b = loop[(k + 1) % loop.len];

			corner_face[ci] = fi;
			corner_next_at_vert[ci] = vert_face_head[a];
			vert_face_head[a] = ci;

			if (a != b)
			{
				ulong ekey = undirected_edge_key(a, b);
				edge_face[ci] = fi;
				edge_next[ci] = edge_head[ekey] ?? -1;
				edge_head[ekey] = ci;
			}
			else
			{
				edge_face[ci] = -1;
				edge_next[ci] = -1;
			}
			ci++;
		}
	}

	// BFS safety rim dilation from visible faces.
	List {sz} frontier;
	frontier.tinit(nf);
	List {sz} next_frontier;
	next_frontier.tinit(nf);

	for (sz fi = 0; fi < nf; fi++)
	{
		if (!occluded[fi])
		{
			kept[fi] = true;
			frontier.push(fi);
		}
	}

	for (int ring = 0; ring < keep_rim_rings && frontier.len() > 0; ring++)
	{
		next_frontier.clear();
		foreach (fi : frontier)
		{
			uint[] loop = body.face_indices(fi);
			for (sz k = 0; k < loop.len; k++)
			{
				uint a = loop[k];
				uint b = loop[(k + 1) % loop.len];
				if (a == b) continue;
				if (try head = edge_head[undirected_edge_key(a, b)])
				{
					for (sz slot = head; slot >= 0; slot = edge_next[slot])
					{
						sz nb = edge_face[slot];
						if (nb != fi && !kept[nb])
						{
							kept[nb] = true;
							next_frontier.push(nb);
						}
					}
				}
			}
		}
		frontier.clear();
		frontier.push_all(next_frontier.array_view());
	}

	HashMap {ulong, bool} kept_he;
	kept_he.tinit(total_corners + 16);
	uint[] bnd_in = alloc::new_array(tmem, uint, nv);
	uint[] bnd_out = alloc::new_array(tmem, uint, nv);
	List {sz} to_keep;
	to_keep.tinit(64);
	List {sz} to_drop;
	to_drop.tinit(64);

	bool changed = true;
	sz reg_iters = 0;
	while (changed && reg_iters < nf + 4)
	{
		changed = false;
		reg_iters++;

		// Fill 1-face holes and narrow 3-neighbor notches simultaneously to preserve symmetry.
		to_keep.clear();
		for (sz fi = 0; fi < nf; fi++)
		{
			if (!kept[fi] && cull_count_kept_edges(body, fi, kept, &edge_head, edge_next, edge_face) >= 3)
			{
				to_keep.push(fi);
			}
		}
		foreach (fi : to_keep)
		{
			kept[fi] = true;
			changed = true;
		}

		// Drop isolated 1-face non-eye islands simultaneously so they never form 0-volume pancakes.
		to_drop.clear();
		for (sz fi = 0; fi < nf; fi++)
		{
			if (kept[fi] && !is_eye[fi] && cull_count_kept_edges(body, fi, kept, &edge_head, edge_next, edge_face) == 0)
			{
				to_drop.push(fi);
			}
		}
		foreach (fi : to_drop)
		{
			kept[fi] = false;
			changed = true;
		}

		// Resolve pinch/bowtie boundary vertices (`in_deg > 1` or `out_deg > 1`) by un-culling incident faces.
		kept_he.clear();
		for (sz fi = 0; fi < nf; fi++)
		{
			if (!kept[fi]) continue;
			uint[] loop = body.face_indices(fi);
			for (sz k = 0; k < loop.len; k++)
			{
				uint u = loop[k];
				uint v = loop[(k + 1) % loop.len];
				if (u != v) kept_he[directed_edge_key(u, v)] = true;
			}
		}

		foreach (&d : bnd_in) *d = 0;
		foreach (&d : bnd_out) *d = 0;
		for (sz fi = 0; fi < nf; fi++)
		{
			if (!kept[fi]) continue;
			uint[] loop = body.face_indices(fi);
			for (sz k = 0; k < loop.len; k++)
			{
				uint u = loop[k];
				uint v = loop[(k + 1) % loop.len];
				if (u == v) continue;
				if (!kept_he.has_key(directed_edge_key(v, u)))
				{
					bnd_out[u]++;
					bnd_in[v]++;
				}
			}
		}

		to_keep.clear();
		for (sz vi = 0; vi < nv; vi++)
		{
			if (bnd_out[vi] <= 1 && bnd_in[vi] <= 1) continue;
			for (sz slot = vert_face_head[vi]; slot >= 0; slot = corner_next_at_vert[slot])
			{
				sz fi = corner_face[slot];
				if (!kept[fi]) to_keep.push(fi);
			}
		}
		foreach (fi : to_keep)
		{
			if (!kept[fi])
			{
				kept[fi] = true;
				changed = true;
			}
		}
	}

	sz kept_faces = 0;
	for (sz fi = 0; fi < nf; fi++)
	{
		if (kept[fi]) kept_faces++;
	}
	return kept_faces;
}

// Cap every unmatched boundary cycle on `out` with flat low-UV-weight stump caps.
fn void cull_under_cap_loops(PolyMesh* out, bool has_uvs, bool has_skin) @local
{
	HashMap {ulong, bool} out_he;
	out_he.tinit(out.face_verts.len() + 16);
	for (sz fi = 0; fi < out.faces.len(); fi++)
	{
		uint[] loop = out.face_indices(fi);
		for (sz k = 0; k < loop.len; k++)
		{
			uint u = loop[k];
			uint v = loop[(k + 1) % loop.len];
			if (u != v) out_he[directed_edge_key(u, v)] = true;
		}
	}

	sz out_nv = out.verts.len();
	sz[] vert_out_he = alloc::new_array(tmem, sz, out_nv);
	foreach (&slot : vert_out_he) *slot = -1;

	List {CullUnderBoundaryHe} bnd_hes;
	bnd_hes.tinit(out_nv + 16);
	for (sz fi = 0; fi < out.faces.len(); fi++)
	{
		uint[] loop = out.face_indices(fi);
		for (sz k = 0; k < loop.len; k++)
		{
			uint u = loop[k];
			uint v = loop[(k + 1) % loop.len];
			if (u == v) continue;
			if (!out_he.has_key(directed_edge_key(v, u)))
			{
				sz hi = bnd_hes.len();
				bnd_hes.push({ .from = u, .to = v, .src_face = fi });
				if (vert_out_he[u] < 0) vert_out_he[u] = hi;
			}
		}
	}

	bool[] he_visited = alloc::new_array(tmem, bool, bnd_hes.len());
	List {uint} cycle_verts;
	cycle_verts.tinit(64);
	List {sz} cycle_faces;
	cycle_faces.tinit(64);

	for (sz start_he = 0; start_he < bnd_hes.len(); start_he++)
	{
		if (he_visited[start_he]) continue;
		cycle_verts.clear();
		cycle_faces.clear();

		sz cur_he = start_he;
		bool closed = false;
		for (sz step = 0; step < bnd_hes.len(); step++)
		{
			if (he_visited[cur_he]) break;
			he_visited[cur_he] = true;
			CullUnderBoundaryHe he = bnd_hes[cur_he];
			cycle_verts.push(he.from);
			cycle_faces.push(he.src_face);

			if (he.to == bnd_hes[start_he].from)
			{
				closed = true;
				break;
			}
			sz nxt = vert_out_he[he.to];
			if (nxt < 0) break;
			cur_he = nxt;
		}

		if (!closed || cycle_verts.len() < 3) continue;

		sz k = cycle_verts.len();
		MatId mat0 = out.faces[cycle_faces[0]].material;
		if (k == 3)
		{
			out.add_face({ cycle_verts[0], cycle_verts[2], cycle_verts[1] }, mat0, FLAT, 0.0f, 0.25f, 0);
			if (has_uvs)
			{
				for (int u = 0; u < 3; u++) out.uvs.push({ 0.0f, 0.0f });
			}
		}
		else if (k == 4)
		{
			out.add_face({ cycle_verts[0], cycle_verts[3], cycle_verts[2], cycle_verts[1] }, mat0, FLAT, 0.0f, 0.25f, 0);
			if (has_uvs)
			{
				for (int u = 0; u < 4; u++) out.uvs.push({ 0.0f, 0.0f });
			}
		}
		else
		{
			Vec3d c_sum = { 0.0, 0.0, 0.0 };
			foreach (vi : cycle_verts) c_sum += out.verts[(sz)vi];
			Vec3d c_loop = c_sum / (double)k;
			uint apex = out.add_vert(c_loop);
			if (has_skin) out.skin.push(out.skin[(sz)cycle_verts[0]]);

			for (sz i = 0; i < k; i++)
			{
				uint vi = cycle_verts[i];
				uint vn = cycle_verts[(i + 1) % k];
				MatId adj_mat = out.faces[cycle_faces[i]].material;
				out.add_face({ apex, vn, vi }, adj_mat, FLAT, 0.0f, 0.25f, 0);
				if (has_uvs)
				{
					for (int u = 0; u < 3; u++) out.uvs.push({ 0.0f, 0.0f });
				}
			}
		}
	}
}

<*
 Strip unseen skin faces of `body` occluded underneath opaque clothing shells (`garments`),
 keeping `keep_rim_rings` overlap quad rings tucked inside garment openings and closing every cut
 boundary loop into a 100% watertight 2-manifold mesh.

 Protects `"eye*"` region faces (`eye_sclera`, `eye_iris`, `eye_pupil`), drops fully occluded
 disconnected shells only when other visible shells remain, regularizes bowtie/pinch vertices on
 cut boundaries so boundary loops form simple disjoint cycles, and caps holes with low-weight
 (`uv_weight = 0.25f`) flat stump caps inheriting adjacent materials.

 @param [&in] body : "Base character/body mesh"
 @param [in] garments : "Opaque clothing/armor shells occluding `body`"
 @param max_depth : "Maximum outward normal ray distance in meters (`> 0`, default `0.045`)"
 @param keep_rim_rings : "Overlap skin rings kept tucked inside garment rims (`0..8`, default `1`)"
 @param stats_out : "Optional face/triangle culling summary output (may be null)"
 @param [&inout] allocator : "Owner allocator for the returned culled mesh"

 @return "Owned watertight 2-manifold culled body mesh"
 @return? INVALID_CULL_UNDER_ARGS
*>
fn PolyMesh? op_cull_under(
	PolyMesh* body,
	PolyMesh*[] garments,
	double max_depth = 0.045,
	int keep_rim_rings = 1,
	CullStats* stats_out = null,
	Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(max_depth) || max_depth <= 0.0) return INVALID_CULL_UNDER_ARGS~;
	if (keep_rim_rings < 0 || keep_rim_rings > 8) return INVALID_CULL_UNDER_ARGS~;

	sz nf = body.faces.len();
	sz nv = body.verts.len();
	if (garments.len == 0 || nf == 0 || nv == 0)
	{
		return cull_clone_with_zero_stats(body, stats_out, allocator);
	}

	CullUnderBvh garment_bvh;
	if (!cull_under_build_garment_bvh(garments, &garment_bvh))
	{
		return cull_clone_with_zero_stats(body, stats_out, allocator);
	}

	bool[] is_eye = alloc::new_array(tmem, bool, nf);
	bool[] occluded = alloc::new_array(tmem, bool, nf);
	sz visible_count = cull_under_classify_faces(body, &garment_bvh, max_depth, is_eye, occluded);

	// Keep body valid if zero faces remain visible across all connected shells.
	if (visible_count == 0 || visible_count == nf)
	{
		return cull_clone_with_zero_stats(body, stats_out, allocator);
	}

	bool[] kept = alloc::new_array(tmem, bool, nf);
	sz kept_faces = cull_under_regularize_kept(body, is_eye, occluded, keep_rim_rings, kept);
	if (kept_faces == 0 || kept_faces == nf)
	{
		return cull_clone_with_zero_stats(body, stats_out, allocator);
	}

	PolyMesh out;
	out.init_like(body, allocator);

	bool has_uvs = body.uvs.len() == body.face_verts.len() && body.uvs.len() > 0;
	bool has_skin = body.has_skin();
	uint[] v_remap = alloc::new_array(tmem, uint, nv);
	foreach (&slot : v_remap) *slot = uint::max;

	out.verts.reserve(nv);
	if (has_skin)
	{
		out.set_skin_skeleton(body.skin_skeleton);
		out.skin.reserve(nv);
	}
	out.faces.reserve(kept_faces + 64);
	out.face_verts.reserve(kept_faces * 4 + 192);
	if (has_uvs) out.uvs.reserve(kept_faces * 4 + 192);

	List {uint} mapped_loop;
	mapped_loop.tinit(16);
	for (sz fi = 0; fi < nf; fi++)
	{
		if (!kept[fi]) continue;
		Face f = body.faces[fi];
		if (f.count < 3) continue;
		mapped_loop.clear();
		for (sz k = 0; k < f.count; k++)
		{
			sz slot = f.start + k;
			uint old_vi = body.face_verts[slot];
			uint mapped = v_remap[old_vi];
			if (mapped == uint::max)
			{
				mapped = out.add_vert(body.verts[(sz)old_vi]);
				if (has_skin) out.skin.push(body.skin[(sz)old_vi]);
				v_remap[old_vi] = mapped;
			}
			mapped_loop.push(mapped);
			if (has_uvs) out.uvs.push(body.uvs[slot]);
		}
		out.add_face(mapped_loop.array_view(), f.material, f.smooth_mode, f.smooth_angle_deg, f.uv_weight, f.region_id);
	}

	cull_under_cap_loops(&out, has_uvs, has_skin);

	if (stats_out != null)
	{
		sz fa = out.faces.len();
		sz tb = body.tri_count();
		sz ta = out.tri_count();
		*stats_out = {
			.faces_before = nf,
			.faces_after = fa,
			.faces_culled = nf > fa ? nf - fa : 0,
			.tris_culled = tb > ta ? tb - ta : 0,
		};
	}

	return out;
}
