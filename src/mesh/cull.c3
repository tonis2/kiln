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

const double CULL_NORMAL_DOT_MAX @local = -0.999;
const double CULL_POLY_EPS @local = 1e-12;
const double CULL_POINT_EQ_EPS_SQ @local = 1e-22;
const double CULL_COLLINEAR_EPS @local = 1e-12;
const double CULL_TURN_EPS @local = 1e-12;
const double CULL_REMAINING_AREA_REL @local = 1e-5;
const sz CULL_MAX_FRAGMENTS @local = 256;
const sz CULL_BVH_LEAF_MAX @local = 8;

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

fn ulong cull_edge_key(uint a, uint b) @local @inline
{
	uint lo = a < b ? a : b;
	uint hi = a < b ? b : a;
	return ((ulong)lo << 32) | (ulong)hi;
}

fn sz cull_dsu_find(sz[] parent, sz x) @local
{
	sz root = x;
	while (parent[root] != root) root = parent[root];
	sz cur = x;
	while (parent[cur] != root)
	{
		sz next = parent[cur];
		parent[cur] = root;
		cur = next;
	}
	return root;
}

fn void cull_dsu_union(sz[] parent, sz a, sz b) @local
{
	sz ra = cull_dsu_find(parent, a);
	sz rb = cull_dsu_find(parent, b);
	if (ra != rb) parent[rb] = ra;
}

fn bool cull_face_is_opaque(MatId mat, bool[] mat_opaque) @local @inline
{
	if (mat_opaque.len == 0) return true;
	sz idx = (sz)mat;
	if (idx < mat_opaque.len) return mat_opaque[idx];
	return mat_opaque[0];
}

fn bool cull_aabb_overlaps_padded(Aabb3d a, Aabb3d b, double eps) @local @inline
{
	if (!a.valid || !b.valid) return false;
	return a.max.x + eps >= b.min.x && a.min.x - eps <= b.max.x
		&& a.max.y + eps >= b.min.y && a.min.y - eps <= b.max.y
		&& a.max.z + eps >= b.min.z && a.min.z - eps <= b.max.z;
}

fn bool cull_aabb2d_overlaps(Vec2d amin, Vec2d amax, Vec2d bmin, Vec2d bmax) @local @inline
{
	return amax.x >= bmin.x - 1e-12 && amin.x <= bmax.x + 1e-12
		&& amax.y >= bmin.y - 1e-12 && amin.y <= bmax.y + 1e-12;
}

fn void cull_orthonormal_basis(Vec3d n, Vec3d* out_u, Vec3d* out_v) @local
{
	Vec3d ref = math::abs(n.y) < 0.9 ? (Vec3d){ 0.0, 1.0, 0.0 } : (Vec3d){ 1.0, 0.0, 0.0 };
	Vec3d u = kmath::vec3d_safe_norm(ref.cross(n));
	Vec3d v = kmath::vec3d_safe_norm(n.cross(u));
	*out_u = u;
	*out_v = v;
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
		Vec3d p = m.verts[vi];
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
fn sz[] cull_compute_shells(PolyMesh* m) @local
{
	sz nf = m.faces.len();
	sz[] parent = alloc::new_array(tmem, sz, nf);
	for (sz fi = 0; fi < nf; fi++) parent[fi] = fi;

	HashMap {ulong, sz} edge_face;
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
			ulong key = cull_edge_key(a, b);
			if (try prev = edge_face[key])
			{
				cull_dsu_union(parent, fi, prev);
			}
			else
			{
				edge_face[key] = fi;
			}
		}
	}

	for (sz fi = 0; fi < nf; fi++) parent[fi] = cull_dsu_find(parent, fi);
	return parent;
}

// Build a flat median-split BVH with spatial AABBs and normal AABBs for fast opposite-face pruning.
fn sz cull_bvh_build_range(
	List {CullBvhNode}* nodes,
	CullFaceInfo[] occs,
	sz[] order,
	sz start,
	sz count) @local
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

	if (count <= CULL_BVH_LEAF_MAX) return node_idx;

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

	sz left_idx = cull_bvh_build_range(nodes, occs, order, start, left_count);
	sz right_idx = cull_bvh_build_range(nodes, occs, order, start + left_count, count - left_count);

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
	if (!cull_aabb_overlaps_padded(f.aabb, g.aabb, eps)) return false;

	// Fast translation-invariant centroid rejection before checking every vertex.
	if (math::abs(f.normal.dot(g.origin - f.origin)) > eps) return false;
	if (math::abs(g.normal.dot(f.origin - g.origin)) > eps) return false;

	uint[] g_loop = g.mesh.face_indices(g.face_idx);
	foreach (vi : g_loop)
	{
		if (math::abs(f.normal.dot(g.mesh.verts[vi] - f.origin)) > eps) return false;
	}

	uint[] f_loop = f.mesh.face_indices(f.face_idx);
	foreach (vi : f_loop)
	{
		if (math::abs(g.normal.dot(f.mesh.verts[vi] - g.origin)) > eps) return false;
	}

	return true;
}

fn double cull_poly_area2(Vec2d[] pts) @local
{
	sz n = pts.len;
	if (n < 3) return 0.0;
	double area2 = 0.0;
	for (sz i = 0; i < n; i++)
	{
		area2 += pts[i].cross(pts[(i + 1) % n]);
	}
	return area2;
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
		Vec3d rel = f.mesh.verts[vi] - origin;
		out_ring.push({ rel.dot(u), rel.dot(v) });
	}
	cull_clean_ring_2d(out_ring);
	if (out_ring.len() < 3) return false;

	double area2 = cull_poly_area2(out_ring.array_view());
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
			for (sz i = 0; i < m; i++)
			{
				sz ia = active[(i + m - 1) % m];
				sz ib = active[i];
				sz ic = active[(i + 1) % m];
				Vec2d a = ring[ia];
				Vec2d b = ring[ib];
				Vec2d c = ring[ic];

				double cross = (b - a).cross(c - a);
				if (cross <= min_cross) continue;

				bool contains_other = false;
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
					if (cull_point_in_ccw_tri(pt, a, b, c))
					{
						contains_other = true;
						break;
					}
				}
				if (contains_other) continue;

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
				double out_area = 0.5 * cull_poly_area2(outside_buf.array_view());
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
			double cov_area = 0.5 * cull_poly_area2(cur_buf.array_view());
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

<*
 Remove faces of `target` that are 100% covered by coplanar opposite-facing faces
 of another solid (`extra_occluders`) or another disconnected shell inside `target`.

 Coverage is computed via exact 2D convex polygon subtraction in each target face's plane
 so partially visible faces are never dropped. Remaining vertices are compacted and UVs,
 shading settings, pivot, and collider are preserved.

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

	sz[] shell_ids = cull_compute_shells(target);

	// Precompute valid target face metadata once.
	CullFaceInfo[] target_faces = alloc::new_array(tmem, CullFaceInfo, nf);
	bool[] target_valid = alloc::new_array(tmem, bool, nf);
	List {CullFaceInfo} occs;
	occs.tinit(nf + 32);

	for (sz fi = 0; fi < nf; fi++)
	{
		if (!cull_compute_face_info(target, fi, 0, shell_ids[fi], &target_faces[fi])) continue;
		target_valid[fi] = true;
		if (cull_internal_shells && cull_face_is_opaque(target.faces[fi].material, mat_opaque))
		{
			occs.push(target_faces[fi]);
		}
	}

	foreach (ei, ext : extra_occluders)
	{
		if (ext == null || ext == target || ext.verts.len() == 0 || ext.faces.len() == 0) continue;
		if (!cull_aabb_overlaps_padded(target_aabb, ext.aabb(), contact_eps)) continue;

		sz ext_nf = ext.faces.len();
		for (sz fi = 0; fi < ext_nf; fi++)
		{
			if (!cull_face_is_opaque(ext.faces[fi].material, mat_opaque)) continue;
			CullFaceInfo info;
			if (!cull_compute_face_info(ext, fi, ei + 1, -1, &info)) continue;
			if (!cull_aabb_overlaps_padded(target_aabb, info.aabb, contact_eps)) continue;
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

	for (sz fi = 0; fi < nf; fi++)
	{
		if (!target_valid[fi]) continue;
		CullFaceInfo* f = &target_faces[fi];
		Vec3d opp_n = -f.normal;

		// Query BVH for coplanar opposite-facing occluders from other shells/parts.
		candidates.clear();
		stack.clear();
		stack.push(0);
		while (stack.len() > 0)
		{
			CullBvhNode* node = bvh.get_ref(stack.pop()!!);
			if (!cull_aabb_overlaps_padded(f.aabb, node.bounds, contact_eps)) continue;
			if (cull_max_opp_normal_dot(opp_n, node.n_min, node.n_max) < -CULL_NORMAL_DOT_MAX - 1e-12)
			{
				continue;
			}
			if (node.count > 0)
			{
				for (sz i = 0; i < node.count; i++)
				{
					sz oi = order[node.left + i];
					CullFaceInfo* g = occs.get_ref(oi);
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
			cull_sort_candidates_desc(candidates.array_view(), occs.array_view());
		}

		Vec3d basis_u;
		Vec3d basis_v;
		cull_orthonormal_basis(f.normal, &basis_u, &basis_v);

		double f_area2d = 0.0;
		if (!cull_project_face_ccw(f, f.origin, basis_u, basis_v, &ring_buf, &f_area2d)) continue;
		double min_frag_area = math::min(CULL_POLY_EPS, f_area2d * 1e-8);

		CullPolyPool* rem = &pool_a;
		CullPolyPool* next = &pool_b;
		rem.clear();
		if (!cull_decompose_convex(ring_buf.array_view(), f_area2d, rem, min_frag_area)) continue;

		bool aborted = false;
		foreach (oi : candidates)
		{
			CullFaceInfo* g = occs.get_ref(oi);
			double g_area2d = 0.0;
			if (!cull_project_face_ccw(g, f.origin, basis_u, basis_v, &ring_buf, &g_area2d)) continue;

			occ_pieces.clear();
			if (!cull_decompose_convex(ring_buf.array_view(), g_area2d, &occ_pieces, min_frag_area)) continue;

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
					&cur_buf,
					&inside_buf,
					&outside_buf))
				{
					aborted = true;
					break;
				}
				CullPolyPool* swap_tmp = rem;
				rem = next;
				next = swap_tmp;
				if (rem.polys.len() == 0) break;
			}
			if (aborted || rem.polys.len() == 0) break;
		}

		if (aborted) continue;

		double rem_area = 0.0;
		foreach (p : rem.polys) rem_area += p.area;
		if (rem_area <= CULL_REMAINING_AREA_REL * f_area2d)
		{
			culled[fi] = true;
			stats.faces_culled++;
			sz fcount = target.faces[fi].count;
			if (fcount >= 3) stats.tris_culled += fcount - 2;
		}
	}

	if (stats.faces_culled == 0) return stats;
	stats.faces_after = nf - stats.faces_culled;

	// Rebuild face/vertex/UV buffers in scratch and compact out unreferenced vertices.
	bool has_uvs = target.uvs.len() == target.face_verts.len() && target.uvs.len() > 0;
	int[] v_remap = alloc::new_array(tmem, int, target.verts.len());
	foreach (&slot : v_remap) *slot = -1;

	List {Vec3d} new_verts;
	new_verts.tinit(target.verts.len());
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
			int mapped = v_remap[old_vi];
			if (mapped < 0)
			{
				mapped = (int)new_verts.len();
				v_remap[old_vi] = mapped;
				new_verts.push(target.verts[old_vi]);
			}
			new_fverts.push((uint)mapped);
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

	target.verts.clear();
	target.verts.push_all(new_verts.array_view());
	target.face_verts.clear();
	target.face_verts.push_all(new_fverts.array_view());
	target.faces.clear();
	target.faces.push_all(new_faces.array_view());
	target.uvs.clear();
	if (has_uvs) target.uvs.push_all(new_uvs.array_view());

	return stats;
}

<*
 Cull hidden contact faces on `work_mesh` against peer visible parts in `scene` and
 disconnected internal shells inside `work_mesh`.

 When `target_part_idx >= 0`, every other visible non-empty part in `scene` acts as an
 external occluder. Pass `target_part_idx = -1` when `work_mesh` already merges all
 visible parts (culling happens between disconnected shells inside `work_mesh` using
 `scene`'s material opacity table).

 @param [&in] scene : "Scene providing peer parts and material opacity definitions"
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
	bool[] mat_opaque = mat_opaque_override.len > 0
		? mat_opaque_override
		: scene_material_opaque_mask(scene, tmem);

	List {PolyMesh*} extras;
	extras.tinit(scene.parts.len());

	if (target_part_idx >= 0)
	{
		for (sz i = 0; i < scene.parts.len(); i++)
		{
			if (i == target_part_idx) continue;
			ScenePart* peer = scene.parts.get_ref(i);
			if (peer.hidden || peer.mesh.verts.len() == 0 || peer.mesh.faces.len() == 0) continue;
			extras.push(&peer.mesh);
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
