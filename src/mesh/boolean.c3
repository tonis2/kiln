<*
 Double-precision manifold CSG boolean engine (`UNION`, `SUBTRACT`, `INTERSECT`, and
 disjoint-batch boolean evaluation) for `PolyMesh`.

 Uses exact-sign geometric predicates (`kmath::orient2d`, `kmath::orient3d`), a unified
 spatial-hash double-precision vertex pool, AABB-BVH broad-phase, coplanar and transverse
 triangle-triangle clipping with zero T-junction edge-split propagation, 2D Constrained
 Delaunay Triangulation (`triangulate_constrained_tri`), fast BVH ray-parity with exact
 Van Oosterom-Strackee solid-angle Generalized Winding Number fallback, deterministic
 micro-jitter recovery, and coplanar face merging (`op_merge_coplanar`).
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when CSG inputs are empty, non-finite, non-manifold, or fail manifold recovery. *>
excuse CSG_INVALID_INPUT, CSG_NON_MANIFOLD_INPUT, CSG_FAILED;

<* Constructive solid geometry boolean operation. *>
enum BoolOp : char
{
	UNION,
	SUBTRACT,
	INTERSECT,
}

<* Configuration options for `op_boolean`. *>
struct BoolOptions
{
	bool merge_coplanar;           // merge coplanar same-material regions via `op_merge_coplanar`
	double coplanar_tol_deg;       // normal tolerance in degrees passed to `op_merge_coplanar`
	bool require_watertight_input; // reject inputs failing `check_invariants` with `CSG_NON_MANIFOLD_INPUT`
}

enum CsgTriClass : char @local
{
	OUTSIDE,
	INSIDE,
	COPLANAR_SAME,
	COPLANAR_OPP,
}

struct CsgVertPool @local
{
	List {Vec3d} verts;
	HashMap {ulong, sz} cell_head;
	List {sz} vert_next;
	double eps;
	double eps_sq;
	double inv_eps;
}

struct CsgTri @local
{
	uint[3] v;
	MatId mat;
	FaceSmoothMode smooth_mode;
	float smooth_angle_deg;
	float uv_weight;
	RegionId region_id;
	Vec3d normal;
	double d;
	double area2;
	Aabb3d box;
}

struct CsgBvhNode @local
{
	Aabb3d box;
	int left;
	int right;
	sz start;
	sz count;
}

struct CsgBvh @local
{
	List {CsgBvhNode} nodes;
	sz[] order;
}

struct CsgTriPair @local
{
	sz ia;
	sz ib;
}

struct CsgTriSeg @local
{
	uint a;
	uint b;
	sz other_tri;
	sz next;
}

struct CsgTriPt @local
{
	uint vid;
	sz next;
}

struct CsgTriAcc @local
{
	sz[] seg_head;
	sz[] pt_head;
	bool[] touched;
	List {CsgTriSeg} segs;
	List {CsgTriPt} pts;
}

struct CsgEdgeSplitNode @local
{
	uint vid;
	sz next;
}

struct CsgEdgeSplits @local
{
	HashMap {ulong, sz} head;
	List {CsgEdgeSplitNode} nodes;
}

struct CsgSubTri @local
{
	uint[3] v;
	MatId mat;
	FaceSmoothMode smooth_mode;
	float smooth_angle_deg;
	float uv_weight;
	RegionId region_id;
	Vec3d normal;
}

struct CsgFrame @local
{
	Vec3d origin;
	Vec3d u;
	Vec3d v;
}

struct CsgIsectEnd @local
{
	Vec3d pos;
	uint vid; // existing VertPool ID, or `uint::max` when newly computed
}

struct CsgWorkSeg @local
{
	uint a;
	uint b;
	sz other_tri;
}

const int CSG_BVH_MAX_DEPTH @local = 64;

fn CsgFrame csg_make_frame(Vec3d origin, Vec3d p1, Vec3d normal) @local @inline
{
	Vec3d u = kmath::vec3d_safe_norm(p1 - origin);
	if (u.dot(u) <= 0.5)
	{
		Vec3d ref_axis = math::abs(normal.x) < 0.9 ? (Vec3d){ 1, 0, 0 } : (Vec3d){ 0, 1, 0 };
		u = kmath::vec3d_safe_norm(normal.cross(ref_axis));
	}
	Vec3d v = kmath::vec3d_safe_norm(normal.cross(u));
	return { .origin = origin, .u = u, .v = v };
}

fn Vec2d csg_project(CsgFrame f, Vec3d p) @local @inline
{
	Vec3d d = p - f.origin;
	return { d.dot(f.u), d.dot(f.v) };
}

fn void CsgVertPool.tinit(&self, sz est_verts, double eps)
{
	self.verts.tinit(est_verts);
	self.cell_head.tinit(est_verts * 2 + 32);
	self.vert_next.tinit(est_verts);
	self.eps = eps;
	self.eps_sq = eps * eps;
	self.inv_eps = 1.0 / eps;
}

// Intern `p` into the spatial-hash pool, snapping to the nearest existing vertex within `eps`.
fn uint CsgVertPool.intern(&self, Vec3d p)
{
	long cx = (long)math::floor(p.x * self.inv_eps);
	long cy = (long)math::floor(p.y * self.inv_eps);
	long cz = (long)math::floor(p.z * self.inv_eps);

	uint best_id = uint::max;
	double best_d2 = self.eps_sq;

	for (long dx = -1; dx <= 1; dx++)
	{
		for (long dy = -1; dy <= 1; dy++)
		{
			for (long dz = -1; dz <= 1; dz++)
			{
				sz? head = self.cell_head.get(cell_hash_key(cx + dx, cy + dy, cz + dz));
				if (catch head) continue;
				for (sz cur = head; cur >= 0; cur = self.vert_next[cur])
				{
					Vec3d d = p - self.verts[cur];
					double d2 = d.dot(d);
					if (d2 <= best_d2)
					{
						best_d2 = d2;
						best_id = (uint)cur;
					}
				}
			}
		}
	}

	if (best_id != uint::max) return best_id;

	ulong key = cell_hash_key(cx, cy, cz);
	sz prev = self.cell_head[key] ?? -1;
	sz idx = self.verts.len();
	self.verts.push(p);
	self.vert_next.push(prev);
	self.cell_head[key] = idx;
	return (uint)idx;
}

fn double csg_min_input_edge(PolyMesh* m) @local
{
	double best = double::max;
	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		uint[] loop = m.face_indices(fi);
		for (sz k = 0; k < loop.len; k++)
		{
			Vec3d d = m.verts[(sz)loop[(k + 1) % loop.len]] - m.verts[(sz)loop[k]];
			double len = math::sqrt(d.dot(d));
			if (len > 1e-12 && len < best) best = len;
		}
	}
	return best;
}

fn void csg_push_tri(
	CsgVertPool* pool,
	List {CsgTri}* out,
	uint v0,
	uint v1,
	uint v2,
	MatId mat,
	FaceSmoothMode smooth_mode,
	float smooth_angle_deg,
	float uv_weight,
	RegionId region_id) @local
{
	if (v0 == v1 || v1 == v2 || v2 == v0) return;
	Vec3d p0 = pool.verts[(sz)v0];
	Vec3d p1 = pool.verts[(sz)v1];
	Vec3d p2 = pool.verts[(sz)v2];
	Vec3d cross = (p1 - p0).cross(p2 - p0);
	double area2 = math::sqrt(cross.dot(cross));
	if (area2 <= 1e-18) return;

	Vec3d n = cross / area2;
	Aabb3d box;
	box.expand(p0);
	box.expand(p1);
	box.expand(p2);

	out.push({
		.v = { v0, v1, v2 },
		.mat = mat,
		.smooth_mode = smooth_mode,
		.smooth_angle_deg = smooth_angle_deg,
		.uv_weight = uv_weight,
		.region_id = region_id,
		.normal = n,
		.d = n.dot(p0),
		.area2 = area2,
		.box = box,
	});
}

fn List {CsgTri} csg_triangulate_mesh(
	PolyMesh* m,
	Vec3d offset,
	bool dst_smooth,
	float dst_angle,
	CsgVertPool* pool) @local
{
	uint[] vmap = alloc::new_array(tmem, uint, m.verts.len());
	foreach (i, p : m.verts)
	{
		vmap[i] = pool.intern(p + offset);
	}

	List {CsgTri} tris;
	tris.tinit(m.tri_count() + 8);

	List {uint} clean;
	clean.tinit(16);

	sz max_face_tris = 0;
	foreach (f : m.faces)
	{
		if (f.count >= 3 && f.count - 2 > max_face_tris) max_face_tris = f.count - 2;
	}
	sz[3][] face_tris = max_face_tris > 0 ? alloc::new_array(tmem, sz[3], max_face_tris) : {};
	Vec3d[] pool_verts = pool.verts.array_view();

	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len < 3) continue;
		clean.clear();
		foreach (vi : loop)
		{
			uint gid = vmap[vi];
			if (clean.len() > 0 && clean[^1] == gid) continue;
			clean.push(gid);
		}
		while (clean.len() > 1 && clean[^1] == clean[0]) (void)clean.pop();
		if (clean.len() < 3) continue;
		Face sf = m.faces[fi];
		FaceSmoothMode sm;
		float sa;
		m.resolve_face_shading(sf, dst_smooth, dst_angle, &sm, &sa);

		uint[] loop_clean = clean.array_view();
		sz n_tris = triangulate_face_corners(pool_verts, loop_clean, { 0, 0, 0 }, face_tris);
		for (sz ti = 0; ti < n_tris; ti++)
		{
			sz[3] t = face_tris[ti];
			csg_push_tri(
				pool, &tris,
				loop_clean[t[0]], loop_clean[t[1]], loop_clean[t[2]],
				sf.material, sm, sa, sf.uv_weight, sf.region_id);
		}
	}

	return tris;
}

// --- Double-precision AABB-BVH ---

fn int csg_bvh_build_node(
	CsgBvh* bvh,
	CsgTri[] tris,
	Vec3d[] centroids,
	sz start,
	sz count,
	int depth) @local
{
	Aabb3d box;
	Aabb3d cbox;
	for (sz i = start; i < start + count; i++)
	{
		sz ti = bvh.order[i];
		box.merge(tris[ti].box);
		cbox.expand(centroids[ti]);
	}

	int idx = (int)bvh.nodes.len();
	bvh.nodes.push({ .box = box, .left = -1, .right = -1, .start = start, .count = count });

	if (count <= 4 || depth >= CSG_BVH_MAX_DEPTH) return idx;

	Vec3d ext = cbox.size();
	int axis = 0;
	if (ext.y > ext.x && ext.y >= ext.z) { axis = 1; }
	else if (ext.z > ext.x && ext.z > ext.y) { axis = 2; }

	double split = 0.0;
	double axis_ext = 0.0;
	switch (axis)
	{
		case 0:
			split = 0.5 * (cbox.min.x + cbox.max.x);
			axis_ext = ext.x;
		case 1:
			split = 0.5 * (cbox.min.y + cbox.max.y);
			axis_ext = ext.y;
		default:
			split = 0.5 * (cbox.min.z + cbox.max.z);
			axis_ext = ext.z;
	}

	sz mid = start;
	if (axis_ext > 1e-15)
	{
		sz lo = start;
		sz hi = start + count - 1;
		while (lo <= hi)
		{
			Vec3d c = centroids[bvh.order[lo]];
			double val = axis == 0 ? c.x : (axis == 1 ? c.y : c.z);
			if (val < split)
			{
				lo++;
			}
			else
			{
				sz tmp = bvh.order[lo];
				bvh.order[lo] = bvh.order[hi];
				bvh.order[hi] = tmp;
				hi--;
			}
		}
		mid = lo;
	}

	// Fall back to balanced median partition on empty or deeply skewed splits.
	if (mid <= start || mid >= start + count
		|| (depth >= 32 && (mid - start < count / 8 || start + count - mid < count / 8)))
	{
		mid = start + count / 2;
	}

	int left = csg_bvh_build_node(bvh, tris, centroids, start, mid - start, depth + 1);
	int right = csg_bvh_build_node(bvh, tris, centroids, mid, start + count - mid, depth + 1);
	bvh.nodes[idx].left = left;
	bvh.nodes[idx].right = right;
	bvh.nodes[idx].count = 0;
	return idx;
}

fn CsgBvh csg_bvh_build(CsgVertPool* pool, CsgTri[] tris) @local
{
	CsgBvh bvh;
	bvh.nodes.tinit(tris.len * 2 + 2);
	bvh.order = alloc::new_array(tmem, sz, tris.len);
	if (tris.len == 0) return bvh;

	Vec3d[] centroids = alloc::new_array(tmem, Vec3d, tris.len);
	for (sz i = 0; i < tris.len; i++)
	{
		bvh.order[i] = i;
		CsgTri t = tris[i];
		centroids[i] = (pool.verts[(sz)t.v[0]] + pool.verts[(sz)t.v[1]] + pool.verts[(sz)t.v[2]]) * (1.0 / 3.0);
	}
	csg_bvh_build_node(&bvh, tris, centroids, 0, tris.len, 0);
	return bvh;
}

// Enumerate all overlapping `(ia, ib)` triangle pairs via dual-BVH traversal.
fn void csg_bvh_find_pairs(
	CsgBvh* bvh_a,
	CsgBvh* bvh_b,
	CsgTri[] tris_a,
	CsgTri[] tris_b,
	double pad,
	List {CsgTriPair}* out) @local
{
	if (bvh_a.nodes.len() == 0 || bvh_b.nodes.len() == 0) return;

	List {int[2]} stack;
	stack.tinit(128);
	stack.push({ 0, 0 });

	while (try item = stack.pop())
	{
		CsgBvhNode na = bvh_a.nodes[item[0]];
		CsgBvhNode nb = bvh_b.nodes[item[1]];
		if (!na.box.overlaps_padded(nb.box, pad)) continue;

		if (na.count > 0 && nb.count > 0)
		{
			for (sz i = na.start; i < na.start + na.count; i++)
			{
				sz ia = bvh_a.order[i];
				Aabb3d ba = tris_a[ia].box;
				for (sz j = nb.start; j < nb.start + nb.count; j++)
				{
					sz ib = bvh_b.order[j];
					if (ba.overlaps_padded(tris_b[ib].box, pad))
					{
						out.push({ ia, ib });
					}
				}
			}
			continue;
		}

		bool descend_a = nb.count > 0 || (na.count == 0 && na.box.diagonal() >= nb.box.diagonal());
		if (descend_a)
		{
			stack.push({ na.left, item[1] });
			stack.push({ na.right, item[1] });
		}
		else
		{
			stack.push({ item[0], nb.left });
			stack.push({ item[0], nb.right });
		}
	}
}

// --- Per-triangle intersection accumulation & edge split maps ---

fn void CsgTriAcc.tinit(&self, sz num_tris)
{
	self.seg_head = alloc::new_array(tmem, sz, num_tris);
	self.pt_head = alloc::new_array(tmem, sz, num_tris);
	self.touched = alloc::new_array(tmem, bool, num_tris);
	for (sz i = 0; i < num_tris; i++)
	{
		self.seg_head[i] = -1;
		self.pt_head[i] = -1;
	}
	self.segs.tinit(num_tris + 32);
	self.pts.tinit(num_tris + 32);
}

fn bool csg_is_tri_corner(CsgTri t, uint vid) @local @inline
{
	return vid == t.v[0] || vid == t.v[1] || vid == t.v[2];
}

fn bool CsgTriAcc.add_pt(&self, sz ti, CsgTri t, uint vid)
{
	if (csg_is_tri_corner(t, vid)) return false;
	for (sz cur = self.pt_head[ti]; cur >= 0; cur = self.pts[cur].next)
	{
		if (self.pts[cur].vid == vid) return false;
	}
	sz idx = self.pts.len();
	self.pts.push({ .vid = vid, .next = self.pt_head[ti] });
	self.pt_head[ti] = idx;
	self.touched[ti] = true;
	return true;
}

fn void CsgTriAcc.add_seg(&self, sz ti, CsgTri t, uint a, uint b, sz other_tri)
{
	if (a == b)
	{
		self.add_pt(ti, t, a);
		return;
	}
	// Outer edge already belongs to `t` and needs no interior constraint.
	if (csg_is_tri_corner(t, a) && csg_is_tri_corner(t, b)) return;

	uint lo = a < b ? a : b;
	uint hi = a < b ? b : a;
	for (sz cur = self.seg_head[ti]; cur >= 0; cur = self.segs[cur].next)
	{
		CsgTriSeg s = self.segs[cur];
		if (s.a == lo && s.b == hi && s.other_tri == other_tri) return;
	}
	sz idx = self.segs.len();
	self.segs.push({ .a = lo, .b = hi, .other_tri = other_tri, .next = self.seg_head[ti] });
	self.seg_head[ti] = idx;
	self.touched[ti] = true;
}

fn void CsgEdgeSplits.tinit(&self, sz est)
{
	self.head.tinit(est * 2 + 32);
	self.nodes.tinit(est + 32);
}

fn bool CsgEdgeSplits.add(&self, uint a, uint b, uint vid)
{
	if (vid == a || vid == b) return false;
	ulong key = undirected_edge_key(a, b);
	sz h = self.head[key] ?? -1;
	for (sz cur = h; cur >= 0; cur = self.nodes[cur].next)
	{
		if (self.nodes[cur].vid == vid) return false;
	}
	sz idx = self.nodes.len();
	self.nodes.push({ .vid = vid, .next = h });
	self.head[key] = idx;
	return true;
}

// --- Exact Triangle-Triangle Intersection & Coplanar Clipping ---

fn double csg_tri_signed_dist(CsgVertPool* pool, CsgTri t, Vec3d p) @local @inline
{
	// `orient3d(a, b, c, p) = -dot(cross(b - a, c - a), p - a) = -area2 * signed_dist`.
	double o = kmath::orient3d(pool.verts[(sz)t.v[0]], pool.verts[(sz)t.v[1]], pool.verts[(sz)t.v[2]], p);
	return -o / t.area2;
}

// Clip 2D segment `(a, b)` against CCW triangle `tri[0..2]` with boundary tolerance `tol`.
fn bool csg_clip_seg_tri_2d(
	Vec2d a,
	Vec2d b,
	Vec2d[3] tri,
	double tol,
	double* out_t0,
	double* out_t1) @local
{
	double t0 = 0.0;
	double t1 = 1.0;

	for (int i = 0; i < 3; i++)
	{
		Vec2d p = tri[i];
		Vec2d q = tri[(i + 1) % 3];
		Vec2d e = q - p;
		double elen = math::sqrt(e.dot(e));
		if (elen <= 1e-15) return false;
		Vec2d n_in = { -e.y / elen, e.x / elen };

		double sd_a = (a - p).dot(n_in);
		double sd_b = (b - p).dot(n_in);

		if (sd_a < -tol && sd_b < -tol) return false;
		if (sd_a >= -tol && sd_b >= -tol) continue;

		double denom = sd_b - sd_a;
		double t = -sd_a / denom;
		if (denom > 0.0)
		{
			if (t > t0) t0 = t;
		}
		else
		{
			if (t < t1) t1 = t;
		}
	}

	Vec2d d = b - a;
	double dlen = math::sqrt(d.dot(d));
	double t_tol = dlen > 1e-15 ? (tol / dlen) : 0.0;
	if (t0 > t1 + t_tol) return false;
	if (t0 > t1)
	{
		double mid = 0.5 * (t0 + t1);
		t0 = mid;
		t1 = mid;
	}
	*out_t0 = math::clamp(t0, 0.0, 1.0);
	*out_t1 = math::clamp(t1, 0.0, 1.0);
	return true;
}

fn uint csg_intern_on_edge(CsgVertPool* pool, uint u, uint v, double t) @local @inline
{
	if (t <= 1e-12) return u;
	if (t >= 1.0 - 1e-12) return v;
	// Order endpoints canonically so adjacent triangles compute bit-identical edge points.
	if (u < v)
	{
		Vec3d pu = pool.verts[(sz)u];
		Vec3d pv = pool.verts[(sz)v];
		return pool.intern(pu + (pv - pu) * t);
	}
	Vec3d pv = pool.verts[(sz)v];
	Vec3d pu = pool.verts[(sz)u];
	return pool.intern(pv + (pu - pv) * (1.0 - t));
}

fn void csg_clip_coplanar_onto(
	CsgVertPool* pool,
	sz target_idx,
	CsgTri target,
	sz source_idx,
	CsgTri source,
	CsgTriAcc* acc_target) @local
{
	CsgFrame f = csg_make_frame(pool.verts[(sz)target.v[0]], pool.verts[(sz)target.v[1]], target.normal);
	Vec2d[3] tri2d = {
		csg_project(f, pool.verts[(sz)target.v[0]]),
		csg_project(f, pool.verts[(sz)target.v[1]]),
		csg_project(f, pool.verts[(sz)target.v[2]]),
	};
	if (kmath::orient2d(tri2d[0], tri2d[1], tri2d[2]) <= 0.0) return;

	double tol = pool.eps * 1.5;
	for (int e = 0; e < 3; e++)
	{
		uint su = source.v[e];
		uint sv = source.v[(e + 1) % 3];
		Vec2d qa = csg_project(f, pool.verts[(sz)su]);
		Vec2d qb = csg_project(f, pool.verts[(sz)sv]);
		double t0 = 0.0;
		double t1 = 1.0;
		if (!csg_clip_seg_tri_2d(qa, qb, tri2d, tol, &t0, &t1)) continue;

		uint id0 = csg_intern_on_edge(pool, su, sv, t0);
		uint id1 = csg_intern_on_edge(pool, su, sv, t1);
		acc_target.add_seg(target_idx, target, id0, id1, source_idx);
	}
}

fn sz csg_tri_plane_interval(
	CsgVertPool* pool,
	CsgTri t,
	int[3] signs,
	double[3] sds,
	CsgIsectEnd[2]* out) @local
{
	sz count = 0;
	for (int k = 0; k < 3; k++)
	{
		if (signs[k] == 0 && count < 2)
		{
			(*out)[count++] = { .pos = pool.verts[(sz)t.v[k]], .vid = t.v[k] };
		}
	}

	for (int k = 0; k < 3; k++)
	{
		int next = (k + 1) % 3;
		if (signs[k] * signs[next] < 0 && count < 2)
		{
			// Order edge endpoints by vertex ID so shared edges produce bit-identical crossings.
			int lo = t.v[k] < t.v[next] ? k : next;
			int hi = t.v[k] < t.v[next] ? next : k;
			double d_lo = sds[lo];
			double d_hi = sds[hi];
			double frac = math::clamp(d_lo / (d_lo - d_hi), 0.0, 1.0);
			Vec3d p_lo = pool.verts[(sz)t.v[lo]];
			Vec3d p_hi = pool.verts[(sz)t.v[hi]];
			(*out)[count++] = { .pos = p_lo + (p_hi - p_lo) * frac, .vid = uint::max };
		}
	}

	return count;
}

fn uint csg_resolve_end(CsgVertPool* pool, CsgIsectEnd e) @local @inline
{
	if (e.vid != uint::max) return e.vid;
	return pool.intern(e.pos);
}

// Evaluate signed distances and plane-side signs of `tri`'s vertices against `plane_tri`.
// Returns false when `tri` lies strictly on one side of `plane_tri` (no intersection possible).
fn bool csg_classify_verts_vs_plane(
	CsgVertPool* pool,
	CsgTri tri,
	CsgTri plane_tri,
	double plane_eps,
	double[3]* out_sds,
	int[3]* out_signs) @local
{
	for (int k = 0; k < 3; k++)
	{
		uint vid = tri.v[k];
		if (csg_is_tri_corner(plane_tri, vid))
		{
			(*out_sds)[k] = 0.0;
			(*out_signs)[k] = 0;
		}
		else
		{
			double sd = csg_tri_signed_dist(pool, plane_tri, pool.verts[(sz)vid]);
			(*out_sds)[k] = sd;
			(*out_signs)[k] = sd > plane_eps ? 1 : (sd < -plane_eps ? -1 : 0);
		}
	}
	int[3] s = *out_signs;
	return !((s[0] > 0 && s[1] > 0 && s[2] > 0) || (s[0] < 0 && s[1] < 0 && s[2] < 0));
}

fn void csg_intersect_tri_pair(
	CsgVertPool* pool,
	sz ia,
	CsgTri ta,
	sz ib,
	CsgTri tb,
	double plane_eps,
	CsgTriAcc* acc_a,
	CsgTriAcc* acc_b) @local
{
	double[3] sdb;
	int[3] sb;
	if (!csg_classify_verts_vs_plane(pool, tb, ta, plane_eps, &sdb, &sb)) return;

	double[3] sda;
	int[3] sa;
	if (!csg_classify_verts_vs_plane(pool, ta, tb, plane_eps, &sda, &sa)) return;

	bool all_b_on_a = sb[0] == 0 && sb[1] == 0 && sb[2] == 0;
	bool all_a_on_b = sa[0] == 0 && sa[1] == 0 && sa[2] == 0;
	double ndot_abs = math::abs(ta.normal.dot(tb.normal));

	if ((all_b_on_a && all_a_on_b) || ((all_b_on_a || all_a_on_b) && ndot_abs > 0.999))
	{
		csg_clip_coplanar_onto(pool, ia, ta, ib, tb, acc_a);
		csg_clip_coplanar_onto(pool, ib, tb, ia, ta, acc_b);
		return;
	}

	// If a microscopic non-coplanar triangle fell wholly within `plane_eps`, re-sign with exact 0.
	if (all_b_on_a)
	{
		for (int k = 0; k < 3; k++) sb[k] = kmath::pred_sign(sdb[k]);
		if ((sb[0] >= 0 && sb[1] >= 0 && sb[2] >= 0 && (sb[0] + sb[1] + sb[2]) > 0)
			|| (sb[0] <= 0 && sb[1] <= 0 && sb[2] <= 0 && (sb[0] + sb[1] + sb[2]) < 0))
		{
			// At most a point/edge touch on plane; keep exact signs if any zero exists.
			if (sb[0] != 0 && sb[1] != 0 && sb[2] != 0) return;
		}
		if (sb[0] == 0 && sb[1] == 0 && sb[2] == 0)
		{
			csg_clip_coplanar_onto(pool, ia, ta, ib, tb, acc_a);
			csg_clip_coplanar_onto(pool, ib, tb, ia, ta, acc_b);
			return;
		}
	}
	if (all_a_on_b)
	{
		for (int k = 0; k < 3; k++) sa[k] = kmath::pred_sign(sda[k]);
		if (sa[0] != 0 && sa[1] != 0 && sa[2] != 0
			&& ((sa[0] > 0 && sa[1] > 0 && sa[2] > 0) || (sa[0] < 0 && sa[1] < 0 && sa[2] < 0)))
		{
			return;
		}
		if (sa[0] == 0 && sa[1] == 0 && sa[2] == 0)
		{
			csg_clip_coplanar_onto(pool, ia, ta, ib, tb, acc_a);
			csg_clip_coplanar_onto(pool, ib, tb, ia, ta, acc_b);
			return;
		}
	}

	Vec3d line_dir = kmath::vec3d_safe_norm(ta.normal.cross(tb.normal));
	if (line_dir.dot(line_dir) <= 0.5)
	{
		// Nearly parallel planes straddling `plane_eps`; clip coplanarly.
		csg_clip_coplanar_onto(pool, ia, ta, ib, tb, acc_a);
		csg_clip_coplanar_onto(pool, ib, tb, ia, ta, acc_b);
		return;
	}

	CsgIsectEnd[2] ea;
	sz na = csg_tri_plane_interval(pool, ta, sa, sda, &ea);
	if (na == 0) return;
	if (na == 1) ea[1] = ea[0];

	CsgIsectEnd[2] eb;
	sz nb = csg_tri_plane_interval(pool, tb, sb, sdb, &eb);
	if (nb == 0) return;
	if (nb == 1) eb[1] = eb[0];

	double ta0 = ea[0].pos.dot(line_dir);
	double ta1 = ea[1].pos.dot(line_dir);
	if (ta0 > ta1)
	{
		double tmp_t = ta0;
		ta0 = ta1;
		ta1 = tmp_t;
		CsgIsectEnd tmp_e = ea[0];
		ea[0] = ea[1];
		ea[1] = tmp_e;
	}

	double tb0 = eb[0].pos.dot(line_dir);
	double tb1 = eb[1].pos.dot(line_dir);
	if (tb0 > tb1)
	{
		double tmp_t = tb0;
		tb0 = tb1;
		tb1 = tmp_t;
		CsgIsectEnd tmp_e = eb[0];
		eb[0] = eb[1];
		eb[1] = tmp_e;
	}

	double line_eps = pool.eps;
	if (ta1 < tb0 - line_eps || tb1 < ta0 - line_eps) return;

	CsgIsectEnd lo_end;
	if (ta0 > tb0 + line_eps) { lo_end = ea[0]; }
	else if (tb0 > ta0 + line_eps) { lo_end = eb[0]; }
	else { lo_end = ea[0].vid != uint::max ? ea[0] : eb[0]; }

	CsgIsectEnd hi_end;
	if (ta1 < tb1 - line_eps) { hi_end = ea[1]; }
	else if (tb1 < ta1 - line_eps) { hi_end = eb[1]; }
	else { hi_end = ea[1].vid != uint::max ? ea[1] : eb[1]; }

	uint id0 = csg_resolve_end(pool, lo_end);
	uint id1 = csg_resolve_end(pool, hi_end);

	acc_a.add_seg(ia, ta, id0, id1, ib);
	acc_b.add_seg(ib, tb, id0, id1, ia);
}

// --- Intra-triangle PSLG cleanup & zero-T-junction edge-split propagation ---

fn bool csg_point_on_seg_3d(Vec3d p, Vec3d a, Vec3d b, double tol) @local
{
	Vec3d ab = b - a;
	double len_sq = ab.dot(ab);
	if (len_sq <= 1e-24) return false;
	double len = math::sqrt(len_sq);
	double s = (p - a).dot(ab) / len_sq;
	if (s <= 0.0 || s >= 1.0) return false;
	// Exclude points already coincident with endpoints.
	if (s * len <= tol || (1.0 - s) * len <= tol) return false;
	Vec3d proj = a + ab * s;
	Vec3d diff = p - proj;
	return diff.dot(diff) <= tol * tol;
}

// Clean up constrained segments inside one touched triangle: deduplicate, split at near-collinear
// vertices, and split proper 2D segment crossings (propagating new vertices to opposite triangles).
fn bool csg_cleanup_tri_pslg(
	CsgVertPool* pool,
	sz ti,
	CsgTri t,
	CsgTriAcc* acc,
	CsgTri[] other_tris,
	CsgTriAcc* other_acc,
	List {uint}* work_pts,
	List {CsgWorkSeg}* work_segs) @local
{
	if (!acc.touched[ti] || acc.seg_head[ti] < 0) return false;

	CsgFrame f = csg_make_frame(pool.verts[(sz)t.v[0]], pool.verts[(sz)t.v[1]], t.normal);
	work_pts.clear();
	work_segs.clear();

	work_pts.push(t.v[0]);
	work_pts.push(t.v[1]);
	work_pts.push(t.v[2]);

	for (sz cur = acc.pt_head[ti]; cur >= 0; cur = acc.pts[cur].next)
	{
		uint vid = acc.pts[cur].vid;
		if (!work_pts.contains(vid)) work_pts.push(vid);
	}
	for (sz cur = acc.seg_head[ti]; cur >= 0; cur = acc.segs[cur].next)
	{
		CsgTriSeg s = acc.segs[cur];
		if (s.a == s.b) continue;
		if (!work_pts.contains(s.a)) work_pts.push(s.a);
		if (!work_pts.contains(s.b)) work_pts.push(s.b);
		work_segs.push({ .a = s.a, .b = s.b, .other_tri = s.other_tri });
	}

	if (work_segs.len() == 0) return false;

	bool any_new_pt = false;
	double seg_tol = pool.eps * 2.0;
	sz max_passes = math::min((sz)4096, 64 + work_segs.len() * 8);

	for (sz pass = 0; pass < max_passes; pass++)
	{
		bool changed = false;

		// Deduplicate segments (undirected).
		for (sz i = 0; i < work_segs.len(); )
		{
			CsgWorkSeg si = (*work_segs)[i];
			if (si.a == si.b)
			{
				work_segs.remove_at(i);
				continue;
			}
			uint lo = si.a < si.b ? si.a : si.b;
			uint hi = si.a < si.b ? si.b : si.a;
			(*work_segs)[i].a = lo;
			(*work_segs)[i].b = hi;
			bool dup = false;
			for (sz j = 0; j < i; j++)
			{
				if ((*work_segs)[j].a == lo && (*work_segs)[j].b == hi)
				{
					dup = true;
					break;
				}
			}
			if (dup)
			{
				work_segs.remove_at(i);
			}
			else
			{
				i++;
			}
		}

		// Step A: Split any segment containing an existing vertex in its interior (prevents CDT T-splits).
		for (sz i = 0; i < work_segs.len(); i++)
		{
			CsgWorkSeg seg = (*work_segs)[i];
			Vec2d qa = csg_project(f, pool.verts[(sz)seg.a]);
			Vec2d qb = csg_project(f, pool.verts[(sz)seg.b]);
			Vec2d ab = qb - qa;
			double len_sq = ab.dot(ab);
			if (len_sq <= 1e-24) continue;
			double len = math::sqrt(len_sq);
			double tol = math::max(seg_tol, 1e-9 * len);

			uint best_w = uint::max;
			double best_dist = tol + 1.0;

			foreach (w : work_pts)
			{
				if (w == seg.a || w == seg.b) continue;
				Vec2d qw = csg_project(f, pool.verts[(sz)w]);
				double s = (qw - qa).dot(ab) / len_sq;
				if (s <= 1e-9 || s >= 1.0 - 1e-9) continue;
				double perp = math::abs(kmath::orient2d(qa, qb, qw)) / len;
				if (perp <= tol && perp < best_dist)
				{
					best_dist = perp;
					best_w = w;
				}
			}

			if (best_w != uint::max)
			{
				(*work_segs)[i].b = best_w;
				work_segs.push({ .a = best_w, .b = seg.b, .other_tri = seg.other_tri });
				if (seg.other_tri >= 0)
				{
					if (other_acc.add_pt(seg.other_tri, other_tris[seg.other_tri], best_w))
					{
						any_new_pt = true;
					}
				}
				changed = true;
				break;
			}
		}
		if (changed) continue;

		// Step B: Detect proper 2D segment-segment crossings and insert intersection vertex.
		for (sz i = 0; i < work_segs.len() && !changed; i++)
		{
			CsgWorkSeg s1 = (*work_segs)[i];
			Vec2d a = csg_project(f, pool.verts[(sz)s1.a]);
			Vec2d b = csg_project(f, pool.verts[(sz)s1.b]);

			for (sz j = i + 1; j < work_segs.len(); j++)
			{
				CsgWorkSeg s2 = (*work_segs)[j];
				if (s1.a == s2.a || s1.a == s2.b || s1.b == s2.a || s1.b == s2.b) continue;

				Vec2d c = csg_project(f, pool.verts[(sz)s2.a]);
				Vec2d d = csg_project(f, pool.verts[(sz)s2.b]);

				double o1 = kmath::orient2d(a, b, c);
				double o2 = kmath::orient2d(a, b, d);
				if ((o1 >= 0.0 && o2 >= 0.0) || (o1 <= 0.0 && o2 <= 0.0)) continue;

				double o3 = kmath::orient2d(c, d, a);
				double o4 = kmath::orient2d(c, d, b);
				if ((o3 >= 0.0 && o4 >= 0.0) || (o3 <= 0.0 && o4 <= 0.0)) continue;

				double frac = math::clamp(o3 / (o3 - o4), 0.0, 1.0);
				uint wid = csg_intern_on_edge(pool, s1.a, s1.b, frac);

				if (!work_pts.contains(wid))
				{
					work_pts.push(wid);
					any_new_pt = true;
				}
				if (wid != s1.a && wid != s1.b)
				{
					(*work_segs)[i].b = wid;
					work_segs.push({ .a = wid, .b = s1.b, .other_tri = s1.other_tri });
				}
				if (wid != s2.a && wid != s2.b)
				{
					(*work_segs)[j].b = wid;
					work_segs.push({ .a = wid, .b = s2.b, .other_tri = s2.other_tri });
				}
				if (s1.other_tri >= 0 && other_acc.add_pt(s1.other_tri, other_tris[s1.other_tri], wid))
				{
					any_new_pt = true;
				}
				if (s2.other_tri >= 0 && other_acc.add_pt(s2.other_tri, other_tris[s2.other_tri], wid))
				{
					any_new_pt = true;
				}
				changed = true;
				break;
			}
		}

		if (!changed) break;
	}

	// Replace `acc`'s segment list for `ti` with the cleaned non-crossing set.
	acc.seg_head[ti] = -1;
	foreach (seg : work_segs)
	{
		if (seg.a == seg.b) continue;
		if (csg_is_tri_corner(t, seg.a) && csg_is_tri_corner(t, seg.b)) continue;
		sz idx = acc.segs.len();
		acc.segs.push({ .a = seg.a, .b = seg.b, .other_tri = seg.other_tri, .next = acc.seg_head[ti] });
		acc.seg_head[ti] = idx;
	}
	foreach (w : work_pts)
	{
		acc.add_pt(ti, t, w);
	}
	return any_new_pt;
}

// Outer-edge snap tolerance matching `triangulate_constrained_tri`'s `outer_tol`.
fn double csg_outer_snap_tol(Vec2d[3] q, double[3] edge_len) @local @inline
{
	double base_area2 = kmath::orient2d(q[0], q[1], q[2]);
	double max_edge = math::max(edge_len[0], math::max(edge_len[1], edge_len[2]));
	if (base_area2 <= 0.0 || max_edge <= 0.0) return 0.0;
	return math::min(1e-11, (base_area2 / max_edge) * 1e-4);
}

fn bool csg_record_edge_splits_for_pt(
	CsgVertPool* pool,
	CsgTri t,
	CsgFrame f,
	Vec2d[3] q,
	double[3] edge_len,
	double snap_tol,
	uint wid,
	CsgEdgeSplits* splits) @local
{
	if (csg_is_tri_corner(t, wid)) return false;

	bool added = false;
	bool matched_3d = false;
	Vec3d pw = pool.verts[(sz)wid];
	for (int e = 0; e < 3; e++)
	{
		uint a = t.v[e];
		uint b = t.v[(e + 1) % 3];
		if (wid == a || wid == b) continue;
		double len = (pool.verts[(sz)b] - pool.verts[(sz)a]).length();
		double tol = math::max(math::max(pool.eps * 1.75, 1e-9 * len), snap_tol);
		if (csg_point_on_seg_3d(pw, pool.verts[(sz)a], pool.verts[(sz)b], tol))
		{
			matched_3d = true;
			if (splits.add(a, b, wid)) added = true;
		}
	}
	if (matched_3d || snap_tol <= 0.0) return added;

	// Propagate borderline 2D projections that retriangulation / CDT will snap onto an outer edge.
	Vec2d p2 = csg_project(f, pw);
	double[3] sds = {
		kmath::orient2d(q[0], q[1], p2) / edge_len[0],
		kmath::orient2d(q[1], q[2], p2) / edge_len[1],
		kmath::orient2d(q[2], q[0], p2) / edge_len[2],
	};
	double neg_tol = -pool.eps * 2.0;
	if (sds[0] < neg_tol || sds[1] < neg_tol || sds[2] < neg_tol) return added;

	for (int e = 0; e < 3; e++)
	{
		if (sds[e] > snap_tol) continue;
		Vec2d qa = q[e];
		Vec2d qb = q[(e + 1) % 3];
		Vec2d ab = qb - qa;
		double ab_sq = ab.dot(ab);
		if (ab_sq > 1e-24)
		{
			double s = (p2 - qa).dot(ab) / ab_sq;
			if (s * edge_len[e] > snap_tol && (1.0 - s) * edge_len[e] > snap_tol)
			{
				if (splits.add(t.v[e], t.v[(e + 1) % 3], wid)) added = true;
			}
		}
		break;
	}
	return added;
}

fn bool csg_collect_edge_splits(
	CsgVertPool* pool,
	CsgTri[] tris,
	CsgTriAcc* acc,
	CsgEdgeSplits* splits) @local
{
	bool added = false;
	for (sz ti = 0; ti < tris.len; ti++)
	{
		if (!acc.touched[ti]) continue;
		CsgTri t = tris[ti];
		CsgFrame f = csg_make_frame(pool.verts[(sz)t.v[0]], pool.verts[(sz)t.v[1]], t.normal);
		Vec2d[3] q = {
			csg_project(f, pool.verts[(sz)t.v[0]]),
			csg_project(f, pool.verts[(sz)t.v[1]]),
			csg_project(f, pool.verts[(sz)t.v[2]]),
		};
		double[3] edge_len = {
			math::sqrt((q[1] - q[0]).dot(q[1] - q[0])),
			math::sqrt((q[2] - q[1]).dot(q[2] - q[1])),
			math::sqrt((q[0] - q[2]).dot(q[0] - q[2])),
		};
		double snap_tol = (edge_len[0] > 0.0 && edge_len[1] > 0.0 && edge_len[2] > 0.0)
			? csg_outer_snap_tol(q, edge_len)
			: 0.0;

		// Inspect all isolated points and segment endpoints attached to `t`.
		for (sz cur = acc.pt_head[ti]; cur >= 0; cur = acc.pts[cur].next)
		{
			if (csg_record_edge_splits_for_pt(pool, t, f, q, edge_len, snap_tol, acc.pts[cur].vid, splits))
			{
				added = true;
			}
		}

		for (sz cur = acc.seg_head[ti]; cur >= 0; cur = acc.segs[cur].next)
		{
			uint[2] ends = { acc.segs[cur].a, acc.segs[cur].b };
			foreach (w : ends)
			{
				if (csg_record_edge_splits_for_pt(pool, t, f, q, edge_len, snap_tol, w, splits))
				{
					added = true;
				}
			}
		}
	}
	return added;
}

fn void csg_propagate_edge_splits(
	CsgTri[] tris,
	CsgTriAcc* acc,
	CsgEdgeSplits* splits) @local
{
	for (sz ti = 0; ti < tris.len; ti++)
	{
		CsgTri t = tris[ti];
		for (int e = 0; e < 3; e++)
		{
			uint a = t.v[e];
			uint b = t.v[(e + 1) % 3];
			ulong key = undirected_edge_key(a, b);
			if (try head = splits.head[key])
			{
				for (sz cur = head; cur >= 0; cur = splits.nodes[cur].next)
				{
					acc.add_pt(ti, t, splits.nodes[cur].vid);
				}
			}
		}
	}
}

// --- Stage 6: Retriangulate every touched triangle via `triangulate_constrained_tri` ---

fn void? csg_retriangulate_mesh(
	CsgVertPool* pool,
	CsgTri[] tris,
	CsgTriAcc* acc,
	CsgEdgeSplits* splits,
	List {CsgSubTri}* out) @local
{
	List {CdtPoint} pts;
	pts.tinit(32);
	List {char} pt_outer;
	pt_outer.tinit(32);
	List {CdtSeg} segs;
	segs.tinit(32);
	HashMap {uint, sz} gid_to_local;
	gid_to_local.tinit(64);

	for (sz ti = 0; ti < tris.len; ti++)
	{
		CsgTri t = tris[ti];
		if (!acc.touched[ti])
		{
			out.push({
				.v = t.v,
				.mat = t.mat,
				.smooth_mode = t.smooth_mode,
				.smooth_angle_deg = t.smooth_angle_deg,
				.uv_weight = t.uv_weight,
				.region_id = t.region_id,
				.normal = t.normal,
			});
			continue;
		}

		CsgFrame f = csg_make_frame(pool.verts[(sz)t.v[0]], pool.verts[(sz)t.v[1]], t.normal);
		Vec2d[3] q = {
			csg_project(f, pool.verts[(sz)t.v[0]]),
			csg_project(f, pool.verts[(sz)t.v[1]]),
			csg_project(f, pool.verts[(sz)t.v[2]]),
		};
		if (kmath::orient2d(q[0], q[1], q[2]) <= 0.0)
		{
			return CSG_FAILED~;
		}

		pts.clear();
		pt_outer.clear();
		segs.clear();
		gid_to_local.clear();

		pts.push({ .pos = q[0], .global_id = t.v[0] });
		pt_outer.push(0b101);
		gid_to_local[t.v[0]] = 0;

		pts.push({ .pos = q[1], .global_id = t.v[1] });
		pt_outer.push(0b011);
		gid_to_local[t.v[1]] = 1;

		pts.push({ .pos = q[2], .global_id = t.v[2] });
		pt_outer.push(0b110);
		gid_to_local[t.v[2]] = 2;

		// Add outer-edge split vertices snapped exactly onto the 2D outer edges (zero T-junctions).
		for (int e = 0; e < 3; e++)
		{
			uint a = t.v[e];
			uint b = t.v[(e + 1) % 3];
			ulong key = undirected_edge_key(a, b);
			if (try head = splits.head[key])
			{
				Vec3d pa3 = pool.verts[(sz)a];
				Vec3d ab3 = pool.verts[(sz)b] - pa3;
				double ab_len_sq = ab3.dot(ab3);
				Vec2d qa = q[e];
				Vec2d qb = q[(e + 1) % 3];
				char mask = (char)(1 << e);
				double close_sq = math::min(1e-20, pool.eps_sq * 0.01);

				for SPLIT_CUR: (sz cur = head; cur >= 0; cur = splits.nodes[cur].next)
				{
					uint wid = splits.nodes[cur].vid;
					if (gid_to_local.has_key(wid)) continue;
					double s = ab_len_sq > 1e-24 ? ((pool.verts[(sz)wid] - pa3).dot(ab3) / ab_len_sq) : 0.5;
					s = math::clamp(s, 1e-9, 1.0 - 1e-9);
					Vec2d pos2d = qa + (qb - qa) * s;

					// Guard against two distinct split vertices projecting onto the exact same 2D point.
					foreach (existing : pts)
					{
						Vec2d diff = pos2d - existing.pos;
						if (diff.dot(diff) <= close_sq) continue SPLIT_CUR;
					}

					sz local_idx = pts.len();
					pts.push({ .pos = pos2d, .global_id = wid });
					pt_outer.push(mask);
					gid_to_local[wid] = local_idx;
				}
			}
		}

		// Add strictly interior points (from isolated points and segment endpoints).
		double[3] edge_len = {
			math::sqrt((q[1] - q[0]).dot(q[1] - q[0])),
			math::sqrt((q[2] - q[1]).dot(q[2] - q[1])),
			math::sqrt((q[0] - q[2]).dot(q[0] - q[2])),
		};
		double snap_tol = csg_outer_snap_tol(q, edge_len);

		for (sz cur = acc.pt_head[ti]; cur >= 0; cur = acc.pts[cur].next)
		{
			uint wid = acc.pts[cur].vid;
			if (gid_to_local.has_key(wid)) continue;
			Vec2d p2 = csg_project(f, pool.verts[(sz)wid]);

			double sd0 = kmath::orient2d(q[0], q[1], p2) / edge_len[0];
			double sd1 = kmath::orient2d(q[1], q[2], p2) / edge_len[1];
			double sd2 = kmath::orient2d(q[2], q[0], p2) / edge_len[2];
			if (sd0 < -pool.eps * 2.0 || sd1 < -pool.eps * 2.0 || sd2 < -pool.eps * 2.0) continue;

			// Snap any borderline interior point cleanly onto its outer edge using the CDT-aligned tolerance.
			char mask = 0;
			double[3] sds = { sd0, sd1, sd2 };
			for (int e = 0; e < 3; e++)
			{
				if (sds[e] <= snap_tol)
				{
					Vec2d qa = q[e];
					Vec2d qb = q[(e + 1) % 3];
					Vec2d ab = qb - qa;
					double s = math::clamp((p2 - qa).dot(ab) / ab.dot(ab), 1e-9, 1.0 - 1e-9);
					p2 = qa + ab * s;
					mask = (char)(1 << e);
					break;
				}
			}

			sz local_idx = pts.len();
			pts.push({ .pos = p2, .global_id = wid });
			pt_outer.push(mask);
			gid_to_local[wid] = local_idx;
		}

		// Assemble interior constrained segments (outer-edge segments are already split in order).
		for (sz cur = acc.seg_head[ti]; cur >= 0; cur = acc.segs[cur].next)
		{
			CsgTriSeg s = acc.segs[cur];
			sz la = gid_to_local[s.a] ?? -1;
			sz lb = gid_to_local[s.b] ?? -1;
			if (la < 0 || lb < 0 || la == lb) continue;
			if ((pt_outer[la] & pt_outer[lb]) != 0) continue;
			segs.push({ .a = la, .b = lb });
		}

		List {CdtTri}? cdt_res = triangulate_constrained_tri(pts.array_view(), segs.array_view(), tmem);
		if (catch cdt_res)
		{
			return CSG_FAILED~;
		}
		foreach (ct : cdt_res)
		{
			if (ct.v0 == ct.v1 || ct.v1 == ct.v2 || ct.v2 == ct.v0) continue;
			out.push({
				.v = { ct.v0, ct.v1, ct.v2 },
				.mat = t.mat,
				.smooth_mode = t.smooth_mode,
				.smooth_angle_deg = t.smooth_angle_deg,
				.uv_weight = t.uv_weight,
				.region_id = t.region_id,
				.normal = t.normal,
			});
		}
	}
}

// --- Stage 7: Inside / Outside / Coplanar Classification ---

fn bool csg_ray_hits_aabb(Vec3d orig, Vec3d inv_dir, Aabb3d box, double pad) @local @inline
{
	double tx1 = (box.min.x - pad - orig.x) * inv_dir.x;
	double tx2 = (box.max.x + pad - orig.x) * inv_dir.x;
	double tmin = math::min(tx1, tx2);
	double tmax = math::max(tx1, tx2);

	double ty1 = (box.min.y - pad - orig.y) * inv_dir.y;
	double ty2 = (box.max.y + pad - orig.y) * inv_dir.y;
	tmin = math::max(tmin, math::min(ty1, ty2));
	tmax = math::min(tmax, math::max(ty1, ty2));

	double tz1 = (box.min.z - pad - orig.z) * inv_dir.z;
	double tz2 = (box.max.z + pad - orig.z) * inv_dir.z;
	tmin = math::max(tmin, math::min(tz1, tz2));
	tmax = math::min(tmax, math::max(tz1, tz2));

	return tmax >= math::max(tmin, 0.0);
}

// Exact Van Oosterom-Strackee solid-angle Generalized Winding Number (> 0.5 => INSIDE).
fn bool csg_gwn_inside(CsgVertPool* pool, CsgTri[] tris, Vec3d query) @local
{
	double total_omega = 0.0;
	foreach (t : tris)
	{
		Vec3d a = pool.verts[(sz)t.v[0]] - query;
		Vec3d b = pool.verts[(sz)t.v[1]] - query;
		Vec3d c = pool.verts[(sz)t.v[2]] - query;

		double la = math::sqrt(a.dot(a));
		double lb = math::sqrt(b.dot(b));
		double lc = math::sqrt(c.dot(c));
		if (la <= 1e-15 || lb <= 1e-15 || lc <= 1e-15) continue;

		double num = a.dot(b.cross(c));
		double den = la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb;
		total_omega += 2.0 * math::atan2(num, den);
	}
	return total_omega > (2.0 * math::PI);
}

// Classify sub-triangle `st` against solid `other` (its triangles + BVH).
fn CsgTriClass csg_classify_subtri(
	CsgVertPool* pool,
	CsgSubTri st,
	CsgTri[] other_tris,
	CsgBvh* other_bvh,
	double diag,
	List {int}* bvh_stack) @local
{
	if (other_tris.len == 0 || other_bvh.nodes.len() == 0) return OUTSIDE;

	Vec3d c = (pool.verts[(sz)st.v[0]] + pool.verts[(sz)st.v[1]] + pool.verts[(sz)st.v[2]]) * (1.0 / 3.0);
	double scale = math::max(1.0, diag);
	double copl_tol = math::min(1e-7 * scale, math::max(1e-10, 1e-6 * diag));

	// Step 1: Check coplanar incidence on `other`'s boundary via BVH.
	bvh_stack.clear();
	bvh_stack.push(0);

	bool found_copl = false;
	double best_margin = -double::max;
	double best_ndot = 0.0;

	while (try node_idx = bvh_stack.pop())
	{
		CsgBvhNode node = other_bvh.nodes[node_idx];
		if (!node.box.contains_point(c, copl_tol)) continue;

		if (node.count > 0)
		{
			for (sz i = node.start; i < node.start + node.count; i++)
			{
				CsgTri tb = other_tris[other_bvh.order[i]];
				if (!tb.box.contains_point(c, copl_tol)) continue;

				double ndot = st.normal.dot(tb.normal);
				if (math::abs(ndot) <= 0.9995) continue;

				double pdist = tb.normal.dot(c) - tb.d;
				if (math::abs(pdist) > copl_tol) continue;

				// Project `c` onto `tb`'s plane and verify containment inside `tb`.
				Vec3d cp = c - tb.normal * pdist;
				Vec3d q0 = pool.verts[(sz)tb.v[0]];
				Vec3d q1 = pool.verts[(sz)tb.v[1]];
				Vec3d q2 = pool.verts[(sz)tb.v[2]];
				Vec3d[3] q = { q0, q1, q2 };

				double min_margin = double::max;
				bool inside_tb = true;
				for (int e = 0; e < 3; e++)
				{
					Vec3d edge = q[(e + 1) % 3] - q[e];
					double elen = math::sqrt(edge.dot(edge));
					if (elen <= 1e-15)
					{
						inside_tb = false;
						break;
					}
					Vec3d in_dir = tb.normal.cross(edge) / elen;
					double sd_e = (cp - q[e]).dot(in_dir);
					if (sd_e < -1e-10 * elen)
					{
						inside_tb = false;
						break;
					}
					if (sd_e < min_margin) min_margin = sd_e;
				}
				if (inside_tb && (!found_copl || min_margin > best_margin))
				{
					found_copl = true;
					best_margin = min_margin;
					best_ndot = ndot;
				}
			}
		}
		else
		{
			bvh_stack.push(node.left);
			bvh_stack.push(node.right);
		}
	}

	if (found_copl)
	{
		return best_ndot > 0.0 ? COPLANAR_SAME : COPLANAR_OPP;
	}

	// Step 2: Fast deterministic non-axis-aligned BVH ray-parity query.
	Vec3d ray_dir = kmath::vec3d_safe_norm({ 0.57735027, 0.61803399, 0.5335211 });
	Vec3d inv_dir = { 1.0 / ray_dir.x, 1.0 / ray_dir.y, 1.0 / ray_dir.z };
	double ray_pad = 1e-7 * scale;

	bvh_stack.clear();
	bvh_stack.push(0);
	int hits = 0;
	bool ambiguous = false;

	while (!ambiguous)
	{
		int? node_idx = bvh_stack.pop();
		if (catch node_idx) break;
		CsgBvhNode node = other_bvh.nodes[node_idx];
		if (!csg_ray_hits_aabb(c, inv_dir, node.box, ray_pad)) continue;

		if (node.count > 0)
		{
			for (sz i = node.start; i < node.start + node.count; i++)
			{
				CsgTri tb = other_tris[other_bvh.order[i]];
				if (!csg_ray_hits_aabb(c, inv_dir, tb.box, ray_pad)) continue;

				Vec3d q0 = pool.verts[(sz)tb.v[0]];
				Vec3d e1 = pool.verts[(sz)tb.v[1]] - q0;
				Vec3d e2 = pool.verts[(sz)tb.v[2]] - q0;
				Vec3d pvec = ray_dir.cross(e2);
				double det = e1.dot(pvec);
				double det_scale = math::sqrt(e1.dot(e1) * e2.dot(e2));

				if (math::abs(det) <= 1e-8 * det_scale)
				{
					// Ray nearly parallel to `tb`; fall back to exact GWN if close to plane.
					if (math::abs(tb.normal.dot(c) - tb.d) <= 1e-5 * scale)
					{
						ambiguous = true;
						break;
					}
					continue;
				}

				double inv_det = 1.0 / det;
				Vec3d tvec = c - q0;
				double u = tvec.dot(pvec) * inv_det;
				if (u < -1e-5 || u > 1.0 + 1e-5) continue;

				Vec3d qvec = tvec.cross(e1);
				double v = ray_dir.dot(qvec) * inv_det;
				if (v < -1e-5 || (u + v) > 1.0 + 1e-5) continue;

				double t = e2.dot(qvec) * inv_det;
				if (t < -1e-7 * scale) continue;

				// Grazing hit near triangle edge/vertex or ray origin -> exact GWN fallback.
				if (t <= 1e-7 * scale
					|| u < 1e-5 || v < 1e-5 || (u + v) > 1.0 - 1e-5)
				{
					ambiguous = true;
					break;
				}
				hits++;
			}
		}
		else
		{
			bvh_stack.push(node.left);
			bvh_stack.push(node.right);
		}
	}

	if (ambiguous)
	{
		return csg_gwn_inside(pool, other_tris, c) ? INSIDE : OUTSIDE;
	}
	return (hits & 1) == 1 ? INSIDE : OUTSIDE;
}

// --- Stage 8: Single CSG Attempt & Truth Table Assembly ---

fn bool csg_keep_from_a(BoolOp op, CsgTriClass cls) @local @inline
{
	switch (op)
	{
		case UNION:     return cls == OUTSIDE || cls == COPLANAR_SAME;
		case SUBTRACT:  return cls == OUTSIDE || cls == COPLANAR_OPP;
		case INTERSECT: return cls == INSIDE || cls == COPLANAR_SAME;
	}
}

fn bool csg_keep_from_b(BoolOp op, CsgTriClass cls, bool* flip_winding) @local @inline
{
	*flip_winding = false;
	switch (op)
	{
		case UNION:     return cls == OUTSIDE;
		case SUBTRACT:
			*flip_winding = true;
			return cls == INSIDE;
		case INTERSECT: return cls == INSIDE;
	}
}

fn PolyMesh? csg_boolean_attempt(
	PolyMesh* a,
	PolyMesh* b,
	BoolOp op,
	Vec3d b_offset,
	double diag,
	Allocator allocator) @local => @pool()
{
	double min_edge = math::min(csg_min_input_edge(a), csg_min_input_edge(b));
	double base_eps = math::max(1e-9, 1e-8 * diag);
	double pool_eps = min_edge < double::max
		? math::max(1e-12, math::min(base_eps, min_edge * 0.05))
		: base_eps;
	double plane_eps = math::min(pool_eps * 0.1, math::max(1e-10, 1e-9 * diag));

	CsgVertPool pool;
	pool.tinit(a.verts.len() + b.verts.len() + 64, pool_eps);

	List {CsgTri} tris_a = csg_triangulate_mesh(a, { 0, 0, 0 }, a.smooth_shading, a.smooth_angle_deg, &pool);
	List {CsgTri} tris_b = csg_triangulate_mesh(b, b_offset, a.smooth_shading, a.smooth_angle_deg, &pool);
	if (tris_a.len() == 0 || tris_b.len() == 0) return CSG_INVALID_INPUT~;

	CsgBvh bvh_a = csg_bvh_build(&pool, tris_a.array_view());
	CsgBvh bvh_b = csg_bvh_build(&pool, tris_b.array_view());

	double bvh_pad = math::max(1e-8, 1e-7 * diag);
	List {CsgTriPair} pairs;
	pairs.tinit(tris_a.len() + tris_b.len() + 32);
	csg_bvh_find_pairs(&bvh_a, &bvh_b, tris_a.array_view(), tris_b.array_view(), bvh_pad, &pairs);

	CsgTriAcc acc_a;
	acc_a.tinit(tris_a.len());
	CsgTriAcc acc_b;
	acc_b.tinit(tris_b.len());

	foreach (pr : pairs)
	{
		csg_intersect_tri_pair(
			&pool,
			pr.ia, tris_a[pr.ia],
			pr.ib, tris_b[pr.ib],
			plane_eps,
			&acc_a, &acc_b);
	}

	// Intra-triangle crossing & near-collinear cleanup + neighbor outer-edge split propagation.
	CsgEdgeSplits splits_a;
	splits_a.tinit(pairs.len() + 32);
	CsgEdgeSplits splits_b;
	splits_b.tinit(pairs.len() + 32);

	List {uint} work_pts;
	work_pts.tinit(32);
	List {CsgWorkSeg} work_segs;
	work_segs.tinit(32);

	for (int iter = 0; iter < 5; iter++)
	{
		bool new_pts = false;
		for (sz ia = 0; ia < tris_a.len(); ia++)
		{
			if (csg_cleanup_tri_pslg(&pool, ia, tris_a[ia], &acc_a, tris_b.array_view(), &acc_b, &work_pts, &work_segs))
			{
				new_pts = true;
			}
		}
		for (sz ib = 0; ib < tris_b.len(); ib++)
		{
			if (csg_cleanup_tri_pslg(&pool, ib, tris_b[ib], &acc_b, tris_a.array_view(), &acc_a, &work_pts, &work_segs))
			{
				new_pts = true;
			}
		}

		bool added_a = csg_collect_edge_splits(&pool, tris_a.array_view(), &acc_a, &splits_a);
		bool added_b = csg_collect_edge_splits(&pool, tris_b.array_view(), &acc_b, &splits_b);
		csg_propagate_edge_splits(tris_a.array_view(), &acc_a, &splits_a);
		csg_propagate_edge_splits(tris_b.array_view(), &acc_b, &splits_b);

		if (!new_pts && !added_a && !added_b) break;
	}

	// Retriangulate every touched triangle via 2D CDT.
	List {CsgSubTri} sub_a;
	sub_a.tinit(tris_a.len() * 2 + 16);
	csg_retriangulate_mesh(&pool, tris_a.array_view(), &acc_a, &splits_a, &sub_a)!;

	List {CsgSubTri} sub_b;
	sub_b.tinit(tris_b.len() * 2 + 16);
	csg_retriangulate_mesh(&pool, tris_b.array_view(), &acc_b, &splits_b, &sub_b)!;

	// Classify sub-triangles and assemble output PolyMesh with compacted vertices.
	PolyMesh out;
	out.init_like(a, allocator);

	uint[] remap = alloc::new_array(tmem, uint, pool.verts.len());
	foreach (&r : remap) *r = uint::max;

	List {int} bvh_stack;
	bvh_stack.tinit(128);

	foreach (st : sub_a)
	{
		CsgTriClass cls = csg_classify_subtri(&pool, st, tris_b.array_view(), &bvh_b, diag, &bvh_stack);
		if (!csg_keep_from_a(op, cls)) continue;
		uint[3] tri;
		for (int k = 0; k < 3; k++)
		{
			uint gid = st.v[k];
			if (remap[gid] == uint::max) remap[gid] = out.add_vert(pool.verts[(sz)gid]);
			tri[k] = remap[gid];
		}
		out.add_face(tri[..], st.mat, st.smooth_mode, st.smooth_angle_deg, st.uv_weight, st.region_id);
	}

	foreach (st : sub_b)
	{
		CsgTriClass cls = csg_classify_subtri(&pool, st, tris_a.array_view(), &bvh_a, diag, &bvh_stack);
		bool flip = false;
		if (!csg_keep_from_b(op, cls, &flip)) continue;
		uint[3] tri;
		for (int k = 0; k < 3; k++)
		{
			uint gid = st.v[k];
			if (remap[gid] == uint::max) remap[gid] = out.add_vert(pool.verts[(sz)gid]);
			tri[k] = remap[gid];
		}
		RegionId mapped_rid = out.remap_region_from(b, st.region_id);
		if (flip)
		{
			out.add_face({ tri[0], tri[2], tri[1] }, st.mat, st.smooth_mode, st.smooth_angle_deg, st.uv_weight, mapped_rid);
		}
		else
		{
			out.add_face(tri[..], st.mat, st.smooth_mode, st.smooth_angle_deg, st.uv_weight, mapped_rid);
		}
	}

	return out;
}

// --- Public API ---

<*
 Compute a manifold CSG boolean operation (`UNION`, `SUBTRACT`, or `INTERSECT`) between
 two closed double-precision meshes `a` and `b`.

 Preserves per-face material IDs from both inputs as well as `a`'s `smooth_shading`,
 `smooth_angle_deg`, and `pivot`. Uses a disjoint-AABB fast path, exact coplanar/transverse
 arrangement with zero T-junctions, deterministic micro-jitter fallback on grazing
 degeneracies, and optional coplanar face merging (`opts.merge_coplanar`).

 @param [&in] a : "Primary mesh operand"
 @param [&in] b : "Secondary mesh operand"
 @param op : "Boolean operation (`UNION`, `SUBTRACT`, or `INTERSECT`)"
 @param opts : "Coplanar merge and input validation options"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned resulting `PolyMesh` (may be empty for `SUBTRACT` or `INTERSECT`)"
 @return? CSG_INVALID_INPUT, CSG_NON_MANIFOLD_INPUT, CSG_FAILED
*>
fn PolyMesh? op_boolean(
	PolyMesh* a,
	PolyMesh* b,
	BoolOp op,
	BoolOptions opts = { .merge_coplanar = true, .coplanar_tol_deg = 0.5, .require_watertight_input = true },
	Allocator allocator = mem)
{
	if (!math::is_finite(opts.coplanar_tol_deg) || opts.coplanar_tol_deg < 0.0)
	{
		return CSG_INVALID_INPUT~;
	}
	bool a_empty = a.is_empty();
	bool b_empty = b.is_empty();
	if (a_empty || b_empty)
	{
		switch (op)
		{
			case UNION:
				if (!a_empty) return a.clone(allocator);
				if (!b_empty) return b.clone(allocator);
				PolyMesh empty_u;
				empty_u.init_like(a, allocator);
				empty_u.uvs_auto = false;
				return empty_u;
			case SUBTRACT:
				if (!a_empty && b_empty) return a.clone(allocator);
				PolyMesh empty_s;
				empty_s.init_like(a, allocator);
				empty_s.uvs_auto = false;
				return empty_s;
			case INTERSECT:
				PolyMesh empty_i;
				empty_i.init_like(a, allocator);
				empty_i.uvs_auto = false;
				return empty_i;
		}
	}

	if (opts.require_watertight_input)
	{
		MeshInvariants inv_a = check_invariants(a);
		MeshInvariants inv_b = check_invariants(b);
		if (!inv_a.ok || !inv_b.ok) return CSG_NON_MANIFOLD_INPUT~;
	}
	else
	{
		foreach (v : a.verts)
		{
			if (!kmath::is_finite_vec3d(v)) return CSG_INVALID_INPUT~;
		}
		foreach (v : b.verts)
		{
			if (!kmath::is_finite_vec3d(v)) return CSG_INVALID_INPUT~;
		}
	}

	Aabb3d box_a = a.aabb();
	Aabb3d box_b = b.aabb();
	Aabb3d box_all = box_a;
	box_all.merge(box_b);
	double diag = box_all.diagonal();
	double fast_pad = 1e-7 * math::max(1.0, diag);

	// Disjoint AABB fast path (flush/touching meshes fall through to coplanar CSG).
	if (!box_a.overlaps_padded(box_b, fast_pad))
	{
		switch (op)
		{
			case UNION:
				PolyMesh[2] parts = { *a, *b };
				PolyMesh merged = op_merge(parts[..], allocator);
				merged.collider = a.collider;
				merged.extras.clear();
				merged.extras.merge_from(&a.extras);
				return merged;
			case SUBTRACT:
				PolyMesh sub_out = a.clone(allocator);
				if ((a.has_uvs() || b.has_uvs()) && !sub_out.is_empty() && sub_out.uvs.len() == 0)
				{
					sub_out.fill_default_box_uvs(1.0);
				}
				return sub_out;
			case INTERSECT:
				PolyMesh empty;
				empty.init_like(a, allocator);
				empty.uvs_auto = false;
				return empty;
		}
	}

	double jscale = math::max(1e-3, diag);
	Vec3d[3] jitters = {
		{ 0.0, 0.0, 0.0 },
		{ 1.37e-7 * jscale, 2.11e-7 * jscale, -1.73e-7 * jscale },
		{ 6.85e-7 * jscale, 1.055e-6 * jscale, -8.65e-7 * jscale },
	};

	PolyMesh raw;
	bool succeeded = false;

	foreach (jitter : jitters)
	{
		PolyMesh? attempt = csg_boolean_attempt(a, b, op, jitter, diag, allocator);
		if (catch attempt) continue;

		if (attempt.faces.len() == 0)
		{
			if (op == UNION)
			{
				attempt.free();
				continue;
			}
			raw = attempt;
			succeeded = true;
			break;
		}

		MeshInvariants inv = check_invariants(&attempt);
		if (inv.ok)
		{
			raw = attempt;
			succeeded = true;
			break;
		}
		attempt.free();
	}

	if (!succeeded) return CSG_FAILED~;

	if (opts.merge_coplanar && raw.faces.len() > 0)
	{
		PolyMesh merged = op_merge_coplanar(&raw, opts.coplanar_tol_deg, allocator);
		MeshInvariants inv_m = check_invariants(&merged);
		if (inv_m.ok)
		{
			raw.free();
			raw = merged;
		}
		else
		{
			merged.free();
		}
	}

	if (raw.is_empty())
	{
		raw.uvs.clear();
		raw.uvs_auto = false;
	}
	else if ((a.has_uvs() || b.has_uvs()) && raw.uvs.len() == 0)
	{
		raw.fill_default_box_uvs(1.0);
	}

	return raw;
}

<*
 Compute the CSG union (`a ∪ b`) with default options.

 @param [&in] a : "Primary mesh operand"
 @param [&in] b : "Secondary mesh operand"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned union mesh"
 @return? op_boolean!
*>
fn PolyMesh? op_bool_union(PolyMesh* a, PolyMesh* b, Allocator allocator = mem)
{
	return op_boolean(a, b, UNION, allocator: allocator);
}

<*
 Compute the CSG difference (`a \ b`) with default options.

 @param [&in] a : "Base mesh"
 @param [&in] b : "Cutter mesh to subtract"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned subtracted mesh (may be empty if `a` lies inside `b`)"
 @return? op_boolean!
*>
fn PolyMesh? op_bool_subtract(PolyMesh* a, PolyMesh* b, Allocator allocator = mem)
{
	return op_boolean(a, b, SUBTRACT, allocator: allocator);
}

<*
 Compute the CSG intersection (`a ∩ b`) with default options.

 @param [&in] a : "Primary mesh operand"
 @param [&in] b : "Secondary mesh operand"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned intersection mesh (may be empty if disjoint)"
 @return? op_boolean!
*>
fn PolyMesh? op_bool_intersect(PolyMesh* a, PolyMesh* b, Allocator allocator = mem)
{
	return op_boolean(a, b, INTERSECT, allocator: allocator);
}

<*
 Apply `op` between `base` and translated copies of `cutter` at each position in `offsets`.

 For `UNION` and `SUBTRACT`, greedily groups `offsets` into disjoint batches whose translated
 cutter AABBs do not overlap, merges each batch via `op_merge`, and executes a single `op_boolean`
 per batch. For `INTERSECT`, evaluates offsets sequentially (`base ∩ c0 ∩ c1 ∩ ...`) and stops
 early as soon as the intersection becomes empty. Returns a clone of `base` when `offsets` is empty.

 @param [&in] base : "Base mesh"
 @param [&in] cutter : "Cutter mesh instanced at each offset"
 @param [in] offsets : "World-space translation offsets for each cutter instance"
 @param op : "Boolean operation (`UNION`, `SUBTRACT`, or `INTERSECT`)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned resulting `PolyMesh`"
 @return? CSG_INVALID_INPUT, CSG_NON_MANIFOLD_INPUT, CSG_FAILED
*>
fn PolyMesh? op_bool_batch(
	PolyMesh* base,
	PolyMesh* cutter,
	Vec3d[] offsets,
	BoolOp op,
	Allocator allocator = mem) => @pool()
{
	foreach (off : offsets)
	{
		if (!kmath::is_finite_vec3d(off)) return CSG_INVALID_INPUT~;
	}
	if (offsets.len == 0) return base.clone(allocator);

	bool base_empty = base.is_empty();
	bool cutter_empty = cutter.is_empty();
	if (!base_empty && !check_invariants(base).ok)
	{
		return CSG_NON_MANIFOLD_INPUT~;
	}
	if (!cutter_empty && !check_invariants(cutter).ok)
	{
		return CSG_NON_MANIFOLD_INPUT~;
	}
	if (cutter_empty)
	{
		if (op == INTERSECT)
		{
			PolyMesh empty;
			empty.init_like(base, allocator);
			empty.uvs_auto = false;
			return empty;
		}
		return base.clone(allocator);
	}
	if (base_empty && op != UNION)
	{
		PolyMesh empty;
		empty.init_like(base, allocator);
		empty.uvs_auto = false;
		return empty;
	}

	PolyMesh cur = base.clone(allocator);
	defer catch cur.free();

	// INTERSECT is not distributive over disjoint cutter unions: evaluate sequentially.
	if (op == INTERSECT)
	{
		foreach (off : offsets)
		{
			if (cur.faces.len() == 0) break;
			PolyMesh moved = cutter.clone(allocator);
			defer moved.free();
			op_move(&moved, off.x, off.y, off.z);
			PolyMesh next = op_boolean(&cur, &moved, INTERSECT, allocator: allocator)!;
			cur.free();
			cur = next;
		}
		return cur;
	}

	Aabb3d cutter_box = cutter.aabb();
	double pad = 1e-6 * math::max(1.0, cutter_box.diagonal());

	bool[] assigned = alloc::new_array(tmem, bool, offsets.len);
	List {sz} batch_idx;
	batch_idx.tinit(offsets.len);
	List {Aabb3d} batch_boxes;
	batch_boxes.tinit(offsets.len);

	sz remaining = offsets.len;
	while (remaining > 0)
	{
		batch_idx.clear();
		batch_boxes.clear();

		for CAND: (sz i = 0; i < offsets.len; i++)
		{
			if (assigned[i]) continue;
			Vec3d off = offsets[i];
			Aabb3d cand = {
				.min = cutter_box.min + off,
				.max = cutter_box.max + off,
				.valid = true,
			};
			foreach (existing : batch_boxes)
			{
				if (cand.overlaps_padded(existing, pad)) continue CAND;
			}
			assigned[i] = true;
			remaining--;
			batch_idx.push(i);
			batch_boxes.push(cand);
		}

		// Build merged disjoint cutter batch using `op_merge`.
		PolyMesh[] copies = alloc::new_array(tmem, PolyMesh, batch_idx.len());
		for (sz k = 0; k < batch_idx.len(); k++)
		{
			copies[k] = cutter.clone(allocator);
			Vec3d off = offsets[batch_idx[k]];
			op_move(&copies[k], off.x, off.y, off.z);
		}
		PolyMesh batch_mesh = op_merge(copies, allocator);
		for (sz k = 0; k < copies.len; k++) copies[k].free();
		defer batch_mesh.free();

		if (cur.faces.len() == 0)
		{
			if (op == UNION)
			{
				PolyMesh next = batch_mesh.clone(allocator);
				next.smooth_shading = base.smooth_shading;
				next.smooth_angle_deg = base.smooth_angle_deg;
				next.pivot = base.pivot;
				next.collider = base.collider;
				next.extras.clear();
				next.extras.merge_from(&base.extras);
				cur.free();
				cur = next;
				continue;
			}
			break;
		}

		PolyMesh next = op_boolean(&cur, &batch_mesh, op, allocator: allocator)!;
		cur.free();
		cur = next;
	}

	if (cur.is_empty())
	{
		cur.uvs.clear();
		cur.uvs_auto = false;
	}
	else if ((base.has_uvs() || cutter.has_uvs()) && cur.uvs.len() == 0)
	{
		cur.fill_default_box_uvs(1.0);
	}

	return cur;
}
