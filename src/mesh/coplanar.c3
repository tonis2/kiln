<*
 Coplanar face simplification and clean polygon merging for `PolyMesh`.

 Merges coplanar, same-material connected regions into convex n-gons (safe for fan
 triangulation) or minimal hole-bridged ear-clipped triangles while collapsing global
 degree-2 collinear region-boundary chains with zero T-junctions.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

const double COPL_PLANE_TOL_REL @local = 1e-6;
const double COPL_COLLINEAR_TOL @local = 1e-7;
const double COPL_EAR_MIN_AREA2 @local = 2.5e-12;
const double COPL_BRIDGE_ANGLE_EPS @local = 1e-9;
const double COPL_CONVEX_TURN_EPS @local = 1e-12;
const double COPL_EAR_EDGE_TOL @local = 1e-12;

struct CoplEdge @local
{
	uint lo;
	uint hi;
	sz fwd_face;
	sz rev_face;
	uint fwd_count;
	uint rev_count;
}

struct CoplBEdge @local
{
	uint a;
	uint b;
	sz reg_lo;
	sz reg_hi;
}

struct CoplHalfEdge @local
{
	uint a;
	uint b;
}

struct CoplPt2 @local
{
	Vec2d p;
	uint id;
}

struct CoplLoop @local
{
	sz start;
	sz count;
	double area2;
	sz parent_outer;
}

struct CoplSpan @local
{
	sz start;
	sz count;
}

struct CoplFrame @local
{
	Vec3d origin;
	Vec3d u_axis;
	Vec3d v_axis;
	Vec3d normal;
}

struct CoplEdgeBal @local
{
	uint fwd;
	uint rev;
}

fn ulong copl_edge_key(uint a, uint b) @local @inline
{
	uint lo = a < b ? a : b;
	uint hi = a < b ? b : a;
	return ((ulong)lo << 32) | (ulong)hi;
}

fn ulong copl_dir_edge_key(uint a, uint b) @local @inline
{
	return ((ulong)a << 32) | (ulong)b;
}

fn Vec2d copl_project(CoplFrame f, Vec3d p) @local @inline
{
	Vec3d d = p - f.origin;
	return { d.dot(f.u_axis), d.dot(f.v_axis) };
}

fn double copl_ring_area2(Vec2d[] pts) @local
{
	if (pts.len < 3) return 0.0;
	double area2 = 0.0;
	sz n = pts.len;
	for (sz i = 0; i < n; i++)
	{
		area2 += pts[i].cross(pts[(i + 1) % n]);
	}
	return area2;
}

// Sort face indices by descending area so each coplanar region anchors on its best-conditioned face.
fn void copl_sort_faces_by_area_desc(sz[] order, double[] areas) @local
{
	sz n = order.len;
	if (n < 2) return;

	// Build min-heap by area so popping places largest areas at the front after reversal,
	// or build max-heap with inverted comparator so smallest ends up at the back.
	for (sz start = n / 2 - 1; start >= 0; start--)
	{
		sz root = start;
		while (true)
		{
			sz child = root * 2 + 1;
			if (child >= n) break;
			if (child + 1 < n && areas[order[child + 1]] < areas[order[child]])
			{
				child++;
			}
			if (areas[order[child]] < areas[order[root]])
			{
				sz tmp = order[root];
				order[root] = order[child];
				order[child] = tmp;
				root = child;
			}
			else
			{
				break;
			}
		}
	}

	for (sz end = n - 1; end > 0; end--)
	{
		sz tmp = order[0];
		order[0] = order[end];
		order[end] = tmp;

		sz root = 0;
		while (true)
		{
			sz child = root * 2 + 1;
			if (child >= end) break;
			if (child + 1 < end && areas[order[child + 1]] < areas[order[child]])
			{
				child++;
			}
			if (areas[order[child]] < areas[order[root]])
			{
				sz t = order[root];
				order[root] = order[child];
				order[child] = t;
				root = child;
			}
			else
			{
				break;
			}
		}
	}
}

fn bool copl_face_on_plane(PolyMesh* m, sz fi, Vec3d plane_n, Vec3d plane_origin, double tol) @local
{
	uint[] loop = m.face_indices(fi);
	foreach (vi : loop)
	{
		if (math::abs(plane_n.dot(m.verts[vi] - plane_origin)) > tol) return false;
	}
	return true;
}

// Simplify an open degree-2 polyline chain between distinct anchors with Douglas-Peucker,
// refusing any collapse that would duplicate an already active region-boundary edge.
fn void copl_simplify_open_chain(
	PolyMesh* m,
	uint[] chain,
	bool[] drop_vert,
	HashMap {ulong, bool}* used_edges,
	List {CoplSpan}* stack) @local
{
	if (chain.len < 3) return;
	stack.clear();
	stack.push({ .start = 0, .count = chain.len - 1 });

	while (stack.len() > 0)
	{
		CoplSpan seg = stack.pop()!!;
		sz lo = seg.start;
		sz hi = seg.count;
		if (hi - lo < 2) continue;

		Vec3d pa = m.verts[chain[lo]];
		Vec3d pb = m.verts[chain[hi]];
		Vec3d ab = pb - pa;
		double seg_len = ab.length();

		if (seg_len <= 1e-15)
		{
			sz mid = lo + (hi - lo) / 2;
			stack.push({ .start = lo, .count = mid });
			stack.push({ .start = mid, .count = hi });
			continue;
		}

		Vec3d dir = ab / seg_len;
		double max_dist = -1.0;
		sz best_k = lo + (hi - lo) / 2;
		double prev_t = 0.0;
		bool monotone = true;
		sz non_mono_k = best_k;

		for (sz k = lo + 1; k < hi; k++)
		{
			Vec3d d = m.verts[chain[k]] - pa;
			double t = d.dot(dir);
			if (t <= prev_t || t >= seg_len)
			{
				if (monotone)
				{
					monotone = false;
					non_mono_k = k;
				}
			}
			prev_t = t;

			double dist;
			if (t < 0.0)
			{
				dist = d.length();
			}
			else if (t > seg_len)
			{
				dist = (m.verts[chain[k]] - pb).length();
			}
			else
			{
				dist = (d - dir * t).length();
			}

			if (dist > max_dist)
			{
				max_dist = dist;
				best_k = k;
			}
		}

		if (monotone && max_dist <= COPL_COLLINEAR_TOL * seg_len)
		{
			ulong key = copl_edge_key(chain[lo], chain[hi]);
			if (!used_edges.has_key(key))
			{
				(*used_edges)[key] = true;
				for (sz k = lo + 1; k < hi; k++)
				{
					drop_vert[chain[k]] = true;
				}
				continue;
			}
			sz mid = lo + (hi - lo) / 2;
			stack.push({ .start = lo, .count = mid });
			stack.push({ .start = mid, .count = hi });
			continue;
		}

		sz split = (max_dist > 0.0) ? best_k : non_mono_k;
		stack.push({ .start = lo, .count = split });
		stack.push({ .start = split, .count = hi });
	}
}

fn double copl_point_seg_dist_sq_3d(Vec3d p, Vec3d a, Vec3d b) @local
{
	Vec3d ab = b - a;
	double len_sq = ab.dot(ab);
	if (len_sq <= 1e-30) return (p - a).length_sq();
	double t = math::clamp((p - a).dot(ab) / len_sq, 0.0, 1.0);
	Vec3d proj = a + ab * t;
	return (p - proj).length_sq();
}

// Ensure at least 3 distinct vertices survive on a closed loop by un-dropping the vertex
// farthest from the chord between the two diameter anchors if needed.
fn void copl_ensure_min_cycle_verts(PolyMesh* m, uint[] cycle, sz a_idx, sz b_idx, bool[] drop_vert) @local
{
	sz kept = 0;
	foreach (v : cycle)
	{
		if (!drop_vert[v]) kept++;
	}
	if (kept >= 3) return;

	Vec3d pa = m.verts[cycle[a_idx]];
	Vec3d pb = m.verts[cycle[b_idx]];
	sz best = cycle.len;
	double best_d = -1.0;
	for (sz i = 0; i < cycle.len; i++)
	{
		if (!drop_vert[cycle[i]]) continue;
		double d = copl_point_seg_dist_sq_3d(m.verts[cycle[i]], pa, pb);
		if (d > best_d)
		{
			best_d = d;
			best = i;
		}
	}
	if (best < cycle.len) drop_vert[cycle[best]] = false;
}

// Simplify all global degree-2 collinear chains in the region-boundary graph simultaneously.
fn void copl_mark_collinear_verts(
	PolyMesh* m,
	CoplBEdge[] bedges,
	bool[] vert_pinned,
	bool[] drop_vert) @local
{
	sz nv = m.verts.len();
	uint[] bdeg = alloc::new_array(tmem, uint, nv);
	sz[] v_be0 = alloc::new_array(tmem, sz, nv);
	sz[] v_be1 = alloc::new_array(tmem, sz, nv);
	for (sz i = 0; i < nv; i++)
	{
		v_be0[i] = -1;
		v_be1[i] = -1;
	}

	HashMap {ulong, bool} used_edges;
	used_edges.tinit(bedges.len * 2 + 16);

	foreach (bi, e : bedges)
	{
		used_edges[copl_edge_key(e.a, e.b)] = true;
		if (bdeg[e.a] == 0) { v_be0[e.a] = bi; }
		else if (bdeg[e.a] == 1) { v_be1[e.a] = bi; }
		bdeg[e.a]++;

		if (bdeg[e.b] == 0) { v_be0[e.b] = bi; }
		else if (bdeg[e.b] == 1) { v_be1[e.b] = bi; }
		bdeg[e.b]++;
	}

	bool[] is_anchor = alloc::new_array(tmem, bool, nv);
	for (sz v = 0; v < nv; v++)
	{
		if (bdeg[v] == 0) continue;
		if (bdeg[v] != 2 || vert_pinned[v])
		{
			is_anchor[v] = true;
			continue;
		}
		CoplBEdge e0 = bedges[v_be0[v]];
		CoplBEdge e1 = bedges[v_be1[v]];
		if (e0.reg_lo != e1.reg_lo || e0.reg_hi != e1.reg_hi || e0.reg_lo == -2)
		{
			is_anchor[v] = true;
		}
	}

	bool[] visited = alloc::new_array(tmem, bool, bedges.len);
	List {uint} chain;
	chain.tinit(64);
	List {CoplSpan} stack;
	stack.tinit(64);

	// Pass 1: open chains anchored at one or two non-degree-2 vertices.
	foreach (bi, e : bedges)
	{
		if (visited[bi]) continue;
		if (!is_anchor[e.a] && !is_anchor[e.b]) continue;

		uint start_v = is_anchor[e.a] ? e.a : e.b;
		uint cur_v = (start_v == e.a) ? e.b : e.a;
		visited[bi] = true;

		chain.clear();
		chain.push(start_v);
		chain.push(cur_v);

		sz prev_bi = bi;
		while (!is_anchor[cur_v])
		{
			sz next_bi = (v_be0[cur_v] == prev_bi) ? v_be1[cur_v] : v_be0[cur_v];
			if (next_bi < 0 || visited[next_bi]) break;
			visited[next_bi] = true;
			CoplBEdge ne = bedges[next_bi];
			uint next_v = (ne.a == cur_v) ? ne.b : ne.a;
			chain.push(next_v);
			prev_bi = next_bi;
			cur_v = next_v;
		}

		if (chain.len() < 3) continue;

		if (chain[0] == chain[^1])
		{
			// Teardrop loop anchored at one vertex: split at the farthest vertex from the anchor.
			sz n_ring = chain.len() - 1;
			if (n_ring <= 3) continue;
			Vec3d p0 = m.verts[chain[0]];
			sz far = 1;
			double best_d = -1.0;
			for (sz i = 1; i < n_ring; i++)
			{
				double d = (m.verts[chain[i]] - p0).length_sq();
				if (d > best_d)
				{
					best_d = d;
					far = i;
				}
			}
			copl_simplify_open_chain(m, chain.array_view()[0..far], drop_vert, &used_edges, &stack);
			copl_simplify_open_chain(m, chain.array_view()[far..n_ring], drop_vert, &used_edges, &stack);
			copl_ensure_min_cycle_verts(m, chain.array_view()[:n_ring], 0, far, drop_vert);
		}
		else
		{
			copl_simplify_open_chain(m, chain.array_view(), drop_vert, &used_edges, &stack);
		}
	}

	// Pass 2: pure closed cycles of degree-2 vertices (e.g. open planar sheets).
	List {uint} half;
	half.tinit(64);
	foreach (bi, e : bedges)
	{
		if (visited[bi]) continue;

		uint start_v = e.a;
		uint cur_v = e.b;
		visited[bi] = true;

		chain.clear();
		chain.push(start_v);
		sz prev_bi = bi;
		while (cur_v != start_v)
		{
			chain.push(cur_v);
			sz next_bi = (v_be0[cur_v] == prev_bi) ? v_be1[cur_v] : v_be0[cur_v];
			if (next_bi < 0 || visited[next_bi]) break;
			visited[next_bi] = true;
			CoplBEdge ne = bedges[next_bi];
			cur_v = (ne.a == cur_v) ? ne.b : ne.a;
			prev_bi = next_bi;
		}

		sz m_len = chain.len();
		if (m_len <= 3) continue;

		// Two-step diameter heuristic always lands on true non-collinear corners.
		sz i1 = 0;
		double best1 = -1.0;
		Vec3d p0 = m.verts[chain[0]];
		for (sz i = 1; i < m_len; i++)
		{
			double d = (m.verts[chain[i]] - p0).length_sq();
			if (d > best1)
			{
				best1 = d;
				i1 = i;
			}
		}

		sz i0 = i1;
		double best0 = -1.0;
		Vec3d p1 = m.verts[chain[i1]];
		for (sz i = 0; i < m_len; i++)
		{
			double d = (m.verts[chain[i]] - p1).length_sq();
			if (d > best0)
			{
				best0 = d;
				i0 = i;
			}
		}
		if (i0 == i1) continue;

		half.clear();
		for (sz k = i0; ; k = (k + 1) % m_len)
		{
			half.push(chain[k]);
			if (k == i1) break;
		}
		copl_simplify_open_chain(m, half.array_view(), drop_vert, &used_edges, &stack);

		half.clear();
		for (sz k = i1; ; k = (k + 1) % m_len)
		{
			half.push(chain[k]);
			if (k == i0) break;
		}
		copl_simplify_open_chain(m, half.array_view(), drop_vert, &used_edges, &stack);

		copl_ensure_min_cycle_verts(m, chain.array_view(), i0, i1, drop_vert);
	}
}

// Exact-sign boundary-inclusive test for point `p` inside triangle `(a, b, c)` (any winding).
fn bool copl_point_in_tri_exact(Vec2d p, Vec2d a, Vec2d b, Vec2d c) @local
{
	double o = kmath::orient2d(a, b, c);
	if (o == 0.0)
	{
		if (kmath::orient2d(a, c, p) != 0.0) return false;
		double min_x = math::min(a.x, math::min(b.x, c.x));
		double max_x = math::max(a.x, math::max(b.x, c.x));
		double min_y = math::min(a.y, math::min(b.y, c.y));
		double max_y = math::max(a.y, math::max(b.y, c.y));
		return p.x >= min_x && p.x <= max_x && p.y >= min_y && p.y <= max_y;
	}
	double d1 = kmath::orient2d(a, b, p);
	double d2 = kmath::orient2d(b, c, p);
	double d3 = kmath::orient2d(c, a, p);
	if (o > 0.0) return d1 >= 0.0 && d2 >= 0.0 && d3 >= 0.0;
	return d1 <= 0.0 && d2 <= 0.0 && d3 <= 0.0;
}

// Boundary-padded containment test for CCW ear `(a, b, c)` so rotated-plane collinear vertices
// sitting within `edge_tol` of diagonal `c -> a` still block invalid ears.
fn bool copl_ear_contains_pt(Vec2d p, Vec2d a, Vec2d b, Vec2d c, double edge_tol) @local
{
	double d1 = kmath::orient2d(a, b, p);
	double d2 = kmath::orient2d(b, c, p);
	double d3 = kmath::orient2d(c, a, p);
	if (edge_tol <= 0.0)
	{
		return d1 >= 0.0 && d2 >= 0.0 && d3 >= 0.0;
	}
	return d1 >= -edge_tol * (b - a).length()
		&& d2 >= -edge_tol * (c - b).length()
		&& d3 >= -edge_tol * (a - c).length();
}

// True when ray `v -> target` lies in the interior wedge of CCW corner `prev -> v -> next`.
fn bool copl_in_wedge(Vec2d prev, Vec2d v, Vec2d next, Vec2d target, bool strict) @local
{
	double turn = kmath::orient2d(prev, v, next);
	double c1 = kmath::orient2d(prev, v, target);
	double c2 = kmath::orient2d(v, next, target);
	bool convex = turn > 0.0 || (turn == 0.0 && (v - prev).dot(next - v) >= 0.0);
	if (strict)
	{
		if (convex) return c1 > 0.0 && c2 > 0.0;
		return c1 > 0.0 || c2 > 0.0 || (c1 == 0.0 && c2 == 0.0 && (target - v).dot(prev - v) < 0.0);
	}
	if (convex) return c1 >= 0.0 && c2 >= 0.0;
	return c1 >= 0.0 || c2 >= 0.0;
}

// Exact division-free ray-casting point-in-polygon test in 2D.
fn bool copl_point_in_poly(Vec2d p, Vec2d[] poly) @local
{
	bool inside = false;
	sz n = poly.len;
	for (sz i = 0; i < n; i++)
	{
		Vec2d a = poly[i];
		Vec2d b = poly[(i + 1) % n];
		bool a_above = a.y > p.y;
		bool b_above = b.y > p.y;
		if (a_above == b_above) continue;
		double o = kmath::orient2d(a, b, p);
		if (b_above ? (o > 0.0) : (o < 0.0))
		{
			inside = !inside;
		}
	}
	return inside;
}

fn void copl_insert_pt2(CoplPt2[] buf, sz* count, sz index, CoplPt2 value) @local
{
	for (sz i = *count; i > index; i--)
	{
		buf[i] = buf[i - 1];
	}
	buf[index] = value;
	*count += 1;
}

fn void copl_remove_pt2(CoplPt2[] buf, sz* count, sz index) @local
{
	for (sz i = index; i + 1 < *count; i++)
	{
		buf[i] = buf[i + 1];
	}
	*count -= 1;
}

fn void copl_splice_hole(CoplPt2[] outer, sz* outer_count, CoplPt2[] hole, sz start, sz visible) @local
{
	sz m = hole.len;
	CoplPt2 bridge_outer = outer[visible];
	CoplPt2 bridge_hole = hole[start];
	sz at = visible + 1;
	for (sz j = 0; j < m; j++)
	{
		copl_insert_pt2(outer, outer_count, at + j, hole[(start + j) % m]);
	}
	copl_insert_pt2(outer, outer_count, at + m, bridge_hole);
	copl_insert_pt2(outer, outer_count, at + m + 1, bridge_outer);
}

// Pick the occurrence of `target_id` in `outer` whose local interior wedge faces `target_pt`.
fn sz copl_pick_wedge_occurrence(CoplPt2[] outer, sz n, sz fallback_idx, uint target_id, Vec2d target_pt) @local
{
	for (sz k = 0; k < n; k++)
	{
		if (outer[k].id != target_id) continue;
		if (copl_in_wedge(outer[(k + n - 1) % n].p, outer[k].p, outer[(k + 1) % n].p, target_pt, true))
		{
			return k;
		}
	}
	for (sz k = 0; k < n; k++)
	{
		if (outer[k].id != target_id) continue;
		if (copl_in_wedge(outer[(k + n - 1) % n].p, outer[k].p, outer[(k + 1) % n].p, target_pt, false))
		{
			return k;
		}
	}
	return fallback_idx;
}

// Bridge one CW hole into the CCW working ring using exact rightward ray visibility.
fn void copl_bridge_hole(CoplPt2[] outer, sz* outer_count, CoplPt2[] hole) @local
{
	sz start = 0;
	for (sz i = 1; i < hole.len; i++)
	{
		if (hole[i].p.x > hole[start].p.x
			|| (hole[i].p.x == hole[start].p.x && hole[i].p.y > hole[start].p.y))
		{
			start = i;
		}
	}
	Vec2d m = hole[start].p;
	uint m_id = hole[start].id;
	sz n = *outer_count;

	// Direct pinch splice if the hole's rightmost vertex already appears on the working ring.
	for (sz k = 0; k < n; k++)
	{
		if (outer[k].id == m_id)
		{
			sz occ = copl_pick_wedge_occurrence(outer, n, k, m_id, hole[(start + 1) % hole.len].p);
			copl_splice_hole(outer, outer_count, hole, start, occ);
			return;
		}
	}

	bool found = false;
	sz edge_at = 0;
	double crossing_x = 0.0;

	for (sz i = 0; i < n; i++)
	{
		Vec2d a = outer[i].p;
		Vec2d b = outer[(i + 1) % n].p;
		if (b.y <= a.y) continue;
		if (m.y < a.y || m.y > b.y) continue;
		if (kmath::orient2d(a, b, m) <= 0.0) continue;

		double ix;
		if (m.y == a.y) { ix = a.x; }
		else if (m.y == b.y) { ix = b.x; }
		else { ix = a.x + ((m.y - a.y) / (b.y - a.y)) * (b.x - a.x); }

		if (!found || ix < crossing_x - 1e-12)
		{
			found = true;
			crossing_x = ix;
			edge_at = i;
		}
	}

	if (!found)
	{
		sz nearest = 0;
		double best_d = (outer[0].p - m).length_sq();
		for (sz i = 1; i < n; i++)
		{
			double d = (outer[i].p - m).length_sq();
			if (d < best_d)
			{
				best_d = d;
				nearest = i;
			}
		}
		nearest = copl_pick_wedge_occurrence(outer, n, nearest, outer[nearest].id, m);
		copl_splice_hole(outer, outer_count, hole, start, nearest);
		return;
	}

	sz idx_a = edge_at;
	sz idx_b = (edge_at + 1) % n;
	Vec2d edge_a = outer[idx_a].p;
	Vec2d edge_b = outer[idx_b].p;
	Vec2d crossing = { crossing_x, m.y };

	sz idx_p;
	if (math::abs(m.y - edge_a.y) <= 1e-12)
	{
		idx_p = idx_a;
	}
	else if (math::abs(m.y - edge_b.y) <= 1e-12)
	{
		idx_p = idx_b;
	}
	else if (edge_a.x > edge_b.x + 1e-12)
	{
		idx_p = idx_a;
	}
	else if (edge_b.x > edge_a.x + 1e-12)
	{
		idx_p = idx_b;
	}
	else
	{
		idx_p = (edge_a - m).length_sq() <= (edge_b - m).length_sq() ? idx_a : idx_b;
	}

	Vec2d p_cand = outer[idx_p].p;
	sz visible = idx_p;
	Vec2d to_p = p_cand - m;
	double best_len = to_p.length();
	double best_cos = best_len > 0.0 ? to_p.x / best_len : 1.0;
	double max_x = math::max(crossing.x, p_cand.x);

	for (sz i = 0; i < n; i++)
	{
		if (outer[i].id == outer[idx_p].id || outer[i].id == m_id) continue;
		Vec2d v = outer[i].p;
		if (v.x < m.x - 1e-12 || v.x > max_x + 1e-12) continue;
		if ((v - m).length_sq() <= 1e-24 || (v - p_cand).length_sq() <= 1e-24) continue;
		if (!copl_point_in_tri_exact(v, m, crossing, p_cand)) continue;

		Vec2d to_v = v - m;
		double len = to_v.length();
		if (len <= 1e-12) continue;
		double cosang = to_v.x / len;
		if (cosang > best_cos + COPL_BRIDGE_ANGLE_EPS
			|| (cosang > best_cos - COPL_BRIDGE_ANGLE_EPS && len < best_len))
		{
			best_cos = cosang;
			best_len = len;
			visible = i;
		}
	}

	visible = copl_pick_wedge_occurrence(outer, n, visible, outer[visible].id, m);
	copl_splice_hole(outer, outer_count, hole, start, visible);
}

// Ear-clip a CCW simple polygon (possibly containing bridged slits) into `out_tris`.
fn void copl_ear_clip(List {uint[3]}* out_tris, CoplPt2[] ring) @local
{
	if (ring.len < 3) return;

	CoplPt2[] pts = alloc::new_array(tmem, CoplPt2, ring.len);
	for (sz i = 0; i < ring.len; i++) pts[i] = ring[i];
	sz count = ring.len;

	while (count >= 3)
	{
		// Collapse adjacent duplicate IDs and zero-area bridge hairpins (prev.id == next.id).
		bool simplified = true;
		while (simplified && count >= 3)
		{
			simplified = false;
			for (sz i = 0; i < count; i++)
			{
				sz next = (i + 1) % count;
				if (pts[i].id == pts[next].id)
				{
					copl_remove_pt2(pts, &count, next);
					simplified = true;
					break;
				}
			}
			if (simplified || count < 4) continue;
			for (sz i = 0; i < count; i++)
			{
				sz prev = (i + count - 1) % count;
				sz next = (i + 1) % count;
				if (pts[prev].id == pts[next].id)
				{
					if (next > i)
					{
						copl_remove_pt2(pts, &count, next);
						copl_remove_pt2(pts, &count, i);
					}
					else
					{
						copl_remove_pt2(pts, &count, i);
						copl_remove_pt2(pts, &count, next);
					}
					simplified = true;
					break;
				}
			}
		}

		if (count < 3) break;
		if (count == 3)
		{
			CoplPt2 a = pts[0];
			CoplPt2 b = pts[1];
			CoplPt2 c = pts[2];
			if (a.id != b.id && b.id != c.id && c.id != a.id
				&& kmath::orient2d(a.p, b.p, c.p) > COPL_EAR_MIN_AREA2)
			{
				out_tris.push({ a.id, b.id, c.id });
			}
			break;
		}

		sz m = count;
		sz chosen = m;
		double best_quality = -1.0;
		sz fallback = m;
		double fallback_area2 = 0.0;
		bool pick_best = m <= 64;

		// Two tiers: first with collinearity margin, then exact zero-margin if needed.
		double[2] tols = { COPL_EAR_EDGE_TOL, 0.0 };
		for (sz pass = 0; pass < 2 && chosen == m; pass++)
		{
			double edge_tol = tols[pass];
			double min_area2 = pass == 0 ? COPL_EAR_MIN_AREA2 : 0.0;

			for (sz i = 0; i < m; i++)
			{
				sz prev = (i + m - 1) % m;
				sz next = (i + 1) % m;
				CoplPt2 a = pts[prev];
				CoplPt2 b = pts[i];
				CoplPt2 c = pts[next];
				if (a.id == b.id || b.id == c.id || c.id == a.id) continue;

				double area2 = kmath::orient2d(a.p, b.p, c.p);
				if (area2 <= min_area2) continue;

				// Diagonal must enter the local interior wedge at both endpoints (protects slits/pinches).
				sz prev_prev = (prev + m - 1) % m;
				sz next_next = (next + 1) % m;
				if (pass == 0)
				{
					if (!copl_in_wedge(pts[prev_prev].p, a.p, b.p, c.p, false)) continue;
					if (!copl_in_wedge(b.p, c.p, pts[next_next].p, a.p, false)) continue;
				}

				bool empty = true;
				for (sz j = 0; j < m; j++)
				{
					if (j == prev || j == i || j == next) continue;
					CoplPt2 v = pts[j];
					if (v.id == a.id || v.id == b.id || v.id == c.id) continue;
					if ((v.p - a.p).length_sq() <= 1e-24
						|| (v.p - b.p).length_sq() <= 1e-24
						|| (v.p - c.p).length_sq() <= 1e-24)
					{
						continue;
					}
					if (copl_ear_contains_pt(v.p, a.p, b.p, c.p, edge_tol))
					{
						empty = false;
						break;
					}
				}

				if (empty)
				{
					if (!pick_best)
					{
						chosen = i;
						break;
					}
					double perim_sq = (b.p - a.p).length_sq() + (c.p - b.p).length_sq() + (a.p - c.p).length_sq();
					double q = perim_sq > 0.0 ? area2 / perim_sq : 0.0;
					if (q > best_quality)
					{
						best_quality = q;
						chosen = i;
					}
				}
				else if (pass == 0 && (fallback == m || area2 < fallback_area2))
				{
					fallback = i;
					fallback_area2 = area2;
				}
			}
		}

		if (chosen == m) chosen = fallback != m ? fallback : 0;

		sz prev = (chosen + m - 1) % m;
		sz next = (chosen + 1) % m;
		CoplPt2 a = pts[prev];
		CoplPt2 b = pts[chosen];
		CoplPt2 c = pts[next];
		if (a.id != b.id && b.id != c.id && c.id != a.id
			&& kmath::orient2d(a.p, b.p, c.p) > COPL_EAR_MIN_AREA2)
		{
			out_tris.push({ a.id, b.id, c.id });
		}
		copl_remove_pt2(pts, &count, chosen);
	}
}

// Bridge assigned CW holes (sorted descending by rightmost x) into CCW `outer` and ear-clip.
fn void copl_triangulate_with_holes(
	List {uint[3]}* out_tris,
	CoplPt2[] outer_ring,
	CoplPt2[][] hole_rings) @local
{
	sz total_hole_pts = 0;
	foreach (h : hole_rings) total_hole_pts += h.len;

	sz cap = outer_ring.len + total_hole_pts + hole_rings.len * 2;
	CoplPt2[] work = alloc::new_array(tmem, CoplPt2, cap);
	sz count = outer_ring.len;
	for (sz i = 0; i < outer_ring.len; i++) work[i] = outer_ring[i];

	if (hole_rings.len > 0)
	{
		double[] rightmost = alloc::new_array(tmem, double, hole_rings.len);
		sz[] order = alloc::new_array(tmem, sz, hole_rings.len);

		foreach (i, h : hole_rings)
		{
			double rx = h[0].p.x;
			foreach (pt : h)
			{
				if (pt.p.x > rx) rx = pt.p.x;
			}
			rightmost[i] = rx;
			order[i] = i;
		}

		for (sz i = 1; i < order.len; i++)
		{
			sz key = order[i];
			double key_x = rightmost[key];
			sz j = i;
			while (j > 0 && rightmost[order[j - 1]] < key_x)
			{
				order[j] = order[j - 1];
				j--;
			}
			order[j] = key;
		}

		foreach (idx : order)
		{
			copl_bridge_hole(work, &count, hole_rings[idx]);
		}
	}

	copl_ear_clip(out_tris, work[:count]);
}

// Find a fan apex index making every fan triangle strictly positive-area if `loop` is simple and convex.
// Returns `loop.len` when the loop is concave, self-touching, or has no non-degenerate fan apex.
fn sz copl_find_convex_fan_apex(PolyMesh* m, uint[] loop, Vec2d[] pts, double area2) @local
{
	sz n = loop.len;
	if (n < 3 || area2 <= 2.0 * MIN_FACE_AREA) return n;

	// Reject pinched loops with repeated vertex IDs.
	HashMap {uint, bool} seen;
	seen.tinit(n * 2 + 4);
	foreach (vi : loop)
	{
		if (seen.has_key(vi)) return n;
		seen[vi] = true;
	}

	// Verify weakly convex turns and total exterior turn angle == 2*pi (rejects multi-winding stars).
	double total_turn = 0.0;
	for (sz i = 0; i < n; i++)
	{
		Vec2d a = pts[(i + n - 1) % n];
		Vec2d b = pts[i];
		Vec2d c = pts[(i + 1) % n];
		Vec2d e1 = b - a;
		Vec2d e2 = c - b;
		double l1 = e1.length();
		double l2 = e2.length();
		if (l1 <= 1e-12 || l2 <= 1e-12) return n;

		double o = kmath::orient2d(a, b, c);
		if (o < -COPL_CONVEX_TURN_EPS * l1 * l2) return n;

		double cross = e1.cross(e2);
		double dot = e1.dot(e2);
		double ang = math::atan2(cross, dot);
		if (ang < -1e-6) return n;
		if (ang > 0.0) total_turn += ang;
	}

	if (math::abs(total_turn - 2.0 * math::PI) > 0.1) return n;

	// Search for an apex whose fan triangles are all strictly positive in 2D and 3D.
	for (sz apex = 0; apex < n; apex++)
	{
		bool ok = true;
		double fan_area2 = 0.0;
		Vec2d p0 = pts[apex];
		Vec3d v0 = m.verts[loop[apex]];

		for (sz k = 1; k + 1 < n; k++)
		{
			sz i1 = (apex + k) % n;
			sz i2 = (apex + k + 1) % n;
			double tri2 = kmath::orient2d(p0, pts[i1], pts[i2]);
			if (tri2 <= COPL_EAR_MIN_AREA2)
			{
				ok = false;
				break;
			}
			Vec3d e1 = m.verts[loop[i1]] - v0;
			Vec3d e2 = m.verts[loop[i2]] - v0;
			if (0.5 * e1.cross(e2).length() < MIN_FACE_AREA)
			{
				ok = false;
				break;
			}
			fan_area2 += tri2;
		}

		if (ok && math::abs(fan_area2 - area2) <= 1e-5 * area2)
		{
			return apex;
		}
	}

	return n;
}

// Compute CW angle in `(0, 2*pi]` sweeping from `back_ang` to `out_ang`.
fn double copl_cw_angle(double back_ang, double out_ang) @local @inline
{
	double diff = back_ang - out_ang;
	while (diff <= 0.0) diff += 2.0 * math::PI;
	while (diff > 2.0 * math::PI) diff -= 2.0 * math::PI;
	return diff;
}

// Chain region boundary half-edges into closed loops via the left-turn rule (smallest CW angle from back).
fn bool copl_chain_boundary_loops(
	PolyMesh* m,
	CoplFrame frame,
	CoplHalfEdge[] bhes,
	List {uint}* raw_loop_verts,
	List {CoplSpan}* raw_loops) @local
{
	sz n_he = bhes.len;
	if (n_he < 3) return false;

	HashMap {uint, sz} vmap;
	vmap.tinit(n_he * 2 + 8);
	List {uint} local_verts;
	local_verts.tinit(n_he);

	foreach (he : bhes)
	{
		if (!vmap.has_key(he.a))
		{
			vmap[he.a] = local_verts.len();
			local_verts.push(he.a);
		}
		if (!vmap.has_key(he.b))
		{
			vmap[he.b] = local_verts.len();
			local_verts.push(he.b);
		}
	}

	sz n_lv = local_verts.len();
	sz[] out_head = alloc::new_array(tmem, sz, n_lv);
	uint[] out_deg = alloc::new_array(tmem, uint, n_lv);
	uint[] in_deg = alloc::new_array(tmem, uint, n_lv);
	for (sz i = 0; i < n_lv; i++) out_head[i] = -1;

	sz[] he_next = alloc::new_array(tmem, sz, n_he);
	Vec2d[] lv_pos = alloc::new_array(tmem, Vec2d, n_lv);
	for (sz i = 0; i < n_lv; i++) lv_pos[i] = copl_project(frame, m.verts[local_verts[i]]);

	foreach (i, he : bhes)
	{
		sz la = vmap[he.a]!!;
		sz lb = vmap[he.b]!!;
		he_next[i] = out_head[la];
		out_head[la] = i;
		out_deg[la]++;
		in_deg[lb]++;
	}

	for (sz i = 0; i < n_lv; i++)
	{
		if (in_deg[i] != out_deg[i]) return false;
	}

	bool[] used = alloc::new_array(tmem, bool, n_he);
	sz total_traced = 0;

	for (sz start_he = 0; start_he < n_he; start_he++)
	{
		if (used[start_he]) continue;

		sz loop_start = raw_loop_verts.len();
		used[start_he] = true;
		total_traced++;

		sz cur_he = start_he;
		uint start_u = bhes[start_he].a;
		raw_loop_verts.push(start_u);

		sz guard = 0;
		bool closed = false;
		while (guard <= n_he)
		{
			guard++;
			uint prev_v = bhes[cur_he].a;
			uint cur_v = bhes[cur_he].b;
			sz l_prev = vmap[prev_v]!!;
			sz l_cur = vmap[cur_v]!!;

			sz best_he = -1;
			if (out_deg[l_cur] == 1)
			{
				sz cand = out_head[l_cur];
				if (cand >= 0 && (!used[cand] || (cur_v == start_u && cand == start_he)))
				{
					best_he = cand;
				}
			}
			else
			{
				Vec2d back = lv_pos[l_prev] - lv_pos[l_cur];
				double back_ang = math::atan2(back.y, back.x);
				double best_cw = 100.0;

				sz cand = out_head[l_cur];
				while (cand >= 0)
				{
					bool avail = !used[cand] || (cur_v == start_u && cand == start_he);
					if (avail)
					{
						sz l_next = vmap[bhes[cand].b]!!;
						Vec2d out_d = lv_pos[l_next] - lv_pos[l_cur];
						double out_ang = math::atan2(out_d.y, out_d.x);
						double cw = copl_cw_angle(back_ang, out_ang);
						// Avoid immediate reversal if another branch exists.
						if (bhes[cand].b == prev_v && out_deg[l_cur] > 1) cw += 2.0 * math::PI;
						if (cw < best_cw)
						{
							best_cw = cw;
							best_he = cand;
						}
					}
					cand = he_next[cand];
				}
			}

			if (best_he < 0) return false;
			if (best_he == start_he)
			{
				closed = true;
				break;
			}

			used[best_he] = true;
			total_traced++;
			raw_loop_verts.push(cur_v);
			cur_he = best_he;
		}

		sz count = raw_loop_verts.len() - loop_start;
		if (!closed || count < 3) return false;
		raw_loops.push({ .start = loop_start, .count = count });
	}

	return total_traced == n_he;
}

// Verify candidate faces for one region: positive area, matching outward normal, exact area,
// and 1-to-1 topological match with the simplified boundary half-edges.
fn bool copl_verify_region_faces(
	PolyMesh* m,
	CoplFrame frame,
	double orig_area,
	HashMap {ulong, uint}* expected_bedges,
	sz expected_bedge_count,
	uint[] cand_fverts,
	CoplSpan[] cand_faces) @local
{
	if (cand_faces.len == 0) return false;

	HashMap {ulong, CoplEdgeBal} bal;
	bal.tinit(cand_faces.len * 6 + 16);

	double total_area = 0.0;
	foreach (cf : cand_faces)
	{
		if (cf.count < 3) return false;
		uint[] loop = cand_fverts[cf.start:cf.count];

		Vec3d v0 = m.verts[loop[0]];
		Vec3d area_vec = { 0, 0, 0 };
		for (sz k = 1; k + 1 < loop.len; k++)
		{
			area_vec += (m.verts[loop[k]] - v0).cross(m.verts[loop[k + 1]] - v0);
		}
		double area = 0.5 * area_vec.length();
		if (!math::is_finite(area) || area < MIN_FACE_AREA) return false;
		Vec3d n = kmath::vec3d_safe_norm(area_vec);
		if (n.dot(frame.normal) <= 0.5) return false;
		total_area += area;

		for (sz k = 0; k < loop.len; k++)
		{
			uint a = loop[k];
			uint b = loop[(k + 1) % loop.len];
			if (a == b) return false;
			ulong key = copl_edge_key(a, b);
			CoplEdgeBal eb = bal[key] ?? {};
			if (a < b) { eb.fwd++; } else { eb.rev++; }
			bal[key] = eb;
		}
	}

	if (math::abs(total_area - orig_area) > 1e-4 * math::max(1e-6, orig_area)) return false;

	sz matched_boundary = 0;
	bool topo_ok = true;
	bal.@each(; ulong key, CoplEdgeBal eb)
	{
		if (topo_ok && !(eb.fwd == 1 && eb.rev == 1))
		{
			if (eb.fwd == 1 && eb.rev == 0)
			{
				uint lo = (uint)(key >> 32);
				uint hi = (uint)(key & 0xffffffff);
				if (expected_bedges.has_key(copl_dir_edge_key(lo, hi)))
				{
					matched_boundary++;
				}
				else
				{
					topo_ok = false;
				}
			}
			else if (eb.fwd == 0 && eb.rev == 1)
			{
				uint lo = (uint)(key >> 32);
				uint hi = (uint)(key & 0xffffffff);
				if (expected_bedges.has_key(copl_dir_edge_key(hi, lo)))
				{
					matched_boundary++;
				}
				else
				{
					topo_ok = false;
				}
			}
			else
			{
				topo_ok = false;
			}
		}
	};

	return topo_ok && matched_boundary == expected_bedge_count;
}

// Attempt to simplify one coplanar region into convex n-gons or minimal hole-bridged triangles.
// Appends verified candidate faces into `out_fverts`/`out_faces` and returns true on success.
fn bool copl_simplify_region(
	PolyMesh* m,
	sz rid,
	sz[] reg_faces,
	sz[] face_region,
	sz[] he_twin_face,
	Vec3d[] fnormals,
	double[] fareas,
	Vec3d[] fcentroids,
	bool[] drop_vert,
	List {uint}* out_fverts,
	List {CoplSpan}* out_faces) @local
{
	Vec3d n_acc = { 0, 0, 0 };
	Vec3d c_acc = { 0, 0, 0 };
	double orig_area = 0.0;
	foreach (fi : reg_faces)
	{
		double a = fareas[fi];
		n_acc += fnormals[fi] * a;
		c_acc += fcentroids[fi] * a;
		orig_area += a;
	}
	Vec3d reg_n = kmath::vec3d_safe_norm(n_acc);
	if (reg_n.dot(reg_n) < 0.5 || orig_area < MIN_FACE_AREA) return false;

	Vec3d ref_v = math::abs(reg_n.y) < 0.9 ? (Vec3d){ 0.0, 1.0, 0.0 } : (Vec3d){ 1.0, 0.0, 0.0 };
	Vec3d u_axis = kmath::vec3d_safe_norm(ref_v.cross(reg_n));
	Vec3d v_axis = kmath::vec3d_safe_norm(reg_n.cross(u_axis));
	CoplFrame frame = {
		.origin = c_acc / orig_area,
		.u_axis = u_axis,
		.v_axis = v_axis,
		.normal = reg_n,
	};

	// Collect directed boundary half-edges belonging strictly to `rid`.
	List {CoplHalfEdge} bhes;
	bhes.tinit(reg_faces.len * 3 + 8);
	foreach (fi : reg_faces)
	{
		Face f = m.faces[fi];
		uint[] loop = m.face_indices(fi);
		for (sz k = 0; k < loop.len; k++)
		{
			sz twin = he_twin_face[f.start + k];
			if (twin >= 0 && face_region[twin] == rid) continue;
			bhes.push({ .a = loop[k], .b = loop[(k + 1) % loop.len] });
		}
	}
	if (bhes.len() < 3) return false;

	List {uint} raw_verts;
	raw_verts.tinit(bhes.len());
	List {CoplSpan} raw_loops;
	raw_loops.tinit(4);
	if (!copl_chain_boundary_loops(m, frame, bhes.array_view(), &raw_verts, &raw_loops))
	{
		return false;
	}

	// Filter globally dropped collinear vertices and project loops to 2D.
	List {uint} filt_verts;
	filt_verts.tinit(raw_verts.len());
	List {Vec2d} filt_pts;
	filt_pts.tinit(raw_verts.len());
	List {CoplLoop} loops;
	loops.tinit(raw_loops.len());

	HashMap {ulong, uint} expected_bedges;
	expected_bedges.tinit(raw_verts.len() * 2 + 8);
	sz expected_bedge_count = 0;

	sz outer_count = 0;
	sz only_outer = -1;

	foreach (rl : raw_loops)
	{
		sz lstart = filt_verts.len();
		for (sz k = 0; k < rl.count; k++)
		{
			uint vi = raw_verts[rl.start + k];
			if (drop_vert[vi]) continue;
			if (filt_verts.len() > lstart && filt_verts[^1] == vi) continue;
			filt_verts.push(vi);
			filt_pts.push(copl_project(frame, m.verts[vi]));
		}
		while (filt_verts.len() > lstart + 1 && filt_verts[^1] == filt_verts[lstart])
		{
			(void)filt_verts.pop();
			(void)filt_pts.pop();
		}

		sz lcount = filt_verts.len() - lstart;
		if (lcount < 3) return false;

		double area2 = copl_ring_area2(filt_pts.array_view()[lstart:lcount]);
		if (math::abs(area2) <= 2.0 * MIN_FACE_AREA) return false;

		sz li = loops.len();
		loops.push({
			.start = lstart,
			.count = lcount,
			.area2 = area2,
			.parent_outer = -1,
		});

		if (area2 > 0.0)
		{
			outer_count++;
			only_outer = li;
		}

		uint[] fl = filt_verts.array_view()[lstart:lcount];
		for (sz k = 0; k < lcount; k++)
		{
			uint a = fl[k];
			uint b = fl[(k + 1) % lcount];
			if (a == b) return false;
			ulong dkey = copl_dir_edge_key(a, b);
			if (expected_bedges.has_key(dkey)) return false;
			expected_bedges[dkey] = 1;
			expected_bedge_count++;
		}
	}

	if (outer_count == 0) return false;

	// Pair every CW hole loop with its smallest enclosing CCW outer loop.
	for (sz li = 0; li < loops.len(); li++)
	{
		if (loops[li].area2 > 0.0) continue;

		if (outer_count == 1)
		{
			loops.get_ref(li).parent_outer = only_outer;
			continue;
		}

		Vec2d[] hpts = filt_pts.array_view()[loops[li].start:loops[li].count];
		Vec2d probe = hpts[0];
		double hole_abs_area2 = -loops[li].area2;

		sz best_outer = -1;
		double best_area2 = double::max;
		for (sz oi = 0; oi < loops.len(); oi++)
		{
			if (loops[oi].area2 <= hole_abs_area2) continue;
			Vec2d[] opts = filt_pts.array_view()[loops[oi].start:loops[oi].count];
			if (!copl_point_in_poly(probe, opts)) continue;
			if (loops[oi].area2 < best_area2)
			{
				best_area2 = loops[oi].area2;
				best_outer = oi;
			}
		}
		if (best_outer < 0) return false;
		loops.get_ref(li).parent_outer = best_outer;
	}

	List {uint} local_fverts;
	local_fverts.tinit(filt_verts.len() * 3 + 8);
	List {CoplSpan} local_faces;
	local_faces.tinit(filt_verts.len() + 4);

	List {sz} child_holes;
	child_holes.tinit(4);
	List {uint[3]} tris;
	tris.tinit(filt_verts.len() + 8);

	for (sz oi = 0; oi < loops.len(); oi++)
	{
		if (loops[oi].area2 <= 0.0) continue;

		child_holes.clear();
		for (sz hi = 0; hi < loops.len(); hi++)
		{
			if (loops[hi].area2 < 0.0 && loops[hi].parent_outer == oi)
			{
				child_holes.push(hi);
			}
		}

		uint[] oloop = filt_verts.array_view()[loops[oi].start:loops[oi].count];
		Vec2d[] opts = filt_pts.array_view()[loops[oi].start:loops[oi].count];

		// Case A: single simple convex loop -> emit one clean convex n-gon rotated to a valid fan apex.
		if (child_holes.len() == 0)
		{
			sz apex = copl_find_convex_fan_apex(m, oloop, opts, loops[oi].area2);
			if (apex < oloop.len)
			{
				sz fstart = local_fverts.len();
				for (sz k = 0; k < oloop.len; k++)
				{
					local_fverts.push(oloop[(apex + k) % oloop.len]);
				}
				local_faces.push({ .start = fstart, .count = oloop.len });
				continue;
			}
		}

		// Case B: concave or holed loop -> bridge holes and ear-clip into clean CCW triangles.
		CoplPt2[] outer_ring = alloc::new_array(tmem, CoplPt2, oloop.len);
		for (sz k = 0; k < oloop.len; k++)
		{
			outer_ring[k] = { .p = opts[k], .id = oloop[k] };
		}

		CoplPt2[][] hole_rings = {};
		if (child_holes.len() > 0)
		{
			hole_rings = alloc::new_array(tmem, CoplPt2[], child_holes.len());
			foreach (idx, hi : child_holes)
			{
				uint[] hloop = filt_verts.array_view()[loops[hi].start:loops[hi].count];
				Vec2d[] hpts = filt_pts.array_view()[loops[hi].start:loops[hi].count];
				CoplPt2[] hring = alloc::new_array(tmem, CoplPt2, hloop.len);
				for (sz k = 0; k < hloop.len; k++)
				{
					hring[k] = { .p = hpts[k], .id = hloop[k] };
				}
				hole_rings[idx] = hring;
			}
		}

		tris.clear();
		copl_triangulate_with_holes(&tris, outer_ring, hole_rings);
		if (tris.len() == 0) return false;

		foreach (tri : tris)
		{
			sz fstart = local_fverts.len();
			local_fverts.push(tri[0]);
			local_fverts.push(tri[1]);
			local_fverts.push(tri[2]);
			local_faces.push({ .start = fstart, .count = 3 });
		}
	}

	if (!copl_verify_region_faces(
		m, frame, orig_area, &expected_bedges, expected_bedge_count,
		local_fverts.array_view(), local_faces.array_view()))
	{
		return false;
	}

	sz base_fverts = out_fverts.len();
	out_fverts.push_all(local_fverts.array_view());
	foreach (lf : local_faces)
	{
		out_faces.push({ .start = base_fverts + lf.start, .count = lf.count });
	}

	return true;
}

<*
 Simplify coplanar same-material connected face regions into clean convex n-gons or
 minimal hole-bridged triangles.

 Collapses interior Steiner vertices and global degree-2 collinear region-boundary chains
 while preserving watertightness, 2-manifoldness, sharp creases, per-face materials,
 and zero T-junctions. Falls back cleanly to original faces on any degenerate region.

 @param [&in] m : "Source polygonal mesh"
 @param normal_tol_deg : "Maximum angle in degrees between adjacent coplanar faces (>= 0)"
 @param [&inout] allocator : "Allocator for the returned mesh"
 @require math::is_finite(normal_tol_deg) && normal_tol_deg >= 0.0 : "Normal tolerance must be finite and non-negative"

 @return "Owned simplified mesh"
*>
fn PolyMesh op_merge_coplanar(PolyMesh* m, double normal_tol_deg = 0.5, Allocator allocator = mem) => @pool()
{
	sz nf = m.faces.len();
	sz nv = m.verts.len();
	if (nf <= 1 || nv == 0) return m.clone(allocator);

	// Step 1: Precompute face normals, areas, centroids, validity, and clean manifold adjacency.
	Vec3d[] fnormals = alloc::new_array(tmem, Vec3d, nf);
	double[] fareas = alloc::new_array(tmem, double, nf);
	Vec3d[] fcentroids = alloc::new_array(tmem, Vec3d, nf);
	bool[] fvalid = alloc::new_array(tmem, bool, nf);
	bool[] vert_pinned = alloc::new_array(tmem, bool, nv);

	List {CoplEdge} edges;
	edges.tinit(m.face_verts.len() / 2 + 16);
	HashMap {ulong, sz} edge_map;
	edge_map.tinit(m.face_verts.len() + 16);

	for (sz fi = 0; fi < nf; fi++)
	{
		uint[] loop = m.face_indices(fi);
		fnormals[fi] = m.face_normal(fi);
		fareas[fi] = m.face_area(fi);
		fcentroids[fi] = face_centroid(m, fi);

		bool ok = loop.len >= 3
			&& math::is_finite(fareas[fi])
			&& fareas[fi] >= MIN_FACE_AREA
			&& fnormals[fi].dot(fnormals[fi]) > 0.5;

		for (sz k = 0; k < loop.len; k++)
		{
			uint a = loop[k];
			uint b = loop[(k + 1) % loop.len];
			if (a == b)
			{
				ok = false;
				continue;
			}
			ulong key = copl_edge_key(a, b);
			if (try idx = edge_map[key])
			{
				CoplEdge* e = edges.get_ref(idx);
				if (a < b)
				{
					e.fwd_count++;
					if (e.fwd_count == 1) e.fwd_face = fi;
				}
				else
				{
					e.rev_count++;
					if (e.rev_count == 1) e.rev_face = fi;
				}
			}
			else
			{
				sz idx = edges.len();
				edge_map[key] = idx;
				uint lo = a < b ? a : b;
				uint hi = a < b ? b : a;
				edges.push({
					.lo = lo,
					.hi = hi,
					.fwd_face = a < b ? fi : -1,
					.rev_face = a < b ? -1 : fi,
					.fwd_count = a < b ? 1 : 0,
					.rev_count = a < b ? 0 : 1,
				});
			}
		}

		fvalid[fi] = ok;
		if (!ok)
		{
			foreach (vi : loop) vert_pinned[vi] = true;
		}
	}

	foreach (e : edges)
	{
		bool clean_interior = e.fwd_count == 1 && e.rev_count == 1 && e.fwd_face != e.rev_face;
		bool clean_open = e.fwd_count + e.rev_count == 1;
		if (!clean_interior && !clean_open)
		{
			vert_pinned[e.lo] = true;
			vert_pinned[e.hi] = true;
		}
	}

	sz[] he_twin_face = alloc::new_array(tmem, sz, m.face_verts.len());
	foreach (&t : he_twin_face) *t = -1;

	for (sz fi = 0; fi < nf; fi++)
	{
		if (!fvalid[fi]) continue;
		Face f = m.faces[fi];
		uint[] loop = m.face_indices(fi);
		for (sz k = 0; k < loop.len; k++)
		{
			uint a = loop[k];
			uint b = loop[(k + 1) % loop.len];
			if (a == b) continue;
			sz ei = edge_map[copl_edge_key(a, b)]!!;
			CoplEdge e = edges[ei];
			if (e.fwd_count == 1 && e.rev_count == 1 && e.fwd_face != e.rev_face
				&& fvalid[e.fwd_face] && fvalid[e.rev_face])
			{
				he_twin_face[f.start + k] = (a < b) ? e.rev_face : e.fwd_face;
			}
		}
	}

	// Step 2: Flood-fill coplanar connected regions seeded from largest-area faces first.
	sz[] seed_order = alloc::new_array(tmem, sz, nf);
	for (sz fi = 0; fi < nf; fi++) seed_order[fi] = fi;
	copl_sort_faces_by_area_desc(seed_order, fareas);

	double clamped_deg = math::clamp(normal_tol_deg, 0.0, 180.0);
	double cos_tol = math::cos(kmath::deg_to_rad(clamped_deg)) - 1e-12;
	double bbox_diag = m.aabb().diagonal();
	double plane_tol = COPL_PLANE_TOL_REL * math::max(1.0, bbox_diag);

	sz[] face_region = alloc::new_array(tmem, sz, nf);
	foreach (&r : face_region) *r = -1;

	List {sz} reg_faces_buf;
	reg_faces_buf.tinit(nf);
	List {CoplSpan} reg_spans;
	reg_spans.tinit(nf);
	List {MatId} reg_mats;
	reg_mats.tinit(nf);
	List {FaceSmoothMode} reg_smooth_modes;
	reg_smooth_modes.tinit(nf);
	List {float} reg_smooth_angles;
	reg_smooth_angles.tinit(nf);
	List {float} reg_uv_weights;
	reg_uv_weights.tinit(nf);
	List {RegionId} reg_tags;
	reg_tags.tinit(nf);
	List {bool} reg_force_keep;
	reg_force_keep.tinit(nf);

	sz[] queue = alloc::new_array(tmem, sz, nf);

	foreach (seed : seed_order)
	{
		if (face_region[seed] >= 0) continue;

		sz rid = reg_spans.len();
		sz rstart = reg_faces_buf.len();
		face_region[seed] = rid;
		reg_faces_buf.push(seed);
		Face seed_f = m.faces[seed];
		MatId mat = seed_f.material;
		FaceSmoothMode sm = seed_f.smooth_mode;
		float sa = seed_f.smooth_angle_deg;
		float raw_uv_w = seed_f.uv_weight;
		float eff_uv_w = m.face_uv_weight(seed);
		RegionId reg_tag = seed_f.region_id;

		if (!fvalid[seed])
		{
			reg_spans.push({ .start = rstart, .count = 1 });
			reg_mats.push(mat);
			reg_smooth_modes.push(sm);
			reg_smooth_angles.push(sa);
			reg_uv_weights.push(raw_uv_w);
			reg_tags.push(reg_tag);
			reg_force_keep.push(true);
			continue;
		}

		Vec3d seed_n = fnormals[seed];
		Vec3d seed_orig = fcentroids[seed];
		Vec3d acc_n = seed_n * fareas[seed];
		Vec3d acc_c = seed_orig * fareas[seed];
		double acc_a = fareas[seed];

		sz q_head = 0;
		sz q_tail = 0;
		queue[q_tail++] = seed;

		while (q_head < q_tail)
		{
			sz fa = queue[q_head++];
			Vec3d reg_n = kmath::vec3d_safe_norm(acc_n);
			Vec3d reg_orig = acc_c / acc_a;
			Face face_a = m.faces[fa];

			for (sz k = 0; k < face_a.count; k++)
			{
				sz fb = he_twin_face[face_a.start + k];
				if (fb < 0 || face_region[fb] >= 0 || !fvalid[fb]) continue;
				Face face_b = m.faces[fb];
				if (face_b.material != mat || face_b.smooth_mode != sm || face_b.smooth_angle_deg != sa || face_b.region_id != reg_tag) continue;
				if (math::abs(m.face_uv_weight(fb) - eff_uv_w) > 1e-4f) continue;

				Vec3d nb = fnormals[fb];
				if (fnormals[fa].dot(nb) < cos_tol) continue;
				if (seed_n.dot(nb) < cos_tol) continue;
				if (reg_n.dot(nb) < cos_tol) continue;

				if (!copl_face_on_plane(m, fb, seed_n, seed_orig, plane_tol)) continue;
				if (!copl_face_on_plane(m, fb, reg_n, reg_orig, plane_tol)) continue;

				face_region[fb] = rid;
				queue[q_tail++] = fb;
				reg_faces_buf.push(fb);
				acc_n += nb * fareas[fb];
				acc_c += fcentroids[fb] * fareas[fb];
				acc_a += fareas[fb];
				reg_n = kmath::vec3d_safe_norm(acc_n);
				reg_orig = acc_c / acc_a;
			}
		}

		reg_spans.push({ .start = rstart, .count = reg_faces_buf.len() - rstart });
		reg_mats.push(mat);
		reg_smooth_modes.push(sm);
		reg_smooth_angles.push(sa);
		reg_uv_weights.push(raw_uv_w);
		reg_tags.push(reg_tag);
		reg_force_keep.push(false);
	}

	sz num_regions = reg_spans.len();

	// Step 3: Build global region-boundary graph and mark collinear degree-2 vertices.
	List {CoplBEdge} bedges;
	bedges.tinit(edges.len());

	foreach (e : edges)
	{
		bool clean_interior = e.fwd_count == 1 && e.rev_count == 1 && e.fwd_face != e.rev_face;
		if (clean_interior && fvalid[e.fwd_face] && fvalid[e.rev_face]
			&& face_region[e.fwd_face] == face_region[e.rev_face])
		{
			continue;
		}

		sz r_lo = -2;
		sz r_hi = -2;
		if (clean_interior)
		{
			sz ra = face_region[e.fwd_face];
			sz rb = face_region[e.rev_face];
			r_lo = ra < rb ? ra : rb;
			r_hi = ra < rb ? rb : ra;
		}
		else if (e.fwd_count + e.rev_count == 1)
		{
			sz ra = e.fwd_count == 1 ? face_region[e.fwd_face] : face_region[e.rev_face];
			r_lo = -1;
			r_hi = ra;
		}
		bedges.push({ .a = e.lo, .b = e.hi, .reg_lo = r_lo, .reg_hi = r_hi });
	}

	bool[] drop_vert = alloc::new_array(tmem, bool, nv);
	copl_mark_collinear_verts(m, bedges.array_view(), vert_pinned, drop_vert);

	// Step 4: Simplify each region; if any region fails verification, un-drop its vertices
	// and re-evaluate affected neighbor regions so fallback never introduces T-junctions.
	bool[] reg_failed = alloc::new_array(tmem, bool, num_regions);
	bool[] reg_dirty = alloc::new_array(tmem, bool, num_regions);
	bool[] reg_verbatim = alloc::new_array(tmem, bool, num_regions);
	CoplSpan[] reg_out = alloc::new_array(tmem, CoplSpan, num_regions);

	for (sz rid = 0; rid < num_regions; rid++)
	{
		reg_failed[rid] = reg_force_keep[rid];
		reg_dirty[rid] = true;
	}

	List {uint} cand_fverts;
	cand_fverts.tinit(m.face_verts.len());
	List {CoplSpan} cand_faces;
	cand_faces.tinit(nf);

	bool[] vert_restored = alloc::new_array(tmem, bool, nv);

	for (sz iter = 0; iter <= num_regions; iter++)
	{
		bool any_restored = false;
		foreach (&vr : vert_restored) *vr = false;

		for (sz rid = 0; rid < num_regions; rid++)
		{
			if (!reg_dirty[rid]) continue;
			reg_dirty[rid] = false;

			CoplSpan rspan = reg_spans[rid];
			sz[] rfaces = reg_faces_buf.array_view()[rspan.start:rspan.count];

			if (reg_failed[rid])
			{
				reg_verbatim[rid] = true;
				continue;
			}

			// Fast path: untouched 1-face region keeps its exact polygon.
			if (rfaces.len == 1)
			{
				bool has_dropped = false;
				uint[] loop = m.face_indices(rfaces[0]);
				foreach (vi : loop)
				{
					if (drop_vert[vi])
					{
						has_dropped = true;
						break;
					}
				}
				if (!has_dropped)
				{
					reg_verbatim[rid] = true;
					continue;
				}
			}

			sz fstart = cand_faces.len();
			bool ok = copl_simplify_region(
				m, rid, rfaces, face_region, he_twin_face,
				fnormals, fareas, fcentroids, drop_vert,
				&cand_fverts, &cand_faces);

			if (ok)
			{
				reg_verbatim[rid] = false;
				reg_out[rid] = { .start = fstart, .count = cand_faces.len() - fstart };
			}
			else
			{
				reg_failed[rid] = true;
				reg_verbatim[rid] = true;
				foreach (fi : rfaces)
				{
					uint[] loop = m.face_indices(fi);
					foreach (vi : loop)
					{
						if (drop_vert[vi])
						{
							drop_vert[vi] = false;
							vert_restored[vi] = true;
							any_restored = true;
						}
					}
				}
			}
		}

		if (!any_restored) break;

		// Any non-failed region touching a restored vertex must rebuild to stay T-junction-free.
		for (sz rid = 0; rid < num_regions; rid++)
		{
			if (reg_failed[rid]) continue;
			CoplSpan rspan = reg_spans[rid];
			sz[] rfaces = reg_faces_buf.array_view()[rspan.start:rspan.count];
			foreach (fi : rfaces)
			{
				uint[] loop = m.face_indices(fi);
				foreach (vi : loop)
				{
					if (vert_restored[vi])
					{
						reg_dirty[rid] = true;
						break;
					}
				}
				if (reg_dirty[rid]) break;
			}
		}
	}

	// Step 5: If no region changed topology, return an exact clone preserving UVs.
	bool topology_changed = false;
	for (sz rid = 0; rid < num_regions; rid++)
	{
		if (!reg_verbatim[rid])
		{
			topology_changed = true;
			break;
		}
	}
	if (!topology_changed) return m.clone(allocator);

	// Step 6: Emit final faces and compact unused vertices.
	PolyMesh out;
	out.init(allocator);
	out.smooth_shading = m.smooth_shading;
	out.smooth_angle_deg = m.smooth_angle_deg;
	out.pivot = m.pivot;
	out.copy_regions_from(m);

	uint[] vert_remap = alloc::new_array(tmem, uint, nv);
	foreach (&vr : vert_remap) *vr = uint::max;

	List {uint} scratch_loop;
	scratch_loop.tinit(32);

	for (sz rid = 0; rid < num_regions; rid++)
	{
		if (reg_verbatim[rid])
		{
			CoplSpan rspan = reg_spans[rid];
			sz[] rfaces = reg_faces_buf.array_view()[rspan.start:rspan.count];
			foreach (fi : rfaces)
			{
				uint[] loop = m.face_indices(fi);
				if (loop.len < 3) continue;
				scratch_loop.clear();
				foreach (old_v : loop)
				{
					if (vert_remap[old_v] == uint::max)
					{
						vert_remap[old_v] = out.add_vert(m.verts[old_v]);
					}
					scratch_loop.push(vert_remap[old_v]);
				}
				Face sf = m.faces[fi];
				out.add_face(scratch_loop.array_view(), sf.material, sf.smooth_mode, sf.smooth_angle_deg, sf.uv_weight, sf.region_id);
			}
		}
		else
		{
			MatId mat = reg_mats[rid];
			FaceSmoothMode sm = reg_smooth_modes[rid];
			float sa = reg_smooth_angles[rid];
			float uv_w = reg_uv_weights[rid];
			RegionId reg_tag = reg_tags[rid];
			CoplSpan ospan = reg_out[rid];
			CoplSpan[] ofaces = cand_faces.array_view()[ospan.start:ospan.count];
			foreach (cf : ofaces)
			{
				uint[] loop = cand_fverts.array_view()[cf.start:cf.count];
				scratch_loop.clear();
				foreach (old_v : loop)
				{
					if (vert_remap[old_v] == uint::max)
					{
						vert_remap[old_v] = out.add_vert(m.verts[old_v]);
					}
					scratch_loop.push(vert_remap[old_v]);
				}
				out.add_face(scratch_loop.array_view(), mat, sm, sa, uv_w, reg_tag);
			}
		}
	}

	return out;
}
