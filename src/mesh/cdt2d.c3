<*
 2D Constrained Delaunay Triangulation (CDT) inside a counter-clockwise base triangle.

 Designed for Phase 4 manifold CSG face retriangulation. Uses exact-sign geometric
 predicates (`kmath::orient2d`, `kmath::incircle2d`), enforces zero T-junctions on the
 three outer edges, maintains explicit triangle neighbor adjacency, recovers constrained
 segments via collinear splitting and ear-clipped cavity retriangulation, and restores
 local Delaunay optimality via bounded Lawson edge flips.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import std::sort;
import kiln::kmath;

<* Failure excuses returned by `triangulate_constrained_tri`. *>
excuse CDT_INVALID_INPUT, CDT_FAILED;

<* Input 2D vertex projected into a face's orthonormal plane. *>
struct CdtPoint
{
	Vec2d pos;       // 2D coordinates in the face's orthonormal plane
	uint global_id;  // canonical 3D vertex ID from the CSG vertex pool
}

<* Constrained segment indexed into the caller's `pts` slice. *>
struct CdtSeg
{
	sz a;            // index into `pts`
	sz b;            // index into `pts`
}

<* Output CCW triangle referencing canonical global 3D vertex IDs. *>
struct CdtTri
{
	uint v0;         // first CCW vertex global ID
	uint v1;         // second CCW vertex global ID
	uint v2;         // third CCW vertex global ID
}

const double CDT_MERGE_TOL @local = 1e-11;
const double CDT_OUTER_TOL @local = 1e-11;
const sz CDT_MAX_CAVITY_FLIPS @local = 2_000_000;

struct CdtWorkTri @local
{
	int[3] v;             // CCW vertex indices into CdtState.pos
	int[3] adj;           // neighbor triangle across edge (v[e] -> v[(e+1)%3]), or -1 on outer boundary
	bool[3] constrained;  // true if edge (v[e] -> v[(e+1)%3]) is a recovered constrained segment
	bool alive;           // true while active in the triangulation
}

struct CdtEdgeSlot @local
{
	int tri;
	int edge;
}

struct CdtCavityEdge @local
{
	int a;
	int b;
	int nbr;
	bool constrained;
}

struct CdtParamVert @local
{
	int vert;
	double param;
}

struct CdtState @local
{
	List {Vec2d} pos;
	List {uint} global_ids;
	List {char} outer_mask;
	List {CdtWorkTri} tris;
	List {int} tri_tag;
	List {CdtEdgeSlot} flip_stack;
	int tag_gen;
	int last_tri;
}

fn bool cdt_is_finite(Vec2d p) @local @inline => math::is_finite(p.x) && math::is_finite(p.y);

fn double cdt_dist_sq(Vec2d a, Vec2d b) @local @inline
{
	Vec2d d = a - b;
	return d.dot(d);
}

fn int cdt_cmp_param(CdtParamVert a, CdtParamVert b) @local
{
	if (a.param < b.param) return -1;
	if (a.param > b.param) return 1;
	if (a.vert < b.vert) return -1;
	if (a.vert > b.vert) return 1;
	return 0;
}

fn int cdt_find_edge(CdtWorkTri* t, int a, int b) @local @inline
{
	for (int e = 0; e < 3; e++)
	{
		if (t.v[e] == a && t.v[(e + 1) % 3] == b) return e;
	}
	return -1;
}

fn void cdt_patch_neighbor(CdtState* st, int nbr, int a, int b, int new_tri) @local
{
	if (nbr < 0) return;
	int ne = cdt_find_edge(&st.tris[nbr], a, b);
	if (ne >= 0) st.tris[nbr].adj[ne] = new_tri;
}

fn int cdt_push_tri(CdtState* st, CdtWorkTri tri) @local
{
	int idx = (int)st.tris.len();
	st.tris.push(tri);
	st.tri_tag.push(0);
	return idx;
}

// Legalize edges on `st.flip_stack` via exact `incircle2d`.
// When `restrict_tag > 0`, only edges shared by two triangles carrying that tag may flip.
fn void cdt_legalize_edges(CdtState* st, int restrict_tag) @local
{
	sz n_tris = st.tris.len();
	sz max_flips = 64 + n_tris * 16;
	if (restrict_tag > 0)
	{
		sz quad_bound = n_tris * n_tris * 2;
		if (quad_bound > max_flips) max_flips = quad_bound;
		if (max_flips > CDT_MAX_CAVITY_FLIPS) max_flips = CDT_MAX_CAVITY_FLIPS;
	}

	sz flips = 0;
	while (flips < max_flips)
	{
		CdtEdgeSlot? item = st.flip_stack.pop();
		if (catch item) break;
		int t = item.tri;
		int e = item.edge;
		if (t < 0 || !st.tris[t].alive) continue;
		if (st.tris[t].constrained[e]) continue;
		int n = st.tris[t].adj[e];
		if (n < 0 || !st.tris[n].alive) continue;
		if (restrict_tag > 0 && (st.tri_tag[t] != restrict_tag || st.tri_tag[n] != restrict_tag))
		{
			continue;
		}

		int a = st.tris[t].v[e];
		int b = st.tris[t].v[(e + 1) % 3];
		int c = st.tris[t].v[(e + 2) % 3];
		int ne = cdt_find_edge(&st.tris[n], b, a);
		if (ne < 0) continue;
		int d = st.tris[n].v[(ne + 2) % 3];

		// Reject flips that would place all 3 vertices on the same outer base edge.
		if ((st.outer_mask[c] & st.outer_mask[a] & st.outer_mask[d]) != 0) continue;
		if ((st.outer_mask[d] & st.outer_mask[b] & st.outer_mask[c]) != 0) continue;

		// Require strict quad convexity so both flipped triangles stay strictly CCW.
		if (kmath::orient2d(st.pos[c], st.pos[a], st.pos[d]) <= 0.0) continue;
		if (kmath::orient2d(st.pos[d], st.pos[b], st.pos[c]) <= 0.0) continue;

		if (kmath::incircle2d(st.pos[a], st.pos[b], st.pos[c], st.pos[d]) <= 0.0) continue;

		int adj_bc = st.tris[t].adj[(e + 1) % 3];
		bool con_bc = st.tris[t].constrained[(e + 1) % 3];
		int adj_ca = st.tris[t].adj[(e + 2) % 3];
		bool con_ca = st.tris[t].constrained[(e + 2) % 3];

		int adj_ad = st.tris[n].adj[(ne + 1) % 3];
		bool con_ad = st.tris[n].constrained[(ne + 1) % 3];
		int adj_db = st.tris[n].adj[(ne + 2) % 3];
		bool con_db = st.tris[n].constrained[(ne + 2) % 3];

		st.tris[t] = (CdtWorkTri){
			.v = { c, a, d },
			.adj = { adj_ca, adj_ad, n },
			.constrained = { con_ca, con_ad, false },
			.alive = true,
		};
		st.tris[n] = (CdtWorkTri){
			.v = { d, b, c },
			.adj = { adj_db, adj_bc, t },
			.constrained = { con_db, con_bc, false },
			.alive = true,
		};

		cdt_patch_neighbor(st, adj_ad, d, a, t);
		cdt_patch_neighbor(st, adj_bc, c, b, n);

		if (restrict_tag == 0)
		{
			st.flip_stack.push({ t, 0 });
			st.flip_stack.push({ t, 1 });
			st.flip_stack.push({ n, 0 });
			st.flip_stack.push({ n, 1 });
		}
		else
		{
			if (adj_ca >= 0 && !con_ca && st.tri_tag[adj_ca] == restrict_tag) st.flip_stack.push({ t, 0 });
			if (adj_ad >= 0 && !con_ad && st.tri_tag[adj_ad] == restrict_tag) st.flip_stack.push({ t, 1 });
			if (adj_db >= 0 && !con_db && st.tri_tag[adj_db] == restrict_tag) st.flip_stack.push({ n, 0 });
			if (adj_bc >= 0 && !con_bc && st.tri_tag[adj_bc] == restrict_tag) st.flip_stack.push({ n, 1 });
		}
		flips++;
	}
	st.flip_stack.clear();
}

// 1-to-2 split of a boundary edge `(t, e)` at vertex `v`.
fn void cdt_split_boundary_edge(CdtState* st, int t, int e, int v) @local
{
	int a = st.tris[t].v[e];
	int b = st.tris[t].v[(e + 1) % 3];
	int c = st.tris[t].v[(e + 2) % 3];
	// Propagate outer-edge bitmask when an interior-classified vertex lands collinearly on a boundary edge.
	st.outer_mask[v] |= (st.outer_mask[a] & st.outer_mask[b]);
	bool con_ab = st.tris[t].constrained[e];
	int adj_bc = st.tris[t].adj[(e + 1) % 3];
	bool con_bc = st.tris[t].constrained[(e + 1) % 3];
	int adj_ca = st.tris[t].adj[(e + 2) % 3];
	bool con_ca = st.tris[t].constrained[(e + 2) % 3];

	int t2 = cdt_push_tri(st, (CdtWorkTri){
		.v = { v, b, c },
		.adj = { -1, adj_bc, t },
		.constrained = { con_ab, con_bc, false },
		.alive = true,
	});
	st.tris[t] = (CdtWorkTri){
		.v = { a, v, c },
		.adj = { -1, t2, adj_ca },
		.constrained = { con_ab, false, con_ca },
		.alive = true,
	};

	cdt_patch_neighbor(st, adj_bc, c, b, t2);
	st.last_tri = t2;

	st.flip_stack.push({ t, 2 });
	st.flip_stack.push({ t2, 1 });
	cdt_legalize_edges(st, 0);
}

// 1-to-3 split of triangle `t` at strictly interior vertex `v`.
fn void cdt_split_interior(CdtState* st, int t, int v) @local
{
	int v0 = st.tris[t].v[0];
	int v1 = st.tris[t].v[1];
	int v2 = st.tris[t].v[2];
	int adj0 = st.tris[t].adj[0];
	int adj1 = st.tris[t].adj[1];
	int adj2 = st.tris[t].adj[2];
	bool con0 = st.tris[t].constrained[0];
	bool con1 = st.tris[t].constrained[1];
	bool con2 = st.tris[t].constrained[2];

	int t1 = cdt_push_tri(st, (CdtWorkTri){});
	int t2 = cdt_push_tri(st, (CdtWorkTri){});

	st.tris[t] = (CdtWorkTri){
		.v = { v0, v1, v },
		.adj = { adj0, t1, t2 },
		.constrained = { con0, false, false },
		.alive = true,
	};
	st.tris[t1] = (CdtWorkTri){
		.v = { v1, v2, v },
		.adj = { adj1, t2, t },
		.constrained = { con1, false, false },
		.alive = true,
	};
	st.tris[t2] = (CdtWorkTri){
		.v = { v2, v0, v },
		.adj = { adj2, t, t1 },
		.constrained = { con2, false, false },
		.alive = true,
	};

	cdt_patch_neighbor(st, adj1, v2, v1, t1);
	cdt_patch_neighbor(st, adj2, v0, v2, t2);
	st.last_tri = t;

	st.flip_stack.push({ t, 0 });
	st.flip_stack.push({ t1, 0 });
	st.flip_stack.push({ t2, 0 });
	cdt_legalize_edges(st, 0);
}

// 2-to-4 split of an interior shared edge `(t_a, e_a)` at vertex `v`.
fn void? cdt_split_interior_edge(CdtState* st, int t_a, int e_a, int v) @local
{
	int t_b = st.tris[t_a].adj[e_a];
	int a = st.tris[t_a].v[e_a];
	int b = st.tris[t_a].v[(e_a + 1) % 3];
	int c = st.tris[t_a].v[(e_a + 2) % 3];
	int e_b = cdt_find_edge(&st.tris[t_b], b, a);
	if (e_b < 0) return CDT_FAILED~;
	int d = st.tris[t_b].v[(e_b + 2) % 3];

	bool con_ab = st.tris[t_a].constrained[e_a];
	int adj_bc = st.tris[t_a].adj[(e_a + 1) % 3];
	bool con_bc = st.tris[t_a].constrained[(e_a + 1) % 3];
	int adj_ca = st.tris[t_a].adj[(e_a + 2) % 3];
	bool con_ca = st.tris[t_a].constrained[(e_a + 2) % 3];

	int adj_ad = st.tris[t_b].adj[(e_b + 1) % 3];
	bool con_ad = st.tris[t_b].constrained[(e_b + 1) % 3];
	int adj_db = st.tris[t_b].adj[(e_b + 2) % 3];
	bool con_db = st.tris[t_b].constrained[(e_b + 2) % 3];

	int t1 = cdt_push_tri(st, (CdtWorkTri){});
	int t3 = cdt_push_tri(st, (CdtWorkTri){});

	st.tris[t_a] = (CdtWorkTri){
		.v = { a, v, c },
		.adj = { t3, t1, adj_ca },
		.constrained = { con_ab, false, con_ca },
		.alive = true,
	};
	st.tris[t1] = (CdtWorkTri){
		.v = { v, b, c },
		.adj = { t_b, adj_bc, t_a },
		.constrained = { con_ab, con_bc, false },
		.alive = true,
	};
	st.tris[t_b] = (CdtWorkTri){
		.v = { b, v, d },
		.adj = { t1, t3, adj_db },
		.constrained = { con_ab, false, con_db },
		.alive = true,
	};
	st.tris[t3] = (CdtWorkTri){
		.v = { v, a, d },
		.adj = { t_a, adj_ad, t_b },
		.constrained = { con_ab, con_ad, false },
		.alive = true,
	};

	cdt_patch_neighbor(st, adj_bc, c, b, t1);
	cdt_patch_neighbor(st, adj_ad, d, a, t3);
	st.last_tri = t_a;

	st.flip_stack.push({ t_a, 2 });
	st.flip_stack.push({ t1, 1 });
	st.flip_stack.push({ t_b, 2 });
	st.flip_stack.push({ t3, 1 });
	cdt_legalize_edges(st, 0);
}

// Locate an alive triangle containing `p` using exact `orient2d` walk with linear fallback.
fn int cdt_locate_point(CdtState* st, Vec2d p) @local
{
	sz n_tris = st.tris.len();
	int cur = st.last_tri;
	if (cur < 0 || (sz)cur >= n_tris || !st.tris[cur].alive)
	{
		cur = 0;
		while ((sz)cur < n_tris && !st.tris[cur].alive) cur++;
		if ((sz)cur >= n_tris) return -1;
	}

	for (sz step = 0; step < n_tris; step++)
	{
		CdtWorkTri* t = &st.tris[cur];
		double o0 = kmath::orient2d(st.pos[t.v[0]], st.pos[t.v[1]], p);
		double o1 = kmath::orient2d(st.pos[t.v[1]], st.pos[t.v[2]], p);
		double o2 = kmath::orient2d(st.pos[t.v[2]], st.pos[t.v[0]], p);
		if (o0 >= 0.0 && o1 >= 0.0 && o2 >= 0.0)
		{
			st.last_tri = cur;
			return cur;
		}
		int next = -1;
		double best_o = 0.0;
		if (o0 < best_o && t.adj[0] >= 0) { best_o = o0; next = t.adj[0]; }
		if (o1 < best_o && t.adj[1] >= 0) { best_o = o1; next = t.adj[1]; }
		if (o2 < best_o && t.adj[2] >= 0) { best_o = o2; next = t.adj[2]; }
		if (next < 0) break;
		cur = next;
	}

	for (sz i = 0; i < n_tris; i++)
	{
		CdtWorkTri* t = &st.tris[i];
		if (!t.alive) continue;
		if (kmath::orient2d(st.pos[t.v[0]], st.pos[t.v[1]], p) >= 0.0
			&& kmath::orient2d(st.pos[t.v[1]], st.pos[t.v[2]], p) >= 0.0
			&& kmath::orient2d(st.pos[t.v[2]], st.pos[t.v[0]], p) >= 0.0)
		{
			st.last_tri = (int)i;
			return (int)i;
		}
	}
	return -1;
}

// Triangulate a simple CCW cavity polygon `poly` using exact-`orient2d` ear-clipping.
fn void? cdt_ear_clip(CdtState* st, int[] poly, List {int[3]}* out_tris) @local
{
	if (poly.len < 3) return CDT_FAILED~;
	List {int} rem;
	rem.tinit(poly.len);
	rem.push_all(poly);

	while (rem.len() > 3)
	{
		sz n = rem.len();
		sz best_idx = -1;
		double best_score = -1.0;
		bool pick_best = n <= 32;

		for EAR: (sz i = 0; i < n; i++)
		{
			int prev = rem[(i + n - 1) % n];
			int curr = rem[i];
			int next = rem[(i + 1) % n];

			if ((st.outer_mask[prev] & st.outer_mask[curr] & st.outer_mask[next]) != 0) continue;
			Vec2d p_prev = st.pos[prev];
			Vec2d p_curr = st.pos[curr];
			Vec2d p_next = st.pos[next];
			double area2 = kmath::orient2d(p_prev, p_curr, p_next);
			if (area2 <= 0.0) continue;

			char diag_outer = st.outer_mask[prev] & st.outer_mask[next];
			Vec2d diag_vec = p_next - p_prev;
			for (sz j = 0; j < n; j++)
			{
				int z = rem[j];
				if (z == prev || z == curr || z == next) continue;
				Vec2d pz = st.pos[z];
				if (kmath::orient2d(p_prev, p_curr, pz) >= 0.0
					&& kmath::orient2d(p_curr, p_next, pz) >= 0.0
					&& kmath::orient2d(p_next, p_prev, pz) >= 0.0)
				{
					continue EAR;
				}
				// Prevent diagonals from skipping over an intermediate vertex on the same outer edge.
				if ((diag_outer & st.outer_mask[z]) != 0
					&& (pz - p_prev).dot(diag_vec) > 0.0
					&& (pz - p_next).dot(-diag_vec) > 0.0)
				{
					continue EAR;
				}
			}

			if (!pick_best)
			{
				best_idx = i;
				break;
			}
			double perim_sq = cdt_dist_sq(p_prev, p_curr)
				+ cdt_dist_sq(p_curr, p_next)
				+ cdt_dist_sq(p_next, p_prev);
			double score = perim_sq > 0.0 ? (area2 / perim_sq) : area2;
			if (score > best_score)
			{
				best_score = score;
				best_idx = i;
			}
		}

		if (best_idx < 0) return CDT_FAILED~;
		int prev = rem[(best_idx + n - 1) % n];
		int curr = rem[best_idx];
		int next = rem[(best_idx + 1) % n];
		out_tris.push({ prev, curr, next });
		rem.remove_at(best_idx);
	}

	if ((st.outer_mask[rem[0]] & st.outer_mask[rem[1]] & st.outer_mask[rem[2]]) != 0)
	{
		return CDT_FAILED~;
	}
	if (kmath::orient2d(st.pos[rem[0]], st.pos[rem[1]], st.pos[rem[2]]) <= 0.0)
	{
		return CDT_FAILED~;
	}
	out_tris.push({ rem[0], rem[1], rem[2] });
}

fn void cdt_optimize_cavity(CdtState* st, int[] cavity_tris, int gen) @local
{
	if (cavity_tris.len < 2) return;
	st.flip_stack.clear();
	foreach (t : cavity_tris)
	{
		for (int e = 0; e < 3; e++)
		{
			int n = st.tris[t].adj[e];
			if (n > t && !st.tris[t].constrained[e] && st.tri_tag[n] == gen)
			{
				st.flip_stack.push({ t, e });
			}
		}
	}
	cdt_legalize_edges(st, gen);
}

fn void? cdt_stitch_cavity_edges(
	CdtState* st,
	CdtCavityEdge[] edges,
	HashMap {ulong, CdtEdgeSlot}* edge_map) @local
{
	foreach (ext : edges)
	{
		CdtEdgeSlot slot = edge_map.get(directed_edge_key((uint)ext.a, (uint)ext.b)) ?? CDT_FAILED~!;
		st.tris[slot.tri].adj[slot.edge] = ext.nbr;
		st.tris[slot.tri].constrained[slot.edge] = ext.constrained;
		cdt_patch_neighbor(st, ext.nbr, ext.b, ext.a, slot.tri);
	}
}

// Recover one atomic constrained sub-segment `(u, v)` with no collinear vertices strictly between `u` and `v`.
fn void? cdt_recover_atomic_segment(CdtState* st, int u, int v) @local
{
	sz n_tris = st.tris.len();

	// Fast path: edge `(u, v)` already exists in the triangulation.
	for (sz ti = 0; ti < n_tris; ti++)
	{
		CdtWorkTri* t = &st.tris[ti];
		if (!t.alive) continue;
		for (int e = 0; e < 3; e++)
		{
			int ea = t.v[e];
			int eb = t.v[(e + 1) % 3];
			if ((ea == u && eb == v) || (ea == v && eb == u))
			{
				t.constrained[e] = true;
				int nbr = t.adj[e];
				if (nbr >= 0)
				{
					int ne = cdt_find_edge(&st.tris[nbr], eb, ea);
					if (ne >= 0) st.tris[nbr].constrained[ne] = true;
				}
				return;
			}
		}
	}

	// Find the unique triangle incident to `u` whose opposite edge is entered by ray `u -> v`.
	int t0 = -1;
	int start_k = -1;
	for FIND_START: (sz ti = 0; ti < n_tris; ti++)
	{
		CdtWorkTri* t = &st.tris[ti];
		if (!t.alive) continue;
		for (int k = 0; k < 3; k++)
		{
			if (t.v[k] != u) continue;
			int a = t.v[(k + 1) % 3];
			int b = t.v[(k + 2) % 3];
			int sa = kmath::pred_sign(kmath::orient2d(st.pos[u], st.pos[v], st.pos[a]));
			int sb = kmath::pred_sign(kmath::orient2d(st.pos[u], st.pos[v], st.pos[b]));
			if (sa < 0 && sb > 0)
			{
				t0 = (int)ti;
				start_k = k;
				break FIND_START;
			}
		}
	}
	if (t0 < 0) return CDT_FAILED~;

	// Walk the crossed triangle strip and collect external boundary edges of L and R cavities.
	List {int} strip;
	strip.tinit();
	List {CdtCavityEdge} left_rev;
	left_rev.tinit();
	List {CdtCavityEdge} right_fwd;
	right_fwd.tinit();

	int t_cur = t0;
	int a = st.tris[t0].v[(start_k + 1) % 3];
	int b = st.tris[t0].v[(start_k + 2) % 3];
	int e_exit = (start_k + 1) % 3;

	strip.push(t0);
	right_fwd.push({ u, a, st.tris[t0].adj[start_k], st.tris[t0].constrained[start_k] });
	int left_slot = (start_k + 2) % 3;
	left_rev.push({ b, u, st.tris[t0].adj[left_slot], st.tris[t0].constrained[left_slot] });

	bool reached = false;
	for (sz step = 0; step <= n_tris; step++)
	{
		if (st.tris[t_cur].constrained[e_exit]) return CDT_FAILED~;
		int t_next = st.tris[t_cur].adj[e_exit];
		if (t_next < 0 || !st.tris[t_next].alive) return CDT_FAILED~;

		int ne = cdt_find_edge(&st.tris[t_next], b, a);
		if (ne < 0) return CDT_FAILED~;
		int w = st.tris[t_next].v[(ne + 2) % 3];
		strip.push(t_next);

		int e_aw = (ne + 1) % 3;
		int e_wb = (ne + 2) % 3;

		if (w == v)
		{
			right_fwd.push({ a, v, st.tris[t_next].adj[e_aw], st.tris[t_next].constrained[e_aw] });
			left_rev.push({ v, b, st.tris[t_next].adj[e_wb], st.tris[t_next].constrained[e_wb] });
			reached = true;
			break;
		}

		int sw = kmath::pred_sign(kmath::orient2d(st.pos[u], st.pos[v], st.pos[w]));
		if (sw > 0)
		{
			left_rev.push({ w, b, st.tris[t_next].adj[e_wb], st.tris[t_next].constrained[e_wb] });
			t_cur = t_next;
			e_exit = e_aw;
			b = w;
		}
		else if (sw < 0)
		{
			right_fwd.push({ a, w, st.tris[t_next].adj[e_aw], st.tris[t_next].constrained[e_aw] });
			t_cur = t_next;
			e_exit = e_wb;
			a = w;
		}
		else
		{
			return CDT_FAILED~;
		}
	}
	if (!reached) return CDT_FAILED~;

	// Assemble CCW cavity boundary polygons L (with edge u -> v) and R (with edge v -> u).
	List {int} left_poly;
	left_poly.tinit(left_rev.len() + 1);
	left_poly.push(u);
	for (sz i = left_rev.len() - 1; i >= 0; i--)
	{
		left_poly.push(left_rev[i].a);
	}

	List {int} right_poly;
	right_poly.tinit(right_fwd.len() + 1);
	right_poly.push(v);
	for (sz i = 0; i < right_fwd.len(); i++)
	{
		right_poly.push(right_fwd[i].a);
	}

	List {int[3]} left_tris;
	left_tris.tinit(left_poly.len() - 2);
	cdt_ear_clip(st, left_poly.array_view(), &left_tris)!;

	List {int[3]} right_tris;
	right_tris.tinit(right_poly.len() - 2);
	cdt_ear_clip(st, right_poly.array_view(), &right_tris)!;

	sz num_left = left_tris.len();
	sz total_new = num_left + right_tris.len();
	if (total_new != strip.len()) return CDT_FAILED~;

	HashMap {ulong, CdtEdgeSlot} edge_map;
	edge_map.tinit(total_new * 4 + 8);

	st.tag_gen++;
	int gen_left = st.tag_gen;
	st.tag_gen++;
	int gen_right = st.tag_gen;

	// Reuse the crossed strip's triangle slots and stitch all internal edges + `(u, v)`.
	for (sz i = 0; i < total_new; i++)
	{
		int t_idx = strip[i];
		int[3] verts = i < num_left ? left_tris[i] : right_tris[i - num_left];
		st.tris[t_idx] = (CdtWorkTri){
			.v = verts,
			.adj = { -1, -1, -1 },
			.constrained = { false, false, false },
			.alive = true,
		};
		st.tri_tag[t_idx] = i < num_left ? gen_left : gen_right;

		for (int e = 0; e < 3; e++)
		{
			int ea = verts[e];
			int eb = verts[(e + 1) % 3];
			ulong twin_key = directed_edge_key((uint)eb, (uint)ea);
			if (try twin = edge_map.get(twin_key))
			{
				st.tris[t_idx].adj[e] = twin.tri;
				st.tris[twin.tri].adj[twin.edge] = t_idx;
				if ((ea == u && eb == v) || (ea == v && eb == u))
				{
					st.tris[t_idx].constrained[e] = true;
					st.tris[twin.tri].constrained[twin.edge] = true;
				}
			}
			edge_map.set(directed_edge_key((uint)ea, (uint)eb), { t_idx, e });
		}
	}

	// Stitch all external boundary edges of L and R back to surrounding triangles.
	cdt_stitch_cavity_edges(st, left_rev.array_view(), &edge_map)!;
	cdt_stitch_cavity_edges(st, right_fwd.array_view(), &edge_map)!;

	int[] strip_view = strip.array_view();
	cdt_optimize_cavity(st, strip_view[:num_left], gen_left);
	cdt_optimize_cavity(st, strip_view[num_left:right_tris.len()], gen_right);
}

fn void? cdt_recover_segment(CdtState* st, int u0, int v0) @local
{
	if (u0 == v0) return;
	Vec2d pa = st.pos[u0];
	Vec2d pb = st.pos[v0];
	Vec2d ab = pb - pa;
	Vec2d ba = pa - pb;
	char shared_outer = st.outer_mask[u0] & st.outer_mask[v0];

	// Collect all existing vertices lying strictly on segment (u0, v0) to split into atomic pieces.
	List {CdtParamVert} collinear;
	collinear.tinit();
	sz n_verts = st.pos.len();
	for (sz w = 0; w < n_verts; w++)
	{
		int wi = (int)w;
		if (wi == u0 || wi == v0) continue;
		Vec2d pw = st.pos[w];
		bool on_line = kmath::orient2d(pa, pb, pw) == 0.0
			|| (shared_outer & st.outer_mask[w]) != 0;
		if (!on_line) continue;
		double da = (pw - pa).dot(ab);
		double db = (pw - pb).dot(ba);
		if (da > 0.0 && db > 0.0)
		{
			collinear.push({ wi, da });
		}
	}

	if (collinear.len() > 1)
	{
		sort::quicksort(collinear.array_view(), &cdt_cmp_param);
	}

	int prev = u0;
	foreach (cv : collinear)
	{
		cdt_recover_atomic_segment(st, prev, cv.vert)!;
		prev = cv.vert;
	}
	cdt_recover_atomic_segment(st, prev, v0)!;
}

// Classify, snap near-outer-edge points, reject outside points, and deduplicate `pts[3..]`.
fn void cdt_ingest_points(
	CdtState* st,
	CdtPoint[] pts,
	double[3] edge_len,
	double outer_tol,
	double merge_tol_sq,
	int[] alias_map) @local
{
	Vec2d p0 = st.pos[0];
	Vec2d p1 = st.pos[1];
	Vec2d p2 = st.pos[2];

	for PTS: (sz i = 3; i < pts.len; i++)
	{
		Vec2d p = pts[i].pos;

		for (int k = 0; k < 3; k++)
		{
			if (cdt_dist_sq(p, st.pos[k]) <= merge_tol_sq)
			{
				alias_map[i] = k;
				continue PTS;
			}
		}

		double[3] orient = {
			kmath::orient2d(p0, p1, p),
			kmath::orient2d(p1, p2, p),
			kmath::orient2d(p2, p0, p),
		};
		double[3] sd = {
			orient[0] / edge_len[0],
			orient[1] / edge_len[1],
			orient[2] / edge_len[2],
		};

		if (sd[0] < -outer_tol || sd[1] < -outer_tol || sd[2] < -outer_tol) continue;

		int best_e = -1;
		double best_abs = outer_tol + 1.0;
		double best_t = 0.0;
		for (int e = 0; e < 3; e++)
		{
			double a_sd = math::abs(sd[e]);
			if (a_sd > outer_tol) continue;
			Vec2d pa = st.pos[e];
			Vec2d pb = st.pos[(sz)((e + 1) % 3)];
			Vec2d ab = pb - pa;
			double t = (p - pa).dot(ab) / ab.dot(ab);
			if (t <= 0.0 || t >= 1.0) continue;
			if (a_sd < best_abs)
			{
				best_abs = a_sd;
				best_e = e;
				best_t = t;
			}
		}

		Vec2d cand_pos = p;
		char mask = 0;
		if (best_e >= 0)
		{
			int a_idx = best_e;
			int b_idx = (best_e + 1) % 3;
			Vec2d pa = st.pos[a_idx];
			Vec2d pb = st.pos[b_idx];
			cand_pos = orient[best_e] == 0.0 ? p : (pa + (pb - pa) * best_t);
			if (cdt_dist_sq(cand_pos, pa) <= merge_tol_sq)
			{
				alias_map[i] = a_idx;
				continue;
			}
			if (cdt_dist_sq(cand_pos, pb) <= merge_tol_sq)
			{
				alias_map[i] = b_idx;
				continue;
			}
			mask = (char)(1 << best_e);
		}
		else if (sd[0] < 0.0 || sd[1] < 0.0 || sd[2] < 0.0)
		{
			// Slightly outside past a base corner and not within merge tolerance of any corner.
			continue;
		}

		for (sz u = 0; u < st.pos.len(); u++)
		{
			if (cdt_dist_sq(cand_pos, st.pos[u]) <= merge_tol_sq)
			{
				alias_map[i] = (int)u;
				continue PTS;
			}
		}

		int new_v = (int)st.pos.len();
		st.pos.push(cand_pos);
		st.global_ids.push(pts[i].global_id);
		st.outer_mask.push(mask);
		alias_map[i] = new_v;
	}
}

// Insert all outer-edge vertices sorted along each outer edge to guarantee zero T-junctions.
fn void? cdt_insert_outer_vertices(CdtState* st) @local
{
	for (int oe = 0; oe < 3; oe++)
	{
		int start_v = oe;
		int end_v = (oe + 1) % 3;
		Vec2d pa = st.pos[start_v];
		Vec2d ab = st.pos[end_v] - pa;
		char bit = (char)(1 << oe);

		List {CdtParamVert} on_edge;
		on_edge.tinit();
		for (sz v = 3; v < st.pos.len(); v++)
		{
			if (st.outer_mask[v] == bit)
			{
				on_edge.push({ (int)v, (st.pos[v] - pa).dot(ab) });
			}
		}
		if (on_edge.len() > 1)
		{
			sort::quicksort(on_edge.array_view(), &cdt_cmp_param);
		}

		int cur_start = start_v;
		foreach (pv : on_edge)
		{
			int found_t = -1;
			int found_e = -1;
			for FIND_EDGE: (sz ti = 0; ti < st.tris.len(); ti++)
			{
				CdtWorkTri* t = &st.tris[ti];
				if (!t.alive) continue;
				for (int e = 0; e < 3; e++)
				{
					if (t.adj[e] < 0 && t.v[e] == cur_start && t.v[(e + 1) % 3] == end_v)
					{
						found_t = (int)ti;
						found_e = e;
						break FIND_EDGE;
					}
				}
			}
			if (found_t < 0) return CDT_FAILED~;
			cdt_split_boundary_edge(st, found_t, found_e, pv.vert);
			cur_start = pv.vert;
		}
	}
}

// Insert all strictly interior vertices incrementally with Delaunay legalization.
fn void? cdt_insert_interior_vertices(CdtState* st) @local
{
	for (sz v = 3; v < st.pos.len(); v++)
	{
		if (st.outer_mask[v] != 0) continue;
		Vec2d pv = st.pos[v];
		int t_idx = cdt_locate_point(st, pv);
		if (t_idx < 0) return CDT_FAILED~;

		CdtWorkTri* t = &st.tris[t_idx];
		double o0 = kmath::orient2d(st.pos[t.v[0]], st.pos[t.v[1]], pv);
		double o1 = kmath::orient2d(st.pos[t.v[1]], st.pos[t.v[2]], pv);
		double o2 = kmath::orient2d(st.pos[t.v[2]], st.pos[t.v[0]], pv);

		if (o0 > 0.0 && o1 > 0.0 && o2 > 0.0)
		{
			cdt_split_interior(st, t_idx, (int)v);
			continue;
		}

		int zero_count = (o0 == 0.0 ? 1 : 0) + (o1 == 0.0 ? 1 : 0) + (o2 == 0.0 ? 1 : 0);
		if (zero_count != 1) return CDT_FAILED~;
		int e = o0 == 0.0 ? 0 : (o1 == 0.0 ? 1 : 2);
		if (st.tris[t_idx].adj[e] < 0)
		{
			cdt_split_boundary_edge(st, t_idx, e, (int)v);
		}
		else
		{
			cdt_split_interior_edge(st, t_idx, e, (int)v)!;
		}
	}
}

<*
 Compute a 2D Constrained Delaunay Triangulation inside a CCW base triangle.

 `pts[0]`, `pts[1]`, `pts[2]` must form a non-degenerate counter-clockwise outer base
 triangle (`kmath::orient2d(pts[0].pos, pts[1].pos, pts[2].pos) > 0`). Additional points
 `pts[3..]` inside or on the three outer edges are inserted (preserving zero T-junctions on
 outer edges); points within `1e-11` of an existing vertex are aliased, near-outer-edge
 points within `1e-11` snap onto their outer edge, and points strictly outside are ignored.
 All segments in `segs` are split at intermediate collinear vertices and recovered as
 explicit constrained edges; proper interior crossings between unconstrained-split segments
 fail cleanly with `CDT_FAILED`.

 @param [in] pts : "Input 2D points; `pts[0..2]` form the CCW outer base triangle"
 @param [in] segs : "Constrained segments indexed into `pts`"
 @param [&inout] allocator : "Allocator for the returned triangle list"

 @return "CCW triangles referencing canonical `global_id` vertex IDs (caller owns and frees)"
 @return? CDT_INVALID_INPUT, CDT_FAILED
*>
fn List {CdtTri}? triangulate_constrained_tri(
	CdtPoint[] pts,
	CdtSeg[] segs,
	Allocator allocator = mem) => @pool()
{
	if (pts.len < 3) return CDT_INVALID_INPUT~;
	foreach (pt : pts)
	{
		if (!cdt_is_finite(pt.pos)) return CDT_INVALID_INPUT~;
	}

	Vec2d p0 = pts[0].pos;
	Vec2d p1 = pts[1].pos;
	Vec2d p2 = pts[2].pos;
	double base_area2 = kmath::orient2d(p0, p1, p2);
	if (base_area2 <= 0.0) return CDT_INVALID_INPUT~;

	foreach (seg : segs)
	{
		if (seg.a < 0 || seg.a >= pts.len || seg.b < 0 || seg.b >= pts.len)
		{
			return CDT_INVALID_INPUT~;
		}
	}

	double[3] edge_len = {
		math::sqrt(cdt_dist_sq(p0, p1)),
		math::sqrt(cdt_dist_sq(p1, p2)),
		math::sqrt(cdt_dist_sq(p2, p0)),
	};
	double max_edge = math::max(edge_len[0], math::max(edge_len[1], edge_len[2]));
	if (max_edge <= 0.0) return CDT_INVALID_INPUT~;
	double min_height = base_area2 / max_edge;

	// Scale tolerances down on microscopic triangles so a valid tiny triangle never collapses.
	double outer_tol = math::min(CDT_OUTER_TOL, min_height * 1e-4);
	double merge_tol = math::min(CDT_MERGE_TOL, outer_tol);
	double merge_tol_sq = merge_tol * merge_tol;

	CdtState st;
	st.pos.tinit(pts.len);
	st.global_ids.tinit(pts.len);
	st.outer_mask.tinit(pts.len);
	st.tris.tinit(pts.len * 2 + 4);
	st.tri_tag.tinit(pts.len * 2 + 4);
	st.flip_stack.tinit(64);
	st.tag_gen = 0;
	st.last_tri = 0;

	int[] alias_map = alloc::new_array(tmem, int, pts.len);
	for (sz i = 0; i < pts.len; i++) alias_map[i] = -1;

	// Seed the 3 CCW base triangle corners with outer-edge incidence bitmasks.
	st.pos.push(p0);
	st.global_ids.push(pts[0].global_id);
	st.outer_mask.push(0b101);
	alias_map[0] = 0;

	st.pos.push(p1);
	st.global_ids.push(pts[1].global_id);
	st.outer_mask.push(0b011);
	alias_map[1] = 1;

	st.pos.push(p2);
	st.global_ids.push(pts[2].global_id);
	st.outer_mask.push(0b110);
	alias_map[2] = 2;

	cdt_ingest_points(&st, pts, edge_len, outer_tol, merge_tol_sq, alias_map);

	// Reject any constrained segment referencing an ignored out-of-bounds vertex.
	foreach (seg : segs)
	{
		if (alias_map[seg.a] < 0 || alias_map[seg.b] < 0)
		{
			return CDT_INVALID_INPUT~;
		}
	}

	// Step 1: Seed triangulation with the CCW base triangle (0, 1, 2).
	cdt_push_tri(&st, (CdtWorkTri){
		.v = { 0, 1, 2 },
		.adj = { -1, -1, -1 },
		.constrained = { false, false, false },
		.alive = true,
	});

	// Step 2: Insert outer-edge vertices first (zero T-junctions), then interior vertices.
	cdt_insert_outer_vertices(&st)!;
	cdt_insert_interior_vertices(&st)!;

	// Step 3: Recover all constrained segments.
	foreach (seg : segs)
	{
		int u = alias_map[seg.a];
		int v = alias_map[seg.b];
		cdt_recover_segment(&st, u, v)!;
	}

	// Step 4: Emit surviving CCW triangles mapped back to canonical global 3D vertex IDs.
	sz alive_count = 0;
	foreach (t : st.tris)
	{
		if (t.alive) alive_count++;
	}

	List {CdtTri} out;
	out.init(allocator, alive_count);
	defer catch out.free();

	foreach (t : st.tris)
	{
		if (!t.alive) continue;
		if (kmath::orient2d(st.pos[t.v[0]], st.pos[t.v[1]], st.pos[t.v[2]]) <= 0.0)
		{
			return CDT_FAILED~;
		}
		out.push({
			st.global_ids[t.v[0]],
			st.global_ids[t.v[1]],
			st.global_ids[t.v[2]],
		});
	}

	return out;
}

// --- General polygon face triangulation (ear-clipping + constrained Delaunay edge flips) ---

struct PolyWorkTri @local
{
	int[3] v;    // CCW local corner indices in [0, n)
	int[3] adj;  // neighbor triangle across edge (v[e] -> v[(e+1)%3]), or -1 on polygon boundary
}

fn Vec3d poly_loop_newell_normal(Vec3d[] verts, uint[] loop) @local
{
	Vec3d n = { 0, 0, 0 };
	sz count = loop.len;
	for (sz i = 0; i < count; i++)
	{
		Vec3d a = verts[loop[i]];
		Vec3d b = verts[loop[(i + 1) % count]];
		n.x += (a.y - b.y) * (a.z + b.z);
		n.y += (a.z - b.z) * (a.x + b.x);
		n.z += (a.x - b.x) * (a.y + b.y);
	}
	return kmath::vec3d_safe_norm(n);
}

fn bool poly_project_loop_2d(Vec3d[] verts, uint[] loop, Vec3d normal, Vec2d[] out_pts) @local
{
	if (normal.dot(normal) <= 0.5) return false;
	Vec3d u;
	Vec3d v;
	kmath::orthonormal_basis_d(normal, &u, &v);

	Vec3d origin = verts[loop[0]];
	if (!kmath::is_finite_vec3d(origin)) return false;
	for (sz i = 0; i < loop.len; i++)
	{
		Vec3d p = verts[loop[i]];
		if (!kmath::is_finite_vec3d(p)) return false;
		Vec3d d = p - origin;
		out_pts[i] = { d.dot(u), d.dot(v) };
	}
	return true;
}

<* Twice the signed area of a 2D polygon loop via the shoelace formula (positive for CCW). *>
fn double poly_signed_area2(Vec2d[] pts) @private
{
	double area2 = 0.0;
	sz n = pts.len;
	for (sz i = 0; i < n; i++)
	{
		Vec2d a = pts[i];
		Vec2d b = pts[(i + 1) % n];
		area2 += a.x * b.y - a.y * b.x;
	}
	return area2;
}

// Compute sin^2(min_angle) of a CCW triangle without sqrt/trig.
// The minimum angle is always <= 60 deg (opposite the shortest edge), where sin^2 is strictly monotone.
fn double poly_tri_min_sin2(Vec2d a, Vec2d b, Vec2d c, double area2) @local @inline
{
	if (area2 <= 0.0) return 0.0;
	double d0 = cdt_dist_sq(a, b);
	double d1 = cdt_dist_sq(b, c);
	double d2 = cdt_dist_sq(c, a);
	double denom;
	if (d0 <= d1 && d0 <= d2)
	{
		denom = d1 * d2;
	}
	else if (d1 <= d0 && d1 <= d2)
	{
		denom = d0 * d2;
	}
	else
	{
		denom = d0 * d1;
	}
	if (denom <= 0.0) return 0.0;
	return (area2 * area2) / denom;
}

<*
 @param count : "Polygon vertex count"
 @param [out] out_tris : "Output triangle buffer"
*>
fn void poly_emit_fan(sz count, sz[3][] out_tris) @local
{
	for (sz k = 1; k + 1 < count; k++)
	{
		out_tris[k - 1] = { 0, k, k + 1 };
	}
}

<*
 @param pts : "CCW 2D quad corners"
 @param [out] out_tris : "Output triangle buffer (len >= 2)"
*>
fn void poly_triangulate_quad_2d(Vec2d[4] pts, sz[3][] out_tris) @local
{
	double[4] turn;
	for (sz i = 0; i < 4; i++)
	{
		turn[i] = kmath::orient2d(pts[(i + 3) % 4], pts[i], pts[(i + 1) % 4]);
	}

	bool valid_02 = turn[1] > 0.0 && turn[3] > 0.0;
	bool valid_13 = turn[2] > 0.0 && turn[0] > 0.0;

	// Concave or 3-collinear quad: split from the reflex/flat vertex across its opposite diagonal.
	if (valid_02 && !valid_13)
	{
		sz r = turn[0] <= 0.0 ? 0 : 2;
		out_tris[0] = { r, (r + 1) % 4, (r + 2) % 4 };
		out_tris[1] = { r, (r + 2) % 4, (r + 3) % 4 };
		return;
	}
	if (valid_13 && !valid_02)
	{
		sz r = turn[1] <= 0.0 ? 1 : 3;
		out_tris[0] = { r, (r + 1) % 4, (r + 2) % 4 };
		out_tris[1] = { r, (r + 2) % 4, (r + 3) % 4 };
		return;
	}

	// Convex quad: flip to (1, 3) only if strictly Delaunay with larger min angle;
	// cocircular ties (squares, rectangles, isosceles trapezoids) stay on (0, 2).
	if (valid_02 && valid_13 && kmath::incircle2d(pts[0], pts[1], pts[2], pts[3]) > 0.0)
	{
		double min_02 = math::min(
			poly_tri_min_sin2(pts[0], pts[1], pts[2], turn[1]),
			poly_tri_min_sin2(pts[0], pts[2], pts[3], turn[3]));
		double min_13 = math::min(
			poly_tri_min_sin2(pts[1], pts[2], pts[3], turn[2]),
			poly_tri_min_sin2(pts[1], pts[3], pts[0], turn[0]));
		if (min_13 > min_02 * (1.0 + 1e-9))
		{
			out_tris[0] = { 1, 2, 3 };
			out_tris[1] = { 1, 3, 0 };
			return;
		}
	}

	out_tris[0] = { 0, 1, 2 };
	out_tris[1] = { 0, 2, 3 };
}

fn bool poly_ear_blocked_closed(Vec2d[] pts, int[] rem, int prev, int curr, int next) @local
{
	Vec2d p_prev = pts[prev];
	Vec2d p_curr = pts[curr];
	Vec2d p_next = pts[next];
	foreach (z : rem)
	{
		if (z == prev || z == curr || z == next) continue;
		Vec2d pz = pts[z];
		if (kmath::orient2d(p_prev, p_curr, pz) >= 0.0
			&& kmath::orient2d(p_curr, p_next, pz) >= 0.0
			&& kmath::orient2d(p_next, p_prev, pz) >= 0.0)
		{
			return true;
		}
	}
	return false;
}

fn bool poly_ear_blocked_interior(Vec2d[] pts, int[] rem, int prev, int curr, int next) @local
{
	Vec2d p_prev = pts[prev];
	Vec2d p_curr = pts[curr];
	Vec2d p_next = pts[next];
	foreach (z : rem)
	{
		if (z == prev || z == curr || z == next) continue;
		Vec2d pz = pts[z];
		if (kmath::orient2d(p_prev, p_curr, pz) > 0.0
			&& kmath::orient2d(p_curr, p_next, pz) > 0.0
			&& kmath::orient2d(p_next, p_prev, pz) >= 0.0)
		{
			return true;
		}
	}
	return false;
}

fn sz poly_ear_interior_count(Vec2d[] pts, int[] rem, int prev, int curr, int next) @local
{
	Vec2d p_prev = pts[prev];
	Vec2d p_curr = pts[curr];
	Vec2d p_next = pts[next];
	sz count = 0;
	foreach (z : rem)
	{
		if (z == prev || z == curr || z == next) continue;
		Vec2d pz = pts[z];
		if (kmath::orient2d(p_prev, p_curr, pz) > 0.0
			&& kmath::orient2d(p_curr, p_next, pz) > 0.0
			&& kmath::orient2d(p_next, p_prev, pz) > 0.0)
		{
			count++;
		}
	}
	return count;
}

fn sz poly_pick_ear(Vec2d[] pts, int[] rem, double area_eps) @local
{
	sz n = rem.len;
	sz best_idx = -1;
	double best_score = -1.0;

	// Pass 1: strict ear with area above collinear noise and no other vertex in closed triangle.
	for (sz i = 0; i < n; i++)
	{
		int prev = rem[(i + n - 1) % n];
		int curr = rem[i];
		int next = rem[(i + 1) % n];
		double area2 = kmath::orient2d(pts[prev], pts[curr], pts[next]);
		if (area2 <= area_eps) continue;
		if (poly_ear_blocked_closed(pts, rem, prev, curr, next)) continue;

		double score = poly_tri_min_sin2(pts[prev], pts[curr], pts[next], area2);
		if (best_idx < 0 || score > best_score * (1.0 + 1e-9))
		{
			best_score = score;
			best_idx = i;
			if (n > 128 && score >= 0.06) return best_idx;
		}
	}
	if (best_idx >= 0) return best_idx;

	// Pass 2: accept any strictly positive ear allowing boundary-touching (pinched/duplicate) vertices.
	for (sz i = 0; i < n; i++)
	{
		int prev = rem[(i + n - 1) % n];
		int curr = rem[i];
		int next = rem[(i + 1) % n];
		double area2 = kmath::orient2d(pts[prev], pts[curr], pts[next]);
		if (area2 <= 0.0) continue;
		if (poly_ear_blocked_interior(pts, rem, prev, curr, next)) continue;

		double score = poly_tri_min_sin2(pts[prev], pts[curr], pts[next], area2);
		if (best_idx < 0 || score > best_score * (1.0 + 1e-9))
		{
			best_score = score;
			best_idx = i;
		}
	}
	if (best_idx >= 0) return best_idx;

	// Pass 3: degenerate/collinear fallback — fewest strictly interior vertices, then largest area >= 0.
	sz best_inside = sz::max;
	double best_area = -1.0;
	for (sz i = 0; i < n; i++)
	{
		int prev = rem[(i + n - 1) % n];
		int curr = rem[i];
		int next = rem[(i + 1) % n];
		double area2 = kmath::orient2d(pts[prev], pts[curr], pts[next]);
		if (area2 < 0.0) continue;
		sz inside = poly_ear_interior_count(pts, rem, prev, curr, next);
		if (best_idx < 0 || inside < best_inside
			|| (inside == best_inside && area2 > best_area * (1.0 + 1e-9)))
		{
			best_inside = inside;
			best_area = area2;
			best_idx = i;
		}
	}
	return best_idx;
}

fn bool poly_ear_clip_2d(Vec2d[] pts, double total_area2, int[3][] raw_tris) @local
{
	sz n_orig = pts.len;
	List {int} rem;
	rem.tinit(n_orig);
	for (sz i = 0; i < n_orig; i++) rem.push((int)i);

	double area_eps = total_area2 * 1e-13;
	sz out_count = 0;

	while (rem.len() > 3)
	{
		sz n = rem.len();
		sz pick = poly_pick_ear(pts, rem.array_view(), area_eps);
		if (pick < 0) return false;

		int prev = rem[(pick + n - 1) % n];
		int curr = rem[pick];
		int next = rem[(pick + 1) % n];
		raw_tris[out_count++] = { prev, curr, next };
		rem.remove_at(pick);
	}

	if (kmath::orient2d(pts[rem[0]], pts[rem[1]], pts[rem[2]]) < 0.0) return false;
	raw_tris[out_count++] = { rem[0], rem[1], rem[2] };
	return out_count == n_orig - 2;
}

fn int poly_find_edge(PolyWorkTri* t, int a, int b) @local @inline
{
	for (int e = 0; e < 3; e++)
	{
		if (t.v[e] == a && t.v[(e + 1) % 3] == b) return e;
	}
	return -1;
}

fn void poly_patch_neighbor(PolyWorkTri[] wtris, int nbr, int a, int b, int new_tri) @local
{
	if (nbr < 0) return;
	int ne = poly_find_edge(&wtris[nbr], a, b);
	if (ne >= 0) wtris[nbr].adj[ne] = new_tri;
}

// Maximize minimum angles across all internal diagonals without ever flipping polygon boundary edges.
fn void poly_lawson_flip_2d(Vec2d[] pts, PolyWorkTri[] wtris, sz poly_len) @local
{
	sz m = wtris.len;
	if (m < 2) return;

	List {CdtEdgeSlot} stack;
	stack.tinit(m * 3);
	for (sz ti = 0; ti < m; ti++)
	{
		for (int e = 0; e < 3; e++)
		{
			if (wtris[ti].adj[e] > (int)ti) stack.push({ (int)ti, e });
		}
	}

	int n_int = (int)poly_len;
	sz max_flips = 4 * poly_len * poly_len;
	if (max_flips > CDT_MAX_CAVITY_FLIPS) max_flips = CDT_MAX_CAVITY_FLIPS;

	sz flips = 0;
	while (flips < max_flips)
	{
		CdtEdgeSlot? item = stack.pop();
		if (catch item) break;
		int t = item.tri;
		int e = item.edge;
		int nbr = wtris[t].adj[e];
		if (nbr < 0) continue;

		int a = wtris[t].v[e];
		int b = wtris[t].v[(e + 1) % 3];
		int c = wtris[t].v[(e + 2) % 3];
		// Never flip a polygon boundary edge.
		if ((a + 1) % n_int == b || (b + 1) % n_int == a) continue;

		int ne = poly_find_edge(&wtris[nbr], b, a);
		if (ne < 0) continue;
		int d = wtris[nbr].v[(ne + 2) % 3];
		if (c == d) continue;

		// Both flipped triangles must stay strictly CCW (strict quad convexity).
		double o_cad = kmath::orient2d(pts[c], pts[a], pts[d]);
		double o_dbc = kmath::orient2d(pts[d], pts[b], pts[c]);
		if (o_cad <= 0.0 || o_dbc <= 0.0) continue;

		double o_abc = kmath::orient2d(pts[a], pts[b], pts[c]);
		double o_bad = kmath::orient2d(pts[b], pts[a], pts[d]);
		bool should_flip = o_abc <= 0.0 || o_bad <= 0.0;
		if (!should_flip && kmath::incircle2d(pts[a], pts[b], pts[c], pts[d]) > 0.0)
		{
			double min_cur = math::min(
				poly_tri_min_sin2(pts[a], pts[b], pts[c], o_abc),
				poly_tri_min_sin2(pts[b], pts[a], pts[d], o_bad));
			double min_new = math::min(
				poly_tri_min_sin2(pts[c], pts[a], pts[d], o_cad),
				poly_tri_min_sin2(pts[d], pts[b], pts[c], o_dbc));
			should_flip = min_new > min_cur * (1.0 + 1e-9);
		}
		if (!should_flip) continue;

		int adj_bc = wtris[t].adj[(e + 1) % 3];
		int adj_ca = wtris[t].adj[(e + 2) % 3];
		int adj_ad = wtris[nbr].adj[(ne + 1) % 3];
		int adj_db = wtris[nbr].adj[(ne + 2) % 3];

		wtris[t] = { .v = { c, a, d }, .adj = { adj_ca, adj_ad, nbr } };
		wtris[nbr] = { .v = { d, b, c }, .adj = { adj_db, adj_bc, t } };

		poly_patch_neighbor(wtris, adj_ad, d, a, t);
		poly_patch_neighbor(wtris, adj_bc, c, b, nbr);

		if (adj_ca >= 0) stack.push({ t, 0 });
		if (adj_ad >= 0) stack.push({ t, 1 });
		if (adj_db >= 0) stack.push({ nbr, 0 });
		if (adj_bc >= 0) stack.push({ nbr, 1 });
		flips++;
	}
}

<*
 @param [in] pts : "CCW 2D polygon vertices (len > 4)"
 @param total_area2 : "Twice the positive signed 2D area of `pts`"
 @param [out] out_tris : "Output triangle buffer (len >= pts.len - 2)"
*>
fn bool poly_triangulate_ngon_2d(Vec2d[] pts, double total_area2, sz[3][] out_tris) @local
{
	sz n = pts.len;
	sz m = n - 2;
	int[3][] raw_tris = alloc::new_array(tmem, int[3], m);
	if (!poly_ear_clip_2d(pts, total_area2, raw_tris)) return false;

	PolyWorkTri[] wtris = alloc::new_array(tmem, PolyWorkTri, m);
	HashMap {ulong, CdtEdgeSlot} edge_map;
	edge_map.tinit(m * 4 + 8);

	for (sz ti = 0; ti < m; ti++)
	{
		int[3] v = raw_tris[ti];
		wtris[ti] = { .v = v, .adj = { -1, -1, -1 } };
		for (int e = 0; e < 3; e++)
		{
			int ea = v[e];
			int eb = v[(e + 1) % 3];
			if (try twin = edge_map.get(directed_edge_key((uint)eb, (uint)ea)))
			{
				wtris[ti].adj[e] = twin.tri;
				wtris[twin.tri].adj[twin.edge] = (int)ti;
			}
			edge_map.set(directed_edge_key((uint)ea, (uint)eb), { (int)ti, e });
		}
	}

	poly_lawson_flip_2d(pts, wtris, n);

	// Verify every output triangle is valid, CCW (non-inverted), and preserves total polygon area.
	double sum_area2 = 0.0;
	for (sz ti = 0; ti < m; ti++)
	{
		int v0 = wtris[ti].v[0];
		int v1 = wtris[ti].v[1];
		int v2 = wtris[ti].v[2];
		if (v0 < 0 || v1 < 0 || v2 < 0 || (sz)v0 >= n || (sz)v1 >= n || (sz)v2 >= n) return false;
		if (v0 == v1 || v1 == v2 || v2 == v0) return false;
		double o = kmath::orient2d(pts[v0], pts[v1], pts[v2]);
		if (o < 0.0 || !math::is_finite(o)) return false;
		sum_area2 += o;
	}
	if (sum_area2 <= 0.0 || math::abs(sum_area2 - total_area2) > total_area2 * 1e-5) return false;

	for (sz ti = 0; ti < m; ti++)
	{
		out_tris[ti] = { (sz)wtris[ti].v[0], (sz)wtris[ti].v[1], (sz)wtris[ti].v[2] };
	}
	return true;
}

// Project `loop` into a CCW 2D coordinate frame, retrying with Newell normal when caller normal projects flat.
fn double poly_project_loop_ccw(
	Vec3d[] verts,
	uint[] loop,
	Vec3d normal,
	bool allow_newell_fallback,
	Vec2d[] out_pts) @local
{
	if (!poly_project_loop_2d(verts, loop, normal, out_pts)) return 0.0;
	double area2 = poly_signed_area2(out_pts);
	if (area2 == 0.0 && allow_newell_fallback)
	{
		Vec3d newell = poly_loop_newell_normal(verts, loop);
		if (newell.dot(newell) > 0.5 && poly_project_loop_2d(verts, loop, newell, out_pts))
		{
			area2 = poly_signed_area2(out_pts);
		}
	}
	if (area2 < 0.0)
	{
		foreach (&p : out_pts) p.y = -p.y;
		area2 = -area2;
	}
	return math::is_finite(area2) ? area2 : 0.0;
}

<*
 Triangulate a single polygon face into counter-clockwise local corner-index triples in `[0, loop.len)`.

 Projects the loop onto an orthonormal 2D plane along `face_normal` (falling back to the loop's
 Newell normal), splits concave quads across the reflex diagonal and convex quads across the
 Delaunay max-min-angle diagonal (breaking cocircular ties in favor of `(0, 2)`), and runs
 ear-clipping plus bounded Lawson constrained Delaunay edge flips over internal diagonals for
 `loop.len > 4`. Falls back to a vertex-0 fan only when the projected polygon is degenerate.

 @param [in] verts : "Mesh vertex positions"
 @param [in] loop : "Face vertex index loop"
 @param face_normal : "Preferred face normal (zero vector falls back to Newell normal)"
 @param [out] out_tris : "Output buffer for local corner-index triples (`len >= loop.len - 2` when `loop.len >= 3`)"
 @require loop.len < 3 || out_tris.len >= loop.len - 2 : "Output buffer too small"

 @return "Number of triangles written (`0` when `loop.len < 3`, else `loop.len - 2`)"
*>
fn sz triangulate_face_corners(
	Vec3d[] verts,
	uint[] loop,
	Vec3d face_normal,
	sz[3][] out_tris)
{
	sz n = loop.len;
	if (n < 3) return 0;
	if (n == 3)
	{
		out_tris[0] = { 0, 1, 2 };
		return 1;
	}

	Vec3d normal;
	bool used_caller_normal = false;
	if (kmath::is_finite_vec3d(face_normal))
	{
		double n_len_sq = face_normal.dot(face_normal);
		if (math::abs(n_len_sq - 1.0) <= 1e-12)
		{
			normal = face_normal;
			used_caller_normal = true;
		}
		else if (n_len_sq > 1e-24)
		{
			normal = kmath::vec3d_safe_norm(face_normal);
			used_caller_normal = true;
		}
	}
	if (!used_caller_normal)
	{
		normal = poly_loop_newell_normal(verts, loop);
	}
	if (normal.dot(normal) <= 0.5)
	{
		poly_emit_fan(n, out_tris);
		return n - 2;
	}

	// Stack-only zero-allocation path for quads.
	if (n == 4)
	{
		Vec2d[4] qpts;
		double area2 = poly_project_loop_ccw(verts, loop, normal, used_caller_normal, qpts[..]);
		if (area2 <= 0.0)
		{
			poly_emit_fan(4, out_tris);
			return 2;
		}
		poly_triangulate_quad_2d(qpts, out_tris);
		return 2;
	}

	// General n-gon (`n > 4`): ear-clipping + constrained Delaunay Lawson edge flips in scratch memory.
	@pool()
	{
		Vec2d[] pts = alloc::new_array(tmem, Vec2d, n);
		double area2 = poly_project_loop_ccw(verts, loop, normal, used_caller_normal, pts);
		if (area2 <= 0.0 || !poly_triangulate_ngon_2d(pts, area2, out_tris))
		{
			poly_emit_fan(n, out_tris);
		}
	};
	return n - 2;
}
