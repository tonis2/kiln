<*
 Polyhedral edge beveling (chamfer and multi-segment round fillet) for `PolyMesh`.

 Builds a local half-edge cyclic fan around every vertex, clamps offsets uniformly
 so no face inverts or self-intersects, and stitches all vertex cases (`k = 0, 1, 2, 3, >= 4`)
 with exact shared arc vertex IDs so closed manifold inputs remain strictly watertight,
 outward-CCW 2-manifolds with zero T-junctions.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when bevel receives a non-positive/non-finite width or out-of-range segment count. *>
excuse INVALID_BEVEL_ARGS;

<* Maximum number of bevel profile segments allowed per `op_bevel_edges` call. *>
const int MAX_BEVEL_SEGS = 16;

const double BEVEL_EDGE_SHRINK_MAX @local = 0.90;
const double BEVEL_SLIDE_MAX @local = 0.45;
const double BEVEL_MIN_SIN @local = 0.25;
const double BEVEL_MIN_MITER_DENOM @local = 0.05;

struct BevelEdge @local
{
	uint v0;              // canonical min vertex index
	uint v1;              // canonical max vertex index
	sz face_left;         // face containing directed half-edge v0 -> v1 (-1 if absent)
	sz face_right;        // face containing directed half-edge v1 -> v0 (-1 if absent)
	sz primary_face;      // first encountered incident face (material donor)
	uint fwd_count;       // count of v0 -> v1 half-edges
	uint rev_count;       // count of v1 -> v0 half-edges
	bool manifold;        // true when exactly 1 fwd + 1 rev half-edge on two distinct faces
	bool selected;        // true when selected and bevelable
	double proj0_rate;    // axial consumption rate along v0 -> v1 when k(v0) >= 3
	double proj1_rate;    // axial consumption rate along v1 -> v0 when k(v1) >= 3
	sz arc_v0_offset;     // offset in `arc_verts` for CCW arc at v0 (length segs + 1)
	sz arc_v1_offset;     // offset in `arc_verts` for CCW arc at v1 (length segs + 1)
}

struct FanSpoke @local
{
	uint edge_idx;        // undirected edge index
	uint nb;              // neighbor vertex index (`v -> nb`)
	sz face_ccw;          // face on CCW/left side of `v -> nb`
	sz corner_ccw;        // corner slot of `v` in `face_ccw`
}

struct VertPlan @local
{
	sz fan_start;         // start index in `fan_spokes`
	sz fan_deg;           // number of spokes in cyclic fan
	bool closed;          // true when incident faces form one closed 2-manifold fan
	sz sel_start;         // start index in `vert_sel_spokes`
	sz sel_count;         // number of selected spokes `k`
	sz wedge_start;       // start index in `wedge_disps` (2 for k==1, k for k>=2)
}

struct BevelPlan @local
{
	PolyMesh* m;
	int segs;
	Vec3d[] fnormals;
	List {BevelEdge} edges;
	uint[] corner_next_edge;
	uint[] corner_prev_edge;
	sz[] corner_face;
	sz[] vert_corner_head;
	sz[] vert_corner_count;
	sz[] corner_next_at_vert;
	VertPlan[] vplans;
	List {FanSpoke} fan_spokes;
	sz active_sel;
	List {sz} vert_sel_spokes;
	List {Vec3d} wedge_disps;
	double w_eff;
	List {uint} arc_verts;
	sz[] repl_start;
	sz[] repl_len;
	List {uint} repl_verts;
}

fn Vec3d bevel_quad_bezier(Vec3d p0, Vec3d ctrl, Vec3d p1, double t) @local @inline
{
	double om = 1.0 - t;
	return (om * om) * p0 + (2.0 * om * t) * ctrl + (t * t) * p1;
}

fn Vec3d bevel_edge_unit_dir(PolyMesh* m, uint v, uint nb, double* out_len = null) @local @inline
{
	Vec3d d = m.verts[(sz)nb] - m.verts[(sz)v];
	double len = math::sqrt(d.dot(d));
	if (out_len != null) *out_len = len;
	if (len <= 1e-15) return { 0, 0, 0 };
	return d / len;
}

fn void bevel_store_edge_arc(BevelEdge* e, uint v, List {uint}* arc_verts, uint[] arc) @local
{
	sz offset = arc_verts.len();
	arc_verts.push_all(arc);
	if (e.v0 == v)
	{
		e.arc_v0_offset = offset;
	}
	else
	{
		e.arc_v1_offset = offset;
	}
}

fn void bevel_set_corner_single(
	sz slot,
	uint vid,
	sz[] repl_start,
	sz[] repl_len,
	List {uint}* repl_verts) @local @inline
{
	repl_start[slot] = repl_verts.len();
	repl_len[slot] = 1;
	repl_verts.push(vid);
}

fn void bevel_set_corner_slice(
	sz slot,
	uint[] vids,
	sz[] repl_start,
	sz[] repl_len,
	List {uint}* repl_verts) @local @inline
{
	repl_start[slot] = repl_verts.len();
	repl_len[slot] = vids.len;
	repl_verts.push_all(vids);
}

// Compute unit-width slide along an unselected spoke `u_nb` inside `face_idx`,
// keeping perpendicular distance to the selected spoke `sel_nb` equal to 1.0.
fn Vec3d bevel_slide_disp(
	PolyMesh* m,
	Vec3d[] fnormals,
	uint v,
	uint sel_nb,
	uint u_nb,
	sz face_idx,
	bool sel_is_outgoing,
	double* out_slide_rate,
	double* out_u_len) @local
{
	Vec3d n = fnormals[face_idx];
	Vec3d e_sel = bevel_edge_unit_dir(m, v, sel_nb);
	Vec3d e_u = bevel_edge_unit_dir(m, v, u_nb, out_u_len);

	// Outgoing edge `v -> sel_nb` has face interior to its left (`n x e_sel`);
	// incoming edge `sel_nb -> v` has face interior to the right of `v -> sel_nb` (`e_sel x n`).
	Vec3d in_sel = sel_is_outgoing ? n.cross(e_sel) : e_sel.cross(n);
	double sin_a = math::max(e_u.dot(in_sel), BEVEL_MIN_SIN);
	double rate = 1.0 / sin_a;
	*out_slide_rate = rate;
	return e_u * rate;
}

// Compute unit-width offset inside a single face corner bounded by two selected edges.
fn Vec3d bevel_two_edge_disp(
	PolyMesh* m,
	Vec3d[] fnormals,
	uint v,
	uint out_nb,
	uint in_nb,
	sz face_idx) @local
{
	Vec3d n = fnormals[face_idx];
	Vec3d e1 = bevel_edge_unit_dir(m, v, out_nb);
	Vec3d e2 = bevel_edge_unit_dir(m, v, in_nb);

	Vec3d in1 = n.cross(e1);
	Vec3d in2 = e2.cross(n);

	// Using `(in1 + in2) / (1 + in1.in2)` avoids 0/0 cancellation when edges are nearly collinear.
	double denom = 1.0 + in1.dot(in2);
	if (denom > BEVEL_MIN_MITER_DENOM)
	{
		return (in1 + in2) / denom;
	}

	// Extremely acute spike (< ~18 deg): push toward face centroid with bounded length.
	Vec3d to_centroid = kmath::vec3d_safe_norm(face_centroid(m, face_idx) - m.verts[(sz)v]);
	if (to_centroid.dot(to_centroid) > 0.5)
	{
		return to_centroid * (1.0 / math::sqrt(BEVEL_MIN_MITER_DENOM));
	}
	return kmath::vec3d_safe_norm(e1 + e2);
}

// Compute unit-width displacement for a wedge of `wedge_faces` faces walking CCW from `s_start` to `s_end`.
fn Vec3d bevel_wedge_disp(
	PolyMesh* m,
	Vec3d[] fnormals,
	uint v,
	FanSpoke[] fan,
	sz s_start,
	sz s_end,
	double* w_eff) @local
{
	sz deg = fan.len;
	sz count = (s_end - s_start + deg) % deg;
	if (count == 0) count = deg;

	if (count == 1)
	{
		return bevel_two_edge_disp(m, fnormals, v, fan[s_start].nb, fan[s_end].nb, fan[s_start].face_ccw);
	}

	if (count == 2)
	{
		sz u_idx = (s_start + 1) % deg;
		uint u_nb = fan[u_idx].nb;
		double rate0 = 0.0;
		double rate1 = 0.0;
		double u_len = 0.0;

		(void)bevel_slide_disp(m, fnormals, v, fan[s_start].nb, u_nb, fan[s_start].face_ccw, true, &rate0, &u_len);
		(void)bevel_slide_disp(m, fnormals, v, fan[s_end].nb, u_nb, fan[u_idx].face_ccw, false, &rate1, &u_len);

		double avg_rate = 0.5 * (rate0 + rate1);
		if (avg_rate > 1e-12 && u_len > 1e-15)
		{
			double lim = (BEVEL_SLIDE_MAX * u_len) / avg_rate;
			if (lim < *w_eff) *w_eff = lim;
		}
		return bevel_edge_unit_dir(m, v, u_nb) * avg_rate;
	}

	// 3+ faces in wedge: move along mean direction of interior unselected spokes.
	Vec3d dir_sum = { 0, 0, 0 };
	double min_u_len = double::max;
	for (sz step = 1; step < count; step++)
	{
		sz u_idx = (s_start + step) % deg;
		double u_len = 0.0;
		dir_sum += bevel_edge_unit_dir(m, v, fan[u_idx].nb, &u_len);
		if (u_len > 1e-15 && u_len < min_u_len) min_u_len = u_len;
	}

	Vec3d disp = kmath::vec3d_safe_norm(dir_sum);
	if (disp.dot(disp) <= 0.5)
	{
		double r0 = 0.0;
		double r1 = 0.0;
		double l0 = 0.0;
		double l1 = 0.0;
		Vec3d d0 = bevel_slide_disp(m, fnormals, v, fan[s_start].nb, fan[(s_start + 1) % deg].nb, fan[s_start].face_ccw, true, &r0, &l0);
		sz last_u = (s_start + count - 1) % deg;
		Vec3d d1 = bevel_slide_disp(m, fnormals, v, fan[s_end].nb, fan[last_u].nb, fan[last_u].face_ccw, false, &r1, &l1);
		disp = (d0 + d1) * 0.5;
	}

	double disp_len = math::sqrt(disp.dot(disp));
	if (disp_len > 1e-12 && min_u_len < double::max)
	{
		double lim = (BEVEL_SLIDE_MAX * min_u_len) / disp_len;
		if (lim < *w_eff) *w_eff = lim;
	}
	return disp;
}

// Emit a quadratic triangular Bezier grid patch for a valence-3 beveled corner (`segs >= 2`).
fn void bevel_emit_corner_tri_patch(
	PolyMesh* out,
	uint[] arc0,
	uint[] arc1,
	uint[] arc2,
	Vec3d v_ctrl0,
	Vec3d v_ctrl1,
	Vec3d v_ctrl2,
	int segs,
	FaceStyle style) @local
{
	// Boundary arcs in CCW order:
	//   arc1: A -> B (j == 0, i = 0..segs)
	//   arc2: B -> C (i + j == segs, j = 0..segs)
	//   arc0: C -> A (i == 0, j = segs..0)
	uint[MAX_BEVEL_SEGS + 1][MAX_BEVEL_SEGS + 1] grid;

	Vec3d pa = out.verts[(sz)arc1[0]];
	Vec3d pb = out.verts[(sz)arc1[segs]];
	Vec3d pc = out.verts[(sz)arc2[segs]];
	double inv_s = 1.0 / (double)segs;

	for (int i = 0; i <= segs; i++)
	{
		grid[i][0] = arc1[i];
	}
	for (int j = 0; j <= segs; j++)
	{
		grid[segs - j][j] = arc2[j];
		grid[0][j] = arc0[segs - j];
	}

	// Interior points follow the exact degree-2 triangular Bezier surface matching all 3 arcs.
	for (int j = 1; j < segs; j++)
	{
		for (int i = 1; i + j < segs; i++)
		{
			int r = segs - i - j;
			double u = (double)r * inv_s;
			double vb = (double)i * inv_s;
			double wb = (double)j * inv_s;
			Vec3d pt = (u * u) * pa + (vb * vb) * pb + (wb * wb) * pc
				+ (2.0 * u * vb) * v_ctrl1
				+ (2.0 * vb * wb) * v_ctrl2
				+ (2.0 * wb * u) * v_ctrl0;
			grid[i][j] = out.add_vert(pt);
		}
	}

	for (int j = 0; j < segs; j++)
	{
		for (int i = 0; i + j < segs; i++)
		{
			add_styled_face(out, { grid[i][j], grid[i + 1][j], grid[i][j + 1] }, style);
			if (i + j + 2 <= segs)
			{
				add_styled_face(out, { grid[i + 1][j], grid[i + 1][j + 1], grid[i][j + 1] }, style);
			}
		}
	}
}

// Emit concentric rings + smooth domed center fan for a high-valence corner (`k >= 4, segs >= 2`).
fn void bevel_emit_corner_ngon_patch(
	PolyMesh* out,
	uint[] ring0,
	Vec3d[] corner_pts,
	Vec3d[] edge_ctrls,
	int segs,
	FaceStyle style) @local
{
	sz n = ring0.len;
	sz k = corner_pts.len;

	Vec3d c_w = { 0, 0, 0 };
	Vec3d c_v = { 0, 0, 0 };
	for (sz m = 0; m < k; m++)
	{
		c_w += corner_pts[m];
		c_v += edge_ctrls[m];
	}
	double inv_k = 1.0 / (double)k;
	c_w *= inv_k;
	c_v *= inv_k;

	// Lift the corner center gently toward the average edge control point to round convex domes
	// while remaining flat on planar vertices and recessed on concave vertices.
	Vec3d c_corner = 0.25 * c_w + 0.75 * c_v;
	uint center_id = out.add_vert(c_corner);

	int ring_count = (segs + 1) / 2;
	if (ring_count <= 1)
	{
		for (sz i = 0; i < n; i++)
		{
			sz next = (i + 1) % n;
			add_styled_face(out, { center_id, ring0[i], ring0[next] }, style);
		}
		return;
	}

	uint[] prev_ring = alloc::new_array(tmem, uint, n);
	uint[] cur_ring = alloc::new_array(tmem, uint, n);
	for (sz i = 0; i < n; i++) prev_ring[i] = ring0[i];

	for (int r = 1; r < ring_count; r++)
	{
		double alpha = (double)r / (double)ring_count;
		for (sz i = 0; i < n; i++)
		{
			Vec3d p_outer = out.verts[(sz)ring0[i]];
			Vec3d mid_ctrl = (p_outer + c_v) * 0.5;
			Vec3d p = bevel_quad_bezier(p_outer, mid_ctrl, c_corner, alpha);
			cur_ring[i] = out.add_vert(p);
		}
		for (sz i = 0; i < n; i++)
		{
			sz next = (i + 1) % n;
			add_styled_face(out, { prev_ring[i], prev_ring[next], cur_ring[next], cur_ring[i] }, style);
		}
		for (sz i = 0; i < n; i++) prev_ring[i] = cur_ring[i];
	}

	for (sz i = 0; i < n; i++)
	{
		sz next = (i + 1) % n;
		add_styled_face(out, { center_id, prev_ring[i], prev_ring[next] }, style);
	}
}

// Build undirected edge table, half-edge incidence counts, and per-corner edge/vertex links.
fn bool bevel_build_topology(BevelPlan* plan, List {UndirectedEdge}* sel_edges) @local
{
	PolyMesh* m = plan.m;
	sz vert_count = m.verts.len();
	sz face_count = m.faces.len();
	sz total_corners = m.face_verts.len();

	plan.fnormals = alloc::new_array(tmem, Vec3d, face_count);
	for (sz fi = 0; fi < face_count; fi++) plan.fnormals[fi] = m.face_normal(fi);

	plan.edges.tinit(total_corners / 2 + 16);
	HashMap {ulong, uint} edge_map;
	edge_map.tinit(total_corners + 16);

	plan.corner_next_edge = alloc::new_array(tmem, uint, total_corners);
	plan.corner_prev_edge = alloc::new_array(tmem, uint, total_corners);
	foreach (&ei : plan.corner_next_edge) *ei = uint::max;
	foreach (&ei : plan.corner_prev_edge) *ei = uint::max;

	plan.corner_face = alloc::new_array(tmem, sz, total_corners);
	plan.vert_corner_head = alloc::new_array(tmem, sz, vert_count);
	plan.vert_corner_count = alloc::new_array(tmem, sz, vert_count);
	plan.corner_next_at_vert = alloc::new_array(tmem, sz, total_corners);
	foreach (&h : plan.vert_corner_head) *h = -1;

	for (sz fi = 0; fi < face_count; fi++)
	{
		Face f = m.faces[fi];
		if (f.count < 3) continue;
		uint[] loop = m.face_indices(fi);

		for (sz ci = 0; ci < f.count; ci++)
		{
			sz slot = f.start + ci;
			uint a = loop[ci];
			uint b = loop[(ci + 1) % f.count];

			plan.corner_face[slot] = fi;
			plan.corner_next_at_vert[slot] = plan.vert_corner_head[a];
			plan.vert_corner_head[a] = slot;
			plan.vert_corner_count[a]++;

			if (a == b) continue;
			uint lo = a < b ? a : b;
			uint hi = a < b ? b : a;
			ulong key = undirected_edge_key(lo, hi);

			uint ei;
			if (try existing = edge_map[key])
			{
				ei = existing;
			}
			else
			{
				ei = (uint)plan.edges.len();
				plan.edges.push({
					.v0 = lo,
					.v1 = hi,
					.face_left = -1,
					.face_right = -1,
					.primary_face = fi,
				});
				edge_map[key] = ei;
			}

			BevelEdge* e = &plan.edges[(sz)ei];
			if (a == lo)
			{
				if (e.fwd_count == 0) e.face_left = fi;
				e.fwd_count++;
			}
			else
			{
				if (e.rev_count == 0) e.face_right = fi;
				e.rev_count++;
			}

			plan.corner_next_edge[slot] = ei;
			sz next_slot = f.start + (ci + 1) % f.count;
			plan.corner_prev_edge[next_slot] = ei;
		}
	}

	if (plan.edges.len() == 0) return false;

	foreach (&e : plan.edges)
	{
		e.manifold = e.fwd_count == 1 && e.rev_count == 1 && e.face_left != e.face_right;
	}

	foreach (se : *sel_edges)
	{
		ulong key = undirected_edge_key(se.a, se.b);
		if (try ei = edge_map[key])
		{
			if (plan.edges[(sz)ei].manifold) plan.edges[(sz)ei].selected = true;
		}
	}
	return true;
}

// Build ordered CCW cyclic fans around every vertex and keep only edges with two closed manifold endpoints.
fn bool bevel_build_vertex_fans(BevelPlan* plan) @local
{
	PolyMesh* m = plan.m;
	sz vert_count = m.verts.len();
	sz total_corners = m.face_verts.len();

	plan.vplans = alloc::new_array(tmem, VertPlan, vert_count);
	plan.fan_spokes.tinit(total_corners + 8);
	List {sz} local_corners;
	local_corners.tinit(16);
	List {bool} local_visited;
	local_visited.tinit(16);

	for (sz vi = 0; vi < vert_count; vi++)
	{
		sz deg = plan.vert_corner_count[vi];
		if (deg < 3) continue;

		local_corners.clear();
		local_visited.clear();
		for (sz cur = plan.vert_corner_head[vi]; cur >= 0; cur = plan.corner_next_at_vert[cur])
		{
			local_corners.push(cur);
			local_visited.push(false);
		}

		sz start_pos = plan.fan_spokes.len();
		sz cur_local = 0;
		bool ok = true;

		for (sz step = 0; step < deg; step++)
		{
			if (local_visited[cur_local])
			{
				ok = false;
				break;
			}
			local_visited[cur_local] = true;

			sz slot = local_corners[cur_local];
			uint out_ei = plan.corner_next_edge[slot];
			uint in_ei = plan.corner_prev_edge[slot];
			if (out_ei == uint::max || in_ei == uint::max)
			{
				ok = false;
				break;
			}
			BevelEdge out_e = plan.edges[(sz)out_ei];
			BevelEdge in_e = plan.edges[(sz)in_ei];
			if (!out_e.manifold || !in_e.manifold)
			{
				ok = false;
				break;
			}

			uint nb = out_e.v0 == (uint)vi ? out_e.v1 : out_e.v0;
			plan.fan_spokes.push({
				.edge_idx = out_ei,
				.nb = nb,
				.face_ccw = plan.corner_face[slot],
				.corner_ccw = slot,
			});

			// Step CCW across the face from `out_ei` to `in_ei`, then across `in_ei` to the next face.
			sz next_face = in_e.v0 == (uint)vi ? in_e.face_left : in_e.face_right;
			sz next_local = -1;
			for (sz j = 0; j < deg; j++)
			{
				sz cand = local_corners[j];
				if (plan.corner_face[cand] == next_face && plan.corner_next_edge[cand] == in_ei)
				{
					next_local = j;
					break;
				}
			}
			if (next_local < 0)
			{
				ok = false;
				break;
			}
			cur_local = next_local;
		}

		if (ok && cur_local == 0)
		{
			plan.vplans[vi].fan_start = start_pos;
			plan.vplans[vi].fan_deg = deg;
			plan.vplans[vi].closed = true;
		}
		else
		{
			// Discard partial fan entries for non-closed or non-manifold vertices.
			while (plan.fan_spokes.len() > start_pos) (void)plan.fan_spokes.pop();
		}
	}

	sz active_sel = 0;
	foreach (&e : plan.edges)
	{
		if (!e.selected) continue;
		if (!plan.vplans[e.v0].closed || !plan.vplans[e.v1].closed)
		{
			e.selected = false;
			continue;
		}
		active_sel++;
	}
	plan.active_sel = active_sel;
	return active_sel > 0;
}

// Compute unit-width per-wedge displacements and clamp `plan.w_eff` uniformly to prevent inversion.
fn bool bevel_plan_and_clamp(BevelPlan* plan, double width) @local
{
	PolyMesh* m = plan.m;
	int segs = plan.segs;
	sz vert_count = m.verts.len();
	sz face_count = m.faces.len();
	sz total_corners = m.face_verts.len();

	plan.vert_sel_spokes.tinit(plan.active_sel * 2 + 8);
	plan.wedge_disps.tinit(plan.active_sel * 2 + 8);

	Vec3d[] corner_disp_start = alloc::new_array(tmem, Vec3d, total_corners);
	Vec3d[] corner_disp_end = alloc::new_array(tmem, Vec3d, total_corners);
	double w_eff = width;

	for (sz vi = 0; vi < vert_count; vi++)
	{
		VertPlan* vp = &plan.vplans[vi];
		if (!vp.closed) continue;

		FanSpoke[] fan = plan.fan_spokes.array_view()[vp.fan_start : vp.fan_deg];
		vp.sel_start = plan.vert_sel_spokes.len();
		for (sz i = 0; i < vp.fan_deg; i++)
		{
			if (plan.edges[(sz)fan[i].edge_idx].selected) plan.vert_sel_spokes.push(i);
		}
		sz k = plan.vert_sel_spokes.len() - vp.sel_start;
		vp.sel_count = k;
		if (k == 0) continue;

		vp.wedge_start = plan.wedge_disps.len();
		sz[] sel_idx = plan.vert_sel_spokes.array_view()[vp.sel_start : k];

		if (k == 1)
		{
			sz s0 = sel_idx[0];
			sz deg = vp.fan_deg;
			sz s_prev = (s0 + deg - 1) % deg;
			sz s_next = (s0 + 1) % deg;

			double rate_cw = 0.0;
			double len_cw = 0.0;
			Vec3d u_cw = bevel_slide_disp(m, plan.fnormals, (uint)vi, fan[s0].nb, fan[s_prev].nb, fan[s_prev].face_ccw, false, &rate_cw, &len_cw);

			double rate_ccw = 0.0;
			double len_ccw = 0.0;
			Vec3d u_ccw = bevel_slide_disp(m, plan.fnormals, (uint)vi, fan[s0].nb, fan[s_next].nb, fan[s0].face_ccw, true, &rate_ccw, &len_ccw);

			if (rate_cw > 1e-12 && len_cw > 1e-15)
			{
				double lim = (BEVEL_SLIDE_MAX * len_cw) / rate_cw;
				if (lim < w_eff) w_eff = lim;
			}
			if (rate_ccw > 1e-12 && len_ccw > 1e-15)
			{
				double lim = (BEVEL_SLIDE_MAX * len_ccw) / rate_ccw;
				if (lim < w_eff) w_eff = lim;
			}

			plan.wedge_disps.push(u_cw);
			plan.wedge_disps.push(u_ccw);

			sz cw_slot = fan[s_prev].corner_ccw;
			corner_disp_start[cw_slot] = u_cw;
			corner_disp_end[cw_slot] = u_cw;

			sz ccw_slot = fan[s0].corner_ccw;
			corner_disp_start[ccw_slot] = u_ccw;
			corner_disp_end[ccw_slot] = u_ccw;

			// Unbeveled faces across the vertex split the Bezier arc linearly in `w`.
			sz unbev_count = deg - 2;
			double inv_s = 1.0 / (double)segs;
			for (sz r = 0; r < unbev_count; r++)
			{
				sz fi_r = (s0 + deg - 2 - r) % deg;
				sz a0 = (r * (sz)segs) / unbev_count;
				sz a1 = ((r + 1) * (sz)segs) / unbev_count;
				double t0 = (double)a0 * inv_s;
				double t1 = (double)a1 * inv_s;
				sz slot = fan[fi_r].corner_ccw;
				corner_disp_end[slot] = ((1.0 - t0) * (1.0 - t0)) * u_cw + (t0 * t0) * u_ccw;
				corner_disp_start[slot] = ((1.0 - t1) * (1.0 - t1)) * u_cw + (t1 * t1) * u_ccw;
			}
		}
		else
		{
			for (sz wi = 0; wi < k; wi++)
			{
				sz s_start = sel_idx[wi];
				sz s_end = sel_idx[(wi + 1) % k];
				Vec3d u = bevel_wedge_disp(m, plan.fnormals, (uint)vi, fan, s_start, s_end, &w_eff);
				plan.wedge_disps.push(u);

				sz deg = vp.fan_deg;
				sz count = (s_end - s_start + deg) % deg;
				for (sz step = 0; step < count; step++)
				{
					sz slot = fan[(s_start + step) % deg].corner_ccw;
					corner_disp_start[slot] = u;
					corner_disp_end[slot] = u;
				}
			}

			// Record axial edge consumption rates for k >= 3 Bezier control point projection.
			if (k >= 3)
			{
				Vec3d[] w_slice = plan.wedge_disps.array_view()[vp.wedge_start : k];
				for (sz wi = 0; wi < k; wi++)
				{
					FanSpoke sp = fan[sel_idx[wi]];
					Vec3d u_mid = (w_slice[(wi + k - 1) % k] + w_slice[wi]) * 0.5;
					Vec3d e_dir = bevel_edge_unit_dir(m, (uint)vi, sp.nb);
					double proj_rate = u_mid.dot(e_dir);
					BevelEdge* e = &plan.edges[(sz)sp.edge_idx];
					if (e.v0 == (uint)vi)
					{
						e.proj0_rate = proj_rate;
					}
					else
					{
						e.proj1_rate = proj_rate;
					}
				}
			}
		}
	}

	// Uniform width clamp guaranteeing no face edge or bevel strip ever inverts.
	for (sz fi = 0; fi < face_count; fi++)
	{
		Face f = m.faces[fi];
		if (f.count < 3) continue;
		for (sz ci = 0; ci < f.count; ci++)
		{
			sz s0 = f.start + ci;
			sz s1 = f.start + (ci + 1) % f.count;
			Vec3d ev = m.verts[(sz)m.face_verts[s1]] - m.verts[(sz)m.face_verts[s0]];
			double len = math::sqrt(ev.dot(ev));
			if (len <= 1e-15) continue;
			Vec3d dir = ev / len;
			double shrink_rate = (corner_disp_start[s0] - corner_disp_end[s1]).dot(dir);
			if (shrink_rate > 1e-12)
			{
				double lim = (BEVEL_EDGE_SHRINK_MAX * len) / shrink_rate;
				if (lim < w_eff) w_eff = lim;
			}
		}
	}

	foreach (e : plan.edges)
	{
		if (!e.selected) continue;
		double total_proj = math::max(e.proj0_rate, 0.0) + math::max(e.proj1_rate, 0.0);
		if (total_proj <= 1e-12) continue;
		Vec3d ev = m.verts[(sz)e.v1] - m.verts[(sz)e.v0];
		double len = math::sqrt(ev.dot(ev));
		if (len <= 1e-15) continue;
		double lim = (BEVEL_EDGE_SHRINK_MAX * len) / total_proj;
		if (lim < w_eff) w_eff = lim;
	}

	plan.w_eff = w_eff;
	return w_eff > 1e-15;
}

// Emit output vertices, shared edge arcs, corner replacements, and valence >= 3 corner patches.
fn void bevel_emit_vertices(BevelPlan* plan, PolyMesh* out) @local
{
	PolyMesh* m = plan.m;
	int segs = plan.segs;
	double w_eff = plan.w_eff;
	sz vert_count = m.verts.len();
	sz total_corners = m.face_verts.len();

	plan.arc_verts.tinit(plan.active_sel * 2 * (sz)(segs + 1) + 16);
	plan.repl_start = alloc::new_array(tmem, sz, total_corners);
	plan.repl_len = alloc::new_array(tmem, sz, total_corners);
	plan.repl_verts.tinit(total_corners + plan.active_sel * (sz)segs + 16);

	uint[MAX_BEVEL_SEGS + 1] tmp_arc;
	uint[MAX_BEVEL_SEGS + 1] tmp_arc_rev;
	List {uint} corner_wids;
	corner_wids.tinit(16);
	List {Vec3d} corner_wpts;
	corner_wpts.tinit(16);
	List {Vec3d} corner_ectrls;
	corner_ectrls.tinit(16);
	List {sz} corner_arc_offsets;
	corner_arc_offsets.tinit(16);
	List {uint} ring0_buf;
	ring0_buf.tinit(64);

	for (sz vi = 0; vi < vert_count; vi++)
	{
		VertPlan vp = plan.vplans[vi];
		Vec3d vpos = m.verts[vi];

		if (!vp.closed || vp.sel_count == 0)
		{
			if (plan.vert_corner_head[vi] < 0) continue;
			uint vid = out.add_vert(vpos);
			for (sz cur = plan.vert_corner_head[vi]; cur >= 0; cur = plan.corner_next_at_vert[cur])
			{
				bevel_set_corner_single(cur, vid, plan.repl_start, plan.repl_len, &plan.repl_verts);
			}
			continue;
		}

		FanSpoke[] fan = plan.fan_spokes.array_view()[vp.fan_start : vp.fan_deg];
		sz[] sel_idx = plan.vert_sel_spokes.array_view()[vp.sel_start : vp.sel_count];
		sz k = vp.sel_count;
		double inv_s = 1.0 / (double)segs;

		if (k == 1)
		{
			sz s0 = sel_idx[0];
			sz deg = vp.fan_deg;
			sz s_prev = (s0 + deg - 1) % deg;
			Vec3d p_cw = vpos + w_eff * plan.wedge_disps[vp.wedge_start];
			Vec3d p_ccw = vpos + w_eff * plan.wedge_disps[vp.wedge_start + 1];

			tmp_arc[0] = out.add_vert(p_cw);
			for (int s = 1; s < segs; s++)
			{
				tmp_arc[s] = out.add_vert(bevel_quad_bezier(p_cw, vpos, p_ccw, (double)s * inv_s));
			}
			tmp_arc[segs] = out.add_vert(p_ccw);

			bevel_store_edge_arc(&plan.edges[(sz)fan[s0].edge_idx], (uint)vi, &plan.arc_verts, tmp_arc[:segs + 1]);
			bevel_set_corner_single(fan[s_prev].corner_ccw, tmp_arc[0], plan.repl_start, plan.repl_len, &plan.repl_verts);
			bevel_set_corner_single(fan[s0].corner_ccw, tmp_arc[segs], plan.repl_start, plan.repl_len, &plan.repl_verts);

			sz unbev_count = deg - 2;
			for (sz r = 0; r < unbev_count; r++)
			{
				sz fi_r = (s0 + deg - 2 - r) % deg;
				sz a0 = (r * (sz)segs) / unbev_count;
				sz a1 = ((r + 1) * (sz)segs) / unbev_count;
				bevel_set_corner_slice(fan[fi_r].corner_ccw, tmp_arc[a0..a1], plan.repl_start, plan.repl_len, &plan.repl_verts);
			}
		}
		else if (k == 2)
		{
			// Wedge 0 lies CCW from sel[0] to sel[1]; Wedge 1 lies CCW from sel[1] to sel[0].
			Vec3d p0 = vpos + w_eff * plan.wedge_disps[vp.wedge_start];
			Vec3d p1 = vpos + w_eff * plan.wedge_disps[vp.wedge_start + 1];

			tmp_arc[0] = out.add_vert(p1);
			for (int s = 1; s < segs; s++)
			{
				tmp_arc[s] = out.add_vert(bevel_quad_bezier(p1, vpos, p0, (double)s * inv_s));
			}
			tmp_arc[segs] = out.add_vert(p0);
			for (int s = 0; s <= segs; s++) tmp_arc_rev[s] = tmp_arc[segs - s];

			bevel_store_edge_arc(&plan.edges[(sz)fan[sel_idx[0]].edge_idx], (uint)vi, &plan.arc_verts, tmp_arc[:segs + 1]);
			bevel_store_edge_arc(&plan.edges[(sz)fan[sel_idx[1]].edge_idx], (uint)vi, &plan.arc_verts, tmp_arc_rev[:segs + 1]);

			sz deg = vp.fan_deg;
			sz count0 = (sel_idx[1] - sel_idx[0] + deg) % deg;
			for (sz step = 0; step < count0; step++)
			{
				bevel_set_corner_single(fan[(sel_idx[0] + step) % deg].corner_ccw, tmp_arc[segs], plan.repl_start, plan.repl_len, &plan.repl_verts);
			}
			sz count1 = (sel_idx[0] - sel_idx[1] + deg) % deg;
			for (sz step = 0; step < count1; step++)
			{
				bevel_set_corner_single(fan[(sel_idx[1] + step) % deg].corner_ccw, tmp_arc[0], plan.repl_start, plan.repl_len, &plan.repl_verts);
			}
		}
		else
		{
			// k >= 3 corner: emit one vertex per wedge, then one arc per selected spoke, then corner cap/patch.
			corner_wids.clear();
			corner_wpts.clear();
			corner_ectrls.clear();
			corner_arc_offsets.clear();

			sz deg = vp.fan_deg;
			for (sz wi = 0; wi < k; wi++)
			{
				Vec3d pw = vpos + w_eff * plan.wedge_disps[vp.wedge_start + wi];
				uint wid = out.add_vert(pw);
				corner_wids.push(wid);
				corner_wpts.push(pw);

				sz s_start = sel_idx[wi];
				sz s_end = sel_idx[(wi + 1) % k];
				sz count = (s_end - s_start + deg) % deg;
				for (sz step = 0; step < count; step++)
				{
					bevel_set_corner_single(fan[(s_start + step) % deg].corner_ccw, wid, plan.repl_start, plan.repl_len, &plan.repl_verts);
				}
			}

			for (sz wi = 0; wi < k; wi++)
			{
				FanSpoke sp = fan[sel_idx[wi]];
				uint id0 = corner_wids[(wi + k - 1) % k];
				uint id1 = corner_wids[wi];
				Vec3d p0 = corner_wpts[(wi + k - 1) % k];
				Vec3d p1 = corner_wpts[wi];

				double elen = 0.0;
				Vec3d e_dir = bevel_edge_unit_dir(m, (uint)vi, sp.nb, &elen);
				Vec3d mid = (p0 + p1) * 0.5;
				double proj = math::clamp((mid - vpos).dot(e_dir), 0.0, 0.95 * elen);
				Vec3d v_ctrl = vpos + e_dir * proj;
				corner_ectrls.push(v_ctrl);

				tmp_arc[0] = id0;
				for (int s = 1; s < segs; s++)
				{
					tmp_arc[s] = out.add_vert(bevel_quad_bezier(p0, v_ctrl, p1, (double)s * inv_s));
				}
				tmp_arc[segs] = id1;

				sz arc_off = plan.arc_verts.len();
				bevel_store_edge_arc(&plan.edges[(sz)sp.edge_idx], (uint)vi, &plan.arc_verts, tmp_arc[:segs + 1]);
				corner_arc_offsets.push(arc_off);
			}

			FaceStyle cf_style = face_style_of(m.faces[fan[sel_idx[0]].face_ccw]);
			if (segs == 1)
			{
				add_styled_face(out, corner_wids.array_view(), cf_style);
			}
			else if (k == 3)
			{
				uint[] a0 = plan.arc_verts.array_view()[corner_arc_offsets[0] : segs + 1];
				uint[] a1 = plan.arc_verts.array_view()[corner_arc_offsets[1] : segs + 1];
				uint[] a2 = plan.arc_verts.array_view()[corner_arc_offsets[2] : segs + 1];
				bevel_emit_corner_tri_patch(
					out, a0, a1, a2,
					corner_ectrls[0], corner_ectrls[1], corner_ectrls[2],
					segs, cf_style);
			}
			else
			{
				ring0_buf.clear();
				for (sz wi = 0; wi < k; wi++)
				{
					uint[] arc = plan.arc_verts.array_view()[corner_arc_offsets[wi] : segs + 1];
					ring0_buf.push_all(arc[:segs]);
				}
				bevel_emit_corner_ngon_patch(
					out,
					ring0_buf.array_view(),
					corner_wpts.array_view(),
					corner_ectrls.array_view(),
					segs,
					cf_style);
			}
		}
	}
}

// Emit updated original faces with replaced corner loops and quad strips along selected edges.
fn void bevel_emit_faces(BevelPlan* plan, PolyMesh* out) @local
{
	PolyMesh* m = plan.m;
	int segs = plan.segs;
	sz face_count = m.faces.len();

	List {uint} face_buf;
	face_buf.tinit(32);
	for (sz fi = 0; fi < face_count; fi++)
	{
		Face f = m.faces[fi];
		if (f.count < 3) continue;
		face_buf.clear();
		for (sz ci = 0; ci < f.count; ci++)
		{
			sz slot = f.start + ci;
			face_buf.push_all(plan.repl_verts.array_view()[plan.repl_start[slot] : plan.repl_len[slot]]);
		}
		if (face_buf.len() >= 3)
		{
			add_styled_face(out, face_buf.array_view(), face_style_of(f));
		}
	}

	foreach (e : plan.edges)
	{
		if (!e.selected) continue;
		uint[] a = plan.arc_verts.array_view()[e.arc_v0_offset : segs + 1];
		uint[] b = plan.arc_verts.array_view()[e.arc_v1_offset : segs + 1];
		FaceStyle pf_style = face_style_of(m.faces[e.primary_face]);
		for (int s = 0; s < segs; s++)
		{
			add_styled_face(out, { a[s], b[segs - s], b[segs - s - 1], a[s + 1] }, pf_style);
		}
	}
}

fn PolyMesh bevel_edges_impl(
	PolyMesh* m,
	EdgeSelector sel,
	double width,
	int segs,
	Allocator allocator) @local => @pool()
{
	List {UndirectedEdge} sel_edges = select_edges(m, sel, tmem);
	if (sel_edges.len() == 0) return m.clone(allocator);

	BevelPlan plan = { .m = m, .segs = segs };
	if (!bevel_build_topology(&plan, &sel_edges)) return m.clone(allocator);
	if (!bevel_build_vertex_fans(&plan)) return m.clone(allocator);
	if (!bevel_plan_and_clamp(&plan, width)) return m.clone(allocator);

	PolyMesh out;
	out.init_like(m, allocator);
	bevel_emit_vertices(&plan, &out);
	bevel_emit_faces(&plan, &out);
	if (m.has_uvs() && !out.is_empty() && out.uvs.len() == 0)
	{
		out.fill_default_box_uvs(1.0);
	}
	return out;
}

<*
 Bevel edges of `m` matching `sel` with bevel offset `width` and `segs` profile segments.

 `segs == 1` produces a flat chamfer; `segs >= 2` produces a smooth quadratic-Bezier
 rounded fillet with matching corner patches (triangular Bezier grids for valence-3
 corners and concentric rings for valence >= 4). Preserves per-face materials,
 `smooth_shading`, `smooth_angle_deg`, and `pivot`.

 @param [&in] m : "Source polygonal mesh"
 @param sel : "Edge selector deciding which edges to bevel"
 @param width : "Bevel offset in meters (> 0, finite; safely clamped to prevent face inversion)"
 @param segs : "Profile segments (`1..MAX_BEVEL_SEGS`)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned beveled mesh (or cloned input when no edges match)"
 @return? INVALID_BEVEL_ARGS
*>
fn PolyMesh? op_bevel_edges(
	PolyMesh* m,
	EdgeSelector sel,
	double width,
	int segs = 1,
	Allocator allocator = mem)
{
	if (!math::is_finite(width) || width <= 0.0 || segs < 1 || segs > MAX_BEVEL_SEGS)
	{
		return INVALID_BEVEL_ARGS~;
	}
	if (m.faces.len() == 0 || m.verts.len() == 0)
	{
		return m.clone(allocator);
	}

	return bevel_edges_impl(m, sel, width, segs, allocator);
}
