<*
 Quad edge-ring loop insertion (`op_loop_cut`, Blender `Ctrl+R`) and proportional
 geodesic ring shaping (`op_shape_ring`, Blender `O`-key) for `PolyMesh`.

 Preserves watertight 2-manifold topology (stitching non-quad ring terminations with
 zero T-junctions), face materials, shading, UVs, collider metadata, extras, and region tags.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when `op_loop_cut` or `op_shape_ring` receives invalid parameters or empty quad/face selections. *>
excuse INVALID_LOOP_OP_ARGS;

<* Maximum interior cuts inserted per `op_loop_cut` pass. *>
const int MAX_LOOP_CUTS = 16;

const sz LOOP_MAX_RING_TRACE @local = 512;

struct LoopEdge @local
{
	uint v0;
	uint v1;
	sz face_a;
	sz face_b;
	uint inc_count;
	bool a_fwd;
	bool same_dir;
	bool split;
	uint split_a;
	uint split_b;
	sz split_off;
}

struct LoopCutStep @local
{
	sz edge_idx;
	uint a;
	uint b;
}

struct LoopQuadSplit @local
{
	bool in_ring;
	bool fwd;
	sz e_in;
	sz e_out;
	uint a_in;
	uint b_in;
	uint a_out;
	uint b_out;
	sz c_a_in;
	sz c_b_in;
	sz c_a_out;
	sz c_b_out;
}

struct LoopDistNode @local
{
	double dist;
	uint vert;
}

struct LoopAxisFrame @local
{
	Vec3d e_axis;
	Vec3d u1;
	Vec3d u2;
	Vec3d anchor;
	double s_min;
	double span;
	Vec3d[17] centers;
}

fn ulong loop_edge_key(uint a, uint b) @local @inline
{
	uint lo = a < b ? a : b;
	uint hi = a < b ? b : a;
	return ((ulong)lo << 32) | (ulong)hi;
}

fn bool loop_edge_is_manifold(LoopEdge* e) @local @inline
{
	return e.inc_count == 1 || (e.inc_count == 2 && !e.same_dir && e.face_a != e.face_b);
}

fn double loop_point_seg_dist2(Vec3d p, Vec3d a, Vec3d b) @local @inline
{
	Vec3d ab = b - a;
	double ab2 = ab.dot(ab);
	if (ab2 <= 1e-24)
	{
		Vec3d d = p - a;
		return d.dot(d);
	}
	double t = math::clamp((p - a).dot(ab) / ab2, 0.0, 1.0);
	Vec3d proj = a + ab * t;
	Vec3d d = p - proj;
	return d.dot(d);
}

fn double loop_smoothstep(double edge0, double edge1, double x) @local @inline
{
	double denom = edge1 - edge0;
	if (math::abs(denom) < 1e-12) return x >= edge1 ? 1.0 : 0.0;
	double t = math::clamp((x - edge0) / denom, 0.0, 1.0);
	return t * t * (3.0 - 2.0 * t);
}

fn double loop_wendland_c2(double d, double radius) @local @inline
{
	if (d >= radius) return 0.0;
	double r = math::clamp(d / radius, 0.0, 1.0);
	double om = 1.0 - r;
	double om2 = om * om;
	return om2 * om2 * (4.0 * r + 1.0);
}

fn FaceSelector loop_mirror_face_selector(FaceSelector sel) @local
{
	switch (sel.kind)
	{
		case LEFT:  sel.kind = RIGHT;
		case RIGHT: sel.kind = LEFT;
		case BY_NORMAL: sel.normal.x = -sel.normal.x;
		case BY_BOX:
			if (sel.box.valid)
			{
				double min_x = sel.box.min.x;
				double max_x = sel.box.max.x;
				sel.box.min.x = -max_x;
				sel.box.max.x = -min_x;
			}
		case COMPOUND:
			for (sz i = 0; i < (sz)sel.atom_count && i < MAX_FACE_SEL_ATOMS; i++)
			{
				FaceSelectorAtom* a = &sel.atoms[i];
				switch (a.kind)
				{
					case LEFT:  a.kind = RIGHT;
					case RIGHT: a.kind = LEFT;
					case BY_NORMAL: a.normal.x = -a.normal.x;
					case BY_BOX:
						if (a.box.valid)
						{
							double min_x = a.box.min.x;
							double max_x = a.box.max.x;
							a.box.min.x = -max_x;
							a.box.max.x = -min_x;
						}
					default: break;
				}
			}
		default: break;
	}
	return sel;
}

// Compute strictly monotonic cut parameters in [0.05, 0.95] from uniform spacing plus slide.
fn void loop_compute_split_params(int cuts, double slide, double[] out_u) @local
{
	for (int k = 0; k < cuts; k++)
	{
		double t0 = (double)(k + 1) / (double)(cuts + 1);
		if (math::abs(slide) <= 1e-12)
		{
			out_u[k] = t0;
			continue;
		}
		if (slide > 0.0)
		{
			double s = slide / 0.9;
			double end_lo = math::max(0.05, 0.95 - (double)(cuts - 1) * 0.05);
			double target = cuts == 1 ? 0.95 : end_lo + ((double)k / (double)(cuts - 1)) * (0.95 - end_lo);
			out_u[k] = t0 + (target - t0) * s;
		}
		else
		{
			double s = (-slide) / 0.9;
			double end_hi = math::min(0.95, 0.05 + (double)(cuts - 1) * 0.05);
			double target = cuts == 1 ? 0.05 : 0.05 + ((double)k / (double)(cuts - 1)) * (end_hi - 0.05);
			out_u[k] = t0 + (target - t0) * s;
		}
	}
}

// Evaluate centripetal Catmull-Rom (alpha = 0.5) through (p0, p1, p2, p3) on u in [0, 1],
// clamping transverse deviation from the chord p1--p2 to prevent overshoot at sharp bends.
fn Vec3d loop_centripetal_catmull_rom(Vec3d p0, Vec3d p1, Vec3d p2, Vec3d p3, double u) @local
{
	Vec3d p_lin = p1 + (p2 - p1) * u;
	double d01 = math::sqrt((p1 - p0).dot(p1 - p0));
	double d12 = math::sqrt((p2 - p1).dot(p2 - p1));
	double d23 = math::sqrt((p3 - p2).dot(p3 - p2));
	if (d01 <= 1e-12 || d12 <= 1e-12 || d23 <= 1e-12) return p_lin;

	double t0 = 0.0;
	double t1 = math::sqrt(d01);
	double t2 = t1 + math::sqrt(d12);
	double t3 = t2 + math::sqrt(d23);
	double t = t1 + u * (t2 - t1);

	Vec3d a1 = p0 * ((t1 - t) / (t1 - t0)) + p1 * ((t - t0) / (t1 - t0));
	Vec3d a2 = p1 * ((t2 - t) / (t2 - t1)) + p2 * ((t - t1) / (t2 - t1));
	Vec3d a3 = p2 * ((t3 - t) / (t3 - t2)) + p3 * ((t - t2) / (t3 - t2));

	Vec3d b1 = a1 * ((t2 - t) / (t2 - t0)) + a2 * ((t - t0) / (t2 - t0));
	Vec3d b2 = a2 * ((t3 - t) / (t3 - t1)) + a3 * ((t - t1) / (t3 - t1));

	Vec3d c = b1 * ((t2 - t) / (t2 - t1)) + b2 * ((t - t1) / (t2 - t1));
	Vec3d disp = c - p_lin;
	double max_disp = 0.35 * d12;
	double disp_len = math::sqrt(disp.dot(disp));
	if (disp_len > max_disp && disp_len > 1e-18)
	{
		c = p_lin + disp * (max_disp / disp_len);
	}
	return c;
}

fn bool loop_quad_has_distinct_verts(uint[] loop) @local @inline
{
	return loop.len == 4
		&& loop[0] != loop[1] && loop[0] != loop[2] && loop[0] != loop[3]
		&& loop[1] != loop[2] && loop[1] != loop[3]
		&& loop[2] != loop[3];
}

// Inspect quad `fi` entered across directed edge `(a -> b)` and resolve opposite edge `(a_out -> b_out)`.
fn bool loop_step_quad(
	PolyMesh* m,
	sz fi,
	sz e_in,
	sz[] face_edge_ids,
	uint a_in,
	uint b_in,
	LoopQuadSplit* out_step) @local
{
	Face f = m.faces[fi];
	if (f.count != 4) return false;
	uint[] loop = m.face_indices(fi);
	if (!loop_quad_has_distinct_verts(loop)) return false;

	for (sz c = 0; c < 4; c++)
	{
		sz cn = (c + 1) % 4;
		uint u = loop[c];
		uint v = loop[cn];
		if (u == a_in && v == b_in)
		{
			sz c2 = (c + 2) % 4;
			sz c3 = (c + 3) % 4;
			sz e_out = face_edge_ids[f.start + c2];
			if (e_out < 0 || e_out == e_in) return false;
			*out_step = {
				.in_ring = true,
				.fwd = true,
				.e_in = e_in,
				.e_out = e_out,
				.a_in = a_in,
				.b_in = b_in,
				.a_out = loop[c3],
				.b_out = loop[c2],
				.c_a_in = c,
				.c_b_in = cn,
				.c_a_out = c3,
				.c_b_out = c2,
			};
			return true;
		}
		if (u == b_in && v == a_in)
		{
			sz c2 = (c + 2) % 4;
			sz c3 = (c + 3) % 4;
			sz e_out = face_edge_ids[f.start + c2];
			if (e_out < 0 || e_out == e_in) return false;
			*out_step = {
				.in_ring = true,
				.fwd = false,
				.e_in = e_in,
				.e_out = e_out,
				.a_in = a_in,
				.b_in = b_in,
				.a_out = loop[c2],
				.b_out = loop[c3],
				.c_a_in = cn,
				.c_b_in = c,
				.c_a_out = c2,
				.c_b_out = c3,
			};
			return true;
		}
	}
	return false;
}

// Find longitudinal continuation vertex beyond `endpoint_v` opposite `other_v` across transverse quad neighbors.
fn bool loop_find_continuation(
	PolyMesh* m,
	LoopEdge[] edges,
	sz[] face_edge_ids,
	sz ei,
	uint endpoint_v,
	uint other_v,
	Vec3d* out_pos) @local
{
	LoopEdge* e = &edges[ei];
	sz[2] inc_faces = { e.face_a, (e.inc_count == 2 && !e.same_dir) ? e.face_b : -1 };
	uint[2] trans_verts;
	sz[2] trans_edges = { -1, -1 };
	sz n_trans = 0;

	foreach (fq : inc_faces)
	{
		if (fq < 0 || m.faces[fq].count != 4) continue;
		Face f = m.faces[fq];
		uint[] loop = m.face_indices(fq);
		for (sz c = 0; c < 4; c++)
		{
			uint u = loop[c];
			uint v = loop[(c + 1) % 4];
			if (u == endpoint_v && v != other_v)
			{
				trans_verts[n_trans] = v;
				trans_edges[n_trans] = face_edge_ids[f.start + c];
				n_trans++;
				break;
			}
			if (v == endpoint_v && u != other_v)
			{
				trans_verts[n_trans] = u;
				trans_edges[n_trans] = face_edge_ids[f.start + c];
				n_trans++;
				break;
			}
		}
	}

	uint[2] cands;
	sz n_cands = 0;
	for (sz ti = 0; ti < n_trans; ti++)
	{
		sz te_idx = trans_edges[ti];
		sz fq = inc_faces[ti];
		if (te_idx < 0) continue;
		LoopEdge* te = &edges[te_idx];
		if (!loop_edge_is_manifold(te) || te.inc_count != 2) continue;
		sz q_adj = te.face_a == fq ? te.face_b : te.face_a;
		if (q_adj < 0 || q_adj == fq || m.faces[q_adj].count != 4) continue;

		uint[] aloop = m.face_indices(q_adj);
		uint ct = trans_verts[ti];
		for (sz c = 0; c < 4; c++)
		{
			if (aloop[c] != endpoint_v) continue;
			uint v_prev = aloop[(c + 3) % 4];
			uint v_next = aloop[(c + 1) % 4];
			uint v_cand = v_prev == ct ? v_next : v_prev;
			if (v_cand == other_v) break;
			// Reject valence-3 corners whose adjacent quad only wraps into the other transverse edge.
			bool is_trans = false;
			for (sz k = 0; k < n_trans; k++)
			{
				if (v_cand == trans_verts[k])
				{
					is_trans = true;
					break;
				}
			}
			if (!is_trans) cands[n_cands++] = v_cand;
			break;
		}
	}

	if (n_cands == 0) return false;
	if (n_cands == 1 || cands[0] == cands[1])
	{
		*out_pos = m.verts[cands[0]];
		return true;
	}
	*out_pos = (m.verts[cands[0]] + m.verts[cands[1]]) * 0.5;
	return true;
}

fn void loop_get_edge_splits(
	LoopEdge* e,
	uint from,
	uint to,
	int cuts,
	uint[] split_verts,
	double[] split_ts,
	uint[] out_verts,
	double[] out_ts) @local
{
	if (from == e.split_a && to == e.split_b)
	{
		for (int k = 0; k < cuts; k++)
		{
			out_verts[k] = split_verts[e.split_off + k];
			out_ts[k] = split_ts[e.split_off + k];
		}
	}
	else
	{
		for (int k = 0; k < cuts; k++)
		{
			int rk = cuts - 1 - k;
			out_verts[k] = split_verts[e.split_off + rk];
			out_ts[k] = 1.0 - split_ts[e.split_off + rk];
		}
	}
}

fn void loop_push_corner_with_edge_splits(
	List {uint}* poly_verts,
	List {Vec2f}* poly_uvs,
	bool has_uv,
	uint u,
	uint v,
	Vec2f uv_u,
	Vec2f uv_v,
	LoopEdge[] edges,
	HashMap {ulong, sz}* edge_map,
	int cuts,
	uint[] split_verts,
	double[] split_ts,
	uint[] tmp_verts,
	double[] tmp_ts) @local
{
	poly_verts.push(u);
	if (has_uv) poly_uvs.push(uv_u);
	if (u == v) return;

	if (try ei = (*edge_map)[loop_edge_key(u, v)])
	{
		LoopEdge* e = &edges[ei];
		if (e.split)
		{
			loop_get_edge_splits(e, u, v, cuts, split_verts, split_ts, tmp_verts, tmp_ts);
			for (int k = 0; k < cuts; k++)
			{
				poly_verts.push(tmp_verts[k]);
				if (has_uv)
				{
					float t = (float)tmp_ts[k];
					poly_uvs.push(uv_u + (uv_v - uv_u) * t);
				}
			}
		}
	}
}

fn bool loop_walk_ring_dir(
	PolyMesh* src,
	sz start_face,
	sz seed_ei,
	uint a0,
	uint b0,
	LoopEdge[] edges,
	sz[] face_edge_ids,
	LoopQuadSplit[] quad_splits,
	bool[] edge_queued,
	List {LoopCutStep}* cut_steps) @local
{
	sz cur_face = start_face;
	sz cur_ei = seed_ei;
	uint cur_a = a0;
	uint cur_b = b0;

	while (cur_face >= 0)
	{
		if (quad_splits[cur_face].in_ring) break;
		LoopQuadSplit step;
		if (!loop_step_quad(src, cur_face, cur_ei, face_edge_ids, cur_a, cur_b, &step)) break;
		quad_splits[cur_face] = step;

		if (step.e_out == seed_ei) return true;
		if (!edge_queued[step.e_out])
		{
			edge_queued[step.e_out] = true;
			cut_steps.push({ .edge_idx = step.e_out, .a = step.a_out, .b = step.b_out });
		}
		else
		{
			break;
		}

		LoopEdge* ne = &edges[step.e_out];
		if (!loop_edge_is_manifold(ne) || ne.inc_count != 2) break;
		sz next_face = ne.face_a == cur_face ? ne.face_b : ne.face_a;
		if (next_face < 0 || src.faces[next_face].count != 4 || quad_splits[next_face].in_ring) break;

		cur_face = next_face;
		cur_ei = step.e_out;
		cur_a = step.a_out;
		cur_b = step.b_out;
	}
	return false;
}

fn PolyMesh? loop_cut_single_pass(
	PolyMesh* src,
	Vec3d at,
	Vec3d dir,
	int cuts,
	double slide,
	bool smooth,
	bool mirror_snap_x,
	FaceSelector faces,
	Allocator allocator,
	bool* out_split_neg_x,
	bool* out_split_pos_x) @local => @pool()
{
	*out_split_neg_x = false;
	*out_split_pos_x = false;

	sz face_count = src.faces.len();
	sz vert_count = src.verts.len();
	if (face_count == 0 || vert_count == 0) return INVALID_LOOP_OP_ARGS~;

	Vec3d d_unit = kmath::vec3d_safe_norm(dir);
	if (d_unit.dot(d_unit) <= 0.5) return INVALID_LOOP_OP_ARGS~;

	List {sz} sel_faces = select_faces(src, faces, tmem);
	if (sel_faces.len() == 0) return INVALID_LOOP_OP_ARGS~;

	bool[] is_sel_quad = alloc::new_array(tmem, bool, face_count);
	sz sel_quad_count = 0;
	foreach (fi : sel_faces)
	{
		if (src.faces[fi].count == 4)
		{
			is_sel_quad[fi] = true;
			sel_quad_count++;
		}
	}
	if (sel_quad_count == 0) return INVALID_LOOP_OP_ARGS~;

	// Build undirected edge adjacency across the entire mesh to walk rings and stitch non-quads.
	List {LoopEdge} edges;
	edges.tinit(src.face_verts.len() / 2 + 16);
	HashMap {ulong, sz} edge_map;
	edge_map.tinit(src.face_verts.len() + 16);
	sz[] face_edge_ids = alloc::new_array(tmem, sz, src.face_verts.len());
	foreach (&fe : face_edge_ids) *fe = -1;

	for (sz fi = 0; fi < face_count; fi++)
	{
		Face f = src.faces[fi];
		if (f.count < 3) continue;
		uint[] loop = src.face_indices(fi);
		for (sz c = 0; c < loop.len; c++)
		{
			uint u = loop[c];
			uint v = loop[(c + 1) % loop.len];
			if (u == v) continue;
			uint lo = u < v ? u : v;
			uint hi = u < v ? v : u;
			ulong key = loop_edge_key(lo, hi);
			if (try idx = edge_map[key])
			{
				LoopEdge* e = edges.get_ref(idx);
				if (e.inc_count == 1)
				{
					e.face_b = fi;
					if ((u < v) == e.a_fwd) e.same_dir = true;
				}
				e.inc_count++;
				face_edge_ids[f.start + c] = idx;
			}
			else
			{
				sz idx = edges.len();
				edge_map[key] = idx;
				edges.push({
					.v0 = lo,
					.v1 = hi,
					.face_a = fi,
					.face_b = -1,
					.inc_count = 1,
					.a_fwd = u < v,
					.same_dir = false,
				});
				face_edge_ids[f.start + c] = idx;
			}
		}
	}

	// Select seed edge on a selected quad aligned with `dir`, falling back to closest quad edge.
	sz best_aligned = -1;
	double best_aligned_d2 = double::max;
	double best_aligned_dot = -1.0;

	sz best_fallback = -1;
	double best_fallback_d2 = double::max;
	double best_fallback_dot = -1.0;

	foreach (ei, &e : edges)
	{
		if (!loop_edge_is_manifold(e)) continue;
		bool touches_sel_quad = (e.face_a >= 0 && is_sel_quad[e.face_a])
			|| (e.face_b >= 0 && is_sel_quad[e.face_b]);
		if (!touches_sel_quad) continue;

		Vec3d pa = src.verts[e.v0];
		Vec3d pb = src.verts[e.v1];
		Vec3d seg = pb - pa;
		double seg_len2 = seg.dot(seg);
		if (seg_len2 <= 1e-24) continue;

		double abs_dot = math::abs(seg.dot(d_unit) / math::sqrt(seg_len2));
		double d2 = loop_point_seg_dist2(at, pa, pb);

		if (abs_dot >= 0.35)
		{
			if (d2 < best_aligned_d2 - 1e-12 || (math::abs(d2 - best_aligned_d2) <= 1e-12 && abs_dot > best_aligned_dot))
			{
				best_aligned = ei;
				best_aligned_d2 = d2;
				best_aligned_dot = abs_dot;
			}
		}
		else
		{
			if (d2 < best_fallback_d2 - 1e-9 || (math::abs(d2 - best_fallback_d2) <= 1e-9 && abs_dot > best_fallback_dot))
			{
				best_fallback = ei;
				best_fallback_d2 = d2;
				best_fallback_dot = abs_dot;
			}
		}
	}

	sz seed_ei = best_aligned >= 0 ? best_aligned : best_fallback;
	if (seed_ei < 0) return INVALID_LOOP_OP_ARGS~;

	LoopEdge seed_e = edges[seed_ei];
	uint a0 = seed_e.v0;
	uint b0 = seed_e.v1;
	if ((src.verts[b0] - src.verts[a0]).dot(d_unit) < 0.0)
	{
		a0 = seed_e.v1;
		b0 = seed_e.v0;
	}

	LoopQuadSplit[] quad_splits = alloc::new_array(tmem, LoopQuadSplit, face_count);
	bool[] edge_queued = alloc::new_array(tmem, bool, edges.len());
	List {LoopCutStep} cut_steps;
	cut_steps.tinit(64);
	cut_steps.push({ .edge_idx = seed_ei, .a = a0, .b = b0 });
	edge_queued[seed_ei] = true;

	// Walk Direction 1 from seed edge across first incident quad, then Direction 2 if open.
	sz dir1_start = -1;
	if (seed_e.face_a >= 0 && src.faces[seed_e.face_a].count == 4)
	{
		dir1_start = seed_e.face_a;
	}
	else if (seed_e.inc_count == 2 && seed_e.face_b >= 0 && src.faces[seed_e.face_b].count == 4)
	{
		dir1_start = seed_e.face_b;
	}

	bool closed_ring = loop_walk_ring_dir(
		src, dir1_start, seed_ei, a0, b0, edges.array_view(), face_edge_ids,
		quad_splits, edge_queued, &cut_steps);

	if (!closed_ring && seed_e.inc_count == 2 && seed_e.face_b >= 0 && seed_e.face_b != dir1_start)
	{
		sz dir2_start = src.faces[seed_e.face_b].count == 4 && !quad_splits[seed_e.face_b].in_ring ? seed_e.face_b : -1;
		(void)loop_walk_ring_dir(
			src, dir2_start, seed_ei, a0, b0, edges.array_view(), face_edge_ids,
			quad_splits, edge_queued, &cut_steps);
	}

	// Build output mesh preserving mesh-level metadata and region table.
	PolyMesh out;
	out.init(allocator);
	defer catch out.free();
	out.smooth_shading = src.smooth_shading;
	out.smooth_angle_deg = src.smooth_angle_deg;
	out.pivot = src.pivot;
	out.collider = src.collider;
	out.extras.merge_from(&src.extras);
	out.copy_regions_from(src);

	bool has_uv = src.uvs.len() == src.face_verts.len() && src.uvs.len() > 0;
	out.verts.reserve(vert_count + cut_steps.len() * (sz)cuts);
	out.verts.push_all(src.verts.array_view());

	double[MAX_LOOP_CUTS] u_params;
	loop_compute_split_params(cuts, slide, u_params[:cuts]);

	List {uint} split_verts;
	split_verts.tinit(cut_steps.len() * (sz)cuts);
	List {double} split_ts;
	split_ts.tinit(cut_steps.len() * (sz)cuts);

	foreach (cs : cut_steps)
	{
		LoopEdge* e = &edges[cs.edge_idx];
		if (e.split) continue;

		Vec3d pa = src.verts[cs.a];
		Vec3d pb = src.verts[cs.b];
		Vec3d p_prev;
		Vec3d p_next;
		bool use_catmull = smooth
			&& loop_find_continuation(src, edges.array_view(), face_edge_ids, cs.edge_idx, cs.a, cs.b, &p_prev)
			&& loop_find_continuation(src, edges.array_view(), face_edge_ids, cs.edge_idx, cs.b, cs.a, &p_next);
		bool edge_on_x0 = mirror_snap_x && math::abs(pa.x) <= 1e-7 && math::abs(pb.x) <= 1e-7;

		e.split = true;
		e.split_a = cs.a;
		e.split_b = cs.b;
		e.split_off = split_verts.len();

		for (int k = 0; k < cuts; k++)
		{
			double uk = u_params[k];
			Vec3d p_new = use_catmull
				? loop_centripetal_catmull_rom(p_prev, pa, pb, p_next, uk)
				: pa + (pb - pa) * uk;
			if (edge_on_x0) p_new.x = 0.0;
			if (p_new.x < -1e-4) *out_split_neg_x = true;
			if (p_new.x > 1e-4) *out_split_pos_x = true;

			uint vid = out.add_vert(p_new);
			split_verts.push(vid);
			split_ts.push(uk);
		}
	}

	uint[] sv_slice = split_verts.array_view();
	double[] st_slice = split_ts.array_view();

	sz est_faces = face_count + cut_steps.len() * (sz)cuts;
	out.faces.reserve(est_faces);
	out.face_verts.reserve(src.face_verts.len() + cut_steps.len() * (sz)cuts * 4);
	if (has_uv) out.uvs.reserve(src.uvs.len() + cut_steps.len() * (sz)cuts * 4);

	uint[] row_in = alloc::new_array(tmem, uint, (sz)(cuts + 2));
	uint[] row_out = alloc::new_array(tmem, uint, (sz)(cuts + 2));
	Vec2f[] uv_in = alloc::new_array(tmem, Vec2f, (sz)(cuts + 2));
	Vec2f[] uv_out = alloc::new_array(tmem, Vec2f, (sz)(cuts + 2));
	uint[MAX_LOOP_CUTS] tmp_v;
	double[MAX_LOOP_CUTS] tmp_t;

	List {uint} poly_v;
	poly_v.tinit(32);
	List {Vec2f} poly_uv;
	poly_uv.tinit(32);

	for (sz fi = 0; fi < face_count; fi++)
	{
		Face f = src.faces[fi];
		if (f.count < 3) continue;
		uint[] loop = src.face_indices(fi);

		if (!quad_splits[fi].in_ring)
		{
			poly_v.clear();
			poly_uv.clear();
			for (sz c = 0; c < loop.len; c++)
			{
				sz cn = (c + 1) % loop.len;
				Vec2f ua = has_uv ? src.uvs[f.start + c] : (Vec2f){ 0, 0 };
				Vec2f ub = has_uv ? src.uvs[f.start + cn] : (Vec2f){ 0, 0 };
				loop_push_corner_with_edge_splits(
					&poly_v, &poly_uv, has_uv, loop[c], loop[cn], ua, ub,
					edges.array_view(), &edge_map, cuts, sv_slice, st_slice,
					tmp_v[:cuts], tmp_t[:cuts]);
			}
			out.add_face(poly_v.array_view(), f.material, f.smooth_mode, f.smooth_angle_deg, f.uv_weight, f.region_id);
			if (has_uv) out.uvs.push_all(poly_uv.array_view());
			continue;
		}

		LoopQuadSplit qs = quad_splits[fi];
		LoopEdge* ein = &edges[qs.e_in];
		LoopEdge* eout = &edges[qs.e_out];

		row_in[0] = qs.a_in;
		row_in[cuts + 1] = qs.b_in;
		row_out[0] = qs.a_out;
		row_out[cuts + 1] = qs.b_out;

		Vec2f uv_a_in = has_uv ? src.uvs[f.start + qs.c_a_in] : (Vec2f){ 0, 0 };
		Vec2f uv_b_in = has_uv ? src.uvs[f.start + qs.c_b_in] : (Vec2f){ 0, 0 };
		Vec2f uv_a_out = has_uv ? src.uvs[f.start + qs.c_a_out] : (Vec2f){ 0, 0 };
		Vec2f uv_b_out = has_uv ? src.uvs[f.start + qs.c_b_out] : (Vec2f){ 0, 0 };
		uv_in[0] = uv_a_in;
		uv_in[cuts + 1] = uv_b_in;
		uv_out[0] = uv_a_out;
		uv_out[cuts + 1] = uv_b_out;

		loop_get_edge_splits(ein, qs.a_in, qs.b_in, cuts, sv_slice, st_slice, tmp_v[:cuts], tmp_t[:cuts]);
		for (int k = 0; k < cuts; k++)
		{
			row_in[k + 1] = tmp_v[k];
			if (has_uv) uv_in[k + 1] = uv_a_in + (uv_b_in - uv_a_in) * (float)tmp_t[k];
		}

		loop_get_edge_splits(eout, qs.a_out, qs.b_out, cuts, sv_slice, st_slice, tmp_v[:cuts], tmp_t[:cuts]);
		for (int k = 0; k < cuts; k++)
		{
			row_out[k + 1] = tmp_v[k];
			if (has_uv) uv_out[k + 1] = uv_a_out + (uv_b_out - uv_a_out) * (float)tmp_t[k];
		}

		for (int s = 0; s <= cuts; s++)
		{
			uint[4] qv;
			Vec2f[4] quv;
			if (qs.fwd)
			{
				qv = { row_in[s], row_in[s + 1], row_out[s + 1], row_out[s] };
				quv = { uv_in[s], uv_in[s + 1], uv_out[s + 1], uv_out[s] };
			}
			else
			{
				qv = { row_in[s + 1], row_in[s], row_out[s], row_out[s + 1] };
				quv = { uv_in[s + 1], uv_in[s], uv_out[s], uv_out[s + 1] };
			}

			// Stitch transverse side edges too in case a self-crossing ring touched this quad sideways.
			if (s == 0 || s == cuts)
			{
				poly_v.clear();
				poly_uv.clear();
				for (sz c = 0; c < 4; c++)
				{
					sz cn = (c + 1) % 4;
					loop_push_corner_with_edge_splits(
						&poly_v, &poly_uv, has_uv, qv[c], qv[cn], quv[c], quv[cn],
						edges.array_view(), &edge_map, cuts, sv_slice, st_slice,
						tmp_v[:cuts], tmp_t[:cuts]);
				}
				out.add_face(poly_v.array_view(), f.material, f.smooth_mode, f.smooth_angle_deg, f.uv_weight, f.region_id);
				if (has_uv) out.uvs.push_all(poly_uv.array_view());
			}
			else
			{
				out.add_face(qv[..], f.material, f.smooth_mode, f.smooth_angle_deg, f.uv_weight, f.region_id);
				if (has_uv) out.uvs.push_all(quv[..]);
			}
		}
	}

	if (src.edge_creases.len() > 0)
	{
		LoopEdge[] edge_slice = edges.array_view();
		src.edge_creases.@each_entry(; entry)
		{
			uint a = (uint)(entry.key >> 32);
			uint b = (uint)entry.key;
			double w = entry.value;
			if (w > 0.0 && a != b && a < vert_count && b < vert_count)
			{
				bool handled_split = false;
				if (try ei = edge_map[loop_edge_key(a, b)])
				{
					LoopEdge* e = &edge_slice[ei];
					if (e.split)
					{
						uint prev = e.split_a;
						for (int k = 0; k < cuts; k++)
						{
							uint mid = sv_slice[e.split_off + k];
							out.set_edge_crease(prev, mid, w);
							prev = mid;
						}
						out.set_edge_crease(prev, e.split_b, w);
						handled_split = true;
					}
				}
				if (!handled_split) out.set_edge_crease(a, b, w);
			}
		};
	}

	return out;
}

<*
 Insert `cuts` parallel edge loops around the quad edge ring aligned with `dir` nearest to `at`
 (Blender `Ctrl+R` loop cut with curvature-preserving Catmull-Rom smoothing and edge slide).

 Non-quad faces terminating an open ring receive matching split vertices along shared edges so
 closed manifold inputs remain 100% watertight 2-manifolds with zero T-junctions.

 @param [&in] src : "Source mesh containing at least one quad matched by `faces`"
 @param at : "3D pick location in Y-up meters near the target edge ring"
 @param dir : "Edge direction along which cut edges run (new loop wraps perpendicular to `dir`)"
 @param cuts : "Number of parallel loops to insert (`1..MAX_LOOP_CUTS`)"
 @param slide : "Normalized edge slide along `dir` (`[-0.9, 0.9]`, `0` = uniform)"
 @param smooth : "Use centripetal Catmull-Rom interpolation across adjacent quad rings (`false` = linear)"
 @param mirror_x : "Also cut mirrored `-X` limb/side when first ring stays on one side of `X = 0`"
 @param faces : "Face selector restricting candidate seed quads (`ALL` default)"
 @param [&inout] allocator : "Owner allocator for the returned mesh"

 @return "Owned mesh with inserted edge loops and propagated materials, shading, UVs, metadata, and region tags"
 @return? INVALID_LOOP_OP_ARGS
*>
fn PolyMesh? op_loop_cut(
	PolyMesh* src,
	Vec3d at,
	Vec3d dir = { 0.0, 1.0, 0.0 },
	int cuts = 1,
	double slide = 0.0,
	bool smooth = true,
	bool mirror_x = false,
	FaceSelector faces = { .kind = ALL },
	Allocator allocator = mem)
{
	if (src.faces.len() == 0
		|| src.verts.len() == 0
		|| !kmath::is_finite_vec3d(at)
		|| !kmath::is_finite_vec3d(dir)
		|| dir.dot(dir) <= 1e-18
		|| cuts < 1
		|| cuts > MAX_LOOP_CUTS
		|| !math::is_finite(slide)
		|| slide < -0.9
		|| slide > 0.9)
	{
		return INVALID_LOOP_OP_ARGS~;
	}

	bool split_neg = false;
	bool split_pos = false;
	PolyMesh pass1 = loop_cut_single_pass(
		src, at, dir, cuts, slide, smooth, mirror_x, faces, allocator,
		&split_neg, &split_pos)!;

	if (mirror_x && math::abs(at.x) > 1e-4)
	{
		bool crossed_opposite = at.x > 0.0 ? split_neg : split_pos;
		if (!crossed_opposite)
		{
			defer pass1.free();
			Vec3d at_mir = { -at.x, at.y, at.z };
			Vec3d dir_mir = { -dir.x, dir.y, dir.z };
			FaceSelector faces_mir = loop_mirror_face_selector(faces);
			bool dummy_neg = false;
			bool dummy_pos = false;
			return loop_cut_single_pass(
				&pass1, at_mir, dir_mir, cuts, slide, smooth, true, faces_mir, allocator,
				&dummy_neg, &dummy_pos);
		}
	}

	return pass1;
}

fn void loop_heap_push(List {LoopDistNode}* heap, LoopDistNode node) @local
{
	sz idx = heap.len();
	heap.push(node);
	while (idx > 0)
	{
		sz parent = (idx - 1) / 2;
		if ((*heap)[parent].dist <= (*heap)[idx].dist) break;
		LoopDistNode tmp = (*heap)[parent];
		(*heap)[parent] = (*heap)[idx];
		(*heap)[idx] = tmp;
		idx = parent;
	}
}

fn LoopDistNode loop_heap_pop(List {LoopDistNode}* heap) @local
{
	LoopDistNode top = (*heap)[0];
	sz last = heap.len() - 1;
	(*heap)[0] = (*heap)[last];
	(void)heap.pop();
	sz idx = 0;
	while (true)
	{
		sz left = idx * 2 + 1;
		sz right = left + 1;
		sz smallest = idx;
		if (left < last && (*heap)[left].dist < (*heap)[smallest].dist) smallest = left;
		if (right < last && (*heap)[right].dist < (*heap)[smallest].dist) smallest = right;
		if (smallest == idx) break;
		LoopDistNode tmp = (*heap)[idx];
		(*heap)[idx] = (*heap)[smallest];
		(*heap)[smallest] = tmp;
		idx = smallest;
	}
	return top;
}

// Compute principal eigenvector of a 3x3 symmetric covariance matrix via Jacobi rotations.
fn bool loop_jacobi_principal_axis(double[3][3] cov, Vec3d* out_axis) @local
{
	double[3][3] a = cov;
	double[3][3] v = {
		{ 1.0, 0.0, 0.0 },
		{ 0.0, 1.0, 0.0 },
		{ 0.0, 0.0, 1.0 },
	};
	const int[3] PAIR_P = { 0, 0, 1 };
	const int[3] PAIR_Q = { 1, 2, 2 };

	for (int sweep = 0; sweep < 20; sweep++)
	{
		for (int pair = 0; pair < 3; pair++)
		{
			int p = PAIR_P[pair];
			int q = PAIR_Q[pair];
			double g = a[p][q];
			if (math::abs(g) <= 1e-24) continue;

			double tau = (a[q][q] - a[p][p]) / (2.0 * g);
			double t = tau >= 0.0
				? 1.0 / (tau + math::sqrt(1.0 + tau * tau))
				: -1.0 / (-tau + math::sqrt(1.0 + tau * tau));
			double c = 1.0 / math::sqrt(1.0 + t * t);
			double s = t * c;

			a[p][p] -= t * g;
			a[q][q] += t * g;
			a[p][q] = 0.0;
			a[q][p] = 0.0;

			for (int r = 0; r < 3; r++)
			{
				if (r == p || r == q) continue;
				double arp = a[r][p];
				double arq = a[r][q];
				double np = c * arp - s * arq;
				double nq = s * arp + c * arq;
				a[r][p] = np;
				a[p][r] = np;
				a[r][q] = nq;
				a[q][r] = nq;
			}

			for (int r = 0; r < 3; r++)
			{
				double vrp = v[r][p];
				double vrq = v[r][q];
				v[r][p] = c * vrp - s * vrq;
				v[r][q] = s * vrp + c * vrq;
			}
		}
	}

	int best = 0;
	if (a[1][1] > a[best][best]) best = 1;
	if (a[2][2] > a[best][best]) best = 2;
	double l_max = a[best][best];
	if (l_max <= 1e-18) return false;

	double l_mid = 0.0;
	double l_min = double::max;
	for (int k = 0; k < 3; k++)
	{
		if (k != best && a[k][k] > l_mid) l_mid = a[k][k];
		if (a[k][k] < l_min) l_min = a[k][k];
	}
	// Reject 2D sheets/single planar rings (`l_min ~ 0`) and isotropic patches so wider probe resolves tube axis.
	if (l_mid > l_max * 0.60 || l_min <= l_max * 1e-6) return false;

	Vec3d axis = kmath::vec3d_safe_norm({ v[0][best], v[1][best], v[2][best] });
	if (axis.dot(axis) <= 0.5) return false;
	*out_axis = axis;
	return true;
}

fn void loop_run_dijkstra(
	uint[] seeds,
	double max_dist,
	sz[] adj_off,
	uint[] adj_to,
	double[] adj_len,
	double[] out_dist) @local => @pool()
{
	foreach (&d : out_dist) *d = double::max;
	List {LoopDistNode} heap;
	heap.tinit(seeds.len * 4 + 32);

	foreach (s : seeds)
	{
		if (out_dist[s] > 0.0)
		{
			out_dist[s] = 0.0;
			loop_heap_push(&heap, { .dist = 0.0, .vert = s });
		}
	}

	while (heap.len() > 0)
	{
		LoopDistNode cur = loop_heap_pop(&heap);
		if (cur.dist > out_dist[cur.vert]) continue;

		sz start = adj_off[cur.vert];
		sz end = adj_off[cur.vert + 1];
		for (sz j = start; j < end; j++)
		{
			uint nb = adj_to[j];
			double nd = cur.dist + adj_len[j];
			if (nd < max_dist && nd < out_dist[nb])
			{
				out_dist[nb] = nd;
				loop_heap_push(&heap, { .dist = nd, .vert = nb });
			}
		}
	}
}

fn Vec3d loop_pca_axis_within_radius(PolyMesh* m, double[] dist, double radius, Vec3d fallback, bool* out_found = null) @local
{
	if (out_found != null) *out_found = false;
	Vec3d mean = { 0, 0, 0 };
	sz count = 0;
	for (sz vi = 0; vi < m.verts.len(); vi++)
	{
		if (dist[vi] < radius)
		{
			mean += m.verts[vi];
			count++;
		}
	}
	if (count < 3) return fallback;
	mean /= (double)count;

	double[3][3] cov;
	for (sz vi = 0; vi < m.verts.len(); vi++)
	{
		if (dist[vi] >= radius) continue;
		Vec3d d = m.verts[vi] - mean;
		cov[0][0] += d.x * d.x;
		cov[0][1] += d.x * d.y;
		cov[0][2] += d.x * d.z;
		cov[1][1] += d.y * d.y;
		cov[1][2] += d.y * d.z;
		cov[2][2] += d.z * d.z;
	}
	cov[1][0] = cov[0][1];
	cov[2][0] = cov[0][2];
	cov[2][1] = cov[1][2];

	Vec3d e_axis;
	if (!loop_jacobi_principal_axis(cov, &e_axis)) return fallback;
	if (out_found != null) *out_found = true;
	return e_axis;
}

// Trace a closed circumferential ring loop around `e_axis` through `v_seed` when `at` targets
// a tubular cross-section (`prim_cyl`, waist, thigh, calf, arm) rather than a broad spherical patch.
fn void loop_trace_ring_seeds(
	PolyMesh* m,
	uint v_seed,
	Vec3d at,
	Vec3d e_axis,
	double radius,
	sz[] adj_off,
	uint[] adj_to,
	List {uint}* out_seeds) @local => @pool()
{
	out_seeds.clear();
	out_seeds.push(v_seed);

	uint best_first = uint::max;
	double best_first_dot = 0.45;
	Vec3d p_seed = m.verts[v_seed];
	for (sz j = adj_off[v_seed]; j < adj_off[v_seed + 1]; j++)
	{
		uint nb = adj_to[j];
		Vec3d dir = kmath::vec3d_safe_norm(m.verts[nb] - p_seed);
		if (dir.dot(dir) <= 0.5) continue;
		double ad = math::abs(dir.dot(e_axis));
		if (ad < best_first_dot)
		{
			best_first_dot = ad;
			best_first = nb;
		}
	}
	if (best_first == uint::max) return;

	List {uint} ring;
	ring.tinit(64);
	ring.push(v_seed);
	ring.push(best_first);

	bool[] visited = alloc::new_array(tmem, bool, m.verts.len());
	visited[v_seed] = true;
	visited[best_first] = true;

	double max_ring_r = math::max(radius * 2.5, 0.36);
	double first_len = math::sqrt((m.verts[best_first] - p_seed).dot(m.verts[best_first] - p_seed));
	double slice_tol = math::min(radius * 0.75, math::max(0.005, first_len * 0.9));
	bool closed = false;

	for (sz step = 0; step < LOOP_MAX_RING_TRACE; step++)
	{
		uint cur = ring[^1];
		uint prev = ring[^2];
		Vec3d p_cur = m.verts[cur];
		Vec3d prev_dir = kmath::vec3d_safe_norm(p_cur - m.verts[prev]);

		uint best_nxt = uint::max;
		double best_score = double::max;
		for (sz j = adj_off[cur]; j < adj_off[cur + 1]; j++)
		{
			uint nb = adj_to[j];
			if (nb == prev) continue;
			if (nb != v_seed && visited[nb]) continue;
			if (nb == v_seed && ring.len() < 3) continue;

			Vec3d p_nb = m.verts[nb];
			if (math::abs((p_nb - p_seed).dot(e_axis)) > slice_tol) continue;

			Vec3d step_dir = kmath::vec3d_safe_norm(p_nb - p_cur);
			if (step_dir.dot(step_dir) <= 0.5) continue;
			double ad = math::abs(step_dir.dot(e_axis));
			if (ad > 0.45) continue;
			double fwd = step_dir.dot(prev_dir);
			if (fwd < -0.60) continue;

			double score = ad - 0.15 * fwd;
			if (score < best_score)
			{
				best_score = score;
				best_nxt = nb;
			}
		}

		if (best_nxt == uint::max) break;
		if (best_nxt == v_seed)
		{
			Vec3d close_dir = kmath::vec3d_safe_norm(p_seed - p_cur);
			Vec3d start_dir = kmath::vec3d_safe_norm(m.verts[best_first] - p_seed);
			if (close_dir.dot(start_dir) > -0.60) closed = true;
			break;
		}
		visited[best_nxt] = true;
		ring.push(best_nxt);
	}

	if (!closed || ring.len() < 3) return;

	Vec3d cen = { 0, 0, 0 };
	foreach (vi : ring) cen += m.verts[vi];
	cen /= (double)ring.len();

	double r_max = 0.0;
	foreach (vi : ring)
	{
		Vec3d d = m.verts[vi] - cen;
		double r = math::sqrt(d.dot(d));
		if (r > r_max) r_max = r;
	}
	if (r_max <= 1e-6 || r_max > max_ring_r) return;

	Vec3d at_d = at - cen;
	if (math::sqrt(at_d.dot(at_d)) > r_max * 1.5 + 0.05) return;

	out_seeds.clear();
	out_seeds.push_all(ring.array_view());
}

fn void loop_build_axis_frame(
	PolyMesh* m,
	double[] dist,
	double radius,
	Vec3d e_axis_in,
	Vec3d fallback_anchor,
	bool snap_x0_center,
	LoopAxisFrame* out_frame) @local
{
	Vec3d e_axis = kmath::vec3d_safe_norm(e_axis_in);
	if (e_axis.dot(e_axis) <= 0.5) e_axis = { 0.0, 1.0, 0.0 };

	Vec3d u1;
	Vec3d u2;
	if (math::abs(e_axis.y) >= 0.707)
	{
		if (e_axis.y < 0.0) e_axis = -e_axis;
		u1 = kmath::vec3d_safe_norm((Vec3d){ 1.0, 0.0, 0.0 } - e_axis * e_axis.x);
		u2 = kmath::vec3d_safe_norm(e_axis.cross(u1));
		if (u2.z < -1e-12) u2 = -u2;
	}
	else
	{
		u1 = kmath::vec3d_safe_norm((Vec3d){ 0.0, 1.0, 0.0 } - e_axis * e_axis.y);
		u2 = kmath::vec3d_safe_norm(u1.cross(e_axis));
		if (u2.z < -1e-12) u2 = -u2;
	}

	Vec3d mean = { 0, 0, 0 };
	sz active_n = 0;
	for (sz vi = 0; vi < m.verts.len(); vi++)
	{
		if (dist[vi] < radius)
		{
			mean += m.verts[vi];
			active_n++;
		}
	}
	Vec3d anchor = active_n > 0 ? mean / (double)active_n : fallback_anchor;

	double s_min = double::max;
	double s_max = -double::max;
	for (sz vi = 0; vi < m.verts.len(); vi++)
	{
		if (dist[vi] >= radius) continue;
		double s = (m.verts[vi] - anchor).dot(e_axis);
		if (s < s_min) s_min = s;
		if (s > s_max) s_max = s;
	}
	if (active_n == 0)
	{
		s_min = 0.0;
		s_max = 0.0;
	}

	double span = s_max - s_min;
	out_frame.e_axis = e_axis;
	out_frame.u1 = u1;
	out_frame.u2 = u2;
	out_frame.anchor = anchor;
	out_frame.s_min = s_min;
	out_frame.span = span;

	if (span <= 1e-9)
	{
		Vec3d c = anchor;
		if (snap_x0_center && math::abs(c.x) <= 1e-6) c.x = 0.0;
		foreach (&center : out_frame.centers) *center = c;
		return;
	}

	double[17] wsum;
	Vec3d[17] psum;
	const double INV_2SIG2 = 1.0 / (2.0 * 0.08 * 0.08);
	for (sz vi = 0; vi < m.verts.len(); vi++)
	{
		if (dist[vi] >= radius) continue;
		Vec3d v = m.verts[vi];
		double tv = math::clamp(((v - anchor).dot(e_axis) - s_min) / span, 0.0, 1.0);
		for (sz k = 0; k < 17; k++)
		{
			double dt = tv - (double)k / 16.0;
			double gw = math::exp(-(dt * dt) * INV_2SIG2);
			wsum[k] += gw;
			psum[k] += v * gw;
		}
	}

	for (sz k = 0; k < 17; k++)
	{
		Vec3d c = wsum[k] > 1e-30 ? psum[k] / wsum[k] : anchor;
		if (snap_x0_center && math::abs(c.x) <= 1e-6) c.x = 0.0;
		out_frame.centers[k] = c;
	}
}

fn Vec3d loop_eval_slice_center(LoopAxisFrame* f, Vec3d v) @local @inline
{
	if (f.span <= 1e-9) return f.centers[0];
	double tv = math::clamp(((v - f.anchor).dot(f.e_axis) - f.s_min) / f.span, 0.0, 1.0);
	double fidx = tv * 16.0;
	sz k0 = (sz)math::floor(fidx);
	if (k0 >= 16) k0 = 15;
	double alpha = fidx - (double)k0;
	return f.centers[k0] + (f.centers[k0 + 1] - f.centers[k0]) * alpha;
}

fn Vec3d loop_compute_vertex_delta(LoopAxisFrame* f, Vec3d v, Vec2d scale, Vec3d shift) @local @inline
{
	Vec3d c = loop_eval_slice_center(f, v);
	Vec3d rel = v - c;
	double du1 = rel.dot(f.u1) * (scale.x - 1.0);
	double du2 = rel.dot(f.u2) * (scale.y - 1.0);
	return f.u1 * du1 + f.u2 * du2 + shift;
}

fn void loop_prepare_side_frame(
	PolyMesh* src,
	Vec3d at,
	bool[] is_sel_vert,
	bool auto_axis,
	Vec3d axis_fallback,
	double radius,
	double max_d,
	bool center_sym,
	sz[] adj_off,
	uint[] adj_to,
	double[] adj_len,
	double[] out_dist,
	LoopAxisFrame* out_frame) @local => @pool()
{
	sz nv = src.verts.len();
	uint v_seed = 0;
	double best_d2 = double::max;
	for (sz vi = 0; vi < nv; vi++)
	{
		if (!is_sel_vert[vi]) continue;
		Vec3d d = src.verts[vi] - at;
		double d2 = d.dot(d);
		if (d2 < best_d2)
		{
			best_d2 = d2;
			v_seed = (uint)vi;
		}
	}

	uint[1] single_seed = { v_seed };
	loop_run_dijkstra(single_seed[..], max_d, adj_off, adj_to, adj_len, out_dist);

	Vec3d e_axis = axis_fallback;
	if (auto_axis)
	{
		bool found_pca = false;
		e_axis = loop_pca_axis_within_radius(src, out_dist, max_d + 1e-6, axis_fallback, &found_pca);
		if (!found_pca)
		{
			double probe_r = math::max(radius * 2.5, 0.55);
			double[] probe_dist = alloc::new_array(tmem, double, nv);
			loop_run_dijkstra(single_seed[..], probe_r, adj_off, adj_to, adj_len, probe_dist);
			e_axis = loop_pca_axis_within_radius(src, probe_dist, probe_r, axis_fallback);
		}
	}

	List {uint} seeds;
	seeds.tinit(64);
	loop_trace_ring_seeds(src, v_seed, at, e_axis, radius, adj_off, adj_to, &seeds);
	if (seeds.len() > 1)
	{
		loop_run_dijkstra(seeds.array_view(), max_d, adj_off, adj_to, adj_len, out_dist);
		if (auto_axis)
		{
			e_axis = loop_pca_axis_within_radius(src, out_dist, max_d + 1e-6, e_axis);
		}
	}
	if (auto_axis && e_axis.dot(axis_fallback) < 0.0) e_axis = -e_axis;

	loop_build_axis_frame(src, out_dist, radius, e_axis, src.verts[v_seed], center_sym, out_frame);
}

<*
 Smoothly slim, fatten, or shift a local mesh ring around `at` using Blender `O`-key style
 geodesic proportional editing with C2 Wendland falloff, curved slice centerlines, optional
 X-mirroring, and volume-preserving Taubin transition smoothing.

 Geodesic distances run across the full mesh topology starting from `faces` so edits never
 bleed across empty air between limbs while crossing region boundaries smoothly.

 @param [&in] src : "Source mesh"
 @param at : "Center or surface target point in Y-up meters"
 @param scale : "Cross-section multipliers `(u1, u2)` in `[0.1, 4.0]` (for vertical regions: `(width_x, depth_z)`)"
 @param shift : "Peak translation offset in meters"
 @param axis : "Longitudinal axis (`{0, 0, 0}` auto-detects via 3x3 covariance PCA)"
 @param radius : "Proportional influence radius in meters (`(1e-4, 2.0]`)"
 @param smooth_iters : "Taubin transition smoothing iterations over `[0, 1.40 * radius]` (`0..16`)"
 @param mirror_x : "Mirror proportional shaping symmetrically across `X = 0`"
 @param faces : "Face selector restricting seed vertex search (`ALL` default)"
 @param [&inout] allocator : "Owner allocator for the returned mesh"

 @return "Owned shaped mesh preserving topology, materials, shading, UVs, metadata, and region tags"
 @return? INVALID_LOOP_OP_ARGS
*>
fn PolyMesh? op_shape_ring(
	PolyMesh* src,
	Vec3d at,
	Vec2d scale = { 1.0, 1.0 },
	Vec3d shift = { 0.0, 0.0, 0.0 },
	Vec3d axis = { 0.0, 0.0, 0.0 },
	double radius = 0.10,
	int smooth_iters = 2,
	bool mirror_x = false,
	FaceSelector faces = { .kind = ALL },
	Allocator allocator = mem) => @pool()
{
	if (src.faces.len() == 0
		|| src.verts.len() == 0
		|| !kmath::is_finite_vec3d(at)
		|| !math::is_finite(scale.x)
		|| !math::is_finite(scale.y)
		|| scale.x < 0.1
		|| scale.x > 4.0
		|| scale.y < 0.1
		|| scale.y > 4.0
		|| !kmath::is_finite_vec3d(shift)
		|| !kmath::is_finite_vec3d(axis)
		|| !math::is_finite(radius)
		|| radius <= 1e-4
		|| radius > 2.0
		|| smooth_iters < 0
		|| smooth_iters > 16)
	{
		return INVALID_LOOP_OP_ARGS~;
	}

	List {sz} sel_faces = select_faces(src, faces, tmem);
	if (sel_faces.len() == 0) return INVALID_LOOP_OP_ARGS~;

	sz nv = src.verts.len();
	bool[] is_sel_vert = alloc::new_array(tmem, bool, nv);
	bool any_sel_vert = false;
	foreach (fi : sel_faces)
	{
		foreach (vi : src.face_indices(fi))
		{
			is_sel_vert[vi] = true;
			any_sel_vert = true;
		}
	}
	if (!any_sel_vert) return INVALID_LOOP_OP_ARGS~;

	// Build deduplicated full-mesh 1-ring CSR graph for geodesic Dijkstra & Taubin smoothing.
	HashMap {ulong, uint} edge_counts;
	edge_counts.tinit(src.face_verts.len() + 16);
	List {uint[2]} unique_edges;
	unique_edges.tinit(src.face_verts.len() / 2 + 16);

	for (sz fi = 0; fi < src.faces.len(); fi++)
	{
		uint[] loop = src.face_indices(fi);
		if (loop.len < 2) continue;
		for (sz k = 0; k < loop.len; k++)
		{
			uint v0 = loop[k];
			uint v1 = loop[(k + 1) % loop.len];
			if (v0 == v1) continue;
			uint lo = v0 < v1 ? v0 : v1;
			uint hi = v0 < v1 ? v1 : v0;
			ulong key = loop_edge_key(lo, hi);
			if (try cnt = edge_counts[key])
			{
				edge_counts[key] = cnt + 1;
			}
			else
			{
				edge_counts[key] = 1;
				unique_edges.push({ lo, hi });
			}
		}
	}

	bool[] is_boundary = alloc::new_array(tmem, bool, nv);
	uint[] deg = alloc::new_array(tmem, uint, nv);
	foreach (e : unique_edges)
	{
		if ((edge_counts[loop_edge_key(e[0], e[1])] ?? 0) == 1)
		{
			is_boundary[e[0]] = true;
			is_boundary[e[1]] = true;
		}
		deg[e[0]]++;
		deg[e[1]]++;
	}

	sz[] adj_off = alloc::new_array(tmem, sz, nv + 1);
	sz[] adj_cur = alloc::new_array(tmem, sz, nv);
	for (sz vi = 0; vi < nv; vi++)
	{
		adj_off[vi + 1] = adj_off[vi] + (sz)deg[vi];
		adj_cur[vi] = adj_off[vi];
	}

	uint[] adj_to = alloc::new_array(tmem, uint, adj_off[nv]);
	double[] adj_len = alloc::new_array(tmem, double, adj_off[nv]);
	foreach (e : unique_edges)
	{
		uint a = e[0];
		uint b = e[1];
		Vec3d diff = src.verts[b] - src.verts[a];
		double len = math::sqrt(diff.dot(diff));
		sz ia = adj_cur[a]++;
		sz ib = adj_cur[b]++;
		adj_to[ia] = b;
		adj_len[ia] = len;
		adj_to[ib] = a;
		adj_len[ib] = len;
	}

	double max_d = radius * 1.45;
	bool auto_axis = axis.dot(axis) <= 1e-12;
	Vec3d axis_init_r = auto_axis ? (Vec3d){ 0.0, 1.0, 0.0 } : kmath::vec3d_safe_norm(axis);
	bool center_sym = mirror_x || (math::abs(at.x) <= 1e-5 && math::abs(shift.x) <= 1e-12);

	double[] dist_r = alloc::new_array(tmem, double, nv);
	LoopAxisFrame frame_r;
	loop_prepare_side_frame(
		src, at, is_sel_vert, auto_axis, axis_init_r, radius, max_d, center_sym,
		adj_off, adj_to, adj_len, dist_r, &frame_r);

	bool has_mirror = mirror_x && math::abs(at.x) > 1e-4;
	double[] dist_l = {};
	LoopAxisFrame frame_l;
	Vec3d shift_l = { -shift.x, shift.y, shift.z };

	if (has_mirror)
	{
		Vec3d at_l = { -at.x, at.y, at.z };
		FaceSelector faces_l = loop_mirror_face_selector(faces);
		List {sz} sel_l = select_faces(src, faces_l, tmem);
		bool[] is_sel_l = alloc::new_array(tmem, bool, nv);
		bool any_l = false;
		foreach (fi : sel_l)
		{
			foreach (vi : src.face_indices(fi))
			{
				is_sel_l[vi] = true;
				any_l = true;
			}
		}
		if (!any_l) is_sel_l[..] = is_sel_vert[..];

		dist_l = alloc::new_array(tmem, double, nv);
		Vec3d e_axis_l_init = { -frame_r.e_axis.x, frame_r.e_axis.y, frame_r.e_axis.z };
		loop_prepare_side_frame(
			src, at_l, is_sel_l, auto_axis, e_axis_l_init, radius, max_d, center_sym,
			adj_off, adj_to, adj_len, dist_l, &frame_l);

		if (math::abs(frame_l.e_axis.dot(e_axis_l_init)) > 0.999999)
		{
			frame_l.u1 = { -frame_r.u1.x, frame_r.u1.y, frame_r.u1.z };
			frame_l.u2 = { -frame_r.u2.x, frame_r.u2.y, frame_r.u2.z };
		}
	}

	PolyMesh out = src.clone(allocator);
	defer catch out.free();

	bool[] is_x0 = alloc::new_array(tmem, bool, nv);
	if (center_sym)
	{
		for (sz vi = 0; vi < nv; vi++)
		{
			if (math::abs(src.verts[vi].x) <= 1e-7) is_x0[vi] = true;
		}
	}

	for (sz vi = 0; vi < nv; vi++)
	{
		Vec3d orig = src.verts[vi];
		double wr = loop_wendland_c2(dist_r[vi], radius);
		double wl = has_mirror ? loop_wendland_c2(dist_l[vi], radius) : 0.0;
		if (wr <= 0.0 && wl <= 0.0) continue;

		if (has_mirror && wr > 0.0 && wl > 0.0)
		{
			Vec3d dr = loop_compute_vertex_delta(&frame_r, orig, scale, shift);
			Vec3d dl = loop_compute_vertex_delta(&frame_l, orig, scale, shift_l);
			double w_union = wr + wl - wr * wl;
			Vec3d d_blend = (dr * wr + dl * wl) / (wr + wl);
			out.verts[vi] = orig + d_blend * w_union;
		}
		else if (wr > 0.0)
		{
			Vec3d dr = loop_compute_vertex_delta(&frame_r, orig, scale, shift);
			out.verts[vi] = orig + dr * wr;
		}
		else
		{
			Vec3d dl = loop_compute_vertex_delta(&frame_l, orig, scale, shift_l);
			out.verts[vi] = orig + dl * wl;
		}

		if (center_sym && is_x0[vi]) out.verts[vi].x = 0.0;
	}

	if (smooth_iters > 0)
	{
		double r_smooth = radius * 1.40;
		double[] smooth_w = alloc::new_array(tmem, double, nv);
		bool any_smooth = false;
		for (sz vi = 0; vi < nv; vi++)
		{
			double d = dist_r[vi];
			if (has_mirror && dist_l[vi] < d) d = dist_l[vi];
			if (d >= r_smooth || is_boundary[vi] || deg[vi] == 0) continue;
			double sw = 1.0 - loop_smoothstep(0.25 * radius, r_smooth, d);
			if (sw > 0.0)
			{
				smooth_w[vi] = sw;
				any_smooth = true;
			}
		}

		if (any_smooth)
		{
			Vec3d[] cur = alloc::new_array(tmem, Vec3d, nv);
			Vec3d[] nxt = alloc::new_array(tmem, Vec3d, nv);
			cur[..] = out.verts.array_view()[..];

			double[2] taubin = { 0.45, -0.47 };
			for (int it = 0; it < smooth_iters; it++)
			{
				foreach (fac : taubin)
				{
					for (sz vi = 0; vi < nv; vi++)
					{
						double sw = smooth_w[vi];
						uint d = deg[vi];
						if (sw <= 0.0 || d == 0)
						{
							nxt[vi] = cur[vi];
							continue;
						}
						Vec3d nb_sum = { 0.0, 0.0, 0.0 };
						sz s0 = adj_off[vi];
						sz s1 = adj_off[vi + 1];
						for (sz j = s0; j < s1; j++) nb_sum += cur[adj_to[j]];
						Vec3d lap = nb_sum / (double)d - cur[vi];
						Vec3d p = cur[vi] + lap * (fac * sw);
						if (center_sym && is_x0[vi]) p.x = 0.0;
						nxt[vi] = p;
					}
					Vec3d[] tmp = cur;
					cur = nxt;
					nxt = tmp;
				}
			}
			out.verts.array_view()[..] = cur[..];
		}
	}

	return out;
}
