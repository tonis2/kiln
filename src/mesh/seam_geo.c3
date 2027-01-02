<*
 Real 3D SoftSeam geometry generators: fillet/chamfer contact drifts (`seam_drift`),
 marching-triangles sky-exposed moss/snow cushions (`seam_cap`), and wind-aware
 terrain/ground conforming (`seam_conform`).
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

struct ResampledContour @private
{
	List {Vec3d} pts;
	List {Vec3d} normals_a;
	List {Vec3d} normals_b;
	bool closed;
}

fn void ResampledContour.tinit(&self, sz cap = 16)
{
	self.pts.tinit(cap);
	self.normals_a.tinit(cap);
	self.normals_b.tinit(cap);
	self.closed = false;
}

fn bool resample_seam_contour(
	SeamContourLoop* src,
	double step,
	sz max_pts,
	ResampledContour* out) @private
{
	sz raw_n = src.pts.len();
	if (raw_n < 2) return false;

	List {Vec3d} clean_p;
	clean_p.tinit(raw_n);
	List {Vec3d} clean_na;
	clean_na.tinit(raw_n);
	List {Vec3d} clean_nb;
	clean_nb.tinit(raw_n);

	for (sz i = 0; i < raw_n; i++)
	{
		Vec3d p = src.pts[i];
		if (clean_p.len() > 0)
		{
			Vec3d d = p - clean_p[clean_p.len() - 1];
			if (d.dot(d) < 2e-3 * 2e-3) continue;
		}
		clean_p.push(p);
		clean_na.push(src.normals_a[i]);
		clean_nb.push(src.normals_b[i]);
	}
	bool closed = src.closed;
	if (closed && clean_p.len() >= 3)
	{
		Vec3d d = clean_p[clean_p.len() - 1] - clean_p[0];
		if (d.dot(d) < 2e-3 * 2e-3)
		{
			(void)clean_p.pop();
			(void)clean_na.pop();
			(void)clean_nb.pop();
		}
	}
	sz n = clean_p.len();
	if (n < 2 || (closed && n < 3)) return false;

	sz seg_count = closed ? n : n - 1;
	double[] cum = alloc::new_array(tmem, double, seg_count + 1);
	double total_len = 0.0;
	for (sz i = 0; i < seg_count; i++)
	{
		sz j = (i + 1) % n;
		Vec3d d = clean_p[j] - clean_p[i];
		total_len += math::sqrt(d.dot(d));
		cum[i + 1] = total_len;
	}
	if (total_len < 5e-3) return false;

	sz target_segs = (sz)math::ceil(total_len / math::max(step, 0.02));
	sz min_segs = closed ? (sz)3 : (sz)1;
	if (target_segs < min_segs) target_segs = min_segs;
	if (target_segs > max_pts) target_segs = max_pts;
	if (closed && target_segs < 3) return false;

	out.tinit(target_segs + 1);
	out.closed = closed;
	sz sample_count = closed ? target_segs : target_segs + 1;
	sz cur_seg = 0;
	for (sz si = 0; si < sample_count; si++)
	{
		double s_len = closed
			? (total_len * (double)si) / (double)target_segs
			: (total_len * (double)si) / (double)target_segs;
		while (cur_seg + 1 < seg_count && cum[cur_seg + 1] < s_len) cur_seg++;
		sz i0 = cur_seg;
		sz i1 = (cur_seg + 1) % n;
		double seg_len = cum[cur_seg + 1] - cum[cur_seg];
		double t = seg_len > 1e-12 ? math::clamp((s_len - cum[cur_seg]) / seg_len, 0.0, 1.0) : 0.0;
		out.pts.push(clean_p[i0] + (clean_p[i1] - clean_p[i0]) * t);
		out.normals_a.push(kmath::vec3d_safe_norm(clean_na[i0] + (clean_na[i1] - clean_na[i0]) * t));
		out.normals_b.push(kmath::vec3d_safe_norm(clean_nb[i0] + (clean_nb[i1] - clean_nb[i0]) * t));
	}
	return out.pts.len() >= (closed ? (sz)3 : (sz)2);
}

fn bool loop_is_duplicate(ResampledContour* cand, List {Vec3d}* seen_pts, double tol) @private
{
	if (seen_pts.len() == 0) return false;
	double tol_sq = tol * tol;
	sz matched = 0;
	sz n = cand.pts.len();
	for (sz i = 0; i < n; i++)
	{
		Vec3d p = cand.pts[i];
		foreach (sp : *seen_pts)
		{
			Vec3d d = p - sp;
			if (d.dot(d) <= tol_sq)
			{
				matched++;
				break;
			}
		}
	}
	return matched * 10 >= n * 7;
}

fn void emit_drift_quad(PolyMesh* out, uint a, uint b, uint c, uint d, MatId mat) @local
{
	uint[4] q = { a, b, c, d };
	sz fi = out.faces.len();
	out.add_face(q[..]);
	out.faces[fi].material = mat;
}

fn void emit_drift_tri(PolyMesh* out, uint a, uint b, uint c, MatId mat) @local
{
	uint[3] t = { a, b, c };
	sz fi = out.faces.len();
	out.add_face(t[..]);
	out.faces[fi].material = mat;
}

fn void finalize_seam_deposit_mesh(PolyMesh* out, MatId mat, String tag_name) @local
{
	foreach (&f : out.faces) f.material = mat;
	out.set_region_tag(tag_name);
	out.smooth_shading = true;
	out.smooth_angle_deg = 65.0f;
	out.is_seam_deposit = true;
	(void)op_uv_project(out, UvProjection.BOX, 1.0);
}

<*
 Sweep a watertight 3D fillet/chamfer drift mesh along contact contours between
 `rule.target_tag` and `rule.other_tag` inside `opts.area`.

 @param [&in] field : "Built world-space contact field"
 @param opts : "Shared area and horizontal wind direction"
 @param rule : "DRIFT rule parameters"
 @param [&inout] allocator : "Owner allocator for the returned mesh"

 @return "Owned watertight deposit mesh (empty when no matching contours exist)"
*>
fn PolyMesh build_seam_drift_mesh(
	SceneContactField* field,
	SeamApplyOpts opts,
	SeamRule rule,
	Allocator allocator) => @pool()
{
	PolyMesh out;
	out.init(allocator);
	if (field == null || field.tris.len() == 0 || rule.reach <= 0.0 || rule.height <= 0.0) return out;

	double contact_tol = math::clamp(rule.reach * 0.15, 0.015, 0.06);
	List {SeamContourLoop} loops = field.extract_seam_contours(
		rule.target_tag, rule.other_tag, contact_tol, opts.area, tmem);
	if (loops.len() == 0) return out;

	int segs = math::clamp(rule.profile_segs, 1, 12);
	sz ring_sz = (sz)segs + 2; // segs+1 outer fillet verts + 1 inner tucked corner
	double step = math::clamp(rule.edge_len > 0.0 ? rule.edge_len : rule.reach * 0.35, 0.03, 0.25);
	sz cap = rule.max_tris == 0 ? SEAM_DEFAULT_MAX_SUBDIV_TRIS : rule.max_tris;
	sz max_pts_per_loop = math::max(cap / (ring_sz * 2), (sz)8);
	double round_k = math::clamp(rule.round, 0.0, 1.0);
	double tuck = math::max(rule.tuck, 0.0);
	double n_freq = rule.noise_freq > 0.0 ? rule.noise_freq : 2.8;
	double n_amp = math::clamp(rule.noise_amp, 0.0, 1.0);
	bool use_sky_over = rule.overhang < 0.99;

	List {Vec3d} seen_pts;
	seen_pts.tinit(256);

	foreach (&raw_loop : loops)
	{
		if (out.faces.len() + ring_sz * 4 >= cap) break;
		ResampledContour loop;
		if (!resample_seam_contour(raw_loop, step, max_pts_per_loop, &loop)) continue;
		sz raw_n = loop.pts.len();
		double arc_len = 0.0;
		sz arc_spans = loop.closed ? raw_n : raw_n - 1;
		for (sz ai = 0; ai < arc_spans; ai++)
		{
			Vec3d d = loop.pts[(ai + 1) % raw_n] - loop.pts[ai];
			arc_len += math::sqrt(d.dot(d));
		}
		if (arc_len < math::max(step * 0.5, 0.05)) continue;
		if (loop_is_duplicate(&loop, &seen_pts, step * 0.35)) continue;
		foreach (p : loop.pts) seen_pts.push(p);

		sz n = loop.pts.len();
		if (out.faces.len() + n * ring_sz >= cap) continue;

		Vec3d[] tangents = alloc::new_array(tmem, Vec3d, n);
		Vec3d[] g_outs = alloc::new_array(tmem, Vec3d, n);
		Vec3d[] u_walls = alloc::new_array(tmem, Vec3d, n);
		Vec3d[] nbs = alloc::new_array(tmem, Vec3d, n);

		for (sz i = 0; i < n; i++)
		{
			Vec3d nb = kmath::vec3d_safe_norm(loop.normals_b[i]);
			if (nb.dot(nb) <= 0.5) nb = { 0.0, 1.0, 0.0 };
			nbs[i] = nb;

			Vec3d prev_p = loop.closed ? loop.pts[(i + n - 1) % n] : (i > 0 ? loop.pts[i - 1] : loop.pts[i]);
			Vec3d next_p = loop.closed ? loop.pts[(i + 1) % n] : (i + 1 < n ? loop.pts[i + 1] : loop.pts[i]);
			Vec3d t_raw = next_p - prev_p;
			Vec3d t_proj = t_raw - nb * t_raw.dot(nb);
			Vec3d t_dir = kmath::vec3d_safe_norm(t_proj);
			if (t_dir.dot(t_dir) <= 0.5) t_dir = kmath::vec3d_safe_norm(t_raw);
			if (t_dir.dot(t_dir) <= 0.5) t_dir = { 1.0, 0.0, 0.0 };
			tangents[i] = t_dir;

			Vec3d na = kmath::vec3d_safe_norm(loop.normals_a[i]);
			Vec3d g_out = kmath::vec3d_safe_norm(na - nb * na.dot(nb));
			if (g_out.dot(g_out) < 0.25)
			{
				// Flat resting seam (bottom face na == -nb): probe both sides and step away from target_tag.
				Vec3d cand = kmath::vec3d_safe_norm(t_dir.cross(nb));
				if (cand.dot(cand) <= 0.5) cand = { 1.0, 0.0, 0.0 };
				SeamContactHit hp = field.nearest_other(loop.pts[i] + cand * 0.04, -1, rule.target_tag, 0.25);
				SeamContactHit hm = field.nearest_other(loop.pts[i] - cand * 0.04, -1, rule.target_tag, 0.25);
				double dp = hp.hit ? hp.dist : 1.0;
				double dm = hm.hit ? hm.dist : 1.0;
				g_out = dp >= dm ? cand : -cand;
			}
			g_outs[i] = g_out;
		}

		// Smooth frames along the contour so sharp triangles or curved rock creases cannot twist ribs.
		Vec3d[] tmp_nb = alloc::new_array(tmem, Vec3d, n);
		Vec3d[] tmp_go = alloc::new_array(tmem, Vec3d, n);
		for (int sm = 0; sm < 2; sm++)
		{
			for (sz i = 0; i < n; i++)
			{
				sz ip = loop.closed ? (i + n - 1) % n : (i > 0 ? i - 1 : i);
				sz inx = loop.closed ? (i + 1) % n : (i + 1 < n ? i + 1 : i);
				Vec3d snb = kmath::vec3d_safe_norm(nbs[ip] + nbs[i] * 2.0 + nbs[inx]);
				tmp_nb[i] = snb.dot(snb) > 0.5 ? snb : nbs[i];
				Vec3d sgo = kmath::vec3d_safe_norm(g_outs[ip] + g_outs[i] * 2.0 + g_outs[inx]);
				tmp_go[i] = sgo.dot(sgo) > 0.5 ? sgo : g_outs[i];
			}
			for (sz i = 0; i < n; i++)
			{
				nbs[i] = tmp_nb[i];
				g_outs[i] = tmp_go[i];
			}
		}

		int orient_votes = 0;
		for (sz i = 0; i < n; i++)
		{
			Vec3d nb = nbs[i];
			Vec3d prev_p = loop.closed ? loop.pts[(i + n - 1) % n] : (i > 0 ? loop.pts[i - 1] : loop.pts[i]);
			Vec3d next_p = loop.closed ? loop.pts[(i + 1) % n] : (i + 1 < n ? loop.pts[i + 1] : loop.pts[i]);
			Vec3d t_raw = next_p - prev_p;
			Vec3d t_proj = t_raw - nb * t_raw.dot(nb);
			Vec3d t_dir = kmath::vec3d_safe_norm(t_proj);
			if (t_dir.dot(t_dir) <= 0.5) t_dir = tangents[i];
			tangents[i] = t_dir;

			Vec3d cand = kmath::vec3d_safe_norm(t_dir.cross(nb));
			if (cand.dot(cand) > 0.5)
			{
				g_outs[i] = cand.dot(g_outs[i]) >= 0.0 ? cand : -cand;
			}
			else
			{
				Vec3d gp = kmath::vec3d_safe_norm(g_outs[i] - nb * g_outs[i].dot(nb));
				if (gp.dot(gp) > 0.5) g_outs[i] = gp;
			}

			Vec3d u_wall = kmath::vec3d_safe_norm(nb - g_outs[i] * nb.dot(g_outs[i]));
			if (u_wall.dot(u_wall) <= 0.5) u_wall = { 0.0, 1.0, 0.0 };
			u_walls[i] = u_wall;

			orient_votes += t_dir.cross(u_wall).dot(g_outs[i]) >= 0.0 ? 1 : -1;
		}
		bool flip_winding = orient_votes < 0;

		uint[] ring_base = alloc::new_array(tmem, uint, n);
		for (sz i = 0; i < n; i++)
		{
			Vec3d p = loop.pts[i];
			Vec3d g_out = g_outs[i];
			Vec3d u_wall = u_walls[i];
			Vec3d nb = nbs[i];

			double eff_r = seam_effective_width(
				rule.reach, g_out, nb, opts.wind, rule.lee, rule.windward, rule.overhang, rule.angle_scale);
			if (use_sky_over)
			{
				double sky = field.sky_exposure(p + g_out * 0.04, nb, -1, 8, 6.0);
				double over_f = rule.overhang + (1.0 - rule.overhang) * kmath::smoothstep_d(0.05, 0.45, sky);
				eff_r *= over_f;
			}
			double n_val = (double)kmath::fbm3(kmath::vec3d_to_f(p) * (float)n_freq, 3, rule.seed);
			double n_mod = 1.0 + (n_val * 2.0 - 1.0) * n_amp;
			double end_fade = 1.0;
			if (!loop.closed && (i == 0 || i + 1 == n)) end_fade = 0.35;
			double r_i = math::max(eff_r * n_mod * end_fade, 0.020);
			double h_i = math::max(rule.height * (eff_r / math::max(rule.reach, 1e-6)) * n_mod * end_fade, 0.015);
			double eff_tuck = math::min(tuck, math::min(r_i, h_i) * 0.30);

			ring_base[i] = (uint)out.verts.len();
			for (int s = 0; s <= segs; s++)
			{
				double t = (double)s / (double)segs;
				double c_out = t;
				double c_up = 1.0 - t;
				double f_out = 1.0 - math::cos(t * math::HALF_PI);
				double f_up = 1.0 - math::sin(t * math::HALF_PI);
				double u_out = c_out + (f_out - c_out) * round_k;
				double u_up = c_up + (f_up - c_up) * round_k;

				Vec3d q = p + g_out * (u_out * r_i) + u_wall * (u_up * h_i);
				if (s == 0)
				{
					q -= g_out * eff_tuck;
				}
				else if (s == segs)
				{
					SeamContactHit gh = field.nearest_other(q, -1, rule.other_tag, r_i * 0.45);
					if (gh.hit && gh.dist <= r_i * 0.45 && math::abs((gh.closest - q).dot(nb)) <= h_i * 1.5)
					{
						q = gh.closest;
					}
					q -= nb * eff_tuck;
				}
				(void)out.add_vert(q);
			}
			(void)out.add_vert(p - g_out * eff_tuck - u_wall * eff_tuck);
		}

		sz span_count = loop.closed ? n : n - 1;
		for (sz i = 0; i < span_count; i++)
		{
			sz j = (i + 1) % n;
			uint b0 = ring_base[i];
			uint b1 = ring_base[j];
			for (sz s = 0; s < ring_sz; s++)
			{
				sz sn = (s + 1) % ring_sz;
				uint v00 = b0 + (uint)s;
				uint v01 = b0 + (uint)sn;
				uint v11 = b1 + (uint)sn;
				uint v10 = b1 + (uint)s;
				if (!flip_winding)
				{
					emit_drift_quad(&out, v00, v01, v11, v10, rule.material);
				}
				else
				{
					emit_drift_quad(&out, v00, v10, v11, v01, rule.material);
				}
			}
		}

		if (!loop.closed)
		{
			uint b_start = ring_base[0];
			uint c_start = b_start + (uint)segs + 1;
			uint b_end = ring_base[n - 1];
			uint c_end = b_end + (uint)segs + 1;
			for (int s = 0; s < segs; s++)
			{
				if (!flip_winding)
				{
					emit_drift_tri(&out, c_start, b_start + (uint)s + 1, b_start + (uint)s, rule.material);
					emit_drift_tri(&out, c_end, b_end + (uint)s, b_end + (uint)s + 1, rule.material);
				}
				else
				{
					emit_drift_tri(&out, c_start, b_start + (uint)s, b_start + (uint)s + 1, rule.material);
					emit_drift_tri(&out, c_end, b_end + (uint)s + 1, b_end + (uint)s, rule.material);
				}
			}
		}
	}

	if (!out.is_empty())
	{
		String tag = rule.deposit_tag.len > 0 ? rule.deposit_tag : "seam_drift";
		finalize_seam_deposit_mesh(&out, rule.material, tag);
	}
	return out;
}

alias CapVertBucket @local = List {uint};

fn ulong quantize_cap_pt_key(Vec3d p) @local @inline
{
	long qx = (long)math::round(p.x * 10_000.0);
	long qy = (long)math::round(p.y * 10_000.0);
	long qz = (long)math::round(p.z * 10_000.0);
	ulong h = 0xcbf29ce484222325;
	h ^= (ulong)qx;
	h *= 0x100000001b3;
	h ^= (ulong)qy;
	h *= 0x100000001b3;
	h ^= (ulong)qz;
	h *= 0x100000001b3;
	return h;
}

fn uint intern_cap_vert(PolyMesh* m, Vec3d p, HashMap {ulong, CapVertBucket}* buckets) @local
{
	const double WELD_SQ = 1e-4 * 1e-4;
	ulong key = quantize_cap_pt_key(p);
	if (try b = (*buckets)[key])
	{
		foreach (vi : b)
		{
			Vec3d d = m.verts[(sz)vi] - p;
			if (d.dot(d) <= WELD_SQ) return vi;
		}
	}
	uint id = (uint)m.verts.len();
	m.verts.push(p);
	if (try b = (*buckets)[key])
	{
		b.push(id);
		(*buckets)[key] = b;
	}
	else
	{
		CapVertBucket nl;
		nl.tinit(2);
		nl.push(id);
		(*buckets)[key] = nl;
	}
	return id;
}

fn uint get_cap_iso_vert(
	PolyMesh* out,
	List {Vec3d}* out_n,
	List {double}* out_clim,
	List {bool}* out_bdry,
	HashMap {ulong, uint}* edge_cache,
	PolyMesh* src,
	Vec3d[] vnorms,
	double[] clim,
	uint a,
	uint b) @local
{
	ulong key = undirected_edge_key(a, b);
	if (try id = (*edge_cache)[key]) return id;
	double ca = clim[(sz)a];
	double cb = clim[(sz)b];
	double denom = ca - cb;
	double t = math::abs(denom) > 1e-12 ? math::clamp(ca / denom, 0.0, 1.0) : 0.5;
	Vec3d p = src.verts[(sz)a] + (src.verts[(sz)b] - src.verts[(sz)a]) * t;
	Vec3d n = kmath::vec3d_safe_norm(vnorms[(sz)a] + (vnorms[(sz)b] - vnorms[(sz)a]) * t);
	if (n.dot(n) <= 0.5) n = { 0.0, 1.0, 0.0 };
	uint id = (uint)out.verts.len();
	out.verts.push(p);
	out_n.push(n);
	out_clim.push(0.0);
	out_bdry.push(true);
	(*edge_cache)[key] = id;
	return id;
}

fn uint get_cap_orig_vert(
	PolyMesh* out,
	List {Vec3d}* out_n,
	List {double}* out_clim,
	List {bool}* out_bdry,
	int[] remap,
	PolyMesh* src,
	Vec3d[] vnorms,
	double[] clim,
	uint vi) @local
{
	if (remap[(sz)vi] >= 0) return (uint)remap[(sz)vi];
	uint id = (uint)out.verts.len();
	out.verts.push(src.verts[(sz)vi]);
	Vec3d n = vnorms[(sz)vi];
	if (n.dot(n) <= 0.5) n = { 0.0, 1.0, 0.0 };
	out_n.push(n);
	out_clim.push(clim[(sz)vi]);
	out_bdry.push(false);
	remap[(sz)vi] = (int)id;
	return id;
}

<*
 Build a rounded 3D cushion cap mesh (moss, snow, or settled sand) over sky-exposed
 upward-facing triangles matching `rule.target_tag` inside `opts.area`.

 @param [&in] field : "Built world-space contact field (includes expanded instances)"
 @param opts : "Shared area and horizontal wind direction"
 @param rule : "CAP rule parameters"
 @param [&inout] allocator : "Owner allocator for the returned mesh"

 @return "Owned domed cap mesh with tucked rim (empty when no exposed surface qualifies)"
*>
fn PolyMesh build_seam_cap_mesh(
	SceneContactField* field,
	SeamApplyOpts opts,
	SeamRule rule,
	Allocator allocator) => @pool()
{
	PolyMesh out;
	out.init(allocator);
	if (field == null || field.tris.len() == 0 || rule.thick <= 0.0) return out;

	PolyMesh base_cap;
	base_cap.init(mem);
	defer base_cap.free();

	HashMap {ulong, CapVertBucket} weld_map;
	weld_map.tinit(256);
	double ny_cutoff = rule.min_up - 0.12;
	double clump = math::max(rule.clump, 0.025);
	sz cap = rule.max_tris == 0 ? SEAM_DEFAULT_MAX_SUBDIV_TRIS : rule.max_tris;

	foreach (&t : field.tris)
	{
		if (t.face_n.y < ny_cutoff) continue;
		if (!opts.area.overlaps_aabb(t.box, clump)) continue;
		if (!seam_tag_matches(t.region, rule.target_tag)) continue;

		uint i0 = intern_cap_vert(&base_cap, t.p0, &weld_map);
		uint i1 = intern_cap_vert(&base_cap, t.p1, &weld_map);
		uint i2 = intern_cap_vert(&base_cap, t.p2, &weld_map);
		if (i0 == i1 || i1 == i2 || i2 == i0) continue;
		uint[3] tri = { i0, i1, i2 };
		base_cap.add_face(tri[..]);
	}
	if (base_cap.is_empty()) return out;

	double target_edge = math::clamp(rule.edge_len > 0.0 ? rule.edge_len : clump * 0.65, 0.04, 0.28);
	(void)op_seam_subdivide(&base_cap, kmath::mat4d_identity(), null, -1, "", "", opts.area, clump, target_edge, cap);

	// Fan-triangulate any leftover n-gons produced on inactive neighbors of subdiv edges.
	List {Face} tri_faces;
	tri_faces.init(mem, base_cap.faces.len());
	List {uint} tri_fv;
	tri_fv.init(mem, base_cap.faces.len() * 3);
	foreach (f : base_cap.faces)
	{
		if (f.count < 3) continue;
		uint v0 = base_cap.face_verts[f.start];
		for (sz k = 1; k + 1 < f.count; k++)
		{
			uint v1 = base_cap.face_verts[f.start + k];
			uint v2 = base_cap.face_verts[f.start + k + 1];
			if (v0 == v1 || v1 == v2 || v2 == v0) continue;
			tri_faces.push({ .start = tri_fv.len(), .count = 3, .material = rule.material });
			tri_fv.push(v0);
			tri_fv.push(v1);
			tri_fv.push(v2);
		}
	}
	base_cap.faces.free();
	base_cap.face_verts.free();
	base_cap.faces = tri_faces;
	base_cap.face_verts = tri_fv;

	sz nv = base_cap.verts.len();
	Vec3d[] vnorms = compute_vertex_normals(&base_cap);
	double[] clim = alloc::new_array(tmem, double, nv);
	double fray = math::clamp(rule.fray, 0.0, 1.0);
	double foot_k = math::clamp(rule.foot, 0.0, 1.0);
	double shelter_k = math::clamp(rule.shelter, 0.0, 1.0);
	bool use_foot = foot_k > 0.0 && rule.reach > 0.0;

	for (sz vi = 0; vi < nv; vi++)
	{
		Vec3d p = base_cap.verts[vi];
		Vec3d n = vnorms[vi];
		if (n.dot(n) <= 0.5) n = { 0.0, 1.0, 0.0 };
		if (!opts.area.contains(p, 0.0))
		{
			clim[vi] = -0.25;
			continue;
		}
		double sky = field.sky_exposure(p, n, -1, SEAM_DEFAULT_SKY_RAYS, 10.0);
		if (sky < 0.08)
		{
			clim[vi] = -0.25;
			continue;
		}
		double up_hi = math::min(rule.min_up + 0.25, 1.0);
		double up_score = kmath::smoothstep_d(rule.min_up - 0.10, math::max(up_hi, rule.min_up - 0.05), n.y);
		double c = up_score * (0.55 + 0.45 * sky);
		if (shelter_k > 0.0)
		{
			c += shelter_k * (1.0 - sky) * kmath::smoothstep_d(0.08, 0.35, sky) * 0.45;
		}
		if (use_foot)
		{
			SeamContactHit fh = field.nearest_other(p, -1, rule.other_tag, rule.reach, rule.target_tag);
			if (fh.hit) c += foot_k * (1.0 - kmath::smoothstep_d(0.0, rule.reach, fh.dist));
		}
		Vec3f bp = kmath::vec3d_to_f(p) / (float)clump;
		Vec3f sp = kmath::vec3d_to_f(p) / (float)math::max(clump * 0.32, 0.01);
		double big_n = (double)kmath::fbm3(bp, 3, rule.seed);
		double small_n = (double)kmath::fbm3(sp, 2, rule.seed + 37);
		double raw_n = big_n * 0.65 + small_n * 0.35;
		double noise_shift = (kmath::smoothstep_d(0.24, 0.76, raw_n) * 2.0 - 1.0) * (0.20 + fray * 0.65);
		clim[vi] = c + noise_shift - rule.threshold;
	}

	int[] remap = alloc::new_array(tmem, int, nv);
	for (sz i = 0; i < nv; i++) remap[i] = -1;
	HashMap {ulong, uint} edge_cache;
	edge_cache.tinit(nv);
	List {Vec3d} out_n;
	out_n.tinit(nv);
	List {double} out_clim;
	out_clim.tinit(nv);
	List {bool} out_bdry;
	out_bdry.tinit(nv);

	foreach (f : base_cap.faces)
	{
		if (f.count != 3 || out.faces.len() + 2 >= cap) continue;
		uint v0 = base_cap.face_verts[f.start];
		uint v1 = base_cap.face_verts[f.start + 1];
		uint v2 = base_cap.face_verts[f.start + 2];
		bool in0 = clim[(sz)v0] >= 0.0;
		bool in1 = clim[(sz)v1] >= 0.0;
		bool in2 = clim[(sz)v2] >= 0.0;
		int cnt = (in0 ? 1 : 0) + (in1 ? 1 : 0) + (in2 ? 1 : 0);
		if (cnt == 0) continue;

		if (cnt == 3)
		{
			uint o0 = get_cap_orig_vert(&out, &out_n, &out_clim, &out_bdry, remap, &base_cap, vnorms, clim, v0);
			uint o1 = get_cap_orig_vert(&out, &out_n, &out_clim, &out_bdry, remap, &base_cap, vnorms, clim, v1);
			uint o2 = get_cap_orig_vert(&out, &out_n, &out_clim, &out_bdry, remap, &base_cap, vnorms, clim, v2);
			emit_drift_tri(&out, o0, o1, o2, rule.material);
		}
		else if (cnt == 1)
		{
			uint a = v0;
			uint b = v1;
			uint c = v2;
			if (in1) { a = v1; b = v2; c = v0; }
			else if (in2) { a = v2; b = v0; c = v1; }
			uint oa = get_cap_orig_vert(&out, &out_n, &out_clim, &out_bdry, remap, &base_cap, vnorms, clim, a);
			uint mab = get_cap_iso_vert(&out, &out_n, &out_clim, &out_bdry, &edge_cache, &base_cap, vnorms, clim, a, b);
			uint mca = get_cap_iso_vert(&out, &out_n, &out_clim, &out_bdry, &edge_cache, &base_cap, vnorms, clim, c, a);
			emit_drift_tri(&out, oa, mab, mca, rule.material);
		}
		else
		{
			uint a = v0;
			uint b = v1;
			uint c = v2;
			if (!in0) { a = v1; b = v2; c = v0; }
			else if (!in1) { a = v2; b = v0; c = v1; }
			uint oa = get_cap_orig_vert(&out, &out_n, &out_clim, &out_bdry, remap, &base_cap, vnorms, clim, a);
			uint ob = get_cap_orig_vert(&out, &out_n, &out_clim, &out_bdry, remap, &base_cap, vnorms, clim, b);
			uint mbc = get_cap_iso_vert(&out, &out_n, &out_clim, &out_bdry, &edge_cache, &base_cap, vnorms, clim, b, c);
			uint mca = get_cap_iso_vert(&out, &out_n, &out_clim, &out_bdry, &edge_cache, &base_cap, vnorms, clim, c, a);
			emit_drift_tri(&out, oa, ob, mbc, rule.material);
			emit_drift_tri(&out, oa, mbc, mca, rule.material);
		}
	}

	if (out.is_empty()) return out;

	// Any unclipped perimeter edge also gets tucked down so no floating shell edges remain.
	HashMap {ulong, int} edge_counts;
	edge_counts.tinit(out.faces.len() * 2 + 8);
	foreach (f : out.faces)
	{
		for (sz k = 0; k < f.count; k++)
		{
			ulong key = undirected_edge_key(out.face_verts[f.start + k], out.face_verts[f.start + (k + 1) % f.count]);
			edge_counts[key] = (edge_counts[key] ?? 0) + 1;
		}
	}
	foreach (f : out.faces)
	{
		for (sz k = 0; k < f.count; k++)
		{
			uint a = out.face_verts[f.start + k];
			uint b = out.face_verts[f.start + (k + 1) % f.count];
			if ((edge_counts[undirected_edge_key(a, b)] ?? 0) == 1)
			{
				out_bdry[(sz)a] = true;
				out_bdry[(sz)b] = true;
			}
		}
	}

	double span = math::max(1.0 - rule.threshold, 0.15);
	double tuck = math::max(rule.tuck, 0.0);
	float lump_scale = 1.0f / (float)math::max(clump * 0.6, 0.02);
	for (sz vi = 0; vi < out.verts.len(); vi++)
	{
		Vec3d p = out.verts[vi];
		Vec3d push_dir = kmath::vec3d_safe_norm(out_n[vi] * 0.7 + (Vec3d){ 0.0, 0.3, 0.0 });
		if (push_dir.dot(push_dir) <= 0.5) push_dir = { 0.0, 1.0, 0.0 };
		double t = math::clamp(out_clim[vi] / span, 0.0, 1.0);
		if (out_bdry[vi] || t < 0.02)
		{
			out.verts[vi] = p - push_dir * tuck;
		}
		else
		{
			double dome = math::sqrt(t * (2.0 - t));
			double lump = 0.75 + 0.25 * (double)kmath::fbm3(kmath::vec3d_to_f(p) * lump_scale, 2, rule.seed + 91);
			out.verts[vi] = p + push_dir * (rule.thick * dome * lump);
		}
	}

	String tag = rule.deposit_tag.len > 0 ? rule.deposit_tag : "seam_cap";
	finalize_seam_deposit_mesh(&out, rule.material, tag);
	return out;
}

<*
 Pull ground/terrain vertices smoothly upward around contacting bases with optional
 windward scour hollow and leeward drift tail. Underside caps of solid slabs stay fixed.

 @param [&inout] m : "Target ground or terrain mesh modified in place"
 @param world_xform : "Transform placing `m` into `field`'s world space"
 @param [in] field : "Built world-space contact field"
 @param self_mesh_id : "`mesh_id` assigned to `m` inside `field` (`-1` if absent)"
 @param opts : "Shared area and horizontal wind direction"
 @param rule : "CONFORM rule parameters"
 @param stats : "Optional running stats accumulator"
*>
fn void op_seam_conform_mesh(
	PolyMesh* m,
	Mat4d world_xform,
	SceneContactField* field,
	int self_mesh_id,
	SeamApplyOpts opts,
	SeamRule rule,
	SeamApplyStats* stats = null) => @pool()
{
	if (m == null || m.is_empty() || field == null || field.tris.len() == 0) return;
	if (rule.reach <= 0.0 || rule.height <= 0.0) return;

	bool[] face_mask = alloc::new_array(tmem, bool, m.faces.len());
	bool any_target = false;
	compute_rule_face_mask(m, rule.target_tag, face_mask, &any_target);
	if (!any_target) return;

	bool distinct_self = rule.target_tag.len > 0 && rule.target_tag != "*"
		&& rule.other_tag.len > 0 && rule.other_tag != "*"
		&& rule.target_tag != rule.other_tag
		&& mesh_contains_tag(m, rule.other_tag);
	int excl_mid = distinct_self ? -1 : self_mesh_id;
	String excl_tag = distinct_self ? rule.target_tag : "";

	double tail_k = math::max(rule.tail, 1.0);
	double subdiv_reach = rule.reach * math::max(tail_k, 1.2);
	if (rule.edge_len > 0.0)
	{
		sz added = op_seam_subdivide(
			m, world_xform, field, excl_mid, rule.other_tag, excl_tag, opts.area, subdiv_reach, rule.edge_len, rule.max_tris, face_mask);
		if (stats != null) stats.tris_added += added;
		face_mask = alloc::new_array(tmem, bool, m.faces.len());
		compute_rule_face_mask(m, rule.target_tag, face_mask, &any_target);
		if (!any_target) return;
	}

	sz nv = m.verts.len();
	bool[] active = alloc::new_array(tmem, bool, nv);
	foreach (fi, f : m.faces)
	{
		if (!face_mask[fi]) continue;
		for (sz k = 0; k < f.count; k++) active[m.face_verts[f.start + k]] = true;
	}

	bool has_xform = !world_xform.is_identity();
	Aabb3d wbb;
	Vec3d[] wverts = alloc::new_array(tmem, Vec3d, nv);
	for (sz i = 0; i < nv; i++)
	{
		Vec3d wp = has_xform ? world_xform.mul_point(m.verts[i]) : m.verts[i];
		wverts[i] = wp;
		wbb.expand(wp);
	}

	double max_r = rule.reach * tail_k * 2.5;
	double n_freq = rule.noise_freq > 0.0 ? rule.noise_freq : 2.5;
	double n_amp = math::clamp(rule.noise_amp, 0.0, 1.0) * 0.4;
	double wxz_sq = opts.wind.x * opts.wind.x + opts.wind.z * opts.wind.z;
	bool has_wind = wxz_sq > 1e-6;
	Vec3d w_xz = has_wind
		? (Vec3d){ opts.wind.x / math::sqrt(wxz_sq), 0.0, opts.wind.z / math::sqrt(wxz_sq) }
		: (Vec3d){ 0.0, 0.0, 0.0 };

	double[] dy = alloc::new_array(tmem, double, nv);
	for (sz vi = 0; vi < nv; vi++)
	{
		if (!active[vi]) continue;
		Vec3d wp = wverts[vi];
		// Leave the flat underside of solid ground slabs intact so closed slabs stay clean.
		if (wp.y <= wbb.min.y + 1e-4 && wp.y < wbb.max.y - 1e-3) continue;
		if (!opts.area.contains(wp, rule.reach * tail_k)) continue;

		SeamContactHit hit = field.nearest_other(wp, excl_mid, rule.other_tag, max_r, excl_tag);
		if (!hit.hit) continue;

		double d = hit.dist;
		double mound = rule.height * math::exp(-d / math::max(rule.reach * 0.55, 1e-4));
		double scour_dy = 0.0;
		double tail_dy = 0.0;
		if (has_wind)
		{
			Vec3d away = kmath::vec3d_safe_norm({ wp.x - hit.closest.x, 0.0, wp.z - hit.closest.z });
			if (away.dot(away) > 0.25)
			{
				double u = away.dot(w_xz);
				double wind_in = math::max(-u, 0.0);
				double lee_out = math::max(u, 0.0);
				scour_dy = -rule.scour * rule.height * wind_in * math::exp(-d / math::max(rule.reach * 0.6, 1e-4));
				tail_dy = 0.65 * rule.height * lee_out * lee_out * math::exp(-d / math::max(rule.reach * tail_k, 1e-4));
			}
		}
		double n_val = (double)kmath::fbm3(kmath::vec3d_to_f(wp) * (float)n_freq, 3, rule.seed);
		double mod = 1.0 + (n_val * 2.0 - 1.0) * n_amp;
		dy[vi] = (mound + scour_dy + tail_dy) * mod;
	}

	int blur_passes = math::clamp(rule.blur, 0, 8);
	if (blur_passes > 0)
	{
		VertAdj adj = build_vert_adj(m);
		double max_blur_edge = math::max(rule.edge_len * 2.5, rule.reach * 0.65);
		blur_seam_weights(nv, wverts, &adj, blur_passes, max_blur_edge, dy);
	}

	double strength = math::max(rule.strength, 0.0);
	Mat4d inv_xf = has_xform ? mat4d_invert_affine(world_xform) : kmath::mat4d_identity();
	sz moved = 0;
	for (sz vi = 0; vi < nv; vi++)
	{
		if (!active[vi]) continue;
		Vec3d wp = wverts[vi];
		if (wp.y <= wbb.min.y + 1e-4 && wp.y < wbb.max.y - 1e-3) continue;
		double delta_y = dy[vi] * strength;
		if (math::abs(delta_y) <= 1e-7) continue;
		if (has_xform)
		{
			m.verts[vi] = inv_xf.mul_point(wp + (Vec3d){ 0.0, delta_y, 0.0 });
		}
		else
		{
			m.verts[vi].y += delta_y;
		}
		moved++;
	}

	if (moved > 0) m.is_seam_conformed = true;
	if (stats != null && moved > 0)
	{
		stats.meshes_touched++;
		stats.verts_conformed += moved;
	}
}

struct SeamJoinPiece @local
{
	TriBvh bvh;
	RemeshDipole[] dipoles;
	MatId[] face_mats;
	String[] face_tags;
	bool has_vcolors;
	VColorMode vcolor_mode;
	Vec4f[] vcolors;
	bool has_vmasks;
	Vec4f[] vmasks;
}

struct SeamJoinMtField (MtField) @local
{
	SeamJoinPiece[] pieces;
	double k;
	double round;
	double h;
}

fn double seam_join_union_pair(double a, double b, double k, double round) @local @inline
{
	if (k <= 1e-6) return math::min(a, b);
	double t = math::clamp(0.5 + 0.5 * (b - a) / k, 0.0, 1.0);
	double d_smooth = b + (a - b) * t - k * t * (1.0 - t);
	if (round >= 0.9999) return d_smooth;
	const double INV_SQRT2 = 0.7071067811865476;
	double d_chamfer = math::min(math::min(a, b), (a + b - k * INV_SQRT2) * INV_SQRT2);
	return d_chamfer + (d_smooth - d_chamfer) * round;
}

fn double SeamJoinMtField.eval(&self, Vec3d pt) @dynamic
{
	double d = remesh_eval_sdf_raw(&self.pieces[0].bvh, self.pieces[0].dipoles, pt);
	for (sz i = 1; i < self.pieces.len; i++)
	{
		double di = remesh_eval_sdf_raw(&self.pieces[i].bvh, self.pieces[i].dipoles, pt);
		d = seam_join_union_pair(d, di, self.k, self.round);
	}
	return d;
}

fn bool SeamJoinMtField.can_cull_sphere(&self, Vec3d center, double half_diag) @dynamic
{
	double pad = half_diag + 0.5 * self.k + self.h;
	double pad_sq = pad * pad;
	bool any_near = false;
	for (sz i = 0; i < self.pieces.len; i++)
	{
		SeamJoinPiece* p = &self.pieces[i];
		if (p.bvh.bounds.point_dist_sq(center) <= pad_sq)
		{
			any_near = true;
			if (p.bvh.bounds.contains_point(center, 0.0))
			{
				if (try hit = tri_bvh_nearest(&p.bvh, center, pad_sq + 1e-9))
				{
					if (hit.closest.dist_sq > pad_sq && remesh_point_is_inside(center, &p.bvh, p.dipoles))
					{
						return true;
					}
				}
			}
		}
	}
	return !any_near;
}

fn double seam_join_eval_piece(SeamJoinPiece* p, Vec3d pt, TriBvhHit* out_hit) @local
{
	TriBvhHit hit;
	if (try found = tri_bvh_nearest(&p.bvh, pt))
	{
		hit = found;
		if (out_hit != null) *out_hit = hit;
	}
	else
	{
		if (out_hit != null) *out_hit = {};
		return double::max;
	}
	double d2 = hit.closest.dist_sq;
	if (d2 <= 1e-20) return 0.0;
	double u = math::sqrt(d2);
	if (!p.bvh.bounds.contains_point(pt, 0.0)) return u;
	if (u > 1e-7) return remesh_point_is_inside(pt, &p.bvh, p.dipoles) ? -u : u;
	double w = remesh_winding_number(pt, &p.bvh, p.dipoles, 2.2);
	if (w > 0.35 && w < 0.65) w = remesh_winding_number(pt, &p.bvh, p.dipoles, 1e6);
	return w >= 0.5 ? -u : u;
}

fn Vec4f sample_piece_vattr(TriBvhTri* tri, Vec3d bary, Vec4f[] attrs, Vec4f fallback) @local @inline
{
	if (attrs.len == 0) return fallback;
	sz i0 = (sz)tri.verts[0];
	sz i1 = (sz)tri.verts[1];
	sz i2 = (sz)tri.verts[2];
	if (i0 >= attrs.len || i1 >= attrs.len || i2 >= attrs.len) return fallback;
	return attrs[i0] * (float)bary.x + attrs[i1] * (float)bary.y + attrs[i2] * (float)bary.z;
}

fn void emit_join_tri(
	PolyMesh* out,
	List {Face}* new_faces,
	List {uint}* new_fv,
	uint a,
	uint b,
	uint c,
	MatId mat,
	String tag,
	bool preserve_tags) @local
{
	if (a == b || b == c || c == a) return;
	RegionId reg_id = (preserve_tags && tag.len > 0) ? out.intern_region(tag) : 0;
	new_faces.push({
		.start = new_fv.len(),
		.count = 3,
		.material = mat,
		.region_id = reg_id,
	});
	new_fv.push(a);
	new_fv.push(b);
	new_fv.push(c);
}

fn uint get_join_seam_split_vert(
	PolyMesh* out,
	SeamJoinPiece[] pieces,
	sz[] v_best_piece,
	sz[] v_second_piece,
	double[] v_best_d,
	double[] v_second_d,
	HashMap {ulong, uint}* edge_cache,
	bool has_vc,
	bool has_vm,
	uint a,
	uint b) @local
{
	ulong key = undirected_edge_key(a, b);
	if (try cached = (*edge_cache)[key]) return cached;

	uint lo = a < b ? a : b;
	uint hi = a < b ? b : a;
	double t = 0.5;
	sz pa = v_best_piece[(sz)lo];
	sz pb = v_best_piece[(sz)hi];
	if (pa != pb && pa < pieces.len && pb < pieces.len)
	{
		double da_lo = v_best_d[(sz)lo];
		double db_lo = v_second_piece[(sz)lo] == pb
			? v_second_d[(sz)lo]
			: seam_join_eval_piece(&pieces[pb], out.verts[(sz)lo], null);
		double db_hi = v_best_d[(sz)hi];
		double da_hi = v_second_piece[(sz)hi] == pa
			? v_second_d[(sz)hi]
			: seam_join_eval_piece(&pieces[pa], out.verts[(sz)hi], null);
		double f0 = da_lo - db_lo;
		double f1 = da_hi - db_hi;
		double denom = f1 - f0;
		if (denom > 1e-12) t = math::clamp(-f0 / denom, 0.1, 0.9);
	}

	uint id = (uint)out.verts.len();
	out.verts.push(out.verts[(sz)lo] + (out.verts[(sz)hi] - out.verts[(sz)lo]) * t);
	if (has_vc)
	{
		out.vcolors.push(out.vcolors[(sz)lo] + (out.vcolors[(sz)hi] - out.vcolors[(sz)lo]) * (float)t);
	}
	if (has_vm)
	{
		out.vmasks.push(out.vmasks[(sz)lo] + (out.vmasks[(sz)hi] - out.vmasks[(sz)lo]) * (float)t);
	}
	(*edge_cache)[key] = id;
	return id;
}

<*
 Weld a cluster of overlapping solid meshes via narrow-band pairwise quadratic smooth-union /
 chamfer Marching Tetrahedra with dipole winding, per-source material/tag preservation,
 blended vertex attributes, optional join-collar mask painting, and world-scale box UVs.

 @param [in] meshes : "Cluster meshes (at least 2)"
 @param [in] xforms : "Per-mesh world transforms matching `meshes`"
 @param rule : "`JOIN` rule parameters (`join_k`, `round`, `join_res`, `join_voxel_size`, `join_smooth_iters`, `material`, `deposit_tag`, `join_paint_seam`, `channel`, `mask_attr`, `strength`, `max_tris`)"
 @param [&inout] allocator : "Owner allocator for the returned welded mesh"

 @return "Owned watertight welded `PolyMesh` (empty if inputs fail or exceed safety caps)"
*>
fn PolyMesh build_seam_join_cluster_mesh(
	PolyMesh*[] meshes,
	Mat4d[] xforms,
	SeamRule rule,
	Allocator allocator) => @pool()
{
	PolyMesh out;
	out.init(allocator);
	if (meshes.len < 2 || xforms.len != meshes.len) return out;

	List {SeamJoinPiece} pieces;
	pieces.tinit(meshes.len);
	Aabb3d combined_bb;
	HashMap {MatId, double} mat_areas;
	mat_areas.tinit(8);
	String inherited_tag = "";
	bool has_first_mat = false;
	MatId first_mat = 0;
	bool multi_mat = false;
	String first_tag = "";
	bool multi_tag = false;
	bool any_vcolors = false;
	bool any_tint = false;
	bool any_vmasks = false;

	for (sz i = 0; i < meshes.len; i++)
	{
		PolyMesh* src = meshes[i];
		if (src == null || src.is_empty()) continue;

		PolyMesh wmesh = src.clone(tmem);
		if (!xforms[i].is_identity()) wmesh.transform(xforms[i]);
		TriBvh? bvh_res = tri_bvh_build_mesh(&wmesh, 1e-18, true);
		if (catch bvh_res) continue;

		sz nf = wmesh.faces.len();
		MatId[] face_mats = alloc::new_array(tmem, MatId, nf);
		String[] face_tags = alloc::new_array(tmem, String, nf);
		for (sz fi = 0; fi < nf; fi++)
		{
			Face f = wmesh.faces[fi];
			double a = math::max(wmesh.face_area(fi), 1e-12);
			mat_areas[f.material] = (mat_areas[f.material] ?? 0.0) + a;
			if (!has_first_mat)
			{
				first_mat = f.material;
				has_first_mat = true;
			}
			else if (f.material != first_mat)
			{
				multi_mat = true;
			}
			String rname = f.region_id != 0 ? wmesh.region_name(f.region_id).tcopy() : "";
			face_mats[fi] = f.material;
			face_tags[fi] = rname;
			if (rname.len > 0)
			{
				if (inherited_tag.len == 0) inherited_tag = rname;
				if (first_tag.len == 0)
				{
					first_tag = rname;
				}
				else if (rname != first_tag)
				{
					multi_tag = true;
				}
			}
		}

		bool has_vc = wmesh.has_vcolors();
		Vec4f[] vc_copy = {};
		if (has_vc)
		{
			vc_copy = alloc::new_array(tmem, Vec4f, wmesh.vcolors.len());
			vc_copy[..] = wmesh.vcolors.array_view()[..];
			any_vcolors = true;
			if (wmesh.vcolor_mode == TINT) any_tint = true;
		}
		bool has_vm = wmesh.has_vmasks();
		Vec4f[] vm_copy = {};
		if (has_vm)
		{
			vm_copy = alloc::new_array(tmem, Vec4f, wmesh.vmasks.len());
			vm_copy[..] = wmesh.vmasks.array_view()[..];
			any_vmasks = true;
		}

		TriBvh bvh = bvh_res;
		RemeshDipole[] dipoles = remesh_build_dipoles(&bvh);
		pieces.push({
			.bvh = bvh,
			.dipoles = dipoles,
			.face_mats = face_mats,
			.face_tags = face_tags,
			.has_vcolors = has_vc,
			.vcolor_mode = wmesh.vcolor_mode,
			.vcolors = vc_copy,
			.has_vmasks = has_vm,
			.vmasks = vm_copy,
		});
		combined_bb.merge(bvh.bounds);
	}

	if (pieces.len() < 2 || !combined_bb.valid) return out;

	double k = math::max(rule.join_k, 0.0);
	double pad_amt = math::max(k, 0.02);
	Vec3d pad = { pad_amt, pad_amt, pad_amt };
	Vec3d bmin = combined_bb.min - pad;
	Vec3d bmax = combined_bb.max + pad;
	Vec3d extent = bmax - bmin;
	double max_ext = math::max(extent.x, math::max(extent.y, extent.z));
	if (max_ext <= 1e-12) return out;

	int res = rule.join_res > 0 ? math::clamp(rule.join_res, 12, 128) : 48;
	double h = rule.join_voxel_size > 0.0 ? rule.join_voxel_size : (max_ext / (double)res);
	if (!math::is_finite(h) || h <= 0.0) return out;

	double min_h = max_ext / 128.0;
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
	Vec3d center = (bmin + bmax) * 0.5;
	Vec3d origin = center - (Vec3d){ (double)nx * 0.5 * h, (double)ny * 0.5 * h, (double)nz * 0.5 * h };

	MatId out_mat = rule.material;
	if (out_mat == 0)
	{
		double best_area = -1.0;
		mat_areas.@each(; MatId mat, double a)
		{
			if (a > best_area || (a == best_area && mat < out_mat))
			{
				best_area = a;
				out_mat = mat;
			}
		};
	}

	SeamJoinMtField field = {
		.pieces = pieces.array_view(),
		.k = k,
		.round = math::clamp(rule.round, 0.0, 1.0),
		.h = h,
	};
	sz max_tris = rule.max_tris > 0 ? rule.max_tris : SEAM_DEFAULT_MAX_SUBDIV_TRIS;
	MtGridConfig cfg = {
		.origin = origin,
		.h = h,
		.iso = 0.0,
		.t_min = math::clamp(math::max(1e-3, 2e-5 / h), 1e-3, 0.15),
		.nx = nx,
		.ny = ny,
		.nz = nz,
		.sub_cull_2x2 = true,
		.material = out_mat,
		.max_active_voxels = 500_000,
		.max_tris = max_tris,
	};

	if (catch mt_extract_surface(&field, cfg, &out))
	{
		out.free();
		out.init(allocator);
		return out;
	}
	if (out.faces.len() == 0) return out;

	int smooth_iters = math::clamp(rule.join_smooth_iters, 0, MAX_REMESH_SMOOTH_ITERS);
	if (smooth_iters > 0)
	{
		SculptAdjacency adj_data = sculpt_build_adjacency(&out);
		sculpt_taubin_passes(out.verts.array_view(), &adj_data, {}, 0.5, smooth_iters, false, {});
	}

	bool preserve_mats = (rule.material == 0 && multi_mat);
	bool preserve_tags = (rule.deposit_tag.len == 0 && multi_tag);
	bool need_vertex_eval = preserve_mats || preserve_tags || any_vcolors || any_vmasks || rule.join_paint_seam;

	if (need_vertex_eval)
	{
		sz orig_nv = out.verts.len();
		sz np = pieces.len();
		sz[] v_best_piece = alloc::new_array(tmem, sz, orig_nv);
		sz[] v_second_piece = alloc::new_array(tmem, sz, orig_nv);
		double[] v_best_d = alloc::new_array(tmem, double, orig_nv);
		double[] v_second_d = alloc::new_array(tmem, double, orig_nv);
		MatId[] v_mat = alloc::new_array(tmem, MatId, orig_nv);
		String[] v_tag = alloc::new_array(tmem, String, orig_nv);
		double[] d_vals = alloc::new_array(tmem, double, np);
		Vec4f[] vc_vals = alloc::new_array(tmem, Vec4f, np);
		Vec4f[] vm_vals = alloc::new_array(tmem, Vec4f, np);

		VColorMode vc_mode = any_tint ? VColorMode.TINT : VColorMode.MASK;
		Vec4f vc_fallback = vc_mode.neutral();
		Vec4f vm_fallback = { 0.0f, 0.0f, 0.0f, 1.0f };
		if (any_vcolors)
		{
			out.vcolor_mode = vc_mode;
			out.vcolors.reserve(orig_nv);
		}
		if (any_vmasks)
		{
			out.vmasks.reserve(orig_nv);
		}

		for (sz vi = 0; vi < orig_nv; vi++)
		{
			Vec3d pt = out.verts[vi];
			sz best_p = 0;
			sz second_p = 0;
			double best_d = double::max;
			double second_d = double::max;
			TriBvhHit best_hit;

			for (sz pi = 0; pi < np; pi++)
			{
				SeamJoinPiece* p = pieces.get_ref(pi);
				TriBvhHit hit;
				double d = seam_join_eval_piece(p, pt, &hit);
				d_vals[pi] = d;
				if (any_vcolors)
				{
					vc_vals[pi] = (p.has_vcolors && hit.tri_idx < p.bvh.tris.len)
						? sample_piece_vattr(&p.bvh.tris[hit.tri_idx], hit.closest.bary, p.vcolors, vc_fallback)
						: vc_fallback;
				}
				if (any_vmasks)
				{
					vm_vals[pi] = (p.has_vmasks && hit.tri_idx < p.bvh.tris.len)
						? sample_piece_vattr(&p.bvh.tris[hit.tri_idx], hit.closest.bary, p.vmasks, vm_fallback)
						: vm_fallback;
				}

				if (d < best_d)
				{
					second_d = best_d;
					second_p = best_p;
					best_d = d;
					best_p = pi;
					best_hit = hit;
				}
				else if (d < second_d)
				{
					second_d = d;
					second_p = pi;
				}
			}

			v_best_piece[vi] = best_p;
			v_second_piece[vi] = second_p;
			v_best_d[vi] = best_d;
			v_second_d[vi] = second_d;

			SeamJoinPiece* bp = pieces.get_ref(best_p);
			sz bfi = best_hit.tri_idx < bp.bvh.tris.len ? bp.bvh.tris[best_hit.tri_idx].face_idx : 0;
			v_mat[vi] = bfi < bp.face_mats.len ? bp.face_mats[bfi] : out_mat;
			v_tag[vi] = bfi < bp.face_tags.len ? bp.face_tags[bfi] : "";

			if (any_vcolors || any_vmasks)
			{
				Vec4f vc_sum = { 0.0f, 0.0f, 0.0f, 0.0f };
				Vec4f vm_sum = { 0.0f, 0.0f, 0.0f, 0.0f };
				if (k > 1e-6)
				{
					double sum_w = 0.0;
					for (sz pi = 0; pi < np; pi++)
					{
						double u = math::max(0.0, 1.0 - (d_vals[pi] - best_d) / k);
						double w = u * u;
						sum_w += w;
						if (any_vcolors) vc_sum += vc_vals[pi] * (float)w;
						if (any_vmasks) vm_sum += vm_vals[pi] * (float)w;
					}
					if (sum_w > 1e-12)
					{
						float inv_w = (float)(1.0 / sum_w);
						if (any_vcolors) vc_sum *= inv_w;
						if (any_vmasks) vm_sum *= inv_w;
					}
					else
					{
						if (any_vcolors) vc_sum = vc_vals[best_p];
						if (any_vmasks) vm_sum = vm_vals[best_p];
					}
				}
				else
				{
					if (any_vcolors) vc_sum = vc_vals[best_p];
					if (any_vmasks) vm_sum = vm_vals[best_p];
				}
				if (any_vcolors) out.vcolors.push(vc_sum);
				if (any_vmasks) out.vmasks.push(vm_sum);
			}
		}

		if (rule.join_paint_seam)
		{
			bool use_color1 = rule.mask_attr == COLOR_1
				|| (rule.mask_attr == AUTO && out.has_vcolors() && out.vcolor_mode == TINT);
			List {Vec4f}* dst = use_color1 ? &out.vmasks : &out.vcolors;
			if (use_color1)
			{
				if (!out.has_vmasks())
				{
					dst.clear();
					dst.reserve(orig_nv);
					for (sz i = 0; i < orig_nv; i++) dst.push(vm_fallback);
				}
			}
			else
			{
				if (!out.has_vcolors())
				{
					dst.clear();
					dst.reserve(orig_nv);
					for (sz i = 0; i < orig_nv; i++) dst.push(vm_fallback);
				}
				out.vcolor_mode = MASK;
			}

			double band = math::max(k, h * 1.5);
			double strength = math::max(rule.strength, 0.0);
			for (sz vi = 0; vi < orig_nv; vi++)
			{
				double u = 1.0 - math::clamp((v_second_d[vi] - v_best_d[vi]) / band, 0.0, 1.0);
				float sv = (float)math::clamp(u * u * strength, 0.0, 1.0);
				Vec4f c = (*dst)[vi];
				switch (rule.channel)
				{
					case R:    c.x = blend_vcolor_channel(c.x, sv, MAX);
					case G:    c.y = blend_vcolor_channel(c.y, sv, MAX);
					case B:    c.z = blend_vcolor_channel(c.z, sv, MAX);
					case A:    c.w = blend_vcolor_channel(c.w, sv, MAX);
					case RGBA:
						c.x = blend_vcolor_channel(c.x, sv, MAX);
						c.y = blend_vcolor_channel(c.y, sv, MAX);
						c.z = blend_vcolor_channel(c.z, sv, MAX);
						c.w = blend_vcolor_channel(c.w, sv, MAX);
				}
				(*dst)[vi] = c;
			}
		}

		if (preserve_mats)
		{
			bool has_vc = out.has_vcolors();
			bool has_vm = out.has_vmasks();
			sz nf_old = out.faces.len();
			List {Face} new_faces;
			new_faces.init(allocator, nf_old + 64);
			List {uint} new_fv;
			new_fv.init(allocator, nf_old * 3 + 192);
			HashMap {ulong, uint} edge_cache;
			edge_cache.tinit(nf_old / 2 + 16);

			for (sz fi = 0; fi < nf_old; fi++)
			{
				Face f = out.faces[fi];
				if (f.count != 3) continue;
				uint v0 = out.face_verts[f.start];
				uint v1 = out.face_verts[f.start + 1];
				uint v2 = out.face_verts[f.start + 2];
				MatId m0 = v_mat[(sz)v0];
				MatId m1 = v_mat[(sz)v1];
				MatId m2 = v_mat[(sz)v2];

				if (m0 == m1 && m1 == m2)
				{
					sz best_v = (sz)v0;
					if (v_best_d[(sz)v1] < v_best_d[best_v]) best_v = (sz)v1;
					if (v_best_d[(sz)v2] < v_best_d[best_v]) best_v = (sz)v2;
					emit_join_tri(&out, &new_faces, &new_fv, v0, v1, v2, m0, v_tag[best_v], preserve_tags);
				}
				else if (m0 == m1 || m1 == m2 || m2 == m0)
				{
					uint a = v0;
					uint b = v1;
					uint c = v2;
					if (m0 == m2)
					{
						a = v1;
						b = v2;
						c = v0;
					}
					else if (m0 == m1)
					{
						a = v2;
						b = v0;
						c = v1;
					}
					MatId mat_a = v_mat[(sz)a];
					MatId mat_b = v_mat[(sz)b];
					String tag_a = v_tag[(sz)a];
					String tag_b = v_best_d[(sz)b] <= v_best_d[(sz)c] ? v_tag[(sz)b] : v_tag[(sz)c];
					uint mab = get_join_seam_split_vert(
						&out, pieces.array_view(), v_best_piece, v_second_piece, v_best_d, v_second_d, &edge_cache, has_vc, has_vm, a, b);
					uint mca = get_join_seam_split_vert(
						&out, pieces.array_view(), v_best_piece, v_second_piece, v_best_d, v_second_d, &edge_cache, has_vc, has_vm, c, a);
					emit_join_tri(&out, &new_faces, &new_fv, a, mab, mca, mat_a, tag_a, preserve_tags);

					Vec3d d0 = out.verts[(sz)mab] - out.verts[(sz)c];
					Vec3d d1 = out.verts[(sz)b] - out.verts[(sz)mca];
					if (d0.dot(d0) <= d1.dot(d1))
					{
						emit_join_tri(&out, &new_faces, &new_fv, mab, b, c, mat_b, tag_b, preserve_tags);
						emit_join_tri(&out, &new_faces, &new_fv, mab, c, mca, mat_b, tag_b, preserve_tags);
					}
					else
					{
						emit_join_tri(&out, &new_faces, &new_fv, mab, b, mca, mat_b, tag_b, preserve_tags);
						emit_join_tri(&out, &new_faces, &new_fv, b, c, mca, mat_b, tag_b, preserve_tags);
					}
				}
				else
				{
					uint m01 = get_join_seam_split_vert(
						&out, pieces.array_view(), v_best_piece, v_second_piece, v_best_d, v_second_d, &edge_cache, has_vc, has_vm, v0, v1);
					uint m12 = get_join_seam_split_vert(
						&out, pieces.array_view(), v_best_piece, v_second_piece, v_best_d, v_second_d, &edge_cache, has_vc, has_vm, v1, v2);
					uint m20 = get_join_seam_split_vert(
						&out, pieces.array_view(), v_best_piece, v_second_piece, v_best_d, v_second_d, &edge_cache, has_vc, has_vm, v2, v0);
					uint cid = (uint)out.verts.len();
					out.verts.push((out.verts[(sz)v0] + out.verts[(sz)v1] + out.verts[(sz)v2]) * (1.0 / 3.0));
					if (has_vc)
					{
						out.vcolors.push((out.vcolors[(sz)v0] + out.vcolors[(sz)v1] + out.vcolors[(sz)v2]) * (1.0f / 3.0f));
					}
					if (has_vm)
					{
						out.vmasks.push((out.vmasks[(sz)v0] + out.vmasks[(sz)v1] + out.vmasks[(sz)v2]) * (1.0f / 3.0f));
					}
					emit_join_tri(&out, &new_faces, &new_fv, v0, m01, cid, m0, v_tag[(sz)v0], preserve_tags);
					emit_join_tri(&out, &new_faces, &new_fv, cid, m20, v0, m0, v_tag[(sz)v0], preserve_tags);
					emit_join_tri(&out, &new_faces, &new_fv, v1, m12, cid, m1, v_tag[(sz)v1], preserve_tags);
					emit_join_tri(&out, &new_faces, &new_fv, cid, m01, v1, m1, v_tag[(sz)v1], preserve_tags);
					emit_join_tri(&out, &new_faces, &new_fv, v2, m20, cid, m2, v_tag[(sz)v2], preserve_tags);
					emit_join_tri(&out, &new_faces, &new_fv, cid, m12, v2, m2, v_tag[(sz)v2], preserve_tags);
				}
			}

			out.faces.free();
			out.face_verts.free();
			out.faces = new_faces;
			out.face_verts = new_fv;
		}
		else if (preserve_tags)
		{
			foreach (&f : out.faces)
			{
				if (f.count < 3) continue;
				uint v0 = out.face_verts[f.start];
				uint v1 = out.face_verts[f.start + 1];
				uint v2 = out.face_verts[f.start + 2];
				sz best_v = (sz)v0;
				if (v_best_d[(sz)v1] < v_best_d[best_v]) best_v = (sz)v1;
				if (v_best_d[(sz)v2] < v_best_d[best_v]) best_v = (sz)v2;
				String tag = v_tag[best_v];
				if (tag.len > 0) f.region_id = out.intern_region(tag);
			}
		}
	}

	if (rule.deposit_tag.len > 0)
	{
		out.set_region_tag(rule.deposit_tag);
	}
	else if (!preserve_tags && inherited_tag.len > 0)
	{
		out.set_region_tag(inherited_tag);
	}
	out.smooth_shading = true;
	out.smooth_angle_deg = 60.0f;
	out.is_seam_deposit = false;
	(void)op_uv_project(&out, UvProjection.BOX, 1.0);
	return out;
}
