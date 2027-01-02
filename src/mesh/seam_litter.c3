<*
 Contact-hugging micro-dressing scatter (`seam_litter`) emitting deduplicated
 `InstanceTransform` sets clustered near wall/prop bases with Poisson spacing,
 wind-lee bias, 3D patch clumping, and wall-lean tilt.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Owned list of world-space instance transforms placed for one prototype by `seam_litter`. *>
struct SeamLitterPlacementSet
{
	Allocator allocator;
	ProtoId proto_id;
	List {InstanceTransform} transforms;
}

<*
 Initialize an empty `SeamLitterPlacementSet` backed by `allocator`.

 @param [&out] self : "Placement set to initialize"
 @param [&inout] allocator : "Owner allocator for `transforms`"
 @param proto_id : "Referenced prototype id inside `Scene.prototypes`"
*>
fn void SeamLitterPlacementSet.init(&self, Allocator allocator, ProtoId proto_id)
{
	*self = {};
	self.allocator = allocator;
	self.proto_id = proto_id;
	self.transforms.init(allocator);
}

<*
 Release `transforms` owned by `self`.

 @param [&inout] self : "Placement set to free"
*>
fn void SeamLitterPlacementSet.free(&self)
{
	if (self.allocator != null) self.transforms.free();
	*self = {};
}

alias LitterCellList @local = List {Vec3d};

struct LitterSpan @local
{
	Vec3d p0;
	Vec3d p1;
	Vec3d t0;
	Vec3d t1;
	Vec3d g0;
	Vec3d g1;
	Vec3d nb0;
	Vec3d nb1;
	double s0;
	double s1;
}

fn ulong litter_cell_key(long cx, long cy, long cz) @local @inline
{
	ulong h = 0xcbf29ce484222325;
	h ^= (ulong)cx;
	h *= 0x100000001b3;
	h ^= (ulong)cy;
	h *= 0x100000001b3;
	h ^= (ulong)cz;
	h *= 0x100000001b3;
	return h;
}

fn bool litter_poisson_accept(
	Vec3d p,
	double min_dist,
	double cell_sz,
	HashMap {ulong, LitterCellList}* grid) @local
{
	if (min_dist <= 1e-6) return true;
	double min_sq = min_dist * min_dist;
	long cx = (long)math::floor(p.x / cell_sz);
	long cy = (long)math::floor(p.y / cell_sz);
	long cz = (long)math::floor(p.z / cell_sz);

	for (long dz = -1; dz <= 1; dz++)
	{
		for (long dy = -1; dy <= 1; dy++)
		{
			for (long dx = -1; dx <= 1; dx++)
			{
				ulong k = litter_cell_key(cx + dx, cy + dy, cz + dz);
				if (try bucket = (*grid)[k])
				{
					foreach (existing : bucket)
					{
						Vec3d d = existing - p;
						if (d.dot(d) < min_sq) return false;
					}
				}
			}
		}
	}

	ulong ck = litter_cell_key(cx, cy, cz);
	if (try bucket = (*grid)[ck])
	{
		bucket.push(p);
		(*grid)[ck] = bucket;
	}
	else
	{
		LitterCellList nl;
		nl.tinit(4);
		nl.push(p);
		(*grid)[ck] = nl;
	}
	return true;
}

fn double litter_rand_unit(ulong* state) @local @inline
{
	*state = kmath::splitmix64(*state + 0x9e3779b97f4a7c15);
	return (double)(*state >> 11) * (1.0 / 9007199254740992.0);
}

<*
 Sample contact-clustered, Poisson-spaced, wind-biased, wall-leaning instance transforms
 along `rule.target_tag` / `rule.other_tag` seams inside `opts.area`.

 @param [&in] field : "Built world-space contact field"
 @param opts : "Shared area and horizontal wind direction"
 @param rule : "LITTER rule parameters and prototype IDs"
 @param [&inout] out_alloc : "Owner allocator for returned sets and transform lists"

 @return "Owned list of non-empty placement sets (empty when no seams or items qualify)"
*>
fn List {SeamLitterPlacementSet} build_seam_litter_sets(
	SceneContactField* field,
	SeamApplyOpts opts,
	SeamRule rule,
	Allocator out_alloc) => @pool()
{
	List {SeamLitterPlacementSet} result;
	result.init(out_alloc);
	if (field == null || field.tris.len() == 0 || rule.litter_protos.len == 0) return result;
	if (rule.reach <= 0.0 || rule.density <= 0.0) return result;

	double contact_tol = math::clamp(rule.reach * 0.15, 0.015, 0.06);
	List {SeamContourLoop} loops = field.extract_seam_contours(
		rule.target_tag, rule.other_tag, contact_tol, opts.area, tmem);
	if (loops.len() == 0) return result;

	double step = math::clamp(rule.reach * 0.30, 0.04, 0.25);
	List {Vec3d} seen_pts;
	seen_pts.tinit(256);
	List {LitterSpan} spans;
	spans.tinit(256);
	double total_len = 0.0;

	foreach (&raw_loop : loops)
	{
		ResampledContour loop;
		if (!resample_seam_contour(raw_loop, step, 2048, &loop)) continue;
		if (loop_is_duplicate(&loop, &seen_pts, step * 0.35)) continue;
		foreach (p : loop.pts) seen_pts.push(p);

		sz n = loop.pts.len();
		Vec3d[] ts = alloc::new_array(tmem, Vec3d, n);
		Vec3d[] gs = alloc::new_array(tmem, Vec3d, n);
		Vec3d[] nbs = alloc::new_array(tmem, Vec3d, n);
		for (sz i = 0; i < n; i++)
		{
			Vec3d nb = kmath::vec3d_safe_norm(loop.normals_b[i]);
			if (nb.dot(nb) <= 0.5) nb = { 0.0, 1.0, 0.0 };
			nbs[i] = nb;

			Vec3d prev_p = loop.closed ? loop.pts[(i + n - 1) % n] : (i > 0 ? loop.pts[i - 1] : loop.pts[i]);
			Vec3d next_p = loop.closed ? loop.pts[(i + 1) % n] : (i + 1 < n ? loop.pts[i + 1] : loop.pts[i]);
			Vec3d t_raw = next_p - prev_p;
			Vec3d t_dir = kmath::vec3d_safe_norm(t_raw - nb * t_raw.dot(nb));
			if (t_dir.dot(t_dir) <= 0.5) t_dir = kmath::vec3d_safe_norm(t_raw);
			if (t_dir.dot(t_dir) <= 0.5) t_dir = { 1.0, 0.0, 0.0 };
			ts[i] = t_dir;

			Vec3d na = kmath::vec3d_safe_norm(loop.normals_a[i]);
			Vec3d g_out = kmath::vec3d_safe_norm(na - nb * na.dot(nb));
			if (g_out.dot(g_out) < 0.25)
			{
				// Flat resting edge: probe both horizontal sides and pick the open side away from target_tag.
				Vec3d cand = kmath::vec3d_safe_norm(t_dir.cross(nb));
				if (cand.dot(cand) <= 0.5) cand = { 1.0, 0.0, 0.0 };
				SeamContactHit hp = field.nearest_other(loop.pts[i] + cand * 0.04, -1, rule.target_tag, 0.25);
				SeamContactHit hm = field.nearest_other(loop.pts[i] - cand * 0.04, -1, rule.target_tag, 0.25);
				double dp = hp.hit ? hp.dist : 1.0;
				double dm = hm.hit ? hm.dist : 1.0;
				g_out = dp >= dm ? cand : -cand;
			}
			gs[i] = g_out;
		}

		sz seg_count = loop.closed ? n : n - 1;
		for (sz i = 0; i < seg_count; i++)
		{
			sz j = (i + 1) % n;
			Vec3d d = loop.pts[j] - loop.pts[i];
			double seg_len = math::sqrt(d.dot(d));
			if (seg_len < 1e-4) continue;
			spans.push({
				.p0 = loop.pts[i],
				.p1 = loop.pts[j],
				.t0 = ts[i],
				.t1 = ts[j],
				.g0 = gs[i],
				.g1 = gs[j],
				.nb0 = nbs[i],
				.nb1 = nbs[j],
				.s0 = total_len,
				.s1 = total_len + seg_len,
			});
			total_len += seg_len;
		}
	}

	if (spans.len() == 0 || total_len < 1e-3) return result;

	sz max_count = rule.max_count == 0 ? 2048 : math::min(rule.max_count, MAX_INSTANCE_COUNT);
	sz attempts = (sz)math::ceil(total_len * math::max(rule.density, 0.1) * 3.0);
	if (attempts < 1) attempts = 1;
	if (attempts > max_count * 6) attempts = max_count * 6;

	SeamLitterPlacementSet[] buckets = alloc::new_array(tmem, SeamLitterPlacementSet, rule.litter_protos.len);
	for (sz pi = 0; pi < rule.litter_protos.len; pi++)
	{
		buckets[pi].init(out_alloc, rule.litter_protos[pi]);
	}

	HashMap {ulong, LitterCellList} grid;
	grid.tinit(max_count < 256 ? max_count * 2 + 8 : 512);
	double min_dist = math::max(rule.min_dist, 0.0);
	double cell_sz = math::max(min_dist, 0.05);
	double n_freq = rule.noise_freq > 0.0 ? rule.noise_freq : 2.2;
	double patch_k = math::clamp(rule.patch, 0.0, 1.0);
	double lee_bias = math::clamp(rule.lee_bias, 0.0, 1.0);
	double lean_k = math::clamp(rule.lean, 0.0, 1.5);
	double s_min = rule.scale_min > 0.0 ? rule.scale_min : 0.75;
	double s_max = rule.scale_max >= s_min ? rule.scale_max : s_min;
	double lift_k = math::max(rule.lift, 0.0);
	double min_up = rule.min_up > -1.5 ? rule.min_up : 0.45;
	double wxz_sq = opts.wind.x * opts.wind.x + opts.wind.z * opts.wind.z;
	bool has_wind = wxz_sq > 1e-6;
	Vec3d w_xz = has_wind
		? (Vec3d){ opts.wind.x / math::sqrt(wxz_sq), 0.0, opts.wind.z / math::sqrt(wxz_sq) }
		: (Vec3d){ 0.0, 0.0, 0.0 };

	ulong rng = kmath::splitmix64((ulong)rule.seed ^ 0x517cc1b727220a95);
	sz accepted = 0;
	sz span_n = spans.len();

	for (sz ai = 0; ai < attempts && accepted < max_count; ai++)
	{
		double u_arc = litter_rand_unit(&rng);
		double u_dist = litter_rand_unit(&rng);
		double u_jit = litter_rand_unit(&rng);
		double u_keep = litter_rand_unit(&rng);
		double u_yaw = litter_rand_unit(&rng);
		double u_tilt = litter_rand_unit(&rng);
		double u_scale = litter_rand_unit(&rng);
		ulong rng_proto = kmath::splitmix64(rng + 0xd1b54a32d192ed03);
		rng = rng_proto;

		double s_target = u_arc * total_len;
		sz lo = 0;
		sz hi = span_n - 1;
		while (lo < hi)
		{
			sz mid = (lo + hi) / 2;
			if (spans[mid].s1 < s_target)
			{
				lo = mid + 1;
			}
			else
			{
				hi = mid;
			}
		}
		LitterSpan sp = spans[lo];
		double seg_len = sp.s1 - sp.s0;
		double t = seg_len > 1e-12 ? math::clamp((s_target - sp.s0) / seg_len, 0.0, 1.0) : 0.0;
		Vec3d p = sp.p0 + (sp.p1 - sp.p0) * t;
		Vec3d t_dir = kmath::vec3d_safe_norm(sp.t0 + (sp.t1 - sp.t0) * t);
		Vec3d g_out = kmath::vec3d_safe_norm(sp.g0 + (sp.g1 - sp.g0) * t);
		if (g_out.dot(g_out) <= 0.5) continue;

		double stop = math::pow(u_dist, 2.6) * rule.reach + 0.012;
		double jit = (u_jit - 0.5) * math::min(rule.reach * 0.30, 0.15);
		Vec3d cand = p + g_out * stop + t_dir * jit;

		SeamContactHit gh = field.nearest_other(cand, -1, rule.other_tag, rule.reach * 1.25);
		if (!gh.hit || !opts.area.contains(gh.closest, 0.0) || gh.normal.y < min_up) continue;

		SeamContactHit wh = field.nearest_other(gh.closest + gh.normal * 0.015, -1, rule.target_tag, rule.reach * 1.5);
		if (!wh.hit || wh.dist > rule.reach * 1.15) continue;

		double lee_keep = 1.0;
		if (has_wind && lee_bias > 0.0)
		{
			Vec3d g_xz = kmath::vec3d_safe_norm({ g_out.x, 0.0, g_out.z });
			if (g_xz.dot(g_xz) > 0.25)
			{
				double lee_dot = g_xz.dot(w_xz);
				double raw_lee = 0.25 + 0.75 * kmath::smoothstep_d(-0.85, 0.85, lee_dot);
				lee_keep = 1.0 + (raw_lee - 1.0) * lee_bias;
			}
		}
		double n_val = (double)kmath::fbm3(kmath::vec3d_to_f(gh.closest) * (float)n_freq, 3, rule.seed);
		double patch_keep = (1.0 - patch_k) + patch_k * (0.25 + 1.15 * n_val);
		if (u_keep > math::clamp(lee_keep * patch_keep, 0.0, 1.0)) continue;

		if (!litter_poisson_accept(gh.closest, min_dist, cell_sz, &grid)) continue;

		double close = 1.0 - kmath::smoothstep_d(0.0, math::min(rule.reach * 0.35, 0.12), wh.dist);
		Vec3d up = kmath::vec3d_safe_norm(gh.normal + g_out * (close * lean_k * (0.4 + 0.6 * u_tilt)));
		if (up.dot(up) <= 0.5) up = { 0.0, 1.0, 0.0 };

		double yaw = u_yaw * (2.0 * math::PI);
		Vec3d ref = { math::cos(yaw), 0.0, math::sin(yaw) };
		Vec3d right = kmath::vec3d_safe_norm(up.cross(ref));
		if (right.dot(right) <= 0.25) right = kmath::vec3d_safe_norm(up.cross({ 0.0, 0.0, 1.0 }));
		Vec3d fwd = kmath::vec3d_safe_norm(right.cross(up));
		Vec4d rot = kmath::quat_from_basis(right, up, fwd);

		Vec3d pos = gh.closest + gh.normal * (close * lift_k * u_tilt);
		double sc = s_min + (s_max - s_min) * u_scale;
		sz pidx = (sz)(rng_proto % (ulong)rule.litter_protos.len);
		buckets[pidx].transforms.push({
			.translation = pos,
			.rotation = rot,
			.scale = { sc, sc, sc },
		});
		accepted++;
	}

	for (sz pi = 0; pi < rule.litter_protos.len; pi++)
	{
		if (buckets[pi].transforms.len() > 0)
		{
			result.push(buckets[pi]);
		}
		else
		{
			buckets[pi].free();
		}
	}
	return result;
}
