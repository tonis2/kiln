<*
 Albedo-ready per-vertex color (`TINT` mode) operators: flat tinting, deterministic island/face/part
 color variation, concavity AO darkening, axis gradients, and sharp selection-seam vertex splitting.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned by tint/vcolor operators for invalid, non-finite, or out-of-range arguments. *>
excuse INVALID_VCOLOR_ARGS;

<* Color blend operator for albedo-ready vertex tinting. *>
enum TintBlend : char
{
	MUL,
	REPLACE,
	ADD,
	MIX,
}

<* Grouping unit for deterministic per-element vertex color jitter. *>
enum VColorGroupBy : char
{
	ISLAND,
	FACE,
	PART,
}

struct PendingCrease @local
{
	uint a;
	uint b;
	double weight;
}

<*
 Parse a tint blend mode name (ASCII case-insensitive): `mul`/`multiply`, `replace`/`set`,
 `add`, or `mix`/`lerp`.

 @param name : "Blend mode name"

 @return "Parsed `TintBlend`"
 @return? INVALID_VCOLOR_ARGS
*>
fn TintBlend? parse_tint_blend(String name) => @pool()
{
	switch (name.to_lower_tcopy())
	{
		case "mul":
		case "multiply":
			return MUL;
		case "replace":
		case "set":
			return REPLACE;
		case "add":
			return ADD;
		case "mix":
		case "lerp":
			return MIX;
		default:
			return INVALID_VCOLOR_ARGS~;
	}
}

<*
 Parse a vertex-color jitter grouping name (ASCII case-insensitive): `island`, `face`, or `part`.

 @param name : "Grouping mode name"

 @return "Parsed `VColorGroupBy`"
 @return? INVALID_VCOLOR_ARGS
*>
fn VColorGroupBy? parse_vcolor_group_by(String name) => @pool()
{
	switch (name.to_lower_tcopy())
	{
		case "island": return ISLAND;
		case "face": return FACE;
		case "part": return PART;
		default: return INVALID_VCOLOR_ARGS~;
	}
}

<*
 Ensure `m` carries a valid `TINT`-mode per-vertex color buffer, filling `{ 1, 1, 1, 1 }` when absent
 or mismatched in length. Existing valid `vcolors` are kept and retagged as `TINT`.

 @param [&inout] m : "Target mesh"
*>
fn void ensure_tint_vcolors(PolyMesh* m)
{
	sz nv = m.verts.len();
	if (nv == 0)
	{
		m.vcolors.clear();
		m.vcolor_mode = TINT;
		return;
	}
	if (!m.has_vcolors())
	{
		m.vcolors.clear();
		m.vcolors.reserve(nv);
		Vec4f white = { 1.0f, 1.0f, 1.0f, 1.0f };
		for (sz i = 0; i < nv; i++) m.vcolors.push(white);
	}
	m.vcolor_mode = TINT;
}

fn bool vcolor_is_finite_vec4f(Vec4f c) @local @inline
{
	return math::is_finite(c.x) && math::is_finite(c.y) && math::is_finite(c.z) && math::is_finite(c.w);
}

fn Vec4f vcolor_srgb_to_linear(Vec4f srgb) @private @inline
{
	return {
		kmath::srgb_to_linear(srgb.x),
		kmath::srgb_to_linear(srgb.y),
		kmath::srgb_to_linear(srgb.z),
		math::clamp(srgb.w, 0.0f, 1.0f),
	};
}

fn double vcolor_axis_coord(Vec3d v, Axis axis) @local @inline
{
	switch (axis)
	{
		case X: return v.x;
		case Y: return v.y;
		case Z: return v.z;
	}
}

fn long vcolor_quantize_mm(double v) @local @inline
{
	if (!math::is_finite(v)) return 0;
	double scaled = math::round(v * 1000.0);
	if (scaled > 9e18) return (long)9e18;
	if (scaled < -9e18) return -(long)9e18;
	return (long)scaled;
}

fn double vcolor_hash_unit(ulong state, ulong stream_idx) @local @inline
{
	ulong h = kmath::splitmix64(state ^ kmath::splitmix64(stream_idx + 1));
	return (double)(h >> 11) * (1.0 / 9007199254740992.0);
}

fn Vec3d hsv_to_rgb_norm(double h, double s) @local
{
	double hf = (h - math::floor(h)) * 6.0;
	int sector = (int)math::floor(hf) % 6;
	double f = hf - math::floor(hf);
	double p = 1.0 - s;
	double q = 1.0 - s * f;
	double t = 1.0 - s * (1.0 - f);
	switch (sector)
	{
		case 0: return { 1.0, t, p };
		case 1: return { q, 1.0, p };
		case 2: return { p, 1.0, t };
		case 3: return { p, q, 1.0 };
		case 4: return { t, p, 1.0 };
		default: return { 1.0, p, q };
	}
}

fn Vec4f blend_tint_color(Vec4f dst, Vec4f lin_src, double strength, TintBlend blend) @private @inline
{
	Vec4f out;
	switch (blend)
	{
		case MUL:
			float t = (float)math::clamp(strength, 0.0, 1.0);
			out = {
				dst.x + (dst.x * lin_src.x - dst.x) * t,
				dst.y + (dst.y * lin_src.y - dst.y) * t,
				dst.z + (dst.z * lin_src.z - dst.z) * t,
				dst.w + (dst.w * lin_src.w - dst.w) * t,
			};
		case REPLACE:
		case MIX:
			float t = (float)math::clamp(strength, 0.0, 1.0);
			out = dst + (lin_src - dst) * t;
		case ADD:
			float sf = (float)strength;
			out = {
				dst.x + lin_src.x * sf,
				dst.y + lin_src.y * sf,
				dst.z + lin_src.z * sf,
				dst.w,
			};
	}
	return {
		math::clamp(out.x, 0.0f, 1.0f),
		math::clamp(out.y, 0.0f, 1.0f),
		math::clamp(out.z, 0.0f, 1.0f),
		math::clamp(out.w, 0.0f, 1.0f),
	};
}

fn bool resolve_vcolor_face_mask(
	PolyMesh* m,
	FaceSelector* sel,
	bool[] out_mask,
	bool* out_has_mask) @local
{
	if (sel == null || sel.kind == ALL)
	{
		*out_has_mask = false;
		return true;
	}
	List {sz} picked = select_faces(m, *sel, tmem);
	if (picked.len() == 0)
	{
		*out_has_mask = true;
		return false;
	}
	foreach (fi : picked) out_mask[fi] = true;
	*out_has_mask = true;
	return true;
}

fn bool[] mark_vcolor_active_verts(PolyMesh* m, bool has_mask, bool[] face_mask) @local
{
	if (!has_mask) return {};
	bool[] active = alloc::new_array(tmem, bool, m.verts.len());
	foreach (fi, f : m.faces)
	{
		if (!face_mask[fi]) continue;
		for (sz k = 0; k < f.count; k++) active[m.face_verts[f.start + k]] = true;
	}
	return active;
}

<*
 Duplicate shared vertices so per-vertex colors do not bleed across selection boundaries (or between
 individual selected faces when `per_face` is true), preserving `vcolors`, corner `uvs`, and edge creases.

 @param [&inout] m : "Target mesh"
 @param [in] face_mask : "Per-face selection mask (`len == m.faces.len()`)"
 @param per_face : "When true, isolate every selected face with unshared vertices; otherwise only split selected/unselected seams"
 @require face_mask.len == m.faces.len() : "Face mask length must match mesh face count"
*>
fn void split_face_seam_verts(PolyMesh* m, bool[] face_mask, bool per_face = false) => @pool()
{
	sz nv = m.verts.len();
	sz nf = m.faces.len();
	if (nv == 0 || nf == 0) return;

	bool has_vcolors = m.has_vcolors();
	bool has_vmasks = m.has_vmasks();
	bool has_skin = m.has_skin();
	bool has_creases = m.edge_creases.len() > 0;
	List {PendingCrease} new_creases;
	if (has_creases) new_creases.tinit(16);

	if (per_face)
	{
		// Mark vertices touched by unselected faces as already claimed so unselected faces keep original indices.
		bool[] claimed = alloc::new_array(tmem, bool, nv);
		foreach (fi, f : m.faces)
		{
			if (face_mask[fi]) continue;
			for (sz k = 0; k < f.count; k++) claimed[m.face_verts[f.start + k]] = true;
		}

		List {uint} orig_loop;
		if (has_creases) orig_loop.tinit(8);

		foreach (fi, f : m.faces)
		{
			if (!face_mask[fi]) continue;
			if (has_creases)
			{
				orig_loop.clear();
				for (sz k = 0; k < f.count; k++) orig_loop.push(m.face_verts[f.start + k]);
			}

			bool any_split = false;
			for (sz k = 0; k < f.count; k++)
			{
				sz slot = f.start + k;
				uint vi = m.face_verts[slot];
				if (!claimed[vi])
				{
					claimed[vi] = true;
					continue;
				}
				uint dup_vi = m.add_vert(m.verts[(sz)vi]);
				if (has_vcolors) m.vcolors.push(m.vcolors[(sz)vi]);
				if (has_vmasks) m.vmasks.push(m.vmasks[(sz)vi]);
				if (has_skin) m.skin.push(m.skin[(sz)vi]);
				m.face_verts[slot] = dup_vi;
				any_split = true;
			}

			if (has_creases && any_split)
			{
				for (sz k = 0; k < f.count; k++)
				{
					sz kn = (k + 1) % f.count;
					uint oa = orig_loop[k];
					uint ob = orig_loop[kn];
					uint na = m.face_verts[f.start + k];
					uint nb = m.face_verts[f.start + kn];
					if (na == oa && nb == ob) continue;
					double w = m.edge_crease(oa, ob);
					if (w > 0.0) new_creases.push({ .a = na, .b = nb, .weight = w });
				}
			}
		}

		foreach (pc : new_creases) m.set_edge_crease(pc.a, pc.b, pc.weight);
		return;
	}

	bool[] used_sel = alloc::new_array(tmem, bool, nv);
	bool[] used_unsel = alloc::new_array(tmem, bool, nv);
	foreach (fi, f : m.faces)
	{
		bool[] dst = face_mask[fi] ? used_sel : used_unsel;
		for (sz k = 0; k < f.count; k++) dst[m.face_verts[f.start + k]] = true;
	}

	int[] dup_map = alloc::new_array(tmem, int, nv);
	foreach (&slot : dup_map) *slot = -1;
	bool any_seam = false;
	for (sz vi = 0; vi < nv; vi++)
	{
		if (!used_sel[vi] || !used_unsel[vi]) continue;
		uint dup_vi = m.add_vert(m.verts[vi]);
		if (has_vcolors) m.vcolors.push(m.vcolors[vi]);
		if (has_vmasks) m.vmasks.push(m.vmasks[vi]);
		if (has_skin) m.skin.push(m.skin[vi]);
		dup_map[vi] = (int)dup_vi;
		any_seam = true;
	}
	if (!any_seam) return;

	foreach (fi, f : m.faces)
	{
		if (!face_mask[fi]) continue;
		if (has_creases)
		{
			for (sz k = 0; k < f.count; k++)
			{
				sz kn = (k + 1) % f.count;
				uint oa = m.face_verts[f.start + k];
				uint ob = m.face_verts[f.start + kn];
				if (dup_map[oa] < 0 && dup_map[ob] < 0) continue;
				double w = m.edge_crease(oa, ob);
				if (w > 0.0)
				{
					uint na = dup_map[oa] >= 0 ? (uint)dup_map[oa] : oa;
					uint nb = dup_map[ob] >= 0 ? (uint)dup_map[ob] : ob;
					new_creases.push({ .a = na, .b = nb, .weight = w });
				}
			}
		}
		for (sz k = 0; k < f.count; k++)
		{
			sz slot = f.start + k;
			uint vi = m.face_verts[slot];
			if (dup_map[vi] >= 0) m.face_verts[slot] = (uint)dup_map[vi];
		}
	}
	foreach (pc : new_creases) m.set_edge_crease(pc.a, pc.b, pc.weight);
}

<*
 Apply an sRGB tint color in linear space to `m`'s per-vertex color buffer (`TINT` mode).

 @param [&inout] m : "Target mesh"
 @param srgb_color : "Tint color in sRGB `[0, 1]` RGBA"
 @param strength : "Blend weight (`>= 0`, finite; clamped to `[0, 1]` for `MUL`/`REPLACE`/`MIX`)"
 @param blend : "Blend operator"
 @param sharp : "Split shared vertices along the selection boundary when `sel` is non-trivial"
 @param [in] sel : "Optional face selector limiting tinted vertices (`null` = all faces)"

 @return? INVALID_VCOLOR_ARGS
*>
fn void? op_tint(
	PolyMesh* m,
	Vec4f srgb_color,
	double strength = 1.0,
	TintBlend blend = MUL,
	bool sharp = true,
	FaceSelector* sel = null) => @pool()
{
	if (!math::is_finite(strength) || strength < 0.0 || !vcolor_is_finite_vec4f(srgb_color))
	{
		return INVALID_VCOLOR_ARGS~;
	}
	if (m.is_empty()) return;

	bool[] face_mask = alloc::new_array(tmem, bool, m.faces.len());
	bool has_mask;
	if (!resolve_vcolor_face_mask(m, sel, face_mask, &has_mask)) return;

	ensure_tint_vcolors(m);
	if (sharp && has_mask) split_face_seam_verts(m, face_mask, per_face: false);

	bool[] active = mark_vcolor_active_verts(m, has_mask, face_mask);
	Vec4f lin = vcolor_srgb_to_linear(srgb_color);
	sz nv = m.verts.len();
	for (sz vi = 0; vi < nv; vi++)
	{
		if (has_mask && !active[vi]) continue;
		m.vcolors[vi] = blend_tint_color(m.vcolors[vi], lin, strength, blend);
	}
}

fn void apply_vcolor_jitter_group(
	PolyMesh* m,
	sz[] group_faces,
	double val,
	double hue,
	double sat,
	uint seed,
	Vec3d* seed_centroid_override,
	sz[] vert_stamp,
	sz centroid_stamp,
	sz apply_stamp,
	HashMap {ulong, uint}* key_counts) @local
{
	Vec3d pos_sum = { 0.0, 0.0, 0.0 };
	sz unique_verts = 0;
	sz vert_count = m.verts.len();

	foreach (fi : group_faces)
	{
		Face f = m.faces[fi];
		for (sz ci = 0; ci < f.count; ci++)
		{
			uint vi = m.face_verts[f.start + ci];
			if ((sz)vi < vert_count && vert_stamp[vi] != centroid_stamp)
			{
				vert_stamp[vi] = centroid_stamp;
				pos_sum += m.verts[(sz)vi];
				unique_verts++;
			}
		}
	}
	if (unique_verts == 0) return;

	Vec3d centroid = seed_centroid_override != null
		? *seed_centroid_override
		: pos_sum / (double)unique_verts;

	ulong key = kmath::splitmix64((ulong)vcolor_quantize_mm(centroid.x));
	key = kmath::splitmix64(key ^ (ulong)vcolor_quantize_mm(centroid.y));
	key = kmath::splitmix64(key ^ (ulong)vcolor_quantize_mm(centroid.z));
	key = kmath::splitmix64(key ^ (ulong)unique_verts);
	key = kmath::splitmix64(key ^ (ulong)group_faces.len);

	uint dup_idx = (*key_counts)[key] ?? 0;
	(*key_counts)[key] = dup_idx + 1;

	ulong seed_mix = kmath::splitmix64(((ulong)seed << 32) | (ulong)dup_idx);
	ulong rng_state = kmath::splitmix64(key ^ seed_mix);

	// Keep sRGB multipliers in (0, 1] so glTF COLOR_0 never clamps bright pieces to flat white.
	double r_val = vcolor_hash_unit(rng_state, 0);
	double v_srgb = math::clamp(1.0 - r_val * val, 0.05, 1.0);
	Vec3d rgb_srgb = { v_srgb, v_srgb, v_srgb };
	if (hue > 0.0 || sat > 0.0)
	{
		double r_hue = vcolor_hash_unit(rng_state, 1);
		double r_sat = vcolor_hash_unit(rng_state, 2);
		double h;
		if (hue >= 0.5)
		{
			h = r_hue;
		}
		else if (hue > 0.0)
		{
			// Center subtle hue offsets around warm amber so low values stay natural on wood/stone.
			double centered = 0.08 + (r_hue - 0.5) * 2.0 * hue;
			h = centered - math::floor(centered);
		}
		else
		{
			h = r_hue < 0.5 ? 0.08 : 0.58;
		}
		double eff_sat = sat > 0.0 ? sat : math::min(hue * 0.5, 1.0);
		double s = math::clamp(r_sat * eff_sat, 0.0, 1.0);
		Vec3d chroma = hsv_to_rgb_norm(h, s);
		rgb_srgb = {
			math::clamp(chroma.x * v_srgb, 0.02, 1.0),
			math::clamp(chroma.y * v_srgb, 0.02, 1.0),
			math::clamp(chroma.z * v_srgb, 0.02, 1.0),
		};
	}

	float mr = kmath::srgb_to_linear((float)rgb_srgb.x);
	float mg = kmath::srgb_to_linear((float)rgb_srgb.y);
	float mb = kmath::srgb_to_linear((float)rgb_srgb.z);

	foreach (fi : group_faces)
	{
		Face f = m.faces[fi];
		for (sz ci = 0; ci < f.count; ci++)
		{
			uint vi = m.face_verts[f.start + ci];
			if ((sz)vi >= vert_count || vert_stamp[vi] == apply_stamp) continue;
			vert_stamp[vi] = apply_stamp;
			Vec4f c = m.vcolors[(sz)vi];
			c.x = math::clamp(c.x * mr, 0.0f, 1.0f);
			c.y = math::clamp(c.y * mg, 0.0f, 1.0f);
			c.z = math::clamp(c.z * mb, 0.0f, 1.0f);
			m.vcolors[(sz)vi] = c;
		}
	}
}

<*
 Deterministically darken and/or hue-shift per-island, per-face, or whole-part vertex colors in
 `TINT` mode using quantized 3D centroids, topology counts, and `seed`.

 @param [&inout] m : "Target mesh"
 @param val : "Value darkening variation range in `[0, 1)`"
 @param hue : "Hue variation range in `[0, 1]`"
 @param sat : "Saturation variation range in `[0, 1]`"
 @param seed : "Deterministic RNG seed"
 @param by : "Grouping unit (`ISLAND`, `FACE`, or `PART`)"
 @param sharp : "Split shared vertices along group/selection boundaries to prevent color bleeding"
 @param [in] sel : "Optional face selector limiting affected faces (`null` = all faces)"
 @param [in] seed_centroid_override : "Optional override centroid used for `PART` hashing (e.g. group member center)"

 @return? INVALID_VCOLOR_ARGS
*>
fn void? op_vcolor_jitter(
	PolyMesh* m,
	double val = 0.12,
	double hue = 0.0,
	double sat = 0.0,
	uint seed = 0,
	VColorGroupBy by = ISLAND,
	bool sharp = true,
	FaceSelector* sel = null,
	Vec3d* seed_centroid_override = null) => @pool()
{
	if (!math::is_finite(val) || val < 0.0 || val >= 1.0) return INVALID_VCOLOR_ARGS~;
	if (!math::is_finite(hue) || hue < 0.0 || hue > 1.0) return INVALID_VCOLOR_ARGS~;
	if (!math::is_finite(sat) || sat < 0.0 || sat > 1.0) return INVALID_VCOLOR_ARGS~;
	if (seed_centroid_override != null && !kmath::is_finite_vec3d(*seed_centroid_override))
	{
		return INVALID_VCOLOR_ARGS~;
	}
	if (m.is_empty()) return;

	sz nf = m.faces.len();
	bool[] face_mask = alloc::new_array(tmem, bool, nf);
	bool has_mask;
	if (!resolve_vcolor_face_mask(m, sel, face_mask, &has_mask)) return;

	ensure_tint_vcolors(m);
	if (val == 0.0 && hue == 0.0 && sat == 0.0) return;

	if (sharp)
	{
		switch (by)
		{
			case FACE:
				if (!has_mask)
				{
					foreach (&flag : face_mask) *flag = true;
				}
				split_face_seam_verts(m, face_mask, per_face: true);
			case ISLAND:
			case PART:
				if (has_mask) split_face_seam_verts(m, face_mask, per_face: false);
		}
	}

	sz nv = m.verts.len();
	sz[] vert_stamp = alloc::new_array(tmem, sz, nv);
	sz next_stamp = 1;
	HashMap {ulong, uint} key_counts;
	key_counts.tinit(64);

	switch (by)
	{
		case PART:
			List {sz} faces;
			faces.tinit(nf);
			for (sz fi = 0; fi < nf; fi++)
			{
				if (has_mask && !face_mask[fi]) continue;
				faces.push(fi);
			}
			apply_vcolor_jitter_group(
				m, faces.array_view(), val, hue, sat, seed, seed_centroid_override,
				vert_stamp, next_stamp, next_stamp + 1, &key_counts);

		case FACE:
			for (sz fi = 0; fi < nf; fi++)
			{
				if (has_mask && !face_mask[fi]) continue;
				sz[1] single = { fi };
				apply_vcolor_jitter_group(
					m, single[..], val, hue, sat, seed, null,
					vert_stamp, next_stamp, next_stamp + 1, &key_counts);
				next_stamp += 2;
			}

		case ISLAND:
			sz[] vert_face_head = alloc::new_array(tmem, sz, nv);
			foreach (&h : vert_face_head) *h = -1;
			sz[] corner_next = alloc::new_array(tmem, sz, m.face_verts.len());
			sz[] corner_face = alloc::new_array(tmem, sz, m.face_verts.len());
			for (sz fi = 0; fi < nf; fi++)
			{
				if (has_mask && !face_mask[fi]) continue;
				Face f = m.faces[fi];
				for (sz k = 0; k < f.count; k++)
				{
					sz slot = f.start + k;
					uint vi = m.face_verts[slot];
					corner_next[slot] = vert_face_head[vi];
					corner_face[slot] = fi;
					vert_face_head[vi] = slot;
				}
			}

			bool[] visited = alloc::new_array(tmem, bool, nf);
			List {sz} island;
			island.tinit(64);
			for (sz start_fi = 0; start_fi < nf; start_fi++)
			{
				if ((has_mask && !face_mask[start_fi]) || visited[start_fi]) continue;
				island.clear();
				visited[start_fi] = true;
				island.push(start_fi);
				for (sz qh = 0; qh < island.len(); qh++)
				{
					Face f = m.faces[island[qh]];
					for (sz k = 0; k < f.count; k++)
					{
						uint vi = m.face_verts[f.start + k];
						for (sz cur = vert_face_head[vi]; cur >= 0; cur = corner_next[cur])
						{
							sz adj_fi = corner_face[cur];
							if (visited[adj_fi]) continue;
							visited[adj_fi] = true;
							island.push(adj_fi);
						}
					}
				}
				apply_vcolor_jitter_group(
					m, island.array_view(), val, hue, sat, seed, null,
					vert_stamp, next_stamp, next_stamp + 1, &key_counts);
				next_stamp += 2;
			}
	}
}

<*
 Multiply `m`'s per-vertex colors (`TINT` mode) by baked 2-ring concavity ambient occlusion.

 @param [&inout] m : "Target mesh"
 @param strength : "Darkening multiplier (`>= 0`, finite)"
 @param radius : "Occlusion falloff radius in meters (`> 0`, finite)"
 @param blur : "Laplacian smoothing passes (`>= 0`; clamped internally to `0..8`)"
 @param [in] sel : "Optional face selector limiting darkened vertices (`null` = all faces)"

 @return? INVALID_VCOLOR_ARGS
*>
fn void? op_vcolor_ao(
	PolyMesh* m,
	double strength = 0.45,
	double radius = 0.35,
	int blur = 1,
	FaceSelector* sel = null) => @pool()
{
	if (!math::is_finite(strength) || strength < 0.0 || !math::is_finite(radius) || radius <= 0.0 || blur < 0)
	{
		return INVALID_VCOLOR_ARGS~;
	}
	if (m.is_empty()) return;

	bool[] face_mask = alloc::new_array(tmem, bool, m.faces.len());
	bool has_mask;
	if (!resolve_vcolor_face_mask(m, sel, face_mask, &has_mask)) return;

	ensure_tint_vcolors(m);
	sz nv = m.verts.len();
	double[] ao = alloc::new_array(tmem, double, nv);
	compute_vertex_ao(m, radius, blur, ao);

	bool[] active = mark_vcolor_active_verts(m, has_mask, face_mask);
	for (sz vi = 0; vi < nv; vi++)
	{
		if (has_mask && !active[vi]) continue;
		float factor = (float)math::clamp(1.0 - ao[vi] * strength, 0.05, 1.0);
		Vec4f c = m.vcolors[vi];
		c.x = math::clamp(c.x * factor, 0.0f, 1.0f);
		c.y = math::clamp(c.y * factor, 0.0f, 1.0f);
		c.z = math::clamp(c.z * factor, 0.0f, 1.0f);
		m.vcolors[vi] = c;
	}
}

<*
 Apply an axis-aligned sRGB gradient in linear space across `m`'s per-vertex colors (`TINT` mode).

 @param [&inout] m : "Target mesh"
 @param from_srgb : "Start color in sRGB `[0, 1]` RGBA"
 @param to_srgb : "End color in sRGB `[0, 1]` RGBA"
 @param axis : "Gradient axis in native Y-up coordinates"
 @param lo : "Smoothstep start edge along normalized `[0, 1]` axis span"
 @param hi : "Smoothstep end edge along normalized `[0, 1]` axis span (may be `< lo` to invert)"
 @param strength : "Blend weight (`>= 0`, finite)"
 @param blend : "Blend operator"
 @param [in] sel : "Optional face selector limiting tinted vertices (`null` = all faces)"
 @param [in] world_min : "Optional shared minimum bound for cross-part gradients"
 @param [in] world_max : "Optional shared maximum bound for cross-part gradients"
 @param [in] pos_xform : "Optional transform applied to vertex positions when sampling the axis coordinate"

 @return? INVALID_VCOLOR_ARGS
*>
fn void? op_vcolor_grad(
	PolyMesh* m,
	Vec4f from_srgb,
	Vec4f to_srgb,
	Axis axis = Y,
	double lo = 0.0,
	double hi = 1.0,
	double strength = 1.0,
	TintBlend blend = MUL,
	FaceSelector* sel = null,
	Vec3d* world_min = null,
	Vec3d* world_max = null,
	Mat4d* pos_xform = null) => @pool()
{
	if (!math::is_finite(strength) || strength < 0.0
		|| !math::is_finite(lo) || !math::is_finite(hi)
		|| !vcolor_is_finite_vec4f(from_srgb) || !vcolor_is_finite_vec4f(to_srgb))
	{
		return INVALID_VCOLOR_ARGS~;
	}
	if ((world_min != null && !kmath::is_finite_vec3d(*world_min))
		|| (world_max != null && !kmath::is_finite_vec3d(*world_max)))
	{
		return INVALID_VCOLOR_ARGS~;
	}
	if (m.is_empty()) return;

	bool[] face_mask = alloc::new_array(tmem, bool, m.faces.len());
	bool has_mask;
	if (!resolve_vcolor_face_mask(m, sel, face_mask, &has_mask)) return;

	ensure_tint_vcolors(m);
	bool[] active = mark_vcolor_active_verts(m, has_mask, face_mask);
	sz nv = m.verts.len();

	double min_c = 0.0;
	double max_c = 0.0;
	if (world_min != null && world_max != null)
	{
		min_c = vcolor_axis_coord(*world_min, axis);
		max_c = vcolor_axis_coord(*world_max, axis);
	}
	else
	{
		bool have_bound = false;
		for (sz vi = 0; vi < nv; vi++)
		{
			if (has_mask && !active[vi]) continue;
			Vec3d p = pos_xform != null ? pos_xform.mul_point(m.verts[vi]) : m.verts[vi];
			double c = vcolor_axis_coord(p, axis);
			if (!have_bound)
			{
				min_c = c;
				max_c = c;
				have_bound = true;
			}
			else
			{
				if (c < min_c) min_c = c;
				if (c > max_c) max_c = c;
			}
		}
		if (!have_bound) return;
	}

	double span = max_c - min_c;
	Vec4f from_lin = vcolor_srgb_to_linear(from_srgb);
	Vec4f to_lin = vcolor_srgb_to_linear(to_srgb);
	for (sz vi = 0; vi < nv; vi++)
	{
		if (has_mask && !active[vi]) continue;
		Vec3d p = pos_xform != null ? pos_xform.mul_point(m.verts[vi]) : m.verts[vi];
		double t_raw = span > 1e-12 ? math::clamp((vcolor_axis_coord(p, axis) - min_c) / span, 0.0, 1.0) : 0.5;
		float tf = (float)kmath::smoothstep_d(lo, hi, t_raw);
		Vec4f grad_lin = from_lin + (to_lin - from_lin) * tf;
		m.vcolors[vi] = blend_tint_color(m.vcolors[vi], grad_lin, strength, blend);
	}
}
