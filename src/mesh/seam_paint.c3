<*
 Adaptive conformal seam subdivision, contact/sky vertex-color blending, and
 scene/group/mesh orchestration for Phase 1 of kiln's offline SoftSeam pipeline.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Active rule variant supported by `apply_seams`. *>
enum SeamRuleKind : char
{
	BLEND,
	SHADE,
	DRIFT,
	CAP,
	CONFORM,
	LITTER,
	JOIN,
}

<* Target vertex-color stream for `BLEND` seam rules (`AUTO` writes `COLOR_1` when `COLOR_0` carries `TINT`). *>
enum SeamMaskAttr : char
{
	AUTO,
	COLOR_0,
	COLOR_1,
}

<* Declarative rule controlling contact/sky blending or darkening along mesh seams. *>
struct SeamRule
{
	SeamRuleKind kind;     // BLEND (MASK vcolor channel) or SHADE (TINT albedo darkening)
	String target_tag;     // receiver tag pattern (`""` or `"*"` matches all)
	String other_tag;      // neighbor tag pattern (`""` or `"*"` matches any other)
	bool both_sides;       // also apply with swapped `(other_tag, target_tag)` when true
	double reach;          // base reach distance in meters
	double climb;          // vertical/distance extension fraction for blending `[0, 1]`
	double angle_scale;    // contact-angle widening factor
	double lee;            // wind lee-side reach multiplier
	double windward;       // windward reach multiplier
	double overhang;       // underside overhang multiplier
	double noise_amp;      // 3D fBM breakup amplitude `[0, 1]`
	double noise_freq;     // world-space noise frequency
	uint seed;             // deterministic noise seed
	double strength;       // overall weight multiplier (`>= 0`)
	double wet;            // damp band boost `[0, 1]`
	double shade;          // darkening strength for `SHADE` `[0, 1]`
	double min_up;         // `<= -1.5` disables upward-only cover mode; otherwise `[-1, 1]`
	double shelter;        // sky-occlusion shelter preference `[0, 1]`
	VColorChannel channel; // target channel for `BLEND`
	VColorBlend blend;     // blend mode for `BLEND`
	SeamMaskAttr mask_attr; // target vertex-color attribute for `BLEND` (`AUTO`, `COLOR_0`, or `COLOR_1`)
	Vec4f color;           // display sRGB color for `SHADE`
	double edge_len;       // local subdivision target edge length in meters (`<= 0` skips subdiv)
	sz max_tris;           // per-mesh face cap for local subdivision
	int blur;              // Laplacian smoothing passes (`0..8`)
	double height;         // bank height in meters for `DRIFT` / `CONFORM`
	double round;          // concave fillet (`1`) vs flat chamfer (`0`) for `DRIFT`
	double tuck;           // tuck-in depth in meters beneath host surfaces for `DRIFT` / `CAP`
	int profile_segs;      // fillet curve segments `1..12` for `DRIFT`
	double thick;          // max cushion thickness in meters for `CAP`
	double clump;          // macro clump wavelength in meters for `CAP`
	double fray;           // ragged edge breakup `[0, 1]` for `CAP`
	double threshold;      // climate iso-threshold `[0, 1]` for `CAP`
	double foot;           // ground/neighbor contact boost `[0, 1]` for `CAP`
	double scour;          // windward scour hollow depth fraction `[0, 1]` for `CONFORM`
	double tail;           // leeward tail reach multiplier for `CONFORM`
	MatId material;        // glTF material slot assigned to generated `DRIFT` / `CAP` meshes
	String deposit_tag;    // optional semantic tag assigned to generated `DRIFT` / `CAP` meshes
	String deposit_name;   // optional base name for generated deposit part or group child
	ProtoId[] litter_protos; // borrowed slice of prototype IDs for `LITTER`
	double density;        // items per linear meter of seam contour for `LITTER`
	double min_dist;       // Poisson minimum spacing in meters for `LITTER`
	double lean;           // wall-lean tilt strength for items close to vertical walls
	double lee_bias;       // wind lee-side density preference `[0, 1]` for `LITTER`
	double patch;          // 3D fBM clumping strength `[0, 1]` for `LITTER`
	double scale_min;      // minimum uniform scale factor for `LITTER`
	double scale_max;      // maximum uniform scale factor for `LITTER`
	double lift;           // subtle vertical lift in meters for nearest items
	sz max_count;          // safety instance cap per `LITTER` rule
	double join_k;         // smooth-union / chamfer blend radius in meters for `JOIN`
	int join_res;          // voxel grid resolution along longest axis for `JOIN`
	double join_voxel_size;// explicit voxel size in meters for `JOIN` (`<= 0` uses `join_res`)
	int join_smooth_iters; // post-extraction Taubin smooth passes for `JOIN`
	bool join_paint_seam;  // when true, paint a join-collar mask into `channel` / `mask_attr` for `JOIN`
}

<* Spatial scope, wind vector, and ordered rule list passed to `apply_seams`. *>
struct SeamApplyOpts
{
	SeamArea area;
	Vec3d wind;
	SeamRule[] rules;
}

<* Summary counts emitted by `apply_seams`. *>
struct SeamApplyStats
{
	sz meshes_touched;
	sz tris_added;
	sz verts_painted;
	sz deposits_created;
	sz verts_conformed;
	sz instances_placed;
	sz meshes_joined;
}

<*
 Construct a default `BLEND` seam rule targeting `MASK` vertex-color channel `R`.

 @return "Default `SeamRule` with `kind == BLEND`"
*>
fn SeamRule default_seam_blend_rule()
{
	return {
		.kind = BLEND,
		.reach = 0.28,
		.climb = 0.50,
		.angle_scale = 1.5,
		.lee = 1.0,
		.windward = 1.0,
		.overhang = 0.40,
		.noise_amp = 0.35,
		.noise_freq = 3.5,
		.seed = 0,
		.strength = 1.0,
		.wet = 0.0,
		.shade = 0.45,
		.min_up = -2.0,
		.shelter = 0.0,
		.channel = R,
		.blend = MAX,
		.color = { 0.15f, 0.12f, 0.10f, 1.0f },
		.edge_len = 0.08,
		.max_tris = SEAM_DEFAULT_MAX_SUBDIV_TRIS,
		.blur = 1,
		.height = 0.12,
		.round = 0.9,
		.tuck = 0.003,
		.profile_segs = 4,
		.thick = 0.032,
		.clump = 0.09,
		.fray = 0.35,
		.threshold = 0.45,
		.foot = 0.25,
		.scour = 0.12,
		.tail = 1.5,
		.density = 12.0,
		.min_dist = 0.08,
		.lean = 0.4,
		.lee_bias = 0.6,
		.patch = 0.5,
		.scale_min = 0.75,
		.scale_max = 1.25,
		.lift = 0.008,
		.max_count = 2048,
	};
}

<*
 Construct a default `SHADE` seam rule multiplying dark contact tint into `TINT` vertex colors.

 @return "Default `SeamRule` with `kind == SHADE`"
*>
fn SeamRule default_seam_shade_rule()
{
	SeamRule r = default_seam_blend_rule();
	r.kind = SHADE;
	r.shade = 0.45;
	r.color = { 0.15f, 0.12f, 0.10f, 1.0f };
	return r;
}

<*
 Construct a default `DRIFT` seam rule sweeping a 3D fillet/chamfer bank along contact contours.

 @return "Default `SeamRule` with `kind == DRIFT`"
*>
fn SeamRule default_seam_drift_rule()
{
	SeamRule r = default_seam_blend_rule();
	r.kind = DRIFT;
	r.reach = 0.35;
	r.climb = 0.0;
	r.height = 0.12;
	r.round = 0.9;
	r.tuck = 0.003;
	r.profile_segs = 4;
	r.lee = 1.5;
	r.windward = 0.5;
	r.overhang = 0.35;
	r.noise_amp = 0.40;
	r.noise_freq = 2.8;
	r.edge_len = 0.12;
	r.max_tris = SEAM_DEFAULT_MAX_SUBDIV_TRIS;
	return r;
}

<*
 Construct a default `CAP` seam rule building 3D moss/snow cushions on sky-exposed upward faces.

 @return "Default `SeamRule` with `kind == CAP`"
*>
fn SeamRule default_seam_cap_rule()
{
	SeamRule r = default_seam_blend_rule();
	r.kind = CAP;
	r.min_up = 0.55;
	r.shelter = 0.55;
	r.foot = 0.25;
	r.thick = 0.032;
	r.clump = 0.09;
	r.fray = 0.35;
	r.threshold = 0.45;
	r.tuck = 0.003;
	r.reach = 0.30;
	r.climb = 0.0;
	r.noise_freq = 3.0;
	r.edge_len = 0.0;
	r.max_tris = SEAM_DEFAULT_MAX_SUBDIV_TRIS;
	return r;
}

<*
 Construct a default `CONFORM` seam rule pulling ground vertices toward contacting bases.

 @return "Default `SeamRule` with `kind == CONFORM`"
*>
fn SeamRule default_seam_conform_rule()
{
	SeamRule r = default_seam_blend_rule();
	r.kind = CONFORM;
	r.reach = 0.45;
	r.climb = 0.0;
	r.height = 0.08;
	r.scour = 0.12;
	r.tail = 1.5;
	r.noise_amp = 0.30;
	r.noise_freq = 2.5;
	r.edge_len = 0.15;
	r.max_tris = SEAM_DEFAULT_MAX_SUBDIV_TRIS;
	r.blur = 1;
	return r;
}

<*
 Construct a default `LITTER` seam rule scattering pebbles/tufts along contact contours.

 @return "Default `SeamRule` with `kind == LITTER`"
*>
fn SeamRule default_seam_litter_rule()
{
	SeamRule r = default_seam_blend_rule();
	r.kind = LITTER;
	r.reach = 0.38;
	r.climb = 0.0;
	r.min_up = 0.45;
	r.density = 12.0;
	r.min_dist = 0.08;
	r.lean = 0.4;
	r.lee_bias = 0.6;
	r.patch = 0.5;
	r.scale_min = 0.75;
	r.scale_max = 1.25;
	r.lift = 0.008;
	r.noise_freq = 2.2;
	r.max_count = 2048;
	return r;
}

<*
 Construct a default `JOIN` seam rule welding overlapping solid outcrops with quadratic smooth union.

 @return "Default `SeamRule` with `kind == JOIN`"
*>
fn SeamRule default_seam_join_rule()
{
	SeamRule r = default_seam_blend_rule();
	r.kind = JOIN;
	r.join_k = 0.12;
	r.round = 1.0;
	r.join_res = 48;
	r.join_voxel_size = 0.0;
	r.join_smooth_iters = 2;
	r.max_tris = SEAM_DEFAULT_MAX_SUBDIV_TRIS;
	return r;
}

fn SkinInfluence lerp_skin_influence(SkinInfluence a, SkinInfluence b) @local
{
	ushort[8] joints;
	float[8] weights;
	sz count = 0;

	for (sz s = 0; s < 4; s++)
	{
		float wa = a.weights[s] * 0.5f;
		if (wa > 0.0f)
		{
			joints[count] = a.joints[s];
			weights[count] = wa;
			count++;
		}
	}
	for (sz s = 0; s < 4; s++)
	{
		float wb = b.weights[s] * 0.5f;
		if (wb <= 0.0f) continue;
		bool merged = false;
		for (sz k = 0; k < count; k++)
		{
			if (joints[k] == b.joints[s])
			{
				weights[k] += wb;
				merged = true;
				break;
			}
		}
		if (!merged)
		{
			joints[count] = b.joints[s];
			weights[count] = wb;
			count++;
		}
	}

	// Keep the 4 heaviest bone influences so the output stays glTF JOINTS_0/WEIGHTS_0 compliant.
	for (sz i = 0; i < count; i++)
	{
		for (sz j = i + 1; j < count; j++)
		{
			if (weights[j] > weights[i])
			{
				float tw = weights[i];
				weights[i] = weights[j];
				weights[j] = tw;
				ushort tj = joints[i];
				joints[i] = joints[j];
				joints[j] = tj;
			}
		}
	}

	SkinInfluence out;
	sz keep = count < 4 ? count : 4;
	for (sz k = 0; k < keep; k++)
	{
		out.joints[k] = joints[k];
		out.weights[k] = weights[k];
	}
	out.normalize();
	return out;
}

fn uint ensure_edge_midpoint(
	PolyMesh* m,
	List {Vec3d}* wverts,
	HashMap {ulong, uint}* split_mid,
	uint a,
	uint b,
	bool has_vc,
	bool has_vm,
	bool has_skin) @local
{
	ulong key = undirected_edge_key(a, b);
	if (try mid = (*split_mid)[key]) return mid;

	uint mid = (uint)m.verts.len();
	m.verts.push((m.verts[(sz)a] + m.verts[(sz)b]) * 0.5);
	wverts.push(((*wverts)[(sz)a] + (*wverts)[(sz)b]) * 0.5);
	if (has_vc)
	{
		m.vcolors.push((m.vcolors[(sz)a] + m.vcolors[(sz)b]) * 0.5f);
	}
	if (has_vm)
	{
		m.vmasks.push((m.vmasks[(sz)a] + m.vmasks[(sz)b]) * 0.5f);
	}
	if (has_skin)
	{
		m.skin.push(lerp_skin_influence(m.skin[(sz)a], m.skin[(sz)b]));
	}
	if (try cw = m.edge_creases[key])
	{
		m.edge_creases.remove(key);
		m.edge_creases[undirected_edge_key(a, mid)] = cw;
		m.edge_creases[undirected_edge_key(mid, b)] = cw;
	}
	(*split_mid)[key] = mid;
	return mid;
}

fn void emit_subdiv_face(
	Face src_face,
	bool is_active,
	uint[] v_ids,
	Vec2f[] uv_ids,
	bool has_uvs,
	List {Face}* new_faces,
	List {uint}* new_fv,
	List {Vec2f}* new_uvs,
	List {bool}* new_mask) @local
{
	Face f = src_face;
	f.start = new_fv.len();
	f.count = v_ids.len;
	foreach (vi : v_ids) new_fv.push(vi);
	if (has_uvs)
	{
		foreach (uv : uv_ids) new_uvs.push(uv);
	}
	new_faces.push(f);
	new_mask.push(is_active);
}

fn bool face_is_near_seam(
	Vec3d[] wverts,
	uint[] loop,
	SceneContactField* field,
	int exclude_mesh_id,
	String other_tag,
	String exclude_tag,
	SeamArea area,
	double reach) @local
{
	Aabb3d fbb;
	Vec3d cent = { 0, 0, 0 };
	foreach (vi : loop)
	{
		Vec3d p = wverts[(sz)vi];
		fbb.expand(p);
		cent += p;
	}
	if (!area.overlaps_aabb(fbb, reach)) return false;
	if (field == null || field.tris.len() == 0) return true;

	double query_r = reach * 1.25;
	cent /= (double)loop.len;
	if (field.nearest_other(cent, exclude_mesh_id, other_tag, query_r, exclude_tag).hit) return true;

	foreach (vi : loop)
	{
		if (field.nearest_other(wverts[(sz)vi], exclude_mesh_id, other_tag, query_r, exclude_tag).hit) return true;
	}
	for (sz k = 0; k < loop.len; k++)
	{
		Vec3d a = wverts[(sz)loop[k]];
		Vec3d b = wverts[(sz)loop[(k + 1) % loop.len]];
		Vec3d d = b - a;
		double elen = math::sqrt(d.dot(d));
		if (elen <= 1e-9) continue;
		int samples = elen > reach * 1.5 ? 3 : 1;
		for (int s = 1; s <= samples; s++)
		{
			double t = (double)s / (double)(samples + 1);
			if (field.nearest_other(a + d * t, exclude_mesh_id, other_tag, query_r, exclude_tag).hit) return true;
		}
	}
	return false;
}

<*
 Conformally bisect edges of faces inside `area` and within `reach` of a contact neighbor
 until edges reach `target_edge` or `max_tris` is hit. Preserves UVs, tags, materials, creases,
 vertex colors, and skin weights with zero T-junctions.

 @param [&inout] m : "Mesh to refine in place"
 @param world_xform : "Mesh-to-world transform matching `field`"
 @param [in] field : "Optional built contact field limiting refinement to seam bands"
 @param exclude_mesh_id : "Mesh id excluded when querying `field` (`-1` uses `exclude_tag`)"
 @param other_tag : "Neighbor tag pattern filter (empty or '*' matches all)"
 @param exclude_tag : "Optional tag skipped when querying single-mesh multi-tag contacts"
 @param area : "Spatial volume scoping refinement"
 @param reach : "Seam proximity band in meters"
 @param target_edge : "Desired maximum edge length in meters inside active band"
 @param max_tris : "Safety face/triangle cap per mesh (`0` uses `SEAM_DEFAULT_MAX_SUBDIV_TRIS`)"
 @param [in] face_mask : "Optional per-face mask (`len == m.faces.len()`)"

 @return "Net faces added by subdivision"
*>
fn sz op_seam_subdivide(
	PolyMesh* m,
	Mat4d world_xform,
	SceneContactField* field,
	int exclude_mesh_id,
	String other_tag,
	String exclude_tag,
	SeamArea area,
	double reach,
	double target_edge,
	sz max_tris = SEAM_DEFAULT_MAX_SUBDIV_TRIS,
	bool[] face_mask = {}) => @pool()
{
	if (m == null || m.is_empty()) return 0;
	double min_e = math::max(target_edge, SEAM_MIN_EDGE_FLOOR);
	double min_e_sq = min_e * min_e;
	sz cap = max_tris == 0 ? SEAM_DEFAULT_MAX_SUBDIV_TRIS : max_tris;
	double band = math::max(reach, 0.0);
	bool has_xform = !world_xform.is_identity();
	bool has_uvs = m.has_uvs();
	bool has_vc = m.has_vcolors();
	bool has_vm = m.has_vmasks();
	bool has_skin = m.has_skin();

	sz start_faces = m.faces.len();
	bool[] cur_mask = alloc::new_array(tmem, bool, start_faces);
	bool use_mask = face_mask.len == start_faces;
	for (sz i = 0; i < start_faces; i++) cur_mask[i] = use_mask ? face_mask[i] : true;

	for (int pass = 0; pass < 8; pass++)
	{
		if (m.faces.len() >= cap) break;
		sz nv = m.verts.len();
		List {Vec3d} wverts;
		wverts.tinit(nv + 64);
		for (sz i = 0; i < nv; i++)
		{
			wverts.push(has_xform ? world_xform.mul_point(m.verts[i]) : m.verts[i]);
		}

		sz nf = m.faces.len();
		bool[] active = alloc::new_array(tmem, bool, nf);
		HashMap {ulong, uint} split_mid;
		split_mid.tinit(128);
		sz est_faces = nf;

		for (sz fi = 0; fi < nf; fi++)
		{
			if (!cur_mask[fi]) continue;
			uint[] loop = m.face_indices(fi);
			if (loop.len < 3) continue;
			if (!face_is_near_seam(wverts.array_view(), loop, field, exclude_mesh_id, other_tag, exclude_tag, area, band)) continue;

			bool face_splits = false;
			for (sz k = 0; k < loop.len; k++)
			{
				uint a = loop[k];
				uint b = loop[(k + 1) % loop.len];
				Vec3d d = wverts[(sz)b] - wverts[(sz)a];
				if (d.dot(d) <= min_e_sq) continue;
				face_splits = true;
				if (est_faces >= cap) break;
				ulong key = undirected_edge_key(a, b);
				if (!split_mid.has_key(key))
				{
					(void)ensure_edge_midpoint(m, &wverts, &split_mid, a, b, has_vc, has_vm, has_skin);
					est_faces += 1;
				}
			}
			if (face_splits) active[fi] = true;
			if (est_faces >= cap) break;
		}
		if (split_mid.len() == 0) break;

		List {Face} new_faces;
		new_faces.init(m.allocator, nf + split_mid.len() * 2);
		List {uint} new_fv;
		new_fv.init(m.allocator, m.face_verts.len() + split_mid.len() * 6);
		List {Vec2f} new_uvs;
		new_uvs.init(m.allocator, has_uvs ? m.uvs.len() + split_mid.len() * 6 : 0);
		List {bool} next_mask;
		next_mask.tinit(nf + split_mid.len() * 2);

		for (sz fi = 0; fi < nf; fi++)
		{
			Face f = m.faces[fi];
			uint[] loop = m.face_indices(fi);
			bool any_split = false;
			for (sz k = 0; k < loop.len; k++)
			{
				if (split_mid.has_key(undirected_edge_key(loop[k], loop[(k + 1) % loop.len])))
				{
					any_split = true;
					break;
				}
			}
			if (!any_split)
			{
				Vec2f[] uv_slice = has_uvs ? m.uvs.array_view()[f.start:f.count] : {};
				emit_subdiv_face(f, cur_mask[fi], loop, uv_slice, has_uvs, &new_faces, &new_fv, &new_uvs, &next_mask);
				continue;
			}

			if (loop.len == 3)
			{
				uint v0 = loop[0];
				uint v1 = loop[1];
				uint v2 = loop[2];
				Vec2f u0 = has_uvs ? m.uvs[f.start] : (Vec2f){ 0, 0 };
				Vec2f u1 = has_uvs ? m.uvs[f.start + 1] : (Vec2f){ 0, 0 };
				Vec2f u2 = has_uvs ? m.uvs[f.start + 2] : (Vec2f){ 0, 0 };
				bool s01 = false;
				bool s12 = false;
				bool s20 = false;
				uint m01 = 0;
				uint m12 = 0;
				uint m20 = 0;
				if (try m_id = split_mid[undirected_edge_key(v0, v1)]) { s01 = true; m01 = m_id; }
				if (try m_id = split_mid[undirected_edge_key(v1, v2)]) { s12 = true; m12 = m_id; }
				if (try m_id = split_mid[undirected_edge_key(v2, v0)]) { s20 = true; m20 = m_id; }
				Vec2f um01 = (u0 + u1) * 0.5f;
				Vec2f um12 = (u1 + u2) * 0.5f;
				Vec2f um20 = (u2 + u0) * 0.5f;
				int k_cnt = (s01 ? 1 : 0) + (s12 ? 1 : 0) + (s20 ? 1 : 0);

				if (k_cnt == 3)
				{
					uint[3] t0 = { v0, m01, m20 };
					uint[3] t1 = { m01, v1, m12 };
					uint[3] t2 = { m12, v2, m20 };
					uint[3] t3 = { m01, m12, m20 };
					Vec2f[3] ut0 = { u0, um01, um20 };
					Vec2f[3] ut1 = { um01, u1, um12 };
					Vec2f[3] ut2 = { um12, u2, um20 };
					Vec2f[3] ut3 = { um01, um12, um20 };
					emit_subdiv_face(f, cur_mask[fi], t0[..], ut0[..], has_uvs, &new_faces, &new_fv, &new_uvs, &next_mask);
					emit_subdiv_face(f, cur_mask[fi], t1[..], ut1[..], has_uvs, &new_faces, &new_fv, &new_uvs, &next_mask);
					emit_subdiv_face(f, cur_mask[fi], t2[..], ut2[..], has_uvs, &new_faces, &new_fv, &new_uvs, &next_mask);
					emit_subdiv_face(f, cur_mask[fi], t3[..], ut3[..], has_uvs, &new_faces, &new_fv, &new_uvs, &next_mask);
				}
				else if (k_cnt == 1)
				{
					uint a = v0;
					uint b = v1;
					uint c = v2;
					uint mid = m01;
					Vec2f ua = u0;
					Vec2f ub = u1;
					Vec2f uc = u2;
					Vec2f um = um01;
					if (s12)
					{
						a = v1; b = v2; c = v0; mid = m12;
						ua = u1; ub = u2; uc = u0; um = um12;
					}
					else if (s20)
					{
						a = v2; b = v0; c = v1; mid = m20;
						ua = u2; ub = u0; uc = u1; um = um20;
					}
					uint[3] t0 = { a, mid, c };
					uint[3] t1 = { mid, b, c };
					Vec2f[3] ut0 = { ua, um, uc };
					Vec2f[3] ut1 = { um, ub, uc };
					emit_subdiv_face(f, cur_mask[fi], t0[..], ut0[..], has_uvs, &new_faces, &new_fv, &new_uvs, &next_mask);
					emit_subdiv_face(f, cur_mask[fi], t1[..], ut1[..], has_uvs, &new_faces, &new_fv, &new_uvs, &next_mask);
				}
				else
				{
					// Rotate so the sole unsplit edge is `(v1, v2)`.
					uint a = v0;
					uint b = v1;
					uint c = v2;
					uint mab = m01;
					uint mca = m20;
					Vec2f ua = u0;
					Vec2f ub = u1;
					Vec2f uc = u2;
					Vec2f umab = um01;
					Vec2f umca = um20;
					if (!s20)
					{
						a = v1; b = v2; c = v0; mab = m12; mca = m01;
						ua = u1; ub = u2; uc = u0; umab = um12; umca = um01;
					}
					else if (!s01)
					{
						a = v2; b = v0; c = v1; mab = m20; mca = m12;
						ua = u2; ub = u0; uc = u1; umab = um20; umca = um12;
					}
					uint[3] tip = { a, mab, mca };
					Vec2f[3] utip = { ua, umab, umca };
					emit_subdiv_face(f, cur_mask[fi], tip[..], utip[..], has_uvs, &new_faces, &new_fv, &new_uvs, &next_mask);

					// Split remaining quad `(mab, b, c, mca)` along its shorter diagonal.
					Vec3d d0 = wverts[(sz)mab] - wverts[(sz)c];
					Vec3d d1 = wverts[(sz)b] - wverts[(sz)mca];
					if (d0.dot(d0) <= d1.dot(d1))
					{
						uint[3] q0 = { mab, b, c };
						uint[3] q1 = { mab, c, mca };
						Vec2f[3] uq0 = { umab, ub, uc };
						Vec2f[3] uq1 = { umab, uc, umca };
						emit_subdiv_face(f, cur_mask[fi], q0[..], uq0[..], has_uvs, &new_faces, &new_fv, &new_uvs, &next_mask);
						emit_subdiv_face(f, cur_mask[fi], q1[..], uq1[..], has_uvs, &new_faces, &new_fv, &new_uvs, &next_mask);
					}
					else
					{
						uint[3] q0 = { mab, b, mca };
						uint[3] q1 = { b, c, mca };
						Vec2f[3] uq0 = { umab, ub, umca };
						Vec2f[3] uq1 = { ub, uc, umca };
						emit_subdiv_face(f, cur_mask[fi], q0[..], uq0[..], has_uvs, &new_faces, &new_fv, &new_uvs, &next_mask);
						emit_subdiv_face(f, cur_mask[fi], q1[..], uq1[..], has_uvs, &new_faces, &new_fv, &new_uvs, &next_mask);
					}
				}
				continue;
			}

			// Quad / n-gon: build the expanded ring so shared edges remain conformal (zero T-junctions).
			List {uint} ring;
			ring.tinit(loop.len * 2);
			List {Vec2f} ring_uv;
			ring_uv.tinit(loop.len * 2);
			for (sz k = 0; k < loop.len; k++)
			{
				sz kn = (k + 1) % loop.len;
				uint a = loop[k];
				uint b = loop[kn];
				Vec2f ua = has_uvs ? m.uvs[f.start + k] : (Vec2f){ 0, 0 };
				Vec2f ub = has_uvs ? m.uvs[f.start + kn] : (Vec2f){ 0, 0 };
				ring.push(a);
				ring_uv.push(ua);
				if (try mid = split_mid[undirected_edge_key(a, b)])
				{
					ring.push(mid);
					ring_uv.push((ua + ub) * 0.5f);
				}
			}

			if (!active[fi])
			{
				emit_subdiv_face(
					f,
					cur_mask[fi],
					ring.array_view(),
					ring_uv.array_view(),
					has_uvs,
					&new_faces,
					&new_fv,
					&new_uvs,
					&next_mask);
			}
			else
			{
				Vec3d c_local = { 0, 0, 0 };
				Vec3d c_world = { 0, 0, 0 };
				Vec2f c_uv = { 0, 0 };
				Vec4f c_vc = { 0, 0, 0, 0 };
				Vec4f c_vm = { 0, 0, 0, 0 };
				for (sz k = 0; k < loop.len; k++)
				{
					uint vi = loop[k];
					c_local += m.verts[(sz)vi];
					c_world += wverts[(sz)vi];
					if (has_uvs) c_uv += m.uvs[f.start + k];
					if (has_vc) c_vc += m.vcolors[(sz)vi];
					if (has_vm) c_vm += m.vmasks[(sz)vi];
				}
				double inv_n = 1.0 / (double)loop.len;
				uint cid = (uint)m.verts.len();
				m.verts.push(c_local * inv_n);
				wverts.push(c_world * inv_n);
				if (has_vc) m.vcolors.push(c_vc * (float)inv_n);
				if (has_vm) m.vmasks.push(c_vm * (float)inv_n);
				if (has_skin)
				{
					SkinInfluence avg_s = m.skin[(sz)loop[0]];
					for (sz k = 1; k < loop.len; k++) avg_s = lerp_skin_influence(avg_s, m.skin[(sz)loop[k]]);
					m.skin.push(avg_s);
				}
				if (has_uvs) c_uv *= (float)inv_n;

				sz rlen = ring.len();
				for (sz k = 0; k < rlen; k++)
				{
					sz kn = (k + 1) % rlen;
					uint[3] tri = { cid, ring[k], ring[kn] };
					Vec2f[3] tri_uv = { c_uv, ring_uv[k], ring_uv[kn] };
					emit_subdiv_face(f, cur_mask[fi], tri[..], tri_uv[..], has_uvs, &new_faces, &new_fv, &new_uvs, &next_mask);
				}
			}
		}

		m.faces.free();
		m.face_verts.free();
		m.uvs.free();
		m.faces = new_faces;
		m.face_verts = new_fv;
		m.uvs = new_uvs;

		cur_mask = next_mask.array_view();
	}

	sz end_faces = m.faces.len();
	return end_faces > start_faces ? end_faces - start_faces : 0;
}

fn void blur_seam_weights(
	sz nv,
	Vec3d[] wverts,
	VertAdj* adj,
	int blur_passes,
	double max_edge,
	double[] weights) @private
{
	if (blur_passes <= 0 || max_edge <= 1e-6) return;
	double[] tmp = alloc::new_array(tmem, double, nv);
	for (int pass = 0; pass < blur_passes; pass++)
	{
		for (sz vi = 0; vi < nv; vi++)
		{
			Vec3d p = wverts[vi];
			sz start = adj.offsets[vi];
			sz end = adj.offsets[vi + 1];
			double sum = weights[vi];
			double w_sum = 1.0;
			for (sz ei = start; ei < end; ei++)
			{
				sz ni = (sz)adj.neighbors[ei];
				Vec3d d = wverts[ni] - p;
				double dist = math::sqrt(d.dot(d));
				if (dist > max_edge) continue;
				double wt = 1.0 - dist / max_edge;
				sum += weights[ni] * wt;
				w_sum += wt;
			}
			tmp[vi] = sum / w_sum;
		}
		for (sz vi = 0; vi < nv; vi++) weights[vi] = tmp[vi];
	}
}

fn Vec3d[] compute_world_vertex_normals(PolyMesh* m, Mat4d world_xform) @local
{
	sz nv = m.verts.len();
	Vec3d[] vnorms = compute_vertex_normals(m);
	if (world_xform.is_identity()) return vnorms;
	for (sz i = 0; i < nv; i++)
	{
		vnorms[i] = kmath::vec3d_safe_norm(world_xform.mul_normal(vnorms[i]));
	}
	return vnorms;
}

fn void compute_rule_face_mask(PolyMesh* m, String pattern, bool[] out_mask, bool* out_any) @private
{
	bool has_match = false;
	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		RegionId rid = m.faces[fi].region_id;
		String reg = rid != 0 ? m.region_name(rid) : "";
		bool match = seam_tag_matches(reg, pattern);
		out_mask[fi] = match;
		if (match) has_match = true;
	}
	*out_any = has_match;
}

fn bool mesh_contains_tag(PolyMesh* m, String pattern) @private
{
	if (pattern.len == 0 || pattern == "*") return !m.is_empty();
	foreach (f : m.faces)
	{
		if (f.region_id != 0 && seam_tag_matches(m.region_name(f.region_id), pattern)) return true;
	}
	return false;
}

<*
 Execute one `SeamRule` (`BLEND` or `SHADE`) onto `m` using built contact field `field`.

 @param [&inout] m : "Target mesh modified in place"
 @param world_xform : "Transform placing `m` into `field`'s world space"
 @param [in] field : "Built world-space contact field"
 @param self_mesh_id : "`mesh_id` assigned to `m` inside `field` (`-1` if not registered)"
 @param opts : "Shared area and wind parameters"
 @param rule : "Seam rule to evaluate"
 @param stats : "Optional running stats accumulator"
*>
fn void op_apply_seam_rule_to_mesh(
	PolyMesh* m,
	Mat4d world_xform,
	SceneContactField* field,
	int self_mesh_id,
	SeamApplyOpts opts,
	SeamRule rule,
	SeamApplyStats* stats = null) => @pool()
{
	if (m == null || m.is_empty()) return;

	bool[] face_mask = alloc::new_array(tmem, bool, m.faces.len());
	bool any_target = false;
	compute_rule_face_mask(m, rule.target_tag, face_mask, &any_target);
	if (!any_target) return;

	bool distinct_self_multi_tag = rule.target_tag.len > 0 && rule.target_tag != "*"
		&& rule.other_tag.len > 0 && rule.other_tag != "*"
		&& rule.target_tag != rule.other_tag
		&& mesh_contains_tag(m, rule.other_tag);
	int excl_mid = distinct_self_multi_tag ? -1 : self_mesh_id;
	String excl_tag = distinct_self_multi_tag ? rule.target_tag : "";

	double max_reach = math::max(rule.reach, 0.0) * (1.0 + math::max(rule.climb, 0.0));
	double pad = math::max(max_reach, 0.05);
	double wind_max = math::max(math::max(rule.lee, rule.windward), 1.0);
	double subdiv_reach = math::max(max_reach * wind_max * (1.0 + math::clamp(rule.noise_amp, 0.0, 1.0)), max_reach);

	if (rule.edge_len > 0.0 && field != null && field.tris.len() > 0)
	{
		sz added = op_seam_subdivide(
			m,
			world_xform,
			field,
			excl_mid,
			rule.other_tag,
			excl_tag,
			opts.area,
			subdiv_reach,
			rule.edge_len,
			rule.max_tris,
			face_mask);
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
	Vec3d[] wverts = alloc::new_array(tmem, Vec3d, nv);
	for (sz i = 0; i < nv; i++)
	{
		wverts[i] = has_xform ? world_xform.mul_point(m.verts[i]) : m.verts[i];
	}
	Vec3d[] vnorms = compute_world_vertex_normals(m, world_xform);
	double[] weights = alloc::new_array(tmem, double, nv);
	bool use_up = rule.min_up > -1.5;
	bool use_contact = field != null && field.tris.len() > 0 && rule.reach > 0.0;
	double n_freq = rule.noise_freq > 0.0 ? rule.noise_freq : 3.5;

	for (sz vi = 0; vi < nv; vi++)
	{
		if (!active[vi]) continue;
		Vec3d wp = wverts[vi];
		if (!opts.area.contains(wp, pad)) continue;

		Vec3d vn = vnorms[vi];
		if (vn.dot(vn) <= 0.5) vn = { 0.0, 1.0, 0.0 };

		double noise_n = (double)kmath::fbm3(kmath::vec3d_to_f(wp) * (float)n_freq, 3, rule.seed);
		double w_contact = 0.0;
		if (use_contact)
		{
			double query_r = subdiv_reach;
			SeamContactHit hit = field.nearest_other(wp, excl_mid, rule.other_tag, query_r, excl_tag);
			if (hit.hit)
			{
				double wall_f = 1.0 - math::clamp(math::abs(vn.y), 0.0, 1.0);
				double base_r = rule.reach * (1.0 + math::max(rule.climb, 0.0) * wall_f);
				double near_t = 1.0 - kmath::smoothstep_d(0.0, math::max(rule.reach, 1e-4), hit.dist);
				double eff_ang = math::max(rule.angle_scale, 0.0) * near_t;
				double eff_w = seam_effective_width(
					base_r,
					vn,
					hit.normal,
					opts.wind,
					rule.lee,
					rule.windward,
					rule.overhang,
					eff_ang,
					wp - hit.closest);
				double noise_mod = 1.0 + (noise_n * 2.0 - 1.0) * math::clamp(rule.noise_amp, 0.0, 1.0);
				double final_w = math::clamp(eff_w * noise_mod, 1e-4, subdiv_reach);
				w_contact = 1.0 - kmath::smoothstep_d(0.0, final_w, hit.dist);
				if (rule.wet > 0.0)
				{
					double wet_w = (1.0 - kmath::smoothstep_d(0.0, final_w * 0.65, hit.dist)) * math::clamp(rule.wet, 0.0, 1.0);
					w_contact = math::max(w_contact, wet_w);
				}
			}
		}

		double w = w_contact;
		if (use_up)
		{
			double up_t = kmath::smoothstep_d(rule.min_up - 0.15, rule.min_up + 0.15, vn.y);
			double sky_t = field != null ? field.sky_exposure(wp, vn, -1, SEAM_DEFAULT_SKY_RAYS, 10.0) : up_t;
			double cover = up_t * (1.0 + math::clamp(rule.shelter, 0.0, 1.0) * (0.5 - sky_t));
			cover *= (1.0 - rule.noise_amp * 0.5) + noise_n * rule.noise_amp;
			w = math::max(w, math::clamp(cover, 0.0, 1.0));
		}
		weights[vi] = math::clamp(w, 0.0, 1.0);
	}

	int blur_passes = math::clamp(rule.blur, 0, 8);
	if (blur_passes > 0)
	{
		VertAdj adj = build_vert_adj(m);
		double max_blur_edge = math::max(rule.edge_len * 2.5, rule.reach * 0.65);
		blur_seam_weights(nv, wverts, &adj, blur_passes, max_blur_edge, weights);
	}

	double strength = math::max(rule.strength, 0.0);
	sz painted = 0;

	if (rule.kind == BLEND)
	{
		bool use_color1 = rule.mask_attr == COLOR_1
			|| (rule.mask_attr == AUTO && m.has_vcolors() && m.vcolor_mode == TINT);
		List {Vec4f}* dst = use_color1 ? &m.vmasks : &m.vcolors;
		if (use_color1)
		{
			if (!m.has_vmasks())
			{
				dst.clear();
				dst.reserve(nv);
				Vec4f zero = { 0.0f, 0.0f, 0.0f, 1.0f };
				for (sz i = 0; i < nv; i++) dst.push(zero);
			}
		}
		else
		{
			if (!m.has_vcolors())
			{
				dst.clear();
				dst.reserve(nv);
				Vec4f zero = { 0.0f, 0.0f, 0.0f, 1.0f };
				for (sz i = 0; i < nv; i++) dst.push(zero);
			}
			m.vcolor_mode = MASK;
		}

		for (sz vi = 0; vi < nv; vi++)
		{
			if (!active[vi]) continue;
			float sv = (float)math::clamp(weights[vi] * strength, 0.0, 1.0);
			if (sv <= 1e-6f && rule.blend != REPLACE && rule.blend != MUL) continue;
			Vec4f c = (*dst)[vi];
			switch (rule.channel)
			{
				case R:    c.x = blend_vcolor_channel(c.x, sv, rule.blend);
				case G:    c.y = blend_vcolor_channel(c.y, sv, rule.blend);
				case B:    c.z = blend_vcolor_channel(c.z, sv, rule.blend);
				case A:    c.w = blend_vcolor_channel(c.w, sv, rule.blend);
				case RGBA:
					c.x = blend_vcolor_channel(c.x, sv, rule.blend);
					c.y = blend_vcolor_channel(c.y, sv, rule.blend);
					c.z = blend_vcolor_channel(c.z, sv, rule.blend);
					c.w = blend_vcolor_channel(c.w, sv, rule.blend);
			}
			(*dst)[vi] = c;
			painted++;
		}
	}
	else
	{
		ensure_tint_vcolors(m);
		Vec4f lin_col = vcolor_srgb_to_linear(rule.color);
		double shade_k = math::clamp(rule.shade, 0.0, 1.0) * strength;
		for (sz vi = 0; vi < nv; vi++)
		{
			if (!active[vi]) continue;
			double t = math::clamp(weights[vi] * shade_k, 0.0, 1.0);
			if (t <= 1e-6) continue;
			m.vcolors[vi] = blend_tint_color(m.vcolors[vi], lin_col, t, MUL);
			painted++;
		}
	}

	if (stats != null && painted > 0)
	{
		stats.meshes_touched++;
		stats.verts_painted += painted;
	}
}

fn double max_seam_rule_pad(SeamRule[] rules) @local
{
	double max_pad = 0.05;
	foreach (&r : rules)
	{
		double w = math::max(r.reach, 0.0) * (1.0 + math::max(r.climb, 0.0))
			* math::max(1.0 + math::max(r.angle_scale, 0.0), 1.0)
			* math::max(math::max(r.lee, r.windward), 1.0);
		if (r.kind == CONFORM || r.kind == DRIFT)
		{
			double ext = math::max(r.reach, 0.0) * math::max(r.tail, 1.5);
			if (ext > w) w = ext;
		}
		else if (r.kind == CAP)
		{
			double cap_p = math::max(r.clump, 0.0) + math::max(r.thick, 0.0) + math::max(r.reach, 0.0);
			if (cap_p > w) w = cap_p;
		}
		if (w > max_pad) max_pad = w;
	}
	return max_pad;
}

fn bool rules_have_kind(SeamRule[] rules, SeamRuleKind kind) @local
{
	foreach (&r : rules)
	{
		if (r.kind == kind) return true;
	}
	return false;
}

fn void apply_rules_to_mesh_entry(
	PolyMesh* m,
	Mat4d world_xform,
	SceneContactField* field,
	int self_mesh_id,
	SeamApplyOpts opts,
	SeamApplyStats* stats,
	bool conform_only = false,
	bool skip_conform = false) @local
{
	foreach (&rule : opts.rules)
	{
		if (rule.kind == DRIFT || rule.kind == CAP || rule.kind == LITTER || rule.kind == JOIN) continue;
		if (conform_only && rule.kind != CONFORM) continue;
		if (skip_conform && rule.kind == CONFORM) continue;

		if (rule.kind == CONFORM)
		{
			op_seam_conform_mesh(m, world_xform, field, self_mesh_id, opts, *rule, stats);
			continue;
		}
		op_apply_seam_rule_to_mesh(m, world_xform, field, self_mesh_id, opts, *rule, stats);
		if (rule.both_sides && rule.other_tag.len > 0 && rule.other_tag != rule.target_tag)
		{
			SeamRule swapped = *rule;
			swapped.target_tag = rule.other_tag;
			swapped.other_tag = rule.target_tag;
			swapped.both_sides = false;
			op_apply_seam_rule_to_mesh(m, world_xform, field, self_mesh_id, opts, swapped, stats);
		}
	}
}

fn String unique_deposit_name_in_scene(Scene* scene, SeamRule* rule, sz idx) @local
{
	String base = rule.deposit_name.len > 0
		? rule.deposit_name
		: (rule.kind == DRIFT ? "seam_drift" : "seam_cap");
	if (rule.deposit_name.len > 0 && !scene.part_map.has_key(base)) return base;
	for (sz n = idx; n < idx + 10_000; n++)
	{
		String cand = string::tformat("%s_%d", base, n);
		if (!scene.part_map.has_key(cand)) return cand;
	}
	return string::tformat("%s_%d", base, scene.parts.len());
}

fn bool group_has_child_name(SceneGroup* grp, String name) @local
{
	foreach (&c : grp.children)
	{
		if (c.name == name) return true;
	}
	return false;
}

fn String unique_deposit_name_in_group(SceneGroup* grp, SeamRule* rule, sz idx) @local
{
	String base = rule.deposit_name.len > 0
		? rule.deposit_name
		: (rule.kind == DRIFT ? "seam_drift" : "seam_cap");
	if (rule.deposit_name.len > 0 && !group_has_child_name(grp, base)) return base;
	for (sz n = idx; n < idx + 10_000; n++)
	{
		String cand = string::tformat("%s_%d", base, n);
		if (!group_has_child_name(grp, cand)) return cand;
	}
	return string::tformat("%s_%d", base, grp.children.len());
}

fn String unique_litter_name_in_scene(Scene* scene, SeamRule* rule, sz idx) @local
{
	String base = rule.deposit_name.len > 0 ? rule.deposit_name : "seam_litter";
	if (rule.deposit_name.len > 0 && idx == 0 && !scene.instance_map.has_key(base)) return base;
	for (sz n = idx; n < idx + 10_000; n++)
	{
		String cand = string::tformat("%s_%d", base, n);
		if (!scene.instance_map.has_key(cand)) return cand;
	}
	return string::tformat("%s_%d", base, scene.instances.len());
}

fn sz seam_uf_find(sz[] parent, sz x) @local
{
	while (parent[x] != x)
	{
		parent[x] = parent[parent[x]];
		x = parent[x];
	}
	return x;
}

fn void seam_uf_union(sz[] parent, sz a, sz b) @local
{
	sz ra = seam_uf_find(parent, a);
	sz rb = seam_uf_find(parent, b);
	if (ra != rb) parent[rb] = ra;
}

fn Aabb3d compute_world_aabb(PolyMesh* m, Mat4d xf) @local
{
	Aabb3d bb;
	if (m == null || m.verts.len() == 0) return bb;
	bool has_xf = !xf.is_identity();
	foreach (v : m.verts) bb.expand(has_xf ? xf.mul_point(v) : v);
	return bb;
}

fn String unique_join_name_in_scene(Scene* scene, SeamRule* rule, sz idx) @local
{
	String base = rule.deposit_name.len > 0 ? rule.deposit_name : "seam_join";
	if (rule.deposit_name.len > 0 && idx == 0 && !scene.part_map.has_key(base)) return base;
	for (sz n = idx; n < idx + 10_000; n++)
	{
		String cand = string::tformat("%s_%d", base, n);
		if (!scene.part_map.has_key(cand)) return cand;
	}
	return string::tformat("%s_%d", base, scene.parts.len());
}

fn String unique_join_name_in_group(SceneGroup* grp, SeamRule* rule, sz idx) @local
{
	String base = rule.deposit_name.len > 0 ? rule.deposit_name : "seam_join";
	if (rule.deposit_name.len > 0 && idx == 0 && !group_has_child_name(grp, base)) return base;
	for (sz n = idx; n < idx + 10_000; n++)
	{
		String cand = string::tformat("%s_%d", base, n);
		if (!group_has_child_name(grp, cand)) return cand;
	}
	return string::tformat("%s_%d", base, grp.children.len());
}

fn bool apply_join_rule_to_mesh(PolyMesh* m, SeamApplyOpts opts, SeamRule rule, SeamApplyStats* stats) @local => @pool()
{
	if (m == null || m.is_empty()) return false;
	sz nf = m.faces.len();
	bool[] match = alloc::new_array(tmem, bool, nf);
	bool any_match = false;
	compute_rule_face_mask(m, rule.target_tag, match, &any_match);
	if (!any_match) return false;

	sz nv = m.verts.len();
	bool has_vc = m.has_vcolors();
	bool has_vm = m.has_vmasks();
	sz[] v_parent = alloc::new_array(tmem, sz, nv);
	for (sz i = 0; i < nv; i++) v_parent[i] = i;
	for (sz fi = 0; fi < nf; fi++)
	{
		if (!match[fi]) continue;
		Face f = m.faces[fi];
		if (f.count < 3) continue;
		uint v0 = m.face_verts[f.start];
		for (sz k = 1; k < f.count; k++) seam_uf_union(v_parent, (sz)v0, (sz)m.face_verts[f.start + k]);
	}

	HashMap {sz, sz} root_to_comp;
	root_to_comp.tinit(16);
	List {PolyMesh} comp_meshes;
	comp_meshes.tinit(8);
	List {Aabb3d} comp_bbs;
	comp_bbs.tinit(8);
	sz[] face_comp = alloc::new_array(tmem, sz, nf);
	foreach (&fc : face_comp) *fc = -1;

	double pad = math::max(rule.join_k, 0.05);
	for (sz fi = 0; fi < nf; fi++)
	{
		if (!match[fi]) continue;
		Face f = m.faces[fi];
		if (f.count < 3) continue;
		sz root = seam_uf_find(v_parent, (sz)m.face_verts[f.start]);
		sz cidx;
		if (try existing = root_to_comp[root])
		{
			cidx = existing;
		}
		else
		{
			cidx = comp_meshes.len();
			root_to_comp[root] = cidx;
			PolyMesh cm;
			cm.init(tmem);
			if (has_vc) cm.vcolor_mode = m.vcolor_mode;
			comp_meshes.push(cm);
			comp_bbs.push({});
		}
		face_comp[fi] = cidx;
		PolyMesh* cm = comp_meshes.get_ref(cidx);
		Aabb3d* cbb = comp_bbs.get_ref(cidx);
		uint[64] local_idx;
		if (f.count > 64) continue;
		for (sz k = 0; k < f.count; k++)
		{
			uint orig_vi = m.face_verts[f.start + k];
			Vec3d vp = m.verts[(sz)orig_vi];
			local_idx[k] = cm.add_vert(vp);
			if (has_vc) cm.vcolors.push(m.vcolors[(sz)orig_vi]);
			if (has_vm) cm.vmasks.push(m.vmasks[(sz)orig_vi]);
			cbb.expand(vp);
		}
		sz nfi = cm.faces.len();
		cm.add_face(local_idx[:f.count]);
		cm.faces[nfi].material = f.material;
		if (f.region_id != 0) cm.faces[nfi].region_id = cm.intern_region(m.region_name(f.region_id));
	}

	sz nc = comp_meshes.len();
	if (nc < 2) return false;
	bool[] in_area = alloc::new_array(tmem, bool, nc);
	sz[] c_parent = alloc::new_array(tmem, sz, nc);
	for (sz i = 0; i < nc; i++)
	{
		c_parent[i] = i;
		in_area[i] = opts.area.overlaps_aabb(comp_bbs[i], pad);
	}
	for (sz i = 0; i < nc; i++)
	{
		if (!in_area[i]) continue;
		for (sz j = i + 1; j < nc; j++)
		{
			if (!in_area[j]) continue;
			if (comp_bbs[i].overlaps_padded(comp_bbs[j], pad)) seam_uf_union(c_parent, i, j);
		}
	}

	bool[] consumed = alloc::new_array(tmem, bool, nc);
	List {PolyMesh} welded_list;
	welded_list.tinit(4);
	Mat4d ident = kmath::mat4d_identity();
	bool[] visited_root = alloc::new_array(tmem, bool, nc);
	for (sz i = 0; i < nc; i++)
	{
		if (!in_area[i]) continue;
		sz r = seam_uf_find(c_parent, i);
		if (visited_root[r]) continue;
		visited_root[r] = true;
		List {PolyMesh*} ptrs;
		ptrs.tinit(4);
		List {Mat4d} xfs;
		xfs.tinit(4);
		List {sz} idxs;
		idxs.tinit(4);
		for (sz j = 0; j < nc; j++)
		{
			if (in_area[j] && seam_uf_find(c_parent, j) == r)
			{
				ptrs.push(comp_meshes.get_ref(j));
				xfs.push(ident);
				idxs.push(j);
			}
		}
		if (idxs.len() < 2) continue;
		PolyMesh welded = build_seam_join_cluster_mesh(ptrs.array_view(), xfs.array_view(), rule, tmem);
		if (welded.is_empty()) continue;
		foreach (ci : idxs) consumed[ci] = true;
		welded_list.push(welded);
		if (stats != null)
		{
			stats.meshes_joined += idxs.len();
			stats.tris_added += welded.faces.len();
		}
	}
	if (welded_list.len() == 0) return false;

	PolyMesh rebuilt;
	rebuilt.init(m.allocator);
	rebuilt.copy_meta_from(m);
	if (has_vc) rebuilt.vcolor_mode = m.vcolor_mode;
	bool has_uvs = m.uvs.len() == m.face_verts.len() && m.uvs.len() > 0;
	for (sz fi = 0; fi < nf; fi++)
	{
		sz cidx = face_comp[fi];
		if (cidx >= 0 && consumed[cidx]) continue;
		Face f = m.faces[fi];
		if (f.count < 3) continue;
		List {uint} loop;
		loop.tinit(f.count);
		for (sz k = 0; k < f.count; k++)
		{
			uint vi = m.face_verts[f.start + k];
			loop.push(rebuilt.add_vert(m.verts[(sz)vi]));
			if (has_uvs) rebuilt.uvs.push(m.uvs[f.start + k]);
			if (has_vc) rebuilt.vcolors.push(m.vcolors[(sz)vi]);
			if (has_vm) rebuilt.vmasks.push(m.vmasks[(sz)vi]);
		}
		sz nfi = rebuilt.faces.len();
		rebuilt.add_face(loop.array_view());
		rebuilt.faces[nfi].material = f.material;
		rebuilt.faces[nfi].smooth_mode = f.smooth_mode;
		rebuilt.faces[nfi].smooth_angle_deg = f.smooth_angle_deg;
		rebuilt.faces[nfi].uv_weight = f.uv_weight;
		if (f.region_id != 0) rebuilt.faces[nfi].region_id = rebuilt.intern_region(m.region_name(f.region_id));
	}
	foreach (&wm : welded_list) rebuilt.append(wm);
	m.free();
	*m = rebuilt;
	if (stats != null) stats.meshes_touched++;
	return true;
}

fn bool apply_join_rule_to_group(SceneGroup* grp, Mat4d grp_world, SeamApplyOpts opts, SeamRule rule, SeamApplyStats* stats) @local => @pool()
{
	if (grp == null) return false;
	double pad = math::max(rule.join_k, 0.05);
	List {sz} cand_idx;
	cand_idx.tinit(16);
	List {Aabb3d} cand_bbs;
	cand_bbs.tinit(16);

	for (sz ci = 0; ci < grp.children.len(); ci++)
	{
		GroupChild* c = grp.children.get_ref(ci);
		if (c.kind != MESH || c.mesh.collider_only || c.mesh.is_empty()) continue;
		if (!mesh_contains_tag(&c.mesh, rule.target_tag)) continue;
		Aabb3d bb = compute_world_aabb(&c.mesh, grp_world);
		if (!opts.area.overlaps_aabb(bb, pad)) continue;
		cand_idx.push(ci);
		cand_bbs.push(bb);
	}

	sz nc = cand_idx.len();
	if (nc < 2) return false;
	sz[] parent = alloc::new_array(tmem, sz, nc);
	for (sz i = 0; i < nc; i++) parent[i] = i;
	for (sz i = 0; i < nc; i++)
	{
		for (sz j = i + 1; j < nc; j++)
		{
			if (cand_bbs[i].overlaps_padded(cand_bbs[j], pad)) seam_uf_union(parent, i, j);
		}
	}

	bool[] remove_child = alloc::new_array(tmem, bool, grp.children.len());
	bool[] visited = alloc::new_array(tmem, bool, nc);
	List {PolyMesh} new_meshes;
	new_meshes.tinit(4);
	bool need_inv = !grp_world.is_identity();
	Mat4d inv_grp = need_inv ? mat4d_invert_affine(grp_world) : kmath::mat4d_identity();

	for (sz i = 0; i < nc; i++)
	{
		sz r = seam_uf_find(parent, i);
		if (visited[r]) continue;
		visited[r] = true;
		List {PolyMesh*} ptrs;
		ptrs.tinit(4);
		List {Mat4d} xfs;
		xfs.tinit(4);
		List {sz} idxs;
		idxs.tinit(4);
		for (sz j = 0; j < nc; j++)
		{
			if (seam_uf_find(parent, j) == r)
			{
				sz ci = cand_idx[j];
				ptrs.push(&grp.children.get_ref(ci).mesh);
				xfs.push(grp_world);
				idxs.push(ci);
			}
		}
		if (idxs.len() < 2) continue;
		PolyMesh welded = build_seam_join_cluster_mesh(ptrs.array_view(), xfs.array_view(), rule, grp.allocator);
		if (welded.is_empty())
		{
			welded.free();
			continue;
		}
		if (need_inv) welded.transform(inv_grp);
		foreach (ci : idxs) remove_child[ci] = true;
		new_meshes.push(welded);
		if (stats != null)
		{
			stats.meshes_joined += idxs.len();
			stats.meshes_touched++;
			stats.tris_added += welded.faces.len();
		}
	}
	if (new_meshes.len() == 0) return false;

	List {GroupChild} kept;
	kept.init(grp.allocator);
	kept.reserve(grp.children.len() + new_meshes.len());
	for (sz ci = 0; ci < grp.children.len(); ci++)
	{
		GroupChild c = grp.children[ci];
		if (remove_child[ci])
		{
			if (c.name.len > 0) alloc::free(grp.allocator, c.name);
			c.mesh.free();
			continue;
		}
		kept.push(c);
	}
	grp.children.free();
	grp.children = kept;
	foreach (wi, wm : new_meshes)
	{
		String cname = unique_join_name_in_group(grp, &rule, wi);
		grp.children.push({
			.name = cname.copy(grp.allocator),
			.kind = MESH,
			.mesh = wm,
		});
	}
	return true;
}

fn bool apply_join_rule_to_scene(
	Scene* scene,
	SeamApplyOpts opts,
	SeamRule rule,
	String[] explicit_parts,
	List {String}* modified_parts,
	SeamApplyStats* stats) @local => @pool()
{
	if (scene == null) return false;
	double pad = math::max(rule.join_k, 0.05);
	Mat4d ident = kmath::mat4d_identity();
	List {sz} cand_idx;
	cand_idx.tinit(16);
	List {Aabb3d} cand_bbs;
	cand_bbs.tinit(16);

	for (sz pi = 0; pi < scene.parts.len(); pi++)
	{
		ScenePart* part = scene.parts.get_ref(pi);
		if (part.hidden || part.mesh.collider_only || part.mesh.is_empty()) continue;
		if (!name_in_list(part.name, explicit_parts)) continue;
		if (!mesh_contains_tag(&part.mesh, rule.target_tag)) continue;
		Aabb3d bb = compute_world_aabb(&part.mesh, ident);
		if (!opts.area.overlaps_aabb(bb, pad)) continue;
		cand_idx.push(pi);
		cand_bbs.push(bb);
	}

	sz nc = cand_idx.len();
	if (nc < 2) return false;
	sz[] parent = alloc::new_array(tmem, sz, nc);
	for (sz i = 0; i < nc; i++) parent[i] = i;
	for (sz i = 0; i < nc; i++)
	{
		for (sz j = i + 1; j < nc; j++)
		{
			if (cand_bbs[i].overlaps_padded(cand_bbs[j], pad)) seam_uf_union(parent, i, j);
		}
	}

	bool[] visited = alloc::new_array(tmem, bool, nc);
	sz join_idx = 0;
	bool any_joined = false;
	for (sz i = 0; i < nc; i++)
	{
		sz r = seam_uf_find(parent, i);
		if (visited[r]) continue;
		visited[r] = true;
		List {PolyMesh*} ptrs;
		ptrs.tinit(4);
		List {Mat4d} xfs;
		xfs.tinit(4);
		List {sz} idxs;
		idxs.tinit(4);
		for (sz j = 0; j < nc; j++)
		{
			if (seam_uf_find(parent, j) == r)
			{
				sz pi = cand_idx[j];
				ptrs.push(&scene.parts.get_ref(pi).mesh);
				xfs.push(ident);
				idxs.push(pi);
			}
		}
		if (idxs.len() < 2) continue;
		PolyMesh welded = build_seam_join_cluster_mesh(ptrs.array_view(), xfs.array_view(), rule, scene.allocator);
		if (welded.is_empty())
		{
			welded.free();
			continue;
		}
		foreach (pi : idxs)
		{
			ScenePart* sp = scene.parts.get_ref(pi);
			sp.hidden = true;
			if (modified_parts != null) modified_parts.push(sp.name);
		}
		String pname = unique_join_name_in_scene(scene, &rule, join_idx++);
		sz wfaces = welded.faces.len();
		scene.set_part(pname, welded);
		if (modified_parts != null) modified_parts.push(scene.parts[scene.parts.len() - 1].name);
		if (stats != null)
		{
			stats.meshes_joined += idxs.len();
			stats.meshes_touched++;
			stats.tris_added += wfaces;
		}
		any_joined = true;
	}
	return any_joined;
}

fn InstanceTransform transform_instance_by_mat4(InstanceTransform tr, Mat4d inv_xf) @local
{
	Vec3d pos = inv_xf.mul_point(tr.translation);
	Vec3d rx = inv_xf.mul_dir(kmath::quat_rotate_vec3d(tr.rotation, { 1.0, 0.0, 0.0 }));
	Vec3d ry = inv_xf.mul_dir(kmath::quat_rotate_vec3d(tr.rotation, { 0.0, 1.0, 0.0 }));
	Vec3d rz = inv_xf.mul_dir(kmath::quat_rotate_vec3d(tr.rotation, { 0.0, 0.0, 1.0 }));
	double sx = math::sqrt(rx.dot(rx));
	double sy = math::sqrt(ry.dot(ry));
	double sz_len = math::sqrt(rz.dot(rz));
	Vec3d nr = sx > 1e-12 ? rx / sx : (Vec3d){ 1.0, 0.0, 0.0 };
	Vec3d nu = sy > 1e-12 ? ry / sy : (Vec3d){ 0.0, 1.0, 0.0 };
	Vec3d nf = sz_len > 1e-12 ? rz / sz_len : (Vec3d){ 0.0, 0.0, 1.0 };
	return {
		.translation = pos,
		.rotation = kmath::quat_from_basis(nr, nu, nf),
		.scale = { tr.scale.x * sx, tr.scale.y * sy, tr.scale.z * sz_len },
		.has_color = tr.has_color,
		.color = tr.color,
	};
}

fn PolyMesh build_deposit_for_rule(SceneContactField* field, SeamApplyOpts opts, SeamRule rule, Allocator alloc) @local
{
	if (rule.kind == DRIFT) return build_seam_drift_mesh(field, opts, rule, alloc);
	return build_seam_cap_mesh(field, opts, rule, alloc);
}

<*
 Apply all seam rules in `opts` to a single `PolyMesh`. Builds a self-contact field
 when `external_field` is null (supporting single-mesh multi-tag seams).

 @param [&inout] m : "Target mesh"
 @param [in] external_field : "Optional pre-built scene/group contact field"
 @param opts : "Seam area, wind, and ordered rules"
 @param self_mesh_id : "`mesh_id` of `m` inside `external_field` (`-1` if absent)"

 @return "Aggregate modification stats"
*>
fn SeamApplyStats apply_seams_to_mesh(
	PolyMesh* m,
	SceneContactField* external_field,
	SeamApplyOpts opts,
	int self_mesh_id = -1) => @pool()
{
	SeamApplyStats stats;
	if (m == null || m.is_empty() || opts.rules.len == 0) return stats;

	double pad = max_seam_rule_pad(opts.rules);
	if (rules_have_kind(opts.rules, JOIN))
	{
		bool joined_any = false;
		foreach (&rule : opts.rules)
		{
			if (rule.kind != JOIN) continue;
			if (apply_join_rule_to_mesh(m, opts, *rule, &stats)) joined_any = true;
		}
		if (joined_any && external_field != null) external_field = null;
	}
	SceneContactField* field = external_field;
	SceneContactField local_field;
	bool owns_field = false;
	if (field == null)
	{
		local_field.init(tmem);
		owns_field = true;
		(void)local_field.add_polymesh(m, kmath::mat4d_identity(), opts.area, pad);
		local_field.build();
		field = &local_field;
		self_mesh_id = -1;
	}
	defer if (owns_field) local_field.free();

	bool has_conform = rules_have_kind(opts.rules, CONFORM);
	if (has_conform)
	{
		apply_rules_to_mesh_entry(m, kmath::mat4d_identity(), field, self_mesh_id, opts, &stats, conform_only: true);
		if (owns_field && stats.verts_conformed > 0)
		{
			local_field.free();
			local_field.init(tmem);
			(void)local_field.add_polymesh(m, kmath::mat4d_identity(), opts.area, pad);
			local_field.build();
		}
	}
	apply_rules_to_mesh_entry(m, kmath::mat4d_identity(), field, self_mesh_id, opts, &stats, skip_conform: has_conform);

	foreach (&rule : opts.rules)
	{
		if (rule.kind != DRIFT && rule.kind != CAP) continue;
		PolyMesh dep = build_deposit_for_rule(field, opts, *rule, m.allocator);
		defer dep.free();
		if (dep.is_empty()) continue;
		m.append(&dep);
		stats.deposits_created++;
		stats.tris_added += dep.faces.len();
	}
	return stats;
}

fn void apply_seams_group_walk(
	SceneGroup* grp,
	Mat4d parent_xform,
	SceneContactField* field,
	HashMap {usz, int}* mesh_ids,
	SeamApplyOpts opts,
	SeamApplyStats* stats,
	int depth,
	bool conform_only = false,
	bool skip_conform = false) @local
{
	if (grp == null || depth >= SEAM_MAX_PROTO_DEPTH) return;
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				int mid = -1;
				if (mesh_ids != null)
				{
					if (try id = (*mesh_ids)[(usz)&c.mesh]) mid = id;
				}
				apply_rules_to_mesh_entry(&c.mesh, cur, field, mid, opts, stats, conform_only, skip_conform);
			case GROUP:
				apply_seams_group_walk(c.group, cur, field, mesh_ids, opts, stats, depth + 1, conform_only, skip_conform);
			case INSTANCES:
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

<*
 Apply all seam rules in `opts` across every child mesh inside `grp`.

 @param [&inout] grp : "Target group hierarchy"
 @param parent_xform : "Transform above `grp`"
 @param [in] proto_scene : "Optional scene owning instanced prototypes"
 @param [in] external_field : "Optional pre-built contact field (`null` builds one from `grp`)"
 @param opts : "Seam area, wind, and ordered rules"

 @return "Aggregate modification stats"
*>
fn SeamApplyStats apply_seams_to_group(
	SceneGroup* grp,
	Mat4d parent_xform,
	Scene* proto_scene,
	SceneContactField* external_field,
	SeamApplyOpts opts) => @pool()
{
	SeamApplyStats stats;
	if (grp == null || opts.rules.len == 0) return stats;

	double pad = max_seam_rule_pad(opts.rules);
	Mat4d grp_world = parent_xform.mul(grp.local_matrix());
	if (rules_have_kind(opts.rules, JOIN))
	{
		bool joined_any = false;
		foreach (&rule : opts.rules)
		{
			if (rule.kind != JOIN) continue;
			if (apply_join_rule_to_group(grp, grp_world, opts, *rule, &stats)) joined_any = true;
		}
		if (joined_any) external_field = null;
	}
	SceneContactField* field = external_field;
	SceneContactField local_field;
	bool owns_field = false;
	HashMap {usz, int} mesh_ids;
	mesh_ids.tinit(32);

	if (field == null)
	{
		local_field.init(tmem);
		owns_field = true;
		local_field.add_group(grp, parent_xform, proto_scene, opts.area, pad, &mesh_ids);
		local_field.build();
		field = &local_field;
	}
	defer if (owns_field) local_field.free();

	bool has_conform = rules_have_kind(opts.rules, CONFORM);
	if (has_conform)
	{
		apply_seams_group_walk(grp, parent_xform, field, &mesh_ids, opts, &stats, 0, conform_only: true);
		if (owns_field && stats.verts_conformed > 0)
		{
			local_field.free();
			local_field.init(tmem);
			mesh_ids.clear();
			local_field.add_group(grp, parent_xform, proto_scene, opts.area, pad, &mesh_ids);
			local_field.build();
		}
	}
	apply_seams_group_walk(grp, parent_xform, field, &mesh_ids, opts, &stats, 0, skip_conform: has_conform);

	bool need_inv = !grp_world.is_identity();
	Mat4d inv_grp = need_inv ? mat4d_invert_affine(grp_world) : kmath::mat4d_identity();
	sz dep_idx = 0;
	sz lit_idx = 0;
	foreach (&rule : opts.rules)
	{
		if (rule.kind == DRIFT || rule.kind == CAP)
		{
			PolyMesh dep = build_deposit_for_rule(field, opts, *rule, grp.allocator);
			if (dep.is_empty())
			{
				dep.free();
				continue;
			}
			if (need_inv) dep.transform(inv_grp);
			String cname = unique_deposit_name_in_group(grp, rule, dep_idx++);
			grp.children.push({
				.name = cname.copy(grp.allocator),
				.kind = MESH,
				.mesh = dep,
			});
			stats.deposits_created++;
			stats.tris_added += dep.faces.len();
		}
		else if (rule.kind == LITTER)
		{
			List {SeamLitterPlacementSet} sets = build_seam_litter_sets(field, opts, *rule, tmem);
			foreach (&ps : sets)
			{
				SceneInstanceSet* inst = alloc::new(grp.allocator, SceneInstanceSet);
				inst.init(grp.allocator, ps.proto_id);
				inst.transforms.reserve(ps.transforms.len());
				foreach (tr : ps.transforms)
				{
					inst.transforms.push(need_inv ? transform_instance_by_mat4(tr, inv_grp) : tr);
				}
				String base = rule.deposit_name.len > 0 ? rule.deposit_name : "seam_litter";
				String cname = (rule.deposit_name.len > 0 && lit_idx == 0 && !group_has_child_name(grp, base))
					? base
					: string::tformat("%s_%d", base, lit_idx);
				lit_idx++;
				grp.children.push({
					.name = cname.copy(grp.allocator),
					.kind = INSTANCES,
					.inst = inst,
				});
				stats.instances_placed += ps.transforms.len();
			}
		}
	}
	return stats;
}

fn bool name_in_list(String name, String[] filter) @local
{
	if (filter.len == 0) return true;
	foreach (s : filter)
	{
		if (s == name) return true;
	}
	return false;
}

<*
 Apply all seam rules in `opts` across visible parts and groups in `scene`.

 @param [&inout] scene : "Target scene"
 @param opts : "Seam area, wind, and ordered rules"
 @param [in] explicit_parts : "Optional list of top-level part/group names to modify (empty = all visible)"
 @param modified_parts : "Optional list receiving names of modified top-level parts and groups"

 @return "Aggregate modification stats"
*>
fn SeamApplyStats apply_seams_to_scene(
	Scene* scene,
	SeamApplyOpts opts,
	String[] explicit_parts = {},
	List {String}* modified_parts = null) => @pool()
{
	SeamApplyStats stats;
	if (scene == null || opts.rules.len == 0) return stats;

	double pad = max_seam_rule_pad(opts.rules);
	if (rules_have_kind(opts.rules, JOIN))
	{
		foreach (&rule : opts.rules)
		{
			if (rule.kind != JOIN) continue;
			(void)apply_join_rule_to_scene(scene, opts, *rule, explicit_parts, modified_parts, &stats);
		}
	}
	SceneContactField field;
	field.init(tmem);
	defer field.free();

	HashMap {usz, int} mesh_ids;
	mesh_ids.tinit(64);
	field.add_scene(scene, opts.area, pad, &mesh_ids);
	field.build();

	Mat4d ident = kmath::mat4d_identity();
	bool has_conform = rules_have_kind(opts.rules, CONFORM);
	if (has_conform)
	{
		foreach (&part : scene.parts)
		{
			if (part.hidden || part.mesh.collider_only) continue;
			if (!name_in_list(part.name, explicit_parts)) continue;
			sz before = stats.verts_conformed + stats.tris_added;
			int mid = -1;
			if (try id = mesh_ids[(usz)&part.mesh]) mid = id;
			apply_rules_to_mesh_entry(&part.mesh, ident, &field, mid, opts, &stats, conform_only: true);
			if (modified_parts != null && (stats.verts_conformed + stats.tris_added) > before)
			{
				modified_parts.push(part.name);
			}
		}
		foreach (&grp : scene.groups)
		{
			if (grp.hidden) continue;
			if (!name_in_list(grp.name, explicit_parts)) continue;
			sz before = stats.verts_conformed + stats.tris_added;
			apply_seams_group_walk(&grp.group, ident, &field, &mesh_ids, opts, &stats, 0, conform_only: true);
			if (modified_parts != null && (stats.verts_conformed + stats.tris_added) > before)
			{
				modified_parts.push(grp.name);
			}
		}
		if (stats.verts_conformed > 0)
		{
			field.free();
			field.init(tmem);
			mesh_ids.clear();
			field.add_scene(scene, opts.area, pad, &mesh_ids);
			field.build();
		}
	}

	foreach (&part : scene.parts)
	{
		if (part.hidden || part.mesh.collider_only) continue;
		if (!name_in_list(part.name, explicit_parts)) continue;
		sz before = stats.verts_painted + stats.tris_added;
		int mid = -1;
		if (try id = mesh_ids[(usz)&part.mesh]) mid = id;
		apply_rules_to_mesh_entry(&part.mesh, ident, &field, mid, opts, &stats, skip_conform: has_conform);
		if (modified_parts != null && (stats.verts_painted + stats.tris_added) > before)
		{
			modified_parts.push(part.name);
		}
	}

	foreach (&grp : scene.groups)
	{
		if (grp.hidden) continue;
		if (!name_in_list(grp.name, explicit_parts)) continue;
		sz before = stats.verts_painted + stats.tris_added;
		apply_seams_group_walk(&grp.group, ident, &field, &mesh_ids, opts, &stats, 0, skip_conform: has_conform);
		if (modified_parts != null && (stats.verts_painted + stats.tris_added) > before)
		{
			modified_parts.push(grp.name);
		}
	}

	sz dep_idx = 0;
	foreach (&rule : opts.rules)
	{
		if (rule.kind == DRIFT || rule.kind == CAP)
		{
			PolyMesh dep = build_deposit_for_rule(&field, opts, *rule, scene.allocator);
			if (dep.is_empty())
			{
				dep.free();
				continue;
			}
			String pname = unique_deposit_name_in_scene(scene, rule, dep_idx++);
			sz dep_faces = dep.faces.len();
			scene.set_part(pname, dep);
			if (modified_parts != null) modified_parts.push(scene.parts[scene.parts.len() - 1].name);
			stats.deposits_created++;
			stats.tris_added += dep_faces;
		}
		else if (rule.kind == LITTER)
		{
			List {SeamLitterPlacementSet} sets = build_seam_litter_sets(&field, opts, *rule, tmem);
			foreach (si, &ps : sets)
			{
				SceneInstanceSet inst;
				inst.init(scene.allocator, ps.proto_id);
				inst.transforms.reserve(ps.transforms.len());
				foreach (tr : ps.transforms) inst.transforms.push(tr);
				String iname = unique_litter_name_in_scene(scene, rule, si);
				scene.set_instance_set(iname, inst);
				if (modified_parts != null) modified_parts.push(scene.instances[scene.instances.len() - 1].name);
				stats.instances_placed += ps.transforms.len();
			}
		}
	}

	return stats;
}
