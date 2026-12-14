<*
 Crease-aware Catmull-Clark subdivision for arbitrary n-gon `PolyMesh` geometry.

 Supports smooth interior surfaces, open boundaries, dihedral-angle and explicit weighted
 creases propagated across iterations, multi-shell meshes, and per-face material preservation.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when subdivision receives invalid arguments or would exceed `MAX_SUBSURF_FACES`. *>
excuse INVALID_SUBSURF_ARGS, SUBSURF_LIMIT_EXCEEDED;

<* Maximum number of Catmull-Clark iterations allowed per `op_subsurf` call. *>
const int MAX_SUBSURF_LEVELS = 5;

<* Upper safety cap on subdivided face count to prevent runaway memory growth. *>
const sz MAX_SUBSURF_FACES = 250_000;

struct SubsurfEdge @local
{
	uint v0;         // smaller endpoint vertex index
	uint v1;         // larger endpoint vertex index
	sz face_a;       // first incident face index
	sz face_b;       // second incident face index (-1 if fewer than 2 faces)
	uint face_count; // incident face count (1 = boundary, 2 = interior, >2 = non-manifold)
	double weight;   // effective crease weight in `[0, 1]` (`1` for boundary/non-manifold)
	uint edge_vert;  // vertex index of E_e in the subdivided output mesh
}

struct SubsurfVertAccum @local
{
	Vec3d face_sum;
	Vec3d mid_sum;
	uint face_count;
	uint edge_count;
	uint sharp_count;
	uint sharp_n0;
	uint sharp_n1;
	double sharp_w0;
	double sharp_w1;
	double sharp_w2;
}

fn ulong subsurf_edge_key(uint a, uint b) @local @inline
{
	uint lo = a < b ? a : b;
	uint hi = a < b ? b : a;
	return ((ulong)lo << 32) | (ulong)hi;
}

fn bool subsurf_is_dihedral_creased(Vec3d na, Vec3d nb, double crease_angle_deg) @local @inline
{
	if (na.dot(na) <= 0.5 || nb.dot(nb) <= 0.5) return false;
	double cos_angle = math::clamp(na.dot(nb), -1.0, 1.0);
	double angle_deg = kmath::rad_to_deg(math::acos(cos_angle));
	return angle_deg >= crease_angle_deg - 1e-9;
}

fn void subsurf_accum_endpoint(SubsurfVertAccum[] vacc, uint v, uint other, Vec3d mid, double weight) @local @inline
{
	vacc[v].mid_sum += mid;
	vacc[v].edge_count++;
	if (weight <= 0.0) return;

	if (weight > vacc[v].sharp_w0)
	{
		vacc[v].sharp_w2 = vacc[v].sharp_w1;
		vacc[v].sharp_n1 = vacc[v].sharp_n0;
		vacc[v].sharp_w1 = vacc[v].sharp_w0;
		vacc[v].sharp_n0 = other;
		vacc[v].sharp_w0 = weight;
	}
	else if (weight > vacc[v].sharp_w1)
	{
		vacc[v].sharp_w2 = vacc[v].sharp_w1;
		vacc[v].sharp_n1 = other;
		vacc[v].sharp_w1 = weight;
	}
	else if (weight > vacc[v].sharp_w2)
	{
		vacc[v].sharp_w2 = weight;
	}
	vacc[v].sharp_count++;
}

// Predict the final face count across `levels` iterations without allocating geometry.
fn sz? subsurf_check_face_budget(PolyMesh* m, int levels) @local
{
	sz faces = 0;
	foreach (f : m.faces)
	{
		if (f.count < 3) continue;
		if (faces > MAX_SUBSURF_FACES - f.count) return SUBSURF_LIMIT_EXCEEDED~;
		faces += f.count;
	}
	if (faces == 0) return INVALID_SUBSURF_ARGS~;

	// Every iteration after the first splits each quad into 4 child quads.
	for (int lv = 1; lv < levels; lv++)
	{
		if (faces > MAX_SUBSURF_FACES / 4) return SUBSURF_LIMIT_EXCEEDED~;
		faces *= 4;
	}
	return faces;
}

// Execute a single n-gon Catmull-Clark iteration using `@pool()` for step-local scratch.
fn PolyMesh subsurf_step(
	PolyMesh* src,
	bool detect_angle_creases,
	double crease_angle_deg,
	Allocator allocator) @local => @pool()
{
	sz vert_count = src.verts.len();
	sz face_count = src.faces.len();
	bool has_uvs = src.uvs.len() == src.face_verts.len() && src.uvs.len() > 0;

	Vec3d[] face_pts = alloc::new_array(tmem, Vec3d, face_count);
	Vec3d[] face_normals = detect_angle_creases ? alloc::new_array(tmem, Vec3d, face_count) : {};
	SubsurfVertAccum[] vacc = alloc::new_array(tmem, SubsurfVertAccum, vert_count);
	uint[] corner_next_edge = alloc::new_array(tmem, uint, src.face_verts.len());

	List {SubsurfEdge} edges;
	edges.tinit(src.face_verts.len() / 2 + 16);
	HashMap {ulong, uint} edge_map;
	edge_map.tinit(src.face_verts.len() + 16);

	sz valid_faces = 0;
	sz next_faces = 0;

	for (sz fi = 0; fi < face_count; fi++)
	{
		Face f = src.faces[fi];
		if (f.count < 3) continue;
		valid_faces++;
		next_faces += f.count;

		uint[] loop = src.face_indices(fi);
		Vec3d centroid = { 0, 0, 0 };
		foreach (vi : loop) centroid += src.verts[vi];
		centroid /= (double)loop.len;
		face_pts[fi] = centroid;

		if (detect_angle_creases) face_normals[fi] = src.face_normal(fi);

		for (sz k = 0; k < loop.len; k++)
		{
			uint a = loop[k];
			uint b = loop[(k + 1) % loop.len];
			vacc[a].face_sum += centroid;
			vacc[a].face_count++;

			ulong key = subsurf_edge_key(a, b);
			uint ei;
			if (try existing = edge_map[key])
			{
				ei = existing;
				SubsurfEdge* e = &edges[ei];
				if (e.face_count == 1) e.face_b = fi;
				e.face_count++;
			}
			else
			{
				ei = (uint)edges.len();
				uint lo = a < b ? a : b;
				uint hi = a < b ? b : a;
				edges.push({
					.v0 = lo,
					.v1 = hi,
					.face_a = fi,
					.face_b = -1,
					.face_count = 1,
				});
				edge_map[key] = ei;
			}
			corner_next_edge[f.start + k] = ei;
		}
	}

	// Resolve effective crease weights and accumulate per-vertex midpoints/sharp links.
	foreach (&e : edges)
	{
		if (e.face_count != 2)
		{
			e.weight = 1.0;
		}
		else if (detect_angle_creases && subsurf_is_dihedral_creased(
			face_normals[e.face_a], face_normals[e.face_b], crease_angle_deg))
		{
			e.weight = 1.0;
		}
		else
		{
			e.weight = src.edge_crease(e.v0, e.v1);
		}

		if (e.v0 != e.v1)
		{
			Vec3d mid = (src.verts[e.v0] + src.verts[e.v1]) * 0.5;
			subsurf_accum_endpoint(vacc, e.v0, e.v1, mid, e.weight);
			subsurf_accum_endpoint(vacc, e.v1, e.v0, mid, e.weight);
		}
	}

	PolyMesh out;
	out.init(allocator);
	out.smooth_shading = src.smooth_shading;
	out.smooth_angle_deg = src.smooth_angle_deg;
	out.pivot = src.pivot;
	out.copy_regions_from(src);

	out.verts.reserve(vert_count + edges.len() + valid_faces);
	out.faces.reserve(next_faces);
	out.face_verts.reserve(next_faces * 4);
	if (has_uvs) out.uvs.reserve(next_faces * 4);

	// Updated original vertices preserve indices `0..vert_count-1`.
	for (sz vi = 0; vi < vert_count; vi++)
	{
		Vec3d v = src.verts[vi];
		SubsurfVertAccum acc = vacc[vi];
		Vec3d updated = v;

		if (acc.face_count > 0 && acc.edge_count > 0)
		{
			double n = (double)acc.face_count;
			Vec3d avg_f = acc.face_sum / n;
			Vec3d avg_m = acc.mid_sum / (double)acc.edge_count;
			Vec3d smooth = (avg_f + 2.0 * avg_m + (n - 3.0) * v) / n;

			if (acc.sharp_count == 0)
			{
				updated = smooth;
			}
			else
			{
				// Full-sharp rules: two creases follow their neighbors; one or >=3 pin
				// (dart/corner). Relative balance and extra-edge suppression keep partial
				// weights continuous as edges cross zero.
				Vec3d sharp_pos = v;
				if (acc.sharp_count >= 2 && acc.sharp_w0 + acc.sharp_w1 > 0.0)
				{
					double wsum = acc.sharp_w0 + acc.sharp_w1;
					Vec3d neighbor = (src.verts[acc.sharp_n0] * acc.sharp_w0
						+ src.verts[acc.sharp_n1] * acc.sharp_w1) / wsum;
					double crease_factor = 0.25 * (2.0 * acc.sharp_w1 / wsum);
					if (acc.sharp_count >= 3)
					{
						double extra = 2.0 * acc.sharp_w2 / wsum;
						crease_factor *= 1.0 - math::min(extra, 1.0);
					}
					sharp_pos = v + (neighbor - v) * crease_factor;
				}
				double blend = acc.sharp_w0;
				if (blend >= 1.0)
				{
					updated = sharp_pos;
				}
				else if (blend <= 0.0)
				{
					updated = smooth;
				}
				else
				{
					updated = smooth + (sharp_pos - smooth) * blend;
				}
			}
		}

		out.verts.push(updated);
	}

	foreach (&e : edges)
	{
		Vec3d p0 = src.verts[e.v0];
		Vec3d p1 = src.verts[e.v1];
		Vec3d sharp = (p0 + p1) * 0.5;
		Vec3d ep = sharp;
		if (e.face_count == 2 && e.weight < 1.0)
		{
			Vec3d smooth = (p0 + p1 + face_pts[e.face_a] + face_pts[e.face_b]) * 0.25;
			ep = e.weight <= 0.0 ? smooth : smooth + (sharp - smooth) * e.weight;
		}
		e.edge_vert = out.add_vert(ep);

		// Child half-edges inherit the crease weight for later levels and the returned mesh.
		if (e.face_count == 2 && e.weight > 0.0)
		{
			out.set_edge_crease(e.v0, e.edge_vert, e.weight);
			out.set_edge_crease(e.edge_vert, e.v1, e.weight);
		}
	}

	uint[] face_vert_idx = alloc::new_array(tmem, uint, face_count);
	for (sz fi = 0; fi < face_count; fi++)
	{
		if (src.faces[fi].count < 3) continue;
		face_vert_idx[fi] = out.add_vert(face_pts[fi]);
	}

	for (sz fi = 0; fi < face_count; fi++)
	{
		Face f = src.faces[fi];
		if (f.count < 3) continue;

		uint[] loop = src.face_indices(fi);
		uint f_vert = face_vert_idx[fi];

		Vec2f face_uv = { 0, 0 };
		if (has_uvs)
		{
			for (sz k = 0; k < f.count; k++) face_uv += src.uvs[f.start + k];
			face_uv /= (float)f.count;
		}

		for (sz k = 0; k < f.count; k++)
		{
			sz prev_k = k == 0 ? f.count - 1 : k - 1;
			sz next_k = k + 1 == f.count ? 0 : k + 1;
			uint v_cur = loop[k];
			uint e_next = edges[corner_next_edge[f.start + k]].edge_vert;
			uint e_prev = edges[corner_next_edge[f.start + prev_k]].edge_vert;

			out.add_face({ v_cur, e_next, f_vert, e_prev }, f.material, f.smooth_mode, f.smooth_angle_deg, f.uv_weight, f.region_id);

			if (has_uvs)
			{
				Vec2f uv_cur = src.uvs[f.start + k];
				Vec2f uv_next = (uv_cur + src.uvs[f.start + next_k]) * 0.5f;
				Vec2f uv_prev = (uv_cur + src.uvs[f.start + prev_k]) * 0.5f;
				out.uvs.push(uv_cur);
				out.uvs.push(uv_next);
				out.uvs.push(face_uv);
				out.uvs.push(uv_prev);
			}
		}
	}

	return out;
}

<*
 Subdivide `m` using `levels` iterations of crease-aware Catmull-Clark subdivision.

 Preserves per-face materials, `smooth_shading`, `smooth_angle_deg`, `pivot`, and optional
 per-corner UVs. When `crease` is true, interior edges whose exterior dihedral angle is at
 least `crease_angle_deg` are marked sharp. Explicit per-edge crease weights are always
 honored, blended smoothly against the smooth rule, and propagated to child edges in the
 returned mesh.

 @param [&in] m : "Non-empty source mesh"
 @param levels : "Subdivision iterations (`1..MAX_SUBSURF_LEVELS`)"
 @param crease : "Preserve sharp edges meeting or exceeding `crease_angle_deg`"
 @param crease_angle_deg : "Exterior dihedral crease threshold in degrees (`0..180`)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned subdivided quad mesh"
 @return? INVALID_SUBSURF_ARGS, SUBSURF_LIMIT_EXCEEDED
*>
fn PolyMesh? op_subsurf(
	PolyMesh* m,
	int levels = 1,
	bool crease = false,
	double crease_angle_deg = 45.0,
	Allocator allocator = mem)
{
	if (levels < 1 || levels > MAX_SUBSURF_LEVELS) return INVALID_SUBSURF_ARGS~;
	if (m.verts.len() == 0 || m.faces.len() == 0) return INVALID_SUBSURF_ARGS~;
	if (!math::is_finite(crease_angle_deg) || crease_angle_deg < 0.0 || crease_angle_deg > 180.0)
	{
		return INVALID_SUBSURF_ARGS~;
	}

	(void)subsurf_check_face_budget(m, levels)!;

	PolyMesh cur = subsurf_step(m, crease, crease_angle_deg, allocator);
	for (int lv = 1; lv < levels; lv++)
	{
		PolyMesh next = subsurf_step(&cur, false, crease_angle_deg, allocator);
		cur.free();
		cur = next;
	}

	return cur;
}
