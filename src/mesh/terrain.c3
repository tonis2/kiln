<*
 Heightfield terrain generation, curve carving, and procedural per-vertex color painting.
*>
module kiln::mesh;

import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned by `prim_heightfield` for invalid dimensions, segment counts, image bounds, or thickness. *>
excuse INVALID_TERRAIN_ARGS;

<* Target RGBA channel selection for `op_paint_vcolor`. *>
enum VColorChannel : char
{
	R,
	G,
	B,
	A,
	RGBA,
}

<* Procedural scalar/color source for `op_paint_vcolor`. *>
enum VColorSource : char
{
	SLOPE,
	HEIGHT,
	CURVE,
	NOISE,
	TAG,
	AO,
	CONSTANT,
	IMAGE,
	CONTACT,
	SKY,
}

<* Channel blending operator for `op_paint_vcolor`. *>
enum VColorBlend : char
{
	REPLACE,
	MAX,
	ADD,
	MUL,
}

<* Top-surface cell triangulation mode for `prim_heightfield`. *>
enum HeightfieldDiagonal : char
{
	QUAD,
	POS_X_POS_Z,
	POS_X_NEG_Z,
}

<* Parameters controlling a single `op_paint_vcolor` pass. *>
struct PaintVColorOpts
{
	VColorChannel channel;
	VColorSource source;
	VColorBlend blend;
	double strength;
	bool invert;
	int blur;               // Laplacian smoothing passes, clamped to 0..8
	double min_deg;         // `SLOPE`: lower angle threshold from +Y in degrees
	double max_deg;         // `SLOPE`: upper angle threshold from +Y in degrees
	double min_y;           // `HEIGHT`: lower elevation threshold in meters
	double max_y;           // `HEIGHT`: upper elevation threshold in meters
	Vec3d[] path;           // `CURVE`: borrowed polyline vertices in meters
	double width;           // `CURVE`: full inner band width in meters
	double falloff;         // `CURVE`: smooth fade distance outside `width * 0.5`
	bool curve_3d;          // `CURVE`: measure 3D distance when true, XZ distance when false
	double freq;            // `NOISE`: world-space frequency multiplier
	int octaves;            // `NOISE`: fBM octave count (clamped to 1..8)
	uint seed;              // `NOISE`: deterministic seed
	double lo;              // `NOISE`: lower smoothstep threshold
	double hi;              // `NOISE`: upper smoothstep threshold
	RegionId tag_region_id; // `TAG`: 1-based region id (`0` falls back to `face_mask`)
	double radius;          // `AO`: occlusion falloff radius in meters
	float value;            // `CONSTANT`: scalar value for single-channel / non-RGBA modes
	Vec4f color;            // `CONSTANT` + `RGBA`: source RGBA color
	char[] img_rgba;        // `IMAGE`: borrowed row-major linear RGBA8 buffer
	uint img_w;             // `IMAGE`: image width in pixels
	uint img_h;             // `IMAGE`: image height in pixels
	Vec4d img_uv_rect;      // `IMAGE`: sub-rect `(u0, v0, u1, v1)` (defaults to full image when zero-area)
	bool has_img_bounds;    // `IMAGE`: use `img_bounds` `(min_x, min_z, max_x, max_z)` instead of mesh AABB
	Vec4d img_bounds;       // `IMAGE`: explicit world XZ bounds `(min_x, min_z, max_x, max_z)`
	SceneContactField* contact_field; // `CONTACT`/`SKY`: borrowed world-space contact field
	int contact_exclude_mesh_id;      // `CONTACT`: mesh id to ignore (`-1` skips none)
	String contact_tag;     // `CONTACT`: optional neighbor tag filter
	double reach;           // `CONTACT`: reach distance in meters (falls back to `radius` when `<= 0`)
	double climb;           // `CONTACT`: additional distance/climb fraction
	Vec3d wind;             // `CONTACT`: horizontal wind travel direction
	double lee;             // `CONTACT`: leeward multiplier (`<= 0` defaults to `1.0`)
	double windward;        // `CONTACT`: windward multiplier (`<= 0` defaults to `1.0`)
	double overhang;        // `CONTACT`: overhang multiplier (`< 0` defaults to `1.0`)
	int sky_rays;           // `SKY`: upper-hemisphere sample count (`<= 0` defaults to `SEAM_DEFAULT_SKY_RAYS`)
}

struct PolylineHit @local
{
	Vec3d closest;
	double dist;
	double side_d;
}

struct VertAdj @private
{
	sz[] offsets;
	uint[] neighbors;
}

const int MAX_HEIGHTFIELD_SEGS @local = 2048;

fn double sample_height_img_bilinear(float[] img, uint img_w, uint img_h, double u, double v) @local
{
	double fx = math::clamp(u, 0.0, 1.0) * (double)(img_w - 1);
	double fz = math::clamp(v, 0.0, 1.0) * (double)(img_h - 1);
	uint x0 = (uint)math::floor(fx);
	uint z0 = (uint)math::floor(fz);
	uint x1 = x0 + 1 < img_w ? x0 + 1 : x0;
	uint z1 = z0 + 1 < img_h ? z0 + 1 : z0;
	double tx = fx - (double)x0;
	double tz = fz - (double)z0;

	double h00 = (double)img[(sz)z0 * (sz)img_w + (sz)x0];
	double h10 = (double)img[(sz)z0 * (sz)img_w + (sz)x1];
	double h01 = (double)img[(sz)z1 * (sz)img_w + (sz)x0];
	double h11 = (double)img[(sz)z1 * (sz)img_w + (sz)x1];
	double row0 = h00 + (h10 - h00) * tx;
	double row1 = h01 + (h11 - h01) * tx;
	return math::clamp(row0 + (row1 - row0) * tz, 0.0, 1.0);
}

fn void push_quad_uvs(PolyMesh* m, Vec2f u0, Vec2f u1, Vec2f u2, Vec2f u3) @local @inline
{
	m.uvs.push(u0);
	m.uvs.push(u1);
	m.uvs.push(u2);
	m.uvs.push(u3);
}

fn void push_tri_uvs(PolyMesh* m, Vec2f u0, Vec2f u1, Vec2f u2) @local @inline
{
	m.uvs.push(u0);
	m.uvs.push(u1);
	m.uvs.push(u2);
}

fn PolylineHit closest_on_polyline(Vec3d p, Vec3d[] path, bool use_3d) @local
{
	if (path.len == 1)
	{
		Vec3d q = path[0];
		double dx = p.x - q.x;
		double dy = use_3d ? (p.y - q.y) : 0.0;
		double dz = p.z - q.z;
		double dist = math::sqrt(dx * dx + dy * dy + dz * dz);
		return { .closest = q, .dist = dist, .side_d = dist };
	}

	double best_d2 = double::max;
	Vec3d best_q = path[0];
	double best_side_d = 0.0;

	for (sz i = 0; i + 1 < path.len; i++)
	{
		Vec3d a = path[i];
		Vec3d b = path[i + 1];
		double abx = b.x - a.x;
		double aby = use_3d ? (b.y - a.y) : 0.0;
		double abz = b.z - a.z;
		double len_sq = abx * abx + aby * aby + abz * abz;
		double t = 0.0;
		if (len_sq > 1e-24)
		{
			double apx = p.x - a.x;
			double apy = use_3d ? (p.y - a.y) : 0.0;
			double apz = p.z - a.z;
			t = math::clamp((apx * abx + apy * aby + apz * abz) / len_sq, 0.0, 1.0);
		}
		Vec3d q = a + (b - a) * t;
		double dx = p.x - q.x;
		double dy = use_3d ? (p.y - q.y) : 0.0;
		double dz = p.z - q.z;
		double d2 = dx * dx + dy * dy + dz * dz;
		if (d2 < best_d2)
		{
			best_d2 = d2;
			best_q = q;
			double xz_len_sq = abx * abx + abz * abz;
			if (xz_len_sq > 1e-24)
			{
				double inv = 1.0 / math::sqrt(xz_len_sq);
				double tx = abx * inv;
				double tz = abz * inv;
				best_side_d = -tz * (p.x - q.x) + tx * (p.z - q.z);
			}
			else
			{
				best_side_d = 0.0;
			}
		}
	}

	return { .closest = best_q, .dist = math::sqrt(best_d2), .side_d = best_side_d };
}

fn VertAdj build_vert_adj(PolyMesh* m) @private
{
	sz nv = m.verts.len();
	sz[] offsets = alloc::new_array(tmem, sz, nv + 1);
	if (nv == 0 || m.faces.len() == 0)
	{
		return { .offsets = offsets, .neighbors = {} };
	}

	HashMap {ulong, bool} seen;
	seen.tinit(m.face_verts.len() + 16);
	foreach (f : m.faces)
	{
		for (sz k = 0; k < f.count; k++)
		{
			uint a = m.face_verts[f.start + k];
			uint b = m.face_verts[f.start + (k + 1) % f.count];
			if (a == b || a >= (usz)nv || b >= (usz)nv) continue;
			ulong key = undirected_edge_key(a, b);
			if (seen.has_key(key)) continue;
			seen[key] = true;
			offsets[a + 1]++;
			offsets[b + 1]++;
		}
	}
	for (sz i = 0; i < nv; i++) offsets[i + 1] += offsets[i];

	uint[] neighbors = offsets[nv] > 0 ? alloc::new_array(tmem, uint, offsets[nv]) : {};
	sz[] cursor = alloc::new_array(tmem, sz, nv);
	for (sz i = 0; i < nv; i++) cursor[i] = offsets[i];

	seen.@each_entry(; entry)
	{
		uint a = (uint)(entry.key >> 32);
		uint b = (uint)entry.key;
		neighbors[cursor[a]++] = b;
		neighbors[cursor[b]++] = a;
	};
	return { .offsets = offsets, .neighbors = neighbors };
}

fn Vec3d[] compute_vertex_normals(PolyMesh* m) @private
{
	sz nv = m.verts.len();
	Vec3d[] vnorms = alloc::new_array(tmem, Vec3d, nv);
	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		Vec3d n = m.face_normal(fi);
		double area = m.face_area(fi);
		Vec3d wn = n * area;
		foreach (vi : m.face_indices(fi))
		{
			vnorms[vi] += wn;
		}
	}
	foreach (&vn : vnorms) *vn = kmath::vec3d_safe_norm(*vn);
	return vnorms;
}

fn void compute_vertex_ao_with_adj(PolyMesh* m, VertAdj* adj, double radius, double[] out_ao) @local
{
	sz nv = m.verts.len();
	Vec3d[] vnorms = compute_vertex_normals(m);
	double rad = math::is_finite(radius) && radius > 1e-6 ? radius : 1.0;
	int[] visit_stamp = alloc::new_array(tmem, int, nv);
	uint[] ring1 = alloc::new_array(tmem, uint, nv);
	int cur_stamp = 1;

	for (sz vi = 0; vi < nv; vi++, cur_stamp++)
	{
		Vec3d vn = vnorms[vi];
		if (vn.dot(vn) <= 0.5) vn = { 0.0, 1.0, 0.0 };
		Vec3d p0 = m.verts[vi];
		visit_stamp[vi] = cur_stamp;

		double occ_sum = 0.0;
		double w_sum = 0.0;
		sz r1_len = 0;

		for (sz ei = adj.offsets[vi]; ei < adj.offsets[vi + 1]; ei++)
		{
			uint u = adj.neighbors[ei];
			if (visit_stamp[u] == cur_stamp) continue;
			visit_stamp[u] = cur_stamp;
			ring1[r1_len++] = u;

			Vec3d delta = m.verts[(sz)u] - p0;
			double dist = math::sqrt(delta.dot(delta));
			if (dist <= 1e-9 || dist >= rad) continue;
			double att = 1.0 - dist / rad;
			double proj = (delta / dist).dot(vn);
			if (proj > 0.0) occ_sum += proj * att;
			w_sum += att;
		}

		for (sz ri = 0; ri < r1_len; ri++)
		{
			uint r1 = ring1[ri];
			for (sz ei = adj.offsets[r1]; ei < adj.offsets[r1 + 1]; ei++)
			{
				uint u = adj.neighbors[ei];
				if (visit_stamp[u] == cur_stamp) continue;
				visit_stamp[u] = cur_stamp;

				Vec3d delta = m.verts[(sz)u] - p0;
				double dist = math::sqrt(delta.dot(delta));
				if (dist <= 1e-9 || dist >= rad) continue;
				double att = 1.0 - dist / rad;
				double proj = (delta / dist).dot(vn);
				if (proj > 0.0) occ_sum += proj * att;
				w_sum += att;
			}
		}

		out_ao[vi] = w_sum > 1e-12 ? math::clamp((occ_sum / w_sum) * 2.0, 0.0, 1.0) : 0.0;
	}
}

fn void blur_vertex_weights(sz nv, VertAdj* adj, int blur_passes, double[] weights) @private
{
	double[] tmp = alloc::new_array(tmem, double, nv);
	for (int pass = 0; pass < blur_passes; pass++)
	{
		for (sz vi = 0; vi < nv; vi++)
		{
			sz start = adj.offsets[vi];
			sz end = adj.offsets[vi + 1];
			double sum = weights[vi];
			for (sz ei = start; ei < end; ei++) sum += weights[adj.neighbors[ei]];
			tmp[vi] = sum / (double)(1 + end - start);
		}
		for (sz vi = 0; vi < nv; vi++) weights[vi] = tmp[vi];
	}
}

<*
 Compute per-vertex 2-ring concavity ambient occlusion in `[0, 1]` (`0` = open, `1` = occluded),
 with optional Laplacian smoothing passes.

 @param [&in] m : "Target mesh"
 @param radius : "Occlusion falloff radius in meters (values `<= 1e-6` or non-finite default to `1.0`)"
 @param blur : "Laplacian smoothing passes (clamped to `0..8`)"
 @param [out] out_ao : "Output occlusion buffer (`len >= m.verts.len()`)"
 @require out_ao.len >= m.verts.len() : "Output AO buffer too small"
*>
fn void compute_vertex_ao(PolyMesh* m, double radius, int blur, double[] out_ao) => @pool()
{
	sz nv = m.verts.len();
	if (m.is_empty() || nv == 0)
	{
		for (sz vi = 0; vi < nv; vi++) out_ao[vi] = 0.0;
		return;
	}

	VertAdj adj = build_vert_adj(m);
	double[] weights = alloc::new_array(tmem, double, nv);
	compute_vertex_ao_with_adj(m, &adj, radius, weights);

	int blur_passes = math::clamp(blur, 0, 8);
	if (blur_passes > 0) blur_vertex_weights(nv, &adj, blur_passes, weights);

	for (sz vi = 0; vi < nv; vi++) out_ao[vi] = weights[vi];
}

fn float blend_vcolor_channel(float dst, float src, VColorBlend mode) @private @inline
{
	float out;
	switch (mode)
	{
		case REPLACE: out = src;
		case MAX:     out = math::max(dst, src);
		case ADD:     out = dst + src;
		case MUL:     out = dst * src;
	}
	return math::clamp(out, 0.0f, 1.0f);
}

fn Vec4f sample_rgba_img_bilinear(char[] rgba, uint img_w, uint img_h, double u, double v) @local
{
	const float INV255 = 1.0f / 255.0f;
	double fx = math::clamp(u, 0.0, 1.0) * (double)(img_w - 1);
	double fz = math::clamp(v, 0.0, 1.0) * (double)(img_h - 1);
	uint x0 = (uint)math::floor(fx);
	uint z0 = (uint)math::floor(fz);
	uint x1 = x0 + 1 < img_w ? x0 + 1 : x0;
	uint z1 = z0 + 1 < img_h ? z0 + 1 : z0;
	float tx = (float)(fx - (double)x0);
	float tz = (float)(fz - (double)z0);
	sz s00 = ((sz)z0 * (sz)img_w + (sz)x0) * 4;
	sz s10 = ((sz)z0 * (sz)img_w + (sz)x1) * 4;
	sz s01 = ((sz)z1 * (sz)img_w + (sz)x0) * 4;
	sz s11 = ((sz)z1 * (sz)img_w + (sz)x1) * 4;
	float[4] res;
	for (sz c = 0; c < 4; c++)
	{
		float v00 = (float)rgba[s00 + c] * INV255;
		float v10 = (float)rgba[s10 + c] * INV255;
		float v01 = (float)rgba[s01 + c] * INV255;
		float v11 = (float)rgba[s11 + c] * INV255;
		float r0 = v00 + (v10 - v00) * tx;
		float r1 = v01 + (v11 - v01) * tx;
		res[c] = math::clamp(r0 + (r1 - r0) * tz, 0.0f, 1.0f);
	}
	return { res[0], res[1], res[2], res[3] };
}

<*
 Generate a centered XZ heightfield grid from either a normalized `[0, 1]` height image
 (bilinearly sampled) or procedural 2D fBM/ridged noise.

 When `solid` is true, perimeter skirts and a matching bottom grid close the mesh into a
 watertight CCW slab whose bottom plane sits at `min_h - thickness`.

 @param [&inout] allocator : "Owner allocator for the returned mesh"
 @param w : "Terrain width along X in meters (> 0)"
 @param d : "Terrain depth along Z in meters (> 0)"
 @param segs_x : "Grid subdivisions along X (1..2048)"
 @param segs_z : "Grid subdivisions along Z (1..2048)"
 @param amp : "Height multiplier in meters (finite)"
 @param freq : "Procedural noise frequency multiplier (>= 0, finite)"
 @param octaves : "Noise octave count (clamped to 1..8)"
 @param seed : "Deterministic noise seed"
 @param ridged : "Use ridged multifractal noise when true, standard fBM when false"
 @param [in] height_img : "Optional row-major heightmap in `[0, 1]`; empty selects procedural noise"
 @param img_w : "Heightmap width in pixels (required when `height_img` is non-empty)"
 @param img_h : "Heightmap height in pixels (required when `height_img` is non-empty)"
 @param thickness : "Slab thickness below minimum terrain elevation when `solid` is true (> 0)"
 @param solid : "Emit a watertight closed slab when true, or an open top surface when false"
 @param has_range : "Map image samples across `[min_y, max_y]` instead of `[0, amp]`"
 @param min_y : "Lower elevation bound in meters when `has_range` is true"
 @param max_y : "Upper elevation bound in meters when `has_range` is true"
 @param uv_unit : "Emit normalized `[0, 1]` top UVs instead of metric `[0, w] x [0, d]`"
 @param uv_rect : "Sub-rect `(u0, v0, u1, v1)` sampled from `height_img`"
 @param diagonal : "Top-surface cell mode: quads, or fixed `+x+z` / `+x-z` triangles"

 @return "Owned heightfield mesh with metric or unit UVs"
 @return? INVALID_TERRAIN_ARGS
*>
fn PolyMesh? prim_heightfield(
	Allocator allocator,
	double w,
	double d,
	int segs_x,
	int segs_z,
	double amp,
	double freq,
	int octaves,
	uint seed,
	bool ridged,
	float[] height_img,
	uint img_w,
	uint img_h,
	double thickness,
	bool solid,
	bool has_range = false,
	double min_y = 0.0,
	double max_y = 1.0,
	bool uv_unit = false,
	Vec4d uv_rect = { 0.0, 0.0, 1.0, 1.0 },
	HeightfieldDiagonal diagonal = QUAD)
{
	if (!math::is_finite(w) || !math::is_finite(d) || w <= 0.0 || d <= 0.0)
	{
		return INVALID_TERRAIN_ARGS~;
	}
	if (segs_x < 1 || segs_z < 1 || segs_x > MAX_HEIGHTFIELD_SEGS || segs_z > MAX_HEIGHTFIELD_SEGS)
	{
		return INVALID_TERRAIN_ARGS~;
	}
	if (!math::is_finite(amp) || !math::is_finite(freq) || freq < 0.0 || !math::is_finite(thickness))
	{
		return INVALID_TERRAIN_ARGS~;
	}
	if (solid && thickness <= 0.0) return INVALID_TERRAIN_ARGS~;

	bool use_img = height_img.len > 0;
	if (use_img && (img_w == 0 || img_h == 0 || (sz)img_w * (sz)img_h > height_img.len))
	{
		return INVALID_TERRAIN_ARGS~;
	}

	sz nx = (sz)segs_x + 1;
	sz nz = (sz)segs_z + 1;
	sz top_count = nx * nz;
	sz top_cell_faces = diagonal == QUAD ? 1 : 2;
	sz top_faces = (sz)segs_x * (sz)segs_z * top_cell_faces;
	sz skirt_faces = solid ? (sz)(2 * (segs_x + segs_z)) : 0;
	sz total_verts = solid ? (top_count * 2) : top_count;
	sz total_faces = solid ? (top_faces + (sz)segs_x * (sz)segs_z + skirt_faces) : top_faces;

	PolyMesh m;
	m.init(allocator);
	m.verts.reserve(total_verts);
	m.faces.reserve(total_faces);
	m.face_verts.reserve(total_faces * 4);
	m.uvs.reserve(total_faces * 4);

	double half_w = w * 0.5;
	double half_d = d * 0.5;
	double min_h = double::max;
	int oct = math::clamp(octaves, 1, 8);

	for (sz iz = 0; iz < nz; iz++)
	{
		double v = (double)iz / (double)segs_z;
		double z = -half_d + d * v;
		for (sz ix = 0; ix < nx; ix++)
		{
			double u = (double)ix / (double)segs_x;
			double x = -half_w + w * u;
			double h;
			if (use_img)
			{
				double iu = uv_rect.x + u * (uv_rect.z - uv_rect.x);
				double iv = uv_rect.y + v * (uv_rect.w - uv_rect.y);
				double sample = sample_height_img_bilinear(height_img, img_w, img_h, iu, iv);
				h = has_range ? (min_y + sample * (max_y - min_y)) : (sample * amp);
			}
			else
			{
				Vec3f sp = { (float)(x * freq), 0.0f, (float)(z * freq) };
				float n = ridged ? kmath::ridged3(sp, oct, seed) : kmath::fbm3(sp, oct, seed);
				h = (double)n * amp;
			}
			if (h < min_h) min_h = h;
			(void)m.add_vert({ x, h, z });
		}
	}

	double base_y = min_h - thickness;
	uint bot_base = (uint)top_count;
	if (solid)
	{
		for (sz iz = 0; iz < nz; iz++)
		{
			double z = -half_d + d * ((double)iz / (double)segs_z);
			for (sz ix = 0; ix < nx; ix++)
			{
				double x = -half_w + w * ((double)ix / (double)segs_x);
				(void)m.add_vert({ x, base_y, z });
			}
		}
	}

	// Top surface cells wound CCW for +Y outward normal.
	for (sz iz = 0; iz < (sz)segs_z; iz++)
	{
		for (sz ix = 0; ix < (sz)segs_x; ix++)
		{
			uint a = (uint)(iz * nx + ix);
			uint b = (uint)((iz + 1) * nx + ix);
			uint c = (uint)((iz + 1) * nx + ix + 1);
			uint e = (uint)(iz * nx + ix + 1);
			Vec3d va = m.verts[(sz)a];
			Vec3d vb = m.verts[(sz)b];
			Vec3d vc = m.verts[(sz)c];
			Vec3d ve = m.verts[(sz)e];
			Vec2f uv_a;
			Vec2f uv_b;
			Vec2f uv_c;
			Vec2f uv_e;
			if (uv_unit)
			{
				uv_a = { (float)((va.x + half_w) / w), (float)((va.z + half_d) / d) };
				uv_b = { (float)((vb.x + half_w) / w), (float)((vb.z + half_d) / d) };
				uv_c = { (float)((vc.x + half_w) / w), (float)((vc.z + half_d) / d) };
				uv_e = { (float)((ve.x + half_w) / w), (float)((ve.z + half_d) / d) };
			}
			else
			{
				uv_a = { (float)(va.x + half_w), (float)(va.z + half_d) };
				uv_b = { (float)(vb.x + half_w), (float)(vb.z + half_d) };
				uv_c = { (float)(vc.x + half_w), (float)(vc.z + half_d) };
				uv_e = { (float)(ve.x + half_w), (float)(ve.z + half_d) };
			}
			switch (diagonal)
			{
				case QUAD:
					uint[4] q = { a, b, c, e };
					m.add_face(q[..]);
					push_quad_uvs(&m, uv_a, uv_b, uv_c, uv_e);
				case POS_X_POS_Z:
					uint[3] t0 = { a, b, c };
					uint[3] t1 = { a, c, e };
					m.add_face(t0[..]);
					push_tri_uvs(&m, uv_a, uv_b, uv_c);
					m.add_face(t1[..]);
					push_tri_uvs(&m, uv_a, uv_c, uv_e);
				case POS_X_NEG_Z:
					uint[3] t0 = { a, b, e };
					uint[3] t1 = { b, c, e };
					m.add_face(t0[..]);
					push_tri_uvs(&m, uv_a, uv_b, uv_e);
					m.add_face(t1[..]);
					push_tri_uvs(&m, uv_b, uv_c, uv_e);
			}
		}
	}

	if (solid)
	{
		// Bottom grid matches top topology so every quad is convex and strictly 2-manifold.
		for (sz iz = 0; iz < (sz)segs_z; iz++)
		{
			for (sz ix = 0; ix < (sz)segs_x; ix++)
			{
				uint a = bot_base + (uint)(iz * nx + ix);
				uint b = bot_base + (uint)(iz * nx + ix + 1);
				uint c = bot_base + (uint)((iz + 1) * nx + ix + 1);
				uint e = bot_base + (uint)((iz + 1) * nx + ix);
				uint[4] q = { a, b, c, e };
				m.add_face(q[..]);
				Vec3d va = m.verts[(sz)a];
				Vec3d vb = m.verts[(sz)b];
				Vec3d vc = m.verts[(sz)c];
				Vec3d ve = m.verts[(sz)e];
				push_quad_uvs(
					&m,
					{ (float)(va.x + half_w), (float)(va.z + half_d) },
					{ (float)(vb.x + half_w), (float)(vb.z + half_d) },
					{ (float)(vc.x + half_w), (float)(vc.z + half_d) },
					{ (float)(ve.x + half_w), (float)(ve.z + half_d) });
			}
		}

		// Back (-Z) and front (+Z) skirt walls.
		for (sz ix = 0; ix < (sz)segs_x; ix++)
		{
			uint t0 = (uint)ix;
			uint t1 = (uint)(ix + 1);
			uint b0 = bot_base + t0;
			uint b1 = bot_base + t1;
			uint[4] q_back = { t0, t1, b1, b0 };
			m.add_face(q_back[..]);
			push_quad_uvs(
				&m,
				{ (float)(m.verts[(sz)t0].x + half_w), (float)(m.verts[(sz)t0].y - base_y) },
				{ (float)(m.verts[(sz)t1].x + half_w), (float)(m.verts[(sz)t1].y - base_y) },
				{ (float)(m.verts[(sz)b1].x + half_w), 0.0f },
				{ (float)(m.verts[(sz)b0].x + half_w), 0.0f });

			sz row = (sz)segs_z * nx;
			uint ft0 = (uint)(row + ix);
			uint ft1 = (uint)(row + ix + 1);
			uint fb0 = bot_base + ft0;
			uint fb1 = bot_base + ft1;
			uint[4] q_front = { ft1, ft0, fb0, fb1 };
			m.add_face(q_front[..]);
			push_quad_uvs(
				&m,
				{ (float)(m.verts[(sz)ft1].x + half_w), (float)(m.verts[(sz)ft1].y - base_y) },
				{ (float)(m.verts[(sz)ft0].x + half_w), (float)(m.verts[(sz)ft0].y - base_y) },
				{ (float)(m.verts[(sz)fb0].x + half_w), 0.0f },
				{ (float)(m.verts[(sz)fb1].x + half_w), 0.0f });
		}

		// Left (-X) and right (+X) skirt walls.
		for (sz iz = 0; iz < (sz)segs_z; iz++)
		{
			uint lt0 = (uint)(iz * nx);
			uint lt1 = (uint)((iz + 1) * nx);
			uint lb0 = bot_base + lt0;
			uint lb1 = bot_base + lt1;
			uint[4] q_left = { lt1, lt0, lb0, lb1 };
			m.add_face(q_left[..]);
			push_quad_uvs(
				&m,
				{ (float)(m.verts[(sz)lt1].z + half_d), (float)(m.verts[(sz)lt1].y - base_y) },
				{ (float)(m.verts[(sz)lt0].z + half_d), (float)(m.verts[(sz)lt0].y - base_y) },
				{ (float)(m.verts[(sz)lb0].z + half_d), 0.0f },
				{ (float)(m.verts[(sz)lb1].z + half_d), 0.0f });

			uint rt0 = (uint)(iz * nx + (sz)segs_x);
			uint rt1 = (uint)((iz + 1) * nx + (sz)segs_x);
			uint rb0 = bot_base + rt0;
			uint rb1 = bot_base + rt1;
			uint[4] q_right = { rt0, rt1, rb1, rb0 };
			m.add_face(q_right[..]);
			push_quad_uvs(
				&m,
				{ (float)(m.verts[(sz)rt0].z + half_d), (float)(m.verts[(sz)rt0].y - base_y) },
				{ (float)(m.verts[(sz)rt1].z + half_d), (float)(m.verts[(sz)rt1].y - base_y) },
				{ (float)(m.verts[(sz)rb1].z + half_d), 0.0f },
				{ (float)(m.verts[(sz)rb0].z + half_d), 0.0f });
		}
	}

	m.uvs_auto = m.has_uvs();
	return m;
}

<*
 Carve or flatten a terrain mesh vertically along a 3D polyline measured in XZ.

 Bottom-cap vertices of solid slabs (`v.y <= min_y + 1e-4 && v.y < max_y - 1e-3`) are left
 untouched so closed heightfields remain watertight.

 @param [&inout] m : "Terrain mesh to deform in place"
 @param [in] path : "Polyline vertices defining the carved centerline"
 @param width : "Full inner band width in meters"
 @param depth : "Carve depth in meters"
 @param falloff : "Smooth transition width outside `width * 0.5` in meters"
 @param flatten : "Blend toward target bed height when true; subtract `depth * w` when false"
 @param has_target_y : "Override polyline `q.y` with `target_y` when true"
 @param target_y : "Fixed bed reference elevation when `has_target_y` is true"
 @param bank : "Cross-slope height delta across the half-width (`clamp(side_d / hw, -1, 1)`)"
 @require math::is_finite(width) && math::is_finite(depth) && math::is_finite(falloff) : "Curve dimensions must be finite"
 @require math::is_finite(target_y) && math::is_finite(bank) : "Elevation and bank must be finite"
*>
fn void op_carve_curve(
	PolyMesh* m,
	Vec3d[] path,
	double width,
	double depth,
	double falloff,
	bool flatten,
	bool has_target_y,
	double target_y,
	double bank)
{
	if (m.is_empty() || path.len == 0) return;
	Aabb3d box = m.aabb();
	if (!box.valid) return;

	double hw = math::max(width * 0.5, 0.0);
	double hw_safe = math::max(hw, 1e-6);
	double fo_safe = math::max(falloff, 1e-6);

	foreach (&v : m.verts)
	{
		// Skip the flat underside of solid heightfield slabs to avoid self-intersection.
		if (v.y <= box.min.y + 1e-4 && v.y < box.max.y - 1e-3) continue;

		PolylineHit hit = closest_on_polyline(*v, path, false);
		double w = 1.0 - kmath::smoothstep_d(hw, hw + fo_safe, hit.dist);
		if (w <= 0.0) continue;

		if (flatten)
		{
			double bank_t = math::clamp(hit.side_d / hw_safe, -1.0, 1.0);
			double ty = (has_target_y ? target_y : hit.closest.y) - depth + bank * bank_t;
			v.y = v.y + (ty - v.y) * w;
		}
		else
		{
			v.y -= depth * w;
		}
	}
}

<*
 Procedurally paint per-vertex RGBA linear colors (`m.vcolors`) from slope, height, curve
 proximity, 3D fBM noise, face tags/selection, local cavity AO, or constant values.

 Lazily initializes `m.vcolors` to `{ 0, 0, 0, 1 }` when absent or mismatched in length.

 @param [&inout] m : "Target mesh"
 @param opts : "Painting source, channel, blend mode, blur, and thresholds"
 @param [in] face_mask : "Optional per-face mask (`len == m.faces.len()`) limiting painted vertices"
*>
fn void op_paint_vcolor(PolyMesh* m, PaintVColorOpts opts, bool[] face_mask = {}) => @pool()
{
	sz nv = m.verts.len();
	if (m.is_empty() || nv == 0) return;

	if (m.vcolors.len() != nv)
	{
		m.vcolors.clear();
		m.vcolors.reserve(nv);
		for (sz i = 0; i < nv; i++) m.vcolors.push({ 0.0f, 0.0f, 0.0f, 1.0f });
	}

	bool has_mask = face_mask.len > 0 && face_mask.len == m.faces.len();
	double[] weights = alloc::new_array(tmem, double, nv);
	Vec4f[] img_samples = {};
	bool use_img_rgba = false;
	int blur_passes = math::clamp(opts.blur, 0, 8);
	bool need_adj = (opts.source == AO) || (blur_passes > 0);
	VertAdj adj;
	if (need_adj) adj = build_vert_adj(m);

	switch (opts.source)
	{
		case CONTACT:
			if (opts.contact_field != null && opts.contact_field.tris.len() > 0)
			{
				Vec3d[] vnorms = compute_vertex_normals(m);
				double base_w = opts.reach > 0.0 ? opts.reach : (opts.radius > 0.0 ? opts.radius : 0.3);
				double ext_w = base_w * (1.0 + math::max(opts.climb, 0.0));
				double lee_f = opts.lee > 0.0 ? opts.lee : 1.0;
				double wind_f = opts.windward > 0.0 ? opts.windward : 1.0;
				double over_f = opts.overhang >= 0.0 ? opts.overhang : 1.0;
				double query_r = ext_w * 2.5 * math::max(math::max(lee_f, wind_f), 1.0);
				for (sz vi = 0; vi < nv; vi++)
				{
					SeamContactHit hit = opts.contact_field.nearest_other(
						m.verts[vi], opts.contact_exclude_mesh_id, opts.contact_tag, query_r);
					if (!hit.hit) continue;
					Vec3d vn = vnorms[vi].dot(vnorms[vi]) > 0.5 ? vnorms[vi] : (Vec3d){ 0.0, 1.0, 0.0 };
					double eff_w = seam_effective_width(ext_w, vn, hit.normal, opts.wind, lee_f, wind_f, over_f);
					if (eff_w > 1e-6) weights[vi] = 1.0 - kmath::smoothstep_d(0.0, eff_w, hit.dist);
				}
			}

		case SKY:
			Vec3d[] vnorms = compute_vertex_normals(m);
			int rays = opts.sky_rays > 0 ? opts.sky_rays : SEAM_DEFAULT_SKY_RAYS;
			SceneContactField* field = opts.contact_field;
			SceneContactField local_field;
			bool owns_field = false;
			if (field == null)
			{
				local_field.init(tmem);
				owns_field = true;
				(void)local_field.add_polymesh(m, kmath::mat4d_identity());
				local_field.build();
				field = &local_field;
			}
			defer if (owns_field) local_field.free();
			for (sz vi = 0; vi < nv; vi++)
			{
				Vec3d vn = vnorms[vi].dot(vnorms[vi]) > 0.5 ? vnorms[vi] : (Vec3d){ 0.0, 1.0, 0.0 };
				weights[vi] = field.sky_exposure(m.verts[vi], vn, -1, rays, 10.0);
			}

		case SLOPE:
			Vec3d[] vnorms = compute_vertex_normals(m);
			for (sz vi = 0; vi < nv; vi++)
			{
				Vec3d vn = vnorms[vi];
				double deg = vn.dot(vn) > 0.5
					? kmath::rad_to_deg(math::acos(math::clamp(vn.y, -1.0, 1.0)))
					: 0.0;
				weights[vi] = kmath::smoothstep_d(opts.min_deg, opts.max_deg, deg);
			}

		case HEIGHT:
			for (sz vi = 0; vi < nv; vi++)
			{
				weights[vi] = kmath::smoothstep_d(opts.min_y, opts.max_y, m.verts[vi].y);
			}

		case CURVE:
			if (opts.path.len > 0)
			{
				double hw = math::max(opts.width * 0.5, 0.0);
				double fo = math::max(opts.falloff, 1e-6);
				for (sz vi = 0; vi < nv; vi++)
				{
					PolylineHit hit = closest_on_polyline(m.verts[vi], opts.path, opts.curve_3d);
					weights[vi] = 1.0 - kmath::smoothstep_d(hw, hw + fo, hit.dist);
				}
			}

		case NOISE:
			float freq = (float)(math::is_finite(opts.freq) && opts.freq > 0.0 ? opts.freq : 1.0);
			int oct = opts.octaves > 0 ? opts.octaves : 4;
			for (sz vi = 0; vi < nv; vi++)
			{
				Vec3f sp = kmath::vec3d_to_f(m.verts[vi]) * freq;
				double n = (double)kmath::fbm3(sp, oct, opts.seed);
				weights[vi] = kmath::smoothstep_d(opts.lo, opts.hi, n);
			}

		case TAG:
			if (opts.tag_region_id != 0)
			{
				foreach (f : m.faces)
				{
					if (f.region_id != opts.tag_region_id) continue;
					for (sz k = 0; k < f.count; k++) weights[m.face_verts[f.start + k]] = 1.0;
				}
			}
			else if (has_mask)
			{
				foreach (fi, f : m.faces)
				{
					if (!face_mask[fi]) continue;
					for (sz k = 0; k < f.count; k++) weights[m.face_verts[f.start + k]] = 1.0;
				}
			}

		case AO:
			compute_vertex_ao_with_adj(m, &adj, opts.radius, weights);

		case CONSTANT:
			float v = math::clamp(opts.value, 0.0f, 1.0f);
			for (sz vi = 0; vi < nv; vi++) weights[vi] = (double)v;

		case IMAGE:
			if (opts.img_w > 0 && opts.img_h > 0 && opts.img_rgba.len >= (sz)opts.img_w * (sz)opts.img_h * 4)
			{
				Aabb3d bb = m.aabb();
				double min_x = opts.has_img_bounds ? opts.img_bounds.x : bb.min.x;
				double min_z = opts.has_img_bounds ? opts.img_bounds.y : bb.min.z;
				double max_x = opts.has_img_bounds ? opts.img_bounds.z : bb.max.x;
				double max_z = opts.has_img_bounds ? opts.img_bounds.w : bb.max.z;
				double span_x = math::max(max_x - min_x, 1e-9);
				double span_z = math::max(max_z - min_z, 1e-9);
				Vec4d rect = opts.img_uv_rect;
				if (rect.z == rect.x && rect.w == rect.y) rect = { 0.0, 0.0, 1.0, 1.0 };

				use_img_rgba = true;
				img_samples = alloc::new_array(tmem, Vec4f, nv);
				for (sz vi = 0; vi < nv; vi++)
				{
					double u = math::clamp((m.verts[vi].x - min_x) / span_x, 0.0, 1.0);
					double v = math::clamp((m.verts[vi].z - min_z) / span_z, 0.0, 1.0);
					double iu = rect.x + u * (rect.z - rect.x);
					double iv = rect.y + v * (rect.w - rect.y);
					Vec4f s = sample_rgba_img_bilinear(opts.img_rgba, opts.img_w, opts.img_h, iu, iv);
					img_samples[vi] = s;
					switch (opts.channel)
					{
						case R:    weights[vi] = (double)s.x;
						case G:    weights[vi] = (double)s.y;
						case B:    weights[vi] = (double)s.z;
						case A:    weights[vi] = (double)s.w;
						case RGBA: weights[vi] = (double)s.x;
					}
				}
			}
	}

	if (blur_passes > 0) blur_vertex_weights(nv, &adj, blur_passes, weights);

	bool[] active = {};
	if (has_mask)
	{
		active = alloc::new_array(tmem, bool, nv);
		foreach (fi, f : m.faces)
		{
			if (!face_mask[fi]) continue;
			for (sz k = 0; k < f.count; k++) active[m.face_verts[f.start + k]] = true;
		}
	}

	double strength = math::is_finite(opts.strength) ? math::max(opts.strength, 0.0) : 0.0;
	bool const_rgba = opts.source == CONSTANT && opts.channel == RGBA;
	bool img_rgba_mode = use_img_rgba && opts.channel == RGBA;

	for (sz vi = 0; vi < nv; vi++)
	{
		if (has_mask && !active[vi]) continue;
		Vec4f c = m.vcolors[vi];

		if (const_rgba || img_rgba_mode)
		{
			Vec4f src = img_rgba_mode ? img_samples[vi] : opts.color;
			if (opts.invert)
			{
				src = {
					1.0f - math::clamp(src.x, 0.0f, 1.0f),
					1.0f - math::clamp(src.y, 0.0f, 1.0f),
					1.0f - math::clamp(src.z, 0.0f, 1.0f),
					1.0f - math::clamp(src.w, 0.0f, 1.0f),
				};
			}
			float sf = (float)strength;
			c.x = blend_vcolor_channel(c.x, src.x * sf, opts.blend);
			c.y = blend_vcolor_channel(c.y, src.y * sf, opts.blend);
			c.z = blend_vcolor_channel(c.z, src.z * sf, opts.blend);
			c.w = blend_vcolor_channel(c.w, src.w * sf, opts.blend);
			m.vcolors[vi] = c;
			continue;
		}

		double w = math::clamp(weights[vi], 0.0, 1.0);
		if (opts.invert) w = 1.0 - w;
		float sv = (float)(w * strength);

		switch (opts.channel)
		{
			case R:
				c.x = blend_vcolor_channel(c.x, sv, opts.blend);
			case G:
				c.y = blend_vcolor_channel(c.y, sv, opts.blend);
			case B:
				c.z = blend_vcolor_channel(c.z, sv, opts.blend);
			case A:
				c.w = blend_vcolor_channel(c.w, sv, opts.blend);
			case RGBA:
				c.x = blend_vcolor_channel(c.x, sv, opts.blend);
				c.y = blend_vcolor_channel(c.y, sv, opts.blend);
				c.z = blend_vcolor_channel(c.z, sv, opts.blend);
				c.w = blend_vcolor_channel(c.w, sv, opts.blend);
		}
		m.vcolors[vi] = c;
	}
}
