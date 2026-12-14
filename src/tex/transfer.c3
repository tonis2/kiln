<*
 High-to-low geometry detail baker (`bake_transfer` / `apply_bake_transfer`).

 Projects high-poly smooth normals, hemisphere ambient occlusion, multi-scale curvature/cavity,
 and optional signed ray displacement height onto a low-poly mesh's UV-space `BakedMaps` and
 MikkTSpace tangent frame, with front-facing ray guards, optional `RegionId` tag matching,
 and multi-pass UV gutter dilation.
*>
module kiln::tex;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import std::thread;
import collision;
import kiln::kmath;
import kiln::mesh;

const sz TRANSFER_BVH_STACK @local = 128;
const float TRANSFER_RAY_EPS @local = 1e-5f;
const float TRANSFER_FRONT_DOT_MIN @local = 0.1f;
const float TRANSFER_GEO_DOT_MIN @local = -0.2f;

<* Configuration options for high-to-low geometry detail transfer. *>
struct BakeTransferOptions
{
	float distance;      // max ray search distance in meters (`<= 0` = auto `0.03 * bbox_diag` clamped `0.02..0.15`)
	float cage_offset;   // outward ray start offset along low smooth normal in meters (`<= 0` = `0.25 * distance`)
	bool bake_normal;    // transfer high-poly smooth normals into low MikkTSpace tangent space (default true)
	bool bake_ao;        // raytrace hemisphere AO on high-poly surface into `BakedMaps.ao` / `contact_ao` (default true)
	bool bake_curvature; // sample high-poly curvature and cavity into `BakedMaps.curvature` / `cavity` (default true)
	bool bake_height;    // record signed ray displacement height normalized around `0.5` in `[0, 1]` (default false)
	bool match_tags;     // prefer hits whose `RegionId` tag name matches low's triangle tag name (default true)
	uint ao_samples;     // hemisphere AO samples per texel (`0` -> 32)
	uint threads;        // worker thread count (`0` -> auto up to 8)
	uint gutter_px;      // UV gutter dilation passes (`0` -> 8)
	bool no_dilation;    // true skips UV gutter dilation
	bool no_match_tags;  // true disables `RegionId` matching even when `match_tags` is omitted in zero-init
}

<* UV-space transferred detail maps consumed by `synthesize_pbr` and `synthesize_pbr_atlas`. *>
struct TransferredMaps
{
	Allocator allocator;     // owner of `tangent_normal`, `transfer_height`, and `hit_valid`
	uint width;              // texture width in texels
	uint height;             // texture height in texels
	bool has_normal;         // true when `tangent_normal` holds transferred MikkTSpace normals
	Vec3f[] tangent_normal;  // tangent-space unit normal `{tx, ty, tz}` where `{0, 0, 1}` is flat
	bool has_height;         // true when `transfer_height` holds normalized `[0, 1]` ray displacement
	float[] transfer_height; // signed ray displacement height in `[0, 1]` around `0.5`
	bool[] hit_valid;        // true for covered texels that matched a high-poly hit
	ulong transfer_hash;     // hash of high-poly geometry and transfer options for cache reuse
}

<* Combined owned output of standalone `bake_transfer`. *>
struct BakeTransferResult
{
	Allocator allocator;      // owner allocator
	BakedMaps maps;           // low-poly UV geometry maps updated with transferred AO/curvature/cavity
	TransferredMaps transfer; // transferred MikkTSpace tangent normals and optional displacement height
}

<*
 Construct `BakeTransferOptions` populated with standard character/prop transfer defaults.

 @return "Default transfer options (`bake_normal`, `bake_ao`, `bake_curvature`, `match_tags` enabled)"
*>
fn BakeTransferOptions default_bake_transfer_options()
{
	return {
		.bake_normal = true,
		.bake_ao = true,
		.bake_curvature = true,
		.bake_height = false,
		.match_tags = true,
	};
}

fn BakeTransferOptions resolve_transfer_options(BakeTransferOptions opts) @private
{
	BakeTransferOptions out = opts;
	if (!out.bake_normal && !out.bake_ao && !out.bake_curvature && !out.bake_height)
	{
		out.bake_normal = true;
		out.bake_ao = true;
		out.bake_curvature = true;
		out.match_tags = !out.no_match_tags;
	}
	else if (out.no_match_tags)
	{
		out.match_tags = false;
	}
	return out;
}

<*
 Allocate zeroed/flat-initialized buffers for `TransferredMaps`.

 @param [&inout] self : "Transfer maps container to initialize"
 @param width : "Texture width (`> 0`)"
 @param height : "Texture height (`> 0`)"
 @param alloc_normal : "Allocate `tangent_normal` buffer initialized to `{0, 0, 1}`"
 @param alloc_height : "Allocate `transfer_height` buffer initialized to `0.5`"
 @param [&inout] allocator : "Owner allocator"
 @require width > 0 && height > 0 : "Map dimensions must be positive"
*>
fn void TransferredMaps.init(
	&self,
	uint width,
	uint height,
	bool alloc_normal,
	bool alloc_height,
	Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.width = width;
	self.height = height;
	self.has_normal = alloc_normal;
	self.has_height = alloc_height;
	sz count = (sz)width * (sz)height;
	self.hit_valid = alloc::new_array(allocator, bool, count);
	if (alloc_normal)
	{
		self.tangent_normal = alloc::new_array(allocator, Vec3f, count);
		for (sz i = 0; i < count; i++) self.tangent_normal[i] = { 0.0f, 0.0f, 1.0f };
	}
	if (alloc_height)
	{
		self.transfer_height = alloc::new_array(allocator, float, count);
		for (sz i = 0; i < count; i++) self.transfer_height[i] = 0.5f;
	}
}

<*
 Release all buffers owned by `self`.

 @param [&inout] self : "Transfer maps container to free"
*>
fn void TransferredMaps.free(&self)
{
	if (self.allocator == null) return;
	if (self.tangent_normal.len > 0) alloc::free(self.allocator, self.tangent_normal);
	if (self.transfer_height.len > 0) alloc::free(self.allocator, self.transfer_height);
	if (self.hit_valid.len > 0) alloc::free(self.allocator, self.hit_valid);
	*self = {};
}

<*
 Release both `BakedMaps` and `TransferredMaps` owned by `self`.

 @param [&inout] self : "Bake transfer result to free"
*>
fn void BakeTransferResult.free(&self)
{
	self.maps.free();
	self.transfer.free();
	*self = {};
}

fn void hash_str(ulong* h, String s) @local @inline
{
	hash_u64(h, (ulong)s.len);
	foreach (ch : s) hash_u64(h, (ulong)ch);
}

<*
 Compute a deterministic 64-bit hash over `high` geometry/tags, effective `opts`, and
 optional `low` region tags for `BakeCache` invalidation.

 @param [&in] high : "High-poly source mesh"
 @param opts : "Transfer options affecting baked outputs"
 @param [in] low : "Optional low-poly mesh whose region tags contribute when `match_tags` is enabled"

 @return "Deterministic 64-bit transfer cache key"
*>
fn ulong compute_transfer_hash(
	mesh::PolyMesh* high,
	BakeTransferOptions opts = default_bake_transfer_options(),
	mesh::PolyMesh* low = null)
{
	BakeTransferOptions r = resolve_transfer_options(opts);
	ulong h = 0xcbf29ce484222325;

	hash_u64(&h, (ulong)high.verts.len());
	foreach (v : high.verts)
	{
		hash_f64(&h, v.x);
		hash_f64(&h, v.y);
		hash_f64(&h, v.z);
	}

	hash_u64(&h, (ulong)high.faces.len());
	foreach (f : high.faces)
	{
		hash_u64(&h, (ulong)f.start);
		hash_u64(&h, (ulong)f.count);
		hash_u64(&h, (ulong)f.smooth_mode.ordinal);
		hash_f32(&h, f.smooth_angle_deg);
		hash_u64(&h, (ulong)f.region_id);
	}

	hash_u64(&h, (ulong)high.face_verts.len());
	foreach (vi : high.face_verts) hash_u64(&h, (ulong)vi);

	hash_u64(&h, (ulong)high.region_names.len());
	foreach (rname : high.region_names) hash_str(&h, rname);

	hash_u64(&h, high.smooth_shading ? 1 : 0);
	hash_f32(&h, high.smooth_angle_deg);
	hash_u64(&h, (ulong)high.edge_creases.len());

	hash_f32(&h, r.distance <= 0.0f ? 0.0f : r.distance);
	hash_f32(&h, r.cage_offset <= 0.0f ? 0.0f : r.cage_offset);
	hash_u64(&h, r.bake_normal ? 1 : 0);
	hash_u64(&h, r.bake_ao ? 1 : 0);
	hash_u64(&h, r.bake_curvature ? 1 : 0);
	hash_u64(&h, r.bake_height ? 1 : 0);
	hash_u64(&h, r.match_tags ? 1 : 0);
	uint eff_ao_samples = r.bake_ao ? (r.ao_samples == 0 ? DEFAULT_AO_SAMPLES : r.ao_samples) : 0;
	hash_u64(&h, (ulong)eff_ao_samples);
	uint eff_gutter = r.no_dilation ? 0 : (r.gutter_px == 0 ? DEFAULT_GUTTER_PX : r.gutter_px);
	hash_u64(&h, (ulong)eff_gutter);
	hash_u64(&h, r.no_dilation ? 1 : 0);

	if (r.match_tags && low != null)
	{
		hash_u64(&h, (ulong)low.region_names.len());
		foreach (lname : low.region_names) hash_str(&h, lname);
		foreach (f : low.faces) hash_u64(&h, (ulong)f.region_id);
	}

	return kmath::splitmix64(h);
}

struct HighTriData @private
{
	Allocator allocator;
	List {Vec3f} verts;
	List {collision::Triangle} tris;
	Vec3f[3][] corner_normals;
	Vec3f[] tri_n;
	float[] corner_curv;
	mesh::RegionId[] tri_regions;
	EdgeAccel convex_edges;
	EdgeAccel concave_edges;
	collision::TriBVH* bvh;
	Vec3f bbox_min;
	Vec3f bbox_max;
	float bbox_diag;
	float avg_bbox;
}

fn void HighTriData.free(&self)
{
	if (self.bvh != null) self.bvh.free();
	self.convex_edges.free();
	self.concave_edges.free();
	if (self.allocator != null)
	{
		if (self.corner_normals.len > 0) alloc::free(self.allocator, self.corner_normals);
		if (self.tri_n.len > 0) alloc::free(self.allocator, self.tri_n);
		if (self.corner_curv.len > 0) alloc::free(self.allocator, self.corner_curv);
		if (self.tri_regions.len > 0) alloc::free(self.allocator, self.tri_regions);
	}
	self.verts.free();
	self.tris.free();
	*self = {};
}

fn HighTriData? build_high_tri_data(
	mesh::PolyMesh* high_poly,
	bool need_curvature,
	float sharp_deg,
	Allocator allocator) @private => @pool()
{
	sz nv = high_poly.verts.len();
	sz nf = high_poly.faces.len();
	if (nv == 0 || nf == 0) return BAKE_INVALID_ARGS~;

	HighTriData out;
	out.allocator = allocator;
	out.verts.init(allocator, nv);
	out.tris.init(allocator, high_poly.tri_count() + 8);
	defer (catch err) out.free();

	Vec3f bmin = kmath::vec3d_to_f(high_poly.verts[0]);
	Vec3f bmax = bmin;
	foreach (v : high_poly.verts)
	{
		Vec3f vf = kmath::vec3d_to_f(v);
		out.verts.push(vf);
		bmin = math::min(bmin, vf);
		bmax = math::max(bmax, vf);
	}
	Vec3f bsize = bmax - bmin;
	out.bbox_min = bmin;
	out.bbox_max = bmax;
	out.bbox_diag = math::sqrt(bsize.dot(bsize));
	out.avg_bbox = (bsize.x + bsize.y + bsize.z) / 3.0f;
	if (out.avg_bbox <= 1e-6f) out.avg_bbox = 1.0f;

	sz max_face_tris = 0;
	foreach (f : high_poly.faces)
	{
		if (f.count >= 3 && f.count - 2 > max_face_tris) max_face_tris = f.count - 2;
	}
	if (max_face_tris == 0) return BAKE_INVALID_ARGS~;

	sz[3][] face_tris = alloc::new_array(tmem, sz[3], max_face_tris);
	Vec3d[] vert_slice = high_poly.verts.array_view();

	List {sz} tri_face_list;
	tri_face_list.tinit(high_poly.tri_count() + 8);
	List {Vec3f} tri_n_list;
	tri_n_list.tinit(high_poly.tri_count() + 8);
	List {mesh::RegionId} tri_reg_list;
	tri_reg_list.tinit(high_poly.tri_count() + 8);

	bool[] face_smooth = alloc::new_array(tmem, bool, nf);
	float[] face_cos = alloc::new_array(tmem, float, nf);
	for (sz fi = 0; fi < nf; fi++)
	{
		mesh::Face f = high_poly.faces[fi];
		if (f.count < 3) continue;
		Vec3d fn_d = high_poly.face_normal(fi);
		face_smooth[fi] = high_poly.face_is_smooth(fi);
		if (face_smooth[fi])
		{
			double ang = math::clamp((double)high_poly.face_smooth_angle(fi), 0.0, 180.0);
			face_cos[fi] = (float)math::cos(kmath::deg_to_rad(ang));
		}

		uint[] loop = high_poly.face_indices(fi);
		sz n_tris = mesh::triangulate_face_corners(vert_slice, loop, fn_d, face_tris);
		for (sz ti = 0; ti < n_tris; ti++)
		{
			sz[3] t = face_tris[ti];
			uint i0 = loop[t[0]];
			uint i1 = loop[t[1]];
			uint i2 = loop[t[2]];
			if (i0 == i1 || i1 == i2 || i2 == i0) continue;

			Vec3f p0 = out.verts[i0];
			Vec3f p1 = out.verts[i1];
			Vec3f p2 = out.verts[i2];
			Vec3f cross_v = (p1 - p0).cross(p2 - p0);
			float cross_len = math::sqrt(cross_v.dot(cross_v));
			if (cross_len <= 1e-12f) continue;

			out.tris.push({ i0, i1, i2 });
			tri_n_list.push(cross_v / cross_len);
			tri_face_list.push(fi);
			tri_reg_list.push(f.region_id);
		}
	}

	sz tri_count = out.tris.len();
	if (tri_count == 0) return BAKE_INVALID_ARGS~;

	out.tri_n = alloc::new_array(allocator, Vec3f, tri_count);
	out.tri_regions = alloc::new_array(allocator, mesh::RegionId, tri_count);
	out.corner_normals = alloc::new_array(allocator, Vec3f[3], tri_count);
	for (sz ti = 0; ti < tri_count; ti++)
	{
		out.tri_n[ti] = tri_n_list[ti];
		out.tri_regions[ti] = tri_reg_list[ti];
	}

	// Weld vertices by spatial proximity so UV/merge seams still share smooth high-poly normals.
	float weld_eps = math::max(1e-6f, out.avg_bbox * 1e-5f);
	float inv_eps = 1.0f / weld_eps;
	float weld_eps_sq = weld_eps * weld_eps;

	List {Vec3f} welded_pos;
	welded_pos.tinit(nv);
	HashMap {ulong, sz} cell_head;
	cell_head.tinit(nv * 2 + 16);
	List {sz} vert_next;
	vert_next.tinit(nv);
	uint[] vert_to_welded = alloc::new_array(tmem, uint, nv);

	for (sz vi = 0; vi < nv; vi++)
	{
		Vec3f p = out.verts[vi];
		long cx = (long)math::floor(p.x * inv_eps);
		long cy = (long)math::floor(p.y * inv_eps);
		long cz = (long)math::floor(p.z * inv_eps);

		sz found = lookup_welded_vert(p, cx, cy, cz, weld_eps_sq, &cell_head, &welded_pos, &vert_next);
		if (found >= 0)
		{
			vert_to_welded[vi] = (uint)found;
			continue;
		}
		ulong key = weld_cell_key(cx, cy, cz);
		sz prev = cell_head[key] ?? -1;
		sz idx = welded_pos.len();
		welded_pos.push(p);
		vert_next.push(prev);
		cell_head[key] = idx;
		vert_to_welded[vi] = (uint)idx;
	}

	sz w_count = welded_pos.len();
	sz[] w_head = alloc::new_array(tmem, sz, w_count);
	foreach (&h : w_head) *h = -1;
	uint[] w_deg = alloc::new_array(tmem, uint, w_count);
	Vec3f[] w_avg_n = alloc::new_array(tmem, Vec3f, w_count);

	sz corner_count = tri_count * 3;
	sz[] c_next = alloc::new_array(tmem, sz, corner_count);
	sz[] c_tri = alloc::new_array(tmem, sz, corner_count);
	uint[] c_welded = alloc::new_array(tmem, uint, corner_count);
	float[] c_angle = alloc::new_array(tmem, float, corner_count);

	for (sz ti = 0; ti < tri_count; ti++)
	{
		collision::Triangle tri = out.tris[ti];
		uint[3] wv = { vert_to_welded[tri.x], vert_to_welded[tri.y], vert_to_welded[tri.z] };
		Vec3f p0 = welded_pos[wv[0]];
		Vec3f p1 = welded_pos[wv[1]];
		Vec3f p2 = welded_pos[wv[2]];
		float[3] angs = {
			corner_angle_rad(p0, p1, p2),
			corner_angle_rad(p1, p2, p0),
			corner_angle_rad(p2, p0, p1),
		};
		sz fi = tri_face_list[ti];
		bool sm = face_smooth[fi];
		Vec3f fn_v = out.tri_n[ti];

		for (sz k = 0; k < 3; k++)
		{
			sz c = ti * 3 + k;
			c_welded[c] = wv[k];
			c_tri[c] = ti;
			c_angle[c] = angs[k];
			if (!sm) continue;
			c_next[c] = w_head[wv[k]];
			w_head[wv[k]] = c;
			w_deg[wv[k]]++;
			w_avg_n[wv[k]] += fn_v * angs[k];
		}
	}

	for (sz w = 0; w < w_count; w++)
	{
		w_avg_n[w] = kmath::vec3f_safe_norm(w_avg_n[w]);
	}

	for (sz ti = 0; ti < tri_count; ti++)
	{
		sz fi = tri_face_list[ti];
		Vec3f fn_self = out.tri_n[ti];
		if (!face_smooth[fi])
		{
			out.corner_normals[ti] = { fn_self, fn_self, fn_self };
			continue;
		}
		float fi_cos = face_cos[fi];
		for (sz k = 0; k < 3; k++)
		{
			sz c = ti * 3 + k;
			uint w = c_welded[c];
			if (w_deg[w] > 64)
			{
				Vec3f avg = w_avg_n[w];
				out.corner_normals[ti][k] = (avg.dot(avg) > 0.5f && fn_self.dot(avg) >= fi_cos) ? avg : fn_self;
				continue;
			}

			Vec3f acc = { 0.0f, 0.0f, 0.0f };
			sz cur = w_head[w];
			while (cur >= 0)
			{
				sz adj_ti = c_tri[cur];
				sz adj_fi = tri_face_list[adj_ti];
				float cos_thresh = math::max(fi_cos, face_cos[adj_fi]);
				if (adj_ti == ti || fn_self.dot(out.tri_n[adj_ti]) >= cos_thresh)
				{
					acc += out.tri_n[adj_ti] * c_angle[cur];
				}
				cur = c_next[cur];
			}
			Vec3f smoothed = kmath::vec3f_safe_norm(acc);
			out.corner_normals[ti][k] = smoothed.dot(smoothed) > 0.5f ? smoothed : fn_self;
		}
	}

	if (need_curvature)
	{
		mesh::TriMesh curv_tri;
		curv_tri.init(tmem);
		curv_tri.positions.push_all(out.verts.array_view());
		curv_tri.indices.reserve(tri_count * 3);
		foreach (t : out.tris)
		{
			curv_tri.indices.push(t.x);
			curv_tri.indices.push(t.y);
			curv_tri.indices.push(t.z);
		}
		out.corner_curv = alloc::new_array(allocator, float, tri_count * 3);
		float curv_sharp = (high_poly.smooth_shading && high_poly.smooth_angle_deg > sharp_deg)
			? high_poly.smooth_angle_deg
			: sharp_deg;
		compute_corner_curvatures(&curv_tri, out.avg_bbox, curv_sharp, out.corner_curv);

		float edge_width = math::max(0.035f * out.bbox_diag, 1e-4f);
		extract_sharp_edge_accels(
			high_poly, sharp_deg, edge_width, true, &out.convex_edges, &out.concave_edges, allocator);
	}

	out.bvh = collision::create_tri_bvh(out.verts.entries, out.tris.entries, tri_count, allocator);
	return out;
}

fn mesh::RegionId[] build_low_tri_regions(
	mesh::PolyMesh* poly,
	sz tri_count,
	Allocator allocator) @private => @pool()
{
	if (poly == null || poly.region_names.len() == 0 || tri_count == 0) return {};

	mesh::RegionId[] out = alloc::new_array(allocator, mesh::RegionId, tri_count);
	if (poly.tri_count() == tri_count)
	{
		sz cursor = 0;
		foreach (f : poly.faces)
		{
			if (f.count < 3) continue;
			sz n_tris = f.count - 2;
			for (sz k = 0; k < n_tris && cursor < tri_count; k++)
			{
				out[cursor++] = f.region_id;
			}
		}
		return out;
	}

	sz max_face_tris = 0;
	foreach (f : poly.faces)
	{
		if (f.count >= 3 && f.count - 2 > max_face_tris) max_face_tris = f.count - 2;
	}
	if (max_face_tris == 0) return out;
	sz[3][] face_tris = alloc::new_array(tmem, sz[3], max_face_tris);
	Vec3d[] vert_slice = poly.verts.array_view();

	sz cursor = 0;
	for (sz fi = 0; fi < poly.faces.len() && cursor < tri_count; fi++)
	{
		mesh::Face f = poly.faces[fi];
		if (f.count < 3) continue;
		Vec3d fn_d = poly.face_normal(fi);
		sz n_tris = mesh::triangulate_face_corners(vert_slice, poly.face_indices(fi), fn_d, face_tris);
		for (sz k = 0; k < n_tris && cursor < tri_count; k++)
		{
			out[cursor++] = f.region_id;
		}
	}
	return out;
}

fn void rasterize_tri_range_regions(
	mesh::TriMesh* low_tri,
	mesh::RegionId[] tri_regions,
	sz tri_start,
	sz tri_end,
	uint width,
	uint height,
	bool filter_material,
	mesh::MatId material_filter,
	bool[] out_covered,
	mesh::RegionId[] out_texel_regions) @private
{
	sz tri_count = low_tri.indices.len() / 3;
	sz end_ti = math::min(tri_end, tri_count);
	sz slice_tris = end_ti > tri_start ? end_ti - tri_start : 0;
	bool has_mats = low_tri.tri_materials.len() == tri_count;
	bool write_regions = out_texel_regions.len >= (sz)width * (sz)height && tri_regions.len >= slice_tris;
	float f_w = (float)width;
	float f_h = (float)height;

	for (sz ti = tri_start; ti < end_ti; ti++)
	{
		if (filter_material && has_mats && low_tri.tri_materials[ti] != material_filter) continue;
		mesh::RegionId rid = write_regions ? tri_regions[ti - tri_start] : 0;

		uint i0 = low_tri.indices[ti * 3 + 0];
		uint i1 = low_tri.indices[ti * 3 + 1];
		uint i2 = low_tri.indices[ti * 3 + 2];
		Vec2f uv0 = low_tri.uvs[i0];
		Vec2f uv1 = low_tri.uvs[i1];
		Vec2f uv2 = low_tri.uvs[i2];
		Vec2f p0 = { uv0.x * f_w, uv0.y * f_h };
		Vec2f p1 = { uv1.x * f_w, uv1.y * f_h };
		Vec2f p2 = { uv2.x * f_w, uv2.y * f_h };

		float area = edge_fn_2d(p0, p1, p2);
		if (math::abs(area) < 1e-8f) continue;
		float inv_area = 1.0f / area;

		int min_x = math::max(0, (int)math::floor(math::min(p0.x, math::min(p1.x, p2.x))));
		int max_x = math::min((int)width - 1, (int)math::ceil(math::max(p0.x, math::max(p1.x, p2.x))));
		int min_y = math::max(0, (int)math::floor(math::min(p0.y, math::min(p1.y, p2.y))));
		int max_y = math::min((int)height - 1, (int)math::ceil(math::max(p0.y, math::max(p1.y, p2.y))));
		if (min_x > max_x || min_y > max_y) continue;

		bool any_hit = false;
		for (int y = min_y; y <= max_y; y++)
		{
			float py = (float)y + 0.5f;
			sz row = (sz)y * (sz)width;
			for (int x = min_x; x <= max_x; x++)
			{
				Vec2f pt = { (float)x + 0.5f, py };
				float w0 = edge_fn_2d(p1, p2, pt) * inv_area;
				float w1 = edge_fn_2d(p2, p0, pt) * inv_area;
				float w2 = 1.0f - w0 - w1;
				if (w0 < BARY_EPS || w1 < BARY_EPS || w2 < BARY_EPS) continue;
				sz idx = row + (sz)x;
				out_covered[idx] = true;
				if (write_regions) out_texel_regions[idx] = rid;
				any_hit = true;
			}
		}

		if (!any_hit)
		{
			int cx = (int)math::floor((p0.x + p1.x + p2.x) * (1.0f / 3.0f));
			int cy = (int)math::floor((p0.y + p1.y + p2.y) * (1.0f / 3.0f));
			if (cx >= 0 && cx < (int)width && cy >= 0 && cy < (int)height)
			{
				sz c_idx = (sz)cy * (sz)width + (sz)cx;
				if (!out_covered[c_idx])
				{
					out_covered[c_idx] = true;
					if (write_regions) out_texel_regions[c_idx] = rid;
				}
			}
		}
	}
}

struct TransferHit @local
{
	bool found;
	float abs_sd;
	float signed_dist;
	Vec3f pos;
	Vec3f normal;
	float curvature;
}

fn float ray_box_entry_transfer(
	collision::Aabb3 box,
	Vec3f origin,
	Vec3f dir,
	Vec3f inv_dir,
	float max_t) @local @inline
{
	float tmin = 0.0f;
	float tmax = max_t;
	for (int i = 0; i < 3; i++)
	{
		if (math::abs(dir[i]) < 1e-6f)
		{
			if (origin[i] < box.min[i] || origin[i] > box.max[i]) return float::max;
			continue;
		}
		float t1 = (box.min[i] - origin[i]) * inv_dir[i];
		float t2 = (box.max[i] - origin[i]) * inv_dir[i];
		if (t1 > t2) @swap(t1, t2);
		tmin = math::max(tmin, t1);
		tmax = math::min(tmax, t2);
		if (tmin > tmax) return float::max;
	}
	return tmin;
}

fn void bvh_query_transfer_ray(
	HighTriData* high,
	Vec3f origin,
	Vec3f dir,
	float max_t,
	float origin_offset,
	bool is_outward,
	float max_distance,
	Vec3f n_low,
	bool use_tag_filter,
	mesh::RegionId low_rid,
	mesh::RegionId[] high_to_low_rid,
	bool need_curvature,
	TransferHit* best_tier0,
	TransferHit* best_tier1) @local
{
	collision::TriBVH* bvh = high.bvh;
	if (bvh == null || bvh.nodes.len() == 0) return;

	Vec3f inv_dir = {
		math::abs(dir.x) >= 1e-6f ? 1.0f / dir.x : 0.0f,
		math::abs(dir.y) >= 1e-6f ? 1.0f / dir.y : 0.0f,
		math::abs(dir.z) >= 1e-6f ? 1.0f / dir.z : 0.0f,
	};

	collision::BvhNode* nodes = bvh.nodes.entries;
	uint[TRANSFER_BVH_STACK] node_stack;
	float[TRANSFER_BVH_STACK] entry_stack;

	float t_limit = best_tier0.found ? math::min(max_t, origin_offset + best_tier0.abs_sd) : max_t;
	float root_t = ray_box_entry_transfer(nodes[0].aabb, origin, dir, inv_dir, t_limit);
	if (root_t == float::max) return;

	node_stack[0] = 0;
	entry_stack[0] = root_t;
	sz sp = 1;

	while (sp > 0)
	{
		--sp;
		if (entry_stack[sp] > t_limit) continue;
		collision::BvhNode* node = &nodes[node_stack[sp]];

		if (node.is_leaf())
		{
			for (uint i = 0; i < node.count; i++)
			{
				uint tri_idx = bvh.order[node.first + i];
				collision::Triangle tri = bvh.triangles[tri_idx];
				Vec3f v0 = bvh.vertices[tri.x];
				Vec3f v1 = bvh.vertices[tri.y];
				Vec3f v2 = bvh.vertices[tri.z];

				Vec3f e1 = v1 - v0;
				Vec3f e2 = v2 - v0;
				Vec3f hvec = dir.cross(e2);
				float a = e1.dot(hvec);
				if (a > -TRANSFER_RAY_EPS && a < TRANSFER_RAY_EPS) continue;

				float f = 1.0f / a;
				Vec3f svec = origin - v0;
				float u = f * svec.dot(hvec);
				if (u < 0.0f || u > 1.0f) continue;

				Vec3f qvec = svec.cross(e1);
				float v = f * dir.dot(qvec);
				if (v < 0.0f || u + v > 1.0f) continue;

				float hit_t = f * e2.dot(qvec);
				if (hit_t < TRANSFER_RAY_EPS || hit_t > t_limit) continue;

				float sd = is_outward ? (hit_t - origin_offset) : (origin_offset - hit_t);
				float abs_sd = math::abs(sd);
				if (abs_sd > max_distance) continue;

				bool tier0 = true;
				if (use_tag_filter && low_rid != 0)
				{
					mesh::RegionId h_rid = high.tri_regions[tri_idx];
					mesh::RegionId mapped = ((sz)h_rid < high_to_low_rid.len) ? high_to_low_rid[(sz)h_rid] : 0;
					tier0 = (mapped == low_rid);
				}
				if (best_tier0.found)
				{
					if (!tier0 || abs_sd >= best_tier0.abs_sd) continue;
				}
				else if (!tier0 && best_tier1.found && abs_sd >= best_tier1.abs_sd)
				{
					continue;
				}

				float w1 = math::clamp(u, 0.0f, 1.0f);
				float w2 = math::clamp(v, 0.0f, 1.0f);
				float w0 = math::max(0.0f, 1.0f - w1 - w2);
				float w_sum = w0 + w1 + w2;
				if (w_sum > 1e-8f)
				{
					float inv_w = 1.0f / w_sum;
					w0 *= inv_w;
					w1 *= inv_w;
					w2 *= inv_w;
				}

				Vec3f[3] cn = high.corner_normals[tri_idx];
				Vec3f n_hit = kmath::vec3f_safe_norm(cn[0] * w0 + cn[1] * w1 + cn[2] * w2);
				if (n_hit.dot(n_hit) < 0.5f) continue;
				if (n_hit.dot(n_low) <= TRANSFER_FRONT_DOT_MIN) continue;
				if (high.tri_n[tri_idx].dot(n_low) <= TRANSFER_GEO_DOT_MIN) continue;

				float curv = 0.0f;
				if (need_curvature)
				{
					sz cb = (sz)tri_idx * 3;
					curv = math::clamp(
						high.corner_curv[cb] * w0 + high.corner_curv[cb + 1] * w1 + high.corner_curv[cb + 2] * w2,
						-1.0f,
						1.0f);
				}

				TransferHit rec = {
					.found = true,
					.abs_sd = abs_sd,
					.signed_dist = sd,
					.pos = v0 * w0 + v1 * w1 + v2 * w2,
					.normal = n_hit,
					.curvature = curv,
				};
				if (tier0)
				{
					*best_tier0 = rec;
					t_limit = math::min(max_t, origin_offset + abs_sd);
				}
				else
				{
					*best_tier1 = rec;
				}
			}
			continue;
		}

		uint left = (uint)(node - nodes) + 1;
		uint right = node.first;
		float tl = ray_box_entry_transfer(nodes[left].aabb, origin, dir, inv_dir, t_limit);
		float tr = ray_box_entry_transfer(nodes[right].aabb, origin, dir, inv_dir, t_limit);

		if (sp + 2 > TRANSFER_BVH_STACK) continue;
		if (tl <= tr)
		{
			if (tr != float::max) { node_stack[sp] = right; entry_stack[sp++] = tr; }
			if (tl != float::max) { node_stack[sp] = left; entry_stack[sp++] = tl; }
		}
		else
		{
			if (tl != float::max) { node_stack[sp] = left; entry_stack[sp++] = tl; }
			if (tr != float::max) { node_stack[sp] = right; entry_stack[sp++] = tr; }
		}
	}
}

struct TransferWorkerCtx @local
{
	BakedMaps* maps;
	TransferredMaps* transfer;
	HighTriData* high;
	collision::TriBVH* extra_occ_bvh;
	bool[] active_mask;
	mesh::RegionId[] texel_regions;
	mesh::RegionId[] high_to_low_rid;
	bool use_tag_filter;
	bool bake_normal;
	bool bake_ao;
	bool bake_curvature;
	bool bake_height;
	float distance;
	float cage_offset;
	float eps_back;
	uint ao_samples;
	float ao_radius;
	float ao_bias;
	uint y_start;
	uint y_end;
}

fn void transfer_scanline_band(TransferWorkerCtx* ctx) @local
{
	BakedMaps* maps = ctx.maps;
	TransferredMaps* tx = ctx.transfer;
	uint res = maps.width;
	float inv_dist = 1.0f / ctx.distance;
	float inward_max_t = ctx.cage_offset + ctx.distance;
	float outward_max_t = ctx.eps_back + ctx.distance;

	for (uint y = ctx.y_start; y < ctx.y_end; y++)
	{
		sz row = (sz)y * (sz)res;
		for (uint x = 0; x < res; x++)
		{
			sz idx = row + (sz)x;
			if (!ctx.active_mask[idx]) continue;

			Vec3f p_low = maps.position[idx];
			Vec3f n_low = kmath::vec3f_safe_norm(maps.normal[idx]);
			if (n_low.dot(n_low) < 0.5f) n_low = { 0.0f, 1.0f, 0.0f };

			mesh::RegionId low_rid = (ctx.use_tag_filter && ctx.texel_regions.len > idx)
				? ctx.texel_regions[idx]
				: 0;

			TransferHit tier0;
			TransferHit tier1;

			// Primary inward cage ray covers `signed_dist in [-distance, +cage_offset]`.
			bvh_query_transfer_ray(
				ctx.high,
				p_low + n_low * ctx.cage_offset,
				-n_low,
				inward_max_t,
				ctx.cage_offset,
				false,
				ctx.distance,
				n_low,
				ctx.use_tag_filter,
				low_rid,
				ctx.high_to_low_rid,
				ctx.bake_curvature,
				&tier0,
				&tier1);

			// Outward ray catches sculpted ridges protruding past `cage_offset` up to `+distance`.
			bvh_query_transfer_ray(
				ctx.high,
				p_low - n_low * ctx.eps_back,
				n_low,
				outward_max_t,
				ctx.eps_back,
				true,
				ctx.distance,
				n_low,
				ctx.use_tag_filter,
				low_rid,
				ctx.high_to_low_rid,
				ctx.bake_curvature,
				&tier0,
				&tier1);

			TransferHit best = tier0.found ? tier0 : tier1;
			if (!best.found) continue;

			tx.hit_valid[idx] = true;

			if (ctx.bake_normal && tx.has_normal)
			{
				Vec4f t4 = maps.tangent[idx];
				Vec3f t_raw = { t4.x, t4.y, t4.z };
				Vec3f t = kmath::vec3f_safe_norm(t_raw - n_low * n_low.dot(t_raw));
				if (t.dot(t) < 0.5f)
				{
					Vec4f fb = orthonormal_tangent(n_low);
					t = { fb.x, fb.y, fb.z };
				}
				float sign = t4.w < 0.0f ? -1.0f : 1.0f;
				Vec3f b = kmath::vec3f_safe_norm(n_low.cross(t) * sign);
				Vec3f nt = {
					best.normal.dot(t),
					best.normal.dot(b),
					math::max(0.05f, best.normal.dot(n_low)),
				};
				nt = kmath::vec3f_safe_norm(nt);
				if (nt.dot(nt) < 0.5f) nt = { 0.0f, 0.0f, 1.0f };
				tx.tangent_normal[idx] = nt;
			}

			if (ctx.bake_height && tx.has_height)
			{
				tx.transfer_height[idx] = math::clamp(0.5f + 0.5f * (best.signed_dist * inv_dist), 0.0f, 1.0f);
			}

			float ao = maps.ao[idx];
			if (ctx.bake_ao && ctx.high.bvh != null && ctx.ao_samples > 0)
			{
				AoResult ao_res = compute_texel_ao(
					ctx.high.bvh,
					best.pos,
					best.normal,
					x,
					y,
					ctx.ao_samples,
					ctx.ao_radius,
					ctx.ao_bias,
					ctx.extra_occ_bvh);
				ao = ao_res.ao;
				maps.ao[idx] = ao;
				maps.contact_ao[idx] = ao_res.contact_ao;
				maps.bent_normal[idx] = ao_res.bent_normal;
			}

			if (ctx.bake_curvature)
			{
				float sharp_convex = ctx.high.convex_edges.eval_proximity(best.pos, best.normal);
				float concave = ctx.high.concave_edges.eval_proximity(best.pos, best.normal);
				float sharp_mag = math::max(sharp_convex, concave);
				float curv = math::clamp(
					best.curvature * (1.0f - sharp_mag) + (sharp_convex - concave),
					-1.0f,
					1.0f);
				maps.curvature[idx] = curv;

				float curv_wear = kmath::smoothstep_f(0.28f, 0.72f, curv) * 0.85f;
				maps.edge_wear[idx] = math::max(sharp_convex, curv_wear);

				float ao_crevice = math::clamp((1.0f - ao) * 1.15f - 0.15f, 0.0f, 1.0f);
				float base_cav = concave + ao_crevice - concave * ao_crevice;
				float curv_cav = kmath::smoothstep_f(0.28f, 0.72f, -curv) * 0.85f;
				maps.cavity[idx] = math::clamp(math::max(base_cav, curv_cav), 0.0f, 1.0f);
			}
		}
	}
}

fn int transfer_worker_entry(void* raw) @local
{
	@pool_init(mem, 64 * 1024)
	{
		transfer_scanline_band((TransferWorkerCtx*)raw);
	};
	return 0;
}

fn void dilate_transferred_maps(
	TransferredMaps* tx,
	bool[] orig_valid,
	uint passes,
	Allocator allocator) @private
{
	if (passes == 0 || (!tx.has_normal && !tx.has_height)) return;

	uint w = tx.width;
	uint h = tx.height;
	sz count = (sz)w * (sz)h;
	bool[] cur_valid = alloc::new_array(allocator, bool, count);
	defer alloc::free(allocator, cur_valid);
	mem::copy(cur_valid.ptr, orig_valid.ptr, count);

	bool[] next_valid = alloc::new_array(allocator, bool, count);
	defer alloc::free(allocator, next_valid);

	Vec3f[] tmp_norm;
	if (tx.has_normal) tmp_norm = alloc::new_array(allocator, Vec3f, count);
	defer if (tmp_norm.len > 0) alloc::free(allocator, tmp_norm);

	float[] tmp_height;
	if (tx.has_height) tmp_height = alloc::new_array(allocator, float, count);
	defer if (tmp_height.len > 0) alloc::free(allocator, tmp_height);

	for (uint pass = 0; pass < passes; pass++)
	{
		bool any_filled = false;
		for (uint y = 0; y < h; y++)
		{
			int y0 = y > 0 ? (int)y - 1 : 0;
			int y1 = y + 1 < h ? (int)y + 1 : (int)h - 1;
			sz row = (sz)y * (sz)w;

			for (uint x = 0; x < w; x++)
			{
				sz idx = row + (sz)x;
				next_valid[idx] = cur_valid[idx];
				if (cur_valid[idx]) continue;

				int x0 = x > 0 ? (int)x - 1 : 0;
				int x1 = x + 1 < w ? (int)x + 1 : (int)w - 1;

				Vec3f n_sum = { 0.0f, 0.0f, 0.0f };
				float h_sum = 0.0f;
				int n_count = 0;

				for (int ny = y0; ny <= y1; ny++)
				{
					sz nrow = (sz)ny * (sz)w;
					for (int nx = x0; nx <= x1; nx++)
					{
						sz n_idx = nrow + (sz)nx;
						if (!cur_valid[n_idx]) continue;
						if (tx.has_normal) n_sum += tx.tangent_normal[n_idx];
						if (tx.has_height) h_sum += tx.transfer_height[n_idx];
						n_count++;
					}
				}
				if (n_count == 0) continue;

				if (tx.has_normal)
				{
					Vec3f n = kmath::vec3f_safe_norm(n_sum);
					if (n.dot(n) < 0.5f)
					{
						n = { 0.0f, 0.0f, 1.0f };
					}
					else if (n.z < 0.05f)
					{
						n = kmath::vec3f_safe_norm({ n.x, n.y, 0.05f });
						if (n.dot(n) < 0.5f) n = { 0.0f, 0.0f, 1.0f };
					}
					tmp_norm[idx] = n;
				}
				if (tx.has_height)
				{
					tmp_height[idx] = h_sum / (float)n_count;
				}
				next_valid[idx] = true;
				any_filled = true;
			}
		}

		if (!any_filled) break;
		for (sz i = 0; i < count; i++)
		{
			if (!cur_valid[i] && next_valid[i])
			{
				if (tx.has_normal) tx.tangent_normal[i] = tmp_norm[i];
				if (tx.has_height) tx.transfer_height[i] = tmp_height[i];
				cur_valid[i] = true;
			}
		}
	}
}

fn void? transfer_into_maps_internal(
	BakedMaps* maps,
	TransferredMaps* tx,
	mesh::TriMesh* low_tri,
	mesh::PolyMesh* high_poly,
	BakeTransferOptions opts,
	bool[] active_mask,
	mesh::RegionId[] texel_regions,
	mesh::PolyMesh* low_poly_for_regions,
	mesh::Scene* occluder_scene,
	sz ignore_part_idx,
	Allocator allocator) @private
{
	BakeTransferOptions r = resolve_transfer_options(opts);
	if (!math::is_finite(r.distance) || !math::is_finite(r.cage_offset))
	{
		return BAKE_INVALID_ARGS~;
	}

	float sharp_deg = resolve_sharp_deg(0.0f);
	HighTriData high = build_high_tri_data(high_poly, r.bake_curvature, sharp_deg, allocator)!;
	defer high.free();

	Vec3f low_bs = maps.bbox_size;
	float low_diag = math::sqrt(low_bs.dot(low_bs));
	float diag = math::max(low_diag, high.bbox_diag);
	if (diag <= 1e-6f) diag = 1.0f;

	float auto_dist = diag >= 0.25f
		? math::clamp(0.03f * diag, 0.02f, 0.15f)
		: math::max(1e-3f, 0.05f * diag);
	float distance = r.distance > 0.0f ? r.distance : auto_dist;
	float cage_offset = r.cage_offset > 0.0f ? r.cage_offset : 0.25f * distance;
	float eps_back = math::max(1e-4f, math::min(cage_offset, 0.05f * distance));

	uint ao_samples = r.bake_ao ? (r.ao_samples == 0 ? DEFAULT_AO_SAMPLES : r.ao_samples) : 0;
	float ao_radius = math::max(0.35f * diag, 1e-3f);
	float ao_bias = math::clamp(0.0008f * diag, 1e-4f, 0.0015f);
	uint num_threads = resolve_threads(r.threads, maps.height);

	BakeOccluder extra_occ;
	bool has_extra_occ = false;
	if (r.bake_ao && ao_samples > 0 && occluder_scene != null)
	{
		extra_occ.init_excluding_part(occluder_scene, ignore_part_idx, allocator);
		has_extra_occ = extra_occ.bvh != null;
		if (!has_extra_occ) extra_occ.free();
	}
	defer if (has_extra_occ) extra_occ.free();

	mesh::RegionId[] high_to_low_rid = {};
	bool use_tag_filter = r.match_tags
		&& low_poly_for_regions != null
		&& low_poly_for_regions.region_names.len() > 0
		&& high_poly.region_names.len() > 0
		&& texel_regions.len >= (sz)maps.width * (sz)maps.height;
	if (use_tag_filter)
	{
		high_to_low_rid = alloc::new_array(allocator, mesh::RegionId, high_poly.region_names.len() + 1);
		foreach (i, hname : high_poly.region_names)
		{
			high_to_low_rid[i + 1] = low_poly_for_regions.find_region(hname);
		}
	}
	defer if (high_to_low_rid.len > 0) alloc::free(allocator, high_to_low_rid);

	if (num_threads <= 1)
	{
		TransferWorkerCtx ctx = {
			.maps = maps,
			.transfer = tx,
			.high = &high,
			.extra_occ_bvh = has_extra_occ ? extra_occ.bvh : null,
			.active_mask = active_mask,
			.texel_regions = texel_regions,
			.high_to_low_rid = high_to_low_rid,
			.use_tag_filter = use_tag_filter,
			.bake_normal = r.bake_normal,
			.bake_ao = r.bake_ao,
			.bake_curvature = r.bake_curvature,
			.bake_height = r.bake_height,
			.distance = distance,
			.cage_offset = cage_offset,
			.eps_back = eps_back,
			.ao_samples = ao_samples,
			.ao_radius = ao_radius,
			.ao_bias = ao_bias,
			.y_start = 0,
			.y_end = maps.height,
		};
		transfer_scanline_band(&ctx);
		return;
	}

	@pool()
	{
		uint worker_count = num_threads - 1;
		Thread[] workers = alloc::new_array(tmem, Thread, (sz)worker_count);
		bool[] launched = alloc::new_array(tmem, bool, (sz)worker_count);
		TransferWorkerCtx[] ctxs = alloc::new_array(tmem, TransferWorkerCtx, (sz)num_threads);

		for (uint ti = 0; ti < num_threads; ti++)
		{
			uint y0 = (uint)(((ulong)ti * (ulong)maps.height) / (ulong)num_threads);
			uint y1 = (uint)(((ulong)(ti + 1) * (ulong)maps.height) / (ulong)num_threads);
			ctxs[ti] = {
				.maps = maps,
				.transfer = tx,
				.high = &high,
				.extra_occ_bvh = has_extra_occ ? extra_occ.bvh : null,
				.active_mask = active_mask,
				.texel_regions = texel_regions,
				.high_to_low_rid = high_to_low_rid,
				.use_tag_filter = use_tag_filter,
				.bake_normal = r.bake_normal,
				.bake_ao = r.bake_ao,
				.bake_curvature = r.bake_curvature,
				.bake_height = r.bake_height,
				.distance = distance,
				.cage_offset = cage_offset,
				.eps_back = eps_back,
				.ao_samples = ao_samples,
				.ao_radius = ao_radius,
				.ao_bias = ao_bias,
				.y_start = y0,
				.y_end = y1,
			};
		}

		for (uint wi = 0; wi < worker_count; wi++)
		{
			if (catch err = workers[wi].create(&transfer_worker_entry, &ctxs[wi]))
			{
				transfer_scanline_band(&ctxs[wi]);
			}
			else
			{
				launched[wi] = true;
			}
		}

		transfer_scanline_band(&ctxs[worker_count]);

		for (uint wi = 0; wi < worker_count; wi++)
		{
			if (launched[wi]) (void)workers[wi].join();
		}
	};
}

<*
 Project high-poly detail (`high_poly`) onto pre-baked low-poly UV `maps` (`low_tri`).

 Casts cage-offset inward and outward fallback rays per covered texel against a `TriBVH` of
 `high_poly`, enforcing a front-facing normal guard (`dot > 0.1`) and optional `RegionId` tag
 matching (`match_tags`), transforms hit normals into `low_tri`'s MikkTSpace tangent frame,
 optionally recomputes hemisphere AO and multi-scale curvature/cavity on `high_poly`, and
 runs multi-pass UV gutter dilation on both `maps` and the returned `TransferredMaps`.

 @param [&inout] maps : "Target low-poly UV geometry maps (updated in place)"
 @param [&in] low_tri : "Triangulated low-poly mesh with UVs and MikkTSpace tangents"
 @param [&in] high_poly : "High-poly source mesh in matching world coordinates"
 @param opts : "Search distance, cage offset, map toggles, tag matching, AO, and dilation options"
 @param [&inout] allocator : "Owner allocator for returned `TransferredMaps`"
 @param [in] low_poly : "Optional source `PolyMesh` providing `RegionId` face tags for `match_tags`"
 @param [in] low_tri_regions : "Optional per-triangle `RegionId` slice for `low_tri` when `low_poly` is null"
 @param [in] occluder_scene : "Optional scene providing cross-part occluders for AO (excludes `ignore_part_idx`)"
 @param ignore_part_idx : "Part index excluded from `occluder_scene` (`-1` keeps all parts)"
 @param assume_undilated : "True when `maps.valid` reflects strictly rasterized UV coverage without prior dilation"
 @param filter_material : "True filters UV rasterization to `material_filter`"
 @param material_filter : "Target material slot when `filter_material` is true"

 @return "Owned `TransferredMaps`; caller must release with `TransferredMaps.free()`"
 @return? BAKE_INVALID_ARGS, BAKE_NO_UVS
*>
fn TransferredMaps? apply_bake_transfer(
	BakedMaps* maps,
	mesh::TriMesh* low_tri,
	mesh::PolyMesh* high_poly,
	BakeTransferOptions opts = default_bake_transfer_options(),
	Allocator allocator = mem,
	mesh::PolyMesh* low_poly = null,
	mesh::RegionId[] low_tri_regions = {},
	mesh::Scene* occluder_scene = null,
	sz ignore_part_idx = -1,
	bool assume_undilated = false,
	bool filter_material = false,
	mesh::MatId material_filter = 0)
{
	if (maps == null || low_tri == null || high_poly == null) return BAKE_INVALID_ARGS~;
	if (maps.width == 0 || maps.height == 0) return BAKE_INVALID_ARGS~;
	sz count = (sz)maps.width * (sz)maps.height;
	if (maps.valid.len < count || maps.position.len < count || maps.normal.len < count || maps.tangent.len < count)
	{
		return BAKE_INVALID_ARGS~;
	}
	validate_bake_inputs(low_tri, {})!;

	BakeTransferOptions r = resolve_transfer_options(opts);
	if (!math::is_finite(r.distance) || !math::is_finite(r.cage_offset))
	{
		return BAKE_INVALID_ARGS~;
	}

	TransferredMaps tx;
	tx.init(maps.width, maps.height, r.bake_normal, r.bake_height, allocator);
	tx.transfer_hash = compute_transfer_hash(high_poly, r, low_poly);
	defer (catch err) tx.free();

	sz tri_count = low_tri.indices.len() / 3;
	mesh::RegionId[] owned_tri_regions;
	mesh::RegionId[] tri_regs = low_tri_regions;
	if (r.match_tags && tri_regs.len == 0 && low_poly != null && low_poly.region_names.len() > 0)
	{
		owned_tri_regions = build_low_tri_regions(low_poly, tri_count, allocator);
		tri_regs = owned_tri_regions;
	}
	defer if (owned_tri_regions.len > 0) alloc::free(allocator, owned_tri_regions);

	bool[] active_mask = alloc::new_array(allocator, bool, count);
	defer alloc::free(allocator, active_mask);
	mesh::RegionId[] texel_regions;
	if (r.match_tags && tri_regs.len >= tri_count && high_poly.region_names.len() > 0)
	{
		texel_regions = alloc::new_array(allocator, mesh::RegionId, count);
	}
	defer if (texel_regions.len > 0) alloc::free(allocator, texel_regions);

	bool need_raster = !assume_undilated || texel_regions.len > 0;
	if (need_raster)
	{
		rasterize_tri_range_regions(
			low_tri, tri_regs, 0, tri_count, maps.width, maps.height, filter_material, material_filter, active_mask, texel_regions);
		if (assume_undilated)
		{
			for (sz i = 0; i < count; i++) active_mask[i] = maps.valid[i];
		}
		else
		{
			for (sz i = 0; i < count; i++)
			{
				active_mask[i] = active_mask[i] && maps.valid[i];
				maps.valid[i] = active_mask[i];
			}
		}
	}
	else
	{
		mem::copy(active_mask.ptr, maps.valid.ptr, count);
	}

	transfer_into_maps_internal(
		maps,
		&tx,
		low_tri,
		high_poly,
		r,
		active_mask,
		texel_regions,
		low_poly,
		occluder_scene,
		ignore_part_idx,
		allocator)!;

	uint gutter_px = r.no_dilation ? 0 : (r.gutter_px == 0 ? DEFAULT_GUTTER_PX : r.gutter_px);
	if (gutter_px > 0)
	{
		dilate_transferred_maps(&tx, active_mask, gutter_px, allocator);
		dilate_uv_gutters(maps, gutter_px, allocator);
	}

	return tx;
}

<*
 Bake UV-space geometry maps and transfer high-poly surface detail (`normal`, `ao`, `curvature`,
 and optional `height`) from `high` onto `low` in one standalone call.

 Auto-unwraps `low` on a temporary copy when `low` lacks valid per-corner UVs.

 @param [&in] high : "High-poly source mesh in matching world coordinates"
 @param [&in] low : "Low-poly target mesh"
 @param bake_opts : "Base UV-space bake options (`res`, `sharp_angle_deg`, `threads`, etc.)"
 @param transfer_opts : "High-to-low ray transfer options (`distance`, `cage_offset`, `match_tags`, etc.)"
 @param [&inout] allocator : "Owner allocator for returned `BakeTransferResult`"

 @return "Owned `BakeTransferResult`; caller must release with `BakeTransferResult.free()`"
 @return? BAKE_INVALID_ARGS, BAKE_NO_UVS, mesh::INVALID_UV_ARGS, mesh::UV_UNWRAP_FAILED
*>
fn BakeTransferResult? bake_transfer(
	mesh::PolyMesh* high,
	mesh::PolyMesh* low,
	BakeOptions bake_opts = {},
	BakeTransferOptions transfer_opts = default_bake_transfer_options(),
	Allocator allocator = mem)
{
	if (high == null || low == null) return BAKE_INVALID_ARGS~;
	if (high.verts.len() == 0 || high.faces.len() == 0) return BAKE_INVALID_ARGS~;
	if (low.verts.len() == 0 || low.faces.len() == 0) return BAKE_INVALID_ARGS~;

	BakeTransferOptions r_tx = resolve_transfer_options(transfer_opts);
	if (bake_opts.no_dilation && transfer_opts.gutter_px == 0) r_tx.no_dilation = true;
	if (r_tx.gutter_px == 0 && bake_opts.gutter_px > 0) r_tx.gutter_px = bake_opts.gutter_px;
	if (r_tx.threads == 0 && bake_opts.threads > 0) r_tx.threads = bake_opts.threads;
	if (r_tx.ao_samples == 0 && bake_opts.ao_samples > 0) r_tx.ao_samples = bake_opts.ao_samples;

	mesh::PolyMesh low_copy;
	bool cloned_low = false;
	defer if (cloned_low) low_copy.free();
	mesh::PolyMesh* work_low = low;

	if (low.uvs.len() == 0 || low.uvs.len() != low.face_verts.len())
	{
		low_copy = low.clone(allocator);
		cloned_low = true;
		mesh::op_uv_unwrap(&low_copy)!;
		work_low = &low_copy;
	}

	mesh::TriMesh low_tri = work_low.triangulate(allocator);
	defer low_tri.free();
	if (low_tri.positions.len() == 0 || low_tri.indices.len() < 3) return BAKE_INVALID_ARGS~;
	mesh::compute_tangents(&low_tri);

	BakeOptions base_opts = bake_opts;
	base_opts.no_dilation = true;
	if (r_tx.bake_ao) base_opts.disable_ao = true;

	BakedMaps maps = bake_geometry_maps(work_low, &low_tri, null, base_opts, allocator)!;
	defer (catch err) maps.free();

	TransferredMaps tx = apply_bake_transfer(
		&maps,
		&low_tri,
		high,
		r_tx,
		allocator,
		low_poly: work_low,
		assume_undilated: true)!;

	return {
		.allocator = allocator,
		.maps = maps,
		.transfer = tx,
	};
}
