<*
 Multi-threaded UV-space geometry map baker (`BakedMaps`) for procedural PBR synthesis.

 Rasterizes world-space position, smooth normal, tangent, normalized Y-up bounding-box
 coordinates, and multi-scale signed geometric mean curvature in glTF 2.0 UV space
 (`(0,0)` top-left), then computes cross-part `TriBVH` hemisphere ambient occlusion,
 bent normal, optional inverted-normal thickness, convex edge wear, concave crevice
 cavity, and bias-free multi-pass UV gutter dilation.
*>
module kiln::tex;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import std::os;
import std::thread;
import collision;
import kiln::kmath;
import kiln::mesh;

<* Returned when bake arguments or mesh topology are invalid. *>
excuse BAKE_INVALID_ARGS;

<* Returned when the target mesh lacks per-vertex UV coordinates. *>
excuse BAKE_NO_UVS;

<* Minimum supported bake resolution in texels. *>
const uint MIN_BAKE_RES = 32;

<* Maximum supported bake resolution in texels. *>
const uint MAX_BAKE_RES = 4096;

<* Default bake resolution when `BakeOptions.res == 0`. *>
const uint DEFAULT_BAKE_RES = 512;

const uint DEFAULT_AO_SAMPLES @private = 32;
const uint DEFAULT_THICKNESS_SAMPLES @local = 16;
const float DEFAULT_SHARP_ANGLE_DEG @local = 35.0f;
const uint DEFAULT_GUTTER_PX @private = 8;
const float GOLDEN_ANGLE @local = 2.399963229728653f;
const float BARY_EPS @private = -1e-5f;
const sz FLAT_EDGE_LIMIT @local = 16;
const int MAX_EDGE_GRID_DIM @local = 16;
const sz MAX_CONTACT_TRIS @local = 16;
// Edge proximity is only meaningful along the surface a texel sits on. A texel whose normal faces
// away from both faces of an edge, or that reaches the edge mostly along its own normal, is on the
// far side of a thin wall or across a gap, so the edge must not wear or crease it.
const float EDGE_FACING_MIN @local = 0.05f;
const float EDGE_FACING_FULL @local = 0.35f;
const float EDGE_LATERAL_MIN @local = 0.5f;
const float EDGE_LATERAL_MAX @local = 0.8f;
// Auto edge_width caps per-side falloff to a fraction of each face's extent away from the edge so
// narrow straps/trim keep unworn centers under `--merge`, while thin bevel strips stay highlighted.
const float EDGE_FACE_EXTENT_CAP @local = 0.28f;
const float EDGE_BEVEL_WIDTH_RATIO @local = 0.5f;
const float EDGE_BEVEL_PEER_RATIO @local = 0.25f;

<* Configuration options for UV-space geometry map baking. *>
struct BakeOptions
{
	uint res;                    // 0 -> DEFAULT_BAKE_RES (clamped 32..4096)
	uint ao_samples;             // 0 -> 32; set `disable_ao = true` to skip ray AO
	bool disable_ao;             // true skips BVH AO raytracing (sets ao = 1.0, contact_ao = 1.0)
	float ao_radius;             // <= 0 -> auto 0.35 * bbox_diag
	bool bake_thickness;         // true raytraces inverted-normal hemisphere thickness
	float thickness_radius;      // <= 0 -> auto 0.35 * bbox_diag
	bool bake_seams;             // true lazily builds/queries SceneContactField for seam_dist/seam_dot/ground_dist/sky_exposure
	float seam_radius;           // <= 0 -> auto max(0.5 * bbox_diag, 2.0) meters
	bool has_seam_self_id;       // true when `seam_self_id` specifies the target mesh id to exclude
	int seam_self_id;            // target mesh_id inside `BakeOccluder.seam_field` when `has_seam_self_id`
	float sharp_angle_deg;       // <= 0 -> 35.0 degrees
	float edge_width;            // <= 0 -> auto 0.035 * bbox_diag capped per feature; > 0 -> explicit meters
	uint gutter_px;              // 0 -> 8 passes (set `no_dilation = true` to disable)
	bool no_dilation;            // true skips multi-pass UV gutter dilation
	uint threads;                // 0 -> auto (up to 8 workers, 1 for tiny <= 64 res)
	bool filter_material;        // true rasterizes only triangles matching `material_filter`
	mesh::MatId material_filter; // target material slot when `filter_material` is true
}

<* Reusable `TriBVH` ray-occlusion structure shared across multiple material or part bakes. *>
struct BakeOccluder
{
	Allocator allocator;             // owner of occluder buffers and BVH
	List {Vec3f} verts;              // world-space occluder vertices
	List {collision::Triangle} tris; // occluder triangle index triples
	collision::TriBVH* bvh;          // ray-query BVH (null if geometry is empty)
	mesh::SceneContactField seam_field;
	HashMap {usz, int} seam_mesh_ids;
	bool has_seam_field;
}

struct EdgeSegment @private
{
	Vec3f a;
	Vec3f ab;
	float inv_ab_sq;
	Vec3f bb_min;
	Vec3f bb_max;
	float strength;
	Vec3f n0; // unit normals of the two faces sharing the edge
	Vec3f n1;
	float w0; // falloff distance in meters on face_a (n0) side
	float w1; // falloff distance in meters on face_b (n1) side
}

struct EdgeAccel @private
{
	Allocator allocator;
	EdgeSegment[] segs;
	Vec3f grid_min;
	Vec3f grid_max;
	Vec3f inv_cell;
	int nx;
	int ny;
	int nz;
	uint[] cell_offsets;
	uint[] cell_indices;
	bool has_grid;
}

struct AoResult @private
{
	float ao;
	float contact_ao;
	Vec3f bent_normal;
}

struct BakeWorkerCtx @local
{
	BakedMaps* maps;
	collision::TriBVH* bvh;
	EdgeAccel* convex_edges;
	EdgeAccel* concave_edges;
	uint y_start;
	uint y_end;
	uint ao_samples;
	float ao_radius;
	float ao_bias;
	bool bake_thickness;
	float thickness_radius;
	bool bake_seams;
	mesh::SceneContactField* seam_field;
	int seam_self_id;
	int[] texel_seam_ids;
	float seam_radius;
}

fn uint resolve_res(uint res) @private @inline
{
	if (res == 0) return DEFAULT_BAKE_RES;
	return math::clamp(res, MIN_BAKE_RES, MAX_BAKE_RES);
}

fn uint resolve_ao_samples(BakeOptions opts) @local @inline
{
	if (opts.disable_ao) return 0;
	return opts.ao_samples == 0 ? DEFAULT_AO_SAMPLES : opts.ao_samples;
}

fn float resolve_sharp_deg(float deg) @private @inline
{
	if (deg <= 0.0f) return DEFAULT_SHARP_ANGLE_DEG;
	return math::clamp(deg, 0.01f, 180.0f);
}

fn uint resolve_gutter(BakeOptions opts) @private @inline
{
	if (opts.no_dilation) return 0;
	return opts.gutter_px == 0 ? DEFAULT_GUTTER_PX : opts.gutter_px;
}

fn uint resolve_threads(uint requested, uint res) @private
{
	$if env::WASM:
		return 1;
	$else
		uint count = requested;
		if (count == 0)
		{
			if (res <= 64) return 1;
			int cpus = 4;
			$if $defined(os::num_cpu):
				cpus = os::num_cpu();
			$endif
			count = (uint)math::clamp(cpus, 1, 8);
		}
		return math::clamp(count, 1u, res);
	$endif
}

fn void hash_u64(ulong* h, ulong v) @private @inline
{
	*h ^= v;
	*h *= 0x100000001b3;
}

fn void hash_f32(ulong* h, float v) @private @inline
{
	float norm = v == 0.0f ? 0.0f : v;
	hash_u64(h, (ulong)bitcast(norm, uint));
}

fn void hash_f64(ulong* h, double v) @private @inline
{
	double norm = v == 0.0 ? 0.0 : v;
	hash_u64(h, bitcast(norm, ulong));
}

<*
 Compute a deterministic 64-bit hash over `m`'s geometry, UVs, pivot, shading settings,
 and effective bake options (excluding thread count) for bake-cache reuse.

 @param [&in] m : "Mesh to hash"
 @param opts : "Bake options affecting output maps"

 @return "Deterministic 64-bit bake cache key"
*>
fn ulong compute_mesh_bake_hash(mesh::PolyMesh* m, BakeOptions opts = {})
{
	ulong h = 0xcbf29ce484222325;

	hash_u64(&h, (ulong)m.verts.len());
	foreach (v : m.verts)
	{
		hash_f64(&h, v.x);
		hash_f64(&h, v.y);
		hash_f64(&h, v.z);
	}

	hash_u64(&h, (ulong)m.faces.len());
	foreach (f : m.faces)
	{
		hash_u64(&h, (ulong)f.start);
		hash_u64(&h, (ulong)f.count);
		hash_u64(&h, (ulong)f.material);
		hash_u64(&h, (ulong)f.smooth_mode.ordinal);
		hash_f32(&h, f.smooth_angle_deg);
	}

	hash_u64(&h, (ulong)m.face_verts.len());
	foreach (vi : m.face_verts) hash_u64(&h, (ulong)vi);

	hash_u64(&h, (ulong)m.uvs.len());
	foreach (uv : m.uvs)
	{
		hash_f32(&h, uv.x);
		hash_f32(&h, uv.y);
	}

	hash_f64(&h, m.pivot.x);
	hash_f64(&h, m.pivot.y);
	hash_f64(&h, m.pivot.z);
	hash_u64(&h, m.smooth_shading ? 1 : 0);
	hash_f32(&h, m.smooth_angle_deg);

	hash_u64(&h, (ulong)m.edge_creases.len());
	if (m.edge_creases.len() > 0)
	{
		// Order-independent mix so HashMap bucket iteration order never affects the cache key.
		ulong crease_xor = 0;
		ulong crease_sum = 0;
		m.edge_creases.@each_entry(; entry)
		{
			ulong eh = 0xcbf29ce484222325;
			hash_u64(&eh, entry.key);
			hash_f64(&eh, entry.value);
			ulong mixed = kmath::splitmix64(eh);
			crease_xor ^= mixed;
			crease_sum += mixed;
		};
		hash_u64(&h, crease_xor);
		hash_u64(&h, crease_sum);
	}

	hash_u64(&h, (ulong)resolve_res(opts.res));
	hash_u64(&h, (ulong)resolve_ao_samples(opts));
	hash_u64(&h, opts.disable_ao ? 1 : 0);
	hash_f32(&h, opts.ao_radius <= 0.0f ? 0.0f : opts.ao_radius);
	hash_u64(&h, opts.bake_thickness ? 1 : 0);
	hash_f32(&h, opts.thickness_radius <= 0.0f ? 0.0f : opts.thickness_radius);
	hash_u64(&h, opts.bake_seams ? 1 : 0);
	hash_f32(&h, opts.seam_radius <= 0.0f ? 0.0f : opts.seam_radius);
	hash_u64(&h, opts.has_seam_self_id ? 1 : 0);
	hash_u64(&h, opts.has_seam_self_id ? (ulong)(uint)opts.seam_self_id : 0);
	hash_f32(&h, resolve_sharp_deg(opts.sharp_angle_deg));
	hash_f32(&h, opts.edge_width <= 0.0f ? 0.0f : opts.edge_width);
	hash_u64(&h, (ulong)resolve_gutter(opts));
	hash_u64(&h, opts.no_dilation ? 1 : 0);
	hash_u64(&h, opts.filter_material ? 1 : 0);
	hash_u64(&h, opts.filter_material ? (ulong)opts.material_filter : 0);

	return kmath::splitmix64(h);
}

alias BandWorkerFn @private = fn void(void*);

struct BandTask @local
{
	BandWorkerFn work;
	void* arg;
}

fn int band_worker_trampoline(void* raw) @local
{
	@pool_init(mem, 64 * 1024)
	{
		BandTask* task = (BandTask*)raw;
		task.work(task.arg);
	};
	return 0;
}

fn void compute_band_range(uint band_idx, uint band_count, uint height, uint* out_y0, uint* out_y1) @private @inline
{
	*out_y0 = (uint)(((ulong)band_idx * (ulong)height) / (ulong)band_count);
	*out_y1 = (uint)(((ulong)(band_idx + 1) * (ulong)height) / (ulong)band_count);
}

fn void run_worker_bands(void* items_base, sz item_stride, sz count, BandWorkerFn work) @private
{
	if (count == 0) return;
	if (count == 1)
	{
		work(items_base);
		return;
	}

	$if env::WASM:
		char* base = (char*)items_base;
		for (sz i = 0; i < count; i++)
		{
			work(base + i * item_stride);
		}
		return;
	$else
		@pool()
		{
			sz spawned_count = count - 1;
			Thread[] threads = alloc::new_array(tmem, Thread, spawned_count);
			bool[] started = alloc::new_array(tmem, bool, spawned_count);
			BandTask[] tasks = alloc::new_array(tmem, BandTask, spawned_count);
			char* base = (char*)items_base;

			for (sz i = 1; i < count; i++)
			{
				tasks[i - 1] = { .work = work, .arg = base + i * item_stride };
				if (try threads[i - 1].create(&band_worker_trampoline, &tasks[i - 1]))
				{
					started[i - 1] = true;
				}
				else
				{
					// Fall back to inline execution if thread creation is constrained.
					work(tasks[i - 1].arg);
				}
			}

			// Run band 0 on the caller thread while workers execute bands 1..N-1.
			work(base);

			for (sz i = 0; i < spawned_count; i++)
			{
				if (started[i]) (void)threads[i].join();
			}
		};
	$endif
}

fn void blend_texel_curvature_and_cavity(
	BakedMaps* maps,
	sz idx,
	float smooth_curv,
	float sharp_convex,
	float concave,
	float ao) @private @inline
{
	float sharp_mag = math::max(sharp_convex, concave);
	float curv = math::clamp(
		smooth_curv * (1.0f - sharp_mag) + (sharp_convex - concave),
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

fn Vec3f compute_bbox_norm(Vec3f wp, Vec3f bbox_min, Vec3f bbox_size) @local @inline
{
	float bx = bbox_size.x > 1e-6f ? math::clamp((wp.x - bbox_min.x) / bbox_size.x, 0.0f, 1.0f) : 0.5f;
	float by = bbox_size.y > 1e-6f ? math::clamp((wp.y - bbox_min.y) / bbox_size.y, 0.0f, 1.0f) : 0.5f;
	float bz = bbox_size.z > 1e-6f ? math::clamp((wp.z - bbox_min.z) / bbox_size.z, 0.0f, 1.0f) : 0.5f;
	return { bx, by, bz };
}

fn float edge_fn_2d(Vec2f a, Vec2f b, Vec2f p) @private @inline
{
	return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
}

fn ulong weld_cell_key(long ix, long iy, long iz) @private @inline
{
	ulong hx = (ulong)ix * 73856093;
	ulong hy = (ulong)iy * 19349663;
	ulong hz = (ulong)iz * 83492791;
	return kmath::splitmix64(hx ^ hy ^ hz);
}

fn sz? lookup_welded_vert(
	Vec3f p,
	long cx,
	long cy,
	long cz,
	float eps_sq,
	HashMap {ulong, sz}* cell_head,
	List {Vec3f}* welded_pos,
	List {sz}* vert_next) @private
{
	for (long dx = -1; dx <= 1; dx++)
	{
		for (long dy = -1; dy <= 1; dy++)
		{
			for (long dz = -1; dz <= 1; dz++)
			{
				ulong key = weld_cell_key(cx + dx, cy + dy, cz + dz);
				if (try head = (*cell_head)[key])
				{
					sz cur = head;
					while (cur >= 0)
					{
						Vec3f diff = p - (*welded_pos)[cur];
						if (diff.dot(diff) <= eps_sq) return cur;
						cur = (*vert_next)[cur];
					}
				}
			}
		}
	}
	return NOT_FOUND~;
}

// Weld duplicate seam vertices within a bbox-scaled epsilon into `welded_pos`, populating `out_to_welded`.
// Uses caller's `@pool()` `tmem` for scratch hash tables.
fn void weld_positions_spatial(
	Vec3f[] positions,
	float avg_bbox,
	List {Vec3f}* welded_pos,
	uint[] out_to_welded) @private
{
	sz pos_count = positions.len;
	float weld_eps = math::max(1e-6f, avg_bbox * 1e-5f);
	float inv_eps = 1.0f / weld_eps;
	float weld_eps_sq = weld_eps * weld_eps;

	HashMap {ulong, sz} cell_head;
	cell_head.tinit(pos_count * 2 + 16);
	List {sz} vert_next;
	vert_next.tinit(pos_count);

	for (sz vi = 0; vi < pos_count; vi++)
	{
		Vec3f p = positions[vi];
		long cx = (long)math::floor(p.x * inv_eps);
		long cy = (long)math::floor(p.y * inv_eps);
		long cz = (long)math::floor(p.z * inv_eps);

		if (try found = lookup_welded_vert(p, cx, cy, cz, weld_eps_sq, &cell_head, welded_pos, &vert_next))
		{
			out_to_welded[vi] = (uint)found;
			continue;
		}

		ulong key = weld_cell_key(cx, cy, cz);
		sz prev = cell_head[key] ?? -1;
		sz idx = welded_pos.len();
		welded_pos.push(p);
		vert_next.push(prev);
		cell_head[key] = idx;
		out_to_welded[vi] = (uint)idx;
	}
}

fn float corner_angle_rad(Vec3f a, Vec3f b, Vec3f c) @private @inline
{
	Vec3f e1 = kmath::vec3f_safe_norm(b - a);
	Vec3f e2 = kmath::vec3f_safe_norm(c - a);
	if (e1.dot(e1) < 0.5f || e2.dot(e2) < 0.5f) return 0.0f;
	return math::acos(math::clamp(e1.dot(e2), -1.0f, 1.0f));
}

fn void scatter_tri_curvature_to_corners(
	float[] tri_val,
	float[] corner_out,
	sz tri_count,
	Vec3f[] tri_n,
	uint[] c_welded,
	float[] c_weight,
	sz[] c_tri,
	sz[] c_next,
	sz[] w_head,
	uint[] w_deg,
	Vec3f[] w_avg_n,
	float cos_sharp,
	float[] tri_cos_sharp = {}) @local
{
	@pool()
	{
		sz w_count = w_head.len;
		float[] w_avg_val = alloc::new_array(tmem, float, w_count);
		for (sz w = 0; w < w_count; w++)
		{
			if (w_deg[w] <= 64) continue;
			float sum_v = 0.0f;
			float sum_w = 0.0f;
			sz cur = w_head[w];
			while (cur >= 0)
			{
				float wt = c_weight[cur];
				sum_v += tri_val[c_tri[cur]] * wt;
				sum_w += wt;
				cur = c_next[cur];
			}
			w_avg_val[w] = sum_w > 1e-12f ? (sum_v / sum_w) : 0.0f;
		}

		for (sz ti = 0; ti < tri_count; ti++)
		{
			Vec3f fn_self = tri_n[ti];
			if (fn_self.dot(fn_self) < 0.5f)
			{
				corner_out[ti * 3 + 0] = 0.0f;
				corner_out[ti * 3 + 1] = 0.0f;
				corner_out[ti * 3 + 2] = 0.0f;
				continue;
			}

			float self_v = tri_val[ti];
			float self_cos = tri_cos_sharp.len == tri_count ? tri_cos_sharp[ti] : cos_sharp;
			for (sz k = 0; k < 3; k++)
			{
				sz c = ti * 3 + k;
				uint w = c_welded[c];
				if (w_deg[w] > 64)
				{
					corner_out[c] = fn_self.dot(w_avg_n[w]) >= self_cos ? w_avg_val[w] : self_v;
					continue;
				}

				float sum_v = 0.0f;
				float sum_w = 0.0f;
				sz cur = w_head[w];
				while (cur >= 0)
				{
					sz adj_ti = c_tri[cur];
					float pair_cos = tri_cos_sharp.len == tri_count
						? math::max(self_cos, tri_cos_sharp[adj_ti])
						: cos_sharp;
					if (fn_self.dot(tri_n[adj_ti]) >= pair_cos)
					{
						float adj_v = tri_val[adj_ti];
						float dh = adj_v - self_v;
						// Bilateral curvature weight preserves C1 flat-panel-to-fillet transitions.
						float wt = c_weight[cur] / (1.0f + 16.0f * dh * dh);
						sum_v += adj_v * wt;
						sum_w += wt;
					}
					cur = c_next[cur];
				}
				corner_out[c] = sum_w > 1e-12f ? (sum_v / sum_w) : self_v;
			}
		}
	};
}

// Compute signed multi-scale geometric mean curvature per triangle corner in `[-1, 1]`.
// Welds split UV/seam vertices by position, respects sharp creases >= `sharp_deg` so flat
// faces stay flat, evaluates the exact triangle shape operator trace(G^-1 B), and combines
// fine + 2-pass smoothed medium scales.
fn void compute_corner_curvatures(
	mesh::TriMesh* target_tri,
	float avg_bbox,
	float sharp_deg,
	float[] corner_curv,
	float[] tri_cos_sharp = {}) @private => @pool()
{
	sz pos_count = target_tri.positions.len();
	sz tri_count = target_tri.indices.len() / 3;
	sz corner_count = tri_count * 3;
	if (pos_count == 0 || tri_count == 0) return;

	List {Vec3f} welded_pos;
	welded_pos.tinit(pos_count);
	uint[] tri_to_welded = alloc::new_array(tmem, uint, pos_count);
	weld_positions_spatial(target_tri.positions.array_view(), avg_bbox, &welded_pos, tri_to_welded);

	sz w_count = welded_pos.len();
	sz[] w_head = alloc::new_array(tmem, sz, w_count);
	foreach (&h : w_head) *h = -1;
	uint[] w_deg = alloc::new_array(tmem, uint, w_count);
	Vec3f[] w_avg_n = alloc::new_array(tmem, Vec3f, w_count);

	sz[] c_next = alloc::new_array(tmem, sz, corner_count);
	sz[] c_tri = alloc::new_array(tmem, sz, corner_count);
	uint[] c_welded = alloc::new_array(tmem, uint, corner_count);
	float[] c_weight = alloc::new_array(tmem, float, corner_count);
	Vec3f[] tri_n = alloc::new_array(tmem, Vec3f, tri_count);

	for (sz ti = 0; ti < tri_count; ti++)
	{
		uint w0 = tri_to_welded[target_tri.indices[ti * 3 + 0]];
		uint w1 = tri_to_welded[target_tri.indices[ti * 3 + 1]];
		uint w2 = tri_to_welded[target_tri.indices[ti * 3 + 2]];
		c_welded[ti * 3 + 0] = w0;
		c_welded[ti * 3 + 1] = w1;
		c_welded[ti * 3 + 2] = w2;
		if (w0 == w1 || w1 == w2 || w2 == w0) continue;

		Vec3f p0 = welded_pos[(sz)w0];
		Vec3f p1 = welded_pos[(sz)w1];
		Vec3f p2 = welded_pos[(sz)w2];
		Vec3f cross_v = (p1 - p0).cross(p2 - p0);
		float cross_len = math::sqrt(cross_v.dot(cross_v));
		if (cross_len <= 1e-12f) continue;

		Vec3f fn_v = cross_v / cross_len;
		float area = 0.5f * cross_len;
		tri_n[ti] = fn_v;

		// Weight by area * interior angle so quad triangulations stay diagonal-invariant.
		float[3] wt = {
			area * corner_angle_rad(p0, p1, p2),
			area * corner_angle_rad(p1, p2, p0),
			area * corner_angle_rad(p2, p0, p1),
		};

		for (sz k = 0; k < 3; k++)
		{
			sz c = ti * 3 + k;
			uint w = c_welded[c];
			c_tri[c] = ti;
			c_weight[c] = wt[k];
			c_next[c] = w_head[w];
			w_head[w] = c;
			w_deg[w]++;
			w_avg_n[w] += fn_v * wt[k];
		}
	}

	for (sz w = 0; w < w_count; w++)
	{
		w_avg_n[w] = kmath::vec3f_safe_norm(w_avg_n[w]);
	}

	float cos_sharp = (float)math::cos(kmath::deg_to_rad((double)sharp_deg));
	Vec3f[] c_norm = alloc::new_array(tmem, Vec3f, corner_count);

	for (sz ti = 0; ti < tri_count; ti++)
	{
		Vec3f fn_self = tri_n[ti];
		if (fn_self.dot(fn_self) < 0.5f) continue;

		float self_cos = tri_cos_sharp.len == tri_count ? tri_cos_sharp[ti] : cos_sharp;
		for (sz k = 0; k < 3; k++)
		{
			sz c = ti * 3 + k;
			uint w = c_welded[c];
			if (w_deg[w] > 64)
			{
				Vec3f avg = w_avg_n[w];
				c_norm[c] = (avg.dot(avg) > 0.5f && fn_self.dot(avg) >= self_cos) ? avg : fn_self;
				continue;
			}

			Vec3f acc = { 0, 0, 0 };
			sz cur = w_head[w];
			while (cur >= 0)
			{
				sz adj_ti = c_tri[cur];
				float pair_cos = tri_cos_sharp.len == tri_count
					? math::max(self_cos, tri_cos_sharp[adj_ti])
					: cos_sharp;
				if (fn_self.dot(tri_n[adj_ti]) >= pair_cos)
				{
					acc += tri_n[adj_ti] * c_weight[cur];
				}
				cur = c_next[cur];
			}
			Vec3f smoothed = kmath::vec3f_safe_norm(acc);
			c_norm[c] = smoothed.dot(smoothed) > 0.5f ? smoothed : fn_self;
		}
	}

	// Calibrate shape-operator curvature to bevel/feature scale so gentle broad cylinders
	// and organic limbs don't saturate while beveled fillets and ridges stand out cleanly.
	float scale_l = math::max(avg_bbox * 0.085f, 1e-4f);
	float min_det = 1e-12f * scale_l * scale_l;
	float[] h_tri = alloc::new_array(tmem, float, tri_count);

	for (sz ti = 0; ti < tri_count; ti++)
	{
		if (tri_n[ti].dot(tri_n[ti]) < 0.5f) continue;
		Vec3f p0 = welded_pos[(sz)c_welded[ti * 3 + 0]];
		Vec3f p1 = welded_pos[(sz)c_welded[ti * 3 + 1]];
		Vec3f p2 = welded_pos[(sz)c_welded[ti * 3 + 2]];

		Vec3f e1 = p1 - p0;
		Vec3f e2 = p2 - p0;
		Vec3f dn1 = c_norm[ti * 3 + 1] - c_norm[ti * 3 + 0];
		Vec3f dn2 = c_norm[ti * 3 + 2] - c_norm[ti * 3 + 0];

		float g11 = e1.dot(e1);
		float g12 = e1.dot(e2);
		float g22 = e2.dot(e2);
		float det_g = g11 * g22 - g12 * g12;
		if (det_g <= min_det) continue;

		float trace_s = (g22 * dn1.dot(e1) - g12 * (dn1.dot(e2) + dn2.dot(e1)) + g11 * dn2.dot(e2)) / det_g;
		h_tri[ti] = math::clamp(0.5f * trace_s * scale_l, -8.0f, 8.0f);
	}

	float[] h_c_fine = alloc::new_array(tmem, float, corner_count);
	scatter_tri_curvature_to_corners(
		h_tri, h_c_fine, tri_count, tri_n, c_welded, c_weight, c_tri, c_next, w_head, w_deg, w_avg_n, cos_sharp, tri_cos_sharp);

	// 2 passes of crease-respecting Laplacian smoothing for smooth vertex curvature,
	// plus 6 further passes for broad neighborhood curvature so high-pass ridge detection
	// isolates bevels/ridges without flagging uniform cylinders or broad organic limbs.
	float[] h_t_smooth = alloc::new_array(tmem, float, tri_count);
	float[] h_c_med = alloc::new_array(tmem, float, corner_count);
	float[] h_c_broad = alloc::new_array(tmem, float, corner_count);

	for (sz ti = 0; ti < tri_count; ti++)
	{
		h_t_smooth[ti] = (h_c_fine[ti * 3 + 0] + h_c_fine[ti * 3 + 1] + h_c_fine[ti * 3 + 2]) * (1.0f / 3.0f);
	}
	scatter_tri_curvature_to_corners(
		h_t_smooth, h_c_med, tri_count, tri_n, c_welded, c_weight, c_tri, c_next, w_head, w_deg, w_avg_n, cos_sharp, tri_cos_sharp);

	for (sz ti = 0; ti < tri_count; ti++)
	{
		h_t_smooth[ti] = (h_c_med[ti * 3 + 0] + h_c_med[ti * 3 + 1] + h_c_med[ti * 3 + 2]) * (1.0f / 3.0f);
	}
	scatter_tri_curvature_to_corners(
		h_t_smooth, h_c_med, tri_count, tri_n, c_welded, c_weight, c_tri, c_next, w_head, w_deg, w_avg_n, cos_sharp, tri_cos_sharp);

	for (sz i = 0; i < corner_count; i++) h_c_broad[i] = h_c_med[i];
	for (int pass = 0; pass < 6; pass++)
	{
		for (sz ti = 0; ti < tri_count; ti++)
		{
			h_t_smooth[ti] = (h_c_broad[ti * 3 + 0] + h_c_broad[ti * 3 + 1] + h_c_broad[ti * 3 + 2]) * (1.0f / 3.0f);
		}
		scatter_tri_curvature_to_corners(
			h_t_smooth, h_c_broad, tri_count, tri_n, c_welded, c_weight, c_tri, c_next, w_head, w_deg, w_avg_n, cos_sharp, tri_cos_sharp);
	}

	for (sz ti = 0; ti < tri_count; ti++)
	{
		for (sz k = 0; k < 3; k++)
		{
			sz c = ti * 3 + k;
			// Sign-preserving high-pass contrast: suppresses constant-curvature cylinders/spheres
			// and avoids opposite-sign halos on flat faces bordering bevels, while amplifying
			// localized bevel fillets, sculpted ridges, and crevices.
			float smooth_h = 0.50f * h_c_fine[c] + 0.50f * h_c_med[c];
			float high_pass = smooth_h >= 0.0f
				? math::max(0.0f, smooth_h - math::max(0.0f, h_c_broad[c]))
				: -math::max(0.0f, -smooth_h - math::max(0.0f, -h_c_broad[c]));
			float c_base = math::tanh(smooth_h * 1.15f);
			float c_ridge = math::tanh(high_pass * 6.0f);
			corner_curv[c] = math::clamp(c_base * 0.22f + c_ridge * 0.90f, -1.0f, 1.0f);
		}
	}
}

fn void write_raster_texel(
	BakedMaps* maps,
	sz idx,
	Vec3f wp,
	Vec3f n,
	Vec4f tan,
	float curv,
	uint mat_id,
	Vec3f bbox_min,
	Vec3f bbox_size) @local @inline
{
	maps.position[idx] = wp;
	maps.normal[idx] = n;
	maps.bent_normal[idx] = n;
	maps.tangent[idx] = tan;
	maps.curvature[idx] = curv;
	maps.bbox_norm[idx] = compute_bbox_norm(wp, bbox_min, bbox_size);
	maps.mat_id[idx] = mat_id;
	maps.valid[idx] = true;
}

fn Vec4f compute_texel_tangent(
	Vec3f n,
	bool has_vertex_tangents,
	Vec4f t0,
	Vec4f t1,
	Vec4f t2,
	float w0,
	float w1,
	float w2,
	bool has_tri_uv_tb,
	Vec3f tri_t,
	Vec3f tri_b) @local @inline
{
	if (has_vertex_tangents)
	{
		Vec3f ti = {
			t0.x * w0 + t1.x * w1 + t2.x * w2,
			t0.y * w0 + t1.y * w1 + t2.y * w2,
			t0.z * w0 + t1.z * w1 + t2.z * w2,
		};
		Vec3f ortho = kmath::vec3f_safe_norm(ti - n * n.dot(ti));
		if (ortho.dot(ortho) > 0.5f)
		{
			float sign = (t0.w * w0 + t1.w * w1 + t2.w * w2) < 0.0f ? -1.0f : 1.0f;
			return { ortho.x, ortho.y, ortho.z, sign };
		}
	}

	if (has_tri_uv_tb)
	{
		Vec3f ortho = kmath::vec3f_safe_norm(tri_t - n * n.dot(tri_t));
		if (ortho.dot(ortho) > 0.5f)
		{
			float sign = n.cross(ortho).dot(tri_b) < 0.0f ? -1.0f : 1.0f;
			return { ortho.x, ortho.y, ortho.z, sign };
		}
	}

	return kmath::fallback_tangent_f(n);
}

fn double rasterize_uv_attributes(
	mesh::TriMesh* target_tri,
	mesh::TriMesh* src_uv_tri,
	float[] corner_curv,
	Vec3f pivot_f,
	Vec3f bbox_min,
	Vec3f bbox_size,
	bool filter_material,
	mesh::MatId material_filter,
	BakedMaps* maps,
	int[] tri_seam_ids = {},
	int[] texel_seam_ids = {}) @local
{
	uint res = maps.width;
	float f_res = (float)res;
	bool has_tangents = target_tri.tangents.len() == target_tri.positions.len();
	sz tri_count = target_tri.indices.len() / 3;
	bool has_seam_ids = tri_seam_ids.len == tri_count && texel_seam_ids.len >= (sz)res * (sz)res;
	bool has_tri_mats = target_tri.tri_materials.len() == tri_count;
	bool has_src = src_uv_tri != null
		&& src_uv_tri.indices.len() == target_tri.indices.len()
		&& src_uv_tri.uvs.len() == src_uv_tri.positions.len();
	bool has_src_tan = has_src && src_uv_tri.tangents.len() == src_uv_tri.positions.len();
	if (has_src)
	{
		sz count = (sz)maps.width * (sz)maps.height;
		maps.src_uv = alloc::new_array(maps.allocator, Vec2f, count);
		maps.src_tangent = alloc::new_array(maps.allocator, Vec4f, count);
		for (sz i = 0; i < count; i++) maps.src_tangent[i] = { 1, 0, 0, 1 };
	}
	double total_area_3d = 0.0;

	for (sz ti = 0; ti < tri_count; ti++)
	{
		mesh::MatId tri_mat = has_tri_mats ? target_tri.tri_materials[ti] : (mesh::MatId)0;
		if (filter_material && tri_mat != material_filter) continue;

		uint i0 = target_tri.indices[ti * 3 + 0];
		uint i1 = target_tri.indices[ti * 3 + 1];
		uint i2 = target_tri.indices[ti * 3 + 2];

		Vec2f uv0 = target_tri.uvs[(sz)i0];
		Vec2f uv1 = target_tri.uvs[(sz)i1];
		Vec2f uv2 = target_tri.uvs[(sz)i2];

		Vec2f p0 = uv0 * f_res;
		Vec2f p1 = uv1 * f_res;
		Vec2f p2 = uv2 * f_res;

		float area = edge_fn_2d(p0, p1, p2);
		if (math::abs(area) < 1e-8f) continue;
		float inv_area = 1.0f / area;

		int min_x = math::max(0, (int)math::floor(math::min(p0.x, math::min(p1.x, p2.x))));
		int max_x = math::min((int)res - 1, (int)math::ceil(math::max(p0.x, math::max(p1.x, p2.x))));
		int min_y = math::max(0, (int)math::floor(math::min(p0.y, math::min(p1.y, p2.y))));
		int max_y = math::min((int)res - 1, (int)math::ceil(math::max(p0.y, math::max(p1.y, p2.y))));
		if (min_x > max_x || min_y > max_y) continue;

		Vec3f v0 = target_tri.positions[(sz)i0] + pivot_f;
		Vec3f v1 = target_tri.positions[(sz)i1] + pivot_f;
		Vec3f v2 = target_tri.positions[(sz)i2] + pivot_f;

		Vec3f n0 = target_tri.normals[(sz)i0];
		Vec3f n1 = target_tri.normals[(sz)i1];
		Vec3f n2 = target_tri.normals[(sz)i2];

		float cv0 = corner_curv[ti * 3 + 0];
		float cv1 = corner_curv[ti * 3 + 1];
		float cv2 = corner_curv[ti * 3 + 2];

		Vec3f tri_cross = (v1 - v0).cross(v2 - v0);
		total_area_3d += 0.5 * (double)math::sqrt(tri_cross.dot(tri_cross));
		Vec3f geo_n = kmath::vec3f_safe_norm(tri_cross);
		if (geo_n.dot(geo_n) < 0.5f) geo_n = { 0.0f, 1.0f, 0.0f };

		Vec4f t0 = {};
		Vec4f t1 = {};
		Vec4f t2 = {};
		if (has_tangents)
		{
			t0 = target_tri.tangents[(sz)i0];
			t1 = target_tri.tangents[(sz)i1];
			t2 = target_tri.tangents[(sz)i2];
		}

		// Derive a UV-aligned triangle tangent basis when MikkTSpace tangents are absent.
		Vec3f tri_t = { 0, 0, 0 };
		Vec3f tri_b = { 0, 0, 0 };
		bool has_tri_uv_tb = false;
		if (!has_tangents)
		{
			Vec3f dp1 = v1 - v0;
			Vec3f dp2 = v2 - v0;
			Vec2f duv1 = uv1 - uv0;
			Vec2f duv2 = uv2 - uv0;
			float det = duv1.x * duv2.y - duv2.x * duv1.y;
			if (math::abs(det) > 1e-10f)
			{
				float inv_det = 1.0f / det;
				tri_t = (dp1 * duv2.y - dp2 * duv1.y) * inv_det;
				// Negate dP/dv so fallback bitangent matches glTF/OpenGL green-up (-V).
				tri_b = (dp1 * duv2.x - dp2 * duv1.x) * inv_det;
				has_tri_uv_tb = true;
			}
		}

		Vec2f suv0 = {};
		Vec2f suv1 = {};
		Vec2f suv2 = {};
		Vec4f st0 = {};
		Vec4f st1 = {};
		Vec4f st2 = {};
		Vec3f src_tri_t = { 0, 0, 0 };
		Vec3f src_tri_b = { 0, 0, 0 };
		bool has_src_tri_tb = false;
		if (has_src)
		{
			uint si0 = src_uv_tri.indices[ti * 3 + 0];
			uint si1 = src_uv_tri.indices[ti * 3 + 1];
			uint si2 = src_uv_tri.indices[ti * 3 + 2];
			suv0 = src_uv_tri.uvs[(sz)si0];
			suv1 = src_uv_tri.uvs[(sz)si1];
			suv2 = src_uv_tri.uvs[(sz)si2];
			if (has_src_tan)
			{
				st0 = src_uv_tri.tangents[(sz)si0];
				st1 = src_uv_tri.tangents[(sz)si1];
				st2 = src_uv_tri.tangents[(sz)si2];
			}
			else
			{
				Vec3f dp1 = v1 - v0;
				Vec3f dp2 = v2 - v0;
				Vec2f duv1 = suv1 - suv0;
				Vec2f duv2 = suv2 - suv0;
				float sdet = duv1.x * duv2.y - duv2.x * duv1.y;
				if (math::abs(sdet) > 1e-10f)
				{
					float inv_sdet = 1.0f / sdet;
					src_tri_t = (dp1 * duv2.y - dp2 * duv1.y) * inv_sdet;
					src_tri_b = (dp1 * duv2.x - dp2 * duv1.x) * inv_sdet;
					has_src_tri_tb = true;
				}
			}
		}

		bool any_hit = false;
		for (int y = min_y; y <= max_y; y++)
		{
			float py = (float)y + 0.5f;
			sz row_off = (sz)y * (sz)res;
			for (int x = min_x; x <= max_x; x++)
			{
				Vec2f pt = { (float)x + 0.5f, py };
				float w0 = edge_fn_2d(p1, p2, pt) * inv_area;
				float w1 = edge_fn_2d(p2, p0, pt) * inv_area;
				float w2 = 1.0f - w0 - w1;
				if (w0 < BARY_EPS || w1 < BARY_EPS || w2 < BARY_EPS) continue;

				w0 = math::max(w0, 0.0f);
				w1 = math::max(w1, 0.0f);
				w2 = math::max(w2, 0.0f);
				float w_sum = w0 + w1 + w2;
				if (w_sum <= 1e-8f) continue;
				float inv_w = 1.0f / w_sum;
				w0 *= inv_w;
				w1 *= inv_w;
				w2 *= inv_w;

				Vec3f wp = v0 * w0 + v1 * w1 + v2 * w2;
				Vec3f n = kmath::vec3f_safe_norm(n0 * w0 + n1 * w1 + n2 * w2);
				if (n.dot(n) < 0.5f) n = geo_n;

				Vec4f tan = compute_texel_tangent(
					n, has_tangents, t0, t1, t2, w0, w1, w2, has_tri_uv_tb, tri_t, tri_b);
				float curv = math::clamp(cv0 * w0 + cv1 * w1 + cv2 * w2, -1.0f, 1.0f);
				sz dst_idx = row_off + (sz)x;
				write_raster_texel(maps, dst_idx, wp, n, tan, curv, (uint)tri_mat, bbox_min, bbox_size);
				if (has_seam_ids) texel_seam_ids[dst_idx] = tri_seam_ids[ti];
				if (has_src)
				{
					maps.src_uv[dst_idx] = suv0 * w0 + suv1 * w1 + suv2 * w2;
					maps.src_tangent[dst_idx] = compute_texel_tangent(
						n, has_src_tan, st0, st1, st2, w0, w1, w2, has_src_tri_tb, src_tri_t, src_tri_b);
				}
				any_hit = true;
			}
		}

		// Keep sub-texel UV slivers from vanishing completely if their centroid is uncovered.
		if (!any_hit)
		{
			int cx = (int)math::floor((p0.x + p1.x + p2.x) * (1.0f / 3.0f));
			int cy = (int)math::floor((p0.y + p1.y + p2.y) * (1.0f / 3.0f));
			if (cx >= 0 && cx < (int)res && cy >= 0 && cy < (int)res)
			{
				sz c_idx = (sz)cy * (sz)res + (sz)cx;
				if (!maps.valid[c_idx])
				{
					float w = 1.0f / 3.0f;
					Vec3f wp = (v0 + v1 + v2) * w;
					Vec3f n = kmath::vec3f_safe_norm((n0 + n1 + n2) * w);
					if (n.dot(n) < 0.5f) n = geo_n;
					Vec4f tan = compute_texel_tangent(
						n, has_tangents, t0, t1, t2, w, w, w, has_tri_uv_tb, tri_t, tri_b);
					float curv = math::clamp((cv0 + cv1 + cv2) * w, -1.0f, 1.0f);
					write_raster_texel(maps, c_idx, wp, n, tan, curv, (uint)tri_mat, bbox_min, bbox_size);
					if (has_seam_ids) texel_seam_ids[c_idx] = tri_seam_ids[ti];
					if (has_src)
					{
						maps.src_uv[c_idx] = (suv0 + suv1 + suv2) * w;
						maps.src_tangent[c_idx] = compute_texel_tangent(
							n, has_src_tan, st0, st1, st2, w, w, w, has_src_tri_tb, src_tri_t, src_tri_b);
					}
				}
			}
		}
	}

	return total_area_3d;
}

fn Vec3d baker_directed_edge(mesh::PolyMesh* m, sz face_idx, uint a, uint b) @local
{
	uint[] loop = m.face_indices(face_idx);
	for (sz i = 0; i < loop.len; i++)
	{
		uint u = loop[i];
		uint v = loop[(i + 1) % loop.len];
		if (u == a && v == b) return m.verts[(sz)b] - m.verts[(sz)a];
		if (u == b && v == a) return m.verts[(sz)a] - m.verts[(sz)b];
	}
	return { 0, 0, 0 };
}

fn bool baker_is_convex_edge(mesh::PolyMesh* m, mesh::UndirectedEdge e, Vec3d na, Vec3d nb) @local
{
	Vec3d dir = baker_directed_edge(m, e.face_a, e.a, e.b);
	double triple = na.cross(nb).dot(dir);
	if (math::abs(triple) > 1e-12) return triple > 0.0;
	Vec3d ca = mesh::face_centroid(m, e.face_a);
	Vec3d cb = mesh::face_centroid(m, e.face_b);
	return (cb - ca).dot(na) < 0.0;
}

fn void EdgeAccel.free(&self)
{
	if (self.allocator == null) return;
	if (self.segs.len > 0) alloc::free(self.allocator, self.segs);
	if (self.cell_offsets.len > 0) alloc::free(self.allocator, self.cell_offsets);
	if (self.cell_indices.len > 0) alloc::free(self.allocator, self.cell_indices);
	*self = {};
}

struct EdgeCellRange @local
{
	int x0;
	int x1;
	int y0;
	int y1;
	int z0;
	int z1;
}

fn EdgeCellRange edge_seg_cell_bounds(EdgeAccel* self, EdgeSegment s) @local @inline
{
	return {
		.x0 = math::clamp((int)math::floor((s.bb_min.x - self.grid_min.x) * self.inv_cell.x), 0, self.nx - 1),
		.x1 = math::clamp((int)math::floor((s.bb_max.x - self.grid_min.x) * self.inv_cell.x), 0, self.nx - 1),
		.y0 = math::clamp((int)math::floor((s.bb_min.y - self.grid_min.y) * self.inv_cell.y), 0, self.ny - 1),
		.y1 = math::clamp((int)math::floor((s.bb_max.y - self.grid_min.y) * self.inv_cell.y), 0, self.ny - 1),
		.z0 = math::clamp((int)math::floor((s.bb_min.z - self.grid_min.z) * self.inv_cell.z), 0, self.nz - 1),
		.z1 = math::clamp((int)math::floor((s.bb_max.z - self.grid_min.z) * self.inv_cell.z), 0, self.nz - 1),
	};
}

fn void count_edge_seg_cells(EdgeAccel* self, EdgeCellRange r, uint[] counts) @local
{
	for (int cz = r.z0; cz <= r.z1; cz++)
	{
		for (int cy = r.y0; cy <= r.y1; cy++)
		{
			sz base = ((sz)cz * (sz)self.ny + (sz)cy) * (sz)self.nx;
			for (int cx = r.x0; cx <= r.x1; cx++) counts[base + (sz)cx]++;
		}
	}
}

fn void scatter_edge_seg_cells(EdgeAccel* self, EdgeCellRange r, uint seg_idx, uint[] counts) @local
{
	for (int cz = r.z0; cz <= r.z1; cz++)
	{
		for (int cy = r.y0; cy <= r.y1; cy++)
		{
			sz base = ((sz)cz * (sz)self.ny + (sz)cy) * (sz)self.nx;
			for (int cx = r.x0; cx <= r.x1; cx++)
			{
				sz cell = base + (sz)cx;
				uint dst = self.cell_offsets[cell] + counts[cell];
				counts[cell]++;
				self.cell_indices[dst] = seg_idx;
			}
		}
	}
}

fn void EdgeAccel.init_from_list(&self, List {EdgeSegment}* src, float edge_width, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	if (src.len() == 0) return;

	sz n = src.len();
	self.segs = alloc::new_array(allocator, EdgeSegment, n);
	Vec3f gmin = (*src)[0].bb_min;
	Vec3f gmax = (*src)[0].bb_max;
	for (sz i = 0; i < n; i++)
	{
		EdgeSegment s = (*src)[i];
		self.segs[i] = s;
		gmin = math::min(gmin, s.bb_min);
		gmax = math::max(gmax, s.bb_max);
	}
	self.grid_min = gmin;
	self.grid_max = gmax;

	if (n <= FLAT_EDGE_LIMIT) return;

	Vec3f ext = gmax - gmin;
	float max_ext = math::max(ext.x, math::max(ext.y, ext.z));
	float cell_size = math::max(edge_width * 2.0f, max_ext / (float)MAX_EDGE_GRID_DIM);
	if (cell_size < 1e-5f) cell_size = 1e-5f;

	self.nx = math::clamp((int)math::ceil(ext.x / cell_size), 1, MAX_EDGE_GRID_DIM);
	self.ny = math::clamp((int)math::ceil(ext.y / cell_size), 1, MAX_EDGE_GRID_DIM);
	self.nz = math::clamp((int)math::ceil(ext.z / cell_size), 1, MAX_EDGE_GRID_DIM);
	self.inv_cell = {
		ext.x > 1e-6f ? (float)self.nx / ext.x : 0.0f,
		ext.y > 1e-6f ? (float)self.ny / ext.y : 0.0f,
		ext.z > 1e-6f ? (float)self.nz / ext.z : 0.0f,
	};

	sz cell_count = (sz)self.nx * (sz)self.ny * (sz)self.nz;
	self.cell_offsets = alloc::new_array(allocator, uint, cell_count + 1);

	@pool()
	{
		uint[] counts = alloc::new_array(tmem, uint, cell_count);
		for (sz i = 0; i < n; i++)
		{
			count_edge_seg_cells(self, edge_seg_cell_bounds(self, self.segs[i]), counts);
		}

		uint total = 0;
		for (sz c = 0; c < cell_count; c++)
		{
			self.cell_offsets[c] = total;
			total += counts[c];
			counts[c] = 0;
		}
		self.cell_offsets[cell_count] = total;
		self.cell_indices = alloc::new_array(allocator, uint, (sz)total);

		for (sz i = 0; i < n; i++)
		{
			scatter_edge_seg_cells(self, edge_seg_cell_bounds(self, self.segs[i]), (uint)i, counts);
		}
	};

	self.has_grid = true;
}

fn float baker_face_perp_extent(mesh::PolyMesh* m, sz face_idx, Vec3f a, Vec3f ab, float inv_ab_sq) @local
{
	uint[] loop = m.face_indices(face_idx);
	float max_d2 = 0.0f;
	foreach (vi : loop)
	{
		Vec3f p = kmath::vec3d_to_f(m.verts[(sz)vi]);
		Vec3f ap = p - a;
		Vec3f perp = ap - ab * (ap.dot(ab) * inv_ab_sq);
		float d2 = perp.dot(perp);
		if (d2 > max_d2) max_d2 = d2;
	}
	return math::sqrt(max_d2);
}

fn float baker_auto_side_edge_width(float global_w, float face_ext, float peer_ext) @local @inline
{
	if (face_ext <= 1e-6f) return global_w;
	// Narrow bevel/chamfer strips flanking a much wider face stay highlighted across their width.
	if (face_ext <= EDGE_BEVEL_WIDTH_RATIO * global_w && face_ext < EDGE_BEVEL_PEER_RATIO * peer_ext)
	{
		return math::min(global_w, math::max(face_ext, 1e-4f));
	}
	return math::min(global_w, math::max(EDGE_FACE_EXTENT_CAP * face_ext, 1e-4f));
}

fn float eval_edge_segment(EdgeSegment seg, Vec3f p, Vec3f n) @local @inline
{
	if (p.x < seg.bb_min.x || p.x > seg.bb_max.x
		|| p.y < seg.bb_min.y || p.y > seg.bb_max.y
		|| p.z < seg.bb_min.z || p.z > seg.bb_max.z)
	{
		return 0.0f;
	}
	float d0 = n.dot(seg.n0);
	float d1 = n.dot(seg.n1);
	float facing = d0 >= d1 ? d0 : d1;
	if (facing <= EDGE_FACING_MIN) return 0.0f;
	float side_w = d0 >= d1 ? seg.w0 : seg.w1;
	Vec3f ap = p - seg.a;
	float t = math::clamp(ap.dot(seg.ab) * seg.inv_ab_sq, 0.0f, 1.0f);
	Vec3f diff = ap - seg.ab * t;
	float d2 = diff.dot(diff);
	if (d2 >= side_w * side_w) return 0.0f;
	float d = math::sqrt(d2);
	float lateral = 1.0f;
	if (d > 1e-6f)
	{
		lateral = 1.0f - kmath::smoothstep_f(EDGE_LATERAL_MIN, EDGE_LATERAL_MAX, math::abs(diff.dot(n)) / d);
	}
	return (1.0f - kmath::smoothstep_f(0.0f, side_w, d))
		* seg.strength
		* kmath::smoothstep_f(EDGE_FACING_MIN, EDGE_FACING_FULL, facing)
		* lateral;
}

<*
 Strongest proximity in `[0, 1]` to any sharp edge reachable along the surface at `p`.

 @param [&in] self : "Edge accelerator to query"
 @param p : "World-space texel position"
 @param n : "Unit shading normal at p"

 @return "0 when no edge is within its falloff width on the texel's side of the surface"
*>
fn float EdgeAccel.eval_proximity(&self, Vec3f p, Vec3f n)
{
	if (self.segs.len == 0) return 0.0f;
	if (p.x < self.grid_min.x || p.x > self.grid_max.x
		|| p.y < self.grid_min.y || p.y > self.grid_max.y
		|| p.z < self.grid_min.z || p.z > self.grid_max.z)
	{
		return 0.0f;
	}

	float best = 0.0f;

	if (!self.has_grid)
	{
		foreach (seg : self.segs)
		{
			float w = eval_edge_segment(seg, p, n);
			if (w > best) best = w;
		}
		return best;
	}

	int cx = math::clamp((int)math::floor((p.x - self.grid_min.x) * self.inv_cell.x), 0, self.nx - 1);
	int cy = math::clamp((int)math::floor((p.y - self.grid_min.y) * self.inv_cell.y), 0, self.ny - 1);
	int cz = math::clamp((int)math::floor((p.z - self.grid_min.z) * self.inv_cell.z), 0, self.nz - 1);
	sz cell = ((sz)cz * (sz)self.ny + (sz)cy) * (sz)self.nx + (sz)cx;
	uint start = self.cell_offsets[cell];
	uint end = self.cell_offsets[cell + 1];

	for (uint k = start; k < end; k++)
	{
		float w = eval_edge_segment(self.segs[self.cell_indices[k]], p, n);
		if (w > best) best = w;
	}
	return best;
}

fn void extract_sharp_edge_accels(
	mesh::PolyMesh* m,
	float sharp_deg,
	float edge_width,
	bool cap_by_feature,
	EdgeAccel* convex_out,
	EdgeAccel* concave_out,
	Allocator allocator,
	bool respect_face_smooth = false) @private
{
	*convex_out = {};
	*concave_out = {};
	sz face_count = m.faces.len();
	if (face_count == 0 || m.verts.len() == 0) return;

	@pool()
	{
		Vec3d[] fnormals = alloc::new_array(tmem, Vec3d, face_count);
		for (sz fi = 0; fi < face_count; fi++) fnormals[fi] = m.face_normal(fi);

		List {mesh::UndirectedEdge} edges = mesh::extract_edges(m, tmem);

		List {EdgeSegment} convex;
		convex.tinit(32);
		List {EdgeSegment} concave;
		concave.tinit(32);

		double thresh_d = (double)sharp_deg;

		foreach (e : edges)
		{
			if (e.is_boundary || e.face_b < 0) continue;
			double eff_thresh = thresh_d;
			if (respect_face_smooth)
			{
				double edge_smooth = math::min((double)m.face_smooth_angle(e.face_a), (double)m.face_smooth_angle(e.face_b));
				if (edge_smooth > eff_thresh) eff_thresh = edge_smooth;
			}
			if (e.dihedral_deg < eff_thresh - 1e-6) continue;

			Vec3f a = kmath::vec3d_to_f(m.verts[(sz)e.a]);
			Vec3f b = kmath::vec3d_to_f(m.verts[(sz)e.b]);
			Vec3f ab = b - a;
			float ab_sq = ab.dot(ab);
			if (ab_sq <= 1e-12f) continue;

			float inv_ab_sq = 1.0f / ab_sq;
			float strength = 1.0f;
			if (eff_thresh < 89.0)
			{
				strength = math::clamp(((float)e.dihedral_deg - (float)eff_thresh) / (90.0f - (float)eff_thresh), 0.25f, 1.0f);
			}

			float w0 = edge_width;
			float w1 = edge_width;
			if (cap_by_feature)
			{
				float ext0 = baker_face_perp_extent(m, e.face_a, a, ab, inv_ab_sq);
				float ext1 = baker_face_perp_extent(m, e.face_b, a, ab, inv_ab_sq);
				w0 = baker_auto_side_edge_width(edge_width, ext0, ext1);
				w1 = baker_auto_side_edge_width(edge_width, ext1, ext0);
			}

			float seg_pad = math::max(w0, w1);
			Vec3f pad = { seg_pad, seg_pad, seg_pad };
			EdgeSegment seg = {
				.a = a,
				.ab = ab,
				.inv_ab_sq = inv_ab_sq,
				.bb_min = math::min(a, b) - pad,
				.bb_max = math::max(a, b) + pad,
				.strength = strength,
				.n0 = kmath::vec3f_safe_norm(kmath::vec3d_to_f(fnormals[e.face_a])),
				.n1 = kmath::vec3f_safe_norm(kmath::vec3d_to_f(fnormals[e.face_b])),
				.w0 = w0,
				.w1 = w1,
			};

			if (baker_is_convex_edge(m, e, fnormals[e.face_a], fnormals[e.face_b]))
			{
				convex.push(seg);
			}
			else
			{
				concave.push(seg);
			}
		}

		convex_out.init_from_list(&convex, edge_width, allocator);
		concave_out.init_from_list(&concave, edge_width, allocator);
	};
}

fn void collect_occluder_polymesh(
	mesh::PolyMesh* pm,
	Mat4d xform,
	bool has_xform,
	List {Vec3f}* verts,
	List {collision::Triangle}* tris) @local => @pool()
{
	if (pm.verts.len() == 0 || pm.faces.len() == 0) return;

	sz max_face_tris = 0;
	foreach (f : pm.faces)
	{
		if (f.count >= 3 && f.count - 2 > max_face_tris) max_face_tris = f.count - 2;
	}
	if (max_face_tris == 0) return;
	sz[3][] face_tris = alloc::new_array(tmem, sz[3], max_face_tris);

	Vec3d[] xverts = pm.verts.array_view();
	bool flip = false;
	if (has_xform)
	{
		xverts = alloc::new_array(tmem, Vec3d, pm.verts.len());
		foreach (i, v : pm.verts) xverts[i] = xform.mul_point(v);
		flip = xform.det3() < 0.0;
	}

	uint base_v = (uint)verts.len();
	foreach (v : xverts) verts.push(kmath::vec3d_to_f(v));

	for (sz fi = 0; fi < pm.faces.len(); fi++)
	{
		mesh::Face f = pm.faces[fi];
		if (f.count < 3) continue;
		uint[] loop = pm.face_indices(fi);
		sz n_tris = mesh::triangulate_face_corners(xverts, loop, { 0, 0, 0 }, face_tris);
		for (sz ti = 0; ti < n_tris; ti++)
		{
			sz[3] t = face_tris[ti];
			if (flip)
			{
				tris.push({
					base_v + loop[t[0]],
					base_v + loop[t[2]],
					base_v + loop[t[1]],
				});
			}
			else
			{
				tris.push({
					base_v + loop[t[0]],
					base_v + loop[t[1]],
					base_v + loop[t[2]],
				});
			}
		}
	}
}

fn void collect_occluder_group(
	mesh::SceneGroup* grp,
	Mat4d parent_xform,
	List {Vec3f}* verts,
	List {collision::Triangle}* tris) @local
{
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	bool has_xform = !cur.is_identity();
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				collect_occluder_polymesh(&c.mesh, cur, has_xform, verts, tris);
			case GROUP:
				if (c.group != null) collect_occluder_group(c.group, cur, verts, tris);
			case INSTANCES:
				// Instanced children are excluded from cross-part occluders: prototypes bake self-AO only.
				break;
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn void collect_occluder_scene(
	mesh::Scene* occluder_scene,
	sz exclude_part_idx,
	List {Vec3f}* verts,
	List {collision::Triangle}* tris) @local
{
	// Skip top-level `occluder_scene.instances` for the same reason as `case INSTANCES:`.
	Mat4d ident = kmath::mat4d_identity();
	foreach (pi, &part : occluder_scene.parts)
	{
		if (part.hidden || pi == exclude_part_idx) continue;
		collect_occluder_polymesh(&part.mesh, ident, false, verts, tris);
	}
	foreach (&grp : occluder_scene.groups)
	{
		if (grp.hidden) continue;
		collect_occluder_group(&grp.group, ident, verts, tris);
	}
}

fn void collect_occluder_mesh(
	mesh::TriMesh* target_tri,
	Vec3f pivot_f,
	mesh::Scene* occluder_scene,
	List {Vec3f}* verts,
	List {collision::Triangle}* tris) @local
{
	if (occluder_scene != null)
	{
		collect_occluder_scene(occluder_scene, -1, verts, tris);
		return;
	}

	if (target_tri == null) return;

	verts.reserve(target_tri.positions.len());
	foreach (p : target_tri.positions) verts.push(p + pivot_f);

	sz tri_count = target_tri.indices.len() / 3;
	tris.reserve(tri_count);
	for (sz ti = 0; ti < tri_count; ti++)
	{
		tris.push({
			target_tri.indices[ti * 3 + 0],
			target_tri.indices[ti * 3 + 1],
			target_tri.indices[ti * 3 + 2],
		});
	}
}

<*
 Build a reusable `TriBVH` occluder from `occluder_scene` (skipping hidden parts),
 or from `fallback_tri` (offset by `pivot`) when `occluder_scene` is null.

 @param [&inout] self : "Occluder container to initialize"
 @param [in] occluder_scene : "Optional scene providing cross-part occluder geometry"
 @param [in] fallback_tri : "Fallback triangle mesh when `occluder_scene` is null"
 @param pivot : "World pivot added to `fallback_tri` positions when `occluder_scene` is null"
 @param [&inout] allocator : "Owner allocator for BVH buffers"
*>
fn void BakeOccluder.init(
	&self,
	mesh::Scene* occluder_scene,
	mesh::TriMesh* fallback_tri = null,
	Vec3f pivot = { 0, 0, 0 },
	Allocator allocator = mem)
{
	*self = {};
	self.allocator = allocator;
	self.verts.init(allocator);
	self.tris.init(allocator);
	collect_occluder_mesh(fallback_tri, pivot, occluder_scene, &self.verts, &self.tris);
	if (self.tris.len() > 0)
	{
		self.bvh = collision::create_tri_bvh(self.verts.entries, self.tris.entries, self.tris.len(), allocator);
	}
}

<*
 Build a `TriBVH` occluder from all visible parts and groups in `occluder_scene` except
 `exclude_part_idx` (pass `-1` to include every visible part).

 @param [&inout] self : "Occluder container to initialize"
 @param [in] occluder_scene : "Optional scene providing cross-part occluder geometry"
 @param exclude_part_idx : "Part index to exclude so low-poly cages do not self-occlude transfer AO"
 @param [&inout] allocator : "Owner allocator for BVH buffers"
*>
fn void BakeOccluder.init_excluding_part(
	&self,
	mesh::Scene* occluder_scene,
	sz exclude_part_idx,
	Allocator allocator = mem)
{
	*self = {};
	self.allocator = allocator;
	self.verts.init(allocator);
	self.tris.init(allocator);
	if (occluder_scene != null)
	{
		collect_occluder_scene(occluder_scene, exclude_part_idx, &self.verts, &self.tris);
	}
	if (self.tris.len() > 0)
	{
		self.bvh = collision::create_tri_bvh(self.verts.entries, self.tris.entries, self.tris.len(), allocator);
	}
}

<*
 Lazily build the tagged `SceneContactField` on `self` for seam baking queries.

 @param [&inout] self : "Occluder container owning the lazy seam field"
 @param [in] occluder_scene : "Optional scene providing tagged cross-part geometry"
 @param [in] fallback_mesh : "Fallback mesh when `occluder_scene` is null"
*>
fn void BakeOccluder.ensure_seam_field(
	&self,
	mesh::Scene* occluder_scene,
	mesh::PolyMesh* fallback_mesh = null)
{
	if (self.has_seam_field) return;
	Allocator a = self.allocator != null ? self.allocator : mem;
	self.allocator = a;
	self.seam_field.init(a);
	self.seam_mesh_ids.init(a);
	if (occluder_scene != null)
	{
		self.seam_field.add_scene(occluder_scene, {}, 0.0, &self.seam_mesh_ids, include_deposits: false);
	}
	else if (fallback_mesh != null)
	{
		int id = self.seam_field.add_polymesh(fallback_mesh, kmath::mat4d_identity());
		self.seam_mesh_ids[(usz)fallback_mesh] = id;
	}
	self.seam_field.build();
	self.has_seam_field = true;
}

<*
 Look up the `mesh_id` assigned to `m` inside `self.seam_field`, checking pointer
 identity first and then falling back to world-space geometry/surface matching for clones.

 @param [&in] self : "Occluder container to query"
 @param [in] m : "Target mesh to locate inside `self.seam_field`"

 @return "Assigned `mesh_id`, or `-1` when absent, ambiguous, or unbuilt"
*>
fn int BakeOccluder.find_seam_mesh_id(&self, mesh::PolyMesh* m)
{
	if (!self.has_seam_field || m == null) return -1;
	if (try id = self.seam_mesh_ids[(usz)m]) return id;
	return self.seam_field.find_matching_mesh_id(m);
}

<*
 Release all geometry buffers and BVH nodes owned by `self`.

 @param [&inout] self : "Occluder container to free"
*>
fn void BakeOccluder.free(&self)
{
	if (self.bvh != null) self.bvh.free();
	if (self.has_seam_field)
	{
		self.seam_field.free();
		self.seam_mesh_ids.free();
	}
	self.verts.free();
	self.tris.free();
	*self = {};
}

fn float texel_rot_angle_seeded(uint x, uint y, ulong seed) @local @inline
{
	ulong key = (((ulong)x << 32) | (ulong)y) ^ seed;
	ulong h = kmath::splitmix64(key);
	float u = (float)(h >> 40) * (1.0f / 16777216.0f);
	return u * (2.0f * (float)math::PI);
}

fn float texel_rot_angle(uint x, uint y) @local @inline
{
	return texel_rot_angle_seeded(x, y, 0x517cc1b727220a95);
}

fn void try_collect_contact_tri(
	collision::TriangleVerts tri,
	Vec3f pos,
	Vec3f n,
	float contact_rad_sq,
	float back_tol,
	collision::TriangleVerts[] out_tris,
	sz* count) @local @inline
{
	if (*count >= out_tris.len) return;
	Vec3f tn = kmath::vec3f_safe_norm((tri[1] - tri[0]).cross(tri[2] - tri[0]));
	if (tn.dot(n) >= -0.3f) return;

	Vec3f closest = tri.closest_point(pos);
	Vec3f diff = closest - pos;
	if (diff.dot(diff) > contact_rad_sq) return;
	// Reject opposing back-walls strictly behind a thin shell.
	if (diff.dot(n) < -back_tol) return;

	out_tris[*count] = tri;
	(*count)++;
}

fn AoResult compute_texel_ao(
	collision::TriBVH* bvh,
	Vec3f pos,
	Vec3f n,
	uint x,
	uint y,
	uint samples,
	float ao_radius,
	float bias,
	collision::TriBVH* extra_bvh = null) @private
{
	Vec3f b1;
	Vec3f b2;
	build_orthonormal_basis_f(n, &b1, &b2);

	// Detect opposing surfaces resting flush against `pos` (within the ray bias slab)
	// so thin ground planes and contacting parts cast true contact shadows.
	float contact_rad = bias * 1.5f;
	float contact_rad_sq = contact_rad * contact_rad;
	float back_tol = math::max(1e-5f, bias * 0.02f);
	collision::Aabb3 probe_box = {
		.min = pos - (Vec3f){ contact_rad, contact_rad, contact_rad },
		.max = pos + (Vec3f){ contact_rad, contact_rad, contact_rad },
	};
	collision::TriangleVerts[MAX_CONTACT_TRIS] contact_tris;
	sz contact_count = 0;

	bvh.@foreach_triangle(probe_box; collision::TriangleVerts tri)
	{
		try_collect_contact_tri(tri, pos, n, contact_rad_sq, back_tol, contact_tris[..], &contact_count);
	};
	if (extra_bvh != null)
	{
		extra_bvh.@foreach_triangle(probe_box; collision::TriangleVerts tri)
		{
			try_collect_contact_tri(tri, pos, n, contact_rad_sq, back_tol, contact_tris[..], &contact_count);
		};
	}

	float rot = texel_rot_angle(x, y);
	Vec3f ray_origin = pos + n * bias;
	float min_hit = bias * 0.5f;
	float d_back = math::max(1e-4f, bias * 0.25f);
	float contact_radius = math::max(bias * 4.0f, ao_radius * 0.18f);
	float occ = 0.0f;
	float contact_occ = 0.0f;
	Vec3f bent_sum = { 0, 0, 0 };

	for (uint k = 0; k < samples; k++)
	{
		float u = ((float)k + 0.5f) / (float)samples;
		float r = math::sqrt(u);
		float phi = (float)k * GOLDEN_ANGLE + rot;
		float lx = r * math::cos(phi);
		float ly = r * math::sin(phi);
		float lz = math::sqrt(math::max(0.0f, 1.0f - u));
		Vec3f dir = kmath::vec3f_safe_norm(b1 * lx + b2 * ly + n * lz);

		float best_dist = ao_radius;
		bool hit_any = false;

		if (contact_count > 0)
		{
			collision::Ray c_ray = { .origin = pos - dir * d_back, .direction = dir };
			for (sz ci = 0; ci < contact_count; ci++)
			{
				float ct;
				if (contact_tris[ci].ray_t(c_ray, &ct) && ct >= d_back * 0.25f)
				{
					float d = math::max(0.0f, ct - d_back);
					if (d < best_dist)
					{
						best_dist = d;
						hit_any = true;
					}
				}
			}
		}

		if (!hit_any || best_dist > bias)
		{
			collision::Ray ray = { .origin = ray_origin, .direction = dir };
			collision::HitInfo hit = bvh.ray_intersects(ray);
			if (hit.collided && hit.depth > min_hit && hit.depth < best_dist)
			{
				best_dist = hit.depth;
				hit_any = true;
			}
			if (extra_bvh != null)
			{
				collision::HitInfo e_hit = extra_bvh.ray_intersects(ray);
				if (e_hit.collided && e_hit.depth > min_hit && e_hit.depth < best_dist)
				{
					best_dist = e_hit.depth;
					hit_any = true;
				}
			}
		}

		if (hit_any && best_dist < ao_radius)
		{
			float atten = 1.0f - best_dist / ao_radius;
			occ += atten * math::sqrt(atten);
		}
		else
		{
			bent_sum += dir;
		}

		if (hit_any && best_dist < contact_radius)
		{
			float c_atten = 1.0f - best_dist / contact_radius;
			contact_occ += c_atten * c_atten;
		}
	}

	Vec3f bent_n = bent_sum.dot(bent_sum) > 1e-6f ? kmath::vec3f_safe_norm(bent_sum) : n;
	return {
		.ao = math::clamp(1.0f - occ / (float)samples, 0.0f, 1.0f),
		.contact_ao = math::clamp(1.0f - contact_occ / (float)samples, 0.0f, 1.0f),
		.bent_normal = bent_n,
	};
}

fn float compute_texel_thickness(
	collision::TriBVH* bvh,
	Vec3f pos,
	Vec3f n,
	uint x,
	uint y,
	uint samples,
	float radius,
	float bias) @local
{
	Vec3f inv_n = -n;
	Vec3f b1;
	Vec3f b2;
	build_orthonormal_basis_f(inv_n, &b1, &b2);

	// Use a distinct seed so inverted-hemisphere directions stay decorrelated from AO.
	float rot = texel_rot_angle_seeded(x, y, 0x9e3779b97f4a7c15);
	Vec3f origin = pos - n * bias;
	float inv_radius = 1.0f / radius;
	float sum = 0.0f;

	for (uint k = 0; k < samples; k++)
	{
		float u = ((float)k + 0.5f) / (float)samples;
		float r = math::sqrt(u);
		float phi = (float)k * GOLDEN_ANGLE + rot;
		float lx = r * math::cos(phi);
		float ly = r * math::sin(phi);
		float lz = math::sqrt(math::max(0.0f, 1.0f - u));
		Vec3f dir = kmath::vec3f_safe_norm(b1 * lx + b2 * ly + inv_n * lz);

		collision::Ray ray = { .origin = origin, .direction = dir };
		collision::HitInfo hit = bvh.ray_intersects(ray);
		if (hit.collided && hit.depth < radius)
		{
			sum += math::clamp(hit.depth * inv_radius, 0.0f, 1.0f);
		}
		else
		{
			sum += 1.0f;
		}
	}

	return math::clamp(sum / (float)samples, 0.0f, 1.0f);
}

fn void bake_scanline_band(BakeWorkerCtx* ctx) @local
{
	BakedMaps* maps = ctx.maps;
	uint res = maps.width;

	for (uint y = ctx.y_start; y < ctx.y_end; y++)
	{
		sz row = (sz)y * (sz)res;
		for (uint x = 0; x < res; x++)
		{
			sz idx = row + (sz)x;
			if (!maps.valid[idx]) continue;

			Vec3f pos = maps.position[idx];
			Vec3f n = maps.normal[idx];

			float ao = 1.0f;
			float contact_ao = 1.0f;
			Vec3f bent_n = n;
			if (ctx.bvh != null && ctx.ao_samples > 0)
			{
				AoResult ao_res = compute_texel_ao(
					ctx.bvh, pos, n, x, y, ctx.ao_samples, ctx.ao_radius, ctx.ao_bias);
				ao = ao_res.ao;
				contact_ao = ao_res.contact_ao;
				bent_n = ao_res.bent_normal;
			}
			maps.ao[idx] = ao;
			maps.contact_ao[idx] = contact_ao;
			maps.bent_normal[idx] = bent_n;

			if (ctx.bake_thickness && ctx.bvh != null)
			{
				uint thick_samples = ctx.ao_samples > 0 ? ctx.ao_samples : DEFAULT_THICKNESS_SAMPLES;
				maps.thickness[idx] = compute_texel_thickness(
					ctx.bvh, pos, n, x, y, thick_samples, ctx.thickness_radius, ctx.ao_bias);
			}

			if (ctx.bake_seams && ctx.seam_field != null)
			{
				int self_id = (ctx.texel_seam_ids.len > 0 && idx < ctx.texel_seam_ids.len)
					? ctx.texel_seam_ids[idx]
					: ctx.seam_self_id;
				Vec3d wp = { (double)pos.x, (double)pos.y, (double)pos.z };
				Vec3d wn = { (double)n.x, (double)n.y, (double)n.z };
				mesh::SeamContactHit hit = ctx.seam_field.nearest_other(wp, self_id, "", (double)ctx.seam_radius);
				maps.seam_dist[idx] = hit.hit ? (float)hit.dist : ctx.seam_radius;
				maps.seam_dot[idx] = hit.hit ? (float)math::clamp(wn.dot(hit.normal), -1.0, 1.0) : 0.0f;
				mesh::SeamContactHit ghit = ctx.seam_field.nearest_ground(wp, self_id, (double)ctx.seam_radius);
				maps.ground_dist[idx] = ghit.hit ? (float)ghit.dist : ctx.seam_radius;
				maps.sky_exposure[idx] = (float)ctx.seam_field.sky_exposure(
					wp, wn, -1, 16, math::max(10.0, (double)ctx.seam_radius * 4.0));
			}

			float sharp_convex = ctx.convex_edges.eval_proximity(pos, n);
			float concave = ctx.concave_edges.eval_proximity(pos, n);
			blend_texel_curvature_and_cavity(maps, idx, maps.curvature[idx], sharp_convex, concave, ao);
		}
	}
}

fn void bake_worker_run(void* arg) @local => bake_scanline_band((BakeWorkerCtx*)arg);

fn bool dilate_uv_texel(
	BakedMaps* maps,
	bool[] cur_valid,
	uint x,
	uint y,
	bool has_thickness,
	bool has_seams,
	bool has_src_uv,
	bool has_src_tan) @local
{
	uint w = maps.width;
	uint h = maps.height;
	int y0 = y > 0 ? (int)y - 1 : 0;
	int y1 = y + 1 < h ? (int)y + 1 : (int)h - 1;
	int x0 = x > 0 ? (int)x - 1 : 0;
	int x1 = x + 1 < w ? (int)x + 1 : (int)w - 1;

	Vec3f pos_sum = { 0, 0, 0 };
	Vec3f norm_sum = { 0, 0, 0 };
	Vec3f bent_sum = { 0, 0, 0 };
	Vec3f tan_sum = { 0, 0, 0 };
	float tan_w_sum = 0.0f;
	Vec2f src_uv_sum = { 0, 0 };
	Vec3f src_tan_sum = { 0, 0, 0 };
	float src_tan_w_sum = 0.0f;
	Vec3f bbox_sum = { 0, 0, 0 };
	float ao_sum = 0.0f;
	float contact_ao_sum = 0.0f;
	float thick_sum = 0.0f;
	float seam_dist_sum = 0.0f;
	float seam_dot_sum = 0.0f;
	float ground_dist_sum = 0.0f;
	float sky_exp_sum = 0.0f;
	float wear_sum = 0.0f;
	float cav_sum = 0.0f;
	float curv_sum = 0.0f;
	Vec3f fallback_n = { 0, 1, 0 };
	Vec3f fallback_bent = { 0, 1, 0 };
	uint fallback_mat = 0;
	bool has_ortho_mat = false;
	int n_count = 0;

	for (int ny = y0; ny <= y1; ny++)
	{
		sz nrow = (sz)ny * (sz)w;
		for (int nx = x0; nx <= x1; nx++)
		{
			sz n_idx = nrow + (sz)nx;
			if (!cur_valid[n_idx]) continue;
			bool is_ortho = (nx == (int)x || ny == (int)y);
			if (n_count == 0)
			{
				fallback_n = maps.normal[n_idx];
				fallback_bent = maps.bent_normal[n_idx];
				fallback_mat = maps.mat_id[n_idx];
				has_ortho_mat = is_ortho;
			}
			else if (is_ortho && !has_ortho_mat)
			{
				fallback_mat = maps.mat_id[n_idx];
				has_ortho_mat = true;
			}

			pos_sum += maps.position[n_idx];
			norm_sum += maps.normal[n_idx];
			bent_sum += maps.bent_normal[n_idx];
			Vec4f nt = maps.tangent[n_idx];
			tan_sum += (Vec3f){ nt.x, nt.y, nt.z };
			tan_w_sum += nt.w;
			if (has_src_uv) src_uv_sum += maps.src_uv[n_idx];
			if (has_src_tan)
			{
				Vec4f st = maps.src_tangent[n_idx];
				src_tan_sum += (Vec3f){ st.x, st.y, st.z };
				src_tan_w_sum += st.w;
			}
			bbox_sum += maps.bbox_norm[n_idx];
			ao_sum += maps.ao[n_idx];
			contact_ao_sum += maps.contact_ao[n_idx];
			if (has_thickness) thick_sum += maps.thickness[n_idx];
			if (has_seams)
			{
				seam_dist_sum += maps.seam_dist[n_idx];
				seam_dot_sum += maps.seam_dot[n_idx];
				ground_dist_sum += maps.ground_dist[n_idx];
				sky_exp_sum += maps.sky_exposure[n_idx];
			}
			wear_sum += maps.edge_wear[n_idx];
			cav_sum += maps.cavity[n_idx];
			curv_sum += maps.curvature[n_idx];
			n_count++;
		}
	}

	if (n_count == 0) return false;

	sz idx = (sz)y * (sz)w + (sz)x;
	float inv = 1.0f / (float)n_count;
	maps.position[idx] = pos_sum * inv;

	Vec3f n = kmath::vec3f_safe_norm(norm_sum);
	if (n.dot(n) < 0.5f) n = fallback_n;
	maps.normal[idx] = n;

	Vec3f bn = kmath::vec3f_safe_norm(bent_sum);
	if (bn.dot(bn) < 0.5f) bn = fallback_bent;
	maps.bent_normal[idx] = bn;

	Vec3f t_ortho = kmath::vec3f_safe_norm(tan_sum - n * n.dot(tan_sum));
	maps.tangent[idx] = t_ortho.dot(t_ortho) > 0.5f
		? (Vec4f){ t_ortho.x, t_ortho.y, t_ortho.z, tan_w_sum < 0.0f ? -1.0f : 1.0f }
		: kmath::fallback_tangent_f(n);

	maps.bbox_norm[idx] = bbox_sum * inv;
	maps.ao[idx] = ao_sum * inv;
	maps.contact_ao[idx] = contact_ao_sum * inv;
	if (has_thickness) maps.thickness[idx] = thick_sum * inv;
	if (has_seams)
	{
		maps.seam_dist[idx] = seam_dist_sum * inv;
		maps.seam_dot[idx] = seam_dot_sum * inv;
		maps.ground_dist[idx] = ground_dist_sum * inv;
		maps.sky_exposure[idx] = sky_exp_sum * inv;
	}
	maps.edge_wear[idx] = wear_sum * inv;
	maps.cavity[idx] = cav_sum * inv;
	maps.curvature[idx] = curv_sum * inv;
	if (has_src_uv) maps.src_uv[idx] = src_uv_sum * inv;
	if (has_src_tan)
	{
		Vec3f st_ortho = kmath::vec3f_safe_norm(src_tan_sum - n * n.dot(src_tan_sum));
		maps.src_tangent[idx] = st_ortho.dot(st_ortho) > 0.5f
			? (Vec4f){ st_ortho.x, st_ortho.y, st_ortho.z, src_tan_w_sum < 0.0f ? -1.0f : 1.0f }
			: kmath::fallback_tangent_f(n);
	}
	maps.mat_id[idx] = fallback_mat;
	maps.valid[idx] = true;
	return true;
}

fn void dilate_uv_gutters(BakedMaps* maps, uint passes, Allocator allocator) @private
{
	if (passes == 0) return;

	uint w = maps.width;
	uint h = maps.height;
	sz count = (sz)w * (sz)h;
	bool has_thickness = maps.has_thickness;
	bool has_seams = maps.has_seams && maps.seam_dist.len >= count;
	bool has_src_uv = maps.src_uv.len >= count;
	bool has_src_tan = maps.src_tangent.len >= count;
	bool[] cur_valid = alloc::new_array(allocator, bool, count);
	defer alloc::free(allocator, cur_valid);

	for (uint pass = 0; pass < passes; pass++)
	{
		cur_valid[..] = maps.valid[:count];
		bool any_filled = false;

		for (uint y = 0; y < h; y++)
		{
			sz row = (sz)y * (sz)w;
			for (uint x = 0; x < w; x++)
			{
				if (cur_valid[row + (sz)x]) continue;
				if (dilate_uv_texel(maps, cur_valid, x, y, has_thickness, has_seams, has_src_uv, has_src_tan))
				{
					any_filled = true;
				}
			}
		}

		if (!any_filled) break;
	}
}

fn void? validate_bake_inputs(mesh::TriMesh* target_tri, BakeOptions opts) @private
{
	if (!math::is_finite(opts.ao_radius)
		|| !math::is_finite(opts.thickness_radius)
		|| !math::is_finite(opts.seam_radius)
		|| !math::is_finite(opts.sharp_angle_deg)
		|| !math::is_finite(opts.edge_width))
	{
		return BAKE_INVALID_ARGS~;
	}

	sz pos_count = target_tri.positions.len();
	sz idx_count = target_tri.indices.len();
	if (pos_count == 0 || idx_count < 3 || (idx_count % 3) != 0) return BAKE_INVALID_ARGS~;
	if (target_tri.normals.len() != pos_count) return BAKE_INVALID_ARGS~;
	if (target_tri.tangents.len() != 0 && target_tri.tangents.len() != pos_count) return BAKE_INVALID_ARGS~;
	if (target_tri.tri_materials.len() != 0 && target_tri.tri_materials.len() != idx_count / 3) return BAKE_INVALID_ARGS~;
	if (target_tri.uvs.len() != pos_count) return BAKE_NO_UVS~;

	foreach (vi : target_tri.indices)
	{
		if ((sz)vi >= pos_count) return BAKE_INVALID_ARGS~;
	}
}

<*
 Bake UV-space 3D geometry maps using a pre-built `BakeOccluder` so multi-material
 or multi-part bakes avoid rebuilding the `TriBVH` per layer.

 @param [&in] target_mesh : "Source polygonal mesh (provides sharp feature edges and world pivot)"
 @param [&in] target_tri : "Triangulated target mesh carrying per-vertex UVs"
 @param [in] occluder : "Optional pre-built occluder BVH (null disables ray AO and thickness)"
 @param opts : "Resolution, AO, sharp edge, material filter, dilation, and threading options"
 @param [&inout] allocator : "Owner allocator for the returned `BakedMaps`"
 @param [in] src_uv_tri : "Optional pre-atlas triangulated mesh for source UV and tangent reprojection"

 @return "Owned `BakedMaps`; caller must call `free()`"
 @return? BAKE_INVALID_ARGS, BAKE_NO_UVS
*>
fn BakedMaps? bake_geometry_maps_with_occluder(
	mesh::PolyMesh* target_mesh,
	mesh::TriMesh* target_tri,
	BakeOccluder* occluder,
	BakeOptions opts = {},
	Allocator allocator = mem,
	mesh::TriMesh* src_uv_tri = null,
	int[] tri_seam_ids = {})
{
	validate_bake_inputs(target_tri, opts)!;

	Vec3f pivot_f = kmath::vec3d_to_f(target_mesh.pivot);
	Vec3f bbox_min = target_tri.positions[0] + pivot_f;
	Vec3f bbox_max = bbox_min;
	foreach (p : target_tri.positions)
	{
		Vec3f wp = p + pivot_f;
		bbox_min = math::min(bbox_min, wp);
		bbox_max = math::max(bbox_max, wp);
	}
	Vec3f bbox_size = bbox_max - bbox_min;
	float bbox_diag = math::sqrt(bbox_size.dot(bbox_size));
	float avg_bbox = (bbox_size.x + bbox_size.y + bbox_size.z) / 3.0f;
	if (avg_bbox <= 1e-6f) avg_bbox = 1.0f;

	uint res = resolve_res(opts.res);
	uint ao_samples = resolve_ao_samples(opts);
	float ao_radius = opts.ao_radius > 0.0f ? opts.ao_radius : math::max(0.35f * bbox_diag, 1e-3f);
	float thickness_radius = opts.thickness_radius > 0.0f ? opts.thickness_radius : math::max(0.35f * bbox_diag, 1e-3f);
	float seam_radius = opts.seam_radius > 0.0f ? opts.seam_radius : math::max(0.5f * bbox_diag, 2.0f);
	float ao_bias = math::max(1e-4f, 0.0015f * bbox_diag);
	float sharp_deg = resolve_sharp_deg(opts.sharp_angle_deg);
	float edge_width = opts.edge_width > 0.0f ? opts.edge_width : math::max(0.035f * bbox_diag, 1e-4f);
	bool cap_edge_by_feature = opts.edge_width <= 0.0f;
	uint gutter_px = resolve_gutter(opts);
	uint num_threads = resolve_threads(opts.threads, res);

	BakedMaps maps;
	maps.init(res, res, allocator);
	maps.bbox_size = bbox_size;
	maps.mesh_hash = compute_mesh_bake_hash(target_mesh, opts);

	bool do_seams = opts.bake_seams && occluder != null && occluder.has_seam_field;
	if (do_seams) maps.alloc_seam_maps(seam_radius);
	sz total_tris = target_tri.indices.len() / 3;
	int[] texel_seam_ids = {};
	if (do_seams && tri_seam_ids.len == total_tris && total_tris > 0)
	{
		texel_seam_ids = alloc::new_array(allocator, int, (sz)res * (sz)res);
		foreach (&sid : texel_seam_ids) *sid = -1;
	}
	defer if (texel_seam_ids.len > 0) alloc::free(allocator, texel_seam_ids);

	double total_area_3d = 0.0;
	bool respect_face_smooth = opts.sharp_angle_deg <= 0.0f;
	@pool()
	{
		float curv_sharp_deg = (target_mesh.smooth_shading && target_mesh.smooth_angle_deg > sharp_deg)
			? target_mesh.smooth_angle_deg
			: sharp_deg;
		sz tri_count = target_tri.indices.len() / 3;
		float[] tri_cos_sharp = {};
		if (respect_face_smooth && target_mesh.tri_count() == tri_count && tri_count > 0)
		{
			tri_cos_sharp = alloc::new_array(tmem, float, tri_count);
			sz ti = 0;
			for (sz fi = 0; fi < target_mesh.faces.len(); fi++)
			{
				sz fc = target_mesh.faces[fi].count;
				if (fc < 3) continue;
				float ang = math::max(sharp_deg, target_mesh.face_smooth_angle(fi));
				float c = (float)math::cos(kmath::deg_to_rad((double)ang));
				for (sz k = 0; k < fc - 2; k++)
				{
					tri_cos_sharp[ti++] = c;
				}
			}
		}
		float[] corner_curv = alloc::new_array(tmem, float, target_tri.indices.len());
		compute_corner_curvatures(target_tri, avg_bbox, curv_sharp_deg, corner_curv, tri_cos_sharp);
		total_area_3d = rasterize_uv_attributes(
			target_tri,
			src_uv_tri,
			corner_curv,
			pivot_f,
			bbox_min,
			bbox_size,
			opts.filter_material,
			opts.material_filter,
			&maps,
			tri_seam_ids,
			texel_seam_ids);
	};

	sz valid_texels = 0;
	foreach (v : maps.valid) if (v) valid_texels++;
	float tws = (valid_texels > 0 && total_area_3d > 0.0)
		? (float)math::sqrt(total_area_3d / (double)valid_texels)
		: (avg_bbox / (float)res);
	maps.texel_world_size = math::max(tws, 1e-6f);

	EdgeAccel convex_edges;
	EdgeAccel concave_edges;
	extract_sharp_edge_accels(
		target_mesh, sharp_deg, edge_width, cap_edge_by_feature, &convex_edges, &concave_edges, allocator, respect_face_smooth);
	defer convex_edges.free();
	defer concave_edges.free();

	bool need_bvh = ao_samples > 0 || opts.bake_thickness;
	collision::TriBVH* bvh = (need_bvh && occluder != null) ? occluder.bvh : null;
	bool do_thickness = opts.bake_thickness && bvh != null;
	maps.has_thickness = do_thickness;
	int eff_self_id = opts.has_seam_self_id
		? opts.seam_self_id
		: (occluder != null ? occluder.find_seam_mesh_id(target_mesh) : -1);

	@pool()
	{
		BakeWorkerCtx[] ctxs = alloc::new_array(tmem, BakeWorkerCtx, (sz)num_threads);
		for (uint ti = 0; ti < num_threads; ti++)
		{
			uint y0;
			uint y1;
			compute_band_range(ti, num_threads, res, &y0, &y1);
			ctxs[ti] = {
				.maps = &maps,
				.bvh = bvh,
				.convex_edges = &convex_edges,
				.concave_edges = &concave_edges,
				.y_start = y0,
				.y_end = y1,
				.ao_samples = ao_samples,
				.ao_radius = ao_radius,
				.ao_bias = ao_bias,
				.bake_thickness = do_thickness,
				.thickness_radius = thickness_radius,
				.bake_seams = do_seams,
				.seam_field = do_seams ? &occluder.seam_field : null,
				.seam_self_id = eff_self_id,
				.texel_seam_ids = texel_seam_ids,
				.seam_radius = seam_radius,
			};
		}
		run_worker_bands(ctxs.ptr, BakeWorkerCtx::size, ctxs.len, &bake_worker_run);
	};

	dilate_uv_gutters(&maps, gutter_px, allocator);
	return maps;
}

<*
 Bake UV-space 3D geometry maps (world position, smooth unit normal, bent normal, tangent,
 normalized Y-up bounding-box coordinates, multi-scale signed geometric curvature, cross-part
 `TriBVH` ambient occlusion, optional thickness, optional seam channels, convex edge wear,
 and concave cavity) for `target_mesh`.

 @param [&in] target_mesh : "Source polygonal mesh (provides sharp feature edges and world pivot)"
 @param [&in] target_tri : "Triangulated target mesh carrying per-vertex UVs"
 @param [in] occluder_scene : "Optional scene for cross-part AO, thickness, and seam channels; defaults to `target_tri` when null"
 @param opts : "Resolution, AO, thickness, seams, sharp edge, material filter, dilation, and threading options"
 @param [&inout] allocator : "Owner allocator for the returned `BakedMaps`"

 @return "Owned `BakedMaps`; caller must call `free()`"
 @return? BAKE_INVALID_ARGS, BAKE_NO_UVS
*>
fn BakedMaps? bake_geometry_maps(
	mesh::PolyMesh* target_mesh,
	mesh::TriMesh* target_tri,
	mesh::Scene* occluder_scene = null,
	BakeOptions opts = {},
	Allocator allocator = mem)
{
	validate_bake_inputs(target_tri, opts)!;

	BakeOccluder local_occ;
	bool has_occ = false;
	bool need_bvh = resolve_ao_samples(opts) > 0 || opts.bake_thickness;
	if (need_bvh || opts.bake_seams)
	{
		if (need_bvh)
		{
			Vec3f pivot_f = kmath::vec3d_to_f(target_mesh.pivot);
			local_occ.init(occluder_scene, target_tri, pivot_f, allocator);
		}
		else
		{
			local_occ.allocator = allocator;
			local_occ.verts.init(allocator);
			local_occ.tris.init(allocator);
		}
		has_occ = true;
		if (opts.bake_seams)
		{
			local_occ.ensure_seam_field(occluder_scene, target_mesh);
			if (!opts.has_seam_self_id)
			{
				int sid = local_occ.find_seam_mesh_id(target_mesh);
				if (sid >= 0)
				{
					opts.has_seam_self_id = true;
					opts.seam_self_id = sid;
				}
			}
		}
	}
	defer if (has_occ) local_occ.free();

	return bake_geometry_maps_with_occluder(
		target_mesh, target_tri, has_occ ? &local_occ : null, opts, allocator);
}
