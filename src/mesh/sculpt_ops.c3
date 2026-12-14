<*
 Localized organic sculpt brushes and orthographic 2D depth-image vertex displacement for `PolyMesh`.

 Projection orientation `(pos, dir, up, size, mirror_x)` matches `kiln::tex`'s `decal_proj`
 pixel-for-pixel so albedo decals and 3D depth-map displacement align on the mesh surface.
 All operators preserve watertight 2-manifold topology, materials, shading, UVs, and region tags.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::tex;

<* Returned when sculpt or projection operators receive invalid arguments or decode failures. *>
excuse INVALID_SCULPT_ARGS, SCULPT_IMAGE_ERROR;

<* Maximum linear subdivision passes allowed on localized sculpt brushes. *>
const int MAX_SCULPT_BRUSH_SUBDIVS = 3;

<* Maximum separable Gaussian pre-blur radius in pixels for `DisplaceProjParams.blur_radius`. *>
const int MAX_SCULPT_BLUR_RADIUS = 16;

<* Maximum Taubin smoothing iterations allowed in one `op_sculpt_smooth` call. *>
const int MAX_SCULPT_SMOOTH_ITERS = 64;

<* Displacement direction mode for 2D depth-image vertex projection. *>
enum DisplaceProjMode : char
{
	ALONG_DIR,    // displace along `+normalize(dir)` (outward surface facing direction, matching `decal_proj`)
	ALONG_NORMAL, // displace along smooth area-weighted vertex normal
}

<* Parameters controlling orthographic 2D height-map projection onto `PolyMesh` vertices. *>
struct DisplaceProjParams
{
	Vec3d pos;                 // projection box center on surface in Y-up meters
	Vec3d dir;                 // outward surface facing direction (default `{0, 0, 1}`, matching `decal_proj`)
	Vec3d up;                  // projection up vector (default `{0, 1, 0}`)
	Vec2d size;                // orthographic width and height `(w, h)` in meters (`> 0`)
	double depth;              // metric displacement amplitude in meters (`1.0` -> `+(1 - mid)*depth`, `0.0` -> `-mid*depth`)
	double reach;              // projection slab half-thickness along `dir` in meters (`<= 0` invalid; `0` defaults to `0.20`)
	double mid;                // neutral zero-displacement height level in `[0, 1]` (`0` defaults to `0.5` unless `zero_mid`)
	int blur_radius;           // separable Gaussian pre-blur radius in pixels (`0..16`, `0` defaults to `1` unless `no_blur`)
	double normal_falloff;     // cosine threshold in `[0, 0.95]` (`0` defaults to `0.30` unless `no_normal_falloff`)
	double border_fade;        // fractional UV edge feather width in `[0, 0.5]` (`0` defaults to `0.12` unless `no_border_fade`)
	DisplaceProjMode mode;     // `ALONG_DIR` (`+unit_dir`) or `ALONG_NORMAL` (smooth vertex normal)
	bool mirror_x;             // mirror projection across `X = 0` matching `decal_proj`
	int subdivs;               // optional linear subdivision passes (`0..4`) applied before displacement
	FaceSelector faces;        // optional face filter (`ALL` default; non-`ALL` feathers smoothly across boundaries)
	bool zero_mid;             // set true to use literal `mid = 0.0` instead of default `0.5`
	bool no_blur;              // set true to disable pre-blur (`blur_radius = 0`) instead of default `1`
	bool no_normal_falloff;    // set true to use literal `normal_falloff = 0.0` instead of default `0.30`
	bool no_border_fade;       // set true to disable UV border feathering (`border_fade = 0.0`) instead of default `0.12`
}

<* Default projection parameters (`dir = +Z`, `up = +Y`, `reach = 0.20`, `mid = 0.5`, `blur_radius = 1`). *>
const DisplaceProjParams DEFAULT_DISPLACE_PROJ_PARAMS = {
	.pos = { 0.0, 0.0, 0.0 },
	.dir = { 0.0, 0.0, 1.0 },
	.up = { 0.0, 1.0, 0.0 },
	.size = { 0.2, 0.2 },
	.depth = 0.02,
	.reach = 0.20,
	.mid = 0.5,
	.blur_radius = 1,
	.normal_falloff = 0.30,
	.border_fade = 0.12,
	.mode = ALONG_DIR,
	.mirror_x = false,
	.subdivs = 0,
	.faces = { .kind = ALL },
};

<*
 Return `DisplaceProjParams` pre-populated with default projection settings (`dir = +Z`, `up = +Y`,
 `reach = 0.20`, `mid = 0.5`, `blur_radius = 1`, `normal_falloff = 0.30`, `border_fade = 0.12`).

 @return "Default projection parameters"
*>
fn DisplaceProjParams default_displace_proj_params() => DEFAULT_DISPLACE_PROJ_PARAMS;

<*
 Radial falloff profile for `op_sculpt_brush`.

 Every profile is `1` at the brush center and reaches `0` at `radius`.
*>
enum SculptFalloff : char
{
	<* C1 smooth `(1 - t^2)^2` profile matching the existing grab/inflate/crease/smooth brushes. *>
	SMOOTH,
	<* Linear `1 - t` cone. *>
	LINEAR,
	<* Concentrated `(1 - t)^2` profile for narrower marks. *>
	SHARP,
	<* Spherical `sqrt(1 - t^2)` hemisphere profile. *>
	SPHERICAL,
}

<*
 Sculpt brush operation kind for `op_sculpt_brush` and `op_sculpt_stroke`.
*>
enum SculptBrushKind : char
{
	<* Fit the local average plane and move vertices to an outward-offset clay-strip plane (`amount` is the offset in meters). *>
	CLAY,
	<* Move vertices toward the local average plane by at most `amount` meters. *>
	FLATTEN,
	<* Pull vertices tangentially toward the axis or curve centerline (`amount` caps the pull in meters). *>
	PINCH,
	<* Displace along area-weighted vertex normals by `amount` meters, oriented by `dir` when given. *>
	DRAW,
	<* Move only vertices above the local average plane toward it, by at most `amount` meters. *>
	SCRAPE,
	<* Carve an inward groove (`amount > 0`) or raise a sharp ridge (`amount < 0`) with inward tangential pinch. *>
	CREASE,
}

<*
 Parameters for `op_sculpt_brush`.
*>
struct SculptBrushParams
{
	<* Brush operation kind (`CLAY` when zero-initialized). *>
	SculptBrushKind kind;
	<* Brush center in Y-up meters. *>
	Vec3d at;
	<*
	 Optional direction reference in Y-up space.
	 `CLAY`/`FLATTEN`/`SCRAPE` orient the fitted plane normal toward `dir` when non-zero; reversing `dir`
	 carves `CLAY` inward and scrapes the opposite side for `SCRAPE`. `DRAW` uses `dir` as the outward
	 normal reference, so a `dir` opposite the fitted local normal reverses displacement into a recess.
	 `PINCH` uses `dir` as the pinch axis when non-zero. Zero derives orientation from mesh winding and
	 the local surface normal.
	*>
	Vec3d dir;
	<* Brush influence radius in meters (`> 0`). *>
	double radius;
	<* Positive per-stroke amplitude in meters; the per-kind meaning is documented on `SculptBrushKind`. *>
	double amount;
	<* Radial falloff profile (`SMOOTH` when zero-initialized). *>
	SculptFalloff falloff;
	<* Optional face filter (`ALL` default; non-`ALL` feathers smoothly across boundaries). *>
	FaceSelector faces;
	<* Mirror the brush symmetrically across `X = 0`. *>
	bool mirror_x;
	<* Optional linear subdivision passes applied before sculpting (`0..3`). *>
	int subdivs;
}

<* Default brush parameters (`CLAY` at the origin, `radius = 0.1`, `amount = 0.01`, `SMOOTH` falloff). *>
const SculptBrushParams DEFAULT_SCULPT_BRUSH_PARAMS = {
	.kind = CLAY,
	.at = { 0.0, 0.0, 0.0 },
	.dir = { 0.0, 0.0, 0.0 },
	.radius = 0.1,
	.amount = 0.01,
	.falloff = SMOOTH,
	.faces = { .kind = ALL },
	.mirror_x = false,
	.subdivs = 0,
};

<*
 Return `SculptBrushParams` pre-populated with default brush settings.

 @return "Default brush parameters"
*>
fn SculptBrushParams default_sculpt_brush_params() => DEFAULT_SCULPT_BRUSH_PARAMS;

<* Maximum post-stroke Taubin polish passes permitted by `op_sculpt_stroke`. *>
const int MAX_SCULPT_STROKE_SMOOTH_POST = 8;

<* Maximum spline sampling segments generated for `op_sculpt_stroke`. *>
const int MAX_SCULPT_STROKE_SAMPLES = 4096;

<*
 Parameters for continuous 3D polyline/spline sculpt strokes (`op_sculpt_stroke`).
*>
struct SculptStrokeParams
{
	<* Stroke brush behavior (`CLAY`, `FLATTEN`, `PINCH`, `DRAW`, `SCRAPE`, or `CREASE`). *>
	SculptBrushKind kind;
	<* Displacement or pull amplitude in meters (signed allowed for `DRAW`, `CLAY`, `CREASE`; `>= 0` for `FLATTEN`, `PINCH`, `SCRAPE`). *>
	double amount;
	<* Brush influence radius in meters (`> 0`). *>
	double radius;
	<* Endpoint fade fraction in `[0, 0.5]` for smooth C1 start/end tapering (default `0.20`). *>
	double taper;
	<* Curve sampling spacing in meters (`<= 0` defaults to `0.25 * radius`). *>
	double spacing;
	<* Radial falloff profile (`SMOOTH` default). *>
	SculptFalloff falloff;
	<* Mirror stroke symmetrically across `X = 0`. *>
	bool mirror_x;
	<* When true and `points.len >= 3`, evaluate centripetal Catmull-Rom spline instead of linear segments. *>
	bool smooth_curve;
	<* Optional local Taubin polish passes over touched vertices (`0..8`, default `0`). *>
	int smooth_post;
	<* Optional face mask (`ALL` default; non-`ALL` feathers smoothly across boundaries). *>
	FaceSelector faces;
}

<* Default continuous stroke parameters (`DRAW`, `amount = 0.01`, `radius = 0.05`, `taper = 0.20`, `smooth_curve = true`). *>
const SculptStrokeParams DEFAULT_SCULPT_STROKE_PARAMS = {
	.kind = DRAW,
	.amount = 0.01,
	.radius = 0.05,
	.taper = 0.20,
	.spacing = 0.0,
	.falloff = SMOOTH,
	.mirror_x = false,
	.smooth_curve = true,
	.smooth_post = 0,
	.faces = { .kind = ALL },
};

<*
 Return `SculptStrokeParams` pre-populated with default stroke settings.

 @return "Default stroke parameters"
*>
fn SculptStrokeParams default_sculpt_stroke_params() => DEFAULT_SCULPT_STROKE_PARAMS;

<*
 Region-masked global/local mesh filter kind for `op_mesh_filter`.
*>
enum MeshFilterKind : char
{
	<* Volume-preserving Taubin (`lambda / mu`) surface smooth. *>
	SMOOTH,
	<* Tangential Laplacian relaxation that evens vertex spacing without shrinking curvature. *>
	RELAX,
	<* Smooth offset along area-weighted vertex normals by total `strength * w[v]` meters. *>
	INFLATE,
	<* Clamped Taubin-baseline unsharp mask accentuating surface ridges and grooves along normals. *>
	SHARPEN,
	<* Pulls masked vertices along local average normals toward their 1-ring neighbor average plane. *>
	FLATTEN,
}

<*
 Parameters for region-masked mesh filters (`op_mesh_filter`).
*>
struct MeshFilterParams
{
	<* Filter operation kind (`SMOOTH` when zero-initialized). *>
	MeshFilterKind kind;
	<* Filter strength (`[0, 1]` for `SMOOTH`/`RELAX`/`SHARPEN`/`FLATTEN`; signed meters for `INFLATE`; default `0.35`). *>
	double strength;
	<* Filter iteration count in `1..64` (default `3`). *>
	int iters;
	<* Face selector mask (`ALL` default). *>
	FaceSelector faces;
	<* Metric surface-distance feather width in meters across `faces` boundary (`>= 0`, `0` = hard mask, default `0.02`). *>
	double feather;
	<* Mirror face selection across `X = 0` and enforce bilateral X symmetry. *>
	bool mirror_x;
}

<* Default mesh filter parameters (`SMOOTH`, `strength = 0.35`, `iters = 3`, `feather = 0.02`). *>
const MeshFilterParams DEFAULT_MESH_FILTER_PARAMS = {
	.kind = SMOOTH,
	.strength = 0.35,
	.iters = 3,
	.faces = { .kind = ALL },
	.feather = 0.02,
	.mirror_x = false,
};

<*
 Return `MeshFilterParams` pre-populated with default filter settings.

 @return "Default mesh filter parameters"
*>
fn MeshFilterParams default_mesh_filter_params() => DEFAULT_MESH_FILTER_PARAMS;

struct SculptProjBasis @local
{
	Vec3d dir;
	Vec3d right;
	Vec3d ortho_up;
	double reach;
	double mid;
	int blur_radius;
	double normal_falloff;
	double border_fade;
}

fn ulong sculpt_edge_key(uint a, uint b) @local @inline
{
	uint lo = a < b ? a : b;
	uint hi = a < b ? b : a;
	return ((ulong)lo << 32) | (ulong)hi;
}

fn double smoothstep_d(double edge0, double edge1, double x) @local @inline
{
	double denom = edge1 - edge0;
	if (math::abs(denom) < 1e-12) return x >= edge1 ? 1.0 : 0.0;
	double t = math::clamp((x - edge0) / denom, 0.0, 1.0);
	return t * t * (3.0 - 2.0 * t);
}

fn double brush_falloff(double dist, double radius) @local @inline
{
	if (dist >= radius) return 0.0;
	double t = dist / radius;
	double u = 1.0 - t * t;
	return u * u;
}

// Smooth C^1 union in [0, 1] avoids double-counting overlap ridges along X = 0.
fn double combine_mirror_weights(double wr, double wl) @local @inline
{
	return wr + wl - wr * wl;
}

// Normalized radial profile in `[0, 1]`; zero at or beyond `radius`.
fn double falloff_weight(SculptFalloff falloff, double dist, double radius) @local @inline
{
	if (dist <= 0.0) return 1.0;
	if (dist >= radius) return 0.0;
	double t = dist / radius;
	switch (falloff)
	{
		case SMOOTH:
		{
			double u = 1.0 - t * t;
			return u * u;
		}
		case LINEAR:
			return 1.0 - t;
		case SHARP:
		{
			double u = 1.0 - t;
			return u * u;
		}
		case SPHERICAL:
			return math::sqrt(math::max(1.0 - t * t, 0.0));
	}
}

fn bool sculpt_falloff_is_valid(SculptFalloff falloff) @local @inline
{
	int ord = (int)falloff.ordinal;
	return ord >= 0 && ord < (int)SculptFalloff::len;
}

fn bool sculpt_brush_params_valid(SculptBrushParams p) @local @inline
{
	int kind_ord = (int)p.kind.ordinal;
	return kmath::is_finite_vec3d(p.at)
		&& kmath::is_finite_vec3d(p.dir)
		&& math::is_finite(p.radius)
		&& p.radius > 0.0
		&& math::is_finite(p.amount)
		&& p.amount > 0.0
		&& sculpt_falloff_is_valid(p.falloff)
		&& kind_ord >= 0
		&& kind_ord < (int)SculptBrushKind::len
		&& p.subdivs >= 0
		&& p.subdivs <= MAX_SCULPT_BRUSH_SUBDIVS;
}

// Weighted local plane fit over vertices strictly inside `radius`; normal may be zero for symmetric closed neighborhoods.
fn bool sculpt_fit_local_plane(
	PolyMesh* m,
	Vec3d at,
	double radius,
	SculptFalloff falloff,
	double[] face_w,
	Vec3d[] vnormals,
	Vec3d* out_center,
	Vec3d* out_normal) @local
{
	double sum_w = 0.0;
	Vec3d center = { 0.0, 0.0, 0.0 };
	Vec3d normal = { 0.0, 0.0, 0.0 };
	double radius_sq = radius * radius;
	foreach (vi, p : m.verts)
	{
		double fw = face_w[vi];
		if (fw <= 0.0) continue;
		Vec3d rel = p - at;
		double dist_sq = rel.dot(rel);
		if (dist_sq >= radius_sq) continue;
		double w = falloff_weight(falloff, math::sqrt(dist_sq), radius) * fw;
		if (w <= 0.0) continue;
		sum_w += w;
		center += p * w;
		normal += vnormals[vi] * w;
	}
	if (sum_w <= 0.0) return false;
	*out_center = center / sum_w;
	*out_normal = kmath::vec3d_safe_norm(normal);
	return true;
}

// Full-weight displacement for one brush instance; radial falloff and face weights are applied by the caller.
fn Vec3d sculpt_brush_vector(
	SculptBrushKind kind,
	Vec3d p,
	Vec3d at,
	Vec3d plane_center,
	Vec3d plane_normal,
	Vec3d vertex_normal,
	double amount,
	double draw_sign) @local
{
	switch (kind)
	{
		case CLAY:
		{
			double h = (p - plane_center).dot(plane_normal);
			return plane_normal * (amount - h);
		}
		case FLATTEN:
		{
			double h = (p - plane_center).dot(plane_normal);
			return plane_normal * (-math::clamp(h, -amount, amount));
		}
		case PINCH:
		{
			Vec3d rel = p - at;
			Vec3d radial = rel - plane_normal * rel.dot(plane_normal);
			double dist = math::sqrt(radial.dot(radial));
			if (dist <= 1e-12) return { 0.0, 0.0, 0.0 };
			// Cap contraction at 75% so neighboring vertices never collapse onto the axis.
			double step = math::min(dist * 0.75, amount);
			return radial * (-(step / dist));
		}
		case DRAW:
			return vertex_normal * (amount * draw_sign);
		case SCRAPE:
		{
			double h = (p - plane_center).dot(plane_normal);
			if (h <= 0.0) return { 0.0, 0.0, 0.0 };
			return plane_normal * (-math::min(h, amount));
		}
		case CREASE:
		{
			Vec3d rel = p - at;
			Vec3d radial = rel - plane_normal * rel.dot(plane_normal);
			double dist = math::sqrt(radial.dot(radial));
			Vec3d normal_disp = vertex_normal * (-amount * draw_sign);
			if (dist <= 1e-12) return normal_disp;
			double step = math::min(dist * 0.65, math::abs(amount) * 0.65);
			return normal_disp + radial * (-(step / dist));
		}
	}
}

// Linear midpoint + face-centroid quad pass preserving materials, shading, UVs, collider, extras, and region tags.
fn PolyMesh sculpt_subdivide_once(PolyMesh* src, Allocator allocator) @local => @pool()
{
	PolyMesh out;
	out.init(allocator);
	out.smooth_shading = src.smooth_shading;
	out.smooth_angle_deg = src.smooth_angle_deg;
	out.pivot = src.pivot;
	out.collider = src.collider;
	out.extras.merge_from(&src.extras);
	out.copy_regions_from(src);

	if (src.verts.len() == 0 || src.faces.len() == 0) return out;

	bool has_uv = src.uvs.len() == src.face_verts.len() && src.uvs.len() > 0;

	sz next_faces = 0;
	foreach (f : src.faces)
	{
		if (f.count >= 3) next_faces += f.count;
	}

	out.verts.reserve(src.verts.len() + src.faces.len() + next_faces / 2 + 16);
	out.faces.reserve(next_faces);
	out.face_verts.reserve(next_faces * 4);
	if (has_uv) out.uvs.reserve(next_faces * 4);

	out.verts.push_all(src.verts.array_view());

	HashMap {ulong, uint} edge_mid;
	edge_mid.tinit(next_faces + 16);

	List {uint} mids;
	mids.tinit(16);
	List {Vec2f} uv_mids;
	uv_mids.tinit(16);

	foreach (f : src.faces)
	{
		if (f.count < 3) continue;

		mids.clear();
		if (has_uv) uv_mids.clear();

		Vec3d centroid = { 0, 0, 0 };
		Vec2f uv_center = { 0, 0 };

		for (sz i = 0; i < f.count; i++)
		{
			uint va = src.face_verts[f.start + i];
			uint vb = src.face_verts[f.start + (i + 1) % f.count];
			centroid += src.verts[va];

			ulong key = sculpt_edge_key(va, vb);
			uint mid_idx;
			if (try cached = edge_mid[key])
			{
				mid_idx = cached;
			}
			else
			{
				mid_idx = out.add_vert((src.verts[va] + src.verts[vb]) * 0.5);
				edge_mid[key] = mid_idx;
			}
			mids.push(mid_idx);

			if (has_uv)
			{
				Vec2f ua = src.uvs[f.start + i];
				Vec2f ub = src.uvs[f.start + (i + 1) % f.count];
				uv_center += ua;
				uv_mids.push((ua + ub) * 0.5f);
			}
		}

		uint center_vi = out.add_vert(centroid / (double)f.count);
		if (has_uv) uv_center /= (float)f.count;

		for (sz i = 0; i < f.count; i++)
		{
			sz prev = (i + f.count - 1) % f.count;
			uint vi = src.face_verts[f.start + i];
			sz start = out.face_verts.len();

			out.face_verts.push(vi);
			out.face_verts.push(mids[i]);
			out.face_verts.push(center_vi);
			out.face_verts.push(mids[prev]);

			if (has_uv)
			{
				out.uvs.push(src.uvs[f.start + i]);
				out.uvs.push(uv_mids[i]);
				out.uvs.push(uv_center);
				out.uvs.push(uv_mids[prev]);
			}

			out.faces.push({
				.start = start,
				.count = 4,
				.material = f.material,
				.smooth_mode = f.smooth_mode,
				.smooth_angle_deg = f.smooth_angle_deg,
				.uv_weight = f.uv_weight,
				.region_id = f.region_id,
			});
		}
	}

	if (src.edge_creases.len() > 0)
	{
		sz src_nv = src.verts.len();
		src.edge_creases.@each_entry(; entry)
		{
			uint a = (uint)(entry.key >> 32);
			uint b = (uint)entry.key;
			double w = entry.value;
			if (w > 0.0 && a != b && a < src_nv && b < src_nv)
			{
				if (try mid = edge_mid[sculpt_edge_key(a, b)])
				{
					out.set_edge_crease(a, mid, w);
					out.set_edge_crease(mid, b, w);
				}
				else
				{
					out.set_edge_crease(a, b, w);
				}
			}
		};
	}

	return out;
}

fn PolyMesh? sculpt_prepare_mesh(PolyMesh* src, int subdivs, int max_subdivs, Allocator allocator) @local
{
	if (subdivs < 0 || subdivs > max_subdivs) return INVALID_SCULPT_ARGS~;
	if (subdivs == 0 || src.verts.len() == 0 || src.faces.len() == 0) return src.clone(allocator);

	sz est_faces = 0;
	foreach (f : src.faces)
	{
		if (f.count < 3) continue;
		if (est_faces > MAX_DEFORM_FACES - f.count) return INVALID_SCULPT_ARGS~;
		est_faces += f.count;
	}
	for (int s = 1; s < subdivs; s++)
	{
		if (est_faces > MAX_DEFORM_FACES / 4) return INVALID_SCULPT_ARGS~;
		est_faces *= 4;
	}

	PolyMesh cur = sculpt_subdivide_once(src, allocator);
	for (int s = 1; s < subdivs; s++)
	{
		PolyMesh next = sculpt_subdivide_once(&cur, allocator);
		cur.free();
		cur = next;
	}
	return cur;
}

// Accumulate Newell polygon area vectors per face to produce area-weighted unit vertex normals from `verts`.
fn void compute_smooth_vertex_normals_from(PolyMesh* m, Vec3d[] verts, Vec3d[] out_normals) @local
{
	foreach (&n : out_normals) *n = { 0.0, 0.0, 0.0 };

	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len < 3) continue;

		Vec3d area_vec = { 0.0, 0.0, 0.0 };
		for (sz i = 0; i < loop.len; i++)
		{
			Vec3d a = verts[loop[i]];
			Vec3d b = verts[loop[(i + 1) % loop.len]];
			area_vec.x += (a.y - b.y) * (a.z + b.z);
			area_vec.y += (a.z - b.z) * (a.x + b.x);
			area_vec.z += (a.x - b.x) * (a.y + b.y);
		}
		if (area_vec.dot(area_vec) <= 1e-30) continue;

		foreach (vi : loop)
		{
			out_normals[vi] += area_vec;
		}
	}

	foreach (&n : out_normals)
	{
		*n = kmath::vec3d_safe_norm(*n);
	}
}

// Accumulate Newell polygon area vectors per face to produce area-weighted unit vertex normals.
fn void compute_smooth_vertex_normals(PolyMesh* m, Vec3d[] out_normals) @private
{
	compute_smooth_vertex_normals_from(m, m.verts.array_view(), out_normals);
}

// Flat 1-ring CSR vertex adjacency and open-boundary classification allocated in `tmem`.
struct SculptAdjacency @private
{
	bool[] is_boundary;
	uint[] deg;
	sz[] adj_off;
	uint[] adj;
}

// Build 1-ring CSR adjacency for `m` in `tmem`. Must be called inside an active `@pool()`.
fn SculptAdjacency sculpt_build_adjacency(PolyMesh* m) @private
{
	sz vert_count = m.verts.len();
	bool[] is_boundary = alloc::new_array(tmem, bool, vert_count);
	uint[] deg = alloc::new_array(tmem, uint, vert_count);
	sz[] adj_off = alloc::new_array(tmem, sz, vert_count + 1);
	if (vert_count == 0 || m.faces.len() == 0)
	{
		return { .is_boundary = is_boundary, .deg = deg, .adj_off = adj_off, .adj = {} };
	}

	HashMap {ulong, uint} edge_counts;
	edge_counts.tinit(m.face_verts.len() + 16);
	List {uint[2]} unique_edges;
	unique_edges.tinit(m.face_verts.len() / 2 + 16);

	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len < 2) continue;
		for (sz k = 0; k < loop.len; k++)
		{
			uint v0 = loop[k];
			uint v1 = loop[(k + 1) % loop.len];
			if (v0 == v1) continue;
			uint lo = v0 < v1 ? v0 : v1;
			uint hi = v0 < v1 ? v1 : v0;
			ulong key = sculpt_edge_key(lo, hi);
			if (try c = edge_counts[key])
			{
				edge_counts[key] = c + 1;
			}
			else
			{
				edge_counts[key] = 1;
				unique_edges.push({ lo, hi });
			}
		}
	}

	foreach (e : unique_edges)
	{
		ulong key = sculpt_edge_key(e[0], e[1]);
		if ((edge_counts[key] ?? 0) == 1)
		{
			is_boundary[e[0]] = true;
			is_boundary[e[1]] = true;
		}
		deg[e[0]]++;
		deg[e[1]]++;
	}

	sz[] adj_cur = alloc::new_array(tmem, sz, vert_count);
	for (sz vi = 0; vi < vert_count; vi++)
	{
		adj_off[vi + 1] = adj_off[vi] + (sz)deg[vi];
		adj_cur[vi] = adj_off[vi];
	}

	uint[] adj = alloc::new_array(tmem, uint, adj_off[vert_count]);
	foreach (e : unique_edges)
	{
		uint a = e[0];
		uint b = e[1];
		adj[adj_cur[a]++] = b;
		adj[adj_cur[b]++] = a;
	}

	return {
		.is_boundary = is_boundary,
		.deg = deg,
		.adj_off = adj_off,
		.adj = adj,
	};
}

// Execute `iterations` alternating Taubin (`lambda/mu`) Jacobi passes over `verts` in `tmem`.
fn void sculpt_taubin_passes(
	Vec3d[] verts,
	SculptAdjacency* adj_data,
	double[] weights,
	double strength,
	int iterations,
	bool mirror_x,
	bool[] is_x0) @private
{
	sz vert_count = verts.len;
	if (vert_count == 0 || iterations <= 0 || strength <= 0.0) return;

	Vec3d[] cur = alloc::new_array(tmem, Vec3d, vert_count);
	Vec3d[] nxt = alloc::new_array(tmem, Vec3d, vert_count);
	cur[..] = verts[..];

	double[2] factors = { 0.5 * strength, -0.53 * strength };
	for (int it = 0; it < iterations; it++)
	{
		foreach (f : factors)
		{
			for (sz vi = 0; vi < vert_count; vi++)
			{
				double w = weights.len == vert_count ? weights[vi] : 1.0;
				uint d = adj_data.deg[vi];
				if (w <= 0.0 || adj_data.is_boundary[vi] || d == 0)
				{
					nxt[vi] = cur[vi];
					continue;
				}
				Vec3d nb_sum = { 0.0, 0.0, 0.0 };
				sz start = adj_data.adj_off[vi];
				sz end = adj_data.adj_off[vi + 1];
				for (sz j = start; j < end; j++)
				{
					nb_sum += cur[adj_data.adj[j]];
				}
				Vec3d lap = nb_sum / (double)d - cur[vi];
				Vec3d p = cur[vi] + lap * (f * w);
				if (mirror_x && is_x0.len == vert_count && is_x0[vi]) p.x = 0.0;
				nxt[vi] = p;
			}
			Vec3d[] tmp = cur;
			cur = nxt;
			nxt = tmp;
		}
	}

	verts[..] = cur[..];
}

struct SculptDistHeap @local
{
	List {double} keys;
	List {uint} vals;
}

fn void SculptDistHeap.tinit(&self, sz cap)
{
	self.keys.tinit(cap);
	self.vals.tinit(cap);
}

fn void SculptDistHeap.push(&self, double key, uint val)
{
	sz i = self.keys.len();
	self.keys.push(key);
	self.vals.push(val);
	while (i > 0)
	{
		sz parent = (i - 1) / 2;
		if (self.keys[parent] <= self.keys[i]) break;
		@swap(self.keys[parent], self.keys[i]);
		@swap(self.vals[parent], self.vals[i]);
		i = parent;
	}
}

fn bool SculptDistHeap.pop(&self, double* out_key, uint* out_val)
{
	sz n = self.keys.len();
	if (n == 0) return false;
	*out_key = self.keys[0];
	*out_val = self.vals[0];
	n--;
	if (n > 0)
	{
		self.keys[0] = self.keys[n];
		self.vals[0] = self.vals[n];
	}
	(void)self.keys.pop();
	(void)self.vals.pop();

	sz i = 0;
	while (true)
	{
		sz left = i * 2 + 1;
		sz right = left + 1;
		sz smallest = i;
		if (left < n && self.keys[left] < self.keys[smallest]) smallest = left;
		if (right < n && self.keys[right] < self.keys[smallest]) smallest = right;
		if (smallest == i) break;
		@swap(self.keys[i], self.keys[smallest]);
		@swap(self.vals[i], self.vals[smallest]);
		i = smallest;
	}
	return true;
}

fn ulong sculpt_sym_cell_key(long ix, long iy, long iz) @local @inline
{
	ulong hx = (ulong)ix * 73856093;
	ulong hy = (ulong)iy * 19349663;
	ulong hz = (ulong)iz * 83492791;
	return kmath::splitmix64(hx ^ hy ^ hz);
}

// Find `-X` <-> `+X` vertex twin pairs within `eps`; returns `-1` per vertex without a twin.
fn void sculpt_find_x_twins(PolyMesh* m, double eps, sz[] out_twin) @private
{
	sz nv = m.verts.len();
	foreach (&tw : out_twin) *tw = -1;
	if (nv == 0 || eps <= 0.0) return;

	double inv_eps = 1.0 / eps;
	double eps_sq = eps * eps;
	HashMap {ulong, sz} cell_head;
	cell_head.tinit(nv * 2 + 16);
	sz[] vert_next = alloc::new_array(tmem, sz, nv);

	for (sz i = 0; i < nv; i++)
	{
		Vec3d p = m.verts[i];
		ulong key = sculpt_sym_cell_key(
			(long)math::floor(p.x * inv_eps),
			(long)math::floor(p.y * inv_eps),
			(long)math::floor(p.z * inv_eps));
		vert_next[i] = cell_head[key] ?? -1;
		cell_head[key] = i;
	}

	for (sz i = 0; i < nv; i++)
	{
		Vec3d p = m.verts[i];
		if (math::abs(p.x) <= eps) continue;
		Vec3d mp = { -p.x, p.y, p.z };
		long cx = (long)math::floor(mp.x * inv_eps);
		long cy = (long)math::floor(mp.y * inv_eps);
		long cz = (long)math::floor(mp.z * inv_eps);

		sz best_j = -1;
		double best_d2 = eps_sq;
		for (long dx = -1; dx <= 1; dx++)
		{
			for (long dy = -1; dy <= 1; dy++)
			{
				for (long dz = -1; dz <= 1; dz++)
				{
					ulong key = sculpt_sym_cell_key(cx + dx, cy + dy, cz + dz);
					if (try head = cell_head[key])
					{
						sz cur = head;
						while (cur >= 0)
						{
							Vec3d d = m.verts[cur] - mp;
							double d2 = d.dot(d);
							if (d2 <= best_d2)
							{
								best_d2 = d2;
								best_j = cur;
							}
							cur = vert_next[cur];
						}
					}
				}
			}
		}
		if (best_j >= 0) out_twin[i] = best_j;
	}
}

// Compute per-vertex selection weights in `[0, 1]` with optional surface-metric boundary feathering
// and X-mirror face expansion. Must be called inside an active `@pool()`.
fn bool sculpt_compute_feathered_weights(
	PolyMesh* m,
	FaceSelector faces,
	double feather,
	bool mirror_x,
	bool hard_binary,
	SculptAdjacency* adj_opt,
	double[] out_weights) @private
{
	if (faces.kind == ALL)
	{
		foreach (&w : out_weights) *w = 1.0;
		return true;
	}

	List {sz} sel = select_faces(m, faces, tmem);
	if (sel.len() == 0)
	{
		foreach (&w : out_weights) *w = 0.0;
		return false;
	}

	sz nf = m.faces.len();
	sz nv = m.verts.len();
	bool[] face_sel = alloc::new_array(tmem, bool, nf);
	foreach (fi : sel)
	{
		if (fi >= 0 && fi < nf) face_sel[fi] = true;
	}

	if (mirror_x)
	{
		// Mirror selected faces across X=0 by matching face centroids and mirrored normals.
		double edge_sum = 0.0;
		sz edge_cnt = 0;
		Vec3d[] fcentroids = alloc::new_array(tmem, Vec3d, nf);
		Vec3d[] fnorms = alloc::new_array(tmem, Vec3d, nf);
		for (sz fi = 0; fi < nf; fi++)
		{
			uint[] loop = m.face_indices(fi);
			Vec3d c = { 0.0, 0.0, 0.0 };
			for (sz k = 0; k < loop.len; k++)
			{
				Vec3d a = m.verts[loop[k]];
				Vec3d b = m.verts[loop[(k + 1) % loop.len]];
				c += a;
				edge_sum += (b - a).length();
				edge_cnt++;
			}
			fcentroids[fi] = loop.len > 0 ? c / (double)loop.len : (Vec3d){ 0.0, 0.0, 0.0 };
			fnorms[fi] = m.face_normal(fi);
		}
		double avg_edge = edge_cnt > 0 ? edge_sum / (double)edge_cnt : 0.01;
		double tol = math::max(avg_edge * 0.75, 1e-5);
		double inv_tol = 1.0 / tol;
		double tol_sq = tol * tol;

		HashMap {ulong, sz} fcell_head;
		fcell_head.tinit(nf * 2 + 16);
		sz[] fnext = alloc::new_array(tmem, sz, nf);
		for (sz fi = 0; fi < nf; fi++)
		{
			Vec3d c = fcentroids[fi];
			ulong key = sculpt_sym_cell_key(
				(long)math::floor(c.x * inv_tol),
				(long)math::floor(c.y * inv_tol),
				(long)math::floor(c.z * inv_tol));
			fnext[fi] = fcell_head[key] ?? -1;
			fcell_head[key] = fi;
		}

		bool[] mirrored_sel = alloc::new_array(tmem, bool, nf);
		mirrored_sel[..] = face_sel[..];
		for (sz fi = 0; fi < nf; fi++)
		{
			if (!face_sel[fi]) continue;
			Vec3d mc = { -fcentroids[fi].x, fcentroids[fi].y, fcentroids[fi].z };
			Vec3d mn = { -fnorms[fi].x, fnorms[fi].y, fnorms[fi].z };
			long cx = (long)math::floor(mc.x * inv_tol);
			long cy = (long)math::floor(mc.y * inv_tol);
			long cz = (long)math::floor(mc.z * inv_tol);

			sz best_fj = -1;
			double best_d2 = tol_sq;
			for (long dx = -1; dx <= 1; dx++)
			{
				for (long dy = -1; dy <= 1; dy++)
				{
					for (long dz = -1; dz <= 1; dz++)
					{
						ulong key = sculpt_sym_cell_key(cx + dx, cy + dy, cz + dz);
						if (try head = fcell_head[key])
						{
							sz cur = head;
							while (cur >= 0)
							{
								if (fnorms[cur].dot(mn) > 0.3 || fnorms[fi].dot(fnorms[fi]) <= 0.5)
								{
									Vec3d diff = fcentroids[cur] - mc;
									double d2 = diff.dot(diff);
									if (d2 <= best_d2)
									{
										best_d2 = d2;
										best_fj = cur;
									}
								}
								cur = fnext[cur];
							}
						}
					}
				}
			}
			if (best_fj >= 0) mirrored_sel[best_fj] = true;
		}
		face_sel[..] = mirrored_sel[..];
	}

	uint[] total_inc = alloc::new_array(tmem, uint, nv);
	uint[] sel_inc = alloc::new_array(tmem, uint, nv);
	for (sz fi = 0; fi < nf; fi++)
	{
		uint[] loop = m.face_indices(fi);
		bool is_sel = face_sel[fi];
		foreach (vi : loop)
		{
			total_inc[vi]++;
			if (is_sel) sel_inc[vi]++;
		}
	}

	if (feather <= 0.0)
	{
		for (sz vi = 0; vi < nv; vi++)
		{
			if (hard_binary)
			{
				out_weights[vi] = sel_inc[vi] > 0 ? 1.0 : 0.0;
			}
			else
			{
				out_weights[vi] = total_inc[vi] > 0 ? (double)sel_inc[vi] / (double)total_inc[vi] : 0.0;
			}
		}
	}
	else
	{
		SculptAdjacency local_adj;
		SculptAdjacency* adj = adj_opt;
		if (adj == null)
		{
			local_adj = sculpt_build_adjacency(m);
			adj = &local_adj;
		}

		double half_w = feather * 0.5;
		double[] dist = alloc::new_array(tmem, double, nv);
		SculptDistHeap heap;
		heap.tinit(nv / 4 + 16);

		for (sz vi = 0; vi < nv; vi++)
		{
			if (sel_inc[vi] > 0 && sel_inc[vi] < total_inc[vi])
			{
				dist[vi] = 0.0;
				heap.push(0.0, (uint)vi);
			}
			else
			{
				dist[vi] = double::max;
			}
		}

		if (heap.keys.len() == 0)
		{
			for (sz vi = 0; vi < nv; vi++)
			{
				out_weights[vi] = sel_inc[vi] > 0 ? 1.0 : 0.0;
			}
		}
		else
		{
			double d_u = 0.0;
			uint u = 0;
			while (heap.pop(&d_u, &u))
			{
				if (d_u > dist[u] || d_u >= half_w) continue;
				bool u_bnd = sel_inc[u] > 0 && sel_inc[u] < total_inc[u];
				bool u_in = sel_inc[u] == total_inc[u];
				sz start = adj.adj_off[u];
				sz end = adj.adj_off[u + 1];
				for (sz j = start; j < end; j++)
				{
					uint v = adj.adj[j];
					if (sel_inc[v] > 0 && sel_inc[v] < total_inc[v]) continue;
					bool v_in = sel_inc[v] == total_inc[v];
					if (!u_bnd && u_in != v_in) continue;
					double nd = d_u + (m.verts[v] - m.verts[u]).length();
					if (nd < dist[v] && nd < half_w)
					{
						dist[v] = nd;
						heap.push(nd, v);
					}
				}
			}

			for (sz vi = 0; vi < nv; vi++)
			{
				if (sel_inc[vi] > 0 && sel_inc[vi] < total_inc[vi])
				{
					out_weights[vi] = 0.5;
				}
				else if (sel_inc[vi] > 0)
				{
					out_weights[vi] = dist[vi] < half_w ? smoothstep_d(-half_w, half_w, dist[vi]) : 1.0;
				}
				else
				{
					out_weights[vi] = dist[vi] < half_w ? smoothstep_d(-half_w, half_w, -dist[vi]) : 0.0;
				}
			}
		}
	}

	if (mirror_x)
	{
		sz[] twins = alloc::new_array(tmem, sz, nv);
		sculpt_find_x_twins(m, 1e-6, twins);
		for (sz vi = 0; vi < nv; vi++)
		{
			sz tw = twins[vi];
			if (tw > vi && twins[tw] == vi)
			{
				double sym_w = math::max(out_weights[vi], out_weights[tw]);
				out_weights[vi] = sym_w;
				out_weights[tw] = sym_w;
			}
		}
	}

	return true;
}

// Compute per-vertex selection fraction in [0, 1] so non-ALL selectors feather smoothly at region borders.
fn bool compute_face_vert_weights(PolyMesh* m, FaceSelector faces, double[] out_weights) @local
{
	return sculpt_compute_feathered_weights(m, faces, 0.0, false, false, null, out_weights);
}

fn SculptProjBasis? resolve_proj_basis(DisplaceProjParams* params) @local
{
	if (!kmath::is_finite_vec3d(params.pos)
		|| !kmath::is_finite_vec3d(params.dir)
		|| !kmath::is_finite_vec3d(params.up)
		|| !math::is_finite(params.size.x)
		|| !math::is_finite(params.size.y)
		|| params.size.x <= 0.0
		|| params.size.y <= 0.0
		|| !math::is_finite(params.depth)
		|| !math::is_finite(params.reach)
		|| params.reach < 0.0
		|| !math::is_finite(params.mid)
		|| params.mid < 0.0
		|| params.mid > 1.0
		|| params.blur_radius < 0
		|| params.blur_radius > MAX_SCULPT_BLUR_RADIUS
		|| !math::is_finite(params.normal_falloff)
		|| params.normal_falloff < 0.0
		|| params.normal_falloff > 0.95
		|| !math::is_finite(params.border_fade)
		|| params.border_fade < 0.0
		|| params.border_fade > 0.5
		|| params.subdivs < 0
		|| params.subdivs > MAX_DEFORM_SUBDIVS)
	{
		return INVALID_SCULPT_ARGS~;
	}

	Vec3d n_dir;
	if (params.dir == (Vec3d){ 0.0, 0.0, 0.0 })
	{
		n_dir = { 0.0, 0.0, 1.0 };
	}
	else
	{
		n_dir = kmath::vec3d_safe_norm(params.dir);
		if (n_dir.dot(n_dir) < 0.5) return INVALID_SCULPT_ARGS~;
	}

	Vec3d n_up;
	if (params.up == (Vec3d){ 0.0, 0.0, 0.0 })
	{
		n_up = { 0.0, 1.0, 0.0 };
	}
	else
	{
		n_up = kmath::vec3d_safe_norm(params.up);
		if (n_up.dot(n_up) < 0.5) return INVALID_SCULPT_ARGS~;
	}

	if (math::abs(n_dir.dot(n_up)) > 0.999)
	{
		n_up = math::abs(n_dir.y) < 0.99 ? (Vec3d){ 0.0, 1.0, 0.0 } : (Vec3d){ 0.0, 0.0, -1.0 };
	}

	// Match `decal_proj` right-handed viewer basis (`+right` to viewer right when looking along `-n_dir`).
	Vec3d right = kmath::vec3d_safe_norm(n_up.cross(n_dir));
	Vec3d ortho_up = kmath::vec3d_safe_norm(n_dir.cross(right));

	return {
		.dir = n_dir,
		.right = right,
		.ortho_up = ortho_up,
		.reach = params.reach > 0.0 ? params.reach : 0.20,
		.mid = (params.mid == 0.0 && !params.zero_mid) ? 0.5 : params.mid,
		.blur_radius = (params.blur_radius == 0 && !params.no_blur) ? 1 : params.blur_radius,
		.normal_falloff = (params.normal_falloff == 0.0 && !params.no_normal_falloff) ? 0.30 : params.normal_falloff,
		.border_fade = (params.border_fade == 0.0 && !params.no_border_fade) ? 0.12 : params.border_fade,
	};
}

// Separable clamp-to-edge Gaussian blur in `tmem` to remove 8-bit height staircasing.
fn void blur_height_grid(float[] buf, int w, int h, int radius) @local => @pool()
{
	if (radius <= 0 || (w <= 1 && h <= 1)) return;

	int klen = radius * 2 + 1;
	double[] kernel = alloc::new_array(tmem, double, klen);
	double sigma = math::max((double)radius * 0.5, 0.65);
	double inv_2sig2 = 1.0 / (2.0 * sigma * sigma);
	double sum = 0.0;
	for (int i = -radius; i <= radius; i++)
	{
		double wval = math::exp(-(double)(i * i) * inv_2sig2);
		kernel[i + radius] = wval;
		sum += wval;
	}
	double inv_sum = 1.0 / sum;
	foreach (&kw : kernel) *kw *= inv_sum;

	float[] tmp = alloc::new_array(tmem, float, (sz)w * (sz)h);

	for (int y = 0; y < h; y++)
	{
		sz row = (sz)y * (sz)w;
		for (int x = 0; x < w; x++)
		{
			double acc = 0.0;
			for (int dx = -radius; dx <= radius; dx++)
			{
				int sx = math::clamp(x + dx, 0, w - 1);
				acc += (double)buf[row + (sz)sx] * kernel[dx + radius];
			}
			tmp[row + (sz)x] = (float)acc;
		}
	}

	for (int y = 0; y < h; y++)
	{
		sz dst_row = (sz)y * (sz)w;
		for (int x = 0; x < w; x++)
		{
			double acc = 0.0;
			for (int dy = -radius; dy <= radius; dy++)
			{
				int sy = math::clamp(y + dy, 0, h - 1);
				acc += (double)tmp[(sz)sy * (sz)w + (sz)x] * kernel[dy + radius];
			}
			buf[dst_row + (sz)x] = (float)acc;
		}
	}
}

fn double catmull_rom_1d(double p0, double p1, double p2, double p3, double t) @local @inline
{
	double t2 = t * t;
	double t3 = t2 * t;
	return 0.5 * (
		(2.0 * p1)
		+ (-p0 + p2) * t
		+ (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2
		+ (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3
	);
}

fn double sample_height_bicubic(
	float[] buf,
	int w,
	int h,
	double u,
	double v_img,
	double clamp_lo,
	double clamp_hi) @local
{
	double fx = math::clamp(u, 0.0, 1.0) * (double)w - 0.5;
	double fy = math::clamp(v_img, 0.0, 1.0) * (double)h - 0.5;
	int ix = (int)math::floor(fx);
	int iy = (int)math::floor(fy);
	double tx = fx - (double)ix;
	double ty = fy - (double)iy;

	int[4] xs = {
		math::clamp(ix - 1, 0, w - 1),
		math::clamp(ix,     0, w - 1),
		math::clamp(ix + 1, 0, w - 1),
		math::clamp(ix + 2, 0, w - 1),
	};

	double[4] rows;
	for (int r = 0; r < 4; r++)
	{
		int sy = math::clamp(iy + r - 1, 0, h - 1);
		sz off = (sz)sy * (sz)w;
		rows[r] = catmull_rom_1d(
			(double)buf[off + (sz)xs[0]],
			(double)buf[off + (sz)xs[1]],
			(double)buf[off + (sz)xs[2]],
			(double)buf[off + (sz)xs[3]],
			tx);
	}

	return math::clamp(catmull_rom_1d(rows[0], rows[1], rows[2], rows[3], ty), clamp_lo, clamp_hi);
}

fn void closest_point_on_polyline(Vec3d p, Vec3d[] path, Vec3d* out_q, double* out_dist) @local
{
	double best_d2 = double::max;
	Vec3d best_q = path[0];
	for (sz i = 0; i + 1 < path.len; i++)
	{
		Vec3d a = path[i];
		Vec3d b = path[i + 1];
		Vec3d ab = b - a;
		double ab2 = ab.dot(ab);
		double t = ab2 > 1e-24 ? math::clamp((p - a).dot(ab) / ab2, 0.0, 1.0) : 0.0;
		Vec3d q = a + ab * t;
		Vec3d diff = p - q;
		double d2 = diff.dot(diff);
		if (d2 < best_d2)
		{
			best_d2 = d2;
			best_q = q;
		}
	}
	*out_q = best_q;
	*out_dist = math::sqrt(best_d2);
}

<*
 Orthographically project a `grid_w x grid_h` scalar height buffer onto `src` vertices.

 Projection basis, image orientation (`v = 1` top, `u = 0` left), depth slab fade, and
 `mirror_x` symmetry match `decal_proj`. Grazing normals below `normal_falloff` and UV
 borders fade smoothly via Hermite smoothstep to avoid cliff artifacts.

 @param [&in] src : "Source mesh"
 @param [in] height_grid : "Row-major top-down scalar heights (`grid_w * grid_h` elements)"
 @param grid_w : "Grid width in texels (> 0)"
 @param grid_h : "Grid height in texels (> 0)"
 @param params : "Projection box, depth, falloff, symmetry, and face filter settings"
 @param [&inout] allocator : "Owner allocator for the returned mesh"

 @return "Owned displaced mesh preserving topology, materials, shading, UVs, and region tags"
 @return? INVALID_SCULPT_ARGS
*>
fn PolyMesh? op_displace_proj_grid(
	PolyMesh* src,
	float[] height_grid,
	int grid_w,
	int grid_h,
	DisplaceProjParams params,
	Allocator allocator = mem) => @pool()
{
	if (grid_w <= 0 || grid_h <= 0) return INVALID_SCULPT_ARGS~;
	if ((long)grid_w * (long)grid_h != (long)height_grid.len) return INVALID_SCULPT_ARGS~;

	SculptProjBasis basis = resolve_proj_basis(&params)!;

	double min_val = 0.0;
	double max_val = 1.0;
	foreach (hv : height_grid)
	{
		if (!math::is_finite(hv)) return INVALID_SCULPT_ARGS~;
		if ((double)hv < min_val) min_val = (double)hv;
		if ((double)hv > max_val) max_val = (double)hv;
	}

	PolyMesh out = sculpt_prepare_mesh(src, params.subdivs, MAX_DEFORM_SUBDIVS, allocator)!;
	defer catch out.free();

	if (out.verts.len() == 0 || out.faces.len() == 0 || params.depth == 0.0) return out;

	double[] face_w = alloc::new_array(tmem, double, out.verts.len());
	if (!compute_face_vert_weights(&out, params.faces, face_w)) return out;

	float[] work_grid = alloc::new_array(tmem, float, height_grid.len);
	work_grid[..] = height_grid[..];
	blur_height_grid(work_grid, grid_w, grid_h, basis.blur_radius);

	Vec3d[] vnormals = alloc::new_array(tmem, Vec3d, out.verts.len());
	compute_smooth_vertex_normals(&out, vnormals);

	double upper_cos = math::min(basis.normal_falloff + 0.45, 0.98);
	bool fold_pos_side = params.pos.x >= -1e-6;

	for (sz vi = 0; vi < out.verts.len(); vi++)
	{
		double fw = face_w[vi];
		if (fw <= 0.0) continue;

		Vec3d orig = out.verts[vi];
		Vec3d vn = vnormals[vi];
		if (vn.dot(vn) <= 1e-24) continue;

		Vec3d p_eval = orig;
		Vec3d n_eval = vn;
		bool mirrored_side = false;
		if (params.mirror_x)
		{
			if (fold_pos_side ? (p_eval.x < 0.0) : (p_eval.x > 0.0))
			{
				mirrored_side = true;
				p_eval.x = -p_eval.x;
				n_eval.x = -n_eval.x;
			}
		}

		double nd = n_eval.dot(basis.dir);
		if (nd <= basis.normal_falloff) continue;
		double w_norm = smoothstep_d(basis.normal_falloff, upper_cos, nd);
		if (w_norm <= 1e-9) continue;

		Vec3d rel = p_eval - params.pos;
		double proj_z = math::abs(rel.dot(basis.dir));
		if (proj_z >= basis.reach) continue;
		double w_depth = 1.0 - smoothstep_d(basis.reach * 0.75, basis.reach, proj_z);
		if (w_depth <= 1e-9) continue;

		double u = rel.dot(basis.right) / params.size.x + 0.5;
		double v = rel.dot(basis.ortho_up) / params.size.y + 0.5;
		if (u < 0.0 || u > 1.0 || v < 0.0 || v > 1.0) continue;

		double w_border = 1.0;
		if (basis.border_fade > 1e-9)
		{
			double du = math::min(u, 1.0 - u);
			double dv = math::min(v, 1.0 - v);
			w_border = smoothstep_d(0.0, basis.border_fade, du)
				* smoothstep_d(0.0, basis.border_fade, dv);
			if (w_border <= 1e-9) continue;
		}

		double h = sample_height_bicubic(work_grid, grid_w, grid_h, u, 1.0 - v, min_val, max_val);
		double disp = (h - basis.mid) * params.depth * fw * w_norm * w_depth * w_border;
		if (math::abs(disp) <= 1e-15) continue;

		Vec3d disp_dir = params.mode == ALONG_NORMAL ? vn : basis.dir;
		if (params.mode == ALONG_DIR && mirrored_side) disp_dir.x = -disp_dir.x;

		out.verts[vi] = orig + disp_dir * disp;
		if (params.mirror_x && math::abs(orig.x) <= 1e-7) out.verts[vi].x = 0.0;
	}

	return out;
}

<*
 Decode an encoded PNG, JPEG, or KTX2 height image and orthographically displace `src` vertices.

 Luminance is extracted directly from decoded 8-bit values `(0.2126*R + 0.7152*G + 0.0722*B) / 255.0`
 without sRGB-to-linear gamma distortion so neutral `128/255` stays near `0.5`.

 @param [&in] src : "Source mesh"
 @param [in] image_bytes : "Encoded PNG, JPEG, or KTX2 file bytes"
 @param layer : "0-based KTX2 array layer index (must be 0 for PNG/JPEG)"
 @param params : "Projection box, depth, falloff, symmetry, and face filter settings"
 @param [&inout] allocator : "Owner allocator for the returned mesh"

 @return "Owned displaced mesh preserving topology, materials, shading, UVs, and region tags"
 @return? INVALID_SCULPT_ARGS, SCULPT_IMAGE_ERROR
*>
fn PolyMesh? op_displace_proj_bytes(
	PolyMesh* src,
	char[] image_bytes,
	uint layer = 0,
	DisplaceProjParams params = {},
	Allocator allocator = mem) => @pool()
{
	// Decode onto `allocator` rather than `tmem` because `basis::transcode` opens its own `@pool()`.
	tex::TexImage img = tex::decode_tex_image_bytes(image_bytes, layer, allocator) ?? SCULPT_IMAGE_ERROR~!;
	defer img.free();

	if (img.width == 0 || img.height == 0 || img.width > (uint)int::max || img.height > (uint)int::max)
	{
		return SCULPT_IMAGE_ERROR~;
	}
	sz px_count = (sz)img.width * (sz)img.height;
	if (img.rgba.len < px_count * 4) return SCULPT_IMAGE_ERROR~;

	float[] luma = alloc::new_array(tmem, float, px_count);
	const double INV255 = 1.0 / 255.0;
	for (sz i = 0; i < px_count; i++)
	{
		sz o = i * 4;
		double r = (double)img.rgba[o + 0];
		double g = (double)img.rgba[o + 1];
		double b = (double)img.rgba[o + 2];
		luma[i] = (float)((0.2126 * r + 0.7152 * g + 0.0722 * b) * INV255);
	}

	return op_displace_proj_grid(src, luma, (int)img.width, (int)img.height, params, allocator);
}

<*
 Localized organic grab brush pulling vertices around `at` along `delta` with smooth `(1 - t^2)^2` falloff.

 @param [&in] src : "Source mesh"
 @param at : "Brush center in Y-up meters"
 @param delta : "Peak displacement vector at `at` in meters"
 @param radius : "Brush influence radius in meters (> 0)"
 @param mirror_x : "Mirror brush symmetrically across `X = 0`"
 @param subdivs : "Optional linear subdivision passes applied before grabbing (`0..3`)"
 @param faces : "Optional face filter (`ALL` default; non-`ALL` feathers smoothly across boundaries)"
 @param [&inout] allocator : "Owner allocator for the returned mesh"

 @return "Owned sculpted mesh"
 @return? INVALID_SCULPT_ARGS
*>
fn PolyMesh? op_sculpt_grab(
	PolyMesh* src,
	Vec3d at,
	Vec3d delta,
	double radius,
	bool mirror_x = false,
	int subdivs = 0,
	FaceSelector faces = { .kind = ALL },
	Allocator allocator = mem) => @pool()
{
	if (!kmath::is_finite_vec3d(at)
		|| !kmath::is_finite_vec3d(delta)
		|| !math::is_finite(radius)
		|| radius <= 0.0)
	{
		return INVALID_SCULPT_ARGS~;
	}

	PolyMesh out = sculpt_prepare_mesh(src, subdivs, MAX_SCULPT_BRUSH_SUBDIVS, allocator)!;
	defer catch out.free();

	if (out.verts.len() == 0 || out.faces.len() == 0 || delta == (Vec3d){ 0.0, 0.0, 0.0 }) return out;

	double[] face_w = alloc::new_array(tmem, double, out.verts.len());
	if (!compute_face_vert_weights(&out, faces, face_w)) return out;

	Vec3d at_l = { -at.x, at.y, at.z };

	for (sz vi = 0; vi < out.verts.len(); vi++)
	{
		double fw = face_w[vi];
		if (fw <= 0.0) continue;

		Vec3d orig = out.verts[vi];
		Vec3d dr = orig - at;
		double wr = brush_falloff(math::sqrt(dr.dot(dr)), radius);

		if (mirror_x)
		{
			Vec3d dl = orig - at_l;
			double wl = brush_falloff(math::sqrt(dl.dot(dl)), radius);
			double wyz = combine_mirror_weights(wr, wl);
			if (wyz <= 0.0) continue;
			Vec3d shift = {
				(wr - wl) * delta.x * fw,
				wyz * delta.y * fw,
				wyz * delta.z * fw,
			};
			out.verts[vi] = orig + shift;
			if (math::abs(orig.x) <= 1e-7) out.verts[vi].x = 0.0;
		}
		else
		{
			if (wr <= 0.0) continue;
			out.verts[vi] = orig + delta * (wr * fw);
		}
	}

	return out;
}

<*
 Localized organic inflate brush pushing vertices around `at` along smooth area-weighted vertex normals.

 @param [&in] src : "Source mesh"
 @param at : "Brush center in Y-up meters"
 @param amount : "Signed normal displacement amplitude in meters (positive inflates, negative deflates)"
 @param radius : "Brush influence radius in meters (> 0)"
 @param mirror_x : "Mirror brush symmetrically across `X = 0`"
 @param subdivs : "Optional linear subdivision passes applied before inflating (`0..3`)"
 @param faces : "Optional face filter (`ALL` default; non-`ALL` feathers smoothly across boundaries)"
 @param [&inout] allocator : "Owner allocator for the returned mesh"

 @return "Owned sculpted mesh"
 @return? INVALID_SCULPT_ARGS
*>
fn PolyMesh? op_sculpt_inflate(
	PolyMesh* src,
	Vec3d at,
	double amount,
	double radius,
	bool mirror_x = false,
	int subdivs = 0,
	FaceSelector faces = { .kind = ALL },
	Allocator allocator = mem) => @pool()
{
	if (!kmath::is_finite_vec3d(at)
		|| !math::is_finite(amount)
		|| !math::is_finite(radius)
		|| radius <= 0.0)
	{
		return INVALID_SCULPT_ARGS~;
	}

	PolyMesh out = sculpt_prepare_mesh(src, subdivs, MAX_SCULPT_BRUSH_SUBDIVS, allocator)!;
	defer catch out.free();

	if (out.verts.len() == 0 || out.faces.len() == 0 || amount == 0.0) return out;

	double[] face_w = alloc::new_array(tmem, double, out.verts.len());
	if (!compute_face_vert_weights(&out, faces, face_w)) return out;

	Vec3d[] vnormals = alloc::new_array(tmem, Vec3d, out.verts.len());
	compute_smooth_vertex_normals(&out, vnormals);

	bool has_mirror = mirror_x && math::abs(at.x) > 1e-6;
	Vec3d at_l = { -at.x, at.y, at.z };

	for (sz vi = 0; vi < out.verts.len(); vi++)
	{
		double fw = face_w[vi];
		if (fw <= 0.0) continue;

		Vec3d vn = vnormals[vi];
		if (vn.dot(vn) <= 1e-24) continue;

		Vec3d orig = out.verts[vi];
		Vec3d dr = orig - at;
		double w = brush_falloff(math::sqrt(dr.dot(dr)), radius);
		if (has_mirror)
		{
			Vec3d dl = orig - at_l;
			double wl = brush_falloff(math::sqrt(dl.dot(dl)), radius);
			w = combine_mirror_weights(w, wl);
		}
		if (w <= 0.0) continue;

		out.verts[vi] = orig + vn * (amount * w * fw);
		if (mirror_x && math::abs(orig.x) <= 1e-7) out.verts[vi].x = 0.0;
	}

	return out;
}

<*
 Carve an inward groove (`depth > 0`) or raise a sharp ridge (`depth < 0`) along 3D polyline `path`
 with tangential edge-loop pinching.

 @param [&in] src : "Source mesh"
 @param [in] path : "3D guide polyline (`path.len >= 2`, all finite points)"
 @param depth : "Normal carve depth in meters (`> 0` carves inward, `< 0` raises ridge)"
 @param radius : "Crease half-width in meters (> 0)"
 @param pinch : "Tangential pull strength toward `path` (clamped to `[0, 0.9]`)"
 @param mirror_x : "Mirror crease symmetrically across `X = 0`"
 @param subdivs : "Optional linear subdivision passes applied before creasing (`0..3`)"
 @param faces : "Optional face filter (`ALL` default; non-`ALL` feathers smoothly across boundaries)"
 @param [&inout] allocator : "Owner allocator for the returned mesh"

 @return "Owned creased mesh"
 @return? INVALID_SCULPT_ARGS
*>
fn PolyMesh? op_sculpt_crease(
	PolyMesh* src,
	Vec3d[] path,
	double depth = 0.005,
	double radius = 0.015,
	double pinch = 0.4,
	bool mirror_x = false,
	int subdivs = 0,
	FaceSelector faces = { .kind = ALL },
	Allocator allocator = mem) => @pool()
{
	if (path.len < 2
		|| !math::is_finite(depth)
		|| !math::is_finite(radius)
		|| radius <= 0.0
		|| !math::is_finite(pinch))
	{
		return INVALID_SCULPT_ARGS~;
	}

	double max_abs_x = 0.0;
	foreach (pt : path)
	{
		if (!kmath::is_finite_vec3d(pt)) return INVALID_SCULPT_ARGS~;
		double ax = math::abs(pt.x);
		if (ax > max_abs_x) max_abs_x = ax;
	}

	PolyMesh out = sculpt_prepare_mesh(src, subdivs, MAX_SCULPT_BRUSH_SUBDIVS, allocator)!;
	defer catch out.free();

	double eff_pinch = math::clamp(pinch, 0.0, 0.9);
	if (out.verts.len() == 0 || out.faces.len() == 0 || (depth == 0.0 && eff_pinch == 0.0)) return out;

	double[] face_w = alloc::new_array(tmem, double, out.verts.len());
	if (!compute_face_vert_weights(&out, faces, face_w)) return out;

	Vec3d[] vnormals = alloc::new_array(tmem, Vec3d, out.verts.len());
	compute_smooth_vertex_normals(&out, vnormals);

	bool has_mirror = mirror_x && max_abs_x > 1e-6;
	Vec3d[] mirror_path = {};
	if (has_mirror)
	{
		mirror_path = alloc::new_array(tmem, Vec3d, path.len);
		foreach (i, pt : path) mirror_path[i] = { -pt.x, pt.y, pt.z };
	}

	for (sz vi = 0; vi < out.verts.len(); vi++)
	{
		double fw = face_w[vi];
		if (fw <= 0.0) continue;

		Vec3d vn = vnormals[vi];
		if (vn.dot(vn) <= 1e-24) continue;

		Vec3d orig = out.verts[vi];
		Vec3d qr;
		double dr;
		closest_point_on_polyline(orig, path, &qr, &dr);
		double wr = brush_falloff(dr, radius);

		if (has_mirror)
		{
			Vec3d ql;
			double dl;
			closest_point_on_polyline(orig, mirror_path, &ql, &dl);
			double wl = brush_falloff(dl, radius);
			double sum_w = wr + wl;
			if (sum_w <= 0.0) continue;

			double w_union = combine_mirror_weights(wr, wl);
			Vec3d pinch_acc = { 0.0, 0.0, 0.0 };
			if (wr > 0.0)
			{
				double ur = dr / radius;
				Vec3d tr = (qr - orig) - vn * (qr - orig).dot(vn);
				pinch_acc += tr * (eff_pinch * (1.0 - ur) * (1.0 - ur) * ur * wr);
			}
			if (wl > 0.0)
			{
				double ul = dl / radius;
				Vec3d tl = (ql - orig) - vn * (ql - orig).dot(vn);
				pinch_acc += tl * (eff_pinch * (1.0 - ul) * (1.0 - ul) * ul * wl);
			}

			Vec3d delta = (-vn * (depth * w_union) + pinch_acc * (w_union / sum_w)) * fw;
			out.verts[vi] = orig + delta;
			if (math::abs(orig.x) <= 1e-7) out.verts[vi].x = 0.0;
		}
		else
		{
			if (wr <= 0.0) continue;
			double u = dr / radius;
			Vec3d t_diff = (qr - orig) - vn * (qr - orig).dot(vn);
			Vec3d pinch_delta = t_diff * (eff_pinch * (1.0 - u) * (1.0 - u) * u);
			out.verts[vi] = orig + (-vn * (depth * wr) + pinch_delta) * fw;
			if (mirror_x && math::abs(orig.x) <= 1e-7) out.verts[vi].x = 0.0;
		}
	}

	return out;
}

<*
 Volume-preserving Taubin (`lambda / mu`) surface smoothing, either global (`radius <= 0`) or
 localized within `radius` of `at`.

 @param [&in] src : "Source mesh"
 @param at : "Brush center in Y-up meters (ignored when `radius <= 0`)"
 @param radius : "Influence radius in meters (`<= 0` smooths all selected faces globally)"
 @param strength : "Smoothing step multiplier in `[0, 1]`"
 @param iterations : "Number of alternating Taubin shrink/expand pairs (`0..64`)"
 @param mirror_x : "Keep `X = 0` symmetry seam vertices on `x = 0` and mirror `at` when localized"
 @param faces : "Optional face filter (`ALL` default; non-`ALL` feathers smoothly across boundaries)"
 @param [&inout] allocator : "Owner allocator for the returned mesh"

 @return "Owned smoothed mesh"
 @return? INVALID_SCULPT_ARGS
*>
fn PolyMesh? op_sculpt_smooth(
	PolyMesh* src,
	Vec3d at = { 0, 0, 0 },
	double radius = 0.0,
	double strength = 0.5,
	int iterations = 3,
	bool mirror_x = false,
	FaceSelector faces = { .kind = ALL },
	Allocator allocator = mem) => @pool()
{
	if (!kmath::is_finite_vec3d(at)
		|| !math::is_finite(radius)
		|| !math::is_finite(strength)
		|| strength < 0.0
		|| strength > 1.0
		|| iterations < 0
		|| iterations > MAX_SCULPT_SMOOTH_ITERS)
	{
		return INVALID_SCULPT_ARGS~;
	}

	PolyMesh out = src.clone(allocator);
	defer catch out.free();

	sz vert_count = out.verts.len();
	if (vert_count == 0 || out.faces.len() == 0 || iterations == 0 || strength == 0.0) return out;

	double[] weights = alloc::new_array(tmem, double, vert_count);
	if (!compute_face_vert_weights(&out, faces, weights)) return out;

	bool has_mirror = mirror_x && radius > 0.0 && math::abs(at.x) > 1e-6;
	Vec3d at_l = { -at.x, at.y, at.z };
	for (sz vi = 0; vi < vert_count; vi++)
	{
		if (weights[vi] <= 0.0 || radius <= 0.0) continue;
		Vec3d orig = out.verts[vi];
		Vec3d dr = orig - at;
		double w = brush_falloff(math::sqrt(dr.dot(dr)), radius);
		if (has_mirror)
		{
			Vec3d dl = orig - at_l;
			w = combine_mirror_weights(w, brush_falloff(math::sqrt(dl.dot(dl)), radius));
		}
		weights[vi] *= w;
	}

	SculptAdjacency adj_data = sculpt_build_adjacency(&out);

	bool[] is_x0 = alloc::new_array(tmem, bool, vert_count);
	if (mirror_x)
	{
		for (sz vi = 0; vi < vert_count; vi++)
		{
			if (math::abs(out.verts[vi].x) <= 1e-7) is_x0[vi] = true;
		}
	}

	sculpt_taubin_passes(out.verts.array_view(), &adj_data, weights, strength, iterations, mirror_x, is_x0);
	return out;
}

<*
 Evaluate a radial falloff profile.

 @param falloff : "Falloff profile"
 @param dist : "Distance from the brush center in meters"
 @param radius : "Brush radius in meters (> 0)"
 @require math::is_finite(dist) : "Distance must be finite"
 @require math::is_finite(radius) && radius > 0.0 : "Radius must be finite and positive"
 @require sculpt_falloff_is_valid(falloff) : "Unknown falloff profile"
 @ensure return >= 0.0 && return <= 1.0

 @return "Weight in `[0, 1]` (`1` at the center, `0` at or beyond `radius`)"
*>
fn double sculpt_falloff_value(SculptFalloff falloff, double dist, double radius) @inline
{
	return falloff_weight(falloff, dist, radius);
}

<*
 Apply a localized sculpt brush to `src`.

 Fits a falloff-weighted local average plane (centroid plus area-weighted normal) inside `radius` for the
 plane-based kinds. Vertices at or beyond `radius` and vertices outside the selected faces are left bit-exact.
 With `mirror_x`, the brush is mirrored across `X = 0` using a smooth union weight and vertices on `x = 0`
 stay pinned to the symmetry plane.

 @param [&in] src : "Source mesh"
 @param params : "Brush kind, center, amplitude, falloff, symmetry, and face filter settings"
 @param [&inout] allocator : "Owner allocator for the returned mesh"

 @return "Owned sculpted mesh preserving topology, materials, shading, UVs, extras, and region tags"
 @return? INVALID_SCULPT_ARGS
*>
fn PolyMesh? op_sculpt_brush(
	PolyMesh* src,
	SculptBrushParams params,
	Allocator allocator = mem) => @pool()
{
	if (!sculpt_brush_params_valid(params)) return INVALID_SCULPT_ARGS~;

	PolyMesh out = sculpt_prepare_mesh(src, params.subdivs, MAX_SCULPT_BRUSH_SUBDIVS, allocator)!;
	defer catch out.free();

	if (out.verts.len() == 0 || out.faces.len() == 0) return out;

	double[] face_w = alloc::new_array(tmem, double, out.verts.len());
	if (!compute_face_vert_weights(&out, params.faces, face_w)) return out;

	Vec3d[] vnormals = alloc::new_array(tmem, Vec3d, out.verts.len());
	compute_smooth_vertex_normals(&out, vnormals);

	Vec3d c_r = { 0.0, 0.0, 0.0 };
	Vec3d n_r = { 0.0, 0.0, 0.0 };
	if (!sculpt_fit_local_plane(&out, params.at, params.radius, params.falloff, face_w, vnormals, &c_r, &n_r))
	{
		return out;
	}

	Vec3d dir_n = kmath::vec3d_safe_norm(params.dir);
	bool has_dir = dir_n.dot(dir_n) > 0.5;
	bool normal_ok = n_r.dot(n_r) > 0.5;

	double draw_sign = 1.0;
	if (params.kind == DRAW || params.kind == CREASE)
	{
		if (has_dir && normal_ok && n_r.dot(dir_n) < 0.0) draw_sign = -1.0;
	}
	else if (params.kind == PINCH)
	{
		if (has_dir)
		{
			n_r = dir_n;
			normal_ok = true;
		}
	}
	else if (!normal_ok)
	{
		if (!has_dir) return out;
		n_r = dir_n;
		normal_ok = true;
	}
	else if (has_dir && n_r.dot(dir_n) < 0.0)
	{
		n_r = -n_r;
	}

	bool has_mirror = params.mirror_x && math::abs(params.at.x) > 1e-6;

	// A centerline mirrored brush must keep its fitted plane on the symmetry plane.
	if (params.mirror_x && !has_mirror)
	{
		if (math::abs(c_r.x) <= 1e-9) c_r.x = 0.0;
		if (normal_ok)
		{
			Vec3d n_sym = kmath::vec3d_safe_norm((Vec3d){ 0.0, n_r.y, n_r.z });
			if (n_sym.dot(n_sym) > 0.5) n_r = n_sym;
		}
	}

	Vec3d at_l = { -params.at.x, params.at.y, params.at.z };
	Vec3d c_l = { -c_r.x, c_r.y, c_r.z };
	Vec3d n_l = { -n_r.x, n_r.y, n_r.z };

	for (sz vi = 0; vi < out.verts.len(); vi++)
	{
		double fw = face_w[vi];
		if (fw <= 0.0) continue;

		Vec3d orig = out.verts[vi];
		Vec3d rel_r = orig - params.at;
		double wr = falloff_weight(params.falloff, math::sqrt(rel_r.dot(rel_r)), params.radius);
		double wl = 0.0;
		if (has_mirror)
		{
			Vec3d rel_l = orig - at_l;
			wl = falloff_weight(params.falloff, math::sqrt(rel_l.dot(rel_l)), params.radius);
		}
		if (wr <= 0.0 && wl <= 0.0) continue;

		Vec3d vn = vnormals[vi];
		Vec3d accum = sculpt_brush_vector(
			params.kind, orig, params.at, c_r, n_r, vn, params.amount, draw_sign) * wr;
		if (has_mirror)
		{
			accum += sculpt_brush_vector(
				params.kind, orig, at_l, c_l, n_l, vn, params.amount, draw_sign) * wl;
		}

		double w_sum = wr + wl;
		double w_union = has_mirror ? combine_mirror_weights(wr, wl) : wr;
		if (w_sum <= 0.0 || w_union <= 0.0) continue;

		out.verts[vi] = orig + accum * (w_union / w_sum * fw);
		if (params.mirror_x && math::abs(orig.x) <= 1e-7) out.verts[vi].x = 0.0;
	}

	return out;
}

// --- Continuous Polyline Sculpt Stroke (`op_sculpt_stroke`) ---

fn bool sculpt_stroke_params_valid(Vec3d[] points, SculptStrokeParams p) @local @inline
{
	int kind_ord = (int)p.kind.ordinal;
	if (kind_ord < 0 || kind_ord >= (int)SculptBrushKind::len) return false;
	if (!sculpt_falloff_is_valid(p.falloff)) return false;
	if (points.len < 2) return false;
	foreach (pt : points)
	{
		if (!kmath::is_finite_vec3d(pt)) return false;
	}
	if (!math::is_finite(p.amount)) return false;
	if ((p.kind == FLATTEN || p.kind == PINCH || p.kind == SCRAPE) && p.amount < 0.0) return false;
	if (!math::is_finite(p.radius) || p.radius <= 0.0) return false;
	if (!math::is_finite(p.taper) || p.taper < 0.0 || p.taper > 0.5) return false;
	if (!math::is_finite(p.spacing) || p.spacing < 0.0) return false;
	if (p.smooth_post < 0 || p.smooth_post > MAX_SCULPT_STROKE_SMOOTH_POST) return false;
	return true;
}

fn Vec3d stroke_eval_catmull_rom(Vec3d p0, Vec3d p1, Vec3d p2, Vec3d p3, double u) @local
{
	double dist12 = (p2 - p1).length();
	if (dist12 <= 1e-15) return p1;

	double d12 = math::sqrt(dist12);
	double dist01 = (p1 - p0).length();
	double dist23 = (p3 - p2).length();
	double d01 = dist01 > 1e-15 ? math::sqrt(dist01) : d12;
	double d23 = dist23 > 1e-15 ? math::sqrt(dist23) : d12;

	double t0 = 0.0;
	double t1 = d01;
	double t2 = t1 + d12;
	double t3 = t2 + d23;
	double t = t1 + u * d12;

	Vec3d a1 = p0 * ((t1 - t) / (t1 - t0)) + p1 * ((t - t0) / (t1 - t0));
	Vec3d a2 = p1 * ((t2 - t) / (t2 - t1)) + p2 * ((t - t1) / (t2 - t1));
	Vec3d a3 = p2 * ((t3 - t) / (t3 - t2)) + p3 * ((t - t2) / (t3 - t2));

	Vec3d b1 = a1 * ((t2 - t) / (t2 - t0)) + a2 * ((t - t0) / (t2 - t0));
	Vec3d b2 = a2 * ((t3 - t) / (t3 - t1)) + a3 * ((t - t1) / (t3 - t1));

	return b1 * ((t2 - t) / (t2 - t1)) + b2 * ((t - t1) / (t2 - t1));
}

fn Vec3d[]? build_stroke_curve(
	Vec3d[] clean,
	double radius,
	double spacing,
	bool smooth_curve,
	bool needs_stations) @local
{
	double chord_len = 0.0;
	for (sz i = 0; i + 1 < clean.len; i++)
	{
		chord_len += (clean[i + 1] - clean[i]).length();
	}
	if (chord_len <= 1e-12) return INVALID_SCULPT_ARGS~;

	double eff_step = spacing > 0.0 ? spacing : (0.25 * radius);
	double eval_step = math::min(eff_step, 0.25 * radius);
	sz target_segs = (sz)math::ceil(chord_len / math::max(eval_step, 1e-6));

	if (smooth_curve && clean.len >= 3)
	{
		sz min_segs = math::max(clean.len * 8, (sz)24);
		if (target_segs < min_segs) target_segs = min_segs;
		if (target_segs > (sz)MAX_SCULPT_STROKE_SAMPLES) target_segs = (sz)MAX_SCULPT_STROKE_SAMPLES;

		sz num_spans = clean.len - 1;
		sz dense_segs = math::max(target_segs * 4, num_spans * 8);
		if (dense_segs > (sz)MAX_SCULPT_STROKE_SAMPLES * 4) dense_segs = (sz)MAX_SCULPT_STROKE_SAMPLES * 4;
		Vec3d[] dense = alloc::new_array(tmem, Vec3d, dense_segs + 1);
		dense[0] = clean[0];
		dense[dense_segs] = clean[clean.len - 1];

		for (sz k = 1; k < dense_segs; k++)
		{
			double s = ((double)k / (double)dense_segs) * (double)num_spans;
			sz span = (sz)math::floor(s);
			double u = s - (double)span;
			if (span >= num_spans)
			{
				span = num_spans - 1;
				u = 1.0;
			}
			Vec3d p1 = clean[span];
			Vec3d p2 = clean[span + 1];
			Vec3d p0 = span == 0 ? (p1 + (p1 - p2)) : clean[span - 1];
			Vec3d p3 = (span + 2 >= clean.len) ? (p2 + (p2 - p1)) : clean[span + 2];
			dense[k] = stroke_eval_catmull_rom(p0, p1, p2, p3, u);
		}

		double[] cum = alloc::new_array(tmem, double, dense_segs + 1);
		cum[0] = 0.0;
		for (sz k = 0; k < dense_segs; k++)
		{
			cum[k + 1] = cum[k] + (dense[k + 1] - dense[k]).length();
		}
		double total_len = cum[dense_segs];
		if (total_len <= 1e-12) return INVALID_SCULPT_ARGS~;

		Vec3d[] out = alloc::new_array(tmem, Vec3d, target_segs + 1);
		out[0] = clean[0];
		out[target_segs] = clean[clean.len - 1];
		sz seg = 0;
		for (sz i = 1; i < target_segs; i++)
		{
			double s = total_len * ((double)i / (double)target_segs);
			while (seg + 1 < dense_segs && cum[seg + 1] < s) seg++;
			double seg_len = cum[seg + 1] - cum[seg];
			double t = seg_len > 1e-15 ? (s - cum[seg]) / seg_len : 0.0;
			out[i] = dense[seg] * (1.0 - t) + dense[seg + 1] * t;
		}
		return out;
	}

	if (!needs_stations || target_segs <= clean.len - 1)
	{
		Vec3d[] out = alloc::new_array(tmem, Vec3d, clean.len);
		out[..] = clean[..];
		return out;
	}

	// Resample linear polyline by arc length so local plane fits stay dense along long straight segments.
	if (target_segs > (sz)MAX_SCULPT_STROKE_SAMPLES) target_segs = (sz)MAX_SCULPT_STROKE_SAMPLES;
	double[] cum = alloc::new_array(tmem, double, clean.len);
	cum[0] = 0.0;
	for (sz i = 0; i + 1 < clean.len; i++) cum[i + 1] = cum[i] + (clean[i + 1] - clean[i]).length();

	Vec3d[] out = alloc::new_array(tmem, Vec3d, target_segs + 1);
	out[0] = clean[0];
	out[target_segs] = clean[clean.len - 1];
	sz seg = 0;
	for (sz i = 1; i < target_segs; i++)
	{
		double s = chord_len * ((double)i / (double)target_segs);
		while (seg + 1 < clean.len - 1 && cum[seg + 1] < s) seg++;
		double seg_len = cum[seg + 1] - cum[seg];
		double t = seg_len > 1e-15 ? (s - cum[seg]) / seg_len : 0.0;
		out[i] = clean[seg] * (1.0 - t) + clean[seg + 1] * t;
	}
	return out;
}

fn double stroke_taper_weight(double u, double taper) @local @inline
{
	if (taper <= 1e-12) return 1.0;
	if (u <= 0.0 || u >= 1.0) return 0.0;
	if (u < taper) return smoothstep_d(0.0, taper, u);
	if (u > 1.0 - taper) return smoothstep_d(0.0, taper, 1.0 - u);
	return 1.0;
}

fn void stroke_closest_on_curve(
	Vec3d p,
	Vec3d[] curve,
	double[] arc,
	double total_len,
	Vec3d* out_q,
	double* out_dist,
	double* out_u,
	sz* out_seg,
	double* out_t) @local
{
	double best_d2 = double::max;
	Vec3d best_q = curve[0];
	sz best_seg = 0;
	double best_t = 0.0;

	for (sz i = 0; i + 1 < curve.len; i++)
	{
		Vec3d a = curve[i];
		Vec3d b = curve[i + 1];
		Vec3d ab = b - a;
		double ab2 = ab.dot(ab);
		double t = ab2 > 1e-24 ? math::clamp((p - a).dot(ab) / ab2, 0.0, 1.0) : 0.0;
		Vec3d q = a + ab * t;
		Vec3d diff = p - q;
		double d2 = diff.dot(diff);
		if (d2 < best_d2)
		{
			best_d2 = d2;
			best_q = q;
			best_seg = i;
			best_t = t;
		}
	}

	*out_q = best_q;
	*out_dist = math::sqrt(best_d2);
	double seg_len = arc[best_seg + 1] - arc[best_seg];
	*out_u = total_len > 1e-15 ? math::clamp((arc[best_seg] + best_t * seg_len) / total_len, 0.0, 1.0) : 0.0;
	*out_seg = best_seg;
	*out_t = best_t;
}

fn Vec3d stroke_eval_displacement(
	SculptStrokeParams params,
	Vec3d p,
	Vec3d vn,
	Vec3d q,
	double dist,
	sz seg,
	double seg_t,
	Vec3d[] plane_c,
	Vec3d[] plane_n) @local
{
	switch (params.kind)
	{
		case DRAW:
			return vn * params.amount;

		case CLAY:
		{
			Vec3d pc = plane_c[seg] * (1.0 - seg_t) + plane_c[seg + 1] * seg_t;
			Vec3d pn = kmath::vec3d_safe_norm(plane_n[seg] * (1.0 - seg_t) + plane_n[seg + 1] * seg_t);
			if (pn.dot(pn) <= 0.5) pn = vn;
			double h = (p - pc).dot(pn);
			return pn * (params.amount - h);
		}

		case FLATTEN:
		{
			Vec3d pc = plane_c[seg] * (1.0 - seg_t) + plane_c[seg + 1] * seg_t;
			Vec3d pn = kmath::vec3d_safe_norm(plane_n[seg] * (1.0 - seg_t) + plane_n[seg + 1] * seg_t);
			if (pn.dot(pn) <= 0.5) pn = vn;
			double h = (p - pc).dot(pn);
			return pn * (-math::clamp(h, -params.amount, params.amount));
		}

		case SCRAPE:
		{
			Vec3d pc = plane_c[seg] * (1.0 - seg_t) + plane_c[seg + 1] * seg_t;
			Vec3d pn = kmath::vec3d_safe_norm(plane_n[seg] * (1.0 - seg_t) + plane_n[seg + 1] * seg_t);
			if (pn.dot(pn) <= 0.5) pn = vn;
			double h = (p - pc).dot(pn);
			if (h <= 0.0) return { 0.0, 0.0, 0.0 };
			return pn * (-math::min(h, params.amount));
		}

		case PINCH:
		{
			Vec3d rel = q - p;
			Vec3d tang = rel - vn * rel.dot(vn);
			double tlen = math::sqrt(tang.dot(tang));
			if (tlen <= 1e-12) return { 0.0, 0.0, 0.0 };
			double step = math::min(tlen * 0.75, params.amount);
			return tang * (step / tlen);
		}

		case CREASE:
		{
			Vec3d normal_disp = -vn * params.amount;
			Vec3d rel = q - p;
			Vec3d tang = rel - vn * rel.dot(vn);
			double tlen = math::sqrt(tang.dot(tang));
			if (tlen <= 1e-12 || dist <= 1e-12) return normal_disp;
			double step = math::min(tlen * 0.65, math::abs(params.amount) * 0.65);
			return normal_disp + tang * (step / tlen);
		}
	}
}

<*
 Sweep a continuous sculpt stroke along a 3D polyline or Catmull-Rom spline in place.

 Evaluates each vertex against the continuous sampled curve (distance `d`, arc parameter `u`,
 and smooth endpoint tapering) so strokes produce uniform-depth ridges, grooves, clay strips,
 bevels, or pinches with zero stamp-overlap bumps.

 @param [&inout] m : "Mesh to sculpt in place"
 @param [in] points : "3D guide control points (`points.len >= 2`, finite)"
 @param params : "Brush kind, amplitude, radius, taper, falloff, symmetry, curve smoothing, and mask"
 @require m != null : "Mesh must not be null"

 @return? INVALID_SCULPT_ARGS
*>
fn void? op_sculpt_stroke(
	PolyMesh* m,
	Vec3d[] points,
	SculptStrokeParams params = DEFAULT_SCULPT_STROKE_PARAMS) => @pool()
{
	if (!sculpt_stroke_params_valid(points, params)) return INVALID_SCULPT_ARGS~;

	Vec3d[] clean = alloc::new_array(tmem, Vec3d, points.len);
	sz clean_count = 0;
	double max_abs_x = 0.0;
	foreach (pt : points)
	{
		if (clean_count > 0 && (pt - clean[clean_count - 1]).length_sq() <= 1e-24) continue;
		clean[clean_count++] = pt;
		double ax = math::abs(pt.x);
		if (ax > max_abs_x) max_abs_x = ax;
	}
	if (clean_count < 2) return INVALID_SCULPT_ARGS~;

	bool needs_stations = params.kind == CLAY || params.kind == FLATTEN || params.kind == SCRAPE;
	Vec3d[] curve_r = build_stroke_curve(
		clean[:clean_count], params.radius, params.spacing, params.smooth_curve, needs_stations)!;

	sz nv = m.verts.len();
	if (nv == 0 || m.faces.len() == 0) return;
	if (params.amount == 0.0 && params.kind != CLAY) return;

	double[] face_w = alloc::new_array(tmem, double, nv);
	if (!compute_face_vert_weights(m, params.faces, face_w)) return;

	Vec3d[] vnormals = alloc::new_array(tmem, Vec3d, nv);
	compute_smooth_vertex_normals(m, vnormals);

	sz k = curve_r.len;
	double[] arc = alloc::new_array(tmem, double, k);
	arc[0] = 0.0;
	for (sz i = 0; i + 1 < k; i++) arc[i + 1] = arc[i] + (curve_r[i + 1] - curve_r[i]).length();
	double total_len = arc[k - 1];
	if (total_len <= 1e-12) return INVALID_SCULPT_ARGS~;

	bool has_mirror = params.mirror_x && max_abs_x > 1e-6;
	Vec3d[] curve_l = {};
	if (has_mirror)
	{
		curve_l = alloc::new_array(tmem, Vec3d, k);
		foreach (i, pt : curve_r) curve_l[i] = { -pt.x, pt.y, pt.z };
	}

	Vec3d[] plane_cr = {};
	Vec3d[] plane_nr = {};
	Vec3d[] plane_cl = {};
	Vec3d[] plane_nl = {};
	if (needs_stations)
	{
		plane_cr = alloc::new_array(tmem, Vec3d, k);
		plane_nr = alloc::new_array(tmem, Vec3d, k);
		for (sz i = 0; i < k; i++)
		{
			Vec3d pc;
			Vec3d pn;
			if (!sculpt_fit_local_plane(m, curve_r[i], params.radius, params.falloff, face_w, vnormals, &pc, &pn))
			{
				pc = curve_r[i];
				pn = { 0.0, 0.0, 0.0 };
			}
			if (params.mirror_x && !has_mirror)
			{
				if (math::abs(pc.x) <= 1e-9) pc.x = 0.0;
				Vec3d n_sym = kmath::vec3d_safe_norm((Vec3d){ 0.0, pn.y, pn.z });
				if (n_sym.dot(n_sym) > 0.5) pn = n_sym;
			}
			plane_cr[i] = pc;
			plane_nr[i] = pn;
		}
		if (has_mirror)
		{
			plane_cl = alloc::new_array(tmem, Vec3d, k);
			plane_nl = alloc::new_array(tmem, Vec3d, k);
			for (sz i = 0; i < k; i++)
			{
				plane_cl[i] = { -plane_cr[i].x, plane_cr[i].y, plane_cr[i].z };
				plane_nl[i] = { -plane_nr[i].x, plane_nr[i].y, plane_nr[i].z };
			}
		}
	}

	Vec3d[] new_verts = alloc::new_array(tmem, Vec3d, nv);
	double[] touched_w = params.smooth_post > 0 ? alloc::new_array(tmem, double, nv) : {};

	for (sz vi = 0; vi < nv; vi++)
	{
		Vec3d orig = m.verts[vi];
		new_verts[vi] = orig;
		double fw = face_w[vi];
		if (fw <= 0.0) continue;

		Vec3d vn = vnormals[vi];
		if (vn.dot(vn) <= 1e-24) continue;

		Vec3d qr;
		double dr;
		double ur;
		sz segr;
		double tr;
		stroke_closest_on_curve(orig, curve_r, arc, total_len, &qr, &dr, &ur, &segr, &tr);
		double wr = falloff_weight(params.falloff, dr, params.radius) * stroke_taper_weight(ur, params.taper);

		double wl = 0.0;
		Vec3d ql = orig;
		double dl = double::max;
		double ul = 0.0;
		sz segl = 0;
		double tl = 0.0;
		if (has_mirror)
		{
			stroke_closest_on_curve(orig, curve_l, arc, total_len, &ql, &dl, &ul, &segl, &tl);
			wl = falloff_weight(params.falloff, dl, params.radius) * stroke_taper_weight(ul, params.taper);
		}

		if (wr <= 0.0 && wl <= 0.0) continue;

		Vec3d accum = { 0.0, 0.0, 0.0 };
		if (wr > 0.0)
		{
			accum += stroke_eval_displacement(params, orig, vn, qr, dr, segr, tr, plane_cr, plane_nr) * wr;
		}
		if (wl > 0.0)
		{
			accum += stroke_eval_displacement(params, orig, vn, ql, dl, segl, tl, plane_cl, plane_nl) * wl;
		}

		double w_sum = wr + wl;
		double w_union = has_mirror ? combine_mirror_weights(wr, wl) : wr;
		if (w_sum <= 0.0 || w_union <= 0.0) continue;

		new_verts[vi] = orig + accum * (w_union / w_sum * fw);
		if (params.mirror_x && math::abs(orig.x) <= 1e-7) new_verts[vi].x = 0.0;
		if (params.smooth_post > 0) touched_w[vi] = w_union * fw;
	}

	if (params.smooth_post > 0)
	{
		SculptAdjacency adj_data = sculpt_build_adjacency(m);
		bool[] is_x0 = alloc::new_array(tmem, bool, nv);
		if (params.mirror_x)
		{
			for (sz vi = 0; vi < nv; vi++)
			{
				if (math::abs(m.verts[vi].x) <= 1e-7) is_x0[vi] = true;
			}
		}
		sculpt_taubin_passes(new_verts, &adj_data, touched_w, 0.45, params.smooth_post, params.mirror_x, is_x0);
	}

	m.verts.array_view()[..] = new_verts[..];
}

// --- Region-Masked Mesh Filters (`op_mesh_filter`) ---

fn bool mesh_filter_params_valid(MeshFilterParams p) @local @inline
{
	int kind_ord = (int)p.kind.ordinal;
	if (kind_ord < 0 || kind_ord >= (int)MeshFilterKind::len) return false;
	if (!math::is_finite(p.strength)) return false;
	if (p.kind != INFLATE && (p.strength < 0.0 || p.strength > 1.0)) return false;
	if (p.iters < 1 || p.iters > MAX_SCULPT_SMOOTH_ITERS) return false;
	if (!math::is_finite(p.feather) || p.feather < 0.0) return false;
	return true;
}

<*
 Apply a region-masked global/local mesh filter (`SMOOTH`, `RELAX`, `INFLATE`, `SHARPEN`, or `FLATTEN`)
 to `m` in place, with optional metric boundary feathering and X-mirror symmetry.

 @param [&inout] m : "Mesh to filter in place"
 @param params : "Filter kind, strength, iteration count, face selector, feather width, and symmetry"
 @require m != null : "Mesh must not be null"

 @return? INVALID_SCULPT_ARGS
*>
fn void? op_mesh_filter(
	PolyMesh* m,
	MeshFilterParams params = DEFAULT_MESH_FILTER_PARAMS) => @pool()
{
	if (!mesh_filter_params_valid(params)) return INVALID_SCULPT_ARGS~;

	sz nv = m.verts.len();
	if (nv == 0 || m.faces.len() == 0 || params.strength == 0.0) return;

	SculptAdjacency adj_data = sculpt_build_adjacency(m);
	double[] weights = alloc::new_array(tmem, double, nv);
	if (!sculpt_compute_feathered_weights(m, params.faces, params.feather, params.mirror_x, false, &adj_data, weights))
	{
		return;
	}

	bool[] is_x0 = alloc::new_array(tmem, bool, nv);
	sz[] twins = {};
	if (params.mirror_x)
	{
		twins = alloc::new_array(tmem, sz, nv);
		sculpt_find_x_twins(m, 1e-6, twins);
		for (sz vi = 0; vi < nv; vi++)
		{
			if (math::abs(m.verts[vi].x) <= 1e-7) is_x0[vi] = true;
		}
	}

	Vec3d[] cur = alloc::new_array(tmem, Vec3d, nv);
	cur[..] = m.verts.array_view()[..];

	if (params.kind == SMOOTH)
	{
		sculpt_taubin_passes(cur, &adj_data, weights, params.strength, params.iters, params.mirror_x, is_x0);
	}
	else
	{
		Vec3d[] nxt = alloc::new_array(tmem, Vec3d, nv);
		Vec3d[] vnorms = alloc::new_array(tmem, Vec3d, nv);

		double inflate_step = params.strength / (double)params.iters;

		for (int it = 0; it < params.iters; it++)
		{
			compute_smooth_vertex_normals_from(m, cur, vnorms);

			for (sz vi = 0; vi < nv; vi++)
			{
				double w = weights[vi];
				if (w <= 0.0)
				{
					nxt[vi] = cur[vi];
					continue;
				}

				Vec3d n = vnorms[vi];
				if (params.kind == INFLATE)
				{
					Vec3d p = cur[vi] + n * (inflate_step * w);
					if (params.mirror_x && is_x0[vi]) p.x = 0.0;
					nxt[vi] = p;
					continue;
				}

				uint d = adj_data.deg[vi];
				if (adj_data.is_boundary[vi] || d == 0 || n.dot(n) <= 0.5)
				{
					nxt[vi] = cur[vi];
					continue;
				}

				sz start = adj_data.adj_off[vi];
				sz end = adj_data.adj_off[vi + 1];
				Vec3d nb_sum = { 0.0, 0.0, 0.0 };
				double edge_sum = 0.0;
				for (sz j = start; j < end; j++)
				{
					Vec3d nb_p = cur[adj_data.adj[j]];
					nb_sum += nb_p;
					edge_sum += (nb_p - cur[vi]).length();
				}
				Vec3d avg_p = nb_sum / (double)d;

				Vec3d p_new = cur[vi];
				switch (params.kind)
				{
					case RELAX:
					{
						Vec3d lap = avg_p - cur[vi];
						Vec3d tang = lap - n * lap.dot(n);
						p_new = cur[vi] + tang * (0.5 * params.strength * w);
					}
					case FLATTEN:
					{
						Vec3d n_sum = n;
						for (sz j = start; j < end; j++) n_sum += vnorms[adj_data.adj[j]];
						Vec3d n_avg = kmath::vec3d_safe_norm(n_sum);
						if (n_avg.dot(n_avg) <= 0.5) n_avg = n;
						double h = (cur[vi] - avg_p).dot(n_avg);
						p_new = cur[vi] - n_avg * (h * 0.5 * params.strength * w);
					}
					case SHARPEN:
					{
						double avg_edge = edge_sum / (double)d;
						Vec3d lap = avg_p - cur[vi];
						double raw_push = -lap.dot(n) * (0.25 * params.strength);
						double max_push = avg_edge * 0.25 * params.strength;
						double clamped_push = math::clamp(raw_push, -max_push, max_push);
						p_new = cur[vi] + n * (clamped_push * w);
					}
					case SMOOTH:
					case INFLATE:
						break;
				}
				if (params.mirror_x && is_x0[vi]) p_new.x = 0.0;
				nxt[vi] = p_new;
			}

			if (params.mirror_x)
			{
				for (sz vi = 0; vi < nv; vi++)
				{
					sz tw = twins[vi];
					if (tw > vi && twins[tw] == vi)
					{
						Vec3d mir = { -nxt[tw].x, nxt[tw].y, nxt[tw].z };
						Vec3d sym = (nxt[vi] + mir) * 0.5;
						nxt[vi] = sym;
						nxt[tw] = { -sym.x, sym.y, sym.z };
					}
				}
			}

			Vec3d[] tmp = cur;
			cur = nxt;
			nxt = tmp;
		}
	}

	if (params.mirror_x)
	{
		for (sz vi = 0; vi < nv; vi++)
		{
			sz tw = twins[vi];
			if (tw > vi && twins[tw] == vi)
			{
				Vec3d mir = { -cur[tw].x, cur[tw].y, cur[tw].z };
				Vec3d sym = (cur[vi] + mir) * 0.5;
				cur[vi] = sym;
				cur[tw] = { -sym.x, sym.y, sym.z };
			}
			if (is_x0[vi]) cur[vi].x = 0.0;
		}
	}

	m.verts.array_view()[..] = cur[..];
}
