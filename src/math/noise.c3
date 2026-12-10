<*
 Deterministic 3D object-space procedural noise primitives.

 Evaluating noise in 3D object space eliminates UV chart seam discontinuities across
 unwrapped game assets. Matches the deterministic hash and gradient formulas proven in
 `sculta-tex`.
*>
module kiln::kmath;

import std::math;
import std::math::vector;

fn uint hash3_u32(int x, int y, int z, uint seed) @private @inline
{
	uint h = (uint)x * 374_761_393u
		+ (uint)y * 668_265_263u
		+ (uint)z * 2_147_483_647u
		+ seed * 1_597_334_677u;
	h = (h ^ (h >> 13)) * 1_274_126_177u;
	return h ^ (h >> 16);
}

fn float hash3_f32(int x, int y, int z, uint seed) @private @inline
{
	return (float)(hash3_u32(x, y, z, seed) & 0x00FF_FFFFu) * (1.0f / 16_777_216.0f);
}

fn float fade_f32(float t) @private @inline => t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f);

fn float grad3_f32(uint hash, float x, float y, float z) @private @inline
{
	switch (hash & 15u)
	{
		case 0: return x + y;
		case 1: return -x + y;
		case 2: return x - y;
		case 3: return -x - y;
		case 4: return x + z;
		case 5: return -x + z;
		case 6: return x - z;
		case 7: return -x - z;
		case 8: return y + z;
		case 9: return -y + z;
		case 10: return y - z;
		case 11: return -y - z;
		case 12: return x + y;
		case 13: return -x + y;
		case 14: return -y + z;
		default: return -y - z;
	}
}

<*
 Linear interpolation between `a` and `b`.
 @param a : "Start value"
 @param b : "End value"
 @param t : "Blend factor"
 @return "Interpolated value"
*>
fn float lerp_f(float a, float b, float t) @inline => a + (b - a) * t;

<*
 Hermite smoothstep supporting both ascending (`edge0 < edge1`) and descending (`edge0 > edge1`) ramps.
 @param edge0 : "Lower or start edge"
 @param edge1 : "Upper or end edge"
 @param x : "Input value"
 @return "Smoothly clamped value in [0, 1]"
*>
fn float smoothstep_f(float edge0, float edge1, float x) @inline
{
	float denom = edge1 - edge0;
	if (math::abs(denom) < 1e-8f) return x >= edge1 ? 1.0f : 0.0f;
	float t = math::clamp((x - edge0) / denom, 0.0f, 1.0f);
	return t * t * (3.0f - 2.0f * t);
}

<*
 Step function returning `1` when `x >= edge` and `0` otherwise.
 @param edge : "Threshold"
 @param x : "Input value"
 @return "0.0 or 1.0"
*>
fn float step_f(float edge, float x) @inline => x >= edge ? 1.0f : 0.0f;

<*
 Fractional part `x - floor(x)` in `[0, 1)`.
 @param x : "Input value"
 @return "Fractional part"
*>
fn float fract_f(float x) @inline => x - math::floor(x);

<*
 Smooth 3D Perlin gradient noise returning values approximately in `[-1, 1]`.
 @param p : "3D sample coordinate"
 @param seed : "Deterministic hash seed"
 @return "Signed noise sample"
*>
fn float perlin3(Vec3f p, uint seed = 0)
{
	int xi = (int)math::floor(p.x);
	int yi = (int)math::floor(p.y);
	int zi = (int)math::floor(p.z);
	float xf = p.x - (float)xi;
	float yf = p.y - (float)yi;
	float zf = p.z - (float)zi;

	float u = fade_f32(xf);
	float v = fade_f32(yf);
	float w = fade_f32(zf);

	float g000 = grad3_f32(hash3_u32(xi,     yi,     zi,     seed), xf,        yf,        zf);
	float g100 = grad3_f32(hash3_u32(xi + 1, yi,     zi,     seed), xf - 1.0f, yf,        zf);
	float g010 = grad3_f32(hash3_u32(xi,     yi + 1, zi,     seed), xf,        yf - 1.0f, zf);
	float g110 = grad3_f32(hash3_u32(xi + 1, yi + 1, zi,     seed), xf - 1.0f, yf - 1.0f, zf);
	float g001 = grad3_f32(hash3_u32(xi,     yi,     zi + 1, seed), xf,        yf,        zf - 1.0f);
	float g101 = grad3_f32(hash3_u32(xi + 1, yi,     zi + 1, seed), xf - 1.0f, yf,        zf - 1.0f);
	float g011 = grad3_f32(hash3_u32(xi,     yi + 1, zi + 1, seed), xf,        yf - 1.0f, zf - 1.0f);
	float g111 = grad3_f32(hash3_u32(xi + 1, yi + 1, zi + 1, seed), xf - 1.0f, yf - 1.0f, zf - 1.0f);

	float x00 = lerp_f(g000, g100, u);
	float x10 = lerp_f(g010, g110, u);
	float x01 = lerp_f(g001, g101, u);
	float x11 = lerp_f(g011, g111, u);
	float y0 = lerp_f(x00, x10, v);
	float y1 = lerp_f(x01, x11, v);
	return lerp_f(y0, y1, w);
}

<*
 3D Perlin gradient noise remapped to `[0, 1]`.
 @param p : "3D sample coordinate"
 @param seed : "Deterministic hash seed"
 @return "Noise value in [0, 1]"
*>
fn float perlin3_01(Vec3f p, uint seed = 0) @inline
{
	return math::clamp(perlin3(p, seed) * 0.5f + 0.5f, 0.0f, 1.0f);
}

<*
 Multi-octave 3D Fractal Brownian Motion returning values in `[0, 1]`.
 @param p : "3D sample coordinate"
 @param octaves : "Octave count (clamped to 1..8)"
 @param seed : "Deterministic hash seed"
 @return "FBM value in [0, 1]"
*>
fn float fbm3(Vec3f p, int octaves = 4, uint seed = 0)
{
	int count = math::clamp(octaves, 1, 8);
	float sum = 0.0f;
	float amp = 0.5f;
	float norm = 0.0f;
	float freq = 1.0f;
	for (int i = 0; i < count; i++)
	{
		sum += amp * perlin3_01(p * freq, seed + (uint)i * 1013u);
		norm += amp;
		amp *= 0.5f;
		freq *= 2.03f;
	}
	return norm > 0.0f ? math::clamp(sum / norm, 0.0f, 1.0f) : 0.5f;
}

<*
 Ridged multifractal 3D noise in `[0, 1]` with sharp crest peaks (great for chipped paint & stone veins).
 @param p : "3D sample coordinate"
 @param octaves : "Octave count (clamped to 1..8)"
 @param seed : "Deterministic hash seed"
 @return "Ridged noise in [0, 1]"
*>
fn float ridged3(Vec3f p, int octaves = 4, uint seed = 0)
{
	int count = math::clamp(octaves, 1, 8);
	float sum = 0.0f;
	float amp = 0.5f;
	float norm = 0.0f;
	float freq = 1.0f;
	for (int i = 0; i < count; i++)
	{
		float n = 1.0f - math::abs(perlin3(p * freq, seed + (uint)i * 1319u));
		sum += amp * (n * n);
		norm += amp;
		amp *= 0.5f;
		freq *= 2.05f;
	}
	return norm > 0.0f ? math::clamp(sum / norm, 0.0f, 1.0f) : 0.0f;
}

<*
 Domain-warped 3D FBM noise in `[0, 1]` for organic swirls, Damascus metal, and fluid patina.
 @param p : "3D sample coordinate"
 @param warp : "Domain distortion amplitude"
 @param octaves : "Octave count (clamped to 1..8)"
 @param seed : "Deterministic hash seed"
 @return "Warped FBM value in [0, 1]"
*>
fn float warped_fbm3(Vec3f p, float warp = 0.65f, int octaves = 4, uint seed = 0)
{
	Vec3f q = {
		fbm3(p + (Vec3f){ 1.7f, 9.2f, 3.1f }, 3, seed + 17u) - 0.5f,
		fbm3(p + (Vec3f){ 8.3f, 2.8f, 5.4f }, 3, seed + 53u) - 0.5f,
		fbm3(p + (Vec3f){ 4.1f, 6.7f, 9.5f }, 3, seed + 97u) - 0.5f,
	};
	return fbm3(p + q * (warp * 2.0f), octaves, seed + 193u);
}

<*
 3D Worley / Voronoi cellular noise returning `{ f1, f2 - f1 }` (nearest distance and cell-border distance).
 @param p : "3D sample coordinate"
 @param seed : "Deterministic hash seed"
 @return "Vec2f where `.x` is F1 distance and `.y` is F2 - F1 edge distance"
*>
fn Vec2f worley3(Vec3f p, uint seed = 0)
{
	int ix = (int)math::floor(p.x);
	int iy = (int)math::floor(p.y);
	int iz = (int)math::floor(p.z);
	float f1 = 1e9f;
	float f2 = 1e9f;

	for (int dz = -1; dz <= 1; dz++)
	{
		for (int dy = -1; dy <= 1; dy++)
		{
			for (int dx = -1; dx <= 1; dx++)
			{
				int cx = ix + dx;
				int cy = iy + dy;
				int cz = iz + dz;
				Vec3f pt = {
					(float)cx + hash3_f32(cx, cy, cz, seed + 11u),
					(float)cy + hash3_f32(cx, cy, cz, seed + 37u),
					(float)cz + hash3_f32(cx, cy, cz, seed + 73u),
				};
				Vec3f diff = pt - p;
				float d2 = diff.dot(diff);
				if (d2 < f1)
				{
					f2 = f1;
					f1 = d2;
				}
				else if (d2 < f2)
				{
					f2 = d2;
				}
			}
		}
	}

	float d1 = math::sqrt(f1);
	float d2 = math::sqrt(f2);
	return { math::clamp(d1, 0.0f, 1.0f), math::clamp(d2 - d1, 0.0f, 1.0f) };
}

<*
 3D Worley cellular edge mask peaking at `1` along cell borders and `0` in cell centers.
 @param p : "3D sample coordinate"
 @param seed : "Deterministic hash seed"
 @return "Edge intensity in [0, 1]"
*>
fn float worley_edge3(Vec3f p, uint seed = 0) @inline
{
	Vec2f w = worley3(p, seed);
	return 1.0f - smoothstep_f(0.0f, 0.14f, w.y);
}

<*
 3D Worley / Voronoi cell query returning `{ f2 - f1, cell_hash }`.
 Useful for per-stone, per-tile, or per-panel color and roughness variation paired with crack edges.
 @param p : "3D sample coordinate"
 @param seed : "Deterministic hash seed"
 @return "Vec2f where `.x` is F2 - F1 border distance in [0, 1] and `.y` is deterministic cell hash in [0, 1]"
*>
fn Vec2f worley_cell3(Vec3f p, uint seed = 0)
{
	int ix = (int)math::floor(p.x);
	int iy = (int)math::floor(p.y);
	int iz = (int)math::floor(p.z);
	float f1 = 1e9f;
	float f2 = 1e9f;
	int best_x = ix;
	int best_y = iy;
	int best_z = iz;

	for (int dz = -1; dz <= 1; dz++)
	{
		for (int dy = -1; dy <= 1; dy++)
		{
			for (int dx = -1; dx <= 1; dx++)
			{
				int cx = ix + dx;
				int cy = iy + dy;
				int cz = iz + dz;
				Vec3f pt = {
					(float)cx + hash3_f32(cx, cy, cz, seed + 11u),
					(float)cy + hash3_f32(cx, cy, cz, seed + 37u),
					(float)cz + hash3_f32(cx, cy, cz, seed + 73u),
				};
				Vec3f diff = pt - p;
				float d2 = diff.dot(diff);
				if (d2 < f1)
				{
					f2 = f1;
					f1 = d2;
					best_x = cx;
					best_y = cy;
					best_z = cz;
				}
				else if (d2 < f2)
				{
					f2 = d2;
				}
			}
		}
	}

	float d1 = math::sqrt(f1);
	float d2 = math::sqrt(f2);
	float cell_hash = hash3_f32(best_x, best_y, best_z, seed + 199u);
	return { math::clamp(d2 - d1, 0.0f, 1.0f), cell_hash };
}

<*
 Vertical gravity weathering streak mask running downward in `-Y` (rain stains, rust runs, patina drips).
 @param p : "3D world/object sample coordinate in Y-up space"
 @param scale : "Horizontal streak density multiplier (> 0)"
 @param length : "Vertical streak elongation factor (> 0; larger = longer drips)"
 @param seed : "Deterministic hash seed"
 @return "Drip intensity in [0, 1]"
*>
fn float drips3(Vec3f p, float scale = 4.0f, float length = 1.0f, uint seed = 0)
{
	float sc = scale > 1e-4f ? scale : 4.0f;
	float len_inv = 1.0f / math::max(0.15f, length);
	// Slight horizontal domain warp prevents ruler-straight artificial vertical bands.
	float wx = (fbm3(p * (sc * 0.45f) + (Vec3f){ 2.1f, 0.7f, 4.3f }, 2, seed + 811u) - 0.5f) * 0.35f;
	float wz = (fbm3(p * (sc * 0.45f) + (Vec3f){ 6.7f, 3.1f, 1.9f }, 2, seed + 907u) - 0.5f) * 0.35f;

	Vec3f q1 = { (p.x + wx) * sc, p.y * sc * 0.16f * len_inv, (p.z + wz) * sc };
	Vec3f q2 = { (p.x - wz * 0.6f) * (sc * 2.1f), p.y * sc * 0.28f * len_inv, (p.z + wx * 0.6f) * (sc * 2.1f) };

	float broad = smoothstep_f(0.42f, 0.84f, ridged3(q1, 3, seed + 1013u));
	float fine = smoothstep_f(0.50f, 0.90f, ridged3(q2, 2, seed + 1109u));
	float breakup = smoothstep_f(0.28f, 0.78f, fbm3(p * (sc * 0.30f) + (Vec3f){ 0.0f, p.y * 0.35f * len_inv, 0.0f }, 3, seed + 1217u));
	return math::clamp((broad * 0.65f + fine * 0.55f) * breakup, 0.0f, 1.0f);
}

<*
 Anisotropic directional brushed grain noise in `[0, 1]`.
 @param p : "3D sample coordinate"
 @param scale : "Per-axis stretch scale (e.g. `{ 6, 48, 48 }` for streaks along X)"
 @param seed : "Deterministic hash seed"
 @return "Brushed streak value in [0, 1]"
*>
fn float brushed3(Vec3f p, Vec3f scale, uint seed = 0)
{
	Vec3f sp = { p.x * scale.x, p.y * scale.y, p.z * scale.z };
	float a = fbm3(sp, 3, seed + 211u);
	float b = perlin3_01(sp * 2.1f + (Vec3f){ 3.1f, 7.4f, 1.9f }, seed + 307u);
	return math::clamp(a * 0.65f + b * 0.35f, 0.0f, 1.0f);
}

<* Clamped stroke geometry shared across curved scratch and fiber generators. *>
struct StrokeParams @private
{
	float length;
	float half_w;
	float waviness;
	float angle_rad;
	float angle_jitter;
}

<* Profile tuning constants separating crisp hairline scratches from soft organic fibers. *>
struct StrokeStyle @private
{
	float len_min;
	float len_span;
	float wave_scale;
	float width_scale;
	float taper_floor;
	float core_ratio;
	float inten_min;
	float inten_span;
}

const StrokeStyle SCRATCH_STYLE @private = {
	.len_min = 0.45f,
	.len_span = 0.65f,
	.wave_scale = 0.28f,
	.width_scale = 1.0f,
	.taper_floor = 0.25f,
	.core_ratio = 0.15f,
	.inten_min = 0.45f,
	.inten_span = 0.55f,
};

const StrokeStyle FIBER_STYLE @private = {
	.len_min = 0.60f,
	.len_span = 0.55f,
	.wave_scale = 0.34f,
	.width_scale = 1.60f,
	.taper_floor = 0.35f,
	.core_ratio = 0.0f,
	.inten_min = 0.40f,
	.inten_span = 0.45f,
};

const float[6] SCRATCH_LAYER_SCALES @private = { 1.0f, 1.11f, 1.23f, 1.37f, 1.51f, 1.67f };
const float[6] SCRATCH_OFF_U @private = { 0.0f, 13.37f, 29.71f, 47.19f, 61.83f, 79.41f };
const float[6] SCRATCH_OFF_V @private = { 0.0f, 19.63f, 37.29f, 53.81f, 71.17f, 89.59f };
const float[6] SCRATCH_UV_U @private = { 0.0f, 0.37f, 0.71f, 0.19f, 0.83f, 0.41f };
const float[6] SCRATCH_UV_V @private = { 0.0f, 0.63f, 0.29f, 0.81f, 0.17f, 0.59f };

const float[3] FIBER_LAYER_SCALES @private = { 1.0f, 1.17f, 1.39f };
const float[3] FIBER_OFF_U @private = { 0.0f, 17.43f, 41.79f };
const float[3] FIBER_OFF_V @private = { 0.0f, 23.81f, 59.17f };
const float[3] FIBER_UV_U @private = { 0.0f, 0.31f, 0.67f };
const float[3] FIBER_UV_V @private = { 0.0f, 0.57f, 0.19f };

<* Clamp and sanitize caller-supplied stroke parameters into safe 3x3-neighborhood bounds. *>
fn StrokeParams make_stroke_params(
	float length,
	float width,
	float waviness,
	float angle_deg,
	float angle_jitter,
	float default_len,
	float default_width,
	float default_wave,
	float default_jitter
) @private @inline
{
	float len = math::is_finite(length) ? math::clamp(length, 0.05f, 0.90f) : default_len;
	float wid = math::is_finite(width) ? math::clamp(width, 0.004f, 0.35f) : default_width;
	float wav = math::is_finite(waviness) ? math::clamp(waviness, 0.0f, 1.0f) : default_wave;
	float ang = math::is_finite(angle_deg) ? angle_deg * ((float)math::PI / 180.0f) : 0.0f;
	float jit = math::is_finite(angle_jitter) ? math::clamp(angle_jitter, 0.0f, 1.0f) : default_jitter;
	return {
		.length = len,
		.half_w = wid * 0.5f,
		.waviness = wav,
		.angle_rad = ang,
		.angle_jitter = jit,
	};
}

<* Evaluate one curved, tapered 2D stroke anchored in lattice cell `(cx, cy)` hashed by `(hx, hy)`. *>
fn float eval_cell_stroke(
	float u,
	float v,
	int cx,
	int cy,
	int hx,
	int hy,
	StrokeParams sp,
	StrokeStyle st,
	uint seed
) @private @inline
{
	// Keep cell centers inside [0.15, 0.85]^2 so strokes outside the 3x3 neighborhood stay >= 1.15 away.
	float ox = 0.15f + 0.70f * hash3_f32(hx, hy, 0, seed + 11u);
	float oy = 0.15f + 0.70f * hash3_f32(hx, hy, 0, seed + 37u);
	float du = u - ((float)cx + ox);
	float dv = v - ((float)cy + oy);

	float hl = hash3_f32(hx, hy, 0, seed + 131u);
	float half_len = math::min(0.90f, sp.length * (st.len_min + st.len_span * hl));
	float hw_r = hash3_f32(hx, hy, 0, seed + 199u);
	float wave_s = (hw_r * 2.0f - 1.0f) * sp.waviness * st.wave_scale * half_len;
	float eff_hw = sp.half_w * st.width_scale;

	// Circular pre-reject skips trig calls for cells outside the rotated stroke bounding box.
	float max_along = half_len + eff_hw;
	float max_perp = eff_hw + math::abs(wave_s) + 0.02f;
	if (du * du + dv * dv > max_along * max_along + max_perp * max_perp) return 0.0f;

	float ha = hash3_f32(hx, hy, 0, seed + 73u);
	float theta = sp.angle_rad + (ha * 2.0f - 1.0f) * (float)math::PI * sp.angle_jitter;
	float cs = math::cos(theta);
	float sn = math::sin(theta);

	float along = du * cs + dv * sn;
	if (math::abs(along) > max_along) return 0.0f;
	float perp = -du * sn + dv * cs;
	if (math::abs(perp) > max_perp) return 0.0f;

	float t = math::clamp(along / half_len, -1.0f, 1.0f);
	float taper = math::sqrt(math::max(0.0f, 1.0f - t * t));
	if (taper <= 1e-6f) return 0.0f;

	float curved_perp = perp - math::sin(t * (float)math::PI) * wave_s;
	float dx_end = along - t * half_len;
	float dist = math::sqrt(dx_end * dx_end + curved_perp * curved_perp);
	float hw = math::max(0.002f, eff_hw * (st.taper_floor + (1.0f - st.taper_floor) * taper));
	if (dist >= hw) return 0.0f;

	float hi = hash3_f32(hx, hy, 0, seed + 281u);
	float inten = st.inten_min + st.inten_span * hi;
	return smoothstep_f(hw, hw * st.core_ratio, dist) * taper * inten;
}

<* Single non-periodic 2D layer of curved tapered hairline scratches combined via `max`. *>
fn float scratch_layer_2d(float u, float v, StrokeParams sp, uint seed) @private
{
	int ix = (int)math::floor(u);
	int iy = (int)math::floor(v);
	float best = 0.0f;

	for (int dy = -1; dy <= 1; dy++)
	{
		int cy = iy + dy;
		for (int dx = -1; dx <= 1; dx++)
		{
			int cx = ix + dx;
			float s = eval_cell_stroke(u, v, cx, cy, cx, cy, sp, SCRATCH_STYLE, seed);
			if (s > best) best = s;
		}
	}
	return best;
}

<* Multi-layer non-periodic 2D curved hairline scratches combined via `max`. *>
fn float scratch_layers_2d(float u, float v, int count, StrokeParams sp, uint seed) @private
{
	float best = 0.0f;
	for (int l = 0; l < count; l++)
	{
		float ls = SCRATCH_LAYER_SCALES[l];
		float s = scratch_layer_2d(u * ls + SCRATCH_OFF_U[l], v * ls + SCRATCH_OFF_V[l], sp, seed + (uint)l * 1013u);
		if (s > best) best = s;
	}
	return best;
}

<* Single dense non-periodic 2D layer of overlapping curved organic fibers combined via screen blend. *>
fn float fiber_layer_2d(float u, float v, StrokeParams sp, uint seed) @private
{
	int ix = (int)math::floor(u);
	int iy = (int)math::floor(v);
	float acc = 0.0f;

	for (int dy = -1; dy <= 1; dy++)
	{
		int cy = iy + dy;
		for (int dx = -1; dx <= 1; dx++)
		{
			int cx = ix + dx;
			for (int k = 0; k < 3; k++)
			{
				float s = eval_cell_stroke(u, v, cx, cy, cx, cy, sp, FIBER_STYLE, seed + (uint)k * 419u);
				if (s > 0.0f) acc = 1.0f - (1.0f - acc) * (1.0f - s);
			}
		}
	}
	return acc;
}

<* Three-layer screen-blended non-periodic 2D curved micro-fiber mat. *>
fn float fiber_layers_2d(float u, float v, StrokeParams sp, uint seed) @private
{
	float acc = 0.0f;
	for (int l = 0; l < 3; l++)
	{
		float ls = FIBER_LAYER_SCALES[l];
		float f = fiber_layer_2d(u * ls + FIBER_OFF_U[l], v * ls + FIBER_OFF_V[l], sp, seed + (uint)l * 1511u);
		acc = 1.0f - (1.0f - acc) * (1.0f - f);
	}
	return acc;
}

<*
 Multi-layer 3D curved, tapered hairline scratch mask in `[0, 1]` with full geometric controls.

 Evaluates three orthogonal 2D stroke projections modulated by smooth 3D macro clustering so
 hairline scratches stay sharp on every 3D face while preserving directional angle alignment
 across the primary `(X, Z)` plane.

 @param p : "3D sample coordinate"
 @param scale : "Scratch density multiplier (> 0; defaults to 12.0)"
 @param layers : "Number of overlapping stroke layers (clamped to 1..6)"
 @param length : "Stroke half-length in cell units (clamped to 0.05..0.90)"
 @param width : "Stroke peak width in cell units (clamped to 0.004..0.35)"
 @param waviness : "Curvature deflection strength (clamped to 0..1)"
 @param angle_deg : "Base stroke orientation in degrees"
 @param angle_jitter : "Random angular spread as a fraction of +/-180 deg (clamped to 0..1)"
 @param seed : "Deterministic hash seed"

 @return "Scratch intensity in `[0, 1]`"
*>
fn float scratches3_ex(
	Vec3f p,
	float scale = 12.0f,
	int layers = 4,
	float length = 0.55f,
	float width = 0.055f,
	float waviness = 0.18f,
	float angle_deg = 0.0f,
	float angle_jitter = 1.0f,
	uint seed = 0
)
{
	float sc = math::is_finite(scale) && scale > 1e-4f ? scale : 12.0f;
	int count = math::clamp(layers, 1, 6);
	StrokeParams sp = make_stroke_params(length, width, waviness, angle_deg, angle_jitter, 0.55f, 0.055f, 0.18f, 1.0f);
	Vec3f q = p * sc;

	float s_xz = scratch_layers_2d(q.x, q.z, count, sp, seed);
	float s_xy = scratch_layers_2d(q.x + 17.3f, q.y + 31.1f, count, sp, seed + 4099u);
	float s_yz = scratch_layers_2d(q.y + 53.7f, q.z + 11.9f, count, sp, seed + 8191u);

	// Smooth 3D clustering prevents grid uniformity and breaks up extrusion along orthogonal axes.
	float m_xz = 0.40f + 0.60f * smoothstep_f(0.26f, 0.70f, fbm3(q * 0.22f, 2, seed + 12289u));
	float m_xy = 0.85f * smoothstep_f(0.34f, 0.72f, perlin3_01(q * 0.26f + (Vec3f){ 4.7f, 9.1f, 2.3f }, seed + 13109u));
	float m_yz = 0.85f * smoothstep_f(0.34f, 0.72f, perlin3_01(q * 0.26f + (Vec3f){ 8.3f, 1.9f, 6.7f }, seed + 14009u));

	return math::clamp(math::max(s_xz * m_xz, math::max(s_xy * m_xy, s_yz * m_yz)), 0.0f, 1.0f);
}

<*
 Multi-layer curved hairline micro-scratch mask in `[0, 1]` suitable for worn metal and paint.

 @param p : "3D sample coordinate"
 @param scale : "Scratch density multiplier (> 0)"
 @param seed : "Deterministic hash seed"

 @return "Scratch intensity in `[0, 1]`"
*>
fn float scratches3(Vec3f p, float scale = 12.0f, uint seed = 0) @inline
{
	return scratches3_ex(p, scale, 4, 0.55f, 0.055f, 0.18f, 0.0f, 1.0f, seed);
}

<*
 Dense 3D procedural micro-fiber mat in `[0, 1]` for paper, felt, cloth, and fine organic grain.

 Screen-blends three dense overlapping curved fiber layers across orthogonal 3D projections
 with soft cylindrical cross-sections so interwoven strands build up smoothly without harsh clipping.

 @param p : "3D sample coordinate"
 @param scale : "Fiber cell density multiplier (> 0; defaults to 28.0)"
 @param length : "Fiber half-length in cell units (clamped to 0.05..0.90)"
 @param width : "Fiber peak width in cell units (clamped to 0.004..0.35)"
 @param waviness : "Curvature deflection strength (clamped to 0..1)"
 @param angle_deg : "Base fiber alignment angle in degrees"
 @param angle_jitter : "Random angular spread as a fraction of +/-180 deg (clamped to 0..1)"
 @param seed : "Deterministic hash seed"

 @return "Fiber mat density in `[0, 1]`"
*>
fn float fibers3(
	Vec3f p,
	float scale = 28.0f,
	float length = 0.65f,
	float width = 0.08f,
	float waviness = 0.25f,
	float angle_deg = 0.0f,
	float angle_jitter = 0.35f,
	uint seed = 0
)
{
	float sc = math::is_finite(scale) && scale > 1e-4f ? scale : 28.0f;
	StrokeParams sp = make_stroke_params(length, width, waviness, angle_deg, angle_jitter, 0.65f, 0.08f, 0.25f, 0.35f);
	Vec3f q = p * sc;

	float f_xz = fiber_layers_2d(q.x, q.z, sp, seed);
	float f_xy = fiber_layers_2d(q.x + 17.3f, q.y + 31.1f, sp, seed + 5113u);
	float f_yz = fiber_layers_2d(q.y + 53.7f, q.z + 11.9f, sp, seed + 10223u);

	float m_xz = 0.55f + 0.45f * smoothstep_f(0.24f, 0.74f, perlin3_01(q * 0.18f, seed + 15313u));
	float m_xy = 0.65f * smoothstep_f(0.42f, 0.78f, perlin3_01(q * 0.24f + (Vec3f){ 3.7f, 8.9f, 2.1f }, seed + 16333u));
	float m_yz = 0.65f * smoothstep_f(0.42f, 0.78f, perlin3_01(q * 0.24f + (Vec3f){ 7.9f, 1.3f, 6.1f }, seed + 17351u));

	float a = f_xz * m_xz;
	float b = f_xy * m_xy;
	float c = f_yz * m_yz;
	float res = 1.0f - (1.0f - a) * (1.0f - b) * (1.0f - c);
	return math::clamp(res, 0.0f, 1.0f);
}

<* Polynomial C1-continuous smooth minimum with blend radius `k > 0`. *>
fn float smin_poly(float a, float b, float k) @private @inline
{
	float h = math::max(k - math::abs(a - b), 0.0f) / k;
	return math::min(a, b) - h * h * k * 0.25f;
}

<* Single layer of smooth-minimum 3D Worley parabolic hammer dimple bowls in `[0, 1]`. *>
fn float hammered_layer3(Vec3f q, uint seed) @private
{
	int ix = (int)math::floor(q.x);
	int iy = (int)math::floor(q.y);
	int iz = (int)math::floor(q.z);
	// Start at the raised rim plateau so cells beyond the 3x3x3 neighborhood stay > 1 + k and never pop.
	float res = 1.0f;
	const float K = 0.28f;

	for (int dz = -1; dz <= 1; dz++)
	{
		for (int dy = -1; dy <= 1; dy++)
		{
			for (int dx = -1; dx <= 1; dx++)
			{
				int cx = ix + dx;
				int cy = iy + dy;
				int cz = iz + dz;
				// Keeping jitter inside [0.12, 0.88] ensures out-of-neighborhood centers stay >= 1.12 away.
				Vec3f pt = {
					(float)cx + 0.12f + 0.76f * hash3_f32(cx, cy, cz, seed + 11u),
					(float)cy + 0.12f + 0.76f * hash3_f32(cx, cy, cz, seed + 37u),
					(float)cz + 0.12f + 0.76f * hash3_f32(cx, cy, cz, seed + 73u),
				};
				Vec3f diff = pt - q;
				float d2 = diff.dot(diff);
				float cell_hash = hash3_f32(cx, cy, cz, seed + 199u);
				float strike = 0.85f + 0.30f * cell_hash;
				// Harder strikes carve slightly wider and deeper concave bowls.
				float bowl = d2 * (2.2f / strike) + (1.15f - strike) * 0.18f;
				res = smin_poly(res, bowl, K);
			}
		}
	}

	return math::clamp(res, 0.0f, 1.0f);
}

<* Single scale of sparse circular Worley corrosion pits gated by a smooth cluster density. *>
fn float pit_layer3(Vec3f q, float dens, float eff_dens, float base_r, uint seed) @private
{
	int ix = (int)math::floor(q.x);
	int iy = (int)math::floor(q.y);
	int iz = (int)math::floor(q.z);
	float best = 0.0f;

	for (int dz = -1; dz <= 1; dz++)
	{
		for (int dy = -1; dy <= 1; dy++)
		{
			for (int dx = -1; dx <= 1; dx++)
			{
				int cx = ix + dx;
				int cy = iy + dy;
				int cz = iz + dz;
				float spawn = hash3_f32(cx, cy, cz, seed + 199u);
				if (spawn >= dens) continue;
				float gate = smoothstep_f(0.0f, 0.06f, eff_dens - spawn);
				if (gate <= 1e-4f) continue;

				Vec3f pt = {
					(float)cx + 0.15f + 0.70f * hash3_f32(cx, cy, cz, seed + 11u),
					(float)cy + 0.15f + 0.70f * hash3_f32(cx, cy, cz, seed + 37u),
					(float)cz + 0.15f + 0.70f * hash3_f32(cx, cy, cz, seed + 73u),
				};
				float r_var = 0.65f + 0.50f * hash3_f32(cx, cy, cz, seed + 281u);
				float pit_r = base_r * r_var;
				Vec3f diff = pt - q;
				float d2 = diff.dot(diff);
				if (d2 >= pit_r * pit_r) continue;

				float d = math::sqrt(d2);
				float pit = smoothstep_f(pit_r, pit_r * 0.22f, d) * gate;
				if (pit > best) best = pit;
			}
		}
	}

	return best;
}

<*
 Multi-octave anisotropic 3D Fractal Brownian Motion returning values in `[0, 1]`.

 @param p : "3D sample coordinate"
 @param scale : "Per-axis stretch scale"
 @param octaves : "Octave count (clamped to 1..8)"
 @param seed : "Deterministic hash seed"

 @return "Anisotropic FBM value in [0, 1]"
*>
fn float fbm_aniso3(Vec3f p, Vec3f scale, int octaves = 5, uint seed = 0)
{
	int count = math::clamp(octaves, 1, 8);
	Vec3f base = { p.x * scale.x, p.y * scale.y, p.z * scale.z };
	float sum = 0.0f;
	float amp = 0.5f;
	float norm = 0.0f;
	float freq = 1.0f;
	for (int i = 0; i < count; i++)
	{
		float fi = (float)i;
		// Per-octave translation decorrelates stretched fibers across frequencies.
		Vec3f offset = { fi * 13.7f, fi * 7.3f, fi * 19.1f };
		sum += amp * perlin3_01(base * freq + offset, seed + (uint)i * 1031u);
		norm += amp;
		amp *= 0.52f;
		freq *= 2.07f;
	}
	return norm > 0.0f ? math::clamp(sum / norm, 0.0f, 1.0f) : 0.5f;
}

<*
 Seamless 3D hand-hammered metal planishing dimples in `[0, 1]`.

 Uses polynomial smooth-minimum over jittered 3D Worley parabolic bowls to produce C1-smooth
 beaten facets without polygonal Voronoi seams.

 @param p : "3D sample coordinate"
 @param scale : "Primary hammer strike density (> 0)"
 @param depth : "Dimple relief multiplier around 1.0 (clamped to 0..2)"
 @param seed : "Deterministic hash seed"

 @return "Hammered height value in [0, 1] (0 = dimple bottom, 1 = raised rim)"
*>
fn float hammered3(Vec3f p, float scale = 24.0f, float depth = 1.0f, uint seed = 0)
{
	float sc = scale > 1e-4f ? scale : 24.0f;
	float primary = hammered_layer3(p * sc, seed);
	float secondary = hammered_layer3(p * (sc * 1.75f) + (Vec3f){ 17.3f, 31.7f, 43.1f }, seed + 1307u);
	float raw = primary * 0.78f + secondary * 0.22f;
	float d_amt = math::clamp(depth, 0.0f, 2.0f);
	return math::clamp(1.0f - (1.0f - raw) * d_amt, 0.0f, 1.0f);
}

<*
 Multi-channel 3D procedural timber grain oriented along `+Z` with knots, pores, and splits.

 @param p : "3D sample coordinate"
 @param ring_scale : "Annual growth ring frequency (> 0)"
 @param pore_scale : "Micro-pore groove frequency (> 0)"
 @param warp_amt : "Low-frequency grain and knot distortion strength"
 @param splits : "Weathered grain split intensity (clamped to 0..1; 0 disables splits)"
 @param seed : "Deterministic hash seed"

 @return "Vec4f `{ tone, height, pores, split_mask }`, each channel in [0, 1]"
*>
fn Vec4f wood_grain3(Vec3f p, float ring_scale = 18.0f, float pore_scale = 140.0f, float warp_amt = 0.45f, float splits = 0.25f, uint seed = 0)
{
	float r_sc = ring_scale > 1e-4f ? ring_scale : 18.0f;
	float p_sc = pore_scale > 1e-4f ? pore_scale : 140.0f;
	float w_amt = math::clamp(warp_amt, 0.0f, 3.0f);
	float sp_amt = math::clamp(splits, 0.0f, 1.0f);

	// Slow warp along Z keeps planks continuous front-to-back while sweeping cathedral arches.
	Vec3f warp_p = { p.x * 2.2f, p.y * 2.2f, p.z * 0.18f };
	float wx = (fbm3(warp_p + (Vec3f){ 1.7f, 4.3f, 2.9f }, 3, seed + 101u) - 0.5f) * w_amt;
	float wy = (fbm3(warp_p + (Vec3f){ 7.1f, 2.5f, 8.3f }, 3, seed + 211u) - 0.5f) * w_amt;

	// Sparse elongated knots deflect nearby annual rings smoothly along the plank.
	float knot_f1 = worley3({ p.x * 0.9f, p.y * 0.9f, p.z * 0.22f }, seed + 307u).x;
	float knot_swirl = (1.0f - smoothstep_f(0.0f, 0.14f, knot_f1 * knot_f1)) * w_amt;

	// Offset pith from the origin so coordinates around {0,0,0} show natural sweeping arches.
	float px = p.x + 0.37f + wx * 0.38f;
	float py = p.y + 0.23f + wy * 0.38f;
	float radial = math::sqrt(px * px + py * py + 1e-6f);

	float fine_warp = (fbm3({ p.x * 6.0f, p.y * 6.0f, p.z * 0.30f }, 2, seed + 409u) - 0.5f) * (0.30f * w_amt);
	float phase = (radial * r_sc + fine_warp * 2.2f + knot_swirl * 3.0f) * (float)math::PI;
	// Asymmetric harmonic creates broad earlywood transitioning into crisp dark latewood bands.
	float wave = math::clamp(0.5f + 0.48f * math::sin(phase) - 0.10f * math::sin(phase * 2.0f), 0.0f, 1.0f);
	float latewood = math::pow(wave, 3.0f);

	// Subtle medullary ray flecks and broad heartwood tone shift.
	float ray_n = fbm_aniso3(p, { r_sc * 0.45f, r_sc * 2.4f, r_sc * 0.35f }, 3, seed + 521u);
	float rays = smoothstep_f(0.56f, 0.80f, ray_n) * 0.11f;
	float heart = fbm3({ p.x * 1.4f, p.y * 1.4f, p.z * 0.18f }, 2, seed + 613u);
	float tone = math::clamp((1.0f - latewood) * 0.82f + (heart - 0.5f) * 0.22f + 0.09f + rays, 0.0f, 1.0f);

	// Elongated vessel pores and fine fibers run along Z.
	Vec3f pore_warp = { p.x + wx * 0.08f, p.y + wy * 0.08f, p.z };
	float fiber_n = fbm_aniso3(pore_warp, { p_sc * 0.55f, p_sc * 0.55f, p_sc * 0.045f }, 4, seed + 719u);
	Vec3f vessel_q = { pore_warp.x * p_sc, pore_warp.y * p_sc, pore_warp.z * (p_sc * 0.07f) };
	float open_pores = smoothstep_f(0.72f, 0.95f, ridged3(vessel_q, 2, seed + 823u));
	float micro_grooves = smoothstep_f(0.58f, 0.86f, 1.0f - fiber_n) * 0.45f;
	float early_bias = 0.65f + 0.35f * (1.0f - latewood);
	float pores = math::clamp(math::max(open_pores * early_bias, micro_grooves), 0.0f, 1.0f);

	// Sparse weathered checks stretched ~10:1 along Z.
	float split_mask = 0.0f;
	if (sp_amt > 1e-5f)
	{
		Vec3f split_p = {
			(p.x + wx * 0.14f) * (r_sc * 0.55f),
			(p.y + wy * 0.14f) * (r_sc * 0.55f),
			p.z * (r_sc * 0.055f),
		};
		float crack_ridge = ridged3(split_p, 3, seed + 937u);
		float crack_zone = fbm3({ p.x * 2.5f, p.y * 2.5f, p.z * 0.35f }, 2, seed + 1049u);
		float raw_crack = smoothstep_f(0.78f, 0.94f, crack_ridge) * smoothstep_f(0.38f, 0.72f, crack_zone);
		split_mask = math::clamp(raw_crack * sp_amt, 0.0f, 1.0f);
	}

	// Dense latewood stands proud while open pores and splits carve downward.
	float height = math::clamp(
		0.58f + latewood * 0.28f + (fiber_n - 0.5f) * 0.10f - pores * 0.36f - split_mask * 0.52f,
		0.0f, 1.0f
	);
	return { tone, height, pores, split_mask };
}

<*
 Sparse sharp 3D corrosion pits, cast-iron pores, and salt-water pinholes in `[0, 1]`.

 Combines two jittered 3D Worley pit scales modulated by a low-frequency corrosion cluster
 mask so pits congregate naturally instead of scattering uniformly.

 @param p : "3D sample coordinate"
 @param scale : "Primary pit grid frequency (> 0)"
 @param density : "Pit coverage density (clamped to 0..1)"
 @param seed : "Deterministic hash seed"

 @return "Pit mask in [0, 1] (0 = smooth surface, 1 = pit center)"
*>
fn float micro_pitting3(Vec3f p, float scale = 65.0f, float density = 0.45f, uint seed = 0)
{
	float dens = math::clamp(density, 0.0f, 1.0f);
	if (dens <= 1e-5f) return 0.0f;
	float sc = scale > 1e-4f ? scale : 65.0f;

	float cluster = fbm3(p * (sc * 0.08f) + (Vec3f){ 4.3f, 9.1f, 2.7f }, 3, seed + 503u);
	float zone = smoothstep_f(0.28f, 0.72f, cluster);
	float eff_dens = dens * (0.15f + 0.85f * zone);

	float coarse = pit_layer3(p * sc, dens, eff_dens, 0.28f, seed);
	float fine = pit_layer3(p * (sc * 2.15f) + (Vec3f){ 13.7f, 29.3f, 7.1f }, dens, eff_dens, 0.24f, seed + 733u);
	return math::clamp(math::max(coarse, fine * 0.85f), 0.0f, 1.0f);
}

<*
 Multi-frequency 3D organic oxidation, water-stain, and dusty-bloom grunge map in `[0, 1]`.

 Combines broad domain-warped blotches, sharpened water/oxide tide-mark contour rings,
 and high-frequency dusty micro-speckling with full usable dynamic range.

 @param p : "3D sample coordinate"
 @param scale : "Macro blotch frequency (> 0)"
 @param seed : "Deterministic hash seed"

 @return "Grunge intensity in [0, 1]"
*>
fn float grunge_stains3(Vec3f p, float scale = 8.0f, uint seed = 0)
{
	float sc = scale > 1e-4f ? scale : 8.0f;
	Vec3f q = p * sc;

	float broad_raw = warped_fbm3(q, 0.72f, 4, seed + 17u);
	float broad = smoothstep_f(0.30f, 0.70f, broad_raw);

	// Crisp tide-mark rings trace mid-contours of the warped stain field like dried mineral edges.
	float ring_field = broad_raw * 0.72f + fbm3(q * 1.55f + (Vec3f){ 5.3f, 2.1f, 8.7f }, 3, seed + 197u) * 0.28f;
	float contour = 1.0f - math::abs(ring_field * 2.0f - 1.0f);
	float tide_rings = smoothstep_f(0.76f, 0.985f, contour);
	tide_rings *= tide_rings;

	float speck_raw = fbm3(p * (sc * 5.5f) + (Vec3f){ 11.4f, 3.7f, 6.9f }, 4, seed + 439u);
	float speck = smoothstep_f(0.32f, 0.68f, speck_raw);

	// Screen-blending broad blotches and tide rings keeps both stain cores and edges rich.
	float stain = 1.0f - (1.0f - broad * 0.96f) * (1.0f - tide_rings * 0.68f);
	return math::clamp(stain * 0.84f + speck * 0.16f, 0.0f, 1.0f);
}

// ---------------------------------------------------------------------------
// Seamless 2D-tileable ((X, Z) periodic in [0, 1)) procedural noise primitives
// ---------------------------------------------------------------------------

<*
 Wrap a signed integer lattice index `v` into `[0, period)`.

 @param v : "Signed lattice index"
 @param period : "Positive wrap period"
 @require period > 0 : "Period must be positive"

 @return "Wrapped index in `[0, period)`"
*>
fn int wrap_period_i(int v, int period) @inline
{
	int r = v % period;
	return r < 0 ? r + period : r;
}

<*
 Snap a frequency scale to a positive integer lattice period (`>= 1`).

 @param scale : "Requested repeat frequency"

 @return "Integer period clamped to `[1, 65536]`"
*>
fn int snap_period(float scale) @inline
{
	if (!math::is_finite(scale)) return 1;
	float s = math::clamp(math::abs(scale), 1.0f, 65536.0f);
	return math::max(1, (int)math::round(s));
}

<* 3D Perlin gradient noise with X and Z lattice indices wrapped modulo `(px, pz)`. *>
fn float perlin3_periodic(Vec3f q, int px, int pz, uint seed) @private
{
	int xi = (int)math::floor(q.x);
	int yi = (int)math::floor(q.y);
	int zi = (int)math::floor(q.z);
	float xf = q.x - (float)xi;
	float yf = q.y - (float)yi;
	float zf = q.z - (float)zi;

	int x0 = wrap_period_i(xi, px);
	int x1 = wrap_period_i(xi + 1, px);
	int z0 = wrap_period_i(zi, pz);
	int z1 = wrap_period_i(zi + 1, pz);

	float u = fade_f32(xf);
	float v = fade_f32(yf);
	float w = fade_f32(zf);

	float g000 = grad3_f32(hash3_u32(x0, yi,     z0, seed), xf,        yf,        zf);
	float g100 = grad3_f32(hash3_u32(x1, yi,     z0, seed), xf - 1.0f, yf,        zf);
	float g010 = grad3_f32(hash3_u32(x0, yi + 1, z0, seed), xf,        yf - 1.0f, zf);
	float g110 = grad3_f32(hash3_u32(x1, yi + 1, z0, seed), xf - 1.0f, yf - 1.0f, zf);
	float g001 = grad3_f32(hash3_u32(x0, yi,     z1, seed), xf,        yf,        zf - 1.0f);
	float g101 = grad3_f32(hash3_u32(x1, yi,     z1, seed), xf - 1.0f, yf,        zf - 1.0f);
	float g011 = grad3_f32(hash3_u32(x0, yi + 1, z1, seed), xf,        yf - 1.0f, zf - 1.0f);
	float g111 = grad3_f32(hash3_u32(x1, yi + 1, z1, seed), xf - 1.0f, yf - 1.0f, zf - 1.0f);

	float x00 = lerp_f(g000, g100, u);
	float x10 = lerp_f(g010, g110, u);
	float x01 = lerp_f(g001, g101, u);
	float x11 = lerp_f(g011, g111, u);
	float y0 = lerp_f(x00, x10, v);
	float y1 = lerp_f(x01, x11, v);
	return lerp_f(y0, y1, w);
}

<* Multi-octave anisotropic ridged noise with exact power-of-two `(px, pz)` periodicity. *>
fn float ridged_aniso_periodic(float ux, float y, float uz, int px, float sy, int pz, int octaves, uint seed) @private
{
	int count = math::clamp(octaves, 1, 8);
	int bpx = math::clamp(px, 1, 4096);
	int bpz = math::clamp(pz, 1, 4096);
	float fx = fract_f(ux);
	float fz = fract_f(uz);
	float sum = 0.0f;
	float amp = 0.5f;
	float norm = 0.0f;

	for (int i = 0; i < count; i++)
	{
		int per_x = bpx << i;
		int per_z = bpz << i;
		float fi = (float)i;
		Vec3f q = {
			fx * (float)per_x + fi * 11.3f,
			y * sy * (float)(1 << i) + fi * 5.7f,
			fz * (float)per_z + fi * 17.9f,
		};
		float n = 1.0f - math::abs(perlin3_periodic(q, per_x, per_z, seed + (uint)i * 1319u));
		sum += amp * (n * n);
		norm += amp;
		amp *= 0.5f;
	}
	return norm > 0.0f ? math::clamp(sum / norm, 0.0f, 1.0f) : 0.0f;
}

<* Anisotropic periodic 3D Worley nearest distance (F1) with independent `(px, pz)` periods. *>
fn float worley_aniso_f1_periodic(Vec3f p, int px, int pz, uint seed) @private
{
	int bpx = math::clamp(px, 1, 4096);
	int bpz = math::clamp(pz, 1, 4096);
	Vec3f q = { fract_f(p.x) * (float)bpx, p.y * (float)bpx, fract_f(p.z) * (float)bpz };
	int ix = (int)math::floor(q.x);
	int iy = (int)math::floor(q.y);
	int iz = (int)math::floor(q.z);
	float f1 = 1e9f;

	for (int dz = -1; dz <= 1; dz++)
	{
		int cz = iz + dz;
		int wz = wrap_period_i(cz, bpz);
		for (int dy = -1; dy <= 1; dy++)
		{
			int cy = iy + dy;
			for (int dx = -1; dx <= 1; dx++)
			{
				int cx = ix + dx;
				int wx = wrap_period_i(cx, bpx);
				Vec3f pt = {
					(float)cx + 0.12f + 0.76f * hash3_f32(wx, cy, wz, seed + 11u),
					(float)cy + 0.12f + 0.76f * hash3_f32(wx, cy, wz, seed + 37u),
					(float)cz + 0.12f + 0.76f * hash3_f32(wx, cy, wz, seed + 73u),
				};
				Vec3f diff = pt - q;
				float d2 = diff.dot(diff);
				if (d2 < f1) f1 = d2;
			}
		}
	}
	return math::clamp(math::sqrt(f1), 0.0f, 1.0f);
}

<* Single layer of C1 smooth-minimum periodic Worley parabolic hammer dimples in `[0, 1]`. *>
fn float hammered_layer3_periodic(Vec3f q, int per, uint seed) @private
{
	int ix = (int)math::floor(q.x);
	int iy = (int)math::floor(q.y);
	int iz = (int)math::floor(q.z);
	float res = 1.0f;
	const float K = 0.28f;

	for (int dz = -1; dz <= 1; dz++)
	{
		int cz = iz + dz;
		int wz = wrap_period_i(cz, per);
		for (int dy = -1; dy <= 1; dy++)
		{
			int cy = iy + dy;
			for (int dx = -1; dx <= 1; dx++)
			{
				int cx = ix + dx;
				int wx = wrap_period_i(cx, per);
				Vec3f pt = {
					(float)cx + 0.12f + 0.76f * hash3_f32(wx, cy, wz, seed + 11u),
					(float)cy + 0.12f + 0.76f * hash3_f32(wx, cy, wz, seed + 37u),
					(float)cz + 0.12f + 0.76f * hash3_f32(wx, cy, wz, seed + 73u),
				};
				Vec3f diff = pt - q;
				float d2 = diff.dot(diff);
				float cell_hash = hash3_f32(wx, cy, wz, seed + 199u);
				float strike = 0.85f + 0.30f * cell_hash;
				float bowl = d2 * (2.2f / strike) + (1.15f - strike) * 0.18f;
				res = smin_poly(res, bowl, K);
			}
		}
	}

	return math::clamp(res, 0.0f, 1.0f);
}

<* Single periodic scale of sparse circular Worley corrosion pits. *>
fn float pit_layer3_periodic(Vec3f q, int per, float dens, float eff_dens, float base_r, uint seed) @private
{
	int ix = (int)math::floor(q.x);
	int iy = (int)math::floor(q.y);
	int iz = (int)math::floor(q.z);
	float best = 0.0f;

	for (int dz = -1; dz <= 1; dz++)
	{
		int cz = iz + dz;
		int wz = wrap_period_i(cz, per);
		for (int dy = -1; dy <= 1; dy++)
		{
			int cy = iy + dy;
			for (int dx = -1; dx <= 1; dx++)
			{
				int cx = ix + dx;
				int wx = wrap_period_i(cx, per);
				float spawn = hash3_f32(wx, cy, wz, seed + 199u);
				if (spawn >= dens) continue;
				float gate = smoothstep_f(0.0f, 0.06f, eff_dens - spawn);
				if (gate <= 1e-4f) continue;

				Vec3f pt = {
					(float)cx + 0.15f + 0.70f * hash3_f32(wx, cy, wz, seed + 11u),
					(float)cy + 0.15f + 0.70f * hash3_f32(wx, cy, wz, seed + 37u),
					(float)cz + 0.15f + 0.70f * hash3_f32(wx, cy, wz, seed + 73u),
				};
				float r_var = 0.65f + 0.50f * hash3_f32(wx, cy, wz, seed + 281u);
				float pit_r = base_r * r_var;
				Vec3f diff = pt - q;
				float d2 = diff.dot(diff);
				if (d2 >= pit_r * pit_r) continue;

				float d = math::sqrt(d2);
				float pit = smoothstep_f(pit_r, pit_r * 0.22f, d) * gate;
				if (pit > best) best = pit;
			}
		}
	}

	return best;
}

<*
 Seamless 2D-tileable (`(X, Z)` periodic modulo 1) Perlin gradient noise in `[-1, 1]`.

 @param p : "Sample coordinate (periodic in `p.x` and `p.z` over `[0, 1)`)"
 @param scale : "Repeat frequency snapped to a positive integer lattice period"
 @param seed : "Deterministic hash seed"

 @return "Signed periodic noise sample in `[-1, 1]`"
*>
fn float perlin3_tile(Vec3f p, float scale, uint seed = 0)
{
	int per = snap_period(scale);
	float fper = (float)per;
	Vec3f q = { fract_f(p.x) * fper, p.y * fper, fract_f(p.z) * fper };
	return perlin3_periodic(q, per, per, seed);
}

<*
 Seamless 2D-tileable (`(X, Z)` periodic modulo 1) Perlin gradient noise remapped to `[0, 1]`.

 @param p : "Sample coordinate (periodic in `p.x` and `p.z` over `[0, 1)`)"
 @param scale : "Repeat frequency snapped to a positive integer lattice period"
 @param seed : "Deterministic hash seed"

 @return "Periodic noise sample in `[0, 1]`"
*>
fn float perlin3_01_tile(Vec3f p, float scale, uint seed = 0) @inline
{
	return math::clamp(perlin3_tile(p, scale, seed) * 0.5f + 0.5f, 0.0f, 1.0f);
}

<*
 Seamless 2D-tileable (`(X, Z)` periodic modulo 1) multi-octave FBM noise in `[0, 1]`.

 Each octave doubles the snapped integer base period by an exact factor of 2 so all octaves
 align seamlessly across the `[0, 1)` tile border.

 @param p : "Sample coordinate (periodic in `p.x` and `p.z` over `[0, 1)`)"
 @param scale : "Base repeat frequency (snapped and clamped to `1..4096`)"
 @param octaves : "Octave count (clamped to `1..8`)"
 @param seed : "Deterministic hash seed"

 @return "Periodic FBM value in `[0, 1]`"
*>
fn float fbm3_tile(Vec3f p, float scale, int octaves = 4, uint seed = 0)
{
	int count = math::clamp(octaves, 1, 8);
	int base_per = math::clamp(snap_period(scale), 1, 4096);
	float ux = fract_f(p.x);
	float uz = fract_f(p.z);
	float sum = 0.0f;
	float amp = 0.5f;
	float norm = 0.0f;

	for (int i = 0; i < count; i++)
	{
		int per = base_per << i;
		float fper = (float)per;
		Vec3f q = { ux * fper, p.y * fper, uz * fper };
		float n = math::clamp(perlin3_periodic(q, per, per, seed + (uint)i * 1013u) * 0.5f + 0.5f, 0.0f, 1.0f);
		sum += amp * n;
		norm += amp;
		amp *= 0.5f;
	}
	return norm > 0.0f ? math::clamp(sum / norm, 0.0f, 1.0f) : 0.5f;
}

<*
 Seamless 2D-tileable (`(X, Z)` periodic modulo 1) ridged multifractal noise in `[0, 1]`.

 @param p : "Sample coordinate (periodic in `p.x` and `p.z` over `[0, 1)`)"
 @param scale : "Base repeat frequency (snapped and clamped to `1..4096`)"
 @param octaves : "Octave count (clamped to `1..8`)"
 @param seed : "Deterministic hash seed"

 @return "Periodic ridged noise in `[0, 1]`"
*>
fn float ridged3_tile(Vec3f p, float scale, int octaves = 4, uint seed = 0)
{
	int count = math::clamp(octaves, 1, 8);
	int base_per = math::clamp(snap_period(scale), 1, 4096);
	float ux = fract_f(p.x);
	float uz = fract_f(p.z);
	float sum = 0.0f;
	float amp = 0.5f;
	float norm = 0.0f;

	for (int i = 0; i < count; i++)
	{
		int per = base_per << i;
		float fper = (float)per;
		Vec3f q = { ux * fper, p.y * fper, uz * fper };
		float n = 1.0f - math::abs(perlin3_periodic(q, per, per, seed + (uint)i * 1319u));
		sum += amp * (n * n);
		norm += amp;
		amp *= 0.5f;
	}
	return norm > 0.0f ? math::clamp(sum / norm, 0.0f, 1.0f) : 0.0f;
}

<*
 Seamless 2D-tileable (`(X, Z)` periodic modulo 1) domain-warped FBM noise in `[0, 1]`.

 @param p : "Sample coordinate (periodic in `p.x` and `p.z` over `[0, 1)`)"
 @param scale : "Base repeat frequency (snapped to a positive integer)"
 @param warp_strength : "Domain distortion amplitude in lattice-cell units"
 @param seed : "Deterministic hash seed"

 @return "Periodic domain-warped FBM value in `[0, 1]`"
*>
fn float warped_fbm3_tile(Vec3f p, float scale, float warp_strength = 0.65f, uint seed = 0)
{
	int base_per = math::clamp(snap_period(scale), 1, 4096);
	float fper = (float)base_per;
	float inv_per = 1.0f / fper;
	Vec3f tp = { fract_f(p.x), p.y, fract_f(p.z) };
	Vec3f q = {
		fbm3_tile(tp + (Vec3f){ 0.17f, 0.92f, 0.31f }, fper, 3, seed + 17u) - 0.5f,
		fbm3_tile(tp + (Vec3f){ 0.83f, 0.28f, 0.54f }, fper, 3, seed + 53u) - 0.5f,
		fbm3_tile(tp + (Vec3f){ 0.41f, 0.67f, 0.95f }, fper, 3, seed + 97u) - 0.5f,
	};
	return fbm3_tile(tp + q * (warp_strength * 2.0f * inv_per), fper, 4, seed + 193u);
}

<*
 Seamless 2D-tileable (`(X, Z)` periodic modulo 1) anisotropic multi-octave FBM in `[0, 1]`.

 Snaps `scale.x` and `scale.z` to independent integer periods and doubles each by an exact
 factor of 2 per octave so directional fibers tile cleanly across both UV axes.

 @param p : "Sample coordinate (periodic in `p.x` and `p.z` over `[0, 1)`)"
 @param scale : "Per-axis repeat scale (`x` and `z` snapped to `1..4096`)"
 @param octaves : "Octave count (clamped to `1..8`)"
 @param seed : "Deterministic hash seed"

 @return "Periodic anisotropic FBM value in `[0, 1]`"
*>
fn float fbm_aniso3_tile(Vec3f p, Vec3f scale, int octaves = 5, uint seed = 0)
{
	int count = math::clamp(octaves, 1, 8);
	int px = math::clamp(snap_period(scale.x), 1, 4096);
	int pz = math::clamp(snap_period(scale.z), 1, 4096);
	float sy = math::is_finite(scale.y) ? math::clamp(math::abs(scale.y), 0.0f, 4096.0f) : 1.0f;
	float ux = fract_f(p.x);
	float uz = fract_f(p.z);
	float sum = 0.0f;
	float amp = 0.5f;
	float norm = 0.0f;

	for (int i = 0; i < count; i++)
	{
		int per_x = px << i;
		int per_z = pz << i;
		float fi = (float)i;
		// Per-octave translation decorrelates stretched fibers without breaking wrap periodicity.
		Vec3f q = {
			ux * (float)per_x + fi * 13.7f,
			p.y * sy * (float)(1 << i) + fi * 7.3f,
			uz * (float)per_z + fi * 19.1f,
		};
		float n = math::clamp(perlin3_periodic(q, per_x, per_z, seed + (uint)i * 1031u) * 0.5f + 0.5f, 0.0f, 1.0f);
		sum += amp * n;
		norm += amp;
		amp *= 0.52f;
	}
	return norm > 0.0f ? math::clamp(sum / norm, 0.0f, 1.0f) : 0.5f;
}

<*
 Seamless 2D-tileable (`(X, Z)` periodic modulo 1) directional brushed grain noise in `[0, 1]`.

 @param p : "Sample coordinate (periodic in `p.x` and `p.z` over `[0, 1)`)"
 @param scale : "Per-axis streak stretch scale"
 @param seed : "Deterministic hash seed"

 @return "Periodic brushed streak value in `[0, 1]`"
*>
fn float brushed3_tile(Vec3f p, Vec3f scale, uint seed = 0)
{
	Vec3f tp = { fract_f(p.x), p.y, fract_f(p.z) };
	float a = fbm_aniso3_tile(tp, scale, 3, seed + 211u);
	float b = fbm_aniso3_tile(tp + (Vec3f){ 0.31f, 0.74f, 0.19f }, scale * 2.0f, 1, seed + 307u);
	return math::clamp(a * 0.65f + b * 0.35f, 0.0f, 1.0f);
}

<* Single periodic 2D layer of curved tapered hairline scratches wrapped modulo `per`. *>
fn float scratch_layer_2d_periodic(float u, float v, int per, StrokeParams sp, uint seed) @private
{
	int ix = (int)math::floor(u);
	int iy = (int)math::floor(v);
	float best = 0.0f;

	for (int dy = -1; dy <= 1; dy++)
	{
		int cy = iy + dy;
		int wcy = wrap_period_i(cy, per);
		for (int dx = -1; dx <= 1; dx++)
		{
			int cx = ix + dx;
			int wcx = wrap_period_i(cx, per);
			float s = eval_cell_stroke(u, v, cx, cy, wcx, wcy, sp, SCRATCH_STYLE, seed);
			if (s > best) best = s;
		}
	}
	return best;
}

<* Single periodic 2D layer of dense curved micro-fibers wrapped modulo `per` and screen-blended. *>
fn float fiber_layer_2d_periodic(float u, float v, int per, StrokeParams sp, uint seed) @private
{
	int ix = (int)math::floor(u);
	int iy = (int)math::floor(v);
	float acc = 0.0f;

	for (int dy = -1; dy <= 1; dy++)
	{
		int cy = iy + dy;
		int wcy = wrap_period_i(cy, per);
		for (int dx = -1; dx <= 1; dx++)
		{
			int cx = ix + dx;
			int wcx = wrap_period_i(cx, per);
			for (int k = 0; k < 3; k++)
			{
				float s = eval_cell_stroke(u, v, cx, cy, wcx, wcy, sp, FIBER_STYLE, seed + (uint)k * 419u);
				if (s > 0.0f) acc = 1.0f - (1.0f - acc) * (1.0f - s);
			}
		}
	}
	return acc;
}

<*
 Seamless 2D-tileable (`(X, Z)` periodic modulo 1) multi-layer curved tapered scratches in `[0, 1]`.

 Snaps each layer's cell frequency to a positive integer period with wrapped cell hashing so
 curved strokes cross `[0, 1)` tile edges with exact zero wrap error.

 @param p : "Sample coordinate (periodic in `p.x` and `p.z` over `[0, 1)`)"
 @param scale : "Scratch density multiplier (> 0; defaults to 12.0)"
 @param layers : "Number of overlapping stroke layers (clamped to 1..6)"
 @param length : "Stroke half-length in cell units (clamped to 0.05..0.90)"
 @param width : "Stroke peak width in cell units (clamped to 0.004..0.35)"
 @param waviness : "Curvature deflection strength (clamped to 0..1)"
 @param angle_deg : "Base stroke orientation in degrees"
 @param angle_jitter : "Random angular spread as a fraction of +/-180 deg (clamped to 0..1)"
 @param seed : "Deterministic hash seed"

 @return "Periodic scratch intensity in `[0, 1]`"
*>
fn float scratches3_tile_ex(
	Vec3f p,
	float scale = 12.0f,
	int layers = 4,
	float length = 0.55f,
	float width = 0.055f,
	float waviness = 0.18f,
	float angle_deg = 0.0f,
	float angle_jitter = 1.0f,
	uint seed = 0
)
{
	float sc = math::is_finite(scale) && scale > 1e-4f ? scale : 12.0f;
	int count = math::clamp(layers, 1, 6);
	StrokeParams sp = make_stroke_params(length, width, waviness, angle_deg, angle_jitter, 0.55f, 0.055f, 0.18f, 1.0f);
	float ux = fract_f(p.x);
	float uz = fract_f(p.z);
	float best = 0.0f;

	for (int l = 0; l < count; l++)
	{
		int per = math::clamp(snap_period(sc * SCRATCH_LAYER_SCALES[l]), 1, 16384);
		float fper = (float)per;
		float su = fract_f(ux + SCRATCH_UV_U[l]) * fper;
		float sv = fract_f(uz + SCRATCH_UV_V[l]) * fper;
		float s = scratch_layer_2d_periodic(su, sv, per, sp, seed + (uint)l * 1013u);
		if (s > best) best = s;
	}
	return math::clamp(best, 0.0f, 1.0f);
}

<*
 Seamless 2D-tileable (`(X, Z)` periodic modulo 1) curved hairline micro-scratch mask in `[0, 1]`.

 @param p : "Sample coordinate (periodic in `p.x` and `p.z` over `[0, 1)`)"
 @param scale : "Scratch density multiplier (> 0)"
 @param seed : "Deterministic hash seed"

 @return "Periodic scratch intensity in `[0, 1]`"
*>
fn float scratches3_tile(Vec3f p, float scale = 12.0f, uint seed = 0) @inline
{
	return scratches3_tile_ex(p, scale, 4, 0.55f, 0.055f, 0.18f, 0.0f, 1.0f, seed);
}

<*
 Seamless 2D-tileable (`(X, Z)` periodic modulo 1) dense organic micro-fiber mat in `[0, 1]`.

 Screen-blends three overlapping periodic curved fiber layers so dense interwoven threads
 tile seamlessly across `[0, 1)` borders with exact zero wrap error.

 @param p : "Sample coordinate (periodic in `p.x` and `p.z` over `[0, 1)`)"
 @param scale : "Fiber cell density multiplier (> 0; defaults to 28.0)"
 @param length : "Fiber half-length in cell units (clamped to 0.05..0.90)"
 @param width : "Fiber peak width in cell units (clamped to 0.004..0.35)"
 @param waviness : "Curvature deflection strength (clamped to 0..1)"
 @param angle_deg : "Base fiber alignment angle in degrees"
 @param angle_jitter : "Random angular spread as a fraction of +/-180 deg (clamped to 0..1)"
 @param seed : "Deterministic hash seed"

 @return "Periodic fiber mat density in `[0, 1]`"
*>
fn float fibers3_tile(
	Vec3f p,
	float scale = 28.0f,
	float length = 0.65f,
	float width = 0.08f,
	float waviness = 0.25f,
	float angle_deg = 0.0f,
	float angle_jitter = 0.35f,
	uint seed = 0
)
{
	float sc = math::is_finite(scale) && scale > 1e-4f ? scale : 28.0f;
	StrokeParams sp = make_stroke_params(length, width, waviness, angle_deg, angle_jitter, 0.65f, 0.08f, 0.25f, 0.35f);
	float ux = fract_f(p.x);
	float uz = fract_f(p.z);
	float acc = 0.0f;

	for (int l = 0; l < 3; l++)
	{
		int per = math::clamp(snap_period(sc * FIBER_LAYER_SCALES[l]), 1, 16384);
		float fper = (float)per;
		float su = fract_f(ux + FIBER_UV_U[l]) * fper;
		float sv = fract_f(uz + FIBER_UV_V[l]) * fper;
		float f = fiber_layer_2d_periodic(su, sv, per, sp, seed + (uint)l * 1511u);
		acc = 1.0f - (1.0f - acc) * (1.0f - f);
	}
	return math::clamp(acc, 0.0f, 1.0f);
}

<* Nearest-two periodic 3D Worley cell hit. *>
struct WorleyTileHit @private
{
	float d1;
	float d2;
	int best_wx;
	int best_cy;
	int best_wz;
}

<* Shared periodic 3D Worley search with exact 5x5x5 outer-shell fallback when F2 > 1. *>
fn WorleyTileHit worley3_tile_query(Vec3f p, float scale, uint seed) @private
{
	int per = snap_period(scale);
	float fper = (float)per;
	Vec3f q = { fract_f(p.x) * fper, p.y * fper, fract_f(p.z) * fper };
	int ix = (int)math::floor(q.x);
	int iy = (int)math::floor(q.y);
	int iz = (int)math::floor(q.z);
	float f1 = 1e9f;
	float f2 = 1e9f;
	int best_wx = wrap_period_i(ix, per);
	int best_cy = iy;
	int best_wz = wrap_period_i(iz, per);

	for (int dz = -1; dz <= 1; dz++)
	{
		int cz = iz + dz;
		int wz = wrap_period_i(cz, per);
		for (int dy = -1; dy <= 1; dy++)
		{
			int cy = iy + dy;
			for (int dx = -1; dx <= 1; dx++)
			{
				int cx = ix + dx;
				int wx = wrap_period_i(cx, per);
				Vec3f pt = {
					(float)cx + hash3_f32(wx, cy, wz, seed + 11u),
					(float)cy + hash3_f32(wx, cy, wz, seed + 37u),
					(float)cz + hash3_f32(wx, cy, wz, seed + 73u),
				};
				Vec3f diff = pt - q;
				float d2 = diff.dot(diff);
				if (d2 < f1)
				{
					f2 = f1;
					f1 = d2;
					best_wx = wx;
					best_cy = cy;
					best_wz = wz;
				}
				else if (d2 < f2)
				{
					f2 = d2;
				}
			}
		}
	}

	// Cells outside 3x3x3 are always > 1.0 away; only expand to the 5x5x5 shell when needed.
	if (f2 > 1.0f)
	{
		for (int dz = -2; dz <= 2; dz++)
		{
			int cz = iz + dz;
			int wz = wrap_period_i(cz, per);
			for (int dy = -2; dy <= 2; dy++)
			{
				int cy = iy + dy;
				for (int dx = -2; dx <= 2; dx++)
				{
					if (dx >= -1 && dx <= 1 && dy >= -1 && dy <= 1 && dz >= -1 && dz <= 1) continue;
					int cx = ix + dx;
					int wx = wrap_period_i(cx, per);
					Vec3f pt = {
						(float)cx + hash3_f32(wx, cy, wz, seed + 11u),
						(float)cy + hash3_f32(wx, cy, wz, seed + 37u),
						(float)cz + hash3_f32(wx, cy, wz, seed + 73u),
					};
					Vec3f diff = pt - q;
					float d2 = diff.dot(diff);
					if (d2 < f1)
					{
						f2 = f1;
						f1 = d2;
						best_wx = wx;
						best_cy = cy;
						best_wz = wz;
					}
					else if (d2 < f2)
					{
						f2 = d2;
					}
				}
			}
		}
	}

	return {
		.d1 = math::sqrt(f1),
		.d2 = math::sqrt(f2),
		.best_wx = best_wx,
		.best_cy = best_cy,
		.best_wz = best_wz,
	};
}

<*
 Seamless 2D-tileable (`(X, Z)` periodic modulo 1) 3D Worley noise returning `{ f1, f2 - f1 }`.

 @param p : "Sample coordinate (periodic in `p.x` and `p.z` over `[0, 1)`)"
 @param scale : "Cell repeat frequency snapped to a positive integer period"
 @param seed : "Deterministic hash seed"

 @return "Vec2f where `.x` is F1 distance and `.y` is F2 - F1 border distance in `[0, 1]`"
*>
fn Vec2f worley3_tile(Vec3f p, float scale, uint seed = 0)
{
	WorleyTileHit hit = worley3_tile_query(p, scale, seed);
	return { math::clamp(hit.d1, 0.0f, 1.0f), math::clamp(hit.d2 - hit.d1, 0.0f, 1.0f) };
}

<*
 Seamless 2D-tileable (`(X, Z)` periodic modulo 1) Worley cellular edge mask in `[0, 1]`.

 @param p : "Sample coordinate (periodic in `p.x` and `p.z` over `[0, 1)`)"
 @param scale : "Cell repeat frequency snapped to a positive integer period"
 @param seed : "Deterministic hash seed"

 @return "Periodic edge intensity in `[0, 1]`"
*>
fn float worley_edge3_tile(Vec3f p, float scale, uint seed = 0) @inline
{
	Vec2f w = worley3_tile(p, scale, seed);
	return 1.0f - smoothstep_f(0.0f, 0.14f, w.y);
}

<*
 Seamless 2D-tileable (`(X, Z)` periodic modulo 1) Worley cell query returning `{ f2 - f1, cell_hash }`.

 @param p : "Sample coordinate (periodic in `p.x` and `p.z` over `[0, 1)`)"
 @param scale : "Cell repeat frequency snapped to a positive integer period"
 @param seed : "Deterministic hash seed"

 @return "Vec2f where `.x` is F2 - F1 border distance in `[0, 1]` and `.y` is wrapped cell hash in `[0, 1]`"
*>
fn Vec2f worley_cell3_tile(Vec3f p, float scale, uint seed = 0)
{
	WorleyTileHit hit = worley3_tile_query(p, scale, seed);
	float cell_hash = hash3_f32(hit.best_wx, hit.best_cy, hit.best_wz, seed + 199u);
	return { math::clamp(hit.d2 - hit.d1, 0.0f, 1.0f), cell_hash };
}

<*
 Seamless 2D-tileable (`(X, Z)` periodic modulo 1) hand-hammered metal dimples in `[0, 1]`.

 @param p : "Sample coordinate (periodic in `p.x` and `p.z` over `[0, 1)`)"
 @param scale : "Primary hammer strike density (> 0)"
 @param depth : "Dimple relief multiplier around 1.0 (clamped to `0..2`)"
 @param seed : "Deterministic hash seed"

 @return "Periodic hammered height in `[0, 1]` (0 = dimple bottom, 1 = raised rim)"
*>
fn float hammered3_tile(Vec3f p, float scale = 24.0f, float depth = 1.0f, uint seed = 0)
{
	float sc = scale > 1e-4f ? scale : 24.0f;
	int per1 = snap_period(sc);
	int per2 = snap_period(sc * 1.75f);
	float ux = fract_f(p.x);
	float uz = fract_f(p.z);

	float primary = hammered_layer3_periodic({ ux * (float)per1, p.y * (float)per1, uz * (float)per1 }, per1, seed);
	float secondary = hammered_layer3_periodic(
		{ ux * (float)per2 + 17.3f, p.y * (float)per2 + 31.7f, uz * (float)per2 + 43.1f },
		per2,
		seed + 1307u
	);
	float raw = primary * 0.78f + secondary * 0.22f;
	float d_amt = math::clamp(depth, 0.0f, 2.0f);
	return math::clamp(1.0f - (1.0f - raw) * d_amt, 0.0f, 1.0f);
}

<*
 Seamless 2D-tileable (`(X, Z)` periodic modulo 1) procedural timber grain running along `+Z`.

 Wraps annual growth rings across integer periods `(px, pz)`, natural fine vessel pores via
 periodic anisotropic FBM/ridges, and subtle weathered checks cleanly across tile borders.

 @param p : "Sample coordinate (periodic in `p.x` and `p.z` over `[0, 1)`)"
 @param ring_scale : "Annual growth ring frequency (> 0)"
 @param pore_scale : "Fine vessel pore frequency (> 0)"
 @param warp_amt : "Low-frequency grain sweep and knot deflection strength (clamped to `0..3`)"
 @param splits : "Weathered grain check intensity (clamped to `0..1`; `0` disables splits)"
 @param seed : "Deterministic hash seed"

 @return "Vec4f `{ tone, height, pores, split_mask }`, each channel in `[0, 1]`"
*>
fn Vec4f wood_grain3_tile(Vec3f p, float ring_scale = 18.0f, float pore_scale = 140.0f, float warp_amt = 0.45f, float splits = 0.25f, uint seed = 0)
{
	float r_sc = ring_scale > 1e-4f ? ring_scale : 18.0f;
	float p_sc = pore_scale > 1e-4f ? pore_scale : 140.0f;
	float w_amt = math::clamp(warp_amt, 0.0f, 3.0f);
	float sp_amt = math::clamp(splits, 0.0f, 1.0f);

	int px = math::clamp(snap_period(r_sc), 1, 1024);
	int pz = math::max(1, px / 6);
	float fpx = (float)px;
	Vec3f tp = { fract_f(p.x), p.y, fract_f(p.z) };

	// Slow periodic warp along Z creates sweeping cathedral grain arches without seams.
	float warp_x = math::max(2.0f, fpx * 0.14f);
	float warp_z = (float)math::max(1, pz / 2);
	float macro_warp = (fbm_aniso3_tile(tp + (Vec3f){ 0.17f, 0.43f, 0.29f }, { warp_x, warp_x, warp_z }, 3, seed + 101u) - 0.5f) * w_amt;
	float arch_warp = (fbm_aniso3_tile(tp + (Vec3f){ 0.61f, 0.19f, 0.73f }, { 2.0f, 2.0f, 1.0f }, 2, seed + 211u) - 0.5f) * w_amt;
	float fine_warp = (fbm_aniso3_tile(tp, { (float)math::max(4, px / 3), (float)math::max(4, px / 3), (float)pz }, 2, seed + 409u) - 0.5f) * (0.35f * w_amt);

	// Sparse elongated knots smoothly deflect neighboring annual rings along Z.
	float knot_f1 = worley_aniso_f1_periodic(tp, math::max(2, px / 6), 1, seed + 307u);
	float knot_swirl = (1.0f - smoothstep_f(0.0f, 0.12f, knot_f1 * knot_f1)) * w_amt * 1.5f;

	// Integer ring count times TAU guarantees exact periodic wrap across p.x in [0, 1).
	float u_phase = tp.x * fpx + tp.y * fpx * 0.35f + macro_warp * 2.8f + arch_warp * 2.0f + fine_warp * 1.4f + knot_swirl;
	float phase = u_phase * (float)math::TAU;
	float wave = math::clamp(0.5f + 0.48f * math::sin(phase) - 0.10f * math::sin(phase * 2.0f), 0.0f, 1.0f);
	float latewood = math::pow(wave, 3.0f);

	// Subtle medullary ray flecks and broad heartwood tone modulation.
	float ray_n = fbm_aniso3_tile(tp, { (float)math::max(2, px / 2), (float)math::max(4, px * 2), (float)math::max(1, pz * 2) }, 3, seed + 521u);
	float rays = smoothstep_f(0.58f, 0.82f, ray_n) * 0.10f;
	float heart = fbm_aniso3_tile(tp, { 2.0f, 2.0f, 1.0f }, 2, seed + 613u);
	float tone = math::clamp((1.0f - latewood) * 0.82f + (heart - 0.5f) * 0.20f + 0.09f + rays, 0.0f, 1.0f);

	// Narrow natural wood vessel pores and fine grain fibers following the deflected rings.
	Vec3f pore_p = { tp.x + macro_warp * (1.2f / fpx), tp.y, tp.z };
	int pore_x = math::clamp(snap_period(p_sc * 0.75f), 4, 2048);
	int pore_z = math::clamp(snap_period(p_sc * 0.055f), 1, 256);
	float fiber_n = fbm_aniso3_tile(pore_p, { (float)pore_x, (float)pore_x, (float)pore_z }, 4, seed + 719u);

	int vessel_x = math::clamp(snap_period(p_sc), 4, 2048);
	int vessel_z = math::clamp(snap_period(p_sc * 0.08f), 1, 256);
	float vessel_r = ridged_aniso_periodic(pore_p.x, pore_p.y, pore_p.z, vessel_x, p_sc, vessel_z, 2, seed + 823u);
	float vessel_gate = smoothstep_f(
		0.42f,
		0.78f,
		fbm_aniso3_tile(pore_p + (Vec3f){ 0.23f, 0.0f, 0.67f }, { (float)math::max(4, pore_x / 4), (float)math::max(4, pore_x / 4), (float)math::max(2, pore_z) }, 2, seed + 863u)
	);
	float open_pores = smoothstep_f(0.82f, 0.97f, vessel_r) * (0.35f + 0.65f * vessel_gate);
	float micro_grooves = smoothstep_f(0.64f, 0.90f, 1.0f - fiber_n) * 0.30f;
	float early_bias = 0.55f + 0.45f * (1.0f - latewood);
	float pores = math::clamp(math::max(open_pores * early_bias, micro_grooves), 0.0f, 1.0f);

	// Subtle narrow weathered checks stretched ~10:1 along Z.
	float split_mask = 0.0f;
	if (sp_amt > 1e-5f)
	{
		int split_x = math::clamp(snap_period(r_sc * 0.85f), 2, 1024);
		int split_z = math::max(1, split_x / 10);
		float crack_ridge = ridged_aniso_periodic(tp.x + macro_warp * (1.6f / fpx), tp.y, tp.z, split_x, r_sc * 0.85f, split_z, 3, seed + 937u);
		float crack_zone = fbm_aniso3_tile(tp, { (float)math::max(2, px / 5), (float)math::max(2, px / 5), (float)math::max(1, pz / 2) }, 2, seed + 1049u);
		float raw_crack = smoothstep_f(0.84f, 0.965f, crack_ridge) * smoothstep_f(0.45f, 0.78f, crack_zone);
		split_mask = math::clamp(raw_crack * sp_amt, 0.0f, 1.0f);
	}

	float height = math::clamp(
		0.58f + latewood * 0.28f + (fiber_n - 0.5f) * 0.10f - pores * 0.32f - split_mask * 0.48f,
		0.0f,
		1.0f
	);
	return { tone, height, pores, split_mask };
}

<*
 Seamless 2D-tileable (`(X, Z)` periodic modulo 1) sparse corrosion pitting mask in `[0, 1]`.

 @param p : "Sample coordinate (periodic in `p.x` and `p.z` over `[0, 1)`)"
 @param scale : "Primary pit grid frequency (> 0)"
 @param density : "Pit coverage density (clamped to `0..1`)"
 @param seed : "Deterministic hash seed"

 @return "Periodic pit mask in `[0, 1]` (0 = smooth surface, 1 = pit center)"
*>
fn float micro_pitting3_tile(Vec3f p, float scale = 65.0f, float density = 0.45f, uint seed = 0)
{
	float dens = math::clamp(density, 0.0f, 1.0f);
	if (dens <= 1e-5f) return 0.0f;
	float sc = scale > 1e-4f ? scale : 65.0f;
	Vec3f tp = { fract_f(p.x), p.y, fract_f(p.z) };

	int per1 = snap_period(sc);
	int per2 = snap_period(sc * 2.15f);
	float cluster = fbm3_tile(tp + (Vec3f){ 0.43f, 0.91f, 0.27f }, math::max(1.0f, sc * 0.08f), 3, seed + 503u);
	float zone = smoothstep_f(0.28f, 0.72f, cluster);
	float eff_dens = dens * (0.15f + 0.85f * zone);

	float coarse = pit_layer3_periodic({ tp.x * (float)per1, tp.y * (float)per1, tp.z * (float)per1 }, per1, dens, eff_dens, 0.28f, seed);
	float fine = pit_layer3_periodic(
		{ tp.x * (float)per2 + 13.7f, tp.y * (float)per2 + 29.3f, tp.z * (float)per2 + 7.1f },
		per2,
		dens,
		eff_dens,
		0.24f,
		seed + 733u
	);
	return math::clamp(math::max(coarse, fine * 0.85f), 0.0f, 1.0f);
}

<*
 Seamless 2D-tileable (`(X, Z)` periodic modulo 1) multi-frequency grunge blotches and tide marks.

 @param p : "Sample coordinate (periodic in `p.x` and `p.z` over `[0, 1)`)"
 @param scale : "Macro blotch frequency (> 0)"
 @param seed : "Deterministic hash seed"

 @return "Periodic grunge intensity in `[0, 1]`"
*>
fn float grunge_stains3_tile(Vec3f p, float scale = 8.0f, uint seed = 0)
{
	float sc = scale > 1e-4f ? scale : 8.0f;
	Vec3f tp = { fract_f(p.x), p.y, fract_f(p.z) };

	float broad_raw = warped_fbm3_tile(tp, sc, 0.72f, seed + 17u);
	float broad = smoothstep_f(0.30f, 0.70f, broad_raw);

	float ring_field = broad_raw * 0.72f + fbm3_tile(tp + (Vec3f){ 0.53f, 0.21f, 0.87f }, sc * 1.55f, 3, seed + 197u) * 0.28f;
	float contour = 1.0f - math::abs(ring_field * 2.0f - 1.0f);
	float tide_rings = smoothstep_f(0.76f, 0.985f, contour);
	tide_rings *= tide_rings;

	float speck_raw = fbm3_tile(tp + (Vec3f){ 0.14f, 0.37f, 0.69f }, sc * 5.5f, 4, seed + 439u);
	float speck = smoothstep_f(0.32f, 0.68f, speck_raw);

	float stain = 1.0f - (1.0f - broad * 0.96f) * (1.0f - tide_rings * 0.68f);
	return math::clamp(stain * 0.84f + speck * 0.16f, 0.0f, 1.0f);
}

<*
 Seamless 2D-tileable (`(X, Z)` periodic modulo 1) weathering streaks elongated along `+Z`.

 @param p : "Sample coordinate (periodic in `p.x` and `p.z` over `[0, 1)`)"
 @param scale : "Horizontal streak density multiplier (> 0)"
 @param length : "Vertical streak elongation factor (> 0; larger = longer streaks)"
 @param seed : "Deterministic hash seed"

 @return "Periodic drip intensity in `[0, 1]`"
*>
fn float drips3_tile(Vec3f p, float scale = 4.0f, float length = 1.0f, uint seed = 0)
{
	float sc = scale > 1e-4f ? scale : 4.0f;
	float len_inv = 1.0f / math::max(0.15f, length);
	int px1 = math::clamp(snap_period(sc), 1, 1024);
	int pz1 = math::clamp(snap_period(sc * 0.22f * len_inv), 1, 1024);
	int px2 = math::clamp(snap_period(sc * 2.1f), 1, 2048);
	int pz2 = math::clamp(snap_period(sc * 0.36f * len_inv), 1, 1024);
	Vec3f tp = { fract_f(p.x), p.y, fract_f(p.z) };

	// Slight periodic horizontal warp prevents ruler-straight vertical streaks.
	float warp_sc = math::max(1.0f, sc * 0.45f);
	float wx = (fbm3_tile(tp + (Vec3f){ 0.21f, 0.07f, 0.43f }, warp_sc, 2, seed + 811u) - 0.5f) * (0.35f / (float)px1);
	float wz = (fbm3_tile(tp + (Vec3f){ 0.67f, 0.31f, 0.19f }, warp_sc, 2, seed + 907u) - 0.5f) * (0.35f / (float)pz1);

	float broad = smoothstep_f(
		0.42f,
		0.84f,
		ridged_aniso_periodic(tp.x + wx, tp.y, tp.z + wz * 0.25f, px1, sc * 0.16f * len_inv, pz1, 3, seed + 1013u)
	);
	float fine = smoothstep_f(
		0.50f,
		0.90f,
		ridged_aniso_periodic(tp.x - wz * 0.2f, tp.y, tp.z + wx * 0.2f, px2, sc * 0.28f * len_inv, pz2, 2, seed + 1109u)
	);
	float breakup = smoothstep_f(
		0.28f,
		0.78f,
		fbm_aniso3_tile(tp, { math::max(1.0f, sc * 0.35f), math::max(1.0f, sc * 0.35f), math::max(1.0f, sc * 0.30f * len_inv) }, 3, seed + 1217u)
	);
	return math::clamp((broad * 0.65f + fine * 0.55f) * breakup, 0.0f, 1.0f);
}
