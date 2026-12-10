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

<*
 Multi-angle micro-scratch mask in `[0, 1]` suitable for worn metal and paint.
 @param p : "3D sample coordinate"
 @param scale : "Scratch density multiplier"
 @param seed : "Deterministic hash seed"
 @return "Scratch intensity in [0, 1]"
*>
fn float scratches3(Vec3f p, float scale = 12.0f, uint seed = 0)
{
	Vec3f q = p * scale;
	// Three rotated anisotropic ridge layers produce thin intersecting scratches.
	Vec3f r1 = { q.x * 0.86f + q.z * 0.51f, q.y * 1.4f, (-q.x * 0.51f + q.z * 0.86f) * 9.5f };
	Vec3f r2 = { (q.x * 0.42f - q.y * 0.91f) * 8.5f, q.x * 0.91f + q.y * 0.42f, q.z * 1.3f };
	Vec3f r3 = { q.x * 1.2f, (q.y * 0.65f + q.z * 0.76f) * 9.0f, -q.y * 0.76f + q.z * 0.65f };

	float s1 = smoothstep_f(0.84f, 0.97f, ridged3(r1, 2, seed + 401u));
	float s2 = smoothstep_f(0.86f, 0.98f, ridged3(r2, 2, seed + 509u));
	float s3 = smoothstep_f(0.87f, 0.98f, ridged3(r3, 2, seed + 617u));
	float mask = fbm3(q * 0.35f, 2, seed + 701u);
	return math::clamp(math::max(s1, math::max(s2, s3)) * smoothstep_f(0.32f, 0.68f, mask), 0.0f, 1.0f);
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
