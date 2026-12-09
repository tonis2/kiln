<*
 Zero-allocation 3D object-space procedural PBR smart presets and shared triplanar pattern helpers.

 All presets operate in native right-handed Y-up space (`ctx.bbox.y` is normalized height)
 and respond directly to baked AO, convex edge wear, and concave cavity masks.
*>
module kiln::tex;

import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when a preset identifier cannot be mapped to any `PresetKind`. *>
excuse UNKNOWN_PRESET;

<* Built-in 3D procedural smart material presets. *>
enum PresetKind : char (String id_name, String desc)
{
	RUSTED_STEEL      { "rusted_steel",      "Brushed steel with cavity-driven pitted iron-oxide rust blooms" },
	PAINTED_METAL     { "painted_metal",     "Satin industrial paint with chipped edges revealing scratched steel" },
	BRUSHED_STEEL     { "brushed_steel",     "Anisotropic directional brushed steel with micro-scratches and oiled crevices" },
	WEATHERED_COPPER  { "weathered_copper",  "Warm metallic copper with matte teal verdigris patina in cavities and streaks" },
	ANODIZED_ALUMINUM { "anodized_aluminum", "Bead-blasted anodized aluminum with bright raw metallic edge scuffs" },
	RALLY_PAINT       { "rally_paint",       "Automotive paint with orange-peel clearcoat, chipped edges, and lower-Y road grime" },
	CAST_IRON         { "cast_iron",         "Rough dark sand-cast pitted iron with burnished metallic edges" },
	CONCRETE          { "concrete",          "Poured architectural concrete with aggregate pores, mottling, and damp moss" },
	OAK_WOOD          { "oak_wood",          "3D cylindrical oak growth rings with anisotropic wood fiber grain and satin varnish" },
	RUBBER_TIRE       { "rubber_tire",       "Matte dark vulcanized rubber with micro-pebble grain and lower-Y road dust" },
	STONE_BRICK       { "stone_brick",       "3D triplanar running-bond dressed stone blocks with recessed mortar and moss" },
	FABRIC            { "fabric",            "3D woven cloth cross-hatch fibers with soft roughness and fold variation" },
	STYLIZED_PAINT    { "stylized_paint",    "Painterly hand-brushed color modulation with crisp edge rim highlights and cavity shading" },
}

<* Tuning parameters passed into `eval_preset`. *>
struct PresetParams
{
	<* Selected smart material preset. *>
	PresetKind kind;
	<* When true, `color` overrides the preset's default base sRGB color. *>
	bool has_color;
	<* Optional base sRGB color override in `[0, 1]`. *>
	Vec3f color;
	<* Rust, patina, or moss intensity in `[0, 1]`. *>
	float rust;
	<* Edge wear, chipping, or burnish intensity in `[0, 1]`. *>
	float wear;
	<* Crevice grime, oil, or lower-Y road dust intensity in `[0, 1]`. *>
	float grime;
	<* Surface micro-scratch intensity in `[0, 1]`. *>
	float scratches;
	<* World-space frequency multiplier (`<= 0` defaults to `1.0`). *>
	float scale;
	<* Deterministic noise hash seed. *>
	uint seed;
}

<*
 Return the canonical snake_case identifier for `self`.

 @param self : "Preset variant"

 @return "Canonical identifier string"
*>
fn String PresetKind.id(self) => self.id_name;

<*
 Return a short human-readable description of `self`.

 Named `summary` because C3 0.8.6 reserves `.description` as the built-in enum identifier property.

 @param self : "Preset variant"

 @return "Description string"
*>
fn String PresetKind.summary(self) => self.desc;

<*
 Return a short human-readable description of `kind`.

 @param kind : "Preset variant"

 @return "Description string"
*>
fn String preset_description(PresetKind kind) => kind.desc;

<*
 Build default physically-tuned `PresetParams` for `kind`.

 @param kind : "Preset variant"

 @return "Default parameter struct for `kind`"
*>
fn PresetParams default_preset_params(PresetKind kind)
{
	PresetParams p = {
		.kind = kind,
		.has_color = false,
		.scale = 1.0f,
		.seed = 0,
	};
	switch (kind)
	{
		case RUSTED_STEEL:
			p.color = { 0.55f, 0.57f, 0.60f };
			p.rust = 0.58f;
			p.wear = 0.45f;
			p.grime = 0.35f;
			p.scratches = 0.40f;
		case PAINTED_METAL:
			p.color = { 0.24f, 0.35f, 0.39f };
			p.rust = 0.15f;
			p.wear = 0.55f;
			p.grime = 0.30f;
			p.scratches = 0.35f;
		case BRUSHED_STEEL:
			p.color = { 0.68f, 0.70f, 0.73f };
			p.rust = 0.05f;
			p.wear = 0.25f;
			p.grime = 0.28f;
			p.scratches = 0.45f;
		case WEATHERED_COPPER:
			p.color = { 0.76f, 0.44f, 0.28f };
			p.rust = 0.55f;
			p.wear = 0.35f;
			p.grime = 0.30f;
			p.scratches = 0.25f;
		case ANODIZED_ALUMINUM:
			p.color = { 0.30f, 0.39f, 0.50f };
			p.rust = 0.0f;
			p.wear = 0.40f;
			p.grime = 0.15f;
			p.scratches = 0.30f;
		case RALLY_PAINT:
			p.color = { 0.78f, 0.13f, 0.11f };
			p.rust = 0.0f;
			p.wear = 0.45f;
			p.grime = 0.50f;
			p.scratches = 0.30f;
		case CAST_IRON:
			p.color = { 0.19f, 0.20f, 0.21f };
			p.rust = 0.20f;
			p.wear = 0.50f;
			p.grime = 0.35f;
			p.scratches = 0.25f;
		case CONCRETE:
			p.color = { 0.58f, 0.57f, 0.54f };
			p.rust = 0.28f;
			p.wear = 0.30f;
			p.grime = 0.45f;
			p.scratches = 0.15f;
		case OAK_WOOD:
			p.color = { 0.49f, 0.32f, 0.17f };
			p.rust = 0.0f;
			p.wear = 0.28f;
			p.grime = 0.25f;
			p.scratches = 0.20f;
		case RUBBER_TIRE:
			p.color = { 0.10f, 0.10f, 0.11f };
			p.rust = 0.0f;
			p.wear = 0.30f;
			p.grime = 0.48f;
			p.scratches = 0.20f;
		case STONE_BRICK:
			p.color = { 0.50f, 0.45f, 0.39f };
			p.rust = 0.32f;
			p.wear = 0.35f;
			p.grime = 0.40f;
			p.scratches = 0.15f;
		case FABRIC:
			p.color = { 0.34f, 0.39f, 0.45f };
			p.rust = 0.0f;
			p.wear = 0.22f;
			p.grime = 0.25f;
			p.scratches = 0.10f;
		case STYLIZED_PAINT:
			p.color = { 0.32f, 0.52f, 0.68f };
			p.rust = 0.0f;
			p.wear = 0.62f;
			p.grime = 0.42f;
			p.scratches = 0.15f;
	}
	return p;
}

<*
 Parse a preset name or common alias (case-insensitive, `-` treated as `_`).

 @param [in] name : "Preset identifier or alias"

 @return "Matched `PresetKind`"
 @return? UNKNOWN_PRESET
*>
fn PresetKind? parse_preset(String name)
{
	if (name.len == 0 || name.len > 64) return UNKNOWN_PRESET~;

	char[64] norm;
	for (sz i = 0; i < name.len; i++)
	{
		char c = name[i];
		if (c >= 'A' && c <= 'Z') c = (char)(c + ('a' - 'A'));
		if (c == '-' || c == ' ') c = '_';
		norm[i] = c;
	}
	String key = (String)norm[:name.len];

	switch (key)
	{
		case "rusted_steel":
		case "rust":
		case "rusted":
			return RUSTED_STEEL;
		case "painted_metal":
		case "paint":
		case "painted":
			return PAINTED_METAL;
		case "brushed_steel":
		case "steel":
		case "brushed":
		case "metal":
			return BRUSHED_STEEL;
		case "weathered_copper":
		case "copper":
		case "bronze":
		case "patina":
			return WEATHERED_COPPER;
		case "anodized_aluminum":
		case "aluminum":
		case "aluminium":
		case "anodized":
			return ANODIZED_ALUMINUM;
		case "rally_paint":
		case "rally":
		case "car_paint":
		case "auto_paint":
			return RALLY_PAINT;
		case "cast_iron":
		case "iron":
			return CAST_IRON;
		case "concrete":
		case "cement":
			return CONCRETE;
		case "oak_wood":
		case "wood":
		case "oak":
		case "timber":
			return OAK_WOOD;
		case "rubber_tire":
		case "rubber":
		case "tire":
		case "tyre":
			return RUBBER_TIRE;
		case "stone_brick":
		case "brick":
		case "bricks":
		case "stone":
			return STONE_BRICK;
		case "fabric":
		case "cloth":
		case "textile":
		case "canvas":
			return FABRIC;
		case "stylized_paint":
		case "stylized":
		case "painterly":
			return STYLIZED_PAINT;
		default:
			return UNKNOWN_PRESET~;
	}
}

// --- Shared zero-allocation 3D procedural helpers used by both presets and the Tex-Pipe VM ---

fn Vec3f clamp_rgb(Vec3f c) @private @inline
{
	return {
		math::clamp(c.x, 0.0f, 1.0f),
		math::clamp(c.y, 0.0f, 1.0f),
		math::clamp(c.z, 0.0f, 1.0f),
	};
}

fn Vec3f triplanar_weights(Vec3f normal) @private @inline
{
	Vec3f an = { math::abs(normal.x), math::abs(normal.y), math::abs(normal.z) };
	Vec3f w = an * an;
	w = w * w;
	float sum = w.x + w.y + w.z;
	if (sum <= 1e-8f) return { 0.0f, 1.0f, 0.0f };
	return w / sum;
}

fn float cell_hash2(int x, int y, uint seed) @private @inline
{
	uint h = (uint)x * 374_761_393u + (uint)y * 668_265_263u + seed * 1_597_334_677u;
	h = (h ^ (h >> 13)) * 1_274_126_177u;
	h ^= h >> 16;
	return (float)(h & 0x00FF_FFFFu) * (1.0f / 16_777_216.0f);
}

struct BrickSample @private
{
	float brick_mask;   // 1 on brick face, 0 in recessed mortar
	float height;       // beveled relief in [0, 1]
	float tint;         // per-brick random value in [0, 1]
}

fn BrickSample eval_bricks_2d(float u, float v, float scale, float mortar, uint seed) @private
{
	float m = math::clamp(mortar, 0.005f, 0.45f);
	float gy = v * scale;
	int row = (int)math::floor(gy);
	float fy = gy - (float)row;

	float offset = ((row & 1) != 0) ? 0.5f : 0.0f;
	float gx = u * (scale * 0.5f) + offset;
	int col = (int)math::floor(gx);
	float fx = gx - (float)col;

	float mx = m * 0.25f;
	float my = m * 0.5f;
	float dx = math::min(fx, 1.0f - fx);
	float dy = math::min(fy, 1.0f - fy);
	float aa = math::max(0.008f, m * 0.24f);

	float bx = kmath::smoothstep_f(mx, mx + aa * 0.5f, dx);
	float by = kmath::smoothstep_f(my, my + aa, dy);
	float mask = bx * by;

	float bevel_x = kmath::smoothstep_f(mx * 0.7f, mx + aa * 1.4f, dx);
	float bevel_y = kmath::smoothstep_f(my * 0.7f, my + aa * 2.2f, dy);
	float h = bevel_x * bevel_y;
	float tint = cell_hash2(col, row, seed);

	return { .brick_mask = mask, .height = h, .tint = tint };
}

fn BrickSample eval_bricks_3d(Vec3f pos, Vec3f normal, float scale, float mortar, uint seed) @private
{
	Vec3f w = triplanar_weights(normal);
	// Y-up: side planes map vertical courses onto Y; top/bottom map onto XZ.
	BrickSample s_x = eval_bricks_2d(pos.z, pos.y, scale, mortar, seed + 13u);
	BrickSample s_y = eval_bricks_2d(pos.x, pos.z, scale, mortar, seed + 29u);
	BrickSample s_z = eval_bricks_2d(pos.x, pos.y, scale, mortar, seed + 47u);

	return {
		.brick_mask = s_x.brick_mask * w.x + s_y.brick_mask * w.y + s_z.brick_mask * w.z,
		.height = s_x.height * w.x + s_y.height * w.y + s_z.height * w.z,
		.tint = s_x.tint * w.x + s_y.tint * w.y + s_z.tint * w.z,
	};
}

struct TwillSample @private
{
	float strand_a;   // blend weight toward strand A vs B in [0, 1]
	float height;     // woven tow elevation in [0, 1]
	float shade;      // inter-tow crevice darkening multiplier in [0.5, 1]
}

fn TwillSample eval_twill_2d(float u, float v, float scale) @private
{
	float gx = u * scale;
	float gy = v * scale;
	int ix = (int)math::floor(gx);
	int iy = (int)math::floor(gy);
	float fx = gx - (float)ix;
	float fy = gy - (float)iy;

	int phase = (ix + iy) & 3;
	bool warp_top = phase < 2;
	float across = warp_top ? fx : fy;
	float along = warp_top ? fy : fx;
	float half_span = warp_top
		? ((phase == 0 ? along : 1.0f + along) * 0.5f)
		: ((phase == 2 ? along : 1.0f + along) * 0.5f);

	float cross_arch = math::sin(across * (float)math::PI);
	float long_arch = 0.45f + 0.55f * math::sin(half_span * (float)math::PI);
	return {
		.strand_a = warp_top ? 1.0f : 0.0f,
		.height = cross_arch * long_arch,
		.shade = 0.58f + 0.42f * cross_arch,
	};
}

fn TwillSample eval_twill_3d(Vec3f pos, Vec3f normal, float scale) @private
{
	Vec3f w = triplanar_weights(normal);
	TwillSample s_x = eval_twill_2d(pos.z, pos.y, scale);
	TwillSample s_y = eval_twill_2d(pos.x, pos.z, scale);
	TwillSample s_z = eval_twill_2d(pos.x, pos.y, scale);
	return {
		.strand_a = s_x.strand_a * w.x + s_y.strand_a * w.y + s_z.strand_a * w.z,
		.height = s_x.height * w.x + s_y.height * w.y + s_z.height * w.z,
		.shade = s_x.shade * w.x + s_y.shade * w.y + s_z.shade * w.z,
	};
}

struct HexSample @private
{
	float panel_mask; // 1 inside hex cell, 0 inside gap
	float height;     // beveled hex height in [0, 1]
}

fn HexSample eval_hex_2d(float u, float v, float scale, float gap) @private
{
	const float SQRT3 = 1.7320508f;
	float px = u * scale;
	float py = v * scale;

	float rx = 1.0f;
	float ry = SQRT3;
	float hx = 0.5f;
	float hy = SQRT3 * 0.5f;

	float ax = px - math::floor(px / rx) * rx - hx;
	float ay = py - math::floor(py / ry) * ry - hy;

	float pbx = px - hx;
	float pby = py - hy;
	float bx = pbx - math::floor(pbx / rx) * rx - hx;
	float by = pby - math::floor(pby / ry) * ry - hy;

	bool use_a = (ax * ax + ay * ay) < (bx * bx + by * by);
	float gx = math::abs(use_a ? ax : bx);
	float gy = math::abs(use_a ? ay : by);

	float hex_r = math::max(gx, gx * 0.5f + gy * (SQRT3 * 0.5f));
	float edge_dist = math::max(0.0f, 0.5f - hex_r);
	float g = math::clamp(gap, 0.005f, 0.45f) * 0.5f;

	return {
		.panel_mask = kmath::smoothstep_f(g * 0.55f, g * 1.35f, edge_dist),
		.height = kmath::smoothstep_f(g * 0.35f, g * 2.1f, edge_dist),
	};
}

fn HexSample eval_hex_3d(Vec3f pos, Vec3f normal, float scale, float gap) @private
{
	Vec3f w = triplanar_weights(normal);
	HexSample s_x = eval_hex_2d(pos.z, pos.y, scale, gap);
	HexSample s_y = eval_hex_2d(pos.x, pos.z, scale, gap);
	HexSample s_z = eval_hex_2d(pos.x, pos.y, scale, gap);
	return {
		.panel_mask = s_x.panel_mask * w.x + s_y.panel_mask * w.y + s_z.panel_mask * w.z,
		.height = s_x.height * w.x + s_y.height * w.y + s_z.height * w.z,
	};
}

fn float eval_panel_seam_2d(float u, float v, float scale, float width) @private
{
	float fx = kmath::fract_f(u * scale);
	float fy = kmath::fract_f(v * scale);
	float dx = math::min(fx, 1.0f - fx);
	float dy = math::min(fy, 1.0f - fy);
	float d = math::min(dx, dy);
	float hw = math::clamp(width, 0.001f, 0.45f) * 0.5f;
	return 1.0f - kmath::smoothstep_f(hw * 0.4f, hw * 1.35f, d);
}

fn float eval_panel_lines_3d(Vec3f pos, Vec3f normal, float scale, float width) @private
{
	Vec3f w = triplanar_weights(normal);
	float s_x = eval_panel_seam_2d(pos.z, pos.y, scale, width);
	float s_y = eval_panel_seam_2d(pos.x, pos.z, scale, width);
	float s_z = eval_panel_seam_2d(pos.x, pos.y, scale, width);
	return math::clamp(s_x * w.x + s_y * w.y + s_z * w.z, 0.0f, 1.0f);
}

fn float eval_cloth_weave_2d(float u, float v, float scale) @private
{
	float pu = u * scale * (float)math::PI * 2.0f;
	float pv = v * scale * (float)math::PI * 2.0f;
	float warp = math::sin(pu) * math::cos(pv * 0.5f);
	float weft = math::sin(pv) * math::sin(pu * 0.5f);
	return math::clamp(0.5f + 0.35f * (warp + weft), 0.0f, 1.0f);
}

// --- Preset evaluators (all zero-allocation, native Y-up) ---

fn PbrSample eval_rusted_steel(EvalCtx* ctx, Vec3f base_col, Vec3f p, float rust, float wear, float grime, float scratch_amt, uint seed) @private
{
	float brush = kmath::brushed3(p, { 5.0f, 44.0f, 44.0f }, seed + 11u);
	float sc = kmath::scratches3(p, 11.0f, seed + 23u) * scratch_amt;
	float n_macro = kmath::fbm3(p * 3.4f, 4, seed + 37u);
	float n_detail = kmath::ridged3(p * 9.0f, 3, seed + 53u);
	Vec2f wor = kmath::worley3(p * 6.5f, seed + 71u);

	// Steel base
	Vec3f steel_col = base_col * (0.86f + 0.24f * brush);
	steel_col = steel_col.lerp({ 0.78f, 0.80f, 0.83f }, sc * 0.65f);
	float steel_r = math::clamp(0.26f + 0.14f * (1.0f - brush) + 0.08f * sc, 0.08f, 0.95f);
	float steel_h = (brush - 0.5f) * 0.03f - sc * 0.05f;

	// Rust blooms concentrate in cavities, occluded creases, and Worley pockets.
	float rust_field = n_macro * 0.48f + (1.0f - wor.x) * 0.28f + ctx.cavity * 0.45f + (1.0f - ctx.ao) * 0.25f;
	float rust_mask = rust > 0.001f
		? kmath::smoothstep_f(0.52f - 0.34f * rust, 0.78f - 0.26f * rust, rust_field)
		: 0.0f;

	Vec3f rust_dark = { 0.24f, 0.09f, 0.04f };
	Vec3f rust_bright = { 0.56f, 0.22f, 0.07f };
	Vec3f rust_col = rust_dark.lerp(rust_bright, kmath::smoothstep_f(0.25f, 0.78f, n_detail));
	float pit = (1.0f - wor.x) * 0.10f + (n_detail - 0.5f) * 0.06f;
	float rust_h = -0.07f - pit * 0.8f + (n_macro - 0.5f) * 0.05f;

	// Burnished edge wear cuts back through thin rust on sharp convex edges.
	float edge_burnish = kmath::smoothstep_f(0.30f, 0.78f, ctx.edge_wear * wear * (0.65f + 0.55f * n_detail));
	float eff_rust = rust_mask * (1.0f - edge_burnish * 0.75f);

	Vec3f col = steel_col.lerp(rust_col, eff_rust);
	float rough = kmath::lerp_f(steel_r, 0.86f + 0.08f * n_macro, eff_rust);
	float metal = kmath::lerp_f(0.95f, 0.0f, kmath::smoothstep_f(0.15f, 0.75f, eff_rust));
	float h = kmath::lerp_f(steel_h, rust_h, eff_rust);

	// Bright edge burnish + dark cavity grime
	col = col.lerp({ 0.78f, 0.80f, 0.84f }, edge_burnish * 0.55f);
	rough = kmath::lerp_f(rough, 0.20f, edge_burnish * 0.65f);
	metal = kmath::lerp_f(metal, 0.96f, edge_burnish * 0.65f);

	float dirt = math::clamp(ctx.cavity * grime * (0.5f + 0.5f * n_macro), 0.0f, 1.0f);
	col = col.lerp({ 0.08f, 0.07f, 0.06f }, dirt * 0.55f);
	rough = kmath::lerp_f(rough, 0.92f, dirt * 0.45f);

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = math::clamp(metal, 0.0f, 1.0f),
		.ao = 1.0f,
		.height = h,
	};
}

fn PbrSample eval_painted_metal(EvalCtx* ctx, Vec3f base_col, Vec3f p, float rust, float wear, float grime, float scratch_amt, uint seed) @private
{
	float stipple = kmath::perlin3_01(p * 34.0f, seed + 13u);
	float mottle = kmath::fbm3(p * 4.5f, 3, seed + 29u);
	float ridge = kmath::ridged3(p * 9.5f, 4, seed + 47u);
	float sc = kmath::scratches3(p, 13.0f, seed + 61u) * scratch_amt;

	Vec3f paint_col = base_col * (0.90f + 0.16f * mottle);
	float paint_r = 0.36f + 0.12f * mottle + 0.04f * stipple;
	float paint_h = 0.11f + (stipple - 0.5f) * 0.018f;

	// Edge chips reveal primer ring and bare scratched steel with a physical bump step.
	float chip_drive = ctx.edge_wear * (0.45f + 0.95f * wear) * (0.45f + 0.85f * ridge) + sc * 0.42f * wear;
	float primer_mask = kmath::smoothstep_f(0.28f, 0.42f, chip_drive);
	float bare_mask = kmath::smoothstep_f(0.40f, 0.56f, chip_drive);

	Vec3f primer_col = { 0.44f, 0.43f, 0.40f };
	Vec3f steel_col = (Vec3f){ 0.65f, 0.67f, 0.70f } * (0.88f + 0.22f * kmath::brushed3(p, { 8.0f, 40.0f, 40.0f }, seed + 79u));

	Vec3f col = paint_col.lerp(primer_col, primer_mask);
	col = col.lerp(steel_col, bare_mask);
	float rough = kmath::lerp_f(paint_r, 0.68f, primer_mask);
	rough = kmath::lerp_f(rough, 0.26f + 0.12f * sc, bare_mask);
	float metal = kmath::lerp_f(0.04f, 0.94f, bare_mask);
	float h = kmath::lerp_f(paint_h, 0.04f, primer_mask);
	h = kmath::lerp_f(h, -0.05f - sc * 0.04f, bare_mask);

	// Optional touch of rust in deep crevices
	float cav_rust = math::clamp(ctx.cavity * rust * kmath::fbm3(p * 7.0f, 3, seed + 97u) * 1.4f, 0.0f, 1.0f);
	col = col.lerp({ 0.38f, 0.15f, 0.06f }, cav_rust * 0.75f);
	rough = kmath::lerp_f(rough, 0.88f, cav_rust * 0.7f);
	metal = kmath::lerp_f(metal, 0.0f, cav_rust * 0.8f);

	// Crevice grime
	float dirt = math::clamp(ctx.cavity * grime * (0.55f + 0.45f * mottle), 0.0f, 1.0f);
	col = col.lerp({ 0.10f, 0.09f, 0.08f }, dirt * 0.65f);
	rough = kmath::lerp_f(rough, 0.90f, dirt * 0.55f);

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = math::clamp(metal, 0.0f, 1.0f),
		.ao = 1.0f,
		.height = h,
	};
}

fn PbrSample eval_brushed_steel(EvalCtx* ctx, Vec3f base_col, Vec3f p, float rust, float wear, float grime, float scratch_amt, uint seed) @private
{
	Vec3f w = triplanar_weights(ctx.normal);
	float bx = kmath::brushed3(p, { 46.0f, 46.0f, 5.0f }, seed + 11u);
	float by = kmath::brushed3(p, { 5.0f, 46.0f, 46.0f }, seed + 23u);
	float bz = kmath::brushed3(p, { 5.0f, 46.0f, 46.0f }, seed + 37u);
	float brush = bx * w.x + by * w.y + bz * w.z;

	float sc = kmath::scratches3(p, 15.0f, seed + 53u) * scratch_amt;
	float oil = kmath::fbm3(p * 5.0f, 3, seed + 71u);

	Vec3f col = base_col * (0.85f + 0.26f * brush);
	col = col.lerp({ 0.84f, 0.86f, 0.89f }, sc * 0.5f + ctx.edge_wear * wear * 0.35f);
	float rough = 0.21f + 0.16f * (1.0f - brush) + 0.12f * sc;
	float metal = 0.96f;
	float h = (brush - 0.5f) * 0.085f - sc * 0.09f;

	// Oiled crevice darkening
	float crevice = math::clamp((ctx.cavity * 0.85f + (1.0f - ctx.ao) * 0.35f) * grime * (0.6f + 0.4f * oil), 0.0f, 1.0f);
	col = col.lerp({ 0.11f, 0.11f, 0.12f }, crevice * 0.72f);
	rough = kmath::lerp_f(rough, 0.58f, crevice * 0.65f);
	metal = kmath::lerp_f(metal, 0.35f, crevice * 0.65f);

	// Light surface tarnish if rust > 0
	float tarnish = math::clamp(ctx.cavity * rust * oil, 0.0f, 1.0f);
	col = col.lerp({ 0.35f, 0.18f, 0.09f }, tarnish * 0.5f);
	rough = kmath::lerp_f(rough, 0.78f, tarnish * 0.5f);
	metal = kmath::lerp_f(metal, 0.15f, tarnish * 0.6f);

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = math::clamp(metal, 0.0f, 1.0f),
		.ao = 1.0f,
		.height = h,
	};
}

fn PbrSample eval_weathered_copper(EvalCtx* ctx, Vec3f base_col, Vec3f p, float rust, float wear, float grime, float scratch_amt, uint seed) @private
{
	float warp = kmath::warped_fbm3(p * 3.2f, 0.65f, 4, seed + 17u);
	float streak = kmath::fbm3({ p.x * 7.5f, p.y * 1.9f, p.z * 7.5f }, 3, seed + 31u);
	float micro = kmath::perlin3_01(p * 28.0f, seed + 47u);
	float sc = kmath::scratches3(p, 12.0f, seed + 61u) * scratch_amt;

	// Warm aged bronze/copper base
	Vec3f dark_copper = base_col * 0.52f;
	Vec3f col = dark_copper.lerp(base_col, 0.45f + 0.55f * warp);
	float rough = 0.24f + 0.18f * (1.0f - warp) + 0.08f * sc;
	float metal = 0.95f;
	float h = (warp - 0.5f) * 0.04f + (micro - 0.5f) * 0.02f - sc * 0.04f;

	// Verdigris patina collects in cavities, upward faces, and rain streaks from upper Y.
	float up_bias = math::max(0.0f, ctx.normal.y) * 0.35f + kmath::smoothstep_f(0.35f, 0.95f, ctx.bbox.y) * 0.25f * streak;
	float pat_field = ctx.cavity * 0.62f + up_bias + streak * 0.35f + (1.0f - ctx.ao) * 0.20f;
	float patina = rust > 0.001f
		? kmath::smoothstep_f(0.55f - 0.36f * rust, 0.85f - 0.28f * rust, pat_field)
		: 0.0f;

	// Burnished copper edges stay bright and metallic.
	float edge_polish = kmath::smoothstep_f(0.25f, 0.75f, ctx.edge_wear * wear);
	patina *= (1.0f - edge_polish * 0.80f);

	Vec3f teal_a = { 0.22f, 0.54f, 0.48f };
	Vec3f teal_b = { 0.40f, 0.68f, 0.58f };
	Vec3f pat_col = teal_a.lerp(teal_b, micro);

	col = col.lerp(pat_col, patina);
	rough = kmath::lerp_f(rough, 0.84f + 0.08f * micro, patina);
	metal = kmath::lerp_f(metal, 0.04f, kmath::smoothstep_f(0.15f, 0.70f, patina));
	h += patina * (0.06f + 0.03f * micro);

	// Burnished edge highlight + dark crevice grime
	col = col.lerp(clamp_rgb(base_col * 1.22f), edge_polish * 0.55f);
	rough = kmath::lerp_f(rough, 0.18f, edge_polish * 0.6f);
	metal = kmath::lerp_f(metal, 0.97f, edge_polish * 0.5f);

	float dirt = math::clamp(ctx.cavity * grime * 0.5f, 0.0f, 1.0f);
	col = col.lerp({ 0.08f, 0.09f, 0.08f }, dirt * 0.45f);

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = math::clamp(metal, 0.0f, 1.0f),
		.ao = 1.0f,
		.height = h,
	};
}

fn PbrSample eval_anodized_aluminum(EvalCtx* ctx, Vec3f base_col, Vec3f p, float wear, float grime, float scratch_amt, uint seed) @private
{
	float bead_fine = kmath::perlin3_01(p * 64.0f, seed + 13u);
	float bead_cell = kmath::worley3(p * 42.0f, seed + 29u).x;
	float mottle = kmath::fbm3(p * 10.0f, 3, seed + 47u);
	float sc = kmath::scratches3(p, 16.0f, seed + 67u) * scratch_amt;

	float grain = bead_fine * 0.55f + bead_cell * 0.45f;
	Vec3f col = base_col * (0.92f + 0.14f * mottle);
	float rough = 0.29f + 0.09f * grain;
	float metal = 0.88f;
	float h = (grain - 0.5f) * 0.065f;

	// Bright raw silver aluminum scuffs along sharp edges and micro-scratches.
	float scuff = kmath::smoothstep_f(0.28f, 0.72f, ctx.edge_wear * wear * (0.65f + 0.55f * mottle) + sc * 0.65f);
	col = col.lerp({ 0.82f, 0.84f, 0.87f }, scuff * 0.85f);
	rough = kmath::lerp_f(rough, 0.19f, scuff * 0.75f);
	metal = kmath::lerp_f(metal, 0.97f, scuff * 0.85f);
	h -= scuff * 0.04f + sc * 0.07f;

	// Subtle dark crevice handling grime
	float dirt = math::clamp(ctx.cavity * grime * (0.5f + 0.5f * mottle), 0.0f, 1.0f);
	col = col.lerp({ 0.10f, 0.11f, 0.12f }, dirt * 0.5f);
	rough = kmath::lerp_f(rough, 0.65f, dirt * 0.5f);

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = math::clamp(metal, 0.0f, 1.0f),
		.ao = 1.0f,
		.height = h,
	};
}

fn PbrSample eval_rally_paint(EvalCtx* ctx, Vec3f base_col, Vec3f p, float wear, float grime, float scratch_amt, uint seed) @private
{
	float orange_peel = kmath::perlin3_01(p * 46.0f, seed + 17u) * 0.65f + kmath::fbm3(p * 22.0f, 2, seed + 31u) * 0.35f;
	float ridge = kmath::ridged3(p * 11.0f, 3, seed + 53u);
	float sc = kmath::scratches3(p, 14.0f, seed + 71u) * scratch_amt;
	float mud_noise = kmath::fbm3(p * 5.5f, 4, seed + 89u);
	float splatter = 1.0f - kmath::worley3(p * 14.0f, seed + 107u).x;

	// Glossy metallic-flake rally paint with subtle orange-peel clearcoat relief.
	Vec3f col = base_col;
	float rough = 0.15f + 0.07f * orange_peel + 0.18f * sc;
	float metal = 0.18f;
	float h = 0.08f + (orange_peel - 0.5f) * 0.024f - sc * 0.03f;

	// Edge stone chips revealing bare steel
	float chip = kmath::smoothstep_f(0.36f, 0.58f, ctx.edge_wear * wear * (0.55f + 0.80f * ridge));
	col = col.lerp({ 0.66f, 0.68f, 0.71f }, chip);
	rough = kmath::lerp_f(rough, 0.28f, chip);
	metal = kmath::lerp_f(metal, 0.92f, chip);
	h = kmath::lerp_f(h, -0.04f, chip);

	// Lower-Y road grime and mud splatter (Y-up: `ctx.bbox.y` near 0 is wheel/ground level).
	float low_y = kmath::smoothstep_f(0.28f, 0.0f, ctx.bbox.y);
	float mud_field = low_y * (0.48f + 0.72f * mud_noise) + low_y * splatter * 0.35f + ctx.cavity * 0.32f * mud_noise;
	float mud = grime > 0.001f
		? kmath::smoothstep_f(0.36f - 0.24f * grime, 0.72f - 0.22f * grime, mud_field)
		: 0.0f;

	Vec3f mud_col = (Vec3f){ 0.24f, 0.19f, 0.14f }.lerp({ 0.36f, 0.30f, 0.22f }, mud_noise);
	col = col.lerp(mud_col, mud);
	rough = kmath::lerp_f(rough, 0.90f, mud);
	metal = kmath::lerp_f(metal, 0.0f, mud);
	h += mud * (0.06f + 0.05f * splatter);

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = math::clamp(metal, 0.0f, 1.0f),
		.ao = 1.0f,
		.height = h,
	};
}

fn PbrSample eval_cast_iron(EvalCtx* ctx, Vec3f base_col, Vec3f p, float rust, float wear, float grime, uint seed) @private
{
	Vec2f wor = kmath::worley3(p * 20.0f, seed + 19u);
	float fbm = kmath::fbm3(p * 12.0f, 4, seed + 37u);
	float ridge = kmath::ridged3(p * 26.0f, 3, seed + 59u);

	// Heavy sand-cast pebble and pit height
	float pit = kmath::smoothstep_f(0.10f, 0.48f, wor.x);
	float h = (fbm - 0.5f) * 0.10f + (pit - 0.5f) * 0.12f + (ridge - 0.5f) * 0.04f;

	Vec3f col = base_col * (0.76f + 0.36f * fbm) * (0.82f + 0.18f * pit);
	float rough = 0.56f + 0.20f * (1.0f - pit) + 0.10f * (1.0f - fbm);
	float metal = 0.84f;

	// Burnished bright iron on convex edges
	float burnish = kmath::smoothstep_f(0.24f, 0.72f, ctx.edge_wear * wear * (0.65f + 0.45f * fbm));
	col = col.lerp({ 0.48f, 0.50f, 0.54f }, burnish * 0.78f);
	rough = kmath::lerp_f(rough, 0.28f, burnish * 0.78f);
	metal = kmath::lerp_f(metal, 0.95f, burnish * 0.70f);
	h = kmath::lerp_f(h, 0.04f, burnish * 0.45f);

	// Dark oxide & soot in cavities
	float cav_ox = math::clamp(ctx.cavity * rust * (0.5f + 0.5f * fbm), 0.0f, 1.0f);
	col = col.lerp({ 0.30f, 0.13f, 0.06f }, cav_ox * 0.65f);
	rough = kmath::lerp_f(rough, 0.90f, cav_ox * 0.65f);
	metal = kmath::lerp_f(metal, 0.05f, cav_ox * 0.75f);

	float soot = math::clamp(ctx.cavity * grime * 0.6f, 0.0f, 1.0f);
	col = col.lerp({ 0.07f, 0.07f, 0.08f }, soot * 0.55f);

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = math::clamp(metal, 0.0f, 1.0f),
		.ao = 1.0f,
		.height = h,
	};
}

fn PbrSample eval_concrete(EvalCtx* ctx, Vec3f base_col, Vec3f p, float rust, float wear, float grime, uint seed) @private
{
	float mottle = kmath::warped_fbm3(p * 2.4f, 0.55f, 4, seed + 13u);
	float grain = kmath::fbm3(p * 11.0f, 4, seed + 29u);
	float pores = kmath::worley3(p * 24.0f, seed + 47u).x;
	float fine = kmath::perlin3_01(p * 38.0f, seed + 71u);

	float pore_pit = 1.0f - kmath::smoothstep_f(0.08f, 0.26f, pores);
	Vec3f col = base_col * (0.82f + 0.28f * mottle) * (0.90f + 0.16f * grain);
	col *= (1.0f - pore_pit * 0.32f);
	float rough = 0.80f + 0.14f * (1.0f - grain) + 0.06f * pore_pit;
	float h = (grain - 0.5f) * 0.08f + (fine - 0.5f) * 0.03f - pore_pit * 0.12f;

	// Chipped dusty pale edges
	float edge_chip = kmath::smoothstep_f(0.32f, 0.78f, ctx.edge_wear * wear * (0.55f + 0.65f * grain));
	col = col.lerp(clamp_rgb(base_col * 1.24f), edge_chip * 0.55f);
	rough = kmath::lerp_f(rough, 0.94f, edge_chip * 0.5f);

	// Ground dampness & crevice grime (Y-up: `ctx.bbox.y` near 0)
	float ground = kmath::smoothstep_f(0.24f, 0.0f, ctx.bbox.y);
	float damp = math::clamp((ground * 0.65f + ctx.cavity * 0.65f + (1.0f - ctx.ao) * 0.25f) * grime * (0.55f + 0.45f * mottle), 0.0f, 1.0f);
	col = col.lerp({ 0.22f, 0.22f, 0.20f }, damp * 0.62f);
	rough = kmath::lerp_f(rough, 0.68f, damp * 0.35f);

	// Moss collecting in damp crevices and ground/upward ledges (driven by `rust` param)
	float moss_field = (ground * 0.55f + ctx.cavity * 0.55f + math::max(0.0f, ctx.normal.y) * 0.30f) * mottle;
	float moss = rust > 0.001f
		? kmath::smoothstep_f(0.45f - 0.30f * rust, 0.78f - 0.25f * rust, moss_field)
		: 0.0f;
	col = col.lerp({ 0.20f, 0.31f, 0.14f }, moss * 0.80f);
	rough = kmath::lerp_f(rough, 0.95f, moss * 0.75f);
	h += moss * 0.04f;

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = 0.0f,
		.ao = 1.0f,
		.height = h,
	};
}

fn PbrSample eval_oak_wood(EvalCtx* ctx, Vec3f base_col, Vec3f p, float wear, float grime, float scratch_amt, uint seed) @private
{
	// 3D cylindrical growth rings running along Y with organic domain warp.
	float warp = kmath::warped_fbm3({ p.x * 1.4f, p.y * 0.45f, p.z * 1.4f }, 0.70f, 3, seed + 17u);
	float radial = math::sqrt(p.x * p.x + p.z * p.z) * 14.0f + warp * 6.5f;
	float ring_wave = math::sin(radial * (float)math::PI * 2.0f) * 0.5f + 0.5f;
	float latewood = kmath::smoothstep_f(0.28f, 0.82f, ring_wave);

	// Anisotropic longitudinal wood fibers and fine vessels along Y.
	float fiber = kmath::brushed3(p, { 34.0f, 4.5f, 34.0f }, seed + 41u);
	float pores = kmath::brushed3(p, { 72.0f, 9.0f, 72.0f }, seed + 67u);
	float pore_groove = 1.0f - kmath::smoothstep_f(0.22f, 0.42f, pores);
	float sc = kmath::scratches3(p, 10.0f, seed + 83u) * scratch_amt;

	Vec3f dark_wood = base_col * 0.52f;
	Vec3f light_wood = clamp_rgb(base_col * 1.18f);
	Vec3f col = dark_wood.lerp(light_wood, latewood * 0.78f + fiber * 0.22f);
	col *= (1.0f - pore_groove * 0.22f);

	// Satin wood varnish: smoother on dense wood, rougher in open pores and worn edges.
	float rough = 0.34f + 0.16f * (1.0f - latewood) + 0.18f * pore_groove + 0.12f * sc;
	float h = (latewood - 0.5f) * 0.045f + (fiber - 0.5f) * 0.03f - pore_groove * 0.06f - sc * 0.04f;

	// Worn raw wood edges
	float worn = kmath::smoothstep_f(0.28f, 0.75f, ctx.edge_wear * wear * (0.6f + 0.5f * fiber));
	col = col.lerp(clamp_rgb(base_col * 1.32f), worn * 0.55f);
	rough = kmath::lerp_f(rough, 0.78f, worn * 0.7f);

	// Crevice grime
	float dirt = math::clamp(ctx.cavity * grime * (0.55f + 0.45f * fiber), 0.0f, 1.0f);
	col = col.lerp({ 0.08f, 0.06f, 0.04f }, dirt * 0.60f);
	rough = kmath::lerp_f(rough, 0.88f, dirt * 0.55f);

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = 0.0f,
		.ao = 1.0f,
		.height = h,
	};
}

fn PbrSample eval_rubber_tire(EvalCtx* ctx, Vec3f base_col, Vec3f p, float wear, float grime, float scratch_amt, uint seed) @private
{
	float pebble = kmath::worley3(p * 36.0f, seed + 13u).x;
	float grain = kmath::fbm3(p * 24.0f, 3, seed + 29u);
	float sc = kmath::scratches3(p, 14.0f, seed + 47u) * scratch_amt;
	float dust_n = kmath::fbm3(p * 6.0f, 3, seed + 67u);

	Vec3f col = base_col * (0.86f + 0.24f * grain);
	float rough = 0.78f + 0.14f * (1.0f - pebble) + 0.06f * sc;
	float h = (pebble - 0.5f) * 0.055f + (grain - 0.5f) * 0.035f - sc * 0.04f;

	// Chalky rubber scuffing on worn edges
	float scuff = kmath::smoothstep_f(0.30f, 0.78f, ctx.edge_wear * wear * (0.55f + 0.55f * grain));
	col = col.lerp({ 0.22f, 0.22f, 0.23f }, scuff * 0.55f);
	rough = kmath::lerp_f(rough, 0.94f, scuff * 0.5f);

	// Lower-Y dry road dust and tread crevice dust (Y-up: `ctx.bbox.y`)
	float low_y = kmath::smoothstep_f(0.30f, 0.0f, ctx.bbox.y);
	float dust_field = low_y * (0.45f + 0.70f * dust_n) + ctx.cavity * 0.60f * (0.5f + 0.5f * dust_n);
	float dust = grime > 0.001f
		? kmath::smoothstep_f(0.35f - 0.22f * grime, 0.75f - 0.22f * grime, dust_field)
		: 0.0f;
	col = col.lerp({ 0.44f, 0.40f, 0.34f }, dust * 0.68f);
	rough = kmath::lerp_f(rough, 0.96f, dust * 0.75f);

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = 0.0f,
		.ao = 1.0f,
		.height = h,
	};
}

fn PbrSample eval_stone_brick(EvalCtx* ctx, Vec3f base_col, Vec3f p, float rust, float wear, float grime, uint seed) @private
{
	// Slightly perturb brick coordinates so dressed stone edges look hand-cut.
	Vec3f jitter = {
		(kmath::fbm3(p * 4.0f, 2, seed + 11u) - 0.5f) * 0.025f,
		(kmath::fbm3(p * 4.0f + (Vec3f){ 5.2f, 1.7f, 8.3f }, 2, seed + 23u) - 0.5f) * 0.025f,
		(kmath::fbm3(p * 4.0f + (Vec3f){ 9.1f, 6.4f, 2.8f }, 2, seed + 37u) - 0.5f) * 0.025f,
	};
	BrickSample br = eval_bricks_3d(p + jitter, ctx.normal, 5.5f, 0.09f, seed + 53u);

	float rock_ridge = kmath::ridged3(p * 12.0f, 4, seed + 71u);
	float rock_fbm = kmath::fbm3(p * 7.5f, 3, seed + 89u);
	float mortar_grain = kmath::perlin3_01(p * 32.0f, seed + 107u);

	// Per-block warm/cool variation
	Vec3f warm_shift = { 1.08f, 1.02f, 0.94f };
	Vec3f cool_shift = { 0.88f, 0.92f, 0.98f };
	Vec3f tint = cool_shift.lerp(warm_shift, br.tint);
	Vec3f stone_col = base_col * tint * (0.80f + 0.34f * rock_fbm);
	stone_col = stone_col.lerp(stone_col * 1.15f, rock_ridge * 0.25f);

	Vec3f mortar_col = (Vec3f){ 0.54f, 0.52f, 0.48f } * (0.88f + 0.20f * mortar_grain);

	Vec3f col = mortar_col.lerp(stone_col, br.brick_mask);
	float rough = kmath::lerp_f(0.95f, 0.78f + 0.14f * (1.0f - rock_ridge), br.brick_mask);
	float h = -0.14f + br.height * 0.24f + br.brick_mask * ((rock_ridge - 0.5f) * 0.08f + (rock_fbm - 0.5f) * 0.05f)
		+ (1.0f - br.brick_mask) * (mortar_grain - 0.5f) * 0.03f;

	// Worn stone edges
	float edge_w = kmath::smoothstep_f(0.30f, 0.76f, ctx.edge_wear * wear * br.brick_mask);
	col = col.lerp(clamp_rgb(base_col * 1.28f), edge_w * 0.45f);

	// Moss in mortar seams, cavities, and upward-facing ledges
	float mortar_mask = 1.0f - br.brick_mask;
	float moss_field = (mortar_mask * 0.65f + ctx.cavity * 0.55f + math::max(0.0f, ctx.normal.y) * 0.30f) * rock_fbm;
	float moss = rust > 0.001f
		? kmath::smoothstep_f(0.42f - 0.28f * rust, 0.74f - 0.24f * rust, moss_field)
		: 0.0f;
	col = col.lerp({ 0.19f, 0.31f, 0.14f }, moss * 0.85f);
	rough = kmath::lerp_f(rough, 0.96f, moss * 0.8f);
	h += moss * 0.04f;

	// Crevice grime
	float dirt = math::clamp((ctx.cavity * 0.7f + mortar_mask * 0.35f) * grime, 0.0f, 1.0f);
	col = col.lerp({ 0.12f, 0.11f, 0.10f }, dirt * 0.45f);

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = 0.0f,
		.ao = math::clamp(1.0f - mortar_mask * 0.25f, 0.0f, 1.0f),
		.height = h,
	};
}

fn PbrSample eval_fabric(EvalCtx* ctx, Vec3f base_col, Vec3f p, float wear, float grime, uint seed) @private
{
	Vec3f w = triplanar_weights(ctx.normal);
	float wx = eval_cloth_weave_2d(p.z, p.y, 28.0f);
	float wy = eval_cloth_weave_2d(p.x, p.z, 28.0f);
	float wz = eval_cloth_weave_2d(p.x, p.y, 28.0f);
	float weave = wx * w.x + wy * w.y + wz * w.z;

	float slub = kmath::fbm3(p * 14.0f, 3, seed + 19u);
	float fold = kmath::fbm3(p * 3.2f, 3, seed + 43u);

	Vec3f col = base_col * (0.82f + 0.26f * weave) * (0.90f + 0.18f * fold);
	float rough = 0.84f + 0.12f * (1.0f - weave);
	float h = (weave - 0.5f) * 0.10f + (slub - 0.5f) * 0.04f;

	// Subtle lighter frayed edge highlights
	float fray = kmath::smoothstep_f(0.28f, 0.76f, ctx.edge_wear * wear * (0.6f + 0.5f * slub));
	col = col.lerp(clamp_rgb(base_col * 1.28f + (Vec3f){ 0.08f, 0.08f, 0.08f }), fray * 0.48f);
	rough = kmath::lerp_f(rough, 0.97f, fray * 0.6f);

	// Fold & crevice darkening
	float shade = math::clamp((ctx.cavity * 0.75f + (1.0f - ctx.ao) * 0.30f) * grime, 0.0f, 1.0f);
	col = col.lerp(base_col * 0.32f, shade * 0.65f);

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = 0.0f,
		.ao = 1.0f,
		.height = h,
	};
}

fn PbrSample eval_stylized_paint(EvalCtx* ctx, Vec3f base_col, Vec3f p, float wear, float grime, uint seed) @private
{
	float stroke = kmath::brushed3(p, { 16.0f, 4.5f, 16.0f }, seed + 17u);
	float dab = kmath::warped_fbm3(p * 3.8f, 0.60f, 3, seed + 41u);
	// Soft painterly quantization blends broad brush patches cleanly.
	float patch = kmath::smoothstep_f(0.22f, 0.78f, dab * 0.7f + stroke * 0.3f);

	// Warm highlights and cooler shadows around base color
	Vec3f cool_tint = clamp_rgb((Vec3f){ base_col.x * 0.72f, base_col.y * 0.80f, base_col.z * 0.94f });
	Vec3f warm_tint = clamp_rgb((Vec3f){ base_col.x * 1.16f + 0.04f, base_col.y * 1.12f + 0.03f, base_col.z * 1.02f });
	Vec3f col = cool_tint.lerp(warm_tint, patch);

	// Subtle vertical Y-up stylized gradient (brighter top, richer dark bottom)
	float grad = kmath::smoothstep_f(0.0f, 1.0f, ctx.bbox.y);
	col = col.lerp(clamp_rgb(col * 1.14f), grad * 0.25f);
	col = col.lerp(col * 0.76f, (1.0f - grad) * 0.22f);

	// Crisp bright hand-painted edge wear rim highlight
	float rim = kmath::smoothstep_f(0.22f, 0.64f, ctx.edge_wear * (0.45f + 0.85f * wear) * (0.65f + 0.50f * stroke));
	Vec3f rim_col = clamp_rgb(base_col * 1.45f + (Vec3f){ 0.20f, 0.19f, 0.16f });
	col = col.lerp(rim_col, rim * 0.78f);

	// Deep saturated cavity shading
	float cav = kmath::smoothstep_f(0.18f, 0.72f, ctx.cavity * (0.45f + 0.85f * grime));
	Vec3f cav_col = { base_col.x * 0.26f, base_col.y * 0.28f, base_col.z * 0.38f };
	col = col.lerp(cav_col, cav * 0.72f);

	float rough = math::clamp(0.54f + 0.16f * (1.0f - stroke) - rim * 0.12f + cav * 0.16f, 0.02f, 1.0f);
	float h = (stroke - 0.5f) * 0.055f + (dab - 0.5f) * 0.04f + rim * 0.02f - cav * 0.03f;

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = rough,
		.metallic = 0.05f,
		.ao = 1.0f,
		.height = h,
	};
}

<*
 Evaluate a 3D procedural smart material preset at `ctx` without heap allocation.

 @param [&in] ctx : "Per-texel 3D position, Y-up bbox, normal, AO, edge wear, and cavity"
 @param [&in] params : "Preset variant and tuning parameters"

 @return "Physically-clamped procedural PBR sample"
*>
fn PbrSample eval_preset(EvalCtx* ctx, PresetParams* params)
{
	PresetParams def = default_preset_params(params.kind);
	Vec3f base_col = params.has_color ? clamp_rgb(params.color) : def.color;
	float scale = params.scale > 1e-4f ? params.scale : 1.0f;
	float rust = math::clamp(params.rust, 0.0f, 1.0f);
	float wear = math::clamp(params.wear, 0.0f, 1.0f);
	float grime = math::clamp(params.grime, 0.0f, 1.0f);
	float scratches = math::clamp(params.scratches, 0.0f, 1.0f);
	uint seed = params.seed;
	Vec3f p = ctx.pos * scale;

	switch (params.kind)
	{
		case RUSTED_STEEL:      return eval_rusted_steel(ctx, base_col, p, rust, wear, grime, scratches, seed);
		case PAINTED_METAL:     return eval_painted_metal(ctx, base_col, p, rust, wear, grime, scratches, seed);
		case BRUSHED_STEEL:     return eval_brushed_steel(ctx, base_col, p, rust, wear, grime, scratches, seed);
		case WEATHERED_COPPER:  return eval_weathered_copper(ctx, base_col, p, rust, wear, grime, scratches, seed);
		case ANODIZED_ALUMINUM: return eval_anodized_aluminum(ctx, base_col, p, wear, grime, scratches, seed);
		case RALLY_PAINT:       return eval_rally_paint(ctx, base_col, p, wear, grime, scratches, seed);
		case CAST_IRON:         return eval_cast_iron(ctx, base_col, p, rust, wear, grime, seed);
		case CONCRETE:          return eval_concrete(ctx, base_col, p, rust, wear, grime, seed);
		case OAK_WOOD:          return eval_oak_wood(ctx, base_col, p, wear, grime, scratches, seed);
		case RUBBER_TIRE:       return eval_rubber_tire(ctx, base_col, p, wear, grime, scratches, seed);
		case STONE_BRICK:       return eval_stone_brick(ctx, base_col, p, rust, wear, grime, seed);
		case FABRIC:            return eval_fabric(ctx, base_col, p, wear, grime, seed);
		case STYLIZED_PAINT:    return eval_stylized_paint(ctx, base_col, p, wear, grime, seed);
	}
}
