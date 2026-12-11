<*
 Zero-allocation 3D object-space procedural PBR smart presets and shared triplanar pattern helpers.

 All presets operate in native right-handed Y-up space (`ctx.bbox.y` is normalized height)
 and respond directly to baked AO, convex edge wear, concave cavity, and signed mean curvature.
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
	CONCRETE          { "concrete",          "Architectural poured concrete with mineral aggregate, rain streaks, and damp moss" },
	OAK_WOOD          { "oak_wood",          "3D cylindrical oak growth rings with anisotropic wood fiber grain and satin varnish" },
	RUBBER_TIRE       { "rubber_tire",       "Matte dark vulcanized rubber with micro-pebble grain and lower-Y road dust" },
	STONE_BRICK       { "stone_brick",       "3D triplanar running-bond dressed stone blocks with recessed mortar and moss" },
	FABRIC            { "fabric",            "3D woven cloth cross-hatch fibers with soft grazing sheen and fold variation" },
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
			p.color = { 0.78f, 0.80f, 0.83f };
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
			p.color = { 0.79f, 0.81f, 0.84f };
			p.rust = 0.05f;
			p.wear = 0.25f;
			p.grime = 0.28f;
			p.scratches = 0.45f;
		case WEATHERED_COPPER:
			p.color = { 0.94f, 0.74f, 0.64f };
			p.rust = 0.55f;
			p.wear = 0.35f;
			p.grime = 0.30f;
			p.scratches = 0.25f;
		case ANODIZED_ALUMINUM:
			p.color = { 0.68f, 0.76f, 0.86f };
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
			p.color = { 0.74f, 0.76f, 0.79f };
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

fn float effective_wear(EvalCtx* ctx) @private @inline
{
	return math::max(ctx.edge_wear, kmath::smoothstep_f(0.15f, 0.70f, ctx.curvature) * 0.75f);
}

fn float effective_cavity(EvalCtx* ctx) @private @inline
{
	return math::max(ctx.cavity, kmath::smoothstep_f(0.15f, 0.70f, -ctx.curvature) * 0.75f);
}

fn float vertical_factor(Vec3f normal) @private @inline
{
	return kmath::smoothstep_f(0.92f, 0.22f, math::abs(normal.y));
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
	float tint;         // per-brick primary hash in [0, 1]
	float rough_var;    // per-brick roughness/mineral hash in [0, 1]
	float relief_var;   // per-brick proudness/lightness hash in [0, 1]
	float face_tilt;    // subtle per-brick plane tilt in [-1, 1]
	float edge_chip;    // perimeter bevel band peaking along brick borders in [0, 1]
	float below_seam;   // peaks directly beneath horizontal mortar courses in [0, 1]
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

	float inner_x = kmath::smoothstep_f(mx + aa * 0.4f, mx + aa * 3.0f, dx);
	float inner_y = kmath::smoothstep_f(my + aa * 0.5f, my + aa * 4.2f, dy);
	float edge_chip = mask * (1.0f - inner_x * inner_y);
	float below_seam = kmath::smoothstep_f(0.28f, 0.94f, fy) * mask;

	float tint = cell_hash2(col, row, seed);
	float rough_var = cell_hash2(col, row, seed + 101u);
	float relief_var = cell_hash2(col, row, seed + 211u);
	float tilt_u = (cell_hash2(col, row, seed + 307u) - 0.5f) * 2.0f;
	float tilt_v = (cell_hash2(col, row, seed + 401u) - 0.5f) * 2.0f;
	float face_tilt = ((fx - 0.5f) * tilt_u + (fy - 0.5f) * tilt_v) * mask;

	return {
		.brick_mask = mask,
		.height = h,
		.tint = tint,
		.rough_var = rough_var,
		.relief_var = relief_var,
		.face_tilt = face_tilt,
		.edge_chip = edge_chip,
		.below_seam = below_seam,
	};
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
		.rough_var = s_x.rough_var * w.x + s_y.rough_var * w.y + s_z.rough_var * w.z,
		.relief_var = s_x.relief_var * w.x + s_y.relief_var * w.y + s_z.relief_var * w.z,
		.face_tilt = s_x.face_tilt * w.x + s_y.face_tilt * w.y + s_z.face_tilt * w.z,
		.edge_chip = s_x.edge_chip * w.x + s_y.edge_chip * w.y + s_z.edge_chip * w.z,
		.below_seam = s_x.below_seam * w.x + s_y.below_seam * w.y + s_z.below_seam * w.z,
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

fn float eval_panel_hash_2d(float u, float v, float scale, uint seed) @private @inline
{
	int ix = (int)math::floor(u * scale);
	int iy = (int)math::floor(v * scale);
	return cell_hash2(ix, iy, seed);
}

fn Vec2f eval_panel_cell_3d(Vec3f pos, Vec3f normal, float scale, uint seed) @private
{
	Vec3f w = triplanar_weights(normal);
	float ax = eval_panel_hash_2d(pos.z, pos.y, scale, seed + 19u);
	float ay = eval_panel_hash_2d(pos.x, pos.z, scale, seed + 43u);
	float az = eval_panel_hash_2d(pos.x, pos.y, scale, seed + 71u);
	float rx = eval_panel_hash_2d(pos.z, pos.y, scale, seed + 137u);
	float ry = eval_panel_hash_2d(pos.x, pos.z, scale, seed + 191u);
	float rz = eval_panel_hash_2d(pos.x, pos.y, scale, seed + 251u);
	return {
		ax * w.x + ay * w.y + az * w.z,
		rx * w.x + ry * w.y + rz * w.z,
	};
}

struct ClothWeaveSample @private
{
	float height;       // over-under yarn elevation in [0, 1]
	float warp_weight;  // 1 on warp yarn, 0 on weft yarn
	float gap_ao;       // inter-yarn crevice shading multiplier in [0.62, 1]
}

fn ClothWeaveSample eval_cloth_weave_2d(float u, float v, float scale) @private
{
	float gx = u * scale;
	float gy = v * scale;
	int ix = (int)math::floor(gx);
	int iy = (int)math::floor(gy);
	float fx = gx - (float)ix;
	float fy = gy - (float)iy;

	bool warp_over = ((ix + iy) & 1) == 0;
	float across = warp_over ? fx : fy;
	float along = warp_over ? fy : fx;

	// Rounded yarn cross-section plus over-under longitudinal arch and fine ply twist.
	float cross_s = math::sin(across * (float)math::PI);
	float cross_h = cross_s * (0.62f + 0.38f * cross_s);
	float arch = 0.42f + 0.58f * math::sin(along * (float)math::PI);
	float twist = 0.94f + 0.06f * math::sin((along * 6.0f + across * 2.0f) * (float)math::PI);

	return {
		.height = math::clamp(cross_h * arch * twist, 0.0f, 1.0f),
		.warp_weight = warp_over ? 1.0f : 0.0f,
		.gap_ao = 0.62f + 0.38f * cross_h,
	};
}

fn ClothWeaveSample eval_cloth_weave_3d(Vec3f pos, Vec3f normal, float scale) @private
{
	Vec3f w = triplanar_weights(normal);
	ClothWeaveSample s_x = eval_cloth_weave_2d(pos.z, pos.y, scale);
	ClothWeaveSample s_y = eval_cloth_weave_2d(pos.x, pos.z, scale);
	ClothWeaveSample s_z = eval_cloth_weave_2d(pos.x, pos.y, scale);
	return {
		.height = s_x.height * w.x + s_y.height * w.y + s_z.height * w.z,
		.warp_weight = s_x.warp_weight * w.x + s_y.warp_weight * w.y + s_z.warp_weight * w.z,
		.gap_ao = s_x.gap_ao * w.x + s_y.gap_ao * w.y + s_z.gap_ao * w.z,
	};
}

// --- Preset evaluators (all zero-allocation, native Y-up) ---

fn PbrSample eval_rusted_steel(EvalCtx* ctx, Vec3f base_col, Vec3f p, float rust, float wear, float grime, float scratch_amt, uint seed) @private
{
	float eff_wear = effective_wear(ctx);
	float eff_cav = effective_cavity(ctx);
	float vert = vertical_factor(ctx.normal);

	float brush = kmath::fbm_aniso3(p, { 4.5f, 34.0f, 34.0f }, 4, seed + 11u);
	float sc = kmath::scratches3(p, 12.0f, seed + 23u) * scratch_amt;
	float grunge = kmath::grunge_stains3(p, 5.5f, seed + 29u);
	float n_macro = kmath::warped_fbm3(p * 3.2f, 0.50f, 4, seed + 37u);
	float n_detail = kmath::ridged3(p * 9.5f, 3, seed + 53u);
	float pits = kmath::micro_pitting3(p, 52.0f, 0.42f, seed + 61u);
	Vec2f wor = kmath::worley3(p * 7.5f, seed + 71u);
	float drip = kmath::drips3(p, 4.6f, 1.45f, seed + 89u);

	// Bright physical steel F0; surface aging is driven by roughness breakup rather than dark albedo.
	Vec3f burnish_col = clamp_rgb(base_col * 1.08f + (Vec3f){ 0.03f, 0.03f, 0.04f });
	Vec3f steel_col = clamp_rgb(base_col * (0.95f + 0.09f * brush));
	steel_col = steel_col.lerp(burnish_col, sc * 0.55f);
	float steel_r = math::clamp(0.19f + 0.14f * (1.0f - brush) + 0.13f * grunge + 0.06f * sc, 0.14f, 0.52f);
	float steel_h = 0.020f + (brush - 0.5f) * 0.016f - sc * 0.034f;
	float steel_detail = (brush - 0.5f) * 0.020f - sc * 0.030f;

	// Rust blooms concentrate in cavities, occluded creases, Worley pockets, and -Y oxide drips.
	float rust_drip = drip * vert * (0.35f + 0.65f * math::clamp(eff_cav + (1.0f - ctx.ao) * 0.65f, 0.0f, 1.0f));
	float rust_field = n_macro * 0.42f + (1.0f - wor.x) * 0.22f + eff_cav * 0.50f + (1.0f - ctx.ao) * 0.26f + rust_drip * 0.46f;
	float rust_lo = 0.56f - 0.34f * rust;
	float rust_mask = rust > 0.001f
		? kmath::smoothstep_f(rust_lo, rust_lo + 0.15f, rust_field)
		: 0.0f;

	Vec3f rust_dark = { 0.20f, 0.07f, 0.03f };
	Vec3f rust_mid = { 0.44f, 0.15f, 0.05f };
	Vec3f rust_orange = { 0.64f, 0.27f, 0.08f };
	Vec3f rust_col = rust_dark.lerp(rust_mid, kmath::smoothstep_f(0.20f, 0.65f, n_detail));
	rust_col = rust_col.lerp(rust_orange, kmath::smoothstep_f(0.45f, 0.88f, n_detail * 0.55f + rust_drip * 0.55f));
	rust_col *= (1.0f - pits * 0.32f);
	float pit_depth = (1.0f - wor.x) * 0.085f + (n_detail - 0.5f) * 0.060f + pits * 0.065f;
	float rust_h = -0.070f - pit_depth * 0.78f + (n_macro - 0.5f) * 0.045f;
	float rust_detail = (n_detail - 0.5f) * 0.030f - pits * 0.045f;

	// Burnished bare steel cuts cleanly back through crusty dielectric oxide on convex edges.
	float edge_burnish = kmath::smoothstep_f(0.22f, 0.68f, eff_wear * (0.65f + 0.50f * n_detail)) * kmath::smoothstep_f(0.0f, 0.60f, wear);
	float eff_rust = rust_mask * (1.0f - edge_burnish * 0.92f);
	float rust_dielectric = kmath::smoothstep_f(0.18f, 0.45f, eff_rust);

	Vec3f col = steel_col.lerp(rust_col, eff_rust);
	float rough = kmath::lerp_f(steel_r, 0.84f + 0.10f * n_macro + 0.04f * pits, eff_rust);
	float metal = kmath::lerp_f(1.0f, 0.0f, rust_dielectric);
	float h = kmath::lerp_f(steel_h, rust_h, eff_rust);
	float detail_b = kmath::lerp_f(steel_detail, rust_detail, eff_rust);

	// Bright glossy edge burnish
	col = col.lerp(burnish_col, edge_burnish * 0.72f);
	rough = kmath::lerp_f(rough, 0.14f, edge_burnish * 0.82f);
	metal = kmath::lerp_f(metal, 1.0f, kmath::smoothstep_f(0.20f, 0.55f, edge_burnish));

	// Crisp dielectric crevice grime drops metallic to 0 rather than darkening metal F0.
	float dirt = kmath::smoothstep_f(0.20f, 0.52f, eff_cav * grime * (0.50f + 0.50f * n_macro));
	col = col.lerp({ 0.09f, 0.08f, 0.07f }, dirt * 0.84f);
	rough = kmath::lerp_f(rough, 0.90f, dirt * 0.88f);
	metal = kmath::lerp_f(metal, 0.0f, kmath::smoothstep_f(0.15f, 0.45f, dirt));

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = math::clamp(metal, 0.0f, 1.0f),
		.ao = 1.0f,
		.height = h,
		.detail_bump = detail_b,
		.normal_strength = 1.0f,
	};
}

fn PbrSample eval_painted_metal(EvalCtx* ctx, Vec3f base_col, Vec3f p, float rust, float wear, float grime, float scratch_amt, uint seed) @private
{
	float eff_wear = effective_wear(ctx);
	float eff_cav = effective_cavity(ctx);
	float vert = vertical_factor(ctx.normal);

	float orange_peel = kmath::fbm3(p * 30.0f, 2, seed + 13u);
	float mottle = kmath::warped_fbm3(p * 3.8f, 0.40f, 3, seed + 29u);
	float smudge = kmath::fbm3(p * 8.5f, 3, seed + 37u);
	float ridge = kmath::ridged3(p * 10.5f, 4, seed + 47u);
	float sc = kmath::scratches3(p, 14.0f, seed + 61u) * scratch_amt;
	float drip = kmath::drips3(p, 5.2f, 1.35f, seed + 113u);

	float smudge_s = kmath::smoothstep_f(0.26f, 0.74f, smudge);
	float mottle_s = kmath::smoothstep_f(0.28f, 0.72f, mottle);

	Vec3f paint_col = base_col * (0.91f + 0.16f * mottle_s);
	float paint_r = 0.28f + 0.16f * smudge_s + 0.06f * (1.0f - mottle_s) + 0.03f * orange_peel + 0.14f * sc;
	float paint_h = 0.12f + (orange_peel - 0.5f) * 0.018f - sc * 0.048f;
	float paint_detail = (orange_peel - 0.5f) * 0.022f - sc * 0.028f;

	// Two-stage chipped paint: pale matte dielectric primer rim around bright bare steel.
	float chip_drive = eff_wear * (0.42f + 0.98f * wear) * (0.42f + 0.88f * ridge) + sc * 0.40f * wear;
	float primer_mask = kmath::smoothstep_f(0.28f, 0.37f, chip_drive);
	float bare_mask = kmath::smoothstep_f(0.39f, 0.51f, chip_drive);

	Vec3f primer_col = (Vec3f){ 0.64f, 0.64f, 0.62f } * (0.92f + 0.14f * smudge);
	float steel_brush = kmath::fbm_aniso3(p, { 6.5f, 38.0f, 38.0f }, 4, seed + 79u);
	Vec3f steel_col = clamp_rgb((Vec3f){ 0.80f, 0.82f, 0.85f } * (0.95f + 0.09f * steel_brush));

	Vec3f col = paint_col.lerp(primer_col, primer_mask);
	col = col.lerp(steel_col, bare_mask);
	// Hairline scratches scuff intact paint slightly even where they do not reach steel.
	col = col.lerp(primer_col, sc * (1.0f - primer_mask) * 0.24f);

	float rough = kmath::lerp_f(paint_r, 0.78f, primer_mask);
	rough = kmath::lerp_f(rough, 0.18f + 0.09f * (1.0f - steel_brush) + 0.08f * sc, bare_mask);
	float metal = kmath::lerp_f(0.0f, 1.0f, kmath::smoothstep_f(0.18f, 0.48f, bare_mask));
	float h = kmath::lerp_f(paint_h, 0.045f, primer_mask);
	h = kmath::lerp_f(h, -0.055f - sc * 0.045f, bare_mask);
	float detail_b = kmath::lerp_f(paint_detail, (steel_brush - 0.5f) * 0.016f - sc * 0.025f, bare_mask);

	// Vertical -Y dielectric oil and grime streaks leaking beneath cavities and bolts
	float oil_streak = kmath::smoothstep_f(0.16f, 0.50f, drip * vert * grime * math::clamp(eff_cav * 0.90f + (1.0f - ctx.ao) * 0.65f, 0.0f, 1.0f));
	col = col.lerp({ 0.09f, 0.08f, 0.07f }, oil_streak * 0.76f);
	rough = kmath::lerp_f(rough, 0.44f, oil_streak * 0.65f);
	metal = kmath::lerp_f(metal, 0.0f, kmath::smoothstep_f(0.15f, 0.45f, oil_streak));

	// Optional dielectric iron-oxide rust in deep crevices and exposed chips
	float cav_rust = kmath::smoothstep_f(0.18f, 0.50f, (eff_cav * 0.85f + bare_mask * 0.30f) * rust * kmath::fbm3(p * 7.5f, 3, seed + 97u) * 1.45f);
	col = col.lerp({ 0.42f, 0.16f, 0.06f }, cav_rust * 0.88f);
	rough = kmath::lerp_f(rough, 0.89f, cav_rust * 0.88f);
	metal = kmath::lerp_f(metal, 0.0f, kmath::smoothstep_f(0.15f, 0.42f, cav_rust));

	// Dielectric crevice grime
	float dirt = kmath::smoothstep_f(0.18f, 0.52f, (eff_cav * 0.85f + (1.0f - ctx.ao) * 0.25f) * grime * (0.55f + 0.45f * mottle));
	col = col.lerp({ 0.10f, 0.09f, 0.08f }, dirt * 0.82f);
	rough = kmath::lerp_f(rough, 0.90f, dirt * 0.85f);
	metal = kmath::lerp_f(metal, 0.0f, kmath::smoothstep_f(0.15f, 0.45f, dirt));

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = math::clamp(metal, 0.0f, 1.0f),
		.ao = 1.0f,
		.height = h,
		.detail_bump = detail_b,
		.normal_strength = 1.0f,
	};
}

fn PbrSample eval_brushed_steel(EvalCtx* ctx, Vec3f base_col, Vec3f p, float rust, float wear, float grime, float scratch_amt, uint seed) @private
{
	float eff_wear = effective_wear(ctx);
	float eff_cav = effective_cavity(ctx);
	float vert = vertical_factor(ctx.normal);

	Vec3f w = triplanar_weights(ctx.normal);
	float bx = kmath::fbm_aniso3(p, { 34.0f, 34.0f, 3.8f }, 4, seed + 11u);
	float by = kmath::fbm_aniso3(p, { 3.8f, 34.0f, 34.0f }, 4, seed + 23u);
	float bz = kmath::fbm_aniso3(p, { 3.8f, 34.0f, 34.0f }, 4, seed + 37u);
	float brush = bx * w.x + by * w.y + bz * w.z;

	float grunge = kmath::grunge_stains3(p, 4.5f, seed + 47u);
	float sc = kmath::scratches3(p, 15.0f, seed + 53u) * scratch_amt;
	float oil = kmath::fbm3(p * 5.5f, 3, seed + 71u);
	float drip = kmath::drips3(p, 5.5f, 1.35f, seed + 89u);

	float brush_s = kmath::smoothstep_f(0.28f, 0.72f, brush);
	float edge_gleam = kmath::smoothstep_f(0.20f, 0.66f, eff_wear * (0.70f + 0.45f * brush_s)) * kmath::smoothstep_f(0.0f, 0.45f, wear);
	Vec3f gleam_col = clamp_rgb(base_col * 1.08f + (Vec3f){ 0.04f, 0.04f, 0.05f });
	Vec3f col = clamp_rgb(base_col * (0.94f + 0.10f * brush_s));
	col = col.lerp(gleam_col, sc * 0.45f + edge_gleam * 0.55f);
	float rough = 0.16f + 0.13f * (1.0f - brush_s) + 0.12f * grunge + 0.07f * sc;
	rough = kmath::lerp_f(rough, 0.13f, edge_gleam * 0.78f);
	float metal = 1.0f;
	// Clean directional brushing grooves with crisp micro-scratches and zero isotropic sandpaper noise.
	float h = (brush_s - 0.5f) * 0.038f - sc * 0.052f;
	float detail_b = (brush_s - 0.5f) * 0.024f - sc * 0.034f;

	// Crisp dielectric crevice oil/grime buildup + vertical oil runs
	float oil_drip = drip * vert * math::clamp(eff_cav * 0.90f + (1.0f - ctx.ao) * 0.55f, 0.0f, 1.0f);
	float crev_raw = (eff_cav * 0.92f + (1.0f - ctx.ao) * 0.35f + oil_drip * 0.45f) * kmath::smoothstep_f(0.0f, 0.45f, grime) * (0.60f + 0.40f * oil);
	float crevice = kmath::smoothstep_f(0.22f, 0.54f, crev_raw);
	col = col.lerp({ 0.10f, 0.10f, 0.11f }, crevice * 0.86f);
	rough = kmath::lerp_f(rough, 0.82f, crevice * 0.85f);
	metal = kmath::lerp_f(metal, 0.0f, kmath::smoothstep_f(0.16f, 0.46f, crevice));

	// Optional dielectric surface rust in crevices if rust > 0
	float tarnish = kmath::smoothstep_f(0.20f, 0.52f, (eff_cav + oil_drip * 0.50f) * rust * oil * 1.4f);
	col = col.lerp({ 0.40f, 0.18f, 0.08f }, tarnish * 0.86f);
	rough = kmath::lerp_f(rough, 0.88f, tarnish * 0.88f);
	metal = kmath::lerp_f(metal, 0.0f, kmath::smoothstep_f(0.15f, 0.45f, tarnish));

	// Directional tangent-aligned metallic anisotropy, stripped where grime/crevices or rust cover the steel.
	float aniso = math::clamp(
		(0.68f + (brush_s - 0.5f) * 0.12f)
			* (1.0f - kmath::smoothstep_f(0.14f, 0.48f, crevice))
			* (1.0f - kmath::smoothstep_f(0.14f, 0.46f, tarnish)),
		0.0f, 1.0f);

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = math::clamp(metal, 0.0f, 1.0f),
		.ao = 1.0f,
		.height = h,
		.detail_bump = detail_b,
		.normal_strength = 1.0f,
		.anisotropy = aniso,
		.anisotropy_rotation = 0.0f,
	};
}

fn PbrSample eval_weathered_copper(EvalCtx* ctx, Vec3f base_col, Vec3f p, float rust, float wear, float grime, float scratch_amt, uint seed) @private
{
	float eff_wear = effective_wear(ctx);
	float eff_cav = effective_cavity(ctx);
	float vert = vertical_factor(ctx.normal);

	float warp = kmath::warped_fbm3(p * 3.0f, 0.60f, 4, seed + 17u);
	float grunge = kmath::grunge_stains3(p, 5.5f, seed + 31u);
	float fine = kmath::fbm3(p * 18.0f, 3, seed + 47u);
	float sc = kmath::scratches3(p, 13.0f, seed + 61u) * scratch_amt;
	float drip = kmath::drips3(p, 4.4f, 1.55f, seed + 83u);

	// Bright warm physical copper F0; aging reads naturally through roughness variation.
	float warp_s = kmath::smoothstep_f(0.28f, 0.72f, warp);
	Vec3f aged_copper = base_col * (Vec3f){ 0.92f, 0.86f, 0.82f };
	Vec3f bright_copper = clamp_rgb(base_col * (Vec3f){ 1.04f, 1.07f, 1.12f });
	Vec3f col = aged_copper.lerp(bright_copper, 0.35f + 0.65f * warp_s);
	float rough = 0.16f + 0.16f * (1.0f - warp_s) + 0.14f * grunge + 0.06f * sc;
	float metal = 1.0f;
	float copper_h = (warp - 0.5f) * 0.028f - sc * 0.036f;
	float copper_detail = (fine - 0.5f) * 0.010f - sc * 0.024f;

	// Verdigris patina collects in cavities, upward faces, and vertical -Y rain drips.
	float drip_run = drip * vert * (0.50f + 0.50f * math::clamp(eff_cav + (1.0f - ctx.ao) * 0.70f, 0.0f, 1.0f));
	float up_bias = math::max(0.0f, ctx.normal.y) * 0.34f + kmath::smoothstep_f(0.35f, 0.95f, ctx.bbox.y) * 0.18f * warp;
	float pat_field = eff_cav * 0.64f + drip_run * 0.76f + up_bias + (1.0f - ctx.ao) * 0.24f;
	float pat_lo = 0.54f - 0.34f * rust;
	float patina = rust > 0.001f
		? kmath::smoothstep_f(pat_lo, pat_lo + 0.16f, pat_field)
		: 0.0f;

	// Shiny burnished copper ridges cut cleanly back through chalky matte dielectric patina.
	float edge_polish = kmath::smoothstep_f(0.18f, 0.66f, eff_wear * (0.68f + 0.45f * warp)) * kmath::smoothstep_f(0.0f, 0.50f, wear);
	patina *= (1.0f - edge_polish * 0.92f);

	Vec3f teal_deep = { 0.18f, 0.44f, 0.39f };
	Vec3f teal_chalk = { 0.44f, 0.70f, 0.60f };
	Vec3f pat_col = teal_deep.lerp(teal_chalk, kmath::smoothstep_f(0.25f, 0.80f, fine * 0.65f + drip * 0.35f));

	col = col.lerp(pat_col, patina);
	rough = kmath::lerp_f(rough, 0.85f + 0.10f * fine, patina);
	metal = kmath::lerp_f(metal, 0.0f, kmath::smoothstep_f(0.18f, 0.44f, patina));
	float h = copper_h + patina * (0.050f + 0.030f * fine);
	float detail_b = kmath::lerp_f(copper_detail, (fine - 0.5f) * 0.032f, patina);

	// Bright burnished copper edge highlight
	Vec3f edge_col = clamp_rgb(base_col * (Vec3f){ 1.06f, 1.12f, 1.18f });
	col = col.lerp(edge_col, edge_polish * 0.76f);
	rough = kmath::lerp_f(rough, 0.14f, edge_polish * 0.84f);
	metal = kmath::lerp_f(metal, 1.0f, kmath::smoothstep_f(0.20f, 0.55f, edge_polish));

	// Crisp dielectric dark-umber crevice grime
	float dirt = kmath::smoothstep_f(0.20f, 0.54f, eff_cav * grime * (0.55f + 0.45f * warp));
	col = col.lerp({ 0.10f, 0.08f, 0.06f }, dirt * 0.82f);
	rough = kmath::lerp_f(rough, 0.88f, dirt * 0.88f);
	metal = kmath::lerp_f(metal, 0.0f, kmath::smoothstep_f(0.16f, 0.46f, dirt));

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = math::clamp(metal, 0.0f, 1.0f),
		.ao = 1.0f,
		.height = h,
		.detail_bump = detail_b,
		.normal_strength = 1.0f,
	};
}

fn PbrSample eval_anodized_aluminum(EvalCtx* ctx, Vec3f base_col, Vec3f p, float wear, float grime, float scratch_amt, uint seed) @private
{
	float eff_wear = effective_wear(ctx);
	float eff_cav = effective_cavity(ctx);
	float vert = vertical_factor(ctx.normal);

	float bead_fine = kmath::fbm3(p * 30.0f, 2, seed + 13u);
	float mottle = kmath::fbm3(p * 7.5f, 3, seed + 47u);
	float handle = kmath::fbm3(p * 3.2f, 2, seed + 59u);
	float sc = kmath::scratches3(p, 16.0f, seed + 67u) * scratch_amt;
	float drip = kmath::drips3(p, 5.5f, 1.30f, seed + 83u);

	float handle_s = kmath::smoothstep_f(0.28f, 0.72f, handle);
	Vec3f col = clamp_rgb(base_col * (0.96f + 0.07f * mottle));
	float rough = 0.25f + 0.07f * (1.0f - bead_fine) + 0.08f * handle_s;
	float metal = 0.96f;
	float h = (bead_fine - 0.5f) * 0.024f;
	float detail_b = (bead_fine - 0.5f) * 0.026f;

	// Bright raw silver aluminum F0 scuffs along sharp edges, bevels, and micro-scratches.
	float edge_scuff = kmath::smoothstep_f(0.20f, 0.62f, eff_wear * (0.65f + 0.55f * mottle)) * kmath::smoothstep_f(0.0f, 0.55f, wear);
	float scuff = math::clamp(math::max(edge_scuff, kmath::smoothstep_f(0.25f, 0.62f, sc * 0.85f)), 0.0f, 1.0f);
	col = col.lerp({ 0.91f, 0.93f, 0.95f }, scuff * 0.92f);
	rough = kmath::lerp_f(rough, 0.15f, scuff * 0.84f);
	metal = kmath::lerp_f(metal, 1.0f, scuff);
	h -= scuff * 0.026f + sc * 0.044f;
	detail_b -= sc * 0.036f;

	// Crisp dielectric crevice handling grime + subtle vertical condensation streaks
	float streak = drip * vert * math::clamp(eff_cav + (1.0f - ctx.ao) * 0.50f, 0.0f, 1.0f);
	float dirt = kmath::smoothstep_f(0.20f, 0.54f, (eff_cav * 0.85f + streak * 0.40f) * grime * (0.50f + 0.50f * mottle));
	col = col.lerp({ 0.10f, 0.11f, 0.13f }, dirt * 0.82f);
	rough = kmath::lerp_f(rough, 0.84f, dirt * 0.86f);
	metal = kmath::lerp_f(metal, 0.0f, kmath::smoothstep_f(0.16f, 0.46f, dirt));

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = math::clamp(metal, 0.0f, 1.0f),
		.ao = 1.0f,
		.height = h,
		.detail_bump = detail_b,
		.normal_strength = 1.0f,
	};
}

fn PbrSample eval_rally_paint(EvalCtx* ctx, Vec3f base_col, Vec3f p, float wear, float grime, float scratch_amt, uint seed) @private
{
	float eff_wear = effective_wear(ctx);
	float eff_cav = effective_cavity(ctx);
	float vert = vertical_factor(ctx.normal);

	float orange_peel = kmath::fbm3(p * 36.0f, 2, seed + 17u);
	float dust_film = kmath::fbm3(p * 7.5f, 3, seed + 31u);
	float ridge = kmath::ridged3(p * 11.5f, 3, seed + 53u);
	float sc = kmath::scratches3(p, 15.0f, seed + 71u) * scratch_amt;
	float mud_noise = kmath::warped_fbm3(p * 4.8f, 0.45f, 4, seed + 89u);
	float splatter = 1.0f - kmath::smoothstep_f(0.08f, 0.42f, kmath::worley3(p * 14.0f, seed + 107u).x);
	float drip = kmath::drips3(p, 5.5f, 1.40f, seed + 131u);

	// Glossy metallic-flake automotive paint with subtle orange-peel clearcoat relief.
	Vec3f col = base_col * (0.96f + 0.08f * dust_film);
	float rough = 0.16f + 0.09f * dust_film + 0.04f * orange_peel + 0.22f * sc;
	float metal = 0.22f;
	float h = 0.10f + (orange_peel - 0.5f) * 0.024f - sc * 0.045f;
	float detail_b = (orange_peel - 0.5f) * 0.020f - sc * 0.024f;
	float cc = 0.92f;
	float cc_r = math::clamp(0.05f + 0.06f * dust_film + 0.16f * sc, 0.04f, 0.45f);
	float cc_bump = (orange_peel - 0.5f) * 0.012f;

	// Two-stage stone chips: pale matte dielectric primer ring around shiny raw steel core.
	float chip_drive = eff_wear * (0.35f + 0.90f * wear) * (0.48f + 0.82f * ridge) + sc * 0.35f * wear;
	float primer_mask = kmath::smoothstep_f(0.32f, 0.42f, chip_drive);
	float bare_mask = kmath::smoothstep_f(0.43f, 0.56f, chip_drive);

	col = col.lerp({ 0.66f, 0.67f, 0.68f }, primer_mask);
	col = col.lerp({ 0.80f, 0.82f, 0.85f }, bare_mask);
	rough = kmath::lerp_f(rough, 0.76f, primer_mask);
	rough = kmath::lerp_f(rough, 0.18f + 0.09f * sc, bare_mask);
	metal = kmath::lerp_f(metal, 0.0f, primer_mask);
	metal = kmath::lerp_f(metal, 1.0f, kmath::smoothstep_f(0.18f, 0.48f, bare_mask));
	h = kmath::lerp_f(h, 0.04f, primer_mask);
	h = kmath::lerp_f(h, -0.05f - sc * 0.03f, bare_mask);
	cc = kmath::lerp_f(cc, 0.0f, primer_mask);
	cc = kmath::lerp_f(cc, 0.0f, bare_mask);

	// Vertical -Y oil and grime streaks leaking below trim crevices
	float oil_streak = drip * vert * grime * math::clamp(eff_cav * 0.95f + (1.0f - ctx.ao) * 0.70f, 0.0f, 1.0f);
	col = col.lerp({ 0.14f, 0.12f, 0.10f }, oil_streak * 0.65f);
	rough = kmath::lerp_f(rough, 0.56f, oil_streak * 0.55f);
	metal = kmath::lerp_f(metal, 0.0f, oil_streak * 0.75f);
	cc = kmath::lerp_f(cc, 0.0f, oil_streak);

	// Lower-Y road grime and mud splatter (Y-up: `ctx.bbox.y` near 0 is wheel/ground level).
	float low_y = kmath::smoothstep_f(0.30f, 0.0f, ctx.bbox.y);
	float mud_field = low_y * (0.48f + 0.72f * mud_noise) + low_y * splatter * 0.38f + eff_cav * 0.36f * mud_noise;
	float mud = grime > 0.001f
		? kmath::smoothstep_f(0.36f - 0.24f * grime, 0.72f - 0.22f * grime, mud_field)
		: 0.0f;

	Vec3f mud_col = (Vec3f){ 0.22f, 0.17f, 0.12f }.lerp({ 0.36f, 0.30f, 0.22f }, mud_noise);
	col = col.lerp(mud_col, mud);
	rough = kmath::lerp_f(rough, 0.91f, mud);
	metal = kmath::lerp_f(metal, 0.0f, mud);
	h += mud * (0.055f + 0.045f * splatter);
	cc = math::clamp(kmath::lerp_f(cc, 0.0f, mud), 0.0f, 1.0f);
	cc_bump *= cc;

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = math::clamp(metal, 0.0f, 1.0f),
		.ao = 1.0f,
		.height = h,
		.detail_bump = detail_b,
		.normal_strength = 1.0f,
		.clearcoat = cc,
		.clearcoat_roughness = cc_r,
		.clearcoat_bump = cc_bump,
	};
}

fn PbrSample eval_cast_iron(EvalCtx* ctx, Vec3f base_col, Vec3f p, float rust, float wear, float grime, uint seed) @private
{
	float eff_wear = effective_wear(ctx);
	float eff_cav = effective_cavity(ctx);
	float vert = vertical_factor(ctx.normal);

	// Smooth sand-cast dimples and corrosion micro-pits avoid high-frequency specular aliasing.
	float cast_macro = kmath::fbm3(p * 6.5f, 3, seed + 19u);
	float cast_dimple = kmath::fbm3(p * 17.0f, 2, seed + 37u);
	float cast_cell = kmath::smoothstep_f(0.18f, 0.72f, kmath::worley3(p * 14.0f, seed + 59u).x);
	float pits = kmath::micro_pitting3(p, 48.0f, 0.42f, seed + 67u);
	float drip = kmath::drips3(p, 4.8f, 1.30f, seed + 79u);

	float h = (cast_macro - 0.5f) * 0.048f + (cast_dimple - 0.5f) * 0.032f + (cast_cell - 0.5f) * 0.032f - pits * 0.055f;
	float detail_b = (cast_dimple - 0.5f) * 0.024f - pits * 0.042f;

	// Heavy raw cast iron reads dark through high roughness (0.42..0.56) while preserving physical iron F0.
	Vec3f col = clamp_rgb(base_col * (0.95f + 0.08f * cast_macro));
	float rough = 0.42f + 0.10f * (1.0f - cast_cell) + 0.06f * (1.0f - cast_dimple);
	float metal = 0.98f;

	// Recessed sand-cast pores hold dark matte dielectric mill-scale instead of dark metallic mud.
	float burnish = kmath::smoothstep_f(0.18f, 0.62f, eff_wear * (0.68f + 0.45f * cast_macro)) * kmath::smoothstep_f(0.0f, 0.60f, wear);
	float scale_mask = kmath::smoothstep_f(0.46f, 0.72f, (1.0f - cast_cell) * 0.50f + pits * 0.85f) * (1.0f - burnish * 0.92f);
	col = col.lerp({ 0.16f, 0.17f, 0.19f }, scale_mask * 0.90f);
	rough = kmath::lerp_f(rough, 0.86f, scale_mask * 0.90f);
	metal = kmath::lerp_f(metal, 0.0f, kmath::smoothstep_f(0.18f, 0.46f, scale_mask));

	// Burnished bright raw-iron edges and convex ridges
	Vec3f burnish_col = clamp_rgb(base_col * 1.08f + (Vec3f){ 0.04f, 0.04f, 0.05f });
	col = col.lerp(burnish_col, burnish * 0.82f);
	rough = kmath::lerp_f(rough, 0.16f, burnish * 0.86f);
	metal = kmath::lerp_f(metal, 1.0f, kmath::smoothstep_f(0.20f, 0.52f, burnish));
	h = kmath::lerp_f(h, 0.032f, burnish * 0.55f);

	// Crisp dielectric iron-oxide rust in cavities plus vertical -Y oxide streaks
	float drip_ox = drip * vert * math::clamp(eff_cav + (1.0f - ctx.ao) * 0.55f, 0.0f, 1.0f);
	float cav_ox = kmath::smoothstep_f(0.18f, 0.50f, (eff_cav * 0.85f + drip_ox * 0.55f) * rust * (0.55f + 0.55f * cast_macro) * 1.4f);
	col = col.lerp({ 0.36f, 0.14f, 0.06f }, cav_ox * 0.88f);
	rough = kmath::lerp_f(rough, 0.90f, cav_ox * 0.90f);
	metal = kmath::lerp_f(metal, 0.0f, kmath::smoothstep_f(0.15f, 0.42f, cav_ox));

	// Crisp dielectric soot/grime in deep crevices
	float soot = kmath::smoothstep_f(0.20f, 0.54f, (eff_cav * 0.78f + drip_ox * 0.35f) * grime);
	col = col.lerp({ 0.07f, 0.07f, 0.08f }, soot * 0.84f);
	rough = kmath::lerp_f(rough, 0.90f, soot * 0.88f);
	metal = kmath::lerp_f(metal, 0.0f, kmath::smoothstep_f(0.16f, 0.45f, soot));

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = math::clamp(metal, 0.0f, 1.0f),
		.ao = 1.0f,
		.height = h,
		.detail_bump = detail_b,
		.normal_strength = 1.0f,
	};
}

fn PbrSample eval_concrete(EvalCtx* ctx, Vec3f base_col, Vec3f p, float rust, float wear, float grime, uint seed) @private
{
	float eff_wear = effective_wear(ctx);
	float eff_cav = effective_cavity(ctx);
	float vert = vertical_factor(ctx.normal);

	float mottle = kmath::warped_fbm3(p * 1.9f, 0.55f, 4, seed + 13u);
	float blotch = kmath::fbm3(p * 4.8f, 4, seed + 29u);
	Vec2f agg = kmath::worley_cell3(p * 16.0f, seed + 47u);
	float grit = kmath::fbm3(p * 18.0f, 3, seed + 71u);
	float fine = kmath::perlin3_01(p * 32.0f, seed + 89u);
	float drip = kmath::drips3(p, 3.8f, 1.40f, seed + 113u);

	float mottle_s = kmath::smoothstep_f(0.26f, 0.74f, mottle);
	float grit_s = kmath::smoothstep_f(0.28f, 0.72f, grit);

	// Subtle mineral grain tint from Worley cell hash without darkening cell centers into dots.
	Vec3f mineral_tint = (Vec3f){ 0.96f, 0.97f, 1.00f }.lerp({ 1.03f, 1.01f, 0.96f }, agg.y);
	// Faint architectural formwork pour-seam hint along vertical walls.
	float form_band = math::sin(p.y * 9.5f + mottle * 1.1f) * 0.5f + 0.5f;
	float form_tone = 1.0f + (form_band - 0.5f) * 0.045f * vert;

	// Rare, delicate hairline shrinkage cracks masked to weathered patches.
	float crack_edge = kmath::worley_edge3(p * 3.4f + (Vec3f){ mottle * 0.25f, blotch * 0.25f, 0.0f }, seed + 61u);
	float micro_crack = crack_edge * kmath::smoothstep_f(0.66f, 0.86f, blotch);

	Vec3f col = base_col * mineral_tint * (0.86f + 0.22f * mottle_s) * (0.94f + 0.12f * grit_s) * form_tone;
	col *= (1.0f - micro_crack * 0.18f);

	// Troweled cement flats read smoother (~0.72), weathered aggregate reads rougher (~0.94).
	float rough = math::clamp(0.72f + 0.14f * (1.0f - mottle_s) + 0.08f * (1.0f - grit_s) + 0.04f * (agg.y - 0.5f), 0.70f, 0.95f);
	float h = (mottle_s - 0.5f) * 0.075f + (blotch - 0.5f) * 0.055f + (grit_s - 0.5f) * 0.060f + (fine - 0.5f) * 0.025f - micro_crack * 0.050f;

	// Vertical -Y rain-water darkening streaks below ledges and cavities
	float rain_streak = drip * vert * grime * (0.30f + 0.70f * math::clamp(eff_cav + (1.0f - ctx.ao) * 0.65f, 0.0f, 1.0f));
	col = col.lerp(base_col * (Vec3f){ 0.54f, 0.55f, 0.52f }, rain_streak * 0.55f);
	rough = kmath::lerp_f(rough, 0.68f, rain_streak * 0.30f);

	// Crisp lighter exposed-edge chipping
	float edge_chip = kmath::smoothstep_f(0.18f, 0.68f, eff_wear * (0.60f + 0.55f * grit)) * kmath::smoothstep_f(0.0f, 0.45f, wear);
	col = col.lerp(clamp_rgb(base_col * 1.24f + (Vec3f){ 0.05f, 0.05f, 0.04f }), edge_chip * 0.58f);
	rough = kmath::lerp_f(rough, 0.93f, edge_chip * 0.55f);
	h -= edge_chip * 0.038f;

	// Ground dampness & crevice grime (Y-up: `ctx.bbox.y` near 0)
	float ground = kmath::smoothstep_f(0.22f, 0.0f, ctx.bbox.y);
	float damp = math::clamp((ground * 0.58f + eff_cav * 0.72f + (1.0f - ctx.ao) * 0.28f) * kmath::smoothstep_f(0.0f, 0.55f, grime) * (0.50f + 0.50f * mottle), 0.0f, 1.0f);
	col = col.lerp(base_col * (Vec3f){ 0.40f, 0.41f, 0.38f }, damp * 0.62f);
	rough = kmath::lerp_f(rough, 0.68f, damp * 0.35f);

	// Natural damp moss collecting in crevices and lower/upward ledges (driven by `rust` param)
	float moss_field = (ground * 0.55f + eff_cav * 0.60f + math::max(0.0f, ctx.normal.y) * 0.28f) * (0.45f + 0.75f * mottle);
	float moss = rust > 0.001f
		? kmath::smoothstep_f(0.46f - 0.30f * rust, 0.80f - 0.24f * rust, moss_field)
		: 0.0f;
	Vec3f moss_col = (Vec3f){ 0.17f, 0.27f, 0.12f }.lerp({ 0.28f, 0.36f, 0.16f }, grit);
	col = col.lerp(moss_col, moss * 0.80f);
	rough = kmath::lerp_f(rough, 0.94f, moss * 0.75f);
	h += moss * 0.035f;

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = 0.0f,
		.ao = math::clamp(1.0f - micro_crack * 0.22f - damp * 0.10f, 0.65f, 1.0f),
		.height = h,
		.detail_bump = (fine - 0.5f) * 0.022f,
		.normal_strength = 1.0f,
	};
}

fn PbrSample eval_oak_wood(EvalCtx* ctx, Vec3f base_col, Vec3f p, float wear, float grime, float scratch_amt, uint seed) @private
{
	float eff_wear = effective_wear(ctx);
	float eff_cav = effective_cavity(ctx);

	// Subtle plank-to-plank variation with shifted heartwood centers and smooth micro-joints.
	float plank_u = (math::abs(ctx.normal.x) > 0.707f ? p.z : p.x) * 2.8f;
	int plank_idx = (int)math::floor(plank_u);
	float pf = plank_u - (float)plank_idx;
	float seam_dist = math::min(pf, 1.0f - pf);
	float plank_mask = kmath::smoothstep_f(0.0f, 0.028f, seam_dist);
	float plank_h1 = cell_hash2(plank_idx, 1, seed + 13u);
	float plank_h2 = cell_hash2(plank_idx, 2, seed + 29u);

	// Warped concentric cathedral growth rings running along Y.
	float cx = (plank_h1 - 0.5f) * 0.45f;
	float cz = (plank_h2 - 0.5f) * 0.45f;
	float warp = kmath::warped_fbm3({ p.x * 1.6f + cx, p.y * 0.35f, p.z * 1.6f + cz }, 0.72f, 3, seed + 17u);
	float bow = kmath::fbm3({ p.x * 2.4f, p.y * 0.90f, p.z * 2.4f }, 2, seed + 31u);

	float dx = p.x - cx + (bow - 0.5f) * 0.18f;
	float dz = p.z - cz + (warp - 0.5f) * 0.22f;
	float radial = math::sqrt(dx * dx + dz * dz) * 16.0f + warp * 7.5f + p.y * 0.35f;
	float ring_f = kmath::fract_f(radial);
	// Asymmetric oak growth ring: broad warm earlywood transitioning into denser dark latewood.
	float latewood = kmath::smoothstep_f(0.58f, 0.76f, ring_f) * (1.0f - kmath::smoothstep_f(0.92f, 1.0f, ring_f));
	float ring_grad = kmath::smoothstep_f(0.12f, 0.74f, ring_f);

	// Fine longitudinal wood fibers and open earlywood vessel pores along Y.
	float fiber = kmath::brushed3(p, { 32.0f, 3.8f, 32.0f }, seed + 41u);
	float pores = kmath::brushed3(p, { 68.0f, 7.5f, 68.0f }, seed + 67u);
	float pore_groove = (1.0f - kmath::smoothstep_f(0.20f, 0.38f, pores)) * (1.0f - latewood * 0.80f);
	float sc = kmath::scratches3(p, 11.0f, seed + 83u) * scratch_amt;

	Vec3f plank_tint = (Vec3f){ 0.91f, 0.93f, 0.96f }.lerp({ 1.09f, 1.04f, 0.95f }, plank_h1);
	Vec3f earlywood_col = clamp_rgb(base_col * plank_tint * (Vec3f){ 1.24f, 1.14f, 0.98f });
	Vec3f latewood_col = base_col * plank_tint * (Vec3f){ 0.48f, 0.42f, 0.36f };
	Vec3f col = earlywood_col.lerp(latewood_col, latewood * 0.86f + ring_grad * 0.14f);
	col *= (0.90f + 0.20f * fiber) * (1.0f - pore_groove * 0.28f) * (0.76f + 0.24f * plank_mask);

	// Physical oak roughness contrast: dense latewood is glossier (~0.38), porous earlywood more matte (~0.68).
	float rough = kmath::lerp_f(0.67f, 0.36f, latewood) + 0.05f * (1.0f - fiber) + 0.14f * pore_groove + 0.14f * sc;
	float h = plank_mask * (latewood * 0.052f + (fiber - 0.5f) * 0.030f - pore_groove * 0.065f)
		- (1.0f - plank_mask) * 0.024f - sc * 0.045f;

	// Worn raw wood edges
	float worn = kmath::smoothstep_f(0.18f, 0.68f, eff_wear * (0.65f + 0.45f * fiber)) * kmath::smoothstep_f(0.0f, 0.45f, wear);
	col = col.lerp(clamp_rgb(base_col * 1.36f + (Vec3f){ 0.05f, 0.04f, 0.02f }), worn * 0.60f);
	rough = kmath::lerp_f(rough, 0.82f, worn * 0.75f);

	// Crevice grime
	float dirt = math::clamp((eff_cav * 0.90f + (1.0f - ctx.ao) * 0.25f) * kmath::smoothstep_f(0.0f, 0.45f, grime) * (0.55f + 0.45f * fiber), 0.0f, 1.0f);
	col = col.lerp({ 0.07f, 0.05f, 0.03f }, dirt * 0.62f);
	rough = kmath::lerp_f(rough, 0.88f, dirt * 0.55f);

	// Satin wood varnish sits on intact plank faces, damped in pores and stripped by wear and grime.
	float cc = math::clamp(
		0.36f * plank_mask * (1.0f - pore_groove * 0.65f) * (1.0f - worn * 0.90f) * (1.0f - dirt * 0.85f),
		0.0f, 1.0f);
	float cc_r = math::clamp(0.24f + 0.12f * (1.0f - latewood) + 0.14f * sc, 0.18f, 0.55f);

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = 0.0f,
		.ao = math::clamp(1.0f - pore_groove * 0.14f - (1.0f - plank_mask) * 0.18f, 0.65f, 1.0f),
		.height = h,
		.detail_bump = (fiber - 0.5f) * 0.020f - pore_groove * 0.028f,
		.normal_strength = 1.0f,
		.clearcoat = cc,
		.clearcoat_roughness = cc_r,
	};
}

fn PbrSample eval_rubber_tire(EvalCtx* ctx, Vec3f base_col, Vec3f p, float wear, float grime, float scratch_amt, uint seed) @private
{
	float eff_wear = effective_wear(ctx);
	float eff_cav = effective_cavity(ctx);

	float pebble = kmath::smoothstep_f(0.15f, 0.75f, kmath::worley3(p * 26.0f, seed + 13u).x);
	float grain = kmath::fbm3(p * 18.0f, 3, seed + 29u);
	float wear_patch = kmath::fbm3(p * 4.5f, 3, seed + 37u);
	float sc = kmath::scratches3(p, 14.0f, seed + 47u) * scratch_amt;
	float dust_n = kmath::warped_fbm3(p * 5.2f, 0.45f, 3, seed + 67u);

	Vec3f col = base_col * (0.86f + 0.24f * grain) * (0.94f + 0.12f * pebble);
	// Dry matte vulcanized rubber contrasting against slightly smoother molded/scuffed zones.
	float rough = 0.66f + 0.14f * (1.0f - pebble) + 0.08f * (1.0f - wear_patch) + 0.06f * sc;
	float h = (pebble - 0.5f) * 0.048f + (grain - 0.5f) * 0.036f - sc * 0.042f;

	// Scuffed charcoal tread edges with subtle scrubbed sheen
	float scuff = kmath::smoothstep_f(0.18f, 0.68f, eff_wear * (0.62f + 0.50f * grain)) * kmath::smoothstep_f(0.0f, 0.45f, wear);
	col = col.lerp({ 0.22f, 0.22f, 0.23f }, scuff * 0.55f);
	rough = kmath::lerp_f(rough, 0.62f + 0.16f * (1.0f - wear_patch), scuff * 0.60f);

	// Lower-Y dry road dust and tread crevice dust (Y-up: `ctx.bbox.y`)
	float low_y = kmath::smoothstep_f(0.30f, 0.0f, ctx.bbox.y);
	float dust_field = low_y * (0.45f + 0.68f * dust_n) + eff_cav * 0.62f * (0.50f + 0.50f * dust_n);
	float dust = grime > 0.001f
		? kmath::smoothstep_f(0.36f - 0.22f * grime, 0.76f - 0.22f * grime, dust_field)
		: 0.0f;
	Vec3f dust_col = (Vec3f){ 0.36f, 0.33f, 0.28f }.lerp({ 0.48f, 0.44f, 0.37f }, dust_n);
	col = col.lerp(dust_col, dust * 0.64f);
	rough = kmath::lerp_f(rough, 0.95f, dust * 0.78f);

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = 0.0f,
		.ao = 1.0f,
		.height = h,
		.detail_bump = (grain - 0.5f) * 0.022f,
		.normal_strength = 1.0f,
	};
}

fn PbrSample eval_stone_brick(EvalCtx* ctx, Vec3f base_col, Vec3f p, float rust, float wear, float grime, uint seed) @private
{
	float eff_wear = effective_wear(ctx);
	float eff_cav = effective_cavity(ctx);
	float vert = vertical_factor(ctx.normal);

	// Two-scale domain warp breaks geometric mortar seams into hand-chiseled masonry borders.
	Vec3f coarse_warp = {
		(kmath::fbm3(p * 3.6f, 2, seed + 11u) - 0.5f) * 0.020f,
		(kmath::fbm3(p * 3.6f + (Vec3f){ 5.2f, 1.7f, 8.3f }, 2, seed + 23u) - 0.5f) * 0.020f,
		(kmath::fbm3(p * 3.6f + (Vec3f){ 9.1f, 6.4f, 2.8f }, 2, seed + 37u) - 0.5f) * 0.020f,
	};
	Vec3f chisel_warp = {
		(kmath::fbm3(p * 13.5f + (Vec3f){ 2.3f, 4.1f, 7.9f }, 3, seed + 41u) - 0.5f) * 0.015f,
		(kmath::fbm3(p * 13.5f + (Vec3f){ 8.7f, 1.3f, 3.5f }, 3, seed + 43u) - 0.5f) * 0.015f,
		(kmath::fbm3(p * 13.5f + (Vec3f){ 4.9f, 9.2f, 6.1f }, 3, seed + 47u) - 0.5f) * 0.015f,
	};
	BrickSample br = eval_bricks_3d(p + coarse_warp + chisel_warp, ctx.normal, 5.2f, 0.095f, seed + 53u);

	float rock_macro = kmath::warped_fbm3(p * 4.2f, 0.45f, 3, seed + 67u);
	float rock_ridge = kmath::ridged3(p * 11.5f, 4, seed + 71u);
	float rock_grain = kmath::fbm3(p * 20.0f, 3, seed + 89u);
	float mortar_grit = kmath::fbm3(p * 34.0f, 3, seed + 107u);
	Vec2f rock_fract = kmath::worley_cell3(p * 8.5f, seed + 127u);
	float drip = kmath::drips3(p, 4.8f, 1.25f, seed + 149u);

	// Per-block deterministic hue (cool slate vs warm ochre) and +/-12% lightness variation.
	Vec3f cool_slate = { 0.87f, 0.91f, 0.98f };
	Vec3f warm_ochre = { 1.13f, 1.03f, 0.90f };
	Vec3f hue_shift = cool_slate.lerp(warm_ochre, br.tint);
	float block_luma = 0.88f + 0.24f * br.relief_var;

	float stone_vein = (1.0f - kmath::smoothstep_f(0.0f, 0.055f, rock_fract.x)) * kmath::smoothstep_f(0.55f, 0.85f, rock_macro);
	Vec3f stone_col = base_col * hue_shift * block_luma * (0.84f + 0.28f * rock_macro);
	stone_col = stone_col.lerp(stone_col * 1.16f, rock_ridge * 0.24f);
	stone_col *= (1.0f - stone_vein * 0.14f);
	// Subtle pale chipped stone bevel along each block perimeter.
	stone_col = stone_col.lerp(clamp_rgb(stone_col * 1.18f + (Vec3f){ 0.03f, 0.03f, 0.02f }), br.edge_chip * (0.28f + 0.34f * wear));

	// Per-block roughness variation in [0.68, 0.92]
	float block_rough = 0.70f + 0.18f * br.rough_var;
	float stone_rough = math::clamp(block_rough + 0.07f * (1.0f - rock_ridge) + 0.05f * (1.0f - rock_grain) - 0.04f * br.edge_chip, 0.68f, 0.92f);

	// Sandy recessed mortar with gritty granular bump
	float mortar_mask = 1.0f - br.brick_mask;
	Vec3f mortar_col = (Vec3f){ 0.50f, 0.47f, 0.42f } * (0.82f + 0.30f * mortar_grit) * (0.78f + 0.22f * mortar_grit);

	Vec3f col = mortar_col.lerp(stone_col, br.brick_mask);
	float rough = kmath::lerp_f(0.95f, stone_rough, br.brick_mask);

	// Distinct proudness, beveling, and slight face tilt per block so adjacent stones catch light differently.
	float block_proud = (br.relief_var - 0.5f) * 0.10f;
	float h = -0.16f + br.height * (0.24f + block_proud)
		+ br.brick_mask * (br.face_tilt * 0.045f + (rock_ridge - 0.5f) * 0.085f + (rock_grain - 0.5f) * 0.045f - stone_vein * 0.035f)
		+ mortar_mask * (mortar_grit - 0.5f) * 0.045f;

	// Vertical -Y rain stains weeping beneath horizontal mortar courses on vertical walls
	float rain_stain = math::clamp(drip * vert * (0.28f + 0.72f * grime) * (br.below_seam * 0.85f + eff_cav * 0.55f + (1.0f - ctx.ao) * 0.30f), 0.0f, 1.0f);
	col = col.lerp(col * (Vec3f){ 0.56f, 0.54f, 0.50f }, rain_stain * 0.60f);
	rough = kmath::lerp_f(rough, 0.64f, rain_stain * 0.28f);

	// Worn convex mesh edges
	float edge_w = kmath::smoothstep_f(0.18f, 0.68f, eff_wear * br.brick_mask * (0.62f + 0.50f * rock_ridge)) * kmath::smoothstep_f(0.0f, 0.45f, wear);
	col = col.lerp(clamp_rgb(base_col * 1.30f + (Vec3f){ 0.04f, 0.04f, 0.03f }), edge_w * 0.52f);
	rough = kmath::lerp_f(rough, 0.88f, edge_w * 0.35f);

	// Damp moss/lichen concentrated in mortar seams, cavities, and lower-Y damp zone
	float ground = kmath::smoothstep_f(0.28f, 0.0f, ctx.bbox.y);
	float moss_noise = kmath::warped_fbm3(p * 6.5f, 0.45f, 3, seed + 173u);
	float moss_pocket = mortar_mask * 0.78f + eff_cav * 0.62f + ground * 0.52f + math::max(0.0f, ctx.normal.y) * mortar_mask * 0.35f;
	float moss_field = moss_pocket * (0.45f + 0.75f * moss_noise);
	float moss = rust > 0.001f
		? kmath::smoothstep_f(0.46f - 0.30f * rust, 0.80f - 0.24f * rust, moss_field)
		: 0.0f;
	Vec3f moss_col = (Vec3f){ 0.14f, 0.24f, 0.10f }.lerp({ 0.28f, 0.37f, 0.15f }, rock_grain);
	col = col.lerp(moss_col, moss * 0.86f);
	rough = kmath::lerp_f(rough, 0.95f, moss * 0.82f);
	h += moss * (0.035f + 0.025f * mortar_grit);

	// Crevice & recessed mortar grime
	float dirt = math::clamp((eff_cav * 0.65f + mortar_mask * 0.38f + ground * 0.32f) * grime * (0.55f + 0.45f * rock_macro), 0.0f, 1.0f);
	col = col.lerp({ 0.13f, 0.12f, 0.10f }, dirt * 0.48f);

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = 0.0f,
		.ao = math::clamp(1.0f - mortar_mask * 0.45f - stone_vein * 0.12f, 0.45f, 1.0f),
		.height = h,
		.detail_bump = br.brick_mask * (rock_grain - 0.5f) * 0.026f + mortar_mask * (mortar_grit - 0.5f) * 0.028f,
		.normal_strength = 1.0f,
	};
}

fn PbrSample eval_fabric(EvalCtx* ctx, Vec3f base_col, Vec3f p, float wear, float grime, uint seed) @private
{
	float eff_wear = effective_wear(ctx);
	float eff_cav = effective_cavity(ctx);

	ClothWeaveSample cw = eval_cloth_weave_3d(p, ctx.normal, 26.0f);
	float slub = kmath::fbm3(p * 12.0f, 3, seed + 19u);
	float fold = kmath::warped_fbm3(p * 3.0f, 0.45f, 3, seed + 43u);

	Vec3f warp_col = base_col * 0.93f;
	Vec3f weft_col = clamp_rgb(base_col * 1.08f + (Vec3f){ 0.015f, 0.015f, 0.015f });
	Vec3f col = weft_col.lerp(warp_col, cw.warp_weight) * cw.gap_ao * (0.90f + 0.18f * fold) * (0.94f + 0.12f * slub);

	// Soft thread sheen across yarn crowns contrasting with deep matte weave troughs.
	float rough = 0.94f - 0.18f * cw.height + 0.05f * (cw.warp_weight - 0.5f) + 0.06f * (1.0f - slub);
	float h = (cw.height - 0.45f) * 0.11f + (slub - 0.5f) * 0.032f + (fold - 0.5f) * 0.025f;

	// Lighter frayed fuzz along worn convex edges
	float fray = kmath::smoothstep_f(0.18f, 0.68f, eff_wear * (0.65f + 0.45f * slub)) * kmath::smoothstep_f(0.0f, 0.40f, wear);
	col = col.lerp(clamp_rgb(base_col * 1.32f + (Vec3f){ 0.09f, 0.09f, 0.08f }), fray * 0.54f);
	rough = kmath::lerp_f(rough, 0.98f, fray * 0.65f);

	// Soft fold and crevice shading
	float shade = math::clamp((eff_cav * 0.85f + (1.0f - ctx.ao) * 0.30f) * kmath::smoothstep_f(0.0f, 0.45f, grime) * (0.60f + 0.40f * fold), 0.0f, 1.0f);
	col = col.lerp(base_col * 0.30f, shade * 0.68f);
	rough = kmath::lerp_f(rough, 0.96f, shade * 0.40f);

	// Grazing micro-fiber sheen: warm-lifted on yarn crowns and frayed edges, damped by crevice grime.
	Vec3f sheen_tint = clamp_rgb(base_col * 0.72f + (Vec3f){ 0.24f, 0.23f, 0.22f });
	float sheen_scale = (0.65f + 0.35f * cw.height + fray * 0.22f) * (1.0f - shade * 0.75f);
	Vec3f sheen_col = clamp_rgb(sheen_tint * sheen_scale);
	float sheen_r = math::clamp(0.56f + (1.0f - cw.height) * 0.18f + fray * 0.14f + shade * 0.12f, 0.42f, 0.92f);

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = math::clamp(rough, 0.02f, 1.0f),
		.metallic = 0.0f,
		.ao = math::clamp(cw.gap_ao * 0.35f + 0.65f, 0.70f, 1.0f),
		.height = h,
		.detail_bump = (slub - 0.5f) * 0.020f,
		.normal_strength = 1.0f,
		.sheen_color = sheen_col,
		.sheen_roughness = sheen_r,
	};
}

fn PbrSample eval_stylized_paint(EvalCtx* ctx, Vec3f base_col, Vec3f p, float wear, float grime, uint seed) @private
{
	float eff_wear = effective_wear(ctx);
	float eff_cav = effective_cavity(ctx);

	Vec3f w = triplanar_weights(ctx.normal);
	float st_x = kmath::brushed3(p, { 18.0f, 4.5f, 18.0f }, seed + 17u);
	float st_y = kmath::brushed3(p, { 4.5f, 18.0f, 18.0f }, seed + 29u);
	float st_z = kmath::brushed3(p, { 18.0f, 4.5f, 18.0f }, seed + 41u);
	float stroke = st_x * w.x + st_y * w.y + st_z * w.z;

	float dab = kmath::warped_fbm3(p * 3.6f, 0.62f, 3, seed + 53u);
	float bristle = kmath::brushed3(p, { 34.0f, 7.0f, 34.0f }, seed + 71u);
	// Soft painterly quantization blends broad directional brush patches cleanly.
	float patch = kmath::smoothstep_f(0.20f, 0.80f, dab * 0.65f + stroke * 0.35f);

	// Warm sunlit pigment highlights and cool-shifted shadow tones
	Vec3f cool_tint = clamp_rgb({ base_col.x * 0.70f, base_col.y * 0.78f, base_col.z * 0.95f + 0.03f });
	Vec3f warm_tint = clamp_rgb({ base_col.x * 1.18f + 0.05f, base_col.y * 1.13f + 0.03f, base_col.z * 1.01f });
	Vec3f col = cool_tint.lerp(warm_tint, patch);

	// Subtle vertical Y-up stylized gradient (warm bright top, rich cooler bottom)
	float grad = kmath::smoothstep_f(0.0f, 1.0f, ctx.bbox.y);
	col = col.lerp(clamp_rgb(col * (Vec3f){ 1.16f, 1.14f, 1.08f }), grad * 0.26f);
	col = col.lerp(col * (Vec3f){ 0.72f, 0.76f, 0.86f }, (1.0f - grad) * 0.24f);

	// Crisp hand-painted warm rim highlights along convex edges and sculpted curvature ridges
	float rim_drive = math::max(eff_wear, kmath::smoothstep_f(0.10f, 0.62f, ctx.curvature) * 0.85f);
	float rim = kmath::smoothstep_f(0.20f, 0.62f, rim_drive * (0.45f + 0.85f * wear) * (0.62f + 0.52f * stroke));
	Vec3f rim_col = clamp_rgb(base_col * (Vec3f){ 1.48f, 1.44f, 1.32f } + (Vec3f){ 0.22f, 0.20f, 0.14f });
	col = col.lerp(rim_col, rim * 0.82f);

	// Deep cool-tinted AO and cavity shading
	float cav = kmath::smoothstep_f(0.16f, 0.70f, (eff_cav * 0.85f + (1.0f - ctx.ao) * 0.40f) * (0.45f + 0.85f * grime));
	Vec3f cav_col = clamp_rgb({ base_col.x * 0.24f, base_col.y * 0.28f, base_col.z * 0.44f + 0.04f });
	col = col.lerp(cav_col, cav * 0.76f);

	float rough = math::clamp(0.52f + 0.18f * (1.0f - stroke) - rim * 0.14f + cav * 0.18f, 0.24f, 0.92f);
	float h = (stroke - 0.5f) * 0.055f + (bristle - 0.5f) * 0.028f + (dab - 0.5f) * 0.038f + rim * 0.025f - cav * 0.030f;

	return {
		.albedo = clamp_rgb(col),
		.alpha = 1.0f,
		.roughness = rough,
		.metallic = 0.05f,
		.ao = 1.0f,
		.height = h,
		.detail_bump = (bristle - 0.5f) * 0.020f,
		.normal_strength = 1.0f,
	};
}

<*
 Evaluate a 3D procedural smart material preset at `ctx` without heap allocation.

 @param [&in] ctx : "Per-texel 3D position, Y-up bbox, normal, AO, edge wear, cavity, and curvature"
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
