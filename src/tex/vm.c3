<*
 Zero-allocation typed register bytecode VM runtime for kiln's material node graph.

 Evaluates compiled `TexProgram` graphs per texel using a fixed stack-allocated
 `TexVmState` (~1.6 KB) with scalar, color, and pattern registers, 3D domain-warping
 position stack, and multi-pass spatial buffer hooks; PBR material registers live
 locally inside `TexProgram.eval` so spatial passes skip zeroing them. Performs zero
 heap allocations during `eval` and `eval_spatial_input`, making it safe to invoke
 from multi-threaded scanline texture synthesizers.
*>
module kiln::tex;

import std::collections::list;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

<* Returned when a Tex-Graph AST expression is malformed, references unknown names, or exceeds VM limits. *>
excuse TEX_COMPILE_ERROR;

<* Maximum scalar operand stack depth permitted during expression evaluation. *>
const sz TEX_VM_STACK_CAP = 64;

<* Maximum RGBA color operand stack depth permitted during expression evaluation. *>
const sz TEX_VM_CSTACK_CAP = 16;

<* Maximum persistent scalar registers per compiled program. *>
const sz TEX_VM_SREG_CAP = 64;

<* Maximum persistent RGBA color registers per compiled program. *>
const sz TEX_VM_CREG_CAP = 16;

<* Maximum persistent multi-output pattern registers per compiled program. *>
const sz TEX_VM_PREG_CAP = 16;

<* Maximum concurrent PBR material registers per compiled program. *>
const sz TEX_VM_MREG_CAP = 16;

<* Maximum 3D domain-warping `pos_stack` nesting depth. *>
const sz TEX_VM_POS_CAP = 8;

<* Scalar, sRGB color, or string variable passed from `.kiln` script scope into material compilation. *>
struct TexBinding
{
	<* Variable identifier name (borrowed during compilation). *>
	String name;
	<* True when `color` holds an sRGB RGBA value. *>
	bool is_color;
	<* True when `str_val` holds a non-hex string value (e.g. a texture path). *>
	bool is_string;
	<* Numeric value when `!is_color && !is_string`. *>
	float scalar;
	<* Display sRGB RGBA color in `[0, 1]` when `is_color`. *>
	Vec4f color;
	<* Unclamped numeric tuple length (`2`, `3`, or `4`; `0` if not a numeric tuple). *>
	uint tuple_len;
	<* Raw unclamped tuple components when `tuple_len > 0`. *>
	Vec4f raw_tuple;
	<* Borrowed string payload when `is_string`. *>
	String str_val;
}

<* Bytecode opcodes for scalar, color, pattern, warp, and spatial-buffer Tex-Graph expressions. *>
enum TexOpKind : char
{
	PUSH_CONST,
	LOAD_X,
	LOAD_Y,
	LOAD_Z,
	LOAD_BX,
	LOAD_BY,
	LOAD_BZ,
	LOAD_NX,
	LOAD_NY,
	LOAD_NZ,
	LOAD_BENT_NX,
	LOAD_BENT_NY,
	LOAD_BENT_NZ,
	LOAD_AO,
	LOAD_CONTACT_AO,
	LOAD_THICKNESS,
	LOAD_SEAM_DIST,
	LOAD_SEAM_DOT,
	LOAD_GROUND_DIST,
	LOAD_SKY_EXPOSURE,
	LOAD_EDGE_WEAR,
	LOAD_CAVITY,
	LOAD_CURVATURE,
	LOAD_U,
	LOAD_V,
	LOAD_TIME,
	LOAD_SREG,
	STORE_SREG,
	LOAD_CREG,
	STORE_CREG,
	EVAL_TILE_GRID,
	EVAL_VORONOI,
	EVAL_PLANKS,
	EVAL_CRACKS,
	EVAL_WOOD_GRAIN,
	EVAL_UNEVEN_BRICKS,
	EVAL_WEAVE_GRID,
	EVAL_TILER,
	EVAL_SPLATTER,
	EVAL_SCATTER,
	LOAD_PAT_FIELD,
	ADD,
	SUB,
	MUL,
	DIV,
	MOD,
	NEG,
	NOT,
	BOOLIFY,
	EQ,
	NE,
	LT,
	LE,
	GT,
	GE,
	JUMP_IF_FALSE,
	JUMP_IF_TRUE,
	JUMP,
	FN_SIN,
	FN_COS,
	FN_ABS,
	FN_SQRT,
	FN_FLOOR,
	FN_CEIL,
	FN_FRACT,
	FN_POW,
	FN_MIN,
	FN_MAX,
	FN_STEP,
	FN_CLAMP,
	FN_LERP,
	FN_SMOOTHSTEP,
	FN_INVERT,
	FN_LEVELS,
	FN_HIST_SCAN,
	FN_HIST_RANGE,
	FN_CURVE,
	FN_BLEND_SCALAR,
	NOISE_PERLIN,
	NOISE_FBM,
	NOISE_RIDGED,
	NOISE_WARPED,
	NOISE_WORLEY,
	NOISE_WORLEY_EDGE,
	NOISE_BRUSHED,
	NOISE_SCRATCHES,
	NOISE_FIBERS,
	NOISE_DRIPS,
	NOISE_CELL_ID,
	NOISE_FBM_ANISO,
	NOISE_HAMMERED,
	NOISE_MICRO_PITTING,
	NOISE_GRUNGE,
	SD_CIRCLE,
	SD_BOX,
	SD_POLYGON,
	SD_CAPSULE,
	SD_RING,
	SD_CROSS,
	SD_UNION,
	SD_SUB,
	SD_INTERSECT,
	SD_SMIN,
	SD_SMAX,
	SD_ANNULAR,
	SD_SHOW,
	MASK_ELLIPSOID,
	MASK_CAPSULE,
	PUSH_COLOR,
	PACK_RGB,
	PACK_RGBA,
	UNPACK_COLOR_COMP,
	GRADIENT_MAP,
	APPLY_HSL,
	BLEND_COLOR,
	LERP_COLOR,
	SAMPLE_IMAGE_COLOR,
	SAMPLE_IMAGE_GRAY,
	EVAL_WARP,
	EVAL_DECAL,
	READ_BUF,
}

<* Single 16-byte bytecode instruction stored in `TexProgram.code`. *>
struct TexExprOp
{
	<* Instruction opcode. *>
	TexOpKind op;
	<* Immediate float payload for `PUSH_CONST`. *>
	float imm;
	<* Primary index payload: jump target, register slot, table start, blend mode, warp/pass/image index. *>
	int target;
	<* Secondary payload: table length, field/channel/mode selector, or merged seed offset. *>
	int aux;
}

<* Reference to a constant scalar or compiled bytecode slice inside `TexProgram.code`. *>
struct TexExprRef
{
	<* True when the argument was explicitly specified. *>
	bool valid;
	<* True when folded to `const_val` at compile time (skips VM execution). *>
	bool is_const;
	<* Folded constant value when `is_const` is true. *>
	float const_val;
	<* Starting instruction index in `TexProgram.code`. *>
	uint start;
	<* Number of instructions in `TexProgram.code`. *>
	uint len;
}

<* Static or per-texel dynamic sRGB RGBA color argument. *>
struct TexColorVal
{
	<* True when the color argument was provided. *>
	bool valid;
	<* True when the color carries an explicit alpha channel. *>
	bool has_alpha;
	<* True when evaluation requires runtime VM execution via `expr`. *>
	bool is_dynamic;
	<* Static sRGB RGBA value when `!is_dynamic`. *>
	Vec4f const_color;
	<* Bytecode slice pushing a `Vec4f` onto `cstack` when `is_dynamic` is true. *>
	TexExprRef expr;
}

<* Axis selector for `stripe(axis=...)`. *>
enum TexStripeAxis : char
{
	RAW_X,
	RAW_Y,
	RAW_Z,
	BBOX_X,
	BBOX_Y,
	BBOX_Z,
	UV_U,
	UV_V,
}

<* 3D domain-warping, tangent-plane slope-blur, and cell-local UV scope variant stored in `TexWarpDesc`. *>
enum TexWarpKind : char
{
	WARP_SCALAR_FIELD,
	WARP_COLOR_SCALAR,
	WARP_VEC3_FIELD,
	WARP_COLOR_VEC3,
	DIR_WARP_SCALAR,
	DIR_WARP_COLOR,
	SLOPE_BLUR_SCALAR,
	SLOPE_BLUR_COLOR,
	CELL_UV_SCALAR,
	CELL_UV_COLOR,
	CELL_UV_PATTERN,
}

<* Descriptor for a compiled 3D `warp`, `dir_warp`, `slope_blur`, or `cell_uv` instruction. *>
struct TexWarpDesc
{
	<* Warp operation variant and scalar/color/pattern target kind. *>
	TexWarpKind kind;
	<* Target bytecode evaluated at shifted or cell-local `pos_stack` coordinates. *>
	TexExprRef target;
	<* Primary scalar field (gradient warp, directional weight, slope field, or `dx`). *>
	TexExprRef field_a;
	<* Optional `dy` offset field for 3-component vector warp. *>
	TexExprRef field_b;
	<* Optional `dz` offset field for 3-component vector warp. *>
	TexExprRef field_c;
	<* Displacement or march distance multiplier. *>
	TexExprRef intensity;
	<* Normalized 3D offset direction for `DIR_WARP_*`. *>
	Vec3f dir;
	<* Number of march steps in `1..8` for `SLOPE_BLUR_*`. *>
	int samples;
	<* Aggregation mode (`MIN`, `MAX`, `AVG`) for `SLOPE_BLUR_*`. *>
	TexSlopeBlurMode mode;
	<* Source pattern register index (`0..15`) providing `local_u`, `local_v`, and `cell_id` for `CELL_UV_*`. *>
	int pat_reg;
	<* Base rotation in degrees for `CELL_UV_*`. *>
	TexExprRef rot_deg;
	<* Per-cell random rotation spread in degrees for `CELL_UV_*`. *>
	TexExprRef jitter_rot;
	<* Per-cell random UV and Y-slice offset strength for `CELL_UV_*`. *>
	TexExprRef jitter_offset;
	<* Per-cell random relative UV scale variation in `[0, 0.9]` for `CELL_UV_*`. *>
	TexExprRef jitter_scale;
	<* Base UV scale multiplier for `CELL_UV_*`. *>
	TexExprRef uv_scale;
	<* Seed bias added when merging an external `TexProgram` with a different global seed. *>
	int seed_bias;
}

<* Descriptor for a compiled custom-stamp `tiler` or `splatter` scatter generator. *>
struct TexScatterDesc
{
	<* True for multi-layer `splatter`; false for single-layer `tiler`. *>
	bool is_splatter;
	<* Scalar bytecode slice evaluating the custom stamp in `[0, 1]` at cell-local UV coordinates. *>
	TexExprRef stamp_expr;
	<* Horizontal cell frequency (`cols` for `tiler`, `count` for `splatter`). *>
	TexExprRef cols;
	<* Vertical cell frequency (`rows` for `tiler`, unused for `splatter`). *>
	TexExprRef rows;
	<* Overlapping layer count in `1..8` when `is_splatter` is true. *>
	TexExprRef layers;
	<* Per-cell stamp keep probability in `[0, 1]` when `is_splatter` is true. *>
	TexExprRef density;
	<* Base stamp scale clamped to `[0.05, 1.35]`. *>
	TexExprRef scale;
	<* Per-cell center jitter clamped to `[0, 0.45]` for `tiler`. *>
	TexExprRef pos_jitter;
	<* Base counter-clockwise stamp rotation in degrees. *>
	TexExprRef rot_deg;
	<* Per-instance random rotation spread in degrees. *>
	TexExprRef rot_jitter;
	<* Per-instance random relative scale spread clamped to `[0, 0.9]`. *>
	TexExprRef scale_jitter;
	<* Per-instance elevation and planar tilt variation clamped to `[0, 1]`. *>
	TexExprRef vary;
	<* Per-node deterministic seed offset. *>
	TexExprRef seed_off;
	<* Seed bias added when merging an external `TexProgram` with a different global seed. *>
	int seed_bias;
}

<* Source kind for a projected 2D decal (`decal_proj`). *>
enum TexDecalKind : char
{
	DECAL_SCALAR,
	DECAL_COLOR,
	DECAL_IMAGE,
}

<* Descriptor for a compiled 3D-to-2D projected decal (`decal_proj`). *>
struct TexDecalDesc
{
	<* Decal source kind (scalar expression, color/RGBA expression, or image). *>
	TexDecalKind kind;
	<* True when a `DECAL_COLOR` target carries an explicit alpha channel. *>
	bool target_has_alpha;
	<* Compiled 2D source bytecode when `kind != DECAL_IMAGE`. *>
	TexExprRef target;
	<* Index into `TexProgram.images` when `kind == DECAL_IMAGE` (`-1` otherwise). *>
	int image_idx;
	<* 3D projection anchor position `(pos_x, pos_y, pos_z)`. *>
	TexExprRef pos_x;
	TexExprRef pos_y;
	TexExprRef pos_z;
	<* Outward projection normal direction `(dir_x, dir_y, dir_z)`. *>
	TexExprRef dir_x;
	TexExprRef dir_y;
	TexExprRef dir_z;
	<* Reference up axis `(up_x, up_y, up_z)`. *>
	TexExprRef up_x;
	TexExprRef up_y;
	TexExprRef up_z;
	<* Projected decal width and height `(size_x, size_y)` in meters. *>
	TexExprRef size_x;
	TexExprRef size_y;
	<* Maximum projection half-depth along `dir` in meters. *>
	TexExprRef depth;
	<* Non-zero to mirror across `X = 0` (`p.x = abs(p.x)` and flip `n.x` for `x < 0`). *>
	TexExprRef mirror_x;
	<* Smooth UV border feather width in `[0, 0.5]` (`0.0` disables border feathering). *>
	TexExprRef border_fade;
	<* Grazing-angle cosine threshold (`>= 0` enables smooth falloff; `< 0` uses default `[0, 0.25]`). *>
	TexExprRef normal_falloff;
	<* Optional companion grayscale height/depth image index into `TexProgram.images` (`-1` when unset). *>
	int height_img;
	<* Optional companion tangent-space normal image index into `TexProgram.images` (`-1` when unset). *>
	int normal_img;
}

<* 2D UV-space spatial filter pass kind executed ahead of surface synthesis in Phase C. *>
enum SpatialOpKind : char
{
	BLUR,
	SHARPEN,
	HEIGHT_CURV,
	HEIGHT_AO,
	BEVEL_MAP,
	DIR_BLUR,
	EDGE_DETECT,
	DILATE,
	ERODE,
	CACHE,
}

<* Descriptor for one 2D spatial filter pass backing `READ_BUF(pass_idx)`. *>
struct TexSpatialPass
{
	<* Spatial filter operation. *>
	SpatialOpKind op;
	<* Bytecode producing scalar input in `[0, 1]` using `setup_ops[0 : setup_count]`. *>
	TexExprRef input_expr;
	<* Re-emitted `pos_stack`-aware scalar input used by standalone pointwise `READ_BUF` fallback. *>
	TexExprRef fallback_expr;
	<* Number of `TexProgram.setup_ops` entries to run before `input_expr`. *>
	uint setup_count;
	<* Filter radius in 512px-equivalent pixels (clamped `1..32`). *>
	float radius;
	<* Intensity multiplier (default `1.0`). *>
	float strength;
	<* Direction angle in degrees for `DIR_BLUR` (default `0.0`). *>
	float angle;
	<* Gradient contrast threshold for `EDGE_DETECT` (default `0.15`). *>
	float threshold;
}

<* Pipeline stage category stored in `TexProgram.layers`. *>
enum TexLayerKind : char
{
	BASE_PBR,
	BASE_PRESET,
	LAYER,
	BUMP,
	STRIPE,
	WEAVE,
	CHECKER,
	BRICKS,
	HEX,
	PANEL_LINES,
	EMISSIVE,
	ALPHA,
	SHEEN,
	CLEARCOAT,
	ANISOTROPY,
	SPECULAR,
	TRANSMISSION,
	VOLUME,
	IMAGE,
	DECAL_PROJ,
	MAT_COPY,
	MAT_BLEND,
}

<* Single compiled stage in a `TexProgram` material pipeline. *>
struct TexLayer
{
	<* Stage kind. *>
	TexLayerKind kind;
	<* Destination material register index (`0..15`, default `0`). *>
	uint dst_mat_reg;
	<* Source material register index for `MAT_COPY` and `MAT_BLEND`. *>
	uint src_mat_reg;
	<* Preset base configuration when `kind == BASE_PRESET`. *>
	PresetParams preset;
	<* Stripe axis when `kind == STRIPE`. *>
	TexStripeAxis stripe_axis;
	<* True when `LAYER` or `MAT_BLEND` uses physical height-based mask modulation. *>
	bool use_height_blend;
	<* RGB compositing mode for `LAYER` / `MAT_BLEND` albedo (default `NORMAL`). *>
	TexBlendMode color_blend;
	<* Scalar compositing mode for `LAYER` / `MAT_BLEND` roughness (default `NORMAL`). *>
	TexBlendMode rough_blend;
	<* Height combination mode for `LAYER` / `MAT_BLEND` (default `REPLACE`). *>
	TexHeightBlendMode height_blend;
	<* Primary color (base, layer, brick, hex, panel, emissive, or color_a). *>
	TexColorVal color_a;
	<* Secondary color (`color_b`, `mortar_color`, `gap_color`, or `pbr.emissive`). *>
	TexColorVal color_b;
	<* Per-layer blend mask expression (defaults to `1.0`). *>
	TexExprRef mask;
	<* Additional opacity multiplier for `LAYER` / `MAT_BLEND` (defaults to `1.0`). *>
	TexExprRef opacity;
	<* Contrast sharpness in `[0, 1]` for height blending (defaults to `0.75`). *>
	TexExprRef height_contrast;
	<* Height offset bias for height blending (defaults to `0.0`). *>
	TexExprRef height_offset;
	<* Primary roughness (`rough` / `roughness` / `rough_a`). *>
	TexExprRef rough_a;
	<* Secondary roughness (`rough_b`). *>
	TexExprRef rough_b;
	<* Metallic factor (`metal` / `metallic`). *>
	TexExprRef metal;
	<* Absolute height expression (`height`). *>
	TexExprRef height;
	<* Additive height offset (`bump` / `amount` / `depth`). *>
	TexExprRef bump;
	<* High-frequency micro-detail bump combined over macro `height` normal via RNM (`detail` / `detail_bump`). *>
	TexExprRef detail_bump;
	<* Per-texel normal map strength multiplier (`normal_strength`). *>
	TexExprRef normal_strength;
	<* Explicit tangent-space RGB normal map expression (`normal` / `normal_map`). *>
	TexColorVal normal_map;
	<* Invert normal map Y channel (DirectX green-down -> OpenGL green-up) when true. *>
	bool normal_flip_y;
	<* Opacity factor (`alpha` / `value`). *>
	TexExprRef alpha;
	<* Ambient occlusion multiplier (`ao`). *>
	TexExprRef ao;
	<* Emissive intensity (`strength` / `emissive_strength`). *>
	TexExprRef emissive_strength;
	<* Display sRGB sheen color (`sheen` / `sheen_color`). *>
	TexColorVal sheen_color;
	<* Sheen roughness (`sheen_rough` / `sheen_roughness`). *>
	TexExprRef sheen_rough;
	<* Clearcoat intensity (`clearcoat` / `factor`). *>
	TexExprRef clearcoat;
	<* Clearcoat roughness (`clearcoat_rough` / `clearcoat_roughness`). *>
	TexExprRef clearcoat_rough;
	<* Clearcoat micro-height feeding optional clearcoat normal map (`clearcoat_bump` / `bump`). *>
	TexExprRef clearcoat_bump;
	<* Anisotropy strength (`anisotropy` / `strength`). *>
	TexExprRef anisotropy;
	<* Anisotropy rotation in degrees (`anisotropy_rot` / `rot`; VM converts to radians). *>
	TexExprRef anisotropy_rot;
	<* Dielectric specular factor (`specular` / `factor`). *>
	TexExprRef specular;
	<* Display sRGB dielectric specular color (`specular_color` / `color`). *>
	TexColorVal specular_color;
	<* Optical transmission factor (`transmission` / `factor`). *>
	TexExprRef transmission;
	<* Volume thickness in meters (`thickness`). *>
	TexExprRef thickness;
	<* Pattern frequency or preset scale (`scale`). *>
	TexExprRef scale;
	<* Secondary pattern parameter (`pos` for stripe, `mortar` for bricks, `gap` for hex, `width` for panel_lines). *>
	TexExprRef param_a;
	<* Tertiary pattern parameter (`width` for stripe, `rust` for preset). *>
	TexExprRef param_b;
	<* Extra parameter (`soft` for stripe, `wear` for preset). *>
	TexExprRef param_c;
	<* Extra parameter (`grime` for preset). *>
	TexExprRef param_d;
	<* Extra parameter (`scratches` for preset). *>
	TexExprRef param_e;
	<* Optional per-cell variation amplitude (`vary` for `bricks()` and `panel_lines()`). *>
	TexExprRef vary;
	<* Blend strength multiplier (`strength` for `image()`). *>
	TexExprRef strength;
	<* Index into `TexProgram.images` when `kind == IMAGE`. *>
	sz image_idx;
	<* Sampling mode for `IMAGE` stage (`0` = triplanar, `1` = uv). *>
	int image_mode;
	<* Index into `TexProgram.decals` when `kind == DECAL_PROJ`. *>
	int decal_idx;
	<* Grayscale neutral midpoint for `DECAL_PROJ` companion `height_map` (defaults to `0.5`). *>
	TexExprRef height_mid;
	<* Height/relief amplitude multiplier for `DECAL_PROJ` companion `height_map` (defaults to `0.08`). *>
	TexExprRef height_strength;
	<* Recessed-valley AO darkening strength for `DECAL_PROJ` companion `height_map` (defaults to `0.0`). *>
	TexExprRef cavity_strength;
}

<*
 Channel bindings for unmodified pre-made texture materials (`load_mat(..., mode="uv")`).

 All indices point into `TexProgram.images` (`< 0` means unset), so cloning and freeing
 require no extra allocations.
*>
struct DirectTexDesc
{
	<* True when direct native-resolution passthrough is active. *>
	bool enabled;
	<* Basecolor/albedo image index (`< 0` = constant neutral). *>
	int albedo_img;
	<* True when albedo alpha channel represents opacity. *>
	bool albedo_has_alpha;
	<* Tangent-space normal image index (`< 0` = none). *>
	int normal_img;
	<* True to invert Y (DirectX green-down -> OpenGL green-up). *>
	bool normal_flip_y;
	<* Constant normal scale (`<= 0` -> `1.0`). *>
	float normal_strength;
	<* Packed ORM image index (`R=AO, G=Rough, B=Metal`, `< 0` = none). *>
	int orm_img;
	<* Separate AO image index (`< 0` = none). *>
	int ao_img;
	<* AO scalar channel (`0`=luma, `1`=r, `2`=g, `3`=b, `4`=a). *>
	int ao_chan;
	<* Separate roughness image index (`< 0` = none). *>
	int rough_img;
	<* Roughness scalar channel (`0`=luma, `1`=r, `2`=g, `3`=b, `4`=a). *>
	int rough_chan;
	<* Separate metallic image index (`< 0` = none). *>
	int metal_img;
	<* Metallic scalar channel (`0`=luma, `1`=r, `2`=g, `3`=b, `4`=a). *>
	int metal_chan;
	<* Height map image index (`< 0` = none). *>
	int height_img;
	<* Height scalar channel (`0`=luma, `1`=r, `2`=g, `3`=b, `4`=a). *>
	int height_chan;
	<* Parallax/relief depth in meters (`> 0` emits `CUSTOM_materials_layers`). *>
	float bump_distance;
	<* Parallax/relief strength multiplier (default `1.0`). *>
	float bump_strength;
	<* Emissive RGB image index (`< 0` = none). *>
	int emissive_img;
	<* Constant emissive strength multiplier (`>= 0`). *>
	float emissive_strength;
	<* Scalar roughness fallback when no ORM/rough map is present. *>
	float rough_factor;
	<* Scalar metallic fallback when no ORM/metal map is present. *>
	float metal_factor;
	<* Scalar AO fallback when no ORM/AO map is present. *>
	float ao_factor;
	<* Explicit opacity override in `[0, 1]` when `has_alpha_override` is true. *>
	float alpha_override;
	<* True when `load_mat(alpha=...)` overrides albedo alpha. *>
	bool has_alpha_override;
	<* True when `load_mat(tint=...)` / `color=` multiplies `baseColorFactor`. *>
	bool has_tint;
	<* Display sRGB tint in `[0, 1]` (default `{ 1, 1, 1 }`). *>
	Vec3f tint_srgb;
	<* True when `images[albedo_img].raw_ktx2` can pass through verbatim. *>
	bool albedo_passthrough;
	<* True when `images[normal_img].raw_ktx2` can pass through verbatim. *>
	bool normal_passthrough;
	<* True when `images[orm_img].raw_ktx2` can pass through verbatim. *>
	bool orm_passthrough;
	<* True when `images[emissive_img].raw_ktx2` can pass through verbatim. *>
	bool emissive_passthrough;
	<* True when `images[height_img].raw_ktx2` can pass through verbatim. *>
	bool height_passthrough;
}

<*
 Construct a default unset `DirectTexDesc` with all image slots cleared to `-1`.

 @return "Disabled `DirectTexDesc` with default PBR scalar fallbacks"
*>
fn DirectTexDesc default_direct_tex_desc() @inline
{
	return {
		.enabled = false,
		.albedo_img = -1,
		.albedo_has_alpha = true,
		.normal_img = -1,
		.normal_strength = 1.0f,
		.orm_img = -1,
		.ao_img = -1,
		.rough_img = -1,
		.metal_img = -1,
		.height_img = -1,
		.bump_distance = 0.0f,
		.bump_strength = 1.0f,
		.emissive_img = -1,
		.emissive_strength = 1.0f,
		.rough_factor = 0.55f,
		.metal_factor = 0.0f,
		.ao_factor = 1.0f,
		.alpha_override = 1.0f,
		.tint_srgb = { 1.0f, 1.0f, 1.0f },
	};
}

<* Compiled descriptor for one runtime `CUSTOM_materials_layers` overlay stage (`| overlay(...)`). *>
struct TexExportLayerDesc
{
	<* Optional layer label (owned by `TexProgram.allocator`). *>
	String name;
	<* Whether the exported layer is enabled in glTF (default `true`). *>
	bool enabled;
	<* Blend mode over the layers below it. *>
	ExportLayerBlend blend_mode;
	<* Constant opacity in `[0, 1]` (default `1.0`). *>
	float opacity;
	<* Layer color (constant sRGB factor or dynamic procedural albedo map). *>
	TexColorVal color;
	<* Optional constant sRGB tint applied when `color` is dynamic. *>
	bool has_tint;
	<* Display sRGB tint in `[0, 1]` (default `{ 1, 1, 1 }`). *>
	Vec3f tint_srgb;
	<* Layer roughness (constant factor or dynamic procedural map). *>
	TexExprRef rough;
	<* Layer metalness (constant factor or dynamic procedural map). *>
	TexExprRef metal;
	<* Layer height field for normal/parallax generation. *>
	TexExprRef height;
	<* Optional explicit tangent-space normal map expression. *>
	TexColorVal normal_map;
	<* Invert green channel on `normal_map` (DirectX -> OpenGL). *>
	bool normal_flip_y;
	<* Normal strength multiplier for `height`-derived normals. *>
	TexExprRef normal_strength;
	<* Layer parallax/bump depth in meters (`> 0` emits layer `heightTexture` + `bump`). *>
	float bump_distance;
	<* Layer parallax/bump strength multiplier (default `1.0`). *>
	float bump_strength;
	<* Mishkinis height-blending sharpness in `[0, 1]` (`0` = linear blend). *>
	float height_blend;
	<* Additive height offset for height-blending (default `0.0`). *>
	float height_offset;
	<* Optional grayscale detail noise expression breaking up mid-weight transitions. *>
	TexExprRef detail;
	<* Detail breakup amplitude in `[0, 1]` (`0` = disabled; defaults to `0.5` when `detail` is set). *>
	float detail_strength;
	<* UV transform scale for `detailTexture` (`{ 1, 1 }` default). *>
	Vec2f detail_uv_scale;
	<* UV transform offset for `detailTexture` (`{ 0, 0 }` default). *>
	Vec2f detail_uv_offset;
	<* True when `detail_uv_scale` or `detail_uv_offset` was explicitly authored. *>
	bool has_detail_uv_transform;
	<* Layer emissive color (constant factor or dynamic emissive map). *>
	TexColorVal emissive;
	<* Emissive intensity multiplier (default `1.0`). *>
	TexExprRef emissive_strength;
	<* Optional procedural scalar mask expression in `[0, 1]`. *>
	TexExprRef mask;
	<* Mask source (`NONE`, `TEXTURE`, or `VERTEX_COLOR`). *>
	ExportLayerMaskSource mask_source;
	<* Mask channel (`R`, `G`, `B`, `A`). *>
	ExportLayerMaskChannel mask_channel;
	<* Invert the resolved mask weight. *>
	bool mask_invert;
	<* Optional vertex-color attribute name for `VERTEX_COLOR` masks (owned by `TexProgram.allocator`). *>
	String mask_attribute;
	<* UV transform scale for layer surface maps (`{ 1, 1 }` default). *>
	Vec2f uv_scale;
	<* UV transform offset for layer surface maps (`{ 0, 0 }` default). *>
	Vec2f uv_offset;
	<* True when `uv_scale` or `uv_offset` was explicitly authored. *>
	bool has_uv_transform;
	<* UV transform scale for `mask.texture` (`{ 1, 1 }` default). *>
	Vec2f mask_uv_scale;
	<* UV transform offset for `mask.texture` (`{ 0, 0 }` default). *>
	Vec2f mask_uv_offset;
	<* True when `mask_uv_scale` or `mask_uv_offset` was explicitly authored. *>
	bool has_mask_uv_transform;
	<* Optional resolution override (`0` = inherit bake resolution). *>
	uint res_override;
	<* True when `tileable` was explicitly set on this overlay stage. *>
	bool explicit_tileable;
	<* Force seamless tileable synthesis even on a non-tileable base material. *>
	bool tileable;
	<* True when `pack=` supplies pre-authored albedo/normal images directly. *>
	bool has_pack;
	<* Index into `TexProgram.images` for packed albedo (`-1` when absent). *>
	int pack_albedo_img;
	<* Index into `TexProgram.images` for packed tangent-space normal (`-1` when absent). *>
	int pack_normal_img;
	<* True when `pack_albedo_img` can pass through verbatim single-layer KTX2 bytes. *>
	bool pack_albedo_passthrough;
	<* True when `pack_normal_img` can pass through verbatim single-layer KTX2 bytes. *>
	bool pack_normal_passthrough;
}

<* Compiled zero-allocation procedural PBR material graph program. *>
struct TexProgram
{
	<* Allocator owning all lists and images stored in this program. *>
	Allocator allocator;
	<* Flat bytecode buffer referenced by `TexExprRef` slices. *>
	List {TexExprOp} code;
	<* Ordered material stages evaluated sequentially into `mregs`. *>
	List {TexLayer} layers;
	<* Ordered runtime `CUSTOM_materials_layers` overlay stages attached via `| overlay(...)`. *>
	List {TexExportLayerDesc} export_layers;
	<* Owned 8-bit sRGB RGBA images referenced by `IMAGE` stages and `SAMPLE_IMAGE_*` ops. *>
	List {TexImage} images;
	<* Constant sRGB RGBA color literals referenced by `PUSH_COLOR`. *>
	List {Vec4f} const_colors;
	<* Flat sorted gradient stops referenced by `GRADIENT_MAP`. *>
	List {GradientStop} gradients;
	<* Flat sorted remap curve points referenced by `FN_CURVE`. *>
	List {CurvePoint} curves;
	<* Compiled 3D warp / directional warp / slope-blur / cell_uv descriptors referenced by `EVAL_WARP`. *>
	List {TexWarpDesc} warps;
	<* Compiled custom-stamp scatter descriptors referenced by `EVAL_SCATTER`. *>
	List {TexScatterDesc} scatters;
	<* Compiled 3D-to-2D projected decal descriptors referenced by `EVAL_DECAL` and `DECAL_PROJ` stages. *>
	List {TexDecalDesc} decals;
	<* Ordered 2D spatial filter passes evaluated before surface synthesis (empty if none). *>
	List {TexSpatialPass} spatial_passes;
	<* Register-populating bytecode slices evaluated once per texel before `layers`. *>
	List {TexExprRef} setup_ops;
	<* Index of the output material register in `0..15` returned by `eval()` (default `0`). *>
	uint output_mat_reg;
	<* Global noise seed used by 3D noise and pattern instructions. *>
	uint seed;
	<* True when output varies across 3D position or baked maps; false for flat constant PBR. *>
	bool is_procedural;
	<* True when any instruction reads `LOAD_THICKNESS`, enabling lazy thickness baking. *>
	bool uses_thickness;
	<* True when any instruction reads a seam context opcode, enabling lazy seam baking. *>
	bool uses_seams;
	<* True when any stage assigns `detail` / `detail_bump`, enabling Pass 2 RNM micro-normal synthesis. *>
	bool uses_detail_bump;
	<* True when any stage assigns `normal_strength`, enabling per-texel normal scaling. *>
	bool uses_normal_strength;
	<* True when any stage supplies an explicit tangent-space `normal=` map. *>
	bool uses_normal_map;
	<* True when any image node samples in UV mode (signals atlas bake to preserve source UVs). *>
	bool uses_uv_images;
	<* True when double-sided rendering was requested on the material. *>
	bool double_sided;
	<* glTF alpha compositing mode (`AUTO` infers from alpha channel/factor). *>
	mesh::AlphaMode alpha_mode;
	<* True when an explicit `alpha_cutoff` threshold was configured. *>
	bool has_alpha_cutoff;
	<* Cutout threshold in `[0, 1]` when `alpha_mode` is `MASK` (default `0.5`). *>
	float alpha_cutoff;
	<* Direct native-resolution texture descriptor for unmodified `load_mat(...)` materials. *>
	DirectTexDesc direct;
	<* True when any stage assigns sheen properties, enabling sheen evaluation/packing. *>
	bool uses_sheen;
	<* True when any stage assigns clearcoat properties, enabling clearcoat evaluation/packing. *>
	bool uses_clearcoat;
	<* True when any stage assigns clearcoat micro-height, enabling clearcoat normal synthesis. *>
	bool uses_clearcoat_bump;
	<* True when any stage assigns anisotropy properties, enabling anisotropy evaluation/packing. *>
	bool uses_anisotropy;
	<* True when any stage assigns specular properties, enabling specular evaluation/packing. *>
	bool uses_specular;
	<* True when any stage assigns transmission properties, enabling transmission evaluation/packing. *>
	bool uses_transmission;
	<* True when any stage assigns volume thickness or attenuation properties. *>
	bool uses_volume;
	<* True when `attenuation_color` or `attenuation_distance` was explicitly configured. *>
	bool has_attenuation;
	<* Volume attenuation distance in meters (`> 0`; `<= 0` means infinite). *>
	float attenuation_distance;
	<* Display sRGB volume attenuation color in `[0, 1]` (default `{1, 1, 1}`). *>
	Vec3f attenuation_color;
	<* Chromatic dispersion factor (`>= 0`, default `0.0`). *>
	float dispersion;
	<* True when an explicit dielectric IOR was specified on the material. *>
	bool has_ior;
	<* Dielectric index of refraction (`>= 1.0`, default `1.5`). *>
	float ior;
	<* True for `KHR_materials_unlit` shadeless output. *>
	bool unlit;
	<* True when baked as a seamless repeating 2D tile instead of UV-space geometry maps. *>
	bool tileable;
	<* Sprite-sheet flipbook column count (`0` or `1x1` = disabled). *>
	uint flipbook_cols;
	<* Sprite-sheet flipbook row count (`0` or `1x1` = disabled). *>
	uint flipbook_rows;
	<* True when flipbook `time` wraps (`k / N`) instead of clamping the last frame to `1.0` (`k / (N - 1)`). *>
	bool flipbook_loop;
	<* True when `uv_scale` was explicitly authored rather than auto-derived for a flipbook grid. *>
	bool has_uv_scale;
	<* glTF `KHR_texture_transform` UV scale (`{ 1, 1 }` = identity). *>
	Vec2f uv_scale;
	<* glTF `KHR_texture_transform` UV offset (`{ 0, 0 }` = identity). *>
	Vec2f uv_offset;
	<* glTF `KHR_texture_transform` UV rotation in radians (`0` = identity). *>
	float uv_rot;
	<* True when world-space auto-UV box projection is configured on this material. *>
	bool has_world_uv;
	<* World-space UV repeats per meter (`{ 1, 1 }` default when `has_world_uv`). *>
	Vec2f world_uv;
	<* Optional per-material KTX2 compression hint (`AUTO`, `UASTC`, or `ETC1S`). *>
	KtxHint ktx_hint;
}

<*
 Initialize an empty `TexProgram` owned by `allocator`.

 @param [&out] self : "Program to initialize"
 @param [&inout] allocator : "Owner allocator for all program buffers"
*>
fn void TexProgram.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.ior = 1.5f;
	self.attenuation_color = { 1.0f, 1.0f, 1.0f };
	self.uv_scale = { 1.0f, 1.0f };
	self.has_world_uv = false;
	self.world_uv = { 1.0f, 1.0f };
	self.direct = default_direct_tex_desc();
	self.code.init(allocator);
	self.layers.init(allocator);
	self.export_layers.init(allocator);
	self.images.init(allocator);
	self.const_colors.init(allocator);
	self.gradients.init(allocator);
	self.curves.init(allocator);
	self.warps.init(allocator);
	self.scatters.init(allocator);
	self.decals.init(allocator);
	self.spatial_passes.init(allocator);
	self.setup_ops.init(allocator);
}

<*
 Release every buffer and image owned by `self`.

 @param [&inout] self : "Program to free"
*>
fn void TexProgram.free(&self)
{
	if (self.allocator == null) return;
	self.code.free();
	self.layers.free();
	foreach (&el : self.export_layers)
	{
		if (el.name.len > 0) el.name.free(self.allocator);
		if (el.mask_attribute.len > 0) el.mask_attribute.free(self.allocator);
	}
	self.export_layers.free();
	foreach (&img : self.images) img.free();
	self.images.free();
	self.const_colors.free();
	self.gradients.free();
	self.curves.free();
	self.warps.free();
	self.scatters.free();
	self.decals.free();
	self.spatial_passes.free();
	self.setup_ops.free();
	*self = {};
}

<*
 Deep-copy `self` into an independent `TexProgram` owned by `allocator`.

 @param [&in] self : "Source program"
 @param [&inout] allocator : "Owner allocator for the copy"

 @return "Independent copy. Caller frees with `TexProgram.free()`"
*>
fn TexProgram TexProgram.clone(&self, Allocator allocator)
{
	TexProgram copy;
	copy.allocator = allocator;
	copy.code.init(allocator, self.code.len());
	copy.layers.init(allocator, self.layers.len());
	copy.export_layers.init(allocator, self.export_layers.len());
	copy.images.init(allocator, self.images.len());
	copy.const_colors.init(allocator, self.const_colors.len());
	copy.gradients.init(allocator, self.gradients.len());
	copy.curves.init(allocator, self.curves.len());
	copy.warps.init(allocator, self.warps.len());
	copy.scatters.init(allocator, self.scatters.len());
	copy.decals.init(allocator, self.decals.len());
	copy.spatial_passes.init(allocator, self.spatial_passes.len());
	copy.setup_ops.init(allocator, self.setup_ops.len());

	copy.output_mat_reg = self.output_mat_reg;
	copy.seed = self.seed;
	copy.is_procedural = self.is_procedural;
	copy.uses_thickness = self.uses_thickness;
	copy.uses_seams = self.uses_seams;
	copy.uses_detail_bump = self.uses_detail_bump;
	copy.uses_normal_strength = self.uses_normal_strength;
	copy.uses_normal_map = self.uses_normal_map;
	copy.uses_uv_images = self.uses_uv_images;
	copy.double_sided = self.double_sided;
	copy.alpha_mode = self.alpha_mode;
	copy.has_alpha_cutoff = self.has_alpha_cutoff;
	copy.alpha_cutoff = self.alpha_cutoff;
	copy.direct = self.direct;
	copy.uses_sheen = self.uses_sheen;
	copy.uses_clearcoat = self.uses_clearcoat;
	copy.uses_clearcoat_bump = self.uses_clearcoat_bump;
	copy.uses_anisotropy = self.uses_anisotropy;
	copy.uses_specular = self.uses_specular;
	copy.uses_transmission = self.uses_transmission;
	copy.uses_volume = self.uses_volume;
	copy.has_attenuation = self.has_attenuation;
	copy.attenuation_distance = self.attenuation_distance;
	copy.attenuation_color = self.has_attenuation ? self.attenuation_color : (Vec3f){ 1.0f, 1.0f, 1.0f };
	copy.dispersion = self.dispersion;
	copy.has_ior = self.has_ior;
	copy.ior = self.has_ior ? self.ior : (self.ior > 0.0f ? self.ior : 1.5f);
	copy.unlit = self.unlit;
	copy.tileable = self.tileable;
	copy.flipbook_cols = self.flipbook_cols;
	copy.flipbook_rows = self.flipbook_rows;
	copy.flipbook_loop = self.flipbook_loop;
	copy.has_uv_scale = self.has_uv_scale;
	copy.uv_scale = (self.uv_scale.x != 0.0f || self.uv_scale.y != 0.0f) ? self.uv_scale : (Vec2f){ 1.0f, 1.0f };
	copy.uv_offset = self.uv_offset;
	copy.uv_rot = self.uv_rot;
	copy.has_world_uv = self.has_world_uv;
	copy.world_uv = (self.world_uv.x > 0.0f && self.world_uv.y > 0.0f) ? self.world_uv : (Vec2f){ 1.0f, 1.0f };
	copy.ktx_hint = self.ktx_hint;

	if (self.code.len() > 0) copy.code.push_all(self.code.array_view());
	if (self.layers.len() > 0) copy.layers.push_all(self.layers.array_view());
	foreach (&el : self.export_layers)
	{
		TexExportLayerDesc el_copy = *el;
		el_copy.name = el.name.len > 0 ? el.name.copy(allocator) : "";
		el_copy.mask_attribute = el.mask_attribute.len > 0 ? el.mask_attribute.copy(allocator) : "";
		copy.export_layers.push(el_copy);
	}
	foreach (&img : self.images) copy.images.push(img.clone(allocator));
	if (self.const_colors.len() > 0) copy.const_colors.push_all(self.const_colors.array_view());
	if (self.gradients.len() > 0) copy.gradients.push_all(self.gradients.array_view());
	if (self.curves.len() > 0) copy.curves.push_all(self.curves.array_view());
	if (self.warps.len() > 0) copy.warps.push_all(self.warps.array_view());
	if (self.scatters.len() > 0) copy.scatters.push_all(self.scatters.array_view());
	if (self.decals.len() > 0) copy.decals.push_all(self.decals.array_view());
	if (self.spatial_passes.len() > 0) copy.spatial_passes.push_all(self.spatial_passes.array_view());
	if (self.setup_ops.len() > 0) copy.setup_ops.push_all(self.setup_ops.array_view());
	return copy;
}

fn bool tex_vec2_eq(Vec2f a, Vec2f b) @local @inline => a.x == b.x && a.y == b.y;
fn bool tex_vec3_eq(Vec3f a, Vec3f b) @local @inline => a.x == b.x && a.y == b.y && a.z == b.z;
fn bool tex_vec4_eq(Vec4f a, Vec4f b) @local @inline => a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w;

fn bool tex_expr_op_eq(TexExprOp* a, TexExprOp* b) @local @inline
{
	return a.op == b.op && a.imm == b.imm && a.target == b.target && a.aux == b.aux;
}

fn bool tex_expr_ref_eq(TexExprRef* a, TexExprRef* b) @local @inline
{
	return a.valid == b.valid
		&& a.is_const == b.is_const
		&& a.const_val == b.const_val
		&& a.start == b.start
		&& a.len == b.len;
}

fn bool tex_color_val_eq(TexColorVal* a, TexColorVal* b) @local @inline
{
	return a.valid == b.valid
		&& a.has_alpha == b.has_alpha
		&& a.is_dynamic == b.is_dynamic
		&& tex_vec4_eq(a.const_color, b.const_color)
		&& tex_expr_ref_eq(&a.expr, &b.expr);
}

fn bool tex_preset_eq(PresetParams* a, PresetParams* b) @local @inline
{
	return a.kind == b.kind
		&& a.has_color == b.has_color
		&& tex_vec3_eq(a.color, b.color)
		&& a.rust == b.rust
		&& a.wear == b.wear
		&& a.grime == b.grime
		&& a.scratches == b.scratches
		&& a.scale == b.scale
		&& a.seed == b.seed;
}

fn bool tex_direct_eq(DirectTexDesc* a, DirectTexDesc* b) @local
{
	return a.enabled == b.enabled
		&& a.albedo_img == b.albedo_img
		&& a.albedo_has_alpha == b.albedo_has_alpha
		&& a.normal_img == b.normal_img
		&& a.normal_flip_y == b.normal_flip_y
		&& a.normal_strength == b.normal_strength
		&& a.orm_img == b.orm_img
		&& a.ao_img == b.ao_img
		&& a.ao_chan == b.ao_chan
		&& a.rough_img == b.rough_img
		&& a.rough_chan == b.rough_chan
		&& a.metal_img == b.metal_img
		&& a.metal_chan == b.metal_chan
		&& a.height_img == b.height_img
		&& a.height_chan == b.height_chan
		&& a.bump_distance == b.bump_distance
		&& a.bump_strength == b.bump_strength
		&& a.emissive_img == b.emissive_img
		&& a.emissive_strength == b.emissive_strength
		&& a.rough_factor == b.rough_factor
		&& a.metal_factor == b.metal_factor
		&& a.ao_factor == b.ao_factor
		&& a.alpha_override == b.alpha_override
		&& a.has_alpha_override == b.has_alpha_override
		&& a.has_tint == b.has_tint
		&& tex_vec3_eq(a.tint_srgb, b.tint_srgb)
		&& a.albedo_passthrough == b.albedo_passthrough
		&& a.normal_passthrough == b.normal_passthrough
		&& a.orm_passthrough == b.orm_passthrough
		&& a.emissive_passthrough == b.emissive_passthrough
		&& a.height_passthrough == b.height_passthrough;
}

fn bool tex_warp_eq(TexWarpDesc* a, TexWarpDesc* b) @local
{
	return a.kind == b.kind
		&& tex_expr_ref_eq(&a.target, &b.target)
		&& tex_expr_ref_eq(&a.field_a, &b.field_a)
		&& tex_expr_ref_eq(&a.field_b, &b.field_b)
		&& tex_expr_ref_eq(&a.field_c, &b.field_c)
		&& tex_expr_ref_eq(&a.intensity, &b.intensity)
		&& tex_vec3_eq(a.dir, b.dir)
		&& a.samples == b.samples
		&& a.mode == b.mode
		&& a.pat_reg == b.pat_reg
		&& tex_expr_ref_eq(&a.rot_deg, &b.rot_deg)
		&& tex_expr_ref_eq(&a.jitter_rot, &b.jitter_rot)
		&& tex_expr_ref_eq(&a.jitter_offset, &b.jitter_offset)
		&& tex_expr_ref_eq(&a.jitter_scale, &b.jitter_scale)
		&& tex_expr_ref_eq(&a.uv_scale, &b.uv_scale)
		&& a.seed_bias == b.seed_bias;
}

fn bool tex_scatter_eq(TexScatterDesc* a, TexScatterDesc* b) @local
{
	return a.is_splatter == b.is_splatter
		&& tex_expr_ref_eq(&a.stamp_expr, &b.stamp_expr)
		&& tex_expr_ref_eq(&a.cols, &b.cols)
		&& tex_expr_ref_eq(&a.rows, &b.rows)
		&& tex_expr_ref_eq(&a.layers, &b.layers)
		&& tex_expr_ref_eq(&a.density, &b.density)
		&& tex_expr_ref_eq(&a.scale, &b.scale)
		&& tex_expr_ref_eq(&a.pos_jitter, &b.pos_jitter)
		&& tex_expr_ref_eq(&a.rot_deg, &b.rot_deg)
		&& tex_expr_ref_eq(&a.rot_jitter, &b.rot_jitter)
		&& tex_expr_ref_eq(&a.scale_jitter, &b.scale_jitter)
		&& tex_expr_ref_eq(&a.vary, &b.vary)
		&& tex_expr_ref_eq(&a.seed_off, &b.seed_off)
		&& a.seed_bias == b.seed_bias;
}

fn bool tex_decal_eq(TexDecalDesc* a, TexDecalDesc* b) @local
{
	return a.kind == b.kind
		&& a.target_has_alpha == b.target_has_alpha
		&& tex_expr_ref_eq(&a.target, &b.target)
		&& a.image_idx == b.image_idx
		&& tex_expr_ref_eq(&a.pos_x, &b.pos_x)
		&& tex_expr_ref_eq(&a.pos_y, &b.pos_y)
		&& tex_expr_ref_eq(&a.pos_z, &b.pos_z)
		&& tex_expr_ref_eq(&a.dir_x, &b.dir_x)
		&& tex_expr_ref_eq(&a.dir_y, &b.dir_y)
		&& tex_expr_ref_eq(&a.dir_z, &b.dir_z)
		&& tex_expr_ref_eq(&a.up_x, &b.up_x)
		&& tex_expr_ref_eq(&a.up_y, &b.up_y)
		&& tex_expr_ref_eq(&a.up_z, &b.up_z)
		&& tex_expr_ref_eq(&a.size_x, &b.size_x)
		&& tex_expr_ref_eq(&a.size_y, &b.size_y)
		&& tex_expr_ref_eq(&a.depth, &b.depth)
		&& tex_expr_ref_eq(&a.mirror_x, &b.mirror_x)
		&& tex_expr_ref_eq(&a.border_fade, &b.border_fade)
		&& tex_expr_ref_eq(&a.normal_falloff, &b.normal_falloff)
		&& a.height_img == b.height_img
		&& a.normal_img == b.normal_img;
}

fn bool tex_spatial_pass_eq(TexSpatialPass* a, TexSpatialPass* b) @local
{
	return a.op == b.op
		&& tex_expr_ref_eq(&a.input_expr, &b.input_expr)
		&& tex_expr_ref_eq(&a.fallback_expr, &b.fallback_expr)
		&& a.setup_count == b.setup_count
		&& a.radius == b.radius
		&& a.strength == b.strength
		&& a.angle == b.angle
		&& a.threshold == b.threshold;
}

fn bool tex_layer_eq(TexLayer* a, TexLayer* b) @local
{
	return a.kind == b.kind
		&& a.dst_mat_reg == b.dst_mat_reg
		&& a.src_mat_reg == b.src_mat_reg
		&& tex_preset_eq(&a.preset, &b.preset)
		&& a.stripe_axis == b.stripe_axis
		&& a.use_height_blend == b.use_height_blend
		&& a.color_blend == b.color_blend
		&& a.rough_blend == b.rough_blend
		&& a.height_blend == b.height_blend
		&& tex_color_val_eq(&a.color_a, &b.color_a)
		&& tex_color_val_eq(&a.color_b, &b.color_b)
		&& tex_expr_ref_eq(&a.mask, &b.mask)
		&& tex_expr_ref_eq(&a.opacity, &b.opacity)
		&& tex_expr_ref_eq(&a.height_contrast, &b.height_contrast)
		&& tex_expr_ref_eq(&a.height_offset, &b.height_offset)
		&& tex_expr_ref_eq(&a.rough_a, &b.rough_a)
		&& tex_expr_ref_eq(&a.rough_b, &b.rough_b)
		&& tex_expr_ref_eq(&a.metal, &b.metal)
		&& tex_expr_ref_eq(&a.height, &b.height)
		&& tex_expr_ref_eq(&a.bump, &b.bump)
		&& tex_expr_ref_eq(&a.detail_bump, &b.detail_bump)
		&& tex_expr_ref_eq(&a.normal_strength, &b.normal_strength)
		&& tex_color_val_eq(&a.normal_map, &b.normal_map)
		&& a.normal_flip_y == b.normal_flip_y
		&& tex_expr_ref_eq(&a.alpha, &b.alpha)
		&& tex_expr_ref_eq(&a.ao, &b.ao)
		&& tex_expr_ref_eq(&a.emissive_strength, &b.emissive_strength)
		&& tex_color_val_eq(&a.sheen_color, &b.sheen_color)
		&& tex_expr_ref_eq(&a.sheen_rough, &b.sheen_rough)
		&& tex_expr_ref_eq(&a.clearcoat, &b.clearcoat)
		&& tex_expr_ref_eq(&a.clearcoat_rough, &b.clearcoat_rough)
		&& tex_expr_ref_eq(&a.clearcoat_bump, &b.clearcoat_bump)
		&& tex_expr_ref_eq(&a.anisotropy, &b.anisotropy)
		&& tex_expr_ref_eq(&a.anisotropy_rot, &b.anisotropy_rot)
		&& tex_expr_ref_eq(&a.specular, &b.specular)
		&& tex_color_val_eq(&a.specular_color, &b.specular_color)
		&& tex_expr_ref_eq(&a.transmission, &b.transmission)
		&& tex_expr_ref_eq(&a.thickness, &b.thickness)
		&& tex_expr_ref_eq(&a.scale, &b.scale)
		&& tex_expr_ref_eq(&a.param_a, &b.param_a)
		&& tex_expr_ref_eq(&a.param_b, &b.param_b)
		&& tex_expr_ref_eq(&a.param_c, &b.param_c)
		&& tex_expr_ref_eq(&a.param_d, &b.param_d)
		&& tex_expr_ref_eq(&a.param_e, &b.param_e)
		&& tex_expr_ref_eq(&a.vary, &b.vary)
		&& tex_expr_ref_eq(&a.strength, &b.strength)
		&& a.image_idx == b.image_idx
		&& a.image_mode == b.image_mode
		&& a.decal_idx == b.decal_idx
		&& tex_expr_ref_eq(&a.height_mid, &b.height_mid)
		&& tex_expr_ref_eq(&a.height_strength, &b.height_strength)
		&& tex_expr_ref_eq(&a.cavity_strength, &b.cavity_strength);
}

fn bool tex_export_layer_eq(TexExportLayerDesc* a, TexExportLayerDesc* b) @local
{
	return a.name == b.name
		&& a.enabled == b.enabled
		&& a.blend_mode == b.blend_mode
		&& a.opacity == b.opacity
		&& tex_color_val_eq(&a.color, &b.color)
		&& a.has_tint == b.has_tint
		&& tex_vec3_eq(a.tint_srgb, b.tint_srgb)
		&& tex_expr_ref_eq(&a.rough, &b.rough)
		&& tex_expr_ref_eq(&a.metal, &b.metal)
		&& tex_expr_ref_eq(&a.height, &b.height)
		&& tex_color_val_eq(&a.normal_map, &b.normal_map)
		&& a.normal_flip_y == b.normal_flip_y
		&& tex_expr_ref_eq(&a.normal_strength, &b.normal_strength)
		&& a.bump_distance == b.bump_distance
		&& a.bump_strength == b.bump_strength
		&& a.height_blend == b.height_blend
		&& a.height_offset == b.height_offset
		&& tex_expr_ref_eq(&a.detail, &b.detail)
		&& a.detail_strength == b.detail_strength
		&& tex_vec2_eq(a.detail_uv_scale, b.detail_uv_scale)
		&& tex_vec2_eq(a.detail_uv_offset, b.detail_uv_offset)
		&& a.has_detail_uv_transform == b.has_detail_uv_transform
		&& tex_color_val_eq(&a.emissive, &b.emissive)
		&& tex_expr_ref_eq(&a.emissive_strength, &b.emissive_strength)
		&& tex_expr_ref_eq(&a.mask, &b.mask)
		&& a.mask_source == b.mask_source
		&& a.mask_channel == b.mask_channel
		&& a.mask_invert == b.mask_invert
		&& a.mask_attribute == b.mask_attribute
		&& tex_vec2_eq(a.uv_scale, b.uv_scale)
		&& tex_vec2_eq(a.uv_offset, b.uv_offset)
		&& a.has_uv_transform == b.has_uv_transform
		&& tex_vec2_eq(a.mask_uv_scale, b.mask_uv_scale)
		&& tex_vec2_eq(a.mask_uv_offset, b.mask_uv_offset)
		&& a.has_mask_uv_transform == b.has_mask_uv_transform
		&& a.res_override == b.res_override
		&& a.explicit_tileable == b.explicit_tileable
		&& a.tileable == b.tileable
		&& a.has_pack == b.has_pack
		&& a.pack_albedo_img == b.pack_albedo_img
		&& a.pack_normal_img == b.pack_normal_img
		&& a.pack_albedo_passthrough == b.pack_albedo_passthrough
		&& a.pack_normal_passthrough == b.pack_normal_passthrough;
}

fn bool tex_image_eq(TexImage* a, TexImage* b) @local
{
	return a.width == b.width
		&& a.height == b.height
		&& a.rgba.len == b.rgba.len
		&& a.raw_ktx2.len == b.raw_ktx2.len
		&& a.raw_ktx2 == b.raw_ktx2
		&& a.rgba == b.rgba;
}

<*
 Return true when `self` and `other` encode identical compiled texture programs and embedded images.

 @param [&in] self : "First texture program"
 @param [&in] other : "Second texture program to compare"

 @return "True when all program stages, descriptors, parameters, and embedded image payloads match"
*>
fn bool TexProgram.equals(&self, TexProgram* other)
{
	if (self.output_mat_reg != other.output_mat_reg
		|| self.seed != other.seed
		|| self.is_procedural != other.is_procedural
		|| self.uses_thickness != other.uses_thickness
		|| self.uses_seams != other.uses_seams
		|| self.uses_detail_bump != other.uses_detail_bump
		|| self.uses_normal_strength != other.uses_normal_strength
		|| self.uses_normal_map != other.uses_normal_map
		|| self.uses_uv_images != other.uses_uv_images
		|| self.double_sided != other.double_sided
		|| self.alpha_mode != other.alpha_mode
		|| self.has_alpha_cutoff != other.has_alpha_cutoff
		|| self.alpha_cutoff != other.alpha_cutoff
		|| self.uses_sheen != other.uses_sheen
		|| self.uses_clearcoat != other.uses_clearcoat
		|| self.uses_clearcoat_bump != other.uses_clearcoat_bump
		|| self.uses_anisotropy != other.uses_anisotropy
		|| self.uses_specular != other.uses_specular
		|| self.uses_transmission != other.uses_transmission
		|| self.uses_volume != other.uses_volume
		|| self.has_attenuation != other.has_attenuation
		|| self.attenuation_distance != other.attenuation_distance
		|| !tex_vec3_eq(self.attenuation_color, other.attenuation_color)
		|| self.dispersion != other.dispersion
		|| self.has_ior != other.has_ior
		|| self.ior != other.ior
		|| self.unlit != other.unlit
		|| self.tileable != other.tileable
		|| self.flipbook_cols != other.flipbook_cols
		|| self.flipbook_rows != other.flipbook_rows
		|| self.flipbook_loop != other.flipbook_loop
		|| self.has_uv_scale != other.has_uv_scale
		|| !tex_vec2_eq(self.uv_scale, other.uv_scale)
		|| !tex_vec2_eq(self.uv_offset, other.uv_offset)
		|| self.uv_rot != other.uv_rot
		|| self.has_world_uv != other.has_world_uv
		|| !tex_vec2_eq(self.world_uv, other.world_uv)
		|| self.ktx_hint != other.ktx_hint)
	{
		return false;
	}

	if (self.code.len() != other.code.len()
		|| self.layers.len() != other.layers.len()
		|| self.export_layers.len() != other.export_layers.len()
		|| self.images.len() != other.images.len()
		|| self.const_colors.len() != other.const_colors.len()
		|| self.gradients.len() != other.gradients.len()
		|| self.curves.len() != other.curves.len()
		|| self.warps.len() != other.warps.len()
		|| self.scatters.len() != other.scatters.len()
		|| self.decals.len() != other.decals.len()
		|| self.spatial_passes.len() != other.spatial_passes.len()
		|| self.setup_ops.len() != other.setup_ops.len())
	{
		return false;
	}

	if (!tex_direct_eq(&self.direct, &other.direct)) return false;

	for (sz i = 0; i < self.code.len(); i++)
	{
		if (!tex_expr_op_eq(self.code.get_ref(i), other.code.get_ref(i))) return false;
	}
	for (sz i = 0; i < self.setup_ops.len(); i++)
	{
		if (!tex_expr_ref_eq(self.setup_ops.get_ref(i), other.setup_ops.get_ref(i))) return false;
	}
	for (sz i = 0; i < self.const_colors.len(); i++)
	{
		if (!tex_vec4_eq(self.const_colors[i], other.const_colors[i])) return false;
	}
	for (sz i = 0; i < self.gradients.len(); i++)
	{
		if (self.gradients[i].pos != other.gradients[i].pos
			|| !tex_vec4_eq(self.gradients[i].color, other.gradients[i].color))
		{
			return false;
		}
	}
	for (sz i = 0; i < self.curves.len(); i++)
	{
		if (self.curves[i].x != other.curves[i].x || self.curves[i].y != other.curves[i].y) return false;
	}
	for (sz i = 0; i < self.warps.len(); i++)
	{
		if (!tex_warp_eq(self.warps.get_ref(i), other.warps.get_ref(i))) return false;
	}
	for (sz i = 0; i < self.scatters.len(); i++)
	{
		if (!tex_scatter_eq(self.scatters.get_ref(i), other.scatters.get_ref(i))) return false;
	}
	for (sz i = 0; i < self.decals.len(); i++)
	{
		if (!tex_decal_eq(self.decals.get_ref(i), other.decals.get_ref(i))) return false;
	}
	for (sz i = 0; i < self.spatial_passes.len(); i++)
	{
		if (!tex_spatial_pass_eq(self.spatial_passes.get_ref(i), other.spatial_passes.get_ref(i))) return false;
	}
	for (sz i = 0; i < self.layers.len(); i++)
	{
		if (!tex_layer_eq(self.layers.get_ref(i), other.layers.get_ref(i))) return false;
	}
	for (sz i = 0; i < self.export_layers.len(); i++)
	{
		if (!tex_export_layer_eq(self.export_layers.get_ref(i), other.export_layers.get_ref(i))) return false;
	}
	for (sz i = 0; i < self.images.len(); i++)
	{
		if (!tex_image_eq(self.images.get_ref(i), other.images.get_ref(i))) return false;
	}
	return true;
}

<*
 Wrap a `PresetParams` configuration as a ready-to-evaluate `TexProgram`.

 @param params : "Preset variant and tuning values"
 @param [&inout] allocator : "Owner allocator"

 @return "Compiled preset program. Caller frees with `TexProgram.free()`"
*>
fn TexProgram tex_program_from_preset(PresetParams params, Allocator allocator = mem)
{
	TexProgram prog;
	prog.init(allocator);
	prog.seed = params.seed;
	prog.is_procedural = true;
	prog.uses_detail_bump = true;
	prog.uses_sheen = params.kind.uses_sheen;
	prog.uses_clearcoat = params.kind.uses_clearcoat;
	prog.uses_clearcoat_bump = params.kind.uses_clearcoat_bump;
	prog.uses_anisotropy = params.kind.uses_anisotropy;
	prog.layers.push({
		.kind = BASE_PRESET,
		.preset = params,
	});
	return prog;
}

<*
 Wrap a flat `MaterialDef` as a non-procedural `TexProgram`.

 @param mat : "Flat PBR material properties"
 @param [&inout] allocator : "Owner allocator"

 @return "Flat program. Caller frees with `TexProgram.free()`"
*>
fn TexProgram tex_program_from_flat(mesh::MaterialDef mat, Allocator allocator = mem)
{
	TexProgram prog;
	prog.init(allocator);
	prog.is_procedural = false;

	bool has_emit = (mat.emissive.x > 1e-6f || mat.emissive.y > 1e-6f || mat.emissive.z > 1e-6f)
		&& mat.emissive_strength > 1e-6f;
	TexLayer layer = {
		.kind = BASE_PBR,
		.color_a = {
			.valid = true,
			.has_alpha = true,
			.const_color = mat.base_color,
		},
		.rough_a = { .valid = true, .is_const = true, .const_val = mat.roughness },
		.metal = { .valid = true, .is_const = true, .const_val = mat.metallic },
		.alpha = { .valid = true, .is_const = true, .const_val = mat.base_color.w },
	};
	if (has_emit)
	{
		layer.color_b = {
			.valid = true,
			.const_color = { mat.emissive.x, mat.emissive.y, mat.emissive.z, 1.0f },
		};
		layer.emissive_strength = { .valid = true, .is_const = true, .const_val = mat.emissive_strength };
	}
	bool has_sheen = mat.sheen_color.x > 1e-6f || mat.sheen_color.y > 1e-6f || mat.sheen_color.z > 1e-6f;
	if (has_sheen || mat.sheen_roughness > 1e-6f)
	{
		if (has_sheen)
		{
			layer.sheen_color = {
				.valid = true,
				.const_color = { mat.sheen_color.x, mat.sheen_color.y, mat.sheen_color.z, 1.0f },
			};
		}
		layer.sheen_rough = { .valid = true, .is_const = true, .const_val = mat.sheen_roughness };
		prog.uses_sheen = true;
	}
	bool has_cc = mat.clearcoat > 1e-6f;
	if (has_cc || mat.clearcoat_roughness > 1e-6f)
	{
		if (has_cc)
		{
			layer.clearcoat = { .valid = true, .is_const = true, .const_val = mat.clearcoat };
		}
		layer.clearcoat_rough = { .valid = true, .is_const = true, .const_val = mat.clearcoat_roughness };
		prog.uses_clearcoat = true;
	}
	if (mat.has_ior)
	{
		prog.has_ior = true;
		prog.ior = mat.ior;
	}
	prog.unlit = mat.unlit;
	prog.double_sided = mat.double_sided;
	prog.alpha_mode = mat.alpha_mode;
	prog.has_alpha_cutoff = mat.has_alpha_cutoff;
	prog.alpha_cutoff = mat.alpha_cutoff;
	if (mat.has_world_uv)
	{
		prog.has_world_uv = true;
		prog.world_uv = mat.effective_world_uv();
	}
	bool has_aniso = mat.anisotropy > 1e-6f;
	if (has_aniso || math::abs(mat.anisotropy_rotation) > 1e-6f)
	{
		if (has_aniso)
		{
			layer.anisotropy = { .valid = true, .is_const = true, .const_val = mat.anisotropy };
		}
		if (math::abs(mat.anisotropy_rotation) > 1e-6f)
		{
			layer.anisotropy_rot = {
				.valid = true,
				.is_const = true,
				.const_val = (float)kmath::rad_to_deg((double)mat.anisotropy_rotation),
			};
		}
		prog.uses_anisotropy = true;
	}
	if (mat.has_specular)
	{
		layer.specular = { .valid = true, .is_const = true, .const_val = mat.specular };
		layer.specular_color = {
			.valid = true,
			.const_color = { mat.specular_color.x, mat.specular_color.y, mat.specular_color.z, 1.0f },
		};
		prog.uses_specular = true;
	}
	if (mat.transmission > 1e-6f)
	{
		layer.transmission = { .valid = true, .is_const = true, .const_val = mat.transmission };
		prog.uses_transmission = true;
	}
	if (mat.thickness > 1e-6f)
	{
		layer.thickness = { .valid = true, .is_const = true, .const_val = mat.thickness };
		prog.uses_volume = true;
	}
	bool has_att_dist = mat.attenuation_distance > 1e-6f;
	Vec3f eff_att = mat.effective_attenuation_color();
	bool has_att_col = mat.has_volume
		&& (math::abs(eff_att.x - 1.0f) > 1e-5f
			|| math::abs(eff_att.y - 1.0f) > 1e-5f
			|| math::abs(eff_att.z - 1.0f) > 1e-5f);
	if (has_att_dist || has_att_col)
	{
		prog.has_attenuation = true;
		prog.uses_volume = true;
		prog.attenuation_distance = has_att_dist ? mat.attenuation_distance : 0.0f;
		prog.attenuation_color = eff_att;
	}
	else if (mat.has_volume)
	{
		prog.uses_volume = true;
	}
	if (mat.dispersion > 1e-6f)
	{
		prog.dispersion = mat.dispersion;
	}
	prog.layers.push(layer);
	return prog;
}

// --- Zero-allocation stack-resident VM state & runtime evaluator ---

struct TexVmState @private
{
	float[TEX_VM_SREG_CAP] sregs;
	Vec4f[TEX_VM_CREG_CAP] cregs;
	PatternSample[TEX_VM_PREG_CAP] pregs;
	Vec3f[TEX_VM_POS_CAP] pos_stack;
	int pos_sp;
	bool local_coords;
	float[TEX_VM_STACK_CAP] sstack;
	int sp;
	Vec4f[TEX_VM_CSTACK_CAP] cstack;
	int csp;
}

<* Guard runtime float-to-uint seed casts against NaN/Inf and out-of-range values. *>
fn uint safe_seed_off(float v) @local @inline
{
	if (!math::is_finite(v)) return 0u;
	return (uint)math::clamp(math::round(v), 0.0f, 1_000_000_000.0f);
}

<* Guard runtime float-to-int casts against NaN/Inf and clamp to `[lo, hi]`. *>
fn int safe_round_i(float v, int lo, int hi) @local @inline
{
	if (!math::is_finite(v)) return lo;
	float r = math::round(v);
	if (r <= (float)lo) return lo;
	if (r >= (float)hi) return hi;
	return (int)r;
}

<* Guard runtime float-to-int floor casts against NaN/Inf and huge magnitudes. *>
fn int safe_floor_i(float v) @local @inline
{
	if (!math::is_finite(v)) return 0;
	return (int)math::floor(math::clamp(v, -1_000_000_000.0f, 1_000_000_000.0f));
}

fn float pattern_field_value(PatternSample* p, int field_idx) @local @inline
{
	switch (field_idx)
	{
		case 0: return p.height;
		case 1: return p.mask;
		case 2: return p.cell_id;
		case 3: return p.edge_dist;
		case 4: return p.tilt;
		case 5: return p.local_u;
		case 6: return p.local_v;
		default: return p.height;
	}
}

fn Vec3f decode_tangent_normal(Vec4f c, bool flip_y) @local @inline
{
	float nx = c.x * 2.0f - 1.0f;
	float ny = c.y * 2.0f - 1.0f;
	if (flip_y) ny = -ny;
	float nz = math::max(0.05f, c.z * 2.0f - 1.0f);
	Vec3f n = kmath::vec3f_safe_norm({ nx, ny, nz });
	if (n.dot(n) < 0.5f) return { 0.0f, 0.0f, 1.0f };
	return n;
}

fn Vec3f blend_tangent_normals(Vec3f base, Vec3f top, float w) @local @inline
{
	Vec3f m = base.lerp(top, w);
	if (m.z < 0.05f) m.z = 0.05f;
	Vec3f n = kmath::vec3f_safe_norm(m);
	if (n.dot(n) < 0.5f) return { 0.0f, 0.0f, 1.0f };
	return n;
}

fn Vec4f sample_tex_image(TexImage* img, Vec3f pos, Vec3f normal, float u, float v, float scale, int mode) @local @inline
{
	float sc = math::max(1e-4f, scale);
	if (mode == 1)
	{
		return img.sample_bilinear(u * sc, v * sc);
	}
	Vec3f w = triplanar_weights(normal);
	Vec4f sx = img.sample_bilinear(pos.z * sc, -pos.y * sc);
	Vec4f sy = img.sample_bilinear(pos.x * sc, pos.z * sc);
	Vec4f samp_z = img.sample_bilinear(pos.x * sc, -pos.y * sc);
	return sx * w.x + sy * w.y + samp_z * w.z;
}

fn float extract_color_channel(Vec4f c, int chan) @local @inline
{
	switch (chan)
	{
		case 0: return c.x * 0.2126f + c.y * 0.7152f + c.z * 0.0722f;
		case 1: return c.x;
		case 2: return c.y;
		case 3: return c.z;
		case 4: return c.w;
		default: return c.x * 0.2126f + c.y * 0.7152f + c.z * 0.0722f;
	}
}

fn Vec3f eval_tangent_tetra_grad(
	TexProgram* prog,
	TexExprRef field,
	EvalCtx* ctx,
	TexVmState* vm,
	float eps) @local
{
	if (!field.valid || field.is_const) return { 0.0f, 0.0f, 0.0f };
	if (vm.pos_sp >= (int)TEX_VM_POS_CAP - 1) return { 0.0f, 0.0f, 0.0f };

	Vec3f base_p = vm.pos_stack[vm.pos_sp];
	vm.pos_sp++;

	vm.pos_stack[vm.pos_sp] = base_p + (Vec3f){  eps, -eps, -eps };
	float f0 = eval_scalar_ref(prog, field, ctx, vm, 0.0f);

	vm.pos_stack[vm.pos_sp] = base_p + (Vec3f){ -eps, -eps,  eps };
	float f1 = eval_scalar_ref(prog, field, ctx, vm, 0.0f);

	vm.pos_stack[vm.pos_sp] = base_p + (Vec3f){ -eps,  eps, -eps };
	float f2 = eval_scalar_ref(prog, field, ctx, vm, 0.0f);

	vm.pos_stack[vm.pos_sp] = base_p + (Vec3f){  eps,  eps,  eps };
	float f3 = eval_scalar_ref(prog, field, ctx, vm, 0.0f);

	vm.pos_sp--;

	float inv_4e = 0.25f / eps;
	Vec3f g = {
		( f0 - f1 - f2 + f3) * inv_4e,
		(-f0 - f1 + f2 + f3) * inv_4e,
		(-f0 + f1 - f2 + f3) * inv_4e,
	};

	Vec3f n = kmath::vec3f_safe_norm(ctx.normal);
	if (n.dot(n) < 0.5f) n = { 0.0f, 1.0f, 0.0f };
	Vec3f g_tan = g - n * g.dot(n);
	float len_sq = g_tan.dot(g_tan);
	if (!math::is_finite(len_sq) || len_sq <= 1e-12f) return { 0.0f, 0.0f, 0.0f };
	// Clamp steep noise discontinuities so marches stay bounded on curved geometry.
	const float MAX_GRAD = 4.0f;
	if (len_sq > MAX_GRAD * MAX_GRAD)
	{
		g_tan = g_tan * (MAX_GRAD / math::sqrt(len_sq));
	}
	return g_tan;
}

fn Vec3f compute_cell_uv_pos(TexProgram* prog, TexWarpDesc* d, EvalCtx* ctx, TexVmState* vm) @local
{
	PatternSample ps = (d.pat_reg >= 0 && d.pat_reg < (int)TEX_VM_PREG_CAP)
		? vm.pregs[d.pat_reg]
		: (PatternSample){};
	float rot_deg = eval_scalar_ref(prog, d.rot_deg, ctx, vm, 0.0f);
	float j_rot = eval_scalar_ref(prog, d.jitter_rot, ctx, vm, 0.0f);
	float j_off = eval_scalar_ref(prog, d.jitter_offset, ctx, vm, 1.0f);
	float j_sc = eval_scalar_ref(prog, d.jitter_scale, ctx, vm, 0.0f);
	float uv_sc = eval_scalar_ref(prog, d.uv_scale, ctx, vm, 1.0f);

	float cid_f = math::is_finite(ps.cell_id) ? math::clamp(ps.cell_id, 0.0f, 1.0f) : 0.0f;
	uint cid = (uint)math::round(cid_f * 16_777_215.0f);
	int lo = (int)(cid & 0xFFFFu);
	int hi = (int)(cid >> 16);
	uint h_seed = prog.seed + (uint)d.seed_bias + 911u;

	float h0 = kmath::hash3_f32(lo, hi, 0, h_seed);
	float h1 = kmath::hash3_f32(lo, hi, 1, h_seed);
	float h2 = kmath::hash3_f32(lo, hi, 2, h_seed);
	float h3 = kmath::hash3_f32(lo, hi, 3, h_seed);
	float h4 = kmath::hash3_f32(lo, hi, 4, h_seed);

	float off_u = (h0 * 2.0f - 1.0f) * j_off;
	float off_v = (h1 * 2.0f - 1.0f) * j_off;
	float cell_y = (h2 * 19.0f + 0.73f) * math::max(j_off, 0.25f);
	float ang_rad = (rot_deg + (h3 * 2.0f - 1.0f) * j_rot) * (float)(math::PI / 180.0);
	float sc = math::max(1e-4f, uv_sc * (1.0f + (h4 * 2.0f - 1.0f) * math::clamp(j_sc, 0.0f, 0.9f)));

	float cos_a = math::cos(ang_rad);
	float sin_a = math::sin(ang_rad);
	float lu = ps.local_u - 0.5f;
	float lv = ps.local_v - 0.5f;
	float ru = (lu * cos_a - lv * sin_a) * sc + 0.5f + off_u;
	float rv = (lu * sin_a + lv * cos_a) * sc + 0.5f + off_v;
	return { ru, cell_y, rv };
}

enum WarpTargetKind : char @local
{
	SCALAR,
	COLOR,
	PATTERN,
}

fn void eval_warp_target_at(
	TexProgram* prog,
	TexExprRef target,
	EvalCtx* ctx,
	TexVmState* vm,
	Vec3f shifted_p,
	WarpTargetKind target_kind,
	bool set_local) @local
{
	bool pushed = vm.pos_sp < (int)TEX_VM_POS_CAP - 1;
	bool prev_local = vm.local_coords;
	if (pushed)
	{
		if (set_local) vm.local_coords = true;
		vm.pos_stack[++vm.pos_sp] = shifted_p;
	}
	defer if (pushed)
	{
		vm.pos_sp--;
		if (set_local) vm.local_coords = prev_local;
	}

	switch (target_kind)
	{
		case SCALAR:
			float v = eval_scalar_ref(prog, target, ctx, vm, 0.0f);
			if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = v;
		case COLOR:
			Vec4f c = eval_color_ref(prog, target, ctx, vm, { 0, 0, 0, 1 });
			if (vm.csp < (int)TEX_VM_CSTACK_CAP) vm.cstack[vm.csp++] = c;
		case PATTERN:
			if (target.valid && !target.is_const && target.len > 0)
			{
				int base_sp = vm.sp;
				int base_csp = vm.csp;
				exec_code_slice(prog, prog.code.array_view(), (sz)target.start, (sz)target.len, ctx, vm);
				vm.sp = base_sp;
				vm.csp = base_csp;
			}
	}
}

fn void eval_slope_blur(
	TexProgram* prog,
	TexWarpDesc* d,
	EvalCtx* ctx,
	TexVmState* vm,
	float intensity,
	bool is_color) @local
{
	Vec3f base_p = vm.pos_stack[vm.pos_sp];
	bool do_march = vm.pos_sp < (int)TEX_VM_POS_CAP - 1 && math::abs(intensity) > 1e-7f;
	int steps = math::clamp(d.samples, 1, 8);

	if (!is_color)
	{
		float acc = eval_scalar_ref(prog, d.target, ctx, vm, 0.0f);
		if (do_march)
		{
			Vec3f step_vec = eval_tangent_tetra_grad(prog, d.field_a, ctx, vm, 0.012f) * (intensity / (float)steps);
			vm.pos_sp++;
			for (int k = 1; k <= steps; k++)
			{
				vm.pos_stack[vm.pos_sp] = base_p + step_vec * (float)k;
				float samp = eval_scalar_ref(prog, d.target, ctx, vm, acc);
				switch (d.mode)
				{
					case MIN: acc = math::min(acc, samp);
					case MAX: acc = math::max(acc, samp);
					case AVG: acc += samp;
				}
			}
			vm.pos_sp--;
			if (d.mode == AVG) acc /= (float)(steps + 1);
		}
		if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = acc;
		return;
	}

	Vec4f acc = eval_color_ref(prog, d.target, ctx, vm, { 0, 0, 0, 1 });
	if (do_march)
	{
		Vec3f step_vec = eval_tangent_tetra_grad(prog, d.field_a, ctx, vm, 0.012f) * (intensity / (float)steps);
		vm.pos_sp++;
		for (int k = 1; k <= steps; k++)
		{
			vm.pos_stack[vm.pos_sp] = base_p + step_vec * (float)k;
			Vec4f samp = eval_color_ref(prog, d.target, ctx, vm, acc);
			switch (d.mode)
			{
				case MIN:
					acc = {
						math::min(acc.x, samp.x),
						math::min(acc.y, samp.y),
						math::min(acc.z, samp.z),
						math::min(acc.w, samp.w),
					};
				case MAX:
					acc = {
						math::max(acc.x, samp.x),
						math::max(acc.y, samp.y),
						math::max(acc.z, samp.z),
						math::max(acc.w, samp.w),
					};
				case AVG:
					acc = acc + samp;
			}
		}
		vm.pos_sp--;
		if (d.mode == AVG) acc = acc * (1.0f / (float)(steps + 1));
	}
	if (vm.csp < (int)TEX_VM_CSTACK_CAP) vm.cstack[vm.csp++] = acc;
}

fn void exec_warp_desc(TexProgram* prog, TexWarpDesc* d, EvalCtx* ctx, TexVmState* vm) @local
{
	Vec3f base_p = vm.pos_stack[vm.pos_sp];
	float intensity = d.intensity.valid ? eval_scalar_ref(prog, d.intensity, ctx, vm, 0.05f) : 0.05f;

	switch (d.kind)
	{
		case WARP_SCALAR_FIELD:
		case WARP_COLOR_SCALAR:
			Vec3f g_tan = eval_tangent_tetra_grad(prog, d.field_a, ctx, vm, 0.015f);
			eval_warp_target_at(prog, d.target, ctx, vm, base_p + g_tan * intensity,
				d.kind == WARP_SCALAR_FIELD ? SCALAR : COLOR, set_local: false);

		case WARP_VEC3_FIELD:
		case WARP_COLOR_VEC3:
			float dx = eval_scalar_ref(prog, d.field_a, ctx, vm, 0.0f);
			float dy = eval_scalar_ref(prog, d.field_b, ctx, vm, 0.0f);
			float dz = eval_scalar_ref(prog, d.field_c, ctx, vm, 0.0f);
			eval_warp_target_at(prog, d.target, ctx, vm, base_p + (Vec3f){ dx, dy, dz } * intensity,
				d.kind == WARP_VEC3_FIELD ? SCALAR : COLOR, set_local: false);

		case DIR_WARP_SCALAR:
		case DIR_WARP_COLOR:
			float w = eval_scalar_ref(prog, d.field_a, ctx, vm, 0.0f);
			eval_warp_target_at(prog, d.target, ctx, vm, base_p + d.dir * (w * intensity),
				d.kind == DIR_WARP_SCALAR ? SCALAR : COLOR, set_local: false);

		case SLOPE_BLUR_SCALAR:
			eval_slope_blur(prog, d, ctx, vm, intensity, is_color: false);

		case SLOPE_BLUR_COLOR:
			eval_slope_blur(prog, d, ctx, vm, intensity, is_color: true);

		case CELL_UV_SCALAR:
		case CELL_UV_COLOR:
		case CELL_UV_PATTERN:
			Vec3f local_p = compute_cell_uv_pos(prog, d, ctx, vm);
			WarpTargetKind tk = d.kind == CELL_UV_SCALAR ? SCALAR : (d.kind == CELL_UV_COLOR ? COLOR : PATTERN);
			eval_warp_target_at(prog, d.target, ctx, vm, local_p, tk, set_local: true);
	}
}

fn void exec_scatter_layer(
	TexProgram* prog,
	TexScatterDesc* desc,
	PatternSample* acc,
	EvalCtx* ctx,
	TexVmState* vm,
	float u,
	float v,
	int per_x,
	int per_y,
	ScatterParams* sp,
	uint layer_seed) @local
{
	if (vm.pos_sp >= (int)TEX_VM_POS_CAP - 1) return;
	if (!math::is_finite(u) || !math::is_finite(v)) return;

	int ix = safe_floor_i(u);
	int iy = safe_floor_i(v);
	bool prev_local = vm.local_coords;
	vm.local_coords = true;
	vm.pos_sp++;

	for (int dy = -1; dy <= 1; dy++)
	{
		for (int dx = -1; dx <= 1; dx++)
		{
			ScatterCellXform xf = eval_scatter_cell_params(u, v, ix + dx, iy + dy, per_x, per_y, sp, layer_seed);
			if (!xf.active) continue;

			vm.pos_stack[vm.pos_sp] = { xf.local_uv.x, xf.cell_id * 17.3f, xf.local_uv.y };
			float raw_h = eval_scalar_ref(prog, desc.stamp_expr, ctx, vm, 0.0f);
			float clamped_raw = math::clamp(raw_h, 0.0f, 1.0f);
			if (clamped_raw <= 1e-6f) continue;

			float h_inst = clamped_raw * xf.height_scale;
			float inst_mask = kmath::smoothstep_f(0.01f, 0.08f, h_inst);
			if (inst_mask > acc.mask) acc.mask = inst_mask;
			if (h_inst > acc.height)
			{
				acc.height = h_inst;
				acc.cell_id = xf.cell_id;
				acc.edge_dist = h_inst;
				acc.tilt = math::clamp(xf.tilt * inst_mask, -1.0f, 1.0f);
				acc.local_u = math::clamp(xf.local_uv.x, 0.0f, 1.0f);
				acc.local_v = math::clamp(xf.local_uv.y, 0.0f, 1.0f);
			}
		}
	}

	vm.pos_sp--;
	vm.local_coords = prev_local;
}

fn PatternSample exec_scatter_desc(
	TexProgram* prog,
	TexScatterDesc* desc,
	EvalCtx* ctx,
	TexVmState* vm,
	bool eff_tile) @local
{
	Vec3f cur_pos = vm.pos_stack[vm.pos_sp];
	float cols = eval_scalar_ref(prog, desc.cols, ctx, vm, desc.is_splatter ? 6.0f : 4.0f);
	float rows = desc.is_splatter ? cols : eval_scalar_ref(prog, desc.rows, ctx, vm, 4.0f);
	int layers = desc.is_splatter
		? safe_round_i(eval_scalar_ref(prog, desc.layers, ctx, vm, 3.0f), 1, 8)
		: 1;
	ScatterParams sp = {
		.scale = eval_scalar_ref(prog, desc.scale, ctx, vm, desc.is_splatter ? 0.65f : 0.7f),
		.pos_jitter = desc.is_splatter ? 0.45f : eval_scalar_ref(prog, desc.pos_jitter, ctx, vm, 0.15f),
		.rot_deg = eval_scalar_ref(prog, desc.rot_deg, ctx, vm, 0.0f),
		.rot_jitter = eval_scalar_ref(prog, desc.rot_jitter, ctx, vm, desc.is_splatter ? 180.0f : 0.0f),
		.scale_jitter = eval_scalar_ref(prog, desc.scale_jitter, ctx, vm, desc.is_splatter ? 0.35f : 0.15f),
		.vary = eval_scalar_ref(prog, desc.vary, ctx, vm, desc.is_splatter ? 0.35f : 0.25f),
		.density = desc.is_splatter ? eval_scalar_ref(prog, desc.density, ctx, vm, 0.65f) : 1.0f,
	};
	uint s_off = safe_seed_off(eval_scalar_ref(prog, desc.seed_off, ctx, vm, 0.0f));
	uint pat_seed = prog.seed + s_off + (uint)desc.seed_bias;

	if (eff_tile)
	{
		PatternSample acc;
		if (!desc.is_splatter)
		{
			int per_x = kmath::snap_period(cols);
			int per_y = kmath::snap_period(rows);
			float u = kmath::fract_f(cur_pos.x) * (float)per_x;
			float v = kmath::fract_f(cur_pos.z) * (float)per_y;
			exec_scatter_layer(prog, desc, &acc, ctx, vm, u, v, per_x, per_y, &sp, pat_seed + SCATTER_PLANE_SEED_STEP);
		}
		else
		{
			int per = kmath::snap_period(cols);
			float fper = (float)per;
			float ux = kmath::fract_f(cur_pos.x);
			float uz = kmath::fract_f(cur_pos.z);
			for (int li = 0; li < layers; li++)
			{
				Vec2f off = scatter_layer_offset(li, 1, pat_seed);
				float lu = kmath::fract_f(ux + off.x) * fper;
				float lv = kmath::fract_f(uz + off.y) * fper;
				uint layer_seed = pat_seed + (uint)li * SCATTER_LAYER_SEED_STEP + SCATTER_PLANE_SEED_STEP;
				exec_scatter_layer(prog, desc, &acc, ctx, vm, lu, lv, per, per, &sp, layer_seed);
			}
		}
		return acc;
	}

	float cf = math::max(cols, 1e-4f);
	float rf = math::max(rows, 1e-4f);
	Vec3f w = triplanar_weights(ctx.normal);
	bool has_x = w.x > 1e-5f;
	bool has_y = w.y > 1e-5f;
	bool has_z = w.z > 1e-5f;

	PatternSample sx;
	PatternSample sy;
	PatternSample sz_sample;
	if (!desc.is_splatter)
	{
		if (has_x) exec_scatter_layer(prog, desc, &sx, ctx, vm, cur_pos.z * cf, cur_pos.y * rf, 0, 0, &sp, pat_seed);
		if (has_y) exec_scatter_layer(prog, desc, &sy, ctx, vm, cur_pos.x * cf, cur_pos.z * rf, 0, 0, &sp, pat_seed + SCATTER_PLANE_SEED_STEP);
		if (has_z) exec_scatter_layer(prog, desc, &sz_sample, ctx, vm, cur_pos.x * cf, cur_pos.y * rf, 0, 0, &sp, pat_seed + 2u * SCATTER_PLANE_SEED_STEP);
	}
	else
	{
		float px = cur_pos.x * cf;
		float py = cur_pos.y * cf;
		float pz = cur_pos.z * cf;
		for (int li = 0; li < layers; li++)
		{
			uint base_ls = pat_seed + (uint)li * SCATTER_LAYER_SEED_STEP;
			if (has_x)
			{
				Vec2f off = scatter_layer_offset(li, 0, pat_seed);
				exec_scatter_layer(prog, desc, &sx, ctx, vm, pz + off.x, py + off.y, 0, 0, &sp, base_ls);
			}
			if (has_y)
			{
				Vec2f off = scatter_layer_offset(li, 1, pat_seed);
				exec_scatter_layer(prog, desc, &sy, ctx, vm, px + off.x, pz + off.y, 0, 0, &sp, base_ls + SCATTER_PLANE_SEED_STEP);
			}
			if (has_z)
			{
				Vec2f off = scatter_layer_offset(li, 2, pat_seed);
				exec_scatter_layer(prog, desc, &sz_sample, ctx, vm, px + off.x, py + off.y, 0, 0, &sp, base_ls + 2u * SCATTER_PLANE_SEED_STEP);
			}
		}
	}
	return pat_combine_triplanar(w, has_x, sx, has_y, sy, has_z, sz_sample);
}

fn float spatial_mask_falloff(float d, float soft) @local @inline
{
	if (!math::is_finite(d)) return 0.0f;
	float s = math::clamp(soft, 0.0f, 1.0f);
	if (s <= 1e-6f) return d <= 1.0f ? 1.0f : 0.0f;
	if (d >= 1.0f) return 0.0f;
	float inner = 1.0f - s;
	if (d <= inner) return 1.0f;
	return 1.0f - kmath::smoothstep_f(inner, 1.0f, d);
}

fn float eval_mask_ellipsoid(
	Vec3f cur_pos,
	Vec3f center,
	Vec3f radii,
	Vec3f rot_deg,
	float soft,
	bool mirror_x) @local
{
	Vec3f p = cur_pos;
	if (mirror_x) p.x = math::abs(p.x);
	Vec3f local = p - center;

	// Inverse of Kiln's intrinsic XYZ / extrinsic ZYX Euler matrix (`Rz * Ry * Rx`).
	if (math::abs(rot_deg.z) > 1e-6f)
	{
		float a = (float)kmath::deg_to_rad((double)rot_deg.z);
		float c = math::cos(a);
		float s = math::sin(a);
		local = { local.x * c + local.y * s, -local.x * s + local.y * c, local.z };
	}
	if (math::abs(rot_deg.y) > 1e-6f)
	{
		float a = (float)kmath::deg_to_rad((double)rot_deg.y);
		float c = math::cos(a);
		float s = math::sin(a);
		local = { local.x * c - local.z * s, local.y, local.x * s + local.z * c };
	}
	if (math::abs(rot_deg.x) > 1e-6f)
	{
		float a = (float)kmath::deg_to_rad((double)rot_deg.x);
		float c = math::cos(a);
		float s = math::sin(a);
		local = { local.x, local.y * c + local.z * s, -local.y * s + local.z * c };
	}

	Vec3f q = {
		local.x / math::max(math::abs(radii.x), 1e-6f),
		local.y / math::max(math::abs(radii.y), 1e-6f),
		local.z / math::max(math::abs(radii.z), 1e-6f),
	};
	return spatial_mask_falloff(math::sqrt(q.dot(q)), soft);
}

fn float eval_mask_capsule(
	Vec3f cur_pos,
	Vec3f a,
	Vec3f b,
	float r,
	float soft,
	bool mirror_x) @local
{
	Vec3f p = cur_pos;
	if (mirror_x) p.x = math::abs(p.x);
	Vec3f pa = p - a;
	Vec3f ba = b - a;
	float ba_len_sq = ba.dot(ba);
	float h = ba_len_sq > 1e-12f ? math::clamp(pa.dot(ba) / ba_len_sq, 0.0f, 1.0f) : 0.0f;
	Vec3f diff = pa - ba * h;
	float d = math::sqrt(diff.dot(diff)) / math::max(math::abs(r), 1e-6f);
	return spatial_mask_falloff(d, soft);
}

struct DecalProjHit @local
{
	bool active;
	float u;
	float v;
	float weight;
	Vec3f right;
	Vec3f up;
	Vec3f front;
	bool flipped_x;
}

fn DecalProjHit eval_decal_projection(
	TexProgram* prog,
	TexDecalDesc* d,
	EvalCtx* ctx,
	TexVmState* vm) @local
{
	float depth = eval_scalar_ref(prog, d.depth, ctx, vm, 0.15f);
	if (!math::is_finite(depth) || depth <= 1e-6f) return { .active = false };

	bool mirror_x = eval_scalar_ref(prog, d.mirror_x, ctx, vm, 0.0f) != 0.0f;
	Vec3f p = vm.pos_stack[vm.pos_sp];
	Vec3f n = kmath::vec3f_safe_norm(ctx.normal);
	bool flipped_x = false;
	if (mirror_x)
	{
		if (p.x < 0.0f)
		{
			n.x = -n.x;
			flipped_x = true;
		}
		p.x = math::abs(p.x);
	}

	Vec3f dir_raw = {
		eval_scalar_ref(prog, d.dir_x, ctx, vm, 0.0f),
		eval_scalar_ref(prog, d.dir_y, ctx, vm, 0.0f),
		eval_scalar_ref(prog, d.dir_z, ctx, vm, 1.0f),
	};
	Vec3f n_dir = kmath::vec3f_safe_norm(dir_raw);
	if (n_dir.dot(n_dir) < 0.5f) n_dir = { 0.0f, 0.0f, 1.0f };

	// Strictly reject back-facing surfaces (`dot(N, dir) <= 0`) so decals never bleed through.
	float nd = n.dot(n_dir);
	if (nd <= 0.0f) return { .active = false };

	float nf = eval_scalar_ref(prog, d.normal_falloff, ctx, vm, -1.0f);
	float facing;
	if (math::is_finite(nf) && nf >= 0.0f)
	{
		float lo = math::clamp(nf, 0.0f, 0.97f);
		float hi = math::min(lo + 0.45f, 0.98f);
		if (nd <= lo) return { .active = false };
		facing = kmath::smoothstep_f(lo, hi, nd);
	}
	else
	{
		facing = kmath::smoothstep_f(0.0f, 0.25f, nd);
	}
	if (facing <= 1e-6f) return { .active = false };

	Vec3f pos = {
		eval_scalar_ref(prog, d.pos_x, ctx, vm, 0.0f),
		eval_scalar_ref(prog, d.pos_y, ctx, vm, 0.0f),
		eval_scalar_ref(prog, d.pos_z, ctx, vm, 0.0f),
	};
	Vec3f rel = p - pos;
	float proj_z = math::abs(rel.dot(n_dir));
	if (proj_z >= depth) return { .active = false };

	Vec3f up_raw = {
		eval_scalar_ref(prog, d.up_x, ctx, vm, 0.0f),
		eval_scalar_ref(prog, d.up_y, ctx, vm, 1.0f),
		eval_scalar_ref(prog, d.up_z, ctx, vm, 0.0f),
	};
	Vec3f n_up = kmath::vec3f_safe_norm(up_raw);
	if (n_up.dot(n_up) < 0.5f || math::abs(n_dir.dot(n_up)) > 0.999f)
	{
		n_up = math::abs(n_dir.y) < 0.99f ? (Vec3f){ 0.0f, 1.0f, 0.0f } : (Vec3f){ 0.0f, 0.0f, -1.0f };
	}
	// Right-handed face basis: looking at the face along `-n_dir` with `ortho_up` up has `+right` to viewer right.
	Vec3f right = kmath::vec3f_safe_norm(n_up.cross(n_dir));
	Vec3f ortho_up = kmath::vec3f_safe_norm(n_dir.cross(right));

	float sx = math::max(math::abs(eval_scalar_ref(prog, d.size_x, ctx, vm, 0.1f)), 1e-6f);
	float sy = math::max(math::abs(eval_scalar_ref(prog, d.size_y, ctx, vm, 0.1f)), 1e-6f);
	float u = rel.dot(right) / sx + 0.5f;
	float v = rel.dot(ortho_up) / sy + 0.5f;
	if (u < 0.0f || u > 1.0f || v < 0.0f || v > 1.0f) return { .active = false };

	float edge_w = 1.0f;
	float bf = eval_scalar_ref(prog, d.border_fade, ctx, vm, 0.0f);
	if (math::is_finite(bf) && bf > 1e-6f)
	{
		float bf_clamped = math::clamp(bf, 0.0f, 0.5f);
		float edge_d = math::min(math::min(u, 1.0f - u), math::min(v, 1.0f - v));
		edge_w = kmath::smoothstep_f(0.0f, bf_clamped, edge_d);
		if (edge_w <= 1e-6f) return { .active = false };
	}

	float depth_fade = 1.0f - kmath::smoothstep_f(depth * 0.75f, depth, proj_z);
	float w = facing * depth_fade * edge_w;
	if (w <= 1e-6f) return { .active = false };

	return {
		.active = true,
		.u = u,
		.v = v,
		.weight = w,
		.right = right,
		.up = ortho_up,
		.front = n_dir,
		.flipped_x = flipped_x,
	};
}

fn float eval_decal_hit_scalar(
	TexProgram* prog,
	TexDecalDesc* d,
	DecalProjHit* hit,
	EvalCtx* ctx,
	TexVmState* vm) @local
{
	float val = 0.0f;
	if (d.kind == DECAL_SCALAR)
	{
		EvalCtx local_ctx = *ctx;
		local_ctx.u = hit.u;
		local_ctx.v = hit.v;
		if (vm.pos_sp < (int)TEX_VM_POS_CAP - 1)
		{
			bool prev_local = vm.local_coords;
			vm.local_coords = true;
			vm.pos_stack[++vm.pos_sp] = { hit.u, 0.0f, hit.v };
			val = eval_scalar_ref(prog, d.target, &local_ctx, vm, 0.0f);
			vm.pos_sp--;
			vm.local_coords = prev_local;
		}
		else
		{
			val = eval_scalar_ref(prog, d.target, &local_ctx, vm, 0.0f);
		}
	}
	return val * hit.weight;
}

fn Vec4f eval_decal_hit_color(
	TexProgram* prog,
	TexDecalDesc* d,
	DecalProjHit* hit,
	EvalCtx* ctx,
	TexVmState* vm) @local
{
	if (d.kind == DECAL_IMAGE)
	{
		TexImage[] images = prog.images.array_view();
		if (d.image_idx < 0 || (sz)d.image_idx >= images.len) return { 0.0f, 0.0f, 0.0f, 0.0f };
		// Flip V when sampling top-down PNG/JPG/KTX2 rows so `v = 1` (+ortho_up) maps to row 0 (top of image).
		Vec4f c = images[d.image_idx].sample_bilinear_clamped(hit.u, 1.0f - hit.v);
		return { c.x, c.y, c.z, math::clamp(c.w * hit.weight, 0.0f, 1.0f) };
	}

	Vec4f c = { 0.0f, 0.0f, 0.0f, 1.0f };
	EvalCtx local_ctx = *ctx;
	local_ctx.u = hit.u;
	local_ctx.v = hit.v;
	if (vm.pos_sp < (int)TEX_VM_POS_CAP - 1)
	{
		bool prev_local = vm.local_coords;
		vm.local_coords = true;
		vm.pos_stack[++vm.pos_sp] = { hit.u, 0.0f, hit.v };
		c = eval_color_ref(prog, d.target, &local_ctx, vm, { 0.0f, 0.0f, 0.0f, 1.0f });
		vm.pos_sp--;
		vm.local_coords = prev_local;
	}
	else
	{
		c = eval_color_ref(prog, d.target, &local_ctx, vm, { 0.0f, 0.0f, 0.0f, 1.0f });
	}
	float src_a = d.target_has_alpha ? c.w : 1.0f;
	return { c.x, c.y, c.z, math::clamp(src_a * hit.weight, 0.0f, 1.0f) };
}

fn float eval_decal_scalar(
	TexProgram* prog,
	TexDecalDesc* d,
	EvalCtx* ctx,
	TexVmState* vm) @local
{
	DecalProjHit hit = eval_decal_projection(prog, d, ctx, vm);
	if (!hit.active) return 0.0f;
	return eval_decal_hit_scalar(prog, d, &hit, ctx, vm);
}

fn Vec4f eval_decal_color(
	TexProgram* prog,
	TexDecalDesc* d,
	EvalCtx* ctx,
	TexVmState* vm) @local
{
	DecalProjHit hit = eval_decal_projection(prog, d, ctx, vm);
	if (!hit.active) return { 0.0f, 0.0f, 0.0f, 0.0f };
	return eval_decal_hit_color(prog, d, &hit, ctx, vm);
}

fn Vec3f decal_normal_to_tangent_space(Vec3f dn, Vec3f surf_n_raw, Vec4f surf_tan, DecalProjHit* hit) @local @inline
{
	Vec3f orig_n = kmath::vec3f_safe_norm(surf_n_raw);
	if (orig_n.dot(orig_n) < 0.5f) orig_n = hit.front;

	Vec3f n_mir = orig_n;
	if (hit.flipped_x) n_mir.x = -n_mir.x;

	// Parallel-transport the decal basis onto `n_mir` so flat normal maps preserve curved geometry.
	float c = math::clamp(hit.front.dot(n_mir), -0.999f, 1.0f);
	Vec3f v = hit.front.cross(n_mir);
	float k = 1.0f / (1.0f + c);
	Vec3f t_surf = kmath::vec3f_safe_norm(hit.right + v.cross(hit.right) + v.cross(v.cross(hit.right)) * k);
	if (t_surf.dot(t_surf) < 0.5f) t_surf = hit.right;
	Vec3f b_surf = kmath::vec3f_safe_norm(n_mir.cross(t_surf));
	if (b_surf.dot(b_surf) < 0.5f) b_surf = hit.up;

	Vec3f n_world = kmath::vec3f_safe_norm(t_surf * dn.x + b_surf * dn.y + n_mir * dn.z);
	if (n_world.dot(n_world) < 0.5f) n_world = n_mir;
	if (hit.flipped_x) n_world.x = -n_world.x;

	// Encode into the mesh's MikkTSpace tangent frame when available; fall back to a synthetic frame standalone.
	Vec3f t_frame;
	Vec3f b_frame;
	Vec3f t_xyz = { surf_tan.x, surf_tan.y, surf_tan.z };
	if (t_xyz.dot(t_xyz) > 0.25f)
	{
		Vec3f t_ortho = kmath::vec3f_safe_norm(t_xyz - orig_n * t_xyz.dot(orig_n));
		if (t_ortho.dot(t_ortho) >= 0.5f)
		{
			t_frame = t_ortho;
			float b_sign = surf_tan.w < 0.0f ? -1.0f : 1.0f;
			b_frame = kmath::vec3f_safe_norm(orig_n.cross(t_frame) * b_sign);
		}
	}
	if (t_frame.dot(t_frame) < 0.5f)
	{
		Vec3f ref_up = math::abs(orig_n.y) < 0.99f ? (Vec3f){ 0.0f, 1.0f, 0.0f } : (Vec3f){ 1.0f, 0.0f, 0.0f };
		t_frame = kmath::vec3f_safe_norm(ref_up.cross(orig_n));
		if (t_frame.dot(t_frame) < 0.5f) t_frame = { 1.0f, 0.0f, 0.0f };
		b_frame = kmath::vec3f_safe_norm(orig_n.cross(t_frame));
	}

	Vec3f tn = { n_world.dot(t_frame), n_world.dot(b_frame), math::max(0.05f, n_world.dot(orig_n)) };
	tn = kmath::vec3f_safe_norm(tn);
	if (tn.dot(tn) < 0.5f) return { 0.0f, 0.0f, 1.0f };
	return tn;
}

fn float sample_spatial_buf_bilinear(float[] buf, uint w, uint h, float u, float v) @local @inline
{
	if (!math::is_finite(u) || !math::is_finite(v)) return 0.0f;
	float fx = kmath::fract_f(u) * (float)w - 0.5f;
	float fy = kmath::fract_f(v) * (float)h - 0.5f;
	int x0 = safe_floor_i(fx);
	int y0 = safe_floor_i(fy);
	return sample_tile_bilinear_offset(buf, w, h, 0u, 0u, x0, y0, fx - (float)x0, fy - (float)y0);
}

fn float eval_spatial_fallback(TexProgram* prog, TexSpatialPass* spass, EvalCtx* ctx, TexVmState* vm) @local
{
	TexExprRef expr = (vm.pos_sp > 0 && spass.fallback_expr.valid)
		? spass.fallback_expr
		: spass.input_expr;
	float h_c = eval_scalar_ref(prog, expr, ctx, vm, 0.0f);

	switch (spass.op)
	{
		case BLUR:
		case SHARPEN:
		case BEVEL_MAP:
		case DIR_BLUR:
		case DILATE:
		case ERODE:
		case CACHE:
			return h_c;
		case EDGE_DETECT:
		case HEIGHT_CURV:
		case HEIGHT_AO:
			if (vm.pos_sp >= (int)TEX_VM_POS_CAP - 1)
			{
				return spass.op == HEIGHT_AO ? 1.0f : 0.0f;
			}
			TexExprRef ring_expr = spass.fallback_expr.valid ? spass.fallback_expr : spass.input_expr;
			Vec3f n = kmath::vec3f_safe_norm(ctx.normal);
			if (n.dot(n) < 0.5f) n = { 0.0f, 1.0f, 0.0f };
			Vec3f up = math::abs(n.y) < 0.99f ? (Vec3f){ 0.0f, 1.0f, 0.0f } : (Vec3f){ 1.0f, 0.0f, 0.0f };
			Vec3f t = kmath::vec3f_safe_norm(up.cross(n));
			Vec3f b = kmath::vec3f_safe_norm(n.cross(t));
			float r_world = math::clamp(spass.radius, 1.0f, 32.0f) * 0.004f;
			Vec3f base_p = vm.pos_stack[vm.pos_sp];

			vm.pos_sp++;
			vm.pos_stack[vm.pos_sp] = base_p + t * r_world;
			float h0 = eval_scalar_ref(prog, ring_expr, ctx, vm, h_c);
			vm.pos_stack[vm.pos_sp] = base_p - t * r_world;
			float h1 = eval_scalar_ref(prog, ring_expr, ctx, vm, h_c);
			vm.pos_stack[vm.pos_sp] = base_p + b * r_world;
			float h2 = eval_scalar_ref(prog, ring_expr, ctx, vm, h_c);
			vm.pos_stack[vm.pos_sp] = base_p - b * r_world;
			float h3 = eval_scalar_ref(prog, ring_expr, ctx, vm, h_c);
			vm.pos_sp--;

			if (spass.op == EDGE_DETECT)
			{
				float gx = (h0 - h1) * 0.5f;
				float gy = (h2 - h3) * 0.5f;
				float grad = math::sqrt(gx * gx + gy * gy);
				float thresh = math::clamp(spass.threshold, 0.005f, 1.0f);
				return math::clamp(kmath::smoothstep_f(thresh * 0.5f, thresh, grad) * spass.strength, 0.0f, 1.0f);
			}

			float avg_ring = 0.25f * (h0 + h1 + h2 + h3);
			if (spass.op == HEIGHT_CURV)
			{
				return math::clamp((h_c - avg_ring) * spass.strength * 4.0f, -1.0f, 1.0f);
			}
			return math::clamp(1.0f - math::max(0.0f, (avg_ring - h_c) * spass.strength * 4.0f), 0.0f, 1.0f);
	}
}

fn void store_pattern_result(TexVmState* vm, PatternSample pat, int reg_target, int field_idx) @local @inline
{
	if (reg_target >= 0 && reg_target < (int)TEX_VM_PREG_CAP)
	{
		vm.pregs[reg_target] = pat;
	}
	else if (vm.sp < (int)TEX_VM_STACK_CAP)
	{
		vm.sstack[vm.sp++] = pattern_field_value(&pat, field_idx);
	}
}

fn Vec2f sdf2d_coord(Vec3f cur_pos, bool local_coords) @local @inline
{
	return local_coords
		? (Vec2f){ cur_pos.x, cur_pos.z }
		: (Vec2f){ kmath::fract_f(cur_pos.x), kmath::fract_f(cur_pos.z) };
}

fn void exec_pattern_op(
	TexProgram* prog,
	TexExprOp ins,
	Vec3f cur_pos,
	uint seed,
	EvalCtx* ctx,
	TexVmState* vm,
	bool eff_tile) @local
{
	switch (ins.op)
	{
		case EVAL_TILE_GRID:
			if (vm.sp < 7) return;
			vm.sp -= 7;
			int b = vm.sp;
			uint pat_seed = seed + safe_seed_off(vm.sstack[b + 6]) + (uint)(ins.aux >> 3);
			PatternSample pat = eff_tile
				? tile_grid_tile(
					cur_pos,
					vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2],
					vm.sstack[b + 3], vm.sstack[b + 4], vm.sstack[b + 5],
					pat_seed)
				: tile_grid3(
					cur_pos, ctx.normal,
					vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2],
					vm.sstack[b + 3], vm.sstack[b + 4], vm.sstack[b + 5],
					pat_seed);
			store_pattern_result(vm, pat, ins.target, ins.aux & 7);

		case EVAL_VORONOI:
			if (vm.sp < 5) return;
			vm.sp -= 5;
			int b = vm.sp;
			uint pat_seed = seed + safe_seed_off(vm.sstack[b + 4]) + (uint)(ins.aux >> 3);
			PatternSample pat = eff_tile
				? voronoi_tile(
					cur_pos,
					vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2], vm.sstack[b + 3],
					pat_seed)
				: voronoi3(
					cur_pos,
					vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2], vm.sstack[b + 3],
					pat_seed);
			store_pattern_result(vm, pat, ins.target, ins.aux & 7);

		case EVAL_PLANKS:
			if (vm.sp < 8) return;
			vm.sp -= 8;
			int b = vm.sp;
			uint pat_seed = seed + safe_seed_off(vm.sstack[b + 7]) + (uint)(ins.aux >> 3);
			PatternSample pat = eff_tile
				? planks_tile(
					cur_pos,
					vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2],
					vm.sstack[b + 3], vm.sstack[b + 4], vm.sstack[b + 5], vm.sstack[b + 6],
					pat_seed)
				: planks3(
					cur_pos, ctx.normal,
					vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2],
					vm.sstack[b + 3], vm.sstack[b + 4], vm.sstack[b + 5], vm.sstack[b + 6],
					pat_seed);
			store_pattern_result(vm, pat, ins.target, ins.aux & 7);

		case EVAL_CRACKS:
			if (vm.sp < 6) return;
			vm.sp -= 6;
			int b = vm.sp;
			uint pat_seed = seed + safe_seed_off(vm.sstack[b + 5]) + (uint)(ins.aux >> 3);
			int oct = safe_round_i(vm.sstack[b + 4], 1, 8);
			PatternSample pat = eff_tile
				? cracks_tile(
					cur_pos,
					vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2],
					vm.sstack[b + 3], oct, pat_seed)
				: cracks3(
					cur_pos,
					vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2],
					vm.sstack[b + 3], oct, pat_seed);
			store_pattern_result(vm, pat, ins.target, ins.aux & 7);

		case EVAL_WOOD_GRAIN:
			if (vm.sp < 5) return;
			vm.sp -= 5;
			int b = vm.sp;
			uint pat_seed = seed + safe_seed_off(vm.sstack[b + 4]) + (uint)(ins.aux >> 3);
			Vec4f wg = eff_tile
				? kmath::wood_grain3_tile(
					cur_pos,
					vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2], vm.sstack[b + 3],
					pat_seed)
				: kmath::wood_grain3(
					cur_pos,
					vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2], vm.sstack[b + 3],
					pat_seed);
			PatternSample pat = {
				.height = wg.y,
				.mask = wg.z,
				.cell_id = wg.x,
				.edge_dist = wg.w,
				.tilt = (wg.x - 0.5f) * 2.0f,
				.local_u = kmath::fract_f(cur_pos.x),
				.local_v = kmath::fract_f(cur_pos.z),
			};
			store_pattern_result(vm, pat, ins.target, ins.aux & 7);

		case EVAL_UNEVEN_BRICKS:
			if (vm.sp < 8) return;
			vm.sp -= 8;
			int b = vm.sp;
			uint pat_seed = seed + safe_seed_off(vm.sstack[b + 7]) + (uint)(ins.aux >> 3);
			PatternSample pat = eff_tile
				? uneven_bricks_tile(
					cur_pos,
					vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2], vm.sstack[b + 3],
					vm.sstack[b + 4], vm.sstack[b + 5], vm.sstack[b + 6],
					pat_seed)
				: uneven_bricks3(
					cur_pos, ctx.normal,
					vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2], vm.sstack[b + 3],
					vm.sstack[b + 4], vm.sstack[b + 5], vm.sstack[b + 6],
					pat_seed);
			store_pattern_result(vm, pat, ins.target, ins.aux & 7);

		case EVAL_WEAVE_GRID:
			if (vm.sp < 6) return;
			vm.sp -= 6;
			int b = vm.sp;
			uint pat_seed = seed + safe_seed_off(vm.sstack[b + 5]) + (uint)(ins.aux >> 3);
			int stitch = safe_round_i(vm.sstack[b + 2], 1, 4);
			PatternSample pat = eff_tile
				? weave_grid_tile(
					cur_pos,
					vm.sstack[b + 0], vm.sstack[b + 1], stitch,
					vm.sstack[b + 3], vm.sstack[b + 4],
					pat_seed)
				: weave_grid3(
					cur_pos, ctx.normal,
					vm.sstack[b + 0], vm.sstack[b + 1], stitch,
					vm.sstack[b + 3], vm.sstack[b + 4],
					pat_seed);
			store_pattern_result(vm, pat, ins.target, ins.aux & 7);

		case EVAL_TILER:
			if (vm.sp < 10) return;
			vm.sp -= 10;
			int b = vm.sp;
			uint pat_seed = seed + safe_seed_off(vm.sstack[b + 9]) + (uint)(ins.aux >> 7);
			StampShape shape = StampShape::from_ordinal(math::clamp((ins.aux >> 3) & 15, 0, (int)StampShape::len - 1));
			PatternSample pat = eff_tile
				? tiler_tile(
					cur_pos, shape,
					vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2], vm.sstack[b + 3],
					vm.sstack[b + 4], vm.sstack[b + 5], vm.sstack[b + 6], vm.sstack[b + 7],
					vm.sstack[b + 8], pat_seed)
				: tiler3(
					cur_pos, ctx.normal, shape,
					vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2], vm.sstack[b + 3],
					vm.sstack[b + 4], vm.sstack[b + 5], vm.sstack[b + 6], vm.sstack[b + 7],
					vm.sstack[b + 8], pat_seed);
			store_pattern_result(vm, pat, ins.target, ins.aux & 7);

		case EVAL_SPLATTER:
			if (vm.sp < 10) return;
			vm.sp -= 10;
			int b = vm.sp;
			uint pat_seed = seed + safe_seed_off(vm.sstack[b + 9]) + (uint)(ins.aux >> 7);
			StampShape shape = StampShape::from_ordinal(math::clamp((ins.aux >> 3) & 15, 0, (int)StampShape::len - 1));
			int layers = safe_round_i(vm.sstack[b + 1], 1, 8);
			PatternSample pat = eff_tile
				? splatter_tile(
					cur_pos, shape,
					vm.sstack[b + 0], layers, vm.sstack[b + 2], vm.sstack[b + 3],
					vm.sstack[b + 4], vm.sstack[b + 5], vm.sstack[b + 6], vm.sstack[b + 7],
					vm.sstack[b + 8], pat_seed)
				: splatter3(
					cur_pos, ctx.normal, shape,
					vm.sstack[b + 0], layers, vm.sstack[b + 2], vm.sstack[b + 3],
					vm.sstack[b + 4], vm.sstack[b + 5], vm.sstack[b + 6], vm.sstack[b + 7],
					vm.sstack[b + 8], pat_seed);
			store_pattern_result(vm, pat, ins.target, ins.aux & 7);

		case EVAL_SCATTER:
			TexScatterDesc[] scatters = prog.scatters.array_view();
			if (ins.target < 0 || (sz)ins.target >= scatters.len) return;
			PatternSample pat = exec_scatter_desc(prog, &scatters[ins.target], ctx, vm, eff_tile);
			if (ins.aux >= 0 && ins.aux < (int)TEX_VM_PREG_CAP)
			{
				vm.pregs[ins.aux] = pat;
			}
			else if (ins.aux < 0 && vm.sp < (int)TEX_VM_STACK_CAP)
			{
				vm.sstack[vm.sp++] = pattern_field_value(&pat, -(ins.aux + 1));
			}

		default:
			return;
	}
}

fn void exec_noise_op(
	TexExprOp ins,
	Vec3f cur_pos,
	uint seed,
	TexVmState* vm,
	bool eff_tile) @local
{
	switch (ins.op)
	{
		case NOISE_PERLIN:
			if (vm.sp < 2) return;
			vm.sp--;
			uint s = seed + safe_seed_off(vm.sstack[vm.sp]) + (uint)ins.aux;
			float sc = vm.sstack[vm.sp - 1];
			vm.sstack[vm.sp - 1] = eff_tile
				? kmath::perlin3_01_tile(cur_pos, sc, s)
				: kmath::perlin3_01(cur_pos * sc, s);

		case NOISE_FBM:
			if (vm.sp < 3) return;
			vm.sp -= 2;
			uint s = seed + safe_seed_off(vm.sstack[vm.sp + 1]) + (uint)ins.aux;
			float sc = vm.sstack[vm.sp - 1];
			int oct = safe_round_i(vm.sstack[vm.sp], 1, 8);
			vm.sstack[vm.sp - 1] = eff_tile
				? kmath::fbm3_tile(cur_pos, sc, oct, s)
				: kmath::fbm3(cur_pos * sc, oct, s);

		case NOISE_RIDGED:
			if (vm.sp < 3) return;
			vm.sp -= 2;
			uint s = seed + safe_seed_off(vm.sstack[vm.sp + 1]) + (uint)ins.aux;
			float sc = vm.sstack[vm.sp - 1];
			int oct = safe_round_i(vm.sstack[vm.sp], 1, 8);
			vm.sstack[vm.sp - 1] = eff_tile
				? kmath::ridged3_tile(cur_pos, sc, oct, s)
				: kmath::ridged3(cur_pos * sc, oct, s);

		case NOISE_WARPED:
			if (vm.sp < 3) return;
			vm.sp -= 2;
			uint s = seed + safe_seed_off(vm.sstack[vm.sp + 1]) + (uint)ins.aux;
			float sc = vm.sstack[vm.sp - 1];
			float w = vm.sstack[vm.sp];
			vm.sstack[vm.sp - 1] = eff_tile
				? kmath::warped_fbm3_tile(cur_pos, sc, w, s)
				: kmath::warped_fbm3(cur_pos * sc, w, 4, s);

		case NOISE_WORLEY:
			if (vm.sp < 2) return;
			vm.sp--;
			uint s = seed + safe_seed_off(vm.sstack[vm.sp]) + (uint)ins.aux;
			float sc = vm.sstack[vm.sp - 1];
			vm.sstack[vm.sp - 1] = eff_tile
				? kmath::worley3_tile(cur_pos, sc, s).x
				: kmath::worley3(cur_pos * sc, s).x;

		case NOISE_WORLEY_EDGE:
			if (vm.sp < 2) return;
			vm.sp--;
			uint s = seed + safe_seed_off(vm.sstack[vm.sp]) + (uint)ins.aux;
			float sc = vm.sstack[vm.sp - 1];
			vm.sstack[vm.sp - 1] = eff_tile
				? kmath::worley_edge3_tile(cur_pos, sc, s)
				: kmath::worley_edge3(cur_pos * sc, s);

		case NOISE_BRUSHED:
			if (vm.sp < 4) return;
			vm.sp -= 3;
			int b = vm.sp - 1;
			uint s = seed + safe_seed_off(vm.sstack[b + 3]) + (uint)ins.aux;
			Vec3f sc = { vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2] };
			vm.sstack[b] = eff_tile
				? kmath::brushed3_tile(cur_pos, sc, s)
				: kmath::brushed3(cur_pos, sc, s);

		case NOISE_SCRATCHES:
			if (vm.sp < 8) return;
			vm.sp -= 7;
			int b = vm.sp - 1;
			int layers = safe_round_i(vm.sstack[b + 1], 1, 6);
			uint s = seed + safe_seed_off(vm.sstack[b + 7]) + (uint)ins.aux;
			vm.sstack[b] = eff_tile
				? kmath::scratches3_tile_ex(
					cur_pos, vm.sstack[b + 0], layers, vm.sstack[b + 2], vm.sstack[b + 3],
					vm.sstack[b + 4], vm.sstack[b + 5], vm.sstack[b + 6], s)
				: kmath::scratches3_ex(
					cur_pos, vm.sstack[b + 0], layers, vm.sstack[b + 2], vm.sstack[b + 3],
					vm.sstack[b + 4], vm.sstack[b + 5], vm.sstack[b + 6], s);

		case NOISE_FIBERS:
			if (vm.sp < 7) return;
			vm.sp -= 6;
			int b = vm.sp - 1;
			uint s = seed + safe_seed_off(vm.sstack[b + 6]) + (uint)ins.aux;
			vm.sstack[b] = eff_tile
				? kmath::fibers3_tile(
					cur_pos, vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2],
					vm.sstack[b + 3], vm.sstack[b + 4], vm.sstack[b + 5], s)
				: kmath::fibers3(
					cur_pos, vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2],
					vm.sstack[b + 3], vm.sstack[b + 4], vm.sstack[b + 5], s);

		case NOISE_DRIPS:
			if (vm.sp < 3) return;
			vm.sp -= 2;
			uint s = seed + safe_seed_off(vm.sstack[vm.sp + 1]) + (uint)ins.aux;
			float sc = vm.sstack[vm.sp - 1];
			float len_v = vm.sstack[vm.sp];
			vm.sstack[vm.sp - 1] = eff_tile
				? kmath::drips3_tile(cur_pos, sc, len_v, s)
				: kmath::drips3(cur_pos, sc, len_v, s);

		case NOISE_CELL_ID:
			if (vm.sp < 2) return;
			vm.sp--;
			uint s = seed + safe_seed_off(vm.sstack[vm.sp]) + (uint)ins.aux;
			float sc = vm.sstack[vm.sp - 1];
			vm.sstack[vm.sp - 1] = eff_tile
				? kmath::worley_cell3_tile(cur_pos, sc, s).y
				: kmath::worley_cell3(cur_pos * sc, s).y;

		case NOISE_FBM_ANISO:
			if (vm.sp < 5) return;
			vm.sp -= 4;
			int b = vm.sp - 1;
			uint s = seed + safe_seed_off(vm.sstack[b + 4]) + (uint)ins.aux;
			Vec3f sc = { vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2] };
			int oct = safe_round_i(vm.sstack[b + 3], 1, 8);
			vm.sstack[b] = eff_tile
				? kmath::fbm_aniso3_tile(cur_pos, sc, oct, s)
				: kmath::fbm_aniso3(cur_pos, sc, oct, s);

		case NOISE_HAMMERED:
			if (vm.sp < 3) return;
			vm.sp -= 2;
			int b = vm.sp - 1;
			uint s = seed + safe_seed_off(vm.sstack[b + 2]) + (uint)ins.aux;
			vm.sstack[b] = eff_tile
				? kmath::hammered3_tile(cur_pos, vm.sstack[b + 0], vm.sstack[b + 1], s)
				: kmath::hammered3(cur_pos, vm.sstack[b + 0], vm.sstack[b + 1], s);

		case NOISE_MICRO_PITTING:
			if (vm.sp < 3) return;
			vm.sp -= 2;
			int b = vm.sp - 1;
			uint s = seed + safe_seed_off(vm.sstack[b + 2]) + (uint)ins.aux;
			vm.sstack[b] = eff_tile
				? kmath::micro_pitting3_tile(cur_pos, vm.sstack[b + 0], vm.sstack[b + 1], s)
				: kmath::micro_pitting3(cur_pos, vm.sstack[b + 0], vm.sstack[b + 1], s);

		case NOISE_GRUNGE:
			if (vm.sp < 2) return;
			vm.sp--;
			uint s = seed + safe_seed_off(vm.sstack[vm.sp]) + (uint)ins.aux;
			float sc = vm.sstack[vm.sp - 1];
			vm.sstack[vm.sp - 1] = eff_tile
				? kmath::grunge_stains3_tile(cur_pos, sc, s)
				: kmath::grunge_stains3(cur_pos, sc, s);

		default:
			return;
	}
}

fn void exec_code_slice(
	TexProgram* prog,
	TexExprOp[] code,
	sz start,
	sz len,
	EvalCtx* ctx,
	TexVmState* vm) @local
{
	Vec4f[] const_colors = prog.const_colors.array_view();
	GradientStop[] gradients = prog.gradients.array_view();
	CurvePoint[] curves = prog.curves.array_view();
	TexImage[] images = prog.images.array_view();
	TexWarpDesc[] warps = prog.warps.array_view();
	TexDecalDesc[] decals = prog.decals.array_view();
	TexSpatialPass[] passes = prog.spatial_passes.array_view();
	uint seed = prog.seed;
	bool eff_tile = ctx.tile_mode && !vm.local_coords;

	sz pc = start;
	sz end = start + len;

	while (pc < end)
	{
		TexExprOp ins = code[pc++];
		Vec3f cur_pos = vm.pos_stack[vm.pos_sp];

		switch (ins.op)
		{
			case PUSH_CONST:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ins.imm;
			case LOAD_X:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = cur_pos.x;
			case LOAD_Y:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = cur_pos.y;
			case LOAD_Z:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = cur_pos.z;
			case LOAD_BX:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.bbox.x;
			case LOAD_BY:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.bbox.y;
			case LOAD_BZ:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.bbox.z;
			case LOAD_NX:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.normal.x;
			case LOAD_NY:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.normal.y;
			case LOAD_NZ:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.normal.z;
			case LOAD_BENT_NX:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.bent_normal.x;
			case LOAD_BENT_NY:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.bent_normal.y;
			case LOAD_BENT_NZ:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.bent_normal.z;
			case LOAD_AO:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.ao;
			case LOAD_CONTACT_AO:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.contact_ao;
			case LOAD_THICKNESS:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.thickness;
			case LOAD_SEAM_DIST:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.seam_dist;
			case LOAD_SEAM_DOT:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.seam_dot;
			case LOAD_GROUND_DIST:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.ground_dist;
			case LOAD_SKY_EXPOSURE:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.sky_exposure;
			case LOAD_EDGE_WEAR:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.edge_wear;
			case LOAD_CAVITY:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.cavity;
			case LOAD_CURVATURE:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.curvature;
			case LOAD_U:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.u;
			case LOAD_V:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.v;
			case LOAD_TIME:
				if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = ctx.time;

			case LOAD_SREG:
				if (vm.sp < (int)TEX_VM_STACK_CAP && ins.target >= 0 && ins.target < (int)TEX_VM_SREG_CAP)
				{
					vm.sstack[vm.sp++] = vm.sregs[ins.target];
				}
			case STORE_SREG:
				if (vm.sp >= 1)
				{
					float v = vm.sstack[--vm.sp];
					if (ins.target >= 0 && ins.target < (int)TEX_VM_SREG_CAP)
					{
						vm.sregs[ins.target] = math::is_finite(v) ? v : 0.0f;
					}
				}
			case LOAD_CREG:
				if (vm.csp < (int)TEX_VM_CSTACK_CAP && ins.target >= 0 && ins.target < (int)TEX_VM_CREG_CAP)
				{
					vm.cstack[vm.csp++] = vm.cregs[ins.target];
				}
			case STORE_CREG:
				if (vm.csp >= 1)
				{
					Vec4f c = vm.cstack[--vm.csp];
					if (ins.target >= 0 && ins.target < (int)TEX_VM_CREG_CAP)
					{
						vm.cregs[ins.target] = c;
					}
				}

			case EVAL_TILE_GRID:
			case EVAL_VORONOI:
			case EVAL_PLANKS:
			case EVAL_CRACKS:
			case EVAL_WOOD_GRAIN:
			case EVAL_UNEVEN_BRICKS:
			case EVAL_WEAVE_GRID:
			case EVAL_TILER:
			case EVAL_SPLATTER:
			case EVAL_SCATTER:
				exec_pattern_op(prog, ins, cur_pos, seed, ctx, vm, eff_tile);

			case LOAD_PAT_FIELD:
				if (vm.sp < (int)TEX_VM_STACK_CAP && ins.target >= 0 && ins.target < (int)TEX_VM_PREG_CAP)
				{
					vm.sstack[vm.sp++] = pattern_field_value(&vm.pregs[ins.target], ins.aux);
				}

			case ADD:
				if (vm.sp >= 2) { vm.sp--; vm.sstack[vm.sp - 1] += vm.sstack[vm.sp]; }
			case SUB:
				if (vm.sp >= 2) { vm.sp--; vm.sstack[vm.sp - 1] -= vm.sstack[vm.sp]; }
			case MUL:
				if (vm.sp >= 2) { vm.sp--; vm.sstack[vm.sp - 1] *= vm.sstack[vm.sp]; }
			case DIV:
				if (vm.sp >= 2)
				{
					vm.sp--;
					float d = vm.sstack[vm.sp];
					vm.sstack[vm.sp - 1] = math::abs(d) > 1e-12f ? vm.sstack[vm.sp - 1] / d : 0.0f;
				}
			case MOD:
				if (vm.sp >= 2)
				{
					vm.sp--;
					float d = vm.sstack[vm.sp];
					float a = vm.sstack[vm.sp - 1];
					vm.sstack[vm.sp - 1] = math::abs(d) > 1e-12f ? a - math::floor(a / d) * d : 0.0f;
				}
			case NEG:
				if (vm.sp >= 1) vm.sstack[vm.sp - 1] = -vm.sstack[vm.sp - 1];
			case NOT:
				if (vm.sp >= 1) vm.sstack[vm.sp - 1] = vm.sstack[vm.sp - 1] == 0.0f ? 1.0f : 0.0f;
			case BOOLIFY:
				if (vm.sp >= 1) vm.sstack[vm.sp - 1] = vm.sstack[vm.sp - 1] != 0.0f ? 1.0f : 0.0f;
			case EQ:
				if (vm.sp >= 2) { vm.sp--; vm.sstack[vm.sp - 1] = vm.sstack[vm.sp - 1] == vm.sstack[vm.sp] ? 1.0f : 0.0f; }
			case NE:
				if (vm.sp >= 2) { vm.sp--; vm.sstack[vm.sp - 1] = vm.sstack[vm.sp - 1] != vm.sstack[vm.sp] ? 1.0f : 0.0f; }
			case LT:
				if (vm.sp >= 2) { vm.sp--; vm.sstack[vm.sp - 1] = vm.sstack[vm.sp - 1] < vm.sstack[vm.sp] ? 1.0f : 0.0f; }
			case LE:
				if (vm.sp >= 2) { vm.sp--; vm.sstack[vm.sp - 1] = vm.sstack[vm.sp - 1] <= vm.sstack[vm.sp] ? 1.0f : 0.0f; }
			case GT:
				if (vm.sp >= 2) { vm.sp--; vm.sstack[vm.sp - 1] = vm.sstack[vm.sp - 1] > vm.sstack[vm.sp] ? 1.0f : 0.0f; }
			case GE:
				if (vm.sp >= 2) { vm.sp--; vm.sstack[vm.sp - 1] = vm.sstack[vm.sp - 1] >= vm.sstack[vm.sp] ? 1.0f : 0.0f; }
			case JUMP_IF_FALSE:
				if (vm.sp >= 1)
				{
					vm.sp--;
					if (vm.sstack[vm.sp] == 0.0f) pc = (sz)ins.target;
				}
			case JUMP_IF_TRUE:
				if (vm.sp >= 1)
				{
					vm.sp--;
					if (vm.sstack[vm.sp] != 0.0f) pc = (sz)ins.target;
				}
			case JUMP:
				pc = (sz)ins.target;

			case FN_SIN:
				if (vm.sp >= 1) vm.sstack[vm.sp - 1] = math::sin(vm.sstack[vm.sp - 1]);
			case FN_COS:
				if (vm.sp >= 1) vm.sstack[vm.sp - 1] = math::cos(vm.sstack[vm.sp - 1]);
			case FN_ABS:
				if (vm.sp >= 1) vm.sstack[vm.sp - 1] = math::abs(vm.sstack[vm.sp - 1]);
			case FN_SQRT:
				if (vm.sp >= 1) vm.sstack[vm.sp - 1] = math::sqrt(math::max(0.0f, vm.sstack[vm.sp - 1]));
			case FN_FLOOR:
				if (vm.sp >= 1) vm.sstack[vm.sp - 1] = math::floor(vm.sstack[vm.sp - 1]);
			case FN_CEIL:
				if (vm.sp >= 1) vm.sstack[vm.sp - 1] = math::ceil(vm.sstack[vm.sp - 1]);
			case FN_FRACT:
				if (vm.sp >= 1) vm.sstack[vm.sp - 1] = kmath::fract_f(vm.sstack[vm.sp - 1]);
			case FN_POW:
				if (vm.sp >= 2)
				{
					vm.sp--;
					float a = vm.sstack[vm.sp - 1];
					float b = vm.sstack[vm.sp];
					if (b == 0.0f)
					{
						vm.sstack[vm.sp - 1] = 1.0f;
					}
					else if ((a < 0.0f && b != math::floor(b)) || (a == 0.0f && b < 0.0f))
					{
						vm.sstack[vm.sp - 1] = 0.0f;
					}
					else
					{
						vm.sstack[vm.sp - 1] = math::pow(a, b);
					}
				}
			case FN_MIN:
				if (vm.sp >= 2) { vm.sp--; vm.sstack[vm.sp - 1] = math::min(vm.sstack[vm.sp - 1], vm.sstack[vm.sp]); }
			case FN_MAX:
				if (vm.sp >= 2) { vm.sp--; vm.sstack[vm.sp - 1] = math::max(vm.sstack[vm.sp - 1], vm.sstack[vm.sp]); }
			case FN_STEP:
				if (vm.sp >= 2) { vm.sp--; vm.sstack[vm.sp - 1] = kmath::step_f(vm.sstack[vm.sp - 1], vm.sstack[vm.sp]); }
			case FN_CLAMP:
				if (vm.sp >= 3)
				{
					vm.sp -= 2;
					float lo = vm.sstack[vm.sp];
					float hi = vm.sstack[vm.sp + 1];
					if (lo > hi) { float tmp = lo; lo = hi; hi = tmp; }
					vm.sstack[vm.sp - 1] = math::clamp(vm.sstack[vm.sp - 1], lo, hi);
				}
			case FN_LERP:
				if (vm.sp >= 3)
				{
					vm.sp -= 2;
					vm.sstack[vm.sp - 1] = kmath::lerp_f(vm.sstack[vm.sp - 1], vm.sstack[vm.sp], vm.sstack[vm.sp + 1]);
				}
			case FN_SMOOTHSTEP:
				if (vm.sp >= 3)
				{
					vm.sp -= 2;
					vm.sstack[vm.sp - 1] = kmath::smoothstep_f(vm.sstack[vm.sp - 1], vm.sstack[vm.sp], vm.sstack[vm.sp + 1]);
				}

			case FN_INVERT:
				if (vm.sp >= 1) vm.sstack[vm.sp - 1] = 1.0f - math::clamp(vm.sstack[vm.sp - 1], 0.0f, 1.0f);
			case FN_LEVELS:
				if (vm.sp >= 6)
				{
					vm.sp -= 5;
					int b = vm.sp - 1;
					vm.sstack[b] = levels_f(
						vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2],
						vm.sstack[b + 3], vm.sstack[b + 4], vm.sstack[b + 5]);
				}
			case FN_HIST_SCAN:
				if (vm.sp >= 3)
				{
					vm.sp -= 2;
					int b = vm.sp - 1;
					vm.sstack[b] = hist_scan_f(vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2]);
				}
			case FN_HIST_RANGE:
				if (vm.sp >= 3)
				{
					vm.sp -= 2;
					int b = vm.sp - 1;
					vm.sstack[b] = hist_range_f(vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2]);
				}
			case FN_CURVE:
				if (vm.sp >= 1 && ins.target >= 0 && ins.aux > 0 && (sz)ins.target + (sz)ins.aux <= curves.len)
				{
					vm.sstack[vm.sp - 1] = curve_remap_f(vm.sstack[vm.sp - 1], curves[ins.target : ins.aux]);
				}
			case FN_BLEND_SCALAR:
				if (vm.sp >= 3)
				{
					vm.sp -= 2;
					int b = vm.sp - 1;
					float base_v = vm.sstack[b + 0];
					float top_v = vm.sstack[b + 1];
					float op = math::clamp(vm.sstack[b + 2], 0.0f, 1.0f);
					TexBlendMode mode = TexBlendMode::from_ordinal(math::clamp(ins.target, 0, (int)TexBlendMode::len - 1));
					vm.sstack[b] = kmath::lerp_f(base_v, blend_scalar(mode, base_v, top_v), op);
				}

			case NOISE_PERLIN:
			case NOISE_FBM:
			case NOISE_RIDGED:
			case NOISE_WARPED:
			case NOISE_WORLEY:
			case NOISE_WORLEY_EDGE:
			case NOISE_BRUSHED:
			case NOISE_SCRATCHES:
			case NOISE_FIBERS:
			case NOISE_DRIPS:
			case NOISE_CELL_ID:
			case NOISE_FBM_ANISO:
			case NOISE_HAMMERED:
			case NOISE_MICRO_PITTING:
			case NOISE_GRUNGE:
				exec_noise_op(ins, cur_pos, seed, vm, eff_tile);

			case SD_CIRCLE:
				if (vm.sp >= 3)
				{
					vm.sp -= 2;
					int b = vm.sp - 1;
					vm.sstack[b] = sd2d_circle(sdf2d_coord(cur_pos, vm.local_coords), vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2]);
				}
			case SD_BOX:
				if (vm.sp >= 5)
				{
					vm.sp -= 4;
					int b = vm.sp - 1;
					vm.sstack[b] = sd2d_box(
						sdf2d_coord(cur_pos, vm.local_coords),
						vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2],
						vm.sstack[b + 3], vm.sstack[b + 4]);
				}
			case SD_POLYGON:
				if (vm.sp >= 6)
				{
					vm.sp -= 5;
					int b = vm.sp - 1;
					int sides = safe_round_i(vm.sstack[b + 0], 3, 16);
					vm.sstack[b] = sd2d_polygon(
						sdf2d_coord(cur_pos, vm.local_coords),
						sides, vm.sstack[b + 1], vm.sstack[b + 2], vm.sstack[b + 3],
						vm.sstack[b + 4], vm.sstack[b + 5]);
				}
			case SD_CAPSULE:
				if (vm.sp >= 5)
				{
					vm.sp -= 4;
					int b = vm.sp - 1;
					vm.sstack[b] = sd2d_capsule(
						sdf2d_coord(cur_pos, vm.local_coords),
						vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2],
						vm.sstack[b + 3], vm.sstack[b + 4]);
				}
			case SD_RING:
				if (vm.sp >= 4)
				{
					vm.sp -= 3;
					int b = vm.sp - 1;
					vm.sstack[b] = sd2d_ring(
						sdf2d_coord(cur_pos, vm.local_coords),
						vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2], vm.sstack[b + 3]);
				}
			case SD_CROSS:
				if (vm.sp >= 5)
				{
					vm.sp -= 4;
					int b = vm.sp - 1;
					vm.sstack[b] = sd2d_cross(
						sdf2d_coord(cur_pos, vm.local_coords),
						vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2],
						vm.sstack[b + 3], vm.sstack[b + 4]);
				}
			case SD_UNION:
				if (vm.sp >= 2) { vm.sp--; vm.sstack[vm.sp - 1] = sd2d_union(vm.sstack[vm.sp - 1], vm.sstack[vm.sp]); }
			case SD_SUB:
				if (vm.sp >= 2) { vm.sp--; vm.sstack[vm.sp - 1] = sd2d_sub(vm.sstack[vm.sp - 1], vm.sstack[vm.sp]); }
			case SD_INTERSECT:
				if (vm.sp >= 2) { vm.sp--; vm.sstack[vm.sp - 1] = sd2d_intersect(vm.sstack[vm.sp - 1], vm.sstack[vm.sp]); }
			case SD_SMIN:
				if (vm.sp >= 3)
				{
					vm.sp -= 2;
					int b = vm.sp - 1;
					vm.sstack[b] = sd2d_smin(vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2]);
				}
			case SD_SMAX:
				if (vm.sp >= 3)
				{
					vm.sp -= 2;
					int b = vm.sp - 1;
					vm.sstack[b] = sd2d_smax(vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2]);
				}
			case SD_ANNULAR:
				if (vm.sp >= 2) { vm.sp--; vm.sstack[vm.sp - 1] = sd2d_annular(vm.sstack[vm.sp - 1], vm.sstack[vm.sp]); }
			case SD_SHOW:
				if (vm.sp >= 2) { vm.sp--; vm.sstack[vm.sp - 1] = sd2d_show(vm.sstack[vm.sp - 1], vm.sstack[vm.sp]); }
			case MASK_ELLIPSOID:
				if (vm.sp >= 11)
				{
					vm.sp -= 10;
					int b = vm.sp - 1;
					Vec3f center = { vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2] };
					Vec3f radii = { vm.sstack[b + 3], vm.sstack[b + 4], vm.sstack[b + 5] };
					Vec3f rot_deg = { vm.sstack[b + 6], vm.sstack[b + 7], vm.sstack[b + 8] };
					float soft = vm.sstack[b + 9];
					bool mirror_x = vm.sstack[b + 10] != 0.0f;
					vm.sstack[b] = eval_mask_ellipsoid(cur_pos, center, radii, rot_deg, soft, mirror_x);
				}
			case MASK_CAPSULE:
				if (vm.sp >= 9)
				{
					vm.sp -= 8;
					int b = vm.sp - 1;
					Vec3f a = { vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2] };
					Vec3f b_pt = { vm.sstack[b + 3], vm.sstack[b + 4], vm.sstack[b + 5] };
					float r = vm.sstack[b + 6];
					float soft = vm.sstack[b + 7];
					bool mirror_x = vm.sstack[b + 8] != 0.0f;
					vm.sstack[b] = eval_mask_capsule(cur_pos, a, b_pt, r, soft, mirror_x);
				}

			case PUSH_COLOR:
				if (vm.csp < (int)TEX_VM_CSTACK_CAP && ins.target >= 0 && (sz)ins.target < const_colors.len)
				{
					vm.cstack[vm.csp++] = const_colors[ins.target];
				}
			case PACK_RGB:
				if (vm.sp >= 3 && vm.csp < (int)TEX_VM_CSTACK_CAP)
				{
					vm.sp -= 3;
					int b = vm.sp;
					vm.cstack[vm.csp++] = {
						math::clamp(vm.sstack[b + 0], 0.0f, 1.0f),
						math::clamp(vm.sstack[b + 1], 0.0f, 1.0f),
						math::clamp(vm.sstack[b + 2], 0.0f, 1.0f),
						1.0f,
					};
				}
			case PACK_RGBA:
				if (vm.sp >= 4 && vm.csp < (int)TEX_VM_CSTACK_CAP)
				{
					vm.sp -= 4;
					int b = vm.sp;
					vm.cstack[vm.csp++] = {
						math::clamp(vm.sstack[b + 0], 0.0f, 1.0f),
						math::clamp(vm.sstack[b + 1], 0.0f, 1.0f),
						math::clamp(vm.sstack[b + 2], 0.0f, 1.0f),
						math::clamp(vm.sstack[b + 3], 0.0f, 1.0f),
					};
				}
			case UNPACK_COLOR_COMP:
				if (vm.csp >= 1 && vm.sp < (int)TEX_VM_STACK_CAP)
				{
					Vec4f c = vm.cstack[--vm.csp];
					switch (ins.aux)
					{
						case 0: vm.sstack[vm.sp++] = c.x;
						case 1: vm.sstack[vm.sp++] = c.y;
						case 2: vm.sstack[vm.sp++] = c.z;
						case 3: vm.sstack[vm.sp++] = c.w;
						default: vm.sstack[vm.sp++] = c.x * 0.2126f + c.y * 0.7152f + c.z * 0.0722f;
					}
				}
			case GRADIENT_MAP:
				if (vm.sp >= 1 && vm.csp < (int)TEX_VM_CSTACK_CAP)
				{
					float t = vm.sstack[--vm.sp];
					if (ins.target >= 0 && ins.aux > 0 && (sz)ins.target + (sz)ins.aux <= gradients.len)
					{
						vm.cstack[vm.csp++] = eval_gradient(t, gradients[ins.target : ins.aux]);
					}
					else
					{
						vm.cstack[vm.csp++] = { 0, 0, 0, 1 };
					}
				}
			case APPLY_HSL:
				if (vm.sp >= 3 && vm.csp >= 1)
				{
					vm.sp -= 3;
					int b = vm.sp;
					Vec4f c = vm.cstack[vm.csp - 1];
					Vec3f adj = apply_hsl({ c.x, c.y, c.z }, vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2]);
					vm.cstack[vm.csp - 1] = { adj.x, adj.y, adj.z, c.w };
				}
			case BLEND_COLOR:
				if (vm.sp >= 1 && vm.csp >= 2)
				{
					float op = math::clamp(vm.sstack[--vm.sp], 0.0f, 1.0f);
					Vec4f top = vm.cstack[--vm.csp];
					Vec4f base = vm.cstack[vm.csp - 1];
					TexBlendMode mode = TexBlendMode::from_ordinal(math::clamp(ins.target, 0, (int)TexBlendMode::len - 1));
					Vec3f base_rgb = { base.x, base.y, base.z };
					Vec3f top_rgb = { top.x, top.y, top.z };
					Vec3f res = base_rgb.lerp(blend_rgb(mode, base_rgb, top_rgb), op);
					vm.cstack[vm.csp - 1] = { res.x, res.y, res.z, base.w };
				}
			case LERP_COLOR:
				if (vm.sp >= 1 && vm.csp >= 2)
				{
					float t = math::clamp(vm.sstack[--vm.sp], 0.0f, 1.0f);
					Vec4f b = vm.cstack[--vm.csp];
					Vec4f a = vm.cstack[vm.csp - 1];
					vm.cstack[vm.csp - 1] = a + (b - a) * t;
				}

			case SAMPLE_IMAGE_COLOR:
				if (vm.sp >= 1 && vm.csp < (int)TEX_VM_CSTACK_CAP)
				{
					float sc = vm.sstack[--vm.sp];
					if (ins.target >= 0 && (sz)ins.target < images.len)
					{
						int mode = ins.aux & 1;
						Vec4f c = sample_tex_image(&images[ins.target], cur_pos, ctx.normal, ctx.u, ctx.v, sc, mode);
						if ((ins.aux & 2) != 0) c.y = 1.0f - c.y;
						vm.cstack[vm.csp++] = c;
					}
					else
					{
						vm.cstack[vm.csp++] = { 1, 1, 1, 1 };
					}
				}
			case SAMPLE_IMAGE_GRAY:
				if (vm.sp >= 1)
				{
					float sc = vm.sstack[vm.sp - 1];
					if (ins.target >= 0 && (sz)ins.target < images.len)
					{
						int mode = ins.aux >> 3;
						int chan = ins.aux & 7;
						Vec4f c = sample_tex_image(&images[ins.target], cur_pos, ctx.normal, ctx.u, ctx.v, sc, mode);
						vm.sstack[vm.sp - 1] = extract_color_channel(c, chan);
					}
					else
					{
						vm.sstack[vm.sp - 1] = 1.0f;
					}
				}

			case EVAL_WARP:
				if (ins.target >= 0 && (sz)ins.target < warps.len)
				{
					exec_warp_desc(prog, &warps[ins.target], ctx, vm);
				}

			case EVAL_DECAL:
				if (ins.target >= 0 && (sz)ins.target < decals.len)
				{
					TexDecalDesc* dd = &decals[ins.target];
					if (dd.kind == DECAL_SCALAR)
					{
						if (vm.sp < (int)TEX_VM_STACK_CAP)
						{
							vm.sstack[vm.sp++] = eval_decal_scalar(prog, dd, ctx, vm);
						}
					}
					else
					{
						if (vm.csp < (int)TEX_VM_CSTACK_CAP)
						{
							vm.cstack[vm.csp++] = eval_decal_color(prog, dd, ctx, vm);
						}
					}
				}

			case READ_BUF:
				if (vm.sp < (int)TEX_VM_STACK_CAP)
				{
					float val = 0.0f;
					if (ins.target >= 0
						&& (sz)ins.target < ctx.spatial_bufs.len
						&& ctx.texel_idx < ctx.spatial_bufs[ins.target].len
						&& vm.pos_sp == 0)
					{
						val = ctx.spatial_bufs[ins.target][ctx.texel_idx];
					}
					else if (vm.pos_sp > 0
						&& eff_tile
						&& ctx.buf_width > 0
						&& ctx.buf_height > 0
						&& ins.target >= 0
						&& (sz)ins.target < ctx.spatial_bufs.len
						&& ctx.spatial_bufs[ins.target].len >= (sz)ctx.buf_width * (sz)ctx.buf_height)
					{
						float su = cur_pos.x;
						float sv = cur_pos.z;
						if ((ctx.u > 0.0f || ctx.v > 0.0f) && (ctx.u != ctx.pos.x || ctx.v != ctx.pos.z))
						{
							su = ctx.u + (cur_pos.x - ctx.pos.x);
							sv = ctx.v + (cur_pos.z - ctx.pos.z);
						}
						val = sample_spatial_buf_bilinear(
							ctx.spatial_bufs[ins.target], ctx.buf_width, ctx.buf_height, su, sv);
					}
					else if (ins.target >= 0 && (sz)ins.target < passes.len)
					{
						val = eval_spatial_fallback(prog, &passes[ins.target], ctx, vm);
					}
					vm.sstack[vm.sp++] = math::is_finite(val) ? val : 0.0f;
				}
		}
	}
}

fn float eval_scalar_ref(TexProgram* prog, TexExprRef ref, EvalCtx* ctx, TexVmState* vm, float def_val) @private
{
	if (!ref.valid) return def_val;
	if (ref.is_const) return ref.const_val;
	int base_sp = vm.sp;
	int base_csp = vm.csp;
	exec_code_slice(prog, prog.code.array_view(), (sz)ref.start, (sz)ref.len, ctx, vm);
	float result = vm.sp > base_sp ? vm.sstack[vm.sp - 1] : def_val;
	vm.sp = base_sp;
	vm.csp = base_csp;
	return math::is_finite(result) ? result : def_val;
}

fn Vec4f eval_color_ref(TexProgram* prog, TexExprRef ref, EvalCtx* ctx, TexVmState* vm, Vec4f def_val) @local
{
	if (!ref.valid) return def_val;
	int base_sp = vm.sp;
	int base_csp = vm.csp;
	exec_code_slice(prog, prog.code.array_view(), (sz)ref.start, (sz)ref.len, ctx, vm);
	Vec4f result = vm.csp > base_csp ? vm.cstack[vm.csp - 1] : def_val;
	vm.sp = base_sp;
	vm.csp = base_csp;
	return {
		math::is_finite(result.x) ? math::clamp(result.x, 0.0f, 1.0f) : def_val.x,
		math::is_finite(result.y) ? math::clamp(result.y, 0.0f, 1.0f) : def_val.y,
		math::is_finite(result.z) ? math::clamp(result.z, 0.0f, 1.0f) : def_val.z,
		math::is_finite(result.w) ? math::clamp(result.w, 0.0f, 1.0f) : def_val.w,
	};
}

fn Vec4f eval_color_val(TexProgram* prog, TexColorVal* cv, EvalCtx* ctx, TexVmState* vm, Vec4f def_val) @private @inline
{
	if (!cv.valid) return def_val;
	if (!cv.is_dynamic) return cv.const_color;
	Vec4f c = eval_color_ref(prog, cv.expr, ctx, vm, def_val);
	if (!cv.has_alpha) c.w = 1.0f;
	return c;
}

fn float eval_const_scalar_ops(TexProgram* prog, TexExprOp[] ops) @private
{
	TexVmState vm;
	EvalCtx dummy;
	exec_code_slice(prog, ops, 0, ops.len, &dummy, &vm);
	float result = vm.sp > 0 ? vm.sstack[vm.sp - 1] : 0.0f;
	return math::is_finite(result) ? result : 0.0f;
}

fn Vec4f eval_const_color_ops(TexProgram* prog, TexExprOp[] ops) @private
{
	TexVmState vm;
	EvalCtx dummy;
	exec_code_slice(prog, ops, 0, ops.len, &dummy, &vm);
	Vec4f c = vm.csp > 0 ? vm.cstack[vm.csp - 1] : (Vec4f){ 0, 0, 0, 1 };
	return {
		math::is_finite(c.x) ? math::clamp(c.x, 0.0f, 1.0f) : 0.0f,
		math::is_finite(c.y) ? math::clamp(c.y, 0.0f, 1.0f) : 0.0f,
		math::is_finite(c.z) ? math::clamp(c.z, 0.0f, 1.0f) : 0.0f,
		math::is_finite(c.w) ? math::clamp(c.w, 0.0f, 1.0f) : 1.0f,
	};
}

fn void run_setup_ops(TexProgram* prog, sz count, EvalCtx* ctx, TexVmState* vm) @private
{
	TexExprOp[] code = prog.code.array_view();
	TexExprRef[] setups = prog.setup_ops.array_view();
	sz limit = math::min(count, setups.len);
	for (sz i = 0; i < limit; i++)
	{
		TexExprRef sr = setups[i];
		if (!sr.valid || sr.len == 0) continue;
		vm.sp = 0;
		vm.csp = 0;
		exec_code_slice(prog, code, (sz)sr.start, (sz)sr.len, ctx, vm);
	}
	vm.sp = 0;
	vm.csp = 0;
}

fn void blend_emissive_hdr(PbrSample* s, Vec3f col, float strength, float mask) @local @inline
{
	Vec3f old_hdr = s.emissive * s.emissive_strength;
	Vec3f new_hdr = clamp_rgb(col) * math::max(0.0f, strength);
	Vec3f hdr = old_hdr.lerp(new_hdr, mask);
	float peak = math::max(hdr.x, math::max(hdr.y, hdr.z));
	if (peak <= 1e-6f)
	{
		s.emissive = { 0, 0, 0 };
		s.emissive_strength = 0.0f;
	}
	else if (peak > 1.0f)
	{
		s.emissive = hdr / peak;
		s.emissive_strength = peak;
	}
	else
	{
		s.emissive = hdr;
		s.emissive_strength = 1.0f;
	}
}

fn void blend_normal_map_onto(PbrSample* s, Vec3f tn, float w) @local @inline
{
	Vec3f bn = s.has_tangent_normal ? s.tangent_normal : (Vec3f){ 0.0f, 0.0f, 1.0f };
	s.tangent_normal = blend_tangent_normals(bn, tn, w);
	s.has_tangent_normal = true;
}

fn void ensure_specular_initialized(PbrSample* s) @local @inline
{
	if (!s.has_specular)
	{
		s.specular = 1.0f;
		s.specular_color = { 1.0f, 1.0f, 1.0f };
		s.has_specular = true;
	}
}

fn float eval_anisotropy_rad(TexProgram* prog, TexExprRef ref, EvalCtx* ctx, TexVmState* vm, float fallback) @local @inline
{
	float deg = eval_scalar_ref(prog, ref, ctx, vm, 0.0f);
	return math::is_finite(deg) ? (float)kmath::deg_to_rad((double)deg) : fallback;
}

fn float eval_nonneg_thickness(TexProgram* prog, TexExprRef ref, EvalCtx* ctx, TexVmState* vm, float fallback) @local @inline
{
	float th = eval_scalar_ref(prog, ref, ctx, vm, fallback);
	return math::is_finite(th) ? math::max(0.0f, th) : fallback;
}

fn void eval_base_pbr_stage(TexProgram* prog, TexLayer* layer, EvalCtx* ctx, TexVmState* vm, PbrSample* s) @local
{
	*s = default_pbr_sample();
	Vec4f base_c = eval_color_val(prog, &layer.color_a, ctx, vm, { 0.78f, 0.78f, 0.80f, 1.0f });
	s.albedo = clamp_rgb({ base_c.x, base_c.y, base_c.z });
	s.alpha = layer.alpha.valid
		? math::clamp(eval_scalar_ref(prog, layer.alpha, ctx, vm, 1.0f), 0.0f, 1.0f)
		: math::clamp(base_c.w, 0.0f, 1.0f);
	s.roughness = math::clamp(eval_scalar_ref(prog, layer.rough_a, ctx, vm, 0.55f), 0.02f, 1.0f);
	s.metallic = math::clamp(eval_scalar_ref(prog, layer.metal, ctx, vm, 0.0f), 0.0f, 1.0f);
	s.ao = math::clamp(eval_scalar_ref(prog, layer.ao, ctx, vm, 1.0f), 0.0f, 1.0f);
	s.height = eval_scalar_ref(prog, layer.height, ctx, vm, 0.0f) + eval_scalar_ref(prog, layer.bump, ctx, vm, 0.0f);
	s.detail_bump = eval_scalar_ref(prog, layer.detail_bump, ctx, vm, 0.0f);
	s.normal_strength = math::clamp(eval_scalar_ref(prog, layer.normal_strength, ctx, vm, 1.0f), 0.0f, 8.0f);
	if (layer.normal_map.valid)
	{
		Vec4f nc = eval_color_val(prog, &layer.normal_map, ctx, vm, { 0.5f, 0.5f, 1.0f, 1.0f });
		s.tangent_normal = decode_tangent_normal(nc, layer.normal_flip_y);
		s.has_tangent_normal = true;
	}
	s.emissive = { 0, 0, 0 };
	s.emissive_strength = 0.0f;
	if (layer.color_b.valid)
	{
		Vec4f ec = eval_color_val(prog, &layer.color_b, ctx, vm, { 0, 0, 0, 1 });
		float es = eval_scalar_ref(prog, layer.emissive_strength, ctx, vm, 1.0f);
		blend_emissive_hdr(s, { ec.x, ec.y, ec.z }, es, 1.0f);
	}
	if (layer.sheen_color.valid)
	{
		Vec4f sc = eval_color_val(prog, &layer.sheen_color, ctx, vm, { 0, 0, 0, 1 });
		s.sheen_color = clamp_rgb({ sc.x, sc.y, sc.z });
		s.sheen_roughness = math::clamp(eval_scalar_ref(prog, layer.sheen_rough, ctx, vm, 0.5f), 0.0f, 1.0f);
	}
	else if (layer.sheen_rough.valid)
	{
		s.sheen_roughness = math::clamp(eval_scalar_ref(prog, layer.sheen_rough, ctx, vm, 0.0f), 0.0f, 1.0f);
	}
	if (layer.clearcoat.valid)
	{
		s.clearcoat = math::clamp(eval_scalar_ref(prog, layer.clearcoat, ctx, vm, 0.0f), 0.0f, 1.0f);
		s.clearcoat_roughness = math::clamp(eval_scalar_ref(prog, layer.clearcoat_rough, ctx, vm, 0.08f), 0.0f, 1.0f);
	}
	else if (layer.clearcoat_rough.valid)
	{
		s.clearcoat_roughness = math::clamp(eval_scalar_ref(prog, layer.clearcoat_rough, ctx, vm, 0.0f), 0.0f, 1.0f);
	}
	if (layer.clearcoat_bump.valid)
	{
		s.clearcoat_bump = eval_scalar_ref(prog, layer.clearcoat_bump, ctx, vm, 0.0f);
	}
	if (layer.anisotropy.valid)
	{
		s.anisotropy = math::clamp(eval_scalar_ref(prog, layer.anisotropy, ctx, vm, 0.0f), 0.0f, 1.0f);
	}
	if (layer.anisotropy_rot.valid)
	{
		s.anisotropy_rotation = eval_anisotropy_rad(prog, layer.anisotropy_rot, ctx, vm, 0.0f);
	}
	if (layer.specular.valid || layer.specular_color.valid)
	{
		s.has_specular = true;
		s.specular = layer.specular.valid
			? math::clamp(eval_scalar_ref(prog, layer.specular, ctx, vm, 1.0f), 0.0f, 1.0f)
			: 1.0f;
		if (layer.specular_color.valid)
		{
			Vec4f spc = eval_color_val(prog, &layer.specular_color, ctx, vm, { 1.0f, 1.0f, 1.0f, 1.0f });
			s.specular_color = clamp_rgb({ spc.x, spc.y, spc.z });
		}
		else
		{
			s.specular_color = { 1.0f, 1.0f, 1.0f };
		}
	}
	if (layer.transmission.valid)
	{
		s.transmission = math::clamp(eval_scalar_ref(prog, layer.transmission, ctx, vm, 0.0f), 0.0f, 1.0f);
	}
	if (layer.thickness.valid)
	{
		s.thickness = eval_nonneg_thickness(prog, layer.thickness, ctx, vm, 0.0f);
	}
}

fn void eval_mat_blend_stage(TexProgram* prog, TexLayer* layer, EvalCtx* ctx, TexVmState* vm, PbrSample* s, PbrSample src) @local
{
	float raw_m = math::clamp(eval_scalar_ref(prog, layer.mask, ctx, vm, 1.0f), 0.0f, 1.0f)
		* math::clamp(eval_scalar_ref(prog, layer.opacity, ctx, vm, 1.0f), 0.0f, 1.0f);
	if (raw_m <= 1e-6f) return;

	float w = raw_m;
	if (layer.use_height_blend)
	{
		float hc = math::clamp(eval_scalar_ref(prog, layer.height_contrast, ctx, vm, 0.75f), 0.0f, 1.0f);
		float ho = eval_scalar_ref(prog, layer.height_offset, ctx, vm, 0.0f);
		w = height_blend_weight(s.height, src.height, raw_m, hc, ho);
	}
	if (w <= 1e-6f) return;

	Vec3f blended_col = blend_rgb(layer.color_blend, s.albedo, src.albedo);
	s.albedo = s.albedo.lerp(clamp_rgb(blended_col), w);
	float blended_r = blend_scalar(layer.rough_blend, s.roughness, src.roughness);
	s.roughness = math::clamp(kmath::lerp_f(s.roughness, blended_r, w), 0.02f, 1.0f);
	s.metallic = math::clamp(kmath::lerp_f(s.metallic, src.metallic, w), 0.0f, 1.0f);
	s.ao = math::clamp(kmath::lerp_f(s.ao, src.ao, w), 0.0f, 1.0f);
	s.alpha = math::clamp(kmath::lerp_f(s.alpha, src.alpha, w), 0.0f, 1.0f);
	s.height = apply_height_blend(layer.height_blend, s.height, src.height, w);
	s.detail_bump = kmath::lerp_f(s.detail_bump, src.detail_bump, w);
	s.normal_strength = math::clamp(kmath::lerp_f(s.normal_strength, src.normal_strength, w), 0.0f, 8.0f);
	if (s.has_tangent_normal || src.has_tangent_normal)
	{
		Vec3f tn = src.has_tangent_normal ? src.tangent_normal : (Vec3f){ 0.0f, 0.0f, 1.0f };
		blend_normal_map_onto(s, tn, w);
	}
	blend_emissive_hdr(s, src.emissive, src.emissive_strength, w);
	s.sheen_color = s.sheen_color.lerp(clamp_rgb(src.sheen_color), w);
	s.sheen_roughness = math::clamp(kmath::lerp_f(s.sheen_roughness, src.sheen_roughness, w), 0.0f, 1.0f);
	s.clearcoat = math::clamp(kmath::lerp_f(s.clearcoat, src.clearcoat, w), 0.0f, 1.0f);
	s.clearcoat_roughness = math::clamp(kmath::lerp_f(s.clearcoat_roughness, src.clearcoat_roughness, w), 0.0f, 1.0f);
	s.clearcoat_bump = kmath::lerp_f(s.clearcoat_bump, src.clearcoat_bump, w);
	s.anisotropy = math::clamp(kmath::lerp_f(s.anisotropy, src.anisotropy, w), 0.0f, 1.0f);
	s.anisotropy_rotation = kmath::lerp_f(s.anisotropy_rotation, src.anisotropy_rotation, w);
	if (s.has_specular || src.has_specular)
	{
		ensure_specular_initialized(s);
		float sf_b = src.has_specular ? src.specular : 1.0f;
		Vec3f sc_b = src.has_specular ? src.specular_color : (Vec3f){ 1.0f, 1.0f, 1.0f };
		s.specular = math::clamp(kmath::lerp_f(s.specular, sf_b, w), 0.0f, 1.0f);
		s.specular_color = s.specular_color.lerp(clamp_rgb(sc_b), w);
	}
	s.transmission = math::clamp(kmath::lerp_f(s.transmission, src.transmission, w), 0.0f, 1.0f);
	s.thickness = math::max(0.0f, kmath::lerp_f(s.thickness, src.thickness, w));
}

fn void eval_layer_stage(TexProgram* prog, TexLayer* layer, EvalCtx* ctx, TexVmState* vm, PbrSample* s) @local
{
	float raw_m = math::clamp(eval_scalar_ref(prog, layer.mask, ctx, vm, 1.0f), 0.0f, 1.0f)
		* math::clamp(eval_scalar_ref(prog, layer.opacity, ctx, vm, 1.0f), 0.0f, 1.0f);
	if (raw_m <= 1e-6f) return;

	bool has_h = layer.height.valid;
	bool has_b = layer.bump.valid;
	float top_h = has_h ? eval_scalar_ref(prog, layer.height, ctx, vm, s.height) : s.height;
	float bump_val = has_b ? eval_scalar_ref(prog, layer.bump, ctx, vm, 0.0f) : 0.0f;
	float cmp_h = has_h ? (top_h + bump_val) : (s.height + bump_val);

	float w = raw_m;
	if (layer.use_height_blend)
	{
		float hc = math::clamp(eval_scalar_ref(prog, layer.height_contrast, ctx, vm, 0.75f), 0.0f, 1.0f);
		float ho = eval_scalar_ref(prog, layer.height_offset, ctx, vm, 0.0f);
		w = height_blend_weight(s.height, cmp_h, raw_m, hc, ho);
	}
	if (w <= 1e-6f) return;

	if (layer.color_a.valid)
	{
		Vec4f c = eval_color_val(prog, &layer.color_a, ctx, vm, { s.albedo.x, s.albedo.y, s.albedo.z, s.alpha });
		Vec3f top_rgb = clamp_rgb({ c.x, c.y, c.z });
		Vec3f blended = blend_rgb(layer.color_blend, s.albedo, top_rgb);
		s.albedo = s.albedo.lerp(clamp_rgb(blended), w);
		if (layer.color_a.has_alpha && !layer.alpha.valid)
		{
			s.alpha = kmath::lerp_f(s.alpha, math::clamp(c.w, 0.0f, 1.0f), w);
		}
	}
	if (layer.rough_a.valid)
	{
		float top_r = math::clamp(eval_scalar_ref(prog, layer.rough_a, ctx, vm, s.roughness), 0.02f, 1.0f);
		float blended_r = blend_scalar(layer.rough_blend, s.roughness, top_r);
		s.roughness = math::clamp(kmath::lerp_f(s.roughness, blended_r, w), 0.02f, 1.0f);
	}
	if (layer.metal.valid)
	{
		float met = math::clamp(eval_scalar_ref(prog, layer.metal, ctx, vm, s.metallic), 0.0f, 1.0f);
		s.metallic = kmath::lerp_f(s.metallic, met, w);
	}
	if (has_h) s.height = apply_height_blend(layer.height_blend, s.height, top_h, w);
	if (has_b) s.height += bump_val * w;
	if (layer.detail_bump.valid) s.detail_bump += eval_scalar_ref(prog, layer.detail_bump, ctx, vm, 0.0f) * w;
	if (layer.normal_strength.valid)
	{
		float ns = math::clamp(eval_scalar_ref(prog, layer.normal_strength, ctx, vm, s.normal_strength), 0.0f, 8.0f);
		s.normal_strength = kmath::lerp_f(s.normal_strength, ns, w);
	}
	if (layer.normal_map.valid)
	{
		Vec4f nc = eval_color_val(prog, &layer.normal_map, ctx, vm, { 0.5f, 0.5f, 1.0f, 1.0f });
		blend_normal_map_onto(s, decode_tangent_normal(nc, layer.normal_flip_y), w);
	}
	else if (s.has_tangent_normal && (layer.color_a.valid || has_h))
	{
		s.tangent_normal = blend_tangent_normals(s.tangent_normal, { 0.0f, 0.0f, 1.0f }, w);
	}
	if (layer.alpha.valid)
	{
		float a = math::clamp(eval_scalar_ref(prog, layer.alpha, ctx, vm, s.alpha), 0.0f, 1.0f);
		s.alpha = kmath::lerp_f(s.alpha, a, w);
	}
	if (layer.ao.valid)
	{
		float ao_v = math::clamp(eval_scalar_ref(prog, layer.ao, ctx, vm, s.ao), 0.0f, 1.0f);
		s.ao = kmath::lerp_f(s.ao, ao_v, w);
	}
	if (layer.color_b.valid)
	{
		Vec4f ec = eval_color_val(prog, &layer.color_b, ctx, vm, { 0, 0, 0, 1 });
		float es = eval_scalar_ref(prog, layer.emissive_strength, ctx, vm, 1.0f);
		blend_emissive_hdr(s, { ec.x, ec.y, ec.z }, es, w);
	}
	if (layer.sheen_color.valid)
	{
		Vec4f sc = eval_color_val(prog, &layer.sheen_color, ctx, vm, { s.sheen_color.x, s.sheen_color.y, s.sheen_color.z, 1.0f });
		s.sheen_color = s.sheen_color.lerp(clamp_rgb({ sc.x, sc.y, sc.z }), w);
	}
	if (layer.sheen_rough.valid)
	{
		float sr = math::clamp(eval_scalar_ref(prog, layer.sheen_rough, ctx, vm, s.sheen_roughness), 0.0f, 1.0f);
		s.sheen_roughness = kmath::lerp_f(s.sheen_roughness, sr, w);
	}
	if (layer.clearcoat.valid)
	{
		float cc = math::clamp(eval_scalar_ref(prog, layer.clearcoat, ctx, vm, s.clearcoat), 0.0f, 1.0f);
		s.clearcoat = kmath::lerp_f(s.clearcoat, cc, w);
	}
	if (layer.clearcoat_rough.valid)
	{
		float ccr = math::clamp(eval_scalar_ref(prog, layer.clearcoat_rough, ctx, vm, s.clearcoat_roughness), 0.0f, 1.0f);
		s.clearcoat_roughness = kmath::lerp_f(s.clearcoat_roughness, ccr, w);
	}
	if (layer.clearcoat_bump.valid)
	{
		s.clearcoat_bump += eval_scalar_ref(prog, layer.clearcoat_bump, ctx, vm, 0.0f) * w;
	}
	if (layer.anisotropy.valid)
	{
		float an = math::clamp(eval_scalar_ref(prog, layer.anisotropy, ctx, vm, s.anisotropy), 0.0f, 1.0f);
		s.anisotropy = kmath::lerp_f(s.anisotropy, an, w);
	}
	if (layer.anisotropy_rot.valid)
	{
		float rad = eval_anisotropy_rad(prog, layer.anisotropy_rot, ctx, vm, s.anisotropy_rotation);
		s.anisotropy_rotation = kmath::lerp_f(s.anisotropy_rotation, rad, w);
	}
	if (layer.specular.valid || layer.specular_color.valid)
	{
		ensure_specular_initialized(s);
		if (layer.specular.valid)
		{
			float sf = math::clamp(eval_scalar_ref(prog, layer.specular, ctx, vm, s.specular), 0.0f, 1.0f);
			s.specular = kmath::lerp_f(s.specular, sf, w);
		}
		if (layer.specular_color.valid)
		{
			Vec4f spc = eval_color_val(prog, &layer.specular_color, ctx, vm, { s.specular_color.x, s.specular_color.y, s.specular_color.z, 1.0f });
			s.specular_color = s.specular_color.lerp(clamp_rgb({ spc.x, spc.y, spc.z }), w);
		}
	}
	if (layer.transmission.valid)
	{
		float tr = math::clamp(eval_scalar_ref(prog, layer.transmission, ctx, vm, s.transmission), 0.0f, 1.0f);
		s.transmission = kmath::lerp_f(s.transmission, tr, w);
	}
	if (layer.thickness.valid)
	{
		float th = eval_nonneg_thickness(prog, layer.thickness, ctx, vm, s.thickness);
		s.thickness = kmath::lerp_f(s.thickness, th, w);
	}
}

fn void eval_bricks_stage(TexProgram* prog, TexLayer* layer, uint seed, EvalCtx* ctx, TexVmState* vm, PbrSample* s) @local
{
	float m = math::clamp(eval_scalar_ref(prog, layer.mask, ctx, vm, 1.0f), 0.0f, 1.0f);
	if (m <= 1e-6f) return;
	float sc = math::max(1e-4f, eval_scalar_ref(prog, layer.scale, ctx, vm, 6.0f));
	float mortar = eval_scalar_ref(prog, layer.param_a, ctx, vm, 0.08f);
	float vary = math::clamp(eval_scalar_ref(prog, layer.vary, ctx, vm, 0.08f), 0.0f, 1.0f);
	BrickSample br = eval_bricks_3d(ctx.pos, ctx.normal, sc, mortar, seed + 131u);

	Vec4f bc = eval_color_val(prog, &layer.color_a, ctx, vm, { 0.56f, 0.24f, 0.18f, 1.0f });
	Vec4f mc = eval_color_val(prog, &layer.color_b, ctx, vm, { 0.62f, 0.60f, 0.55f, 1.0f });
	float grain = kmath::fbm3(ctx.pos * (sc * 2.2f), 3, seed + 173u);

	float v_tint = vary * 1.5f;
	Vec3f tint_cool = {
		math::max(0.2f, 1.0f - v_tint),
		math::max(0.2f, 1.0f - v_tint * 0.80f),
		math::max(0.2f, 1.0f - v_tint * 0.45f),
	};
	Vec3f tint_warm = {
		1.0f + v_tint,
		1.0f + v_tint * 0.45f,
		math::max(0.2f, 1.0f - v_tint * 0.35f),
	};
	Vec3f tint = tint_cool.lerp(tint_warm, br.tint);
	float block_luma = math::max(0.2f, 1.0f + (br.relief_var - 0.5f) * 2.0f * vary);
	Vec3f brick_col = (Vec3f){ bc.x, bc.y, bc.z } * tint * block_luma * (0.90f + 0.20f * grain);
	Vec3f mortar_col = (Vec3f){ mc.x, mc.y, mc.z } * (0.90f + 0.18f * grain);
	Vec3f final_col = mortar_col.lerp(brick_col, br.brick_mask);

	float br_rough = math::clamp(eval_scalar_ref(prog, layer.rough_a, ctx, vm, 0.84f), 0.02f, 1.0f);
	float rough_mod = (br.rough_var - 0.5f) * 2.0f * vary;
	float r_brick = math::clamp(br_rough * (0.94f + 0.12f * (1.0f - grain)) + rough_mod, 0.02f, 1.0f);
	float r_out = kmath::lerp_f(math::min(1.0f, br_rough + 0.10f), r_brick, br.brick_mask);
	float b_amt = eval_scalar_ref(prog, layer.bump, ctx, vm, 0.18f);
	float block_relief = ((br.relief_var - 0.5f) * 0.8f * br.height + br.face_tilt * 0.45f) * vary;

	s.albedo = s.albedo.lerp(clamp_rgb(final_col), m);
	s.roughness = kmath::lerp_f(s.roughness, math::clamp(r_out, 0.02f, 1.0f), m);
	if (layer.metal.valid)
	{
		float met = math::clamp(eval_scalar_ref(prog, layer.metal, ctx, vm, s.metallic), 0.0f, 1.0f);
		s.metallic = kmath::lerp_f(s.metallic, met * br.brick_mask, m);
	}
	s.height += ((br.height - 0.5f) * b_amt + block_relief * b_amt + (grain - 0.5f) * b_amt * 0.18f) * m;
}

fn void eval_panel_lines_stage(TexProgram* prog, TexLayer* layer, uint seed, EvalCtx* ctx, TexVmState* vm, PbrSample* s) @local
{
	float base_m = math::clamp(eval_scalar_ref(prog, layer.mask, ctx, vm, 1.0f), 0.0f, 1.0f);
	if (base_m <= 1e-6f) return;
	float sc = math::max(1e-4f, eval_scalar_ref(prog, layer.scale, ctx, vm, 3.0f));
	float width = eval_scalar_ref(prog, layer.param_a, ctx, vm, 0.02f);
	float depth = eval_scalar_ref(prog, layer.bump, ctx, vm, 0.18f);
	float vary = math::clamp(eval_scalar_ref(prog, layer.vary, ctx, vm, 0.05f), 0.0f, 1.0f);
	float seam_raw = eval_panel_lines_3d(ctx.pos, ctx.normal, sc, width);
	float seam = seam_raw * base_m;

	if (vary > 1e-6f)
	{
		float panel_m = (1.0f - seam_raw) * base_m;
		if (panel_m > 1e-6f)
		{
			Vec2f pvar = eval_panel_cell_3d(ctx.pos, ctx.normal, sc, seed + 163u);
			float alb_delta = (pvar.x - 0.5f) * 2.0f * vary;
			float rgh_delta = (pvar.y - 0.5f) * 2.0f * vary;
			s.albedo = clamp_rgb(s.albedo * (1.0f + alb_delta * panel_m));
			s.roughness = math::clamp(s.roughness + rgh_delta * panel_m, 0.02f, 1.0f);
		}
	}

	if (seam <= 1e-6f) return;

	s.height -= depth * seam;
	if (layer.color_a.valid)
	{
		Vec4f sc_col = eval_color_val(prog, &layer.color_a, ctx, vm, { 0.05f, 0.05f, 0.06f, 1.0f });
		s.albedo = s.albedo.lerp(clamp_rgb({ sc_col.x, sc_col.y, sc_col.z }), seam);
	}
	else
	{
		s.albedo = s.albedo.lerp(s.albedo * 0.30f, seam);
	}
	if (layer.rough_a.valid)
	{
		float r = math::clamp(eval_scalar_ref(prog, layer.rough_a, ctx, vm, 0.85f), 0.02f, 1.0f);
		s.roughness = kmath::lerp_f(s.roughness, r, seam);
	}
	else
	{
		s.roughness = kmath::lerp_f(s.roughness, 0.88f, seam * 0.6f);
	}
	if (layer.metal.valid)
	{
		float met = math::clamp(eval_scalar_ref(prog, layer.metal, ctx, vm, 0.0f), 0.0f, 1.0f);
		s.metallic = kmath::lerp_f(s.metallic, met, seam);
	}
	s.ao *= math::clamp(1.0f - 0.40f * seam, 0.0f, 1.0f);
}

fn void eval_decal_proj_stage(
	TexProgram* prog,
	TexLayer* layer,
	TexImage[] images,
	TexDecalDesc[] decals,
	EvalCtx* ctx,
	TexVmState* vm,
	PbrSample* s) @local
{
	float base_m = math::clamp(eval_scalar_ref(prog, layer.mask, ctx, vm, 1.0f), 0.0f, 1.0f)
		* math::clamp(eval_scalar_ref(prog, layer.opacity, ctx, vm, 1.0f), 0.0f, 1.0f);
	if (base_m <= 1e-6f) return;
	if (layer.decal_idx < 0 || (sz)layer.decal_idx >= decals.len) return;
	TexDecalDesc* dd = &decals[layer.decal_idx];
	DecalProjHit hit = eval_decal_projection(prog, dd, ctx, vm);
	if (!hit.active) return;

	float w = 0.0f;
	bool apply_color = false;
	Vec3f decal_rgb = s.albedo;
	if (dd.kind == DECAL_SCALAR)
	{
		float dm = math::clamp(eval_decal_hit_scalar(prog, dd, &hit, ctx, vm), 0.0f, 1.0f);
		w = math::clamp(dm * base_m, 0.0f, 1.0f);
		if (w <= 1e-6f) return;
		if (layer.color_a.valid)
		{
			Vec4f c = eval_color_val(prog, &layer.color_a, ctx, vm, { s.albedo.x, s.albedo.y, s.albedo.z, 1.0f });
			decal_rgb = clamp_rgb({ c.x, c.y, c.z });
			apply_color = true;
		}
	}
	else
	{
		Vec4f dc = eval_decal_hit_color(prog, dd, &hit, ctx, vm);
		w = math::clamp(dc.w * base_m, 0.0f, 1.0f);
		if (w <= 1e-6f) return;
		decal_rgb = clamp_rgb({ dc.x, dc.y, dc.z });
		if (layer.color_a.valid)
		{
			Vec4f tint_c = eval_color_val(prog, &layer.color_a, ctx, vm, { 1.0f, 1.0f, 1.0f, 1.0f });
			decal_rgb = clamp_rgb({
				decal_rgb.x * tint_c.x,
				decal_rgb.y * tint_c.y,
				decal_rgb.z * tint_c.z,
			});
		}
		apply_color = true;
	}

	if (apply_color) s.albedo = s.albedo.lerp(decal_rgb, w);
	if (layer.rough_a.valid)
	{
		float r = math::clamp(eval_scalar_ref(prog, layer.rough_a, ctx, vm, s.roughness), 0.02f, 1.0f);
		s.roughness = kmath::lerp_f(s.roughness, r, w);
	}
	if (layer.metal.valid)
	{
		float met = math::clamp(eval_scalar_ref(prog, layer.metal, ctx, vm, s.metallic), 0.0f, 1.0f);
		s.metallic = kmath::lerp_f(s.metallic, met, w);
	}
	if (layer.bump.valid) s.height += eval_scalar_ref(prog, layer.bump, ctx, vm, 0.0f) * w;

	bool has_hmap = dd.height_img >= 0 && (sz)dd.height_img < images.len;
	float h_luma = 0.5f;
	float h_mid = 0.5f;
	if (has_hmap)
	{
		Vec4f hc = images[dd.height_img].sample_bilinear_clamped(hit.u, 1.0f - hit.v);
		h_luma = extract_color_channel(hc, 0);
		float mid_v = eval_scalar_ref(prog, layer.height_mid, ctx, vm, 0.5f);
		h_mid = math::is_finite(mid_v) ? mid_v : 0.5f;
		float h_str = eval_scalar_ref(prog, layer.height_strength, ctx, vm, 0.08f);
		if (math::is_finite(h_str)) s.height += (h_luma - h_mid) * h_str * w;
	}
	if (layer.detail_bump.valid) s.detail_bump += eval_scalar_ref(prog, layer.detail_bump, ctx, vm, 0.0f) * w;
	if (layer.ao.valid)
	{
		float ao_v = math::clamp(eval_scalar_ref(prog, layer.ao, ctx, vm, s.ao), 0.0f, 1.0f);
		s.ao = kmath::lerp_f(s.ao, ao_v, w);
	}
	if (has_hmap && layer.cavity_strength.valid)
	{
		float cav_str = eval_scalar_ref(prog, layer.cavity_strength, ctx, vm, 0.0f);
		if (math::is_finite(cav_str) && cav_str > 0.0f)
		{
			float drop = math::max(0.0f, h_mid - h_luma) * cav_str * w;
			if (drop > 0.0f) s.ao = math::clamp(s.ao * math::clamp(1.0f - drop, 0.0f, 1.0f), 0.0f, 1.0f);
		}
	}

	bool has_nmap = dd.normal_img >= 0 && (sz)dd.normal_img < images.len;
	if (has_nmap || layer.normal_strength.valid)
	{
		float d_ns = math::clamp(eval_scalar_ref(prog, layer.normal_strength, ctx, vm, 1.0f), 0.0f, 8.0f);
		s.normal_strength = kmath::lerp_f(s.normal_strength, d_ns, w);
	}
	if (has_nmap)
	{
		Vec4f nc = images[dd.normal_img].sample_bilinear_clamped(hit.u, 1.0f - hit.v);
		Vec3f dn = decode_tangent_normal(nc, layer.normal_flip_y);
		blend_normal_map_onto(s, decal_normal_to_tangent_space(dn, ctx.normal, ctx.tangent, &hit), w);
	}
	else if (s.has_tangent_normal && (apply_color || has_hmap))
	{
		s.tangent_normal = blend_tangent_normals(s.tangent_normal, { 0.0f, 0.0f, 1.0f }, w);
	}
	if (layer.clearcoat.valid)
	{
		float cc = math::clamp(eval_scalar_ref(prog, layer.clearcoat, ctx, vm, s.clearcoat), 0.0f, 1.0f);
		s.clearcoat = kmath::lerp_f(s.clearcoat, cc, w);
	}
	if (layer.clearcoat_rough.valid)
	{
		float ccr = math::clamp(eval_scalar_ref(prog, layer.clearcoat_rough, ctx, vm, s.clearcoat_roughness), 0.0f, 1.0f);
		s.clearcoat_roughness = kmath::lerp_f(s.clearcoat_roughness, ccr, w);
	}
	if (layer.color_b.valid)
	{
		Vec4f ec = eval_color_val(prog, &layer.color_b, ctx, vm, { 0, 0, 0, 1 });
		float es = eval_scalar_ref(prog, layer.emissive_strength, ctx, vm, 1.0f);
		blend_emissive_hdr(s, { ec.x, ec.y, ec.z }, es, w);
	}
}

fn void clamp_pbr_sample(PbrSample* out) @local @inline
{
	out.albedo = clamp_rgb(out.albedo);
	out.alpha = math::clamp(out.alpha, 0.0f, 1.0f);
	out.roughness = math::clamp(out.roughness, 0.02f, 1.0f);
	out.metallic = math::clamp(out.metallic, 0.0f, 1.0f);
	out.ao = math::clamp(out.ao, 0.0f, 1.0f);
	out.emissive = clamp_rgb(out.emissive);
	out.emissive_strength = math::max(0.0f, out.emissive_strength);
	if (!math::is_finite(out.height)) out.height = 0.0f;
	if (!math::is_finite(out.detail_bump)) out.detail_bump = 0.0f;
	out.normal_strength = math::is_finite(out.normal_strength) ? math::clamp(out.normal_strength, 0.0f, 8.0f) : 1.0f;
	if (!out.has_tangent_normal
		|| !math::is_finite(out.tangent_normal.x)
		|| !math::is_finite(out.tangent_normal.y)
		|| !math::is_finite(out.tangent_normal.z)
		|| out.tangent_normal.dot(out.tangent_normal) < 0.25f)
	{
		out.tangent_normal = { 0.0f, 0.0f, 1.0f };
	}
	out.sheen_color = clamp_rgb(out.sheen_color);
	out.sheen_roughness = math::is_finite(out.sheen_roughness) ? math::clamp(out.sheen_roughness, 0.0f, 1.0f) : 0.0f;
	out.clearcoat = math::is_finite(out.clearcoat) ? math::clamp(out.clearcoat, 0.0f, 1.0f) : 0.0f;
	out.clearcoat_roughness = math::is_finite(out.clearcoat_roughness) ? math::clamp(out.clearcoat_roughness, 0.0f, 1.0f) : 0.0f;
	if (!math::is_finite(out.clearcoat_bump)) out.clearcoat_bump = 0.0f;
	out.anisotropy = math::is_finite(out.anisotropy) ? math::clamp(out.anisotropy, 0.0f, 1.0f) : 0.0f;
	if (!math::is_finite(out.anisotropy_rotation)) out.anisotropy_rotation = 0.0f;
	if (!out.has_specular)
	{
		out.specular = 1.0f;
		out.specular_color = { 1.0f, 1.0f, 1.0f };
	}
	else
	{
		out.specular = math::is_finite(out.specular) ? math::clamp(out.specular, 0.0f, 1.0f) : 1.0f;
		out.specular_color = clamp_rgb(out.specular_color);
	}
	out.transmission = math::is_finite(out.transmission) ? math::clamp(out.transmission, 0.0f, 1.0f) : 0.0f;
	out.thickness = math::is_finite(out.thickness) ? math::max(0.0f, out.thickness) : 0.0f;
}

<*
 Evaluate the scalar input expression for spatial pass `pass_idx` at `ctx` with zero heap allocations.

 Executes `self.setup_ops[0 : pass.setup_count]` into a stack-allocated VM state and then evaluates
 `pass.input_expr` using `ctx` (including any previously computed `ctx.spatial_bufs[0..pass_idx]`).

 @param [&in] self : "Compiled texture program"
 @param pass_idx : "Index into `self.spatial_passes`"
 @param [&in] ctx : "Per-texel geometry and prior spatial buffer context"
 @require pass_idx < self.spatial_passes.len() : "Spatial pass index out of bounds"

 @return "Scalar input value for spatial pass `pass_idx`"
*>
fn float TexProgram.eval_spatial_input(&self, sz pass_idx, EvalCtx* ctx)
{
	TexSpatialPass pass = self.spatial_passes[pass_idx];
	TexVmState vm;
	vm.pos_stack[0] = ctx.pos;
	run_setup_ops(self, (sz)pass.setup_count, ctx, &vm);
	return eval_scalar_ref(self, pass.input_expr, ctx, &vm, 0.0f);
}

<*
 Evaluate `self` at `ctx` with zero heap allocations.

 @param [&in] self : "Compiled texture program"
 @param [&in] ctx : "Per-texel 3D geometry and baked map sample"

 @return "Evaluated PBR sample with clamped physical ranges"
*>
fn PbrSample TexProgram.eval(&self, EvalCtx* ctx)
{
	TexVmState vm;
	vm.pos_stack[0] = ctx.pos;
	PbrSample[TEX_VM_MREG_CAP] mregs;
	uint out_reg = self.output_mat_reg < (uint)TEX_VM_MREG_CAP ? self.output_mat_reg : 0u;
	mregs[0] = default_pbr_sample();
	if (out_reg != 0u) mregs[out_reg] = default_pbr_sample();

	run_setup_ops(self, self.setup_ops.len(), ctx, &vm);

	TexLayer[] layers = self.layers.array_view();
	TexImage[] images = self.images.array_view();
	TexDecalDesc[] decals = self.decals.array_view();
	uint seed = self.seed;

	foreach (&layer : layers)
	{
		uint dst_idx = layer.dst_mat_reg < (uint)TEX_VM_MREG_CAP ? layer.dst_mat_reg : 0u;
		PbrSample* s = &mregs[dst_idx];

		switch (layer.kind)
		{
			case BASE_PBR:
				eval_base_pbr_stage(self, layer, ctx, &vm, s);

			case BASE_PRESET:
				PresetParams pp = layer.preset;
				if (layer.color_a.valid)
				{
					Vec4f c = eval_color_val(self, &layer.color_a, ctx, &vm, { pp.color.x, pp.color.y, pp.color.z, 1.0f });
					pp.has_color = true;
					pp.color = { c.x, c.y, c.z };
				}
				if (layer.scale.valid) pp.scale = eval_scalar_ref(self, layer.scale, ctx, &vm, pp.scale);
				if (layer.param_b.valid) pp.rust = eval_scalar_ref(self, layer.param_b, ctx, &vm, pp.rust);
				if (layer.param_c.valid) pp.wear = eval_scalar_ref(self, layer.param_c, ctx, &vm, pp.wear);
				if (layer.param_d.valid) pp.grime = eval_scalar_ref(self, layer.param_d, ctx, &vm, pp.grime);
				if (layer.param_e.valid) pp.scratches = eval_scalar_ref(self, layer.param_e, ctx, &vm, pp.scratches);
				*s = eval_preset(ctx, &pp);
				if (s.normal_strength <= 0.0f) s.normal_strength = 1.0f;

			case MAT_COPY:
				uint src_idx = layer.src_mat_reg < (uint)TEX_VM_MREG_CAP ? layer.src_mat_reg : 0u;
				*s = mregs[src_idx];

			case MAT_BLEND:
				uint src_idx = layer.src_mat_reg < (uint)TEX_VM_MREG_CAP ? layer.src_mat_reg : 0u;
				eval_mat_blend_stage(self, layer, ctx, &vm, s, mregs[src_idx]);

			case LAYER:
				eval_layer_stage(self, layer, ctx, &vm, s);

			case BUMP:
				float m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f);
				s.height += eval_scalar_ref(self, layer.bump, ctx, &vm, 0.0f) * m;

			case STRIPE:
				float base_m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f);
				if (base_m <= 1e-6f) break;
				float coord;
				switch (layer.stripe_axis)
				{
					case RAW_X:  coord = ctx.pos.x;
					case RAW_Y:  coord = ctx.pos.y;
					case RAW_Z:  coord = ctx.pos.z;
					case BBOX_X: coord = ctx.bbox.x;
					case BBOX_Y: coord = ctx.bbox.y;
					case BBOX_Z: coord = ctx.bbox.z;
					case UV_U:   coord = ctx.u;
					case UV_V:   coord = ctx.v;
				}
				float pos_c = eval_scalar_ref(self, layer.param_a, ctx, &vm, 0.5f);
				float width = math::max(0.0f, eval_scalar_ref(self, layer.param_b, ctx, &vm, 0.1f));
				float soft = math::max(1e-5f, eval_scalar_ref(self, layer.param_c, ctx, &vm, 0.008f));
				float half_w = width * 0.5f;
				float dist = math::abs(coord - pos_c);
				float band = 1.0f - kmath::smoothstep_f(math::max(0.0f, half_w - soft), half_w + soft, dist);
				float m = math::clamp(band * base_m, 0.0f, 1.0f);
				if (m <= 1e-6f) break;

				if (layer.color_a.valid)
				{
					Vec4f c = eval_color_val(self, &layer.color_a, ctx, &vm, { 1, 1, 1, 1 });
					s.albedo = s.albedo.lerp(clamp_rgb({ c.x, c.y, c.z }), m);
				}
				if (layer.rough_a.valid)
				{
					float r = math::clamp(eval_scalar_ref(self, layer.rough_a, ctx, &vm, s.roughness), 0.02f, 1.0f);
					s.roughness = kmath::lerp_f(s.roughness, r, m);
				}
				if (layer.metal.valid)
				{
					float met = math::clamp(eval_scalar_ref(self, layer.metal, ctx, &vm, s.metallic), 0.0f, 1.0f);
					s.metallic = kmath::lerp_f(s.metallic, met, m);
				}
				if (layer.bump.valid) s.height += eval_scalar_ref(self, layer.bump, ctx, &vm, 0.0f) * m;
				if (layer.alpha.valid)
				{
					float a = math::clamp(eval_scalar_ref(self, layer.alpha, ctx, &vm, s.alpha), 0.0f, 1.0f);
					s.alpha = kmath::lerp_f(s.alpha, a, m);
				}
				if (layer.color_b.valid)
				{
					Vec4f ec = eval_color_val(self, &layer.color_b, ctx, &vm, { 0, 0, 0, 1 });
					float es = eval_scalar_ref(self, layer.emissive_strength, ctx, &vm, 1.0f);
					blend_emissive_hdr(s, { ec.x, ec.y, ec.z }, es, m);
				}

			case WEAVE:
				float m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				float sc = math::max(1e-4f, eval_scalar_ref(self, layer.scale, ctx, &vm, 24.0f));
				TwillSample tw = eval_twill_3d(ctx.pos, ctx.normal, sc);

				Vec4f ca = eval_color_val(self, &layer.color_a, ctx, &vm, { 0.09f, 0.09f, 0.10f, 1.0f });
				Vec4f cb = eval_color_val(self, &layer.color_b, ctx, &vm, { 0.17f, 0.17f, 0.19f, 1.0f });
				Vec3f w_col = ((Vec3f){ cb.x, cb.y, cb.z }).lerp({ ca.x, ca.y, ca.z }, tw.strand_a) * tw.shade;

				float ra = math::clamp(eval_scalar_ref(self, layer.rough_a, ctx, &vm, 0.22f), 0.02f, 1.0f);
				float rb = math::clamp(eval_scalar_ref(self, layer.rough_b, ctx, &vm, 0.38f), 0.02f, 1.0f);
				float w_metal = math::clamp(eval_scalar_ref(self, layer.metal, ctx, &vm, 0.12f), 0.0f, 1.0f);
				float w_bump = eval_scalar_ref(self, layer.bump, ctx, &vm, 0.14f);

				s.albedo = s.albedo.lerp(clamp_rgb(w_col), m);
				s.roughness = kmath::lerp_f(s.roughness, kmath::lerp_f(rb, ra, tw.strand_a), m);
				s.metallic = kmath::lerp_f(s.metallic, w_metal, m);
				s.height += (tw.height - 0.5f) * w_bump * m;

			case CHECKER:
				float m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				float sc = math::max(1e-4f, eval_scalar_ref(self, layer.scale, ctx, &vm, 8.0f));
				int cx = safe_floor_i(ctx.pos.x * sc);
				int cy = safe_floor_i(ctx.pos.y * sc);
				int cz = safe_floor_i(ctx.pos.z * sc);
				bool is_a = ((cx + cy + cz) & 1) == 0;

				Vec4f ca = eval_color_val(self, &layer.color_a, ctx, &vm, { 0.86f, 0.86f, 0.86f, 1.0f });
				Vec4f cb = eval_color_val(self, &layer.color_b, ctx, &vm, { 0.12f, 0.12f, 0.12f, 1.0f });
				Vec3f c_sel = is_a ? (Vec3f){ ca.x, ca.y, ca.z } : (Vec3f){ cb.x, cb.y, cb.z };
				s.albedo = s.albedo.lerp(clamp_rgb(c_sel), m);

				if (layer.rough_a.valid || layer.rough_b.valid)
				{
					float r_val = is_a
						? eval_scalar_ref(self, layer.rough_a, ctx, &vm, s.roughness)
						: eval_scalar_ref(self, layer.rough_b.valid ? layer.rough_b : layer.rough_a, ctx, &vm, s.roughness);
					s.roughness = kmath::lerp_f(s.roughness, math::clamp(r_val, 0.02f, 1.0f), m);
				}
				if (layer.metal.valid)
				{
					float met = math::clamp(eval_scalar_ref(self, layer.metal, ctx, &vm, s.metallic), 0.0f, 1.0f);
					s.metallic = kmath::lerp_f(s.metallic, met, m);
				}
				float b_amt = eval_scalar_ref(self, layer.bump, ctx, &vm, 0.0f);
				if (b_amt != 0.0f) s.height += (is_a ? 0.5f : -0.5f) * b_amt * m;

			case BRICKS:
				eval_bricks_stage(self, layer, seed, ctx, &vm, s);

			case HEX:
				float m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				float sc = math::max(1e-4f, eval_scalar_ref(self, layer.scale, ctx, &vm, 12.0f));
				float gap = eval_scalar_ref(self, layer.param_a, ctx, &vm, 0.08f);
				HexSample hx = eval_hex_3d(ctx.pos, ctx.normal, sc, gap);

				Vec3f panel_col = s.albedo;
				if (layer.color_a.valid)
				{
					Vec4f ca = eval_color_val(self, &layer.color_a, ctx, &vm, { s.albedo.x, s.albedo.y, s.albedo.z, 1.0f });
					panel_col = { ca.x, ca.y, ca.z };
				}
				Vec4f gc = eval_color_val(self, &layer.color_b, ctx, &vm, { 0.08f, 0.08f, 0.09f, 1.0f });
				Vec3f hex_col = (Vec3f){ gc.x, gc.y, gc.z }.lerp(panel_col, hx.panel_mask);
				s.albedo = s.albedo.lerp(clamp_rgb(hex_col), m);

				if (layer.rough_a.valid)
				{
					float r_panel = math::clamp(eval_scalar_ref(self, layer.rough_a, ctx, &vm, s.roughness), 0.02f, 1.0f);
					s.roughness = kmath::lerp_f(s.roughness, kmath::lerp_f(0.85f, r_panel, hx.panel_mask), m);
				}
				if (layer.metal.valid)
				{
					float met = math::clamp(eval_scalar_ref(self, layer.metal, ctx, &vm, s.metallic), 0.0f, 1.0f);
					s.metallic = kmath::lerp_f(s.metallic, met * hx.panel_mask, m);
				}
				s.height += (hx.height - 0.5f) * eval_scalar_ref(self, layer.bump, ctx, &vm, 0.16f) * m;

			case PANEL_LINES:
				eval_panel_lines_stage(self, layer, seed, ctx, &vm, s);

			case EMISSIVE:
				float m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				Vec4f ec = eval_color_val(self, &layer.color_a, ctx, &vm, { 1, 1, 1, 1 });
				float strength = eval_scalar_ref(self, layer.emissive_strength, ctx, &vm, 1.0f);
				blend_emissive_hdr(s, { ec.x, ec.y, ec.z }, strength, m);

			case ALPHA:
				float m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				float a = math::clamp(eval_scalar_ref(self, layer.alpha, ctx, &vm, 1.0f), 0.0f, 1.0f);
				s.alpha = kmath::lerp_f(s.alpha, a, m);

			case SHEEN:
				float m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				TexColorVal* sc_ref = layer.sheen_color.valid ? &layer.sheen_color : &layer.color_a;
				bool had_sheen = s.sheen_color.x > 1e-4f || s.sheen_color.y > 1e-4f || s.sheen_color.z > 1e-4f;
				if (sc_ref.valid)
				{
					Vec4f sc = eval_color_val(self, sc_ref, ctx, &vm, { 1, 1, 1, 1 });
					s.sheen_color = s.sheen_color.lerp(clamp_rgb({ sc.x, sc.y, sc.z }), m);
				}
				if (layer.sheen_rough.valid)
				{
					float sr = math::clamp(eval_scalar_ref(self, layer.sheen_rough, ctx, &vm, 0.5f), 0.0f, 1.0f);
					s.sheen_roughness = kmath::lerp_f(s.sheen_roughness, sr, m);
				}
				else if (sc_ref.valid && !had_sheen && s.sheen_roughness <= 1e-4f)
				{
					s.sheen_roughness = kmath::lerp_f(s.sheen_roughness, 0.5f, m);
				}

			case CLEARCOAT:
				float m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				bool had_cc = s.clearcoat > 1e-4f;
				float cc = math::clamp(eval_scalar_ref(self, layer.clearcoat, ctx, &vm, 1.0f), 0.0f, 1.0f);
				s.clearcoat = kmath::lerp_f(s.clearcoat, cc, m);
				if (layer.clearcoat_rough.valid)
				{
					float ccr = math::clamp(eval_scalar_ref(self, layer.clearcoat_rough, ctx, &vm, 0.08f), 0.0f, 1.0f);
					s.clearcoat_roughness = kmath::lerp_f(s.clearcoat_roughness, ccr, m);
				}
				else if (!had_cc)
				{
					s.clearcoat_roughness = kmath::lerp_f(s.clearcoat_roughness, 0.08f, m);
				}
				if (layer.clearcoat_bump.valid)
				{
					s.clearcoat_bump += eval_scalar_ref(self, layer.clearcoat_bump, ctx, &vm, 0.0f) * m;
				}

			case ANISOTROPY:
				float m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				float an = math::clamp(eval_scalar_ref(self, layer.anisotropy, ctx, &vm, 0.6f), 0.0f, 1.0f);
				s.anisotropy = kmath::lerp_f(s.anisotropy, an, m);
				if (layer.anisotropy_rot.valid)
				{
					float rad = eval_anisotropy_rad(self, layer.anisotropy_rot, ctx, &vm, s.anisotropy_rotation);
					s.anisotropy_rotation = kmath::lerp_f(s.anisotropy_rotation, rad, m);
				}

			case SPECULAR:
				float m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				ensure_specular_initialized(s);
				if (layer.specular.valid)
				{
					float sf = math::clamp(eval_scalar_ref(self, layer.specular, ctx, &vm, 1.0f), 0.0f, 1.0f);
					s.specular = kmath::lerp_f(s.specular, sf, m);
				}
				if (layer.specular_color.valid)
				{
					Vec4f spc = eval_color_val(self, &layer.specular_color, ctx, &vm, { 1.0f, 1.0f, 1.0f, 1.0f });
					s.specular_color = s.specular_color.lerp(clamp_rgb({ spc.x, spc.y, spc.z }), m);
				}

			case TRANSMISSION:
				float m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				float tr = math::clamp(eval_scalar_ref(self, layer.transmission, ctx, &vm, 1.0f), 0.0f, 1.0f);
				s.transmission = kmath::lerp_f(s.transmission, tr, m);
				if (layer.thickness.valid)
				{
					float th = eval_nonneg_thickness(self, layer.thickness, ctx, &vm, s.thickness);
					s.thickness = kmath::lerp_f(s.thickness, th, m);
				}

			case VOLUME:
				float m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				float th = eval_nonneg_thickness(self, layer.thickness, ctx, &vm, 0.1f);
				s.thickness = kmath::lerp_f(s.thickness, th, m);

			case IMAGE:
				float base_m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f);
				if (base_m <= 1e-6f || layer.image_idx >= images.len) break;
				float sc = math::max(1e-4f, eval_scalar_ref(self, layer.scale, ctx, &vm, 1.0f));
				float str = math::clamp(eval_scalar_ref(self, layer.strength, ctx, &vm, 1.0f), 0.0f, 1.0f);

				Vec4f sampled = sample_tex_image(&images[layer.image_idx], ctx.pos, ctx.normal, ctx.u, ctx.v, sc, layer.image_mode);
				float m = math::clamp(base_m * str * sampled.w, 0.0f, 1.0f);
				if (m <= 1e-6f) break;

				s.albedo = s.albedo.lerp(clamp_rgb({ sampled.x, sampled.y, sampled.z }), m);
				if (layer.rough_a.valid)
				{
					float r = math::clamp(eval_scalar_ref(self, layer.rough_a, ctx, &vm, s.roughness), 0.02f, 1.0f);
					s.roughness = kmath::lerp_f(s.roughness, r, m);
				}
				if (layer.metal.valid)
				{
					float met = math::clamp(eval_scalar_ref(self, layer.metal, ctx, &vm, s.metallic), 0.0f, 1.0f);
					s.metallic = kmath::lerp_f(s.metallic, met, m);
				}
				float b_amt = eval_scalar_ref(self, layer.bump, ctx, &vm, 0.0f);
				if (b_amt != 0.0f)
				{
					float luma = sampled.x * 0.2126f + sampled.y * 0.7152f + sampled.z * 0.0722f;
					s.height += (luma - 0.5f) * b_amt * m;
				}

			case DECAL_PROJ:
				eval_decal_proj_stage(self, layer, images, decals, ctx, &vm, s);
		}
	}

	PbrSample out = mregs[out_reg];
	clamp_pbr_sample(&out);
	return out;
}
