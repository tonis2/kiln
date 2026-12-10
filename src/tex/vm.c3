<*
 Zero-allocation typed register bytecode VM runtime for kiln's material node graph.

 Evaluates compiled `TexProgram` graphs per texel using a fixed stack-allocated
 `TexVmState` (~2.2 KB) with scalar, color, pattern, and PBR material registers,
 3D domain-warping position stack, and multi-pass spatial buffer hooks.
 Performs zero heap allocations during `eval` and `eval_spatial_input`, making it
 safe to invoke from multi-threaded scanline texture synthesizers.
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

<* Scalar or sRGB color variable passed from `.kiln` script scope into material compilation. *>
struct TexBinding
{
	<* Variable identifier name (borrowed during compilation). *>
	String name;
	<* True when `color` holds an sRGB RGBA value; false when `scalar` holds a number. *>
	bool is_color;
	<* Numeric value when `!is_color`. *>
	float scalar;
	<* Display sRGB RGBA color in `[0, 1]` when `is_color`. *>
	Vec4f color;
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
	LOAD_EDGE_WEAR,
	LOAD_CAVITY,
	LOAD_CURVATURE,
	LOAD_U,
	LOAD_V,
	LOAD_SREG,
	STORE_SREG,
	LOAD_CREG,
	STORE_CREG,
	EVAL_TILE_GRID,
	EVAL_VORONOI,
	EVAL_PLANKS,
	EVAL_CRACKS,
	EVAL_WOOD_GRAIN,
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
	NOISE_DRIPS,
	NOISE_CELL_ID,
	NOISE_FBM_ANISO,
	NOISE_HAMMERED,
	NOISE_MICRO_PITTING,
	NOISE_GRUNGE,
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
}

<* 3D domain-warping and tangent-plane slope-blur variant stored in `TexWarpDesc`. *>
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
}

<* Descriptor for a compiled 3D `warp`, `dir_warp`, or `slope_blur` instruction. *>
struct TexWarpDesc
{
	<* Warp operation variant and scalar/color target kind. *>
	TexWarpKind kind;
	<* Target bytecode evaluated at shifted `pos_stack` coordinates. *>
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
}

<* 2D UV-space spatial filter pass kind executed ahead of surface synthesis in Phase C. *>
enum SpatialOpKind : char
{
	BLUR,
	SHARPEN,
	HEIGHT_CURV,
	HEIGHT_AO,
	BEVEL_MAP,
}

<* Descriptor for one 2D spatial filter pass backing `READ_BUF(out_slot)`. *>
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
	<* Destination slot index inside `EvalCtx.spatial_bufs`. *>
	uint out_slot;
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
	IMAGE,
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
	<* Opacity factor (`alpha` / `value`). *>
	TexExprRef alpha;
	<* Ambient occlusion multiplier (`ao`). *>
	TexExprRef ao;
	<* Emissive intensity (`strength` / `emissive_strength`). *>
	TexExprRef emissive_strength;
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
	<* Owned 8-bit sRGB RGBA images referenced by `IMAGE` stages and `SAMPLE_IMAGE_*` ops. *>
	List {TexImage} images;
	<* Constant sRGB RGBA color literals referenced by `PUSH_COLOR`. *>
	List {Vec4f} const_colors;
	<* Flat sorted gradient stops referenced by `GRADIENT_MAP`. *>
	List {GradientStop} gradients;
	<* Flat sorted remap curve points referenced by `FN_CURVE`. *>
	List {CurvePoint} curves;
	<* Compiled 3D warp / directional warp / slope-blur descriptors referenced by `EVAL_WARP`. *>
	List {TexWarpDesc} warps;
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
	<* True when any stage assigns `detail` / `detail_bump`, enabling Pass 2 RNM micro-normal synthesis. *>
	bool uses_detail_bump;
	<* True when any stage assigns `normal_strength`, enabling per-texel normal scaling. *>
	bool uses_normal_strength;
	<* True when baked as a seamless repeating 2D tile instead of UV-space geometry maps. *>
	bool tileable;
	<* glTF `KHR_texture_transform` UV scale (`{ 1, 1 }` = identity). *>
	Vec2f uv_scale;
	<* glTF `KHR_texture_transform` UV offset (`{ 0, 0 }` = identity). *>
	Vec2f uv_offset;
	<* glTF `KHR_texture_transform` UV rotation in radians (`0` = identity). *>
	float uv_rot;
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
	self.uv_scale = { 1.0f, 1.0f };
	self.code.init(allocator);
	self.layers.init(allocator);
	self.images.init(allocator);
	self.const_colors.init(allocator);
	self.gradients.init(allocator);
	self.curves.init(allocator);
	self.warps.init(allocator);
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
	foreach (&img : self.images) img.free();
	self.images.free();
	self.const_colors.free();
	self.gradients.free();
	self.curves.free();
	self.warps.free();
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
	copy.images.init(allocator, self.images.len());
	copy.const_colors.init(allocator, self.const_colors.len());
	copy.gradients.init(allocator, self.gradients.len());
	copy.curves.init(allocator, self.curves.len());
	copy.warps.init(allocator, self.warps.len());
	copy.spatial_passes.init(allocator, self.spatial_passes.len());
	copy.setup_ops.init(allocator, self.setup_ops.len());

	copy.output_mat_reg = self.output_mat_reg;
	copy.seed = self.seed;
	copy.is_procedural = self.is_procedural;
	copy.uses_thickness = self.uses_thickness;
	copy.uses_detail_bump = self.uses_detail_bump;
	copy.uses_normal_strength = self.uses_normal_strength;
	copy.tileable = self.tileable;
	copy.uv_scale = (self.uv_scale.x != 0.0f || self.uv_scale.y != 0.0f) ? self.uv_scale : (Vec2f){ 1.0f, 1.0f };
	copy.uv_offset = self.uv_offset;
	copy.uv_rot = self.uv_rot;

	if (self.code.len() > 0) copy.code.push_all(self.code.array_view());
	if (self.layers.len() > 0) copy.layers.push_all(self.layers.array_view());
	foreach (&img : self.images) copy.images.push(img.clone(allocator));
	if (self.const_colors.len() > 0) copy.const_colors.push_all(self.const_colors.array_view());
	if (self.gradients.len() > 0) copy.gradients.push_all(self.gradients.array_view());
	if (self.curves.len() > 0) copy.curves.push_all(self.curves.array_view());
	if (self.warps.len() > 0) copy.warps.push_all(self.warps.array_view());
	if (self.spatial_passes.len() > 0) copy.spatial_passes.push_all(self.spatial_passes.array_view());
	if (self.setup_ops.len() > 0) copy.setup_ops.push_all(self.setup_ops.array_view());
	return copy;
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
	prog.layers.push(layer);
	return prog;
}

// --- Zero-allocation stack-resident VM state & runtime evaluator ---

struct TexVmState @private
{
	float[TEX_VM_SREG_CAP] sregs;
	Vec4f[TEX_VM_CREG_CAP] cregs;
	PatternSample[TEX_VM_PREG_CAP] pregs;
	PbrSample[TEX_VM_MREG_CAP] mregs;
	Vec3f[TEX_VM_POS_CAP] pos_stack;
	int pos_sp;
	float[TEX_VM_STACK_CAP] sstack;
	int sp;
	Vec4f[TEX_VM_CSTACK_CAP] cstack;
	int csp;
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
		default: return p.height;
	}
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

fn void exec_warp_desc(TexProgram* prog, TexWarpDesc* d, EvalCtx* ctx, TexVmState* vm) @local
{
	Vec3f base_p = vm.pos_stack[vm.pos_sp];
	bool can_push = vm.pos_sp < (int)TEX_VM_POS_CAP - 1;
	float intensity = eval_scalar_ref(prog, d.intensity, ctx, vm, 0.05f);

	switch (d.kind)
	{
		case WARP_SCALAR_FIELD:
			Vec3f g_tan = eval_tangent_tetra_grad(prog, d.field_a, ctx, vm, 0.015f);
			float out_v;
			if (can_push)
			{
				vm.pos_stack[++vm.pos_sp] = base_p + g_tan * intensity;
				out_v = eval_scalar_ref(prog, d.target, ctx, vm, 0.0f);
				vm.pos_sp--;
			}
			else
			{
				out_v = eval_scalar_ref(prog, d.target, ctx, vm, 0.0f);
			}
			if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = out_v;

		case WARP_COLOR_SCALAR:
			Vec3f g_tan = eval_tangent_tetra_grad(prog, d.field_a, ctx, vm, 0.015f);
			Vec4f out_c;
			if (can_push)
			{
				vm.pos_stack[++vm.pos_sp] = base_p + g_tan * intensity;
				out_c = eval_color_ref(prog, d.target, ctx, vm, { 0, 0, 0, 1 });
				vm.pos_sp--;
			}
			else
			{
				out_c = eval_color_ref(prog, d.target, ctx, vm, { 0, 0, 0, 1 });
			}
			if (vm.csp < (int)TEX_VM_CSTACK_CAP) vm.cstack[vm.csp++] = out_c;

		case WARP_VEC3_FIELD:
			float dx = eval_scalar_ref(prog, d.field_a, ctx, vm, 0.0f);
			float dy = eval_scalar_ref(prog, d.field_b, ctx, vm, 0.0f);
			float dz = eval_scalar_ref(prog, d.field_c, ctx, vm, 0.0f);
			float out_v;
			if (can_push)
			{
				vm.pos_stack[++vm.pos_sp] = base_p + (Vec3f){ dx, dy, dz } * intensity;
				out_v = eval_scalar_ref(prog, d.target, ctx, vm, 0.0f);
				vm.pos_sp--;
			}
			else
			{
				out_v = eval_scalar_ref(prog, d.target, ctx, vm, 0.0f);
			}
			if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = out_v;

		case WARP_COLOR_VEC3:
			float dx = eval_scalar_ref(prog, d.field_a, ctx, vm, 0.0f);
			float dy = eval_scalar_ref(prog, d.field_b, ctx, vm, 0.0f);
			float dz = eval_scalar_ref(prog, d.field_c, ctx, vm, 0.0f);
			Vec4f out_c;
			if (can_push)
			{
				vm.pos_stack[++vm.pos_sp] = base_p + (Vec3f){ dx, dy, dz } * intensity;
				out_c = eval_color_ref(prog, d.target, ctx, vm, { 0, 0, 0, 1 });
				vm.pos_sp--;
			}
			else
			{
				out_c = eval_color_ref(prog, d.target, ctx, vm, { 0, 0, 0, 1 });
			}
			if (vm.csp < (int)TEX_VM_CSTACK_CAP) vm.cstack[vm.csp++] = out_c;

		case DIR_WARP_SCALAR:
			float w = eval_scalar_ref(prog, d.field_a, ctx, vm, 0.0f);
			float out_v;
			if (can_push)
			{
				vm.pos_stack[++vm.pos_sp] = base_p + d.dir * (w * intensity);
				out_v = eval_scalar_ref(prog, d.target, ctx, vm, 0.0f);
				vm.pos_sp--;
			}
			else
			{
				out_v = eval_scalar_ref(prog, d.target, ctx, vm, 0.0f);
			}
			if (vm.sp < (int)TEX_VM_STACK_CAP) vm.sstack[vm.sp++] = out_v;

		case DIR_WARP_COLOR:
			float w = eval_scalar_ref(prog, d.field_a, ctx, vm, 0.0f);
			Vec4f out_c;
			if (can_push)
			{
				vm.pos_stack[++vm.pos_sp] = base_p + d.dir * (w * intensity);
				out_c = eval_color_ref(prog, d.target, ctx, vm, { 0, 0, 0, 1 });
				vm.pos_sp--;
			}
			else
			{
				out_c = eval_color_ref(prog, d.target, ctx, vm, { 0, 0, 0, 1 });
			}
			if (vm.csp < (int)TEX_VM_CSTACK_CAP) vm.cstack[vm.csp++] = out_c;

		case SLOPE_BLUR_SCALAR:
			int steps = math::clamp(d.samples, 1, 8);
			float acc = eval_scalar_ref(prog, d.target, ctx, vm, 0.0f);
			if (can_push && math::abs(intensity) > 1e-7f)
			{
				Vec3f g_tan = eval_tangent_tetra_grad(prog, d.field_a, ctx, vm, 0.012f);
				Vec3f step_vec = g_tan * (intensity / (float)steps);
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

		case SLOPE_BLUR_COLOR:
			int steps = math::clamp(d.samples, 1, 8);
			Vec4f acc = eval_color_ref(prog, d.target, ctx, vm, { 0, 0, 0, 1 });
			if (can_push && math::abs(intensity) > 1e-7f)
			{
				Vec3f g_tan = eval_tangent_tetra_grad(prog, d.field_a, ctx, vm, 0.012f);
				Vec3f step_vec = g_tan * (intensity / (float)steps);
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
			return h_c;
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

			float avg_ring = 0.25f * (h0 + h1 + h2 + h3);
			if (spass.op == HEIGHT_CURV)
			{
				return math::clamp((h_c - avg_ring) * spass.strength * 4.0f, -1.0f, 1.0f);
			}
			return math::clamp(1.0f - math::max(0.0f, (avg_ring - h_c) * spass.strength * 4.0f), 0.0f, 1.0f);
	}
}

fn void exec_code_slice(
	TexProgram* prog,
	TexExprOp[] code,
	sz start,
	sz len,
	EvalCtx* ctx,
	TexVmState* vm) @private
{
	Vec4f[] const_colors = prog.const_colors.array_view();
	GradientStop[] gradients = prog.gradients.array_view();
	CurvePoint[] curves = prog.curves.array_view();
	TexImage[] images = prog.images.array_view();
	TexWarpDesc[] warps = prog.warps.array_view();
	TexSpatialPass[] passes = prog.spatial_passes.array_view();
	uint seed = prog.seed;
	bool tile_mode = ctx.tile_mode;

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
				if (vm.sp >= 7)
				{
					vm.sp -= 7;
					int b = vm.sp;
					uint s_off = (uint)math::max(0.0f, math::round(vm.sstack[b + 6]));
					uint pat_seed = seed + s_off + (uint)(ins.aux >> 3);
					PatternSample pat = tile_mode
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
					if (ins.target >= 0 && ins.target < (int)TEX_VM_PREG_CAP)
					{
						vm.pregs[ins.target] = pat;
					}
					else if (vm.sp < (int)TEX_VM_STACK_CAP)
					{
						vm.sstack[vm.sp++] = pattern_field_value(&pat, ins.aux & 7);
					}
				}
			case EVAL_VORONOI:
				if (vm.sp >= 5)
				{
					vm.sp -= 5;
					int b = vm.sp;
					uint s_off = (uint)math::max(0.0f, math::round(vm.sstack[b + 4]));
					uint pat_seed = seed + s_off + (uint)(ins.aux >> 3);
					PatternSample pat = tile_mode
						? voronoi_tile(
							cur_pos,
							vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2], vm.sstack[b + 3],
							pat_seed)
						: voronoi3(
							cur_pos,
							vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2], vm.sstack[b + 3],
							pat_seed);
					if (ins.target >= 0 && ins.target < (int)TEX_VM_PREG_CAP)
					{
						vm.pregs[ins.target] = pat;
					}
					else if (vm.sp < (int)TEX_VM_STACK_CAP)
					{
						vm.sstack[vm.sp++] = pattern_field_value(&pat, ins.aux & 7);
					}
				}
			case EVAL_PLANKS:
				if (vm.sp >= 8)
				{
					vm.sp -= 8;
					int b = vm.sp;
					uint s_off = (uint)math::max(0.0f, math::round(vm.sstack[b + 7]));
					uint pat_seed = seed + s_off + (uint)(ins.aux >> 3);
					PatternSample pat = tile_mode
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
					if (ins.target >= 0 && ins.target < (int)TEX_VM_PREG_CAP)
					{
						vm.pregs[ins.target] = pat;
					}
					else if (vm.sp < (int)TEX_VM_STACK_CAP)
					{
						vm.sstack[vm.sp++] = pattern_field_value(&pat, ins.aux & 7);
					}
				}
			case EVAL_CRACKS:
				if (vm.sp >= 6)
				{
					vm.sp -= 6;
					int b = vm.sp;
					uint s_off = (uint)math::max(0.0f, math::round(vm.sstack[b + 5]));
					uint pat_seed = seed + s_off + (uint)(ins.aux >> 3);
					int oct = (int)math::round(vm.sstack[b + 4]);
					PatternSample pat = tile_mode
						? cracks_tile(
							cur_pos,
							vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2],
							vm.sstack[b + 3], oct, pat_seed)
						: cracks3(
							cur_pos,
							vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2],
							vm.sstack[b + 3], oct, pat_seed);
					if (ins.target >= 0 && ins.target < (int)TEX_VM_PREG_CAP)
					{
						vm.pregs[ins.target] = pat;
					}
					else if (vm.sp < (int)TEX_VM_STACK_CAP)
					{
						vm.sstack[vm.sp++] = pattern_field_value(&pat, ins.aux & 7);
					}
				}
			case EVAL_WOOD_GRAIN:
				if (vm.sp >= 5)
				{
					vm.sp -= 5;
					int b = vm.sp;
					uint s_off = (uint)math::max(0.0f, math::round(vm.sstack[b + 4]));
					uint pat_seed = seed + s_off + (uint)(ins.aux >> 3);
					Vec4f wg = tile_mode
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
					};
					if (ins.target >= 0 && ins.target < (int)TEX_VM_PREG_CAP)
					{
						vm.pregs[ins.target] = pat;
					}
					else if (vm.sp < (int)TEX_VM_STACK_CAP)
					{
						vm.sstack[vm.sp++] = pattern_field_value(&pat, ins.aux & 7);
					}
				}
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
				if (vm.sp >= 2)
				{
					vm.sp--;
					uint s_off = (uint)math::max(0.0f, math::round(vm.sstack[vm.sp]));
					uint s = seed + s_off + (uint)ins.aux;
					float sc = vm.sstack[vm.sp - 1];
					vm.sstack[vm.sp - 1] = tile_mode
						? kmath::perlin3_01_tile(cur_pos, sc, s)
						: kmath::perlin3_01(cur_pos * sc, s);
				}
			case NOISE_FBM:
				if (vm.sp >= 3)
				{
					vm.sp -= 2;
					uint s_off = (uint)math::max(0.0f, math::round(vm.sstack[vm.sp + 1]));
					uint s = seed + s_off + (uint)ins.aux;
					float sc = vm.sstack[vm.sp - 1];
					int oct = (int)math::round(vm.sstack[vm.sp]);
					vm.sstack[vm.sp - 1] = tile_mode
						? kmath::fbm3_tile(cur_pos, sc, oct, s)
						: kmath::fbm3(cur_pos * sc, oct, s);
				}
			case NOISE_RIDGED:
				if (vm.sp >= 3)
				{
					vm.sp -= 2;
					uint s_off = (uint)math::max(0.0f, math::round(vm.sstack[vm.sp + 1]));
					uint s = seed + s_off + (uint)ins.aux;
					float sc = vm.sstack[vm.sp - 1];
					int oct = (int)math::round(vm.sstack[vm.sp]);
					vm.sstack[vm.sp - 1] = tile_mode
						? kmath::ridged3_tile(cur_pos, sc, oct, s)
						: kmath::ridged3(cur_pos * sc, oct, s);
				}
			case NOISE_WARPED:
				if (vm.sp >= 3)
				{
					vm.sp -= 2;
					uint s_off = (uint)math::max(0.0f, math::round(vm.sstack[vm.sp + 1]));
					uint s = seed + s_off + (uint)ins.aux;
					float sc = vm.sstack[vm.sp - 1];
					float w = vm.sstack[vm.sp];
					vm.sstack[vm.sp - 1] = tile_mode
						? kmath::warped_fbm3_tile(cur_pos, sc, w, s)
						: kmath::warped_fbm3(cur_pos * sc, w, 4, s);
				}
			case NOISE_WORLEY:
				if (vm.sp >= 2)
				{
					vm.sp--;
					uint s_off = (uint)math::max(0.0f, math::round(vm.sstack[vm.sp]));
					uint s = seed + s_off + (uint)ins.aux;
					float sc = vm.sstack[vm.sp - 1];
					vm.sstack[vm.sp - 1] = tile_mode
						? kmath::worley3_tile(cur_pos, sc, s).x
						: kmath::worley3(cur_pos * sc, s).x;
				}
			case NOISE_WORLEY_EDGE:
				if (vm.sp >= 2)
				{
					vm.sp--;
					uint s_off = (uint)math::max(0.0f, math::round(vm.sstack[vm.sp]));
					uint s = seed + s_off + (uint)ins.aux;
					float sc = vm.sstack[vm.sp - 1];
					vm.sstack[vm.sp - 1] = tile_mode
						? kmath::worley_edge3_tile(cur_pos, sc, s)
						: kmath::worley_edge3(cur_pos * sc, s);
				}
			case NOISE_BRUSHED:
				if (vm.sp >= 4)
				{
					vm.sp -= 3;
					int b = vm.sp - 1;
					uint s_off = (uint)math::max(0.0f, math::round(vm.sstack[b + 3]));
					uint s = seed + s_off + (uint)ins.aux;
					Vec3f sc = { vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2] };
					vm.sstack[b] = tile_mode
						? kmath::brushed3_tile(cur_pos, sc, s)
						: kmath::brushed3(cur_pos, sc, s);
				}
			case NOISE_SCRATCHES:
				if (vm.sp >= 2)
				{
					vm.sp--;
					uint s_off = (uint)math::max(0.0f, math::round(vm.sstack[vm.sp]));
					uint s = seed + s_off + (uint)ins.aux;
					float sc = vm.sstack[vm.sp - 1];
					vm.sstack[vm.sp - 1] = tile_mode
						? kmath::scratches3_tile(cur_pos, sc, s)
						: kmath::scratches3(cur_pos, sc, s);
				}
			case NOISE_DRIPS:
				if (vm.sp >= 3)
				{
					vm.sp -= 2;
					uint s_off = (uint)math::max(0.0f, math::round(vm.sstack[vm.sp + 1]));
					uint s = seed + s_off + (uint)ins.aux;
					float sc = vm.sstack[vm.sp - 1];
					float len_v = vm.sstack[vm.sp];
					vm.sstack[vm.sp - 1] = tile_mode
						? kmath::drips3_tile(cur_pos, sc, len_v, s)
						: kmath::drips3(cur_pos, sc, len_v, s);
				}
			case NOISE_CELL_ID:
				if (vm.sp >= 2)
				{
					vm.sp--;
					uint s_off = (uint)math::max(0.0f, math::round(vm.sstack[vm.sp]));
					uint s = seed + s_off + (uint)ins.aux;
					float sc = vm.sstack[vm.sp - 1];
					vm.sstack[vm.sp - 1] = tile_mode
						? kmath::worley_cell3_tile(cur_pos, sc, s).y
						: kmath::worley_cell3(cur_pos * sc, s).y;
				}
			case NOISE_FBM_ANISO:
				if (vm.sp >= 5)
				{
					vm.sp -= 4;
					int b = vm.sp - 1;
					uint s_off = (uint)math::max(0.0f, math::round(vm.sstack[b + 4]));
					uint s = seed + s_off + (uint)ins.aux;
					Vec3f sc = { vm.sstack[b + 0], vm.sstack[b + 1], vm.sstack[b + 2] };
					int oct = (int)math::round(vm.sstack[b + 3]);
					vm.sstack[b] = tile_mode
						? kmath::fbm_aniso3_tile(cur_pos, sc, oct, s)
						: kmath::fbm_aniso3(cur_pos, sc, oct, s);
				}
			case NOISE_HAMMERED:
				if (vm.sp >= 3)
				{
					vm.sp -= 2;
					int b = vm.sp - 1;
					uint s_off = (uint)math::max(0.0f, math::round(vm.sstack[b + 2]));
					uint s = seed + s_off + (uint)ins.aux;
					vm.sstack[b] = tile_mode
						? kmath::hammered3_tile(cur_pos, vm.sstack[b + 0], vm.sstack[b + 1], s)
						: kmath::hammered3(cur_pos, vm.sstack[b + 0], vm.sstack[b + 1], s);
				}
			case NOISE_MICRO_PITTING:
				if (vm.sp >= 3)
				{
					vm.sp -= 2;
					int b = vm.sp - 1;
					uint s_off = (uint)math::max(0.0f, math::round(vm.sstack[b + 2]));
					uint s = seed + s_off + (uint)ins.aux;
					vm.sstack[b] = tile_mode
						? kmath::micro_pitting3_tile(cur_pos, vm.sstack[b + 0], vm.sstack[b + 1], s)
						: kmath::micro_pitting3(cur_pos, vm.sstack[b + 0], vm.sstack[b + 1], s);
				}
			case NOISE_GRUNGE:
				if (vm.sp >= 2)
				{
					vm.sp--;
					uint s_off = (uint)math::max(0.0f, math::round(vm.sstack[vm.sp]));
					uint s = seed + s_off + (uint)ins.aux;
					float sc = vm.sstack[vm.sp - 1];
					vm.sstack[vm.sp - 1] = tile_mode
						? kmath::grunge_stains3_tile(cur_pos, sc, s)
						: kmath::grunge_stains3(cur_pos, sc, s);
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
						vm.cstack[vm.csp++] = sample_tex_image(&images[ins.target], cur_pos, ctx.normal, ctx.u, ctx.v, sc, ins.aux);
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

fn Vec4f eval_color_ref(TexProgram* prog, TexExprRef ref, EvalCtx* ctx, TexVmState* vm, Vec4f def_val) @private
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

fn void run_setup_ops(TexProgram* prog, sz count, EvalCtx* ctx, TexVmState* vm) @local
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

fn void blend_emissive_hdr(PbrSample* s, Vec3f col, float strength, float mask) @private @inline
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
	uint out_reg = self.output_mat_reg < (uint)TEX_VM_MREG_CAP ? self.output_mat_reg : 0u;
	vm.mregs[0] = default_pbr_sample();
	if (out_reg != 0u) vm.mregs[out_reg] = default_pbr_sample();

	run_setup_ops(self, self.setup_ops.len(), ctx, &vm);

	TexLayer[] layers = self.layers.array_view();
	TexImage[] images = self.images.array_view();
	uint seed = self.seed;

	foreach (&layer : layers)
	{
		uint dst_idx = layer.dst_mat_reg < (uint)TEX_VM_MREG_CAP ? layer.dst_mat_reg : 0u;
		PbrSample* s = &vm.mregs[dst_idx];

		switch (layer.kind)
		{
			case BASE_PBR:
				*s = default_pbr_sample();
				Vec4f base_c = eval_color_val(self, &layer.color_a, ctx, &vm, { 0.78f, 0.78f, 0.80f, 1.0f });
				s.albedo = clamp_rgb({ base_c.x, base_c.y, base_c.z });
				s.alpha = layer.alpha.valid
					? math::clamp(eval_scalar_ref(self, layer.alpha, ctx, &vm, 1.0f), 0.0f, 1.0f)
					: math::clamp(base_c.w, 0.0f, 1.0f);
				s.roughness = math::clamp(eval_scalar_ref(self, layer.rough_a, ctx, &vm, 0.55f), 0.02f, 1.0f);
				s.metallic = math::clamp(eval_scalar_ref(self, layer.metal, ctx, &vm, 0.0f), 0.0f, 1.0f);
				s.ao = math::clamp(eval_scalar_ref(self, layer.ao, ctx, &vm, 1.0f), 0.0f, 1.0f);
				s.height = eval_scalar_ref(self, layer.height, ctx, &vm, 0.0f) + eval_scalar_ref(self, layer.bump, ctx, &vm, 0.0f);
				s.detail_bump = eval_scalar_ref(self, layer.detail_bump, ctx, &vm, 0.0f);
				s.normal_strength = math::clamp(eval_scalar_ref(self, layer.normal_strength, ctx, &vm, 1.0f), 0.0f, 8.0f);
				s.emissive = { 0, 0, 0 };
				s.emissive_strength = 0.0f;
				if (layer.color_b.valid)
				{
					Vec4f ec = eval_color_val(self, &layer.color_b, ctx, &vm, { 0, 0, 0, 1 });
					float es = eval_scalar_ref(self, layer.emissive_strength, ctx, &vm, 1.0f);
					blend_emissive_hdr(s, { ec.x, ec.y, ec.z }, es, 1.0f);
				}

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
				*s = vm.mregs[src_idx];

			case MAT_BLEND:
				uint src_idx = layer.src_mat_reg < (uint)TEX_VM_MREG_CAP ? layer.src_mat_reg : 0u;
				PbrSample src = vm.mregs[src_idx];
				float raw_m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f)
					* math::clamp(eval_scalar_ref(self, layer.opacity, ctx, &vm, 1.0f), 0.0f, 1.0f);
				if (raw_m <= 1e-6f) break;

				float w = raw_m;
				if (layer.use_height_blend)
				{
					float hc = math::clamp(eval_scalar_ref(self, layer.height_contrast, ctx, &vm, 0.75f), 0.0f, 1.0f);
					float ho = eval_scalar_ref(self, layer.height_offset, ctx, &vm, 0.0f);
					w = height_blend_weight(s.height, src.height, raw_m, hc, ho);
				}
				if (w <= 1e-6f) break;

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
				blend_emissive_hdr(s, src.emissive, src.emissive_strength, w);

			case LAYER:
				float raw_m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f)
					* math::clamp(eval_scalar_ref(self, layer.opacity, ctx, &vm, 1.0f), 0.0f, 1.0f);
				if (raw_m <= 1e-6f) break;

				bool has_h = layer.height.valid;
				bool has_b = layer.bump.valid;
				float top_h = has_h ? eval_scalar_ref(self, layer.height, ctx, &vm, s.height) : s.height;
				float bump_val = has_b ? eval_scalar_ref(self, layer.bump, ctx, &vm, 0.0f) : 0.0f;
				float cmp_h = has_h ? (top_h + bump_val) : (s.height + bump_val);

				float w = raw_m;
				if (layer.use_height_blend)
				{
					float hc = math::clamp(eval_scalar_ref(self, layer.height_contrast, ctx, &vm, 0.75f), 0.0f, 1.0f);
					float ho = eval_scalar_ref(self, layer.height_offset, ctx, &vm, 0.0f);
					w = height_blend_weight(s.height, cmp_h, raw_m, hc, ho);
				}
				if (w <= 1e-6f) break;

				if (layer.color_a.valid)
				{
					Vec4f c = eval_color_val(self, &layer.color_a, ctx, &vm, { s.albedo.x, s.albedo.y, s.albedo.z, s.alpha });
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
					float top_r = math::clamp(eval_scalar_ref(self, layer.rough_a, ctx, &vm, s.roughness), 0.02f, 1.0f);
					float blended_r = blend_scalar(layer.rough_blend, s.roughness, top_r);
					s.roughness = math::clamp(kmath::lerp_f(s.roughness, blended_r, w), 0.02f, 1.0f);
				}
				if (layer.metal.valid)
				{
					float met = math::clamp(eval_scalar_ref(self, layer.metal, ctx, &vm, s.metallic), 0.0f, 1.0f);
					s.metallic = kmath::lerp_f(s.metallic, met, w);
				}
				if (has_h)
				{
					s.height = apply_height_blend(layer.height_blend, s.height, top_h, w);
				}
				if (has_b)
				{
					s.height += bump_val * w;
				}
				if (layer.detail_bump.valid)
				{
					s.detail_bump += eval_scalar_ref(self, layer.detail_bump, ctx, &vm, 0.0f) * w;
				}
				if (layer.normal_strength.valid)
				{
					float ns = math::clamp(eval_scalar_ref(self, layer.normal_strength, ctx, &vm, s.normal_strength), 0.0f, 8.0f);
					s.normal_strength = kmath::lerp_f(s.normal_strength, ns, w);
				}
				if (layer.alpha.valid)
				{
					float a = math::clamp(eval_scalar_ref(self, layer.alpha, ctx, &vm, s.alpha), 0.0f, 1.0f);
					s.alpha = kmath::lerp_f(s.alpha, a, w);
				}
				if (layer.ao.valid)
				{
					float ao_v = math::clamp(eval_scalar_ref(self, layer.ao, ctx, &vm, s.ao), 0.0f, 1.0f);
					s.ao = kmath::lerp_f(s.ao, ao_v, w);
				}
				if (layer.color_b.valid)
				{
					Vec4f ec = eval_color_val(self, &layer.color_b, ctx, &vm, { 0, 0, 0, 1 });
					float es = eval_scalar_ref(self, layer.emissive_strength, ctx, &vm, 1.0f);
					blend_emissive_hdr(s, { ec.x, ec.y, ec.z }, es, w);
				}

			case BUMP:
				float m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f);
				float amt = eval_scalar_ref(self, layer.bump, ctx, &vm, 0.0f);
				s.height += amt * m;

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
				if (layer.bump.valid)
				{
					s.height += eval_scalar_ref(self, layer.bump, ctx, &vm, 0.0f) * m;
				}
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
				Vec3f col_a = { ca.x, ca.y, ca.z };
				Vec3f col_b = { cb.x, cb.y, cb.z };
				Vec3f w_col = col_b.lerp(col_a, tw.strand_a) * tw.shade;

				float ra = math::clamp(eval_scalar_ref(self, layer.rough_a, ctx, &vm, 0.22f), 0.02f, 1.0f);
				float rb = math::clamp(eval_scalar_ref(self, layer.rough_b, ctx, &vm, 0.38f), 0.02f, 1.0f);
				float w_rough = kmath::lerp_f(rb, ra, tw.strand_a);
				float w_metal = math::clamp(eval_scalar_ref(self, layer.metal, ctx, &vm, 0.12f), 0.0f, 1.0f);
				float w_bump = eval_scalar_ref(self, layer.bump, ctx, &vm, 0.14f);

				s.albedo = s.albedo.lerp(clamp_rgb(w_col), m);
				s.roughness = kmath::lerp_f(s.roughness, w_rough, m);
				s.metallic = kmath::lerp_f(s.metallic, w_metal, m);
				s.height += (tw.height - 0.5f) * w_bump * m;

			case CHECKER:
				float m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				float sc = math::max(1e-4f, eval_scalar_ref(self, layer.scale, ctx, &vm, 8.0f));
				int cx = (int)math::floor(ctx.pos.x * sc);
				int cy = (int)math::floor(ctx.pos.y * sc);
				int cz = (int)math::floor(ctx.pos.z * sc);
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
				float m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				float sc = math::max(1e-4f, eval_scalar_ref(self, layer.scale, ctx, &vm, 6.0f));
				float mortar = eval_scalar_ref(self, layer.param_a, ctx, &vm, 0.08f);
				float vary = math::clamp(eval_scalar_ref(self, layer.vary, ctx, &vm, 0.08f), 0.0f, 1.0f);
				BrickSample br = eval_bricks_3d(ctx.pos, ctx.normal, sc, mortar, seed + 131u);

				Vec4f bc = eval_color_val(self, &layer.color_a, ctx, &vm, { 0.56f, 0.24f, 0.18f, 1.0f });
				Vec4f mc = eval_color_val(self, &layer.color_b, ctx, &vm, { 0.62f, 0.60f, 0.55f, 1.0f });
				float grain = kmath::fbm3(ctx.pos * (sc * 2.2f), 3, seed + 173u);

				float v_tint = vary * 1.5f;
				Vec3f tint_cool = { 1.0f - v_tint, 1.0f - v_tint * 0.80f, 1.0f - v_tint * 0.45f };
				Vec3f tint_warm = { 1.0f + v_tint, 1.0f + v_tint * 0.45f, 1.0f - v_tint * 0.35f };
				Vec3f tint = tint_cool.lerp(tint_warm, br.tint);
				float block_luma = 1.0f + (br.relief_var - 0.5f) * 2.0f * vary;
				Vec3f brick_col = (Vec3f){ bc.x, bc.y, bc.z } * tint * block_luma * (0.90f + 0.20f * grain);
				Vec3f mortar_col = (Vec3f){ mc.x, mc.y, mc.z } * (0.90f + 0.18f * grain);
				Vec3f final_col = mortar_col.lerp(brick_col, br.brick_mask);

				float br_rough = math::clamp(eval_scalar_ref(self, layer.rough_a, ctx, &vm, 0.84f), 0.02f, 1.0f);
				float rough_mod = (br.rough_var - 0.5f) * 2.0f * vary;
				float r_brick = math::clamp(br_rough * (0.94f + 0.12f * (1.0f - grain)) + rough_mod, 0.02f, 1.0f);
				float r_out = kmath::lerp_f(math::min(1.0f, br_rough + 0.10f), r_brick, br.brick_mask);
				float b_amt = eval_scalar_ref(self, layer.bump, ctx, &vm, 0.18f);
				float block_relief = ((br.relief_var - 0.5f) * 0.8f * br.height + br.face_tilt * 0.45f) * vary;

				s.albedo = s.albedo.lerp(clamp_rgb(final_col), m);
				s.roughness = kmath::lerp_f(s.roughness, math::clamp(r_out, 0.02f, 1.0f), m);
				if (layer.metal.valid)
				{
					float met = math::clamp(eval_scalar_ref(self, layer.metal, ctx, &vm, s.metallic), 0.0f, 1.0f);
					s.metallic = kmath::lerp_f(s.metallic, met * br.brick_mask, m);
				}
				s.height += ((br.height - 0.5f) * b_amt + block_relief * b_amt + (grain - 0.5f) * b_amt * 0.18f) * m;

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
					float r_hex = kmath::lerp_f(0.85f, r_panel, hx.panel_mask);
					s.roughness = kmath::lerp_f(s.roughness, r_hex, m);
				}
				if (layer.metal.valid)
				{
					float met = math::clamp(eval_scalar_ref(self, layer.metal, ctx, &vm, s.metallic), 0.0f, 1.0f);
					s.metallic = kmath::lerp_f(s.metallic, met * hx.panel_mask, m);
				}
				float b_amt = eval_scalar_ref(self, layer.bump, ctx, &vm, 0.16f);
				s.height += (hx.height - 0.5f) * b_amt * m;

			case PANEL_LINES:
				float base_m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f);
				if (base_m <= 1e-6f) break;
				float sc = math::max(1e-4f, eval_scalar_ref(self, layer.scale, ctx, &vm, 3.0f));
				float width = eval_scalar_ref(self, layer.param_a, ctx, &vm, 0.02f);
				float depth = eval_scalar_ref(self, layer.bump, ctx, &vm, 0.18f);
				float vary = math::clamp(eval_scalar_ref(self, layer.vary, ctx, &vm, 0.05f), 0.0f, 1.0f);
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

				if (seam <= 1e-6f) break;

				s.height -= depth * seam;
				if (layer.color_a.valid)
				{
					Vec4f sc_col = eval_color_val(self, &layer.color_a, ctx, &vm, { 0.05f, 0.05f, 0.06f, 1.0f });
					s.albedo = s.albedo.lerp(clamp_rgb({ sc_col.x, sc_col.y, sc_col.z }), seam);
				}
				else
				{
					s.albedo = s.albedo.lerp(s.albedo * 0.30f, seam);
				}
				if (layer.rough_a.valid)
				{
					float r = math::clamp(eval_scalar_ref(self, layer.rough_a, ctx, &vm, 0.85f), 0.02f, 1.0f);
					s.roughness = kmath::lerp_f(s.roughness, r, seam);
				}
				else
				{
					s.roughness = kmath::lerp_f(s.roughness, 0.88f, seam * 0.6f);
				}
				if (layer.metal.valid)
				{
					float met = math::clamp(eval_scalar_ref(self, layer.metal, ctx, &vm, 0.0f), 0.0f, 1.0f);
					s.metallic = kmath::lerp_f(s.metallic, met, seam);
				}
				s.ao *= math::clamp(1.0f - 0.40f * seam, 0.0f, 1.0f);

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

			case IMAGE:
				float base_m = math::clamp(eval_scalar_ref(self, layer.mask, ctx, &vm, 1.0f), 0.0f, 1.0f);
				if (base_m <= 1e-6f) break;
				if (layer.image_idx >= images.len) break;
				float sc = math::max(1e-4f, eval_scalar_ref(self, layer.scale, ctx, &vm, 1.0f));
				float str = math::clamp(eval_scalar_ref(self, layer.strength, ctx, &vm, 1.0f), 0.0f, 1.0f);

				Vec4f sampled = sample_tex_image(&images[layer.image_idx], ctx.pos, ctx.normal, ctx.u, ctx.v, sc, 0);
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
		}
	}

	PbrSample out = vm.mregs[out_reg];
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
	return out;
}
