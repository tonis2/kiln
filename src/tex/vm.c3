<*
 Zero-allocation Tex-Pipe bytecode VM and `.kiln` material compiler.

 Compiles `.kiln` procedural material pipe expressions into a flat instruction buffer
 (`code`) and ordered layer stack (`layers`). Evaluation runs purely on a fixed 32-float
 stack with zero heap allocations, making it safe to call from multi-threaded scanline
 synthesizers.
*>
module kiln::tex;

import std::collections::list;
import std::io::file;
import std::io::path;
import std::math;
import std::math::vector;
import image;
import image::jpeg;
import image::png;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;

<* Returned when a Tex-Pipe AST expression is malformed, references unknown names, or overflows VM stack depth. *>
excuse TEX_COMPILE_ERROR;

<* Maximum operand stack depth permitted for compiled scalar expressions. *>
const sz TEX_VM_STACK_CAP = 32;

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

<* Stack-machine bytecode opcodes for scalar expressions in Tex-Pipe arguments. *>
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
	LOAD_AO,
	LOAD_EDGE_WEAR,
	LOAD_CAVITY,
	LOAD_CURVATURE,
	LOAD_U,
	LOAD_V,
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
}

<* Single bytecode instruction stored in `TexProgram.code`. *>
struct TexExprOp
{
	<* Instruction opcode. *>
	TexOpKind op;
	<* Immediate float payload for `PUSH_CONST`. *>
	float imm;
	<* Absolute jump target index in `TexProgram.code` for control-flow instructions. *>
	int target;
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
	<* True when the literal or binding supplied an explicit alpha channel. *>
	bool has_alpha;
	<* True when any component depends on runtime `EvalCtx`. *>
	bool is_dynamic;
	<* Static color value when `!is_dynamic`. *>
	Vec4f const_color;
	<* Dynamic channel expressions when `is_dynamic` is true. *>
	TexExprRef r;
	TexExprRef g;
	TexExprRef b;
	TexExprRef a;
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
}

<* Single compiled stage in a `TexProgram` pipeline. *>
struct TexLayer
{
	<* Stage kind. *>
	TexLayerKind kind;
	<* Preset base configuration when `kind == BASE_PRESET`. *>
	PresetParams preset;
	<* Stripe axis when `kind == STRIPE`. *>
	TexStripeAxis stripe_axis;
	<* Primary color (base, layer, brick, hex, panel, emissive, or color_a). *>
	TexColorVal color_a;
	<* Secondary color (`color_b`, `mortar_color`, `gap_color`, or `pbr.emissive`). *>
	TexColorVal color_b;
	<* Per-layer blend mask expression (defaults to `1.0`). *>
	TexExprRef mask;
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

<* Compiled zero-allocation procedural PBR shader program. *>
struct TexProgram
{
	<* Allocator owning `code`, `layers`, and `images`. *>
	Allocator allocator;
	<* Flat bytecode buffer referenced by layer `TexExprRef` slices. *>
	List {TexExprOp} code;
	<* Ordered base and pipeline stages evaluated sequentially. *>
	List {TexLayer} layers;
	<* Owned 8-bit RGBA images referenced by `IMAGE` pipeline stages. *>
	List {TexImage} images;
	<* Global noise seed used by 3D noise instructions. *>
	uint seed;
	<* True when output varies across 3D position/surface maps; false for flat constant PBR. *>
	bool is_procedural;
}

<*
 Initialize an empty `TexProgram` owned by `allocator`.

 @param [&out] self : "Program to initialize"
 @param [&inout] allocator : "Owner allocator for bytecode, layers, and images"
*>
fn void TexProgram.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.code.init(allocator);
	self.layers.init(allocator);
	self.images.init(allocator);
}

<*
 Release bytecode, layer, and image buffers owned by `self`.

 @param [&inout] self : "Program to free"
*>
fn void TexProgram.free(&self)
{
	if (self.allocator == null) return;
	self.code.free();
	self.layers.free();
	foreach (&img : self.images) img.free();
	self.images.free();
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
	copy.seed = self.seed;
	copy.is_procedural = self.is_procedural;
	if (self.code.len() > 0) copy.code.push_all(self.code.array_view());
	if (self.layers.len() > 0) copy.layers.push_all(self.layers.array_view());
	foreach (&img : self.images) copy.images.push(img.clone(allocator));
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

// --- Zero-allocation VM runtime evaluator ---

fn float eval_bytecode(TexExprOp[] code, uint start, uint len, EvalCtx* ctx, uint seed) @private
{
	float[TEX_VM_STACK_CAP] stack;
	sz sp = 0;
	sz pc = (sz)start;
	sz end = pc + (sz)len;

	while (pc < end)
	{
		TexExprOp ins = code[pc++];
		switch (ins.op)
		{
			case PUSH_CONST:
				if (sp < TEX_VM_STACK_CAP) stack[sp++] = ins.imm;
			case LOAD_X:
				if (sp < TEX_VM_STACK_CAP) stack[sp++] = ctx.pos.x;
			case LOAD_Y:
				if (sp < TEX_VM_STACK_CAP) stack[sp++] = ctx.pos.y;
			case LOAD_Z:
				if (sp < TEX_VM_STACK_CAP) stack[sp++] = ctx.pos.z;
			case LOAD_BX:
				if (sp < TEX_VM_STACK_CAP) stack[sp++] = ctx.bbox.x;
			case LOAD_BY:
				if (sp < TEX_VM_STACK_CAP) stack[sp++] = ctx.bbox.y;
			case LOAD_BZ:
				if (sp < TEX_VM_STACK_CAP) stack[sp++] = ctx.bbox.z;
			case LOAD_NX:
				if (sp < TEX_VM_STACK_CAP) stack[sp++] = ctx.normal.x;
			case LOAD_NY:
				if (sp < TEX_VM_STACK_CAP) stack[sp++] = ctx.normal.y;
			case LOAD_NZ:
				if (sp < TEX_VM_STACK_CAP) stack[sp++] = ctx.normal.z;
			case LOAD_AO:
				if (sp < TEX_VM_STACK_CAP) stack[sp++] = ctx.ao;
			case LOAD_EDGE_WEAR:
				if (sp < TEX_VM_STACK_CAP) stack[sp++] = ctx.edge_wear;
			case LOAD_CAVITY:
				if (sp < TEX_VM_STACK_CAP) stack[sp++] = ctx.cavity;
			case LOAD_CURVATURE:
				if (sp < TEX_VM_STACK_CAP) stack[sp++] = ctx.curvature;
			case LOAD_U:
				if (sp < TEX_VM_STACK_CAP) stack[sp++] = ctx.u;
			case LOAD_V:
				if (sp < TEX_VM_STACK_CAP) stack[sp++] = ctx.v;
			case ADD:
				if (sp >= 2) { sp--; stack[sp - 1] += stack[sp]; }
			case SUB:
				if (sp >= 2) { sp--; stack[sp - 1] -= stack[sp]; }
			case MUL:
				if (sp >= 2) { sp--; stack[sp - 1] *= stack[sp]; }
			case DIV:
				if (sp >= 2)
				{
					sp--;
					float d = stack[sp];
					stack[sp - 1] = math::abs(d) > 1e-12f ? stack[sp - 1] / d : 0.0f;
				}
			case MOD:
				if (sp >= 2)
				{
					sp--;
					float d = stack[sp];
					float a = stack[sp - 1];
					stack[sp - 1] = math::abs(d) > 1e-12f ? a - math::floor(a / d) * d : 0.0f;
				}
			case NEG:
				if (sp >= 1) stack[sp - 1] = -stack[sp - 1];
			case NOT:
				if (sp >= 1) stack[sp - 1] = stack[sp - 1] == 0.0f ? 1.0f : 0.0f;
			case BOOLIFY:
				if (sp >= 1) stack[sp - 1] = stack[sp - 1] != 0.0f ? 1.0f : 0.0f;
			case EQ:
				if (sp >= 2) { sp--; stack[sp - 1] = stack[sp - 1] == stack[sp] ? 1.0f : 0.0f; }
			case NE:
				if (sp >= 2) { sp--; stack[sp - 1] = stack[sp - 1] != stack[sp] ? 1.0f : 0.0f; }
			case LT:
				if (sp >= 2) { sp--; stack[sp - 1] = stack[sp - 1] < stack[sp] ? 1.0f : 0.0f; }
			case LE:
				if (sp >= 2) { sp--; stack[sp - 1] = stack[sp - 1] <= stack[sp] ? 1.0f : 0.0f; }
			case GT:
				if (sp >= 2) { sp--; stack[sp - 1] = stack[sp - 1] > stack[sp] ? 1.0f : 0.0f; }
			case GE:
				if (sp >= 2) { sp--; stack[sp - 1] = stack[sp - 1] >= stack[sp] ? 1.0f : 0.0f; }
			case JUMP_IF_FALSE:
				if (sp >= 1)
				{
					sp--;
					if (stack[sp] == 0.0f) pc = (sz)ins.target;
				}
			case JUMP_IF_TRUE:
				if (sp >= 1)
				{
					sp--;
					if (stack[sp] != 0.0f) pc = (sz)ins.target;
				}
			case JUMP:
				pc = (sz)ins.target;
			case FN_SIN:
				if (sp >= 1) stack[sp - 1] = math::sin(stack[sp - 1]);
			case FN_COS:
				if (sp >= 1) stack[sp - 1] = math::cos(stack[sp - 1]);
			case FN_ABS:
				if (sp >= 1) stack[sp - 1] = math::abs(stack[sp - 1]);
			case FN_SQRT:
				if (sp >= 1) stack[sp - 1] = math::sqrt(math::max(0.0f, stack[sp - 1]));
			case FN_FLOOR:
				if (sp >= 1) stack[sp - 1] = math::floor(stack[sp - 1]);
			case FN_CEIL:
				if (sp >= 1) stack[sp - 1] = math::ceil(stack[sp - 1]);
			case FN_FRACT:
				if (sp >= 1) stack[sp - 1] = kmath::fract_f(stack[sp - 1]);
			case FN_POW:
				if (sp >= 2)
				{
					sp--;
					float a = stack[sp - 1];
					float b = stack[sp];
					if (b == 0.0f)
					{
						stack[sp - 1] = 1.0f;
					}
					else if ((a < 0.0f && b != math::floor(b)) || (a == 0.0f && b < 0.0f))
					{
						stack[sp - 1] = 0.0f;
					}
					else
					{
						stack[sp - 1] = math::pow(a, b);
					}
				}
			case FN_MIN:
				if (sp >= 2) { sp--; stack[sp - 1] = math::min(stack[sp - 1], stack[sp]); }
			case FN_MAX:
				if (sp >= 2) { sp--; stack[sp - 1] = math::max(stack[sp - 1], stack[sp]); }
			case FN_STEP:
				if (sp >= 2) { sp--; stack[sp - 1] = kmath::step_f(stack[sp - 1], stack[sp]); }
			case FN_CLAMP:
				if (sp >= 3)
				{
					sp -= 2;
					float lo = stack[sp];
					float hi = stack[sp + 1];
					if (lo > hi) { float tmp = lo; lo = hi; hi = tmp; }
					stack[sp - 1] = math::clamp(stack[sp - 1], lo, hi);
				}
			case FN_LERP:
				if (sp >= 3)
				{
					sp -= 2;
					stack[sp - 1] = kmath::lerp_f(stack[sp - 1], stack[sp], stack[sp + 1]);
				}
			case FN_SMOOTHSTEP:
				if (sp >= 3)
				{
					sp -= 2;
					stack[sp - 1] = kmath::smoothstep_f(stack[sp - 1], stack[sp], stack[sp + 1]);
				}
			case NOISE_PERLIN:
				if (sp >= 1) stack[sp - 1] = kmath::perlin3_01(ctx.pos * stack[sp - 1], seed);
			case NOISE_FBM:
				if (sp >= 2)
				{
					sp--;
					stack[sp - 1] = kmath::fbm3(ctx.pos * stack[sp - 1], (int)math::round(stack[sp]), seed);
				}
			case NOISE_RIDGED:
				if (sp >= 2)
				{
					sp--;
					stack[sp - 1] = kmath::ridged3(ctx.pos * stack[sp - 1], (int)math::round(stack[sp]), seed);
				}
			case NOISE_WARPED:
				if (sp >= 2)
				{
					sp--;
					stack[sp - 1] = kmath::warped_fbm3(ctx.pos * stack[sp - 1], stack[sp], 4, seed);
				}
			case NOISE_WORLEY:
				if (sp >= 1) stack[sp - 1] = kmath::worley3(ctx.pos * stack[sp - 1], seed).x;
			case NOISE_WORLEY_EDGE:
				if (sp >= 1) stack[sp - 1] = kmath::worley_edge3(ctx.pos * stack[sp - 1], seed);
			case NOISE_BRUSHED:
				if (sp >= 3)
				{
					sp -= 2;
					stack[sp - 1] = kmath::brushed3(ctx.pos, { stack[sp - 1], stack[sp], stack[sp + 1] }, seed);
				}
			case NOISE_SCRATCHES:
				if (sp >= 1) stack[sp - 1] = kmath::scratches3(ctx.pos, stack[sp - 1], seed);
			case NOISE_DRIPS:
				if (sp >= 3)
				{
					sp -= 2;
					uint s_off = (uint)math::max(0.0f, math::round(stack[sp + 1]));
					stack[sp - 1] = kmath::drips3(ctx.pos, stack[sp - 1], stack[sp], seed + s_off);
				}
			case NOISE_CELL_ID:
				if (sp >= 2)
				{
					sp--;
					uint s_off = (uint)math::max(0.0f, math::round(stack[sp]));
					stack[sp - 1] = kmath::worley_cell3(ctx.pos * stack[sp - 1], seed + s_off).y;
				}
		}
	}

	float result = sp > 0 ? stack[sp - 1] : 0.0f;
	return math::is_finite(result) ? result : 0.0f;
}

fn float eval_ref(TexExprOp[] code, TexExprRef ref, EvalCtx* ctx, uint seed, float def_val) @private @inline
{
	if (!ref.valid) return def_val;
	if (ref.is_const) return ref.const_val;
	return eval_bytecode(code, ref.start, ref.len, ctx, seed);
}

fn Vec4f eval_color_val(TexExprOp[] code, TexColorVal* cv, EvalCtx* ctx, uint seed, Vec4f def_val) @private @inline
{
	if (!cv.valid) return def_val;
	if (!cv.is_dynamic) return cv.const_color;
	return {
		math::clamp(eval_ref(code, cv.r, ctx, seed, def_val.x), 0.0f, 1.0f),
		math::clamp(eval_ref(code, cv.g, ctx, seed, def_val.y), 0.0f, 1.0f),
		math::clamp(eval_ref(code, cv.b, ctx, seed, def_val.z), 0.0f, 1.0f),
		cv.has_alpha ? math::clamp(eval_ref(code, cv.a, ctx, seed, def_val.w), 0.0f, 1.0f) : 1.0f,
	};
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
 Evaluate `self` at `ctx` with zero heap allocations.

 @param [&in] self : "Compiled texture program"
 @param [&in] ctx : "Per-texel 3D geometry and baked map sample"

 @return "Evaluated PBR sample with clamped physical ranges"
*>
fn PbrSample TexProgram.eval(&self, EvalCtx* ctx)
{
	PbrSample s = default_pbr_sample();
	TexExprOp[] code = self.code.array_view();
	TexLayer[] layers = self.layers.array_view();
	TexImage[] images = self.images.array_view();
	uint seed = self.seed;

	foreach (&layer : layers)
	{
		switch (layer.kind)
		{
			case BASE_PBR:
				Vec4f base_c = eval_color_val(code, &layer.color_a, ctx, seed, { 0.78f, 0.78f, 0.80f, 1.0f });
				s.albedo = clamp_rgb({ base_c.x, base_c.y, base_c.z });
				s.alpha = layer.alpha.valid
					? math::clamp(eval_ref(code, layer.alpha, ctx, seed, 1.0f), 0.0f, 1.0f)
					: math::clamp(base_c.w, 0.0f, 1.0f);
				s.roughness = math::clamp(eval_ref(code, layer.rough_a, ctx, seed, 0.55f), 0.02f, 1.0f);
				s.metallic = math::clamp(eval_ref(code, layer.metal, ctx, seed, 0.0f), 0.0f, 1.0f);
				s.ao = math::clamp(eval_ref(code, layer.ao, ctx, seed, 1.0f), 0.0f, 1.0f);
				s.height = eval_ref(code, layer.height, ctx, seed, 0.0f) + eval_ref(code, layer.bump, ctx, seed, 0.0f);
				s.emissive = { 0, 0, 0 };
				s.emissive_strength = 0.0f;
				if (layer.color_b.valid)
				{
					Vec4f ec = eval_color_val(code, &layer.color_b, ctx, seed, { 0, 0, 0, 1 });
					float es = eval_ref(code, layer.emissive_strength, ctx, seed, 1.0f);
					blend_emissive_hdr(&s, { ec.x, ec.y, ec.z }, es, 1.0f);
				}

			case BASE_PRESET:
				PresetParams pp = layer.preset;
				if (layer.color_a.valid)
				{
					Vec4f c = eval_color_val(code, &layer.color_a, ctx, seed, { pp.color.x, pp.color.y, pp.color.z, 1.0f });
					pp.has_color = true;
					pp.color = { c.x, c.y, c.z };
				}
				if (layer.scale.valid) pp.scale = eval_ref(code, layer.scale, ctx, seed, pp.scale);
				if (layer.param_b.valid) pp.rust = eval_ref(code, layer.param_b, ctx, seed, pp.rust);
				if (layer.param_c.valid) pp.wear = eval_ref(code, layer.param_c, ctx, seed, pp.wear);
				if (layer.param_d.valid) pp.grime = eval_ref(code, layer.param_d, ctx, seed, pp.grime);
				if (layer.param_e.valid) pp.scratches = eval_ref(code, layer.param_e, ctx, seed, pp.scratches);
				s = eval_preset(ctx, &pp);

			case LAYER:
				float m = math::clamp(eval_ref(code, layer.mask, ctx, seed, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				if (layer.color_a.valid)
				{
					Vec4f c = eval_color_val(code, &layer.color_a, ctx, seed, { s.albedo.x, s.albedo.y, s.albedo.z, s.alpha });
					s.albedo = s.albedo.lerp(clamp_rgb({ c.x, c.y, c.z }), m);
					if (layer.color_a.has_alpha && !layer.alpha.valid)
					{
						s.alpha = kmath::lerp_f(s.alpha, math::clamp(c.w, 0.0f, 1.0f), m);
					}
				}
				if (layer.rough_a.valid)
				{
					float r = math::clamp(eval_ref(code, layer.rough_a, ctx, seed, s.roughness), 0.02f, 1.0f);
					s.roughness = kmath::lerp_f(s.roughness, r, m);
				}
				if (layer.metal.valid)
				{
					float met = math::clamp(eval_ref(code, layer.metal, ctx, seed, s.metallic), 0.0f, 1.0f);
					s.metallic = kmath::lerp_f(s.metallic, met, m);
				}
				if (layer.height.valid)
				{
					float h = eval_ref(code, layer.height, ctx, seed, s.height);
					s.height = kmath::lerp_f(s.height, h, m);
				}
				if (layer.bump.valid)
				{
					s.height += eval_ref(code, layer.bump, ctx, seed, 0.0f) * m;
				}
				if (layer.alpha.valid)
				{
					float a = math::clamp(eval_ref(code, layer.alpha, ctx, seed, s.alpha), 0.0f, 1.0f);
					s.alpha = kmath::lerp_f(s.alpha, a, m);
				}
				if (layer.ao.valid)
				{
					float ao_v = math::clamp(eval_ref(code, layer.ao, ctx, seed, s.ao), 0.0f, 1.0f);
					s.ao = kmath::lerp_f(s.ao, ao_v, m);
				}
				if (layer.color_b.valid)
				{
					Vec4f ec = eval_color_val(code, &layer.color_b, ctx, seed, { 0, 0, 0, 1 });
					float es = eval_ref(code, layer.emissive_strength, ctx, seed, 1.0f);
					blend_emissive_hdr(&s, { ec.x, ec.y, ec.z }, es, m);
				}

			case BUMP:
				float m = math::clamp(eval_ref(code, layer.mask, ctx, seed, 1.0f), 0.0f, 1.0f);
				float amt = eval_ref(code, layer.bump, ctx, seed, 0.0f);
				s.height += amt * m;

			case STRIPE:
				float base_m = math::clamp(eval_ref(code, layer.mask, ctx, seed, 1.0f), 0.0f, 1.0f);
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
				float pos_c = eval_ref(code, layer.param_a, ctx, seed, 0.5f);
				float width = math::max(0.0f, eval_ref(code, layer.param_b, ctx, seed, 0.1f));
				float soft = math::max(1e-5f, eval_ref(code, layer.param_c, ctx, seed, 0.008f));
				float half_w = width * 0.5f;
				float dist = math::abs(coord - pos_c);
				float band = 1.0f - kmath::smoothstep_f(math::max(0.0f, half_w - soft), half_w + soft, dist);
				float m = math::clamp(band * base_m, 0.0f, 1.0f);
				if (m <= 1e-6f) break;

				if (layer.color_a.valid)
				{
					Vec4f c = eval_color_val(code, &layer.color_a, ctx, seed, { 1, 1, 1, 1 });
					s.albedo = s.albedo.lerp(clamp_rgb({ c.x, c.y, c.z }), m);
				}
				if (layer.rough_a.valid)
				{
					float r = math::clamp(eval_ref(code, layer.rough_a, ctx, seed, s.roughness), 0.02f, 1.0f);
					s.roughness = kmath::lerp_f(s.roughness, r, m);
				}
				if (layer.metal.valid)
				{
					float met = math::clamp(eval_ref(code, layer.metal, ctx, seed, s.metallic), 0.0f, 1.0f);
					s.metallic = kmath::lerp_f(s.metallic, met, m);
				}
				if (layer.bump.valid)
				{
					s.height += eval_ref(code, layer.bump, ctx, seed, 0.0f) * m;
				}
				if (layer.alpha.valid)
				{
					float a = math::clamp(eval_ref(code, layer.alpha, ctx, seed, s.alpha), 0.0f, 1.0f);
					s.alpha = kmath::lerp_f(s.alpha, a, m);
				}
				if (layer.color_b.valid)
				{
					Vec4f ec = eval_color_val(code, &layer.color_b, ctx, seed, { 0, 0, 0, 1 });
					float es = eval_ref(code, layer.emissive_strength, ctx, seed, 1.0f);
					blend_emissive_hdr(&s, { ec.x, ec.y, ec.z }, es, m);
				}

			case WEAVE:
				float m = math::clamp(eval_ref(code, layer.mask, ctx, seed, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				float sc = math::max(1e-4f, eval_ref(code, layer.scale, ctx, seed, 24.0f));
				TwillSample tw = eval_twill_3d(ctx.pos, ctx.normal, sc);

				Vec4f ca = eval_color_val(code, &layer.color_a, ctx, seed, { 0.09f, 0.09f, 0.10f, 1.0f });
				Vec4f cb = eval_color_val(code, &layer.color_b, ctx, seed, { 0.17f, 0.17f, 0.19f, 1.0f });
				Vec3f col_a = { ca.x, ca.y, ca.z };
				Vec3f col_b = { cb.x, cb.y, cb.z };
				Vec3f w_col = col_b.lerp(col_a, tw.strand_a) * tw.shade;

				float ra = math::clamp(eval_ref(code, layer.rough_a, ctx, seed, 0.22f), 0.02f, 1.0f);
				float rb = math::clamp(eval_ref(code, layer.rough_b, ctx, seed, 0.38f), 0.02f, 1.0f);
				float w_rough = kmath::lerp_f(rb, ra, tw.strand_a);
				float w_metal = math::clamp(eval_ref(code, layer.metal, ctx, seed, 0.12f), 0.0f, 1.0f);
				float w_bump = eval_ref(code, layer.bump, ctx, seed, 0.14f);

				s.albedo = s.albedo.lerp(clamp_rgb(w_col), m);
				s.roughness = kmath::lerp_f(s.roughness, w_rough, m);
				s.metallic = kmath::lerp_f(s.metallic, w_metal, m);
				s.height += (tw.height - 0.5f) * w_bump * m;

			case CHECKER:
				float m = math::clamp(eval_ref(code, layer.mask, ctx, seed, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				float sc = math::max(1e-4f, eval_ref(code, layer.scale, ctx, seed, 8.0f));
				int cx = (int)math::floor(ctx.pos.x * sc);
				int cy = (int)math::floor(ctx.pos.y * sc);
				int cz = (int)math::floor(ctx.pos.z * sc);
				bool is_a = ((cx + cy + cz) & 1) == 0;

				Vec4f ca = eval_color_val(code, &layer.color_a, ctx, seed, { 0.86f, 0.86f, 0.86f, 1.0f });
				Vec4f cb = eval_color_val(code, &layer.color_b, ctx, seed, { 0.12f, 0.12f, 0.12f, 1.0f });
				Vec3f c_sel = is_a ? (Vec3f){ ca.x, ca.y, ca.z } : (Vec3f){ cb.x, cb.y, cb.z };
				s.albedo = s.albedo.lerp(clamp_rgb(c_sel), m);

				if (layer.rough_a.valid || layer.rough_b.valid)
				{
					float r_val = is_a
						? eval_ref(code, layer.rough_a, ctx, seed, s.roughness)
						: eval_ref(code, layer.rough_b.valid ? layer.rough_b : layer.rough_a, ctx, seed, s.roughness);
					s.roughness = kmath::lerp_f(s.roughness, math::clamp(r_val, 0.02f, 1.0f), m);
				}
				if (layer.metal.valid)
				{
					float met = math::clamp(eval_ref(code, layer.metal, ctx, seed, s.metallic), 0.0f, 1.0f);
					s.metallic = kmath::lerp_f(s.metallic, met, m);
				}
				float b_amt = eval_ref(code, layer.bump, ctx, seed, 0.0f);
				if (b_amt != 0.0f) s.height += (is_a ? 0.5f : -0.5f) * b_amt * m;

			case BRICKS:
				float m = math::clamp(eval_ref(code, layer.mask, ctx, seed, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				float sc = math::max(1e-4f, eval_ref(code, layer.scale, ctx, seed, 6.0f));
				float mortar = eval_ref(code, layer.param_a, ctx, seed, 0.08f);
				float vary = math::clamp(eval_ref(code, layer.vary, ctx, seed, 0.08f), 0.0f, 1.0f);
				BrickSample br = eval_bricks_3d(ctx.pos, ctx.normal, sc, mortar, seed + 131u);

				Vec4f bc = eval_color_val(code, &layer.color_a, ctx, seed, { 0.56f, 0.24f, 0.18f, 1.0f });
				Vec4f mc = eval_color_val(code, &layer.color_b, ctx, seed, { 0.62f, 0.60f, 0.55f, 1.0f });
				float grain = kmath::fbm3(ctx.pos * (sc * 2.2f), 3, seed + 173u);

				// Per-block tint, lightness, roughness, proudness, and face tilt scaled by `vary`.
				float v_tint = vary * 1.5f;
				Vec3f tint_cool = { 1.0f - v_tint, 1.0f - v_tint * 0.80f, 1.0f - v_tint * 0.45f };
				Vec3f tint_warm = { 1.0f + v_tint, 1.0f + v_tint * 0.45f, 1.0f - v_tint * 0.35f };
				Vec3f tint = tint_cool.lerp(tint_warm, br.tint);
				float block_luma = 1.0f + (br.relief_var - 0.5f) * 2.0f * vary;
				Vec3f brick_col = (Vec3f){ bc.x, bc.y, bc.z } * tint * block_luma * (0.90f + 0.20f * grain);
				Vec3f mortar_col = (Vec3f){ mc.x, mc.y, mc.z } * (0.90f + 0.18f * grain);
				Vec3f final_col = mortar_col.lerp(brick_col, br.brick_mask);

				float br_rough = math::clamp(eval_ref(code, layer.rough_a, ctx, seed, 0.84f), 0.02f, 1.0f);
				float rough_mod = (br.rough_var - 0.5f) * 2.0f * vary;
				float r_brick = math::clamp(br_rough * (0.94f + 0.12f * (1.0f - grain)) + rough_mod, 0.02f, 1.0f);
				float r_out = kmath::lerp_f(math::min(1.0f, br_rough + 0.10f), r_brick, br.brick_mask);
				float b_amt = eval_ref(code, layer.bump, ctx, seed, 0.18f);
				float block_relief = ((br.relief_var - 0.5f) * 0.8f * br.height + br.face_tilt * 0.45f) * vary;

				s.albedo = s.albedo.lerp(clamp_rgb(final_col), m);
				s.roughness = kmath::lerp_f(s.roughness, math::clamp(r_out, 0.02f, 1.0f), m);
				if (layer.metal.valid)
				{
					float met = math::clamp(eval_ref(code, layer.metal, ctx, seed, s.metallic), 0.0f, 1.0f);
					s.metallic = kmath::lerp_f(s.metallic, met * br.brick_mask, m);
				}
				s.height += ((br.height - 0.5f) * b_amt + block_relief * b_amt + (grain - 0.5f) * b_amt * 0.18f) * m;

			case HEX:
				float m = math::clamp(eval_ref(code, layer.mask, ctx, seed, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				float sc = math::max(1e-4f, eval_ref(code, layer.scale, ctx, seed, 12.0f));
				float gap = eval_ref(code, layer.param_a, ctx, seed, 0.08f);
				HexSample hx = eval_hex_3d(ctx.pos, ctx.normal, sc, gap);

				Vec3f panel_col = s.albedo;
				if (layer.color_a.valid)
				{
					Vec4f ca = eval_color_val(code, &layer.color_a, ctx, seed, { s.albedo.x, s.albedo.y, s.albedo.z, 1.0f });
					panel_col = { ca.x, ca.y, ca.z };
				}
				Vec4f gc = eval_color_val(code, &layer.color_b, ctx, seed, { 0.08f, 0.08f, 0.09f, 1.0f });
				Vec3f hex_col = (Vec3f){ gc.x, gc.y, gc.z }.lerp(panel_col, hx.panel_mask);
				s.albedo = s.albedo.lerp(clamp_rgb(hex_col), m);

				if (layer.rough_a.valid)
				{
					float r_panel = math::clamp(eval_ref(code, layer.rough_a, ctx, seed, s.roughness), 0.02f, 1.0f);
					float r_hex = kmath::lerp_f(0.85f, r_panel, hx.panel_mask);
					s.roughness = kmath::lerp_f(s.roughness, r_hex, m);
				}
				if (layer.metal.valid)
				{
					float met = math::clamp(eval_ref(code, layer.metal, ctx, seed, s.metallic), 0.0f, 1.0f);
					s.metallic = kmath::lerp_f(s.metallic, met * hx.panel_mask, m);
				}
				float b_amt = eval_ref(code, layer.bump, ctx, seed, 0.16f);
				s.height += (hx.height - 0.5f) * b_amt * m;

			case PANEL_LINES:
				float base_m = math::clamp(eval_ref(code, layer.mask, ctx, seed, 1.0f), 0.0f, 1.0f);
				if (base_m <= 1e-6f) break;
				float sc = math::max(1e-4f, eval_ref(code, layer.scale, ctx, seed, 3.0f));
				float width = eval_ref(code, layer.param_a, ctx, seed, 0.02f);
				float depth = eval_ref(code, layer.bump, ctx, seed, 0.18f);
				float vary = math::clamp(eval_ref(code, layer.vary, ctx, seed, 0.05f), 0.0f, 1.0f);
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
					Vec4f sc_col = eval_color_val(code, &layer.color_a, ctx, seed, { 0.05f, 0.05f, 0.06f, 1.0f });
					s.albedo = s.albedo.lerp(clamp_rgb({ sc_col.x, sc_col.y, sc_col.z }), seam);
				}
				else
				{
					s.albedo = s.albedo.lerp(s.albedo * 0.30f, seam);
				}
				if (layer.rough_a.valid)
				{
					float r = math::clamp(eval_ref(code, layer.rough_a, ctx, seed, 0.85f), 0.02f, 1.0f);
					s.roughness = kmath::lerp_f(s.roughness, r, seam);
				}
				else
				{
					s.roughness = kmath::lerp_f(s.roughness, 0.88f, seam * 0.6f);
				}
				if (layer.metal.valid)
				{
					float met = math::clamp(eval_ref(code, layer.metal, ctx, seed, 0.0f), 0.0f, 1.0f);
					s.metallic = kmath::lerp_f(s.metallic, met, seam);
				}
				s.ao *= math::clamp(1.0f - 0.40f * seam, 0.0f, 1.0f);

			case EMISSIVE:
				float m = math::clamp(eval_ref(code, layer.mask, ctx, seed, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				Vec4f ec = eval_color_val(code, &layer.color_a, ctx, seed, { 1, 1, 1, 1 });
				float strength = eval_ref(code, layer.emissive_strength, ctx, seed, 1.0f);
				blend_emissive_hdr(&s, { ec.x, ec.y, ec.z }, strength, m);

			case ALPHA:
				float m = math::clamp(eval_ref(code, layer.mask, ctx, seed, 1.0f), 0.0f, 1.0f);
				if (m <= 1e-6f) break;
				float a = math::clamp(eval_ref(code, layer.alpha, ctx, seed, 1.0f), 0.0f, 1.0f);
				s.alpha = kmath::lerp_f(s.alpha, a, m);

			case IMAGE:
				float base_m = math::clamp(eval_ref(code, layer.mask, ctx, seed, 1.0f), 0.0f, 1.0f);
				if (base_m <= 1e-6f) break;
				if (layer.image_idx >= images.len) break;
				float sc = math::max(1e-4f, eval_ref(code, layer.scale, ctx, seed, 1.0f));
				float str = math::clamp(eval_ref(code, layer.strength, ctx, seed, 1.0f), 0.0f, 1.0f);

				TexImage* img = &images[layer.image_idx];
				Vec3f w = triplanar_weights(ctx.normal);
				Vec3f p = ctx.pos;
				Vec4f sx = img.sample_bilinear(p.z * sc, -p.y * sc);
				Vec4f sy = img.sample_bilinear(p.x * sc, p.z * sc);
				Vec4f samp_z = img.sample_bilinear(p.x * sc, -p.y * sc);
				Vec4f sampled = sx * w.x + sy * w.y + samp_z * w.z;

				float m = math::clamp(base_m * str * sampled.w, 0.0f, 1.0f);
				if (m <= 1e-6f) break;

				s.albedo = s.albedo.lerp(clamp_rgb({ sampled.x, sampled.y, sampled.z }), m);
				if (layer.rough_a.valid)
				{
					float r = math::clamp(eval_ref(code, layer.rough_a, ctx, seed, s.roughness), 0.02f, 1.0f);
					s.roughness = kmath::lerp_f(s.roughness, r, m);
				}
				if (layer.metal.valid)
				{
					float met = math::clamp(eval_ref(code, layer.metal, ctx, seed, s.metallic), 0.0f, 1.0f);
					s.metallic = kmath::lerp_f(s.metallic, met, m);
				}
				float b_amt = eval_ref(code, layer.bump, ctx, seed, 0.0f);
				if (b_amt != 0.0f)
				{
					float luma = sampled.x * 0.2126f + sampled.y * 0.7152f + sampled.z * 0.0722f;
					s.height += (luma - 0.5f) * b_amt * m;
				}
		}
	}

	s.albedo = clamp_rgb(s.albedo);
	s.alpha = math::clamp(s.alpha, 0.0f, 1.0f);
	s.roughness = math::clamp(s.roughness, 0.02f, 1.0f);
	s.metallic = math::clamp(s.metallic, 0.0f, 1.0f);
	s.ao = math::clamp(s.ao, 0.0f, 1.0f);
	s.emissive = clamp_rgb(s.emissive);
	s.emissive_strength = math::max(0.0f, s.emissive_strength);
	if (!math::is_finite(s.height)) s.height = 0.0f;
	return s;
}

// --- AST -> Bytecode compiler ---

struct TexCompiler @local
{
	lang::Program* ast;
	TexProgram* prog;
	TexBinding[] bindings;
	DString* err_out;
	String base_dir;
	String sandbox_root;
	bool uses_ctx;
	sz cur_stack;
	sz max_stack;
}

fn void TexCompiler.fail(&self, lang::Expr* e, String msg)
{
	if (self.err_out == null) return;
	self.err_out.clear();
	self.err_out.appendf("%d:%d: %s", e.line, e.col, msg);
}

fn void TexCompiler.fail_fmt(&self, lang::Expr* e, String fmt, String arg)
{
	if (self.err_out == null) return;
	self.err_out.clear();
	self.err_out.appendf("%d:%d: ", e.line, e.col);
	self.err_out.appendf(fmt, arg);
}

fn void? TexCompiler.push_stack(&self, lang::Expr* e, sz delta)
{
	self.cur_stack += delta;
	if (self.cur_stack > self.max_stack) self.max_stack = self.cur_stack;
	if (self.cur_stack > TEX_VM_STACK_CAP)
	{
		self.fail(e, "Texture expression exceeds maximum VM stack depth (32)");
		return TEX_COMPILE_ERROR~;
	}
}

fn sz TexCompiler.emit(&self, TexExprOp ins)
{
	sz idx = self.prog.code.len();
	self.prog.code.push(ins);
	return idx;
}

fn TexBinding*? TexCompiler.find_binding(&self, String name)
{
	foreach (&b : self.bindings)
	{
		if (b.name == name) return b;
	}
	return TEX_COMPILE_ERROR~;
}

fn void? TexCompiler.emit_scalar_node(&self, lang::ExprId id)
{
	lang::Expr* e = self.ast.expr(id);
	switch (e.kind)
	{
		case NUMBER:
			self.push_stack(e, 1)!;
			self.emit({ .op = PUSH_CONST, .imm = (float)e.num });
		case BOOL:
			self.push_stack(e, 1)!;
			self.emit({ .op = PUSH_CONST, .imm = e.flag ? 1.0f : 0.0f });
		case IDENT:
			switch (e.name)
			{
				case "x":
					self.uses_ctx = true; self.push_stack(e, 1)!; self.emit({ .op = LOAD_X });
				case "y":
					self.uses_ctx = true; self.push_stack(e, 1)!; self.emit({ .op = LOAD_Y });
				case "z":
					self.uses_ctx = true; self.push_stack(e, 1)!; self.emit({ .op = LOAD_Z });
				case "bx":
					self.uses_ctx = true; self.push_stack(e, 1)!; self.emit({ .op = LOAD_BX });
				case "by":
					self.uses_ctx = true; self.push_stack(e, 1)!; self.emit({ .op = LOAD_BY });
				case "bz":
					self.uses_ctx = true; self.push_stack(e, 1)!; self.emit({ .op = LOAD_BZ });
				case "nx":
					self.uses_ctx = true; self.push_stack(e, 1)!; self.emit({ .op = LOAD_NX });
				case "ny":
					self.uses_ctx = true; self.push_stack(e, 1)!; self.emit({ .op = LOAD_NY });
				case "nz":
					self.uses_ctx = true; self.push_stack(e, 1)!; self.emit({ .op = LOAD_NZ });
				case "ao":
					self.uses_ctx = true; self.push_stack(e, 1)!; self.emit({ .op = LOAD_AO });
				case "edge_wear":
				case "wear":
					self.uses_ctx = true; self.push_stack(e, 1)!; self.emit({ .op = LOAD_EDGE_WEAR });
				case "cavity":
					self.uses_ctx = true; self.push_stack(e, 1)!; self.emit({ .op = LOAD_CAVITY });
				case "curvature":
				case "curv":
					self.uses_ctx = true; self.push_stack(e, 1)!; self.emit({ .op = LOAD_CURVATURE });
				case "u":
					self.uses_ctx = true; self.push_stack(e, 1)!; self.emit({ .op = LOAD_U });
				case "v":
					self.uses_ctx = true; self.push_stack(e, 1)!; self.emit({ .op = LOAD_V });
				default:
					if (try b = self.find_binding(e.name))
					{
						if (b.is_color)
						{
							self.fail_fmt(e, "Color variable '%s' cannot be used in a scalar expression", e.name);
							return TEX_COMPILE_ERROR~;
						}
						self.push_stack(e, 1)!;
						self.emit({ .op = PUSH_CONST, .imm = b.scalar });
						return;
					}
					if (e.name == "pi" || e.name == "PI")
					{
						self.push_stack(e, 1)!;
						self.emit({ .op = PUSH_CONST, .imm = (float)math::PI });
						return;
					}
					self.fail_fmt(e, "Unknown texture variable '%s'", e.name);
					return TEX_COMPILE_ERROR~;
			}
		case UNARY:
			self.emit_scalar_node(e.unary.operand)!;
			switch (e.unary.op)
			{
				case NEG: self.emit({ .op = NEG });
				case NOT: self.emit({ .op = NOT });
			}
		case BINARY:
			if (e.binary.op == AND)
			{
				self.emit_scalar_node(e.binary.left)!;
				self.cur_stack--;
				sz j_false = self.emit({ .op = JUMP_IF_FALSE });
				sz saved = self.cur_stack;
				self.emit_scalar_node(e.binary.right)!;
				self.emit({ .op = BOOLIFY });
				sz j_end = self.emit({ .op = JUMP });
				self.prog.code[j_false].target = (int)self.prog.code.len();
				self.cur_stack = saved;
				self.push_stack(e, 1)!;
				self.emit({ .op = PUSH_CONST, .imm = 0.0f });
				self.prog.code[j_end].target = (int)self.prog.code.len();
				return;
			}
			if (e.binary.op == OR)
			{
				self.emit_scalar_node(e.binary.left)!;
				self.cur_stack--;
				sz j_true = self.emit({ .op = JUMP_IF_TRUE });
				sz saved = self.cur_stack;
				self.emit_scalar_node(e.binary.right)!;
				self.emit({ .op = BOOLIFY });
				sz j_end = self.emit({ .op = JUMP });
				self.prog.code[j_true].target = (int)self.prog.code.len();
				self.cur_stack = saved;
				self.push_stack(e, 1)!;
				self.emit({ .op = PUSH_CONST, .imm = 1.0f });
				self.prog.code[j_end].target = (int)self.prog.code.len();
				return;
			}
			self.emit_scalar_node(e.binary.left)!;
			self.emit_scalar_node(e.binary.right)!;
			self.cur_stack--;
			switch (e.binary.op)
			{
				case ADD: self.emit({ .op = ADD });
				case SUB: self.emit({ .op = SUB });
				case MUL: self.emit({ .op = MUL });
				case DIV: self.emit({ .op = DIV });
				case MOD: self.emit({ .op = MOD });
				case EQ:  self.emit({ .op = EQ });
				case NE:  self.emit({ .op = NE });
				case LT:  self.emit({ .op = LT });
				case LE:  self.emit({ .op = LE });
				case GT:  self.emit({ .op = GT });
				case GE:  self.emit({ .op = GE });
				case AND:
				case OR:
					unreachable();
			}
		case TERNARY:
			self.emit_scalar_node(e.ternary.cond)!;
			self.cur_stack--;
			sz j_else = self.emit({ .op = JUMP_IF_FALSE });
			sz saved = self.cur_stack;
			self.emit_scalar_node(e.ternary.then_expr)!;
			sz j_end = self.emit({ .op = JUMP });
			self.prog.code[j_else].target = (int)self.prog.code.len();
			self.cur_stack = saved;
			self.emit_scalar_node(e.ternary.else_expr)!;
			self.prog.code[j_end].target = (int)self.prog.code.len();
		case CALL:
			self.emit_scalar_call(e)!;
		default:
			self.fail(e, "Unsupported expression inside scalar texture argument");
			return TEX_COMPILE_ERROR~;
	}
}

fn void? TexCompiler.require_pos_args(&self, lang::Expr* e, lang::CallArg[] args, sz min_n, sz max_n)
{
	if (args.len < min_n || args.len > max_n)
	{
		self.fail_fmt(e, "Wrong number of arguments to '%s'", e.call.callee);
		return TEX_COMPILE_ERROR~;
	}
	foreach (a : args)
	{
		if (a.name.len > 0)
		{
			self.fail_fmt(e, "Scalar function '%s' expects positional arguments", e.call.callee);
			return TEX_COMPILE_ERROR~;
		}
	}
}

fn void? TexCompiler.emit_scalar_call(&self, lang::Expr* e)
{
	lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
	String fn_name = e.call.callee;

	switch (fn_name)
	{
		case "sin":
			self.require_pos_args(e, args, 1, 1)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit({ .op = FN_SIN });
		case "cos":
			self.require_pos_args(e, args, 1, 1)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit({ .op = FN_COS });
		case "abs":
			self.require_pos_args(e, args, 1, 1)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit({ .op = FN_ABS });
		case "sqrt":
			self.require_pos_args(e, args, 1, 1)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit({ .op = FN_SQRT });
		case "floor":
			self.require_pos_args(e, args, 1, 1)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit({ .op = FN_FLOOR });
		case "ceil":
			self.require_pos_args(e, args, 1, 1)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit({ .op = FN_CEIL });
		case "fract":
			self.require_pos_args(e, args, 1, 1)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit({ .op = FN_FRACT });
		case "pow":
			self.require_pos_args(e, args, 2, 2)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit_scalar_node(args[1].value)!;
			self.cur_stack--;
			self.emit({ .op = FN_POW });
		case "min":
			self.require_pos_args(e, args, 2, 2)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit_scalar_node(args[1].value)!;
			self.cur_stack--;
			self.emit({ .op = FN_MIN });
		case "max":
			self.require_pos_args(e, args, 2, 2)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit_scalar_node(args[1].value)!;
			self.cur_stack--;
			self.emit({ .op = FN_MAX });
		case "step":
			self.require_pos_args(e, args, 2, 2)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit_scalar_node(args[1].value)!;
			self.cur_stack--;
			self.emit({ .op = FN_STEP });
		case "clamp":
			self.require_pos_args(e, args, 3, 3)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit_scalar_node(args[1].value)!;
			self.emit_scalar_node(args[2].value)!;
			self.cur_stack -= 2;
			self.emit({ .op = FN_CLAMP });
		case "lerp":
		case "mix":
			self.require_pos_args(e, args, 3, 3)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit_scalar_node(args[1].value)!;
			self.emit_scalar_node(args[2].value)!;
			self.cur_stack -= 2;
			self.emit({ .op = FN_LERP });
		case "smoothstep":
			self.require_pos_args(e, args, 3, 3)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit_scalar_node(args[1].value)!;
			self.emit_scalar_node(args[2].value)!;
			self.cur_stack -= 2;
			self.emit({ .op = FN_SMOOTHSTEP });
		case "perlin":
			self.require_pos_args(e, args, 1, 1)!;
			self.uses_ctx = true;
			self.emit_scalar_node(args[0].value)!;
			self.emit({ .op = NOISE_PERLIN });
		case "fbm":
			self.require_pos_args(e, args, 1, 2)!;
			self.uses_ctx = true;
			self.emit_scalar_node(args[0].value)!;
			if (args.len == 2)
			{
				self.emit_scalar_node(args[1].value)!;
			}
			else
			{
				self.push_stack(e, 1)!;
				self.emit({ .op = PUSH_CONST, .imm = 4.0f });
			}
			self.cur_stack--;
			self.emit({ .op = NOISE_FBM });
		case "ridged":
			self.require_pos_args(e, args, 1, 2)!;
			self.uses_ctx = true;
			self.emit_scalar_node(args[0].value)!;
			if (args.len == 2)
			{
				self.emit_scalar_node(args[1].value)!;
			}
			else
			{
				self.push_stack(e, 1)!;
				self.emit({ .op = PUSH_CONST, .imm = 4.0f });
			}
			self.cur_stack--;
			self.emit({ .op = NOISE_RIDGED });
		case "warped":
			self.require_pos_args(e, args, 1, 2)!;
			self.uses_ctx = true;
			self.emit_scalar_node(args[0].value)!;
			if (args.len == 2)
			{
				self.emit_scalar_node(args[1].value)!;
			}
			else
			{
				self.push_stack(e, 1)!;
				self.emit({ .op = PUSH_CONST, .imm = 0.65f });
			}
			self.cur_stack--;
			self.emit({ .op = NOISE_WARPED });
		case "worley":
			self.require_pos_args(e, args, 1, 1)!;
			self.uses_ctx = true;
			self.emit_scalar_node(args[0].value)!;
			self.emit({ .op = NOISE_WORLEY });
		case "worley_edge":
			self.require_pos_args(e, args, 1, 1)!;
			self.uses_ctx = true;
			self.emit_scalar_node(args[0].value)!;
			self.emit({ .op = NOISE_WORLEY_EDGE });
		case "brushed":
			self.require_pos_args(e, args, 3, 3)!;
			self.uses_ctx = true;
			self.emit_scalar_node(args[0].value)!;
			self.emit_scalar_node(args[1].value)!;
			self.emit_scalar_node(args[2].value)!;
			self.cur_stack -= 2;
			self.emit({ .op = NOISE_BRUSHED });
		case "scratches":
			self.require_pos_args(e, args, 1, 1)!;
			self.uses_ctx = true;
			self.emit_scalar_node(args[0].value)!;
			self.emit({ .op = NOISE_SCRATCHES });
		case "drips":
			self.require_pos_args(e, args, 0, 3)!;
			self.uses_ctx = true;
			if (args.len >= 1)
			{
				self.emit_scalar_node(args[0].value)!;
			}
			else
			{
				self.push_stack(e, 1)!;
				self.emit({ .op = PUSH_CONST, .imm = 4.0f });
			}
			if (args.len >= 2)
			{
				self.emit_scalar_node(args[1].value)!;
			}
			else
			{
				self.push_stack(e, 1)!;
				self.emit({ .op = PUSH_CONST, .imm = 1.0f });
			}
			if (args.len == 3)
			{
				self.emit_scalar_node(args[2].value)!;
			}
			else
			{
				self.push_stack(e, 1)!;
				self.emit({ .op = PUSH_CONST, .imm = 0.0f });
			}
			self.cur_stack -= 2;
			self.emit({ .op = NOISE_DRIPS });
		case "cell_id":
			self.require_pos_args(e, args, 0, 2)!;
			self.uses_ctx = true;
			if (args.len >= 1)
			{
				self.emit_scalar_node(args[0].value)!;
			}
			else
			{
				self.push_stack(e, 1)!;
				self.emit({ .op = PUSH_CONST, .imm = 4.0f });
			}
			if (args.len == 2)
			{
				self.emit_scalar_node(args[1].value)!;
			}
			else
			{
				self.push_stack(e, 1)!;
				self.emit({ .op = PUSH_CONST, .imm = 0.0f });
			}
			self.cur_stack--;
			self.emit({ .op = NOISE_CELL_ID });
		default:
			self.fail_fmt(e, "Unknown texture scalar function '%s'", fn_name);
			return TEX_COMPILE_ERROR~;
	}
}

fn TexExprRef? TexCompiler.compile_scalar(&self, lang::ExprId id)
{
	sz start = self.prog.code.len();
	self.uses_ctx = false;
	self.cur_stack = 0;
	self.max_stack = 0;

	self.emit_scalar_node(id)!;
	sz count = self.prog.code.len() - start;

	// Fold purely constant expressions so per-texel evaluation skips the VM loop.
	if (!self.uses_ctx)
	{
		EvalCtx dummy;
		float val = eval_bytecode(self.prog.code.array_view(), (uint)start, (uint)count, &dummy, self.prog.seed);
		while (self.prog.code.len() > start) (void)self.prog.code.pop();
		return {
			.valid = true,
			.is_const = true,
			.const_val = val,
		};
	}

	self.prog.is_procedural = true;
	return {
		.valid = true,
		.is_const = false,
		.start = (uint)start,
		.len = (uint)count,
	};
}

fn TexColorVal? TexCompiler.compile_color(&self, lang::ExprId id)
{
	lang::Expr* e = self.ast.expr(id);
	switch (e.kind)
	{
		case STRING:
			Vec4f? parsed = kmath::parse_hex_color(e.text);
			if (catch parsed)
			{
				self.fail_fmt(e, "Invalid hex color '%s'", e.text);
				return TEX_COMPILE_ERROR~;
			}
			return {
				.valid = true,
				.has_alpha = e.text.len == 9,
				.const_color = parsed,
			};
		case IDENT:
			if (try b = self.find_binding(e.name))
			{
				if (!b.is_color)
				{
					self.fail_fmt(e, "Scalar variable '%s' cannot be used as a color", e.name);
					return TEX_COMPILE_ERROR~;
				}
				return {
					.valid = true,
					.has_alpha = b.color.w < 0.9999f,
					.const_color = b.color,
				};
			}
			self.fail_fmt(e, "Unknown color variable '%s'", e.name);
			return TEX_COMPILE_ERROR~;
		case TUPLE:
			lang::ExprId[] elems = self.ast.expr_arg_slice(e.elems.elem_start, e.elems.elem_count);
			if (elems.len != 3 && elems.len != 4)
			{
				self.fail(e, "Color tuple must have 3 (r, g, b) or 4 (r, g, b, a) components");
				return TEX_COMPILE_ERROR~;
			}
			TexExprRef r = self.compile_scalar(elems[0])!;
			TexExprRef g = self.compile_scalar(elems[1])!;
			TexExprRef b = self.compile_scalar(elems[2])!;
			TexExprRef a = { .valid = true, .is_const = true, .const_val = 1.0f };
			bool has_alpha = elems.len == 4;
			if (has_alpha) a = self.compile_scalar(elems[3])!;

			if (r.is_const && g.is_const && b.is_const && a.is_const)
			{
				return {
					.valid = true,
					.has_alpha = has_alpha,
					.const_color = {
						math::clamp(r.const_val, 0.0f, 1.0f),
						math::clamp(g.const_val, 0.0f, 1.0f),
						math::clamp(b.const_val, 0.0f, 1.0f),
						math::clamp(a.const_val, 0.0f, 1.0f),
					},
				};
			}
			return {
				.valid = true,
				.has_alpha = has_alpha,
				.is_dynamic = true,
				.r = r,
				.g = g,
				.b = b,
				.a = a,
			};
		default:
			self.fail(e, "Expected hex string, (r, g, b[, a]) tuple, or bound color variable");
			return TEX_COMPILE_ERROR~;
	}
}

fn TexStripeAxis? TexCompiler.compile_stripe_axis(&self, lang::ExprId id)
{
	lang::Expr* e = self.ast.expr(id);
	String raw;
	switch (e.kind)
	{
		case IDENT:  raw = e.name;
		case STRING: raw = e.text;
		default:
			self.fail(e, "Expected stripe axis (x, y, z, bx, by, or bz)");
			return TEX_COMPILE_ERROR~;
	}
	if (raw.len == 0 || raw.len > 4)
	{
		self.fail_fmt(e, "Unknown stripe axis '%s'", raw);
		return TEX_COMPILE_ERROR~;
	}
	char[4] buf;
	for (sz i = 0; i < raw.len; i++)
	{
		char c = raw[i];
		if (c >= 'A' && c <= 'Z') c = (char)(c + ('a' - 'A'));
		buf[i] = c;
	}
	switch ((String)buf[:raw.len])
	{
		case "x":  return RAW_X;
		case "y":  return RAW_Y;
		case "z":  return RAW_Z;
		case "bx": return BBOX_X;
		case "by": return BBOX_Y;
		case "bz": return BBOX_Z;
		default:
			self.fail_fmt(e, "Unknown stripe axis '%s'", raw);
			return TEX_COMPILE_ERROR~;
	}
}

fn void? TexCompiler.compile_pbr_stage(&self, lang::Expr* e, lang::CallArg[] args)
{
	TexLayer layer = { .kind = BASE_PBR };
	foreach (i, arg : args)
	{
		String k = arg.name;
		if (k.len == 0)
		{
			if (i == 0)
			{
				layer.color_a = self.compile_color(arg.value)!;
				continue;
			}
			self.fail(e, "pbr() accepts at most one positional argument (color)");
			return TEX_COMPILE_ERROR~;
		}
		switch (k)
		{
			case "color":
			case "base_color":
				layer.color_a = self.compile_color(arg.value)!;
			case "rough":
			case "roughness":
				layer.rough_a = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":
				layer.metal = self.compile_scalar(arg.value)!;
			case "height":
				layer.height = self.compile_scalar(arg.value)!;
			case "bump":
				layer.bump = self.compile_scalar(arg.value)!;
			case "alpha":
				layer.alpha = self.compile_scalar(arg.value)!;
			case "ao":
				layer.ao = self.compile_scalar(arg.value)!;
			case "emissive":
				layer.color_b = self.compile_color(arg.value)!;
			case "emissive_strength":
				layer.emissive_strength = self.compile_scalar(arg.value)!;
			case "seed":
				TexExprRef sref = self.compile_scalar(arg.value)!;
				if (!sref.is_const)
				{
					self.fail(e, "pbr(seed=...) must be a constant number");
					return TEX_COMPILE_ERROR~;
				}
				self.prog.seed = (uint)math::max(0.0f, sref.const_val);
			default:
				self.fail_fmt(e, "Unknown pbr() argument '%s'", k);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_preset_stage(&self, lang::Expr* e, lang::CallArg[] args)
{
	String preset_name = "";
	bool has_name = false;

	foreach (i, arg : args)
	{
		if ((arg.name.len == 0 && i == 0) || arg.name == "name")
		{
			lang::Expr* ne = self.ast.expr(arg.value);
			if (ne.kind == STRING)
			{
				preset_name = ne.text;
				has_name = true;
			}
			else if (ne.kind == IDENT)
			{
				preset_name = ne.name;
				has_name = true;
			}
			else
			{
				self.fail(ne, "preset() name must be a string or preset identifier");
				return TEX_COMPILE_ERROR~;
			}
		}
	}

	if (!has_name)
	{
		self.fail(e, "preset() requires a preset name argument");
		return TEX_COMPILE_ERROR~;
	}

	PresetKind? kind = parse_preset(preset_name);
	if (catch kind)
	{
		self.fail_fmt(e, "Unknown smart material preset '%s'", preset_name);
		return TEX_COMPILE_ERROR~;
	}

	TexLayer layer = {
		.kind = BASE_PRESET,
		.preset = default_preset_params(kind),
	};
	self.prog.is_procedural = true;

	foreach (i, arg : args)
	{
		String k = arg.name;
		if ((k.len == 0 && i == 0) || k == "name") continue;
		if (k.len == 0)
		{
			self.fail(e, "preset() takes keyword arguments after the preset name");
			return TEX_COMPILE_ERROR~;
		}
		switch (k)
		{
			case "color":
				layer.color_a = self.compile_color(arg.value)!;
				if (!layer.color_a.is_dynamic)
				{
					layer.preset.has_color = true;
					layer.preset.color = {
						layer.color_a.const_color.x,
						layer.color_a.const_color.y,
						layer.color_a.const_color.z,
					};
				}
			case "rust":
				layer.param_b = self.compile_scalar(arg.value)!;
				if (layer.param_b.is_const) layer.preset.rust = layer.param_b.const_val;
			case "wear":
				layer.param_c = self.compile_scalar(arg.value)!;
				if (layer.param_c.is_const) layer.preset.wear = layer.param_c.const_val;
			case "grime":
				layer.param_d = self.compile_scalar(arg.value)!;
				if (layer.param_d.is_const) layer.preset.grime = layer.param_d.const_val;
			case "scratches":
				layer.param_e = self.compile_scalar(arg.value)!;
				if (layer.param_e.is_const) layer.preset.scratches = layer.param_e.const_val;
			case "scale":
				layer.scale = self.compile_scalar(arg.value)!;
				if (layer.scale.is_const) layer.preset.scale = layer.scale.const_val;
			case "seed":
				TexExprRef sref = self.compile_scalar(arg.value)!;
				if (!sref.is_const)
				{
					self.fail(e, "preset(seed=...) must be a constant number");
					return TEX_COMPILE_ERROR~;
				}
				uint s_val = (uint)math::max(0.0f, sref.const_val);
				layer.preset.seed = s_val;
				self.prog.seed = s_val;
			default:
				self.fail_fmt(e, "Unknown preset() argument '%s'", k);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_layer_stage(&self, lang::Expr* e, lang::CallArg[] args)
{
	TexLayer layer = { .kind = LAYER };
	self.prog.is_procedural = true;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.fail(e, "layer()/coat() expects keyword arguments");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "color":
				layer.color_a = self.compile_color(arg.value)!;
			case "rough":
			case "roughness":
				layer.rough_a = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":
				layer.metal = self.compile_scalar(arg.value)!;
			case "height":
				layer.height = self.compile_scalar(arg.value)!;
			case "bump":
				layer.bump = self.compile_scalar(arg.value)!;
			case "emissive":
				layer.color_b = self.compile_color(arg.value)!;
			case "emissive_strength":
				layer.emissive_strength = self.compile_scalar(arg.value)!;
			case "alpha":
				layer.alpha = self.compile_scalar(arg.value)!;
			case "ao":
				layer.ao = self.compile_scalar(arg.value)!;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown layer() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_bump_stage(&self, lang::Expr* e, lang::CallArg[] args)
{
	TexLayer layer = { .kind = BUMP };
	self.prog.is_procedural = true;
	foreach (i, arg : args)
	{
		if (arg.name.len == 0)
		{
			if (i == 0)
			{
				layer.bump = self.compile_scalar(arg.value)!;
				continue;
			}
			self.fail(e, "bump() accepts at most one positional argument (amount)");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "amount":
			case "depth":
			case "strength":
				layer.bump = self.compile_scalar(arg.value)!;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown bump() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_stripe_stage(&self, lang::Expr* e, lang::CallArg[] args)
{
	TexLayer layer = {
		.kind = STRIPE,
		.stripe_axis = BBOX_Y,
	};
	self.prog.is_procedural = true;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.fail(e, "stripe() expects keyword arguments");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "axis":
				layer.stripe_axis = self.compile_stripe_axis(arg.value)!;
			case "pos":
				layer.param_a = self.compile_scalar(arg.value)!;
			case "width":
				layer.param_b = self.compile_scalar(arg.value)!;
			case "soft":
				layer.param_c = self.compile_scalar(arg.value)!;
			case "color":
				layer.color_a = self.compile_color(arg.value)!;
			case "rough":
			case "roughness":
				layer.rough_a = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":
				layer.metal = self.compile_scalar(arg.value)!;
			case "bump":
				layer.bump = self.compile_scalar(arg.value)!;
			case "emissive":
				layer.color_b = self.compile_color(arg.value)!;
			case "emissive_strength":
				layer.emissive_strength = self.compile_scalar(arg.value)!;
			case "alpha":
				layer.alpha = self.compile_scalar(arg.value)!;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown stripe() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_weave_stage(&self, lang::Expr* e, lang::CallArg[] args)
{
	TexLayer layer = { .kind = WEAVE };
	self.prog.is_procedural = true;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.fail(e, "weave() expects keyword arguments");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "scale":
				layer.scale = self.compile_scalar(arg.value)!;
			case "color_a":
				layer.color_a = self.compile_color(arg.value)!;
			case "color_b":
				layer.color_b = self.compile_color(arg.value)!;
			case "rough_a":
				layer.rough_a = self.compile_scalar(arg.value)!;
			case "rough_b":
				layer.rough_b = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":
				layer.metal = self.compile_scalar(arg.value)!;
			case "bump":
				layer.bump = self.compile_scalar(arg.value)!;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown weave() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_checker_stage(&self, lang::Expr* e, lang::CallArg[] args)
{
	TexLayer layer = { .kind = CHECKER };
	self.prog.is_procedural = true;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.fail(e, "checker() expects keyword arguments");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "scale":
				layer.scale = self.compile_scalar(arg.value)!;
			case "color_a":
				layer.color_a = self.compile_color(arg.value)!;
			case "color_b":
				layer.color_b = self.compile_color(arg.value)!;
			case "rough":
			case "roughness":
			case "rough_a":
				layer.rough_a = self.compile_scalar(arg.value)!;
			case "rough_b":
				layer.rough_b = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":
				layer.metal = self.compile_scalar(arg.value)!;
			case "bump":
				layer.bump = self.compile_scalar(arg.value)!;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown checker() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_bricks_stage(&self, lang::Expr* e, lang::CallArg[] args)
{
	TexLayer layer = { .kind = BRICKS };
	self.prog.is_procedural = true;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.fail(e, "bricks() expects keyword arguments");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "scale":
				layer.scale = self.compile_scalar(arg.value)!;
			case "mortar":
				layer.param_a = self.compile_scalar(arg.value)!;
			case "color":
				layer.color_a = self.compile_color(arg.value)!;
			case "mortar_color":
				layer.color_b = self.compile_color(arg.value)!;
			case "rough":
			case "roughness":
				layer.rough_a = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":
				layer.metal = self.compile_scalar(arg.value)!;
			case "bump":
				layer.bump = self.compile_scalar(arg.value)!;
			case "vary":
				layer.vary = self.compile_scalar(arg.value)!;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown bricks() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_hex_stage(&self, lang::Expr* e, lang::CallArg[] args)
{
	TexLayer layer = { .kind = HEX };
	self.prog.is_procedural = true;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.fail(e, "hex() expects keyword arguments");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "scale":
				layer.scale = self.compile_scalar(arg.value)!;
			case "gap":
				layer.param_a = self.compile_scalar(arg.value)!;
			case "color":
				layer.color_a = self.compile_color(arg.value)!;
			case "gap_color":
				layer.color_b = self.compile_color(arg.value)!;
			case "rough":
			case "roughness":
				layer.rough_a = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":
				layer.metal = self.compile_scalar(arg.value)!;
			case "bump":
				layer.bump = self.compile_scalar(arg.value)!;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown hex() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_panel_lines_stage(&self, lang::Expr* e, lang::CallArg[] args)
{
	TexLayer layer = { .kind = PANEL_LINES };
	self.prog.is_procedural = true;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.fail(e, "panel_lines() expects keyword arguments");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "scale":
				layer.scale = self.compile_scalar(arg.value)!;
			case "width":
				layer.param_a = self.compile_scalar(arg.value)!;
			case "depth":
			case "bump":
				layer.bump = self.compile_scalar(arg.value)!;
			case "color":
				layer.color_a = self.compile_color(arg.value)!;
			case "rough":
			case "roughness":
				layer.rough_a = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":
				layer.metal = self.compile_scalar(arg.value)!;
			case "vary":
				layer.vary = self.compile_scalar(arg.value)!;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown panel_lines() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_emissive_stage(&self, lang::Expr* e, lang::CallArg[] args)
{
	TexLayer layer = { .kind = EMISSIVE };
	self.prog.is_procedural = true;
	foreach (i, arg : args)
	{
		if (arg.name.len == 0)
		{
			if (i == 0)
			{
				layer.color_a = self.compile_color(arg.value)!;
				continue;
			}
			self.fail(e, "emissive() accepts at most one positional argument (color)");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "color":
				layer.color_a = self.compile_color(arg.value)!;
			case "strength":
			case "emissive_strength":
				layer.emissive_strength = self.compile_scalar(arg.value)!;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown emissive() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_alpha_stage(&self, lang::Expr* e, lang::CallArg[] args)
{
	TexLayer layer = { .kind = ALPHA };
	self.prog.is_procedural = true;
	foreach (i, arg : args)
	{
		if (arg.name.len == 0)
		{
			if (i == 0)
			{
				layer.alpha = self.compile_scalar(arg.value)!;
				continue;
			}
			self.fail(e, "alpha() accepts at most one positional argument (value)");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "value":
				layer.alpha = self.compile_scalar(arg.value)!;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown alpha() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn bool tex_has_parent_segment(String raw) @local
{
	sz seg_start = 0;
	for (sz i = 0; i <= raw.len; i++)
	{
		if (i < raw.len && raw[i] != '/' && raw[i] != '\\') continue;
		if (i - seg_start == 2 && raw[seg_start] == '.' && raw[seg_start + 1] == '.')
		{
			return true;
		}
		seg_start = i + 1;
	}
	return false;
}

fn bool tex_path_is_within(String target, String root) @local
{
	String r = root;
	while (r.len > 1 && (r[^1] == '/' || r[^1] == '\\')) r = r[:r.len - 1];
	if (r.len == 1 && (r[0] == '/' || r[0] == '\\'))
	{
		return target.len > 1 && (target[0] == '/' || target[0] == '\\');
	}
	if (target.len <= r.len || !target.starts_with(r)) return false;
	char sep = target[r.len];
	return sep == '/' || sep == '\\';
}

fn void? TexCompiler.resolve_image_path(&self, lang::Expr* e, String raw_path, DString* out)
{
	if (raw_path.len == 0)
	{
		self.fail(e, "image() path cannot be empty");
		return TEX_COMPILE_ERROR~;
	}
	foreach (ch : raw_path)
	{
		if (ch == '\0')
		{
			self.fail(e, "image() path cannot contain NUL bytes");
			return TEX_COMPILE_ERROR~;
		}
	}

	if (self.sandbox_root.len > 0)
	{
		if (tex_has_parent_segment(raw_path))
		{
			self.fail_fmt(e, "Cannot load image '%s': '..' segments are not allowed under sandbox root", raw_path);
			return TEX_COMPILE_ERROR~;
		}
		if (raw_path[0] == '/' || raw_path[0] == '\\')
		{
			self.fail_fmt(e, "Cannot load image '%s': absolute paths are not allowed under sandbox root", raw_path);
			return TEX_COMPILE_ERROR~;
		}
		@pool()
		{
			Path? root_abs = self.sandbox_root.to_absolute_path(tmem);
			if (catch root_abs)
			{
				self.fail_fmt(e, "Invalid sandbox root '%s'", self.sandbox_root);
				return TEX_COMPILE_ERROR~;
			}
			Path? raw_norm = path::tnew(raw_path);
			if (catch raw_norm)
			{
				self.fail_fmt(e, "Invalid image path '%s'", raw_path);
				return TEX_COMPILE_ERROR~;
			}
			if (raw_norm.is_absolute() ?? false)
			{
				self.fail_fmt(e, "Cannot load image '%s': absolute paths are not allowed under sandbox root", raw_path);
				return TEX_COMPILE_ERROR~;
			}

			Path base_p = root_abs;
			if (self.base_dir.len > 0)
			{
				if (try b_abs = self.base_dir.to_absolute_path(tmem))
				{
					if ((String)b_abs == (String)root_abs || tex_path_is_within((String)b_abs, (String)root_abs))
					{
						base_p = b_abs;
					}
				}
			}

			Path? joined = base_p.tappend((String)raw_norm);
			if (catch joined)
			{
				self.fail_fmt(e, "Invalid image path '%s'", raw_path);
				return TEX_COMPILE_ERROR~;
			}
			String target_str = (String)joined;
			if (!tex_path_is_within(target_str, (String)root_abs))
			{
				self.fail_fmt(e, "Cannot load image '%s': path escapes sandbox root", raw_path);
				return TEX_COMPILE_ERROR~;
			}
			if (!file::exists(target_str))
			{
				self.fail_fmt(e, "Cannot load image '%s': file not found", raw_path);
				return TEX_COMPILE_ERROR~;
			}
			out.clear();
			out.append_string(target_str);
		};
		return;
	}

	bool found = false;
	@pool()
	{
		Path? raw_norm = path::tnew(raw_path);
		bool is_abs = @ok(raw_norm) ? (raw_norm.is_absolute() ?? false) : false;
		if (!is_abs && self.base_dir.len > 0)
		{
			if (try bp = path::tnew(self.base_dir))
			{
				if (try full = bp.tappend(raw_path))
				{
					if (file::exists((String)full))
					{
						out.clear();
						out.append_string((String)full);
						found = true;
					}
				}
			}
		}
		if (!found && file::exists(raw_path))
		{
			out.clear();
			out.append_string(raw_path);
			found = true;
		}
	};
	if (!found)
	{
		self.fail_fmt(e, "Cannot load image '%s': file not found", raw_path);
		return TEX_COMPILE_ERROR~;
	}
}

fn char[]? image_to_rgba8(image::Image* img, Allocator allocator) @local
{
	if (img.bit_depth == 8) return img.to_rgba(allocator);
	if (img.bit_depth != 16) return TEX_COMPILE_ERROR~;

	sz pixel_count = (sz)img.width * (sz)img.height;
	char[] out = alloc::new_array(allocator, char, pixel_count * 4);
	// PNG 16-bit samples are big-endian; the high byte maps directly to 8-bit.
	switch (img.format)
	{
		case RGBA:
			for (sz p = 0; p < pixel_count; p++)
			{
				out[p * 4 + 0] = img.pixels[p * 8 + 0];
				out[p * 4 + 1] = img.pixels[p * 8 + 2];
				out[p * 4 + 2] = img.pixels[p * 8 + 4];
				out[p * 4 + 3] = img.pixels[p * 8 + 6];
			}
		case RGB:
			for (sz p = 0; p < pixel_count; p++)
			{
				out[p * 4 + 0] = img.pixels[p * 6 + 0];
				out[p * 4 + 1] = img.pixels[p * 6 + 2];
				out[p * 4 + 2] = img.pixels[p * 6 + 4];
				out[p * 4 + 3] = 0xff;
			}
		case GRAYSCALE:
			for (sz p = 0; p < pixel_count; p++)
			{
				char g = img.pixels[p * 2];
				out[p * 4 : 3] = g;
				out[p * 4 + 3] = 0xff;
			}
		case GRAYSCALE_ALPHA:
			for (sz p = 0; p < pixel_count; p++)
			{
				out[p * 4 : 3] = img.pixels[p * 4];
				out[p * 4 + 3] = img.pixels[p * 4 + 2];
			}
	}
	return out;
}

fn TexImage? TexCompiler.load_tex_image(&self, lang::Expr* e, String raw_path)
{
	DString resolved;
	resolved.init(self.prog.allocator, 128);
	defer resolved.free();
	self.resolve_image_path(e, raw_path, &resolved)!;

	char[]? raw_bytes = file::load(self.prog.allocator, resolved.str_view());
	if (catch raw_bytes)
	{
		self.fail_fmt(e, "Cannot read image '%s'", raw_path);
		return TEX_COMPILE_ERROR~;
	}
	defer alloc::free(self.prog.allocator, raw_bytes);

	image::Image? decoded;
	if (raw_bytes.len >= 8
		&& raw_bytes[0] == 0x89 && raw_bytes[1] == 'P' && raw_bytes[2] == 'N' && raw_bytes[3] == 'G')
	{
		decoded = image::png::load_bytes(raw_bytes, self.prog.allocator);
	}
	else if (raw_bytes.len >= 2 && raw_bytes[0] == 0xFF && raw_bytes[1] == 0xD8)
	{
		decoded = image::jpeg::load_bytes(raw_bytes, self.prog.allocator);
	}
	else
	{
		self.fail_fmt(e, "Unsupported image format for '%s' (expected PNG or JPEG)", raw_path);
		return TEX_COMPILE_ERROR~;
	}

	if (catch decoded)
	{
		self.fail_fmt(e, "Failed to decode image '%s'", raw_path);
		return TEX_COMPILE_ERROR~;
	}
	defer decoded.free();

	if (decoded.width == 0 || decoded.height == 0)
	{
		self.fail_fmt(e, "Image '%s' has empty dimensions", raw_path);
		return TEX_COMPILE_ERROR~;
	}

	char[]? rgba = image_to_rgba8(&decoded, self.prog.allocator);
	if (catch rgba)
	{
		self.fail_fmt(e, "Unsupported bit depth in image '%s'", raw_path);
		return TEX_COMPILE_ERROR~;
	}

	return {
		.allocator = self.prog.allocator,
		.width = decoded.width,
		.height = decoded.height,
		.rgba = rgba,
	};
}

fn void? TexCompiler.compile_image_stage(&self, lang::Expr* e, lang::CallArg[] args)
{
	TexLayer layer = { .kind = IMAGE };
	String img_path = "";
	bool has_path = false;
	lang::Expr* path_expr = e;

	foreach (i, arg : args)
	{
		String k = arg.name;
		if ((k.len == 0 && i == 0) || k == "path")
		{
			if (has_path)
			{
				self.fail(e, "image() received duplicate path argument");
				return TEX_COMPILE_ERROR~;
			}
			lang::Expr* pe = self.ast.expr(arg.value);
			if (pe.kind != STRING)
			{
				self.fail(pe, "image() path must be a string literal");
				return TEX_COMPILE_ERROR~;
			}
			img_path = pe.text;
			path_expr = pe;
			has_path = true;
			continue;
		}
		if (k.len == 0)
		{
			self.fail(e, "image() takes keyword arguments after the texture path");
			return TEX_COMPILE_ERROR~;
		}
		switch (k)
		{
			case "scale":
				layer.scale = self.compile_scalar(arg.value)!;
			case "strength":
				layer.strength = self.compile_scalar(arg.value)!;
			case "rough":
			case "roughness":
				layer.rough_a = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":
				layer.metal = self.compile_scalar(arg.value)!;
			case "bump":
				layer.bump = self.compile_scalar(arg.value)!;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown image() argument '%s'", k);
				return TEX_COMPILE_ERROR~;
		}
	}

	if (!has_path)
	{
		self.fail(e, "image() requires a texture path argument");
		return TEX_COMPILE_ERROR~;
	}

	TexImage img = self.load_tex_image(path_expr, img_path)!;
	layer.image_idx = self.prog.images.len();
	self.prog.images.push(img);
	self.prog.is_procedural = true;
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_stage(&self, lang::ExprId id, bool is_first)
{
	lang::Expr* e = self.ast.expr(id);
	if (e.kind != CALL)
	{
		self.fail(e, "Each stage in a Tex-Pipe material must be a function call");
		return TEX_COMPILE_ERROR~;
	}
	lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
	String callee = e.call.callee;

	if (is_first)
	{
		switch (callee)
		{
			case "pbr":
				self.compile_pbr_stage(e, args)!;
				return;
			case "preset":
				self.compile_preset_stage(e, args)!;
				return;
			default:
				self.fail_fmt(e, "Tex-Pipe material must start with pbr() or preset(), got '%s'", callee);
				return TEX_COMPILE_ERROR~;
		}
	}

	switch (callee)
	{
		case "layer":
		case "coat":
			self.compile_layer_stage(e, args)!;
		case "bump":
			self.compile_bump_stage(e, args)!;
		case "stripe":
			self.compile_stripe_stage(e, args)!;
		case "weave":
			self.compile_weave_stage(e, args)!;
		case "checker":
			self.compile_checker_stage(e, args)!;
		case "bricks":
			self.compile_bricks_stage(e, args)!;
		case "hex":
			self.compile_hex_stage(e, args)!;
		case "panel_lines":
			self.compile_panel_lines_stage(e, args)!;
		case "emissive":
			self.compile_emissive_stage(e, args)!;
		case "alpha":
			self.compile_alpha_stage(e, args)!;
		case "image":
		case "tex":
			self.compile_image_stage(e, args)!;
		default:
			self.fail_fmt(e, "Unknown Tex-Pipe stage '%s'", callee);
			return TEX_COMPILE_ERROR~;
	}
}

fn void collect_pipe_stages(lang::Program* ast, lang::ExprId id, List {lang::ExprId}* out) @private
{
	lang::Expr* e = ast.expr(id);
	if (e.kind == PIPE)
	{
		collect_pipe_stages(ast, e.pipe.left, out);
		collect_pipe_stages(ast, e.pipe.right, out);
		return;
	}
	out.push(id);
}

<*
 Compile a `.kiln` Tex-Pipe material AST expression into a zero-allocation `TexProgram`.

 @param [&in] ast : "Parsed `.kiln` program owning `root`"
 @param root : "Root expression id (typically from a `MATERIAL` statement)"
 @param [in] bindings : "Optional scalar and color variables visible from enclosing script scope"
 @param [&inout] allocator : "Owner allocator for the compiled `TexProgram`"
 @param [inout] err_out : "Optional buffer receiving `line:col: message` on failure"
 @param [in] base_dir : "Optional script directory used to resolve relative `image()` paths"
 @param [in] sandbox_root : "Optional sandbox directory restricting `image()` file access"
 @require root >= 0 && (sz)root < ast.exprs.len() : "Root ExprId out of range"

 @return "Compiled `TexProgram`. Caller frees with `TexProgram.free()`"
 @return? TEX_COMPILE_ERROR
*>
fn TexProgram? compile_tex_program(
	lang::Program* ast,
	lang::ExprId root,
	TexBinding[] bindings = {},
	Allocator allocator = mem,
	DString* err_out = null,
	String base_dir = "",
	String sandbox_root = "")
{
	if (err_out != null) err_out.clear();

	TexProgram prog;
	prog.init(allocator);
	defer catch prog.free();

	List {lang::ExprId} stages;
	stages.init(allocator);
	defer stages.free();
	collect_pipe_stages(ast, root, &stages);

	TexCompiler compiler = {
		.ast = ast,
		.prog = &prog,
		.bindings = bindings,
		.err_out = err_out,
		.base_dir = base_dir,
		.sandbox_root = sandbox_root,
	};

	foreach (i, stage_id : stages)
	{
		compiler.compile_stage(stage_id, i == 0)!;
	}
	return prog;
}
