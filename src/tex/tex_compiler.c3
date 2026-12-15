<*
 Typed Tex-Graph AST compiler targeting kiln's zero-allocation register bytecode VM.

 Compiles `.kiln` material blocks (`material foo { ... }`), pipe expressions, multi-output
 3D pattern nodes, atomic value/color filters, 3D domain warps and tangent-plane slope blur,
 2D spatial anchor passes, sandboxed image nodes, user `def` macro expansions, and external
 material reuse/blending into a self-contained `TexProgram`.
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

<* User or imported `def` macro descriptor visible during Tex-Graph compilation. *>
struct TexMacroBinding
{
	<* Macro identifier name (borrowed during compilation). *>
	String name;
	<* Parsed AST program owning parameter definitions and body expression. *>
	lang::Program* ast;
	<* Starting offset in `ast.params`. *>
	sz param_start;
	<* Number of declared parameters. *>
	sz param_count;
	<* Body expression id inside `ast`. *>
	lang::ExprId body;
}

<* Previously defined scene material visible for reuse or blending inside a Tex-Graph. *>
struct TexMaterialBinding
{
	<* Material identifier name (borrowed during compilation). *>
	String name;
	<* Compiled procedural shader if available; `null` falls back to `flat`. *>
	TexProgram* prog;
	<* Flat PBR definition used when `prog == null`. *>
	mesh::MaterialDef flat;
}

const int MAX_TEX_MACRO_DEPTH @local = 16;
const int MAX_TEX_REEMIT_DEPTH @local = 16;
const int MAX_TEX_INFER_DEPTH @local = 16;

enum TexSymKind : char @local
{
	SYM_SCALAR,
	SYM_COLOR,
	SYM_PATTERN,
	SYM_MATERIAL,
	SYM_STRING,
	SYM_AST_REF,
}

enum TexExprType : char @local
{
	TY_SCALAR,
	TY_COLOR,
	TY_PATTERN,
	TY_MATERIAL,
	TY_STRING,
	TY_OTHER,
}

struct TexSym @local
{
	String name;
	TexSymKind kind;
	uint reg;
	bool owns_mreg;
	bool is_const;
	bool has_alpha;
	float const_scalar;
	Vec4f const_color;
	String str_val;
	bool has_spatial_pass;
	uint spatial_pass_idx;
	lang::Program* def_ast;
	lang::ExprId def_expr;
	sz def_sym_floor;
	sz def_sym_limit;
}

struct LoadedImageKey @local
{
	String resolved_path; // owned by `prog.allocator`
	uint layer;
	int img_idx;
}

struct TexCompiler @local
{
	lang::Program* ast;
	TexProgram* prog;
	TexBinding[] bindings;
	TexMacroBinding[] macros;
	TexMaterialBinding[] materials;
	DString* err_out;
	String base_dir;
	String sandbox_root;
	List {TexExprOp}* cur_buf;
	bool uses_ctx;
	bool cur_color_has_alpha;
	sz cur_sstack;
	sz cur_cstack;
	List {TexSym} syms;
	List {LoadedImageKey} loaded_images;
	sz sym_floor;
	sz sym_limit;
	uint next_sreg;
	uint next_creg;
	uint next_preg;
	ushort mreg_used;
	int warp_depth;
	int fallback_depth;
	int macro_depth;
	int reemit_depth;
	int infer_depth;
	bool has_tileable_set;
	bool has_flipbook_set;
	bool has_flipbook_loop_set;
	bool has_uv_scale_set;
	bool has_uv_offset_set;
	bool has_uv_rot_set;
	bool has_ktx_hint_set;
	bool has_ior_set;
	bool has_unlit_set;
	bool has_attenuation_set;
	bool has_dispersion_set;
	bool has_double_sided_set;
	bool load_mat_implicit_tileable;
}

fn void TexCompiler.free_loaded_images(&self)
{
	foreach (&k : self.loaded_images)
	{
		if (k.resolved_path.len > 0) alloc::free(self.prog.allocator, k.resolved_path);
	}
	self.loaded_images.free();
}

// --- Error & stack helpers ---

fn void TexCompiler.fail(&self, lang::Expr* e, String msg)
{
	if (self.err_out == null) return;
	self.err_out.clear();
	self.err_out.appendf("%d:%d: %s", e.line, e.col, msg);
}

fn void TexCompiler.fail_at(&self, sz line, sz col, String msg)
{
	if (self.err_out == null) return;
	self.err_out.clear();
	self.err_out.appendf("%d:%d: %s", line, col, msg);
}

fn void TexCompiler.fail_fmt(&self, lang::Expr* e, String fmt, String arg)
{
	if (self.err_out == null) return;
	self.err_out.clear();
	self.err_out.appendf("%d:%d: ", e.line, e.col);
	self.err_out.appendf(fmt, arg);
}

fn void? TexCompiler.push_sstack(&self, lang::Expr* e, sz delta)
{
	self.cur_sstack += delta;
	if (self.cur_sstack > TEX_VM_STACK_CAP)
	{
		self.fail(e, "Texture expression exceeds maximum scalar VM stack depth (64)");
		return TEX_COMPILE_ERROR~;
	}
}

fn void? TexCompiler.push_cstack(&self, lang::Expr* e, sz delta)
{
	self.cur_cstack += delta;
	if (self.cur_cstack > TEX_VM_CSTACK_CAP)
	{
		self.fail(e, "Texture expression exceeds maximum color VM stack depth (16)");
		return TEX_COMPILE_ERROR~;
	}
}

fn sz TexCompiler.emit(&self, TexExprOp ins)
{
	sz idx = self.cur_buf.len();
	self.cur_buf.push(ins);
	return idx;
}

// --- Register allocation & lookup ---

fn uint? TexCompiler.alloc_sreg(&self, lang::Expr* e)
{
	if (self.next_sreg >= (uint)TEX_VM_SREG_CAP)
	{
		self.fail(e, "Material exceeds maximum scalar register limit (64)");
		return TEX_COMPILE_ERROR~;
	}
	return self.next_sreg++;
}

fn uint? TexCompiler.alloc_creg(&self, lang::Expr* e)
{
	if (self.next_creg >= (uint)TEX_VM_CREG_CAP)
	{
		self.fail(e, "Material exceeds maximum color register limit (16)");
		return TEX_COMPILE_ERROR~;
	}
	return self.next_creg++;
}

fn uint? TexCompiler.alloc_preg(&self, lang::Expr* e)
{
	if (self.next_preg >= (uint)TEX_VM_PREG_CAP)
	{
		self.fail(e, "Material exceeds maximum pattern register limit (16)");
		return TEX_COMPILE_ERROR~;
	}
	return self.next_preg++;
}

fn uint? TexCompiler.alloc_mreg(&self, lang::Expr* e)
{
	for (uint i = 0; i < (uint)TEX_VM_MREG_CAP; i++)
	{
		ushort bit = (ushort)(1u << i);
		if ((self.mreg_used & bit) == 0)
		{
			self.mreg_used |= bit;
			return i;
		}
	}
	self.fail(e, "Material exceeds maximum concurrent material register limit (16)");
	return TEX_COMPILE_ERROR~;
}

fn void TexCompiler.free_mreg(&self, uint reg)
{
	if (reg < (uint)TEX_VM_MREG_CAP)
	{
		self.mreg_used &= ~(ushort)(1u << reg);
	}
}

fn TexSym*? TexCompiler.find_sym(&self, String name)
{
	sz top = math::min(self.sym_limit, self.syms.len());
	for (sz i = top - 1; i >= self.sym_floor; i--)
	{
		if (self.syms[i].name == name) return self.syms.get_ref(i);
	}
	return TEX_COMPILE_ERROR~;
}

fn TexBinding*? TexCompiler.find_binding(&self, String name)
{
	foreach (&b : self.bindings)
	{
		if (b.name == name) return b;
	}
	return TEX_COMPILE_ERROR~;
}

fn TexMacroBinding*? TexCompiler.find_macro(&self, String name)
{
	foreach (&m : self.macros)
	{
		if (m.name == name) return m;
	}
	return TEX_COMPILE_ERROR~;
}

fn TexMaterialBinding*? TexCompiler.find_material(&self, String name)
{
	foreach (&m : self.materials)
	{
		if (m.name == name) return m;
	}
	return TEX_COMPILE_ERROR~;
}

// --- Enum / string parsers ---

fn bool TexCompiler.try_resolve_string_arg(&self, lang::ExprId id, String* out)
{
	lang::Expr* e = self.ast.expr(id);
	if (e.kind == STRING)
	{
		*out = e.text;
		return true;
	}
	if (e.kind == IDENT)
	{
		if (try sym = self.find_sym(e.name))
		{
			if (sym.kind == SYM_STRING)
			{
				*out = sym.str_val;
				return true;
			}
			if (sym.kind == SYM_AST_REF && self.reemit_depth < MAX_TEX_REEMIT_DEPTH)
			{
				lang::Program* prev_ast = self.ast;
				sz prev_floor = self.sym_floor;
				sz prev_limit = self.sym_limit;
				self.reemit_depth++;
				self.ast = sym.def_ast;
				self.sym_floor = sym.def_sym_floor;
				self.sym_limit = sym.def_sym_limit;
				defer
				{
					self.ast = prev_ast;
					self.sym_floor = prev_floor;
					self.sym_limit = prev_limit;
					self.reemit_depth--;
				}
				return self.try_resolve_string_arg(sym.def_expr, out);
			}
		}
		if (try b = self.find_binding(e.name))
		{
			if (b.is_string)
			{
				*out = b.str_val;
				return true;
			}
		}
	}
	return false;
}

fn String? TexCompiler.resolve_string_arg(&self, lang::ExprId id, String what, bool allow_ident = false)
{
	String s;
	if (self.try_resolve_string_arg(id, &s)) return s;
	lang::Expr* e = self.ast.expr(id);
	if (allow_ident && e.kind == IDENT) return e.name;
	self.fail_fmt(e, "Expected string for %s", what);
	return TEX_COMPILE_ERROR~;
}

fn TexBlendMode? TexCompiler.parse_blend_mode(&self, lang::Expr* e, String raw)
{
	char[32] buf;
	if (raw.len == 0 || raw.len > buf.len)
	{
		self.fail_fmt(e, "Unknown blend mode '%s'", raw);
		return TEX_COMPILE_ERROR~;
	}
	for (sz i = 0; i < raw.len; i++)
	{
		char c = raw[i];
		if (c >= 'A' && c <= 'Z') c = (char)(c + ('a' - 'A'));
		buf[i] = c;
	}
	switch ((String)buf[:raw.len])
	{
		case "normal":
		case "copy":
			return NORMAL;
		case "multiply":
		case "mul":
			return MULTIPLY;
		case "screen":
			return SCREEN;
		case "overlay":
			return OVERLAY;
		case "soft_light":
		case "softlight":
			return SOFT_LIGHT;
		case "add":
		case "plus":
			return ADD;
		case "sub":
		case "subtract":
			return SUBTRACT;
		case "min":
		case "darken":
			return MIN;
		case "max":
		case "lighten":
			return MAX;
		default:
			self.fail_fmt(e, "Unknown blend mode '%s'", raw);
			return TEX_COMPILE_ERROR~;
	}
}

fn TexHeightBlendMode? TexCompiler.parse_height_blend_mode(&self, lang::Expr* e, String raw)
{
	char[16] buf;
	if (raw.len == 0 || raw.len > buf.len)
	{
		self.fail_fmt(e, "Unknown height_blend mode '%s'", raw);
		return TEX_COMPILE_ERROR~;
	}
	for (sz i = 0; i < raw.len; i++)
	{
		char c = raw[i];
		if (c >= 'A' && c <= 'Z') c = (char)(c + ('a' - 'A'));
		buf[i] = c;
	}
	switch ((String)buf[:raw.len])
	{
		case "replace": return REPLACE;
		case "add":     return ADD;
		case "max":     return MAX;
		case "min":     return MIN;
		default:
			self.fail_fmt(e, "Unknown height_blend mode '%s' (expected replace, add, max, or min)", raw);
			return TEX_COMPILE_ERROR~;
	}
}

fn TexSlopeBlurMode? TexCompiler.parse_slope_blur_mode(&self, lang::Expr* e, String raw)
{
	char[16] buf;
	if (raw.len == 0 || raw.len > buf.len)
	{
		self.fail_fmt(e, "Unknown slope_blur mode '%s'", raw);
		return TEX_COMPILE_ERROR~;
	}
	for (sz i = 0; i < raw.len; i++)
	{
		char c = raw[i];
		if (c >= 'A' && c <= 'Z') c = (char)(c + ('a' - 'A'));
		buf[i] = c;
	}
	switch ((String)buf[:raw.len])
	{
		case "min":  return MIN;
		case "max":  return MAX;
		case "avg":
		case "blur": return AVG;
		default:
			self.fail_fmt(e, "Unknown slope_blur mode '%s' (expected min, max, or avg)", raw);
			return TEX_COMPILE_ERROR~;
	}
}

fn int? TexCompiler.parse_image_channel(&self, lang::Expr* e, String raw)
{
	char[16] buf;
	if (raw.len == 0 || raw.len > buf.len)
	{
		self.fail_fmt(e, "Unknown image_gray channel '%s'", raw);
		return TEX_COMPILE_ERROR~;
	}
	for (sz i = 0; i < raw.len; i++)
	{
		char c = raw[i];
		if (c >= 'A' && c <= 'Z') c = (char)(c + ('a' - 'A'));
		buf[i] = c;
	}
	switch ((String)buf[:raw.len])
	{
		case "luma":
		case "y":     return 0;
		case "r":
		case "red":   return 1;
		case "g":
		case "green": return 2;
		case "b":
		case "blue":  return 3;
		case "a":
		case "alpha": return 4;
		default:
			self.fail_fmt(e, "Unknown image_gray channel '%s' (expected luma, r, g, b, or a)", raw);
			return TEX_COMPILE_ERROR~;
	}
}

fn int? TexCompiler.parse_image_mode(&self, lang::Expr* e, String raw)
{
	char[16] buf;
	if (raw.len == 0 || raw.len > buf.len)
	{
		self.fail_fmt(e, "Unknown image projection mode '%s'", raw);
		return TEX_COMPILE_ERROR~;
	}
	for (sz i = 0; i < raw.len; i++)
	{
		char c = raw[i];
		if (c >= 'A' && c <= 'Z') c = (char)(c + ('a' - 'A'));
		buf[i] = c;
	}
	switch ((String)buf[:raw.len])
	{
		case "triplanar": return 0;
		case "uv":        return 1;
		default:
			self.fail_fmt(e, "Unknown image mode '%s' (expected triplanar or uv)", raw);
			return TEX_COMPILE_ERROR~;
	}
}

fn KtxHint? TexCompiler.parse_ktx_hint(&self, lang::Expr* e, String raw)
{
	char[16] buf;
	if (raw.len == 0 || raw.len > buf.len)
	{
		self.fail_fmt(e, "Unknown ktx compression hint '%s' (expected \"auto\", \"uastc\", or \"etc1s\")", raw);
		return TEX_COMPILE_ERROR~;
	}
	for (sz i = 0; i < raw.len; i++)
	{
		char c = raw[i];
		if (c >= 'A' && c <= 'Z') c = (char)(c + ('a' - 'A'));
		buf[i] = c;
	}
	switch ((String)buf[:raw.len])
	{
		case "auto":  return AUTO;
		case "uastc": return UASTC;
		case "etc1s": return ETC1S;
		default:
			self.fail_fmt(e, "Unknown ktx compression hint '%s' (expected \"auto\", \"uastc\", or \"etc1s\")", raw);
			return TEX_COMPILE_ERROR~;
	}
}

fn TexStripeAxis? TexCompiler.compile_stripe_axis(&self, lang::ExprId id)
{
	lang::Expr* e = self.ast.expr(id);
	String raw = self.resolve_string_arg(id, "stripe axis", allow_ident: true)!;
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

fn Vec3f? TexCompiler.compile_dir_arg(&self, lang::ExprId id)
{
	lang::Expr* e = self.ast.expr(id);
	if (e.kind == IDENT)
	{
		if (try sym = self.find_sym(e.name))
		{
			if (sym.kind == SYM_AST_REF && self.reemit_depth < MAX_TEX_REEMIT_DEPTH)
			{
				lang::Program* prev_ast = self.ast;
				sz prev_floor = self.sym_floor;
				sz prev_limit = self.sym_limit;
				self.reemit_depth++;
				self.ast = sym.def_ast;
				self.sym_floor = sym.def_sym_floor;
				self.sym_limit = sym.def_sym_limit;
				defer
				{
					self.ast = prev_ast;
					self.sym_floor = prev_floor;
					self.sym_limit = prev_limit;
					self.reemit_depth--;
				}
				return self.compile_dir_arg(sym.def_expr);
			}
			if (sym.kind == SYM_STRING)
			{
				return self.parse_dir_string(e, sym.str_val);
			}
		}
		return self.parse_dir_string(e, e.name);
	}
	if (e.kind == STRING)
	{
		return self.parse_dir_string(e, e.text);
	}
	if (e.kind == UNARY && e.unary.op == NEG)
	{
		Vec3f inner = self.compile_dir_arg(e.unary.operand)!;
		return { -inner.x, -inner.y, -inner.z };
	}
	if (e.kind == TUPLE)
	{
		lang::ExprId[] elems = self.ast.expr_arg_slice(e.elems.elem_start, e.elems.elem_count);
		if (elems.len != 3)
		{
			self.fail(e, "dir_warp(dir=...) tuple must have 3 components (x, y, z)");
			return TEX_COMPILE_ERROR~;
		}
		TexExprRef rx = self.compile_scalar(elems[0])!;
		TexExprRef ry = self.compile_scalar(elems[1])!;
		TexExprRef rz = self.compile_scalar(elems[2])!;
		if (!rx.is_const || !ry.is_const || !rz.is_const)
		{
			self.fail(e, "dir_warp(dir=...) components must be constant numbers");
			return TEX_COMPILE_ERROR~;
		}
		Vec3f d = kmath::vec3f_safe_norm({ rx.const_val, ry.const_val, rz.const_val });
		if (d.dot(d) < 0.5f) return { 0.0f, -1.0f, 0.0f };
		return d;
	}
	self.fail(e, "dir_warp(dir=...) expects a 3-tuple (x, y, z) or axis (x, y, z)");
	return TEX_COMPILE_ERROR~;
}

fn Vec3f? TexCompiler.parse_dir_string(&self, lang::Expr* e, String raw)
{
	switch (raw)
	{
		case "x": case "+x": case "X": return { 1.0f, 0.0f, 0.0f };
		case "-x": case "-X":          return { -1.0f, 0.0f, 0.0f };
		case "y": case "+y": case "Y": return { 0.0f, 1.0f, 0.0f };
		case "-y": case "-Y":          return { 0.0f, -1.0f, 0.0f };
		case "z": case "+z": case "Z": return { 0.0f, 0.0f, 1.0f };
		case "-z": case "-Z":          return { 0.0f, 0.0f, -1.0f };
		default:
			self.fail_fmt(e, "Unknown dir_warp direction '%s'", raw);
			return TEX_COMPILE_ERROR~;
	}
}

fn bool is_shader_builtin_scalar_ident(String name) @local
{
	switch (name)
	{
		case "x": case "y": case "z":
		case "bx": case "by": case "bz":
		case "nx": case "ny": case "nz":
		case "bent_nx": case "bent_ny": case "bent_nz":
		case "ao": case "contact_ao": case "thickness":
		case "edge_wear": case "wear":
		case "cavity": case "curvature": case "curv":
		case "u": case "v":
		case "time":
		case "pi": case "PI":
			return true;
		default:
			return false;
	}
}

fn bool is_pattern_callee(String name) @local
{
	switch (name)
	{
		case "tile_grid":
		case "voronoi":
		case "planks":
		case "cracks":
		case "wood_grain":
		case "uneven_bricks":
		case "weave_grid":
		case "tiler":
		case "splatter":
			return true;
		default:
			return false;
	}
}

fn bool is_material_stage_callee(String name) @local
{
	switch (name)
	{
		case "layer":
		case "coat":
		case "bump":
		case "stripe":
		case "weave":
		case "checker":
		case "bricks":
		case "hex":
		case "panel_lines":
		case "emissive":
		case "alpha":
		case "sheen":
		case "clearcoat":
		case "ior":
		case "unlit":
		case "anisotropy":
		case "specular":
		case "transmission":
		case "volume":
		case "dispersion":
		case "image":
		case "tex":
		case "mat_blend":
		case "tile":
		case "uv_transform":
			return true;
		default:
			return false;
	}
}

fn TexSymKind expr_type_to_sym_kind(TexExprType t) @local
{
	switch (t)
	{
		case TY_SCALAR:   return SYM_SCALAR;
		case TY_COLOR:    return SYM_COLOR;
		case TY_PATTERN:  return SYM_PATTERN;
		case TY_MATERIAL: return SYM_MATERIAL;
		case TY_STRING:   return SYM_STRING;
		case TY_OTHER:    return SYM_AST_REF;
	}
}

// --- Static expression type inference ---

fn TexExprType TexCompiler.infer_macro_call_type(&self, TexMacroBinding* m, lang::CallArg[] args, bool has_piped, TexExprType piped_ty)
{
	if (self.infer_depth >= MAX_TEX_INFER_DEPTH) return TY_SCALAR;
	self.infer_depth++;
	defer self.infer_depth--;

	lang::ParamDef[] params = m.ast.param_slice(m.param_start, m.param_count);
	sz saved_syms_len = self.syms.len();
	lang::Program* prev_ast = self.ast;
	sz prev_floor = self.sym_floor;
	sz prev_limit = self.sym_limit;

	// Infer caller argument types first in the caller's lexical scope.
	TexExprType[32] arg_types;
	bool[32] arg_set;
	sz pos_idx = 0;
	if (has_piped && params.len > 0 && pos_idx < 32)
	{
		arg_types[0] = piped_ty;
		arg_set[0] = true;
		pos_idx = 1;
	}
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (pos_idx < params.len && pos_idx < 32)
			{
				arg_types[pos_idx] = self.infer_expr_type(arg.value);
				arg_set[pos_idx] = true;
			}
			pos_idx++;
		}
		else
		{
			foreach (pi, p : params)
			{
				if (p.name == arg.name && pi < 32)
				{
					arg_types[pi] = self.infer_expr_type(arg.value);
					arg_set[pi] = true;
					break;
				}
			}
		}
	}

	sz new_floor = self.syms.len();
	self.ast = m.ast;
	self.sym_floor = new_floor;
	self.sym_limit = new_floor;
	defer
	{
		while (self.syms.len() > saved_syms_len) (void)self.syms.pop();
		self.ast = prev_ast;
		self.sym_floor = prev_floor;
		self.sym_limit = prev_limit;
	}

	foreach (pi, p : params)
	{
		TexExprType pt = TY_SCALAR;
		if (pi < 32 && arg_set[pi])
		{
			pt = arg_types[pi];
		}
		else if (p.default_value != lang::NO_EXPR)
		{
			pt = self.infer_expr_type(p.default_value);
		}
		self.syms.push({ .name = p.name, .kind = expr_type_to_sym_kind(pt) });
		self.sym_limit = self.syms.len();
	}

	return self.infer_expr_type(m.body);
}

fn TexExprType TexCompiler.infer_expr_type(&self, lang::ExprId id)
{
	if (self.infer_depth >= MAX_TEX_INFER_DEPTH) return TY_SCALAR;
	lang::Expr* e = self.ast.expr(id);

	switch (e.kind)
	{
		case NUMBER:
		case BOOL:
		case BINARY:
		case FIELD:
			return TY_SCALAR;

		case UNARY:
			if (e.unary.op == NEG && self.ast.expr(e.unary.operand).kind == TUPLE) return TY_OTHER;
			return TY_SCALAR;

		case STRING:
			if (@ok(kmath::parse_hex_color(e.text))) return TY_COLOR;
			return TY_STRING;

		case TUPLE:
			return (e.elems.elem_count == 3 || e.elems.elem_count == 4) ? TY_COLOR : TY_OTHER;

		case LIST:
		case LIST_COMP:
			return TY_OTHER;

		case INDEX:
			return TY_SCALAR;

		case TERNARY:
			self.infer_depth++;
			TexExprType t = self.infer_expr_type(e.ternary.then_expr);
			self.infer_depth--;
			return t == TY_COLOR ? TY_COLOR : TY_SCALAR;

		case IDENT:
			if (try sym = self.find_sym(e.name))
			{
				switch (sym.kind)
				{
					case SYM_SCALAR:   return TY_SCALAR;
					case SYM_COLOR:    return TY_COLOR;
					case SYM_PATTERN:  return TY_PATTERN;
					case SYM_MATERIAL: return TY_MATERIAL;
					case SYM_STRING:   return TY_STRING;
					case SYM_AST_REF:
						lang::Program* prev_ast = self.ast;
						sz prev_floor = self.sym_floor;
						sz prev_limit = self.sym_limit;
						self.infer_depth++;
						self.ast = sym.def_ast;
						self.sym_floor = sym.def_sym_floor;
						self.sym_limit = sym.def_sym_limit;
						TexExprType t = self.infer_expr_type(sym.def_expr);
						self.ast = prev_ast;
						self.sym_floor = prev_floor;
						self.sym_limit = prev_limit;
						self.infer_depth--;
						return t;
				}
			}
			if (is_shader_builtin_scalar_ident(e.name)) return TY_SCALAR;
			if (@ok(self.find_material(e.name))) return TY_MATERIAL;
			if (try b = self.find_binding(e.name))
			{
				if (b.is_color) return TY_COLOR;
				if (b.is_string || b.tuple_len > 0) return TY_OTHER;
				return TY_SCALAR;
			}
			return TY_SCALAR;

		case CALL:
			String callee = e.call.callee;
			if (is_pattern_callee(callee)) return TY_PATTERN;
			switch (callee)
			{
				case "pbr":
				case "preset":
				case "material":
				case "mat_blend":
				case "load_mat":
					return TY_MATERIAL;
				case "rgb":
				case "rgba":
				case "gradient":
				case "hsl":
				case "tint":
				case "image_color":
				case "image_normal":
				case "metal_f0":
					return TY_COLOR;
				case "mask_ellipsoid":
				case "mask_capsule":
					return TY_SCALAR;
				case "decal_proj":
					lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
					lang::ExprId src_id = lang::NO_EXPR;
					foreach (arg : args)
					{
						if (arg.name == "source" || arg.name == "src" || arg.name == "path")
						{
							src_id = arg.value;
							break;
						}
						if (arg.name.len == 0 && src_id == lang::NO_EXPR)
						{
							src_id = arg.value;
						}
					}
					if (src_id != lang::NO_EXPR)
					{
						self.infer_depth++;
						TexExprType st = self.infer_expr_type(src_id);
						self.infer_depth--;
						if (st == TY_COLOR || st == TY_STRING) return TY_COLOR;
					}
					return TY_SCALAR;
				case "blend":
				case "warp":
				case "dir_warp":
				case "slope_blur":
				case "lerp":
				case "mix":
					lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
					if (args.len > 0)
					{
						self.infer_depth++;
						TexExprType t = self.infer_expr_type(args[0].value);
						self.infer_depth--;
						return t == TY_COLOR ? TY_COLOR : TY_SCALAR;
					}
					return TY_SCALAR;
				case "cell_uv":
					lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
					lang::ExprId target_id = lang::NO_EXPR;
					foreach (arg : args)
					{
						if (arg.name == "target")
						{
							target_id = arg.value;
							break;
						}
						if (arg.name.len == 0 && target_id == lang::NO_EXPR)
						{
							target_id = arg.value;
						}
					}
					if (target_id != lang::NO_EXPR)
					{
						self.infer_depth++;
						TexExprType t = self.infer_expr_type(target_id);
						self.infer_depth--;
						if (t == TY_COLOR) return TY_COLOR;
						if (t == TY_PATTERN) return TY_PATTERN;
					}
					return TY_SCALAR;
				default:
					if (try m = self.find_macro(callee))
					{
						lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
						return self.infer_macro_call_type(m, args, false, TY_SCALAR);
					}
					return TY_SCALAR;
			}

		case PIPE:
			self.infer_depth++;
			TexExprType lhs_ty = self.infer_expr_type(e.pipe.left);
			self.infer_depth--;
			lang::Expr* rhs = self.ast.expr(e.pipe.right);
			if (rhs.kind != CALL) return lhs_ty;
			String callee = rhs.call.callee;
			if (is_material_stage_callee(callee)) return TY_MATERIAL;
			switch (callee)
			{
				case "gradient":
				case "hsl":
				case "tint":
					return TY_COLOR;
				case "tiler":
				case "splatter":
					return TY_PATTERN;
				case "invert":
				case "levels":
				case "hist_scan":
				case "hist_range":
				case "curve":
				case "blur":
				case "sharpen":
				case "height_curv":
				case "height_ao":
				case "bevel_map":
				case "dir_blur":
				case "edge_detect":
				case "dilate":
				case "erode":
				case "buffer":
				case "sd_union":
				case "sd_sub":
				case "sd_intersect":
				case "sd_smin":
				case "sd_smax":
				case "sd_annular":
				case "sd_show":
					return TY_SCALAR;
				case "blend":
				case "warp":
				case "dir_warp":
				case "slope_blur":
					return lhs_ty == TY_COLOR ? TY_COLOR : TY_SCALAR;
				case "cell_uv":
					if (lhs_ty == TY_COLOR) return TY_COLOR;
					if (lhs_ty == TY_PATTERN) return TY_PATTERN;
					return TY_SCALAR;
				case "decal_proj":
					if (lhs_ty == TY_MATERIAL) return TY_MATERIAL;
					if (lhs_ty == TY_COLOR || lhs_ty == TY_STRING) return TY_COLOR;
					return TY_SCALAR;
				default:
					if (try m = self.find_macro(callee))
					{
						lang::CallArg[] args = self.ast.call_arg_slice(rhs.call.arg_start, rhs.call.arg_count);
						return self.infer_macro_call_type(m, args, true, lhs_ty);
					}
					return lhs_ty;
			}

		case BLOCK:
			self.infer_depth++;
			sz saved_syms = self.syms.len();
			sz saved_limit = self.sym_limit;
			defer
			{
				while (self.syms.len() > saved_syms) (void)self.syms.pop();
				self.sym_limit = saved_limit;
				self.infer_depth--;
			}
			lang::StmtId[] stmts = self.ast.block_stmt_slice(e.block.stmt_start, e.block.stmt_count);
			foreach (sid : stmts)
			{
				lang::Stmt st = *self.ast.stmt(sid);
				if (st.kind == ASSIGN)
				{
					TexExprType at = self.infer_expr_type(st.assign.value);
					self.syms.push({ .name = st.assign.name, .kind = expr_type_to_sym_kind(at) });
					self.sym_limit = self.syms.len();
				}
			}
			return self.infer_expr_type(e.block.result);
	}
}

// --- Image path resolution & loading (sandbox-enforced) ---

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

fn void? TexCompiler.resolve_image_path(&self, lang::Expr* e, String raw_path, DString* out, bool allow_dir = false)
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
			bool ok_exists = allow_dir ? (file::is_file(target_str) || file::is_dir(target_str)) : file::exists(target_str);
			if (!ok_exists)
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
					String fs = (String)full;
					bool ok_exists = allow_dir ? (file::is_file(fs) || file::is_dir(fs)) : file::exists(fs);
					if (ok_exists)
					{
						out.clear();
						out.append_string(fs);
						found = true;
					}
				}
			}
		}
		if (!found)
		{
			bool ok_exists = allow_dir ? (file::is_file(raw_path) || file::is_dir(raw_path)) : file::exists(raw_path);
			if (ok_exists)
			{
				out.clear();
				out.append_string(raw_path);
				found = true;
			}
		}
	};
	if (!found)
	{
		self.fail_fmt(e, "Cannot load image '%s': file not found", raw_path);
		return TEX_COMPILE_ERROR~;
	}
}

fn uint? TexCompiler.compile_const_layer_arg(&self, lang::ExprId id, String what)
{
	TexExprRef r = self.compile_scalar(id)!;
	if (!r.is_const || !math::is_finite(r.const_val) || r.const_val < 0.0f)
	{
		self.fail_fmt(self.ast.expr(id), "%s layer must be a non-negative constant integer", what);
		return TEX_COMPILE_ERROR~;
	}
	float rounded = math::floor(r.const_val + 0.5f);
	if (math::abs(r.const_val - rounded) > 1e-4f || rounded > 4096.0f)
	{
		self.fail_fmt(self.ast.expr(id), "%s layer must be a non-negative constant integer", what);
		return TEX_COMPILE_ERROR~;
	}
	return (uint)rounded;
}

fn int? TexCompiler.load_tex_image_from_resolved(&self, lang::Expr* e, String label, String resolved_path, uint layer = 0, char[] preloaded_bytes = {})
{
	foreach (&k : self.loaded_images)
	{
		if (k.layer == layer && k.resolved_path == resolved_path) return k.img_idx;
	}

	char[] raw_bytes = preloaded_bytes;
	bool owns_raw = false;
	if (raw_bytes.len == 0)
	{
		char[]? loaded = file::load(self.prog.allocator, resolved_path);
		if (catch loaded)
		{
			self.fail_fmt(e, "Cannot read image '%s'", label);
			return TEX_COMPILE_ERROR~;
		}
		raw_bytes = loaded;
		owns_raw = true;
	}
	defer if (owns_raw) alloc::free(self.prog.allocator, raw_bytes);

	TexImage? decoded = decode_tex_image_bytes(raw_bytes, layer, self.prog.allocator);
	if (catch err = decoded)
	{
		switch (err)
		{
			case IMG_UNSUPPORTED_FORMAT:
				self.fail_fmt(e, "Unsupported image format for '%s' (expected PNG, JPEG, or KTX2)", label);
			case IMG_LAYER_OUT_OF_RANGE:
				if (self.err_out != null)
				{
					self.err_out.clear();
					self.err_out.appendf("%d:%d: Image '%s' has no layer %d", e.line, e.col, label, layer);
				}
			case IMG_EMPTY:
				self.fail_fmt(e, "Image '%s' has empty dimensions", label);
			default:
				self.fail_fmt(e, "Failed to decode image '%s'", label);
		}
		return TEX_COMPILE_ERROR~;
	}

	int img_idx = (int)self.prog.images.len();
	self.prog.images.push(decoded);
	self.loaded_images.push({
		.resolved_path = resolved_path.copy(self.prog.allocator),
		.layer = layer,
		.img_idx = img_idx,
	});
	return img_idx;
}

fn int? TexCompiler.load_tex_image_cached(&self, lang::Expr* e, String raw_path, uint layer = 0)
{
	DString resolved;
	resolved.init(self.prog.allocator, 128);
	defer resolved.free();
	self.resolve_image_path(e, raw_path, &resolved, allow_dir: false)!;
	return self.load_tex_image_from_resolved(e, raw_path, resolved.str_view(), layer);
}

// --- Code slice relocation & commit ---

fn TexExprRef TexCompiler.commit_code_slice(&self, List {TexExprOp}* local_ops)
{
	sz base = self.prog.code.len();
	TexExprOp[] view = local_ops.array_view();
	foreach (op : view)
	{
		TexExprOp reloc = op;
		if (reloc.op == JUMP || reloc.op == JUMP_IF_FALSE || reloc.op == JUMP_IF_TRUE)
		{
			reloc.target += (int)base;
		}
		self.prog.code.push(reloc);
	}
	return {
		.valid = true,
		.is_const = false,
		.start = (uint)base,
		.len = (uint)view.len,
	};
}

fn TexExprRef? TexCompiler.compile_scalar(&self, lang::ExprId id)
{
	List {TexExprOp} local_ops;
	local_ops.init(self.prog.allocator);
	defer local_ops.free();

	List {TexExprOp}* prev_buf = self.cur_buf;
	bool prev_uses_ctx = self.uses_ctx;
	sz prev_sstack = self.cur_sstack;
	sz prev_cstack = self.cur_cstack;

	self.cur_buf = &local_ops;
	self.uses_ctx = false;
	self.cur_sstack = 0;
	self.cur_cstack = 0;
	defer
	{
		self.cur_buf = prev_buf;
		self.uses_ctx = prev_uses_ctx;
		self.cur_sstack = prev_sstack;
		self.cur_cstack = prev_cstack;
	}

	self.emit_scalar_node(id)!;

	if (!self.uses_ctx)
	{
		float val = eval_const_scalar_ops(self.prog, local_ops.array_view());
		return {
			.valid = true,
			.is_const = true,
			.const_val = val,
		};
	}

	self.prog.is_procedural = true;
	return self.commit_code_slice(&local_ops);
}

fn TexColorVal? TexCompiler.compile_color(&self, lang::ExprId id)
{
	List {TexExprOp} local_ops;
	local_ops.init(self.prog.allocator);
	defer local_ops.free();

	List {TexExprOp}* prev_buf = self.cur_buf;
	bool prev_uses_ctx = self.uses_ctx;
	bool prev_has_alpha = self.cur_color_has_alpha;
	sz prev_sstack = self.cur_sstack;
	sz prev_cstack = self.cur_cstack;

	self.cur_buf = &local_ops;
	self.uses_ctx = false;
	self.cur_color_has_alpha = false;
	self.cur_sstack = 0;
	self.cur_cstack = 0;
	defer
	{
		self.cur_buf = prev_buf;
		self.uses_ctx = prev_uses_ctx;
		self.cur_color_has_alpha = prev_has_alpha;
		self.cur_sstack = prev_sstack;
		self.cur_cstack = prev_cstack;
	}

	sz saved_colors = self.prog.const_colors.len();
	sz saved_grads = self.prog.gradients.len();
	sz saved_setups = self.prog.setup_ops.len();

	self.emit_color_node(id)!;
	bool has_alpha = self.cur_color_has_alpha;

	if (!self.uses_ctx)
	{
		Vec4f col = eval_const_color_ops(self.prog, local_ops.array_view());
		if (self.prog.setup_ops.len() == saved_setups)
		{
			while (self.prog.const_colors.len() > saved_colors) (void)self.prog.const_colors.pop();
			while (self.prog.gradients.len() > saved_grads) (void)self.prog.gradients.pop();
		}
		return {
			.valid = true,
			.has_alpha = has_alpha,
			.is_dynamic = false,
			.const_color = col,
		};
	}

	self.prog.is_procedural = true;
	TexExprRef ref = self.commit_code_slice(&local_ops);
	return {
		.valid = true,
		.has_alpha = has_alpha,
		.is_dynamic = true,
		.expr = ref,
	};
}

// --- Pattern emission ---

fn void? TexCompiler.emit_pattern_call(&self, lang::Expr* e, int pat_slot, int field_idx)
{
	lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
	String callee = e.call.callee;
	self.uses_ctx = true;

	switch (callee)
	{
		case "tile_grid":
			lang::ExprId[7] slots = { lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR };
			float[7] defs = { 4.0f, 2.0f, 0.5f, 0.05f, 0.08f, 0.25f, 0.0f };
			sz pos = 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 7) { self.fail(e, "Too many arguments to 'tile_grid'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "scale":   idx = 0;
						case "ratio":   idx = 1;
						case "stagger": idx = 2;
						case "gap":     idx = 3;
						case "bevel":   idx = 4;
						case "vary":    idx = 5;
						case "seed":    idx = 6;
						default:
							self.fail_fmt(e, "Unknown tile_grid() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			for (sz i = 0; i < 7; i++)
			{
				if (slots[i] != lang::NO_EXPR) { self.emit_scalar_node(slots[i])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = defs[i] }); }
			}
			self.cur_sstack -= (pat_slot >= 0 ? 7 : 6);
			self.emit({ .op = EVAL_TILE_GRID, .target = pat_slot, .aux = field_idx });

		case "voronoi":
			lang::ExprId[5] slots = { lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR };
			float[5] defs = { 4.0f, 0.9f, 0.06f, 0.10f, 0.0f };
			sz pos = 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 5) { self.fail(e, "Too many arguments to 'voronoi'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "scale":  idx = 0;
						case "jitter": idx = 1;
						case "gap":    idx = 2;
						case "bevel":  idx = 3;
						case "seed":   idx = 4;
						default:
							self.fail_fmt(e, "Unknown voronoi() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			for (sz i = 0; i < 5; i++)
			{
				if (slots[i] != lang::NO_EXPR) { self.emit_scalar_node(slots[i])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = defs[i] }); }
			}
			self.cur_sstack -= (pat_slot >= 0 ? 5 : 4);
			self.emit({ .op = EVAL_VORONOI, .target = pat_slot, .aux = field_idx });

		case "planks":
			lang::ExprId[8] slots = { lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR };
			float[8] defs = { 3.0f, 5.0f, 0.35f, 0.03f, 0.06f, 0.30f, 1.0f, 0.0f };
			sz pos = 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 8) { self.fail(e, "Too many arguments to 'planks'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "scale":   idx = 0;
						case "ratio":   idx = 1;
						case "stagger": idx = 2;
						case "gap":     idx = 3;
						case "bevel":   idx = 4;
						case "vary":    idx = 5;
						case "grain":   idx = 6;
						case "seed":    idx = 7;
						default:
							self.fail_fmt(e, "Unknown planks() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			for (sz i = 0; i < 8; i++)
			{
				if (slots[i] != lang::NO_EXPR) { self.emit_scalar_node(slots[i])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = defs[i] }); }
			}
			self.cur_sstack -= (pat_slot >= 0 ? 8 : 7);
			self.emit({ .op = EVAL_PLANKS, .target = pat_slot, .aux = field_idx });

		case "cracks":
			lang::ExprId[6] slots = { lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR };
			float[6] defs = { 3.0f, 0.04f, 0.80f, 0.45f, 3.0f, 0.0f };
			sz pos = 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 6) { self.fail(e, "Too many arguments to 'cracks'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "scale":    idx = 0;
						case "width":    idx = 1;
						case "depth":    idx = 2;
						case "warp":
						case "warp_amt": idx = 3;
						case "oct":
						case "octaves":  idx = 4;
						case "seed":     idx = 5;
						default:
							self.fail_fmt(e, "Unknown cracks() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			for (sz i = 0; i < 6; i++)
			{
				if (slots[i] != lang::NO_EXPR) { self.emit_scalar_node(slots[i])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = defs[i] }); }
			}
			self.cur_sstack -= (pat_slot >= 0 ? 6 : 5);
			self.emit({ .op = EVAL_CRACKS, .target = pat_slot, .aux = field_idx });

		case "wood_grain":
			lang::ExprId[5] slots = { lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR };
			float[5] defs = { 18.0f, 140.0f, 0.45f, 0.25f, 0.0f };
			sz pos = 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 5) { self.fail(e, "Too many arguments to 'wood_grain'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "ring_scale":
						case "scale":      idx = 0;
						case "pore_scale": idx = 1;
						case "warp":
						case "warp_amt":   idx = 2;
						case "splits":     idx = 3;
						case "seed":       idx = 4;
						default:
							self.fail_fmt(e, "Unknown wood_grain() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			for (sz i = 0; i < 5; i++)
			{
				if (slots[i] != lang::NO_EXPR) { self.emit_scalar_node(slots[i])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = defs[i] }); }
			}
			self.cur_sstack -= (pat_slot >= 0 ? 5 : 4);
			self.emit({ .op = EVAL_WOOD_GRAIN, .target = pat_slot, .aux = field_idx });

		case "uneven_bricks":
			lang::ExprId[8] slots = {
				lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR,
				lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR,
			};
			float[8] defs = { 4.0f, 2.0f, 0.45f, 1.55f, 0.05f, 0.08f, 0.25f, 0.0f };
			sz pos = 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 8) { self.fail(e, "Too many arguments to 'uneven_bricks'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "scale":   idx = 0;
						case "ratio":   idx = 1;
						case "min_len": idx = 2;
						case "max_len": idx = 3;
						case "gap":     idx = 4;
						case "bevel":   idx = 5;
						case "vary":    idx = 6;
						case "seed":    idx = 7;
						default:
							self.fail_fmt(e, "Unknown uneven_bricks() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			for (sz i = 0; i < 8; i++)
			{
				if (slots[i] != lang::NO_EXPR) { self.emit_scalar_node(slots[i])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = defs[i] }); }
			}
			self.cur_sstack -= (pat_slot >= 0 ? 8 : 7);
			self.emit({ .op = EVAL_UNEVEN_BRICKS, .target = pat_slot, .aux = field_idx });

		case "weave_grid":
			lang::ExprId[6] slots = {
				lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR,
				lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR,
			};
			float[6] defs = { 12.0f, 0.72f, 1.0f, 0.25f, 0.15f, 0.0f };
			sz pos = 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 6) { self.fail(e, "Too many arguments to 'weave_grid'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "scale":  idx = 0;
						case "width":  idx = 1;
						case "stitch": idx = 2;
						case "bevel":  idx = 3;
						case "vary":   idx = 4;
						case "seed":   idx = 5;
						default:
							self.fail_fmt(e, "Unknown weave_grid() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			for (sz i = 0; i < 6; i++)
			{
				if (slots[i] != lang::NO_EXPR) { self.emit_scalar_node(slots[i])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = defs[i] }); }
			}
			self.cur_sstack -= (pat_slot >= 0 ? 6 : 5);
			self.emit({ .op = EVAL_WEAVE_GRID, .target = pat_slot, .aux = field_idx });

		default:
			self.fail_fmt(e, "Expected pattern generator, got '%s'", callee);
			return TEX_COMPILE_ERROR~;
	}
}

fn void? TexCompiler.emit_scatter_call(
	&self,
	lang::Expr* e,
	lang::CallArg[] args,
	bool has_piped,
	lang::ExprId piped_expr,
	int pat_slot,
	int field_idx)
{
	bool is_splatter = e.call.callee == "splatter";
	String callee = e.call.callee;
	self.uses_ctx = true;

	lang::ExprId stamp_id = has_piped ? piped_expr : lang::NO_EXPR;
	lang::ExprId[10] slots = {
		lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR,
		lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR,
	};
	float[10] defs = is_splatter
		? (float[10]){ 6.0f, 3.0f, 0.65f, 0.65f, 0.0f, 180.0f, 0.35f, 0.35f, 0.15f, 0.0f }
		: (float[10]){ 4.0f, 4.0f, 0.70f, 0.15f, 0.0f,   0.0f, 0.15f, 0.25f, 0.12f, 0.0f };

	sz pos = has_piped ? 1 : 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (pos == 0)
			{
				stamp_id = arg.value;
				pos++;
				continue;
			}
			sz idx = pos - 1;
			if (idx >= 10)
			{
				self.fail_fmt(e, "Too many arguments to '%s'", callee);
				return TEX_COMPILE_ERROR~;
			}
			slots[idx] = arg.value;
			pos++;
			continue;
		}
		if (arg.name == "shape" || arg.name == "stamp")
		{
			if (has_piped)
			{
				self.fail_fmt(e, "%s() already received a piped stamp input", callee);
				return TEX_COMPILE_ERROR~;
			}
			stamp_id = arg.value;
			continue;
		}
		sz idx;
		if (is_splatter)
		{
			switch (arg.name)
			{
				case "count":        idx = 0;
				case "layers":       idx = 1;
				case "density":      idx = 2;
				case "scale":        idx = 3;
				case "rot":
				case "rot_deg":
				case "angle":        idx = 4;
				case "rot_jitter":   idx = 5;
				case "scale_jitter": idx = 6;
				case "vary":         idx = 7;
				case "bevel":        idx = 8;
				case "seed":         idx = 9;
				default:
					self.fail_fmt(e, "Unknown splatter() argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
			}
		}
		else
		{
			switch (arg.name)
			{
				case "cols":
				case "x":            idx = 0;
				case "rows":
				case "y":            idx = 1;
				case "scale":        idx = 2;
				case "jitter":
				case "pos_jitter":   idx = 3;
				case "rot":
				case "rot_deg":
				case "angle":        idx = 4;
				case "rot_jitter":   idx = 5;
				case "scale_jitter": idx = 6;
				case "vary":         idx = 7;
				case "bevel":        idx = 8;
				case "seed":         idx = 9;
				default:
					self.fail_fmt(e, "Unknown tiler() argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
			}
		}
		slots[idx] = arg.value;
	}

	bool use_builtin = stamp_id == lang::NO_EXPR;
	StampShape shape = is_splatter ? DOME : CIRCLE;
	if (!use_builtin && self.infer_expr_type(stamp_id) == TY_STRING)
	{
		String sname = self.resolve_string_arg(stamp_id, "stamp shape")!;
		StampShape? parsed = parse_stamp_shape(sname);
		if (catch parsed)
		{
			self.fail_fmt(
				self.ast.expr(stamp_id),
				"Unknown stamp shape '%s' (expected circle, box, hex, ring, capsule, cross, or dome)",
				sname);
			return TEX_COMPILE_ERROR~;
		}
		shape = parsed;
		use_builtin = true;
	}

	if (use_builtin)
	{
		for (sz i = 0; i < 10; i++)
		{
			if (slots[i] != lang::NO_EXPR) { self.emit_scalar_node(slots[i])!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = defs[i] }); }
		}
		self.cur_sstack -= (pat_slot >= 0 ? 10 : 9);
		self.emit({
			.op = is_splatter ? EVAL_SPLATTER : EVAL_TILER,
			.target = pat_slot,
			.aux = ((int)shape.ordinal << 3) | (field_idx & 7),
		});
		return;
	}

	TexExprRef[10] refs;
	for (sz i = 0; i < 10; i++)
	{
		refs[i] = slots[i] != lang::NO_EXPR
			? self.compile_scalar(slots[i])!
			: (TexExprRef){ .valid = true, .is_const = true, .const_val = defs[i] };
	}

	TexScatterDesc desc = {
		.is_splatter = is_splatter,
		.cols = refs[0],
		.rows = is_splatter ? refs[0] : refs[1],
		.layers = is_splatter ? refs[1] : (TexExprRef){ .valid = true, .is_const = true, .const_val = 1.0f },
		.density = is_splatter ? refs[2] : (TexExprRef){ .valid = true, .is_const = true, .const_val = 1.0f },
		.scale = is_splatter ? refs[3] : refs[2],
		.pos_jitter = is_splatter ? (TexExprRef){ .valid = true, .is_const = true, .const_val = 0.45f } : refs[3],
		.rot_deg = refs[4],
		.rot_jitter = refs[5],
		.scale_jitter = refs[6],
		.vary = refs[7],
		.seed_off = refs[9],
	};

	// Re-emit local bindings inside the custom stamp so each scatter instance evaluates in cell-local UV space.
	self.warp_depth++;
	desc.stamp_expr = self.compile_scalar(stamp_id)!;
	self.warp_depth--;

	int sidx = (int)self.prog.scatters.len();
	self.prog.scatters.push(desc);
	self.prog.is_procedural = true;
	if (pat_slot < 0)
	{
		self.push_sstack(e, 1)!;
		self.emit({ .op = EVAL_SCATTER, .target = sidx, .aux = -(field_idx + 1) });
	}
	else
	{
		self.emit({ .op = EVAL_SCATTER, .target = sidx, .aux = pat_slot });
	}
}

fn TexExprRef? TexCompiler.compile_pattern_slice(&self, lang::ExprId id, int pat_slot, int field_idx)
{
	List {TexExprOp} local_ops;
	local_ops.init(self.prog.allocator);
	defer local_ops.free();

	List {TexExprOp}* prev_buf = self.cur_buf;
	bool prev_uses_ctx = self.uses_ctx;
	sz prev_sstack = self.cur_sstack;
	sz prev_cstack = self.cur_cstack;

	self.cur_buf = &local_ops;
	self.uses_ctx = false;
	self.cur_sstack = 0;
	self.cur_cstack = 0;
	defer
	{
		self.cur_buf = prev_buf;
		self.uses_ctx = prev_uses_ctx;
		self.cur_sstack = prev_sstack;
		self.cur_cstack = prev_cstack;
	}

	self.emit_pattern_expr(id, pat_slot, field_idx)!;
	self.prog.is_procedural = true;
	return self.commit_code_slice(&local_ops);
}

fn void? TexCompiler.emit_pattern_expr(&self, lang::ExprId id, int pat_slot, int field_idx)
{
	lang::Expr* e = self.ast.expr(id);
	if (e.kind == CALL)
	{
		String callee = e.call.callee;
		lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
		if (callee == "cell_uv")
		{
			self.emit_cell_uv_pattern(e, args, has_piped: false, piped_expr: lang::NO_EXPR, pat_slot: pat_slot, field_idx: field_idx)!;
			return;
		}
		if (callee == "tiler" || callee == "splatter")
		{
			self.emit_scatter_call(e, args, has_piped: false, piped_expr: lang::NO_EXPR, pat_slot: pat_slot, field_idx: field_idx)!;
			return;
		}
		if (is_pattern_callee(callee))
		{
			self.emit_pattern_call(e, pat_slot, field_idx)!;
			return;
		}
		if (try m = self.find_macro(callee))
		{
			self.expand_macro_as_pattern(e, m, args, false, lang::NO_EXPR, pat_slot, field_idx)!;
			return;
		}
	}
	if (e.kind == PIPE)
	{
		lang::Expr* rhs = self.ast.expr(e.pipe.right);
		if (rhs.kind != CALL)
		{
			self.fail(rhs, "Pipe stage must be a function call");
			return TEX_COMPILE_ERROR~;
		}
		String callee = rhs.call.callee;
		lang::CallArg[] args = self.ast.call_arg_slice(rhs.call.arg_start, rhs.call.arg_count);
		if (callee == "cell_uv")
		{
			self.emit_cell_uv_pattern(rhs, args, has_piped: true, piped_expr: e.pipe.left, pat_slot: pat_slot, field_idx: field_idx)!;
			return;
		}
		if (callee == "tiler" || callee == "splatter")
		{
			self.emit_scatter_call(rhs, args, has_piped: true, piped_expr: e.pipe.left, pat_slot: pat_slot, field_idx: field_idx)!;
			return;
		}
		if (try m = self.find_macro(callee))
		{
			self.expand_macro_as_pattern(rhs, m, args, true, e.pipe.left, pat_slot, field_idx)!;
			return;
		}
		self.fail_fmt(rhs, "Unknown pattern pipe stage '%s'", callee);
		return TEX_COMPILE_ERROR~;
	}
	if (e.kind == IDENT)
	{
		if (try sym = self.find_sym(e.name))
		{
			if (sym.kind == SYM_PATTERN && pat_slot < 0 && self.warp_depth == 0)
			{
				self.uses_ctx = true;
				self.push_sstack(e, 1)!;
				self.emit({ .op = LOAD_PAT_FIELD, .target = (int)sym.reg, .aux = field_idx });
				return;
			}
			if ((sym.kind == SYM_PATTERN || sym.kind == SYM_AST_REF) && sym.def_ast != null && sym.def_expr != lang::NO_EXPR)
			{
				if (self.reemit_depth >= MAX_TEX_REEMIT_DEPTH)
				{
					self.fail(e, "Maximum expression re-emission depth exceeded");
					return TEX_COMPILE_ERROR~;
				}
				lang::Program* prev_ast = self.ast;
				sz prev_floor = self.sym_floor;
				sz prev_limit = self.sym_limit;
				self.reemit_depth++;
				self.ast = sym.def_ast;
				self.sym_floor = sym.def_sym_floor;
				self.sym_limit = sym.def_sym_limit;
				defer
				{
					self.ast = prev_ast;
					self.sym_floor = prev_floor;
					self.sym_limit = prev_limit;
					self.reemit_depth--;
				}
				self.emit_pattern_expr(sym.def_expr, pat_slot, field_idx)!;
				return;
			}
		}
	}
	if (e.kind == BLOCK)
	{
		sz saved_syms = self.syms.len();
		sz saved_limit = self.sym_limit;
		defer
		{
			while (self.syms.len() > saved_syms) (void)self.syms.pop();
			self.sym_limit = saved_limit;
		}
		self.compile_block_stmts(e)!;
		self.emit_pattern_expr(e.block.result, pat_slot, field_idx)!;
		return;
	}
	self.fail(e, "Expected a pattern node (tile_grid, voronoi, planks, cracks, wood_grain, uneven_bricks, weave_grid, tiler, splatter, or cell_uv)");
	return TEX_COMPILE_ERROR~;
}

// --- Gradient & Curve stop table compilation ---

fn lang::Expr*? TexCompiler.resolve_list_expr(&self, lang::ExprId id, lang::Program** out_ast, sz* out_floor, sz* out_limit)
{
	lang::Expr* e = self.ast.expr(id);
	if (e.kind == LIST)
	{
		*out_ast = self.ast;
		*out_floor = self.sym_floor;
		*out_limit = self.sym_limit;
		return e;
	}
	if (e.kind == IDENT)
	{
		if (try sym = self.find_sym(e.name))
		{
			if (sym.kind == SYM_AST_REF && self.reemit_depth < MAX_TEX_REEMIT_DEPTH)
			{
				lang::Program* prev_ast = self.ast;
				sz prev_floor = self.sym_floor;
				sz prev_limit = self.sym_limit;
				self.reemit_depth++;
				self.ast = sym.def_ast;
				self.sym_floor = sym.def_sym_floor;
				self.sym_limit = sym.def_sym_limit;
				defer
				{
					self.ast = prev_ast;
					self.sym_floor = prev_floor;
					self.sym_limit = prev_limit;
					self.reemit_depth--;
				}
				return self.resolve_list_expr(sym.def_expr, out_ast, out_floor, out_limit);
			}
		}
	}
	self.fail(e, "Expected a list of (pos, value) stop tuples");
	return TEX_COMPILE_ERROR~;
}

fn void? TexCompiler.compile_curve_stops(&self, lang::ExprId stops_id, int* out_start, int* out_len)
{
	lang::Program* list_ast;
	sz list_floor;
	sz list_limit;
	lang::Expr* le = self.resolve_list_expr(stops_id, &list_ast, &list_floor, &list_limit)!;

	lang::Program* prev_ast = self.ast;
	sz prev_floor = self.sym_floor;
	sz prev_limit = self.sym_limit;
	self.ast = list_ast;
	self.sym_floor = list_floor;
	self.sym_limit = list_limit;
	defer
	{
		self.ast = prev_ast;
		self.sym_floor = prev_floor;
		self.sym_limit = prev_limit;
	}

	lang::ExprId[] items = self.ast.expr_arg_slice(le.elems.elem_start, le.elems.elem_count);
	if (items.len == 0)
	{
		self.fail(le, "curve() requires at least 1 (x, y) control point");
		return TEX_COMPILE_ERROR~;
	}

	List {CurvePoint} pts;
	pts.init(self.prog.allocator, items.len);
	defer pts.free();

	foreach (item_id : items)
	{
		lang::Expr* te = self.ast.expr(item_id);
		if (te.kind != TUPLE || te.elems.elem_count != 2)
		{
			self.fail(te, "curve() stops must be (x, y) 2-tuples");
			return TEX_COMPILE_ERROR~;
		}
		lang::ExprId[] pair = self.ast.expr_arg_slice(te.elems.elem_start, 2);
		TexExprRef px = self.compile_scalar(pair[0])!;
		TexExprRef py = self.compile_scalar(pair[1])!;
		if (!px.is_const || !py.is_const)
		{
			self.fail(te, "curve() control points must be constant numbers");
			return TEX_COMPILE_ERROR~;
		}
		pts.push({ .x = px.const_val, .y = py.const_val });
	}

	// Insertion sort ascending by `x` so `curve_remap_f` can scan monotonically.
	for (sz i = 1; i < pts.len(); i++)
	{
		CurvePoint key = pts[i];
		sz j = i;
		while (j > 0 && pts[j - 1].x > key.x)
		{
			pts[j] = pts[j - 1];
			j--;
		}
		pts[j] = key;
	}

	*out_start = (int)self.prog.curves.len();
	*out_len = (int)pts.len();
	self.prog.curves.push_all(pts.array_view());
}

fn void? TexCompiler.compile_gradient_stops(&self, lang::ExprId stops_id, int* out_start, int* out_len, bool* out_has_alpha)
{
	lang::Program* list_ast;
	sz list_floor;
	sz list_limit;
	lang::Expr* le = self.resolve_list_expr(stops_id, &list_ast, &list_floor, &list_limit)!;

	lang::Program* prev_ast = self.ast;
	sz prev_floor = self.sym_floor;
	sz prev_limit = self.sym_limit;
	self.ast = list_ast;
	self.sym_floor = list_floor;
	self.sym_limit = list_limit;
	defer
	{
		self.ast = prev_ast;
		self.sym_floor = prev_floor;
		self.sym_limit = prev_limit;
	}

	lang::ExprId[] items = self.ast.expr_arg_slice(le.elems.elem_start, le.elems.elem_count);
	if (items.len == 0)
	{
		self.fail(le, "gradient() requires at least 1 (pos, color) stop");
		return TEX_COMPILE_ERROR~;
	}

	List {GradientStop} stops;
	stops.init(self.prog.allocator, items.len);
	defer stops.free();

	bool any_alpha = false;
	foreach (item_id : items)
	{
		lang::Expr* te = self.ast.expr(item_id);
		if (te.kind != TUPLE || te.elems.elem_count != 2)
		{
			self.fail(te, "gradient() stops must be (pos, color) 2-tuples");
			return TEX_COMPILE_ERROR~;
		}
		lang::ExprId[] pair = self.ast.expr_arg_slice(te.elems.elem_start, 2);
		TexExprRef pos_r = self.compile_scalar(pair[0])!;
		if (!pos_r.is_const)
		{
			self.fail(te, "gradient() stop positions must be constant numbers");
			return TEX_COMPILE_ERROR~;
		}
		TexColorVal col_r = self.compile_color(pair[1])!;
		if (col_r.is_dynamic)
		{
			self.fail(te, "gradient() stop colors must be constant colors");
			return TEX_COMPILE_ERROR~;
		}
		if (col_r.has_alpha) any_alpha = true;
		stops.push({ .pos = pos_r.const_val, .color = col_r.const_color });
	}

	for (sz i = 1; i < stops.len(); i++)
	{
		GradientStop key = stops[i];
		sz j = i;
		while (j > 0 && stops[j - 1].pos > key.pos)
		{
			stops[j] = stops[j - 1];
			j--;
		}
		stops[j] = key;
	}

	*out_start = (int)self.prog.gradients.len();
	*out_len = (int)stops.len();
	*out_has_alpha = any_alpha;
	self.prog.gradients.push_all(stops.array_view());
}

// --- 3D Warp & 2D Spatial Pass emission ---

fn void? TexCompiler.emit_warp_call(
	&self,
	lang::Expr* e,
	lang::CallArg[] args,
	bool has_piped,
	lang::ExprId piped_expr,
	bool is_color)
{
	String callee = e.call.callee;
	self.uses_ctx = true;

	lang::ExprId target_id = has_piped ? piped_expr : lang::NO_EXPR;
	lang::ExprId field_a_id = lang::NO_EXPR;
	lang::ExprId field_b_id = lang::NO_EXPR;
	lang::ExprId field_c_id = lang::NO_EXPR;
	lang::ExprId intensity_id = lang::NO_EXPR;
	lang::ExprId dir_id = lang::NO_EXPR;
	lang::ExprId samples_id = lang::NO_EXPR;
	lang::ExprId mode_id = lang::NO_EXPR;

	if (callee == "warp")
	{
		// Distinguish 2-arg scalar warp `warp(target, field, intensity=0.05)`
		// from 4-arg vec3 warp `warp(target, dx, dy, dz, intensity=0.05)`.
		lang::ExprId[5] pos_args;
		sz npos = 0;
		bool has_vec_kw = false;
		foreach (arg : args)
		{
			if (arg.name.len == 0)
			{
				if (npos >= 5) { self.fail(e, "Too many arguments to 'warp'"); return TEX_COMPILE_ERROR~; }
				pos_args[npos++] = arg.value;
			}
			else
			{
				switch (arg.name)
				{
					case "target":    target_id = arg.value;
					case "field":     field_a_id = arg.value;
					case "dx":        field_a_id = arg.value; has_vec_kw = true;
					case "dy":        field_b_id = arg.value; has_vec_kw = true;
					case "dz":        field_c_id = arg.value; has_vec_kw = true;
					case "intensity":
					case "strength":
					case "amount":    intensity_id = arg.value;
					default:
						self.fail_fmt(e, "Unknown warp() argument '%s'", arg.name);
						return TEX_COMPILE_ERROR~;
				}
			}
		}

		sz p = 0;
		if (target_id == lang::NO_EXPR && p < npos) target_id = pos_args[p++];
		sz rem = npos - p;
		bool is_vec3 = has_vec_kw || rem >= 3;
		if (is_vec3)
		{
			if (field_a_id == lang::NO_EXPR && p < npos) field_a_id = pos_args[p++];
			if (field_b_id == lang::NO_EXPR && p < npos) field_b_id = pos_args[p++];
			if (field_c_id == lang::NO_EXPR && p < npos) field_c_id = pos_args[p++];
			if (intensity_id == lang::NO_EXPR && p < npos) intensity_id = pos_args[p++];
		}
		else
		{
			if (field_a_id == lang::NO_EXPR && p < npos) field_a_id = pos_args[p++];
			if (intensity_id == lang::NO_EXPR && p < npos) intensity_id = pos_args[p++];
		}
		if (p < npos) { self.fail(e, "Too many positional arguments to 'warp'"); return TEX_COMPILE_ERROR~; }
		if (target_id == lang::NO_EXPR || field_a_id == lang::NO_EXPR)
		{
			self.fail(e, "warp() requires target and warp field arguments");
			return TEX_COMPILE_ERROR~;
		}
		if (is_vec3 && (field_b_id == lang::NO_EXPR || field_c_id == lang::NO_EXPR))
		{
			self.fail(e, "3D vector warp() requires dx, dy, and dz field arguments");
			return TEX_COMPILE_ERROR~;
		}

		TexWarpDesc desc;
		desc.intensity = intensity_id != lang::NO_EXPR
			? self.compile_scalar(intensity_id)!
			: (TexExprRef){ .valid = true, .is_const = true, .const_val = 0.05f };

		// Re-emit local bindings inside target so warped pos_stack takes effect.
		self.warp_depth++;
		if (is_color)
		{
			TexColorVal tc = self.compile_color(target_id)!;
			if (!tc.is_dynamic)
			{
				// Constant color target is unaffected by warp; materialize on cstack via PUSH_COLOR.
				int cidx = (int)self.prog.const_colors.len();
				self.prog.const_colors.push(tc.const_color);
				sz start = self.prog.code.len();
				self.prog.code.push({ .op = PUSH_COLOR, .target = cidx });
				desc.target = { .valid = true, .is_const = false, .start = (uint)start, .len = 1 };
			}
			else
			{
				desc.target = tc.expr;
			}
			if (tc.has_alpha) self.cur_color_has_alpha = true;
		}
		else
		{
			desc.target = self.compile_scalar(target_id)!;
		}
		if (!is_vec3)
		{
			// Scalar gradient warp differentiates field_a across 4 tetrahedral pos_stack taps.
			desc.field_a = self.compile_scalar(field_a_id)!;
			desc.kind = is_color ? WARP_COLOR_SCALAR : WARP_SCALAR_FIELD;
		}
		self.warp_depth--;

		if (is_vec3)
		{
			desc.field_a = self.compile_scalar(field_a_id)!;
			desc.field_b = self.compile_scalar(field_b_id)!;
			desc.field_c = self.compile_scalar(field_c_id)!;
			desc.kind = is_color ? WARP_COLOR_VEC3 : WARP_VEC3_FIELD;
		}

		int widx = (int)self.prog.warps.len();
		self.prog.warps.push(desc);
		if (is_color) { self.push_cstack(e, 1)!; } else { self.push_sstack(e, 1)!; }
		self.emit({ .op = EVAL_WARP, .target = widx });
		return;
	}

	if (callee == "dir_warp")
	{
		sz pos = 0;
		foreach (arg : args)
		{
			if (arg.name.len == 0)
			{
				if (target_id == lang::NO_EXPR && pos == 0) { target_id = arg.value; pos++; }
				else if (field_a_id == lang::NO_EXPR) { field_a_id = arg.value; pos++; }
				else if (dir_id == lang::NO_EXPR) { dir_id = arg.value; pos++; }
				else if (intensity_id == lang::NO_EXPR) { intensity_id = arg.value; pos++; }
				else { self.fail(e, "Too many positional arguments to 'dir_warp'"); return TEX_COMPILE_ERROR~; }
			}
			else
			{
				switch (arg.name)
				{
					case "target":        target_id = arg.value;
					case "field":
					case "intensity_map": field_a_id = arg.value;
					case "dir":           dir_id = arg.value;
					case "intensity":
					case "strength":
					case "amount":        intensity_id = arg.value;
					default:
						self.fail_fmt(e, "Unknown dir_warp() argument '%s'", arg.name);
						return TEX_COMPILE_ERROR~;
				}
			}
		}
		if (target_id == lang::NO_EXPR || field_a_id == lang::NO_EXPR)
		{
			self.fail(e, "dir_warp() requires target and field arguments");
			return TEX_COMPILE_ERROR~;
		}

		TexWarpDesc desc = {
			.kind = is_color ? DIR_WARP_COLOR : DIR_WARP_SCALAR,
			.dir = dir_id != lang::NO_EXPR ? self.compile_dir_arg(dir_id)! : (Vec3f){ 0.0f, -1.0f, 0.0f },
			.field_a = self.compile_scalar(field_a_id)!,
			.intensity = intensity_id != lang::NO_EXPR
				? self.compile_scalar(intensity_id)!
				: (TexExprRef){ .valid = true, .is_const = true, .const_val = 0.08f },
		};

		self.warp_depth++;
		if (is_color)
		{
			TexColorVal tc = self.compile_color(target_id)!;
			if (!tc.is_dynamic)
			{
				int cidx = (int)self.prog.const_colors.len();
				self.prog.const_colors.push(tc.const_color);
				sz start = self.prog.code.len();
				self.prog.code.push({ .op = PUSH_COLOR, .target = cidx });
				desc.target = { .valid = true, .is_const = false, .start = (uint)start, .len = 1 };
			}
			else
			{
				desc.target = tc.expr;
			}
			if (tc.has_alpha) self.cur_color_has_alpha = true;
		}
		else
		{
			desc.target = self.compile_scalar(target_id)!;
		}
		self.warp_depth--;

		int widx = (int)self.prog.warps.len();
		self.prog.warps.push(desc);
		if (is_color) { self.push_cstack(e, 1)!; } else { self.push_sstack(e, 1)!; }
		self.emit({ .op = EVAL_WARP, .target = widx });
		return;
	}

	// slope_blur(target, slope, intensity=0.05, samples=4, mode="min")
	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (target_id == lang::NO_EXPR && pos == 0) { target_id = arg.value; pos++; }
			else if (field_a_id == lang::NO_EXPR) { field_a_id = arg.value; pos++; }
			else if (intensity_id == lang::NO_EXPR) { intensity_id = arg.value; pos++; }
			else if (samples_id == lang::NO_EXPR) { samples_id = arg.value; pos++; }
			else if (mode_id == lang::NO_EXPR) { mode_id = arg.value; pos++; }
			else { self.fail(e, "Too many positional arguments to 'slope_blur'"); return TEX_COMPILE_ERROR~; }
		}
		else
		{
			switch (arg.name)
			{
				case "target":    target_id = arg.value;
				case "slope":
				case "field":     field_a_id = arg.value;
				case "intensity":
				case "strength":  intensity_id = arg.value;
				case "samples":   samples_id = arg.value;
				case "mode":      mode_id = arg.value;
				default:
					self.fail_fmt(e, "Unknown slope_blur() argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
			}
		}
	}
	if (target_id == lang::NO_EXPR || field_a_id == lang::NO_EXPR)
	{
		self.fail(e, "slope_blur() requires target and slope field arguments");
		return TEX_COMPILE_ERROR~;
	}

	int samples = 4;
	if (samples_id != lang::NO_EXPR)
	{
		TexExprRef sr = self.compile_scalar(samples_id)!;
		if (!sr.is_const)
		{
			self.fail(e, "slope_blur(samples=...) must be a constant number");
			return TEX_COMPILE_ERROR~;
		}
		samples = math::clamp((int)math::round(sr.const_val), 1, 8);
	}
	TexSlopeBlurMode smode = MIN;
	if (mode_id != lang::NO_EXPR)
	{
		String mstr = self.resolve_string_arg(mode_id, "slope_blur mode")!;
		smode = self.parse_slope_blur_mode(self.ast.expr(mode_id), mstr)!;
	}

	TexWarpDesc desc = {
		.kind = is_color ? SLOPE_BLUR_COLOR : SLOPE_BLUR_SCALAR,
		.intensity = intensity_id != lang::NO_EXPR
			? self.compile_scalar(intensity_id)!
			: (TexExprRef){ .valid = true, .is_const = true, .const_val = 0.05f },
		.samples = samples,
		.mode = smode,
	};

	// Both target and slope field must re-evaluate at shifted pos_stack coordinates.
	self.warp_depth++;
	if (is_color)
	{
		TexColorVal tc = self.compile_color(target_id)!;
		if (!tc.is_dynamic)
		{
			int cidx = (int)self.prog.const_colors.len();
			self.prog.const_colors.push(tc.const_color);
			sz start = self.prog.code.len();
			self.prog.code.push({ .op = PUSH_COLOR, .target = cidx });
			desc.target = { .valid = true, .is_const = false, .start = (uint)start, .len = 1 };
		}
		else
		{
			desc.target = tc.expr;
		}
		if (tc.has_alpha) self.cur_color_has_alpha = true;
	}
	else
	{
		desc.target = self.compile_scalar(target_id)!;
	}
	desc.field_a = self.compile_scalar(field_a_id)!;
	self.warp_depth--;

	int widx = (int)self.prog.warps.len();
	self.prog.warps.push(desc);
	if (is_color) { self.push_cstack(e, 1)!; } else { self.push_sstack(e, 1)!; }
	self.emit({ .op = EVAL_WARP, .target = widx });
}

struct CellUvArgs @local
{
	lang::ExprId target_id;
	lang::ExprId pat_id;
	lang::ExprId rot_id;
	lang::ExprId jrot_id;
	lang::ExprId joff_id;
	lang::ExprId jscale_id;
	lang::ExprId scale_id;
}

fn CellUvArgs? TexCompiler.parse_cell_uv_args(
	&self,
	lang::Expr* e,
	lang::CallArg[] args,
	bool has_piped,
	lang::ExprId piped_expr)
{
	CellUvArgs out = {
		.target_id = has_piped ? piped_expr : lang::NO_EXPR,
		.pat_id = lang::NO_EXPR,
		.rot_id = lang::NO_EXPR,
		.jrot_id = lang::NO_EXPR,
		.joff_id = lang::NO_EXPR,
		.jscale_id = lang::NO_EXPR,
		.scale_id = lang::NO_EXPR,
	};

	sz pos = has_piped ? 1 : 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: out.target_id = arg.value;
				case 1: out.pat_id = arg.value;
				case 2: out.rot_id = arg.value;
				case 3: out.jrot_id = arg.value;
				case 4: out.joff_id = arg.value;
				case 5: out.jscale_id = arg.value;
				case 6: out.scale_id = arg.value;
				default:
					self.fail(e, "Too many positional arguments to 'cell_uv'");
					return TEX_COMPILE_ERROR~;
			}
			pos++;
			continue;
		}
		switch (arg.name)
		{
			case "target":
				if (has_piped)
				{
					self.fail(e, "cell_uv() already received a piped target input");
					return TEX_COMPILE_ERROR~;
				}
				out.target_id = arg.value;
			case "pat":
			case "pattern":
				out.pat_id = arg.value;
			case "rot":
			case "rot_deg":
			case "angle":
				out.rot_id = arg.value;
			case "jitter_rot":
			case "rot_jitter":
				out.jrot_id = arg.value;
			case "jitter_offset":
			case "offset":
				out.joff_id = arg.value;
			case "jitter_scale":
			case "scale_jitter":
				out.jscale_id = arg.value;
			case "scale":
				out.scale_id = arg.value;
			default:
				self.fail_fmt(e, "Unknown cell_uv() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}

	if (out.target_id == lang::NO_EXPR || out.pat_id == lang::NO_EXPR)
	{
		self.fail(e, "cell_uv() requires target and pattern arguments");
		return TEX_COMPILE_ERROR~;
	}
	return out;
}

fn int? TexCompiler.resolve_cell_uv_pat_reg(&self, lang::ExprId pat_id)
{
	lang::Expr* pe = self.ast.expr(pat_id);
	if (pe.kind == IDENT && self.warp_depth == 0)
	{
		if (try sym = self.find_sym(pe.name))
		{
			if (sym.kind == SYM_PATTERN)
			{
				return (int)sym.reg;
			}
		}
	}
	uint tmp_preg = self.alloc_preg(pe)!;
	self.emit_pattern_expr(pat_id, (int)tmp_preg, 0)!;
	return (int)tmp_preg;
}

fn void? TexCompiler.emit_cell_uv_call(
	&self,
	lang::Expr* e,
	lang::CallArg[] args,
	bool has_piped,
	lang::ExprId piped_expr,
	bool is_color)
{
	self.uses_ctx = true;
	CellUvArgs ca = self.parse_cell_uv_args(e, args, has_piped, piped_expr)!;
	int pat_reg = self.resolve_cell_uv_pat_reg(ca.pat_id)!;

	TexWarpDesc desc = {
		.kind = is_color ? CELL_UV_COLOR : CELL_UV_SCALAR,
		.pat_reg = pat_reg,
		.rot_deg = ca.rot_id != lang::NO_EXPR
			? self.compile_scalar(ca.rot_id)!
			: (TexExprRef){ .valid = true, .is_const = true, .const_val = 0.0f },
		.jitter_rot = ca.jrot_id != lang::NO_EXPR
			? self.compile_scalar(ca.jrot_id)!
			: (TexExprRef){ .valid = true, .is_const = true, .const_val = 0.0f },
		.jitter_offset = ca.joff_id != lang::NO_EXPR
			? self.compile_scalar(ca.joff_id)!
			: (TexExprRef){ .valid = true, .is_const = true, .const_val = 1.0f },
		.jitter_scale = ca.jscale_id != lang::NO_EXPR
			? self.compile_scalar(ca.jscale_id)!
			: (TexExprRef){ .valid = true, .is_const = true, .const_val = 0.0f },
		.uv_scale = ca.scale_id != lang::NO_EXPR
			? self.compile_scalar(ca.scale_id)!
			: (TexExprRef){ .valid = true, .is_const = true, .const_val = 1.0f },
	};

	self.warp_depth++;
	if (is_color)
	{
		TexColorVal tc = self.compile_color(ca.target_id)!;
		if (!tc.is_dynamic)
		{
			int cidx = (int)self.prog.const_colors.len();
			self.prog.const_colors.push(tc.const_color);
			sz start = self.prog.code.len();
			self.prog.code.push({ .op = PUSH_COLOR, .target = cidx });
			desc.target = { .valid = true, .is_const = false, .start = (uint)start, .len = 1 };
		}
		else
		{
			desc.target = tc.expr;
		}
		if (tc.has_alpha) self.cur_color_has_alpha = true;
	}
	else
	{
		desc.target = self.compile_scalar(ca.target_id)!;
	}
	self.warp_depth--;

	int widx = (int)self.prog.warps.len();
	self.prog.warps.push(desc);
	self.prog.is_procedural = true;
	if (is_color) { self.push_cstack(e, 1)!; } else { self.push_sstack(e, 1)!; }
	self.emit({ .op = EVAL_WARP, .target = widx });
}

fn void? TexCompiler.emit_cell_uv_pattern(
	&self,
	lang::Expr* e,
	lang::CallArg[] args,
	bool has_piped,
	lang::ExprId piped_expr,
	int pat_slot,
	int field_idx)
{
	self.uses_ctx = true;
	CellUvArgs ca = self.parse_cell_uv_args(e, args, has_piped, piped_expr)!;
	int pat_reg = self.resolve_cell_uv_pat_reg(ca.pat_id)!;

	TexWarpDesc desc = {
		.kind = pat_slot >= 0 ? CELL_UV_PATTERN : CELL_UV_SCALAR,
		.pat_reg = pat_reg,
		.dst_preg = pat_slot >= 0 ? pat_slot : 0,
		.rot_deg = ca.rot_id != lang::NO_EXPR
			? self.compile_scalar(ca.rot_id)!
			: (TexExprRef){ .valid = true, .is_const = true, .const_val = 0.0f },
		.jitter_rot = ca.jrot_id != lang::NO_EXPR
			? self.compile_scalar(ca.jrot_id)!
			: (TexExprRef){ .valid = true, .is_const = true, .const_val = 0.0f },
		.jitter_offset = ca.joff_id != lang::NO_EXPR
			? self.compile_scalar(ca.joff_id)!
			: (TexExprRef){ .valid = true, .is_const = true, .const_val = 1.0f },
		.jitter_scale = ca.jscale_id != lang::NO_EXPR
			? self.compile_scalar(ca.jscale_id)!
			: (TexExprRef){ .valid = true, .is_const = true, .const_val = 0.0f },
		.uv_scale = ca.scale_id != lang::NO_EXPR
			? self.compile_scalar(ca.scale_id)!
			: (TexExprRef){ .valid = true, .is_const = true, .const_val = 1.0f },
	};

	self.warp_depth++;
	desc.target = pat_slot >= 0
		? self.compile_pattern_slice(ca.target_id, pat_slot, 0)!
		: self.compile_pattern_slice(ca.target_id, -1, field_idx)!;
	self.warp_depth--;

	int widx = (int)self.prog.warps.len();
	self.prog.warps.push(desc);
	self.prog.is_procedural = true;
	if (pat_slot < 0) self.push_sstack(e, 1)!;
	self.emit({ .op = EVAL_WARP, .target = widx });
}

// --- 3D spatial mask & projected 2D decal helpers ---

fn TexExprRef const_scalar_ref(float v) @local @inline
{
	return { .valid = true, .is_const = true, .const_val = v };
}

fn TexExprRef? TexCompiler.compile_scalar_signed(&self, lang::ExprId id, bool negate)
{
	if (!negate) return self.compile_scalar(id);

	List {TexExprOp} local_ops;
	local_ops.init(self.prog.allocator);
	defer local_ops.free();

	List {TexExprOp}* prev_buf = self.cur_buf;
	bool prev_uses_ctx = self.uses_ctx;
	sz prev_sstack = self.cur_sstack;
	sz prev_cstack = self.cur_cstack;

	self.cur_buf = &local_ops;
	self.uses_ctx = false;
	self.cur_sstack = 0;
	self.cur_cstack = 0;
	defer
	{
		self.cur_buf = prev_buf;
		self.uses_ctx = prev_uses_ctx;
		self.cur_sstack = prev_sstack;
		self.cur_cstack = prev_cstack;
	}

	self.emit_scalar_node(id)!;
	self.emit({ .op = NEG });

	if (!self.uses_ctx)
	{
		float val = eval_const_scalar_ops(self.prog, local_ops.array_view());
		return const_scalar_ref(val);
	}

	self.prog.is_procedural = true;
	return self.commit_code_slice(&local_ops);
}

fn void? TexCompiler.emit_tuple_comp_scalar(
	&self,
	lang::ExprId id,
	sz comp,
	lang::Expr* site,
	bool negate = false)
{
	lang::Expr* e = self.ast.expr(id);
	if (e.kind == IDENT)
	{
		if (try sym = self.find_sym(e.name))
		{
			if (sym.kind == SYM_STRING && comp < 3)
			{
				Vec3f d = self.parse_dir_string(e, sym.str_val)!;
				float v = comp == 0 ? d.x : (comp == 1 ? d.y : d.z);
				self.push_sstack(site, 1)!;
				self.emit({ .op = PUSH_CONST, .imm = negate ? -v : v });
				return;
			}
			if ((sym.kind == SYM_AST_REF || sym.kind == SYM_COLOR)
				&& sym.def_ast != null
				&& sym.def_expr != lang::NO_EXPR)
			{
				if (self.reemit_depth >= MAX_TEX_REEMIT_DEPTH)
				{
					self.fail(site, "Maximum expression re-emission depth exceeded");
					return TEX_COMPILE_ERROR~;
				}
				lang::Program* prev_ast = self.ast;
				sz prev_floor = self.sym_floor;
				sz prev_limit = self.sym_limit;
				self.reemit_depth++;
				self.ast = sym.def_ast;
				self.sym_floor = sym.def_sym_floor;
				self.sym_limit = sym.def_sym_limit;
				defer
				{
					self.ast = prev_ast;
					self.sym_floor = prev_floor;
					self.sym_limit = prev_limit;
					self.reemit_depth--;
				}
				self.emit_tuple_comp_scalar(sym.def_expr, comp, site, negate)!;
				return;
			}
			self.fail_fmt(site, "Variable '%s' is not a tuple", e.name);
			return TEX_COMPILE_ERROR~;
		}
		if (try b = self.find_binding(e.name))
		{
			if ((sz)b.tuple_len > comp)
			{
				float v = comp == 0 ? b.raw_tuple.x
					: (comp == 1 ? b.raw_tuple.y
					: (comp == 2 ? b.raw_tuple.z : b.raw_tuple.w));
				self.push_sstack(site, 1)!;
				self.emit({ .op = PUSH_CONST, .imm = negate ? -v : v });
				return;
			}
			if (b.is_string && comp < 3)
			{
				Vec3f d = self.parse_dir_string(e, b.str_val)!;
				float v = comp == 0 ? d.x : (comp == 1 ? d.y : d.z);
				self.push_sstack(site, 1)!;
				self.emit({ .op = PUSH_CONST, .imm = negate ? -v : v });
				return;
			}
		}
	}
	if (e.kind == STRING && comp < 3)
	{
		Vec3f d = self.parse_dir_string(e, e.text)!;
		float v = comp == 0 ? d.x : (comp == 1 ? d.y : d.z);
		self.push_sstack(site, 1)!;
		self.emit({ .op = PUSH_CONST, .imm = negate ? -v : v });
		return;
	}
	if (e.kind == UNARY && e.unary.op == NEG)
	{
		self.emit_tuple_comp_scalar(e.unary.operand, comp, site, !negate)!;
		return;
	}
	if (e.kind == TUPLE)
	{
		lang::ExprId[] elems = self.ast.expr_arg_slice(e.elems.elem_start, e.elems.elem_count);
		if (comp >= elems.len)
		{
			self.fail(site, "Tuple index out of bounds");
			return TEX_COMPILE_ERROR~;
		}
		self.emit_scalar_node(elems[comp])!;
		if (negate) self.emit({ .op = NEG });
		return;
	}
	self.fail(site, "Expected a tuple for component access");
	return TEX_COMPILE_ERROR~;
}

fn void? TexCompiler.emit_vec3_to_sstack(
	&self,
	lang::ExprId id,
	String what,
	bool allow_scalar,
	bool negate = false)
{
	lang::Expr* e = self.ast.expr(id);
	if (e.kind == IDENT)
	{
		if (try sym = self.find_sym(e.name))
		{
			// Follow AST metadata on tuples even when `bind_local_assign` typed a 3-tuple as `SYM_COLOR`,
			// preserving raw unclamped 3D coordinates outside `[0, 1]`.
			if ((sym.kind == SYM_AST_REF || sym.kind == SYM_COLOR)
				&& sym.def_ast != null
				&& sym.def_expr != lang::NO_EXPR
				&& self.reemit_depth < MAX_TEX_REEMIT_DEPTH)
			{
				lang::Program* prev_ast = self.ast;
				sz prev_floor = self.sym_floor;
				sz prev_limit = self.sym_limit;
				self.reemit_depth++;
				self.ast = sym.def_ast;
				self.sym_floor = sym.def_sym_floor;
				self.sym_limit = sym.def_sym_limit;
				defer
				{
					self.ast = prev_ast;
					self.sym_floor = prev_floor;
					self.sym_limit = prev_limit;
					self.reemit_depth--;
				}
				self.emit_vec3_to_sstack(sym.def_expr, what, allow_scalar, negate)!;
				return;
			}
			if (sym.kind == SYM_SCALAR && allow_scalar)
			{
				for (sz i = 0; i < 3; i++)
				{
					self.emit_scalar_node(id)!;
					if (negate) self.emit({ .op = NEG });
				}
				return;
			}
		}
		if (try b = self.find_binding(e.name))
		{
			if (b.tuple_len == 3)
			{
				float sign = negate ? -1.0f : 1.0f;
				self.push_sstack(e, 3)!;
				self.emit({ .op = PUSH_CONST, .imm = b.raw_tuple.x * sign });
				self.emit({ .op = PUSH_CONST, .imm = b.raw_tuple.y * sign });
				self.emit({ .op = PUSH_CONST, .imm = b.raw_tuple.z * sign });
				return;
			}
			if (!b.is_color && !b.is_string && b.tuple_len == 0 && allow_scalar)
			{
				float v = negate ? -b.scalar : b.scalar;
				self.push_sstack(e, 3)!;
				self.emit({ .op = PUSH_CONST, .imm = v });
				self.emit({ .op = PUSH_CONST, .imm = v });
				self.emit({ .op = PUSH_CONST, .imm = v });
				return;
			}
		}
	}
	if (e.kind == UNARY && e.unary.op == NEG)
	{
		lang::Expr* inner = self.ast.expr(e.unary.operand);
		if (!allow_scalar || inner.kind == TUPLE)
		{
			self.emit_vec3_to_sstack(e.unary.operand, what, allow_scalar, !negate)!;
			return;
		}
	}
	if (e.kind == TUPLE)
	{
		lang::ExprId[] elems = self.ast.expr_arg_slice(e.elems.elem_start, e.elems.elem_count);
		if (elems.len != 3)
		{
			self.fail_fmt(e, "%s tuple must have 3 components (x, y, z)", what);
			return TEX_COMPILE_ERROR~;
		}
		for (sz i = 0; i < 3; i++)
		{
			self.emit_scalar_node(elems[i])!;
			if (negate) self.emit({ .op = NEG });
		}
		return;
	}
	if (allow_scalar)
	{
		for (sz i = 0; i < 3; i++)
		{
			self.emit_scalar_node(id)!;
			if (negate) self.emit({ .op = NEG });
		}
		return;
	}
	self.fail_fmt(e, "%s expects a 3-tuple (x, y, z)", what);
	return TEX_COMPILE_ERROR~;
}

fn TexExprRef[3]? TexCompiler.compile_vec3_exprs(
	&self,
	lang::ExprId id,
	String what,
	bool allow_scalar,
	bool allow_axis,
	bool negate = false)
{
	lang::Expr* e = self.ast.expr(id);
	if (e.kind == IDENT)
	{
		if (try sym = self.find_sym(e.name))
		{
			if (sym.kind == SYM_STRING && allow_axis)
			{
				Vec3f d = self.parse_dir_string(e, sym.str_val)!;
				float sign = negate ? -1.0f : 1.0f;
				return { const_scalar_ref(d.x * sign), const_scalar_ref(d.y * sign), const_scalar_ref(d.z * sign) };
			}
			if ((sym.kind == SYM_AST_REF || sym.kind == SYM_COLOR)
				&& sym.def_ast != null
				&& sym.def_expr != lang::NO_EXPR
				&& self.reemit_depth < MAX_TEX_REEMIT_DEPTH)
			{
				lang::Program* prev_ast = self.ast;
				sz prev_floor = self.sym_floor;
				sz prev_limit = self.sym_limit;
				self.reemit_depth++;
				self.ast = sym.def_ast;
				self.sym_floor = sym.def_sym_floor;
				self.sym_limit = sym.def_sym_limit;
				defer
				{
					self.ast = prev_ast;
					self.sym_floor = prev_floor;
					self.sym_limit = prev_limit;
					self.reemit_depth--;
				}
				return self.compile_vec3_exprs(sym.def_expr, what, allow_scalar, allow_axis, negate);
			}
			if (sym.kind == SYM_SCALAR && allow_scalar)
			{
				TexExprRef r = self.compile_scalar_signed(id, negate)!;
				return { r, r, r };
			}
		}
		if (try b = self.find_binding(e.name))
		{
			if (b.tuple_len == 3)
			{
				float sign = negate ? -1.0f : 1.0f;
				return {
					const_scalar_ref(b.raw_tuple.x * sign),
					const_scalar_ref(b.raw_tuple.y * sign),
					const_scalar_ref(b.raw_tuple.z * sign),
				};
			}
			if (b.is_string && allow_axis)
			{
				Vec3f d = self.parse_dir_string(e, b.str_val)!;
				float sign = negate ? -1.0f : 1.0f;
				return { const_scalar_ref(d.x * sign), const_scalar_ref(d.y * sign), const_scalar_ref(d.z * sign) };
			}
			if (!b.is_color && !b.is_string && b.tuple_len == 0 && allow_scalar)
			{
				float v = negate ? -b.scalar : b.scalar;
				return { const_scalar_ref(v), const_scalar_ref(v), const_scalar_ref(v) };
			}
		}
		if (allow_axis)
		{
			Vec3f d = self.parse_dir_string(e, e.name)!;
			float sign = negate ? -1.0f : 1.0f;
			return { const_scalar_ref(d.x * sign), const_scalar_ref(d.y * sign), const_scalar_ref(d.z * sign) };
		}
	}
	if (e.kind == STRING && allow_axis)
	{
		Vec3f d = self.parse_dir_string(e, e.text)!;
		float sign = negate ? -1.0f : 1.0f;
		return { const_scalar_ref(d.x * sign), const_scalar_ref(d.y * sign), const_scalar_ref(d.z * sign) };
	}
	if (e.kind == UNARY && e.unary.op == NEG)
	{
		lang::Expr* inner = self.ast.expr(e.unary.operand);
		if (!allow_scalar || inner.kind == TUPLE || (allow_axis && (inner.kind == IDENT || inner.kind == STRING)))
		{
			return self.compile_vec3_exprs(e.unary.operand, what, allow_scalar, allow_axis, !negate);
		}
	}
	if (e.kind == TUPLE)
	{
		lang::ExprId[] elems = self.ast.expr_arg_slice(e.elems.elem_start, e.elems.elem_count);
		if (elems.len != 3)
		{
			self.fail_fmt(e, "%s tuple must have 3 components (x, y, z)", what);
			return TEX_COMPILE_ERROR~;
		}
		return {
			self.compile_scalar_signed(elems[0], negate)!,
			self.compile_scalar_signed(elems[1], negate)!,
			self.compile_scalar_signed(elems[2], negate)!,
		};
	}
	if (allow_scalar)
	{
		TexExprRef r = self.compile_scalar_signed(id, negate)!;
		return { r, r, r };
	}
	self.fail_fmt(e, allow_axis ? "%s expects a 3-tuple (x, y, z) or axis (x, y, z)" : "%s expects a 3-tuple (x, y, z)", what);
	return TEX_COMPILE_ERROR~;
}

fn TexExprRef[2]? TexCompiler.compile_vec2_exprs(
	&self,
	lang::ExprId id,
	String what,
	bool allow_scalar)
{
	lang::Expr* e = self.ast.expr(id);
	if (e.kind == IDENT)
	{
		if (try sym = self.find_sym(e.name))
		{
			if (sym.kind == SYM_AST_REF
				&& sym.def_ast != null
				&& sym.def_expr != lang::NO_EXPR
				&& self.reemit_depth < MAX_TEX_REEMIT_DEPTH)
			{
				lang::Program* prev_ast = self.ast;
				sz prev_floor = self.sym_floor;
				sz prev_limit = self.sym_limit;
				self.reemit_depth++;
				self.ast = sym.def_ast;
				self.sym_floor = sym.def_sym_floor;
				self.sym_limit = sym.def_sym_limit;
				defer
				{
					self.ast = prev_ast;
					self.sym_floor = prev_floor;
					self.sym_limit = prev_limit;
					self.reemit_depth--;
				}
				return self.compile_vec2_exprs(sym.def_expr, what, allow_scalar);
			}
			if (sym.kind == SYM_SCALAR && allow_scalar)
			{
				TexExprRef r = self.compile_scalar(id)!;
				return { r, r };
			}
		}
		if (try b = self.find_binding(e.name))
		{
			if (b.tuple_len == 2)
			{
				return { const_scalar_ref(b.raw_tuple.x), const_scalar_ref(b.raw_tuple.y) };
			}
			if (!b.is_color && !b.is_string && b.tuple_len == 0 && allow_scalar)
			{
				return { const_scalar_ref(b.scalar), const_scalar_ref(b.scalar) };
			}
		}
	}
	if (e.kind == TUPLE)
	{
		lang::ExprId[] elems = self.ast.expr_arg_slice(e.elems.elem_start, e.elems.elem_count);
		if (elems.len != 2)
		{
			self.fail_fmt(e, "%s tuple must have 2 components (w, h)", what);
			return TEX_COMPILE_ERROR~;
		}
		return {
			self.compile_scalar(elems[0])!,
			self.compile_scalar(elems[1])!,
		};
	}
	if (allow_scalar)
	{
		TexExprRef r = self.compile_scalar(id)!;
		return { r, r };
	}
	self.fail_fmt(e, "%s expects a 2-tuple (w, h)", what);
	return TEX_COMPILE_ERROR~;
}

fn void? TexCompiler.emit_mask_ellipsoid_call(
	&self,
	lang::Expr* e,
	lang::CallArg[] args,
	bool has_piped)
{
	if (has_piped)
	{
		self.fail(e, "mask_ellipsoid() cannot receive a piped input");
		return TEX_COMPILE_ERROR~;
	}
	lang::ExprId center_id = lang::NO_EXPR;
	lang::ExprId radii_id = lang::NO_EXPR;
	lang::ExprId rot_id = lang::NO_EXPR;
	lang::ExprId soft_id = lang::NO_EXPR;
	lang::ExprId mirror_id = lang::NO_EXPR;
	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: center_id = arg.value;
				case 1: radii_id = arg.value;
				case 2: rot_id = arg.value;
				case 3: soft_id = arg.value;
				case 4: mirror_id = arg.value;
				default:
					self.fail(e, "Too many positional arguments to 'mask_ellipsoid'");
					return TEX_COMPILE_ERROR~;
			}
			pos++;
			continue;
		}
		switch (arg.name)
		{
			case "center":
			case "pos":      center_id = arg.value;
			case "radii":
			case "radius":
			case "r":        radii_id = arg.value;
			case "rot":
			case "rot_deg":  rot_id = arg.value;
			case "soft":
			case "softness": soft_id = arg.value;
			case "mirror_x":
			case "mirror":   mirror_id = arg.value;
			default:
				self.fail_fmt(e, "Unknown mask_ellipsoid() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}

	if (center_id != lang::NO_EXPR) { self.emit_vec3_to_sstack(center_id, "mask_ellipsoid(center=...)", false)!; }
	else
	{
		self.push_sstack(e, 3)!;
		self.emit({ .op = PUSH_CONST, .imm = 0.0f });
		self.emit({ .op = PUSH_CONST, .imm = 0.0f });
		self.emit({ .op = PUSH_CONST, .imm = 0.0f });
	}
	if (radii_id != lang::NO_EXPR) { self.emit_vec3_to_sstack(radii_id, "mask_ellipsoid(radii=...)", true)!; }
	else
	{
		self.push_sstack(e, 3)!;
		self.emit({ .op = PUSH_CONST, .imm = 0.1f });
		self.emit({ .op = PUSH_CONST, .imm = 0.1f });
		self.emit({ .op = PUSH_CONST, .imm = 0.1f });
	}
	if (rot_id != lang::NO_EXPR) { self.emit_vec3_to_sstack(rot_id, "mask_ellipsoid(rot=...)", false)!; }
	else
	{
		self.push_sstack(e, 3)!;
		self.emit({ .op = PUSH_CONST, .imm = 0.0f });
		self.emit({ .op = PUSH_CONST, .imm = 0.0f });
		self.emit({ .op = PUSH_CONST, .imm = 0.0f });
	}
	if (soft_id != lang::NO_EXPR) { self.emit_scalar_node(soft_id)!; }
	else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.35f }); }
	if (mirror_id != lang::NO_EXPR) { self.emit_scalar_node(mirror_id)!; }
	else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.0f }); }

	self.uses_ctx = true;
	self.prog.is_procedural = true;
	self.cur_sstack -= 10;
	self.emit({ .op = MASK_ELLIPSOID });
}

fn void? TexCompiler.emit_mask_capsule_call(
	&self,
	lang::Expr* e,
	lang::CallArg[] args,
	bool has_piped)
{
	if (has_piped)
	{
		self.fail(e, "mask_capsule() cannot receive a piped input");
		return TEX_COMPILE_ERROR~;
	}
	lang::ExprId a_id = lang::NO_EXPR;
	lang::ExprId b_id = lang::NO_EXPR;
	lang::ExprId r_id = lang::NO_EXPR;
	lang::ExprId soft_id = lang::NO_EXPR;
	lang::ExprId mirror_id = lang::NO_EXPR;
	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: a_id = arg.value;
				case 1: b_id = arg.value;
				case 2: r_id = arg.value;
				case 3: soft_id = arg.value;
				case 4: mirror_id = arg.value;
				default:
					self.fail(e, "Too many positional arguments to 'mask_capsule'");
					return TEX_COMPILE_ERROR~;
			}
			pos++;
			continue;
		}
		switch (arg.name)
		{
			case "a":
			case "start":
			case "p0":       a_id = arg.value;
			case "b":
			case "end":
			case "p1":       b_id = arg.value;
			case "r":
			case "radius":   r_id = arg.value;
			case "soft":
			case "softness": soft_id = arg.value;
			case "mirror_x":
			case "mirror":   mirror_id = arg.value;
			default:
				self.fail_fmt(e, "Unknown mask_capsule() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}

	if (a_id != lang::NO_EXPR) { self.emit_vec3_to_sstack(a_id, "mask_capsule(a=...)", false)!; }
	else
	{
		self.push_sstack(e, 3)!;
		self.emit({ .op = PUSH_CONST, .imm = 0.0f });
		self.emit({ .op = PUSH_CONST, .imm = 0.0f });
		self.emit({ .op = PUSH_CONST, .imm = 0.0f });
	}
	if (b_id != lang::NO_EXPR) { self.emit_vec3_to_sstack(b_id, "mask_capsule(b=...)", false)!; }
	else
	{
		self.push_sstack(e, 3)!;
		self.emit({ .op = PUSH_CONST, .imm = 0.0f });
		self.emit({ .op = PUSH_CONST, .imm = 1.0f });
		self.emit({ .op = PUSH_CONST, .imm = 0.0f });
	}
	if (r_id != lang::NO_EXPR) { self.emit_scalar_node(r_id)!; }
	else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.1f }); }
	if (soft_id != lang::NO_EXPR) { self.emit_scalar_node(soft_id)!; }
	else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.35f }); }
	if (mirror_id != lang::NO_EXPR) { self.emit_scalar_node(mirror_id)!; }
	else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.0f }); }

	self.uses_ctx = true;
	self.prog.is_procedural = true;
	self.cur_sstack -= 8;
	self.emit({ .op = MASK_CAPSULE });
}

struct DecalProjArgs @local
{
	lang::ExprId source_id;
	lang::ExprId pos_id;
	lang::ExprId dir_id;
	lang::ExprId up_id;
	lang::ExprId size_id;
	lang::ExprId depth_id;
	lang::ExprId mirror_id;
	lang::ExprId layer_id;
	lang::ExprId border_fade_id;
	lang::ExprId normal_falloff_id;
	lang::ExprId height_map_id;
	lang::ExprId normal_map_id;
}

fn DecalProjArgs default_decal_proj_args(lang::ExprId source_id = lang::NO_EXPR) @local @inline
{
	return {
		.source_id = source_id,
		.pos_id = lang::NO_EXPR,
		.dir_id = lang::NO_EXPR,
		.up_id = lang::NO_EXPR,
		.size_id = lang::NO_EXPR,
		.depth_id = lang::NO_EXPR,
		.mirror_id = lang::NO_EXPR,
		.layer_id = lang::NO_EXPR,
		.border_fade_id = lang::NO_EXPR,
		.normal_falloff_id = lang::NO_EXPR,
		.height_map_id = lang::NO_EXPR,
		.normal_map_id = lang::NO_EXPR,
	};
}

fn void? TexCompiler.bind_decal_pos_arg(&self, lang::Expr* e, DecalProjArgs* da, sz pos, lang::ExprId val)
{
	switch (pos)
	{
		case 0: da.source_id = val;
		case 1: da.pos_id = val;
		case 2: da.dir_id = val;
		case 3: da.up_id = val;
		case 4: da.size_id = val;
		case 5: da.depth_id = val;
		case 6: da.mirror_id = val;
		default:
			self.fail(e, "Too many positional arguments to 'decal_proj'");
			return TEX_COMPILE_ERROR~;
	}
}

fn bool? TexCompiler.try_bind_decal_common_arg(
	&self,
	lang::Expr* e,
	DecalProjArgs* da,
	lang::CallArg arg,
	bool has_piped_source)
{
	switch (arg.name)
	{
		case "source":
		case "src":
		case "path":
			if (has_piped_source)
			{
				self.fail(e, "decal_proj() already received a piped source input");
				return TEX_COMPILE_ERROR~;
			}
			da.source_id = arg.value;
			return true;
		case "pos":
		case "center":         da.pos_id = arg.value; return true;
		case "dir":            da.dir_id = arg.value; return true;
		case "up":             da.up_id = arg.value; return true;
		case "size":           da.size_id = arg.value; return true;
		case "depth":          da.depth_id = arg.value; return true;
		case "mirror_x":
		case "mirror":         da.mirror_id = arg.value; return true;
		case "layer":          da.layer_id = arg.value; return true;
		case "border_fade":    da.border_fade_id = arg.value; return true;
		case "normal_falloff": da.normal_falloff_id = arg.value; return true;
		default:               return false;
	}
}

fn int? TexCompiler.compile_decal_desc(&self, lang::Expr* e, DecalProjArgs* da, int mode_expect)
{
	if (da.source_id == lang::NO_EXPR)
	{
		self.fail(e, "decal_proj() requires a source expression or image path");
		return TEX_COMPILE_ERROR~;
	}

	TexExprRef[3] pos_r = da.pos_id != lang::NO_EXPR
		? self.compile_vec3_exprs(da.pos_id, "decal_proj(pos=...)", false, false)!
		: (TexExprRef[3]){ const_scalar_ref(0.0f), const_scalar_ref(0.0f), const_scalar_ref(0.0f) };
	TexExprRef[3] dir_r = da.dir_id != lang::NO_EXPR
		? self.compile_vec3_exprs(da.dir_id, "decal_proj(dir=...)", false, true)!
		: (TexExprRef[3]){ const_scalar_ref(0.0f), const_scalar_ref(0.0f), const_scalar_ref(1.0f) };
	TexExprRef[3] up_r = da.up_id != lang::NO_EXPR
		? self.compile_vec3_exprs(da.up_id, "decal_proj(up=...)", false, true)!
		: (TexExprRef[3]){ const_scalar_ref(0.0f), const_scalar_ref(1.0f), const_scalar_ref(0.0f) };
	TexExprRef[2] size_r = da.size_id != lang::NO_EXPR
		? self.compile_vec2_exprs(da.size_id, "decal_proj(size=...)", true)!
		: (TexExprRef[2]){ const_scalar_ref(0.1f), const_scalar_ref(0.1f) };
	TexExprRef depth_r = da.depth_id != lang::NO_EXPR
		? self.compile_scalar(da.depth_id)!
		: const_scalar_ref(0.15f);
	TexExprRef mirror_r = da.mirror_id != lang::NO_EXPR
		? self.compile_scalar(da.mirror_id)!
		: const_scalar_ref(0.0f);
	TexExprRef border_fade_r = da.border_fade_id != lang::NO_EXPR
		? self.compile_scalar(da.border_fade_id)!
		: const_scalar_ref(0.0f);
	TexExprRef normal_falloff_r = da.normal_falloff_id != lang::NO_EXPR
		? self.compile_scalar(da.normal_falloff_id)!
		: const_scalar_ref(-1.0f);

	TexDecalDesc desc = {
		.image_idx = -1,
		.height_img = -1,
		.normal_img = -1,
		.pos_x = pos_r[0],
		.pos_y = pos_r[1],
		.pos_z = pos_r[2],
		.dir_x = dir_r[0],
		.dir_y = dir_r[1],
		.dir_z = dir_r[2],
		.up_x = up_r[0],
		.up_y = up_r[1],
		.up_z = up_r[2],
		.size_x = size_r[0],
		.size_y = size_r[1],
		.depth = depth_r,
		.mirror_x = mirror_r,
		.border_fade = border_fade_r,
		.normal_falloff = normal_falloff_r,
	};

	String raw_path;
	bool is_image_path = self.try_resolve_string_arg(da.source_id, &raw_path)
		&& !@ok(kmath::parse_hex_color(raw_path));

	if (is_image_path)
	{
		if (mode_expect == 0)
		{
			self.fail(e, "decal_proj() with an image path returns RGBA color; use .a or .luma for a scalar mask");
			return TEX_COMPILE_ERROR~;
		}
		uint layer_idx = da.layer_id != lang::NO_EXPR
			? self.compile_const_layer_arg(da.layer_id, "decal_proj()")!
			: 0u;
		int img_idx = self.load_tex_image_cached(self.ast.expr(da.source_id), raw_path, layer_idx)!;
		desc.kind = DECAL_IMAGE;
		desc.image_idx = img_idx;
		desc.target_has_alpha = true;
	}
	else
	{
		if (da.layer_id != lang::NO_EXPR)
		{
			self.fail(e, "decal_proj(layer=...) is only valid when source is an image path");
			return TEX_COMPILE_ERROR~;
		}
		TexExprType src_ty = self.infer_expr_type(da.source_id);
		bool src_is_color = (src_ty == TY_COLOR);
		if (mode_expect == 0 && src_is_color)
		{
			self.fail(e, "decal_proj() with a color source returns RGBA color; use .a or .luma for a scalar mask");
			return TEX_COMPILE_ERROR~;
		}
		if (mode_expect == 1 && !src_is_color)
		{
			self.fail(e, "decal_proj() with a scalar source returns a scalar mask; pass a color/RGBA expression or image path for color output");
			return TEX_COMPILE_ERROR~;
		}

		self.warp_depth++;
		defer self.warp_depth--;
		if (src_is_color)
		{
			TexColorVal tc = self.compile_color(da.source_id)!;
			if (!tc.is_dynamic)
			{
				int cidx = (int)self.prog.const_colors.len();
				self.prog.const_colors.push(tc.const_color);
				sz start = self.prog.code.len();
				self.prog.code.push({ .op = PUSH_COLOR, .target = cidx });
				desc.target = { .valid = true, .is_const = false, .start = (uint)start, .len = 1 };
			}
			else
			{
				desc.target = tc.expr;
			}
			desc.kind = DECAL_COLOR;
			desc.target_has_alpha = tc.has_alpha;
		}
		else
		{
			desc.target = self.compile_scalar(da.source_id)!;
			desc.kind = DECAL_SCALAR;
		}
	}

	if (da.height_map_id != lang::NO_EXPR)
	{
		String hp = self.resolve_string_arg(da.height_map_id, "decal_proj(height_map=...)")!;
		if (hp.len > 0)
		{
			desc.height_img = self.load_tex_image_cached(self.ast.expr(da.height_map_id), hp, 0u)!;
		}
	}
	if (da.normal_map_id != lang::NO_EXPR)
	{
		String np = self.resolve_string_arg(da.normal_map_id, "decal_proj(normal_map=...)")!;
		if (np.len > 0)
		{
			desc.normal_img = self.load_tex_image_cached(self.ast.expr(da.normal_map_id), np, 0u)!;
			self.prog.uses_normal_map = true;
			self.prog.uses_normal_strength = true;
		}
	}

	int didx = (int)self.prog.decals.len();
	self.prog.decals.push(desc);
	self.uses_ctx = true;
	self.prog.is_procedural = true;
	return didx;
}

fn void? TexCompiler.emit_decal_proj_call(
	&self,
	lang::Expr* e,
	lang::CallArg[] args,
	bool has_piped,
	lang::ExprId piped_expr,
	bool is_color)
{
	DecalProjArgs da = default_decal_proj_args(has_piped ? piped_expr : lang::NO_EXPR);
	sz pos = has_piped ? 1 : 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.bind_decal_pos_arg(e, &da, pos, arg.value)!;
			pos++;
			continue;
		}
		if (!self.try_bind_decal_common_arg(e, &da, arg, has_piped)!)
		{
			self.fail_fmt(e, "Unknown decal_proj() argument '%s'", arg.name);
			return TEX_COMPILE_ERROR~;
		}
	}

	int didx = self.compile_decal_desc(e, &da, is_color ? 1 : 0)!;
	if (is_color)
	{
		self.cur_color_has_alpha = true;
		self.push_cstack(e, 1)!;
	}
	else
	{
		self.push_sstack(e, 1)!;
	}
	self.emit({ .op = EVAL_DECAL, .target = didx });
}

fn void? TexCompiler.emit_spatial_call(
	&self,
	lang::Expr* e,
	lang::CallArg[] args,
	bool has_piped,
	lang::ExprId piped_expr)
{
	String callee = e.call.callee;
	SpatialOpKind op;
	float def_radius = 2.0f;
	switch (callee)
	{
		case "blur":        op = BLUR; def_radius = 2.0f;
		case "sharpen":     op = SHARPEN; def_radius = 2.0f;
		case "height_curv": op = HEIGHT_CURV; def_radius = 3.0f;
		case "height_ao":   op = HEIGHT_AO; def_radius = 4.0f;
		case "bevel_map":   op = BEVEL_MAP; def_radius = 3.0f;
		case "dir_blur":    op = DIR_BLUR; def_radius = 6.0f;
		case "edge_detect": op = EDGE_DETECT; def_radius = 2.0f;
		case "dilate":      op = DILATE; def_radius = 3.0f;
		case "erode":       op = ERODE; def_radius = 3.0f;
		case "buffer":      op = CACHE; def_radius = 1.0f;
		default: unreachable();
	}

	lang::ExprId input_id = has_piped ? piped_expr : lang::NO_EXPR;
	lang::ExprId radius_id = lang::NO_EXPR;
	lang::ExprId strength_id = lang::NO_EXPR;
	lang::ExprId angle_id = lang::NO_EXPR;
	lang::ExprId threshold_id = lang::NO_EXPR;

	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (input_id == lang::NO_EXPR && pos == 0)
			{
				input_id = arg.value;
				pos++;
			}
			else if (op == CACHE)
			{
				self.fail_fmt(e, "Too many positional arguments to '%s'", callee);
				return TEX_COMPILE_ERROR~;
			}
			else if (op == DIR_BLUR)
			{
				if (angle_id == lang::NO_EXPR) { angle_id = arg.value; pos++; }
				else if (radius_id == lang::NO_EXPR) { radius_id = arg.value; pos++; }
				else
				{
					self.fail_fmt(e, "Too many positional arguments to '%s'", callee);
					return TEX_COMPILE_ERROR~;
				}
			}
			else if (op == EDGE_DETECT)
			{
				if (radius_id == lang::NO_EXPR) { radius_id = arg.value; pos++; }
				else if (threshold_id == lang::NO_EXPR) { threshold_id = arg.value; pos++; }
				else if (strength_id == lang::NO_EXPR) { strength_id = arg.value; pos++; }
				else
				{
					self.fail_fmt(e, "Too many positional arguments to '%s'", callee);
					return TEX_COMPILE_ERROR~;
				}
			}
			else if (radius_id == lang::NO_EXPR)
			{
				radius_id = arg.value;
				pos++;
			}
			else if (strength_id == lang::NO_EXPR && (op == SHARPEN || op == HEIGHT_CURV || op == HEIGHT_AO))
			{
				strength_id = arg.value;
				pos++;
			}
			else
			{
				self.fail_fmt(e, "Too many positional arguments to '%s'", callee);
				return TEX_COMPILE_ERROR~;
			}
		}
		else
		{
			switch (arg.name)
			{
				case "input":
				case "h":
				case "mask":
				case "x":
					input_id = arg.value;
				case "radius":
					if (op == CACHE)
					{
						self.fail_fmt(e, "Unknown spatial filter argument '%s'", arg.name);
						return TEX_COMPILE_ERROR~;
					}
					radius_id = arg.value;
				case "width":
					if (op != EDGE_DETECT)
					{
						self.fail_fmt(e, "Unknown spatial filter argument '%s'", arg.name);
						return TEX_COMPILE_ERROR~;
					}
					radius_id = arg.value;
				case "angle":
					if (op != DIR_BLUR)
					{
						self.fail_fmt(e, "Unknown spatial filter argument '%s'", arg.name);
						return TEX_COMPILE_ERROR~;
					}
					angle_id = arg.value;
				case "threshold":
				case "thresh":
					if (op != EDGE_DETECT)
					{
						self.fail_fmt(e, "Unknown spatial filter argument '%s'", arg.name);
						return TEX_COMPILE_ERROR~;
					}
					threshold_id = arg.value;
				case "strength":
				case "amount":
					if (op == BLUR || op == BEVEL_MAP || op == DIR_BLUR || op == DILATE || op == ERODE || op == CACHE)
					{
						self.fail_fmt(e, "Unknown spatial filter argument '%s'", arg.name);
						return TEX_COMPILE_ERROR~;
					}
					strength_id = arg.value;
				default:
					self.fail_fmt(e, "Unknown spatial filter argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
			}
		}
	}

	if (input_id == lang::NO_EXPR)
	{
		self.fail_fmt(e, "'%s' requires an input scalar expression", callee);
		return TEX_COMPILE_ERROR~;
	}

	float radius = def_radius;
	if (radius_id != lang::NO_EXPR)
	{
		TexExprRef rr = self.compile_scalar(radius_id)!;
		if (!rr.is_const)
		{
			self.fail_fmt(e, "%s(radius=...) must be a constant number", callee);
			return TEX_COMPILE_ERROR~;
		}
		radius = math::clamp(rr.const_val, 1.0f, 32.0f);
	}

	float strength = 1.0f;
	if (strength_id != lang::NO_EXPR)
	{
		TexExprRef sr = self.compile_scalar(strength_id)!;
		if (!sr.is_const)
		{
			self.fail_fmt(e, "%s(strength=...) must be a constant number", callee);
			return TEX_COMPILE_ERROR~;
		}
		strength = math::max(0.0f, sr.const_val);
	}

	float angle = 0.0f;
	if (angle_id != lang::NO_EXPR)
	{
		TexExprRef ar = self.compile_scalar(angle_id)!;
		if (!ar.is_const)
		{
			self.fail_fmt(e, "%s(angle=...) must be a constant number", callee);
			return TEX_COMPILE_ERROR~;
		}
		angle = ar.const_val;
	}

	float threshold = 0.15f;
	if (threshold_id != lang::NO_EXPR)
	{
		TexExprRef tr = self.compile_scalar(threshold_id)!;
		if (!tr.is_const)
		{
			self.fail_fmt(e, "%s(threshold=...) must be a constant number", callee);
			return TEX_COMPILE_ERROR~;
		}
		threshold = math::clamp(tr.const_val, 0.005f, 1.0f);
	}

	// Inside fallback re-emission or non-buffer warp targets, evaluate scalar input directly
	// instead of allocating duplicate 2D UV spatial passes.
	if (self.fallback_depth > 0 || (self.warp_depth > 0 && op != CACHE))
	{
		self.emit_scalar_node(input_id)!;
		return;
	}

	int prev_warp_depth = self.warp_depth;
	self.warp_depth = 0;
	TexExprRef input_ref = self.compile_scalar(input_id)!;

	TexExprRef fallback_ref;
	if (op == HEIGHT_CURV || op == HEIGHT_AO || op == EDGE_DETECT || op == CACHE)
	{
		self.warp_depth = prev_warp_depth > 0 ? prev_warp_depth : 1;
		self.fallback_depth++;
		fallback_ref = self.compile_scalar(input_id)!;
		self.fallback_depth--;
	}
	self.warp_depth = prev_warp_depth;

	uint pass_idx = (uint)self.prog.spatial_passes.len();
	self.prog.spatial_passes.push({
		.op = op,
		.input_expr = input_ref,
		.fallback_expr = fallback_ref,
		.setup_count = (uint)self.prog.setup_ops.len(),
		.radius = radius,
		.strength = strength,
		.angle = angle,
		.threshold = threshold,
		.out_slot = pass_idx,
	});

	self.uses_ctx = true;
	self.prog.is_procedural = true;
	self.push_sstack(e, 1)!;
	self.emit({ .op = READ_BUF, .target = (int)pass_idx });
}

// --- Scalar expression compiler ---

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

fn void? TexCompiler.emit_noise_call(&self, lang::Expr* e, lang::CallArg[] args)
{
	String fn_name = e.call.callee;
	self.uses_ctx = true;

	switch (fn_name)
	{
		case "perlin":
		case "worley":
		case "worley_edge":
			lang::ExprId sc_id = lang::NO_EXPR;
			lang::ExprId seed_id = lang::NO_EXPR;
			sz pos = 0;
			foreach (arg : args)
			{
				if (arg.name.len == 0)
				{
					if (pos == 0) { sc_id = arg.value; }
					else if (pos == 1) { seed_id = arg.value; }
					else { self.fail_fmt(e, "Too many arguments to '%s'", fn_name); return TEX_COMPILE_ERROR~; }
					pos++;
				}
				else if (arg.name == "scale") { sc_id = arg.value; }
				else if (arg.name == "seed")  { seed_id = arg.value; }
				else
				{
					self.fail_fmt(e, "Unknown noise argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
				}
			}
			if (sc_id == lang::NO_EXPR) { self.fail_fmt(e, "'%s' requires a scale argument", fn_name); return TEX_COMPILE_ERROR~; }
			self.emit_scalar_node(sc_id)!;
			if (seed_id != lang::NO_EXPR) { self.emit_scalar_node(seed_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.0f }); }
			self.cur_sstack--;
			TexOpKind op = fn_name == "perlin" ? NOISE_PERLIN
				: (fn_name == "worley" ? NOISE_WORLEY : NOISE_WORLEY_EDGE);
			self.emit({ .op = op });

		case "scratches":
			lang::ExprId[8] slots = {
				lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR,
				lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR,
			};
			float[8] defs = { 12.0f, 4.0f, 0.55f, 0.055f, 0.18f, 0.0f, 1.0f, 0.0f };
			sz pos = 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 8) { self.fail(e, "Too many arguments to 'scratches'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "scale":        idx = 0;
						case "layers":       idx = 1;
						case "length":
						case "len":          idx = 2;
						case "width":        idx = 3;
						case "waviness":
						case "wave":         idx = 4;
						case "angle":
						case "angle_deg":    idx = 5;
						case "jitter":
						case "angle_jitter": idx = 6;
						case "seed":         idx = 7;
						default:
							self.fail_fmt(e, "Unknown scratches() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			for (sz i = 0; i < 8; i++)
			{
				if (slots[i] != lang::NO_EXPR) { self.emit_scalar_node(slots[i])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = defs[i] }); }
			}
			self.cur_sstack -= 7;
			self.emit({ .op = NOISE_SCRATCHES });

		case "fibers":
			lang::ExprId[7] slots = {
				lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR,
				lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR,
			};
			float[7] defs = { 28.0f, 0.65f, 0.08f, 0.25f, 0.0f, 0.35f, 0.0f };
			sz pos = 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 7) { self.fail(e, "Too many arguments to 'fibers'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "scale":        idx = 0;
						case "length":
						case "len":          idx = 1;
						case "width":        idx = 2;
						case "waviness":
						case "wave":         idx = 3;
						case "angle":
						case "angle_deg":    idx = 4;
						case "jitter":
						case "angle_jitter": idx = 5;
						case "seed":         idx = 6;
						default:
							self.fail_fmt(e, "Unknown fibers() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			for (sz i = 0; i < 7; i++)
			{
				if (slots[i] != lang::NO_EXPR) { self.emit_scalar_node(slots[i])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = defs[i] }); }
			}
			self.cur_sstack -= 6;
			self.emit({ .op = NOISE_FIBERS });

		case "fbm":
		case "ridged":
			lang::ExprId sc_id = lang::NO_EXPR;
			lang::ExprId oct_id = lang::NO_EXPR;
			lang::ExprId seed_id = lang::NO_EXPR;
			sz pos = 0;
			foreach (arg : args)
			{
				if (arg.name.len == 0)
				{
					if (pos == 0) { sc_id = arg.value; }
					else if (pos == 1) { oct_id = arg.value; }
					else if (pos == 2) { seed_id = arg.value; }
					else { self.fail_fmt(e, "Too many arguments to '%s'", fn_name); return TEX_COMPILE_ERROR~; }
					pos++;
				}
				else if (arg.name == "scale") { sc_id = arg.value; }
				else if (arg.name == "octaves" || arg.name == "oct") { oct_id = arg.value; }
				else if (arg.name == "seed") { seed_id = arg.value; }
				else
				{
					self.fail_fmt(e, "Unknown noise argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
				}
			}
			if (sc_id == lang::NO_EXPR) { self.fail_fmt(e, "'%s' requires a scale argument", fn_name); return TEX_COMPILE_ERROR~; }
			self.emit_scalar_node(sc_id)!;
			if (oct_id != lang::NO_EXPR) { self.emit_scalar_node(oct_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 4.0f }); }
			if (seed_id != lang::NO_EXPR) { self.emit_scalar_node(seed_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.0f }); }
			self.cur_sstack -= 2;
			self.emit({ .op = fn_name == "fbm" ? NOISE_FBM : NOISE_RIDGED });

		case "warped":
			lang::ExprId sc_id = lang::NO_EXPR;
			lang::ExprId str_id = lang::NO_EXPR;
			lang::ExprId seed_id = lang::NO_EXPR;
			sz pos = 0;
			foreach (arg : args)
			{
				if (arg.name.len == 0)
				{
					if (pos == 0) { sc_id = arg.value; }
					else if (pos == 1) { str_id = arg.value; }
					else if (pos == 2) { seed_id = arg.value; }
					else { self.fail(e, "Too many arguments to 'warped'"); return TEX_COMPILE_ERROR~; }
					pos++;
				}
				else if (arg.name == "scale") { sc_id = arg.value; }
				else if (arg.name == "strength" || arg.name == "warp") { str_id = arg.value; }
				else if (arg.name == "seed") { seed_id = arg.value; }
				else
				{
					self.fail_fmt(e, "Unknown warped() argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
				}
			}
			if (sc_id == lang::NO_EXPR) { self.fail(e, "'warped' requires a scale argument"); return TEX_COMPILE_ERROR~; }
			self.emit_scalar_node(sc_id)!;
			if (str_id != lang::NO_EXPR) { self.emit_scalar_node(str_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.65f }); }
			if (seed_id != lang::NO_EXPR) { self.emit_scalar_node(seed_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.0f }); }
			self.cur_sstack -= 2;
			self.emit({ .op = NOISE_WARPED });

		case "brushed":
			lang::ExprId[3] s_id = { lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR };
			lang::ExprId seed_id = lang::NO_EXPR;
			sz pos = 0;
			foreach (arg : args)
			{
				if (arg.name.len == 0)
				{
					if (pos < 3) { s_id[pos] = arg.value; }
					else if (pos == 3) { seed_id = arg.value; }
					else { self.fail(e, "Too many arguments to 'brushed'"); return TEX_COMPILE_ERROR~; }
					pos++;
				}
				else if (arg.name == "seed") { seed_id = arg.value; }
				else
				{
					self.fail_fmt(e, "Unknown brushed() argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
				}
			}
			if (s_id[0] == lang::NO_EXPR || s_id[1] == lang::NO_EXPR || s_id[2] == lang::NO_EXPR)
			{
				self.fail(e, "'brushed' requires 3 axis scale arguments (sx, sy, sz)");
				return TEX_COMPILE_ERROR~;
			}
			self.emit_scalar_node(s_id[0])!;
			self.emit_scalar_node(s_id[1])!;
			self.emit_scalar_node(s_id[2])!;
			if (seed_id != lang::NO_EXPR) { self.emit_scalar_node(seed_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.0f }); }
			self.cur_sstack -= 3;
			self.emit({ .op = NOISE_BRUSHED });

		case "drips":
			lang::ExprId sc_id = lang::NO_EXPR;
			lang::ExprId stretch_id = lang::NO_EXPR;
			lang::ExprId seed_id = lang::NO_EXPR;
			sz pos = 0;
			foreach (arg : args)
			{
				if (arg.name.len == 0)
				{
					if (pos == 0) { sc_id = arg.value; }
					else if (pos == 1) { stretch_id = arg.value; }
					else if (pos == 2) { seed_id = arg.value; }
					else { self.fail(e, "Too many arguments to 'drips'"); return TEX_COMPILE_ERROR~; }
					pos++;
				}
				else if (arg.name == "scale") { sc_id = arg.value; }
				else if (arg.name == "stretch") { stretch_id = arg.value; }
				else if (arg.name == "seed") { seed_id = arg.value; }
				else
				{
					self.fail_fmt(e, "Unknown drips() argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
				}
			}
			if (sc_id != lang::NO_EXPR) { self.emit_scalar_node(sc_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 4.0f }); }
			if (stretch_id != lang::NO_EXPR) { self.emit_scalar_node(stretch_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 1.0f }); }
			if (seed_id != lang::NO_EXPR) { self.emit_scalar_node(seed_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.0f }); }
			self.cur_sstack -= 2;
			self.emit({ .op = NOISE_DRIPS });

		case "cell_id":
			lang::ExprId sc_id = lang::NO_EXPR;
			lang::ExprId seed_id = lang::NO_EXPR;
			sz pos = 0;
			foreach (arg : args)
			{
				if (arg.name.len == 0)
				{
					if (pos == 0) { sc_id = arg.value; }
					else if (pos == 1) { seed_id = arg.value; }
					else { self.fail(e, "Too many arguments to 'cell_id'"); return TEX_COMPILE_ERROR~; }
					pos++;
				}
				else if (arg.name == "scale") { sc_id = arg.value; }
				else if (arg.name == "seed") { seed_id = arg.value; }
				else
				{
					self.fail_fmt(e, "Unknown cell_id() argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
				}
			}
			if (sc_id != lang::NO_EXPR) { self.emit_scalar_node(sc_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 4.0f }); }
			if (seed_id != lang::NO_EXPR) { self.emit_scalar_node(seed_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.0f }); }
			self.cur_sstack--;
			self.emit({ .op = NOISE_CELL_ID });

		case "fbm_aniso":
			lang::ExprId[5] slots = { lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR };
			sz pos = 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 5) { self.fail(e, "Too many arguments to 'fbm_aniso'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "sx": idx = 0;
						case "sy": idx = 1;
						case "sz": idx = 2;
						case "oct":
						case "octaves": idx = 3;
						case "seed": idx = 4;
						default:
							self.fail_fmt(e, "Unknown fbm_aniso() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			if (slots[0] == lang::NO_EXPR || slots[1] == lang::NO_EXPR || slots[2] == lang::NO_EXPR)
			{
				self.fail(e, "'fbm_aniso' requires 3 axis scale arguments (sx, sy, sz)");
				return TEX_COMPILE_ERROR~;
			}
			self.emit_scalar_node(slots[0])!;
			self.emit_scalar_node(slots[1])!;
			self.emit_scalar_node(slots[2])!;
			if (slots[3] != lang::NO_EXPR) { self.emit_scalar_node(slots[3])!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 5.0f }); }
			if (slots[4] != lang::NO_EXPR) { self.emit_scalar_node(slots[4])!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.0f }); }
			self.cur_sstack -= 4;
			self.emit({ .op = NOISE_FBM_ANISO });

		case "hammered":
			lang::ExprId sc_id = lang::NO_EXPR;
			lang::ExprId depth_id = lang::NO_EXPR;
			lang::ExprId seed_id = lang::NO_EXPR;
			sz pos = 0;
			foreach (arg : args)
			{
				if (arg.name.len == 0)
				{
					if (pos == 0) { sc_id = arg.value; }
					else if (pos == 1) { depth_id = arg.value; }
					else if (pos == 2) { seed_id = arg.value; }
					else { self.fail(e, "Too many arguments to 'hammered'"); return TEX_COMPILE_ERROR~; }
					pos++;
				}
				else if (arg.name == "scale") { sc_id = arg.value; }
				else if (arg.name == "depth") { depth_id = arg.value; }
				else if (arg.name == "seed")  { seed_id = arg.value; }
				else
				{
					self.fail_fmt(e, "Unknown hammered() argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
				}
			}
			if (sc_id != lang::NO_EXPR) { self.emit_scalar_node(sc_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 24.0f }); }
			if (depth_id != lang::NO_EXPR) { self.emit_scalar_node(depth_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 1.0f }); }
			if (seed_id != lang::NO_EXPR) { self.emit_scalar_node(seed_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.0f }); }
			self.cur_sstack -= 2;
			self.emit({ .op = NOISE_HAMMERED });

		case "micro_pitting":
			lang::ExprId sc_id = lang::NO_EXPR;
			lang::ExprId dens_id = lang::NO_EXPR;
			lang::ExprId seed_id = lang::NO_EXPR;
			sz pos = 0;
			foreach (arg : args)
			{
				if (arg.name.len == 0)
				{
					if (pos == 0) { sc_id = arg.value; }
					else if (pos == 1) { dens_id = arg.value; }
					else if (pos == 2) { seed_id = arg.value; }
					else { self.fail(e, "Too many arguments to 'micro_pitting'"); return TEX_COMPILE_ERROR~; }
					pos++;
				}
				else if (arg.name == "scale")   { sc_id = arg.value; }
				else if (arg.name == "density") { dens_id = arg.value; }
				else if (arg.name == "seed")    { seed_id = arg.value; }
				else
				{
					self.fail_fmt(e, "Unknown micro_pitting() argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
				}
			}
			if (sc_id != lang::NO_EXPR) { self.emit_scalar_node(sc_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 65.0f }); }
			if (dens_id != lang::NO_EXPR) { self.emit_scalar_node(dens_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.45f }); }
			if (seed_id != lang::NO_EXPR) { self.emit_scalar_node(seed_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.0f }); }
			self.cur_sstack -= 2;
			self.emit({ .op = NOISE_MICRO_PITTING });

		case "grunge":
		case "grunge_stains":
			lang::ExprId sc_id = lang::NO_EXPR;
			lang::ExprId seed_id = lang::NO_EXPR;
			sz pos = 0;
			foreach (arg : args)
			{
				if (arg.name.len == 0)
				{
					if (pos == 0) { sc_id = arg.value; }
					else if (pos == 1) { seed_id = arg.value; }
					else { self.fail_fmt(e, "Too many arguments to '%s'", fn_name); return TEX_COMPILE_ERROR~; }
					pos++;
				}
				else if (arg.name == "scale") { sc_id = arg.value; }
				else if (arg.name == "seed")  { seed_id = arg.value; }
				else
				{
					self.fail_fmt(e, "Unknown grunge() argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
				}
			}
			if (sc_id != lang::NO_EXPR) { self.emit_scalar_node(sc_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 8.0f }); }
			if (seed_id != lang::NO_EXPR) { self.emit_scalar_node(seed_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.0f }); }
			self.cur_sstack--;
			self.emit({ .op = NOISE_GRUNGE });

		default:
			unreachable();
	}
}

fn void? TexCompiler.emit_sdf2d_call(
	&self,
	lang::Expr* e,
	lang::CallArg[] args,
	bool has_piped,
	lang::ExprId piped_expr)
{
	String fn_name = e.call.callee;
	switch (fn_name)
	{
		case "sd_circle":
			if (has_piped) { self.fail(e, "sd_circle() cannot receive a piped input"); return TEX_COMPILE_ERROR~; }
			self.uses_ctx = true;
			lang::ExprId[3] slots = { lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR };
			float[3] defs = { 0.35f, 0.5f, 0.5f };
			sz pos = 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 3) { self.fail(e, "Too many arguments to 'sd_circle'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "r":
						case "radius": idx = 0;
						case "cx":
						case "x":      idx = 1;
						case "cy":
						case "y":      idx = 2;
						default:
							self.fail_fmt(e, "Unknown sd_circle() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			for (sz i = 0; i < 3; i++)
			{
				if (slots[i] != lang::NO_EXPR) { self.emit_scalar_node(slots[i])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = defs[i] }); }
			}
			self.cur_sstack -= 2;
			self.emit({ .op = SD_CIRCLE });

		case "sd_box":
			if (has_piped) { self.fail(e, "sd_box() cannot receive a piped input"); return TEX_COMPILE_ERROR~; }
			self.uses_ctx = true;
			lang::ExprId[5] slots = { lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR };
			float[5] defs = { 0.5f, 0.5f, 0.0f, 0.5f, 0.5f };
			sz pos = 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 5) { self.fail(e, "Too many arguments to 'sd_box'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "w":
						case "width":  idx = 0;
						case "h":
						case "height": idx = 1;
						case "r":
						case "round":
						case "radius": idx = 2;
						case "cx":
						case "x":      idx = 3;
						case "cy":
						case "y":      idx = 4;
						default:
							self.fail_fmt(e, "Unknown sd_box() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			for (sz i = 0; i < 5; i++)
			{
				if (slots[i] != lang::NO_EXPR) { self.emit_scalar_node(slots[i])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = defs[i] }); }
			}
			self.cur_sstack -= 4;
			self.emit({ .op = SD_BOX });

		case "sd_polygon":
			if (has_piped) { self.fail(e, "sd_polygon() cannot receive a piped input"); return TEX_COMPILE_ERROR~; }
			self.uses_ctx = true;
			lang::ExprId[6] slots = {
				lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR,
				lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR,
			};
			float[6] defs = { 6.0f, 0.35f, 0.0f, 0.0f, 0.5f, 0.5f };
			sz pos = 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 6) { self.fail(e, "Too many arguments to 'sd_polygon'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "sides":
						case "n":        idx = 0;
						case "r":
						case "radius":   idx = 1;
						case "round":    idx = 2;
						case "rot":
						case "angle":
						case "rotation": idx = 3;
						case "cx":
						case "x":        idx = 4;
						case "cy":
						case "y":        idx = 5;
						default:
							self.fail_fmt(e, "Unknown sd_polygon() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			for (sz i = 0; i < 6; i++)
			{
				if (slots[i] != lang::NO_EXPR) { self.emit_scalar_node(slots[i])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = defs[i] }); }
			}
			self.cur_sstack -= 5;
			self.emit({ .op = SD_POLYGON });

		case "sd_capsule":
			if (has_piped) { self.fail(e, "sd_capsule() cannot receive a piped input"); return TEX_COMPILE_ERROR~; }
			self.uses_ctx = true;
			lang::ExprId[5] slots = { lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR };
			float[5] defs = { 0.4f, 0.12f, 0.0f, 0.5f, 0.5f };
			sz pos = 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 5) { self.fail(e, "Too many arguments to 'sd_capsule'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "len":
						case "length":   idx = 0;
						case "r":
						case "radius":   idx = 1;
						case "rot":
						case "angle":
						case "rotation": idx = 2;
						case "cx":
						case "x":        idx = 3;
						case "cy":
						case "y":        idx = 4;
						default:
							self.fail_fmt(e, "Unknown sd_capsule() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			for (sz i = 0; i < 5; i++)
			{
				if (slots[i] != lang::NO_EXPR) { self.emit_scalar_node(slots[i])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = defs[i] }); }
			}
			self.cur_sstack -= 4;
			self.emit({ .op = SD_CAPSULE });

		case "sd_ring":
			if (has_piped) { self.fail(e, "sd_ring() cannot receive a piped input"); return TEX_COMPILE_ERROR~; }
			self.uses_ctx = true;
			lang::ExprId[4] slots = { lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR };
			float[4] defs = { 0.35f, 0.08f, 0.5f, 0.5f };
			sz pos = 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 4) { self.fail(e, "Too many arguments to 'sd_ring'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "r":
						case "radius": idx = 0;
						case "width":
						case "w":      idx = 1;
						case "cx":
						case "x":      idx = 2;
						case "cy":
						case "y":      idx = 3;
						default:
							self.fail_fmt(e, "Unknown sd_ring() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			for (sz i = 0; i < 4; i++)
			{
				if (slots[i] != lang::NO_EXPR) { self.emit_scalar_node(slots[i])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = defs[i] }); }
			}
			self.cur_sstack -= 3;
			self.emit({ .op = SD_RING });

		case "sd_cross":
			if (has_piped) { self.fail(e, "sd_cross() cannot receive a piped input"); return TEX_COMPILE_ERROR~; }
			self.uses_ctx = true;
			lang::ExprId[5] slots = { lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR };
			float[5] defs = { 0.4f, 0.12f, 0.0f, 0.5f, 0.5f };
			sz pos = 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 5) { self.fail(e, "Too many arguments to 'sd_cross'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "size":
						case "s":     idx = 0;
						case "arm":
						case "width": idx = 1;
						case "round":
						case "r":     idx = 2;
						case "cx":
						case "x":     idx = 3;
						case "cy":
						case "y":     idx = 4;
						default:
							self.fail_fmt(e, "Unknown sd_cross() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			for (sz i = 0; i < 5; i++)
			{
				if (slots[i] != lang::NO_EXPR) { self.emit_scalar_node(slots[i])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = defs[i] }); }
			}
			self.cur_sstack -= 4;
			self.emit({ .op = SD_CROSS });

		case "sd_union":
		case "sd_sub":
		case "sd_intersect":
			lang::ExprId[2] slots = { has_piped ? piped_expr : lang::NO_EXPR, lang::NO_EXPR };
			sz pos = has_piped ? 1 : 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 2) { self.fail_fmt(e, "Too many arguments to '%s'", fn_name); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else if (arg.name == "a") { idx = 0; }
				else if (arg.name == "b") { idx = 1; }
				else
				{
					self.fail_fmt(e, "Unknown %s() argument", fn_name);
					return TEX_COMPILE_ERROR~;
				}
				slots[idx] = arg.value;
			}
			if (slots[0] == lang::NO_EXPR || slots[1] == lang::NO_EXPR)
			{
				self.fail_fmt(e, "'%s' requires two signed distance arguments (a, b)", fn_name);
				return TEX_COMPILE_ERROR~;
			}
			self.emit_scalar_node(slots[0])!;
			self.emit_scalar_node(slots[1])!;
			self.cur_sstack--;
			TexOpKind op = fn_name == "sd_union" ? SD_UNION : (fn_name == "sd_sub" ? SD_SUB : SD_INTERSECT);
			self.emit({ .op = op });

		case "sd_smin":
		case "sd_smax":
			lang::ExprId[3] slots = { has_piped ? piped_expr : lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR };
			sz pos = has_piped ? 1 : 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 3) { self.fail_fmt(e, "Too many arguments to '%s'", fn_name); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else if (arg.name == "a") { idx = 0; }
				else if (arg.name == "b") { idx = 1; }
				else if (arg.name == "k" || arg.name == "r" || arg.name == "radius") { idx = 2; }
				else
				{
					self.fail_fmt(e, "Unknown %s() argument", fn_name);
					return TEX_COMPILE_ERROR~;
				}
				slots[idx] = arg.value;
			}
			if (slots[0] == lang::NO_EXPR || slots[1] == lang::NO_EXPR)
			{
				self.fail_fmt(e, "'%s' requires two signed distance arguments (a, b)", fn_name);
				return TEX_COMPILE_ERROR~;
			}
			self.emit_scalar_node(slots[0])!;
			self.emit_scalar_node(slots[1])!;
			if (slots[2] != lang::NO_EXPR) { self.emit_scalar_node(slots[2])!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.05f }); }
			self.cur_sstack -= 2;
			self.emit({ .op = fn_name == "sd_smin" ? SD_SMIN : SD_SMAX });

		case "sd_annular":
			lang::ExprId[2] slots = { has_piped ? piped_expr : lang::NO_EXPR, lang::NO_EXPR };
			sz pos = has_piped ? 1 : 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 2) { self.fail(e, "Too many arguments to 'sd_annular'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else if (arg.name == "d" || arg.name == "x") { idx = 0; }
				else if (arg.name == "r" || arg.name == "width" || arg.name == "radius") { idx = 1; }
				else
				{
					self.fail_fmt(e, "Unknown sd_annular() argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
				}
				slots[idx] = arg.value;
			}
			if (slots[0] == lang::NO_EXPR)
			{
				self.fail(e, "sd_annular() requires a signed distance input");
				return TEX_COMPILE_ERROR~;
			}
			self.emit_scalar_node(slots[0])!;
			if (slots[1] != lang::NO_EXPR) { self.emit_scalar_node(slots[1])!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.05f }); }
			self.cur_sstack--;
			self.emit({ .op = SD_ANNULAR });

		case "sd_show":
			lang::ExprId[2] slots = { has_piped ? piped_expr : lang::NO_EXPR, lang::NO_EXPR };
			sz pos = has_piped ? 1 : 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 2) { self.fail(e, "Too many arguments to 'sd_show'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else if (arg.name == "d" || arg.name == "x") { idx = 0; }
				else if (arg.name == "bevel" || arg.name == "b") { idx = 1; }
				else
				{
					self.fail_fmt(e, "Unknown sd_show() argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
				}
				slots[idx] = arg.value;
			}
			if (slots[0] == lang::NO_EXPR)
			{
				self.fail(e, "sd_show() requires a signed distance input");
				return TEX_COMPILE_ERROR~;
			}
			self.emit_scalar_node(slots[0])!;
			if (slots[1] != lang::NO_EXPR) { self.emit_scalar_node(slots[1])!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.05f }); }
			self.cur_sstack--;
			self.emit({ .op = SD_SHOW });

		default:
			unreachable();
	}
}

fn void? TexCompiler.emit_scalar_call_or_pipe(
	&self,
	lang::Expr* e,
	bool has_piped,
	lang::ExprId piped_expr)
{
	lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
	String fn_name = e.call.callee;

	// Scalar value filters supporting both direct and piped invocation.
	switch (fn_name)
	{
		case "invert":
			lang::ExprId x_id = has_piped ? piped_expr : lang::NO_EXPR;
			if (!has_piped)
			{
				if (args.len != 1 || args[0].name.len > 0)
				{
					self.fail(e, "invert() expects 1 scalar argument (or piped value)");
					return TEX_COMPILE_ERROR~;
				}
				x_id = args[0].value;
			}
			else if (args.len != 0)
			{
				self.fail(e, "invert() takes no extra arguments when piped");
				return TEX_COMPILE_ERROR~;
			}
			self.emit_scalar_node(x_id)!;
			self.emit({ .op = FN_INVERT });
			return;

		case "levels":
			lang::ExprId[6] slots = { has_piped ? piped_expr : lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR };
			float[6] defs = { 0.0f, 0.0f, 1.0f, 1.0f, 0.0f, 1.0f };
			sz pos = has_piped ? 1 : 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 6) { self.fail(e, "Too many arguments to 'levels'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "x":
						case "v":        idx = 0;
						case "in_low":   idx = 1;
						case "in_high":  idx = 2;
						case "gamma":    idx = 3;
						case "out_low":  idx = 4;
						case "out_high": idx = 5;
						default:
							self.fail_fmt(e, "Unknown levels() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			if (slots[0] == lang::NO_EXPR) { self.fail(e, "levels() requires an input value"); return TEX_COMPILE_ERROR~; }
			for (sz i = 0; i < 6; i++)
			{
				if (slots[i] != lang::NO_EXPR) { self.emit_scalar_node(slots[i])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = defs[i] }); }
			}
			self.cur_sstack -= 5;
			self.emit({ .op = FN_LEVELS });
			return;

		case "hist_scan":
			lang::ExprId[3] slots = { has_piped ? piped_expr : lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR };
			float[3] defs = { 0.0f, 0.5f, 0.5f };
			sz pos = has_piped ? 1 : 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 3) { self.fail(e, "Too many arguments to 'hist_scan'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "x":
						case "v":        idx = 0;
						case "pos":
						case "position": idx = 1;
						case "contrast": idx = 2;
						default:
							self.fail_fmt(e, "Unknown hist_scan() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			if (slots[0] == lang::NO_EXPR) { self.fail(e, "hist_scan() requires an input value"); return TEX_COMPILE_ERROR~; }
			for (sz i = 0; i < 3; i++)
			{
				if (slots[i] != lang::NO_EXPR) { self.emit_scalar_node(slots[i])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = defs[i] }); }
			}
			self.cur_sstack -= 2;
			self.emit({ .op = FN_HIST_SCAN });
			return;

		case "hist_range":
			lang::ExprId[3] slots = { has_piped ? piped_expr : lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR };
			float[3] defs = { 0.0f, 0.5f, 0.5f };
			sz pos = has_piped ? 1 : 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					if (pos >= 3) { self.fail(e, "Too many arguments to 'hist_range'"); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "x":
						case "v":        idx = 0;
						case "pos":
						case "position": idx = 1;
						case "range":    idx = 2;
						default:
							self.fail_fmt(e, "Unknown hist_range() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			if (slots[0] == lang::NO_EXPR) { self.fail(e, "hist_range() requires an input value"); return TEX_COMPILE_ERROR~; }
			for (sz i = 0; i < 3; i++)
			{
				if (slots[i] != lang::NO_EXPR) { self.emit_scalar_node(slots[i])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = defs[i] }); }
			}
			self.cur_sstack -= 2;
			self.emit({ .op = FN_HIST_RANGE });
			return;

		case "curve":
			lang::ExprId x_id = has_piped ? piped_expr : lang::NO_EXPR;
			lang::ExprId stops_id = lang::NO_EXPR;
			sz pos = has_piped ? 1 : 0;
			foreach (arg : args)
			{
				if (arg.name.len == 0)
				{
					if (pos == 0) { x_id = arg.value; }
					else if (pos == 1) { stops_id = arg.value; }
					else { self.fail(e, "Too many arguments to 'curve'"); return TEX_COMPILE_ERROR~; }
					pos++;
				}
				else if (arg.name == "x" || arg.name == "v") { x_id = arg.value; }
				else if (arg.name == "stops" || arg.name == "points") { stops_id = arg.value; }
				else
				{
					self.fail_fmt(e, "Unknown curve() argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
				}
			}
			if (x_id == lang::NO_EXPR || stops_id == lang::NO_EXPR)
			{
				self.fail(e, "curve() requires input value and stops list");
				return TEX_COMPILE_ERROR~;
			}
			int c_start;
			int c_len;
			self.compile_curve_stops(stops_id, &c_start, &c_len)!;
			self.emit_scalar_node(x_id)!;
			self.emit({ .op = FN_CURVE, .target = c_start, .aux = c_len });
			return;

		case "blend":
			lang::ExprId a_id = has_piped ? piped_expr : lang::NO_EXPR;
			lang::ExprId mode_id = lang::NO_EXPR;
			lang::ExprId b_id = lang::NO_EXPR;
			lang::ExprId op_id = lang::NO_EXPR;
			sz pos = has_piped ? 1 : 0;
			foreach (arg : args)
			{
				if (arg.name.len == 0)
				{
					if (pos == 0) { a_id = arg.value; }
					else if (pos == 1) { mode_id = arg.value; }
					else if (pos == 2) { b_id = arg.value; }
					else if (pos == 3) { op_id = arg.value; }
					else { self.fail(e, "Too many arguments to 'blend'"); return TEX_COMPILE_ERROR~; }
					pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "a":
						case "base":    a_id = arg.value;
						case "mode":    mode_id = arg.value;
						case "b":
						case "other":
						case "top":     b_id = arg.value;
						case "opacity": op_id = arg.value;
						default:
							self.fail_fmt(e, "Unknown blend() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
			}
			if (a_id == lang::NO_EXPR || mode_id == lang::NO_EXPR || b_id == lang::NO_EXPR)
			{
				self.fail(e, "blend() requires base, mode, and top arguments");
				return TEX_COMPILE_ERROR~;
			}
			String mstr = self.resolve_string_arg(mode_id, "blend mode")!;
			TexBlendMode mode = self.parse_blend_mode(self.ast.expr(mode_id), mstr)!;
			self.emit_scalar_node(a_id)!;
			self.emit_scalar_node(b_id)!;
			if (op_id != lang::NO_EXPR) { self.emit_scalar_node(op_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 1.0f }); }
			self.cur_sstack -= 2;
			self.emit({ .op = FN_BLEND_SCALAR, .target = (int)mode.ordinal });
			return;

		case "warp":
		case "dir_warp":
		case "slope_blur":
			self.emit_warp_call(e, args, has_piped, piped_expr, is_color: false)!;
			return;

		case "cell_uv":
			self.emit_cell_uv_call(e, args, has_piped, piped_expr, is_color: false)!;
			return;

		case "mask_ellipsoid":
			self.emit_mask_ellipsoid_call(e, args, has_piped)!;
			return;

		case "mask_capsule":
			self.emit_mask_capsule_call(e, args, has_piped)!;
			return;

		case "decal_proj":
			self.emit_decal_proj_call(e, args, has_piped, piped_expr, is_color: false)!;
			return;

		case "sd_circle":
		case "sd_box":
		case "sd_polygon":
		case "sd_capsule":
		case "sd_ring":
		case "sd_cross":
		case "sd_union":
		case "sd_sub":
		case "sd_intersect":
		case "sd_smin":
		case "sd_smax":
		case "sd_annular":
		case "sd_show":
			self.emit_sdf2d_call(e, args, has_piped, piped_expr)!;
			return;

		case "blur":
		case "sharpen":
		case "height_curv":
		case "height_ao":
		case "bevel_map":
		case "dir_blur":
		case "edge_detect":
		case "dilate":
		case "erode":
		case "buffer":
			self.emit_spatial_call(e, args, has_piped, piped_expr)!;
			return;

		case "image_gray":
			if (has_piped)
			{
				self.fail(e, "image_gray() cannot receive a piped input");
				return TEX_COMPILE_ERROR~;
			}
			lang::ExprId path_id = lang::NO_EXPR;
			lang::ExprId scale_id = lang::NO_EXPR;
			lang::ExprId chan_id = lang::NO_EXPR;
			lang::ExprId mode_id = lang::NO_EXPR;
			lang::ExprId layer_id = lang::NO_EXPR;
			sz pos = 0;
			foreach (arg : args)
			{
				if (arg.name.len == 0)
				{
					if (pos == 0) { path_id = arg.value; }
					else if (pos == 1) { scale_id = arg.value; }
					else if (pos == 2) { chan_id = arg.value; }
					else if (pos == 3) { mode_id = arg.value; }
					else if (pos == 4) { layer_id = arg.value; }
					else { self.fail(e, "Too many arguments to 'image_gray'"); return TEX_COMPILE_ERROR~; }
					pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "path":    path_id = arg.value;
						case "scale":   scale_id = arg.value;
						case "channel": chan_id = arg.value;
						case "mode":    mode_id = arg.value;
						case "layer":   layer_id = arg.value;
						default:
							self.fail_fmt(e, "Unknown image_gray() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
			}
			if (path_id == lang::NO_EXPR)
			{
				self.fail(e, "image_gray() requires a texture path argument");
				return TEX_COMPILE_ERROR~;
			}
			String raw_path = self.resolve_string_arg(path_id, "image_gray path")!;
			int chan = 0;
			if (chan_id != lang::NO_EXPR)
			{
				String cstr = self.resolve_string_arg(chan_id, "image_gray channel")!;
				chan = self.parse_image_channel(self.ast.expr(chan_id), cstr)!;
			}
			int imode = 0;
			if (mode_id != lang::NO_EXPR)
			{
				String mstr = self.resolve_string_arg(mode_id, "image_gray mode")!;
				imode = self.parse_image_mode(self.ast.expr(mode_id), mstr)!;
			}
			uint layer_idx = 0;
			if (layer_id != lang::NO_EXPR)
			{
				layer_idx = self.compile_const_layer_arg(layer_id, "image_gray()")!;
			}
			int img_idx = self.load_tex_image_cached(self.ast.expr(path_id), raw_path, layer_idx)!;
			if (imode == 1) self.prog.uses_uv_images = true;
			self.uses_ctx = true;
			if (scale_id != lang::NO_EXPR) { self.emit_scalar_node(scale_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 1.0f }); }
			self.emit({ .op = SAMPLE_IMAGE_GRAY, .target = img_idx, .aux = (imode << 3) | chan });
			return;
	}

	// User `def` macro call (both direct and piped).
	if (try m = self.find_macro(fn_name))
	{
		self.expand_macro_as_scalar(e, m, args, has_piped, piped_expr)!;
		return;
	}

	if (has_piped)
	{
		self.fail_fmt(e, "Unknown scalar pipe stage '%s'", fn_name);
		return TEX_COMPILE_ERROR~;
	}

	// Math & 3D noise builtins.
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
			self.cur_sstack--;
			self.emit({ .op = FN_POW });
		case "min":
			self.require_pos_args(e, args, 2, 2)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit_scalar_node(args[1].value)!;
			self.cur_sstack--;
			self.emit({ .op = FN_MIN });
		case "max":
			self.require_pos_args(e, args, 2, 2)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit_scalar_node(args[1].value)!;
			self.cur_sstack--;
			self.emit({ .op = FN_MAX });
		case "step":
			self.require_pos_args(e, args, 2, 2)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit_scalar_node(args[1].value)!;
			self.cur_sstack--;
			self.emit({ .op = FN_STEP });
		case "clamp":
			self.require_pos_args(e, args, 3, 3)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit_scalar_node(args[1].value)!;
			self.emit_scalar_node(args[2].value)!;
			self.cur_sstack -= 2;
			self.emit({ .op = FN_CLAMP });
		case "lerp":
		case "mix":
			self.require_pos_args(e, args, 3, 3)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit_scalar_node(args[1].value)!;
			self.emit_scalar_node(args[2].value)!;
			self.cur_sstack -= 2;
			self.emit({ .op = FN_LERP });
		case "smoothstep":
			self.require_pos_args(e, args, 3, 3)!;
			self.emit_scalar_node(args[0].value)!;
			self.emit_scalar_node(args[1].value)!;
			self.emit_scalar_node(args[2].value)!;
			self.cur_sstack -= 2;
			self.emit({ .op = FN_SMOOTHSTEP });
		case "perlin":
		case "fbm":
		case "ridged":
		case "warped":
		case "worley":
		case "worley_edge":
		case "brushed":
		case "scratches":
		case "fibers":
		case "drips":
		case "cell_id":
		case "fbm_aniso":
		case "hammered":
		case "micro_pitting":
		case "grunge":
		case "grunge_stains":
			self.emit_noise_call(e, args)!;
		default:
			self.fail_fmt(e, "Unknown texture scalar function '%s'", fn_name);
			return TEX_COMPILE_ERROR~;
	}
}

fn void? TexCompiler.emit_scalar_node(&self, lang::ExprId id)
{
	lang::Expr* e = self.ast.expr(id);
	switch (e.kind)
	{
		case NUMBER:
			self.push_sstack(e, 1)!;
			self.emit({ .op = PUSH_CONST, .imm = (float)e.num });

		case BOOL:
			self.push_sstack(e, 1)!;
			self.emit({ .op = PUSH_CONST, .imm = e.flag ? 1.0f : 0.0f });

		case IDENT:
			if (try sym = self.find_sym(e.name))
			{
				switch (sym.kind)
				{
					case SYM_SCALAR:
						if (sym.is_const)
						{
							self.push_sstack(e, 1)!;
							self.emit({ .op = PUSH_CONST, .imm = sym.const_scalar });
							return;
						}
						if (self.warp_depth > 0 && sym.has_spatial_pass)
						{
							sz sp_idx = (sz)sym.spatial_pass_idx;
							if (sp_idx < self.prog.spatial_passes.len()
								&& !self.prog.spatial_passes[sp_idx].fallback_expr.valid
								&& sym.def_ast != null
								&& sym.def_expr != lang::NO_EXPR
								&& self.reemit_depth < MAX_TEX_REEMIT_DEPTH)
							{
								lang::Program* prev_ast = self.ast;
								sz prev_floor = self.sym_floor;
								sz prev_limit = self.sym_limit;
								self.reemit_depth++;
								self.fallback_depth++;
								self.ast = sym.def_ast;
								self.sym_floor = sym.def_sym_floor;
								self.sym_limit = sym.def_sym_limit;
								defer
								{
									self.ast = prev_ast;
									self.sym_floor = prev_floor;
									self.sym_limit = prev_limit;
									self.fallback_depth--;
									self.reemit_depth--;
								}
								TexExprRef fb = self.compile_scalar(sym.def_expr)!;
								self.prog.spatial_passes.get_ref(sp_idx).fallback_expr = fb;
							}
							self.uses_ctx = true;
							self.push_sstack(e, 1)!;
							self.emit({ .op = READ_BUF, .target = (int)sym.spatial_pass_idx });
							return;
						}
						if (self.warp_depth > 0 && sym.def_ast != null && sym.def_expr != lang::NO_EXPR)
						{
							if (self.reemit_depth >= MAX_TEX_REEMIT_DEPTH)
							{
								self.fail(e, "Maximum expression re-emission depth exceeded");
								return TEX_COMPILE_ERROR~;
							}
							lang::Program* prev_ast = self.ast;
							sz prev_floor = self.sym_floor;
							sz prev_limit = self.sym_limit;
							self.reemit_depth++;
							self.ast = sym.def_ast;
							self.sym_floor = sym.def_sym_floor;
							self.sym_limit = sym.def_sym_limit;
							defer
							{
								self.ast = prev_ast;
								self.sym_floor = prev_floor;
								self.sym_limit = prev_limit;
								self.reemit_depth--;
							}
							self.emit_scalar_node(sym.def_expr)!;
							return;
						}
						self.uses_ctx = true;
						self.push_sstack(e, 1)!;
						self.emit({ .op = LOAD_SREG, .target = (int)sym.reg });
						return;

					case SYM_AST_REF:
						if (self.reemit_depth >= MAX_TEX_REEMIT_DEPTH)
						{
							self.fail(e, "Maximum expression re-emission depth exceeded");
							return TEX_COMPILE_ERROR~;
						}
						lang::Program* prev_ast = self.ast;
						sz prev_floor = self.sym_floor;
						sz prev_limit = self.sym_limit;
						self.reemit_depth++;
						self.ast = sym.def_ast;
						self.sym_floor = sym.def_sym_floor;
						self.sym_limit = sym.def_sym_limit;
						defer
						{
							self.ast = prev_ast;
							self.sym_floor = prev_floor;
							self.sym_limit = prev_limit;
							self.reemit_depth--;
						}
						self.emit_scalar_node(sym.def_expr)!;
						return;

					case SYM_COLOR:
						self.fail_fmt(e, "Color variable '%s' cannot be used in a scalar expression", e.name);
						return TEX_COMPILE_ERROR~;
					case SYM_PATTERN:
						self.fail_fmt(e, "Pattern variable '%s' requires a field (.height, .mask, .cell_id, .edge_dist, .tilt, .local_u, or .local_v)", e.name);
						return TEX_COMPILE_ERROR~;
					case SYM_MATERIAL:
						self.fail_fmt(e, "Material variable '%s' cannot be used in a scalar expression", e.name);
						return TEX_COMPILE_ERROR~;
					case SYM_STRING:
						self.fail_fmt(e, "String variable '%s' cannot be used in a scalar expression", e.name);
						return TEX_COMPILE_ERROR~;
				}
			}

			switch (e.name)
			{
				case "x":        self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_X });
				case "y":        self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_Y });
				case "z":        self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_Z });
				case "bx":       self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_BX });
				case "by":       self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_BY });
				case "bz":       self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_BZ });
				case "nx":       self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_NX });
				case "ny":       self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_NY });
				case "nz":       self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_NZ });
				case "bent_nx":  self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_BENT_NX });
				case "bent_ny":  self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_BENT_NY });
				case "bent_nz":  self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_BENT_NZ });
				case "ao":         self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_AO });
				case "contact_ao": self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_CONTACT_AO });
				case "thickness":
					self.uses_ctx = true;
					self.prog.uses_thickness = true;
					self.push_sstack(e, 1)!;
					self.emit({ .op = LOAD_THICKNESS });
				case "edge_wear":
				case "wear":     self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_EDGE_WEAR });
				case "cavity":   self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_CAVITY });
				case "curvature":
				case "curv":     self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_CURVATURE });
				case "u":        self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_U });
				case "v":        self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_V });
				case "time":     self.uses_ctx = true; self.push_sstack(e, 1)!; self.emit({ .op = LOAD_TIME });
				default:
					if (try b = self.find_binding(e.name))
					{
						if (b.is_color)
						{
							self.fail_fmt(e, "Color variable '%s' cannot be used in a scalar expression", e.name);
							return TEX_COMPILE_ERROR~;
						}
						if (b.is_string)
						{
							self.fail_fmt(e, "String variable '%s' cannot be used in a scalar expression", e.name);
							return TEX_COMPILE_ERROR~;
						}
						if (b.tuple_len > 0)
						{
							self.fail_fmt(e, "Tuple variable '%s' cannot be used in a scalar expression", e.name);
							return TEX_COMPILE_ERROR~;
						}
						self.push_sstack(e, 1)!;
						self.emit({ .op = PUSH_CONST, .imm = b.scalar });
						return;
					}
					if (e.name == "pi" || e.name == "PI")
					{
						self.push_sstack(e, 1)!;
						self.emit({ .op = PUSH_CONST, .imm = (float)math::PI });
						return;
					}
					self.fail_fmt(e, "Unknown texture variable '%s'", e.name);
					return TEX_COMPILE_ERROR~;
			}

		case FIELD:
			switch (e.field_op.field)
			{
				case "height":    self.emit_pattern_expr(e.field_op.target, -1, 0)!;
				case "mask":
				case "pores":     self.emit_pattern_expr(e.field_op.target, -1, 1)!;
				case "cell_id":
				case "tone":      self.emit_pattern_expr(e.field_op.target, -1, 2)!;
				case "edge_dist":
				case "splits":    self.emit_pattern_expr(e.field_op.target, -1, 3)!;
				case "tilt":      self.emit_pattern_expr(e.field_op.target, -1, 4)!;
				case "local_u":   self.emit_pattern_expr(e.field_op.target, -1, 5)!;
				case "local_v":   self.emit_pattern_expr(e.field_op.target, -1, 6)!;
				case "r":
				case "g":
				case "b":
				case "a":
				case "luma":
					int comp = e.field_op.field == "r" ? 0
						: (e.field_op.field == "g" ? 1
						: (e.field_op.field == "b" ? 2
						: (e.field_op.field == "a" ? 3 : 4)));
					self.emit_color_node(e.field_op.target)!;
					self.cur_cstack--;
					self.push_sstack(e, 1)!;
					self.emit({ .op = UNPACK_COLOR_COMP, .aux = comp });
				case "x":
				case "y":
				case "z":
				case "w":
					sz comp = e.field_op.field == "x" ? 0
						: (e.field_op.field == "y" ? 1
						: (e.field_op.field == "z" ? 2 : 3));
					self.emit_tuple_comp_scalar(e.field_op.target, comp, e)!;
				default:
					self.fail_fmt(e, "Unknown texture field '.%s'", e.field_op.field);
					return TEX_COMPILE_ERROR~;
			}

		case INDEX:
			TexExprRef ir = self.compile_scalar(e.index_op.index)!;
			if (!ir.is_const || !math::is_finite(ir.const_val) || ir.const_val < 0.0f)
			{
				self.fail(e, "Tuple index must be a non-negative constant integer");
				return TEX_COMPILE_ERROR~;
			}
			float rounded = math::floor(ir.const_val + 0.5f);
			if (math::abs(ir.const_val - rounded) > 1e-4f || rounded > 3.0f)
			{
				self.fail(e, "Tuple index must be a constant integer in 0..3");
				return TEX_COMPILE_ERROR~;
			}
			self.emit_tuple_comp_scalar(e.index_op.target, (sz)rounded, e)!;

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
				if (e.binary.op == BIT_AND)
			{
				self.fail(e, "Operator '&' is not supported in material shaders (use '&&' or min/max)");
				return TEX_COMPILE_ERROR~;
			}
			self.emit_scalar_node(e.binary.left)!;
				self.cur_sstack--;
				sz j_false = self.emit({ .op = JUMP_IF_FALSE });
				sz saved = self.cur_sstack;
				self.emit_scalar_node(e.binary.right)!;
				self.emit({ .op = BOOLIFY });
				sz j_end = self.emit({ .op = JUMP });
				(*self.cur_buf)[j_false].target = (int)self.cur_buf.len();
				self.cur_sstack = saved;
				self.push_sstack(e, 1)!;
				self.emit({ .op = PUSH_CONST, .imm = 0.0f });
				(*self.cur_buf)[j_end].target = (int)self.cur_buf.len();
				return;
			}
			if (e.binary.op == OR)
			{
				if (e.binary.op == BIT_AND)
			{
				self.fail(e, "Operator '&' is not supported in material shaders (use '&&' or min/max)");
				return TEX_COMPILE_ERROR~;
			}
			self.emit_scalar_node(e.binary.left)!;
				self.cur_sstack--;
				sz j_true = self.emit({ .op = JUMP_IF_TRUE });
				sz saved = self.cur_sstack;
				self.emit_scalar_node(e.binary.right)!;
				self.emit({ .op = BOOLIFY });
				sz j_end = self.emit({ .op = JUMP });
				(*self.cur_buf)[j_true].target = (int)self.cur_buf.len();
				self.cur_sstack = saved;
				self.push_sstack(e, 1)!;
				self.emit({ .op = PUSH_CONST, .imm = 1.0f });
				(*self.cur_buf)[j_end].target = (int)self.cur_buf.len();
				return;
			}
			if (e.binary.op == BIT_AND)
			{
				self.fail(e, "Operator '&' is not supported in material shaders (use '&&' or min/max)");
				return TEX_COMPILE_ERROR~;
			}
			self.emit_scalar_node(e.binary.left)!;
			self.emit_scalar_node(e.binary.right)!;
			self.cur_sstack--;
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
				case BIT_AND:
				case AND:
				case OR:
					unreachable();
			}

		case TERNARY:
			self.emit_scalar_node(e.ternary.cond)!;
			self.cur_sstack--;
			sz j_else = self.emit({ .op = JUMP_IF_FALSE });
			sz saved = self.cur_sstack;
			self.emit_scalar_node(e.ternary.then_expr)!;
			sz j_end = self.emit({ .op = JUMP });
			(*self.cur_buf)[j_else].target = (int)self.cur_buf.len();
			self.cur_sstack = saved;
			self.emit_scalar_node(e.ternary.else_expr)!;
			(*self.cur_buf)[j_end].target = (int)self.cur_buf.len();

		case CALL:
			self.emit_scalar_call_or_pipe(e, false, lang::NO_EXPR)!;

		case PIPE:
			lang::Expr* rhs = self.ast.expr(e.pipe.right);
			if (rhs.kind != CALL)
			{
				self.fail(rhs, "Pipe stage must be a function call");
				return TEX_COMPILE_ERROR~;
			}
			self.emit_scalar_call_or_pipe(rhs, true, e.pipe.left)!;

		case BLOCK:
			sz saved_syms = self.syms.len();
			sz saved_limit = self.sym_limit;
			defer
			{
				while (self.syms.len() > saved_syms) (void)self.syms.pop();
				self.sym_limit = saved_limit;
			}
			self.compile_block_stmts(e)!;
			self.emit_scalar_node(e.block.result)!;

		default:
			self.fail(e, "Unsupported expression inside scalar texture argument");
			return TEX_COMPILE_ERROR~;
	}
}

// --- Color expression compiler ---

fn void? TexCompiler.emit_color_call_or_pipe(
	&self,
	lang::Expr* e,
	bool has_piped,
	lang::ExprId piped_expr)
{
	lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
	String fn_name = e.call.callee;

	switch (fn_name)
	{
		case "rgb":
		case "rgba":
			if (has_piped) { self.fail_fmt(e, "'%s' cannot receive a piped input", fn_name); return TEX_COMPILE_ERROR~; }
			bool is_rgba = fn_name == "rgba";
			lang::ExprId[4] slots = { lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR };
			sz pos = 0;
			foreach (arg : args)
			{
				sz idx;
				if (arg.name.len == 0)
				{
					sz max_n = is_rgba ? 4 : 3;
					if (pos >= max_n) { self.fail_fmt(e, "Too many arguments to '%s'", fn_name); return TEX_COMPILE_ERROR~; }
					idx = pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "r": idx = 0;
						case "g": idx = 1;
						case "b": idx = 2;
						case "a":
							if (!is_rgba) { self.fail(e, "Unknown rgb() argument 'a' (use rgba)"); return TEX_COMPILE_ERROR~; }
							idx = 3;
						default:
							self.fail_fmt(e, "Unknown color constructor argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
				slots[idx] = arg.value;
			}
			if (slots[0] == lang::NO_EXPR || slots[1] == lang::NO_EXPR || slots[2] == lang::NO_EXPR)
			{
				self.fail_fmt(e, "'%s' requires r, g, b components", fn_name);
				return TEX_COMPILE_ERROR~;
			}
			self.emit_scalar_node(slots[0])!;
			self.emit_scalar_node(slots[1])!;
			self.emit_scalar_node(slots[2])!;
			if (is_rgba)
			{
				if (slots[3] != lang::NO_EXPR) { self.emit_scalar_node(slots[3])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 1.0f }); }
				self.cur_sstack -= 4;
				self.push_cstack(e, 1)!;
				self.cur_color_has_alpha = true;
				self.emit({ .op = PACK_RGBA });
			}
			else
			{
				self.cur_sstack -= 3;
				self.push_cstack(e, 1)!;
				self.emit({ .op = PACK_RGB });
			}
			return;

		case "gradient":
			lang::ExprId t_id = has_piped ? piped_expr : lang::NO_EXPR;
			lang::ExprId stops_id = lang::NO_EXPR;
			sz pos = has_piped ? 1 : 0;
			foreach (arg : args)
			{
				if (arg.name.len == 0)
				{
					if (pos == 0) { t_id = arg.value; }
					else if (pos == 1) { stops_id = arg.value; }
					else { self.fail(e, "Too many arguments to 'gradient'"); return TEX_COMPILE_ERROR~; }
					pos++;
				}
				else if (arg.name == "t" || arg.name == "x" || arg.name == "input") { t_id = arg.value; }
				else if (arg.name == "stops") { stops_id = arg.value; }
				else
				{
					self.fail_fmt(e, "Unknown gradient() argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
				}
			}
			if (t_id == lang::NO_EXPR || stops_id == lang::NO_EXPR)
			{
				self.fail(e, "gradient() requires an input scalar and stops list");
				return TEX_COMPILE_ERROR~;
			}
			int g_start;
			int g_len;
			bool g_alpha;
			self.compile_gradient_stops(stops_id, &g_start, &g_len, &g_alpha)!;
			self.emit_scalar_node(t_id)!;
			self.cur_sstack--;
			self.push_cstack(e, 1)!;
			if (g_alpha) self.cur_color_has_alpha = true;
			self.emit({ .op = GRADIENT_MAP, .target = g_start, .aux = g_len });
			return;

		case "hsl":
			lang::ExprId col_id = has_piped ? piped_expr : lang::NO_EXPR;
			lang::ExprId[3] h_slots = { lang::NO_EXPR, lang::NO_EXPR, lang::NO_EXPR };
			sz pos = has_piped ? 1 : 0;
			foreach (arg : args)
			{
				if (arg.name.len == 0)
				{
					if (pos == 0) { col_id = arg.value; }
					else if (pos <= 3) { h_slots[pos - 1] = arg.value; }
					else { self.fail(e, "Too many arguments to 'hsl'"); return TEX_COMPILE_ERROR~; }
					pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "color":
						case "col":        col_id = arg.value;
						case "hue":
						case "h":          h_slots[0] = arg.value;
						case "sat":
						case "saturation":
						case "s":          h_slots[1] = arg.value;
						case "light":
						case "lightness":
						case "l":          h_slots[2] = arg.value;
						default:
							self.fail_fmt(e, "Unknown hsl() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
			}
			if (col_id == lang::NO_EXPR) { self.fail(e, "hsl() requires an input color"); return TEX_COMPILE_ERROR~; }
			self.emit_color_node(col_id)!;
			for (sz i = 0; i < 3; i++)
			{
				if (h_slots[i] != lang::NO_EXPR) { self.emit_scalar_node(h_slots[i])!; }
				else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.0f }); }
			}
			self.cur_sstack -= 3;
			self.emit({ .op = APPLY_HSL });
			return;

		case "tint":
			lang::ExprId base_id = has_piped ? piped_expr : lang::NO_EXPR;
			lang::ExprId col_id = lang::NO_EXPR;
			lang::ExprId amt_id = lang::NO_EXPR;
			sz pos = has_piped ? 1 : 0;
			foreach (arg : args)
			{
				if (arg.name.len == 0)
				{
					if (pos == 0) { base_id = arg.value; }
					else if (pos == 1) { col_id = arg.value; }
					else if (pos == 2) { amt_id = arg.value; }
					else { self.fail(e, "Too many arguments to 'tint'"); return TEX_COMPILE_ERROR~; }
					pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "base":    base_id = arg.value;
						case "color":
						case "col":     col_id = arg.value;
						case "amount":
						case "opacity":
						case "t":       amt_id = arg.value;
						default:
							self.fail_fmt(e, "Unknown tint() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
			}
			if (base_id == lang::NO_EXPR || col_id == lang::NO_EXPR)
			{
				self.fail(e, "tint() requires base color and tint color arguments");
				return TEX_COMPILE_ERROR~;
			}
			self.emit_color_node(base_id)!;
			self.emit_color_node(col_id)!;
			if (amt_id != lang::NO_EXPR) { self.emit_scalar_node(amt_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 0.5f }); }
			self.cur_sstack--;
			self.cur_cstack--;
			self.emit({ .op = LERP_COLOR });
			return;

		case "blend":
			lang::ExprId a_id = has_piped ? piped_expr : lang::NO_EXPR;
			lang::ExprId mode_id = lang::NO_EXPR;
			lang::ExprId b_id = lang::NO_EXPR;
			lang::ExprId op_id = lang::NO_EXPR;
			sz pos = has_piped ? 1 : 0;
			foreach (arg : args)
			{
				if (arg.name.len == 0)
				{
					if (pos == 0) { a_id = arg.value; }
					else if (pos == 1) { mode_id = arg.value; }
					else if (pos == 2) { b_id = arg.value; }
					else if (pos == 3) { op_id = arg.value; }
					else { self.fail(e, "Too many arguments to 'blend'"); return TEX_COMPILE_ERROR~; }
					pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "a":
						case "base":    a_id = arg.value;
						case "mode":    mode_id = arg.value;
						case "b":
						case "other":
						case "top":     b_id = arg.value;
						case "opacity": op_id = arg.value;
						default:
							self.fail_fmt(e, "Unknown blend() argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
			}
			if (a_id == lang::NO_EXPR || mode_id == lang::NO_EXPR || b_id == lang::NO_EXPR)
			{
				self.fail(e, "blend() requires base, mode, and top color arguments");
				return TEX_COMPILE_ERROR~;
			}
			String mstr = self.resolve_string_arg(mode_id, "blend mode")!;
			TexBlendMode mode = self.parse_blend_mode(self.ast.expr(mode_id), mstr)!;
			self.emit_color_node(a_id)!;
			self.emit_color_node(b_id)!;
			if (op_id != lang::NO_EXPR) { self.emit_scalar_node(op_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 1.0f }); }
			self.cur_sstack--;
			self.cur_cstack--;
			self.emit({ .op = BLEND_COLOR, .target = (int)mode.ordinal });
			return;

		case "lerp":
		case "mix":
			if (has_piped) { self.fail_fmt(e, "'%s' cannot receive a piped input", fn_name); return TEX_COMPILE_ERROR~; }
			self.require_pos_args(e, args, 3, 3)!;
			self.emit_color_node(args[0].value)!;
			self.emit_color_node(args[1].value)!;
			self.emit_scalar_node(args[2].value)!;
			self.cur_sstack--;
			self.cur_cstack--;
			self.emit({ .op = LERP_COLOR });
			return;

		case "warp":
		case "dir_warp":
		case "slope_blur":
			self.emit_warp_call(e, args, has_piped, piped_expr, is_color: true)!;
			return;

		case "cell_uv":
			self.emit_cell_uv_call(e, args, has_piped, piped_expr, is_color: true)!;
			return;

		case "decal_proj":
			self.emit_decal_proj_call(e, args, has_piped, piped_expr, is_color: true)!;
			return;

		case "metal_f0":
			if (has_piped)
			{
				self.fail(e, "'metal_f0' cannot receive a piped input");
				return TEX_COMPILE_ERROR~;
			}
			lang::ExprId name_id = lang::NO_EXPR;
			foreach (i, arg : args)
			{
				if ((arg.name.len == 0 && i == 0) || arg.name == "name")
				{
					if (name_id != lang::NO_EXPR)
					{
						self.fail(e, "metal_f0() received duplicate name argument");
						return TEX_COMPILE_ERROR~;
					}
					name_id = arg.value;
					continue;
				}
				if (arg.name.len == 0)
				{
					self.fail(e, "metal_f0() expects a single metal name argument");
					return TEX_COMPILE_ERROR~;
				}
				self.fail_fmt(e, "Unknown metal_f0() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
			}
			if (name_id == lang::NO_EXPR)
			{
				self.fail(e, "metal_f0() requires a metal name (e.g. \"gold\", \"copper\", \"brass\")");
				return TEX_COMPILE_ERROR~;
			}
			String mname = self.resolve_string_arg(name_id, "metal_f0() name")!;
			Vec4f? col = metal_f0_color(mname);
			if (catch col)
			{
				self.fail_fmt(
					self.ast.expr(name_id),
					"Unknown metal_f0() name '%s' (expected gold, copper, brass, bronze, silver, aluminum, chrome, steel, iron, or titanium)",
					mname);
				return TEX_COMPILE_ERROR~;
			}
			int cidx = (int)self.prog.const_colors.len();
			self.prog.const_colors.push(col);
			self.push_cstack(e, 1)!;
			self.emit({ .op = PUSH_COLOR, .target = cidx });
			return;

		case "image_color":
		case "image_normal":
			bool is_norm_fn = (fn_name == "image_normal");
			if (has_piped)
			{
				self.fail_fmt(e, "%s() cannot receive a piped input", fn_name);
				return TEX_COMPILE_ERROR~;
			}
			lang::ExprId path_id = lang::NO_EXPR;
			lang::ExprId scale_id = lang::NO_EXPR;
			lang::ExprId mode_id = lang::NO_EXPR;
			lang::ExprId layer_id = lang::NO_EXPR;
			bool flip_y = false;
			sz pos = 0;
			foreach (arg : args)
			{
				if (arg.name.len == 0)
				{
					if (pos == 0) { path_id = arg.value; }
					else if (pos == 1) { scale_id = arg.value; }
					else if (pos == 2) { mode_id = arg.value; }
					else if (pos == 3) { layer_id = arg.value; }
					else { self.fail_fmt(e, "Too many arguments to '%s'", fn_name); return TEX_COMPILE_ERROR~; }
					pos++;
				}
				else
				{
					switch (arg.name)
					{
						case "path":   path_id = arg.value;
						case "scale":  scale_id = arg.value;
						case "mode":   mode_id = arg.value;
						case "layer":  layer_id = arg.value;
						case "flip_y":
							if (!is_norm_fn)
							{
								self.fail(e, "Unknown image_color() argument 'flip_y'");
								return TEX_COMPILE_ERROR~;
							}
							flip_y = self.compile_const_bool_arg(arg.value, "image_normal(flip_y=...)")!;
						default:
							self.fail_fmt(e, "Unknown image argument '%s'", arg.name);
							return TEX_COMPILE_ERROR~;
					}
				}
			}
			if (path_id == lang::NO_EXPR)
			{
				self.fail_fmt(e, "%s() requires a texture path argument", fn_name);
				return TEX_COMPILE_ERROR~;
			}
			String raw_path = self.resolve_string_arg(path_id, is_norm_fn ? "image_normal path" : "image_color path")!;
			int imode = is_norm_fn ? 1 : 0;
			if (mode_id != lang::NO_EXPR)
			{
				String mstr = self.resolve_string_arg(mode_id, is_norm_fn ? "image_normal mode" : "image_color mode")!;
				imode = self.parse_image_mode(self.ast.expr(mode_id), mstr)!;
			}
			uint layer_idx = 0;
			if (layer_id != lang::NO_EXPR)
			{
				layer_idx = self.compile_const_layer_arg(layer_id, is_norm_fn ? "image_normal()" : "image_color()")!;
			}
			int img_idx = self.load_tex_image_cached(self.ast.expr(path_id), raw_path, layer_idx)!;
			if (imode == 1) self.prog.uses_uv_images = true;
			self.uses_ctx = true;
			if (!is_norm_fn) self.cur_color_has_alpha = true;
			if (scale_id != lang::NO_EXPR) { self.emit_scalar_node(scale_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 1.0f }); }
			self.cur_sstack--;
			self.push_cstack(e, 1)!;
			self.emit({ .op = SAMPLE_IMAGE_COLOR, .target = img_idx, .aux = imode | (flip_y ? 2 : 0) });
			return;
	}

	if (try m = self.find_macro(fn_name))
	{
		self.expand_macro_as_color(e, m, args, has_piped, piped_expr)!;
		return;
	}

	self.fail_fmt(e, "Unknown texture color function '%s'", fn_name);
	return TEX_COMPILE_ERROR~;
}

fn void? TexCompiler.emit_color_node(&self, lang::ExprId id)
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
			int cidx = (int)self.prog.const_colors.len();
			self.prog.const_colors.push(parsed);
			if (e.text.len == 9) self.cur_color_has_alpha = true;
			self.push_cstack(e, 1)!;
			self.emit({ .op = PUSH_COLOR, .target = cidx });

		case TUPLE:
			lang::ExprId[] elems = self.ast.expr_arg_slice(e.elems.elem_start, e.elems.elem_count);
			if (elems.len != 3 && elems.len != 4)
			{
				self.fail(e, "Color tuple must have 3 (r, g, b) or 4 (r, g, b, a) components");
				return TEX_COMPILE_ERROR~;
			}
			self.emit_scalar_node(elems[0])!;
			self.emit_scalar_node(elems[1])!;
			self.emit_scalar_node(elems[2])!;
			if (elems.len == 4)
			{
				self.emit_scalar_node(elems[3])!;
				self.cur_sstack -= 4;
				self.push_cstack(e, 1)!;
				self.cur_color_has_alpha = true;
				self.emit({ .op = PACK_RGBA });
			}
			else
			{
				self.cur_sstack -= 3;
				self.push_cstack(e, 1)!;
				self.emit({ .op = PACK_RGB });
			}

		case IDENT:
			if (try sym = self.find_sym(e.name))
			{
				switch (sym.kind)
				{
					case SYM_COLOR:
						if (sym.has_alpha) self.cur_color_has_alpha = true;
						if (sym.is_const)
						{
							int cidx = (int)self.prog.const_colors.len();
							self.prog.const_colors.push(sym.const_color);
							self.push_cstack(e, 1)!;
							self.emit({ .op = PUSH_COLOR, .target = cidx });
							return;
						}
						if (self.warp_depth > 0 && sym.has_spatial_pass)
						{
							sz sp_idx = (sz)sym.spatial_pass_idx;
							if (sp_idx < self.prog.spatial_passes.len()
								&& !self.prog.spatial_passes[sp_idx].fallback_expr.valid
								&& sym.def_ast != null
								&& sym.def_expr != lang::NO_EXPR
								&& self.reemit_depth < MAX_TEX_REEMIT_DEPTH)
							{
								lang::Program* prev_ast = self.ast;
								sz prev_floor = self.sym_floor;
								sz prev_limit = self.sym_limit;
								self.reemit_depth++;
								self.fallback_depth++;
								self.ast = sym.def_ast;
								self.sym_floor = sym.def_sym_floor;
								self.sym_limit = sym.def_sym_limit;
								defer
								{
									self.ast = prev_ast;
									self.sym_floor = prev_floor;
									self.sym_limit = prev_limit;
									self.fallback_depth--;
									self.reemit_depth--;
								}
								TexExprRef fb = self.compile_scalar(sym.def_expr)!;
								self.prog.spatial_passes.get_ref(sp_idx).fallback_expr = fb;
							}
							self.uses_ctx = true;
							self.push_sstack(e, 1)!;
							self.emit({ .op = READ_BUF, .target = (int)sym.spatial_pass_idx });
							return;
						}
						if (self.warp_depth > 0 && sym.def_ast != null && sym.def_expr != lang::NO_EXPR)
						{
							if (self.reemit_depth >= MAX_TEX_REEMIT_DEPTH)
							{
								self.fail(e, "Maximum expression re-emission depth exceeded");
								return TEX_COMPILE_ERROR~;
							}
							lang::Program* prev_ast = self.ast;
							sz prev_floor = self.sym_floor;
							sz prev_limit = self.sym_limit;
							self.reemit_depth++;
							self.ast = sym.def_ast;
							self.sym_floor = sym.def_sym_floor;
							self.sym_limit = sym.def_sym_limit;
							defer
							{
								self.ast = prev_ast;
								self.sym_floor = prev_floor;
								self.sym_limit = prev_limit;
								self.reemit_depth--;
							}
							self.emit_color_node(sym.def_expr)!;
							return;
						}
						self.uses_ctx = true;
						self.push_cstack(e, 1)!;
						self.emit({ .op = LOAD_CREG, .target = (int)sym.reg });
						return;

					case SYM_STRING:
						Vec4f? parsed = kmath::parse_hex_color(sym.str_val);
						if (catch parsed)
						{
							self.fail_fmt(e, "Invalid hex color '%s'", sym.str_val);
							return TEX_COMPILE_ERROR~;
						}
						int cidx = (int)self.prog.const_colors.len();
						self.prog.const_colors.push(parsed);
						if (sym.str_val.len == 9) self.cur_color_has_alpha = true;
						self.push_cstack(e, 1)!;
						self.emit({ .op = PUSH_COLOR, .target = cidx });
						return;

					case SYM_AST_REF:
						if (self.reemit_depth >= MAX_TEX_REEMIT_DEPTH)
						{
							self.fail(e, "Maximum expression re-emission depth exceeded");
							return TEX_COMPILE_ERROR~;
						}
						lang::Program* prev_ast = self.ast;
						sz prev_floor = self.sym_floor;
						sz prev_limit = self.sym_limit;
						self.reemit_depth++;
						self.ast = sym.def_ast;
						self.sym_floor = sym.def_sym_floor;
						self.sym_limit = sym.def_sym_limit;
						defer
						{
							self.ast = prev_ast;
							self.sym_floor = prev_floor;
							self.sym_limit = prev_limit;
							self.reemit_depth--;
						}
						self.emit_color_node(sym.def_expr)!;
						return;

					case SYM_SCALAR:
						self.fail_fmt(e, "Scalar variable '%s' cannot be used as a color", e.name);
						return TEX_COMPILE_ERROR~;
					case SYM_PATTERN:
						self.fail_fmt(e, "Pattern variable '%s' cannot be used as a color", e.name);
						return TEX_COMPILE_ERROR~;
					case SYM_MATERIAL:
						self.fail_fmt(e, "Material variable '%s' cannot be used as a color", e.name);
						return TEX_COMPILE_ERROR~;
				}
			}
			if (try b = self.find_binding(e.name))
			{
				if (!b.is_color)
				{
					self.fail_fmt(e, b.is_string ? "String variable '%s' cannot be used as a color" : "Scalar variable '%s' cannot be used as a color", e.name);
					return TEX_COMPILE_ERROR~;
				}
				int cidx = (int)self.prog.const_colors.len();
				self.prog.const_colors.push(b.color);
				if (b.color.w < 0.9999f) self.cur_color_has_alpha = true;
				self.push_cstack(e, 1)!;
				self.emit({ .op = PUSH_COLOR, .target = cidx });
				return;
			}
			self.fail_fmt(e, "Unknown color variable '%s'", e.name);
			return TEX_COMPILE_ERROR~;

		case TERNARY:
			self.emit_scalar_node(e.ternary.cond)!;
			self.cur_sstack--;
			sz j_else = self.emit({ .op = JUMP_IF_FALSE });
			sz saved_c = self.cur_cstack;
			self.emit_color_node(e.ternary.then_expr)!;
			sz j_end = self.emit({ .op = JUMP });
			(*self.cur_buf)[j_else].target = (int)self.cur_buf.len();
			self.cur_cstack = saved_c;
			self.emit_color_node(e.ternary.else_expr)!;
			(*self.cur_buf)[j_end].target = (int)self.cur_buf.len();

		case CALL:
			self.emit_color_call_or_pipe(e, false, lang::NO_EXPR)!;

		case PIPE:
			lang::Expr* rhs = self.ast.expr(e.pipe.right);
			if (rhs.kind != CALL)
			{
				self.fail(rhs, "Pipe stage must be a function call");
				return TEX_COMPILE_ERROR~;
			}
			self.emit_color_call_or_pipe(rhs, true, e.pipe.left)!;

		case BLOCK:
			sz saved_syms = self.syms.len();
			sz saved_limit = self.sym_limit;
			defer
			{
				while (self.syms.len() > saved_syms) (void)self.syms.pop();
				self.sym_limit = saved_limit;
			}
			self.compile_block_stmts(e)!;
			self.emit_color_node(e.block.result)!;

		default:
			self.fail(e, "Expected hex string, (r, g, b[, a]) tuple, gradient, color filter, or bound color variable");
			return TEX_COMPILE_ERROR~;
	}
}

// --- Local assignment & block statement compilation ---

fn void? TexCompiler.bind_local_assign(&self, String name, lang::ExprId val_id)
{
	lang::Expr* ve = self.ast.expr(val_id);
	sz def_floor = self.sym_floor;
	sz def_limit = self.sym_limit;

	// Inside a 3D warp/slope-blur re-emission, bind locals lazily so we never mutate shared registers.
	if (self.warp_depth > 0)
	{
		self.syms.push({
			.name = name,
			.kind = SYM_AST_REF,
			.def_ast = self.ast,
			.def_expr = val_id,
			.def_sym_floor = def_floor,
			.def_sym_limit = def_limit,
		});
		self.sym_limit = self.syms.len();
		return;
	}

	TexExprType ty = self.infer_expr_type(val_id);
	switch (ty)
	{
		case TY_STRING:
			String s = self.resolve_string_arg(val_id, name)!;
			self.syms.push({
				.name = name,
				.kind = SYM_STRING,
				.str_val = s,
				.def_ast = self.ast,
				.def_expr = val_id,
				.def_sym_floor = def_floor,
				.def_sym_limit = def_limit,
			});

		case TY_OTHER:
			self.syms.push({
				.name = name,
				.kind = SYM_AST_REF,
				.def_ast = self.ast,
				.def_expr = val_id,
				.def_sym_floor = def_floor,
				.def_sym_limit = def_limit,
			});

		case TY_PATTERN:
			uint reg = self.alloc_preg(ve)!;
			List {TexExprOp} local_ops;
			local_ops.init(self.prog.allocator);
			defer local_ops.free();

			List {TexExprOp}* prev_buf = self.cur_buf;
			bool prev_ctx = self.uses_ctx;
			sz prev_ss = self.cur_sstack;
			sz prev_cs = self.cur_cstack;
			self.cur_buf = &local_ops;
			self.uses_ctx = false;
			self.cur_sstack = 0;
			self.cur_cstack = 0;
			defer
			{
				self.cur_buf = prev_buf;
				self.uses_ctx = prev_ctx;
				self.cur_sstack = prev_ss;
				self.cur_cstack = prev_cs;
			}
			self.emit_pattern_expr(val_id, (int)reg, 0)!;
			TexExprRef ref = self.commit_code_slice(&local_ops);
			self.prog.setup_ops.push(ref);
			self.prog.is_procedural = true;

			self.syms.push({
				.name = name,
				.kind = SYM_PATTERN,
				.reg = reg,
				.def_ast = self.ast,
				.def_expr = val_id,
				.def_sym_floor = def_floor,
				.def_sym_limit = def_limit,
			});

		case TY_MATERIAL:
			uint mreg = self.alloc_mreg(ve)!;
			self.compile_material_into(val_id, mreg)!;
			self.syms.push({
				.name = name,
				.kind = SYM_MATERIAL,
				.reg = mreg,
				.owns_mreg = true,
				.def_ast = self.ast,
				.def_expr = val_id,
				.def_sym_floor = def_floor,
				.def_sym_limit = def_limit,
			});

		case TY_COLOR:
			TexColorVal cv = self.compile_color(val_id)!;
			if (!cv.is_dynamic)
			{
				self.syms.push({
					.name = name,
					.kind = SYM_COLOR,
					.is_const = true,
					.has_alpha = cv.has_alpha,
					.const_color = cv.const_color,
					.def_ast = self.ast,
					.def_expr = val_id,
					.def_sym_floor = def_floor,
					.def_sym_limit = def_limit,
				});
			}
			else
			{
				uint reg = self.alloc_creg(ve)!;
				// Append STORE_CREG to the committed color slice as a setup op.
				sz start = (sz)cv.expr.start;
				self.prog.code.push({ .op = STORE_CREG, .target = (int)reg });
				self.prog.setup_ops.push({
					.valid = true,
					.is_const = false,
					.start = (uint)start,
					.len = cv.expr.len + 1,
				});
				self.syms.push({
					.name = name,
					.kind = SYM_COLOR,
					.reg = reg,
					.has_alpha = cv.has_alpha,
					.def_ast = self.ast,
					.def_expr = val_id,
					.def_sym_floor = def_floor,
					.def_sym_limit = def_limit,
				});
			}

		case TY_SCALAR:
			TexExprRef sr = self.compile_scalar(val_id)!;
			if (sr.is_const)
			{
				self.syms.push({
					.name = name,
					.kind = SYM_SCALAR,
					.is_const = true,
					.const_scalar = sr.const_val,
					.def_ast = self.ast,
					.def_expr = val_id,
					.def_sym_floor = def_floor,
					.def_sym_limit = def_limit,
				});
			}
			else
			{
				uint reg = self.alloc_sreg(ve)!;
				sz start = (sz)sr.start;
				bool has_sp = false;
				uint sp_idx = 0;
				if (sr.len == 1 && self.prog.code[start].op == READ_BUF && self.prog.code[start].target >= 0)
				{
					has_sp = true;
					sp_idx = (uint)self.prog.code[start].target;
				}
				else if (ve.kind == IDENT)
				{
					if (try existing = self.find_sym(ve.name))
					{
						if (existing.kind == SYM_SCALAR && existing.has_spatial_pass)
						{
							has_sp = true;
							sp_idx = existing.spatial_pass_idx;
						}
					}
				}
				self.prog.code.push({ .op = STORE_SREG, .target = (int)reg });
				self.prog.setup_ops.push({
					.valid = true,
					.is_const = false,
					.start = (uint)start,
					.len = sr.len + 1,
				});
				self.syms.push({
					.name = name,
					.kind = SYM_SCALAR,
					.reg = reg,
					.has_spatial_pass = has_sp,
					.spatial_pass_idx = sp_idx,
					.def_ast = self.ast,
					.def_expr = val_id,
					.def_sym_floor = def_floor,
					.def_sym_limit = def_limit,
				});
			}
	}
	self.sym_limit = self.syms.len();
}

fn void? TexCompiler.compile_block_stmts(&self, lang::Expr* block_expr)
{
	lang::StmtId[] stmts = self.ast.block_stmt_slice(block_expr.block.stmt_start, block_expr.block.stmt_count);
	foreach (sid : stmts)
	{
		lang::Stmt st = *self.ast.stmt(sid);
		if (st.kind != ASSIGN)
		{
			self.fail_at(st.line, st.col, "Statements before the final result in a material block must be assignments");
			return TEX_COMPILE_ERROR~;
		}
		self.bind_local_assign(st.assign.name, st.assign.value)!;
	}
}

fn void TexCompiler.pop_block_syms(&self, sz saved_syms_len, sz saved_limit)
{
	while (self.syms.len() > saved_syms_len)
	{
		TexSym popped = self.syms.pop()!!;
		if (popped.kind == SYM_MATERIAL && popped.owns_mreg)
		{
			self.free_mreg(popped.reg);
		}
	}
	self.sym_limit = saved_limit;
}

// --- User `def` macro expansion ---

struct MacroFrame @local
{
	lang::Program* prev_ast;
	sz prev_floor;
	sz prev_limit;
	sz prev_syms_len;
	List {uint} temp_mregs;
}

fn void TexCompiler.leave_macro_frame(&self, MacroFrame* frame)
{
	self.pop_block_syms(frame.prev_syms_len, frame.prev_limit);
	foreach (mr : frame.temp_mregs) self.free_mreg(mr);
	frame.temp_mregs.free();
	self.ast = frame.prev_ast;
	self.sym_floor = frame.prev_floor;
	self.sym_limit = frame.prev_limit;
	self.macro_depth--;
}

fn MacroFrame? TexCompiler.enter_macro_frame(
	&self,
	lang::Expr* call_expr,
	TexMacroBinding* m,
	lang::CallArg[] args,
	bool has_piped_expr,
	lang::ExprId piped_expr,
	bool has_piped_mreg,
	uint piped_mreg)
{
	if (self.macro_depth >= MAX_TEX_MACRO_DEPTH)
	{
		self.fail(call_expr, "Maximum macro expansion depth (16) exceeded (possible recursion)");
		return TEX_COMPILE_ERROR~;
	}

	lang::ParamDef[] params = m.ast.param_slice(m.param_start, m.param_count);

	List {lang::ExprId} bound_exprs;
	bound_exprs.init(self.prog.allocator, params.len);
	defer bound_exprs.free();
	List {bool} bound_set;
	bound_set.init(self.prog.allocator, params.len);
	defer bound_set.free();
	for (sz i = 0; i < params.len; i++)
	{
		bound_exprs.push(lang::NO_EXPR);
		bound_set.push(false);
	}

	sz pos_idx = 0;
	if (has_piped_expr || has_piped_mreg)
	{
		if (params.len == 0)
		{
			self.fail_fmt(call_expr, "Macro '%s' takes no parameters and cannot receive a piped value", m.name);
			return TEX_COMPILE_ERROR~;
		}
		if (has_piped_expr) bound_exprs[0] = piped_expr;
		bound_set[0] = true;
		pos_idx = 1;
	}

	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (pos_idx >= params.len)
			{
				self.fail_fmt(call_expr, "Too many positional arguments to macro '%s'", m.name);
				return TEX_COMPILE_ERROR~;
			}
			bound_exprs[pos_idx] = arg.value;
			bound_set[pos_idx] = true;
			pos_idx++;
		}
		else
		{
			bool found = false;
			foreach (pi, p : params)
			{
				if (p.name == arg.name)
				{
					if (bound_set[pi])
					{
						self.fail_fmt(call_expr, "Duplicate argument '%s' in macro call", arg.name);
						return TEX_COMPILE_ERROR~;
					}
					bound_exprs[pi] = arg.value;
					bound_set[pi] = true;
					found = true;
					break;
				}
			}
			if (!found)
			{
				self.fail_fmt(call_expr, "Unknown keyword argument '%s' in macro call", arg.name);
				return TEX_COMPILE_ERROR~;
			}
		}
	}

	// Evaluate caller-supplied argument bindings in the caller's lexical scope first.
	List {TexSym} param_syms;
	param_syms.init(self.prog.allocator, params.len);
	defer param_syms.free();

	MacroFrame frame = {
		.prev_ast = self.ast,
		.prev_floor = self.sym_floor,
		.prev_limit = self.sym_limit,
		.prev_syms_len = self.syms.len(),
	};
	frame.temp_mregs.init(self.prog.allocator);
	defer catch
	{
		foreach (mr : frame.temp_mregs) self.free_mreg(mr);
		frame.temp_mregs.free();
	}

	for (sz pi = 0; pi < params.len; pi++)
	{
		lang::ParamDef p = params[pi];
		if (!bound_set[pi])
		{
			if (p.default_value == lang::NO_EXPR)
			{
				self.fail_fmt(call_expr, "Missing required parameter '%s' in macro call", p.name);
				return TEX_COMPILE_ERROR~;
			}
			// Mark as unresolved default (filled once switched into macro.ast).
			param_syms.push({ .name = p.name, .kind = SYM_AST_REF, .def_expr = lang::NO_EXPR });
			continue;
		}

		if (pi == 0 && has_piped_mreg)
		{
			// Do not register piped_mreg in temp_mregs; caller owns it.
			param_syms.push({
				.name = p.name,
				.kind = SYM_MATERIAL,
				.reg = piped_mreg,
			});
			continue;
		}

		lang::ExprId arg_id = bound_exprs[pi];
		if (self.warp_depth > 0)
		{
			param_syms.push({
				.name = p.name,
				.kind = SYM_AST_REF,
				.def_ast = self.ast,
				.def_expr = arg_id,
				.def_sym_floor = self.sym_floor,
				.def_sym_limit = self.sym_limit,
			});
			continue;
		}

		// Reuse existing local register directly when the argument is already a local symbol.
		lang::Expr* ae = self.ast.expr(arg_id);
		if (ae.kind == IDENT)
		{
			if (try existing = self.find_sym(ae.name))
			{
				TexSym alias_sym = *existing;
				alias_sym.name = p.name;
				alias_sym.owns_mreg = false;
				param_syms.push(alias_sym);
				continue;
			}
		}

		TexExprType aty = self.infer_expr_type(arg_id);
		if (aty == TY_MATERIAL)
		{
			uint mr = self.alloc_mreg(call_expr)!;
			frame.temp_mregs.push(mr);
			self.compile_material_into(arg_id, mr)!;
			param_syms.push({
				.name = p.name,
				.kind = SYM_MATERIAL,
				.reg = mr,
				.def_ast = self.ast,
				.def_expr = arg_id,
				.def_sym_floor = self.sym_floor,
				.def_sym_limit = self.sym_limit,
			});
		}
		else if (aty == TY_SCALAR || aty == TY_COLOR || aty == TY_PATTERN)
		{
			// Eagerly compile into a register (or constant) so multi-use parameters evaluate once per texel,
			// while retaining caller AST metadata for `warp_depth > 0` re-emission.
			sz before = self.syms.len();
			self.bind_local_assign(p.name, arg_id)!;
			TexSym bound = self.syms.pop()!!;
			self.sym_limit = frame.prev_limit;
			while (self.syms.len() > before) (void)self.syms.pop();
			param_syms.push(bound);
		}
		else
		{
			// Strings, stop lists, and direction tuples stay as caller AST references.
			param_syms.push({
				.name = p.name,
				.kind = SYM_AST_REF,
				.def_ast = self.ast,
				.def_expr = arg_id,
				.def_sym_floor = self.sym_floor,
				.def_sym_limit = self.sym_limit,
			});
		}
	}

	self.macro_depth++;
	sz new_floor = self.syms.len();
	self.ast = m.ast;
	self.sym_floor = new_floor;
	self.sym_limit = new_floor;

	defer catch self.leave_macro_frame(&frame);

	// Push resolved caller args and compile any omitted defaults inside macro's own lexical scope.
	for (sz pi = 0; pi < params.len; pi++)
	{
		if (bound_set[pi])
		{
			self.syms.push(param_syms[pi]);
			self.sym_limit = self.syms.len();
		}
		else
		{
			self.bind_local_assign(params[pi].name, params[pi].default_value)!;
		}
	}
	return frame;
}

fn void? TexCompiler.expand_macro_as_scalar(
	&self,
	lang::Expr* call_expr,
	TexMacroBinding* m,
	lang::CallArg[] args,
	bool has_piped,
	lang::ExprId piped_expr)
{
	MacroFrame frame = self.enter_macro_frame(call_expr, m, args, has_piped, piped_expr, false, 0)!;
	defer self.leave_macro_frame(&frame);
	self.emit_scalar_node(m.body)!;
}

fn void? TexCompiler.expand_macro_as_color(
	&self,
	lang::Expr* call_expr,
	TexMacroBinding* m,
	lang::CallArg[] args,
	bool has_piped,
	lang::ExprId piped_expr)
{
	MacroFrame frame = self.enter_macro_frame(call_expr, m, args, has_piped, piped_expr, false, 0)!;
	defer self.leave_macro_frame(&frame);
	self.emit_color_node(m.body)!;
}

fn void? TexCompiler.expand_macro_as_pattern(
	&self,
	lang::Expr* call_expr,
	TexMacroBinding* m,
	lang::CallArg[] args,
	bool has_piped,
	lang::ExprId piped_expr,
	int pat_slot,
	int field_idx)
{
	MacroFrame frame = self.enter_macro_frame(call_expr, m, args, has_piped, piped_expr, false, 0)!;
	defer self.leave_macro_frame(&frame);
	self.emit_pattern_expr(m.body, pat_slot, field_idx)!;
}

fn void? TexCompiler.expand_macro_as_material(
	&self,
	lang::Expr* call_expr,
	TexMacroBinding* m,
	lang::CallArg[] args,
	bool has_piped_mreg,
	uint piped_mreg,
	uint dst_mreg)
{
	MacroFrame frame = self.enter_macro_frame(call_expr, m, args, false, lang::NO_EXPR, has_piped_mreg, piped_mreg)!;
	defer self.leave_macro_frame(&frame);
	self.compile_material_into(m.body, dst_mreg)!;
}

// --- External `TexProgram` merging / inlining ---

fn void relocate_expr_ref(TexExprRef* ref, uint code_base) @local @inline
{
	if (ref.valid && !ref.is_const)
	{
		ref.start += code_base;
	}
}

fn void relocate_color_val(TexColorVal* cv, uint code_base) @local @inline
{
	if (cv.valid && cv.is_dynamic)
	{
		relocate_expr_ref(&cv.expr, code_base);
	}
}

fn void? TexCompiler.inline_external_program(&self, lang::Expr* e, TexProgram* ext, uint dst_mreg)
{
	// Discover register usage of `ext`.
	uint max_sreg_plus1 = 0;
	uint max_creg_plus1 = 0;
	uint max_preg_plus1 = 0;
	foreach (op : ext.code)
	{
		switch (op.op)
		{
			case LOAD_SREG:
			case STORE_SREG:
				if (op.target >= 0 && (uint)op.target + 1 > max_sreg_plus1) max_sreg_plus1 = (uint)op.target + 1;
			case LOAD_CREG:
			case STORE_CREG:
				if (op.target >= 0 && (uint)op.target + 1 > max_creg_plus1) max_creg_plus1 = (uint)op.target + 1;
			case EVAL_TILE_GRID:
			case EVAL_VORONOI:
			case EVAL_PLANKS:
			case EVAL_CRACKS:
			case EVAL_WOOD_GRAIN:
			case EVAL_UNEVEN_BRICKS:
			case EVAL_WEAVE_GRID:
			case EVAL_TILER:
			case EVAL_SPLATTER:
			case LOAD_PAT_FIELD:
				if (op.target >= 0 && (uint)op.target + 1 > max_preg_plus1) max_preg_plus1 = (uint)op.target + 1;
			case EVAL_SCATTER:
				if (op.aux >= 0 && (uint)op.aux + 1 > max_preg_plus1) max_preg_plus1 = (uint)op.aux + 1;
			default:
				break;
		}
	}
	foreach (&w : ext.warps)
	{
		if (w.kind == CELL_UV_SCALAR || w.kind == CELL_UV_COLOR || w.kind == CELL_UV_PATTERN)
		{
			if (w.pat_reg >= 0 && (uint)w.pat_reg + 1 > max_preg_plus1) max_preg_plus1 = (uint)w.pat_reg + 1;
		}
		if (w.kind == CELL_UV_PATTERN)
		{
			if (w.dst_preg >= 0 && (uint)w.dst_preg + 1 > max_preg_plus1) max_preg_plus1 = (uint)w.dst_preg + 1;
		}
	}

	if (self.next_sreg + max_sreg_plus1 > (uint)TEX_VM_SREG_CAP)
	{
		self.fail(e, "Merging material exceeds scalar register limit (64)");
		return TEX_COMPILE_ERROR~;
	}
	if (self.next_creg + max_creg_plus1 > (uint)TEX_VM_CREG_CAP)
	{
		self.fail(e, "Merging material exceeds color register limit (16)");
		return TEX_COMPILE_ERROR~;
	}
	if (self.next_preg + max_preg_plus1 > (uint)TEX_VM_PREG_CAP)
	{
		self.fail(e, "Merging material exceeds pattern register limit (16)");
		return TEX_COMPILE_ERROR~;
	}

	ushort ext_mreg_mask = (ushort)(1u << (ext.output_mat_reg < (uint)TEX_VM_MREG_CAP ? ext.output_mat_reg : 0u));
	foreach (&l : ext.layers)
	{
		if (l.dst_mat_reg < (uint)TEX_VM_MREG_CAP) ext_mreg_mask |= (ushort)(1u << l.dst_mat_reg);
		if (l.kind == MAT_COPY || l.kind == MAT_BLEND)
		{
			if (l.src_mat_reg < (uint)TEX_VM_MREG_CAP) ext_mreg_mask |= (ushort)(1u << l.src_mat_reg);
		}
	}

	uint[TEX_VM_MREG_CAP] mreg_map;
	uint[TEX_VM_MREG_CAP] temp_mregs;
	sz temp_mreg_count = 0;
	defer
	{
		for (sz i = 0; i < temp_mreg_count; i++) self.free_mreg(temp_mregs[i]);
	}

	uint ext_out = ext.output_mat_reg < (uint)TEX_VM_MREG_CAP ? ext.output_mat_reg : 0u;
	mreg_map[ext_out] = dst_mreg;
	for (uint r = 0; r < (uint)TEX_VM_MREG_CAP; r++)
	{
		if (r == ext_out) continue;
		if ((ext_mreg_mask & (ushort)(1u << r)) != 0)
		{
			uint mapped = self.alloc_mreg(e)!;
			mreg_map[r] = mapped;
			temp_mregs[temp_mreg_count++] = mapped;
		}
	}

	uint sreg_base = self.next_sreg;
	uint creg_base = self.next_creg;
	uint preg_base = self.next_preg;
	self.next_sreg += max_sreg_plus1;
	self.next_creg += max_creg_plus1;
	self.next_preg += max_preg_plus1;

	uint code_base = (uint)self.prog.code.len();
	int color_base = (int)self.prog.const_colors.len();
	int grad_base = (int)self.prog.gradients.len();
	int curve_base = (int)self.prog.curves.len();
	int img_base = (int)self.prog.images.len();
	int warp_base = (int)self.prog.warps.len();
	int scatter_base = (int)self.prog.scatters.len();
	int decal_base = (int)self.prog.decals.len();
	int pass_base = (int)self.prog.spatial_passes.len();
	uint setup_base = (uint)self.prog.setup_ops.len();
	int seed_bias = (int)(ext.seed - self.prog.seed);

	if (ext.const_colors.len() > 0) self.prog.const_colors.push_all(ext.const_colors.array_view());
	if (ext.gradients.len() > 0) self.prog.gradients.push_all(ext.gradients.array_view());
	if (ext.curves.len() > 0) self.prog.curves.push_all(ext.curves.array_view());
	foreach (&img : ext.images) self.prog.images.push(img.clone(self.prog.allocator));

	foreach (raw_op : ext.code)
	{
		TexExprOp op = raw_op;
		switch (op.op)
		{
			case JUMP:
			case JUMP_IF_FALSE:
			case JUMP_IF_TRUE:
				op.target += (int)code_base;
			case LOAD_SREG:
			case STORE_SREG:
				op.target += (int)sreg_base;
			case LOAD_CREG:
			case STORE_CREG:
				op.target += (int)creg_base;
			case EVAL_TILE_GRID:
			case EVAL_VORONOI:
			case EVAL_PLANKS:
			case EVAL_CRACKS:
			case EVAL_WOOD_GRAIN:
			case EVAL_UNEVEN_BRICKS:
			case EVAL_WEAVE_GRID:
				if (op.target >= 0) op.target += (int)preg_base;
				int old_bias = op.aux >> 3;
				op.aux = ((old_bias + seed_bias) << 3) | (op.aux & 7);
			case EVAL_TILER:
			case EVAL_SPLATTER:
				if (op.target >= 0) op.target += (int)preg_base;
				int old_bias = op.aux >> 7;
				op.aux = ((old_bias + seed_bias) << 7) | (op.aux & 0x7F);
			case EVAL_SCATTER:
				op.target += scatter_base;
				if (op.aux >= 0) op.aux += (int)preg_base;
			case LOAD_PAT_FIELD:
				op.target += (int)preg_base;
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
				op.aux += seed_bias;
			case PUSH_COLOR:
				op.target += color_base;
			case GRADIENT_MAP:
				op.target += grad_base;
			case FN_CURVE:
				op.target += curve_base;
			case SAMPLE_IMAGE_COLOR:
			case SAMPLE_IMAGE_GRAY:
				op.target += img_base;
			case EVAL_WARP:
				op.target += warp_base;
			case EVAL_DECAL:
				op.target += decal_base;
			case READ_BUF:
				op.target += pass_base;
			default:
				break;
		}
		self.prog.code.push(op);
	}

	foreach (raw_w : ext.warps)
	{
		TexWarpDesc w = raw_w;
		relocate_expr_ref(&w.target, code_base);
		relocate_expr_ref(&w.field_a, code_base);
		relocate_expr_ref(&w.field_b, code_base);
		relocate_expr_ref(&w.field_c, code_base);
		relocate_expr_ref(&w.intensity, code_base);
		relocate_expr_ref(&w.rot_deg, code_base);
		relocate_expr_ref(&w.jitter_rot, code_base);
		relocate_expr_ref(&w.jitter_offset, code_base);
		relocate_expr_ref(&w.jitter_scale, code_base);
		relocate_expr_ref(&w.uv_scale, code_base);
		if (w.kind == CELL_UV_SCALAR || w.kind == CELL_UV_COLOR || w.kind == CELL_UV_PATTERN)
		{
			w.pat_reg += (int)preg_base;
			w.seed_bias += seed_bias;
		}
		if (w.kind == CELL_UV_PATTERN)
		{
			w.dst_preg += (int)preg_base;
		}
		self.prog.warps.push(w);
	}

	foreach (raw_sc : ext.scatters)
	{
		TexScatterDesc sc = raw_sc;
		relocate_expr_ref(&sc.stamp_expr, code_base);
		relocate_expr_ref(&sc.cols, code_base);
		relocate_expr_ref(&sc.rows, code_base);
		relocate_expr_ref(&sc.layers, code_base);
		relocate_expr_ref(&sc.density, code_base);
		relocate_expr_ref(&sc.scale, code_base);
		relocate_expr_ref(&sc.pos_jitter, code_base);
		relocate_expr_ref(&sc.rot_deg, code_base);
		relocate_expr_ref(&sc.rot_jitter, code_base);
		relocate_expr_ref(&sc.scale_jitter, code_base);
		relocate_expr_ref(&sc.vary, code_base);
		relocate_expr_ref(&sc.seed_off, code_base);
		sc.seed_bias += seed_bias;
		self.prog.scatters.push(sc);
	}

	foreach (raw_d : ext.decals)
	{
		TexDecalDesc d = raw_d;
		relocate_expr_ref(&d.target, code_base);
		relocate_expr_ref(&d.pos_x, code_base);
		relocate_expr_ref(&d.pos_y, code_base);
		relocate_expr_ref(&d.pos_z, code_base);
		relocate_expr_ref(&d.dir_x, code_base);
		relocate_expr_ref(&d.dir_y, code_base);
		relocate_expr_ref(&d.dir_z, code_base);
		relocate_expr_ref(&d.up_x, code_base);
		relocate_expr_ref(&d.up_y, code_base);
		relocate_expr_ref(&d.up_z, code_base);
		relocate_expr_ref(&d.size_x, code_base);
		relocate_expr_ref(&d.size_y, code_base);
		relocate_expr_ref(&d.depth, code_base);
		relocate_expr_ref(&d.mirror_x, code_base);
		relocate_expr_ref(&d.border_fade, code_base);
		relocate_expr_ref(&d.normal_falloff, code_base);
		if (d.kind == DECAL_IMAGE && d.image_idx >= 0) d.image_idx += img_base;
		if (d.height_img >= 0) d.height_img += img_base;
		if (d.normal_img >= 0) d.normal_img += img_base;
		self.prog.decals.push(d);
	}

	foreach (raw_p : ext.spatial_passes)
	{
		TexSpatialPass sp = raw_p;
		relocate_expr_ref(&sp.input_expr, code_base);
		relocate_expr_ref(&sp.fallback_expr, code_base);
		sp.setup_count += setup_base;
		sp.out_slot += (uint)pass_base;
		self.prog.spatial_passes.push(sp);
	}

	foreach (raw_sr : ext.setup_ops)
	{
		TexExprRef sr = raw_sr;
		relocate_expr_ref(&sr, code_base);
		self.prog.setup_ops.push(sr);
	}

	foreach (raw_l : ext.layers)
	{
		TexLayer l = raw_l;
		l.dst_mat_reg = mreg_map[l.dst_mat_reg < (uint)TEX_VM_MREG_CAP ? l.dst_mat_reg : 0u];
		if (l.kind == MAT_COPY || l.kind == MAT_BLEND)
		{
			l.src_mat_reg = mreg_map[l.src_mat_reg < (uint)TEX_VM_MREG_CAP ? l.src_mat_reg : 0u];
		}
		if (l.kind == IMAGE) l.image_idx += (sz)img_base;
		if (l.kind == DECAL_PROJ) l.decal_idx += decal_base;
		relocate_color_val(&l.color_a, code_base);
		relocate_color_val(&l.color_b, code_base);
		relocate_expr_ref(&l.mask, code_base);
		relocate_expr_ref(&l.opacity, code_base);
		relocate_expr_ref(&l.height_contrast, code_base);
		relocate_expr_ref(&l.height_offset, code_base);
		relocate_expr_ref(&l.rough_a, code_base);
		relocate_expr_ref(&l.rough_b, code_base);
		relocate_expr_ref(&l.metal, code_base);
		relocate_expr_ref(&l.height, code_base);
		relocate_expr_ref(&l.bump, code_base);
		relocate_expr_ref(&l.detail_bump, code_base);
		relocate_expr_ref(&l.normal_strength, code_base);
		relocate_color_val(&l.normal_map, code_base);
		relocate_expr_ref(&l.alpha, code_base);
		relocate_expr_ref(&l.ao, code_base);
		relocate_expr_ref(&l.emissive_strength, code_base);
		relocate_color_val(&l.sheen_color, code_base);
		relocate_expr_ref(&l.sheen_rough, code_base);
		relocate_expr_ref(&l.clearcoat, code_base);
		relocate_expr_ref(&l.clearcoat_rough, code_base);
		relocate_expr_ref(&l.clearcoat_bump, code_base);
		relocate_expr_ref(&l.anisotropy, code_base);
		relocate_expr_ref(&l.anisotropy_rot, code_base);
		relocate_expr_ref(&l.specular, code_base);
		relocate_color_val(&l.specular_color, code_base);
		relocate_expr_ref(&l.transmission, code_base);
		relocate_expr_ref(&l.thickness, code_base);
		relocate_expr_ref(&l.scale, code_base);
		relocate_expr_ref(&l.param_a, code_base);
		relocate_expr_ref(&l.param_b, code_base);
		relocate_expr_ref(&l.param_c, code_base);
		relocate_expr_ref(&l.param_d, code_base);
		relocate_expr_ref(&l.param_e, code_base);
		relocate_expr_ref(&l.vary, code_base);
		relocate_expr_ref(&l.strength, code_base);
		relocate_expr_ref(&l.height_mid, code_base);
		relocate_expr_ref(&l.height_strength, code_base);
		relocate_expr_ref(&l.cavity_strength, code_base);
		self.prog.layers.push(l);
	}

	if (ext.is_procedural) self.prog.is_procedural = true;
	if (ext.uses_thickness) self.prog.uses_thickness = true;
	if (ext.uses_detail_bump) self.prog.uses_detail_bump = true;
	if (ext.uses_normal_strength) self.prog.uses_normal_strength = true;
	if (ext.uses_normal_map) self.prog.uses_normal_map = true;
	if (ext.uses_uv_images) self.prog.uses_uv_images = true;
	if (!self.has_double_sided_set && ext.double_sided)
	{
		self.prog.double_sided = true;
		if (dst_mreg == 0u) self.has_double_sided_set = true;
	}
	if (dst_mreg == 0u && self.prog.layers.len() == ext.layers.len() && ext.direct.enabled)
	{
		DirectTexDesc d = ext.direct;
		int base_off = (int)img_base;
		if (d.albedo_img >= 0) d.albedo_img += base_off;
		if (d.normal_img >= 0) d.normal_img += base_off;
		if (d.orm_img >= 0) d.orm_img += base_off;
		if (d.ao_img >= 0) d.ao_img += base_off;
		if (d.rough_img >= 0) d.rough_img += base_off;
		if (d.metal_img >= 0) d.metal_img += base_off;
		if (d.height_img >= 0) d.height_img += base_off;
		if (d.emissive_img >= 0) d.emissive_img += base_off;
		self.prog.direct = d;
		if (ext.tileable && !self.has_tileable_set) self.load_mat_implicit_tileable = true;
	}
	if (ext.uses_sheen) self.prog.uses_sheen = true;
	if (ext.uses_clearcoat) self.prog.uses_clearcoat = true;
	if (ext.uses_clearcoat_bump) self.prog.uses_clearcoat_bump = true;
	if (ext.uses_anisotropy) self.prog.uses_anisotropy = true;
	if (ext.uses_specular) self.prog.uses_specular = true;
	if (ext.uses_transmission) self.prog.uses_transmission = true;
	if (ext.uses_volume) self.prog.uses_volume = true;
	if (!self.has_attenuation_set && ext.has_attenuation)
	{
		self.prog.has_attenuation = true;
		self.prog.attenuation_distance = ext.attenuation_distance;
		self.prog.attenuation_color = ext.attenuation_color;
		if (dst_mreg == 0u) self.has_attenuation_set = true;
	}
	if (!self.has_dispersion_set && ext.dispersion > 1e-6f)
	{
		self.prog.dispersion = ext.dispersion;
		if (dst_mreg == 0u) self.has_dispersion_set = true;
	}
	if (!self.has_ior_set && ext.has_ior)
	{
		self.prog.has_ior = true;
		self.prog.ior = ext.ior;
		if (dst_mreg == 0u) self.has_ior_set = true;
	}
	if (!self.has_unlit_set && ext.unlit)
	{
		self.prog.unlit = true;
		if (dst_mreg == 0u) self.has_unlit_set = true;
	}
	if (!self.has_tileable_set && ext.tileable)
	{
		self.prog.tileable = true;
		if (dst_mreg == 0u) self.has_tileable_set = true;
	}
	if (!self.has_flipbook_set && (ext.flipbook_cols > 1 || ext.flipbook_rows > 1))
	{
		self.prog.flipbook_cols = ext.flipbook_cols;
		self.prog.flipbook_rows = ext.flipbook_rows;
		if (!self.has_flipbook_loop_set) self.prog.flipbook_loop = ext.flipbook_loop;
		if (dst_mreg == 0u)
		{
			self.has_flipbook_set = true;
			self.has_flipbook_loop_set = true;
		}
	}
	if (!self.has_uv_scale_set
		&& (ext.has_uv_scale
			|| ((ext.uv_scale.x != 0.0f || ext.uv_scale.y != 0.0f)
				&& (ext.uv_scale.x != 1.0f || ext.uv_scale.y != 1.0f))))
	{
		self.prog.uv_scale = ext.uv_scale;
		self.prog.has_uv_scale = ext.has_uv_scale;
		if (dst_mreg == 0u && ext.has_uv_scale) self.has_uv_scale_set = true;
	}
	if (!self.has_uv_offset_set && (ext.uv_offset.x != 0.0f || ext.uv_offset.y != 0.0f))
	{
		self.prog.uv_offset = ext.uv_offset;
		if (dst_mreg == 0u) self.has_uv_offset_set = true;
	}
	if (!self.has_uv_rot_set && ext.uv_rot != 0.0f)
	{
		self.prog.uv_rot = ext.uv_rot;
		if (dst_mreg == 0u) self.has_uv_rot_set = true;
	}
	if (!self.has_ktx_hint_set && ext.ktx_hint != AUTO)
	{
		self.prog.ktx_hint = ext.ktx_hint;
		if (dst_mreg == 0u) self.has_ktx_hint_set = true;
	}
}

fn void TexCompiler.emit_flat_material_into(&self, mesh::MaterialDef mat, uint dst_mreg)
{
	bool has_emit = (mat.emissive.x > 1e-6f || mat.emissive.y > 1e-6f || mat.emissive.z > 1e-6f)
		&& mat.emissive_strength > 1e-6f;
	TexLayer layer = {
		.kind = BASE_PBR,
		.dst_mat_reg = dst_mreg,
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
		self.prog.uses_sheen = true;
	}
	bool has_cc = mat.clearcoat > 1e-6f;
	if (has_cc || mat.clearcoat_roughness > 1e-6f)
	{
		if (has_cc)
		{
			layer.clearcoat = { .valid = true, .is_const = true, .const_val = mat.clearcoat };
		}
		layer.clearcoat_rough = { .valid = true, .is_const = true, .const_val = mat.clearcoat_roughness };
		self.prog.uses_clearcoat = true;
	}
	if (!self.has_ior_set && mat.has_ior)
	{
		self.prog.has_ior = true;
		self.prog.ior = mat.ior;
		if (dst_mreg == 0u) self.has_ior_set = true;
	}
	if (!self.has_unlit_set && mat.unlit)
	{
		self.prog.unlit = true;
		if (dst_mreg == 0u) self.has_unlit_set = true;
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
		self.prog.uses_anisotropy = true;
	}
	if (mat.has_specular)
	{
		layer.specular = { .valid = true, .is_const = true, .const_val = mat.specular };
		layer.specular_color = {
			.valid = true,
			.const_color = { mat.specular_color.x, mat.specular_color.y, mat.specular_color.z, 1.0f },
		};
		self.prog.uses_specular = true;
	}
	if (mat.transmission > 1e-6f)
	{
		layer.transmission = { .valid = true, .is_const = true, .const_val = mat.transmission };
		self.prog.uses_transmission = true;
	}
	if (mat.thickness > 1e-6f)
	{
		layer.thickness = { .valid = true, .is_const = true, .const_val = mat.thickness };
		self.prog.uses_volume = true;
	}
	bool has_att_dist = mat.attenuation_distance > 1e-6f;
	Vec3f eff_att = mat.effective_attenuation_color();
	bool has_att_col = mat.has_volume
		&& (math::abs(eff_att.x - 1.0f) > 1e-5f
			|| math::abs(eff_att.y - 1.0f) > 1e-5f
			|| math::abs(eff_att.z - 1.0f) > 1e-5f);
	if (has_att_dist || has_att_col)
	{
		self.prog.uses_volume = true;
		if (!self.has_attenuation_set)
		{
			self.prog.has_attenuation = true;
			self.prog.attenuation_distance = has_att_dist ? mat.attenuation_distance : 0.0f;
			self.prog.attenuation_color = eff_att;
			if (dst_mreg == 0u) self.has_attenuation_set = true;
		}
	}
	else if (mat.has_volume)
	{
		self.prog.uses_volume = true;
	}
	if (!self.has_dispersion_set && mat.dispersion > 1e-6f)
	{
		self.prog.dispersion = mat.dispersion;
		if (dst_mreg == 0u) self.has_dispersion_set = true;
	}
	self.prog.layers.push(layer);
}

// --- Material stage compilation ---

fn bool? TexCompiler.compile_const_bool_arg(&self, lang::ExprId id, String what)
{
	TexExprRef r = self.compile_scalar(id)!;
	if (!r.is_const)
	{
		self.fail_fmt(self.ast.expr(id), "%s must be a constant boolean", what);
		return TEX_COMPILE_ERROR~;
	}
	return r.const_val != 0.0f;
}

fn Vec2f? TexCompiler.compile_const_vec2_arg(&self, lang::ExprId id, String what, bool allow_scalar, bool reject_zero)
{
	lang::Expr* e = self.ast.expr(id);
	if (e.kind == IDENT)
	{
		if (try sym = self.find_sym(e.name))
		{
			if (sym.kind == SYM_AST_REF && self.reemit_depth < MAX_TEX_REEMIT_DEPTH)
			{
				lang::Program* prev_ast = self.ast;
				sz prev_floor = self.sym_floor;
				sz prev_limit = self.sym_limit;
				self.reemit_depth++;
				self.ast = sym.def_ast;
				self.sym_floor = sym.def_sym_floor;
				self.sym_limit = sym.def_sym_limit;
				defer
				{
					self.ast = prev_ast;
					self.sym_floor = prev_floor;
					self.sym_limit = prev_limit;
					self.reemit_depth--;
				}
				return self.compile_const_vec2_arg(sym.def_expr, what, allow_scalar, reject_zero);
			}
		}
	}

	Vec2f out;
	if (e.kind == TUPLE)
	{
		lang::ExprId[] elems = self.ast.expr_arg_slice(e.elems.elem_start, e.elems.elem_count);
		if (elems.len != 2)
		{
			self.fail_fmt(e, "%s tuple must have 2 components (u, v)", what);
			return TEX_COMPILE_ERROR~;
		}
		TexExprRef rx = self.compile_scalar(elems[0])!;
		TexExprRef ry = self.compile_scalar(elems[1])!;
		if (!rx.is_const || !ry.is_const)
		{
			self.fail_fmt(e, "%s components must be constant numbers", what);
			return TEX_COMPILE_ERROR~;
		}
		out = { rx.const_val, ry.const_val };
	}
	else if (allow_scalar)
	{
		TexExprRef r = self.compile_scalar(id)!;
		if (!r.is_const)
		{
			self.fail_fmt(e, "%s must be a constant number or (u, v) tuple", what);
			return TEX_COMPILE_ERROR~;
		}
		out = { r.const_val, r.const_val };
	}
	else
	{
		self.fail_fmt(e, "%s expects a (u, v) 2-tuple", what);
		return TEX_COMPILE_ERROR~;
	}

	if (!math::is_finite(out.x) || !math::is_finite(out.y))
	{
		self.fail_fmt(e, "%s must be finite numbers", what);
		return TEX_COMPILE_ERROR~;
	}
	if (reject_zero && (math::abs(out.x) <= 1e-6f || math::abs(out.y) <= 1e-6f))
	{
		self.fail_fmt(e, "%s components must be non-zero", what);
		return TEX_COMPILE_ERROR~;
	}
	return out;
}

fn uint? TexCompiler.validate_flipbook_dim(&self, lang::Expr* e, float val, String what)
{
	if (!math::is_finite(val))
	{
		self.fail_fmt(e, "%s dimensions must be finite integers in 1..16", what);
		return TEX_COMPILE_ERROR~;
	}
	float rounded = math::floor(val + 0.5f);
	if (math::abs(val - rounded) > 1e-4f || rounded < 1.0f || rounded > 16.0f)
	{
		self.fail_fmt(e, "%s dimensions must be integers in 1..16", what);
		return TEX_COMPILE_ERROR~;
	}
	return (uint)rounded;
}

fn uint[2]? TexCompiler.compile_const_flipbook_arg(&self, lang::ExprId id, String what)
{
	lang::Expr* e = self.ast.expr(id);
	if (e.kind == IDENT)
	{
		if (try sym = self.find_sym(e.name))
		{
			if (sym.kind == SYM_AST_REF && self.reemit_depth < MAX_TEX_REEMIT_DEPTH)
			{
				lang::Program* prev_ast = self.ast;
				sz prev_floor = self.sym_floor;
				sz prev_limit = self.sym_limit;
				self.reemit_depth++;
				self.ast = sym.def_ast;
				self.sym_floor = sym.def_sym_floor;
				self.sym_limit = sym.def_sym_limit;
				defer
				{
					self.ast = prev_ast;
					self.sym_floor = prev_floor;
					self.sym_limit = prev_limit;
					self.reemit_depth--;
				}
				return self.compile_const_flipbook_arg(sym.def_expr, what);
			}
		}
		if (try b = self.find_binding(e.name))
		{
			if (b.tuple_len > 0)
			{
				if (b.tuple_len != 2)
				{
					self.fail_fmt(e, "%s tuple must have 2 components (cols, rows)", what);
					return TEX_COMPILE_ERROR~;
				}
				uint cols = self.validate_flipbook_dim(e, b.raw_tuple.x, what)!;
				uint rows = self.validate_flipbook_dim(e, b.raw_tuple.y, what)!;
				if (cols * rows < 2)
				{
					self.fail_fmt(e, "%s grid must contain at least 2 frames (cols * rows >= 2)", what);
					return TEX_COMPILE_ERROR~;
				}
				return { cols, rows };
			}
		}
	}

	uint cols;
	uint rows;
	if (e.kind == TUPLE)
	{
		lang::ExprId[] elems = self.ast.expr_arg_slice(e.elems.elem_start, e.elems.elem_count);
		if (elems.len != 2)
		{
			self.fail_fmt(e, "%s tuple must have 2 components (cols, rows)", what);
			return TEX_COMPILE_ERROR~;
		}
		TexExprRef rc = self.compile_scalar(elems[0])!;
		TexExprRef rr = self.compile_scalar(elems[1])!;
		if (!rc.is_const || !rr.is_const)
		{
			self.fail_fmt(e, "%s dimensions must be constant integers in 1..16", what);
			return TEX_COMPILE_ERROR~;
		}
		cols = self.validate_flipbook_dim(self.ast.expr(elems[0]), rc.const_val, what)!;
		rows = self.validate_flipbook_dim(self.ast.expr(elems[1]), rr.const_val, what)!;
	}
	else
	{
		TexExprRef r = self.compile_scalar(id)!;
		if (!r.is_const)
		{
			self.fail_fmt(e, "%s must be a constant integer or (cols, rows) 2-tuple", what);
			return TEX_COMPILE_ERROR~;
		}
		uint n = self.validate_flipbook_dim(e, r.const_val, what)!;
		cols = n;
		rows = n;
	}

	if (cols * rows < 2)
	{
		self.fail_fmt(e, "%s grid must contain at least 2 frames (cols * rows >= 2)", what);
		return TEX_COMPILE_ERROR~;
	}
	return { cols, rows };
}

fn float? TexCompiler.compile_const_deg_arg(&self, lang::ExprId id, String what)
{
	TexExprRef r = self.compile_scalar(id)!;
	if (!r.is_const || !math::is_finite(r.const_val))
	{
		self.fail_fmt(self.ast.expr(id), "%s must be a constant angle in degrees", what);
		return TEX_COMPILE_ERROR~;
	}
	return (float)kmath::deg_to_rad((double)r.const_val);
}

fn float? TexCompiler.compile_const_ior_arg(&self, lang::ExprId id, String what)
{
	TexExprRef r = self.compile_scalar(id)!;
	if (!r.is_const || !math::is_finite(r.const_val) || r.const_val < 1.0f)
	{
		self.fail_fmt(self.ast.expr(id), "%s must be a constant finite number >= 1.0", what);
		return TEX_COMPILE_ERROR~;
	}
	return r.const_val;
}

fn float? TexCompiler.compile_const_pos_float_arg(&self, lang::ExprId id, String what)
{
	TexExprRef r = self.compile_scalar(id)!;
	if (!r.is_const || !math::is_finite(r.const_val) || r.const_val <= 0.0f)
	{
		self.fail_fmt(self.ast.expr(id), "%s must be a constant finite number > 0", what);
		return TEX_COMPILE_ERROR~;
	}
	return r.const_val;
}

fn float? TexCompiler.compile_const_nonneg_float_arg(&self, lang::ExprId id, String what)
{
	TexExprRef r = self.compile_scalar(id)!;
	if (!r.is_const || !math::is_finite(r.const_val) || r.const_val < 0.0f)
	{
		self.fail_fmt(self.ast.expr(id), "%s must be a constant finite number >= 0", what);
		return TEX_COMPILE_ERROR~;
	}
	return r.const_val;
}

fn Vec3f? TexCompiler.compile_const_color_arg(&self, lang::ExprId id, String what)
{
	TexColorVal cv = self.compile_color(id)!;
	if (cv.is_dynamic)
	{
		self.fail_fmt(self.ast.expr(id), "%s must be a constant color", what);
		return TEX_COMPILE_ERROR~;
	}
	return clamp_rgb({ cv.const_color.x, cv.const_color.y, cv.const_color.z });
}

fn void? TexCompiler.compile_pbr_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = BASE_PBR, .dst_mat_reg = dst_mreg };
	sz pos = 0;
	foreach (arg : args)
	{
		String k = arg.name;
		if (k.len == 0)
		{
			switch (pos)
			{
				case 0: layer.color_a = self.compile_color(arg.value)!;
				case 1: layer.rough_a = self.compile_scalar(arg.value)!;
				case 2: layer.metal = self.compile_scalar(arg.value)!;
				default:
					self.fail(e, "pbr() accepts at most 3 positional arguments (color, rough, metal)");
					return TEX_COMPILE_ERROR~;
			}
			pos++;
			continue;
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
			case "detail":
			case "detail_bump":
				layer.detail_bump = self.compile_scalar(arg.value)!;
				self.prog.uses_detail_bump = true;
				self.prog.is_procedural = true;
			case "normal_strength":
				layer.normal_strength = self.compile_scalar(arg.value)!;
				self.prog.uses_normal_strength = true;
			case "normal":
			case "normal_map":
				layer.normal_map = self.compile_color(arg.value)!;
				self.prog.uses_normal_map = true;
				self.prog.is_procedural = true;
			case "normal_flip_y":
				layer.normal_flip_y = self.compile_const_bool_arg(arg.value, "pbr(normal_flip_y=...)")!;
			case "double_sided":
				self.prog.double_sided = self.compile_const_bool_arg(arg.value, "pbr(double_sided=...)")!;
				self.has_double_sided_set = true;
			case "alpha":
				layer.alpha = self.compile_scalar(arg.value)!;
			case "ao":
				layer.ao = self.compile_scalar(arg.value)!;
			case "emissive":
				layer.color_b = self.compile_color(arg.value)!;
			case "emissive_strength":
				layer.emissive_strength = self.compile_scalar(arg.value)!;
			case "sheen":
			case "sheen_color":
				layer.sheen_color = self.compile_color(arg.value)!;
				self.prog.uses_sheen = true;
			case "sheen_rough":
			case "sheen_roughness":
				layer.sheen_rough = self.compile_scalar(arg.value)!;
				self.prog.uses_sheen = true;
			case "clearcoat":
				layer.clearcoat = self.compile_scalar(arg.value)!;
				self.prog.uses_clearcoat = true;
			case "clearcoat_rough":
			case "clearcoat_roughness":
				layer.clearcoat_rough = self.compile_scalar(arg.value)!;
				self.prog.uses_clearcoat = true;
			case "clearcoat_bump":
				layer.clearcoat_bump = self.compile_scalar(arg.value)!;
				self.prog.uses_clearcoat = true;
				self.prog.uses_clearcoat_bump = true;
				self.prog.is_procedural = true;
			case "ior":
				self.prog.ior = self.compile_const_ior_arg(arg.value, "pbr(ior=...)")!;
				self.prog.has_ior = true;
				self.has_ior_set = true;
			case "unlit":
				self.prog.unlit = self.compile_const_bool_arg(arg.value, "pbr(unlit=...)")!;
				self.has_unlit_set = true;
			case "anisotropy":
				layer.anisotropy = self.compile_scalar(arg.value)!;
				self.prog.uses_anisotropy = true;
			case "anisotropy_rot":
			case "anisotropy_rotation":
				layer.anisotropy_rot = self.compile_scalar(arg.value)!;
				self.prog.uses_anisotropy = true;
			case "specular":
			case "specular_factor":
				layer.specular = self.compile_scalar(arg.value)!;
				self.prog.uses_specular = true;
			case "specular_color":
				layer.specular_color = self.compile_color(arg.value)!;
				self.prog.uses_specular = true;
			case "transmission":
				layer.transmission = self.compile_scalar(arg.value)!;
				self.prog.uses_transmission = true;
			case "thickness":
				layer.thickness = self.compile_scalar(arg.value)!;
				self.prog.uses_volume = true;
			case "attenuation_color":
				self.prog.attenuation_color = self.compile_const_color_arg(arg.value, "pbr(attenuation_color=...)")!;
				self.prog.uses_volume = true;
				self.prog.has_attenuation = true;
				self.has_attenuation_set = true;
			case "attenuation_dist":
			case "attenuation_distance":
				self.prog.attenuation_distance = self.compile_const_pos_float_arg(arg.value, "pbr(attenuation_distance=...)")!;
				self.prog.uses_volume = true;
				self.prog.has_attenuation = true;
				self.has_attenuation_set = true;
			case "dispersion":
				self.prog.dispersion = self.compile_const_nonneg_float_arg(arg.value, "pbr(dispersion=...)")!;
				self.has_dispersion_set = true;
			case "seed":
				TexExprRef sref = self.compile_scalar(arg.value)!;
				if (!sref.is_const)
				{
					self.fail(e, "pbr(seed=...) must be a constant number");
					return TEX_COMPILE_ERROR~;
				}
				self.prog.seed = (uint)math::max(0.0f, sref.const_val);
			case "tileable":
				self.prog.tileable = self.compile_const_bool_arg(arg.value, "pbr(tileable=...)")!;
				self.has_tileable_set = true;
			case "flipbook":
				uint[2] fb = self.compile_const_flipbook_arg(arg.value, "pbr(flipbook=...)")!;
				self.prog.flipbook_cols = fb[0];
				self.prog.flipbook_rows = fb[1];
				self.has_flipbook_set = true;
			case "flipbook_loop":
				self.prog.flipbook_loop = self.compile_const_bool_arg(arg.value, "pbr(flipbook_loop=...)")!;
				self.has_flipbook_loop_set = true;
			case "uv_scale":
				self.prog.uv_scale = self.compile_const_vec2_arg(arg.value, "pbr(uv_scale=...)", allow_scalar: true, reject_zero: true)!;
				self.prog.has_uv_scale = true;
				self.has_uv_scale_set = true;
			case "uv_offset":
				self.prog.uv_offset = self.compile_const_vec2_arg(arg.value, "pbr(uv_offset=...)", allow_scalar: false, reject_zero: false)!;
				self.has_uv_offset_set = true;
			case "uv_rot":
				self.prog.uv_rot = self.compile_const_deg_arg(arg.value, "pbr(uv_rot=...)")!;
				self.has_uv_rot_set = true;
			case "ktx":
				String ktx_str = self.resolve_string_arg(arg.value, "pbr(ktx=...)")!;
				self.prog.ktx_hint = self.parse_ktx_hint(self.ast.expr(arg.value), ktx_str)!;
				self.has_ktx_hint_set = true;
			default:
				self.fail_fmt(e, "Unknown pbr() argument '%s'", k);
				return TEX_COMPILE_ERROR~;
		}
	}
	if (self.prog.flipbook_cols * self.prog.flipbook_rows > 1)
	{
		self.prog.tileable = true;
		self.has_tileable_set = true;
		if (!self.has_uv_scale_set)
		{
			self.prog.uv_scale = {
				1.0f / (float)self.prog.flipbook_cols,
				1.0f / (float)self.prog.flipbook_rows,
			};
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_preset_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	String preset_name = "";
	bool has_name = false;

	foreach (i, arg : args)
	{
		if ((arg.name.len == 0 && i == 0) || arg.name == "name")
		{
			preset_name = self.resolve_string_arg(arg.value, "preset() name", allow_ident: true)!;
			has_name = true;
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
		.dst_mat_reg = dst_mreg,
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
			case "tileable":
				self.prog.tileable = self.compile_const_bool_arg(arg.value, "preset(tileable=...)")!;
				self.has_tileable_set = true;
			case "uv_scale":
				self.prog.uv_scale = self.compile_const_vec2_arg(arg.value, "preset(uv_scale=...)", allow_scalar: true, reject_zero: true)!;
				self.prog.has_uv_scale = true;
				self.has_uv_scale_set = true;
			case "uv_offset":
				self.prog.uv_offset = self.compile_const_vec2_arg(arg.value, "preset(uv_offset=...)", allow_scalar: false, reject_zero: false)!;
				self.has_uv_offset_set = true;
			case "uv_rot":
				self.prog.uv_rot = self.compile_const_deg_arg(arg.value, "preset(uv_rot=...)")!;
				self.has_uv_rot_set = true;
			case "ktx":
				String ktx_str = self.resolve_string_arg(arg.value, "preset(ktx=...)")!;
				self.prog.ktx_hint = self.parse_ktx_hint(self.ast.expr(arg.value), ktx_str)!;
				self.has_ktx_hint_set = true;
			default:
				self.fail_fmt(e, "Unknown preset() argument '%s'", k);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_layer_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = LAYER, .dst_mat_reg = dst_mreg };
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
			case "detail":
			case "detail_bump":
				layer.detail_bump = self.compile_scalar(arg.value)!;
				self.prog.uses_detail_bump = true;
			case "normal_strength":
				layer.normal_strength = self.compile_scalar(arg.value)!;
				self.prog.uses_normal_strength = true;
			case "normal":
			case "normal_map":
				layer.normal_map = self.compile_color(arg.value)!;
				self.prog.uses_normal_map = true;
			case "normal_flip_y":
				layer.normal_flip_y = self.compile_const_bool_arg(arg.value, "layer(normal_flip_y=...)")!;
			case "emissive":
				layer.color_b = self.compile_color(arg.value)!;
			case "emissive_strength":
				layer.emissive_strength = self.compile_scalar(arg.value)!;
			case "alpha":
				layer.alpha = self.compile_scalar(arg.value)!;
			case "ao":
				layer.ao = self.compile_scalar(arg.value)!;
			case "sheen":
			case "sheen_color":
				layer.sheen_color = self.compile_color(arg.value)!;
				self.prog.uses_sheen = true;
			case "sheen_rough":
			case "sheen_roughness":
				layer.sheen_rough = self.compile_scalar(arg.value)!;
				self.prog.uses_sheen = true;
			case "clearcoat":
				layer.clearcoat = self.compile_scalar(arg.value)!;
				self.prog.uses_clearcoat = true;
			case "clearcoat_rough":
			case "clearcoat_roughness":
				layer.clearcoat_rough = self.compile_scalar(arg.value)!;
				self.prog.uses_clearcoat = true;
			case "clearcoat_bump":
				layer.clearcoat_bump = self.compile_scalar(arg.value)!;
				self.prog.uses_clearcoat = true;
				self.prog.uses_clearcoat_bump = true;
			case "anisotropy":
				layer.anisotropy = self.compile_scalar(arg.value)!;
				self.prog.uses_anisotropy = true;
			case "anisotropy_rot":
			case "anisotropy_rotation":
				layer.anisotropy_rot = self.compile_scalar(arg.value)!;
				self.prog.uses_anisotropy = true;
			case "specular":
			case "specular_factor":
				layer.specular = self.compile_scalar(arg.value)!;
				self.prog.uses_specular = true;
			case "specular_color":
				layer.specular_color = self.compile_color(arg.value)!;
				self.prog.uses_specular = true;
			case "transmission":
				layer.transmission = self.compile_scalar(arg.value)!;
				self.prog.uses_transmission = true;
			case "thickness":
				layer.thickness = self.compile_scalar(arg.value)!;
				self.prog.uses_volume = true;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			case "opacity":
				layer.opacity = self.compile_scalar(arg.value)!;
			case "blend":
				String bstr = self.resolve_string_arg(arg.value, "layer blend")!;
				if (bstr == "height") { layer.use_height_blend = true; }
				else if (bstr == "normal") { layer.use_height_blend = false; }
				else
				{
					self.fail_fmt(self.ast.expr(arg.value), "Unknown layer(blend=...) mode '%s' (expected normal or height)", bstr);
					return TEX_COMPILE_ERROR~;
				}
			case "height_contrast":
				layer.height_contrast = self.compile_scalar(arg.value)!;
			case "height_offset":
				layer.height_offset = self.compile_scalar(arg.value)!;
			case "color_blend":
				String cb = self.resolve_string_arg(arg.value, "layer color_blend")!;
				layer.color_blend = self.parse_blend_mode(self.ast.expr(arg.value), cb)!;
			case "rough_blend":
				String rb = self.resolve_string_arg(arg.value, "layer rough_blend")!;
				layer.rough_blend = self.parse_blend_mode(self.ast.expr(arg.value), rb)!;
			case "height_blend":
				String hb = self.resolve_string_arg(arg.value, "layer height_blend")!;
				layer.height_blend = self.parse_height_blend_mode(self.ast.expr(arg.value), hb)!;
			default:
				self.fail_fmt(e, "Unknown layer() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_mat_blend_stage(
	&self,
	lang::Expr* e,
	lang::CallArg[] args,
	bool is_piped,
	uint dst_mreg)
{
	lang::ExprId base_id = lang::NO_EXPR;
	lang::ExprId other_id = lang::NO_EXPR;
	TexLayer layer = { .kind = MAT_BLEND, .dst_mat_reg = dst_mreg };
	self.prog.is_procedural = true;

	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (!is_piped && pos == 0) { base_id = arg.value; pos++; continue; }
			if ((is_piped && pos == 0) || (!is_piped && pos == 1))
			{
				other_id = arg.value;
				pos++;
				continue;
			}
			self.fail(e, "Too many positional arguments to 'mat_blend'");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "base":
				if (is_piped) { self.fail(e, "mat_blend() already received base material from pipe"); return TEX_COMPILE_ERROR~; }
				base_id = arg.value;
			case "other":
			case "top":
				other_id = arg.value;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			case "opacity":
				layer.opacity = self.compile_scalar(arg.value)!;
			case "blend":
				String bstr = self.resolve_string_arg(arg.value, "mat_blend blend")!;
				if (bstr == "height") { layer.use_height_blend = true; }
				else if (bstr == "normal") { layer.use_height_blend = false; }
				else
				{
					self.fail_fmt(self.ast.expr(arg.value), "Unknown mat_blend(blend=...) mode '%s' (expected normal or height)", bstr);
					return TEX_COMPILE_ERROR~;
				}
			case "height_contrast":
				layer.height_contrast = self.compile_scalar(arg.value)!;
			case "height_offset":
				layer.height_offset = self.compile_scalar(arg.value)!;
			case "color_blend":
				String cb = self.resolve_string_arg(arg.value, "mat_blend color_blend")!;
				layer.color_blend = self.parse_blend_mode(self.ast.expr(arg.value), cb)!;
			case "rough_blend":
				String rb = self.resolve_string_arg(arg.value, "mat_blend rough_blend")!;
				layer.rough_blend = self.parse_blend_mode(self.ast.expr(arg.value), rb)!;
			case "height_blend":
				String hb = self.resolve_string_arg(arg.value, "mat_blend height_blend")!;
				layer.height_blend = self.parse_height_blend_mode(self.ast.expr(arg.value), hb)!;
			default:
				self.fail_fmt(e, "Unknown mat_blend() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}

	if (!is_piped)
	{
		if (base_id == lang::NO_EXPR)
		{
			self.fail(e, "mat_blend() requires a base material");
			return TEX_COMPILE_ERROR~;
		}
		self.compile_material_into(base_id, dst_mreg)!;
	}
	if (other_id == lang::NO_EXPR)
	{
		self.fail(e, "mat_blend() requires an overlay material argument");
		return TEX_COMPILE_ERROR~;
	}

	// Reuse existing register directly when `other` is a local material symbol; otherwise compile into a temp register.
	uint src_mreg = 0;
	bool owns_src = false;
	lang::Expr* oe = self.ast.expr(other_id);
	if (oe.kind == IDENT)
	{
		if (try sym = self.find_sym(oe.name))
		{
			if (sym.kind == SYM_MATERIAL)
			{
				src_mreg = sym.reg;
			}
			else
			{
				owns_src = true;
			}
		}
		else
		{
			owns_src = true;
		}
	}
	else
	{
		owns_src = true;
	}

	if (owns_src)
	{
		src_mreg = self.alloc_mreg(oe)!;
		defer self.free_mreg(src_mreg);
		self.compile_material_into(other_id, src_mreg)!;
		layer.src_mat_reg = src_mreg;
		self.prog.layers.push(layer);
		return;
	}

	layer.src_mat_reg = src_mreg;
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_bump_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = BUMP, .dst_mat_reg = dst_mreg };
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

fn void? TexCompiler.compile_stripe_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = {
		.kind = STRIPE,
		.dst_mat_reg = dst_mreg,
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
			case "axis":              layer.stripe_axis = self.compile_stripe_axis(arg.value)!;
			case "pos":               layer.param_a = self.compile_scalar(arg.value)!;
			case "width":             layer.param_b = self.compile_scalar(arg.value)!;
			case "soft":              layer.param_c = self.compile_scalar(arg.value)!;
			case "color":             layer.color_a = self.compile_color(arg.value)!;
			case "rough":
			case "roughness":         layer.rough_a = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":          layer.metal = self.compile_scalar(arg.value)!;
			case "bump":              layer.bump = self.compile_scalar(arg.value)!;
			case "emissive":          layer.color_b = self.compile_color(arg.value)!;
			case "emissive_strength": layer.emissive_strength = self.compile_scalar(arg.value)!;
			case "alpha":             layer.alpha = self.compile_scalar(arg.value)!;
			case "mask":              layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown stripe() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_weave_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = WEAVE, .dst_mat_reg = dst_mreg };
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
			case "scale":     layer.scale = self.compile_scalar(arg.value)!;
			case "color_a":   layer.color_a = self.compile_color(arg.value)!;
			case "color_b":   layer.color_b = self.compile_color(arg.value)!;
			case "rough_a":   layer.rough_a = self.compile_scalar(arg.value)!;
			case "rough_b":   layer.rough_b = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":  layer.metal = self.compile_scalar(arg.value)!;
			case "bump":      layer.bump = self.compile_scalar(arg.value)!;
			case "mask":      layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown weave() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_checker_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = CHECKER, .dst_mat_reg = dst_mreg };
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
			case "scale":     layer.scale = self.compile_scalar(arg.value)!;
			case "color_a":   layer.color_a = self.compile_color(arg.value)!;
			case "color_b":   layer.color_b = self.compile_color(arg.value)!;
			case "rough":
			case "roughness":
			case "rough_a":   layer.rough_a = self.compile_scalar(arg.value)!;
			case "rough_b":   layer.rough_b = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":  layer.metal = self.compile_scalar(arg.value)!;
			case "bump":      layer.bump = self.compile_scalar(arg.value)!;
			case "mask":      layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown checker() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_bricks_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = BRICKS, .dst_mat_reg = dst_mreg };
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
			case "scale":        layer.scale = self.compile_scalar(arg.value)!;
			case "mortar":       layer.param_a = self.compile_scalar(arg.value)!;
			case "color":        layer.color_a = self.compile_color(arg.value)!;
			case "mortar_color": layer.color_b = self.compile_color(arg.value)!;
			case "rough":
			case "roughness":    layer.rough_a = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":     layer.metal = self.compile_scalar(arg.value)!;
			case "bump":         layer.bump = self.compile_scalar(arg.value)!;
			case "vary":         layer.vary = self.compile_scalar(arg.value)!;
			case "mask":         layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown bricks() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_hex_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = HEX, .dst_mat_reg = dst_mreg };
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
			case "scale":     layer.scale = self.compile_scalar(arg.value)!;
			case "gap":       layer.param_a = self.compile_scalar(arg.value)!;
			case "color":     layer.color_a = self.compile_color(arg.value)!;
			case "gap_color": layer.color_b = self.compile_color(arg.value)!;
			case "rough":
			case "roughness": layer.rough_a = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":  layer.metal = self.compile_scalar(arg.value)!;
			case "bump":      layer.bump = self.compile_scalar(arg.value)!;
			case "mask":      layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown hex() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_panel_lines_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = PANEL_LINES, .dst_mat_reg = dst_mreg };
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
			case "scale":     layer.scale = self.compile_scalar(arg.value)!;
			case "width":     layer.param_a = self.compile_scalar(arg.value)!;
			case "depth":
			case "bump":      layer.bump = self.compile_scalar(arg.value)!;
			case "color":     layer.color_a = self.compile_color(arg.value)!;
			case "rough":
			case "roughness": layer.rough_a = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":  layer.metal = self.compile_scalar(arg.value)!;
			case "vary":      layer.vary = self.compile_scalar(arg.value)!;
			case "mask":      layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown panel_lines() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_emissive_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = EMISSIVE, .dst_mat_reg = dst_mreg };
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
			case "color":             layer.color_a = self.compile_color(arg.value)!;
			case "strength":
			case "emissive_strength": layer.emissive_strength = self.compile_scalar(arg.value)!;
			case "mask":              layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown emissive() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_alpha_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = ALPHA, .dst_mat_reg = dst_mreg };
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
			case "value": layer.alpha = self.compile_scalar(arg.value)!;
			case "mask":  layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown alpha() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_sheen_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = SHEEN, .dst_mat_reg = dst_mreg };
	self.prog.uses_sheen = true;
	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: layer.sheen_color = self.compile_color(arg.value)!;
				case 1: layer.sheen_rough = self.compile_scalar(arg.value)!;
				default:
					self.fail(e, "sheen() accepts at most 2 positional arguments (color, rough)");
					return TEX_COMPILE_ERROR~;
			}
			pos++;
			continue;
		}
		switch (arg.name)
		{
			case "color":
			case "sheen_color":
				layer.sheen_color = self.compile_color(arg.value)!;
			case "rough":
			case "roughness":
			case "sheen_rough":
			case "sheen_roughness":
				layer.sheen_rough = self.compile_scalar(arg.value)!;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown sheen() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	if (!layer.sheen_color.valid && !layer.sheen_rough.valid)
	{
		self.fail(e, "sheen() requires at least a color or roughness");
		return TEX_COMPILE_ERROR~;
	}
	if (layer.sheen_color.is_dynamic
		|| (layer.sheen_rough.valid && !layer.sheen_rough.is_const)
		|| (layer.mask.valid && !layer.mask.is_const))
	{
		self.prog.is_procedural = true;
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_clearcoat_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = CLEARCOAT, .dst_mat_reg = dst_mreg };
	self.prog.uses_clearcoat = true;
	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: layer.clearcoat = self.compile_scalar(arg.value)!;
				case 1: layer.clearcoat_rough = self.compile_scalar(arg.value)!;
				default:
					self.fail(e, "clearcoat() accepts at most 2 positional arguments (factor, rough)");
					return TEX_COMPILE_ERROR~;
			}
			pos++;
			continue;
		}
		switch (arg.name)
		{
			case "factor":
			case "clearcoat":
				layer.clearcoat = self.compile_scalar(arg.value)!;
			case "rough":
			case "roughness":
			case "clearcoat_rough":
			case "clearcoat_roughness":
				layer.clearcoat_rough = self.compile_scalar(arg.value)!;
			case "bump":
			case "clearcoat_bump":
				layer.clearcoat_bump = self.compile_scalar(arg.value)!;
				self.prog.uses_clearcoat_bump = true;
				self.prog.is_procedural = true;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown clearcoat() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	if ((layer.clearcoat.valid && !layer.clearcoat.is_const)
		|| (layer.clearcoat_rough.valid && !layer.clearcoat_rough.is_const)
		|| (layer.clearcoat_bump.valid && !layer.clearcoat_bump.is_const)
		|| (layer.mask.valid && !layer.mask.is_const))
	{
		self.prog.is_procedural = true;
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_ior_stage(&self, lang::Expr* e, lang::CallArg[] args)
{
	bool has_val = false;
	float val = 1.5f;
	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (pos > 0 || has_val)
			{
				self.fail(e, "ior() accepts 1 argument (value)");
				return TEX_COMPILE_ERROR~;
			}
			val = self.compile_const_ior_arg(arg.value, "ior()")!;
			has_val = true;
			pos++;
			continue;
		}
		switch (arg.name)
		{
			case "value":
			case "ior":
				if (has_val)
				{
					self.fail(e, "ior() received duplicate value argument");
					return TEX_COMPILE_ERROR~;
				}
				val = self.compile_const_ior_arg(arg.value, "ior()")!;
				has_val = true;
			default:
				self.fail_fmt(e, "Unknown ior() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	if (!has_val)
	{
		self.fail(e, "ior() requires a value >= 1.0");
		return TEX_COMPILE_ERROR~;
	}
	self.prog.has_ior = true;
	self.prog.ior = val;
	self.has_ior_set = true;
}

fn void? TexCompiler.compile_unlit_stage(&self, lang::Expr* e, lang::CallArg[] args)
{
	bool has_val = false;
	bool val = true;
	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (pos > 0 || has_val)
			{
				self.fail(e, "unlit() accepts at most 1 argument (boolean)");
				return TEX_COMPILE_ERROR~;
			}
			val = self.compile_const_bool_arg(arg.value, "unlit()")!;
			has_val = true;
			pos++;
			continue;
		}
		switch (arg.name)
		{
			case "value":
			case "unlit":
				if (has_val)
				{
					self.fail(e, "unlit() received duplicate value argument");
					return TEX_COMPILE_ERROR~;
				}
				val = self.compile_const_bool_arg(arg.value, "unlit()")!;
				has_val = true;
			default:
				self.fail_fmt(e, "Unknown unlit() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.unlit = val;
	self.has_unlit_set = true;
}

fn void? TexCompiler.compile_anisotropy_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = ANISOTROPY, .dst_mat_reg = dst_mreg };
	self.prog.uses_anisotropy = true;
	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: layer.anisotropy = self.compile_scalar(arg.value)!;
				case 1: layer.anisotropy_rot = self.compile_scalar(arg.value)!;
				default:
					self.fail(e, "anisotropy() accepts at most 2 positional arguments (strength, rot)");
					return TEX_COMPILE_ERROR~;
			}
			pos++;
			continue;
		}
		switch (arg.name)
		{
			case "strength":
			case "anisotropy":
				layer.anisotropy = self.compile_scalar(arg.value)!;
			case "rot":
			case "rotation":
			case "anisotropy_rot":
			case "anisotropy_rotation":
				layer.anisotropy_rot = self.compile_scalar(arg.value)!;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown anisotropy() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	if ((layer.anisotropy.valid && !layer.anisotropy.is_const)
		|| (layer.anisotropy_rot.valid && !layer.anisotropy_rot.is_const)
		|| (layer.mask.valid && !layer.mask.is_const))
	{
		self.prog.is_procedural = true;
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_specular_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = SPECULAR, .dst_mat_reg = dst_mreg };
	bool has_ior = false;
	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: layer.specular = self.compile_scalar(arg.value)!;
				case 1: layer.specular_color = self.compile_color(arg.value)!;
				default:
					self.fail(e, "specular() accepts at most 2 positional arguments (factor, color)");
					return TEX_COMPILE_ERROR~;
			}
			pos++;
			continue;
		}
		switch (arg.name)
		{
			case "factor":
			case "specular":
			case "specular_factor":
				layer.specular = self.compile_scalar(arg.value)!;
			case "color":
			case "specular_color":
				layer.specular_color = self.compile_color(arg.value)!;
			case "ior":
				self.prog.ior = self.compile_const_ior_arg(arg.value, "specular(ior=...)")!;
				self.prog.has_ior = true;
				self.has_ior_set = true;
				has_ior = true;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown specular() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	if ((layer.specular.valid && !layer.specular.is_const)
		|| layer.specular_color.is_dynamic
		|| (layer.mask.valid && !layer.mask.is_const))
	{
		self.prog.is_procedural = true;
	}
	if (layer.specular.valid || layer.specular_color.valid || !has_ior)
	{
		self.prog.uses_specular = true;
		self.prog.layers.push(layer);
	}
}

fn void? TexCompiler.compile_transmission_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = TRANSMISSION, .dst_mat_reg = dst_mreg };
	self.prog.uses_transmission = true;
	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (pos > 0)
			{
				self.fail(e, "transmission() accepts at most 1 positional argument (factor)");
				return TEX_COMPILE_ERROR~;
			}
			layer.transmission = self.compile_scalar(arg.value)!;
			pos++;
			continue;
		}
		switch (arg.name)
		{
			case "factor":
			case "transmission":
				layer.transmission = self.compile_scalar(arg.value)!;
			case "ior":
				self.prog.ior = self.compile_const_ior_arg(arg.value, "transmission(ior=...)")!;
				self.prog.has_ior = true;
				self.has_ior_set = true;
			case "thickness":
				layer.thickness = self.compile_scalar(arg.value)!;
				self.prog.uses_volume = true;
			case "attenuation_color":
				self.prog.attenuation_color = self.compile_const_color_arg(arg.value, "transmission(attenuation_color=...)")!;
				self.prog.uses_volume = true;
				self.prog.has_attenuation = true;
				self.has_attenuation_set = true;
			case "attenuation_dist":
			case "attenuation_distance":
				self.prog.attenuation_distance = self.compile_const_pos_float_arg(arg.value, "transmission(attenuation_distance=...)")!;
				self.prog.uses_volume = true;
				self.prog.has_attenuation = true;
				self.has_attenuation_set = true;
			case "dispersion":
				self.prog.dispersion = self.compile_const_nonneg_float_arg(arg.value, "transmission(dispersion=...)")!;
				self.has_dispersion_set = true;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown transmission() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	if ((layer.transmission.valid && !layer.transmission.is_const)
		|| (layer.thickness.valid && !layer.thickness.is_const)
		|| (layer.mask.valid && !layer.mask.is_const))
	{
		self.prog.is_procedural = true;
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_volume_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = VOLUME, .dst_mat_reg = dst_mreg };
	self.prog.uses_volume = true;
	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (pos > 0)
			{
				self.fail(e, "volume() accepts at most 1 positional argument (thickness)");
				return TEX_COMPILE_ERROR~;
			}
			layer.thickness = self.compile_scalar(arg.value)!;
			pos++;
			continue;
		}
		switch (arg.name)
		{
			case "thickness":
				layer.thickness = self.compile_scalar(arg.value)!;
			case "attenuation_color":
			case "color":
				self.prog.attenuation_color = self.compile_const_color_arg(arg.value, "volume(attenuation_color=...)")!;
				self.prog.has_attenuation = true;
				self.has_attenuation_set = true;
			case "attenuation_dist":
			case "attenuation_distance":
			case "distance":
				self.prog.attenuation_distance = self.compile_const_pos_float_arg(arg.value, "volume(attenuation_distance=...)")!;
				self.prog.has_attenuation = true;
				self.has_attenuation_set = true;
			case "dispersion":
				self.prog.dispersion = self.compile_const_nonneg_float_arg(arg.value, "volume(dispersion=...)")!;
				self.has_dispersion_set = true;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown volume() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	if ((layer.thickness.valid && !layer.thickness.is_const)
		|| (layer.mask.valid && !layer.mask.is_const))
	{
		self.prog.is_procedural = true;
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_dispersion_stage(&self, lang::Expr* e, lang::CallArg[] args)
{
	bool has_val = false;
	float val = 0.0f;
	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (pos > 0 || has_val)
			{
				self.fail(e, "dispersion() accepts 1 argument (value)");
				return TEX_COMPILE_ERROR~;
			}
			val = self.compile_const_nonneg_float_arg(arg.value, "dispersion()")!;
			has_val = true;
			pos++;
			continue;
		}
		switch (arg.name)
		{
			case "value":
			case "dispersion":
				if (has_val)
				{
					self.fail(e, "dispersion() received duplicate value argument");
					return TEX_COMPILE_ERROR~;
				}
				val = self.compile_const_nonneg_float_arg(arg.value, "dispersion()")!;
				has_val = true;
			default:
				self.fail_fmt(e, "Unknown dispersion() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	if (!has_val)
	{
		self.fail(e, "dispersion() requires a value >= 0");
		return TEX_COMPILE_ERROR~;
	}
	self.prog.dispersion = val;
	self.has_dispersion_set = true;
}

fn void? TexCompiler.compile_image_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = IMAGE, .dst_mat_reg = dst_mreg };
	String img_path = "";
	bool has_path = false;
	lang::Expr* path_expr = e;
	uint layer_idx = 0;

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
			img_path = self.resolve_string_arg(arg.value, "image() path")!;
			path_expr = self.ast.expr(arg.value);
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
			case "scale":     layer.scale = self.compile_scalar(arg.value)!;
			case "strength":  layer.strength = self.compile_scalar(arg.value)!;
			case "rough":
			case "roughness": layer.rough_a = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":  layer.metal = self.compile_scalar(arg.value)!;
			case "bump":      layer.bump = self.compile_scalar(arg.value)!;
			case "mask":      layer.mask = self.compile_scalar(arg.value)!;
			case "mode":
				String mstr = self.resolve_string_arg(arg.value, "image() mode")!;
				layer.image_mode = self.parse_image_mode(self.ast.expr(arg.value), mstr)!;
			case "layer":
				layer_idx = self.compile_const_layer_arg(arg.value, "image()")!;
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

	int img_idx = self.load_tex_image_cached(path_expr, img_path, layer_idx)!;
	layer.image_idx = (sz)img_idx;
	if (layer.image_mode == 1) self.prog.uses_uv_images = true;
	self.prog.is_procedural = true;
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_decal_proj_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = DECAL_PROJ, .dst_mat_reg = dst_mreg };
	DecalProjArgs da = default_decal_proj_args();
	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.bind_decal_pos_arg(e, &da, pos, arg.value)!;
			pos++;
			continue;
		}
		if (self.try_bind_decal_common_arg(e, &da, arg, false)!) continue;
		switch (arg.name)
		{
			case "color":           layer.color_a = self.compile_color(arg.value)!;
			case "rough":
			case "roughness":       layer.rough_a = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":        layer.metal = self.compile_scalar(arg.value)!;
			case "bump":            layer.bump = self.compile_scalar(arg.value)!;
			case "height_map":
			case "depth_map":
			case "relief_map":      da.height_map_id = arg.value;
			case "mid":
			case "height_mid":      layer.height_mid = self.compile_scalar(arg.value)!;
			case "height_strength":
			case "relief":          layer.height_strength = self.compile_scalar(arg.value)!;
			case "cavity_strength": layer.cavity_strength = self.compile_scalar(arg.value)!;
			case "normal_map":      da.normal_map_id = arg.value;
			case "normal_strength":
				layer.normal_strength = self.compile_scalar(arg.value)!;
				self.prog.uses_normal_strength = true;
			case "normal_flip_y":
				layer.normal_flip_y = self.compile_const_bool_arg(arg.value, "decal_proj(normal_flip_y=...)")!;
			case "detail":
			case "detail_bump":
				layer.detail_bump = self.compile_scalar(arg.value)!;
				self.prog.uses_detail_bump = true;
			case "ao":              layer.ao = self.compile_scalar(arg.value)!;
			case "clearcoat":
				layer.clearcoat = self.compile_scalar(arg.value)!;
				self.prog.uses_clearcoat = true;
			case "clearcoat_rough":
			case "clearcoat_roughness":
				layer.clearcoat_rough = self.compile_scalar(arg.value)!;
				self.prog.uses_clearcoat = true;
			case "emissive":        layer.color_b = self.compile_color(arg.value)!;
			case "emissive_strength":
				layer.emissive_strength = self.compile_scalar(arg.value)!;
			case "opacity":         layer.opacity = self.compile_scalar(arg.value)!;
			case "mask":            layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown decal_proj() stage argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}

	int didx = self.compile_decal_desc(e, &da, 2)!;
	layer.decal_idx = didx;
	self.prog.is_procedural = true;
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_double_sided_stage(&self, lang::Expr* e, lang::CallArg[] args)
{
	bool val = true;
	bool has_val = false;
	foreach (i, arg : args)
	{
		if (arg.name.len == 0)
		{
			if (i > 0 || has_val)
			{
				self.fail(e, "double_sided() accepts at most 1 argument (value)");
				return TEX_COMPILE_ERROR~;
			}
			val = self.compile_const_bool_arg(arg.value, "double_sided()")!;
			has_val = true;
			continue;
		}
		if (arg.name == "value" || arg.name == "double_sided")
		{
			val = self.compile_const_bool_arg(arg.value, "double_sided()")!;
			has_val = true;
		}
		else
		{
			self.fail_fmt(e, "Unknown double_sided() argument '%s'", arg.name);
			return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.double_sided = val;
	self.has_double_sided_set = true;
}

fn TexColorVal TexCompiler.emit_img_color_val(&self, int img_idx, int mode, float scale, bool flip_y, bool has_alpha)
{
	sz base = self.prog.code.len();
	self.prog.code.push({ .op = PUSH_CONST, .imm = scale });
	self.prog.code.push({ .op = SAMPLE_IMAGE_COLOR, .target = img_idx, .aux = (mode & 1) | (flip_y ? 2 : 0) });
	return {
		.valid = true,
		.is_dynamic = true,
		.has_alpha = has_alpha,
		.expr = {
			.valid = true,
			.is_const = false,
			.start = (uint)base,
			.len = 2,
		},
	};
}

fn TexExprRef TexCompiler.emit_img_scalar_ref(&self, int img_idx, int mode, float scale, int chan)
{
	sz base = self.prog.code.len();
	self.prog.code.push({ .op = PUSH_CONST, .imm = scale });
	self.prog.code.push({ .op = SAMPLE_IMAGE_GRAY, .target = img_idx, .aux = ((mode & 1) << 3) | (chan & 7) });
	return {
		.valid = true,
		.is_const = false,
		.start = (uint)base,
		.len = 2,
	};
}

fn void? TexCompiler.compile_load_mat_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	lang::ExprId path_id = lang::NO_EXPR;
	lang::ExprId albedo_id = lang::NO_EXPR;
	lang::ExprId normal_id = lang::NO_EXPR;
	lang::ExprId orm_id = lang::NO_EXPR;
	lang::ExprId rough_id = lang::NO_EXPR;
	lang::ExprId metal_id = lang::NO_EXPR;
	lang::ExprId ao_id = lang::NO_EXPR;
	lang::ExprId height_id = lang::NO_EXPR;
	lang::ExprId emissive_id = lang::NO_EXPR;

	int sample_mode = 1; // UV mode by default for pre-made materials
	uint default_layer = 0;
	bool normal_flip_y = false;
	float normal_strength = 1.0f;
	bool has_normal_strength = false;
	float emissive_strength = 1.0f;
	float alpha_override = 1.0f;
	bool has_alpha_override = false;
	bool explicit_tileable = false;
	bool tileable_val = true;
	bool has_scale_kw = false;
	Vec2f scale_kw = { 1.0f, 1.0f };
	bool has_tint = false;
	Vec3f tint_srgb = { 1.0f, 1.0f, 1.0f };
	float bump_distance = 0.0f;
	float bump_strength = 1.0f;

	foreach (i, arg : args)
	{
		String k = arg.name;
		if (k.len == 0)
		{
			if (i == 0 && path_id == lang::NO_EXPR)
			{
				path_id = arg.value;
				continue;
			}
			self.fail(e, "load_mat() accepts at most one positional argument (path)");
			return TEX_COMPILE_ERROR~;
		}
		switch (k)
		{
			case "path":      path_id = arg.value;
			case "albedo":
			case "basecolor": albedo_id = arg.value;
			case "tint":
				tint_srgb = self.compile_const_color_arg(arg.value, "load_mat(tint=...)")!;
				has_tint = true;
			case "color":
				String maybe_path;
				if (self.try_resolve_string_arg(arg.value, &maybe_path)
					&& !(maybe_path.len > 0 && maybe_path[0] == '#'))
				{
					albedo_id = arg.value;
				}
				else
				{
					tint_srgb = self.compile_const_color_arg(arg.value, "load_mat(color=...)")!;
					has_tint = true;
				}
			case "normal":
			case "normal_map": normal_id = arg.value;
			case "orm":       orm_id = arg.value;
			case "rough":
			case "roughness": rough_id = arg.value;
			case "metal":
			case "metallic":  metal_id = arg.value;
			case "ao":
			case "occlusion": ao_id = arg.value;
			case "height":    height_id = arg.value;
			case "bump_distance":
			case "height_scale":
				bump_distance = self.compile_const_nonneg_float_arg(arg.value, "load_mat(bump_distance=...)")!;
			case "bump_strength":
				bump_strength = self.compile_const_nonneg_float_arg(arg.value, "load_mat(bump_strength=...)")!;
			case "emissive":  emissive_id = arg.value;
			case "layer":
				default_layer = self.compile_const_layer_arg(arg.value, "load_mat()")!;
			case "mode":
				String mstr = self.resolve_string_arg(arg.value, "load_mat() mode")!;
				sample_mode = self.parse_image_mode(self.ast.expr(arg.value), mstr)!;
			case "scale":
			case "uv_scale":
				scale_kw = self.compile_const_vec2_arg(arg.value, "load_mat(uv_scale=...)", allow_scalar: true, reject_zero: true)!;
				has_scale_kw = true;
				self.prog.uv_scale = scale_kw;
				self.prog.has_uv_scale = true;
				self.has_uv_scale_set = true;
			case "uv_offset":
				self.prog.uv_offset = self.compile_const_vec2_arg(arg.value, "load_mat(uv_offset=...)", allow_scalar: false, reject_zero: false)!;
				self.has_uv_offset_set = true;
			case "uv_rot":
				self.prog.uv_rot = self.compile_const_deg_arg(arg.value, "load_mat(uv_rot=...)")!;
				self.has_uv_rot_set = true;
			case "tileable":
				tileable_val = self.compile_const_bool_arg(arg.value, "load_mat(tileable=...)")!;
				explicit_tileable = true;
			case "normal_flip_y":
				normal_flip_y = self.compile_const_bool_arg(arg.value, "load_mat(normal_flip_y=...)")!;
			case "normal_strength":
				TexExprRef nsr = self.compile_scalar(arg.value)!;
				if (!nsr.is_const || !math::is_finite(nsr.const_val) || nsr.const_val < 0.0f)
				{
					self.fail(self.ast.expr(arg.value), "load_mat(normal_strength=...) must be a constant number >= 0");
					return TEX_COMPILE_ERROR~;
				}
				normal_strength = math::clamp(nsr.const_val, 0.0f, 8.0f);
				has_normal_strength = true;
			case "emissive_strength":
				emissive_strength = self.compile_const_nonneg_float_arg(arg.value, "load_mat(emissive_strength=...)")!;
			case "alpha":
				TexExprRef ar = self.compile_scalar(arg.value)!;
				if (!ar.is_const || !math::is_finite(ar.const_val))
				{
					self.fail(self.ast.expr(arg.value), "load_mat(alpha=...) must be a constant number in 0..1");
					return TEX_COMPILE_ERROR~;
				}
				alpha_override = math::clamp(ar.const_val, 0.0f, 1.0f);
				has_alpha_override = true;
			case "double_sided":
				self.prog.double_sided = self.compile_const_bool_arg(arg.value, "load_mat(double_sided=...)")!;
				self.has_double_sided_set = true;
			case "ior":
				self.prog.ior = self.compile_const_ior_arg(arg.value, "load_mat(ior=...)")!;
				self.prog.has_ior = true;
				self.has_ior_set = true;
			case "unlit":
				self.prog.unlit = self.compile_const_bool_arg(arg.value, "load_mat(unlit=...)")!;
				self.has_unlit_set = true;
			case "ktx":
				String ktx_str = self.resolve_string_arg(arg.value, "load_mat(ktx=...)")!;
				self.prog.ktx_hint = self.parse_ktx_hint(self.ast.expr(arg.value), ktx_str)!;
				self.has_ktx_hint_set = true;
			default:
				self.fail_fmt(e, "Unknown load_mat() argument '%s'", k);
				return TEX_COMPILE_ERROR~;
		}
	}

	int albedo_img = -1;
	bool albedo_has_alpha = true;
	int normal_img = -1;
	int orm_img = -1;
	int ao_img = -1;
	int ao_chan = 0;
	int rough_img = -1;
	int rough_chan = 0;
	int metal_img = -1;
	int metal_chan = 0;
	int height_img = -1;
	int height_chan = 0;
	int emissive_img = -1;
	float rough_factor = 0.55f;
	float metal_factor = 0.0f;
	float ao_factor = 1.0f;
	bool rough_scalar_override = false;
	bool metal_scalar_override = false;
	bool ao_scalar_override = false;
	bool from_packed_layers = false;

	if (path_id != lang::NO_EXPR)
	{
		String raw_path = self.resolve_string_arg(path_id, "load_mat path")!;
		lang::Expr* pe = self.ast.expr(path_id);
		DString resolved;
		resolved.init(self.prog.allocator, 128);
		defer resolved.free();
		self.resolve_image_path(pe, raw_path, &resolved, allow_dir: true)!;
		String res_s = resolved.str_view();

		if (file::is_dir(res_s))
		{
			FolderPbrMaps fmaps = discover_folder_pbr_maps(res_s, self.prog.allocator);
			defer fmaps.free();
			if (fmaps.albedo.len == 0 && fmaps.normal.len == 0 && fmaps.orm.len == 0
				&& fmaps.rough.len == 0 && fmaps.metal.len == 0 && fmaps.ao.len == 0
				&& fmaps.height.len == 0 && fmaps.emissive.len == 0)
			{
				self.fail_fmt(pe, "No PBR texture maps found in directory '%s'", raw_path);
				return TEX_COMPILE_ERROR~;
			}
			if (fmaps.albedo.len > 0) albedo_img = self.load_tex_image_from_resolved(pe, fmaps.albedo, fmaps.albedo, 0)!;
			if (fmaps.normal.len > 0) normal_img = self.load_tex_image_from_resolved(pe, fmaps.normal, fmaps.normal, 0)!;
			if (fmaps.orm.len > 0) orm_img = self.load_tex_image_from_resolved(pe, fmaps.orm, fmaps.orm, 0)!;
			if (fmaps.rough.len > 0) rough_img = self.load_tex_image_from_resolved(pe, fmaps.rough, fmaps.rough, 0)!;
			if (fmaps.metal.len > 0) metal_img = self.load_tex_image_from_resolved(pe, fmaps.metal, fmaps.metal, 0)!;
			if (fmaps.ao.len > 0) ao_img = self.load_tex_image_from_resolved(pe, fmaps.ao, fmaps.ao, 0)!;
			if (fmaps.height.len > 0) height_img = self.load_tex_image_from_resolved(pe, fmaps.height, fmaps.height, 0)!;
			if (fmaps.emissive.len > 0) emissive_img = self.load_tex_image_from_resolved(pe, fmaps.emissive, fmaps.emissive, 0)!;
		}
		else
		{
			char[]? raw_bytes = file::load(self.prog.allocator, res_s);
			if (catch raw_bytes)
			{
				self.fail_fmt(pe, "Cannot read image '%s'", raw_path);
				return TEX_COMPILE_ERROR~;
			}
			defer alloc::free(self.prog.allocator, raw_bytes);

			KtxLayerLayout klayout;
			if (is_ktx2_bytes(raw_bytes))
			{
				@pool()
				{
					if (try kv = read_ktx2_kv_string(raw_bytes, "three.layers", tmem))
					{
						klayout = parse_three_layers_layout(kv);
					}
				};
			}

			if (klayout.valid)
			{
				from_packed_layers = true;
				albedo_has_alpha = klayout.albedo_has_alpha;
				if (klayout.albedo.valid)
				{
					albedo_img = self.load_tex_image_from_resolved(pe, raw_path, res_s, klayout.albedo.layer, raw_bytes)!;
				}
				if (klayout.normal.valid)
				{
					normal_img = self.load_tex_image_from_resolved(pe, raw_path, res_s, klayout.normal.layer, raw_bytes)!;
				}
				if (klayout.orm.valid)
				{
					orm_img = self.load_tex_image_from_resolved(pe, raw_path, res_s, klayout.orm.layer, raw_bytes)!;
				}
				if (klayout.ao.valid)
				{
					ao_img = self.load_tex_image_from_resolved(pe, raw_path, res_s, klayout.ao.layer, raw_bytes)!;
					ao_chan = klayout.ao.chan;
				}
				if (klayout.rough.valid)
				{
					rough_img = self.load_tex_image_from_resolved(pe, raw_path, res_s, klayout.rough.layer, raw_bytes)!;
					rough_chan = klayout.rough.chan;
				}
				if (klayout.metal.valid)
				{
					metal_img = self.load_tex_image_from_resolved(pe, raw_path, res_s, klayout.metal.layer, raw_bytes)!;
					metal_chan = klayout.metal.chan;
				}
				if (klayout.height.valid)
				{
					height_img = self.load_tex_image_from_resolved(pe, raw_path, res_s, klayout.height.layer, raw_bytes)!;
					height_chan = klayout.height.chan;
				}
				if (klayout.emissive.valid)
				{
					emissive_img = self.load_tex_image_from_resolved(pe, raw_path, res_s, klayout.emissive.layer, raw_bytes)!;
				}
			}
			else
			{
				albedo_img = self.load_tex_image_from_resolved(pe, raw_path, res_s, default_layer, raw_bytes)!;
			}
		}
	}

	if (albedo_id != lang::NO_EXPR)
	{
		String p = self.resolve_string_arg(albedo_id, "load_mat albedo")!;
		albedo_img = self.load_tex_image_cached(self.ast.expr(albedo_id), p, 0)!;
		albedo_has_alpha = true;
	}
	if (normal_id != lang::NO_EXPR)
	{
		String p = self.resolve_string_arg(normal_id, "load_mat normal")!;
		normal_img = self.load_tex_image_cached(self.ast.expr(normal_id), p, 0)!;
	}
	if (orm_id != lang::NO_EXPR)
	{
		String p = self.resolve_string_arg(orm_id, "load_mat orm")!;
		orm_img = self.load_tex_image_cached(self.ast.expr(orm_id), p, 0)!;
	}
	if (rough_id != lang::NO_EXPR)
	{
		String p;
		if (self.try_resolve_string_arg(rough_id, &p))
		{
			rough_img = self.load_tex_image_cached(self.ast.expr(rough_id), p, 0)!;
			rough_chan = 0;
		}
		else
		{
			TexExprRef r = self.compile_scalar(rough_id)!;
			if (!r.is_const || !math::is_finite(r.const_val))
			{
				self.fail(self.ast.expr(rough_id), "load_mat(rough=...) must be a texture path or constant number");
				return TEX_COMPILE_ERROR~;
			}
			rough_factor = math::clamp(r.const_val, 0.02f, 1.0f);
			rough_img = -1;
			rough_scalar_override = true;
		}
	}
	if (metal_id != lang::NO_EXPR)
	{
		String p;
		if (self.try_resolve_string_arg(metal_id, &p))
		{
			metal_img = self.load_tex_image_cached(self.ast.expr(metal_id), p, 0)!;
			metal_chan = 0;
		}
		else
		{
			TexExprRef r = self.compile_scalar(metal_id)!;
			if (!r.is_const || !math::is_finite(r.const_val))
			{
				self.fail(self.ast.expr(metal_id), "load_mat(metal=...) must be a texture path or constant number");
				return TEX_COMPILE_ERROR~;
			}
			metal_factor = math::clamp(r.const_val, 0.0f, 1.0f);
			metal_img = -1;
			metal_scalar_override = true;
		}
	}
	if (ao_id != lang::NO_EXPR)
	{
		String p;
		if (self.try_resolve_string_arg(ao_id, &p))
		{
			ao_img = self.load_tex_image_cached(self.ast.expr(ao_id), p, 0)!;
			ao_chan = 0;
		}
		else
		{
			TexExprRef r = self.compile_scalar(ao_id)!;
			if (!r.is_const || !math::is_finite(r.const_val))
			{
				self.fail(self.ast.expr(ao_id), "load_mat(ao=...) must be a texture path or constant number");
				return TEX_COMPILE_ERROR~;
			}
			ao_factor = math::clamp(r.const_val, 0.0f, 1.0f);
			ao_img = -1;
			ao_scalar_override = true;
		}
	}
	if (orm_img >= 0 && (rough_scalar_override || metal_scalar_override || ao_scalar_override))
	{
		// Split non-overridden channels out of the packed ORM map so scalar overrides take effect.
		if (ao_img < 0 && !ao_scalar_override) { ao_img = orm_img; ao_chan = 1; }
		if (rough_img < 0 && !rough_scalar_override) { rough_img = orm_img; rough_chan = 2; }
		if (metal_img < 0 && !metal_scalar_override) { metal_img = orm_img; metal_chan = 3; }
		orm_img = -1;
	}
	if (height_id != lang::NO_EXPR)
	{
		String p = self.resolve_string_arg(height_id, "load_mat height")!;
		height_img = self.load_tex_image_cached(self.ast.expr(height_id), p, 0)!;
		height_chan = 0;
	}
	if (emissive_id != lang::NO_EXPR)
	{
		String p = self.resolve_string_arg(emissive_id, "load_mat emissive")!;
		emissive_img = self.load_tex_image_cached(self.ast.expr(emissive_id), p, 0)!;
	}

	if (albedo_img < 0 && normal_img < 0 && orm_img < 0 && rough_img < 0
		&& metal_img < 0 && ao_img < 0 && height_img < 0 && emissive_img < 0)
	{
		self.fail(e, "load_mat() requires a path, directory, or at least one texture map (albedo, normal, orm, rough, metal, ao, height, emissive)");
		return TEX_COMPILE_ERROR~;
	}

	// Triplanar mode samples directly with `scale_kw.x`; UV mode applies `uv_scale` via KHR_texture_transform / src_uv.
	float vm_scale = (sample_mode == 0 && has_scale_kw) ? scale_kw.x : 1.0f;

	TexLayer layer = { .kind = BASE_PBR, .dst_mat_reg = dst_mreg };
	if (albedo_img >= 0)
	{
		if (has_tint)
		{
			sz base = self.prog.code.len();
			self.prog.code.push({ .op = PUSH_CONST, .imm = vm_scale });
			self.prog.code.push({ .op = SAMPLE_IMAGE_COLOR, .target = albedo_img, .aux = (sample_mode & 1) });
			int cidx = (int)self.prog.const_colors.len();
			self.prog.const_colors.push({ tint_srgb.x, tint_srgb.y, tint_srgb.z, 1.0f });
			self.prog.code.push({ .op = PUSH_COLOR, .target = cidx });
			self.prog.code.push({ .op = PUSH_CONST, .imm = 1.0f });
			self.prog.code.push({ .op = BLEND_COLOR, .target = (int)TexBlendMode.MULTIPLY.ordinal });
			layer.color_a = {
				.valid = true,
				.is_dynamic = true,
				.has_alpha = albedo_has_alpha && !has_alpha_override,
				.expr = {
					.valid = true,
					.is_const = false,
					.start = (uint)base,
					.len = 5,
				},
			};
		}
		else
		{
			layer.color_a = self.emit_img_color_val(albedo_img, sample_mode, vm_scale, false, albedo_has_alpha && !has_alpha_override);
		}
	}
	else
	{
		layer.color_a = {
			.valid = true,
			.const_color = has_tint
				? (Vec4f){ tint_srgb.x, tint_srgb.y, tint_srgb.z, 1.0f }
				: (Vec4f){ 1.0f, 1.0f, 1.0f, 1.0f },
		};
	}

	if (has_alpha_override)
	{
		layer.alpha = { .valid = true, .is_const = true, .const_val = alpha_override };
	}
	else if (!albedo_has_alpha)
	{
		layer.alpha = { .valid = true, .is_const = true, .const_val = 1.0f };
	}

	if (rough_img >= 0)
	{
		layer.rough_a = self.emit_img_scalar_ref(rough_img, sample_mode, vm_scale, rough_chan);
	}
	else if (orm_img >= 0)
	{
		layer.rough_a = self.emit_img_scalar_ref(orm_img, sample_mode, vm_scale, 2); // G = roughness
	}
	else
	{
		layer.rough_a = { .valid = true, .is_const = true, .const_val = rough_factor };
	}

	if (metal_img >= 0)
	{
		layer.metal = self.emit_img_scalar_ref(metal_img, sample_mode, vm_scale, metal_chan);
	}
	else if (orm_img >= 0)
	{
		layer.metal = self.emit_img_scalar_ref(orm_img, sample_mode, vm_scale, 3); // B = metallic
	}
	else
	{
		layer.metal = { .valid = true, .is_const = true, .const_val = metal_factor };
	}

	if (ao_img >= 0)
	{
		layer.ao = self.emit_img_scalar_ref(ao_img, sample_mode, vm_scale, ao_chan);
	}
	else if (orm_img >= 0)
	{
		layer.ao = self.emit_img_scalar_ref(orm_img, sample_mode, vm_scale, 1); // R = AO
	}
	else
	{
		layer.ao = { .valid = true, .is_const = true, .const_val = ao_factor };
	}

	if (normal_img >= 0)
	{
		layer.normal_map = self.emit_img_color_val(normal_img, sample_mode, vm_scale, false, false);
		layer.normal_flip_y = normal_flip_y;
		self.prog.uses_normal_map = true;
	}
	if (has_normal_strength)
	{
		layer.normal_strength = { .valid = true, .is_const = true, .const_val = normal_strength };
		self.prog.uses_normal_strength = true;
	}
	if (height_img >= 0 && normal_img < 0)
	{
		// Only differentiate height into normals when no authored normal map is supplied.
		layer.height = self.emit_img_scalar_ref(height_img, sample_mode, vm_scale, height_chan);
	}
	if (emissive_img >= 0)
	{
		layer.color_b = self.emit_img_color_val(emissive_img, sample_mode, vm_scale, false, false);
		layer.emissive_strength = { .valid = true, .is_const = true, .const_val = emissive_strength };
	}

	self.prog.is_procedural = true;
	if (sample_mode == 1) self.prog.uses_uv_images = true;
	self.prog.layers.push(layer);

	if (explicit_tileable)
	{
		self.prog.tileable = tileable_val;
		self.has_tileable_set = true;
		self.load_mat_implicit_tileable = false;
	}
	else if (sample_mode == 1 && !self.has_tileable_set)
	{
		self.prog.tileable = true;
		self.load_mat_implicit_tileable = true;
	}

	if (sample_mode == 1 && dst_mreg == 0u && self.prog.tileable)
	{
		DirectTexDesc d = default_direct_tex_desc();
		d.enabled = true;
		d.albedo_img = albedo_img;
		d.albedo_has_alpha = albedo_has_alpha;
		d.normal_img = normal_img;
		d.normal_flip_y = normal_flip_y;
		d.normal_strength = normal_strength;
		d.orm_img = orm_img;
		d.ao_img = ao_img;
		d.ao_chan = ao_chan;
		d.rough_img = rough_img;
		d.rough_chan = rough_chan;
		d.metal_img = metal_img;
		d.metal_chan = metal_chan;
		d.height_img = height_img;
		d.height_chan = height_chan;
		d.bump_distance = bump_distance;
		d.bump_strength = bump_strength;
		d.emissive_img = emissive_img;
		d.emissive_strength = emissive_strength;
		d.rough_factor = rough_factor;
		d.metal_factor = metal_factor;
		d.ao_factor = ao_factor;
		d.alpha_override = alpha_override;
		d.has_alpha_override = has_alpha_override;
		d.has_tint = has_tint;
		d.tint_srgb = tint_srgb;

		if (albedo_img >= 0 && !from_packed_layers && !has_alpha_override)
		{
			d.albedo_passthrough = self.prog.images[(sz)albedo_img].raw_ktx2.len > 0;
		}
		if (normal_img >= 0 && !from_packed_layers && !normal_flip_y)
		{
			d.normal_passthrough = self.prog.images[(sz)normal_img].raw_ktx2.len > 0;
		}
		if (orm_img >= 0 && !from_packed_layers && ao_img < 0 && rough_img < 0 && metal_img < 0)
		{
			d.orm_passthrough = self.prog.images[(sz)orm_img].raw_ktx2.len > 0;
		}
		if (emissive_img >= 0 && !from_packed_layers)
		{
			d.emissive_passthrough = self.prog.images[(sz)emissive_img].raw_ktx2.len > 0;
		}
		if (height_img >= 0 && !from_packed_layers && height_chan == 0)
		{
			d.height_passthrough = self.prog.images[(sz)height_img].raw_ktx2.len > 0;
		}

		self.prog.direct = d;
	}
}

fn void? TexCompiler.compile_tile_stage(&self, lang::Expr* e, lang::CallArg[] args, bool is_tile_stage)
{
	String stage_name = is_tile_stage ? "tile()" : "uv_transform()";
	bool seamless_set = false;
	bool seamless_val = true;

	foreach (i, arg : args)
	{
		if (arg.name.len == 0)
		{
			if (i == 0)
			{
				self.prog.uv_scale = self.compile_const_vec2_arg(arg.value, stage_name, allow_scalar: true, reject_zero: true)!;
				self.prog.has_uv_scale = true;
				self.has_uv_scale_set = true;
				continue;
			}
			self.fail_fmt(e, "%s accepts at most one positional argument (scale)", stage_name);
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "scale":
			case "uv_scale":
				self.prog.uv_scale = self.compile_const_vec2_arg(arg.value, "scale", allow_scalar: true, reject_zero: true)!;
				self.prog.has_uv_scale = true;
				self.has_uv_scale_set = true;
			case "offset":
			case "uv_offset":
				self.prog.uv_offset = self.compile_const_vec2_arg(arg.value, "offset", allow_scalar: false, reject_zero: false)!;
				self.has_uv_offset_set = true;
			case "rot":
			case "uv_rot":
			case "rotation":
				self.prog.uv_rot = self.compile_const_deg_arg(arg.value, "rot")!;
				self.has_uv_rot_set = true;
			case "seamless":
			case "tileable":
				seamless_val = self.compile_const_bool_arg(arg.value, arg.name)!;
				seamless_set = true;
			default:
				self.fail_fmt(e, is_tile_stage ? "Unknown tile() argument '%s'" : "Unknown uv_transform() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}

	if (is_tile_stage || seamless_set)
	{
		self.prog.tileable = seamless_val;
		self.has_tileable_set = true;
		if (!seamless_val) self.prog.direct.enabled = false;
	}
}

fn void? TexCompiler.compile_piped_material_stage(&self, lang::ExprId stage_id, uint dst_mreg)
{
	lang::Expr* e = self.ast.expr(stage_id);
	if (e.kind != CALL)
	{
		self.fail(e, "Each stage in a Tex-Pipe material must be a function call");
		return TEX_COMPILE_ERROR~;
	}
	lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
	String callee = e.call.callee;

	switch (callee)
	{
		case "ior":
			self.compile_ior_stage(e, args)!;
			return;
		case "unlit":
			self.compile_unlit_stage(e, args)!;
			return;
		case "dispersion":
			self.compile_dispersion_stage(e, args)!;
			return;
		case "double_sided":
			self.compile_double_sided_stage(e, args)!;
			return;
		case "tile":
			self.compile_tile_stage(e, args, is_tile_stage: true)!;
			self.load_mat_implicit_tileable = false;
			return;
		case "uv_transform":
			self.compile_tile_stage(e, args, is_tile_stage: false)!;
			return;
		default:
			break;
	}

	// Any surface-modifying stage piped onto `load_mat` switches from direct passthrough to procedural baking.
	if (self.prog.direct.enabled)
	{
		self.prog.direct.enabled = false;
		if (self.load_mat_implicit_tileable && !self.has_tileable_set)
		{
			self.prog.tileable = false;
			self.load_mat_implicit_tileable = false;
		}
	}

	switch (callee)
	{
		case "layer":
		case "coat":
			self.compile_layer_stage(e, args, dst_mreg)!;
		case "mat_blend":
			self.compile_mat_blend_stage(e, args, is_piped: true, dst_mreg: dst_mreg)!;
		case "bump":
			self.compile_bump_stage(e, args, dst_mreg)!;
		case "stripe":
			self.compile_stripe_stage(e, args, dst_mreg)!;
		case "weave":
			self.compile_weave_stage(e, args, dst_mreg)!;
		case "checker":
			self.compile_checker_stage(e, args, dst_mreg)!;
		case "bricks":
			self.compile_bricks_stage(e, args, dst_mreg)!;
		case "hex":
			self.compile_hex_stage(e, args, dst_mreg)!;
		case "panel_lines":
			self.compile_panel_lines_stage(e, args, dst_mreg)!;
		case "emissive":
			self.compile_emissive_stage(e, args, dst_mreg)!;
		case "alpha":
			self.compile_alpha_stage(e, args, dst_mreg)!;
		case "sheen":
			self.compile_sheen_stage(e, args, dst_mreg)!;
		case "clearcoat":
			self.compile_clearcoat_stage(e, args, dst_mreg)!;
		case "anisotropy":
			self.compile_anisotropy_stage(e, args, dst_mreg)!;
		case "specular":
			self.compile_specular_stage(e, args, dst_mreg)!;
		case "transmission":
			self.compile_transmission_stage(e, args, dst_mreg)!;
		case "volume":
			self.compile_volume_stage(e, args, dst_mreg)!;
		case "image":
		case "tex":
			self.compile_image_stage(e, args, dst_mreg)!;
		case "decal_proj":
			self.compile_decal_proj_stage(e, args, dst_mreg)!;
		default:
			if (try m = self.find_macro(callee))
			{
				// Copy current `dst_mreg` into an isolated temp register so the macro can read its
				// piped input multiple times without aliasing `dst_mreg`.
				uint in_mreg = self.alloc_mreg(e)!;
				defer self.free_mreg(in_mreg);
				self.prog.layers.push({
					.kind = MAT_COPY,
					.dst_mat_reg = in_mreg,
					.src_mat_reg = dst_mreg,
				});
				self.expand_macro_as_material(e, m, args, has_piped_mreg: true, piped_mreg: in_mreg, dst_mreg: dst_mreg)!;
				return;
			}
			self.fail_fmt(e, "Unknown Tex-Pipe stage '%s'", callee);
			return TEX_COMPILE_ERROR~;
	}
}

fn void collect_pipe_stages(lang::Program* ast, lang::ExprId id, List {lang::ExprId}* out) @local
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

fn void? TexCompiler.compile_material_into(&self, lang::ExprId id, uint dst_mreg)
{
	lang::Expr* e = self.ast.expr(id);
	switch (e.kind)
	{
		case BLOCK:
			sz saved_syms = self.syms.len();
			sz saved_limit = self.sym_limit;
			defer self.pop_block_syms(saved_syms, saved_limit);
			self.compile_block_stmts(e)!;
			self.compile_material_into(e.block.result, dst_mreg)!;

		case PIPE:
			List {lang::ExprId} stages;
			stages.init(self.prog.allocator);
			defer stages.free();
			collect_pipe_stages(self.ast, id, &stages);
			self.compile_material_into(stages[0], dst_mreg)!;
			for (sz i = 1; i < stages.len(); i++)
			{
				self.compile_piped_material_stage(stages[i], dst_mreg)!;
			}

		case IDENT:
			if (try sym = self.find_sym(e.name))
			{
				if (sym.kind == SYM_MATERIAL)
				{
					if (sym.reg != dst_mreg)
					{
						self.prog.layers.push({
							.kind = MAT_COPY,
							.dst_mat_reg = dst_mreg,
							.src_mat_reg = sym.reg,
						});
					}
					return;
				}
				if (sym.kind == SYM_AST_REF && self.reemit_depth < MAX_TEX_REEMIT_DEPTH)
				{
					lang::Program* prev_ast = self.ast;
					sz prev_floor = self.sym_floor;
					sz prev_limit = self.sym_limit;
					self.reemit_depth++;
					self.ast = sym.def_ast;
					self.sym_floor = sym.def_sym_floor;
					self.sym_limit = sym.def_sym_limit;
					defer
					{
						self.ast = prev_ast;
						self.sym_floor = prev_floor;
						self.sym_limit = prev_limit;
						self.reemit_depth--;
					}
					self.compile_material_into(sym.def_expr, dst_mreg)!;
					return;
				}
				self.fail_fmt(e, "Variable '%s' is not a material", e.name);
				return TEX_COMPILE_ERROR~;
			}
			if (try ext = self.find_material(e.name))
			{
				if (ext.prog != null)
				{
					self.inline_external_program(e, ext.prog, dst_mreg)!;
				}
				else
				{
					self.emit_flat_material_into(ext.flat, dst_mreg);
				}
				return;
			}
			self.fail_fmt(e, "Unknown material '%s'", e.name);
			return TEX_COMPILE_ERROR~;

		case CALL:
			lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
			switch (e.call.callee)
			{
				case "pbr":
				case "material":
					self.compile_pbr_stage(e, args, dst_mreg)!;
				case "preset":
					self.compile_preset_stage(e, args, dst_mreg)!;
				case "load_mat":
					self.compile_load_mat_stage(e, args, dst_mreg)!;
				case "mat_blend":
					self.compile_mat_blend_stage(e, args, is_piped: false, dst_mreg: dst_mreg)!;
				default:
					if (try m = self.find_macro(e.call.callee))
					{
						self.expand_macro_as_material(e, m, args, has_piped_mreg: false, piped_mreg: 0, dst_mreg: dst_mreg)!;
						return;
					}
					self.fail_fmt(e, "Tex-Pipe material must start with pbr(), preset(), load_mat(), mat_blend(), or a material, got '%s'", e.call.callee);
					return TEX_COMPILE_ERROR~;
			}

		default:
			self.fail(e, "Material expression must evaluate to a material (pbr, preset, block, or material reference)");
			return TEX_COMPILE_ERROR~;
	}
}

<*
 Compile a `.kiln` Tex-Pipe or material node graph AST expression into a zero-allocation `TexProgram`.

 @param [&in] ast : "Parsed `.kiln` program owning `root`"
 @param root : "Root expression id (typically from a `MATERIAL` statement)"
 @param [in] bindings : "Optional scalar and color variables visible from enclosing script scope"
 @param [&inout] allocator : "Owner allocator for the compiled `TexProgram`"
 @param [inout] err_out : "Optional buffer receiving `line:col: message` on failure"
 @param [in] base_dir : "Optional script directory used to resolve relative image paths"
 @param [in] sandbox_root : "Optional sandbox directory restricting image file access"
 @param [in] macros : "Optional user or imported `def` macros expandable inside the material graph"
 @param [in] materials : "Optional existing scene materials reusable or blendable inside the graph"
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
	String sandbox_root = "",
	TexMacroBinding[] macros = {},
	TexMaterialBinding[] materials = {})
{
	if (err_out != null) err_out.clear();

	TexProgram prog;
	prog.init(allocator);
	defer catch prog.free();

	TexCompiler compiler = {
		.ast = ast,
		.prog = &prog,
		.bindings = bindings,
		.macros = macros,
		.materials = materials,
		.err_out = err_out,
		.base_dir = base_dir,
		.sandbox_root = sandbox_root,
		.mreg_used = 1u, // reserve register 0 for final output
	};
	compiler.syms.init(allocator);
	defer compiler.syms.free();
	compiler.loaded_images.init(allocator);
	defer compiler.free_loaded_images();

	compiler.compile_material_into(root, 0u)!;
	return prog;
}
