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
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::sandbox;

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

const int MAX_TEX_MACRO_DEPTH @private = 16;
const int MAX_TEX_REEMIT_DEPTH @private = 16;
const int MAX_TEX_INFER_DEPTH @private = 16;
const int MAX_TEX_CONST_EVAL_DEPTH @private = 32;

enum TexSymKind : char @private
{
	SYM_SCALAR,
	SYM_COLOR,
	SYM_PATTERN,
	SYM_MATERIAL,
	SYM_STRING,
	SYM_AST_REF,
}

enum TexExprType : char @private
{
	TY_SCALAR,
	TY_COLOR,
	TY_PATTERN,
	TY_MATERIAL,
	TY_STRING,
	TY_OTHER,
}

enum ImageChannel : char @private
{
	LUMA,
	R,
	G,
	B,
	A,
}

enum ImageSampleMode : char @private
{
	TRIPLANAR,
	UV,
}

enum DecalExpect : char @private
{
	SCALAR,
	COLOR,
	EITHER,
}

enum MacroPipeKind : char @private
{
	NONE,
	EXPR,
	MREG,
}

struct MacroPipeInput @private
{
	MacroPipeKind kind;
	lang::ExprId expr;
	uint mreg;
}

bitstruct ProgPropsSet : ushort @private
{
	bool seed;
	bool tileable;
	bool flipbook;
	bool flipbook_loop;
	bool uv_scale;
	bool uv_offset;
	bool uv_rot;
	bool world_uv;
	bool ktx_hint;
	bool ior;
	bool unlit;
	bool attenuation;
	bool dispersion;
	bool double_sided;
	bool alpha_mode;
	bool alpha_cutoff;
}

struct TexSym @private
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

struct LoadedImageKey @private
{
	String resolved_path; // owned by `prog.allocator`
	uint layer;
	int img_idx;
}

struct TexScopeGuard @private
{
	lang::Program* prev_ast;
	sz prev_floor;
	sz prev_limit;
	lang::ExprId def_expr;
	bool count_reemit;
}

struct TexCodeBufGuard @private
{
	List {TexExprOp}* prev_buf;
	bool prev_uses_ctx;
	bool prev_has_alpha;
	sz prev_sstack;
	sz prev_cstack;
}

struct ScalarArgSlot @private
{
	String name;
	String alias1;
	String alias2;
	float def_val;
	bool required;
}

fn bool ScalarArgSlot.matches(self, String key) @inline
{
	return (self.name.len > 0 && self.name == key)
		|| (self.alias1.len > 0 && self.alias1 == key)
		|| (self.alias2.len > 0 && self.alias2 == key);
}

struct DecalProjArgs @private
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

fn DecalProjArgs default_decal_proj_args(lang::ExprId source_id = lang::NO_EXPR) @private @inline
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

struct TexCompiler @private
{
	lang::Program* ast;
	TexProgram* prog;
	TexBinding[] bindings;
	TexMacroBinding[] macros;
	TexMaterialBinding[] materials;
	DString* err_out;
	List {String}* warnings_out;
	Allocator warn_alloc;
	String base_dir;
	String sandbox_root;
	List {TexExprOp}* cur_buf;
	bool uses_ctx;
	bool cur_color_has_alpha;
	sz cur_sstack;
	sz cur_cstack;
	List {TexSym} syms;
	List {LoadedImageKey} loaded_images;
	List {String} owned_strings;
	List {String} pending_warnings;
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
	ProgPropsSet props_set;
	bool load_mat_implicit_tileable;
}

fn TexExprRef const_scalar_ref(float v) @private @inline
{
	return { .valid = true, .is_const = true, .const_val = v };
}

fn String? ascii_lower_buf(String raw, char[] buf) @private
{
	if (raw.len == 0 || raw.len > buf.len) return TEX_COMPILE_ERROR~;
	foreach (i, c : raw)
	{
		if (c >= 'A' && c <= 'Z') c = (char)(c + ('a' - 'A'));
		buf[i] = c;
	}
	return (String)buf[:raw.len];
}

fn void TexCompiler.free_loaded_images(&self)
{
	foreach (&k : self.loaded_images)
	{
		if (k.resolved_path.len > 0) alloc::free(self.prog.allocator, k.resolved_path);
	}
	self.loaded_images.free();
}

fn void TexCompiler.free_owned_strings(&self)
{
	foreach (s : self.owned_strings)
	{
		if (s.len > 0) alloc::free(self.prog.allocator, s);
	}
	self.owned_strings.free();
}

fn void TexCompiler.free_pending_warnings(&self)
{
	if (self.warnings_out == null) return;
	foreach (w : self.pending_warnings)
	{
		if (w.ptr != null) alloc::free(self.warn_alloc, w);
	}
	self.pending_warnings.free();
}

// --- Error, stack, scope, and code-buffer helpers ---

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

fn void TexCompiler.fail_fmt2(&self, lang::Expr* e, String fmt, String a, String b)
{
	if (self.err_out == null) return;
	self.err_out.clear();
	self.err_out.appendf("%d:%d: ", e.line, e.col);
	self.err_out.appendf(fmt, a, b);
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

fn TexScopeGuard TexCompiler.push_scope(
	&self,
	lang::Program* target_ast,
	sz floor,
	sz limit,
	lang::ExprId def_expr = lang::NO_EXPR,
	bool count_reemit = false)
{
	TexScopeGuard g = {
		.prev_ast = self.ast,
		.prev_floor = self.sym_floor,
		.prev_limit = self.sym_limit,
		.def_expr = def_expr,
		.count_reemit = count_reemit,
	};
	if (count_reemit) self.reemit_depth++;
	self.ast = target_ast;
	self.sym_floor = floor;
	self.sym_limit = limit;
	return g;
}

fn TexScopeGuard? TexCompiler.enter_sym_scope(&self, lang::Expr* site, TexSym* sym)
{
	if (sym.def_ast == null || sym.def_expr == lang::NO_EXPR)
	{
		self.fail(site, "Invalid expression reference");
		return TEX_COMPILE_ERROR~;
	}
	if (self.reemit_depth >= MAX_TEX_REEMIT_DEPTH)
	{
		self.fail(site, "Maximum expression re-emission depth exceeded");
		return TEX_COMPILE_ERROR~;
	}
	return self.push_scope(sym.def_ast, sym.def_sym_floor, sym.def_sym_limit, sym.def_expr, count_reemit: true);
}

fn void TexCompiler.leave_sym_scope(&self, TexScopeGuard g)
{
	self.ast = g.prev_ast;
	self.sym_floor = g.prev_floor;
	self.sym_limit = g.prev_limit;
	if (g.count_reemit) self.reemit_depth--;
}

fn TexCodeBufGuard TexCompiler.enter_code_buf(&self, List {TexExprOp}* buf)
{
	TexCodeBufGuard g = {
		.prev_buf = self.cur_buf,
		.prev_uses_ctx = self.uses_ctx,
		.prev_has_alpha = self.cur_color_has_alpha,
		.prev_sstack = self.cur_sstack,
		.prev_cstack = self.cur_cstack,
	};
	self.cur_buf = buf;
	self.uses_ctx = false;
	self.cur_color_has_alpha = false;
	self.cur_sstack = 0;
	self.cur_cstack = 0;
	return g;
}

fn void TexCompiler.leave_code_buf(&self, TexCodeBufGuard g)
{
	self.cur_buf = g.prev_buf;
	self.uses_ctx = g.prev_uses_ctx;
	self.cur_color_has_alpha = g.prev_has_alpha;
	self.cur_sstack = g.prev_sstack;
	self.cur_cstack = g.prev_cstack;
}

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

// --- Program-wide metadata setters (primary `dst_mreg == 0` always wins and locks) ---

fn void TexCompiler.disable_direct_passthrough(&self)
{
	if (!self.prog.direct.enabled) return;
	self.prog.direct.enabled = false;
	if (self.load_mat_implicit_tileable && !self.props_set.tileable)
	{
		self.prog.tileable = false;
		self.load_mat_implicit_tileable = false;
	}
}

fn void TexCompiler.set_prog_seed(&self, uint dst_mreg, uint val)
{
	if (dst_mreg == 0u)
	{
		self.prog.seed = val;
		self.props_set.seed = true;
	}
	else if (!self.props_set.seed && self.prog.layers.len() == 0)
	{
		self.prog.seed = val;
	}
}

fn void TexCompiler.set_prog_tileable(&self, uint dst_mreg, bool val)
{
	if (dst_mreg == 0u)
	{
		self.prog.tileable = val;
		self.props_set.tileable = true;
		self.load_mat_implicit_tileable = false;
		if (!val) self.prog.direct.enabled = false;
	}
	else if (!self.props_set.tileable)
	{
		self.prog.tileable = val;
	}
}

fn void TexCompiler.set_prog_flipbook(&self, uint dst_mreg, uint cols, uint rows)
{
	if (dst_mreg == 0u || !self.props_set.flipbook)
	{
		self.prog.flipbook_cols = cols;
		self.prog.flipbook_rows = rows;
		if (dst_mreg == 0u) self.props_set.flipbook = true;
	}
}

fn void TexCompiler.set_prog_flipbook_loop(&self, uint dst_mreg, bool val)
{
	if (dst_mreg == 0u || !self.props_set.flipbook_loop)
	{
		self.prog.flipbook_loop = val;
		if (dst_mreg == 0u) self.props_set.flipbook_loop = true;
	}
}

fn void TexCompiler.set_prog_uv_scale(&self, uint dst_mreg, Vec2f scale, bool explicit = true)
{
	if (dst_mreg == 0u || !self.props_set.uv_scale)
	{
		self.prog.uv_scale = scale;
		self.prog.has_uv_scale = explicit;
		if (dst_mreg == 0u && explicit) self.props_set.uv_scale = true;
	}
}

fn void TexCompiler.set_prog_uv_offset(&self, uint dst_mreg, Vec2f off)
{
	if (dst_mreg == 0u || !self.props_set.uv_offset)
	{
		self.prog.uv_offset = off;
		if (dst_mreg == 0u) self.props_set.uv_offset = true;
	}
}

fn void TexCompiler.set_prog_uv_rot(&self, uint dst_mreg, float rad)
{
	if (dst_mreg == 0u || !self.props_set.uv_rot)
	{
		self.prog.uv_rot = rad;
		if (dst_mreg == 0u) self.props_set.uv_rot = true;
	}
}

fn void TexCompiler.set_prog_world_uv(&self, uint dst_mreg, bool enabled, Vec2f scale)
{
	if (dst_mreg == 0u || !self.props_set.world_uv)
	{
		self.prog.has_world_uv = enabled;
		self.prog.world_uv = scale;
		if (dst_mreg == 0u) self.props_set.world_uv = true;
	}
}

fn void TexCompiler.set_prog_ktx_hint(&self, uint dst_mreg, KtxHint hint)
{
	if (dst_mreg == 0u || !self.props_set.ktx_hint)
	{
		self.prog.ktx_hint = hint;
		if (dst_mreg == 0u) self.props_set.ktx_hint = true;
	}
}

fn void TexCompiler.set_prog_ior(&self, uint dst_mreg, float ior)
{
	if (dst_mreg == 0u || !self.props_set.ior)
	{
		self.prog.ior = ior;
		self.prog.has_ior = true;
		if (dst_mreg == 0u) self.props_set.ior = true;
	}
}

fn void TexCompiler.set_prog_unlit(&self, uint dst_mreg, bool val)
{
	if (dst_mreg == 0u || !self.props_set.unlit)
	{
		self.prog.unlit = val;
		if (dst_mreg == 0u) self.props_set.unlit = true;
	}
}

fn void TexCompiler.set_prog_attenuation_color(&self, uint dst_mreg, Vec3f col)
{
	self.prog.uses_volume = true;
	if (dst_mreg == 0u || !self.props_set.attenuation)
	{
		self.prog.attenuation_color = col;
		self.prog.has_attenuation = true;
		if (dst_mreg == 0u) self.props_set.attenuation = true;
	}
}

fn void TexCompiler.set_prog_attenuation_distance(&self, uint dst_mreg, float dist)
{
	self.prog.uses_volume = true;
	if (dst_mreg == 0u || !self.props_set.attenuation)
	{
		self.prog.attenuation_distance = dist;
		self.prog.has_attenuation = true;
		if (dst_mreg == 0u) self.props_set.attenuation = true;
	}
}

fn void TexCompiler.set_prog_dispersion(&self, uint dst_mreg, float val)
{
	if (dst_mreg == 0u || !self.props_set.dispersion)
	{
		self.prog.dispersion = val;
		if (dst_mreg == 0u) self.props_set.dispersion = true;
	}
}

fn void TexCompiler.set_prog_double_sided(&self, uint dst_mreg, bool val)
{
	if (dst_mreg == 0u || !self.props_set.double_sided)
	{
		self.prog.double_sided = val;
		if (dst_mreg == 0u) self.props_set.double_sided = true;
	}
}

fn void TexCompiler.set_prog_alpha_mode(&self, uint dst_mreg, mesh::AlphaMode mode)
{
	if (dst_mreg == 0u || !self.props_set.alpha_mode)
	{
		self.prog.alpha_mode = mode;
		if (dst_mreg == 0u) self.props_set.alpha_mode = true;
	}
}

fn void TexCompiler.set_prog_alpha_cutoff(&self, uint dst_mreg, float val)
{
	if (dst_mreg == 0u || !self.props_set.alpha_cutoff)
	{
		self.prog.alpha_cutoff = val;
		self.prog.has_alpha_cutoff = true;
		if (dst_mreg == 0u) self.props_set.alpha_cutoff = true;
	}
}

// --- Enum / string parsers & compile-time constant evaluation ---

enum ConstEvalKind : char @local
{
	CE_BOOL,
	CE_NUM,
	CE_STRING,
}

struct ConstEvalVal @local
{
	ConstEvalKind kind;
	bool flag;
	double num;
	String str;
}

fn bool const_val_is_truthy(ConstEvalVal* v) @local @inline
{
	switch (v.kind)
	{
		case CE_BOOL:   return v.flag;
		case CE_NUM:    return v.num != 0.0;
		case CE_STRING: return v.str.len > 0;
	}
}

fn String TexCompiler.concat_owned_string(&self, String a, String b)
{
	if (a.len == 0) return b;
	if (b.len == 0) return a;
	char[] buf = alloc::new_array(self.prog.allocator, char, a.len + b.len);
	mem::copy(buf.ptr, a.ptr, a.len);
	mem::copy(buf.ptr + a.len, b.ptr, b.len);
	String joined = (String)buf;
	self.owned_strings.push(joined);
	return joined;
}

fn bool TexCompiler.try_eval_const_binary(&self, lang::Expr* e, ConstEvalVal* out, int depth)
{
	lang::BinaryOp op = e.binary.op;
	if (op == AND || op == OR)
	{
		ConstEvalVal lhs;
		if (!self.try_eval_const(e.binary.left, &lhs, depth + 1)) return false;
		bool lt = const_val_is_truthy(&lhs);
		if (op == AND && !lt)
		{
			*out = { .kind = CE_BOOL, .flag = false };
			return true;
		}
		if (op == OR && lt)
		{
			*out = { .kind = CE_BOOL, .flag = true };
			return true;
		}
		ConstEvalVal rhs;
		if (!self.try_eval_const(e.binary.right, &rhs, depth + 1)) return false;
		*out = { .kind = CE_BOOL, .flag = const_val_is_truthy(&rhs) };
		return true;
	}

	ConstEvalVal lhs;
	ConstEvalVal rhs;
	if (!self.try_eval_const(e.binary.left, &lhs, depth + 1)) return false;
	if (!self.try_eval_const(e.binary.right, &rhs, depth + 1)) return false;

	switch (op)
	{
		case ADD:
			if (lhs.kind == CE_STRING && rhs.kind == CE_STRING)
			{
				*out = { .kind = CE_STRING, .str = self.concat_owned_string(lhs.str, rhs.str) };
				return true;
			}
			if (lhs.kind == CE_NUM && rhs.kind == CE_NUM)
			{
				double r = lhs.num + rhs.num;
				if (!math::is_finite(r)) return false;
				*out = { .kind = CE_NUM, .num = r };
				return true;
			}
			return false;

		case SUB:
		case MUL:
		case DIV:
		case MOD:
			if (lhs.kind != CE_NUM || rhs.kind != CE_NUM) return false;
			double r = 0.0;
			switch (op)
			{
				case SUB: r = lhs.num - rhs.num;
				case MUL: r = lhs.num * rhs.num;
				case DIV:
					if (rhs.num == 0.0) return false;
					r = lhs.num / rhs.num;
				case MOD:
					if (rhs.num == 0.0) return false;
					double q = math::floor(lhs.num / rhs.num);
					r = lhs.num - q * rhs.num;
					if (r == 0.0) r = 0.0;
				default:
					return false;
			}
			if (!math::is_finite(r)) return false;
			*out = { .kind = CE_NUM, .num = r };
			return true;

		case EQ:
		case NE:
			bool eq = false;
			if (lhs.kind == CE_STRING && rhs.kind == CE_STRING)
			{
				eq = (lhs.str == rhs.str);
			}
			else if (lhs.kind != CE_STRING && rhs.kind != CE_STRING)
			{
				double ln = lhs.kind == CE_BOOL ? (lhs.flag ? 1.0 : 0.0) : lhs.num;
				double rn = rhs.kind == CE_BOOL ? (rhs.flag ? 1.0 : 0.0) : rhs.num;
				eq = (ln == rn);
			}
			*out = { .kind = CE_BOOL, .flag = (op == EQ) ? eq : !eq };
			return true;

		case LT:
		case LE:
		case GT:
		case GE:
			if (lhs.kind != CE_NUM || rhs.kind != CE_NUM) return false;
			bool cmp = false;
			switch (op)
			{
				case LT: cmp = lhs.num < rhs.num;
				case LE: cmp = lhs.num <= rhs.num;
				case GT: cmp = lhs.num > rhs.num;
				case GE: cmp = lhs.num >= rhs.num;
				default: break;
			}
			*out = { .kind = CE_BOOL, .flag = cmp };
			return true;

		case BIT_AND:
		case AND:
		case OR:
			return false;
	}
}

fn bool TexCompiler.try_eval_const(&self, lang::ExprId id, ConstEvalVal* out, int depth = 0)
{
	if (id == lang::NO_EXPR || depth >= MAX_TEX_CONST_EVAL_DEPTH) return false;
	lang::Expr* e = self.ast.expr(id);

	switch (e.kind)
	{
		case STRING:
			*out = { .kind = CE_STRING, .str = e.text };
			return true;

		case NUMBER:
			if (!math::is_finite(e.num)) return false;
			*out = { .kind = CE_NUM, .num = e.num };
			return true;

		case BOOL:
			*out = { .kind = CE_BOOL, .flag = e.flag };
			return true;

		case IDENT:
			if (try sym = self.find_sym(e.name))
			{
				switch (sym.kind)
				{
					case SYM_STRING:
						*out = { .kind = CE_STRING, .str = sym.str_val };
						return true;
					case SYM_SCALAR:
						if (!sym.is_const || !math::is_finite(sym.const_scalar)) return false;
						*out = { .kind = CE_NUM, .num = (double)sym.const_scalar };
						return true;
					case SYM_AST_REF:
						if (sym.def_ast == null
							|| sym.def_expr == lang::NO_EXPR
							|| self.reemit_depth >= MAX_TEX_REEMIT_DEPTH)
						{
							return false;
						}
						TexScopeGuard g = self.push_scope(
							sym.def_ast, sym.def_sym_floor, sym.def_sym_limit, sym.def_expr, count_reemit: true);
						defer self.leave_sym_scope(g);
						return self.try_eval_const(g.def_expr, out, depth + 1);
					default:
						return false;
				}
			}
			if (e.name == "pi" || e.name == "PI")
			{
				*out = { .kind = CE_NUM, .num = math::PI };
				return true;
			}
			if (try b = self.find_binding(e.name))
			{
				if (b.is_string)
				{
					*out = { .kind = CE_STRING, .str = b.str_val };
					return true;
				}
				if (!is_shader_builtin_scalar_ident(e.name)
					&& !b.is_color
					&& b.tuple_len == 0
					&& math::is_finite(b.scalar))
				{
					*out = { .kind = CE_NUM, .num = (double)b.scalar };
					return true;
				}
			}
			return false;

		case UNARY:
			ConstEvalVal op;
			if (!self.try_eval_const(e.unary.operand, &op, depth + 1)) return false;
			switch (e.unary.op)
			{
				case NEG:
					if (op.kind != CE_NUM) return false;
					*out = { .kind = CE_NUM, .num = -op.num };
					return true;
				case NOT:
					*out = { .kind = CE_BOOL, .flag = !const_val_is_truthy(&op) };
					return true;
			}

		case BINARY:
			return self.try_eval_const_binary(e, out, depth);

		case TERNARY:
			ConstEvalVal cond_v;
			if (!self.try_eval_const(e.ternary.cond, &cond_v, depth + 1)) return false;
			lang::ExprId branch = const_val_is_truthy(&cond_v) ? e.ternary.then_expr : e.ternary.else_expr;
			if (branch == lang::NO_EXPR) return false;
			return self.try_eval_const(branch, out, depth + 1);

		case ASSEMBLE:
			lang::StmtId[] astmts = self.ast.block_stmt_slice(e.assemble.stmt_start, e.assemble.stmt_count);
			if (astmts.len != 1) return false;
			lang::Stmt ast0 = *self.ast.stmt(astmts[0]);
			if (ast0.kind != EXPR) return false;
			return self.try_eval_const(ast0.expr.value, out, depth + 1);

		default:
			return false;
	}
}

fn bool TexCompiler.try_resolve_string_arg(&self, lang::ExprId id, String* out)
{
	ConstEvalVal v;
	if (!self.try_eval_const(id, &v) || v.kind != CE_STRING) return false;
	*out = v.str;
	return true;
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
	String? lower = ascii_lower_buf(raw, buf[..]);
	if (try key = lower)
	{
		switch (key)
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
				break;
		}
	}
	self.fail_fmt(e, "Unknown blend mode '%s'", raw);
	return TEX_COMPILE_ERROR~;
}

fn TexHeightBlendMode? TexCompiler.parse_height_blend_mode(&self, lang::Expr* e, String raw)
{
	char[16] buf;
	String? lower = ascii_lower_buf(raw, buf[..]);
	if (try key = lower)
	{
		switch (key)
		{
			case "replace": return REPLACE;
			case "add":     return ADD;
			case "max":     return MAX;
			case "min":     return MIN;
			default:        break;
		}
	}
	self.fail_fmt(e, "Unknown height_blend mode '%s' (expected replace, add, max, or min)", raw);
	return TEX_COMPILE_ERROR~;
}

fn TexSlopeBlurMode? TexCompiler.parse_slope_blur_mode(&self, lang::Expr* e, String raw)
{
	char[16] buf;
	String? lower = ascii_lower_buf(raw, buf[..]);
	if (try key = lower)
	{
		switch (key)
		{
			case "min":  return MIN;
			case "max":  return MAX;
			case "avg":
			case "blur": return AVG;
			default:     break;
		}
	}
	self.fail_fmt(e, "Unknown slope_blur mode '%s' (expected min, max, or avg)", raw);
	return TEX_COMPILE_ERROR~;
}

fn ImageChannel? TexCompiler.parse_image_channel(&self, lang::Expr* e, String raw)
{
	char[16] buf;
	String? lower = ascii_lower_buf(raw, buf[..]);
	if (try key = lower)
	{
		switch (key)
		{
			case "luma":
			case "y":     return LUMA;
			case "r":
			case "red":   return R;
			case "g":
			case "green": return G;
			case "b":
			case "blue":  return B;
			case "a":
			case "alpha": return A;
			default:      break;
		}
	}
	self.fail_fmt(e, "Unknown image_gray channel '%s' (expected luma, r, g, b, or a)", raw);
	return TEX_COMPILE_ERROR~;
}

fn ImageSampleMode? TexCompiler.parse_image_mode(&self, lang::Expr* e, String raw)
{
	char[16] buf;
	String? lower = ascii_lower_buf(raw, buf[..]);
	if (try key = lower)
	{
		switch (key)
		{
			case "triplanar": return TRIPLANAR;
			case "uv":        return UV;
			default:          break;
		}
	}
	self.fail_fmt(e, "Unknown image mode '%s' (expected triplanar or uv)", raw);
	return TEX_COMPILE_ERROR~;
}

fn KtxHint? TexCompiler.parse_ktx_hint(&self, lang::Expr* e, String raw)
{
	char[16] buf;
	String? lower = ascii_lower_buf(raw, buf[..]);
	if (try key = lower)
	{
		switch (key)
		{
			case "auto":  return AUTO;
			case "uastc": return UASTC;
			case "etc1s": return ETC1S;
			default:      break;
		}
	}
	self.fail_fmt(e, "Unknown ktx compression hint '%s' (expected \"auto\", \"uastc\", or \"etc1s\")", raw);
	return TEX_COMPILE_ERROR~;
}

fn mesh::AlphaMode? TexCompiler.parse_alpha_mode(&self, lang::Expr* e, String raw)
{
	if (try mode = mesh::parse_alpha_mode(raw)) return mode;
	self.fail_fmt(e, "Unknown alpha_mode '%s' (expected \"auto\", \"opaque\", \"mask\", or \"blend\")", raw);
	return TEX_COMPILE_ERROR~;
}

fn TexStripeAxis? TexCompiler.compile_stripe_axis(&self, lang::ExprId id)
{
	lang::Expr* e = self.ast.expr(id);
	String raw = self.resolve_string_arg(id, "stripe axis", allow_ident: true)!;
	char[4] buf;
	String? lower = ascii_lower_buf(raw, buf[..]);
	if (try key = lower)
	{
		switch (key)
		{
			case "x":  return RAW_X;
			case "y":  return RAW_Y;
			case "z":  return RAW_Z;
			case "bx": return BBOX_X;
			case "by": return BBOX_Y;
			case "bz": return BBOX_Z;
			case "u":  return UV_U;
			case "v":  return UV_V;
			default:   break;
		}
	}
	self.fail_fmt(e, "Unknown stripe axis '%s'", raw);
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

fn bool is_shader_builtin_scalar_ident(String name) @private
{
	switch (name)
	{
		case "x": case "y": case "z":
		case "bx": case "by": case "bz":
		case "nx": case "ny": case "nz":
		case "bent_nx": case "bent_ny": case "bent_nz":
		case "ao": case "contact_ao": case "thickness":
		case "seam_dist": case "seam_dot": case "ground_dist": case "sky_exposure":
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

fn bool is_pattern_callee(String name) @private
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

fn bool is_material_stage_callee(String name) @private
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
		case "double_sided":
		case "alpha_mode":
		case "alpha_cutoff":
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

fn TexSymKind expr_type_to_sym_kind(TexExprType t) @private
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

fn sz? find_param_index(lang::ParamDef[] params, String name) @local
{
	foreach (i, p : params)
	{
		if (p.name == name) return i;
	}
	return TEX_COMPILE_ERROR~;
}

fn lang::ExprId find_call_arg_expr(
	lang::CallArg[] args,
	String k1,
	String k2 = "",
	String k3 = "") @local
{
	lang::ExprId first_pos = lang::NO_EXPR;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (first_pos == lang::NO_EXPR) first_pos = arg.value;
			continue;
		}
		if (arg.name == k1
			|| (k2.len > 0 && arg.name == k2)
			|| (k3.len > 0 && arg.name == k3))
		{
			return arg.value;
		}
	}
	return first_pos;
}

fn TexExprType TexCompiler.infer_macro_call_type(
	&self,
	TexMacroBinding* m,
	lang::CallArg[] args,
	bool has_piped,
	TexExprType piped_ty)
{
	if (self.infer_depth >= MAX_TEX_INFER_DEPTH) return TY_SCALAR;
	self.infer_depth++;
	defer self.infer_depth--;

	lang::ParamDef[] params = m.ast.param_slice(m.param_start, m.param_count);
	sz saved_syms_len = self.syms.len();

	// Infer caller argument types first in the caller's lexical scope.
	TexExprType[32] arg_types;
	bool[32] arg_set;
	sz pos_idx = 0;
	if (has_piped && params.len > 0)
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
			continue;
		}
		if (try pi = find_param_index(params, arg.name))
		{
			if (pi < 32)
			{
				arg_types[pi] = self.infer_expr_type(arg.value);
				arg_set[pi] = true;
			}
		}
	}

	sz new_floor = self.syms.len();
	TexScopeGuard guard = self.push_scope(m.ast, new_floor, new_floor);
	defer
	{
		while (self.syms.len() > saved_syms_len) (void)self.syms.pop();
		self.leave_sym_scope(guard);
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
		self.syms.push({
			.name = p.name,
			.kind = expr_type_to_sym_kind(pt),
			.def_expr = lang::NO_EXPR,
		});
		self.sym_limit = self.syms.len();
	}

	return self.infer_expr_type(m.body);
}

fn TexExprType TexCompiler.infer_call_expr_type(&self, lang::Expr* e)
{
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
			lang::ExprId src_id = find_call_arg_expr(args, "source", "src", "path");
			if (src_id == lang::NO_EXPR) return TY_SCALAR;
			self.infer_depth++;
			defer self.infer_depth--;
			TexExprType st = self.infer_expr_type(src_id);
			return (st == TY_COLOR || st == TY_STRING) ? TY_COLOR : TY_SCALAR;
		case "blend":
			lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
			lang::ExprId base_id = find_call_arg_expr(args, "base", "a");
			if (base_id == lang::NO_EXPR) return TY_SCALAR;
			self.infer_depth++;
			defer self.infer_depth--;
			return self.infer_expr_type(base_id) == TY_COLOR ? TY_COLOR : TY_SCALAR;
		case "warp":
		case "dir_warp":
		case "slope_blur":
			lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
			lang::ExprId target_id = find_call_arg_expr(args, "target");
			if (target_id == lang::NO_EXPR) return TY_SCALAR;
			self.infer_depth++;
			defer self.infer_depth--;
			return self.infer_expr_type(target_id) == TY_COLOR ? TY_COLOR : TY_SCALAR;
		case "lerp":
		case "mix":
			lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
			if (args.len == 0) return TY_SCALAR;
			self.infer_depth++;
			defer self.infer_depth--;
			return self.infer_expr_type(args[0].value) == TY_COLOR ? TY_COLOR : TY_SCALAR;
		case "cell_uv":
			lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
			lang::ExprId target_id = find_call_arg_expr(args, "target");
			if (target_id == lang::NO_EXPR) return TY_SCALAR;
			self.infer_depth++;
			defer self.infer_depth--;
			TexExprType t = self.infer_expr_type(target_id);
			if (t == TY_COLOR || t == TY_PATTERN) return t;
			return TY_SCALAR;
		default:
			if (try m = self.find_macro(callee))
			{
				lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
				return self.infer_macro_call_type(m, args, false, TY_SCALAR);
			}
			return TY_SCALAR;
	}
}

fn TexExprType TexCompiler.infer_pipe_expr_type(&self, lang::Expr* e)
{
	TexExprType lhs_ty;
	{
		self.infer_depth++;
		defer self.infer_depth--;
		lhs_ty = self.infer_expr_type(e.pipe.left);
	}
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
			if (lhs_ty == TY_COLOR || lhs_ty == TY_PATTERN) return lhs_ty;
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
}

fn TexExprType TexCompiler.infer_expr_type(&self, lang::ExprId id)
{
	if (self.infer_depth >= MAX_TEX_INFER_DEPTH) return TY_SCALAR;
	lang::Expr* e = self.ast.expr(id);

	switch (e.kind)
	{
		case NUMBER:
		case BOOL:
		case FIELD:
		case INDEX:
			return TY_SCALAR;

		case BINARY:
			if (e.binary.op == ADD)
			{
				self.infer_depth++;
				defer self.infer_depth--;
				if (self.infer_expr_type(e.binary.left) == TY_STRING
					&& self.infer_expr_type(e.binary.right) == TY_STRING)
				{
					return TY_STRING;
				}
			}
			return TY_SCALAR;

		case UNARY:
			if (e.unary.op == NEG && self.ast.expr(e.unary.operand).kind == TUPLE) return TY_OTHER;
			return TY_SCALAR;

		case STRING:
			return @ok(kmath::parse_hex_color(e.text)) ? TY_COLOR : TY_STRING;

		case TUPLE:
			return (e.elems.elem_count == 3 || e.elems.elem_count == 4) ? TY_COLOR : TY_OTHER;

		case LIST:
		case LIST_COMP:
		case RECORD:
		case WITH_BLOCK:
		case LAMBDA:
		case MATCH:
			return TY_OTHER;

		case TERNARY:
			if (e.ternary.else_expr == lang::NO_EXPR) return TY_OTHER;
			self.infer_depth++;
			defer self.infer_depth--;
			TexExprType then_ty = self.infer_expr_type(e.ternary.then_expr);
			if (then_ty == TY_COLOR) return TY_COLOR;
			if (then_ty == TY_STRING && self.infer_expr_type(e.ternary.else_expr) == TY_STRING)
			{
				return TY_STRING;
			}
			return TY_SCALAR;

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
						if (sym.def_ast == null || sym.def_expr == lang::NO_EXPR) return TY_OTHER;
						TexScopeGuard g = self.push_scope(
							sym.def_ast, sym.def_sym_floor, sym.def_sym_limit, sym.def_expr);
						self.infer_depth++;
						defer
						{
							self.infer_depth--;
							self.leave_sym_scope(g);
						}
						return self.infer_expr_type(g.def_expr);
				}
			}
			if (is_shader_builtin_scalar_ident(e.name)) return TY_SCALAR;
			if (@ok(self.find_material(e.name))) return TY_MATERIAL;
			if (try b = self.find_binding(e.name))
			{
				if (b.is_color) return TY_COLOR;
				if (b.is_string) return TY_STRING;
				if (b.tuple_len > 0) return TY_OTHER;
				return TY_SCALAR;
			}
			return TY_SCALAR;

		case CALL:
			return self.infer_call_expr_type(e);

		case PIPE:
			return self.infer_pipe_expr_type(e);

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
				if (st.kind != ASSIGN) continue;
				sz def_floor = self.sym_floor;
				sz def_limit = self.sym_limit;
				TexExprType at = self.infer_expr_type(st.assign.value);
				self.syms.push({
					.name = st.assign.name,
					.kind = expr_type_to_sym_kind(at),
					.def_ast = self.ast,
					.def_expr = st.assign.value,
					.def_sym_floor = def_floor,
					.def_sym_limit = def_limit,
				});
				self.sym_limit = self.syms.len();
			}
			return self.infer_expr_type(e.block.result);

		case ASSEMBLE:
			self.infer_depth++;
			sz saved_syms = self.syms.len();
			sz saved_limit = self.sym_limit;
			defer
			{
				while (self.syms.len() > saved_syms) (void)self.syms.pop();
				self.sym_limit = saved_limit;
				self.infer_depth--;
			}
			lang::StmtId[] stmts = self.ast.block_stmt_slice(e.assemble.stmt_start, e.assemble.stmt_count);
			lang::ExprId res_id = lang::NO_EXPR;
			foreach (i, sid : stmts)
			{
				lang::Stmt st = *self.ast.stmt(sid);
				if (st.kind == ASSIGN)
				{
					sz def_floor = self.sym_floor;
					sz def_limit = self.sym_limit;
					TexExprType at = self.infer_expr_type(st.assign.value);
					self.syms.push({
						.name = st.assign.name,
						.kind = expr_type_to_sym_kind(at),
						.def_ast = self.ast,
						.def_expr = st.assign.value,
						.def_sym_floor = def_floor,
						.def_sym_limit = def_limit,
					});
					self.sym_limit = self.syms.len();
					if (i + 1 == stmts.len && st.assign.name == "out") res_id = st.assign.value;
				}
				else if (st.kind == EXPR)
				{
					if (res_id != lang::NO_EXPR) return TY_OTHER;
					res_id = st.expr.value;
				}
				else
				{
					return TY_OTHER;
				}
			}
			return res_id != lang::NO_EXPR ? self.infer_expr_type(res_id) : TY_OTHER;
	}
}

// --- Image path resolution & loading (sandbox-enforced via kiln::sandbox) ---

fn bool image_path_exists(String p, bool allow_dir) @local @inline
{
	$if env::WASM:
		return allow_dir ? (vfs_exists(p) || vfs_is_dir(p)) : vfs_exists(p);
	$else
		return allow_dir ? (file::is_file(p) || file::is_dir(p)) : file::exists(p);
	$endif
}

fn bool try_resolve_relative_image(
	String base_dir,
	String raw_path,
	bool allow_dir,
	DString* out) @local => @pool()
{
	if (base_dir.len == 0) return false;
	Path? raw_norm = path::tnew(raw_path);
	if (@ok(raw_norm) && (raw_norm.is_absolute() ?? false)) return false;
	Path? bp = path::tnew(base_dir);
	if (catch bp) return false;
	Path? full = bp.tappend(raw_path);
	if (catch full) return false;
	String fs = (String)full;
	if (!image_path_exists(fs, allow_dir)) return false;
	out.clear();
	out.append_string(fs);
	return true;
}

fn void? TexCompiler.resolve_image_path(&self, lang::Expr* e, String raw_path, DString* out, bool allow_dir = false)
{
	$if env::WASM:
		if (raw_path.len == 0)
		{
			self.fail(e, "image() path cannot be empty");
			return TEX_COMPILE_ERROR~;
		}
		String norm = vfs_normalize_path(raw_path, self.prog.allocator);
		defer if (norm.len > 0) alloc::free(self.prog.allocator, norm);
		if (norm.len == 0 || !image_path_exists(norm, allow_dir))
		{
			self.fail_fmt(e, "Cannot load image '%s': not found in browser VFS", raw_path);
			return TEX_COMPILE_ERROR~;
		}
		out.clear();
		out.append_string(norm);
		return;
	$else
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
			String? target = sandbox::resolve_in_sandbox(
				raw_path,
				self.sandbox_root,
				self.base_dir,
				allocator: self.prog.allocator,
				allow_root: allow_dir,
				allow_absolute_inside: false);
			if (catch err = target)
			{
				if (err == sandbox::SANDBOX_FORBIDDEN)
				{
					if (sandbox::has_parent_segment(raw_path))
					{
						self.fail_fmt(e, "Cannot load image '%s': '..' segments are not allowed under sandbox root", raw_path);
					}
					else if (raw_path[0] == '/' || raw_path[0] == '\\')
					{
						self.fail_fmt(e, "Cannot load image '%s': absolute paths are not allowed under sandbox root", raw_path);
					}
					else
					{
						self.fail_fmt(e, "Cannot load image '%s': path escapes sandbox root", raw_path);
					}
				}
				else
				{
					self.fail_fmt(e, "Invalid image path '%s'", raw_path);
				}
				return TEX_COMPILE_ERROR~;
			}
			defer alloc::free(self.prog.allocator, target);

			if (!image_path_exists(target, allow_dir))
			{
				self.fail_fmt(e, "Cannot load image '%s': file not found", raw_path);
				return TEX_COMPILE_ERROR~;
			}
			out.clear();
			out.append_string(target);
			return;
		}

		if (try_resolve_relative_image(self.base_dir, raw_path, allow_dir, out)) return;
		if (image_path_exists(raw_path, allow_dir))
		{
			out.clear();
			out.append_string(raw_path);
			return;
		}
		self.fail_fmt(e, "Cannot load image '%s': file not found", raw_path);
		return TEX_COMPILE_ERROR~;
	$endif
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

fn int? TexCompiler.load_tex_image_from_resolved(
	&self,
	lang::Expr* e,
	String label,
	String resolved_path,
	uint layer = 0,
	char[] preloaded_bytes = {})
{
	foreach (&k : self.loaded_images)
	{
		if (k.layer == layer && k.resolved_path == resolved_path) return k.img_idx;
	}

	char[] raw_bytes = preloaded_bytes;
	bool owns_raw = false;
	if (raw_bytes.len == 0)
	{
		$if env::WASM:
			char[]? loaded = vfs_get(resolved_path);
			if (catch loaded)
			{
				self.fail_fmt(e, "Cannot read image '%s' from browser VFS", label);
				return TEX_COMPILE_ERROR~;
			}
			raw_bytes = loaded;
		$else
			char[]? loaded = file::load(self.prog.allocator, resolved_path);
			if (catch loaded)
			{
				self.fail_fmt(e, "Cannot read image '%s'", label);
				return TEX_COMPILE_ERROR~;
			}
			raw_bytes = loaded;
			owns_raw = true;
		$endif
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

// --- Local assignment & block statement compilation ---

fn void? TexCompiler.bind_local_assign(&self, String name, lang::ExprId val_id)
{
	lang::Expr* ve = self.ast.expr(val_id);
	sz def_floor = self.sym_floor;
	sz def_limit = self.sym_limit;

	// Inside a 3D warp/slope-blur re-emission, bind locals lazily so shared registers are never mutated.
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
			TexExprRef ref = self.compile_pattern_slice(val_id, (int)reg, 0)!;
			self.prog.setup_ops.push(ref);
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
		if (try popped = self.syms.pop())
		{
			if (popped.kind == SYM_MATERIAL && popped.owns_mreg)
			{
				self.free_mreg(popped.reg);
			}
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
	MacroPipeInput pipe_in)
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
	if (pipe_in.kind != NONE)
	{
		if (params.len == 0)
		{
			self.fail_fmt(call_expr, "Macro '%s' takes no parameters and cannot receive a piped value", m.name);
			return TEX_COMPILE_ERROR~;
		}
		if (pipe_in.kind == EXPR) bound_exprs[0] = pipe_in.expr;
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
			continue;
		}
		sz? pi = find_param_index(params, arg.name);
		if (catch pi)
		{
			self.fail_fmt(call_expr, "Unknown keyword argument '%s' in macro call", arg.name);
			return TEX_COMPILE_ERROR~;
		}
		if (bound_set[pi])
		{
			self.fail_fmt(call_expr, "Duplicate argument '%s' in macro call", arg.name);
			return TEX_COMPILE_ERROR~;
		}
		bound_exprs[pi] = arg.value;
		bound_set[pi] = true;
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
	bool frame_entered = false;
	defer catch
	{
		if (frame_entered)
		{
			self.leave_macro_frame(&frame);
		}
		else
		{
			foreach (mr : frame.temp_mregs) self.free_mreg(mr);
			frame.temp_mregs.free();
		}
	}

	foreach (pi, p : params)
	{
		if (!bound_set[pi])
		{
			if (p.default_value == lang::NO_EXPR)
			{
				self.fail_fmt(call_expr, "Missing required parameter '%s' in macro call", p.name);
				return TEX_COMPILE_ERROR~;
			}
			// Placeholder filled once switched into `m.ast`.
			param_syms.push({ .name = p.name, .kind = SYM_AST_REF, .def_expr = lang::NO_EXPR });
			continue;
		}

		if (pi == 0 && pipe_in.kind == MREG)
		{
			// Caller owns `pipe_in.mreg`; do not track in `temp_mregs`.
			param_syms.push({
				.name = p.name,
				.kind = SYM_MATERIAL,
				.reg = pipe_in.mreg,
				.def_expr = lang::NO_EXPR,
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
			if (try bound = self.syms.pop())
			{
				param_syms.push(bound);
			}
			self.sym_limit = frame.prev_limit;
			while (self.syms.len() > before) (void)self.syms.pop();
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
	frame_entered = true;

	// Push resolved caller args and compile any omitted defaults inside the macro's lexical scope.
	foreach (pi, p : params)
	{
		if (bound_set[pi])
		{
			self.syms.push(param_syms[pi]);
			self.sym_limit = self.syms.len();
		}
		else
		{
			self.bind_local_assign(p.name, p.default_value)!;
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
	MacroPipeInput pin = has_piped ? (MacroPipeInput){ .kind = EXPR, .expr = piped_expr } : (MacroPipeInput){};
	MacroFrame frame = self.enter_macro_frame(call_expr, m, args, pin)!;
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
	MacroPipeInput pin = has_piped ? (MacroPipeInput){ .kind = EXPR, .expr = piped_expr } : (MacroPipeInput){};
	MacroFrame frame = self.enter_macro_frame(call_expr, m, args, pin)!;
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
	MacroPipeInput pin = has_piped ? (MacroPipeInput){ .kind = EXPR, .expr = piped_expr } : (MacroPipeInput){};
	MacroFrame frame = self.enter_macro_frame(call_expr, m, args, pin)!;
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
	MacroPipeInput pin = has_piped_mreg ? (MacroPipeInput){ .kind = MREG, .mreg = piped_mreg } : (MacroPipeInput){};
	MacroFrame frame = self.enter_macro_frame(call_expr, m, args, pin)!;
	defer self.leave_macro_frame(&frame);
	self.compile_material_into(m.body, dst_mreg)!;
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
 @param [inout] warnings_out : "Optional list receiving non-fatal compiler warning strings"
 @param [inout] warn_alloc : "Optional allocator owning pushed warning strings (defaults to `warnings_out.allocator` or `allocator`)"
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
	TexMaterialBinding[] materials = {},
	List {String}* warnings_out = null,
	Allocator warn_alloc = null)
{
	if (err_out != null) err_out.clear();

	Allocator eff_warn_alloc = warn_alloc != null
		? warn_alloc
		: (warnings_out != null && warnings_out.allocator != null ? warnings_out.allocator : allocator);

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
		.warnings_out = warnings_out,
		.warn_alloc = eff_warn_alloc,
		.base_dir = base_dir,
		.sandbox_root = sandbox_root,
		.mreg_used = 1u, // reserve register 0 for final output
	};
	compiler.syms.init(allocator);
	defer compiler.syms.free();
	compiler.loaded_images.init(allocator);
	defer compiler.free_loaded_images();
	compiler.owned_strings.init(allocator);
	defer compiler.free_owned_strings();
	if (warnings_out != null) compiler.pending_warnings.init(eff_warn_alloc);
	defer compiler.free_pending_warnings();

	compiler.compile_material_into(root, 0u)!;
	if (warnings_out != null && compiler.pending_warnings.len() > 0)
	{
		foreach (w : compiler.pending_warnings) warnings_out.push(w);
		compiler.pending_warnings.clear(); // ownership transferred to `warnings_out`
	}
	return prog;
}
