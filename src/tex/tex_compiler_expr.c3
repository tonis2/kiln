<*
 Expression bytecode emitters for the Tex-Graph compiler.

 Compiles scalar, color, pattern, scatter, 3D noise, 2D SDF, 3D domain warp, cell-local UV,
 spatial mask, projected 2D decal, and 2D spatial filter expressions into `TexProgram.code`.
*>
module kiln::tex;

import std::collections::list;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::lang;

// --- Top-level expression compilers ---

fn TexExprRef? TexCompiler.compile_scalar(&self, lang::ExprId id)
{
	List {TexExprOp} local_ops;
	local_ops.init(self.prog.allocator);
	defer local_ops.free();

	TexCodeBufGuard guard = self.enter_code_buf(&local_ops);
	defer self.leave_code_buf(guard);

	self.emit_scalar_node(id)!;

	if (!self.uses_ctx)
	{
		float val = eval_const_scalar_ops(self.prog, local_ops.array_view());
		return const_scalar_ref(val);
	}

	self.prog.is_procedural = true;
	return self.commit_code_slice(&local_ops);
}

fn TexColorVal? TexCompiler.compile_color(&self, lang::ExprId id)
{
	List {TexExprOp} local_ops;
	local_ops.init(self.prog.allocator);
	defer local_ops.free();

	TexCodeBufGuard guard = self.enter_code_buf(&local_ops);
	defer self.leave_code_buf(guard);

	sz saved_colors = self.prog.const_colors.len();
	sz saved_grads = self.prog.gradients.len();
	sz saved_setups = self.prog.setup_ops.len();
	sz saved_layers = self.prog.layers.len();

	self.emit_color_node(id)!;
	bool has_alpha = self.cur_color_has_alpha;

	if (!self.uses_ctx)
	{
		Vec4f col = eval_const_color_ops(self.prog, local_ops.array_view());
		// Only roll back constant/gradient tables if no setup ops or layers were emitted inside a block.
		if (self.prog.setup_ops.len() == saved_setups && self.prog.layers.len() == saved_layers)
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

fn TexExprRef? TexCompiler.compile_color_expr_ref(&self, lang::ExprId id, bool* out_has_alpha = null)
{
	TexColorVal tc = self.compile_color(id)!;
	if (out_has_alpha != null) *out_has_alpha = tc.has_alpha;
	if (tc.is_dynamic) return tc.expr;

	int cidx = (int)self.prog.const_colors.len();
	self.prog.const_colors.push(tc.const_color);
	sz start = self.prog.code.len();
	self.prog.code.push({ .op = PUSH_COLOR, .target = cidx });
	return { .valid = true, .is_const = false, .start = (uint)start, .len = 1 };
}

fn TexExprRef? TexCompiler.compile_pattern_slice(&self, lang::ExprId id, int pat_slot, int field_idx)
{
	List {TexExprOp} local_ops;
	local_ops.init(self.prog.allocator);
	defer local_ops.free();

	TexCodeBufGuard guard = self.enter_code_buf(&local_ops);
	defer self.leave_code_buf(guard);

	self.emit_pattern_expr(id, pat_slot, field_idx)!;
	self.prog.is_procedural = true;
	return self.commit_code_slice(&local_ops);
}

fn TexExprRef? TexCompiler.compile_scalar_signed(&self, lang::ExprId id, bool negate)
{
	if (!negate) return self.compile_scalar(id);

	List {TexExprOp} local_ops;
	local_ops.init(self.prog.allocator);
	defer local_ops.free();

	TexCodeBufGuard guard = self.enter_code_buf(&local_ops);
	defer self.leave_code_buf(guard);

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

// --- Table-driven scalar argument slot binder ---

fn sz? find_scalar_slot(ScalarArgSlot[] specs, String name) @local
{
	foreach (i, spec : specs)
	{
		if (spec.matches(name)) return i;
	}
	return TEX_COMPILE_ERROR~;
}

fn void? TexCompiler.emit_scalar_slots(
	&self,
	lang::Expr* e,
	lang::CallArg[] args,
	ScalarArgSlot[] specs,
	sz result_push = 1,
	bool has_piped = false,
	lang::ExprId piped_expr = lang::NO_EXPR,
	String missing_msg = "")
{
	lang::ExprId[10] slots;
	for (sz i = 0; i < specs.len; i++) slots[i] = lang::NO_EXPR;

	sz pos = 0;
	if (has_piped)
	{
		slots[0] = piped_expr;
		pos = 1;
	}

	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (pos >= specs.len)
			{
				self.fail_fmt(e, "Too many arguments to '%s'", e.call.callee);
				return TEX_COMPILE_ERROR~;
			}
			slots[pos++] = arg.value;
			continue;
		}
		sz? idx = find_scalar_slot(specs, arg.name);
		if (catch idx)
		{
			self.fail_fmt2(e, "Unknown %s() argument '%s'", e.call.callee, arg.name);
			return TEX_COMPILE_ERROR~;
		}
		slots[idx] = arg.value;
	}

	foreach (i, spec : specs)
	{
		if (spec.required && slots[i] == lang::NO_EXPR)
		{
			if (missing_msg.len > 0)
			{
				self.fail(e, missing_msg);
			}
			else
			{
				self.fail_fmt(e, "Missing required argument to '%s'", e.call.callee);
			}
			return TEX_COMPILE_ERROR~;
		}
	}

	foreach (i, spec : specs)
	{
		if (slots[i] != lang::NO_EXPR)
		{
			self.emit_scalar_node(slots[i])!;
		}
		else
		{
			self.push_sstack(e, 1)!;
			self.emit({ .op = PUSH_CONST, .imm = spec.def_val });
		}
	}
	self.cur_sstack -= (specs.len - result_push);
}

// --- Pattern & scatter emission ---

fn void? TexCompiler.emit_pattern_call(&self, lang::Expr* e, int pat_slot, int field_idx)
{
	lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
	String callee = e.call.callee;
	self.uses_ctx = true;
	sz rpush = pat_slot >= 0 ? 0 : 1;

	switch (callee)
	{
		case "tile_grid":
			ScalarArgSlot[*] specs = {
				{ .name = "scale",   .def_val = 4.0f },
				{ .name = "ratio",   .def_val = 2.0f },
				{ .name = "stagger", .def_val = 0.5f },
				{ .name = "gap",     .def_val = 0.05f },
				{ .name = "bevel",   .def_val = 0.08f },
				{ .name = "vary",    .def_val = 0.25f },
				{ .name = "seed",    .def_val = 0.0f },
			};
			self.emit_scalar_slots(e, args, specs[..], result_push: rpush)!;
			self.emit({ .op = EVAL_TILE_GRID, .target = pat_slot, .aux = field_idx });

		case "voronoi":
			ScalarArgSlot[*] specs = {
				{ .name = "scale",  .def_val = 4.0f },
				{ .name = "jitter", .def_val = 0.9f },
				{ .name = "gap",    .def_val = 0.06f },
				{ .name = "bevel",  .def_val = 0.10f },
				{ .name = "seed",   .def_val = 0.0f },
			};
			self.emit_scalar_slots(e, args, specs[..], result_push: rpush)!;
			self.emit({ .op = EVAL_VORONOI, .target = pat_slot, .aux = field_idx });

		case "planks":
			ScalarArgSlot[*] specs = {
				{ .name = "scale",   .def_val = 3.0f },
				{ .name = "ratio",   .def_val = 5.0f },
				{ .name = "stagger", .def_val = 0.35f },
				{ .name = "gap",     .def_val = 0.03f },
				{ .name = "bevel",   .def_val = 0.06f },
				{ .name = "vary",    .def_val = 0.30f },
				{ .name = "grain",   .def_val = 1.0f },
				{ .name = "seed",    .def_val = 0.0f },
			};
			self.emit_scalar_slots(e, args, specs[..], result_push: rpush)!;
			self.emit({ .op = EVAL_PLANKS, .target = pat_slot, .aux = field_idx });

		case "cracks":
			ScalarArgSlot[*] specs = {
				{ .name = "scale",  .def_val = 3.0f },
				{ .name = "width",  .def_val = 0.04f },
				{ .name = "depth",  .def_val = 0.80f },
				{ .name = "warp",   .alias1 = "warp_amt", .def_val = 0.45f },
				{ .name = "oct",    .alias1 = "octaves",  .def_val = 3.0f },
				{ .name = "seed",   .def_val = 0.0f },
			};
			self.emit_scalar_slots(e, args, specs[..], result_push: rpush)!;
			self.emit({ .op = EVAL_CRACKS, .target = pat_slot, .aux = field_idx });

		case "wood_grain":
			ScalarArgSlot[*] specs = {
				{ .name = "ring_scale", .alias1 = "scale",    .def_val = 18.0f },
				{ .name = "pore_scale",                       .def_val = 140.0f },
				{ .name = "warp",       .alias1 = "warp_amt", .def_val = 0.45f },
				{ .name = "splits",                           .def_val = 0.25f },
				{ .name = "seed",                             .def_val = 0.0f },
			};
			self.emit_scalar_slots(e, args, specs[..], result_push: rpush)!;
			self.emit({ .op = EVAL_WOOD_GRAIN, .target = pat_slot, .aux = field_idx });

		case "uneven_bricks":
			ScalarArgSlot[*] specs = {
				{ .name = "scale",   .def_val = 4.0f },
				{ .name = "ratio",   .def_val = 2.0f },
				{ .name = "min_len", .def_val = 0.45f },
				{ .name = "max_len", .def_val = 1.55f },
				{ .name = "gap",     .def_val = 0.05f },
				{ .name = "bevel",   .def_val = 0.08f },
				{ .name = "vary",    .def_val = 0.25f },
				{ .name = "seed",    .def_val = 0.0f },
			};
			self.emit_scalar_slots(e, args, specs[..], result_push: rpush)!;
			self.emit({ .op = EVAL_UNEVEN_BRICKS, .target = pat_slot, .aux = field_idx });

		case "weave_grid":
			ScalarArgSlot[*] specs = {
				{ .name = "scale",  .def_val = 12.0f },
				{ .name = "width",  .def_val = 0.72f },
				{ .name = "stitch", .def_val = 1.0f },
				{ .name = "bevel",  .def_val = 0.25f },
				{ .name = "vary",   .def_val = 0.15f },
				{ .name = "seed",   .def_val = 0.0f },
			};
			self.emit_scalar_slots(e, args, specs[..], result_push: rpush)!;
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

	if (slots[8] != lang::NO_EXPR)
	{
		self.fail_fmt(
			self.ast.expr(slots[8]),
			"%s(bevel=...) applies only to built-in stamp shapes (use sd_show(bevel) on custom stamps)",
			callee);
		return TEX_COMPILE_ERROR~;
	}

	TexExprRef[10] refs;
	for (sz i = 0; i < 10; i++)
	{
		if (i == 8) continue;
		refs[i] = slots[i] != lang::NO_EXPR
			? self.compile_scalar(slots[i])!
			: const_scalar_ref(defs[i]);
	}

	TexScatterDesc desc = {
		.is_splatter = is_splatter,
		.cols = refs[0],
		.rows = is_splatter ? refs[0] : refs[1],
		.layers = is_splatter ? refs[1] : const_scalar_ref(1.0f),
		.density = is_splatter ? refs[2] : const_scalar_ref(1.0f),
		.scale = is_splatter ? refs[3] : refs[2],
		.pos_jitter = is_splatter ? const_scalar_ref(0.45f) : refs[3],
		.rot_deg = refs[4],
		.rot_jitter = refs[5],
		.scale_jitter = refs[6],
		.vary = refs[7],
		.seed_off = refs[9],
	};

	// Re-emit local bindings inside the custom stamp so each scatter instance evaluates in cell-local UV space.
	{
		self.warp_depth++;
		defer self.warp_depth--;
		desc.stamp_expr = self.compile_scalar(stamp_id)!;
	}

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
			if ((sym.kind == SYM_PATTERN || sym.kind == SYM_AST_REF)
				&& sym.def_ast != null
				&& sym.def_expr != lang::NO_EXPR)
			{
				TexScopeGuard g = self.enter_sym_scope(e, sym)!;
				defer self.leave_sym_scope(g);
				self.emit_pattern_expr(g.def_expr, pat_slot, field_idx)!;
				return;
			}
		}
	}
	if (e.kind == BLOCK)
	{
		sz saved_syms = self.syms.len();
		sz saved_limit = self.sym_limit;
		defer self.pop_block_syms(saved_syms, saved_limit);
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
			if (sym.kind == SYM_AST_REF && sym.def_ast != null && sym.def_expr != lang::NO_EXPR)
			{
				TexScopeGuard g = self.enter_sym_scope(e, sym)!;
				defer self.leave_sym_scope(g);
				return self.resolve_list_expr(g.def_expr, out_ast, out_floor, out_limit);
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

	TexScopeGuard guard = self.push_scope(list_ast, list_floor, list_limit);
	defer self.leave_sym_scope(guard);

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

	TexScopeGuard guard = self.push_scope(list_ast, list_floor, list_limit);
	defer self.leave_sym_scope(guard);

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

// --- 3D Warp & cell_uv emission ---

fn TexExprRef? TexCompiler.compile_warp_target(&self, lang::ExprId target_id, bool is_color)
{
	if (!is_color) return self.compile_scalar(target_id);
	bool has_alpha = false;
	TexExprRef ref = self.compile_color_expr_ref(target_id, &has_alpha)!;
	if (has_alpha) self.cur_color_has_alpha = true;
	return ref;
}

fn void? TexCompiler.emit_warp_gradient_or_vec3(
	&self,
	lang::Expr* e,
	lang::CallArg[] args,
	bool has_piped,
	lang::ExprId piped_expr,
	bool is_color)
{
	// Distinguish 2-arg scalar warp `warp(target, field, intensity=0.05)`
	// from 4-arg vec3 warp `warp(target, dx, dy, dz, intensity=0.05)`.
	lang::ExprId target_id = has_piped ? piped_expr : lang::NO_EXPR;
	lang::ExprId field_a_id = lang::NO_EXPR;
	lang::ExprId field_b_id = lang::NO_EXPR;
	lang::ExprId field_c_id = lang::NO_EXPR;
	lang::ExprId intensity_id = lang::NO_EXPR;
	lang::ExprId[5] pos_args;
	sz npos = 0;
	bool has_vec_kw = false;

	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (npos >= 5) { self.fail(e, "Too many arguments to 'warp'"); return TEX_COMPILE_ERROR~; }
			pos_args[npos++] = arg.value;
			continue;
		}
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

	sz p = 0;
	if (target_id == lang::NO_EXPR && p < npos) target_id = pos_args[p++];
	bool is_vec3 = has_vec_kw || (npos - p) >= 3;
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
	desc.intensity = intensity_id != lang::NO_EXPR ? self.compile_scalar(intensity_id)! : const_scalar_ref(0.05f);

	// Re-emit local bindings inside target (and scalar gradient field) so warped pos_stack takes effect.
	{
		self.warp_depth++;
		defer self.warp_depth--;
		desc.target = self.compile_warp_target(target_id, is_color)!;
		if (!is_vec3)
		{
			desc.field_a = self.compile_scalar(field_a_id)!;
			desc.kind = is_color ? WARP_COLOR_SCALAR : WARP_SCALAR_FIELD;
		}
	}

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
}

fn void? TexCompiler.emit_dir_warp(
	&self,
	lang::Expr* e,
	lang::CallArg[] args,
	bool has_piped,
	lang::ExprId piped_expr,
	bool is_color)
{
	lang::ExprId target_id = has_piped ? piped_expr : lang::NO_EXPR;
	lang::ExprId field_a_id = lang::NO_EXPR;
	lang::ExprId dir_id = lang::NO_EXPR;
	lang::ExprId intensity_id = lang::NO_EXPR;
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
			continue;
		}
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
	if (target_id == lang::NO_EXPR || field_a_id == lang::NO_EXPR)
	{
		self.fail(e, "dir_warp() requires target and field arguments");
		return TEX_COMPILE_ERROR~;
	}

	TexWarpDesc desc = {
		.kind = is_color ? DIR_WARP_COLOR : DIR_WARP_SCALAR,
		.dir = dir_id != lang::NO_EXPR ? self.compile_dir_arg(dir_id)! : (Vec3f){ 0.0f, -1.0f, 0.0f },
		.field_a = self.compile_scalar(field_a_id)!,
		.intensity = intensity_id != lang::NO_EXPR ? self.compile_scalar(intensity_id)! : const_scalar_ref(0.08f),
	};

	{
		self.warp_depth++;
		defer self.warp_depth--;
		desc.target = self.compile_warp_target(target_id, is_color)!;
	}

	int widx = (int)self.prog.warps.len();
	self.prog.warps.push(desc);
	if (is_color) { self.push_cstack(e, 1)!; } else { self.push_sstack(e, 1)!; }
	self.emit({ .op = EVAL_WARP, .target = widx });
}

fn void? TexCompiler.emit_slope_blur(
	&self,
	lang::Expr* e,
	lang::CallArg[] args,
	bool has_piped,
	lang::ExprId piped_expr,
	bool is_color)
{
	lang::ExprId target_id = has_piped ? piped_expr : lang::NO_EXPR;
	lang::ExprId field_a_id = lang::NO_EXPR;
	lang::ExprId intensity_id = lang::NO_EXPR;
	lang::ExprId samples_id = lang::NO_EXPR;
	lang::ExprId mode_id = lang::NO_EXPR;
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
			continue;
		}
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
		.intensity = intensity_id != lang::NO_EXPR ? self.compile_scalar(intensity_id)! : const_scalar_ref(0.05f),
		.samples = samples,
		.mode = smode,
	};

	// Both target and slope field must re-evaluate at shifted pos_stack coordinates.
	{
		self.warp_depth++;
		defer self.warp_depth--;
		desc.target = self.compile_warp_target(target_id, is_color)!;
		desc.field_a = self.compile_scalar(field_a_id)!;
	}

	int widx = (int)self.prog.warps.len();
	self.prog.warps.push(desc);
	if (is_color) { self.push_cstack(e, 1)!; } else { self.push_sstack(e, 1)!; }
	self.emit({ .op = EVAL_WARP, .target = widx });
}

fn void? TexCompiler.emit_warp_call(
	&self,
	lang::Expr* e,
	lang::CallArg[] args,
	bool has_piped,
	lang::ExprId piped_expr,
	bool is_color)
{
	self.uses_ctx = true;
	switch (e.call.callee)
	{
		case "warp":     self.emit_warp_gradient_or_vec3(e, args, has_piped, piped_expr, is_color)!;
		case "dir_warp": self.emit_dir_warp(e, args, has_piped, piped_expr, is_color)!;
		default:         self.emit_slope_blur(e, args, has_piped, piped_expr, is_color)!;
	}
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
			if (sym.kind == SYM_PATTERN) return (int)sym.reg;
		}
	}
	uint tmp_preg = self.alloc_preg(pe)!;
	self.emit_pattern_expr(pat_id, (int)tmp_preg, 0)!;
	return (int)tmp_preg;
}

fn TexWarpDesc? TexCompiler.compile_cell_uv_desc(&self, CellUvArgs* ca, int pat_reg, TexWarpKind kind)
{
	return {
		.kind = kind,
		.pat_reg = pat_reg,
		.rot_deg = ca.rot_id != lang::NO_EXPR ? self.compile_scalar(ca.rot_id)! : const_scalar_ref(0.0f),
		.jitter_rot = ca.jrot_id != lang::NO_EXPR ? self.compile_scalar(ca.jrot_id)! : const_scalar_ref(0.0f),
		.jitter_offset = ca.joff_id != lang::NO_EXPR ? self.compile_scalar(ca.joff_id)! : const_scalar_ref(1.0f),
		.jitter_scale = ca.jscale_id != lang::NO_EXPR ? self.compile_scalar(ca.jscale_id)! : const_scalar_ref(0.0f),
		.uv_scale = ca.scale_id != lang::NO_EXPR ? self.compile_scalar(ca.scale_id)! : const_scalar_ref(1.0f),
	};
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
	TexWarpDesc desc = self.compile_cell_uv_desc(&ca, pat_reg, is_color ? CELL_UV_COLOR : CELL_UV_SCALAR)!;

	{
		self.warp_depth++;
		defer self.warp_depth--;
		desc.target = self.compile_warp_target(ca.target_id, is_color)!;
	}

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
	TexWarpDesc desc = self.compile_cell_uv_desc(
		&ca, pat_reg, pat_slot >= 0 ? CELL_UV_PATTERN : CELL_UV_SCALAR)!;

	{
		self.warp_depth++;
		defer self.warp_depth--;
		desc.target = pat_slot >= 0
			? self.compile_pattern_slice(ca.target_id, pat_slot, 0)!
			: self.compile_pattern_slice(ca.target_id, -1, field_idx)!;
	}

	int widx = (int)self.prog.warps.len();
	self.prog.warps.push(desc);
	self.prog.is_procedural = true;
	if (pat_slot < 0) self.push_sstack(e, 1)!;
	self.emit({ .op = EVAL_WARP, .target = widx });
}

// --- Vector, direction, and tuple component helpers ---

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
				TexScopeGuard g = self.enter_sym_scope(site, sym)!;
				defer self.leave_sym_scope(g);
				self.emit_tuple_comp_scalar(g.def_expr, comp, site, negate)!;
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
				&& sym.def_expr != lang::NO_EXPR)
			{
				TexScopeGuard g = self.enter_sym_scope(e, sym)!;
				defer self.leave_sym_scope(g);
				self.emit_vec3_to_sstack(g.def_expr, what, allow_scalar, negate)!;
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
				&& sym.def_expr != lang::NO_EXPR)
			{
				TexScopeGuard g = self.enter_sym_scope(e, sym)!;
				defer self.leave_sym_scope(g);
				return self.compile_vec3_exprs(g.def_expr, what, allow_scalar, allow_axis, negate);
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
				&& sym.def_expr != lang::NO_EXPR)
			{
				TexScopeGuard g = self.enter_sym_scope(e, sym)!;
				defer self.leave_sym_scope(g);
				return self.compile_vec2_exprs(g.def_expr, what, allow_scalar);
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

fn Vec3f? TexCompiler.compile_dir_arg(&self, lang::ExprId id)
{
	lang::Expr* e = self.ast.expr(id);
	TexExprRef[3] refs = self.compile_vec3_exprs(id, "dir_warp(dir=...)", allow_scalar: false, allow_axis: true)!;
	if (!refs[0].is_const || !refs[1].is_const || !refs[2].is_const)
	{
		self.fail(e, "dir_warp(dir=...) components must be constant numbers");
		return TEX_COMPILE_ERROR~;
	}
	Vec3f d = kmath::vec3f_safe_norm({ refs[0].const_val, refs[1].const_val, refs[2].const_val });
	if (d.dot(d) < 0.5f) return { 0.0f, -1.0f, 0.0f };
	return d;
}

// --- 3D spatial masks & projected 2D decals ---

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

fn int? TexCompiler.compile_decal_desc(&self, lang::Expr* e, DecalProjArgs* da, DecalExpect expect)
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
	TexExprRef depth_r = da.depth_id != lang::NO_EXPR ? self.compile_scalar(da.depth_id)! : const_scalar_ref(0.15f);
	TexExprRef mirror_r = da.mirror_id != lang::NO_EXPR ? self.compile_scalar(da.mirror_id)! : const_scalar_ref(0.0f);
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
		if (expect == SCALAR)
		{
			self.fail(e, "decal_proj() with an image path returns RGBA color; use .a or .luma for a scalar mask");
			return TEX_COMPILE_ERROR~;
		}
		uint layer_idx = da.layer_id != lang::NO_EXPR
			? self.compile_const_layer_arg(da.layer_id, "decal_proj()")!
			: 0u;
		desc.kind = DECAL_IMAGE;
		desc.image_idx = self.load_tex_image_cached(self.ast.expr(da.source_id), raw_path, layer_idx)!;
		desc.target_has_alpha = true;
	}
	else
	{
		if (da.layer_id != lang::NO_EXPR)
		{
			self.fail(e, "decal_proj(layer=...) is only valid when source is an image path");
			return TEX_COMPILE_ERROR~;
		}
		bool src_is_color = self.infer_expr_type(da.source_id) == TY_COLOR;
		if (expect == SCALAR && src_is_color)
		{
			self.fail(e, "decal_proj() with a color source returns RGBA color; use .a or .luma for a scalar mask");
			return TEX_COMPILE_ERROR~;
		}
		if (expect == COLOR && !src_is_color)
		{
			self.fail(e, "decal_proj() with a scalar source returns a scalar mask; pass a color/RGBA expression or image path for color output");
			return TEX_COMPILE_ERROR~;
		}

		self.warp_depth++;
		defer self.warp_depth--;
		if (src_is_color)
		{
			desc.target = self.compile_color_expr_ref(da.source_id, &desc.target_has_alpha)!;
			desc.kind = DECAL_COLOR;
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

	int didx = self.compile_decal_desc(e, &da, is_color ? COLOR : SCALAR)!;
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

// --- 2D spatial filter passes ---

struct SpatialCallArgs @local
{
	lang::ExprId input_id;
	lang::ExprId radius_id;
	lang::ExprId strength_id;
	lang::ExprId angle_id;
	lang::ExprId threshold_id;
}

fn void? TexCompiler.bind_spatial_pos_arg(
	&self,
	lang::Expr* e,
	SpatialOpKind op,
	SpatialCallArgs* sa,
	sz* pos,
	lang::ExprId val)
{
	if (sa.input_id == lang::NO_EXPR && *pos == 0)
	{
		sa.input_id = val;
		(*pos)++;
		return;
	}
	switch (op)
	{
		case CACHE:
			break;
		case DIR_BLUR:
			if (sa.angle_id == lang::NO_EXPR) { sa.angle_id = val; (*pos)++; return; }
			if (sa.radius_id == lang::NO_EXPR) { sa.radius_id = val; (*pos)++; return; }
		case EDGE_DETECT:
			if (sa.radius_id == lang::NO_EXPR) { sa.radius_id = val; (*pos)++; return; }
			if (sa.threshold_id == lang::NO_EXPR) { sa.threshold_id = val; (*pos)++; return; }
			if (sa.strength_id == lang::NO_EXPR) { sa.strength_id = val; (*pos)++; return; }
		case SHARPEN:
		case HEIGHT_CURV:
		case HEIGHT_AO:
			if (sa.radius_id == lang::NO_EXPR) { sa.radius_id = val; (*pos)++; return; }
			if (sa.strength_id == lang::NO_EXPR) { sa.strength_id = val; (*pos)++; return; }
		case BLUR:
		case BEVEL_MAP:
		case DILATE:
		case ERODE:
			if (sa.radius_id == lang::NO_EXPR) { sa.radius_id = val; (*pos)++; return; }
	}
	self.fail_fmt(e, "Too many positional arguments to '%s'", e.call.callee);
	return TEX_COMPILE_ERROR~;
}

fn SpatialCallArgs? TexCompiler.parse_spatial_args(
	&self,
	lang::Expr* e,
	SpatialOpKind op,
	lang::CallArg[] args,
	bool has_piped,
	lang::ExprId piped_expr)
{
	SpatialCallArgs sa = {
		.input_id = has_piped ? piped_expr : lang::NO_EXPR,
		.radius_id = lang::NO_EXPR,
		.strength_id = lang::NO_EXPR,
		.angle_id = lang::NO_EXPR,
		.threshold_id = lang::NO_EXPR,
	};
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.bind_spatial_pos_arg(e, op, &sa, &pos, arg.value)!;
			continue;
		}
		switch (arg.name)
		{
			case "input":
			case "h":
			case "mask":
			case "x":
				sa.input_id = arg.value;
			case "radius":
				if (op == CACHE)
				{
					self.fail_fmt(e, "Unknown spatial filter argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
				}
				sa.radius_id = arg.value;
			case "width":
				if (op != EDGE_DETECT)
				{
					self.fail_fmt(e, "Unknown spatial filter argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
				}
				sa.radius_id = arg.value;
			case "angle":
				if (op != DIR_BLUR)
				{
					self.fail_fmt(e, "Unknown spatial filter argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
				}
				sa.angle_id = arg.value;
			case "threshold":
			case "thresh":
				if (op != EDGE_DETECT)
				{
					self.fail_fmt(e, "Unknown spatial filter argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
				}
				sa.threshold_id = arg.value;
			case "strength":
			case "amount":
				if (op == BLUR || op == BEVEL_MAP || op == DIR_BLUR || op == DILATE || op == ERODE || op == CACHE)
				{
					self.fail_fmt(e, "Unknown spatial filter argument '%s'", arg.name);
					return TEX_COMPILE_ERROR~;
				}
				sa.strength_id = arg.value;
			default:
				self.fail_fmt(e, "Unknown spatial filter argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}

	if (sa.input_id == lang::NO_EXPR)
	{
		self.fail_fmt(e, "'%s' requires an input scalar expression", e.call.callee);
		return TEX_COMPILE_ERROR~;
	}
	return sa;
}

fn float? TexCompiler.compile_spatial_const(&self, lang::Expr* e, lang::ExprId id, String param_name, float def_val)
{
	if (id == lang::NO_EXPR) return def_val;
	TexExprRef r = self.compile_scalar(id)!;
	if (!r.is_const)
	{
		self.fail_fmt2(e, "%s(%s=...) must be a constant number", e.call.callee, param_name);
		return TEX_COMPILE_ERROR~;
	}
	return r.const_val;
}

fn void? TexCompiler.emit_spatial_call(
	&self,
	lang::Expr* e,
	lang::CallArg[] args,
	bool has_piped,
	lang::ExprId piped_expr)
{
	SpatialOpKind op;
	float def_radius = 2.0f;
	switch (e.call.callee)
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

	SpatialCallArgs sa = self.parse_spatial_args(e, op, args, has_piped, piped_expr)!;
	float radius = math::clamp(self.compile_spatial_const(e, sa.radius_id, "radius", def_radius)!, 1.0f, 32.0f);
	float strength = math::max(0.0f, self.compile_spatial_const(e, sa.strength_id, "strength", 1.0f)!);
	float angle = self.compile_spatial_const(e, sa.angle_id, "angle", 0.0f)!;
	float threshold = math::clamp(self.compile_spatial_const(e, sa.threshold_id, "threshold", 0.15f)!, 0.005f, 1.0f);

	// Inside fallback re-emission or non-buffer warp targets, evaluate scalar input directly
	// instead of allocating duplicate 2D UV spatial passes.
	if (self.fallback_depth > 0 || (self.warp_depth > 0 && op != CACHE))
	{
		self.emit_scalar_node(sa.input_id)!;
		return;
	}

	TexExprRef input_ref;
	TexExprRef fallback_ref;
	{
		int prev_warp_depth = self.warp_depth;
		defer self.warp_depth = prev_warp_depth;

		self.warp_depth = 0;
		input_ref = self.compile_scalar(sa.input_id)!;

		if (op == HEIGHT_CURV || op == HEIGHT_AO || op == EDGE_DETECT || op == CACHE)
		{
			self.warp_depth = prev_warp_depth > 0 ? prev_warp_depth : 1;
			self.fallback_depth++;
			defer self.fallback_depth--;
			fallback_ref = self.compile_scalar(sa.input_id)!;
		}
	}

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
	});

	self.uses_ctx = true;
	self.prog.is_procedural = true;
	self.push_sstack(e, 1)!;
	self.emit({ .op = READ_BUF, .target = (int)pass_idx });
}

// --- 3D Noise & 2D SDF emitters ---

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
			ScalarArgSlot[*] specs = {
				{ .name = "scale", .required = true },
				{ .name = "seed",  .def_val = 0.0f },
			};
			self.emit_scalar_slots(e, args, specs[..])!;
			TexOpKind op = fn_name == "perlin" ? NOISE_PERLIN
				: (fn_name == "worley" ? NOISE_WORLEY : NOISE_WORLEY_EDGE);
			self.emit({ .op = op });

		case "scratches":
			ScalarArgSlot[*] specs = {
				{ .name = "scale",    .def_val = 12.0f },
				{ .name = "layers",   .def_val = 4.0f },
				{ .name = "length",   .alias1 = "len",          .def_val = 0.55f },
				{ .name = "width",    .def_val = 0.055f },
				{ .name = "waviness", .alias1 = "wave",         .def_val = 0.18f },
				{ .name = "angle",    .alias1 = "angle_deg",    .def_val = 0.0f },
				{ .name = "jitter",   .alias1 = "angle_jitter", .def_val = 1.0f },
				{ .name = "seed",     .def_val = 0.0f },
			};
			self.emit_scalar_slots(e, args, specs[..])!;
			self.emit({ .op = NOISE_SCRATCHES });

		case "fibers":
			ScalarArgSlot[*] specs = {
				{ .name = "scale",    .def_val = 28.0f },
				{ .name = "length",   .alias1 = "len",          .def_val = 0.65f },
				{ .name = "width",    .def_val = 0.08f },
				{ .name = "waviness", .alias1 = "wave",         .def_val = 0.25f },
				{ .name = "angle",    .alias1 = "angle_deg",    .def_val = 0.0f },
				{ .name = "jitter",   .alias1 = "angle_jitter", .def_val = 0.35f },
				{ .name = "seed",     .def_val = 0.0f },
			};
			self.emit_scalar_slots(e, args, specs[..])!;
			self.emit({ .op = NOISE_FIBERS });

		case "fbm":
		case "ridged":
			ScalarArgSlot[*] specs = {
				{ .name = "scale",   .required = true },
				{ .name = "octaves", .alias1 = "oct", .def_val = 4.0f },
				{ .name = "seed",    .def_val = 0.0f },
			};
			self.emit_scalar_slots(e, args, specs[..])!;
			self.emit({ .op = fn_name == "fbm" ? NOISE_FBM : NOISE_RIDGED });

		case "warped":
			ScalarArgSlot[*] specs = {
				{ .name = "scale",    .required = true },
				{ .name = "strength", .alias1 = "warp", .def_val = 0.65f },
				{ .name = "seed",     .def_val = 0.0f },
			};
			self.emit_scalar_slots(e, args, specs[..])!;
			self.emit({ .op = NOISE_WARPED });

		case "brushed":
			ScalarArgSlot[*] specs = {
				{ .required = true },
				{ .required = true },
				{ .required = true },
				{ .name = "seed", .def_val = 0.0f },
			};
			self.emit_scalar_slots(e, args, specs[..], missing_msg: "'brushed' requires 3 axis scale arguments (sx, sy, sz)")!;
			self.emit({ .op = NOISE_BRUSHED });

		case "drips":
			ScalarArgSlot[*] specs = {
				{ .name = "scale",   .def_val = 4.0f },
				{ .name = "stretch", .def_val = 1.0f },
				{ .name = "seed",    .def_val = 0.0f },
			};
			self.emit_scalar_slots(e, args, specs[..])!;
			self.emit({ .op = NOISE_DRIPS });

		case "cell_id":
			ScalarArgSlot[*] specs = {
				{ .name = "scale", .def_val = 4.0f },
				{ .name = "seed",  .def_val = 0.0f },
			};
			self.emit_scalar_slots(e, args, specs[..])!;
			self.emit({ .op = NOISE_CELL_ID });

		case "fbm_aniso":
			ScalarArgSlot[*] specs = {
				{ .name = "sx",   .required = true },
				{ .name = "sy",   .required = true },
				{ .name = "sz",   .required = true },
				{ .name = "oct",  .alias1 = "octaves", .def_val = 5.0f },
				{ .name = "seed", .def_val = 0.0f },
			};
			self.emit_scalar_slots(e, args, specs[..], missing_msg: "'fbm_aniso' requires 3 axis scale arguments (sx, sy, sz)")!;
			self.emit({ .op = NOISE_FBM_ANISO });

		case "hammered":
			ScalarArgSlot[*] specs = {
				{ .name = "scale", .def_val = 24.0f },
				{ .name = "depth", .def_val = 1.0f },
				{ .name = "seed",  .def_val = 0.0f },
			};
			self.emit_scalar_slots(e, args, specs[..])!;
			self.emit({ .op = NOISE_HAMMERED });

		case "micro_pitting":
			ScalarArgSlot[*] specs = {
				{ .name = "scale",   .def_val = 65.0f },
				{ .name = "density", .def_val = 0.45f },
				{ .name = "seed",    .def_val = 0.0f },
			};
			self.emit_scalar_slots(e, args, specs[..])!;
			self.emit({ .op = NOISE_MICRO_PITTING });

		case "grunge":
		case "grunge_stains":
			ScalarArgSlot[*] specs = {
				{ .name = "scale", .def_val = 8.0f },
				{ .name = "seed",  .def_val = 0.0f },
			};
			self.emit_scalar_slots(e, args, specs[..])!;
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
			ScalarArgSlot[*] specs = {
				{ .name = "r",  .alias1 = "radius", .def_val = 0.35f },
				{ .name = "cx", .alias1 = "x",      .def_val = 0.5f },
				{ .name = "cy", .alias1 = "y",      .def_val = 0.5f },
			};
			self.emit_scalar_slots(e, args, specs[..])!;
			self.emit({ .op = SD_CIRCLE });

		case "sd_box":
			if (has_piped) { self.fail(e, "sd_box() cannot receive a piped input"); return TEX_COMPILE_ERROR~; }
			self.uses_ctx = true;
			ScalarArgSlot[*] specs = {
				{ .name = "w",  .alias1 = "width",  .def_val = 0.5f },
				{ .name = "h",  .alias1 = "height", .def_val = 0.5f },
				{ .name = "r",  .alias1 = "round",  .alias2 = "radius", .def_val = 0.0f },
				{ .name = "cx", .alias1 = "x",      .def_val = 0.5f },
				{ .name = "cy", .alias1 = "y",      .def_val = 0.5f },
			};
			self.emit_scalar_slots(e, args, specs[..])!;
			self.emit({ .op = SD_BOX });

		case "sd_polygon":
			if (has_piped) { self.fail(e, "sd_polygon() cannot receive a piped input"); return TEX_COMPILE_ERROR~; }
			self.uses_ctx = true;
			ScalarArgSlot[*] specs = {
				{ .name = "sides", .alias1 = "n",      .def_val = 6.0f },
				{ .name = "r",     .alias1 = "radius", .def_val = 0.35f },
				{ .name = "round", .def_val = 0.0f },
				{ .name = "rot",   .alias1 = "angle",  .alias2 = "rotation", .def_val = 0.0f },
				{ .name = "cx",    .alias1 = "x",      .def_val = 0.5f },
				{ .name = "cy",    .alias1 = "y",      .def_val = 0.5f },
			};
			self.emit_scalar_slots(e, args, specs[..])!;
			self.emit({ .op = SD_POLYGON });

		case "sd_capsule":
			if (has_piped) { self.fail(e, "sd_capsule() cannot receive a piped input"); return TEX_COMPILE_ERROR~; }
			self.uses_ctx = true;
			ScalarArgSlot[*] specs = {
				{ .name = "len", .alias1 = "length", .def_val = 0.4f },
				{ .name = "r",   .alias1 = "radius", .def_val = 0.12f },
				{ .name = "rot", .alias1 = "angle",  .alias2 = "rotation", .def_val = 0.0f },
				{ .name = "cx",  .alias1 = "x",      .def_val = 0.5f },
				{ .name = "cy",  .alias1 = "y",      .def_val = 0.5f },
			};
			self.emit_scalar_slots(e, args, specs[..])!;
			self.emit({ .op = SD_CAPSULE });

		case "sd_ring":
			if (has_piped) { self.fail(e, "sd_ring() cannot receive a piped input"); return TEX_COMPILE_ERROR~; }
			self.uses_ctx = true;
			ScalarArgSlot[*] specs = {
				{ .name = "r",     .alias1 = "radius", .def_val = 0.35f },
				{ .name = "width", .alias1 = "w",      .def_val = 0.08f },
				{ .name = "cx",    .alias1 = "x",      .def_val = 0.5f },
				{ .name = "cy",    .alias1 = "y",      .def_val = 0.5f },
			};
			self.emit_scalar_slots(e, args, specs[..])!;
			self.emit({ .op = SD_RING });

		case "sd_cross":
			if (has_piped) { self.fail(e, "sd_cross() cannot receive a piped input"); return TEX_COMPILE_ERROR~; }
			self.uses_ctx = true;
			ScalarArgSlot[*] specs = {
				{ .name = "size",  .alias1 = "s",     .def_val = 0.4f },
				{ .name = "arm",   .alias1 = "width", .def_val = 0.12f },
				{ .name = "round", .alias1 = "r",     .def_val = 0.0f },
				{ .name = "cx",    .alias1 = "x",     .def_val = 0.5f },
				{ .name = "cy",    .alias1 = "y",     .def_val = 0.5f },
			};
			self.emit_scalar_slots(e, args, specs[..])!;
			self.emit({ .op = SD_CROSS });

		case "sd_union":
		case "sd_sub":
		case "sd_intersect":
			ScalarArgSlot[*] specs = {
				{ .name = "a", .required = true },
				{ .name = "b", .required = true },
			};
			self.emit_scalar_slots(
				e, args, specs[..], has_piped: has_piped, piped_expr: piped_expr,
				missing_msg: "SDF boolean op requires two signed distance arguments (a, b)")!;
			TexOpKind op = fn_name == "sd_union" ? SD_UNION : (fn_name == "sd_sub" ? SD_SUB : SD_INTERSECT);
			self.emit({ .op = op });

		case "sd_smin":
		case "sd_smax":
			ScalarArgSlot[*] specs = {
				{ .name = "a", .required = true },
				{ .name = "b", .required = true },
				{ .name = "k", .alias1 = "r", .alias2 = "radius", .def_val = 0.05f },
			};
			self.emit_scalar_slots(
				e, args, specs[..], has_piped: has_piped, piped_expr: piped_expr,
				missing_msg: "Smooth SDF op requires two signed distance arguments (a, b)")!;
			self.emit({ .op = fn_name == "sd_smin" ? SD_SMIN : SD_SMAX });

		case "sd_annular":
			ScalarArgSlot[*] specs = {
				{ .name = "d", .alias1 = "x", .required = true },
				{ .name = "r", .alias1 = "width", .alias2 = "radius", .def_val = 0.05f },
			};
			self.emit_scalar_slots(
				e, args, specs[..], has_piped: has_piped, piped_expr: piped_expr,
				missing_msg: "sd_annular() requires a signed distance input")!;
			self.emit({ .op = SD_ANNULAR });

		case "sd_show":
			ScalarArgSlot[*] specs = {
				{ .name = "d",     .alias1 = "x", .required = true },
				{ .name = "bevel", .alias1 = "b", .def_val = 0.05f },
			};
			self.emit_scalar_slots(
				e, args, specs[..], has_piped: has_piped, piped_expr: piped_expr,
				missing_msg: "sd_show() requires a signed distance input")!;
			self.emit({ .op = SD_SHOW });

		default:
			unreachable();
	}
}

// --- Scalar expression compiler ---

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
			ScalarArgSlot[*] specs = {
				{ .name = "x",        .alias1 = "v", .required = true },
				{ .name = "in_low",   .def_val = 0.0f },
				{ .name = "in_high",  .def_val = 1.0f },
				{ .name = "gamma",    .def_val = 1.0f },
				{ .name = "out_low",  .def_val = 0.0f },
				{ .name = "out_high", .def_val = 1.0f },
			};
			self.emit_scalar_slots(
				e, args, specs[..], has_piped: has_piped, piped_expr: piped_expr,
				missing_msg: "levels() requires an input value")!;
			self.emit({ .op = FN_LEVELS });
			return;

		case "hist_scan":
			ScalarArgSlot[*] specs = {
				{ .name = "x",        .alias1 = "v",        .required = true },
				{ .name = "pos",      .alias1 = "position", .def_val = 0.5f },
				{ .name = "contrast", .def_val = 0.5f },
			};
			self.emit_scalar_slots(
				e, args, specs[..], has_piped: has_piped, piped_expr: piped_expr,
				missing_msg: "hist_scan() requires an input value")!;
			self.emit({ .op = FN_HIST_SCAN });
			return;

		case "hist_range":
			ScalarArgSlot[*] specs = {
				{ .name = "x",     .alias1 = "v",        .required = true },
				{ .name = "pos",   .alias1 = "position", .def_val = 0.5f },
				{ .name = "range", .def_val = 0.5f },
			};
			self.emit_scalar_slots(
				e, args, specs[..], has_piped: has_piped, piped_expr: piped_expr,
				missing_msg: "hist_range() requires an input value")!;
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
			ImageChannel chan = LUMA;
			if (chan_id != lang::NO_EXPR)
			{
				String cstr = self.resolve_string_arg(chan_id, "image_gray channel")!;
				chan = self.parse_image_channel(self.ast.expr(chan_id), cstr)!;
			}
			ImageSampleMode imode = TRIPLANAR;
			if (mode_id != lang::NO_EXPR)
			{
				String mstr = self.resolve_string_arg(mode_id, "image_gray mode")!;
				imode = self.parse_image_mode(self.ast.expr(mode_id), mstr)!;
			}
			uint layer_idx = layer_id != lang::NO_EXPR
				? self.compile_const_layer_arg(layer_id, "image_gray()")!
				: 0u;
			int img_idx = self.load_tex_image_cached(self.ast.expr(path_id), raw_path, layer_idx)!;
			if (imode == UV) self.prog.uses_uv_images = true;
			self.uses_ctx = true;
			if (scale_id != lang::NO_EXPR) { self.emit_scalar_node(scale_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 1.0f }); }
			self.emit({
				.op = SAMPLE_IMAGE_GRAY,
				.target = img_idx,
				.aux = ((int)imode.ordinal << 3) | (int)chan.ordinal,
			});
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

fn void? TexCompiler.emit_scalar_ident(&self, lang::Expr* e)
{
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
				if (self.warp_depth > 0 && self.fallback_depth == 0 && sym.has_spatial_pass)
				{
					// Snapshot fields before `compile_scalar` because it may reallocate `self.syms`.
					sz sp_idx = (sz)sym.spatial_pass_idx;
					lang::Program* def_ast = sym.def_ast;
					lang::ExprId def_expr = sym.def_expr;
					sz def_floor = sym.def_sym_floor;
					sz def_limit = sym.def_sym_limit;
					if (sp_idx < self.prog.spatial_passes.len()
						&& !self.prog.spatial_passes[sp_idx].fallback_expr.valid
						&& def_ast != null
						&& def_expr != lang::NO_EXPR
						&& self.reemit_depth < MAX_TEX_REEMIT_DEPTH)
					{
						TexScopeGuard g = self.push_scope(def_ast, def_floor, def_limit, def_expr, count_reemit: true);
						self.fallback_depth++;
						defer
						{
							self.fallback_depth--;
							self.leave_sym_scope(g);
						}
						TexExprRef fb = self.compile_scalar(def_expr)!;
						self.prog.spatial_passes.get_ref(sp_idx).fallback_expr = fb;
					}
					self.uses_ctx = true;
					self.push_sstack(e, 1)!;
					self.emit({ .op = READ_BUF, .target = (int)sp_idx });
					return;
				}
				if (self.warp_depth > 0 && sym.def_ast != null && sym.def_expr != lang::NO_EXPR)
				{
					TexScopeGuard g = self.enter_sym_scope(e, sym)!;
					defer self.leave_sym_scope(g);
					self.emit_scalar_node(g.def_expr)!;
					return;
				}
				self.uses_ctx = true;
				self.push_sstack(e, 1)!;
				self.emit({ .op = LOAD_SREG, .target = (int)sym.reg });
				return;

			case SYM_AST_REF:
				TexScopeGuard g = self.enter_sym_scope(e, sym)!;
				defer self.leave_sym_scope(g);
				self.emit_scalar_node(g.def_expr)!;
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
		case "seam_dist":
			self.uses_ctx = true;
			self.prog.uses_seams = true;
			self.push_sstack(e, 1)!;
			self.emit({ .op = LOAD_SEAM_DIST });
		case "seam_dot":
			self.uses_ctx = true;
			self.prog.uses_seams = true;
			self.push_sstack(e, 1)!;
			self.emit({ .op = LOAD_SEAM_DOT });
		case "ground_dist":
			self.uses_ctx = true;
			self.prog.uses_seams = true;
			self.push_sstack(e, 1)!;
			self.emit({ .op = LOAD_GROUND_DIST });
		case "sky_exposure":
			self.uses_ctx = true;
			self.prog.uses_seams = true;
			self.push_sstack(e, 1)!;
			self.emit({ .op = LOAD_SKY_EXPOSURE });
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
}

fn void? TexCompiler.emit_scalar_binary(&self, lang::Expr* e)
{
	if (e.binary.op == AND)
	{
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
			self.emit_scalar_ident(e)!;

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
			self.emit_scalar_binary(e)!;

		case TERNARY:
			if (e.ternary.else_expr == lang::NO_EXPR)
			{
				self.fail(e, "if expression in material shader requires an 'else' branch");
				return TEX_COMPILE_ERROR~;
			}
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
			defer self.pop_block_syms(saved_syms, saved_limit);
			self.compile_block_stmts(e)!;
			self.emit_scalar_node(e.block.result)!;

		case ASSEMBLE:
			sz saved_syms = self.syms.len();
			sz saved_limit = self.sym_limit;
			defer self.pop_block_syms(saved_syms, saved_limit);
			lang::StmtId[] stmts = self.ast.block_stmt_slice(e.assemble.stmt_start, e.assemble.stmt_count);
			lang::ExprId res_id = lang::NO_EXPR;
			foreach (i, sid : stmts)
			{
				lang::Stmt st = *self.ast.stmt(sid);
				if (st.kind == ASSIGN)
				{
					self.bind_local_assign(st.assign.name, st.assign.value)!;
					if (i + 1 == stmts.len && st.assign.name == "out" && res_id == lang::NO_EXPR)
					{
						res_id = st.assign.value;
					}
				}
				else if (st.kind == EXPR)
				{
					if (res_id != lang::NO_EXPR)
					{
						self.fail(e, "Material shader block must contain a single result expression");
						return TEX_COMPILE_ERROR~;
					}
					res_id = st.expr.value;
				}
				else
				{
					self.fail_at(st.line, st.col, "Unsupported statement inside material shader block");
					return TEX_COMPILE_ERROR~;
				}
			}
			if (res_id == lang::NO_EXPR)
			{
				self.fail(e, "Material shader block must end with a result expression");
				return TEX_COMPILE_ERROR~;
			}
			self.emit_scalar_node(res_id)!;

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
			ImageSampleMode imode = is_norm_fn ? UV : TRIPLANAR;
			if (mode_id != lang::NO_EXPR)
			{
				String mstr = self.resolve_string_arg(mode_id, is_norm_fn ? "image_normal mode" : "image_color mode")!;
				imode = self.parse_image_mode(self.ast.expr(mode_id), mstr)!;
			}
			uint layer_idx = layer_id != lang::NO_EXPR
				? self.compile_const_layer_arg(layer_id, is_norm_fn ? "image_normal()" : "image_color()")!
				: 0u;
			int img_idx = self.load_tex_image_cached(self.ast.expr(path_id), raw_path, layer_idx)!;
			if (imode == UV) self.prog.uses_uv_images = true;
			self.uses_ctx = true;
			if (!is_norm_fn) self.cur_color_has_alpha = true;
			if (scale_id != lang::NO_EXPR) { self.emit_scalar_node(scale_id)!; }
			else { self.push_sstack(e, 1)!; self.emit({ .op = PUSH_CONST, .imm = 1.0f }); }
			self.cur_sstack--;
			self.push_cstack(e, 1)!;
			self.emit({
				.op = SAMPLE_IMAGE_COLOR,
				.target = img_idx,
				.aux = (int)imode.ordinal | (flip_y ? 2 : 0),
			});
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

fn void? TexCompiler.emit_color_ident(&self, lang::Expr* e)
{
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
				if (self.warp_depth > 0 && sym.def_ast != null && sym.def_expr != lang::NO_EXPR)
				{
					TexScopeGuard g = self.enter_sym_scope(e, sym)!;
					defer self.leave_sym_scope(g);
					self.emit_color_node(g.def_expr)!;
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
				TexScopeGuard g = self.enter_sym_scope(e, sym)!;
				defer self.leave_sym_scope(g);
				self.emit_color_node(g.def_expr)!;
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
			self.fail_fmt(
				e,
				b.is_string ? "String variable '%s' cannot be used as a color" : "Scalar variable '%s' cannot be used as a color",
				e.name);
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
			self.emit_color_ident(e)!;

		case TERNARY:
			if (e.ternary.else_expr == lang::NO_EXPR)
			{
				self.fail(e, "if expression in material shader requires an 'else' branch");
				return TEX_COMPILE_ERROR~;
			}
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
			defer self.pop_block_syms(saved_syms, saved_limit);
			self.compile_block_stmts(e)!;
			self.emit_color_node(e.block.result)!;

		case ASSEMBLE:
			sz saved_syms = self.syms.len();
			sz saved_limit = self.sym_limit;
			defer self.pop_block_syms(saved_syms, saved_limit);
			lang::StmtId[] stmts = self.ast.block_stmt_slice(e.assemble.stmt_start, e.assemble.stmt_count);
			lang::ExprId res_id = lang::NO_EXPR;
			foreach (i, sid : stmts)
			{
				lang::Stmt st = *self.ast.stmt(sid);
				if (st.kind == ASSIGN)
				{
					self.bind_local_assign(st.assign.name, st.assign.value)!;
					if (i + 1 == stmts.len && st.assign.name == "out" && res_id == lang::NO_EXPR)
					{
						res_id = st.assign.value;
					}
				}
				else if (st.kind == EXPR)
				{
					if (res_id != lang::NO_EXPR)
					{
						self.fail(e, "Material shader block must contain a single result expression");
						return TEX_COMPILE_ERROR~;
					}
					res_id = st.expr.value;
				}
				else
				{
					self.fail_at(st.line, st.col, "Unsupported statement inside material shader block");
					return TEX_COMPILE_ERROR~;
				}
			}
			if (res_id == lang::NO_EXPR)
			{
				self.fail(e, "Material shader block must end with a result expression");
				return TEX_COMPILE_ERROR~;
			}
			self.emit_color_node(res_id)!;

		default:
			self.fail(e, "Expected hex string, (r, g, b[, a]) tuple, gradient, color filter, or bound color variable");
			return TEX_COMPILE_ERROR~;
	}
}
