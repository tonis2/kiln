module kiln_parser_test @test;

import std::core::test;
import std::collections::list;
import kiln::lang;

fn void test_crate_multiline_program()
{
	String src =
`# Wooden shipping crate
material wood = color("#8b5a2b")
  # matte weathered planks
  | roughness(0.75)

material iron = color("#3a3a3a")
  | metallic(0.85)
  | roughness(0.35)

def latch(w=0.08, h=0.12, d=0.04) =
  box(w, h, d)
  | bevel(0.005, segments=2)
  | mat(iron)

body = box(
  1.0,
  0.6,
  0.8,
)
  | bevel(0.02)
  | move(0, 0.3, 0)
  | mat(wood)

lid_y = body.max.y + 0.05
latches = [latch() | move(x, 0.58, 0.41) for x in [-0.38, 0.38]]
first_latch = latches[0]
merge(body, latches)
`;

	// Copy into a temporary buffer and free it right after parsing to prove Program owns its source.
	String scratch_src = src.copy(mem);
	DString err;
	err.init(mem);
	defer err.free();

	Program prog = lang::parse_program(scratch_src, mem, &err)!!;
	scratch_src.free(mem);
	defer prog.free();

	test::eq(err.len(), 0);
	test::eq(prog.top_stmts.len(), 8);

	// 0: material wood = color("#8b5a2b") | roughness(0.75)
	Stmt* s0 = prog.stmt(prog.top_stmts[0]);
	test::eq(s0.kind, StmtKind.MATERIAL);
	test::eq(s0.material.name, "wood");
	test::eq(s0.line, 2);
	test::eq(s0.col, 1);
	Expr* s0_val = prog.expr(s0.material.value);
	test::eq(s0_val.kind, ExprKind.PIPE);
	Expr* s0_lhs = prog.expr(s0_val.pipe.left);
	test::eq(s0_lhs.kind, ExprKind.CALL);
	test::eq(s0_lhs.call.callee, "color");
	CallArg[] s0_args = prog.call_arg_slice(s0_lhs.call.arg_start, s0_lhs.call.arg_count);
	test::eq(s0_args.len, 1);
	test::eq(s0_args[0].name, "");
	test::eq(prog.expr(s0_args[0].value).kind, ExprKind.STRING);
	test::eq(prog.expr(s0_args[0].value).text, "#8b5a2b");

	// 1: material iron = color(...) | metallic(0.85) | roughness(0.35) (left-associative)
	Stmt* s1 = prog.stmt(prog.top_stmts[1]);
	test::eq(s1.kind, StmtKind.MATERIAL);
	test::eq(s1.material.name, "iron");
	Expr* s1_outer = prog.expr(s1.material.value);
	test::eq(s1_outer.kind, ExprKind.PIPE);
	test::eq(prog.expr(s1_outer.pipe.right).call.callee, "roughness");
	Expr* s1_inner = prog.expr(s1_outer.pipe.left);
	test::eq(s1_inner.kind, ExprKind.PIPE);
	test::eq(prog.expr(s1_inner.pipe.left).call.callee, "color");
	test::eq(prog.expr(s1_inner.pipe.right).call.callee, "metallic");

	// 2: def latch(w=0.08, h=0.12, d=0.04) = box(w, h, d) | bevel(0.005, segments=2) | mat(iron)
	Stmt* s2 = prog.stmt(prog.top_stmts[2]);
	test::eq(s2.kind, StmtKind.DEF);
	test::eq(s2.fn_def.name, "latch");
	ParamDef[] params = prog.param_slice(s2.fn_def.param_start, s2.fn_def.param_count);
	test::eq(params.len, 3);
	test::eq(params[0].name, "w");
	test::eq_approx(prog.expr(params[0].default_value).num, 0.08, delta: 1e-12);
	test::eq(params[1].name, "h");
	test::eq_approx(prog.expr(params[1].default_value).num, 0.12, delta: 1e-12);
	test::eq(params[2].name, "d");
	test::eq_approx(prog.expr(params[2].default_value).num, 0.04, delta: 1e-12);

	Expr* def_pipe = prog.expr(s2.fn_def.body);
	test::eq(def_pipe.kind, ExprKind.PIPE);
	test::eq(prog.expr(def_pipe.pipe.right).call.callee, "mat");
	Expr* bevel_call = prog.expr(prog.expr(def_pipe.pipe.left).pipe.right);
	test::eq(bevel_call.kind, ExprKind.CALL);
	test::eq(bevel_call.call.callee, "bevel");
	CallArg[] bevel_args = prog.call_arg_slice(bevel_call.call.arg_start, bevel_call.call.arg_count);
	test::eq(bevel_args.len, 2);
	test::eq(bevel_args[0].name, "");
	test::eq_approx(prog.expr(bevel_args[0].value).num, 0.005, delta: 1e-12);
	test::eq(bevel_args[1].name, "segments");
	test::eq_approx(prog.expr(bevel_args[1].value).num, 2.0, delta: 1e-12);

	// 3: body = box(...) | bevel(...) | move(...) | mat(wood)
	Stmt* s3 = prog.stmt(prog.top_stmts[3]);
	test::eq(s3.kind, StmtKind.ASSIGN);
	test::eq(s3.assign.name, "body");
	test::eq(prog.expr(s3.assign.value).kind, ExprKind.PIPE);

	// 4: lid_y = body.max.y + 0.05
	Stmt* s4 = prog.stmt(prog.top_stmts[4]);
	test::eq(s4.kind, StmtKind.ASSIGN);
	test::eq(s4.assign.name, "lid_y");
	Expr* add = prog.expr(s4.assign.value);
	test::eq(add.kind, ExprKind.BINARY);
	test::eq(add.binary.op, BinaryOp.ADD);
	Expr* field_y = prog.expr(add.binary.left);
	test::eq(field_y.kind, ExprKind.FIELD);
	test::eq(field_y.field_op.field, "y");
	Expr* field_max = prog.expr(field_y.field_op.target);
	test::eq(field_max.kind, ExprKind.FIELD);
	test::eq(field_max.field_op.field, "max");
	test::eq(prog.expr(field_max.field_op.target).name, "body");

	// 5: latches = [latch() | move(x, 0.58, 0.41) for x in [-0.38, 0.38]]
	Stmt* s5 = prog.stmt(prog.top_stmts[5]);
	test::eq(s5.kind, StmtKind.ASSIGN);
	test::eq(s5.assign.name, "latches");
	Expr* comp = prog.expr(s5.assign.value);
	test::eq(comp.kind, ExprKind.LIST_COMP);
	test::eq(comp.list_comp.var_name, "x");
	test::eq(comp.list_comp.filter, lang::NO_EXPR);
	test::eq(prog.expr(comp.list_comp.body).kind, ExprKind.PIPE);
	Expr* iter = prog.expr(comp.list_comp.iter);
	test::eq(iter.kind, ExprKind.LIST);
	ExprId[] iter_elems = prog.expr_arg_slice(iter.elems.elem_start, iter.elems.elem_count);
	test::eq(iter_elems.len, 2);
	test::eq(prog.expr(iter_elems[0]).kind, ExprKind.UNARY);
	test::eq(prog.expr(iter_elems[0]).unary.op, UnaryOp.NEG);
	test::eq_approx(prog.expr(iter_elems[1]).num, 0.38, delta: 1e-12);

	// 6: first_latch = latches[0]
	Stmt* s6 = prog.stmt(prog.top_stmts[6]);
	test::eq(s6.kind, StmtKind.ASSIGN);
	test::eq(s6.assign.name, "first_latch");
	Expr* idx_expr = prog.expr(s6.assign.value);
	test::eq(idx_expr.kind, ExprKind.INDEX);
	test::eq(prog.expr(idx_expr.index_op.target).name, "latches");
	test::eq_approx(prog.expr(idx_expr.index_op.index).num, 0.0, delta: 1e-12);

	// 7: merge(body, latches)
	Stmt* s7 = prog.stmt(prog.top_stmts[7]);
	test::eq(s7.kind, StmtKind.EXPR);
	Expr* merge_call = prog.expr(s7.expr.value);
	test::eq(merge_call.kind, ExprKind.CALL);
	test::eq(merge_call.call.callee, "merge");
	CallArg[] merge_args = prog.call_arg_slice(merge_call.call.arg_start, merge_call.call.arg_count);
	test::eq(merge_args.len, 2);
	test::eq(prog.expr(merge_args[0].value).name, "body");
	test::eq(prog.expr(merge_args[1].value).name, "latches");
}

fn void test_crate_final_expr_stmt()
{
	Program prog = lang::parse_program("x = 1; merge(x, y)", mem)!!;
	defer prog.free();
	test::eq(prog.top_stmts.len(), 2);
	test::eq(prog.stmt(prog.top_stmts[0]).kind, StmtKind.ASSIGN);
	Stmt* s1 = prog.stmt(prog.top_stmts[1]);
	test::eq(s1.kind, StmtKind.EXPR);
	Expr* call = prog.expr(s1.expr.value);
	test::eq(call.kind, ExprKind.CALL);
	test::eq(call.call.callee, "merge");
	test::eq(call.call.arg_count, 2);
}

fn void test_operator_precedence()
{
	String src =
`a = 1 + 2 * 3
b = 10 - 3 - 2
c = -x.y + !not flag
d = a == b && c < 4 || e != 5 and f >= 1 or g <= 2
e = cond ? p1 | op1() : cond2 ? p2 : p3
f = 9 % 4 / 2
`;
	Program prog = lang::parse_program(src, mem)!!;
	defer prog.free();
	test::eq(prog.top_stmts.len(), 6);

	// a = 1 + (2 * 3)
	Expr* e_a = prog.expr(prog.stmt(prog.top_stmts[0]).assign.value);
	test::eq(e_a.kind, ExprKind.BINARY);
	test::eq(e_a.binary.op, BinaryOp.ADD);
	test::eq_approx(prog.expr(e_a.binary.left).num, 1.0, delta: 1e-12);
	Expr* a_rhs = prog.expr(e_a.binary.right);
	test::eq(a_rhs.kind, ExprKind.BINARY);
	test::eq(a_rhs.binary.op, BinaryOp.MUL);
	test::eq_approx(prog.expr(a_rhs.binary.left).num, 2.0, delta: 1e-12);
	test::eq_approx(prog.expr(a_rhs.binary.right).num, 3.0, delta: 1e-12);

	// b = (10 - 3) - 2 (left-associative)
	Expr* e_b = prog.expr(prog.stmt(prog.top_stmts[1]).assign.value);
	test::eq(e_b.binary.op, BinaryOp.SUB);
	test::eq_approx(prog.expr(e_b.binary.right).num, 2.0, delta: 1e-12);
	Expr* b_lhs = prog.expr(e_b.binary.left);
	test::eq(b_lhs.binary.op, BinaryOp.SUB);
	test::eq_approx(prog.expr(b_lhs.binary.left).num, 10.0, delta: 1e-12);
	test::eq_approx(prog.expr(b_lhs.binary.right).num, 3.0, delta: 1e-12);

	// c = (-(x.y)) + (!(not flag))
	Expr* e_c = prog.expr(prog.stmt(prog.top_stmts[2]).assign.value);
	test::eq(e_c.binary.op, BinaryOp.ADD);
	Expr* neg = prog.expr(e_c.binary.left);
	test::eq(neg.kind, ExprKind.UNARY);
	test::eq(neg.unary.op, UnaryOp.NEG);
	test::eq(prog.expr(neg.unary.operand).kind, ExprKind.FIELD);
	Expr* not1 = prog.expr(e_c.binary.right);
	test::eq(not1.kind, ExprKind.UNARY);
	test::eq(not1.unary.op, UnaryOp.NOT);
	Expr* not2 = prog.expr(not1.unary.operand);
	test::eq(not2.kind, ExprKind.UNARY);
	test::eq(not2.unary.op, UnaryOp.NOT);
	test::eq(prog.expr(not2.unary.operand).name, "flag");

	// d = ((a == b && c < 4) || (e != 5 && f >= 1)) || (g <= 2)
	Expr* e_d = prog.expr(prog.stmt(prog.top_stmts[3]).assign.value);
	test::eq(e_d.binary.op, BinaryOp.OR);
	test::eq(prog.expr(e_d.binary.right).binary.op, BinaryOp.LE);
	Expr* d_left_or = prog.expr(e_d.binary.left);
	test::eq(d_left_or.binary.op, BinaryOp.OR);
	Expr* and1 = prog.expr(d_left_or.binary.left);
	test::eq(and1.binary.op, BinaryOp.AND);
	test::eq(prog.expr(and1.binary.left).binary.op, BinaryOp.EQ);
	test::eq(prog.expr(and1.binary.right).binary.op, BinaryOp.LT);
	Expr* and2 = prog.expr(d_left_or.binary.right);
	test::eq(and2.binary.op, BinaryOp.AND);
	test::eq(prog.expr(and2.binary.left).binary.op, BinaryOp.NE);
	test::eq(prog.expr(and2.binary.right).binary.op, BinaryOp.GE);

	// e = cond ? (p1 | op1()) : (cond2 ? p2 : p3) (right-associative ternary, pipe tighter than ternary)
	Expr* e_e = prog.expr(prog.stmt(prog.top_stmts[4]).assign.value);
	test::eq(e_e.kind, ExprKind.TERNARY);
	test::eq(prog.expr(e_e.ternary.cond).name, "cond");
	test::eq(prog.expr(e_e.ternary.then_expr).kind, ExprKind.PIPE);
	Expr* nested_tern = prog.expr(e_e.ternary.else_expr);
	test::eq(nested_tern.kind, ExprKind.TERNARY);
	test::eq(prog.expr(nested_tern.ternary.cond).name, "cond2");
	test::eq(prog.expr(nested_tern.ternary.then_expr).name, "p2");
	test::eq(prog.expr(nested_tern.ternary.else_expr).name, "p3");

	// f = (9 % 4) / 2
	Expr* e_f = prog.expr(prog.stmt(prog.top_stmts[5]).assign.value);
	test::eq(e_f.binary.op, BinaryOp.DIV);
	test::eq(prog.expr(e_f.binary.left).binary.op, BinaryOp.MOD);
}

fn void test_tuples_vs_grouped_exprs_and_nesting()
{
	String src =
`grouped = (1 + 2)
tup3 = (1, 2, 3)
tup1 = (42,)
tup0 = ()
nested_tup = ((1, 2), (3, 4))
nested_call = outer(inner(1, k=2), other(3, 4), label="ok")
`;
	Program prog = lang::parse_program(src, mem)!!;
	defer prog.free();
	test::eq(prog.top_stmts.len(), 6);

	// (1 + 2) is BINARY, not TUPLE
	Expr* grouped = prog.expr(prog.stmt(prog.top_stmts[0]).assign.value);
	test::eq(grouped.kind, ExprKind.BINARY);
	test::eq(grouped.binary.op, BinaryOp.ADD);

	// (1, 2, 3) is 3-element TUPLE
	Expr* tup3 = prog.expr(prog.stmt(prog.top_stmts[1]).assign.value);
	test::eq(tup3.kind, ExprKind.TUPLE);
	ExprId[] t3 = prog.expr_arg_slice(tup3.elems.elem_start, tup3.elems.elem_count);
	test::eq(t3.len, 3);
	test::eq_approx(prog.expr(t3[0]).num, 1.0, delta: 1e-12);
	test::eq_approx(prog.expr(t3[1]).num, 2.0, delta: 1e-12);
	test::eq_approx(prog.expr(t3[2]).num, 3.0, delta: 1e-12);

	// (42,) is 1-element TUPLE
	Expr* tup1 = prog.expr(prog.stmt(prog.top_stmts[2]).assign.value);
	test::eq(tup1.kind, ExprKind.TUPLE);
	ExprId[] t1 = prog.expr_arg_slice(tup1.elems.elem_start, tup1.elems.elem_count);
	test::eq(t1.len, 1);
	test::eq_approx(prog.expr(t1[0]).num, 42.0, delta: 1e-12);

	// () is 0-element TUPLE
	Expr* tup0 = prog.expr(prog.stmt(prog.top_stmts[3]).assign.value);
	test::eq(tup0.kind, ExprKind.TUPLE);
	test::eq(prog.expr_arg_slice(tup0.elems.elem_start, tup0.elems.elem_count).len, 0);

	// ((1, 2), (3, 4)) must keep inner and outer slices contiguous without interleaving
	Expr* nt = prog.expr(prog.stmt(prog.top_stmts[4]).assign.value);
	test::eq(nt.kind, ExprKind.TUPLE);
	ExprId[] nt_elems = prog.expr_arg_slice(nt.elems.elem_start, nt.elems.elem_count);
	test::eq(nt_elems.len, 2);
	Expr* left_pair = prog.expr(nt_elems[0]);
	Expr* right_pair = prog.expr(nt_elems[1]);
	test::eq(left_pair.kind, ExprKind.TUPLE);
	test::eq(right_pair.kind, ExprKind.TUPLE);
	ExprId[] lp = prog.expr_arg_slice(left_pair.elems.elem_start, left_pair.elems.elem_count);
	ExprId[] rp = prog.expr_arg_slice(right_pair.elems.elem_start, right_pair.elems.elem_count);
	test::eq_approx(prog.expr(lp[0]).num, 1.0, delta: 1e-12);
	test::eq_approx(prog.expr(lp[1]).num, 2.0, delta: 1e-12);
	test::eq_approx(prog.expr(rp[0]).num, 3.0, delta: 1e-12);
	test::eq_approx(prog.expr(rp[1]).num, 4.0, delta: 1e-12);

	// outer(inner(1, k=2), other(3, 4), label="ok") keeps call_args contiguous
	Expr* nc = prog.expr(prog.stmt(prog.top_stmts[5]).assign.value);
	test::eq(nc.kind, ExprKind.CALL);
	test::eq(nc.call.callee, "outer");
	CallArg[] outer_args = prog.call_arg_slice(nc.call.arg_start, nc.call.arg_count);
	test::eq(outer_args.len, 3);
	Expr* inner_call = prog.expr(outer_args[0].value);
	test::eq(inner_call.call.callee, "inner");
	CallArg[] inner_args = prog.call_arg_slice(inner_call.call.arg_start, inner_call.call.arg_count);
	test::eq(inner_args.len, 2);
	test::eq(inner_args[1].name, "k");
	test::eq_approx(prog.expr(inner_args[1].value).num, 2.0, delta: 1e-12);
	Expr* other_call = prog.expr(outer_args[1].value);
	test::eq(other_call.call.callee, "other");
	test::eq(other_call.call.arg_count, 2);
	test::eq(outer_args[2].name, "label");
	test::eq(prog.expr(outer_args[2].value).text, "ok");
}

fn void test_list_comprehensions_and_literals()
{
	String src =
`plain = [1, 2, 3,]
empty = []
simple = [x * 2 for x in items]
filtered = [
  post()
    | move(x, 0, 0)
  for x in range(-2, 3)
  if x != 0 && x < 2
]
`;
	Program prog = lang::parse_program(src, mem)!!;
	defer prog.free();
	test::eq(prog.top_stmts.len(), 4);

	Expr* plain = prog.expr(prog.stmt(prog.top_stmts[0]).assign.value);
	test::eq(plain.kind, ExprKind.LIST);
	test::eq(plain.elems.elem_count, 3);

	Expr* empty = prog.expr(prog.stmt(prog.top_stmts[1]).assign.value);
	test::eq(empty.kind, ExprKind.LIST);
	test::eq(empty.elems.elem_count, 0);

	Expr* simple = prog.expr(prog.stmt(prog.top_stmts[2]).assign.value);
	test::eq(simple.kind, ExprKind.LIST_COMP);
	test::eq(simple.list_comp.var_name, "x");
	test::eq(simple.list_comp.filter, lang::NO_EXPR);
	test::eq(prog.expr(simple.list_comp.body).binary.op, BinaryOp.MUL);
	test::eq(prog.expr(simple.list_comp.iter).name, "items");

	Expr* filtered = prog.expr(prog.stmt(prog.top_stmts[3]).assign.value);
	test::eq(filtered.kind, ExprKind.LIST_COMP);
	test::eq(filtered.list_comp.var_name, "x");
	test::ne(filtered.list_comp.filter, lang::NO_EXPR);
	test::eq(prog.expr(filtered.list_comp.body).kind, ExprKind.PIPE);
	test::eq(prog.expr(filtered.list_comp.iter).call.callee, "range");
	test::eq(prog.expr(filtered.list_comp.filter).binary.op, BinaryOp.AND);
}

fn void test_literals_escapes_and_material_call()
{
	String src = "a = .5\r\nb = 1.25e-3\r\nc = 2E+2\r\nd = \"a\\n\\t\\\"\\\\b\"\r\ne = 'it\\'s ok'\r\nf = true\r\ng = false\r\nh = box(1, 1, 1, material=wood) | material(wood)\r\n";
	Program prog = lang::parse_program(src, mem)!!;
	defer prog.free();

	test::eq(prog.top_stmts.len(), 8);
	test::eq_approx(prog.expr(prog.stmt(prog.top_stmts[0]).assign.value).num, 0.5, delta: 1e-12);
	test::eq_approx(prog.expr(prog.stmt(prog.top_stmts[1]).assign.value).num, 0.00125, delta: 1e-12);
	test::eq_approx(prog.expr(prog.stmt(prog.top_stmts[2]).assign.value).num, 200.0, delta: 1e-12);
	test::eq(prog.expr(prog.stmt(prog.top_stmts[3]).assign.value).text, "a\n\t\"\\b");
	test::eq(prog.expr(prog.stmt(prog.top_stmts[4]).assign.value).text, "it's ok");
	test::eq(prog.owned_strings.len(), 2);
	test::eq(prog.expr(prog.stmt(prog.top_stmts[5]).assign.value).flag, true);
	test::eq(prog.expr(prog.stmt(prog.top_stmts[6]).assign.value).flag, false);

	Expr* pipe = prog.expr(prog.stmt(prog.top_stmts[7]).assign.value);
	test::eq(pipe.kind, ExprKind.PIPE);
	Expr* box_call = prog.expr(pipe.pipe.left);
	CallArg[] box_args = prog.call_arg_slice(box_call.call.arg_start, box_call.call.arg_count);
	test::eq(box_args.len, 4);
	test::eq(box_args[3].name, "material");
	Expr* mat_call = prog.expr(pipe.pipe.right);
	test::eq(mat_call.kind, ExprKind.CALL);
	test::eq(mat_call.call.callee, "material");
}

fn void test_error_diagnostics_and_no_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	DString err;
	err.init(mem);
	defer err.free();

	// Happy path with escapes + nested calls also releases everything cleanly.
	Program ok_prog = lang::parse_program("s = \"a\\nb\"\nx = f(g(1, k=2), [3, 4], (5, 6))\n", &tracker, &err)!!;
	ok_prog.free();
	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);

	// 1. Lexer error: unterminated string at 2:5
	test::@error(lang::parse_program("x = 1\ny = \"oops\n", &tracker, &err), lang::LEX_ERROR);
	test::eq(err.str_view().starts_with("2:5:"), true);

	// 2. Lexer error: invalid escape at 1:7
	test::@error(lang::parse_program("s = \"a\\q\"", &tracker, &err), lang::LEX_ERROR);
	test::eq(err.str_view().starts_with("1:7:"), true);

	// 3. Lexer error: bad scientific exponent at 1:5
	test::@error(lang::parse_program("n = 1e+", &tracker, &err), lang::LEX_ERROR);
	test::eq(err.str_view().starts_with("1:5:"), true);

	// 4. Single '&' is a valid intersection token (non-selector runtime type error tested in eval)
	{
		Program amp_prog = lang::parse_program("a & b", &tracker, &err)!!;
		test::eq(amp_prog.top_stmts.len(), 1);
		Expr* amp_e = amp_prog.expr(amp_prog.stmt(amp_prog.top_stmts[0]).expr.value);
		test::eq(amp_e.kind, ExprKind.BINARY);
		test::eq(amp_e.binary.op, BinaryOp.BIT_AND);
		amp_prog.free();

		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();
		EvalResult amp_res = ev.eval("1 & 2");
		defer amp_res.free();
		test::eq(amp_res.ok, false);
		test::eq(amp_res.error.contains("'&' requires face selectors"), true);
	}

	// 5. Lexer error: unexpected character '@' at 2:3
	test::@error(lang::parse_program("x = 1\n  @bad", &tracker, &err), lang::LEX_ERROR);
	test::eq(err.str_view().starts_with("2:3:"), true);

	// 6. Parse error: missing ':' in ternary at 1:11
	test::@error(lang::parse_program("x = a ? b c", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().starts_with("1:11:"), true);

	// 7. Parse error: unclosed call on line 4
	test::@error(lang::parse_program("x = box(\n  1,\n  2\n", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().starts_with("4:1:"), true);

	// 8. Parse error: positional argument after keyword argument at 1:10
	test::@error(lang::parse_program("foo(a=1, 2)", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().starts_with("1:10:"), true);

	// 9. Parse error: required param after default param at 1:12
	test::@error(lang::parse_program("def f(a=1, b) = a + b", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().starts_with("1:12:"), true);

	// 10. Parse error: trailing tokens after statement (allocates strings first to ensure cleanup)
	test::@error(lang::parse_program("s = \"hi\\n\"\nx = 1 2", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().starts_with("2:7:"), true);

	// 11. Parse error: calling a field expression at 1:4
	test::@error(lang::parse_program("a.b(1)", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().starts_with("1:4:"), true);

	// Every failed parse/lex path must release all partial AST and token memory.
	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_get_spec_topics()
{
	String def_spec = lang::get_spec();
	String core_spec = lang::get_spec("core");
	String trimmed_spec = lang::get_spec("  core  ");
	test::eq(def_spec, core_spec);
	test::eq(core_spec, trimmed_spec);
	test::eq(core_spec.contains("Y-up"), true);
	test::eq(core_spec.contains("material"), true);

	String modeling = lang::get_spec("modeling");
	test::eq(modeling.contains("box("), true);
	test::eq(modeling.contains("bevel("), true);

	String materials = lang::get_spec("materials");
	test::eq(materials.contains("metallic"), true);
	test::eq(materials.contains("roughness"), true);

	String exprs = lang::get_spec("expressions");
	test::eq(exprs.contains("Precedence"), true);
	test::eq(exprs.contains("Ternary"), true);

	String mcp = lang::get_spec("mcp");
	test::eq(mcp.contains(".glb"), true);

	String unknown = lang::get_spec("nonexistent");
	test::eq(unknown.contains("core"), true);
	test::eq(unknown.contains("modeling"), true);
	test::eq(unknown.contains("materials"), true);
	test::eq(unknown.contains("expressions"), true);
	test::eq(unknown.contains("mcp"), true);
}

fn void test_empty_comments_def_variants_and_lexer_positions()
{
	// Empty and comment-only inputs
	Program empty = lang::parse_program("", mem)!!;
	defer empty.free();
	test::eq(empty.top_stmts.len(), 0);

	Program comments = lang::parse_program("# header\n  # indented\n;\n", mem)!!;
	defer comments.free();
	test::eq(comments.top_stmts.len(), 0);

	// 0-param def, mixed required + default params, trailing pipe, .material field
	String src =
`def unit() = box(1, 1, 1)
def bolt(r, len=0.1,) = cyl(r, len) |
  mat(iron)
m = body.material
`;
	Program prog = lang::parse_program(src, mem)!!;
	defer prog.free();
	test::eq(prog.top_stmts.len(), 3);

	Stmt* s0 = prog.stmt(prog.top_stmts[0]);
	test::eq(s0.kind, StmtKind.DEF);
	test::eq(s0.fn_def.param_count, 0);

	Stmt* s1 = prog.stmt(prog.top_stmts[1]);
	test::eq(s1.kind, StmtKind.DEF);
	ParamDef[] bp = prog.param_slice(s1.fn_def.param_start, s1.fn_def.param_count);
	test::eq(bp.len, 2);
	test::eq(bp[0].name, "r");
	test::eq(bp[0].default_value, lang::NO_EXPR);
	test::eq(bp[1].name, "len");
	test::eq_approx(prog.expr(bp[1].default_value).num, 0.1, delta: 1e-12);
	test::eq(prog.expr(s1.fn_def.body).kind, ExprKind.PIPE);

	Stmt* s2 = prog.stmt(prog.top_stmts[2]);
	Expr* mf = prog.expr(s2.assign.value);
	test::eq(mf.kind, ExprKind.FIELD);
	test::eq(mf.field_op.field, "material");

	// Direct tokenize line/col check
	List {Token} toks = lang::tokenize("a == b # comment\nc != d", mem)!!;
	defer toks.free();
	test::eq(toks.len(), 8); // a, ==, b, \n, c, !=, d, EOF
	test::eq(toks[0].kind, TokenKind.IDENT);
	test::eq(toks[0].line, 1);
	test::eq(toks[0].col, 1);
	test::eq(toks[1].kind, TokenKind.EQ_EQ);
	test::eq(toks[1].col, 3);
	test::eq(toks[2].col, 6);
	test::eq(toks[3].kind, TokenKind.NEWLINE);
	test::eq(toks[4].line, 2);
	test::eq(toks[4].col, 1);
	test::eq(toks[5].kind, TokenKind.BANG_EQ);
	test::eq(toks[5].col, 3);
	test::eq(toks[7].kind, TokenKind.EOF);
}

fn void test_max_parse_depth_guard()
{
	DString deep;
	deep.init(mem);
	defer deep.free();
	for (int i = 0; i < 300; i++) deep.append_char('(');
	deep.append_char('1');
	for (int i = 0; i < 300; i++) deep.append_char(')');

	DString err;
	err.init(mem);
	defer err.free();
	test::@error(lang::parse_program(deep.str_view(), mem, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().contains("nesting depth"), true);
}


fn void test_import_stmt_and_sculpt_spec()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	DString err;
	err.init(mem);
	defer err.free();

	String src =
`import "std/hardware.kiln"
import "sub\\part.kiln"
x = sdf_sphere(0.5) | sdf_mesh(res=24) | decimate(0.5)
`;
	Program prog = lang::parse_program(src, &tracker, &err)!!;
	test::eq(err.len(), 0);
	test::eq(prog.top_stmts.len(), 3);

	Stmt* s0 = prog.stmt(prog.top_stmts[0]);
	test::eq(s0.kind, StmtKind.IMPORT);
	test::eq(s0.import_stmt.path, "std/hardware.kiln");
	test::eq(s0.line, 1);
	test::eq(s0.col, 1);

	Stmt* s1 = prog.stmt(prog.top_stmts[1]);
	test::eq(s1.kind, StmtKind.IMPORT);
	test::eq(s1.import_stmt.path, "sub\\part.kiln");
	test::eq(prog.owned_strings.len(), 1);

	prog.free();

	// Missing string literal after `import` fails cleanly with zero leaks.
	test::@error(lang::parse_program("import foo", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().starts_with("1:8:"), true);
	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);

	// Verify `sculpt` spec topic and aliases.
	String sculpt_spec = lang::get_spec("sculpt");
	test::eq(sculpt_spec, lang::get_spec("sdf"));
	test::eq(sculpt_spec, lang::get_spec("decimate"));
	test::eq(sculpt_spec.contains("sdf_sphere("), true);
	test::eq(sculpt_spec.contains("smin("), true);
	test::eq(sculpt_spec.contains("sdf_mesh("), true);
	test::eq(sculpt_spec.contains("decimate("), true);
	test::eq(lang::get_spec("core").contains("import"), true);
	test::eq(lang::get_spec("core").contains("sculpt"), true);
	test::eq(lang::get_spec("modeling").contains("decimate("), true);
	test::eq(lang::get_spec("mcp").contains("collider"), true);
	test::eq(lang::get_spec("nonexistent").contains("sculpt"), true);
}

fn void test_block_material_def_and_out_form()
{
	String src =
`material stone {
  a = fbm(8, 3)
  b = a | levels(0.1, 0.9)
  pbr(color="#888", rough=b)
}

material m { x = 1; out = pbr("#fff") }

def my_mask(level=0.5) {
  g = fbm(12, 4)
  g | hist_scan(pos=level)
}

material single { pbr("#123") }
material single_out { out = pbr("#456"); }
material reuse_out {
  out = fbm(4, 2)
  out | levels(0.2, 0.8)
}
`;
	DString err;
	err.init(mem);
	defer err.free();

	Program prog = lang::parse_program(src, mem, &err)!!;
	defer prog.free();

	test::eq(err.len(), 0);
	test::eq(prog.top_stmts.len(), 6);

	// 0: material stone { a = fbm(8, 3); b = a | levels(0.1, 0.9); pbr(...) }
	Stmt* s0 = prog.stmt(prog.top_stmts[0]);
	test::eq(s0.kind, StmtKind.MATERIAL);
	test::eq(s0.material.name, "stone");
	Expr* b0 = prog.expr(s0.material.value);
	test::eq(b0.kind, ExprKind.BLOCK);
	test::eq(b0.line, 1);
	test::eq(b0.col, 16);
	StmtId[] stmts0 = prog.block_stmt_slice(b0.block.stmt_start, b0.block.stmt_count);
	test::eq(stmts0.len, 2);
	Stmt* b0_s0 = prog.stmt(stmts0[0]);
	test::eq(b0_s0.kind, StmtKind.ASSIGN);
	test::eq(b0_s0.assign.name, "a");
	test::eq(prog.expr(b0_s0.assign.value).kind, ExprKind.CALL);
	test::eq(prog.expr(b0_s0.assign.value).call.callee, "fbm");
	Stmt* b0_s1 = prog.stmt(stmts0[1]);
	test::eq(b0_s1.kind, StmtKind.ASSIGN);
	test::eq(b0_s1.assign.name, "b");
	test::eq(prog.expr(b0_s1.assign.value).kind, ExprKind.PIPE);
	Expr* b0_res = prog.expr(b0.block.result);
	test::eq(b0_res.kind, ExprKind.CALL);
	test::eq(b0_res.call.callee, "pbr");
	CallArg[] pbr_args = prog.call_arg_slice(b0_res.call.arg_start, b0_res.call.arg_count);
	test::eq(pbr_args.len, 2);
	test::eq(pbr_args[0].name, "color");
	test::eq(prog.expr(pbr_args[0].value).text, "#888");
	test::eq(pbr_args[1].name, "rough");
	test::eq(prog.expr(pbr_args[1].value).name, "b");

	// 1: material m { x = 1; out = pbr("#fff") }
	Stmt* s1 = prog.stmt(prog.top_stmts[1]);
	test::eq(s1.kind, StmtKind.MATERIAL);
	test::eq(s1.material.name, "m");
	Expr* b1 = prog.expr(s1.material.value);
	test::eq(b1.kind, ExprKind.BLOCK);
	StmtId[] stmts1 = prog.block_stmt_slice(b1.block.stmt_start, b1.block.stmt_count);
	test::eq(stmts1.len, 1);
	test::eq(prog.stmt(stmts1[0]).kind, StmtKind.ASSIGN);
	test::eq(prog.stmt(stmts1[0]).assign.name, "x");
	test::eq_approx(prog.expr(prog.stmt(stmts1[0]).assign.value).num, 1.0, delta: 1e-12);
	Expr* b1_res = prog.expr(b1.block.result);
	test::eq(b1_res.kind, ExprKind.CALL);
	test::eq(b1_res.call.callee, "pbr");

	// 2: def my_mask(level=0.5) { g = fbm(12, 4); g | hist_scan(pos=level) }
	Stmt* s2 = prog.stmt(prog.top_stmts[2]);
	test::eq(s2.kind, StmtKind.DEF);
	test::eq(s2.fn_def.name, "my_mask");
	ParamDef[] params2 = prog.param_slice(s2.fn_def.param_start, s2.fn_def.param_count);
	test::eq(params2.len, 1);
	test::eq(params2[0].name, "level");
	test::eq_approx(prog.expr(params2[0].default_value).num, 0.5, delta: 1e-12);
	Expr* b2 = prog.expr(s2.fn_def.body);
	test::eq(b2.kind, ExprKind.BLOCK);
	StmtId[] stmts2 = prog.block_stmt_slice(b2.block.stmt_start, b2.block.stmt_count);
	test::eq(stmts2.len, 1);
	test::eq(prog.stmt(stmts2[0]).assign.name, "g");
	Expr* b2_res = prog.expr(b2.block.result);
	test::eq(b2_res.kind, ExprKind.PIPE);
	test::eq(prog.expr(b2_res.pipe.left).name, "g");
	test::eq(prog.expr(b2_res.pipe.right).call.callee, "hist_scan");

	// 3 & 4: single-result blocks have 0 preceding statements
	Expr* b3 = prog.expr(prog.stmt(prog.top_stmts[3]).material.value);
	test::eq(b3.kind, ExprKind.BLOCK);
	test::eq(b3.block.stmt_count, 0);
	test::eq(prog.block_stmt_slice(b3.block.stmt_start, b3.block.stmt_count).len, 0);
	test::eq(prog.expr(b3.block.result).call.callee, "pbr");

	Expr* b4 = prog.expr(prog.stmt(prog.top_stmts[4]).material.value);
	test::eq(b4.kind, ExprKind.BLOCK);
	test::eq(b4.block.stmt_count, 0);
	test::eq(prog.expr(b4.block.result).call.callee, "pbr");

	// 5: earlier `out = ...` stays as a statement when followed by a final expression
	Expr* b5 = prog.expr(prog.stmt(prog.top_stmts[5]).material.value);
	test::eq(b5.kind, ExprKind.BLOCK);
	StmtId[] stmts5 = prog.block_stmt_slice(b5.block.stmt_start, b5.block.stmt_count);
	test::eq(stmts5.len, 1);
	test::eq(prog.stmt(stmts5[0]).assign.name, "out");
	test::eq(prog.expr(b5.block.result).kind, ExprKind.PIPE);
}

fn void test_inline_blocks_multiline_pipes_and_nesting()
{
	String src =
`body | mat({ c = "#f00"; pbr(c) })

body | mat(
  {
    # multiline block inside a multiline call
    a = fbm(8, 3)
    b = a
      # comment inside pipe
      | levels(0.1, 0.9)
      | invert()
    pts = [
      0.2,
      0.8,
    ]
    pbr(
      color="#888",
      rough=b,
    );
  }
)

material nested {
  left = {
    x = 1
    x + 2
  }
  right = {
    y = 3
    z = 4
    y * z
  }
  pbr(rough=left + right)
}

def wrap(m) {
  box(1, 1, 1) | material(m)
}

piped = {
  v = fbm(6, 2)
  v
}
  | levels(0.1, 0.9)
`;
	DString err;
	err.init(mem);
	defer err.free();

	Program prog = lang::parse_program(src, mem, &err)!!;
	defer prog.free();

	test::eq(err.len(), 0);
	test::eq(prog.top_stmts.len(), 5);

	// 0: body | mat({ c = "#f00"; pbr(c) })
	Expr* p0 = prog.expr(prog.stmt(prog.top_stmts[0]).expr.value);
	test::eq(p0.kind, ExprKind.PIPE);
	Expr* mat0 = prog.expr(p0.pipe.right);
	test::eq(mat0.kind, ExprKind.CALL);
	test::eq(mat0.call.callee, "mat");
	CallArg[] mat0_args = prog.call_arg_slice(mat0.call.arg_start, mat0.call.arg_count);
	test::eq(mat0_args.len, 1);
	Expr* blk0 = prog.expr(mat0_args[0].value);
	test::eq(blk0.kind, ExprKind.BLOCK);
	StmtId[] blk0_stmts = prog.block_stmt_slice(blk0.block.stmt_start, blk0.block.stmt_count);
	test::eq(blk0_stmts.len, 1);
	test::eq(prog.stmt(blk0_stmts[0]).assign.name, "c");
	test::eq(prog.expr(prog.stmt(blk0_stmts[0]).assign.value).text, "#f00");
	test::eq(prog.expr(blk0.block.result).call.callee, "pbr");

	// 1: multiline inline block inside mat(...) with multiline pipes, comments, lists, and trailing ';'
	Expr* p1 = prog.expr(prog.stmt(prog.top_stmts[1]).expr.value);
	test::eq(p1.kind, ExprKind.PIPE);
	Expr* mat1 = prog.expr(p1.pipe.right);
	CallArg[] mat1_args = prog.call_arg_slice(mat1.call.arg_start, mat1.call.arg_count);
	test::eq(mat1_args.len, 1);
	Expr* blk1 = prog.expr(mat1_args[0].value);
	test::eq(blk1.kind, ExprKind.BLOCK);
	StmtId[] blk1_stmts = prog.block_stmt_slice(blk1.block.stmt_start, blk1.block.stmt_count);
	test::eq(blk1_stmts.len, 3);
	test::eq(prog.stmt(blk1_stmts[0]).assign.name, "a");
	test::eq(prog.stmt(blk1_stmts[1]).assign.name, "b");
	Expr* b_pipe = prog.expr(prog.stmt(blk1_stmts[1]).assign.value);
	test::eq(b_pipe.kind, ExprKind.PIPE);
	test::eq(prog.expr(b_pipe.pipe.right).call.callee, "invert");
	test::eq(prog.expr(prog.expr(b_pipe.pipe.left).pipe.right).call.callee, "levels");
	test::eq(prog.stmt(blk1_stmts[2]).assign.name, "pts");
	test::eq(prog.expr(prog.stmt(blk1_stmts[2]).assign.value).kind, ExprKind.LIST);
	test::eq(prog.expr(blk1.block.result).call.callee, "pbr");

	// 2: nested blocks preserve contiguous non-interleaved block_stmt slices
	Expr* outer = prog.expr(prog.stmt(prog.top_stmts[2]).material.value);
	test::eq(outer.kind, ExprKind.BLOCK);
	StmtId[] outer_stmts = prog.block_stmt_slice(outer.block.stmt_start, outer.block.stmt_count);
	test::eq(outer_stmts.len, 2);
	test::eq(prog.stmt(outer_stmts[0]).assign.name, "left");
	test::eq(prog.stmt(outer_stmts[1]).assign.name, "right");

	Expr* left_blk = prog.expr(prog.stmt(outer_stmts[0]).assign.value);
	test::eq(left_blk.kind, ExprKind.BLOCK);
	StmtId[] left_stmts = prog.block_stmt_slice(left_blk.block.stmt_start, left_blk.block.stmt_count);
	test::eq(left_stmts.len, 1);
	test::eq(prog.stmt(left_stmts[0]).assign.name, "x");
	test::eq(prog.expr(left_blk.block.result).binary.op, BinaryOp.ADD);

	Expr* right_blk = prog.expr(prog.stmt(outer_stmts[1]).assign.value);
	test::eq(right_blk.kind, ExprKind.BLOCK);
	StmtId[] right_stmts = prog.block_stmt_slice(right_blk.block.stmt_start, right_blk.block.stmt_count);
	test::eq(right_stmts.len, 2);
	test::eq(prog.stmt(right_stmts[0]).assign.name, "y");
	test::eq(prog.stmt(right_stmts[1]).assign.name, "z");
	test::eq(prog.expr(right_blk.block.result).binary.op, BinaryOp.MUL);

	// 3: material(m) call inside a block is allowed
	Expr* wrap_blk = prog.expr(prog.stmt(prog.top_stmts[3]).fn_def.body);
	test::eq(wrap_blk.kind, ExprKind.BLOCK);
	test::eq(wrap_blk.block.stmt_count, 0);
	Expr* wrap_pipe = prog.expr(wrap_blk.block.result);
	test::eq(wrap_pipe.kind, ExprKind.PIPE);
	test::eq(prog.expr(wrap_pipe.pipe.right).call.callee, "material");

	// 4: block piped onto next line
	Expr* piped = prog.expr(prog.stmt(prog.top_stmts[4]).assign.value);
	test::eq(piped.kind, ExprKind.PIPE);
	test::eq(prog.expr(piped.pipe.left).kind, ExprKind.BLOCK);
	test::eq(prog.expr(piped.pipe.right).call.callee, "levels");

	// Additional forms: `=` with block body and multi-arg call with multiline inline blocks
	String extra_src =
`material eq_mat = { a = 1; pbr(rough=a) }
def eq_def(x=1) = { y = x + 1; y }
blend(
  {
    a = 1
    a
  }
  ,
  {
    b = 2
    b
  }
)
`;
	Program extra = lang::parse_program(extra_src, mem, &err)!!;
	defer extra.free();
	test::eq(extra.top_stmts.len(), 3);
	test::eq(extra.expr(extra.stmt(extra.top_stmts[0]).material.value).kind, ExprKind.BLOCK);
	test::eq(extra.expr(extra.stmt(extra.top_stmts[1]).fn_def.body).kind, ExprKind.BLOCK);
	Expr* blend_call = extra.expr(extra.stmt(extra.top_stmts[2]).expr.value);
	test::eq(blend_call.kind, ExprKind.CALL);
	CallArg[] blend_args = extra.call_arg_slice(blend_call.call.arg_start, blend_call.call.arg_count);
	test::eq(blend_args.len, 2);
	test::eq(extra.expr(blend_args[0].value).kind, ExprKind.BLOCK);
	test::eq(extra.expr(blend_args[1].value).kind, ExprKind.BLOCK);

	// Direct tokenize check for `{` and `}`
	List {Token} toks = lang::tokenize("{ a }", mem)!!;
	defer toks.free();
	test::eq(toks.len(), 4);
	test::eq(toks[0].kind, TokenKind.LBRACE);
	test::eq(toks[0].lexeme, "{");
	test::eq(toks[2].kind, TokenKind.RBRACE);
	test::eq(toks[2].lexeme, "}");
}

fn void test_block_errors_and_no_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	DString err;
	err.init(mem);
	defer err.free();

	// Valid block with escaped string frees cleanly
	Program ok = lang::parse_program("material s {\n  t = \"a\\nb\"\n  pbr(t)\n}\n", &tracker, &err)!!;
	ok.free();
	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);

	// 1. Empty block
	test::@error(lang::parse_program("material m {}", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().starts_with("1:12:"), true);
	test::eq(err.str_view().contains("Block cannot be empty"), true);

	// 2. Empty block with only comments/semicolons/newlines
	test::@error(lang::parse_program("material m {\n  # nothing here\n  ;\n}", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().starts_with("1:12:"), true);
	test::eq(err.str_view().contains("Block cannot be empty"), true);

	// 3. Trailing non-out assignment
	test::@error(lang::parse_program("material m {\n  a = 1\n}", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().starts_with("2:3:"), true);
	test::eq(err.str_view().contains("Block must end with a result expression (or 'out = ...')"), true);

	// 4. Unclosed '{' at EOF after newline
	test::@error(lang::parse_program("material m {\n  a = 1\n  a\n", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().starts_with("1:12:"), true);
	test::eq(err.str_view().contains("Unclosed '{' block"), true);

	// 5. Unclosed '{' at EOF immediately after statement
	test::@error(lang::parse_program("material m { a = 1", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().starts_with("1:12:"), true);
	test::eq(err.str_view().contains("Unclosed '{' block"), true);

	// 6. Nested `def` inside block
	test::@error(lang::parse_program("material m {\n  def f(x) = x\n  pbr(\"#fff\")\n}", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().starts_with("2:3:"), true);
	test::eq(err.str_view().contains("Nested 'def'"), true);

	// 7. Nested `import` inside block
	test::@error(lang::parse_program("material m {\n  import \"a.kiln\"\n  pbr(\"#fff\")\n}", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().starts_with("2:3:"), true);
	test::eq(err.str_view().contains("Nested 'import'"), true);

	// 8. Nested `material` declaration inside block (both `=` and `{}` forms)
	test::@error(lang::parse_program("material m {\n  material inner = color(\"#fff\")\n  inner\n}", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().starts_with("2:3:"), true);
	test::eq(err.str_view().contains("Nested 'material'"), true);
	test::@error(lang::parse_program("material m {\n  material inner { color(\"#fff\") }\n  inner\n}", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().starts_with("2:3:"), true);
	test::eq(err.str_view().contains("Nested 'material'"), true);

	// 9. Missing statement separator inside block (with escaped string allocated first)
	test::@error(lang::parse_program("material m { s = \"hi\\n\" a = 1; a }", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().starts_with("1:25:"), true);

	// 10. Deeply nested blocks hit MAX_PARSE_DEPTH cleanly
	DString deep_blocks;
	deep_blocks.init(mem);
	defer deep_blocks.free();
	for (int i = 0; i < 300; i++) deep_blocks.append_char('{');
	deep_blocks.append_char('1');
	for (int i = 0; i < 300; i++) deep_blocks.append_char('}');
	test::@error(lang::parse_program(deep_blocks.str_view(), &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().contains("nesting depth"), true);

	// 11. All failed block parse paths leak zero bytes
	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_nested_list_comprehensions()
{
	String src =
`grid = [
  (x, y)
  for x in xs if x > 0
  for y in ys if y != x if y < 10
]
cube = [a + b + c for a in xs for b in ys for c in zs]
`;
	Program prog = lang::parse_program(src, mem)!!;
	defer prog.free();
	test::eq(prog.top_stmts.len(), 2);

	Expr* grid = prog.expr(prog.stmt(prog.top_stmts[0]).assign.value);
	test::eq(grid.kind, ExprKind.LIST_COMP);
	test::eq(grid.list_comp.var_name, "x");
	test::eq(prog.expr(grid.list_comp.body).kind, ExprKind.TUPLE);
	test::eq(prog.expr(grid.list_comp.iter).name, "xs");
	test::eq(prog.expr(grid.list_comp.filter).binary.op, BinaryOp.GT);
	test::ne(grid.list_comp.next, lang::NO_EXPR);

	Expr* grid_inner = prog.expr(grid.list_comp.next);
	test::eq(grid_inner.kind, ExprKind.LIST_COMP);
	test::eq(grid_inner.list_comp.var_name, "y");
	test::eq(grid_inner.list_comp.body, lang::NO_EXPR);
	test::eq(prog.expr(grid_inner.list_comp.iter).name, "ys");
	test::eq(prog.expr(grid_inner.list_comp.filter).binary.op, BinaryOp.AND);
	test::eq(grid_inner.list_comp.next, lang::NO_EXPR);

	Expr* c0 = prog.expr(prog.stmt(prog.top_stmts[1]).assign.value);
	test::eq(c0.list_comp.var_name, "a");
	test::eq(c0.list_comp.filter, lang::NO_EXPR);
	Expr* c1 = prog.expr(c0.list_comp.next);
	test::eq(c1.list_comp.var_name, "b");
	Expr* c2 = prog.expr(c1.list_comp.next);
	test::eq(c2.list_comp.var_name, "c");
	test::eq(c2.list_comp.next, lang::NO_EXPR);

	// Error cases and clause-depth guard leak zero bytes
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	DString err;
	err.init(mem);
	defer err.free();

	test::@error(lang::parse_program("a = [x for x in xs for y ys]", &tracker, &err), lang::PARSE_ERROR);
	test::@error(lang::parse_program("a = [x for x in xs for y in ys 123]", &tracker, &err), lang::PARSE_ERROR);

	DString deep;
	deep.init(mem);
	defer deep.free();
	deep.append("a = [x");
	for (int i = 0; i < 70; i++) deep.append(" for x in xs");
	deep.append_char(']');
	test::@error(lang::parse_program(deep.str_view(), &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().contains("clause depth"), true);

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_record_literals_and_disambiguation()
{
	String src =
`empty = {}
inst = { pos: (0.64, 0.0, 0.0), rot: (0, 90, 0), scale: (1, 1.2, 1), color: "#ffccaa" }
multiline = {
  # comment before first key
  pos: (1, 2, 3),
  "rot"
  : (0, 45, 0),
  "esc\nkey": true,
  material: wood,
}
nested = { a: { inner: 1, deeper: foo(x=2, y=3) }, b: bar(p={ k: 4 }, q=5) }
rows = [{ pos: (x, 0, 0) } for x in [0, 1]]
picked = flag ? { a: 1 } : { b: 2 }
field_acc = { pos: (1, 2, 3) }.pos
idx_acc = { "my-key": 42 }["my-key"]
piped = { a: 1 } | build()
material rec_mat = { pos: (0, 0, 0) }
def make_inst(x) {
  p = (x, 0, 0)
  {
    pos: p,
    rot: (0, 0, 0),
  }
}
cfg = {
  mat: {
    r = 0.5
    pbr(rough=r)
  },
  pos: (0, 0, 0),
}
blk_str = { "hello" }
blk_ident = { x }
blk_tern = { cond ? a : b }
{ standalone: 99 }
def rec_fn() = { pos: (0, 0, 0) }
empty_in_call = foo({})
empty_in_blk = { {} }
`;
	DString err;
	err.init(mem);
	defer err.free();

	Program prog = lang::parse_program(src, mem, &err)!!;
	defer prog.free();

	test::eq(err.len(), 0);
	test::eq(prog.top_stmts.len(), 19);

	// 0: empty = {}
	Expr* e0 = prog.expr(prog.stmt(prog.top_stmts[0]).assign.value);
	test::eq(e0.kind, ExprKind.RECORD);
	test::eq(e0.record.field_count, 0);
	test::eq(prog.call_arg_slice(e0.record.field_start, e0.record.field_count).len, 0);

	// 1: inst = { pos: ..., rot: ..., scale: ..., color: ... }
	Expr* e1 = prog.expr(prog.stmt(prog.top_stmts[1]).assign.value);
	test::eq(e1.kind, ExprKind.RECORD);
	CallArg[] f1 = prog.call_arg_slice(e1.record.field_start, e1.record.field_count);
	test::eq(f1.len, 4);
	test::eq(f1[0].name, "pos");
	test::eq(prog.expr(f1[0].value).kind, ExprKind.TUPLE);
	test::eq(f1[1].name, "rot");
	test::eq(prog.expr(f1[1].value).kind, ExprKind.TUPLE);
	test::eq(f1[2].name, "scale");
	test::eq(prog.expr(f1[2].value).kind, ExprKind.TUPLE);
	test::eq(f1[3].name, "color");
	test::eq(prog.expr(f1[3].value).text, "#ffccaa");

	// 2: multiline record with comments, newline before ':', escaped string key, and `material` key
	Expr* e2 = prog.expr(prog.stmt(prog.top_stmts[2]).assign.value);
	test::eq(e2.kind, ExprKind.RECORD);
	CallArg[] f2 = prog.call_arg_slice(e2.record.field_start, e2.record.field_count);
	test::eq(f2.len, 4);
	test::eq(f2[0].name, "pos");
	test::eq(f2[1].name, "rot");
	test::eq(f2[2].name, "esc\nkey");
	test::eq(prog.expr(f2[2].value).flag, true);
	test::eq(f2[3].name, "material");
	test::eq(prog.expr(f2[3].value).name, "wood");

	// 3: nested records and calls preserve non-interleaved `call_args` slices
	Expr* e3 = prog.expr(prog.stmt(prog.top_stmts[3]).assign.value);
	test::eq(e3.kind, ExprKind.RECORD);
	CallArg[] f3 = prog.call_arg_slice(e3.record.field_start, e3.record.field_count);
	test::eq(f3.len, 2);
	test::eq(f3[0].name, "a");
	test::eq(f3[1].name, "b");

	Expr* rec_a = prog.expr(f3[0].value);
	test::eq(rec_a.kind, ExprKind.RECORD);
	CallArg[] fa = prog.call_arg_slice(rec_a.record.field_start, rec_a.record.field_count);
	test::eq(fa.len, 2);
	test::eq(fa[0].name, "inner");
	test::eq_approx(prog.expr(fa[0].value).num, 1.0, delta: 1e-12);
	test::eq(fa[1].name, "deeper");
	Expr* foo_call = prog.expr(fa[1].value);
	test::eq(foo_call.kind, ExprKind.CALL);
	test::eq(foo_call.call.callee, "foo");
	CallArg[] foo_args = prog.call_arg_slice(foo_call.call.arg_start, foo_call.call.arg_count);
	test::eq(foo_args.len, 2);
	test::eq(foo_args[0].name, "x");
	test::eq(foo_args[1].name, "y");

	Expr* bar_call = prog.expr(f3[1].value);
	test::eq(bar_call.kind, ExprKind.CALL);
	CallArg[] bar_args = prog.call_arg_slice(bar_call.call.arg_start, bar_call.call.arg_count);
	test::eq(bar_args.len, 2);
	test::eq(bar_args[0].name, "p");
	test::eq(bar_args[1].name, "q");
	Expr* rec_p = prog.expr(bar_args[0].value);
	test::eq(rec_p.kind, ExprKind.RECORD);
	CallArg[] fp = prog.call_arg_slice(rec_p.record.field_start, rec_p.record.field_count);
	test::eq(fp.len, 1);
	test::eq(fp[0].name, "k");
	test::eq_approx(prog.expr(fp[0].value).num, 4.0, delta: 1e-12);

	// 4..9: list comp, ternary, field, index, pipe, material = record
	Expr* comp = prog.expr(prog.stmt(prog.top_stmts[4]).assign.value);
	test::eq(comp.kind, ExprKind.LIST_COMP);
	test::eq(prog.expr(comp.list_comp.body).kind, ExprKind.RECORD);

	Expr* tern = prog.expr(prog.stmt(prog.top_stmts[5]).assign.value);
	test::eq(tern.kind, ExprKind.TERNARY);
	test::eq(prog.expr(tern.ternary.then_expr).kind, ExprKind.RECORD);
	test::eq(prog.expr(tern.ternary.else_expr).kind, ExprKind.RECORD);

	Expr* fld = prog.expr(prog.stmt(prog.top_stmts[6]).assign.value);
	test::eq(fld.kind, ExprKind.FIELD);
	test::eq(fld.field_op.field, "pos");
	test::eq(prog.expr(fld.field_op.target).kind, ExprKind.RECORD);

	Expr* idx = prog.expr(prog.stmt(prog.top_stmts[7]).assign.value);
	test::eq(idx.kind, ExprKind.INDEX);
	test::eq(prog.expr(idx.index_op.target).kind, ExprKind.RECORD);
	test::eq(prog.expr(idx.index_op.index).text, "my-key");

	Expr* piped = prog.expr(prog.stmt(prog.top_stmts[8]).assign.value);
	test::eq(piped.kind, ExprKind.PIPE);
	test::eq(prog.expr(piped.pipe.left).kind, ExprKind.RECORD);
	test::eq(prog.expr(piped.pipe.right).call.callee, "build");

	Expr* rec_mat = prog.expr(prog.stmt(prog.top_stmts[9]).material.value);
	test::eq(rec_mat.kind, ExprKind.RECORD);

	// 10..11: block returning record, and record containing block
	Expr* fn_blk = prog.expr(prog.stmt(prog.top_stmts[10]).fn_def.body);
	test::eq(fn_blk.kind, ExprKind.BLOCK);
	test::eq(prog.expr(fn_blk.block.result).kind, ExprKind.RECORD);

	Expr* cfg = prog.expr(prog.stmt(prog.top_stmts[11]).assign.value);
	test::eq(cfg.kind, ExprKind.RECORD);
	CallArg[] cfg_fields = prog.call_arg_slice(cfg.record.field_start, cfg.record.field_count);
	test::eq(cfg_fields.len, 2);
	test::eq(prog.expr(cfg_fields[0].value).kind, ExprKind.BLOCK);
	test::eq(prog.expr(cfg_fields[1].value).kind, ExprKind.TUPLE);

	// 12..14: blocks starting with string, ident, or ternary stay BLOCK
	test::eq(prog.expr(prog.stmt(prog.top_stmts[12]).assign.value).kind, ExprKind.BLOCK);
	test::eq(prog.expr(prog.stmt(prog.top_stmts[13]).assign.value).kind, ExprKind.BLOCK);
	test::eq(prog.expr(prog.stmt(prog.top_stmts[14]).assign.value).kind, ExprKind.BLOCK);

	// 15: standalone record expression statement
	Stmt* s15 = prog.stmt(prog.top_stmts[15]);
	test::eq(s15.kind, StmtKind.EXPR);
	test::eq(prog.expr(s15.expr.value).kind, ExprKind.RECORD);

	// 16..18: def = record, empty record in call, empty record inside block
	test::eq(prog.expr(prog.stmt(prog.top_stmts[16]).fn_def.body).kind, ExprKind.RECORD);

	Expr* call17 = prog.expr(prog.stmt(prog.top_stmts[17]).assign.value);
	test::eq(call17.kind, ExprKind.CALL);
	CallArg[] args17 = prog.call_arg_slice(call17.call.arg_start, call17.call.arg_count);
	test::eq(args17.len, 1);
	test::eq(prog.expr(args17[0].value).kind, ExprKind.RECORD);
	test::eq(prog.expr(args17[0].value).record.field_count, 0);

	Expr* blk18 = prog.expr(prog.stmt(prog.top_stmts[18]).assign.value);
	test::eq(blk18.kind, ExprKind.BLOCK);
	test::eq(prog.expr(blk18.block.result).kind, ExprKind.RECORD);
	test::eq(prog.expr(blk18.block.result).record.field_count, 0);
}

fn void test_record_literal_errors_and_no_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	DString err;
	err.init(mem);
	defer err.free();

	// Valid record with escaped string key frees cleanly
	Program ok = lang::parse_program("r = { \"a\\nb\": 1, pos: (0.64, 0, 0) }", &tracker, &err)!!;
	ok.free();
	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);

	// 1. Empty string key
	test::@error(lang::parse_program("r = { \"\": 1 }", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().contains("cannot be empty"), true);

	// 2. Duplicate identifier key
	test::@error(lang::parse_program("r = { a: 1, a: 2 }", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().contains("Duplicate record key 'a'"), true);

	// 3. Duplicate mixed identifier & string key
	test::@error(lang::parse_program("r = { a: 1, \"a\": 2 }", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().contains("Duplicate record key 'a'"), true);

	// 4. Duplicate escaped string key
	test::@error(lang::parse_program("r = { \"a\\nb\": 1, \"a\\nb\": 2 }", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().contains("Duplicate record key"), true);

	// 5. Invalid key token after comma
	test::@error(lang::parse_program("r = { a: 1, 123: 2 }", &tracker, &err), lang::PARSE_ERROR);

	// 6. Missing colon on second field
	test::@error(lang::parse_program("r = { a: 1, b }", &tracker, &err), lang::PARSE_ERROR);

	// 7. Missing field value
	test::@error(lang::parse_program("r = { a: }", &tracker, &err), lang::PARSE_ERROR);

	// 8. Missing comma / semicolon separator
	test::@error(lang::parse_program("r = { a: 1 b: 2 }", &tracker, &err), lang::PARSE_ERROR);
	test::@error(lang::parse_program("r = { a: 1; b: 2 }", &tracker, &err), lang::PARSE_ERROR);

	// 9. Unclosed record
	test::@error(lang::parse_program("r = { a: 1", &tracker, &err), lang::PARSE_ERROR);
	test::@error(lang::parse_program("r = { a: 1,", &tracker, &err), lang::PARSE_ERROR);

	// 10. Block forms on material/def/anim still reject empty `{}`
	test::@error(lang::parse_program("material m {}", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().contains("Block cannot be empty"), true);
	test::@error(lang::parse_program("def f() {}", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().contains("Block cannot be empty"), true);
	test::@error(lang::parse_program("anim a {}", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().contains("Block cannot be empty"), true);

	// 11. Deeply nested records hit MAX_PARSE_DEPTH
	DString deep;
	deep.init(mem);
	defer deep.free();
	deep.append("r = ");
	for (int i = 0; i < 80; i++) deep.append("{ a: ");
	deep.append_char('1');
	for (int i = 0; i < 80; i++) deep.append(" }");
	test::@error(lang::parse_program(deep.str_view(), &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().contains("nesting depth"), true);

	// 12. All failed record parse paths leak zero bytes
	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_material_keyword_as_identifier()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	DString err;
	err.init(mem);
	defer err.free();

	String src =
`def wrap(material=0) = seam_drift(material=material)
def pick(material=0) {
  material = material != 0 ? material : 1
  material
}
l1 = material => material
l2 = (a, material=0) => material
comp = [material for material in mats]
a, material = pair
matched = match material { 0 => 1, _ => material }
`;
	Program prog = lang::parse_program(src, &tracker, &err)!!;
	test::eq(err.len(), 0);
	test::eq(prog.top_stmts.len(), 7);

	Stmt* s0 = prog.stmt(prog.top_stmts[0]);
	test::eq(s0.kind, StmtKind.DEF);
	ParamDef[] p0 = prog.param_slice(s0.fn_def.param_start, s0.fn_def.param_count);
	test::eq(p0.len, 1);
	test::eq(p0[0].name, "material");
	Expr* call0 = prog.expr(s0.fn_def.body);
	CallArg[] a0 = prog.call_arg_slice(call0.call.arg_start, call0.call.arg_count);
	test::eq(a0[0].name, "material");
	test::eq(prog.expr(a0[0].value).kind, ExprKind.IDENT);
	test::eq(prog.expr(a0[0].value).name, "material");

	Stmt* s1 = prog.stmt(prog.top_stmts[1]);
	test::eq(s1.kind, StmtKind.DEF);
	Expr* b1 = prog.expr(s1.fn_def.body);
	test::eq(b1.kind, ExprKind.BLOCK);
	StmtId[] b1_stmts = prog.block_stmt_slice(b1.block.stmt_start, b1.block.stmt_count);
	test::eq(b1_stmts.len, 1);
	test::eq(prog.stmt(b1_stmts[0]).kind, StmtKind.ASSIGN);
	test::eq(prog.stmt(b1_stmts[0]).assign.name, "material");
	test::eq(prog.expr(b1.block.result).kind, ExprKind.IDENT);
	test::eq(prog.expr(b1.block.result).name, "material");

	Expr* l1 = prog.expr(prog.stmt(prog.top_stmts[2]).assign.value);
	test::eq(l1.kind, ExprKind.LAMBDA);
	test::eq(prog.param_slice(l1.lambda.param_start, l1.lambda.param_count)[0].name, "material");

	Expr* l2 = prog.expr(prog.stmt(prog.top_stmts[3]).assign.value);
	test::eq(l2.kind, ExprKind.LAMBDA);
	test::eq(prog.param_slice(l2.lambda.param_start, l2.lambda.param_count)[1].name, "material");

	Expr* comp = prog.expr(prog.stmt(prog.top_stmts[4]).assign.value);
	test::eq(comp.kind, ExprKind.LIST_COMP);
	test::eq(comp.list_comp.var_name, "material");

	Stmt* unpack = prog.stmt(prog.top_stmts[5]);
	test::eq(unpack.kind, StmtKind.UNPACK_ASSIGN);
	test::eq(prog.ident_name_slice(unpack.unpack_assign.name_start, unpack.unpack_assign.name_count)[1], "material");

	Expr* mexpr = prog.expr(prog.stmt(prog.top_stmts[6]).assign.value);
	test::eq(mexpr.kind, ExprKind.MATCH);
	test::eq(prog.expr(mexpr.match_expr.subject).kind, ExprKind.IDENT);
	test::eq(prog.expr(mexpr.match_expr.subject).name, "material");

	prog.free();
	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}
