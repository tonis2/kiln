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

	// 4. Lexer error: stray '&' at 1:3
	test::@error(lang::parse_program("a & b", &tracker, &err), lang::LEX_ERROR);
	test::eq(err.str_view().starts_with("1:3:"), true);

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
