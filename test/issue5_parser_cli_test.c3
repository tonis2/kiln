<*
 Unit tests for Issue #5 items #3 (multiline `?`, `:`, `+` parser continuation)
 and #5 (CLI `-o` alias and `--bake` / `--res` harmonization).
*>
module kiln_issue5_parser_cli_test @test;

import std::core::test;
import std::core::mem::allocators;
import kiln;
import kiln::lang;
import kiln::mesh;
import kiln::tex;

fn void test_multiline_ternary_top_level_and_blocks()
{
	String src =
`top_v = (1 < 2)
  ? 10
  : 20

top_trail = (2 < 1) ?
  10 :
  20

top_chain = 2 == 1
  ? "one"
  : 2 == 2
  ? "two"
  : "other"

def pick_branch(nc) {
  v = (nc > 1)
    # true branch after comment
    ? "many"
    # false branch after comment
    : "single"
  v
}

def pick_chained(nc) {
  nc == 0
    ? 100
    : nc == 1
    ? 200
    : nc == 2 ?
      300 :
      400
}

r0 = pick_branch(3)
r1 = pick_branch(1)
c0 = pick_chained(0)
c1 = pick_chained(1)
c2 = pick_chained(2)
c3 = pick_chained(9)
`;
	DString err;
	err.init(mem);
	defer err.free();

	Program prog = lang::parse_program(src, mem, &err)!!;
	defer prog.free();
	test::eq(err.len(), 0);
	test::eq(prog.top_stmts.len(), 11);

	Expr* top_v = prog.expr(prog.stmt(prog.top_stmts[0]).assign.value);
	test::eq(top_v.kind, ExprKind.TERNARY);
	test::eq_approx(prog.expr(top_v.ternary.then_expr).num, 10.0, delta: 1e-12);
	test::eq_approx(prog.expr(top_v.ternary.else_expr).num, 20.0, delta: 1e-12);

	Expr* top_chain = prog.expr(prog.stmt(prog.top_stmts[2]).assign.value);
	test::eq(top_chain.kind, ExprKind.TERNARY);
	test::eq(prog.expr(top_chain.ternary.else_expr).kind, ExprKind.TERNARY);

	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult res = ev.eval(src);
	defer res.free();
	test::eq(res.ok, true);
	test::eq(res.error.len, 0);

	test::eq_approx(ev.vars.get_ref("top_v")!!.num, 10.0, delta: 1e-12);
	test::eq_approx(ev.vars.get_ref("top_trail")!!.num, 20.0, delta: 1e-12);
	test::eq(ev.vars.get_ref("top_chain")!!.str, "two");
	test::eq(ev.vars.get_ref("r0")!!.str, "many");
	test::eq(ev.vars.get_ref("r1")!!.str, "single");
	test::eq_approx(ev.vars.get_ref("c0")!!.num, 100.0, delta: 1e-12);
	test::eq_approx(ev.vars.get_ref("c1")!!.num, 200.0, delta: 1e-12);
	test::eq_approx(ev.vars.get_ref("c2")!!.num, 300.0, delta: 1e-12);
	test::eq_approx(ev.vars.get_ref("c3")!!.num, 400.0, delta: 1e-12);
}

fn void test_multiline_plus_in_def_blocks_and_top_level()
{
	String src =
`top_sum = 1
  + 2
  + 3

top_trail_sum = 4 +
  5 +
  6

def calc_num(a, b) {
  s = a
    # comment before leading +
    + b
    + 10
  s
}

def join_str(a, b) {
  prefix = a +
    "-"
  prefix
    + b
}

def combine_lists(a, b, c, d) {
  parts = [a, b]
    + [c, d]
  parts
}

def make_stack(w) {
  a = box(w, 0.5, w) | ground()
  b = box(w * 0.5, 0.5, w * 0.5) | on(a)
  c = cyl(w * 0.25, 0.5) | on(b)
  parts = [a]
    + [b, c]
  parts
    | merge()
}

def sum_as_result(x) {
  x
    + 7
}

n = calc_num(3, 4)
txt = join_str("iron", "crate")
lst = combine_lists(1, 2, 3, 4)
res_num = sum_as_result(5)
tower = make_stack(1.0)
`;
	DString err;
	err.init(mem);
	defer err.free();

	Program prog = lang::parse_program(src, mem, &err)!!;
	defer prog.free();
	test::eq(err.len(), 0);
	test::eq(prog.top_stmts.len(), 12);

	Expr* top_sum = prog.expr(prog.stmt(prog.top_stmts[0]).assign.value);
	test::eq(top_sum.kind, ExprKind.BINARY);
	test::eq(top_sum.binary.op, BinaryOp.ADD);
	test::eq(prog.expr(top_sum.binary.left).kind, ExprKind.BINARY);
	test::eq_approx(prog.expr(top_sum.binary.right).num, 3.0, delta: 1e-12);

	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult res = ev.eval(src);
	defer res.free();
	test::eq(res.ok, true);
	test::eq(res.error.len, 0);

	test::eq_approx(ev.vars.get_ref("top_sum")!!.num, 6.0, delta: 1e-12);
	test::eq_approx(ev.vars.get_ref("top_trail_sum")!!.num, 15.0, delta: 1e-12);
	test::eq_approx(ev.vars.get_ref("n")!!.num, 17.0, delta: 1e-12);
	test::eq(ev.vars.get_ref("txt")!!.str, "iron-crate");
	test::eq_approx(ev.vars.get_ref("res_num")!!.num, 12.0, delta: 1e-12);

	Value* lst = ev.vars.get_ref("lst")!!;
	test::eq(lst.kind, ValueKind.LIST);
	test::eq(lst.elems.len(), 4);
	test::eq_approx((*lst.elems)[0].num, 1.0, delta: 1e-12);
	test::eq_approx((*lst.elems)[3].num, 4.0, delta: 1e-12);

	ScenePart* tower = ev.scene.find_part("tower")!!;
	test::eq(mesh::check_invariants(&tower.mesh).ok, true);
	test::eq_approx(tower.mesh.aabb().min.y, 0.0, delta: 1e-6);
	test::eq_approx(tower.mesh.aabb().max.y, 1.5, delta: 1e-6);
}

fn void test_multiline_mixed_ternary_pipe_and_plus()
{
	String src =
`def build(flag, x) {
  chosen = flag
    ? box(1)
      | move(x, 0, 0)
    : box(2)
      | move(-x, 0, 0)
  label = (x > 0)
    ? "pos:"
      + "x"
    : "neg"
  (chosen.center.x, label)
}

p = build(true, 3)
def mixed_sub_add(a, b, c) {
  a - b
    + c
}

def is_pos(v) = v > 0

def pipe_then_tern(d) {
  d
    | is_pos()
    ? "positive"
    : "nonpos"
}

q = build(false, -2)
sa = mixed_sub_add(10, 3, 2)
pt0 = pipe_then_tern(0)
pt1 = pipe_then_tern(5)
`;
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult res = ev.eval(src);
	defer res.free();
	test::eq(res.error, "");
	test::eq(res.ok, true);

	Value* p = ev.vars.get_ref("p")!!;
	test::eq_approx((*p.elems)[0].num, 3.0, delta: 1e-6);
	test::eq((*p.elems)[1].str, "pos:x");

	Value* q = ev.vars.get_ref("q")!!;
	test::eq_approx((*q.elems)[0].num, 2.0, delta: 1e-6);
	test::eq((*q.elems)[1].str, "neg");

	test::eq_approx(ev.vars.get_ref("sa")!!.num, 9.0, delta: 1e-12);
	test::eq(ev.vars.get_ref("pt0")!!.str, "nonpos");
	test::eq(ev.vars.get_ref("pt1")!!.str, "positive");
}

fn void test_statement_boundaries_and_unary_minus_preserved()
{
	String src =
`a = 1
b = 2
-b

def neg_result(x) {
  y = x + 1
  -y
}

def two_stmts(x) {
  u = x - 1
  -2
}

r = neg_result(4)
s = two_stmts(10)
`;
	DString err;
	err.init(mem);
	defer err.free();

	Program prog = lang::parse_program(src, mem, &err)!!;
	defer prog.free();
	test::eq(err.len(), 0);
	test::eq(prog.top_stmts.len(), 7);

	// Top-level statement 2 is `-b` (unary NEG), NOT `2 - b`.
	Stmt* s1 = prog.stmt(prog.top_stmts[1]);
	test::eq(s1.kind, StmtKind.ASSIGN);
	test::eq_approx(prog.expr(s1.assign.value).num, 2.0, delta: 1e-12);

	Stmt* s2 = prog.stmt(prog.top_stmts[2]);
	test::eq(s2.kind, StmtKind.EXPR);
	Expr* neg_b = prog.expr(s2.expr.value);
	test::eq(neg_b.kind, ExprKind.UNARY);
	test::eq(neg_b.unary.op, UnaryOp.NEG);
	test::eq(prog.expr(neg_b.unary.operand).name, "b");

	// Inside `def neg_result(x)`, `y = x + 1` and `-y` remain separate statements.
	Expr* blk_neg = prog.expr(prog.stmt(prog.top_stmts[3]).fn_def.body);
	test::eq(blk_neg.kind, ExprKind.BLOCK);
	test::eq(blk_neg.block.stmt_count, 1);
	test::eq(prog.expr(blk_neg.block.result).kind, ExprKind.UNARY);
	test::eq(prog.expr(blk_neg.block.result).unary.op, UnaryOp.NEG);

	// Inside `def two_stmts(x)`, `u = x - 1` and `-2` remain separate statements.
	Expr* blk_two = prog.expr(prog.stmt(prog.top_stmts[4]).fn_def.body);
	test::eq(blk_two.block.stmt_count, 1);
	test::eq(prog.expr(blk_two.block.result).kind, ExprKind.UNARY);

	Evaluator ev;
	ev.init(mem);
	defer ev.free();
	EvalResult res = ev.eval(src);
	defer res.free();
	test::eq(res.ok, true);
	test::eq_approx(ev.vars.get_ref("r")!!.num, -5.0, delta: 1e-12);
	test::eq_approx(ev.vars.get_ref("s")!!.num, -2.0, delta: 1e-12);
}

fn void test_multiline_continuation_errors_and_no_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	DString err;
	err.init(mem);
	defer err.free();

	// Semicolon terminates statement before newline + `+` / `?`.
	test::@error(lang::parse_program("a = 1;\n+ 2", &tracker, &err), lang::PARSE_ERROR);
	test::@error(lang::parse_program("def f() {\n  a = 1;\n  + 2\n}", &tracker, &err), lang::PARSE_ERROR);
	test::@error(lang::parse_program("a = 1;\n? 2 : 3", &tracker, &err), lang::PARSE_ERROR);

	// Missing `:` across lines in multiline ternary.
	test::@error(lang::parse_program("x = a\n  ? b\nc = 1", &tracker, &err), lang::PARSE_ERROR);
	test::eq(err.str_view().contains("Expected ':'"), true);

	// Dangling `+`, `?`, `:` at EOF or block end.
	test::@error(lang::parse_program("x = 1 +\n", &tracker, &err), lang::PARSE_ERROR);
	test::@error(lang::parse_program("def f() {\n  1 ?\n  2 :\n}", &tracker, &err), lang::PARSE_ERROR);

	// Stray leading `:` or `+`.
	test::@error(lang::parse_program("def f() {\n  : 1\n}", &tracker, &err), lang::PARSE_ERROR);
	test::@error(lang::parse_program("+ 1", &tracker, &err), lang::PARSE_ERROR);

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_cli_out_alias_and_bake_res_harmonization()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	DString err;
	err.init(mem);
	defer err.free();

	// 1. `-o` alias on export, eval, and bake
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EXPORT, &tracker);
		defer opts.free();
		String[3] args = { "scene.kiln", "-o", "out.glb" };
		kiln::CliAction act = kiln::parse_script_cmd_args("export", args[..], EXPORT, &opts, &err)!!;
		test::eq(act, kiln::CliAction.RUN);
		test::eq(opts.input_path, "scene.kiln");
		test::eq(opts.out_path, "out.glb");
		test::eq(opts.bake_res, 0u);
	}
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EVAL, &tracker);
		defer opts.free();
		String[3] args = { "scene.kiln", "-o", "eval_out.glb" };
		kiln::parse_script_cmd_args("eval", args[..], EVAL, &opts, &err)!!;
		test::eq(opts.out_path, "eval_out.glb");
	}
	{
		kiln::ScriptCmdOpts opts;
		opts.init(BAKE, &tracker);
		defer opts.free();
		String[3] args = { "scene.kiln", "-o", "bake_out.glb" };
		kiln::parse_script_cmd_args("bake", args[..], BAKE, &opts, &err)!!;
		test::eq(opts.out_path, "bake_out.glb");
		test::eq(opts.bake_res, tex::DEFAULT_BAKE_RES);
	}

	// 2. `--bake 512` and `--bake 256` remain unchanged
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EVAL, &tracker);
		defer opts.free();
		String[3] args = { "scene.kiln", "--bake", "256" };
		kiln::parse_script_cmd_args("eval", args[..], EVAL, &opts, &err)!!;
		test::eq(opts.bake_res, 256u);
	}
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EXPORT, &tracker);
		defer opts.free();
		String[5] args = { "scene.kiln", "-o", "out.glb", "--bake", "512" };
		kiln::parse_script_cmd_args("export", args[..], EXPORT, &opts, &err)!!;
		test::eq(opts.bake_res, 512u);
		test::eq(opts.out_path, "out.glb");
	}

	// 3. `--bake --res 256` and `--res 256 --bake` harmonize cleanly
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EXPORT, &tracker);
		defer opts.free();
		String[6] args = { "scene.kiln", "-o", "out.glb", "--bake", "--res", "256" };
		kiln::parse_script_cmd_args("export", args[..], EXPORT, &opts, &err)!!;
		test::eq(opts.bake_res, 256u);
		test::eq(opts.out_path, "out.glb");
	}
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EVAL, &tracker);
		defer opts.free();
		String[4] args = { "scene.kiln", "--res", "256", "--bake" };
		kiln::parse_script_cmd_args("eval", args[..], EVAL, &opts, &err)!!;
		test::eq(opts.bake_res, 256u);
	}
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EVAL, &tracker);
		defer opts.free();
		String[6] args = { "scene.kiln", "--res", "256", "--bake", "-o", "out.glb" };
		kiln::parse_script_cmd_args("eval", args[..], EVAL, &opts, &err)!!;
		test::eq(opts.bake_res, 256u);
		test::eq(opts.out_path, "out.glb");
	}

	// 4. Bare `--bake` defaults to 512 (at end, before `-o`, before input `.kiln`)
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EVAL, &tracker);
		defer opts.free();
		String[2] args = { "scene.kiln", "--bake" };
		kiln::parse_script_cmd_args("eval", args[..], EVAL, &opts, &err)!!;
		test::eq(opts.bake_res, tex::DEFAULT_BAKE_RES);
	}
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EXPORT, &tracker);
		defer opts.free();
		String[4] args = { "scene.kiln", "--bake", "-o", "out.glb" };
		kiln::parse_script_cmd_args("export", args[..], EXPORT, &opts, &err)!!;
		test::eq(opts.bake_res, tex::DEFAULT_BAKE_RES);
		test::eq(opts.out_path, "out.glb");
	}
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EVAL, &tracker);
		defer opts.free();
		String[4] args = { "--bake", "scene.kiln", "-o", "out.glb" };
		kiln::parse_script_cmd_args("eval", args[..], EVAL, &opts, &err)!!;
		test::eq(opts.input_path, "scene.kiln");
		test::eq(opts.bake_res, tex::DEFAULT_BAKE_RES);
		test::eq(opts.out_path, "out.glb");
	}

	// 5. `kiln bake` accepts `--res`, `--bake <N>`, bare `--bake`, and `--res <N> --bake`
	{
		kiln::ScriptCmdOpts opts;
		opts.init(BAKE, &tracker);
		defer opts.free();
		String[5] args = { "scene.kiln", "-o", "out.glb", "--res", "1024" };
		kiln::parse_script_cmd_args("bake", args[..], BAKE, &opts, &err)!!;
		test::eq(opts.bake_res, 1024u);
	}
	{
		kiln::ScriptCmdOpts opts;
		opts.init(BAKE, &tracker);
		defer opts.free();
		String[5] args = { "scene.kiln", "-o", "out.glb", "--bake", "256" };
		kiln::parse_script_cmd_args("bake", args[..], BAKE, &opts, &err)!!;
		test::eq(opts.bake_res, 256u);
	}
	{
		kiln::ScriptCmdOpts opts;
		opts.init(BAKE, &tracker);
		defer opts.free();
		String[6] args = { "scene.kiln", "--res", "256", "--bake", "-o", "out.glb" };
		kiln::parse_script_cmd_args("bake", args[..], BAKE, &opts, &err)!!;
		test::eq(opts.bake_res, 256u);
	}

	// 6. Help flag returns SHOW_HELP cleanly
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EVAL, &tracker);
		defer opts.free();
		String[1] args = { "--help" };
		kiln::CliAction act = kiln::parse_script_cmd_args("eval", args[..], EVAL, &opts, &err)!!;
		test::eq(act, kiln::CliAction.SHOW_HELP);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_cli_validation_errors_and_no_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	DString err;
	err.init(mem);
	defer err.free();

	// Missing value for `-o`
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EXPORT, &tracker);
		defer opts.free();
		String[2] args = { "scene.kiln", "-o" };
		test::@error(kiln::parse_script_cmd_args("export", args[..], EXPORT, &opts, &err), kiln::CLI_BAD_ARGS);
		test::eq(err.str_view().contains("missing value for -o"), true);
	}

	// Missing `-o, --out` on export and bake
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EXPORT, &tracker);
		defer opts.free();
		String[1] args = { "scene.kiln" };
		test::@error(kiln::parse_script_cmd_args("export", args[..], EXPORT, &opts, &err), kiln::CLI_BAD_ARGS);
		test::eq(err.str_view().contains("-o, --out"), true);
	}
	{
		kiln::ScriptCmdOpts opts;
		opts.init(BAKE, &tracker);
		defer opts.free();
		String[1] args = { "scene.kiln" };
		test::@error(kiln::parse_script_cmd_args("bake", args[..], BAKE, &opts, &err), kiln::CLI_BAD_ARGS);
		test::eq(err.str_view().contains("-o, --out"), true);
	}

	// Invalid `--bake` values: non-integer, zero, negative number, negative float
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EVAL, &tracker);
		defer opts.free();
		String[3] args = { "scene.kiln", "--bake", "abc" };
		test::@error(kiln::parse_script_cmd_args("eval", args[..], EVAL, &opts, &err), kiln::CLI_BAD_ARGS);
		test::eq(err.str_view().contains("invalid bake resolution 'abc'"), true);
	}
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EVAL, &tracker);
		defer opts.free();
		String[3] args = { "scene.kiln", "--bake", "0" };
		test::@error(kiln::parse_script_cmd_args("eval", args[..], EVAL, &opts, &err), kiln::CLI_BAD_ARGS);
		test::eq(err.str_view().contains("invalid bake resolution '0'"), true);
	}
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EVAL, &tracker);
		defer opts.free();
		String[3] args = { "scene.kiln", "--bake", "-5" };
		test::@error(kiln::parse_script_cmd_args("eval", args[..], EVAL, &opts, &err), kiln::CLI_BAD_ARGS);
		test::eq(err.str_view().contains("invalid bake resolution '-5'"), true);
	}
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EVAL, &tracker);
		defer opts.free();
		String[3] args = { "scene.kiln", "--bake", "-.5" };
		test::@error(kiln::parse_script_cmd_args("eval", args[..], EVAL, &opts, &err), kiln::CLI_BAD_ARGS);
		test::eq(err.str_view().contains("invalid bake resolution '-.5'"), true);
	}

	// Invalid `--res` values and missing value
	{
		kiln::ScriptCmdOpts opts;
		opts.init(BAKE, &tracker);
		defer opts.free();
		String[5] args = { "scene.kiln", "-o", "out.glb", "--res", "0" };
		test::@error(kiln::parse_script_cmd_args("bake", args[..], BAKE, &opts, &err), kiln::CLI_BAD_ARGS);
		test::eq(err.str_view().contains("invalid bake resolution '0'"), true);
	}
	{
		kiln::ScriptCmdOpts opts;
		opts.init(BAKE, &tracker);
		defer opts.free();
		String[5] args = { "scene.kiln", "-o", "out.glb", "--res", "-5" };
		test::@error(kiln::parse_script_cmd_args("bake", args[..], BAKE, &opts, &err), kiln::CLI_BAD_ARGS);
		test::eq(err.str_view().contains("invalid bake resolution '-5'"), true);
	}
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EVAL, &tracker);
		defer opts.free();
		String[2] args = { "scene.kiln", "--res" };
		test::@error(kiln::parse_script_cmd_args("eval", args[..], EVAL, &opts, &err), kiln::CLI_BAD_ARGS);
		test::eq(err.str_view().contains("missing value for --res"), true);
	}

	// Bare `--bake` followed by an unknown flag still reports unknown option (not invalid bake resolution)
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EVAL, &tracker);
		defer opts.free();
		String[3] args = { "scene.kiln", "--bake", "--bogus" };
		test::@error(kiln::parse_script_cmd_args("eval", args[..], EVAL, &opts, &err), kiln::CLI_BAD_ARGS);
		test::eq(err.str_view().contains("unknown option for eval: '--bogus'"), true);
	}

	// Bare `--bake` without a script path reports missing `<file.kiln>`
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EVAL, &tracker);
		defer opts.free();
		String[1] args = { "--bake" };
		test::@error(kiln::parse_script_cmd_args("eval", args[..], EVAL, &opts, &err), kiln::CLI_BAD_ARGS);
		test::eq(err.str_view().contains("requires a <file.kiln> path"), true);
	}

	// Preset allocation + subsequent error frees cleanly without leaks
	{
		kiln::ScriptCmdOpts opts;
		opts.init(EXPORT, &tracker);
		defer opts.free();
		String[5] args = { "scene.kiln", "--preset", "oak_wood", "--preview", "p.png" };
		test::@error(kiln::parse_script_cmd_args("export", args[..], EXPORT, &opts, &err), kiln::CLI_BAD_ARGS);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}
