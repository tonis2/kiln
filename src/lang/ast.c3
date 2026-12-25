<*
 Arena-indexed Abstract Syntax Tree for `.kiln` programs.

 Every expression, statement, argument slice, and owned string lives inside a
 single `Program` container indexed by `ExprId` (`NO_EXPR` when absent) and
 `StmtId`, avoiding pointer-chasing trees and making cleanup a single `Program.free()`.
*>
module kiln::lang;

import std::collections::list;

<* Index into `Program.exprs`, or `NO_EXPR` (`-1`) when absent. *>
typedef ExprId @constinit = int;

<* Index into `Program.stmts`. *>
typedef StmtId @constinit = int;

<* Sentinel indicating no expression node. *>
const ExprId NO_EXPR = -1;

<* Prefix unary operators. *>
enum UnaryOp : char
{
	NEG,
	NOT,
}

<* Infix binary operators. *>
enum BinaryOp : char
{
	ADD,
	SUB,
	MUL,
	DIV,
	MOD,
	BIT_AND,
	EQ,
	NE,
	LT,
	LE,
	GT,
	GE,
	AND,
	OR,
}

<* Discriminant for `Expr` AST nodes. *>
enum ExprKind : char
{
	NUMBER,
	BOOL,
	STRING,
	IDENT,
	UNARY,
	BINARY,
	TERNARY,
	PIPE,
	CALL,
	TUPLE,
	LIST,
	LIST_COMP,
	INDEX,
	FIELD,
	BLOCK,
	RECORD,
	ASSEMBLE,
	WITH_BLOCK,
	LAMBDA,
	MATCH,
}

<* Discriminant for `Stmt` AST nodes. *>
enum StmtKind : char
{
	ASSIGN,
	UNPACK_ASSIGN,
	MATERIAL,
	ANIM,
	DEF,
	IMPORT,
	EXPR,
}

<* One pattern arm inside a `MATCH` expression. *>
struct MatchArm
{
	<* Pattern expression id, or `NO_EXPR` when `is_wildcard` is true. *>
	ExprId pattern;
	<* Result expression evaluated when this arm matches. *>
	ExprId body;
	<* True for a `_` wildcard fallback arm. *>
	bool is_wildcard;
}

<* One positional/keyword argument in a `CALL` expression or field entry in a `RECORD` literal. *>
struct CallArg
{
	<* Keyword or field name (owned by `Program` via `source` or `owned_strings`), or `""` when positional. *>
	String name;
	<* Argument value expression. *>
	ExprId value;
	<* 1-based line number of the argument. *>
	sz line;
	<* 1-based column number of the argument. *>
	sz col;
}

<* One parameter declaration in a `DEF` statement. *>
struct ParamDef
{
	<* Parameter name (borrowed from `Program.source`). *>
	String name;
	<* Default value expression, or `NO_EXPR` (`-1`) when required. *>
	ExprId default_value;
}

<* Tagged expression node stored in `Program.exprs`. *>
struct Expr
{
	<* Active variant tag. *>
	ExprKind kind;
	<* 1-based source line of the node. *>
	sz line;
	<* 1-based source column of the node. *>
	sz col;
	union
	{
		<* Numeric value when `kind == NUMBER`. *>
		double num;
		<* Boolean value when `kind == BOOL`. *>
		bool flag;
		<* Unescaped string value when `kind == STRING` (owned by `Program`). *>
		String text;
		<* Identifier name when `kind == IDENT` (borrowed from `Program.source`). *>
		String name;
		<* Payload when `kind == UNARY`. *>
		struct unary
		{
			UnaryOp op;
			ExprId operand;
		}
		<* Payload when `kind == BINARY`. *>
		struct binary
		{
			BinaryOp op;
			ExprId left;
			ExprId right;
		}
		<* Payload when `kind == TERNARY`. *>
		struct ternary
		{
			ExprId cond;
			ExprId then_expr;
			ExprId else_expr;
		}
		<* Payload when `kind == PIPE`. *>
		struct pipe
		{
			ExprId left;
			ExprId right;
		}
		<* Payload when `kind == CALL`. *>
		struct call
		{
			String callee;
			sz arg_start;
			sz arg_count;
			<* Optional trailing `{ ... }` block lambda, or `NO_EXPR` when absent. *>
			ExprId trailing_block;
		}
		<* Payload when `kind == TUPLE` or `kind == LIST`. *>
		struct elems
		{
			sz elem_start;
			sz elem_count;
		}
		<* Payload when `kind == LIST_COMP`. *>
		struct list_comp
		{
			String var_name;
			<* Start offset in `Program.ident_names` when unpacking >= 2 variables. *>
			sz var_start;
			<* Number of unpacked variables (`0` when using single `var_name`). *>
			sz var_count;
			ExprId body;
			ExprId iter;
			ExprId filter;
			<* Next chained `for` clause (`LIST_COMP`), or `NO_EXPR` on the innermost clause. *>
			ExprId next;
		}
		<* Payload when `kind == INDEX`. *>
		struct index_op
		{
			ExprId target;
			ExprId index;
		}
		<* Payload when `kind == FIELD`. *>
		struct field_op
		{
			ExprId target;
			String field;
		}
		<* Payload when `kind == BLOCK`. *>
		struct block
		{
			sz stmt_start;
			sz stmt_count;
			ExprId result;
		}
		<* Payload when `kind == RECORD` (entries stored in `Program.call_args`). *>
		struct record
		{
			sz field_start;
			sz field_count;
		}
		<* Payload when `kind == ASSEMBLE` (all statements stored in `Program.block_stmts`). *>
		struct assemble
		{
			sz stmt_start;
			sz stmt_count;
			<* True for `assemble`/`merge { ... }` (always returns mesh); false for `if`/`match`/trailing blocks. *>
			bool require_mesh;
		}
		<* Payload when `kind == WITH_BLOCK` (stage `CALL` ids in `expr_args`, body stmts in `block_stmts`). *>
		struct with_block
		{
			sz stage_start;
			sz stage_count;
			sz stmt_start;
			sz stmt_count;
		}
		<* Payload when `kind == LAMBDA` (parameters stored in `Program.params`). *>
		struct lambda
		{
			sz param_start;
			sz param_count;
			ExprId body;
			bool is_trailing_block;
		}
		<* Payload when `kind == MATCH` (arms stored in `Program.match_arms`). *>
		struct match_expr
		{
			ExprId subject;
			sz arm_start;
			sz arm_count;
		}
	}
}

<* Tagged statement node stored in `Program.stmts`. *>
struct Stmt
{
	<* Active variant tag. *>
	StmtKind kind;
	<* 1-based source line of the statement. *>
	sz line;
	<* 1-based source column of the statement. *>
	sz col;
	union
	{
		<* Payload when `kind == ASSIGN`. *>
		struct assign
		{
			String name;
			ExprId value;
		}
		<* Payload when `kind == UNPACK_ASSIGN` (names stored in `Program.ident_names`). *>
		struct unpack_assign
		{
			sz name_start;
			sz name_count;
			ExprId value;
		}
		<* Payload when `kind == MATERIAL`. *>
		struct material
		{
			String name;
			ExprId value;
		}
		<* Payload when `kind == ANIM`. *>
		struct anim
		{
			String name;
			ExprId value;
		}
		<* Payload when `kind == DEF`. *>
		struct fn_def
		{
			String name;
			sz param_start;
			sz param_count;
			ExprId body;
		}
		<* Payload when `kind == IMPORT`. *>
		struct import_stmt
		{
			String path;
		}
		<* Payload when `kind == EXPR`. *>
		struct expr
		{
			ExprId value;
		}
	}
}

<*
 Arena owning a parsed `.kiln` program and all of its AST buffers and strings.
*>
struct Program
{
	<* Allocator owning `source`, all lists, and `owned_strings`. *>
	Allocator allocator;
	<* Owned copy of the input source so token slices stay valid. *>
	String source;
	<* Expression node arena indexed by `ExprId`. *>
	List {Expr} exprs;
	<* Statement node arena indexed by `StmtId`. *>
	List {Stmt} stmts;
	<* Flat backing store for `TUPLE` and `LIST` element slices. *>
	List {ExprId} expr_args;
	<* Flat backing store for `CALL` argument and `RECORD` field slices. *>
	List {CallArg} call_args;
	<* Flat backing store for `DEF` parameter slices. *>
	List {ParamDef} params;
	<* Ordered top-level statements in the program. *>
	List {StmtId} top_stmts;
	<* Flat backing store for `BLOCK` statement slices. *>
	List {StmtId} block_stmts;
	<* Flat backing store for destructuring target name slices. *>
	List {String} ident_names;
	<* Flat backing store for `MATCH` arm slices. *>
	List {MatchArm} match_arms;
	<* Unescaped string literals owned and freed by `Program.free()`. *>
	List {String} owned_strings;
}

<*
 Initialize `self` with an owned copy of `source` and empty AST arenas.

 @param [&out] self : "Program to initialize"
 @param [&inout] allocator : "Allocator for all program memory"
 @param [in] source : "Source text to copy"
*>
fn void Program.init(&self, Allocator allocator, String source)
{
	*self = {};
	self.allocator = allocator;
	self.source = source.copy(allocator);
	self.exprs.init(allocator);
	self.stmts.init(allocator);
	self.expr_args.init(allocator);
	self.call_args.init(allocator);
	self.params.init(allocator);
	self.top_stmts.init(allocator);
	self.block_stmts.init(allocator);
	self.ident_names.init(allocator);
	self.match_arms.init(allocator);
	self.owned_strings.init(allocator);
}

<*
 Release every buffer and string owned by `self`.

 @param [&inout] self : "Program to free"
*>
fn void Program.free(&self)
{
	self.source.free(self.allocator);
	foreach (&s : self.owned_strings) s.free(self.allocator);
	self.owned_strings.free();
	self.match_arms.free();
	self.ident_names.free();
	self.block_stmts.free();
	self.top_stmts.free();
	self.params.free();
	self.call_args.free();
	self.expr_args.free();
	self.stmts.free();
	self.exprs.free();
}

<*
 Append an expression node to `self` and return its id.

 @param [&inout] self : "Target program"
 @param e : "Expression value to store"

 @return "Allocated `ExprId`"
*>
fn ExprId Program.add_expr(&self, Expr e)
{
	ExprId id = (ExprId)self.exprs.len();
	self.exprs.push(e);
	return id;
}

<*
 Append a statement node to `self` and return its id.

 @param [&inout] self : "Target program"
 @param s : "Statement value to store"

 @return "Allocated `StmtId`"
*>
fn StmtId Program.add_stmt(&self, Stmt s)
{
	StmtId id = (StmtId)self.stmts.len();
	self.stmts.push(s);
	return id;
}

<*
 Register a heap-allocated string created with `self.allocator` so `Program.free()` releases it.

 @param [&inout] self : "Target program"
 @param owned : "String allocated using `self.allocator`"

 @return "The registered string"
*>
fn String Program.add_owned_string(&self, String owned)
{
	self.owned_strings.push(owned);
	return owned;
}

<*
 Look up an expression node by id.

 @param [&inout] self : "Program arena"
 @param id : "Valid expression id"
 @require id >= 0 && (sz)id < self.exprs.len() : "ExprId out of range"

 @return "Borrowed pointer invalid after arena growth"
*>
fn Expr* Program.expr(&self, ExprId id) => self.exprs.get_ref((sz)id);

<*
 Look up a statement node by id.

 @param [&inout] self : "Program arena"
 @param id : "Valid statement id"
 @require id >= 0 && (sz)id < self.stmts.len() : "StmtId out of range"

 @return "Borrowed pointer invalid after arena growth"
*>
fn Stmt* Program.stmt(&self, StmtId id) => self.stmts.get_ref((sz)id);

<*
 Borrow a slice of `ExprId` elements from `self.expr_args`.

 @param [&inout] self : "Program arena"
 @param start : "Starting offset in `expr_args`"
 @param count : "Number of elements"
 @require start >= 0 && count >= 0 && start + count <= self.expr_args.len() : "Expr arg slice out of range"

 @return "Borrowed slice invalid after arena growth"
*>
fn ExprId[] Program.expr_arg_slice(&self, sz start, sz count)
{
	if (count == 0) return {};
	return self.expr_args.array_view()[start : count];
}

<*
 Borrow a slice of `CallArg` entries from `self.call_args`.

 @param [&inout] self : "Program arena"
 @param start : "Starting offset in `call_args`"
 @param count : "Number of arguments"
 @require start >= 0 && count >= 0 && start + count <= self.call_args.len() : "Call arg slice out of range"

 @return "Borrowed slice invalid after arena growth"
*>
fn CallArg[] Program.call_arg_slice(&self, sz start, sz count)
{
	if (count == 0) return {};
	return self.call_args.array_view()[start : count];
}

<*
 Borrow a slice of `ParamDef` entries from `self.params`.

 @param [&inout] self : "Program arena"
 @param start : "Starting offset in `params`"
 @param count : "Number of parameters"
 @require start >= 0 && count >= 0 && start + count <= self.params.len() : "Param slice out of range"

 @return "Borrowed slice invalid after arena growth"
*>
fn ParamDef[] Program.param_slice(&self, sz start, sz count)
{
	if (count == 0) return {};
	return self.params.array_view()[start : count];
}

<*
 Borrow a slice of `StmtId` entries from `self.block_stmts`.

 @param [&inout] self : "Program arena"
 @param start : "Starting offset in `block_stmts`"
 @param count : "Number of statements"
 @require start >= 0 && count >= 0 && start + count <= self.block_stmts.len() : "Block stmt slice out of range"

 @return "Borrowed slice invalid after arena growth"
*>
fn StmtId[] Program.block_stmt_slice(&self, sz start, sz count)
{
	if (count == 0) return {};
	return self.block_stmts.array_view()[start : count];
}

<*
 Borrow a slice of destructuring identifier names from `self.ident_names`.

 @param [&inout] self : "Program arena"
 @param start : "Starting offset in `ident_names`"
 @param count : "Number of names"
 @require start >= 0 && count >= 0 && start + count <= self.ident_names.len() : "Ident name slice out of range"

 @return "Borrowed slice invalid after arena growth"
*>
fn String[] Program.ident_name_slice(&self, sz start, sz count)
{
	if (count == 0) return {};
	return self.ident_names.array_view()[start : count];
}

<*
 Borrow a slice of `MatchArm` entries from `self.match_arms`.

 @param [&inout] self : "Program arena"
 @param start : "Starting offset in `match_arms`"
 @param count : "Number of match arms"
 @require start >= 0 && count >= 0 && start + count <= self.match_arms.len() : "Match arm slice out of range"

 @return "Borrowed slice invalid after arena growth"
*>
fn MatchArm[] Program.match_arm_slice(&self, sz start, sz count)
{
	if (count == 0) return {};
	return self.match_arms.array_view()[start : count];
}
