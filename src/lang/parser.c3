<*
 Recursive-descent parser for the `.kiln` modeling language.

 Parses tokenized source directly into an arena-indexed `Program`. Supports
 multi-line `|`, `?`, `:`, and `+` continuations, newline-insensitive `(...)` / `[...]` groups,
 block-scoped `{ ... }` expressions, `{ key: value }` record literals,
 keyword arguments, tuples, and list comprehensions with optional `if` filters.
*>
module kiln::lang;

import std::collections::list;

<* Returned when source text violates `.kiln` grammar rules. *>
excuse PARSE_ERROR;

<* Guard against stack overflow on pathologically nested expressions. *>
// Keep conservative so debug (-O0) recursive-descent parsing stays well inside Windows' 1 MB default stack.
const int MAX_PARSE_DEPTH = 64;

struct CompClause @local
{
	Token tok;
	String var_name;
	ExprId iter;
	ExprId filter;
}

struct Parser @local
{
	Program* prog;
	Token[] tokens;
	sz pos;
	int nest_depth;
	int depth;
	DString* err_out;
}

fn Token Parser.current(&self) => self.tokens[self.pos];

fn Token Parser.peek_at(&self, sz offset)
{
	if (self.nest_depth <= 0)
	{
		sz idx = self.pos + offset;
		if (idx >= self.tokens.len) return self.tokens[self.tokens.len - 1];
		return self.tokens[idx];
	}

	sz idx = self.pos;
	sz last = self.tokens.len - 1;
	while (idx < last && self.tokens[idx].kind == NEWLINE) idx++;
	for (sz step = 0; step < offset && idx < last; step++)
	{
		idx++;
		while (idx < last && self.tokens[idx].kind == NEWLINE) idx++;
	}
	return self.tokens[idx];
}

fn void Parser.skip_newlines(&self)
{
	while (self.tokens[self.pos].kind == NEWLINE) self.pos++;
}

fn Token Parser.advance(&self)
{
	Token tok = self.tokens[self.pos];
	if (tok.kind != EOF) self.pos++;
	if (self.nest_depth > 0) self.skip_newlines();
	return tok;
}

fn void Parser.enter_group(&self)
{
	self.nest_depth++;
	self.advance();
}

fn Token? Parser.leave_group(&self, TokenKind closing, String msg)
{
	if (self.current().kind != closing)
	{
		self.fail_expected(self.current(), msg);
		return PARSE_ERROR~;
	}
	// Decrement before advancing so a newline immediately after `)` or `]` terminates the statement.
	self.nest_depth--;
	return self.advance();
}

fn void Parser.fail_at(&self, Token tok, String msg)
{
	if (self.err_out == null) return;
	self.err_out.clear();
	self.err_out.appendf("%d:%d: %s", tok.line, tok.col, msg);
}

fn void Parser.fail_expected(&self, Token got, String expected)
{
	if (self.err_out == null) return;
	self.err_out.clear();
	self.err_out.appendf("%d:%d: %s, got %s", got.line, got.col, expected, got.kind.label);
}

fn Token? Parser.expect(&self, TokenKind kind, String msg)
{
	if (self.current().kind == kind) return self.advance();
	self.fail_expected(self.current(), msg);
	return PARSE_ERROR~;
}

fn String Parser.decode_string_token(&self, Token tok)
{
	if (tok.has_escapes)
	{
		return self.prog.add_owned_string(unescape_string(tok.lexeme, self.prog.allocator));
	}
	return tok.lexeme[1 : tok.lexeme.len - 2];
}

fn ExprId Parser.add_binary(&self, Token op, BinaryOp bop, ExprId left, ExprId right) => self.prog.add_expr({
	.kind = BINARY,
	.line = op.line,
	.col = op.col,
	.binary = { .op = bop, .left = left, .right = right },
});

fn void? Parser.parse_all(&self)
{
	while (true)
	{
		while (self.current().kind == NEWLINE || self.current().kind == SEMICOLON)
		{
			self.advance();
		}
		if (self.current().kind == EOF) break;

		StmtId stmt_id = self.parse_stmt()!;
		self.prog.top_stmts.push(stmt_id);

		TokenKind next = self.current().kind;
		if (next == NEWLINE || next == SEMICOLON)
		{
			self.advance();
		}
		else if (next != EOF)
		{
			self.fail_expected(self.current(), "Expected newline or ';' after statement");
			return PARSE_ERROR~;
		}
	}
}

fn StmtId? Parser.parse_assign_or_expr_stmt(&self)
{
	Token tok = self.current();
	if (tok.kind == IDENT && self.peek_at(1).kind == EQ)
	{
		self.advance(); // ident
		self.advance(); // '='
		self.skip_newlines();
		ExprId val = self.parse_expr()!;
		return self.prog.add_stmt({
			.kind = ASSIGN,
			.line = tok.line,
			.col = tok.col,
			.assign = { .name = tok.lexeme, .value = val },
		});
	}

	ExprId val = self.parse_expr()!;
	return self.prog.add_stmt({
		.kind = EXPR,
		.line = tok.line,
		.col = tok.col,
		.expr = { .value = val },
	});
}

fn ExprId? Parser.parse_rhs_or_block(&self, String eq_msg, bool allow_no_result = false)
{
	if (self.current().kind == LBRACE) return self.parse_pipe_tail(self.parse_block_expr(allow_no_result)!);
	self.expect(EQ, eq_msg)!;
	self.skip_newlines();
	return self.parse_expr();
}

fn bool Parser.is_anim_decl(&self)
{
	return self.current().kind == IDENT
		&& self.current().lexeme == "anim"
		&& self.peek_at(1).kind == IDENT
		&& (self.peek_at(2).kind == EQ || self.peek_at(2).kind == LBRACE);
}

fn StmtId? Parser.parse_stmt(&self)
{
	Token tok = self.current();
	if (tok.kind == KW_DEF) return self.parse_def_stmt();
	if (tok.kind == KW_IMPORT) return self.parse_import_stmt();
	if (tok.kind == KW_MATERIAL && self.peek_at(1).kind != LPAREN) return self.parse_material_stmt();
	if (self.is_anim_decl()) return self.parse_anim_stmt();
	return self.parse_assign_or_expr_stmt();
}

fn StmtId? Parser.parse_import_stmt(&self)
{
	Token kw = self.advance();
	Token path_tok = self.expect(STRING, "Expected string path after 'import'")!;
	return self.prog.add_stmt({
		.kind = IMPORT,
		.line = kw.line,
		.col = kw.col,
		.import_stmt = { .path = self.decode_string_token(path_tok) },
	});
}

fn StmtId? Parser.parse_material_stmt(&self)
{
	Token kw = self.advance();
	Token name = self.expect(IDENT, "Expected material name after 'material'")!;
	ExprId val = self.parse_rhs_or_block("Expected '=' or '{' after material name")!;
	return self.prog.add_stmt({
		.kind = MATERIAL,
		.line = kw.line,
		.col = kw.col,
		.material = { .name = name.lexeme, .value = val },
	});
}

fn StmtId? Parser.parse_anim_stmt(&self)
{
	Token kw = self.advance();
	Token name = self.expect(IDENT, "Expected animation name after 'anim'")!;
	ExprId val = self.parse_rhs_or_block("Expected '=' or '{' after animation name", allow_no_result: true)!;
	return self.prog.add_stmt({
		.kind = ANIM,
		.line = kw.line,
		.col = kw.col,
		.anim = { .name = name.lexeme, .value = val },
	});
}

fn StmtId? Parser.parse_def_stmt(&self)
{
	Token kw = self.advance();
	Token name = self.expect(IDENT, "Expected function name after 'def'")!;
	if (self.current().kind != LPAREN)
	{
		self.fail_expected(self.current(), "Expected '(' after function name");
		return PARSE_ERROR~;
	}
	self.enter_group();

	List {ParamDef} tmp_params;
	tmp_params.init(self.prog.allocator);
	defer tmp_params.free();

	bool seen_default = false;
	while (self.current().kind != RPAREN)
	{
		Token p_tok = self.expect(IDENT, "Expected parameter name")!;
		ExprId def_val = NO_EXPR;
		if (self.current().kind == EQ)
		{
			self.advance();
			def_val = self.parse_expr()!;
			seen_default = true;
		}
		else if (seen_default)
		{
			self.fail_at(p_tok, "Required parameter cannot follow parameter with default value");
			return PARSE_ERROR~;
		}

		tmp_params.push({
			.name = p_tok.lexeme,
			.default_value = def_val,
		});

		if (self.current().kind == COMMA)
		{
			self.advance();
		}
		else
		{
			break;
		}
	}

	self.leave_group(RPAREN, "Expected ')' after parameter list")!;
	ExprId body = self.parse_rhs_or_block("Expected '=' or '{' after parameter list")!;

	sz param_start = self.prog.params.len();
	self.prog.params.push_all(tmp_params.array_view());
	return self.prog.add_stmt({
		.kind = DEF,
		.line = kw.line,
		.col = kw.col,
		.fn_def = {
			.name = name.lexeme,
			.param_start = param_start,
			.param_count = tmp_params.len(),
			.body = body,
		},
	});
}

fn ExprId? Parser.parse_expr(&self)
{
	if (self.depth >= MAX_PARSE_DEPTH)
	{
		self.fail_at(self.current(), "Maximum expression nesting depth exceeded");
		return PARSE_ERROR~;
	}
	self.depth++;
	defer self.depth--;
	return self.parse_ternary();
}

fn bool Parser.consume_continued(&self, TokenKind kind, Token* tok_out)
{
	// Skip newlines/comment-only lines only when the continuation token actually follows,
	// preserving statement boundaries (and unary `-` on a new line) otherwise.
	sz next_idx = self.pos;
	while (self.tokens[next_idx].kind == NEWLINE) next_idx++;
	if (self.tokens[next_idx].kind != kind) return false;

	*tok_out = self.tokens[next_idx];
	self.pos = next_idx + 1;
	self.skip_newlines();
	return true;
}

fn ExprId? Parser.parse_ternary(&self)
{
	ExprId cond = self.parse_pipe()!;
	Token q;
	if (!self.consume_continued(QUESTION, &q)) return cond;

	ExprId then_expr = self.parse_expr()!;
	Token colon;
	if (!self.consume_continued(COLON, &colon))
	{
		self.fail_expected(self.current(), "Expected ':' in ternary expression");
		return PARSE_ERROR~;
	}
	ExprId else_expr = self.parse_expr()!;
	return self.prog.add_expr({
		.kind = TERNARY,
		.line = q.line,
		.col = q.col,
		.ternary = { .cond = cond, .then_expr = then_expr, .else_expr = else_expr },
	});
}

fn ExprId? Parser.parse_pipe_tail(&self, ExprId left)
{
	Token pipe_tok;
	while (self.consume_continued(PIPE, &pipe_tok))
	{
		ExprId right = self.parse_or()!;
		left = self.prog.add_expr({
			.kind = PIPE,
			.line = pipe_tok.line,
			.col = pipe_tok.col,
			.pipe = { .left = left, .right = right },
		});
	}
	return left;
}

fn ExprId? Parser.parse_pipe(&self)
{
	ExprId left = self.parse_or()!;
	return self.parse_pipe_tail(left);
}

fn ExprId? Parser.parse_or(&self)
{
	ExprId left = self.parse_and()!;
	while (self.current().kind == PIPE_PIPE || self.current().kind == KW_OR)
	{
		Token op = self.advance();
		ExprId right = self.parse_and()!;
		left = self.add_binary(op, OR, left, right);
	}
	return left;
}

fn ExprId? Parser.parse_and(&self)
{
	ExprId left = self.parse_equality()!;
	while (self.current().kind == AMP_AMP || self.current().kind == KW_AND)
	{
		Token op = self.advance();
		ExprId right = self.parse_equality()!;
		left = self.add_binary(op, AND, left, right);
	}
	return left;
}

fn ExprId? Parser.parse_equality(&self)
{
	ExprId left = self.parse_comparison()!;
	while (self.current().kind == EQ_EQ || self.current().kind == BANG_EQ)
	{
		Token op = self.advance();
		ExprId right = self.parse_comparison()!;
		left = self.add_binary(op, op.kind == EQ_EQ ? EQ : NE, left, right);
	}
	return left;
}

fn ExprId? Parser.parse_comparison(&self)
{
	ExprId left = self.parse_additive()!;
	while (true)
	{
		BinaryOp bop;
		switch (self.current().kind)
		{
			case LT:    bop = LT;
			case LT_EQ: bop = LE;
			case GT:    bop = GT;
			case GT_EQ: bop = GE;
			default:    return left;
		}
		Token op = self.advance();
		ExprId right = self.parse_additive()!;
		left = self.add_binary(op, bop, left, right);
	}
}

fn ExprId? Parser.parse_additive(&self)
{
	ExprId left = self.parse_bit_and()!;
	while (true)
	{
		Token op;
		BinaryOp bop;
		if (self.current().kind == MINUS)
		{
			// Never look past newlines for `-`: a leading `-` on the next line is unary negation.
			op = self.advance();
			bop = SUB;
		}
		else if (self.consume_continued(PLUS, &op))
		{
			bop = ADD;
		}
		else
		{
			break;
		}
		ExprId right = self.parse_bit_and()!;
		left = self.add_binary(op, bop, left, right);
	}
	return left;
}

fn ExprId? Parser.parse_bit_and(&self)
{
	ExprId left = self.parse_multiplicative()!;
	while (self.current().kind == AMP)
	{
		Token op = self.advance();
		ExprId right = self.parse_multiplicative()!;
		left = self.add_binary(op, BIT_AND, left, right);
	}
	return left;
}

fn ExprId? Parser.parse_multiplicative(&self)
{
	ExprId left = self.parse_unary()!;
	while (true)
	{
		BinaryOp bop;
		switch (self.current().kind)
		{
			case STAR:    bop = MUL;
			case SLASH:   bop = DIV;
			case PERCENT: bop = MOD;
			default:      return left;
		}
		Token op = self.advance();
		ExprId right = self.parse_unary()!;
		left = self.add_binary(op, bop, left, right);
	}
}

fn ExprId? Parser.parse_unary(&self)
{
	TokenKind first_kind = self.current().kind;
	if (first_kind != MINUS && first_kind != BANG && first_kind != KW_NOT)
	{
		return self.parse_postfix();
	}

	// Parse prefix chains iteratively so pathological `-----...1` cannot overflow the call stack.
	List {Token} ops;
	ops.init(self.prog.allocator);
	defer ops.free();

	while (true)
	{
		Token tok = self.current();
		if (tok.kind != MINUS && tok.kind != BANG && tok.kind != KW_NOT) break;
		if (self.depth + (int)ops.len() >= MAX_PARSE_DEPTH)
		{
			self.fail_at(tok, "Maximum expression nesting depth exceeded");
			return PARSE_ERROR~;
		}
		ops.push(self.advance());
	}

	int added = (int)ops.len();
	self.depth += added;
	defer self.depth -= added;

	ExprId operand = self.parse_postfix()!;
	foreach_r (tok : ops)
	{
		operand = self.prog.add_expr({
			.kind = UNARY,
			.line = tok.line,
			.col = tok.col,
			.unary = { .op = tok.kind == MINUS ? NEG : NOT, .operand = operand },
		});
	}
	return operand;
}

fn ExprId? Parser.parse_postfix(&self)
{
	ExprId target = self.parse_primary()!;
	while (true)
	{
		Token tok = self.current();
		if (tok.kind == LBRACKET)
		{
			self.enter_group();
			ExprId idx = self.parse_expr()!;
			self.leave_group(RBRACKET, "Expected ']' after index expression")!;
			target = self.prog.add_expr({
				.kind = INDEX,
				.line = tok.line,
				.col = tok.col,
				.index_op = { .target = target, .index = idx },
			});
			continue;
		}
		if (tok.kind == DOT)
		{
			self.advance();
			Token field = self.current();
			if (field.kind != IDENT && field.kind != KW_MATERIAL)
			{
				self.fail_expected(field, "Expected field name after '.'");
				return PARSE_ERROR~;
			}
			self.advance();
			target = self.prog.add_expr({
				.kind = FIELD,
				.line = tok.line,
				.col = tok.col,
				.field_op = { .target = target, .field = field.lexeme },
			});
			continue;
		}
		if (tok.kind == LPAREN)
		{
			self.fail_at(tok, "Only named functions can be called (use '|' to pipe operations)");
			return PARSE_ERROR~;
		}
		break;
	}
	return target;
}

fn ExprId? Parser.parse_call(&self, Token callee)
{
	self.enter_group(); // consumes '('

	// Buffer arguments locally so nested calls do not interleave into `prog.call_args`.
	List {CallArg} tmp_args;
	tmp_args.init(self.prog.allocator);
	defer tmp_args.free();

	bool seen_kwarg = false;
	while (self.current().kind != RPAREN)
	{
		Token arg_tok = self.current();
		String kw_name = "";
		if ((arg_tok.kind == IDENT || arg_tok.kind == KW_MATERIAL) && self.peek_at(1).kind == EQ)
		{
			kw_name = arg_tok.lexeme;
			self.advance(); // name
			self.advance(); // '='
			seen_kwarg = true;
		}
		else if (seen_kwarg)
		{
			self.fail_at(arg_tok, "Positional argument cannot follow keyword argument");
			return PARSE_ERROR~;
		}

		ExprId val = self.parse_expr()!;
		tmp_args.push({
			.name = kw_name,
			.value = val,
			.line = arg_tok.line,
			.col = arg_tok.col,
		});

		if (self.current().kind == COMMA)
		{
			self.advance();
		}
		else
		{
			break;
		}
	}

	self.leave_group(RPAREN, "Expected ')' after call arguments")!;

	sz arg_start = self.prog.call_args.len();
	self.prog.call_args.push_all(tmp_args.array_view());
	return self.prog.add_expr({
		.kind = CALL,
		.line = callee.line,
		.col = callee.col,
		.call = {
			.callee = callee.lexeme,
			.arg_start = arg_start,
			.arg_count = tmp_args.len(),
		},
	});
}

fn ExprId? Parser.finish_elem_list(&self, Token open, ExprId first, ExprKind kind, TokenKind closing, String close_msg)
{
	// Buffer elements locally so nested tuples/lists do not interleave into `prog.expr_args`.
	List {ExprId} tmp_elems;
	tmp_elems.init(self.prog.allocator);
	defer tmp_elems.free();
	tmp_elems.push(first);

	while (self.current().kind == COMMA)
	{
		self.advance();
		if (self.current().kind == closing) break;
		tmp_elems.push(self.parse_expr()!);
	}

	self.leave_group(closing, close_msg)!;

	sz elem_start = self.prog.expr_args.len();
	self.prog.expr_args.push_all(tmp_elems.array_view());
	return self.prog.add_expr({
		.kind = kind,
		.line = open.line,
		.col = open.col,
		.elems = { .elem_start = elem_start, .elem_count = tmp_elems.len() },
	});
}

fn ExprId? Parser.parse_paren_or_tuple(&self)
{
	Token open = self.current();
	self.enter_group(); // consumes '('

	if (self.current().kind == RPAREN)
	{
		self.leave_group(RPAREN, "Expected ')' for empty tuple")!;
		return self.prog.add_expr({
			.kind = TUPLE,
			.line = open.line,
			.col = open.col,
			.elems = { .elem_start = self.prog.expr_args.len(), .elem_count = 0 },
		});
	}

	ExprId first = self.parse_expr()!;
	if (self.current().kind != COMMA)
	{
		self.leave_group(RPAREN, "Expected ')' after parenthesized expression")!;
		return first;
	}

	return self.finish_elem_list(open, first, TUPLE, RPAREN, "Expected ')' after tuple elements");
}

fn ExprId? Parser.parse_list_or_comp(&self)
{
	Token open = self.current();
	self.enter_group(); // consumes '['

	if (self.current().kind == RBRACKET)
	{
		self.leave_group(RBRACKET, "Expected ']' for empty list")!;
		return self.prog.add_expr({
			.kind = LIST,
			.line = open.line,
			.col = open.col,
			.elems = { .elem_start = self.prog.expr_args.len(), .elem_count = 0 },
		});
	}

	ExprId first = self.parse_expr()!;
	if (self.current().kind == KW_FOR) return self.parse_list_comp(open, first);
	return self.finish_elem_list(open, first, LIST, RBRACKET, "Expected ']' after list elements");
}

fn ExprId? Parser.parse_list_comp(&self, Token open, ExprId body)
{
	List {CompClause} clauses;
	clauses.init(self.prog.allocator);
	defer clauses.free();

	while (self.current().kind == KW_FOR)
	{
		if (clauses.len() >= MAX_PARSE_DEPTH)
		{
			self.fail_at(self.current(), "Maximum comprehension clause depth exceeded");
			return PARSE_ERROR~;
		}

		Token for_tok = self.advance();
		Token var_tok = self.expect(IDENT, "Expected loop variable after 'for'")!;
		self.expect(KW_IN, "Expected 'in' after comprehension variable")!;
		ExprId iter = self.parse_expr()!;

		ExprId filter = NO_EXPR;
		while (self.current().kind == KW_IF)
		{
			Token if_tok = self.advance();
			ExprId cond = self.parse_expr()!;
			filter = filter == NO_EXPR ? cond : self.add_binary(if_tok, AND, filter, cond);
		}

		clauses.push({
			.tok = for_tok,
			.var_name = var_tok.lexeme,
			.iter = iter,
			.filter = filter,
		});
	}

	self.leave_group(RBRACKET, "Expected ']' after list comprehension")!;

	// Emit innermost-to-outermost so each clause stores the next clause's ExprId.
	ExprId next_id = NO_EXPR;
	foreach_r (i, c : clauses)
	{
		bool is_outer = (i == 0);
		next_id = self.prog.add_expr({
			.kind = LIST_COMP,
			.line = is_outer ? open.line : c.tok.line,
			.col = is_outer ? open.col : c.tok.col,
			.list_comp = {
				.var_name = c.var_name,
				.body = is_outer ? body : NO_EXPR,
				.iter = c.iter,
				.filter = c.filter,
				.next = next_id,
			},
		});
	}
	return next_id;
}

fn StmtId? Parser.parse_block_stmt(&self)
{
	Token tok = self.current();

	if (tok.kind == KW_DEF)
	{
		self.fail_at(tok, "Nested 'def' statements are not allowed inside a block");
		return PARSE_ERROR~;
	}
	if (tok.kind == KW_IMPORT)
	{
		self.fail_at(tok, "Nested 'import' statements are not allowed inside a block");
		return PARSE_ERROR~;
	}
	if (tok.kind == KW_MATERIAL && self.peek_at(1).kind != LPAREN)
	{
		self.fail_at(tok, "Nested 'material' statements are not allowed inside a block");
		return PARSE_ERROR~;
	}
	if (self.is_anim_decl())
	{
		self.fail_at(tok, "Nested 'anim' statements are not allowed inside a block");
		return PARSE_ERROR~;
	}
	return self.parse_assign_or_expr_stmt();
}

fn ExprId? Parser.parse_block_expr(&self, bool allow_no_result = false)
{
	Token open = self.current();

	// Reset nesting depth so newlines separate statements even inside `mat({ ... })`.
	int saved_nest = self.nest_depth;
	self.nest_depth = 0;
	defer self.nest_depth = saved_nest;

	self.advance(); // consumes '{'

	// Buffer statements locally so nested blocks do not interleave into `prog.block_stmts`.
	List {StmtId} tmp_stmts;
	tmp_stmts.init(self.prog.allocator);
	defer tmp_stmts.free();

	while (true)
	{
		while (self.current().kind == NEWLINE || self.current().kind == SEMICOLON)
		{
			self.advance();
		}
		if (self.current().kind == RBRACE) break;
		if (self.current().kind == EOF)
		{
			self.fail_at(open, "Unclosed '{' block");
			return PARSE_ERROR~;
		}

		StmtId stmt_id = self.parse_block_stmt()!;
		tmp_stmts.push(stmt_id);

		TokenKind next = self.current().kind;
		if (next == NEWLINE || next == SEMICOLON)
		{
			self.advance();
		}
		else if (next == EOF)
		{
			self.fail_at(open, "Unclosed '{' block");
			return PARSE_ERROR~;
		}
		else if (next != RBRACE)
		{
			self.fail_expected(self.current(), "Expected newline, ';', or '}' after statement");
			return PARSE_ERROR~;
		}
	}

	// Restore outer nesting depth before advancing past '}' so `mat({ ... }\n)` skips trailing newlines.
	self.nest_depth = saved_nest;
	self.advance(); // consumes '}'

	if (tmp_stmts.len() == 0)
	{
		self.fail_at(open, "Block cannot be empty");
		return PARSE_ERROR~;
	}

	StmtId last_id = tmp_stmts[tmp_stmts.len() - 1];
	Stmt* last_stmt = self.prog.stmt(last_id);
	ExprId result_expr = NO_EXPR;
	sz stmt_count = tmp_stmts.len() - 1;
	if (last_stmt.kind == EXPR)
	{
		result_expr = last_stmt.expr.value;
	}
	else if (last_stmt.kind == ASSIGN && last_stmt.assign.name == "out")
	{
		result_expr = last_stmt.assign.value;
	}
	else if (allow_no_result && last_stmt.kind == ASSIGN)
	{
		result_expr = NO_EXPR;
		stmt_count = tmp_stmts.len();
	}
	else
	{
		self.fail_at({ .line = last_stmt.line, .col = last_stmt.col },
			"Block must end with a result expression (or 'out = ...')");
		return PARSE_ERROR~;
	}

	sz stmt_start = self.prog.block_stmts.len();
	if (stmt_count > 0)
	{
		self.prog.block_stmts.push_all(tmp_stmts.array_view()[0 : stmt_count]);
	}

	return self.prog.add_expr({
		.kind = BLOCK,
		.line = open.line,
		.col = open.col,
		.block = {
			.stmt_start = stmt_start,
			.stmt_count = stmt_count,
			.result = result_expr,
		},
	});
}

fn bool Parser.is_record_literal(&self)
{
	// Skip newlines manually because `peek_at` only skips them when `nest_depth > 0`.
	sz offset = 1;
	while (self.peek_at(offset).kind == NEWLINE) offset++;

	Token first = self.peek_at(offset);
	if (first.kind == RBRACE) return true;
	if (first.kind != IDENT && first.kind != KW_MATERIAL && first.kind != STRING) return false;

	offset++;
	while (self.peek_at(offset).kind == NEWLINE) offset++;
	return self.peek_at(offset).kind == COLON;
}

fn ExprId? Parser.parse_record_expr(&self)
{
	Token open = self.current();
	self.enter_group(); // consumes '{'

	// Buffer fields locally so nested records/calls do not interleave into `prog.call_args`.
	List {CallArg} tmp_fields;
	tmp_fields.init(self.prog.allocator);
	defer tmp_fields.free();

	while (self.current().kind != RBRACE)
	{
		Token key_tok = self.current();
		String key;
		if (key_tok.kind == IDENT || key_tok.kind == KW_MATERIAL)
		{
			key = key_tok.lexeme;
			self.advance();
		}
		else if (key_tok.kind == STRING)
		{
			key = self.decode_string_token(key_tok);
			self.advance();
			if (key.len == 0)
			{
				self.fail_at(key_tok, "Record key cannot be empty");
				return PARSE_ERROR~;
			}
		}
		else
		{
			self.fail_expected(key_tok, "Expected record field name or string key");
			return PARSE_ERROR~;
		}

		foreach (existing : tmp_fields)
		{
			if (existing.name == key)
			{
				if (self.err_out != null)
				{
					self.err_out.clear();
					self.err_out.appendf("%d:%d: Duplicate record key '%s'", key_tok.line, key_tok.col, key);
				}
				return PARSE_ERROR~;
			}
		}

		self.expect(COLON, "Expected ':' after record key")!;
		ExprId val = self.parse_expr()!;
		tmp_fields.push({
			.name = key,
			.value = val,
			.line = key_tok.line,
			.col = key_tok.col,
		});

		if (self.current().kind == COMMA)
		{
			self.advance();
		}
		else
		{
			break;
		}
	}

	self.leave_group(RBRACE, "Expected '}' after record fields")!;

	sz field_start = self.prog.call_args.len();
	if (tmp_fields.len() > 0) self.prog.call_args.push_all(tmp_fields.array_view());
	return self.prog.add_expr({
		.kind = RECORD,
		.line = open.line,
		.col = open.col,
		.record = {
			.field_start = field_start,
			.field_count = tmp_fields.len(),
		},
	});
}

fn ExprId? Parser.parse_primary(&self)
{
	Token tok = self.current();
	switch (tok.kind)
	{
		case NUMBER:
			self.advance();
			return self.prog.add_expr({
				.kind = NUMBER,
				.line = tok.line,
				.col = tok.col,
				.num = tok.num,
			});
		case KW_TRUE:
			self.advance();
			return self.prog.add_expr({
				.kind = BOOL,
				.line = tok.line,
				.col = tok.col,
				.flag = true,
			});
		case KW_FALSE:
			self.advance();
			return self.prog.add_expr({
				.kind = BOOL,
				.line = tok.line,
				.col = tok.col,
				.flag = false,
			});
		case STRING:
			self.advance();
			return self.prog.add_expr({
				.kind = STRING,
				.line = tok.line,
				.col = tok.col,
				.text = self.decode_string_token(tok),
			});
		case IDENT:
			self.advance();
			if (self.current().kind == LPAREN) return self.parse_call(tok);
			return self.prog.add_expr({
				.kind = IDENT,
				.line = tok.line,
				.col = tok.col,
				.name = tok.lexeme,
			});
		case KW_MATERIAL:
			if (self.peek_at(1).kind == LPAREN)
			{
				self.advance();
				return self.parse_call(tok);
			}
			self.fail_expected(tok, "Expected expression");
			return PARSE_ERROR~;
		case LPAREN:
			return self.parse_paren_or_tuple();
		case LBRACKET:
			return self.parse_list_or_comp();
		case LBRACE:
			if (self.is_record_literal()) return self.parse_record_expr();
			return self.parse_block_expr();
		default:
			self.fail_expected(tok, "Expected expression");
			return PARSE_ERROR~;
	}
}

<*
 Lex and parse `.kiln` source text into an owned arena `Program`.

 @param [in] source : "`.kiln` source code"
 @param [&inout] allocator : "Allocator for the returned `Program`"
 @param [inout] err_out : "Optional buffer receiving `line:col: message` on failure"

 @return "Parsed `Program`. Caller releases with `Program.free()`"
 @return? LEX_ERROR, PARSE_ERROR
*>
fn Program? parse_program(String source, Allocator allocator = mem, DString* err_out = null)
{
	if (err_out != null) err_out.clear();

	Program prog;
	prog.init(allocator, source);
	defer catch prog.free();

	// Tokenize `prog.source` (the owned copy) so AST slices stay valid if caller frees `source`.
	List {Token} tokens = tokenize(prog.source, allocator, err_out)!;
	defer tokens.free();

	Parser parser = {
		.prog = &prog,
		.tokens = tokens.array_view(),
		.err_out = err_out,
	};
	parser.parse_all()!;
	return prog;
}
