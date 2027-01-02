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
	sz var_start;
	sz var_count;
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
	bool no_trailing_block;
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

fn bool token_is_ident_name(TokenKind kind) @local @inline =>
	kind == IDENT || kind == KW_MATERIAL;

fn Token? Parser.expect(&self, TokenKind kind, String msg)
{
	if (self.current().kind == kind) return self.advance();
	self.fail_expected(self.current(), msg);
	return PARSE_ERROR~;
}

fn Token? Parser.expect_ident_name(&self, String msg)
{
	if (token_is_ident_name(self.current().kind)) return self.advance();
	self.fail_expected(self.current(), msg);
	return PARSE_ERROR~;
}

fn bool Parser.is_material_decl(&self)
{
	return self.current().kind == KW_MATERIAL && self.peek_at(1).kind == IDENT;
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

fn bool Parser.is_unpack_assign(&self)
{
	sz i = self.pos;
	sz last = self.tokens.len - 1;
	Token first = self.tokens[i];

	if (first.kind == LPAREN)
	{
		i++;
		while (i < last && self.tokens[i].kind == NEWLINE) i++;
		sz count = 0;
		while (i < last && token_is_ident_name(self.tokens[i].kind))
		{
			count++;
			i++;
			while (i < last && self.tokens[i].kind == NEWLINE) i++;
			if (self.tokens[i].kind != COMMA) break;
			i++;
			while (i < last && self.tokens[i].kind == NEWLINE) i++;
			if (self.tokens[i].kind == RPAREN) break;
		}
		if (count < 2 || i >= last || self.tokens[i].kind != RPAREN) return false;
		i++;
		if (self.nest_depth > 0)
		{
			while (i < last && self.tokens[i].kind == NEWLINE) i++;
		}
		return i <= last && self.tokens[i].kind == EQ;
	}

	if (!token_is_ident_name(first.kind)) return false;
	sz count = 0;
	while (i < last && token_is_ident_name(self.tokens[i].kind))
	{
		count++;
		i++;
		if (self.tokens[i].kind != COMMA) break;
		i++;
	}
	return count >= 2 && i <= last && self.tokens[i].kind == EQ;
}

fn void? Parser.check_unique_unpack_names(&self, String[] names, Token tok)
{
	for (sz i = 0; i < names.len; i++)
	{
		if (names[i] == "_") continue;
		for (sz j = i + 1; j < names.len; j++)
		{
			if (names[i] == names[j])
			{
				if (self.err_out != null)
				{
					self.err_out.clear();
					self.err_out.appendf("%d:%d: Duplicate destructuring target '%s'", tok.line, tok.col, names[i]);
				}
				return PARSE_ERROR~;
			}
		}
	}
}

fn StmtId? Parser.parse_unpack_assign_stmt(&self)
{
	Token start_tok = self.current();
	bool has_paren = (start_tok.kind == LPAREN);
	if (has_paren) self.enter_group();

	List {String} names;
	names.init(self.prog.allocator);
	defer names.free();

	while (true)
	{
		Token name_tok = self.expect_ident_name("Expected identifier in destructuring assignment")!;
		names.push(name_tok.lexeme);
		if (self.current().kind != COMMA) break;
		self.advance();
		if (has_paren && self.current().kind == RPAREN) break;
	}

	if (has_paren) self.leave_group(RPAREN, "Expected ')' in destructuring assignment")!;
	self.check_unique_unpack_names(names.array_view(), start_tok)!;
	self.expect(EQ, "Expected '=' after destructuring target")!;
	self.skip_newlines();
	ExprId val = self.parse_expr()!;

	sz name_start = self.prog.ident_names.len();
	self.prog.ident_names.push_all(names.array_view());
	return self.prog.add_stmt({
		.kind = UNPACK_ASSIGN,
		.line = start_tok.line,
		.col = start_tok.col,
		.unpack_assign = {
			.name_start = name_start,
			.name_count = names.len(),
			.value = val,
		},
	});
}

fn StmtId? Parser.parse_assign_or_expr_stmt(&self)
{
	Token tok = self.current();
	if (token_is_ident_name(tok.kind) && self.peek_at(1).kind == EQ)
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
	if (self.is_unpack_assign()) return self.parse_unpack_assign_stmt();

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
	if (self.is_material_decl()) return self.parse_material_stmt();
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
		Token p_tok = self.expect_ident_name("Expected parameter name")!;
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
	return self.parse_lambda();
}

fn bool Parser.is_paren_lambda_head(&self)
{
	if (self.current().kind != LPAREN) return false;
	sz i = self.pos + 1;
	sz last = self.tokens.len - 1;
	while (i < last && self.tokens[i].kind == NEWLINE) i++;

	if (i <= last && self.tokens[i].kind == RPAREN)
	{
		i++;
		if (self.nest_depth > 0)
		{
			while (i < last && self.tokens[i].kind == NEWLINE) i++;
		}
		return i <= last && self.tokens[i].kind == FAT_ARROW;
	}

	while (i < last)
	{
		if (!token_is_ident_name(self.tokens[i].kind)) return false;
		i++;
		while (i < last && self.tokens[i].kind == NEWLINE) i++;
		if (i > last) return false;
		if (self.tokens[i].kind == EQ)
		{
			i++;
			int paren = 0;
			int brack = 0;
			int brace = 0;
			while (i < last)
			{
				TokenKind k = self.tokens[i].kind;
				if (k == LPAREN) { paren++; }
				else if (k == RPAREN)
				{
					if (paren == 0 && brack == 0 && brace == 0) break;
					paren--;
				}
				else if (k == LBRACKET) { brack++; }
				else if (k == RBRACKET) { if (brack == 0) return false; brack--; }
				else if (k == LBRACE) { brace++; }
				else if (k == RBRACE) { if (brace == 0) return false; brace--; }
				else if (k == COMMA && paren == 0 && brack == 0 && brace == 0) { break; }
				i++;
			}
		}
		if (i > last) return false;
		if (self.tokens[i].kind == RPAREN) break;
		if (self.tokens[i].kind != COMMA) return false;
		i++;
		while (i < last && self.tokens[i].kind == NEWLINE) i++;
		if (i <= last && self.tokens[i].kind == RPAREN) break;
	}

	if (i > last || self.tokens[i].kind != RPAREN) return false;
	i++;
	if (self.nest_depth > 0)
	{
		while (i < last && self.tokens[i].kind == NEWLINE) i++;
	}
	return i <= last && self.tokens[i].kind == FAT_ARROW;
}

fn ExprId? Parser.parse_lambda(&self)
{
	Token tok = self.current();
	if (token_is_ident_name(tok.kind) && self.peek_at(1).kind == FAT_ARROW)
	{
		self.advance(); // param
		self.advance(); // '=>'
		self.skip_newlines();
		ExprId body = self.parse_expr()!;
		sz param_start = self.prog.params.len();
		self.prog.params.push({ .name = tok.lexeme, .default_value = NO_EXPR });
		return self.prog.add_expr({
			.kind = LAMBDA,
			.line = tok.line,
			.col = tok.col,
			.lambda = {
				.param_start = param_start,
				.param_count = 1,
				.body = body,
				.is_trailing_block = false,
			},
		});
	}

	if (tok.kind == LPAREN && self.is_paren_lambda_head())
	{
		bool saved_ntb = self.no_trailing_block;
		self.no_trailing_block = false;
		defer self.no_trailing_block = saved_ntb;

		self.enter_group();
		List {ParamDef} tmp_params;
		tmp_params.init(self.prog.allocator);
		defer tmp_params.free();

		bool seen_default = false;
		while (self.current().kind != RPAREN)
		{
			Token p_tok = self.expect_ident_name("Expected lambda parameter name")!;
			foreach (existing : tmp_params)
			{
				if (existing.name == p_tok.lexeme)
				{
					if (self.err_out != null)
					{
						self.err_out.clear();
						self.err_out.appendf("%d:%d: Duplicate lambda parameter '%s'", p_tok.line, p_tok.col, p_tok.lexeme);
					}
					return PARSE_ERROR~;
				}
			}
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
			tmp_params.push({ .name = p_tok.lexeme, .default_value = def_val });
			if (self.current().kind == COMMA)
			{
				self.advance();
			}
			else
			{
				break;
			}
		}

		self.leave_group(RPAREN, "Expected ')' after lambda parameters")!;
		self.expect(FAT_ARROW, "Expected '=>' after lambda parameters")!;
		self.skip_newlines();
		self.no_trailing_block = saved_ntb;
		ExprId body = self.parse_expr()!;

		sz param_start = self.prog.params.len();
		if (tmp_params.len() > 0) self.prog.params.push_all(tmp_params.array_view());
		return self.prog.add_expr({
			.kind = LAMBDA,
			.line = tok.line,
			.col = tok.col,
			.lambda = {
				.param_start = param_start,
				.param_count = tmp_params.len(),
				.body = body,
				.is_trailing_block = false,
			},
		});
	}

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
			if (!token_is_ident_name(field.kind))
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
	bool saved_ntb = self.no_trailing_block;
	self.no_trailing_block = false;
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
		if (token_is_ident_name(arg_tok.kind) && self.peek_at(1).kind == EQ)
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
	self.no_trailing_block = saved_ntb;

	ExprId trailing = NO_EXPR;
	if (!self.no_trailing_block && self.current().kind == LBRACE)
	{
		trailing = self.parse_trailing_block_lambda()!;
	}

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
			.trailing_block = trailing,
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
	bool saved_ntb = self.no_trailing_block;
	self.no_trailing_block = false;
	defer self.no_trailing_block = saved_ntb;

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
	bool saved_ntb = self.no_trailing_block;
	self.no_trailing_block = false;
	defer self.no_trailing_block = saved_ntb;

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
		String var_name = "";
		sz var_start = 0;
		sz var_count = 0;
		bool has_paren = (self.current().kind == LPAREN);
		if (has_paren) self.enter_group();

		List {String} tmp_vars;
		tmp_vars.init(self.prog.allocator);
		defer tmp_vars.free();

		while (true)
		{
			Token var_tok = self.expect_ident_name("Expected loop variable after 'for'")!;
			tmp_vars.push(var_tok.lexeme);
			if (self.current().kind != COMMA) break;
			self.advance();
			if (has_paren && self.current().kind == RPAREN) break;
		}
		if (has_paren) self.leave_group(RPAREN, "Expected ')' after comprehension variables")!;
		if (tmp_vars.len() == 1)
		{
			var_name = tmp_vars[0];
		}
		else
		{
			self.check_unique_unpack_names(tmp_vars.array_view(), for_tok)!;
			var_start = self.prog.ident_names.len();
			var_count = tmp_vars.len();
			self.prog.ident_names.push_all(tmp_vars.array_view());
		}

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
			.var_name = var_name,
			.var_start = var_start,
			.var_count = var_count,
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
				.var_start = c.var_start,
				.var_count = c.var_count,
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
	if (self.is_material_decl())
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

fn void? Parser.parse_assemble_stmts(&self, Token open, List {StmtId}* out_stmts)
{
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
		out_stmts.push(stmt_id);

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
}

fn bool Parser.is_block_lambda_params(&self)
{
	sz i = self.pos;
	sz last = self.tokens.len - 1;
	while (i < last && self.tokens[i].kind == NEWLINE) i++;
	sz count = 0;
	while (i < last && token_is_ident_name(self.tokens[i].kind))
	{
		count++;
		i++;
		if (self.tokens[i].kind != COMMA) break;
		i++;
		while (i < last && self.tokens[i].kind == NEWLINE) i++;
	}
	return count > 0 && i <= last && self.tokens[i].kind == FAT_ARROW;
}

fn ExprId? Parser.parse_assemble_expr(&self, Token origin, bool require_mesh = true)
{
	Token open = self.current();
	if (open.kind != LBRACE)
	{
		self.fail_expected(open, "Expected '{'");
		return PARSE_ERROR~;
	}

	int saved_nest = self.nest_depth;
	bool saved_ntb = self.no_trailing_block;
	self.nest_depth = 0;
	self.no_trailing_block = false;
	defer
	{
		self.nest_depth = saved_nest;
		self.no_trailing_block = saved_ntb;
	}

	self.advance(); // consumes '{'

	List {StmtId} tmp_stmts;
	tmp_stmts.init(self.prog.allocator);
	defer tmp_stmts.free();

	self.parse_assemble_stmts(open, &tmp_stmts)!;

	self.nest_depth = saved_nest;
	self.no_trailing_block = saved_ntb;
	self.advance(); // consumes '}'

	sz stmt_start = self.prog.block_stmts.len();
	if (tmp_stmts.len() > 0) self.prog.block_stmts.push_all(tmp_stmts.array_view());
	return self.prog.add_expr({
		.kind = ASSEMBLE,
		.line = origin.line,
		.col = origin.col,
		.assemble = {
			.stmt_start = stmt_start,
			.stmt_count = tmp_stmts.len(),
			.require_mesh = require_mesh,
		},
	});
}

fn ExprId? Parser.parse_trailing_block_lambda(&self)
{
	Token open = self.current();
	int saved_nest = self.nest_depth;
	bool saved_ntb = self.no_trailing_block;
	self.nest_depth = 0;
	self.no_trailing_block = false;
	defer
	{
		self.nest_depth = saved_nest;
		self.no_trailing_block = saved_ntb;
	}

	self.advance(); // consumes '{'

	List {ParamDef} tmp_params;
	tmp_params.init(self.prog.allocator);
	defer tmp_params.free();

	if (self.is_block_lambda_params())
	{
		while (self.current().kind == NEWLINE) self.advance();
		while (true)
		{
			Token p_tok = self.expect_ident_name("Expected block parameter name")!;
			if (p_tok.lexeme != "_")
			{
				foreach (existing : tmp_params)
				{
					if (existing.name == p_tok.lexeme)
					{
						if (self.err_out != null)
						{
							self.err_out.clear();
							self.err_out.appendf("%d:%d: Duplicate block parameter '%s'", p_tok.line, p_tok.col, p_tok.lexeme);
						}
						return PARSE_ERROR~;
					}
				}
			}
			tmp_params.push({ .name = p_tok.lexeme, .default_value = NO_EXPR });
			if (self.current().kind != COMMA) break;
			self.advance();
			while (self.current().kind == NEWLINE) self.advance();
		}
		self.expect(FAT_ARROW, "Expected '=>' after block parameters")!;
	}

	List {StmtId} tmp_stmts;
	tmp_stmts.init(self.prog.allocator);
	defer tmp_stmts.free();

	self.parse_assemble_stmts(open, &tmp_stmts)!;

	self.nest_depth = saved_nest;
	self.no_trailing_block = saved_ntb;
	self.advance(); // consumes '}'

	sz stmt_start = self.prog.block_stmts.len();
	if (tmp_stmts.len() > 0) self.prog.block_stmts.push_all(tmp_stmts.array_view());
	ExprId body_id = self.prog.add_expr({
		.kind = ASSEMBLE,
		.line = open.line,
		.col = open.col,
		.assemble = {
			.stmt_start = stmt_start,
			.stmt_count = tmp_stmts.len(),
			.require_mesh = false,
		},
	});

	sz param_start = self.prog.params.len();
	if (tmp_params.len() > 0) self.prog.params.push_all(tmp_params.array_view());
	return self.prog.add_expr({
		.kind = LAMBDA,
		.line = open.line,
		.col = open.col,
		.lambda = {
			.param_start = param_start,
			.param_count = tmp_params.len(),
			.body = body_id,
			.is_trailing_block = true,
		},
	});
}

fn ExprId? Parser.parse_with_expr(&self)
{
	Token with_tok = self.advance(); // consumes 'with'
	bool saved_ntb = self.no_trailing_block;
	self.no_trailing_block = true;

	List {ExprId} stages;
	stages.init(self.prog.allocator);
	defer stages.free();

	while (true)
	{
		Token stage_tok = self.current();
		if (!token_is_ident_name(stage_tok.kind) || self.peek_at(1).kind != LPAREN)
		{
			self.no_trailing_block = saved_ntb;
			self.fail_expected(stage_tok, "Expected function call stage in 'with'");
			return PARSE_ERROR~;
		}
		self.advance();
		stages.push(self.parse_call(stage_tok)!);

		Token pipe_tok;
		if (!self.consume_continued(PIPE, &pipe_tok)) break;
	}
	self.no_trailing_block = saved_ntb;

	Token open = self.current();
	if (open.kind != LBRACE)
	{
		self.fail_expected(open, "Expected '{' after 'with' modifiers");
		return PARSE_ERROR~;
	}

	int saved_nest = self.nest_depth;
	self.nest_depth = 0;
	self.no_trailing_block = false;
	defer
	{
		self.nest_depth = saved_nest;
		self.no_trailing_block = saved_ntb;
	}
	self.advance(); // consumes '{'

	List {StmtId} tmp_stmts;
	tmp_stmts.init(self.prog.allocator);
	defer tmp_stmts.free();

	self.parse_assemble_stmts(open, &tmp_stmts)!;

	self.nest_depth = saved_nest;
	self.no_trailing_block = saved_ntb;
	self.advance(); // consumes '}'

	sz stage_start = self.prog.expr_args.len();
	self.prog.expr_args.push_all(stages.array_view());
	sz stmt_start = self.prog.block_stmts.len();
	if (tmp_stmts.len() > 0) self.prog.block_stmts.push_all(tmp_stmts.array_view());

	return self.prog.add_expr({
		.kind = WITH_BLOCK,
		.line = with_tok.line,
		.col = with_tok.col,
		.with_block = {
			.stage_start = stage_start,
			.stage_count = stages.len(),
			.stmt_start = stmt_start,
			.stmt_count = tmp_stmts.len(),
		},
	});
}

fn ExprId? Parser.parse_if_branch_body(&self)
{
	Token brace = self.current();
	if (brace.kind != LBRACE)
	{
		self.fail_expected(brace, "Expected '{' in 'if' expression");
		return PARSE_ERROR~;
	}
	if (self.is_record_literal()) return self.parse_record_expr();
	return self.parse_assemble_expr(brace, require_mesh: false);
}

fn ExprId? Parser.parse_if_expr(&self)
{
	Token if_tok = self.advance(); // consumes 'if'
	bool saved_ntb = self.no_trailing_block;
	self.no_trailing_block = true;
	ExprId cond = self.parse_expr()!;
	self.no_trailing_block = saved_ntb;

	ExprId then_expr = self.parse_if_branch_body()!;
	ExprId else_expr = NO_EXPR;
	Token else_tok;
	if (self.consume_continued(KW_ELSE, &else_tok))
	{
		if (self.current().kind == KW_IF)
		{
			else_expr = self.parse_if_expr()!;
		}
		else
		{
			else_expr = self.parse_if_branch_body()!;
		}
	}

	return self.prog.add_expr({
		.kind = TERNARY,
		.line = if_tok.line,
		.col = if_tok.col,
		.ternary = { .cond = cond, .then_expr = then_expr, .else_expr = else_expr },
	});
}

fn bool Parser.is_match_expr(&self)
{
	Token next = self.peek_at(1);
	switch (next.kind)
	{
		case IDENT:
		case KW_MATERIAL:
		case NUMBER:
		case STRING:
		case KW_TRUE:
		case KW_FALSE:
		case LBRACKET:
		case MINUS:
		case BANG:
		case KW_NOT:
			return true;
		case LPAREN:
			sz i = self.pos + 1;
			sz last = self.tokens.len - 1;
			int depth = 0;
			while (i < last)
			{
				if (self.tokens[i].kind == LPAREN) { depth++; }
				else if (self.tokens[i].kind == RPAREN)
				{
					depth--;
					if (depth == 0)
					{
						i++;
						while (i < last && self.tokens[i].kind == NEWLINE) i++;
						return i <= last && self.tokens[i].kind == LBRACE;
					}
				}
				i++;
			}
			return false;
		default:
			return false;
	}
}

fn ExprId? Parser.parse_match_expr(&self)
{
	Token match_tok = self.advance(); // consumes 'match'
	bool saved_ntb = self.no_trailing_block;
	self.no_trailing_block = true;
	ExprId subject = self.parse_expr()!;
	self.no_trailing_block = saved_ntb;

	Token open = self.current();
	if (open.kind != LBRACE)
	{
		self.fail_expected(open, "Expected '{' after 'match' subject");
		return PARSE_ERROR~;
	}

	int saved_nest = self.nest_depth;
	self.nest_depth = 0;
	self.no_trailing_block = false;
	defer
	{
		self.nest_depth = saved_nest;
		self.no_trailing_block = saved_ntb;
	}
	self.advance(); // consumes '{'

	List {MatchArm} tmp_arms;
	tmp_arms.init(self.prog.allocator);
	defer tmp_arms.free();

	List {ExprId} tmp_pats;
	tmp_pats.init(self.prog.allocator);
	defer tmp_pats.free();

	while (true)
	{
		while (self.current().kind == NEWLINE || self.current().kind == SEMICOLON || self.current().kind == COMMA)
		{
			self.advance();
		}
		if (self.current().kind == RBRACE) break;
		if (self.current().kind == EOF)
		{
			self.fail_at(open, "Unclosed '{' in 'match' expression");
			return PARSE_ERROR~;
		}

		tmp_pats.clear();
		bool any_wildcard = false;
		while (true)
		{
			Token pk = self.current();
			if (pk.kind == IDENT && pk.lexeme == "_"
				&& (self.peek_at(1).kind == FAT_ARROW || self.peek_at(1).kind == PIPE))
			{
				self.advance();
				any_wildcard = true;
				tmp_pats.push(NO_EXPR);
			}
			else
			{
				tmp_pats.push(self.parse_or()!);
			}
			if (self.current().kind != PIPE) break;
			self.advance();
			self.skip_newlines();
		}

		self.expect(FAT_ARROW, "Expected '=>' after match pattern")!;
		self.skip_newlines();

		ExprId body;
		if (self.current().kind == LBRACE && !self.is_record_literal())
		{
			body = self.parse_pipe_tail(self.parse_assemble_expr(self.current(), require_mesh: false)!)!;
		}
		else
		{
			body = self.parse_expr()!;
		}

		foreach (pat : tmp_pats)
		{
			tmp_arms.push({
				.pattern = pat,
				.body = body,
				.is_wildcard = any_wildcard && pat == NO_EXPR,
			});
		}

		TokenKind next = self.current().kind;
		if (next == NEWLINE || next == SEMICOLON || next == COMMA)
		{
			self.advance();
		}
		else if (next == EOF)
		{
			self.fail_at(open, "Unclosed '{' in 'match' expression");
			return PARSE_ERROR~;
		}
		else if (next != RBRACE)
		{
			self.fail_expected(self.current(), "Expected ',', ';', newline, or '}' after match arm");
			return PARSE_ERROR~;
		}
	}

	self.nest_depth = saved_nest;
	self.no_trailing_block = saved_ntb;
	self.advance(); // consumes '}'

	if (tmp_arms.len() == 0)
	{
		self.fail_at(open, "'match' expression must contain at least one arm");
		return PARSE_ERROR~;
	}

	sz arm_start = self.prog.match_arms.len();
	self.prog.match_arms.push_all(tmp_arms.array_view());
	return self.prog.add_expr({
		.kind = MATCH,
		.line = match_tok.line,
		.col = match_tok.col,
		.match_expr = {
			.subject = subject,
			.arm_start = arm_start,
			.arm_count = tmp_arms.len(),
		},
	});
}

fn ExprId? Parser.parse_block_expr(&self, bool allow_no_result = false)
{
	Token open = self.current();

	// Reset nesting depth so newlines separate statements even inside `mat({ ... })`.
	int saved_nest = self.nest_depth;
	bool saved_ntb = self.no_trailing_block;
	self.nest_depth = 0;
	self.no_trailing_block = false;
	defer
	{
		self.nest_depth = saved_nest;
		self.no_trailing_block = saved_ntb;
	}

	self.advance(); // consumes '{'

	// Buffer statements locally so nested blocks do not interleave into `prog.block_stmts`.
	List {StmtId} tmp_stmts;
	tmp_stmts.init(self.prog.allocator);
	defer tmp_stmts.free();

	self.parse_assemble_stmts(open, &tmp_stmts)!;

	// Restore outer nesting depth before advancing past '}' so `mat({ ... }\n)` skips trailing newlines.
	self.nest_depth = saved_nest;
	self.no_trailing_block = saved_ntb;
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
	if (!token_is_ident_name(first.kind) && first.kind != STRING) return false;

	offset++;
	while (self.peek_at(offset).kind == NEWLINE) offset++;
	return self.peek_at(offset).kind == COLON;
}

fn ExprId? Parser.parse_record_expr(&self)
{
	bool saved_ntb = self.no_trailing_block;
	self.no_trailing_block = false;
	defer self.no_trailing_block = saved_ntb;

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
		if (token_is_ident_name(key_tok.kind))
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
		case KW_IF:
			return self.parse_if_expr();
		case IDENT:
			if (tok.lexeme == "with"
				&& token_is_ident_name(self.peek_at(1).kind)
				&& self.peek_at(2).kind == LPAREN)
			{
				return self.parse_with_expr();
			}
			if (tok.lexeme == "match" && self.is_match_expr())
			{
				return self.parse_match_expr();
			}
			self.advance();
			if ((tok.lexeme == "assemble" || tok.lexeme == "merge") && self.current().kind == LBRACE)
			{
				return self.parse_assemble_expr(tok);
			}
			if (self.current().kind == LPAREN) return self.parse_call(tok);
			return self.prog.add_expr({
				.kind = IDENT,
				.line = tok.line,
				.col = tok.col,
				.name = tok.lexeme,
			});
		case KW_MATERIAL:
			self.advance();
			if (self.current().kind == LPAREN) return self.parse_call(tok);
			return self.prog.add_expr({
				.kind = IDENT,
				.line = tok.line,
				.col = tok.col,
				.name = tok.lexeme,
			});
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
