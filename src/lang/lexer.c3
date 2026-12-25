<*
 Lexer for the `.kiln` modeling language.

 Produces tokens with 1-based line and column positions and validates string
 escapes and numeric syntax up front without allocating per token.
*>
module kiln::lang;

import std::collections::list;

<* Returned when source text contains an invalid character, number, or string literal. *>
excuse LEX_ERROR;

<* Lexical token categories for `.kiln` source text. *>
enum TokenKind : int (String label)
{
	// Literals and identifiers
	IDENT       { "identifier" },
	NUMBER      { "number" },
	STRING      { "string" },

	// Keywords
	KW_DEF      { "'def'" },
	KW_MATERIAL { "'material'" },
	KW_IMPORT   { "'import'" },
	KW_FOR      { "'for'" },
	KW_IN       { "'in'" },
	KW_IF       { "'if'" },
	KW_ELSE     { "'else'" },
	KW_TRUE     { "'true'" },
	KW_FALSE    { "'false'" },
	KW_AND      { "'and'" },
	KW_OR       { "'or'" },
	KW_NOT      { "'not'" },

	// Punctuation and delimiters
	LPAREN      { "'('" },
	RPAREN      { "')'" },
	LBRACKET    { "'['" },
	RBRACKET    { "']'" },
	LBRACE      { "'{'" },
	RBRACE      { "'}'" },
	COMMA       { "','" },
	COLON       { "':'" },
	SEMICOLON   { "';'" },
	DOT         { "'.'" },
	QUESTION    { "'?'" },
	PIPE        { "'|'" },

	// Operators
	EQ          { "'='" },
	EQ_EQ       { "'=='" },
	FAT_ARROW   { "'=>'" },
	BANG_EQ     { "'!='" },
	LT          { "'<'" },
	LT_EQ       { "'<='" },
	GT          { "'>'" },
	GT_EQ       { "'>='" },
	PLUS        { "'+'" },
	MINUS       { "'-'" },
	STAR        { "'*'" },
	SLASH       { "'/'" },
	PERCENT     { "'%'" },
	AMP         { "'&'" },
	AMP_AMP     { "'&&'" },
	PIPE_PIPE   { "'||'" },
	BANG        { "'!'" },

	// Structure
	NEWLINE     { "newline" },
	EOF         { "end of input" },
}

<* One lexical token referencing a borrowed slice of the input source. *>
struct Token
{
	<* Token category. *>
	TokenKind kind;
	<* Raw source slice (borrowed from the lexer's source buffer). *>
	String lexeme;
	<* Parsed numeric value when `kind == NUMBER`. *>
	double num;
	<* True when `kind == STRING` and the raw literal contains escape sequences. *>
	bool has_escapes;
	<* 1-based line number where the token starts. *>
	sz line;
	<* 1-based byte column where the token starts. *>
	sz col;
}

<* Pull-based scanner over an in-memory `.kiln` source buffer. *>
struct Lexer
{
	<* Borrowed input text. *>
	String source;
	<* Current byte offset in `source`. *>
	sz pos;
	<* Current 1-based line number. *>
	sz line;
	<* Current 1-based column number. *>
	sz col;
}

<*
 Initialize a lexer positioned at line 1, column 1 of `source`.

 @param [&out] self : "Lexer state to initialize"
 @param [in] source : "Source text to scan (borrowed for lexer lifetime)"
*>
fn void Lexer.init(&self, String source)
{
	*self = {
		.source = source,
		.pos = 0,
		.line = 1,
		.col = 1,
	};
}

fn bool is_ascii_digit(char c) @local => c >= '0' && c <= '9';

fn bool is_ident_start(char c) @local =>
	(c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_';

fn bool is_ident_continue(char c) @local => is_ident_start(c) || is_ascii_digit(c);

fn TokenKind keyword_kind(String word) @local
{
	switch (word)
	{
		case "def":      return KW_DEF;
		case "material": return KW_MATERIAL;
		case "import":   return KW_IMPORT;
		case "for":      return KW_FOR;
		case "in":       return KW_IN;
		case "if":       return KW_IF;
		case "else":     return KW_ELSE;
		case "true":     return KW_TRUE;
		case "false":    return KW_FALSE;
		case "and":      return KW_AND;
		case "or":       return KW_OR;
		case "not":      return KW_NOT;
		default:         return IDENT;
	}
}

fn void write_lex_error(DString* err_out, sz line, sz col, String msg) @local
{
	if (err_out == null) return;
	err_out.clear();
	err_out.appendf("%d:%d: %s", line, col, msg);
}

fn bool lex_eof(Lexer* lex) @local => lex.pos >= lex.source.len;

fn char lex_peek(Lexer* lex) @local => lex.pos < lex.source.len ? lex.source[lex.pos] : 0;

fn char lex_peek_next(Lexer* lex) @local =>
	lex.pos + 1 < lex.source.len ? lex.source[lex.pos + 1] : 0;

fn char lex_advance(Lexer* lex) @local
{
	char c = lex.source[lex.pos++];
	lex.col++;
	return c;
}

fn bool lex_match(Lexer* lex, char expected) @local
{
	if (lex_eof(lex) || lex_peek(lex) != expected) return false;
	lex_advance(lex);
	return true;
}

fn void lex_skip_spaces_and_comments(Lexer* lex) @local
{
	while (!lex_eof(lex))
	{
		char c = lex_peek(lex);
		if (c == ' ' || c == '\t')
		{
			lex_advance(lex);
			continue;
		}
		if (c == '#')
		{
			// Leave the trailing newline for `next()` so statements terminate cleanly.
			while (!lex_eof(lex) && lex_peek(lex) != '\n' && lex_peek(lex) != '\r')
			{
				lex_advance(lex);
			}
			continue;
		}
		break;
	}
}

fn Token? lex_scan_string(Lexer* lex, sz start, sz start_line, sz start_col, DString* err_out) @local
{
	char quote = lex_advance(lex);
	bool has_escapes = false;

	while (!lex_eof(lex))
	{
		char c = lex_peek(lex);
		if (c == '\n' || c == '\r')
		{
			write_lex_error(err_out, start_line, start_col, "Unterminated string literal");
			return LEX_ERROR~;
		}
		lex_advance(lex);
		if (c == quote)
		{
			return {
				.kind = STRING,
				.lexeme = lex.source[start : lex.pos - start],
				.has_escapes = has_escapes,
				.line = start_line,
				.col = start_col,
			};
		}
		if (c == '\\')
		{
			has_escapes = true;
			if (lex_eof(lex) || lex_peek(lex) == '\n' || lex_peek(lex) == '\r')
			{
				write_lex_error(err_out, start_line, start_col, "Unterminated string literal");
				return LEX_ERROR~;
			}
			sz esc_line = lex.line;
			sz esc_col = lex.col - 1;
			char esc = lex_advance(lex);
			switch (esc)
			{
				case '"':
				case '\'':
				case '\\':
				case 'n':
				case 't':
				case 'r':
					break;
				default:
					if (err_out != null)
					{
						err_out.clear();
						if (esc >= 32 && esc < 127)
						{
							err_out.appendf("%d:%d: Unknown escape sequence '\\%c'", esc_line, esc_col, esc);
						}
						else
						{
							err_out.appendf("%d:%d: Unknown escape sequence '\\x%02x'", esc_line, esc_col, (uint)esc);
						}
					}
					return LEX_ERROR~;
			}
		}
	}

	write_lex_error(err_out, start_line, start_col, "Unterminated string literal");
	return LEX_ERROR~;
}

fn Token? lex_scan_number(Lexer* lex, sz start, sz start_line, sz start_col, DString* err_out) @local
{
	if (lex_peek(lex) == '.')
	{
		lex_advance(lex);
		while (!lex_eof(lex) && is_ascii_digit(lex_peek(lex))) lex_advance(lex);
	}
	else
	{
		while (!lex_eof(lex) && is_ascii_digit(lex_peek(lex))) lex_advance(lex);
		if (!lex_eof(lex) && lex_peek(lex) == '.' && is_ascii_digit(lex_peek_next(lex)))
		{
			lex_advance(lex);
			while (!lex_eof(lex) && is_ascii_digit(lex_peek(lex))) lex_advance(lex);
		}
	}

	if (!lex_eof(lex) && (lex_peek(lex) == 'e' || lex_peek(lex) == 'E'))
	{
		lex_advance(lex);
		if (!lex_eof(lex) && (lex_peek(lex) == '+' || lex_peek(lex) == '-')) lex_advance(lex);
		if (lex_eof(lex) || !is_ascii_digit(lex_peek(lex)))
		{
			write_lex_error(err_out, start_line, start_col, "Invalid exponent in number literal");
			return LEX_ERROR~;
		}
		while (!lex_eof(lex) && is_ascii_digit(lex_peek(lex))) lex_advance(lex);
	}

	if (!lex_eof(lex) && is_ident_start(lex_peek(lex)))
	{
		write_lex_error(err_out, start_line, start_col, "Invalid trailing identifier in number literal");
		return LEX_ERROR~;
	}

	String lexeme = lex.source[start : lex.pos - start];
	double? parsed = lexeme.to_double();
	if (catch parsed)
	{
		write_lex_error(err_out, start_line, start_col, "Malformed number literal");
		return LEX_ERROR~;
	}

	return {
		.kind = NUMBER,
		.lexeme = lexeme,
		.num = parsed,
		.line = start_line,
		.col = start_col,
	};
}

fn Token lex_scan_ident(Lexer* lex, sz start, sz start_line, sz start_col) @local
{
	while (!lex_eof(lex) && is_ident_continue(lex_peek(lex))) lex_advance(lex);
	String lexeme = lex.source[start : lex.pos - start];
	return {
		.kind = keyword_kind(lexeme),
		.lexeme = lexeme,
		.line = start_line,
		.col = start_col,
	};
}

<*
 Read the next token from `self`.

 @param [&inout] self : "Lexer state"
 @param [inout] err_out : "Optional buffer receiving `line:col: message` on error"

 @return "Next token (or `EOF` at end of input)"
 @return? LEX_ERROR
*>
fn Token? Lexer.next(&self, DString* err_out = null)
{
	lex_skip_spaces_and_comments(self);

	sz start = self.pos;
	sz start_line = self.line;
	sz start_col = self.col;

	if (lex_eof(self))
	{
		return {
			.kind = EOF,
			.lexeme = "",
			.line = start_line,
			.col = start_col,
		};
	}

	char c = lex_peek(self);

	if (c == '\n' || c == '\r')
	{
		self.pos++;
		if (c == '\r' && !lex_eof(self) && lex_peek(self) == '\n') self.pos++;
		Token tok = {
			.kind = NEWLINE,
			.lexeme = self.source[start : self.pos - start],
			.line = start_line,
			.col = start_col,
		};
		self.line++;
		self.col = 1;
		return tok;
	}

	if (c == '"' || c == '\'')
	{
		return lex_scan_string(self, start, start_line, start_col, err_out);
	}

	if (is_ascii_digit(c) || (c == '.' && is_ascii_digit(lex_peek_next(self))))
	{
		return lex_scan_number(self, start, start_line, start_col, err_out);
	}

	if (is_ident_start(c))
	{
		return lex_scan_ident(self, start, start_line, start_col);
	}

	lex_advance(self);
	TokenKind kind;
	switch (c)
	{
		case '(': kind = LPAREN;
		case ')': kind = RPAREN;
		case '[': kind = LBRACKET;
		case ']': kind = RBRACKET;
		case '{': kind = LBRACE;
		case '}': kind = RBRACE;
		case ',': kind = COMMA;
		case ':': kind = COLON;
		case ';': kind = SEMICOLON;
		case '.': kind = DOT;
		case '?': kind = QUESTION;
		case '+': kind = PLUS;
		case '-': kind = MINUS;
		case '*': kind = STAR;
		case '/': kind = SLASH;
		case '%': kind = PERCENT;
		case '=':
			if (lex_match(self, '='))
			{
				kind = EQ_EQ;
			}
			else if (lex_match(self, '>'))
			{
				kind = FAT_ARROW;
			}
			else
			{
				kind = EQ;
			}
		case '!': kind = lex_match(self, '=') ? BANG_EQ : BANG;
		case '<': kind = lex_match(self, '=') ? LT_EQ : LT;
		case '>': kind = lex_match(self, '=') ? GT_EQ : GT;
		case '|': kind = lex_match(self, '|') ? PIPE_PIPE : PIPE;
		case '&': kind = lex_match(self, '&') ? AMP_AMP : AMP;
		default:
			if (err_out != null)
			{
				err_out.clear();
				if (c >= 32 && c < 127)
				{
					err_out.appendf("%d:%d: Unexpected character '%c'", start_line, start_col, c);
				}
				else
				{
					err_out.appendf("%d:%d: Unexpected byte 0x%02x", start_line, start_col, (uint)c);
				}
			}
			return LEX_ERROR~;
	}

	return {
		.kind = kind,
		.lexeme = self.source[start : self.pos - start],
		.line = start_line,
		.col = start_col,
	};
}

<*
 Scan `source` into a list of tokens ending with a single `EOF` token.

 @param [in] source : "Source text to tokenize (borrowed by returned tokens)"
 @param [&inout] allocator : "Allocator for the returned token list"
 @param [inout] err_out : "Optional buffer receiving `line:col: message` on error"

 @return "Owned token list ending in `EOF`. Caller frees"
 @return? LEX_ERROR
*>
fn List {Token}? tokenize(String source, Allocator allocator = mem, DString* err_out = null)
{
	if (err_out != null) err_out.clear();

	Lexer lex;
	lex.init(source);

	List {Token} tokens;
	tokens.init(allocator);
	defer catch tokens.free();

	while (true)
	{
		Token tok = lex.next(err_out)!;
		tokens.push(tok);
		if (tok.kind == EOF) break;
	}
	return tokens;
}

<*
 Decode a validated quoted string token lexeme into a newly allocated string.

 @param [in] lexeme : "Raw string token lexeme including opening and closing quotes"
 @param [&inout] allocator : "Allocator for the unescaped string"
 @require lexeme.len >= 2 : "String lexeme must include quotes"

 @return "Owned unescaped string. Caller frees via `String.free(allocator)`"
*>
fn String unescape_string(String lexeme, Allocator allocator)
{
	String inner = lexeme[1 : lexeme.len - 2];

	sz out_len = 0;
	for (sz i = 0; i < inner.len; i++)
	{
		if (inner[i] == '\\' && i + 1 < inner.len) i++;
		out_len++;
	}

	char* buf = alloc::malloc(allocator, out_len + 1);
	sz out = 0;
	for (sz i = 0; i < inner.len; i++)
	{
		char c = inner[i];
		if (c == '\\' && i + 1 < inner.len)
		{
			i++;
			switch (inner[i])
			{
				case '"':  buf[out++] = '"';
				case '\'': buf[out++] = '\'';
				case '\\': buf[out++] = '\\';
				case 'n':  buf[out++] = '\n';
				case 't':  buf[out++] = '\t';
				case 'r':  buf[out++] = '\r';
				default:   buf[out++] = inner[i];
			}
		}
		else
		{
			buf[out++] = c;
		}
	}
	buf[out_len] = 0;
	return (String)buf[:out_len];
}
