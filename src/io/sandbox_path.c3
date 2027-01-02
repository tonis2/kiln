<*
 Sandboxed filesystem path validation and resolution shared across MCP, language imports, and Tex-Pipe.

 Enforces containment under a configured sandbox root directory across POSIX (`/`) and Windows (`\`)
 path separators without leaking scratch allocations when callers pass `tmem`.
*>
module kiln::sandbox;

import std::io::path;

<* Errors returned when a path is malformed or attempts to escape the configured sandbox root. *>
excuse SANDBOX_FORBIDDEN, SANDBOX_INVALID_PATH;

fn bool is_sep(char ch) @local @inline => ch == '/' || ch == '\\';
fn bool is_ascii_alpha(char ch) @local @inline => (ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z');

<*
 Return the parent directory portion of `p` as a borrowed slice (or `"."`).

 Pure string slicing across POSIX (`/`), Windows drive-letter (`C:\...`), drive-relative (`\tmp\...`),
 and UNC (`\\server\share\...`) paths without relying on `std::io::path`'s broken Windows `dirname`.

 @param [in] p : "Path string to split"

 @return "Borrowed slice of `p` naming its parent directory, or '.' when none is present"
*>
fn String path_dirname(String p)
{
	if (p.len == 0) return ".";

	sz root_end = 0;
	if (p.len >= 2 && p[0] == '\\' && p[1] == '\\' && (p.len == 2 || p[2] != '\\'))
	{
		// Preserve \\server\share as an indivisible UNC root.
		sz idx = 2;
		while (idx < p.len && !is_sep(p[idx])) idx++;
		if (idx == p.len) return p;
		while (idx < p.len && is_sep(p[idx])) idx++;
		if (idx == p.len) return p;
		while (idx < p.len && !is_sep(p[idx])) idx++;
		root_end = idx;
	}
	else if (p.len >= 2 && is_ascii_alpha(p[0]) && p[1] == ':')
	{
		root_end = (p.len >= 3 && is_sep(p[2])) ? 3 : 2;
	}
	else if (is_sep(p[0]))
	{
		root_end = 1;
	}

	sz end = p.len;
	while (end > root_end && is_sep(p[end - 1])) end--;
	if (end == root_end) return root_end > 0 ? p[:root_end] : ".";

	for (sz i = end - 1; i >= root_end; i--)
	{
		if (is_sep(p[i]))
		{
			while (i > root_end && is_sep(p[i - 1])) i--;
			return p[:i];
		}
	}
	return root_end > 0 ? p[:root_end] : ".";
}

<*
 Check whether string `s` contains an embedded NUL byte.

 @param [in] s : "String to scan"
*>
fn bool has_nul(String s) @local @inline
{
	foreach (ch : s)
	{
		if (ch == '\0') return true;
	}
	return false;
}

<*
 Strip trailing `/` and `\` separators while keeping a single leading root separator intact.

 @param [in] p : "Path string to trim"
*>
fn String trim_trailing_seps(String p) @local @inline
{
	String s = p;
	while (s.len > 1 && is_sep(s[^1])) s = s[:s.len - 1];
	return s;
}

<*
 Compare `target[:prefix.len]` against `prefix`, treating `/` and `\` as equivalent separators.

 @param [in] target : "Candidate path"
 @param [in] prefix : "Normalized root prefix"
*>
fn bool paths_match_prefix(String target, String prefix) @local @inline
{
	if (target.len < prefix.len) return false;
	for (sz i = 0; i < prefix.len; i++)
	{
		char a = target[i];
		char b = prefix[i];
		if (a == b) continue;
		if (is_sep(a) && is_sep(b)) continue;
		return false;
	}
	return true;
}

<*
 Check whether `raw` contains any `..` parent-directory segment separated by `/` or `\`.

 @param [in] raw : "Raw path string to inspect"

 @return "True when `raw` contains a `..` segment"
*>
fn bool has_parent_segment(String raw)
{
	sz seg_start = 0;
	for (sz i = 0; i <= raw.len; i++)
	{
		if (i < raw.len && !is_sep(raw[i])) continue;
		if (i - seg_start == 2 && raw[seg_start] == '.' && raw[seg_start + 1] == '.')
		{
			return true;
		}
		seg_start = i + 1;
	}
	return false;
}

<*
 Check whether normalized path `target` lies within directory `root`.

 Strips trailing `/` and `\` separators on both paths and treats `/` and `\` equivalently.
 Set `allow_equal` to true for directory outputs (e.g. `maps_dir: "."`) that may name `root` itself.

 @param [in] target : "Resolved target path to check"
 @param [in] root : "Sandbox root directory path"
 @param allow_equal : "True to allow `target == root`; false requires a strict child path"

 @return "True when `target` is contained within `root`"
*>
fn bool is_within_root(String target, String root, bool allow_equal = false)
{
	if (target.len == 0 || root.len == 0) return false;
	String t = trim_trailing_seps(target);
	String r = trim_trailing_seps(root);

	if (r.len == 1 && is_sep(r[0]))
	{
		if (t.len == 1 && is_sep(t[0])) return allow_equal;
		return t.len > 1 && is_sep(t[0]);
	}

	if (!paths_match_prefix(t, r)) return false;
	if (t.len == r.len) return allow_equal;
	return is_sep(t[r.len]);
}

<*
 Resolve `raw` inside `sandbox_root`, anchoring relative paths to `base_dir` when it lies within `sandbox_root`.

 Rejects empty or NUL-containing paths with `SANDBOX_INVALID_PATH`, and rejects `..` traversal,
 disallowed absolute paths, and paths escaping `sandbox_root` with `SANDBOX_FORBIDDEN`.
 Safe to call with `allocator = tmem` without leaking intermediate scratch paths.

 @param [in] raw : "User-supplied relative or absolute path"
 @param [in] sandbox_root : "Non-empty sandbox root directory path"
 @param [in] base_dir : "Optional relative base directory (ignored if empty or outside `sandbox_root`)"
 @param [&inout] allocator : "Allocator for the returned resolved path string"
 @param allow_root : "True to allow resolving to `sandbox_root` itself (e.g. directory arguments)"
 @param allow_absolute_inside : "True to permit absolute `raw` paths that resolve within `sandbox_root`"

 @return "Owned normalized path inside `sandbox_root`. Caller frees"
 @return? SANDBOX_FORBIDDEN, SANDBOX_INVALID_PATH
*>
fn String? resolve_in_sandbox(
	String raw,
	String sandbox_root,
	String base_dir,
	Allocator allocator = mem,
	bool allow_root = false,
	bool allow_absolute_inside = false
)
{
	if (raw.len == 0 || sandbox_root.len == 0) return SANDBOX_INVALID_PATH~;
	if (has_nul(raw) || has_nul(sandbox_root) || has_nul(base_dir)) return SANDBOX_INVALID_PATH~;
	if (has_parent_segment(raw)) return SANDBOX_FORBIDDEN~;
	if (!allow_absolute_inside && is_sep(raw[0])) return SANDBOX_FORBIDDEN~;

	bool caller_passed_tmem = (allocator == tmem);
	String out_heap;
	@pool()
	{
		Path root_abs = sandbox_root.to_absolute_path(tmem) ?? SANDBOX_INVALID_PATH~!;
		Path raw_norm = path::tnew(raw) ?? SANDBOX_INVALID_PATH~!;
		bool is_abs = raw_norm.is_absolute() ?? false;

		Path target;
		if (is_abs)
		{
			if (!allow_absolute_inside) return SANDBOX_FORBIDDEN~;
			target = raw_norm;
		}
		else
		{
			Path base_p = root_abs;
			if (base_dir.len > 0)
			{
				if (try b_abs = base_dir.to_absolute_path(tmem))
				{
					if (is_within_root((String)b_abs, (String)root_abs, allow_equal: true))
					{
						base_p = b_abs;
					}
				}
			}
			target = base_p.tappend((String)raw_norm) ?? SANDBOX_INVALID_PATH~!;
		}

		String target_str = (String)target;
		if (!is_within_root(target_str, (String)root_abs, allow_root))
		{
			return SANDBOX_FORBIDDEN~;
		}

		if (!caller_passed_tmem)
		{
			return target_str.copy(allocator);
		}
		// Copy out of `@pool()` before unwinding `tmem` so `allocator == tmem` callers receive a live slice.
		out_heap = target_str.copy(mem);
	};
	defer out_heap.free(mem);
	return out_heap.copy(allocator);
}
