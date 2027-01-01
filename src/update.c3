<*
 Self-updater implementing `kiln update` against GitHub Releases.
*>
module kiln::update;

import std::collections::list;
import std::collections::object;
import std::compression::zip;
import std::core::string;
import std::encoding::hex;
import std::encoding::json;
import std::hash::sha256;
import std::io;
import std::io::file;
import std::io::path;
import std::os;
import std::os::env;
import std::os::process;
import std::time;
import libc;
import kiln::server;

<* Default GitHub `owner/repo` queried when `--repo` and `KILN_REPO` are unset. *>
const String DEFAULT_REPO = "tonis2/kiln";

<* Executable filename inside release archives. *>
const String EXE_NAME = env::WIN32 ? "kiln.exe" : "kiln";

<* Errors returned by version parsing, release fetching, verification, and installation. *>
excuse
{
	INVALID_VERSION,
	INVALID_REPO,
	INVALID_TAG,
	UNSUPPORTED_PLATFORM,
	HTTP_CLIENT_NOT_FOUND,
	DOWNLOAD_FAILED,
	INVALID_RELEASE,
	ASSET_NOT_FOUND,
	CHECKSUM_MISMATCH,
	INVALID_ARCHIVE,
	INSTALL_FAILED
}

const Win32_DWORD WIN32_MOVEFILE_REPLACE_EXISTING @feat(WIN32) @local = 0x1;
extern fn Win32_BOOL win32_move_file_ex_w(Win32_LPCWSTR existing_file, Win32_LPCWSTR new_file, Win32_DWORD flags) @cname("MoveFileExW") @feat(WIN32) @local;
extern fn char* posix_realpath(ZString path, char* resolved_path) @cname("realpath") @feat(POSIX) @local;

const String UPDATE_USAGE_TEXT @local =
`kiln update - check GitHub Releases and install a newer kiln bundle

Usage:
  kiln update [--check] [--force] [--version TAG] [--repo OWNER/REPO]

Options:
  --check             Check whether an update is available without downloading
  --force             Reinstall even if the target version matches the current version
  --version <TAG>     Install a specific release tag (e.g. v0.1.6 or 0.1.6)
  --repo <OWNER/REPO> Override GitHub repository (default: KILN_REPO or tonis2/kiln)
  -h, --help          Show this help text

Environment:
  KILN_REPO           Default GitHub repository override
  KILN_BIN_DIR        Launcher directory checked when refreshing install.sh wrappers`;

<* Parsed Semantic Version 2.0.0 tuple. `prerelease` borrows from the input string. *>
struct SemVer
{
	<* Major version component (`>= 0`). *>
	int major;
	<* Minor version component (`>= 0`). *>
	int minor;
	<* Patch version component (`>= 0`). *>
	int patch;
	<* Optional dot-separated prerelease string (borrowed; empty for stable releases). *>
	String prerelease;
}

<* Release metadata and selected platform asset parsed from the GitHub Releases API. *>
struct ReleaseAsset
{
	<* Allocator owning all string fields below. *>
	Allocator allocator;
	<* Git tag name (for example `v0.1.6`). *>
	String tag_name;
	<* Tag with any single leading `v`/`V` stripped. *>
	String version;
	<* Release web page URL, or empty when absent. *>
	String html_url;
	<* Matching archive filename (for example `kiln-macos-arm64-0.1.6.zip`). *>
	String asset_name;
	<* HTTPS browser download URL for the archive. *>
	String download_url;
	<* Expected lowercase 64-character SHA-256 hex digest, or empty when absent. *>
	String sha256_hex;
	<* Advertised archive size in bytes (`0` when absent). *>
	long size;
}

<*
 Release all strings owned by `self`.

 @param [&inout] self : "ReleaseAsset to free"
*>
fn void ReleaseAsset.free(&self)
{
	if (!self.allocator) return;
	if (self.tag_name.len > 0) alloc::free(self.allocator, self.tag_name);
	if (self.version.len > 0) alloc::free(self.allocator, self.version);
	if (self.html_url.len > 0) alloc::free(self.allocator, self.html_url);
	if (self.asset_name.len > 0) alloc::free(self.allocator, self.asset_name);
	if (self.download_url.len > 0) alloc::free(self.allocator, self.download_url);
	if (self.sha256_hex.len > 0) alloc::free(self.allocator, self.sha256_hex);
	*self = {};
}

<* Parsed CLI options for `kiln update`. *>
struct UpdateOptions
{
	<* Only report availability without downloading or installing. *>
	bool check_only;
	<* Reinstall even when the target version matches the running binary. *>
	bool force;
	<* Optional release tag requested via `--version` (borrowed from argv). *>
	String version_tag;
	<* Optional GitHub `owner/repo` requested via `--repo` (borrowed from argv). *>
	String repo;
}

fn bool is_ascii_digit(char c) @local => c >= '0' && c <= '9';

fn bool is_ascii_alpha(char c) @local => (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z');

fn bool is_repo_char(char c) @local => is_ascii_alpha(c) || is_ascii_digit(c) || c == '.' || c == '_' || c == '-';

fn bool is_tag_char(char c) @local => is_repo_char(c) || c == '+';

fn bool is_all_digits(String s) @local
{
	if (s.len == 0) return false;
	foreach (c : s)
	{
		if (!is_ascii_digit(c)) return false;
	}
	return true;
}

fn int? parse_non_neg_int(String s) @local
{
	if (!is_all_digits(s)) return INVALID_VERSION~;
	int val = s.to_int() ?? INVALID_VERSION~!;
	if (val < 0) return INVALID_VERSION~;
	return val;
}

fn String strip_leading_v(String s) @local
{
	if (s.len > 0 && (s[0] == 'v' || s[0] == 'V')) return s[1..];
	return s;
}

<*
 Parse a SemVer 2.0.0 version string, accepting an optional leading `v`/`V` and `+build` metadata.

 @param [in] raw : "Version string to parse"

 @return "Parsed version whose `prerelease` slice borrows from `raw`"
 @return? INVALID_VERSION
*>
fn SemVer? parse_semver(String raw)
{
	String s = raw.trim();
	s = strip_leading_v(s);
	if (s.len == 0) return INVALID_VERSION~;

	if (try plus = s.index_of_char('+'))
	{
		s = s[:plus];
	}

	String core = s;
	String pre = "";
	if (try dash = s.index_of_char('-'))
	{
		core = s[:dash];
		pre = dash + 1 < s.len ? s[dash + 1..] : "";
		if (pre.len == 0) return INVALID_VERSION~;
	}

	String p0 = "";
	String p1 = "";
	String p2 = "";
	int parts = 0;
	sz start = 0;
	for (sz i = 0; i <= core.len; i++)
	{
		if (i == core.len || core[i] == '.')
		{
			String seg = core[start:i - start];
			switch (parts)
			{
				case 0: p0 = seg;
				case 1: p1 = seg;
				case 2: p2 = seg;
				default: return INVALID_VERSION~;
			}
			parts++;
			start = i + 1;
		}
	}
	if (parts != 3) return INVALID_VERSION~;

	return {
		.major = parse_non_neg_int(p0)!,
		.minor = parse_non_neg_int(p1)!,
		.patch = parse_non_neg_int(p2)!,
		.prerelease = pre,
	};
}

fn String strip_leading_zeros(String digits) @local
{
	sz i = 0;
	while (i + 1 < digits.len && digits[i] == '0') i++;
	return digits[i..];
}

fn int compare_ascii(String a, String b) @local
{
	sz n = a.len < b.len ? a.len : b.len;
	for (sz i = 0; i < n; i++)
	{
		if (a[i] < b[i]) return -1;
		if (a[i] > b[i]) return 1;
	}
	if (a.len < b.len) return -1;
	if (a.len > b.len) return 1;
	return 0;
}

fn int compare_prerelease_ident(String a, String b) @local
{
	bool a_num = is_all_digits(a);
	bool b_num = is_all_digits(b);
	if (a_num && b_num)
	{
		// Compare normalized digit strings so arbitrarily long numeric identifiers cannot overflow.
		String na = strip_leading_zeros(a);
		String nb = strip_leading_zeros(b);
		if (na.len < nb.len) return -1;
		if (na.len > nb.len) return 1;
		return compare_ascii(na, nb);
	}
	if (a_num != b_num) return a_num ? -1 : 1;
	return compare_ascii(a, b);
}

fn int compare_prerelease(String a, String b) @local
{
	if (a.len == 0 && b.len == 0) return 0;
	if (a.len == 0) return 1;
	if (b.len == 0) return -1;

	sz ia = 0;
	sz ib = 0;
	while (ia < a.len && ib < b.len)
	{
		sz ea = ia;
		while (ea < a.len && a[ea] != '.') ea++;
		sz eb = ib;
		while (eb < b.len && b[eb] != '.') eb++;

		int cmp = compare_prerelease_ident(a[ia:ea - ia], b[ib:eb - ib]);
		if (cmp != 0) return cmp;

		ia = ea < a.len ? ea + 1 : a.len;
		ib = eb < b.len ? eb + 1 : b.len;
	}
	if (ia < a.len) return 1;
	if (ib < b.len) return -1;
	return 0;
}

<*
 Compare two SemVer values according to SemVer 2.0.0 precedence rules.

 @param self : "Left-hand version"
 @param other : "Right-hand version"

 @return "`-1` if `self < other`, `0` if equal, `1` if `self > other`"
*>
fn int SemVer.compare(self, SemVer other)
{
	if (self.major != other.major) return self.major < other.major ? -1 : 1;
	if (self.minor != other.minor) return self.minor < other.minor ? -1 : 1;
	if (self.patch != other.patch) return self.patch < other.patch ? -1 : 1;
	return compare_prerelease(self.prerelease, other.prerelease);
}

<*
 Return whether `latest` is newer than `current`.
 Falls back to string inequality (ignoring a leading `v`/`V`) if either string is not valid SemVer.

 @param [in] current : "Running version string"
 @param [in] latest : "Candidate release version string"

 @return "True when `latest` should be treated as newer than `current`"
*>
fn bool is_newer_version(String current, String latest)
{
	SemVer? cur_v = parse_semver(current);
	SemVer? lat_v = parse_semver(latest);
	if (@ok(cur_v) && @ok(lat_v))
	{
		return lat_v!!.compare(cur_v!!) > 0;
	}
	return strip_leading_v(current.trim()) != strip_leading_v(latest.trim());
}

<*
 Validate a GitHub `owner/repo` slug before interpolating it into an API URL.

 @param [in] repo : "GitHub repository slug"

 @return? INVALID_REPO
*>
fn void? validate_repo(String repo)
{
	sz slash = repo.index_of_char('/') ?? INVALID_REPO~!;
	String owner = repo[:slash];
	String name = slash + 1 < repo.len ? repo[slash + 1..] : "";
	if (owner.len == 0 || name.len == 0) return INVALID_REPO~;
	if (@ok(name.index_of_char('/'))) return INVALID_REPO~;
	if (owner == "." || owner == ".." || name == "." || name == "..") return INVALID_REPO~;

	foreach (c : owner)
	{
		if (!is_repo_char(c)) return INVALID_REPO~;
	}
	foreach (c : name)
	{
		if (!is_repo_char(c)) return INVALID_REPO~;
	}
}

<*
 Validate and normalize a release tag so it starts with a lowercase `v`.

 @param [&inout] allocator : "Allocator for the returned tag"
 @param [in] raw : "Requested tag or version string"

 @return "Owned normalized tag (for example `v0.1.6`)"
 @return? INVALID_TAG
*>
fn String? normalize_release_tag(Allocator allocator, String raw)
{
	String s = raw.trim();
	if (s.len == 0) return INVALID_TAG~;
	if (@ok(s.index_of(".."))) return INVALID_TAG~;

	foreach (c : s)
	{
		if (!is_tag_char(c)) return INVALID_TAG~;
	}

	String core = strip_leading_v(s);
	if (core.len == 0) return INVALID_TAG~;
	return string::format(allocator, "v%s", core);
}

<*
 Return the GitHub release bundle prefix for the current OS and CPU architecture.

 @return "Bundle prefix such as `kiln-macos-arm64`"
 @return? UNSUPPORTED_PLATFORM
*>
fn String? current_target_bundle()
{
	$switch:
		$case env::DARWIN && env::AARCH64:
			return "kiln-macos-arm64";
		$case env::LINUX && env::X86_64:
			return "kiln-linux-x64";
		$case env::WIN32 && env::X86_64:
			return "kiln-windows-x64";
		$default:
			return UNSUPPORTED_PLATFORM~;
	$endswitch
}

fn bool is_hex_digit(char c) @local =>
	is_ascii_digit(c) || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');

fn String parse_sha256_digest_copy(Object* item, Allocator allocator) @local
{
	Object*? digest_obj = item.get("digest");
	if (catch digest_obj) return "";
	if (!digest_obj.is_string()) return "";

	String raw = digest_obj.s;
	const String PREFIX = "sha256:";
	if (!raw.starts_with(PREFIX)) return "";
	String hex_part = raw[PREFIX.len..];
	if (hex_part.len != 64) return "";
	foreach (c : hex_part)
	{
		if (!is_hex_digit(c)) return "";
	}
	return hex_part.to_lower_copy(allocator);
}

<*
 Parse a GitHub Releases API JSON response and select the zip asset for `target_bundle`.

 @param [&inout] allocator : "Allocator for owned fields on the returned `ReleaseAsset`"
 @param [in] json_text : "Raw JSON body returned by GitHub's releases endpoint"
 @param [in] target_bundle : "Platform bundle prefix (for example `kiln-macos-arm64`)"

 @return "Owned release metadata and matching download asset"
 @return? INVALID_RELEASE, ASSET_NOT_FOUND
*>
fn ReleaseAsset? parse_github_release_json(Allocator allocator, String json_text, String target_bundle) => @pool()
{
	Object* root = json::parse(tmem, json_text) ?? INVALID_RELEASE~!;
	if (!root.is_map()) return INVALID_RELEASE~;

	String tag = root.get_string("tag_name") ?? INVALID_RELEASE~!;
	if (tag.len == 0) return INVALID_RELEASE~;
	String ver = strip_leading_v(tag);

	String html_url = "";
	if (try html_obj = root.get("html_url"))
	{
		if (html_obj.is_string()) html_url = html_obj.s;
	}

	Object* assets_obj = root.get("assets") ?? INVALID_RELEASE~!;
	if (!assets_obj.is_array()) return INVALID_RELEASE~;

	String exact_name = string::tformat("%s-%s.zip", target_bundle, ver);
	String prefix = string::tformat("%s-", target_bundle);
	Object* chosen = null;

	sz count = assets_obj.len();
	for (sz i = 0; i < count; i++)
	{
		Object* item = assets_obj.get_at(i);
		if (!item.is_map()) continue;
		String? name = item.get_string("name");
		if (catch name) continue;
		if (name == exact_name)
		{
			chosen = item;
			break;
		}
		if (chosen == null && name.starts_with(prefix) && name.ends_with(".zip"))
		{
			chosen = item;
		}
	}
	if (chosen == null) return ASSET_NOT_FOUND~;

	String asset_name = chosen.get_string("name") ?? INVALID_RELEASE~!;
	String download_url = chosen.get_string("browser_download_url") ?? INVALID_RELEASE~!;
	if (!download_url.starts_with("https://")) return INVALID_RELEASE~;

	long size = 0;
	if (try size_obj = chosen.get("size"))
	{
		if (size_obj.is_int()) size = (long)size_obj.i;
	}

	return {
		.allocator = allocator,
		.tag_name = tag.copy(allocator),
		.version = ver.copy(allocator),
		.html_url = html_url.len > 0 ? html_url.copy(allocator) : "",
		.asset_name = asset_name.copy(allocator),
		.download_url = download_url.copy(allocator),
		.sha256_hex = parse_sha256_digest_copy(chosen, allocator),
		.size = size,
	};
}

fn int? run_download_cmd(String[] argv, DString* err_out) @local
{
	if (err_out != null) err_out.clear();
	Process proc = process::spawn(
		argv,
		INHERIT_ENV | NO_WINDOW | STDERR_TO_STDOUT,
		in: process::INHERIT,
		out: process::CAPTURE
	)!;
	defer (void)proc.destroy();

	// Drain stdout before join() so a full pipe cannot deadlock the child process.
	char[2048] buf;
	while (true)
	{
		sz n = proc.read_stdout(&buf, buf.len)!;
		if (n == 0) break;
		if (err_out != null && err_out.len() < 2048)
		{
			sz remain = 2048 - err_out.len();
			sz take = n < remain ? n : remain;
			err_out.append((String)buf[:take]);
		}
	}
	return proc.join()!;
}

fn void? fetch_url_to_file(String url, String dest_path, bool is_github_api, DString* err_out) @local => @pool()
{
	String ua = string::tformat("kiln/%s", server::KILN_VERSION);
	List {String} curl_args;
	curl_args.tinit(16);
	curl_args.push(env::WIN32 ? "curl.exe" : "curl");
	curl_args.push("-fsSL");
	curl_args.push("--retry");
	curl_args.push("2");
	curl_args.push("--connect-timeout");
	curl_args.push("15");
	curl_args.push("--max-time");
	curl_args.push("300");
	curl_args.push("-A");
	curl_args.push(ua);
	if (is_github_api)
	{
		curl_args.push("-H");
		curl_args.push("Accept: application/vnd.github+json");
		curl_args.push("-H");
		curl_args.push("X-GitHub-Api-Version: 2022-11-28");
	}
	curl_args.push("-o");
	curl_args.push(dest_path);
	curl_args.push(url);

	int? curl_rc = run_download_cmd(curl_args.array_view(), err_out);
	if (catch err = curl_rc)
	{
		if (err != process::FAILED_TO_START_PROCESS)
		{
			(void)file::delete(dest_path);
			return DOWNLOAD_FAILED~;
		}
		$if env::WIN32:
			return HTTP_CLIENT_NOT_FOUND~;
		$else
			List {String} wget_args;
			wget_args.tinit(12);
			wget_args.push("wget");
			wget_args.push("-q");
			wget_args.push("--timeout=15");
			wget_args.push(string::tformat("--user-agent=%s", ua));
			if (is_github_api)
			{
				wget_args.push("--header=Accept: application/vnd.github+json");
				wget_args.push("--header=X-GitHub-Api-Version: 2022-11-28");
			}
			wget_args.push("-O");
			wget_args.push(dest_path);
			wget_args.push(url);

			int? wget_rc = run_download_cmd(wget_args.array_view(), err_out);
			if (catch werr = wget_rc)
			{
				if (werr == process::FAILED_TO_START_PROCESS) return HTTP_CLIENT_NOT_FOUND~;
				(void)file::delete(dest_path);
				return DOWNLOAD_FAILED~;
			}
			if (wget_rc != 0)
			{
				(void)file::delete(dest_path);
				return DOWNLOAD_FAILED~;
			}
			return;
		$endif
	}

	if (curl_rc != 0)
	{
		(void)file::delete(dest_path);
		return DOWNLOAD_FAILED~;
	}
}

<*
 Stream `path` through SHA-256 and verify it matches `expected_hex` (case-insensitive).

 @param [in] path : "File path to hash"
 @param [in] expected_hex : "Expected 64-character hexadecimal SHA-256 digest"

 @return? CHECKSUM_MISMATCH, io::FILE_NOT_FOUND
*>
fn void? verify_file_sha256(String path, String expected_hex) => @pool()
{
	if (expected_hex.len != 64) return CHECKSUM_MISMATCH~;

	File f = file::open(path, "rb")!;
	defer (void)f.close();

	Sha256 sha;
	sha.init();
	char[32768] buf;
	while (true)
	{
		sz n = f.read(&buf)!;
		if (n == 0) break;
		sha.update(buf[:n]);
	}

	char[sha256::HASH_SIZE] digest = sha.final();
	String got = hex::tencode(&digest);
	if (got != expected_hex.to_lower_tcopy()) return CHECKSUM_MISMATCH~;
}

<*
 Extract and validate a release tag from a GitHub `/releases/tag/<tag>` redirect URL.

 @param [in] url : "Effective HTTPS URL returned by GitHub's `/releases/latest` redirect"

 @return "Borrowed tag slice from `url`"
 @return? INVALID_RELEASE
*>
fn String? parse_release_tag_from_redirect_url(String url)
{
	String s = url.trim();
	if (!s.starts_with("https://")) return INVALID_RELEASE~;

	const String MARKER = "/releases/tag/";
	sz idx = s.index_of(MARKER) ?? INVALID_RELEASE~!;
	sz start = idx + MARKER.len;
	if (start >= s.len) return INVALID_RELEASE~;

	String after = s[start..];
	sz end = after.len;
	foreach (i, c : after)
	{
		if (c == '?' || c == '#' || c == '/')
		{
			end = i;
			break;
		}
	}
	String tag = after[:end];
	@pool()
	{
		if (catch normalize_release_tag(tmem, tag)) return INVALID_RELEASE~;
	};
	return tag;
}

<*
 Build a fallback `ReleaseAsset` using GitHub's standard release download URL layout.
 Used when the REST API is unavailable or rate-limited; `sha256_hex` is empty and `size` is `0`.

 @param [&inout] allocator : "Allocator owning all string fields on the returned `ReleaseAsset`"
 @param [in] repo : "Validated GitHub `owner/repo` slug"
 @param [in] tag : "Normalized release tag (for example `v0.1.6`)"
 @param [in] target_bundle : "Platform bundle prefix (for example `kiln-macos-arm64`)"

 @return "Owned release metadata pointing at the expected release zip URL"
*>
fn ReleaseAsset build_fallback_release_asset(
	Allocator allocator,
	String repo,
	String tag,
	String target_bundle
)
{
	String ver = strip_leading_v(tag);
	return {
		.allocator = allocator,
		.tag_name = tag.copy(allocator),
		.version = ver.copy(allocator),
		.html_url = string::format(allocator, "https://github.com/%s/releases/tag/%s", repo, tag),
		.asset_name = string::format(allocator, "%s-%s.zip", target_bundle, ver),
		.download_url = string::format(
			allocator,
			"https://github.com/%s/releases/download/%s/%s-%s.zip",
			repo,
			tag,
			target_bundle,
			ver
		),
		.sha256_hex = "",
		.size = 0,
	};
}

fn String? resolve_latest_tag_via_redirect(Allocator allocator, String repo, DString* err_out) @local => @pool()
{
	String ua = string::tformat("kiln/%s", server::KILN_VERSION);
	String url = string::tformat("https://github.com/%s/releases/latest", repo);
	String[12] argv = {
		env::WIN32 ? "curl.exe" : "curl",
		"-fsSLI",
		"-o",
		env::WIN32 ? "NUL" : "/dev/null",
		"-w",
		"%{url_effective}",
		"--connect-timeout",
		"15",
		"--max-time",
		"30",
		"-A",
		ua,
	};
	List {String} args;
	args.tinit(16);
	foreach (a : argv) args.push(a);
	args.push(url);

	DString out_buf;
	out_buf.tinit(256);
	int? rc = run_download_cmd(args.array_view(), &out_buf);
	if (catch err = rc)
	{
		if (err_out != null)
		{
			err_out.clear();
			err_out.append(out_buf.str_view());
		}
		return err == process::FAILED_TO_START_PROCESS ? HTTP_CLIENT_NOT_FOUND~ : DOWNLOAD_FAILED~;
	}
	if (rc != 0)
	{
		if (err_out != null)
		{
			err_out.clear();
			err_out.append(out_buf.str_view());
		}
		return DOWNLOAD_FAILED~;
	}
	String tag = parse_release_tag_from_redirect_url(out_buf.str_view())!;
	return tag.copy(allocator);
}

fn String sh_single_quote_t(String s) @local
{
	DString out;
	out.tinit(s.len + 2);
	out.append_char('\'');
	foreach (c : s)
	{
		if (c == '\'')
		{
			out.append("'\\''");
		}
		else
		{
			out.append_char(c);
		}
	}
	out.append_char('\'');
	return out.str_view();
}

<*
 Refresh `install.sh`-generated `kiln` / `kiln.cmd` wrapper launchers in `bin_dir` if they
 are regular files that already delegate to `exe_path` with `KILN_STD_DIR`.

 @param [in] bin_dir : "Directory containing wrapper launchers"
 @param [in] exe_path : "Absolute path to the updated kiln binary"

 @return "True when at least one launcher script was rewritten"
 @return? INSTALL_FAILED
*>
fn bool? refresh_launcher_in_dir(String bin_dir, String exe_path) => @pool()
{
	if (bin_dir.len == 0 || !file::is_dir(bin_dir)) return false;

	String exe_dir = exe_path.path_tdirname() ?? INSTALL_FAILED~!;
	String std_dir = join_path_t(exe_dir, "std");
	bool refreshed = false;

	String launcher = join_path_t(bin_dir, "kiln");
	if (file::is_file(launcher))
	{
		Path launcher_p = path::tnew(launcher) ?? INSTALL_FAILED~!;
		long sz_bytes = file::get_size(launcher) ?? 0;
		if (!path::is_link(launcher_p) && sz_bytes > 0 && sz_bytes <= 4096)
		{
			if (try raw_bytes = file::load(tmem, launcher))
			{
				String raw = (String)raw_bytes;
				if (raw.starts_with("#!/bin/sh") && raw.contains("KILN_STD_DIR") && raw.contains(exe_path))
				{
					String script = string::tformat(
						"#!/bin/sh\nif [ -z \"${KILN_STD_DIR:-}\" ]; then\n\tKILN_STD_DIR=%s\n\texport KILN_STD_DIR\nfi\nexec %s \"$@\"\n",
						sh_single_quote_t(std_dir),
						sh_single_quote_t(exe_path)
					);
					String tmp = join_path_t(bin_dir, string::tformat(".kiln.tmp.%d", current_pid()));
					(void)file::delete(tmp);
					if (catch file::save(tmp, script))
					{
						(void)file::delete(tmp);
						return INSTALL_FAILED~;
					}
					$if !env::WIN32:
						if (catch file::chmod(tmp, USER_READ | USER_WRITE | USER_EXEC | GROUP_READ | GROUP_EXEC | OTHER_READ | OTHER_EXEC))
						{
							(void)file::delete(tmp);
							return INSTALL_FAILED~;
						}
					$endif
					if (catch replace_path_atomic(tmp, launcher))
					{
						(void)file::delete(tmp);
						return INSTALL_FAILED~;
					}
					refreshed = true;
				}
			}
		}
	}

	String cmd_path = join_path_t(bin_dir, "kiln.cmd");
	if (file::is_file(cmd_path))
	{
		Path cmd_p = path::tnew(cmd_path) ?? INSTALL_FAILED~!;
		long sz_bytes = file::get_size(cmd_path) ?? 0;
		if (!path::is_link(cmd_p) && sz_bytes > 0 && sz_bytes <= 4096)
		{
			if (try raw_bytes = file::load(tmem, cmd_path))
			{
				String raw = (String)raw_bytes;
				if (raw.starts_with("@echo off") && raw.contains("KILN_STD_DIR") && raw.contains(exe_path))
				{
					String script = string::tformat(
						"@echo off\r\nif \"%%KILN_STD_DIR%%\"==\"\" set \"KILN_STD_DIR=%s\"\r\n\"%s\" %%*\r\n",
						std_dir,
						exe_path
					);
					String tmp = join_path_t(bin_dir, string::tformat(".kiln.cmd.tmp.%d", current_pid()));
					(void)file::delete(tmp);
					if (catch file::save(tmp, script))
					{
						(void)file::delete(tmp);
						return INSTALL_FAILED~;
					}
					if (catch replace_path_atomic(tmp, cmd_path))
					{
						(void)file::delete(tmp);
						return INSTALL_FAILED~;
					}
					refreshed = true;
				}
			}
		}
	}

	return refreshed;
}

fn ulong current_pid() @local
{
	$switch:
		$case env::WIN32:
			return (ulong)win32::getCurrentProcessId();
		$case env::POSIX:
			return (ulong)posix::getpid();
		$default:
			return 0;
	$endswitch
}

fn String? resolve_current_exe_path(Allocator allocator, String argv0) @local
{
	$if env::WASM:
		return INSTALL_FAILED~;
	$else
		String out_heap = "";
		bool caller_tmem = (allocator == tmem);
		@pool()
		{
			String exe_path = "";

			$switch:
				$case env::DARWIN:
					char[4096] buf;
					uint size = buf.len;
					if (darwin::darwin_NSGetExecutablePath(&buf, &size) == 0)
					{
						exe_path = ((ZString)&buf).str_view();
					}
					else if (size > buf.len)
					{
						char[] dyn_buf = alloc::new_array(tmem, char, (sz)size + 1);
						if (darwin::darwin_NSGetExecutablePath(dyn_buf.ptr, &size) == 0)
						{
							exe_path = ((ZString)dyn_buf.ptr).str_view();
						}
					}
				$case env::LINUX:
					char[4096] buf;
					sz n = libc::readlink("/proc/self/exe", &buf, (int)(buf.len - 1));
					if (n > 0 && n < buf.len)
					{
						buf[n] = '\0';
						exe_path = ((ZString)&buf).str_view();
					}
				$case env::WIN32:
					Char16[4096] wbuf;
					Win32_DWORD n = win32::getModuleFileNameW(null, (Win32_LPWSTR)&wbuf, wbuf.len);
					if (n > 0 && n < wbuf.len)
					{
						if (try s = string::tfrom_wstring((WString)&wbuf))
						{
							exe_path = s;
						}
					}
			$endswitch

			if (exe_path.len == 0 && argv0.len > 0 && (argv0.contains("/") || argv0.contains("\\")))
			{
				if (try abs = argv0.to_absolute_path(tmem))
				{
					exe_path = (String)abs;
				}
			}
			if (exe_path.len == 0) return INSTALL_FAILED~;

			String resolved = "";
			$if env::POSIX:
				char* canon_ptr = posix_realpath(exe_path.zstr_tcopy(), null);
				if (canon_ptr != null)
				{
					defer libc::free(canon_ptr);
					String canon = ((ZString)canon_ptr).str_view();
					if (canon.len > 0) resolved = canon.tcopy();
				}
			$endif

			if (resolved.len == 0)
			{
				if (try abs = exe_path.to_absolute_path(tmem))
				{
					resolved = (String)abs;
				}
				else
				{
					resolved = exe_path;
				}
			}

			if (!caller_tmem) return resolved.copy(allocator);
			out_heap = resolved.copy(mem);
		};
		defer alloc::free(mem, out_heap);
		return out_heap.copy(allocator);
	$endif
}

fn void? replace_path_atomic(String src, String dst) @local => @pool()
{
	$if env::WIN32:
		WString wsrc = src.to_temp_wstring() ?? INSTALL_FAILED~!;
		WString wdst = dst.to_temp_wstring() ?? INSTALL_FAILED~!;
		if (!win32_move_file_ex_w(wsrc, wdst, WIN32_MOVEFILE_REPLACE_EXISTING)) return INSTALL_FAILED~;
	$else
		if (libc::rename(src.zstr_tcopy(), dst.zstr_tcopy()) != 0) return INSTALL_FAILED~;
	$endif
}

fn void? copy_file_bytes(String src, String dst) @local
{
	File fin = file::open(src, "rb")!;
	defer (void)fin.close();

	File fout = file::open(dst, "wb")!;
	bool closed = false;
	defer if (!closed) (void)fout.close();

	char[32768] buf;
	while (true)
	{
		sz n = fin.read(&buf)!;
		if (n == 0) break;
		io::write_all(&fout, buf[:n])!;
	}
	closed = true;
	fout.close()!;
}

fn void? copy_dir_recursive(String src_dir, String dst_dir) @local => @pool()
{
	Path src_p = path::tnew(src_dir) ?? INSTALL_FAILED~!;
	Path dst_p = path::tnew(dst_dir) ?? INSTALL_FAILED~!;
	(void)path::mkdir(dst_p, recursive: true);

	PathList entries = path::ls(tmem, src_p, recursive: false, relative: true) ?? INSTALL_FAILED~!;
	foreach (entry : entries)
	{
		String name = (String)entry;
		String src_item = (String)(src_p.tappend(name) ?? INSTALL_FAILED~!);
		String dst_item = (String)(dst_p.tappend(name) ?? INSTALL_FAILED~!);
		if (file::is_dir(src_item))
		{
			copy_dir_recursive(src_item, dst_item)!;
		}
		else
		{
			copy_file_bytes(src_item, dst_item)!;
		}
	}
}

fn String join_path_t(String dir, String leaf) @local
{
	if (try p = path::tnew(dir))
	{
		if (try joined = p.tappend(leaf)) return (String)joined;
	}
	return string::tformat("%s/%s", dir, leaf);
}

fn String? locate_bundle_root_t(String extract_dir, String expected_folder) @local
{
	if (expected_folder.len > 0)
	{
		String candidate_dir = join_path_t(extract_dir, expected_folder);
		if (file::is_file(join_path_t(candidate_dir, EXE_NAME))) return candidate_dir;
	}
	if (file::is_file(join_path_t(extract_dir, EXE_NAME))) return extract_dir;

	Path extract_p = path::tnew(extract_dir) ?? INVALID_ARCHIVE~!;
	PathList entries = path::ls(tmem, extract_p, recursive: false, relative: true) ?? INVALID_ARCHIVE~!;
	foreach (entry : entries)
	{
		String sub_dir = join_path_t(extract_dir, (String)entry);
		if (file::is_dir(sub_dir) && file::is_file(join_path_t(sub_dir, EXE_NAME))) return sub_dir;
	}
	return INVALID_ARCHIVE~;
}

fn void? replace_bundle_dir(String src_dir, String exe_dir, String name) @local
{
	String dst_dir = join_path_t(exe_dir, name);
	String new_dir = join_path_t(exe_dir, string::tformat(".kiln-update-%s.new", name));
	String old_dir = join_path_t(exe_dir, string::tformat(".kiln-update-%s.old", name));

	if (try new_p = path::tnew(new_dir))
	{
		if (file::exists(new_dir)) (void)path::rmtree(new_p);
	}
	if (try old_p = path::tnew(old_dir))
	{
		if (file::exists(old_dir)) (void)path::rmtree(old_p);
	}

	if (catch copy_dir_recursive(src_dir, new_dir))
	{
		if (try new_p = path::tnew(new_dir)) (void)path::rmtree(new_p);
		return INSTALL_FAILED~;
	}

	bool had_old = false;
	if (file::exists(dst_dir))
	{
		if (catch replace_path_atomic(dst_dir, old_dir))
		{
			if (try new_p = path::tnew(new_dir)) (void)path::rmtree(new_p);
			return INSTALL_FAILED~;
		}
		had_old = true;
	}

	if (catch replace_path_atomic(new_dir, dst_dir))
	{
		if (had_old) (void)replace_path_atomic(old_dir, dst_dir);
		if (try new_p = path::tnew(new_dir)) (void)path::rmtree(new_p);
		return INSTALL_FAILED~;
	}

	if (had_old)
	{
		if (try old_p = path::tnew(old_dir)) (void)path::rmtree(old_p);
	}
}

<*
 Extract `archive_path` and atomically install the updated binary over `exe_path`.
 When `exe_path` sits inside a release bundle (has `std/` and neither `.git` nor `project.json`),
 companion directories (`std`, `examples`, `docs`) and files (`README.md`, `LICENSE`) are replaced too.

 @param [in] archive_path : "Path to the downloaded release zip archive"
 @param [in] exe_path : "Absolute path to the running kiln executable to replace"
 @param [in] expected_folder : "Expected top-level folder inside the archive, or empty"
 @param [out] updated_bundle_out : "Optional flag set to true when companion bundle files were updated"

 @return? INVALID_ARCHIVE, INSTALL_FAILED
*>
fn void? install_from_archive(
	String archive_path,
	String exe_path,
	String expected_folder,
	bool* updated_bundle_out = null
) => @pool()
{
	String work_dir = archive_path.path_tdirname() ?? INSTALL_FAILED~!;
	String extract_dir = join_path_t(work_dir, "extract");
	Path extract_p = path::tnew(extract_dir) ?? INSTALL_FAILED~!;
	if (file::exists(extract_dir)) (void)path::rmtree(extract_p);
	defer (void)path::rmtree(extract_p);

	ZipArchive archive = zip::open(mem, archive_path, "r") ?? INVALID_ARCHIVE~!;
	defer (void)archive.close();
	if (catch archive.extract(extract_dir)) return INVALID_ARCHIVE~;

	String bundle_root = locate_bundle_root_t(extract_dir, expected_folder)!;
	String src_exe = join_path_t(bundle_root, EXE_NAME);
	long src_size = file::get_size(src_exe) ?? 0;
	if (src_size <= 0) return INVALID_ARCHIVE~;

	String exe_dir = exe_path.path_tdirname() ?? INSTALL_FAILED~!;
	bool is_bundle = file::is_dir(join_path_t(exe_dir, "std"))
		&& !file::exists(join_path_t(exe_dir, ".git"))
		&& !file::exists(join_path_t(exe_dir, "project.json"));

	// Stage beside `exe_path` so rename stays on the same filesystem.
	String new_exe = string::tformat("%s.new", exe_path);
	(void)file::delete(new_exe);
	if (catch copy_file_bytes(src_exe, new_exe))
	{
		(void)file::delete(new_exe);
		return INSTALL_FAILED~;
	}

	$if !env::WIN32:
		if (catch file::chmod(new_exe, USER_READ | USER_WRITE | USER_EXEC | GROUP_READ | GROUP_EXEC | OTHER_READ | OTHER_EXEC))
		{
			(void)file::delete(new_exe);
			return INSTALL_FAILED~;
		}
		if (catch replace_path_atomic(new_exe, exe_path))
		{
			(void)file::delete(new_exe);
			return INSTALL_FAILED~;
		}
	$else
		// Windows blocks overwriting a running executable, but allows renaming it aside.
		String old_exe = string::tformat("%s.old", exe_path);
		(void)file::delete(old_exe);
		bool moved_old = false;
		if (file::exists(exe_path))
		{
			if (catch replace_path_atomic(exe_path, old_exe))
			{
				(void)file::delete(new_exe);
				return INSTALL_FAILED~;
			}
			moved_old = true;
		}
		if (catch replace_path_atomic(new_exe, exe_path))
		{
			if (moved_old) (void)replace_path_atomic(old_exe, exe_path);
			(void)file::delete(new_exe);
			return INSTALL_FAILED~;
		}
		if (moved_old) (void)file::delete(old_exe);
	$endif

	if (is_bundle)
	{
		String[3] dirs = { "std", "examples", "docs" };
		foreach (d : dirs)
		{
			String src_d = join_path_t(bundle_root, d);
			if (!file::is_dir(src_d)) continue;
			replace_bundle_dir(src_d, exe_dir, d)!;
		}

		String[2] files = { "README.md", "LICENSE" };
		foreach (f : files)
		{
			String src_f = join_path_t(bundle_root, f);
			if (!file::is_file(src_f)) continue;
			String new_f = join_path_t(exe_dir, string::tformat(".kiln-update-%s.new", f));
			String dst_f = join_path_t(exe_dir, f);
			(void)file::delete(new_f);
			if (catch copy_file_bytes(src_f, new_f))
			{
				(void)file::delete(new_f);
				return INSTALL_FAILED~;
			}
			if (catch replace_path_atomic(new_f, dst_f))
			{
				(void)file::delete(new_f);
				return INSTALL_FAILED~;
			}
		}
	}

	if (updated_bundle_out != null) *updated_bundle_out = is_bundle;
}

macro void write_arg_err(DString* err_out, String fmt, ...) @local
{
	if (err_out != null)
	{
		err_out.clear();
		err_out.appendf(fmt, ...$vaarg);
	}
	else
	{
		io::eprintfn(fmt, ...$vaarg);
	}
}

<*
 Parse CLI arguments for `kiln update` without reading environment variables.

 @param [in] args : "Subcommand arguments after `update`"
 @param [out] opts : "Parsed options struct"
 @param [out] show_help_out : "Set to true when `-h`/`--help` is passed"
 @param [inout] err_out : "Optional buffer receiving formatted error messages instead of stderr"

 @return? INVALID_REPO, INVALID_TAG
*>
fn void? parse_update_args(String[] args, UpdateOptions* opts, bool* show_help_out, DString* err_out = null)
{
	*opts = {};
	*show_help_out = false;

	for (sz i = 0; i < args.len; i++)
	{
		String arg = args[i];
		if (arg == "-h" || arg == "--help")
		{
			*show_help_out = true;
			return;
		}
		if (arg == "--check")
		{
			opts.check_only = true;
			continue;
		}
		if (arg == "--force")
		{
			opts.force = true;
			continue;
		}
		if (arg == "--version" || arg.starts_with("--version="))
		{
			String val = "";
			if (arg == "--version")
			{
				if (i + 1 >= args.len)
				{
					write_arg_err(err_out, "error: missing value for --version");
					return INVALID_TAG~;
				}
				val = args[++i];
			}
			else
			{
				String prefix = "--version=";
				val = arg.len > prefix.len ? arg[prefix.len..] : "";
			}
			@pool()
			{
				if (catch normalize_release_tag(tmem, val))
				{
					write_arg_err(err_out, "error: invalid release tag '%s'", val);
					return INVALID_TAG~;
				}
			};
			opts.version_tag = val;
			continue;
		}
		if (arg == "--repo" || arg.starts_with("--repo="))
		{
			String val = "";
			if (arg == "--repo")
			{
				if (i + 1 >= args.len)
				{
					write_arg_err(err_out, "error: missing value for --repo");
					return INVALID_REPO~;
				}
				val = args[++i];
			}
			else
			{
				String prefix = "--repo=";
				val = arg.len > prefix.len ? arg[prefix.len..] : "";
			}
			if (catch validate_repo(val))
			{
				write_arg_err(err_out, "error: invalid GitHub repository '%s' (expected OWNER/REPO)", val);
				return INVALID_REPO~;
			}
			opts.repo = val;
			continue;
		}
		write_arg_err(err_out, "error: unknown option for update: '%s'", arg);
		return INVALID_TAG~;
	}
}

fn void report_fetch_error(String label, fault err, String detail) @local
{
	if (err == HTTP_CLIENT_NOT_FOUND)
	{
		io::eprintfn("error: neither 'curl' nor 'wget' was found in PATH");
		return;
	}
	String trimmed = detail.trim();
	if (trimmed.contains("403"))
	{
		io::eprintfn("error: %s failed (GitHub API rate limit or forbidden): %s", label, trimmed);
		return;
	}
	if (trimmed.contains("404"))
	{
		io::eprintfn("error: %s not found: %s", label, trimmed);
		return;
	}
	if (trimmed.len > 0)
	{
		io::eprintfn("error: %s failed: %s", label, trimmed);
	}
	else
	{
		io::eprintfn("error: %s failed: %s", label, err);
	}
}

<*
 Execute the `kiln update` CLI subcommand.

 @param [in] sub_args : "CLI arguments following `update`"
 @param [in] argv0 : "Process `argv[0]` fallback for executable path discovery"

 @return "Exit code (`0` on success, `1` on error)"
*>
fn int run_update_cmd(String[] sub_args, String argv0 = "") => @pool()
{
	UpdateOptions opts;
	bool show_help = false;
	if (catch parse_update_args(sub_args, &opts, &show_help)) return 1;
	if (show_help)
	{
		io::printn(UPDATE_USAGE_TEXT);
		return 0;
	}

	String repo = opts.repo;
	if (repo.len == 0)
	{
		if (try env_repo = env::tget_var("KILN_REPO"))
		{
			if (env_repo.len > 0) repo = env_repo;
		}
	}
	if (repo.len == 0) repo = DEFAULT_REPO;
	if (catch validate_repo(repo))
	{
		io::eprintfn("error: invalid GitHub repository '%s' (expected OWNER/REPO)", repo);
		return 1;
	}

	String? target_bundle = current_target_bundle();
	if (catch target_bundle)
	{
		io::eprintfn("error: no prebuilt release bundle is available for this platform");
		return 1;
	}

	String api_url = "";
	String requested_tag = "";
	if (opts.version_tag.len > 0)
	{
		String? norm = normalize_release_tag(tmem, opts.version_tag);
		if (catch norm)
		{
			io::eprintfn("error: invalid release tag '%s'", opts.version_tag);
			return 1;
		}
		requested_tag = norm;
		api_url = string::tformat("https://api.github.com/repos/%s/releases/tags/%s", repo, requested_tag);
	}
	else
	{
		api_url = string::tformat("https://api.github.com/repos/%s/releases/latest", repo);
	}

	Path? sys_tmp = path::temp_directory(tmem);
	if (catch err = sys_tmp)
	{
		io::eprintfn("error: could not locate temporary directory: %s", err);
		return 1;
	}
	String work_name = string::tformat("kiln-update-%d-%d", current_pid(), (long)time::now());
	String work_dir = join_path_t((String)sys_tmp, work_name);
	Path work_p = path::tnew(work_dir) ?? (Path)"";
	if (((String)work_p).len == 0 || !@ok(path::mkdir(work_p, recursive: true)))
	{
		io::eprintfn("error: could not create temporary directory '%s'", work_dir);
		return 1;
	}
	defer (void)path::rmtree(work_p);

	String json_path = join_path_t(work_dir, "release.json");
	DString err_buf;
	err_buf.tinit(256);
	ReleaseAsset rel;
	defer rel.free();
	bool used_fallback = false;

	if (catch api_err = fetch_url_to_file(api_url, json_path, is_github_api: true, err_out: &err_buf))
	{
		String api_detail = err_buf.str_view();
		bool is_404 = api_detail.contains("404");
		bool is_rate_limited = api_detail.contains("403") || api_detail.contains("429");
		if (api_err != HTTP_CLIENT_NOT_FOUND && !is_404)
		{
			if (requested_tag.len == 0)
			{
				DString fb_err;
				fb_err.tinit(256);
				if (try fb_tag = resolve_latest_tag_via_redirect(tmem, repo, &fb_err))
				{
					rel = build_fallback_release_asset(mem, repo, fb_tag, target_bundle);
					used_fallback = true;
				}
			}
			else if (is_rate_limited)
			{
				rel = build_fallback_release_asset(mem, repo, requested_tag, target_bundle);
				used_fallback = true;
			}
		}
		if (!used_fallback)
		{
			report_fetch_error("checking GitHub release", api_err, api_detail);
			return 1;
		}
	}
	else
	{
		char[]? raw_json = file::load(tmem, json_path);
		if (catch err = raw_json)
		{
			io::eprintfn("error: could not read release metadata: %s", err);
			return 1;
		}

		ReleaseAsset? rel_opt = parse_github_release_json(mem, (String)raw_json, target_bundle);
		if (catch err = rel_opt)
		{
			if (err == ASSET_NOT_FOUND)
			{
				io::eprintfn("error: release has no zip asset matching '%s'", target_bundle);
			}
			else
			{
				io::eprintfn("error: invalid GitHub release metadata: %s", err);
			}
			return 1;
		}
		rel = rel_opt;
	}

	String current_ver = server::KILN_VERSION;
	String target_label = rel.html_url.len > 0 ? rel.html_url : rel.tag_name;
	if (requested_tag.len == 0)
	{
		if (!is_newer_version(current_ver, rel.version) && !opts.force)
		{
			io::printfn("kiln %s is already up to date (latest: %s)", current_ver, rel.tag_name);
			return 0;
		}
		if (opts.check_only)
		{
			io::printfn("update available: kiln %s -> %s (%s)", current_ver, rel.version, target_label);
			return 0;
		}
	}
	else
	{
		if (strip_leading_v(current_ver) == rel.version && !opts.force)
		{
			io::printfn("kiln %s is already at %s", current_ver, rel.tag_name);
			return 0;
		}
		if (opts.check_only)
		{
			io::printfn("release available: kiln %s -> %s (%s)", current_ver, rel.version, target_label);
			return 0;
		}
	}

	String? exe_path = resolve_current_exe_path(mem, argv0);
	if (catch err = exe_path)
	{
		io::eprintfn("error: could not determine running executable path: %s", err);
		return 1;
	}
	defer alloc::free(mem, exe_path);

	$if env::WIN32:
		(void)file::delete(string::tformat("%s.old", exe_path));
	$endif

	if (used_fallback)
	{
		io::eprintfn("note: GitHub API unavailable; resolved %s via redirect fallback (SHA-256 digest unavailable)", rel.tag_name);
	}

	if (rel.size > 0)
	{
		io::printfn("Downloading %s (%d bytes)...", rel.asset_name, rel.size);
	}
	else
	{
		io::printfn("Downloading %s...", rel.asset_name);
	}

	String archive_path = join_path_t(work_dir, rel.asset_name);
	if (catch err = fetch_url_to_file(rel.download_url, archive_path, is_github_api: false, err_out: &err_buf))
	{
		report_fetch_error("downloading release archive", err, err_buf.str_view());
		return 1;
	}

	if (rel.sha256_hex.len == 64)
	{
		if (catch err = verify_file_sha256(archive_path, rel.sha256_hex))
		{
			io::eprintfn("error: SHA-256 verification failed for '%s': %s", rel.asset_name, err);
			return 1;
		}
	}

	String expected_folder = string::tformat("%s-%s", target_bundle, rel.version);
	bool updated_bundle = false;
	if (catch err = install_from_archive(archive_path, exe_path, expected_folder, &updated_bundle))
	{
		$if env::WIN32:
			io::eprintfn("error: failed to install update to '%s': %s", exe_path, err);
		$else
			io::eprintfn("error: failed to install update to '%s' (check directory permissions): %s", exe_path, err);
		$endif
		return 1;
	}

	io::printfn("updated kiln %s -> %s (%s)", current_ver, rel.version, exe_path);
	if (updated_bundle)
	{
		String exe_dir = exe_path.path_tdirname() ?? exe_path;
		io::printfn("  bundle updated: %s (std/, examples/, docs/)", exe_dir);

		String bin_dir = "";
		if (try env_bin = env::tget_var("KILN_BIN_DIR"))
		{
			if (env_bin.len > 0) bin_dir = env_bin;
		}
		if (bin_dir.len == 0)
		{
			if (exe_dir == "/usr/local/share/kiln")
			{
				bin_dir = "/usr/local/bin";
			}
			else if (try home = path::home_directory(tmem))
			{
				bin_dir = join_path_t((String)home, ".local/bin");
			}
		}
		if (bin_dir.len > 0)
		{
			if (try did_refresh = refresh_launcher_in_dir(bin_dir, exe_path))
			{
				if (did_refresh)
				{
					io::printfn("  launcher refreshed: %s", join_path_t(bin_dir, "kiln"));
				}
			}
		}
	}
	return 0;
}
