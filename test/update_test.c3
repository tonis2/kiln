module kiln_update_test @test;

import std::compression::zip;
import std::core::test;
import std::encoding::hex;
import std::hash::sha256;
import std::io::file;
import std::io::path;
import std::time;
import kiln::update;

macro String make_temp_dir(String tag)
{
	Path sys_tmp = path::temp_directory(tmem)!!;
	String name = string::tformat("kiln-update-test-%s-%d", tag, (long)time::now());
	Path p = sys_tmp.tappend(name)!!;
	(void)path::mkdir(p, recursive: true);
	return (String)p;
}

macro String join_t(String dir, String leaf)
{
	return (String)path::tnew(dir)!!.tappend(leaf)!!;
}

fn void test_semver_parse_and_compare()
{
	update::SemVer a = update::parse_semver("0.1.6")!!;
	test::eq(a.major, 0);
	test::eq(a.minor, 1);
	test::eq(a.patch, 6);
	test::eq(a.prerelease, "");

	update::SemVer b = update::parse_semver("v0.1.10")!!;
	test::eq(b.major, 0);
	test::eq(b.minor, 1);
	test::eq(b.patch, 10);

	update::SemVer c = update::parse_semver("V1.2.3-alpha.1+build.99")!!;
	test::eq(c.major, 1);
	test::eq(c.minor, 2);
	test::eq(c.patch, 3);
	test::eq(c.prerelease, "alpha.1");

	test::eq(a.compare(b), -1);
	test::eq(b.compare(a), 1);
	test::eq(a.compare(update::parse_semver("0.1.6")!!), 0);

	update::SemVer dev = update::parse_semver("0.0.0-dev+abc1234")!!;
	update::SemVer alpha1 = update::parse_semver("1.0.0-alpha.1")!!;
	update::SemVer alpha2 = update::parse_semver("1.0.0-alpha.2")!!;
	update::SemVer alpha10 = update::parse_semver("1.0.0-alpha.10")!!;
	update::SemVer beta = update::parse_semver("1.0.0-beta")!!;
	update::SemVer stable = update::parse_semver("1.0.0")!!;

	test::eq(dev.compare(a), -1);
	test::eq(alpha1.compare(alpha2), -1);
	test::eq(alpha2.compare(alpha10), -1);
	test::eq(alpha10.compare(beta), -1);
	test::eq(beta.compare(stable), -1);
	test::eq(stable.compare(beta), 1);

	test::eq(update::is_newer_version("0.1.6", "0.1.7"), true);
	test::eq(update::is_newer_version("0.1.6", "v0.1.6"), false);
	test::eq(update::is_newer_version("0.2.0", "0.1.9"), false);
	test::eq(update::is_newer_version("0.0.0-dev+abc1234", "0.1.6"), true);

	test::@error(update::parse_semver(""), update::INVALID_VERSION);
	test::@error(update::parse_semver("1.2"), update::INVALID_VERSION);
	test::@error(update::parse_semver("1.2.3.4"), update::INVALID_VERSION);
	test::@error(update::parse_semver("1.2.3-"), update::INVALID_VERSION);
	test::@error(update::parse_semver("1.-2.3"), update::INVALID_VERSION);
	test::@error(update::parse_semver("not-a-ver"), update::INVALID_VERSION);
}

fn void test_validate_repo_and_tag() => @pool()
{
	update::validate_repo("tonis2/kiln")!!;
	update::validate_repo("my-org/my_repo.v2")!!;

	test::@error(update::validate_repo(""), update::INVALID_REPO);
	test::@error(update::validate_repo("kiln"), update::INVALID_REPO);
	test::@error(update::validate_repo("a/b/c"), update::INVALID_REPO);
	test::@error(update::validate_repo("../kiln"), update::INVALID_REPO);
	test::@error(update::validate_repo("tonis2/.."), update::INVALID_REPO);
	test::@error(update::validate_repo("tonis2/kiln?x=1"), update::INVALID_REPO);

	test::eq(update::normalize_release_tag(tmem, "0.1.6")!!, "v0.1.6");
	test::eq(update::normalize_release_tag(tmem, "v0.1.6")!!, "v0.1.6");
	test::eq(update::normalize_release_tag(tmem, "V1.0.0-rc.1+123")!!, "v1.0.0-rc.1+123");

	test::@error(update::normalize_release_tag(tmem, ""), update::INVALID_TAG);
	test::@error(update::normalize_release_tag(tmem, "v"), update::INVALID_TAG);
	test::@error(update::normalize_release_tag(tmem, "v0.1..2"), update::INVALID_TAG);
	test::@error(update::normalize_release_tag(tmem, "v0.1.6/extra"), update::INVALID_TAG);
	test::@error(update::normalize_release_tag(tmem, "v0.1.6?x"), update::INVALID_TAG);
}

fn void test_parse_github_release_json()
{
	const String MOCK_JSON = `{
		"tag_name": "v0.1.6",
		"html_url": "https://github.com/tonis2/kiln/releases/tag/v0.1.6",
		"assets": [
			{
				"name": "kiln-linux-x64-0.1.6.zip",
				"size": 3068485,
				"digest": null,
				"browser_download_url": "https://github.com/tonis2/kiln/releases/download/v0.1.6/kiln-linux-x64-0.1.6.zip"
			},
			{
				"name": "kiln-macos-arm64-0.1.6.zip",
				"size": 2896555,
				"digest": "sha256:40DE3D1A995838B6FFB607D91DF0542B7D76DAF8C353B80B5EA357FAE44AA4DA",
				"browser_download_url": "https://github.com/tonis2/kiln/releases/download/v0.1.6/kiln-macos-arm64-0.1.6.zip"
			},
			{
				"name": "kiln-windows-x64-0.1.6.zip",
				"size": 3121801,
				"browser_download_url": "https://github.com/tonis2/kiln/releases/download/v0.1.6/kiln-windows-x64-0.1.6.zip"
			}
		]
	}`;

	update::ReleaseAsset mac = update::parse_github_release_json(mem, MOCK_JSON, "kiln-macos-arm64")!!;
	defer mac.free();
	test::eq(mac.tag_name, "v0.1.6");
	test::eq(mac.version, "0.1.6");
	test::eq(mac.html_url, "https://github.com/tonis2/kiln/releases/tag/v0.1.6");
	test::eq(mac.asset_name, "kiln-macos-arm64-0.1.6.zip");
	test::eq(mac.download_url, "https://github.com/tonis2/kiln/releases/download/v0.1.6/kiln-macos-arm64-0.1.6.zip");
	test::eq(mac.sha256_hex, "40de3d1a995838b6ffb607d91df0542b7d76daf8c353b80b5ea357fae44aa4da");
	test::eq(mac.size, (long)2896555);

	update::ReleaseAsset lin = update::parse_github_release_json(mem, MOCK_JSON, "kiln-linux-x64")!!;
	defer lin.free();
	test::eq(lin.asset_name, "kiln-linux-x64-0.1.6.zip");
	test::eq(lin.sha256_hex, "");
	test::eq(lin.size, (long)3068485);

	update::ReleaseAsset win = update::parse_github_release_json(mem, MOCK_JSON, "kiln-windows-x64")!!;
	defer win.free();
	test::eq(win.asset_name, "kiln-windows-x64-0.1.6.zip");
	test::eq(win.sha256_hex, "");

	test::@error(update::parse_github_release_json(mem, MOCK_JSON, "kiln-freebsd-x64"), update::ASSET_NOT_FOUND);
	test::@error(update::parse_github_release_json(mem, "[]", "kiln-linux-x64"), update::INVALID_RELEASE);
	test::@error(update::parse_github_release_json(mem, "{bad", "kiln-linux-x64"), update::INVALID_RELEASE);

	const String HTTP_JSON = `{
		"tag_name": "v0.1.6",
		"assets": [
			{
				"name": "kiln-linux-x64-0.1.6.zip",
				"browser_download_url": "http://example.com/kiln-linux-x64-0.1.6.zip"
			}
		]
	}`;
	test::@error(update::parse_github_release_json(mem, HTTP_JSON, "kiln-linux-x64"), update::INVALID_RELEASE);
}

fn void test_verify_file_sha256() => @pool()
{
	String dir = make_temp_dir("sha256");
	defer (void)path::rmtree(path::tnew(dir)!!);

	String fpath = join_t(dir, "payload.bin");
	String payload = "kiln-update-sha256-payload";
	file::save(fpath, payload)!!;

	char[sha256::HASH_SIZE] digest = sha256::hash(payload);
	String lower_hex = hex::tencode(&digest);
	String upper_hex = lower_hex.to_upper_tcopy();

	update::verify_file_sha256(fpath, lower_hex)!!;
	update::verify_file_sha256(fpath, upper_hex)!!;

	String wrong = "0000000000000000000000000000000000000000000000000000000000000000";
	test::@error(update::verify_file_sha256(fpath, wrong), update::CHECKSUM_MISMATCH);
	test::@error(update::verify_file_sha256(fpath, "abcd"), update::CHECKSUM_MISMATCH);
}

fn void test_install_from_archive_bundle_and_standalone() => @pool()
{
	String root = make_temp_dir("install");
	defer (void)path::rmtree(path::tnew(root)!!);

	String archive_path = join_t(root, "kiln-test-0.2.0.zip");
	{
		ZipArchive zw = zip::open(mem, archive_path, "w")!!;
		zw.write_file(string::tformat("kiln-test-0.2.0/%s", update::EXE_NAME), "NEW_BINARY_DATA")!!;
		zw.write_file("kiln-test-0.2.0/std/new_lib.kiln", "// new std lib")!!;
		zw.write_file("kiln-test-0.2.0/docs/guide.md", "# Updated Guide")!!;
		zw.write_file("kiln-test-0.2.0/README.md", "# Updated README")!!;
		zw.close()!!;
	}

	// Bundle installation updates binary and companion dirs/files while preserving unrelated files.
	String bundle_dir = join_t(root, "bundle");
	String bundle_std = join_t(bundle_dir, "std");
	(void)path::mkdir(path::tnew(bundle_std)!!, recursive: true);
	String bundle_exe = join_t(bundle_dir, update::EXE_NAME);
	file::save(bundle_exe, "OLD_BINARY_DATA")!!;
	file::save(join_t(bundle_std, "old_lib.kiln"), "// old std lib")!!;
	file::save(join_t(bundle_dir, "user_notes.txt"), "keep me")!!;

	bool updated_bundle = false;
	update::install_from_archive(archive_path, bundle_exe, "kiln-test-0.2.0", &updated_bundle)!!;
	test::eq(updated_bundle, true);
	test::eq((String)file::load(tmem, bundle_exe)!!, "NEW_BINARY_DATA");
	test::eq((String)file::load(tmem, join_t(bundle_std, "new_lib.kiln"))!!, "// new std lib");
	test::eq(file::exists(join_t(bundle_std, "old_lib.kiln")), false);
	test::eq((String)file::load(tmem, join_t(bundle_dir, "docs/guide.md"))!!, "# Updated Guide");
	test::eq((String)file::load(tmem, join_t(bundle_dir, "README.md"))!!, "# Updated README");
	test::eq((String)file::load(tmem, join_t(bundle_dir, "user_notes.txt"))!!, "keep me");

	// Standalone binary directory updates only the executable.
	String solo_dir = join_t(root, "solo");
	(void)path::mkdir(path::tnew(solo_dir)!!, recursive: true);
	String solo_exe = join_t(solo_dir, update::EXE_NAME);
	file::save(solo_exe, "OLD_SOLO")!!;

	updated_bundle = true;
	update::install_from_archive(archive_path, solo_exe, "kiln-test-0.2.0", &updated_bundle)!!;
	test::eq(updated_bundle, false);
	test::eq((String)file::load(tmem, solo_exe)!!, "NEW_BINARY_DATA");
	test::eq(file::exists(join_t(solo_dir, "std")), false);
	test::eq(file::exists(join_t(solo_dir, "docs")), false);
	test::eq(file::exists(join_t(solo_dir, "README.md")), false);
}

fn void test_parse_update_args() => @pool()
{
	update::UpdateOptions opts;
	bool help = false;
	DString err;
	err.tinit(64);

	String[] a1 = { "--check", "--force", "--version", "v0.1.6", "--repo", "foo/bar" };
	update::parse_update_args(a1, &opts, &help, &err)!!;
	test::eq(help, false);
	test::eq(opts.check_only, true);
	test::eq(opts.force, true);
	test::eq(opts.version_tag, "v0.1.6");
	test::eq(opts.repo, "foo/bar");

	String[] a2 = { "--version=0.1.6", "--repo=tonis2/kiln" };
	update::parse_update_args(a2, &opts, &help, &err)!!;
	test::eq(opts.check_only, false);
	test::eq(opts.force, false);
	test::eq(opts.version_tag, "0.1.6");
	test::eq(opts.repo, "tonis2/kiln");

	String[] a_help = { "-h" };
	update::parse_update_args(a_help, &opts, &help, &err)!!;
	test::eq(help, true);

	String[] a_help2 = { "--help" };
	update::parse_update_args(a_help2, &opts, &help, &err)!!;
	test::eq(help, true);

	String[] a_unknown = { "--nope" };
	test::@error(update::parse_update_args(a_unknown, &opts, &help, &err), update::INVALID_TAG);

	String[] a_missing_ver = { "--version" };
	test::@error(update::parse_update_args(a_missing_ver, &opts, &help, &err), update::INVALID_TAG);

	String[] a_bad_repo = { "--repo", "../bad" };
	test::@error(update::parse_update_args(a_bad_repo, &opts, &help, &err), update::INVALID_REPO);
}

fn void test_parse_release_tag_from_redirect_url()
{
	test::eq(
		update::parse_release_tag_from_redirect_url("https://github.com/tonis2/kiln/releases/tag/v0.1.6")!!,
		"v0.1.6"
	);
	test::eq(
		update::parse_release_tag_from_redirect_url("https://github.com/tonis2/kiln/releases/tag/v0.2.0-rc.1?foo=1#top")!!,
		"v0.2.0-rc.1"
	);
	test::eq(
		update::parse_release_tag_from_redirect_url("  https://github.com/tonis2/kiln/releases/tag/v0.1.7/extra  ")!!,
		"v0.1.7"
	);

	test::@error(
		update::parse_release_tag_from_redirect_url("http://github.com/tonis2/kiln/releases/tag/v0.1.6"),
		update::INVALID_RELEASE
	);
	test::@error(
		update::parse_release_tag_from_redirect_url("https://github.com/tonis2/kiln/releases/latest"),
		update::INVALID_RELEASE
	);
	test::@error(
		update::parse_release_tag_from_redirect_url("https://github.com/tonis2/kiln/releases/tag/"),
		update::INVALID_RELEASE
	);
	test::@error(
		update::parse_release_tag_from_redirect_url("https://github.com/tonis2/kiln/releases/tag/v0.1..2"),
		update::INVALID_RELEASE
	);
	test::@error(
		update::parse_release_tag_from_redirect_url("https://github.com/tonis2/kiln/releases/tag/v0.1%20bad"),
		update::INVALID_RELEASE
	);
}

fn void test_build_fallback_release_asset()
{
	update::ReleaseAsset rel = update::build_fallback_release_asset(
		mem,
		"tonis2/kiln",
		"v0.1.6",
		"kiln-macos-arm64"
	);
	defer rel.free();

	test::eq(rel.tag_name, "v0.1.6");
	test::eq(rel.version, "0.1.6");
	test::eq(rel.html_url, "https://github.com/tonis2/kiln/releases/tag/v0.1.6");
	test::eq(rel.asset_name, "kiln-macos-arm64-0.1.6.zip");
	test::eq(rel.download_url, "https://github.com/tonis2/kiln/releases/download/v0.1.6/kiln-macos-arm64-0.1.6.zip");
	test::eq(rel.sha256_hex, "");
	test::eq(rel.size, (long)0);
}

fn void test_refresh_launcher_in_dir() => @pool()
{
	String root = make_temp_dir("launcher");
	defer (void)path::rmtree(path::tnew(root)!!);

	String bundle_dir = join_t(root, "bundle");
	String bin_dir = join_t(root, "bin");
	(void)path::mkdir(path::tnew(bundle_dir)!!, recursive: true);
	(void)path::mkdir(path::tnew(bin_dir)!!, recursive: true);

	String exe_path = join_t(bundle_dir, update::EXE_NAME);
	String std_dir = join_t(bundle_dir, "std");
	String sh_path = join_t(bin_dir, "kiln");
	String cmd_path = join_t(bin_dir, "kiln.cmd");

	// Custom unrelated wrappers must stay untouched.
	String custom_sh = string::tformat("#!/bin/sh\necho custom\n");
	file::save(sh_path, custom_sh)!!;
	String custom_cmd = "@echo off\r\necho custom\r\n";
	file::save(cmd_path, custom_cmd)!!;

	test::eq(update::refresh_launcher_in_dir(bin_dir, exe_path)!!, false);
	test::eq((String)file::load(tmem, sh_path)!!, custom_sh);
	test::eq((String)file::load(tmem, cmd_path)!!, custom_cmd);

	// Old install.sh-style wrappers referencing KILN_STD_DIR and exe_path are refreshed.
	String old_sh = string::tformat("#!/bin/sh\nKILN_STD_DIR='%s'\nexport KILN_STD_DIR\nexec '%s' \"$@\"\n", std_dir, exe_path);
	file::save(sh_path, old_sh)!!;
	String old_cmd = string::tformat("@echo off\r\nset KILN_STD_DIR=%s\r\n\"%s\" %%*\r\n", std_dir, exe_path);
	file::save(cmd_path, old_cmd)!!;

	test::eq(update::refresh_launcher_in_dir(bin_dir, exe_path)!!, true);

	String new_sh = (String)file::load(tmem, sh_path)!!;
	test::eq(new_sh.starts_with("#!/bin/sh\nif [ -z \"${KILN_STD_DIR:-}\" ]; then\n"), true);
	test::eq(new_sh.contains(string::tformat("KILN_STD_DIR='%s'", std_dir)), true);
	test::eq(new_sh.contains(string::tformat("exec '%s' \"$@\"", exe_path)), true);

	String new_cmd = (String)file::load(tmem, cmd_path)!!;
	test::eq(new_cmd, string::tformat("@echo off\r\nif \"%%KILN_STD_DIR%%\"==\"\" set \"KILN_STD_DIR=%s\"\r\n\"%s\" %%*\r\n", std_dir, exe_path));
}
