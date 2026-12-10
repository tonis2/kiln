#!/bin/sh
# Install (or uninstall) prebuilt kiln releases from GitHub.
#
# Usage:
#   curl -fsSL https://raw.githubusercontent.com/tonis2/kiln/main/install.sh | sh
#   curl -fsSL https://raw.githubusercontent.com/tonis2/kiln/main/install.sh | sh -s -- --version v0.1.0
#   curl -fsSL https://raw.githubusercontent.com/tonis2/kiln/main/install.sh | sh -s -- --uninstall
#
# Environment overrides:
#   KILN_VERSION      Release tag to install (default: latest)
#   KILN_BIN_DIR      Directory for the `kiln` launcher (default: ~/.local/bin, or /usr/local/bin as root)
#   KILN_INSTALL_DIR  Directory for the kiln bundle (default: ${XDG_DATA_HOME:-~/.local/share}/kiln, or /usr/local/share/kiln as root)
#   KILN_REPO         GitHub owner/repo (default: tonis2/kiln)

set -eu

DEFAULT_REPO="tonis2/kiln"

TMP_DIR=""
STAGE_DIR=""
BACKUP_DIR=""

say() {
	printf '%s\n' "$*"
}

err() {
	printf 'error: %s\n' "$*" >&2
}

die() {
	err "$*"
	exit 1
}

cleanup() {
	if [ -n "$TMP_DIR" ] && [ -d "$TMP_DIR" ]; then
		rm -rf "$TMP_DIR"
	fi
	if [ -n "$STAGE_DIR" ] && [ -d "$STAGE_DIR" ]; then
		rm -rf "$STAGE_DIR"
	fi
	if [ -n "$BACKUP_DIR" ] && [ -e "$BACKUP_DIR" ] && [ ! -e "${INSTALL_DIR:-}" ]; then
		mv "$BACKUP_DIR" "$INSTALL_DIR" 2>/dev/null || true
	fi
}

trap cleanup EXIT INT TERM HUP

usage() {
	cat <<'EOF'
Install prebuilt kiln releases from GitHub.

Usage:
  install.sh [options]

Options:
  -v, --version <tag>       Release tag to install (default: latest, e.g. v0.1.0)
      --bin-dir <dir>       Directory for the `kiln` command
                            (default: ~/.local/bin, or /usr/local/bin when root)
      --install-dir <dir>   Directory for the kiln bundle (binary, std/, examples/, docs/)
                            (default: ${XDG_DATA_HOME:-~/.local/share}/kiln, or /usr/local/share/kiln when root)
      --repo <owner/repo>   GitHub repository (default: tonis2/kiln)
      --uninstall           Remove installed kiln launcher and bundle
  -h, --help                Show this help text

Environment variables:
  KILN_VERSION, KILN_BIN_DIR, KILN_INSTALL_DIR, KILN_REPO
EOF
}

have() {
	command -v "$1" >/dev/null 2>&1
}

# POSIX single-quote a string so it can be safely embedded in a generated sh script.
sh_quote() {
	printf "'%s'" "$(printf '%s' "$1" | sed "s/'/'\\\\''/g")"
}

# Strip trailing slashes (except root "/").
strip_trailing_slash() {
	_p="$1"
	while [ "$_p" != "/" ]; do
		case "$_p" in
			*/) _p="${_p%/}" ;;
			*) break ;;
		esac
	done
	printf '%s' "$_p"
}

# Convert a relative path to an absolute path without requiring it to exist yet.
to_abs_path() {
	_p="$(strip_trailing_slash "$1")"
	case "$_p" in
		/*|[A-Za-z]:/*|[A-Za-z]:\\*) printf '%s' "$_p" ;;
		*) printf '%s/%s' "$(strip_trailing_slash "$(pwd)")" "$_p" ;;
	esac
}

check_safe_dir() {
	_d="$1"
	_label="$2"
	case "$_d" in
		""|"/"|"."|".."|"${HOME:-}"|"${HOME:-}/")
			die "Refusing unsafe ${_label}: '${_d}'"
			;;
	esac
}

detect_target() {
	_os_raw="$(uname -s 2>/dev/null || printf 'unknown')"
	_arch_raw="$(uname -m 2>/dev/null || printf 'unknown')"

	case "$_os_raw" in
		Linux)                  OS="linux" ;;
		Darwin)                 OS="macos" ;;
		MINGW*|MSYS*|CYGWIN*)   OS="windows" ;;
		*)
			die "Unsupported operating system: ${_os_raw}. Prebuilt bundles are available for macOS (arm64), Linux (x64), and Windows (x64)."
			;;
	esac

	case "$_arch_raw" in
		x86_64|amd64|x64)  ARCH="x64" ;;
		arm64|aarch64)     ARCH="arm64" ;;
		*)
			die "Unsupported CPU architecture: ${_arch_raw}. Prebuilt bundles are available for macOS (arm64), Linux (x64), and Windows (x64)."
			;;
	esac

	# Detect Apple Silicon running under a Rosetta 2 shell.
	if [ "$OS" = "macos" ] && [ "$ARCH" = "x64" ]; then
		if [ "$(sysctl -n sysctl.proc_translated 2>/dev/null || printf '0')" = "1" ]; then
			ARCH="arm64"
		fi
	fi

	TARGET="${OS}-${ARCH}"
	case "$TARGET" in
		macos-arm64)
			BUNDLE="kiln-macos-arm64"
			EXE_NAME="kiln"
			;;
		linux-x64)
			BUNDLE="kiln-linux-x64"
			EXE_NAME="kiln"
			;;
		windows-x64)
			BUNDLE="kiln-windows-x64"
			EXE_NAME="kiln.exe"
			;;
		*)
			die "No prebuilt release for ${TARGET}. Supported targets: macos-arm64, linux-x64, windows-x64. Build from source with c3c 0.8.6+: https://github.com/${REPO}"
			;;
	esac
}

download_file() {
	_url="$1"
	_dest="$2"
	if have curl; then
		curl -fsSL --retry 3 -o "$_dest" "$_url"
	elif have wget; then
		wget -qO "$_dest" "$_url"
	else
		die "Neither 'curl' nor 'wget' was found in PATH. Please install one and retry."
	fi
}

fetch_text() {
	_url="$1"
	if have curl; then
		curl -fsSL "$_url"
	elif have wget; then
		wget -qO- "$_url"
	else
		die "Neither 'curl' nor 'wget' was found in PATH. Please install one and retry."
	fi
}

resolve_version() {
	_req="$1"
	if [ "$_req" = "latest" ]; then
		TAG=""
		# Resolve via GitHub's /releases/latest redirect first to avoid API rate limits.
		if have curl; then
			_final_url="$(curl -fsSLI -o /dev/null -w '%{url_effective}' "https://github.com/${REPO}/releases/latest" 2>/dev/null || true)"
			case "$_final_url" in
				*/releases/tag/*)
					TAG="${_final_url##*/releases/tag/}"
					TAG="${TAG%%\?*}"
					TAG="${TAG%%#*}"
					TAG="${TAG%%/*}"
					;;
			esac
		fi
		# Fallback to GitHub Releases API (e.g. when only wget is installed).
		if [ -z "$TAG" ]; then
			_json="$(fetch_text "https://api.github.com/repos/${REPO}/releases/latest" 2>/dev/null || true)"
			TAG="$(printf '%s\n' "$_json" | sed -n 's/.*"tag_name"[[:space:]]*:[[:space:]]*"\([^"]*\)".*/\1/p' | head -n 1)"
		fi
		if [ -z "$TAG" ]; then
			die "Could not resolve the latest release for ${REPO}. Check https://github.com/${REPO}/releases"
		fi
	else
		case "$_req" in
			v*) TAG="$_req" ;;
			*)  TAG="v$_req" ;;
		esac
	fi

	case "$TAG" in
		""|*[!A-Za-z0-9._+-]*)
			die "Invalid release tag: '${TAG}'"
			;;
	esac

	case "$TAG" in
		v*) VER="${TAG#v}" ;;
		*)  VER="$TAG" ;;
	esac
}

extract_zip() {
	_archive="$1"
	_dest="$2"
	mkdir -p "$_dest"

	if have unzip; then
		unzip -q "$_archive" -d "$_dest"
	elif have bsdtar; then
		bsdtar -xf "$_archive" -C "$_dest"
	elif have tar && tar --version 2>/dev/null | grep -qi bsdtar; then
		tar -xf "$_archive" -C "$_dest"
	elif have python3; then
		python3 -c 'import sys, zipfile; zipfile.ZipFile(sys.argv[1]).extractall(sys.argv[2])' "$_archive" "$_dest"
	elif [ -x "/c/Windows/System32/tar.exe" ]; then
		/c/Windows/System32/tar.exe -xf "$_archive" -C "$_dest"
	else
		die "No zip extractor found (tried unzip, bsdtar, python3). Please install 'unzip' and retry."
	fi
}

write_launchers() {
	_bin_dir="$1"
	_install_dir="$2"
	_exe_name="$3"

	mkdir -p "$_bin_dir"

	_std_dir="${_install_dir}/std"
	_exe_path="${_install_dir}/${_exe_name}"
	_std_env="$_std_dir"
	if [ "$OS" = "windows" ] && have cygpath; then
		_std_env="$(cygpath -w "$_std_dir")"
	fi

	_q_std="$(sh_quote "$_std_env")"
	_q_exe="$(sh_quote "$_exe_path")"

	_tmp_launcher="${_bin_dir}/.kiln.tmp.$$"
	cat >"$_tmp_launcher" <<EOF
#!/bin/sh
if [ -z "\${KILN_STD_DIR:-}" ]; then
	KILN_STD_DIR=${_q_std}
	export KILN_STD_DIR
fi
exec ${_q_exe} "\$@"
EOF
	chmod +x "$_tmp_launcher"
	mv -f "$_tmp_launcher" "${_bin_dir}/kiln"

	# On Windows (Git Bash / MSYS2 / Cygwin), also emit kiln.cmd for PowerShell & cmd.exe.
	if [ "$OS" = "windows" ]; then
		_win_std="$_std_env"
		_win_exe="$_exe_path"
		if have cygpath; then
			_win_exe="$(cygpath -w "$_exe_path")"
		fi
		_tmp_cmd="${_bin_dir}/.kiln.cmd.tmp.$$"
		printf '@echo off\r\nif "%%KILN_STD_DIR%%"=="" set "KILN_STD_DIR=%s"\r\n"%s" %%*\r\n' "$_win_std" "$_win_exe" >"$_tmp_cmd"
		mv -f "$_tmp_cmd" "${_bin_dir}/kiln.cmd"
	fi
}

print_path_hint() {
	_bin_dir="$1"
	case ":${PATH:-}:" in
		*":${_bin_dir}:"*)
			return 0
			;;
	esac

	say ""
	say "Note: ${_bin_dir} is not currently in your PATH."
	_shell_name="$(basename "${SHELL:-sh}")"
	case "$_shell_name" in
		zsh)
			say "Add it to your shell profile (~/.zshrc):"
			say "  echo 'export PATH=\"${_bin_dir}:\$PATH\"' >> ~/.zshrc && . ~/.zshrc"
			;;
		bash)
			say "Add it to your shell profile (~/.bashrc):"
			say "  echo 'export PATH=\"${_bin_dir}:\$PATH\"' >> ~/.bashrc && . ~/.bashrc"
			;;
		fish)
			say "Add it to your fish PATH:"
			say "  fish_add_path \"${_bin_dir}\""
			;;
		*)
			say "Add it to your PATH:"
			say "  export PATH=\"${_bin_dir}:\$PATH\""
			;;
	esac
}

do_uninstall() {
	check_safe_dir "$INSTALL_DIR" "install directory"
	_removed=0

	if [ -f "${BIN_DIR}/kiln" ] || [ -L "${BIN_DIR}/kiln" ]; then
		rm -f "${BIN_DIR}/kiln"
		say "Removed ${BIN_DIR}/kiln"
		_removed=1
	fi
	if [ -f "${BIN_DIR}/kiln.cmd" ]; then
		rm -f "${BIN_DIR}/kiln.cmd"
		say "Removed ${BIN_DIR}/kiln.cmd"
		_removed=1
	fi
	if [ -d "$INSTALL_DIR" ]; then
		rm -rf "$INSTALL_DIR"
		say "Removed ${INSTALL_DIR}"
		_removed=1
	fi

	if [ "$_removed" -eq 0 ]; then
		say "kiln was not found in ${BIN_DIR} or ${INSTALL_DIR}."
	else
		say "kiln has been uninstalled."
	fi
}

main() {
	REPO="${KILN_REPO:-$DEFAULT_REPO}"
	VERSION="${KILN_VERSION:-latest}"
	BIN_DIR="${KILN_BIN_DIR:-}"
	INSTALL_DIR="${KILN_INSTALL_DIR:-}"
	ACTION="install"

	while [ "$#" -gt 0 ]; do
		case "$1" in
			-v|--version)
				[ "$#" -ge 2 ] || die "Missing argument for $1"
				VERSION="$2"
				shift 2
				;;
			--version=*)
				VERSION="${1#*=}"
				shift
				;;
			--bin-dir)
				[ "$#" -ge 2 ] || die "Missing argument for $1"
				BIN_DIR="$2"
				shift 2
				;;
			--bin-dir=*)
				BIN_DIR="${1#*=}"
				shift
				;;
			--install-dir)
				[ "$#" -ge 2 ] || die "Missing argument for $1"
				INSTALL_DIR="$2"
				shift 2
				;;
			--install-dir=*)
				INSTALL_DIR="${1#*=}"
				shift
				;;
			--repo)
				[ "$#" -ge 2 ] || die "Missing argument for $1"
				REPO="$2"
				shift 2
				;;
			--repo=*)
				REPO="${1#*=}"
				shift
				;;
			--uninstall)
				ACTION="uninstall"
				shift
				;;
			-h|--help)
				usage
				exit 0
				;;
			*)
				die "Unknown option: $1 (run with --help for usage)"
				;;
		esac
	done

	_is_root=0
	if have id && [ "$(id -u)" -eq 0 ]; then
		_is_root=1
	fi

	if [ -z "$BIN_DIR" ]; then
		if [ "$_is_root" -eq 1 ]; then
			BIN_DIR="/usr/local/bin"
		else
			[ -n "${HOME:-}" ] || die "HOME is not set; pass --bin-dir explicitly."
			BIN_DIR="${HOME}/.local/bin"
		fi
	fi

	if [ -z "$INSTALL_DIR" ]; then
		if [ "$_is_root" -eq 1 ]; then
			INSTALL_DIR="/usr/local/share/kiln"
		else
			[ -n "${HOME:-}" ] || die "HOME is not set; pass --install-dir explicitly."
			INSTALL_DIR="${XDG_DATA_HOME:-${HOME}/.local/share}/kiln"
		fi
	fi

	BIN_DIR="$(to_abs_path "$BIN_DIR")"
	INSTALL_DIR="$(to_abs_path "$INSTALL_DIR")"

	if [ "$ACTION" = "uninstall" ]; then
		do_uninstall
		exit 0
	fi

	check_safe_dir "$INSTALL_DIR" "install directory"
	detect_target
	resolve_version "$VERSION"

	ASSET_NAME="${BUNDLE}-${VER}.zip"
	DOWNLOAD_URL="https://github.com/${REPO}/releases/download/${TAG}/${ASSET_NAME}"

	say "Installing kiln ${TAG} (${TARGET})..."

	_tmp_root="$(strip_trailing_slash "${TMPDIR:-/tmp}")"
	TMP_DIR="$(mktemp -d "${_tmp_root}/kiln-install.XXXXXX")"
	ARCHIVE_PATH="${TMP_DIR}/${ASSET_NAME}"

	say "Downloading ${DOWNLOAD_URL}"
	if ! download_file "$DOWNLOAD_URL" "$ARCHIVE_PATH"; then
		die "Download failed for ${DOWNLOAD_URL}. Verify that release ${TAG} includes ${ASSET_NAME}."
	fi

	EXTRACT_DIR="${TMP_DIR}/extract"
	extract_zip "$ARCHIVE_PATH" "$EXTRACT_DIR"

	SRC_DIR="${EXTRACT_DIR}/${BUNDLE}-${VER}"
	if [ ! -f "${SRC_DIR}/${EXE_NAME}" ]; then
		# Fallback if archive folder naming ever differs from asset stem.
		_found_exe="$(find "$EXTRACT_DIR" -maxdepth 3 -type f -name "$EXE_NAME" | head -n 1 || true)"
		[ -n "$_found_exe" ] || die "Downloaded archive did not contain '${EXE_NAME}'."
		SRC_DIR="$(dirname "$_found_exe")"
	fi
	[ -d "${SRC_DIR}/std" ] || die "Downloaded archive is missing the std/ library directory."

	_install_parent="$(dirname "$INSTALL_DIR")"
	mkdir -p "$_install_parent"
	_install_parent="$(cd "$_install_parent" && pwd)"
	INSTALL_DIR="${_install_parent}/$(basename "$INSTALL_DIR")"
	check_safe_dir "$INSTALL_DIR" "install directory"

	mkdir -p "$BIN_DIR"
	BIN_DIR="$(cd "$BIN_DIR" && pwd)"

	STAGE_DIR="${_install_parent}/.kiln-install.$$"
	rm -rf "$STAGE_DIR"
	mkdir -p "$STAGE_DIR"
	cp -Rp "${SRC_DIR}/." "$STAGE_DIR/"
	chmod +x "${STAGE_DIR}/${EXE_NAME}"

	BACKUP_DIR=""
	if [ -e "$INSTALL_DIR" ]; then
		BACKUP_DIR="${_install_parent}/.kiln-backup.$$"
		rm -rf "$BACKUP_DIR"
		mv "$INSTALL_DIR" "$BACKUP_DIR"
	fi
	if ! mv "$STAGE_DIR" "$INSTALL_DIR"; then
		if [ -n "$BACKUP_DIR" ] && [ -e "$BACKUP_DIR" ]; then
			mv "$BACKUP_DIR" "$INSTALL_DIR" || true
		fi
		die "Failed to install kiln bundle into ${INSTALL_DIR}"
	fi
	STAGE_DIR=""
	if [ -n "$BACKUP_DIR" ]; then
		rm -rf "$BACKUP_DIR"
		BACKUP_DIR=""
	fi

	write_launchers "$BIN_DIR" "$INSTALL_DIR" "$EXE_NAME"

	INSTALLED_VER="$("${BIN_DIR}/kiln" --version 2>/dev/null || true)"
	say ""
	if [ -n "$INSTALLED_VER" ]; then
		say "Installed ${INSTALLED_VER} successfully!"
	else
		say "Installed kiln ${TAG} successfully!"
	fi
	say "  Command:  ${BIN_DIR}/kiln"
	say "  Bundle:   ${INSTALL_DIR} (std/, examples/, docs/)"

	print_path_hint "$BIN_DIR"
	say ""
	say "Try: kiln --help"
}

main "$@"
