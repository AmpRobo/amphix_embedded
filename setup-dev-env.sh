#!/usr/bin/env bash
# Set up the development environment of this repository (Zephyr firmware).
#
# Usage: ./setup-dev-env.sh <command> [options]   (see --help)
#
# Commands:
#   zephyr-setup   Install the Zephyr workspace, west modules and SDK:
#                  apt deps (optional), venv (west), clone/update the repos
#                  in REPOS below (latest Zephyr release), west init/update, Zephyr Python
#                  requirements, west zephyr-export, latest sdk-ng SDK (or --sdk-version),
#                  checksum verify (archive deleted after extraction), then
#                  <workspace>/env.sh. Linux + apt only.
#   zephyr-update  Switch an installed workspace to the latest Zephyr release
#                  (highest vX.Y.Z tag), then west update, Python requirements,
#                  and a new SDK only if the release needs one.
#
# Safe to re-run.

# --- AmphiX Forge Provision form ---------------------------------------------
# @title       amphix_embedded development environment
# @description Installs the Zephyr workspace, west modules and Zephyr SDK for this repository (Linux + apt).
# @description apt uses sudo: the app asks for the password. Afterwards run: source .venv/bin/activate && source zephyr_sdk/env.sh
#
# @command zephyr-setup "Install Zephyr workspace + SDK" -- Venv, west workspace, Zephyr requirements, SDK and zephyr_sdk/env.sh
# @command zephyr-update "Update Zephyr to the latest release" -- Switches the installed workspace to the newest vX.Y.Z tag and updates modules, Python requirements and, if needed, the SDK
#
# @option check         bool   "Only check"             false        for:zephyr-update arg:--check -- Show the installed and the latest version, change nothing
# @option skip_apt      bool   "Skip apt packages"      false        for:zephyr-setup arg:--skip-apt -- Use when the system dependencies are already installed (no sudo needed)
# @option zephyr_ref    string "Zephyr git ref"                      for:zephyr-setup arg:--zephyr-ref -- Branch or tag, e.g. main or v4.3.0; empty = version in REPOS in this script (latest release)
# @option sdk_version   string "Zephyr SDK version"                  for:zephyr-setup arg:--sdk-version -- e.g. 0.17.0; empty = latest sdk-ng release on GitHub
# @option workspace_dir string "Workspace directory"    zephyr_sdk    for:zephyr-setup|zephyr-update arg:--workspace-dir -- Relative to the repository root
# @option venv_dir      string "Python venv directory"  .venv        for:zephyr-setup|zephyr-update arg:--venv-dir -- Relative to the repository root

set -Eeuo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# ------------------------------------------------------------------ settings

# Version control of the external repositories, cloned into the workspace.
# One entry per repository: "name|url|version|path"
#   version  branch or tag (e.g. main, v4.3.0), or 'latest' for the latest release
#            (highest vX.Y.Z tag); --zephyr-ref overrides it for zephyr
#   path     relative to the workspace directory
# The 'zephyr' entry is required.
REPOS=(
  "zephyr|https://github.com/zephyrproject-rtos/zephyr.git|latest|zephyr"
)

DEFAULT_WORKSPACE_DIR="zephyr_sdk"
DEFAULT_VENV_DIR=".venv"
DEFAULT_BOARD="xiao_rp2350/rp2350a/m33_0"
DEFAULT_APP_PATH="firmware/app/asr_sdm_screw_unit"
DEFAULT_APP_BUILD_PATH="build/asr_sdm_screw_unit"
SDK_RELEASE_BASE="https://github.com/zephyrproject-rtos/sdk-ng/releases/download"
SDK_NG_API_LATEST="https://api.github.com/repos/zephyrproject-rtos/sdk-ng/releases/latest"
SDK_ARCHIVE_SUFFIX="_linux-x86_64_gnu.tar.xz"
SDK_TOOLCHAIN="arm-zephyr-eabi"
HTTP_TIMEOUT_SEC=120

APT_PACKAGES=(
  git
  cmake
  ninja-build
  gperf
  ccache
  dfu-util
  device-tree-compiler
  wget
  curl
  xz-utils
  file
  make
  gcc
  # gcc-multilib/g++-multilib are left out on purpose: on Ubuntu they conflict
  # with cross compilers (gcc-aarch64-linux-gnu etc.), and apt would remove
  # those. They are only needed for 32-bit native_sim builds; use
  # native_sim/native/64 instead, or install them by hand.
  libsdl2-dev
  libmagic1
  python3-dev
  python3-pip
  python3-setuptools
  python3-tk
  python3-wheel
  python3-venv
)

# ------------------------------------------------------------------ output

if [[ -t 1 ]]; then
  C_BLUE=$'\033[1;34m' C_GREEN=$'\033[1;32m' C_YELLOW=$'\033[1;33m' C_RED=$'\033[1;31m' C_OFF=$'\033[0m'
else
  C_BLUE='' C_GREEN='' C_YELLOW='' C_RED='' C_OFF=''
fi
step() { printf '\n%s==>%s %s\n' "$C_BLUE" "$C_OFF" "$*"; }
ok()   { printf '%s  ✓%s %s\n' "$C_GREEN" "$C_OFF" "$*"; }
warn() { printf '%s  !%s %s\n' "$C_YELLOW" "$C_OFF" "$*" >&2; }
die()  { printf '%s  ✗%s %s\n' "$C_RED" "$C_OFF" "$*" >&2; exit 1; }

trap 'die "Failed at line $LINENO: $BASH_COMMAND"' ERR

# Print a command (shell-quoted, like the Python installer did), then run it.
run() {
  printf '+'
  printf ' %q' "$@"
  printf '\n'
  "$@"
}

# Run a command in another directory without changing ours.
run_in() {
  local dir="$1"
  shift
  printf '+'
  printf ' %q' "$@"
  printf ' (cwd=%s)\n' "$dir"
  # No ERR trap in the subshell, so a failure is reported once (by the caller).
  (trap - ERR; cd "$dir" && "$@")
}

# Paths given on the command line are relative to the repository root.
abs_path() {
  if [[ "$1" == /* ]]; then printf '%s\n' "$1"; else printf '%s\n' "$ROOT/$1"; fi
}

# ------------------------------------------------------------------ usage

usage() {
  cat <<EOF
Usage: ./setup-dev-env.sh <command> [options]

Commands:
  zephyr-setup   Install the Zephyr workspace, west modules and SDK
  zephyr-update  Update the installed Zephyr to the latest release

Run './setup-dev-env.sh <command> --help' for the options of a command.
EOF
}

usage_zephyr_setup() {
  cat <<EOF
Usage: ./setup-dev-env.sh zephyr-setup [options]

Install the Zephyr workspace, west modules and SDK.

Options:
  --workspace-dir DIR    Zephyr workspace directory (default: ${DEFAULT_WORKSPACE_DIR})
  --venv-dir DIR         Python venv directory (default: ${DEFAULT_VENV_DIR})
  --sdk-version VER      Pin Zephyr SDK to this version (e.g. 0.16.5).
                         Default: latest published sdk-ng release (from GitHub).
  --skip-apt             Skip apt dependency installation.
  --zephyr-ref REF       Git ref for the zephyr repository (branch or tag), e.g.
                         main or v4.3.0. Overrides the version in REPOS in
                         this script, which is the latest release.
  -h, --help             Show this help

Relative paths are resolved against the repository root (${ROOT}).
Set GITHUB_TOKEN (or GH_TOKEN) if the GitHub API rate-limits the SDK lookup.
EOF
}

usage_zephyr_update() {
  cat <<EOF
Usage: ./setup-dev-env.sh zephyr-update [options]

Switch an installed Zephyr workspace to the latest Zephyr release, which is the
highest vX.Y.Z tag (no release candidates). Also updates the west modules and the
Python requirements, and installs another SDK if the release needs a newer one.
Stops if tracked files of the Zephyr repository have local changes.

Options:
  --check                Show the installed and the latest version, change nothing.
  --workspace-dir DIR    Zephyr workspace directory (default: ${DEFAULT_WORKSPACE_DIR})
  --venv-dir DIR         Python venv directory (default: ${DEFAULT_VENV_DIR})
  -h, --help             Show this help

Relative paths are resolved against the repository root (${ROOT}).
Use 'zephyr-setup --zephyr-ref REF' for a specific version.
EOF
}

# ------------------------------------------------------------------ zephyr-setup steps

warn_unexpected_layout() {
  if [[ ! -d "$ROOT/firmware/app" || ! -f "$ROOT/firmware/zephyr/module.yml" ]]; then
    warn "Repository root does not look like amphix_embedded (missing 'firmware/app/' or 'firmware/zephyr/module.yml'). Proceeding anyway."
  fi
}

install_system_dependencies() {
  step "Installing system packages (apt)"
  [[ "$(uname -s)" == Linux ]] || die "This installer currently supports Linux only (apt-based)."
  command -v apt-get >/dev/null 2>&1 || die "apt-get not found. Please install dependencies manually."

  run sudo apt-get update
  run sudo apt-get install -y --no-install-recommends "${APT_PACKAGES[@]}"
  ok "System packages installed"
}

# Sets VENV_PYTHON and VENV_PIP.
ensure_venv() {
  local venv_dir="$1"
  step "Python venv: $venv_dir"
  command -v python3 >/dev/null 2>&1 || die "python3 not found (install python3 and python3-venv, or drop --skip-apt)."

  if [[ ! -x "$venv_dir/bin/python3" ]]; then
    run python3 -m venv "$venv_dir"
  fi
  VENV_PYTHON="$venv_dir/bin/python3"
  VENV_PIP="$venv_dir/bin/pip"
  run "$VENV_PYTHON" -m pip install --upgrade pip
  run "$VENV_PIP" install west
  ok "venv ready (west)"
}

# Resolve the latest release of a repository, the highest vX.Y.Z tag. Reads the
# tags with git, not the GitHub API, so there is no rate limit. Like sync_repo, an
# existing clone is asked for its 'origin', which may be a mirror.
# Sets RELEASE_TAG and RELEASE_COMMIT.
fetch_latest_release() {
  local name="$1" url="$2" repo_dir="$3" refs
  if [[ -d "$repo_dir/.git" ]]; then
    url="$(git -C "$repo_dir" remote get-url origin)"
  fi
  refs="$(git ls-remote --tags "$url" 'v*')" || die "Failed to read the $name tags from $url."

  # Only vX.Y.Z, so no release candidates.
  RELEASE_TAG="$(sed -nE 's#^.*[[:space:]]refs/tags/(v[0-9]+\.[0-9]+\.[0-9]+)$#\1#p' <<<"$refs" | sort -V | tail -n 1)"
  [[ -n "$RELEASE_TAG" ]] || die "No $name release tag (vX.Y.Z) found in $url."

  # An annotated tag has a second line, "<tag>^{}", with the commit it points to.
  RELEASE_COMMIT="$(awk -v ref="refs/tags/$RELEASE_TAG" '
    $2 == ref && commit == "" { commit = $1 }
    $2 == ref "^{}"           { commit = $1 }
    END                       { print commit }' <<<"$refs")"
}

sync_repo() {
  local workspace_dir="$1" name="$2" url="$3" version="$4" path="$5"
  [[ -n "$url" ]] || die "Repository '$name' has no url"

  local repo_dir="$workspace_dir/$path"
  mkdir -p "$(dirname "$repo_dir")"

  if [[ -d "$repo_dir/.git" ]]; then
    run git -C "$repo_dir" fetch --tags --prune origin
    run git -C "$repo_dir" fetch origin "$version"
    run git -C "$repo_dir" checkout --force FETCH_HEAD
  elif [[ -e "$repo_dir" ]]; then
    die "Path exists and is not a git repo: $repo_dir"
  else
    run git clone --branch "$version" --depth 1 "$url" "$repo_dir"
  fi
}

setup_west() {
  local workspace_dir="$1" zephyr_repo_dir="$2"
  step "west workspace: $workspace_dir"

  if [[ ! -e "$workspace_dir/.west" ]]; then
    [[ -d "$zephyr_repo_dir" ]] || die "Zephyr repo not found: $zephyr_repo_dir"
    local repo_rel
    repo_rel="$(realpath --relative-to="$workspace_dir" "$zephyr_repo_dir")"
    run_in "$workspace_dir" "$VENV_PYTHON" -m west init -l "$repo_rel"
  fi

  run_in "$workspace_dir" "$VENV_PYTHON" -m west update
  ok "west workspace ready"
}

# Needs the Zephyr Python requirements (e.g. jsonschema), so run it after them.
west_zephyr_export() {
  local workspace_dir="$1"
  step "west zephyr-export"
  run_in "$workspace_dir" "$VENV_PYTHON" -m west zephyr-export
  ok "Zephyr CMake package exported"
}

install_zephyr_python_requirements() {
  local zephyr_repo_dir="$1"
  local req="$zephyr_repo_dir/scripts/requirements.txt"
  step "Zephyr Python requirements"
  [[ -f "$req" ]] || die "Zephyr requirements file not found: $req"
  run "$VENV_PIP" install -r "$req"
  ok "Zephyr Python requirements installed"
}

download_file() {
  local url="$1" output="$2"
  if command -v wget >/dev/null 2>&1; then
    run wget -O "$output" "$url"
  elif command -v curl >/dev/null 2>&1; then
    run curl -fL "$url" -o "$output"
  else
    die "Neither wget nor curl is available for downloading files."
  fi
}

parse_expected_hash() {
  local sum_file="$1" filename="$2" digest
  digest="$(awk -v f="$filename" 'NF >= 2 { n = $2; sub(/^\*/, "", n); if (n == f) { print tolower($1); exit } }' "$sum_file")"
  [[ -n "$digest" ]] || die "Checksum for '$filename' not found in $sum_file"
  printf '%s\n' "$digest"
}

# Resolve the latest sdk-ng release.
# Sets SDK_VERSION, SDK_ARCHIVE_NAME, SDK_ARCHIVE_URL, SDK_SUMS_URL.
fetch_latest_sdk_release() {
  command -v curl >/dev/null 2>&1 || die "curl is required to query the latest Zephyr SDK release."

  local token="${GITHUB_TOKEN:-${GH_TOKEN:-}}" payload resolved
  # The token goes through a curl config on stdin so it does not show up in `ps`.
  if ! payload="$(
    { [[ -n "$token" ]] && printf 'header = "Authorization: Bearer %s"\n' "$token"; true; } |
      curl -fsSL --max-time "$HTTP_TIMEOUT_SEC" -K - \
        -H "Accept: application/vnd.github+json" \
        -H "User-Agent: amphix_embedded-setup-dev-env" \
        "$SDK_NG_API_LATEST"
  )"; then
    die "Failed to fetch latest sdk-ng release from GitHub. If rate-limited, set GITHUB_TOKEN or try again later."
  fi

  resolved="$(
    printf '%s' "$payload" | "$VENV_PYTHON" -c '
import json, sys
base, suffix = sys.argv[1], sys.argv[2]
payload = json.load(sys.stdin)
assets = {a["name"]: a["browser_download_url"] for a in payload.get("assets", [])}
archive = next((n for n in assets if n.startswith("zephyr-sdk-") and n.endswith(suffix)), None)
if not archive:
    sys.exit("Latest sdk-ng release has no zephyr-sdk-*" + suffix + " asset.")
tag = str(payload.get("tag_name", ""))
if not tag:
    sys.exit("GitHub release response missing tag_name.")
sums = assets.get("sha256.sum") or f"{base}/{tag}/sha256.sum"
version = archive[len("zephyr-sdk-"):-len(suffix)]
print("\t".join([version, archive, assets[archive], sums]))
' "$SDK_RELEASE_BASE" "$SDK_ARCHIVE_SUFFIX"
  )" || die "Could not resolve the latest Zephyr SDK release."

  IFS=$'\t' read -r SDK_VERSION SDK_ARCHIVE_NAME SDK_ARCHIVE_URL SDK_SUMS_URL <<<"$resolved"
}

# Sets SDK_DIR.
install_sdk() {
  local workspace_dir="$1" sdk_version="$2"
  step "Zephyr SDK"

  if [[ -z "$sdk_version" ]]; then
    fetch_latest_sdk_release
    sdk_version="$SDK_VERSION"
    echo "Zephyr SDK (latest): $sdk_version"
  else
    SDK_ARCHIVE_NAME="zephyr-sdk-${sdk_version}${SDK_ARCHIVE_SUFFIX}"
    SDK_ARCHIVE_URL="$SDK_RELEASE_BASE/v${sdk_version}/$SDK_ARCHIVE_NAME"
    SDK_SUMS_URL="$SDK_RELEASE_BASE/v${sdk_version}/sha256.sum"
  fi

  SDK_DIR="$workspace_dir/zephyr-sdk-$sdk_version"
  local archive_path="$workspace_dir/$SDK_ARCHIVE_NAME"
  local sums_path="$workspace_dir/sha256-v${sdk_version}.sum"

  if [[ ! -e "$SDK_DIR" ]]; then
    download_file "$SDK_ARCHIVE_URL" "$archive_path"
    download_file "$SDK_SUMS_URL" "$sums_path"

    local expected actual
    expected="$(parse_expected_hash "$sums_path" "$SDK_ARCHIVE_NAME")"
    actual="$(sha256sum "$archive_path" | awk '{ print $1 }')"
    if [[ "$actual" != "$expected" ]]; then
      die "SDK archive checksum mismatch for $SDK_ARCHIVE_NAME:
expected: $expected
actual:   $actual"
    fi
    ok "Checksum verified"

    run_in "$workspace_dir" tar -xf "$archive_path"

    if [[ ! -e "$SDK_DIR" ]]; then
      local candidates=()
      local p
      for p in "$workspace_dir/zephyr-sdk-${sdk_version}"*; do
        [[ -d "$p" ]] && candidates+=("$p")
      done
      ((${#candidates[@]})) || die "SDK archive extracted, but SDK directory was not found."
      mv "${candidates[0]}" "$SDK_DIR"
    fi

    run rm -f "$archive_path" "$sums_path"
    ok "Removed SDK archive"
  fi

  local setup_script="$SDK_DIR/setup.sh"
  [[ -f "$setup_script" ]] || die "SDK setup script not found: $setup_script"
  run_in "$SDK_DIR" bash "$setup_script" -h -c -t "$SDK_TOOLCHAIN"
  ok "Zephyr SDK $sdk_version ready: $SDK_DIR"
}

write_env_sh() {
  local workspace_dir="$1" sdk_dir="$2" venv_dir="$3"
  local env_sh="$workspace_dir/env.sh"
  local venv_rel
  venv_rel="$(realpath -m --relative-to="$workspace_dir" "$venv_dir")"

  cat >"$env_sh" <<EOF
#!/usr/bin/env bash
# Generated by setup-dev-env.sh. Source this file in your shell.
SCRIPT_DIR="\$(cd -- "\$(dirname -- "\${BASH_SOURCE[0]}")" && pwd)"

export ZEPHYR_BASE="\${SCRIPT_DIR}/zephyr"
export ZEPHYR_TOOLCHAIN_VARIANT="zephyr"
export ZEPHYR_SDK_INSTALL_DIR="\${SCRIPT_DIR}/$(basename "$sdk_dir")"
export PATH="\${SCRIPT_DIR}/${venv_rel}/bin:\${PATH}"
EOF
  chmod 0755 "$env_sh"
  ENV_SH="$env_sh"
}

# ------------------------------------------------------------------ zephyr-update steps

# Print the version of a Zephyr checkout, e.g. 4.5.0, 4.5.99 or 4.6.0-rc1.
zephyr_version() {
  awk -F ' *= *' '
    { v[$1] = $2 }
    END {
      printf "%s.%s.%s", v["VERSION_MAJOR"], v["VERSION_MINOR"], v["PATCHLEVEL"]
      if (v["EXTRAVERSION"] != "") printf "-%s", v["EXTRAVERSION"]
      print ""
    }' "$1/VERSION"
}

checkout_zephyr_release() {
  local repo_dir="$1" tag="$2" depth=()

  # Only for a shallow clone: it would cut off the history of a full one.
  if [[ "$(git -C "$repo_dir" rev-parse --is-shallow-repository)" == true ]]; then
    depth=(--depth 1)
  fi
  run git -C "$repo_dir" fetch "${depth[@]}" --no-tags origin "+refs/tags/$tag:refs/tags/$tag"
  run git -C "$repo_dir" -c advice.detachedHead=false checkout --detach "refs/tags/$tag"
}

# Keep the SDK that env.sh points to, unless the Zephyr release needs a newer one.
update_sdk() {
  local workspace_dir="$1" zephyr_repo_dir="$2" venv_dir="$3"
  local env_sh="$workspace_dir/env.sh" needed current_dir="" current=""

  [[ -f "$zephyr_repo_dir/SDK_VERSION" ]] || die "Not found: $zephyr_repo_dir/SDK_VERSION"
  needed="$(tr -d '[:space:]' <"$zephyr_repo_dir/SDK_VERSION")"

  if [[ -f "$env_sh" ]]; then
    # shellcheck disable=SC1090
    current_dir="$(source "$env_sh" && printf '%s' "${ZEPHYR_SDK_INSTALL_DIR:-}")"
    current="${current_dir##*/zephyr-sdk-}"
  fi

  if [[ -d "$current_dir" && "$(printf '%s\n' "$needed" "$current" | sort -V | tail -n 1)" == "$current" ]]; then
    step "Zephyr SDK"
    ok "Keeping SDK $current (this release needs $needed)"
    return 0
  fi

  install_sdk "$workspace_dir" "$needed"
  write_env_sh "$workspace_dir" "$SDK_DIR" "$venv_dir"
  ok "Wrote $ENV_SH"
  if [[ -d "$current_dir" ]]; then
    warn "The previous SDK is no longer used and can be deleted: $current_dir"
  fi
}

# ------------------------------------------------------------------ commands

need_value() { [[ $# -ge 2 && -n "$2" ]] || die "$1 needs a value (see --help)"; }

cmd_zephyr_setup() {
  local workspace_dir="$DEFAULT_WORKSPACE_DIR"
  local venv_dir="$DEFAULT_VENV_DIR"
  local sdk_version=""
  local zephyr_ref=""
  local skip_apt=0

  while [[ $# -gt 0 ]]; do
    case "$1" in
      --workspace-dir)   need_value "$@"; workspace_dir="$2"; shift ;;
      --workspace-dir=*) workspace_dir="${1#*=}" ;;
      --venv-dir)        need_value "$@"; venv_dir="$2"; shift ;;
      --venv-dir=*)      venv_dir="${1#*=}" ;;
      --sdk-version)     need_value "$@"; sdk_version="$2"; shift ;;
      --sdk-version=*)   sdk_version="${1#*=}" ;;
      --zephyr-ref)      need_value "$@"; zephyr_ref="$2"; shift ;;
      --zephyr-ref=*)    zephyr_ref="${1#*=}" ;;
      --skip-apt)        skip_apt=1 ;;
      -h|--help)         usage_zephyr_setup; return 0 ;;
      *)                 usage_zephyr_setup >&2; die "Unknown option for zephyr-setup: $1" ;;
    esac
    shift
  done

  workspace_dir="$(abs_path "$workspace_dir")"
  venv_dir="$(abs_path "$venv_dir")"

  cd "$ROOT"
  warn_unexpected_layout
  mkdir -p "$workspace_dir"

  if ((skip_apt)); then
    warn "Skipping apt packages (--skip-apt)"
  else
    install_system_dependencies
  fi

  ensure_venv "$venv_dir"

  step "Repositories"
  local zephyr_repo_dir="" entry name url version path
  for entry in "${REPOS[@]}"; do
    IFS='|' read -r name url version path <<<"$entry"
    [[ -n "$name" && -n "$url" && -n "$version" && -n "$path" ]] || die "Invalid REPOS entry: $entry"
    if [[ "$name" == zephyr && -n "$zephyr_ref" ]]; then
      version="$zephyr_ref"
    fi
    if [[ "$version" == latest ]]; then
      fetch_latest_release "$name" "$url" "$workspace_dir/$path"
      version="$RELEASE_TAG"
      echo "$name (latest release): $version"
    fi
    sync_repo "$workspace_dir" "$name" "$url" "$version" "$path"
    if [[ "$name" == zephyr ]]; then
      zephyr_repo_dir="$workspace_dir/$path"
    fi
  done
  [[ -n "$zephyr_repo_dir" ]] || die "REPOS must contain a 'zephyr' entry."
  ok "Repositories synced"

  setup_west "$workspace_dir" "$zephyr_repo_dir"
  install_zephyr_python_requirements "$zephyr_repo_dir"
  west_zephyr_export "$workspace_dir"
  install_sdk "$workspace_dir" "$sdk_version"
  write_env_sh "$workspace_dir" "$SDK_DIR" "$venv_dir"
  ok "Wrote $ENV_SH"

  cat <<EOF

Installation completed.
Next commands:
  source ${venv_dir}/bin/activate
  source ${ENV_SH}
  west build -p always -b ${DEFAULT_BOARD} -s ${DEFAULT_APP_PATH} -d ${DEFAULT_APP_BUILD_PATH}
EOF
}

cmd_zephyr_update() {
  local workspace_dir="$DEFAULT_WORKSPACE_DIR"
  local venv_dir="$DEFAULT_VENV_DIR"
  local check=0

  while [[ $# -gt 0 ]]; do
    case "$1" in
      --check)           check=1 ;;
      --workspace-dir)   need_value "$@"; workspace_dir="$2"; shift ;;
      --workspace-dir=*) workspace_dir="${1#*=}" ;;
      --venv-dir)        need_value "$@"; venv_dir="$2"; shift ;;
      --venv-dir=*)      venv_dir="${1#*=}" ;;
      -h|--help)         usage_zephyr_update; return 0 ;;
      *)                 usage_zephyr_update >&2; die "Unknown option for zephyr-update: $1" ;;
    esac
    shift
  done

  workspace_dir="$(abs_path "$workspace_dir")"
  venv_dir="$(abs_path "$venv_dir")"
  cd "$ROOT"

  local zephyr_repo_dir="" zephyr_url="" setup_version="" entry name url version path
  for entry in "${REPOS[@]}"; do
    IFS='|' read -r name url version path <<<"$entry"
    if [[ "$name" == zephyr ]]; then
      zephyr_repo_dir="$workspace_dir/$path"
      zephyr_url="$url"
      setup_version="$version"
    fi
  done
  [[ -n "$zephyr_repo_dir" ]] || die "REPOS must contain a 'zephyr' entry."
  [[ -d "$zephyr_repo_dir/.git" ]] ||
    die "No Zephyr repository in $zephyr_repo_dir. Run zephyr-setup first, or give the location with --workspace-dir."

  step "Zephyr release"
  local head installed
  head="$(git -C "$zephyr_repo_dir" rev-parse HEAD)"
  installed="$(zephyr_version "$zephyr_repo_dir") (${head:0:12})"
  fetch_latest_release zephyr "$zephyr_url" "$zephyr_repo_dir"
  echo "Installed: $installed"
  echo "Latest:    ${RELEASE_TAG#v} (${RELEASE_COMMIT:0:12})"

  if ((check)); then
    if [[ "$head" == "$RELEASE_COMMIT" ]]; then
      ok "Zephyr is up to date"
    else
      warn "Not on the latest release. Run zephyr-update without --check to switch to $RELEASE_TAG."
    fi
    return 0
  fi

  if [[ "$head" == "$RELEASE_COMMIT" ]]; then
    # Go on, the last run may have stopped before the modules were updated.
    ok "Already on $RELEASE_TAG, checking the rest of the workspace"
  else
    if [[ -n "$(git -C "$zephyr_repo_dir" status --porcelain --untracked-files=no)" ]]; then
      git -C "$zephyr_repo_dir" status --short --untracked-files=no >&2
      die "The Zephyr repository has local changes. Commit or stash them first: $zephyr_repo_dir"
    fi
    checkout_zephyr_release "$zephyr_repo_dir" "$RELEASE_TAG"
    ok "Switched from $installed to $RELEASE_TAG"
  fi

  ensure_venv "$venv_dir"
  setup_west "$workspace_dir" "$zephyr_repo_dir"
  install_zephyr_python_requirements "$zephyr_repo_dir"
  west_zephyr_export "$workspace_dir"
  update_sdk "$workspace_dir" "$zephyr_repo_dir" "$venv_dir"

  if [[ "$setup_version" != latest && "$setup_version" != "$RELEASE_TAG" ]]; then
    echo
    warn "REPOS in setup-dev-env.sh says '$setup_version', so zephyr-setup would switch back to that."
  fi

  cat <<EOF

Zephyr $RELEASE_TAG is ready.
Load the environment again and do a clean build (west build -p always ...):
  source ${venv_dir}/bin/activate
  source ${workspace_dir}/env.sh
EOF
}

# ------------------------------------------------------------------ main

main() {
  if [[ $# -eq 0 ]]; then
    usage >&2
    exit 1
  fi

  local command="$1"
  shift
  case "$command" in
    zephyr-setup)  cmd_zephyr_setup "$@" ;;
    zephyr-update) cmd_zephyr_update "$@" ;;
    -h|--help)     usage ;;
    *)             usage >&2; die "Unknown command: $command" ;;
  esac
}

main "$@"
