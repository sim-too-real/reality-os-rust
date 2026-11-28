#!/usr/bin/env bash
# Download one pinned realityos-shadow binary and run it.
# A non-zero status from the binary is the step status. Exit 5 is an unfinished check.
set -euo pipefail

command_name="${INPUT_COMMAND:-check}"
recording="${INPUT_RECORDING:-}"
candidate="${INPUT_CANDIDATE:-}"
config="${INPUT_CONFIG:-}"
out_dir="${INPUT_OUT:-realityos-shadow-out}"
strict="${INPUT_STRICT:-false}"
version_input="${INPUT_VERSION:-v0.1.0}"
repository="${INPUT_REPOSITORY:-sim-too-real/reality-os-rust}"

case "$version_input" in
  v*)
    tag="$version_input"
    version="${version_input#v}"
    ;;
  *)
    tag="v${version_input}"
    version="$version_input"
    ;;
esac

machine="$(uname -m)"
case "$machine" in
  x86_64 | amd64) ;;
  *)
    echo "realityos-shadow: no published binary for ${machine}. v0.1.0 publishes x86_64 only." >&2
    exit 4
    ;;
esac

case "$(uname -s)" in
  Linux)
    asset="realityos-shadow-${version}-linux-x86_64-glibc"
    bin_name="realityos-shadow"
    ;;
  MINGW* | MSYS* | CYGWIN*)
    asset="realityos-shadow-${version}-windows-x86_64.exe"
    bin_name="realityos-shadow.exe"
    ;;
  *)
    echo "realityos-shadow: no published binary for $(uname -s). v0.1.0 publishes Linux glibc and Windows." >&2
    exit 4
    ;;
esac

sha256_of() {
  local file="$1"
  if command -v sha256sum >/dev/null 2>&1; then
    sha256sum "$file" | awk '{print $1}'
  elif command -v openssl >/dev/null 2>&1; then
    openssl dgst -sha256 "$file" | awk '{print $NF}'
  else
    echo "realityos-shadow: sha256sum or openssl is required to verify the download." >&2
    exit 4
  fi
}

dest="${RUNNER_TEMP}/realityos-shadow-${version}"
mkdir -p "$dest"
base="https://github.com/${repository}/releases/download/${tag}"
curl -fsSL --retry 3 --retry-delay 2 -o "${dest}/SHA256SUMS.txt" "${base}/SHA256SUMS.txt"
curl -fsSL --retry 3 --retry-delay 2 -o "${dest}/${bin_name}" "${base}/${asset}"

want="$(awk -v name="$asset" '$2 == name { print $1; exit }' "${dest}/SHA256SUMS.txt")"
if [[ -z "$want" ]]; then
  echo "realityos-shadow: SHA256SUMS.txt has no entry for ${asset}." >&2
  exit 4
fi
# sha256sum prefixes '\' when the path contains a backslash. Keep hex digits only.
got="$(sha256_of "${dest}/${bin_name}" | tr -cd '0-9a-fA-F' | tr '[:upper:]' '[:lower:]')"
want="$(printf '%s' "$want" | tr -cd '0-9a-fA-F' | tr '[:upper:]' '[:lower:]')"
if [[ "$got" != "$want" ]]; then
  echo "realityos-shadow: hash mismatch for ${asset}." >&2
  echo "expected ${want}" >&2
  echo "actual   ${got}" >&2
  exit 4
fi
chmod +x "${dest}/${bin_name}" 2>/dev/null || true

args=()
case "$command_name" in
  version)
    args=(version)
    ;;
  inspect)
    if [[ -z "$recording" ]]; then
      echo "realityos-shadow: recording is required for inspect." >&2
      exit 2
    fi
    args=(inspect "$recording" --out "$out_dir")
    ;;
  check)
    if [[ -z "$recording" || -z "$config" ]]; then
      echo "realityos-shadow: recording and config are required for check." >&2
      exit 2
    fi
    args=(check "$recording" --config "$config" --out "$out_dir")
    ;;
  compare)
    if [[ -z "$recording" || -z "$candidate" || -z "$config" ]]; then
      echo "realityos-shadow: recording, candidate, and config are required for compare." >&2
      exit 2
    fi
    args=(compare "$recording" "$candidate" --config "$config" --out "$out_dir")
    ;;
  *)
    echo "realityos-shadow: command must be version, inspect, check, or compare." >&2
    exit 2
    ;;
esac

if [[ "$strict" == "true" ]]; then
  if [[ "$command_name" != "check" && "$command_name" != "compare" ]]; then
    echo "realityos-shadow: strict applies only to check and compare." >&2
    exit 2
  fi
  args+=(--strict)
elif [[ "$strict" != "false" ]]; then
  echo "realityos-shadow: strict must be true or false." >&2
  exit 2
fi

"${dest}/${bin_name}" "${args[@]}"
