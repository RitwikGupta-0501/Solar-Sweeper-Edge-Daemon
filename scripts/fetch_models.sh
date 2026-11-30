#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${REPO_ROOT}"

COMMIT="6b7777d54606762770145577eac303ceca059214"
BASE_URL="https://raw.githubusercontent.com/MiffyTheHuman/solar-panel-edge-inference/${COMMIT}/edge_inference/models"

mkdir -p models

download_if_missing_or_mismatch() {
  local file="$1"
  local url="${BASE_URL}/${file}"
  local dest="models/${file}"
  local expected_sha
  expected_sha="$(grep -E "[[:space:]]models/${file}\$" models/SHA256SUMS | awk '{print $1}')"

  if [[ -f "${dest}" && -n "${expected_sha}" ]]; then
    local actual_sha
    actual_sha="$(sha256sum "${dest}" | awk '{print $1}')"
    if [[ "${actual_sha}" == "${expected_sha}" ]]; then
      echo "[fetch_models] ${file} already present and verified."
      return 0
    fi
  fi

  echo "[fetch_models] Downloading ${file} from ${url}..."
  local attempt=1
  local max_attempts=5
  while [[ ${attempt} -le ${max_attempts} ]]; do
    if command -v curl >/dev/null 2>&1; then
      if curl -fsSL --connect-timeout 15 --max-time 120 -o "${dest}.tmp" "${url}"; then
        mv "${dest}.tmp" "${dest}"
        return 0
      fi
    elif command -v wget >/dev/null 2>&1; then
      if wget -q -O "${dest}.tmp" "${url}"; then
        mv "${dest}.tmp" "${dest}"
        return 0
      fi
    else
      echo "Error: neither curl nor wget is installed." >&2
      exit 1
    fi
    rm -f "${dest}.tmp"
    echo "[fetch_models] Attempt ${attempt}/${max_attempts} failed for ${file}; retrying in 2s..." >&2
    attempt=$((attempt + 1))
    sleep 2
  done

  echo "Error: failed to download ${file} after ${max_attempts} attempts." >&2
  exit 1
}

download_if_missing_or_mismatch "mobilenet_binary_int8.onnx"
download_if_missing_or_mismatch "best_nano_int8.onnx"

echo "[fetch_models] Verifying SHA-256 checksums..."
sha256sum -c models/SHA256SUMS
echo "[fetch_models] All models verified."
