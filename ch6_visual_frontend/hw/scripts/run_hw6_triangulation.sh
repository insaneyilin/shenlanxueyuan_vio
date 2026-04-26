#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HW_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
CODE_DIR="${HW_DIR}/codes"
BUILD_DIR="${CODE_DIR}/build"
RESULT_DIR="${HW_DIR}/results"
RESULT_FILE="${RESULT_DIR}/triangulation_output.txt"

mkdir -p "${BUILD_DIR}" "${RESULT_DIR}"

cmake -S "${CODE_DIR}" -B "${BUILD_DIR}"
cmake --build "${BUILD_DIR}" --config Release -j

"${BUILD_DIR}/triangulate" | tee "${RESULT_FILE}"

echo "Saved output to ${RESULT_FILE}"
