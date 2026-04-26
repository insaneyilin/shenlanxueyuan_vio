#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HW_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
CODES_DIR="${HW_DIR}/codes"
RESULTS_DIR="${HW_DIR}/results"

mkdir -p "${RESULTS_DIR}"

cmake -S "${CODES_DIR}" -B "${CODES_DIR}/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "${CODES_DIR}/build" -j

"${CODES_DIR}/build/hessian_nullspace_test" | tee "${RESULTS_DIR}/hessian_singular_values.txt"
