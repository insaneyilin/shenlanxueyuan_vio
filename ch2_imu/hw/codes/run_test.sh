#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${SCRIPT_DIR}/build"
OUT_DIR="${SCRIPT_DIR}/test_output"

cmake -S "${SCRIPT_DIR}" -B "${BUILD_DIR}" -DCMAKE_BUILD_TYPE=Release
cmake --build "${BUILD_DIR}" -j

"${BUILD_DIR}/imu_hw_test" "${OUT_DIR}"

echo "Done. Generated files:"
echo "  ${OUT_DIR}/imu_samples.txt"
echo "  ${OUT_DIR}/imu_integrated.txt"
