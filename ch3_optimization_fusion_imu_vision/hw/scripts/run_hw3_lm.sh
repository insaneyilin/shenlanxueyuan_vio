#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HW_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
CODES_DIR="${HW_DIR}/codes"
BUILD_DIR="${CODES_DIR}/build"
RESULTS_DIR="${HW_DIR}/results"

mkdir -p "${BUILD_DIR}" "${RESULTS_DIR}"

cmake -S "${CODES_DIR}" -B "${BUILD_DIR}" -DCMAKE_BUILD_TYPE=Release
cmake --build "${BUILD_DIR}" -j

pushd "${BUILD_DIR}" >/dev/null
./app/testCurveFitting | tee "${RESULTS_DIR}/curve_fitting_console.log"
if [[ -f "app/lm_iter_history.csv" ]]; then
  cp "app/lm_iter_history.csv" "${RESULTS_DIR}/lm_iter_history.csv"
elif [[ -f "lm_iter_history.csv" ]]; then
  cp "lm_iter_history.csv" "${RESULTS_DIR}/lm_iter_history.csv"
else
  echo "[ERROR] lm_iter_history.csv not found after run."
  exit 1
fi
popd >/dev/null

python3 "${SCRIPT_DIR}/plot_lm_history_svg.py"

echo "[INFO] Outputs:"
echo "  ${RESULTS_DIR}/curve_fitting_console.log"
echo "  ${RESULTS_DIR}/lm_iter_history.csv"
echo "  ${HW_DIR}/figures/lm_lambda_chi_curve.svg"
