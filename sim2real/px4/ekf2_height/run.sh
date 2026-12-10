#!/usr/bin/env bash
# PX4 v1.17's own EKF2 on the height scenarios (docs/height-from-range.md "Checked against
# PX4's EKF2"): copies test_EKF_structure_hold_height.cpp into a PX4 tree's EKF2 tests, builds
# that one test in a px4_sitl_test build and runs it, then compares with the mock.
#
#   sim2real/px4/ekf2_height/run.sh <PX4_DIR> [build_dir]
#
# Writes runs/ekf2_height/{sh_height.csv,table.md}; PYTHON names an interpreter with the
# repo's torch extra for the mock side (default python3). Needs PX4's Python requirements (a 3.12
# venv: empy<4 does not build on 3.13). Where antlr.org is blocked (the cloud container),
# PX4's fuzztest cannot be fetched: first `git -C <PX4_DIR> apply fuzztest_off.patch` (from
# this folder), which fetches plain googletest instead. Checked on PX4 v1.17.0.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${HERE}/../../.." && pwd)"
PX4_DIR="$(cd "${1:?usage: run.sh <PX4_DIR> [build_dir]}" && pwd)"
BUILD="${2:-${PX4_DIR}/build/px4_sitl_test}"
TESTS="${PX4_DIR}/src/modules/ekf2/test"

cp "${HERE}/test_EKF_structure_hold_height.cpp" "${TESTS}/"
grep -q structure_hold_height "${TESTS}/CMakeLists.txt" || echo \
    'px4_add_unit_gtest(SRC test_EKF_structure_hold_height.cpp LINKLIBS ecl_EKF ecl_sensor_sim ecl_test_helper)' \
    >> "${TESTS}/CMakeLists.txt"
mkdir -p "${BUILD}"
[[ -f "${BUILD}/build.ninja" ]] || cmake -S "${PX4_DIR}" -B "${BUILD}" -G Ninja -DCONFIG=px4_sitl_test
ninja -C "${BUILD}" unit-test_EKF_structure_hold_height

OUT="${REPO_ROOT}/runs/ekf2_height"
mkdir -p "${OUT}"
NOISE="${SH_HEIGHT_NOISE:-0.05}"  # barometer noise sd (m); the comparison is made with noise on
# EKF2 prints a line per height-reference fallback; keep only the gtest summary.
SH_HEIGHT_NOISE="${NOISE}" SH_HEIGHT_CSV="${OUT}/sh_height.csv" \
    "${BUILD}/unit-test_EKF_structure_hold_height" | grep -E '^\[ *(PASSED|FAILED)'
cd "${REPO_ROOT}"
"${PYTHON:-python3}" -m sim2real.px4.ekf2_height.compare "${OUT}/sh_height.csv" --noise "${NOISE}" \
    --out "${OUT}/table.md"
