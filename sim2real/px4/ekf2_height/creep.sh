#!/usr/bin/env bash
# PX4 v1.17's own EKF2 on a vision height that creeps (water running down the wall) and on a door
# (docs/falling-water.md): builds test_EKF_structure_hold_creep.cpp in a PX4 tree and prints the table.
#
#   sim2real/px4/ekf2_height/creep.sh <PX4_DIR> [build_dir]
#
# Needs what run.sh beside it needs, the fuzztest patch in the cloud container included.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4_DIR="$(cd "${1:?usage: creep.sh <PX4_DIR> [build_dir]}" && pwd)"
BUILD="${2:-${PX4_DIR}/build/px4_sitl_test}"
TESTS="${PX4_DIR}/src/modules/ekf2/test"

cp "${HERE}/test_EKF_structure_hold_creep.cpp" "${TESTS}/"
grep -q structure_hold_creep "${TESTS}/CMakeLists.txt" || echo \
    'px4_add_unit_gtest(SRC test_EKF_structure_hold_creep.cpp LINKLIBS ecl_EKF ecl_sensor_sim ecl_test_helper)' \
    >> "${TESTS}/CMakeLists.txt"
mkdir -p "${BUILD}"
[[ -f "${BUILD}/build.ninja" ]] || cmake -S "${PX4_DIR}" -B "${BUILD}" -G Ninja -DCONFIG=px4_sitl_test
ninja ${JOBS:+-j${JOBS}} -C "${BUILD}" unit-test_EKF_structure_hold_creep

CSV="$(mktemp)"
trap 'rm -f "${CSV}"' EXIT
SH_CREEP_CSV="${CSV}" "${BUILD}/unit-test_EKF_structure_hold_creep" 2> /dev/null | grep -E '^\[ *(PASSED|FAILED)'
awk -F';' 'NR > 1 { e = $4 < 0 ? -$4 : $4; k = $1 ";" $2; if (e > worst[k]) worst[k] = e; last[k] = e
                    if (!($1 in seen)) { seen[$1] = 1; order[++n] = $1 } }
           END { print "| EKF2 set-up | After a minute of water, m | Worst from the door, m |\n| --- | --- | --- |"
                 for (i = 1; i <= n; i++) printf "| %s | %.2f | %.2f |\n", order[i], last[order[i] ";water"],
                                                 worst[order[i] ";door"] }' "${CSV}"
