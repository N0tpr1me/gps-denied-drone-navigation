#!/usr/bin/env bash
# Compile basalt_live inside the Basalt image (eval/vio_basalt/Dockerfile) into <out folder>.
#   eval/vio_live/build.sh runs/basalt_live
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=${1:?usage: build.sh <out folder>}
mkdir -p "$OUT"
H=/basalt/thirdparty/basalt-headers
# The flags are the image's own (its library was built with them): Eigen's alignment follows -march.
docker run --rm -v "$HERE:/src:ro" -v "$(cd "$OUT" && pwd):/out" --entrypoint g++ \
    "${IMAGE:-dronenav-basalt}" -std=c++17 -O2 -march=native -fsigned-char -DEIGEN_DONT_PARALLELIZE -Wno-error \
    -I/basalt/include -I$H/include -I$H/thirdparty/Sophus -I$H/thirdparty/cereal/include \
    -I$H/thirdparty/eigen -I/usr/include/eigen3 -I/usr/include/opencv4 \
    /src/basalt_live.cpp -o /out/basalt_live -L/usr/local/lib -lbasalt -ltbb -lopencv_core \
    -lpthread -lstdc++fs
