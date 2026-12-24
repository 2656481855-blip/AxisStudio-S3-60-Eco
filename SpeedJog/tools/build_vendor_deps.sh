#!/usr/bin/env bash
# Local static libraries only; no services, controller or robot connection.
set -eu
axis_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
axis_deps="${MESH_DEPS:-$HOME/axis-mesh-deps/install}"
axis_build="$(dirname "$axis_deps")"
axis_source="$axis_root/../cache/vendor-mesh"
cmake -S "$axis_source/libccd" -B "$axis_build/ccd-build" -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_SHARED_LIBS=OFF -DENABLE_DOUBLE_PRECISION=ON -DCMAKE_INSTALL_PREFIX="$axis_deps"
cmake --build "$axis_build/ccd-build" -j3
cmake --install "$axis_build/ccd-build"
cmake -S "$axis_source/fcl" -B "$axis_build/fcl-build" -DCMAKE_BUILD_TYPE=Release \
  -DFCL_STATIC_LIBRARY=ON -DBUILD_TESTING=OFF -DFCL_WITH_OCTOMAP=OFF \
  -DCMAKE_PREFIX_PATH="$axis_deps" -DCMAKE_INSTALL_PREFIX="$axis_deps" \
  -DEigen3_DIR="$axis_root/tools/eigen3"
cmake --build "$axis_build/fcl-build" -j3
cmake --install "$axis_build/fcl-build"
