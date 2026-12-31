#!/bin/bash
# Build cac thu vien ngoai vao ~/loc_ws/deps/install. Khong can sudo.
set -e
D=$HOME/loc_ws/deps; P=$D/install; J=${1:-8}
cmake -S $D/src/gtsam -B $D/build/gtsam -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$P \
  -DGTSAM_USE_SYSTEM_EIGEN=ON -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF -DGTSAM_WITH_TBB=OFF \
  -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_TIMING_ALWAYS=OFF \
  -DGTSAM_BUILD_UNSTABLE=ON -DGTSAM_UNSTABLE_BUILD_PYTHON=OFF -DGTSAM_BUILD_PYTHON=OFF -DGTSAM_BUILD_WITH_CCACHE=OFF
cmake --build $D/build/gtsam -j$J --target install
cmake -S $D/src/small_gicp -B $D/build/small_gicp -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$P -DBUILD_WITH_MARCH_NATIVE=OFF
cmake --build $D/build/small_gicp -j$J --target install
echo ALL_DONE
