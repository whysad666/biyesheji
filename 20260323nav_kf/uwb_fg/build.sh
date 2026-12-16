#!/usr/bin/env bash
set -e
GTSAM_SRC=${GTSAM_SRC:-/home/whysad/gtsam2.0/gtsam-develop}
GTSAM_BUILD=${GTSAM_BUILD:-/home/whysad/gtsam2.0/gtsam-build}
g++ -O2 -std=c++17 fg_batch.cpp -o fg_batch \
  -I"$GTSAM_SRC" -I"$GTSAM_BUILD" -I/usr/include/eigen3 \
  -L"$GTSAM_BUILD/gtsam" -lgtsam \
  -Wl,-rpath,"$GTSAM_BUILD/gtsam" \
  -Wl,-rpath,"$GTSAM_BUILD/gtsam/3rdparty/metis/libmetis" \
  -Wl,-rpath,"$GTSAM_BUILD/gtsam/3rdparty/cephes"
echo "built ./fg_batch"
