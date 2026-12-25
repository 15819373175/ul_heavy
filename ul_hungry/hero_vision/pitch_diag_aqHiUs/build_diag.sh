#!/bin/bash
set -e
cd "$(dirname "$0")"
source ../../scripts/env.sh
cmake -S . -B build_ul -DCMAKE_BUILD_TYPE=Release -DMVS_ROOT="$(realpath ../../third_party/mvs)" -DOpenVINO_DIR=/usr/lib/cmake/openvino2023.2.0 -DOpenCV_DIR=/usr/lib/x86_64-linux-gnu/cmake/opencv4 -DCeres_DIR=/usr/lib/cmake/Ceres
cmake --build build_ul -j4 --target pitch_capture
