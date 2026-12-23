#!/usr/bin/env bash
# Usage: ./scripts/build-linux.sh /path/to/Qt/6.11.x/gcc_64 [cpu|cuda]
set -euo pipefail
cd "$(dirname "$0")/.."
qt="${1:?Specify Qt 6.11 prefix}"
qt="$(realpath "$qt")"
mode="${2:-cpu}"
case "$mode" in cpu) cuda=OFF;; cuda) cuda=ON;; *) echo 'Expected cpu or cuda' >&2; exit 2;; esac
test -f "$qt/lib/cmake/Qt6/Qt6Config.cmake"
build="build/linux-$mode"
cmake -S . -B "$build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$qt" -DBUILD_GUI=ON -DENABLE_CUDA="$cuda" -DREQUIRE_CUDA="$cuda" -DCMAKE_CUDA_ARCHITECTURES='75;86'
cmake --build "$build" --parallel
ctest --test-dir "$build" --output-on-failure
cmake --install "$build" --prefix "$PWD/dist/linux-$mode"
echo "Simulator: dist/linux-$mode/bin/DriveStudy3D (Qt runtime must be installed)"
