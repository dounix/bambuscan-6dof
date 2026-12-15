#!/usr/bin/env bash
set -euo pipefail

ROOT=/src
BUILD="$ROOT/build"

cmake -S "$ROOT" -B "$BUILD" \
  -DCMAKE_TOOLCHAIN_FILE="$ROOT/cmake/mingw-w64.cmake" \
  -DCMAKE_BUILD_TYPE=Release

cmake --build "$BUILD" -j"$(nproc)"

echo
echo "== unit tests (native g++) =="
g++ -std=c++17 -O2 -Wall -Wextra -Werror -I"$ROOT/src" \
  "$ROOT/tests/test_camera_math.cpp" \
  "$ROOT/src/camera_math.cpp" \
  -o /tmp/test_camera_math
/tmp/test_camera_math

g++ -std=c++17 -O2 -Wall -Wextra -Werror -I"$ROOT/src" \
  "$ROOT/tests/test_offset_probe.cpp" \
  -o /tmp/test_offset_probe
/tmp/test_offset_probe

echo
echo "== DLL import audit (must have zero MinGW runtime DLLs) =="
for bin in "$BUILD/bambuscan_6dof.dll" "$BUILD/bambuscan_6dof.exe"; do
  echo "-- $bin --"
  imports=$(x86_64-w64-mingw32-objdump -p "$bin" | grep "DLL Name:" | awk '{print $3}')
  echo "$imports"
  if echo "$imports" | grep -qiE "libgcc|libstdc\+\+|libwinpthread"; then
    echo "ERROR: Forbidden MinGW runtime DLL dependency in $bin!"
    exit 1
  fi
done

echo
echo "== artifacts =="
find "$BUILD" -maxdepth 1 -type f \( -name '*.exe' -o -name '*.dll' -o -name '*.ini' \) -printf '%f  %s bytes\n' | sort
