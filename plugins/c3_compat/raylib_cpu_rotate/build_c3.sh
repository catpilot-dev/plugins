#!/usr/bin/env bash
# Build _raylib_comma.abi3.so: comma-deps-raylib's nanobind extension with comma-cpu-rotate.patch, natively on the C3.
# Mirrors commaai/dependencies raylib/build.sh + build_nanobind.py at RAYLIB_COMMIT eed079308644246c9655b74422c1a4cec26d65c1.
#
# Inputs in $ROOT (default /data/tmp/rlbuild):
#   src_orig/          https://github.com/commaai/raylib.git at RAYLIB_COMMIT
#   src_patched/       a copy of src_orig with `git apply comma-cpu-rotate.patch`
#   build_nanobind.py  https://github.com/commaai/dependencies raylib/build_nanobind.py
#   _backend.py        raylib/_backend.py from the comma-deps-raylib wheel
# The venv needs the nanobind of catpilot's uv.lock. Offroad only.
# Afterwards: xz -9e the .so from $ROOT/out into this directory and update the three sha256 files (DESIGN.md).
set -euo pipefail
ROOT=${ROOT:-/data/tmp/rlbuild}
PY=/usr/local/venv/bin/python
JOBS=${JOBS:-3}
[ "$(cat /data/params/d/IsOffroad)" = 1 ] || { echo "car is onroad, not building" >&2; exit 1; }

build_lib() {  # $1 = source tree, $2 = output .a
  ( cd "$1/src" && make clean >/dev/null && make -j"$JOBS" PLATFORM=PLATFORM_COMMA GRAPHICS=GRAPHICS_API_OPENGL_SOFTWARE CC=gcc && cp libraylib.a "$2" )
}
mkdir -p "$ROOT/lib" "$ROOT/out"
[ -f "$ROOT/lib/libraylib_comma_orig.a" ] || build_lib "$ROOT/src_orig" "$ROOT/lib/libraylib_comma_orig.a"  # unpatched, only to compare with the shipped wheel
build_lib "$ROOT/src_patched" "$ROOT/lib/libraylib_comma.a"

# the extension, as upstream's setup.py runs build_nanobind.py: layout raylib/_backend.py, raylib/install/lib/*.a, raylib-src/
EXT="$ROOT/ext"
rm -rf "$EXT"; mkdir -p "$EXT/raylib/install/lib"
cp "$ROOT/_backend.py" "$EXT/raylib/_backend.py"
cp "$ROOT/lib/libraylib_comma.a" "$EXT/raylib/install/lib/libraylib_comma.a"
cp "$ROOT/build_nanobind.py" "$EXT/build_nanobind.py"
ln -s "$ROOT/src_patched" "$EXT/raylib-src"
( cd "$EXT" && RAYLIB_BACKEND=comma "$PY" build_nanobind.py build_ext --inplace --force )
cp "$ROOT/src_patched/python/raylib_nb/_raylib_comma.abi3.so" "$ROOT/out/_raylib_comma.abi3.so"
( cd "$ROOT/out" && sha256sum _raylib_comma.abi3.so | tee _raylib_comma.abi3.so.sha256 )
echo BUILD_DONE
