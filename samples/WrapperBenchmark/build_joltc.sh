#!/bin/sh
# Builds a cross platform deterministic libjoltc.dylib for osx-arm64 against a local JoltPhysics checkout, outside the repositories.
#
#   samples/WrapperBenchmark/build_joltc.sh [joltc-src-dir] [build-dir] [JoltPhysics-dir]
#
# joltc is cloned at add2fad, the commit JoltPhysics.Native 1.4.0 (JoltPhysicsSharp 2.30.0) was built from. JoltPhysics is only read
# (joltc's JOLT_PHYSICS_ROOT makes its CMake use that checkout instead of fetching tag v5.7.0). Output: <build-dir>/lib/libjoltc.dylib.
set -eu
SRC=${1:-$HOME/repos/joltc-src}
BUILD=${2:-$HOME/repos/joltc-build}
JOLT=${3:-$HOME/repos/JoltPhysics}
JOLTC_COMMIT=add2fad

if [ ! -d "$SRC/.git" ]; then
	git clone https://github.com/amerkoleci/joltc "$SRC"
fi
git -C "$SRC" checkout "$JOLTC_COMMIT"

# Distribution is the package's configuration. Differences from the package: arm64 only, CROSS_PLATFORM_DETERMINISTIC=ON (-ffp-contract=off,
# no fused multiply-add), the debug renderer off (the package has it on), INTERPROCEDURAL_OPTIMIZATION=ON as in the C++ reference build
# (port/performance.md). Asserts and profiler are off as in the package.
cmake -S "$SRC" -B "$BUILD" -G Ninja \
	-DCMAKE_BUILD_TYPE=Distribution \
	-DCMAKE_OSX_ARCHITECTURES=arm64 \
	-DJOLT_PHYSICS_ROOT="$JOLT" \
	-DCROSS_PLATFORM_DETERMINISTIC=ON \
	-DINTERPROCEDURAL_OPTIMIZATION=ON \
	-DDEBUG_RENDERER_IN_DISTRIBUTION=OFF \
	-DDEBUG_RENDERER_IN_DEBUG_AND_RELEASE=OFF \
	-DPROFILER_IN_DISTRIBUTION=OFF \
	-DPROFILER_IN_DEBUG_AND_RELEASE=OFF \
	-DUSE_ASSERTS=OFF \
	-DDOUBLE_PRECISION=OFF \
	-DOBJECT_LAYER_BITS=32 \
	-DJPH_BUILD_SHARED=ON \
	-DJPH_SAMPLES=OFF \
	-DJPH_TESTS=OFF
cmake --build "$BUILD" --target joltc
echo "built $BUILD/lib/libjoltc.dylib"
