#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORK="${MESH_VALIDATOR_VERIFY_DIR:-/tmp/mesh-collision-validator-verify-$$}"
CXX="${CXX:-g++}"
CMAKE="${CMAKE:-cmake}"

VALIDATOR_SRC="$ROOT/src/BulletCollision/CollisionShapes/btMeshCollisionValidator.cpp"
CORE_TEST="$ROOT/test/MeshCollisionValidation/btMeshCollisionValidator_test.cpp"

mkdir -p "$WORK"

echo "[1/7] Compiling core tests with strict warnings..."
"$CXX" -std=c++11 -O2 -g -Wall -Wextra -Wpedantic -Werror -I"$ROOT/src" \
	"$CORE_TEST" "$VALIDATOR_SRC" -o "$WORK/core-test"
"$WORK/core-test"

echo "[2/7] Running AddressSanitizer and UndefinedBehaviorSanitizer..."
"$CXX" -std=c++11 -O1 -g -Wall -Wextra -Wpedantic -fsanitize=address,undefined \
	-fno-omit-frame-pointer -I"$ROOT/src" \
	"$CORE_TEST" "$VALIDATOR_SRC" -o "$WORK/core-asan"
ASAN_OPTIONS=detect_leaks=1:abort_on_error=1 \
UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
"$WORK/core-asan"

echo "[3/7] Running ThreadSanitizer concurrency checks..."
"$CXX" -std=c++11 -O1 -g -Wall -Wextra -Wpedantic -fsanitize=thread \
	-fno-omit-frame-pointer -I"$ROOT/src" -pthread \
	"$CORE_TEST" "$VALIDATOR_SRC" -o "$WORK/core-tsan"
TSAN_OPTIONS=halt_on_error=1:second_deadlock_stack=1 \
"$WORK/core-tsan"

echo "[4/7] Configuring Bullet CMake verification build..."
"$CMAKE" -S "$ROOT" -B "$WORK/cmake" -DCMAKE_BUILD_TYPE=Release \
	-DBUILD_UNIT_TESTS=ON \
	-DBUILD_EXTRAS=OFF \
	-DBUILD_CPU_DEMOS=OFF \
	-DBUILD_BULLET2_DEMOS=OFF \
	-DBUILD_BULLET3=OFF \
	-DINSTALL_LIBS=OFF \
	-DBUILD_SHARED_LIBS=OFF

echo "[5/7] Building CTest targets and BulletCollision..."
"$CMAKE" --build "$WORK/cmake" \
	--target MeshCollisionValidatorTest MeshCollisionOverheadBench \
	MeshCollisionBuildGuardTest MeshCollisionPerformanceBench \
	--parallel 4

echo "[6/7] Running CTest MeshCollisionValidation suite..."
ctest --test-dir "$WORK/cmake" -R 'MeshCollision' --output-on-failure

echo "[7/7] Running explicit performance budget check..."
"$WORK/cmake/test/MeshCollisionValidation/MeshCollisionPerformanceBench" 256 20

echo "Mesh collision validator verification completed successfully."
echo "Artifacts and temporary builds are under: $WORK"
