#!/usr/bin/env bash
set -e

BUILD_TYPE="Release"
UPDATE=false
BUILD_BENCHMARKS="OFF"

for arg in "$@"; do
    case "$arg" in
        --update)
            UPDATE=true
            ;;
        D|debug|Debug|DEBUG)
            BUILD_TYPE="Debug"
            ;;
        R|release|Release|RELEASE)
            BUILD_TYPE="Release"
            ;;
        B|bench|--bench|benchmark|--benchmark)
            BUILD_BENCHMARKS="ON"
            ;;
        *)
            echo "Unknown argument: $arg"
            echo "Usage: $0 [--update] [D|R] [B|--bench]"
            exit 1
            ;;
    esac
done

echo "Build mode: $BUILD_TYPE (Update mode: $UPDATE, Benchmarks: $BUILD_BENCHMARKS)"

if [ "$UPDATE" = false ]; then
    rm -rf build
fi

# Only configure if build/ does not exist yet (or was wiped by clean build)
if [ ! -d build ]; then
    cmake -B build -S . -DCMAKE_BUILD_TYPE="$BUILD_TYPE" -DBUILD_BENCHMARKS="$BUILD_BENCHMARKS"
else
    # In update mode, update the benchmark option in cache
    cmake -B build -S . -DBUILD_BENCHMARKS="$BUILD_BENCHMARKS"
fi

cmake --build build --config "$BUILD_TYPE" -j"$(nproc)"