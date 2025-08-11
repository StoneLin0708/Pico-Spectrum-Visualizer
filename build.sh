#!/bin/bash
set -e

BUILD=$1
if [ -z "$BUILD" ]; then
    BUILD=Release
fi
BUILD_LOWER=$(echo $BUILD | tr '[:upper:]' '[:lower:]')

cmake -S . -B build/$BUILD_LOWER -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
    -DPICO_SDK_PATH=$PWD/pico-sdk \
    -DCMAKE_BUILD_TYPE=$BUILD_LOWER
cmake --build build/$BUILD_LOWER