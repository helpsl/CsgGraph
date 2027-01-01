#!/bin/bash
# newer.sh ZIP_FOLDER: the package test without CMake, for a container that has only a compiler.
set -e
here=$(dirname "$(realpath "$0")")
zip=$(realpath "$1")
out=$(mktemp -d)
g++ --version | head -1
for standard in 20 23; do
    g++ -std=c++$standard -shared -fPIC -I"$zip/include" "$here/probe.cpp" "$zip"/lib/libCsgGraph.a "$zip"/lib/libCsgGraphCore.a \
        "$zip"/lib/libTK*.so -Wl,-rpath,"$zip/lib" -o "$out/libprobe.so"
    g++ -std=c++$standard "$here/main.cpp" -o "$out/package_test"
    echo "C++$standard:"
    LD_LIBRARY_PATH=$(dirname "$(g++ -print-file-name=libstdc++.so)") "$out/package_test" "$out/libprobe.so" \
        "$here/../../examples/bearing_bracket.geom.json" "$zip/bin/csg_evaluator"
done
