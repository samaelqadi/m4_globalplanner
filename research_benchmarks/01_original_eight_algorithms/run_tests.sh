#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p build results
${CXX:-g++} -std=c++17 -O2 -DNO_WORK -Wall -Wextra tests/test.cpp -o build/m4_tests
build/m4_tests
