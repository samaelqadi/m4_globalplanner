#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p build
CXX=${CXX:-g++}
if [[ "${1:-}" == "--cycles" ]]; then
  # Pin to one core only if M4_CPU is explicitly provided and available.
  # Cycle build has no operation counters or allocator hooks. No software timers.
  "$CXX" -std=c++17 -O3 -DNO_WORK -Wall -Wextra src/main.cpp -o build/m4_cycles
  root=results_cycles
  binary=build/m4_cycles
else
  "$CXX" -std=c++17 -O3 -Wall -Wextra src/main.cpp -o build/m4_operations
  root=results_reproduced
  binary=build/m4_operations
fi
mkdir -p "$root"/{primary,holdout,static}
run() {
  if [[ -n "${M4_CPU:-}" ]]; then taskset -c "$M4_CPU" "$binary" "$@"; else "$binary" "$@"; fi
}
run 48 83017 "$root/primary/"
run 24 638841329 "$root/holdout/"
run 12 83017 "$root/static/" static
python3 summarize.py "$root"
