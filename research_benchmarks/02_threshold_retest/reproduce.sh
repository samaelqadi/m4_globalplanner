#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
python3 instrument_threshold.py
for s in retest boundary trap; do g++ -O2 -std=c++17 -Wall -Wextra -Werror "$s.cpp" -o "$s"; done
./retest 10 420731 > runs.csv
./retest 10 9843917 > holdout.csv
./boundary > boundary.csv
./trap > trap.txt
python3 summarize.py
g++ -O2 -std=c++17 pmu_probe.cpp -o pmu_probe
./pmu_probe > pmu.txt 2>&1 || true
