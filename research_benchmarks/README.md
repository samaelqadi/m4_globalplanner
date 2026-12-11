# M4 global planner — reproducible research evidence

Historical benchmark sources are isolated here. Do not use the historical headers as deployment code. The root `m4_global_planner.hpp` remains the production version. The final coverage comparison is in `../benchmark/`, and the production tests are in `../validation/`.

## Reproduce on Linux / WSL

Use GCC with C++17, Bash, Python 3 and pandas (for the Python summaries). Run commands from the repository root. Keep the committed CSV files as the reference; use a separate clone or working copy for reruns that overwrite outputs. Fixed random seeds reproduce the same scenarios with the same C++ standard library and compatible floating-point environment. Hardware counter availability, memory allocation details and platform-dependent random distributions may differ.

| Experiment | Directory | Instructions |
|---|---|---|
| Original eight algorithms | `01_original_eight_algorithms` | `bash run_tests.sh`, `bash run_benchmarks.sh` |
| Threshold sweep | `02_threshold_retest` | `bash reproduce.sh` |
| Three-way comparison | `03_three_way` | Follow its README |
| Corrected movement model | `04_corrected_model` | Follow its README |
| Final coverage safeguard | `../benchmark` | Follow its README (includes independent reference checks) |
| Production correctness | `../validation` | `bash run_tests.sh` |

## Environment design

The first stage generates building-like floor grids with randomized room partitions, doors, furniture, floor discontinuities, flight links, one-way restrictions and closures/reopenings. The threshold and three-way experiments additionally cover abstract trees, grids, directed rings, partitioned grids, one-way branches and sparse directed graphs with independent cost profiles. The corrected model represents each accessible ground cell by four heading states; straight and curved crawl transitions respect the synthetic free-cell constraints, backward movement availability varies, and selected gap bridges have distinct air states and takeoff/fly/land edges. Some fixtures permit reciprocal crawling; others deliberately contain irreversible transitions. Parallel edges and differing cost profiles are included. Fully supplied and incrementally revealed graphs are tested separately. The final coverage benchmark uses the corrected synthetic fixture model.

These are graph-level experiments, not actual Graph Generation output or a physical robot simulation. Operation counts are not CPU cycles. Historical comparisons are separate from the final coverage-fix comparison; do not present them as one experiment.
