# M4 global planner — online exploration benchmark

**Status:** Tested research prototype. Provisional recommendation: Hybrid Weighted DFS–Nearest Neighbor. Not a deployment-certified rescue planner. Hardware CPU-cycle comparison remains blocked on this VM; operation counts are not cycles.

## What to open
- `docs/benchmark_report.md`: project scope, assumptions, algorithms, complexity, metrics, measured results, decision and limitations.
- `include/planner.hpp`: standalone global-planner logic. The planner takes a const sparse directed weighted adjacency list, the current node ID and a graph replacement/remap revision. It does not own or modify the graph.
- `src/main.cpp`: synthetic indoor generator, upstream graph revelation, mission simulator, instrumentation and runner. These are test infrastructure, not deployed planner responsibilities.
- `tests/test.cpp`: independent small-graph oracle, directed shortest path verification, remap tests and geometric feasibility checks.
- `results/{primary,holdout,static}/`: raw per-map metadata, eight paired runs per scenario, example ASCII floorplans and execution logs.
- `results/summary.csv`: aggregate metrics. `results/tiny_oracle.csv`: exact offline comparison on 120 tiny graphs. `results/cycles_probe/`: actual failed hardware-counter probe, not estimated cycles.
- `docs/CODEX_REVIEW.md`: specific verification and follow-up checklist.

## Reproduce on Linux
Requirements: C++17 compiler (GCC), Python 3, Bash. No third-party Python packages. No software timers. The Linux benchmark wrapper uses perf_event_open for direct hardware core cycles only in the uninstrumented build.

```bash
bash run_tests.sh
bash run_benchmarks.sh
# For real hardware cycle measurements on supported hardware:
M4_CPU=2 bash run_benchmarks.sh --cycles
```
Choose an actually available CPU ID for `M4_CPU`, or omit it. For rigorous cycle comparisons pin the same physical core, prevent unrelated workloads, use consistent frequency/thermal configuration, repeat runs and retain raw counter data. If the PMU event cannot be opened, cycle fields stay blank; never infer them from work counts. The two benchmark configurations produce separate output directories. The provided baseline is NN = 1.0×.

For additional randomized maps: after building, `mkdir -p results_extra && build/m4_operations 100 123456 results_extra/` (first argument number of maps, second base seed, third output directory, optional fourth `static`). Each map is generated once and all eight algorithms run before the next map. New seed groups and higher map counts are supported. The scale is selected by trial index modulo four. No final target or return-to-start requirement.

## Planner interface contract (prototype)
`m4::Planner planner(2);` selects the hybrid. `int index = planner.choose(graph, current_node, remap_revision);` returns an outgoing adjacency index or -1 if no reachable unvisited known target exists. This is **not** a guarantee the building is clear. Call after each confirmed executed edge or received revision. IDs are dense stable nonnegative integers; do not reuse IDs for different physical nodes. All edges have strictly positive integer weights and valid destination IDs; cumulative cost must fit below `INF`. If an upstream graph replaces its ID namespace, the adapter must reset or reconcile exploration state; if a remote graph is serialized, its decode/receive cost must be separately measured. Graph must remain immutable during a decision. The cached route is invalidated on a new remap revision or arriving at a newly visited node. `mode` and `len` are simulator metadata/edge identity and are not used to compute costs. The upstream module determines feasibility. The current robot node and graph revision are navigation/interface metadata, not a map or cost function input.

The graph may grow or be replaced by a new upstream graph with stable IDs; the benchmark uses growth plus closures/reopenings and unit-tests graph replacement. Integration with the team's actual message schema, sensors, cost weights, and controller is not included.
