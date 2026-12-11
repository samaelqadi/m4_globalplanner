# M4 — Online indoor exploration algorithm comparison

## 1. Project and scope
M4 is a crawling/flying indoor search-and-rescue robot. It starts with no map, has restricted forward observations, receives a gradually revealed weighted graph, has no predefined final destination and does not need to return to the starting node. Graph generation and graph maintenance, mapping, edge weighting, perception, battery monitoring and control are outside the global planner. Its environmental input is the current sparse directed weighted adjacency list, read-only. It also needs confirmed current node and stable graph revision metadata. It selects exploration opportunities, routes through currently known feasible edges, tracks exploration progress and reacts to a new graph. It must never treat no reachable known target as proof the physical mission is complete.

## 2. Testing pipeline
1. Seed a randomized indoor floorplan with connected rooms, door openings, corridors, walls, windows, low/tall obstacles, gaps, steps and inter-floor stair links. Four scale classes; 1–3 floors. Geometry is simplified grid-based, not measured real buildings or a physics/SLAM simulation.
2. Generate directed feasible edges only. Crawl stays on adjacent free cells. Gap and step crossings and modeled stair shafts are flight only. A low-obstacle bypass flight is inserted only if its modeled cost is strictly below the cheapest crawl detour in the initial graph; no flight through walls, windows or tall obstacles. Direction-specific crawl restrictions are added without removing the intended spanning routes. Flight clearance and shaft geometry are modeled assumptions; not verified M4 hardware capabilities. Costs are synthetic positive asymmetric integers (crawl 8–15, flight costs depend on modeled action); no cost function is called by planner and no real energy/battery measurement is inferred. Gap/step flight edges mean direct crawling across the discontinuity is infeasible; a cheaper crawl detour can still be selected. Cost units and lengths are model units, not joules/metres.
3. Initialize only the starting region. At each first arrival, model successive restricted forward inspections that reveal incident feasible segments and verified reverse edges, if present. This is an abstraction of local discovery, not a sensor raycast or 360-degree instant view; a turning/inspection protocol and its costs need confirmation with the sensor/controller teams. No room is assumed visible from outside. Discovery IDs are opaque, dense and allocated as observed. Ground-truth graph is never passed into the planner.
4. Give each of the eight policies a fresh world and planner on the identical seed, weights, start, and dynamic closure schedule. Every 47 executed transitions in the dynamic scenario, the upstream graph alternates a non-tree crawl-edge-pair closure/reopening. This is a transition-index schedule, not a common physical timeline; the same deterministic rule applies to all algorithms. Paths are checked against both the revealed graph and current hidden ground truth. The planner has no simulator, map or weight-generation access.
5. Terminate a trial on no reachable known unvisited node, invalid edge, stall or step limit. Independently check reachable-node completion with the hidden graph. Report disconnected free cells as unresolved. No forced return.
6. Generate the next map only after all eight policies finish. Rotate policy run order. 48 primary dynamic maps (seed base 83017); 24 disjoint holdout dynamic maps (638841329); 12 static scenarios repeat the first 12 primary maps. 72 unique seeds, 84 scenarios, 672 main runs. Initial pilot runs exposed route-switching stalls and weight-scale assumptions; these were corrected, then the reported trials were rerun. Holdout seeds were changed after pilot tuning. No fixed physical motion time or software timers.

### Complexity of the generated environments
228–3,007 reachable nodes, 736–9,423 directed edges, 1–3 floors, up to 119 generated room partitions, 341 obstacle cells, 30 windows, 36 gaps, 36 steps, 6 stair connections, 146 one-way restrictions per map. There are 107,294 reachable-node instances across 84 scenarios; 106,829 are tagged relevant. There are also 2,169 free-cell instances outside the initial reachable set. These are unresolved; not proof of completed building coverage. The 465 low-priority/irrelevant tags are synthetic degree-one cells, not proven human-size geometry; they are never revealed to the planner. Every policy visits them because graph weights alone do not establish safe exclusion. Their entry costs are recorded, but full avoidable exploration cost is not established.

## 3. Algorithms implemented
The policies use the same source-driven FIFO label-correcting route search when needed, **not Dijkstra**. It relaxes directed edge costs from the current node without a predefined destination, considering unvisited nodes as terminal candidates (so discovery occurs before routing beyond them). Positive integer weights allow pruning by known candidate cost. Candidate-to-candidate estimates for lookahead can traverse the currently revealed graph. Common route commitment avoids oscillating between candidates; cached next edges are validated, and a remap or fresh discovery invalidates the cache. No graph is copied by the planner. The benchmark policies are named M4 adaptations, not exact reproductions of original undirected, return-to-start algorithms; their published competitive bounds do not carry over.

| ID | Algorithm | Exact implemented policy |
|---|---|---|
| 0 | Weighted DFS | Cheapest direct unvisited neighbor; otherwise prioritize candidate adjacent to most recently visited node, break ties by route cost. |
| 1 | Nearest Neighbor (baseline) | Lowest known route cost to next unvisited node; direct shortcut if its cost is no greater than the minimum outgoing weight. |
| 2 | Hybrid Weighted DFS–NN | Direct cheapest unvisited neighbor if its cost ≤ 1.5 × cheapest outgoing edge; otherwise capped NN search. The 1.5 is a dimensionless prototype policy parameter, not a hardware threshold or duration. |
| 3 | Backtracking-aware | Score 16d − min outgoing weight × (2 × known unvisited-neighbor count + known candidate degree + 2 if candidate is adjacent to most recently visited node). Lower score first. |
| 4 | Blocking-inspired | Penalize expensive candidate entry: score 2d + 2max(0, final entry weight − min outgoing weight). Defer rather than permanently block. |
| 5 | Hierarchical DFS-inspired | Search using an edge-weight threshold starting at minimum outgoing weight and doubling until a reachable candidate exists; choose by recency then path cost. |
| 6 | Limited lookahead | Consider the four cheapest reachable candidates and choose the lowest projected two-target route cost. |
| 7 | Receding horizon | Same bounded candidate set; evaluate projected sequences of up to three targets. Recompute at discovery or remap, execute only the committed next segment. |

### Big O analysis
V/E are currently revealed vertices/edges, F is candidate count, Δ is maximum outgoing degree, L is cached path length, B=4 is lookahead candidate cap, H≤3 is horizon, W is maximum admissible edge weight (positive integer model). FIFO label correction worst-case O(VE) for the additive shortest-path search; not assumed O(E log V). Candidate scoring scans O(V+E) in the worst case; initial arrays reset O(V). Reconstructing/committing a route is O(L+Δ); cached step is O(Δ). Upstream graph storage is O(V+E), outside planner; planner auxiliary storage O(V+L+B²), generally O(V) for bounded B. Vector growth is amortized, not constant worst-case per growth. A remap clears route (O(L) worst-case) and replans as required. Per-mission bound is the sum of search/selection/route work across actual decisions, not one graph traversal.

| Policy | Local shortcut | Worst-case fresh decision |
|---|---|---|
| Weighted DFS | O(Δ) amortized apart from state growth | O(VE+V+E) |
| Nearest Neighbor | O(Δ) under safe condition | O(VE+V) |
| Hybrid | O(Δ) under branch rule | O(VE+V) |
| Backtracking-aware | None beyond common cache | O(VE+V+E) |
| Blocking-inspired | None beyond common cache | O(VE+V) |
| Hierarchical DFS-inspired | None beyond common cache | O((VE+V) log W + E) |
| Limited lookahead | None beyond common cache | O((B+1)VE + VB + B² + V) |
| Receding horizon | None beyond common cache | O((B+1)VE + VB + B³ + V) |

For all policies best-case cached step O(Δ); actual average/amortized search complexity is not established analytically because the graph distribution and target history affect search. Operation counts by graph size in raw CSV permit empirical scaling analysis. No claims of exact universal average-case order.

## 4. Metrics and results
Baseline = Nearest Neighbor. Pooled ratios = sum of metric across matched scenarios divided by baseline sum. Median paired ratios are additionally provided in `summary.csv`. Completion and safety precede any performance comparison. All 672 missions completed reachable-node traversal with zero invalid movements, zero observed stalls and zero missed reachable relevant nodes. This does not guarantee victim detection or physical coverage. Route cost is sum of executed supplied edge weights; distance is model units; repeats are repeated directed segments; reverse traversal cost records edges whose reverse was previously executed; avoidable flight means a strictly cheaper **known** crawl route to that flight endpoint existed at decision. These are diagnostic metrics, not proofs every repeat/flight is unnecessary. No hardware battery, measured energy or physical mission durations.

| Algorithm | Cost units | Cost × NN | Work proxy × NN | Reverse cost | Flights | Peak planner heap payload bytes |
|---|---:|---:|---:|---:|---:|---:|
| Weighted DFS | 1,846,041 | 1.0333 | 0.6172 | 377,684 | 3,421 | 90,220 |
| NN | 1,786,625 | 1.0000 | 1.0000 | 287,457 | 2,148 | 90,116 |
| Hybrid | 1,786,625 | 1.0000 | 0.6546 | 287,457 | 2,148 | 90,092 |
| Backtracking-aware | 1,774,420 | 0.9932 | 3.5288 | 283,998 | 2,217 | 90,196 |
| Blocking-inspired | 1,806,277 | 1.0110 | 3.4335 | 304,635 | 1,785 | 90,052 |
| Hierarchical DFS-inspired | 2,190,697 | 1.2262 | 2.3379 | 622,968 | 542 | 90,172 |
| Limited lookahead | 2,037,508 | 1.1404 | 17.5026 | 448,582 | 2,248 | 119,580 |
| Receding horizon | 1,924,843 | 1.0774 | 17.7876 | 358,491 | 2,353 | 114,572 |

All 84 trials complete per algorithm. Work proxy = sum of tracked adjacency inspections, vertex checks, queue push/pop operations, score updates/comparisons as instrumented, logical array resets, relaxation/path-trace counts, visit updates and selected explicit function entries. **Not an instruction count, hardware cycles, or a calibrated cost model.** It omits operations and all components have different actual CPU costs; the proxy is useful only as preliminary evidence. Peak heap payload is requested bytes via instrumented allocator scoped to planner, excludes allocator headers, stack, code, upstream graph and process RSS. Allocation and function entry counts (selected planner functions only; not all compiler/STL calls) are recorded. Communication/serialization costs are not measured because the simulator uses a borrowed graph reference. Instruction/cache/branch hardware metrics unavailable. No arbitrary cycle estimates. Avoidable flights: Weighted DFS 5; all other policies 0 under the known-route definition. All policies visited 465 synthetic irrelevant tags; no validated relevance-filter feature. For full measurements see CSV.

### Route optimality
For large maps the exact offline optimum is not solved. A valid loose lower bound sums cheapest incoming edge for every required reachable node except start (ignores travel between targets and dynamic closures). Hybrid cost is 73.79% above this lower bound; this is an upper bound on relative gap to a positive true optimum, not its measured exact gap. Hybrid is 1.25% above the per-map best observed portfolio reference (the best completed policy on each identical scenario), which is not an offline optimum either.

An independent finite-state oracle over (visited subset, current node) computes the exact minimum open traversal cost on 120 tiny directed static graphs (2–8 nodes), no required end or return. All eight policies are also evaluated with gradual graph reveal on those tiny fixtures. Hybrid/NN total online cost 6,125 versus exact pooled optimum 4,863: pooled gap 25.95%, median paired gap 11.81%. These tiny fixtures validate feasibility and comparison method; they do not establish a bound for complex floorplans. See `tiny_oracle.csv`.

### CPU core cycles and overhead
The host exposes no CPU PMU device, and the direct `perf_event_open(PERF_TYPE_HARDWARE, PERF_COUNT_HW_CPU_CYCLES)` probe returned ENOENT (`No such file or directory`). No cycle results were recorded. No TSC ticks, timers, seconds, simulated cycles, or conversions were used. The uninstrumented NO_WORK benchmark build can run the same test suite on supported Linux hardware. PMU scopes cover planner construction, each decision and teardown, excluding upstream simulation/evaluation; empty measured regions are probed separately. Kernel/hypervisor cycles excluded; this does not measure full system/interface overhead. Record total, maximum and p95/p99 decision cycles, then compare ratios vs NN. Empty-region cycles are a partial instrumentation-overhead check, not a complete accounting of counter system-call overhead. Repeat PMU runs on a pinned target core and inspect validity. Function-specific CPU cycles, cache effects, IPC, communication overhead, and real deployment measurement remain to be verified. The work-count build is separate from the PMU build so profiling hooks do not contaminate cycle measurements.

### Why Hybrid is the provisional winner
All pass the model correctness gate. Hybrid matches NN movement cost in every one of the 84 paired scenarios while reducing tracked work by 34.54%, search calls from 51,482 to 22,273 (56.74% fewer), and allocations from 353,033 to 258,381 (26.81% fewer). It has 0.69% greater movement cost than the lowest pooled-cost policy, Backtracking-aware, but 81.45% less tracked work. Compared with Weighted DFS it reduces weighted movement cost by 3.22% and reverse traversal cost by 23.89%, using 6.06% more tracked work. The three policies form the provisional cost/work Pareto trade-off; Hybrid is the balanced recommendation, not a proven globally optimal route or definitive CPU-cycle winner. The result is consistent on primary, holdout and static sets; no arbitrary weighted score was used. The low-overhead direct-action shortcut explains the measured work reduction. Re-evaluate on actual hardware and actual upstream weights before deployment. Hierarchical/Blocking are adaptations; do not infer original algorithms' theoretical rankings from these measurements.

## 5. Verification
- 120 randomized small directed graphs: all-source label-correcting results compared with Floyd–Warshall; 960 full-known policy traversals and 960 online gradually revealed traversals checked against exact open-walk oracle.
- All 8 policies: isolated target, newly connected target, smaller graph replacement, no fixed endpoint; cached route invalidation tested.
- 40 additional independent randomized floorplans: 167,456 feasible directed edges and 5,996 flight edges checked; obstacle bypass cost condition checked with independent bounded Bellman–Ford.
- AddressSanitizer and UndefinedBehaviorSanitizer tests passed in uninstrumented build.
- First primary map reproduced exactly after source split; uninstrumented build reproduced route metrics.
- Tests are finite, not exhaustive certification. See logs.

## 6. Remaining blockers and assumptions
Actual graph schema, stable IDs/remap semantics, positive weight scale/representation, current-node feedback, upstream feasibility decisions, turning/sensing protocol, meaning of exploration completion, human-size exclusion evidence, dynamic changes that disconnect entire branches or move nodes, real map validation and target PMU benchmarks. Simulation tests mostly preserve reachable connectivity; directed trapped cases require an explicit unresolved status, not a successful mission. Deployment wrapper must return WAIT/UNRESOLVED when no known reachable target remains, rather than silently declare physical clearance. The prototype returns -1 for this condition. Use actual sensor geometry, non-ideal localization, real indoor graphs and actual weights to validate before claiming rescue performance. The candidate filter does not assume room visibility or access raw sensor/map data.

## 7. References
- Megow, Mehlhorn & Schweitzer, *Online graph exploration: New results on old and new algorithms*, Theoretical Computer Science (2012). https://www.sciencedirect.com/science/article/pii/S0304397512006445 — relevant family and original assumptions, not a proof for our adaptations.
- Linux `perf_event_open(2)`: https://man7.org/linux/man-pages/man2/perf_event_open.2.html — hardware CPU cycles event and permissions.
