# M4 Global Planner V1 review

## Threshold-only update (T = 1.0)

The production header changes exactly one line: `2LL * local.weight <= 3LL * min_w` becomes `static_cast<unsigned>(local.weight) == min_w`. All interfaces, graph handling, search, trap safeguard, and execution tracking remain unchanged. Positive integer weights make the unsigned comparison exact. No runtime tuning parameter or instrumentation is added.

The strict C++17 validation pipeline was rerun with ASan/UBSan. All nine contract groups, including new exact shortcut-boundary and failed-slot checks, passed. All 69,632 differential comparisons passed against the released reference adjusted to the same 1.0 threshold in the temporary validation build only (69,243 identical; 389 verified sink detours). All paired measurement fixtures passed and their CSV remained byte-identical to the prior review; the original archived measurement references retain their original thresholds. The reference ZIP is unchanged. The prior review below is historical context. The full 35,280-mission threshold retest was not repeated for this one-line production patch; Gazebo and hardware testing remain pending.

The C++17 contract, differential and boundary tests passed with strict warnings, AddressSanitizer and UndefinedBehaviorSanitizer. They cover a 100,000-node directed chain, parallel edges, failed slots, stale feedback, route replacement, identity changes, exact integer weights, overflow and completion evidence.

## Confirmed defects and improvements

- A failed slot could still supply the minimum weight and change the direct-versus-FIFO decision. The minimum now considers dispatchable slots. Exhausting all source slots stops before allocating search labels.
- In the supplied terminal fork, the release visited A and B for cost 1. The reviewed planner visits A, C and B for cost 4. The two-edge witness justifies deferring B. The guard examines at most the current row and the other target’s row. Every move still requires its own acknowledgement.
- Across 69,632 first-decision comparisons, 69,243 matched the released V1 exactly. In all 389 differences the original entered a sink and the reviewed planner visited both remaining targets. Separate failure fixtures cover the corrected threshold and same-revision retries. The obsolete-route contract fixture now removes the obsolete onward edge explicitly. Separate fixtures exercise that edge when it remains available.
- FIFO stops at a pass boundary when every pending label costs at least as much as the best candidate. With strictly positive weights, no continuation can improve or tie that candidate. A queued improvement cheaper than the incumbent keeps the search running. Frontier checks preserve FIFO order and take at most one scan per pass. Worst-case fallback remains O(VE + V), including reconstruction. The local branch costs O(outdegree(A)), plus at most O(outdegree(C)) for the final-fork check.

The paired fixtures used identical slot-access hooks and heap accounting. Heap figures count live requested bytes inside the planner measurement window. Graph inputs were allocated before that window.

| Targeted measurement | Released V1 | Reviewed V1 |
|---|---:|---:|
| 32 publications × 1,024 edges, validation slot reads | 32,768 | 32,768 by default, 0 with upstream verification |
| 64-way local choice, decision slot reads | 130 | 64 |
| FIFO frontier, final two moves and terminal decision, slot reads | 1,028 | 8 |
| 4,093-movement chain, decision slot reads | 16,373 | 10,233 |
| 16,384 nodes, only outgoing slot failed at source 0, peak heap | 671,816 B | 16,464 B |
| Continuous shrink by one node, visitation flags inspected | 16,383 | 1 |
| Chain followed by one-node identity reset, live heap after reset | 247,784 B | 1 B |
| Same chain and reset, peak heap | 313,320 B | 313,320 B |

The first four fixtures preserved movement count, weighted cost and route hash. The checked install validates O(V + E) structure. The opt-in removes this structural scan. Reconciliation still processes supplied or retired exclusions, failure state, new IDs and, on a continuous shrink, the smaller of the present or absent ID ranges. Failure storage grows through the highest failed source and stores a slot mask only for each affected row.

## Findings retained or limited

- The archived 84 missions contain 108,295 publications, 323,998,778 edge checks and 106,682,031 row inspections. The benchmark supplies no producer certification. Full validation remains the default.
- Archived peak heap was 90,092 B for benchmark policy 2 and 571,864 B for released V1. At the V1 peak, 393,216 B came from traversal history. The public API exposes every acknowledged traversal in order, including revision and parallel-edge slot. Discarding records would break that contract. Replaying the 84 archived movement counts through a history-only fixture, 1.5× vector growth reduced peak to 287,744 B but increased allocations from 1,005 to 1,612 and relocated records from 235,436 to 395,308. The standard vector is retained. A much smaller new identity namespace now releases obsolete capacity. Stable IDs retain their history. Requested heap depends on the allocator and standard library.
- The archived lifecycle operation total of 631,134,374 and benchmark work total of 325,915,350 count different operations. The paired CSV gives comparable graph-access counts for original policy 2 and both V1 versions. These counts do not establish CPU cycles or a mission-wide speedup.
- Revision-local edge identity prevents a safe cross-revision failure blacklist. A producer that repeatedly republishes an infeasible edge can cause repeated attempts, at most once per failed slot per revision. Confirmed identity, execution settlement, evidence-gated completion and exact positive integer weights passed their targeted checks.
- Known connectivity can justify a detour. Partial observation and irreversible edges preclude a universal cost or coverage guarantee. Full mission performance and hardware cycles were outside this pass.

## Reproduce

From the extracted directory, with Python 3 and GCC supporting C++17, ASan and UBSan, run:

```sh
python3 validation/run_review.py work/build work/results
```

The script verifies the archived baseline SHA-256 and extracts original policy 2 and the released V1 from the included reference ZIP. It runs targeted fixtures only. In `validation/results/paired.csv`, generation 0 is original policy 2, 1 is released V1, 2 is reviewed V1 with default checks and 3 is reviewed V1 with verified upstream structure. Counters and allocator hooks reside in validation builds only.
