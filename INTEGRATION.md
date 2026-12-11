# M4 Global Planner V1

Include `m4_global_planner.hpp` in place of the benchmark header. It retains `m4::Adj` and `Edge { int to, w, mode, len; }`. Row indices are node IDs. Supply feasible directed edges with exact positive integer weights. Flight rules remain upstream.

## Event interface

- **Graph arrival.** Call `install(revision, graph, confirmed_node, identity[, verified_exclusions])`. Keep the borrowed graph immutable. Use increasing revisions for growth, replacement, edge edits, row reordering and exclusion changes. A replay must repeat the original confirmed node, identity guarantee, graph object and exclusion set. Order and duplicate exclusions are immaterial. Conflicting metadata retires the revision.
- **Structural checks.** By default the planner validates every destination and weight in a newly installed graph. Call `install(revision, graph, confirmed_node, identity, exclusions, m4::EdgeValidation::verified_upstream)` only when the producer has already verified every destination indexes this exact snapshot and every weight is positive. This skips the duplicate scan. A false attestation can cause invalid indexing. Position, size, revision, identity, exclusions and settlement checks still apply.
- **Identity.** Use `Identity::continuous` only with verified identity for retained and restored IDs and a position consistent with acknowledged execution. Otherwise use `Identity::new_namespace`. This resets node history at the confirmed position and retains cumulative mission cost. Exclusions require evidence for each revision. Excluded nodes remain available for feasible transit.
- **Dispatch.** Call `next()` after an event. On `MOVE`, execute only `path[0]`. Its identity is `(revision, from, slot)`. Read its destination from `to` and its metadata from `graph[from][slot]`. The borrowed path ends at `path[length-1].to` and costs `path_weight`. Repeated requests return the same ticket. Copy any needed step before the next state change.
- **Settlement.** Call `acknowledge(revision, ticket, Execution::arrived, destination)` on confirmed arrival, or pass `Execution::did_not_move` and the confirmed source. Failure defers that slot until graph change. Stale or duplicate acknowledgements return false. Contradictory position on the outstanding ticket suspends dispatch until reconciled.
- **Failed movements.** A failed slot also leaves the local minimum-weight calculation for that revision. Edge slots have revision-local identity. Have the producer withdraw a failed transition while it remains infeasible. Republishing it can make it eligible again.
- **Replacement.** Fence old commands at the executor. Call `expect(new_revision)` before mutating or releasing the old graph, or directly install an immutable replacement. If a ticket is outstanding, installation returns false. Settle it in its original revision and namespace, then install the new snapshot.
- **Transport.** Serialize planner events. Deduplicate tickets and check revisions at execution. Use a fresh transport session for each planner instance.

## Progress and termination

`start()`, `current()`, `was_visited()`, `visited_nodes()` and `history()` report confirmed occupancy and traversals in this namespace. `total_weight()` spans the mission. With an installed graph, `active_candidates()` counts eligible unvisited nodes and `absent_unvisited()` counts missing unvisited IDs.

| Status | Meaning |
|---|---|
| MOVE | First path step pending. |
| WAIT_GRAPH | Awaiting an installable snapshot or settlement during replacement. |
| NO_REACHABLE_TARGET | Active candidates exist beyond currently available directed paths. |
| UNRESOLVED | Active candidates exhausted. Mission evidence outstanding. |
| COMPLETE | `confirm_complete(revision)` accepted verified mission-wide evidence, including physical coverage and absent areas. Requires settled execution and zero active candidates. |
| INVALID_INPUT | Invalid graph, conflicting revision, contradictory feedback or exhausted numeric range. A conflicting snapshot requires a newer revision. |

Policy 2 uses a 1.0× threshold: choose the cheapest eligible direct unvisited candidate only when its weight equals the minimum dispatchable outgoing edge weight; otherwise run the bounded FIFO search. With positive weights this shortcut cannot be more expensive than the cheapest immediate exploration route. One narrow safeguard changes a direct choice. If exactly two eligible targets remain and the selected target B has an empty outgoing row, an available A→C→B route can visit both. The planner issues A→C first if both weights fit the cumulative cost range. An empty row describes the current snapshot only. More complex traps and later changes can still prevent exploration.

The adapter supplies the controller protocol, revision guarantee, identity attestation and exclusion/completion evidence. The benchmark weight type is `int`. Integrations with fractional weights need a separately specified exact representation. Confirmed traversal history grows with acknowledged movements in the current identity namespace.
