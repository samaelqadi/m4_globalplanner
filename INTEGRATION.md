# M4 Global Planner — corrected movement interface

## Scope

One input: a synchronized, immutable sparse weighted directed adjacency view, with execution state in the same delivery. The Weighted Graph producer owns graph maintenance, applies atomic incremental updates and supplies the complete read-only view. The planner borrows it; it does not reconstruct graph geometry, apply transport deltas, assign costs, detect frontiers from raw maps or copy trajectories. No additional input source or standalone planner adapter. Calls must be serialized and the borrowed view must remain alive and immutable until replaced. The producer or its transport layer owns any snapshot/delta decoding and synchronization.

The six supported movement types are CRAWL_FORWARD, CRAWL_BACKWARD, TAKEOFF, FLY, LAND and ROTATE. Straight/curved movements are opaque to the planner. For an independent ROTATE, supply a validated in-place turn between distinct node IDs with the same position and mobility mode and different headings. The cost function supplies zero weight. The planner preserves the supplied weight and requires execution feedback even for a zero-cost turn. Source/target headings are identified by their stable node IDs. Parallel edges retain distinct edge IDs.

## Input

`Planner::install(const WeightedGraph&)` receives a C++ adjacency view. This is not a ROS message decoder. The producer's flat node/edge wire arrays are represented as adjacency rows (source_id is implicit in each row). Names of C++ members `id`, `to`, `primitive` correspond to `node_id`/`edge_id`, `target_id`, `movement_type`.

- Metadata: schema_version (string), graph_id (string), graph_version (uint64), coordinate_frame (string), timestamp_ns (int64).
- Node: node_id (uint64), pose (x_m, y_m, z_m, yaw_rad, all binary64; mobility_mode GROUND/AIR), outgoing edges.
- Edge: edge_id (uint64), source_id (row), target_id (uint64), weight (finite nonnegative binary64), movement_type (enum), edge_revision (uint64), validated_at_ns (int64).
- Execution state: graph_id, graph_version, state_sequence (uint64), execution_id (optional uint64), edge_id (optional uint64), edge_revision (optional uint64), execution_status (optional enum), confirmed_current_node_id (optional uint64), timestamp_ns (int64). All command-specific fields must be present together or absent together. Initial idle state has no command-specific fields. IN_PROGRESS, SUCCEEDED, FAILED, STOPPED_EARLY, CANCELLED are supported. A confirmation can refer to an older graph version than the current graph, but not older than the dispatched movement's graph version. Matching uses graph instance, execution ID, edge ID and edge revision.
- Proposed optional completion field: verified_complete_revision (uint64), present only when upstream attests that agreed mission-completion criteria hold for that exact current revision. No criteria or source is assumed by this header.

IDs need not be consecutive; the full uint64 range is supported. Internal row indices are signed int (at most INT_MAX rows). Nodes/edges and ordering must be immutable for a given graph instance/version; any changes to the payload require a new revision. State sequence is independent of graph revision; repeat identical state or increment sequence when state fields change. No command-specific state is required before the first command. A graph-only update can retain the prior execution state. Retired graph instance IDs must not be reused. On a reset with outstanding execution, cancel and settle the old execution before accepting the new instance. Until settlement or valid current anchor is available, do not issue new movements.

## Output to execution interface / Local Planner

`Planner::next()` returns a status and optional command or cancellation. Example of MOVE payload (illustrative JSON, not a deployed wire protocol):

```json
{
  "graph_id": "mission-1",
  "execution_id": 42,
  "movements": [
    {"edge_id": 91, "edge_revision": 3},
    {"edge_id": 104, "edge_revision": 1}
  ]
}
```

This is an ordered list of selected feasible movements to the next unvisited node. Only the first edge is authorized by the execution_id; subsequent edges are advisory. Execute only once and await matching settlement delivered through the weighted graph before authorizing the next edge. The execution interface resolves validated trajectories and movement types from the original graph/trajectory store by (graph_id, edge_id, edge_revision); no graph pointer, poses, weights or copied trajectories are transmitted by the planner. Trajectory resolution, deduplication, authorization, cancellation transport and safe stop are external integration responsibilities. The planner emits one MOVE per issuance; subsequent calls return WAIT_EXECUTION or CANCEL while the command is outstanding. The sender must reliably deliver the command before calling next again; returned decision references are valid only until the next modifying call. An unrelated graph revision does not cancel an outstanding movement with an unchanged edge revision and endpoints. The remaining route is discarded on new graph revisions and selected again after settlement; no independent movement generation. If the outstanding edge is removed, its endpoints disappear, or its revision changes, CANCEL is latched until matching terminal execution feedback. A weight-only change with unchanged edge identity/revision does not cancel active execution, but subsequent decisions use new weights. Producer must atomically verify current edge authorization before execution. Do not use old advisory suffixes as authorization.

Cancellation payload example:

```json
{"graph_id":"mission-1","execution_id":42,"edge":{"edge_id":91,"edge_revision":3}}
```

A CANCEL decision requests safe cancellation; it does not assert that a physical stop occurred. Failure/cancellation/early stop never creates a successful traversal; that exact failed edge revision is excluded until revised or graph instance reset. A confirmed node is marked visited because upstream confirms occupancy, not because the planner commanded a movement. A matching SUCCEEDED is authoritative for completed traversal, including when a subsequent graph revision has removed or re-anchored the endpoint. No confirmed valid node means WAIT_GRAPH. If upstream reports failure or early stop with a new valid anchor, planning can resume from that anchor. Same-sequence conflicting state or unmatched current/future execution reports are rejected. A malformed publication with active execution requests cancellation.

Statuses: MOVE (new authorized first movement), WAIT_EXECUTION, CANCEL, WAIT_GRAPH, NO_REACHABLE_TARGET (known unvisited nodes exist but no available route), UNRESOLVED (known candidates exhausted), COMPLETE (verified upstream evidence for current revision, valid anchor and no outstanding execution), INVALID_INPUT, COST_OVERFLOW. ACTIVE is the mission-level state while exploration opportunities are available; WAIT states and CANCEL are execution/availability statuses. NO_REACHABLE_TARGET, COST_OVERFLOW and UNRESOLVED do not prove environmental completion.

## Exploration policy — coverage-aware Hybrid Weighted DFS–Nearest Neighbor 1.0

Preserve the weighted-graph-only interface and threshold 1.0. Select the cheapest eligible direct movement to an unvisited node when it equals the minimum eligible outgoing weight; otherwise use the existing bounded FIFO label-correcting search. Do not invent movements, reverse edges, or a return requirement.

Before taking a route that might abandon known exploration opportunities, check whether its edges have known direct reverse movements. If they all do, the route cannot reduce reachable candidates, so no graph-wide analysis is needed. If not, and more than one unvisited candidate exists, analyze the currently reachable graph using iterative Tarjan strongly connected components and a sink-first dynamic program. Each component contains mutually reachable nodes. The score of a component is its remaining unvisited count plus the maximum downstream score. Finish remaining candidates in the current component before crossing an irreversible component boundary; when crossing is necessary, choose a continuation that retains the largest attainable candidate count. Search for the cheapest next unvisited node among these eligible movements. This replaces the narrow two-target sink safeguard. Once analyzed, reuse component data within the same immutable graph revision and decrement the component's remaining count on confirmed occupancy. Invalidate on new revisions, failures, unexpected anchors or resets. No new environmental inputs or graph maintenance are introduced.

The objective is lexicographic: preserve the maximum attainable number of currently known unvisited candidates, then minimize the cost of the next exploration route. On a fixed known graph with successful execution, finite representable route sums and no new information, this preserves the maximum candidate count achievable by any directed walk. Proof: a walk can visit every vertex of a strongly connected component, but after leaving it can follow only one path through the component DAG. The maximum remaining count is the component count plus the best downstream continuation. Within-component moves do not lose access; crossing only when its count is exhausted and choosing a maximum-scoring successor preserves that bound. A shortest eligible route to the next candidate is selected subject to binary64 precision. This is not a minimum-total-cost tour or a guarantee about future graph updates. If an irreversible branch is the best remaining continuation, take it; no mandatory return. Stop selecting movements when no reachable candidates remain. Previously visited nodes are transit only when needed to reach an unvisited candidate.

**Relevance limitation:** the current graph has no frontier labels, coverage equivalence, or human-relevance evidence. Do not guess that two heading-dependent nodes are redundant from equal XYZ. All unvisited node IDs remain candidates unless upstream supplies mission completion evidence. The planner avoids pointless returns and preserves known candidates; it cannot certify physical coverage or eliminate all physically redundant exploration using this interface alone.

Additional analysis: O(V + E) expected time with hash lookups, O(V) working space, no recursion. A direct reverse-edge check scans the selected route destinations' outgoing rows; the component analysis is lazy and cached per valid graph view. Existing FIFO search and history costs are unchanged; the added cache is O(V). Actual CPU cycles are not measured.

## Confirm before actual integration

1. Local Planner/execution interface: agree on trajectory resolution and tracking, first-edge-only authorization, reliable command/cancellation delivery, stale-command fencing, deduplication and safe stop. Graph producer supplies the actual trajectory lookup mechanism. Confirm exact mobility enum encoding and initial idle-state encoding. The first-edge execution ID applies only to the first entry, never the advisory suffix.
2. Weighted Graph producer: agree on state-sequence/revision semantics above and upstream immutable adjacency-view lifetime, old-execution settlement on graph reset, and when a trajectory/authorization change increments edge_revision. Ensure synchronized atomic delivery. No separate planner input is needed.
3. Mapping/producer: define actual completion criteria, evidence and schema. The optional revision-attestation field is proposed; absent evidence, do not publish it.

## Validation

Run `bash validation/run_tests.sh`. Strict C++17 and ASan/UBSan passed all 15 groups, including 2,500 randomized graphs, 18,708 fresh route decisions against an independent reachability/cost reference, 500 brute-force state-space cross-checks, a 100,000-node sparse chain, complex traps, removed/reintroduced return routes, failed movements and no unnecessary return. Unit tests use graph-level fixtures; they do not validate physical movement geometry.

See `benchmark/README.md` and `benchmark/verified_summary.csv` for the complete paired held-out comparison. It uses 720 paired scenarios (1,440 missions), on synthetic heading-dependent graphs with three cost profiles and two visibility regimes, with and without reciprocal ground edges. Independent known-graph reference checks 176,940 fresh decisions from the fixed planner; zero avoidable candidate-count losses and zero route cost excess relative to the coverage-preserving cheapest-next-candidate reference. On the fully supplied directed graphs, coverage equals the maximum achievable graph-node count in every run. Incremental discovery still cannot guarantee the hindsight optimum. No invalid edges selected. Reversible scenarios preserve exact visited sets, costs and movement counts. The added tracked operation counts are not CPU-cycle measurements. The actual corrected graph generator, physical trajectories, ROS integration and Gazebo remain untested. The original archive is unchanged.
