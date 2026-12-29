# Observation mode

Install the weighted graph and confirmed execution state using the existing [movement interface](history/INTEGRATION_376ca0f.md). Its earlier exploration objective is superseded here. The graph is immutable and borrowed. Serialize calls.

1. Use exploration.candidates(states, seen, observations, radius, near) with NumPy and SciPy. Supply state ID to (x,y,z,yaw,mode) tuples with WALK or FLY, verified scanned poses, and observed (array, origin, cell pitch) layers in y,x or z,y,x order with XYZ-order origins. Occupancy is −1 unknown, 0 free and 1 occupied. Distances are metres. The model assumes a near disk or sphere plus forward hemisphere, sampled occlusion and aligned observations. It predicts potential observations, not confirmed human searches.
2. Pass the result internally to Planner::observation_targets or Bridge.targets before next(). Supply only IDs present on the current graph. Empty means no active viewpoint. Omitting observation mode entirely retains legacy place exploration. The optional native.cpp bridge needs pybind11. Full synchronization and sensor integration live in the separate M4 planning stack.
3. Refresh the set after confirmed scans and graph revisions. A changed set cancels a pending movement. Resolve cancellation through feedback before resuming. The first movement alone is executable. Preserve upstream flight authorization.
4. COMPLETE requires verified independent evidence. Empty sets or an outstanding observation at the current pose yield UNRESOLVED. NO_REACHABLE_TARGET indicates no eligible route. next(true) enforces an exhausted action budget. Visitation counters are not coverage.

The native search remains bounded FIFO label correction with a direct-minimum shortcut. Directed component scores count active viewpoints, not unique regions. No global optimality guarantee. Use the simulation contract only with a matching sensor model.

## Updated Graph Generation

The integrated M4 stack uses Graph Generation branch `updated` at
`2283cbe4d55b7eb6775fa9f685a5a9e1758950db`. Its main profile is **I**.
Use **A** for validation and select **F** explicitly for comparison.

The integrated adapter supplies the native bridge with heading-aware states and
directed edge rows `(edge_id, source_id, target_id, v5_weight, primitive, edge_revision)`.
V5 prices each graph revision before it enters routing. Graph Generation
owns geometry and traversal checks. The upstream adapter filters rotation and
flight by available capability and authorization.

`DEFERRED` settles the current execution ticket without recording a movement
or its price. The confirmed pose remains the source. The planner can select an
alternate route while the affected edge is temporarily excluded. The adapter
calls `Bridge.clear_deferred()` after receiving new local obstacle evidence.
A changed graph revision can also reopen an edge. An execution failure stays
excluded for that edge revision.

Run `bash validation/run_tests.sh` for strict and ASan/UBSan tests, including
deferral and alternate routing. Reproduce the end-to-end graph and V5 checks in
the [integrated stack](https://github.com/samaelqadi/m4_integrated_planning).
