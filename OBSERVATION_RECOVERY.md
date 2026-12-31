# Directed observation recovery

The Global Planner exploration helper `edge_observation_target` identifies an
existing reachable WALK edge with an observable interior position using the
supplied mapping visibility callback. It uses V5-weighted shortest-path costs
and only returns existing source and target graph IDs. The native planner retains
route ownership. The helper is independent of Graph Generation internals.

The native strict and sanitizer regression campaign passed 2500 directed and
400 heading cases. The new edge-observation unit test verifies reachability,
V5 selection and attempted-edge exclusion. In the incremental development maze,
edge observation and recovery improved coverage from 1763/2075 to 1774/2075 with
zero unsafe approvals, collisions or unverified segments. A sampled independent
continuous-space diagnostic still found two possible missing observation cells.
Final integrated coverage qualification remains open. No Graph Generation or
V5 source change is included.

Time complexity is O((V+E) log(V+E) + S + T), where V and E are the directed graph
sizes, S is the number of sample points on candidate forward edges and T is the
Mapping provider visibility-query work. Space complexity is O(V+E+S), excluding
provider internals. The helper is invoked after ordinary targets are exhausted.

## Continuous observation and retreat recovery

The existing observation-edge selector now accepts an optional Mapping callback
that finds a narrow view anywhere in a directed edge interior. It invokes that
callback lazily, in V5-weighted order, after ordinary sampled views have been
exhausted. The returned observation pose is an observation request only; the
integration records it only if the independently audited executed trajectory
actually traverses it. Mapping uses observed occupancy and exact raster ray
boundary events. No additional graph vertex or movement is created.

`retreat_target` nominates an existing reachable WALK state near the previously
confirmed distinct position following a local rejection. It excludes candidates
that would not move toward that reference and breaks ties with actual V5 costs.
The existing native Global Planner selects the motion route. Both features share
one directed weighted reachability search. Three Python regression tests passed.
The strict and sanitizer native campaigns both passed 2500 directed graph cases
and 400 heading cases. The native source and routing algorithm are unchanged in
this follow-up.

The local observation approach selector accepts explicitly supplied Mapping
viewpoints, an advisory support callback, actual directed graph edges and V5
weights. It nominates an actual reachable source and outgoing WALK edge,
then passes the optional observation maneuver to the Local Planner only when
that actual native ticket is issued. The Mapping viewpoint and optional
prechecked egress are not added to Graph Generation. Motion Control retains
execution authorization, and normal graph feedback follows the existing
confirmed endpoint/STOPPED_EARLY protocol.

A `STOPPED_EARLY` feedback with the original confirmed source is now a temporary
local deferral. A same-mode modified observation roundtrip can return to its
original exact graph state without traversing the selected edge; marking that
native edge permanently failed prevented later exploration even after fresh
mapping evidence. The existing `clear_deferred` event can reopen it. Actual
`FAILED` feedback and partial movement to a different anchor preserve the
previous failure behavior. The native regression distinguishes these cases.

### Validation

Three Python observation-routing tests and both native strict and AddressSanitizer/UndefinedBehaviorSanitizer campaigns passed. The native raw log is `validation/results/recovery_native_retest.txt`. The existing weighted directed routing and exploration algorithm remain in use. The new source-confirmed feedback rule has its own native regression.

The final integrated Profile I maze stopped at NO_REACHABLE_TARGET, and an independent continuous observation oracle verified 1784/1784 reachable free cells with 291 certified unobservable. All 563 dispatched maneuvers were audited without safety failure. The integrated repository holds the actual execution traces and certificates in benchmark/maze_reachable_observation_acceptance.json and PROFILE_I_RECOVERY.md.
