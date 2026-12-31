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
