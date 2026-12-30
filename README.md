# M4 Global Planner

C++17 Hybrid Weighted DFS–Nearest Neighbor with threshold 1.0. The Python frontier selector uses observed occupancy to identify possible new observations. No predefined destination or mandatory return. The graph generator and V5 pricing engine are upstream.

[Integration contract](INTEGRATION.md) for the updated Graph Generation provider,
V5-weighted edges and Local Planner deferral feedback.

Run the strict and ASan/UBSan suites with `bash validation/run_tests.sh`. See [integration](INTEGRATION.md) for the observation-mode contract. The prior review, benchmark and research folders describe historical revisions. They do not measure environmental search accuracy.

The optimized component analysis aggregates downstream scores during the
first Tarjan traversal, avoiding the second adjacency scan. It retains
directed route selection and the existing execution interface. A counted
regression verifies that each reachable edge is scanned once.
