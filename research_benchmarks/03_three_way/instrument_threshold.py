from pathlib import Path
s=Path('m4_global_planner.hpp').read_text()
def change(a,b):
 global s
 assert s.count(a)==1,(a,s.count(a))
 s=s.replace(a,b)
change('namespace m4 {','''namespace m4 {
struct Metrics { uint64_t local_edges=0, search_edges=0, sink_edges=0, queue_push=0, queue_pop=0, frontier_checks=0, relax=0, reconstruction=0, searches=0, direct=0, selection=0; };
inline Metrics metrics;
inline int threshold_num=3, threshold_den=2; // 0/0 = always local; 0/1 = always search
''')
change('bool select_route() {','bool select_route() {\n        ++metrics.selection;')
change('if (local.to >= 0 && 2LL * local.weight <= 3LL * min_w) {','if (local.to >= 0 && (threshold_den == 0 || 1LL * threshold_den * local.weight <= 1LL * threshold_num * min_w)) {\n            ++metrics.direct;')
change('const auto& e = row[i];\n            min_w', '++metrics.local_edges;\n            const auto& e = row[i];\n            min_w')
change('for (int v = best; v != current_; v = labels_[v].parent) ++length;', 'for (int v = best; v != current_; v = labels_[v].parent) { ++length; ++metrics.reconstruction; }')
change('const auto& label = labels_[v];\n                route_', '++metrics.reconstruction;\n                const auto& label = labels_[v];\n                route_')
change('const auto& e = row[i];\n            if (e.to != sink', '++metrics.sink_edges;\n            const auto& e = row[i];\n            if (e.to != sink')
change('const auto& e = onward[i];','++metrics.sink_edges;\n            const auto& e = onward[i];')
change('int search(Cost cap) {','int search(Cost cap) {\n        ++metrics.searches; ++metrics.queue_push;')
change('const int u = head;','++metrics.queue_pop;\n            const int u = head;')
change('const auto& e = row[i];\n                const int v','++metrics.search_edges;\n                const auto& e = row[i];\n                const int v')
change('label.epoch = epoch_;\n                label.cost', '++metrics.relax;\n                label.epoch = epoch_;\n                label.cost')
change('tail = v;\n                }','tail = v; ++metrics.queue_push;\n                }')
change('while (v >= 0 && labels_[v].cost >= labels_[best].cost) v = labels_[v].next;', 'while (v >= 0) { ++metrics.frontier_checks; if (labels_[v].cost < labels_[best].cost) break; v = labels_[v].next; }')
Path('threshold.hpp').write_text(s)
