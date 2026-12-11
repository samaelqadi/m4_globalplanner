#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <vector>

namespace m4 {
struct Metrics { uint64_t local_edges=0, search_edges=0, sink_edges=0, queue_push=0, queue_pop=0, frontier_checks=0, relax=0, reconstruction=0, searches=0, direct=0, selection=0; };
inline Metrics metrics;
inline int threshold_num=3, threshold_den=2; // 0/0 = always local; 0/1 = always search


// Graph types from the benchmark's include/planner.hpp.
struct Edge { int to, w, mode, len; };
using Adj = std::vector<std::vector<Edge>>;
using Revision = std::uint64_t;
using Cost = std::uint64_t;
static_assert(std::numeric_limits<int>::digits <= 31, "requires at most 32-bit int");

enum class Status { MOVE, WAIT_GRAPH, NO_REACHABLE_TARGET, UNRESOLVED, COMPLETE, INVALID_INPUT };
enum class Identity { continuous, new_namespace };
enum class Execution { arrived, did_not_move };
enum class EdgeValidation { check, verified_upstream };

struct Step {
    int from, to;
    std::size_t slot;
    int weight;
};
struct Traversal { Revision revision; Step step; };
struct Decision {
    Status status;
    std::optional<Revision> revision;
    std::uint64_t ticket = 0;
    const Step* path = nullptr;  // Forward order. Only path[0] may be executed.
    std::size_t length = 0;
    Cost path_weight = 0;
};

class Planner {
public:
    Planner() = default;
    Planner(const Planner&) = delete;
    Planner& operator=(const Planner&) = delete;

    // Retire the previous graph immediately, even if its last command needs settlement.
    bool expect(Revision r) {
        if (revision_ && r <= *revision_) return r == *revision_;
        revision_ = r;
        retire(Status::WAIT_GRAPH);
        conflict_ = false;
        return true;
    }

    bool install(Revision r, const Adj& graph, int confirmed, Identity ids,
                 const std::vector<int>& verified_exclusions = {},
                 EdgeValidation validation = EdgeValidation::check) {
        if (!expect(r) || conflict_) return false;
        if (graph_) {
            if (graph_ == &graph && confirmed == installed_at_ && ids == installed_ids_ &&
                same_exclusions(verified_exclusions)) return true;
            retire(Status::INVALID_INPUT);
            conflict_ = true;
            return false;
        }
        if (pending_) return false;
        stopped_ = Status::INVALID_INPUT;
        const auto n = graph.size();
        const auto valid = [n](int v) { return v >= 0 && static_cast<std::size_t>(v) < n; };
        if (!valid(confirmed) || n - 1 > static_cast<std::size_t>(std::numeric_limits<int>::max()) ||
            (ids != Identity::continuous && ids != Identity::new_namespace) ||
            (ids == Identity::continuous && current_ >= 0 && current_ != confirmed))
            return false;
        if (validation != EdgeValidation::verified_upstream) {
            if (validation != EdgeValidation::check) return false;
            for (const auto& row : graph)
                for (const auto& e : row)
                    if (!valid(e.to) || e.w <= 0) return false;
        }
        for (int v : verified_exclusions)
            if (!valid(v)) return false;
        const bool smaller_namespace = ids == Identity::new_namespace && n < nodes_.size() / 2;
        if (smaller_namespace) {
            std::vector<int> fresh;
            fresh.reserve(verified_exclusions.size());
            exclusions_.swap(fresh);
        } else {
            exclusions_.reserve(verified_exclusions.size());
        }

        if (ids == Identity::new_namespace) {
            // At an identity reset a much smaller namespace need not retain old buffers.
            if (smaller_namespace) {
                decltype(nodes_)(n).swap(nodes_);
                decltype(history_){}.swap(history_);
                decltype(labels_){}.swap(labels_);
                decltype(route_){}.swap(route_);
                decltype(failed_){}.swap(failed_);
            } else {
                nodes_.assign(n, 0);
            }
            history_.clear();
            visited_count_ = 0;
            current_ = -1;
        } else if (n > nodes_.size()) {
            nodes_.resize(n);
        }
        if (current_ < 0) {
            start_ = current_ = confirmed;
            nodes_[confirmed] = visited;
            ++visited_count_;
        }
        std::size_t present_visited = visited_count_;
        const auto missing = nodes_.size() - n;
        if (missing) {
            auto split = nodes_.begin() + n;
            if (missing < n)
                present_visited -= static_cast<std::size_t>(std::count(split, nodes_.end(), visited));
            else
                present_visited = static_cast<std::size_t>(std::count(nodes_.begin(), split, visited));
        }
        candidates_ = n - present_visited;
        absent_ = (nodes_.size() - n) - (visited_count_ - present_visited);
        for (int v : verified_exclusions) {
            if (nodes_[v] & excluded) continue;
            if (nodes_[v] == 0) --candidates_;
            nodes_[v] |= excluded;
            exclusions_.push_back(v);
        }
        installed_at_ = confirmed;
        installed_ids_ = ids;
        graph_ = &graph;
        stopped_.reset();
        return true;
    }
    bool install(Revision, const Adj&&, int, Identity, const std::vector<int>& = {},
                 EdgeValidation = EdgeValidation::check) = delete;

    Decision next() {
        if (stopped_) return {*stopped_, revision_};
        if (!pending_) {
            if (cursor_ == route_.size()) {
                if (!candidates_) return stop(Status::UNRESOLVED);
                if (!select_route()) return stop(Status::NO_REACHABLE_TARGET);
            }
            const auto& step = route_[cursor_];
            if (ticket_ == std::numeric_limits<std::uint64_t>::max() ||
                static_cast<Cost>(step.weight) > std::numeric_limits<Cost>::max() - total_)
                return stop(Status::INVALID_INPUT);
            pending_ = Traversal{*revision_, step};
            ++ticket_;
        }
        return {Status::MOVE, revision_, ticket_, route_.data() + cursor_,
                route_.size() - cursor_, remaining_cost_};
    }

    bool acknowledge(Revision r, std::uint64_t ticket, Execution result, int confirmed) {
        if (!pending_ || r != pending_->revision || ticket != ticket_) return false;
        const auto& step = pending_->step;
        const bool arrived = result == Execution::arrived;
        if ((!arrived && result != Execution::did_not_move) ||
            confirmed != (arrived ? step.to : step.from)) {
            stopped_ = Status::INVALID_INPUT;
            return false;
        }
        if (arrived) {
            history_.push_back(*pending_);
            total_ += static_cast<Cost>(step.weight);
            current_ = confirmed;
            if (!(nodes_[confirmed] & visited)) {
                if (graph_ && nodes_[confirmed] == 0) --candidates_;
                nodes_[confirmed] |= visited;
                ++visited_count_;
            }
            if (graph_) {
                ++cursor_;
                remaining_cost_ -= static_cast<Cost>(step.weight);
            }
        } else if (graph_) {
            const auto source = static_cast<std::size_t>(step.from);
            if (source >= failed_.size()) failed_.resize(source + 1);
            auto& mask = failed_[source];
            if (!mask) mask = std::make_unique<std::vector<bool>>((*graph_)[step.from].size());
            (*mask)[step.slot] = true;
            route_.clear();
            cursor_ = 0;
        }
        pending_.reset();
        if (graph_) stopped_.reset();
        else stopped_ = conflict_ ? Status::INVALID_INPUT : Status::WAIT_GRAPH;
        return true;
    }

    // The call itself attests verified mission-wide completion for this revision.
    bool confirm_complete(Revision r) {
        if (!graph_ || r != *revision_ || pending_ || candidates_) return false;
        stopped_ = Status::COMPLETE;
        return true;
    }

    int start() const { return start_; }
    int current() const { return current_; }
    bool was_visited(int v) const {
        return v >= 0 && static_cast<std::size_t>(v) < nodes_.size() && (nodes_[v] & visited);
    }
    const std::vector<Traversal>& history() const { return history_; }
    Cost total_weight() const { return total_; }
    std::size_t visited_nodes() const { return visited_count_; }
    std::size_t active_candidates() const { return candidates_; }
    std::size_t absent_unvisited() const { return absent_; }

private:
    static constexpr unsigned char visited = 1, excluded = 2, matched = 4;
    struct Label {
        std::uint64_t epoch = 0;
        Cost cost;
        std::size_t slot;
        int parent, next;
    };

    const Adj* graph_ = nullptr;
    std::optional<Revision> revision_;
    std::optional<Status> stopped_ = Status::WAIT_GRAPH;
    bool conflict_ = false;
    int start_ = -1, current_ = -1;
    int installed_at_ = -1;
    Identity installed_ids_ = Identity::continuous;
    std::vector<unsigned char> nodes_;
    std::vector<int> exclusions_;
    std::size_t visited_count_ = 0, candidates_ = 0, absent_ = 0;
    std::vector<Traversal> history_;
    Cost total_ = 0;
    std::vector<Step> route_;
    std::size_t cursor_ = 0;
    Cost remaining_cost_ = 0;
    std::optional<Traversal> pending_;
    std::uint64_t ticket_ = 0, epoch_ = 0;
    std::vector<Label> labels_;
    std::vector<std::unique_ptr<std::vector<bool>>> failed_;

    bool same_exclusions(const std::vector<int>& supplied) {
        if (supplied.empty()) return exclusions_.empty();
        std::size_t count = 0;
        for (int v : supplied) {
            if (v < 0 || static_cast<std::size_t>(v) >= graph_->size() ||
                !(nodes_[v] & excluded)) return false; // retire() clears temporary marks.
            if (!(nodes_[v] & matched)) { nodes_[v] |= matched; ++count; }
        }
        for (int v : exclusions_) nodes_[v] &= static_cast<unsigned char>(~matched);
        return count == exclusions_.size();
    }

    void retire(Status status) {
        for (int v : exclusions_) nodes_[v] &= visited;
        exclusions_.clear();
        graph_ = nullptr;
        stopped_ = status;
        route_.clear();
        cursor_ = 0;
        candidates_ = absent_ = 0;
        failed_.clear();
    }
    Decision stop(Status status) {
        stopped_ = status;
        return {status, revision_};
    }
    const std::vector<bool>* failed_slots(int u) const {
        const auto source = static_cast<std::size_t>(u);
        return source < failed_.size() ? failed_[source].get() : nullptr;
    }
    Step step_at(int from, std::size_t slot) const {
        const auto& e = (*graph_)[from][slot];
        return {from, e.to, slot, e.w};
    }

    // Extracted policy 2: local branch first, otherwise capped FIFO label correction.
    bool select_route() {
        ++metrics.selection;
        const auto& row = (*graph_)[current_];
        const auto* failed = failed_slots(current_);
        // Every legal weight fits signed int, so UINT_MAX cannot be an edge cost.
        unsigned min_w = std::numeric_limits<unsigned>::max();
        Step local{current_, -1, 0, 0};
        for (std::size_t i = 0; i < row.size(); ++i) {
            if (failed && (*failed)[i]) continue;
            ++metrics.local_edges;
            const auto& e = row[i];
            min_w = std::min(min_w, static_cast<unsigned>(e.w));
            if (nodes_[e.to] == 0 && (local.to < 0 || e.w < local.weight ||
                (e.w == local.weight && e.to < local.to))) local = {current_, e.to, i, e.w};
        }
        if (local.to >= 0 && (threshold_den == 0 || 1LL * threshold_den * local.weight <= 1LL * threshold_num * min_w)) {
            ++metrics.direct;
            route_.resize(1);
            route_[0] = local;
            remaining_cost_ = static_cast<Cost>(local.weight);
        } else {
            if (min_w == std::numeric_limits<unsigned>::max()) return false;
            const Cost cap = local.to < 0 ? std::numeric_limits<Cost>::max()
                                          : static_cast<Cost>(local.weight);
            const int best = search(cap);
            if (best < 0) return false;
            std::size_t length = 0;
            for (int v = best; v != current_; v = labels_[v].parent) { ++length; ++metrics.reconstruction; }
            route_.resize(length);
            for (int v = best; v != current_;) {
                ++metrics.reconstruction;
                const auto& label = labels_[v];
                route_[--length] = step_at(label.parent, label.slot);
                v = label.parent;
            }
            remaining_cost_ = labels_[best].cost;
        }
        if (candidates_ == 2 && route_.size() == 1 && row.size() > 1 &&
            (*graph_)[route_[0].to].empty())
            defer_final_sink(row, failed);
        cursor_ = 0;
        return true;
    }

    // With exactly two targets, entering a sink first loses the other one.
    // Change the first move only with a supplied A->C->sink witness.
    void defer_final_sink(const Adj::value_type& row, const std::vector<bool>* failed) {
        const int sink = route_[0].to;
        Step other{current_, -1, 0, 0};
        for (std::size_t i = 0; i < row.size(); ++i) {
            ++metrics.sink_edges;
            const auto& e = row[i];
            if (e.to != sink && nodes_[e.to] == 0 && (!failed || !(*failed)[i]) &&
                (other.to < 0 || e.w < other.weight)) other = {current_, e.to, i, e.w};
        }
        if (other.to < 0) return;
        const auto& onward = (*graph_)[other.to];
        // An unvisited node has never been a source of a failed movement.
        for (std::size_t i = 0; i < onward.size(); ++i) {
            ++metrics.sink_edges;
            const auto& e = onward[i];
            if (e.to == sink && static_cast<Cost>(other.weight) + static_cast<Cost>(e.w) <=
                                    std::numeric_limits<Cost>::max() - total_) {
                route_[0] = other;
                remaining_cost_ = static_cast<Cost>(other.weight);
                return;
            }
        }
    }

    int search(Cost cap) {
        ++metrics.searches; ++metrics.queue_push;
        if (labels_.size() < graph_->size()) labels_.resize(graph_->size());
        if (epoch_ == std::numeric_limits<std::uint64_t>::max()) {
            for (auto& label : labels_) label.epoch = 0;
            epoch_ = 0;
        }
        ++epoch_;
        int head = current_, tail = current_, best = -1, pass_end = current_;
        labels_[head] = {epoch_, 0, 0, -1, -1};
        while (head >= 0) {
            ++metrics.queue_pop;
            const int u = head;
            auto& here = labels_[u];
            head = here.next;
            if (head < 0) tail = -1;
            here.next = -1;
            const auto& row = (*graph_)[u];
            const auto* failed = failed_slots(u);
            for (std::size_t i = 0; i < row.size(); ++i) {
                if (failed && (*failed)[i]) continue;
                ++metrics.search_edges;
                const auto& e = row[i];
                const int v = e.to;
                const Cost cost = here.cost + static_cast<Cost>(e.w);
                auto& label = labels_[v];
                if (cost > cap || (label.epoch == epoch_ && cost >= label.cost)) continue;
                if (label.epoch != epoch_) label.next = -1;
                ++metrics.relax;
                label.epoch = epoch_;
                label.cost = cost;
                label.parent = u;
                label.slot = i;
                if (nodes_[v] == 0) {
                    if (best < 0 || cost < labels_[best].cost ||
                        (cost == labels_[best].cost && v < best)) best = v;
                } else if (label.next < 0 && tail != v) {
                    // A queued node either has a successor or is the FIFO tail.
                    if (tail < 0) head = v;
                    else labels_[tail].next = v;
                    tail = v; ++metrics.queue_push;
                }
            }
            if (u == pass_end) {
                pass_end = tail;
                if (best >= 0) {
                    // Positive edges: a pending label must be strictly cheaper to
                    // reach or tie the incumbent. Examine each FIFO pass at most once.
                    int v = head;
                    while (v >= 0) { ++metrics.frontier_checks; if (labels_[v].cost < labels_[best].cost) break; v = labels_[v].next; }
                    if (v < 0) break;
                }
            }
        }
        return best;
    }
};

} // namespace m4
