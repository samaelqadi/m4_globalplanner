#ifdef BOUNDARY
#include "boundary.hpp"
#else
#include "../m4_global_planner.hpp"
#endif
#include <climits>
#include <iostream>
#include <stdexcept>
#include <string>
using namespace m4;
#define CHECK(condition) do { if(!(condition)) throw std::runtime_error(std::string(__func__)+":"+std::to_string(__LINE__)+": " #condition); } while(false)
constexpr auto stable=Identity::continuous;
constexpr auto moved=Execution::arrived;
constexpr auto stayed=Execution::did_not_move;
Edge edge(int v,int w=1,int mode=0) {return {v,w,mode,1};}
void move_to(Planner& p,int dest) {
    auto d=p.next(); CHECK(d.status==Status::MOVE && d.path[0].to==dest);
    CHECK(p.acknowledge(*d.revision,d.ticket,moved,dest));
}
void invalid_and_completion() {
    Planner p;Adj g;CHECK(p.next().status==Status::WAIT_GRAPH);
    CHECK(!p.install(0,g,0,stable));CHECK(p.next().status==Status::INVALID_INPUT);
    g.resize(2);g[1]={edge(2)};CHECK(!p.install(1,g,0,stable));
    g[1]={edge(1,0)};CHECK(!p.install(1,g,0,stable));g[1]={edge(1,-1)};
    CHECK(!p.install(1,g,0,stable));g[1].clear();
    CHECK(!p.install(1,g,-1,stable));CHECK(!p.install(1,g,0,stable,{2}));
    CHECK(!p.install(1,g,0,static_cast<Identity>(123)));
    CHECK(p.install(1,g,0,stable));CHECK(!p.confirm_complete(1));
    CHECK(p.next().status==Status::NO_REACHABLE_TARGET);
    CHECK(p.expect(2));g.resize(1);CHECK(p.install(2,g,0,stable));
    CHECK(p.absent_unvisited()==1);CHECK(p.next().status==Status::UNRESOLVED);
    CHECK(!p.confirm_complete(1));CHECK(p.next().status==Status::UNRESOLVED);
    CHECK(p.confirm_complete(2));CHECK(p.next().status==Status::COMPLETE);
    CHECK(p.expect(3));g.resize(2);g[0]={edge(1)};CHECK(p.install(3,g,0,stable));
    CHECK(!p.confirm_complete(3));move_to(p,1);CHECK(p.next().status==Status::UNRESOLVED);
}
void tickets_and_replacement() {
    Planner p;Adj g{{edge(1,3),edge(1,3),edge(1,4)},{}};
    CHECK(p.install(12,g,0,stable));auto first=p.next(); CHECK(first.path[0].slot==0);
    CHECK(!p.confirm_complete(12)); auto replay=p.next();CHECK(replay.ticket==first.ticket && replay.path==first.path);
    CHECK(!p.acknowledge(11,first.ticket,moved,1));CHECK(!p.acknowledge(12,first.ticket+1,moved,1));
    CHECK(!p.acknowledge(12,first.ticket,moved,0));CHECK(p.next().status==Status::INVALID_INPUT);
    CHECK(p.acknowledge(12,first.ticket,stayed,0));CHECK(p.history().empty() && !p.was_visited(1));
    for(std::size_t i=1;i<3;++i) {
        auto d=p.next(); CHECK(d.path[0].slot==i);CHECK(!p.acknowledge(12,first.ticket,moved,1));
        CHECK(p.acknowledge(12,d.ticket,stayed,0));CHECK(!p.acknowledge(12,d.ticket,stayed,0));
    }
    CHECK(p.next().status==Status::NO_REACHABLE_TARGET && p.active_candidates()==1);
    CHECK(p.next().status==Status::NO_REACHABLE_TARGET);
    Adj replacement=g; CHECK(p.install(13,replacement,0,stable));auto d=p.next();
    CHECK(!p.install(14,g,1,stable));CHECK(p.next().status==Status::WAIT_GRAPH);
    CHECK(!p.install(13,replacement,0,stable));CHECK(!p.acknowledge(14,d.ticket,moved,1));
    CHECK(p.acknowledge(13,d.ticket,moved,1));CHECK(p.install(14,g,1,stable));
    CHECK(p.history().size()==1 && p.total_weight()==3 && p.visited_nodes()==2);
    CHECK(!p.acknowledge(13,d.ticket,moved,1));CHECK(!p.expect(13));
    CHECK(!p.install(14,replacement,1,stable));CHECK(p.next().status==Status::INVALID_INPUT);
    CHECK(p.install(15,replacement,0,Identity::new_namespace));
    CHECK(p.start()==0 && p.visited_nodes()==1 && !p.was_visited(1) && p.history().empty() && p.total_weight()==3);
}
void shortcut_and_limits() {
    Planner p;Adj g{{edge(1,2)},{edge(2,2)},{edge(1,2)},{}};
    CHECK(p.install(0,g,0,stable));move_to(p,1);move_to(p,2);
    CHECK(p.next().status==Status::NO_REACHABLE_TARGET);
    CHECK(p.expect(1));g[1].push_back(edge(3,INT_MAX));
    CHECK(p.install(1,g,2,stable));auto d=p.next();
    CHECK(d.length==2 && d.path_weight==static_cast<Cost>(INT_MAX)+2 && d.path[1].slot==1);
    CHECK(p.acknowledge(1,d.ticket,stayed,2));CHECK(p.next().status==Status::NO_REACHABLE_TARGET);
    CHECK(p.expect(2));g[2].push_back(edge(3,INT_MAX));g[1].pop_back();
    CHECK(p.install(2,g,2,stable));auto fresh=p.next();
    CHECK(fresh.length==1 && fresh.path_weight==INT_MAX);move_to(p,3);
    CHECK(p.total_weight()==static_cast<Cost>(INT_MAX)+4);
    CHECK(p.expect(3));g[0]={edge(2,1)};g[2]={edge(3,INT_MAX)};CHECK(p.install(3,g,0,Identity::new_namespace));
    CHECK(!p.was_visited(3));move_to(p,2);move_to(p,3);
    CHECK(p.next().status==Status::NO_REACHABLE_TARGET && p.active_candidates()==1);
}
void evidence_and_routes() {
    Planner p;Adj g{{edge(1),edge(2,4)},{edge(3)},{},{edge(2)}};
    CHECK(p.install(0,g,0,stable,{1,1,3}));CHECK(p.active_candidates()==1);
    auto d=p.next();CHECK(d.length==3 && d.path[0].to==1 && d.path_weight==3);
    move_to(p,1);CHECK(p.active_candidates()==1);
    auto cached=p.next();CHECK(cached.length==2 && cached.path[0].to==3);
    CHECK(p.expect(1));CHECK(p.acknowledge(0,cached.ticket,stayed,1));
    g[1]={edge(2,1),edge(3,9)};g[3].clear();CHECK(p.install(1,g,1,stable));move_to(p,2);
    CHECK(p.next().status==Status::NO_REACHABLE_TARGET && !p.was_visited(3));
    CHECK(!p.confirm_complete(1));
}
void conflicting_evidence() {
    for(int kind=0;kind<4;++kind) {
        Planner p;Adj g{{edge(1)},{}};
        CHECK(p.install(1,g,0,stable,{1,1}));CHECK(p.install(1,g,0,stable,{1}));
        bool ok=kind==0?p.install(1,g,0,stable):kind==1?p.install(1,g,99,stable,{1}):
            kind==2?p.install(1,g,0,Identity::new_namespace,{1}):p.install(1,g,0,stable,{77});
        CHECK(!ok);CHECK(!p.confirm_complete(1));CHECK(p.next().status==Status::INVALID_INPUT);
        CHECK(p.install(2,g,0,stable));move_to(p,1);
    }
}
void threshold_and_ties() {
    for(int w:{4,5,6,7}) {
        Planner p;Adj g{{edge(1,4),edge(2,w)},{edge(3,1)},{},{}};
        CHECK(p.install(1,g,0,stable,{1}));auto d=p.next();
        CHECK(d.path[d.length-1].to==(w<=5?2:3));CHECK(d.path_weight==static_cast<Cost>(std::min(w,5)));
    }
    Planner p;Adj g{{edge(3,4),edge(2,4),edge(2,4)}, {},{},{}};
    CHECK(p.install(0,g,0,stable)); CHECK(p.next().path[0].slot==1);
    Planner q;Adj tied{{edge(1),edge(4,2)}, {edge(3),edge(2)}, {},{},{}};
    CHECK(q.install(0,tied,0,stable,{1}));auto d=q.next();CHECK(d.length==2 && d.path[1].to==2);
}
void executor_fence() {
    Planner p;Adj g{{edge(1)},{}},replacement=g;
    CHECK(p.install(10,g,0,stable));auto old=p.next();
    struct Packet {Revision revision;uint64_t ticket;int from,to;};
    Packet delayed{*old.revision,old.ticket,old.path[0].from,old.path[0].to};
    Revision active=11;uint64_t executed=0;int current=0;
    auto dispatch=[&](Packet packet) {
        if(packet.revision!=active || packet.ticket<=executed || packet.from!=current) return false;
        executed=packet.ticket;current=packet.to;return true;
    };
    CHECK(p.expect(active));CHECK(!dispatch(delayed));CHECK(!p.install(active,replacement,0,stable));
    CHECK(p.acknowledge(10,old.ticket,stayed,current));CHECK(p.install(active,replacement,current,stable));
    auto now=p.next();Packet pkt{*now.revision,now.ticket,now.path[0].from,now.path[0].to};
    CHECK(dispatch(pkt));CHECK(!dispatch(pkt));CHECK(!dispatch(delayed));
    CHECK(p.acknowledge(active,now.ticket,moved,current));CHECK(p.history().size()==1);
}
void large_sparse() {
    constexpr int n=100000;Adj g(n);
    for(int i=0;i+1<n;++i) g[i].push_back(edge(i+1,INT_MAX));
    std::vector<int> transit; for(int i=1;i<n-1;++i) transit.push_back(i);
    Planner p;CHECK(p.install(0,g,0,stable,transit));auto d=p.next();
    CHECK(d.length==static_cast<std::size_t>(n-1) && d.path_weight==static_cast<Cost>(INT_MAX)*(n-1));
    for(int i=0;i<n-1;++i) {CHECK(g[i][0].to==i+1 && g[i][0].w==INT_MAX);move_to(p,i+1);}
    CHECK(p.next().status==Status::UNRESOLVED && p.history().size()==n-1 && p.visited_nodes()==n);
}
#ifdef BOUNDARY
namespace m4 {
struct BoundaryProbe {
    static void run() {
        Adj g{{edge(1,3)},{}};
        for(int mode=0;mode<3;++mode) {
            Planner p;CHECK(p.install(UINT64_MAX,g,0,stable));CHECK(!p.expect(0));
            if(mode==0) p.ticket_=UINT64_MAX;
            if(mode==1) p.total_=UINT64_MAX-2;
            if(mode<2) {CHECK(p.next().status==Status::INVALID_INPUT);CHECK(!p.pending_);}
            else {p.total_=UINT64_MAX-3;p.ticket_=UINT64_MAX-1;move_to(p,1);CHECK(p.total_==UINT64_MAX);}
        }
        Planner p;Adj cross{{edge(1)},{edge(2)},{}};
        CHECK(p.install(1,cross,0,stable,{1}));p.epoch_=UINT64_MAX;
        CHECK(p.next().length==2 && p.epoch_==1);
        // T=1: equal minimum uses the local shortcut, above minimum searches.
        for(int w:{4,5,6,7,INT_MAX}) {
            Planner t;Adj a{{edge(1,4),edge(2,w)},{edge(3,1)},{},{}};
            CHECK(t.install(0,a,0,stable,{1}));auto choice=t.next();
            CHECK(choice.status==Status::MOVE && choice.path_weight==static_cast<Cost>(std::min(w,5)));
            CHECK(t.epoch_==static_cast<std::uint64_t>(w!=4));
        }
        // Failed cheap slot must not prevent an equal-minimum direct shortcut.
        Planner f;Adj failed{{edge(1,1),edge(2,4),edge(3,4)},{},{},{edge(4,1)},{}};
        CHECK(f.install(0,failed,0,stable,{3}));auto first=f.next();
        CHECK(first.path[0].to==1 && f.acknowledge(0,first.ticket,stayed,0));
        auto second=f.next();CHECK(second.path[0].to==2 && second.path_weight==4 && f.epoch_==0);
        Planner q;Adj fork{{edge(1),edge(2,2)},{},{edge(1,2)}};
        CHECK(q.install(0,fork,0,stable));q.total_=UINT64_MAX-2;move_to(q,1);
        CHECK(q.total_==UINT64_MAX-1 && q.next().status==Status::NO_REACHABLE_TARGET);
    }
};
}
#endif
int main() {
    int failures=0;
    auto test=[&](const char* name,void(*f)()) {try {f();std::cout<<name<<",pass\n";}
        catch(const std::exception& e){++failures;std::cout<<name<<",fail,"<<e.what()<<'\n';}};
    std::cout<<"case,result\n";
    test("invalid_completion",invalid_and_completion);test("tickets",tickets_and_replacement);
    test("shortcut_limits",shortcut_and_limits);test("evidence_routes",evidence_and_routes);
    test("threshold_and_ties",threshold_and_ties);test("executor_fence",executor_fence);
    test("conflicting_evidence",conflicting_evidence);test("large_sparse",large_sparse);
#ifdef BOUNDARY
    test("numeric_boundaries",BoundaryProbe::run);
#endif
    return failures!=0;
}
