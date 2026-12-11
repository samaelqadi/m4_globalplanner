#include "../m4_global_planner.hpp"
#include <climits>
#include <iostream>
#include <stdexcept>
#include <type_traits>
using namespace m4;
#define REQUIRE(x) do { if (!(x)) throw std::runtime_error(#x); } while(false)
constexpr auto same=Identity::continuous;
constexpr auto trusted=EdgeValidation::verified_upstream;
Edge arc(int v,int w=1){return {v,w,0,1};}
void arrive(Planner& p,int v){
    auto d=p.next(); REQUIRE(d.status==Status::MOVE && d.path[0].to==v);
    REQUIRE(p.acknowledge(*d.revision,d.ticket,Execution::arrived,v));
}
void sink(EdgeValidation mode){
    Adj g{{arc(1),arc(2,9),arc(2,2),arc(2,2)}, {}, {arc(1,2),arc(0,2)}};
    Planner p; REQUIRE(p.install(1,g,0,same,{},mode));
    auto d=p.next(); REQUIRE(d.length==1 && d.path[0].slot==2 && d.path_weight==2);
    REQUIRE(p.next().ticket==d.ticket && p.was_visited(0) && !p.was_visited(2));
    arrive(p,2); arrive(p,1); REQUIRE(p.visited_nodes()==3 && p.total_weight()==4);
    REQUIRE(p.next().status==Status::UNRESOLVED && p.history().size()==2);
    const auto& h=p.history()[0];REQUIRE(h.revision==1 && h.step.from==0 && h.step.to==2 && h.step.slot==2 && h.step.weight==2);
    Planner failure; REQUIRE(failure.install(0,g,0,same,{},mode));
    for(size_t slot:{2u,3u,1u}){
        auto f=failure.next();REQUIRE(f.path[0].slot==slot);
        REQUIRE(failure.acknowledge(0,f.ticket,Execution::did_not_move,0));
    }
    arrive(failure,1);REQUIRE(failure.next().status==Status::NO_REACHABLE_TARGET);
}
void boundaries_of_guard(){
    for(int variant=0;variant<4;++variant){
        Adj g{{arc(1),arc(2,2)},{},{arc(1)}};
        if(variant==0) g[2].clear();               // no witness in the supplied graph
        if(variant==1) g[1].push_back(arc(0));     // an exit exists
        if(variant==2) g.push_back({});            // more than two active targets
        if(variant==3) g[0][1].to=1;               // only one distinct local target
        Planner p;REQUIRE(p.install(0,g,0,same));arrive(p,1);
    }
    Adj bounded{{arc(0,1),arc(1,5),arc(2,9)},{},{arc(1,1)}};
    Planner p;REQUIRE(p.install(0,bounded,0,same)); // FIFO selects the direct sink
    arrive(p,2);arrive(p,1);REQUIRE(p.visited_nodes()==3);
}
void failed_minimum_and_revisions(){
    Adj g{{arc(1,1),arc(2,4),arc(3,4)},{},{},{arc(4,1)},{}};
    Planner p;REQUIRE(p.install(1,g,0,same,{3}));
    auto f=p.next();REQUIRE(f.path[0].to==1);
    REQUIRE(p.acknowledge(1,f.ticket,Execution::did_not_move,0));
    auto d=p.next();REQUIRE(d.length==1 && d.path[0].to==2 && d.path_weight==4);
    // Cheap failed slot is excluded from the 1.0x threshold for this revision.
    REQUIRE(p.expect(2));REQUIRE(p.acknowledge(1,d.ticket,Execution::did_not_move,0));
    Adj parallel{{arc(1,5),arc(1,4)},{}};
    for(Revision r=2;r<=4;++r){
        REQUIRE(p.install(r,parallel,0,same));
        for(size_t slot:{1u,0u}){
            auto cmd=p.next();REQUIRE(cmd.path[0].slot==slot && cmd.revision==r);
            REQUIRE(!p.acknowledge(r-1,cmd.ticket,Execution::arrived,1));
            REQUIRE(p.acknowledge(r,cmd.ticket,Execution::did_not_move,0));
        }
        REQUIRE(p.next().status==Status::NO_REACHABLE_TARGET && p.history().empty());
    }
    REQUIRE(p.expect(5));parallel[0]={arc(1,INT_MAX)};
    REQUIRE(p.install(5,parallel,0,same));arrive(p,1);REQUIRE(p.total_weight()==INT_MAX);
}
void validation_and_settlement(){
    static_assert(std::is_same_v<decltype(Edge::w),int>);
    Adj bad{{},{arc(2)}}; Planner p;
    REQUIRE(!p.install(0,bad,0,same));bad[1]={arc(1,0)};REQUIRE(!p.install(0,bad,0,same));
    bad[1][0].w=-1;REQUIRE(!p.install(0,bad,0,same));
    Adj g{{arc(1,INT_MAX)},{arc(0,INT_MAX)}};
    REQUIRE(!p.install(0,g,2,same,{},trusted));REQUIRE(!p.install(0,g,0,same,{2},trusted));
    REQUIRE(!p.install(0,g,0,static_cast<Identity>(10),{},trusted));
    REQUIRE(!p.install(0,g,0,same,{},static_cast<EdgeValidation>(10)));
    REQUIRE(p.install(0,g,0,same,{},trusted));REQUIRE(!p.confirm_complete(0));
    auto d=p.next();REQUIRE(d.path_weight==INT_MAX);
    REQUIRE(!p.install(1,g,0,same,{},trusted));REQUIRE(p.next().status==Status::WAIT_GRAPH);
    REQUIRE(!p.acknowledge(0,d.ticket,Execution::arrived,0));REQUIRE(p.next().status==Status::INVALID_INPUT);
    REQUIRE(p.acknowledge(0,d.ticket,Execution::arrived,1));
    REQUIRE(!p.acknowledge(0,d.ticket,Execution::arrived,1));
    REQUIRE(!p.install(1,g,0,same,{},trusted));REQUIRE(p.install(1,g,1,same,{},trusted));
    REQUIRE(p.next().status==Status::UNRESOLVED && p.history().size()==1 && p.history()[0].revision==0);
    REQUIRE(!p.confirm_complete(0) && p.confirm_complete(1));
    REQUIRE(p.install(2,g,0,Identity::new_namespace,{},trusted));
    REQUIRE(p.history().empty() && p.visited_nodes()==1 && !p.was_visited(1) && p.total_weight()==INT_MAX);
    REQUIRE(!p.install(1,g,1,same));REQUIRE(!p.confirm_complete(2));
    arrive(p,1);REQUIRE(p.total_weight()==2*static_cast<Cost>(INT_MAX));
}
void sparse_failure_rows(){
    Adj g(10);g[0]={arc(8),arc(9,2)};g[9]={arc(7),arc(6,2)};g[6]={arc(0)};
    Planner p;REQUIRE(p.install(0,g,0,same));
    for(int source:{0,9}){
        auto d=p.next();REQUIRE(d.status==Status::MOVE && d.path[0].from==source && d.path[0].slot==0);
        REQUIRE(p.acknowledge(0,d.ticket,Execution::did_not_move,source));
        arrive(p,source==0?9:6);
    }
    REQUIRE(p.next().status==Status::NO_REACHABLE_TARGET && p.history().size()==2);
    REQUIRE(!p.was_visited(7) && !p.was_visited(8));
}
void continuous_shrink(){
    Adj g(8);g[0]={arc(7)};g[7]={arc(0)};Planner p;
    REQUIRE(p.install(0,g,0,same));arrive(p,7);
    REQUIRE(p.expect(1));g[0].push_back(arc(1));
    REQUIRE(p.install(1,g,7,same));arrive(p,0);arrive(p,1);
    REQUIRE(p.expect(2));g.resize(7);g[0]={arc(1)};
    REQUIRE(p.install(2,g,1,same));REQUIRE(p.active_candidates()==5 && p.absent_unvisited()==0);
    REQUIRE(p.visited_nodes()==3 && p.was_visited(7));
    REQUIRE(p.expect(3));g.resize(8);REQUIRE(p.install(3,g,1,same));
    REQUIRE(p.active_candidates()==5 && p.absent_unvisited()==0 && p.was_visited(7));
}
int main(){
    sink(EdgeValidation::check);sink(trusted);boundaries_of_guard();
    failed_minimum_and_revisions();validation_and_settlement();sparse_failure_rows();continuous_shrink();
    std::cout<<"Passed sink witnesses and limits, failed slots and threshold, verified installs, settlement, continuous shrink and exact weights.\n";
}
