// Single decisions against the unmodified, unpruned released policy. Exhaustive
// four-node topologies and small fixed-seed multigraphs are unit fixtures.
#include "../m4_global_planner.hpp"
#include "released.hpp"
#include <iostream>
#include <random>
#include <stdexcept>
using namespace m4;

void check(bool value){if(!value) throw std::runtime_error("decision mismatch");}
struct Counts { unsigned cases=0,detours=0,identical=0; };
void compare(const Adj& g,const std::vector<int>& transit,Counts& count) {
    Planner p; prior::Planner ref;
    check(p.install(0,g,0,Identity::continuous,transit));
    check(ref.install(0,g,0,prior::Identity::continuous,transit));
    const auto baseline=ref.next();const auto d=p.next();++count.cases;
    check(static_cast<int>(baseline.status)==static_cast<int>(d.status));
    if(d.status!=Status::MOVE){++count.identical;return;}
    if(baseline.length==1 && g.size()-1-transit.size()==2) {
        int sink=baseline.path[0].to;
        if(g[sink].empty()) {
            size_t slot=g[0].size();
            for(size_t i=0;i<g[0].size();++i){
                int v=g[0][i].to;
                if(v==0 || v==sink || std::find(transit.begin(),transit.end(),v)!=transit.end())continue;
                if(std::none_of(g[v].begin(),g[v].end(),[&](Edge e){return e.to==sink;}))continue;
                if(slot==g[0].size() || g[0][i].w<g[0][slot].w)slot=i;
            }
            if(slot<g[0].size()){
                check(d.length==1 && d.path[0].from==0 && d.path[0].slot==slot && d.path[0].to==g[0][slot].to &&
                      d.path_weight==static_cast<Cost>(g[0][slot].w));
                check(p.acknowledge(0,d.ticket,Execution::arrived,d.path[0].to));
                size_t steps=0;
                while(p.active_candidates()){
                    auto next=p.next();check(next.status==Status::MOVE && ++steps<=g.size());
                    check(p.acknowledge(0,next.ticket,Execution::arrived,next.path[0].to));
                }
                check(p.was_visited(sink));++count.detours;return;
            }
        }
    }
    check(d.length==baseline.length && d.path_weight==baseline.path_weight);
    for(size_t i=0;i<d.length;++i){
        const auto& a=d.path[i];const auto& b=baseline.path[i];
        check(a.from==b.from && a.to==b.to && a.weight==b.weight && a.slot==b.slot);
    }
    ++count.identical;
}
int main(){
    Counts counts;
    for(unsigned mask=0;mask<4096;++mask)for(int pattern=0;pattern<2;++pattern){
        Adj g(4);unsigned bit=1;
        for(int u=0;u<4;++u)for(int v=0;v<4;++v)if(u!=v){
            if(mask&bit)g[u].push_back({v,pattern?1+(5*u+v)%7:1,0,1});
            bit<<=1;
        }
        for(unsigned flags=0;flags<8;++flags){
            std::vector<int> transit;
            for(int v=1;v<4;++v)if(flags&(1U<<(v-1)))transit.push_back(v);
            compare(g,transit,counts);
        }
    }
    std::mt19937 rng(123456);
    for(unsigned k=0;k<4096;++k){
        int n=5+static_cast<int>(rng()%12);Adj g(n);std::vector<int> transit;
        for(int u=0;u<n;++u){
            if(u && rng()%4!=0)transit.push_back(u);
            for(auto j=rng()%7;j>0;--j)
                g[u].push_back({static_cast<int>(rng()%static_cast<unsigned>(n)),1+static_cast<int>(rng()%16),0,1});
        }
        compare(g,transit,counts);
    }
    std::cout<<"cases,identical,status_or_route_changed_with_proven_detour\n"
             <<counts.cases<<','<<counts.identical<<','<<counts.detours<<'\n';
}
