// Metrics in all three implementations share exactly the same observation sites.
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <memory>
#include <new>
#include <optional>
#include <stdexcept>
#include <vector>
using namespace std;
#include "heap.hpp"

struct Access { uint64_t rows=0, slots=0; };
static Access access_count;
static size_t visit_flags;
template<class It,class T> auto measured_count(It first,It last,const T& v) {
    visit_flags+=static_cast<size_t>(last-first);return std::count(first,last,v);
}
template<class T,bool Rows>
struct MeasuredVector : vector<T> {
    using Base=vector<T>;
    using Base::Base;
    using Base::operator[];
    static void read() { if(Rows) ++access_count.rows; else ++access_count.slots; }
    const T& operator[](size_t n) const { read(); return Base::operator[](n); }
    struct Reader {
        typename Base::const_iterator it;
        const T& operator*() const { read(); return *it; }
        Reader& operator++() { ++it;return *this; }
        bool operator!=(const Reader& rhs) const {return it!=rhs.it;}
    };
    Reader begin() const {return {Base::begin()};}
    Reader end() const {return {Base::end()};}
};

#include "measured.hpp"
using namespace m4;
static void check(bool v){ if(!v) throw runtime_error("measurement fixture failed"); }
struct Run {
    optional<Planner> planner;
    Access installs, decisions;
    uint64_t hash=0,cost=0,ticket=0,revision=0;
    size_t moves=0;
    int position=0;
    explicit Run(){
        alloc_profile::stats={};visit_flags=0;alloc_profile::active=true;
#if GENERATION==0
        planner.emplace(2);
#else
        planner.emplace();
#endif
    }
    void bind(const Adj& g,bool new_ids=false) {
        ++revision;access_count={};
#if GENERATION!=0
        auto ids=new_ids?Identity::new_namespace:Identity::continuous;
#if GENERATION==3
        check(planner->install(revision,g,position,ids,{},EdgeValidation::verified_upstream));
#else
        check(planner->install(revision,g,position,ids));
#endif
#else
        (void)g;(void)new_ids;
#endif
        installs.rows+=access_count.rows;installs.slots+=access_count.slots;
    }
    bool step(Adj& g){
        access_count={};
#if GENERATION==0
        int s=planner->choose(g,position,static_cast<int>(revision));
        bool move=s>=0;size_t slot=static_cast<size_t>(s);
#else
        auto d=planner->next();
        bool move=d.status==Status::MOVE;size_t slot=move?d.path[0].slot:0;
        if(!move)check(d.status==Status::UNRESOLVED || d.status==Status::NO_REACHABLE_TARGET);
#endif
        decisions.rows+=access_count.rows;decisions.slots+=access_count.slots;
        if(!move)return false;
        const auto e=g[position][slot]; // mutable indexing is verifier-side and uncharged
        hash=hash*1000003+static_cast<uint64_t>(position+1)*97+slot;cost+=static_cast<uint64_t>(e.w);
        position=e.to;++moves;
#if GENERATION!=0
        check(planner->acknowledge(revision,d.ticket,Execution::arrived,position));
#endif
        return true;
    }
    void finish(const char* name){
        const auto stats=alloc_profile::stats;alloc_profile::active=false;
        cout<<GENERATION<<','<<name<<','<<moves<<','<<cost<<','<<hash<<','<<installs.rows<<','<<installs.slots<<','
            <<decisions.rows<<','<<decisions.slots<<','<<stats.peak<<','<<stats.live<<','<<stats.count<<','<<visit_flags<<'\n';
        planner.reset();check(alloc_profile::stats.live==0);
    }
};

int main(){
    { // 32 structural publications. Every publication changes a supplied weight.
        constexpr int n=1024;Adj g(n);
        for(int i=0;i<n;++i)g[i].push_back({(i+1)%n,3,0,1});
        Run r;
        for(int k=0;k<32;++k) {
#if GENERATION!=0
            check(r.planner->expect(r.revision+1));
#endif
            ++g[n-1][0].w;r.bind(g);check(r.step(g));
        }
        r.finish("publications");
    }
    {
        Adj g(65);for(int i=1;i<=64;++i)g[0].push_back({i,65-i,0,1});
        Run r;r.bind(g);check(r.step(g));r.finish("64_way_choice");
    }
    {
        constexpr int n=1024;Adj initial(n),replacement(n);
        for(int i=0;i<n-2;++i)initial[i].push_back({i+1,1,0,1});
        replacement[n-2]={{0,1,0,1},{1,10,0,1}};
        replacement[0]={{n-1,1,0,1}};
        for(int i=1;i<n-2;++i)replacement[i].push_back({i+1,10,0,1});
        Run r;r.bind(initial);for(int i=0;i<n-2;++i)check(r.step(initial));
        r.bind(replacement);r.installs={};r.decisions={}; // measure the two final moves and terminal decision
        check(r.step(replacement));check(r.step(replacement));check(!r.step(replacement));
        r.finish("fifo_frontier");
    }
#if GENERATION!=0
    {
        Adj g(16384);g[0].push_back({1,1,0,1});
        Run r;r.bind(g);auto d=r.planner->next();check(d.status==Status::MOVE);
        check(r.planner->acknowledge(r.revision,d.ticket,Execution::did_not_move,0));
        check(!r.step(g));r.finish("all_failed");
    }
    {
        Adj g(16384),shorter(g.size()-1); Run r;r.bind(g);r.bind(shorter);
        check(r.planner->active_candidates()==shorter.size()-1 && r.planner->absent_unvisited()==1);
        r.finish("shrink_one");
    }
#endif
    for(bool reset:{false,true}) {
        constexpr int n=2048;
        Adj g(n),tiny(1);
        for(int i=0;i<n-2;++i) {
            g[i].push_back({i+1,1,0,1});g[i+1].push_back({i,1,0,1});
        }
        g[0].push_back({n-1,2,0,1});
        Run r;r.bind(g);
        while(r.step(g))check(r.moves<=2*n);
        check(r.moves==2*n-3 && r.cost==2*n-2);
        if(reset){
#if GENERATION==0
            r.finish("chain_repeat");continue;
#else
            check(r.planner->history().size()==r.moves);
            auto total=r.planner->total_weight();r.position=0;r.bind(tiny,true);
            check(r.planner->history().empty() && r.planner->total_weight()==total);
#endif
        }
        r.finish(reset?"after_namespace_shrink":"chain");
    }
    {
        Adj g(3);
        g[0].push_back({1,1,0,1});g[0].push_back({2,2,0,1});
        g[2].push_back({1,2,0,1});g[2].push_back({0,2,0,1});
        Run r;r.bind(g);while(r.step(g))check(r.moves<=2);r.finish("terminal_fork");
    }
}
