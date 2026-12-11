// Isolate allocation strategy by replaying only the archived traversal counts.
#include "../m4_global_planner.hpp"
#include <cstdlib>
#include <iostream>
#include <new>
using namespace std;
#include "heap.hpp"
int main(){
    size_t lengths[84]{};
    for(auto& length:lengths) if(!(cin>>length)) return 1;
    cout<<"storage,steps,max_requested_history_heap,allocations,previous_records_relocated\n";
    for(bool smaller:{false,true}){
        uint64_t peak=0,allocs=0,relocations=0,steps=0;
        for(auto length:lengths){
            alloc_profile::stats={};alloc_profile::active=true;
            {
                vector<m4::Traversal> history;
                for(size_t i=0;i<length;++i){
                    if(history.size()==history.capacity()){
                        relocations+=history.size();
                        if(smaller) history.reserve(i+max<size_t>(i/2,1));
                    }
                    history.push_back({0,{0,1,0,1}});
                }
                steps+=history.size();
            }
            alloc_profile::active=false;
            if(alloc_profile::stats.live) return 1;
            peak=max(peak,alloc_profile::stats.peak);allocs+=alloc_profile::stats.count;
        }
        cout<<(smaller?"one_and_a_half_growth":"standard_vector")<<','<<steps<<','<<peak<<','<<allocs<<','<<relocations<<'\n';
    }
}
