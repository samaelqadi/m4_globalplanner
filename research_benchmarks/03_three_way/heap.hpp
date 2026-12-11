namespace alloc_profile {
struct Stats {uint64_t live=0,peak=0,count=0,bytes=0,objects=0,peak_objects=0; std::array<uint64_t,5> by_phase{},at_peak{};};
thread_local Stats stats;
thread_local int phase=0; thread_local bool active=false;
struct alignas(max_align_t) Header {size_t size; bool tracked; unsigned char phase;};
}
__attribute__((noinline)) void* operator new(size_t size) {
 using namespace alloc_profile;
 if(size>numeric_limits<size_t>::max()-sizeof(Header))throw bad_alloc();
 auto* p=static_cast<Header*>(malloc(sizeof(Header)+max(size,size_t(1))));
 if(!p)throw bad_alloc();
 p->size=size;p->tracked=active;p->phase=static_cast<unsigned char>(phase);
 if(active){stats.count++;++stats.objects;stats.peak_objects=max(stats.peak_objects,stats.objects);stats.bytes+=size;stats.live+=size;stats.by_phase[phase]+=size;if(stats.live>stats.peak){stats.peak=stats.live;stats.at_peak=stats.by_phase;}}
 return p+1;
}
__attribute__((noinline)) void operator delete(void* ptr) noexcept {if(!ptr)return;auto* p=static_cast<alloc_profile::Header*>(ptr)-1;if(p->tracked){alloc_profile::stats.by_phase[p->phase]-=p->size;--alloc_profile::stats.objects;alloc_profile::stats.live-=p->size;}free(p);}
void operator delete(void* p,size_t) noexcept {::operator delete(p);}
void* operator new[](size_t s){return ::operator new(s);}
void operator delete[](void* p) noexcept{::operator delete(p);}
void operator delete[](void* p,size_t) noexcept{::operator delete(p);}
#define TRACK_START() (alloc_profile::active=true)
#define TRACK_END() (alloc_profile::active=false)
