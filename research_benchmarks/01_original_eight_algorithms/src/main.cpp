#include <climits>
#include <cstdlib>
#include <new>
#include <cstddef>
#include <memory>
#include <optional>
#include <algorithm>
#include <array>
#include <cassert>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <deque>
#include <fstream>
#include <iostream>
#include <limits>
#include <numeric>
#include <random>
#include <set>
#include <string>
#include <tuple>
#include <vector>
#include <linux/perf_event.h>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#include <unistd.h>
using namespace std;
#include "../include/planner.hpp"
using namespace m4;
#ifndef NO_WORK
namespace alloc_profile {
struct Stats {uint64_t live=0,peak=0,count=0,bytes=0;};
thread_local Stats stats;
thread_local bool active=false;
struct alignas(max_align_t) Header {size_t size; bool tracked;};
}
__attribute__((noinline)) void* operator new(size_t size) {
 using namespace alloc_profile;
 if(size>numeric_limits<size_t>::max()-sizeof(Header))throw bad_alloc();
 auto* p=static_cast<Header*>(malloc(sizeof(Header)+max(size,size_t(1))));
 if(!p)throw bad_alloc();
 p->size=size;p->tracked=active;
 if(active){stats.count++;stats.bytes+=size;stats.live+=size;stats.peak=max(stats.peak,stats.live);}
 return p+1;
}
__attribute__((noinline)) void operator delete(void* ptr) noexcept {if(!ptr)return;auto* p=static_cast<alloc_profile::Header*>(ptr)-1;if(p->tracked)alloc_profile::stats.live-=p->size;free(p);}
void operator delete(void* p,size_t) noexcept {::operator delete(p);}
void* operator new[](size_t s){return ::operator new(s);}
void operator delete[](void* p) noexcept{::operator delete(p);}
void operator delete[](void* p,size_t) noexcept{::operator delete(p);}
#define TRACK_START() (alloc_profile::active=true)
#define TRACK_END() (alloc_profile::active=false)
#else
#define TRACK_START() ((void)0)
#define TRACK_END() ((void)0)
#endif
struct Cycles {
 int fd=-1; string error;
 Cycles(){
 #ifdef NO_WORK
 perf_event_attr a{};a.type=PERF_TYPE_HARDWARE;a.size=sizeof(a);a.config=PERF_COUNT_HW_CPU_CYCLES;a.disabled=1;a.exclude_kernel=1;a.exclude_hv=1;a.pinned=1;
 fd=syscall(SYS_perf_event_open,&a,0,-1,-1,0);if(fd<0)error=strerror(errno);
 #else
 error="disabled in operation-count build; use NO_WORK cycle build";
 #endif
 }
 ~Cycles(){if(fd>=0)close(fd);}
 void start(){if(fd>=0){if(ioctl(fd,PERF_EVENT_IOC_RESET,0)<0||ioctl(fd,PERF_EVENT_IOC_ENABLE,0)<0){close(fd);fd=-1;error="counter enable/reset failed";}}}
 long long end(){if(fd<0)return -1; if(ioctl(fd,PERF_EVENT_IOC_DISABLE,0)<0)return -1;uint64_t x=0;return read(fd,&x,sizeof(x))==sizeof(x)?(long long)x:-1;}
};
struct Map {int W,H,Z,start; vector<char> cell; Adj a; vector<char> relevant; vector<pair<int,int>> dynamic; int rooms=0,windows=0,obstacles=0,gaps=0,steps=0,stairs=0,bypass=0,oneway=0; int id(int x,int y,int z)const{return (z*H+y)*W+x;} bool inside(int x,int y,int z)const{return x>=0&&x<W&&y>=0&&y<H&&z>=0&&z<Z;} };
const int dx[4]={1,-1,0,0},dy[4]={0,0,1,-1};
int crawlCost(const Adj&a,int u,int v,int bound){vector<int>d(a.size(),INF);vector<char>inq(a.size());deque<int>q;d[u]=0;q.push_back(u);inq[u]=1;while(!q.empty()){int x=q.front();q.pop_front();inq[x]=0;for(auto e:a[x])if(!e.mode&&d[x]+e.w<d[e.to]&&d[x]+e.w<=bound){d[e.to]=d[x]+e.w;if(!inq[e.to]){q.push_back(e.to);inq[e.to]=1;}}}return d[v];}
Map generate(unsigned seed,int scale){mt19937 rng(seed);auto ri=[&](int a,int b){return uniform_int_distribution<int>(a,b)(rng);};Map m; m.W=22+scale*6+ri(0,3);m.H=19+scale*5+ri(0,3);m.Z=1+scale/2+ri(0,1);int n=m.W*m.H*m.Z;m.cell.assign(n,'.');m.a.resize(n);m.relevant.assign(n,0);
 for(int z=0;z<m.Z;z++){
 for(int y=0;y<m.H;y++)for(int x=0;x<m.W;x++)if(x==0||y==0||x==m.W-1||y==m.H-1)m.cell[m.id(x,y,z)]='#';
 vector<int> xs{0},ys{0};for(int x=ri(5,7);x<m.W-3;x+=ri(5,8))xs.push_back(x);xs.push_back(m.W-1);for(int y=ri(5,7);y<m.H-3;y+=ri(5,8))ys.push_back(y);ys.push_back(m.H-1);m.rooms+=(xs.size()-1)*(ys.size()-1);
 for(size_t i=1;i+1<xs.size();i++)for(int y=1;y<m.H-1;y++)m.cell[m.id(xs[i],y,z)]='#';
 for(size_t j=1;j+1<ys.size();j++)for(int x=1;x<m.W-1;x++)m.cell[m.id(x,ys[j],z)]='#';
 for(size_t i=1;i+1<xs.size();i++)for(size_t j=1;j<ys.size();j++){int y=ri(ys[j-1]+1,ys[j]-1);m.cell[m.id(xs[i],y,z)]='.';if(ri(0,2)==0&&y+1<ys[j])m.cell[m.id(xs[i],y+1,z)]='.';}
 for(size_t j=1;j+1<ys.size();j++)for(size_t i=1;i<xs.size();i++){int x=ri(xs[i-1]+1,xs[i]-1);m.cell[m.id(x,ys[j],z)]='.';}
 for(int x=1;x<m.W-1;x++){m.cell[m.id(x,m.H/2,z)]='.';m.cell[m.id(x,m.H/2+1,z)]='.';}
 for(int i=0;i<m.W/4;i++){int x=ri(1,m.W-2);int y=ri(0,1)?0:m.H-1;auto &c=m.cell[m.id(x,y,z)];if(c!='W'){c='W';m.windows++;}}
 // Furniture blocks inside rooms; O = low obstacle with modeled clear air, X = tall obstacle.
 for(int i=0;i<m.W*m.H/22;i++){int x=ri(2,m.W-3),y=ri(2,m.H-3);char c=ri(0,2)?'O':'X';int w=ri(1,2),h=ri(1,2);for(int a=0;a<w;a++)for(int b=0;b<h;b++)if(m.cell[m.id(x+a,y+b,z)]=='.'&&y+b!=m.H/2&&y+b!=m.H/2+1){m.cell[m.id(x+a,y+b,z)]=c;m.obstacles++;}}
 // Floor discontinuities: no crawling across or onto these cells.
 for(int i=0;i<m.W*m.H/45;i++){int x=ri(2,m.W-3),y=ri(2,m.H-3);if(m.cell[m.id(x,y,z)]=='.'&&y!=m.H/2&&y!=m.H/2+1){bool gap=ri(0,1);m.cell[m.id(x,y,z)]=gap?'G':'S';if(gap)m.gaps++;else m.steps++;}}
 }
 auto free=[&](int u){return m.cell[u]=='.';};
 for(int z=0;z<m.Z;z++)for(int y=1;y<m.H-1;y++)for(int x=1;x<m.W-1;x++){int u=m.id(x,y,z);if(!free(u))continue;for(int k=0;k<4;k++){int v=m.id(x+dx[k],y+dy[k],z);if(free(v))m.a[u].push_back({v,ri(8,15),0,1});}}
 vector<tuple<int,int,int,int>> flights;for(int z=0;z<m.Z;z++)for(int y=1;y<m.H-1;y++)for(int x=1;x<m.W-1;x++){int u=m.id(x,y,z);if(!free(u))continue;for(int k=0;k<4;k++){int xx=x+2*dx[k],yy=y+2*dy[k];if(!m.inside(xx,yy,z))continue;int v=m.id(xx,yy,z);if(!free(v))continue;char c=m.cell[m.id(x+dx[k],y+dy[k],z)];if(c=='G'||c=='S')flights.emplace_back(u,v,ri(30,42),c=='G'?2:3);else if(c=='O'){int w=ri(24,32); // only add if a finite crawling alternative exists and is strictly more expensive
 int cheap=crawlCost(m.a,u,v,w);if(cheap==INF && crawlCost(m.a,u,v,INF/2)<INF)flights.emplace_back(u,v,w,1);}}}
 for(auto [u,v,w,mode]:flights){m.a[u].push_back({v,w,mode,2});if(mode==1)m.bypass++;}
 // Stair shafts between adjacent floors, fly only, unobstructed shaft by construction.
 for(int z=0;z+1<m.Z;z++){vector<int> candidates;for(int y=2;y<m.H-2;y++)for(int x=2;x<m.W-2;x++)if(free(m.id(x,y,z))&&free(m.id(x,y,z+1)))candidates.push_back(m.id(x,y,z));shuffle(candidates.begin(),candidates.end(),rng);for(int i=0;i<min(3,(int)candidates.size());i++){int u=candidates[i],v=u+m.W*m.H;m.a[u].push_back({v,ri(42,56),4,3});m.a[v].push_back({u,ri(38,50),4,3});m.stairs++;}}
 // Start in largest directed reachable component (selection is simulator-only).
 vector<char> seen(n);int best=0;for(int u=0;u<n;u++)if(free(u)&&!seen[u]){vector<int>q{u};seen[u]=1;for(size_t i=0;i<q.size();i++)for(auto e:m.a[q[i]])if(!seen[e.to]){seen[e.to]=1;q.push_back(e.to);}if((int)q.size()>best){best=q.size();m.start=q[ri(0,q.size()-1)];}}
 // Dynamic changes affect only non-tree crawl edges; protect a bidirectional spanning tree.
 vector<int> parent(n,-1);vector<int>q{m.start};parent[m.start]=m.start;for(size_t i=0;i<q.size();i++)for(auto e:m.a[q[i]])if(parent[e.to]<0){parent[e.to]=q[i];q.push_back(e.to);}for(int u:q)for(auto e:m.a[u])if(!e.mode&&u<e.to&&parent[u]!=e.to&&parent[e.to]!=u)m.dynamic.emplace_back(u,e.to);shuffle(m.dynamic.begin(),m.dynamic.end(),rng);if(m.dynamic.size()>24)m.dynamic.resize(24);
 // Sparse one-way route restrictions model directional feasibility; never remove tree edges or closure test pairs.
 for(int u:q){auto& a=m.a[u];for(size_t i=0;i<a.size();){auto e=a[i];int v=e.to;pair<int,int> pairid{min(u,v),max(u,v)};
 if(e.mode==0&&parent[u]!=v&&parent[v]!=u&&find(m.dynamic.begin(),m.dynamic.end(),pairid)==m.dynamic.end()&&ri(0,99)<4){a.erase(a.begin()+i);m.oneway++;}else i++;}}

 // Ground-truth small alcoves only: degree-one crawl cell, no other outgoing route. Not exposed to planner.
 for(int u=0;u<n;u++)if(free(u)){m.relevant[u]=1; if(m.a[u].size()==1 && m.a[u][0].mode==0 && ri(0,3)==0 && u!=m.start)m.relevant[u]=0;}
 return m;
}
struct World {const Map&m; Adj graph;vector<int> local,global;vector<char> scanned;int cur,step=0;pair<int,int> closed{-1,-1};int revisions=0, remaps=0;World(const Map&m):m(m),local(m.a.size(),-1),scanned(m.a.size()){cur=add(m.start);observe();}int add(int u){if(local[u]>=0)return local[u];local[u]=graph.size();global.push_back(u);graph.emplace_back();return local[u];}
 bool active(int u,int v)const{return !((u==closed.first&&v==closed.second)||(v==closed.first&&u==closed.second));}
 void insert(int u,Edge e){int a=add(u),b=add(e.to);e.to=b;for(auto &x:graph[a])if(x.to==b&&x.mode==e.mode){x=e;return;}graph[a].push_back(e);}
 void observe(){int u=global[cur];if(!scanned[u]){scanned[u]=1; // four sequential restricted forward observations; only incident edges; no room visibility
 for(auto e:m.a[u]){if(active(u,e.to))insert(u,e); // a reverse edge is not assumed; only if verified by same visible segment
 for(auto r:m.a[e.to])if(r.to==u&&r.mode==e.mode&&active(e.to,u))insert(e.to,r);}}
 revisions++;}
 void remap(){if(m.dynamic.empty()||step%47!=0)return;auto old=closed;int phase=step/47;closed=phase%2?m.dynamic[(phase/2)%m.dynamic.size()]:pair<int,int>{-1,-1};auto update=[&](pair<int,int> p){if(p.first<0)return;for(int u:{p.first,p.second}){int v=u==p.first?p.second:p.first;if(local[u]<0||local[v]<0)continue;auto& a=graph[local[u]];a.erase(remove_if(a.begin(),a.end(),[&](Edge e){return e.to==local[v]&&!e.mode;}),a.end());if(active(u,v)&&(scanned[u]||scanned[v]))for(auto e:m.a[u])if(e.to==v&&!e.mode)insert(u,e);}};update(old);update(closed);revisions++;remaps++;}
 void move(Edge e,bool dynamic=true){bool ok=false;for(auto x:graph[cur])if(x.to==e.to&&x.w==e.w&&x.mode==e.mode)ok=true;if(!ok)throw runtime_error("invalid local path");int u=global[cur],v=global[e.to];bool trueok=false;for(auto x:m.a[u])if(x.to==v&&x.w==e.w&&x.mode==e.mode&&active(u,v))trueok=true;if(!trueok)throw runtime_error("invalid ground truth path");cur=e.to;step++;if(dynamic)remap();observe();}
};
struct Result{long long cost=0,repeat=0,flightcost=0,irrelevantcost=0,cycles=0,maxcycles=0,initcycles=-1,teardowncycles=-1;int distance=0,steps=0,repeatsteps=0,flight=0,flightdist=0,seen=0,relevant=0,irrelevant=0,success=0,invalid=0,stall=0;bool cycleok=true;Work work;uint64_t peak_heap=0,allocation_count=0,allocated_bytes=0;long long reverse_cost=0,avoidable_flight_cost=0;int reverse_steps=0,avoidable_flights=0;vector<long long> cycle_samples;};
Result run(const Map&m,int p,Cycles&counter,bool dynamic=true){World w(m);
 #ifndef NO_WORK
 alloc_profile::stats={};
 #endif
 optional<Planner> holder;Result r;TRACK_START();counter.start();holder.emplace(p);r.initcycles=counter.end();TRACK_END();if(r.initcycles<0)r.cycleok=false;else r.cycles+=r.initcycles;Planner& pl=*holder;set<pair<int,int>> traversed;int previous=0,stalled=0;while(w.step<30*(int)m.a.size()){if(w.global.size()==0)break;TRACK_START();counter.start();int next=pl.choose(w.graph,w.cur,w.remaps);long long c=counter.end();TRACK_END();if(c<0)r.cycleok=false;else{r.cycles+=c;r.maxcycles=max(r.maxcycles,c);r.cycle_samples.push_back(c);}if(next<0)break;auto e=w.graph[w.cur][next];int u=w.global[w.cur],v=w.global[e.to];r.cost+=e.w;r.distance+=e.len;r.steps++;if(traversed.count({v,u})){r.reverse_cost+=e.w;r.reverse_steps++;}if(!traversed.insert({u,v}).second){r.repeat+=e.w;r.repeatsteps++;}if(e.mode){r.flight++;r.flightcost+=e.w;r.flightdist+=e.len;if(crawlCost(w.graph,w.cur,e.to,e.w-1)<INF){r.avoidable_flights++;r.avoidable_flight_cost+=e.w;}}if(!m.relevant[v])r.irrelevantcost+=e.w;try{w.move(e,dynamic);}catch(const exception&){r.invalid++;break;}if(pl.clock==previous)stalled++;else stalled=0;previous=pl.clock;if(stalled>2*(int)w.graph.size()){r.stall++;break;}}
 for(int u=0;u<(int)m.a.size();u++)if(w.scanned[u]){r.seen++;if(m.relevant[u])r.relevant++;else r.irrelevant++;}
 r.work=pl.work;
 #ifndef NO_WORK
 r.peak_heap=alloc_profile::stats.peak;r.allocation_count=alloc_profile::stats.count;r.allocated_bytes=alloc_profile::stats.bytes;
 #endif
 TRACK_START();counter.start();holder.reset();r.teardowncycles=counter.end();TRACK_END();if(r.teardowncycles<0)r.cycleok=false;else r.cycles+=r.teardowncycles;
 return r;}
int main(int argc,char**argv){int maps=argc>1?stoi(argv[1]):36;unsigned base=argc>2?stoul(argv[2]):83017;string prefix=argc>3?argv[3]:"results/";bool dynamic=argc<=4||string(argv[4])!="static";Cycles counter;cerr<<"PMU: "<<(counter.fd<0?counter.error:"available")<<"\n";ofstream meta(prefix+"maps.csv"),out(prefix+"runs.csv"),pmu(prefix+"pmu.txt");pmu<<(counter.fd<0?counter.error:"available (user-mode hardware core cycles)")<<"\n";long long measurement=0;int valid=0;for(int i=0;i<100;i++){counter.start();long long c=counter.end();if(c>=0){measurement+=c;valid++;}}pmu<<"empty_regions_valid="<<valid<<"\n";if(valid)pmu<<"empty_region_mean_cycles="<<(measurement/valid)<<"\n";
 meta<<"seed,scale,width,height,floors,rooms,windows,obstacle_cells,gaps,step_cells,stairs,bypass_edges,reachable,reachable_relevant,reachable_irrelevant,unreachable_free,edges,lower_bound,dynamic_pairs,oneway_removed\n";out<<"seed,policy,cost,distance,steps,repeat_cost,repeat_steps,flight_count,flight_cost,flight_distance,irrelevant_entry_cost,visited,relevant_visited,irrelevant_visited,success,invalid,stall,cycles,max_decision_cycles,edge_checks,vertex_checks,queue_ops,scores,resets,relaxations,visit_ops,function_entries,work_proxy,searches,cache_hits,remap_decisions,peak_heap_bytes,allocation_count,allocated_bytes,reverse_cost,reverse_steps,avoidable_flights,avoidable_flight_cost,p95_cycles,p99_cycles,init_cycles,teardown_cycles\n";
 for(int k=0;k<maps;k++){unsigned seed=base+k*7919;int scale=k%4;Map m=generate(seed,scale);if(k<4){ofstream sample(prefix+"map_"+to_string(seed)+".txt");sample<<"# wall, W window, O low obstacle, X tall obstacle, G gap, S step, . traversable, @ start, T stair endpoint\n";for(int z=0;z<m.Z;z++){sample<<"Floor "<<z<<"\n";for(int y=0;y<m.H;y++){for(int x=0;x<m.W;x++){int u=m.id(x,y,z);char c=m.cell[u];if(u==m.start)c='@';else for(auto e:m.a[u])if(e.mode==4)c='T';sample<<c;}sample<<'\n';}}}vector<int> q{m.start};vector<char> seen(m.a.size());seen[m.start]=1;for(size_t i=0;i<q.size();i++)for(auto e:m.a[q[i]])if(!seen[e.to]){seen[e.to]=1;q.push_back(e.to);}int rel=0,unreach=0,edges=0;long long lb=0;vector<int> incoming(m.a.size(),INF);for(int u:q){rel+=m.relevant[u];edges+=m.a[u].size();for(auto e:m.a[u])incoming[e.to]=min(incoming[e.to],e.w);}for(int u:q)if(u!=m.start&&m.relevant[u])lb+=incoming[u];for(int i=0;i<(int)m.a.size();i++)if(m.cell[i]=='.'&&!seen[i])unreach++;
 meta<<seed<<','<<scale<<','<<m.W<<','<<m.H<<','<<m.Z<<','<<m.rooms<<','<<m.windows<<','<<m.obstacles<<','<<m.gaps<<','<<m.steps<<','<<m.stairs<<','<<m.bypass<<','<<q.size()<<','<<rel<<','<<q.size()-rel<<','<<unreach<<','<<edges<<','<<lb<<','<<m.dynamic.size()<<','<<m.oneway<<'\n';
 // Same immutable map and change schedule, fresh simulator and planner for each policy; rotate order.
 for(int j=0;j<8;j++){int p=(j+k)%8;Result r=run(m,p,counter,dynamic);r.success=(r.relevant==rel&&r.seen==(int)q.size()&&!r.invalid&&!r.stall);auto a=r.work;out<<seed<<','<<p<<','<<r.cost<<','<<r.distance<<','<<r.steps<<','<<r.repeat<<','<<r.repeatsteps<<','<<r.flight<<','<<r.flightcost<<','<<r.flightdist<<','<<r.irrelevantcost<<','<<r.seen<<','<<r.relevant<<','<<r.irrelevant<<','<<r.success<<','<<r.invalid<<','<<r.stall<<','<<(r.cycleok?to_string(r.cycles):"")<<','<<(r.cycleok?to_string(r.maxcycles):"")<<','<<a.edge<<','<<a.vertex<<','<<a.queue<<','<<a.score<<','<<a.reset<<','<<a.trace<<','<<a.visit<<','<<a.call<<','<<a.total()<<','<<a.searches<<','<<a.cachehits<<','<<a.remapdecisions<<','<<r.peak_heap<<','<<r.allocation_count<<','<<r.allocated_bytes<<','<<r.reverse_cost<<','<<r.reverse_steps<<','<<r.avoidable_flights<<','<<r.avoidable_flight_cost<<',';if(r.cycleok&&!r.cycle_samples.empty()){sort(r.cycle_samples.begin(),r.cycle_samples.end());size_t n=r.cycle_samples.size();out<<r.cycle_samples[(95*n+99)/100-1]<<','<<r.cycle_samples[(99*n+99)/100-1];}else out<<',';out<<','<<(r.initcycles<0?"":to_string(r.initcycles))<<','<<(r.teardowncycles<0?"":to_string(r.teardowncycles))<<'\n';}meta.flush();out.flush();cerr<<"map "<<k+1<<"/"<<maps<<" nodes="<<q.size()<<"\n";
 }
 return 0;
}
