#ifdef CANDIDATE
#include "candidate.hpp"
#else
#include "baseline.hpp"
#endif
#include <iostream>
#include <random>
#include <iomanip>
#include <queue>
#include <set>
#include <cassert>
#include <tuple>
#include <functional>
using namespace m4;
constexpr int W=10,H=8, N=W*H*4;
constexpr int dx[]={1,0,-1,0},dy[]={0,1,0,-1};
constexpr double pi=3.14159265358979323846;
struct Fixture{WeightedGraph full;NodeId start;std::unordered_map<NodeId,int> idx;int curved=0,back=0,flight=0;};
NodeId nid(int x,int y,int h){return 1000+19*(4*(y*W+x)+h);}
Fixture generate(unsigned seed,int profile,bool reversible){
 std::mt19937 rng(seed); Fixture f; auto& g=f.full;g.schema_version="1";g.graph_id="mission";g.graph_version=1;g.coordinate_frame="fixed";
 bool open[W][H]; for(int x=0;x<W;x++)for(int y=0;y<H;y++)open[x][y]=rng()%100>=16;
 // Four connected sections, corridor cross; some fixtures split by a gap with certified-by-fixture flight bridge.
 for(int x=0;x<W;x++)open[x][1]=true;
 for(int y=0;y<H;y++)open[1][y]=true;
 bool gap=seed%3==0; if(gap)for(int y=0;y<H;y++)open[5][y]=false; if(gap){open[4][1]=true;open[6][1]=true;}
 auto valid=[&](int x,int y){return x>=0&&x<W&&y>=0&&y<H&&open[x][y];};
 auto node=[&](NodeId id,double x,double y,double z,int h,Mobility m){f.idx[id]=g.nodes.size();g.nodes.push_back({id,{x,y,z,h*pi/2,m},{}});};
 for(int x=0;x<W;x++)for(int y=0;y<H;y++)if(valid(x,y))for(int h=0;h<4;h++)node(nid(x,y,h),x,y,0,h,Mobility::GROUND);
 EdgeId eid=0; auto edge=[&](NodeId a,NodeId b,double w,Primitive p){g.nodes[f.idx.at(a)].outgoing.push_back({++eid,b,w,p,1,0});};
 auto cost=[&](double len,bool backward){double k=1.0;if(profile==1)k=(1+(rng()%9))/5.0; if(profile==2)k=(rng()%100<5)?10.0:0.5+(rng()%101)/100.;return len*k*(backward?1.2:1);};
 for(int x=0;x<W;x++)for(int y=0;y<H;y++)if(valid(x,y))for(int h=0;h<4;h++){
   auto a=nid(x,y,h);for(int sign:{1,-1}){if(sign<0&&rng()%100>=65)continue;auto p=sign>0?Primitive::CRAWL_FORWARD:Primitive::CRAWL_BACKWARD;
     int xx=x+sign*dx[h],yy=y+sign*dy[h];if(valid(xx,yy)){edge(a,nid(xx,yy,h),cost(1,sign<0),p);if(sign<0)++f.back;}
     for(int turn:{1,-1}){int hh=(h+turn+4)%4;int nx=x+sign*(dx[h]+dx[hh]),ny=y+sign*(dy[h]+dy[hh]);if(valid(xx,yy)&&valid(x+sign*dx[hh],y+sign*dy[hh])&&valid(nx,ny)){
       edge(a,nid(nx,ny,hh),cost(pi/2,sign<0),p);++f.curved;if(sign<0)++f.back;
       if(rng()%100<4)edge(a,nid(nx,ny,hh),cost(pi/2*1.15,sign<0),p); // parallel feasible alternative fixture
     }}
   }
 }
 if(gap){for(int h:{0,2}){NodeId a=90000+h*10,b=a+1;node(a,4,1,1,h,Mobility::AIR);node(b,6,1,1,h,Mobility::AIR);edge(nid(4,1,h),a,3.3206293149596426+4.031114364130641,Primitive::TAKEOFF);edge(a,b,2*4.031114364130641,Primitive::FLY);edge(b,nid(6,1,h),1.8958495755651545+4.031114364130641,Primitive::LAND);edge(nid(6,1,h),b,3.3206293149596426+4.031114364130641,Primitive::TAKEOFF);edge(b,a,2*4.031114364130641,Primitive::FLY);edge(a,nid(4,1,h),1.8958495755651545+4.031114364130641,Primitive::LAND);f.flight+=6;}}
 if(reversible){
   // Test regime with reciprocal ground movements available. Reverse traversal
   // of a forward curve is a backward curve with swapped endpoints/headings.
   std::vector<std::tuple<NodeId,NodeId,double,Primitive>> reverse;
   for(const auto& n:g.nodes)for(const auto& e:n.outgoing){
     if(e.primitive!=Primitive::CRAWL_FORWARD&&e.primitive!=Primitive::CRAWL_BACKWARD)continue;
     auto p=e.primitive==Primitive::CRAWL_FORWARD?Primitive::CRAWL_BACKWARD:Primitive::CRAWL_FORWARD;
     const auto& row=g.nodes[f.idx.at(e.to)].outgoing;
     if(std::none_of(row.begin(),row.end(),[&](const Edge& r){return r.to==n.id&&r.primitive==p;}))reverse.emplace_back(e.to,n.id,e.weight,p);
   }
   for(auto [a,b,w,p]:reverse)edge(a,b,w,p);
 }
 f.start=nid(1,1,0);return f;
}
// Independent priority-queue oracle used only in test harness, never deployed.
double oracle(const WeightedGraph& g,const std::unordered_map<NodeId,int>& idx,const Planner& p,NodeId src){
 std::vector<double> d(g.nodes.size(),INFINITY);using Q=std::pair<double,int>;std::priority_queue<Q,std::vector<Q>,std::greater<Q>> q;int u=idx.at(src);d[u]=0;q.push({0,u});while(!q.empty()){auto [w,i]=q.top();q.pop();if(w!=d[i])continue;if(!p.was_visited(g.nodes[i].id))return w;for(auto& e:g.nodes[i].outgoing){int j=idx.at(e.to);if(w+e.weight<d[j]){d[j]=w+e.weight;q.push({d[j],j});}}}return INFINITY;
}
// Exact maximum node coverage of any directed walk from start (hindsight only).
// Condense strongly connected components; within an SCC all nodes can be visited.
// A walk can follow only one path in the condensation DAG.
int max_coverage(const Fixture& f){
 const int n=f.full.nodes.size();std::vector<std::vector<int>> a(n),r(n);for(int u=0;u<n;++u)for(auto&e:f.full.nodes[u].outgoing){int v=f.idx.at(e.to);a[u].push_back(v);r[v].push_back(u);}
 std::vector<int> seen(n),order,comp(n,-1),size;std::function<void(int)> dfs=[&](int u){seen[u]=1;for(int v:a[u])if(!seen[v])dfs(v);order.push_back(u);};for(int u=0;u<n;++u)if(!seen[u])dfs(u);
 std::function<void(int,int)> assign=[&](int u,int c){comp[u]=c;++size[c];for(int v:r[u])if(comp[v]<0)assign(v,c);};for(auto it=order.rbegin();it!=order.rend();++it)if(comp[*it]<0){size.push_back(0);assign(*it,int(size.size())-1);}
 std::vector<std::vector<int>> dag(size.size());for(int u=0;u<n;++u)for(int v:a[u])if(comp[u]!=comp[v])dag[comp[u]].push_back(comp[v]);std::vector<int> memo(size.size());std::function<int(int)> dp=[&](int c){if(memo[c])return memo[c];int best=0;for(int v:dag[c])best=std::max(best,dp(v));return memo[c]=size[c]+best;};return dp(comp[f.idx.at(f.start)]);
}
// Independent known-graph coverage and cost oracle: Kosaraju (reverse adjacency),
// then DAG DP. Costs are checked with a test-only priority queue.
struct KnownReference { int source_max, endpoint_max; double best_cost; };
KnownReference known_reference(const WeightedGraph& g,const std::unordered_map<NodeId,int>& idx,const Planner& p,NodeId src,NodeId endpoint){
 const int n=int(g.nodes.size());std::vector<std::vector<int>> adj(n),rev(n);std::vector<bool> visited(n);for(int u=0;u<n;++u){visited[u]=p.was_visited(g.nodes[u].id);for(const auto&e:g.nodes[u].outgoing){int v=idx.at(e.to);adj[u].push_back(v);rev[v].push_back(u);}}
 std::vector<bool> seen(n);std::vector<int> order,comp(n,-1),counts;std::function<void(int)> dfs=[&](int u){seen[u]=true;for(int v:adj[u])if(!seen[v])dfs(v);order.push_back(u);};for(int i=0;i<n;++i)if(!seen[i])dfs(i);
 std::function<void(int,int)> assign=[&](int u,int c){comp[u]=c;if(!visited[u])++counts[c];for(int v:rev[u])if(comp[v]<0)assign(v,c);};for(auto it=order.rbegin();it!=order.rend();++it)if(comp[*it]<0){int c=int(counts.size());counts.push_back(0);assign(*it,c);}
 std::vector<std::vector<int>> dag(counts.size());for(int u=0;u<n;++u)for(int v:adj[u])if(comp[u]!=comp[v])dag[comp[u]].push_back(comp[v]);std::vector<int> memo(counts.size(),-1);std::function<int(int)> dp=[&](int c){if(memo[c]>=0)return memo[c];int best=0;for(int v:dag[c])best=std::max(best,dp(v));return memo[c]=counts[c]+best;};
 int u=idx.at(src),goal=dp(comp[u]),end=dp(comp[idx.at(endpoint)]);std::vector<double> d(n,INFINITY);using Q=std::pair<double,int>;std::priority_queue<Q,std::vector<Q>,std::greater<Q>> q;d[u]=0;q.push({0,u});while(!q.empty()){auto [w,i]=q.top();q.pop();if(w!=d[i])continue;if(!visited[i]){if(dp(comp[i])==goal)return {goal,end,w};continue;}for(auto&e:g.nodes[i].outgoing){int j=idx.at(e.to);if(w+e.weight<d[j]){d[j]=w+e.weight;q.push({d[j],j});}}}return {goal,end,INFINITY};
}
void run(const Fixture& f,int seed,int profile,int visibility,int policy,bool reversible){
 Planner p(0);WeightedGraph g;g.schema_version="1";g.graph_id="mission";g.coordinate_frame="fixed";g.graph_version=1;g.state.graph_id=g.graph_id;g.state.graph_version=1;g.state.state_sequence=1;g.state.confirmed_current_node_id=f.start;
 std::unordered_map<NodeId,int> idx;auto append=[&](NodeId id){if(idx.count(id))return false;idx[id]=g.nodes.size();auto n=f.full.nodes[f.idx.at(id)];n.outgoing.clear();g.nodes.push_back(std::move(n));return true;};
 auto reveal=[&](NodeId id){bool changed=false;auto &pose=f.full.nodes[f.idx.at(id)].pose;for(const auto& n:f.full.nodes){double x=n.pose.x_m-pose.x_m,y=n.pose.y_m-pose.y_m,z=n.pose.z_m-pose.z_m;double forward=x*std::cos(pose.yaw_rad)+y*std::sin(pose.yaw_rad);if(visibility==0||(x*x+y*y+z*z<=4.01&&forward>=-0.01))changed=append(n.id)||changed;}if(changed){for(auto& n:g.nodes){n.outgoing.clear();for(const auto& e:f.full.nodes[f.idx.at(n.id)].outgoing)if(idx.count(e.to))n.outgoing.push_back(e);}}return changed;};
 reveal(f.start);
 assert(p.install(g));NodeId cur=f.start;int moves=0,repeats=0,bad=0,sub=0,checks=0,flight=0;double cost=0,worst=0;int avoidable_loss=0,cover_cost_excess=0;long long lost_candidates=0;std::uint64_t lastfresh=0;std::set<NodeId> seen{cur};Status ending=Status::INVALID_INPUT;
 // full reachable count is diagnostic only; supplied view oracle is used for decisions.
 std::set<NodeId> reachable{cur};std::vector<NodeId> q{cur};for(size_t i=0;i<q.size();i++)for(auto&e:f.full.nodes[f.idx.at(q[i])].outgoing)if(reachable.insert(e.to).second)q.push_back(e.to);
 for(int step=0;step<20000;step++){
   auto d=p.next();ending=d.status;if(d.status!=Status::MOVE){if(d.status==Status::NO_REACHABLE_TARGET||d.status==Status::UNRESOLVED)assert(!std::isfinite(oracle(g,idx,p,cur)));break;}
   assert(d.command&&!d.command->movements.empty());auto c=*d.command;NodeId pos=cur;double pathcost=0;const Edge* first=nullptr;std::set<NodeId> route{pos};
   for(auto r:c.movements){const Edge* e=nullptr;for(auto& candidate:g.nodes[idx.at(pos)].outgoing)if(candidate.id==r.edge_id&&candidate.edge_revision==r.edge_revision){e=&candidate;break;}if(!e||!route.insert(e->to).second){++bad;break;}if(!first)first=e;pos=e->to;pathcost+=e->weight;}
   assert(first&&bad==0&&!p.was_visited(pos));if(p.fresh_decisions!=lastfresh){++checks;lastfresh=p.fresh_decisions;double best=oracle(g,idx,p,cur);assert(std::isfinite(best));if(pathcost>best+1e-9*std::max(1.,best)){++sub;if(best>0)worst=std::max(worst,pathcost/best-1);else worst=INFINITY;}else assert(pathcost+1e-9*std::max(1.,best)>=best);
   #ifdef CHECK_REFERENCE
   auto ref=known_reference(g,idx,p,cur,pos);assert(ref.source_max>=ref.endpoint_max&&std::isfinite(ref.best_cost));if(ref.source_max!=ref.endpoint_max){++avoidable_loss;lost_candidates+=ref.source_max-ref.endpoint_max;}else if(pathcost>ref.best_cost+1e-9*std::max(1.,ref.best_cost))++cover_cost_excess;
#ifdef CANDIDATE
   assert(ref.source_max==ref.endpoint_max);assert(std::abs(pathcost-ref.best_cost)<=1e-9*std::max(1.,ref.best_cost));
#endif
#endif
   }
   auto e=*first;cur=e.to;cost+=e.weight;++moves;if(!seen.insert(cur).second)++repeats;if(e.primitive==Primitive::FLY||e.primitive==Primitive::TAKEOFF||e.primitive==Primitive::LAND)++flight;
   if(visibility&&reveal(cur))++g.graph_version;
   ++g.state.state_sequence;g.state.graph_version=g.graph_version;g.state.confirmed_current_node_id=cur;g.state.execution_id=c.execution_id;g.state.edge_id=e.id;g.state.edge_revision=e.edge_revision;g.state.execution_status=Execution::SUCCEEDED;assert(p.install(g));
 }
 assert(ending==Status::NO_REACHABLE_TARGET||ending==Status::UNRESOLVED);assert(p.history().size()==size_t(moves));assert(p.total_weight()&&std::abs(*p.total_weight()-cost)<1e-8*std::max(1.,cost));
 // Exact visited sets (not merely equal counts) for paired cost comparisons.
 std::string visited_ids;for(auto id:seen){visited_ids+=std::to_string(id);visited_ids+=';';}
 std::cout<<seed<<','<<profile<<','<<visibility<<','<<policy<<','<<f.full.nodes.size()<<','<<reachable.size()<<','<<g.nodes.size()<<','<<seen.size()<<','<<moves<<','<<repeats<<','<<cost<<','<<checks<<','<<sub<<','<<worst<<','<<bad<<','<<p.searches<<','<<p.direct<<','<<p.traps<<','<<p.local_scans<<','<<p.search_scans<<','<<p.queue_pops<<','<<p.relaxations<<','<<p.trace_steps<<','<<p.validation_scans<<','<<p.validation_nodes<<','<<p.validation_calls<<','<<flight<<','<<f.curved<<','<<f.back<<','<<f.flight<<','<<int(ending)<<','<<reversible<<','<<max_coverage(f)<<','<<visited_ids<<','<<p.coverage_builds<<','<<p.coverage_edge_scans<<','<<p.coverage_nodes<<','<<p.reverse_scans<<','<<p.coverage_checks<<','<<p.reselections<<','<<avoidable_loss<<','<<lost_candidates<<','<<cover_cost_excess<<'\n';
}
int main(int argc,char**argv){int start=argc>1?std::stoi(argv[1]):1000,count=argc>2?std::stoi(argv[2]):30;bool reversible=argc>3&&std::stoi(argv[3])!=0;std::cout<<std::setprecision(17)<<"seed,profile,visibility,policy,full_nodes,full_reachable,supplied_nodes,visited,moves,repeats,cost,checks,suboptimal,worst_extra,invalid,searches,direct,traps,local_scans,search_scans,queue_pops,relaxations,trace_steps,validation_scans,validation_nodes,validation_calls,flight_moves,curved_edges,backward_edges,flight_edges,ending,reversible,max_coverage,visited_ids,coverage_builds,coverage_edge_scans,coverage_nodes,reverse_scans,coverage_checks,reselections,avoidable_loss,lost_candidates,cover_cost_excess\n";for(int i=0;i<count;i++)for(int profile=0;profile<3;profile++){auto f=generate(start+i,profile,reversible);for(int vis=0;vis<2;vis++)run(f,start+i,profile,vis,0,reversible);}}
