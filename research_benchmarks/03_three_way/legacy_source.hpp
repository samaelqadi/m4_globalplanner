#pragma once
// Planner-only API: immutable sparse directed weighted adjacency list,
// current node and graph remap revision. No simulator, map or cost function.
#include <algorithm>
#include <array>
#include <climits>
#include <cstdint>
#include <deque>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>
namespace m4 {
using namespace std;
constexpr int INF=1000000000;
struct Edge {int to,w,mode,len;}; // mode: 0 crawl, 1 cheap obstacle bypass, 2 gap, 3 step, 4 stairs
using Adj=vector<vector<Edge>>;
struct Work {uint64_t edge=0,vertex=0,queue=0,score=0,reset=0,trace=0,visit=0,call=0,searches=0,cachehits=0,remapdecisions=0; uint64_t total() const{return edge+vertex+queue+score+reset+trace+visit+call;}};
#ifdef NO_WORK
#define COUNT(field,n) ((void)0)
#else
#define COUNT(field,n) (work.field+=(n))
#endif
struct Planner {int policy;Work work;vector<int> visited,d,first,inq,parent,parentEdge;vector<Edge> route;int cachedRemap=-1;deque<int> q;int clock=0; Planner(int p):policy(p){};
 void sync(int n,int u){COUNT(call,1);int old=visited.size();if(n>old){visited.resize(n);COUNT(reset,n-old);}if(!visited[u]){visited[u]=++clock;COUNT(visit,1);}}
 // FIFO label-correcting shortest paths, not Dijkstra. No fixed goal. All reachable candidates are considered.
 // Stop propagating through unvisited targets (first discovery triggers a new decision).
 void search(const Adj&a,int u,int cap=INF,bool all=false,int edgeCap=INF){COUNT(call,1);COUNT(searches,1);int n=a.size();d.assign(n,INF);first.assign(n,-1);inq.assign(n,0);parent.assign(n,-1);parentEdge.assign(n,-1);COUNT(reset,5*n);q.clear();d[u]=0;q.push_back(u);inq[u]=1;COUNT(queue,1);while(!q.empty()){int x=q.front();q.pop_front();inq[x]=0;COUNT(queue,1);COUNT(vertex,1);if(x!=u&&!all&&!visited[x])continue;for(int i=0;i<(int)a[x].size();i++){auto e=a[x][i];COUNT(edge,1);if(e.w>edgeCap)continue;int nd=d[x]+e.w;if(nd<d[e.to]&&nd<=cap){d[e.to]=nd;first[e.to]=x==u?i:first[x];parent[e.to]=x;parentEdge[e.to]=i;COUNT(trace,1);if(!inq[e.to]){q.push_back(e.to);inq[e.to]=1;COUNT(queue,1);}}}}}
 int commit(const Adj&a,int u,int v){COUNT(call,1);route.clear();for(int x=v;x!=u;){int p=parent[x],i=parentEdge[x];if(p<0||i<0)throw runtime_error("invalid predecessor");route.push_back(a[p][i]);COUNT(trace,1);x=p;}if(route.empty())return -1;auto e=route.back();route.pop_back();for(int i=0;i<(int)a[u].size();i++){COUNT(edge,1);if(a[u][i].to==e.to&&a[u][i].mode==e.mode&&a[u][i].w==e.w)return i;}throw runtime_error("invalid cached path");}
 int choose(const Adj&a,int u,int remap=0){COUNT(call,1);bool fresh=u>=(int)visited.size()||!visited[u];sync(a.size(),u);
 if(fresh||cachedRemap!=remap)route.clear();
 if(cachedRemap>=0&&cachedRemap!=remap)COUNT(remapdecisions,1);
 cachedRemap=remap;
 if(!route.empty()){auto e=route.back();for(int i=0;i<(int)a[u].size();i++){COUNT(edge,1);if(a[u][i].to==e.to&&a[u][i].mode==e.mode&&a[u][i].w==e.w){route.pop_back();COUNT(cachehits,1);return i;}}route.clear();}int local=-1,minw=INF;for(int i=0;i<(int)a[u].size();i++){auto e=a[u][i];COUNT(edge,1);minw=min(minw,e.w);if(!visited[e.to]&&(local<0||make_pair(e.w,e.to)<make_pair(a[u][local].w,a[u][local].to))){local=i;COUNT(score,1);}}
 // 0 weighted DFS, 1 NN, 2 hybrid, 3 backtracking-aware, 4 blocking-inspired, 5 hDFS-inspired, 6 two-target lookahead, 7 bounded horizon
 if(policy==0&&local>=0)return local;
 // NN exact shortcut: every other path starts with an edge at least minw, then positive costs.
 if(policy==1&&local>=0&&a[u][local].w<=minw)return local;
 // Hybrid branch-first rule, scale-invariant: 1.5x cheapest outgoing edge.
 if(policy==2&&local>=0&&2LL*a[u][local].w<=3LL*minw)return local;
 int cap=(policy==1||policy==2)&&local>=0?a[u][local].w:INF;
 if(policy==5&&minw<INF){int threshold=minw;while(true){search(a,u,INF,false,threshold);bool found=false;for(int v=0;v<(int)a.size();v++){COUNT(vertex,1);if(!visited[v]&&d[v]<INF){found=true;break;}}if(found||threshold==INF)break;threshold=threshold>INF/2?INF:threshold*2;}}
 else {search(a,u,cap);}
 int best=-1,bestrec=-1;long long bestscore=LLONG_MAX;vector<int> top; // only bounded policies allocate candidates
 if(policy>=6)top.reserve(5);
 for(int v=0;v<(int)a.size();v++){COUNT(vertex,1);if(visited[v]||d[v]==INF)continue;long long s=d[v];int candidateRec=0;COUNT(score,1);if(policy==0){for(auto e:a[v]){COUNT(edge,1);candidateRec=max(candidateRec,visited[e.to]);}}
 else if(policy==3){int degree=0,rec=0;for(auto e:a[v]){COUNT(edge,1);degree+=!visited[e.to];rec=max(rec,visited[e.to]);}s=16LL*d[v]-(long long)minw*(2*degree+(int)a[v].size()+(rec==clock?2:0));}
 else if(policy==4){int w=a[parent[v]][parentEdge[v]].w; // defer expensive first actions while cheaper opportunities exist, never permanently block
 s=2LL*d[v]+2LL*max(0,w-minw);}
 else if(policy==5){for(auto e:a[v]){COUNT(edge,1);candidateRec=max(candidateRec,visited[e.to]);}}
 if(candidateRec>bestrec||(candidateRec==bestrec&&(s<bestscore||(s==bestscore&&v<best)))){best=v;bestscore=s;bestrec=candidateRec;}
 if(policy>=6){auto it=top.begin();while(it!=top.end()&&make_pair(d[*it],*it)<make_pair(d[v],v)){++it;COUNT(score,1);}top.insert(it,v);if(top.size()>4)top.pop_back();}}
 if(best<0)return -1;
 if(policy<6||top.size()<2)return commit(a,u,best);
 // Bounded lookahead only over the four best currently reachable candidates; no hidden map access.
 vector<int> initialD=d,initialP=parent,initialPE=parentEdge;COUNT(reset,3*d.size());array<array<int,4>,4> mat{};for(auto& row:mat)row.fill(INF);for(int i=0;i<(int)top.size();i++){search(a,top[i],INF,true);for(int j=0;j<(int)top.size();j++){mat[i][j]=d[top[j]];COUNT(score,1);}}
 long long val=LLONG_MAX;int chosen=best;int h=policy==6?2:min(3,(int)top.size());for(int i=0;i<(int)top.size();i++)for(int j=0;j<(int)top.size();j++)if(i!=j&&mat[i][j]<INF){if(h==2){long long s=(long long)initialD[top[i]]+mat[i][j];COUNT(score,1);if(s<val){val=s;chosen=top[i];}}else for(int k=0;k<(int)top.size();k++)if(k!=i&&k!=j&&mat[j][k]<INF){long long s=(long long)initialD[top[i]]+mat[i][j]+mat[j][k];COUNT(score,1);if(s<val){val=s;chosen=top[i];}}}parent.swap(initialP);parentEdge.swap(initialPE);return commit(a,u,chosen);
 }
};
} // namespace m4
