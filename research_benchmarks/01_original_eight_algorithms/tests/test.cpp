#define main benchmark_main
#include "../src/main.cpp"
#undef main

// Independent finite-state optimal open walk for small static graphs; no fixed end.
long long exact_open_oracle(const Adj& a,int start){
 int n=a.size(),full=(1<<n)-1; vector<long long>d((1<<n)*n,LLONG_MAX/4);deque<int> q;vector<char> inq(d.size());int st=(1<<start)*n+start;d[st]=0;q.push_back(st);inq[st]=1;
 while(!q.empty()){int s=q.front();q.pop_front();inq[s]=0;int mask=s/n,u=s%n;for(auto e:a[u]){int v=(mask|(1<<e.to))*n+e.to;if(d[s]+e.w<d[v]){d[v]=d[s]+e.w;if(!inq[v]){q.push_back(v);inq[v]=1;}}}}
 return *min_element(d.begin()+full*n,d.end());
}
void test_small(){
 mt19937 rng(1971);int count=0;ofstream oracle("results/tiny_oracle.csv");oracle<<"fixture,policy,nodes,exact_optimum,online_cost,gap_pct\n";Cycles counter;
 for(int k=0;k<120;k++){int n=2+rng()%7;Adj a(n);for(int u=0;u<n;u++){a[u].push_back({(u+1)%n,1+(int)(rng()%30),0,1});a[u].push_back({(u+n-1)%n,1+(int)(rng()%30),0,1});for(int v=0;v<n;v++)if(v!=u&&rng()%5==0)a[u].push_back({v,1+(int)(rng()%30),0,1});}
  vector<vector<int>> d(n,vector<int>(n,INF));for(int u=0;u<n;u++){d[u][u]=0;for(auto e:a[u])d[u][e.to]=min(d[u][e.to],e.w);}for(int l=0;l<n;l++)for(int u=0;u<n;u++)for(int v=0;v<n;v++)d[u][v]=min(d[u][v],d[u][l]+d[l][v]);
  for(int u=0;u<n;u++){Planner p(1);p.visited.assign(n,1);p.search(a,u,INF,true);assert(p.d==d[u]);}
  long long opt=exact_open_oracle(a,0);assert(opt<LLONG_MAX/4);
  for(int p=0;p<8;p++){Planner planner(p);int u=0,steps=0;long long cost=0;while(steps<2000){int i=planner.choose(a,u);if(i<0)break;assert(i<(int)a[u].size());auto e=a[u][i];u=e.to;cost+=e.w;steps++;}assert(steps<2000);assert(planner.clock==n);assert(cost>=opt);count++;
   Map m{};m.a=a;m.start=0;m.relevant.assign(n,1);m.cell.assign(n,'.');auto result=run(m,p,counter,false);assert(result.seen==n&&!result.stall&&!result.invalid);assert(result.cost>=opt);oracle<<k<<','<<p<<','<<n<<','<<opt<<','<<result.cost<<','<<(100.0*(result.cost-opt)/opt)<<'\n';}
 }
 cout<<"120 randomized directed graphs: all-source distances verified vs Floyd-Warshall; "<<count<<" complete open-walk policy tests plus 960 gradually revealed tiny-graph runs against exact finite-state oracle\n";
}
void test_remap(){
 for(int p=0;p<8;p++){Planner planner(p);Adj a(4);a[0]={{1,2,0,1}};a[1]={{0,2,0,1},{2,2,0,1}};a[2]={{1,2,0,1}};int x=planner.choose(a,0,0);assert(x==0);x=planner.choose(a,1,0);assert(x==1);x=planner.choose(a,2,0);assert(x==-1); // isolated node 3 cannot be reached
  a[2].push_back({3,5,2,2});x=planner.choose(a,2,1);assert(x==1);assert(planner.choose(a,3,1)==-1);assert(planner.clock==4);
  // A new graph with a smaller visible set must not index stale route data.
  a.resize(3);a[2].resize(1);assert(planner.choose(a,2,2)==-1);
 }
 // Cached path invalidation on new graph: next edge must be from replacement graph.
 Planner p(2);Adj a(4);a[0]={{1,2,0,1}};a[1]={{0,2,0,1},{2,2,0,1}};a[2]={{1,2,0,1},{3,2,0,1}};a[3]={{2,2,0,1}};
 p.visited={1,2,3,0};p.clock=3;int x=p.choose(a,0,0);assert(x==0);a[1]={{0,2,0,1},{3,3,0,1}};x=p.choose(a,1,1);assert(x==1&&a[1][x].to==3);
 cout<<"8 policies: disconnected target, reopening, smaller replacement graph, no fixed end; cached route invalidation passed\n";
}
// Independent bounded Bellman-Ford: after k passes, d contains minimum cost with <= k edges.
int bounded_crawl(const Adj&a,int start,int target,int bound){vector<int>d(a.size(),INF),next;d[start]=0;for(int k=0;k<=bound/8;k++){next=d;for(int u=0;u<(int)a.size();u++)if(d[u]<=bound)for(auto e:a[u])if(!e.mode&&d[u]+e.w<=bound)next[e.to]=min(next[e.to],d[u]+e.w);if(next==d)break;d.swap(next);}return d[target];}
void test_maps(){int edges=0,flights=0;for(int k=0;k<40;k++){Map m=generate(921591u+104729u*k,k%4);for(int u=0;u<(int)m.a.size();u++)for(auto e:m.a[u]){edges++;assert(m.cell[u]=='.'&&m.cell[e.to]=='.'&&e.w>0);int du=abs(e.to-u);if(e.mode==0){assert(du==1||du==m.W);assert(e.len==1);}else{flights++;if(e.mode==4){assert(du==m.W*m.H);assert(e.len==3);}else{assert(du==2||du==2*m.W);char mid=m.cell[(u+e.to)/2];assert((e.mode==1&&mid=='O')||(e.mode==2&&mid=='G')||(e.mode==3&&mid=='S'));if(e.mode==1)assert(bounded_crawl(m.a,u,e.to,e.w)>e.w);}}}
  World w(m);assert(w.graph.size()<m.a.size());assert(w.graph.size()<=16);for(auto&row:w.graph)for(auto e:row)assert(e.to<(int)w.graph.size());
 }
 cout<<"40 independent floorplans: "<<edges<<" feasible directed edges, "<<flights<<" flight edges, obstacle bypass cost checked with independent bounded Bellman-Ford\n";
}
int main(){test_small();test_remap();test_maps();cout<<"ALL TESTS PASSED\n";}
