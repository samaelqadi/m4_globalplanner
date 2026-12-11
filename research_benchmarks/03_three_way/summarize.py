import pandas as pd
x=pd.concat([pd.read_csv(f,dtype={'visited_set':str}) for f in ['runs.csv','holdout.csv']],ignore_index=True)
rows=[]
for name,y in [('mapless',x[(x.family<6)&(x.visibility>0)]),('static',x[(x.family<6)&(x.visibility==0)]),('tiny',x[x.family==6])]:
 b=y[y.policy=='H1'].set_index(['family','profile','seed','visibility'])
 for p in ['H1','H15','NN']:
  a=y[y.policy==p].set_index(b.index.names).reindex(b.index);same=a.visited_set==b.visited_set;z=a[a.visited==a.opt_visited];r=dict(suite=name,policy=p,missions=len(a),visited=a.visited.sum(),reachable=a.reachable.sum(),coverage_pct=a.visited.sum()/a.reachable.sum()*100,less_visited=(a.visited<b.visited).sum(),more_visited=(a.visited>b.visited).sum(),same_visited_set=same.sum(),same_trace=(a.movement_trace==b.movement_trace).sum(),same_set_cost_ratio=a.loc[same,'cost'].sum()/b.loc[same,'cost'].sum(),cost=a.cost.sum(),steps=a.steps.sum(),repeated=a.repeated.sum(),decisions=a.decisions.sum(),regret_events=a.regret_events.sum(),max_extra_pct=a.max_regret_ppm.max()/10000,searches=a.searches.sum(),work=a.work.sum(),work_ratio=a.work.sum()/b.work.sum(),edges=a.edges.sum(),queue=a.queue.sum(),trace=a.trace.sum(),scan=a.scan.sum(),legacy_reset=a.legacy_reset.sum(),peak_heap=a.heap.max(),allocations=a.allocations.sum(),exact_max_coverage=len(z) if name=='tiny' else None,exact_optimal=(z.cost==z.opt_cost).sum() if name=='tiny' else None,exact_cost_ratio=z.cost.sum()/z.opt_cost.sum() if name=='tiny' else None);rows.append(r)
pd.DataFrame(rows).to_csv('summary.csv',index=False)
print(pd.DataFrame(rows).to_string(index=False))
