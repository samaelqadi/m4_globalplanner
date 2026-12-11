import pandas as pd
files=['primary.csv','holdout.csv','reciprocal_primary.csv','reciprocal_holdout.csv']
x=pd.concat([pd.read_csv(f).assign(batch='holdout' if 'holdout' in f else 'primary') for f in files],ignore_index=True)
x['route_work']=x[['local_scans','search_scans','queue_pops','relaxations','trace_steps']].sum(axis=1)
x['max_coverage_achieved']=x.visited==x.max_coverage
x['reachable_coverage_achieved']=x.visited==x.full_reachable
keys=['reversible','visibility','policy']
metrics=['visited','full_reachable','max_coverage','supplied_nodes','moves','repeats','cost','checks','suboptimal','invalid','searches','traps','route_work','validation_scans','validation_nodes','flight_moves','max_coverage_achieved','reachable_coverage_achieved']
s=x.groupby(keys)[metrics].sum();s['missions']=x.groupby(keys).size();s['worst_extra']=x.groupby(keys).worst_extra.max();s['coverage_of_max']=s.visited/s.max_coverage;s.to_csv('summary.csv')
rows=[]
for (r,v),g in x.groupby(['reversible','visibility']):
 p=g.pivot(index=['seed','profile'],columns='policy',values=['visited','cost','route_work','visited_ids']);
 for pol in (1,2):
  eq=p.visited_ids[0]==p.visited_ids[pol]
  rows.append(dict(reversible=r,visibility=v,alternative=pol,paired=len(p),hybrid_1_more=int((p.visited[0]>p.visited[pol]).sum()),hybrid_1_fewer=int((p.visited[0]<p.visited[pol]).sum()),same_visited_set=int(eq.sum()),alternative_cost_ratio_same_set=p.cost[pol][eq].sum()/p.cost[0][eq].sum(),alternative_work_ratio=p.route_work[pol].sum()/p.route_work[0].sum()))
pd.DataFrame(rows).to_csv('paired.csv',index=False)
print(s.to_string());print(pd.DataFrame(rows).to_string(index=False))
