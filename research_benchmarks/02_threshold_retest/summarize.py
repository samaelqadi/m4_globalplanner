import csv
from collections import defaultdict
from pathlib import Path
files=['runs.csv','holdout.csv'];rows=[]
for file in files:
 with open(file) as fp:
  for r in csv.DictReader(fp):
   r={k:(v if k in ['threshold','visited_set'] else int(v)) for k,v in r.items()};r['batch']=file;rows.append(r)
keys=['batch','family','profile','seed','visibility'];key=lambda r:tuple(r[k] for k in keys)
base={key(r):r for r in rows if r['threshold']=='1'}
assert len(base)==2520 and len(rows)==35280
order=['search_only','1','1.01','1.05','1.1','1.15','1.2','1.25','1.5','1.8','2','3','5','inf']
def aggregate(rs):
 d=defaultdict(list)
 for r in rs:d[r['threshold']].append(r)
 out=[]
 for t in order:
  a=d[t];b=[base[key(r)] for r in a];same=[(r,z) for r,z in zip(a,b) if r['visited_set']==z['visited_set']]; sm=lambda col:sum(r[col] for r in a);sb=lambda col:sum(r[col] for r in b)
  ss=[(r,z) for r,z in same if r['visibility']!=2];cost=lambda pairs:sum(r['cost'] for r,z in pairs)/sum(z['cost'] for r,z in pairs) if pairs else None
  out.append(dict(threshold=t,missions=len(a),visited=sm('visited'),initial_reachable=sm('reachable'),less_visited_missions=sum(r['visited']<z['visited'] for r,z in zip(a,b)),more_visited_missions=sum(r['visited']>z['visited'] for r,z in zip(a,b)),same_visited_set_missions=len(same),same_set_cost_ratio=cost(same),static_same_set_cost_ratio=cost(ss),decision_count=sm('decisions'),suboptimal_route_count=sm('regret_events'),suboptimal_route_pct=100*sm('regret_events')/sm('decisions'),safeguard_regret_count=sm('safeguard_regret'),max_route_excess_pct=max(r['max_regret_ppm'] for r in a)/10000,aggregate_route_excess_pct=100*sm('regret')/sm('oracle_total'),direct_count=sm('direct'),search_calls=sm('searches'),search_share_pct=100*sm('searches')/(sm('direct')+sm('searches')),work=sm('work'),work_ratio=sm('work')/sb('work'),known_loss_events=sm('known_loss_events'),known_lost_nodes_event_sum=sm('known_lost_nodes')))
 return out
def save(name,data):
 with open(name,'w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(data[0]));w.writeheader();w.writerows(data)
a=aggregate(rows);save('summary.csv',a);save('by_visibility.csv',[dict(visibility=v,**x) for v in range(3) for x in aggregate([r for r in rows if r['visibility']==v])]);save('mapless_summary.csv',aggregate([r for r in rows if r['visibility']!=0]));save('by_profile.csv',[dict(profile=p,**x) for p in range(7) for x in aggregate([r for r in rows if r['profile']==p])]);save('by_batch.csv',[dict(batch=b,**x) for b in files for x in aggregate([r for r in rows if r['batch']==b])]);print('total fresh decisions',sum(r['decisions'] for r in rows));print('total movements',sum(r['steps'] for r in rows));print('range n',min(r['n'] for r in rows),max(r['n'] for r in rows));
for name in ['summary.csv','mapless_summary.csv']:
 print(name)
 with open(name) as f:
  for r in csv.DictReader(f):print(r['threshold'],r['visited'],r['less_visited_missions'],r['more_visited_missions'],r['same_visited_set_missions'],r['static_same_set_cost_ratio'],r['decision_count'],r['suboptimal_route_count'],r['max_route_excess_pct'],r['search_share_pct'],r['work_ratio'])
