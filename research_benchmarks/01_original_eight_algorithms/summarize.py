#!/usr/bin/env python3
"""Aggregate paired trials; never convert operation counts to CPU cycles."""
import argparse, csv, statistics
from pathlib import Path

NAMES = ['Weighted DFS','Nearest Neighbor','Hybrid Weighted DFS-NN','Backtracking-aware','Blocking-inspired','Hierarchical DFS-inspired','Limited lookahead','Receding horizon']
FIELDS = ['cost','distance','steps','repeat_cost','repeat_steps','reverse_cost','reverse_steps','flight_count','flight_cost','flight_distance','avoidable_flights','avoidable_flight_cost','irrelevant_entry_cost','irrelevant_visited','success','invalid','stall','edge_checks','vertex_checks','queue_ops','scores','resets','relaxations','visit_ops','function_entries','work_proxy','searches','cache_hits','remap_decisions','allocation_count','allocated_bytes']

def read(path):
    with path.open(newline='') as f: return list(csv.DictReader(f))

def summarize(root):
    allrows=[]; allmaps=[]
    for group in ('primary','holdout','static'):
        meta={r['seed']:r for r in read(root/group/'maps.csv')}
        rows=read(root/group/'runs.csv')
        assert len(rows)==8*len(meta)
        keys={(r['seed'],r['policy']) for r in rows}; assert len(keys)==len(rows)
        assert all({r['policy'] for r in rows if r['seed']==seed}==set(map(str,range(8))) for seed in meta)
        for row in rows:
            m=meta[row['seed']]; row.update({k:v for k,v in m.items() if k not in row}); row['scenario']=group
            assert int(row['visited'])<=int(row['reachable'])
        allrows+=rows; allmaps+=list(meta.values())
    out=[]; bykey={(r['scenario'],r['seed'],r['policy']):r for r in allrows}
    best={}
    for r in allrows:
        k=(r['scenario'],r['seed']);
        if r['success']=='1': best[k]=min(best.get(k,10**30),int(r['cost']))
    for p,name in enumerate(NAMES):
        rows=[r for r in allrows if r['policy']==str(p)]; base=[bykey[r['scenario'],r['seed'],'1'] for r in rows]
        z={'policy':p,'algorithm':name,'missions':len(rows)}
        z.update({k:sum(int(r[k]) for r in rows) for k in FIELDS})
        z['coverage_pct']=100*sum(int(r['relevant_visited']) for r in rows)/sum(int(r['reachable_relevant']) for r in rows)
        z['missed_relevant']=sum(int(r['reachable_relevant'])-int(r['relevant_visited']) for r in rows)
        z['unreachable_free']=sum(int(r['unreachable_free']) for r in rows)
        z['weighted_cost_x_NN']=z['cost']/sum(int(r['cost']) for r in base)
        w=sum(int(r['work_proxy']) for r in base)
        z['work_proxy_x_NN']=z['work_proxy']/w if w else ''
        z['paired_median_cost_x_NN']=statistics.median(int(r['cost'])/int(b['cost']) for r,b in zip(rows,base))
        z['paired_median_work_x_NN']=statistics.median(int(r['work_proxy'])/int(b['work_proxy']) for r,b in zip(rows,base)) if w else ''
        z['peak_heap_bytes']=max(int(r['peak_heap_bytes']) for r in rows)
        z['relevant_per_cost']=sum(int(r['relevant_visited']) for r in rows)/z['cost']
        lb=sum(int(r['lower_bound']) for r in rows);z['lower_bound']=lb
        z['gap_to_lower_bound_pct']=100*(z['cost']/lb-1)
        z['paired_best_cost_reference_x']=z['cost']/sum(best[r['scenario'],r['seed']] for r in rows)
        valid_cycles=all(r['cycles'] and b['cycles'] for r,b in zip(rows,base))
        z['total_hardware_cycles']=sum(int(r['cycles']) for r in rows) if valid_cycles else ''
        z['hardware_cycles_x_NN']=z['total_hardware_cycles']/sum(int(b['cycles']) for b in base) if valid_cycles else ''
        z['max_decision_cycles']=max(int(r['max_decision_cycles']) for r in rows) if valid_cycles else ''
        z['mean_init_cycles']=statistics.mean(int(r['init_cycles']) for r in rows) if valid_cycles else ''
        z['mean_teardown_cycles']=statistics.mean(int(r['teardown_cycles']) for r in rows) if valid_cycles else ''
        out.append(z)
    with (root/'summary.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(out[0]));writer.writeheader();writer.writerows(out)
    print(f'{len(allmaps)} paired scenarios, {len(allrows)} missions')
    for r in out: print(r['algorithm'],r['success'],f"cost={r['weighted_cost_x_NN']:.4f}x",f"work proxy={r['work_proxy_x_NN']:.4f}x" if r['work_proxy_x_NN']!='' else 'work proxy=N/A',f"hardware cycles={r['hardware_cycles_x_NN']:.4f}x" if r['hardware_cycles_x_NN']!='' else 'hardware cycles=N/A')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('root',nargs='?',default='results',type=Path);summarize(p.parse_args().root)
