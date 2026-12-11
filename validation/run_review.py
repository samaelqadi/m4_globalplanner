"""Run targeted tests and identical graph-access/heap measurements. No map simulations."""
import csv
import hashlib
import io
import os
from pathlib import Path
import subprocess
import sys
import zipfile

here = Path(__file__).resolve().parent
root = here.parent
build = Path(sys.argv[1] if len(sys.argv)>1 else 'work/review-build').resolve()
results = Path(sys.argv[2] if len(sys.argv)>2 else here/'results').resolve()
build.mkdir(parents=True, exist_ok=True)
results.mkdir(parents=True, exist_ok=True)
old_archive = here/'reference/M4_Global_Planner_V1.zip'
assert hashlib.sha256(old_archive.read_bytes()).hexdigest()=='44022fbb44ad6ba9177751260302abb36c302c05d0d5f66e601d95709515fdaf'
with zipfile.ZipFile(old_archive) as old:
    previous=old.read('m4_global_planner.hpp').decode()
    counted=list(csv.DictReader(io.StringIO(old.read('validation/results/counted.csv').decode())))
    refs=list(csv.DictReader(io.StringIO(old.read('validation/results/archived_reference.csv').decode())))
    with zipfile.ZipFile(io.BytesIO(old.read('validation/fixtures/M4_Global_Planner_Benchmark.zip'))) as b:
        original=b.read('M4_Global_Planner/include/planner.hpp').decode()
        source=b.read('M4_Global_Planner/src/main.cpp').decode()
hybrid=[r for r in refs if r['policy']=='2']
rows=[r for r in counted if r['sensor']=='original' and r['suite']!='random']
assert len(hybrid)==len(rows)==84
peak=max(rows,key=lambda r:int(r['peak_heap']))
assert [sum(int(r[k]) for r in rows) for k in ('publications','validation_edges','snapshot_nodes')]==[108295,323998778,106682031]
assert int(peak['peak_heap'])==571864 and int(peak['peak_history_bytes'])==393216
assert max(int(r['peak_heap_bytes']) for r in hybrid)==90092
assert sum(int(r['work_proxy']) for r in hybrid)==325915350
assert sum(int(r[k]) for r in rows for k in 'validation_edges local_edges search_edges path_edges snapshot_nodes vertex_checks queue_ops scores resets relaxations visit_updates function_entries'.split())==631134374
compiler=os.environ.get('CXX','g++')
flags=['-std=c++17','-Wall','-Wextra','-Wpedantic','-Werror','-I'+str(build)]
def compile_run(name,src,extra,sanitize=False,stdin=None):
    exe=build/name
    switches=['-O1','-g','-fno-omit-frame-pointer','-fno-sanitize-recover=all','-fsanitize=address,undefined','-no-pie'] if sanitize else ['-O2']
    subprocess.run([compiler,*flags,*switches,*extra,str(src),'-o',str(exe)],check=True)
    return subprocess.check_output([str(exe)],text=True,input=stdin,env={**os.environ,'ASAN_OPTIONS':'detect_leaks=1','UBSAN_OPTIONS':'halt_on_error=1'})
new=(root/'m4_global_planner.hpp').read_text()
(build/'boundary.hpp').write_text(new.replace('private:', 'private:\n    friend struct BoundaryProbe;',1))
# Match the threshold for differential checks only; the archived measurement
# reference below is intentionally unmodified.
old_gate = '2LL * row[local].w <= 3LL * min_w'
assert previous.count(old_gate) == 1
(build/'released.hpp').write_text(previous.replace(old_gate, 'row[local].w == min_w').replace('namespace m4 {','namespace prior {').replace(
    'struct Edge { int to, w, mode, len; };','using Edge = ::m4::Edge;'))
for name,src,extra in [('differential','differential.cpp',[]),('contracts','test.cpp',['-DBOUNDARY']),('review','review.cpp',[])]:
    t=compile_run(name,here/src,['-Wshadow','-Wconversion',*extra],True)
    (results/(name+'.txt')).write_text(t)
    print(t,end='')
(build/'heap.hpp').write_text(source[source.index('namespace alloc_profile {'):source.index('#else\n#define TRACK_START')])
hist=compile_run('history',here/'history.cpp',[],stdin=' '.join(r['steps'] for r in rows))
(results/'history.csv').write_text(hist)
out=['generation,fixture,moves,cost,route_hash,install_rows,install_slots,decision_rows,decision_slots,peak_heap,live_heap,allocations,visit_flags_read\n']
for gen,header in enumerate([original,previous,new,new]):
    alias='using Adj=vector<vector<Edge>>;' if gen==0 else 'using Adj = std::vector<std::vector<Edge>>;'
    assert header.count(alias)==1
    header=header.replace(alias,'using Adj = MeasuredVector<MeasuredVector<Edge,false>,true>;')
    (build/'measured.hpp').write_text(header.replace('std::count(', 'measured_count('))
    out.append(compile_run('measure'+str(gen),here/'measure.cpp',['-DNO_WORK','-DGENERATION='+str(gen)]))
data=''.join(out)
table=list(csv.DictReader(io.StringIO(data)))
def line(gen,fixture):
    return next(r for r in table if r['generation']==str(gen) and r['fixture']==fixture)
for fixture in ['publications','64_way_choice','chain','fifo_frontier']:
    for k in ['moves','cost','route_hash']:
        assert len({line(gen,fixture)[k] for gen in range(4)})==1
assert line(1,'publications')['install_slots']==line(2,'publications')['install_slots']=='32768'
assert line(3,'publications')['install_slots']==line(3,'publications')['install_rows']=='0'
assert int(line(2,'fifo_frontier')['decision_slots'])<int(line(1,'fifo_frontier')['decision_slots'])
assert int(line(2,'all_failed')['live_heap'])<int(line(1,'all_failed')['live_heap'])
assert int(line(2,'64_way_choice')['decision_slots'])<int(line(1,'64_way_choice')['decision_slots'])
assert [int(line(i,'shrink_one')['visit_flags_read']) for i in (1,2,3)]==[16383,1,1]
assert int(line(2,'after_namespace_shrink')['live_heap'])<int(line(1,'after_namespace_shrink')['live_heap'])
assert [line(i,'terminal_fork')['moves'] for i in range(4)]==['1','1','2','2']
(results/'paired.csv').write_text(data)
print('Archived counts, paired paths, heap and graph-access checks passed.')
