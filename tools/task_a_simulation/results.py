from check import ROOT,cases,name
import json
from collections import Counter
expected={name(c) for c in cases}
checked={}
fail={}
hist=Counter()
for k in expected:
    path=ROOT/(k+'.json')
    if not path.exists():continue
    d=json.loads(path.read_text());reports=d['reports']
    checks={
        'checkpoint': bool(d['cp']),
        'goal':d['end']=='finished' and d['gate'] and d['events'][-1][2:] == ['WP0739','FINISHED'],
        'three_executed_attempts': len(d['attempts'])==3*len(reports),
    }
    known=set()
    for idx,r in enumerate(reports):
        edge=frozenset(r['edge'].split('/'))
        known.add(edge)
        planned=[frozenset(pair) for pair in zip(r['route'],r['route'][1:])]
        checks[f'update{idx}']=(r['success'] and edge in [frozenset(x.split('-')) for x in k.split('+')]
           and len(known)==idx+1 and known.isdisjoint(planned) and r['reason']=='road_blocked_task_a_three_failures'
           and len(d['attempts'])>idx*3+2 and d['attempts'][idx*3+2] < r['t'])
    if not all(checks.values()):fail[k]=[x for x in checks if not checks[x]]
    hist[len(reports)]+=1
    checked[k]=checks
print('completed',len(checked),'of',len(expected),'fail',fail,'reroutes',sorted(hist.items()))
if len(expected)==len(checked):
    (ROOT/'results-summary.json').write_text(json.dumps(dict(configurations=2**13,feasible=len(expected),failures=fail,updates=hist),indent=2))

if len(expected) != len(checked) or fail:
    raise SystemExit(1)
