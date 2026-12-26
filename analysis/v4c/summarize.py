"""Offline only, summarize V4C archive after production re-audit."""
import csv,json,statistics as st
from pathlib import Path
from collections import Counter
a=Path(__file__).resolve().parent
b=a.parents[1]/'runs/v4c'
root=b/'archive'
def read(p):return json.loads(p.read_text())
def lines(p):return list(csv.reader(p.open())) if p.exists() else []
def save(name,data):
    with (a/name).open('w') as f:
        w=csv.DictWriter(f,fieldnames=data[0],lineterminator='\n')
        w.writeheader()
        w.writerows(data)
def plugins(d):
    events=lines(d/'recovery_events.csv')
    exits=[r for r in events if r[1]=='EXIT']
    throat=lines(d/'throat.csv')
    return dict(entries=sum(r[1]=='ENTER' for r in events),cycles=len(lines(d/'progress.csv')),
        exits=dict(Counter(r[2] for r in exits)),active_s=sum(float(r[4]) for r in exits),
        narrow=sum(float(r[5])>0 for r in throat),sections=len(throat))
data=[]
fields='sim_s nav_wall_s session_wall_s distance_m deadband_ratio stalled_windows recoveries angular_total_variation angular_reversals min_clearance_bound_m position_error_m yaw_error_rad tf_hz tf_max_gap_s'.split()
for p in sorted((root/'review').glob('*.json')):
    x=read(p);m=x['metrics'];r=x['request'];d=root/Path(x['folder']).parts[0]/Path(*Path(x['folder']).parts[2:])
    g=m['gid']
    assert g['coverage']==g['attribution']==1 and not read(d/'cleanup.json')['failed']
    gate=d/'observer_match.json'
    if gate.exists():
        z=read(gate)
        start,=[json.loads(l)['t'] for l in (d/'timeline.jsonl').read_text().splitlines() if json.loads(l)['kind']=='START_ATTEMPT']
        assert z['passed'] and z['stable_s']>=.8 and z['monotonic_ns']<start
    data.append(dict(method=x['folder'][:2],task=r['task'],repeat=r['repeat'],seed=r['seed'],scene=r['scene'],
        state=m['state'],warning=m.get('warning',''),gid=g['matched'],gate=gate.exists(),
        **{k:m[k] for k in fields},**plugins(d)))
assert len(data)==35 and sum(x['gate'] for x in data)==25
save('episodes.csv',data)
hold=next(root.glob('M3/*FORMAL*S6_R1/drive/*'))
print('excluded',plugins(hold))
groups={s:[s] for s in ['S1','S2','S3','S4','S5','S6']}
groups.update(all=list(groups),paired=list(groups),left=['S1','S3','S5'],right=['S2','S4'],mirror=['S1','S2'],corridor=['S1','S2','S3'],bookstore=['S4','S5','S6'])
out=[]
for name,ss in groups.items():
    for method in ('M0','M3'):
        t=[x for x in data if x['task'] in ss and x['method']==method and not(name=='paired' and x['task']=='S6' and x['repeat']==1)]
        def total(k):return sum(x[k] for x in t)
        exits=sum((Counter(x['exits']) for x in t),Counter())
        row=dict(group=name,method=method,n=len(t),wins=sum(x['state']=='SUCCEEDED' for x in t),
            **{k:round(st.mean(x[k] for x in t),5) for k in fields},recoveries_total=total('recoveries'),
            windows_total=total('stalled_windows'),gid=total('gid'),min_bound=min(x['min_clearance_bound_m'] for x in t),
            triggered=sum(bool(x['entries']) for x in t),entries=total('entries'),cycles=total('cycles'),
            mean_hold_s=round(total('active_s')/sum(exits.values()),4) if exits else None,
            exits=dict(exits),narrow=total('narrow'),sections=total('sections'))
        out.append(row)
        print(name,method,*[row[k] for k in 'wins sim_s nav_wall_s distance_m deadband_ratio windows_total recoveries_total min_bound entries cycles exits narrow gid'.split()])
save('groups.csv',out)
(a/'summary.json').write_text(json.dumps(dict(groups=out,archive=read(b/'batch_status.json')['archive'],excluded=plugins(hold)),indent=2,allow_nan=False)+'\n')
