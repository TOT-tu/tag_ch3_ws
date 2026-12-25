import csv,json,math,statistics as st
from pathlib import Path
out=Path(__file__).resolve().parent
runs=out.parents[1]/'runs'
def read(p):return json.loads(p.read_text())
def save(name,data):
    with (out/name).open('w') as f:
        w=csv.DictWriter(f,fieldnames=data[0],lineterminator=chr(10))
        w.writeheader()
        w.writerows(data)
data=[]
keys='sim_s nav_wall_s distance_m deadband_ratio stalled_windows recoveries angular_reversals angular_total_variation min_clearance_bound_m tf_hz tf_max_gap_s'.split()
for i in range(4):
    if not i:
        folders=sorted(p.parent for p in (runs/'baseline_v2b_formal/drive').glob('*/metrics.json'))
    else:
        b=runs/'v4a_ablation'/f'm{i}'
        s=read(b/'continuation/batch_status.json')
        print(i,[(r['phase'],r['retry']) for r in s['recoveries']])
        folders=[b/r['path'] for r in s['completed'] if r['phase']=='drive']
    assert len(folders)==18-(i==1)
    for p in folders:
        m=read(p/'metrics.json')
        r=read(p/'request.json')
        k=r['task']
        a=None
        if k in ('T2','T3'):
            tf=[json.loads(x) for x in (p/'tf.jsonl').read_text().splitlines()]
            samples=[abs(math.degrees(math.remainder(t['map_base'][2]-(1 if k=='T2' else -1)*math.pi/2,2*math.pi))) for t in tf if 1.94<=t['map_base'][1]<=2.06]
            assert len(samples)==m['door_samples']
            if samples:a=st.mean(samples)
        g=m['gid']
        throat=p/'throat.csv'; events=p/'recovery_events.csv'
        hits=sum(float(x[5])>0 for x in csv.reader(throat.read_text().splitlines())) if throat.exists() else 0
        entries=events.read_text().count('ENTER') if events.exists() else 0
        data.append(dict(group=f"M{i}",space_hits=hits,recovery_entries=entries,task=k,seed=r['seed'],attempt=p.parent.parent.name if i else p.name,success=int(m['success']),
            **{n:m[n] for n in keys},door_cm=100*m['door_mean_abs_offset_m'] if a is not None else None,angle_deg=a,
            gid_coverage=g['coverage'],gid_attribution=g['attribution'],commands=g['matched']))
save('episodes.csv',data)
table=[]
for task in ['All','Common17']+list('T123456'[1:]):
    for i in range(4):
        rows=[r for r in data if r['group']==f'M{i}' and (task=='All' or task=='Common17' and r['seed']!=730063 or r['task']=='T'+task)]
        def mean(k):
            v=[r[k] for r in rows if r[k]!=None]
            return round(st.mean(v),6) if v else None
        line=dict(task=task,group=i,n=len(rows),success=sum(r['success'] for r in rows),**{k:mean(k) for k in keys+['door_cm','angle_deg']},
                  max_gap=max(r['tf_max_gap_s'] for r in rows),min_gid=min(min(r['gid_coverage'],r['gid_attribution']) for r in rows),matched=sum(r['commands'] for r in rows))
        table.append(line)
save('summary.csv',table)
