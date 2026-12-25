import json,csv,itertools,statistics as st
from pathlib import Path
D=json.loads(Path('metrics.json').read_text())
groups=['G1','G2','G3','G4']
blocks=sorted(set(v['block'] for v in D))
X={(r['block'],r['group']):r for r in D}
assert len(X)==72 and all(len({X[b,g]['seed'] for g in groups})==1 for b in blocks)
def save(name,data):
    with open(name+'.csv','w') as f:
        w=csv.DictWriter(f,fieldnames=data[0])
        w.writeheader()
        w.writerows(data)
def avg(a):return st.mean(a) if a else None
def val(r,p,k):
    if k=='end_roi':return r['roi'] if r['frame']=='exploration_end' else None
    if k=='throat_pct':
        d=r.get(p,{})
        return 100*d['throat_hits']/d['cycles'] if d.get('cycles') else None
    return r[k] if k in r else r.get(p,{}).get(k)
phases=['explore','return','total']
fields=['m','s','tv_m','dead_pct','stall_s','recoveries','throat_pct']
basic=['passed','first','returned','end_roi','wall']
episodes=[]
for r in D:
    for p in phases:
        episodes.append(dict(run=r['run_id'],group=r['group'],block=r['block'],seed=r['seed'],phase=p,**{k:val(r,p,k) for k in basic+fields},frame=r['frame'],roi=r['roi'],complete=r['returned']))
save('episodes',episodes)
means=[];pairs=[];details=[]
for scene in ['all','B','C']:
    bs=[b for b in blocks if scene=='all' or b.startswith(scene)]
    for p in phases:
        for g in groups:
            subset=[X[b,g] for b in bs]
            done=[r for r in subset if r['passed']]
            m=dict(scene=scene,phase=p,group=g,n=len(subset),success=len(done),first=sum(x['first'] for x in subset))
            for k in ['end_roi','wall']+fields:
                items=[val(r,p,k) for r in (subset if k in ['end_roi','wall'] else done)]
                m[k]=avg([x for x in items if x!=None])
            for k in ['recoveries','stall_s','dead','controller_n','throat_hits','cycles','stuck_cycles','enters','exits']:
                m['observed_'+k]=sum(x.get(p,{}).get(k,0) for x in subset)
            means.append(m)
        for a,b in list(itertools.combinations(groups,2))+[('G1234','interaction')]:
            coef={a:-1,b:1} if b!='interaction' else dict(G1=1,G2=-1,G3=-1,G4=1)
            for k in fields+(basic if p=='total' else []):
                delta=[]
                for block in bs:
                    if k in fields and not all(X[block,g]['passed'] for g in coef): continue
                    values=[val(X[block,g],p,k) for g in coef]
                    if None in values:continue
                    diff=sum(c*v for c,v in zip(coef.values(),values))
                    delta.append(diff)
                    if scene=='all':details.append(dict(block=block,phase=p,contrast=b+'-'+a,metric=k,delta=diff))
                if delta:pairs.append(dict(scene=scene,phase=p,contrast=b+'-'+a,metric=k,n=len(delta),mean=avg(delta),median=st.median(delta),negative=sum(x<0 for x in delta),positive=sum(x>0 for x in delta)))
save('summary',means);save('pairs',pairs);save('block_deltas',details)
for m in means[:12]:print(m['phase'],m['group'],*[round(m[k],4) if m[k]!=None else '-' for k in ['end_roi','wall']+fields+['observed_recoveries','observed_throat_hits','observed_cycles','observed_dead','observed_controller_n']])
for q in pairs:
 if q['scene']=='all' and q['contrast'] in ['G2-G1','G4-G3','interaction-G1234'] and q['metric'] in ['m','s','tv_m']:print(q['phase'],q['contrast'],q['metric'],q['n'],round(q['mean'],4),round(q['median'],4),q['negative'])
# All observed action intervals, including timeout exposure. Not completed-trip estimates.
observed=[]
for phase in phases:
    for metric in ['recoveries','stall_s','dead_pct']:
        for a,b in list(itertools.combinations(groups,2))+[('G1234','interaction')]:
            coef={a:-1,b:1} if b!='interaction' else dict(G1=1,G2=-1,G3=-1,G4=1)
            values=[]
            for block in blocks:
                obs=[val(X[block,g],phase,metric) for g in coef]
                if None not in obs:values.append(sum(v*c for v,c in zip(obs,coef.values())))
            observed.append(dict(phase=phase,metric=metric,contrast=b+'-'+a,n=len(values),mean=avg(values),median=st.median(values)))
save('observed_pairs',observed)
