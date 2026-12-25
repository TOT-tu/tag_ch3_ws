"""Post-run recomputation. Censored endpoints never imputed."""
from finish import *
from joint import analyze,rows,spans,maxima,motion,channels,start_transform
import numpy as np,json,csv
from collections import Counter
dest=base/'derived'
dest.mkdir(exist_ok=True)
def metrics(folder,r):
    e=folder/'episode'
    d=e/'nav_diagnostic'
    m=e/'metrics'
    tf=rows(e/'tf.jsonl')
    ts=np.array([v['tf_ns'] for v in tf])/1e9
    sim=np.array([v['sim_ns'] for v in tf])/1e9
    xy=np.array([v['odom_base'][:2] for v in tf])
    cmd=[json.loads(x) for x in (e/'command_source.log').read_text().splitlines() if x.startswith('{')]
    events=rows(m/'episode_boundary_events.jsonl')
    status=rows(d/'navigate_status.jsonl')
    parts=spans(status)
    rec=maxima(rows(d/'navigate_feedback.jsonl'))
    a=events[0]['sim_time_ns']/1e9
    b=events[1]['sim_time_ns']/1e9 if len(events)>1 else float('inf')
    if r['returned']:
        info,align=analyze(folder)
    else:
        align=start_transform(read(e/'world_start_pose.json'),read(m/'full_map_artifacts/numeric_tf_samples.json'))[2]
        align.update(mode='SLAM_TF_ESTIMATE',execution=parts,recovery_max=rec,anchors=[dict(event=v.get('event',v.get('event_type')),uid=v.get('goal_uuid'),tf=tf[int(np.argmin(abs(ts-v.get('sim_time_ns',v.get('latest_clock_ns'))/1e9)))]) for v in events+status])
        info=dict(gid=channels(rows(e/'commands.jsonl'),cmd),tf_hz=(len(tf)-1)/(sim[-1]-sim[0]),stamp_reverse=int(sum(np.diff(ts)<0)),tf_max_gap=max(np.diff(sim)),stamp_gap=max(np.diff(ts)),cancels=list(read(e/'actions.json').values()).count(5))
        info['events']=[]
        for name,l,h in [('explore',a,b),('return',b,float('inf')),('total',a,float('inf'))]:
            if l==float('inf'):continue
            v=motion([(u,max(x,l),min(y,h)) for u,x,y in parts if x<h and y>l],cmd,ts,xy)
            v.update(m=None,s=None,tv_m=None,cycles=0,throat_hits=0,active_cycles=0)
            if h==b and np.isfinite(b):
                links=read(m/'episode_interval_metrics.json')['associations']
                dist=links[1]['associated_distance_m']-links[0]['associated_distance_m']
                v.update(m=dist,s=b-a,tv_m=v['tv']/dist)
            if (e/'throat.csv').exists():
                th=np.loadtxt(e/'throat.csv',delimiter=',')
                th=th[(th[:,0]>=l)&(th[:,0]<h)]
                v.update(cycles=len(th),throat_hits=int(sum((th[:,5]>0)&(th[:,5]<.85))))
            info[name]=v
    info['missing_feedback']=sorted(set(read(e/'actions.json'))-set(rec))
    info['missing_execution']=sorted(set(read(e/'actions.json'))-{u for u,x,y in parts})
    for phase in ['total','explore','return']:
        if phase not in info:continue
        info[phase]['recoveries']=sum(value for uid,value in rec.items() if phase=='total' or any(u==uid and (x<b)==(phase=='explore') for u,x,y in parts))
    if (e/'cycles.csv').exists():
        t=np.loadtxt(e/'cycles.csv',delimiter=',')
        require(not (e/'recovery_events.csv').exists() and not (e/'progress.csv').exists(),'CHECK_EVENTS')
        for ph in ['total','explore','return']:
            if ph in info:
                info[ph]['stuck_cycles']=info[ph].pop('active_cycles')
                info[ph]['enters']=info[ph]['exits']=0
        epochs=[]
        for uid,x,y in parts:
            s=t[(t[:,0]>x+.06)&(t[:,0]<y-.06)]
            epochs.append([int(s[0,6]),int(s[-1,6])] if len(s) else None)
        pairs=list(zip(epochs,epochs[1:]))
        info.update(switches=len(pairs),isolated=sum(bool(x and y and y[0]>x[1]) for x,y in pairs),progress_cycles=len(t))
        align['epochs']=epochs
    sub=dest/folder.name
    sub.mkdir(exist_ok=True)
    (sub/'alignment.json').write_text(json.dumps(align,allow_nan=False))
    return info

if __name__=='__main__':
    data=[]
    for p in sorted(RUNS.glob('*/receipt.json')):
        r=read(p)
        if r['state']!='RECORDED':continue
        m=metrics(p.parent,r)
        data.append(dict(**r['request'],**m,roi=r['roi'],registered=r['registration']['status'],passed=int(r['endpoint']=='PASS'),wall=r['wall_s'],returned=int(r['returned']),first=int(r['first_return']),reason=r['reason'],frame=r['frame'],actions=r['actions'],warnings=[x['code'] for x in r['warning'] if 'code' in x]))
    require(len(data)==72,'COUNT')
    Path('metrics.json').write_text(json.dumps(data,indent=2,allow_nan=False))
