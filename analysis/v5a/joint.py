import csv,json,math,sys
from pathlib import Path
from collections import Counter
import numpy as np
W=Path(__file__).resolve().parents[2]
B=W/'runs/v5_joint/frozen'
sys.path.insert(0,str(B/'src/scripts/eval49'))
import batch
from contracts import read,require
from audit import rows
from pilot_roi import start_transform
sys.path.insert(0,str(W/'src/tag_ch3_benchmark/scripts'))
from metrics import channels

def spans(events):
    current=None
    result=[]
    for v in events:
        t=v['latest_clock_ns']/1e9
        uid=v['goal_uuid']
        run=v['event_type']=='EXECUTING'
        if current and (uid!=current[0] if run else uid==current[0]):
            result.append((*current,t))
            current=None
        if run and not current:
            current=(uid,t)
    require(not current and all(a<=b for _,a,b in result),'OPEN_ACTION')
    return result

def maxima(feedback):
    out={}
    for v in feedback:
        key=v['goal_uuid']
        out[key]=max(out.get(key,0),v['payload']['number_of_recoveries'])
    return out

def stalls(times,xy):
    end=np.searchsorted(times,times+20)
    total=0
    last=-1
    for i,j in enumerate(end):
        if j==len(times): break
        if times[j]-times[i]<20.2 and np.linalg.norm(xy[j]-xy[i])<.2:
            total+=times[j]-max(last,times[i])
            last=times[j]
    return total

def motion(parts,cmd,ts,xy):
    tv=dead=n=seconds=0
    for uid,a,b in parts:
        c=[v for v in cmd if a<=v['sim_ns']/1e9<b and v['source']=='controller_server']
        tv+=sum(abs(x['wz']-y['wz']) for x,y in zip(c,c[1:]))
        n+=len(c)
        dead+=sum(abs(v['vx'])<.03 and abs(v['wz'])<.08 and (v['vx']!=0 or v['wz']!=0) for v in c)
        keep=(ts>=a)&(ts<b)
        seconds+=stalls(ts[keep],xy[keep])
    return dict(controller_n=n,dead=dead,dead_pct=100*dead/n if n else None,tv=tv,stall_s=seconds)

def analyze(folder):
    e=folder/'episode'
    d=e/'nav_diagnostic'
    m=e/'metrics'
    intervals=read(m/'episode_interval_metrics.json')
    events=rows(m/'episode_boundary_events.jsonl')
    a,b,c=[v['sim_time_ns']/1e9 for v in events]
    nav=rows(d/'navigate_status.jsonl')
    parts=spans(nav)
    rec=maxima(rows(d/'navigate_feedback.jsonl'))
    actions=read(e/'actions.json')
    tf=rows(e/'tf.jsonl')
    times=np.array([v['sim_ns'] for v in tf])/1e9
    raw=np.array([v['tf_ns'] for v in tf])/1e9
    xy=np.array([v['odom_base'][:2] for v in tf])
    require(times[0]<=a and times[-1]>=c and min(np.diff(times))>=0 and max(np.diff(times))<3,'TF')
    align=start_transform(read(e/'world_start_pose.json'),read(m/'full_map_artifacts/numeric_tf_samples.json'))[2]
    anchors=[]
    for v in events+nav:
        t=v.get('sim_time_ns',v.get('latest_clock_ns'))/1e9
        i=int(np.argmin(abs(raw-t)))
        anchors.append(dict(t=t,event=v.get('event',v.get('event_type')),uid=v.get('goal_uuid'),tf=tf[i]))
    cmd=[json.loads(s) for s in (e/'command_source.log').read_text().splitlines() if s.startswith('{')]
    gid=channels(rows(e/'commands.jsonl'),cmd)
    def trace(name):
        p=e/(name+'.csv')
        return list(csv.reader(p.read_text().splitlines())) if p.exists() else []
    throat,cycles,ev=map(trace,['throat','cycles','recovery_events'])
    m3=read(e/'request.json')['controller']=='M3'
    require(bool(throat)==bool(cycles)==m3,'PLUGIN_TRACE')
    out=dict(gid=gid,tf_hz=(len(tf)-1)/(times[-1]-times[0]),tf_max_gap=max(np.diff(times)),
             stamp_gap=max(np.diff(raw)),stamp_reverse=int(sum(np.diff(raw)<0)),
             missing_feedback=sorted(set(actions)-set(rec)),missing_execution=sorted(set(actions)-{v[0] for v in parts}),
             cancels=list(actions.values()).count(5),events=[x for x in ev if x[1]!='HOLD'])
    issues=[]
    active=None
    for row in ev:
        t=float(row[0])
        matches=[(u,t-l) for u,l,h in parts if l<=t<h]
        if row[1]=='ENTER':
            if active or not matches or matches[0][1]<1.95: issues.append(row)
            active=matches[0][0] if matches else None
        elif row[1]=='EXIT': active=None
        elif not matches or matches[0][0]!=active: issues.append(row)
    out.update(suspect=issues,unclosed=active)
    for phase,lo,hi in [('explore',a,b),('return',b,c),('total',a,c)]:
        cut=[(u,max(l,lo),min(h,hi)) for u,l,h in parts if l<hi and h>lo]
        ids={u for u,l,h in parts if (phase=='total' or (u==intervals['return_goal_uuid'])==(phase=='return'))}
        v=motion(cut,cmd,raw,xy)
        dist=intervals[phase+'_distance_m']
        th=[x for x in throat if lo<=float(x[0])<hi]
        hits=sum(0<float(x[5])<.85 for x in th)
        change=Counter(x[1]+':'+x[2] for x in ev if lo<=float(x[0])<hi and x[1]!='HOLD')
        v.update(m=dist,s=hi-lo,tv_m=v['tv']/dist if dist else None,recoveries=sum(rec.get(u,0) for u in ids),
                 throat_hits=hits,cycles=len(th),change=dict(change),
                 active_cycles=sum(x[-1]=='1' for x in cycles if lo<=float(x[0])<hi))
        out[phase]=v
    return out,dict(mode='SLAM_TF_ESTIMATE',**align,anchors=anchors,execution=parts,recovery_max=rec)
