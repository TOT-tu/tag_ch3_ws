"""Offline only. python3 -B analysis/v2c/diagnose.py"""
import csv, json, math, itertools, hashlib
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
import yaml

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[1]/'runs/baseline_v2b_formal/drive'
tables = {}
def emit(name, **kw):
    tables.setdefault(name, []).append({k:round(float(v),7) if isinstance(v,(float,np.floating)) else v for k,v in kw.items()})

def angle(a):
    return np.degrees(np.arctan2(np.sin(a),np.cos(a)))

def analyze(m):
    d = ROOT/m['attempt_id']
    def load(name):
        return json.loads((d/name).read_bytes())
    def rows(name):
        return [json.loads(x) for x in (d/name).read_text().splitlines() if x.startswith('{')]
    r = load('request.json')
    task = r['task']
    run = task+'_R'+str(r['repeat'])
    goal = np.array(r['goal'])
    tf = rows('tf.jsonl')
    t0 = next(x['sim_ns'] for x in tf if x['event']=='START_ATTEMPT')
    end = (tf[-1]['sim_ns']-t0)/1e9
    time = (np.array([x['tf_ns'] for x in tf])-t0)/1e9
    time, ids = np.unique(time,return_index=True)
    pose = np.array([x['map_base'] for x in tf])[ids]
    pose[:,2] = np.unwrap(pose[:,2])
    def at(t):
        return np.array([np.interp(t,time,p) for p in pose.T]).T
    meta = load('alignment.json')
    grid = yaml.safe_load((d/meta['map_file']).read_text())
    raw = (d/grid['image']).read_bytes()
    assert hashlib.sha256(raw).hexdigest()==meta['files'][grid['image']]
    w,h = map(int,raw.split(b'\n',3)[1].split())
    wall = np.frombuffer(raw.split(b'\n',3)[3],np.uint8).reshape(h,w)[::-1]!=254
    origin = np.array(grid['origin'][:2])
    res = grid['resolution']
    tree = cKDTree(origin+(np.argwhere(wall)[:,::-1]+.5)*res)
    def dist(p):
        return tree.query(p[...,:2])[0]
    radius = math.hypot(.23,.20)+res/math.sqrt(2)
    def state(t):
        p = at(t)
        x,y,a = p
        dx,dy = goal[:2]-p[:2]
        return dict(x=x,y=y,yaw=angle(a),goal_m=math.hypot(dx,dy),
                    yaw_error_deg=angle(goal[2]-a),bearing_deg=angle(math.atan2(dy,dx)-a),
                    forward=math.cos(a)*dx+math.sin(a)*dy,left=-math.sin(a)*dx+math.cos(a)*dy,
                    center_m=dist(p),bound_m=dist(p)-radius)
    cmd = rows('command_source.log')
    assert len(cmd)==m['gid']['python_count']==m['gid']['matched']
    ts = (np.array([x['sim_ns'] for x in cmd])-t0)/1e9
    v,z = [np.array([x[k] for x in cmd]) for k in ['vx','wz']]
    beh = np.array([x['source']=='behavior_server' for x in cmd])
    dead = (abs(v)<.03)&(abs(z)<.08)&((v!=0)|(z!=0))
    assert not any(beh&dead) and dead.sum()==m['deadband_count']
    def groups(mask):
        for yes,g in itertools.groupby(range(len(mask)),mask.__getitem__):
            if yes: yield list(g)
    segments = [g for g in groups(dead) if ts[g[-1]]-ts[g[0]]>=2]
    # Replay a candidate 2 s gate at command timestamps.
    hits = []
    for j,t in enumerate(ts):
        i = np.searchsorted(ts,t-2)
        if t<2 or i>=j or beh[i:j+1].any() or dead[i:j+1].mean()<.8: continue
        a,b = at(t-2),at(t)
        if (math.dist(a[:2],b[:2])<.05 and abs(angle(a[2]-b[2]))<5 and
            .15<math.dist(goal[:2],b[:2])<=.4 and abs(state(t)['bearing_deg'])>=60):
            hits.append(t)
    emit('screen',run=run,attempt=d.name,end=end,dead_count=int(dead.sum()),windows=len(segments),
         first_gate=hits[0] if hits else None,gate_samples=len(hits),recoveries=m['recoveries'])
    if segments:
        log = (d/'benchmark.log').read_text()
        assert log.count('Failed to make progress')==4 and log.count('Received request to clear entirely the local_costmap')==3
        assert log.count('Received request to clear entirely the global_costmap')==1 and log.count('spin completed successfully')==1
        feedback = rows('nav_diagnostic/navigate_feedback.jsonl')
        steps = [(k,next(g)['payload']['navigation_time_ns']/1e9) for k,g in itertools.groupby(feedback,lambda x:x['payload']['number_of_recoveries'])]
        for level,t in steps:
            emit('feedback',run=run,count=level,first_feedback_s=t,**state(t))
        assert len(segments)==4
        down = rows('nav_diagnostic/velocity_collision_input.jsonl')
        a = segments[0][0]
        spin, = list(groups(beh))
        b,c = spin[0],spin[-1]
        emit('spin',run=run,start=ts[b],end=ts[c],samples=len(spin),min_v=min(v[spin]),max_v=max(v[spin]),
             omega_min=min(z[spin][:-1]),omega_max=max(z[spin]),end_w=z[c],
             yaw_change_deg=angle(at(ts[c])[2]-at(ts[b])[2]),exit_bearing=state(ts[c])['bearing_deg'])
        phases=[('approach',0,ts[a])]
        for n,g in enumerate(segments):
            x,y=ts[g[0]],ts[g[-1]]
            phases.append(('dead'+str(n+1),x,y))
            phases.append((['clear_local','clear_both','clear_local','before_spin'][n],y,
                           ts[segments[n+1][0]] if n<3 else ts[b]))
        phases += [('spin',ts[b],ts[c]),('finish',ts[c],end)]
        for label,x,y in phases:
            emit('phases',run=run,phase=label,start=x,stop=y,**state(x),
                 end_goal_m=state(y)['goal_m'],net_m=math.dist(at(x)[:2],at(y)[:2]),
                 min_center_m=dist(at(np.linspace(x,y,max(2,int((y-x)*10)+1)))).min())
        idx=np.concatenate(segments)
        sm=[q['payload'] for q in down if any(ts[g[0]]<=(q['latest_clock_ns']-t0)/1e9<=ts[g[-1]] for g in segments)]
        emit('speed',run=run,n=len(idx),v_neg=int(sum(v[idx]<0)),w_pos=int(sum(z[idx]>0)),
             sign_flips=sum(int(sum(np.diff(np.sign(z[g]))!=0)) for g in segments),
             downstream=len(sm),down_zero=sum(q['linear_x']==q['angular_z']==0 for q in sm),
             **{k+str(p):np.percentile(arr[idx],p) for k,arr in [('v',v),('w',z)] for p in [0,5,50,95,100]})
    if task=='T4':
        for target in [4.5,5.,5.25,5.35,5.4,5.5]:
            idx=np.flatnonzero(pose[:,0]>=target)
            if not len(idx):continue
            i=idx[0]
            t=np.interp(target,pose[i-1:i+1,0],time[i-1:i+1])
            emit('t4',run=run,station=target,t=t,**state(t),vx=np.interp(t,ts,v),wz=np.interp(t,ts,z))
        mask=(pose[:,0]>=4.5)&(time<= (ts[segments[0][0]] if segments else end))
        emit('approach',run=run,min_bound=dist(pose[mask]).min()-radius,min_goal=np.linalg.norm(pose[mask,:2]-goal[:2],axis=1).min())
        for i in np.flatnonzero(pose[:,0]>=4.5):
            emit('t4_curve',run=run,t=time[i],**state(time[i]),vx=np.interp(time[i],ts,v),wz=np.interp(time[i],ts,z))
    if task in ('T2','T3'):
        direction=1 if task=='T2' else -1
        i=np.flatnonzero((pose[:,1]-2)*direction>=0)[0]
        cross=pose[i,0]
        walls=np.flatnonzero(wall[int((2-origin[1])/res)])
        wx=origin[0]+(walls+.5)*res
        l=wx[wx<cross].max()+res/2
        u=wx[wx>cross].min()-res/2
        center=(l+u)/2
        for label,lo,hi in [('in',-1,-.06),('door',-.06,.06),('out',.06,1)]:
            y=(pose[:,1]-2)*direction
            ix=np.flatnonzero((y>=lo)&(y<hi)&(time>=0))
            p=pose[ix]
            speeds=np.interp(time[ix],ts,v)
            emit('doors',run=run,phase=label,width=u-l,center=center,n=len(ix),
                 offset=abs(p[:,0]-center).mean(),angle=abs(angle(p[:,2]-direction*np.pi/2)).mean(),
                 dmin=dist(p).min(),bound=dist(p).min()-radius,vmean=speeds.mean(),vmin=speeds.min(),
                 vmax=speeds.max(),wabs=abs(np.interp(time[ix],ts,z)).mean())

if __name__=='__main__':
    for m in json.loads((ROOT/'summary.json').read_text())['trials']: analyze(m)
    assert len(tables['screen'])==18 and {x['run'] for x in tables['screen'] if x['gate_samples']}=={'T4_R1','T6_R1','T6_R2','T6_R3'}
    assert sum(x['dead_count'] for x in tables['screen'])==4874
    assert len(tables['doors'])==18 and len(tables['phases'])==44
    for name,table in tables.items():
        with (OUT/(name+'.csv')).open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=table[0],lineterminator='\n')
            writer.writeheader()
            writer.writerows(table)
    import os
    os.environ['MPLCONFIGDIR']=str(OUT.parents[1]/'.tmp/mpl')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,2,figsize=(10,5.8),layout='constrained')
    for ax,col,title in zip(axes.flat,['y','yaw','vx','wz'],['Map y (m)','Yaw (deg)','Command vx (m/s)','Command wz (rad/s)']):
        for n,color in enumerate(['#b93829','#116db0','#008467'],1):
            part=[r for r in tables['t4_curve'] if r['run']==f'T4_R{n}' and r['t']<=19.41]
            ax.plot([r['x'] for r in part],[r[col] for r in part],'.-',color=color,label=f'R{n}',lw=1.4)
        ax.grid(alpha=.2)
        ax.set(ylabel=title,xlabel='Map x (m)')
        if col=='y':
            ax.axhline(-5.95,ls=':',color='k')
            ax.axhline(-6.10,ls='--',color='gray')
            ax.legend(ncol=3)
    fig.suptitle('T4 | Final approach by map x | TF estimates and upstream commands')
    fig.savefig(OUT/'t4.png',dpi=170)
