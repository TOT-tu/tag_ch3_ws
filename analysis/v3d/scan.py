"""T6 single-frame reweighting. Nav2 1.3.13 DiffDrive, offset=1, actual final costs."""
import json
from pathlib import Path
import csv
import numpy as np

out=Path(__file__).resolve().parent
base=out.parents[1]/'runs/v3d_t6_diag_r3'
status=json.loads((base/'continuation/batch_status.json').read_text())
assert status['state']=='COMPLETE'
ep=base/status['drive_dir']
dtype=np.dtype([('time','<f8'),('cmd','<f8',2),('row','<f4',(700,18))])
binfile=ep/'candidates.bin'
assert binfile.stat().st_size % dtype.itemsize == 0
frames=np.fromfile(binfile,dtype=dtype)
rows=frames['row'].astype(float)
t=frames['time']
cmd=frames['cmd']
pr=np.loadtxt(ep/'progress.csv',delimiter=',',ndmin=2)
pr=pr[pr[:,1]==1]
cy=np.loadtxt(ep/'cycles.csv',delimiter=',')
idx=np.searchsorted(cy[:,0],t)
assert len(t)>4 and np.isfinite(rows).all() and np.allclose(t,pr[:,0]) and np.allclose(t,cy[idx,0])
beta=cy[idx,2]
sign=np.sign(beta)
native,angle,delta,safe,good,final=rows[:,:,:6].transpose(2,0,1)
assert np.all(safe.sum(1)==pr[:,2]) and np.all(good.sum(1)==pr[:,8])
assert np.allclose(angle.mean(1),pr[:,10],atol=1e-5) and np.allclose(delta.mean(1),pr[:,9],atol=1e-5)
u=rows[:,:,6:].reshape(len(t),700,2,6)
def soft(cost):
    w=np.exp(-(cost-cost.min(1,keepdims=True))/.3)
    return w/w.sum(1,keepdims=True)
def combine(w):
    raw=np.einsum('ij,ijab->iab',w,u)
    limited=np.clip(raw, np.array([0,-3.2])[:,None],np.array([.75,3.2])[:,None])
    lim=np.array([3.5,4.2])*.08
    for j in range(1,6):
        prev=limited[:,:,j-1]
        limited[:,:,j]=np.clip(limited[:,:,j],prev-lim,prev+lim)
    return raw[:,:,1],limited@np.array([54,59,54,39,14,-21])/231
# SG at index 1 uses the last three issued commands and the first six candidate means.
# Controller reset clears SG history. Align native returns to their actual DDS records.
import re
commands=[json.loads(l) for l in (ep/'command_source.log').read_text().splitlines() if l.startswith('{')]
resets=[float(v) for v in re.findall(r'\[([0-9]+\.\d+)\] \[controller_server\]: Optimizer reset',(ep/'benchmark.log').read_text())]
lookup={(c['vx'],c['wz']):i for i,c in enumerate(commands) if c['source']=='controller_server'}
matches=[lookup[tuple(v)] for v in cmd]
assert np.all(np.diff(matches)>0)
history=np.zeros((len(t),3,2))
links=np.full((len(t),3),-1)
by_index={j:i for i,j in enumerate(matches)}
for i,j in enumerate(matches):
    wall=commands[j]['source_timestamp']*1e-9
    last=max(v for v in resets if v<wall)
    k=2
    for h in range(j-1,-1,-1):
        c=commands[h]
        if c['source_timestamp']*1e-9<=last: break
        if c['source']!='controller_server' or (c['vx']==0 and c['wz']==0): continue
        history[i,k]=[c['vx'],c['wz']]
        links[i,k]=by_index.get(h,-1)
        k-=1
        if k<0: break
coef=np.array([-21,14,39])/231
def recurrent(part,actual):
    y=actual.copy()
    for i in range(len(t)):
        h=history[i].copy()
        changed=links[i]>=0
        h[changed]=y[links[i,changed]]
        y[i]=part[i]+coef@h
    return y,np.ones(len(t),bool)
def direct(part):
    return part+coef@history
def rate(x):
    return float(np.mean(x*sign>=.08))
def records(name,table):
    with (out/name).open('w') as file:
        writer=csv.DictWriter(file,fieldnames=table[0],lineterminator='\n')
        writer.writeheader()
        writer.writerows(table)
w1=soft(final)
raw1,part1=combine(w1)
replayed,mask=recurrent(part1,cmd)
err=np.abs(direct(part1)-cmd)
print('frames, tested, max error, beta range, sign flips',len(t),mask.sum(),err.max(),np.rad2deg(beta).min(),np.rad2deg(beta).max(),np.count_nonzero(np.diff(sign)))
assert mask.sum()>.9*len(t) and err.max()<1e-4
scan=[]
for wr in (1,2,4,8,12):
    w=soft(final+(wr-1)*delta)
    raw,part=combine(w)
    one=cmd+(part-part1)
    rec,_=recurrent(part,one)
    scan.append(dict(weight=wr,improvement_mass=(w*good).sum(1).mean(),
                     unsafe_mass_max=(w*(1-safe)).sum(1).max(),vx=raw[:,0].mean(),
                     raw_wz=raw[:,1].mean(),raw_pass=rate(raw[:,1]),
                     sg_wz=one[:,1].mean(),sg_p10=np.percentile(one[:,1]*sign,10),
                     sg_pass=rate(one[:,1]),recursive_wz=rec[:,1].mean(),recursive_pass=rate(rec[:,1]),
                     ess=np.mean(1/(w*w).sum(1))))
records('weights.csv',scan)
for line in scan: print({k:round(float(v),5) for k,v in line.items()})
groups=[]
for name,g in [('improving',good),('other',1-good),('positive',u[:,:,1,1]>0),('negative',u[:,:,1,1]<0),('zero',u[:,:,1,1]==0)]:
    def mean(a):
        return float((a*g).sum()/g.sum()) if g.sum() else None
    groups.append(dict(group=name,n=int(g.sum()),native=mean(native),angle=mean(angle),progress=mean(delta),
                       final=mean(final),mass=(w1*g).sum(1).mean(),
                       vx=(w1*g*u[:,:,0,1]).sum(1).mean(),wz=(w1*g*u[:,:,1,1]).sum(1).mean()))
records('groups.csv',groups)
print(groups)
details=[]
for i in range(len(t)):
    details.append(dict(sim_s=t[i],beta=beta[i],improving=int(good[i].sum()),safe=int(safe[i].sum()),
         mass=w1[i]@good[i],vx=raw1[i,0],wz=raw1[i,1],out_vx=cmd[i,0],out_wz=cmd[i,1]))
records('cycles.csv',details)
print('mass without recovery',np.mean((soft(final-delta)*good).sum(1)))
print('act_cmd',cmd.mean(0),'sg recursive max err',np.abs(replayed-cmd).max())
# A wider hold gate changes no sign when beta never changes sides.
assert np.all(sign==sign[0]) and np.all(np.abs(beta)<np.deg2rad(170))
assert np.allclose(w1.sum(1),1) and np.allclose((w1*good+w1*(1-good)).sum(1),1)
assert np.all(safe==1)
def describe(name, cost):
    w=soft(cost)
    raw,part=combine(w)
    return dict(name=name, improvement_mass=float(np.mean((w*good).sum(1))),
                signed_raw_w=float(np.mean(sign*raw[:,1])),signed_one_w=float(np.mean(sign*(cmd+part-part1)[:,1])),
                pass_rate=rate((cmd+part-part1)[:,1]))
records('diagnostic_contrasts.csv',[describe('actual',final),describe('minus_recovery',final-delta),
    describe('minus_goal_angle_offline_only',final-angle)])
report=dict(frames=len(t),replay_checked=int(mask.sum()),max_error=float(err.max()),
    min_deg=float(np.rad2deg(beta).min()),max_deg=float(np.rad2deg(beta).max()),
    sign_changes=int(np.count_nonzero(np.diff(sign))),average_improving=float(good.sum(1).mean()),
    actual_vx_wz=cmd.mean(0).tolist(), fraction_cancelled=float(-groups[3]['wz']/groups[2]['wz']),
    selected=min(int(r['weight']) for r in scan if r['sg_pass']>=.90 and r['unsafe_mass_max']==0))
(out/'replay.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
