"""T6 single-frame reweighting. Nav2 1.3.13 DiffDrive, offset=1, actual final costs."""
import json
from pathlib import Path
import csv
import numpy as np

out=Path(__file__).resolve().parent
base=out.parents[1]/'runs/v3d_t6_diag_r2'
ep=base/'drive/CH3_V3D_DIAG_R2_T6_R1'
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
def recurrent(part,actual):
    y=actual.copy()
    mask=np.zeros(len(y),bool)
    for i in range(3,len(y)):
        if idx[i]-idx[i-3]==3 and t[i]-t[i-3]<.4:
            mask[i]=True
            y[i]=part[i]+np.array([-21,14,39])@y[i-3:i]/231
    return y,mask
def direct(part):
    return part[3:]+(-21*cmd[:-3]+14*cmd[1:-2]+39*cmd[2:-1])/231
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
err=np.abs(direct(part1)-cmd[3:])[mask[3:]]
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
