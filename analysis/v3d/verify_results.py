"""Audit sealed drives and align verification controller outputs with scoring periods."""
import hashlib
import json
from pathlib import Path
import numpy as np

out=Path(__file__).resolve().parent
def read(p):
    return json.loads(p.read_text())
def lines(p):
    return [json.loads(x) for x in p.read_text().splitlines() if x.startswith('{')]
def save(name,data):
    (out/name).write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')
for phase,folder in [('diag','v3d_t6_diag_r3'),('verify','v3d_t6_verify')]:
    base=out.parents[1]/'runs'/folder
    st=read(base/'continuation/batch_status.json')
    assert st['state']=='COMPLETE' and len(st['completed'])==7
    assert hashlib.sha256((base/'continuation/drive.zip').read_bytes()).hexdigest()==st['archive']['sha256']
    for a in st['completed']:
        p=base/a['path']
        assert (p/'complete').read_text()==st['revision'] and not read(p/'cleanup.json')['failed']
        assert read(p/'validated.json')['status']=='PASS'
        if a['phase']=='probe':
            assert read(p/'result.json')['state']=='PLAN_PASS'
    p=base/st['drive_dir']
    timeline=lines(p/'timeline.jsonl')
    start,=[v['sim_ns']/1e9 for v in timeline if v['kind']=='START_ATTEMPT']
    assert read(p/'request.json')['seed']==730061
    params=read(p/'params.json')
    assert params['controller_server']['FollowPath.ProgressRecoveryCritic.cost_weight']==(1 if phase=='diag' else 4)
    save(phase+'.json',dict(batch=st,metrics=read(p/'metrics.json'),params=params,request=read(p/'request.json')))
    (out/(phase+'.sha256')).write_bytes((p/'SHA256SUMS').read_bytes())
a=np.loadtxt(p/'cycles.csv',delimiter=',')
pr=np.loadtxt(p/'progress.csv',delimiter=',',ndmin=2)
assert np.all(pr[:,1]==1)
ix=np.searchsorted(a[:,0],pr[:,0])
assert np.allclose(a[ix,0],pr[:,0])
cmd=[c for c in lines(p/'command_source.log') if c['source']=='controller_server']
ct=np.array([c['sim_ns']/1e9 for c in cmd])
w=np.array([c['wz'] for c in cmd])
vx=np.array([c['vx'] for c in cmd])
j=np.abs(ct[:,None]-pr[:,0]).argmin(0)
dt=np.abs(ct[j]-pr[:,0])
print(len(j),len(set(j)),dt.max())
assert len(set(j))==len(j) and dt.max()<.03
dead=(abs(w)<.08)&(abs(vx)<.03)&((w!=0)|(vx!=0))
bursts=np.split(ix,np.where(np.diff(ix)>1)[0]+1)
begin=pr[0,0]
end=pr[-1,0]
segment=(a[:,0]>=begin)&(a[:,0]<=end)
inband=(ct>=begin)&(ct<=end)
off=inband.copy()
off[j]=False
last=j[len(bursts[0])-1]+1
n=int(a[bursts[0][-1]+1,4])
stats=dict(cycles=len(a),applied=len(ix),safe=int(pr[:,2].sum()),total=int(pr[:,3].sum()),improving=int(pr[:,8].sum()),
    first_s=begin-start,last_s=end-start,bursts=len(bursts),max_length=max(map(len,bursts)),
    median_length=float(np.median(list(map(len,bursts)))),max_pair_error_s=float(dt.max()),
    positive_on=int(sum(w[j]>=.08)),negative_on=int(sum(w[j]<=-.08)),positive_off=int(sum(w[off]>=.08)),
    negative_off=int(sum(w[off]<=-.08)),beta_deg=np.rad2deg(np.percentile(a[segment,2],[0,50,100])).tolist(),
    distance_m=np.percentile(a[segment,1],[0,50,100]).tolist(),
    first_event=dict(start=begin,end=a[bursts[0][-1],0],first_off=a[bursts[0][-1]+1,0],
        history_count=n,last_window_dead=int(dead[last-n:last].sum())))
save('verification_gate.json',stats)
print(stats)
