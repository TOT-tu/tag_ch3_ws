"""Rebuild compact T6 diagnostics from the local V3C evidence, without writing to runs."""
from pathlib import Path
import hashlib
import json
import numpy as np

out=Path(__file__).resolve().parent
base=out.parents[1]/'runs/v3c_t6_smoke'
ep=base/'drive/CH3_V3C_T6_R1'
def read(path):
    return json.loads(path.read_bytes())
def rows(name):
    return [json.loads(line) for line in (ep/name).read_text().splitlines() if line.startswith('{')]
status=read(base/'batch_status.json')
assert status['state']=='COMPLETE' and status['completed']==[ep.name]
assert hashlib.sha256((base/'drive.zip').read_bytes()).hexdigest()==status['archive']['sha256']
probes={}
for p in sorted((base/'probe').glob('CH3*')):
    r=read(p/'result.json')
    assert r['state']=='PLAN_PASS' and not r['submitted'] and not read(p/'cleanup.json')['failed']
    assert (p/'complete').read_text()==status['revision']
    probes[p.name]=r
assert len(probes)==6
events=rows('timeline.jsonl')
start,=[e['sim_ns']/1e9 for e in events if e['kind']=='START_ATTEMPT']
a=np.loadtxt(ep/'cycles.csv',delimiter=',')
x=np.loadtxt(ep/'progress.csv',delimiter=',',ndmin=2)
assert np.isfinite(x).all() and np.all(x[:,3]==700)
assert np.all(x[:,8]<=x[:,2]) and np.all(x[:,2]<=700) and np.all((x[:,8]>0)==x[:,1])
assert np.array_equal(a[(a[:,7]>0)&(a[:,1]>.15)&(a[:,1]<=.5)&(abs(a[:,2])>=np.pi/3),0],x[:,0])
y=x[x[:,1]==1]
spans=np.split(y,np.flatnonzero(np.diff(y[:,0])>.25)+1)
cmd=rows('command_source.log')
active=[c for c in cmd if any(s[0,0]<=c['sim_ns']/1e9<=s[-1,0] for s in spans)]
dead=sum(abs(c['vx'])<.03 and abs(c['wz'])<.08 and (c['vx']!=0 or c['wz']!=0) for c in active)
report=dict(probes=probes,request=read(ep/'request.json'),params=read(ep/'params.json'),
            cleanup=read(ep/'cleanup.json'),start=start,cycles=len(a),max_history=int(max(a[:,4])),
            gated=len(x),applied=len(y),safe=int(sum(x[:,2])),candidates=int(sum(x[:,3])),
            improved=int(sum(x[:,8])),intervals=[[round(z[0,0]-start,3),round(z[-1,0]-start,3),len(z)] for z in spans],
            active_commands=len(active),active_dead=dead)
for label,i,j,k in [('recovery',4,5,9),('angle',6,7,10)]:
    report[label]=dict(min=float(min(y[:,i])),max=float(max(y[:,j])),
                       mean=float(np.average(y[:,k],weights=y[:,2])),
                       mean_span=float(np.mean(y[:,j]-y[:,i])))
report['improvement_per_cycle']=[float(f(x[:,8])) for f in (np.min,np.mean,np.max)]
(out/'audit.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
np.savetxt(out/'scoring.csv',y,fmt='%.12g',delimiter=',',comments='',
           header='sim_s,applied,safe,total,progress_min,progress_max,angle_min,angle_max,improving,progress_mean,angle_mean')
print({k:v for k,v in report.items() if k not in ('params','request','probes')})
