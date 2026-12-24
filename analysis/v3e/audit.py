"""Recheck the sealed V3E T6 drive without writing inside runs/."""
import csv
import hashlib
import json
import math
from pathlib import Path
from zipfile import ZipFile

out = Path(__file__).resolve().parent
runs = out.parents[1] / 'runs'
base = runs / 'v3e_t6_verify'
work = base / 'resumed'


def read(path):
    return json.loads(path.read_text())


def digest(data):
    return hashlib.sha256(data).hexdigest()


def rows(path):
    with path.open() as f:
        return list(csv.reader(f))


def save(name, obj):
    (out / name).write_text(json.dumps(obj, indent=2, allow_nan=False)+'\n')


status = read(work / 'batch_status.json')
assert status['state'] == 'COMPLETE'
assert [r['phase'] for r in status['completed']] == ['probe']*6+['drive']
for record in status['completed']:
    folder = base / record['path']
    assert (folder/'complete').read_text() == status['revision']
    assert not read(folder/'cleanup.json')['failed']
    assert read(folder/'validated.json')['status'] == 'PASS'
    if record['phase'] == 'probe':
        assert read(folder/'result.json')['state'] == 'PLAN_PASS'
assert folder == base / status['drive_dir']
archive = work / 'drive.zip'
assert digest(archive.read_bytes()) == status['archive']['sha256']
manifest = (folder/'SHA256SUMS').read_bytes()
with ZipFile(archive) as z:
    assert z.read('SHA256SUMS') == manifest
    assert len(z.namelist()) == len(manifest.splitlines())+1 == status['archive']['files']
    for line in manifest.decode().splitlines():
        sha, name = line.split('  ', 1)
        assert digest(z.read(name)) == sha == digest((folder/name).read_bytes())
prev = read(out.parent/'v3d/verify.json')
params = read(folder/'params.json')
assert params == prev['params']
req = read(folder/'request.json')
assert req['seed'] == prev['request']['seed'] == 730061
assert req['task'] == 'T6' and req['repeat'] == 1
tl = [json.loads(x) for x in (folder/'timeline.jsonl').read_text().splitlines()]
start, = [x['sim_ns']/1e9 for x in tl if x['kind']=='START_ATTEMPT']
cycles = rows(folder/'cycles.csv')
reap = [x for x in tl if x['kind']=='REAP']
assert len(reap)==3 and all(x['empty'] and x['code']==0 for x in reap)
progress = rows(folder/'progress.csv')
events = rows(folder/'recovery_events.csv')
spans = []
active = None
for t,kind,reason,sign,elapsed in events:
    t = float(t)
    matches = [x for x in cycles if float(x[0]) == t]
    if kind == 'ENTER':
        assert active is None and len(matches)==1 and matches[0][-1]=='1'
        active = dict(start_s=t-start, sign=int(sign), holds=0, entry_r=float(matches[0][1]),
                      entry_beta_deg=math.degrees(float(matches[0][2])))
    assert active and int(sign)==active['sign']
    if kind == 'EXIT':
        active.update(end_s=t-start, duration_s=float(elapsed), reason=reason)
        if matches:
            assert len(matches)==1
            active.update(radius=float(matches[0][1]), beta_deg=math.degrees(float(matches[0][2])))
        spans.append(active)
        active = None
    elif kind == 'HOLD':
        active['holds'] += 1
assert active is None
assert [t for t,k,r,*_ in events if r in ('STALL_LATERAL','GEOMETRY_PENDING')] == [
    x[0] for x in progress if x[1]=='1']
baseline = read(runs/'baseline_v2b_formal/drive/CH3_V2_T6_R1/metrics.json')
metrics = read(folder/'metrics.json')
stats = dict(cycles=len(cycles), unique_times=len(set(x[0] for x in cycles)),
             paused=sum(x[2]=='FOLLOW_PAUSED' for x in events), applied=sum(x[1]=='1' for x in progress),
             safe=sum(int(x[2]) for x in progress), total=sum(int(x[3]) for x in progress),
             improving=sum(int(x[8]) for x in progress), spans=spans)
save('results.json', dict(batch=status, reap=reap, params=params, request=req, recovery=stats,
                          V2B=baseline, V3D=prev['metrics'], V3E=metrics))
(out/'drive.sha256').write_bytes(manifest)
print(stats, metrics)
