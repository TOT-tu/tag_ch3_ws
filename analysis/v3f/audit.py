"""Read only V3F and paired V2B receipts. Write aggregate evidence beside this file."""
import csv
from hashlib import sha256
import json
from math import cos, sin, pi, degrees, remainder
from pathlib import Path
from zipfile import ZipFile

import numpy as np

out = Path(__file__).resolve().parent
runs = out.parents[1]/'runs'
root = runs/'v3f_joint_smoke'
work = root/'continuation'


def read(p):
    return json.loads(p.read_text())


def rows(p):
    return [json.loads(x) for x in p.read_text().splitlines()]


def trace(p):
    if not p.exists():
        return []
    with p.open() as f:
        return list(csv.reader(f))


def verify(folder, info):
    name = read(folder/'request.json')['episode_id']
    archive = work/(name+'.zip')
    assert sha256(archive.read_bytes()).hexdigest() == info['sha256']
    hashes = (folder/'SHA256SUMS').read_bytes()
    with ZipFile(archive) as z:
        assert z.read('SHA256SUMS') == hashes
        assert len(z.namelist()) == len(hashes.splitlines())+1 == info['files']
        for line in hashes.decode().splitlines():
            digest, rel = line.split('  ',1)
            assert sha256(z.read(rel)).hexdigest() == digest == sha256((folder/rel).read_bytes()).hexdigest()


def crossing(tf, y):
    for a,b in zip(tf,tf[1:]):
        ya,yb = a['map_base'][1],b['map_base'][1]
        if ya >= y > yb:
            return (a['tf_ns']+(b['tf_ns']-a['tf_ns'])*(ya-y)/(ya-yb))/1e9
    raise ValueError('No door crossing')


def door(folder):
    tf = rows(folder/'tf.jsonl')
    mid = [x['map_base'] for x in tf if 1.94 <= x['map_base'][1] <= 2.06]
    angles = [degrees(abs(remainder(p[2]+pi/2,2*pi))) for p in mid]
    t = crossing(tf,2)
    # Secondary check: identical crossing plane despite sparse sampling in the band.
    x = np.interp(t,[p['tf_ns']/1e9 for p in tf],[p['map_base'][0] for p in tf])
    return dict(mid=mid, crossing_x_m=float(x), crossing_time=t, angle_deg=float(np.mean(angles)), duration_s=crossing(tf,1)-crossing(tf,3))


def sections(folder, task):
    samples = trace(folder/'throat.csv')
    assert samples
    tf = rows(folder/'tf.jsonl')
    hits = []
    for row in samples:
        t,px,py,x,y,w,yaw = map(float,row)
        if w<=0:
            continue
        # Local costmap is in odom. Use time-matched map->odom for the detected section.
        m = min(tf,key=lambda a:abs(a['tf_ns']/1e9-t))
        ox,oy,a = m['map_odom']
        hits.append([t,w,ox+x*cos(a)-y*sin(a),oy+y*cos(a)+x*sin(a),
                     degrees(remainder(yaw+a+pi/2,2*pi)),abs(m['tf_ns']/1e9-t)])
    stats = dict(calls=len(samples),detections=len(hits))
    if task=='T3' and hits:
        h = np.array(hits)
        stats.update(width_min_median_max=np.percentile(h[:,1],[0,50,100]).tolist(),
                     width_std=float(h[:,1].std()),mean_abs_normal_deg=float(abs(h[:,4]).mean()),
                     max_tf_delta_s=float(h[:,5].max()),detections_map=hits)
    return stats


def main():
    status = read(work/'batch_status.json')
    assert status['state']=='COMPLETE'
    assert [r['phase'] for r in status['completed']]==['probe']*6+['drive']*4
    expected = read(out.parent/'v3e/results.json')['params']
    pairs = {}
    for r in status['completed']:
        folder = root/r['path']
        req = read(folder/'request.json')
        assert (folder/'complete').read_text()==status['revision']
        assert read(folder/'validated.json')['status']=='PASS'
        assert not read(folder/'cleanup.json')['failed']
        if r['phase']=='probe':
            assert read(folder/'result.json')['state']=='PLAN_PASS'
            continue
        verify(folder,status['archives'][req['episode_id']])
        k = req['task']
        old = runs/'baseline_v2b_formal/drive'/('CH3_V2_'+k+'_R1')
        ref = read(old/'request.json')
        for field in ('world_pose','goal','seed','task','repeat','world_sha'):
            assert req[field]==ref[field]
        assert read(folder/'params.json')==expected
        tl = rows(folder/'timeline.jsonl')
        start, = [x['sim_ns']/1e9 for x in tl if x['kind']=='START_ATTEMPT']
        reap = [x for x in tl if x['kind']=='REAP']
        assert len(reap)==3 and all(x['empty'] for x in reap)
        events = [[float(t)-start,state,reason,int(sign),float(duration)]
                  for t,state,reason,sign,duration in trace(folder/'recovery_events.csv') if state!='HOLD']
        data = dict(V2B=read(old/'metrics.json'),V3F=read(folder/'metrics.json'),
                    recovery=events,space=sections(folder,k),cleanup=reap)
        if k=='T3':
            data.update(old_door=door(old),new_door=door(folder))
        pairs[k]=data
    assert list(pairs)==['T1','T3','T4','T6']
    (out/'results.json').write_text(json.dumps(dict(batch=status,pairs=pairs),indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    main()
