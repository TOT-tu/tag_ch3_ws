"""Regenerate compact smoke evidence from the local, immutable run."""
import csv
import hashlib
import json
import re
from pathlib import Path
import numpy as np

out = Path(__file__).resolve().parent
root = out.parents[1] / 'runs/v3b_smoke'
status = json.loads((root/'batch_status.json').read_text())
assert status['state'] == 'COMPLETE'
assert hashlib.sha256((root/'drive.zip').read_bytes()).hexdigest() == status['archive']['sha256']
results = {}
pairs = []
for phase in ['probe', 'drive']:
    slots = sorted((root/phase).glob('CH3*'))
    assert len(slots) == (6 if phase == 'probe' else 4)
    results[phase] = {}
    for p in slots:
        def read(name):
            return json.loads((p/(name+'.json')).read_text())
        assert (p/'complete').read_text() == status['revision']
        assert not read('cleanup')['failed'] and read('validated')['status'] == 'PASS'
        record = results[phase][p.name] = dict(request=read('request'), params=read('params'),
            lifecycle=read('validated')['status'], cleanup=read('cleanup'), result=read('result'))
        if phase == 'probe':
            assert read('result')['state'] == 'PLAN_PASS' and read('result')['submitted'] == 0
            continue
        assert read('result')['state'] == 'SUCCEEDED'
        a = np.loadtxt(p/'cycles.csv',delimiter=',')
        resets = a[1:,0][np.diff(a[:,4])<0]
        cmds = [json.loads(l) for l in (p/'command_source.log').read_text().splitlines() if l.startswith('{')]
        wall = [c['source_timestamp']*1e-9 for c in cmds]
        assert np.all(np.diff(wall)>0)
        sim = [c['sim_ns']*1e-9 for c in cmds]
        paths = [float(x) for x in re.findall(r'\[([0-9]+\.\d+)\] \[controller_server\]: Passing new path', (p/'benchmark.log').read_text())]
        for t in np.interp(paths,wall,sim):
            nearest = resets[np.argmin(abs(resets-t))]
            pairs.append([p.name,t,nearest,abs(nearest-t)])
        assert not (p/'progress.csv').exists()
        space = p/'space.csv'
        record.update(cycles=len(a),max_history_count=int(max(a[:,4])),progress_records=0,
                      history_drops=len(resets),space_gate=np.loadtxt(space,delimiter=',').tolist() if space.exists() else [])
(out/'evidence.json').write_text(json.dumps(results,indent=2,allow_nan=False)+'\n')
with (out/'path_resets.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow(['episode','path_sim_s','nearest_history_drop_s','absolute_delta_s'])
    w.writerows(pairs)
