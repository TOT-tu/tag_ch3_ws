import json,sys
from pathlib import Path
root=Path(__file__).resolve().parents[2]
base=root/'runs/v4a_ablation/m1'
sys.path.insert(0,str(base/'overlay/src/tag_ch3_benchmark/scripts'))
from metrics import channels,trajectory,audit
from ch3_batch import pack,admit
def read(p):return json.loads(p.read_text())
def rows(p):return [json.loads(x) for x in p.read_text().splitlines() if x.startswith('{')]
w=base/'continuation'
s=read(w/'batch_status.json')
assert s['state']=='HOLD' and len(s['completed'])==23
for r in s['completed'][6:]:
    p=base/r['path']
    m=audit(p,read(p/'request.json'),s['revision'])
    admit(m)
    old=read(p/'metrics.json')
    assert dict(m,runner_wall_s=old['runner_wall_s'])==old
ep=s['current']
p=w/'attempts/drive'/ep/'drive'/ep
term=read(p/'terminal.json')
tf=rows(p/'tf.jsonl')
assert tf[-1]['event']=='NAV_END' and tf[-1]['uuid']==term['uuid']
fb=rows(p/'nav_diagnostic/navigate_feedback.jsonl')
assert all(x['goal_uuid']==term['uuid'] for x in fb)
py=rows(p/'commands.jsonl')
cpp=rows(p/'command_source.log')
report=dict(valid=17,hold=ep,terminal=term,tf_count=len(tf),tf=trajectory(tf),gid=channels(py,cpp),
    command_gap_s=(tf[-1]['sim_ns']-py[-1]['sim_ns'])/1e9,feedback=len(fb),
    feedback_gap_s=(tf[-1]['sim_ns']-fb[-1]['latest_clock_ns'])/1e9,
    max_feedback_gap_s=max(b['latest_clock_ns']-a['latest_clock_ns'] for a,b in zip(fb,fb[1:]))/1e9,
    cleanup=read(p/'cleanup.json'),observer_complete='NOT_VERIFIED')
print(report,flush=True)
import shutil
stage=base/'archive_stage'
shutil.copytree(w,stage,ignore=lambda d,n:[x for x in n if (Path(d)/x).is_symlink()])
report['archive']=pack(stage,base/'m1_hold.zip')
Path(__file__).with_name('m1_hold.json').write_text(json.dumps(report,indent=2)+'\n')
