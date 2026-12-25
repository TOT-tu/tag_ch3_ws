import json, shutil, subprocess, sys
from pathlib import Path
root=Path(__file__).resolve().parents[2]
for group in ('m2','m3'):
    b=root/'runs/v4a_ablation'/group
    assert not (b/'continuation').exists()
    s=b/'overlay/src/tag_ch3_benchmark/scripts'
    file=b/'identity.json'
    data=json.loads(file.read_text())
    def rev():
        return subprocess.check_output([sys.executable,'-B','-c',
            'import runner,ch3_batch;print(runner.current_revision(ch3_batch.OBSERVER))'],cwd=s,text=True).strip()
    assert rev()==data['revision']
    shutil.copyfile(root/'src/tag_ch3_benchmark/scripts/nav_stall_observer.py',s/'nav_stall_observer.py')
    data['before']=data['revision']
    data['revision']=rev()
    assert data['before'].split(':')[1:]==data['revision'].split(':')[1:]
    file.write_text(json.dumps(data))
    print(group,data['revision'])
