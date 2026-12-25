"""Create independent V4A overlays from the sealed V3F local deployment."""
import json, shutil, subprocess, sys, yaml
from pathlib import Path
root=Path(__file__).resolve().parents[2]
runs=root/'runs'
old=runs/'v3f_joint_smoke'
batch=runs/'v4a_ablation'
bench='overlay/src/tag_ch3_benchmark'
def revision(base):
    return subprocess.check_output([sys.executable,'-B','-c',
        "import runner,ch3_batch;print(runner.current_revision(ch3_batch.OBSERVER))"],
        cwd=base/bench/'scripts',text=True).strip()
ref=json.loads((old/'continuation/batch_status.json').read_text())['revision']
assert revision(old)==ref
batch.mkdir()
for name,remove in [('m1','ProgressRecoveryCritic'),('m2','AdaptiveClearanceCritic'),('m3',None)]:
    base=batch/name
    for part in ['overlay','build/install']:
        shutil.copytree(old/part,base/part)
    nav=base/bench/'config/navigation.yaml'
    config=yaml.safe_load(nav.read_text())
    follow=config['controller_server']['ros__parameters']['FollowPath']
    if remove:
        follow['critics'].remove(remove)
        del follow[remove]
        nav.write_text(yaml.safe_dump(config,sort_keys=False))
        assert yaml.safe_load(nav.read_text())==config
    subprocess.run(['patch','-p1','-i',str(Path(__file__).with_name('identity.diff'))],cwd=base/bench,check=True)
    from hashlib import sha256
    (base/bench/'scripts/identity.py').write_text(f"NAV_SHA = '{sha256(nav.read_bytes()).hexdigest()}'\nGROUP = '{name.upper()}'\n")
    rev=revision(base)
    assert rev.split(':')[1:]==ref.split(':')[1:]
    (base/'identity.json').write_text(json.dumps(dict(revision=rev,critics=follow['critics'])))
    print(name,rev,follow['critics'][8:])
