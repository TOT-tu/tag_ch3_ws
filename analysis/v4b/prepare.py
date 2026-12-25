import copy
from pathlib import Path
import json, yaml, subprocess, shutil, sys, hashlib
root=Path(__file__).resolve().parents[2]
old=root/'runs/v4a_ablation/m3'
bench='overlay/src/tag_ch3_benchmark'
def rev(b):
    return subprocess.check_output([sys.executable,'-B','-c','import runner,ch3_batch;print(runner.current_revision(ch3_batch.OBSERVER))'],cwd=b/bench/'scripts',text=True).strip()
ref=json.loads((old/'continuation/batch_status.json').read_text())
assert ref['state']=='COMPLETE' and rev(old)==ref['revision']
batch=root/'runs/v4b_baselines/recovery01'
batch.mkdir()
for group in ('m4_dwb','m5_rpp'):
    b=batch/group
    for sub in ('build/install','overlay'):
        shutil.copytree(old/sub,b/sub)
    nav=b/bench/'config/navigation.yaml'
    cfg=yaml.safe_load(nav.read_text())
    ctrl=cfg['controller_server']['ros__parameters']
    if group=='m4_dwb':
        method=dict(copy.deepcopy(ctrl['FollowPathDWB']),max_vel_x=.75,max_speed_xy=.75,max_vel_theta=3.2)
    else:
        method=dict(plugin='nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
            desired_linear_vel=.75,allow_reversing=False,use_rotate_to_heading=True,
            rotate_to_heading_angular_vel=3.2,max_angular_accel=4.2,
            inflation_cost_scaling_factor=8.,cost_scaling_dist=.32,
            use_collision_detection=True)
    ctrl['FollowPath']=method
    nav.write_text(yaml.safe_dump(cfg,sort_keys=False))
    assert yaml.safe_load(nav.read_text())==cfg
    subprocess.run(['patch','-p1','-i',str(Path(__file__).with_name('params.diff'))],cwd=b/bench,check=True)
    (b/bench/'scripts/identity.py').write_text(f"NAV_SHA = '{hashlib.sha256(nav.read_bytes()).hexdigest()}'\nGROUP = '{group[:2].upper()}'\n")
    (b/'identity.json').write_text(json.dumps(dict(revision=rev(b),method=method)))
    subprocess.run([sys.executable,'-B','-c','import plan;print(plan.jobs()[0]);plan.validate_parameters(plan.expected_params())'],cwd=b/bench/'scripts',check=True)
