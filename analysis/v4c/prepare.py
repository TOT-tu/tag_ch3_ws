import json,math,hashlib,shutil,subprocess,sys,yaml
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
a=Path(__file__).resolve().parent
w=a.parents[1]
b=w/'runs/v4c'
old=w/'runs/v4a_ablation/m3'
bench='overlay/src/tag_ch3_benchmark'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def revision(p):
    return subprocess.check_output([sys.executable,'-B','-c','import runner,ch3_batch;print(runner.current_revision(ch3_batch.OBSERVER))'],cwd=p/bench/'scripts',text=True).strip()
ref=json.loads((old/'identity.json').read_text())['revision']
assert revision(old)==ref
subprocess.run(['git','diff','--exit-code','66cbe86','--','src/tag_ch3_mppi_critics'],cwd=w,check=True)
specs=[(1.9,0.,.32,105),(1.9,0.,.32,-105),(-1.9,0.,.25,95),(4.35,-3.6,.43,-130),(-4.60,4.,.35,115),(2.55,-.88,.35,15)]
audit=json.loads((old/bench/'maps/audit.json').read_text())
table={}
audit['tasks']={}
for i,(x,y,r,beta) in enumerate(specs,1):
    key=f'S{i}'
    scene='corridor' if i<4 else 'bookstore'
    path=old/bench/'maps'
    meta=yaml.safe_load((path/(scene+'_world.yaml')).read_text())
    _,dims,_,data=(path/meta['image']).read_bytes().split(b'\n',3)
    grid=np.frombuffer(data,np.uint8).reshape(*map(int,dims.split()[::-1]))[::-1]
    origin=np.array(meta['origin'][:2])
    tree=cKDTree(origin+.05*(np.argwhere(grid!=254)[:,::-1]+.5))
    if i<=2:
        q=grid[120:200,238:278]
        assert np.array_equal(q,q[::-1]) and (q[2:-2]==254).all() and (q[1]==0).all()
    goal=[x+r*math.cos(math.radians(beta)),y+r*math.sin(math.radians(beta)),0.]
    points=np.linspace([x,y],goal[:2],501)
    clearance=tree.query(points)[0]-math.hypot(.23,.2)-.05/math.sqrt(2)
    bound=float(clearance.min()-r/1000)
    print(key,goal,clearance[0],clearance[-1],bound)
    assert bound>.1
    audit['tasks'][key]={'world':dict(start_m=clearance[0],goal_m=clearance[-1],swept_lower_m=bound,**{'pass':True})}
    table[key]=dict(scene=scene,start=[x,y,0.],goal=goal,via=[],r=r,beta=beta,seeds=[741000+10*max(2,i)+j for j in [1,2,3]])
(a/'geometry.json').write_text(json.dumps(audit['tasks'],indent=2))
(a/'tasks.yaml').write_text(yaml.safe_dump(table,sort_keys=False))
for label in ['M0','M3']:
    new=b/label
    for name in ['overlay','build/install']:shutil.copytree(old/name,new/name)
    p=new/bench
    shutil.copyfile(a/'tasks.yaml',p/'config/tasks.yaml')
    audit['tasks_sha']=sha(a/'tasks.yaml')
    (p/'maps/audit.json').write_text(json.dumps(audit,indent=2))
    nav=p/'config/navigation.yaml'
    if label=='M0':
        shutil.copyfile(w/'src/tag_ch3_benchmark/config/navigation.yaml',nav)
        assert sha(nav)=='f1d5edf638534b9705b72746e1e8c9ef06092c614d3852a1fa5ee719a3c12237'
    (p/'scripts/identity.py').write_text(f"NAV_SHA = '{sha(nav)}'\nGROUP = '{label}'\n")
    subprocess.run(['patch','-p1','-i',a/'plan.patch'],cwd=p,check=True)
    rev=revision(new)
    assert rev.split(':')[1:]==ref.split(':')[1:]
    (new/'revision').write_text(rev)
