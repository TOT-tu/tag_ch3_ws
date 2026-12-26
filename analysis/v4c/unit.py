"""One isolated V4C job, using V4A host gates and the unchanged frozen evaluation chain."""
import sys,time,subprocess,json
from pathlib import Path
root=Path(__file__).resolve().parents[2]
if len(sys.argv)!=5 or sys.argv[1] not in ['M0','M3'] or sys.argv[4]!='--authorized':raise SystemExit('SCOPE')
group,phase,idx=sys.argv[1:4]
base=root/'runs/v4c'/group
sys.path[:0]=[str(base/'overlay/src/tag_ch3_benchmark/scripts'),str(root/'host')]
import runner
from ch3_batch import OBSERVER,pack,write,admit
from metrics import audit,rows
from plan import jobs,check,validate_parameters
from resume import attempt,cold,idle,read
rev=(base/'revision').read_text()
check(runner.current_revision(OBSERVER)==rev,'REVISION')
if phase=='check':
    (base/'probe').mkdir()
    runner.run('check',None)
    raise SystemExit
mode='probe' if phase=='probe' else 'drive'
r=jobs(mode=mode)[int(idx)]
ep=r['episode_id']
check(phase.upper() in ep,'SLOT')
for n in range(1,4):
    name=attempt(ep,n)
    stage=base/'attempts'/name
    stage.mkdir(parents=True)
    (stage/'preflight.json').symlink_to(base/'preflight.json')
    if mode=='drive':(stage/'probe').symlink_to(base/'probe')
    runner.OUT=stage
    d=stage/mode/ep
    t=time.monotonic()
    try:runner.run(mode,r)
    except subprocess.CalledProcessError as exc:
        check(exc.cmd[:3]==['docker','start','-a'] and exc.returncode==1,'INFRA')
        reason=cold(d,r,mode)
        write(stage/'cold.json',dict(name=name,reason=reason))
        check(n<3,'COLD_LIMIT')
        continue
    elapsed=time.monotonic()-t
    idle(d)
    check((d/'complete').read_text()==rev and read(d/'request.json')==r and not read(d/'cleanup.json')['failed'] and read(d/'validated.json')['status']=='PASS','RECEIPT')
    check(all(x['empty'] and (x['role']!='observer' or x['code']==0) for x in rows(d/'timeline.jsonl') if x['kind']=='REAP'),'EXIT')
    validate_parameters(read(d/'params.json'))
    if mode=='probe':
        res=read(d/'result.json')
        check(res['state']=='PLAN_PASS' and res['submitted']==0 and not res['path_check']['outside_arrival_radius'],'PLAN')
        (base/'probe'/ep).symlink_to(d)
    else:
        m=audit(d,r,rev)
        admit(m)
        g=m['gid']
        check(g['coverage']==g['attribution']==1 and not g['extra'] and not g['sequence_holes'],'GID')
        check(m==audit(d,r,rev),'RECOMPUTE')
        write(d/'metrics.json',dict(m,runner_wall_s=elapsed))
    write(base/(ep+'.json'),dict(folder=str(d.relative_to(base)),request=r,attempt=n))
    break
