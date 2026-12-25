"""One isolated V3 smoke stage. Physical retry IDs are separate from the immutable slot request."""
import fcntl
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
base = ROOT/'runs'/sys.argv[1]
formal=sys.argv[1] in ('v4b_baselines/recovery01/m4_dwb','v4b_baselines/recovery01/m5_rpp','v4a_ablation/m1','v4a_ablation/m2','v4a_ablation/m3')
if not formal and sys.argv[1] not in ("v3d_t6_diag_r3","v3d_t6_verify","v3e_t6_verify","v3f_joint_smoke") or base.resolve()!=base:
    raise SystemExit("SCOPE")
sys.path.insert(0,str(base/'overlay/src/tag_ch3_benchmark/scripts'))
import runner
from ch3_batch import OBSERVER, pack, write, admit
from metrics import audit
from plan import check, jobs, sha
from resume import attempt, cold, idle, read

def main():
    check(sys.argv[2:]==['--authorized'] and runner.OUT==base, 'SCOPE')
    diag=base.name.endswith('_r3')
    rev=runner.current_revision(OBSERVER)
    probes=jobs(mode='probe')[:6]
    joint=base.name=='v3f_joint_smoke'
    tasks=['T1','T3','T4','T6'] if joint else ['T6']
    drives=[r for r in jobs() if r['task'] in tasks and r['repeat']==1]
    check([(r['task'],r['seed']) for r in drives]==[(k,730001+10*int(k[1])) for k in tasks]
          and not (base/'drive').exists(), 'SLOT')
    if formal:
        drives=jobs()
        check(len(drives)==18 and len({r['episode_id'] for r in drives})==18,'MATRIX')
        for r in drives:
            k=f"CH3_V2_{r['task']}_R{r['repeat']}"
            ref=read(ROOT/'runs/baseline_v2b_formal/drive'/k/'request.json')
            check(dict(r,episode_id=k)==ref,'PAIR')
        check(rev==read(base/'identity.json')['revision'],'FREEZE')
    if diag:
        old=read(base/'batch_status.json')
        check(old['revision']==rev and old['state']=='HOLD' and
              old['completed']==[r['episode_id'] for r in probes[:2]] and
              old['current']==probes[2]['episode_id'],'PREFIX')
    work=base/'continuation'
    resume=base.name=='v3e_t6_verify' and work.exists()
    if resume:
        old=read(work/'batch_status.json')
        check(old['revision']==rev and old['state']=='HOLD' and old['phase']=='probe'
              and not old['recoveries'] and old['current']==probes[5]['episode_id']
              and [x['attempt'] for x in old['completed']]==[r['episode_id'] for r in probes[:5]]
              and not (work/'attempts/drive').exists(), 'PREFIX')
        prior_root=work/'attempts/probe'
        work=base/'resumed'
    work.mkdir()
    (work/'probe').mkdir()
    status=dict(pid=os.getpid(),completed=[],recoveries=[],revision=rev)
    def update(state,**fields):
        status.update(state=state,updated=time.time(),**fields)
        write(work/'batch_status.json',status)
        print(json.dumps(status),flush=True)
    try:
        runner.OUT=work
        update('RUNNING',phase='check')
        runner.run('check',None)
        for mode,slots in [('probe',probes),('drive',drives)]:
            for i,r in enumerate(slots):
                ep=r['episode_id']
                for n in (1,2,3):
                    name=attempt(ep,n)
                    update('RUNNING',phase=mode,current=name)
                    check(runner.current_revision(OBSERVER)==rev,'DRIFT')
                    prior=diag and mode=='probe' and i<3 and n==1
                    if resume and mode=='probe' and n==1:
                        folder=prior_root/ep/mode/ep
                        check(folder.exists() and (folder/'complete').exists()==(i<5),'PREFIX')
                    elif prior:
                        folder=base/mode/ep
                        check(folder.exists() and (folder/'complete').exists()==(i<2),'PREFIX')
                    else:
                        stage=work/'attempts'/mode/name
                        stage.mkdir(parents=True)
                        (stage/'preflight.json').symlink_to(work/'preflight.json')
                        if mode=='drive':
                            (stage/'probe').symlink_to(work/'probe')
                        runner.OUT=stage
                        folder=stage/mode/ep
                        start=time.monotonic()
                        try:
                            runner.run(mode,r)
                        except subprocess.CalledProcessError as e:
                            check(e.cmd[:3]==['docker','start','-a'] and e.returncode==1,'INFRA')
                        elapsed=time.monotonic()-start
                    if not (folder/'complete').exists():
                        reason=cold(folder,r,mode)
                        retry=attempt(ep,n+1)
                        status['recoveries'].append(dict(phase=mode,slot=ep,failed=name,
                            retry=retry,reason=reason,timeline=sha(folder/'timeline.jsonl')))
                        continue
                    idle(folder)
                    check((folder/'complete').read_text()==rev and read(folder/'request.json')==r and
                          not read(folder/'cleanup.json')['failed'] and read(folder/'validated.json')['status']=='PASS','RECEIPT')
                    if mode=='probe':
                        result=read(folder/'result.json')
                        check(result['state']=='PLAN_PASS' and result['submitted']==0,'PLAN')
                        (work/'probe'/ep).symlink_to(folder)
                    else:
                        m=audit(folder,r,rev)
                        admit(m)
                        check(m==audit(folder,r,rev),'METRIC_DRIFT')
                        write(folder/'metrics.json',dict(m,runner_wall_s=elapsed))
                        update('VERIFYING',drive_dir=str(folder.relative_to(base)))
                        if formal:
                            pass  # seal all drives together after recomputation
                        elif joint:
                            status.setdefault('archives',{})[ep]=pack(folder,work/(ep+'.zip'))
                        else:
                            status['archive']=pack(folder,work/'drive.zip')
                    status['completed'].append(dict(phase=mode,attempt=name,path=str(folder.relative_to(base))))
                    break
            runner.qualified(work,rev)
        check(len(status['completed'])==len(probes)+len(drives) and runner.current_revision(OBSERVER)==rev,'FINAL')
        if formal:
            from plan import validate_parameters
            trials=[]
            for slot,r in zip(status['completed'][6:],drives):
                folder=base/slot['path']
                validate_parameters(read(folder/'params.json'))
                rec=read(folder/'metrics.json')
                check(dict(audit(folder,r,rev),runner_wall_s=rec['runner_wall_s'])==rec,'RECOMPUTE')
                trials.append(rec)
            data=work/'attempts/drive'
            write(data/'summary.json',dict(trials=trials,recoveries=status['recoveries']))
            stage=work/'archive_stage'
            shutil.copytree(data,stage,ignore=lambda d,n:[x for x in n if (Path(d)/x).is_symlink()])
            status['archive']=pack(stage,work/'drive.zip')
        update('COMPLETE',current=None)
    except BaseException as exc:
        update('HOLD',error=repr(exc))
        raise

if __name__=='__main__':
    with (base/'batch.lock').open('a') as a,(base/'serial.lock').open('a') as b:
        for lock in a,b:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        main()
