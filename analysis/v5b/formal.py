from pathlib import Path
import sys,fcntl,os,json,subprocess,time,traceback
W=Path(__file__).resolve().parents[2]
base=W/'runs/v5_joint/formal'
F=base/'frozen'
sys.path[:0]=[str(F/'src/scripts/eval49'),str(W/'analysis/v5a')]
import batch
from contracts import request,plan,validate_request,require,read
from pilot import eligible,pack,output,RUNS
from collections import Counter
def check():
    require(RUNS==base/'episodes','ROOT')
    rows=plan()
    full=[request(i,k) for i in range(1,73) for k in range(1,4)]
    for r in full: validate_request(r)
    for key in ['run_id','episode_id']:
        require(len(set(r[key] for r in full))==216,'UNIQUE')
    for j in range(0,72,4):
        b=rows[j:j+4]
        require(len({r['seed'] for r in b})==1 and len({(r['method'],r['controller']) for r in b})==4,'BLOCK')
    require(len(set(r['seed'] for r in rows))==18,'SEED')
    require(set(Counter((r['order'],r['group']) for r in rows).values())=={4,5},'ORDER')
    for bad in [dict(rows[0],seed=1),dict(rows[0],controller='M3'),dict(rows[0],run_id=352301)]:
        try: validate_request(bad)
        except ValueError:continue
        raise AssertionError('FOREIGN_REQUEST')
    return rows

def state(status,**kwargs):
    tmp=base/'.status'
    tmp.write_text(json.dumps(dict(state=status,time=time.time(),**kwargs),indent=2))
    tmp.replace(base/'batch_status.json')

def run():
    slots=check()
    for cwd,file in [(F,'SHA256SUMS'),(W,'runs/v5_joint/formal/host.sha256')]:
        subprocess.run(['sha256sum','--quiet','-c',file],cwd=cwd,check=True)
    require(slots==read(base/'plan.json'),'MANIFEST')
    batch.preflight(slots[:4])
    RUNS.mkdir(exist_ok=True)
    done=[]
    for i in range(1,73):
        for k in range(1,4):
            r=request(i,k)
            folder=RUNS/str(r['run_id'])
            state('RUNNING',completed=len(done),request=r)
            if folder.exists():
                rec=batch.replay(folder,r)
                if rec['state']=='COLD':batch.cold(folder,r)
            else:
                if i>1 or k>1:time.sleep(20)
                rec=batch.attempt(RUNS,r)
            require(not output('docker','ps','-q'),'BUSY')
            if rec['state']=='RECORDED':
                require(rec['starts']==1,'START')
                e=folder/'episode'
                ctrl=read(e/'controller.json')
                require(ctrl['actual']==ctrl['expected'],'CONTROL')
                for name in ['tf.jsonl','commands.jsonl','command_source.log','world_start_pose.json']+(['cycles.csv','throat.csv'] if r['controller']=='M3' else []):
                    require((e/name).stat().st_size>0,name)
                done.append((folder,r))
                break
            eligible(rec,folder/'episode',k)
    state('VERIFYING',completed=len(done))
    require(len(done)==72,'SLOTS')
    for folder,r in done:
        rec=batch.replay(folder,r)
        require(all(rec[key]==v for key,v in batch.evaluate(folder,r).items()),'REPLAY')
    archive=pack(RUNS,base/'episodes.zip')
    state('COMPLETE',completed=72,archive=archive)

if __name__=='__main__':
    require(sys.argv[1:]==['--authorized'],'AUTH')
    with (base/'lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        try: run()
        except Exception as exc:
            traceback.print_exc()
            state('HOLD',reason=str(exc),previous=read(base/'batch_status.json'))
            raise
