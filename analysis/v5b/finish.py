"""V5B continuation, immutable original 37 slots and bounded pre-start retries."""
import sys
from pathlib import Path
hot=Path(__file__).resolve().parents[2]/'runs/v5_joint/formal/hot'
sys.path.insert(0,str(hot/'src/scripts/eval49'))
import batch,contracts,transport,outcome
from resume import review
from formal import (base,F,check,state,request,validate_request,read,require,output,RUNS,
                    pack,subprocess,time,traceback,fcntl,eligible)
from audit import rows

def verify_freeze():
    require(transport.H==hot and contracts.D==hot/'src/scripts/eval49','HOT_PATH')
    for folder,name in [(hot,'SHA256SUMS'),(F,'SHA256SUMS'),(base.parents[2],'runs/v5_joint/formal/host.sha256'),
                        (base.parents[2],'runs/v5_joint/formal/hot_host.sha256')]:
        subprocess.run(['sha256sum','--quiet','-c',name],cwd=folder,check=True)
    require(check()==read(base/'plan.json'),'PLAN')
    require(request(38,4)['run_id']==352338,'RECOVERY_ID')

def verify_all(expected):
    finished=set()
    seen=set()
    for folder in sorted(RUNS.glob('35*')):
        r=read(folder/'episode/request.json')
        validate_request(r)
        slot=r['slot']
        require(slot not in finished and str(r['run_id'])==folder.name,'DUPLICATE')
        seen.add(r['run_id'])
        if not (folder/'receipt.json').exists():
            require(r['run_id'] in (352030,352238),'NO_RECEIPT')
            record=review(folder,r)
            path=base/('prestart'+folder.name+'.json')
            if not path.exists() and folder.name=='352238':batch.write(path,record)
            require(record==read(path),'SIDE_COLD')
            continue
        rec=batch.replay(folder,r)
        if rec['state']=='COLD':
            batch.cold(folder,r)
            continue
        require(rec['starts']==1 and rec['state']=='RECORDED','STARTS')
        if expected==72: require(all(rec[k]==v for k,v in batch.evaluate(folder,r).items()),'REPLAY')
        finished.add(slot)
    require(finished==set(range(352001,352001+expected)),'COUNT')
    if expected==37:require(seen-finished=={352113,352130,352038,352138,352238},'CHECKPOINT')
    print('verified',expected,flush=True)

def run():
    verify_freeze()
    verify_all(37)
    batch.preflight(check()[36:40])
    for i in range(38,73):
        for k in range(4 if i==38 else 1,5):
            r=request(i,k)
            state('RUNNING',completed=i-1,request=r)
            folder=RUNS/str(r['run_id'])
            require(not folder.exists(),'REPEAT')
            if i>38:time.sleep(20)
            rec=batch.attempt(RUNS,r)
            require(not output('docker','ps','-q'),'BUSY')
            e=folder/'episode'
            if rec['state']=='COLD':
                require(k<4,'COLD_LIMIT')
                eligible(rec,e,k-1)
                continue
            require(rec['state']=='RECORDED' and rec['starts']==1,'START')
            ctrl=read(e/'controller.json')
            queries=rows(e/'parameter_attempts.jsonl')
            require(ctrl['actual']==ctrl['expected'] and len(queries)<=4 and queries[-1]['result']=='PASS','CTRL')
            for name in ['tf.jsonl','world_start_pose.json','commands.jsonl','command_source.log']+(['throat.csv','cycles.csv'] if r['controller']=='M3' else []):
                require((e/name).stat().st_size>0,name)
            break
    state('VERIFYING',completed=72)
    verify_freeze()
    verify_all(72)
    state('COMPLETE',completed=72,archive=pack(RUNS,base/'episodes.zip'))

if __name__=='__main__':
    require(sys.argv[1:]==['--authorized'],'AUTH')
    with (base/'lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        try:
            state('VERIFYING',completed=37)
            run()
        except Exception as exc:
            traceback.print_exc()
            state('HOLD',reason=str(exc),previous=read(base/'batch_status.json'))
            raise
