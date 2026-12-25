import os,time,subprocess,traceback
from joint import *
from contracts import request
from ch3_batch import pack
from transport import RUNS,output
base=RUNS.parent
def eligible(record,e,k):
    require(record['state']=='COLD' and record['starts']==0 and k<3,'COLD_LIMIT')
    log=rows(e/'timeline.jsonl')
    require(not any(x['kind'] in ('START_ATTEMPT','SUBMIT') for x in log),'START')
    reaps=[x for x in log if x['kind']=='REAP']
    require(reaps and all(x['empty'] for x in reaps),'RESIDUAL')
    msg=record['error']['message']
    text=(e/'benchmark.log').read_text(errors='replace')
    require(not any(x in text for x in ['failed to parse','InvalidParameter','Failed to parse','Failed to load library']),'FATAL')
    closing=False
    for line in text.splitlines():
        if 'user interrupted with ctrl-c (SIGINT)' in line: closing=True
        if 'process has died' in line: require(closing and 'exit code -2,' in line,'CHILD_EXIT')
    require('persistent_lifecycle_gate.py' in msg or 'e1_runtime_readiness.py' in msg or msg=='MULTIPLE_RPC_FAILURES','NOT_TIMEOUT')

def run():
    subprocess.run(['sha256sum','--quiet','-c','SHA256SUMS'],cwd=B,check=True)
    summary=[]
    for i in range(1,5):
        for k in range(1,4):
            r=request(i,k)
            batch.status(base,state='RUNNING',request=r)
            folder=RUNS/str(r['run_id'])
            if folder.exists():
                record=batch.replay(folder,r)
                if record['state']=='COLD': batch.cold(folder,r)
            else:
                record=batch.attempt(RUNS,r)
            require(not output('docker','ps','-q'),'BUSY')
            if record['state']=='RECORDED':
                summary.append((folder,r))
                break
            eligible(record,folder/'episode',k)
            time.sleep(20)
        if i<4: time.sleep(20)
    for folder,r in summary:
        receipt=batch.replay(folder,r)
        require(all(receipt[key]==v for key,v in batch.evaluate(folder,r).items()),'REPLAY')
    archive=pack(RUNS,base/'pilot.zip')
    batch.status(base,state='COMPLETE',archive=archive)

if __name__=='__main__':
    try: run()
    except Exception as exc:
        traceback.print_exc()
        batch.status(base,state='HOLD',reason=str(exc),previous=read(base/'status.json') if (base/'status.json').exists() else None)
        raise
