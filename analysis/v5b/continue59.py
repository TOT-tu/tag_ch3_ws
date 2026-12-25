"""Keep the frozen RPC admission decision. Recover only verified pre-start response loss."""
from finish import *
from audit import rows

def allow_cold(rec,e,k):
    msg=rec['error']['message']
    if msg=='NON_READ_RPC_ERROR':
        errors=[x for x in (e/'benchmark.log').read_text().splitlines() if 'rmw_response.cpp' in x]
        require(len(errors)==1 and 'failed to send response to /controller_server/get_parameters (timeout)' in errors[0],'RPC')
        ctrl=read(e/'controller.json')
        q=rows(e/'parameter_attempts.jsonl')
        require(ctrl['actual']==ctrl['expected'] and q[-1]['result']=='PASS' and any(x['result']=='TIMEOUT' for x in q),'PARAMS')
        require(not output('docker','ps','-q') and not read(e/'cleanup.json')['failed'],'CLEANUP')
        require(k<4 and rec['starts']==0 and rec['state']=='COLD','LIMIT')
        batch.cold(e.parent,rec['request'])
    else:
        eligible(rec,e,k-1)

def proceed():
    verify_freeze()
    for i in range(1,73):
        for k in range(1,4+int(i>=38)):
            r=request(i,k)
            folder=RUNS/str(r['run_id'])
            if folder.exists():
                if folder.name in ('352030','352238'):
                    require(review(folder,r)==read(base/('prestart'+folder.name+'.json')),'HISTORY')
                    continue
                rec=batch.replay(folder,r)
                if rec['state']=='COLD':batch.cold(folder,r)
            else:
                require(i>=59 and r['run_id']!=352059,'HISTORY')
                state('RUNNING',completed=i-1,request=r)
                time.sleep(20)
                rec=batch.attempt(RUNS,r)
            require(not output('docker','ps','-q'),'BUSY')
            e=folder/'episode'
            if rec['state']=='COLD':
                if i>=59:allow_cold(rec,e,k)
                continue
            require(rec['state']=='RECORDED' and rec['starts']==1,'START')
            ctrl=read(e/'controller.json')
            require(ctrl['actual']==ctrl['expected'],'PARAMS')
            if i>=38:require(rows(e/'parameter_attempts.jsonl')[-1]['result']=='PASS','QUERY')
            for name in ['tf.jsonl','commands.jsonl','command_source.log','world_start_pose.json']+(['cycles.csv','throat.csv'] if r['controller']=='M3' else []):
                require((e/name).stat().st_size>0,name)
            break
        else:raise ValueError('COLD_LIMIT')
    state('VERIFYING',completed=72)
    verify_freeze()
    verify_all(72)
    state('COMPLETE',completed=72,archive=pack(RUNS,base/'episodes.zip'))

if __name__=='__main__':
    require(sys.argv[1:]==['--authorized'],'AUTH')
    with (base/'lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        try:
            state('VERIFYING',completed=58)
            proceed()
        except Exception as exc:
            traceback.print_exc()
            state('HOLD',reason=str(exc),previous=read(base/'batch_status.json'))
            raise
