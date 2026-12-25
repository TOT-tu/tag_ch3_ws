"""Host-only review of pre-start controller GetParameters DDS response loss."""
from formal import *
from audit import rows
original=batch.replay

def review(folder,r):
    e=folder/'episode'
    require(read(e/'request.json')==r,'IDENTITY')
    log=rows(e/'timeline.jsonl')
    require(not any(x['kind'] in ('START_ATTEMPT','SUBMIT') for x in log),'START')
    require(not any((e/n).exists() for n in ['actions.json','prestart_start_gate_audit.json','result.json','controller.json','side_ready.json']),'START_UNCERTAIN')
    require(not (e/'metrics/episode_boundary_events.jsonl').read_bytes().strip(),'EVENT')
    obs=read(e/'nav_diagnostic/observer_status.json')
    require(obs['output_complete'] and not obs['truncated'] and not obs['dropped_count'] and not any(p.stat().st_size for p in (e/'nav_diagnostic').glob('navigate*')),'ACTION')
    require('{"gid"' not in (e/'command_source.log').read_text(),'COMMAND')
    text=(e/'benchmark.log').read_text()
    require('failed to send response to /controller_server/get_parameters (timeout)' in text and 'Begin navigating' not in text,'RPC')
    side=(e/'side.log').read_text()
    require('future.result().values' in side and "'NoneType' object has no attribute 'values'" in side,'RPC_CAUSE')
    failure,=[x for x in log if x['kind']=='EXCEPTION']
    require(failure['message']=='EXIT_side','SIDE')
    closed=read(e/'cleanup.json')
    reaps=[x for x in log if x['kind']=='REAP']
    require(closed['failed']==['side'] and [x['role'] for x in reaps]==closed['roles'][::-1] and all(x['empty'] and x['code']==int(x['role']=='side') for x in reaps),'CLEANUP')
    cid=read(folder/'container.json')['id']
    require(read(folder/'removed.json')==dict(id=cid,status='exited') and not output('docker','ps','-aq','--filter','id='+cid) and not output('docker','ps','-q'),'REMOVE')
    return dict(request=r,state='COLD',starts=0,sha256=batch.digest(folder),error=failure,reason='GET_PARAMETERS_DDS_TIMEOUT')

if __name__=='__main__':
    require(sys.argv[1:]==['--authorized'],'AUTH')
    with (base/'lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        try:
            state('VERIFYING',completed=29)
            slots=check()
            for i in range(1,30):
                r=request(i)
                rec=original(RUNS/str(r['run_id']),r)
                if rec['state']=='COLD':
                    batch.cold(RUNS/str(r['run_id']),r)
                    r=request(i,2)
                    rec=original(RUNS/str(r['run_id']),r)
                require(rec['state']=='RECORDED' and rec['starts']==1,'HISTORY')
            r=request(30)
            record=review(RUNS/'352030',r)
            batch.write(base/'prestart352030.json',record)
            subprocess.run(['sha256sum','--quiet','-c','SHA256SUMS'],cwd=F,check=True)
            subprocess.run(['sha256sum','--quiet','-c','runs/v5_joint/formal/host.sha256'],cwd=W,check=True)
            for i in range(30,73):
                for k in range(2 if i==30 else 1,4):
                    r=request(i,k)
                    folder=RUNS/str(r['run_id'])
                    state('RUNNING',completed=i-1,request=r)
                    require(not folder.exists(),'NO_REPEAT')
                    if i>30 or k>2:time.sleep(20)
                    try: rec=batch.attempt(RUNS,r)
                    except ValueError as problem:
                        if str(problem)!='CLEANUP' or k==3: raise
                        rec=review(folder,r)
                        batch.write(base/('prestart'+folder.name+'.json'),rec)
                        continue
                    require(not output('docker','ps','-q'),'BUSY')
                    if rec['state']=='RECORDED':
                        require(rec['starts']==1,'START')
                        e=folder/'episode'
                        ctrl=read(e/'controller.json')
                        require(ctrl['actual']==ctrl['expected'],'CONTROL')
                        for name in ['tf.jsonl','commands.jsonl','command_source.log','world_start_pose.json']+(['cycles.csv','throat.csv'] if r['controller']=='M3' else []):
                            require((e/name).stat().st_size>0,name)
                        break
                    eligible(rec,folder/'episode',k)
            state('VERIFYING',completed=72)
            found=set()
            for folder in sorted(RUNS.glob('35*')):
                r=read(folder/'episode/request.json')
                validate_request(r)
                if not (folder/'receipt.json').exists():
                    require(review(folder,r)==read(base/('prestart'+folder.name+'.json')),'COLD')
                    continue
                rec=original(folder,r)
                if rec['state']=='COLD':
                    batch.cold(folder,r)
                    continue
                require(r['slot'] not in found and all(rec[key]==v for key,v in batch.evaluate(folder,r).items()),'REPLAY')
                found.add(r['slot'])
            require(len(found)==72,'SLOTS')
            state('COMPLETE',completed=72,archive=pack(RUNS,base/'episodes.zip'))
        except Exception as exc:
            traceback.print_exc()
            state('HOLD',reason=str(exc),previous=read(base/'batch_status.json'))
            raise
