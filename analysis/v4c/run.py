"""V4C only. Host stages use frozen V4A gates. Container drains status after NAV_END."""
import fcntl,json,math,os,sys,subprocess,time,shutil,yaml
from pathlib import Path

def drain(path,uid):
    start=time.monotonic()
    deadline=start+2.
    while True:
        if path.exists():
            for line in path.read_bytes().splitlines(keepends=True):
                if not line.endswith(b'\n'):continue
                x=json.loads(line)
                if x['goal_uuid']==uid and x['payload']['status'] in ('SUCCEEDED','ABORTED','CANCELED'):
                    return dict(uuid=uid,observed=x['payload']['status'],elapsed=time.monotonic()-start)
        remaining=deadline-time.monotonic()
        if remaining<=0:return dict(uuid=uid,observed=None,elapsed=time.monotonic()-start)
        time.sleep(min(.02,remaining))

def endpoints(node, compatible):
    found={}
    for key in ('status','feedback'):
        topic='/navigate_to_pose/_action/'+key
        for sub in node.get_subscriptions_info_by_topic(topic):
            if sub.node_name!='tag_ch2_nav_stall_observer' or sub.node_namespace!='/':
                continue
            for pub in node.get_publishers_info_by_topic(topic):
                if (pub.node_name=='bt_navigator' and pub.topic_type==sub.topic_type
                        and compatible(pub.qos_profile,sub.qos_profile)):
                    found[key]=[bytes(x.endpoint_gid).hex() for x in (pub,sub)]
    return found

def observer_gate(client,save):
    from rclpy.qos import qos_check_compatible, QoSCompatibility
    start=time.monotonic()
    since=start
    last={}
    def ready():
        nonlocal since,last
        now=time.monotonic()
        current=endpoints(client.node,lambda p,s:qos_check_compatible(p,s)[0]!=QoSCompatibility.ERROR)
        if last!=current:
            since,last=now,current
        return len(current)==2 and now-since>=.8
    passed=False
    try:
        client.wait(ready,15,'OBSERVER_ACTION_DISCOVERY')
        passed=True
    finally:
        save('observer_match.json',dict(passed=passed,endpoints=last,elapsed=time.monotonic()-start,
                                       stable_s=time.monotonic()-since,monotonic_ns=time.monotonic_ns()))

def container():
    sys.path.insert(0,'/bench/scripts')
    import rclpy
    from rclpy.parameter import Parameter
    from run_p2p import Client,evaluate
    from session import Session,E,save
    from plan import jobs,check
    r=json.loads((E/'request.json').read_bytes())
    check((E/'mode').read_text()=='drive' and r in jobs()[:18],'SLOT')
    session=Session(r)
    try:
        session.start(True)
        rclpy.init(args=[])
        node=rclpy.create_node('ch3_p2p',parameter_overrides=[Parameter('use_sim_time',value=True)])
        try:
            client=Client(session,node)
            observer_gate(client,save)
            result=evaluate(client,r,True)
            client.file.close()
            session.alive()
            save('terminal.json',result)
            save('drain.json',drain(E/'nav_diagnostic/navigate_status.jsonl',result['uuid']))
        finally:
            node.destroy_node()
            rclpy.shutdown()
    finally:
        session.close()
    save('result.json',result)

if __name__=='__main__' and sys.argv[1:]==['--inside']:
    container()
    raise SystemExit

import numpy as np
a=Path(__file__).resolve().parent
w=a.parents[1]
b=w/'runs/v4c'
group=sys.argv[2] if len(sys.argv)>2 and sys.argv[1] in ('--unit','--verify') else 'M0'
assert group in ('M0','M3')
base=b/group
sys.path[:0]=[str(base/'overlay/src/tag_ch3_benchmark/scripts'),str(w/'host')]
import runner,metrics
from ch3_batch import pack,write,admit,OBSERVER
from plan import check,sha,jobs,validate_parameters
from metrics import rows,parse
from resume import attempt,cold,idle,read
frozen=read(a/'frozen.json')
rev=frozen['revisions'][group]
def check_lock():
    check(sha(a/'frozen.json')==(b/'freeze.sha256').read_text().split()[0],'LOCK')
    check(runner.current_revision(OBSERVER)==rev,'DRIFT')
    runner.qualified(base,rev)
    check(sha(a/'run.py')==(b/'gate.sha256').read_text().split()[0],'ENTRY')

def launch(stage,r):
    # Same flags, installation and preflight cache as V4A runner.
    auth=Path(os.environ['XAUTHORITY'])
    check(os.getuid()==1000 and os.environ.get('DISPLAY')==':0' and auth.is_file(),'DESKTOP')
    check(shutil.disk_usage(base).free>10*2**30,'DISK')
    runner.output('xdpyinfo')
    check(not runner.output('docker','ps','-q') and not runner.foreign_batch(),'BUSY')
    identity=dict(image=runner.IMAGE,revision=rev,uid=os.getuid(),display=os.environ['DISPLAY'],
        session=os.getenv('XDG_SESSION_ID'),boot=Path('/proc/sys/kernel/random/boot_id').read_text(),
        auth=str(auth),auth_mtime=auth.stat().st_mtime_ns,display_inode=Path('/tmp/.X11-unix/X0').stat().st_ino)
    runner.preflight('drive',[],identity,base/'preflight.json')
    d=stage/'drive'/r['episode_id']
    d.mkdir(parents=True)
    (d/'mode').write_text('drive')
    (d/'request.json').write_text(json.dumps(r))
    flags=['--pull=never','--network','bridge','--shm-size','1g','--runtime','runc',
           '-e','ROS_DOMAIN_ID=224','-e','DISPLAY=:0','-e','XAUTHORITY=/tmp/xauth',
           '-e','LIBGL_ALWAYS_SOFTWARE=0','-e','QT_X11_NO_MITSHM=1',
           '-e','FASTRTPS_DEFAULT_PROFILES_FILE=/bench/config/fastdds_udp.xml',
           '-v',f'{auth}:/tmp/xauth:ro','-v','/tmp/.X11-unix:/tmp/.X11-unix:rw',
           '-v',f'{runner.ROOT}:/bench:ro','-w','/bench/scripts',
           '-v',f'{runner.INSTALL}:/work/install:ro','-v',f'{OBSERVER}:/command_source:ro',
           '-v',f'{a}/run.py:/v4c.py:ro','-v',f'{d}:/episode:rw']
    cid=runner.output('docker','create',*flags,runner.IMAGE,'bash','-c',runner.SETUP+'exec python3 -Bu /v4c.py --inside')
    try:
        (d/'cid').write_text(cid)
        with (d/'container.log').open('xb') as log:
            subprocess.run(['docker','start','-a',cid],stdout=log,stderr=subprocess.STDOUT,timeout=1100,check=True)
        check(runner.output('docker','inspect','-f','{{.State.Status}} {{.State.ExitCode}}',cid)=='exited 0','EXIT')
    finally:
        check(runner.output('docker','inspect','-f','{{.State.Status}}',cid) in ('exited','created'),'CONTAINER_HOLD')
        subprocess.run(['docker','rm',cid],check=True)
    check_lock()
    check(not read(d/'cleanup.json')['failed'] and read(d/'result.json')['state'] in ('SUCCEEDED','ABORTED','CANCELED'),'CLEANUP')
    (d/'complete').write_text(rev)

def status_check(events,uid,state):
    check(events and all(x['goal_uuid']==uid and x['payload']['status']==x['event_type'] for x in events),'FOREIGN_STATUS')
    values=[x['event_type'] for x in events]
    check(all(v in ('ACCEPTED','EXECUTING','CANCELING',state) for v in values),'CONFLICT')
    check(state not in values or values[-1]==state,'ORDER')
    return state in values

def warn(d,r):
    # Called only after the standard audit has passed every check up to STATUS.
    result=read(d/'terminal.json')
    uid,state=result['uuid'],result['state']
    code={'ABORTED':6,'SUCCEEDED':4}[state]
    text=(d/'benchmark.log').read_text()
    outcomes=[s for s in text.splitlines() if '[bt_navigator]:' in s and ('Goal failed' in s or 'Goal succeeded' in s)]
    check(len(outcomes)==1 and ('Goal failed' if code==6 else 'Goal succeeded') in outcomes[0],'NAV_LOG')
    obs=d/'nav_diagnostic'
    check(any(x['event_type']=='EXECUTING' for x in rows(obs/'navigate_status.jsonl')),'NO_EXEC')
    log=rows(d/'timeline.jsonl')
    begin,=[x for x in log if x['kind']=='START_ATTEMPT']
    end,=[x for x in log if x['kind']=='NAV_END']
    tf=rows(d/'tf.jsonl')
    tf=tf[next(i for i,x in enumerate(tf) if x['event']=='START_ATTEMPT'):]
    check(tf[-1]['event']=='NAV_END' and tf[-1]['uuid']==uid and tf[-1]['status']==code,'TF')
    goal,last=r['goal'],tf[-1]['map_base']
    py=rows(d/'commands.jsonl')
    cpp=[parse(s) for s in (d/'command_source.log').read_text().splitlines() if s.startswith('{')]
    check(read(d/'source_summary.json')==dict(total=len(cpp),unknown=0),'SOURCE')
    return dict(episode_id=r['episode_id'],revision=rev,state=state,success=code==4,timeout=False,
        warning='STATUS_MISSING_4WAY_CONFIRMED',uuid=uid,nav_log=outcomes[0],
        sim_s=(end['sim_ns']-begin['sim_ns'])/1e9,nav_wall_s=(end['t']-begin['t'])/1e9,
        session_wall_s=(log[-1]['t']-log[0]['t'])/1e9,position_error_m=math.dist(goal[:2],last[:2]),
        yaw_error_rad=abs(math.remainder(goal[2]-last[2],math.tau)),
        recoveries=max(v['payload']['number_of_recoveries'] for v in rows(obs/'navigate_feedback.jsonl')),
        gid=metrics.channels(py,cpp),**metrics.motion(py),**metrics.trajectory(tf),
        **metrics.geometry(d,np.array([x['map_base'][:2] for x in tf]),r['task']))

def audit(d,r):
    idle(d)
    check(read(d/'validated.json')['status']=='PASS','GATE')
    validate_parameters(read(d/'params.json'))
    result=read(d/'result.json')
    obs=read(d/'nav_diagnostic/observer_status.json')
    check(obs['invalid_message_count']==0 and obs['shutdown_observed'],'INVALID_OBSERVER')
    reap=[x for x in rows(d/'timeline.jsonl') if x['kind']=='REAP' and x['role']=='observer']
    check(len(reap)==1 and reap[0]['empty'] and reap[0]['code']==0,'OBSERVER_EXIT')
    seen=status_check(rows(d/'nav_diagnostic/navigate_status.jsonl'),result['uuid'],result['state'])
    try:m=metrics.audit(d,r,rev)
    except ValueError as exc:
        if str(exc)!='STATUS' or seen:raise
        m=warn(d,r)
    admit(m)
    g=m['gid']
    check(g['coverage']==g['attribution']==1 and not g['extra'] and not g['sequence_holes'],'GID')
    return m
def unit(i,verify):
    check_lock()
    r=jobs()[i]
    ep=r['episode_id']
    check(i<18 and r['seed']==frozen['tasks'][r['task']]['seeds'][r['repeat']-1],'SEED')
    records=b/'review'
    records.mkdir(exist_ok=True)
    path=records/(ep+'.json')
    if not verify:
        check(not path.exists() and not list((base/'attempts').glob(ep+'*')),'NO_REPEAT')
        for n in range(1,4):
            stage=base/'attempts'/attempt(ep,n)
            d=stage/'drive'/ep
            start=time.monotonic()
            try:launch(stage,r)
            except subprocess.CalledProcessError as exc:
                check(exc.cmd[:3]==['docker','start','-a'] and exc.returncode==1,'INFRA')
                check(not any(x['kind']=='REAP' and x['role']=='observer' and x['code'] for x in rows(d/'timeline.jsonl')),'OBSERVER')
                reason=cold(d,r,'drive')
                write(stage/'cold.json',dict(name=stage.name,reason=reason))
                check(n<3,'COLD_LIMIT')
                continue
            elapsed=time.monotonic()-start
            break
    else:
        d,=[q.parent for q in (base/'attempts').glob(ep+'*/drive/'+ep+'/complete')]
        elapsed=read(d/'metrics.json')['runner_wall_s'] if (d/'metrics.json').exists() else None
    m=audit(d,r)
    if path.exists():
        check(read(path)['metrics']==m,'DRIFT')
    else:
        if (d/'metrics.json').exists():check(dict(m,runner_wall_s=elapsed)==read(d/'metrics.json'),'ORIGINAL')
        write(path,dict(folder=str(d.relative_to(b)),request=r,metrics=m,runner_wall_s=elapsed))
    print(ep,m['state'],m['sim_s'],m.get('warning','PASS'),flush=True)

def batch():
    plan=frozen['order']
    check(len(plan)==len({tuple(x) for x in plan})==36 and plan[7]==['M0',3],'ORDER')
    def update(state,**fields):write(b/'batch_status.json',dict(pid=os.getpid(),time=time.time(),state=state,**fields))
    completed=0
    try:
        check(plan[10:12]==[['M3',5],['M0',5]] and read(b/'hold11.json')['completed']==10,'HOLD11')
        subprocess.run(['sha256sum','--quiet','-c',b/'prior11.sha256'],check=True,cwd=b)
        eligible=plan[:10]+plan[11:]
        for verify,slots in [(True,plan[:10]),(False,plan[11:]),(True,eligible)]:
            for m,i in slots:
                update('VERIFYING' if verify else 'RUNNING',completed=completed,current=[m,i])
                subprocess.run([sys.executable,'-Bu',a/'run.py','--verify' if verify else '--unit',m,str(i),'--authorized'],check=True)
                if slots is not eligible:completed+=1
        subprocess.run(['sha256sum','--quiet','-c',b/'original.sha256'],check=True)
        subprocess.run(['sha256sum','--quiet','-c',b/'prior11.sha256'],check=True,cwd=b)
        stage=b/'archive'
        for m in ('M0','M3'):
            shutil.copytree(b/m/'attempts',stage/m,ignore=lambda d,n:[x for x in n if (Path(d)/x).is_symlink()])
        shutil.copytree(b/'review',stage/'review')
        for path in (a/'frozen.json',b/'freeze.sha256',b/'hold8.json',b/'serial.log',b/'resume.sha256',b/'run8.py',b/'hold11.json',b/'prior11.sha256',b/'gate.sha256',a/'run.py'):
            shutil.copyfile(path,stage/path.name)
        update('COMPLETE',completed=completed,excluded=['M3_S6_R1'],archive=pack(stage,b/'v4c.zip'))
    except BaseException as exc:
        update('HOLD',completed=completed,current=[m,i],error=repr(exc))
        raise
if __name__=='__main__':
    check(sys.argv[-1]=='--authorized','AUTH')
    if sys.argv[1] in ('--verify','--unit'):unit(int(sys.argv[3]),sys.argv[1]=='--verify')
    else:
        check(sys.argv[1:]==['--resume','--authorized'],'SCOPE')
        with (b/'lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            batch()
