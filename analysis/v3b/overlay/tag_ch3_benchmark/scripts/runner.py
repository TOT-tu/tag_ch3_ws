"""Host launcher. One container per task. No automatic retries."""
import argparse
import fcntl
import json
import os
import shutil
import time
import subprocess as sp
from pathlib import Path
from plan import ROOT, check, jobs, sha

IMAGE='sha256:8a4fb7bc31bc7ea81893e34e5d979acd02bf8f220ed95f17c56500242c2a1e59'
OUT=ROOT.parents[2]
INSTALL=OUT/"build/install"
SETUP="""set -e
source /opt/ros/jazzy/setup.bash
source /opt/benchmark_ws/install/setup.bash
source /work/install/local_setup.bash
export PYTHONDONTWRITEBYTECODE=1
"""


def output(*cmd):
    return sp.check_output(cmd,text=True,timeout=30).strip()


def fingerprint():
    import hashlib
    return hashlib.sha256(json.dumps({str(p.relative_to(ROOT)):sha(p) for p in sorted(ROOT.rglob('*'))
          if p.is_file() and '__pycache__' not in p.parts},sort_keys=True).encode()).hexdigest()


def current_revision(observer):
    return fingerprint()+":"+sha(observer)+":"+sha(INSTALL/"tag_ch3_mppi_critics/lib/libtag_ch3_mppi_critics.so")


def qualified(base,revision):
    for r in jobs(mode='probe')[:6]:
        d=base/'probe'/r['episode_id']
        check((d/'complete').read_text()==revision and json.loads((d/'request.json').read_bytes())==r
              and json.loads((d/'result.json').read_bytes())['state']=='PLAN_PASS','PROBE_REQUIRED')


def preflight(mode, flags, identity, cache):
    if mode == 'check':
        cache.unlink(missing_ok=True)
        sp.run(['docker', 'run', '--rm', *flags, IMAGE, 'bash', '-c', SETUP +
                'glxinfo -B && python3 -B -c "import rclpy, run_p2p, nav2_msgs"'],
               timeout=60, check=True)
        cache.write_text(json.dumps(dict(identity=identity, started=time.monotonic())))
        print('PREFLIGHT_PASS')
        return
    check(cache.is_file(), 'CHECK_REQUIRED')
    saved = json.loads(cache.read_bytes())
    check(saved['identity'] == identity and 0 <= time.monotonic()-saved['started'] < 12*3600,
          'PREFLIGHT_EXPIRED_OR_CHANGED')


def foreign_batch():
    # Match the executable script basename, not ch3_batch.py or a shell argument.
    pattern = r'^([^ ]*/)?python3(\.[0-9]+)?( +-[^ ]+)* +([^ ]*/)?batch\.py +run( |$)'
    return sp.run(['pgrep', '-f', pattern]).returncode != 1


def run(mode, r):
    check(os.getuid()==1000 and os.environ.get('DISPLAY')==':0','DESKTOP')
    auth=Path(os.environ['XAUTHORITY'])
    check(auth.is_file() and shutil.disk_usage(ROOT).free>10*2**30,'RESOURCE')
    output('xdpyinfo')
    check(not output('docker','ps','-q') and not foreign_batch(), 'BUSY')
    observer = ROOT.parents[1]/'.tmp/build/command_source'
    check(observer.is_file() and os.access(observer,os.X_OK),'BUILD_OBSERVER')
    rev = current_revision(observer)
    if mode=='drive':
        qualified(OUT,rev)
    flags=['--pull=never','--network','bridge','--shm-size','1g','--runtime','runc',
           '-e','ROS_DOMAIN_ID=224','-e','DISPLAY=:0','-e','XAUTHORITY=/tmp/xauth',
           '-e','LIBGL_ALWAYS_SOFTWARE=0','-e','QT_X11_NO_MITSHM=1',
           '-e','FASTRTPS_DEFAULT_PROFILES_FILE=/bench/config/fastdds_udp.xml',
           '-v',f'{auth}:/tmp/xauth:ro','-v','/tmp/.X11-unix:/tmp/.X11-unix:rw',
           '-v',f'{ROOT}:/bench:ro','-w','/bench/scripts']
    flags.extend(["-v",f"{INSTALL}:/work/install:ro"])
    flags.extend(['-v',f'{observer}:/command_source:ro'])
    identity = dict(image=IMAGE, revision=rev, uid=os.getuid(), display=os.environ['DISPLAY'],
                    session=os.getenv('XDG_SESSION_ID'), boot=Path('/proc/sys/kernel/random/boot_id').read_text(),
                    auth=str(auth), auth_mtime=auth.stat().st_mtime_ns,
                    display_inode=Path('/tmp/.X11-unix/X0').stat().st_ino)
    preflight(mode, flags, identity, OUT/'preflight.json')
    if mode == 'check':
        return
    d=OUT/mode/r['episode_id']
    d.mkdir(parents=True,exist_ok=False)
    (d/'mode').write_text(mode)
    (d/'request.json').write_text(json.dumps(r))
    cid=output('docker','create',*flags,'-v',f'{d}:/episode:rw',IMAGE,'bash','-c',
               SETUP+'exec python3 -Bu run_p2p.py')
    try:
        (d/'cid').write_text(cid)
        with (d/'container.log').open('xb') as log:
            sp.run(['docker','start','-a',cid],stdout=log,stderr=sp.STDOUT,timeout=1100,check=True)
        check(output('docker','inspect','-f','{{.State.Status}} {{.State.ExitCode}}',cid)=='exited 0','EXIT')
    finally:
        if output('docker','inspect','-f','{{.State.Status}}',cid) in ('created','exited'):
            sp.run(['docker','rm',cid],check=True)
        else:
            raise RuntimeError('CONTAINER_HOLD:'+cid)
    result=json.loads((d/'result.json').read_bytes())
    check(not json.loads((d/'cleanup.json').read_bytes())['failed'] and current_revision(observer) == rev,'CLEANUP_OR_DRIFT')
    check(result['state'] in (['PLAN_PASS'] if mode=='probe' else ['SUCCEEDED','ABORTED','CANCELED']),'RESULT')
    (d/'complete').write_text(rev)
    print(result)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('mode',choices=['check','probe','drive'])
    p.add_argument('task',nargs='?',choices=['T'+str(i) for i in range(1,7)])
    p.add_argument('--repeat',type=int,choices=[1,2,3],default=1)
    p.add_argument('--authorized',action='store_true')
    a=p.parse_args()
    check(a.authorized and (a.mode=='drive' or a.repeat==1),'AUTHORIZATION_OR_REPEAT')
    check((a.mode=='check') == (a.task is None),'TASK_REQUIRED_ONLY_FOR_EPISODE')
    jobs_to_run = jobs(mode=a.mode)
    r = None
    if a.task:
        r, = [x for x in jobs_to_run if x['task']==a.task and x['repeat']==a.repeat]
    OUT.mkdir(parents=True, exist_ok=True)
    check(OUT.resolve()==OUT,"OUTPUT_LINK")
    with (OUT/'batch.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        run(a.mode,r)
