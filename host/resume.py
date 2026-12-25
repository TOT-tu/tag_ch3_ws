"""Bounded host recovery. The benchmark tree and its fingerprint stay immutable."""
import argparse
import fcntl
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/tag_ch3_benchmark/scripts'))
import runner
from ch3_batch import OBSERVER, admit, pack, write
from metrics import audit, parse, rows
from plan import check, jobs, sha

BASE = runner.OUT
DRIVE = BASE/'drive'


def read(p):
    return parse(p.read_text())


def idle(d):
    cid = (d/'cid').read_text().strip()
    check(re.fullmatch('[0-9a-f]{64}', cid), 'CID')
    check(not runner.output('docker', 'ps', '-q') and
          not runner.output('docker', 'ps', '-aq', '--filter', 'id='+cid), 'CONTAINER')
    check(shutil.disk_usage(d).free > 10*2**30, 'DISK')


def startup_fatal(bench, deadline):
    """Only the image publisher teardown after its own shutdown signal is benign."""
    if 'Failed to create controller' in bench or 'Could not load library' in bench:
        return True
    signals = {}
    for line in bench.splitlines():
        sig = re.fullmatch(r'\[(image_bridge-\d+)\] \[INFO\] \[([\d.]+)\] \[rclcpp\]: signal_handler\(SIGINT/SIGTERM\)',line)
        if sig and float(sig[2]) > deadline:
            signals[sig[1]] = float(sig[2])
        if '[FATAL]' in line:
            hit = re.fullmatch(r'\[(image_bridge-\d+)\] \[FATAL\] \[([\d.]+)\] \[ros_gz_image\]: Call to publish\(\) on an invalid image_transport::Publisher',line)
            if not hit or not signals.get(hit[1],float('inf')) < float(hit[2]):
                return True
    return False


def cold(d, r, mode=None):
    v3d = mode is not None
    mode = mode or 'drive'
    check(read(d/'request.json') == r and mode in ('probe','drive') and (d/'mode').read_text()==mode, 'REQUEST')
    tl = rows(d/'timeline.jsonl')
    check(tl and tl[0]['kind']=='LAUNCH', 'TIMELINE')
    check(not any(x['kind'] in ('PLAN_REQUEST','NAV_REQUEST','START_ATTEMPT','ACCEPTED','TERMINAL','NAV_END',
                                'CANCEL_REQUEST','CANCEL_TERMINAL') for x in tl), 'ACTION')
    check(not any((d/name).exists() for name in ('params.json','path.json','terminal.json',
                                                  'result.json','metrics.json','complete')), 'ADVANCED')
    if (d/'tf.jsonl').exists():
        check(not rows(d/'tf.jsonl'), 'TF_STARTED')
    clean = read(d/'cleanup.json')
    roles = [x['role'] for x in tl if x['kind']=='LAUNCH']
    reap = [x for x in tl if x['kind']=='REAP']
    check(roles == clean['roles'] and 'benchmark' in roles and
          sorted(x['role'] for x in reap)==sorted(roles) and
          all(x['empty'] is True for x in reap), 'NOT_DRAINED')
    for x in reap:
        if x['code'] == -15 and x['role']=='benchmark':
            check(any(y['kind']=='AFTER' and y.get('role')=='benchmark' and
                      y.get('action')=='SIGTERM' and y.get('result')=='SENT' for y in tl),
                  'UNCONTROLLED_TERM')
        else:
            check(x['code'] in (0,-2,130), 'BAD_EXIT')
    check(clean['failed'] in ([], [['benchmark',"ValueError('CLEANUP')"]]), 'CLEANUP')
    gate = read(d/'gate.json')
    log = (d/'container.log').read_text()
    bench = (d/'benchmark.log').read_text()
    check(gate['run_id']==r['episode_id'] and gate['mode']=='persistent', 'GATE_ID')
    check(not re.search(r'MAP_READBACK|PARAMETER:|PARAM_SERVICE|No space left|Disk quota|'
                        r'Will not support aliasing|RCLInvalidROSArgsError|Failed to parse global arguments|Failed to load map|Error loading map|InvalidParameter|MAP_CHANGED|NAV_CHANGED',
                        log+bench, re.I), 'CONFIG_OR_DISK')
    if gate['status']=='FAIL':
        rounds = gate['rounds']
        check('persistent_lifecycle_gate.py' in log and 'CalledProcessError' in log and
              gate['phase_results'].get('INITIAL_WAIT') is False and rounds and
              all(x['phase']=='INITIAL_WAIT' and not x['passed'] for x in rounds)
              and gate['ended_wall_time']-rounds[0]['recorded_wall_time'] >= 175
              and (v3d or ('failed to send response' in bench and 'timeout' in bench))
              and not startup_fatal(bench,gate['ended_wall_time'] if v3d else float('inf')), 'NOT_COLD')
        reason = 'DDS_INITIAL_WAIT' if 'failed to send response' in bench else 'LIFECYCLE_TIMEOUT'
    else:
        check(gate['status']=='PASS' and 'ValueError: READINESS' in log and
              (d/'tf.jsonl').is_file() and not (d/'commands.jsonl').stat().st_size, 'NOT_COLD')
        reason = 'READINESS'
    idle(d)
    return reason


def attempt(ep, n):
    check(n in (1,2,3), 'RECOVERY_EXHAUSTED')
    return ep if n==1 else f'{ep}_P{n}'


def launch(r, name):
    ep = r['episode_id']
    dest = DRIVE/name
    check(not dest.exists(), 'DUPLICATE')
    if ep==name:
        runner.run('drive', r)
        return
    stage = BASE/'attempts'/name
    stage.mkdir(parents=True, exist_ok=False)
    for item in ['probe','preflight.json']:
        (stage/item).symlink_to(BASE/item)
    runner.OUT = stage
    try:
        runner.run('drive', r)
    finally:
        runner.OUT = BASE
        new = stage/'drive'/ep
        if new.exists():
            check(not dest.exists(), 'DUPLICATE')
            new.rename(dest)


def receipt(d, r, rev, elapsed=None):
    m = audit(d,r,rev)
    admit(m)
    path = d/'metrics.json'
    if elapsed is not None:
        check(not path.exists(), 'METRICS_EXISTS')
        write(path, dict(m, runner_wall_s=elapsed))
    stored = read(path)
    wall = stored.pop('runner_wall_s')
    check(stored==m and wall>0, 'METRIC_DRIFT')
    idle(d)
    return dict(m, runner_wall_s=wall, attempt_id=d.name)


def resume():
    path = BASE/'batch_status.json'
    old = read(path)
    check(old['phase']=='drive' and old['state']=='HOLD', 'NOT_HELD')
    rev = old['revision']
    manifest = jobs()
    ids = [r['episode_id'] for r in manifest]
    prefix = old['completed']
    check(ids[:len(prefix)]==prefix and old['current'].split('_P')[0]==ids[len(prefix)], 'PREFIX')
    snapshot = DRIVE/('hold_'+str(time.time_ns())+'.json')
    shutil.copyfile(path, snapshot)
    status = dict(phase='drive', pid=os.getpid(), started=old['started'], revision=rev,
                  completed=[], recoveries=[], host_commit=runner.output('git','rev-parse','HEAD'))

    def update(state, **fields):
        status.update(state=state, updated=time.time(), **fields)
        write(path,status)
        print(status,flush=True)

    try:
        update('RUNNING', current='VERIFY_PREFIX')
        check(runner.current_revision(OBSERVER)==rev,'DRIFT')
        runner.qualified(BASE,rev)
        summary = []
        for i,r in enumerate(manifest):
            ep = r['episode_id']
            for n in range(1,4):
                name = attempt(ep,n)
                d = DRIVE/name
                update('RUNNING',current=name)
                check(runner.current_revision(OBSERVER)==rev, 'DRIFT')
                elapsed = None
                if not d.exists():
                    check(i>=len(prefix) and name!=old['current'], 'MISSING_HISTORY')
                    if i==len(prefix):
                        check(any(x['failed']==old['current'] for x in status['recoveries']), 'NO_RECOVERY')
                    start = time.monotonic()
                    try:
                        launch(r,name)
                    except subprocess.CalledProcessError as exc:
                        check(exc.cmd[:3]==['docker','start','-a'] and exc.returncode==1,'INFRA')
                    else:
                        elapsed = time.monotonic()-start
                if (d/'complete').exists():
                    check(i<len(prefix) or elapsed is not None, 'UNEXPECTED_HISTORY')
                    m = receipt(d,r,rev,elapsed)
                    summary.append(m)
                    status['completed'].append(ep)
                    update('RUNNING',last=m['state'])
                    break
                reason = cold(d,r)
                retry = attempt(ep,n+1)
                status['recoveries'].append(dict(slot=ep, failed=name, retry=retry,
                    reason=reason, revision=rev, timeline_sha256=sha(d/'timeline.jsonl')))
                update('RUNNING',current=retry)
        update('VERIFYING', current='archive')
        check(len(summary)==len(set(ids))==18 and runner.current_revision(OBSERVER)==rev,'BATCH')
        for m,r in zip(summary,manifest):
            check(receipt(DRIVE/m['attempt_id'],r,rev)==m,'DRIFT')
        check(not (DRIVE/'summary.json').exists(), 'ARCHIVE_EXISTS')
        write(DRIVE/'summary.json',dict(episodes=18,success_rate=sum(m['success'] for m in summary)/18,
              trials=summary,recoveries=status['recoveries'],host_commit=status['host_commit']))
        check(shutil.disk_usage(BASE).free > 2*sum(p.stat().st_size for p in DRIVE.rglob('*')
              if p.is_file())+2**30,'DISK')
        archive = pack(DRIVE,BASE/'drive.zip')
        update('COMPLETE',current=None,archive=archive)
    except BaseException as exc:
        update('HOLD',error=repr(exc))
        raise


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--authorized',required=True,action='store_true')
    parser.parse_args()
    with (BASE/'serial.lock').open('a') as a, (BASE/'batch.lock').open('a') as b:
        for lock in (a,b):
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        resume()
