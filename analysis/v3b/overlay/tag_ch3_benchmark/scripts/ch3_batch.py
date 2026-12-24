"""One-shot serial phases. A HOLD never authorizes a repeat."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
import zipfile

from metrics import audit, parse
from plan import ROOT, check, jobs, sha
from runner import OUT, current_revision, qualified

OBSERVER = ROOT.parents[1]/'.tmp/build/command_source'


def write(path, obj):
    text = json.dumps(obj, indent=2, allow_nan=False)
    tmp = path.with_suffix('.tmp')
    tmp.write_text(text+'\n')
    tmp.replace(path)


def pack(base, dest):
    paths = sorted(p for p in base.rglob('*') if p.is_file())
    check(paths and not any(p.is_symlink() for p in base.rglob('*')), 'ARCHIVE_INPUT')
    sums = {p.relative_to(base).as_posix(): sha(p) for p in paths}
    with (base/'SHA256SUMS').open('x') as f:
        for name, digest in sums.items():
            print(digest, ' '+name, file=f)
    sums['SHA256SUMS'] = sha(base/'SHA256SUMS')
    with zipfile.ZipFile(dest, 'x', zipfile.ZIP_DEFLATED, compresslevel=3) as z:
        for name in sums:
            z.write(base/name, name)
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp, zipfile.ZipFile(dest) as z:
        check(sorted(z.namelist()) == sorted(sums), 'ZIP_SET')
        z.extractall(tmp)
        for name, digest in sums.items():
            check(sha(Path(tmp)/name) == digest == sha(base/name), 'ZIP_HASH')
    return dict(files=len(sums), sha256=sha(dest))


def invoke(mode, r, log):
    cmd = [sys.executable, '-B', str(ROOT/'scripts/runner.py'), mode]
    if r:
        cmd += [r['task'], '--repeat', str(r['repeat'])]
    subprocess.run(cmd + ['--authorized'], check=True, stdout=log, stderr=subprocess.STDOUT)


def admit(m):
    check(m['state'] in ('SUCCEEDED', 'ABORTED', 'CANCELED') and
          (m['state']=='CANCELED') == m['timeout'], 'UNCERTAIN_TERMINAL')
    g = m['gid']
    check(g['python_count'] > 0 and g['cpp_count'] > 0
          and g['coverage'] >= 0.99 and g['attribution'] >= 0.99
          and g['sequence_holes'] <= max(2, int(0.01 * g['python_count'])),
          'COMMAND_LOSS')


def batch(mode, base=OUT):
    check(mode in ('probe','drive'), 'MODE')
    base.mkdir(parents=True, exist_ok=True)
    check(base.resolve()==base, 'OUTPUT_LINK')
    with (base/'serial.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        work = base/mode
        check(not work.exists(), 'EXISTING_PHASE_HOLD')
        with (base/(mode+'.log')).open('x', buffering=1) as log:
            execute(mode, base, log)


def execute(mode, base, log):
    status = dict(pid=os.getpid(), phase=mode, completed=[], started=time.time())
    def update(state, **kwargs):
        status.update(state=state, updated=time.time(), **kwargs)
        write(base/'batch_status.json', status)
        print(json.dumps(status), file=log, flush=True)

    try:
        rev = current_revision(OBSERVER)
        update('RUNNING', revision=rev, current='check')
        check(shutil.disk_usage(base).free > 10*2**30, 'DISK')
        invoke('check', None, log)
        manifest = jobs(mode=mode)
        if mode=="drive":
            manifest=[r for r in manifest if r["repeat"]==1 and r["task"] in ("T1","T3","T4","T6")]
            check([r["task"] for r in manifest]==["T1","T3","T4","T6"], "SMOKE_SCOPE")
        if mode=='probe':
            manifest = manifest[:6]
        else:
            qualified(base, rev)
        summary = []
        for r in manifest:
            ep = r['episode_id']
            d = base/mode/ep
            update('RUNNING', current=ep)
            check(not d.exists() and current_revision(OBSERVER)==rev, 'SLOT_OR_DRIFT')
            started = time.monotonic()
            invoke(mode, r, log)
            elapsed = time.monotonic()-started
            check((d/'complete').read_text()==rev, 'REVISION')
            if mode=='drive':
                m = audit(d, r, rev)
                m['runner_wall_s'] = elapsed
                write(d/'metrics.json', m)
                admit(m)
                summary.append(m)
            status['completed'].append(ep)
            update('RUNNING', last=parse((d/'result.json').read_text())['state'])
        qualified(base, rev)
        check(current_revision(OBSERVER)==rev, 'DRIFT')
        if mode=='drive':
            update('VERIFYING', current='archive')
            for r, m in zip(manifest, summary):
                d = base/mode/r['episode_id']
                check(audit(d, r, rev) == {k:v for k,v in m.items() if k!='runner_wall_s'}
                      and parse((d/'metrics.json').read_text()) == m, 'METRIC_DRIFT')
            write(base/mode/'summary.json', dict(
                episodes=len(summary), success_rate=sum(m['success'] for m in summary)/len(summary),
                trials=summary))
            required = 2*sum(p.stat().st_size for p in (base/mode).rglob('*') if p.is_file())
            check(shutil.disk_usage(base).free > required + 2**30, 'ARCHIVE_DISK')
            status['archive'] = pack(base/mode, base/'drive.zip')
        update('COMPLETE', current=None)
    except BaseException as exc:
        update('HOLD', error=repr(exc))
        raise


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=['probe','drive'])
    parser.add_argument('--authorized', action='store_true', required=True)
    batch(parser.parse_args().mode)
