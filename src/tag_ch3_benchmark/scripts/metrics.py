"""Host-only audit of closed episodes. No ROS imports or live subscriptions."""
from collections import Counter
import json
import math
import shlex
import numpy as np
from scipy.spatial import cKDTree
import yaml
from plan import ROOT, check, sha, validate_parameters, verify_observer, verify_path, verify_pose
from lifecycle_gate_result import validate_summary


def parse(text):
    result = json.loads(text)
    json.dumps(result, allow_nan=False)
    return result


def rows(path):
    with path.open() as stream:
        return [parse(line) for line in stream]


def channels(py, cpp):
    def key(r):
        check(r['sequence'] > 0 and r['source_timestamp'] > 0, 'COMMAND_ID')
        return r['source_timestamp'], r['sequence'], r['vx'], r['wz']

    check(py and cpp and all(r['gid'] for r in cpp), 'EMPTY_COMMANDS')
    a, b = Counter(map(key, py)), Counter(map(key, cpp))
    check(max(a.values()) == max(b.values()) == 1, 'AMBIGUOUS_COMMAND')
    matched = sum((a & b).values())
    names = Counter(r['source'] for r in cpp)
    known = sum(r['source'] not in ('', 'UNKNOWN', '_NODE_NAME_UNKNOWN_') for r in cpp)
    seq = {}
    holes = 0
    for r in cpp:
        gid, n = r['gid'], r['sequence']
        if gid in seq:
            check(n > seq[gid], 'SEQUENCE_RESET')
            holes += n - seq[gid] - 1
        seq[gid] = n
    return dict(python_count=len(py), cpp_count=len(cpp), matched=matched,
                missing=len(py)-matched, extra=len(cpp)-matched, sequence_holes=holes,
                coverage=matched/len(py), attribution=known/len(cpp), sources=dict(names))


def geometry(d, xy, task):
    info = parse((d/'alignment.json').read_text())
    check(info['world_to_map'] == [0, 0, 0], 'ALIGNMENT')
    for name, h in info['files'].items():
        check(sha(d/name) == h, 'MAP_HASH')
    meta = yaml.safe_load((d/info['map_file']).read_text())
    _, dims, _, data = (d/meta['image']).read_bytes().split(b'\n', 3)
    w, h = map(int, dims.split())
    blocked = np.frombuffer(data, np.uint8).reshape(h, w)[::-1] != 254
    res = meta['resolution']
    origin = np.array(meta['origin'][:2])
    centers = origin + (np.argwhere(blocked)[:, ::-1]+.5)*res
    clearance = cKDTree(centers).query(xy)[0].min() - math.hypot(.23, .20) - res/math.sqrt(2)
    offsets = []
    if task in ('T2', 'T3'):
        for x, y in xy:
            if 1.94 <= y <= 2.06:
                i, j = np.floor(([x, y]-origin)/res).astype(int)
                check(0 <= i < w and 0 <= j < h, 'DOOR_BOUNDS')
                if not blocked[j, i]:
                    walls = np.flatnonzero(blocked[j])
                    left, right = walls[walls < i], walls[walls > i]
                    if len(left) and len(right):
                        offsets.append(abs(x-origin[0]-(left[-1]+1+right[0])*res/2))
    return dict(min_clearance_bound_m=float(clearance), door_samples=len(offsets),
                door_mean_abs_offset_m=float(np.mean(offsets)) if offsets else None)


def motion(cmd):
    v = np.array([x['vx'] for x in cmd])
    w = np.array([x['wz'] for x in cmd])
    dt = np.diff([x['source_timestamp'] for x in cmd])/1e9
    signs = np.sign(w[abs(w) >= .08])
    dead = (abs(v) < .03) & (abs(w) < .08) & ((v != 0) | (w != 0))
    return dict(deadband_count=int(dead.sum()), deadband_ratio=float(dead.mean()),
                angular_reversals=int(np.sum(np.diff(signs) != 0)),
                angular_total_variation=float(abs(np.diff(w)).sum()),
                linear_total_variation=float(abs(np.diff(v)).sum()),
                source_time_nonpositive_steps=int(sum(dt <= 0)))


def trajectory(tf):
    stamps = np.array([x['tf_ns'] for x in tf], dtype=np.int64)
    sim = np.array([x['sim_ns'] for x in tf], dtype=np.int64)
    gaps = np.diff(stamps)/1e9
    check(len(gaps) and gaps.min() >= 0 and gaps.max() < 3 and
          np.all((np.diff(sim) >= 0) & (np.diff(sim) < 3e9)) and
          np.all((sim-stamps >= -1.1e9) & (sim-stamps < 3e9)), 'TF_GAP_OR_RESET')
    periodic = [x['sim_ns'] for x in tf if x['event'] is None]
    check(len(periodic) >= 2 and periodic[-1] > periodic[0], 'TF_SAMPLES')
    xy = np.array([x['map_base'][:2] for x in tf])
    end = np.searchsorted(stamps, stamps+20000000000)
    idx = np.flatnonzero(end < len(tf))
    valid = idx[stamps[end[idx]]-stamps[idx] < 20200000000]
    valid = valid[np.r_[True, np.diff(stamps)>0][valid]]
    stalls = np.linalg.norm(xy[end[valid]]-xy[valid], axis=1) < .2
    return dict(distance_m=float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()),
                tf_max_gap_s=float(gaps.max()), tf_gap_over_1s_count=int(sum(gaps >= 1)),
                tf_max_age_s=float((sim-stamps).max()/1e9),
                tf_hz=(len(periodic)-1)*1e9/(periodic[-1]-periodic[0]),
                windows_20s=len(valid), stalled_windows=int(sum(stalls)))


def audit(d, request, rev):
    def read(name):
        return parse((d/(name+'.json')).read_text())

    ep = request['episode_id']
    check(read('request') == request and (d/'complete').read_text() == rev, 'IDENTITY')
    seed = read('seed')
    argv = shlex.split(' '.join(seed['argv']))
    check(seed['episode']==ep and argv[argv.index('--seed')+1] == str(request['seed']), 'SEED')
    world = read('world_start_pose')
    alignment = read('alignment')
    selected = parse((ROOT/'maps/audit.json').read_text())['selected'][request['scene']]
    check(world['episode_id']==alignment['episode_id']==ep and world['xy_yaw']==request['world_pose']
          and alignment['files']==selected['files'] and alignment['world_sha']==request['world_sha']
          and alignment['map_file']==request['map_file'], 'MAP_IDENTITY')
    validate_summary(d/'gate.json', ep)
    validate_parameters(read('params'))
    check(not read('cleanup')['failed'], 'CLEANUP')
    result = read('result')
    check(result == read('terminal') and result['submitted'] == 1, 'RESULT')
    uid, state = result['uuid'], result['state']
    timeout = result.get('timeout', False)
    code = {'SUCCEEDED':4, 'ABORTED':6, 'CANCELED':5}[state]
    check(bool(uid) and timeout is (code == 5), 'UNCERTAIN_TERMINAL')
    log = rows(d/'timeline.jsonl')
    def one(kind):
        x, = [r for r in log if r['kind'] == kind]
        return x
    if timeout:
        cancel = one('CANCEL_TERMINAL')
        check(one('CANCEL_REQUEST')['timeout'] and one('CANCEL_REQUEST')['uuid'] == uid
              and cancel['uuid'] == uid and cancel['cancel_ids'] == [uid]
              and cancel['return_code'] == 0 and cancel['status'] == 5, 'CANCEL_EVIDENCE')
    reaped = [x for x in log if x['kind']=='REAP']
    check({x['role'] for x in reaped} == {'observer','benchmark','command_source'}
          and all(x['empty'] and x['code'] in (0,-2,130) for x in reaped), 'REAP')
    begin, finish = one('START_ATTEMPT'), one('NAV_END')
    nav = [x for x in log if begin['t'] <= x['t'] <= finish['t']]
    check([x['uuid'] for x in nav if x['kind']=='ACCEPTED']==[uid] and
          [(x['uuid'],x['status']) for x in nav if x['kind']=='TERMINAL']==[(uid,code)],
          'NAV_CHAIN')
    tf = rows(d/'tf.jsonl')
    check(all(x['episode_id']==ep and x['frame']=='map' for x in tf), 'TF_ID')
    verify_pose(tf[0]['map_base'], request['start'])
    verify_path(read('path'), tf[0]['map_base'], request['goal'])
    start, = [i for i,x in enumerate(tf) if x['event']=='START_ATTEMPT']
    tf = tf[start:]
    check(tf[-1]['event']=='NAV_END' and tf[-1]['uuid']==uid and tf[-1]['status']==code, 'NAV_END')
    goal, last = request['goal'], tf[-1]['map_base']
    obs = d/'nav_diagnostic'
    status = read('nav_diagnostic/observer_status')
    verify_observer(status, ep)
    for name, n in status['record_counts'].items():
        check(len(rows(obs/name)) == n, 'RECORD_COUNT')
    feedback = rows(obs/'navigate_feedback.jsonl')
    check(feedback and all(x['goal_uuid']==uid for x in feedback), 'FEEDBACK')
    check(any(x['goal_uuid']==uid and x['payload']['status']==state
              for x in rows(obs/'navigate_status.jsonl')), 'STATUS')
    py = rows(d/'commands.jsonl')
    cpp = [parse(line) for line in (d/'command_source.log').read_text().splitlines()
           if line.startswith('{')]
    source = read('source_summary')
    check(source['total']==len(cpp) and source['unknown']==sum(x['source']=='UNKNOWN' for x in cpp),
          'SOURCE_SUMMARY')
    return dict(episode_id=ep, revision=rev, state=state, timeout=timeout,
                success=state=='SUCCEEDED', sim_s=(finish['sim_ns']-begin['sim_ns'])/1e9,
                nav_wall_s=(finish['t']-begin['t'])/1e9,
                session_wall_s=(log[-1]['t']-log[0]['t'])/1e9,
                position_error_m=math.dist(goal[:2], last[:2]),
                yaw_error_rad=abs(math.remainder(goal[2]-last[2], math.tau)),
                recoveries=max(x['payload']['number_of_recoveries'] for x in feedback),
                gid=channels(py, cpp), **motion(py), **trajectory(tf),
                **geometry(d, np.array([x['map_base'][:2] for x in tf]), request['task']))


if __name__ == '__main__':
    import argparse
    from pathlib import Path
    from plan import jobs
    parser = argparse.ArgumentParser()
    parser.add_argument('episode', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    r, = [j for j in jobs() if j['episode_id'] == args.episode.name]
    m = audit(args.episode, r, (args.episode/'complete').read_text())
    text = json.dumps(m, indent=2, allow_nan=False)
    with args.output.open('x') as f:
        f.write(text+'\n')
