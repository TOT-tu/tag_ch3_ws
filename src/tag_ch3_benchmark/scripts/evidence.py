"""Read-only fixed-map and planar TF evidence. No TF broadcaster."""
import json
import math
import time
from shutil import copyfile
from plan import ROOT, check


def alignment(directory, r):
    maps = ROOT / 'maps'
    m = json.loads((maps / 'audit.json').read_bytes())['selected'][r['scene']]
    check(m['kind'] == 'world' and m['tf'] == [0, 0, 0] and
          m['yaml'] == r['map_file'] and m['world_sha'] == r['world_sha']
          and r['world_pose'] == r['start'], 'WORLD_ALIGNMENT')
    for name in m['files']:
        check(name == name.split('/')[-1] and not (directory/name).exists(), 'MAP_FILE')
        copyfile(maps/name, directory/name)
    for name, data in [
        ('world_start_pose', dict(frame='world', xy_yaw=r['world_pose'], z=r['z'],
                                  source='configured_spawn', recorded_epoch_ns=time.time_ns())),
        ('alignment', dict(world_to_map=m['tf'], reason='fixed world collision projection',
                           phase='fixed_map_no_exploration', map_file=m['yaml'],
                           files=m['files'], world_sha=m['world_sha']))]:
        with (directory / (name+'.json')).open('x') as f:
            json.dump(dict(episode_id=r['episode_id'], **data), f, allow_nan=False)


def planar(t):
    p, q = t.transform.translation, t.transform.rotation
    return [p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))]


class Track:
    def __init__(self, directory, request):
        self.r = request
        self.path = directory/'tf.jsonl'
        self.path.touch(exist_ok=False)
        self.last = None
        self.count = 0
        self.last_now = None

    def record(self, now, stamp, chain, event=None, **fields):
        if self.last_now is not None:
            check(0 <= now-self.last_now < 3000000000, 'TF_CLOCK_GAP_OR_RESET')
        self.last_now = now
        limit = 3000000000 if self.last is not None and event not in ('POSE_CHECK', 'START_ATTEMPT', 'NAV_REQUEST') else 1000000000
        check(stamp > 0 and -1100000000 <= now-stamp < limit, 'STALE_TF')
        if self.last is not None:
            check(0 <= stamp-self.last < 3000000000, 'TF_GAP_OR_RESET')
            if stamp == self.last and not event and now-stamp < 1000000000:
                return
        row = dict(episode_id=self.r['episode_id'], sim_ns=now, tf_ns=stamp,
                   age_ns=now-stamp, event=event, frame='map', source='TF_ESTIMATE',
                   goal=self.r['goal'], **chain, **fields)
        with self.path.open('a') as f:
            print(json.dumps(row, allow_nan=False), file=f)
        self.count += int(stamp != self.last)
        self.last = stamp
