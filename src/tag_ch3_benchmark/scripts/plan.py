"""Offline manifest and shared checks. No ROS imports."""
import hashlib
import json
import math
from pathlib import Path
import yaml

ROOT = Path(__file__).resolve().parents[1]
NAV_SHA = 'f1d5edf638534b9705b72746e1e8c9ef06092c614d3852a1fa5ee719a3c12237'
AMCL_SHA = '72e03de45d8384a0231298354a31c15c281dd96e3b860abf298e8bde15c3ced0'


def check(ok, reason):
    if not ok:
        raise ValueError(reason)


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def tasks():
    t = yaml.safe_load((ROOT/'config/tasks.yaml').read_text())
    check(list(t) == [f'T{i}' for i in range(1, 7)], 'TASKS')
    return t


def transform(pose, tf):
    x, y, a = pose
    u, v, theta = tf
    c, s = math.cos(theta), math.sin(theta)
    return [u+c*x-s*y, v+s*x+c*y, math.remainder(theta+a, math.tau)]


def jobs(root=ROOT, mode='drive'):
    check(sha(root/'config/navigation.yaml') == NAV_SHA, 'NAV_CHANGED')
    check(sha(root/'config/amcl_localization.yaml') == AMCL_SHA, 'AMCL_CHANGED')
    audit = json.loads((root/'maps/audit.json').read_text())
    check(sha(root/'config/tasks.yaml') == audit['tasks_sha'], 'TASK_CHANGED')
    table = tasks()
    result = []
    for i in range(1, 4):
        for n, (key, spec) in enumerate(table.items(), 1):
            scene = spec['scene']
            m = audit['selected'][scene]
            for name, digest in m['files'].items():
                check(sha(root/'maps'/name) == digest, 'MAP_CHANGED')
            check(audit['tasks'][key][m['kind']]['pass'], 'GEOMETRY')
            suffix = '_P2' if mode == 'probe' and key == 'T1' and i == 1 else ''
            result.append(dict(task=key, repeat=i, episode_id=f'CH3_V2_{key}_R{i}{suffix}',
                               scene=scene, seed=730000+10*n+i, world_pose=spec['start'],
                               z=0.10 if scene=='corridor' else 0.11,
                               start=transform(spec['start'], m['tf']),
                               goal=transform(spec['goal'], m['tf']),
                               map_file=m['yaml'], world_sha=m['world_sha']))
    return result


def verify_path(points, start, goal):
    check(len(points)>=2 and all(len(p)==2 and all(map(math.isfinite,p)) for p in points), 'PATH')
    check(math.dist(points[0],start[:2])<=0.15, 'PATH_START')
    limits = yaml.safe_load((ROOT/'config/navigation.yaml').read_text())
    planning = limits['planner_server']['ros__parameters']['GridBased']['tolerance']
    arrival = limits['controller_server']['ros__parameters']['general_goal_checker']['xy_goal_tolerance']
    error = math.dist(points[-1],goal[:2])
    check(error <= planning + 1e-9, f'PATH_END_OFFSET_M={error}')
    return dict(offset_m=error, planner_tolerance_m=planning, arrival_tolerance_m=arrival,
                outside_arrival_radius=error > arrival + 1e-9)


def resolve_gid(gid, publishers):
    names = [name for key,name in publishers if gid and key==gid]
    return names[0] if len(names)==1 else 'UNKNOWN'


if __name__ == '__main__':
    print(json.dumps(jobs(), indent=2, allow_nan=False))


def expected_params():
    config = yaml.safe_load((ROOT/'config/navigation.yaml').read_text())
    ctrl = config['controller_server']['ros__parameters']
    follow = ctrl['FollowPath']
    keys = ['controller_frequency','min_x_velocity_threshold','min_theta_velocity_threshold']
    values = {key:ctrl[key] for key in keys}
    for key in ('plugin','critics','time_steps','model_dt','batch_size','iteration_count',
                'vx_min','vx_max','motion_model','temperature'):
        values['FollowPath.'+key]=follow[key]
    for key in follow['critics']:
        values[f'FollowPath.{key}.cost_weight']=follow[key]['cost_weight']
    for field in ('xy_goal_tolerance','yaw_goal_tolerance'):
        values['general_goal_checker.'+field]=ctrl['general_goal_checker'][field]
    groups = {'controller_server':values,
              'velocity_smoother':{'deadband_velocity':config['velocity_smoother']['ros__parameters']['deadband_velocity']}}
    for name in ('local_costmap','global_costmap'):
        layer = config[name][name]['ros__parameters']['inflation_layer']
        groups[name+'/'+name] = {'inflation_layer.'+k:layer[k] for k in ('inflation_radius','cost_scaling_factor')}
    return groups


def validate_parameters(actual):
    expected=expected_params()
    check(actual.keys()==expected.keys(),'NODE_SET')
    for node,params in expected.items():
        for name,value in params.items():
            got=actual[node].get(name)
            ok=math.isclose(got,value,abs_tol=1e-6) if isinstance(value,float) and isinstance(got,float) else got==value
            check(ok,'PARAMETER:'+node+'.'+name)


def verify_pose(actual, expected):
    check(math.dist(actual[:2],expected[:2]) <= .10 and
          abs(math.remainder(actual[2]-expected[2],math.tau))<=.12,'INITIAL_POSE')


def terminal(code, uid, active):
    check(code in (4,5,6) and bool(active) and active==uid,'UNKNOWN_ACTION')
    return {4:'SUCCEEDED',5:'CANCELED',6:'ABORTED'}[code]


def verify_observer(state, ep):
    check(state['episode_id']==ep and state['status']=='PASS' and state['output_complete']
          and state['flush_complete'] and not state['truncated'] and not state['costmap_truncated']
          and state['dropped_count']==0,'OBSERVER')
    for key in ('odom_pose','navigate_status','velocity_upstream','velocity_collision_input'):
        check(state['record_counts'].get(key+'.jsonl',0)>0,'MISSING_'+key)


def expected_grid(pixels, meta):
    check(meta['mode'] == 'trinary' and meta['negate'] == 0 and
          meta['free_thresh'] == .25 and meta['occupied_thresh'] == .65, 'MAP_THRESHOLDS')
    check(set(pixels) <= {0, 128, 254}, 'MAP_PALETTE')
    return pixels.translate(bytes.maketrans(bytes([0, 128, 254]), bytes([100, 255, 0])))
