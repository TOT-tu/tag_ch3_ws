"""Single Gazebo launch/observer ownership in a future isolated Jazzy container."""
import json
import shlex
import subprocess
import time
from pathlib import Path
import yaml
from plan import ROOT, sha, check, verify_observer
from lifecycle_gate_result import validate_summary
import runtime_guards as guards

E = Path('/episode')
TOOLS = ROOT/'scripts'


def save(name,obj):
    with (E/name).open('x') as f:
        json.dump(obj,f,indent=2,allow_nan=False)


def trace(kind,**data):
    with (E/'timeline.jsonl').open('a') as f:
        print(json.dumps(dict(kind=kind,t=time.monotonic_ns(),**data)),file=f)


class Session:
    def __init__(self,r):
        self.r=r
        self.ep=r['episode_id']
        self.groups={}

    def launch(self,key,*argv):
        trace('LAUNCH',role=key,argv=list(map(str,argv)))
        with (E/(key+'.log')).open('xb') as f:
            proc=subprocess.Popen(argv,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        ident=guards.capture_group(proc.pid)
        self.groups[key]=(proc,ident)
        save(key+'.identity.json',ident)
        return str(proc.pid)

    def alive(self):
        check(not (E/'early_gazebo_exit').exists(),'GAZEBO_EXIT')
        for role,(proc,_) in self.groups.items():
            check(proc.poll() is None,'EXIT_'+role)

    def start(self,drive):
        r=self.r
        world='/opt/benchmark_ws/simulation/worlds/{0}/{0}.world'.format(r['scene'])
        check(sha(Path(world))==r['world_sha'],'WORLD')
        from evidence import alignment
        alignment(E, r)
        cfg=yaml.safe_load((ROOT/'config/amcl_localization.yaml').read_text())
        x,y,yaw=r['start']
        cfg['amcl']['ros__parameters']['initial_pose'].update(x=x,y=y,yaw=yaw)
        with (E/'amcl.yaml').open('x') as f:
            yaml.safe_dump(cfg,f)
        x,y,yaw=r['world_pose']
        pid=self.launch('benchmark','ros2','launch',ROOT/'launch/point_navigation.launch.py',
                        'world:='+r['scene'],f'x:={x}',f'y:={y}',f'z:={r["z"]}',f'yaw:={yaw}',
                        'rviz:=false','use_sim_time:=true')
        summary=E/'gate.json'
        subprocess.run(['python3',TOOLS/'persistent_lifecycle_gate.py','--run-id',self.ep,
                        '--benchmark-pid',pid,'--benchmark-pgid',pid,'--output',E/'gate.jsonl',
                        '--summary',summary],check=True,timeout=222)
        save('validated.json',validate_summary(summary,self.ep))
        seed=json.loads((E/'seed.json').read_bytes())
        argv=shlex.split(' '.join(seed['argv']))
        check(seed['episode']==self.ep and argv[2:10]==['sim',world,'-s','-r','-v','-v1','--seed',str(r['seed'])],'SEED')
        if drive:
            self.launch('command_source','/command_source','--ros-args','-p','use_sim_time:=true',
                        '--log-level','error')
            obs=TOOLS/'nav_stall_observer.py'
            self.launch('observer','python3',obs,'--output',E/'nav_diagnostic','--run-id',self.ep,
                        '--episode-id',self.ep,'--source-revision',sha(obs),
                        '--config',TOOLS/'nav_stall_observer_bookstore_velocity_v1.json')
        self.alive()

    def close(self):
        failures=[]
        for role,(proc,identity) in reversed(self.groups.items()):
            try:
                if role=='benchmark':
                    save('closing.json',dict(wall_ns=time.time_ns()))
                ok=guards.bounded_terminate(identity,8.,owned_benchmark=role=='benchmark',
                    trace=lambda event,**data:trace(event,role=role,**data))
                code=proc.wait(timeout=4)
                trace('REAP',role=role,code=code,empty=ok)
                check(ok and code in (0,-2,130),'CLEANUP')
            except Exception as exc:
                failures.append([role,repr(exc)])
        save('cleanup.json',dict(failed=failures,roles=list(self.groups)))
        check(not failures,'CLEANUP_FAILED')
        if 'observer' in self.groups:
            rows = (E/"command_source.log").read_text().splitlines()
            samples = [json.loads(row) for row in rows if row.startswith("{")]
            check(samples and all(x["gid"] for x in samples), "MISSING_COMMAND_SOURCE")
            save("source_summary.json", dict(total=len(samples), unknown=sum(x["source"]=="UNKNOWN" for x in samples)))
            verify_observer(json.loads((E/'nav_diagnostic/observer_status.json').read_bytes()),self.ep)
