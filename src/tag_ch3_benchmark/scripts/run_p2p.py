"""Jazzy container entry. Exactly one planning probe or one pre-qualified task."""
import json
import math
from evidence import Track, planar
import time
import yaml
from plan import (ROOT, jobs, expected_grid, check, expected_params, validate_parameters, verify_pose,
                  verify_path, resolve_gid, terminal)
from session import E, Session, save, trace


def evaluate(client, r, drive):
    """No navigation in probe mode or after a failed gate."""
    client.ready()
    validate_parameters(client.readback())
    start=client.pose()
    verify_pose(start,r['start'])
    path=client.plan()
    offset = verify_path(path,start,r['goal'])
    client.ready()
    verify_pose(client.pose(),r['start'])
    if not drive:
        return dict(state='PLAN_PASS',points=len(path),submitted=0, path_check=offset)
    uid,status,active=client.navigate()
    return dict(state=terminal(status,uid,active),uuid=uid,submitted=1,timeout=client.timed_out is True, path_check=offset)


class Client:
    def __init__(self,session,node):
        import rclpy
        from tf2_ros import Buffer,TransformListener
        from rclpy.action import ActionClient
        from nav2_msgs.action import ComputePathToPose, NavigateToPose
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import OccupancyGrid,Odometry
        from sensor_msgs.msg import LaserScan
        from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
        from action_msgs.msg import GoalStatusArray
        self.session,self.node,self.ros=session,node,rclpy
        self.buf=Buffer()
        self.listener=TransformListener(self.buf,node)
        self.track = Track(E, session.r)
        self.recording = False
        self.timer = node.create_timer(0.1, lambda: self.sample())
        self.plan_client=ActionClient(node,ComputePathToPose,'compute_path_to_pose')
        self.nav_client=ActionClient(node,NavigateToPose,'navigate_to_pose')
        self.stamps={}
        self.sources=[]
        self.status={}
        self.active=None
        self.refreshed=0
        self.file=(E/'commands.jsonl').open('x',buffering=1)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid,'/map',self.map_received,qos)
        for topic,kind in [('/scan',LaserScan),('/odom',Odometry),
                           ('/local_costmap/costmap',OccupancyGrid),('/global_costmap/costmap',OccupancyGrid)]:
            def bind(name):
                def cb(msg):
                    if (not hasattr(msg,'data') or len(msg.data)>0) and (not hasattr(msg,'ranges') or len(msg.ranges)>0):
                        stamp=msg.header.stamp
                        self.stamps[name]=(time.monotonic(),stamp.sec+stamp.nanosec*1e-9)
                return cb
            node.create_subscription(kind,topic,bind(topic),qos_profile_sensor_data)
        self.refresh_sources()
        node.create_subscription(Twist,'/cmd_vel_nav',self.command,qos_profile_sensor_data)
        node.create_subscription(GoalStatusArray,'/navigate_to_pose/_action/status',self.statuses,qos)

    def statuses(self,msg):
        for s in msg.status_list:
            self.status[bytes(s.goal_info.goal_id.uuid).hex()]=s.status

    def map_received(self,msg):
        meta=yaml.safe_load((ROOT/'maps'/self.session.r['map_file']).read_text())
        pgm=(ROOT/'maps'/meta['image']).read_bytes()
        magic,dims,maximum,data=pgm.split(b'\n',3)
        w,h=map(int,dims.split())
        check(magic==b'P5' and maximum==b'255' and len(data)==w*h,'PGM')
        expected=b''.join(data[y*w:(y+1)*w] for y in reversed(range(h)))
        occupancy = expected_grid(expected, meta)
        check(msg.header.frame_id=='map' and (w,h)==(msg.info.width,msg.info.height)
              and abs(msg.info.resolution-.05)<1e-6 and msg.data.tobytes()==occupancy
              and math.dist([msg.info.origin.position.x,msg.info.origin.position.y],meta['origin'][:2])<1e-5
              and abs(msg.info.origin.orientation.w)>0.999999,'MAP_READBACK')
        self.stamps['map']=True

    def refresh_sources(self):
        endpoints = self.node.get_publishers_info_by_topic('/cmd_vel_nav')
        self.sources = [(bytes(x.endpoint_gid).hex(), x.node_name) for x in endpoints]
        self.refreshed = time.monotonic()

    def command(self, msg, info):
        # Jazzy only provides timestamps and sequence numbers here.
        gid = bytes(info.get('publisher_gid') or b'').hex()
        if gid and resolve_gid(gid, self.sources) == 'UNKNOWN':
            self.refresh_sources()
        print(json.dumps(dict(wall_ns=time.monotonic_ns(),sim_ns=self.node.get_clock().now().nanoseconds,
              source_timestamp=info.get('source_timestamp'),sequence=info.get('publication_sequence_number'),
              gid=gid,source=resolve_gid(gid,self.sources),vx=msg.linear.x,wz=msg.angular.z)),file=self.file)

    def wait(self,predicate,timeout,reason):
        deadline=time.monotonic()+timeout
        while not predicate():
            self.session.alive()
            check(time.monotonic()<deadline,reason)
            if time.monotonic()>self.refreshed+1:
                self.refresh_sources()
            self.ros.spin_once(self.node,timeout_sec=.05)

    def ready(self):
        obs=E/'nav_diagnostic/observer_ready.json'
        begin=time.monotonic()
        def fresh():
            if not any(line.startswith("COMMAND_SOURCE_READY ") for line in
                       (E/"command_source.log").read_text().splitlines()):
                return False
            if 'observer' in self.session.groups:
                if not obs.exists():
                    return False
                v=json.loads(obs.read_bytes())
                if not (v['episode_id']==self.session.ep and v['ready'] and v['clock_ready'] and v['odometry_ready']):
                    return False
            now=self.node.get_clock().now().nanoseconds/1e9
            return (len(self.stamps)==5 and self.stamps.get('map') and now>0 and
                    all(a>begin and time.monotonic()-a<2 and -.2<=now-b<2
                        for a,b in (self.stamps[k] for k in self.stamps if k!='map'))
                    and self.buf.can_transform('map','base_footprint',self.ros.time.Time())
                    and self.plan_client.server_is_ready() and self.nav_client.server_is_ready())
        self.wait(fresh,60,'READINESS')
        if not self.recording:
            self.sample('READY')
            self.recording = True
            self.wait(lambda: self.track.count >= 2, 3, 'TF_NOT_ADVANCING')
        check(not self.status,'PRESTART_ACTION')
        self.session.alive()

    def sample(self, event=None, **fields):
        if not self.recording and event is None:
            return
        now = self.node.get_clock().now().nanoseconds
        t = self.buf.lookup_transform('map', 'base_footprint', self.ros.time.Time())
        at = self.ros.time.Time.from_msg(t.header.stamp)
        chain = dict(map_base=planar(t),
                     map_odom=planar(self.buf.lookup_transform('map', 'odom', at)),
                     odom_base=planar(self.buf.lookup_transform('odom', 'base_footprint', at)))
        self.track.record(now, at.nanoseconds, chain, event, **fields)
        return chain['map_base']

    def pose(self):
        return self.sample('POSE_CHECK')

    def readback(self):
        from rcl_interfaces.srv import GetParameters
        from rclpy.parameter import parameter_value_to_python
        out={}
        for name,params in expected_params().items():
            c=self.node.create_client(GetParameters,'/'+name+'/get_parameters')
            self.wait(c.service_is_ready,10,'PARAM_SERVICE')
            f=c.call_async(GetParameters.Request(names=list(params)))
            self.wait(f.done,5,'PARAM_RESPONSE')
            out[name]={k:parameter_value_to_python(v) for k,v in zip(params,f.result().values)}
        save('params.json',out)
        return out

    def goal(self):
        from geometry_msgs.msg import PoseStamped
        g=PoseStamped()
        g.header.frame_id='map'
        g.header.stamp=self.node.get_clock().now().to_msg()
        g.pose.position.x,g.pose.position.y,a=self.session.r['goal']
        g.pose.orientation.w=math.cos(a/2)
        g.pose.orientation.z=math.sin(a/2)
        return g

    def action(self,client,request,timeout):
        self.timed_out = False
        phase = 'PLAN' if client is self.plan_client else 'NAV'
        self.sample(phase + '_REQUEST')
        fut=client.send_goal_async(request)
        self.wait(fut.done,10,'GOAL_REPLY')
        self.active=fut.result()
        check(self.active.accepted,'REJECTED')
        uid=bytes(self.active.goal_id.uuid).hex()
        trace('ACCEPTED',uuid=uid)
        future=self.active.get_result_async()
        try:
            self.sample(phase + '_ACCEPTED', uuid=uid)
            self.wait(future.done,timeout,'ACTION_TIMEOUT')
        except Exception as exc:
            timeout_hit = phase == 'NAV' and isinstance(exc, ValueError) and str(exc) == 'ACTION_TIMEOUT'
            if future.done():
                raise
            if not timeout_hit:
                self.timer.cancel()
            trace('CANCEL_REQUEST', uuid=uid, timeout=timeout_hit)
            cancel = self.active.cancel_goal_async()
            self.wait(lambda: cancel.done() and future.done(), 12, 'UNCERTAIN_TERMINAL')
            reply = cancel.result()
            ids = [bytes(g.goal_id.uuid).hex() for g in reply.goals_canceling]
            status = future.result().status
            trace('CANCEL_TERMINAL', uuid=uid, status=status, cancel_ids=ids,
                  return_code=reply.return_code)
            if not timeout_hit:
                raise
            check(reply.return_code == 0 and ids == [uid] and status == 5, 'UNCERTAIN_TERMINAL')
            self.timed_out = True
        result=future.result()
        self.sample(phase + '_TERMINAL', uuid=uid, status=result.status)
        trace('TERMINAL',uuid=uid,status=result.status)
        return uid,result

    def plan(self):
        from nav2_msgs.action import ComputePathToPose
        goal=ComputePathToPose.Goal(goal=self.goal(),planner_id='GridBased',use_start=False)
        _,result=self.action(self.plan_client,goal,30)
        path=result.result.path
        check(result.status==4 and path.header.frame_id=='map','PLANNING_FAILED')
        xy=[[p.pose.position.x,p.pose.position.y] for p in path.poses]
        save('path.json',xy)
        return xy

    def navigate(self):
        from nav2_msgs.action import NavigateToPose
        self.sample('START_ATTEMPT')
        trace('START_ATTEMPT',sim_ns=self.node.get_clock().now().nanoseconds)
        uid,result=self.action(self.nav_client,NavigateToPose.Goal(pose=self.goal()),600)
        self.wait(lambda:self.status.get(uid)==result.status,5,'TERMINAL_STATUS')
        check(len(self.status)==1,'ACTION_COUNT')
        self.sample('NAV_END', uuid=uid, status=result.status)
        trace('NAV_END',sim_ns=self.node.get_clock().now().nanoseconds)
        return uid,result.status,next(iter(self.status))


def main():
    import rclpy
    from rclpy.parameter import Parameter
    r=json.loads((E/'request.json').read_bytes())
    mode=(E/'mode').read_text().strip()
    check(mode in ('probe','drive'),'MODE')
    check(r in jobs(mode=mode),'SLOT')
    session=Session(r)
    try:
        session.start(mode=='drive')
        rclpy.init(args=[])
        node=rclpy.create_node('ch3_p2p',parameter_overrides=[Parameter('use_sim_time',value=True)])
        try:
            client=Client(session,node)
            result=evaluate(client,r,mode=='drive')
            client.file.close()
            session.alive()
            save('terminal.json',result)
        finally:
            node.destroy_node()
            rclpy.shutdown()
    finally:
        session.close()
    save('result.json',result)


if __name__=='__main__':
    main()
