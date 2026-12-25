"""Passive SLAM TF and command observer; no motion or transform publisher."""
import json, signal, math, time
from pathlib import Path
import yaml, rclpy
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.srv import GetParameters
from geometry_msgs.msg import Twist
from tf2_ros import Buffer, TransformListener, TransformException
from runtime import E,save,require,read

def pose(v):
    p,q=v.transform.translation,v.transform.rotation
    return [p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]

def verify(node):
    path=Path('/opt/benchmark_ws/install/bme_ros2_navigation/share/bme_ros2_navigation/config/navigation.yaml')
    config=yaml.safe_load(path.read_text())['controller_server']['ros__parameters']
    d=config['FollowPath']
    expected={'controller_frequency':config['controller_frequency']}
    expected.update({'FollowPath.'+k:d[k] for k in ('plugin','critics','batch_size','model_dt','time_steps','vx_min')})
    for name in d['critics']:
        if 'cost_weight' in d[name]:
            expected['FollowPath.'+name+'.cost_weight']=d[name]['cost_weight']
    client=node.create_client(GetParameters,'/controller_server/get_parameters')
    require(client.wait_for_service(timeout_sec=10.),'CONTROLLER_RPC')
    future=client.call_async(GetParameters.Request(names=list(expected)))
    rclpy.spin_until_future_complete(node,future,timeout_sec=10.)
    actual=dict(zip(expected,map(parameter_value_to_python,future.result().values)))
    save('controller.json',dict(expected=expected,actual=actual))
    require(actual==expected,'CONTROLLER_MISMATCH')

def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node('joint_observer',parameter_overrides=[Parameter('use_sim_time',value=True)])
    running=True
    def stop(*args):
        nonlocal running
        running=False
    signal.signal(signal.SIGINT,stop)
    signal.signal(signal.SIGTERM,stop)
    verify(node)
    buf=Buffer()
    listener=TransformListener(buf,node)
    count=0
    def now():
        return node.get_clock().now().nanoseconds
    def command(msg,info):
        print(json.dumps(dict(sim_ns=now(),source_timestamp=info['source_timestamp'],
             sequence=info['publication_sequence_number'],vx=msg.linear.x,wz=msg.angular.z)),file=cmd)
    def tick():
        nonlocal count
        try:
            base=buf.lookup_transform('map','base_footprint',rclpy.time.Time())
            stamp=rclpy.time.Time.from_msg(base.header.stamp)
            mo=buf.lookup_transform('map','odom',stamp)
            ob=buf.lookup_transform('odom','base_footprint',stamp)
        except TransformException:
            count=0
            return
        row=dict(sim_ns=now(),tf_ns=stamp.nanoseconds,map_base=pose(base),map_odom=pose(mo),odom_base=pose(ob))
        print(json.dumps(row,allow_nan=False),file=tf)
        count+=1
        if count>=10 and not (E/'side_ready.json').exists():
            save('side_ready.json',row)
    with (E/'tf.jsonl').open('x',buffering=1) as tf,(E/'commands.jsonl').open('x',buffering=1) as cmd:
        node.create_subscription(Twist,'/cmd_vel_nav',command,qos_profile_sensor_data)
        node.create_timer(.1,tick)
        while running:
            rclpy.spin_once(node,timeout_sec=.2)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()
