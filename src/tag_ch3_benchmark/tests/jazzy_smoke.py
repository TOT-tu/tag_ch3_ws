"""Isolated DDS loopback only. Never attach to navigation."""
import io
import json
import os
import signal
import subprocess
import time
import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data
from run_p2p import Client

assert os.environ['ROS_DOMAIN_ID']=='219'
rclpy.init()
client=Client.__new__(Client)
client.node=rclpy.create_node('offline_observer')
client.file=io.StringIO()
nodes=[rclpy.create_node(x) for x in ('controller_server','behavior_server')]
pubs=[n.create_publisher(Twist,'/cmd_vel_nav',10) for n in nodes]
client.refresh_sources()
sub=client.node.create_subscription(Twist,'/cmd_vel_nav',client.command,qos_profile_sensor_data)
with open('/tmp/commands','w+') as f:
    proc=subprocess.Popen(['/command_source'],stdout=f,stderr=subprocess.STDOUT)
    try:
        until=time.monotonic()+8
        while min(p.get_subscription_count() for p in pubs)<2 or b"COMMAND_SOURCE_READY " not in os.pread(f.fileno(),4096,0):
            assert time.monotonic()<until, os.pread(f.fileno(),4096,0)
            rclpy.spin_once(client.node,timeout_sec=.05)
        for j in range(100):
            i = j % 2
            p = pubs[i]
            msg=Twist()
            msg.linear.x=.1*(i+1)
            p.publish(msg)
            rclpy.spin_once(client.node,timeout_sec=1.)
        time.sleep(.25)
    finally:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=4)
    f.seek(0)
    events=[json.loads(l) for l in f if l.startswith('{')]
py=[json.loads(l) for l in client.file.getvalue().splitlines()]
print('channel counts', len(py), len(events))
def key(r):
    return (r['sequence'], r['source_timestamp'], r['vx'], r['wz'])
assert sorted(map(key, py)) == sorted(map(key, events))
assert all(r['source'] == ('controller_server' if r['vx']==.1 else 'behavior_server') for r in events)
assert {r['sequence'] for r in events} == set(range(1,51))
assert len(py)==len(events)==100
assert all(x['source']=='UNKNOWN' and not x['gid'] for x in py)
assert {x['vx']:x['source'] for x in events}=={.1:'controller_server',.2:'behavior_server'}
assert len(set(x['gid'] for x in events))==2
for n in nodes+[client.node]:
    n.destroy_node()
rclpy.shutdown()
