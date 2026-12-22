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
    proc=subprocess.Popen(['/command_source'],stdout=f)
    try:
        until=time.monotonic()+8
        while min(p.get_subscription_count() for p in pubs)<2:
            assert time.monotonic()<until
            rclpy.spin_once(client.node,timeout_sec=.05)
        for i,p in enumerate(pubs):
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
print('Python:',py,'C++:',events)
assert len(py)==len(events)==2
assert all(x['source']=='UNKNOWN' and not x['gid'] for x in py)
assert {x['vx']:x['source'] for x in events}=={.1:'controller_server',.2:'behavior_server'}
assert len(set(x['gid'] for x in events))==2
for n in nodes+[client.node]:
    n.destroy_node()
rclpy.shutdown()
