import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

class Shutdown(unittest.TestCase):
    def test_during_spin(self):
        for sig in ('SIGINT','SIGTERM'):
            with self.subTest(sig=sig), tempfile.TemporaryDirectory() as d:
                subprocess.run([sys.executable,'-B','-c',CHILD,d,sig],
                    cwd=Path(__file__).resolve().parents[1]/'scripts',check=True,timeout=5)
                status=json.loads((Path(d)/'observer_status.json').read_text())
                self.assertTrue(status['flush_complete'])
                self.assertEqual(status['status'],'PASS')

CHILD = """
import os,sys,signal,types
from pathlib import Path
import nav_stall_observer as obs
dest,sig=sys.argv[1:]
events=[]
def spin(*args,**kwargs):
    events.append('spin')
    os.kill(os.getpid(),getattr(signal,sig))
    events.append('returned')
def shutdown():
    assert Path(dest,'observer_status.json').exists()
    events.append('shutdown')
ros=types.SimpleNamespace(init=lambda **kw:None,ok=lambda:True,spin_once=spin,try_shutdown=shutdown)
sys.modules['rclpy']=ros
sys.modules['rclpy.signals']=types.SimpleNamespace(SignalHandlerOptions=types.SimpleNamespace(NO=0))
def init(self,output,run,ep,config,rev):
    self.rclpy=ros
    self.core=obs.PassiveObserver(output,run,ep,config)
    self.node=types.SimpleNamespace(destroy_node=lambda:events.append('destroy'))
obs.NavStallObserverNode.__init__=init
sys.argv=['obs','--output',dest,'--run-id','test','--episode-id','test',
          '--config','nav_stall_observer_bookstore_velocity_v1.json']
assert obs.main()==0
assert events==['spin','returned','destroy','shutdown']
"""
