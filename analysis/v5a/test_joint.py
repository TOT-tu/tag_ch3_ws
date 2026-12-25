from pilot import *
import unittest,tempfile

class Test(unittest.TestCase):
    def test_rec(self):
        self.assertEqual(sum(maxima([dict(goal_uuid=u,payload=dict(number_of_recoveries=n)) for u,n in [('a',1),('a',2),('b',3)]]).values()),5)
    def test_cut(self):
        p=spans([dict(goal_uuid=u,latest_clock_ns=t*10**9,event_type=v) for u,t,v in [('a',0,'EXECUTING'),('a',15,'CANCELING'),('b',16,'EXECUTING'),('a',17,'CANCELED'),('b',30,'SUCCEEDED')]])
        self.assertEqual(p,[('a',0,15),('b',16,30)])
        x=motion(p,[dict(source='controller_server',sim_ns=t*1e9,wz=w,vx=0) for t,w in [(1,1),(15,.01),(17,-1)]],np.arange(31),np.zeros((31,2)))
        self.assertEqual((x['controller_n'],x['tv'],x['stall_s']),(2,0,0))
        self.assertEqual(stalls(np.arange(31),np.zeros((31,2))),30)
    def test_cold(self):
        with tempfile.TemporaryDirectory() as tmp:
            e=Path(tmp)
            (e/'benchmark.log').touch()
            r=dict(state='COLD',starts=0,error=dict(message='persistent_lifecycle_gate.py'))
            for start,empty,k,error in [(False,True,1,None),(True,True,1,'START'),(False,False,1,'RESIDUAL'),(False,True,3,'COLD_LIMIT')]:
                (e/'timeline.jsonl').write_text(json.dumps(dict(kind='REAP',empty=empty))+('\n{"kind":"START_ATTEMPT"}' if start else ''))
                if error:
                    with self.assertRaisesRegex(ValueError,error):eligible(r,e,k)
                else: eligible(r,e,k)
            (e/"benchmark.log").write_text("process has died exit code -2,")
            with self.assertRaisesRegex(ValueError,"CHILD_EXIT"): eligible(r,e,1)
            (e/"benchmark.log").write_text("user interrupted with ctrl-c (SIGINT)\nprocess has died exit code -2,")
            eligible(r,e,1)
