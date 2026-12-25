import json
import tempfile
from unittest import TestCase
from unittest.mock import patch
from pathlib import Path
from resume import cold, attempt, jobs


class Recovery(TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        self.r = jobs()[7]
        self.tl = [dict(kind='LAUNCH',role='benchmark'),
                   dict(kind='AFTER',role='benchmark',action='SIGTERM',result='SENT'),
                   dict(kind='REAP',role='benchmark',code=-15,empty=True)]
        self.save('request.json',self.r)
        self.save('cleanup.json',dict(roles=['benchmark'],failed=[['benchmark',"ValueError('CLEANUP')"]]))
        self.g = dict(run_id=self.r['episode_id'],mode='persistent',status='FAIL',
                      phase_results=dict(INITIAL_WAIT=False),ended_wall_time=181,
                      rounds=[dict(phase='INITIAL_WAIT',passed=False,recorded_wall_time=1)])
        self.save('gate.json',self.g)
        (self.d/'mode').write_text('drive')
        (self.d/'cid').write_text('a'*64)
        (self.d/'container.log').write_text('CalledProcessError persistent_lifecycle_gate.py')
        (self.d/'benchmark.log').write_text('failed to send response timeout')

    def save(self,name,obj):
        (self.d/name).write_text(json.dumps(obj))

    def run_gate(self, ps=''):
        (self.d/'timeline.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in self.tl))
        with patch('runner.output',return_value=ps):
            return cold(self.d,self.r)

    def test_probe(self):
        (self.d/"mode").write_text("probe")
        (self.d/"timeline.jsonl").write_text("".join(json.dumps(x)+"\n" for x in self.tl))
        (self.d/"benchmark.log").write_text("map_server/get_state service client: async_send_request failed")
        with patch("runner.output",return_value=""):
            self.assertEqual(cold(self.d,self.r,"probe"),"LIFECYCLE_TIMEOUT")


    def test_initial_timeout(self):
        self.assertEqual(self.run_gate(),'DDS_INITIAL_WAIT')

    def test_readiness(self):
        self.save('gate.json',dict(self.g,status='PASS'))
        for n in ('tf.jsonl','commands.jsonl'):
            (self.d/n).touch()
        (self.d/'container.log').write_text('ValueError: READINESS')
        self.assertEqual(self.run_gate(),'READINESS')
        (self.d/'tf.jsonl').write_text('{"event":"PLAN_REQUEST"}')
        with self.assertRaisesRegex(ValueError,'TF_STARTED'):
            self.run_gate()

    def test_action(self):
        for kind in ('PLAN_REQUEST','NAV_REQUEST','START_ATTEMPT','ACCEPTED','TERMINAL'):
            self.tl.insert(1,dict(kind=kind))
            with self.assertRaisesRegex(ValueError,'ACTION'):
                self.run_gate()
            self.tl.pop(1)
        self.save('path.json',[])
        with self.assertRaisesRegex(ValueError,'ADVANCED'):
            self.run_gate()

    def test_residue(self):
        with self.assertRaisesRegex(ValueError,'CONTAINER'):
            self.run_gate('busy')
        self.tl[-1]['empty']=False
        with self.assertRaisesRegex(ValueError,'NOT_DRAINED'):
            self.run_gate()

    def test_config(self):
        for err in ('Will not support aliasing','RCLInvalidROSArgsError','Failed to parse global arguments','MAP_READBACK','PARAMETER:x','No space left'):
            (self.d/'container.log').write_text(err)
            with self.assertRaisesRegex(ValueError,'CONFIG_OR_DISK'):
                self.run_gate()

    def test_cap(self):
        self.assertEqual([attempt('a',i) for i in range(1,4)],['a','a_P2','a_P3'])
        with self.assertRaisesRegex(ValueError,'RECOVERY_EXHAUSTED'):
            attempt('a',4)

    def test_resume_prefix_and_archive(self):
        import resume
        base = self.d/'batch'
        drive = base/'drive'
        drive.mkdir(parents=True)
        manifest = jobs()
        ids = [r['episode_id'] for r in manifest]
        (base/'batch_status.json').write_text(json.dumps(dict(phase='drive', state='HOLD',
            completed=ids[:7], current=ids[7], started=1, revision='abc')))
        for ep in ids[:7]:
            (drive/ep).mkdir()
            (drive/ep/'complete').write_text('abc')
        (drive/ids[7]).mkdir()
        (drive/ids[7]/'timeline.jsonl').write_text('test')
        calls = []
        def launch(r,name):
            calls.append(name)
            (drive/name).mkdir()
            (drive/name/'timeline.jsonl').write_text('test')
            if len(calls)>1:
                (drive/name/'complete').write_text('abc')
        def receipt(d,r,rev,elapsed=None):
            return dict(attempt_id=d.name, success=True, state='SUCCEEDED')
        with (patch.object(resume,'BASE',base),patch.object(resume,'DRIVE',drive),
              patch.object(resume,'launch',launch),patch.object(resume,'receipt',receipt),
              patch.object(resume,'cold',return_value='DDS_INITIAL_WAIT'),
              patch('runner.current_revision',return_value='abc'), patch('runner.qualified'),
              patch('runner.output',return_value='commit')):
            import contextlib, io
            with contextlib.redirect_stdout(io.StringIO()):
                resume.resume()
        self.assertEqual(calls,[ids[7]+'_P2',ids[7]+'_P3']+ids[8:])
        self.assertEqual(resume.read(base/'batch_status.json')['state'],'COMPLETE')
        self.assertEqual(resume.read(drive/'summary.json')['episodes'],18)
        self.assertTrue((base/'drive.zip').exists())

    def test_image_shutdown(self):
        from resume import startup_fatal
        sig = '[image_bridge-4] [INFO] [182.1] [rclcpp]: signal_handler(SIGINT/SIGTERM)'
        fail = '[image_bridge-4] [FATAL] [182.2] [ros_gz_image]: Call to publish() on an invalid image_transport::Publisher'
        self.assertFalse(startup_fatal(sig+'\n'+fail,181))
        self.assertTrue(startup_fatal(fail+'\n'+sig,181))
        self.assertTrue(startup_fatal(sig+'\n'+fail,183))
        self.assertTrue(startup_fatal(sig+'\n'+fail+'\n[FATAL] other',181))
