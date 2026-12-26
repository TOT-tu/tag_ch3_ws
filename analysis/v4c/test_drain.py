import tempfile,json,time,unittest
from pathlib import Path
from run import drain,status_check
class DrainTest(unittest.TestCase):
    def test_immediate_and_conflict(self):
        row=dict(goal_uuid='u',event_type='SUCCEEDED',payload=dict(status='SUCCEEDED'))
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'status'
            path.write_text(json.dumps(row)+'\n')
            self.assertLess(drain(path,'u')['elapsed'],.1)
            with self.assertRaisesRegex(ValueError,'CONFLICT'):status_check([row],'u','ABORTED')
            with self.assertRaisesRegex(ValueError,'FOREIGN'):status_check([row],'v','SUCCEEDED')
            result=drain(path,'v')
            self.assertIsNone(result['observed'])
            self.assertTrue(2<=result['elapsed']<2.1)
