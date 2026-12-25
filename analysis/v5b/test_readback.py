from unittest import TestCase
from unittest.mock import Mock
from readback import verify_values

class Test(TestCase):
    def run_case(self,*answers):
        self.log=[]
        self.client=Mock()
        fs=[]
        for value in answers:
            f=Mock()
            f.done.return_value=value!='timeout'
            if value=='timeout': f.result.side_effect=AssertionError('pending')
            else: f.result.return_value=None if value is None else Mock(values=[value])
            fs.append(f)
        self.client.call_async.side_effect=fs
        verify_values(self.client,object(),lambda f:None,int,{'x':1},lambda r:self.log.append(r['result']),Mock())
    def test_timeout(self):
        self.run_case('timeout',None,1)
        self.assertEqual(self.log,['TIMEOUT','NO_RESPONSE','PASS'])
        self.client.remove_pending_request.assert_called_once()
    def test_mismatch(self):
        with self.assertRaisesRegex(ValueError,'MISMATCH'):self.run_case(2,1)
        self.assertEqual(self.log,['MISMATCH'])
    def test_limit(self):
        with self.assertRaisesRegex(TimeoutError,'READ_TIMEOUT'):self.run_case(*[None]*4)
        self.assertEqual(len(self.log),4)
