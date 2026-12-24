import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import Mock, patch
from types import SimpleNamespace as Obj

from evidence import Track, alignment
from lifecycle_gate_result import validate_summary, SCHEMA
from persistent_lifecycle_gate import NODES, evaluate_round
from plan import jobs, sha
from run_p2p import Client


class Evidence(TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)

    def test_alignment(self):
        for r in jobs()[:6]:
            d = self.d / r['task']
            d.mkdir()
            with self.assertRaisesRegex(ValueError, 'WORLD_ALIGNMENT'):
                alignment(d, dict(r, start=[99, 99, 99]))
            alignment(d, r)
            a = json.loads((d/'alignment.json').read_text())
            self.assertEqual(a['world_to_map'], [0, 0, 0])
            self.assertEqual(json.loads((d/'world_start_pose.json').read_text())['xy_yaw'], r['start'])
            for name, digest in a['files'].items():
                self.assertEqual(sha(d/name), digest)

    def test_localization(self):
        p = self.d/'gate.json'
        for name in ('/amcl', '/map_server'):
            self.assertEqual(NODES[name], name+'/get_state')
            responses = {k: dict(ok=True, state_id=3, request_id='id') for k in NODES}
            self.assertTrue(evaluate_round(responses))
            row = dict(run_id='test', verification_round_id='x', phase='FINAL_CONFIRMATION',
                       passed=evaluate_round(responses), responses=responses)
            data = dict(run_id='test', schema=SCHEMA, mode='persistent', status='PASS',
                        phase_results=dict(INITIAL_WAIT=True, FINAL_CONFIRMATION=True), rounds=[row])
            p.write_text(json.dumps(data))
            validate_summary(p, 'test')
            responses[name]['state_id'] = 2
            self.assertFalse(evaluate_round(responses))
            p.write_text(json.dumps(data))
            with self.assertRaisesRegex(ValueError, 'STATE_INVALID'):
                validate_summary(p, 'test')
            del responses[name]
            self.assertFalse(evaluate_round(responses))
            p.write_text(json.dumps(data))
            with self.assertRaisesRegex(ValueError, 'NODES_INVALID'):
                validate_summary(p, 'test')

    def test_navigation(self):
        c = Client.__new__(Client)
        c.node = Mock()
        c.ros = Mock()
        c.buf = Mock()
        c.recording = True
        c.track = Track(self.d, jobs()[0])
        clock = c.node.get_clock.return_value.now.return_value
        at = c.ros.time.Time.from_msg.return_value
        clock.nanoseconds = at.nanoseconds = 10**9
        t = c.buf.lookup_transform.return_value
        t.transform.translation = Obj(x=0, y=0)
        t.transform.rotation = Obj(x=0, y=0, z=0, w=1)
        c.sample('READY')
        clock.nanoseconds = at.nanoseconds = 1100000000
        c.sample()
        c.buf.lookup_transform.assert_any_call('map', 'odom', at)
        c.buf.lookup_transform.assert_any_call('odom', 'base_footprint', at)
        c.nav_client = Mock()
        c.plan_client = Mock()
        goal = c.nav_client.send_goal_async.return_value.result.return_value
        goal.goal_id.uuid = [12]
        goal.get_result_async.return_value.result.return_value.status = 4
        c.wait = lambda predicate, *_: self.assertTrue(predicate())
        with patch("session.E", self.d):
            c.action(c.nav_client, object(), 600)
        rows = [json.loads(x) for x in c.track.path.read_text().splitlines()]
        self.assertEqual([r['event'] for r in rows],
                         ['READY', None, 'NAV_REQUEST', 'NAV_ACCEPTED', 'NAV_TERMINAL'])
        self.assertEqual(rows[-1]['uuid'], '0c')
        self.assertEqual(rows[-1]['map_base'], [0, 0, 0])
        clock.nanoseconds += 10**9
        with self.assertRaisesRegex(ValueError, 'STALE_TF'):
            c.sample()
        at.nanoseconds = clock.nanoseconds
        with self.assertRaisesRegex(ValueError, 'TF_GAP_OR_RESET'):
            c.sample()
