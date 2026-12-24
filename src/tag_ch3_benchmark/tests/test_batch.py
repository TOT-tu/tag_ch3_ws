import io
import json
from pathlib import Path
import re
import tempfile
import unittest
from unittest.mock import Mock, patch

import ch3_batch as batch
from evidence import Track
from metrics import channels, parse, trajectory
from plan import jobs, expected_params
from run_p2p import Client, evaluate
import runner
import run_p2p


class Harden(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)

    def timeout(self, code=5, gid=12, ack=0, finished=True, entry=False):
        c = Client.__new__(Client)
        r = jobs()[0]
        c.ready = Mock()
        c.pose = lambda: r['start']
        c.plan = lambda: [r['start'][:2], r['goal'][:2]]
        c.readback = expected_params
        c.sample = Mock()
        c.plan_client = Mock()
        c.nav_client = Mock()
        goal = c.nav_client.send_goal_async.return_value.result.return_value
        goal.goal_id.uuid = [12]
        future = goal.get_result_async.return_value
        future.done.return_value = False
        future.result.return_value.status = code
        reply = goal.cancel_goal_async.return_value.result.return_value
        reply.return_code = ack
        item = Mock()
        item.goal_id.uuid = [gid]
        reply.goals_canceling = [item]

        def wait(predicate, seconds, reason):
            if reason == 'ACTION_TIMEOUT':
                self.assertEqual(seconds, 600)
                raise ValueError(reason)
            if reason == 'UNCERTAIN_TERMINAL':
                future.done.return_value = finished
            if not predicate():
                raise ValueError(reason)

        c.wait = wait
        def navigate():
            uid, result = c.action(c.nav_client, object(), 600)
            return uid, result.status, '0c'
        if entry:
            c.file = io.StringIO()
            c.goal = Mock()
            c.node = Mock()
            c.node.get_clock.return_value.now.return_value.nanoseconds = 1000000000
            c.status = {'0c':code}
            (self.d/'mode').write_text('drive')
            (self.d/'request.json').write_text(json.dumps(r))
            modules = {name:Mock() for name in ('rclpy','rclpy.parameter','nav2_msgs','nav2_msgs.action')}
            with (patch.dict('sys.modules',modules), patch('session.E', self.d),
                  patch.object(run_p2p,'E',self.d), patch.object(run_p2p,'Client',return_value=c),
                  patch.object(run_p2p,'Session') as session):
                run_p2p.main()
                session.return_value.close.assert_called_once()
                return parse((self.d/'result.json').read_text())
        c.navigate = navigate
        with patch('session.E', self.d):
            return evaluate(c, r, True)

    def test_timeout_entry(self):
        result = self.timeout(entry=True)
        self.assertEqual((result['state'], result['timeout'], result['submitted']), ('CANCELED',True,1))
        self.assertEqual(result, parse((self.d/'terminal.json').read_text()))

    def test_timeout(self):
        result = self.timeout()
        self.assertEqual((result['state'], result['timeout']), ('CANCELED', True))
        for kw in [dict(code=4), dict(gid=13), dict(ack=1), dict(finished=False)]:
            with self.assertRaisesRegex(ValueError,'UNCERTAIN_TERMINAL'):
                self.timeout(**kw)

    def test_gaps(self):
        t = Track(self.d, jobs()[0])
        for n in [1, 2, 4]:
            t.record(n*10**9, n*10**9, dict(map_base=[0,0,0]))
        rows = [parse(x) for x in t.path.read_text().splitlines()]
        m = trajectory(rows)
        self.assertEqual((m['tf_max_gap_s'],m['tf_gap_over_1s_count']), (2,2))
        with self.assertRaisesRegex(ValueError,'TF_GAP_OR_RESET'):
            t.record(4*10**9, 3*10**9, {})
        with self.assertRaisesRegex(ValueError,'TF_CLOCK_GAP_OR_RESET'):
            t.record(7*10**9, 7*10**9, {})

    def test_channels(self):
        x = [dict(sequence=i, source_timestamp=i, vx=1., wz=0., gid='abc',
                  source='controller_server') for i in (1,2,3)]
        g = channels(x, [x[0],dict(x[2],source='UNKNOWN')])
        self.assertEqual((g['missing'],g['sequence_holes'],g['attribution']), (1,1,.5))
        with self.assertRaisesRegex(ValueError, 'COMMAND_LOSS'):
            batch.admit(dict(state='SUCCEEDED', timeout=False, gid=g))
        with self.assertRaisesRegex(ValueError, 'AMBIGUOUS_COMMAND'):
            channels(x,x+x)
        with self.assertRaises(ValueError):
            parse('{"a":NaN}')

    def loss_sample(self, lost):
        py = [dict(sequence=i, source_timestamp=i, vx=.5, wz=0., gid='g',
                   source='controller_server') for i in range(1, 101)]
        return channels(py, py[:40] + py[40+lost:])

    def test_one_loss_allowed(self):
        g = self.loss_sample(1)
        self.assertEqual((g['coverage'], g['missing'], g['sequence_holes']), (.99, 1, 1))
        batch.admit(dict(state='SUCCEEDED', timeout=False, gid=g))

    def test_loss_hold(self):
        g = self.loss_sample(2)
        self.assertEqual((g['coverage'], g['attribution'], g['sequence_holes']), (.98, 1, 2))
        for changes in ({}, {'coverage': 1, 'attribution': .989},
                        {'coverage': 1, 'sequence_holes': 3},
                        {'coverage': 1, 'cpp_count': 0}, {'coverage': 1, 'python_count': 0}):
            with self.assertRaisesRegex(ValueError, 'COMMAND_LOSS'):
                batch.admit(dict(state='SUCCEEDED', timeout=False, gid={**g, **changes}))

    def test_serial(self):
        manifest = jobs()[:3]
        def invoke(mode, r, log):
            if r:
                path = self.d/mode/r['episode_id']
                path.mkdir(parents=True)
                (path/'complete').write_text('rev')
                state = dict(T1='ABORTED',T2='CANCELED',T3='SUCCEEDED')[r['task']]
                (path/'result.json').write_text(json.dumps(dict(state=state)))
        def audit(d, r, rev):
            state = parse((d/'result.json').read_text())['state']
            return dict(state=state, timeout=state=='CANCELED', success=state=='SUCCEEDED',
                        gid=self.loss_sample(1))
        with (patch.object(batch,'jobs',return_value=manifest),
              patch.object(batch,'invoke',side_effect=invoke),
              patch.object(batch,'qualified'), patch.object(batch,'audit',side_effect=audit),
              patch.object(batch,'current_revision',return_value='rev')):
            batch.batch('drive',self.d)
            self.assertEqual(parse((self.d/'batch_status.json').read_text())['state'],'COMPLETE')
            self.assertEqual(parse((self.d/'drive/summary.json').read_text())['success_rate'],1/3)
            self.assertTrue((self.d/'drive.zip').exists())
            with self.assertRaisesRegex(ValueError,'EXISTING_PHASE'):
                batch.batch('drive',self.d)

    def test_busy(self):
        for cmd, expected in [("python3 ch3_batch.py run", False),
                              ("python3 -B /x/batch.py run --scene bookstore", True),
                              ("/usr/bin/python3.12 /x/ch3_batch.py drive", False)]:
            def pgrep(argv):
                return Mock(returncode=0 if re.search(argv[-1], cmd) else 1)
            with patch.object(runner.sp, 'run', side_effect=pgrep):
                self.assertEqual(runner.foreign_batch(), expected)

    def test_hold(self):
        with (patch.object(batch,'invoke',side_effect=[None, OSError('disk full')]) as call,
              patch.object(batch,'current_revision',return_value='rev')):
            with self.assertRaisesRegex(OSError,'disk full'):
                batch.batch('probe',self.d)
            self.assertEqual(call.call_count,2)
            self.assertEqual(parse((self.d/'batch_status.json').read_text())['state'],'HOLD')

    def test_corrupt_archive(self):
        folder = self.d/'drive'
        folder.mkdir()
        (folder/'x').write_text('original')
        def corrupt(_, tmp):
            (Path(tmp)/'x').write_text('changed')
        with patch.object(batch.zipfile.ZipFile,'extractall',corrupt):
            with self.assertRaisesRegex(ValueError, 'ZIP_HASH'):
                batch.pack(folder,self.d/'test.zip')
