import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import runner


class RunnerRevision(unittest.TestCase):
    def exercise(self, fault=None):
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            root = base / 'src/bench'
            root.mkdir(parents=True)
            source = root / 'script.py'
            source.write_text('original')
            observer = base / '.tmp/build/command_source'
            observer.parent.mkdir(parents=True)
            observer.write_text('binary')
            observer.chmod(0o700)
            out = base / 'runs'
            episode = out / 'probe/test'
            real_stat = Path.stat

            def stat(path, **kwargs):
                if str(path) == '/tmp/.X11-unix/X0':
                    return Mock(st_ino=1)
                return real_stat(path, **kwargs)

            def process(cmd, **kwargs):
                if cmd[:2] == ['docker', 'start']:
                    (episode / 'result.json').write_text('{"state":"PLAN_PASS"}')
                    (episode / 'cleanup.json').write_text(
                        '{"failed":true}' if fault == 'cleanup' else '{"failed":false}')
                    if fault == 'source':
                        source.write_text('changed')
                    if fault == 'observer':
                        observer.write_text('changed')
                return Mock(returncode=1 if cmd[0] == 'pgrep' else 0)

            with (
                patch.multiple(runner, ROOT=root, OUT=out),
                patch.dict(os.environ, DISPLAY=':0', XAUTHORITY=str(source)),
                patch.object(os, 'getuid', return_value=1000),
                patch.object(Path, 'stat', stat),
                patch.object(runner.shutil, 'disk_usage', return_value=Mock(free=2**35)),
                patch.object(runner, 'output', side_effect=['', '', 'cid', 'exited 0', 'exited']),
                patch.object(runner.sp, 'run', side_effect=process) as calls,
                patch.object(runner, 'preflight') as gate,
            ):
                expected = runner.fingerprint() + ':' + runner.sha(observer)
                marker = episode / 'complete'
                if fault:
                    with self.assertRaisesRegex(ValueError, '^CLEANUP_OR_DRIFT$'):
                        runner.run('probe', {'episode_id': 'test'})
                    self.assertFalse(marker.exists())
                else:
                    runner.run('probe', {'episode_id': 'test'})
                    self.assertEqual(marker.read_text(), expected)
                self.assertEqual(gate.call_args.args[2]['revision'], expected)
                calls.assert_called_with(['docker', 'rm', 'cid'], check=True)

    def test_unchanged(self):
        self.exercise()

    def test_drift_and_cleanup(self):
        for fault in ('source', 'observer', 'cleanup'):
            with self.subTest(fault=fault):
                self.exercise(fault)
