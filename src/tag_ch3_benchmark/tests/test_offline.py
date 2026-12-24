import unittest
from unittest.mock import Mock
import tempfile
import shutil
import json
import numpy as np
from plan import *
from maps import assess,door
from run_p2p import evaluate
from runner import qualified


class Offline(unittest.TestCase):
    def setUp(self):
        self.r=jobs()[0]
        self.client=Mock()
        self.client.readback.return_value=expected_params()
        self.client.pose.return_value=self.r['start']
        self.client.plan.return_value=[self.r['start'][:2],self.r['goal'][:2]]
        self.client.navigate.return_value=('abc',4,'abc')

    def test_schedule(self):
        for field in ('episode_id','seed'):
            self.assertEqual(len({r[field] for r in jobs()}),18)

    def test_probe(self):
        self.assertEqual(evaluate(self.client,self.r,False)['submitted'],0)
        self.client.navigate.assert_not_called()

    def test_navigation(self):
        self.assertEqual(evaluate(self.client,self.r,True)['state'],'SUCCEEDED')
        self.client.navigate.assert_called_once()

    def test_pose(self):
        self.client.pose.return_value=[-6.,0.,0.]
        with self.assertRaisesRegex(ValueError,'INITIAL_POSE'):
            evaluate(self.client,self.r,True)
        self.client.navigate.assert_not_called()

    def test_bad_paths(self):
        for points in [[],[[0,0],[1,1]],[[-7.,0.],[4.,0.]]]:
            self.client.plan.return_value=points
            with self.assertRaisesRegex(ValueError,'PATH'):
                evaluate(self.client,self.r,True)
        self.client.navigate.assert_not_called()

    def test_uuid(self):
        for status in [('a',4,'b'),('a',2,'a')]:
            self.client.navigate.return_value=status
            with self.assertRaisesRegex(ValueError,'UNKNOWN_ACTION'):
                evaluate(self.client,self.r,True)

    def test_weights(self):
        self.client.readback.return_value['controller_server']['FollowPath.CostCritic.cost_weight']=4.
        with self.assertRaisesRegex(ValueError,'PARAMETER'):
            evaluate(self.client,self.r,True)
        self.client.navigate.assert_not_called()

    def test_unknown(self):
        self.assertEqual(resolve_gid('a',[('b','controller_server')]),'UNKNOWN')
        self.assertEqual(resolve_gid('a',[('a','controller_server')]),'controller_server')

    def test_close_door(self):
        a=np.zeros((80,80),dtype='int8')
        a[38:42,:]=100
        self.assertFalse(assess(np.array([[2.,2.]]),{'door_x':2.},a,np.zeros(2),[0,0,0])['pass'])

    def test_maps(self):
        for k in ['T2','T3']:
            t=json.loads((ROOT/'maps/audit.json').read_text())['tasks'][k]
            for kind,width in [('world',.7),('slam',.65)]:
                meta=yaml.safe_load((ROOT/'maps'/('corridor_'+kind+'.yaml')).read_text())
                import cv2
                pixels=cv2.imread(str(ROOT/'maps'/meta['image']),0)
                g=np.flipud(pixels!=254).astype('int8')
                tf=json.loads((ROOT/'maps/audit.json').read_text())['maps']['corridor_'+kind]['tf']
                self.assertEqual(door(g,np.array(meta['origin'][:2]),tf,tasks()[k]['door_x']),width)
                self.assertEqual(t[kind]['pass'],kind=='world')

    def test_no_probes(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(FileNotFoundError):
                qualified(Path(tmp),'rev')

    def test_tamper(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            for d in ['config','maps']:
                shutil.copytree(ROOT/d,root/d)
            (root/'maps/corridor_world.pgm').write_bytes(b'bad')
            with self.assertRaisesRegex(ValueError,'MAP_CHANGED'):
                jobs(root)
            (root/'config/navigation.yaml').write_text('bad')
            with self.assertRaisesRegex(ValueError,'NAV_CHANGED'):
                jobs(root)

    def test_all_six_same_version(self):
        with tempfile.TemporaryDirectory() as tmp:
            base=Path(tmp)
            for r in jobs(mode='probe')[:6]:
                d=base/'probe'/r['episode_id']
                d.mkdir(parents=True)
                (d/'request.json').write_text(json.dumps(r))
                self.client.pose.return_value=r['start']
                self.client.plan.return_value=[r['start'][:2],r['goal'][:2]]
                (d/'result.json').write_text(json.dumps(evaluate(self.client,r,False)))
                (d/'complete').write_text('A')
            qualified(base,'A')
            (d/'complete').write_text('B')
            with self.assertRaisesRegex(ValueError,'PROBE_REQUIRED'):
                qualified(base,'A')

    def test_offset_band(self):
        for error,warn in [(0.15,False),(.151,True),(.5,True)]:
            self.client.plan.return_value=[[-7.,0.],[7.-error,0.]]
            result=evaluate(self.client,self.r,False)
            self.assertAlmostEqual(result['path_check']['offset_m'],error)
            self.assertEqual(result['path_check']['outside_arrival_radius'],warn)
        self.client.plan.return_value=[[-7.,0.],[6.49,0.]]
        with self.assertRaisesRegex(ValueError,'PATH_END_OFFSET'):
            evaluate(self.client,self.r,True)
        self.client.navigate.assert_not_called()

    def test_session_preflight(self):
        from runner import preflight
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as tmp, patch('runner.sp.run') as call:
            cache=Path(tmp)/'check'
            with self.assertRaisesRegex(ValueError,'CHECK_REQUIRED'):
                preflight('probe',[],{},cache)
            preflight('check',[],{},cache)
            for mode in ['drive','probe']*12:
                preflight(mode,[],{},cache)
            call.assert_called_once()
            with self.assertRaisesRegex(ValueError,'PREFLIGHT_EXPIRED'):
                preflight('drive',[],{'rev':'changed'},cache)
            with patch('runner.time.monotonic',return_value=1e12):
                with self.assertRaisesRegex(ValueError,'PREFLIGHT_EXPIRED'):
                    preflight('probe',[],{},cache)
