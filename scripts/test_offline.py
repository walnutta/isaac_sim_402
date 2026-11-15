"""Regression checks for meaningful plan failures. Standard library only."""
import copy
import unittest
from validate_project import load, validate
from mock_execute import execute
from build_lab_usd import build
class OfflineTests(unittest.TestCase):
    def setUp(self):
        self.layout=load('configs/lab_layout.json'); self.plan=load('plans/nacl_plan.json')
    def reject_without(self, skill):
        self.plan['actions']=[a for a in self.plan['actions'] if a['skill'] != skill]
        self.assertFalse(execute(self.layout,self.plan)['success'])
    def test_baseline(self): validate()
    def test_missing_tare(self): self.reject_without('tare')
    def test_missing_volume_adjustment(self): self.reject_without('adjust_volume')
    def test_missing_record(self): self.reject_without('record_result')
    def test_missing_disposal(self): self.reject_without('discard_solution')
    def test_remote_reagent(self):
        self.layout['objects'][3]['initial_station']='workbench'
        self.assertFalse(execute(self.layout,self.plan)['success'])
    def test_wrong_mass(self):
        next(a for a in self.plan['actions'] if a['skill']=='weigh')['mass_g']=.5
        self.assertFalse(execute(self.layout,self.plan)['success'])
    def test_missing_transport(self):
        index=next(i for i,a in enumerate(self.plan['actions']) if a['skill']=='transfer')
        del self.plan['actions'][index-4:index]
        self.assertFalse(execute(self.layout,self.plan)['success'])
    def test_deterministic_export(self):
        self.assertEqual(build(self.layout),build(copy.deepcopy(self.layout)))
    def test_openusd_parse(self):
        try:
            from pxr import Usd, UsdPhysics
        except ImportError:
            self.skipTest('optional usd-core dependency not installed')
        stage = Usd.Stage.CreateInMemory()
        self.assertTrue(stage.GetRootLayer().ImportFromString(build(self.layout)))
        self.assertEqual(str(stage.GetDefaultPrim().GetPath()), '/World')
        self.assertTrue(stage.GetPrimAtPath('/World/Light'))
        for obj in self.layout['objects']:
            if obj.get('portable'):
                prim = stage.GetPrimAtPath('/World/' + obj['id'])
                self.assertTrue(prim.HasAPI(UsdPhysics.CollisionAPI))
                self.assertTrue(prim.HasAPI(UsdPhysics.RigidBodyAPI))
                self.assertGreater(UsdPhysics.MassAPI(prim).GetMassAttr().Get(), 0)
if __name__ == '__main__': unittest.main()
