import copy
import json
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from lab_runtime.skills import validate_physical_plan,UnsupportedPhysicalSkill,SkillExecutor
PLAN=json.loads((Path(__file__).resolve().parents[1]/'plans/collection_plan.json').read_text())

class ContractTests(unittest.TestCase):
    def test_collection_plan_valid(self): self.assertEqual(len(validate_physical_plan(PLAN)),8)
    def test_remote_pick_rejected(self):
        plan=copy.deepcopy(PLAN); del plan['actions'][0]
        with self.assertRaises(ValueError): validate_physical_plan(plan)
    def test_missing_release_rejected(self):
        plan=copy.deepcopy(PLAN); del plan['actions'][3]
        with self.assertRaises(ValueError): validate_physical_plan(plan)
    def test_unimplemented_chemistry_rejected(self):
        plan=copy.deepcopy(PLAN); plan['actions'].append({'id':'weigh','skill':'weigh','object':'nacl_bottle','container':'weigh_boat','mass_g':.5844})
        with self.assertRaises(ValueError): validate_physical_plan(plan)
    def test_generated_code_rejected(self):
        plan=copy.deepcopy(PLAN); plan['actions'][0]['code']='arbitrary API code'
        with self.assertRaises(ValueError): validate_physical_plan(plan)

class ExecutionTests(unittest.IsolatedAsyncioTestCase):
    async def test_invalid_plan_makes_no_controller_calls(self):
        class Dummy:
            def __init__(self): self.calls=[]
            async def go_to_cabinet(self,obj): self.calls.append(obj)
        dummy=Dummy(); plan=copy.deepcopy(PLAN)
        plan['actions'][-1]={'id':'bad','skill':'clean','object':'beaker'}
        with self.assertRaises(UnsupportedPhysicalSkill): await SkillExecutor(dummy).execute_plan(plan)
        self.assertEqual(dummy.calls,[])

class FullProtocolTests(unittest.TestCase):
    def setUp(self):
        root=Path(__file__).resolve().parents[1]
        self.layout=json.loads((root/'configs/lab_layout.json').read_text())
        self.plan=json.loads((root/'plans/nacl_plan.json').read_text())
    def test_full_cleanup_preserves_recorded_measurement(self):
        from lab_runtime.skills import simulate_protocol
        r=simulate_protocol(self.layout,self.plan)
        self.assertTrue(r['success'],r)
        self.assertAlmostEqual(r['measurement']['molarity_mol_l'],.1)
        self.assertAlmostEqual(r['measurement']['salt_mass_g'],.5844)
        self.assertEqual(r['volume_ml']['beaker'],0)
        self.assertEqual(r['held'],None)
        self.assertEqual(r['dirty'],['weigh_boat'])
        self.assertEqual(r['object_locations']['weigh_boat'],'disposed')
    def test_every_prefix_can_be_checked_without_claiming_full_completion(self):
        from lab_runtime.skills import simulate_protocol
        for n in range(len(self.plan['actions'])+1):
            r=simulate_protocol(self.layout,{'actions':self.plan['actions'][:n]},require_complete=False)
            self.assertTrue(r['success'],r)
    def test_nonfinite_measurement_rejected(self):
        from lab_runtime.skills import simulate_protocol
        next(a for a in self.plan['actions'] if a['skill']=='weigh')['mass_g']=float('nan')
        self.assertFalse(simulate_protocol(self.layout,self.plan)['success'])
    def test_duplicate_ids_rejected(self):
        from lab_runtime.skills import simulate_protocol
        self.plan['actions'][1]['id']=self.plan['actions'][0]['id']
        self.assertFalse(simulate_protocol(self.layout,self.plan)['success'])
    def test_clean_skill_completes_same_cleanup_contract(self):
        from lab_runtime.skills import simulate_protocol
        for action in self.plan['actions']:
            if action['skill']=='rinse': action['skill']='clean'
        self.assertTrue(simulate_protocol(self.layout,self.plan)['success'])
    def test_route_avoids_inflated_obstacle(self):
        from lab_runtime.skills import plan_base_route
        obstacle=[[-.5,.5,-.5,.5]]
        route=plan_base_route((-2,0),(2,0),obstacle)
        self.assertGreater(len(route),1)
        start=(-2,0)
        for end in route:
            for i in range(101):
                x=start[0]+(end[0]-start[0])*i/100
                y=start[1]+(end[1]-start[1])*i/100
                self.assertFalse(-1.04<x<1.04 and -1.04<y<1.04)
            start=end
    def test_route_rejects_blocked_destination(self):
        from lab_runtime.skills import plan_base_route
        with self.assertRaises(ValueError): plan_base_route((-2,0),(0,0),[[-.5,.5,-.5,.5]])

class PourGeometryTests(unittest.TestCase):
    def setUp(self):
        import math
        angle=math.radians(65);co=math.cos(angle);si=math.sin(angle)
        # Neck rim's low edge is (r,0,h): choose translation for a known world outlet.
        self.source=[[co,0,si,-(.014*co+.1*si)],[0,1,0,0],[-si,0,co,.135-(-.014*si+.1*co)],[0,0,0,1]]
        self.receiver=[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]
    def check(self):
        from lab_runtime.skills import POUR_GEOMETRY,check_pour_alignment
        return check_pour_alignment(self.source,self.receiver,POUR_GEOMETRY['water_bottle'],POUR_GEOMETRY['graduated_cylinder'])
    def test_actual_neck_outlet_centered_over_opening(self):
        result=self.check();self.assertTrue(result['aligned'],result)
        self.assertAlmostEqual(result['outlet_world_m'][0],0)
        self.assertAlmostEqual(result['vertical_drop_m'],.06)
        self.assertFalse(result['physical_spill_validated'])
    def test_stream_outside_aperture_rejected(self):
        self.source[0][3]+=.03
        self.assertFalse(self.check()['aligned'])
    def test_center_inside_but_stream_margin_crosses_rim_rejected(self):
        self.source[0][3]+=.018
        result=self.check();self.assertFalse(result['aligned']);self.assertLess(result['aperture_clearance_m'],0)
    def test_outlet_below_rim_rejected(self):
        self.source[2][3]-=.10
        result=self.check()
        self.assertIn('outlet_not_safely_above_rim',result['reasons'])
        self.assertIsNone(result['landing_world_m'])
    def test_overturned_actual_source_rejected(self):
        import math
        angle=math.radians(104);co=math.cos(angle);si=math.sin(angle)
        for i,row in enumerate([[co,0,si],[0,1,0],[-si,0,co]]):self.source[i][:3]=row
        self.assertIn('source_tilt_outside_transfer_range',self.check()['reasons'])
    def test_tipped_receiver_rejected(self):
        import math
        co=math.cos(.2);si=math.sin(.2)
        self.receiver=[[co,0,si,0],[0,1,0,0],[-si,0,co,0],[0,0,0,1]]
        self.assertIn('receiver_not_upright',self.check()['reasons'])

if __name__=='__main__': unittest.main()
