"""Particle seeding and accounting tests; these do not run the GPU fluid solver."""
import math
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from lab_runtime.liquid import (seed_cylinder,classify_particles,seed_boat_grains,classify_grains,
                                 submerged_grains,DissolutionModel,solution_concentration,
                                 classify_regions,BEAKER_INTERIOR,WASTE_TUB_INTERIOR)


def pose(x=0,z=0):
    return [[1,0,0,x],[0,1,0,0],[0,0,1,z],[0,0,0,1]]


class LiquidTests(unittest.TestCase):
    def test_seed_has_requested_mass_volume_and_stays_inside_source(self):
        points,unit=seed_cylinder(80)
        self.assertEqual(len(points),10000)
        self.assertAlmostEqual(len(points)*unit,80)
        self.assertTrue(all(math.hypot(x,y)<.021 and -.065<z<.075 for x,y,z in points))
    def test_oversized_seed_rejected(self):
        with self.assertRaises(ValueError):seed_cylinder(500)
    def test_bad_resolution_rejected(self):
        with self.assertRaises(ValueError):seed_cylinder(80,-.002)
    def test_capture_spill_flight_and_missing_are_disjoint(self):
        points=[(0,0,1),(.5,0,.95),(1,0,.9),(1,0,1.2),(float('nan'),0,0)]
        r=classify_particles(points,pose(z=1.025),pose(.5,.975),6,.008)
        self.assertEqual(r['counts'],dict(retained=1,captured=1,spilled=1,in_flight=1,lost=2,ambiguous=0))
        self.assertEqual(r['accounted_particles'],6)
        self.assertAlmostEqual(sum(r['volume_ml'].values()),6*.008)
    def test_overlapping_vessels_do_not_double_count(self):
        r=classify_particles([(0,0,1.025)],pose(z=1.025),pose(z=1.025),1,.008)
        self.assertEqual(r['counts']['ambiguous'],1)
        self.assertEqual(r['accounted_particles'],1)
    def test_unexpected_extra_particles_rejected(self):
        with self.assertRaises(ValueError):classify_particles([(0,0,1)]*2,pose(),pose(),1,.008)


class SaltTests(unittest.TestCase):
    def test_grain_seed_sums_to_requested_mass_and_sits_on_boat_floor(self):
        points,grain_g=seed_boat_grains(.5844)
        self.assertEqual(len(points),34)                       # 2 mm grains at 2160 kg/m3
        self.assertAlmostEqual(len(points)*grain_g,.5844)
        self.assertTrue(all(abs(x)<.022 and abs(y)<.022 and -.0095<z<-.007 for x,y,z in points))
        self.assertEqual(len(set(points)),len(points))
    def test_oversized_salt_pile_rejected(self):
        with self.assertRaises(ValueError):seed_boat_grains(50)
    def test_grain_accounting_is_disjoint(self):
        boat=pose(z=.9125);beaker=pose(.5,.975)
        points=[(0,0,.905),(.5,0,.95),(1,0,.9),(1,0,1.2),(float('nan'),0,0)]
        r=classify_grains(points,boat,beaker,6,.017)
        self.assertEqual(r['counts'],dict(in_boat=1,captured=1,spilled=1,in_flight=1,lost=2))
        self.assertAlmostEqual(sum(r['mass_g'].values()),6*.017)
    def test_only_grains_below_captured_water_surface_are_submerged(self):
        beaker=pose(z=.975)
        water=[(0,0,.975-.06+.001*i) for i in range(60)]        # surface near local z -0.0015
        flags,surface=submerged_grains([(0,0,.975-.065),(0,0,.975+.01),(.5,0,.9)],water,beaker)
        self.assertEqual(flags,[True,False,False])
        self.assertAlmostEqual(surface,-.06+.001*58,places=6)
        self.assertEqual(submerged_grains([(0,0,.9)],water[:10],beaker),([False],None))
    def test_dissolution_is_linear_capped_and_only_while_submerged(self):
        m=DissolutionModel(2,.5,time_constant_s=10)
        m.step([True,False],4);self.assertAlmostEqual(m.dissolved_g(),.2)
        m.step([True,True],20);self.assertAlmostEqual(m.dissolved_g(),1.)
        self.assertTrue(m.complete())
        with self.assertRaises(ValueError):m.step([True],1)
    def test_region_accounting_beaker_to_tub(self):
        beaker=pose(z=.975);tub=pose(x=.3,z=.95)
        regions=[('in_beaker',beaker,('cylinder',)+BEAKER_INTERIOR),('in_tub',tub,('box',)+WASTE_TUB_INTERIOR)]
        points=[(0,0,.95),(.35,.03,.93),(.6,0,.9),(.6,0,1.3),(float('inf'),0,0)]
        r=classify_regions(points,regions,6,.008)
        self.assertEqual(r['counts'],dict(in_beaker=1,in_tub=1,spilled=1,in_flight=1,lost=2))
        self.assertEqual(r['accounted'],6)
    def test_concentration_of_target_recipe(self):
        self.assertAlmostEqual(solution_concentration(.5844,100),.1)
        self.assertAlmostEqual(solution_concentration(.5844,80),.125)
        self.assertIsNone(solution_concentration(.5,0))


if __name__=='__main__':unittest.main()
