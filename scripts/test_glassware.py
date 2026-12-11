"""Validate hollow-geometry construction without claiming simulator success."""
import unittest
import sys
from pathlib import Path
try:
    from pxr import Usd,UsdGeom,UsdPhysics
except ImportError:
    Usd=None
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
@unittest.skipIf(Usd is None,'optional usd-core required')
class GlasswareTests(unittest.TestCase):
    def test_particle_floor_preserves_interior_and_covers_inner_disk(self):
        import math
        from lab_runtime.liquid import author_particle_bottoms
        from lab_runtime.glassware import collider_boxes
        stage=Usd.Stage.CreateInMemory()
        identity=[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]
        for name in ('beaker','graduated_cylinder'):
            stage.DefinePrim('/World/'+name).GetReferences().AddReference(str(ROOT/'assets/glassware'/f'{name}.usda'))
        author_particle_bottoms(stage)
        for name,radius,floor in [('beaker',.027,-.072),('graduated_cylinder',.016,-.115)]:
            plates=collider_boxes(stage,'/World/'+name+'/Colliders/Bottom',identity)
            # collider_boxes uses the requested root frame; compare local floor.
            for angle in range(360):
                point=(radius*math.cos(math.radians(angle)),radius*math.sin(math.radians(angle)),0)
                self.assertTrue(any(all(abs(sum((point[j]-p['center'][j])*p['axes'][i][j] for j in range(2)))<=p['half'][i]+1e-8 for i in (0,1)) for p in plates))
            bottom=UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath('/World/'+name+'/Colliders/Bottom'))
            self.assertAlmostEqual(bottom.ExtractTranslation()[2]+plates[0]['center'][2]+plates[0]['half'][2],floor,places=6)

    def test_collider_boxes_preserve_open_interior_and_detect_wall_clipping(self):
        from lab_runtime.glassware import collider_boxes
        from lab_runtime.skills import boxes_overlap
        stage=Usd.Stage.Open(str(ROOT/'assets/glassware/beaker.usda'))
        identity=[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]
        walls=collider_boxes(stage,'/Glassware',identity)
        test={'center':(0,0,0),'axes':[(1,0,0),(0,1,0),(0,0,1)],'half':(.005,.005,.005)}
        self.assertFalse(any(boxes_overlap(test,b,.003) for b in walls))
        test['center']=(.0285,0,0)
        self.assertTrue(any(boxes_overlap(test,b,.003) for b in walls))
    def test_collider_boxes_apply_rotated_translated_vessel_pose(self):
        from lab_runtime.glassware import collider_boxes
        stage=Usd.Stage.Open(str(ROOT/'assets/glassware/beaker.usda'))
        pose=[[0,-1,0,2],[1,0,0,3],[0,0,1,4],[0,0,0,1]]
        wall=next(b for b in collider_boxes(stage,'/Glassware',pose) if b['path'].endswith('/Wall0'))
        self.assertAlmostEqual(wall['center'][0],2)
        self.assertAlmostEqual(wall['center'][1],3.0285,places=6)
        self.assertAlmostEqual(wall['center'][2],4)
    def test_balance_replaces_solid_proxy_and_preserves_pan_height(self):
        from lab_runtime.scene import author_balance
        stage=Usd.Stage.CreateInMemory()
        cube=UsdGeom.Cube.Define(stage,'/World/balance')
        cube.AddTranslateOp(); cube.AddScaleOp().Set((.35,.35,.14))
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        author_balance(stage)
        root=stage.GetPrimAtPath('/World/balance')
        self.assertEqual(root.GetTypeName(),'Xform')
        self.assertFalse(root.HasAPI(UsdPhysics.CollisionAPI))
        pan=UsdGeom.Cylinder(stage.GetPrimAtPath('/World/balance/Pan'))
        transform=UsdGeom.XformCache().GetLocalToWorldTransform(pan.GetPrim())
        self.assertAlmostEqual(transform.ExtractTranslation()[2]+pan.GetHeightAttr().Get()/2,1.04)
        self.assertTrue(pan.GetPrim().HasAPI(UsdPhysics.CollisionAPI))
    def test_modeled_liquid_level_matches_authored_volume_marks(self):
        from lab_runtime.glassware import content_geometry
        for name,amount in [('beaker',100),('graduated_cylinder',80)]:
            stage=Usd.Stage.Open(str(ROOT/'assets/glassware'/f'{name}.usda'))
            marker=stage.GetPrimAtPath(f'/Glassware/Graduations/tick{amount}')
            z=marker.GetAttribute('xformOp:translate').Get()[2]
            radius,bottom,height=content_geometry(name,amount)
            self.assertAlmostEqual(bottom+height,z,places=6)
            self.assertGreater(radius,0)
    def test_vessels_have_open_wall_colliders(self):
        for name,count in [('beaker',25),('graduated_cylinder',26)]:
            with self.subTest(name=name):
                stage=Usd.Stage.Open(str(ROOT/'assets/glassware'/f'{name}.usda'))
                root=stage.GetDefaultPrim()
                self.assertEqual(root.GetTypeName(),'Xform')
                self.assertTrue(root.HasAPI(UsdPhysics.RigidBodyAPI))
                self.assertFalse(root.HasAPI(UsdPhysics.CollisionAPI))
                colliders=[p for p in stage.Traverse() if p.HasAPI(UsdPhysics.CollisionAPI)]
                self.assertEqual(len(colliders),count)
                self.assertTrue(stage.GetPrimAtPath('/Glassware/Graduations'))
                mesh=UsdGeom.Mesh(stage.GetPrimAtPath('/Glassware/Vessel'))
                self.assertEqual(sum(mesh.GetFaceVertexCountsAttr().Get()),len(mesh.GetFaceVertexIndicesAttr().Get()))
                # Wall top has annular quads; a solid top cap would obstruct pouring.
                wall=UsdGeom.Cube(stage.GetPrimAtPath('/Glassware/Colliders/Wall0'))
                self.assertEqual([op.GetOpName() for op in wall.GetOrderedXformOps()],['xformOp:translate','xformOp:rotateZ','xformOp:scale'])
if __name__=='__main__': unittest.main()
