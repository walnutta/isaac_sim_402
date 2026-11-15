"""Prototype USD geometry generator. Requires Isaac Sim / OpenUSD pxr; not executable offline.

Use inside Isaac Sim Script Editor with a new stage. Generates floor, walls,
functional zone visual markers and box proxies. Physics and robot setup are NOT implemented.
"""
import json
from pathlib import Path
from pxr import Gf, UsdGeom
import omni.usd

# Set path to your project config when running from Isaac Sim Script Editor.
CONFIG_PATH = '/workspace/isaac-lab/configs/lab_layout.json'
layout=json.loads(Path(CONFIG_PATH).read_text())
stage=omni.usd.get_context().get_stage()
UsdGeom.SetStageMetersPerUnit(stage, 1.0)

def cube(path,center,size,color=None):
    prim=UsdGeom.Cube.Define(stage,path)
    prim.CreateSizeAttr(1.0)
    prim.AddTranslateOp().Set(Gf.Vec3d(*map(float,center)))
    prim.AddScaleOp().Set(Gf.Vec3f(*map(float,size)))
    if color is not None:prim.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    return prim

cube('/World/Floor',[0,0,-0.05],[12,13,0.1],[0.62,0.65,0.7])
for name,xyz,sz in [
 ('North',[0,6.45,1.6],[12,0.1,3.2]),
 ('South',[0,-6.45,1.6],[12,0.1,3.2]),
 ('West',[-5.95,0,1.6],[0.1,13,3.2]),
 ('East',[5.95,0,1.6],[0.1,13,3.2])]:
    cube('/World/Walls/'+name,xyz,sz,[0.8,0.83,0.87])
for obj in layout['objects']:
    tag=obj['id'].replace('-','_')
    cube('/World/Equipment/'+tag,obj['position'],obj['size'],[0.45,0.6,0.7] if not obj.get('portable') else [0.77,0.66,0.35])
print('Created static proxy geometry (no collisions or robot). Save stage as scenes/chemistry_lab.usd.')
