"""Generate an ASCII OpenUSD proxy stage using only the Python standard library.
No Isaac Sim imports are needed. Physics attributes are authored, NOT validated.
"""
import argparse
import json
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
def build(layout):
    lines = ['#usda 1.0', '(', '    defaultPrim = "World"', '    metersPerUnit = 1', '    upAxis = "Z"', '    kilogramsPerUnit = 1', ')', 'def Xform "World" {', 'def PhysicsScene "Physics" {', '    vector3f physics:gravityDirection = (0, 0, -1)', '    float physics:gravityMagnitude = 9.81', '}', 'def Material "ContactMaterial" (prepend apiSchemas = ["PhysicsMaterialAPI"]) {', '    float physics:staticFriction = 0.5', '    float physics:dynamicFriction = 0.5', '    float physics:restitution = 0', '}']
    def vec(v): return '(' + ', '.join(str(float(x)) for x in v) + ')'
    def box(name, center, size, dynamic=False, mass=.15, color=(.45,.6,.7)):
        # Each primitive is a separate static collider or dynamic rigid body.
        api = '["PhysicsCollisionAPI", "MaterialBindingAPI"' + (', "PhysicsRigidBodyAPI", "PhysicsMassAPI"' if dynamic else '') + ']'
        lines.extend([f'def Cube "{name}" (prepend apiSchemas = {api}) {{', '    double size = 1', f'    double3 xformOp:translate = {vec(center)}', f'    float3 xformOp:scale = {vec(size)}', '    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]', f'    color3f[] primvars:displayColor = [{vec(color)}]', '    bool physics:collisionEnabled = true', '    rel material:binding:physics = </World/ContactMaterial>'])
        if dynamic: lines.extend(['    bool physics:rigidBodyEnabled = true', f'    float physics:mass = {mass}'])
        lines.append('}')
    x,y,h = (layout['dimensions_m'][k] for k in ('x','y','height')); t = layout['wall_thickness_m']
    box('Floor',[0,0,-.05],[x,y,.1])
    for name,c,s in [('North',[0,(y-t)/2,h/2],[x,t,h]),('South',[0,-(y-t)/2,h/2],[x,t,h]),('East',[(x-t)/2,0,h/2],[t,y,h]),('West',[-(x-t)/2,0,h/2],[t,y,h])]: box(name,c,s)
    for o in layout['objects']:
        name = o['id']; p = o['position']; s = o['size']; geometry = o.get('geometry')
        if geometry in ('open_shelf','table'):
            top = o.get('shelf_top_m',p[2]+s[2]/2)
            box(name+'_top',[p[0],p[1],top-.025],[s[0],s[1],.05])
            for i,(dx,dy) in enumerate([(-1,-1),(-1,1),(1,-1),(1,1)]):
                box(name+f'_leg_{i}',[p[0]+dx*(s[0]/2-.04),p[1]+dy*(s[1]/2-.04),(top-.05)/2],[.05,.05,top-.05])
        else: box(name,p,s,o.get('portable',False),o['physics'].get('mass_kg',.15))
    lines.extend(['def DomeLight "Light" {', '    float inputs:intensity = 700', '}','def Camera "Overview" {', '    double3 xformOp:translate = (0, 0, 18)', '    uniform token[] xformOpOrder = ["xformOp:translate"]', '    float focalLength = 18', '}', '}'])
    return '\n'.join(lines)+'\n'
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',type=Path,default=ROOT/'configs/lab_layout.json')
    parser.add_argument('--output',type=Path,default=ROOT/'scenes/chemistry_lab.usda')
    args = parser.parse_args()
    layout = json.loads(args.config.read_text(encoding='utf-8'))
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(build(layout),encoding='utf-8')
    print(f'Wrote {args.output}: proxy physics authored; simulator validation still required')
if __name__ == '__main__': main()
