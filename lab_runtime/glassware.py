"""Hollow scientific glassware models, with compound wall colliders.

Requires OpenUSD (usd-core locally; bundled with Isaac Sim). Dimensions are
project approximations, not manufacturer CAD or certified measurement devices.
"""
import math
from pathlib import Path
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

ROOT = Path(__file__).resolve().parents[1]

def content_geometry(kind,volume_ml):
    """Visual level follows the same interior cross-section as the graduations."""
    if kind not in ('beaker','graduated_cylinder'): raise ValueError('Unknown vessel')
    if not math.isfinite(volume_ml) or volume_ml<0: raise ValueError('Invalid visual volume')
    inner=.027 if kind=='beaker' else .022
    bottom=-.072 if kind=='beaker' else -.065
    height=volume_ml*1e-6/(math.pi*inner*inner)
    return inner-.0003,bottom,height

def material(stage, path, color, opacity=1.0):
    mat = UsdShade.Material.Define(stage,path)
    shader = UsdShade.Shader.Define(stage,path+'/Surface')
    shader.CreateIdAttr('UsdPreviewSurface')
    shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.15)
    shader.CreateInput('opacity',Sdf.ValueTypeNames.Float).Set(opacity)
    shader.CreateInput('ior',Sdf.ValueTypeNames.Float).Set(1.47)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
    return mat

def bind(prim,mat): UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)

def box(stage,path,pos,size,mat=None):
    cube=UsdGeom.Cube.Define(stage,path); cube.CreateSizeAttr(1)
    cube.AddTranslateOp().Set(Gf.Vec3d(*pos)); cube.AddScaleOp().Set(Gf.Vec3f(*size))
    if mat: bind(cube.GetPrim(),mat)
    return cube

SEGMENTS = {'0':'abcdef','1':'bc','2':'abdeg','3':'abcdg','4':'bcfg',
            '5':'acdfg','6':'acdefg','7':'abc','8':'abcdefg','9':'abcdfg'}

def digits(stage,path,text,center,ink):
    # Seven-segment printed volume numbers in a tangent plane on the front.
    w,h,t=.0028,.005,.0004
    shapes={'a':((0,h/2),(w,t)), 'g':((0,0),(w,t)), 'd':((0,-h/2),(w,t)),
            'b':((w/2,h/4),(t,h/2)), 'c':((w/2,-h/4),(t,h/2)),
            'f':((-w/2,h/4),(t,h/2)), 'e':((-w/2,-h/4),(t,h/2))}
    for index,char in enumerate(text):
        for segment in SEGMENTS[char]:
            (dx,dz),(sx,sz)=shapes[segment]
            x=center[0]+(index-(len(text)-1)/2)*(w+.001)+dx
            box(stage,f'{path}/d{index}_{segment}',[x,center[1],center[2]+dz],[sx,.0005,sz],ink)

def create_vessel(path,kind):
    stage=Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(stage,1)
    root=UsdGeom.Xform.Define(stage,'/Glassware'); stage.SetDefaultPrim(root.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(root.GetPrim()); UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(.08)
    # The salt jar is an opaque white reagent jar; glassware is translucent.
    glass=(material(stage,'/Glassware/Materials/Glass',(.93,.93,.9)) if kind=='salt_jar' else
           material(stage,'/Glassware/Materials/Glass',(.45,.78,.88),.6))
    rim=material(stage,'/Glassware/Materials/Rim',(.3,.65,.8),.9)
    ink=material(stage,'/Glassware/Materials/Ink',(.025,.04,.055))
    contact=UsdShade.Material.Define(stage,'/Glassware/Materials/Contact')
    physics=UsdPhysics.MaterialAPI.Apply(contact.GetPrim())
    physics.CreateStaticFrictionAttr(1.2); physics.CreateDynamicFrictionAttr(1.0); physics.CreateRestitutionAttr(0)
    radius,height,thickness={'beaker':(.03,.15,.003),'salt_jar':(.025,.07,.003)}.get(kind,(.024,.15,.002))  # cylinder: 15 cm so the 22 cm rod can reach in (rim 1.05 m)
    bottom=-height/2 + (.008 if kind=='graduated_cylinder' else 0)
    top=height/2; inner=radius-thickness; count=64
    points=[]
    for r,z in [(radius,bottom),(radius,top),(inner,bottom+thickness),(inner,top)]:
        for i in range(count):
            angle=2*math.pi*i/count
            # A small pouring lip near +X, visual only; circular wall collider below.
            spout = 1+.12*max(math.cos(angle),0)**16 if kind=='beaker' and z==top else 1
            points.append((r*spout*math.cos(angle),r*spout*math.sin(angle),z))
    faces=[]
    for i in range(count):
        j=(i+1)%count
        faces += [[i,j,count+j,count+i], [2*count+i,3*count+i,3*count+j,2*count+j],
                  [count+i,count+j,3*count+j,3*count+i]]
    faces += [list(reversed(range(count))),list(range(2*count,3*count))]
    mesh=UsdGeom.Mesh.Define(stage,'/Glassware/Vessel')
    mesh.CreatePointsAttr(points); mesh.CreateFaceVertexCountsAttr([len(f) for f in faces])
    mesh.CreateFaceVertexIndicesAttr([i for f in faces for i in f])
    mesh.CreateSubdivisionSchemeAttr('none'); mesh.CreateDoubleSidedAttr(True); bind(mesh.GetPrim(),glass)
    # Ring-shaped rim rendered as separate mesh strip, highlighting the opening.
    lip=UsdGeom.Mesh.Define(stage,'/Glassware/Rim')
    lip.CreatePointsAttr(points); lip.CreateFaceVertexCountsAttr([4]*count)
    lip.CreateFaceVertexIndicesAttr([v for i in range(count) for v in [count+i,count+(i+1)%count,3*count+(i+1)%count,3*count+i]])
    lip.CreateSubdivisionSchemeAttr('none'); lip.CreateDoubleSidedAttr(True); bind(lip.GetPrim(),rim)
    # Individual convex boxes form an open interior, instead of a solid hull.
    for i in range(24):
        angle=2*math.pi*i/24; middle=radius-thickness/2
        collider=box(stage,f'/Glassware/Colliders/Wall{i}',
                     [middle*math.cos(angle),middle*math.sin(angle),(bottom+top)/2],
                     [thickness,2*radius*math.tan(math.pi/24),top-bottom])
        rotate=collider.AddRotateZOp(); rotate.Set(math.degrees(angle))
        collider.SetXformOpOrder([UsdGeom.XformOp(collider.GetPrim().GetAttribute('xformOp:translate')),
                                 rotate,UsdGeom.XformOp(collider.GetPrim().GetAttribute('xformOp:scale'))])
        collider.CreateVisibilityAttr('invisible'); UsdPhysics.CollisionAPI.Apply(collider.GetPrim())
        UsdShade.MaterialBindingAPI.Apply(collider.GetPrim()).Bind(contact,materialPurpose='physics')
    base=UsdGeom.Cylinder.Define(stage,'/Glassware/Colliders/Bottom')
    base.CreateRadiusAttr(radius); base.CreateHeightAttr(thickness)
    base.AddTranslateOp().Set(Gf.Vec3d(0,0,bottom+thickness/2)); base.CreateVisibilityAttr('invisible')
    UsdPhysics.CollisionAPI.Apply(base.GetPrim())
    UsdShade.MaterialBindingAPI.Apply(base.GetPrim()).Bind(contact,materialPurpose='physics')
    if kind=='graduated_cylinder':
        foot=UsdGeom.Cylinder.Define(stage,'/Glassware/Foot'); foot.CreateRadiusAttr(.035); foot.CreateHeightAttr(.008)
        foot.AddTranslateOp().Set(Gf.Vec3d(0,0,-height/2+.004)); bind(foot.GetPrim(),rim)
        UsdPhysics.CollisionAPI.Apply(foot.GetPrim())
        UsdShade.MaterialBindingAPI.Apply(foot.GetPrim()).Bind(contact,materialPurpose='physics')
    if kind=='salt_jar':
        label=material(stage,'/Glassware/Materials/Label',(.1,.35,.8))
        box(stage,'/Glassware/Label',[0,-radius-.0006,0],[.03,.001,.03],label)
        root.GetPrim().SetCustomDataByKey('modeling_note','Procedural open reagent jar (lid removed); NaCl grains are PBD particles')
        stage.GetRootLayer().Save(); return
    increment=25 if kind=='beaker' else 10
    maximum=250 if kind=='beaker' else 100
    for ml in range(increment,maximum+1,increment):
        z=bottom+thickness+ml*1e-6/(math.pi*inner*inner)
        if z>top-.005: continue
        box(stage,f'/Glassware/Graduations/tick{ml}',[-.005,-radius-.0005,z],[.01,.0005,.0006],ink)
        if ml%(50 if kind=='beaker' else 20)==0:
            digits(stage,f'/Glassware/Graduations/label{ml}',str(ml),[.008,-radius-.0006,z],ink)
    root.GetPrim().SetCustomDataByKey('modeling_note','Procedural approximate glassware; not manufacturer CAD or certified volumetric calibration')
    stage.GetRootLayer().Save()

def main():
    folder=ROOT/'assets/glassware'; folder.mkdir(parents=True,exist_ok=True)
    for name in ('beaker','graduated_cylinder','salt_jar'):
        path=folder/(name+'.usda')
        if path.exists(): path.unlink()
        create_vessel(path,name)
        print('Created',path)

if __name__=='__main__': main()


def collider_boxes(stage,root_path,world_pose):
    """OBBs from authored colliders; cylinders/spheres use conservative enclosing boxes."""
    root=stage.GetPrimAtPath(root_path)
    if not root: raise ValueError('Missing collider root '+root_path)
    cache=UsdGeom.XformCache();inverse=cache.GetLocalToWorldTransform(root).GetInverse()
    result=[]
    for prim in Usd.PrimRange(root):
        if not prim.HasAPI(UsdPhysics.CollisionAPI): continue
        if UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() is False: continue
        if prim.IsA(UsdGeom.Cube):
            half=[UsdGeom.Cube(prim).GetSizeAttr().Get()/2]*3
        elif prim.IsA(UsdGeom.Cylinder):
            cyl=UsdGeom.Cylinder(prim);half=[cyl.GetRadiusAttr().Get()]*3
            half[{'X':0,'Y':1,'Z':2}[cyl.GetAxisAttr().Get()]]=cyl.GetHeightAttr().Get()/2
        elif prim.IsA(UsdGeom.Sphere): half=[UsdGeom.Sphere(prim).GetRadiusAttr().Get()]*3
        else: raise ValueError('Unsupported collider for pour check: '+str(prim.GetPath()))
        local=cache.GetLocalToWorldTransform(prim)*inverse
        local=[[float(local[j][i]) for j in range(4)] for i in range(4)]
        matrix=[[sum(world_pose[i][k]*local[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
        columns=[tuple(matrix[i][j] for i in range(3)) for j in range(3)]
        scales=[math.sqrt(sum(v*v for v in column)) for column in columns]
        if min(scales)<1e-12:raise ValueError('Degenerate collider transform')
        axes=[tuple(v/scales[i] for v in column) for i,column in enumerate(columns)]
        if any(abs(sum(x*y for x,y in zip(axes[i],axes[j])))>1e-5 for i in range(3) for j in range(i)):
            raise ValueError('Sheared collider transform is unsupported')
        result.append({'path':str(prim.GetPath()),'center':tuple(matrix[i][3] for i in range(3)),
                       'axes':axes,'half':tuple(half[i]*scales[i] for i in range(3)),
                       'aabb_half':tuple(sum(half[k]*scales[k]*abs(axes[k][i]) for k in range(3)) for i in range(3))})
    if not result: raise ValueError('No colliders under '+root_path)
    return result
