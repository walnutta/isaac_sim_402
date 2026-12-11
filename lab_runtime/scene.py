"""Create a separate collection scene from the untouched lab and robot baseline."""

def configure_contacts(stage):
    from pxr import PhysxSchema, UsdPhysics
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if any(path.startswith('/World/'+name) for name in ('beaker','graduated_cylinder','stirring_rod','nacl_bottle','water_bottle','weigh_boat','salt_jar')) or ('finger' in path and path.startswith('/World/Robot')):
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                api = PhysxSchema.PhysxCollisionAPI.Apply(prim)
                api.CreateContactOffsetAttr(.001)
                api.CreateRestOffsetAttr(0)
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                body = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
                body.CreateSolverPositionIterationCountAttr(64)
                body.CreateSolverVelocityIterationCountAttr(16)
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            articulation=PhysxSchema.PhysxArticulationAPI.Apply(prim)
            articulation.CreateSolverPositionIterationCountAttr(64)
            articulation.CreateSolverVelocityIterationCountAttr(16)
        if prim.GetName() in ('panda_finger_joint1', 'panda_finger_joint2'):
            drive = UsdPhysics.DriveAPI.Get(prim, 'linear')
            drive.CreateStiffnessAttr(3000)
            drive.CreateDampingAttr(150)
            drive.CreateMaxForceAttr(30)

async def prepare_collection_scene():
    import omni.timeline
    import omni.kit.app
    import omni.usd
    omni.timeline.get_timeline_interface().stop()
    await omni.kit.app.get_app().next_update_async()
    context = omni.usd.get_context()
    await context.open_stage_async('/workspace/chemistry_lab_robot.usda')
    context.get_stage().GetRootLayer().Export('/workspace/phase1_collection.usda')
    # Replaying must reload the overwritten layer rather than reuse edited cached data.
    from pxr import Sdf
    cached=Sdf.Layer.Find('/workspace/phase1_collection.usda')
    if cached: cached.Reload(True)
    await context.open_stage_async('/workspace/phase1_collection.usda')
    stage = context.get_stage()
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade
    def set_cube(name, position, size):
        prim = stage.GetPrimAtPath('/World/'+name)
        prim.GetAttribute('xformOp:translate').Set(Gf.Vec3d(*position))
        prim.GetAttribute('xformOp:scale').Set(Gf.Vec3f(*size))
        return prim
    # Reachable open shelf and procedural glassware in a separate test scene.
    set_cube('glassware_cabinet_top',[-5.05,-2.,.775],[.8,1.5,.05])
    for i,(dx,dy) in enumerate([(-1,-1),(-1,1),(1,-1),(1,1)]):
        set_cube(f'glassware_cabinet_leg_{i}',[-5.05+dx*.36,-2+dy*.71,.375],[.05,.05,.75])
    for name, pos in [('beaker',[-4.76,-2.4,.875]),('graduated_cylinder',[-4.76,-1.9,.875])]:
        prim = UsdGeom.Xform.Define(stage,'/World/'+name).GetPrim()
        prim.GetReferences().AddReference('phase1/glassware/'+name+'.usda')
        # Override the original Cube type and its root collider, leaving child wall colliders.
        prim.RemoveAPI(UsdPhysics.CollisionAPI)
        translate=UsdGeom.XformOp(prim.GetAttribute('xformOp:translate'))
        translate.Set(Gf.Vec3d(*pos)); UsdGeom.Xformable(prim).SetXformOpOrder([translate])
        orient_attr=prim.GetAttribute('xformOp:orient')
        orient=UsdGeom.XformOp(orient_attr) if orient_attr else UsdGeom.Xformable(prim).AddOrientOp()
        orient.Set(Gf.Quatf(1) if orient.GetPrecision()==UsdGeom.XformOp.PrecisionFloat else Gf.Quatd(1))
        UsdGeom.Xformable(prim).SetXformOpOrder([translate,orient])
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(.08)
    rod=UsdGeom.Cylinder.Define(stage,'/World/stirring_rod')
    rod.CreateRadiusAttr(.006); rod.CreateHeightAttr(.22)
    translate=UsdGeom.XformOp(rod.GetPrim().GetAttribute('xformOp:translate'))
    translate.Set(Gf.Vec3d(-5.05,-1.6,.91)); rod.SetXformOpOrder([translate])
    material = UsdShade.Material.Define(stage,'/World/GraspMaterial')
    contact = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    contact.CreateStaticFrictionAttr(1.2); contact.CreateDynamicFrictionAttr(1.0); contact.CreateRestitutionAttr(0)
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if path in ('/World/beaker','/World/graduated_cylinder') or ('finger' in path and prim.HasAPI(UsdPhysics.CollisionAPI)):
            UsdShade.MaterialBindingAPI.Apply(prim)
            prim.CreateRelationship('material:binding:physics').SetTargets([material.GetPath()])
        if prim.GetName() in ('panda_finger_joint1','panda_finger_joint2'):
            drive = UsdPhysics.DriveAPI.Get(prim,'linear')
            drive.GetTargetPositionAttr().Set(.04)
            drive.CreateStiffnessAttr(1200); drive.CreateDampingAttr(100); drive.CreateMaxForceAttr(20)
    configure_contacts(stage)
    camera=UsdGeom.Camera.Define(stage,'/World/CollectionCamera')
    matrix=Gf.Matrix4d().SetLookAt(Gf.Vec3d(-.5,-.5,4.5),Gf.Vec3d(-4.1,-3.,.7),Gf.Vec3d(0,0,1)).GetInverse()
    UsdGeom.Xformable(camera).MakeMatrixXform().Set(matrix)
    camera.GetFocalLengthAttr().Set(24)
    camera.CreateClippingRangeAttr(Gf.Vec2f(.01,100))
    from omni.kit.viewport.utility import get_active_viewport
    get_active_viewport().camera_path='/World/CollectionCamera'
    stage.GetRootLayer().Save()
    return stage


async def prepare_experiment_scene():
    """Keep the tested vessels; author graspable reagent bottles and a weigh tray."""
    import json
    from pathlib import Path
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade
    from .glassware import material, bind, box
    stage=await prepare_collection_scene()
    config=json.loads(Path('/workspace/phase1/config.json').read_text())['full_experiment']
    def root(name,pos,mass=None):
        prim=UsdGeom.Xform.Define(stage,'/World/'+name).GetPrim()
        prim.RemoveAPI(UsdPhysics.CollisionAPI)
        xf=UsdGeom.Xformable(prim)
        translate=prim.GetAttribute('xformOp:translate')
        op=UsdGeom.XformOp(translate) if translate else xf.AddTranslateOp()
        op.Set(Gf.Vec3d(*pos)); xf.SetXformOpOrder([op])
        if mass is not None:
            attr=prim.GetAttribute('xformOp:orient')
            orient=UsdGeom.XformOp(attr) if attr else xf.AddOrientOp()
            orient.Set(Gf.Quatf(1) if orient.GetPrecision()==UsdGeom.XformOp.PrecisionFloat else Gf.Quatd(1))
            xf.SetXformOpOrder([op,orient])
            UsdPhysics.RigidBodyAPI.Apply(prim)
            UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(mass)
        return prim
    for name in ('chemical_shelf',):
        prim=stage.GetPrimAtPath('/World/'+name+'_top')
        prim.GetAttribute('xformOp:translate').Set(Gf.Vec3d(-4.7,3.7,.775))
        for i,(dx,dy) in enumerate([(-1,-1),(-1,1),(1,-1),(1,1)]):
            prim=stage.GetPrimAtPath(f'/World/{name}_leg_{i}')
            prim.GetAttribute('xformOp:translate').Set(Gf.Vec3d(-4.7+dx*.36,3.7+dy*1.21,.375))
            prim.GetAttribute('xformOp:scale').Set(Gf.Vec3f(.05,.05,.75))
    for name in ('nacl_bottle','water_bottle'):
        prim=root(name,config['homes'][name],.08)
        mat=material(stage,'/World/'+name+'/Material',(.85,.88,.9) if name=='nacl_bottle' else (.25,.65,.9),.95)
        for part,radius,height,z in [('Body',.025,.19,-.02),('Foot',.035,.012,-.109),('Neck',.014,.025,.0875),('Cap',.017,.015,.1075)]:
            cyl=UsdGeom.Cylinder.Define(stage,f'/World/{name}/{part}')
            cyl.CreateRadiusAttr(radius); cyl.CreateHeightAttr(height)
            cyl.AddTranslateOp().Set(Gf.Vec3d(0,0,z)); bind(cyl.GetPrim(),mat)
            UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
        label=material(stage,'/World/'+name+'/LabelMaterial',(.95,.95,.95))
        box(stage,'/World/'+name+'/Label',[0,-.025,0],[.035,.001,.06],label)
        prim.CreateAttribute('lab:label',Sdf.ValueTypeNames.String).Set('NaCl' if name=='nacl_bottle' else 'Distilled water')
    prim=root('weigh_boat',config['homes']['weigh_boat'],.015)
    mat=material(stage,'/World/weigh_boat/Material',(.95,.95,.95))
    for label,pos,size in [('Bottom',[0,0,-.011],[.05,.05,.003]),('Front',[0,-.024,0],[.05,.002,.025]),('Back',[0,.024,0],[.05,.002,.025]),('Left',[-.024,0,0],[.002,.05,.025]),('Right',[.024,0,0],[.002,.05,.025])]:
        cube=box(stage,'/World/weigh_boat/'+label,pos,size,mat)
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    # A slim upright rod is modeled as a cylinder, not a cube proxy.
    rod=stage.GetPrimAtPath('/World/stirring_rod')
    rod.GetAttribute('xformOp:translate').Set(Gf.Vec3d(*config['homes']['stirring_rod']))
    UsdPhysics.MassAPI.Apply(rod).CreateMassAttr(.015)
    # Move the balance to the reachable front of its table.
    balance=stage.GetPrimAtPath('/World/balance')
    balance.GetAttribute('xformOp:translate').Set(Gf.Vec3d(3.5,3.4,.97))
    author_balance(stage)
    # Sink: its own counter beside the workbench (recessed basin + faucet), see build_sink.
    build_sink(stage,root)
    root('waste_bin',[4.7,-1.7,0])
    binmat=material(stage,'/World/BinMaterial',(.2,.28,.3))
    for label,pos,size in [('Bottom',[0,0,.025],[.55,.55,.05]),('Front',[0,-.26,.475],[.55,.03,.85]),('Back',[0,.26,.475],[.55,.03,.85]),('Left',[-.26,0,.475],[.03,.49,.85]),('Right',[.26,0,.475],[.03,.49,.85])]:
        cube=box(stage,'/World/waste_bin/'+label,pos,size,binmat); UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    # Share the existing contact material across all manipulable bodies.
    contact=stage.GetPrimAtPath('/World/GraspMaterial')
    for name in config['homes']:
        prim=stage.GetPrimAtPath('/World/'+name)
        UsdShade.MaterialBindingAPI.Apply(prim)
        prim.CreateRelationship('material:binding:physics').SetTargets([contact.GetPath()])
    configure_contacts(stage)
    stage.GetRootLayer().Save()
    return stage


# Sink counter right of the workbench (bench spans x -5.0..-2.0; prep area ends at x -0.5). Open legs so the base can tuck in.
SINK_CENTER=(-1.1,-4.2)                 # counter centre (x, y); counter 1.2 x 0.9 m, top 0.93 m
SINK_BASIN=((-1.45,-.75),(-4.30,-3.86),.74)   # inner x range, inner y range, floor top z
SINK_SPOTS={'beaker':[-1.30,-3.95,.815],'graduated_cylinder':[-1.10,-3.95,.815],'stirring_rod':[-.90,-3.95,.85]}
SINK_RECT=(-1.7,-.5,-4.65,-3.75)       # furniture footprint for base-route checks


def build_sink(stage,root):
    """Static sink counter: steel basin set into a counter top, four legs, visual faucet."""
    from pxr import UsdGeom,UsdPhysics
    from .glassware import material,box,bind
    cx,cy=SINK_CENTER;(x0,x1),(y0,y1),floor=SINK_BASIN;top=.93;t=.025
    stale=stage.GetPrimAtPath('/World/sink_station')
    if stale: stage.RemovePrim('/World/sink_station')   # the old far-wall basin table
    root('sink_station',[cx,cy,0])
    steel=material(stage,'/World/SinkSteel',(.62,.65,.68))
    counter=material(stage,'/World/SinkCounter',(.86,.87,.88))
    chrome=material(stage,'/World/FaucetChrome',(.8,.8,.83))
    def part(label,x,y,z,size,mat,collide=True):
        cube=box(stage,'/World/sink_station/'+label,[x-cx,y-cy,z],size,mat)
        if collide: UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    mx,my=(x0+x1)/2,(y0+y1)/2;w,d=x1-x0,y1-y0
    part('BasinFloor',mx,my,floor-t/2,[w+2*t,d+2*t,t],steel)
    h=top-floor;zc=floor+h/2
    part('BasinFront',mx,y1+t/2,zc,[w+2*t,t,h],steel); part('BasinBack',mx,y0-t/2,zc,[w+2*t,t,h],steel)
    part('BasinLeft',x0-t/2,my,zc,[t,d,h],steel); part('BasinRight',x1+t/2,my,zc,[t,d,h],steel)
    xa,xb,ya,yb=SINK_RECT;slab=.03;zs=top-slab/2
    part('TopFront',cx,(y1+t+yb)/2,zs,[xb-xa,yb-(y1+t),slab],counter)
    part('TopBack',cx,(ya+y0-t)/2,zs,[xb-xa,(y0-t)-ya,slab],counter)
    part('TopLeft',(xa+x0-t)/2,my,zs,[(x0-t)-xa,d+2*t,slab],counter)
    part('TopRight',(x1+t+xb)/2,my,zs,[xb-(x1+t),d+2*t,slab],counter)
    for i,(dx,dy) in enumerate([(-1,-1),(-1,1),(1,-1),(1,1)]):
        part(f'Leg{i}',cx+dx*.55,cy+dy*.4,(top-slab)/2,[.05,.05,top-slab],counter)
    col=UsdGeom.Cylinder.Define(stage,'/World/sink_station/FaucetColumn')
    col.CreateRadiusAttr(.015);col.CreateHeightAttr(.25);col.AddTranslateOp().Set((mx-cx,(ya+y0)/2-cy,top+.125));bind(col.GetPrim(),chrome)
    spout=UsdGeom.Cylinder.Define(stage,'/World/sink_station/FaucetSpout')
    spout.CreateRadiusAttr(.012);spout.CreateHeightAttr(.2);spout.CreateAxisAttr('Y')
    spout.AddTranslateOp().Set((mx-cx,(ya+y0)/2-cy+.1,top+.24));bind(spout.GetPrim(),chrome)
    stage.GetPrimAtPath('/World/sink_station').CreateAttribute('lab:label',__import__('pxr').Sdf.ValueTypeNames.String).Set('Sink')


WASTE_TUB_CENTER=(-4.05,-4.05,.95)   # on the workbench, between the stirring rod and the beaker


def add_waste_tub(stage,center=WASTE_TUB_CENTER):
    """Static, labelled open tub (200 x 160 x 100 mm, 6 mm walls) for spent salt solution.

    Interior matches liquid.WASTE_TUB_INTERIOR and skills.POUR_GEOMETRY['waste_tub'].
    """
    from pxr import Gf,Sdf,UsdGeom,UsdPhysics
    from .glassware import box,material
    path='/World/waste_tub'
    if stage.GetPrimAtPath(path):stage.RemovePrim(path)
    root=UsdGeom.Xform.Define(stage,path)
    root.AddTranslateOp().Set(Gf.Vec3d(*center))
    mat=material(stage,path+'/Material',(.95,.55,.1))
    for label,pos,size in [('Bottom',[0,0,-.047],[.2,.16,.006]),('Front',[0,-.077,0],[.2,.006,.1]),
                           ('Back',[0,.077,0],[.2,.006,.1]),('Left',[-.097,0,0],[.006,.148,.1]),
                           ('Right',[.097,0,0],[.006,.148,.1])]:
        cube=box(stage,path+'/'+label,pos,size,mat)
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    root.GetPrim().CreateAttribute('lab:label',Sdf.ValueTypeNames.String).Set('Aqueous NaCl waste')
    return root.GetPrim()


def author_balance(stage):
    """A low base and raised pan leave clearance beside the weighing surface."""
    from pxr import Gf,UsdGeom,UsdPhysics
    from .glassware import material,bind,box
    prim=UsdGeom.Xform.Define(stage,'/World/balance').GetPrim()
    prim.RemoveAPI(UsdPhysics.CollisionAPI)
    xf=UsdGeom.Xformable(prim)
    attr=prim.GetAttribute('xformOp:translate')
    op=UsdGeom.XformOp(attr) if attr else xf.AddTranslateOp()
    op.Set(Gf.Vec3d(3.5,3.4,.97)); xf.SetXformOpOrder([op])
    if stage.GetPrimAtPath('/World/balance/Base'): return
    mat=material(stage,'/World/balance/Material',(.25,.3,.34))
    base=box(stage,'/World/balance/Base',[0,0,-.05],[.35,.30,.04],mat)
    UsdPhysics.CollisionAPI.Apply(base.GetPrim())
    for name,radius,height,z in [('Pedestal',.04,.07,.005),('Pan',.07,.03,.055)]:
        cyl=UsdGeom.Cylinder.Define(stage,'/World/balance/'+name)
        cyl.CreateRadiusAttr(radius); cyl.CreateHeightAttr(height)
        cyl.AddTranslateOp().Set(Gf.Vec3d(0,0,z)); bind(cyl.GetPrim(),mat)
        UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
    console=box(stage,'/World/balance/Console',[0,.14,.01],[.25,.05,.08],mat)
    UsdPhysics.CollisionAPI.Apply(console.GetPrim())
    screen=material(stage,'/World/balance/ScreenMaterial',(.1,.4,.2))
    box(stage,'/World/balance/Screen',[0,-.176,-.047],[.16,.001,.025],screen)


# ---- Three-table sequence (user spec): A = workbench, B = supply table, C = dump table by the sink.
# Robot faces -y at Table A and C (base y -3.4 / -3.2) and +y at Table B (base y -2.15).
TABLE_B_RECT=(-3.4,-2.2,-1.6,-.9)
TABLE_C_RECT=(-.3,.5,-4.45,-3.75)
LAB={
    # Water beaker (wide, spouted) on table B; graduated cylinder (mixing vessel) on table A.
    # Beaker z .982: its GPU particle floor plate reaches 7 mm below the glass; at .975 the plate
    # started inside the table, the beaker popped up and squeezed water out (swap runs 1-2).
    'start':{'beaker':[-3.05,-1.5,.982],'salt_jar':[-2.55,-1.5,.935],
             'weigh_boat':[-3.75,-4.05,.9125],'graduated_cylinder':[-3.25,-4.05,.975],
             # Rod rest right beside the cylinder, between it and the scale (user, 2026-12-11).
             'stirring_rod':[-3.43,-4.08,.926]},
    'slots':{'A_water_spot':[-2.75,-4.05,.982],'A_salt_spot':[-2.35,-4.05,.935],
             'scale_pan':[-4.15,-4.05,.9725],
             # After stirring the rod goes back on its rest next to the cylinder (user, 2026-12-11):
             # 18 cm from its axis; the ~20 cm wide hand clears the glass by ~5 cm.
             'A_rod_rest':[-3.43,-4.08,.926],
             'sink_basin':[-1.30,-3.95,.815]},
    'scale':[-4.15,-4.05,.9],'rod_rest':[-3.43,-4.08,.9],'tank':[.1,-3.86,.95],
}


def _table(stage,name,rect,top=.9):
    from pxr import UsdPhysics
    from .glassware import material,box
    x0,x1,y0,y1=rect;mat=material(stage,'/World/'+name+'_material',(.55,.42,.3))
    if stage.GetPrimAtPath('/World/'+name):stage.RemovePrim('/World/'+name)
    c=box(stage,'/World/'+name+'/top',[(x0+x1)/2,(y0+y1)/2,top-.025],[x1-x0,y1-y0,.05],mat)
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    for i,(x,y) in enumerate([(x0+.04,y0+.04),(x0+.04,y1-.04),(x1-.04,y0+.04),(x1-.04,y1-.04)]):
        leg=box(stage,f'/World/{name}/leg{i}',[x,y,(top-.05)/2],[.05,.05,top-.05],mat)
        UsdPhysics.CollisionAPI.Apply(leg.GetPrim())


SEG={'0':'abcdef','1':'bc','2':'abdeg','3':'abcdg','4':'bcfg','5':'acdfg','6':'acdefg','7':'abc','8':'abcdefg','9':'abcdfg'}


def build_scale(stage):
    """Precision balance on Table A: small pan (fingers clear it), console and a 7-segment
    display facing the front camera (-y). The reading is a modeled load cell (see set_scale)."""
    from pxr import Gf,UsdGeom,UsdPhysics
    from .glassware import material,box,bind
    path='/World/lab_scale'
    if stage.GetPrimAtPath(path):stage.RemovePrim(path)
    x,y,z=LAB['scale'];root=UsdGeom.Xform.Define(stage,path);root.AddTranslateOp().Set(Gf.Vec3d(x,y,z))
    body=material(stage,path+'/Body',(.82,.83,.85));dark=material(stage,path+'/Dark',(.05,.07,.06))
    lit=material(stage,path+'/Lit',(.2,1.,.35))
    for label,pos,size,mat in [('Base',[0,0,.015],[.18,.20,.03],body),('Console',[0,-.085,.045],[.18,.04,.09],body)]:
        UsdPhysics.CollisionAPI.Apply(box(stage,path+'/'+label,pos,size,mat).GetPrim())
    for label,r,h,zc in [('Pedestal',.012,.02,.04),('Pan',.022,.01,.055)]:
        c=UsdGeom.Cylinder.Define(stage,path+'/'+label);c.CreateRadiusAttr(r);c.CreateHeightAttr(h)
        c.AddTranslateOp().Set(Gf.Vec3d(0,0,zc));bind(c.GetPrim(),body);UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    box(stage,path+'/Screen',[0,-.1056,.05],[.13,.001,.04],dark)
    w,h,t=.009,.016,.0018;yf=-.1068
    shapes={'a':((0,h/2),(w,t)),'g':((0,0),(w,t)),'d':((0,-h/2),(w,t)),'b':((w/2,h/4),(t,h/2)),
            'c':((w/2,-h/4),(t,h/2)),'f':((-w/2,h/4),(t,h/2)),'e':((-w/2,-h/4),(t,h/2))}
    for i in range(5):                        # d.dddd grams
        cx=-.045+i*.017+(.006 if i else 0)
        for seg,((dx,dz),(sx,sz)) in shapes.items():
            box(stage,f'{path}/Digits/d{i}_{seg}',[cx+dx,yf,.05+dz],[sx,.001,sz],lit)
    box(stage,path+'/Digits/point',[-.045+.0115,yf,.05-h/2],[t,.001,t],lit)
    box(stage,path+'/Digits/unit_g',[.052,yf,.05-.004],[.005,.001,.008],lit)
    set_scale(stage,0.)
    return root


def set_scale(stage,grams):
    """Show grams as d.dddd on the display (render-only prims; no physics change)."""
    from pxr import UsdGeom
    text='{:.4f}'.format(max(0.,min(grams,9.9999))).replace('.','')
    for i,ch in enumerate(text):
        on=SEG[ch]
        for seg in 'abcdefg':
            prim=stage.GetPrimAtPath(f'/World/lab_scale/Digits/d{i}_{seg}')
            if prim:UsdGeom.Imageable(prim).GetVisibilityAttr().Set('inherited' if seg in on else 'invisible')


def build_sequence_scene(stage):
    """Tables B and C, scale, rod rest, salt jar and the dump tank on Table C."""
    from pxr import Gf,Sdf,UsdGeom,UsdPhysics
    from .glassware import material,box
    _table(stage,'table_b',TABLE_B_RECT);_table(stage,'table_c',TABLE_C_RECT)
    build_scale(stage)
    rest='/World/rod_rest'
    if stage.GetPrimAtPath(rest):stage.RemovePrim(rest)
    x,y,z=LAB['rod_rest'];mat=material(stage,rest+'_material',(.15,.15,.18))
    for i,dy in enumerate((-.08,.08)):        # two low blocks under the rod's ends; the middle stays free for the fingers
        UsdPhysics.CollisionAPI.Apply(box(stage,f'{rest}/base{i}',[x,y+dy,z+.01],[.03,.03,.02],mat).GetPrim())
        for j,dx in enumerate((-.011,.011)):  # ridges form a groove so the lying rod cannot roll
            UsdPhysics.CollisionAPI.Apply(box(stage,f'{rest}/ridge{i}_{j}',[x+dx,y+dy,z+.022],[.008,.03,.004],mat).GetPrim())
    jar=UsdGeom.Xform.Define(stage,'/World/salt_jar').GetPrim()
    jar.GetReferences().AddReference('phase1/glassware/salt_jar.usda')
    xf=UsdGeom.Xformable(jar);xf.ClearXformOpOrder()
    t=xf.AddTranslateOp();t.Set(Gf.Vec3d(*LAB['start']['salt_jar']));o=xf.AddOrientOp();o.Set(Gf.Quatf(1))
    xf.SetXformOpOrder([t,o]);UsdPhysics.MassAPI.Apply(jar).CreateMassAttr(.2)
    jar.CreateAttribute('lab:label',Sdf.ValueTypeNames.String).Set('NaCl (solid)')
    contact=stage.GetPrimAtPath('/World/GraspMaterial')
    from pxr import UsdShade
    UsdShade.MaterialBindingAPI.Apply(jar);jar.CreateRelationship('material:binding:physics').SetTargets([contact.GetPath()])
    tank=add_waste_tub(stage,center=tuple(LAB['tank']))
    tank.GetAttribute('lab:label').Set('Liquid waste tank')
    # Rod lies horizontally (along y, the robot's reach direction) on the rest.
    rod=stage.GetPrimAtPath('/World/stirring_rod')
    rx=UsdGeom.Xformable(rod);rx.ClearXformOpOrder()
    rt=rx.AddTranslateOp();rt.Set(Gf.Vec3d(*LAB['start']['stirring_rod']))
    ro=rx.AddOrientOp();import math
    ro.Set(Gf.Quatf(math.cos(math.pi/4),Gf.Vec3f(math.sin(math.pi/4),0,0)))   # rod axis z -> -y
    rx.SetXformOpOrder([rt,ro])
