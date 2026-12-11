"""GPU PBD liquid and particle accounting. Pure helpers also run without Isaac Sim.

Particle volume is inferred from assigned mass / nominal density, not a calibrated
meniscus measurement. Particle creation happens only during test setup.
"""
import math


def seed_cylinder(volume_ml, spacing_m=.002, inner_radius_m=.022,
                  bottom_m=-.065, top_m=.075):
    if not all(math.isfinite(x) and x>0 for x in (volume_ml,spacing_m,inner_radius_m)):
        raise ValueError('Invalid liquid dimensions')
    unit_ml=spacing_m**3*1e6
    count=round(volume_ml/unit_ml)
    if count<1: raise ValueError('Volume smaller than one particle')
    radius=inner_radius_m-spacing_m*.65
    if radius<=0: raise ValueError('Particle resolution too coarse for vessel')
    cells=math.ceil(radius/spacing_m)
    xy=[(i*spacing_m,j*spacing_m) for i in range(-cells,cells+1)
        for j in range(-cells,cells+1) if math.hypot(i*spacing_m,j*spacing_m)<radius]
    positions=[];z=bottom_m+spacing_m*.65
    while z<top_m-spacing_m*.65 and len(positions)<count:
        for x,y in xy:
            positions.append((x,y,z))
            if len(positions)==count: break
        z+=spacing_m
    if len(positions)!=count: raise ValueError('Liquid particle seed exceeds vessel capacity')
    return positions,unit_ml


def classify_particles(positions,source_pose,receiver_pose,expected_count,unit_ml,
                       particle_radius_m=.001,table_top_m=.9):
    """Disjoint center-based accounting, with finite-resolution boundary tolerance."""
    if len(positions)>expected_count: raise ValueError('Unexpected extra particles')
    if not math.isfinite(unit_ml) or unit_ml<=0: raise ValueError('Invalid particle volume')
    counts={key:0 for key in ('retained','captured','spilled','in_flight','lost','ambiguous')}
    counts['lost']=expected_count-len(positions)
    def inside(p,pose,radius,bottom,top):
        delta=[p[i]-pose[i][3] for i in range(3)]
        local=[sum(pose[j][i]*delta[j] for j in range(3)) for i in range(3)]
        margin=particle_radius_m-.0003
        return (math.hypot(local[0],local[1])<=radius-margin
                and bottom+margin<=local[2]<=top-margin)
    for point in positions:
        if not all(math.isfinite(x) for x in point) or not (-6.1<point[0]<6.1 and -6.6<point[1]<6.6 and -.2<point[2]<5):
            counts['lost']+=1;continue
        source=inside(point,source_pose,.022,-.065,.075)
        receiver=inside(point,receiver_pose,.027,-.072,.075)
        if source and receiver: key='ambiguous'
        elif source:key='retained'
        elif receiver:key='captured'
        elif point[2]<=table_top_m+.005:key='spilled'
        else:key='in_flight'
        counts[key]+=1
    return {'counts':counts,'volume_ml':{k:v*unit_ml for k,v in counts.items()},
            'total_particles':expected_count,'accounted_particles':sum(counts.values()),
            'volume_per_particle_ml':unit_ml,'classification':'particle centers, 0.3 mm boundary tolerance'}


# Solid NaCl grains use their own PBD particle system: PBD materials are per system and the
# water's is frictionless, which made grains bounce out of the boat like marbles. Particles of
# different systems do not collide, so poured water passes through the grains; dissolution is
# scripted from positions anyway. 2 mm grains are far coarser than real salt crystals.
SALT_DENSITY_KG_M3=2160.
NACL_MOLAR_MASS_G_MOL=58.44
BEAKER_INTERIOR=(.027,-.072,.075)          # radius, local floor z, local rim z
CYLINDER_INTERIOR=(.022,-.065,.075)        # graduated cylinder: radius, local floor z, local rim z
BOAT_INTERIOR=(.023,-.0095,.0125)         # half width, local floor z, local rim z


def _local(point,pose):
    delta=[point[i]-pose[i][3] for i in range(3)]
    return [sum(pose[j][i]*delta[j] for j in range(3)) for i in range(3)]


def seed_boat_grains(mass_g,spacing_m=.002,density_kg_m3=SALT_DENSITY_KG_M3,
                     half_inner_m=BOAT_INTERIOR[0],floor_m=BOAT_INTERIOR[1]):
    """Square single-layer pile centred on the weigh-boat floor, in boat-local metres.

    Returns (positions, represented grams per grain). The count comes from the physical
    grain mass; the represented mass is rescaled so the grains sum exactly to mass_g.
    """
    if not all(math.isfinite(x) and x>0 for x in (mass_g,spacing_m,density_kg_m3)):
        raise ValueError('Invalid salt dimensions')
    grain_g=density_kg_m3*spacing_m**3*1000.
    count=max(1,round(mass_g/grain_g))
    side=math.ceil(math.sqrt(count))
    if (side-1)*spacing_m/2>half_inner_m-spacing_m*.65:
        raise ValueError('Salt pile does not fit on the weigh-boat floor')
    offset=(side-1)*spacing_m/2;z=floor_m+spacing_m*.65
    positions=[(i*spacing_m-offset,j*spacing_m-offset,z) for j in range(side) for i in range(side)][:count]
    return positions,mass_g/count


JAR_INTERIOR=(.022,-.032,.035)            # salt jar: radius, local floor z, local rim z


def seed_jar_grains(count,spacing_m=.002,inner_radius_m=JAR_INTERIOR[0],floor_m=JAR_INTERIOR[1]):
    """Layered square grid of grains on the jar floor, in jar-local metres."""
    if count<1 or not spacing_m>0:raise ValueError('Invalid jar grain seed')
    radius=inner_radius_m-spacing_m*.9;cells=math.ceil(radius/spacing_m)
    xy=[(i*spacing_m,j*spacing_m) for j in range(-cells,cells+1) for i in range(-cells,cells+1)
        if math.hypot(i*spacing_m,j*spacing_m)<=radius]
    xy.sort(key=lambda p:math.hypot(*p))
    positions=[];z=floor_m+spacing_m*.65
    while len(positions)<count:
        for x,y in xy:
            positions.append((x,y,z))
            if len(positions)==count:break
        z+=spacing_m
        if z>JAR_INTERIOR[2]-spacing_m:raise ValueError('Too many grains for the jar')
    return positions


def classify_grains(positions,boat_pose,beaker_pose,expected_count,grain_g,
                    particle_radius_m=.001,table_top_m=.9):
    """Disjoint accounting of salt grains: in the boat, in the beaker, on a surface or falling."""
    if len(positions)>expected_count: raise ValueError('Unexpected extra grains')
    counts={key:0 for key in ('in_boat','captured','spilled','in_flight','lost')}
    counts['lost']=expected_count-len(positions)
    margin=particle_radius_m-.0003
    half,boat_floor,boat_rim=BOAT_INTERIOR
    radius,floor,rim=BEAKER_INTERIOR
    for point in positions:
        if not all(math.isfinite(x) for x in point) or not (-6.1<point[0]<6.1 and -6.6<point[1]<6.6 and -.2<point[2]<5):
            counts['lost']+=1;continue
        b=_local(point,boat_pose);r=_local(point,beaker_pose)
        if abs(b[0])<=half and abs(b[1])<=half and boat_floor-margin<=b[2]<=boat_rim:key='in_boat'
        elif math.hypot(r[0],r[1])<=radius-margin and floor+margin<=r[2]<=rim-margin:key='captured'
        elif point[2]<=table_top_m+.005:key='spilled'
        else:key='in_flight'
        counts[key]+=1
    return {'counts':counts,'mass_g':{k:v*grain_g for k,v in counts.items()},
            'total_grains':expected_count,'grain_mass_g':grain_g,
            'accounted_grains':sum(counts.values()),'classification':'grain centers, 0.3 mm boundary tolerance'}


WASTE_TUB_INTERIOR=(.094,.074,-.044,.05)  # half x, half y, local floor z, local rim z


def classify_regions(positions,regions,expected_count,unit,particle_radius_m=.001,table_top_m=.9):
    """Disjoint particle accounting against named containers.

    regions: [(key, pose, shape)] in priority order; shape is ('cylinder', radius, floor, rim)
    or ('box', half_x, half_y, floor, rim) in the container's local frame. Particles in no
    container are 'spilled' at or below table height, else 'in_flight'.
    """
    if len(positions)>expected_count: raise ValueError('Unexpected extra particles')
    keys=[k for k,_,_ in regions]
    counts={key:0 for key in keys+['spilled','in_flight','lost']}
    counts['lost']=expected_count-len(positions)
    margin=particle_radius_m-.0003
    for point in positions:
        if not all(math.isfinite(x) for x in point) or not (-6.1<point[0]<6.1 and -6.6<point[1]<6.6 and -.2<point[2]<5):
            counts['lost']+=1;continue
        key=None
        for name,pose,shape in regions:
            r=_local(point,pose)
            if shape[0]=='cylinder':
                inside=math.hypot(r[0],r[1])<=shape[1]-margin and shape[2]+margin<=r[2]<=shape[3]-margin
            else:
                inside=abs(r[0])<=shape[1]-margin and abs(r[1])<=shape[2]-margin and shape[3]+margin<=r[2]<=shape[4]-margin
            if inside:key=name;break
        if key is None:key='spilled' if point[2]<=table_top_m+.005 else 'in_flight'
        counts[key]+=1
    return {'counts':counts,'amount':{k:v*unit for k,v in counts.items()},'total':expected_count,
            'accounted':sum(counts.values()),'classification':'particle centers, 0.3 mm boundary tolerance'}


def submerged_grains(grain_positions,water_positions,beaker_pose,min_water_particles=50,
                     surface_percentile=.98,clearance_m=.001,interior=None):
    """Flags grains inside the beaker that sit below the captured water's surface.

    The surface is a high percentile of captured water heights, so a few splashing
    particles do not raise it. Returns (flags, surface local z or None).
    """
    radius,floor,rim=interior or BEAKER_INTERIOR
    heights=sorted(r[2] for r in (_local(p,beaker_pose) for p in water_positions)
                   if math.hypot(r[0],r[1])<=radius and floor<=r[2]<=rim)
    if len(heights)<min_water_particles:return [False]*len(grain_positions),None
    surface=heights[min(len(heights)-1,int(surface_percentile*len(heights)))]
    flags=[]
    for p in grain_positions:
        r=_local(p,beaker_pose)
        flags.append(math.hypot(r[0],r[1])<=radius and floor<=r[2]<=surface-clearance_m)
    return flags,surface


class DissolutionModel:
    """Scripted rule, not chemistry: a submerged grain dissolves linearly over time_constant_s.

    PhysX does not simulate dissolution. Only the submerged/not-submerged test comes from
    the simulated particle positions; the rate is an assumed parameter.
    """
    def __init__(self,count,grain_g,time_constant_s=20.):
        if count<1 or not grain_g>0 or not time_constant_s>0:raise ValueError('Invalid dissolution model')
        self.grain_g=grain_g;self.tau=float(time_constant_s);self.exposure=[0.]*count

    def step(self,submerged,dt_s,agitation=1.):
        if len(submerged)!=len(self.exposure):raise ValueError('Grain count changed')
        if dt_s<0 or agitation<0:raise ValueError('Invalid dissolution step')
        for i,flag in enumerate(submerged):
            if flag:self.exposure[i]=min(self.tau,self.exposure[i]+dt_s*agitation)

    def fractions(self):
        return [e/self.tau for e in self.exposure]

    def dissolved_g(self):
        return sum(self.fractions())*self.grain_g

    def complete(self):
        return all(e>=self.tau for e in self.exposure)


def solution_concentration(dissolved_g,water_ml,molar_mass_g_mol=NACL_MOLAR_MASS_G_MOL):
    """mol/L from dissolved mass and captured water; ignores the small volume added by salt."""
    if water_ml<=0:return None
    return dissolved_g/molar_mass_g_mol/(water_ml/1000.)


def author_particle_bottoms(stage):
    """GPU box floors preserve interior surfaces and extend downwards for contact."""
    from pxr import UsdGeom,UsdPhysics
    from .glassware import box
    for name,radius,thickness in [('beaker',.03,.003),('graduated_cylinder',.024,.002),('salt_jar',.025,.003)]:
        if not stage.GetPrimAtPath('/World/'+name):continue
        path='/World/'+name+'/Colliders/Bottom'
        root=UsdGeom.Xform.Define(stage,path).GetPrim()
        root.RemoveAPI(UsdPhysics.CollisionAPI)
        for i in range(4):
            child=path+'/GpuPlate'+str(i)
            if stage.GetPrimAtPath(child):continue
            # Extend downwards only: preserve the measured interior floor while
            # resolving contact before a fast particle crosses a thin floor.
            depth=.010
            plate=box(stage,child,[0,0,(thickness-depth)/2],[2*radius*math.cos(math.pi/8),2*radius*math.sin(math.pi/8),depth])
            rotate=plate.AddRotateZOp();rotate.Set(i*45)
            plate.SetXformOpOrder([UsdGeom.XformOp(plate.GetPrim().GetAttribute('xformOp:translate')),rotate,UsdGeom.XformOp(plate.GetPrim().GetAttribute('xformOp:scale'))])
            plate.CreateVisibilityAttr('invisible')
            UsdPhysics.CollisionAPI.Apply(plate.GetPrim())


class ParticleLiquid:
    def __init__(self,stage,source_pose,volume_ml=80,spacing_m=.002,physics_hz=480,interior=None):
        import numpy as np
        import carb
        from pxr import Gf,Sdf,UsdGeom,UsdPhysics,PhysxSchema
        from omni.physx.scripts import particleUtils,physicsUtils
        from .glassware import material,bind
        author_particle_bottoms(stage)
        from .scene import configure_contacts
        configure_contacts(stage)
        self.stage=stage;self.spacing=spacing_m
        # interior: (radius, floor, rim) of the source vessel; default the graduated cylinder
        local,self.unit_ml=seed_cylinder(volume_ml,spacing_m,*(interior or ()))
        self.initial=np.asarray(local)@np.asarray(source_pose)[:3,:3].T+np.asarray(source_pose)[:3,3]
        self.count=len(local);self.path='/World/Liquid/Particles'
        self.history=[]
        settings=carb.settings.get_settings()
        settings.set('/physics/updateParticlesToUsd',True)
        settings.set('/physics/updateToUsd',True)
        settings.set('/physics/updateVelocitiesToUsd',True)
        physics=next(p for p in stage.Traverse() if p.IsA(UsdPhysics.Scene));self.physics_path=physics.GetPath()
        scene=PhysxSchema.PhysxSceneAPI.Apply(physics)
        scene.CreateEnableGPUDynamicsAttr(True)
        scene.CreateBroadphaseTypeAttr('GPU')
        scene.CreateTimeStepsPerSecondAttr(physics_hz)
        scene.CreateEnableCCDAttr(True)
        UsdGeom.Xform.Define(stage,'/World/Liquid')
        rest=spacing_m/2
        system=particleUtils.add_physx_particle_system(stage,Sdf.Path('/World/Liquid/System'),
            simulation_owner=physics.GetPath(),contact_offset=rest*1.8,rest_offset=rest,
            particle_contact_offset=rest/.594,solid_rest_offset=rest,fluid_rest_offset=rest,
            enable_ccd=True,solver_position_iterations=16,max_velocity=3.,
            max_depenetration_velocity=1.,max_neighborhood=96)
        mat_path='/World/Liquid/PhysicsMaterial'
        particleUtils.add_pbd_particle_material(stage,mat_path,friction=.0,damping=.0,
            viscosity=.001,surface_tension=.0,cohesion=.0,density=1000.)
        physicsUtils.add_physics_material_to_prim(stage,system.GetPrim(),Sdf.Path(mat_path))
        self.points=particleUtils.add_physx_particleset_points(stage,self.path,
            [Gf.Vec3f(*p) for p in self.initial],[Gf.Vec3f(0)]*self.count,
            [spacing_m*.9]*self.count,Sdf.Path('/World/Liquid/System'),
            self_collision=True,fluid=True,particle_group=0,
            particle_mass=1000.*spacing_m**3,density=1000.)
        self.points.CreateDisplayColorAttr([Gf.Vec3f(.02,.25,.9)])
        bind(self.points.GetPrim(),material(stage,'/World/Liquid/RenderMaterial',(.02,.25,.9)))
        self.api=PhysxSchema.PhysxParticleSetAPI(self.points.GetPrim())
        self.grains=None;self.grain_count=0;self.grain_g=None;self.grain_history=[]

    def add_grains(self,boat_pose,mass_g,density_kg_m3=SALT_DENSITY_KG_M3,friction=.35,damping=.05,local=None):
        """local: grain positions in the container frame (jar); each grain then carries its
        physical mass (density x spacing^3), so a scale reading is grains x that mass."""
        """Solid (non-fluid) NaCl grains in their own frictional PBD system."""
        import numpy as np
        from pxr import Gf,Sdf,PhysxSchema
        from omni.physx.scripts import particleUtils,physicsUtils
        from .glassware import material,bind
        rest=self.spacing/2;system='/World/Liquid/SaltSystem'
        particleUtils.add_physx_particle_system(self.stage,Sdf.Path(system),
            simulation_owner=self.physics_path,contact_offset=rest*1.8,rest_offset=rest,
            particle_contact_offset=rest/.594,solid_rest_offset=rest,fluid_rest_offset=rest,
            enable_ccd=True,solver_position_iterations=16,max_velocity=1.,
            max_depenetration_velocity=.5,max_neighborhood=96)
        particleUtils.add_pbd_particle_material(self.stage,'/World/Liquid/SaltPhysicsMaterial',
            friction=friction,damping=damping,viscosity=0.,surface_tension=0.,cohesion=0.,density=density_kg_m3)
        physicsUtils.add_physics_material_to_prim(self.stage,self.stage.GetPrimAtPath(system),Sdf.Path('/World/Liquid/SaltPhysicsMaterial'))
        if local is None:local,self.grain_g=seed_boat_grains(mass_g,self.spacing,density_kg_m3)
        else:self.grain_g=density_kg_m3*self.spacing**3*1000.
        pose=np.asarray(boat_pose)
        self.grain_initial=np.asarray(local)@pose[:3,:3].T+pose[:3,3]
        self.grain_count=len(local);self.grain_path='/World/Liquid/Salt'
        self.grains=particleUtils.add_physx_particleset_points(self.stage,self.grain_path,
            [Gf.Vec3f(*p) for p in self.grain_initial],[Gf.Vec3f(0)]*self.grain_count,
            [self.spacing*.9]*self.grain_count,Sdf.Path(system),
            self_collision=True,fluid=False,particle_group=0,
            particle_mass=density_kg_m3*self.spacing**3,density=density_kg_m3)
        self.grains.CreateDisplayColorAttr([Gf.Vec3f(.97,.97,.95)])
        bind(self.grains.GetPrim(),material(self.stage,'/World/Liquid/SaltMaterial',(.97,.97,.95)))
        self.grain_api=PhysxSchema.PhysxParticleSetAPI(self.grains.GetPrim())
        return self.grain_count

    def grain_positions(self):
        import numpy as np
        import omni.physx
        omni.physx.get_physx_interface().update_transformations(False,True,True)
        simulation=self.grain_api.GetSimulationPointsAttr().Get()
        data=simulation if simulation is not None and len(simulation)==self.grain_count else self.grains.GetPointsAttr().Get()
        return np.asarray(data,dtype=float)

    def measure_grains(self,controller):
        import omni.timeline
        result=classify_grains(self.grain_positions(),controller.world_matrix('/World/weigh_boat').tolist(),
            controller.world_matrix('/World/beaker').tolist(),self.grain_count,self.grain_g,self.spacing/2)
        result['simulation_time_s']=omni.timeline.get_timeline_interface().get_current_time()
        self.grain_history.append(result)
        return result

    def measure_dump(self,controller):
        """Water accounting while the beaker is emptied into the waste tub."""
        import omni.timeline
        regions=[('in_beaker',controller.world_matrix('/World/beaker').tolist(),('cylinder',)+BEAKER_INTERIOR),
                 ('in_tub',controller.world_matrix('/World/waste_tub').tolist(),('box',)+WASTE_TUB_INTERIOR)]
        result=classify_regions(self.positions(),regions,self.count,self.unit_ml,self.spacing/2)
        result['volume_ml']=result.pop('amount')
        result['simulation_time_s']=omni.timeline.get_timeline_interface().get_current_time()
        self.dump_history=getattr(self,'dump_history',[]);self.dump_history.append(result)
        return result

    def retire_grains(self):
        """Dissolved salt is in solution: stop simulating the grain particles and hide them."""
        from pxr import UsdGeom,PhysxSchema
        UsdGeom.Imageable(self.grains.GetPrim()).MakeInvisible()
        PhysxSchema.PhysxParticleAPI(self.grains.GetPrim()).CreateParticleEnabledAttr().Set(False)

    def show_dissolution(self,fractions,shrink=False):
        """Render-only dissolution display. Physics keeps every grain for accounting.

        Default: hide the salt once fully dissolved (visibility never touches the solver).
        shrink=True also narrows each grain's rendered width; this edits the particle set
        and may make PhysX resynchronize it, so it is opt-in.
        """
        from pxr import UsdGeom,Vt
        if shrink:
            widths=[self.spacing*.9*max(0.,1.-f)**(1/3) for f in fractions]
            self.grains.GetWidthsAttr().Set(Vt.FloatArray(widths))
        if all(f>=1 for f in fractions):
            UsdGeom.Imageable(self.grains.GetPrim()).MakeInvisible()

    def positions(self):
        import numpy as np
        import omni.physx
        omni.physx.get_physx_interface().update_transformations(False,True,True)
        simulation=self.api.GetSimulationPointsAttr().Get()
        data=simulation if simulation is not None and len(simulation)==self.count else self.points.GetPointsAttr().Get()
        return np.asarray(data,dtype=float)

    def measure(self,controller):
        import numpy as np
        import omni.timeline
        positions=self.positions()
        result=classify_particles(positions,controller.world_matrix('/World/graduated_cylinder').tolist(),
            controller.world_matrix('/World/beaker').tolist(),self.count,self.unit_ml,self.spacing/2)
        velocities=self.points.GetVelocitiesAttr().Get()
        result['mean_speed_m_s']=float(np.mean(np.linalg.norm(np.asarray(velocities),axis=1))) if velocities is not None and len(velocities) else None
        result['simulation_time_s']=omni.timeline.get_timeline_interface().get_current_time()
        self.history.append(result)
        return result
