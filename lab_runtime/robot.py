"""Phase 1 prototype: USD drive control and numerical IK from actual joint frames.

Run through the single GUI entry point in the existing Kit process. Native
planar base, hollow glassware, explicitly assisted tools and reagent bottles.
"""
import asyncio
import json
import math
from datetime import datetime, timezone
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Gf, UsdGeom, UsdPhysics


def pour_camera_matrix(rim,robot_base,distance=1.1,height=.45):
    """Camera across the receiver from the robot, facing it: the stream is seen side-on, with the
    beaker, the held vessel and the arm in frame."""
    away=np.asarray(rim[:2],float)-np.asarray(robot_base[:2],float)
    away=away/np.linalg.norm(away) if np.linalg.norm(away)>1e-6 else np.array([0.,-1.])
    eye=Gf.Vec3d(rim[0]+distance*away[0],rim[1]+distance*away[1],rim[2]+height)
    return Gf.Matrix4d().SetLookAt(eye,Gf.Vec3d(rim[0],rim[1],rim[2]+.12),Gf.Vec3d(0,0,1)).GetInverse()

class Phase1Controller:
    def __init__(self):
        self.stage = omni.usd.get_context().get_stage()
        self.root = '/World/Robot/Asset'
        self.by_name = {p.GetName(): p for p in self.stage.Traverse()
                        if str(p.GetPath()).startswith(self.root) and p.IsA(UsdPhysics.Joint)}
        self.arm = [self.by_name[f'panda_joint{i}'] for i in range(1, 8)]
        self.q = np.radians([UsdPhysics.DriveAPI.Get(p, 'angular').GetTargetPositionAttr().Get() for p in self.arm])
        self.limits = np.radians([[UsdPhysics.RevoluteJoint(p).GetLowerLimitAttr().Get(),
                                  UsdPhysics.RevoluteJoint(p).GetUpperLimitAttr().Get()] for p in self.arm])
        self.frames = [(self.joint_frame(p, 0), np.linalg.inv(self.joint_frame(p, 1))) for p in self.arm]
        self.tool = self.joint_frame(self.by_name['panda_hand_joint'], 0) @ np.linalg.inv(self.joint_frame(self.by_name['panda_hand_joint'], 1))
        self.tool = self.tool @ self.joint_frame(self.by_name['panda_hand_endeffector_joint'], 0)
        self.events = []
        self.task = None
        self.held = None
        self.held_offset = None
        self.held_axis = None
        self.frame_counter = 0
        self.run_id = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
        self.capture_tasks = []

    def joint_frame(self, prim, side):
        joint = UsdPhysics.Joint(prim)
        pos = (joint.GetLocalPos0Attr() if side == 0 else joint.GetLocalPos1Attr()).Get()
        quat = (joint.GetLocalRot0Attr() if side == 0 else joint.GetLocalRot1Attr()).Get()
        imaginary = quat.GetImaginary()
        matrix = np.eye(4)
        matrix[:3,:3] = Rotation.from_quat([*imaginary, quat.GetReal()]).as_matrix()
        matrix[:3,3] = pos
        return matrix

    def world_matrix(self, path):
        prim=self.stage.GetPrimAtPath(path)
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            # Read simulated bodies directly; a recovered USD matrix op may be stale.
            import omni.physx
            raw=omni.physx.get_physx_interface().get_rigidbody_transformation(path)
            if raw.get('ret_val'):
                matrix=np.eye(4)
                matrix[:3,3]=list(raw['position'])
                matrix[:3,:3]=Rotation.from_quat(list(raw['rotation'])).as_matrix()
                return matrix
        return np.array(UsdGeom.XformCache().GetLocalToWorldTransform(prim)).T

    def pose(self, name):
        return self.world_matrix(self.root + '/' + name)

    def fk(self, q, base=None, links=False):
        transform = self.pose('panda_link0') if base is None else base.copy()
        positions = [transform[:3,3].copy()]
        for (frame0, inverse1), angle in zip(self.frames, q):
            turn = np.eye(4)
            turn[:3,:3] = Rotation.from_rotvec([angle, 0, 0]).as_matrix()
            transform = transform @ frame0 @ turn @ inverse1
            positions.append(transform[:3,3].copy())
        transform = transform @ self.tool
        return (transform, positions) if links else transform

    def ik(self, xyz, rotation, seed=None, base=None):
        xyz = np.asarray(xyz)
        base = self.pose('panda_link0') if base is None else base
        seed = self.q.copy() if seed is None else np.asarray(seed).copy()
        lo, hi = self.limits[:,0] + 0.002, self.limits[:,1] - 0.002
        def residual(q):
            pose = self.fk(q, base)
            return np.r_[5*(pose[:3,3]-xyz), Rotation.from_matrix(rotation @ pose[:3,:3].T).as_rotvec()]
        best = None
        seeds = [seed, np.array([0,-.3,0,-1.9,0,1.6,.8]), np.array([0,.2,0,-1.2,0,1.5,.8])]
        for guess in seeds:
            solved = least_squares(lambda q: np.r_[residual(q), .008*(q-seed)], np.clip(guess,lo+.001,hi-.001), bounds=(lo,hi), max_nfev=150)
            error = np.linalg.norm(residual(solved.x))
            if best is None or error < best[0]: best = (error, solved.x)
            if error < 0.002: break
        if best[0] > 0.025:
            raise RuntimeError(f'IK unreachable at {xyz.tolist()}: residual {best[0]:.4f}')
        return best[1]

    async def frames_wait(self, count):
        for _ in range(count):
            if not omni.timeline.get_timeline_interface().is_playing():
                raise RuntimeError('Simulation stopped during action')
            await omni.kit.app.get_app().next_update_async()
            self.frame_counter += 1
            if self.held and self.frame_counter % 10 == 0:
                hand = self.pose('endeffector')
                relative = hand[:3,:3].T @ (self.object_position(self.held)-hand[:3,3])
                slip = float(np.linalg.norm(relative-self.held_offset))
                if slip>.035: raise RuntimeError(f'{self.held} slipped {slip:.3f}m relative to gripper')
                initial_axis=getattr(self,'held_axis',None)
                if initial_axis is not None:
                    axis=hand[:3,:3].T@self.world_matrix('/World/'+self.held)[:3,2]
                    angle=math.degrees(math.acos(float(np.clip(np.dot(axis,initial_axis),-1,1))))
                    if angle>10: raise RuntimeError(f'{self.held} rotated {angle:.1f} degrees inside gripper')
                active=getattr(self,'_pour_clearance_active',None)
                if active:
                    check=self.pour_geometry_report(*active,check_alignment=False)
                    if not check['geometry_passed']: raise RuntimeError('Pour collision clearance failed: '+str(check['overlaps']))
                    limits=getattr(self,'_pour_tilt_limits',None)
                    if limits and not limits[0]<=check['source_tilt_deg']<=limits[1]:
                        raise RuntimeError('Cylinder tilt departed from the planned motion segment')

    def set_arm(self, q):
        for prim, angle in zip(self.arm, np.degrees(q)):
            UsdPhysics.DriveAPI.Get(prim, 'angular').GetTargetPositionAttr().Set(float(angle))
        self.q = np.asarray(q).copy()

    async def move_arm(self, q, seconds=2.0):
        start = self.q.copy()
        count = max(30, int(seconds*60), int(np.max(np.abs(q-start))/.008))
        for i in range(1, count+1):
            t = i/count
            self.set_arm(start + (q-start)*(3*t*t-2*t*t*t))
            await self.frames_wait(1)
        await self.frames_wait(30)
        actual = self.pose('endeffector')[:3,3]
        expected = self.fk(q)[:3,3]
        if np.linalg.norm(actual-expected) > .035:
            raise RuntimeError(f'Arm tracking error {np.linalg.norm(actual-expected):.3f}m')

    async def cartesian(self, xyz, rotation, seconds=2.0):
        start = self.pose('endeffector')[:3,3].copy()
        # Small IK segments bound approach motion; joint interpolation is not a collision planner.
        count = max(2, int(np.linalg.norm(np.asarray(xyz)-start)/.025))
        qs = []; seed = self.q.copy()
        for i in range(1,count+1):
            seed = self.ik(start+(np.asarray(xyz)-start)*i/count, rotation, seed=seed)
            qs.append(seed)
        for q in qs: await self.move_arm(q, seconds/max(count,1))

    async def precise_tool_pose(self,xyz,rotation,seconds=1.,tolerance_m=.002,joint_seed=None,max_joint_delta=None):
        """Re-solve from the measured mount pose until the world TCP meets tolerance."""
        xyz=np.asarray(xyz)
        for attempt in range(4):
            q=self.ik(xyz,rotation,seed=joint_seed if attempt==0 else self.q)
            if max_joint_delta is not None and np.max(np.abs(q-self.q))>max_joint_delta:
                raise RuntimeError('Precision motion rejected an IK branch change')
            await self.move_arm(q,seconds if attempt==0 else .5)
            actual=self.pose('endeffector')
            distance=float(np.linalg.norm(actual[:3,3]-xyz))
            angle=float(Rotation.from_matrix(rotation@actual[:3,:3].T).magnitude())
            if distance<=tolerance_m and angle<=math.radians(2):return
            await self.frames_wait(30)
        raise RuntimeError(f'Precision TCP target not reached: {distance*1000:.1f} mm, {math.degrees(angle):.1f} deg')

    async def navigate(self, x, y, yaw_deg):
        anchor = self.pose('world')
        anchor_yaw = math.atan2(anchor[1,0],anchor[0,0])
        names = ['dummy_base_prismatic_x_joint','dummy_base_prismatic_y_joint','dummy_base_revolute_z_joint']
        drives = [UsdPhysics.DriveAPI.Get(self.by_name[name], 'linear' if i<2 else 'angular') for i,name in enumerate(names)]
        start = np.array([d.GetTargetPositionAttr().Get() for d in drives],dtype=float)
        local = np.linalg.inv(anchor) @ np.array([x,y,anchor[2,3],1.])
        theta = math.degrees(math.radians(yaw_deg)-anchor_yaw)
        theta = start[2] + (theta-start[2]+180)%360-180
        goal = np.array([local[0],local[1],theta])
        distance = np.linalg.norm(goal[:2]-start[:2])
        count = max(getattr(self,'min_nav_frames',60),int(distance/getattr(self,'linear_speed',.15)*60),int(abs(goal[2]-start[2])/getattr(self,'angular_speed',18)*60))
        # Footprint-aware check along the complete interpolated route.
        for t in np.linspace(0,1,100):
            point = anchor @ np.array([*(start[:2]+t*(goal[:2]-start[:2])),0.,1.])
            px,py = point[:2]
            if not (-5.3<px<5.3 and -5.8<py<5.8): raise RuntimeError('Base route outside room clearance')
            for rect in getattr(self, 'obstacles', [(-5.45,-4.65,-2.75,-1.25),(-5.,-2.,-4.85,-3.95)]):
                xmin,xmax,ymin,ymax = rect
                if xmin-.52<px<xmax+.52 and ymin-.52<py<ymax+.52:
                    raise RuntimeError(f'Base route intersects inflated furniture near {(px,py)}')
        for i in range(1,count+1):
            t = i/count; command = start+(goal-start)*(3*t*t-2*t*t*t)
            for d,value in zip(drives,command): d.GetTargetPositionAttr().Set(float(value))
            await self.frames_wait(1)
        await self.frames_wait(60)
        actual = self.pose('base_link')
        error = float(np.linalg.norm(actual[:2,3]-[x,y]))
        yaw_error = (math.degrees(math.atan2(actual[1,0],actual[0,0]))-yaw_deg+180)%360-180
        if error>.035 or abs(yaw_error)>3:
            # Allow a loaded base to settle before declaring a waypoint failure.
            await self.frames_wait(120)
            actual = self.pose('base_link')
            error = float(np.linalg.norm(actual[:2,3]-[x,y]))
            yaw_error = (math.degrees(math.atan2(actual[1,0],actual[0,0]))-yaw_deg+180)%360-180
        self.log('navigate',goal=[x,y,yaw_deg],actual=actual[:3,3].tolist(),position_error_m=error,yaw_error_deg=yaw_error)
        if error>.035 or abs(yaw_error)>3: raise RuntimeError('Base failed to reach goal')

    async def gripper(self, opening_per_finger):
        for i in (1,2):
            UsdPhysics.DriveAPI.Get(self.by_name[f'panda_finger_joint{i}'],'linear').GetTargetPositionAttr().Set(float(opening_per_finger))
        await self.frames_wait(90)

    async def carry(self):
        base = self.pose('panda_link0')
        rotation = self.grasp_rotation(self.held)
        # The sideways cylinder grasp needs more extension than the overhead grasp.
        extension = .40 if self.held == 'graduated_cylinder' else .25
        target = base[:3,3]+base[:3,:3]@np.array([extension,0,0])
        target[2] = 1.1
        await self.move_arm(self.ik(target,rotation),3)

    def grasp_rotation(self,name):
        local = np.array([[0.,0.,1.],[0.,1.,0.],[-1.,0.,0.]]) if name=='graduated_cylinder' else np.diag([1.,-1.,-1.])
        return self.pose('panda_link0')[:3,:3] @ local

    def object_position(self,name):
        return self.world_matrix('/World/'+name)[:3,3]

    def check_grasp(self,name):
        distance = float(np.linalg.norm(self.object_position(name)-self.pose('endeffector')[:3,3]))
        if distance>.11: raise RuntimeError(f'{name} lost: hand distance {distance:.3f}m')
        return distance

    async def pick(self,name):
        await self.gripper(.04)
        before = self.object_position(name).copy()
        offset = .025 if name == 'beaker' else .05
        rotation = self.grasp_rotation(name)
        target = before.copy()
        if name=='beaker': target[2] += offset
        else: target += self.pose('panda_link0')[:3,0]*.005
        approach = target.copy()
        if name=='beaker': approach[2]=1.03
        else:
            radial=float(np.linalg.norm(target[:2]-self.pose('panda_link0')[:2,3]))
            if radial<.44: approach[2]+=.08
            else: approach -= self.pose('panda_link0')[:3,0]*.12
        await self.move_arm(self.ik(approach,rotation),3)
        await self.cartesian(target,rotation,2)
        await self.gripper(0.0)
        lifted = target.copy(); lifted[2] = 1.08 if name == 'beaker' else 1.1
        lifted[2]=max(lifted[2],target[2]+.10)
        await self.cartesian(lifted,rotation,3)
        await self.frames_wait(120)
        rise = float(self.object_position(name)[2]-before[2])
        self.check_grasp(name)
        minimum=.08 if name!='beaker' or before[2]>.95 else .12
        if rise < minimum:
            raise RuntimeError(f'{name} lift failed: rise {rise:.3f}m')
        self.log('pick_success',object=name,rise_m=rise,position=self.object_position(name).tolist())
        self.held = name
        hand = self.pose('endeffector')
        self.held_offset = hand[:3,:3].T @ (self.object_position(name)-hand[:3,3])
        self.held_axis = hand[:3,:3].T @ self.world_matrix('/World/'+name)[:3,2]

    async def transport_to_workbench(self,name):
        await self.carry(); self.check_grasp(name)
        await self.navigate(-3.5,float(self.pose('base_link')[1,3]),180); self.check_grasp(name)
        y = float(self.pose('base_link')[1,3])
        await self.navigate(-3.5,y,-90); self.check_grasp(name)
        x = -3.75 if name=='beaker' else -3.15
        await self.navigate(x,-3.4,-90); self.check_grasp(name)

    async def place(self,name):
        x = -3.75 if name=='beaker' else -3.15
        rotation = self.grasp_rotation(name)
        desired = np.array([x,-4.05,.975])
        held_offset = self.object_position(name)-self.pose('endeffector')[:3,3]
        target = desired-held_offset; target[2] += .004
        above = target.copy(); above[2] += .06 if name=='beaker' else .03
        await self.move_arm(self.ik(above,rotation),3); self.check_grasp(name)
        await self.cartesian(target,rotation,2)
        self.held = None
        await self.gripper(.04)
        await self.frames_wait(120)
        actual = self.object_position(name).copy()
        self.log('placement_release',object=name,target=desired.tolist(),actual=actual.tolist())
        retreat = target.copy(); retreat[2] += .08
        await self.cartesian(retreat,rotation,2)
        await self.carry()
        await self.frames_wait(120)
        final = self.object_position(name)
        vertical = self.world_matrix('/World/'+name)[:3,2]
        upright = float(vertical[2]/np.linalg.norm(vertical))
        error = float(np.linalg.norm(final-desired))
        if error>.035 or upright<.95: raise RuntimeError(f'{name} placement failed: error={error:.3f}, upright={upright:.3f}')
        self.log('place_success',object=name,position=final.tolist(),error_m=error,upright=upright)

    async def return_place(self,name):
        await self.transport_to_workbench(name)
        await self.place(name)

    async def go_to_cabinet(self,name):
        await self.carry()
        y = -2.4 if name=='beaker' else -1.9
        await self.navigate(-3.5,y,-90)
        await self.navigate(-3.5,y,180)
        await self.navigate(-4.,y,180)

    async def collect(self,name):
        await self.go_to_cabinet(name)
        await self.pick(name)
        await self.return_place(name)

    def log(self, event, **data):
        self.events.append({'event': event, **data})
        Path('/workspace/phase1/events.json').write_text(json.dumps(self.events, indent=2))
        history=Path('/workspace/phase1/history'); history.mkdir(exist_ok=True)
        (history/(self.run_id+'.json')).write_text(json.dumps(self.events,indent=2))
        print('[phase1]', event, data)
        if event in ('pick_success','place_success','phase1_complete'):
            self.capture_tasks.append(asyncio.ensure_future(self.capture_event(event,len(self.events))))

    async def capture_event(self,event,index):
        try:
            from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
            folder=Path('/workspace/phase1/evidence')/self.run_id
            folder.mkdir(parents=True,exist_ok=True)
            helper=capture_viewport_to_file(get_active_viewport(),str(folder/f'{index:03}_{event}.png'))
            await helper.wait_for_result()
        except Exception as exc:
            print('[phase1] Evidence capture failed:',exc)



class ExperimentController(Phase1Controller):
    """General station handling; chemistry remains a separately labeled model."""
    def __init__(self):
        super().__init__()
        self.config=json.loads(Path('/workspace/phase1/config.json').read_text())['full_experiment']
        self.obstacles=self.config['furniture_rects']
        self.station='robot_start'
        self.follow_camera=True
        self.configure_base_drives()

    def configure_base_drives(self):
        self.linear_speed=.30
        self.angular_speed=30
        for name in ('dummy_base_prismatic_x_joint','dummy_base_prismatic_y_joint'):
            drive=UsdPhysics.DriveAPI.Get(self.by_name[name],'linear')
            drive.CreateStiffnessAttr(50000)
            drive.CreateDampingAttr(2200)
            drive.CreateMaxForceAttr(2000)

    def constrain_grasp(self,name):
        if name not in ('stirring_rod','weigh_boat','nacl_bottle','water_bottle','salt_jar') and name!=getattr(self,'assisted_pour_source',None): return
        self.check_grasp(name)
        self.filter_grasp_contacts(name)
        hand_path=self.root+'/panda_hand'
        hand=self.world_matrix(hand_path)
        obj=self.world_matrix('/World/'+name)
        local=np.linalg.inv(hand)@obj
        quat=Rotation.from_matrix(local[:3,:3]).as_quat()
        joint=UsdPhysics.FixedJoint.Define(self.stage,'/World/AssistedGrasp')
        joint.CreateBody0Rel().SetTargets([hand_path])
        joint.CreateBody1Rel().SetTargets(['/World/'+name])
        joint.CreateLocalPos0Attr(Gf.Vec3f(*local[:3,3]))
        joint.CreateLocalRot0Attr(Gf.Quatf(float(quat[3]),Gf.Vec3f(*quat[:3])))
        joint.CreateLocalPos1Attr(Gf.Vec3f(0,0,0))
        joint.CreateLocalRot1Attr(Gf.Quatf(1))
        joint.CreateCollisionEnabledAttr(False)
        joint.CreateExcludeFromArticulationAttr(True)
        self.log('assisted_grasp',object=name,method='fixed physics joint after pregrasp alignment; illustrative finger closure; no teleport')

    def hand_filter_targets(self):
        return [self.root+'/'+part for part in ('panda_hand','panda_leftfinger','panda_rightfinger')]

    def prefilter_grasp_contacts(self,name):
        """Author hand/object filtering before play. Changing a body's filters while it is
        simulated makes PhysX rebuild its shapes, which ejected salt grains resting in the boat."""
        prim=self.stage.GetPrimAtPath('/World/'+name)
        rel=UsdPhysics.FilteredPairsAPI.Apply(prim).CreateFilteredPairsRel()
        old=[str(t) for t in rel.GetTargets()]
        rel.SetTargets(old+[t for t in self.hand_filter_targets() if t not in old])

    def filter_grasp_contacts(self,name):
        prim=self.stage.GetPrimAtPath('/World/'+name)
        if not getattr(self,'_grasp_filter_backup',None):
            existed=prim.HasAPI(UsdPhysics.FilteredPairsAPI)
            api=UsdPhysics.FilteredPairsAPI.Apply(prim)
            old=list(api.GetFilteredPairsRel().GetTargets())
            self._grasp_filter_backup=(name,existed,old)
            missing=[t for t in self.hand_filter_targets() if t not in [str(o) for o in old]]
            if missing:api.CreateFilteredPairsRel().SetTargets(old+missing)
        hand=self.pose('panda_hand')
        for i in (1,2):
            joint=self.by_name[f'panda_finger_joint{i}']
            body=str(UsdPhysics.Joint(joint).GetBody1Rel().GetTargets()[0])
            relative=np.linalg.inv(hand@self.joint_frame(joint,0))@(self.world_matrix(body)@self.joint_frame(joint,1))
            axis={'X':0,'Y':1,'Z':2}[UsdPhysics.PrismaticJoint(joint).GetAxisAttr().Get()]
            opening=float(np.clip(relative[axis,3],0,.04))
            UsdPhysics.DriveAPI.Get(joint,'linear').GetTargetPositionAttr().Set(opening)
        self.log('assisted_contact_filter',object=name,world_collisions_preserved=True)

    def release_constraint(self):
        if self.stage.GetPrimAtPath('/World/AssistedGrasp'):
            self.stage.RemovePrim('/World/AssistedGrasp')
        backup=getattr(self,'_grasp_filter_backup',None)
        if backup:
            name,existed,targets=backup
            prim=self.stage.GetPrimAtPath('/World/'+name)
            UsdPhysics.FilteredPairsAPI(prim).GetFilteredPairsRel().SetTargets(targets)
            if not existed: prim.RemoveAPI(UsdPhysics.FilteredPairsAPI)
            self._grasp_filter_backup=None

    async def release_object(self):
        if self.stage.GetPrimAtPath('/World/AssistedGrasp'):
            # Open while filtered, then detach: closed fingers must not kick the tool.
            await self.gripper(.04)
            self.release_constraint()
            self.held=None; self.held_offset=None
        else:
            self.held=None; self.held_offset=None
            await self.gripper(.04)

    def set_camera(self,eye,center,focal_mm):
        camera=UsdGeom.Camera(self.stage.GetPrimAtPath('/World/CollectionCamera'))
        camera.CreateClippingRangeAttr(Gf.Vec2f(.01,100));camera.GetFocalLengthAttr().Set(focal_mm)
        UsdGeom.Xformable(camera).MakeMatrixXform().Set(
            Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye),Gf.Vec3d(*center),Gf.Vec3d(0,0,1)).GetInverse())

    def auto_camera(self):
        """Viewer camera by zone: whole-bench view at the workbench, sink view at the sink,
        otherwise follow the robot from the front. (The old follow view from in front of the
        bench showed mostly table top with the vessels out of frame.)"""
        base=self.pose('base_link');bx,by=base[0,3],base[1,3]
        zone=getattr(self,'zone',None)
        # Three-table sequence: a front camera per table that tracks the robot along it, so the
        # robot faces the viewer while it works (A and C from the south wall, B from the north).
        if zone in ('workbench','table_a'):
            x=float(np.clip(bx,-4.6,-2.4));self.set_camera((x,-5.55,1.85),(x,-3.95,1.0),17);return
        if zone=='table_b':
            x=float(np.clip(bx,-3.4,-2.2));self.set_camera((x,-.05,1.85),(x,-1.75,1.0),17);return
        if zone in ('table_c','sink_station'):
            x=float(np.clip(bx,-1.4,.2));self.set_camera((x,-5.65,1.9),(x,-3.85,.95),16);return
        if by<-2.4 and bx<-1.9:
            self.set_camera((-3.45,-5.35,2.1),(-3.5,-3.95,1.0),16)
        elif by<-2.4:
            from .scene import SINK_CENTER
            self.set_camera((SINK_CENTER[0]-.6,-5.9,2.0),(SINK_CENTER[0]-.3,-4.0,.85),18)
        else:
            center=base[:3,3]+np.array([0,0,.6])
            forward=base[:3,0].copy();forward[2]=0
            forward=forward/np.linalg.norm(forward) if np.linalg.norm(forward)>1e-6 else np.array([1.,0.,0.])
            eye=center+3.2*forward+np.array([0,0,1.1])
            eye[0]=np.clip(eye[0],-5.5,5.5);eye[1]=np.clip(eye[1],-6.,6.)
            self.set_camera(eye,center,24)

    async def frames_wait(self,count):
        for i in range(0,count,15):
            await Phase1Controller.frames_wait(self,min(15,count-i))
            if self.follow_camera: self.auto_camera()
            callback=getattr(self,'progress_callback',None)
            if callback and self.frame_counter-getattr(self,'_last_progress_frame',-30)>=30:
                self._last_progress_frame=self.frame_counter
                callback()

    def grasp_rotation(self,name):
        # Beaker: top-down by default; side grasp when it must be tipped (fingers clear of the stream).
        side=name is not None and (name!='beaker' or getattr(self,'beaker_side_grasp',False))
        local=np.array([[0.,0.,1.],[0.,1.,0.],[-1.,0.,0.]]) if side else np.diag([1.,-1.,-1.])
        return self.pose('panda_link0')[:3,:3]@local

    async def carry(self):
        base=self.pose('panda_link0')
        # .25 m suits the top-down beaker grasp; side grasps (cylinder, beaker carried with water)
        # need .40: at .25 the side-gripped beaker was out of reach (swap run 3, step 3).
        side=self.held and (self.held!='beaker' or getattr(self,'beaker_side_grasp',False))
        extension=.40 if side else .25;height=1.1
        # An upright rod hangs 14.5 cm below the hand: at .40 m / 1.10 m its tip (0.955 m) was below
        # the cylinder rim (1.05 m) and the drive-in to the stir pose swept it through the cylinder
        # (part 2d, step 12). Carry it pulled in and high instead (tip 1.055 m, 0.5 m ahead of base).
        seed=None
        if self.held=='stirring_rod' and self.world_matrix('/World/stirring_rod')[2,2]>.9:
            extension,height,seed=.20,1.20,self.ROD_UP_SEED
        target=base[:3,3]+base[:3,:3]@np.array([extension,0,0]); target[2]=height
        await self.move_arm(self.ik(target,self.grasp_rotation(self.held),seed=seed),2)

    def approach_pose(self,station,point=None):
        point=np.asarray(point if point is not None else [0,0,0])
        if station in ('glassware_cabinet','chemical_shelf'): return [float(point[0]+.76),float(point[1]),180]
        if station in ('workbench','table_a'): return [float(point[0]),-3.4,-90]
        if station=='table_b': return [float(point[0]),-2.15,90]
        if station=='table_c': return [float(point[0]),-3.2,-90]
        if station=='balance_station': return [float(point[0]),2.65,90]
        if station=='sink_station':
            from .scene import SINK_CENTER
            return [float(SINK_CENTER[0]),-3.2,-90]
        if station=='waste_bin': return [3.86,-1.7,0]
        return [-3.5,-3.2,-90]

    async def go_station(self,station,point=None,base_goal=None):
        from .skills import plan_base_route
        goal=self.approach_pose(station,point) if base_goal is None else base_goal
        base=self.pose('base_link')
        yaw=math.degrees(math.atan2(base[1,0],base[0,0]))
        if self.station==station and np.linalg.norm(base[:2,3]-goal[:2])<.04 and abs((yaw-goal[2]+180)%360-180)<3:
            return
        self.zone=station
        # A vessel holding water is driven gently: short moves were forced into 1 s (~1.5 m/s^2
        # peaks) and water left the held beaker during the first table-B -> table-A transfer.
        liquid=self.held in ('graduated_cylinder','beaker')
        self.linear_speed,self.angular_speed,self.min_nav_frames=(.12,12,180) if liquid else (.5,45,45) if self.held is None else (.30,30,60)
        await self.carry()
        # Retreat away from the current work surface before rotating a carried vessel.
        if self.station!='robot_start':
            retreat=base[:2,3]-.35*base[:2,0]
            try:
                route=plan_base_route(base[:2,3],retreat,self.obstacles)
            except ValueError: route=[]
            for x,y in route: await self.navigate(x,y,yaw)
        base=self.pose('base_link')
        # Turn in place in the open aisle before driving, so a held vessel never sweeps over a table.
        if abs((yaw-goal[2]+180)%360-180)>20:
            await self.navigate(float(base[0,3]),float(base[1,3]),goal[2]);yaw=goal[2]
        base=self.pose('base_link')
        # Slide sideways in the aisle first, then drive straight in: a diagonal approach swung a
        # held container through the neighbouring vessel on the bench (run 2, step 14).
        if abs(base[0,3]-goal[0])>.05 and self.station!='robot_start':
            try:
                for x,y in plan_base_route(base[:2,3],(goal[0],float(base[1,3])),self.obstacles): await self.navigate(x,y,yaw)
            except ValueError: pass
            base=self.pose('base_link')
        route=plan_base_route(base[:2,3],goal[:2],self.obstacles)
        for x,y in route: await self.navigate(x,y,yaw)
        await self.navigate(goal[0],goal[1],goal[2])
        self.station=station
        if self.held: self.check_grasp(self.held)

    async def pick(self,name):
        if name in ('beaker','graduated_cylinder') and name!=getattr(self,'assisted_pour_source',None):
            await super().pick(name); return
        await self.gripper(.04)
        self.filter_grasp_contacts(name)
        before=self.object_position(name).copy()
        rotation=self.grasp_rotation(name)
        target=before.copy()
        if name=='stirring_rod': target[2]+=.035
        target+=self.pose('panda_link0')[:3,0]*(.025 if name=='stirring_rod' else .015 if name=='graduated_cylinder' else .005)
        approach=target-self.pose('panda_link0')[:3,0]*.12
        if np.linalg.norm(target[:2]-self.pose('panda_link0')[:2,3])<.44:
            approach=target.copy(); approach[2]+=.08
        await self.move_arm(self.ik(approach,rotation),2)
        await self.cartesian(target,rotation,1)
        self.constrain_grasp(name)
        opening={'stirring_rod':.006,'graduated_cylinder':.024,'beaker':.03}.get(name,.025)
        await self.gripper(opening)
        lifted=target.copy(); lifted[2]=max(1.1,target[2]+.10)
        await self.cartesian(lifted,rotation,2)
        await self.frames_wait(60)
        self.check_grasp(name)
        rise=float(self.object_position(name)[2]-before[2])
        if rise<.07: raise RuntimeError(f'{name} lift failed: {rise:.3f}m')
        self.held=name
        hand=self.pose('endeffector')
        self.held_offset=hand[:3,:3].T@(self.object_position(name)-hand[:3,3])
        self.held_axis=hand[:3,:3].T@self.world_matrix('/World/'+name)[:3,2]
        self.log('pick_success',object=name,rise_m=rise,position=self.object_position(name).tolist())

    async def put(self,name,desired):
        rotation=self.grasp_rotation(name)
        desired=np.asarray(desired,dtype=float)
        offset=self.object_position(name)-self.pose('endeffector')[:3,3]
        target=desired-offset; target[2]+=.004
        above=target.copy(); above[2]+=.04
        await self.move_arm(self.ik(above,rotation),2)
        await self.cartesian(target,rotation,1)
        self.log('placement_release',object=name,target=desired.tolist(),actual=self.object_position(name).tolist())
        await self.release_object()
        await self.frames_wait(90)
        await self.finish_placement(name,desired)

    async def finish_placement(self,name,desired):
        rotation=self.grasp_rotation(name)
        retreat=self.pose('endeffector')[:3,3].copy()
        if name=='beaker' and not getattr(self,'beaker_side_grasp',False): retreat[2]+=.08
        elif np.linalg.norm(retreat[:2]-self.pose('panda_link0')[:2,3])<.44: retreat[2]+=.10
        else: retreat-=self.pose('panda_link0')[:3,0]*.10
        await self.cartesian(retreat,rotation,1)
        await self.carry(); await self.frames_wait(60)
        final=self.object_position(name)
        vertical=self.world_matrix('/World/'+name)[:3,2]
        upright=float(vertical[2]/np.linalg.norm(vertical))
        error=float(np.linalg.norm(final-np.asarray(desired)))
        if error>.035 or upright<.95: raise RuntimeError(f'{name} placement failed: {error:.3f}m, upright {upright:.3f}')
        self.log('place_success',object=name,position=final.tolist(),error_m=error,upright=upright)

    async def dispose_boat(self):
        name='weigh_boat'
        rotation=self.grasp_rotation(name)
        target=np.array([4.7,-1.7,1.05])
        await self.move_arm(self.ik(target,rotation),2)
        await self.release_object(); await self.frames_wait(180)
        actual=self.object_position(name)
        if not (4.425<actual[0]<4.975 and -1.975<actual[1]<-1.425 and actual[2]<.9): raise RuntimeError('Weigh boat did not land inside bin')
        await self.carry()
        self.log('dispose_success',object=name,position=actual.tolist())

    async def chemistry_gesture(self,action):
        """Execute vessel/rod macros while keeping chemistry quantities analytical."""
        skill=action['skill']
        destinations={'weigh':action.get('container'),'measure':action.get('tool'),
                      'transfer':action.get('destination'),'pour':action.get('destination'),
                      'adjust_volume':action.get('destination')}
        if skill in destinations:
            return await self.pour_macro(action['object'],destinations[skill])
        if skill=='stir':
            await self.stir_macro()
            return
        name=action.get('destination') or action.get('container') or action.get('tool') or action['object']
        if name=='balance': name='weigh_boat'
        pos=self.object_position(name).copy()
        # A contact-free observation/operation pose; chemical changes come from the state model.
        target=pos.copy(); target[2]=1.1
        base=self.pose('panda_link0'); target[:2]-=base[:2,0]*.12
        rotation=self.grasp_rotation(None)
        q=self.ik(target,rotation)
        await self.move_arm(q,1)
        await self.frames_wait(90)
        await self.carry()
        self.log('analytical_operation',skill=action['skill'],object=action['object'],physical_fluid_validation=False)


    async def place_in_sink(self,name,spot,base_y=-3.2):
        """Carry the held object over the sink wall and stand it on the basin floor."""
        spot=np.asarray(spot,dtype=float)
        await self.go_station('sink_station',base_goal=[float(spot[0]),base_y,-90])
        rotation=self.grasp_rotation(name)
        offset=self.object_position(name)-self.pose('endeffector')[:3,3]
        high=spot-offset;high[2]=max(high[2]+.25,1.15)      # clear the 0.93 m basin wall first
        await self.move_arm(self.ik(high,rotation),2.5)
        await self.put(name,spot)
        self.log('sink_placement',object=name,spot=spot.tolist())

    def pour_geometry_report(self,source,destination,source_pose=None,check_alignment=True):
        from .skills import POUR_GEOMETRY,check_pour_alignment,boxes_overlap
        from .glassware import collider_boxes
        source_pose=self.world_matrix('/World/'+source) if source_pose is None else source_pose
        receiver_pose=self.world_matrix('/World/'+destination)
        expected=getattr(self,'pour_angle_deg',65)
        result=check_pour_alignment(source_pose.tolist(),receiver_pose.tolist(),POUR_GEOMETRY[source],POUR_GEOMETRY[destination],min_tilt_deg=expected-10,max_tilt_deg=expected+10)
        source_boxes=collider_boxes(self.stage,'/World/'+source,source_pose.tolist())
        names=list(self.config['homes'])+['workbench_top','glassware_cabinet_top','chemical_shelf_top','balance_station_top','balance','sink_station','waste_bin','waste_tub','Floor','salt_jar','lab_scale','table_b','table_c','rod_rest']
        overlaps=[]
        for name in names:
            if name==source:continue
            path='/World/'+name
            if not self.stage.GetPrimAtPath(path):continue
            boxes=collider_boxes(self.stage,path,self.world_matrix(path).tolist())
            for a in source_boxes:
                for b in boxes:
                    if boxes_overlap(a,b,clearance_m=.003):
                        overlaps.append([a['path'],b['path']])
                        if len(overlaps)>=3:break
                if len(overlaps)>=3:break
            if len(overlaps)>=3:break
        result.update(source=source,destination=destination,overlaps=overlaps,
                      geometry_passed=(result['aligned'] if check_alignment else True) and not overlaps,
                      collision_check='conservative boxes from authored colliders, 3 mm clearance')
        return result

    async def pour_macro(self,source,destination):
        """Grasp/tilt/replace rigid vessels; amount transfer is analytical."""
        station=self.station
        original=self.object_position(source).copy()
        await self.go_station(station,original)
        await self.pick(source)
        await self.carry()
        direction=self.pose('panda_link0')[:3,0].copy()
        # Roll about the approach axis; pitching the palm down exceeded joint limits.
        axis=direction.copy()
        rotation=self.grasp_rotation(source)
        angle=math.radians(65)
        from .skills import POUR_GEOMETRY,pour_outlet_local,transform_point
        hand=self.pose('endeffector')
        object_in_hand=hand[:3,:3].T@self.world_matrix('/World/'+source)[:3,:3]
        receiver=self.world_matrix('/World/'+destination)
        dest=np.asarray(transform_point(receiver.tolist(),(0,0,POUR_GEOMETRY[destination]['top_m'])))
        half={'beaker':.075,'graduated_cylinder':.075,'weigh_boat':.0125,'nacl_bottle':.115,'water_bottle':.115}
        tilt=Rotation.from_rotvec(axis*angle).as_matrix()
        end_rotation=tilt@rotation@object_in_hand
        end_pose=np.eye(4);end_pose[:3,:3]=end_rotation
        outlet=np.asarray(pour_outlet_local(end_pose.tolist(),POUR_GEOMETRY[source]))
        desired_center=dest+np.array([0,0,.045])-end_rotation@outlet
        support_top=1.04 if station=='balance_station' else .9
        desired_center[2]=max(desired_center[2],support_top+half[source]+.015)
        if source=='weigh_boat': desired_center[2]=max(desired_center[2],dest[2]+.04)
        desired_hand=desired_center-rotation@self.held_offset
        goal=desired_hand[:2]-.73*direction[:2]
        yaw=math.degrees(math.atan2(direction[1],direction[0]))
        await self.go_station(station,base_goal=[float(goal[0]),float(goal[1]),yaw])
        cap=self.stage.GetPrimAtPath('/World/'+source+'/Cap')
        if cap:
            UsdGeom.Imageable(cap).CreateVisibilityAttr().Set('invisible')
            UsdPhysics.CollisionAPI(cap).GetCollisionEnabledAttr().Set(False)
            self.log('cap_opening_assumed',object=source,robot_cap_manipulation=False)
        # Solve the complete tilt before starting it. Keep the object center fixed.
        moves=[]; seed=self.q.copy()
        for theta in np.linspace(0,angle,9):
            orientation=Rotation.from_rotvec(axis*theta).as_matrix()@rotation
            target=desired_center-orientation@self.held_offset
            seed=self.ik(target,orientation,seed=seed)
            moves.append(seed)
        # Reject unsafe sampled paths before moving over the receiver.
        previous=self.q.copy()
        for q in moves:
            for fraction in (.5,1.):
                predicted_hand=self.fk(previous+(q-previous)*fraction)
                predicted=np.eye(4)
                predicted[:3,:3]=predicted_hand[:3,:3]@object_in_hand
                predicted[:3,3]=predicted_hand[:3,3]+predicted_hand[:3,:3]@self.held_offset
                check=self.pour_geometry_report(source,destination,predicted,check_alignment=False)
                if not check['geometry_passed']:
                    self.log('pour_geometry_rejected',**check)
                    raise RuntimeError('Pour path would clip a vessel or laboratory surface')
            previous=q
        self._pour_clearance_active=(source,destination)
        try:
            await self.move_arm(moves[0],2)
            for q in moves[1:]: await self.move_arm(q,.35)
            await self.frames_wait(90)
            evidence=self.pour_geometry_report(source,destination)
            self.log('pour_geometry_check',**evidence)
            if not evidence['geometry_passed']:
                raise RuntimeError('Pour rejected: '+str(evidence.get('reasons',[]))+str(evidence['overlaps']))
            self.log('vessel_tilt',object=source,destination=destination,angle_deg=evidence['source_tilt_deg'],quantity_model='analytical',physical_spill_validated=False)
            for q in reversed(moves[:-1]): await self.move_arm(q,.35)
            await self.carry()
        finally:
            self._pour_clearance_active=None
        await self.go_station(station,original)
        await self.put(source,original)
        if cap:
            UsdGeom.Imageable(cap).CreateVisibilityAttr().Set('inherited')
            UsdPhysics.CollisionAPI(cap).GetCollisionEnabledAttr().Set(True)
        return evidence

    async def stir_macro(self,cycles=1,until=None,max_seconds=None,wall_clearance_m=None,
                         beaker_inner_radius_m=.027,lap_seconds=3.,lap_points=24,rim_center=None,clockwise=True,keep_rod=False):
        """Stir the beaker with circular rod laps.

        Default: the original small 6 mm orbit for `cycles` laps. With wall_clearance_m the rod
        centre follows the beaker wall instead: radius = inner radius - rod radius - clearance.
        With `until` it keeps lapping until until() is true (at least one lap) or max_seconds of
        simulated time pass."""
        import omni.timeline
        station=self.station
        original=self.object_position('stirring_rod').copy()
        if self.held!='stirring_rod':
            await self.go_station(station,original)
            await self.pick('stirring_rod')
        await self.carry()
        direction=self.pose('panda_link0')[:3,0].copy()
        rotation=self.grasp_rotation('stirring_rod')
        if rim_center is not None:
            # Camera-detected centre of the opening (world x, y, rim z); the glass is 15 cm deep
            # rim to origin-offset, so the rod tip still ends 2.2 cm above the inside floor.
            center=np.array(rim_center,dtype=float);center[2]=center[2]-.075-.075+.022+.11
        else:
            center=self.object_position('beaker').copy()
            # Rod tip stays above the glass bottom, with a small orbit inside the wall.
            center[2]=self.object_position('beaker')[2]-.075+.022+.11
        target=center-rotation@self.held_offset
        goal=target[:2]-.73*direction[:2]
        yaw=math.degrees(math.atan2(direction[1],direction[0]))
        await self.go_station(station,base_goal=[float(goal[0]),float(goal[1]),yaw])
        above=target.copy(); above[2]=1.205
        # Preflight insertion and every orbit point, rather than discovering a bad pose mid-stir.
        self.ik(above,rotation)
        if wall_clearance_m is None: radius,n,step=.006,12,.3
        else:
            rod_radius=float(UsdGeom.Cylinder(self.stage.GetPrimAtPath('/World/stirring_rod')).GetRadiusAttr().Get())
            radius=beaker_inner_radius_m-rod_radius-wall_clearance_m
            if radius<=0: raise ValueError('Rod and wall clearance leave no room to stir')
            n=int(lap_points);step=lap_seconds/n
        points=[target+np.array([radius*math.cos(a),radius*math.sin(a),0]) for a in np.linspace(0,(-1 if clockwise else 1)*2*math.pi,n+1)]  # clockwise seen from above
        for point in points: self.ik(point,rotation)
        high=self.pose('endeffector')[:3,3].copy(); high[2]=1.205
        await self.cartesian(high,rotation,1)
        # Straight line at full height over the near rim (tip ~1 cm above it), then straight down;
        # a joint-space move here could dip the tip into the rim.
        await self.cartesian(above,rotation,2)
        await self.cartesian(target,rotation,2)
        rim_now=np.array(rim_center,dtype=float) if rim_center is not None else self.object_position('beaker')+np.array([0,0,.075])
        self.follow_camera=False
        camera=UsdGeom.Camera(self.stage.GetPrimAtPath('/World/CollectionCamera'))
        camera.GetFocalLengthAttr().Set(22)
        UsdGeom.Xformable(camera).MakeMatrixXform().Set(pour_camera_matrix(rim_now,self.pose('base_link')[:3,3]))
        await self.cartesian(points[0],rotation,1)  # out from the centre to the lap circle
        timeline=omni.timeline.get_timeline_interface();start=timeline.get_current_time()
        laps=0;finished=False
        self.stirring=True
        try:
            while True:
                for point in points[1:]: await self.cartesian(point,rotation,step)
                laps+=1
                if until is None:
                    if laps>=cycles: break
                elif until(): finished=True;break
                if max_seconds is not None and timeline.get_current_time()-start>=max_seconds: break
        finally:self.stirring=False
        await self.cartesian(target,rotation,1)
        await self.cartesian(above,rotation,2)
        # Exit: at `above` the rod tip (15 cm below the hand) is only ~1 cm over the rim, and the arm
        # cannot reach higher from here. Swinging straight to the carry pose dragged the tip across
        # the rim and tipped the beaker (run 20261211T082603857163Z). Instead keep the arm still and
        # back the base straight away 30 cm, so the rod leaves on a level line.
        base=self.pose('base_link');yaw_now=math.degrees(math.atan2(base[1,0],base[0,0]))
        back=base[:2,3]-.30*base[:2,0]
        await self.navigate(float(back[0]),float(back[1]),yaw_now)
        self.follow_camera=True
        self.stir_result={'laps':laps,'radius_m':radius,'wall_clearance_m':wall_clearance_m,
                          'direction':'clockwise' if clockwise else 'counterclockwise',
                          'center_source':'overhead camera' if rim_center is not None else 'simulator pose',
                          'stir_seconds':timeline.get_current_time()-start,'stopped_because_dissolved':finished}
        self.log('rod_stir_motion',**self.stir_result,dissolution_model='scripted; stirring raises the dissolution rate')
        await self.carry()
        if keep_rod:return
        await self.go_station(station,original)
        await self.put('stirring_rod',original)

    # Stirring configurations found by the offline sweep (base .65-.73 m behind the cylinder).
    STIR_SEEDS=[np.array([.54,-1.24,-.41,-2.6,-1.51,2.77,-1.26]),np.array([.81,-1.22,-.52,-2.52,-1.73,2.6,-1.17]),
                np.array([.97,-1.17,-.61,-2.44,-1.86,2.54,-1.12])]
    # Pulled-in upright-rod carry on the rod-pick branch: every upright carry uses this configuration,
    # so the lay-down always starts from the joint state the offline check verified.
    ROD_UP_SEED=np.array([.15,-1.41,-.04,-2.44,-.28,2.59,-2.16])

    def plan_stir(self,center,strokes=4,amp=.014,base=None,points_per_stroke=24,heights=(1.25,1.23,1.205)):
        """Joint paths for the straight stir, planned outward from the stirring configuration so the
        descent is the mirror of a well-conditioned lift (planned downward from the carry, joint 6
        drifted onto its 3.0 rad limit; offline check 2026-12-11). Pass height: the highest of
        `heights` (rod tip 14.5 cm under the hand) whose path keeps every joint clear of its limits."""
        L=self.pose('panda_link0') if base is None else base
        R=L[:3,:3]@self.SIDE_LOCAL
        target=np.asarray(center,float)-R@self.held_offset
        side=L[:3,1].copy();side[2]=0;side/=np.linalg.norm(side)
        carry=L[:3,3]+L[:3,:3]@np.array([.20,0,0]);carry[2]=1.20
        room=lambda q:float(np.min(np.minimum(q-self.limits[:,0],self.limits[:,1]-q)))
        best=None
        for s in [*self.STIR_SEEDS,self.q]:
            try:q=self.ik(target,R,seed=s,base=L)
            except RuntimeError:continue
            if best is None or room(q)>room(best):best=q
        if best is None:raise RuntimeError('Stir pose unreachable')
        def seg(a,b,step=.02):
            n=max(2,int(np.linalg.norm(b-a)/step));return [a+(b-a)*i/n for i in range(1,n+1)]
        def chain(q,pts):
            out=[q]
            for p in pts:out.append(self.ik(p,R,seed=out[-1],base=L))
            return out
        n=int(points_per_stroke)
        stir=chain(best,[target+side*amp*math.sin(2*math.pi*k/n) for k in range(1,int(strokes)*n+1)])
        failure=None
        for h in heights:
            above=target.copy();above[2]=h;high=carry.copy();high[2]=h
            try:
                lift=chain(best,seg(target,above))
                back=chain(lift[-1],seg(above,high)+seg(high,carry))
            except RuntimeError as exc:failure=str(exc);continue
            allq=lift+back+stir
            steps=[float(np.max(np.abs(b-a))) for path in (lift,back,stir) for a,b in zip(path,path[1:])]
            if min(room(q) for q in allq)<.03 or max(steps)>.2:
                failure=f'height {h}: joint room {min(room(q) for q in allq):.3f}, max step {max(steps):.3f}';continue
            return {'target':target,'above':above,'carry':carry,'height':h,'rotation':R,'lift':lift,'back':back,'stir':stir,
                    'min_joint_room':min(room(q) for q in allq),'max_joint_step':max(steps),'amp':amp}
        raise RuntimeError('No clean stir path: '+str(failure))

    async def glide_q(self,qs,seconds):
        """Move through planned joint configurations at a steady pace, one target per frame."""
        path=[self.q.copy()]+[np.asarray(q) for q in qs]
        frames=max(len(path),int(seconds*60))
        for f in range(1,frames+1):
            u=f/frames*(len(path)-1);k=min(int(u),len(path)-2)
            self.set_arm(path[k]+(path[k+1]-path[k])*(u-k))
            await self.frames_wait(1)
        await self.frames_wait(20)
        error=float(np.linalg.norm(self.pose('endeffector')[:3,3]-self.fk(path[-1])[:3,3]))
        if error>.01:raise RuntimeError(f'Arm tracking error {error*1000:.1f} mm on a planned path')

    async def stir_line(self,strokes=4,rim_center=None,inner_radius_m=.022,wall_clearance_m=.002,
                        stroke_seconds=2.,reach=.65):
        """Straight back-and-forth stir (user spec, 2026-12-11): carry the upright rod pulled in, rise,
        pass over the rim high, lower it straight down into the centre of the cylinder, move it
        `strokes` times back and forth along the robot's sideways axis (seen left-right from the
        front) with the rod surface `wall_clearance_m` inside the glass, lift it straight up and out."""
        import omni.timeline
        if self.held!='stirring_rod':raise RuntimeError('stir_line needs the rod in hand')
        station=self.station
        rod_radius=float(UsdGeom.Cylinder(self.stage.GetPrimAtPath('/World/stirring_rod')).GetRadiusAttr().Get())
        amp=inner_radius_m-rod_radius-wall_clearance_m
        if amp<=0:raise ValueError('Rod and wall clearance leave no room to stir')
        center=np.array(rim_center if rim_center is not None else self.object_position('graduated_cylinder')+np.array([0,0,.075]),float)
        center[2]-=.018      # rod centre 1.8 cm under the rim: the tip ends 1.2 cm above the floor
        direction=self.pose('panda_link0')[:3,0].copy();direction[2]=0;direction/=np.linalg.norm(direction)
        target=center-self.grasp_rotation('stirring_rod')@self.held_offset
        goal=target[:2]-reach*direction[:2];yaw=math.degrees(math.atan2(direction[1],direction[0]))
        # Fail before driving if the stir has no clean path from the planned base pose.
        bl=self.pose('base_link');ahead_goal=np.eye(4)
        ahead_goal[:3,:3]=Rotation.from_euler('z',yaw,degrees=True).as_matrix();ahead_goal[:3,3]=[goal[0],goal[1],bl[2,3]]
        self.plan_stir(center,strokes,amp,base=ahead_goal@np.linalg.inv(bl)@self.pose('panda_link0'))
        await self.go_station(station,base_goal=[float(goal[0]),float(goal[1]),yaw])
        plan=self.plan_stir(center,strokes,amp)   # re-planned from where the base actually stopped
        self.log('stir_planned',height_m=plan['height'],min_joint_room_rad=plan['min_joint_room'],max_joint_step_rad=plan['max_joint_step'])
        await self.move_arm(plan['back'][-1],2.5)               # same carry pose, planned joint state
        await self.glide_q(plan['back'][::-1][1:],5.)           # rise, then level over the near rim
        rim_now=np.array(rim_center,dtype=float) if rim_center is not None else self.object_position('graduated_cylinder')+np.array([0,0,.075])
        self.follow_camera=False
        camera=UsdGeom.Camera(self.stage.GetPrimAtPath('/World/CollectionCamera'))
        camera.GetFocalLengthAttr().Set(22)
        UsdGeom.Xformable(camera).MakeMatrixXform().Set(pour_camera_matrix(rim_now,self.pose('base_link')[:3,3]))
        try:
            await self.glide_q(plan['lift'][::-1][1:],3.)       # straight down into the centre
            timeline=omni.timeline.get_timeline_interface();start=timeline.get_current_time()
            self.stirring=True
            try:await self.glide_q(plan['stir'][1:],int(strokes)*stroke_seconds)
            finally:self.stirring=False
            seconds=timeline.get_current_time()-start
            await self.glide_q(plan['lift'][1:],3.)             # straight up and out
            await self.glide_q(plan['back'][1:],5.)             # back over the near rim, down to the carry
        finally:self.follow_camera=True
        self.stir_result={'strokes':int(strokes),'motion':'straight back-and-forth along the robot sideways axis',
                          'amplitude_m':amp,'sweep_width_m':2*(amp+rod_radius),'inner_diameter_m':2*inner_radius_m,
                          'wall_clearance_m':wall_clearance_m,'pass_height_m':plan['height'],
                          'center_source':'overhead camera' if rim_center is not None else 'simulator pose','stir_seconds':seconds}
        self.log('rod_stir_motion',**self.stir_result,dissolution_model='scripted; stirring raises the dissolution rate')


    async def sink_macro(self,skill):
        name=self.held
        rotation=self.grasp_rotation(name)
        from .scene import SINK_CENTER
        target=np.array([SINK_CENTER[0],-3.95,1.02])
        q=self.ik(target,rotation)
        await self.move_arm(q,2)
        if skill=='discard_solution':
            center=self.object_position(name).copy()
            axis=self.pose('panda_link0')[:3,0]
            moves=[]; seed=self.q.copy()
            for angle in np.linspace(0,math.radians(55),8):
                r=Rotation.from_rotvec(axis*angle).as_matrix()@rotation
                seed=self.ik(center-r@self.held_offset,r,seed=seed)
                moves.append(seed)
            for q in moves[1:]: await self.move_arm(q,.3)
            await self.frames_wait(60)
            for q in reversed(moves[:-1]): await self.move_arm(q,.3)
        else:
            # A visible stream illustrates the cleaning state; it exerts no fluid forces.
            from .glassware import material,bind
            stream=UsdGeom.Cylinder.Define(self.stage,'/World/AnalyticalRinseStream')
            stream.CreateRadiusAttr(.004); stream.CreateHeightAttr(.4)
            xf=UsdGeom.Xformable(stream)
            op=stream.GetPrim().GetAttribute('xformOp:translate')
            op=UsdGeom.XformOp(op) if op else xf.AddTranslateOp()
            op.Set(Gf.Vec3d(SINK_CENTER[0],-3.95,1.2))
            bind(stream.GetPrim(),material(self.stage,'/World/RinseWaterMaterial',(.1,.4,.8),.6))
            stream.CreateVisibilityAttr().Set('inherited')
            try: await self.frames_wait(180)
            finally: stream.CreateVisibilityAttr().Set('invisible')
        await self.carry()
        self.log('sink_motion',object=name,skill=skill,cleaning_and_contents_model='analytical')


    async def particle_pour(self,*args,**kwargs):
        """Pour with the close-up camera, then hand the viewer back to the zone cameras."""
        try: return await self._particle_pour(*args,**kwargs)
        finally: self.follow_camera=True

    async def _particle_pour(self,liquid,tilt_deg=-120,outlet_height_m=.03,return_source=False,outlet_bias_m=.01,
                            step_seconds=.3,slow_from_deg=None,slow_step_seconds=None,settle_frames=0,
                            source='graduated_cylinder',event='particle_transfer',outlet_tolerance_m=.002,
                            strict_alignment=True,stop_when=None,stop_after_deg=90,destination='beaker',
                            station='workbench',step_deg=5.,hold_while=None,hold_max_s=6.,settle_after_frames=300,
                            reverse_stride=1,aim_offset_m=None,aim_offset_fn=None,pivot_on_lip=False,correct_from_deg=60):
        """return_source: False leaves the vessel tilted; True untilts and puts it back where it was;
        'hold' untilts and keeps holding it (to carry it elsewhere)."""
        """Isolated particle pour from a held vessel (cylinder water or weigh-boat salt) into the beaker."""
        from .skills import POUR_GEOMETRY,pour_outlet_local,transform_point
        self.assisted_pour_source=source
        self.pour_angle_deg=abs(tilt_deg)
        rim_top=POUR_GEOMETRY[destination]['top_m']
        original=self.object_position(source).copy()
        if self.held!=source:
            await self.go_station(station,original)
            await self.pick(source)
        await self.carry()
        hand=self.pose('endeffector')
        object_in_hand=hand[:3,:3].T@self.world_matrix('/World/'+source)[:3,:3]
        rotation=self.grasp_rotation(source)
        axis=self.pose('panda_link0')[:3,0].copy()
        # aim_offset_m: world shift of the aim point, e.g. to put an off-centre salt pile (not the
        # middle of the container's edge) over the middle of the opening.
        shift=np.zeros(3) if aim_offset_m is None else np.asarray(aim_offset_m,float)
        rim=np.asarray(transform_point(self.world_matrix('/World/'+destination).tolist(),(0,0,rim_top)))+shift
        yaw=math.degrees(math.atan2(axis[1],axis[0]))
        base_now=self.pose('base_link');link0_in_base=np.linalg.inv(base_now)@self.pose('panda_link0')
        def tilt_geometry(tilt):
            end_rotation=Rotation.from_rotvec(axis*math.radians(tilt)).as_matrix()@rotation@object_in_hand
            temp=np.eye(4);temp[:3,:3]=end_rotation
            outlet=np.asarray(pour_outlet_local(temp.tolist(),POUR_GEOMETRY[source]))
            flow=end_rotation[:2,2];flow=flow/np.linalg.norm(flow)
            center=rim+np.r_[-outlet_bias_m*flow,outlet_height_m]-end_rotation@outlet
            return flow,center,center-rotation@self.held_offset,np.linspace(0,tilt,round(abs(tilt)/step_deg)+1)
        def plan_tilt(seed0=None,base=None):
            trajectory=[];seed=self.q.copy() if seed0 is None else np.asarray(seed0,float).copy()
            for angle in angles:
                hand_rotation=Rotation.from_rotvec(axis*math.radians(angle)).as_matrix()@rotation
                object_rotation=hand_rotation@object_in_hand
                pose=np.eye(4);pose[:3,:3]=object_rotation
                lip=np.asarray(pour_outlet_local(pose.tolist(),POUR_GEOMETRY[source]))
                source_center=center.copy()
                # pivot_on_lip: the pouring edge stays on the aim point at every angle (the vessel turns
                # about that edge). Otherwise it only reaches the aim from 60-75 deg, and at small tilts
                # the edge sat up to 3 cm past the aim: rolling salt grains left from there onto the rim.
                blend=1. if pivot_on_lip else float(np.clip((abs(angle)-60)/15,0,1))
                direction=object_rotation[:2,2]
                direction=direction/np.linalg.norm(direction) if np.linalg.norm(direction)>1e-6 else flow
                aim=rim+np.r_[-outlet_bias_m*direction,outlet_height_m]
                source_center[:2]=(1-blend)*center[:2]+blend*(aim-object_rotation@lip)[:2]
                target=source_center-hand_rotation@self.held_offset
                previous_seed=seed.copy()
                seed=self.ik(target,hand_rotation,seed=seed,base=base)
                if trajectory and np.max(np.abs(seed-previous_seed))>.35:
                    raise RuntimeError('Pour path rejected: IK changes branch between tilt targets')
                trajectory.append((float(angle),target,hand_rotation,seed.copy()))
            q0=trajectory[0][3]
            for f in (.25,.5,.75):   # the vessel must stay upright while the arm moves to the start of the tilt
                z=(self.fk(self.q+(q0-self.q)*f,base)[:3,:3]@object_in_hand)[:,2]
                if z[2]<math.cos(math.radians(4)):raise RuntimeError('Pour start would tilt the held vessel')
            return trajectory
        # Plan every candidate before moving. The tilt is a rotation of joint 7 about the hand axis,
        # which has ~+-166 deg of travel: from some grasps a 120 deg tilt to the left runs into the
        # joint limit (IK flips branch; part 2 attempts 1-3), while the same tilt to the right is
        # smooth. So try both tilt directions, then nearer/farther base poses, then other seeds.
        trajectory=None;last_error=None
        for tilt in (tilt_deg,-tilt_deg):
            flow,center,target_hand,angles=tilt_geometry(tilt)
            for reach in (.73,.68,.78,.63,.83):
                goal=target_hand[:2]-reach*axis[:2]
                base_goal=base_now.copy();base_goal[:2,3]=goal
                for seed0 in (None,[0,-.3,0,-1.9,0,1.6,.8],[0,.2,0,-1.2,0,1.5,.8],[0,-.6,0,-2.3,0,1.9,.8],[0,0,0,-1.6,0,1.9,-.8]):
                    try:trajectory=plan_tilt(seed0,base_goal@link0_in_base);break
                    except (RuntimeError,ValueError) as exc:last_error=exc
                if trajectory is not None:break
                self.log('pour_base_retry',tilt_deg=tilt,reach_m=reach,reason=str(last_error)[:120])
            if trajectory is not None:break
        if trajectory is None:raise last_error
        self.log('pour_path_selected',tilt_deg=tilt,reach_m=reach,seed=None if seed0 is None else list(seed0))
        tilt_deg=tilt;self.pour_angle_deg=abs(tilt)
        await self.go_station(station,base_goal=[float(goal[0]),float(goal[1]),yaw])
        if aim_offset_fn is not None:
            # Measured after the base has stopped at the pour pose (that stop is what moves the
            # contents): shift the aim and re-plan the tilt from here.
            # Always re-plan from where the base actually stopped (a few mm from the goal shifted
            # the planned edge by ~4 mm in the dry run).
            extra=np.asarray(aim_offset_fn(),float)
            shift=shift+extra;rim=rim+extra
            flow,center,target_hand,angles=tilt_geometry(tilt)
            trajectory=plan_tilt(seed0,self.pose('panda_link0'))
            self.log('pour_aim_shifted',offset_m=extra.tolist())
        self.follow_camera=False
        camera=UsdGeom.Camera(self.stage.GetPrimAtPath('/World/CollectionCamera'))
        camera.CreateClippingRangeAttr(Gf.Vec2f(.01,100))
        camera.GetFocalLengthAttr().Set(22)
        UsdGeom.Xformable(camera).MakeMatrixXform().Set(pour_camera_matrix(rim,self.pose('base_link')[:3,3]))
        previous=self.q.copy();previous_angle=0.
        for angle,target,r,q in trajectory:
            for fraction in (.5,1.):
                predicted_hand=self.fk(previous+(q-previous)*fraction)
                predicted=np.eye(4);predicted[:3,:3]=predicted_hand[:3,:3]@object_in_hand
                predicted[:3,3]=predicted_hand[:3,3]+predicted_hand[:3,:3]@self.held_offset
                check=self.pour_geometry_report(source,destination,predicted,check_alignment=False)
                if not min(abs(previous_angle),abs(angle))-3<=check['source_tilt_deg']<=max(abs(previous_angle),abs(angle))+3:
                    raise RuntimeError('Pour path rejected: unintended intermediate vessel rotation')
                if not check['geometry_passed']:
                    self.log('particle_pour_preflight_rejected',**check)
                    raise RuntimeError('Particle pour trajectory lacks vessel/table clearance')
            previous=q;previous_angle=angle
        self._pour_clearance_active=(source,destination)
        max_outlet_error=0.
        try:
            previous_angle=0.;executed=0;stopped_at=None
            for angle,target,r,q in trajectory:
                self._pour_tilt_limits=(min(abs(previous_angle),abs(angle))-3,max(abs(previous_angle),abs(angle))+3)
                slow=slow_from_deg is not None and abs(angle)>=abs(slow_from_deg)
                seconds=1. if angle==0 else (slow_step_seconds or step_seconds) if slow else step_seconds
                await self.precise_tool_pose(target,r,seconds=seconds,joint_seed=q,max_joint_delta=None if angle==0 else .35)
                if slow and settle_frames:await self.frames_wait(settle_frames)
                if abs(angle)>=correct_from_deg and angle!=0:
                    for attempt in range(4):
                        receiver=self.world_matrix('/World/'+destination)
                        aim=np.asarray(transform_point(receiver.tolist(),(0,0,rim_top)))+shift
                        actual=self.world_matrix('/World/'+source)
                        lip_world=np.asarray(transform_point(actual.tolist(),pour_outlet_local(actual.tolist(),POUR_GEOMETRY[source])))
                        direction=actual[:2,2];direction=direction/np.linalg.norm(direction)
                        aim=aim+np.r_[-outlet_bias_m*direction,outlet_height_m]
                        correction=aim-lip_world
                        correction[2]=0
                        error=float(np.linalg.norm(correction))
                        if error<=outlet_tolerance_m:break
                        target=target.copy();target+=correction
                        await self.precise_tool_pose(target,r,seconds=.3,max_joint_delta=.35)
                    if error>outlet_tolerance_m:
                        if strict_alignment:raise RuntimeError(f'Outlet alignment error {error*1000:.1f}mm')
                        self.log('outlet_alignment_warning',commanded_deg=float(angle),error_m=error,tolerance_m=outlet_tolerance_m)
                    max_outlet_error=max(max_outlet_error,error)
                self.log('particle_pour_angle',commanded_deg=angle,actual_tilt_deg=math.degrees(math.acos(float(np.clip(self.world_matrix('/World/'+source)[2,2],-1,1)))),
                         sim_time_s=omni.timeline.get_timeline_interface().get_current_time())
                previous_angle=angle;executed+=1
                # Weighing: hold this angle while grains are still running out; tilt further only
                # once the flow has stopped, and stop as soon as the target is reached.
                if hold_while is not None and abs(angle)>=stop_after_deg:
                    for _ in range(int(hold_max_s*4)):
                        if (stop_when is not None and stop_when()) or not hold_while():break
                        await self.frames_wait(15)
                # Stop tilting once the source is empty: steeper angles only add reach/collision risk.
                if stop_when is not None and abs(angle)>=stop_after_deg and stop_when():
                    stopped_at=float(angle);self.log('pour_stopped_source_empty',commanded_deg=stopped_at);break
            if settle_after_frames:await self.frames_wait(settle_after_frames)
            evidence=self.pour_geometry_report(source,destination)
            self.log('particle_pour_geometry',**evidence)
            if not evidence['geometry_passed']:
                if strict_alignment or evidence.get('overlaps'):raise RuntimeError('Actual particle pour outlet/clearance check failed')
                self.log('virtual_stream_check_waived',reasons=evidence.get('reasons'),note='acceptance uses measured particle capture')
            await self.capture_event(event,len(self.events))
            evidence['stopped_source_empty_deg']=stopped_at
            if not return_source:
                evidence['max_outlet_xy_error_m']=max_outlet_error
                evidence['source_returned']=False
                return evidence
            back=list(reversed(trajectory[:executed-1]))
            if reverse_stride>1:back=back[reverse_stride-1::reverse_stride]+([back[-1]] if back and (len(back)%reverse_stride) else [])
            for angle,target,r,q in back:
                self._pour_tilt_limits=(min(abs(previous_angle),abs(angle))-3,max(abs(previous_angle),abs(angle))+3)
                await self.precise_tool_pose(target,r,seconds=.3,joint_seed=q,max_joint_delta=.35*reverse_stride)
                previous_angle=angle
            self._pour_tilt_limits=None
            await self.carry()
        finally:
            self._pour_clearance_active=None
            self._pour_tilt_limits=None
        evidence['max_outlet_xy_error_m']=max_outlet_error
        if return_source=='hold':
            evidence['source_returned']=False;evidence['source_held']=True
            return evidence
        await self.go_station('workbench',original)
        await self.put(source,original)
        evidence['max_outlet_xy_error_m']=max_outlet_error
        return evidence


    # ---- Stirring rod lying on the bench: top-down pick, turn upright in the air, lay back down.
    SIDE_LOCAL=np.array([[0.,0.,1.],[0.,1.,0.],[-1.,0.,0.]])

    def rod_rotation(self,t):
        """t=0: top-down grasp of the lying rod (rod along the robot's reach axis);
        t=1: the side grasp used for stirring (rod vertical, long end down)."""
        turn=Rotation.from_rotvec([0.,(1.-t)*math.pi/2,0.]).as_matrix()
        return self.pose('panda_link0')[:3,:3]@turn@self.SIDE_LOCAL

    ROD_LOW,ROD_HIGH,ROD_BACK=1.03,1.14,.30   # IK-checked: top-down only reaches ~1.03 m here

    async def turn_rod(self,upright,steps=9):
        """Turn the held rod between lying (top-down hold) and upright, 30 cm in front of the
        bench edge, rising while it turns so the hanging tip stays above ~0.98 m."""
        hand=self.pose('endeffector')[:3,3].copy()
        seed=self.q.copy();qs=[]
        for t in np.linspace(0,1,steps):
            u=t if upright else 1-t
            point=hand.copy();point[2]=self.ROD_LOW+(self.ROD_HIGH-self.ROD_LOW)*u
            seed=self.ik(point,self.rod_rotation(u),seed=seed);qs.append(seed)
        for q in qs:await self.move_arm(q,.6)
        self.log('rod_turned',upright=upright,hand_m=self.pose('endeffector')[:3,3].tolist())

    # Top-down rod branch (offline IK check of the whole pick/stir/lay path): joint 7 near -2.3.
    # Unseeded IK from the carry pose found a branch with joint 7 at its limit; the descent then
    # failed and the arm shoved the base 12 cm back (part 2e).
    ROD_SEED=np.array([0.,-.3,0.,-2.2,0.,2.0,-.8])

    def check_joint_margin(self,q,what,margin=.05):
        room=np.minimum(q-self.limits[:,0],self.limits[:,1]-q)
        if np.min(room)<margin:
            raise RuntimeError(f'{what}: joint {int(np.argmin(room))+1} within {np.min(room):.3f} rad of its limit')

    async def pick_lying_rod(self,name='stirring_rod'):
        await self.gripper(.04)
        rod=self.object_position(name).copy()
        top=self.rod_rotation(0.);base=self.pose('panda_link0');ahead=base[:3,0]
        # Grasp 3.5 cm past the centre (upper half once upright): the hand then sits 3.5 cm above
        # the rod centre, which lets the tip reach 1.2 cm above the cylinder floor while the hand
        # can still lift the tip ~1 cm over the rim.
        grasp=rod+ahead*.035;grasp[2]=rod[2]+.002
        above=grasp.copy();above[2]+=.10
        q_above=self.ik(above,top,seed=self.ROD_SEED);self.check_joint_margin(q_above,'rod pick')
        # Turn the hand onto that branch at the carry pose, in free space, then go in on straight lines.
        carry=base[:3,3]+base[:3,:3]@np.array([.25,0,0]);carry[2]=1.1
        await self.move_arm(self.ik(carry,top,seed=q_above),2.5)
        await self.cartesian(above,top,2)
        await self.cartesian(grasp,top,1.5)
        self.constrain_grasp(name)
        await self.gripper(.006)
        lifted=grasp.copy();lifted[2]=self.ROD_LOW
        await self.cartesian(lifted,top,2)
        await self.frames_wait(60)
        rise=float(self.object_position(name)[2]-rod[2])
        if rise<.07:raise RuntimeError(f'{name} lift failed: {rise:.3f}m')
        self.held=name;hand=self.pose('endeffector')
        self.held_offset=hand[:3,:3].T@(self.object_position(name)-hand[:3,3])
        self.held_axis=hand[:3,:3].T@self.world_matrix('/World/'+name)[:3,2]
        self.log('pick_success',object=name,rise_m=rise,grasp='top-down on the lying rod')
        await self.cartesian(lifted-ahead*self.ROD_BACK,top,2)    # level rod, pulled back off the bench
        await self.turn_rod(True)

    async def lay_rod_down(self,desired,name='stirring_rod'):
        desired=np.asarray(desired,float)
        top=self.rod_rotation(0.);ahead=self.pose('panda_link0')[:3,0]
        grasp=desired-top@self.held_offset;grasp[2]+=.004
        low=grasp.copy();low[2]=self.ROD_LOW
        turn=low-ahead*self.ROD_BACK;turn[2]=self.ROD_HIGH
        # Upright in front of the bench, turn it level, carry it level over the rest, lower it.
        # Straight lines only: a joint-space move here could swing the hanging tip.
        await self.cartesian(turn,self.rod_rotation(1.),2.5)
        await self.turn_rod(False)
        await self.cartesian(low,top,2)
        await self.cartesian(grasp,top,2)
        await self.release_object();await self.frames_wait(90)
        up=grasp.copy();up[2]=self.ROD_LOW
        await self.cartesian(up,top,1.5)
        await self.cartesian(up-ahead*self.ROD_BACK,top,2)   # back off level before the hand turns for the carry
        await self.carry();await self.frames_wait(60)
        final=self.object_position(name);axis=self.world_matrix('/World/'+name)[:3,2]
        error=float(np.linalg.norm(final-desired));level=abs(float(axis[2]))
        if error>.03 or level>.2:raise RuntimeError(f'Rod not laid on its rest: {error:.3f} m, axis z {level:.2f}')
        self.log('place_success',object=name,position=final.tolist(),error_m=error,lying=True)
