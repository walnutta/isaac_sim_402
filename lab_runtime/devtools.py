"""Live status, inspection, capture and optional SSH/file command bridge."""
import asyncio
import ast
import builtins
import inspect
import json
from pathlib import Path
import traceback

def get_controller():
    controller=getattr(builtins,'_phase1_controller',None)
    if controller is None: raise RuntimeError('Start the collection runner first')
    return controller

def status():
    c=get_controller()
    result={'task_done':c.task.done() if c.task else None,
            'base':c.pose('base_link')[:3,3].tolist(),'ee':c.pose('endeffector')[:3,3].tolist(),
            'objects':{name:c.object_position(name).tolist() for name in ('beaker','graduated_cylinder')},
            'events':c.events[-8:]}
    path=Path('/workspace/phase1/run_report.json')
    full=getattr(builtins,'_lab_experiment_report',None)
    if full is not None: result['report']=full
    elif result['task_done'] and path.exists(): result['report']=json.loads(path.read_text())
    return result

def inspect_robot():
    from pxr import UsdPhysics
    c=get_controller()
    return {'articulation_roots':[str(p.GetPath()) for p in c.stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)],
            'joints':{name:{'path':str(p.GetPath()),'type':p.GetTypeName()} for name,p in c.by_name.items()},
            'arm_fk_error_m':float(__import__('numpy').linalg.norm(c.fk(c.q)[:3,3]-c.pose('endeffector')[:3,3]))}

async def capture():
    from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
    path=Path('/workspace/phase1/evidence/checkpoint.png'); path.parent.mkdir(exist_ok=True)
    import omni.kit.app
    before=path.stat().st_mtime_ns if path.exists() else None
    helper=capture_viewport_to_file(get_active_viewport(),str(path))
    await helper.wait_for_result()
    # Kit 6.2 can finish the PNG write after wait_for_result; hash only a complete, stable file.
    app=omni.kit.app.get_app();last=None;stable=0
    for _ in range(600):
        await app.next_update_async()
        if not path.exists() or path.stat().st_mtime_ns==before:continue
        size=path.stat().st_size
        stable=stable+1 if size==last and size>0 else 0;last=size
        if stable>=10:break
    else:raise RuntimeError('Viewport capture did not finish writing '+str(path))
    return {'image':str(path)}

def cancel():
    import omni.timeline
    task=getattr(builtins,'_phase1_run_task',None)
    if task and not task.done(): task.cancel()
    omni.timeline.get_timeline_interface().pause()
    return {'cancelled':True}


async def save_session():
    """Save portable composition, provenance and hashes; never serialize a coroutine."""
    import hashlib
    import platform
    import subprocess
    from datetime import datetime,timezone
    import omni.timeline,omni.physx,omni.kit.app
    from pxr import Usd,UsdUtils
    task=getattr(builtins,'_phase1_run_task',None)
    if task and not task.done():raise RuntimeError('Stop the active experiment before saving a consistent session')
    c=get_controller();root=Path('/workspace');folder=root/'phase1'
    omni.timeline.get_timeline_interface().pause()
    omni.physx.get_physx_interface().update_transformations(False,True,True)
    c.stage.GetRootLayer().Export(str(root/'pour_trial_checkpoint.usda'))
    layers=[layer.identifier for layer in c.stage.GetUsedLayers()]
    assets={}
    for name,stage in [('phase1_current_portable.usda',c.stage),
                       ('chemistry_lab_robot_portable.usda',Usd.Stage.Open(str(root/'chemistry_lab_robot.usda')))]:
        if not stage:raise RuntimeError('Missing stage for '+name)
        flattened=stage.Flatten();paths=set()
        def remember(path):
            paths.add(path)
            return path
        UsdUtils.ModifyAssetPaths(flattened,remember)
        external=sorted(p for p in paths if p and p!='OmniPBR.mdl')
        if external:raise RuntimeError('Portable snapshot still depends on external assets: '+str(external))
        if not flattened.Export(str(root/name)):raise RuntimeError('Export failed: '+name)
        assets[name]=sorted(paths)
    version=Path('/isaac-sim/VERSION')
    environment={'isaac_sim':version.read_text().strip() if version.exists() else 'unknown',
                 'python':platform.python_version(),'platform':platform.platform(),'openusd':list(Usd.GetVersion()),
                 'runtime_root':'/isaac-sim','workspace':'/workspace',
                 'bundled_shader_dependency':'OmniPBR.mdl (provided by Isaac Sim)',
                 'extensions':{name:omni.kit.app.get_app().get_extension_manager().get_enabled_extension_id(name)
                               for name in ('omni.physx','omni.usd','omni.kit.viewport.utility','omni.ui')}}
    try:
        environment['gpu']=subprocess.run(['nvidia-smi','--query-gpu=name,driver_version,memory.total','--format=csv,noheader'],capture_output=True,text=True,timeout=8).stdout.strip()
    except (OSError,subprocess.TimeoutExpired):environment['gpu']='Not available from container'
    state={'saved_utc':datetime.now(timezone.utc).isoformat(),'environment':environment,
           'installed_source_note':'Installed files include the 10 mm outlet correction; see report.success for this run.',
           'resume_limit':'Scene and numerical state are saved. Python tasks and PhysX solver/contact caches are not restored. Replay from the portable baseline.',
           'held':c.held,'station':getattr(c,'station',None),'joint_targets_rad':c.q.tolist(),
           'base_pose':c.pose('base_link').tolist(),'tool_pose':c.pose('endeffector').tolist(),
           'objects':{name:c.world_matrix('/World/'+name).tolist() for name in c.config['homes']},
           'held_offset':None if c.held_offset is None else c.held_offset.tolist(),
           'source_layers':layers,'portable_asset_paths':assets,
           'report':getattr(builtins,'_lab_experiment_report',None)}
    (folder/'session_state.json').write_text(json.dumps(state,indent=2))
    await capture()
    excluded={'request.json','response.json','result.json','bridge_ready.json','session_manifest.json'}
    candidates=[p for p in root.iterdir() if p.is_file() and p.suffix in ('.py','.usd','.usda','.md')]
    candidates.extend(p for p in folder.rglob('*') if p.is_file() and '__pycache__' not in p.parts and not p.name.startswith('.') and p.suffix not in ('.pyc','.tmp') and p.name not in excluded)
    manifest={p.relative_to(root).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(candidates)}
    (folder/'session_manifest.json').write_text(json.dumps({'saved_utc':state['saved_utc'],'sha256':manifest},indent=2))
    return {'saved_utc':state['saved_utc'],'files_hashed':len(manifest),'portable_assets':assets,'environment':environment}

async def _command_loop():
    root=Path('/workspace/phase1'); root.mkdir(exist_ok=True)
    namespace={'__name__':'__lab_remote__'}; seen=None
    (root/'bridge_ready.json').write_text(json.dumps({'ready':True}))
    while True:
        request_path=root/'request.json'
        if request_path.exists():
            try:
                request=json.loads(request_path.read_text())
                if request['id']!=seen:
                    seen=request['id']
                    try:
                        code=compile(request['code'],'<lab-command>','exec',flags=ast.PyCF_ALLOW_TOP_LEVEL_AWAIT)
                        value=eval(code,namespace)
                        if inspect.isawaitable(value): await value
                        response={'id':seen,'ok':True,'result':namespace.pop('result',None)}
                    except Exception:
                        response={'id':seen,'ok':False,'error':traceback.format_exc()}
                        print(response['error'])
                    tmp=root/'response.tmp'; tmp.write_text(json.dumps(response,indent=2)); tmp.replace(root/'response.json')
            except (json.JSONDecodeError,OSError,KeyError): pass
        await asyncio.sleep(.1)

VIDEO_ROOT=Path('/workspace/phase1/video')

def _caption():
    labels=getattr(builtins,'_lab_experiment_labels',None)
    try: return [l.text for l in labels] if labels else []
    except Exception: return []

async def _record(folder,every,stop):
    import omni.kit.app,omni.timeline
    from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
    app=omni.kit.app.get_app();timeline=omni.timeline.get_timeline_interface()
    frames=[];n=0;last_time=None
    def save(): (folder/'frames.json').write_text(json.dumps({'every_updates':every,'frames':frames}))
    try:
        while not stop['stop']:
            for _ in range(every): await app.next_update_async()
            now=timeline.get_current_time()
            if stop.get('only_playing',True) and (not timeline.is_playing() or now==last_time): continue
            last_time=now;name=f'{n:06}.jpg'
            # Await each capture: un-awaited requests queue up inside Kit and slowed the sim ~10x.
            try: await capture_viewport_to_file(get_active_viewport(),str(folder/name)).wait_for_result()
            except Exception as exc:
                frames.append({'frame':name,'error':str(exc)});continue
            frames.append({'frame':name,'sim_time_s':now,'caption':_caption()});n+=1
            if n%60==0: save()
    finally: save()

def start_recording(name=None,every=4):
    """Capture the active viewport to JPEG every `every` app updates while the sim plays."""
    import datetime
    old=getattr(builtins,'_lab_recorder',None)
    if old and not old['task'].done(): raise RuntimeError('Already recording to '+old['folder'])
    name=name or datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    folder=VIDEO_ROOT/name; folder.mkdir(parents=True,exist_ok=True)
    stop={'stop':False}
    builtins._lab_recorder={'folder':str(folder),'stop':stop,'task':asyncio.ensure_future(_record(folder,int(every),stop))}
    return {'recording':str(folder),'every_updates':int(every)}

async def stop_recording():
    rec=getattr(builtins,'_lab_recorder',None)
    if not rec: return {'recording':None}
    rec['stop']['stop']=True
    try: await asyncio.wait_for(rec['task'],30)
    except asyncio.TimeoutError: rec['task'].cancel()
    folder=Path(rec['folder'])
    return {'folder':str(folder),'frames':len(list(folder.glob('*.jpg')))}

# Fixed views given to the MLLM planner: (eye, target) in world metres.
PLANNER_VIEWS={
    '1_overview_top':((0.,-.5,13.),(0.,0.,0.)),
    '2_overview_corner':((5.4,-6.,3.1),(-1.,.5,.6)),
    '3_workbench':((-3.5,-1.9,2.),(-3.5,-4.4,.9)),
    '4_glassware_cabinet':((-3.1,-2.,1.7),(-5.05,-2.,1.1)),
    '5_chemical_shelf':((-2.9,3.7,1.8),(-4.7,3.7,1.1)),
    '6_balance_station':((3.5,1.6,1.9),(3.5,3.7,.95)),
    '7_sink_and_waste_bin':((2.3,-.6,2.3),(4.,-3.,.6)),
}

# Three-table NaCl scene (tables A, B, C and the sink), for the sequence planner.
SEQUENCE_VIEWS={
    '1_overview_top':((-2.1,-2.75,7.5),(-2.1,-2.75,0.)),
    '2_table_a_front':((-3.5,-5.55,1.9),(-3.5,-4.0,.95)),
    '3_table_b':((-2.8,.05,1.9),(-2.8,-1.3,.95)),
    '4_table_c_and_sink':((-.5,-5.65,2.1),(-.5,-3.95,.9)),
}

async def _stable_file(path,before):
    import omni.kit.app
    app=omni.kit.app.get_app();last=None;stable=0
    for _ in range(600):
        await app.next_update_async()
        if not path.exists() or path.stat().st_mtime_ns==before:continue
        size=path.stat().st_size
        stable=stable+1 if size==last and size>0 else 0;last=size
        if stable>=10:return
    raise RuntimeError('Viewport capture did not finish writing '+str(path))

async def capture_planner_views(views=None,folder_name='planner_views'):
    """Render fixed planner views of the current stage to /workspace/phase1/<folder_name>/."""
    import omni.kit.app,omni.usd
    from pxr import Gf,UsdGeom
    from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
    task=getattr(builtins,'_phase1_run_task',None)
    if task and not task.done(): raise RuntimeError('Stop the running experiment before capturing planner views')
    stage=omni.usd.get_context().get_stage();viewport=get_active_viewport()
    camera=UsdGeom.Camera.Define(stage,'/World/PlannerCamera')
    camera.GetFocalLengthAttr().Set(18);camera.CreateClippingRangeAttr(Gf.Vec2f(.01,100))
    xform=UsdGeom.Xformable(camera).MakeMatrixXform()
    previous=viewport.camera_path;viewport.camera_path='/World/PlannerCamera'
    folder=Path('/workspace/phase1/'+folder_name);folder.mkdir(exist_ok=True);saved=[]
    try:
        for name,(eye,target) in (views or PLANNER_VIEWS).items():
            up=(0,1,0) if name.endswith('top') else (0,0,1)
            xform.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye),Gf.Vec3d(*target),Gf.Vec3d(*up)).GetInverse())
            for _ in range(30): await omni.kit.app.get_app().next_update_async()
            path=folder/f'{name}.png';before=path.stat().st_mtime_ns if path.exists() else None
            await capture_viewport_to_file(viewport,str(path)).wait_for_result()
            await _stable_file(path,before);saved.append(str(path))
    finally: viewport.camera_path=previous
    return {'views':saved}

def start_bridge():
    task=getattr(builtins,'_lab_bridge_task',None)
    if task and not task.done(): return
    builtins._lab_bridge_task=asyncio.ensure_future(_command_loop())
    print('Lab development command runner active; local files only, no external port.')


async def reset_object(name,position):
    """Supervised recovery only: reset the actual actor and zero both velocities."""
    import numpy as np
    import omni.timeline,omni.kit.app
    from isaacsim.core.prims import SingleRigidPrim
    task=getattr(builtins,'_phase1_run_task',None)
    if task and not task.done(): raise RuntimeError('Stop the experiment before a supervised object reset')
    c=get_controller()
    if c.held is not None: raise RuntimeError('Resolve the held object before resetting another object')
    target=np.asarray(position,dtype=float)
    if name not in c.config['homes'] or target.shape!=(3,) or not np.all(np.isfinite(target)):
        raise ValueError('Invalid laboratory object reset')
    if not (-5.8<target[0]<5.8 and -6.3<target[1]<6.3 and .05<=target[2]<=3):
        raise ValueError('Reset target outside lab')
    timeline=omni.timeline.get_timeline_interface()
    try:
        timeline.play();await omni.kit.app.get_app().next_update_async()
        await c.gripper(.04);await c.carry()
        c.release_constraint()
        body=SingleRigidPrim('/World/'+name,name=name+'_recovery',reset_xform_properties=True)
        body.initialize()
        body.set_world_pose(position=target,orientation=np.array([1.,0,0,0]))
        body.set_linear_velocity(np.zeros(3));body.set_angular_velocity(np.zeros(3))
        report=getattr(builtins,'_lab_experiment_report',{})
        report['supervised_resets']=report.get('supervised_resets',0)+1
        await c.frames_wait(120)
        actual=c.object_position(name);speed=float(np.linalg.norm(body.get_linear_velocity()))
        stable=bool(np.linalg.norm(actual-target)<=.02 and speed<=.05)
        c.log('supervised_recovery_reset',object=name,method='native actor pose and zero velocities',position=actual.tolist(),speed_m_s=speed,stable=stable,not_an_experiment_action=True)
        if not stable: raise RuntimeError('Recovered object failed settling check')
        return {'object':name,'stable':True,'position':actual.tolist()}
    finally: timeline.pause()
