"""Run and report the two physically implemented collection cycles."""
import asyncio
import builtins
import json
from pathlib import Path
import traceback
import omni.kit.app
import omni.timeline

async def run_collection(plan_path=None):
    folder=Path('/workspace/phase1')
    report={'success':False,'completed_collection_steps':0,'objects':{},
            'model':'planar-drive mobile manipulator with hollow procedural glassware',
            'attachment_grasps':False}
    try:
        from .skills import SkillExecutor,validate_physical_plan
        plan=json.loads(Path(plan_path or folder/'collection_plan.json').read_text())
        actions=validate_physical_plan(plan)
        from .scene import prepare_collection_scene
        from .robot import Phase1Controller
        await prepare_collection_scene()
        controller=Phase1Controller()
        builtins._phase1_controller=controller
        controller.task=asyncio.current_task()
        controller.log('run_started',scope='two glassware collection cycles')
        timeline=omni.timeline.get_timeline_interface()
        timeline.set_end_time(3600)
        timeline.set_looping(False)
        timeline.play()
        await omni.kit.app.get_app().next_update_async()
        await controller.frames_wait(60)
        await controller.carry()
        executor=SkillExecutor(controller)
        milestones=set()
        for action in actions:
            await executor.execute(action)
            controller.log('action_success',action_id=action['id'],skill=action['skill'])
            if action['skill'] in ('pick','place') or (action['skill']=='navigate' and action['target']=='glassware_cabinet'):
                milestones.add((action['object'],action['skill']))
            report['completed_collection_steps']=len(milestones)
            if action['skill']=='place': report['objects'][action['object']]=controller.object_position(action['object']).tolist()
        report['success']=True
        controller.log('phase1_complete',completed_collection_steps=6)
        if controller.capture_tasks:
            await asyncio.gather(*controller.capture_tasks,return_exceptions=True)
        controller.stage.GetRootLayer().Export('/workspace/phase1_completed.usda')
    except asyncio.CancelledError:
        report['error']='Cancelled by operator'
        raise
    except Exception:
        report['error']=traceback.format_exc()
        if 'controller' in locals(): controller.log('failed',error=report['error'])
        print(report['error'])
    finally:
        omni.timeline.get_timeline_interface().pause()
        (folder/'run_report.json').write_text(json.dumps(report,indent=2))
        print('PHASE 1 RESULT',json.dumps(report,indent=2))

def start_collection(plan_path=None):
    old=getattr(builtins,'_phase1_run_task',None)
    if old and not old.done():
        print('Phase 1 already running. Do not start another copy.')
    else:
        builtins._phase1_run_task=asyncio.ensure_future(run_collection(plan_path))
        print('Phase 1 started. Robot will collect beaker, then cylinder. Do not press Stop during the run.')


def experiment_panel(total):
    import omni.ui as ui
    old=getattr(builtins,'_lab_experiment_window',None)
    if old: old.visible=False
    window=ui.Window('Chemistry experiment',width=470,height=180)
    builtins._lab_experiment_window=window
    with window.frame:
        with ui.VStack(spacing=5):
            title=ui.Label(f'Preparing full workflow: {total} actions',word_wrap=True)
            detail=ui.Label('Physical object handling; analytical chemistry model',word_wrap=True)
            quantity=ui.Label('Target: 0.5844 g NaCl / 100 mL final solution',word_wrap=True)
            ui.Button('Pause experiment',clicked_fn=lambda: getattr(builtins,'_phase1_run_task').cancel())
    builtins._lab_experiment_labels=(title,detail,quantity)  # read by the video recorder for captions
    return title,detail,quantity


def update_chemical_visuals(stage,state):
    """Draw content from bookkeeping; these meshes have no fluid physics."""
    import math
    from pxr import Gf, Sdf, UsdGeom
    from .glassware import material,bind,content_geometry
    for name in ('beaker','graduated_cylinder'):
        volume=state['volume_ml'][name]
        radius,bottom,height=content_geometry(name,volume)
        liquid=UsdGeom.Cylinder.Define(stage,'/World/'+name+'/AnalyticalLiquid')
        liquid.CreateRadiusAttr(radius); liquid.CreateHeightAttr(max(height,.0001))
        xf=UsdGeom.Xformable(liquid)
        attr=liquid.GetPrim().GetAttribute('xformOp:translate')
        op=UsdGeom.XformOp(attr) if attr else xf.AddTranslateOp()
        op.Set(Gf.Vec3d(0,0,bottom+height/2))
        liquid.CreateVisibilityAttr().Set('inherited' if volume>0 else 'invisible')
        mat=material(stage,'/World/AnalyticalWaterMaterial',(.1,.4,.8),.65)
        bind(liquid.GetPrim(),mat)
        liquid.GetPrim().CreateAttribute('lab:model',Sdf.ValueTypeNames.String).Set('analytical visual; no fluid solver')
    salt=UsdGeom.Cube.Define(stage,'/World/weigh_boat/AnalyticalSalt')
    salt.CreateSizeAttr(.0065)
    if not salt.GetPrim().GetAttribute('xformOp:translate'): salt.AddTranslateOp().Set(Gf.Vec3d(0,0,-.006))
    salt.CreateVisibilityAttr().Set('inherited' if state['salt_g']['weigh_boat']>0 else 'invisible')
    balance=stage.GetPrimAtPath('/World/balance')
    balance.CreateAttribute('lab:analytical_mass_g',Sdf.ValueTypeNames.Double).Set(state['salt_g']['weigh_boat'])


async def run_experiment(plan_path=None,resume=False):
    from .skills import simulate_protocol
    from .scene import prepare_experiment_scene
    from .robot import ExperimentController
    folder=Path('/workspace/phase1')
    plan=json.loads(Path(plan_path or folder/'experiment_plan.json').read_text())
    layout=json.loads((folder/'layout.json').read_text())
    preflight=simulate_protocol(layout,plan)
    if not preflight['success']: raise ValueError(f'Full protocol rejected before motion: {preflight}')
    actions=plan['actions']
    report={'success':False,'completed_actions':0,'total_actions':len(actions),
            'mode':'physical manipulation with analytical chemistry',
            'plan_source':'hand-authored baseline','mllm_connected':False,
            'fluid_granular_physics_validated':False,'analytical_skills':[],
            'physical_spill_validated':False,'pour_geometry_checks':[],
            'assisted_grasp_objects':['stirring_rod','weigh_boat','nacl_bottle','water_bottle'],
            'limitations':['chemical quantities, dissolution and cleaning use bookkeeping; vessel tilts and rod motions do not validate liquid/granular physics or a balance sensor',
                          'bottle cap opening is assumed; no autonomous perception or MLLM generation yet']}
    if resume:
        previous=getattr(builtins,'_lab_experiment_report',None)
        if previous is None: raise ValueError('No full experiment to resume')
        report=previous.copy()
        report.pop('error',None)
        report['recovered_runs']=report.get('recovered_runs',0)+1
    start_index=report['completed_actions']
    labels=experiment_panel(len(actions))
    builtins._lab_experiment_report=report
    try:
        if resume:
            if report.get('historical_transfers_geometry_unverified'):
                raise RuntimeError('Historical transfers lack geometry evidence; start a fresh validated trial instead of resuming this run')
            c=builtins._phase1_controller
            expected=simulate_protocol(layout,{'actions':actions[:start_index]},require_complete=False)
            if c.held!=expected['held']: raise RuntimeError('Partial action changed hand state; inspect before resuming')
            c.__class__=ExperimentController
            c.configure_base_drives()
        else:
            await prepare_experiment_scene()
            c=ExperimentController()
        c.task=asyncio.current_task()
        builtins._phase1_controller=c
        c.log('full_experiment_started',actions=len(actions),chemistry='analytical')
        timeline=omni.timeline.get_timeline_interface()
        timeline.set_end_time(7200); timeline.set_looping(False); timeline.play()
        await omni.kit.app.get_app().next_update_async()
        await c.frames_wait(60); await c.carry()
        for i in range(start_index,len(actions)):
            action=actions[i]
            predicted=simulate_protocol(layout,{'actions':actions[:i+1]},require_complete=False)
            if not predicted['success']: raise ValueError(predicted['error'])
            skill=action['skill']; obj=action.get('object')
            labels[0].text=f"Action {i+1}/{len(actions)}: {skill} {obj or action.get('target','')}"
            labels[1].text='Collect materials' if i<20 else ('Prepare solution (modeled quantities)' if i<40 else 'Cleanup and return')
            c.log('action_started',action_id=action['id'],skill=skill,object=obj)
            if skill=='navigate':
                target=action['target']; point=None
                following=actions[i+1] if i+1<len(actions) else {}
                if following.get('skill')=='pick': point=c.object_position(following['object'])
                elif c.held:
                    name=c.held
                    if following.get('skill')=='place':
                        slot=following['slot']
                        point=c.config['slots'].get(slot,c.config['workbench'].get(name))
                    elif following.get('skill')=='return': point=c.config['homes'][name]
                await c.go_station(target,point)
            elif skill=='pick':
                await c.go_station(c.station,c.object_position(obj))
                await c.pick(obj)
            elif skill=='place':
                desired=c.config['slots'].get(action['slot'],c.config['workbench'].get(obj))
                await c.go_station(action['target'],desired)
                await c.put(obj,desired)
            elif skill=='return':
                desired=c.config['homes'][obj]
                await c.go_station(predicted['object_locations'][obj],desired)
                await c.put(obj,desired)
            elif skill=='dispose': await c.dispose_boat()
            else:
                report['analytical_skills'].append({'action_id':action['id'],'skill':skill})
                if c.held and skill in ('rinse','clean','discard_solution'): await c.sink_macro(skill)
                elif c.held: await c.frames_wait(120)
                else:
                    destination=action.get('destination') or action.get('container') or action.get('tool') or obj
                    if destination=='balance': destination='weigh_boat'
                    if skill not in ('weigh','measure','transfer','pour','adjust_volume','stir'):
                        await c.go_station(c.station,c.object_position(destination))
                    evidence=await c.chemistry_gesture(action)
                    if skill in ('weigh','measure','transfer','pour','adjust_volume'):
                        if not isinstance(evidence,dict) or not evidence.get('geometry_passed'):
                            raise RuntimeError('No accepted pour geometry: modeled contents will not be updated')
                        report.setdefault('pour_geometry_checks',[]).append({'action_id':action['id'],**evidence})
                update_chemical_visuals(c.stage,predicted)
            report['completed_actions']=i+1
            report['state']=predicted
            if predicted.get('measurement'):
                report['solution_measurement']=predicted['measurement']
                m=predicted['measurement']; labels[2].text=f"Recorded: {m['salt_mass_g']:.4f} g / {m['final_solution_volume_ml']:.1f} mL = {m['molarity_mol_l']:.3f} M (model)"
                from pxr import Sdf
                world=c.stage.GetPrimAtPath('/World')
                for key in ('salt_mass_g','final_solution_volume_ml','molarity_mol_l'):
                    world.CreateAttribute('lab:recorded_'+key,Sdf.ValueTypeNames.Double).Set(m[key])
            elif skill not in ('navigate','pick','place','return','dispose'):
                labels[2].text=f"Modeled: boat {predicted['salt_g']['weigh_boat']:.4f} g; beaker {predicted['salt_g']['beaker']:.4f} g / {predicted['volume_ml']['beaker']:.1f} mL"
            c.log('action_success',action_id=action['id'],skill=skill,implementation='rigid-body manipulation' if skill in ('navigate','pick','place','return','dispose') else 'analytical model')
            (folder/'experiment_report.json').write_text(json.dumps(report,indent=2))
            if skill in ('place','return','dispose'):
                c.stage.GetRootLayer().Export('/workspace/experiment_checkpoint.usda')
            if skill=='record_result':
                await c.capture_event('solution_recorded',i+1)
                c.stage.GetRootLayer().Export('/workspace/experiment_solution.usda')
        expected_pours={a['id'] for a in actions if a['skill'] in ('weigh','measure','transfer','pour','adjust_volume')}
        checked_pours={e['action_id'] for e in report.get('pour_geometry_checks',[]) if e.get('geometry_passed')}
        if expected_pours!=checked_pours:
            raise RuntimeError('Missing accepted geometry evidence for one or more transfers')
        report['success']=True
        c.log('full_experiment_complete',completed_actions=len(actions))
        c.stage.GetRootLayer().Export('/workspace/experiment_completed.usda')
        labels[0].text=f'Complete: {len(actions)}/{len(actions)} actions'
        labels[1].text='Workflow prototype finished; chemistry is analytical'
    except asyncio.CancelledError:
        report['error']='Paused by operator'; labels[0].text='Paused by operator'
        raise
    except Exception:
        report['error']=traceback.format_exc()
        labels[0].text=f"Stopped after {report['completed_actions']}/{len(actions)} actions"
        labels[1].text=report['error'].splitlines()[-1]
        if 'c' in locals(): c.log('failed',error=report['error'])
    finally:
        omni.timeline.get_timeline_interface().pause()
        report['uninterrupted_workflow_success']=bool(report['success'] and not report.get('recovered_runs') and not report.get('supervised_resets'))
        report['unassisted_physics_success']=False
        (folder/'experiment_report.json').write_text(json.dumps(report,indent=2))
        if 'c' in locals():
            from datetime import datetime,timezone
            stamp=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
            (folder/'history'/f'{c.run_id}_report_{stamp}.json').write_text(json.dumps(report,indent=2))
        if 'c' in locals(): c.stage.GetRootLayer().Export('/workspace/experiment_checkpoint.usda')
        print('FULL EXPERIMENT RESULT',json.dumps(report,indent=2))


def start_experiment(plan_path=None,resume=False):
    old=getattr(builtins,'_phase1_run_task',None)
    if old and not old.done():
        print('An experiment is already running.')
        return
    builtins._phase1_run_task=asyncio.ensure_future(run_experiment(plan_path,resume=resume))
    print('Full experiment starting; watch the Chemistry experiment panel.')


async def run_particle_pour_trial(with_salt=False):
    """Repeatable setup -> contained PBD fluid -> one pour -> capture/spill accounting.

    with_salt: solution trial. Solid NaCl grains start in the weigh boat; the robot tips
    them into the beaker, pours the water onto them, then a scripted dissolution model
    (not chemistry) dissolves grains that sit under the simulated water surface.
    """
    import numpy as np
    from pxr import Gf,UsdGeom
    from .scene import prepare_experiment_scene
    from .robot import ExperimentController
    from .liquid import ParticleLiquid,DissolutionModel,submerged_grains,solution_concentration
    folder=Path('/workspace/phase1')
    settings=json.loads((folder/'config.json').read_text())
    config=settings.get('pour_trial',{})
    salt=settings.get('solution_trial',{}) if with_salt else {}
    report_name='solution_trial_report.json' if with_salt else 'pour_trial_report.json'
    title='Solution test' if with_salt else 'Particle pour test'
    report={'success':False,'mode':('salt grain transfer + GPU PBD water pour + modeled dissolution' if with_salt
                                    else 'isolated GPU PBD particle pour'),
            'completed_actions':0,'total_actions':5 if with_salt else 1,
            'full_experiment_complete':False,'mllm_connected':False,'fluid_model_calibrated':False,
            'assisted_grasp_objects':['weigh_boat','graduated_cylinder'] if with_salt else ['graduated_cylinder'],
            'initial_liquid_is_test_fixture':True}
    if with_salt:report.update(initial_salt_is_preweighed_fixture=True,dissolution_is_modeled=True,
                               water_measured_to_final_volume_in_cylinder=True,separate_adjust_to_mark_simulated=False)
    labels=experiment_panel(1)
    labels[0].text=title+': preparing fixed scene'
    labels[1].text=('PBD water + solid salt grains; assisted grasps; dissolution is a scripted model' if with_salt
                    else 'PBD particles; assisted cylinder grasp; no chemistry/MLLM in this test')
    builtins._lab_experiment_report=report
    try:
        stage=await prepare_experiment_scene()
        physical=json.loads((folder/'config.json').read_text())['full_experiment']
        if with_salt and salt.get('dump',True):
            from .scene import add_waste_tub
            add_waste_tub(stage)
        for name in ('beaker','graduated_cylinder')+(('weigh_boat','stirring_rod') if with_salt else ()):
            prim=stage.GetPrimAtPath('/World/'+name)
            op=UsdGeom.XformOp(prim.GetAttribute('xformOp:translate'))
            # The rod stands clear of the boat->beaker and cylinder->beaker paths; at its shared
            # workbench slot (x=-4.35) the arm knocked it off the bench while carrying the boat.
            spot=salt.get('rod_position') if with_salt and name=='stirring_rod' else None
            op.Set(Gf.Vec3d(*(spot or physical['workbench'][name])))
        source=stage.GetPrimAtPath('/World/graduated_cylinder')
        source_pose=np.array(UsdGeom.XformCache().GetLocalToWorldTransform(source)).T
        water_ml=salt.get('water_ml',config.get('volume_ml',80)) if with_salt else config.get('volume_ml',80)
        liquid=ParticleLiquid(stage,source_pose,water_ml,config.get('spacing_m',.002),config.get('physics_hz',480))
        c=ExperimentController();c.task=asyncio.current_task()
        builtins._phase1_controller=c;builtins._lab_liquid=liquid
        c.log('particle_pour_trial_started',particles=liquid.count,represented_ml=liquid.count*liquid.unit_ml)
        report.update(initial_volume_ml=liquid.count*liquid.unit_ml,particle_count=liquid.count,
                      particle_volume_ml=liquid.unit_ml,settings=config,run_id=c.run_id)
        if with_salt:
            boat=stage.GetPrimAtPath('/World/weigh_boat')
            boat_pose=np.array(UsdGeom.XformCache().GetLocalToWorldTransform(boat)).T
            liquid.add_grains(boat_pose,salt.get('mass_g',.5844),friction=salt.get('grain_friction',.35),damping=salt.get('grain_damping',.05))
            c.log('salt_grains_created',grains=liquid.grain_count,represented_g=liquid.grain_count*liquid.grain_g)
            report.update(salt_settings=salt,salt_target_g=salt.get('mass_g',.5844),salt_grain_count=liquid.grain_count,
                          salt_grain_g=liquid.grain_g,salt_grain_size_m=liquid.spacing)
        phase={'text':'Settling liquid in source'}
        def progress():
            if phase.get('dump'):
                d=liquid.measure_dump(c);report['dump_measurement']=d;v=d['volume_ml']
                labels[0].text=title+': '+phase['text']
                labels[2].text='Tub {:.2f} mL | beaker {:.2f} | spilled {:.2f} | in flight {:.2f}'.format(v['in_tub'],v['in_beaker'],v['spilled'],v['in_flight'])
                (folder/report_name).write_text(json.dumps(report,indent=2))
                if d['counts']['spilled']>liquid.count*salt.get('max_dump_spill_fraction',.005):
                    raise RuntimeError('Spill while emptying into the waste tub; stopped before further motion')
                return
            measurement=liquid.measure(c)
            report['particle_measurement']=measurement
            labels[0].text=title+': '+phase['text']
            v=measurement['volume_ml']
            labels[2].text='Captured {:.2f} mL | retained {:.2f} | spilled {:.2f} | in flight {:.2f} | lost {:.2f}'.format(v['captured'],v['retained'],v['spilled'],v['in_flight'],v['lost'])
            if with_salt and phase.get('show_salt',True):
                g=liquid.measure_grains(c);report['salt_measurement']=g;m=g['mass_g']
                labels[1].text='Salt: beaker {:.3f} g | boat {:.3f} | spilled {:.3f} | in flight {:.3f}'.format(m['captured'],m['in_boat'],m['spilled'],m['in_flight'])
            (folder/report_name).write_text(json.dumps(report,indent=2))
            if not phase.get('beaker_free') and c.world_matrix('/World/beaker')[2,2]<.99:
                raise RuntimeError('Beaker is no longer upright; stopped before further motion')
            if measurement['counts']['spilled']>liquid.count*config.get('max_spill_fraction',.005):
                raise RuntimeError('Particle spill threshold exceeded; stopped before further motion')
        c.progress_callback=progress
        if with_salt:
            # Every object the hand grasps later is filtered against it before play; changing
            # filters mid-run rebuilds PhysX shapes and can eject particles from the vessels.
            for name in ('weigh_boat','stirring_rod','beaker','graduated_cylinder'):
                c.prefilter_grasp_contacts(name)
            # Probe: a 15 g boat fixed to the driven hand went numerically unstable at lift-off
            # (13,700 deg/s spin with no motion), flinging grains. Stabilise the held body.
            from pxr import UsdPhysics,PhysxSchema
            prim=stage.GetPrimAtPath('/World/weigh_boat')
            UsdPhysics.MassAPI.Apply(prim).CreateMassAttr().Set(float(salt.get('boat_mass_kg',.15)))
            body=PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
            body.CreateSolverPositionIterationCountAttr().Set(int(salt.get('boat_solver_iterations',32)))
            body.CreateSolverVelocityIterationCountAttr().Set(4)
            body.CreateMaxDepenetrationVelocityAttr().Set(float(salt.get('boat_max_depenetration_m_s',.1)))
            report['boat_stabilisation']={'mass_kg':salt.get('boat_mass_kg',.15),'solver_position_iterations':salt.get('boat_solver_iterations',32),
                                          'max_depenetration_m_s':salt.get('boat_max_depenetration_m_s',.1)}
        timeline=omni.timeline.get_timeline_interface()
        timeline.set_end_time(3600);timeline.set_looping(False);timeline.play()
        await omni.kit.app.get_app().next_update_async()
        report['startup_samples']=[]
        for _ in range(20):
            await c.frames_wait(1)
            sample=liquid.measure(c)
            points=liquid.positions()
            sample['position_min']=points.min(axis=0).tolist()
            sample['position_max']=points.max(axis=0).tolist()
            report['startup_samples'].append(sample)
        await c.frames_wait(240)
        initial=liquid.measure(c)
        report['initial_containment']=initial
        displacement=float(np.max(np.linalg.norm(liquid.positions()-liquid.initial,axis=1)))
        report['observed_initial_particle_motion_m']=displacement
        if displacement<1e-6:raise RuntimeError('Particle readback did not show simulated motion')
        if initial['counts']['retained']<liquid.count*.995 or initial['counts']['lost']:
            raise RuntimeError('Upright source containment failed; robot pour was not started')
        if with_salt:
            grains=liquid.measure_grains(c);report['initial_salt']=grains
            if grains['counts']['in_boat']!=liquid.grain_count:
                raise RuntimeError('Salt grains did not settle inside the weigh boat; transfer was not started')
        stage.GetRootLayer().Export('/workspace/pour_trial_start.usda')
        await c.capture_event('particle_source_settled',len(c.events))
        if with_salt:
            phase['text']='Tipping salt from weigh boat into beaker'
            report['salt_geometry']=await c.particle_pour(liquid,salt.get('tilt_deg',-120),salt.get('outlet_height_m',.03),True,
                salt.get('outlet_bias_m',0.),step_seconds=salt.get('step_seconds',.3),slow_from_deg=salt.get('slow_from_deg'),
                slow_step_seconds=salt.get('slow_step_seconds'),settle_frames=salt.get('settle_frames',0),
                source='weigh_boat',event='salt_transfer',outlet_tolerance_m=salt.get('outlet_tolerance_m',.004),
                strict_alignment=salt.get('strict_alignment',False),
                stop_when=lambda:liquid.measure_grains(c)['counts']['in_boat']==0,stop_after_deg=salt.get('stop_after_deg',90))
            await c.frames_wait(120)
            grains=liquid.measure_grains(c);report['salt_after_transfer']=grains
            report['beaker_upright_after_salt']=bool(c.world_matrix('/World/beaker')[2,2]>=.99)
            if not report['beaker_upright_after_salt']:raise RuntimeError('Beaker knocked over during salt transfer')
            fraction=grains['counts']['captured']/liquid.grain_count
            report['salt_capture_fraction']=fraction
            if fraction<salt.get('min_capture_fraction',.97) or grains['counts']['lost']:
                raise RuntimeError(f'Salt transfer put only {fraction:.1%} of grains in the beaker; water pour not started')
            report['completed_actions']=1
            c.log('salt_transfer_success',captured_g=grains['mass_g']['captured'],fraction=fraction)
        phase['text']='Grasping, aligning outlet and pouring'
        report['geometry']=await c.particle_pour(liquid,config.get('tilt_deg',-120),config.get('outlet_height_m',.03),
            True if with_salt else config.get('return_source',False),config.get('outlet_bias_m',.01),
            step_seconds=config.get('step_seconds',.3),slow_from_deg=config.get('slow_from_deg'),
            slow_step_seconds=config.get('slow_step_seconds'),settle_frames=config.get('settle_frames',0))
        phase['text']='Checking settled capture and spill'
        await c.frames_wait(240)
        final=liquid.measure(c);report['particle_measurement']=final
        samples=liquid.history[-5:]
        required=config.get('capture_fraction',.99)
        captured=min(s['counts']['captured'] for s in samples)/liquid.count
        spilled=final['counts']['spilled']/liquid.count
        retained=final['counts']['retained']/liquid.count
        accounted=final['accounted_particles']==liquid.count
        success=(captured>=required and spilled<=config.get('max_spill_fraction',.005)
                 and retained<=config.get('max_retained_fraction',.005)
                 and final['counts']['lost']==0 and final['counts']['ambiguous']==0
                 and final['counts']['in_flight']<=liquid.count*.005 and accounted)
        report.update(success=bool(success),completed_actions=report['completed_actions']+(1 if success else 0),
                      stable_capture_fraction=captured,particle_accounting_complete=accounted,
                      simulated_capture_measured=True,simulated_spill_measured=True)
        if not success:report['error']='Particle capture/spill acceptance criteria not met'
        if with_salt and success:
            report['water_pour_passed']=True;report['success']=False
            phase['text']='Stirring and dissolving salt (modeled rate)'
            model=DissolutionModel(liquid.grain_count,liquid.grain_g,salt.get('dissolve_time_constant_s',20.))
            timeline=omni.timeline.get_timeline_interface();start=timeline.get_current_time()
            samples=[];agitation=float(salt.get('stir_agitation',4.))
            async def dissolve(stop):
                # Samples the simulated grain/water positions; stirring raises the assumed rate.
                last=timeline.get_current_time()
                while True:
                    await omni.kit.app.get_app().next_update_async()
                    now=timeline.get_current_time()
                    if now-last<.25:continue
                    flags,surface=submerged_grains(liquid.grain_positions().tolist(),liquid.positions().tolist(),
                                                   c.world_matrix('/World/beaker').tolist())
                    stirring=bool(getattr(c,'stirring',False))
                    model.step(flags,max(0.,now-last),agitation if stirring else 1.);last=now
                    liquid.show_dissolution(model.fractions(),salt.get('shrink_grains',False))
                    samples.append({'t_s':now-start,'submerged_grains':sum(flags),'surface_local_z_m':surface,
                                    'stirring':stirring,'dissolved_g':model.dissolved_g()})
                    labels[1].text='Dissolved {:.3f} of {:.3f} g | {} of {} grains under water{}'.format(
                        model.dissolved_g(),liquid.grain_count*liquid.grain_g,sum(flags),liquid.grain_count,' | stirring' if stirring else '')
                    if (model.complete() and stop['done']) or now-start>=salt.get('max_dissolve_s',180.):break
            phase['show_salt']=False;stop={'done':not salt.get('stir',True)}
            tracker=asyncio.ensure_future(dissolve(stop))
            try:
                if salt.get('stir',True):
                    if salt.get('stir_until_dissolved',True):
                        # Locate the beaker opening with the overhead camera, then lap clockwise
                        # near the wall (rod edge 5 mm from the glass) until the salt is dissolved.
                        from .perception import detect_vessel_center
                        phase['text']='Locating the beaker with the overhead camera'
                        seen=await detect_vessel_center(stage,'beaker')
                        report['beaker_detection']=seen
                        c.log('beaker_detected',center_m=seen['center_m'],xy_error_mm=seen['xy_error_mm'])
                        if seen['xy_error_mm']>5:raise RuntimeError(f"Camera beaker centre off by {seen['xy_error_mm']:.1f} mm")
                        phase['text']='Stirring clockwise until dissolved'
                        await c.stir_macro(until=model.complete,max_seconds=salt.get('max_dissolve_s',180.),
                                           wall_clearance_m=salt.get('stir_wall_clearance_m',.005),
                                           lap_seconds=salt.get('stir_lap_seconds',3.),
                                           rim_center=seen['center_m'],clockwise=salt.get('stir_clockwise',True))
                    else:
                        await c.stir_macro(cycles=int(salt.get('stir_cycles',3)))
                    report['stirred']=True;report['stir']=getattr(c,'stir_result',None)
                stop['done']=True
                await tracker
            finally:
                if not tracker.done():tracker.cancel()
            grains=liquid.measure_grains(c);water=liquid.measure(c)
            water_ml=water['volume_ml']['captured'];dissolved=model.dissolved_g()
            report['solution']={
                'salt_target_g':report['salt_target_g'],'salt_in_beaker_g':grains['mass_g']['captured'],
                'salt_spilled_g':grains['mass_g']['spilled'],'dissolved_g':dissolved,'all_dissolved':model.complete(),
                'water_captured_ml':water_ml,'concentration_mol_l':solution_concentration(dissolved,water_ml),
                'concentration_if_made_up_to_100_ml_mol_l':solution_concentration(dissolved,100.),
                'target_mol_l':.1,'target_volume_ml':100.,
                'dissolution_model':{'rule':'submerged grain dissolves linearly','time_constant_s':model.tau,
                                     'stirring_rate_multiplier':agitation,'physical':False},
                'notes':['Dissolution rate is an assumed parameter, not simulated chemistry.',
                         'The full water volume is measured in the cylinder and poured once; the plan\'s separate '
                         'adjust-to-mark step (a037) is not simulated.',
                         'Concentration uses the simulated captured water count; salt crystal volume is ignored.',
                         'Grains are 2 mm, coarser than real NaCl, and do not collide with the water.'],
                'samples':samples}
            concentration=report['solution']['concentration_mol_l']
            report['solution']['concentration_error_fraction']=None if concentration is None else abs(concentration-.1)/.1
            salt_ok=(grains['counts']['captured']/liquid.grain_count>=salt.get('min_capture_fraction',.97)
                     and model.complete() and concentration is not None
                     and abs(concentration-.1)/.1<=salt.get('max_concentration_error',.02))
            report.update(completed_actions=3 if salt_ok else 2)
            c.log('solution_result',**{k:v for k,v in report['solution'].items() if k!='samples'})
            if not salt_ok:raise RuntimeError('Solution check failed: salt undissolved, lost, or concentration outside tolerance')
            if model.complete():liquid.retire_grains()
            stage.GetRootLayer().Export('/workspace/experiment_solution.usda')
            if salt.get('dump',True):
                phase.update(text='Emptying the solution into the waste tub',dump=True,beaker_free=True)
                c.beaker_side_grasp=True
                report['dump_geometry']=await c.particle_pour(liquid,salt.get('dump_tilt_deg',-120),salt.get('dump_outlet_height_m',.04),'hold',0.,
                    step_seconds=salt.get('dump_step_seconds',.3),source='beaker',destination='waste_tub',event='solution_dumped',
                    outlet_tolerance_m=salt.get('dump_outlet_tolerance_m',.01),strict_alignment=False)
                await c.frames_wait(240)
                d=liquid.measure_dump(c);report['dump']=d
                tub=d['counts']['in_tub']/liquid.count
                report['dump_tub_fraction']=tub
                if tub<salt.get('min_dump_fraction',.99) or d['counts']['spilled']>liquid.count*salt.get('max_dump_spill_fraction',.005):
                    raise RuntimeError(f'Only {tub:.1%} of the solution reached the waste tub')
                report['completed_actions']=4
                c.log('solution_disposed',tub_ml=d['volume_ml']['in_tub'],fraction=tub)
            if salt.get('sink',True):
                phase['text']='Placing equipment in the sink'
                from .scene import SINK_SPOTS
                spots=salt.get('sink_spots') or SINK_SPOTS
                placed=[]
                for name in ('beaker','graduated_cylinder','stirring_rod'):
                    if c.held!=name:
                        if name=='beaker':c.beaker_side_grasp=True
                        c.assisted_pour_source=name
                        await c.go_station('workbench',c.object_position(name))
                        await c.pick(name);await c.carry()
                    await c.place_in_sink(name,spots[name]);placed.append(name)
                report['sink']={'placed':placed,'positions':{n:c.object_position(n).tolist() for n in placed}}
                report['completed_actions']=5
            report['success']=True
        labels[0].text=title+': '+('PASSED' if report['success'] else 'FAILED acceptance criteria')
        if with_salt and 'solution' in report:
            labels[1].text='{:.3f} g dissolved in {:.1f} mL = {:.4f} M (modeled dissolution)'.format(
                report['solution']['dissolved_g'],report['solution']['water_captured_ml'],report['solution']['concentration_mol_l'] or 0)
        else:labels[1].text='One pour only. Full experiment and MLLM remain unfinished.'
        await c.capture_event('particle_pour_result',len(c.events))
        stage.GetRootLayer().Export('/workspace/pour_trial_result.usda')
    except asyncio.CancelledError:
        report['error']='Stopped by operator';labels[0].text=title+' stopped'
        raise
    except Exception:
        report['error']=traceback.format_exc();labels[0].text=title+' FAILED'
        labels[1].text=report['error'].splitlines()[-1]
        if 'c' in locals():c.log('particle_pour_failed',error=report['error'])
    finally:
        omni.timeline.get_timeline_interface().pause()
        if 'c' in locals():c.progress_callback=None
        if 'liquid' in locals():
            report['measurements']=liquid.history
            if liquid.grains is not None:report['salt_measurements']=liquid.grain_history
        (folder/report_name).write_text(json.dumps(report,indent=2))
        if 'c' in locals():
            if 'liquid' in locals():
                arrays=dict(initial=liquid.initial,final=liquid.positions())
                if liquid.grains is not None:arrays.update(salt_initial=liquid.grain_initial,salt_final=liquid.grain_positions())
                np.savez_compressed(folder/('particles_'+c.run_id+'.npz'),**arrays)
            (folder/'history'/(c.run_id+('_solution_report.json' if with_salt else '_particle_report.json'))).write_text(json.dumps(report,indent=2))
            c.stage.GetRootLayer().Export('/workspace/pour_trial_checkpoint.usda')
        print('PARTICLE POUR RESULT',json.dumps({k:v for k,v in report.items() if k!='measurements'},indent=2))


def start_particle_pour_trial():
    old=getattr(builtins,'_phase1_run_task',None)
    if old and not old.done():
        print('A run is already active; stop it before resetting the test.')
        return
    builtins._phase1_run_task=asyncio.ensure_future(run_particle_pour_trial())
    print('Starting repeatable particle pour trial. Scene and particles reset from fixed settings.')


def start_solution_trial():
    old=getattr(builtins,'_phase1_run_task',None)
    if old and not old.done():
        print('A run is already active; stop it before resetting the test.')
        return
    builtins._phase1_run_task=asyncio.ensure_future(run_particle_pour_trial(with_salt=True))
    print('Starting solution trial: salt grains -> beaker, water pour, modeled dissolution.')
