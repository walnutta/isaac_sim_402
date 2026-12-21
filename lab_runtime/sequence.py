"""Three-table NaCl sequence (user spec, 2026-12-11), executed from a structured action plan.

Table A: mixing cylinder, lying stirring rod, calibrated scale + empty weigh container.
Table B: salt container, water beaker.  Table C: liquid dump tank, next to the sink.

Scenario 'preweighed' (default since 2026-12-11 evening): the weighed salt (0.5844 g target,
34 grains = 0.5875 g) already sits in the weigh container on the tared scale at table A; there
is no salt container and no weighing step. Scenario 'full' is the original 28-step version.
Water and salt are GPU PBD particles; dissolution is a scripted rate model; the scale
reading is modeled from the simulated grains resting in the weigh container.
"""
import asyncio
import builtins
import json
import math
import traceback
from pathlib import Path

# Plan vocabulary (user terms) -> USD prims.
# The water starts in the wide beaker on table B; the graduated cylinder on table A receives the
# water and salt, is stirred, dumped and put in the sink (user correction, 2026-12-11 evening).
WATER, MIX = 'beaker', 'graduated_cylinder'
OBJECTS = {'water_beaker': WATER, 'cylinder': MIX, 'salt_container': 'salt_jar',
           'weigh_container': 'weigh_boat', 'stirring_rod': 'stirring_rod', 'scale': 'lab_scale',
           'dump_tank': 'waste_tub'}
PORTABLE = ('water_beaker', 'cylinder', 'salt_container', 'weigh_container', 'stirring_rod')
STATIONS = ('table_a', 'table_b', 'table_c', 'sink')
SLOTS = {'A_water_spot': ('table_a', 'water_beaker'), 'A_salt_spot': ('table_a', 'salt_container'),
         'scale_pan': ('table_a', 'weigh_container'), 'A_rod_rest': ('table_a', 'stirring_rod'),
         'sink_basin': ('sink', 'cylinder')}
FIELDS = {'navigate': ['target'], 'pick': ['object'], 'place': ['object', 'slot'],
          'tare': ['object', 'container'], 'weigh': ['object', 'container', 'mass_g'],
          'pour': ['object', 'destination'], 'stir': ['object', 'destination', 'cycles']}
START = {'water_beaker': 'table_b', 'salt_container': 'table_b', 'weigh_container': 'table_a',
         'cylinder': 'table_a', 'stirring_rod': 'table_a'}
TARGET_G, WATER_ML, MOLAR_MASS = .5844, 100., 58.44
MILESTONES = ['water_beaker on table A', 'salt_container on table A', 'weigh_container on scale', 'tare',
              'weigh', 'pour water', 'pour salt', 'stir', 'dump', 'cylinder in sink']
# Pre-weighed scenario ends once the rod is back on its rest (user, 2026-12-11): no dump, no sink.
PREWEIGHED_MILESTONES = ['water_beaker on table A', 'pour water', 'pour salt', 'stir', 'rod on its rest']


def check_plan(plan):
    """Symbolic precondition check of the whole plan before any motion.

    Returns {'success', 'completed_actions', 'error', 'milestones', ...}; pure Python."""
    actions = plan.get('actions') if isinstance(plan, dict) else None
    if not isinstance(actions, list) or not actions:
        return {'success': False, 'completed_actions': 0, 'error': 'actions must be a nonempty list'}
    pre = plan.get('scenario', 'full') == 'preweighed'
    loc = dict(START); slot_of = {}; held = None; station = 'robot_start'
    tared = False; salt = {'weigh_container': 0., 'cylinder': 0.}; water = {'water_beaker': WATER_ML, 'cylinder': 0.}
    milestones = PREWEIGHED_MILESTONES if pre else MILESTONES
    if pre:   # weighed salt already in the container on the tared scale; no salt container
        loc.pop('salt_container'); slot_of['weigh_container'] = 'scale_pan'; salt['weigh_container'] = TARGET_G
    stirred = dumped = False; done = []; ids = set()
    def need(ok, msg):
        if not ok: raise ValueError(msg)
    for n, a in enumerate(actions):
        try:
            need(isinstance(a, dict) and isinstance(a.get('id'), str) and a['id'] and a['id'] not in ids, 'unique nonempty id required')
            ids.add(a['id']); skill = a.get('skill')
            need(skill in FIELDS, f'unknown skill {skill!r}')
            need(set(a) == {'id', 'skill', *FIELDS[skill]}, f'{skill} takes exactly fields {FIELDS[skill]}')
            obj = a.get('object')
            if skill == 'navigate':
                need(a['target'] in STATIONS, 'unknown station'); need(a['target'] != station, 'already at that station')
                station = a['target']; continue
            need(obj in OBJECTS, f'unknown object {obj!r}')
            if skill == 'pick':
                need(obj in PORTABLE and obj in loc, f'{obj} is fixed or absent'); need(held is None, 'hand already holds ' + str(held))
                need(loc[obj] == station, f'{obj} is at {loc[obj]}, robot at {station}')
                need(not (obj == 'weigh_container' and salt['weigh_container'] > 0 and 'pour water' not in done), 'pour the water before the salt')
                held = obj; loc[obj] = 'held'; slot_of.pop(obj, None)
            elif skill == 'place':
                need(held == obj, f'{obj} is not held'); s_station, s_obj = SLOTS.get(a['slot'], (None, None))
                need(s_obj == obj, f'slot {a["slot"]} is not for {obj}'); need(station == s_station, f'slot {a["slot"]} is at {s_station}')
                need(a['slot'] not in slot_of.values(), 'slot occupied')
                if a['slot'] == 'sink_basin': need(dumped, 'empty the cylinder into the dump tank before the sink')
                held = None; loc[obj] = station; slot_of[obj] = a['slot']
                for key, (o, s) in {'water_beaker on table A': ('water_beaker', 'A_water_spot'),
                                    'salt_container on table A': ('salt_container', 'A_salt_spot'),
                                    'weigh_container on scale': ('weigh_container', 'scale_pan'),
                                    'cylinder in sink': ('cylinder', 'sink_basin')}.items():
                    if obj == o and a['slot'] == s and key not in done: done.append(key)
            elif skill == 'tare':
                need(not pre, 'the salt is already weighed')
                need(obj == 'scale' and a['container'] == 'weigh_container', 'tare the scale with the weigh container')
                need(station == 'table_a' and held is None and slot_of.get('weigh_container') == 'scale_pan', 'weigh container must sit on the scale')
                need(salt['weigh_container'] == 0, 'tare an empty container'); tared = True; done.append('tare')
            elif skill == 'weigh':
                need(not pre, 'the salt is already weighed')
                need(obj == 'salt_container' and a['container'] == 'weigh_container', 'weigh salt from the salt container')
                need(held == 'salt_container' and station == 'table_a' and tared and slot_of.get('weigh_container') == 'scale_pan', 'hold the salt container over the tared container on the scale')
                need(isinstance(a['mass_g'], (int, float)) and abs(a['mass_g'] - TARGET_G) <= .001, f'mass_g must be {TARGET_G}')
                salt['weigh_container'] = float(a['mass_g']); tared = False; done.append('weigh')
            elif skill == 'pour':
                d = a['destination']; need(held == obj, f'{obj} must be held to pour')
                if obj == 'water_beaker':
                    need(d == 'cylinder' and station == 'table_a' and loc['cylinder'] == 'table_a', 'pour the water into the cylinder at table A')
                    need(water['water_beaker'] > 0, 'water already poured'); water['cylinder'] += water['water_beaker']; water['water_beaker'] = 0
                    done.append('pour water')
                elif obj == 'weigh_container':
                    need(d == 'cylinder' and station == 'table_a' and salt['weigh_container'] > 0, 'pour the weighed salt into the cylinder')
                    need(water['cylinder'] > 0, 'pour the water first, then the salt')
                    salt['cylinder'] += salt['weigh_container']; salt['weigh_container'] = 0; done.append('pour salt')
                elif obj == 'cylinder':
                    need(d == 'dump_tank' and station == 'table_c' and stirred, 'dump the stirred solution into the tank at table C')
                    dumped = True; done.append('dump')
                else: raise ValueError(f'cannot pour {obj}')
            elif skill == 'stir':
                need(obj == 'stirring_rod' and held == 'stirring_rod' and a['destination'] == 'cylinder', 'stir the cylinder with the held rod')
                need(station == 'table_a' and loc['cylinder'] == 'table_a', 'stir at table A')
                need(salt['cylinder'] > 0 and water['cylinder'] > 0, 'add water and salt before stirring')
                need(a['cycles'] == 4, 'stir exactly 4 back-and-forth strokes'); stirred = True; done.append('stir')
        except (ValueError, KeyError, TypeError) as exc:
            return {'success': False, 'completed_actions': n, 'error': f'{a.get("id", "?") if isinstance(a, dict) else n}: {exc}', 'milestones': done}
    final = {'water_beaker': 'A_water_spot', 'salt_container': 'A_salt_spot', 'weigh_container': 'scale_pan',
             'stirring_rod': 'A_rod_rest', 'cylinder': 'sink_basin'}
    if pre:
        final.pop('salt_container'); final.pop('cylinder')
        if slot_of.get('stirring_rod') == 'A_rod_rest' and stirred: done.append('rod on its rest')
    missing = [m for m in milestones if m not in done]
    order_ok = [m for m in done if m in milestones] == [m for m in milestones if m in done]
    wrong = [k for k, v in final.items() if slot_of.get(k) != v]
    ok = held is None and not missing and order_ok and not wrong
    error = None if ok else ('hand not empty' if held else f'missing {missing}' if missing else
                             'steps out of the required order' if not order_ok else f'objects not at their final places: {wrong}')
    return {'success': ok, 'completed_actions': len(actions) if ok else len(actions), 'error': error, 'milestones': done,
            'final_slots': slot_of, 'held': held, 'station': station}


def baseline_plan(scenario='preweighed'):
    if scenario == 'full': return full_plan()
    a = []
    def add(skill, **kw): a.append({'id': f'a{len(a)+1:03}', 'skill': skill, **kw})
    add('navigate', target='table_b'); add('pick', object='water_beaker'); add('navigate', target='table_a')
    add('place', object='water_beaker', slot='A_water_spot'); add('pick', object='water_beaker')
    add('pour', object='water_beaker', destination='cylinder'); add('place', object='water_beaker', slot='A_water_spot')
    add('pick', object='weigh_container'); add('pour', object='weigh_container', destination='cylinder')
    add('place', object='weigh_container', slot='scale_pan'); add('pick', object='stirring_rod')
    add('stir', object='stirring_rod', destination='cylinder', cycles=4); add('place', object='stirring_rod', slot='A_rod_rest')
    return {'scenario': 'preweighed',
            'instruction': 'Prepare 100 mL of 0.1 M NaCl: fetch the water from table B, pour it and the pre-weighed salt into the cylinder at table A, stir it with 4 back-and-forth strokes, and lay the rod back on its rest beside the cylinder.',
            'actions': a}


def full_plan():
    a = []
    def add(skill, **kw): a.append({'id': f'a{len(a)+1:03}', 'skill': skill, **kw})
    add('navigate', target='table_b'); add('pick', object='water_beaker'); add('navigate', target='table_a')
    add('place', object='water_beaker', slot='A_water_spot'); add('navigate', target='table_b')
    add('pick', object='salt_container'); add('navigate', target='table_a'); add('place', object='salt_container', slot='A_salt_spot')
    add('pick', object='weigh_container'); add('place', object='weigh_container', slot='scale_pan')
    add('tare', object='scale', container='weigh_container'); add('pick', object='salt_container')
    add('weigh', object='salt_container', container='weigh_container', mass_g=TARGET_G)
    add('place', object='salt_container', slot='A_salt_spot'); add('pick', object='water_beaker')
    add('pour', object='water_beaker', destination='cylinder'); add('place', object='water_beaker', slot='A_water_spot')
    add('pick', object='weigh_container'); add('pour', object='weigh_container', destination='cylinder')
    add('place', object='weigh_container', slot='scale_pan'); add('pick', object='stirring_rod')
    add('stir', object='stirring_rod', destination='cylinder', cycles=4); add('place', object='stirring_rod', slot='A_rod_rest')
    add('pick', object='cylinder'); add('navigate', target='table_c'); add('pour', object='cylinder', destination='dump_tank')
    add('navigate', target='sink'); add('place', object='cylinder', slot='sink_basin')
    return {'instruction': 'Prepare 100 mL of 0.1 M NaCl across tables A, B and C, then dispose and clean up.', 'actions': a}


def describe(a):
    words = {'water_beaker': 'water beaker', 'salt_container': 'salt container', 'weigh_container': 'weigh container',
             'stirring_rod': 'stirring rod', 'dump_tank': 'dump tank', 'table_a': 'table A', 'table_b': 'table B',
             'table_c': 'table C', 'scale_pan': 'the scale', 'sink_basin': 'the sink'}
    w = lambda k: words.get(a.get(k), str(a.get(k, '')).replace('_', ' '))
    s = a['skill']
    if s == 'navigate': return 'Go to ' + w('target')
    if s == 'pick': return 'Pick up the ' + w('object')
    if s == 'place': return f"Set the {w('object')} down" + (' on ' + w('slot') if a['slot'] in ('scale_pan', 'sink_basin') else ' on table A')
    if s == 'tare': return 'Tare the scale with the empty weigh container'
    if s == 'weigh': return f"Pour salt slowly onto the scale until it reads {a['mass_g']:.4f} g"
    if s == 'pour': return f"Pour the {w('object')} into the {w('destination')}"
    if s == 'stir': return f"Stir the cylinder: {a['cycles']} back-and-forth strokes"
    return s


async def run_sequence(plan_path=None, resume=False, start_index=0, start_grams=None, setup_only=False):
    import numpy as np
    import omni.kit.app
    import omni.timeline
    from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema
    from .scene import prepare_experiment_scene, build_sequence_scene, LAB, set_scale, SINK_SPOTS
    from .robot import ExperimentController
    from .liquid import (ParticleLiquid, DissolutionModel, submerged_grains, solution_concentration, classify_regions,
                         seed_jar_grains, JAR_INTERIOR, BOAT_INTERIOR, BEAKER_INTERIOR, CYLINDER_INTERIOR, WASTE_TUB_INTERIOR)
    WATER_IN = BEAKER_INTERIOR if WATER == 'beaker' else CYLINDER_INTERIOR
    MIX_IN = CYLINDER_INTERIOR if MIX == 'graduated_cylinder' else BEAKER_INTERIOR
    from .workflow import experiment_panel
    folder = Path('/workspace/phase1')
    (folder / 'history').mkdir(exist_ok=True)   # a fresh workspace has none; the final report goes there
    settings = json.loads((folder / 'config.json').read_text())
    cfg = settings.get('sequence', {}); pour_cfg = settings.get('pour_trial', {}); salt_cfg = settings.get('solution_trial', {})
    plan = json.loads(Path(plan_path).read_text()) if plan_path else baseline_plan()
    pre = plan.get('scenario', 'full') == 'preweighed'
    if pre: start_grams = TARGET_G
    water_poured = any(a['skill'] == 'pour' and a.get('object') == 'water_beaker' for a in plan.get('actions', [])[:start_index])
    salt_poured = any(a['skill'] == 'pour' and a.get('object') == 'weigh_container' for a in plan.get('actions', [])[:start_index])
    preflight = check_plan(plan)
    report = {'success': False, 'scenario': plan.get('scenario', 'full'), 'plan_source': plan.get('source', 'hand-authored baseline'), 'plan_check': preflight,
              'total_actions': len(plan.get('actions', [])), 'completed_actions': 0, 'steps': [],
              'models': {'water': 'GPU PBD particles, 2 mm, 100 mL', 'salt': 'solid PBD grains, 2 mm, 2160 kg/m3, physical mass per grain',
                         'scale': 'modeled load cell: nominal 1.2000 g container + simulated grains resting in it, minus tare',
                         'dissolution': 'scripted rate model (not chemistry)', 'grasps': 'assisted fixed joints after pregrasp alignment'}}
    previous = getattr(builtins, '_lab_experiment_report', None) if resume else None
    labels = experiment_panel(len(plan.get('actions', [])))
    builtins._lab_experiment_report = report
    if resume:
        report = previous; report.pop('error', None); report['resumed_after_step'] = report['completed_actions']
        builtins._lab_experiment_report = report
    name = 'sequence_report.json'
    try:
        if not preflight['success']: raise ValueError('Plan rejected before motion: ' + str(preflight['error']))
        if resume:
            c = builtins._phase1_controller; liquid = builtins._lab_liquid; stage = c.stage; c.task = asyncio.current_task()
            grain_g = liquid.grain_g; target_count = math.ceil(TARGET_G / grain_g - .5)
        else:
            labels[0].text = 'Preparing tables A, B and C'
            stage = await prepare_experiment_scene()
            build_sequence_scene(stage)
            for prim_name in ('beaker', 'graduated_cylinder', 'weigh_boat'):
                prim = stage.GetPrimAtPath('/World/' + prim_name)
                UsdGeom.XformOp(prim.GetAttribute('xformOp:translate')).Set(Gf.Vec3d(*LAB['start'][prim_name]))
            if pre:   # no salt container in this scenario; the weighed salt waits on the scale
                stage.RemovePrim('/World/salt_jar')
                prim = stage.GetPrimAtPath('/World/weigh_boat')
                UsdGeom.XformOp(prim.GetAttribute('xformOp:translate')).Set(Gf.Vec3d(*LAB['slots']['scale_pan']))
            if start_index:
                # Part 2: start from the state step 13 left (both vessels fetched to table A,
                # weighed salt in the container on the tared scale).
                for prim_name, slot in ((WATER, 'A_water_spot'), ('salt_jar', 'A_salt_spot'), ('weigh_boat', 'scale_pan')):
                    prim = stage.GetPrimAtPath('/World/' + prim_name)
                    if not prim.IsValid(): continue
                    UsdGeom.XformOp(prim.GetAttribute('xformOp:translate')).Set(Gf.Vec3d(*LAB['slots'][slot]))
            # Restarting after the water pour: the 100 mL starts in the cylinder instead of the beaker.
            holder, inner = (MIX, MIX_IN) if water_poured else (WATER, WATER_IN)
            source_pose = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath('/World/' + holder))).T
            liquid = ParticleLiquid(stage, source_pose, cfg.get('water_ml', WATER_ML), pour_cfg.get('spacing_m', .002), pour_cfg.get('physics_hz', 480),
                                    # 2 mm above the floor, 1 mm in from the wall: seeding the lowest layer inside the
                                    # contact offset pushed 0.9% of the water through the beaker floor (swap run 1).
                                    interior=(inner[0] - .001, inner[1] + .002, inner[2]))
            jar = stage.GetPrimAtPath('/World/salt_jar')
            jar_pose = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(jar)).T if jar.IsValid() else None
            if pre:
                from .liquid import seed_boat_grains, SALT_DENSITY_KG_M3
                unit = SALT_DENSITY_KG_M3 * liquid.spacing ** 3 * 1000.
                boat_pose = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath('/World/weigh_boat'))).T
                in_boat, _ = seed_boat_grains(round(start_grams / unit) * unit, liquid.spacing)
                holder_pose = boat_pose
                if salt_poured:   # restart after the salt pour: the grains start in the cylinder, above the water
                    in_boat = [(x, y, z + .03) for x, y, z in seed_jar_grains(len(in_boat), liquid.spacing, .018, 0.)]
                    holder_pose = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath('/World/' + MIX))).T
                liquid.add_grains(np.eye(4), None, friction=salt_cfg.get('grain_friction', .35), damping=salt_cfg.get('grain_damping', .05),
                                  local=[list(np.asarray(q) @ holder_pose[:3, :3].T + holder_pose[:3, 3]) for q in in_boat])
            elif start_index:
                from .liquid import seed_boat_grains, SALT_DENSITY_KG_M3
                unit = SALT_DENSITY_KG_M3 * liquid.spacing ** 3 * 1000.
                n_boat = round(start_grams / unit); total = int(cfg.get('jar_grains', 60))
                boat_pose = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath('/World/weigh_boat'))).T
                in_boat, _ = seed_boat_grains(n_boat * unit, liquid.spacing)
                world = [list(np.asarray(q) @ jar_pose[:3, :3].T + jar_pose[:3, 3]) for q in seed_jar_grains(total - n_boat, liquid.spacing)]
                world += [list(np.asarray(q) @ boat_pose[:3, :3].T + boat_pose[:3, 3]) for q in in_boat]
                liquid.add_grains(np.eye(4), None, friction=salt_cfg.get('grain_friction', .35), damping=salt_cfg.get('grain_damping', .05), local=world)
            else:
                liquid.add_grains(jar_pose, None, friction=salt_cfg.get('grain_friction', .35), damping=salt_cfg.get('grain_damping', .05),
                                  local=seed_jar_grains(int(cfg.get('jar_grains', 60))))
            grain_g = liquid.grain_g; target_count = math.ceil(TARGET_G / grain_g - .5)
            c = ExperimentController(); c.task = asyncio.current_task(); builtins._phase1_controller = c; builtins._lab_liquid = liquid
            c.obstacles = c.obstacles + [list(r) for r in cfg.get('extra_furniture', [])]
            report.update(run_id=c.run_id, grain_g=grain_g, jar_grains=liquid.grain_count, particles=liquid.count,
                          water_ml_initial=liquid.count * liquid.unit_ml)
            for prim_name in ('weigh_boat', 'stirring_rod', 'beaker', 'graduated_cylinder', 'salt_jar'):
                if stage.GetPrimAtPath('/World/' + prim_name).IsValid(): c.prefilter_grasp_contacts(prim_name)
            for prim_name, mass in (('weigh_boat', salt_cfg.get('boat_mass_kg', .15)), ('salt_jar', .2)):
                prim = stage.GetPrimAtPath('/World/' + prim_name)
                if not prim.IsValid(): continue
                UsdPhysics.MassAPI.Apply(prim).CreateMassAttr().Set(float(mass))
                body = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
                body.CreateSolverPositionIterationCountAttr().Set(32); body.CreateSolverVelocityIterationCountAttr().Set(4)
                body.CreateMaxDepenetrationVelocityAttr().Set(.1)
        # --- measurement helpers -------------------------------------------------------
        W = lambda p: c.world_matrix('/World/' + p).tolist()
        def grains():
            regions = ([] if pre else [('in_jar', W('salt_jar'), ('cylinder',) + JAR_INTERIOR)]) + [('in_container', W('weigh_boat'), ('box', BOAT_INTERIOR[0], BOAT_INTERIOR[0], BOAT_INTERIOR[1], BOAT_INTERIOR[2] + .004)),
                       ('in_cylinder', W(MIX), ('cylinder',) + MIX_IN), ('in_tank', W('waste_tub'), ('box',) + WASTE_TUB_INTERIOR)]
            r = classify_regions(liquid.grain_positions().tolist(), regions, liquid.grain_count, grain_g, liquid.spacing / 2)
            for d in (r['counts'], r['amount']): d.setdefault('in_jar', 0)
            return r
        def water():
            regions = [('in_water_beaker', W(WATER), ('cylinder',) + WATER_IN), ('in_cylinder', W(MIX), ('cylinder',) + MIX_IN),
                       ('in_tank', W('waste_tub'), ('box',) + WASTE_TUB_INTERIOR)]
            r = classify_regions(liquid.positions().tolist(), regions, liquid.count, liquid.unit_ml, liquid.spacing / 2); r['volume_ml'] = r.pop('amount'); return r
        scale = {'tare_g': 0., 'reading_g': 0.}
        if resume: scale['tare_g'] = next((s['tare_g'] for s in report['steps'] if 'tare_g' in s), 1.2)
        if pre:
            scale['tare_g'] = 1.2; report['weighed_g'] = round(start_grams / grain_g) * grain_g
            report['start_state'] = 'Pre-weighed: the weigh container with the salt sits on the tared scale at table A; the water beaker (100 mL) is on table B.'
            if start_index:
                report['part'] = 2; report['completed_actions'] = start_index; c.station = 'table_a'; c.zone = 'table_a'
                report['start_state'] = (f'Part 2: scene reset to the state after step {start_index} of the recorded run '
                                         + ('(100 mL water and the weighed salt in the cylinder, empty beaker and weigh container on table A, rod on its rest).'
                                            if salt_poured else '(100 mL water in the cylinder, empty beaker on table A, weighed salt in the container on the tared scale).'))
        elif start_index:
            scale['tare_g'] = 1.2; report['part'] = 2; report['completed_actions'] = start_index
            report['start_state'] = 'Part 2 of the recorded sequence: scene reset to the state after step 13 of run 2 (water beaker and salt container on table A, weigh container on the tared scale holding the weighed grains).'
            report['weighed_g'] = start_grams
            c.station = 'table_a'; c.zone = 'table_a'
        def container_on_pan():
            p = c.object_position('weigh_boat'); s = LAB['slots']['scale_pan']
            return c.held != 'weigh_boat' and math.hypot(p[0] - s[0], p[1] - s[1]) < .03 and abs(p[2] - s[2]) < .02
        def update_scale(g=None):
            g = g or grains()
            gross = (1.2 + g['counts']['in_container'] * grain_g) if container_on_pan() else 0.
            scale['gross_g'] = gross; scale['reading_g'] = max(0., gross - scale['tare_g']); scale['grains'] = g['counts']
            set_scale(stage, scale['reading_g']); return scale['reading_g']
        rest = {}                                  # object -> resting position it must keep
        def remember(prim_name): rest[prim_name] = c.object_position(prim_name).copy()
        for p in ('graduated_cylinder', 'salt_jar', 'weigh_boat', 'beaker', 'stirring_rod'):
            if stage.GetPrimAtPath('/World/' + p).IsValid(): remember(p)
        busy = set(); state = {'text': 'Starting'}
        def progress():
            w = water(); report['water'] = w
            if w['counts']['spilled'] > liquid.count * cfg.get('max_spill_fraction', .005):
                raise RuntimeError(f"Water spilled: {w['volume_ml']['spilled']:.2f} mL")
            g = grains(); report['salt'] = g; r = update_scale(g)
            for p, pos in rest.items():            # nothing may be knocked over or pushed
                if p in busy or c.held == p: continue
                now = c.object_position(p); z = c.world_matrix('/World/' + p)[:3, 2]
                moved = float(np.linalg.norm(now - pos))
                tilted = abs(z[2]) > .2 if p == 'stirring_rod' else z[2] < .97
                if moved > .02 or tilted: raise RuntimeError(f'{p} was disturbed: moved {moved*1000:.0f} mm, axis z {z[2]:.2f}')
            v = w['volume_ml']; m = g['amount']
            labels[1].text = f"Scale {r:.4f} g | salt in cylinder {m['in_cylinder']:.4f} g | water: beaker {v['in_water_beaker']:.1f} mL, cylinder {v['in_cylinder']:.1f} mL, tank {v['in_tank']:.1f} mL"
            (folder / name).write_text(json.dumps(report, indent=2, default=float))
        c.progress_callback = progress
        timeline = omni.timeline.get_timeline_interface()
        # One 1/24 s timeline frame per app update, as in the recorded run (which ran slower than real
        # time). Otherwise a fast machine skips frames and the robot moves faster in simulated time.
        timeline.set_play_every_frame(True)
        if resume:
            for p in list(rest):
                if c.held == p: rest.pop(p)
            timeline.play(); await omni.kit.app.get_app().next_update_async()
        else:
            timeline = omni.timeline.get_timeline_interface()
            timeline.set_end_time(3600); timeline.set_looping(False); timeline.play()
            await omni.kit.app.get_app().next_update_async()
            await c.frames_wait(240)
            g0 = grains(); w0 = water()
            if w0['counts']['in_cylinder' if water_poured else 'in_water_beaker'] < liquid.count * .995: raise RuntimeError('Water did not settle in its vessel')
            if pre and g0['counts']['in_cylinder' if salt_poured else 'in_container'] != liquid.grain_count: raise RuntimeError('Weighed salt did not settle in its vessel')
            if not start_index and not pre and g0['counts']['in_jar'] != liquid.grain_count: raise RuntimeError('Salt grains did not settle in the salt container')
            for p in rest: remember(p)
            report['initial'] = {'water': w0, 'salt': g0}
            if setup_only:     # scene in its start state for the planner screenshots; no motion
                labels[0].text = 'Start state'; report['setup_only'] = True; return report
        model = None; tracker = None; samples = []
        async def dissolve(idx, stop):
            last = timeline.get_current_time(); start = last
            while True:
                await omni.kit.app.get_app().next_update_async()
                now = timeline.get_current_time()
                if now - last < .25: continue
                pts = liquid.grain_positions()[idx].tolist()
                flags, surface = submerged_grains(pts, liquid.positions().tolist(), c.world_matrix('/World/' + MIX).tolist(), interior=MIX_IN)
                stirring = bool(getattr(c, 'stirring', False))
                model.step(flags, max(0., now - last), cfg.get('stir_agitation', 6.) if stirring else 1.); last = now
                samples.append({'t_s': now - start, 'submerged': sum(flags), 'dissolved_g': model.dissolved_g(), 'stirring': stirring})
                labels[2].text = f"Dissolved {model.dissolved_g():.4f} of {len(idx)*grain_g:.4f} g{' | stirring' if stirring else ''} (modeled rate)"
                if model.complete():
                    from pxr import UsdGeom as G
                    G.Imageable(liquid.grains.GetPrim()).MakeInvisible()   # jar is opaque; only dissolved salt was visible
                    break
                if stop['abort']: break
        stop = {'abort': False}
        if salt_poured and not resume:      # restart after the salt pour: start the dissolution model now
            pts = liquid.grain_positions(); bpose = c.world_matrix('/World/' + MIX)
            idx = [k for k, p in enumerate(pts) if classify_regions([p.tolist()], [('x', bpose.tolist(), ('cylinder',) + MIX_IN)], 1, 1)['counts']['x']]
            model = DissolutionModel(len(idx), grain_g, cfg.get('dissolve_time_constant_s', 60.))
            tracker = asyncio.ensure_future(dissolve(idx, stop)); report['salt_in_cylinder_g'] = len(idx) * grain_g
        acts = plan['actions']
        for i, a in enumerate(acts):
            if (resume or start_index) and i < report['completed_actions']: continue
            if resume and i == report['completed_actions'] and a['skill'] == 'weigh':
                await correct_overshoot(c, liquid, grains, update_scale, target_count, report, labels, a)
                continue
            skill = a['skill']; obj = OBJECTS.get(a.get('object')); text = describe(a)
            labels[0].text = f'Step {i+1}/{len(acts)}: {text}'; state['text'] = text
            c.log('action_started', action_id=a['id'], skill=skill, description=text)
            t0 = timeline.get_current_time(); evidence = {}
            if skill == 'navigate':
                target = a['target']; nxt = acts[i + 1] if i + 1 < len(acts) else {}
                point = None
                if nxt.get('skill') == 'pick': point = c.object_position(OBJECTS[nxt['object']])
                elif nxt.get('skill') == 'place': point = (SINK_SPOTS[MIX] if nxt['slot'] == 'sink_basin' else LAB['slots'][nxt['slot']])
                elif nxt.get('skill') == 'pour' and nxt.get('destination') == 'dump_tank': point = LAB['tank']
                await c.go_station('sink_station' if target == 'sink' else target, point)
            elif skill == 'pick':
                busy.add(obj)
                await c.go_station(c.station, c.object_position(obj))
                if obj == 'stirring_rod': await c.pick_lying_rod(obj)
                else:
                    c.beaker_side_grasp = obj == 'beaker'; c.assisted_pour_source = obj
                    await c.pick(obj)
                rest.pop(obj, None); busy.discard(obj)
            elif skill == 'place':
                slot = a['slot']; busy.add(obj)
                if slot == 'sink_basin':
                    await c.place_in_sink(obj, SINK_SPOTS[obj])
                elif obj == 'stirring_rod':
                    await c.go_station(c.station, LAB['slots'][slot]); await c.lay_rod_down(LAB['slots'][slot])
                else:
                    await c.go_station(c.station, LAB['slots'][slot]); await c.put(obj, LAB['slots'][slot])
                if slot != 'sink_basin': remember(obj)
                busy.discard(obj)
                evidence = {'position': c.object_position(obj).tolist()}
            elif skill == 'tare':
                await c.frames_wait(60); update_scale()
                scale['tare_g'] = scale['gross_g']; await c.frames_wait(60); evidence = {'tare_g': scale['tare_g'], 'reading_g': update_scale()}
            elif skill == 'weigh':
                busy.add('weigh_boat')
                def committed():                      # landed on the scale + grains already falling toward it
                    g = grains(); r = update_scale(g)
                    return g['counts']['in_container'] + g['counts']['in_flight'] >= target_count
                def flowing():
                    g = grains(); return g['counts']['in_flight'] > 0
                c.assisted_pour_source = 'salt_jar'
                evidence = await c.particle_pour(liquid, cfg.get('weigh_tilt_deg', -140), cfg.get('weigh_outlet_height_m', .025), 'hold', 0.,
                    step_seconds=cfg.get('weigh_step_seconds', .4), source='salt_jar', destination='weigh_boat', event='salt_weighed',
                    outlet_tolerance_m=.008, strict_alignment=False, stop_when=committed, stop_after_deg=cfg.get('weigh_check_from_deg', 50),
                    station=c.station, step_deg=cfg.get('weigh_step_deg', 2.5), hold_while=flowing, hold_max_s=cfg.get('weigh_hold_s', 4.),
                    settle_after_frames=0, reverse_stride=4)
                await c.frames_wait(90); g = grains(); r = update_scale(g); busy.discard('weigh_boat')
                evidence.update(reading_g=r, grains_in_container=g['counts']['in_container'], target_g=a['mass_g'],
                                error_fraction=abs(r - a['mass_g']) / a['mass_g'], spilled_grains=g['counts']['spilled'])
                report['weighed_g'] = r
                if g['counts']['spilled'] or abs(r - a['mass_g']) / a['mass_g'] > cfg.get('max_weigh_error', .05):
                    raise RuntimeError(f'Weighing ended at {r:.4f} g ({g["counts"]["spilled"]} grains spilled)')
            elif skill == 'pour':
                busy.update({obj, MIX})
                if obj == WATER:
                    evidence = await c.particle_pour(liquid, cfg.get('water_tilt_deg', pour_cfg.get('tilt_deg', -120)), cfg.get('water_outlet_height_m', pour_cfg.get('outlet_height_m', .03)), 'hold',
                        cfg.get('water_outlet_bias_m', pour_cfg.get('outlet_bias_m', .01)), step_seconds=pour_cfg.get('step_seconds', .3), slow_from_deg=pour_cfg.get('slow_from_deg'),
                        slow_step_seconds=pour_cfg.get('slow_step_seconds'), settle_frames=pour_cfg.get('settle_frames', 0), station=c.station,
                        source=WATER, destination=MIX, outlet_tolerance_m=cfg.get('water_outlet_tolerance_m', .006), strict_alignment=False)
                    await c.frames_wait(120); w = water(); evidence['water'] = w
                    if w['counts']['in_cylinder'] < liquid.count * cfg.get('min_pour_fraction', .97): raise RuntimeError(f"Only {w['volume_ml']['in_cylinder']:.1f} mL of the water reached the cylinder")
                elif obj == 'weigh_boat':
                    before = grains()['counts']['in_container']
                    # Alignment (user, 2026-12-11): the tipping edge goes over the centre of the cylinder,
                    # then 0.5 cm back, away from the pouring side (outlet bias acts against the flow).
                    # Along the edge: the round grains roll to the far wall when the base stops at the
                    # cylinder and poured from the far end onto the rim (part 2 runs). Once stopped, slide
                    # the container along the edge so the salt pile itself is over the centre.
                    def pile_offset():
                        from .liquid import _local
                        boat_m = c.world_matrix('/World/weigh_boat'); axis = c.pose('panda_link0')[:3, 0] * np.r_[1, 1, 0]
                        pile = [p for p in liquid.grain_positions().tolist() if all(abs(v) <= BOAT_INTERIOR[0] for v in _local(p, boat_m.tolist())[:2])]
                        if not pile: return [0., 0., 0.]
                        lateral = float(np.dot(np.mean(pile, axis=0) - boat_m[:3, 3], axis))
                        c.log('salt_pile_offset', along_edge_m=lateral, grains=len(pile))
                        return (-lateral * axis).tolist()
                    evidence = await c.particle_pour(liquid, salt_cfg.get('tilt_deg', -125), salt_cfg.get('outlet_height_m', .03), 'hold',
                        cfg.get('salt_outlet_bias_m', .005), step_seconds=salt_cfg.get('step_seconds', .3), slow_from_deg=salt_cfg.get('slow_from_deg'),
                        slow_step_seconds=salt_cfg.get('slow_step_seconds'), settle_frames=salt_cfg.get('settle_frames', 0), source='weigh_boat', destination=MIX,
                        event='salt_transfer', outlet_tolerance_m=cfg.get('salt_outlet_tolerance_m', .002), strict_alignment=False,
                        stop_when=lambda: grains()['counts']['in_container'] == 0, stop_after_deg=salt_cfg.get('stop_after_deg', 90), station=c.station,
                        aim_offset_fn=pile_offset, pivot_on_lip=True, correct_from_deg=10)
                    await c.frames_wait(120); g = grains(); evidence['salt'] = g
                    if g['counts']['in_cylinder'] < before: raise RuntimeError(f"Only {g['counts']['in_cylinder']} of {before} weighed grains reached the cylinder")
                    pts = liquid.grain_positions(); bpose = c.world_matrix('/World/' + MIX)
                    idx = [k for k, p in enumerate(pts) if classify_regions([p.tolist()], [('x', bpose.tolist(), ('cylinder',) + MIX_IN)], 1, 1)['counts']['x']]
                    model = DissolutionModel(len(idx), grain_g, cfg.get('dissolve_time_constant_s', 60.))
                    tracker = asyncio.ensure_future(dissolve(idx, stop))
                    report['salt_in_cylinder_g'] = len(idx) * grain_g
                elif obj == MIX:
                    busy.discard(MIX)
                    evidence = await c.particle_pour(liquid, salt_cfg.get('dump_tilt_deg', -120), salt_cfg.get('dump_outlet_height_m', .04), 'hold', 0.,
                        step_seconds=salt_cfg.get('dump_step_seconds', .3), source=MIX, destination='waste_tub', event='solution_dumped',
                        outlet_tolerance_m=salt_cfg.get('dump_outlet_tolerance_m', .01), strict_alignment=False, station=c.station)
                    await c.frames_wait(240); w = water(); evidence['water'] = w
                    if w['counts']['in_tank'] < liquid.count * cfg.get('min_dump_fraction', .99): raise RuntimeError('Less than 99% of the solution reached the tank')
                busy.difference_update({obj, MIX})
            elif skill == 'stir':
                from .perception import detect_vessel_center
                bx = c.object_position(MIX)
                seen = await detect_vessel_center(stage, MIX, eye=(float(bx[0]) - .2, float(bx[1]), 1.95))
                report['cylinder_detection'] = seen
                if seen['xy_error_mm'] > 5: raise RuntimeError(f"Camera centre off by {seen['xy_error_mm']:.1f} mm")
                # User spec: rod into the centre, 4 straight strokes within the inner diameter minus 2 mm.
                await c.stir_line(strokes=int(a['cycles']), rim_center=seen['center_m'], inner_radius_m=MIX_IN[0],
                                  wall_clearance_m=cfg.get('stir_line_clearance_m', .002), stroke_seconds=cfg.get('stir_stroke_seconds', 2.))
                evidence = {'stir': c.stir_result, 'detection_error_mm': seen['xy_error_mm']}
                if model is not None:
                    for _ in range(int(cfg.get('max_wait_after_stir_s', 60) * 4)):
                        if model.complete(): break
                        await c.frames_wait(15)
                    diss = model.dissolved_g(); wml = water()['volume_ml']['in_cylinder']
                    report['solution'] = {'salt_weighed_g': report.get('weighed_g'), 'salt_in_cylinder_g': report.get('salt_in_cylinder_g'),
                                          'dissolved_g': diss, 'all_dissolved': model.complete(), 'water_in_cylinder_ml': wml,
                                          'concentration_mol_l': solution_concentration(diss, wml), 'target_mol_l': .1,
                                          'dissolution_model': {'unstirred_time_constant_s': model.tau, 'stirring_multiplier': cfg.get('stir_agitation', 6.), 'physical': False}}
                    conc = report['solution']['concentration_mol_l']
                    report['solution']['concentration_error_fraction'] = abs(conc - .1) / .1 if conc else None
                    labels[2].text = f"Solution: {diss:.4f} g NaCl in {wml:.1f} mL = {conc:.4f} M (modeled dissolution)"
            t1 = timeline.get_current_time()
            spill_ml = water()['volume_ml']['spilled']
            report['steps'].append({'id': a['id'], 'skill': skill, 'description': text, 'sim_start_s': t0, 'sim_end_s': t1, 'water_spilled_total_ml': spill_ml,
                                    **{k: v for k, v in evidence.items() if k in ('reading_g', 'grains_in_container', 'target_g', 'error_fraction', 'tare_g', 'position', 'stir', 'detection_error_mm', 'spilled_grains')}})
            report['completed_actions'] = i + 1
            c.log('action_success', action_id=a['id'], skill=skill)
            (folder / name).write_text(json.dumps(report, indent=2, default=float))
        stop['abort'] = True
        if tracker: await asyncio.wait_for(tracker, 5)
        report['success'] = True; report['dissolution_samples'] = samples[::4]
        labels[0].text = f"Sequence complete: {len(acts)}/{len(acts)} steps"
        await c.capture_event('sequence_complete', len(c.events))
        stage.GetRootLayer().Export('/workspace/sequence_completed.usda')
    except asyncio.CancelledError:
        report['error'] = 'Stopped by operator'; labels[0].text = 'Stopped by operator'; raise
    except Exception:
        report['error'] = traceback.format_exc(); labels[0].text = f"FAILED at step {report['completed_actions']+1}"
        labels[1].text = report['error'].strip().splitlines()[-1][:200]
        if 'c' in locals(): c.log('sequence_failed', error=report['error'])
    finally:
        if 'stop' in locals(): stop['abort'] = True
        omni.timeline.get_timeline_interface().pause()
        if 'c' in locals():
            c.progress_callback = None
            (folder / 'history' / (c.run_id + '_sequence_report.json')).write_text(json.dumps(report, indent=2, default=float))
        (folder / name).write_text(json.dumps(report, indent=2, default=float))
        print('SEQUENCE RESULT', json.dumps({k: v for k, v in report.items() if k not in ('water', 'salt', 'initial', 'dissolution_samples')}, indent=2, default=float)[:4000])


async def correct_overshoot(c, liquid, grains, update_scale, target_count, report, labels, action):
    """Labeled correction after an overshooting pour: the excess grains go back into the salt
    container (stands in for removing excess with a spatula, which is not simulated)."""
    import numpy as np
    from pxr import Gf, Vt
    from .liquid import seed_jar_grains, JAR_INTERIOR, BOAT_INTERIOR, _local
    g = grains(); before = update_scale(g)
    pts = liquid.grain_positions(); boat = c.world_matrix('/World/weigh_boat').tolist(); jar = c.world_matrix('/World/salt_jar')
    inside = [k for k, q in enumerate(pts) if abs(_local(q.tolist(), boat)[0]) <= BOAT_INTERIOR[0] and abs(_local(q.tolist(), boat)[1]) <= BOAT_INTERIOR[0]
              and BOAT_INTERIOR[1] - .002 <= _local(q.tolist(), boat)[2] <= BOAT_INTERIOR[2] + .004]
    inside.sort(key=lambda k: -pts[k][2]); excess = inside[:max(0, len(inside) - target_count)]
    local = np.asarray(seed_jar_grains(len(excess) + 30, liquid.spacing))[30:]      # second layer and up, clear of grains left in the jar
    new = pts.copy(); new[excess] = local @ jar[:3, :3].T + jar[:3, 3]
    liquid.grains.GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*map(float, q)) for q in new]))
    liquid.grains.GetVelocitiesAttr().Set(Vt.Vec3fArray([Gf.Vec3f(0, 0, 0)] * len(new)))
    labels[0].text = f'Correction: {len(excess)} excess grains returned to the salt container (spatula step, modeled)'
    await c.frames_wait(120)
    g = grains(); after = update_scale(g)
    entry = {'id': action['id'], 'skill': 'weigh', 'description': describe(action),
             'reading_after_pour_g': before, 'excess_grains_returned': len(excess), 'reading_g': after,
             'grains_in_container': g['counts']['in_container'], 'target_g': action['mass_g'],
             'error_fraction': abs(after - action['mass_g']) / action['mass_g'],
             'note': 'Pour overshot (grains avalanched once the tilt passed the sliding angle); excess returned to the salt container by a labeled, scripted correction standing in for a spatula.'}
    report['steps'].append(entry); report['weighed_g'] = after; report['weigh_correction'] = entry
    report['completed_actions'] += 1
    c.log('weigh_corrected', **{k: v for k, v in entry.items() if k != 'note'})
    if g['counts']['in_container'] != target_count: raise RuntimeError(f"Correction left {g['counts']['in_container']} grains, wanted {target_count}")


def start_sequence(plan_path=None):
    old = getattr(builtins, '_phase1_run_task', None)
    if old and not old.done():
        print('A run is already active; stop it first.'); return
    builtins._phase1_run_task = asyncio.ensure_future(run_sequence(plan_path))
    print('Starting the three-table NaCl sequence.')


def start_part2(start_index=14, start_grams=.5875, plan_path=None):
    old = getattr(builtins, '_phase1_run_task', None)
    if old and not old.done():
        print('A run is already active.'); return
    builtins._phase1_run_task = asyncio.ensure_future(run_sequence(plan_path, start_index=start_index, start_grams=start_grams))


def resume_sequence(plan_path=None):
    old = getattr(builtins, '_phase1_run_task', None)
    if old and not old.done():
        print('A run is already active.'); return
    builtins._phase1_run_task = asyncio.ensure_future(run_sequence(plan_path, resume=True))
