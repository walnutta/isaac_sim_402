"""Structured action contracts and dispatch; no MLLM-generated Python execution."""

CONTRACTS = {
    'navigate': ('target',), 'pick': ('object',), 'place': ('object','target'),
    'weigh': ('object','container','mass_g'), 'measure': ('object','tool','volume_ml'),
    'pour': ('object','destination'), 'stir': ('object','destination'),
    'dispose': ('object',), 'clean': ('object',),
    'tare': ('object','container'), 'transfer': ('object','destination'),
    'adjust_volume': ('object','destination','volume_ml'),
    'verify_solution': ('object','volume_ml','molarity_mol_l'),
    'record_result': ('object',), 'discard_solution': ('object',),
    'rinse': ('object',), 'return': ('object',),
}
PHYSICAL_SKILLS={'navigate','pick','place'}
COLLECTION_OBJECTS={'beaker','graduated_cylinder'}

class UnsupportedPhysicalSkill(ValueError): pass

def validate_physical_plan(plan):
    actions=plan.get('actions')
    if not isinstance(actions,list) or not actions: raise ValueError('Plan needs a nonempty actions list')
    ids=[a.get('id') for a in actions if isinstance(a,dict)]
    if len(ids)!=len(actions) or None in ids or len(set(ids))!=len(ids): raise ValueError('Action IDs must be present and unique')
    for action in actions:
        if set(action)-{'id','skill','target','object'}: raise ValueError('Unexpected action fields in physical collection plan')
        skill=action.get('skill')
        if skill not in CONTRACTS: raise ValueError(f'Unknown skill {skill}')
        if any(key not in action for key in CONTRACTS[skill]): raise ValueError(f'Missing fields for {skill}')
        if skill not in PHYSICAL_SKILLS: raise UnsupportedPhysicalSkill(f'{skill} is not physically implemented; use the offline symbolic model separately')
        target=action.get('target')
        if skill=='navigate' and target not in {'glassware_cabinet','workbench','robot_start'}: raise ValueError('Unsupported physical station')
        obj=action.get('object')
        if target!='robot_start' and obj not in COLLECTION_OBJECTS: raise UnsupportedPhysicalSkill(f'Physical handling not implemented for {obj}')
        if skill=='place' and target!='workbench': raise UnsupportedPhysicalSkill('Physical placement currently supports the workbench only')
    # Enforce the supported collection sequence, including carried-object and station state.
    station='robot_start'; held=None
    locations={name:'glassware_cabinet' for name in COLLECTION_OBJECTS}
    for action in actions:
        skill=action['skill']; obj=action.get('object'); target=action.get('target')
        if skill=='navigate':
            if target=='workbench' and held!=obj: raise ValueError('Navigate to placement pose while holding the specified object')
            if target=='glassware_cabinet' and held is not None: raise ValueError('Release held object before fetching another')
            if target=='robot_start' and held is not None: raise ValueError('Return to start with empty hand')
            station=target
        elif skill=='pick':
            if held is not None or station!=locations[obj]: raise ValueError('Pick precondition failed')
            held=obj; locations[obj]='held'
        elif skill=='place':
            if held!=obj or station!=target: raise ValueError('Place precondition failed')
            locations[obj]=target; held=None
    if held is not None: raise ValueError('Plan ends with an object still held')
    if any(locations[name]!='workbench' for name in COLLECTION_OBJECTS): raise ValueError('Collection plan must place both vessels at the workbench')
    return actions

class SkillExecutor:
    def __init__(self,controller): self.controller=controller
    async def execute(self,action):
        skill=action['skill']; obj=action.get('object')
        if skill=='navigate':
            if action['target']=='glassware_cabinet': await self.controller.go_to_cabinet(obj)
            elif action['target']=='workbench': await self.controller.transport_to_workbench(obj)
            else: await self.controller.navigate(-3.5,-3.2,-90)
        elif skill=='pick': await self.controller.pick(obj)
        elif skill=='place': await self.controller.place(obj)
        else: raise UnsupportedPhysicalSkill(skill)

    async def execute_plan(self,plan):
        actions=validate_physical_plan(plan) # Reject unsupported plans before any movement.
        for action in actions:
            await self.execute(action)
            self.controller.log('action_success',action_id=action['id'],skill=action['skill'])

def capabilities(scope='collection'):
    physical=PHYSICAL_SKILLS if scope=='collection' else {'navigate','pick','place','return','dispose'}
    objects=COLLECTION_OBJECTS if scope=='collection' else COLLECTION_OBJECTS|{'stirring_rod','nacl_bottle','water_bottle','weigh_boat'}
    return {name:{'physical':name in physical,
                   'status':'implemented; live validation required' if name in physical else 'analytical only',
                   'objects':sorted(objects) if name in physical else []}
            for name in CONTRACTS}


import math
FIELDS = {'navigate':['target'], 'pick':['object'], 'place':['object','target','slot'], 'return':['object'], 'dispose':['object'], 'tare':['object','container'], 'weigh':['object','container','mass_g'], 'transfer':['object','destination'], 'measure':['object','tool','volume_ml'], 'pour':['object','destination'], 'stir':['object','destination'], 'adjust_volume':['object','destination','volume_ml'], 'verify_solution':['object','volume_ml','molarity_mol_l'], 'record_result':['object'], 'discard_solution':['object'], 'rinse':['object']}
FIELDS['clean']=['object']

def simulate_protocol(layout, plan, require_complete=True):
    actions=plan.get('actions')
    if not isinstance(actions,list): return {'success':False,'error':'actions must be a list','completed_actions':0}
    ids=[a.get('id') for a in actions if isinstance(a,dict)]
    if len(ids)!=len(actions) or any(not isinstance(i,str) or not i for i in ids) or len(ids)!=len(set(ids)):
        return {'success':False,'error':'unique nonempty action IDs required','completed_actions':0}
    objects = {o['id']:o for o in layout['objects']}
    homes = {k:o.get('initial_station') for k,o in objects.items()}
    locations = dict(homes); slots = {}; held = None; station = 'robot_start'
    salt = {k:0.0 for k in objects}; volume = dict(salt); dirty = set()
    tared = mixed = verified = recorded = False
    completed = 0; measurement = None
    def check(ok, message):
        if not ok: raise ValueError(message)
    def local(obj):
        check(obj in objects and (locations[obj] == station or held == obj), f'{obj} unavailable at {station}')
    for a in plan['actions']:
        try:
            skill = a['skill']; obj = a.get('object')
            for key in ('mass_g','volume_ml','molarity_mol_l'):
                if key in a: check(isinstance(a[key],(float,int)) and not isinstance(a[key],bool) and math.isfinite(a[key]) and a[key]>0, 'invalid numeric quantity')
            check(not (set(a)-({'id','skill'}|set(FIELDS.get(skill,[])))), 'unexpected action fields')
            check(skill in FIELDS, 'unknown skill')
            check(all(k in a for k in FIELDS[skill]), 'missing skill fields')
            if skill == 'navigate':
                check(a['target'] in layout['waypoints'], 'unknown waypoint'); station = a['target']
            else:
                local(obj)
                if skill == 'pick':
                    check(held is None and objects[obj].get('portable'), 'hand occupied or object fixed')
                    held = obj; locations[obj] = 'held'; slots.pop(obj, None)
                elif skill in ('place','return','dispose'):
                    check(held == obj, 'object must be held')
                    if skill == 'place':
                        slot = layout['placement_slots'][a['slot']]
                        check(slot['station'] == station == a['target'] and slot['object'] == obj and a['slot'] not in slots.values(), 'invalid or occupied slot')
                        slots[obj] = a['slot']
                    elif skill == 'return': check(station == homes[obj] and obj not in dirty, 'wrong home or dirty object')
                    else: check(station == 'waste_bin' and obj == 'weigh_boat' and salt[obj] == 0, 'invalid disposal')
                    locations[obj] = 'disposed' if skill == 'dispose' else station; held = None
                elif skill == 'tare':
                    local(a['container']); check(obj == 'balance' and station == 'balance_station' and slots.get(a['container']) == 'balance_pan', 'invalid tare setup'); tared = True
                elif skill == 'weigh':
                    local(a['container']); check(held is None and obj == 'nacl_bottle' and station == 'balance_station' and tared and slots.get(a['container']) == 'balance_pan' and a['mass_g'] > 0, 'invalid weighing setup')
                    salt[a['container']] += a['mass_g']; dirty.add(a['container']); tared = False
                elif skill in ('transfer','pour'):
                    dest = a['destination']; local(dest)
                    check(held is None and dest == 'beaker' and obj == ('weigh_boat' if skill == 'transfer' else 'graduated_cylinder'), 'unsupported transfer')
                    salt[dest] += salt[obj]; volume[dest] += volume[obj]; salt[obj] = volume[obj] = 0
                    dirty.update([obj,dest]); mixed = verified = False
                elif skill == 'measure':
                    tool = a['tool']; local(tool)
                    check(held is None and obj == 'water_bottle' and tool == 'graduated_cylinder' and 0 < a['volume_ml'] <= 100 and volume[tool] == 0, 'invalid measurement')
                    volume[tool] = a['volume_ml']; dirty.add(tool)
                elif skill == 'stir':
                    local(a['destination']); check(held is None and obj == 'stirring_rod' and a['destination'] == 'beaker' and volume['beaker'] > 0, 'invalid stir')
                    mixed = True; dirty.add(obj)
                elif skill == 'adjust_volume':
                    local(a['destination']); check(held is None and obj == 'water_bottle' and a['destination'] == 'beaker' and mixed and a['volume_ml'] >= volume['beaker'] > 0, 'invalid final-volume adjustment')
                    volume['beaker'] = a['volume_ml']; mixed = verified = False
                elif skill == 'verify_solution':
                    check(obj == 'beaker' and mixed and volume[obj] > 0, 'solution not mixed')
                    check(abs(volume[obj] - a['volume_ml']) < .01 and abs(salt[obj]/58.44/(volume[obj]/1000) - a['molarity_mol_l']) < 1e-6, 'incorrect solution')
                    verified = True
                elif skill == 'record_result':
                    check(verified and obj == 'beaker', 'verify before recording'); recorded = True
                    measurement={'salt_mass_g':salt[obj],'final_solution_volume_ml':volume[obj],'molarity_mol_l':salt[obj]/58.44/(volume[obj]/1000),'method':'analytical bookkeeping; no fluid/granular sensor simulation'}
                elif skill == 'discard_solution':
                    check(station == 'sink_station' and held == obj and obj == 'beaker' and recorded, 'record before symbolic sink disposal')
                    salt[obj] = volume[obj] = 0; verified = False
                elif skill in ('rinse','clean'):
                    check(station == 'sink_station' and held == obj and salt[obj] == volume[obj] == 0, 'empty vessel at sink before rinse'); dirty.discard(obj)
            completed += 1
        except (ValueError, KeyError, TypeError) as exc:
            return {'success':False, 'completed_actions':completed, 'error':f'{a.get("id", "?")}: {exc}'}
    success = recorded and held is None and station == 'robot_start'
    success = success and all(locations[k] == ('disposed' if k == 'weigh_boat' else homes[k]) and (k == 'weigh_boat' or k not in dirty) for k,o in objects.items() if o.get('portable'))
    return {'mode':'ANALYTICAL STATE MODEL','success':success if require_complete else True,'completed_actions':completed,'result_recorded':recorded,'object_locations':locations,'held':held,'station':station,'salt_g':salt,'volume_ml':volume,'dirty':sorted(dirty),'mixed':mixed,'measurement':measurement}


def plan_base_route(start, goal, obstacles, clearance=.54, resolution=.2):
    """A* in the lab plane; validate every edge, including exact endpoints."""
    import heapq
    def free(point):
        x,y=point
        return -5.3<x<5.3 and -5.8<y<5.8 and not any(a-clearance<x<b+clearance and c-clearance<y<d+clearance for a,b,c,d in obstacles)
    def edge(a,b):
        n=max(2,int(math.dist(a,b)/.04)+1)
        return all(free((a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n)) for i in range(n+1))
    start=tuple(start); goal=tuple(goal)
    if not free(start) or not free(goal): raise ValueError(f'Base endpoint inside obstacle: {start}, {goal}')
    if edge(start,goal): return [goal]
    snap=lambda p:(round(p[0]/resolution),round(p[1]/resolution))
    coord=lambda p:(p[0]*resolution,p[1]*resolution)
    source=snap(start); target=snap(goal)
    if not edge(start,coord(source)) or not edge(coord(target),goal): raise ValueError('No clear connection to route grid')
    queue=[(0,source)]; cost={source:0}; previous={}
    while queue:
        _,node=heapq.heappop(queue)
        if node==target: break
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            nxt=(node[0]+dx,node[1]+dy)
            if not edge(coord(node),coord(nxt)): continue
            score=cost[node]+math.hypot(dx,dy)
            if score<cost.get(nxt,float('inf')):
                cost[nxt]=score; previous[nxt]=node
                heapq.heappush(queue,(score+math.dist(nxt,target),nxt))
    if target not in cost: raise ValueError('No collision-clear base route')
    nodes=[target]
    while nodes[-1]!=source: nodes.append(previous[nodes[-1]])
    points=[start]+[coord(n) for n in reversed(nodes)]+[goal]
    route=[]; index=0
    while index<len(points)-1:
        last=len(points)-1
        while last>index+1 and not edge(points[index],points[last]): last-=1
        route.append(points[last]); index=last
    return route


# Pure-Python geometry checks: no Isaac Sim dependency and no claim of fluid physics.
def _dot(a,b): return sum(x*y for x,y in zip(a,b))
def _sub(a,b): return tuple(x-y for x,y in zip(a,b))
def _cross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
def _unit(a):
    length=math.sqrt(_dot(a,a))
    if length<1e-12: raise ValueError('Zero geometry axis')
    return tuple(x/length for x in a)
def transform_point(pose,point):
    return tuple(sum(pose[i][j]*point[j] for j in range(3))+pose[i][3] for i in range(3))
def _pose_axes(pose): return tuple(_unit(tuple(pose[i][j] for i in range(3))) for j in range(3))

POUR_GEOMETRY={
    'beaker':{'top_m':.075,'radius_m':.027,'outlet_radius_m':.03},
    'graduated_cylinder':{'top_m':.075,'radius_m':.022,'outlet_radius_m':.024},
    'nacl_bottle':{'top_m':.1,'radius_m':.014,'outlet_radius_m':.014},
    'water_bottle':{'top_m':.1,'radius_m':.014,'outlet_radius_m':.014},
    'weigh_boat':{'top_m':.0125,'half_opening_m':(.023,.023),'half_outlet_m':(.025,.025)},
    'waste_tub':{'top_m':.05,'half_opening_m':(.094,.074)},
    'salt_jar':{'top_m':.035,'radius_m':.022,'outlet_radius_m':.025},
}

def pour_outlet_local(pose,geometry):
    """Lowest rim edge under gravity; bottle outlets use the uncapped neck rim."""
    axes=_pose_axes(pose)
    down=(-axes[0][2],-axes[1][2])
    length=math.hypot(*down)
    if length<1e-8: return (0.,0.,geometry['top_m'])
    if 'half_outlet_m' in geometry:
        index=0 if abs(down[0])>=abs(down[1]) else 1
        xy=[0.,0.]; xy[index]=math.copysign(geometry['half_outlet_m'][index],down[index])
    else:
        xy=[geometry['outlet_radius_m']*v/length for v in down]
    return (*xy,geometry['top_m'])

def check_pour_alignment(source_pose,receiver_pose,source_geometry,receiver_geometry,
                         stream_radius_m=.003,margin_m=.003,min_tilt_deg=55,max_tilt_deg=80):
    """Vertical virtual-stream footprint vs aperture, not evidence of real liquid capture."""
    values=[x for pose in (source_pose,receiver_pose) for row in pose for x in row]
    if len(values)!=32 or not all(math.isfinite(x) for x in values): raise ValueError('Invalid vessel pose')
    if not all(math.isfinite(x) and x>=0 for x in (stream_radius_m,margin_m)):
        raise ValueError('Invalid stream geometry')
    source_axes=_pose_axes(source_pose); axes=_pose_axes(receiver_pose)
    outlet=transform_point(source_pose,pour_outlet_local(source_pose,source_geometry))
    rim=transform_point(receiver_pose,(0,0,receiver_geometry['top_m']))
    normal=axes[2]
    source_tilt=math.degrees(math.acos(max(-1.,min(1.,source_axes[2][2]))))
    receiver_tilt=math.degrees(math.acos(max(-1.,min(1.,normal[2]))))
    reasons=[]
    result={'aligned':False,'outlet_world_m':list(outlet),'receiver_rim_world_m':list(rim),
            'source_tilt_deg':source_tilt,'receiver_tilt_deg':receiver_tilt,
            'stream_radius_assumption_m':stream_radius_m,'safety_margin_m':margin_m,
            'physical_spill_validated':False,'model':'vertical virtual stream, zero horizontal velocity'}
    if receiver_tilt>5: reasons.append('receiver_not_upright')
    if not min_tilt_deg<=source_tilt<=max_tilt_deg: reasons.append('source_tilt_outside_transfer_range')
    if normal[2]<=1e-6:
        result['reasons']=reasons+['receiver_has_no_upward_opening'];return result
    distance=_dot(_sub(outlet,rim),normal)/normal[2]
    result['vertical_drop_m']=distance
    if not .015<=distance<=.3: reasons.append('outlet_not_safely_above_rim')
    hit=(outlet[0],outlet[1],outlet[2]-distance)
    relative=_sub(hit,rim);xy=(_dot(relative,axes[0]),_dot(relative,axes[1]))
    extra=stream_radius_m+margin_m
    if 'radius_m' in receiver_geometry:
        clearance=receiver_geometry['radius_m']-math.hypot(*xy)-extra
    else:
        clearance=min(receiver_geometry['half_opening_m'][i]-abs(xy[i])-extra for i in range(2))
    result.update(landing_world_m=list(hit) if distance>0 else None,
                  aperture_plane_projection_world_m=list(hit),landing_local_xy_m=list(xy),aperture_clearance_m=clearance)
    if clearance<0: reasons.append('virtual_stream_misses_opening_or_margin')
    result['reasons']=reasons;result['aligned']=not reasons
    return result

def boxes_overlap(a,b,clearance_m=0.):
    """Conservative OBB separating-axis test, including requested shape clearance."""
    if not math.isfinite(clearance_m) or clearance_m<0: raise ValueError('Invalid collision clearance')
    delta=_sub(b['center'],a['center'])
    if 'aabb_half' in a and 'aabb_half' in b:
        if any(abs(delta[i])>a['aabb_half'][i]+b['aabb_half'][i]+clearance_m for i in range(3)):
            return False
    axes=list(a['axes'])+list(b['axes'])
    axes += [_cross(x,y) for x in a['axes'] for y in b['axes']]
    for axis in axes:
        length=math.sqrt(_dot(axis,axis))
        if length<1e-8: continue
        axis=tuple(v/length for v in axis)
        ra=sum(a['half'][i]*abs(_dot(a['axes'][i],axis)) for i in range(3))
        rb=sum(b['half'][i]*abs(_dot(b['axes'][i],axis)) for i in range(3))
        if abs(_dot(delta,axis))>ra+rb+clearance_m: return False
    return True
