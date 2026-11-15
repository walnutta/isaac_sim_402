"""Symbolic state checks only; no robot or physics validation."""
import json
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
FIELDS = {'navigate':['target'], 'pick':['object'], 'place':['object','target','slot'], 'return':['object'], 'dispose':['object'], 'tare':['object','container'], 'weigh':['object','container','mass_g'], 'transfer':['object','destination'], 'measure':['object','tool','volume_ml'], 'pour':['object','destination'], 'stir':['object','destination'], 'adjust_volume':['object','destination','volume_ml'], 'verify_solution':['object','volume_ml','molarity_mol_l'], 'record_result':['object'], 'discard_solution':['object'], 'rinse':['object']}
def execute(layout, plan):
    objects = {o['id']:o for o in layout['objects']}
    homes = {k:o.get('initial_station') for k,o in objects.items()}
    locations = dict(homes); slots = {}; held = None; station = 'robot_start'
    salt = {k:0.0 for k in objects}; volume = dict(salt); dirty = set()
    tared = mixed = verified = recorded = False
    completed = 0
    def check(ok, message):
        if not ok: raise ValueError(message)
    def local(obj):
        check(obj in objects and (locations[obj] == station or held == obj), f'{obj} unavailable at {station}')
    for a in plan['actions']:
        try:
            skill = a['skill']; obj = a.get('object')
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
                elif skill == 'record_result': check(verified and obj == 'beaker', 'verify before recording'); recorded = True
                elif skill == 'discard_solution':
                    check(station == 'sink_station' and held == obj and obj == 'beaker' and recorded, 'record before symbolic sink disposal')
                    salt[obj] = volume[obj] = 0; verified = False
                elif skill == 'rinse':
                    check(station == 'sink_station' and held == obj and salt[obj] == volume[obj] == 0, 'empty vessel at sink before rinse'); dirty.discard(obj)
            completed += 1
        except (ValueError, KeyError, TypeError) as exc:
            return {'success':False, 'completed_actions':completed, 'error':f'{a.get("id", "?")}: {exc}'}
    success = recorded and held is None and station == 'robot_start'
    success = success and all(locations[k] == ('disposed' if k == 'weigh_boat' else homes[k]) and (k == 'weigh_boat' or k not in dirty) for k,o in objects.items() if o.get('portable'))
    return {'mode':'SYMBOLIC ONLY','success':success,'completed_actions':completed,'result_recorded':recorded,'object_locations':locations}
if __name__ == '__main__':
    result = execute(json.loads((ROOT/'configs/lab_layout.json').read_text()), json.loads((ROOT/'plans/nacl_plan.json').read_text()))
    print(json.dumps(result,indent=2)); raise SystemExit(0 if result['success'] else 1)
