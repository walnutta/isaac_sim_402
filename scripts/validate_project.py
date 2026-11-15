"""Offline structure, support geometry and symbolic execution checks."""
import json
import math
from pathlib import Path
from mock_execute import execute
ROOT = Path(__file__).resolve().parents[1]
def load(path): return json.loads((ROOT/path).read_text(encoding='utf-8'))
def check(ok, message):
    if not ok: raise ValueError(message)
def validate():
    lay = load('configs/lab_layout.json'); plan = load('plans/nacl_plan.json'); robot = load('configs/robot_start.json')
    objects = {o['id']:o for o in lay['objects']}
    check(len(objects) == len(lay['objects']), 'duplicate objects')
    check(len({a['id'] for a in plan['actions']}) == len(plan['actions']), 'duplicate actions')
    check(len({a['id'] for a in lay['areas']}) == 4, 'expected four areas')
    check(math.isclose(lay['area_m2'],lay['dimensions_m']['x']*lay['dimensions_m']['y']) and 140 <= lay['area_m2'] <= 185, 'invalid area')
    check(robot['position_m'] == lay['waypoints']['robot_start']['xyz'] and robot['orientation']['yaw_deg'] == lay['waypoints']['robot_start']['yaw_deg'], 'start mismatch')
    check(set(objects) <= {o['id'] for o in load('assets/asset_manifest.json')}, 'manifest incomplete')
    def supported(position, size, support):
        s = objects[support]; top = s.get('shelf_top_m',s['position'][2]+s['size'][2]/2)
        check(abs(position[2]-size[2]/2-top) < 1e-6, f'unsupported height on {support}')
        check(all(abs(position[i]-s['position'][i])+size[i]/2 <= s['size'][i]/2+1e-6 for i in (0,1)), f'overhang on {support}')
    for o in objects.values():
        check(len(o['position']) == len(o['size']) == 3 and all(math.isfinite(x) for x in o['position']+o['size']) and all(x>0 for x in o['size']), 'invalid geometry')
        check(o['area'] in {a['id'] for a in lay['areas']}, 'unknown area')
        for i,axis in enumerate(('x','y')):
            lo,hi = lay['bounds_m'][axis]
            check(lo+.1 <= o['position'][i]-o['size'][i]/2 and o['position'][i]+o['size'][i]/2 <= hi-.1, 'object outside room')
        if 'support' in o: supported(o['position'],o['size'],o['support'])
    for slot in lay['placement_slots'].values():
        check(slot['station'] in lay['waypoints'], 'unknown slot station')
        supported(slot['position'],objects[slot['object']]['size'],slot['support'])
    result = execute(lay,plan); check(result['success'],str(result))
    print(f'PASS: geometry and {len(plan["actions"])} symbolic actions; physics NOT validated')
if __name__ == '__main__':
    try: validate()
    except (ValueError,KeyError,TypeError) as exc: print(f'FAIL: {exc}'); raise SystemExit(1)
