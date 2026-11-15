"""Offline JSON checks; uses only Python standard library."""
from pathlib import Path
import json, sys
ROOT = Path(__file__).resolve().parents[1]
def load(name):return json.loads((ROOT / name).read_text(encoding='utf-8'))
def validate():
    lay=load('configs/lab_layout.json'); pose=load('configs/robot_start.json'); plan=load('plans/nacl_plan.json')
    assert 140 <= lay['area_m2'] <= 185, 'Floor area outside assignment range'
    assert len(lay['areas']) >= 4, 'Missing functional areas'
    names={o['id'] for o in lay['objects']}; waypoints=set(lay['waypoints'])
    skills={'navigate','pick','place','weigh','transfer','measure','pour','stir','verify_solution','dispose','rinse','return'}
    assert pose['position_m']==lay['waypoints']['robot_start']['xyz']
    ids=set()
    for a in plan['actions']:
        assert a['id'] not in ids, a['id']; ids.add(a['id'])
        assert a['skill'] in skills, a
        if 'target' in a:assert a['target'] in waypoints, a
        if 'object' in a:assert a['object'] in names, a
        for k in ('destination','container','tool'):
            if k in a: assert a[k] in names or a[k] in waypoints, a
    assert plan['actions'][-1]['target']=='robot_start'
    assert any(a['skill']=='dispose' for a in plan['actions'])
    assert any(a['skill']=='rinse' for a in plan['actions'])
    print(f'PASS: 4 areas; {len(names)} objects; {len(plan["actions"])} actions; initial pose matches map')
if __name__=='__main__':
    try: validate()
    except (AssertionError,KeyError,ValueError) as exc: print(f'FAIL: {exc}', file=sys.stderr); sys.exit(1)
