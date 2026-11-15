"""Dry-run task executor; does not connect to Isaac Sim or operate a robot."""
import json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
plan=json.loads((ROOT/'plans/nacl_plan.json').read_text())
layout=json.loads((ROOT/'configs/lab_layout.json').read_text())
location='robot_start'; carried=None; completed=0; failures=[]
# Deliberately limited: checks navigational ordering and one-item carrying only.
for action in plan['actions']:
    skill=action['skill']; obj=action.get('object')
    if skill=='navigate':location=action['target']
    elif skill=='pick':
        if carried is not None:failures.append(f'{action["id"]}: hands occupied by {carried}')
        else:carried=obj
    elif skill in ('place','return','dispose'):
        if carried != obj:
            # The weigh boat is taken from the balance during later cleanup.
            failures.append(f'{action["id"]}: expected to carry {obj}, found {carried}')
        else:carried=None
    # All other steps are symbolic success stubs; not verified physics.
    completed+=1
print(json.dumps({'mode':'SYMBOLIC ONLY','total_actions':len(plan['actions']), 'processed_actions':completed,'carried_at_end':carried,'last_waypoint':location,'precondition_issues':failures},indent=2))
