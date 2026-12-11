"""Generate the NaCl experiment plan with a multimodal LLM (Claude) and measure plan quality.

Sends scene screenshots, the object/station list and the robot skills to Claude, which returns an
experiment instruction plus a structured action sequence. Each plan is checked step by step with
lab_runtime.skills.simulate_protocol (the same precondition model the Isaac Sim executor uses).
When an action is infeasible, the error goes back to the model for a corrected plan.

Everything is saved separately under results/mllm/<run>/ so the raw output, every repair and the
final plan can be compared:
  request.json, raw_plan.json, repair_<n>.json, final_plan.json, instruction.md, metrics.json

Credentials: reads NACL_PLANNER_API_KEY (a Claude Console API key). Use --response-file to replay a
saved model response offline.
"""
import argparse
import base64
import datetime
import difflib
import json
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from lab_runtime.skills import FIELDS, simulate_protocol  # noqa: E402
from lab_runtime import sequence as seq  # noqa: E402  (three-table sequence vocabulary)

MODEL = 'claude-opus-5-5'
SKILL_RULES = {
    'navigate': 'drive the base to station `target`.',
    'pick': 'pick `object`; hand must be empty and the object at the current station.',
    'place': 'put the held `object` in slot `slot` of station `target` (the current station); the slot must be free and made for that object.',
    'return': 'put the held `object` back at its initial station (must be the current station); the object must be clean.',
    'dispose': 'throw the held `object` in the waste bin; only the emptied weigh_boat, at waste_bin.',
    'tare': 'zero the balance: `object` = balance, `container` = the weigh_boat already placed in balance_pan; at balance_station.',
    'weigh': 'dispense `mass_g` of salt from `object` = nacl_bottle (placed at balance_station, hand empty) into the tared `container` on the balance pan.',
    'transfer': 'tip the salt from `object` = weigh_boat into `destination` = beaker; hand empty, both at the current station.',
    'measure': 'fill `tool` = graduated_cylinder with `volume_ml` (at most 100) of water from `object` = water_bottle; hand empty, both at the current station, cylinder empty.',
    'pour': 'pour `object` = graduated_cylinder into `destination` = beaker; hand empty, both at the current station.',
    'stir': 'stir `destination` = beaker with `object` = stirring_rod; hand empty, both at the current station, beaker contains liquid.',
    'adjust_volume': 'top `destination` = beaker up to `volume_ml` with `object` = water_bottle; only after stirring; hand empty, both at the current station.',
    'verify_solution': 'check `object` = beaker holds `volume_ml` at `molarity_mol_l`; the solution must have been stirred after the last water addition.',
    'record_result': 'record the verified result for `object` = beaker.',
    'discard_solution': 'empty the held `object` = beaker into the sink; at sink_station, only after record_result.',
    'rinse': 'rinse the held, empty `object` at sink_station so it is clean.',
    'clean': 'same as rinse.',
}
NUMERIC = {'mass_g', 'volume_ml', 'molarity_mol_l'}
SEQUENCE_RULES = {
    'navigate': 'drive the base to station `target`.',
    'pick': 'pick up `object` at the current station; hand must be empty.',
    'place': 'put the held `object` into `slot` (a slot of the current station made for that object).',
    'tare': 'zero the scale: `object` = scale, `container` = weigh_container already in scale_pan; hand empty, at table_a.',
    'weigh': 'holding `object` = salt_container at table_a, pour slowly into the tared `container` = weigh_container until the scale reads `mass_g` (0.5844).',
    'pour': 'pour the held `object` into `destination`: water_beaker -> cylinder or weigh_container -> cylinder at table_a (water first, then salt); cylinder -> dump_tank at table_c after stirring.',
    'stir': 'holding `object` = stirring_rod at table_a, stir `destination` = cylinder with `cycles` straight back-and-forth strokes (4).',
}


# Pre-weighed scenario (user, 2026-12-11): the salt waits weighed on the tared scale; the task ends
# once the solution is stirred and the rod is back on its rest. No salt container, tare or weigh.
SEQ_SCENARIO = 'full'
PREWEIGHED_RULES = {**{k: v for k, v in SEQUENCE_RULES.items() if k not in ('tare', 'weigh')},
                    'pour': 'pour the held `object` into `destination`: water_beaker -> cylinder or weigh_container -> cylinder at table_a (water first, then salt).'}


def sequence_prompt():
    pre = SEQ_SCENARIO == 'preweighed'
    rules = PREWEIGHED_RULES if pre else SEQUENCE_RULES
    skills = '\n'.join(f'- {n}({", ".join(seq.FIELDS[n])}): {rules[n]}' for n in seq.FIELDS if n in rules)
    unused = ('salt_container', 'A_salt_spot', 'sink_basin') if pre else ()
    slots = '\n'.join(f'- {k}: at {st}, for {o}' for k, (st, o) in seq.SLOTS.items() if k not in unused)
    template = 'agent/sequence_prompt_preweighed.md' if pre else 'agent/sequence_prompt.md'
    return ((ROOT / template).read_text().replace('{skills_table}', skills)
            .replace('{objects}', ', '.join(o for o in seq.OBJECTS if o not in unused)).replace('{stations}', ', '.join(seq.STATIONS))
            .replace('{slots_table}', slots))


def sequence_schema():
    ids = sorted(seq.OBJECTS)
    action = {'type': 'object', 'additionalProperties': False, 'required': ['id', 'skill'], 'properties': {
        'id': {'type': 'string'}, 'skill': {'type': 'string', 'enum': sorted(seq.FIELDS)},
        'object': {'type': 'string', 'enum': ids}, 'target': {'type': 'string', 'enum': list(seq.STATIONS)},
        'slot': {'type': 'string', 'enum': sorted(seq.SLOTS)}, 'container': {'type': 'string', 'enum': ids},
        'destination': {'type': 'string', 'enum': ids}, 'mass_g': {'type': 'number'}, 'cycles': {'type': 'integer'}}}
    schema = output_schema({'objects': [], 'waypoints': {}, 'placement_slots': {}})
    schema['properties']['actions']['items'] = action
    return schema


def load_inputs():
    layout = json.loads((ROOT / 'configs/lab_layout.json').read_text())
    start = json.loads((ROOT / 'configs/robot_start.json').read_text())
    return layout, start


def system_prompt(layout, start):
    skills = '\n'.join(f'- {name}({", ".join(FIELDS[name])}): {SKILL_RULES[name]}' for name in FIELDS)
    objects = '\n'.join(
        f'- {o["id"]} ({o["kind"]}): ' + (f'portable, initial_station={o["initial_station"]}' if o.get('portable') else 'fixed')
        for o in layout['objects'])
    slots = '\n'.join(f'- {k}: station={v["station"]}, for {v["object"]}' for k, v in layout['placement_slots'].items())
    pose = f'waypoint robot_start, x={start["position_m"][0]} m, y={start["position_m"][1]} m, yaw={start["orientation"]["yaw_deg"]} deg, in front of the workbench'
    template = (ROOT / 'agent/planner_prompt.md').read_text()
    return (template.replace('{skills_table}', skills).replace('{objects_table}', objects)
            .replace('{waypoints}', ', '.join(layout['waypoints'])).replace('{slots_table}', slots)
            .replace('{start_pose}', pose))


def output_schema(layout):
    """Flat action object: every field optional, names restricted to the scene's ids. (A per-skill
    anyOf with exact field sets exceeded the API's structured-output grammar limit.) Which fields a
    skill takes is stated in the prompt and enforced by the step-by-step check."""
    ids = sorted({o['id'] for o in layout['objects']})
    action = {'type': 'object', 'additionalProperties': False, 'required': ['id', 'skill'], 'properties': {
        # Order matters: constrained decoding emits properties in schema order, and every skill's
        # fields follow object, target, slot, container, tool, destination, numbers. With target
        # listed first, `place` could not write target after object and the output derailed.
        'id': {'type': 'string'}, 'skill': {'type': 'string', 'enum': sorted(FIELDS)},
        'object': {'type': 'string', 'enum': ids},
        'target': {'type': 'string', 'enum': sorted(layout['waypoints'])},
        'slot': {'type': 'string', 'enum': sorted(layout['placement_slots'])},
        'container': {'type': 'string', 'enum': ids},
        'tool': {'type': 'string', 'enum': ids}, 'destination': {'type': 'string', 'enum': ids},
        'mass_g': {'type': 'number'}, 'volume_ml': {'type': 'number'}, 'molarity_mol_l': {'type': 'number'}}}
    strings = {'type': 'array', 'items': {'type': 'string'}}
    return {'type': 'object', 'additionalProperties': False,
            'required': ['experiment_instruction', 'initial_robot_pose', 'actions', 'assumptions'],
            'properties': {
                'experiment_instruction': {'type': 'object', 'additionalProperties': False,
                                           'required': ['title', 'materials', 'steps', 'safety_notes'],
                                           'properties': {'title': {'type': 'string'}, 'materials': strings,
                                                          'steps': strings, 'safety_notes': strings}},
                'initial_robot_pose': {'type': 'object', 'additionalProperties': False,
                                       'required': ['waypoint', 'x_m', 'y_m', 'yaw_deg'],
                                       'properties': {'waypoint': {'type': 'string'}, 'x_m': {'type': 'number'},
                                                      'y_m': {'type': 'number'}, 'yaw_deg': {'type': 'number'}}},
                'actions': {'type': 'array', 'items': action},
                'assumptions': strings}}


def clean_actions(actions):
    """Drop empty optional fields the model may emit, so exact-field validation is fair."""
    return [{k: v for k, v in a.items() if v not in (None, '')} for a in actions]


def signature(action):
    return json.dumps({k: (round(v, 6) if k in NUMERIC else v) for k, v in action.items() if k != 'id'}, sort_keys=True)


def plan_quality(raw_actions, final_actions):
    """Share of the model's original actions kept unchanged (same order) in the final executable plan."""
    raw = [signature(a) for a in raw_actions]
    final = [signature(a) for a in final_actions]
    matcher = difflib.SequenceMatcher(None, raw, final, autojunk=False)
    kept = sum(block.size for block in matcher.get_matching_blocks())
    edits = {'replaced': 0, 'deleted': 0, 'inserted': 0}
    for tag, i1, i2, j1, j2 in matcher.get_opcodes():
        if tag == 'replace': edits['replaced'] += max(i2 - i1, j2 - j1)
        elif tag == 'delete': edits['deleted'] += i2 - i1
        elif tag == 'insert': edits['inserted'] += j2 - j1
    return {'raw_actions': len(raw), 'final_actions': len(final), 'unchanged_actions': kept,
            'plan_quality_fraction': kept / len(raw) if raw else 0.0, 'edits': edits}


def check(layout, actions):
    if layout is None:
        r = seq.check_plan({'scenario': SEQ_SCENARIO, 'actions': actions})
        return {'success': r['success'], 'completed_actions': r['completed_actions'], 'total_actions': len(actions),
                'error': r.get('error'), 'end_state': {k: r.get(k) for k in ('station', 'held', 'final_slots', 'milestones')}}
    result = simulate_protocol(layout, {'actions': actions})
    return {'success': bool(result['success']), 'completed_actions': result['completed_actions'],
            'total_actions': len(actions), 'error': result.get('error')
            or (None if result['success'] else 'plan ends in a non-final state (see end-state rules)'),
            'end_state': {k: result.get(k) for k in ('station', 'held', 'object_locations', 'dirty', 'result_recorded')}}


def feedback(check_result):
    return ('The executor rejected your plan. Precondition check: '
            f'{check_result["completed_actions"]} of {check_result["total_actions"]} actions ran; '
            f'error: {check_result["error"]}. State when it stopped: {json.dumps(check_result["end_state"])}. '
            'Fix the infeasible action(s) with as few changes as possible. Return the complete corrected output: '
            f'every action of the whole plan from a001 to the end (your plan had {check_result["total_actions"]} '
            'actions), not only the changed part.')


def image_block(path):
    data = base64.standard_b64encode(Path(path).read_bytes()).decode()
    media = 'image/jpeg' if str(path).lower().endswith(('.jpg', '.jpeg')) else 'image/png'
    return {'type': 'image', 'source': {'type': 'base64', 'media_type': media, 'data': data}}


class ClaudePlanner:
    def __init__(self, layout, start, effort):
        import anthropic
        key = os.environ.get('NACL_PLANNER_API_KEY')
        self.client = anthropic.Anthropic(api_key=key) if key else anthropic.Anthropic()
        self.system = sequence_prompt() if layout is None else system_prompt(layout, start)
        self.schema = sequence_schema() if layout is None else output_schema(layout)
        self.effort = effort
        self.messages = []
        self.usage = []

    def ask(self, content):
        self.messages.append({'role': 'user', 'content': content})
        with self.client.beta.messages.stream(
                model=MODEL, max_tokens=64000, system=self.system, messages=self.messages,
                thinking={'type': 'adaptive'},
                output_config={'effort': self.effort, 'format': {'type': 'json_schema', 'schema': self.schema}},
                betas=['server-side-fallback-2026-07-01'], fallbacks='default') as stream:
            response = stream.get_final_message()
        if response.stop_reason == 'refusal':
            raise RuntimeError(f'Model refused: {response.stop_details}')
        if response.stop_reason == 'max_tokens':
            raise RuntimeError('Model output hit max_tokens before the plan was complete')
        self.messages.append({'role': 'assistant', 'content': response.content})
        self.usage.append({'model': response.model, 'input_tokens': response.usage.input_tokens,
                           'output_tokens': response.usage.output_tokens})
        return json.loads(next(b.text for b in response.content if b.type == 'text'))


def instruction_markdown(plan):
    ins = plan['experiment_instruction']; pose = plan['initial_robot_pose']
    lines = [f'# {ins["title"]}', '', '_Generated by the MLLM planner (scripts/mllm_plan.py)._', '', '## Materials']
    lines += [f'- {m}' for m in ins['materials']] + ['', '## Procedure']
    lines += [f'{i}. {s}' for i, s in enumerate(ins['steps'], 1)] + ['', '## Safety']
    lines += [f'- {s}' for s in ins['safety_notes']]
    lines += ['', '## Initial robot position', f'{pose["waypoint"]}: x={pose["x_m"]} m, y={pose["y_m"]} m, yaw={pose["yaw_deg"]} deg']
    if plan.get('assumptions'):
        lines += ['', '## Planner assumptions'] + [f'- {a}' for a in plan['assumptions']]
    return '\n'.join(lines) + '\n'


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--images', nargs='*', default=[], help='scene screenshots (PNG/JPEG)')
    ap.add_argument('--repairs', type=int, default=3, help='maximum correction rounds')
    ap.add_argument('--effort', default='high', choices=['low', 'medium', 'high', 'xhigh', 'max'])
    ap.add_argument('--response-file', help='replay a saved raw model response instead of calling the API')
    ap.add_argument('--out', default=str(ROOT / 'results/mllm'))
    ap.add_argument('--install', action='store_true', help='copy a successful final plan to plans/mllm_plan.json')
    ap.add_argument('--sequence', action='store_true', help='three-table sequence vocabulary (lab_runtime.sequence)')
    ap.add_argument('--scenario', default='full', choices=['full', 'preweighed'], help='three-table scenario (with --sequence)')
    args = ap.parse_args()
    global SEQ_SCENARIO
    SEQ_SCENARIO = args.scenario

    layout, start = (None, None) if args.sequence else load_inputs()
    run = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    out = Path(args.out) / run; out.mkdir(parents=True, exist_ok=True)
    save = lambda name, data: (out / name).write_text(json.dumps(data, indent=2))
    save('request.json', {'model': MODEL, 'effort': args.effort, 'images': [str(p) for p in args.images],
                          'system_prompt': sequence_prompt() if args.sequence else system_prompt(layout, start),
                          'replayed_from': args.response_file})

    if args.response_file:
        planner = None
        raw = json.loads(Path(args.response_file).read_text())
    else:
        if not args.images: ap.error('give --images (scene screenshots) or --response-file')
        planner = ClaudePlanner(layout, start, args.effort)
        content = [image_block(p) for p in args.images]
        content.append({'type': 'text', 'text': f'These {len(args.images)} screenshots show the lab scene. '
                        'Write the experiment instruction and the full action sequence.'})
        raw = planner.ask(content)
    raw['actions'] = clean_actions(raw['actions'])
    save('raw_plan.json', raw)

    plan, result = raw, check(layout, raw['actions'])
    history = [{'round': 0, **{k: v for k, v in result.items() if k != 'end_state'}}]
    for n in range(1, args.repairs + 1):
        if result['success'] or planner is None: break
        print(f'round {n - 1}: {result["completed_actions"]}/{result["total_actions"]} feasible; {result["error"]}')
        plan = planner.ask([{'type': 'text', 'text': feedback(result)}])
        plan['actions'] = clean_actions(plan['actions'])
        save(f'repair_{n}.json', plan)
        result = check(layout, plan['actions'])
        history.append({'round': n, **{k: v for k, v in result.items() if k != 'end_state'}})

    save('final_plan.json', {'schema_version': 2, 'plan_id': f'mllm_{run}', 'mode': 'mllm_generated',
                             **({'scenario': SEQ_SCENARIO} if args.sequence else {}),
                             'source': {'model': MODEL, 'run': run}, 'actions': plan['actions']})
    (out / 'instruction.md').write_text(instruction_markdown(plan))
    first = history[0]
    metrics = {'run': run, 'model': MODEL, 'images': len(args.images),
               'first_pass_success': first['success'],
               'first_pass_feasible_prefix': f'{first["completed_actions"]}/{first["total_actions"]}',
               'repair_rounds_used': len(history) - 1, 'final_success': result['success'],
               'final_feasible_prefix': f'{result["completed_actions"]}/{result["total_actions"]}',
               **plan_quality(raw['actions'], plan['actions']), 'history': history,
               'usage': planner.usage if planner else []}
    save('metrics.json', metrics)
    if args.install and result['success']:
        final = json.loads((out / 'final_plan.json').read_text())
        if args.sequence: final['instruction'] = plan['experiment_instruction']
        name = ('plans/mllm_preweighed_plan.json' if SEQ_SCENARIO == 'preweighed' else 'plans/mllm_sequence_plan.json') if args.sequence else 'plans/mllm_plan.json'
        (ROOT / name).write_text(json.dumps(final, indent=2))
    print(json.dumps({k: v for k, v in metrics.items() if k not in ('history', 'usage')}, indent=2))
    print('saved to', out)
    return 0 if result['success'] else 1


if __name__ == '__main__':
    sys.exit(main())
