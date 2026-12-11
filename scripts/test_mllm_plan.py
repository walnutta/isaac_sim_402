"""Offline tests for the MLLM planner's schema, checking and plan-quality metric (no API calls)."""
import copy
import json
from pathlib import Path
import sys
import unittest
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
import mllm_plan as mp  # noqa: E402

LAYOUT, START = mp.load_inputs()
BASE = json.loads((ROOT / 'plans/nacl_plan.json').read_text())['actions']


class PlannerTests(unittest.TestCase):
    def test_prompt_filled_without_baseline(self):
        text = mp.system_prompt(LAYOUT, START)
        self.assertNotIn('{', text.replace('{"', ''))  # every placeholder filled
        self.assertIn('balance_pan', text)
        self.assertNotIn('a071', text)  # the reference plan is not given to the model

    def test_schema_covers_every_skill_field(self):
        props = mp.output_schema(LAYOUT)['properties']['actions']['items']['properties']
        for fields in mp.FIELDS.values():
            for f in fields: self.assertIn(f, props)

    def test_baseline_plan_passes_check(self):
        r = mp.check(LAYOUT, BASE)
        self.assertTrue(r['success']); self.assertEqual(r['completed_actions'], 71)

    def test_infeasible_action_is_located(self):
        bad = copy.deepcopy(BASE); del bad[2]  # forget to drive to the workbench while holding the beaker
        r = mp.check(LAYOUT, bad)
        self.assertFalse(r['success']); self.assertEqual(r['completed_actions'], 2)
        self.assertIn('Precondition', mp.feedback(r))

    def test_quality_identical_plan(self):
        q = mp.plan_quality(BASE, copy.deepcopy(BASE))
        self.assertEqual(q['plan_quality_fraction'], 1.0)

    def test_quality_counts_edits_not_ids(self):
        raw = copy.deepcopy(BASE); del raw[2]; raw[10]['mass_g'] = 5.844 if 'mass_g' in raw[10] else 1
        for i, a in enumerate(raw): a['id'] = f'x{i}'  # renumbering is not an edit
        q = mp.plan_quality(raw, BASE)
        self.assertEqual(q['edits']['inserted'], 1)
        self.assertEqual(q['unchanged_actions'], len(raw) - 1)
        self.assertAlmostEqual(q['plan_quality_fraction'], (len(raw) - 1) / len(raw))

    def test_clean_actions_drops_empty_fields(self):
        self.assertEqual(mp.clean_actions([{'id': 'a', 'skill': 'pick', 'object': 'beaker', 'target': None}]),
                         [{'id': 'a', 'skill': 'pick', 'object': 'beaker'}])


if __name__ == '__main__':
    unittest.main()
