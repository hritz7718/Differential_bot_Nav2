import json
import unittest

from ai_task_preview import build_messages, resolve_name, resolve_plan
from task_protocol import make_step, parse_plan, stop_plan


def plan(*steps, reply='ok'):
    return json.dumps({'reply': reply, 'steps': list(steps)})


class ParsePlanTest(unittest.TestCase):
    def test_valid_multi_step_plan(self):
        result = parse_plan(plan(make_step('find_object', 'Bottle'), make_step('go_to_object', 'bottle')))
        self.assertEqual([s['action'] for s in result['steps']], ['find_object', 'go_to_object'])
        self.assertEqual(result['steps'][0]['target'], 'bottle')

    def test_empty_plan_is_allowed(self):
        self.assertEqual(parse_plan(plan())['steps'], [])

    def test_targets_are_required_where_needed(self):
        for action in ('find_object', 'go_to_object', 'go_to_location', 'save_location'):
            with self.assertRaises(ValueError, msg=action):
                parse_plan(plan(make_step(action, ' ')))

    def test_rejects_bad_numbers(self):
        bad = [make_step('go_to_point', x=1e6), make_step('go_to_point', y=float('nan')),
               make_step('move', amount=50), make_step('move', amount=0.0),
               make_step('turn', amount=1000), make_step('wait', amount=-1),
               make_step('go_to_object', 'cup', stop_distance_m=0.05)]
        for step in bad:
            with self.assertRaises(ValueError, msg=str(step)):
                parse_plan(plan(step))

    def test_rejects_unknown_action_and_extra_fields(self):
        with self.assertRaises(ValueError):
            parse_plan(plan({**make_step('turn'), 'action': 'fly'}))
        with self.assertRaises(ValueError):
            parse_plan(plan({**make_step('turn', amount=10), 'speed': 5}))
        with self.assertRaises(ValueError):
            parse_plan(json.dumps({'reply': '', 'steps': [], 'extra': 1}))

    def test_rejects_too_many_steps(self):
        with self.assertRaises(ValueError):
            parse_plan(plan(*[make_step('look_around')] * 13))

    def test_rejects_duplicate_json_fields(self):
        with self.assertRaises(ValueError):
            parse_plan('{"reply": "a", "reply": "b", "steps": []}')

    def test_stop_overrides_everything(self):
        result = parse_plan(plan(make_step('move', amount=1), make_step('stop')))
        self.assertEqual([s['action'] for s in result['steps']], ['stop'])
        self.assertEqual(parse_plan(json.dumps(stop_plan()))['steps'][0]['action'], 'stop')


class ResolveTest(unittest.TestCase):
    vocab = {'open_vocab': False, 'classes': ['bottle', 'cell phone', 'chair', 'potted plant']}
    places = ['home', 'far end', 'start']

    def resolved(self, *steps):
        return resolve_plan(parse_plan(plan(*steps)), self.places, self.vocab)

    def test_name_matching(self):
        self.assertEqual(resolve_name('phone', self.vocab['classes']), 'cell phone')
        self.assertEqual(resolve_name('Chairs', self.vocab['classes']), 'chair')
        self.assertEqual(resolve_name('plant', self.vocab['classes']), 'potted plant')
        self.assertIsNone(resolve_name('spaceship', self.vocab['classes']))

    def test_object_called_a_place_is_fixed(self):
        out, _ = self.resolved(make_step('go_to_location', 'bottle'))
        self.assertEqual(out['steps'][0]['action'], 'go_to_object')

    def test_place_called_an_object_is_fixed(self):
        out, _ = self.resolved(make_step('go_to_object', 'far end'))
        self.assertEqual(out['steps'][0]['action'], 'go_to_location')
        self.assertEqual(out['steps'][0]['target'], 'far end')

    def test_unknown_place_is_rejected(self):
        with self.assertRaises(ValueError):
            self.resolved(make_step('go_to_location', 'kitchen'))

    def test_closed_vocabulary_rejects_unknown_object(self):
        with self.assertRaises(ValueError):
            self.resolved(make_step('find_object', 'unicorn'))

    def test_open_vocabulary_accepts_and_requests_new_names(self):
        vocab = {'open_vocab': True, 'classes': ['bottle']}
        out, needed = resolve_plan(parse_plan(plan(make_step('find_object', 'fire extinguisher'))),
                                   self.places, vocab)
        self.assertEqual(needed, ['fire extinguisher'])
        self.assertEqual(out['steps'][0]['target'], 'fire extinguisher')

    def test_prompt_lists_real_names_only(self):
        system = build_messages('go home', self.places, self.vocab, ['chair'])[0]['content']
        for word in ('far end', 'cell phone', 'Objects visible right now: chair'):
            self.assertIn(word, system)


if __name__ == '__main__':
    unittest.main()
