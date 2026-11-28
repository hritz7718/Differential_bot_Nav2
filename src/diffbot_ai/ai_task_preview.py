#!/usr/bin/env python3
"""LLM planner: one sentence -> validated multi-step plan. Never sends ROS commands.

The prompt is built from what the robot reports at run time (named places,
detector vocabulary, objects currently seen), so nothing about the world is
hard-coded here. Names the model chooses are re-matched against those lists
afterwards, because small models paraphrase ("phone" for "cell phone").
"""

import argparse
import difflib
import json
import urllib.error
import urllib.request

from task_protocol import ACTIONS, PLAN_SCHEMA, describe_step, make_step, normalize_name, parse_plan

# Planner models in order of preference; the client (not Ollama) picks the first one installed.
# 3B first: on a 4 GB GPU it fits next to YOLO. A 7B needs partial CPU offload and is slower.
# Override with --model.
MODEL_PREFERENCE = ('qwen2.5:3b', 'qwen2.5:7b', 'qwen2.5:1.5b', 'qwen2.5:14b')
DEFAULT_ENDPOINT = 'http://127.0.0.1:11434/api/chat'


def _shot(reply, *steps):
    return json.dumps({'reply': reply, 'steps': list(steps)})


def _example_messages(locations, vocab):
    """Few-shot (instruction, plan) pairs; they only use names that really exist."""
    place = locations[0] if locations else None
    classes = vocab.get('classes') or []
    thing = 'bottle' if 'bottle' in classes else (classes[0] if classes else 'bottle')
    shots = [
        (f'go to the {thing}',
         _shot(f'Looking for the {thing}, then driving to it.',
               make_step('find_object', thing), make_step('go_to_object', thing))),
        ('search the room and tell me what you can see',
         _shot('Surveying the room.', make_step('survey_room'), make_step('report_objects'))),
        ('what do you see right now?',
         _shot('Checking.', make_step('report_objects'))),
        ('look around',
         _shot('Looking around.', make_step('look_around'), make_step('report_objects'))),
        ('move forward 1.5 meters then turn left',
         _shot('Moving then turning.', make_step('move', amount=1.5), make_step('turn', amount=90))),
        ('turn right 45 degrees',
         _shot('Turning right.', make_step('turn', amount=-45))),
        ('go straight 2 meters and turn right 90 degrees',
         _shot('Moving then turning right.', make_step('move', amount=2.0), make_step('turn', amount=-90))),
        ('go to x 2.5 y -1',
         _shot('Going to the point.', make_step('go_to_point', x=2.5, y=-1.0))),
        (f'drive up to the {thing} and stay 1 metre away',
         _shot('On my way.', make_step('find_object', thing),
               make_step('go_to_object', thing, stop_distance_m=1.0))),
        ('remember this spot as charging corner',
         _shot('Saved.', make_step('save_location', 'charging corner'))),
        ('stop', _shot('Stopping.', make_step('stop'))),
        ('tell me a joke',
         _shot("I can only move, look around and report what I see.")),
    ]
    if place:
        shots.insert(5, (f'go to the {place} and then come back to where you started',
                         _shot('Going there and returning.', make_step('go_to_location', place),
                               make_step('go_to_location', 'start'))))
    return shots


def build_messages(instruction, locations=(), vocab=None, visible=(), history=()):
    """Build the chat prompt. The LLM only plans; it never controls the robot."""
    locations = list(locations)
    vocab = vocab or {'open_vocab': False, 'classes': []}
    classes = list(vocab.get('classes') or [])
    if vocab.get('open_vocab'):
        object_text = ('Any everyday object name works (the detector is open-vocabulary). '
                       'Prefer simple common nouns. Examples: ' + ', '.join(classes[:30]) + '.')
    elif classes:
        object_text = 'The detector can only recognise these objects: ' + ', '.join(classes) + '.'
    else:
        object_text = 'No detector vocabulary is known yet; use plain common object names.'
    actions = '\n'.join(f'- {name}: {text}' for name, text in ACTIONS.items())
    system = (
        'You are the planner of a small wheeled robot with a camera. Convert the user\'s request '
        'into a short ordered plan of steps. You never control motors. Reply ONLY with JSON '
        'matching the schema.\n\nActions:\n' + actions + '\n\n'
        'Rules:\n'
        '- Break the request into the steps needed in order. To go to an object that has not been '
        'seen yet, use find_object first and go_to_object second.\n'
        '- "search/explore the room and tell me what you see" = survey_room then report_objects.\n'
        '- target: an object name from the object list, or a place name from the place list. '
        'Use the exact spelling from the lists. Otherwise target is "".\n'
        '- turn: LEFT is positive degrees, RIGHT is negative degrees ("turn right 90" is amount -90).\n'
        '- Unused numeric fields are 0. stop_distance_m defaults to 0.5. '
        'Only use go_to_point when the user gives explicit coordinates.\n'
        '- reply: one short sentence for the user. If the request is impossible or unrelated, '
        'use an empty steps list and explain in reply.\n'
        '- Never invent places. Unknown place names mean empty steps.\n\n'
        'Known places: ' + (', '.join(locations) or 'none') + '.\n' + object_text + '\n'
        'Objects visible right now: ' + (', '.join(visible) or 'none') + '.'
    )
    messages = [{'role': 'system', 'content': system}]
    for question, answer in _example_messages(locations, vocab):
        messages += [{'role': 'user', 'content': question}, {'role': 'assistant', 'content': answer}]
    for question, answer in list(history)[-3:]:
        messages += [{'role': 'user', 'content': question}, {'role': 'assistant', 'content': answer}]
    messages.append({'role': 'user', 'content': instruction})
    return messages


def resolve_name(name, candidates):
    """Match a model-chosen name to a known one: exact, plural, containment, then fuzzy."""
    name = normalize_name(name)
    known = {normalize_name(c): c for c in candidates}
    if name in known:
        return normalize_name(name)
    if name.endswith('s') and name[:-1] in known:
        return name[:-1]
    contained = [k for k in known if name and (name in k.split() or k in name.split())]
    if len(contained) == 1:
        return contained[0]
    close = difflib.get_close_matches(name, list(known), n=1, cutoff=0.75)
    return close[0] if close else None


def resolve_plan(plan, locations, vocab):
    """Return (plan, detector_classes_needed). Raises ValueError for unknown names.

    Also fixes the common slip of using a place name as an object or vice versa.
    """
    locations = [normalize_name(n) for n in locations]
    classes = list(vocab.get('classes') or [])
    open_vocab = bool(vocab.get('open_vocab'))
    steps, needed = [], []
    for step in plan['steps']:
        action, target = step['action'], step['target']
        if action == 'go_to_location':
            match = resolve_name(target, locations)
            if match is None and resolve_name(target, classes):
                step = {**step, 'action': 'go_to_object'}
                action = 'go_to_object'
            elif match is None:
                raise ValueError(f"unknown place '{target}'; known places: {', '.join(locations) or 'none'}")
            else:
                step = {**step, 'target': match}
        if action in ('find_object', 'go_to_object') or (action == 'report_objects' and target):
            match = resolve_name(step['target'], classes) if classes else None
            if match is not None:
                step = {**step, 'target': match}
            elif resolve_name(step['target'], locations) and action == 'go_to_object':
                step = {**step, 'action': 'go_to_location',
                        'target': resolve_name(step['target'], locations)}
            elif open_vocab or not classes:
                needed.append(step['target'])
            else:
                raise ValueError(f"the detector cannot recognise '{step['target']}'; "
                                 f"it knows: {', '.join(classes)}")
        steps.append(step)
    return {**plan, 'steps': steps}, needed


def installed_models(endpoint=DEFAULT_ENDPOINT):
    url = endpoint.rsplit('/api/', 1)[0] + '/api/tags'
    with urllib.request.urlopen(url, timeout=5) as response:
        return [m['name'] for m in json.load(response).get('models', [])]


def pick_model(endpoint=DEFAULT_ENDPOINT):
    """Best installed planner model; raises OSError if Ollama is unreachable."""
    names = installed_models(endpoint)
    for wanted in MODEL_PREFERENCE:
        if wanted in names:
            return wanted
    qwen = sorted(n for n in names if n.startswith('qwen'))
    if qwen:
        return qwen[-1]
    raise ValueError('No Qwen model installed. Run: ollama pull qwen2.5:7b')


def warm_up(model, endpoint=DEFAULT_ENDPOINT):
    """Load the model into memory so the first real instruction is not slow."""
    payload = {'model': model, 'stream': False, 'keep_alive': '30m',
               'messages': [{'role': 'user', 'content': 'hi'}], 'options': {'num_predict': 1}}
    request = urllib.request.Request(endpoint, data=json.dumps(payload).encode('utf-8'),
                                     headers={'Content-Type': 'application/json'}, method='POST')
    with urllib.request.urlopen(request, timeout=300):
        pass


def interpret(instruction, model, endpoint=DEFAULT_ENDPOINT, locations=(), vocab=None,
              visible=(), history=()):
    """Ask the LLM for a plan; returns (validated plan, raw JSON text)."""
    payload = {
        'model': model,
        'stream': False,
        'format': PLAN_SCHEMA,
        'keep_alive': '30m',
        'options': {'temperature': 0},
        'messages': build_messages(instruction, locations, vocab, visible, history),
    }
    request = urllib.request.Request(
        endpoint, data=json.dumps(payload).encode('utf-8'),
        headers={'Content-Type': 'application/json'}, method='POST')
    with urllib.request.urlopen(request, timeout=180) as response:
        envelope = json.load(response)
    raw = envelope['message']['content']
    return parse_plan(raw), raw


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', default=None)
    parser.add_argument('--endpoint', default=DEFAULT_ENDPOINT)
    parser.add_argument('--locations', default='home,center,far end,start')
    parser.add_argument('--objects', default='bottle,chair,person,cup,laptop,backpack')
    args = parser.parse_args()
    model = args.model or pick_model(args.endpoint)
    locations = [n.strip() for n in args.locations.split(',') if n.strip()]
    vocab = {'open_vocab': False, 'classes': [n.strip() for n in args.objects.split(',') if n.strip()]}
    print(f'Preview only (model {model}): no ROS commands are sent.')
    while True:
        try:
            instruction = input('Instruction (quit to exit): ').strip()
            if instruction.lower() in ('quit', 'exit'):
                break
            if instruction:
                plan, _ = interpret(instruction, model, args.endpoint, locations, vocab)
                plan, _ = resolve_plan(plan, locations, vocab)
                print(plan['reply'])
                for number, step in enumerate(plan['steps'], 1):
                    print(f'  {number}. {describe_step(step)}')
        except (EOFError, KeyboardInterrupt):
            print()
            break
        except (OSError, ValueError, KeyError, TypeError) as exc:
            print(f'Plan rejected: {exc}')


if __name__ == '__main__':
    main()
