#!/usr/bin/env python3
"""Validation of untrusted, structured AI plans. No motor control.

The LLM turns one sentence into a *plan*: an ordered list of steps drawn from a
small set of generic actions. The executor runs the steps one by one. Nothing
here (or in the LLM) ever produces velocities.
"""

import json
import math

MAX_STEPS = 12
MAX_REPLY_CHARS = 400

# action -> what the executor does. Names are the only vocabulary the LLM has.
ACTIONS = {
    'look_around': 'rotate one full turn in place and watch with the camera',
    'survey_room': 'visit viewpoints spread over the known map and look around at each',
    'find_object': 'search (rotate, then survey) until the target object has been seen',
    'go_to_object': 'drive up to the target object, searching first if it is not known',
    'go_to_location': 'drive to a named place (target)',
    'go_to_point': 'drive to map coordinates x, y in metres',
    'move': 'drive straight by amount metres (negative = backwards)',
    'turn': 'rotate in place by amount degrees: positive = LEFT (counter-clockwise), negative = RIGHT (clockwise)',
    'wait': 'pause for amount seconds',
    'report_objects': 'tell the user which objects have been seen (optionally only target)',
    'save_location': 'remember the current position under the name target',
    'stop': 'stop and cancel everything',
}
NEEDS_TARGET = ('find_object', 'go_to_object', 'go_to_location', 'save_location')
STEP_FIELDS = ('action', 'target', 'x', 'y', 'amount', 'stop_distance_m')
PLAN_FIELDS = ('reply', 'steps')
COORDINATE_LIMIT_M = 100.0
AMOUNT_LIMITS = {'move': (-3.0, 3.0), 'turn': (-360.0, 360.0), 'wait': (0.0, 60.0)}

PLAN_SCHEMA = {
    'type': 'object',
    'properties': {
        'reply': {'type': 'string'},
        'steps': {
            'type': 'array',
            'items': {
                'type': 'object',
                'properties': {
                    'action': {'type': 'string', 'enum': list(ACTIONS)},
                    'target': {'type': 'string'},
                    'x': {'type': 'number'},
                    'y': {'type': 'number'},
                    'amount': {'type': 'number'},
                    'stop_distance_m': {'type': 'number'},
                },
                'required': list(STEP_FIELDS),
                'additionalProperties': False,
            },
        },
    },
    'required': list(PLAN_FIELDS),
    'additionalProperties': False,
}


def normalize_name(name):
    """Lower-case, single-spaced, underscores as spaces. Used for every name."""
    return ' '.join(str(name).strip().lower().replace('_', ' ').split())


def _no_duplicates(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f'duplicate field: {key}')
        result[key] = value
    return result


def _number(step, key, low, high):
    value = step[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{key} must be a number')
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f'{key} must be between {low} and {high}')


def validate_step(step):
    if not isinstance(step, dict) or set(step) != set(STEP_FIELDS):
        raise ValueError('Unexpected or missing step fields')
    if step['action'] not in ACTIONS:
        raise ValueError(f"Unknown action: {step['action']!r}")
    if not isinstance(step['target'], str) or len(step['target']) > 64:
        raise ValueError('Invalid target')
    target = normalize_name(step['target'])
    if step['action'] in NEEDS_TARGET and not target:
        raise ValueError(f"{step['action']} requires a target")
    _number(step, 'x', -COORDINATE_LIMIT_M, COORDINATE_LIMIT_M)
    _number(step, 'y', -COORDINATE_LIMIT_M, COORDINATE_LIMIT_M)
    _number(step, 'stop_distance_m', 0.4, 3.0)
    low, high = AMOUNT_LIMITS.get(step['action'], (-1000.0, 1000.0))
    _number(step, 'amount', low, high)
    if step['action'] == 'move' and abs(step['amount']) < 0.05:
        raise ValueError('move distance is too small')
    return {**step, 'target': target}


def parse_plan(raw):
    """Parse an LLM (or client) plan, rejecting anything invalid or unsafe.

    A valid plan is an intent, not authorisation to move. A plan containing
    ``stop`` is reduced to just the stop.
    """
    plan = json.loads(raw, object_pairs_hook=_no_duplicates) if isinstance(raw, str) else raw
    if not isinstance(plan, dict) or set(plan) != set(PLAN_FIELDS):
        raise ValueError('Unexpected or missing plan fields')
    if not isinstance(plan['reply'], str) or len(plan['reply']) > MAX_REPLY_CHARS:
        raise ValueError('Invalid reply')
    if not isinstance(plan['steps'], list) or len(plan['steps']) > MAX_STEPS:
        raise ValueError(f'A plan needs a list of at most {MAX_STEPS} steps')
    steps = [validate_step(step) for step in plan['steps']]
    if any(step['action'] == 'stop' for step in steps):
        steps = [step for step in steps if step['action'] == 'stop'][:1]
    return {'reply': plan['reply'].strip(), 'steps': steps}


def make_step(action, target='', x=0.0, y=0.0, amount=0.0, stop_distance_m=0.5):
    return {'action': action, 'target': target, 'x': x, 'y': y,
            'amount': amount, 'stop_distance_m': stop_distance_m}


def stop_plan():
    """The fixed stop request used by clients; never produced by an LLM."""
    return {'reply': 'Stopping.', 'steps': [make_step('stop')]}


def describe_step(step):
    """Short human-readable text for one step."""
    action, target = step['action'], step['target']
    if action in ('go_to_object', 'find_object'):
        extra = f", stop {step['stop_distance_m']:g} m away" if action == 'go_to_object' else ''
        return f'{action} "{target}"{extra}'
    if action in ('go_to_location', 'save_location'):
        return f'{action} "{target}"'
    if action == 'go_to_point':
        return f"go_to_point ({step['x']:g}, {step['y']:g})"
    if action == 'turn':
        degrees = step['amount']
        return f"turn {'left' if degrees > 0 else 'right'} {abs(degrees):g} deg"
    if action in ('move', 'wait'):
        unit = {'move': 'm', 'wait': 's'}[action]
        return f"{action} {step['amount']:g} {unit}"
    if action == 'report_objects' and target:
        return f'report_objects "{target}"'
    return action
