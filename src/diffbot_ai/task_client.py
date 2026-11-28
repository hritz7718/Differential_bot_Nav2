#!/usr/bin/env python3
"""Interactive laptop task client. Does not publish velocity commands.

Type a sentence; the LLM turns it into a validated multi-step plan; after your
confirmation the plan is sent to the executor on /ai/task. Known places come
from the executor (/ai/locations), the detector vocabulary from /ai/vocabulary
and currently visible objects from /ai/detections, so the prompt reflects the
real robot instead of a hard-coded world.
"""

import argparse
import json
import threading
import time
import uuid

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from ai_task_preview import DEFAULT_ENDPOINT, interpret, pick_model, resolve_plan, warm_up
from task_protocol import describe_step, stop_plan

OBJECT_MEMORY_S = 15.0
FINAL_STATES = ('done', 'failed', 'cancelled', 'rejected', 'stopped', 'preview')


class TaskClient(Node):
    def __init__(self):
        super().__init__('diffbot_ai_task_client')
        self.requests = self.create_publisher(String, '/ai/task', 10)
        self.heartbeats = self.create_publisher(String, '/ai/heartbeat', 10)
        self.class_requests = self.create_publisher(String, '/ai/detect_classes', 10)
        self.create_subscription(String, '/ai/status', self.on_status, 10)
        self.create_subscription(String, '/ai/detections', self.on_detections, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/ai/locations', self.on_locations, latched)
        self.create_subscription(String, '/ai/vocabulary', self.on_vocabulary, latched)
        self.create_timer(0.5, self.heartbeat)
        self.session = uuid.uuid4().hex
        self.locations = []
        self.vocab = {'open_vocab': False, 'classes': []}
        self.objects = {}
        self.states = []
        self.history = []

    def heartbeat(self):
        msg = String()
        msg.data = self.session
        self.heartbeats.publish(msg)

    def on_locations(self, msg):
        try:
            self.locations = [str(name) for name in json.loads(msg.data)]
        except (ValueError, TypeError):
            pass

    def on_vocabulary(self, msg):
        try:
            data = json.loads(msg.data)
            self.vocab = {'open_vocab': bool(data['open_vocab']),
                          'classes': [str(c) for c in data['classes']]}
        except (ValueError, TypeError, KeyError):
            pass

    def on_detections(self, msg):
        try:
            for obj in json.loads(msg.data)['objects']:
                self.objects[str(obj['label'])] = time.monotonic()
        except (ValueError, TypeError, KeyError):
            pass

    def visible_objects(self):
        now = time.monotonic()
        return sorted(name for name, seen in self.objects.items() if now - seen < OBJECT_MEMORY_S)

    def on_status(self, msg):
        self.states.append(msg.data)
        try:
            status = json.loads(msg.data)
            print(f"\n[robot] {status['state']}: {status['detail']}", flush=True)
        except (ValueError, KeyError, TypeError):
            print('\n[robot]', msg.data, flush=True)

    def request_classes(self, names):
        """Ask an open-vocabulary detector to start looking for these names."""
        if names and self.vocab['open_vocab']:
            msg = String()
            msg.data = json.dumps(sorted(set(names)))
            self.class_requests.publish(msg)

    def send(self, plan):
        msg = String()
        msg.data = json.dumps({'id': uuid.uuid4().hex, 'session': self.session, 'plan': plan})
        self.requests.publish(msg)

    def final_status(self):
        for text in reversed(self.states):
            try:
                if json.loads(text).get('state') in FINAL_STATES:
                    return json.loads(text)
            except (ValueError, TypeError):
                continue
        return None


def wait_for_reply(node, seconds=4.0):
    """Warn if the executor says nothing after a request (not running, crashed, other ROS domain)."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if node.states:
            return
        time.sleep(0.1)
    print('WARNING: the executor did not respond. Is `ros2 launch diffbot_ai sim_ai.launch.py` running, '
          'did task_executor.py crash (check terminal 1), and is ROS_DOMAIN_ID the same in both terminals?')


def handle(node, instruction, model, endpoint, auto_confirm):
    """Plan one instruction. Returns True if a plan was sent."""
    if instruction.lower() in ('stop', 'halt', 'cancel'):
        node.send(stop_plan())
        wait_for_reply(node)
        return True
    try:
        plan, raw = interpret(instruction, model, endpoint, node.locations, node.vocab,
                              node.visible_objects(), node.history)
        plan, needed = resolve_plan(plan, node.locations, node.vocab)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f'Plan rejected: {exc}')
        return False
    node.history.append((instruction, json.dumps({'reply': plan['reply'], 'steps': plan['steps']})))
    del node.history[:-3]
    print(f"Robot: {plan['reply'] or '(no reply)'}")
    if not plan['steps']:
        return False
    for number, step in enumerate(plan['steps'], 1):
        print(f'  {number}. {describe_step(step)}')
    if not auto_confirm and input('Send plan to robot? [y/N] ').strip().lower() != 'y':
        return False
    node.request_classes(needed)
    if needed:
        time.sleep(1.0)  # let the detector load the new classes before the plan starts
    node.send(plan)
    wait_for_reply(node)
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', default=None, help='Ollama model; default: best installed Qwen 2.5')
    parser.add_argument('--endpoint', default=DEFAULT_ENDPOINT)
    parser.add_argument('--once', help='Plan and send one instruction, wait for it to finish, then exit')
    parser.add_argument('--yes', action='store_true', help='Skip the confirmation prompt (simulation only)')
    parser.add_argument('--wait', type=float, default=900.0, help='Seconds --once waits for a final status')
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = TaskClient()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    try:
        model = args.model
        try:
            model = model or pick_model(args.endpoint)
            print(f'Planner model: {model} (loading...)', flush=True)
            warm_up(model, args.endpoint)
        except (OSError, ValueError) as exc:
            print(f'Warning: {exc}')
            if model is None:
                return
        deadline = time.monotonic() + 5.0
        while not node.locations and time.monotonic() < deadline:
            time.sleep(0.1)
        print('Known places:', ', '.join(node.locations) or 'none')
        if not node.locations:
            print('WARNING: no executor found (nothing on /ai/locations). The robot will not move '
                  'until task_executor.py is running in the same ROS domain.')
        print(f"Detector: {'open vocabulary' if node.vocab['open_vocab'] else 'closed vocabulary'}, "
              f"{len(node.vocab['classes'])} classes")
        if args.once:
            time.sleep(1.0)  # let the heartbeat and detections arrive
            node.states.clear()
            if handle(node, args.once, model, args.endpoint, args.yes):
                end = time.monotonic() + args.wait
                while time.monotonic() < end and node.final_status() is None:
                    time.sleep(0.2)
            return
        print('Examples: "search the room and tell me what you see", "go to the bottle", '
              '"go forward 1 m then turn left", "stop".  quit to exit.')
        while rclpy.ok():
            instruction = input('Instruction: ').strip()
            if instruction.lower() in ('quit', 'exit'):
                break
            if instruction:
                node.states.clear()
                handle(node, instruction, model, args.endpoint, args.yes)
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        # A lost heartbeat also cancels the plan on the robot.
        rclpy.try_shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()


if __name__ == '__main__':
    main()
