#!/usr/bin/env python3
"""Robot-side plan executor: runs a validated multi-step plan through Nav2.

NOT a safety-rated controller. The operator must provide an independent motor
power cutoff and verify Nav2, sensors, transforms and the collision monitor.

Each plan step is a generator driven by a 10 Hz timer, so searching, driving
and cancelling share one cooperative loop and never race. The executor only
sends Nav2 actions (NavigateToPose, Spin, DriveOnHeading, BackUp); it never
publishes velocities. Motion is disabled by default (plans are only previewed).
"""

import json
import math
import time
from collections import deque

import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from nav2_msgs.action import BackUp, DriveOnHeading, NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener

from approach_geometry import approach_pose
from task_protocol import describe_step, normalize_name, parse_plan
from world_model import ObjectMemory, format_summary, summarize, survey_viewpoints

OCCUPIED_THRESHOLD = 50
SUCCEEDED = GoalStatus.STATUS_SUCCEEDED
FINAL_STATES = ('done', 'failed', 'cancelled', 'rejected', 'stopped', 'preview')


class PlanError(Exception):
    """A step could not be completed."""


class PlanCancelled(Exception):
    """The plan was cancelled (stop request, lost client, or timeout)."""


def load_locations(path):
    """Load named map-frame places: {name: (x, y, yaw)}. An empty path means none."""
    if not path:
        return {}
    with open(path, encoding='utf-8') as handle:
        raw = yaml.safe_load(handle)['locations']
    locations = {}
    for name, pose in raw.items():
        x, y, yaw = float(pose['x']), float(pose['y']), float(pose.get('yaw', 0.0))
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            raise ValueError(f'Non-finite location: {name}')
        locations[normalize_name(name)] = (x, y, yaw)
    return locations


class TaskExecutor(Node):
    def __init__(self):
        super().__init__('diffbot_ai_task_executor')
        self.declare_parameter('allow_motion', False)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('detection_timeout', 2.0)
        self.declare_parameter('heartbeat_timeout', 2.0)
        self.declare_parameter('plan_timeout', 900.0)
        self.declare_parameter('step_timeout', 180.0)
        self.declare_parameter('locations_file', '')
        self.declare_parameter('check_goal_in_map', True)
        self.declare_parameter('search_step_rad', 0.8)
        self.declare_parameter('search_settle_s', 1.0)
        self.declare_parameter('survey_spacing_m', 3.0)
        self.declare_parameter('survey_max_points', 6)
        self.declare_parameter('memory_min_sightings', 2)
        self.declare_parameter('memory_merge_radius_m', 0.6)
        self.declare_parameter('memory_ttl_s', 900.0)
        self.declare_parameter('move_speed_mps', 0.1)
        # Hardware-safe defaults; sim_ai.launch.py relaxes them for the simulated robot only.
        # allow_roaming: let search/survey drive to viewpoints. False = rotate in place only.
        self.declare_parameter('allow_roaming', False)
        # Longest straight `move` step accepted; longer plans are rejected before any motion.
        self.declare_parameter('max_move_m', 1.0)

        self.publisher = self.create_publisher(String, '/ai/status', 10)
        self.preview = self.create_publisher(PoseStamped, '/ai/goal_preview', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.location_pub = self.create_publisher(String, '/ai/locations', latched)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
        self.create_subscription(String, '/ai/task', self.on_task, 10)
        self.create_subscription(String, '/ai/heartbeat', self.on_heartbeat, 10)
        self.create_subscription(String, '/ai/detections', self.on_detection, 10)

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.spin_client = ActionClient(self, Spin, '/spin')
        self.drive_client = ActionClient(self, DriveOnHeading, '/drive_on_heading')
        self.backup_client = ActionClient(self, BackUp, '/backup')

        self.locations = load_locations(self.get_parameter('locations_file').value)
        self.memory = ObjectMemory(float(self.get_parameter('memory_merge_radius_m').value),
                                   float(self.get_parameter('memory_ttl_s').value),
                                   int(self.get_parameter('memory_min_sightings').value))
        self.map = None
        self.live = []
        self.live_time = -1e9
        self.heartbeats = {}
        self.seen = deque(maxlen=2000)
        self.plan = None
        self.gen = None
        self.goal_handle = None
        self.cancel_reason = None
        self.last_feedback = 0.0
        self.publish_locations()
        self.create_timer(0.1, self.tick)
        self.get_logger().warn('AI executor started. allow_motion=' + str(self.get_parameter('allow_motion').value))

    # ------------------------------------------------------------------ plumbing

    def param(self, name):
        return self.get_parameter(name).value

    def report(self, state, detail, task_id=None):
        if task_id is None:
            task_id = self.plan['id'] if self.plan else ''
        msg = String()
        msg.data = json.dumps({'id': task_id, 'state': state, 'detail': detail})
        self.publisher.publish(msg)
        self.get_logger().info(msg.data)

    def publish_locations(self):
        msg = String()
        msg.data = json.dumps(sorted(self.locations))
        self.location_pub.publish(msg)

    def on_map(self, msg):
        self.map = msg

    def on_heartbeat(self, msg):
        now = time.monotonic()
        if 1 <= len(msg.data) <= 64:
            self.heartbeats[msg.data] = now
        self.heartbeats = {k: t for k, t in self.heartbeats.items() if now - t < 10.0}

    # ------------------------------------------------------------------ geometry / TF

    def robot_pose(self):
        """(x, y, yaw) of the base in the map frame, from the latest transform."""
        transform = self.tf.lookup_transform(
            self.param('map_frame'), self.param('base_frame'), Time(), timeout=Duration(seconds=0.1))
        t, q = transform.transform.translation, transform.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.x, t.y, yaw

    def robot_xy(self):
        x, y, _ = self.robot_pose()
        return x, y

    def check_goal_free(self, x, y):
        """Reject goals outside the map or on occupied/unknown cells (inflation is left to Nav2)."""
        if not self.param('check_goal_in_map'):
            return
        grid = self.map
        if grid is None:
            raise ValueError('No map received yet; cannot validate the goal')
        info = grid.info
        col = int(math.floor((x - info.origin.position.x) / info.resolution))
        row = int(math.floor((y - info.origin.position.y) / info.resolution))
        if not (0 <= col < info.width and 0 <= row < info.height):
            raise ValueError(f'Goal ({x:.2f}, {y:.2f}) is outside the map')
        value = grid.data[row * info.width + col]
        if value < 0 or value >= OCCUPIED_THRESHOLD:
            raise ValueError(f'Goal ({x:.2f}, {y:.2f}) is on an occupied or unexplored map cell')

    def survey_points(self):
        grid = self.map
        if grid is None or not self.param('allow_roaming'):
            return []
        info = grid.info
        data = np.array(grid.data, dtype=np.int16).reshape(info.height, info.width)
        return survey_viewpoints(
            data, info.resolution, (info.origin.position.x, info.origin.position.y), self.robot_xy(),
            float(self.param('survey_spacing_m')), int(self.param('survey_max_points')))

    # ------------------------------------------------------------------ perception

    def on_detection(self, msg):
        """Turn camera-frame detections into map-frame objects and update memory."""
        try:
            data = json.loads(msg.data)
            frame, stamp, objects = data['frame_id'], data['stamp'], data['objects']
            sec, nanosec = int(stamp['sec']), int(stamp['nanosec'])
            if not isinstance(objects, list):
                return
        except (ValueError, TypeError, KeyError):
            return
        timeout = float(self.param('detection_timeout'))
        age = (self.get_clock().now().nanoseconds - (sec * 1_000_000_000 + nanosec)) / 1e9
        if not -0.5 <= age <= timeout:
            # stale frame, or the clocks are not synchronised (typical for a laptop + Pi setup)
            self.get_logger().warn(
                f'Detection frame ignored: its timestamp is {age:.2f} s from this machine\'s clock. '
                'If this repeats, synchronise clocks (chrony) between the detector and the robot.',
                throttle_duration_sec=5.0)
            return
        sensor_time = Time(seconds=sec, nanoseconds=nanosec, clock_type=self.get_clock().clock_type)
        map_frame = self.param('map_frame')
        try:
            try:
                transform = self.tf.lookup_transform(map_frame, frame, sensor_time, timeout=Duration(seconds=0.0))
            except TransformException:
                transform = self.tf.lookup_transform(map_frame, frame, Time(), timeout=Duration(seconds=0.0))
        except TransformException:
            return
        now = time.monotonic()
        live = []
        for obj in objects:
            try:
                xyz = [float(v) for v in obj['point_optical_m']]
                if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz) or xyz[2] <= 0:
                    continue
                point = PointStamped()
                point.header.frame_id = frame
                point.point.x, point.point.y, point.point.z = xyz
                mapped = do_transform_point(point, transform).point
                label = normalize_name(obj['label'])
                confidence = float(obj.get('confidence', 1.0))
            except (ValueError, TypeError, KeyError):
                continue
            live.append({'label': label, 'x': mapped.x, 'y': mapped.y, 'confidence': confidence})
            self.memory.update(label, mapped.x, mapped.y, confidence, now)
        self.live, self.live_time = live, now
        self.memory.prune(now)

    def live_instances(self, label=None):
        if time.monotonic() - self.live_time > float(self.param('detection_timeout')):
            return []
        return [o for o in self.live if label is None or o['label'] == label]

    def is_known(self, label):
        return bool(self.live_instances(label) or self.memory.known(label))

    def best_instance(self, label):
        """Nearest live sighting, else nearest remembered one: {'x','y','live'} or None."""
        here = self.robot_xy()
        live = self.live_instances(label)
        if live:
            best = min(live, key=lambda o: math.hypot(o['x'] - here[0], o['y'] - here[1]))
            return {'x': best['x'], 'y': best['y'], 'live': True}
        remembered = self.memory.nearest(label, here)
        if remembered is None:
            return None
        return {'x': remembered['x'], 'y': remembered['y'], 'live': False}

    def describe_objects(self, label=None):
        entries = self.memory.known(label)
        what = f"a {label}" if label else 'any objects'
        if not entries:
            return f"I haven't seen {what} yet."
        groups = summarize(entries, self.robot_xy(), time.monotonic())
        return ('Yes, I have seen: ' if label else 'I have seen: ') + format_summary(groups)

    # ------------------------------------------------------------------ incoming plans

    def on_task(self, msg):
        try:
            envelope = json.loads(msg.data)
            if not isinstance(envelope, dict) or set(envelope) != {'id', 'session', 'plan'}:
                raise ValueError('Invalid envelope')
            request_id, session = envelope['id'], envelope['session']
            if not isinstance(request_id, str) or not 1 <= len(request_id) <= 64:
                raise ValueError('Invalid request ID')
            if not isinstance(session, str) or not 1 <= len(session) <= 64:
                raise ValueError('Invalid session')
            plan = parse_plan(envelope['plan'])
            steps = plan['steps']
            if steps and steps[0]['action'] == 'stop':
                was_running = self.plan is not None
                self.request_cancel('Operator stop')
                self.report('stopped', 'Stop requested' if was_running else 'Nothing was running', request_id)
                return
            if request_id in self.seen:
                raise ValueError('Duplicate request')
            self.seen.append(request_id)
            if not steps:
                self.report('done', plan['reply'] or 'Nothing to do', request_id)
                return
            if self.plan is not None:
                raise ValueError('A plan is already running; say stop first')
            heartbeat = self.heartbeats.get(session)
            if heartbeat is None or time.monotonic() - heartbeat > float(self.param('heartbeat_timeout')):
                raise ValueError('Client heartbeat missing')
            limit = float(self.param('max_move_m'))
            for step in steps:
                if step['action'] == 'move' and abs(step['amount']) > limit:
                    raise ValueError(f"move {step['amount']:g} m exceeds the limit of {limit:g} m (max_move_m)")
            listing = '; '.join(describe_step(s) for s in steps)
            if not self.param('allow_motion'):
                self.report('preview', f'Plan (motion disabled): {listing}', request_id)
                return
            self.plan = {'id': request_id, 'session': session, 'steps': steps,
                         'deadline': time.monotonic() + float(self.param('plan_timeout'))}
            self.cancel_reason = None
            self.gen = self.run_plan(steps)
            self.report('accepted', f'{len(steps)} step(s): {listing}')
        except (ValueError, TypeError, KeyError) as exc:
            self.report('rejected', str(exc), '')

    def request_cancel(self, reason):
        if self.plan is not None and self.cancel_reason is None:
            self.cancel_reason = reason
            self.cancel_handle()
            self.report('cancel_requested', reason)

    def cancel_handle(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    # ------------------------------------------------------------------ the cooperative runner

    def tick(self):
        if 'start' not in self.locations:
            try:
                self.locations['start'] = self.robot_pose()
                self.publish_locations()
            except TransformException:
                pass
        if self.gen is None:
            return
        try:
            next(self.gen)
            return
        except StopIteration:
            pass
        except PlanCancelled as exc:
            self.report('cancelled', str(exc))
        except (PlanError, ValueError) as exc:
            self.report('failed', str(exc))
        except TransformException as exc:
            self.report('failed', f'Transform error: {exc}')
        except Exception as exc:  # keep the node alive; the plan is abandoned safely
            self.get_logger().error(f'Unexpected error: {exc!r}')
            self.report('failed', f'Internal error: {exc}')
        self.cancel_handle()
        self.gen = None
        self.plan = None
        self.cancel_reason = None

    def guard(self):
        """Raise PlanCancelled on a stop request, lost client heartbeat or plan timeout."""
        if self.cancel_reason is None and self.plan is not None:
            now = time.monotonic()
            heartbeat = self.heartbeats.get(self.plan['session'])
            if heartbeat is None or now - heartbeat > float(self.param('heartbeat_timeout')):
                self.cancel_reason = 'Client heartbeat timed out'
            elif now > self.plan['deadline']:
                self.cancel_reason = 'Plan deadline exceeded'
        if self.cancel_reason is not None:
            self.cancel_handle()
            raise PlanCancelled(self.cancel_reason)

    def wait(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.guard()
            yield

    def settle(self):
        """Pause, then wait for a detection frame captured after the pause started."""
        started = time.monotonic()
        yield from self.wait(float(self.param('search_settle_s')))
        end = time.monotonic() + 2.0
        while self.live_time < started and time.monotonic() < end:
            self.guard()
            yield

    def run_action(self, client, goal, timeout, feedback=None):
        """Send one Nav2 action and wait for it. Returns the final GoalStatus."""
        if not client.server_is_ready():
            raise PlanError('A required Nav2 action server is unavailable')
        self.guard()
        send = client.send_goal_async(goal, feedback_callback=feedback)
        try:
            while not send.done():
                self.guard()
                yield
        except PlanCancelled:
            # The goal may still be accepted after this point; cancel it when it is.
            def cancel_late(future):
                try:
                    late = future.result()
                    if late.accepted:
                        late.cancel_goal_async()
                except Exception:
                    pass
            send.add_done_callback(cancel_late)
            raise
        handle = send.result()
        if not handle.accepted:
            raise PlanError('Nav2 rejected the request')
        self.goal_handle = handle
        result = handle.get_result_async()
        end = time.monotonic() + timeout
        while not result.done():
            self.guard()
            if time.monotonic() > end:
                self.cancel_handle()
                raise PlanError('Step timed out')
            yield
        self.goal_handle = None
        return result.result().status

    def on_nav_feedback(self, message):
        now = time.monotonic()
        if now - self.last_feedback < 2.0:
            return
        self.last_feedback = now
        distance = message.feedback.distance_remaining
        if math.isfinite(distance) and distance > 0.0:
            self.report('navigating', f'Nav2 distance remaining: {distance:.2f} m')

    # ------------------------------------------------------------------ motion helpers

    def nav_to(self, x, y, yaw, what):
        """Drive to a map pose; returns the TF-measured distance to it afterwards."""
        self.check_goal_free(x, y)
        pose = PoseStamped()
        pose.header.frame_id = self.param('map_frame')
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.preview.publish(pose)
        goal = NavigateToPose.Goal()
        goal.pose = pose
        self.report('moving', f'{what}: Nav2 goal ({x:.2f}, {y:.2f})')
        status = yield from self.run_action(self.nav, goal, float(self.param('step_timeout')), self.on_nav_feedback)
        if status != SUCCEEDED:
            raise PlanError(f'Nav2 could not reach ({x:.2f}, {y:.2f}) (status {status})')
        rx, ry = self.robot_xy()
        return math.hypot(x - rx, y - ry)

    def rotate(self, radians):
        goal = Spin.Goal()
        goal.target_yaw = float(radians)
        goal.time_allowance = Duration(seconds=30.0).to_msg()
        status = yield from self.run_action(self.spin_client, goal, 40.0)
        if status != SUCCEEDED:
            raise PlanError(f'Rotation failed (status {status}); something may be in the way')

    def drive_straight(self, meters):
        speed = float(self.param('move_speed_mps'))
        goal = (DriveOnHeading if meters > 0 else BackUp).Goal()
        goal.target = Point(x=abs(float(meters)))
        goal.speed = speed
        goal.time_allowance = Duration(seconds=abs(meters) / speed * 2.0 + 10.0).to_msg()
        client = self.drive_client if meters > 0 else self.backup_client
        status = yield from self.run_action(client, goal, abs(meters) / speed * 2.0 + 20.0)
        if status != SUCCEEDED:
            raise PlanError(f'Straight move failed (status {status}); something may be in the way')

    # ------------------------------------------------------------------ plan steps

    def run_plan(self, steps):
        for number, step in enumerate(steps, 1):
            self.report('step', f'{number}/{len(steps)}: {describe_step(step)}')
            yield from self.run_step(step)
        self.report('done', 'Plan complete')

    def run_step(self, step):
        action, target = step['action'], step['target']
        if action == 'look_around':
            yield from self.look_around()
        elif action == 'survey_room':
            yield from self.survey_room()
        elif action == 'find_object':
            yield from self.find_object(target)
        elif action == 'go_to_object':
            yield from self.go_to_object(target, step['stop_distance_m'])
        elif action == 'go_to_location':
            if target not in self.locations:
                raise PlanError(f"Unknown place '{target}'. Known: {', '.join(sorted(self.locations)) or 'none'}")
            x, y, yaw = self.locations[target]
            distance = yield from self.nav_to(x, y, yaw, f"go to '{target}'")
            self.report('arrived', f"At '{target}' (base is {distance:.2f} m from the goal)")
        elif action == 'go_to_point':
            x, y = float(step['x']), float(step['y'])
            rx, ry = self.robot_xy()
            yaw = math.atan2(y - ry, x - rx) if math.hypot(x - rx, y - ry) > 0.05 else 0.0
            distance = yield from self.nav_to(x, y, yaw, f'go to ({x:g}, {y:g})')
            self.report('arrived', f'Base is {distance:.2f} m from ({x:g}, {y:g})')
        elif action == 'move':
            yield from self.drive_straight(float(step['amount']))
        elif action == 'turn':
            yield from self.rotate(math.radians(float(step['amount'])))
        elif action == 'wait':
            yield from self.wait(float(step['amount']))
        elif action == 'report_objects':
            self.report('report', self.describe_objects(target or None))
        elif action == 'save_location':
            self.locations[target] = self.robot_pose()
            self.publish_locations()
            self.report('saved', f"Remembered this position as '{target}'")
        else:
            raise PlanError(f'Unsupported action: {action}')

    def look_around(self, until=None):
        """Rotate one full turn in steps. With ``until``, stop early once that object is known."""
        step = float(self.param('search_step_rad'))
        yield from self.settle()
        for _ in range(int(math.ceil(2.0 * math.pi / step))):
            if until is not None and self.is_known(until):
                return True
            yield from self.rotate(step)
            yield from self.settle()
        return until is not None and self.is_known(until)

    def survey_room(self):
        yield from self.look_around()
        for x, y in self.survey_points():
            try:
                yield from self.nav_to(x, y, 0.0, 'survey viewpoint')
            except (PlanError, ValueError):
                continue  # unreachable viewpoint; try the next one
            yield from self.look_around()

    def find_object(self, label):
        if self.is_known(label):
            self.report('found', f"'{label}' is already known")
            return
        self.report('searching', f"Looking for '{label}'")
        if (yield from self.look_around(until=label)):
            self.report('found', f"Found '{label}'")
            return
        for x, y in self.survey_points():
            try:
                yield from self.nav_to(x, y, 0.0, f"search for '{label}'")
            except (PlanError, ValueError):
                continue
            if (yield from self.look_around(until=label)):
                self.report('found', f"Found '{label}'")
                return
        raise PlanError(f"Could not find '{label}' after searching the room")

    def go_to_object(self, label, stop_distance):
        instance = self.best_instance(label)
        if instance is None:
            yield from self.find_object(label)
            instance = self.best_instance(label)
            if instance is None:
                raise PlanError(f"'{label}' is not known")
        for _ in range(3):
            goal = approach_pose(self.robot_xy(), (instance['x'], instance['y']), stop_distance)
            if goal is None:
                self.report('arrived', f"Already within {stop_distance:g} m of the {label}")
                return
            yield from self.nav_to(*goal, f"approach the {label}")
            if instance['live']:
                break
            # We drove to a remembered position: look again and refine if it is now visible.
            yield from self.settle()
            fresh = self.best_instance(label)
            if fresh is None or not fresh['live']:
                break
            instance = fresh
        rx, ry = self.robot_xy()
        distance = math.hypot(instance['x'] - rx, instance['y'] - ry)
        self.report('arrived', f"Base is {distance:.2f} m from the {label} "
                               f"({'seen live' if instance['live'] else 'remembered position'})")


def main():
    rclpy.init()
    node = TaskExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.request_cancel('Executor shutting down')
        # Allow cancellation messages to be dispatched before shutdown.
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
