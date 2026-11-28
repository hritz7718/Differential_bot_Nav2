#!/usr/bin/env python3
"""What the robot has seen and where it can look. Pure logic, no ROS imports."""

import math

import numpy as np

FREE_BELOW = 50  # occupancy values in [0, 50) count as free; -1 is unknown


class ObjectMemory:
    """Map-frame object sightings, merged by label and proximity.

    Each detection updates the nearest remembered object of the same label
    within ``merge_radius_m`` or creates a new one. An object only counts as
    *known* after ``min_sightings`` detections, which filters single-frame
    false positives. Entries expire after ``ttl_s`` without a sighting.
    """

    def __init__(self, merge_radius_m=0.6, ttl_s=600.0, min_sightings=2):
        self.merge_radius_m = merge_radius_m
        self.ttl_s = ttl_s
        self.min_sightings = min_sightings
        self.items = []

    def update(self, label, x, y, confidence, now):
        best, best_distance = None, self.merge_radius_m
        for item in self.items:
            distance = math.hypot(item['x'] - x, item['y'] - y)
            if item['label'] == label and distance <= best_distance:
                best, best_distance = item, distance
        if best is None:
            self.items.append({'label': label, 'x': x, 'y': y, 'confidence': confidence,
                               'sightings': 1, 'last_seen': now})
            return
        best['x'] = 0.7 * best['x'] + 0.3 * x
        best['y'] = 0.7 * best['y'] + 0.3 * y
        best['confidence'] = max(best['confidence'], confidence)
        best['sightings'] += 1
        best['last_seen'] = now

    def prune(self, now):
        self.items = [i for i in self.items if now - i['last_seen'] <= self.ttl_s]

    def known(self, label=None):
        return [i for i in self.items
                if i['sightings'] >= self.min_sightings and (label is None or i['label'] == label)]

    def nearest(self, label, xy):
        candidates = self.known(label)
        if not candidates:
            return None
        return min(candidates, key=lambda i: math.hypot(i['x'] - xy[0], i['y'] - xy[1]))

    def clear(self):
        self.items = []


def summarize(entries, robot_xy, now, visible_within_s=2.0):
    """Group entries by label: [(label, count, nearest_distance_m, visible_now)], nearest first."""
    groups = {}
    for entry in entries:
        distance = math.hypot(entry['x'] - robot_xy[0], entry['y'] - robot_xy[1])
        count, nearest, visible = groups.get(entry['label'], (0, math.inf, False))
        groups[entry['label']] = (count + 1, min(nearest, distance),
                                  visible or now - entry['last_seen'] <= visible_within_s)
    return sorted(((label, *values) for label, values in groups.items()), key=lambda g: g[2])


def format_summary(groups):
    parts = []
    for label, count, nearest, visible in groups:
        text = f'{label}' + (f' x{count}' if count > 1 else '') + f' ({nearest:.1f} m away'
        parts.append(text + (', in view now)' if visible else ')'))
    return ', '.join(parts)


def _erode(mask):
    out = mask.copy()
    out[1:, :] &= mask[:-1, :]
    out[:-1, :] &= mask[1:, :]
    out[:, 1:] &= mask[:, :-1]
    out[:, :-1] &= mask[:, 1:]
    out[0, :] = out[-1, :] = False
    out[:, 0] = out[:, -1] = False
    return out


def survey_viewpoints(occupancy, resolution, origin_xy, robot_xy, spacing_m=3.0,
                      max_points=6, clearance_m=0.35):
    """Spread viewpoints over the free space of a map for look-around stops.

    ``occupancy`` is a 2D array (row = y, column = x) of OccupancyGrid values.
    Cells closer than ``clearance_m`` to an obstacle or unknown cell are
    excluded. Points are chosen farthest-first until every free cell is within
    ``spacing_m`` of the robot or a chosen point, then ordered by nearest
    neighbour starting at the robot. Returns a list of (x, y) in the map frame.
    """
    grid = np.asarray(occupancy)
    free = (grid >= 0) & (grid < FREE_BELOW)
    for _ in range(max(1, int(math.ceil(clearance_m / resolution)))):
        free = _erode(free)
    cells = np.argwhere(free)
    if len(cells) == 0:
        return []
    if len(cells) > 4000:
        cells = cells[::len(cells) // 4000 + 1]
    xs = origin_xy[0] + (cells[:, 1] + 0.5) * resolution
    ys = origin_xy[1] + (cells[:, 0] + 0.5) * resolution
    distance = np.hypot(xs - robot_xy[0], ys - robot_xy[1])
    chosen = []
    while len(chosen) < max_points:
        index = int(np.argmax(distance))
        if distance[index] < spacing_m:
            break
        chosen.append((float(xs[index]), float(ys[index])))
        distance = np.minimum(distance, np.hypot(xs - xs[index], ys - ys[index]))
    ordered, current = [], tuple(robot_xy)
    while chosen:
        nearest = min(range(len(chosen)),
                      key=lambda k: math.hypot(chosen[k][0] - current[0], chosen[k][1] - current[1]))
        current = chosen.pop(nearest)
        ordered.append(current)
    return ordered
