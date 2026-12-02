#!/usr/bin/env python3
"""Frontier exploration using existing MBot SLAM and the AutoRob planner."""
import argparse
import base64
from collections import deque
import hashlib
import json
import math
import signal
import sys
import time

from mbot_bridge import MBot, Grid, finite, positive, port, plan, controller_path


def neighbors(i, width, height):
    x, y = i % width, i // width
    if x: yield i-1
    if x+1 < width: yield i+1
    if y: yield i-width
    if y+1 < height: yield i+width


def search(mask, start, width, height):
    parents, distances = {start: None}, {start: 0}
    queue = deque([start])
    while queue:
        i = queue.popleft()
        for j in neighbors(i, width, height):
            if mask[j] and j not in parents:
                parents[j] = i
                distances[j] = distances[i]+1
                queue.append(j)
    return parents, distances


def ray_cells(x, y, angle, reach, width, height):
    """Conservative supercover grid ray, starting at a cell center."""
    dx, dy = math.cos(angle), math.sin(angle)
    sx, sy = (1 if dx >= 0 else -1), (1 if dy >= 0 else -1)
    tx, ty = (abs(1/dx) if abs(dx) > 1e-12 else math.inf), (abs(1/dy) if abs(dy) > 1e-12 else math.inf)
    ax, ay = tx/2, ty/2
    yield y*width+x
    while min(ax, ay) <= reach:
        if abs(ax-ay) < 1e-10:
            for xx, yy in ((x+sx, y), (x, y+sy)):
                if 0 <= xx < width and 0 <= yy < height:
                    yield yy*width+xx
            x, y, ax, ay = x+sx, y+sy, ax+tx, ay+ty
        elif ax < ay:
            x, ax = x+sx, ax+tx
        else:
            y, ay = y+sy, ay+ty
        if not (0 <= x < width and 0 <= y < height): return
        yield y*width+x


def visible_unknown(raw, index, grid, sensor_range, rays=180):
    found = set()
    for n in range(rays):
        for i in ray_cells(index % grid.width, index // grid.width,
                           2*math.pi*n/rays, sensor_range/grid.resolution,
                           grid.width, grid.height):
            if raw[i] == 0:
                found.add(i)
                break  # no invented visibility through unknown obstacles
            if raw[i] < 128: break
    return found


class Snapshot:
    def __init__(self, data, pose, radius):
        self.grid = Grid.decode(data, radius)
        self.raw = base64.b64decode(data['cells'], validate=True)
        self.pose = {k: finite(pose[k]) for k in ('x', 'y', 'theta')}
        self.map_time, self.pose_time = data.get('utime'), pose.get('utime')
        self.signature = hashlib.sha256(self.raw).hexdigest()
        self.geometry = (self.grid.width, self.grid.height, self.grid.resolution,
                         self.grid.origin_x, self.grid.origin_y)
        x, y = self.grid.cell(self.pose['x'], self.pose['y'])
        self.start = y*self.grid.width+x

    def world(self, index):
        g = self.grid
        return (g.origin_x+(index % g.width+0.5)*g.resolution,
                g.origin_y+(index // g.width+0.5)*g.resolution)


class Freshness:
    def __init__(self, stale_timeout):
        self.timeout = stale_timeout
        self.last = {}
        self.geometry = None

    def check(self, snapshot):
        now = time.monotonic()
        if self.geometry is not None and self.geometry != snapshot.geometry:
            raise ValueError('map geometry changed; restart exploration in the new SLAM frame')
        self.geometry = snapshot.geometry
        for name, stamp in (('map', snapshot.map_time), ('pose', snapshot.pose_time)):
            if type(stamp) is not int or stamp <= 0:
                raise ValueError(f'{name} requires positive utime for autonomous exploration')
            previous, changed = self.last.get(name, (stamp, now))
            if stamp < previous:
                raise ValueError(f'{name} timestamp moved backwards; possible SLAM reset')
            if stamp > previous: changed = now
            if now-changed > self.timeout:
                raise TimeoutError(f'{name} timestamp stopped advancing')
            self.last[name] = (stamp, changed)


def select(snapshot, sensor_range, strategy='gain', excluded=()):
    g, raw, start = snapshot.grid, snapshot.raw, snapshot.start
    parents, distances = search(g.free, start, g.width, g.height)
    raw_reachable, _ = search([v >= 128 for v in raw], start, g.width, g.height)
    frontiers = {i for i in raw_reachable if any(raw[j] == 0 for j in neighbors(i, g.width, g.height))}
    if not frontiers:
        # A free component touching the allocation edge may extend off-map.
        edge = any(i % g.width in (0, g.width-1) or i // g.width in (0, g.height-1) for i in raw_reachable)
        return {'status': 'map_boundary' if edge else 'no_frontiers', 'frontiers': 0}
    # Cluster raw boundaries. Find reachable stand-off viewpoints near every
    # cluster; unknown remains blocked in the separate motion grid.
    remaining, candidates, clusters = set(frontiers), set(), 0
    while remaining:
        seed = min(remaining)
        remaining.remove(seed)
        cluster, queue = [seed], deque([seed])
        while queue:
            for j in neighbors(queue.popleft(), g.width, g.height):
                if j in remaining:
                    remaining.remove(j); cluster.append(j); queue.append(j)
        clusters += 1
    # One multi-source search gives the union of stand-off viewpoints without
    # repeating overlapping searches for thousands of tiny frontier clusters.
    queue = deque((i, 0) for i in frontiers)
    seen = set(frontiers)
    limit = math.ceil(sensor_range/g.resolution)
    while queue:
        i, depth = queue.popleft()
        if i in parents:
            candidates.add(i)
            continue
        if depth >= limit: continue
        for j in neighbors(i, g.width, g.height):
            if raw[j] >= 128 and j not in seen:
                seen.add(j); queue.append((j, depth+1))
    best = None
    for i in sorted(candidates):
        if i == start or snapshot.world(i) in excluded: continue
        gain = len(visible_unknown(raw, i, g, sensor_range))
        if not gain: continue
        distance = distances[i]*g.resolution
        score = -distance if strategy == 'nearest' else gain*g.resolution**2/(distance+0.25)
        key = (score, -distance, -i)
        if best is None or key > best[0]: best = (key, i, gain)
    if best is None:
        return {'status': 'unresolved_frontiers', 'frontiers': len(frontiers), 'clusters': clusters}
    _, target, gain = best
    route, i = [], target
    while i is not None:
        route.append(i); i = parents[i]
    return {'status': 'target', 'frontiers': len(frontiers), 'clusters': clusters,
            'goal': snapshot.world(target), 'gain_cells': gain,
            'route': list(reversed(route)), 'distance_m': distances[target]*g.resolution}


def acquire(robot, radius, freshness):
    data = robot.request('SLAM_MAP', 'occupancy_grid_t')
    pose = robot.request('SLAM_POSE', 'pose2D_t')
    snapshot = Snapshot(data, pose, radius)
    freshness.check(snapshot)
    return snapshot


def compact_path(path):
    """Remove only collinear interior points; preserve every turn and endpoint.

    The original dense path is retained separately for map validation.
    This does not smooth corners or introduce diagonal shortcuts.
    """
    points = path['path']
    kept = points[:1]
    for a, b, c in zip(points, points[1:], points[2:]):
        ab = (b['x']-a['x'], b['y']-a['y'])
        bc = (c['x']-b['x'], c['y']-b['y'])
        if abs(ab[0]*bc[1]-ab[1]*bc[0]) > 1e-12 or ab[0]*bc[0]+ab[1]*bc[1] <= 0:
            kept.append(b)
    if len(points) > 1: kept.append(points[-1])
    return {'path_length': len(kept), 'path': kept}


def arrival_tolerance(configured, initial_distance):
    # Progress is checked independently; do not silently tighten calibration.
    return configured


def segment_arrived(initial_distance, remaining, tolerance):
    required_progress = min(0.02, initial_distance*0.2)
    return remaining <= tolerance and initial_distance-remaining >= required_progress


def segment_count(points, resolution, nominal, maximum=None):
    count = max(1, int(nominal/resolution))
    if maximum is not None and len(points) > 1:
        upper = min(len(points)-1, max(count, int(maximum/resolution)))
        dx = points[1]['x']-points[0]['x']
        dy = points[1]['y']-points[0]['y']
        straight = 1
        for i in range(2, upper+1):
            ex = points[i]['x']-points[i-1]['x']
            ey = points[i]['y']-points[i-1]['y']
            if abs(dx*ey-dy*ex) > 1e-12 or dx*ex+dy*ey <= 0: break
            straight = i
        count = max(count, straight)
    return count


def validate_start_connection(planned_snapshot, latest, first, max_shift=0.1):
    """Allow small pose corrections only through a completely clear rectangle.

    Checking the entire cell rectangle conservatively includes every cell the
    connector could touch, including corner crossings. No obstacles are cleared.
    Return cells to keep checking while the segment executes.
    """
    shift = math.hypot(latest.pose['x']-planned_snapshot.pose['x'],
                       latest.pose['y']-planned_snapshot.pose['y'])
    if shift > max_shift:
        raise ValueError(f'pose changed {shift:.3f}m during planning (limit {max_shift:.3f}m); '
                         'check localization and restart exploration')
    g = latest.grid
    sx, sy = g.cell(latest.pose['x'], latest.pose['y'])
    ex, ey = g.cell(first['x'], first['y'])
    cells = [y*g.width+x for y in range(min(sy,ey),max(sy,ey)+1)
             for x in range(min(sx,ex),max(sx,ex)+1)]
    if any(not g.free[i] for i in cells):
        raise ValueError('updated start cannot connect safely to planned path; replan required')
    return shift, cells


def run(args, robot, emit, planner=plan):
    freshness = Freshness(args.stale_timeout)
    deadline = time.monotonic()+args.max_duration
    quiet, last_quiet_stamp, last_signature = 0, None, None
    attempted, motion = set(), False
    try:
        for cycle in range(args.max_cycles):
            if time.monotonic() >= deadline: raise TimeoutError('exploration duration exceeded')
            cycle_start = time.monotonic()
            snapshot = acquire(robot, args.robot_radius, freshness)
            acquired_at = time.monotonic()
            if snapshot.signature != last_signature:
                attempted.clear()
                last_signature = snapshot.signature
                quiet, last_quiet_stamp = 0, None
            decision = select(snapshot, args.sensor_range, args.strategy, attempted)
            emit({'event': 'decision', 'cycle': cycle, 'map_utime': snapshot.map_time,
                  'acquire_s': acquired_at-cycle_start, 'selection_s': time.monotonic()-acquired_at,
                  'pose': snapshot.pose, 'observed_cells': sum(v != 0 for v in snapshot.raw),
                  **{k: v for k, v in decision.items() if k != 'route'}})
            if decision['status'] == 'no_frontiers':
                if snapshot.map_time != last_quiet_stamp:
                    quiet += 1; last_quiet_stamp = snapshot.map_time
                if quiet >= args.completion_scans:
                    emit({'event': 'finished', 'status': 'complete_observable_component'})
                    return 0
                time.sleep(args.poll_interval)
                continue
            quiet, last_quiet_stamp = 0, None
            if decision['status'] != 'target':
                emit({'event': 'finished', 'status': decision['status']})
                return 2
            g, goal = snapshot.grid, decision['goal']
            planning_start = time.monotonic()
            planned = planner(g, snapshot.pose, goal, args.planner_host, args.planner_port, args.timeout)
            path = controller_path(g, planned, snapshot.pose, goal)
            count = segment_count(path['path'], g.resolution, args.step_distance,
                                  getattr(args, 'max_step_distance', None))
            path['path'] = path['path'][:count+1]
            path['path_length'] = len(path['path'])
            dense_path = path
            path = compact_path(dense_path)
            emit({'event': 'path', 'planning_s': time.monotonic()-planning_start, **path})
            if not args.execute:
                emit({'event': 'finished', 'status': 'plan_only'})
                return 0
            # Revalidate against a fresh map, including a bounded connector
            # for small settling motion or SLAM corrections across cell edges.
            latest = acquire(robot, args.robot_radius, freshness)
            shift, connector_cells = validate_start_connection(
                snapshot, latest, dense_path['path'][0], getattr(args, 'max_start_shift', 0.1))
            for point in dense_path['path']: latest.grid.cell(point['x'], point['y'])
            if latest.start != snapshot.start:
                emit({'event': 'start_revalidated', 'shift_m': shift,
                      'old_pose': snapshot.pose, 'new_pose': latest.pose,
                      'connector_cells': len(connector_cells)})
            target = path['path'][-1]
            initial_distance = math.hypot(latest.pose['x']-target['x'], latest.pose['y']-target['y'])
            tolerance = arrival_tolerance(args.goal_tolerance, initial_distance)
            if initial_distance <= tolerance:
                # Do not publish goals already inside the acceptance region or
                # claim motion occurred. Try another viewpoint on the next scan.
                attempted.add(tuple(goal))
                emit({'event': 'segment_skipped', 'reason': 'already_within_tolerance',
                      'remaining_m': initial_distance})
                time.sleep(args.scan_wait)
                continue
            motion = True
            robot.publish('CONTROLLER_PATH', 'path2D_t', path)
            emit({'event': 'segment_sent', 'target': target, 'initial_distance_m': initial_distance,
                  'arrival_tolerance_m': tolerance, 'timeout_s': args.segment_timeout})
            segment_deadline = min(deadline, time.monotonic()+args.segment_timeout)
            reached = False
            best_error, error = initial_distance, initial_distance
            next_report = 0
            while time.monotonic() < segment_deadline:
                time.sleep(args.poll_interval)
                poll_start = time.monotonic()
                latest = acquire(robot, args.robot_radius, freshness)
                if any(not latest.grid.free[i] for i in connector_cells):
                    raise ValueError('start connector lost footprint clearance')
                for point in dense_path['path']: latest.grid.cell(point['x'], point['y'])
                error = math.hypot(latest.pose['x']-target['x'], latest.pose['y']-target['y'])
                best_error = min(best_error, error)
                if time.monotonic() >= next_report:
                    emit({'event': 'segment_progress', 'pose': latest.pose,
                          'remaining_m': error, 'best_remaining_m': best_error,
                          'acquire_s': time.monotonic()-poll_start,
                          'arrival_tolerance_m': tolerance})
                    next_report = time.monotonic()+1
                if segment_arrived(initial_distance, error, tolerance):
                    reached = True
                    break
            if not reached:
                raise TimeoutError('path segment made insufficient progress: '
                    f'initial={initial_distance:.3f}m, remaining={error:.3f}m, '
                    f'best={best_error:.3f}m, tolerance={tolerance:.3f}m; '
                    'check controller waypoint acceptance and pose feedback')
            emit({'event': 'segment_reached', 'remaining_m': error})
            # Stop/cancel behavior must be verified on the actual controller.
            robot.stop()
            motion = False
            if len(planned['poses']) <= count+1:
                attempted.add(tuple(goal))
            time.sleep(args.scan_wait)
        raise TimeoutError('maximum exploration cycles exceeded')
    except BaseException:
        if motion:
            try: robot.stop()
            except Exception as error: emit({'event': 'stop_failed', 'error': str(error)})
        raise


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--host', required=True)
    p.add_argument('--port', type=port, default=5005)
    p.add_argument('--robot-radius', type=positive, required=True)
    p.add_argument('--sensor-range', type=positive, required=True, help='usable 360-degree range in meters')
    p.add_argument('--execute', action='store_true')
    p.add_argument('--controller-stop-verified', action='store_true',
                   help='confirm zero velocity cancels an active path on this robot')
    p.add_argument('--strategy', choices=('gain', 'nearest'), default='gain')
    p.add_argument('--planner-host', default='127.0.0.1')
    p.add_argument('--planner-port', type=port, default=9095)
    for name, default in [('timeout',5), ('stale-timeout',10), ('max-duration',600),
                          ('step-distance',0.3), ('segment-timeout',20), ('poll-interval',0.25),
                          ('scan-wait',0.5), ('goal-tolerance',0.03), ('max-start-shift',0.1)]:
        p.add_argument('--'+name, type=positive, default=default)
    p.add_argument('--max-step-distance', type=positive,
                   help='extend a segment along a known-clear straight run up to this distance')
    p.add_argument('--max-cycles', type=int, default=1000)
    p.add_argument('--completion-scans', type=int, default=3)
    p.add_argument('--log', help='append JSONL session events to this file')
    args = p.parse_args()
    if args.max_step_distance is not None and args.max_step_distance < args.step_distance:
        p.error('--max-step-distance must be >= --step-distance')
    if args.max_cycles < 1 or args.completion_scans < 2: p.error('cycles >= 1 and completion scans >= 2 required')
    if args.execute and not args.controller_stop_verified:
        p.error('--execute requires --controller-stop-verified; the bridge spec does not guarantee cancellation')
    if args.sensor_range <= args.robot_radius: p.error('sensor range must exceed robot radius')
    def interrupted(signum, frame): raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, interrupted)
    log = open(args.log, 'a') if args.log else None
    def emit(event):
        line = json.dumps(event, allow_nan=False)
        print(line, flush=True)
        if log: log.write(line+'\n'); log.flush()
    try:
        return run(args, MBot(args.host, args.port, args.timeout), emit)
    except KeyboardInterrupt:
        emit({'event': 'finished', 'status': 'interrupted'}); return 130
    except Exception as error:
        emit({'event': 'finished', 'status': 'error', 'error': str(error)}); return 1
    finally:
        if log: log.close()


if __name__ == '__main__':
    sys.exit(main())
