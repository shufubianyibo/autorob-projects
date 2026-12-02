"""Offline exploration regression tests; no robot or bound sockets required."""
import base64
import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
import mbot_explore as explore
from mbot_bridge import stamped
from simulate_exploration import Simulator, MAZES


def args(**updates):
    values = dict(robot_radius=0.04, sensor_range=0.8, stale_timeout=10,
        max_duration=20, max_cycles=100, completion_scans=3, poll_interval=0.0001,
        scan_wait=0.0001, strategy='gain', execute=False, planner_host='127.0.0.1',
        planner_port=9095, timeout=5, step_distance=0.2, segment_timeout=2,
        goal_tolerance=0.03)
    return SimpleNamespace(**{**values, **updates})


class Robot:
    def __init__(self):
        self.sim = Simulator()
        self.sim.scan()
        self.published = []
        self.stops = 0
        self.fail_after_send = False

    def request(self, channel, dtype):
        if self.fail_after_send and self.published: raise ValueError('sensor disconnected')
        self.sim.scan()
        s = self.sim.snapshot()
        if channel == 'SLAM_MAP':
            return {'width':s.grid.width,'height':s.grid.height,'num_cells':len(s.raw),
                    'meters_per_cell':s.grid.resolution,'origin_x':0,'origin_y':0,
                    'cells':base64.b64encode(s.raw).decode(),'utime':self.sim.tick}
        return {**s.pose,'utime':self.sim.tick}

    def publish(self, channel, dtype, payload):
        self.published.append(payload)
        for point in payload['path']:
            x, y = int(point['x']/self.sim.resolution), int(point['y']/self.sim.resolution)
            self.sim.position = y*self.sim.width+x
            assert self.sim.truth[self.sim.position] == 255
            self.sim.scan()

    def stop(self): self.stops += 1


def planner(grid, pose, goal, host, port, timeout):
    x, y = grid.cell(pose['x'],pose['y'])
    gx, gy = grid.cell(*goal)
    parents, _ = explore.search(grid.free, y*grid.width+x, grid.width, grid.height)
    i, route = gy*grid.width+gx, []
    while i is not None:
        route.append(stamped(grid.origin_x+(i % grid.width+0.5)*grid.resolution,
                             grid.origin_y+(i // grid.width+0.5)*grid.resolution))
        i = parents[i]
    return {'header':{'frame_id':'map'},'poses':list(reversed(route))}


class ExplorationTests(unittest.TestCase):
    def test_start_correction_across_cell_edge_is_allowed(self):
        from mbot_bridge import Grid
        grid = Grid(10,10,.025,0,0,[True]*100)
        old = SimpleNamespace(pose={'x':.0999,'y':.10})
        latest = SimpleNamespace(grid=grid,pose={'x':.1001,'y':.10})
        shift, cells = explore.validate_start_connection(old, latest, {'x':.0875,'y':.1125})
        self.assertAlmostEqual(shift,.0002)
        self.assertEqual(set(cells),{43,44})
        grid.free[43] = False
        with self.assertRaises(ValueError):
            explore.validate_start_connection(old, latest, {'x':.0875,'y':.1125})

    def test_start_connector_rejects_obstructed_corner_and_pose_jump(self):
        from mbot_bridge import Grid
        grid = Grid(10,10,.025,0,0,[True]*100)
        old = SimpleNamespace(pose={'x':.0875,'y':.0875})
        latest = SimpleNamespace(grid=grid,pose={'x':.1125,'y':.1125})
        grid.free[34] = False
        with self.assertRaisesRegex(ValueError,'connect safely'):
            explore.validate_start_connection(old, latest, {'x':.0875,'y':.0875})
        latest.pose['x'] = .24
        with self.assertRaisesRegex(ValueError,'pose changed'):
            explore.validate_start_connection(old, latest, {'x':.0875,'y':.0875})

    def test_compaction_keeps_corners_and_endpoint(self):
        points = [{'x':x,'y':y,'theta':0} for x,y in
                  [(0,0),(.025,0),(.05,0),(.05,.025),(.05,.05)]]
        result = explore.compact_path({'path_length':5,'path':points})
        self.assertEqual(result['path'],[points[0],points[2],points[4]])
        straight = explore.compact_path({'path_length':3,'path':points[:3]})
        self.assertEqual(straight['path'],[points[0],points[2]])

    def test_arrival_tolerance_not_tied_to_grid(self):
        self.assertEqual(explore.arrival_tolerance(.03,.125),.03)
        self.assertEqual(explore.arrival_tolerance(.05,.101),.05)
        self.assertTrue(explore.segment_arrived(.101,.046,.05))
        self.assertFalse(explore.segment_arrived(.101,.101,.15))
        self.assertFalse(explore.segment_arrived(.101,.06,.05))

    def test_longer_segments_stop_extension_at_corner(self):
        points = [{'x':x*.025,'y':0} for x in range(21)]
        self.assertEqual(explore.segment_count(points,.025,.15,.4),16)
        corner = points[:9]+[{'x':.2,'y':y*.025} for y in range(1,10)]
        self.assertEqual(explore.segment_count(corner,.025,.15,.4),8)

    def test_controller_stops_two_cm_short(self):
        robot, events = Robot(), []
        original = robot.request
        def request(channel, dtype):
            data = original(channel,dtype)
            if channel == 'SLAM_POSE' and robot.published:
                data['x'] += .02
            return data
        robot.request = request
        # A single successful segment followed by the cycle-budget exit.
        with self.assertRaisesRegex(TimeoutError,'cycles exceeded'):
            explore.run(args(execute=True,max_cycles=1),robot,events.append,planner)
        self.assertTrue(any(e['event']=='segment_reached' for e in events))

    def test_hidden_maze_coverage(self):
        for maze in ('branches','loop'):
            for strategy in ('gain','nearest'):
                with self.subTest(maze=maze,strategy=strategy):
                    result = Simulator(maze).run(strategy)
                    self.assertEqual(result['status'],'no_frontiers')
                    self.assertEqual(result['maze_free_coverage'],1)

    def test_unknown_and_walls_occlude_gain(self):
        sim = Simulator()
        sim.scan()
        s = sim.snapshot()
        index = 3*sim.width+3
        raw = bytearray([127]*len(s.raw))
        raw[index] = 255
        raw[index+2] = 0
        self.assertEqual(explore.visible_unknown(raw,index,s.grid,1),set())
        raw[index+1] = 0
        self.assertEqual(explore.visible_unknown(raw,index,s.grid,1),{index+1})

    def test_blocked_start_is_not_cleared(self):
        sim = Simulator()
        sim.scan()
        sim.radius = 1
        with self.assertRaisesRegex(ValueError,'clearance'): sim.snapshot()

    def test_narrow_passage_is_unresolved_not_complete(self):
        narrow = ['#####################', '#...................#',
                  '#...................#', '#....###########....#',
                  '#....###########....#', '#....###########....#',
                  '#...................#', '#...................#',
                  '#####################']
        with patch.dict(MAZES, {'narrow':narrow}):
            result = Simulator('narrow').run()
        self.assertEqual(result['status'],'unresolved_frontiers')
        self.assertLess(result['maze_free_coverage'],1)

    def test_failed_candidates_not_complete(self):
        sim = Simulator(); sim.scan(); s = sim.snapshot()
        excluded = {s.world(i) for i in range(len(s.raw))}
        decision = explore.select(s,sim.range,excluded=excluded)
        self.assertEqual(decision['status'],'unresolved_frontiers')

    def test_map_boundary_not_complete(self):
        sim = Simulator(); sim.scan(); s = sim.snapshot()
        s.raw = bytes([255]*len(s.raw))
        self.assertEqual(explore.select(s,sim.range)['status'],'map_boundary')

    def test_timestamp_stale_and_reset(self):
        sim = Simulator(); sim.scan(); s = sim.snapshot()
        fresh = explore.Freshness(2)
        with patch.object(explore.time,'monotonic',return_value=0): fresh.check(s)
        with patch.object(explore.time,'monotonic',return_value=3):
            with self.assertRaisesRegex(TimeoutError,'stopped advancing'): fresh.check(s)
        s.map_time = 0
        with self.assertRaisesRegex(ValueError,'positive utime'): fresh.check(s)
        s.map_time = 10; s.pose_time = 10
        fresh = explore.Freshness(2); fresh.check(s)
        s.map_time = 9
        with self.assertRaisesRegex(ValueError,'backwards'): fresh.check(s)
        s.map_time = 11
        s.geometry = (1,2,3,4,5)
        with self.assertRaisesRegex(ValueError,'geometry changed'): fresh.check(s)

    def test_frozen_scans_do_not_count_as_completion(self):
        robot = Robot()
        robot.sim.observed[:] = robot.sim.truth
        original = robot.request
        def frozen(channel, dtype):
            result = original(channel,dtype)
            result['utime'] = 1
            return result
        robot.request = frozen
        with self.assertRaisesRegex(TimeoutError,'stopped advancing'):
            explore.run(args(stale_timeout=0.01,max_cycles=1000),robot,lambda e:None,planner)
        self.assertFalse(robot.published)

    def test_planner_failure_does_not_publish(self):
        robot = Robot()
        def fail(*a): raise ValueError('planner unavailable')
        with self.assertRaisesRegex(ValueError,'planner unavailable'):
            explore.run(args(execute=True),robot,lambda e:None,fail)
        self.assertFalse(robot.published)

    def test_plan_only_never_publishes(self):
        robot, events = Robot(), []
        self.assertEqual(explore.run(args(),robot,events.append,planner),0)
        self.assertFalse(robot.published)
        self.assertEqual(events[-1]['status'],'plan_only')
        self.assertEqual(len([e for e in events if e['event']=='path']),1)

    def test_execution_loop_completes(self):
        robot, events = Robot(), []
        self.assertEqual(explore.run(args(execute=True),robot,events.append,planner),0)
        self.assertTrue(robot.published)
        self.assertEqual(robot.stops,len(robot.published))
        self.assertEqual(events[-1]['status'],'complete_observable_component')
        self.assertEqual(sum(v==255 for v in robot.sim.observed),sum(v==255 for v in robot.sim.truth))
        self.assertTrue(all(p['path_length']<=3 for p in robot.published))

    def test_sensor_error_after_publish_attempts_stop(self):
        robot = Robot(); robot.fail_after_send = True
        with self.assertRaisesRegex(ValueError,'sensor disconnected'):
            explore.run(args(execute=True),robot,lambda e:None,planner)
        self.assertEqual(robot.stops,1)

    def test_unresponsive_controller_times_out_and_stops(self):
        robot = Robot()
        robot.publish = lambda channel,dtype,payload: robot.published.append(payload)
        with self.assertRaisesRegex(TimeoutError,'insufficient progress'):
            explore.run(args(execute=True,segment_timeout=0.02),robot,lambda e:None,planner)
        self.assertEqual(robot.stops,1)

    def test_no_progress_cycle_budget(self):
        with self.assertRaisesRegex(TimeoutError,'cycles exceeded'):
            explore.run(args(execute=True,max_cycles=1),Robot(),lambda e:None,planner)


if __name__ == '__main__': unittest.main()
