#!/usr/bin/env python3
"""Focused checks for the eight suspected grading failures. No feature changes."""
import copy
import math
import sys
import time
sys.dont_write_bytecode = True
from test_project import Client, grid, arguments, publish, bfs, validate_path
from test_hardening import runtime


def run():
    c, paths = Client(), Client()
    paths.subscribe('/path')
    counts = {'success': 0, 'failure': 0}
    latencies = []

    def request(m, start, goal, args=None, expected=None):
        payload = args if args is not None else arguments(m, start, goal)
        reachable = bfs(m, start, goal) is not None if expected is None else expected
        before = time.monotonic()
        reply = c.call('/plan_path', payload, identity=['edge', sum(counts.values())])
        elapsed = time.monotonic() - before
        assert reply['result'] is reachable, (payload, reply)
        if reachable:
            validate_path(m, start, goal, reply, paths.receive())
            counts['success'] += 1
        else:
            assert elapsed < 1.0, ('failure exceeded one-second test budget', elapsed, payload)
            latencies.append(elapsed)
            counts['failure'] += 1
        # The first barrier ensures the planner handler has finished, including
        # any publication. The second detects queued publications on the subscriber.
        assert c.call('/heapify', {'values': []})['result']
        assert paths.call('/heapify', {'values': []})['result']
        paths.quiet(0.15 if not reachable else 0.002)
        return reply

    try:
        m = grid()
        request(m, (0, 0), (1, 0), expected=False)
        print('PASS 8: no-map failure is prompt and publishes nothing', flush=True)

        for resolution in (0.25, 0.1, 2.5):
            m = grid(3, 3, origin=(-4.5, -7.25), resolution=resolution)
            publish(c, m)
            for cell in ((0, 0), (1, 1), (2, 2)):
                reply = request(m, cell, cell)
                assert len(reply['values']['plan']['poses']) == 1
            args = arguments(m, (1, 1), (1, 1))
            for which, fraction in [('start', 0.1), ('goal', 0.9)]:
                p = args[which]['pose']['position']
                p['x'] = -4.5 + (1+fraction)*resolution
                p['y'] = -7.25 + (1+fraction)*resolution
            assert len(request(m, (1, 1), (1, 1), args)['values']['plan']['poses']) == 1
        print('PASS 1/7: exact and same-cell endpoints return/publish one centered pose', flush=True)

        for origin in ((-4.5, -7.25), (3.5, 9.25)):
            m = grid(3, 2, origin=origin, resolution=0.25)
            publish(c, m)
            for which in ('start', 'goal'):
                for axis, base, extent in [('x', origin[0], 3), ('y', origin[1], 2)]:
                    for outside in (math.nextafter(base, -math.inf), base+extent*0.25):
                        args = arguments(m, (0, 0), (1, 1))
                        args[which]['pose']['position'][axis] = outside
                        request(m, (0, 0), (1, 1), args, expected=False)
                args = arguments(m, (0, 0), (0, 0))
                args[which]['pose']['position'].update(x=origin[0], y=origin[1])
                request(m, (0, 0), (0, 0), args)
            request(m, (2, 1), (0, 0))
        print('PASS 2/8: both axes/endpoints, lower floor boundaries and exclusive upper bounds', flush=True)

        for occupancy in (0, 1, 49, 50, 100, -1):
            m = grid(3, 1, [0, occupancy, 0])
            publish(c, m)
            for start, goal in [((0, 0), (2, 0)), ((1, 0), (0, 0)),
                                ((0, 0), (1, 0)), ((1, 0), (1, 0))]:
                request(m, start, goal)
        print('PASS 1/5/8: occupancy endpoints, corridor cells and blocked start==goal', flush=True)

        a = grid(5, 3)
        b = grid(5, 3)
        for y in range(3): b['data'][y*5+2] = 100
        other = grid(2, 4, origin=(8.0, -10.0), resolution=0.2)
        for _ in range(4):
            for m, goal in [(a, (4, 2)), (b, (4, 2)), (a, (4, 2)),
                            (other, (1, 3)), (a, (4, 2))]:
                publish(c, m)
                request(m, (0, 0), goal)
                request(m, goal, (0, 0))
        bad = copy.deepcopy(b); bad['data'].pop()
        publish(c, bad)
        request(a, (0, 0), (4, 2))
        print('PASS 3/4: repeated A-B-A and resized maps, reverse plans, success-failure-success', flush=True)

        maze = grid(15, 15)
        for x in (2, 5, 8, 11):
            gap = 14 if x in (2, 8) else 0
            for y in range(15):
                if y != gap: maze['data'][y*15+x] = 50
        assert bfs(maze, (0, 0), (14, 14)) > 28
        publish(c, maze)
        request(maze, (0, 0), (14, 14))
        request(maze, (14, 14), (0, 0))
        print('PASS 6/7: forced-detour maze is BFS-optimal with identical response/publication', flush=True)
        print(f'PASS all eight hypotheses: {counts}; maximum failure latency {max(latencies):.6f}s', flush=True)
    finally:
        c.close(); paths.close()


if __name__ == '__main__':
    with runtime():
        run()
