#!/usr/bin/env python3
"""External integration checks. Run after make build; port 9095 must be unused."""
import collections
import concurrent.futures
import copy
import json
import math
import os
from pathlib import Path
import random
import select
import signal
import socket
import subprocess
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
ADDRESS = ('127.0.0.1', 9095)


class Client:
    def __init__(self):
        self.socket = socket.create_connection(ADDRESS, timeout=5)
        self.buffer = b''

    def send(self, **message):
        self.socket.sendall(json.dumps(message).encode() + b'\n')

    def receive(self, timeout=5):
        deadline = time.monotonic() + timeout
        while b'\n' not in self.buffer:
            self.socket.settimeout(max(0.001, deadline - time.monotonic()))
            chunk = self.socket.recv(65536)
            assert chunk, 'unexpected disconnect'
            self.buffer += chunk
        line, self.buffer = self.buffer.split(b'\n', 1)
        return json.loads(line)

    def quiet(self, timeout=0.03):
        assert not self.buffer, self.buffer
        assert not select.select([self.socket], [], [], timeout)[0], 'unexpected publication'

    def subscribe(self, topic):
        self.send(op='subscribe', topic=topic, type='test/Message', id='sub')
        assert self.receive()['level'] == 'info'

    def call(self, service, args, identity='call'):
        self.send(op='call_service', service=service, args=args, id=identity)
        reply = self.receive()
        assert reply['op'] == 'service_response' and reply['service'] == service
        assert reply['id'] == identity
        return reply

    def close(self):
        self.socket.close()


def grid(w=4, h=3, data=None, origin=(-1, 2), resolution=0.5):
    return {'header': {'frame_id': 'map'}, 'info': {
        'width': w, 'height': h, 'resolution': resolution,
        'origin': {'position': {'x': origin[0], 'y': origin[1], 'z': 0},
                   'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1}}},
        'data': [0] * (w*h) if data is None else data}


def pose(m, cell):
    info = m['info']
    origin = info['origin']['position']
    return {'header': {'frame_id': 'map'}, 'pose': {
        'position': {'x': origin['x'] + (cell[0]+0.5)*info['resolution'],
                     'y': origin['y'] + (cell[1]+0.5)*info['resolution'], 'z': 0},
        'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1}}}


def arguments(m, start, goal):
    return {'start': pose(m, start), 'goal': pose(m, goal), 'tolerance': 0.0}


def bfs(m, start, goal):
    w, h = m['info']['width'], m['info']['height']
    def free(p):
        x, y = p
        return 0 <= x < w and 0 <= y < h and 0 <= m['data'][y*w+x] < 50
    if not free(start) or not free(goal):
        return None
    queue = collections.deque([(start, 0)])
    seen = {start}
    while queue:
        p, distance = queue.popleft()
        if p == goal:
            return distance
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            q = p[0]+dx, p[1]+dy
            if free(q) and q not in seen:
                seen.add(q)
                queue.append((q, distance+1))
    return None


def validate_path(m, start, goal, reply, publication):
    plan = reply['values']['plan']
    assert publication == {'op': 'publish', 'topic': '/path', 'msg': plan}
    assert plan['header']['frame_id'] == 'map'
    assert len(plan['poses']) == bfs(m, start, goal) + 1
    info = m['info']
    origin = info['origin']['position']
    cells = []
    for stamped in plan['poses']:
        assert stamped['header']['frame_id'] == 'map'
        p = stamped['pose']['position']
        cell = (math.floor((p['x']-origin['x'])/info['resolution']),
                math.floor((p['y']-origin['y'])/info['resolution']))
        expected = pose(m, cell)['pose']
        assert math.isclose(p['x'], expected['position']['x'], abs_tol=1e-10)
        assert math.isclose(p['y'], expected['position']['y'], abs_tol=1e-10)
        assert p['z'] == 0 and stamped['pose']['orientation'] == expected['orientation']
        assert 0 <= cell[0] < info['width'] and 0 <= cell[1] < info['height']
        assert 0 <= m['data'][cell[1]*info['width']+cell[0]] < 50
        if cells:
            assert abs(cells[-1][0]-cell[0])+abs(cells[-1][1]-cell[1]) == 1
        cells.append(cell)
    assert cells[0] == start and cells[-1] == goal


def publish(client, m):
    client.send(op='advertise', topic='/map', type='nav_msgs/OccupancyGrid')
    client.send(op='publish', topic='/map', msg=m)
    # Same-connection service call is a barrier after all map callbacks finish.
    assert client.call('/heapify', {'values': []})['result']


def check_plan(client, paths, m, start, goal, identity='plan', args=None):
    expected = bfs(m, start, goal)
    reply = client.call('/plan_path', args or arguments(m, start, goal), identity)
    assert reply['result'] == (expected is not None), reply
    if expected is None:
        paths.quiet()
    else:
        validate_path(m, start, goal, reply, paths.receive())
        paths.quiet(0.001)
    return reply


def run_checks():
    client, paths = Client(), Client()
    paths.subscribe('/path')
    m = grid()
    assert not client.call('/plan_path', arguments(m, (0, 0), (1, 0)))['result']
    paths.quiet()
    print('PASS missing map and no failure publication', flush=True)

    maps = Client()
    maps.subscribe('/map')
    subprocess.run(['make', 'map'], cwd=ROOT, check=True, timeout=5)
    observed = maps.receive()
    assert observed['topic'] == '/map'
    own = observed['msg']
    assert len(own['data']) == own['info']['width'] * own['info']['height']
    assert own['info']['origin']['orientation'] == {'x': 0, 'y': 0, 'z': 0, 'w': 1}
    maps.quiet()
    maps.close()
    check_plan(client, paths, own, (0, 0), (3, 3))
    print('PASS make map external publication and student-map planning', flush=True)

    m = grid(data=[0, 49, 50, 0, 0, -1, 100, 0, 0, 0, 0, 0])
    publish(client, m)
    for start, goal in [((0, 0), (3, 0)), ((0, 0), (1, 0)), ((1, 0), (1, 0)),
                        ((0, 0), (2, 0)), ((1, 1), (0, 0)), ((0, 0), (1, 1)),
                        ((-1, 0), (0, 0)), ((0, 0), (4, 0)), ((0, 0), (0, 3))]:
        check_plan(client, paths, m, start, goal)
    # An x just below the origin must floor to -1, not truncate to zero.
    args = arguments(m, (0, 0), (1, 0))
    args['start']['pose']['position']['x'] = -1.00001
    assert not client.call('/plan_path', args)['result']
    paths.quiet()
    args = arguments(m, (0, 0), (1, 0))
    args['start']['pose']['position'].update(x=-0.99, y=2.01)
    args['tolerance'] = 5.0
    check_plan(client, paths, m, (0, 0), (1, 0), args=args)
    for args in [None, [], {}, {'start': {}, 'goal': {}, 'tolerance': 0},
                 dict(arguments(m, (0, 0), (1, 0)), tolerance='bad')]:
        assert not client.call('/plan_path', args)['result']
        paths.quiet()
    print('PASS occupancy thresholds, geometry, endpoints, tolerance and malformed args', flush=True)

    invalid = []
    for key, value in [('width', 0), ('height', -1), ('width', 1.5),
                       ('width', True), ('width', 1e100), ('resolution', 0)]:
        bad = copy.deepcopy(m); bad['info'][key] = value; invalid.append(bad)
    for data in [[], [0]*13, [0]*11+['x'], [0]*11+[0.5], [0]*11+[True]]:
        bad = copy.deepcopy(m); bad['data'] = data; invalid.append(bad)
    for key in ['header', 'info', 'data']:
        bad = copy.deepcopy(m); del bad[key]; invalid.append(bad)
    bad = copy.deepcopy(m); del bad['info']['origin']['orientation']; invalid.append(bad)
    bad = copy.deepcopy(m); bad['info']['origin']['orientation']['z'] = 0.5; invalid.append(bad)
    for bad in invalid:
        publish(client, bad)
        check_plan(client, paths, m, (0, 0), (3, 0))
    for replacement in [grid(2, 2, [0, 50, -1, 0]), grid(1, 1),
                        grid(3, 1, origin=(12, -7), resolution=2.5)]:
        publish(client, replacement)
        check_plan(client, paths, replacement, (0, 0),
                   (replacement['info']['width']-1, replacement['info']['height']-1))
    print('PASS invalid map preservation, replacement, disconnected and single-cell maps', flush=True)

    rng = random.Random(41)
    for i in range(80):
        w, h = rng.randint(2, 16), rng.randint(2, 16)
        m = grid(w, h, [rng.choice([0, 0, 0, 49, 50, -1, 100]) for _ in range(w*h)],
                 origin=(-3.5, 4.25), resolution=rng.choice([0.25, 0.5, 1, 2]))
        start, goal = (rng.randrange(w), rng.randrange(h)), (rng.randrange(w), rng.randrange(h))
        m['data'][start[1]*w+start[0]] = m['data'][goal[1]*w+goal[0]] = 0
        publish(client, m)
        check_plan(client, paths, m, start, goal, identity={'random': i})
    print('PASS 80 seeded BFS optimality comparisons', flush=True)

    m = grid(20, 20)
    publish(client, m)
    def concurrent_call(i):
        c = Client()
        try:
            return c.call('/plan_path', arguments(m, (0, i), (19, 19-i)), ['parallel', i])
        finally:
            c.close()
    with concurrent.futures.ThreadPoolExecutor(max_workers=6) as pool:
        replies = list(pool.map(concurrent_call, range(6)))
    publications = [paths.receive() for _ in replies]
    for i, reply in enumerate(replies):
        publication = next(p for p in publications if p['msg'] == reply['values']['plan'])
        validate_path(m, (0, i), (19, 19-i), reply, publication)
    paths.quiet()
    print('PASS concurrent planning and opaque request IDs', flush=True)

    for numbers in [[], [3, 1, 2, 1], [-1.25, 3.5, -1.25, 0]]:
        heap = client.call('/heapify', {'values': numbers})['values']['heap']
        assert sorted(heap) == sorted(numbers)
        assert all(heap[(i-1)//2] <= heap[i] for i in range(1, len(heap)))
        assert client.call('/heap_sort', {'numbers': numbers})['values']['sorted'] == sorted(numbers)
    assert not client.call('/heap_sort', {'numbers': [1, 'x']})['result']
    assert not client.call('/missing', {})['result']
    other = Client(); other.subscribe('/unrelated')
    client.socket.sendall(b'{bad-json}\n')
    assert client.receive()['level'] == 'error'
    client.send(op='advertise', topic='/isolated', type='test/Message')
    client.send(op='publish', topic='/isolated', msg={'x': 1})
    other.quiet(); other.close()
    print('PASS heap and focused protocol regressions', flush=True)

    # An external provider observes and services every frontier selection. Pause
    # the first reply while publishing a replacement to test snapshot isolation.
    provider = Client()
    provider.send(op='advertise_service', service='/heap_sort', type='test/Sort')
    assert provider.receive()['level'] == 'info'
    started, release = threading.Event(), threading.Event()
    calls, errors = [], []
    def serve_sort():
        try:
            while True:
                request = provider.receive()
                if request.get('op') != 'call_service':
                    continue
                calls.append(request['args']['numbers'])
                if len(calls) == 1:
                    started.set()
                    assert release.wait(2)
                provider.send(op='service_response', service='/heap_sort', id=request['id'],
                              values={'sorted': sorted(calls[-1])}, result=True)
                if len(calls) == 7:  # 4x4 corner-to-corner path expands seven cells.
                    break
        except Exception as error:
            errors.append(error)
    old = grid(4, 4)
    publish(client, old)
    worker = threading.Thread(target=serve_sort)
    worker.start()
    client.send(op='call_service', service='/plan_path', id='snapshot',
                args=arguments(old, (0, 0), (3, 3)))
    assert started.wait(2)
    replacement = grid(1, 1)
    publisher = Client(); publish(publisher, replacement); publisher.close()
    release.set()
    reply = client.receive()
    validate_path(old, (0, 0), (3, 3), reply, paths.receive())
    worker.join(3)
    assert not worker.is_alive() and not errors and len(calls) == 7, errors
    assert any(len(values) > 1 for values in calls)
    assert not client.call('/plan_path', arguments(old, (0, 0), (3, 3)))['result']
    paths.quiet()
    print('PASS observable heap_sort dependency and in-flight map snapshot', flush=True)

    for sorted_values in [[], [999], ["bad"]]:
        client.send(op='call_service', service='/plan_path', id='bad-sort',
                    args=arguments(replacement, (0, 0), (0, 0)))
        forwarded = provider.receive()
        provider.send(op='service_response', service='/heap_sort', id=forwarded['id'],
                      values={'sorted': sorted_values}, result=True)
        assert not client.receive()['result']
        paths.quiet()
    print('PASS malformed heap provider results fail without publication', flush=True)

    # Registered but unresponsive provider must produce bounded ordinary failure.
    before = time.monotonic()
    assert not client.call('/plan_path', arguments(replacement, (0, 0), (0, 0)))['result']
    assert time.monotonic()-before < 4.5
    paths.quiet()
    provider.close()
    # Explicitly finish provider cleanup before testing the missing dependency.
    time.sleep(0.1)
    assert not client.call('/plan_path', arguments(replacement, (0, 0), (0, 0)))['result']
    paths.quiet()
    client.close(); paths.close()
    print('PASS heap provider timeout/disconnect without failure publication', flush=True)


def main():
    probe = socket.socket()
    try:
        probe.bind(ADDRESS)
    except PermissionError as error:
        raise SystemExit(f'Local TCP binding is not permitted: {error}')
    except OSError as error:
        raise SystemExit(f'Cannot reserve port 9095; refusing to launch a runtime: {error}')
    finally:
        probe.close()
    assert subprocess.run(['make', 'map'], cwd=ROOT, capture_output=True, timeout=5).returncode != 0
    command = [os.environ['AUTOROB_RUNTIME']] if 'AUTOROB_RUNTIME' in os.environ else ['make', 'run']
    process = subprocess.Popen(command, cwd=ROOT, start_new_session=True,
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        deadline = time.monotonic()+10
        while True:
            assert process.poll() is None, process.stdout.read()
            try:
                ready = Client(); ready.close(); break
            except OSError:
                assert time.monotonic() < deadline, 'startup timeout'
                time.sleep(0.05)
        failed = subprocess.run(['make', 'run'], cwd=ROOT, capture_output=True, timeout=5)
        assert failed.returncode != 0 and b'Runtime startup failed' in failed.stderr
        print('PASS foreground launch, occupied-port failure and absent-runtime make map', flush=True)
        run_checks()
    finally:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            output, _ = process.communicate(timeout=6)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.communicate()
            raise AssertionError('runtime did not terminate cleanly')
        assert 'Sanitizer' not in output and 'runtime error:' not in output, output
        print(output.strip())
    try:
        leftover = socket.create_connection(ADDRESS, timeout=0.2)
    except OSError:
        pass
    else:
        leftover.close()
        raise AssertionError('runtime listener survived termination')
    print('PASS clean process-group termination; all integration checks passed')


if __name__ == '__main__':
    main()
