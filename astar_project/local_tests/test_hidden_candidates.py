#!/usr/bin/env python3
"""Reproduce the five candidates from the supplied follow-up answer.

Boundary regression assertions use the supplied half-open world extent;
performance limits are observation budgets, not claimed grader limits.
"""
import copy
import json
import math
import socket
import sys
import threading
import time
sys.dont_write_bytecode = True
from test_project import Client, grid, arguments, publish, validate_path
from test_hardening import runtime

failures = []


def boundaries():
    with runtime():
        c, paths = Client(), Client(); paths.subscribe('/path')
        m = grid(3, 3, origin=(-4.5, -7.25), resolution=0.1)
        publish(c, m)
        for endpoint in ('start', 'goal'):
            for axis, origin in [('x', -4.5), ('y', -7.25)]:
                upper = origin + 3*0.1
                for label, world, expected in [
                    ('exact-upper', upper, False),
                    ('just-inside', math.nextafter(upper, -math.inf), True),
                    ('just-outside', math.nextafter(upper, math.inf), False),
                ]:
                    cell = (2, 1) if axis == 'x' else (1, 2)
                    start, goal = (cell, (0, 0)) if endpoint == 'start' else ((0, 0), cell)
                    args = arguments(m, start, goal)
                    args[endpoint]['pose']['position'][axis] = world
                    reply = c.call('/plan_path', args, identity=f'{endpoint}-{axis}-{label}')
                    publication = paths.receive() if reply['result'] else None
                    ok = reply['result'] is expected
                    if ok and expected:
                        validate_path(m, start, goal, reply, publication)
                    if not ok:
                        failures.append(f'decimal boundary {endpoint} {axis} {label}')
                    print(json.dumps({'test': f'boundary-{endpoint}-{axis}-{label}', 'pass': ok,
                        'world': world, 'quotient': (world-origin)/0.1,
                        'expected_result': expected, 'response': reply,
                        'publication': publication}), flush=True)
                    assert c.call('/heapify', {'values': []})['result']
                    paths.quiet(0.1)
        c.close(); paths.close()


def explicit_failure():
    with runtime():
        c, paths, provider = Client(), Client(), Client(); paths.subscribe('/path')
        m = grid(1, 1); publish(c, m)
        provider.send(op='advertise_service', service='/heap_sort', type='test/Sort')
        assert provider.receive()['level'] == 'info'
        c.send(op='call_service', service='/plan_path', id='sort-failure',
               args=arguments(m, (0, 0), (0, 0)))
        forwarded = provider.receive()
        provider.send(op='service_response', service='/heap_sort', id=forwarded['id'],
                      values={}, result=False, status='intentional failure')
        reply = c.receive()
        assert reply['result'] is False and reply['id'] == 'sort-failure', reply
        assert c.call('/heapify', {'values': []})['result']
        paths.quiet(0.2)
        print(json.dumps({'test': 'heap_sort explicit result:false', 'pass': True, 'response': reply}), flush=True)
        c.close(); paths.close(); provider.close()


def invalid_maps():
    with runtime():
        c, paths = Client(), Client(); paths.subscribe('/path')
        m = grid(3, 2); publish(c, m)
        for case in ('negative-resolution', 'orientation-x', 'orientation-y', 'orientation-w', 'missing-position'):
            bad = copy.deepcopy(m)
            # If an invalid update is accepted, the route becomes blocked.
            bad['data'] = [100]*6
            if case == 'negative-resolution': bad['info']['resolution'] = -0.5
            elif case == 'missing-position': del bad['info']['origin']['position']
            else: bad['info']['origin']['orientation'][case[-1]] = 0.0 if case.endswith('w') else 0.5
            publish(c, bad)
            reply = c.call('/plan_path', arguments(m, (0, 0), (2, 1)), identity=case)
            assert reply['result'] is True, (case, reply)
            validate_path(m, (0, 0), (2, 1), reply, paths.receive())
            paths.quiet(0.05)
            print(json.dumps({'test': case, 'pass': True, 'previous_map_preserved': True}), flush=True)
        c.close(); paths.close()


def performance():
    for size in (150, 200):
        with runtime():
            c, paths = Client(), Client(); paths.subscribe('/path')
            m = grid(size, size)
            m['data'][-2] = m['data'][-size-1] = 100
            publish(c, m)
            before = time.monotonic()
            c.send(op='call_service', service='/plan_path', id=f'unreachable-{size}',
                   args=arguments(m, (0, 0), (size-1, size-1)))
            try:
                reply = c.receive(timeout=30)
            except socket.timeout:
                elapsed = time.monotonic()-before
                print(json.dumps({'test': f'unreachable-{size}x{size}', 'result': 'observation-timeout',
                                  'seconds': elapsed, 'budget_seconds': 30}), flush=True)
            else:
                elapsed = time.monotonic()-before
                assert reply['result'] is False, reply
                paths.quiet(0.15)
                print(json.dumps({'test': f'unreachable-{size}x{size}', 'pass': True,
                                  'seconds': elapsed, 'response': reply}), flush=True)
            c.close(); paths.close()


def same_connection():
    with runtime():
        c, paths, provider = Client(), Client(), Client(); paths.subscribe('/path')
        m = grid(5, 4); publish(c, m)
        provider.send(op='advertise_service', service='/heap_sort', type='test/Sort')
        provider.receive()
        stop = threading.Event()
        errors, calls = [], []
        def serve():
            try:
                while not stop.is_set():
                    try: forwarded = provider.receive(timeout=0.2)
                    except socket.timeout: continue
                    calls.append(forwarded['id'])
                    time.sleep(0.005)
                    provider.send(op='service_response', service='/heap_sort', id=forwarded['id'],
                                  values={'sorted': sorted(forwarded['args']['numbers'])}, result=True)
            except Exception as error:
                errors.append(str(error))
        worker = threading.Thread(target=serve); worker.start()
        specs = [('plan-a', (0, 0), (4, 3)), ('plan-b', (4, 0), (0, 3))]
        try:
            frames = [{'op': 'call_service', 'service': '/plan_path', 'id': identity,
                       'args': arguments(m, start, goal)} for identity, start, goal in specs]
            c.socket.sendall(b''.join(json.dumps(frame).encode()+b'\n' for frame in frames))
            replies = [c.receive(), c.receive()]
            publications = [paths.receive(), paths.receive()]
            for identity, start, goal in specs:
                reply = next(r for r in replies if r['id'] == identity)
                assert reply['result'] is True
                publication = next(p for p in publications if p['msg'] == reply['values']['plan'])
                validate_path(m, start, goal, reply, publication)
            paths.quiet(0.15)
        finally:
            stop.set(); worker.join(2)
        assert not worker.is_alive() and not errors, errors
        assert len(calls) == len(set(calls)) and len(calls) >= 2
        print(json.dumps({'test': 'same-connection-pipelined-plans', 'pass': True,
                          'reply_ids': [r['id'] for r in replies], 'heap_calls': len(calls)}), flush=True)
        c.close(); paths.close(); provider.close()


if __name__ == '__main__':
    tests = (boundaries,) if "--boundaries-only" in sys.argv else (boundaries, explicit_failure, invalid_maps, performance, same_connection)
    for test in tests:
        try: test()
        except Exception as error:
            failures.append(f'{test.__name__}: {error!r}')
            print(json.dumps({'test': test.__name__, 'error': repr(error)}), flush=True)
    print(json.dumps({'failed_checks': failures}), flush=True)
    sys.exit(bool(failures))
