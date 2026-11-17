#!/usr/bin/env python3
"""Phase 6 integration stress. Requires an unused loopback port 9095."""
import contextlib
import json
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
sys.dont_write_bytecode = True
from test_project import Client, ROOT, ADDRESS, grid, arguments, publish, check_plan


@contextlib.contextmanager
def runtime(stop_signal=signal.SIGTERM):
    probe = socket.socket()
    probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        probe.bind(ADDRESS)
    finally:
        probe.close()
    binary = os.environ.get('AUTOROB_RUNTIME', str(ROOT / 'build/bin/autorob_runtime'))
    process = subprocess.Popen([binary], cwd=ROOT, start_new_session=True,
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        deadline = time.monotonic() + 10
        while True:
            assert process.poll() is None, process.stdout.read()
            try:
                c = Client(); c.close(); break
            except OSError:
                assert time.monotonic() < deadline
                time.sleep(0.05)
        yield process
    finally:
        before = time.monotonic()
        if process.poll() is None:
            os.killpg(process.pid, stop_signal)
        try:
            output, _ = process.communicate(timeout=4)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            output, _ = process.communicate()
            raise AssertionError('shutdown exceeded four seconds: ' + output)
        assert process.returncode == 0, output
        assert 'Sanitizer' not in output and 'runtime error:' not in output, output
        assert time.monotonic()-before < 4
        try:
            c = Client()
        except OSError:
            pass
        else:
            c.close(); raise AssertionError('listener survived shutdown')


def protocol():
    c, subscriber = Client(), Client()
    c.send(op='advertise', topic='/fragment', type='test/Message')
    subscriber.subscribe('/fragment')
    frame = json.dumps({'op': 'publish', 'topic': '/fragment',
                        'msg': {'text': '雪🤖', 'x': [1, True, None]}}, ensure_ascii=False).encode()+b'\n'
    for i in range(0, len(frame), 3):
        c.socket.sendall(frame[i:i+3])
    assert subscriber.receive()['msg']['text'] == '雪🤖'
    c.socket.sendall(b''.join(json.dumps({'op': 'call_service', 'service': '/heap_sort',
        'args': {'numbers': [2, 1]}, 'id': i}).encode()+b'\n' for i in range(40)))
    assert [c.receive()['id'] for _ in range(40)] == list(range(40))
    for raw in [b'{}', b'{bad}', b'[]', b'{"op":1}', b'{"op":"unknown"}',
                b'{"op":"subscribe","topic":4}', b'{"op":"call_service"}',
                b'{"op":"publish","topic":"x","msg":"\xc0\xaf"}',
                b'{"op":"publish","topic":"x","msg":"\xed\xa0\x80"}',
                b'{"op":"publish","topic":"x","msg":"\xf4\x90\x80\x80"}',
                b'{"op":"publish","topic":"x","msg":'+b'['*10000+b'0'+b']'*10000+b'}']:
        c.socket.sendall(raw+b'\n')
        assert c.receive()['level'] == 'error', raw[:100]
    assert c.call('/heapify', {'values': [1, 2, 3]}, identity=9007199254740993)['result']
    for _ in range(3):
        subscriber.send(op='unsubscribe', topic='/fragment')
        assert subscriber.call('/heapify', {'values': []})['result']
    c.send(op='publish', topic='/fragment', msg='not delivered')
    subscriber.quiet()
    subscriber.close()
    half = Client()
    half.send(op='call_service', service='/heap_sort', id='half', args={'numbers': [3, 1]})
    half.socket.shutdown(socket.SHUT_WR)
    assert half.receive()['values']['sorted'] == [1, 3]
    half.close()
    truncated = Client(); truncated.socket.sendall(b'{"op":'); truncated.close()
    c.close()
    print('PASS fragmented/coalesced JSON, UTF-8/depth rejection, unsubscribe, half-close', flush=True)


def providers():
    a, b, x, y = Client(), Client(), Client(), Client()
    a.send(op='advertise_service', service='/echo', type='test/Echo')
    assert a.receive()['level'] == 'info'
    for c, identity in [(x, {'opaque': [1]}), (y, ['opaque', 2])]:
        c.send(op='call_service', service='/echo', id=identity, args=identity)
    requests = [a.receive(), a.receive()]
    assert requests[0]['id'] != requests[1]['id']
    b.send(op='service_response', service='/echo', id=requests[0]['id'], values={}, result=True)
    assert b.receive()['level'] == 'error'
    x.quiet(); y.quiet()
    for request in reversed(requests):
        a.send(op='service_response', service='/echo', id=request['id'], values=request['args'], result=True)
    for c, identity in [(x, {'opaque': [1]}), (y, ['opaque', 2])]:
        r = c.receive(); assert r['id'] == identity and r['values'] == identity
    a.send(op='service_response', service='/echo', id=requests[0]['id'], values={}, result=True)
    assert a.receive()['level'] == 'error'
    for _ in range(10):
        b.send(op='advertise_service', service='/echo', type='test/Echo'); b.receive()
        a.send(op='unadvertise_service', service='/echo')
        assert a.call('/heapify', {'values': []})['result']
        x.send(op='call_service', service='/echo', id='current', args={})
        r = b.receive()
        b.send(op='service_response', service='/echo', id=r['id'], values={'new': True}, result=True)
        assert x.receive()['values'] == {'new': True}
    x.send(op='call_service', service='/echo', id='disconnect', args={})
    b.receive(); b.close()
    assert x.receive()['result'] is False
    # Withdrawal of the current provider must not leave it routable.
    a.send(op='advertise_service', service='/withdraw', type='test/Echo'); a.receive()
    a.send(op='unadvertise_service', service='/withdraw')
    assert a.call('/withdraw', {})['result'] is False
    a.close(); x.close(); y.close()
    print('PASS reversed service responses, opaque IDs, wrong/stale owners and provider replacement', flush=True)


def thread_count(pid):
    if sys.platform == 'darwin':
        output = subprocess.check_output(['ps', '-M', '-p', str(pid)], text=True)
        return len(output.strip().splitlines())-1
    return len(list(Path(f'/proc/{pid}/task').iterdir()))


def churn(process):
    time.sleep(0.3)
    before = thread_count(process.pid)
    for i in range(400):
        c = Client()
        c.subscribe('/churn')
        if i % 2:
            c.socket.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack('ii', 1, 0))
        c.close()
    time.sleep(0.5)
    after = thread_count(process.pid)
    assert after <= before + 2, (before, after)
    c = Client(); assert c.call('/heap_sort', {'numbers': [2, 1]})['result']; c.close()
    print(f'PASS 400 graceful/reset disconnects; thread count {before} -> {after}', flush=True)


def slow_subscriber():
    slow, publisher, unrelated = Client(), Client(), Client()
    publisher.send(op='advertise', topic='/bulk', type='test/Message')
    slow.socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024)
    slow.subscribe('/bulk')
    errors = []
    finished = threading.Event()
    def flood():
        try:
            for i in range(24):
                publisher.send(op='publish', topic='/bulk', msg={'i': i, 'data': 'x'*(256*1024)})
            assert publisher.call('/heap_sort', {'numbers': [2, 1]})['result']
        except Exception as error:
            errors.append(error)
        finally:
            finished.set()
    worker = threading.Thread(target=flood); worker.start()
    timings = []
    while not finished.is_set():
        start = time.monotonic()
        assert unrelated.call('/heapify', {'values': [2, 1]})['result']
        timings.append(time.monotonic()-start)
        time.sleep(0.02)
    worker.join(8)
    assert not worker.is_alive() and not errors, errors
    assert timings and max(timings) < 1.5, timings
    # The slow peer's writer deadline must close it and reclaim both threads.
    time.sleep(2.2)
    slow.socket.settimeout(2)
    while slow.socket.recv(65536):
        pass
    slow.close(); publisher.close(); unrelated.close()
    print(f'PASS nonreading subscriber; unrelated call maximum {max(timings):.3f}s', flush=True)


def maps():
    c, paths = Client(), Client(); paths.subscribe('/path')
    m = grid(700, 600)  # >1 MiB serialized publication, independent of student map.
    assert len(json.dumps(m)) > 1024*1024
    publish(c, m)
    check_plan(c, paths, m, (0, 0), (10, 0))
    # Force a long detour rather than allowing an open-map Manhattan route.
    m = grid(80, 80)
    for x in range(4, 79, 5):
        gap = 0 if (x//5) % 2 else 79
        for y in range(80):
            if y != gap: m['data'][y*80+x] = 100
    publish(c, m)
    before = time.monotonic()
    check_plan(c, paths, m, (0, 0), (79, 79))
    duration = time.monotonic()-before
    m = grid(3, 1, [0, 1, 49]); publish(c, m)
    check_plan(c, paths, m, (0, 0), (2, 0))
    c.close(); paths.close()
    print(f'PASS >1 MiB external map, occupancy 1, 80x80 detour BFS ({duration:.3f}s)', flush=True)


def shutdown_work(pending=False):
    with runtime(signal.SIGINT if pending else signal.SIGTERM):
        c = Client()
        if pending:
            m = grid(2, 2); publish(c, m)
            provider = Client()
            provider.send(op='advertise_service', service='/heap_sort', type='test/Sort')
            provider.receive()
        else:
            m = grid(500, 500)
            # Free goal isolated from a large connected start region.
            m['data'][-2] = m['data'][-501] = 100
            publish(c, m)
        c.send(op='call_service', service='/plan_path', id='shutdown',
               args=arguments(m, (0, 0), (m['info']['width']-1, m['info']['height']-1)))
        if pending:
            assert provider.receive()['service'] == '/heap_sort'
        else:
            time.sleep(0.1)
        # Keep clients connected across the context manager's shutdown.
    c.close()
    if pending: provider.close()
    print('PASS shutdown during ' + ('pending heap call (SIGINT)' if pending else 'active A* (SIGTERM)'), flush=True)


def main():
    with runtime() as process:
        protocol()
        providers()
        churn(process)
        slow_subscriber()
        maps()
    shutdown_work()
    shutdown_work(pending=True)
    print('PASS all Phase 6 hardening checks', flush=True)


if __name__ == '__main__':
    main()
