#!/usr/bin/env python3
"""Standard-library black-box tests. Owns a runtime on the required port 9095."""
import json
# 中文导读：黑盒测试启动自己的服务，通过 TCP 验证真实外部接口。
# 多个脚本共用 9095 端口，应依次运行；不要同时启动 make run。
import os
from pathlib import Path
import select
import signal
import socket
import subprocess
import sys
import threading
import time
import unittest

BINARY = str(Path(sys.argv.pop(1)).resolve())

class Client:
    def __init__(self):
        self.sock = socket.create_connection(('127.0.0.1', 9095), timeout=3)
        self.buf = b''
    def close(self):
        self.sock.close()
    def send(self, **message):
        self.sock.sendall(json.dumps(message, ensure_ascii=False).encode() + b'\n')
    def read(self, timeout=3):
        # 保留粘包尾部，直到换行才解析 JSON；超时有上限，不能无限等待。
        deadline = time.monotonic() + timeout
        while b'\n' not in self.buf:
            remaining = deadline - time.monotonic()
            if remaining <= 0 or not select.select([self.sock], [], [], remaining)[0]:
                raise TimeoutError('no complete response')
            data = self.sock.recv(65536)
            if not data:
                raise EOFError('gateway closed connection')
            self.buf += data
        line, self.buf = self.buf.split(b'\n', 1)
        return json.loads(line)
    def quiet(self):
        if self.buf or select.select([self.sock], [], [], 0.1)[0]:
            raise AssertionError('unexpected data')
    def barrier(self):
        # 未知操作的带 ID 响应作屏障，确认同一连接之前的消息已处理。
        # 这不是正式协议操作，不能保证另一连接的订阅队列也已清空。
        self.send(op='barrier', id='barrier')
        answer = self.read()
        assert answer['op'] == 'status' and answer['id'] == 'barrier', answer

class GatewayTests(unittest.TestCase):
    process = None
    @classmethod
    def setUpClass(cls):
        # 先确认端口空闲，避免连接或终止用户自己启动的服务。
        probe = socket.socket()
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            probe.bind(('127.0.0.1', 9095))
        finally:
            probe.close()
        cls.launch(None)
    @classmethod
    def launch(cls, links):
        env = dict(os.environ)
        env.pop('ARM_SIM_LINKS', None)
        if links is not None:
            env['ARM_SIM_LINKS'] = links
        cls.process = subprocess.Popen([BINARY], env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            if cls.process.poll() is not None:
                raise AssertionError(cls.process.communicate())
            ready, _, _ = select.select([cls.process.stdout], [], [], 0.1)
            if ready:
                line = cls.process.stdout.readline()
                assert f'links={links or "2"}' in line, line
                return
        raise AssertionError('runtime did not start')
    @classmethod
    def stop(cls, sig=signal.SIGTERM):
        if cls.process is not None:
            cls.process.send_signal(sig)
            stdout, stderr = cls.process.communicate(timeout=5)
            assert cls.process.returncode == 0, (stdout, stderr)
            cls.process = None
    @classmethod
    def tearDownClass(cls):
        cls.stop()
    def setUp(self):
        self.clients = []
    def tearDown(self):
        for client in self.clients:
            client.close()
    def client(self):
        c = Client()
        self.clients.append(c)
        return c
    def subscribe(self, c, topic='/x'):
        c.send(op='subscribe', topic=topic, type='test', id=['sub', 42])
        self.assertEqual(c.read(), dict(op='status', level='info', msg=f'subscribed to {topic}', id=['sub', 42]))
    def advertise_service(self, c, service='/echo'):
        c.send(op='advertise_service', service=service, type='test', id='ad')
        self.assertEqual(c.read()['level'], 'info')
    def call(self, c, id='call', service='/echo', args=None):
        c.send(op='call_service', service=service, id=id, args=args)
    def reply(self, c, request, value=None):
        c.send(op='service_response', service=request['service'], id=request['id'], values=value, result=True)

    def test_topics_framing_and_no_replay(self):
        publisher, subscriber, unrelated = self.client(), self.client(), self.client()
        publisher.send(op='publish', topic='/x', msg='no history')
        publisher.barrier()
        self.subscribe(subscriber)
        self.subscribe(subscriber)  # Idempotent; only one copy per message.
        for _ in range(2):
            publisher.send(op='advertise', topic='/x', type='test')
        payload = {'text': 'line\nquote" 😀', 'values': [True, None, 10**60]}
        frame = json.dumps(dict(op='publish', topic='/x', msg=payload)).encode() + b'\n'
        publisher.sock.sendall(frame[:13])
        subscriber.quiet()
        publisher.sock.sendall(frame[13:] + b'\n' + b'{"op":"publish","topic":"/x","msg":null}\n')
        self.assertEqual(subscriber.read(), dict(op='publish', topic='/x', msg=payload))
        self.assertIsNone(subscriber.read()['msg'])
        subscriber.quiet()
        unrelated.quiet()
        for _ in range(2):
            subscriber.send(op='unsubscribe', topic='/x')
            publisher.send(op='unadvertise', topic='/x')
        subscriber.barrier()
        publisher.send(op='publish', topic='/x', msg='not subscribed')
        publisher.barrier()
        subscriber.quiet()

    def test_invalid_messages_are_isolated(self):
        bad, healthy = self.client(), self.client()
        bad.sock.sendall(b'{broken\n[1,2]\n{"op":5,"id":null}\n')
        for _ in range(3):
            self.assertEqual(bad.read()['level'], 'error')
        for request in [dict(op='subscribe', topic='/x'), dict(op='publish', topic='/x'),
                        dict(op='call_service', service='/echo', args={}), dict(op='unknown', id={'x': 1})]:
            bad.send(**request)
            response = bad.read()
            self.assertEqual(response['level'], 'error')
            if 'id' in request:
                self.assertEqual(response['id'], request['id'])
        bad.barrier()
        self.call(healthy, id=10**70, service='/not_implemented')
        response = healthy.read()
        self.assertFalse(response['result'])
        self.assertEqual(response['id'], 10**70)
        self.assertTrue(response['status'])
        oversized = self.client()
        try:
            oversized.sock.sendall(b' ' * (4*1024*1024 + 1) + b'\n')
            while oversized.sock.recv(65536):
                pass
        except (BrokenPipeError, ConnectionResetError):
            pass
        healthy.barrier()

    def test_large_frames_and_dispatch_budget(self):
        publisher, subscriber = self.client(), self.client()
        self.subscribe(subscriber, '/large')
        payload = 'a' * (1024 * 1024)
        publisher.send(op='publish', topic='/large', msg=payload)
        self.assertEqual(subscriber.read()['msg'], payload)
        # More messages than one event-loop turn may process, all in one write.
        frames = b''.join(json.dumps(dict(op='publish', topic='/large', msg=i)).encode()+b'\n'
                          for i in range(150))
        publisher.sock.sendall(frames)
        self.assertEqual([subscriber.read()['msg'] for _ in range(150)], list(range(150)))
        subscriber.quiet()

    def test_half_closed_client_receives_async_response(self):
        caller = self.client()
        caller.send(op='call_service', service='/arm_sim/integration_step', id='half-close',
                    args=dict(function='t', x0=0, dt=.1, steps=10, integrator='rk4'))
        caller.sock.shutdown(socket.SHUT_WR)
        response = caller.read()
        self.assertTrue(response['result'], response)
        self.assertEqual(response['id'], 'half-close')

    def test_service_ids_and_spoofed_responses(self):
        # 两客户端使用相同外部 ID，验证内部关联唯一且原始 ID 被完整还原。
        provider, a, b, imposter = [self.client() for _ in range(4)]
        self.advertise_service(provider)
        opaque = {'nested': [None, True, 10**80, 'id']}
        self.call(a, opaque, args=[1, 2])
        self.call(b, opaque, args='second')
        requests = [provider.read(), provider.read()]
        self.assertNotEqual(requests[0]['id'], requests[1]['id'])
        by_args = {json.dumps(r['args']): r for r in requests}
        first, second = by_args['[1, 2]'], by_args['"second"']
        self.reply(imposter, first, 'spoof')
        self.assertEqual(imposter.read()['level'], 'error')
        self.reply(provider, dict(first, service='/wrong'), 'wrong service')
        self.assertEqual(provider.read()['level'], 'error')
        self.reply(provider, second, ['b'])
        self.reply(provider, first, ['a'])
        self.assertEqual(a.read(), dict(op='service_response', service='/echo', id=opaque, values=['a'], result=True, status=''))
        self.assertEqual(b.read()['values'], ['b'])
        self.reply(provider, first, 'stale')
        self.assertEqual(provider.read()['level'], 'error')
        a.quiet()
        # Numeric spelling survives forwarding, not just approximate float value.
        a.sock.sendall(b'{"op":"call_service","service":"/echo","id":1.2300e+004,"args":null}\n')
        self.reply(provider, provider.read(), True)
        data = b''
        while b'\n' not in data:
            data += a.sock.recv(4096)
        self.assertIn(b'"id":1.2300e+004', data)

    def test_service_replacement_disconnect_and_timeout(self):
        old, new, caller = self.client(), self.client(), self.client()
        self.advertise_service(old)
        self.call(caller, 'old')
        pending_old = old.read()
        self.advertise_service(new)
        old.send(op='unadvertise_service', service='/echo')
        old.barrier()
        self.call(caller, 'new')
        pending_new = new.read()
        self.reply(old, pending_old, 'old still owns in-flight call')
        self.assertEqual(caller.read()['id'], 'old')
        new.close()
        failed = caller.read()
        self.assertEqual(failed['id'], 'new')
        self.assertFalse(failed['result'])
        self.call(caller, 'missing')
        self.assertFalse(caller.read()['result'])
        self.advertise_service(old)
        self.call(caller, 'timeout')
        late = old.read()
        failure = caller.read(timeout=7)
        self.assertEqual(failure['id'], 'timeout')
        self.assertIn('timed out', failure['status'])
        self.reply(old, late)
        self.assertEqual(old.read()['level'], 'error')
        # Caller disconnect cancels pending correlation; no fd reuse leakage.
        self.call(caller, 'gone')
        orphan = old.read()
        caller.close()
        replacement = self.client()
        replacement.barrier()
        self.reply(old, orphan)
        self.assertEqual(old.read()['level'], 'error')
        replacement.quiet()
        old.send(op='unadvertise_service', service='/echo')
        old.barrier()
        self.call(replacement)
        self.assertFalse(replacement.read()['result'])

    def test_slow_subscriber_does_not_block(self):
        slow, publisher, healthy = self.client(), self.client(), self.client()
        slow.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024)
        self.subscribe(slow, '/flood')
        packet = json.dumps(dict(op='publish', topic='/flood', msg='x'*65536)).encode() + b'\n'
        errors = []
        def flood():
            try:
                for _ in range(220):
                    publisher.sock.sendall(packet)
                publisher.barrier()
            except Exception as exc:
                errors.append(exc)
        worker = threading.Thread(target=flood)
        worker.start()
        for _ in range(10):
            start = time.monotonic()
            healthy.barrier()
            self.assertLess(time.monotonic()-start, 2)
        worker.join(timeout=15)
        self.assertFalse(worker.is_alive(), 'publisher stalled behind slow client')
        self.assertFalse(errors, errors)
        healthy.barrier()

    def test_y_make_run_foreground(self):
        self.stop()
        project = Path(__file__).resolve().parent.parent
        process = subprocess.Popen(['make', 'run'], cwd=project,
                                   env=dict(os.environ, ARM_SIM_LINKS='3'),
                                   stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                   start_new_session=True)
        try:
            output = b''
            deadline = time.monotonic() + 5
            while b'links=3' not in output and time.monotonic() < deadline:
                if select.select([process.stdout], [], [], 0.1)[0]:
                    output += os.read(process.stdout.fileno(), 4096)
                self.assertIsNone(process.poll(), output)
            self.assertIn(b'links=3', output)
            self.client().barrier()
            self.assertIsNone(process.poll(), 'make run detached from runtime')
        finally:
            os.killpg(process.pid, signal.SIGTERM)
            process.communicate(timeout=5)
            self.launch(None)

    def test_z_launch_configuration_and_signals(self):
        for links, sig in [('2', signal.SIGINT), ('3', signal.SIGTERM), (None, signal.SIGTERM)]:
            self.stop(sig)
            self.launch(links)
        invalid = subprocess.run([BINARY], env=dict(os.environ, ARM_SIM_LINKS='4'), capture_output=True, text=True, timeout=3)
        self.assertEqual(invalid.returncode, 2)
        self.assertIn('ARM_SIM_LINKS', invalid.stderr)
        occupied = subprocess.run([BINARY], env=dict(os.environ, ARM_SIM_LINKS='2'), capture_output=True, text=True, timeout=3)
        self.assertNotEqual(occupied.returncode, 0)
        self.assertIn('bind 127.0.0.1:9095', occupied.stderr)
        self.client().barrier()

if __name__ == '__main__':
    unittest.main(verbosity=2)
