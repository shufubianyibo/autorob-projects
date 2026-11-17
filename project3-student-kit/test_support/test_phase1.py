#!/usr/bin/env python3
"""Phase 1 black-box tests; launches make run and owns only that process group."""
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]


class Client:
    def __init__(self):
        self.socket = socket.create_connection(("127.0.0.1", 9095), timeout=3)
        self.stream = self.socket.makefile("rb")

    def close(self):
        self.stream.close()
        self.socket.close()

    def send(self, **message):
        self.socket.sendall(json.dumps(message, ensure_ascii=False).encode() + b"\n")

    def read(self):
        line = self.stream.readline()
        if not line:
            raise EOFError("gateway disconnected")
        return json.loads(line)

    def call(self, operation, args, call_id=None):
        self.send(op="call_service", service="/param_server/" + operation,
                  args=args, id=call_id)
        response = self.read()
        assert response["op"] == "service_response", response
        assert response["id"] == call_id, response
        return response


class Phase1Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Fail rather than interfere with a user-owned process on this port.
        with socket.socket() as probe:
            probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            probe.bind(("127.0.0.1", 9095))
        cls.process = subprocess.Popen(["make", "run"], cwd=ROOT,
                                       start_new_session=True,
                                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        cls.addClassCleanup(cls.stop)
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            if cls.process.poll() is not None:
                raise AssertionError(cls.process.stdout.read().decode())
            try:
                client = Client()
            except OSError:
                time.sleep(0.02)
                continue
            try:
                response = client.call("get_param", {"name": "robot_description"})
                assert response["result"] is False, response
                assert response["values"] == {"value": None, "version": 0}, response
            finally:
                client.close()
            return
        raise AssertionError("make run was not ready within 10 seconds")

    @classmethod
    def stop(cls):
        if cls.process.poll() is None:
            os.killpg(cls.process.pid, signal.SIGTERM)
        try:
            cls.process.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(cls.process.pid, signal.SIGKILL)
            cls.process.communicate()
            raise AssertionError("runtime failed to stop")

    def client(self):
        client = Client()
        self.addCleanup(client.close)
        return client

    def test_parameter_values_and_independent_versions(self):
        c = self.client()
        values = [None, True, 10**60, 1.25, 'camera\n"\\雪',
                  [1, False, None], {"nested": [1, {"x": "y"}]}]
        for version, value in enumerate(values, 1):
            response = c.call("set_param", {"name": "values", "value": value}, [version, {}])
            self.assertTrue(response["result"])
            self.assertEqual(response["values"], {"version": version})
            response = c.call("get_param", {"name": "values"}, 10**70)
            self.assertEqual(response["values"], {"version": version, "value": value})
        self.assertEqual(c.call("set_param", {"name": "separate"})["values"], {"version": 1})
        self.assertEqual(c.call("get_param", {"name": "separate"})["values"],
                         {"value": None, "version": 1})
        self.assertTrue(c.call("set_param", {"name": "", "value": 0})["result"])

    def test_invalid_names_and_missing_parameter(self):
        c = self.client()
        for args in [{}, {"name": None}, {"name": 3}, [], "bad"]:
            for operation in ["set_param", "get_param"]:
                response = c.call(operation, args)
                self.assertFalse(response["result"])
                self.assertTrue(response["status"])
        response = c.call("get_param", {"name": "absent"})
        self.assertFalse(response["result"])
        self.assertTrue(response["status"])
        self.assertEqual(response["values"], {"value": None, "version": 0})
        self.assertEqual(c.call("set_param", {"name": "absent"})["values"], {"version": 1})

    def test_large_fragmented_value_and_uninterpreted_description(self):
        c = self.client()
        value = "x" * (1024 * 1024)
        request = json.dumps({"op": "call_service", "service": "/param_server/set_param",
                              "args": {"name": "large", "value": value}, "id": "large"}).encode() + b"\n"
        for offset in range(0, len(request), 8191):
            c.socket.sendall(request[offset:offset + 8191])
        self.assertTrue(c.read()["result"])
        self.assertEqual(c.call("get_param", {"name": "large"})["values"]["value"], value)
        for description in ["not XML", {"not": "a string"}]:
            self.assertTrue(c.call("set_param", {"name": "robot_description", "value": description})["result"])
            self.assertEqual(c.call("get_param", {"name": "robot_description"})["values"]["value"], description)

    def test_malformed_input_isolation_and_topic_delivery(self):
        publisher, subscriber = self.client(), self.client()
        publisher.socket.sendall(b"{bad JSON}\n")
        self.assertEqual(publisher.read()["level"], "error")
        subscriber.send(op="subscribe", topic="/phase1", type="test", id="sub")
        self.assertEqual(subscriber.read()["id"], "sub")
        publisher.send(op="publish", topic="/phase1", msg={"hello": "world"})
        self.assertEqual(subscriber.read(), {"op": "publish", "topic": "/phase1", "msg": {"hello": "world"}})
        self.assertTrue(publisher.call("set_param", {"name": "alive", "value": True})["result"])
        self.assertTrue(subscriber.call("get_param", {"name": "alive"})["values"]["value"])

    def test_external_service_correlation_and_disconnect(self):
        provider, first, second = self.client(), self.client(), self.client()
        provider.send(op="advertise_service", service="/echo", type="test")
        self.assertEqual(provider.read()["level"], "info")
        for client, value in [(first, 1), (second, 2)]:
            client.send(op="call_service", service="/echo", id={"same": [1]}, args=value)
        calls = [provider.read(), provider.read()]
        self.assertNotEqual(calls[0]["id"], calls[1]["id"])
        for call in reversed(calls):
            provider.send(op="service_response", service="/echo", id=call["id"],
                          values=call["args"], result=True)
        for client, value in [(first, 1), (second, 2)]:
            response = client.read()
            self.assertEqual(response["id"], {"same": [1]})
            self.assertEqual(response["values"], value)
        first.send(op="call_service", service="/echo", id="disconnect", args={})
        provider.read()
        provider.close()
        response = first.read()
        self.assertFalse(response["result"])
        self.assertEqual(response["id"], "disconnect")


if __name__ == "__main__":
    unittest.main(verbosity=2)
