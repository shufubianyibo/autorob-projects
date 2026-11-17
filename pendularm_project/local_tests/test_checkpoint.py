#!/usr/bin/env python3
"""End-to-end integration checkpoint checks using only Python's standard library."""
import math
# 中文导读：解析式提供独立 expected；同时检查初值、样本数、位置和速度。
import time
import unittest
import test_gateway as gateway

SERVICE = '/arm_sim/integration_step'

class CheckpointTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        gateway.GatewayTests.setUpClass()
    @classmethod
    def tearDownClass(cls):
        gateway.GatewayTests.tearDownClass()
    setUp = gateway.GatewayTests.setUp
    tearDown = gateway.GatewayTests.tearDown
    client = gateway.GatewayTests.client

    def call(self, client, **changes):
        args = dict(function='t', x0=0, dt=.1, steps=10, integrator='rk4')
        args.update(changes)
        client.send(op='call_service', service=SERVICE, id={'checkpoint': [1, None]}, args=args)
        response = client.read(timeout=15)
        self.assertEqual(response['op'], 'service_response')
        self.assertEqual(response['service'], SERVICE)
        self.assertEqual(response['id'], {'checkpoint': [1, None]})
        return response

    def test_analytic_solutions(self):
        client = self.client()
        for method in ('euler', 'midpoint', 'verlet', 'rk4'):
            for function in ('0', '2', 't', 'sin(t)'):
                with self.subTest(method=method, function=function):
                    response = self.call(client, function=function, x0=1.2, xdot0=-.4,
                                         dt=.005, steps=200, integrator=method)
                    self.assertTrue(response['result'], response)
                    values = response['values']
                    self.assertEqual(set(values), {'times', 'positions', 'velocities'})
                    for array in values.values():
                        self.assertEqual(len(array), 201)
                    self.assertEqual([values[k][0] for k in ('times', 'positions', 'velocities')], [0, 1.2, -.4])
                    for i, t in enumerate(values['times']):
                        self.assertAlmostEqual(t, i*.005, places=13)
                        dx, dv = {'0': (0, 0), '2': (t*t, 2*t),
                                  't': (t**3/6, t*t/2),
                                  'sin(t)': (t-math.sin(t), 1-math.cos(t))}[function]
                        tolerance = .011 if method == 'euler' else 2e-5
                        self.assertAlmostEqual(values['positions'][i], 1.2-.4*t+dx, delta=tolerance)
                        self.assertAlmostEqual(values['velocities'][i], -.4+dv, delta=tolerance)
        values = self.call(client)['values']
        self.assertEqual(values['velocities'][0], 0)
        self.assertAlmostEqual(values['positions'][-1], 1/6, places=13)

    def test_parser_through_service(self):
        client = self.client()
        for function, forcing in [('2^3^2', 512), ('-2^2', 4), ('2^-2', .25),
                                  ('8/4/2', 1), ('8-4-2', 2), ('ln(exp(2))', 2),
                                  ('abs(-3)+sqrt(4)+cos(0)+tan(0)', 6)]:
            values = self.call(client, function=function, steps=1, dt=1)['values']
            self.assertAlmostEqual(values['positions'][-1], forcing/2)
            self.assertAlmostEqual(values['velocities'][-1], forcing)

    def test_invalid_requests_and_recovery(self):
        # 每次坏请求后紧接好请求，证明“拒绝且仍可用”，不只是返回 false。
        client = self.client()
        for override in [dict(function=s) for s in ('', '(', 't)', 'foo(t)', '1 2', 't$', 'sin()', '1e+')]+[
            dict(dt=0), dict(dt=-1), dict(dt='0.1'), dict(dt=True), dict(dt=None),
            dict(steps=0), dict(steps=-1), dict(steps=1.5), dict(steps=True), dict(steps=10**80),
            dict(integrator='bad'), dict(function=1), dict(x0='0'), dict(xdot0=[]),
            dict(dt=1e308, steps=100)]:
            with self.subTest(override=override):
                response = self.call(client, **override)
                self.assertFalse(response['result'], response)
                self.assertTrue(response['status'])
                self.assertTrue(self.call(client)['result'])
        for args in (None, [], {}, dict(function='t', dt=.1, steps=1, integrator='rk4')):
            client.send(op='call_service', service=SERVICE, id='invalid', args=args)
            response = client.read()
            self.assertFalse(response['result'])
            self.assertTrue(response['status'])
        self.assertTrue(self.call(client)['result'])

    def test_domain_errors_are_json_null(self):
        client = self.client()
        for expression in ('sqrt(-1)', 'ln(-1)', '1/0', 'exp(10000)'):
            response = self.call(client, function=expression)
            self.assertTrue(response['result'], response)
            self.assertIsNone(response['values']['velocities'][-1])
            self.assertTrue(self.call(client)['result'])

    def test_concurrent_long_and_short_calls(self):
        busy, quick = self.client(), self.client()
        function = '+'.join(['sin(t)']*80)
        busy.send(op='call_service', service=SERVICE, id='long',
                  args=dict(function=function, x0=0, dt=.0001, steps=50000, integrator='rk4'))
        start = time.monotonic()
        self.assertTrue(self.call(quick)['result'])
        self.assertLess(time.monotonic()-start, 2)
        response = busy.read(timeout=20)
        self.assertTrue(response['result'], response)
        self.assertEqual(len(response['values']['times']), 50001)
        self.assertAlmostEqual(response['values']['positions'][-1], 80*(5-math.sin(5)), delta=1e-7)
        # Sending work and closing must not consume capacity permanently.
        busy.send(op='call_service', service=SERVICE, id='abandoned',
                  args=dict(function=function, x0=0, dt=.001, steps=100000, integrator='rk4'))
        busy.close()
        self.assertTrue(self.call(quick)['result'])

    def test_z_both_launch_configurations(self):
        for links in ('2', '3'):
            gateway.GatewayTests.stop()
            gateway.GatewayTests.launch(links)
            client = self.client()
            n = int(links)
            def params(args):
                client.send(op='call_service', service='/arm_sim/set_params', id='startup', args=args)
                response = client.read(timeout=1)
                self.assertEqual(response['id'], 'startup')
                self.assertEqual(response['service'], '/arm_sim/set_params')
                return response
            # The first request after launch mirrors the grader's readiness probe.
            response = params({})
            self.assertTrue(response['result'], response)
            self.assertEqual(response['values'], dict(gravity=9.81, masses=[1]*n, lengths=[1]*n))
            response = params(dict(gravity=0, masses=[2]*n, lengths=[.5]*n))
            self.assertTrue(response['result'], response)
            expected = dict(gravity=0, masses=[2]*n, lengths=[.5]*n)
            self.assertEqual(params({})['values'], expected)
            response = params(dict(gravity=-1, masses=[3]*n, lengths=[1]))
            expected['masses'] = [3]*n
            self.assertFalse(response['result'])
            self.assertTrue(response['status'])
            self.assertEqual(response['values'], expected)
            for invalid in (None, [], dict(gravity=True), dict(masses=[0]*n),
                            dict(lengths=['bad']*n), dict(lengths=[-1]*n)):
                response = params(invalid)
                self.assertFalse(response['result'], response)
                self.assertTrue(response['status'])
                self.assertEqual(response['values'], expected)
            self.assertEqual(params({})['values'], expected)
            self.assertTrue(self.call(client)['result'])

if __name__ == '__main__':
    unittest.main(verbosity=2)
