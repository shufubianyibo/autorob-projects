#!/usr/bin/env python3
"""Independent phase 1-2 regression probes; run with a runtime binary argument."""
import json
# 中文导读：额外回归探针覆盖阶数、非法请求恢复、TCP 半关闭和两种启动配置。
# make test-local 已收录本脚本；与其他黑盒脚本串行执行。
import math
import os
from pathlib import Path
import select
import signal
import socket
import subprocess
import time
import unittest
import test_gateway as gateway

class AuditTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        gateway.GatewayTests.setUpClass()
    @classmethod
    def tearDownClass(cls):
        gateway.GatewayTests.tearDownClass()
    setUp = gateway.GatewayTests.setUp
    tearDown = gateway.GatewayTests.tearDown
    client = gateway.GatewayTests.client

    def request(self, client, ident='audit', **overrides):
        args=dict(function='t', x0=0, dt=.1, steps=10, integrator='rk4')
        args.update(overrides)
        client.send(op='call_service', service='/arm_sim/integration_step', id=ident, args=args)
        return client.read(timeout=10)

    def test_half_closed_client_receives_response(self):
        client=self.client()
        client.send(op='call_service', service='/arm_sim/integration_step', id='half-close',
                    args=dict(function='t', x0=0, dt=.1, steps=10, integrator='rk4'))
        client.sock.shutdown(socket.SHUT_WR)
        reply=client.read()
        self.assertTrue(reply['result'], reply)
        self.assertEqual(reply['id'], 'half-close')

    def test_ramp_accuracy_at_equal_dt(self):
        client=self.client()
        errors={}
        for method in ('euler','midpoint','verlet','rk4'):
            reply=self.request(client, integrator=method)
            self.assertTrue(reply['result'])
            x=reply['values']['positions'][-1]
            errors[method]=abs(x-1/6)
            print(f'RAMP method={method} final_x={x:.17g} abs_error={errors[method]:.17g}', flush=True)
        self.assertLess(errors['midpoint'],errors['euler']/10)
        self.assertLess(errors['verlet'],errors['euler']/10)
        self.assertLess(errors['rk4'],1e-14)

    def test_high_degree_forcing_against_analytic_integral(self):
        client=self.client()
        for method in ('euler','midpoint','verlet','rk4'):
            errors=[]
            for n in (20,40):
                reply=self.request(client, function='t^4', dt=1/n, steps=n, integrator=method)
                self.assertTrue(reply['result'])
                values=reply['values']
                errors.append(abs(values['positions'][-1]-1/30))
                self.assertLess(abs(values['velocities'][-1]-.2), .03)
            ratio=errors[0]/errors[1]
            self.assertGreater(ratio, 12 if method=='rk4' else 3 if method!='euler' else 1.7)

    def test_parser_rejection_domain_and_recovery(self):
        client=self.client()
        for function in ('1 2', '', '(t', 'sin(t))', 't!','unknown(t)', 't(1)', 't^',
                         '(' * 129+'t'+')'*129, 't'*8193):
            response=self.request(client,function=function)
            self.assertFalse(response['result'],function)
            self.assertTrue(response['status'])
        response=self.request(client,function='sqrt(-1)')
        self.assertTrue(response['result'])
        self.assertIsNone(response['values']['positions'][-1])
        self.assertTrue(self.request(client)['result'])

    def test_resource_boundaries_recover(self):
        client=self.client()
        response=self.request(client,steps=100001)
        self.assertFalse(response['result'])
        self.assertTrue(response['status'])
        response=self.request(client,steps=100000,dt=.00001,function='0')
        self.assertTrue(response['result'],response)
        self.assertEqual(len(response['values']['times']),100001)
        self.assertEqual(response['values']['times'][-1],1)
        self.assertTrue(self.request(client)['result'])

    def test_fragmented_multibyte_json_and_opaque_null_id(self):
        client=self.client()
        frame=json.dumps(dict(op='unknown😀',id=None),ensure_ascii=False).encode()+b'\n'
        split=frame.index('😀'.encode())+1
        client.sock.sendall(frame[:split])
        client.quiet()
        client.sock.sendall(frame[split:])
        response=client.read()
        self.assertIsNone(response['id'])
        self.assertEqual(response['level'],'error')
        self.assertIn('😀',response['msg'])
        self.assertTrue(self.request(client)['result'])

    def test_z_root_make_run_both_links(self):
        root=Path(__file__).resolve().parent.parent
        gateway.GatewayTests.stop()
        try:
            for links in ('2','3'):
                process=subprocess.Popen(['make','run'],cwd=root,
                    env=dict(os.environ,ARM_SIM_LINKS=links),stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,start_new_session=True)
                try:
                    output=b''; deadline=time.monotonic()+5
                    while f'links={links}'.encode() not in output and time.monotonic()<deadline:
                        if select.select([process.stdout],[],[],.1)[0]:
                            output+=os.read(process.stdout.fileno(),4096)
                        self.assertIsNone(process.poll(),output)
                    self.assertIn(f'links={links}'.encode(),output)
                    self.assertTrue(self.request(self.client())['result'])
                finally:
                    if process.poll() is None:
                        os.killpg(process.pid,signal.SIGTERM)
                    process.communicate(timeout=5)
        finally:
            gateway.GatewayTests.launch(None)

if __name__=='__main__':
    unittest.main(verbosity=2)
