#!/usr/bin/env python3
"""Optional TCP servo/FSM demo. The graded C++ runtime is unchanged."""
import json
import math
from pathlib import Path
import select
import signal
import socket
import subprocess
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


class Connection:
    def __init__(self):
        self.socket = socket.create_connection(('127.0.0.1', 9095), timeout=2)
        self.buffer = b''

    def send(self, **message):
        self.socket.sendall(json.dumps(message, allow_nan=False).encode()+b'\n')

    def read(self):
        while b'\n' not in self.buffer:
            data = self.socket.recv(65536)
            if not data:
                raise EOFError('runtime disconnected')
            self.buffer += data
        line, self.buffer = self.buffer.split(b'\n', 1)
        return json.loads(line)

    def call(self, operation, **args):
        self.send(op='call_service', service='/param_server/'+operation, args=args, id='demo')
        return self.read()

    def close(self):
        self.socket.close()


def targets(names, positions):
    if not isinstance(names, list) or not isinstance(positions, list) or len(names) != len(positions):
        raise ValueError('joint_names and positions must have equal lengths')
    if any(not isinstance(n, str) for n in names) or len(set(names)) != len(names):
        raise ValueError('joint names must be unique strings')
    if any(type(p) not in (int, float) or not math.isfinite(p) for p in positions):
        raise ValueError('positions must be finite numbers')
    return dict(zip(names, positions))


def validate_logic(document):
    states = document['states']
    if not isinstance(states, list) or not states:
        raise ValueError('states must be a nonempty list')
    table = {}
    for state in states:
        name = state['name']
        if not isinstance(name, str) or not name or name in table:
            raise ValueError('state names must be unique nonempty strings')
        targets(state['target']['joint_names'], state['target']['positions'])
        epsilon = state['epsilon']
        if type(epsilon) not in (int, float) or not math.isfinite(epsilon) or epsilon < 0:
            raise ValueError('epsilon must be finite and nonnegative')
        transitions = state['transitions']
        names = [t['name'] for t in transitions]
        if any(not isinstance(n, str) or not n for n in names) or len(set(names)) != len(names):
            raise ValueError('transition names must be unique nonempty strings')
        if 'on_arrival' in state and state['on_arrival'] not in names:
            raise ValueError('on_arrival must name a transition')
        table[name] = state
    if document['initial_state'] not in table:
        raise ValueError('unknown initial_state')
    for state in states:
        for transition in state['transitions']:
            if transition['next_state'] not in table:
                raise ValueError('unknown next_state')
    return table


class Demo:
    def __init__(self, control, bus):
        self.control, self.bus = control, bus
        self.version = None
        self.joints, self.positions, self.setpoints = {}, {}, {}
        self.logic, self.table, self.current = None, {}, None
        self.running, self.last_transition = False, None
        self.entered = time.monotonic()
        for topic in ('/joint_trajectory', '/joint_states'):
            bus.send(op='subscribe', topic=topic, type='demo')
        for topic in ('/joint_trajectory', '/joint_states', '/fsm/status'):
            bus.send(op='advertise', topic=topic, type='demo')
        for service in ('/fsm/update_logic', '/fsm/get_logic', '/fsm/set_running',
                        '/fsm/fire_transition', '/joint_state_publisher/reset'):
            bus.send(op='advertise_service', service=service, type='demo')

    def publish(self, topic, message):
        self.bus.send(op='publish', topic=topic, msg=message)

    def clamp(self, name, value):
        lower, upper = self.joints[name]
        return min(upper, max(lower, value))

    def poll_robot(self):
        description = self.control.call('get_param', name='robot_description')['values']
        if description['version'] == self.version:
            return
        status = self.control.call('get_param', name='/robot_state_publisher/description_status')['values']['value']
        if not status or not status['accepted'] or status['loaded_version'] != description['version']:
            return
        # Only extract limits from XML already accepted by the authoritative runtime.
        root = ET.fromstring(description['value'].lstrip())
        joints = {}
        for joint in root:
            if joint.tag.split('}')[-1] != 'joint' or joint.get('type') == 'fixed':
                continue
            if joint.get('type') == 'continuous':
                bounds = (-math.inf, math.inf)
            else:
                limit = next(n for n in joint if n.tag.split('}')[-1] == 'limit')
                bounds = (float(limit.get('lower', 0)), float(limit.get('upper', 0)))
            joints[joint.get('name')] = bounds
        self.joints = joints
        self.positions = {n: self.clamp(n, self.positions.get(n, 0)) for n in joints}
        self.version = description['version']

    def enter(self, name):
        self.current, self.entered = name, time.monotonic()
        target = self.table[name]['target']
        self.publish('/joint_trajectory', {'joint_names': target['joint_names'],
                     'points': [{'positions': target['positions']}]})

    def transition(self, name):
        state = self.table[self.current]
        transition = next((t for t in state['transitions'] if t['name'] == name), None)
        if transition is None:
            raise ValueError('unknown transition')
        self.last_transition = name
        self.enter(transition['next_state'])

    def receive(self, message):
        if message['op'] == 'call_service':
            values, success, status = {}, True, ''
            try:
                args, service = message['args'], message['service']
                if service == '/fsm/update_logic':
                    table = validate_logic(args)  # validate completely before replacing
                    self.logic, self.table, self.running = args, table, True
                    self.last_transition = None
                    self.enter(args['initial_state'])
                    values = {'current_state': self.current}
                elif service == '/fsm/get_logic':
                    values = self.logic or {'initial_state': None, 'states': []}
                elif service == '/fsm/set_running':
                    if 'data' in args:
                        if type(args['data']) is not bool:
                            raise ValueError('data must be boolean')
                        if args['data'] and not self.table:
                            raise ValueError('no logic loaded')
                        resume = args['data'] and not self.running
                        self.running = args['data']
                        if resume:
                            self.enter(self.current)
                    values = {'running': self.running}
                elif service == '/fsm/fire_transition':
                    if not self.running:
                        raise ValueError('FSM is stopped')
                    self.transition(args['transition'])
                    values = {'current_state': self.current}
                elif service == '/joint_state_publisher/reset':
                    self.positions = {n: 0 if not math.isfinite(lo+hi) else (lo+hi)/2
                                      for n, (lo, hi) in self.joints.items()}
                    self.setpoints.update(self.positions)
                else:
                    raise ValueError('unknown service')
            except (ValueError, KeyError, TypeError, StopIteration, AttributeError) as error:
                success, status = False, str(error)
            self.bus.send(op='service_response', service=message['service'], id=message['id'],
                          values=values, result=success, status=status)
        elif message['op'] == 'publish':
            try:
                payload = message['msg']
                if message['topic'] == '/joint_trajectory':
                    candidate = targets(payload['joint_names'], payload['points'][-1]['positions'])
                    self.setpoints.update(candidate)
                elif message['topic'] == '/joint_states' and self.running:
                    positions = targets(payload['name'], payload['position'])
                    state = self.table[self.current]
                    desired = targets(state['target']['joint_names'], state['target']['positions'])
                    if ('on_arrival' in state and all(n in positions and abs(positions[n]-p) <= state['epsilon']
                                                     for n, p in desired.items())):
                        self.transition(state['on_arrival'])
            except (ValueError, KeyError, TypeError, IndexError):
                pass  # malformed demo input retains current targets/logic

    def tick(self, dt):
        self.poll_robot()
        alpha = 1-math.exp(-4*dt)
        for name, position in self.positions.items():
            target = self.clamp(name, self.setpoints.get(name, position))
            self.positions[name] = self.clamp(name, position+alpha*(target-position))
        if self.version is not None:
            now = time.time_ns()
            self.publish('/joint_states', {'header': {'stamp': {'sec': now//10**9, 'nanosec': now%10**9}},
                         'name': list(self.positions), 'position': list(self.positions.values())})
        self.publish('/fsm/status', {'current_state': self.current, 'running': self.running,
                     'last_transition': self.last_transition, 'time_in_state': time.monotonic()-self.entered})


def main():
    stopped = False
    def stop(*_):
        nonlocal stopped
        stopped = True
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    # Fail without touching an existing runtime on this port.
    with socket.socket() as probe:
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        probe.bind(('127.0.0.1', 9095))
    runtime = subprocess.Popen([str(ROOT/'main')], cwd=ROOT)
    control = bus = None
    try:
        deadline = time.monotonic()+10
        while not stopped:
            if runtime.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('runtime did not start')
            try:
                control = Connection()
                break
            except OSError:
                time.sleep(0.02)
        if stopped:
            return
        control.call('set_param', name='robot_description', value=(ROOT/'robots/dual_arm_cleaner.urdf').read_text())
        bus = Connection()
        demo = Demo(control, bus)
        logic = json.loads((ROOT/'fsm/cleaner.json').read_text())
        demo.table = validate_logic(logic)
        demo.logic, demo.running = logic, True
        demo.enter(logic['initial_state'])
        previous = time.monotonic()
        next_tick = previous
        print('Demo servo/FSM started; Ctrl-C stops the demo and its runtime.', flush=True)
        while not stopped:
            now = time.monotonic()
            if now >= next_tick:
                demo.tick(now-previous)
                previous, next_tick = now, now+0.1
            if b'\n' in bus.buffer or select.select([bus.socket], [], [], max(0, next_tick-time.monotonic()))[0]:
                demo.receive(bus.read())
    finally:
        for connection in (bus, control):
            if connection:
                connection.close()
        runtime.terminate()
        try:
            runtime.wait(timeout=3)
        except subprocess.TimeoutExpired:
            runtime.kill()
            runtime.wait()


if __name__ == '__main__':
    main()
