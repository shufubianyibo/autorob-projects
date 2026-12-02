"""Optional ROS WebSocket adapter. No ROS dependencies in the graded runtime."""
import json
import queue
import re
import select
import threading
import time
import xml.etree.ElementTree as ET

from demo import Connection, ROOT, targets

MODEL = ROOT / 'robots/rx200/rx200_preview.urdf'
JOINTS = ('waist', 'shoulder', 'elbow', 'wrist_angle', 'wrist_rotate')
_robot = ET.parse(MODEL)
LIMITS = {j.get('name'): (float(j.find('limit').get('lower')),
                         float(j.find('limit').get('upper')),
                         float(j.find('limit').get('velocity')))
          for j in _robot.findall('joint') if j.get('name') in JOINTS}


def configuration(data):
    host = data.get('host', '')
    if not isinstance(host, str) or not re.fullmatch(r'[A-Za-z0-9_.:-]+', host):
        raise ValueError('Enter a hostname or IP address without a URL or path')
    port = data.get('port', 9090)
    if type(port) is not int or not 1 <= port <= 65535:
        raise ValueError('Port must be an integer from 1 to 65535')
    namespace = data.get('namespace', 'rx200').strip('/')
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_/]*', namespace):
        raise ValueError('Invalid ROS namespace')
    ros = data.get('ros', 2)
    if type(ros) is not int or ros not in (1, 2):
        raise ValueError('ROS version must be 1 or 2')
    if type(data.get('secure', False)) is not bool:
        raise ValueError('secure must be boolean')
    address = '['+host+']' if ':' in host else host
    return dict(url=f'{"wss" if data.get("secure") else "ws"}://{address}:{port}',
                namespace='/'+namespace, ros=ros)


def feedback(message):
    positions = targets(message['name'], message['position'])
    if not set(JOINTS) <= positions.keys():
        raise ValueError('Feedback must contain all five arm joints')
    known = set(JOINTS) | {'gripper', 'left_finger', 'right_finger'}
    positions = {n: p for n, p in positions.items() if n in known}
    # Project FK ignores URDF mimic; the real driver normally supplies both fingers.
    if 'left_finger' in positions and 'right_finger' not in positions:
        positions['right_finger'] = -positions['left_finger']
    stamp = message.get('header', {}).get('stamp', {})
    return dict(name=list(positions), position=list(positions.values()),
                header={'stamp': {'sec': stamp.get('sec', stamp.get('secs', 0)),
                                  'nanosec': stamp.get('nanosec', stamp.get('nsecs', 0))}})


def trajectory(message, measured, ros):
    """Validate all points before sending; commands are full, timed arm trajectories."""
    names, points = message['joint_names'], message['points']
    if not isinstance(names, list) or len(names) != 5 or set(names) != set(JOINTS):
        raise ValueError('Trajectory must name exactly the five arm joints')
    if not isinstance(points, list) or not 1 <= len(points) <= 100:
        raise ValueError('Trajectory needs 1–100 points')
    previous, previous_time, result = measured, 0, []
    for point in points:
        if set(point) - {'positions', 'time_from_start'}:
            raise ValueError('Only positions and time_from_start are supported')
        values = targets(names, point['positions'])
        d = point['time_from_start']
        sec, nano = d.get('sec', d.get('secs', 0)), d.get('nanosec', d.get('nsecs', 0))
        if type(sec) is not int or type(nano) is not int or sec < 0 or not 0 <= nano < 10**9:
            raise ValueError('Invalid time_from_start')
        t = sec + nano / 1e9
        if t - previous_time < .1 or t > 120:
            raise ValueError('Times must increase by at least 0.1 s and end within 120 s')
        for n in JOINTS:
            lo, hi, speed = LIMITS[n]
            if not lo <= values[n] <= hi:
                raise ValueError(f'{n} outside URDF limits')
            if abs(values[n] - previous[n]) / (t - previous_time) > speed:
                raise ValueError(f'{n} exceeds URDF average velocity limit')
        result.append(dict(positions=[values[n] for n in JOINTS],
                           time_from_start=({'sec': sec, 'nanosec': nano} if ros == 2
                                            else {'secs': sec, 'nsecs': nano})))
        previous, previous_time = values, t
    return dict(cmd_type='group', name='arm', traj=dict(joint_names=list(JOINTS), points=result))


class Bridge:
    """One session, no automatic reconnect and no queued command replay."""
    def __init__(self):
        self.lock = threading.RLock()
        self.thread = None
        self.stop = threading.Event()
        self.commands = queue.Queue(maxsize=1)
        self.state = dict(connected=False, armed=False, error='', feedback_age=None,
                          positions={}, joints=list(JOINTS), limits=LIMITS)
        self.received = 0

    def status(self):
        with self.lock:
            age = time.monotonic() - self.received if self.received else None
            if age is None or age > 1:
                self.state['armed'] = False
            return dict(self.state, feedback_age=age)

    def disconnect(self):
        self.stop.set()
        if self.thread:
            self.thread.join(timeout=4)
            if self.thread.is_alive():
                raise ValueError('Connection is still closing; retry shortly')
        with self.lock:
            self.state.update(connected=False, armed=False)

    def connect(self, data):
        config = configuration(data)
        # Import only when requested: make run/demo/viewer stay dependency-free.
        try:
            import websocket
        except ImportError:
            raise ValueError('Install scripts/requirements-rx200.txt in a virtual environment') from None
        self.disconnect()
        self.stop = threading.Event()
        self.commands = queue.Queue(maxsize=1)
        with self.lock:
            self.received = 0
            self.state.update(connected=False, armed=False, error='', positions={}, **config)
        self.thread = threading.Thread(target=self.run, args=(config, websocket), daemon=True)
        self.thread.start()

    def arm(self, enabled):
        if type(enabled) is not bool:
            raise ValueError('enabled must be boolean')
        with self.lock:
            s = self.status()
            if enabled and (not s['connected'] or s['feedback_age'] is None or s['feedback_age'] > 1):
                raise ValueError('Fresh complete arm feedback is required')
            self.state['armed'] = enabled
            if not enabled:
                while not self.commands.empty():
                    try:
                        self.commands.get_nowait()
                    except queue.Empty:
                        break

    def command(self, message):
        with self.lock:
            if not self.status()['armed']:
                raise ValueError('Enable commands with fresh feedback first')
            # Validate now and again at actual send time against freshest feedback.
            trajectory(message, self.state['positions'], self.state['ros'])
            try:
                self.commands.put_nowait((time.monotonic(), message))
            except queue.Full:
                raise ValueError('A command is already pending') from None

    def run(self, config, websocket):
        ws = bus = control = None
        try:
            ws = websocket.create_connection(config['url'], timeout=2, enable_multithread=True)
            ws.settimeout(.05)
            bus, control = Connection(), Connection()
            control.call('set_param', name='robot_description', value=MODEL.read_text())
            deadline = time.monotonic()+2
            while True:
                accepted = control.call('get_param', name='/robot_state_publisher/description_status')['values']['value']
                current = control.call('get_param', name='robot_description')['values']
                if accepted and accepted['accepted'] and accepted['loaded_version'] == current['version'] and current['value'] == MODEL.read_text():
                    break
                if time.monotonic() > deadline or self.stop.is_set():
                    raise ValueError('RX200 model was not accepted by runtime')
                time.sleep(.02)
            bus.send(op='advertise', topic='/joint_states', type='sensor_msgs/JointState')
            bus.send(op='subscribe', topic='/joint_trajectory', type='trajectory_msgs/JointTrajectory')
            ns = config['namespace']
            msgtype = 'interbotix_xs_msgs/' + ('msg/' if config['ros'] == 2 else '') + 'JointTrajectoryCommand'
            ws.send(json.dumps(dict(op='subscribe', topic=ns+'/joint_states',
                                   type='sensor_msgs/'+('msg/' if config['ros'] == 2 else '')+'JointState')))
            ws.send(json.dumps(dict(op='advertise', topic=ns+'/commands/joint_trajectory', type=msgtype)))
            with self.lock:
                self.state['connected'] = True
            while not self.stop.is_set():
                self.status()  # stale feedback disarms even without command traffic
                if b'\n' in bus.buffer or select.select([bus.socket], [], [], 0)[0]:
                    m = bus.read()
                    if m.get('op') == 'publish' and m.get('topic') == '/joint_trajectory':
                        try:
                            self.command(m['msg'])
                        except (ValueError, KeyError, TypeError, AttributeError) as e:
                            with self.lock:
                                self.state['error'] = str(e)
                try:
                    queued, m = self.commands.get_nowait()
                except queue.Empty:
                    pass
                else:
                    with self.lock:
                        if self.status()['armed'] and time.monotonic()-queued < .5:
                            try:
                                command = trajectory(m, self.state['positions'], config['ros'])
                                ws.send(json.dumps(dict(op='publish', topic=ns+'/commands/joint_trajectory', msg=command)))
                                self.state['error'] = ''
                            except (ValueError, KeyError, TypeError, AttributeError) as e:
                                self.state.update(error=str(e), armed=False)
                try:
                    raw = ws.recv()
                except websocket.WebSocketTimeoutException:
                    continue
                if not raw:
                    raise EOFError('rosbridge disconnected')
                try:
                    m = json.loads(raw)
                    if m.get('op') == 'status' and m.get('level') == 'error':
                        raise RuntimeError(m.get('msg', 'rosbridge error'))
                    if m.get('op') == 'publish' and m.get('topic') == ns+'/joint_states':
                        msg = feedback(m['msg'])
                        bus.send(op='publish', topic='/joint_states', msg=msg)
                        with self.lock:
                            self.received = time.monotonic()
                            self.state['positions'] = dict(zip(msg['name'], msg['position']))
                except (ValueError, KeyError, TypeError, AttributeError) as e:
                    with self.lock:
                        self.state.update(error='Invalid feedback: '+str(e), armed=False)
        except Exception as e:
            with self.lock:
                self.state['error'] = str(e)
        finally:
            with self.lock:
                self.state.update(connected=False, armed=False)
            for c in (ws, bus, control):
                if c:
                    c.close()
