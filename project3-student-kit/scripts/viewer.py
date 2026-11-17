#!/usr/bin/env python3
"""Read-only TCP-to-HTTP snapshot bridge; never publishes robot inputs."""
import json
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import select
import threading
import time
import xml.etree.ElementTree as ET
from demo import Connection, ROOT

lock = threading.Lock()
state = {'description': None, 'world': None, 'fsm': None, 'received': 0, 'connected': False}


def visuals(xml):
    root = ET.fromstring(xml.lstrip())
    for node in root.iter():
        node.tag = node.tag.split('}')[-1]
    colors = {m.get('name'): m.find('color').get('rgba') for m in root.iter('material') if m.find('color') is not None}
    result = []
    for link in root.findall('link'):
        visual = link.find('visual')
        if visual is None:
            continue
        geometry = visual.find('geometry')
        shape = geometry[0]
        if shape.tag not in ('box', 'cylinder'):
            continue
        origin = visual.find('origin')
        material = visual.find('material')
        result.append(dict(name=link.get('name'), shape=shape.tag, attributes=dict(shape.attrib),
                           xyz=origin.get('xyz', '0 0 0') if origin is not None else '0 0 0',
                           rpy=origin.get('rpy', '0 0 0') if origin is not None else '0 0 0',
                           rgba=colors.get(material.get('name'), '0.65 0.72 0.8 1') if material is not None else '0.65 0.72 0.8 1'))
    return result


def collect():
    while True:
        control = bus = None
        try:
            control, bus = Connection(), Connection()
            for topic in ('/xform_world', '/fsm/status'):
                bus.send(op='subscribe', topic=topic, type='viewer')
            next_poll = 0
            while True:
                if time.monotonic() >= next_poll:
                    next_poll = time.monotonic()+.5
                    description = control.call('get_param', name='robot_description')['values']
                    status = control.call('get_param', name='/robot_state_publisher/description_status')['values']['value']
                    if status and status['accepted'] and status['loaded_version'] == description['version']:
                        with lock:
                            if state['description'] != description['value']:
                                state['visuals'] = visuals(description['value'])
                                state['description'] = description['value']
                if b'\n' in bus.buffer or select.select([bus.socket], [], [], .05)[0]:
                    message = bus.read()
                    if message['op'] == 'publish':
                        with lock:
                            if message['topic'] == '/xform_world':
                                state.update(world=message['msg'], received=time.time(), connected=True)
                            else:
                                state['fsm'] = message['msg']
        except (OSError, EOFError, ValueError, KeyError):
            with lock:
                state.update(connected=False, description=None, world=None, fsm=None)
            time.sleep(.25)
        finally:
            for connection in (control, bus):
                if connection:
                    connection.close()


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(ROOT/'viewer'), **kwargs)

    def do_GET(self):
        if self.path == '/api/snapshot':
            with lock:
                payload = dict(state, age=time.time()-state['received'])
                data = json.dumps(payload).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        else:
            super().do_GET()

    def log_message(self, *_):
        pass


if __name__ == '__main__':
    server = ThreadingHTTPServer(('127.0.0.1', 8001), Handler)
    threading.Thread(target=collect, daemon=True).start()
    print('Live viewer: http://127.0.0.1:8001/ — portfolio: /portfolio.html', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
