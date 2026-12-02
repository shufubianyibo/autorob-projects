"""Optional real WebSocket transport smoke test using a local mock server."""
import base64,hashlib,json,queue,socket,struct,sys,threading,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
import test_rx200 as tests
import websocket

class Wire:
    WebSocketTimeoutException=websocket.WebSocketTimeoutException
    def __init__(self):
        self.sent=[];self.incoming=queue.Queue();self.closed=False
        self.listener=socket.socket();self.listener.bind(('127.0.0.1',0));self.listener.listen()
        self.port=self.listener.getsockname()[1]
        self.thread=threading.Thread(target=self.serve,daemon=True);self.thread.start()
    def create_connection(self,*a,**kw):
        self.client=websocket.create_connection(f'ws://127.0.0.1:{self.port}',timeout=2,http_proxy_host=None)
        return self
    def settimeout(self,t):self.client.settimeout(t)
    def send(self,raw):self.client.send(raw)
    def recv(self):return self.client.recv()
    def close(self):
        self.closed=True;self.client.close();self.listener.close();self.thread.join(timeout=2)
    def serve(self):
        s,_=self.listener.accept();s.settimeout(.02)
        request=b''
        while b'\r\n\r\n' not in request:request+=s.recv(65536)
        key=next(l.split(b':',1)[1].strip() for l in request.split(b'\r\n') if l.lower().startswith(b'sec-websocket-key:'))
        accept=base64.b64encode(hashlib.sha1(key+b'258EAFA5-E914-47DA-95CA-C5AB0DC85B11').digest())
        s.sendall(b'HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: '+accept+b'\r\n\r\n')
        buf=b''
        try:
            while not self.closed:
                try:
                    payload=self.incoming.get_nowait().encode()
                    prefix=bytes([0x81,len(payload)]) if len(payload)<126 else bytes([0x81,126])+struct.pack('!H',len(payload))
                    s.sendall(prefix+payload)
                except queue.Empty:pass
                try:
                    data=s.recv(65536)
                    if not data:break
                    buf+=data
                except socket.timeout:continue
                while len(buf)>=2:
                    opcode=buf[0]&15;size=buf[1]&127;start=2
                    if size==126:
                        if len(buf)<4:break
                        size=struct.unpack('!H',buf[2:4])[0];start=4
                    if len(buf)<start+4+size:break
                    mask=buf[start:start+4];start+=4
                    body=bytes(v^mask[i%4] for i,v in enumerate(buf[start:start+size]));buf=buf[start+size:]
                    if opcode==8:return
                    if opcode==1:self.sent.append(json.loads(body))
        finally:s.close()

if __name__ == '__main__':
    tests.MockWebsocket=Wire
    suite=unittest.defaultTestLoader.loadTestsFromTestCase(tests.RX200IntegrationTests)
    r=unittest.TextTestRunner(verbosity=2).run(suite)
    raise SystemExit(not r.wasSuccessful())
