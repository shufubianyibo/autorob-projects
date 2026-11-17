"""Client-only publisher ownership checks, usable with an existing runtime."""
import json
from test_project import Client


def publisher_ownership():
    a, b, other = Client(), Client(), Client()
    topic = '/tests/publisher_ownership'

    def barrier(client):
        client.send(op='call_service', service='/heapify', id='barrier', args={'values': []})
        while True:
            reply = client.receive()
            if reply['op'] == 'status':
                assert reply['level'] in ('info', 'error'), reply
                continue
            assert reply['op'] == 'service_response' and reply['id'] == 'barrier', reply
            assert reply['result'] is True, reply
            break

    def silent(sender, name=topic):
        sender.send(op='publish', topic=name, msg={'forbidden': True})
        barrier(sender)
        barrier(b)  # Subscriber FIFO catches messages already enqueued by publish.
        b.quiet(.05)

    def delivered(sender, token):
        sender.send(op='publish', topic=topic, msg=token)
        assert b.receive() == {'op': 'publish', 'topic': topic, 'msg': token}

    try:
        a.send(op='advertise', topic=topic, type='test/Message')
        barrier(a)
        b.subscribe(topic)
        delivered(a, 'advertised')
        # Exact reported sequence, in a single TCP write with no intervening wait.
        a.socket.sendall(b''.join(json.dumps(m).encode()+b'\n' for m in [
            {'op': 'unadvertise', 'topic': topic},
            {'op': 'publish', 'topic': topic, 'msg': 'must not arrive'}]))
        barrier(a); barrier(b); b.quiet(.05)
        silent(other)  # Never advertised.
        other.send(op='advertise', topic=topic+'/different', type='test/Message')
        silent(other)  # Advertisement is topic-specific.
        a.send(op='advertise', topic=topic, type='test/Message')
        delivered(a, 'readvertised')
        silent(other)  # Another connection cannot borrow A's registration.
        other.send(op='advertise', topic=topic, type='test/Message')
        barrier(other)
        a.send(op='unadvertise', topic=topic)
        a.send(op='unadvertise', topic=topic)
        silent(a)
        delivered(other, 'other publisher survives')
        a.send(op='advertise', topic=topic, type='test/Message')
        barrier(a)
        a.close(); a=Client()
        silent(a)  # A new connection has no inherited registration.
        delivered(other, 'disconnect only removes its owner')
    finally:
        a.close(); b.close(); other.close()
