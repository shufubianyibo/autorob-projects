"""Phase 1 external checks. Never starts or stops the runtime."""
import concurrent.futures
import json
import socket
import time
import uuid
from rosbridge_client import Rosbridge

SET = '/param_server/set_param'
GET = '/param_server/get_param'

def unique():
    return '/phase1/' + uuid.uuid4().hex

def service(ros, name):
    ros.send({'op':'advertise_service', 'service':name, 'type':'test/Echo', 'id':'register'})
    assert ros.wait_for(lambda m: m.get('id') == 'register')['level'] == 'info'

def test_parameters():
    name = unique()
    with Rosbridge() as r:
        absent = r.call_service(GET, {'name':name})
        assert absent['result'] is False and absent['status']
        assert absent['values'] == {'value':None, 'version':0}
        for i, value in enumerate([None, False, True, 9007199254740993, 1.2345678901234567, '机器人 <bad', [1, False], {'a':[None]}], 1):
            assert r.call_service(SET, {'name':name,'value':value})['values']['version'] == i
            assert r.call_service(GET, {'name':name})['values'] == {'value':value,'version':i}
        assert r.call_service(SET, {'name':name})['values']['version'] == 9
        assert r.call_service(GET, {'name':name})['values']['value'] is None
        assert r.call_service(SET, {'name':unique()})['values']['version'] == 1
        for args in [{}, {'name':False}, {'name':3}, None]:
            bad = r.call_service(SET, args)
            assert bad['result'] is False and bad['status']
        assert r.call_service(GET, {'name':name})['values']['version'] == 9

def test_fragmented_mib_and_client_isolation():
    with Rosbridge() as slow, Rosbridge() as fast:
        name = unique()
        request = {'op':'call_service','service':SET,'id':{'opaque':[9007199254740993, False]},'args':{'name':name,'value':''}}
        empty = json.dumps(request, separators=(',',':')).encode() + b'\n'
        # Exactly 1 MiB including newline; >64 KiB get reply also crosses many writes.
        value = 'x' * (1024*1024 - len(empty))
        request['args']['value'] = value
        line = json.dumps(request,separators=(',',':')).encode()+b'\n'
        assert len(line) == 1024*1024
        slow.sock.sendall(line[:65537])
        start = time.monotonic()
        assert fast.call_service(SET, {'name':unique(),'value':42})['result']
        assert time.monotonic()-start < 1
        for offset in range(65537,len(line),7919): slow.sock.sendall(line[offset:offset+7919])
        answer = slow.wait_for(lambda m: m.get('op') == 'service_response')
        assert answer['id'] == request['id'] and answer['result']
        assert slow.call_service(GET, {'name':name})['values']['value'] == value

def test_concurrent_ids_and_versions():
    name = unique()
    def call(i):
        with Rosbridge() as r:
            r.send({'op':'call_service','service':SET,'id':['same',True], 'args':{'name':name,'value':i}})
            answer = r.wait_for(lambda m: m.get('op') == 'service_response')
            assert answer['id'] == ['same',True] and answer['result']
            return answer['values']['version']
    with concurrent.futures.ThreadPoolExecutor(max_workers=16) as pool:
        assert sorted(pool.map(call,range(32))) == list(range(1,33))

def test_external_routing_and_provider_cleanup():
    name = unique()
    with Rosbridge() as p, Rosbridge() as a, Rosbridge() as b, Rosbridge() as attacker:
        service(p,name)
        for r, payload in [(a,'a'),(b,'b')]:
            r.send({'op':'call_service','service':name,'id':7,'args':payload})
        calls = [p.wait_for(lambda m:m.get('op')=='call_service') for _ in range(2)]
        assert calls[0]['id'] != calls[1]['id']
        forged = {'op':'service_response','service':name,'id':calls[0]['id'],'values':{},'result':True}
        attacker.send(forged)
        assert attacker.wait_for(lambda m:m.get('op')=='status')['level']=='error'
        for c in reversed(calls):
            p.send({**forged,'id':c['id'],'values':{'echo':c['args']}})
        for r, payload in [(a,'a'),(b,'b')]:
            answer = r.wait_for(lambda m:m.get('op')=='service_response')
            assert answer['id']==7 and answer['values']=={'echo':payload}
        p.send(forged)
        assert p.wait_for(lambda m:m.get('op')=='status')['level']=='error'
        a.send({'op':'call_service','service':name,'id':'pending','args':{}})
        p.wait_for(lambda m:m.get('op')=='call_service')
        p.close()
        answer = a.wait_for(lambda m:m.get('id')=='pending')
        assert answer['result'] is False and answer['status']
        assert a.call_service(name,{})['result'] is False

def test_timeout_and_unadvertise():
    name = unique()
    with Rosbridge() as p, Rosbridge() as r:
        service(p,name)
        start = time.monotonic()
        answer = r.call_service(name,{})
        assert answer['result'] is False and answer['status']
        assert 4 < time.monotonic()-start < 8
        p.send({'op':'unadvertise_service','service':name})
        # Barrier on the provider's own stream.
        p.call_service(GET,{'name':unique()})
        assert r.call_service(name,{})['result'] is False

def test_protocol_errors_topics_and_half_close():
    with Rosbridge() as p, Rosbridge() as r:
        r.sock.sendall(b'{bad json}\n')
        assert r.wait_for(lambda m:m.get('op')=='status')['level']=='error'
        r.send({'op':'unknown','id':{'x':1}})
        error = r.wait_for(lambda m:m.get('id')=={'x':1})
        assert error['level']=='error'
        topic=unique()
        r.subscribe(topic,'test/Value')
        p.publish(topic,{'hello':'世界'})
        assert r.next_message(topic)=={'hello':'世界'}
        r.send({'op':'unsubscribe','topic':topic})
        r.call_service(GET,{'name':unique()})
        p.publish(topic,{'ignored':True})
        p.call_service(GET,{'name':unique()})
        try: r.next_message(topic,timeout=.1)
        except TimeoutError: pass
        else: raise AssertionError('publication after unsubscribe')
    with Rosbridge() as r:
        requests = [{'op':'call_service','service':GET,'id':i,'args':{'name':unique()}} for i in range(150)]
        r.sock.sendall(b''.join(json.dumps(m).encode()+b'\n' for m in requests))
        r.sock.shutdown(socket.SHUT_WR)
        for i in range(150):
            answer=r.wait_for(lambda m:m.get('op')=='service_response')
            assert answer['id']==i and answer['result'] is False
