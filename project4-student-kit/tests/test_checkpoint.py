"""Checkpoint wire checks; require an existing runtime and never stop it."""
import concurrent.futures
import json
import math
from pathlib import Path
import time
from rosbridge_client import Rosbridge
from checkpoint_support import SET,GET,JAC,TWO,load,request,check,failure,chain,finite_rows,model


def test_exact_rows_errors_and_request_local_state():
    with Rosbridge() as r:
        version=load(r,TWO)
        check(r.call_service(JAC,request(names=['shoulder','elbow'],positions=[0,math.pi/2])),version,['shoulder','elbow'],[[-1,1,0,0,0,1],[-1,0,0,0,0,1]])
        for args in [request('absent'),request(names=['elbow'],positions=[]),request(names=['elbow'],positions=[True]),request(names=['shoulder'],positions=['bad']),{},None]:
            failure(r.call_service(JAC,args),version)
        check(r.call_service(JAC,request(names=['elbow','bogus','tip_mount'],positions=[math.pi/2,False,None])),version,['shoulder','elbow'],[[-1,1,0,0,0,1],[-1,0,0,0,0,1]])
        check(r.call_service(JAC,request()),version,['shoulder','elbow'],[[0,2,0,0,0,1],[0,1,0,0,0,1]])
        check(r.call_service(JAC,request('base')),version,[],[])
        for a,b in [(7,-4),(-5,6)]:
            expected=[[-math.sin(a)-math.sin(a+b),math.cos(a)+math.cos(a+b),0,0,0,1],[-math.sin(a+b),math.cos(a+b),0,0,0,1]]
            check(r.call_service(JAC,request(names=['shoulder','elbow'],positions=[a,b])),version,['shoulder','elbow'],expected)


def test_reloads_invalid_descriptions_and_recovery():
    with Rosbridge() as r:
        va=load(r,TWO);check(r.call_service(JAC,request()),va,['shoulder','elbow'])
        changed=TWO.replace('xyz="1 0 0"','xyz="2 0 0"')
        vb=load(r,changed);assert vb>va
        start=time.monotonic()
        check(r.call_service(JAC,request()),vb,['shoulder','elbow'],[[0,4,0,0,0,1],[0,2,0,0,0,1]])
        assert time.monotonic()-start<2
        time.sleep(2.05)
        check(r.call_service(JAC,request()),vb,['shoulder','elbow'])
        invalids=[None,123,False,{},'', '   ','<robot>', '<other><link name="a"/></other>', '<robot/>',
            '<robot><link/></robot>', '<robot><link name="a"/><link name="b"/></robot>',
            TWO.replace('type="revolute"','type="floating"'),TWO.replace('name="shoulder"',''),
            TWO.replace('<parent link="base"/>','<parent/>'),TWO.replace('child link="upper"','child link="missing"'),
            TWO.replace('<limit lower="-3" upper="3"/>',''),TWO.replace('lower="-3"','lower="oops"'),
            TWO.replace('xyz="0 0 1"','xyz="1 2"'),TWO.replace('xyz="1 0 0"','xyz="0,0,1"'),
            TWO.replace('<link name="tip"/>','<link name="tip"><visual><geometry><capsule/></geometry></visual></link>')]
        for bad in invalids:
            version=load(r,bad)
            failure(r.call_service(JAC,request()),version)
            failure(r.call_service(JAC,request()),version)
            assert r.call_service(GET,{'name':'robot_description'})['values']=={'value':bad,'version':version}
        v=load(r,TWO);check(r.call_service(JAC,request()),v,['shoulder','elbow'])


def test_spatial_branched_nonunit_axes_and_xml_variants():
    xml=f'''<?xml version="1.0"?><robot xmlns="urn:robot" xmlns:xacro="urn:xacro">
<joint name="turn&amp;A" type="continuous"><parent link="base"/><child link="arm"/><origin xyz="3 4 5" rpy="{math.pi/2} 0 0"/><axis xyz="0 0 9"/></joint>
<link name="tip"/><link name="arm"/><link name="base"/><link name="mount"/><link name="slide"/><link name="side"/>
<joint name="tip_fixed" type="fixed"><parent link="slide"/><child link="tip"/><origin xyz="1 0 0"/></joint>
<joint name="other" type="prismatic"><parent link="base"/><child link="side"/><limit/></joint>
<joint name="move" type="prismatic"><parent link="mount"/><child link="slide"/><axis xyz="2 0 0"/><limit lower="0" upper=".1"/></joint>
<joint name="fixed" type="fixed"><parent link="arm"/><child link="mount"/><origin xyz="1 0 0"/><axis xyz="0 0 0"/></joint>
<!-- <joint name="fake"/> --><gazebo><![CDATA[<joint/>]]><joint/><link/></gazebo></robot>'''
    with Rosbridge() as r:
        v=load(r,xml)
        check(r.call_service(JAC,request(names=['move','other'],positions=[.5,'ignored'])),v,['turn&A','move'],[[0,0,3,0,-1,0],[2,0,0,0,0,0]])
        check(r.call_service(JAC,request(names=['turn&A','move'],positions=[math.pi/2,.5])),v,['turn&A','move'],[[-3,0,0,0,-1,0],[0,0,2,0,0,0]])
        check(r.call_service(JAC,request('side')),v,['other'],[[1,0,0,0,0,0]])


def test_long_chain_and_near_mib_fragmented_description():
    xml='<robot><link name="l0"/>'
    for i in range(1,1001):
        xml+=f'<link name="l{i}"/><joint name="j{i}" type="continuous"><parent link="l{i-1}"/><child link="l{i}"/><axis xyz="0 0 2"/><origin xyz=".001 0 0"/></joint>'
    xml+='</robot>'
    assert len(xml)>65536
    with Rosbridge() as r:
        v=load(r,xml)
        rows=[[0,(1000-i)*.001,0,0,0,1] for i in range(1,1001)]
        check(r.call_service(JAC,request('l1000')),v,[f'j{i}' for i in range(1,1001)],rows)
        # Pad a valid model with ignored XML comment so the entire set line is exactly 1 MiB.
        req={'op':'call_service','service':SET,'id':['large',9007199254740993],'args':{'name':'robot_description','value':TWO+'<!---->'}}
        encoded=lambda:(json.dumps(req,separators=(',',':')).encode()+b'\n')
        req['args']['value']=TWO+'<!--'+'x'*(1024*1024-len(encoded()))+'-->'
        line=encoded();assert len(line)==1024*1024
        for i in range(0,len(line),13007):r.sock.sendall(line[i:i+13007])
        answer=r.wait_for(lambda m:m.get('id')==req['id']);assert answer['result']
        v=answer['values']['version']
        assert r.call_service(GET,{'name':'robot_description'})['values']['value']==req['args']['value']
        check(r.call_service(JAC,request()),v,['shoulder','elbow'],[[0,2,0,0,0,1],[0,1,0,0,0,1]])


def test_real_robots_against_independent_finite_differences():
    with Rosbridge() as r:
        for filename in ['pan_tilt.urdf','fetch/fetch.urdf','dual_arm_cleaner.urdf']:
            xml=(Path(__file__).resolve().parents[1]/'robots_副本'/filename).read_text()
            base,children,links=model(xml)
            # The deepest link exercises each robot's longest supported chain.
            link=max(links,key=lambda n:len(chain(xml,n)))
            path=chain(xml,link)
            names=[j.attrib['name'] for j in path if j.attrib['type']!='fixed']
            positions={name:.07*(i+1) for i,name in enumerate(names)}
            v=load(r,xml)
            answer=r.call_service(JAC,request(link,names,[positions[n] for n in names]))
            check(answer,v,names,finite_rows(path,positions))


def test_concurrent_calls_and_successive_versions():
    with Rosbridge() as r:
        v=load(r,TWO)
        def call(i):
            with Rosbridge() as c:
                c.send({'op':'call_service','service':JAC,'id':{'same':[1,True]},'args':request(names=['elbow'],positions=[i*.1])})
                answer=c.wait_for(lambda m:m.get('op')=='service_response')
                assert answer['id']=={'same':[1,True]}
                q=i*.1
                check(answer,v,['shoulder','elbow'],[[-math.sin(q),1+math.cos(q),0,0,0,1],[-math.sin(q),math.cos(q),0,0,0,1]])
        with concurrent.futures.ThreadPoolExecutor(max_workers=12) as pool:list(pool.map(call,range(24)))
        for scale in [1,2,3,1]:
            v=load(r,TWO.replace('xyz="1 0 0"',f'xyz="{scale} 0 0"'))
            check(r.call_service(JAC,request()),v,['shoulder','elbow'],[[0,2*scale,0,0,0,1],[0,scale,0,0,0,1]])
