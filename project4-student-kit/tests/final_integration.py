"""Final checks called by an existing test group to retain the 25-test limit."""
import concurrent.futures
import math
import time
from pathlib import Path
from rosbridge_client import Rosbridge
from checkpoint_support import chain, model, fk, finite_rows, load, request, check, failure, JAC
from test_step_transpose import STEP, solution
from test_step_pose import spatial
from test_solve import SOLVE, solve_args


def quaternion(t):
    # Independent branch-by-trace conversion of the oracle's row-major rotation.
    trace=sum(t[i][i] for i in range(3))
    if trace>0:
        s=2*math.sqrt(1+trace)
        return [(t[2][1]-t[1][2])/s,(t[0][2]-t[2][0])/s,(t[1][0]-t[0][1])/s,s/4]
    i=max(range(3),key=lambda i:t[i][i]);j=(i+1)%3;k=(i+2)%3
    s=2*math.sqrt(1+t[i][i]-t[j][j]-t[k][k]);q=[0]*4
    q[i]=s/4;q[j]=(t[i][j]+t[j][i])/s;q[k]=(t[i][k]+t[k][i])/s;q[3]=(t[k][j]-t[j][k])/s
    return q


def check_final_integration():
    with Rosbridge() as r:
        for filename in ['pan_tilt.urdf','fetch/fetch.urdf','dual_arm_cleaner.urdf']:
            xml=(Path(__file__).resolve().parents[1]/'robots_副本'/filename).read_text()
            _,_,links=model(xml);link=max(links,key=lambda n:len(chain(xml,n)));path=chain(xml,link)
            joints=[j for j in path if j.attrib['type']!='fixed'];names=[j.attrib['name'] for j in joints]
            start=[];desired=[];limits=[]
            for j in joints:
                if j.attrib['type']=='continuous':lo,hi=-1,1;limits.append(None)
                else:
                    lim=j.find('limit');lo=float(lim.attrib.get('lower',0));hi=float(lim.attrib.get('upper',0));limits.append((lo,hi))
                center=(lo+hi)/2;start.append(center);desired.append(min(hi,center+.02))
            target=fk(path,dict(zip(names,desired)));current=fk(path,dict(zip(names,start)))
            version=load(r,xml)
            a=solve_args([target[i][3] for i in range(3)]);a.update(endeffector_frame=link,max_iterations=2000,
                position_tolerance=1e-3,orientation_tolerance=1e-3,step_length=.2)
            a['joint_state']={'name':names,'position':start}
            a['endeffector_pose']['orientation']=dict(zip('xyzw',quaternion(target)))
            rows=finite_rows(path,dict(zip(names,start)))
            check(r.call_service(JAC,request(link,names,start)),version,names,rows)
            error=[target[i][3]-current[i][3] for i in range(3)]
            expected=[q+.2*sum(row[i]*error[i] for i in range(3)) for q,row in zip(start,rows)]
            solution(r.call_service(STEP,a),version,names,expected)
            for method,full in [('JacobianTranspose',False),('JacobianPseudoinverse',False),('JacobianPseudoinverse',True)]:
                a.update(method=method,ik_position_only=not full)
                answer=r.call_service(SOLVE,a);v=answer['values'];assert answer['result'] and v['converged'],(filename,answer)
                assert v['description_version']==version and v['configuration_solution']['name']==names
                q=v['configuration_solution']['position'];actual=fk(path,dict(zip(names,q)))
                pe=math.sqrt(sum((actual[i][3]-target[i][3])**2 for i in range(3)))
                assert pe<a['position_tolerance'] and abs(pe-v['final_error']['position'])<1e-4,answer
                if full:
                    trace=sum(target[i][j]*actual[i][j] for i in range(3) for j in range(3))
                    oe=math.acos(max(-1,min(1,(trace-1)/2)))
                    assert oe<a['orientation_tolerance'] and abs(oe-v['final_error']['orientation'])<1e-4,answer
                else:assert v['final_error']['orientation'] is None
                assert all(lim is None or lim[0]-1e-4<=qv<=lim[1]+1e-4 for qv,lim in zip(q,limits)),answer
            print(f'Final real-robot step/solve: {filename}, {len(names)} joints PASS',flush=True)
        # Near-1-MiB description across all services, then invalid-to-valid replacement.
        xml=spatial()+'<!--'+'x'*1_040_000+'-->';version=load(r,xml)
        a=solve_args();names=[f'j{i}' for i in range(6)]
        solution(r.call_service(STEP,a),version,names,[.06,-.03,.09,0,0,0])
        assert r.call_service(SOLVE,a)['result']
        assert r.call_service(JAC,request())['values']['description_version']==version
        bad=load(r,'<bad')
        for service in [STEP,SOLVE,JAC]:failure(r.call_service(service,a),bad)
        version=load(r,spatial())
        def call(i):
            with Rosbridge() as c:
                req=solve_args((.01*i,0,0));service=STEP if i%2 else SOLVE
                c.send({'op':'call_service','service':service,'id':{'same':[1,True]},'args':req})
                reply=c.wait_for(lambda m:m.get('op')=='service_response')
                assert reply['id']=={'same':[1,True]} and reply['values']['description_version']==version and reply['result'],reply
                expected=.003*i if i%2 else .01*i
                assert abs(reply['values']['configuration_solution']['position'][0]-expected)<1e-4,reply
        with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:list(pool.map(call,range(16)))
        # Ten non-collinear rotational joints, unreachable position, nonzero full-pose target.
        xml='<robot><link name="base"/>';parent='base'
        for i in range(10):
            child='tip' if i==9 else f'l{i}';axis=['1 0 0','0 1 0','0 0 1'][i%3]
            xml+=f'<link name="{child}"/><joint name="j{i}" type="continuous"><parent link="{parent}"/><child link="{child}"/><axis xyz="{axis}"/><origin xyz=".1 .03 .02" rpy=".1 .2 .3"/></joint>';parent=child
        xml+='</robot>';version=load(r,xml);path=chain(xml,'tip')
        for method in ['JacobianTranspose','JacobianPseudoinverse']:
            a=solve_args((10,11,12),method,True);a.update(max_iterations=2000,step_length=.05)
            a['endeffector_pose']['orientation']=dict(x=.5,y=.5,z=.5,w=.5)
            begin=time.monotonic();answer=r.call_service(SOLVE,a)
            queued=r.call_service('/param_server/get_param',{'name':'robot_description'})
            elapsed=time.monotonic()-begin;assert elapsed<5 and queued['values']['version']==version
            v=answer['values'];assert answer['result'] is False and v['converged'] is False and v['iterations']==2000,answer
            actual=fk(path,dict(zip(v['configuration_solution']['name'],v['configuration_solution']['position'])))
            pe=math.sqrt(sum((actual[i][3]-(10,11,12)[i])**2 for i in range(3)))
            assert abs(pe-v['final_error']['position'])<1e-4,answer
            print(f'Final spatial rotational {method}: 2000 updates + get {elapsed:.3f}s',flush=True)
