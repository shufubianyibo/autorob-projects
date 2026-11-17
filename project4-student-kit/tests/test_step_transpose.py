"""Phase 5 external transpose checks; server must already be running."""
import copy
import math
import time
from checkpoint_support import TWO, JAC, load, request, check, failure
from rosbridge_client import Rosbridge

STEP='/ik/solve_robot_step'

def step_args(target=(2,.5,0), names=(), positions=(), alpha=.1):
    value=request(names=names,positions=positions)
    value.update(endeffector_pose={'position':dict(zip(('x','y','z'),target)),
                                  'orientation':{'x':0,'y':0,'z':0,'w':1}},
                 method='JacobianTranspose',ik_position_only=True,step_length=alpha,damping=0)
    return value

def solution(answer,version,names,positions):
    assert answer['op']=='service_response' and answer['service']==STEP,answer
    assert answer['result'] is True and isinstance(answer['status'],str),answer
    assert answer['values']['description_version']==version,answer
    sol=answer['values']['configuration_solution']
    assert sol['name']==names and len(sol['position'])==len(positions),answer
    assert all(type(a) in (int,float) and math.isfinite(a) and abs(a-b)<=1e-4
               for a,b in zip(sol['position'],positions)),answer
    return sol

def check_test_transpose_analytic_steps_and_ids():
    with Rosbridge() as r:
        version=load(r,TWO)
        for alpha,expected in [(.1,[.1,.05]),(.2,[.2,.1])]:
            r.send({'op':'call_service','service':STEP,'id':{'opaque':[1,True]},'args':step_args(alpha=alpha)})
            answer=r.wait_for(lambda m:m.get('op')=='service_response')
            assert answer['id']=={'opaque':[1,True]},answer
            solution(answer,version,['shoulder','elbow'],expected)
        solution(r.call_service(STEP,step_args((1.2,.8,0),['elbow'],[math.pi/2])),version,
                 ['shoulder','elbow'],[-.04,math.pi/2-.02])
        solution(r.call_service(STEP,step_args((2,0,0))),version,['shoulder','elbow'],[0,0])

def check_test_transpose_stateless_ignored_fields_and_checkpoint_preserved():
    with Rosbridge() as r:
        version=load(r,TWO)
        before=r.call_service(JAC,request())['values']
        a=step_args();first=r.call_service(STEP,a)['values']
        r.call_service(STEP,step_args((1,1,0),['shoulder','elbow'],[.7,-.3]))
        assert r.call_service(STEP,a)['values']==first
        a['joint_state']={'name':['unknown','tip_mount'],'position':[False,'ignored']}
        a['endeffector_pose']['orientation']='not a quaternion'
        a['damping']=93
        assert r.call_service(STEP,a)['values']==first
        assert r.call_service(JAC,request())['values']==before
        # Chosen local no-clamp policy: crossing a step limit is unspecified in course tests.
        solution(r.call_service(STEP,step_args((2,10,0),alpha=1)),version,['shoulder','elbow'],[20,10])
        q=4.0
        target=(2*math.cos(q),2*math.sin(q),0)
        solution(r.call_service(STEP,step_args(target,['shoulder'],[q])),version,['shoulder','elbow'],[q,0])

def check_test_transpose_prismatic_rotation_fixed_and_branch():
    xml=f'''<robot><link name="base"/><link name="arm"/><link name="tip"/><link name="side"/>
<joint name="fixed" type="fixed"><parent link="arm"/><child link="tip"/><origin xyz="1 0 0"/></joint>
<joint name="other" type="continuous"><parent link="base"/><child link="side"/></joint>
<joint name="slide" type="prismatic"><parent link="base"/><child link="arm"/><origin rpy="0 0 {math.pi/2}"/><axis xyz="2 0 0"/><limit lower="-10" upper="10"/></joint></robot>'''
    with Rosbridge() as r:
        version=load(r,xml)
        # q=.5 puts the fixed tip at root (0,2,0); derivative is (0,2,0).
        args=step_args((0,2.5,0),['other','slide','fixed'],[123,.5,None])
        solution(r.call_service(STEP,args),version,['slide'],[.6])

def check_test_transpose_errors_then_recovery():
    with Rosbridge() as r:
        version=load(r,TWO)
        bad=[]
        for field,value in [('method','unknown'),
                            ('ik_position_only',1),('step_length',0),('step_length',-1),('step_length',True),
                            ('step_length','0.1'),('damping',-1),('damping',False),('endeffector_frame','absent')]:
            args=step_args();args[field]=value;bad.append(args)
        for field in ['method','ik_position_only','step_length','damping']:
            args=step_args();del args[field];bad.append(args)
        for value in [None,False,'bad']:
            args=step_args();args['endeffector_pose']['position']['x']=value;bad.append(args)
        args=step_args();del args['endeffector_pose']['position']['z'];bad.append(args)
        for state in [{'name':['elbow'],'position':[]},{'name':['elbow'],'position':[False]}]:
            args=step_args();args['joint_state']=state;bad.append(args)
        bad.extend([None,{},[]])
        for args in bad:
            failure(r.call_service(STEP,args),version)
        solution(r.call_service(STEP,step_args()),version,['shoulder','elbow'],[.1,.05])
        check(r.call_service(JAC,request()),version,['shoulder','elbow'],[[0,2,0,0,0,1],[0,1,0,0,0,1]])

def test_transpose_reloads_share_description_with_jacobian():
    with Rosbridge() as r:
        a=load(r,TWO)
        solution(r.call_service(STEP,step_args()),a,['shoulder','elbow'],[.1,.05])
        bad=load(r,{'invalid':'description'})
        failure(r.call_service(STEP,step_args()),bad)
        failure(r.call_service(JAC,request()),bad)
        changed=TWO.replace('xyz="1 0 0"','xyz="2 0 0"')
        c=load(r,changed);assert c>bad>a
        start=time.monotonic()
        solution(r.call_service(STEP,step_args((4,.5,0))),c,['shoulder','elbow'],[.2,.1])
        check(r.call_service(JAC,request()),c,['shoulder','elbow'],[[0,4,0,0,0,1],[0,2,0,0,0,1]])
        assert time.monotonic()-start<2


def test_transpose_regression_group():
    check_test_transpose_analytic_steps_and_ids()
    check_test_transpose_stateless_ignored_fields_and_checkpoint_preserved()
    check_test_transpose_prismatic_rotation_fixed_and_branch()
    check_test_transpose_errors_then_recovery()
