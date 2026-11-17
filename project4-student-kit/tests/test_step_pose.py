"""Full-pose TCP checks with geometric/closed-form oracles, no matrix library."""
import math
from rosbridge_client import Rosbridge
from checkpoint_support import load, failure, JAC, request
from test_step_transpose import STEP, step_args, solution


def product(a,b):
    x,y,z,w=a;u,v,t,s=b
    return (w*u+x*s+y*t-z*v,w*v-x*t+y*s+z*u,w*t+x*v-y*u+z*s,w*s-x*u-y*v-z*t)


def quat(axis,angle):
    return tuple(v*math.sin(angle/2) for v in axis)+(math.cos(angle/2),)


def spatial():
    parts=['<robot><link name="base"/>'];parent='base'
    for i,axis in enumerate(['1 0 0','0 1 0','0 0 1']*2):
        child='tip' if i==5 else f'l{i}'
        kind='prismatic' if i<3 else 'revolute'
        parts.append(f'<link name="{child}"/><joint name="j{i}" type="{kind}"><parent link="{parent}"/>'
                     f'<child link="{child}"/><axis xyz="{axis}"/><limit lower="-1" upper="1"/></joint>')
        parent=child
    return ''.join(parts)+'</robot>'


def pose_args(qtarget,method='JacobianTranspose',damping=.5):
    a=step_args((.2,-.1,.3),['j3'],[.6])
    a.update(ik_position_only=False,method=method,damping=damping)
    a['endeffector_pose']['orientation']=dict(zip('xyzw',qtarget))
    return a


def expected(axis,angle,factor=.1):
    # Angular rows: x, Rx(.6)y, Rx(.6)z, all orthonormal. Linear rows: identity.
    x,y,z=axis;c=math.cos(.6);s=math.sin(.6)
    return [.2*factor,-.1*factor,.3*factor,.6+factor*angle*x,
            factor*angle*(c*y+s*z),factor*angle*(-s*y+c*z)]


def test_pose_spatial_and_coupled_steps():
    with Rosbridge() as r:
        version=load(r,spatial());axis=(0,1,0);angle=.4
        # Left multiplication is a ROOT y rotation; reversing it produces a different error.
        target=product(quat(axis,angle),quat((1,0,0),.6))
        for method in ['JacobianTranspose','JacobianPseudoinverse']:
            for damping in [0,.5,2]:
                factor=.1 if method=='JacobianTranspose' else .1/(1+damping*damping)
                a=pose_args(target,method,damping)
                solution(r.call_service(STEP,a),version,[f'j{i}' for i in range(6)],expected(axis,angle,factor))
        b=.7;axis=(math.sin(b),0,math.cos(b))
        xml=f'''<robot><link name="base"/><link name="arm"/><link name="tip"/>
<joint name="hinge" type="revolute"><parent link="base"/><child link="arm"/>
<origin rpy="0 {b} 0"/><axis xyz="0 0 1"/><limit lower="-1" upper="1"/></joint>
<joint name="mount" type="fixed"><parent link="arm"/><child link="tip"/><origin xyz="1 0 0"/></joint></robot>'''
        version=load(r,xml)
        a=pose_args(product(quat(axis,.3),quat((0,1,0),b)))
        a['joint_state']={'name':[],'position':[]}
        a['endeffector_pose']['position']=dict(x=math.cos(b),y=.2,z=-math.sin(b))
        # J=[0,1,0; sin(b),0,cos(b)]; J.e=.5, J.J=2.
        solution(r.call_service(STEP,a),version,['hinge'],[.05])
        a.update(method='JacobianPseudoinverse',damping=.5)
        solution(r.call_service(STEP,a),version,['hinge'],[.05/2.25])
        a['damping']=0;failure(r.call_service(STEP,a),version)


def test_pose_rotation_edges_and_sign_equivalence():
    with Rosbridge() as r:
        version=load(r,spatial());names=[f'j{i}' for i in range(6)]
        for axis in [(1,0,0),(0,1,0),(0,0,1),(1/3,-2/3,2/3)]:
            for angle in [0,1e-9,math.pi-1e-7,math.pi+1e-7]:
                target=product(quat(axis,angle),quat((1,0,0),.6))
                signed=angle if angle<=math.pi else angle-2*math.pi
                first=solution(r.call_service(STEP,pose_args(target)),version,names,expected(axis,signed))
                second=solution(r.call_service(STEP,pose_args(tuple(-v for v in target))),version,names,expected(axis,signed))
                assert all(abs(a-b)<1e-10 for a,b in zip(first['position'],second['position']))
        # Exact pi permits either axis sign; the magnitude is still pi.
        axis=(1/3,-2/3,2/3);a=pose_args(product(quat(axis,math.pi),quat((1,0,0),.6)))
        reply=r.call_service(STEP,a);assert reply['result'],reply
        out=reply['values']['configuration_solution']['position']
        magnitude=math.sqrt((out[3]-.6)**2+out[4]**2+out[5]**2)
        assert abs(magnitude-.1*math.pi)<1e-10,reply


def test_pose_errors_statelessness_and_reload():
    with Rosbridge() as r:
        xml=spatial();version=load(r,xml);names=[f'j{i}' for i in range(6)]
        target=quat((1,0,0),.6);a=pose_args(target)
        before=r.call_service(JAC,request())['values']
        first=solution(r.call_service(STEP,a),version,names,expected((1,0,0),0))
        r.call_service(STEP,pose_args(quat((0,0,1),1)))
        assert solution(r.call_service(STEP,a),version,names,expected((1,0,0),0))==first
        for invalid in [None,{},dict(x=True,y=0,z=0,w=1),dict(x=0,y=0,z=0,w=0),dict(x=0,y=0,z=0,w=2)]:
            bad=pose_args(target);bad['endeffector_pose']['orientation']=invalid
            failure(r.call_service(STEP,bad),version)
            bad['ik_position_only']=True
            solution(r.call_service(STEP,bad),version,names,expected((1,0,0),0))
        assert r.call_service(JAC,request())['values']==before
        badversion=load(r,'<broken');failure(r.call_service(STEP,a),badversion)
        version=load(r,xml)
        solution(r.call_service(STEP,a),version,names,expected((1,0,0),0))
