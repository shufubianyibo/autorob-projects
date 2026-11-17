"""Phase 6: analytic TCP checks, without a numerical library or production FK oracle."""
import math
import time
from checkpoint_support import TWO, JAC, load, request, failure
from rosbridge_client import Rosbridge
from test_step_transpose import STEP, step_args, solution


def args(target=(1,2,3), damping=0, alpha=.1):
    value=step_args(target, alpha=alpha)
    value.update(method='JacobianPseudoinverse', damping=damping)
    return value


def sliders(axes):
    parts=['<robot><link name="base"/>']
    parent='base'
    for i,axis in enumerate(axes):
        child='tip' if i==len(axes)-1 else f'link{i}'
        parts.append(f'<link name="{child}"/><joint name="j{i}" type="prismatic">'
                     f'<parent link="{parent}"/><child link="{child}"/>'
                     f'<axis xyz="{axis}"/><limit lower="-1" upper="1"/></joint>')
        parent=child
    return ''.join(parts)+'</robot>'


def test_pseudoinverse_full_rank_damping_and_scaling():
    with Rosbridge() as r:
        version=load(r,sliders(['2 0 0','0 3 0','0 0 4']))
        for damping in [0,.5,2]:
            for alpha in [.1,.3]:
                expected=[alpha*a*t/(a*a+damping*damping) for a,t in zip([2,3,4],[1,2,3])]
                solution(r.call_service(STEP,args(damping=damping,alpha=alpha)),version,
                         ['j0','j1','j2'],expected)
        a=args((4,-3,8));a['joint_state']={'name':['j0','j1','j2'],'position':[2,-2,3]}
        # Current position is (4,-6,12); request positions outside limits are used exactly.
        solution(r.call_service(STEP,a),version,['j0','j1','j2'],[2,-1.9,2.9])
        solution(r.call_service(STEP,args((100,0,0),alpha=1)),version,['j0','j1','j2'],[50,0,0])


def test_pseudoinverse_planar_singular_and_coupled_damped():
    with Rosbridge() as r:
        version=load(r,TWO)
        failure(r.call_service(STEP,args((2,.5,0))),version)
        for damping in [.1,.5,2]:
            solution(r.call_service(STEP,args((2,.5,0),damping)),version,
                     ['shoulder','elbow'],[.1/(5+damping*damping),.05/(5+damping*damping)])
            # At elbow=pi/2, B_xy=[[2+d,-1],[-1,1+d]], e=(.2,-.2).
            d=damping*damping;det=(2+d)*(1+d)-1
            yx=.2*d/det; yy=-.2*(1+d)/det
            a=args((1.2,.8,0),damping)
            a['joint_state']={'name':['elbow'],'position':[math.pi/2]}
            solution(r.call_service(STEP,a),version,['shoulder','elbow'],
                     [.1*(-yx+yy),math.pi/2-.1*yx])


def test_pseudoinverse_long_chain_stateless_and_ignored_orientation():
    with Rosbridge() as r:
        axes=['1 0 0','0 1 0','0 0 1']*4
        version=load(r,sliders(axes));names=[f'j{i}' for i in range(12)]
        a=args(damping=.5)
        expected=[.1*t/4.25 for t in [1,2,3]]*4
        before=r.call_service(JAC,request())['values']
        first=solution(r.call_service(STEP,a),version,names,expected)
        r.call_service(STEP,args((-1,5,7),2))
        a['endeffector_pose']['orientation']=None
        a['joint_state']={'name':['unknown'],'position':[False]}
        assert solution(r.call_service(STEP,a),version,names,expected)==first
        assert r.call_service(JAC,request())['values']==before
        solution(r.call_service(STEP,args((0,0,0),.5)),version,names,[0]*12)


def test_pseudoinverse_errors_reload_and_recovery():
    with Rosbridge() as r:
        xml=sliders(['2 0 0','0 3 0','0 0 4']);version=load(r,xml)
        for key,value in [('damping',-1),('damping',True),('step_length',0),
                          ('endeffector_frame','absent')]:
            a=args();a[key]=value;failure(r.call_service(STEP,a),version)
        a=args();a['joint_state']={'name':['j0'],'position':[False]}
        failure(r.call_service(STEP,a),version)
        a=args();a['endeffector_pose']['position']['x']='bad'
        failure(r.call_service(STEP,a),version)
        failure(r.call_service(STEP,args(damping=1e308)),version)
        bad=load(r,False)
        failure(r.call_service(STEP,args()),bad)
        failure(r.call_service(JAC,request()),bad)
        version=load(r,xml.replace('2 0 0','4 0 0'));start=time.monotonic()
        solution(r.call_service(STEP,args()),version,['j0','j1','j2'],[.025,.2/3,.075])
        assert r.call_service(JAC,request())['values']['description_version']==version
        assert time.monotonic()-start<2
