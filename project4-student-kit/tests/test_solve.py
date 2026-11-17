"""Iterative service: independent FK/error checks and bounded runtime regressions."""
import copy
import math
import time
from rosbridge_client import Rosbridge
from checkpoint_support import TWO, JAC, load, request, failure
from test_step_transpose import STEP, step_args
from test_step_pseudoinverse import sliders
from test_step_pose import spatial, quat, product

SOLVE='/ik/solve_robot'


def solve_args(target=(.2,-.1,.3), method='JacobianTranspose', full=False):
    a=step_args(target,alpha=.3)
    a.update(method=method,damping=.1,ik_position_only=not full,
             position_tolerance=1e-5,orientation_tolerance=1e-5,max_iterations=1000)
    return a


def spatial_pose(q):
    rotation=product(product(quat((1,0,0),q[3]),quat((0,1,0),q[4])),quat((0,0,1),q[5]))
    return q[:3],rotation


def verify(answer,version,names,a,fk,converged):
    assert answer['op']=='service_response' and answer['service']==SOLVE,answer
    assert isinstance(answer['status'],str) and (converged or answer['status']),answer
    v=answer['values'];assert v['description_version']==version,answer
    assert answer['result'] is converged and v['converged'] is converged,answer
    sol=v['configuration_solution'];assert sol['name']==names,answer
    q=sol['position'];assert len(q)==len(names) and all(type(x) in (int,float) and math.isfinite(x) for x in q),answer
    pos,orientation=fk(q);target=a['endeffector_pose']['position']
    pe=math.sqrt(sum((target[k]-p)**2 for k,p in zip('xyz',pos)))
    assert abs(pe-v['final_error']['position'])<1e-4,answer
    if a['ik_position_only']:
        assert v['final_error']['orientation'] is None,answer
        success=pe<a['position_tolerance']
    else:
        targetq=[a['endeffector_pose']['orientation'][k] for k in 'xyzw']
        dot=abs(sum(x*y for x,y in zip(targetq,orientation)))
        oe=2*math.acos(min(1,max(0,dot)))
        assert abs(oe-v['final_error']['orientation'])<1e-4,answer
        success=pe<a['position_tolerance'] and oe<a['orientation_tolerance']
    assert success is converged,answer
    assert 0<=v['iterations']<=a['max_iterations'],answer
    return q


def test_solve_reachable_immediate_and_iteration_controls():
    with Rosbridge() as r:
        version=load(r,spatial());names=[f'j{i}' for i in range(6)]
        desired=[.25,-.3,.15,.3,-.2,.4];pos,rotation=spatial_pose(desired)
        for method in ['JacobianTranspose','JacobianPseudoinverse']:
            for full in [False,True]:
                a=solve_args(pos,method,full)
                a['endeffector_pose']['orientation']=dict(zip('xyzw',rotation))
                before=r.call_service(JAC,request())['values']
                first=r.call_service(SOLVE,a)
                q=verify(first,version,names,a,spatial_pose,True)
                assert all(-1<=x<=1 for x in q)
                immediate=copy.deepcopy(a);immediate['joint_state']={'name':names,'position':q}
                answer=r.call_service(SOLVE,immediate)
                verify(answer,version,names,immediate,spatial_pose,True)
                assert answer['values']['iterations']==0,answer
                assert r.call_service(SOLVE,a)['values']==first['values']
                assert r.call_service(JAC,request())['values']==before
                for count in [0,1]:
                    limited=copy.deepcopy(a);limited['max_iterations']=count
                    answer=r.call_service(SOLVE,limited)
                    verify(answer,version,names,limited,spatial_pose,False)
                    assert answer['values']['iterations']==count,answer
                    if count==1:
                        step=r.call_service(STEP,limited)['values']['configuration_solution']['position']
                        assert all(abs(x-y)<1e-10 for x,y in zip(step,answer['values']['configuration_solution']['position']))
        # Off-diagonal revolute arm: target comes from a known non-singular pose.
        version=load(r,TWO)
        def planar(q):
            return ([math.cos(q[0])+math.cos(sum(q)),math.sin(q[0])+math.sin(sum(q)),0],quat((0,0,1),sum(q)))
        for method in ['JacobianTranspose','JacobianPseudoinverse']:
            a=solve_args(planar([.4,.8])[0],method);a['step_length']=.2;a['max_iterations']=2000
            a['joint_state']={'name':['elbow'],'position':[.5]}
            verify(r.call_service(SOLVE,a),version,['shoulder','elbow'],a,planar,True)
        # One-dimensional analytic trajectory proves requested alpha/damping are honored.
        version=load(r,sliders(['1 0 0']))
        for method in ['JacobianTranspose','JacobianPseudoinverse']:
            for alpha,damping in [(.2,.3),(.4,.8)]:
                a=solve_args((.8,0,0),method);a.update(step_length=alpha,damping=damping,max_iterations=3)
                reply=r.call_service(SOLVE,a)
                q=verify(reply,version,['j0'],a,lambda q:([q[0],0,0],(0,0,0,1)),False)
                gain=alpha if method=='JacobianTranspose' else alpha/(1+damping*damping)
                assert abs(q[0]-.8*(1-(1-gain)**3))<1e-10,reply


def test_solve_limits_continuous_and_final_errors():
    with Rosbridge() as r:
        version=load(r,spatial());names=[f'j{i}' for i in range(6)]
        a=solve_args((3,0,0));a['max_iterations']=30
        q=verify(r.call_service(SOLVE,a),version,names,a,spatial_pose,False)
        assert q[0]==1 and all(-1<=x<=1 for x in q)
        # Initial out-of-bounds state is projected even for a zero-step solve.
        a=solve_args((1,0,0));a['max_iterations']=0
        a['joint_state']={'name':['j0'],'position':[4]}
        q=verify(r.call_service(SOLVE,a),version,names,a,spatial_pose,True);assert q[0]==1
        xml='<robot><link name="base"/><link name="tip"/><joint name="turn" type="revolute"><parent link="base"/><child link="tip"/><axis xyz="0 0 1"/><limit lower="-.2" upper=".2"/></joint></robot>'
        version=load(r,xml);a=solve_args((0,0,0),full=True)
        a['endeffector_pose']['orientation']=dict(zip('xyzw',quat((0,0,1),.8)));a['max_iterations']=30
        fk=lambda q:([0,0,0],quat((0,0,1),q[0]))
        q=verify(r.call_service(SOLVE,a),version,['turn'],a,fk,False);assert q[0]==.2
        version=load(r,xml.replace('type="revolute"','type="continuous"'))
        a['joint_state']={'name':['turn'],'position':[7]}
        a['endeffector_pose']['orientation']=dict(zip('xyzw',quat((0,0,1),7.4)));a['max_iterations']=100
        q=verify(r.call_service(SOLVE,a),version,['turn'],a,fk,True);assert q[0]>7
        # Strict tolerance boundary and position-only orientation/tolerance ignored.
        version=load(r,sliders(['1 0 0']));a=solve_args((.5,0,0))
        a.update(max_iterations=0,position_tolerance=.5,orientation_tolerance=False)
        a['endeffector_pose']['orientation']=None
        verify(r.call_service(SOLVE,a),version,['j0'],a,lambda q:([q[0],0,0],(0,0,0,1)),False)


def test_solve_errors_reloads_and_performance():
    with Rosbridge() as r:
        xml=spatial();version=load(r,xml)
        for field,value in [('max_iterations',True),('max_iterations',-1),('max_iterations',1.5),
                            ('position_tolerance',0),('position_tolerance',False),('step_length',0),
                            ('damping',-1),('method','bad'),('endeffector_frame','missing'),
                            ('joint_state',{'name':['j0'],'position':[]})]:
            a=solve_args();a[field]=value;failure(r.call_service(SOLVE,a),version)
        for field,value in [('orientation_tolerance',0),('orientation_tolerance',True)]:
            a=solve_args(full=True);a[field]=value;failure(r.call_service(SOLVE,a),version)
        a=solve_args(full=True);a['endeffector_pose']['orientation']=None
        failure(r.call_service(SOLVE,a),version)
        bad=load(r,False);failure(r.call_service(SOLVE,solve_args()),bad)
        version=load(r,xml)
        verify(r.call_service(SOLVE,solve_args()),version,[f'j{i}' for i in range(6)],solve_args(),spatial_pose,True)
        # Ten joints, unreachable target, exactly 2000 updates. Queue a get behind each solve
        # to measure event-loop delay as well as solver reply time. Both methods exercised.
        axes=['1 0 0','0 1 0','0 0 1']*3+['1 0 0']
        version=load(r,sliders(axes));names=[f'j{i}' for i in range(10)]
        def fk(q):return ([sum(q[0::3]),sum(q[1::3]),sum(q[2::3])],(0,0,0,1))
        for method in ['JacobianTranspose','JacobianPseudoinverse']:
            a=solve_args((100,0,0),method,True);a['max_iterations']=2000
            start=time.monotonic()
            r.send({'op':'call_service','service':SOLVE,'id':{'solve':[1,True]},'args':a})
            r.send({'op':'call_service','service':'/param_server/get_param','id':'queued-get','args':{'name':'robot_description'}})
            reply=r.wait_for(lambda m:m.get('id')=={'solve':[1,True]},timeout=6)
            verify(reply,version,names,a,fk,False)
            assert reply['values']['iterations']==2000,reply
            queued=r.wait_for(lambda m:m.get('id')=='queued-get',timeout=6)
            elapsed=time.monotonic()-start
            assert queued['values']['version']==version and elapsed<5,(elapsed,queued)
            print(f'{method}: 2000 iterations and queued get {elapsed:.3f}s',flush=True)

    from final_integration import check_final_integration
    check_final_integration()
