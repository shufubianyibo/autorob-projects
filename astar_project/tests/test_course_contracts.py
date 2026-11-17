#!/usr/bin/env python3
"""Grader entry point: connects to the runtime already started by make run.

Never launches, binds, stops, or replaces services in that runtime. Each group
publishes its own map and works even if an earlier test left a map installed.
"""
import contextlib
import copy
import math
from pathlib import Path
import random
import sys
import traceback
sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'local_tests'))
from test_project import Client, grid, arguments, publish, bfs, validate_path
from topic_contracts import publisher_ownership


@contextlib.contextmanager
def session():
    c, paths = Client(), Client()
    try:
        paths.subscribe('/path')
        yield c, paths
    finally:
        c.close(); paths.close()


def plan(c, paths, m, start, goal, args=None, expect=None):
    reachable = bfs(m, start, goal) is not None if expect is None else expect
    reply = c.call('/plan_path', arguments(m,start,goal) if args is None else args)
    assert reply['result'] is reachable, reply
    if reachable:
        validate_path(m,start,goal,reply,paths.receive())
    # Complete the original handler and then inspect subscriber FIFO. A duplicate
    # or stale path must not be silently discarded while waiting for this barrier.
    assert c.call('/heapify', {'values': []})['result'] is True
    assert paths.call('/heapify', {'values': []})['result'] is True
    paths.quiet(0.01)
    return reply


def heaps():
    with session() as (c,_):
        for numbers in ([],[7],[8,6,1,7,5,3,2],[3,1,1,2],[-1.25,3.5,0,-1.25]):
            reply=c.call('/heapify',{'values':numbers})
            assert reply['result'] is True
            h=reply['values']['heap']
            assert sorted(h)==sorted(numbers)
            assert all(h[(i-1)//2]<=h[i] for i in range(1,len(h)))
            reply=c.call('/heap_sort',{'numbers':numbers})
            assert reply['result'] is True and reply['values']['sorted']==sorted(numbers)


def geometry():
    with session() as (c,paths):
        m=grid(4,3,origin=(-4.5,-7.25),resolution=.5); publish(c,m)
        args=arguments(m,(0,0),(3,2)); args['start']['pose']['position'].update(x=-4.49,y=-7.24)
        args['tolerance']=2
        plan(c,paths,m,(0,0),(3,2),args)
        reply=plan(c,paths,m,(1,1),(1,1))
        assert len(reply['values']['plan']['poses'])==1
        plan(c,paths,m,(3,2),(0,0))


def boundaries():
    with session() as (c,paths):
        m=grid(3,3,origin=(-4.5,-7.25),resolution=.1); publish(c,m)
        for endpoint in ('start','goal'):
            for axis,origin in [('x',-4.5),('y',-7.25)]:
                for world,valid in [(origin-0.01,False),(origin+3*.1,False),
                                    (math.nextafter(origin+3*.1,-math.inf),True)]:
                    cell=(2,1) if axis=='x' else (1,2)
                    start,goal=(cell,(0,0)) if endpoint=='start' else ((0,0),cell)
                    args=arguments(m,start,goal); args[endpoint]['pose']['position'][axis]=world
                    plan(c,paths,m,start,goal,args,valid)


def occupancy():
    with session() as (c,paths):
        for value in (-1,0,1,49,50,100):
            m=grid(3,1,[0,value,0]); publish(c,m)
            plan(c,paths,m,(0,0),(2,0))
            plan(c,paths,m,(1,0),(1,0))
        m=grid(3,2,[100,100,0,0,100,100]); publish(c,m)
        plan(c,paths,m,(2,0),(0,1))
        m=grid(2,2,[0,100,100,0]); publish(c,m)
        plan(c,paths,m,(0,0),(1,1))


def replacement():
    with session() as (c,paths):
        a=grid(5,3); b=grid(5,3)
        for y in range(3): b['data'][y*5+2]=100
        for m in (a,b,a,grid(2,4,origin=(3,-6),resolution=.25),a):
            publish(c,m); goal=(m['info']['width']-1,m['info']['height']-1)
            plan(c,paths,m,(0,0),goal)
        for key,value in [('width',0),('resolution',-.5)]:
            bad=copy.deepcopy(a); bad['data']=[100]*15; bad['info'][key]=value
            publish(c,bad); plan(c,paths,a,(0,0),(4,2))


def header_metadata():
    with session() as (c,paths):
        for header in ({}, {'stamp': {'secs': 0, 'nsecs': 0}},
                       {'frame_id': ''}, {'frame_id': 'external_grid'}):
            m=grid(3,2); m['header']=header
            publish(c,m); plan(c,paths,m,(0,0),(2,1))
            m['data']=[100]*6
            publish(c,m); plan(c,paths,m,(0,0),(2,1))


def optimality():
    with session() as (c,paths):
        rng=random.Random(21)
        for _ in range(30):
            w,h=rng.randint(3,10),rng.randint(3,10)
            m=grid(w,h,[100 if rng.random()<.3 else 0 for _ in range(w*h)])
            m['data'][0]=m['data'][-1]=0
            publish(c,m); plan(c,paths,m,(0,0),(w-1,h-1))


def main():
    failed=False
    for name,fn in [
        ('Publisher registration, immediate unadvertise and connection ownership',publisher_ownership),
        ('Heap multiset and min-heap ordering',heaps),
        ('Cell centers, nonzero origin, singleton and exact path publication',geometry),
        ('Decimal upper edges and lower-bound rejection',boundaries),
        ('Occupancy thresholds, no row wrapping or corner cutting',occupancy),
        ('Map replacement and invalid-map preservation',replacement),
        ('Map header metadata does not prevent loading or replacement',header_metadata),
        ('Optimal four-connected paths against independent BFS',optimality),
    ]:
        try: fn()
        except Exception:
            failed=True; print('FAIL '+name,flush=True); traceback.print_exc(file=sys.stderr)
        else: print('PASS '+name,flush=True)
    return int(failed)


if __name__=='__main__': sys.exit(main())
