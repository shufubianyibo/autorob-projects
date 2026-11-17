"""Independent expectations/helpers for the external checkpoint tests."""
import math
import xml.etree.ElementTree as ET

SET='/param_server/set_param'
GET='/param_server/get_param'
JAC='/ik/robot_jacobian'
TWO='''<robot><link name="base"/><link name="upper"/><link name="fore"/><link name="tip"/>
<joint name="shoulder" type="revolute"><parent link="base"/><child link="upper"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
<joint name="elbow" type="revolute"><parent link="upper"/><child link="fore"/><origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
<joint name="tip_mount" type="fixed"><parent link="fore"/><child link="tip"/><origin xyz="1 0 0"/></joint></robot>'''

def load(r,xml):
    answer=r.call_service(SET,{'name':'robot_description','value':xml})
    assert answer['result'] is True,answer
    return answer['values']['version']

def request(link='tip',names=(),positions=()):
    return {'endeffector_frame':link,'joint_state':{'name':list(names),'position':list(positions)}}

def check(answer,version,names,rows=None):
    assert answer['op']=='service_response' and answer['service']==JAC,answer
    assert answer['result'] is True and isinstance(answer['status'],str),answer
    v=answer['values']
    assert v['description_version']==version,answer
    assert v['joint_names']==names,answer
    assert len(v['jacobian'])==len(names),answer
    assert all(len(row)==6 and all(type(x) in (int,float) and math.isfinite(x) for x in row) for row in v['jacobian']),answer
    if rows is not None:
        assert len(rows)==len(names)
        for row,want in zip(v['jacobian'],rows):
            assert all(abs(x-y)<=1e-4 for x,y in zip(row,want)),(row,want)
    return v['jacobian']

def failure(answer,version):
    assert answer['result'] is False and answer['status'],answer
    assert answer['values']['description_version']==version,answer

# Row-major transform oracle; no student Rust helpers used.
def identity():return [[float(r==c) for c in range(4)] for r in range(4)]
def mul(a,b):return [[sum(a[r][k]*b[k][c] for k in range(4)) for c in range(4)] for r in range(4)]
def rotation(axis,q):
    norm=math.hypot(*axis); x,y,z=[v/norm for v in axis]
    a=[x,y,z]; skew=[[0,-z,y],[z,0,-x],[-y,x,0]]; t=identity()
    for r in range(3):
        for c in range(3):t[r][c]=math.cos(q)*(r==c)+(1-math.cos(q))*a[r]*a[c]+math.sin(q)*skew[r][c]
    return t

def model(xml):
    root=ET.fromstring(xml)
    for e in root.iter(): e.tag=e.tag.split('}')[-1]
    links=[e.attrib['name'] for e in root.findall('link')]
    joints=root.findall('joint')
    children={j.find('child').attrib['link']:j for j in joints}
    base=next(n for n in links if n not in children)
    return base,children,links

def chain(xml,link):
    base,children,_=model(xml); path=[]
    while link!=base:
        j=children[link];path.append(j);link=j.find('parent').attrib['link']
    return path[::-1]

def fk(path,positions):
    t=identity()
    for j in path:
        o=j.find('origin'); attrs={} if o is None else o.attrib
        xyz=[float(x) for x in attrs.get('xyz','0 0 0').split()]
        r,p,y=[float(x) for x in attrs.get('rpy','0 0 0').split()]
        origin=mul(mul(rotation([0,0,1],y),rotation([0,1,0],p)),rotation([1,0,0],r))
        for i in range(3):origin[i][3]=xyz[i]
        axis=j.find('axis'); a=[float(x) for x in ('1 0 0' if axis is None else axis.attrib.get('xyz','1 0 0')).split()]
        q=positions.get(j.attrib['name'],0); motion=identity();kind=j.attrib['type']
        if kind in ('continuous','revolute'):motion=rotation(a,q)
        elif kind=='prismatic':
            for i in range(3):motion[i][3]=a[i]*q
        t=mul(mul(t,origin),motion)
    return t

def finite_rows(path,positions):
    base=fk(path,positions); rows=[];h=1e-6
    for joint in path:
        if joint.attrib['type']=='fixed':continue
        name=joint.attrib['name'];q=positions.get(name,0)
        p=fk(path,{**positions,name:q+h});m=fk(path,{**positions,name:q-h})
        row=[(p[i][3]-m[i][3])/(2*h) for i in range(3)]
        w=[[sum((p[r][k]-m[r][k])/(2*h)*base[c][k] for k in range(3)) for c in range(3)] for r in range(3)]
        row.extend([(w[2][1]-w[1][2])/2,(w[0][2]-w[2][0])/2,(w[1][0]-w[0][1])/2]);rows.append(row)
    return rows
