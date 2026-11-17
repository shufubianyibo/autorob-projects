#!/usr/bin/env python3
"""Export this primitive-geometry URDF to legacy KinEval/Three.js r92."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
source = ROOT/'robots/dual_arm_cleaner.urdf'
doc = ET.parse(source).getroot()
def vector(value, default='0 0 0'):
    return list(map(float, (value or default).split()))
def origin(node):
    return {'xyz': vector(node.get('xyz') if node is not None else None),
            'rpy': vector(node.get('rpy') if node is not None else None)}
materials = {}
for material in doc.iter('material'):
    if material.find('color') is not None:
        materials[material.get('name')] = vector(material.find('color').get('rgba'))
robot = {'name': doc.get('name'), 'origin': {'xyz': [0,0,0], 'rpy': [0,0,0]},
         'base': 'base_link', 'links_geom_imported': True, 'links': {}, 'joints': {},
         'endeffector': {'frame': 'left_pusher_mount', 'position': [[0],[0],[0],[1]]}}
for link in doc.findall('link'):
    data = {}
    visual = link.find('visual')
    if visual is not None:
        shape = list(visual.find('geometry'))[0]
        if shape.tag not in ('box','cylinder'):
            raise ValueError('unsupported geometry: '+shape.tag)
        geometry = {'type': shape.tag}
        geometry.update({k: vector(v) if k=='size' else float(v) for k,v in shape.attrib.items()})
        material = visual.find('material')
        color = materials.get(material.get('name'), [0.55,0.6,0.65,1]) if material is not None else [0.55,0.6,0.65,1]
        data['visual'] = {'origin': origin(visual.find('origin')), 'geometry': geometry,
                          'material': {'rgba': color}}
    robot['links'][link.get('name')] = data
for joint in doc.findall('joint'):
    data = {'parent': joint.find('parent').get('link'), 'child': joint.find('child').get('link'),
            'type': joint.get('type'), 'origin': origin(joint.find('origin')),
            'axis': vector(joint.find('axis').get('xyz') if joint.find('axis') is not None else '1 0 0'),
            'angle': 0}
    if joint.find('limit') is not None:
        data['limit'] = {k: float(v) for k,v in joint.find('limit').attrib.items()}
    robot['joints'][joint.get('name')] = data
out = '// Generated from dual_arm_cleaner.urdf; URDF coordinates and meters preserved.\n'
out += '// Load after Three.js using home.html?robot=robots/robot_dual_arm_cleaner.js\n'
out += 'robot = '+json.dumps(robot, indent=2)+';\n'
out += '''
// Imported mode uses mesh objects, retaining each link's material color.
links_geom = {};
(function () {
    function originMatrix(o) {
        var q = new THREE.Quaternion().setFromEuler(new THREE.Euler(o.rpy[0],o.rpy[1],o.rpy[2],"ZYX"));
        return new THREE.Matrix4().compose(new THREE.Vector3(o.xyz[0],o.xyz[1],o.xyz[2]),q,new THREE.Vector3(1,1,1));
    }
    Object.keys(robot.links).forEach(function (name) {
        var v=robot.links[name].visual, geometry, material;
        if (!v) {
            // A single invisible point keeps KinEval's base bounding box finite.
            geometry=new THREE.Geometry(); geometry.vertices.push(new THREE.Vector3());
            material=new THREE.MeshBasicMaterial({visible:false});
        } else {
            var g=v.geometry;
            if (g.type === "box") geometry=new THREE.BoxGeometry(g.size[0],g.size[1],g.size[2]);
            else {
                geometry=new THREE.CylinderGeometry(g.radius,g.radius,g.length,48);
                // Three.js cylinders point along Y; URDF cylinders point along Z.
                geometry.applyMatrix(new THREE.Matrix4().makeRotationX(Math.PI/2));
            }
            geometry.applyMatrix(originMatrix(v.origin));
            var c=v.material.rgba;
            material=new THREE.MeshLambertMaterial({color:new THREE.Color(c[0],c[1],c[2]),transparent:c[3]<1,opacity:c[3]});
        }
        links_geom[name]=new THREE.Mesh(geometry,material);
        robot.links[name].children=[];
    });
    Object.keys(robot.joints).forEach(function (name) {
        var j=robot.joints[name];
        robot.links[j.parent].children.push(name);
        robot.links[j.child].parent=name;
    });
    // Static zero-pose transforms for the optional stencil preview adapter.
    // Rotate URDF Z-up into the legacy viewer's Y-up world once, at the root.
    var base=new THREE.Matrix4().makeRotationX(-Math.PI/2);
    function rows(m) { var a=m.elements; return [[a[0],a[4],a[8],a[12]],[a[1],a[5],a[9],a[13]],[a[2],a[6],a[10],a[14]],[a[3],a[7],a[11],a[15]]]; }
    function visit(link, world) {
        robot.links[link].xform=rows(world);
        robot.links[link].children.forEach(function (name) {
            var joint=robot.joints[name];
            var child=new THREE.Matrix4().multiplyMatrices(world,originMatrix(joint.origin));
            joint.xform=rows(child); visit(joint.child,child);
        });
    }
    visit(robot.base,base);
}());
'''
(ROOT/'robots/robot_dual_arm_cleaner.js').write_text(out)
print('Exported',len(robot['links']),'links and',len(robot['joints']),'joints')
