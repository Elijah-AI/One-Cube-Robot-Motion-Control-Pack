"""Construct the MuJoCo FK scene directly from URDF origins, axes and limits."""
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
NAMES = [f'leg_joint{i}' for i in range(1, 4)] + ['body_joint'] + [f'Joint{i}_{arm}' for arm in ('R',
    'L') for i in range(1, 8)]
TCP = {'R': ([0.1175, 0, 0.111], [-0.5, -0.5, -0.5, 0.5]), 'L': ([0.1134, 0, 0.094], [0.5, -0.5, 0.5, 0.5])}

def fmt(v):
    return ' '.join((f'{x:.15g}' for x in np.asarray(v).ravel()))

def quat(rot):
    return fmt(rot.as_quat()[[3, 0, 1, 2]])

def origin(elem):
    if elem is None:
        return {}
    a = np.fromstring(elem.get('rpy', '0 0 0'), sep=' ')
    return {'pos': elem.get('xyz', '0 0 0'), 'quat': quat(Rotation.from_euler('xyz', a))}

def scene(source):
    urdf = ET.parse(source).getroot()
    scene = ET.Element('mujoco', model='GX12-02 Roll')
    ET.SubElement(scene, 'compiler', angle='radian', boundmass='0.0001', boundinertia='1e-7',
        balanceinertia='true')
    ET.SubElement(scene, 'asset')
    world = ET.SubElement(scene, 'worldbody')
    links = {e.get('name'): e for e in urdf.findall('link')}
    bodies = {'base_link': ET.SubElement(world, 'body', name='base_link')}
    children = {}
    for j in urdf.findall('joint'):
        children.setdefault(j.find('parent').get('link'), []).append(j)

    def add_link(name):
        link = links[name]
        body = bodies[name]
        inertia = link.find('inertial')
        if inertia is not None and float(inertia.find('mass').get('value')) > 0:
            i = inertia.find('inertia')
            ET.SubElement(body, 'inertial', pos=inertia.find('origin').get('xyz'),
                mass=inertia.find('mass').get('value'), fullinertia=' '.join((i.get(key) for key in ['ixx',
                'iyy', 'izz', 'ixy', 'ixz', 'iyz'])))
        for j in children.get(name, []):
            child = j.find('child').get('link')
            nb = ET.SubElement(body, 'body', name=child, **origin(j.find('origin')))
            bodies[child] = nb
            jname = j.get('name')
            if jname in NAMES or jname in ('trans_R_joint', 'trans_l_joint'):
                if j.get('type') != 'fixed':
                    limit = j.find('limit')
                    ET.SubElement(nb, 'joint', name=jname,
                        type='slide' if j.get('type') == 'prismatic' else 'hinge',
                        axis=j.find('axis').get('xyz'), range=limit.get('lower') + ' ' + limit.get('upper'))
            add_link(child)
    add_link('base_link')
    for (arm, (p, q)) in TCP.items():
        alias = 'gripper_base_' + arm.lower() + '_link'
        if alias not in bodies:
            raise ValueError(f'Missing GX12-02 roll flange link: {alias}')
        b = bodies[alias]
        ET.SubElement(b, 'site', name='tcp_' + arm, pos=fmt(p), quat=quat(Rotation.from_quat(q)), size='.002',
            rgba='0 1 .5 .5')
    return scene

def compile_tree(tree):
    return mj.MjModel.from_xml_string(ET.tostring(tree, encoding='unicode'))
