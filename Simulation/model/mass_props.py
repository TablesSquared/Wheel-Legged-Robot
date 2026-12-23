# [cheesecake] lumps the vendor URDF (legs locked in the URDF pose) into body + 2 wheels, writes mass_props.json
import json
import os
import xml.etree.ElementTree as ET
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
root = ET.parse(os.path.join(HERE, '../../CAD/wheel_legged_urdf_pkg.urdf')).getroot()
WHEELS = ['left_wheel_motor_link', 'right_wheel_motor_link']


def vec(e, k):
    return np.array([float(x) for x in e.get(k).split()])


def rot(a):
    c, s = np.cos(a), np.sin(a)
    return (np.array([[c[2], -s[2], 0], [s[2], c[2], 0], [0, 0, 1]])
            @ np.array([[c[1], 0, s[1]], [0, 1, 0], [-s[1], 0, c[1]]])
            @ np.array([[1, 0, 0], [0, c[0], -s[0]], [0, s[0], c[0]]]))


def pose(o):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = rot(vec(o, 'rpy')), vec(o, 'xyz')
    return M


joints = {j.find('child').get('link'): (j.find('parent').get('link'), pose(j.find('origin')))
          for j in root.findall('joint')}
# [cheesecake] removes the 0.19 deg export tilt, as in CAD/src/assembly.py
tilt = np.eye(4)
tilt[:3, :3] = rot(np.array([0, 0.0033107, 0]))


def fk(link):
    return tilt if link == 'base_link' else fk(joints[link][0]) @ joints[link][1]


def lump(names):
    parts = []
    for l in root.findall('link'):
        if l.get('name') not in names:
            continue
        i = l.find('inertial')
        q = {k: float(v) for k, v in i.find('inertia').attrib.items()}
        I = np.array([[q['ixx'], q['ixy'], q['ixz']], [q['ixy'], q['iyy'], q['iyz']], [q['ixz'], q['iyz'], q['izz']]])
        M = fk(l.get('name')) @ pose(i.find('origin'))
        parts.append((float(i.find('mass').get('value')), M[:3, 3], M[:3, :3] @ I @ M[:3, :3].T))
    m = sum(p[0] for p in parts)
    c = sum(p[0] * p[1] for p in parts) / m
    total = np.zeros((3, 3))
    for mi, x, Ii in parts:
        d = x - c
        total += Ii + mi * (d @ d * np.eye(3) - np.outer(d, d))
    return {'mass': m, 'com': c.tolist(), 'inertia_about_com': total.tolist()}


body = lump([l.get('name') for l in root.findall('link') if l.get('name') not in WHEELS])
out = {'units': 'kg, m, kg m2; frame base_link: X forward, Y left, Z up', 'body': body}
for w in WHEELS:
    out[w] = dict(lump([w]), axle=fk(w)[:3, 3].tolist())
out['com_height_above_axle'] = body['com'][2] - out[WHEELS[0]]['axle'][2]
out['com_x_minus_axle_x'] = body['com'][0] - out[WHEELS[0]]['axle'][0]
with open(os.path.join(HERE, 'mass_props.json'), 'w') as f:
    json.dump(out, f, indent=1)
print(json.dumps(out))
