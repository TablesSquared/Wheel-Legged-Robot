# [cheesecake] CAD v2 + URDF -> meshes/*.stl (one per link and colour), legs.json, model.sdf
import json, math, os, sys
import xml.etree.ElementTree as ET
import numpy as np, trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.environ.get('CAD', os.path.join(HERE, '../../CAD'))
sys.dont_write_bytecode = True  # [cheesecake] keep CAD/ untouched
sys.path[:0] = [os.path.join(CAD, 'src'), os.path.join(HERE, '..')]
from assembly import layout, part, joints, R
from common import to_mesh
from balance import ik, joint_targets, JOINTS, HIP_X, THIGH, SHANK, H_DEF, RADIUS, H_MIN, H_MAX

J = joints()
def fk(l):
    return R(np.degrees(.0033107), 'y') if l == 'base_link' else fk(J[l][0]) @ J[l][1]
def pos(l):
    return fk(l)[:3, 3] / 1000

SIDES = {'left': 1, 'right': -1}
LINKS = ('back_thigh', 'back_shank', 'front_thigh', 'front_shank')
URDF_LINKS = {'front_thigh': ['front_motor_link'], 'front_shank': ['l1_link'],
              'back_thigh': ['back_motor_link'], 'back_shank': ['l4_link', 'l3_link']}
PART = {'l1': 'front_thigh', 'l2': 'front_shank', 'l3': 'back_shank', 'l4': 'back_thigh'}
LINK_Y = 0.15


def planar(a):
    # [cheesecake] CCW rotation in the x-z plane
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])


def ang(v):
    return math.atan2(v[2], v[0])


def zero_pose(side):
    # [cheesecake] link -> (proximal joint xz0, angle0, URDF proximal joint, URDF angle)
    out = {}
    for chain, sx in (('front', 1), ('back', -1)):
        hip = np.array([sx * HIP_X, 0, 0])
        a_t, a_s = ik(H_DEF, sx)
        knee = hip + THIGH * np.array([math.cos(a_t), 0, math.sin(a_t)])
        hip_u = pos(f'{side}_{chain}_motor_link')
        knee_u = pos(f'{side}_{"l1" if chain == "front" else "l4"}_link')
        foot_u = pos(f'{side}_wheel_motor_link')
        y = SIDES[side] * LINK_Y
        at = lambda p: np.array([p[0], y, p[2]])
        out[f'{chain}_thigh'] = (at(hip), a_t, at(hip_u), ang(knee_u - hip_u))
        out[f'{chain}_shank'] = (at(knee), a_s, at(knee_u), ang(foot_u - knee_u))
    return out


urdf = ET.parse(os.path.join(CAD, 'wheel_legged_urdf_pkg.urdf')).getroot()
UL = {l.get('name'): l.find('inertial') for l in urdf.findall('link')}
def vec(e, k):
    return np.array([float(x) for x in e.get(k).split()])


def inertial(name):
    i = UL[name]
    q = {k: float(v) for k, v in i.find('inertia').attrib.items()}
    I = np.array([[q['ixx'], q['ixy'], q['ixz']], [q['ixy'], q['iyy'], q['iyz']], [q['ixz'], q['iyz'], q['izz']]])
    o = i.find('origin')
    assert not vec(o, 'rpy').any()
    M = fk(name)
    return float(i.find('mass').get('value')), (M[:3, :3] @ (vec(o, 'xyz') * 1000) + M[:3, 3]) / 1000, M[:3, :3] @ I @ M[:3, :3].T


def lump(items):
    m = sum(p[0] for p in items)
    c = sum(p[0] * p[1] for p in items) / m
    I = sum(Ii + mi * ((x - c) @ (x - c) * np.eye(3) - np.outer(x - c, x - c)) for mi, x, Ii in items)
    return m, c, I


ZERO = {s: zero_pose(s) for s in SIDES}
inert, local = {}, {k: [] for k in LINKS}
for s in SIDES:
    for k in LINKS:
        m, c, I = lump([inertial(f'{s}_{n}') for n in URDF_LINKS[k]])
        p0, a0, pu, au = ZERO[s][k]
        Rm = planar(a0 - au)
        d = c - pu
        inert[s, k] = (m, Rm @ d + [0, c[1] - p0[1] - d[1], 0], Rm @ I @ Rm.T)
        uv = planar(-au) @ d  # [cheesecake] along / across the link
        local[k].append((m, uv[0], uv[2], I[1, 1]))
base = lump([inertial(n) for n in ('base_link', 'imu_link', 'laser')])

mp = json.load(open(os.path.join(HERE, 'mass_props.json')))
json.dump({'base': {'m': base[0], 'x': base[1][0], 'z': base[1][2], 'iyy': base[2][1, 1]},
           'links': {k: dict(zip(('m', 'u', 'w', 'iyy'), np.mean(v, 0).tolist())) for k, v in local.items()}},
          open(os.path.join(HERE, 'legs.json'), 'w'), indent=1)

# [cheesecake] meshes
AXLE = {s: np.array(mp[s + '_wheel_motor_link']['axle']) for s in SIDES}
GROUP = {(.17, .18, .2): 'black', (.12, .12, .14): 'black', (.42, .44, .48): 'grey', (.72, .73, .75): 'steel',
         (.95, .5, .12): 'orange', (.98, .68, .3): 'amber', (.08, .08, .09): 'rubber', (.1, .5, .22): 'green',
         (.8, .1, .1): 'red', (.35, .05, .05): 'red', (.85, .65, .1): 'amber'}
HIDDEN = ('tray', 'battery', 'board_bracket', 'clamp_tray')  # [cheesecake] inside the shell
WHEEL = ('_wheel_motor', '_wheel_hub', '_wheel_hub_1', '_tyre')
cache, out = {}, {}
for name, f, M, colour in layout('v2'):
    if name.startswith(HIDDEN):
        continue
    if f not in cache:
        cache[f] = to_mesh(part(f), 1.5, 1.2)
    m = cache[f].copy()
    m.apply_transform(M)
    m.apply_scale(.001)
    side = name.split('_')[0]
    rest = name[len(side):]
    link = 'body'
    if side in SIDES and rest in WHEEL:
        link = side + '_wheel'
        m.apply_translation(-AXLE[side])
    elif side in SIDES and rest[1:3] in PART:
        k = PART[rest[1:3]]
        link = f'{side}_{k}'
        p0, a0, pu, au = ZERO[side][k]
        y = m.vertices[:, 1].copy()
        m.vertices = (m.vertices - pu) @ planar(a0 - au).T
        m.vertices[:, 1] = y - p0[1]  # [cheesecake] y unchanged, relative to link origin
    out.setdefault((link, GROUP[tuple(colour)]), []).append(m)

meshes = {}
for (link, col), ms in sorted(out.items()):
    m = trimesh.util.concatenate(ms)
    m.export(os.path.join(HERE, 'meshes', f'{link}_{col}.stl'))
    meshes.setdefault(link, []).append((col, m.bounds))

# [cheesecake] model.sdf
RGB = {'amber': '0.98 0.68 0.3', 'black': '0.05 0.05 0.06', 'green': '0.1 0.5 0.22', 'grey': '0.42 0.44 0.48',
       'orange': '0.95 0.5 0.12', 'red': '0.6 0.06 0.06', 'steel': '0.72 0.73 0.75', 'rubber': '0.03 0.03 0.03'}
f = lambda v: ' '.join(f'{x:.6g}' for x in v)


def visuals(link):
    return ''.join(f'''
      <visual name="v_{link}_{c}">
        <visibility_flags>2</visibility_flags>
        <geometry><mesh><uri>meshes/{link}_{c}.stl</uri></mesh></geometry>
        <material><ambient>{RGB[c]} 1</ambient><diffuse>{RGB[c]} 1</diffuse><specular>0.2 0.2 0.2 1</specular></material>
      </visual>''' for c, _ in meshes[link])


def inertia_xml(m, c, I):
    return (f'<inertial><pose>{f(c)} 0 0 0</pose><mass>{m:.6g}</mass><inertia><ixx>{I[0,0]:.6g}</ixx><iyy>{I[1,1]:.6g}</iyy>'
            f'<izz>{I[2,2]:.6g}</izz><ixy>{I[0,1]:.6g}</ixy><ixz>{I[0,2]:.6g}</ixz><iyz>{I[1,2]:.6g}</iyz></inertia></inertial>')


def joint(name, parent, child, lim=(-1e16, 1e16)):
    return f'''
    <joint name="{name}" type="revolute">
      <parent>{parent}</parent><child>{child}</child>
      <axis><xyz>0 1 0</xyz><limit><lower>{lim[0]:.6g}</lower><upper>{lim[1]:.6g}</upper></limit><dynamics><damping>0.001</damping></dynamics></axis>
    </joint>'''


links, jts, plugins, names = '', '', '', []
for s, sy in SIDES.items():
    for k in LINKS:
        p0, a0 = ZERO[s][k][:2]
        col = ''
        if k.startswith('back'):  # [cheesecake] front links collision-free
            L = THIGH if k == 'back_thigh' else SHANK
            yc = np.mean([b[:, 1].mean() for _, b in meshes[f'{s}_{k}']])
            col = (f'\n      <collision name="c"><pose>{f([L / 2 * math.cos(a0), yc, L / 2 * math.sin(a0)])} 0 {-a0:.6g} 0</pose>'
                   f'<geometry><box><size>{L} 0.02 0.04</size></box></geometry></collision>')
        links += f'''
    <link name="{s}_{k}">
      <pose>{f(p0)} 0 0 0</pose>
      {inertia_xml(*inert[s, k])}{col}{visuals(f'{s}_{k}')}
    </link>'''
    for chain in ('back', 'front'):
        for j, parent, child in (('hip', 'base_link', f'{s}_{chain}_thigh'), ('knee', f'{s}_{chain}_thigh', f'{s}_{chain}_shank')):
            n = f'{s}_{chain}_{j}_joint'
            names.append(n)
            i = JOINTS.index(f'{s}_{chain}_{j}')
            q = [joint_targets(h)[i % 4] for h in np.linspace(H_MIN, H_MAX, 49)]
            jts += joint(n, parent, child, (min(q) - 0.05, max(q) + 0.05))
            plugins += f'''
    <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
      <joint_name>{n}</joint_name><topic>/leg/{s}_{chain}_{j}</topic>
    </plugin>'''
    w = mp[f'{s}_wheel_motor_link']
    links += f'''
    <link name="{s}_wheel">
      <pose>{f([0, sy * abs(w['axle'][1]), -H_DEF])} 0 0 0</pose>
      {inertia_xml(w['mass'], [0, -sy * 0.005, 0], np.diag([0.00251, 0.004744, 0.00251]))}
      <collision name="tyre">
        <pose>0 {-sy * 0.0067} 0 1.5708 0 0</pose>
        <geometry><cylinder><radius>{RADIUS}</radius><length>0.053</length></cylinder></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>{visuals(f'{s}_wheel')}
    </link>'''
    jts += joint(f'{s}_wheel_joint', f'{s}_back_shank', f'{s}_wheel')
    names.append(f'{s}_wheel_joint')
    plugins += f'''
    <plugin filename="gz-sim-apply-joint-force-system" name="gz::sim::systems::ApplyJointForce">
      <joint_name>{s}_wheel_joint</joint_name>
    </plugin>'''


def sensor_link(name, p, sensor):
    return f'''
    <link name="{name}">
      <pose>{p} 0 0 0</pose>
      <inertial><mass>0.001</mass><inertia><ixx>1e-06</ixx><iyy>1e-06</iyy><izz>1e-06</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>{sensor}
    </link>'''


lidar = sensor_link('base_laser', '0.045 0 0.10385', '''
      <sensor name="lidar" type="gpu_lidar">
        <topic>/scan</topic>
        <gz_frame_id>base_laser</gz_frame_id>
        <update_rate>10</update_rate>
        <always_on>1</always_on>
        <lidar>
          <scan><horizontal><samples>500</samples><min_angle>-3.14159265</min_angle><max_angle>3.12902628</max_angle></horizontal></scan>
          <range><min>0.03</min><max>12</max></range>
          <noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise>
          <visibility_mask>1</visibility_mask> <!-- [cheesecake] robot visuals are flag 2: no self-hits -->
        </lidar>
      </sensor>''')
imu = sensor_link('imu_link', '0 0 0', '''
      <sensor name="imu" type="imu">
        <topic>/imu/data</topic>
        <gz_frame_id>imu_link</gz_frame_id>
        <update_rate>500</update_rate>
        <always_on>1</always_on>
      </sensor>''')
jn = ''.join(f'<joint_name>{n}</joint_name>' for n in names)
open(os.path.join(HERE, 'model.sdf'), 'w', newline='\n').write(f'''<?xml version="1.0"?>
<!-- [cheesecake] generated by bake_meshes.py; zero pose = leg height {H_DEF} m -->
<sdf version="1.11">
  <model name="rig_biped">
    <link name="base_link">
      {inertia_xml(*base)}
      <collision name="shell"><pose>0 0 0.014 0 0 0</pose><geometry><box><size>0.24 0.2 0.148</size></box></geometry></collision>{visuals('body')}
    </link>{links}{lidar}{imu}{jts}
    <joint name="laser_joint" type="fixed"><parent>base_link</parent><child>base_laser</child></joint>
    <joint name="imu_joint" type="fixed"><parent>base_link</parent><child>imu_link</child></joint>{plugins}
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
      <topic>/joint_states</topic>
      {jn}
      <update_rate>500</update_rate>
    </plugin>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <dimensions>3</dimensions>
      <odom_frame>odom</odom_frame>
      <robot_base_frame>base_link</robot_base_frame>
      <odom_publish_frequency>50</odom_publish_frequency>
      <odom_topic>/ground_truth/odom</odom_topic>
      <tf_topic>/ground_truth/tf_unused</tf_topic>
    </plugin>
  </model>
</sdf>
''')

# [cheesecake] geometry checks: URDF heights, masses, lidar plane (z 0.10385) vs leg meshes over the range
print('URDF heights m', {s: round(-pos(f'{s}_wheel_motor_link')[2], 4) for s in SIDES})
print('mass total', round(base[0] + sum(v[0] for v in inert.values()) + 2 * 0.842051, 4))
top = -9
for s in SIDES:
    for k in LINKS:
        sx = 1 if k.startswith('front') else -1
        p0, a0 = ZERO[s][k][:2]
        v = np.vstack([trimesh.load(os.path.join(HERE, 'meshes', f'{s}_{k}_{c}.stl')).vertices for c, _ in meshes[f'{s}_{k}']])
        for h in np.linspace(H_MIN, H_MAX, 49):
            a_t, a_s = ik(h, sx)
            a = a_t if k.endswith('thigh') else a_s
            z0 = 0 if k.endswith('thigh') else THIGH * math.sin(a_t)
            top = max(top, float(((v @ planar(a - a0).T)[:, 2] + z0).max()))
print('highest leg point z m', round(top, 4), '(lidar beam 0.1039)')
