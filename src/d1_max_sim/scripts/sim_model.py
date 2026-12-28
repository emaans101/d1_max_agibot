#!/usr/bin/env python3
"""Turn AGIBOT's max.urdf into a model Gazebo Fortress can simulate.

AGIBOT's file is left untouched. This script reads it and prints a new URDF:
  * sensor links have zero mass, which physics engines reject: inertia removed
  * collision meshes are replaced with boxes and cylinders (faster, more stable)
  * joint velocity limits are 0 in the file: set to the guide's Table 2 values
  * LiDARs, IMU, front camera, wheel drive and leg controllers are added
"""
import argparse
import math
import xml.etree.ElementTree as ET

LEGS = ('FBL', 'FAR', 'RBL', 'RAR')     # front-left, front-right, rear-left, rear-right
WHEEL_RADIUS = 0.096                    # measured from FBL_FOOT_LINK.STL (guide: 9 cm)
RPM = 2 * math.pi / 60


def box(size, xyz=(0, 0, 0)):
    return 'box', {'size': '%g %g %g' % size}, xyz, (0, 0, 0)


def cyl(r, l, xyz=(0, 0, 0), rpy=(0, 0, 0)):
    return 'cylinder', {'radius': str(r), 'length': str(l)}, xyz, rpy


def shape_for(name):
    side = 1 if name[1:3] == 'BL' else -1
    if name == 'BASE_LINK':
        return box((0.90, 0.22, 0.16))
    if name.endswith('HIP_LINK'):
        return box((0.06, 0.05, 0.24), (0, side * 0.055, -0.13))
    if name.endswith('KNEE_LINK'):
        return box((0.05, 0.04, 0.20), (0, side * 0.03, -0.11))
    if name.endswith('FOOT_LINK'):
        return cyl(WHEEL_RADIUS, 0.045, (0, side * 0.008, 0), (math.pi / 2, 0, 0))
    return None


def add_shape(link, tag, shape, rgba=None):
    kind, attrs, xyz, rpy = shape
    el = ET.SubElement(link, tag)
    ET.SubElement(el, 'origin', xyz='%g %g %g' % xyz, rpy='%g %g %g' % rpy)
    ET.SubElement(ET.SubElement(el, 'geometry'), kind, attrs)
    if rgba:
        ET.SubElement(ET.SubElement(el, 'material', name='simple_' + link.get('name')),
                      'color', rgba=rgba)


def lidar(link, topic, centre):
    # Simplification: each Airy is modelled as the 180 degree half that faces
    # away from the body, 32 rows instead of 96, so a laptop can keep up.
    return f'''
<gazebo reference="{link}"><sensor name="{topic}" type="gpu_lidar">
  <topic>{topic}</topic>
  <ignition_frame_id>{link}</ignition_frame_id>
  <update_rate>10</update_rate><always_on>1</always_on>
  <lidar><scan>
    <horizontal><samples>360</samples><min_angle>{centre - 1.5708}</min_angle><max_angle>{centre + 1.5708}</max_angle></horizontal>
    <vertical><samples>32</samples><min_angle>-0.7854</min_angle><max_angle>0.7854</max_angle></vertical>
  </scan><range><min>0.10</min><max>30.0</max></range>
  <noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise></lidar>
</sensor></gazebo>'''


def extras():
    out = lidar('F_AIRY_LINK', 'front_lidar', 0) + lidar('R_AIRY_LINK', 'rear_lidar', math.pi)
    out += '''
<gazebo reference="IMU_LUA300C_LINK"><sensor name="imu" type="imu">
  <topic>imu</topic><ignition_frame_id>IMU_LUA300C_LINK</ignition_frame_id>
  <update_rate>100</update_rate><always_on>1</always_on></sensor></gazebo>
<gazebo reference="F_IMX415_LINK"><sensor name="front_camera" type="camera">
  <pose>0.06 0 0 0 0 0</pose>
  <topic>front_camera</topic><ignition_frame_id>F_IMX415_LINK</ignition_frame_id>
  <update_rate>10</update_rate><camera><horizontal_fov>1.937</horizontal_fov>
  <image><width>640</width><height>360</height></image>
  <clip><near>0.05</near><far>50</far></clip></camera></sensor></gazebo>
<gazebo>
  <plugin filename="ignition-gazebo-joint-state-publisher-system" name="ignition::gazebo::systems::JointStatePublisher">
    <topic>joint_states</topic></plugin>
  <plugin filename="ignition-gazebo-odometry-publisher-system" name="ignition::gazebo::systems::OdometryPublisher">
    <odom_topic>odom_raw</odom_topic><odom_frame>odom</odom_frame>
    <robot_base_frame>BASE_LINK</robot_base_frame><dimensions>3</dimensions>
    <odom_publish_frequency>50</odom_publish_frequency></plugin>
  <plugin filename="ignition-gazebo-diff-drive-system" name="ignition::gazebo::systems::DiffDrive">
    <left_joint>FBL_FOOT_JOINT</left_joint><left_joint>RBL_FOOT_JOINT</left_joint>
    <right_joint>FAR_FOOT_JOINT</right_joint><right_joint>RAR_FOOT_JOINT</right_joint>
    <wheel_separation>WHEELSEP</wheel_separation><wheel_radius>%g</wheel_radius>
    <max_linear_acceleration>1.0</max_linear_acceleration><min_linear_acceleration>-1.5</min_linear_acceleration>
    <topic>cmd_vel</topic><odom_topic>wheel_odom_unused</odom_topic><tf_topic>wheel_tf_unused</tf_topic></plugin>
''' % WHEEL_RADIUS
    for leg in LEGS:
        for part in ('ABAD', 'HIP', 'KNEE'):
            j = f'{leg}_{part}_JOINT'
            out += f'''  <plugin filename="ignition-gazebo-joint-position-controller-system" name="ignition::gazebo::systems::JointPositionController">
    <joint_name>{j}</joint_name><topic>leg/{j}</topic>
    <p_gain>900</p_gain><i_gain>200</i_gain><d_gain>18</d_gain><i_max>40</i_max><i_min>-40</i_min>
    <cmd_max>150</cmd_max><cmd_min>-150</cmd_min></plugin>
'''
    out += '</gazebo>'
    for leg in LEGS:
        # fdir1 is the axle (z of the wheel cylinder): grip along the rolling direction, some
        # sideways slip so the robot can turn on the spot like a skid-steer.
        out += f'''
<gazebo reference="{leg}_FOOT_LINK"><mu1>MULAT</mu1><mu2>1.0</mu2><fdir1>0 0 1</fdir1></gazebo>'''
    return out


def build(path, meshes=True, wheel_separation=0.46, mu_lat=0.35):
    robot = ET.parse(path).getroot()
    for link in robot.iter('link'):
        name = link.get('name')
        inertial = link.find('inertial')
        if inertial is not None and float(inertial.find('mass').get('value')) == 0:
            link.remove(inertial)
        for c in link.findall('collision'):
            link.remove(c)
        shape = shape_for(name)
        if shape:
            add_shape(link, 'collision', shape)
        if not meshes:
            for v in link.findall('visual'):
                link.remove(v)
            if shape:
                add_shape(link, 'visual', shape,
                          '0.1 0.1 0.1 1' if 'FOOT' in name else '0.7 0.7 0.75 1')
    for joint in robot.iter('joint'):
        limit = joint.find('limit')
        if joint.get('type') == 'fixed':
            continue
        wheel = 'FOOT' in joint.get('name')
        limit.set('velocity', '%.2f' % ((1200 if wheel else 190) * RPM))
        limit.set('effort', '33' if wheel else '150')
    text = extras().replace('WHEELSEP', str(wheel_separation)).replace('MULAT', str(mu_lat))
    for el in ET.fromstring('<x>' + text + '</x>'):
        robot.append(el)
    return ET.tostring(robot, encoding='unicode')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('urdf')
    ap.add_argument('--simple', action='store_true', help='boxes instead of meshes')
    a = ap.parse_args()
    print(build(a.urdf, meshes=not a.simple))
