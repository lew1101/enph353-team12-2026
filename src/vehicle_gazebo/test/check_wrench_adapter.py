#!/usr/bin/env python3
"""Integration test with real Gazebo physics and the installed ROS wrench bridge.
Run in a sourced workspace with unique ROS_DOMAIN_ID and GZ_PARTITION values.
"""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import Wrench
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.wrench_pb2 import Wrench as GzWrench
from gz.transport13 import Node as GzNode

parser = argparse.ArgumentParser()
parser.add_argument('--output', default='/tmp/vehicle_wrench_test')
args = parser.parse_args()
out = Path(args.output)
out.mkdir(parents=True, exist_ok=True)
world = 'wrench_adapter_test'
robot = Path(get_package_share_directory('vehicle_description'))
env = os.environ.copy()
env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = str(Path(get_package_prefix('vehicle_gazebo')) / 'lib')
env['GZ_SIM_RESOURCE_PATH'] = str(robot.parent)
expanded = subprocess.check_output(['xacro', str(robot / 'urdf/drone.urdf.xacro')], env=env)
(out / 'drone.urdf').write_bytes(expanded)
converted = subprocess.check_output(['gz', 'sdf', '-p', str(out / 'drone.urdf')], env=env)
model = ET.fromstring(converted).find('model')
model.set('name', 'test_drone')
# Keep the actual reduced mass/inertia/geometry and adapter; omit rendering and IMU
# updates only in this isolated actuation test. The complete scene is tested separately.
for link in model.findall('link'):
    for sensor in link.findall('sensor'):
        link.remove(sensor)
for plugin in model.findall('plugin'):
    if plugin.get('name') != 'vehicle_gazebo::WrenchAdapter':
        model.remove(plugin)
root = ET.Element('sdf', version='1.11')
w = ET.SubElement(root, 'world', name=world)
ET.SubElement(w, 'gravity').text = '0 0 0'
physics = ET.SubElement(w, 'physics', name='physics', type='ignored')
ET.SubElement(physics, 'max_step_size').text = '0.001'
ET.SubElement(physics, 'real_time_factor').text = '1'
for filename, name in [('physics', 'Physics'), ('user-commands', 'UserCommands'),
                       ('scene-broadcaster', 'SceneBroadcaster')]:
    ET.SubElement(w, 'plugin', filename=f'gz-sim-{filename}-system', name=f'gz::sim::systems::{name}')
w.append(model)
timed = copy.deepcopy(model)
timed.set('name', 'timeout_drone')
ET.SubElement(timed, 'pose').text = '0 2 0 0 0 0'
p = timed.find("plugin[@name='vehicle_gazebo::WrenchAdapter']")
p.find('topic').text = '/vehicle/timeout_wrench_cmd'
p.find('command_timeout').text = '0.2'
w.append(timed)
ET.ElementTree(root).write(out / 'world.sdf')

rclpy.init()
node = rclpy.create_node('wrench_adapter_validation')
pub = node.create_publisher(Wrench, '/vehicle/wrench_cmd', 10)
gz = GzNode()
poses = {name: [] for name in ['test_drone', 'timeout_drone']}

def receive(msg):
    stamp = msg.header.stamp.sec + msg.header.stamp.nsec / 1e9
    for pose in msg.pose:
        if pose.name in poses:
            q = pose.orientation
            yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
            poses[pose.name].append([stamp, pose.position.x, pose.position.y,
                                     pose.position.z, q.x, q.y, q.z, q.w, yaw])

gz.subscribe(Pose_V, f'/world/{world}/dynamic_pose/info', receive)
timeout_pub = gz.advertise('/vehicle/timeout_wrench_cmd', GzWrench)
logs = [open(out / 'gazebo.log', 'w'), open(out / 'bridge.log', 'w')]
processes = [subprocess.Popen(['gz', 'sim', '-s', '-r', str(out / 'world.sdf')], env=env,
                             stdout=logs[0], stderr=subprocess.STDOUT, start_new_session=True),
             subprocess.Popen(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', '--ros-args',
                               '-p', 'config_file:=' + str(Path(get_package_share_directory('vehicle_bringup')) /
                                                          'config/wrench_bridge.yaml')], env=env,
                              stdout=logs[1], stderr=subprocess.STDOUT, start_new_session=True)]
results = {}

def spin(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.01)

def command(fx=0.0, fy=0.0, fz=0.0, tz=0.0, tx=0.0, ty=0.0):
    m = Wrench()
    m.force.x, m.force.y, m.force.z, m.torque.z = fx, fy, fz, tz
    m.torque.x, m.torque.y = tx, ty
    pub.publish(m)

def acceleration(name='test_drone', field=1, duration=0.65):
    start = poses[name][-1][0]
    spin(duration)
    a = np.array([p for p in poses[name] if p[0] > start + 0.15])
    assert len(a) >= 10, 'Not enough physics samples'
    return float(2*np.polyfit(a[:, 0] - a[0, 0], a[:, field], 2)[0])

def orient_drone(yaw=0.0, pitch=0.0):
    q = [-math.sin(yaw/2)*math.sin(pitch/2),
         math.cos(yaw/2)*math.sin(pitch/2),
         math.sin(yaw/2)*math.cos(pitch/2),
         math.cos(yaw/2)*math.cos(pitch/2)]
    subprocess.run(['gz', 'service', '-s', f'/world/{world}/set_pose',
                    '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '2000', '--req',
                    'name: "test_drone", position: {x: 0, y: 0, z: 0}, '
                    f'orientation: {{x: {q[0]}, y: {q[1]}, z: {q[2]}, w: {q[3]}}}'],
                   stdout=subprocess.DEVNULL, env=env, check=True)
    spin(0.15)
    assert abs(np.dot(poses['test_drone'][-1][4:8], q)) > 0.9999

def reset_world():
    subprocess.run(['gz', 'service', '-s', f'/world/{world}/control', '--reqtype', 'gz.msgs.WorldControl',
                    '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req', 'reset: {all: true}'],
                   stdout=subprocess.DEVNULL, env=env, check=True)
    poses['test_drone'].clear()
    deadline = time.monotonic() + 5
    while not poses['test_drone'] and time.monotonic() < deadline:
        spin(0.1)
    assert poses['test_drone'], 'No fresh pose after reset'

def world_angular_acceleration():
    start = poses['test_drone'][-1][0]
    spin(0.65)
    a = np.array([p for p in poses['test_drone'] if p[0] > start + 0.15])
    q0, q1 = a[:-1, 4:8], a[1:, 4:8]
    dt = np.diff(a[:, 0])
    # q1 * conjugate(q0) expresses the rotation increment in world axes.
    vector = -q1[:, 3:4]*q0[:, :3] + q0[:, 3:4]*q1[:, :3] - np.cross(q1[:, :3], q0[:, :3])
    scalar = q1[:, 3]*q0[:, 3] + np.sum(q1[:, :3]*q0[:, :3], axis=1)
    vector[scalar < 0] *= -1
    omega = 2*vector/dt[:, None]
    midpoint = (a[:-1, 0] + a[1:, 0])/2 - a[0, 0]
    return [float(np.polyfit(midpoint, omega[:, axis], 1)[0]) for axis in range(3)]

try:
    end = time.monotonic() + 25
    while time.monotonic() < end and (not all(poses.values()) or pub.get_subscription_count() == 0):
        spin(0.1)
    assert all(poses.values()) and pub.get_subscription_count() > 0, 'Physics/bridge did not start'
    spin(1)
    results['initial_acceleration'] = acceleration()
    assert abs(results['initial_acceleration']) < 0.02
    command(fx=3.0)
    results['held_force_acceleration'] = acceleration()
    assert abs(results['held_force_acceleration'] - 2.0) < 0.05
    # A single ROS message must keep acting for the entire subsequent interval.
    results['still_held_acceleration'] = acceleration()
    assert abs(results['still_held_acceleration'] - 2.0) < 0.05
    command(fx=1.5)
    results['replacement_acceleration'] = acceleration()
    assert abs(results['replacement_acceleration'] - 1.0) < 0.05
    command(fx=float('nan'))
    results['after_invalid_acceleration'] = acceleration()
    assert abs(results['after_invalid_acceleration'] - 1.0) < 0.05
    command()
    results['zero_command_acceleration'] = acceleration()
    assert abs(results['zero_command_acceleration']) < 0.02
    results['rotation_from_com_force'] = max(abs(v) for p in poses['test_drone'] for v in p[4:7])
    assert results['rotation_from_com_force'] < 1e-4, 'Force induced an off-centre moment'
    command(fx=-1.5)
    results['negative_force_acceleration'] = acceleration()
    assert abs(results['negative_force_acceleration'] + 1.0) < 0.05
    command(tz=0.002)
    results['yaw_acceleration'] = acceleration(field=8)
    expected = 0.002 / float(model.findtext('link/inertial/inertia/izz'))
    assert abs(results['yaw_acceleration'] - expected) < 0.02
    command()
    results['zero_torque_acceleration'] = acceleration(field=8)
    assert abs(results['zero_torque_acceleration']) < 0.02
    tm = GzWrench()
    tm.force.x = 1.5
    timeout_pub.publish(tm)
    spin(0.4)
    results['timeout_acceleration'] = acceleration('timeout_drone')
    assert abs(results['timeout_acceleration']) < 0.02
    assert poses['timeout_drone'][-1][1] > 0.05, 'Timeout test command was never applied'
    command(fx=1.5)
    spin(0.25)
    reset_world()
    results['reset_acceleration'] = acceleration()
    assert abs(results['reset_acceleration']) < 0.02
    assert abs(poses['test_drone'][-1][1]) < 0.01, 'Reset retained a held force'
    orient_drone(math.pi/2)
    command(fx=1.5)
    results['yaw90_body_x_world_y_acceleration'] = acceleration(field=2)
    results['yaw90_body_x_world_x_acceleration'] = acceleration(field=1)
    assert abs(results['yaw90_body_x_world_y_acceleration'] - 1.0) < 0.05
    assert abs(results['yaw90_body_x_world_x_acceleration']) < 0.02
    # Do not resend the wrench: the same held command must follow the new pose.
    orient_drone(math.pi)
    results['held_turn_world_x_acceleration'] = acceleration(field=1)
    results['held_turn_world_y_acceleration'] = acceleration(field=2)
    assert abs(results['held_turn_world_x_acceleration'] + 1.0) < 0.05
    assert abs(results['held_turn_world_y_acceleration']) < 0.02
    command()
    orient_drone(pitch=math.pi/2)
    command(fz=1.5)
    results['pitch90_body_z_world_x_acceleration'] = acceleration(field=1)
    results['pitch90_body_z_world_z_acceleration'] = acceleration(field=3)
    assert abs(results['pitch90_body_z_world_x_acceleration'] - 1.0) < 0.05
    assert abs(results['pitch90_body_z_world_z_acceleration']) < 0.02
    command()
    reset_world()
    orient_drone(math.pi/2)
    command(tx=0.001)
    results['yaw90_body_x_world_angular_acceleration'] = world_angular_acceleration()
    tensor = model.find('link/inertial/inertia')
    val = lambda key: float(tensor.findtext(key))
    inertia = np.array([[val('ixx'), val('ixy'), val('ixz')],
                        [val('ixy'), val('iyy'), val('iyz')],
                        [val('ixz'), val('iyz'), val('izz')]])
    alpha = np.linalg.solve(inertia, [0.001, 0, 0])
    expected_world_alpha = [-alpha[1], alpha[0], alpha[2]]
    np.testing.assert_allclose(results['yaw90_body_x_world_angular_acceleration'],
                               expected_world_alpha, atol=0.005)
    command()
    (out / 'results.json').write_text(json.dumps(results, indent=2))
    print('PASS: ' + json.dumps(results, indent=2), flush=True)
finally:
    for process in processes:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
    for log in logs:
        log.close()
    node.destroy_node()
    rclpy.shutdown()
