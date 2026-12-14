#!/usr/bin/env python3
"""Animate a UR5e or a Panda in RViz. No commands are sent to a controller."""
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray


class UR5e:
    base, tip = 'base_link', 'tool0'
    names = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
             'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
    side = 0.07  # Cube side in metres.
    offset = side / 2  # The suction point touches the top of the cube.

    @staticmethod
    def pose(pan, raised, gripping=False):
        # The UR5e has no moving fingers. The last three joints orient the tool.
        shoulder = -83 if raised else -60
        return np.deg2rad([pan, shoulder, 110, -90 - shoulder - 110, -90, 0])


class Panda:
    base, tip = 'panda_link0', 'panda_hand'
    names = [f'panda_joint{i}' for i in range(1, 8)] + ['panda_finger_joint1']
    side = 0.044
    offset = 0.103  # Distance from panda_hand to the middle of the finger pads.

    @classmethod
    def pose(cls, pan, raised, gripping=False):
        shoulder, elbow = (-6, -130) if raised else (17, -137)
        # Joint 6 keeps the hand pointed down. Joint 7 compensates for base
        # rotation and the hand's 45-degree mounting angle, keeping the jaws
        # parallel to the cube faces even while the base turns.
        arm = np.deg2rad([pan, shoulder, 0, elbow, 0, shoulder - elbow, 45 + pan])
        # The URDF mirrors finger 1 onto finger 2. One slider moves both jaws.
        # Unlike the seven angles, this prismatic joint uses metres.
        finger = cls.side / 2 if gripping else 0.040
        return np.append(arm, finger)


PANS = (-40, 40)  # Station directions in degrees.


def trajectory(seconds, robot):
    # Alternate directions so the cube never needs to jump back to the start.
    source = int(seconds // 12) % 2
    target = 1 - source
    a, b = PANS[source], PANS[target]
    # Each row gives the end time, final pose, cube location and phase.
    # None means the cube moves with the hand. Keep it on the platform
    # throughout closing and opening so it only lifts after the fingers close.
    segments = [
        (2, robot.pose(a, False), source, 'Approach'),
        (3, robot.pose(a, False, gripping=True), source, 'Pick'),
        (5, robot.pose(a, True, gripping=True), None, 'Lift'),
        (8, robot.pose(b, True, gripping=True), None, 'Transfer'),
        (10, robot.pose(b, False, gripping=True), None, 'Lower'),
        (11, robot.pose(b, False), target, 'Release'),
        (12, robot.pose(b, True), target, 'Retreat'),
    ]
    t, start, q0 = seconds % 12, 0, robot.pose(a, True)
    for end, q1, station, phase in segments:
        if t < end:
            u = (t - start) / (end - start)
            # Smoothstep gives zero velocity at each waypoint.
            return q0 + (q1 - q0) * u**2 * (3 - 2*u), station, phase
        start, q0 = end, q1


def read_chain(xml, robot):
    # Walk from the hand to the base. Finger joints branch off the hand,
    # so their sliding motion does not change the centre of the grasp.
    joints = {j.find('child').get('link'): j for j in ET.fromstring(xml).findall('joint')}
    chain, link = [], robot.tip
    while link != robot.base:
        joint = joints[link]
        origin = joint.find('origin')
        transform = np.eye(4)
        if origin is not None:
            transform[:3, 3] = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
            rpy = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')
            transform[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
        index, axis = None, None
        if joint.get('type') == 'revolute':
            index = robot.names.index(joint.get('name'))
            axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
        elif joint.get('type') != 'fixed':
            raise ValueError(f"Unsupported joint in arm chain: {joint.get('name')}")
        chain.append((transform, index, axis))
        link = joint.find('parent').get('link')
    return chain[::-1]


def tool_frame(chain, q):
    # Forward kinematics mirrors robot_state_publisher for the arm joints.
    frame = np.eye(4)
    for origin, index, axis in chain:
        frame = frame @ origin
        if index is not None:
            frame[:3, :3] = frame[:3, :3] @ Rotation.from_rotvec(axis * q[index]).as_matrix()
    return frame


def cube_center(robot, chain, q):
    # Both paths keep the tool pointing down, with the cube directly below it.
    return tool_frame(chain, q)[:3, 3] - [0, 0, robot.offset]


def box(base, index, xyz, size, color):
    m = Marker()
    m.header.frame_id = base
    m.ns, m.id, m.type = 'workcell', index, Marker.CUBE
    m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, xyz)
    m.pose.orientation.w = 1.0
    m.scale.x, m.scale.y, m.scale.z = size
    m.color.r, m.color.g, m.color.b, m.color.a = (*color, 1.0)
    return m


class PickPlace(Node):
    def __init__(self):
        super().__init__('pick_place')
        model = self.declare_parameter('model', 'ur5e').value
        self.robot = {'ur5e': UR5e, 'panda': Panda}[model]
        self.chain = read_chain(self.declare_parameter('robot_description', '').value, self.robot)
        self.states = self.create_publisher(JointState, 'joint_states', 10)
        self.scene = self.create_publisher(MarkerArray, 'scene', 10)
        self.stations = [cube_center(self.robot, self.chain, self.robot.pose(p, False))
                         for p in PANS]
        self.platforms = []
        colors = [(0.05, 0.55, 0.65), (0.3, 0.7, 0.35)]
        for i, point in enumerate(self.stations):
            height = float(point[2] - self.robot.side / 2)
            self.platforms.append(box(self.robot.base, i, [*point[:2], height/2],
                                      (0.19, 0.19, height), colors[i]))
        self.start = self.get_clock().now()
        self.phase = ''
        self.create_timer(1/30, self.tick)

    def tick(self):
        now = self.get_clock().now()
        q, station, phase = trajectory((now - self.start).nanoseconds / 1e9, self.robot)
        if phase != self.phase:
            self.get_logger().info(phase)
            self.phase = phase
        msg = JointState()
        msg.header.stamp = now.to_msg()
        msg.name, msg.position = self.robot.names, q.tolist()
        self.states.publish(msg)

        # A visual grasp switches the cube between the hand and a fixed platform.
        center = (cube_center(self.robot, self.chain, q) if station is None
                  else self.stations[station])
        cube = box(self.robot.base, 2, center, (self.robot.side,)*3, (1.0, 0.42, 0.04))
        self.scene.publish(MarkerArray(markers=self.platforms + [cube]))


if __name__ == '__main__':
    rclpy.init()
    node = PickPlace()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
