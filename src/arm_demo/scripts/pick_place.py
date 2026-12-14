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


def station_angles(count):
    # Leave room between platforms and keep Panda joint 7 below 166 degrees.
    return np.linspace(PANS[0], max(PANS[1], PANS[0] + 26 * count), count + 1)


def trip(seconds, count):
    step = int(seconds // 12) % (2 * count)
    if step < count:
        return step, step + 1
    source = 2 * count - step
    return source, source - 1


def trajectory(seconds, robot, pans=PANS):
    # Alternate directions so the cube never needs to jump back to the start.
    source, target = trip(seconds, len(pans) - 1)
    a, b = pans[source], pans[target]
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
        self.set_targets(1)
        self.manual = self.declare_parameter('mode', 'auto').value == 'manual'
        self.controls = self.declare_parameter('controls', False).value
        self.home = Panda.pose(0, True) if self.robot is Panda else np.zeros(6)
        self.q = self.home.copy() if self.manual else trajectory(0, self.robot)[0]
        self.paused = False
        self.elapsed = 0.0
        self.previous = self.get_clock().now()
        self.phase = ''
        self.panel = None
        self.create_timer(1/30, self.tick)

    def set_targets(self, count):
        self.pans = station_angles(count)
        self.stations = [cube_center(self.robot, self.chain, self.robot.pose(p, False))
                         for p in self.pans]
        self.platforms = []
        width = 0.15 if count >= 3 else 0.19
        for i, point in enumerate(self.stations):
            height = float(point[2] - self.robot.side / 2)
            platform = box(self.robot.base, i, [*point[:2], height/2],
                           (width, width, height), (0.05, 0.55, 0.65))
            self.platforms.append(platform)
            label = box(self.robot.base, 10 + i, [*point[:2], height + 0.14],
                        (0.0, 0.0, 0.05), (1.0, 1.0, 1.0))
            label.type = Marker.TEXT_VIEW_FACING
            label.text = str(i) if i else 'Start'
            self.platforms.append(label)

    def restart(self):
        self.origin = self.q.copy()
        self.elapsed = -2.0
        self.previous = self.get_clock().now()
        self.tick()

    def toggle_stop(self):
        self.paused = not self.paused
        self.previous = self.get_clock().now()
        self.tick()

    def switch_mode(self):
        self.manual = not self.manual
        if not self.manual:
            # Ease from the last slider pose to the start of a new trip.
            self.restart()
            return
        self.previous = self.get_clock().now()
        self.tick()

    def tick(self):
        now = self.get_clock().now()
        if not self.paused and not self.manual:
            self.elapsed += (now - self.previous).nanoseconds / 1e9
        self.previous = now
        if self.manual:
            phase = 'Manual control'
        elif self.elapsed < 0:
            u = 1 + self.elapsed / 2
            self.q = self.origin + (trajectory(0, self.robot)[0] - self.origin) * u*u*(3-2*u)
            phase = 'Moving to start'
        else:
            self.q, station, phase = trajectory(self.elapsed, self.robot, self.pans)
        if self.paused:
            phase = 'Stopped · ' + phase
        if phase != self.phase:
            self.get_logger().info(phase)
            self.phase = phase
        if self.panel:
            self.panel.refresh()
        q = self.q
        msg = JointState()
        msg.header.stamp = now.to_msg()
        msg.name, msg.position = self.robot.names, q.tolist()
        self.states.publish(msg)
        if self.manual or self.elapsed < 0:
            self.scene.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))
            return

        # A visual grasp switches the cube between the hand and a fixed platform.
        center = (cube_center(self.robot, self.chain, q) if station is None
                  else self.stations[station])
        _, target = trip(self.elapsed, len(self.pans) - 1)
        for platform in self.platforms[::2]:
            color = (0.3, 0.7, 0.35) if platform.id == target else (0.05, 0.55, 0.65)
            platform.color.r, platform.color.g, platform.color.b = color
        cube = box(self.robot.base, 20, center, (self.robot.side,)*3, (1.0, 0.42, 0.04))
        self.scene.publish(MarkerArray(markers=self.platforms + [cube]))


def run_controls(node):
    from PyQt5 import QtCore, QtWidgets as widgets

    import signal

    app = widgets.QApplication([])
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    xml = node.get_parameter('robot_description').value
    limits = {j.get('name'): j.find('limit') for j in ET.fromstring(xml).findall('joint')}

    class Panel(widgets.QWidget):
        def __init__(self):
            super().__init__()
            self.setWindowTitle(f'{node.robot.__name__} · Arm controls')
            self.setMinimumWidth(440)
            layout = widgets.QVBoxLayout(self)
            layout.setContentsMargins(18, 18, 18, 18)
            layout.setSpacing(12)
            self.mode = widgets.QLabel()
            self.task = widgets.QLabel()
            self.task.setStyleSheet('font-size: 21px; font-weight: bold')
            layout.addWidget(self.mode)
            layout.addWidget(self.task)
            row = widgets.QHBoxLayout()
            layout.addLayout(row)
            self.stop = widgets.QPushButton()
            self.switch = widgets.QPushButton()
            for button, callback in [(self.stop, node.toggle_stop), (self.switch, node.switch_mode)]:
                button.setMinimumHeight(38)
                button.clicked.connect(callback)
                row.addWidget(button)

            targets = widgets.QHBoxLayout()
            layout.addLayout(targets)
            targets.addWidget(widgets.QLabel('Pick and place targets'))
            self.count = widgets.QComboBox()
            self.count.addItems([str(i) for i in range(1, 7)])
            self.count.currentIndexChanged.connect(self.select_targets)
            targets.addWidget(self.count)
            self.progress = widgets.QLabel()
            targets.addWidget(self.progress, 1, QtCore.Qt.AlignRight)
            self.count.setToolTip('Changing the count restarts the automatic route.')

            self.joints = widgets.QGroupBox('Joint positions')
            grid = widgets.QGridLayout(self.joints)
            layout.addWidget(self.joints)
            self.rows = []
            for i, name in enumerate(node.robot.names):
                limit = limits[name]
                slider = widgets.QSlider(QtCore.Qt.Horizontal)
                slider.setRange(int(float(limit.get('lower')) * 10000),
                                int(float(limit.get('upper')) * 10000))
                slider.valueChanged.connect(lambda value, index=i: self.move(index, value))
                readout = widgets.QLabel()
                readout.setMinimumWidth(85)
                grid.addWidget(widgets.QLabel(name), i, 0)
                grid.addWidget(slider, i, 1)
                grid.addWidget(readout, i, 2)
                self.rows.append((slider, readout))
            center = widgets.QPushButton('Center')
            center.clicked.connect(self.center)
            grid.addWidget(center, len(self.rows), 0, 1, 3)

        def select_targets(self, index):
            if index + 1 != len(node.pans) - 1:
                node.set_targets(index + 1)
                if not node.manual:
                    node.restart()

        def center(self):
            node.q = node.home.copy()
            self.refresh()

        def move(self, index, value):
            if node.manual and not node.paused:
                node.q[index] = value / 10000
                self.refresh()

        def refresh(self):
            mode = 'Manual' if node.manual else 'Automatic'
            self.mode.setText(f'{mode}   /   Current task')
            self.task.setText(node.phase)
            self.count.setEnabled(not node.paused)
            count = len(node.pans) - 1
            if node.manual or node.elapsed < 0:
                self.progress.setText('')
            else:
                source, target = trip(node.elapsed, count)
                if target > source:
                    self.progress.setText(f'Target {target} of {count}')
                else:
                    self.progress.setText(f'Return to {target or "Start"}')
            self.stop.setText('Resume' if node.paused else 'Stop')
            color = '#166854' if node.paused else '#b52635'
            self.stop.setStyleSheet(f'background: {color}; color: white; font-weight: bold')
            self.switch.setText('Switch to automatic' if node.manual else 'Switch to manual')
            self.switch.setEnabled(not node.paused)
            self.joints.setEnabled(node.manual and not node.paused)
            for i, (slider, readout) in enumerate(self.rows):
                slider.blockSignals(True)
                slider.setValue(round(node.q[i] * 10000))
                slider.blockSignals(False)
                unit = 'm' if node.robot.names[i] == 'panda_finger_joint1' else 'rad'
                readout.setText(f'{node.q[i]:.4f} {unit}')

    node.panel = Panel()
    node.tick()
    node.panel.show()
    timer = QtCore.QTimer()
    timer.timeout.connect(lambda: rclpy.spin_once(node, timeout_sec=0) if rclpy.ok() else app.quit())
    timer.start(8)
    app.exec_()


if __name__ == '__main__':
    rclpy.init()
    node = PickPlace()
    try:
        if node.controls:
            run_controls(node)
        else:
            rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
