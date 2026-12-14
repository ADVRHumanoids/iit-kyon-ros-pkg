#!/usr/bin/env python3

import time
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from rclpy.wait_for_message import wait_for_message
from std_msgs.msg import String

from cartesian_interface import pyci
from xbot2_interface.pyaffine3 import Affine3
from xbot2_interface import pyxbot2_interface as xb

np.set_printoptions(precision=3, suppress=True)

class Controller:

    def __init__(self, node: Node):
        self.node = node
        self.dt = 0.01
        self.time = 0.0

        qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        descriptions = []
        for topic in ('robot_description', 'robot_description_semantic'):
            ok, msg = wait_for_message(
                String, node, f'/xbotcore/{topic}',
                qos_profile=qos, time_to_wait=5.0,
            )
            if not ok or msg is None:
                raise RuntimeError(f'Failed to receive /xbotcore/{topic}')
            descriptions.append(msg.data)

        urdf, srdf = descriptions
        self.robot = xb.RobotInterface2(urdf, srdf)
        deadline = time.monotonic() + 5.0
        while not self.robot.sense():
            if not rclpy.ok() or time.monotonic() >= deadline:
                raise RuntimeError('Failed to receive the robot state')
            time.sleep(self.dt)

        self.model = xb.ModelInterface2(urdf, srdf, 'pin')
        self.model.q = self.robot.getPositionReferenceFeedback()
        self.model.update()

        stack_path = (
            Path(get_package_share_directory('kyon_cartesio'))
            / 'config' / 'kyon_stack_stick_legs.yaml'
        )
        self.ci = pyci.CartesianInterface.MakeInstance(
            solver='OpenSot', problem=stack_path.read_text(),
            model=self.model, dt=self.dt,
        )
        self.rsc = pyci.RosServerClass(self.ci)

        self.larm = self.ci.getTask('dagana_1_base')
        self.rarm = self.ci.getTask('dagana_2_base')
        self.base = self.ci.getTask('pelvis')
        # Track position only: no orientation tracking by default.
        for arm in (self.larm, self.rarm):
            arm.setWeight(np.diag([1.0, 1.0, 1.0, 0.0, 0.0, 0.0]))

        # larm and rarm: position only

        # Command the legs and arms; leave the grippers and wheels uncontrolled.
        joints = [
            f'{joint}_{i+1}'
            for i in range(4)
            for joint in ('hip_roll', 'hip_pitch', 'knee_pitch')
        ] + [
            f'{joint}_{i+1}'
            for i in range(2)
            for joint in ('shoulder_yaw', 'shoulder_pitch', 'elbow_pitch',
                          'wrist_pitch', 'wrist_yaw')
        ]
        self.robot.setControlMode(xb.ControlMode.None_().type())
        self.robot.setControlMode({
            joint: xb.ControlMode.Position().type() for joint in joints
        })

    def ground_height(self, x, y):
        """Height of the ground plane at (x, y), fit through the contact frames."""
        points = np.array([
            self.model.getPose(f'contact_{i+1}').translation for i in range(4)
        ])
        # Least-squares plane z = a*x + b*y + c.
        A = np.c_[points[:, :2], np.ones(len(points))]
        a, b, c = np.linalg.lstsq(A, points[:, 2], rcond=None)[0]
        return a * x + b * y + c

    def run(self):

        base_pos = self.base.getPoseReference()[0].translation
        
        # # ROLL
        # th = 0.65
        # pose = Affine3(pos=base_pos, rot=[np.sin(th/2), 0.0, 0.0, np.cos(th/2)])
        # self.base.setPoseTarget(pose, t_wp)
        # self._wait_reach_completed(self.base)
        
        # th = -0.5
        # pose = Affine3(pos=base_pos, rot=[np.sin(th/2), 0.0, 0.0, np.cos(th/2)])
        # self.base.setPoseTarget(pose, 2*t_wp)
        # self._wait_reach_completed(self.base)
        
        # th = -0.0
        # pose = Affine3(pos=base_pos, rot=[np.sin(th/2), 0.0, 0.0, np.cos(th/2)])
        # self.base.setPoseTarget(pose, t_wp)
        # self._wait_reach_completed(self.base)
        
        # # PITCH
        # th = 1.0
        # pose = Affine3(pos=base_pos, rot=[0.0, np.sin(th/2), 0.0, np.cos(th/2)])
        # self.base.setPoseTarget(pose, t_wp)
        # self._wait_reach_completed(self.base)
        # self._wait(1.0)
        
        # th = -1.
        # pose = Affine3(pos=base_pos, rot=[0.0, np.sin(th/2), 0.0, np.cos(th/2)])
        # self.base.setPoseTarget(pose, 2*t_wp)
        # self._wait_reach_completed(self.base)
        # self._wait(1.0)
        
        # th = -0.0
        # pose = Affine3(pos=base_pos, rot=[0.0, np.sin(th/2), 0.0, np.cos(th/2)])
        # self.base.setPoseTarget(pose, t_wp)
        # self._wait_reach_completed(self.base)
        # self._wait(1.0)

        # MANIPULATION
        self.larm.enable()
        self.rarm.enable()

        t_wp = 5.0

        x, y, h = 0.77775, -0.0, 0.15  # h: height above the ground plane
        pose = Affine3(pos=[x, y, self.ground_height(x, y) + h], rot=[0.0, 0.7, 0.0, 0.7])
        self.larm.disable()
        start = self.rarm.getPoseReference()[0].copy()
        self.rarm.setPoseTarget(pose, t_wp)
        self._wait_reach_completed(self.rarm)
        self._wait(1.0)
        self.rarm.setPoseTarget(start, t_wp)
        self._wait_reach_completed(self.rarm)
        self.rarm.disable()

        
        x, y, h = 0.4, -0.0, 1.70  # h: height above the ground plane
        pose = Affine3(pos=[x, y, self.ground_height(x, y) + h], rot=[0.7, 0.0, 0.7, 0.0])
        self.larm.enable()
        start = self.larm.getPoseReference()[0].copy()
        self.larm.setPoseTarget(pose, t_wp)
        self._wait_reach_completed(self.larm)
        self._wait(1.0)
        self.larm.setPoseTarget(start, t_wp)
        self._wait_reach_completed(self.larm)
        self.larm.disable()
        
        # YAW
        t_wp = 1.0
        self.larm.disable()
        self.rarm.disable()
        
        th = 1.
        pose = Affine3(pos=base_pos, rot=[0.0, 0.0, np.sin(th/2), np.cos(th/2)])
        self.base.setPoseTarget(pose, t_wp)
        self._wait_reach_completed(self.base)
        self._wait(0.333)
        
        th = -1.
        pose = Affine3(pos=base_pos, rot=[0.0, 0.0, np.sin(th/2), np.cos(th/2)])
        self.base.setPoseTarget(pose, 2*t_wp)
        self._wait_reach_completed(self.base)
        self._wait(0.333)
        
        th = -0.0
        pose = Affine3(pos=base_pos, rot=[0.0, 0.0, np.sin(th/2), np.cos(th/2)])
        self.base.setPoseTarget(pose, t_wp)
        self._wait_reach_completed(self.base)
        self._wait(0.333)



    def _spin(self):
        if not rclpy.ok():
            raise RuntimeError('ROS shut down before the motion completed')
        self.solve_move()
        rclpy.spin_once(self.node, timeout_sec=0.0)
        time.sleep(self.dt)

    def _wait_reach_completed(self, task):
        print(f'waiting task {task.getName()}')
        while task.getTaskState() == pyci.State.Reaching:
            self._spin()
        print(f'task {task.getName()} done')

    def _wait(self, t):
        start = self.time
        while self.time - start < t:
            self._spin()

    def solve_move(self):
        if not self.ci.update(self.time, self.dt):
            raise RuntimeError(f'CartesIO solver failed at t={self.time:.2f}s')
        self.time += self.dt

        self.model.q = self.model.sum(self.model.q, self.model.v * self.dt)
        self.model.update()
        self.rsc.run()

        self.robot.setPositionReference(self.model.q)
        self.robot.move()


def main(args=None):
    rclpy.init(args=args)
    node = Node('poses')
    try:
        Controller(node).run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
