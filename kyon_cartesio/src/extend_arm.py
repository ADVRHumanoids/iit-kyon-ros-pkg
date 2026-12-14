#!/usr/bin/env python3
"""Extend one arm forward, hold, and bring it back to its starting pose."""

import argparse

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from poses import Controller


class ExtendArm(Controller):

    def __init__(self, node: Node, arm: str, distance: float, duration: float,
                 height: float | None = None):
        super().__init__(node)
        self.arm = self.larm if arm == 'left' else self.rarm
        self.other = self.rarm if arm == 'left' else self.larm
        self.distance = distance
        self.duration = duration
        self.height = height

    def run(self):
        self.other.disable()
        self.arm.enable()

        start = self.arm.getPoseReference()[0].copy()
        target = start.copy()
        target.translation[0] += self.distance
        if self.height is not None:
            x, y = target.translation[:2]
            target.translation[2] = self.ground_height(x, y) + self.height
        print(f'target {target.translation}, '
              f'{target.translation[2] - self.ground_height(*target.translation[:2]):.3f} m above ground')

        self.arm.setPoseTarget(target, self.duration)
        self._wait_reach_completed(self.arm)
        self._wait(1.0)

        self.arm.setPoseTarget(start, self.duration)
        self._wait_reach_completed(self.arm)
        self.arm.disable()


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--arm', choices=('left', 'right'), default='right')
    parser.add_argument('--distance', type=float, default=0.3,
                        help='forward displacement along world x [m]')
    parser.add_argument('--duration', type=float, default=5.0,
                        help='time to reach each waypoint [s]')
    parser.add_argument('--height', type=float, default=None,
                        help='hand height above the ground plane [m] '
                             '(default: keep the current height)')
    cli = parser.parse_args(remove_ros_args(args)[1:])

    rclpy.init(args=args)
    node = Node('extend_arm')
    try:
        ExtendArm(node, cli.arm, cli.distance, cli.duration, cli.height).run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
