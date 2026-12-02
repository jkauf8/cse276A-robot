"""ROS node for HW5. The HW2 localization node drives a coverage sweep, with behavior layers on top."""
import math
import time

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions

from hw2_localization.controller import Controller
from robot_control import velocity_control as vc
from robot_control.hw5_controller import CoverageController
from robot_control.localization_control import LocalizationNode


class CoverageNode(LocalizationNode):
    def __init__(self):
        super().__init__()
        self.declare_parameter('min_turn_cmd', 0.38)
        self.declare_parameter('virtual_wall', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('start_sigma', [0.01, 0.01, 0.01])  # m, m, rad

        def param(name):
            return self.get_parameter(name).value

        def make_controller(waypoints):
            return Controller(waypoints, vc.wheel_cmds, vc.CRUISE_SPEED, vc.TURN_RATE, vc.PAUSE, vc.TURN_SIGN,
                              min_cmd=param('min_cmd'), deadband=param('deadband'),
                              turn_tol=math.radians(param('turn_tol_deg')), reaim_tol=math.radians(param('reaim_tol_deg')),
                              pos_tol=param('pos_tol'), final_checks=param('final_checks'),
                              min_turn_cmd=param('min_turn_cmd'))

        self.ekf.P = np.diag(np.square(param('start_sigma')))  # HW2's 1 cm start trusts a hand placement too much to correct it
        tags = [(t[0], t[1], t[3]) for t in self.ekf.tag_map.values()]
        self.ctrl = CoverageController(make_controller(self.ctrl.waypoints), make_controller, tags,
                                       tuple(param('virtual_wall')), feed=self.feed)

    def feed(self):
        cov = self.ekf.P
        return (cov[0][0] + cov[1][1]) ** 0.5, time.monotonic() - self.last_seen

    def close(self):
        if self.ctrl.stop_reason:
            self.get_logger().warning(f'stopped by the stop layer: {self.ctrl.stop_reason}')
        self.get_logger().info(f'ticks per layer: {dict(self.ctrl.counts)}')
        super().close()


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = CoverageNode()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
