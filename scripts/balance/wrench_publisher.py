#!/usr/bin/env python3

import numpy as np
import rclpy
from gazebo_msgs.srv import ApplyBodyWrench
from geometry_msgs.msg import Wrench, Point, Vector3
from builtin_interfaces.msg import Duration


class WrenchPublisher:
    def __init__(self, node):
        self.node = node
        self.waist_link = 'exoskeleton::waist_link'
        self.client = self.node.create_client(ApplyBodyWrench, '/gazebo/apply_body_wrench')
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.node.get_logger().warn('Waiting for /gazebo/apply_body_wrench service...')

    def send(self, force: np.ndarray, torque: np.ndarray) -> None:
        req = ApplyBodyWrench.Request()
        req.body_name = self.waist_link
        req.reference_frame = 'world'
        req.reference_point = Point(x=0.0, y=0.0, z=1.0)
        req.wrench = Wrench(
            force=Vector3(x=float(force[0]), y=float(force[1]), z=float(force[2])),
            torque=Vector3(x=float(torque[0]), y=float(torque[1]), z=float(torque[2]))
        )
        req.start_time = self.node.get_clock().now().to_msg()
        req.duration = Duration(sec=0, nanosec=50000000)

        future = self.client.call_async(req)
        rclpy.spin_until_future_complete(self.node, future)
        if future.result() is None:
            self.node.get_logger().warn(f"Wrench service failed: {future.exception()}")
