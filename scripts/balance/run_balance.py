#!/usr/bin/env python3

import logging
import os
import sys
import time

import rclpy
from std_msgs.msg import Float64
from std_srvs.srv import Empty

sys.path.append(os.path.join(os.path.dirname(__file__), "..", ".."))
from scripts.links import Links
from scripts.balance.dynamic_balancer import DynamicBalancer


class RunBalance:
    def __init__(self):
        logging.basicConfig(level=logging.INFO)
        self.node = rclpy.create_node('dynamic_balancer_node')

        self.pub_left_hip = self.node.create_publisher(Float64, '/exoskeleton/LU_position_controller/command', 10)
        self.pub_right_hip = self.node.create_publisher(Float64, '/exoskeleton/RU_position_controller/command', 10)
        self.pub_left_knee = self.node.create_publisher(Float64, '/exoskeleton/LD_position_controller/command', 10)
        self.pub_right_knee = self.node.create_publisher(Float64, '/exoskeleton/RD_position_controller/command', 10)
        self.pub_left_ankle = self.node.create_publisher(Float64, '/exoskeleton/LF_position_controller/command', 10)
        self.pub_right_ankle = self.node.create_publisher(Float64, '/exoskeleton/RF_position_controller/command', 10)

        self.links = Links().parse_links()
        self.links.pop('camera', None)

    def zero_all_joints(self) -> None:
        msg = Float64(data=0.0)
        self.pub_left_hip.publish(msg)
        self.pub_right_hip.publish(msg)
        self.pub_left_knee.publish(msg)
        self.pub_right_knee.publish(msg)
        self.pub_left_ankle.publish(msg)
        self.pub_right_ankle.publish(msg)

    def reset_simulation(self) -> None:
        client = self.node.create_client(Empty, '/gazebo/reset_simulation')
        while not client.wait_for_service(timeout_sec=1.0):
            self.node.get_logger().warn('Waiting for /gazebo/reset_simulation service...')
        req = Empty.Request()
        future = client.call_async(req)
        rclpy.spin_until_future_complete(self.node, future)
        if future.result() is not None:
            self.node.get_logger().info("Gazebo simulation reset.")
        else:
            self.node.get_logger().error(f"Failed to reset simulation: {future.exception()}")

    def run(self):
        self.zero_all_joints()
        time.sleep(5)
        self.reset_simulation()
        while rclpy.ok():
            try:
                controller = DynamicBalancer(self.node, links=self.links)
                controller.run()
            except Exception as e:
                self.node.get_logger().error(f"Unexpected error: {e}")
            finally:
                self.zero_all_joints()


if __name__ == "__main__":
    rclpy.init()
    app = RunBalance()
    app.run()
    rclpy.shutdown()
