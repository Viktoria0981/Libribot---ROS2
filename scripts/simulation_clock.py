#!/usr/bin/env python3
"""Publish simulation time from Gazebo's time-stamped model poses."""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage


class SimulationClock(Node):
    def __init__(self):
        super().__init__("libribot_simulation_clock")
        self.clock_publisher = self.create_publisher(Clock, "/clock", qos_profile_sensor_data)
        self.create_subscription(
            TFMessage, "/model/libribot/pose", self.on_pose, qos_profile_sensor_data
        )

    def on_pose(self, message):
        for transform in message.transforms:
            if transform.child_frame_id == "libribot":
                self.clock_publisher.publish(Clock(clock=transform.header.stamp))
                break


def main():
    rclpy.init()
    node = SimulationClock()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
