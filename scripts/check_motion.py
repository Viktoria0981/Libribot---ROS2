#!/usr/bin/env python3
import argparse
from collections import deque
import math
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Twist
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectoryPoint


JOINT = "shoulder_joint"
INITIAL_SHOULDER = -1.0
HOLD_SECONDS = 2.0
MAX_SAMPLE_GAP = 0.30
LIMITS = {
    "base": (0.50, 1.00, 0.03, 10.0, "m"),
    "arm": (0.25, 0.50, 0.02, 6.0, "rad"),
}


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


class MotionCheck(Node):
    def __init__(self, motion):
        super().__init__("check_motion")
        self.motion = motion
        self.sim_time = None
        self.samples = deque()
        self.last_stamp = -1.0
        self.velocity = None
        self.arm = None
        self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        if motion == "base":
            self.velocity = self.create_publisher(Twist, "/cmd_vel", 10)
            self.create_subscription(
                TFMessage, "/model/libribot/pose", self.on_pose, qos_profile_sensor_data
            )
        else:
            self.arm = ActionClient(
                self, FollowJointTrajectory, "/libribot_controller/follow_joint_trajectory"
            )
            self.create_subscription(
                JointState, "/joint_states", self.on_joint, qos_profile_sensor_data
            )

    def on_clock(self, message):
        self.sim_time = seconds(message.clock)

    def add_sample(self, stamp, value, yaw=0.0):
        if stamp > self.last_stamp and math.isfinite(value) and math.isfinite(yaw):
            self.last_stamp = stamp
            self.samples.append((stamp, value, yaw))

    def on_pose(self, message):
        for pose in message.transforms:
            if pose.child_frame_id == "libribot":
                q = pose.transform.rotation
                yaw = math.atan2(
                    2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
                )
                stamp = seconds(pose.header.stamp)
                self.add_sample(stamp, pose.transform.translation.x, yaw)
                return

    def on_joint(self, message):
        for name, position in zip(message.name, message.position):
            if name == JOINT:
                self.add_sample(seconds(message.header.stamp), position)
                return

    def spin_until(self, ready, timeout, error):
        wall_deadline = time.monotonic() + timeout
        while rclpy.ok() and not ready():
            if time.monotonic() >= wall_deadline:
                raise RuntimeError(error)
            rclpy.spin_once(self, timeout_sec=0.05)

    def send_arm_goal(self, target):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [JOINT]
        point = JointTrajectoryPoint()
        point.positions = [target]
        point.time_from_start.sec = 3
        goal.trajectory.points = [point]
        future = self.arm.send_goal_async(goal)
        self.spin_until(future.done, 5, "Нет ответа контроллера руки")
        handle = future.result()
        if not handle.accepted:
            raise RuntimeError("Контроллер отклонил цель")
        return handle

    def drive(self, error, yaw):
        command = Twist()
        command.linear.x = max(-0.30, min(0.30, 1.5 * error))
        command.angular.z = max(-0.50, min(0.50, -2.0 * yaw))
        self.velocity.publish(command)

    def check(self, target):
        _, _, tolerance, limit, unit = LIMITS[self.motion]
        if self.arm is not None and not self.arm.wait_for_server(timeout_sec=15):
            raise RuntimeError("Контроллер руки недоступен")

        def ready():
            connected = self.velocity is None or self.velocity.get_subscription_count() > 0
            return connected and self.sim_time is not None and self.sim_time >= 1.0 and (
                self.samples and abs(self.samples[-1][0] - self.sim_time) <= MAX_SAMPLE_GAP
            )

        self.spin_until(ready, 30, "Нет свежих измерений, часов Gazebo или связи с приводом")
        stamp, initial, yaw = self.samples[-1]
        initial_target = 0.0 if self.motion == "base" else INITIAL_SHOULDER
        if abs(initial - initial_target) > 0.02 or abs(yaw) > 0.05:
            raise RuntimeError("Перед проверкой перезапустите сцену")
        expected = initial + target if self.motion == "base" else INITIAL_SHOULDER + target
        started = self.sim_time
        self.samples.clear()
        handle = self.send_arm_goal(expected) if self.arm is not None else None
        result = handle.get_result_async() if handle is not None else None
        hold_start = None
        minimum = maximum = None
        last_stamp = started
        last_sample_at = time.monotonic()
        reached = False
        try:
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)
                if result is not None and result.done() and result.result().result.error_code != 0:
                    raise RuntimeError("Контроллер руки сообщил об ошибке")
                while self.samples:
                    stamp, value, yaw = self.samples.popleft()
                    if stamp <= started:
                        continue
                    if stamp - last_stamp > MAX_SAMPLE_GAP:
                        raise RuntimeError("Пропуск измерений симуляции")
                    last_stamp = stamp
                    last_sample_at = time.monotonic()
                    elapsed = stamp - started
                    error = expected - value
                    if hold_start is None:
                        if elapsed > limit:
                            raise RuntimeError("Цель не достигнута вовремя")
                        threshold = tolerance / 2 if self.velocity is not None else tolerance
                        if abs(error) <= threshold:
                            hold_start = stamp
                            minimum = maximum = value
                        elif self.velocity is not None:
                            self.drive(error, yaw)
                            continue
                    if hold_start is not None:
                        if self.velocity is not None:
                            self.velocity.publish(Twist())
                        if abs(error) > tolerance:
                            raise RuntimeError(f"Выход из допуска при удержании: {value:.5f} {unit}")
                        minimum = min(minimum, value)
                        maximum = max(maximum, value)
                        if stamp - hold_start >= HOLD_SECONDS - 1e-9:
                            print(
                                f"PASS target={target:.3f} {unit} initial={initial:.5f} {unit} "
                                f"expected={expected:.5f} {unit} "
                                f"measured=[{minimum:.5f}, {maximum:.5f}] {unit} "
                                f"tolerance={tolerance:.3f} {unit} "
                                f"reached={hold_start - started:.3f} s held={stamp - hold_start:.3f} s"
                            )
                            reached = True
                            return
                if time.monotonic() - last_sample_at > 3:
                    raise RuntimeError("Измерения симуляции перестали обновляться")
            raise RuntimeError("Проверка прервана")
        finally:
            if rclpy.ok():
                if self.velocity is not None:
                    self.velocity.publish(Twist())
                if not reached and handle is not None:
                    handle.cancel_goal_async()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("motion", choices=LIMITS)
    parser.add_argument("--target", type=float, required=True, help="Смещение от стартовой позы")
    args = parser.parse_args()
    low, high, _, _, unit = LIMITS[args.motion]
    if not low <= args.target <= high:
        parser.error(f"цель должна быть в диапазоне [{low}, {high}] {unit}")

    rclpy.init()
    node = MotionCheck(args.motion)
    try:
        node.check(args.target)
        return 0
    except (RuntimeError, KeyboardInterrupt) as error:
        node.get_logger().error(f"FAIL: {error or 'Проверка прервана'}")
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
