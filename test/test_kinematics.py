import math
import sys
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener, TransformException

POSES = [
    (
        "transport",
        {"base_slide_joint": 0.0, "lift_joint": 0.0,
         "tray_rotation_joint": 0.0, "shoulder_joint": 0.0,
         "elbow_joint": 0.0},
        (0.640000, 0.0, 0.535000),
    ),
    (
        "at_shelf",
        {"base_slide_joint": 0.5, "lift_joint": 0.6,
         "tray_rotation_joint": math.pi, "shoulder_joint": -0.5,
         "elbow_joint": 0.8},
        (1.0979983009, 0.0, 1.1536566098),
    ),
]

TOLERANCE_METRES = 0.001
TIMEOUT_SECONDS = 8.0
WHEEL_JOINTS = (
    "front_left_wheel_joint", "front_right_wheel_joint",
    "back_left_wheel_joint", "back_right_wheel_joint",
)


def timestamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class KinematicsTester(Node):
    def __init__(self):
        super().__init__("libribot_kinematics_tester")
        self.publisher = self.create_publisher(JointState, "/joint_states", 10)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def check_pose(self, label, positions, expected):
        names = list(positions) + list(WHEEL_JOINTS)
        values = list(positions.values()) + [0.0] * len(WHEEL_JOINTS)
        start = time.monotonic()
        last_error = "no TF received"
        pose_start_stamp_ns = None

        while time.monotonic() - start < TIMEOUT_SECONDS:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = names
            msg.position = values
            if pose_start_stamp_ns is None:
                pose_start_stamp_ns = timestamp_ns(msg.header.stamp)
            self.publisher.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.1)

            try:
                tf: TransformStamped = self.buffer.lookup_transform(
                    "world", "book_endpoint", rclpy.time.Time()
                )
            except TransformException as exc:
                last_error = str(exc)
                continue

            if timestamp_ns(tf.header.stamp) < pose_start_stamp_ns:
                last_error = "waiting for fresh TF after sending the pose"
                continue

            actual = (tf.transform.translation.x,
                      tf.transform.translation.y,
                      tf.transform.translation.z)
            errors = [abs(a - e) for a, e in zip(actual, expected)]
            print(f"{label}: actual={tuple(round(v, 6) for v in actual)}, "
                  f"expected={expected}, max_error={max(errors):.6f} m")
            if max(errors) > TOLERANCE_METRES:
                raise AssertionError(
                    f"{label}: max error {max(errors):.6f} m exceeds "
                    f"{TOLERANCE_METRES} m"
                )
            return

        raise TimeoutError(
            f"{label}: no fresh transform world -> book_endpoint "
            f"within {TIMEOUT_SECONDS} s ({last_error}). "
            "Check that robot_state_publisher is running and the GUI is stopped."
        )


def main():
    rclpy.init()
    node = KinematicsTester()
    try:
        for label, positions, expected in POSES:
            node.check_pose(label, positions, expected)
        print("PASS: both LibriBot poses match the expected endpoint positions")
        return 0
    except (AssertionError, TimeoutError) as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())