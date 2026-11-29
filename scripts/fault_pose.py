import runpy
import sys

from rclpy.node import Node

task_file = sys.argv.pop(1)
subscribe = Node.create_subscription


def subscribe_with_pose_loss(self, msg_type, topic, callback, *args, **kwargs):
    if topic == "/model/libribot/pose":
        original_callback = callback
        lost = False

        def callback(message):
            nonlocal lost
            for transform in message.transforms:
                if transform.child_frame_id == "libribot" and transform.transform.translation.x >= 0.35:
                    if not lost:
                        print("FAULT: потеря координат", flush=True)
                    lost = True
            if not lost:
                original_callback(message)

    return subscribe(self, msg_type, topic, callback, *args, **kwargs)


Node.create_subscription = subscribe_with_pose_loss
try:
    runpy.run_path(task_file, run_name="__main__")
finally:
    Node.create_subscription = subscribe
