import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
import signal
import time

import rclpy
from action_msgs.srv import CancelGoal
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

ROOT = Path(__file__).resolve().parents[1]
INITIAL = {"lift_joint": 0.10, "tray_rotation_joint": 0.0,
           "shoulder_joint": -1.4, "elbow_joint": 2.6}
DEFAULTS = {"x": 1.20, "lift": 0.22, "tray": 3.14159,
            "shoulder": 0.0, "elbow": 0.0}
LIMITS = {"x": (1.02, 1.20), "lift": (0.22, 0.30), "tray": (2.90, 3.14159),
          "shoulder": (-0.15, 0.0), "elbow": (0.0, 0.08)}


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


class Observer(Node):
    def __init__(self):
        super().__init__("libribot_check")
        self.pose = self.joints = None
        self.pose_wall = self.joints_wall = 0.0
        self.pose_sim = self.joints_sim = -1.0
        self.create_subscription(TFMessage, "/model/libribot/pose", self.on_pose,
                                 qos_profile_sensor_data)
        self.create_subscription(JointState, "/joint_states", self.on_joints,
                                 qos_profile_sensor_data)
        # Readiness probe only. It never sends a cancellation request.
        self.controller = self.create_client(
            CancelGoal, "/libribot_controller/follow_joint_trajectory/_action/cancel_goal")

    def on_pose(self, message):
        for transform in message.transforms:
            if transform.child_frame_id == "libribot" and stamp(transform.header) > self.pose_sim:
                p = transform.transform.translation
                self.pose = (p.x, p.y)
                self.pose_sim = stamp(transform.header)
                self.pose_wall = time.monotonic()
                return

    def on_joints(self, message):
        positions = dict(zip(message.name, message.position))
        if INITIAL.keys() <= positions.keys() and stamp(message.header) > self.joints_sim:
            self.joints = {name: positions[name] for name in INITIAL}
            self.joints_sim = stamp(message.header)
            self.joints_wall = time.monotonic()

    def sample(self, deadline, previous=(-1.0, -1.0)):
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            if (self.pose_sim > previous[0] and self.joints_sim > previous[1]
                    and now - min(self.pose_wall, self.joints_wall) < 0.5
                    and abs(self.pose_sim - self.joints_sim) < 0.10):
                if not all(map(math.isfinite, (*self.pose, *self.joints.values()))):
                    raise RuntimeError("некорректные координаты или углы")
                return (self.pose_sim, self.joints_sim), self.pose, self.joints
        raise RuntimeError("нет новых согласованных измерений Gazebo и суставов")


def next_sample(observer, deadline, previous):
    current, pose, joints = observer.sample(
        min(deadline, time.monotonic() + 3), previous)
    if any(new - old > 0.25 for new, old in zip(current, previous)):
        raise RuntimeError("пропуск измерений больше 0,25 с симуляции")
    return current, pose, joints


def close(actual, target):
    return abs(actual - target) < 0.01


def drift(pose, reference):
    return math.dist(pose, reference)


def ready(observer, timeout):
    deadline = time.monotonic() + timeout
    previous = (-1.0, -1.0)
    while time.monotonic() < deadline:
        previous, pose, joints = observer.sample(deadline, previous)
        if observer.controller.service_is_ready():
            if max(map(abs, pose)) >= 0.02 or any(
                    not close(joints[name], value) for name, value in INITIAL.items()):
                raise RuntimeError("робот не в начальном состоянии, перезапустите сцену")
            return previous, pose, joints
    raise RuntimeError("контроллер не готов")


def success(observer, task, initial, goal, report):
    previous, start_pose, _ = initial
    start_sim = previous[0]
    start_wall = time.monotonic()
    steps = [("lift_joint", goal["lift"]), ("tray_rotation_joint", goal["tray"]),
             ("elbow_joint", 2.4), ("shoulder_joint", -0.445),
             ("shoulder_joint", -1.4), ("elbow_joint", goal["elbow"]),
             ("shoulder_joint", goal["shoulder"])]
    expected = INITIAL.copy()
    stage = 0
    hold = None
    parked = None
    max_drift = 0.0
    stage_start = start_sim
    report["stages"] = []
    while True:
        previous, pose, joints = next_sample(observer, start_wall + 180, previous)
        sim = previous[0]
        at_base = abs(pose[0] - goal["x"]) < 0.02 and abs(pose[1]) < 0.02
        if task.poll() not in (None, 0):
            raise RuntimeError(f"задача завершилась с кодом {task.returncode}")
        if abs(pose[1] - start_pose[1]) >= 0.02:
            raise RuntimeError("база ушла с прямой")
        if stage == 0:
            if any(not close(joints[name], target) for name, target in expected.items()):
                raise RuntimeError("сустав начал движение до прибытия базы")
            valid = at_base
            limit = 31
        else:
            max_drift = max(max_drift, drift(pose, parked))
            if not at_base or max_drift >= 0.02:
                raise RuntimeError("база сместилась после прибытия")
            name, target = steps[stage - 1] if stage <= len(steps) else (None, None)
            valid = name is None or close(joints[name], target)
            limit = 22 if name else 3
        if sim - stage_start > limit or sim - start_sim > 179:
            raise RuntimeError(f"таймаут этапа {stage}, t={sim:.2f}")
        hold = (sim if hold is None else hold) if valid else None
        complete = hold is not None and sim - hold >= 1.0
        if stage:
            for other, value in expected.items():
                if other != name and not close(joints[other], value):
                    raise RuntimeError(f"{other} сместился вне своего этапа, этап {stage}")
        if not complete:
            continue
        report["stages"].append({
            "stage": stage + 1, "hold_sim": round(sim - hold, 3),
            "pose": pose, "joints": joints, "sim": sim,
        })
        if stage == len(steps) + 1:
            report["base_drift_after_arrival"] = max_drift
            report["elapsed_sim"] = round(sim - start_sim, 3)
            try:
                code = task.wait(timeout=5)
            except subprocess.TimeoutExpired as exc:
                raise RuntimeError("задача не завершилась после достижения целей") from exc
            if code != 0:
                raise RuntimeError(f"задача завершилась с кодом {code}")
            return
        if stage == 0:
            parked = pose
        else:
            expected[name] = target
        stage += 1
        stage_start = sim
        hold = None


def fault(observer, task, initial, log, report):
    previous, _, _ = initial
    deadline = time.monotonic() + 15
    lost = None
    while task.poll() is None:
        previous, pose, _ = next_sample(observer, deadline, previous)
        if lost is None and "FAULT: потеря координат" in log.read_text():
            lost = time.monotonic()
            report["pose_at_fault_detection"] = pose
            deadline = lost + 5
    failure = time.monotonic()
    output = log.read_text()
    report["task_exit"] = task.returncode
    if (lost is None or failure - lost > 5 or task.returncode != 1
            or "ERROR: Нет свежих координат Gazebo" not in output or "SUCCESS" in output):
        raise RuntimeError("ожидалась ошибка потери координат во время движения")
    report["task_error"] = "Нет свежих координат Gazebo"
    report["fault_to_exit_wall"] = round(failure - lost, 3)
    previous, reference, _ = observer.sample(failure + 5, previous)
    if reference[0] < 0.35:
        raise RuntimeError("сбой должен произойти во время движения базы")
    start_sim = previous[0]
    max_drift = 0.0
    while previous[0] - start_sim < 1.0:
        previous, pose, joints = next_sample(observer, failure + 5, previous)
        max_drift = max(max_drift, drift(pose, reference))
        report["base_drift"] = max_drift
        if max_drift >= 0.02 or any(not close(joints[j], value) for j, value in INITIAL.items()):
            raise RuntimeError("после ошибки робот не остановился в безопасном состоянии")
    report["safe_hold_sim"] = round(previous[0] - start_sim, 3)
    report["safe_pose"] = pose
    report["safe_joints"] = joints


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("success", "fault", "ready"), default="success")
    parser.add_argument("--startup-timeout", type=float, default=60)
    parser.add_argument("--json", type=Path)
    parser.add_argument("--log", type=Path, default=Path("task.log"))
    parser.add_argument("--task-file", type=Path, default=ROOT / "scripts/run_task.py")
    for name, default in DEFAULTS.items():
        parser.add_argument("--" + name, type=float, default=default)
    args = parser.parse_args()
    goal = {name: getattr(args, name) for name in DEFAULTS}
    for name, (low, high) in LIMITS.items():
        if not low <= goal[name] <= high:
            parser.error(f"{name}: допустимый диапазон {low} ... {high}")
    if not 0 < args.startup_timeout <= 120:
        parser.error("startup-timeout: допустимый диапазон (0, 120]")

    rclpy.init()
    observer = Observer()
    task = None
    report = {"mode": args.mode, "goal": goal, "passed": False}
    try:
        initial = ready(observer, args.startup_timeout)
        report["initial"] = {"pose": initial[1], "joints": initial[2]}
        if args.mode != "ready":
            command = [sys.executable, "-u", str(args.task_file.resolve())]
            if args.mode == "fault":
                command.insert(2, str(ROOT / "scripts/fault_pose.py"))
            for name, value in goal.items():
                command.extend(("--" + name, str(value)))
            with args.log.open("w") as log:
                task = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
                if args.mode == "fault":
                    fault(observer, task, initial, args.log, report)
                else:
                    success(observer, task, initial, goal, report)
        report["passed"] = True
    except (RuntimeError, OSError, KeyboardInterrupt) as exc:
        report["error"] = str(exc)
    finally:
        if task is not None and task.poll() is None:
            task.send_signal(signal.SIGINT)
            try:
                task.wait(timeout=2)
            except subprocess.TimeoutExpired:
                task.kill()
                task.wait(timeout=2)
        observer.destroy_node()
        rclpy.try_shutdown()
    result = json.dumps(report, ensure_ascii=False, indent=2)
    if args.json:
        args.json.write_text(result + "\n")
    print(result)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
