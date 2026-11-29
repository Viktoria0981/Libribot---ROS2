
import argparse
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data

from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Twist
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from trajectory_msgs.msg import JointTrajectoryPoint


# Параметры задачи
parser = argparse.ArgumentParser()

parser.add_argument("--x", type=float, default=1.20)
parser.add_argument("--lift", type=float, default=0.22)
parser.add_argument("--tray", type=float, default=3.14159)
parser.add_argument("--shoulder", type=float, default=0.0)
parser.add_argument("--elbow", type=float, default=0.0)
parser.add_argument("--clear-elbow", type=float, default=1.6,
                    help="Промежуточный угол локтя для поворота лотка")
parser.add_argument("--book-elbow", type=float, default=2.4,
                    help="Пробное приближение захвата к книге")
parser.add_argument("--book-shoulder", type=float, default=-0.445,
                    help="Пробное приближение захвата к книге")

args = parser.parse_args()

limits = {
    "x": (0.4, 1.20),
    "lift": (0.22, 0.40),
    "tray": (0.0, 3.14159),
    "shoulder": (-0.20, 0.2),
    "elbow": (-0.10, 0.1),
    "clear_elbow": (0.5, 2.9),
    "book_elbow": (0.5, 2.9),
    "book_shoulder": (-1.5, 1.5),
}

for name, (low, high) in limits.items():
    value = getattr(args, name)
    if not low <= value <= high:
        parser.error(f"{name}: допустимый диапазон {low} ... {high}")


rclpy.init()
node = rclpy.create_node("libribot_task")

pub = node.create_publisher(Twist, "/cmd_vel", 10)

client = ActionClient(
    node,
    FollowJointTrajectory,
    "/libribot_controller/follow_joint_trajectory"
)

pose = None
pose_time = 0.0

joints = {}
joint_time = 0.0

sim_time = None
clock_changed = time.monotonic()

active_goal = None
DATA_TIMEOUT = 3.0


def pose_callback(msg):
    global pose, pose_time

    for transform in msg.transforms:
        if transform.child_frame_id == "libribot":
            p = transform.transform.translation
            pose = (p.x, p.y)
            pose_time = time.monotonic()
            break


def joint_callback(msg):
    global joint_time

    for name, value in zip(msg.name, msg.position):
        joints[name] = value

    joint_time = time.monotonic()


def clock_callback(msg):
    global sim_time, clock_changed

    value = msg.clock.sec + msg.clock.nanosec * 1e-9

    if sim_time != value:
        clock_changed = time.monotonic()

    sim_time = value


node.create_subscription(
    TFMessage, "/model/libribot/pose", pose_callback, qos_profile_sensor_data
)
node.create_subscription(
    JointState, "/joint_states", joint_callback, qos_profile_sensor_data
)
node.create_subscription(
    Clock, "/clock", clock_callback, qos_profile_sensor_data
)


def spin():
    rclpy.spin_once(node, timeout_sec=0.1)

    if sim_time is not None:
        if time.monotonic() - clock_changed > 3:
            raise RuntimeError("Часы симуляции остановились")


def stop():
    for _ in range(3):
        pub.publish(Twist())


def check_pose():
    if pose is None or time.monotonic() - pose_time > DATA_TIMEOUT:
        raise RuntimeError("Нет свежих координат Gazebo")


def check_joints():
    if time.monotonic() - joint_time > DATA_TIMEOUT:
        raise RuntimeError("Нет свежих данных суставов")


def wait_ready():
    print("Этап 1: ждём готовность")

    start = time.monotonic()

    initial_positions = {
        "lift_joint": 0.10,
        "tray_rotation_joint": 0.0,
        "shoulder_joint": -1.4,
        "elbow_joint": 2.6,
    }

    while time.monotonic() - start < 15:
        spin()

        ready = (
            sim_time is not None
            and pose is not None
            and time.monotonic() - pose_time < 1
            and time.monotonic() - joint_time < 1
            and all(name in joints for name in initial_positions)
        )

        if ready:
            break
    else:
        missing = []
        if sim_time is None:
            missing.append("/clock")
        if pose is None or time.monotonic() - pose_time >= 1:
            missing.append("свежая поза libribot")
        if time.monotonic() - joint_time >= 1:
            missing.append("свежие /joint_states")
        missing.extend(name for name in initial_positions if name not in joints)
        raise RuntimeError("Нет данных для запуска: " + ", ".join(missing))

    if not client.wait_for_server(timeout_sec=10):
        raise RuntimeError("Контроллер недоступен")

    if abs(pose[0]) > 0.05 or abs(pose[1]) > 0.05:
        raise RuntimeError("Перезапусти сцену: база не в начале")

    for name, expected in initial_positions.items():
        if abs(joints[name] - expected) > 0.01:
            raise RuntimeError(
                f"Перезапусти сцену: {name} = {joints[name]:.3f}, ожидалось {expected:.3f}"
            )

    print("Робот готов, рука сложена")


def move_base(target):
    print(f"\nЕдем к X = {target:.2f} м")

    start_sim = sim_time
    start_wall = time.monotonic()
    start_y = pose[1]

    try:
        while True:
            spin()
            check_pose()

            if sim_time - start_sim > 30:
                raise RuntimeError("База не достигла цели вовремя")

            if time.monotonic() - start_wall > 45:
                raise RuntimeError("Таймаут движения базы")

            x, y = pose
            error = target - x

            if abs(y - start_y) >= 0.02:
                raise RuntimeError("База отклонилась по Y")

            if abs(error) < 0.01:
                break

            cmd = Twist()
            cmd.linear.x = max(-0.3, min(0.3, 1.5 * error))
            pub.publish(cmd)
    finally:
        stop()

    # Удержание базы в течение 1 секунды
    hold_start = sim_time
    hold_wall = time.monotonic()

    while sim_time - hold_start < 1:
        spin()
        check_pose()
        stop()

        x, y = pose

        if abs(target - x) >= 0.02:
            raise RuntimeError("База вышла за допуск")

        if abs(y - start_y) >= 0.02:
            raise RuntimeError("База сместилась по Y")

        if time.monotonic() - hold_wall > 30:
            raise RuntimeError("Таймаут удержания базы")

    print(f"База: X = {pose[0]:.3f} м")
    print("PASS")


def wait_future(future, start_sim):
    start_wall = time.monotonic()

    while not future.done():
        spin()

        if time.monotonic() - start_wall > 90:
            raise RuntimeError("Контроллер не ответил вовремя")

        if sim_time - start_sim > 15:
            raise RuntimeError("Таймаут симуляции")

    return future.result()


def move_joint(name, target, duration=3):
    global active_goal

    print(f"\nДвигаем {name} к {target:.3f}")

    check_joints()

    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = [name]
    goal.goal_tolerance = [JointTolerance(name=name, position=0.01)]

    point = JointTrajectoryPoint()
    point.positions = [target]
    point.time_from_start.sec = duration

    goal.trajectory.points = [point]

    start_sim = sim_time

    future = client.send_goal_async(goal)
    goal_handle = wait_future(future, start_sim)

    if goal_handle is None or not goal_handle.accepted:
        raise RuntimeError(f"Цель для {name} не принята")

    active_goal = goal_handle

    result_future = goal_handle.get_result_async()
    result = wait_future(result_future, start_sim)

    if result is None or result.result.error_code != 0:
        detail = result.result.error_string if result is not None else "нет результата"
        raise RuntimeError(f"Ошибка контроллера {name}: {detail}")

    active_goal = None
    # Даём суставу время достичь цели
    reach_start = sim_time
    reach_wall = time.monotonic()

    while True:
        spin()
        check_joints()

        actual = joints[name]
        error = abs(target - actual)

        if error < 0.01:
            break

        if sim_time - reach_start > 5:
            raise RuntimeError(
                f"{name}: не достиг цели, ошибка {error:.4f}"
            )

        if time.monotonic() - reach_wall > 45:
            raise RuntimeError(
                f"{name}: таймаут ожидания"
            )
    # Проверяем удержание положения
    hold_start = sim_time
    hold_wall = time.monotonic()

    while sim_time - hold_start < 1:
        spin()
        check_joints()

        actual = joints[name]
        error = abs(target - actual)

        if error >= 0.01:
            raise RuntimeError(f"{name}: ошибка {error:.4f}")

        if time.monotonic() - hold_wall > 30:
            raise RuntimeError(f"Таймаут удержания {name}")

    print(f"Цель: {target:.3f}")
    print(f"Факт: {joints[name]:.3f}")
    print("PASS")


try:
    if args.book_elbow <= args.clear_elbow:
        parser.error("--book-elbow должен быть больше --clear-elbow")
    wait_ready()

    print("\nЭтап 2: подъезд к полке с исходной согнутой рукой")
    move_base(args.x)


    print("\nЭтап 3: подъём каретки, руки и лотка ко второй полке")
    move_joint("lift_joint", args.lift, duration=5)

    print("\nЭтап 4: разворот лотка с книгой на 180 градусов")
    move_joint("tray_rotation_joint", args.tray, duration=8)

    print("\nЭтап 5: осторожное приближение захвата к книге")
    move_joint("elbow_joint", args.book_elbow, duration=4)
    move_joint("shoulder_joint", args.book_shoulder, duration=5)

    print("\nЭтап 6: поднимаем захват от книги")
    move_joint("shoulder_joint", -1.4, duration=5)

    print("\nЭтап 7: разгибание руки к полке")
    # Порядок суставов важен: сначала освобождаем место над лотком.
    move_joint("elbow_joint", args.elbow, duration=6)
    move_joint("shoulder_joint", args.shoulder, duration=5)

    print("\nЭтап 8: итоговая проверка")

    targets = {
        "lift_joint": args.lift,
        "tray_rotation_joint": args.tray,
        "shoulder_joint": args.shoulder,
        "elbow_joint": args.elbow
    }

    hold_start = sim_time
    hold_wall = time.monotonic()

    while sim_time - hold_start < 1:
        spin()
        check_pose()
        check_joints()
        stop()

        if abs(pose[0] - args.x) >= 0.02:
            raise RuntimeError("База сместилась")

        if abs(pose[1]) >= 0.02:
            raise RuntimeError("База сместилась по Y")

        for name, target in targets.items():
            if abs(joints[name] - target) >= 0.01:
                raise RuntimeError(f"{name} вышел за допуск")

        if time.monotonic() - hold_wall > 30:
            raise RuntimeError("Таймаут итоговой проверки")

    stop()
    print("\nSUCCESS: все движения выполнены")

except (RuntimeError, KeyboardInterrupt) as error:
    print(f"\nERROR: {error}")

    if active_goal is not None:
        try:
            active_goal.cancel_goal_async()
        except Exception:
            pass

    stop()
    raise SystemExit(1)

finally:
    stop()
    node.destroy_node()
    rclpy.shutdown()
