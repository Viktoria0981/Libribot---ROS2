from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory("libribot_description"))
    robot_description = (share / "urdf" / "libribot.urdf").read_text()
    robot_description = robot_description.replace(
        "/workspace/config/controllers.yaml",
        str(share / "config" / "controllers.yaml"),
    )

    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": ParameterValue(robot_description, value_type=str),
            "use_sim_time": True,
        }],
        output="screen",
    )
    gui = LaunchConfiguration("gui")
    world = str(share / "libribot.sdf")
    gazebo_gui = ExecuteProcess(
        cmd=["gz", "sim", "-r", world], condition=IfCondition(gui), output="screen",
    )
    gazebo_server = ExecuteProcess(
        cmd=["gz", "sim", "-s", "-r", world], condition=UnlessCondition(gui), output="screen",
    )
    simulation_clock = Node(
        package="libribot_description",
        executable="simulation_clock",
        output="screen",
    )
    base_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/model/libribot/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
            "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
        ],
        output="screen",
    )
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic", "/robot_description", "-name", "libribot", "-world", "libribot",
            "-z", "0.20",
        ],
        output="screen",
    )
    start_controllers = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "libribot_controller",
            "--controller-manager-timeout",
            "30",
        ],
        output="screen",
    )
    spawn_book = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-world", "libribot",
            "-file", str(share / "models" / "book.sdf"),
            "-name", "book",
            "-x", "-0.23",
            "-y", "0.0",
            "-z", "0.48",
        ],
        output="screen",
    )

    def on_spawn_exit(event, context):
        if event.returncode == 0:
            return [spawn_book]
        return [EmitEvent(event=Shutdown(reason="LibriBot model creation failed"))]

    def on_spawner_exit(event, context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason="Controller activation failed"))]
        return []

    def on_book_exit(event, context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason="Book creation failed"))]
        return [start_controllers]

    return LaunchDescription([
        RegisterEventHandler(OnProcessExit(target_action=spawn_robot, on_exit=on_spawn_exit)),
        RegisterEventHandler(
            OnProcessExit(target_action=start_controllers, on_exit=on_spawner_exit)
        ),
        RegisterEventHandler(
            OnProcessExit(target_action=spawn_book, on_exit=on_book_exit)
        ),
        DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"]),
        *[
            RegisterEventHandler(OnProcessExit(
                target_action=process,
                on_exit=[EmitEvent(event=Shutdown(reason="Gazebo stopped"))],
            ))
            for process in (gazebo_gui, gazebo_server)
        ],
        state_publisher,
        gazebo_gui,
        gazebo_server,
        base_bridge,
        simulation_clock,
        spawn_robot,
    ])
