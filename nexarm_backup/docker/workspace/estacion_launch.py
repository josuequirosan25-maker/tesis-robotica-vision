from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    modo = LaunchConfiguration("modo", default="cenital")
    cam_x = LaunchConfiguration("cam_x", default="0.00")
    cam_y = LaunchConfiguration("cam_y", default="0.00")
    cam_z = LaunchConfiguration("cam_z", default="0.78")
    execute_motion = LaunchConfiguration("execute_motion", default="false")
    pick_and_place = LaunchConfiguration("pick_and_place", default="false")
    claw_open_deg = LaunchConfiguration("claw_open_deg", default="0.0")
    claw_close_deg = LaunchConfiguration("claw_close_deg", default="55.0")

    return LaunchDescription([
        DeclareLaunchArgument("modo", default_value="cenital"),
        DeclareLaunchArgument("cam_x", default_value="0.00"),
        DeclareLaunchArgument("cam_y", default_value="0.00"),
        DeclareLaunchArgument("cam_z", default_value="0.78"),
        DeclareLaunchArgument("execute_motion", default_value="false"),
        DeclareLaunchArgument("pick_and_place", default_value="false"),
        DeclareLaunchArgument("claw_open_deg", default_value="0.0"),
        DeclareLaunchArgument("claw_close_deg", default_value="55.0"),

        ExecuteProcess(cmd=["ln", "-sfn", "/dev/ttyUSB0", "/dev/rrc"]),
        ExecuteProcess(cmd=["ros2", "run", "ros_robot_controller", "ros_robot_controller"], output="screen"),
        TimerAction(period=3.0, actions=[
            ExecuteProcess(cmd=["ros2", "topic", "pub", "--once", "/ros_robot_controller/enable_reception", "std_msgs/msg/Bool", "{data: true}"])
        ]),
        ExecuteProcess(cmd=[
            "ros2", "run", "realsense2_camera", "realsense2_camera_node",
            "--ros-args", "--log-level", "ERROR",
            "-p", "align_depth.enable:=true",
            "-p", "rgb_camera.color_profile:=640x480x15",
            "-p", "depth_module.depth_profile:=640x480x15",
        ], output="screen"),
        ExecuteProcess(cmd=["python3", "/workspace/gripper_cam_node.py"], output="screen"),
        ExecuteProcess(cmd=["python3", "/workspace/estacion_integrada_node.py"], output="screen"),
        ExecuteProcess(cmd=[
            "python3", "/workspace/localizacion_segura_node.py",
            "--ros-args", "-p", ["modo:=", modo], "-p", ["cam_x:=", cam_x], "-p", ["cam_y:=", cam_y], "-p", ["cam_z:=", cam_z],
        ], output="screen"),
        ExecuteProcess(cmd=[
            "python3", "/workspace/arm_control_node.py",
            "--ros-args", "-p", ["execute_motion:=", execute_motion],
            "-p", ["pick_and_place:=", pick_and_place],
            "-p", ["claw_open_deg:=", claw_open_deg],
            "-p", ["claw_close_deg:=", claw_close_deg],
        ], output="screen"),
    ])
