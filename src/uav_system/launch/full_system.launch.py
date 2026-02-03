from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction, OpaqueFunction
from launch_ros.actions import Node
import socket
import time

def wait_for_port(port, host="127.0.0.1", timeout=60):
    start = time.time()
    while time.time() - start < timeout:
        try:
            with socket.create_connection((host, port), timeout=1):
                return True
        except OSError:
            time.sleep(0.2)
    return False

def launch_setup(context, *args, **kwargs):
    # 1. Start Gazebo + MAVROS (drone_sim)
    drone_sim = ExecuteProcess(
        cmd=["ros2", "launch", "drone_sim", "launch.py"],
        output="screen"
    )

    # 2. Start ArduPilot SITL in its own xterm
    sitl = ExecuteProcess(
        cmd=[
            "bash", "-c",
            "./Tools/autotest/sim_vehicle.py "
            "-v ArduPlane "
            "-f gazebo-zephyr "
            "--model JSON "
            "--add-param-file=/home/simon/ros2_ws/src/drone_sim/config/my_plane_params.parm"
        ],
        cwd="/home/simon/ardupilot",
        env={
            "PATH": "/home/simon/ardupilot/Tools/autotest:/usr/bin:/bin",
            "GAZEBO_MODEL_PATH": "/home/simon/ros2_ws/install/share",
            "GAZEBO_RESOURCE_PATH": "/home/simon/ros2_ws/install/share",
        },
        output="screen"
    )

    # 3. Wait for SITL to open TCP port 5760
    def wait_for_sitl(context):
        print("Waiting for ArduPilot SITL on TCP 5760...")
        wait_for_port(5760)
        print("SITL detected. Starting MAVROS and nav_pkg...")

    wait_action = OpaqueFunction(function=wait_for_sitl)

    # 4. Start MAVROS (second run of drone_sim)
    mavros = ExecuteProcess(
        cmd=["ros2", "launch", "drone_sim", "mavros.launch.py"],
        output="screen"
    )

    # 5. Start nav_pkg mission node
    nav_pkg = ExecuteProcess(
        cmd=["ros2", "launch", "nav_pkg", "nav_zephyr.launch.py"],
        output="screen"
    )

    return [drone_sim, sitl, wait_action, mavros, nav_pkg]

def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function=launch_setup)
    ])
