from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os
import yaml

def launch_setup(context, *args, **kwargs):
    # Read the launch argument value
    bodies_str = LaunchConfiguration("bodies").perform(context)

    # Split the space-separated list into individual body names
    bodies = [s for s in bodies_str.split() if s]

    # Get absolute path to the parameter file
    package_dir = get_package_share_directory('isaacsim_optitrack_ros2_emulator')
    param_file = os.path.join(package_dir, 'config', 'params.yaml')

    # Node definition
    # Optional overrides of the params.yaml values (empty = keep the file's):
    # frequency [Hz], position/velocity noise [m, m/s, 1 sigma], seed.
    overrides = {}
    for key, cast in (("frequency", float), ("position_noise_std", float),
                      ("velocity_noise_std", float), ("velocity_noise_bw_hz", float), ("noise_seed", int)):
        v = LaunchConfiguration(key).perform(context).strip()
        if v:
            overrides[key] = cast(v)
    # ONE parameter dict (2026-10-21): params.yaml's values, then the overrides. Passed as
    # [file, overrides], rclcpp applied the file's NODE-SPECIFIC entry last and it beat the
    # overrides' wildcard one, so frequency:= never took effect (every stack ran 250 Hz).
    with open(param_file) as f:
        base = (yaml.safe_load(f) or {}).get("isaacsim_mocap_emulator", {}).get("ros__parameters", {})
    params = dict(base)
    params["body_list"] = bodies
    params.update(overrides)
    node = Node(
        package="isaacsim_optitrack_ros2_emulator",
        executable="isaacsim_optitrack_ros2_emulator_node",
        name="isaacsim_mocap_emulator",
        output="screen",
        parameters=[params],
    )

    return [node]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "bodies",
            default_value="uav_0",
            description="Space-separated list of body names (e.g. 'uav_0 uav_1 uav_2')"
        ),
        DeclareLaunchArgument("frequency", default_value="", description="publish rate override [Hz]"),
        DeclareLaunchArgument("position_noise_std", default_value="", description="Gaussian position noise, 1 sigma [m]"),
        DeclareLaunchArgument("velocity_noise_std", default_value="", description="Gaussian velocity noise, 1 sigma [m/s]"),
        DeclareLaunchArgument("velocity_noise_bw_hz", default_value="",
                              description="velocity noise corner [Hz]; 0 / empty = white per sample"),
        DeclareLaunchArgument("noise_seed", default_value="", description="noise seed"),
        OpaqueFunction(function=launch_setup),
    ])