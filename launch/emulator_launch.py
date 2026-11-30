from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def launch_setup(context, *args, **kwargs):
    # Read the launch argument value
    bodies_str = LaunchConfiguration("bodies").perform(context)

    # Split the space-separated list into individual body names
    bodies = [s for s in bodies_str.split() if s]
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"

    # Get absolute path to the parameter file
    package_dir = get_package_share_directory('isaacsim_optitrack_ros2_emulator')
    param_file = os.path.join(package_dir, 'config', 'params.yaml')

    # Node definition
    node = Node(
        package="isaacsim_optitrack_ros2_emulator",
        executable="isaacsim_optitrack_ros2_emulator_node",
        name="isaacsim_mocap_emulator",
        output="screen",
        parameters=[{"body_list": bodies, "use_sim_time": use_sim_time}, param_file],
    )

    return [node]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "bodies",
            default_value="uav_0",
            description="Space-separated list of body names (e.g. 'uav_0 uav_1 uav_2')"
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="true: publish on the simulator's /clock (SIM_TIME=1) instead of the wall clock"
        ),
        OpaqueFunction(function=launch_setup),
    ])