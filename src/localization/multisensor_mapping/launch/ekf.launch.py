from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
def generate_launch_description():
 return LaunchDescription([DeclareLaunchArgument("use_sim_time",default_value="false"),Node(package='robot_localization',executable='ekf_node',name='ekf_filter_node_odom',output='screen',parameters=[str(Path(get_package_share_directory('multisensor_mapping'))/'config/ekf.yaml'),{'use_sim_time':ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool)}],remappings=[('odometry/filtered','odom')])])
