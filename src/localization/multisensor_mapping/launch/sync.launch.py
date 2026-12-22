from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('use_sim_time',default_value='false'),DeclareLaunchArgument('max_interval',default_value='0.05'),Node(package='multisensor_mapping',executable='time_sync',output='screen',parameters=[{'use_sim_time':ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool),'max_interval':ParameterValue(LaunchConfiguration('max_interval'),value_type=float)}])])
