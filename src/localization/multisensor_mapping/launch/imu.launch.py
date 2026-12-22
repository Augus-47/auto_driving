from pathlib import Path
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
def generate_launch_description():
 return LaunchDescription([Node(package='imu_node',executable='imu_pub',name='imu_node',output='screen',parameters=[str(Path(get_package_share_directory('multisensor_mapping'))/'config/imu.yaml')])])
