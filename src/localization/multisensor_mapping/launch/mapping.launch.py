from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def check_database(context):
 path=Path(LaunchConfiguration('database_path').perform(context)).expanduser()
 resume=LaunchConfiguration('resume_mapping').perform(context).lower()=='true'
 if path.exists() and not resume:
  raise RuntimeError('Database already exists: '+str(path)+'. Choose a new database_path for a fresh test. Use resume_mapping:=true only for intentional continuation; existing maps are never deleted automatically.')
 return []

def generate_launch_description():
 p=Path(get_package_share_directory('multisensor_mapping'))
 args={'stereo':'false','localization':'false','icp_odometry':'false','visual_odometry':'false','depth':'false','subscribe_rgb':'true','subscribe_rgbd':'false','rgb_topic':'/sync/img','camera_info_topic':'/sync/camera_info','subscribe_scan':'false','subscribe_scan_cloud':'true','scan_cloud_topic':'/sync/lidar','frame_id':'base_link','odom_topic':'/odom','use_sim_time':LaunchConfiguration('use_sim_time'),'qos':'2','approx_sync':'true','topic_queue_size':'30','sync_queue_size':'30','rtabmap_viz':LaunchConfiguration('rtabmap_viz'),'rviz':LaunchConfiguration('rviz'),'rviz_cfg':str(p/'rviz/mapping.rviz'),'database_path':LaunchConfiguration('database_path'),'rtabmap_args':['--Mem/DepthAsMask false --Vis/DepthAsMask false --Reg/Strategy 1 --Reg/Force3DoF true --RGBD/NeighborLinkRefining true --Icp/VoxelSize 0.10 --Icp/MaxCorrespondenceDistance 0.5 --Icp/CorrespondenceRatio 0.2 --RGBD/OptimizeMaxError 3 --RGBD/CreateOccupancyGrid true --Grid/Sensor 0 --Grid/3D false --Grid/NormalsSegmentation true --Grid/MinGroundHeight -0.6 --Grid/MaxGroundHeight 0.25 --Grid/MaxObstacleHeight 1.5 --Grid/RangeMin 0.3 --Grid/RangeMax 8 --Grid/RayTracing true --Grid/CellSize 0.05 --Grid/FlatObstacleDetected true --Icp/MaxTranslation ',LaunchConfiguration('icp_max_translation')]}
 return LaunchDescription([DeclareLaunchArgument("use_sim_time",default_value="false"),DeclareLaunchArgument("resume_mapping",default_value="false"),DeclareLaunchArgument('database_path',default_value=str(Path.home()/'maps/rtabmap/rtabmap.db')),DeclareLaunchArgument('icp_max_translation',default_value='0.2'),DeclareLaunchArgument('rviz',default_value='true'),DeclareLaunchArgument('rtabmap_viz',default_value='true'),OpaqueFunction(function=check_database),IncludeLaunchDescription(PythonLaunchDescriptionSource(str(p/'launch/rtabmap_core.launch.py')),launch_arguments=args.items())])
