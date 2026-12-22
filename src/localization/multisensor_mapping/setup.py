from setuptools import setup
from glob import glob
setup(name='multisensor_mapping',version='0.1.0',packages=['multisensor_mapping'],
 data_files=[('share/ament_index/resource_index/packages',['resource/multisensor_mapping']),('share/multisensor_mapping',['package.xml','README.md'])]+[('share/multisensor_mapping/'+d,glob(d+'/*')) for d in ['launch','config','rviz']],
 install_requires=['setuptools'],zip_safe=True,maintainer='nvidia',maintainer_email='nvidia@example.com',description='Vehicle multisensor RTAB-Map integration',license='Apache-2.0',
 entry_points={'console_scripts':['motion_inputs = multisensor_mapping.motion_inputs:main','rectify = multisensor_mapping.rectify:main','time_sync = multisensor_mapping.time_sync:main','front_camera = multisensor_mapping.camera:main_front','camera_info = multisensor_mapping.camera_info:main','wheel_odometry = multisensor_mapping.wheel_odometry:main']})
