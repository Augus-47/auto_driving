"""Replay a short bag segment and check data/turning, without launching RTAB-Map."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import sqlite3
import struct
import subprocess
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.executors import SingleThreadedExecutor
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, PointCloud2
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from ament_index_python.packages import get_package_share_directory
from multisensor_mapping.time_sync import TimeSync, stamp_ns
from multisensor_mapping.motion_inputs import MotionInputs


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag',required=True);parser.add_argument('--offset',type=float,default=170)
    parser.add_argument('--duration',type=float,default=20);parser.add_argument('--rate',type=float,default=.5)
    parser.add_argument('--result',required=True);args=parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='7':
        raise ValueError('Run this test only in isolated ROS_DOMAIN_ID=7')
    bag=Path(args.bag);result=Path(args.result);result.parent.mkdir(parents=True,exist_ok=True)
    connection=sqlite3.connect('file:'+str(next(bag.glob('*.db3')))+'?mode=ro',uri=True)
    start_ns=connection.execute('select min(timestamp) from messages').fetchone()[0]
    topics=dict((name,tid) for tid,name in connection.execute('select id,name from topics'))
    static=TFMessage()
    for (data,) in connection.execute('select data from messages where topic_id=?',(topics['/tf_static'],)):
        static.transforms.extend(deserialize_message(data,TFMessage).transforms)
    expected_headers=[]
    for (data,) in connection.execute('select substr(data,1,12) from messages where topic_id=?',(topics['/rslidar_points'],)):
        sec,nsec=struct.unpack_from('<iI',data,4);expected_headers.append(sec*10**9+nsec)
    connection.close()
    rclpy.init()
    overrides=[Parameter('use_sim_time',value=True)]
    sync=TimeSync(parameter_overrides=overrides);motion=MotionInputs(parameter_overrides=overrides)
    probe=Node('isolated_bag_input_check',parameter_overrides=overrides)
    executor=SingleThreadedExecutor()
    for node in [sync,motion,probe]:executor.add_node(node)
    reliable=QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE)
    lidar=[];imu=[];poses=[];statuses=[]
    subscriptions=[probe.create_subscription(PointCloud2,'/rslidar_points',lambda m:lidar.append(stamp_ns(m)),reliable),
                   probe.create_subscription(Imu,'/mapping/imu',lambda m:imu.append((stamp_ns(m),m.angular_velocity.z)),reliable),
                   probe.create_subscription(Odometry,'/odom',lambda m:poses.append((stamp_ns(m),m.pose.pose.position.x,m.pose.pose.position.y,2*math.atan2(m.pose.pose.orientation.z,m.pose.pose.orientation.w))),reliable)]
    static_pub=probe.create_publisher(TFMessage,'/tf_static',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
    future_pub=probe.create_publisher(Imu,'/imu_msg',reliable)
    log=open(result.with_suffix('.log'),'w');children=[]
    def launch(command):
        child=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        children.append(child);return child
    try:
        config=Path(get_package_share_directory('multisensor_mapping'))/'config/ekf.yaml'
        launch(['ros2','run','robot_localization','ekf_node','--ros-args','-r','__node:=ekf_filter_node_odom','--params-file',str(config),'-p','use_sim_time:=true','-r','odometry/filtered:=odom'])
        deadline=time.monotonic()+2
        while time.monotonic()<deadline:executor.spin_once(timeout_sec=.05)
        player=launch(['ros2','bag','play',str(bag),'--clock','--rate',str(args.rate),'--start-offset',str(args.offset),'--delay','1','--topics','/image_raw','/rslidar_points','/imu_msg','/wheel_odom'])
        deadline=time.monotonic()+args.duration/args.rate+35
        target=start_ns+round((args.offset+args.duration)*1e9)
        injected=False;last_static=0
        while time.monotonic()<deadline:
            executor.spin_once(timeout_sec=.01)
            now=probe.get_clock().now().nanoseconds
            if now>0 and (not poses or time.monotonic()-last_static>1):
                static_pub.publish(static);last_static=time.monotonic()
            if len(imu)>30 and not injected:
                bad=Imu();bad.header.frame_id='imu_link';bad.header.stamp.sec=now//10**9+900
                bad.angular_velocity.z=.2;future_pub.publish(bad);injected=True
            if now>=target:break
            if player.poll() is not None:break
        player.send_signal(signal.SIGINT);player.wait(timeout=10)
        deadline=time.monotonic()+1
        while time.monotonic()<deadline:executor.spin_once(timeout_sec=.01)
        unique=set(lidar);expected=sum(min(unique)<=t<=max(unique) for t in expected_headers) if unique else 0
        yaw=np.unwrap([p[3] for p in poses])
        change=float(yaw[-1]-yaw[0]) if len(yaw)>1 else 0.
        report={'lidar_received':len(unique),'lidar_expected_in_received_span':expected,
                'sync_lidar_received':sync.received[1],'pairs_published':sync.pairs,
                'processing_drops':sync.overwritten,'odom_samples':len(poses),
                'yaw_change_degrees':math.degrees(change),
                'lateral_span_m':max(p[2] for p in poses)-min(p[2] for p in poses) if poses else 0.,
                'future_imu_rejected':motion.clock_rejections['imu'],
                'sync_future_imu_rejected':sync.motion_clock_rejections['imu'],
                'geometry_parameters_changed':False,'rtabmap_started':False}
        result.write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2),flush=True)
        assert len(unique)>100 and len(unique)==expected, 'Lidar reception still incomplete'
        assert sync.received[1]>=len(unique)-1, 'Synchronizer is missing lidar samples'
        assert len(poses)>100 and abs(change)>.25, 'Turning did not reach fused odometry'
        assert motion.clock_rejections['imu']>=1 and sync.motion_clock_rejections['imu']>=1
        assert sync.processing_failed==0 and sync.pairs>10
        print('PASS isolated real-bag input/turning check; future-IMU injection rejected; no map generated')
    finally:
        for child in reversed(children):
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:child.wait(timeout=10)
                except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGTERM);child.wait(timeout=5)
        for node in [sync,motion,probe]:executor.remove_node(node)
        sync.destroy_node();motion.destroy_node();probe.destroy_node();executor.shutdown();rclpy.shutdown();log.close()


if __name__=='__main__':
    main()
