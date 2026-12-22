"""Verify fusion inputs and TF timing with synthetic wheel/IMU data only."""
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage


def main():
    rclpy.init(); node = Node('synthetic_motion_validation')
    odometry, transforms = [], []
    sub = node.create_subscription(Odometry, '/odom', odometry.append, qos_profile_sensor_data)
    tf_sub = node.create_subscription(TFMessage, '/tf', lambda m: transforms.extend(m.transforms), qos_profile_sensor_data)
    wheel = node.create_publisher(Odometry, '/wheel_odom', 10)
    imu = node.create_publisher(Imu, '/imu_msg', 10)
    static = node.create_publisher(TFMessage, '/tf_static', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
    log = open('/tmp/multisensor_ekf_timing.log', 'w')
    process = subprocess.Popen(['ros2', 'launch', 'multisensor_mapping', 'ekf.launch.py'], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        client = node.create_client(GetParameters, '/ekf_filter_node_odom/get_parameters')
        end = time.monotonic()+15
        while not client.wait_for_service(timeout_sec=.1):
            assert process.poll() is None, 'EKF launch exited'
            assert time.monotonic() < end, 'EKF parameter service unavailable'
            rclpy.spin_once(node, timeout_sec=.05)
        request = GetParameters.Request()
        request.names = ['transform_time_offset', 'smooth_lagged_data', 'history_length', 'predict_to_current_time']
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        values = future.result().values
        assert values[0].double_value == 0.0 and values[1].bool_value
        assert values[2].double_value == 1.0 and values[3].bool_value
        tf = TransformStamped(); tf.header.frame_id = 'base_link'; tf.child_frame_id = 'imu_link'; tf.transform.rotation.w = 1.
        static.publish(TFMessage(transforms=[tf]))
        def send():
            stamp = node.get_clock().now().to_msg()
            w = Odometry(); w.header.stamp = stamp; w.header.frame_id = 'odom'; w.child_frame_id = 'base_link'
            w.pose.pose.position.x = 1000.; w.pose.pose.position.y = -1000.
            w.pose.pose.orientation.z = math.sin(1.); w.pose.pose.orientation.w = math.cos(1.)
            w.twist.twist.linear.x = .3; w.twist.twist.angular.z = -2.
            wheel.publish(w)
            m = Imu(); m.header.stamp = stamp; m.header.frame_id = 'imu_link'; m.angular_velocity.z = .2
            imu.publish(m)
        timer = node.create_timer(.02, send)
        end = time.monotonic()+3.5
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)
        assert len(odometry) > 30 and transforms
        last = odometry[-1]; p = last.pose.pose; yaw = 2*math.atan2(p.orientation.z, p.orientation.w)
        assert .25 < p.position.x < 1.8 and abs(p.position.y) < 1
        assert .2 < yaw < 1.0 and last.twist.twist.linear.x > .1
        actual = [x for x in transforms if x.header.frame_id == 'odom' and x.child_frame_id == 'base_link'][-1]
        age = (node.get_clock().now().nanoseconds-(actual.header.stamp.sec*10**9+actual.header.stamp.nanosec))/1e9
        assert -.03 < age < .2, age
        print('PASS EKF runtime flags, wheel speed + IMU yaw, rejection of bogus wheel pose/yaw, and current-time odom->base_link TF; x=%.3f yaw=%.3f TF age=%.3fs' % (p.position.x, yaw, age))
        timer.cancel()
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM); process.wait(timeout=5)
        log.close(); node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
