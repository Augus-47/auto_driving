"""Provide independent wheel velocity and IMU rate measurements to the mapping EKF."""
import copy
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from multisensor_mapping.clock_validation import clock_problem

class MotionInputs(Node):
    def __init__(self, **kwargs):
        super().__init__('mapping_motion_inputs', **kwargs)
        self.declare_parameter('speed_variance', 0.0025)
        self.declare_parameter('lateral_variance', 0.01)
        self.declare_parameter('gyro_variance_floor', 0.0001)
        self.declare_parameter('gyro_bias_z', 0.0)
        self.declare_parameter('future_tolerance', 0.5)
        self.speed_variance = float(self.get_parameter('speed_variance').value)
        self.lateral_variance = float(self.get_parameter('lateral_variance').value)
        self.gyro_variance = float(self.get_parameter('gyro_variance_floor').value)
        self.gyro_bias = float(self.get_parameter('gyro_bias_z').value)
        self.future_tolerance = float(self.get_parameter('future_tolerance').value)
        if not math.isfinite(self.future_tolerance) or self.future_tolerance <= 0:
            raise ValueError('future_tolerance must be positive and finite')
        self.clock_rejections = {'wheel': 0, 'imu': 0}
        if min(self.speed_variance, self.lateral_variance, self.gyro_variance) <= 0:
            raise ValueError('Measurement variances must be positive')
        self.wheel_pub = self.create_publisher(Odometry, '/mapping/wheel_twist', 10)
        self.imu_pub = self.create_publisher(Imu, '/mapping/imu', 10)
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        self.wheel_sub = self.create_subscription(Odometry, '/wheel_odom', self.wheel_callback, qos)
        self.imu_sub = self.create_subscription(Imu, '/imu_msg', self.imu_callback, qos)
        self.get_logger().info('Mapping EKF inputs: wheel forward speed + zero lateral speed + IMU yaw rate; wheel integrated pose/yaw are excluded')

    def valid_clock(self, msg, source):
        stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        now = self.get_clock().now().nanoseconds
        reason = clock_problem(stamp, now, bool(self.get_parameter('use_sim_time').value), self.future_tolerance*1e9)
        if reason:
            self.clock_rejections[source] += 1
            self.get_logger().warning('%s rejected: %s, stamp minus ROS clock %.3fs; isolate bag playback from live drivers' %
                                      (source, reason, (stamp-now)/1e9), throttle_duration_sec=5.0)
            return False
        return True

    def wheel_callback(self, msg):
        if not self.valid_clock(msg, 'wheel'):
            return
        if not math.isfinite(msg.twist.twist.linear.x):
            self.get_logger().error('Nonfinite wheel velocity rejected', throttle_duration_sec=5.0)
            return
        out = Odometry(); out.header = copy.deepcopy(msg.header)
        out.child_frame_id = msg.child_frame_id or 'base_link'
        out.pose.pose.orientation.w = 1.0
        out.pose.covariance = [0.0] * 36
        out.twist.twist.linear.x = msg.twist.twist.linear.x
        out.twist.twist.linear.y = 0.0
        for i in [0, 7, 14, 21, 28, 35]:
            out.pose.covariance[i] = 1e6
            out.twist.covariance[i] = 1e6
        out.twist.covariance[0] = self.speed_variance
        out.twist.covariance[7] = self.lateral_variance
        self.wheel_pub.publish(out)

    def imu_callback(self, msg):
        if not self.valid_clock(msg, 'imu'):
            return
        if not math.isfinite(msg.angular_velocity.z):
            self.get_logger().error('Nonfinite IMU yaw rate rejected', throttle_duration_sec=5.0)
            return
        out = copy.deepcopy(msg)
        out.angular_velocity.z -= self.gyro_bias
        # A zero covariance array means unknown; make the used variance explicit.
        out.angular_velocity_covariance[8] = max(float(msg.angular_velocity_covariance[8]), self.gyro_variance)
        self.imu_pub.publish(out)

def main(args=None):
    rclpy.init(args=args); node = MotionInputs()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
