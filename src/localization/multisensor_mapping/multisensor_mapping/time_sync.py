"""Bounded image/lidar timestamp pairing; never rewrites sensor headers."""
import json
import copy
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
import math
from collections import deque
import message_filters
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, PointCloud2, CameraInfo
from std_msgs.msg import String

def stamp_ns(message):
    return message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec

class TimeSync(Node):
    def __init__(self, **kwargs):
        super().__init__('sensor_time_sync', **kwargs)
        with open(Path(get_package_share_directory('multisensor_mapping'))/'config/front_camera.yaml') as f:
            self.calibration = yaml.safe_load(f)
        self.info_pub = self.create_publisher(CameraInfo, '/sync/camera_info', 10)
        self.declare_parameter('max_interval', 0.05)
        self.declare_parameter('queue_size', 20)
        self.limit = float(self.get_parameter('max_interval').value)
        size = int(self.get_parameter('queue_size').value)
        if not math.isfinite(self.limit) or not 0 < self.limit <= 1 or not 2 <= size <= 200:
            raise ValueError('max_interval must be in (0,1] seconds and queue_size in [2,200]')
        self.received = [0, 0]
        self.invalid = [0, 0]
        self.latest = [None, None]
        self.pairs = 0
        self.last_pair = None
        self.diffs = deque(maxlen=200)
        self.image_pub = self.create_publisher(Image, '/sync/img', qos_profile_sensor_data)
        self.cloud_pub = self.create_publisher(PointCloud2, '/sync/lidar', qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, '/sync/status', 10)
        self.filters = [message_filters.SimpleFilter(), message_filters.SimpleFilter()]
        self.sync = message_filters.ApproximateTimeSynchronizer(self.filters, size, self.limit, allow_headerless=False)
        self.sync.registerCallback(self.paired)
        self.image_sub = self.create_subscription(Image, '/image_raw', lambda m: self.ingest(m, 0), QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE))
        self.cloud_sub = self.create_subscription(PointCloud2, '/rslidar_points', lambda m: self.ingest(m, 1), QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE))
        self.timer = self.create_timer(5.0, self.report)
        self.get_logger().info(f'Original header timestamps preserved; pairing bound={self.limit:.3f}s, queue={size}')

    def ingest(self, message, index):
        self.received[index] += 1
        stamp = stamp_ns(message)
        self.latest[index] = stamp
        if stamp <= 0:
            self.invalid[index] += 1
            return
        now = self.get_clock().now().nanoseconds
        if self.get_parameter("use_sim_time").value and now <= 0:
            return
        if now > 0 and stamp > now + 500000000:
            self.invalid[index] += 1
            return
        self.filters[index].signalMessage(message)

    def paired(self, image, cloud):
        diff = abs(stamp_ns(image) - stamp_ns(cloud)) / 1e9
        if diff > self.limit:
            raise RuntimeError('Synchronizer violated configured timestamp bound')
        y = self.calibration
        if (image.width,image.height) != (y["image_width"],y["image_height"]):
            self.get_logger().error("Image dimensions do not match calibration",throttle_duration_sec=5.0)
            return
        info = CameraInfo(); info.header = copy.deepcopy(image.header)
        info.width=image.width; info.height=image.height; info.distortion_model=y["distortion_model"]
        for field,key in [("k","camera_matrix"),("d","distortion_coefficients"),("r","rectification_matrix"),("p","projection_matrix")]:
            setattr(info,field,[float(v) for v in y[key]["data"]])
        self.diffs.append(diff)
        self.pairs += 1
        self.last_pair = self.get_clock().now().nanoseconds
        self.info_pub.publish(info)
        self.image_pub.publish(image)
        self.cloud_pub.publish(cloud)

    def report(self):
        now = self.get_clock().now().nanoseconds
        data = {'max_interval_s': self.limit, 'images_received': self.received[0], 'lidars_received': self.received[1],
                'pairs_published': self.pairs, 'invalid_stamps': self.invalid,
                'images_unpaired_or_buffered': self.received[0] - self.invalid[0] - self.pairs,
                'lidars_unpaired_or_buffered': self.received[1] - self.invalid[1] - self.pairs,
                'recent_pair_diff_mean_ms': sum(self.diffs) / len(self.diffs) * 1000 if self.diffs else None,
                'recent_pair_diff_max_ms': max(self.diffs) * 1000 if self.diffs else None,
                'last_image_age_ms': (now-self.latest[0])/1e6 if self.latest[0] else None,
                'last_lidar_age_ms': (now-self.latest[1])/1e6 if self.latest[1] else None,
                'last_pair_age_s': (now-self.last_pair)/1e9 if self.last_pair else None}
        msg = String(); msg.data = json.dumps(data); self.status_pub.publish(msg)
        if self.last_pair is None or now-self.last_pair > 5e9:
            self.get_logger().warning('No recent synchronized pair: ' + msg.data)
        else:
            self.get_logger().info(msg.data)

def main(args=None):
    rclpy.init(args=args)
    node = TimeSync()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
