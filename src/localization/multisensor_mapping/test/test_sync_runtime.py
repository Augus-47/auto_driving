"""DDS test with synthetic sensors in a private ROS domain, without hardware."""
import json
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Image, PointCloud2, Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String
from cv_bridge import CvBridge
from multisensor_mapping.time_sync import TimeSync, stamp_ns


def stamp(header, ns, frame):
    header.stamp.sec = ns//10**9
    header.stamp.nanosec = ns%10**9
    header.frame_id = frame


def main():
    rclpy.init()
    sync = TimeSync()
    fixture = Node('synthetic_sensors')
    executor = SingleThreadedExecutor(); executor.add_node(sync); executor.add_node(fixture)
    pub_image = fixture.create_publisher(Image, '/image_raw', 5)
    pub_scan = fixture.create_publisher(PointCloud2, '/rslidar_points', 5)
    pub_imu = fixture.create_publisher(Imu, '/imu_msg', 5)
    pub_wheel = fixture.create_publisher(Odometry, '/wheel_odom', 5)
    pub_odom = fixture.create_publisher(Odometry, '/odom', 5)
    pub_tf = fixture.create_publisher(TFMessage, '/tf', 5)
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    pub_static = fixture.create_publisher(TFMessage, '/tf_static', QoSProfile(depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
    static = TFMessage()
    for frame in ['camera_front', 'rslidar', 'imu_link']:
        m = TransformStamped(); m.header.frame_id = 'base_link'; m.child_frame_id = frame
        m.transform.rotation.w = 1.; static.transforms.append(m)
    pub_static.publish(static)
    received = {'image': [], 'info': [], 'cloud': [], 'status': []}
    from sensor_msgs.msg import CameraInfo
    from rclpy.qos import qos_profile_sensor_data
    subs = [fixture.create_subscription(Image, '/sync/img_rect', lambda m: received['image'].append(m.header), 5),
            fixture.create_subscription(CameraInfo, '/sync/camera_info_rect', lambda m: received['info'].append(m), 5),
            fixture.create_subscription(PointCloud2, '/sync/lidar', lambda m: received['cloud'].append(m.header), qos_profile_sensor_data),
            fixture.create_subscription(String, '/sync/status', lambda m: received['status'].append(json.loads(m.data)), 10)]
    bridge = CvBridge(); array = np.full((1080, 1920, 3), 70, dtype=np.uint8)
    def motion():
        now = fixture.get_clock().now().nanoseconds
        imu = Imu(); stamp(imu.header, now, 'imu_link'); pub_imu.publish(imu)
        odom = Odometry(); stamp(odom.header, now, 'odom'); odom.child_frame_id = 'base_link'
        odom.pose.pose.orientation.w = 1.; pub_wheel.publish(odom); pub_odom.publish(odom)
        tf = TFMessage()
        for t in [now-50000000, now]:
            m = TransformStamped(); stamp(m.header, t, 'odom'); m.child_frame_id = 'base_link'
            m.transform.rotation.w = 1.; tf.transforms.append(m)
        pub_tf.publish(tf)
    def sensors():
        now = fixture.get_clock().now().nanoseconds
        image = bridge.cv2_to_imgmsg(array, 'bgr8'); stamp(image.header, now-20000000, 'camera_front')
        cloud = PointCloud2(); stamp(cloud.header, now-10000000, 'rslidar')
        cloud.height = 1; cloud.width = 1; cloud.point_step = 16; cloud.row_step = 16; cloud.data = bytes(16)
        pub_image.publish(image); pub_scan.publish(cloud)
    timers = [fixture.create_timer(.02, motion), fixture.create_timer(.1, sensors)]
    try:
        end = time.monotonic()+6
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=.05)
        assert len(received['image']) >= 10, {k:len(v) for k,v in received.items()}
        info = {stamp_ns(x): x for x in received['info']}
        clouds = {x.stamp.sec*10**9+x.stamp.nanosec for x in received['cloud']}
        matched = 0
        for header in received['image']:
            ns = header.stamp.sec*10**9+header.stamp.nanosec
            if ns in info and ns+10000000 in clouds:
                assert info[ns].header == header and all(d == 0 for d in info[ns].d)
                matched += 1
        assert matched >= 10
        assert any(x['ready_for_mapping'] for x in received['status'])
        assert sync.processing_failed == 0 and sync.invalid == [0,0]
        print('PASS DDS synthetic 10Hz image/lidar plus motion/TF: %d intact timestamp/calibration sets; ready_for_mapping became true' % matched)
    finally:
        for timer in timers:
            timer.cancel()
        executor.remove_node(sync); executor.remove_node(fixture)
        sync.destroy_node(); fixture.destroy_node(); executor.shutdown(); rclpy.shutdown()


if __name__ == '__main__':
    main()
