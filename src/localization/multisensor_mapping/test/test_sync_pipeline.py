"""Contract tests with synthetic messages; never open a physical camera."""
import threading
import time
from types import SimpleNamespace
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image, PointCloud2, Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from cv_bridge import CvBridge
from multisensor_mapping.camera import LatestFrame
from multisensor_mapping.time_sync import TimeSync, stamp_ns


def wait(predicate, timeout=4):
    end = time.monotonic()+timeout
    while not predicate():
        if time.monotonic() >= end:
            raise AssertionError('Timed out waiting for worker')
        time.sleep(.01)


class Sink:
    def __init__(self):
        self.values = []
    def publish(self, value):
        self.values.append(value)


class Camera:
    def __init__(self):
        self.grabs = self.retrieves = 0
        self.released = False
        self.buffer = np.zeros((2, 2), dtype=np.uint16)
    def grab(self):
        time.sleep(.002)
        self.grabs += 1
        return True
    def retrieve(self):
        self.retrieves += 1
        self.buffer.fill(self.grabs)
        return True, self.buffer
    def release(self):
        self.released = True


def test_camera():
    cap = Camera()
    latest = LatestFrame(cap, .03, lambda: cap.grabs)
    try:
        wait(lambda: cap.retrieves >= 3)
        first = latest.latest()
        first_pixel = int(first[3][0, 0])
        time.sleep(.12)
        last = latest.latest()
        assert cap.grabs > cap.retrieves*2
        assert last[1] == int(last[3][0, 0]) and last[1] > first[1]
        assert int(first[3][0, 0]) == first_pixel  # backend buffer reuse cannot alter old frames
        assert cap.grabs-last[1] < 30  # latest slot, not a FIFO of old frames
    finally:
        assert latest.close()
    assert cap.released


def test_sync():
    rclpy.init()
    node = TimeSync(parameter_overrides=[Parameter('use_sim_time', value=True), Parameter('max_input_age', value=2.0)])
    original_clock, original_parameter = node.get_clock, node.get_parameter
    now = [100050000000]
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=now[0]))
    sinks = {}
    for name in ['image_pub', 'rect_pub', 'info_pub', 'rect_info_pub', 'cloud_pub', 'status_pub']:
        sinks[name] = Sink(); setattr(node, name, sinks[name])
    bridge = CvBridge()
    array = np.full((1080, 1920, 3), 40, dtype=np.uint8)
    release = threading.Event()

    def image(stamp):
        m = bridge.cv2_to_imgmsg(array, 'bgr8'); m.header.frame_id = 'camera_front'
        ns = round(stamp*1e9); m.header.stamp.sec = ns//10**9; m.header.stamp.nanosec = ns%10**9
        return m

    def cloud(stamp):
        m = PointCloud2(); m.header.frame_id = 'rslidar'
        ns = round(stamp*1e9); m.header.stamp.sec = ns//10**9; m.header.stamp.nanosec = ns%10**9
        return m

    def pair(stamp):
        now[0] = round((stamp+.04)*1e9)
        i, c = image(stamp), cloud(stamp+.01)
        node.ingest(i, 0); node.ingest(c, 1)
        return i, c

    try:
        raw, scan = pair(100)
        wait(lambda: node.pairs == 1)
        assert sinks['image_pub'].values[-1] is raw
        assert sinks['cloud_pub'].values[-1] is scan
        for name in ['rect_pub', 'info_pub', 'rect_info_pub']:
            assert sinks[name].values[-1].header == raw.header
        assert all(v == 0 for v in sinks['rect_info_pub'].values[-1].d)
        node.ingest(image(100.1), 0); node.ingest(cloud(100.2), 1)
        time.sleep(.03)
        assert node.pairs == 1  # 100ms separation must not be paired

        node.get_parameter = lambda k: SimpleNamespace(value=False) if k == 'use_sim_time' else original_parameter(k)
        now[0] = round(100.21*1e9)
        node.ingest(image(0), 0); node.ingest(image(90), 0)
        node.ingest(image(101), 0); node.ingest(image(100.05), 0)
        assert node.invalid[0] == 1 and node.stale[0] == 2 and node.out_of_order[0] == 1
        node.get_parameter = original_parameter
        now[0] = 90000000000; node.check_clock(now[0])
        assert node.clock_resets == 1 and not any(node.sync.queues)
        bad = image(90.1); bad.width = 100
        node.ingest(bad, 0); node.ingest(cloud(90.11), 1)
        wait(lambda: node.processing_failed == 1)
        assert len(sinks['cloud_pub'].values) == 1  # bad image cannot leak an unmatched cloud

        process = node.processor.process
        entered = threading.Event()
        def blocked(m):
            entered.set(); assert release.wait(4)
            return process(m)
        node.processor.process = blocked
        pair(90.2); assert entered.wait(2)
        assert len(sinks['cloud_pub'].values) == 1  # lidar waits for its prepared image
        pair(90.3); pair(90.4); last, last_scan = pair(90.5)
        assert node.overwritten == 2
        release.set(); wait(lambda: node.pairs == 3)
        assert sinks['image_pub'].values[-1] is last and sinks['cloud_pub'].values[-1] is last_scan

        for name, cls in [('imu', Imu), ('wheel', Odometry), ('odom', Odometry)]:
            m = cls(); m.header.stamp.sec = 90; m.header.stamp.nanosec = 550000000
            m.header.frame_id = 'imu_link' if name == 'imu' else 'odom'
            node.observe_motion(m, name)
        static = TFMessage()
        for frame in ['camera_front', 'rslidar', 'imu_link']:
            t = TransformStamped(); t.header.frame_id = 'base_link'; t.child_frame_id = frame; static.transforms.append(t)
        node.observe_static(static)
        tf = TFMessage()
        for ns in [90400000000, 90560000000]:
            t = TransformStamped(); t.header.frame_id = 'odom'; t.child_frame_id = 'base_link'
            t.header.stamp.sec = ns//10**9; t.header.stamp.nanosec = ns%10**9; tf.transforms.append(t)
        node.observe_tf(tf); now[0] = 90560000000; node.report()
        import json
        assert json.loads(sinks['status_pub'].values[-1].data)['ready_for_mapping']
        parents = node.static_parents.copy(); node.static_parents.clear(); node.report()
        assert not json.loads(sinks['status_pub'].values[-1].data)['ready_for_mapping']
        node.static_parents = parents
        node.tf_stamps.clear(); node.report()
        assert not json.loads(sinks['status_pub'].values[-1].data)['ready_for_mapping']

        # A result prepared before a backward clock jump must never enter the new epoch.
        entered.clear(); release.clear(); previous = node.pairs
        pair(90.6); assert entered.wait(2)
        now[0] = 80000000000; node.check_clock(now[0]); release.set()
        time.sleep(.05); assert node.pairs == previous
        node.processor.process = process
        pair(80.1); wait(lambda: node.pairs == previous+1)
        assert stamp_ns(sinks['image_pub'].values[-1]) == 80100000000
    finally:
        release.set(); node.get_clock = original_clock; node.get_parameter = original_parameter
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    test_camera(); test_sync()
    print('PASS camera freshness, pairing bound, unchanged headers, matching calibration, stale/future/order checks, bounded worker, clock reset, motion/TF readiness')
