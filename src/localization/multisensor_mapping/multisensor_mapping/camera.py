"""Front camera: continuously drain V4L2, retain only the newest requested frame."""
import math
import os
from pathlib import Path
import sys
import threading
import time
import cv2
import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError


class LatestFrame:
    """One capture owner, one stored frame; never wait behind a queue of old frames."""
    def __init__(self, cap, period, now):
        self.cap, self.period, self.now = cap, period, now
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.value = None
        self.sequence = self.grabbed = self.failures = 0
        self.thread = threading.Thread(target=self.capture, name='camera_capture', daemon=True)
        self.thread.start()

    def capture(self):
        next_store = None
        try:
            while not self.stop.is_set():
                ok = self.cap.grab()
                if self.stop.is_set():
                    break
                capture_time = self.now()
                monotonic = time.monotonic()
                if not ok:
                    self.failures += 1
                    self.stop.wait(.05)
                    continue
                self.grabbed += 1
                if next_store is None:
                    next_store = monotonic
                if monotonic < next_store:
                    continue
                ok, frame = self.cap.retrieve()
                if not ok or frame is None:
                    self.failures += 1
                    continue
                with self.lock:
                    self.sequence += 1
                    self.value = (self.sequence, capture_time, monotonic, frame.copy())
                next_store += (math.floor(max(0, monotonic-next_store)/self.period)+1)*self.period
        finally:
            self.cap.release()

    def latest(self):
        with self.lock:
            return self.value

    def close(self):
        self.stop.set()
        self.thread.join(timeout=3.0)
        return not self.thread.is_alive()


class SimpleCameraPublisher(Node):
    def __init__(self, name, timer_period, frame_id='camera_link'):
        super().__init__(name)
        self.declare_parameter('device_index', 1)
        self.declare_parameter('frame_id', frame_id)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.cap = cv2.VideoCapture(int(self.get_parameter('device_index').value))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        buffered = self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            self.cap.release()
            raise RuntimeError('Camera could not be opened')
        actual = (self.cap.get(cv2.CAP_PROP_FRAME_WIDTH), self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT),
                  self.cap.get(cv2.CAP_PROP_FPS))
        self.cv_bridge = CvBridge()
        self.publisher_ = self.create_publisher(Image, 'image_raw', 2)
        self.capture = LatestFrame(self.cap, timer_period, lambda: self.get_clock().now().to_msg())
        self.last_sequence = self.published = self.skipped = 0
        # Capture selects the requested output rate; short polling adds at most 10 ms.
        self.timer = self.create_timer(min(.01, timer_period/4), self.timer_callback)
        self.stat_start = time.monotonic()
        self.stat_count = 0
        self.get_logger().info('Camera %dx%d, device %.1fHz, output %.1fHz, buffer-size request accepted=%s; timestamps are host dequeue times, not exposure timestamps' %
                              (*actual, 1/timer_period, buffered))

    def timer_callback(self):
        latest = self.capture.latest()
        if latest is None:
            self.get_logger().warning('Waiting for camera frame', throttle_duration_sec=2.0)
            return
        sequence, capture_time, monotonic, frame = latest
        if sequence == self.last_sequence:
            return
        self.skipped += max(0, sequence-self.last_sequence-1)
        self.last_sequence = sequence
        if time.monotonic()-monotonic > .5:
            self.get_logger().warning('Stale captured frame rejected', throttle_duration_sec=2.0)
            return
        try:
            if frame.ndim == 3 and frame.shape[2] == 2:
                frame = cv2.cvtColor(frame, cv2.COLOR_YUV2BGR_UYVY)
            elif frame.ndim == 2:
                frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
            msg = self.cv_bridge.cv2_to_imgmsg(frame, 'bgr8')
            msg.header.stamp = capture_time
            msg.header.frame_id = self.frame_id
            self.publisher_.publish(msg)
            self.published += 1
            self.stat_count += 1
        except (cv2.error, ValueError, CvBridgeError) as exc:
            self.get_logger().error('Camera conversion failed: '+str(exc), throttle_duration_sec=2.0)
        elapsed = time.monotonic()-self.stat_start
        if elapsed >= 5:
            self.get_logger().info('Output %.1fHz; skipped newest-frame replacements=%d; capture failures=%d' %
                                   (self.stat_count/elapsed, self.skipped, self.capture.failures))
            self.stat_start, self.stat_count = time.monotonic(), 0

    def destroy_node(self):
        self.timer.cancel()
        if not self.capture.close():
            self.get_logger().warning('Camera read is still blocked; capture thread will exit when the device returns')
        super().destroy_node()


def main(args=None, frame_id='camera_link'):
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit() or int(proc.name) == os.getpid():
            continue
        try:
            argv = (proc/'cmdline').read_bytes().split(b'\0')
        except OSError:
            continue
        if any(a.endswith(b'/camera_driver/camera_pub_node') or a.endswith(b'/multisensor_mapping/front_camera') for a in argv):
            raise RuntimeError('Another camera publisher is running (PID '+proc.name+')')
    argv = remove_ros_args(args=sys.argv if args is None else [sys.argv[0]]+args)
    fps = float(argv[1]) if len(argv) > 1 else 30.0
    if not math.isfinite(fps) or not 0 < fps <= 60:
        raise ValueError('Camera output rate must be in (0,60] Hz')
    rclpy.init(args=args)
    node = SimpleCameraPublisher('camera_publisher', 1/fps, frame_id)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main_front(args=None):
    main(args=args, frame_id='camera_front')


if __name__ == '__main__':
    main()

