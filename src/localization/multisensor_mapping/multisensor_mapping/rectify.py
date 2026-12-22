"""Rectify paired camera images and publish matching calibration headers."""
import copy
from pathlib import Path
import cv2
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge, CvBridgeError
from ament_index_python.packages import get_package_share_directory

class Rectification:
    def __init__(self, calibration_file):
        cv2.setNumThreads(1)
        with open(calibration_file) as f:
            y = yaml.safe_load(f)
        if y['distortion_model'] != 'plumb_bob':
            raise ValueError('This rectifier requires a plumb_bob calibration')
        self.size = (int(y['image_width']), int(y['image_height']))
        self.k = np.array(y['camera_matrix']['data'], dtype=np.float64).reshape(3, 3)
        self.d = np.array(y['distortion_coefficients']['data'], dtype=np.float64)
        self.r = np.array(y['rectification_matrix']['data'], dtype=np.float64).reshape(3, 3)
        self.p = np.array(y['projection_matrix']['data'], dtype=np.float64).reshape(3, 4)
        self.new_k = self.p[:, :3].copy()
        if not np.isfinite(self.new_k).all() or min(self.new_k[0,0], self.new_k[1,1]) <= 0:
            raise ValueError('Invalid rectified projection matrix')
        self.maps = cv2.initUndistortRectifyMap(self.k, self.d, self.r, self.new_k, self.size, cv2.CV_32FC1)
        self.bridge = CvBridge()
    def camera_info(self, header, rectified):
        m = CameraInfo(); m.header = copy.deepcopy(header)
        m.width, m.height = self.size
        m.distortion_model = 'plumb_bob'
        m.k = (self.new_k if rectified else self.k).reshape(-1).tolist()
        m.d = [0.0] * len(self.d) if rectified else self.d.tolist()
        m.r = (np.eye(3) if rectified else self.r).reshape(-1).tolist()
        m.p = self.p.reshape(-1).tolist()
        return m

    def process(self, image):
        if (image.width, image.height) != self.size:
            raise ValueError('Image size does not match calibration')
        raw = self.bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')
        result = cv2.remap(raw, self.maps[0], self.maps[1], interpolation=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
        out = self.bridge.cv2_to_imgmsg(result, encoding='bgr8')
        out.header = copy.deepcopy(image.header)
        return out, self.camera_info(image.header, False), self.camera_info(image.header, True)


class ImageRectifier(Node):
    """Standalone compatibility entry; sync.launch rectifies inside its paired worker."""
    def __init__(self, **kwargs):
        super().__init__('synced_image_rectifier', **kwargs)
        default = str(Path(get_package_share_directory('multisensor_mapping'))/'config/front_camera.yaml')
        self.declare_parameter('calibration_file', default)
        self.processor = Rectification(self.get_parameter('calibration_file').value)
        qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
        self.image_pub = self.create_publisher(Image, '/sync/img_rect', qos)
        self.info_pub = self.create_publisher(CameraInfo, '/sync/camera_info_rect', qos)
        self.raw_info_pub = self.create_publisher(CameraInfo, '/sync/camera_info', qos)
        self.sub = self.create_subscription(Image, '/sync/img', self.callback, qos)

    def callback(self, image):
        try:
            out, raw_info, rect_info = self.processor.process(image)
            self.raw_info_pub.publish(raw_info)
            self.info_pub.publish(rect_info)
            self.image_pub.publish(out)
        except (ValueError, cv2.error, CvBridgeError) as exc:
            self.get_logger().error('Rectification failed: '+str(exc), throttle_duration_sec=5.0)

def main(args=None):
    rclpy.init(args=args); node = ImageRectifier()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
