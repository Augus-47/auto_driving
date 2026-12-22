import copy
from pathlib import Path
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from ament_index_python.packages import get_package_share_directory
class CameraInfoPublisher(Node):
 def __init__(self, **kwargs):
  super().__init__('front_camera_info_publisher', **kwargs)
  default=str(Path(get_package_share_directory('multisensor_mapping'))/'config/front_camera.yaml')
  self.declare_parameter('calibration_file',default)
  with open(self.get_parameter('calibration_file').value) as f:self.calibration=yaml.safe_load(f)
  self.pub=self.create_publisher(CameraInfo,'camera_info',10)
  self.sub=self.create_subscription(Image,'image_raw',self.callback,qos_profile_sensor_data)
 def callback(self,img):
  y=self.calibration
  if (img.width,img.height)!=(y['image_width'],y['image_height']):
   self.get_logger().error('Image dimensions do not match calibration',throttle_duration_sec=5.0);return
  m=CameraInfo();m.header=copy.deepcopy(img.header);m.width=img.width;m.height=img.height;m.distortion_model=y['distortion_model']
  for field,key in [('k','camera_matrix'),('d','distortion_coefficients'),('r','rectification_matrix'),('p','projection_matrix')]:setattr(m,field,[float(v) for v in y[key]['data']])
  self.pub.publish(m)
def main(args=None):
 rclpy.init(args=args);n=CameraInfoPublisher()
 try:rclpy.spin(n)
 except KeyboardInterrupt:pass
 finally:n.destroy_node();rclpy.shutdown()
