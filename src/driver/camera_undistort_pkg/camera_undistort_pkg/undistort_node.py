import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import yaml
import numpy as np
import threading
import time
from rcl_interfaces.msg import ParameterDescriptor

# ================= 配置区 =================
CAMERA_CONFIG = {
    '0': {'name': 'right', 'yaml': '/home/nvidia/auto_driving/params/camera_params/right_camera.yaml'},
    '1': {'name': 'front', 'yaml': '/home/nvidia/auto_driving/params/camera_params/front_camera.yaml'},
    '2': {'name': 'rear',  'yaml': '/home/nvidia/auto_driving/params/camera_params/rear_camera.yaml'},
    '3': {'name': 'left',  'yaml': '/home/nvidia/auto_driving/params/camera_params/left_camera.yaml'}
}
# ==========================================

class MultiCameraUndistortNode(Node):
    def __init__(self):
        super().__init__('multi_camera_undistort_node')
        
        descriptor = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter('camera_id', 'all', descriptor)
        param_value = str(self.get_parameter('camera_id').value).lower()
        
        if param_value == '' or param_value == 'none':
            param_value = 'all'
            
        self.cv_bridge = CvBridge()
        self.cameras = {}
        
        if param_value == 'all':
            cams_to_start = ['0', '1', '2', '3']
            self.get_logger().info(">> 启动所有四个相机进行去畸变...")
        elif param_value in CAMERA_CONFIG:
            cams_to_start = [param_value]
            self.get_logger().info(f">> 启动单个相机 {param_value} ({CAMERA_CONFIG[param_value]['name']})...")
        else:
            self.get_logger().error("参数错误！")
            return

        for cam_id in cams_to_start:
            self.init_single_camera(cam_id)

    def init_single_camera(self, cam_id):
        config = CAMERA_CONFIG[cam_id]
        cam_name = config['name']
        yaml_path = config['yaml']
        
        cap = cv2.VideoCapture(int(cam_id), cv2.CAP_V4L2)
        if not cap.isOpened():
            cap = cv2.VideoCapture(int(cam_id))
            
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
        cap.set(cv2.CAP_PROP_FPS, 30)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1) 
        
        if not cap.isOpened():
            self.get_logger().error(f"[{cam_name}] 摄像头打开失败")
            return

        K, D, new_K = None, None, None
        map1, map2 = None, None
        
        try:
            with open(yaml_path, 'r') as f:
                calib_data = yaml.safe_load(f)
                K = np.array(calib_data['camera_matrix']['data'], dtype=np.float32).reshape(3, 3)
                D = np.array(calib_data['distortion_coefficients']['data'], dtype=np.float32)
                P = np.array(calib_data['projection_matrix']['data'], dtype=np.float32).reshape(3, 4)
                new_K = P[:, :3]
            
            map1, map2 = cv2.initUndistortRectifyMap(K, D, None, new_K, (1920, 1080), cv2.CV_16SC2)
            self.get_logger().info(f"[{cam_name}] YAML参数加载成功，去畸变映射表已生成")
        except Exception as e:
            self.get_logger().error(f"[{cam_name}] 读取 YAML 失败: {e}")

        pub = self.create_publisher(Image, f'/{cam_name}/image_rect', 10)
        
        self.cameras[cam_id] = {
            'cap': cap, 'map1': map1, 'map2': map2, 'pub': pub, 'name': cam_name, 'running': True
        }
        
        thread = threading.Thread(target=self.camera_loop, args=(cam_id,))
        thread.daemon = True
        thread.start()
        
        self.get_logger().info(f"[{cam_name}] 节点就绪，发布话题: /{cam_name}/image_rect")

    def camera_loop(self, cam_id):
        cam_data = self.cameras.get(cam_id)
        if not cam_data:
            return
            
        cap = cam_data['cap']
        map1 = cam_data['map1']
        map2 = cam_data['map2']
        name = cam_data['name']
        pub = cam_data['pub']
        
        # 🟢 帧率统计变量初始化
        frame_count = 0
        start_time = time.time()
        fail_count = 0
        
        while rclpy.ok() and cam_data['running']:
            ret, frame = cap.read()
            if not ret:
                fail_count += 1
                # 如果连续读不到图，打印警告（限流 2 秒一次）
                if fail_count % 50 == 0:
                    self.get_logger().warning(f"[{name}] 连续读取图像失败 ({fail_count}次)，检查带宽或设备是否被占用！")
                time.sleep(0.01)
                continue

            # 读取成功，重置失败计数
            fail_count = 0 

            try:
                # 格式转换
                if frame.ndim == 3 and frame.shape[2] == 2:
                    frame = cv2.cvtColor(frame, cv2.COLOR_YUV2BGR_UYVY)
                elif frame.ndim == 2:
                    frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)

                # 核心处理
                if map1 is not None and map2 is not None:
                    if frame.shape[1] != 1920 or frame.shape[0] != 1080:
                        frame = cv2.resize(frame, (1920, 1080), interpolation=cv2.INTER_NEAREST)
                    
                    frame = cv2.remap(frame, map1, map2, interpolation=cv2.INTER_LINEAR)

                img_msg = self.cv_bridge.cv2_to_imgmsg(frame, 'bgr8')
                img_msg.header.stamp = self.get_clock().now().to_msg()
                img_msg.header.frame_id = f"{name}_camera_link"
                pub.publish(img_msg)
                
                # 🟢 帧率统计与日志输出
                frame_count += 1
                current_time = time.time()
                elapsed_time = current_time - start_time
                
                # 每 5 秒打印一次该路相机的真实帧率
                if elapsed_time >= 5.0:
                    actual_fps = frame_count / elapsed_time
                    self.get_logger().info(f"[{name}] 实际运行帧率: {actual_fps:.1f} Hz")
                    frame_count = 0
                    start_time = current_time
                
            except Exception as e:
                self.get_logger().error(f"[{name}] 图像处理失败: {e}")

    def destroy_node(self):
        for cam_data in self.cameras.values():
            cam_data['running'] = False
            if cam_data['cap'].isOpened():
                cam_data['cap'].release()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = MultiCameraUndistortNode()
    try:
        from rclpy.executors import MultiThreadedExecutor
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()