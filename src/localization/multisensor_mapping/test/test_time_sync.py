import unittest
import rclpy
from sensor_msgs.msg import Image, PointCloud2
from multisensor_mapping.time_sync import TimeSync
from multisensor_mapping.camera_info import CameraInfoPublisher

class Sink:
    def __init__(self): self.messages=[]
    def publish(self,msg): self.messages.append(msg)

def message(typ,ns,frame):
    m=typ();m.header.stamp.sec=ns//1000000000;m.header.stamp.nanosec=ns%1000000000;m.header.frame_id=frame
    m.data=[1,2,3];return m

class TimingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):rclpy.init()
    @classmethod
    def tearDownClass(cls):rclpy.shutdown()
    def setUp(self):
        self.n=TimeSync();self.n.image_pub=Sink();self.n.cloud_pub=Sink()
    def tearDown(self):self.n.destroy_node()
    def pair(self,delta):
        a=message(Image,100000000000,'camera_front');b=message(PointCloud2,100000000000+delta,'rslidar')
        self.n.ingest(a,0);self.n.ingest(b,1);return a,b
    def test_within_bound_preserves_headers_and_payload(self):
        a,b=self.pair(49000000);self.assertEqual(self.n.pairs,1)
        self.assertIs(self.n.image_pub.messages[0],a);self.assertIs(self.n.cloud_pub.messages[0],b)
        self.assertEqual(self.n.cloud_pub.messages[0].header,b.header);self.assertEqual(list(a.data),[1,2,3])
    def test_outside_bound_not_published(self):
        self.pair(51000000);self.assertEqual(self.n.pairs,0)
    def test_invalid_zero_stamp_rejected(self):
        self.n.ingest(message(Image,0,'camera_front'),0);self.assertEqual(self.n.invalid[0],1);self.assertEqual(self.n.pairs,0)
    def test_queue_is_bounded(self):
        for i in range(50):self.n.ingest(message(Image,100000000000+i*100000000,'camera_front'),0)
        self.assertLessEqual(len(self.n.sync.queues[0]),20)
    def test_out_of_order_pair(self):
        self.n.ingest(message(Image,100100000000,'camera_front'),0)
        self.n.ingest(message(Image,100000000000,'camera_front'),0)
        self.n.ingest(message(PointCloud2,100010000000,'rslidar'),1)
        self.assertEqual(self.n.pairs,1);self.assertEqual(self.n.image_pub.messages[0].header.stamp.sec,100)
    def test_camera_info_copies_paired_header_and_rejects_wrong_size(self):
        a,b=self.pair(20000000);a.width=1920;a.height=1080
        info=CameraInfoPublisher();info.pub=Sink()
        try:
            info.callback(self.n.image_pub.messages[0]);self.assertEqual(len(info.pub.messages),1)
            self.assertEqual(info.pub.messages[0].header,a.header)
            a.width=1280;info.callback(a);self.assertEqual(len(info.pub.messages),1)
        finally:info.destroy_node()

if __name__=='__main__':unittest.main(verbosity=2)
