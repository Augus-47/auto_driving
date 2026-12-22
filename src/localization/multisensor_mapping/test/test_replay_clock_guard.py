"""A live IMU must not poison an offline filter before or after /clock starts."""
from types import SimpleNamespace
import time
import json
import rclpy
from rclpy.parameter import Parameter
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from multisensor_mapping.motion_inputs import MotionInputs
from multisensor_mapping.time_sync import TimeSync


class Sink:
    def __init__(self):
        self.values = []
    def publish(self, message):
        self.values.append(message)


def main():
    rclpy.init()
    motion = MotionInputs(parameter_overrides=[Parameter('use_sim_time', value=True)])
    sync = TimeSync(parameter_overrides=[Parameter('use_sim_time', value=True)])
    original_motion, original_sync = motion.get_clock, sync.get_clock
    now = [0]
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=now[0]))
    motion.get_clock = lambda: clock
    sync.get_clock = lambda: clock
    motion.imu_pub = Sink(); motion.wheel_pub = Sink()
    imu = Imu(); imu.header.frame_id = 'imu_link'; imu.angular_velocity.z = .2
    wheel = Odometry(); wheel.header.frame_id = 'odom'; wheel.child_frame_id = 'base_link'; wheel.twist.twist.linear.x = .3
    try:
        for stamp in [1000, 1000]:
            imu.header.stamp.sec = wheel.header.stamp.sec = stamp
            motion.imu_callback(imu); motion.wheel_callback(wheel)
            sync.observe_motion(imu, 'imu')
            now[0] = 100000000000  # playback clock starts at 100s, live sensor is at 1000s
        assert not motion.imu_pub.values and not motion.wheel_pub.values
        assert sync.motion['imu'] is None
        assert sync.motion_clock_rejections['imu'] == 2
        imu.header.stamp.sec = wheel.header.stamp.sec = 100
        motion.imu_callback(imu); motion.wheel_callback(wheel); sync.observe_motion(imu, 'imu')
        assert len(motion.imu_pub.values) == len(motion.wheel_pub.values) == 1
        assert motion.imu_pub.values[-1].angular_velocity.z == .2
        assert sync.motion['imu'] == 100000000000
        imu.header.stamp.sec = 1000
        motion.imu_callback(imu); sync.observe_motion(imu, 'imu')
        assert len(motion.imu_pub.values) == 1 and sync.motion['imu'] == 100000000000
        imu.header.stamp.sec = 100; imu.header.stamp.nanosec = 100000000
        now[0] = 100200000000
        motion.imu_callback(imu); sync.observe_motion(imu, 'imu')
        assert len(motion.imu_pub.values) == 2 and sync.motion['imu'] == 100100000000
        assert motion.clock_rejections == {'wheel': 2, 'imu': 3}
        # Slow playback is judged on virtual time, not the wall-clock wait between samples.
        sync.status_pub = Sink()
        sync.latest = [100100000000,100120000000]
        sync.arrivals = [time.monotonic()-10,time.monotonic()-10]
        sync.motion = dict.fromkeys(sync.motion,100100000000)
        sync.sensor_frames = {'image':'camera_front','lidar':'rslidar','imu':'imu_link'}
        sync.static_parents = dict.fromkeys(sync.sensor_frames.values(),'base_link')
        sync.tf_stamps.extend([100000000000,100200000000])
        sync.last_pair = now[0]; sync.last_pair_stamps = tuple(sync.latest)
        sync.report()
        assert json.loads(sync.status_pub.values[-1].data)['ready_for_mapping']
        now[0] = 100800000000; sync.report()
        assert not json.loads(sync.status_pub.values[-1].data)['ready_for_mapping']
        print('PASS pre-clock/future sensor rejection, subsequent valid IMU acceptance, and protection against timestamp-history poisoning')
    finally:
        motion.get_clock = original_motion; sync.get_clock = original_sync
        sync.destroy_node(); motion.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
