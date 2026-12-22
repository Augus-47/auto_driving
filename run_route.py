#!/usr/bin/env python3
import math
import sys
import time
import yaml
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.signals import SignalHandlerOptions

def quat_from_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))

def main():
    if len(sys.argv) < 2:
        print("Usage: run_route.py /path/to/route.yaml")
        return

    with open(sys.argv[1], 'r') as f:
        data = yaml.safe_load(f)

    # Keep Python's Ctrl+C handler so the ROS context is usable for cancellation.
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGTERM)
    navigator = BasicNavigator()
    try:
        execute_route(navigator, data)
    except KeyboardInterrupt:
        print("\nInterrupted; requesting route cancellation...", flush=True)
        goal = navigator.goal_handle
        if goal is not None and goal.accepted and rclpy.ok():
            future = goal.cancel_goal_async()
            rclpy.spin_until_future_complete(navigator, future, timeout_sec=3.0)
            if future.done() and future.exception() is None and future.result().goals_canceling:
                result = navigator.result_future
                if result is not None:
                    rclpy.spin_until_future_complete(navigator, result, timeout_sec=3.0)
                if result is not None and result.done():
                    print("Route ended after cancellation request.", flush=True)
                else:
                    print("Cancellation accepted; route completion not yet confirmed.", flush=True)
            else:
                print("Cancellation not confirmed; check Nav2 task status.", flush=True)
    finally:
        navigator.destroy_node()
        rclpy.try_shutdown()


def execute_route(navigator, data):
    navigator.waitUntilNav2Active(navigator='bt_navigator', localizer='lidar_localization')

    goal_poses = []
    stamp = navigator.get_clock().now().to_msg()
    for wp in data['waypoints']:
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = stamp
        ps.pose.position.x = float(wp['x'])
        ps.pose.position.y = float(wp['y'])
        yaw = float(wp.get('yaw', 0.0))
        qx, qy, qz, qw = quat_from_yaw(yaw)
        ps.pose.orientation.x = qx
        ps.pose.orientation.y = qy
        ps.pose.orientation.z = qz
        ps.pose.orientation.w = qw
        goal_poses.append(ps)

    print(f"Sending {len(goal_poses)} waypoints...")
    if not navigator.followWaypoints(goal_poses):
        print("Route request was rejected; check Nav2 logs.", flush=True)
        return

    last_waypoint = None
    last_report = time.monotonic()
    while not navigator.isTaskComplete():
        fb = navigator.getFeedback()
        now = time.monotonic()
        if fb is not None:
            waypoint = fb.current_waypoint + 1
            if waypoint != last_waypoint:
                print(f"Executing waypoint: {waypoint}/{len(goal_poses)}", flush=True)
                last_waypoint = waypoint
                last_report = now
            elif now - last_report >= 10.0:
                print(f"Still waiting for waypoint: {waypoint}/{len(goal_poses)} (not yet reached)", flush=True)
                last_report = now
        elif now - last_report >= 10.0:
            print("Waiting for waypoint feedback...", flush=True)
            last_report = now

    result = navigator.getResult()
    response = navigator.result_future.result()
    missed = response.result.missed_waypoints if response is not None else []
    print("Result:", result)
    if missed:
        print("Failed/skipped waypoints:", ', '.join(str(i + 1) for i in missed), flush=True)
    if result == TaskResult.SUCCEEDED and not missed:
        print("Route succeeded.")
    else:
        print("Route finished with non-success (check Nav2 logs).")

if __name__ == '__main__':
    main()

