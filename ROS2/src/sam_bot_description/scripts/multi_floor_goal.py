
import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile
from action_msgs.msg import GoalStatus
from std_msgs.msg import Int32
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import tf2_ros

from waypoints import Waypoints

DEFAULT_YAML = '/home/tarek/ros2_ws/src/sam_bot_description/config/waypoints.yaml'


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class MultiFloorGoal(Node):
    def __init__(self):
        super().__init__('multi_floor_goal')
        self.current_floor = None
        # Volatile on purpose: the elevator republishes every 2 s.
        self.create_subscription(Int32, '/current_floor', self._floor_cb,
                                 QoSProfile(depth=1))
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def _floor_cb(self, msg):
        if msg.data != self.current_floor:
            self.current_floor = msg.data
            self.get_logger().info(f'current_floor={self.current_floor}')

    def wait_for_floor_msg(self, timeout=6.0):
        t0 = time.time()
        while self.current_floor is None and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.current_floor is not None

    def wait_floor(self, target, timeout=60.0):
        t0 = time.time()
        while self.current_floor != target and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.current_floor == target

    def robot_xy(self):
        """Robot (x, y) in the map frame, or None if TF isn't available."""
        for child in ('base_link', 'base_footprint'):
            try:
                t = self.tf_buffer.lookup_transform('map', child, rclpy.time.Time())
                return (t.transform.translation.x, t.transform.translation.y)
            except Exception:  # noqa: BLE001
                continue
        return None

    def send_goal(self, x, y, yaw=0.0, timeout=180.0, stop_when=None):
        """True if the goal succeeded, or if stop_when() became true (goal cancelled)."""
        if not self.nav_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('navigate_to_pose server not available')
            return False
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        q = yaw_to_quat(yaw)
        goal.pose.pose.orientation.z = q[2]
        goal.pose.pose.orientation.w = q[3]

        self.get_logger().info(
            f'goal ({x:.2f}, {y:.2f}, yaw {yaw:.2f}) on floor {self.current_floor}')
        fut = self.nav_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        handle = fut.result()
        if handle is None or not handle.accepted:
            self.get_logger().error('goal rejected')
            return False

        result_fut = handle.get_result_async()
        t0 = time.time()
        while rclpy.ok() and not result_fut.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if stop_when is not None and stop_when():
                handle.cancel_goal_async()
                return True
            if time.time() - t0 > timeout:
                handle.cancel_goal_async()
                self.get_logger().error('goal timed out, cancelled')
                return False
        status = result_fut.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error(f'goal ended with status {status}')
            return False
        return True

    def run_leg(self, leg, W):
        if leg['type'] == 'nav':
            self.get_logger().info(f"leg: go to {leg['label']} (floor {leg['floor']})")
            is_elevator_leg = str(leg.get('label', '')).startswith('elevator ')
            if is_elevator_leg:
                self.send_goal(
                    leg['x'], leg['y'], leg.get('yaw', 0.0),
                    stop_when=lambda: self.current_floor != leg['floor']
                )
                return True
            return self.send_goal(leg['x'], leg['y'], leg.get('yaw', 0.0))

        # switch leg
        if self.current_floor == leg['to']:
            time.sleep(1.0)
            return True

        cabin = W.elevators[leg['elevator']][leg['from']]['arrive']
        self.get_logger().info(
            f"leg: ride elevator {leg['elevator']} {leg['from']} -> {leg['to']}")
        self.send_goal(
            cabin['x'], cabin['y'], cabin.get('yaw', math.pi / 2),
            stop_when=lambda: self.current_floor == leg['to']
        )
        if not self.wait_floor(leg['to'], timeout=60.0):
            self.get_logger().error('floor did not change')
            return False
        time.sleep(1.0)
        return True

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dest', nargs='?', help='waypoint name')
    ap.add_argument('--waypoints', default=DEFAULT_YAML, help='waypoints.yaml path')
    ap.add_argument('--list', action='store_true', help='list waypoints and exit')
    ap.add_argument('--floor', type=int, choices=[1, 2], help='ad-hoc target floor')
    ap.add_argument('--x', type=float, default=0.0)
    ap.add_argument('--y', type=float, default=0.0)
    ap.add_argument('--yaw', type=float, default=0.0)
    args = ap.parse_args()

    W = Waypoints(args.waypoints)
    if args.list:
        for n, w in sorted(W.wp.items(), key=lambda kv: (kv[1]['floor'], kv[0])):
            print(f"floor {w['floor']}  {n:<20} x={w['x']:.2f} y={w['y']:.2f}")
        return 0

    dest = args.dest
    if dest is None:
        if args.floor is None:
            ap.error('give a waypoint name, or --floor/--x/--y')
        dest = '_adhoc'
        W.wp[dest] = {'floor': args.floor, 'x': args.x, 'y': args.y, 'yaw': args.yaw}
    elif dest not in W.wp:
        print(f'unknown waypoint "{dest}". Known: {", ".join(sorted(W.wp))}')
        return 2

    rclpy.init()
    node = MultiFloorGoal()
    rc = 1
    try:
        if not node.wait_for_floor_msg():
            node.get_logger().error(
                'no /current_floor received - is elevator_simple.py running?')
            return 1
        try:
            legs = W.plan(node.current_floor, node.robot_xy(), dest)
        except (KeyError, ValueError) as e:
            node.get_logger().error(f'cannot plan: {e}')
            return 1
        for leg in legs:
            if not node.run_leg(leg, W):
                node.get_logger().error('trip failed')
                return 1
        node.get_logger().info(f'arrived at {dest}')
        rc = 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())