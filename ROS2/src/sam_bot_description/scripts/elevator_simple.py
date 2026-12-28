
import importlib
import math
import os
import threading
import time
from pathlib import Path

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node as RosNode
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Int32
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.srv import LoadMap, ClearEntireCostmap


for v in (13, 12, 11, 10):
    try:
        GzNode = importlib.import_module(f"gz.transport{v}").Node
        break
    except ImportError:
        continue
else:
    raise SystemExit("gz.transport python bindings not found")

for v in (10, 9, 11, 8):
    try:
        importlib.import_module(f"gz.msgs{v}.pose_v_pb2")
        MSGS = v
        break
    except ImportError:
        continue
else:
    raise SystemExit("gz.msgs python bindings not found")

PoseV = importlib.import_module(f"gz.msgs{MSGS}.pose_v_pb2").Pose_V
Pose = importlib.import_module(f"gz.msgs{MSGS}.pose_pb2").Pose
Boolean = importlib.import_module(f"gz.msgs{MSGS}.boolean_pb2").Boolean


WORLD = os.environ.get("WORLD", "hospital_world")
ROBOT_NAME = os.environ.get("ROBOT", "")
OFFSET_X = float(os.environ.get("OFFSET_X", "50.0"))

MAPS_DIR = Path(os.environ.get(
    "MAPS_DIR",
    str(Path(__file__).resolve().parent.parent / "maps"),
))


TELEPORT_YAW = float(os.environ.get("TELEPORT_YAW", str(-math.pi / 2)))


CABINS = [
    dict(cx=-1.49587, y0=19.75, y1=20.9, half_w=0.65),  # ci=0: left  (A)
    dict(cx= 1.54070, y0=19.75, y1=20.9, half_w=0.65),  # ci=1: right (B)
]


CABIN_MAP = [
    dict(xy=(-6.75, -0.93), yaw=math.pi),   # ci=0 -> Elevator A (facing into cabin)
    dict(xy=(-6.41,  2.12), yaw=math.pi),   # ci=1 -> Elevator B (facing into cabin)
    ] 


_INIT_YAW_ENV = os.environ.get("INITIAL_POSE_YAW", "")
INITIAL_POSE_YAW_OVERRIDE = float(_INIT_YAW_ENV) if _INIT_YAW_ENV else None


ELEVATOR_ZONE = dict(x_min=-3.5, x_max=3.5, y_min=17.0, y_max=22.0)

SLIDE_DIST = 1.5
OPEN_DIST = 4.0
CLOSE_DIST = 4.5

PUBLISH_INITIAL_POSE = True
INITIAL_POSE_BACKDATE = 0.3   # seconds in the past (sim time)

REARM_COOLDOWN = 3.0
FLOOR_ANNOUNCE_DELAY = 1.0


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def slid(closed, sign):
    return (closed[0] + sign * SLIDE_DIST, closed[1], closed[2])


DOORS = [
    # Floor 1
    dict(name="aws_robomaker_hospital_elevator_01_door_1",
         closed=(-1.51, 19.35, 0.19),
         open=slid((-1.51, 19.35, 0.19), -1)),
    dict(name="aws_robomaker_hospital_elevator_01_door_2",
         closed=(1.52843, 19.3627, 0.19),
         open=slid((1.52843, 19.3627, 0.19), +1)),
    # Floor 2
    dict(name="floor_1_aws_robomaker_hospital_elevator_01_door_1",
         closed=(-1.51 + OFFSET_X, 19.35, 0.19),
         open=slid((-1.51 + OFFSET_X, 19.35, 0.19), -1)),
    dict(name="floor_1_aws_robomaker_hospital_elevator_01_door_2",
         closed=(1.52843 + OFFSET_X, 19.3627, 0.19),
         open=slid((1.52843 + OFFSET_X, 19.3627, 0.19), +1)),
]


def in_cabin(x, y, ci):
    c = CABINS[ci]
    for cx in (c["cx"], c["cx"] + OFFSET_X):
        if abs(x - cx) <= c["half_w"] and c["y0"] <= y <= c["y1"]:
            return True
    return False


def in_elevator_zone(x, y):
    for dx in (0.0, OFFSET_X):
        if (ELEVATOR_ZONE["x_min"] + dx <= x <= ELEVATOR_ZONE["x_max"] + dx
                and ELEVATOR_ZONE["y_min"] <= y <= ELEVATOR_ZONE["y_max"]):
            return True
    return False


class Elevator(RosNode):
    def __init__(self):
        super().__init__(
            "elevator_simple",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.robot = ROBOT_NAME or None
        if self.robot is None:
            self.get_logger().warn(
                "ROBOT env var not set: guessing the robot from model names. "
                "Set ROBOT=sam_bot to be safe.")

        self.lock = threading.Lock()
        self.x = self.y = self.z = 0.0
        self.last_pose_time = 0.0
        self.armed = True
        self.rearm_after = 0.0
        self.current_floor = 1
        self.floor_known = False
        self.floor_ready = True
        self.floor_publish_at = 0.0
        self.last_cabin = 0
        self.door_open = {d["name"]: False for d in DOORS}

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.floor_pub = self.create_publisher(Int32, "/current_floor", qos)
        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10)
        self.load_map = self.create_client(LoadMap, "/map_server/load_map")
        self.load_keepout = self.create_client(
            LoadMap, "/keepout_filter_mask_server/load_map")
        self.clear_global = self.create_client(
            ClearEntireCostmap,
            "/global_costmap/clear_entirely_global_costmap")
        self.clear_local = self.create_client(
            ClearEntireCostmap,
            "/local_costmap/clear_entirely_local_costmap")

        self.gz = GzNode()
        self.gz.subscribe(PoseV, f"/world/{WORLD}/pose/info", self._on_pose)

        self.create_timer(0.05, self._tick)
        self.create_timer(2.0, self.publish_floor)
        self.get_logger().info(
            f"ready: world={WORLD} robot={self.robot or 'auto'} "
            f"offset_x={OFFSET_X} teleport_yaw={TELEPORT_YAW:.3f} maps_dir={MAPS_DIR}")

  
    def _on_pose(self, msg):
        for p in msg.pose:
            n = p.name
            if not n:
                continue
            if self.robot is None:
                if any(k in n.lower() for k in ("robot", "turtlebot", "sam_bot", "bot")):
                    self.robot = n
                    self.get_logger().info(f"robot = {n}")
                else:
                    continue
            if n == self.robot:
                with self.lock:
                    self.x, self.y, self.z = p.position.x, p.position.y, p.position.z
                    self.last_pose_time = time.time()
                    if not self.floor_known:
                        self.current_floor = 2 if p.position.x > OFFSET_X / 2 else 1
                        self.floor_known = True
                        self.get_logger().info(
                            f"starting on floor {self.current_floor}")

    def set_pose(self, name, x, y, z, yaw=0.0):
        req = Pose()
        req.name = name
        req.position.x, req.position.y, req.position.z = x, y, z
        qx, qy, qz, qw = yaw_to_quat(yaw)
        req.orientation.x = qx
        req.orientation.y = qy
        req.orientation.z = qz
        req.orientation.w = qw
        self.gz.request(f"/world/{WORLD}/set_pose", req, Pose, Boolean, 2000)


    def update_doors(self, x, y):
        for d in DOORS:
            dist = ((x - d["closed"][0]) ** 2 + (y - d["closed"][1]) ** 2) ** 0.5
            was_open = self.door_open[d["name"]]
            if not was_open and dist < OPEN_DIST:
                self.set_pose(d["name"], *d["open"], yaw=0.0)
                self.door_open[d["name"]] = True
                self.get_logger().info(f"door open  {d['name']} dist={dist:.2f}")
            elif was_open and dist > CLOSE_DIST:
                self.set_pose(d["name"], *d["closed"], yaw=0.0)
                self.door_open[d["name"]] = False
                self.get_logger().info(f"door close {d['name']}")


    def _schedule_floor(self, delay):
        self.floor_ready = False
        self.floor_publish_at = time.time() + delay

    def publish_floor(self):
        if not self.floor_ready:
            if time.time() < self.floor_publish_at:
                return
            self.floor_ready = True
        self.floor_pub.publish(Int32(data=int(self.current_floor)))

    def switch_map(self, new_floor):
        yaml = MAPS_DIR / f"floor{new_floor}.yaml"
        if not yaml.exists():
            self.get_logger().warn(f"map not found: {yaml}")
            self._schedule_floor(0.2)
            return
        if not self.load_map.service_is_ready():
            self.get_logger().warn("/map_server/load_map not available")
            self._schedule_floor(0.2)
            return
        self.get_logger().info(f"loading {yaml}")
        req = LoadMap.Request()
        req.map_url = str(yaml)
        self.load_map.call_async(req).add_done_callback(self._after_load)

    def _after_load(self, fut):
        try:
            res = fut.result()
            if res.result != LoadMap.Response.RESULT_SUCCESS:
                self.get_logger().error(f"load_map failed, code {res.result}")
        except Exception as e:
            self.get_logger().error(f"load_map call failed: {e}")

        ko = MAPS_DIR / f"floor{self.current_floor}_keepout.yaml"
        if ko.exists() and self.load_keepout.service_is_ready():
            req = LoadMap.Request()
            req.map_url = str(ko)
            self.load_keepout.call_async(req).add_done_callback(self._finish_switch)
        else:
            self.get_logger().warn(f"keepout mask not loaded: {ko}")
            self._finish_switch(None)

    def _finish_switch(self, fut):
        if fut is not None:
            try:
                if fut.result().result != LoadMap.Response.RESULT_SUCCESS:
                    self.get_logger().error("keepout load_map failed")
            except Exception as e:
                self.get_logger().error(f"keepout load_map call failed: {e}")

        for cli in (self.clear_global, self.clear_local):
            if cli.service_is_ready():
                cli.call_async(ClearEntireCostmap.Request())

        if PUBLISH_INITIAL_POSE:
            self._publish_initial_pose()

        self._schedule_floor(FLOOR_ANNOUNCE_DELAY)
        self.get_logger().info(
            f"floor {self.current_floor} maps switched; "
            f"announcing in {FLOOR_ANNOUNCE_DELAY:.1f}s")

    def _publish_initial_pose(self):
        cm = CABIN_MAP[self.last_cabin]
        x, y = cm["xy"]
        yaw = cm["yaw"] if INITIAL_POSE_YAW_OVERRIDE is None else INITIAL_POSE_YAW_OVERRIDE

        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"

        now = self.get_clock().now()
        if now.nanoseconds > int(INITIAL_POSE_BACKDATE * 1e9):
            m.header.stamp = (now - Duration(seconds=INITIAL_POSE_BACKDATE)).to_msg()
        else:
            m.header.stamp = now.to_msg()

        m.pose.pose.position.x = x
        m.pose.pose.position.y = y
        qx, qy, qz, qw = yaw_to_quat(yaw)
        m.pose.pose.orientation.x = qx
        m.pose.pose.orientation.y = qy
        m.pose.pose.orientation.z = qz
        m.pose.pose.orientation.w = qw
        m.pose.covariance[0] = m.pose.covariance[7] = 0.25
        m.pose.covariance[35] = 0.07

        self.pose_pub.publish(m)
        self.get_logger().info(
            f"initialpose cabin={self.last_cabin} -> ({x:.2f}, {y:.2f}, yaw={yaw:.2f})")

    # ---------- teleport ----------
    def teleport(self, x, y, z, ci):
        dx = OFFSET_X if x < OFFSET_X / 2 else -OFFSET_X
        new_floor = 1 if dx < 0 else 2

        self.last_cabin = ci
        self.set_pose(self.robot, x + dx, y, z, yaw=TELEPORT_YAW)
        self.current_floor = new_floor

        self._schedule_floor(9999.0)
        self.get_logger().info(
            f"ride: floor -> {new_floor} cabin={ci} x={x + dx:.2f} yaw={TELEPORT_YAW:.2f}")
        self.switch_map(new_floor)

 
    def _tick(self):
        if not self.floor_ready and time.time() >= self.floor_publish_at:
            self.floor_ready = True
            self.publish_floor()

        with self.lock:
            x, y, z, t = self.x, self.y, self.z, self.last_pose_time
        if not self.robot or time.time() - t > 5:
            return

        self.update_doors(x, y)

        inside = any(in_cabin(x, y, i) for i in range(len(CABINS)))

        if not self.armed:
            if (time.time() >= self.rearm_after
                    and not inside
                    and not in_elevator_zone(x, y)):
                self.armed = True
                self.get_logger().info("armed: left elevator zone")
            return

        if inside:
            for i in range(len(CABINS)):
                if in_cabin(x, y, i):
                    self.teleport(x, y, z, i)
                    self.armed = False
                    self.rearm_after = time.time() + REARM_COOLDOWN
                    break


def main():
    rclpy.init()
    node = Elevator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
