
import argparse
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Int32
import tf2_ros


DEFAULT_FILE = os.path.expanduser(
    "~/ros2_ws/src/sam_bot_description/config/waypoints.yaml"
)


def yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def fnum(v):
    """Format float compactly: -6.6, 0.0, 22.47."""
    v = round(float(v), 3)
    if v == 0.0:
        return "0.0"
    s = f"{v:.3f}".rstrip("0")
    if s.endswith("."):
        s += "0"
    return s


def dump_yaml(data):
    """Write the exact flow-style schema requested."""
    lines = []

    # floors
    lines.append("floors:")
    for fl in sorted(data.get("floors", {})):
        v = data["floors"][fl]
        lines.append(f"  {fl}: {{map: {v['map']}}}")

    # elevators
    lines.append("elevators:")
    for name in sorted(data.get("elevators", {})):
        lines.append(f"  {name}:")
        fls = data["elevators"][name]
        for fl in sorted(fls):
            lines.append(f"    {fl}:")
            v = fls[fl]
            if "approach" in v:
                a = v["approach"]
                lines.append(
                    f"      approach: {{x: {fnum(a['x'])}, y: {fnum(a['y'])}, yaw: {fnum(a.get('yaw', 0.0))}}}"
                )
            if "arrive" in v:
                a = v["arrive"]
                lines.append(
                    f"      arrive: {{x: {fnum(a['x'])}, y: {fnum(a['y'])}, yaw: {fnum(a.get('yaw', 0.0))}}}"
                )

    # waypoints
    lines.append("waypoints:")
    for name, v in data.get("waypoints", {}).items():
        lines.append(
            f"  {name}: {{floor: {int(v['floor'])}, x: {fnum(v['x'])}, y: {fnum(v['y'])}, yaw: {fnum(v.get('yaw', 0.0))}}}"
        )

    return "\n".join(lines) + "\n"


def default_data():
    return {
        "floors": {
            1: {"map": "floor1.yaml"},
            2: {"map": "floor2.yaml"},
        },
        "elevators": {},
        "waypoints": {},
    }


def load_existing(path):
    """Load existing YAML if present; otherwise return initialized schema."""
    if not os.path.isfile(path):
        return default_data()
    try:
        import yaml
        with open(path) as f:
            d = yaml.safe_load(f) or {}
    except Exception as e:
        print(f"[warn] failed to parse {path}: {e}; starting fresh")
        return default_data()

    out = default_data()
    out["floors"].update({int(k): v for k, v in (d.get("floors") or {}).items()})
    out["elevators"] = {
        e: {int(fl): v for fl, v in fls.items()}
        for e, fls in (d.get("elevators") or {}).items()
    }
    out["waypoints"] = dict(d.get("waypoints") or {})
    return out


def save_yaml(path, data):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w") as f:
        f.write(dump_yaml(data))
    print(f"wrote {path}")


class PoseReader(Node):
    def __init__(self, base_frame="base_link", map_frame="map"):
        super().__init__("savewaypoints_reader")
        self.base_frame = base_frame
        self.map_frame = map_frame
        self.floor = 1
        self.amcl_pose = None

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Int32, "/current_floor", self._floor_cb, qos)
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self._amcl_cb, 10
        )

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def _floor_cb(self, msg):
        self.floor = int(msg.data)

    def _amcl_cb(self, msg):
        p = msg.pose.pose
        self.amcl_pose = (
            p.position.x,
            p.position.y,
            yaw_from_quat(
                p.orientation.x,
                p.orientation.y,
                p.orientation.z,
                p.orientation.w,
            ),
        )

    def get_pose(self, timeout=5.0):
        # Prefer TF map -> base_link so yaw matches the robot body
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                tr = self.tf_buffer.lookup_transform(
                    self.map_frame, self.base_frame, rclpy.time.Time()
                )
                t = tr.transform.translation
                q = tr.transform.rotation
                return t.x, t.y, yaw_from_quat(q.x, q.y, q.z, q.w)
            except Exception:
                pass
            if self.amcl_pose is not None:
                return self.amcl_pose
        raise RuntimeError(
            f"no pose for {self.map_frame}->{self.base_frame} and no /amcl_pose"
        )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--file", default=DEFAULT_FILE)
    ap.add_argument("--map-frame", default="map")
    ap.add_argument("--base-frame", default="base_link")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("init")

    p_wp = sub.add_parser("waypoint")
    p_wp.add_argument("name")
    p_wp.add_argument("--floor", type=int, default=None)

    p_el = sub.add_parser("elevator")
    p_el.add_argument("name", help="elevator name, e.g. A or B")
    p_el.add_argument("--floor", type=int, default=None)
    p_el.add_argument("--both", action="store_true",
                      help="write the same arrive pose to floors 1 and 2")
    p_el.add_argument("--approach", action="store_true",
                      help="also store this pose as 'approach'")

    args = ap.parse_args()
    data = load_existing(args.file)

    if args.cmd == "init":
        save_yaml(args.file, data)
        return

    rclpy.init()
    node = PoseReader(base_frame=args.base_frame, map_frame=args.map_frame)
    x, y, yaw = node.get_pose()
    floor = args.floor if args.floor is not None else node.floor
    node.destroy_node()
    rclpy.shutdown()

    pose = {"x": round(x, 3), "y": round(y, 3), "yaw": round(yaw, 3)}

    if args.cmd == "waypoint":
        data["waypoints"][args.name] = {"floor": floor, **pose}
        print(f"waypoint {args.name} (floor {floor}) = {pose}")

    elif args.cmd == "elevator":
        e = data["elevators"].setdefault(args.name, {})
        floors = [1, 2] if args.both else [floor]
        for fl in floors:
            entry = e.setdefault(fl, {})
            entry["arrive"] = dict(pose)
            if args.approach:
                entry["approach"] = dict(pose)
        print(f"elevator {args.name} floors {floors} arrive = {pose}")

    save_yaml(args.file, data)


if __name__ == "__main__":
    main()