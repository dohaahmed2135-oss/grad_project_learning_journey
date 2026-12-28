import time
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

PICKUP = (-3.83, -1.01, 1.0)
DROPOFF = (4.07, 5.82, 1.0)
HOME = (4.83, -6.02, 1.0)
WAIT_SECONDS = 5
MAX_RETRIES = 2


def make_pose(nav, x, y, w):
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.w = w
    return pose


def go(nav, target, name):
    for attempt in range(1, MAX_RETRIES + 2):
        print(f"Going to {name}, attempt {attempt}")
        nav.goToPose(make_pose(nav, *target))
        while not nav.isTaskComplete():
            time.sleep(0.5)
        if nav.getResult() == TaskResult.SUCCEEDED:
            print(f"Reached {name}")
            return True
        print(f"Failed to reach {name}")
    return False


def wait(label):
    print(f"{label}: waiting {WAIT_SECONDS} seconds")
    time.sleep(WAIT_SECONDS)


def main():
    rclpy.init()
    nav = BasicNavigator()
    nav.waitUntilNav2Active()

    state = "GO_TO_PICKUP"
    while state not in ("DONE", "FAILED"):
        print(f"STATE: {state}")
        if state == "GO_TO_PICKUP":
            state = "WAIT_FOR_LOAD" if go(nav, PICKUP, "pickup") else "RETURN_HOME"
        elif state == "WAIT_FOR_LOAD":
            wait("Loading package")
            state = "GO_TO_DROPOFF"
        elif state == "GO_TO_DROPOFF":
            state = "WAIT_FOR_UNLOAD" if go(nav, DROPOFF, "dropoff") else "RETURN_HOME"
        elif state == "WAIT_FOR_UNLOAD":
            wait("Unloading package")
            state = "RETURN_HOME"
        elif state == "RETURN_HOME":
            state = "DONE" if go(nav, HOME, "home") else "FAILED"

    print(f"Finished: {state}")
    nav.lifecycleShutdown()
    rclpy.shutdown()


main()