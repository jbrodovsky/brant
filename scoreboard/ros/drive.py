"""Has Nav2 drive the robot of the example `rooms` of brant-route.

Nav2 runs as a program of its own, with the settings that it comes with, except for those in `for_this_robot`. So this
is a script by itself, which the rest of the package starts but never imports. It needs the Python of ROS 2 with Nav2
installed.

    rooms simulate <course> <out> python3 drive.py

It isn't a bridge between Brant and ROS 2. It passes on the few lines of text that
`crates/brant-route/examples/rooms/talk.rs` describes, for this comparison only, and writes `cost.json` and
`nav2_params.yaml` beside the other results.
"""

import contextlib
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from functools import partial
from pathlib import Path

import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

RADIUS_M, LIDAR_UP_M = 0.12, 0.17
"""The robot of brant-world."""
FASTEST, TURNS = 0.5, 1.0
"""In m/s and rad/s, as in Brant's `GuideConfig::new`."""
NEAR_M = 0.05
"""The robot is at a goal when it is this near, as with Brant. Which way it points doesn't matter."""
RANGES_M = (0.15, 12.0)
START = (1.0, 5.5, 0.0)
"""Where the robot begins, east and north, and which way it points, counted from east to the left."""
TICKS = os.sysconf("SC_CLK_TCK")


def for_this_robot(settings: dict) -> dict:
    """Changes what Nav2 comes with to this robot: its size, its limits, its start, and what counts as being there."""

    def of(*names: str) -> dict:
        part = settings
        for name in names:
            part = part[name]
        return part

    of("amcl", "ros__parameters").update(
        set_initial_pose=True, initial_pose={"x": START[0], "y": START[1], "z": 0.0, "yaw": START[2]}
    )
    for costmap in ("local_costmap", "global_costmap"):
        of(costmap, costmap, "ros__parameters")["robot_radius"] = RADIUS_M
    controller = of("controller_server", "ros__parameters")
    controller["general_goal_checker"].update(xy_goal_tolerance=NEAR_M, yaw_goal_tolerance=math.tau)
    controller["FollowPath"].update(vx_max=FASTEST, wz_max=TURNS)
    of("velocity_smoother", "ros__parameters").update(
        max_velocity=[FASTEST, 0.0, TURNS], min_velocity=[-FASTEST, 0.0, -TURNS]
    )
    return settings


def stamp(microseconds: float) -> Time:
    """A time as ROS has it."""
    whole = round(microseconds)
    return Time(sec=whole // 10**6, nanosec=whole % 10**6 * 1000)


def transform(
    parent: str, child: str, at: float, pose: tuple[float, float, float], up: float = 0.0
) -> TransformStamped:
    """Where one frame is in another, in metres and radians."""
    message = TransformStamped()
    message.header.stamp, message.header.frame_id, message.child_frame_id = stamp(at), parent, child
    place, turn = message.transform.translation, message.transform.rotation
    place.x, place.y, place.z = pose[0], pose[1], up
    turn.z, turn.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
    return message


def say(line: str) -> None:
    """Tells the simulator something."""
    print(line, flush=True)


class Driver(Node):
    """Passes on what the simulator and Nav2 say to each other."""

    def __init__(self) -> None:
        super().__init__("rooms")
        kept = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.clock_out = self.create_publisher(Clock, "/clock", 10)
        self.scan_out = self.create_publisher(LaserScan, "/scan", 10)
        self.odometry_out = self.create_publisher(Odometry, "/odom", 10)
        self.tf_out = self.create_publisher(TFMessage, "/tf", 100)
        self.static_out = self.create_publisher(TFMessage, "/tf_static", kept)
        on_robot = [
            transform("base_footprint", "base_link", 0.0, (0.0, 0.0, 0.0)),
            transform("base_link", "base_scan", 0.0, (0.0, 0.0, 0.0), LIDAR_UP_M),
        ]
        self.static_out.publish(TFMessage(transforms=on_robot))
        self.create_subscription(
            Twist, "/cmd_vel", lambda speeds: say(f"speeds {speeds.linear.x} {speeds.angular.z}"), 10
        )
        self.create_subscription(TFMessage, "/tf", self.take_transform, 100)
        self.navigate = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.state = self.create_client(GetState, "/bt_navigator/get_state")
        self.is_found = False
        self.is_over = threading.Event()
        self.goals: list[tuple[float, float]] = []
        self.current = -1
        self.has_begun = threading.Event()

    def take_transform(self, message: TFMessage) -> None:
        """Notices when Nav2 knows where the robot is."""
        self.is_found = self.is_found or any(each.header.frame_id == "map" for each in message.transforms)

    def listen(self) -> None:
        """Takes what the simulator says, until it ends."""
        for line in sys.stdin:
            word, *numbers = line.split()
            getattr(self, f"take_{word}")(*map(float, numbers))
        self.is_over.set()

    def take_goal(self, x: float, y: float) -> None:
        """A goal for later."""
        self.goals.append((x, y))

    def take_clock(self, time: float) -> None:
        """The time now."""
        self.clock_out.publish(Clock(clock=stamp(time)))

    def take_wheels(self, time: float, x: float, y: float, heading: float, forward: float, turn: float) -> None:
        """Where the wheels alone have the robot."""
        there = transform("odom", "base_footprint", time, (x, y, heading))
        self.tf_out.publish(TFMessage(transforms=[there]))
        message = Odometry(header=there.header, child_frame_id="base_footprint")
        message.pose.pose.position.x, message.pose.pose.position.y = x, y
        message.pose.pose.orientation = there.transform.rotation
        message.twist.twist.linear.x, message.twist.twist.angular.z = forward, turn
        self.odometry_out.publish(message)

    def take_scan(self, time: float, first: float, step: float, between: float, *ranges: float) -> None:
        """A turn of the lidar. Its beams go to the right, and Nav2 gets them the usual way around."""
        last = first + step * (len(ranges) - 1)
        message = LaserScan(angle_min=last, angle_max=first, angle_increment=-step)
        message.header.stamp, message.header.frame_id = stamp(time + between * len(ranges)), "base_scan"
        message.scan_time = between * len(ranges) * 1e-6
        message.range_min, message.range_max = RANGES_M
        message.ranges = np.array(ranges[::-1], dtype=np.float32)
        self.scan_out.publish(message)

    def take_go(self, number: float) -> None:
        """Has Nav2 set out for a goal."""
        self.has_begun.set()
        self.current = int(number)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.position.y = self.goals[self.current]
        goal.pose.pose.orientation.w = 1.0
        self.navigate.send_goal_async(goal).add_done_callback(partial(self.take_answer, self.current))

    def take_answer(self, number: int, future) -> None:
        """Nav2 takes a goal, or not."""
        if future.result().accepted:
            future.result().get_result_async().add_done_callback(partial(self.take_result, number))
        elif number == self.current:
            say("gave-up")

    def take_result(self, number: int, future) -> None:
        """A drive is over. One to an earlier goal, which took too long, ends when the next begins and doesn't count."""
        if number == self.current:
            say("arrived" if future.result().status == GoalStatus.STATUS_SUCCEEDED else "gave-up")

    def get_ready(self) -> None:
        """Waits until Nav2 runs and knows where the robot is."""
        while not self.is_over.is_set():
            rclpy.spin_once(self, timeout_sec=0.2)
            if not (self.is_found and self.state.service_is_ready() and self.navigate.server_is_ready()):
                continue
            future = self.state.call_async(GetState.Request())
            rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
            if future.result() is not None and future.result().current_state.label == "active":
                say("ready")
                return


class Costs:
    """What the processes of Nav2 use, as Linux tells it. The launcher that starts them doesn't count."""

    def __init__(self, session: int) -> None:
        self.session = session
        self.before: dict[int, float] = {}
        self.now: dict[int, float] = {}
        self.memory: dict[int, float] = {}

    def look(self) -> None:
        """Reads all of them."""
        for folder in Path("/proc").glob("[0-9]*"):
            try:
                numbers = (folder / "stat").read_text().rsplit(")", 1)[1].split()
                if int(numbers[3]) != self.session or int(folder.name) == self.session:
                    continue
                self.now[int(folder.name)] = (int(numbers[11]) + int(numbers[12])) / TICKS
                status = (folder / "status").read_text()
                self.memory[int(folder.name)] = int(status.split("VmHWM:")[1].split()[0]) * 1.024e-3
            except (OSError, IndexError):
                continue

    def begin(self) -> None:
        """What was used until now doesn't count."""
        self.look()
        self.before = dict(self.now)

    def total(self) -> dict[str, float]:
        """The processor time since the beginning, and the most memory of each process, added up.

        That is more than they ever have at one time: their peaks come at different times, and what they
        share counts for each.
        """
        used = sum(time - self.before.get(process, 0.0) for process, time in self.now.items())
        return {"processor_s": used, "memory_mb": sum(self.memory.values())}


def start_nav2(out: Path) -> subprocess.Popen:
    """Starts Nav2 with its own launch file, in a session of its own."""
    share = Path(get_package_share_directory("nav2_bringup"))
    settings = for_this_robot(yaml.safe_load((share / "params/nav2_params.yaml").read_text()))
    (out / "nav2_params.yaml").write_text(yaml.safe_dump(settings))
    command = [
        "ros2",
        "launch",
        "nav2_bringup",
        "bringup_launch.py",
        "use_sim_time:=True",
        f"map:={out / 'map.yaml'}",
        f"params_file:={out / 'nav2_params.yaml'}",
    ]
    with (out / "nav2.log").open("w") as log:
        return subprocess.Popen(
            command, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
        )


def stop(process: subprocess.Popen) -> None:
    """Ends Nav2, and whatever of it is left."""
    process.send_signal(signal.SIGINT)
    with contextlib.suppress(subprocess.TimeoutExpired):
        process.wait(timeout=20)
    with contextlib.suppress(ProcessLookupError):
        os.killpg(process.pid, signal.SIGKILL)


def main() -> None:
    """Drives until the simulator ends."""
    out = Path(sys.argv[1]).resolve()
    rclpy.init()
    driver = Driver()
    nav2 = start_nav2(out)
    costs = Costs(nav2.pid)
    try:
        threading.Thread(target=driver.listen, daemon=True).start()
        driver.get_ready()
        last = 0.0
        while not driver.is_over.is_set():
            rclpy.spin_once(driver, timeout_sec=0.1)
            if driver.has_begun.is_set() and not costs.before:
                costs.begin()
            if time.monotonic() - last > 1.0:
                costs.look()
                last = time.monotonic()
        (out / "cost.json").write_text(json.dumps(costs.total()))
    finally:
        stop(nav2)


if __name__ == "__main__":
    main()
