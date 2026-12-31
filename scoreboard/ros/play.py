"""Plays a recording to slam_toolbox, and writes where it had the robot.

slam_toolbox is under the LGPL and runs as a program of its own, with the settings that it comes with. So this is a
script by itself, which the rest of the package starts but never imports. It needs the Python of ROS 2 with slam_toolbox
installed.

    python3 play.py <folder with scans.csv and odometry.csv> <folder for the results> [--rate 1]

It writes `live.csv` and `final.csv`, as the example `recording` of brant-map does, and `cost.json`.
"""

import argparse
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

FORWARD_M, UP_M = 0.275, 0.252
"""Where the lidar is on the robot."""
BEAM_S = 1.7361111e-5
RANGES_M = (0.05, 30.0)
TICK_S = 0.01
"""Between two poses of the wheels, as on the robot itself."""
SETTLE_S = 12.0
"""How long the program may go on after the last scan. It shows its graph every 5 s."""


def stamp(seconds: float) -> Time:
    """A time as ROS has it."""
    nanoseconds = round(seconds * 1e6) * 1000
    return Time(sec=nanoseconds // 10**9, nanosec=nanoseconds % 10**9)


def seconds(time: Time) -> float:
    """A time from ROS."""
    return time.sec + time.nanosec * 1e-9


def yaw(rotation) -> float:
    """The heading in a quaternion."""
    return 2 * math.atan2(rotation.z, rotation.w)


def transform(
    parent: str, child: str, at: float, pose: tuple[float, float, float], up: float = 0.0
) -> TransformStamped:
    """Where one frame is in another, in metres and radians."""
    message = TransformStamped()
    message.header.stamp, message.header.frame_id, message.child_frame_id = stamp(at), parent, child
    message.transform.translation.x, message.transform.translation.y = float(pose[0]), float(pose[1])
    message.transform.translation.z = up
    message.transform.rotation.z, message.transform.rotation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
    return message


def at(time: float, odometry: np.ndarray) -> tuple[float, ...]:
    """Where the wheels had the robot at a time, on straight lines between two poses."""
    return tuple(float(np.interp(time, odometry[:, 0], odometry[:, column])) for column in (1, 2, 3))


def read_scans(path: Path) -> list[LaserScan]:
    """The scans as messages."""
    scans = []
    with path.open() as file:
        for line in file:
            numbers = np.fromstring(line, sep=",", dtype=np.float32)
            microseconds, first, step, count = (float(number) for number in line.split(",", 4)[:4])
            if count == 0:
                continue
            scan = LaserScan(angle_min=first, angle_increment=step, angle_max=first + step * (count - 1))
            scan.header.stamp, scan.header.frame_id = stamp(microseconds * 1e-6), "laser"
            scan.time_increment, scan.scan_time = BEAM_S, 0.025
            scan.range_min, scan.range_max = RANGES_M
            scan.ranges = numbers[4:]
            scans.append(scan)
    return scans


class Player(Node):
    """Sends the recording, and keeps what slam_toolbox says."""

    def __init__(self) -> None:
        super().__init__("recording")
        kept = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.clock_out = self.create_publisher(Clock, "/clock", 10)
        self.scan_out = self.create_publisher(LaserScan, "/scan", 100)
        self.tf_out = self.create_publisher(TFMessage, "/tf", 100)
        self.static_out = self.create_publisher(TFMessage, "/tf_static", kept)
        self.create_subscription(TFMessage, "/tf", self.take_transform, 100)
        self.create_subscription(PoseWithCovarianceStamped, "/pose", self.take_pose, 1000)
        self.create_subscription(MarkerArray, "/slam_toolbox/graph_visualization", self.take_graph, 10)
        self.correction = (0.0, 0.0, 0.0)
        self.poses: list[tuple[float, float, float]] = []
        self.graph: dict[int, tuple[float, float]] = {}

    def take_transform(self, message: TFMessage) -> None:
        """Where the origin of the wheels is on the map."""
        for each in message.transforms:
            if each.header.frame_id == "map":
                place = each.transform.translation
                self.correction = (place.x, place.y, yaw(each.transform.rotation))

    def take_pose(self, message: PoseWithCovarianceStamped) -> None:
        """A scan became a place of the graph."""
        place = message.pose.pose.position
        self.poses.append((seconds(message.header.stamp), place.x, place.y))

    def take_graph(self, message: MarkerArray) -> None:
        """The places of the graph, as they are now."""
        spheres = [marker for marker in message.markers if marker.type == Marker.SPHERE]
        if spheres:
            self.graph = {marker.id: (marker.pose.position.x, marker.pose.position.y) for marker in spheres}

    def change(self, transition: int) -> None:
        """Brings slam_toolbox into its next state."""
        client = self.create_client(ChangeState, "/slam_toolbox/change_state")
        if not client.wait_for_service(timeout_sec=30.0):
            raise RuntimeError("slam_toolbox doesn't answer")
        future = client.call_async(ChangeState.Request(transition=Transition(id=transition)))
        rclpy.spin_until_future_complete(self, future, timeout_sec=30.0)
        if future.result() is None or not future.result().success:
            raise RuntimeError("slam_toolbox doesn't start")

    def on_map(self, wheels: tuple[float, ...]) -> tuple[float, float, float]:
        """A pose of the wheels on the map."""
        x, y, turn = self.correction
        cos, sin = math.cos(turn), math.sin(turn)
        return x + cos * wheels[0] - sin * wheels[1], y + sin * wheels[0] + cos * wheels[1], turn + wheels[2]

    def spin_until(self, wall: float) -> None:
        """Takes messages until then."""
        while (left := wall - time.monotonic()) > 0:
            rclpy.spin_once(self, timeout_sec=left)

    def play(self, scans: list[LaserScan], odometry: np.ndarray, rate: float) -> list[tuple[float, ...]]:
        """Sends everything at its time. Gives where the robot was at each scan, as known when the next one came."""
        starts = np.array([seconds(scan.header.stamp) for scan in scans])
        due = starts + BEAM_S * len(scans[0].ranges)
        begin, live = min(starts[0], odometry[0, 0]) - 0.5, []
        self.static_out.publish(
            TFMessage(transforms=[transform("base_footprint", "laser", begin, (FORWARD_M, 0, 0), UP_M)])
        )
        wall = time.monotonic()
        next_scan = 0
        for tick in range(int((due[-1] + 0.5 - begin) / TICK_S)):
            now = begin + tick * TICK_S
            self.spin_until(wall + tick * TICK_S / rate)
            self.clock_out.publish(Clock(clock=stamp(now)))
            self.tf_out.publish(TFMessage(transforms=[transform("odom", "base_footprint", now, at(now, odometry))]))
            while next_scan < len(scans) and due[next_scan] <= now:
                if next_scan:
                    live.append(self.known_at(starts[next_scan - 1], odometry))
                self.scan_out.publish(scans[next_scan])
                next_scan += 1
        self.spin_until(time.monotonic() + SETTLE_S)
        live.append(self.known_at(starts[-1], odometry))
        return live

    def known_at(self, time: float, odometry: np.ndarray) -> tuple[float, ...]:
        """Where the robot was at a time, by what is known now."""
        return time, *self.on_map(at(time, odometry))


def write(path: Path, rows: list[tuple[float, ...]]) -> None:
    """Writes a table."""
    np.savetxt(path, np.array(rows), fmt="%.6f", delimiter=",")


def main() -> None:
    """Does what the arguments say."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("results", type=Path)
    parser.add_argument("--rate", type=float, default=1.0, help="how much faster than it was recorded")
    arguments = parser.parse_args()
    scans = read_scans(arguments.recording / "scans.csv")
    odometry = np.loadtxt(arguments.recording / "odometry.csv", delimiter=",")
    settings = Path(get_package_share_directory("slam_toolbox")) / "config/mapper_params_online_sync.yaml"
    program = Path(get_package_prefix("slam_toolbox")) / "lib/slam_toolbox/sync_slam_toolbox_node"
    command = [
        program,
        "--ros-args",
        "-r",
        "__node:=slam_toolbox",
        "--params-file",
        settings,
        "-p",
        "use_sim_time:=true",
    ]
    arguments.results.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    player = Player()
    with (arguments.results / "slam_toolbox.log").open("w") as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        try:
            player.change(Transition.TRANSITION_CONFIGURE)
            player.change(Transition.TRANSITION_ACTIVATE)
            live = player.play(scans, odometry, arguments.rate)
            if process.poll() is not None:
                raise RuntimeError(f"slam_toolbox ended with {process.returncode}")
        finally:
            process.send_signal(signal.SIGINT)
            _, _, usage = os.wait4(process.pid, 0)
    if sorted(player.graph) != sorted(player.graph)[:1] and len(player.graph) != len(player.poses):
        raise RuntimeError(f"{len(player.graph)} places, but {len(player.poses)} poses")
    write(arguments.results / "live.csv", live)
    places = [player.graph[id] for id in sorted(player.graph)]
    write(
        arguments.results / "final.csv", [(pose[0], *place) for pose, place in zip(player.poses, places, strict=True)]
    )
    write(arguments.results / "told.csv", player.poses)
    cost = {"processor_s": usage.ru_utime + usage.ru_stime, "memory_mb": usage.ru_maxrss * 1024 / 1e6}
    (arguments.results / "cost.json").write_text(json.dumps(cost))


if __name__ == "__main__":
    main()
