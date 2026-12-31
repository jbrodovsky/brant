"""Runs KISS-ICP on the scans of a Boreas recording, and prints a line for each pose."""

import sys
from pathlib import Path

import numpy as np
from kiss_icp.config import KISSConfig
from kiss_icp.kiss_icp import KissICP
from pyquaternion import Quaternion

config = KISSConfig()
config.mapping.voxel_size = 1.0
odometry = KissICP(config)
for path in sorted(Path(sys.argv[1]).glob("lidar/*.bin")):
    points = np.fromfile(path, dtype=np.float32).reshape(-1, 6)
    # The last column is the time of each point, in seconds from the time of the scan.
    odometry.register_frame(points[:, :3].astype(float), points[:, 5].astype(float))
    x, y, z = odometry.last_pose[:3, 3]
    turn = Quaternion(matrix=odometry.last_pose, atol=1e-6)
    print(int(path.stem) / 1e6, x, y, z, turn.x, turn.y, turn.z, turn.w, flush=True)
