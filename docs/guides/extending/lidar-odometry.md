# Connect 3D lidar odometry

Let a lidar odometry program that you run beside Brant tell the vehicle where it is and which way it points. Brant has
[maps from flat lidars](../cli/drive.md), and no odometry of its own for 3D lidars: the program reads the lidar and sends its poses. Do this to fly, drive or
sail where there is no GNSS.

## Before you start

- Read [Connect visual odometry](visual-odometry.md). The start, the mounting, the uncertainty, `brant poses` and `reset` work in the same way here.
  This page says what is different with a lidar.
- Know how the lidar is turned on the vehicle. The x axis of many lidars points to their cable and not ahead.
- Find out whether your program uses an IMU. If it doesn't, it can't know which way is down.

## Steps

### Say how the poses fit the vehicle

Add this to the config of the vehicle. It is from `examples/lidar-odometry.toml`:

```toml
--8<-- "examples/lidar-odometry.toml:odometry"
```

- **Which way is down.** With `gravity_aligned = false`, Brant lines up roll and pitch, too, and not only the heading and the place. It takes
  them from the vehicle's own IMU when the first pose comes. Leave it out if the z axis of the program's frame is vertical.
- **The drift.** As with a camera, set `drift_percent` only if the vehicle has another source of positions.

### Get the time right

A lidar takes about 0.1 s to turn once, so the pose of a scan can be that of its begin, its middle or its end. At 10 m/s, half a turn is
0.5 m. Find out which one your program gives, and which one it writes as the time.

- **With `brant poses`**, count `--delay-s` from the moment at which the pose was true until the line comes. A constant difference to the
  written time then doesn't matter.
- **If the program sends `ODOMETRY` with the vehicle's time itself**, state the difference as `later_s` in `[mavlink.odometry]`. It is
  positive if the poses were true after their times.

### Send the poses

[KISS-ICP](https://github.com/PRBonn/kiss-icp) is a lidar odometry under the MIT license. This prints a line for each of its poses, from scans in
files:

```python
--8<-- "examples/lidar_poses.py"
```

For your own lidar, take the points from its driver instead of a file. Pipe the lines into `brant poses`:

```bash
brant fly examples/lidar-odometry.toml
python your_lidar.py | brant poses --delay-s 0.05
```

Other programs that you can use:

- [GLIM](https://github.com/koide3/glim) (MIT) writes its trajectories in the same form of lines. Take `odom_imu.txt` or `odom_lidar.txt`: those
  don't jump when it closes a loop. To use it live, print the lines from a program of your own.
- [LIO-SAM](https://github.com/TixiaoShan/LIO-SAM) (BSD-3-Clause) needs an IMU with a magnetometer, and runs in ROS. Brant has no
  ROS, so write a node that prints the lines.

We tried neither. FAST-LIO2 is under GPL-2.0: look at the license before you ship it with a product.

### Get through a corridor

In a long corridor or a tunnel, a lidar sees the walls beside it but not how far it has come. Many programs then report too short a way and
don't say so. **Brant notices that by the IMU:** the program seems to slow down, and the IMU has felt nothing. The ground station
then reads `The position of source 197 isn't used: it doesn't move as the IMU says`. The vehicle goes on by its IMU, and lines the program up again
once that moves as the IMU says.

The IMU alone is good for seconds only, so this gets the vehicle through a corridor and not through a mine. What helps besides:

- Let the program stop its output where it isn't sure, and print `reset` when it goes on. That is better still, because the vehicle doesn't have to find
  out first.
- Don't send poses with a large uncertainty along the corridor instead. The vehicle takes the errors of two poses for independent, and these are all
  wrong in the same way. In simulation, that was always worse than silence, and in 40 m the vehicle lost its navigation.
- Give the vehicle a [second source](outside.md) that sees along the corridor, such as [tags](tags.md).

### Try it with a real recording

The recording is a part of `boreas-2021-09-02-11-42` of the [Boreas data set](https://www.boreas.utias.utoronto.ca/) of the University of Toronto,
under CC BY 4.0 (K. Burnett and others, "Boreas: A multi-season autonomous driving dataset", IJRR 2023). A car with a lidar of 128 beams
drives 354 m through a city in 70 s. It takes 3.3 GB.

1. Get the IMU, the reference and 671 scans, and KISS-ICP:

    ```bash
    from=https://boreas.s3.amazonaws.com/boreas-2021-09-02-11-42
    mkdir -p boreas/applanix boreas/lidar
    curl -o boreas/applanix/imu_raw.csv $from/applanix/imu_raw.csv
    curl -o boreas/applanix/lidar_poses.csv $from/applanix/lidar_poses.csv
    sed -n '51,721p' boreas/applanix/lidar_poses.csv | cut -d, -f1 |
        xargs -P 8 -I{} curl -s -o boreas/lidar/{}.bin $from/lidar/{}.bin
    pip install kiss-icp==1.3.0
    ```

2. Let KISS-ICP write its poses to `trajectory.txt`. This takes a few minutes:

    ```bash
    python examples/lidar_poses.py boreas > trajectory.txt
    ```

3. To see how well Brant navigates by these poses, give its navigation the IMU of the same car. From the Brant workspace:

    ```bash
    cargo run --release -p brant-examples --example lidar_odometry -- boreas trajectory.txt
    ```

    ```text
    1338 positions and headings, 0 of them rejected
    how far off, in centimetres:         RMS  worst
      KISS-ICP                            7.4   23.6
      Brant                              10.9   22.3
      Brant, with the times as they are  28.6   46.0
    ```

The last row leaves `later_s` at 0. KISS-ICP gives the pose at the end of a scan, and the times in this recording are those of the middle.

## Check the result

**Brant follows KISS-ICP.** Its navigation is 10.9 cm off the reference (RMS), and KISS-ICP itself 7.4 cm. The reference is GNSS and an IMU, worked out
afterwards. All tracks are first turned and moved to where they fit best. KISS-ICP may be turned in any way for that, and Brant only about the
vertical, because it knows which way is down.

![The distance to the reference over the time. That of Brant and that of KISS-ICP stay mostly below 20 cm](../../figures/lidar_odometry.svg)

**How far a vehicle gets.** A simulated x500 flew a mission of about 440 m without a GNSS receiver. The poses came 0.2 s late, from a frame that
isn't level, and drifted by about 1 % of the way:

| In a corridor, the program | At most off, with 20 m of it | With 40 m | With 60 m |
|---|---|---|---|
| goes on as everywhere | 4.9 m | 4.9 m | 4.9 m |
| misses 10 % of the way | 4.9 m | 5.1 m | 7.0 m |
| misses half of the way | 4.3 m | 5.4 m | 6.4 m |
| misses all of the way | 4.3 m | 5.4 m | 6.4 m |
| is silent, and begins anew behind it | 3.6 m | 4.1 m | 4.5 m |

It landed each time. The vehicle flew through the corridor at 5 m/s, twice on each flight. Without the comparison with the IMU, it was 11.5 m off with
half of 20 m missing. With half of 40 m missing, it lost its navigation and came down 1.4 km from where it believed to be.

**Whether the IMU raises false alarms.** The comparison never spoke up on the 354 m of the recording. We then cut a part out of KISS-ICP's way
between 100 and 150 m, where the car drove at about 8 m/s. With 10 % missing, nothing was noticed. With 15 %, it took 8 m, and with half of it, 3 m.

## Limits

- **No real vehicle has flown on this.** The lidar, the IMU and the poses of the recording are real, but of a car that somebody drove. The
  flights are simulated.
- **Some corridors still go unnoticed.** That is so if the program is wrong by less than about 1 m/s, or if it begins to miss it little by little and not at once.
  A slow robot is always in the first case. Then the vehicle is off by what is missing. The same goes for a rover on flat ground that navigates without height, whose IMU can't tell a slope from braking,
  and for a vehicle that navigates by several IMUs.
- **Nothing takes the drift away** but another source that knows the place.
- What [Connect visual odometry](visual-odometry.md#limits) says about the heading, the start, the mounting and the link holds here, too.

## Next

- [Connect visual odometry](visual-odometry.md): the same for cameras, with more about `brant poses`.
- [Sources of positions](outside.md): rank the source beside others.
- [`brant poses`](../../reference/cli.md#brant-poses) and the [configuration](../../reference/config-fly.md): every option.
