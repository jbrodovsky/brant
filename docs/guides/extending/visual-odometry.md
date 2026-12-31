# Connect visual odometry

Let a visual-inertial odometry program (VIO) that you run beside Brant tell the vehicle where it is and which way it points. Brant has no
VIO of its own: the program keeps its cameras and its calibration, and sends its poses. Do this to fly, drive or sail where there is no GNSS.

## Before you start

- The program has to write the pose of its camera or IMU, with the time of the picture. The z axis of its frame has to be vertical, as
  in every VIO that uses an IMU.
- Know where that sensor sits on the vehicle and how it is turned.
- Read [Choose the frame](../cli/navigation-frame.md) if the vehicle isn't on the Earth.

## Steps

### Say how the poses fit the vehicle

Add this to the config of the vehicle. It is from `examples/visual-odometry.toml`:

```toml
--8<-- "examples/visual-odometry.toml:odometry"
```

- **The start.** The program counts from where it was started, with a heading of its own. Brant lines that up with the place
  and the heading that you state here. Nothing checks them. Without them, the vehicle has to know where it is from something else.
- **The sensor.** `forward_m`, `right_m` and `down_m` say where it sits, seen from the middle of the vehicle. `x_axis` and `z_axis` say
  where the axes of its poses point. For a lens they are mostly `x_axis = "right"` and `z_axis = "ahead"`. `roll_deg`, `pitch_deg` and
  `heading_deg` turn the vehicle's side of it further, such as `pitch_deg = -30` for a camera that looks down by 30°.
- **The uncertainty.** The sigmas count only where a message has none. If the program states its own, leave them out.
- **The drift.** `drift_percent` lets the uncertainty of the position grow with the way. Set it if the vehicle has another source of
  positions, too: then that one corrects the odometry more the farther it has come. If there is no other source, leave it out. It only makes
  the vehicle believe its IMU more, which [costs accuracy](#check-the-result).

A vehicle on the Earth needs `latitude_deg`, `longitude_deg` and `height_m` of an origin in `[mavlink.odometry]` as well. The start counts
from there. The [configuration reference](../../reference/config-fly.md) has every key.

### Send the poses

A program that doesn't speak MAVLink needs to print one line for each pose: `time x y z qx qy qz qw`. The time is in seconds of any clock,
the place in metres, and the quaternion turns from the sensor's axes to those of the program's frame. Start the vehicle, and then
pipe the lines into `brant poses`:

```bash
brant fly examples/visual-odometry.toml
your-vio | brant poses --delay-s 0.05
```

`brant poses` asks the vehicle for its clock and puts each pose on it. The pose that arrives soonest after its picture tells how the two
clocks lie, so state in `--delay-s` how long that one takes. Let the program write each line at once and not
keep it in a buffer.

If the program loses its track and begins anew, let it print a line `reset`. The vehicle then lines the frame up again with where it
believes to be, and tells the ground station: `ODOMETRY from 197 began anew: lined up with the vehicle again`. Do the same after a loop
closure that makes the pose jump.

A program that speaks MAVLink sends `ODOMETRY` by itself. [Positions from another program](../cli/qgroundcontrol.md#positions-from-another-program)
says what has to be in it. Send velocities with it if you have them: they make up for most of what `drift_percent` costs.

### Try it with a real program

[Basalt](https://github.com/VladyslavUsenko/basalt) is a VIO under the BSD-3-Clause license, and its
[releases](https://gitlab.com/VladyslavUsenko/basalt/-/releases) have binaries. The recording is `room1` of the
[TUM VI benchmark](https://cvg.cit.tum.de/data/datasets/visual-inertial-dataset) of TU Munich, under CC BY 4.0 (D. Schubert and
others, "The TUM VI Benchmark for Evaluating Visual-Inertial Odometry", IROS 2018). Somebody carries two
cameras and an IMU through a room for 141 s, while motion capture watches. It takes 1.7 GB.

1. Get both, and unpack them:

    ```bash
    curl -LO https://gitlab.com/VladyslavUsenko/basalt/-/releases/0.1.7/downloads/basalt-0.1.7-x86_64-unknown-linux-gnu.tar.gz
    curl -LO https://cdn3.vision.in.tum.de/tumvi/exported/euroc/512_16/dataset-room1_512_16.tar
    mkdir basalt
    tar -xf basalt-0.1.7-x86_64-unknown-linux-gnu.tar.gz -C basalt --strip-components=1
    tar -xf dataset-room1_512_16.tar
    ```

2. Let Basalt write its poses to `trajectory.txt`:

    ```bash
    LD_LIBRARY_PATH=basalt/lib basalt/bin/basalt_vio --dataset-type euroc \
        --dataset-path dataset-room1_512_16 --cam-calib basalt/data/tumvi_512_eucm_calib.json \
        --config-path basalt/data/tumvi_512_config.json --show-gui 0 --save-trajectory tum
    ```

3. Start the vehicle in one terminal, and send it the poses from another. They go out as fast as they were recorded, and the vehicle stands
   in its room and listens:

    ```bash
    brant fly examples/visual-odometry.toml
    ```

    ```bash
    brant poses trajectory.txt
    ```

    ```text
    poses sent: 2821
    poses left out: 0
    lines that are no poses: 0
    times that the program began anew: 0
    ```

4. That vehicle doesn't move as the cameras did. To see how well Brant navigates by these poses, give its navigation the IMU of the
   same recording. From the Brant workspace:

    ```bash
    cargo run --release -p brant-examples --example visual_odometry -- dataset-room1_512_16 trajectory.txt
    ```

    ```text
    5640 positions and headings, 0 of them rejected
    how far off, in centimetres:     RMS  worst
      Basalt                        10.9   26.4
      Brant                         11.2   24.8
      Brant, told of 1 % drift      19.8   49.6
    ```

## Check the result

**Brant follows Basalt.** In the recording above, its navigation is 11.2 cm off motion capture (RMS), and Basalt itself 10.9 cm. Both
tracks are first turned and moved to where they fit best, because nobody knows where Basalt began.

![The distance to motion capture over the time. That of Brant and that of Basalt stay together, and mostly below 20 cm](../../figures/visual_odometry.svg)

**How far a vehicle gets with drift.** A simulated x500 flew a mission of about 440 m without a GNSS receiver, on poses from a camera
that sits 20 cm ahead of its middle, looks down by 30° and counts from an origin and a heading of its own:

| The poses | At most off |
|---|---|
| without drift | 0.3 m |
| each step 0.6 % too long, and turning by 0.5° on each 100 m | 4.3 m |
| the same, with `drift_percent = 1` | 4.8 m |
| the same, and the program sends velocities, too | 4.1 m |

That is typical drift, and the vehicle is off by about 1 % of its way. It landed each time, and also after the program had begun anew at
90 s. Expect it to land as far from the start as the odometry is off.

- `brant poses` ends with an error if no vehicle answers.
- The ground station shows a text if the vehicle can't use the poses, and why.
- [`Status::outside`](outside.md#check-the-result) says what became of each source.

## Limits

- **No real vehicle has flown on this.** The camera, the IMU and the poses of the recording are real, but a person carried them. The flights
  are simulated.
- **Nothing takes the drift away** but another source that knows the place, such as [tags](tags.md) or GNSS. A reset adds how far off the vehicle was then.
- **The heading drifts, too.** On the Earth, the vehicle uses the headings for its start only.
- `brant poses` sends no velocities and no uncertainties, because the lines have none.
- **A wrong start or a wrong mounting shows only in flight.** Carry the vehicle a few metres first, and look whether its position
  moves the same way.
- **The link has no password.** Whoever can reach the vehicle's `listen` can send positions.

Other programs work in the same way. Look at the license before you ship one with a product: OpenVINS, VINS-Fusion and ORB-SLAM3
are under GPL-3.0.

## Next

- [Connect 3D lidar odometry](lidar-odometry.md): the same for a lidar.
- [Sources of positions](outside.md): rank the source beside others, and start without a magnetometer.
- [`brant poses`](../../reference/cli.md#brant-poses) and the [configuration](../../reference/config-fly.md): every option.
