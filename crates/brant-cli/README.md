# brant-cli

The command-line tool of [Brant](../../README.md). Use `brant setup` for starter configs and `fly`, `drive` or `sail` to
run a simulation, replay a recording or record hardware sensors. `doctor` checks logs, measures GNSS-loss drift,
attributes sensor error and compares filters. `convert` writes MCAP or Parquet from flight logs, `poses` sends the poses of another program to a vehicle, and `diagram` checks
and draws block diagrams from Rust source. Follow the [command-line guide](../../docs/guides/cli/index.md) for each task.

## Installing

This installs the command `brant` without a Rust compiler, with [uv](https://docs.astral.sh/uv/):

```bash
uv tool install brant
```

The [releases](https://github.com/jbrodovsky/brant/releases) have it as a download. To build it, give cargo
[a compiler flag](../../docs/guides/vehicle/builds.md#the-flag-that-every-build-needs) that the failsafes need. Without it, the build stops:

```bash
RUSTFLAGS="-C llvm-args=-enable-dfa-jump-thread=false" cargo install --locked brant-cli
```

In a clone, `cargo install --locked --path crates/brant-cli` has the flag already. The commands below are for the root of the clone, where the examples are.

## Making a config file

```bash
brant setup > flight.toml
brant fly flight.toml
```

The first command prints a working config for `brant fly` with optional settings commented out.
Use `brant setup mission`, `brant setup drive` or `brant setup sail` to print the other templates.

```bash
brant setup --guided
```

This asks which vehicle flies, what, where, in which wind and with which parts, and writes the same file with your
answers in it. A file that is there already is never replaced. [The guide](../../docs/guides/cli/setup.md) has more. In code,
`brant_cli::setup` does the same.

## Flying in the simulator

```bash
brant fly examples/multirotor.toml
brant fly examples/fixed-wing.toml
```

This flies a vehicle along the legs that a config file names, or through [a whole mission](#flying-a-mission). The
autopilot gets only what the simulated sensors
measure, and it flies on what its estimator makes of that. The first example is PX4's x500, a quadrotor, in
gusts. The second is the Aerosonde, a small aircraft, in a steady wind. Each takes a few seconds and prints a
summary like this one:

```text
The flight took 127.1 s.

leg  until (s)  off the leg, RMS (m)  largest (m)  off its height, RMS (m)  largest (m)
1         30.4                  0.48         1.26                     0.57         1.69
2         51.2                  0.86         3.32                     0.37         0.77
3         98.6                  0.44         1.17                     0.45         1.00
4        127.1                  0.60         2.28                     0.27         0.70

navigation error      RMS  largest  RMS in standard deviations
position (m)        0.828    3.368                        0.98
velocity (m/s)      0.122    0.455                        0.93
attitude (degrees)  0.873    2.460                        1.24

measurements   accepted  forced  rejected  unused
barometer          3173       0         5       0
magnetometer       1271       0         0       0
GNSS position       127       0         0       0
GNSS velocity       127       0         0       0

No part of the autopilot failed.
The log and the plots are in target/multirotor.
```

- **How far off a leg** the vehicle was is measured from its true place, not from the one that it believed. The way to
  an orbit belongs to that orbit's leg, so from far away it counts as off the leg, and off its height too if that is
  another one.
- **The errors of the navigation** are lengths in all three directions together. The last column is about 1 if the
  estimator knows how wrong it is, and larger if it is too sure of itself.
- If measurements of a kind were unused, a sentence says how many. If a part of the autopilot failed on the way, the
  last lines say which one, when and why.

A line ends when no way is left on it, and an orbit when the vehicle has gone round as often as the file says,
both by where the estimator believes the vehicle to be. The flight ends with its last leg. If it ends badly before
that, the command prints the summary up to there and then the reason. A flight of more than an hour of simulated time
says first how long it will be and how large its log gets.

### Flying a mission

```bash
brant fly examples/demo/multirotor.toml
brant fly examples/demo/fixed-wing.toml
```

With a `[mission]` in place of legs, the vehicle starts at rest on the ground and ends there. The section names a
mission file. Both vehicles of the demo fly the same one. Use `[route]` for [mission planning](#planning-a-mission).

Two programs take part, as on a real vehicle. One is the autopilot with its `Commander`, which aligns itself, arms, flies
the mission and watches for failures. The other stands for the computer beside it: it uploads the mission, asks to arm
and to begin, and then sends a sign of life every second. They only talk in the messages of
[`brant-msgs`](../brant-msgs/), as bytes. The fences are part of the autopilot's settings, because there is no
message for them.

The aircraft stands on a launcher, which points along `course_deg` and throws it at `speed_m_s`, 1 s after the take-off
began. The range finder of either vehicle sees the ground from 40 m on. Without
one it lands by the height of its navigation, which can be metres off, and so it can touch down harder.

The summary has a line for each part of the mission:

```text
The flight took 509.0 s.

item         part  until (s)  off the way, RMS (m)  largest (m)  off its height, RMS (m)  largest (m)
1           waits       13.0                     -            -                        -            -
1       takes off       52.9                     -            -                        -            -
2     flies there      230.1                  0.31         0.89                     0.58         1.26
3         loiters      290.1                  0.43         0.86                     0.38         0.78
2      flies back      461.4                  0.37         0.93                     0.56         1.16
1           lands      521.0                     -            -                        -            -

It touched the ground at 520.5 s, 0.4 m from its place (0.1 m along its way and 0.4 m across), at 0.48 m/s down and with a bank of 2 degrees.

navigation error      RMS  largest  RMS in standard deviations
position (m)        3.287   32.260                        0.92
velocity (m/s)      0.344    2.672                        1.08
attitude (degrees)  0.987    2.208                        1.75

measurements   accepted  forced  rejected  unused
barometer         12714       0        11       0
magnetometer       5090       0         0       0
GNSS position       479       0         0       0
GNSS velocity       478       0         1       0

Without GNSS from 100.0 s to 130.0 s, the position was up to 32.0 m off, or 2.8 standard deviations.
No part of the autopilot failed.
The log and the plots are in target/demo/multirotor.
```

- The times are those of the simulation, which begins before the vehicle has aligned itself. The flight takes from
  arming to disarming.
- `item` counts the items of the mission file. On the way back, the numbers go down again.
- **How far off the way** the vehicle was counts from when it has first reached its line, within 5 m and 5° of its
  course, or its circle for the time of the loiter. How it gets there isn't an error: an aircraft that turns at a
  corner swings out. Without GNSS nothing counts, and afterwards only from when the vehicle is back on the line. A dash
  says that nothing counted, as on the aircraft's way there in the demo, most of which it flies without GNSS.
- Where it touched the ground is measured from where it should: the start.
- If a failsafe acted, a line says which one and when.

The flight ends badly if the vehicle doesn't get ready, if it refuses the mission, if it never disarms, if it flies
into the ground, or if the simulation fails.

### The config of a flight

The two examples have every section, with comments. Paths, unknown keys and unknown parts are treated as in the
config of a replay. A number that can't be used stops the command before the first step, with a message that names
the section and the key.

So does **what the vehicle can't fly**: a speed that is too low or too high, a leg that climbs or descends too
steeply, and an orbit that is too tight. The message says what is possible. The limits are those of the vehicle at
the highest point of the leg and in the mean wind, without its gusts. For the speed, the wind counts as against the
vehicle, whatever the course of the leg. In still air at 250 m, the multirotor flies at up to 20 m/s, and goes up and
down at up to 3 m/s and by no more than 3 m for each metre along the leg. The aircraft flies at 21.3 to 31.6 m/s,
and at 25 m/s it climbs at up to 5.1 m/s and descends at up to 7.3 m/s. The least radius of an orbit
counts the wind too: in a wind of a quarter of its airspeed, the aircraft needs 1.6 times the radius of still air.

**The aircraft flies an orbit of the least radius metres off, and the summary shows that only as its distance from
the leg**, not as a failure. So give an orbit more room. For one turn at 25 m/s, at sea level in still air and after a
line that leads onto the circle, it was up to 11 m RMS with the least radius of 45 m, and up to 3 m with twice that,
whatever the path law and the attitude controller. The turns after the first are closer. Faster, it needs more room:
at 31.5 m/s, it was up to 24 m with the least radius.

A wind from ahead that leaves the aircraft less than about 10 m/s over the ground isn't refused, but the aircraft can
then be more than 3 m off its leg, and tens of metres with `"pure-pursuit"`. On an orbit at another height, a vehicle
climbs or descends as fast as it can from the start, and not evenly over the turns, and near the limit it can still
lack some metres at the end. The turns count from the start of the leg, by the bearing from the centre. So from far
outside the circle, a part of a turn can be over before the vehicle has reached the circle or the height.

**With legs, the vehicle starts in the air**, in steady flight on its course. With a mission, it starts on level ground at
`height_m`. Places are in metres north and east of the
start. Heights are above the ellipsoid. A `speed_m_s` is that over the ground for the multirotor, and that
through the air for the aircraft.

| Section | Key | What it is | Default |
|---|---|---|---|
| `[mission]` | `file` | the mission file, in place of every `[[leg]]` | no mission |
| `[arming]` | `position_m`, `height_m` | how well the vehicle has to know its position and its height before it takes off from the ground, as standard deviations; that of the position is for north and east together. An ordinary receiver is good enough for the defaults. If the estimator's `gnss_lasting_error_ned_m` makes the deviations larger, the vehicle stays on the ground | 3 and 5 |
| | `most_imu_noise` | how many times the noise that `[estimator]` states an IMU may have at rest. The estimator is told what was measured then, and the summary has a warning. With 1, no noise is measured, and an IMU that is clearly noisier keeps the vehicle on the ground. It is refused in a local frame | 5 |
| `[navigation]` | | whether the vehicle is on the Earth or in a room, and what shows it where it is: see [Choose the frame](../../docs/guides/cli/navigation-frame.md). `brant drive` and `brant sail` have it, too | on the Earth |
| `[source]` | `kind` | `"simulator"` | required |
| | `seed` | a whole number, which sets the errors of the sensors and the gusts | required |
| | `date` | the day of the flight, without quotes, for the Earth's magnetic field; it must be in 2020 to 2029 | required on the Earth |
| | `gnss_outage` | a time without fixes, such as `{ begin_s = 100, duration_s = 30 }`, from when the simulation begins | none |
| | `mag_outage` | the same for the magnetometer | none |
| `[[source.imu_failure]]` | `imu` | which IMU fails: 0 is the first | 0 |
| | `kind` | `"stops"`: it sends nothing; `"sticks"`: its last sample again and again; `"jumps"`: it is off by the same all the time; `"drifts"`: it is off by more and more | required |
| | `begin_s`, `duration_s` | when it begins, as for `gnss_outage`, and how long it lasts | required, to the end |
| | `gyro_rad_s`, `accel_m_s2` | only with `"jumps"` and `"drifts"`, which need one of them: how far off it is, forward, to the right and down. If it drifts, that is after one second | `[0, 0, 0]` |
| `[source.start]` | `latitude_deg`, `longitude_deg` | where the flight starts; the section isn't used in a local frame | required on the Earth |
| | `height_m` | the height there, from -900 to 19900 | required |
| | `course_deg` | the course over the ground, clockwise from north; with a mission, where the nose or the launcher points | required |
| | `speed_m_s` | the speed; with a mission, that at which the launcher throws the aircraft, over the ground | 0 for the multirotor, 25 for the aircraft |
| `[source.wind]` | `kind` | `"none"`, `"steady"` or `"gusts"` | `"none"` |
| | `to_north_m_s`, `to_east_m_s` | how fast the air moves to the north and to the east; not with `"none"` | required |
| | `speed_at_20_feet_m_s` | only with `"gusts"`: the wind speed at 20 feet above the ground, which sets how strong they are; 7.7 is light, 15.4 moderate and 23.2 severe | required |
| | `height_above_ground_m` | only with `"gusts"`: the vehicle's height above the ground, up to 304.8. It is one for the whole flight, because the flight knows only its height above the ellipsoid | required |
| | `airspeed_m_s` | only with `"gusts"`: how fast the vehicle flies through the air, one for the whole flight. For a multirotor that hovers, that is the speed of the wind | required |
| `[vehicle]` | `kind` | `"multirotor"` or `"fixed-wing"` | required |
| `[sensors]` | | the sensors that the vehicle carries, see [below](#the-sensors) | those that it needs |
| `[estimator]` | | the keys of [`[[estimator]]`](https://github.com/jbrodovsky/strapdown-rs/blob/main/crates/strapdown-cli/README.md#replaying-a-log) in a replay. What it leaves out about the sensors is as `[sensors]` says. Without `[sensors]`, it has the defaults of a replay, whose noise is that of a phone, and whose receiver has errors that last. For the simulated one, state `gnss_lasting_error_ned_m = [0.0, 0.0, 0.0]`. [`late_measurements`](#fixes-that-come-late) has another default here | |
| `[estimator.blocks]` | `gnss_error`, `gyro_bias` and 12 more | which states an EKF has, if not those that its sensors need, and whether each is `"estimated"`, `"considered"` or `"left_out"`. Without its own numbers, `gnss_error` is told of `lasting` in `[sensors.gnss]`. `brant setup` prints all of them, and `brant doctor states` lists what the filter has | none |
| `[guidance]` | `kind` | the law that steers along a leg: `"vector-field"`, `"line-of-sight"`, `"integral-line-of-sight"` or `"pure-pursuit"` | required |
| | `lookahead_m` | not with `"vector-field"`: how far ahead it aims | the way of 1.25 s, or 3 s with `"pure-pursuit"`; for the aircraft always that of 3 s |
| | `integral_gain_m_s` | only with `"integral-line-of-sight"`: how quickly its integral grows | 0.15 times the speed; for the aircraft half of it |
| | `approach_angle_deg` | only with `"vector-field"`: the angle to the leg from far away, up to 90 | 60, or 45 for the aircraft |
| | `gain_per_m` | only with `"vector-field"`: how soon that angle gets smaller | 1 over the way of 1.25 s, or of 1.5 s for the aircraft |
| `[controller]` | `kind` | what holds the attitude: `"geometric"` or `"pid"` | required |
| `[[leg]]` | `kind` | `"line"` or `"orbit"`; one section for each leg, in their order | required without a mission |
| | `north_m`, `east_m` | the end of a line, which begins where the last leg ended; the centre of an orbit | required |
| | `height_m` | the height at the end of a line, or that of the whole orbit, from -900 to 19900 | required |
| | `speed_m_s` | the speed | required |
| | `radius_m` | only with `"orbit"`: the distance from the centre | required |
| | `direction` | only with `"orbit"`: `"right"`, clockwise from above, or `"left"` | required |
| | `turns` | only with `"orbit"`: how often to go round, such as 1.5 | required |
| `[output]` | | the keys of a [replay](https://github.com/jbrodovsky/strapdown-rs/blob/main/crates/strapdown-cli/README.md#replaying-a-log) | |

#### The sensors

`[sensors]` says what the vehicle carries. The simulator gives the sensors these errors, and the estimator is told of them, so each
number stands in one place. A key in `[estimator]` still wins, for an estimator that is wrong about its sensors.

Each section is a sensor that is on board, also if it has no keys. **With any of them, the vehicle has only those that are there.**
Without any, it has the IMU, GNSS, the barometer and the magnetometer with their defaults, an airspeed sensor if it is the aircraft,
and a range finder with a mission.

```toml
[sensors.imu]
model = "icm42688p"

[sensors.gnss]
delay_s = 0.1

[sensors.baro]
```

They can be in a file of their own, which many flights can name. [`examples/sensors.toml`](../../examples/sensors.toml) is one. Its
sections are the same, without `sensors.` in their names, and beside `file` nothing else can stand in `[sensors]`:

```toml
[sensors]
file = "examples/sensors.toml"
```

A `model` has the numbers of a datasheet, and a number that is stated wins over it.

| Section | Key | What it is | Default |
|---|---|---|---|
| `[sensors]` | `file` | a file with the sections below, in place of them | none |
| `[sensors.imu]`, or up to three `[[sensors.imu]]` | `model` | a part: `"lsm6dso"`, `"icm20602"`, `"icm20649"`, `"icm20689"`, `"icm42688p"`, `"bmi055"`, `"bmi088"`, `"adis16448"`, `"adis16470"` or `"adis16495"`. Or a typical one of a grade: `"consumer"`, `"industrial"`, `"tactical"`, `"navigation"` or `"strategic"` | `"bmi088"` |
| | `noise_scale` | factor on the noise of the model, for the vibration; 1 is an IMU on a table | 5.0 |
| | `accel_noise_m_s2_per_sqrt_hz`, `gyro_noise_rad_s_per_sqrt_hz` | the noise itself, without that factor | that of the model, scaled |
| | `accel_bias_walk_m_s2_per_sqrt_s`, `gyro_bias_walk_rad_s_per_sqrt_s` | how fast the biases wander | 1e-4, 1e-6 |
| `[[sensors.odometry]]` | `kind` | `"wheels"` or `"visual"`, such as VIO; one section for each, and up to two | required |
| | `forward_m_s`, `right_m_s`, `turn_rate_rad_s` | standard deviations of a sample | those of the kind |
| | `speed_scale`, `turn_scale` | how wrong the scales are for a whole run; 0.01 is one percent | those of the kind |
| | `interval_s`, `delay_s` | time from one sample to the next, and how late it comes | those of the kind |
| `[sensors.gnss]` | `model` | `"zedf9p-rtk"`, a u-blox ZED-F9P with an RTK fix | a simple receiver |
| | `position_ned_m` | standard deviations of a fix's position to the north, to the east and down | `[1.5, 1.5, 3.0]` |
| | `velocity_ned_m_s` | the same for its velocity | `[0.1, 0.1, 0.2]` |
| | `lasting` | errors that drift, on top of that noise: `position_ned_m`, their standard deviations, and `time_constant_s`, after which all but 1/e of one is forgotten. A real receiver has them. The estimator is told of them, unless its `gnss_lasting_error_ned_m` says something else | none |
| | `interval_s` | time from one fix to the next, from 0.001 to 1000000 | 1.0 |
| | `delay_s` | how long the receiver calculates before a fix comes out, up to 1. A real one takes 0.05 to 0.2, see [below](#fixes-that-come-late) | 0.0 |
| | `lever_arm_m` | from the centre of mass to the antenna, forward, to the right and down | `[0, 0, -0.1]` |
| `[sensors.baro]` | `model` | `"bmp388"` | a simple one |
| | `noise_pa`, `interval_s` | standard deviation of a sample, and the time between two | 2.0, 0.04 |
| `[sensors.mag]` | `model` | `"rm3100"` | a simple one |
| | `noise_ut`, `interval_s` | the same, in microteslas | 0.5, 0.1 |
| `[sensors.airspeed]` | `noise_pa`, `interval_s` | the same, in pascals. The aircraft flies without one too, but not on a tight orbit, and the summary says that it is missing | 3.0, 0.02 |
| `[sensors.range]` | `noise_m`, `interval_s` | the same for a range finder that looks down, for a landing | 0.03, 0.02 |
| | `limit_m` | from how far away it sees the ground | 40.0 |

**A mission needs GNSS and a magnetometer**, also if `[estimator]` has `mag = false`: the vehicle finds its place and its heading
with them before it takes off. With `[mavlink.odometry]`, another program can give the place.

**With two or three `[[sensors.imu]]`**, there is an estimator for each. The flight goes by one of them, and if its IMU fails,
by another. The summary has a line for each such switch. [`examples/three-imus.toml`](../../examples/three-imus.toml) shows it.

**With `receivers = 2` or `3` in `[sensors.gnss]`**, the estimator has the fixes of all of them. Its `scheme` says how: `"single"` is one
filter for all, `"federated"` has one for each of three receivers and leaves out one that contradicts the others, and `"cascaded"` has two
in a row. [`examples/three-receivers.toml`](../../examples/three-receivers.toml) has a receiver that goes wrong.

**A flight needs an IMU**, because its estimator can't move on with odometry yet. Odometry is simulated and logged, and the
estimator leaves it unused.

#### Fixes that come late

A real receiver gives a fix 50 to 200 ms after its moment. `delay_s` in `[sensors.gnss]` simulates that. All other measurements are available at once.
**A flight uses them by default.** `late_measurements` in `[estimator]` says how: `"rollback"`, the default, goes back and calculates
anew, and `"delayed_horizon"` keeps the filter some steps behind, which takes less memory and suits a microcontroller. `"unused"`
switches it off, and with late fixes, a mission then doesn't take off. In a replay, `"unused"` is the default. With fixes 200 ms late,
the flights of the examples had a position at most 4 % more wrong than with fixes on time.

The defaults of `[guidance]` are for the speed of the fastest leg. An aircraft can't turn on the spot, so let each
of its legs lead straight into the next one, as the example does. After a right angle at 25 m/s, it was up to 80 m
off and needed 270 to 610 m to get back to 2 m, depending on the path law.

### What a flight leaves

The folder gets three files:

- **`flight.mcap`**, a log. It has everything that the estimator was given, its solutions and what it did with each
  measurement. Beside them it has the truth, the actuators and what the path asked for. The estimator never sees
  these.
- **`track.svg`**, a plot of the path, the true track, the estimated one and the fixes from above.
- **`height-airspeed.svg`**, a plot of the height and the airspeed over time.

They appear when the flight has come to its end, as those of a replay do. A flight that ends badly leaves older ones
as they were, and **its log is kept as `failed-flight.mcap`**. That happens if the vehicle doesn't get to the end of
its way in 30 s more than twice the time that this should take, or if the simulation fails.

**The same config gives the same files, bit for bit, on the same machine.** On another platform, the last bits may
differ. A replay of `flight.mcap` by `strapdown replay` with the estimator of the flight gives the same solutions and reports, also bit for
bit. So other estimators can be compared on the flight, with this config for it:

```toml
[source]
kind = "recording"
path = "target/multirotor/flight.mcap"
date = 2026-06-21           # the day of the flight

[[estimator]]               # the keys of the flight's [estimator], or others
kind = "ukf"
baro = true
mag = true

[output]
folder = "target/multirotor-replay"
```

Give the replay a folder of its own: in that of the flight, its `track.svg` would replace the flight's.

A flight can also be made in code, with `brant_cli::config::FlightConfig` and `brant_cli::fly`. To fly with a
part of one's own, put an autopilot together from the parts of
[`brant`](../brant/) instead.

### Flying from a ground station

```bash
brant fly examples/qgroundcontrol.toml
```

With a `[mavlink]` in place of legs, of a `[mission]` or of the goals of a drive, the vehicle stands still until a ground station such
as QGroundControl sends it a mission and arms it. `brant fly`, `brant sail` and `brant drive` all take it. In Hold, a joystick there
steers the vehicle, which holds again half a second after the last message. [The guide](../../docs/guides/cli/qgroundcontrol.md) shows it step by step.
It goes through [`brant::mavlink`](../brant/src/mavlink/).

| Key in `[mavlink]` | Default | Meaning |
|---|---|---|
| `address` | `"127.0.0.1:14550"` | Where the ground station listens for UDP |
| `listen` | `"127.0.0.1:14580"` | Where the vehicle listens. Whoever sends something here gets the vehicle's messages too |
| `system_id` | 1 | The vehicle's MAVLink system id |
| `speed` | 1 | How many times as fast as the real time the simulation goes |
| `geoid_height_m` | 0 | The height of the sea above the ellipsoid here, for the heights that are shown |
| `loiter_radius_m` | 120 | The radius of a fixed-wing's circle if the mission doesn't say one |
| `fences` | none | A mission file whose `[[fence]]` and `[heights]` hold. Its items aren't flown |
| `[mavlink.odometry]` | none | How the `ODOMETRY` messages of another program fit the vehicle. `latitude_deg`, `longitude_deg` and `height_m` are the origin on the Earth, and a vehicle in a local frame has none of them. `position_sigma_m`, `velocity_sigma_m_s` and `attitude_sigma_deg` are the uncertainties for a program that states none, and `drift_percent` is added to all. `gravity_aligned = false` is for a program that doesn't know which way is down, and `later_s` shifts its times |
| `[mavlink.odometry.start]` | none | Where the vehicle stands before its flight: `north_m`, `east_m`, `up_m` and `heading_deg`. For a program that counts from where it was started |
| `[mavlink.odometry.sensor]` | the vehicle's middle | Where the sensor sits and how it is turned: `forward_m`, `right_m`, `down_m`, where its `x_axis` and `z_axis` point (`"ahead"`, `"back"`, `"right"`, `"left"`, `"up"` or `"down"`), and `roll_deg`, `pitch_deg` and `heading_deg` on top of that |

Such a flight can't be repeated bit for bit, because what comes over the network comes when it comes.

## Planning a mission

Set `[route]` in a flight config and run it with `brant fly` to plan a mission around hills and fences before take-off.
For a separate route file, use:

```toml
[route]
file = "examples/route.toml"
```

The planned flight takes off, flies around the obstacles, loiters at the goal, returns the same way and lands.
The route file names the vehicle, goal, expected wind, hills and fences. If there is no route, the error says what
blocks it. The [flight guide](../../docs/guides/cli/fly.md#plan-a-route-around-hills-and-fences) shows how to run it.

An explicit mission file has the items of the mission and the fences. The corners of the fences are in metres from `[source.start]`, and
stay there. The items are in metres from where the vehicle believes that it stands when it is armed, which is off by the
error of GNSS. So let the clearance cover that error, too:

```toml
[[item]]
kind = "take-off"
height_m = 60

[[item]]
kind = "waypoint"
north_m = 800
east_m = 300
height_m = 100

[[item]]
kind = "loiter"
seconds = 60
radius_m = 200      # a fixed-wing circles, and a multirotor hovers

[[item]]
kind = "return"

[[item]]
kind = "land"

[[fence]]
kind = "keep-in"    # or "keep-out"
corners_m = [[-1500, -1500], [2500, -1500], [2500, 1500], [-1500, 1500]]
```

To fly it, name it under `[mission]` in the config of a [flight](#flying-a-mission). In code,
`brant_cli::plan::plan_mission` does the same, and `plan_route` finds only the way from one place to another.

One rule says whether a leg can be flown: it stays far enough from every fence and from the ground, it isn't too steep,
and it is long enough for the vehicle to settle on it. All of that comes from what the vehicle's autopilot says that it
can do. A vehicle turns only when it has passed a corner and then swings out, further with the wind from behind, so the
distance from the fences is two radii of its turn, 1.5 s of flight and the clearance that is asked for. The route goes
over hills only as high as the vehicle can fly at its speed, and round those that are higher.

A fixed-wing also needs room for its circle round the goal, and level ground around the start. Its landing begins on a
circle and goes against the wind, whichever way that blows, so nothing may be within 770 m of the start, plus the room to
turn. The way back follows the same route, but higher: if a vehicle is told to return, it first climbs where it is. The
plan doesn't leave a fixed-wing room to circle there.

## Driving through rooms

```bash
brant drive --to 7.5,9.5 --to 3,13.5
```

A small robot with a lidar is steered through an office that it doesn't know, and maps it. Then it drives to each `--to`, north and east
in metres, by its own map. `target/drive`, or the folder of `--output`, gets a log, a plot and the map. `--rooms` names a floor plan of your
own, and another `--seed` gives other errors of the sensors. The command fails if the robot gives a goal up, stops or touches a wall.
With a `[map]` in its config, the robot has the map of an earlier drive, and finds itself on it.
A config file can say all of that too, as in `drive examples/drive.toml`, and the command line wins over it. In
[`examples/drive.toml`](../../examples/drive.toml), there are the places to go to and the sensors. `[sensors]` is [that of a flight](#the-sensors), with
`[[sensors.odometry]]`, `[sensors.imu]` and a `[sensors.lidar]`, whose `model` is `"small"` or `"ld19"`. The robot needs a lidar and at
least one kind of odometry, and refuses other sensors. `solution_interval_s` of `[output]` is that of a flight, too. [The guide](../../docs/guides/cli/drive.md) has more. In code, `brant_cli::drive::run`
does the same, and `run_with` also takes in tags or whatever else finds the robot. A `Commander` drives it, as it flies an aircraft.

## Sailing a boat

```bash
brant sail examples/sail.toml
```

A boat with two propellers goes through a whole mission on simulated water, with a current and waves. Its config has the sections of a
flight, but for `[controller]` and `[[leg]]`, and these of its own:

| Section | Key | What it is | Default |
|---|---|---|---|
| `[source.current]` | `to_north_m_s`, `to_east_m_s` | how fast the water flows, and where to | still water |
| `[source.waves]` | `height_m` | the mean height of the highest third of the waves, from trough to crest | no waves |
| | `period_s` | the time from one crest to the next | required |
| | `towards_deg` | where they go, clockwise from north | required |
| `[vehicle]` | `kind` | `"two-propellers"`, the Otter | required |

A current that the boat can't make way against is refused. The log is `sail.mcap`, with the propeller speeds in `/extra/actuators`.
[The guide](../../docs/guides/cli/sail.md) has more. In code, `brant_cli::sail::run` does the same.

## Looking at block diagrams

```bash
brant diagram my_controller.rs --watch
```

This shows each `diagram!` of a Rust file in your browser, again each time you save it, and marks the wires that are wrong. Nothing is
compiled, so the types and units of the signals aren't checked. Without `--watch`, it prints the mistakes, and the exit code is 1 if
there is one. [The guide](../../docs/guides/cli/diagram.md) has more. In code, `brant_cli::diagram::Sheet` does the same.

The drawings are made by [Mermaid](https://mermaid.js.org), which is in the program. Its [licenses](src/diagram/page/mermaid-licenses.txt)
are also on the page.

## Logs

The log of a flight has the format of [`strapdown-cli`](https://github.com/jbrodovsky/strapdown-rs/blob/main/crates/strapdown-cli/README.md#logs), an
[MCAP](https://mcap.dev) file with JSON messages. `brant` adds channels of its own:

| Channel | What it has |
|---|---|
| `/extra/actuators` | what the autopilot set the actuators to |
| `/extra/path` | what the path asked for |
| `/extra/sources` | where the position came from, and how each source outside of the autopilot was getting on |
| `/extra/status` | the mode, the failsafe, the doubts and the failures. Only a mission has it, and each change is there |

The last two are the messages `OutsideStatus` and `Status` of `brant-msgs`. `strapdown replay` passes over all four, and
`brant_cli::fly::FlightRecord` reads them.

The log of a drive has the same format. `/odometry` has what the wheels measured, `/solution/wheels` where the robot is by its wheels
alone, or `/solution/motion` by other sensors in their place, `/solution/autopilot` where its navigation has it by all of them and the map, and `/extra/scan` each scan of the lidar and where it put the robot on its map. `brant_cli::drive::ScanRecord` reads the last.

A [hardware recording](../../docs/guides/vehicle/hardware.md) has what the sensors measured while no estimator was
running in `/extra/raw`. Read those events with `brant::logs::read_events`.

## License

Licensed under either the Apache License, Version 2.0 or the MIT license, at your option.
