# brant-compare

Flies one mission with Brant and with [PX4](https://px4.io), in the same simulated world, and compares how they did. The
vehicle is an x500 quadcopter, the only one that both know. With each seed, both get the same wind and the same sensor
errors, and only the truth of the simulator judges them.

PX4 runs as a program of its own, as it would on a flight controller. It gets its measurements over MAVLink and says over
MAVLink how fast the rotors should turn. No code of PX4 is in here, and Brant doesn't need it.

## Running it

Build PX4 1.18.0 once, somewhere outside this repository. It needs CMake, Ninja, a C++ compiler and Python:

```bash
git clone --depth 1 --branch v1.18.0 https://github.com/PX4/PX4-Autopilot px4
cd px4
git submodule update --init --recursive --depth 1
pip install -r Tools/setup/requirements.txt
make px4_sitl_default
```

Then, from the root of this repository:

```bash
cargo run --release -p brant-compare -- crates/brant-compare/comparisons/box.toml \
    --px4 <px4>/build/px4_sitl_default --seeds 30 --jobs 4
```

It prints a summary, and leaves this in `target/compare`:

| File | What is in it |
|---|---|
| `flights.csv` | one line per flight, with every score |
| `summary.md` | the median and the worst of each score |
| `brant-<seed>/`, `px4-<seed>/` | the log of each flight, and its true way as `track.csv` |

A flight that crashes or doesn't end stays in all of them. One with PX4 ends when the vehicle
lies on its side on the ground, whatever PX4 does next.

The config is that of `brant fly`, with a multirotor and a mission. The mission is a take-off, waypoints with at most one
loiter among them, and a landing. A `return` is refused, because the two go different ways back, and so is a `[[fence]]`, because PX4 isn't told of it.

## Making it harder

These take something away from both autopilots alike. They can be combined, and the results name them.

| Option | What it does |
|---|---|
| `--gnss-outage <seconds>` | no fixes for so long, from 40 s after the lift-off of each autopilot |
| `--no-mag` | no magnetometer from then until the end |
| `--lost-after <seconds>` | another time for whatever is lost in flight |
| `--noisy-imu <factor>` | more noise in the IMU, all the time: 5 is what the config has, and 1 is a BMI088 on a table |
| `--tell-noise` | with it, Brant's estimator is told of that noise |
| `--imus <number>` | so many IMUs of the same kind, up to three, each with errors of its own. Both autopilots run a filter for each |
| `--imu-failure <kind>` | the first of them fails from 40 s after the lift-off until the end: it `stops`, `sticks`, `jumps` or `drifts` |
| `--late-gnss <seconds>` | how late the fixes come, up to the 0.3 s that PX4 can be told of. Both are told |

A sensor is lost in flight, and never missing from the start. Brant is told its heading there, within 2 degrees, while PX4
finds it with the magnetometer.

## What is the same for both

- The vehicle, its rotors, the wind with its gusts, and every measurement, with its error and its delay.
- The mission, measured from where each autopilot believes that it stands when it takes off.
- When a waypoint counts as reached: within 1 m. PX4's own default is 10 m, which would cut corners.
- What they are told of the receiver: how late it is, where its antenna is, and how uncertain each fix is.

PX4 flies with its own tuning for the x500. The program prints the few settings that it changes, and why. Brant flies with
what the config says.

## What isn't

- PX4's interface for simulators has no room for how uncertain the *velocity* of a fix is, and assumes 0.25 m/s. Brant
  reads the true number, 0.1 m/s on the level.
- PX4 stands on the ground for a minute before it is armed. If it is armed as soon as it lets itself be, its height is
  still metres off, and it keeps that error. Brant takes off once it has found out how it stands.
- Brant's estimator begins 3.5 m, 0.3 m/s and 2 degrees away from the truth. PX4 finds its place by itself, for which it has
  the minute on the ground.
- Brant's estimator is told that part of the receiver's error lasts for minutes. PX4 has no setting for that, so it takes
  each fix for a new error, and is surer of its place than it should be.
- PX4 has its own settings for the noise of the IMU, and they allow for much more than the simulated one has. Brant has
  that of the simulated IMU. If the IMU is noisier, Brant measures by how much before it takes off, and stays on the ground if it
  is more than five times.
- If the first IMU stops, PX4 answers only every 20 ms here, and its motors go on as they were in between. Its interface for
  simulators takes the time from that IMU's messages, so this may not be so on a real vehicle. The program waits for each of
  these answers by the time of the simulation, and stops with an error if one comes too late. Then use
  fewer `--jobs`.
- Since PX4 starts later, it doesn't meet the same gust at the same waypoint. That is what the many seeds are for.
- The simulator was made for Brant. PX4's own simulator has the same x500, but this one isn't it.

## A computer beside PX4

A vehicle can carry a second computer that tells PX4 what its own sensors can't, such as a position from a camera. For a program that
does that, implement `px4::Companion` and give it to `Px4::fly_with`. It gets every measurement when PX4 does, can keep a sensor for
itself, and sends PX4 any message of MAVLink. This example gives PX4 its position from the 40th second of the flight on, when GNSS is lost:

```sh
cargo run --release -p brant-compare --example position_from_outside -- <px4>/build/px4_sitl_default
```

It isn't part of any comparison here, since both autopilots get the same in those.

## The scores

**First come the flights that flew the whole mission.** An autopilot that gives up early has only its good part in the other
numbers, so those of two autopilots compare only if both came to the end. A warning isn't counted, but `flights.csv` has
it.

Along the route, every metre counts once: how far the vehicle was beside the route, and on its level legs, how far above or
below it. Where the route climbs, the height doesn't count, because a mission doesn't say how to climb: Brant flies
straight to the next waypoint, and PX4 climbs first and then flies level. The stop, the
landing and the time in the air have their own scores. A mission is flown whole if the vehicle came to the end of the route and touched
the ground within 10 m of its place, with less than 2 m/s. A wrong height or place that comes from the receiver counts here
too, because the vehicle truly was there.

The other scores compare what each autopilot *believed* with the truth: how wrong its position was, and whether it knew.
[`uncertainty`] says what they mean.

## Results

The folder [`results`](https://github.com/jbrodovsky/brant/tree/main/crates/brant-compare/results) has one file per case,
each with 30 flights of Brant and of PX4 1.18.0 through `comparisons/box.toml`.

| Case | Brant flew the whole mission | PX4 | Beside the route, Brant | PX4 |
|---|---:|---:|---:|---:|
| every sensor on | 30 | 30 | 0.76 m | 0.90 m |
| magnetometer lost | 30 | 30 | 0.76 m | 0.87 m |
| no GNSS for 10 s | 30 | 30, all after a failsafe | 0.79 m | 1.06 m |
| no GNSS for 30 s | 30 | 7, all after a failsafe | 3.33 m | |
| no GNSS for 60 s | 30, all after a failsafe | 0 | 3.71 m | |
| fixes 0.3 s late | 30 | 30 | 0.76 m | 0.87 m |
| IMU with four times the noise, nobody told | 30 | 30 | 0.75 m | 0.98 m |
| the same, Brant told | 30 | 30 | 0.75 m | 0.91 m |

The distances are the median RMS of the flights that came to the end, where at least half did.

With `--imus 3`, both run a filter for each IMU, and the first IMU fails in flight:

| Case | Brant flew the whole mission | PX4 | Beside the route, Brant | PX4 |
|---|---:|---:|---:|---:|
| all three work | 30 | 30 | 0.76 m | 0.83 m |
| the first one stops | 30 | 30 | 0.75 m | 0.82 m |
| it sends the same sample again and again | 30 | 30 | 0.75 m | 0.90 m |
| its gyroscope is off by 0.2 rad/s | 30 | 30 | 0.75 m | 0.99 m |
| its gyroscope gets worse by 0.01 rad/s every second | 30 | 30 | 0.76 m | 0.93 m |

**So neither is ahead when an IMU fails:** both go over to another one and fly on.

**What the outages show is mostly a decision.** PX4 gives up its mission about 5 s after the last fix and lands where it
is. Brant flies on until its position is uncertain by 50 m. Meanwhile it was up to 37 m off its route in an outage of
30 s, and 74 m in one of 60 s. Where that is too much, landing is the better choice.
