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

A flight that crashes or doesn't end stays in all of them.

The config is that of `brant fly`, with a multirotor and a mission. The mission is a take-off, waypoints with at most one
loiter among them, and a landing. A `return` is refused, because the two go different ways back, and so is a `[[fence]]`, because PX4 isn't told of it.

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
- Since PX4 starts later, it doesn't meet the same gust at the same waypoint. That is what the many seeds are for.
- The simulator was made for Brant. PX4's own simulator has the same x500, but this one isn't it.

## The scores

Along the route, every metre counts once: how far the vehicle was beside the route, and on its level legs, how far above or
below it. Where the route climbs, the height doesn't count, because a mission doesn't say how to climb: Brant flies
straight to the next waypoint, and PX4 climbs first and then flies level. The stop, the
landing and the time in the air have their own scores. A mission is flown whole if the vehicle came to the end of the route and touched
the ground within 10 m of its place, with less than 2 m/s. A wrong height or place that comes from the receiver counts here
too, because the vehicle truly was there.

The other scores compare what each autopilot *believed* with the truth: how wrong its position was, and whether it knew.
[`uncertainty`] says what they mean.

## Results

[`results/all-sensors.csv`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-compare/results/all-sensors.csv) has
30 flights of each through `comparisons/box.toml`, where every sensor works all the time.
