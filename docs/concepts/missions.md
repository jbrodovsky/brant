# Missions and failsafes

An `Autopilot` follows one leg. A `Commander` wraps it to take a vehicle through a complete mission, from disarmed on the
ground to disarmed on the ground, and decides what to do when a sensor, part or geofence check fails.

## Explanation

### The layers

Each layer knows only the one below it:

```text
Request       arm, disarm, hold, continue, return, land
   |
Mode          take-off, mission, hold, return, land, descend
   |
Manoeuvre     wait, take off, line, loiter, climb, land, descend
   |          the vehicle knows how to fly it
Instruction   follow a leg, hold a command, set the actuators
   |          the autopilot
Actuators
```

A `Mission` says *what* to do and not *how*, so a multirotor, a fixed-wing aircraft, a rover and a boat can all run the
same mission format. In a file:

```toml
--8<-- "examples/demo/mission.toml"
```

In Rust, `Commander::step` takes the same sensor events as an `Autopilot`, and `Commander::request` accepts a `Request`.

### From arming to disarming

1. **Disarmed.** An [alignment](https://github.com/jbrodovsky/strapdown-rs/blob/main/docs/navigation/alignment.md) finds how
   the vehicle stands. `Disarmed::ready` lists everything still preventing arming, and `Disarmed::noisy_imu` warns of an
   IMU noisier than stated. Without a place on the Earth, a
   [local start](../guides/extending/outside.md#start-without-a-place-on-the-earth) takes its place.
2. **Armed.** `Request::Arm` starts the mission. The vehicle waits with its motors idle until it can trust its navigation
   (about 2 to 3 s with 1 Hz fixes).
3. **In the air.** The vehicle can be asked to hold, continue, return or land. Every request is answered immediately, and
   a refusal carries a reason. While it holds, another program can steer it with `Commander::steer`, such as one that finds
   the way through [rooms](../learn/rooms/driving.md). If that program falls silent, the vehicle holds where it is.
4. **Down.** It disarms automatically and aligns again.

**Loiter time only counts while the vehicle is at its place.** For a multirotor, that means within 5 m horizontally and in
height. A larger vehicle in gusts, or one with noisier navigation, may stay farther out so the loiter takes longer—or never
ends. Adjust `hover_reach` in `MultirotorManoeuvres` for your vehicle.

!!! danger "Arming is the take-off"
    There is no separate take-off request. The mission begins as soon as the navigation can be trusted.

### Failsafes

| What goes wrong | What the vehicle does |
|---|---|
| A part fails for 0.14 s (`LASTING_FAILURE`), so there is no state, no attitude or no actuator setting | Its actuators go off, wherever it is |
| Navigation is lost: for some seconds, position is uncertain by 50 m, height by 20 m or tilt by 5° | It comes down level, until navigation can be trusted again. [Without a height](../guides/cli/any-sensors.md#without-a-height), it touches down harder |
| It cannot follow its path | It comes down level |
| It loses height and cannot get back to its leg | It comes down level |
| It is on the wrong side of a fence, above its ceiling or below its floor | It returns |

If several conditions trigger at once, the first row in the table wins. Everything not in the table changes nothing:

- **Without GNSS, it flies on** until position uncertainty reaches 50 m. In the demo it flies for 30 s without GNSS,
  drifts 32 m, and returns to its line. With [another source of positions](../guides/extending/outside.md), it can finish its
  mission. The [`[failsafe]`](../guides/cli/any-sensors.md#set-the-limits) section of a config changes the 50 m.
- **If the receiver knows position but not height, it flies on** and finishes its mission; the barometer holds height.
- **If the companion computer falls silent, it flies on.** The mission is stored in the vehicle.

A [robot on wheels](../learn/flight/wheels.md#whole-missions) stops instead of coming down and has no height to lose.
A [boat](../learn/flight/boats.md) stops its propellers and drifts.

### In a room or a harbour

The table is the same in a [local frame](frames-and-units.md#rooms), which
[`[navigation]`](../guides/cli/navigation-frame.md) chooses in a config file, but 50 m would be far too much. With `indoor_lost_limits`, the
navigation of a multirotor is lost once its position is uncertain by 15 cm or its height by 25 cm. With `otter::harbour_lost`, that of the
boat is lost at 2 m. Both act when that has lasted for a second, and not for 5 s as outdoors.

| What is lost | x500 | Otter |
|---|---|---|
| Position and heading | comes down after 3 to 4 s, stands after 6 to 8 s | stops after 2.5 s, or after 2 minutes with a log for its speed |
| Height, beside a flat lidar | comes down after 9 to 10 s, stands after 12 to 14 s | needs none |
| One of two sensors for the height | flies on | |
| All but the IMU | as without a position | stops after 3 s |
| The IMU, or everything | motors off after 0.14 s | everything: stops after 0.4 s; only the IMU: sails on |

**Leave room ahead and beside the way.** A vehicle goes on with its mission until its navigation is lost, and it is still moving then.
Without a position, it doesn't notice that it drifts, either. The simulated vehicles, at 1 m/s and without wind, came to a stop this far from
where they were at the loss:

| What is lost | x500 ahead | x500 beside | Otter ahead | Otter beside |
|---|---|---|---|---|
| Position and heading | 7 m | 1.5 m | 4.5 m, in waves of 30 cm 6 m | 0.5 m, in waves 4 m |
| Height, beside a flat lidar | 13 m | 1 m | | |

Without its height, the x500 still sees its place and follows its mission for those 9 s. With a log, the boat gets lost slowly: after 2
minutes in waves, it was up to 14 m beside its line. In a small room, fly slowly and have a second source.

**A short gap changes nothing.** Both flew or sailed on through gaps of 2 s in their fixes. With gaps of 3 s they may stop, and go on
when they see their place again. Give a multirotor at least two fixes per second.

**A fence holds until the navigation is lost, and not after that.** In the seconds before, it is as exact as the navigation.

### Geofences and origins

Geofences are fixed in the frame that the vehicle navigates in. On the Earth, their corners are given in metres from an origin latitude and
longitude, with `Fences::new`. In a [local frame](frames-and-units.md#rooms), they are given in metres from the origin of the frame, with
`Fences::local`.

Mission waypoints are measured relative to where the vehicle is armed, in both frames. If you arm elsewhere, the mission moves with the vehicle
while the fences stay fixed.

A vehicle refuses to arm more than 100 km from the origin of its fences or of its local frame, and if its fences are for the other kind of frame.

#### Volumes

A `keep-out` can have a `bottom_m` and a `top_m`, or in Rust be a `Geofence::keep_out_volume`. A vehicle may fly over it and under it:

```toml
# In a mission file: a house of 30 m.
[[fence]]
kind = "keep-out"
corners_m = [[300, 0], [340, 0], [340, 40], [300, 40]]
top_m = 30
```

The way back counts, too. A vehicle can turn back from anywhere, and climbs there to its return height, or to the higher end of the line that
it was on. So it isn't armed for a mission that passes below a volume if one of these heights is in it or above it. A robot on wheels or a boat passes below whatever begins above its
start. A [planned route](../guides/cli/fly.md#plan-a-route-around-hills-and-fences) goes a way around a volume, and never one over it or under it.

**A vehicle returns in a straight line, and not around a fence.** The check before arming knows where a mission leads, and no more. Whoever
flies by hand to the other side of a `keep-out` and then asks for a return has the vehicle fly right across it: bring it back first.

#### Floor and ceiling

`HeightLimits` say how low and how high a vehicle may fly. They belong to its `Fences`, and count from the same origin:

```toml
# In a mission file, in metres.
[heights]
floor_m = 20
ceiling_m = 120
```

The vehicle isn't armed for a mission that leads out of them, or if the height of its way back is above its ceiling, even if
the mission has no waypoint to return from: it climbs there after a descent, too. `brant fly` returns 80 m
high outdoors, and 1.5 m high in a room. In flight, the limits have no margin, as a fence has none: leave as much room as the
vehicle may be off its height. The floor doesn't hold while it takes off, climbs back, returns or lands.

A robot on wheels and a boat have no height, so the limits mean nothing to them.

## Limits

### What nothing notices

- **A single IMU that is wrong but keeps running.** With [two or three IMUs](../guides/cli/multiple-imus.md), another takes
  over.
- **A heading wrong by more than the navigation reports**, such as near a magnet.
- **A loss of height in a room.** The check for that looks for 20 m. While another program steers a vehicle, nothing checks its height
  outdoors, either.
- **A table, if a range finder alone shows the height.** The navigation takes the table for the floor, and the vehicle climbs by itself. If a
  failsafe does bring it down, the descent can miss the landing, and the vehicle can climb again, without an end.
  [Fly in a room](../guides/extending/outside.md#fly-in-a-room) has the numbers, and what to do about it.
- **An empty battery**, because no battery is modelled in the simulation yet.

### How far this was tested

In simulation only. In 20 flights with gusts, the simulated x500 landed within 3 m of its start at less than 1 m/s. The
simulated Aerosonde touched down within 60 m along-track and 10 m cross-track, and about one landing in a hundred was
harder than 1.5 m/s.

## Related pages

- [Multirotor](../learn/flight/multirotor.md) and [Fixed-wing](../learn/flight/fixed-wing.md): fly missions from the CLI.
- [Robots on wheels](../learn/flight/wheels.md) and [Boats](../learn/flight/boats.md): ground and surface missions in Rust.
- [Many vehicles](../learn/flight/many.md): run multiple `Commander` instances with shared geofences.
- [Sources of positions](../guides/extending/outside.md#fly-in-a-room): fly in a room or sail in a harbour without GNSS.
- [Fly](../guides/cli/fly.md): run missions from config files.
- [Firmware and messages](../guides/extending/firmware.md): link a companion computer to a `Commander`.
- [When a part fails](failures.md): per-step fault handling inside `Autopilot`.
- [Flight settings](../reference/flight-settings.md): `CommanderConfig`, `lost_limits` and manoeuvre settings.
