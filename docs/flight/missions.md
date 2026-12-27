# Missions and failsafes

An `Autopilot` follows one leg. A `Commander` around it takes a vehicle through a whole flight, from disarmed on the
ground to disarmed on the ground.

## The layers

Each one knows only the one below it:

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

A `Mission` says what and not how, so a multirotor and a fixed-wing can fly the same one. In a file:

```toml
--8<-- "examples/demo/mission.toml"
```

## From arming to disarming

1. **Disarmed.** An [alignment](https://github.com/jbrodovsky/strapdown-rs/blob/v2/docs/navigation/alignment.md) finds out how the vehicle stands. `Disarmed::ready` lists
   everything that still keeps it from arming, and `Disarmed::noisy_imu` warns of an IMU that is noisier than stated.
2. **Armed.** `Request::Arm` starts the mission. The vehicle waits with its motors idle until it can trust its navigation, for some 2 to 3 s.
3. **In the air.** It can be asked to hold, go on, return or land. An answer comes at once, and a refusal has a reason.
4. **Down.** It disarms by itself and aligns again.

**The time of a loiter only counts while the vehicle is at its place.** For a multirotor, that is within 5 m of it, over the
ground and in height. A larger vehicle in gusts, or one with a worse navigation, may often be farther away. Then the loiter takes
longer, and it never ends if the vehicle never gets so close. If you build your own vehicle, set `hover_reach` in its
`MultirotorManoeuvres`.

!!! danger "Arming is the take-off"
    There is no other request. The mission begins as soon as the navigation can be trusted.

## Failsafes

| What goes wrong | What the vehicle does |
|---|---|
| A part fails for 0.14 s, so that there is no state, no attitude or no setting for the actuators | Its actuators go off, wherever it is |
| The navigation is lost: for some seconds, the position has been uncertain by 50 m, the height by 20 m or the tilt by 5° | It comes down level, until the navigation can be trusted again |
| It can't follow its path | It comes down level |
| It loses height and can't get back to its leg | It comes down level |
| It is on the wrong side of a fence | It returns |

If several go wrong at once, the first of them in the table counts. Everything else changes nothing. In particular:

- **Without GNSS, it flies on** until its position is uncertain by 50 m. In the demo it flies for 30 s like that, drifts
  by 32 m, and returns to its line. With [another source of positions](../guides/extending/outside.md), it can finish its mission.
- **If the receiver only knows its place and not its height, it flies on** and finishes its mission. The barometer holds the height.
- **If the computer that plans falls silent, it flies on.** The mission is stored in the vehicle.

A [robot on wheels](wheels.md#whole-missions) stops instead of coming down, and has no height to lose. A [boat](boats.md#missions) stops its
propellers and drifts.

## What nothing notices

- an IMU that is wrong but goes on, if there is only one. With [two or three](../guides/cli/multiple-imus.md), another takes over
- a heading that is wrong by more than the navigation says, as beside a magnet
- an empty battery, because there is none in the simulation yet

Geofences are fixed to the Earth: you give their corners in metres from an origin with a latitude and a longitude. The
places of a mission are measured from where the vehicle is armed. So if you arm it elsewhere, the mission moves and the
fences don't. A vehicle that is more than 100 km from the origin of its fences doesn't arm.

## In Brant

`Commander::step` takes the same events as an autopilot, and `Commander::request` a `Request`. The link to a second computer
is in [Firmware and messages](../guides/extending/firmware.md). To fly a mission from files, see [Fly](../guides/cli/fly.md).

## How far this was tested

In simulation only. In 20 flights with gusts, the x500 landed within 3 m of its start at less than 1 m/s. The Aerosonde
touched down within 60 m along and 10 m across, and about one landing in some hundred was harder than 1.5 m/s.
