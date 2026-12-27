# Fixed-wing

Launch a simulated Aerosonde fixed-wing aircraft, fly an orbit through a 30 s GNSS outage, and land against the wind.

## Before you start

Install `brant` (see [Getting started](../getting-started.md)) and read [Multirotor](multirotor.md).
For why airspeed comes first, how banking and total energy control work, and how the flare is computed, see
[How a fixed-wing aircraft flies](../../concepts/fixed-wing.md).

## Steps

1. In Rust code, `FixedWing` is the `Vehicle`, commanded with a `CourseSpeedHeight`. Its torque goes to the ailerons,
   elevator and rudder, whose effect grows with dynamic pressure. See [Flight settings](../../reference/flight-settings.md#preset-vehicles)
   for the `aerosonde` preset.

2. Run the fixed-wing demo from the command line:

    ```bash
    brant fly examples/demo/fixed-wing.toml
    ```

## Check the result

The Aerosonde, with a wingspan of 2.9 m, is thrown from a launcher, circles for 60 s around the waypoint, and comes back
while losing GNSS for 30 s:

![Seen from above: the launch to the north, a circle around the waypoint, the way back, and a circle that leads into the landing](../../figures/demo_fixed_wing.svg)

```text
It touched the ground at 236.6 s, 10.9 m from its place (10.9 m along its way and 0.5 m across), at 0.49 m/s down and with a bank of 1 degrees.
```

The aircraft has the wind behind it when it turns onto its lines, so it swings out there.

![The height follows the path closely. The airspeed stays near 25 m/s until the flare.](../../figures/demo_fixed_wing_height.svg)

## Limits

- **A motor that is gone.** The aircraft tries to hold its height and gets slower than its stall speed. A `Commander`
  notices the lost height after some 20 s and lets it glide down. Lower down, the ground comes first.
- **An airspeed that is wrong but possible.** The `Commander` watches the height for that, too. If the airspeed sensor
  gives no reading or an impossible one, the aircraft falls back to cruise airspeed and banks by at most 30°
  (`Status::airspeed` reports this).
- This flight runs in simulation only.

## Next

- [Robots on wheels](wheels.md): run the same autopilot on flat ground with five sensor sets.
- [How a fixed-wing aircraft flies](../../concepts/fixed-wing.md): course-to-bank, TECS, airspeed fallback and landing flare.
- [Missions and failsafes](../../concepts/missions.md): how a `Commander` handles lost height and lost navigation.
- [Fly](../../guides/cli/fly.md) and [Flight settings](../../reference/flight-settings.md): config options and Rust settings.
