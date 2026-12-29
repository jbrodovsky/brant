# Multirotor

Fly a simulated x500 quadrotor through three lines and an orbit in gusts, and read its tracking error against the path.

## Before you start

Install `brant` (see [Getting started](../getting-started.md)) and read [Path following](paths.md).
For how a multirotor turns position errors into rotor speeds and why it gives up heading first, see
[How a multirotor flies](../../concepts/multirotor.md).

## Steps

1. In Rust code, `Multirotor` is the `Vehicle`. Its command is a `TrajectoryPoint` (a position, a velocity, an acceleration
   and a heading). `MultirotorProperties` describes the vehicle and `MultirotorResponse` sets how fast it reacts:

    ```rust
    let vehicle = Multirotor::new(&x500::properties(), &x500::response())?;
    ```

    It has four rotors in an X, numbered as in PX4: front right, back left, front left, back right.

2. Run the multirotor example from the command line:

    ```bash
    brant fly examples/multirotor.toml
    ```

## Check the result

An x500 flies three lines and an orbit in gusts and reports its cross-track and height errors per leg:

```text
leg  until (s)  off the leg, RMS (m)  largest (m)  off its height, RMS (m)  largest (m)
1         30.4                  0.48         1.26                     0.57         1.69
2         51.2                  0.86         3.32                     0.37         0.77
3         98.6                  0.44         1.17                     0.45         1.00
4        127.1                  0.60         2.28                     0.27         0.70
```

![The track of the four legs from above, with the fixes scattered around it](../../figures/fly_multirotor.svg)

The navigation itself is off by 0.8 m RMS in this flight, height included, so the control cannot be much closer than that.
The largest distances from the leg happen at the corners, where the vehicle has to brake.

## Limits

- This flight runs in simulation only; the numbers come from one simulated run with gusts and noisy sensors.
- The vehicle tracks its own navigation estimate, so tracking error is bounded below by the navigation error (0.8 m RMS here).
- `Multirotor` assumes four rotors in a PX4 X layout; other airframes need a custom `Vehicle` implementation.

## Next

- [Fixed-wing](fixed-wing.md): fly a fixed-wing aircraft through a GNSS outage.
- [How a multirotor flies](../../concepts/multirotor.md): control chain, saturation priority and landing detection.
- [Missions and failsafes](../../concepts/missions.md): how a `Commander` runs a whole flight.
- [Fly in a room](../../guides/extending/outside.md#fly-in-a-room): navigate by a lidar or by tags, without GNSS.
- [Fly](../../guides/cli/fly.md) and [Flight settings](../../reference/flight-settings.md): config options and Rust settings.
