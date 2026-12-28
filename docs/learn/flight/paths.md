# Path following

Follow a straight line or an orbit with a `PathFollower`, and check that the vehicle stays within about a metre of both legs.

## Before you start

Read [Flight](index.md) for the autopilot pipeline, and have a source checkout with Rust installed if you want to run the
`autopilot` example. For the equations behind the path laws, see [How path following works](../../concepts/paths.md).

## Steps

1. Define a `Leg` (either a line or an orbit) using `PathPoint` coordinates (north and east on the plane, and height
   above the ellipsoid) and hand it to the autopilot:

    ```rust
    let line = Leg::Line { from: start, to: corner };
    let orbit = Leg::Orbit { center, radius, direction: Turn::Right, turns: Some(1.0) };
    autopilot.follow(line, speed)?;
    ```

    The path law steers seen from above. The follower adds the height along the leg and tracks how much way is left.

2. Run the `autopilot` example from [Flight](index.md#example), which follows both a line and an orbit with `VectorField`:

    ```bash
    cargo run --release -p brant-examples --example autopilot
    ```

3. To swap in a different path law (`LineOfSight`, `IntegralLineOfSight`, `VectorField` or `PurePursuit`), pass it when
   building `PathFollower`. To implement a custom path law, see [Parts of your own](../../guides/extending/parts.md).

## Check the result

`autopilot` prints the end of both legs and stays within about a metre of the line and orbit in a 5 m/s wind:

```text
20.6 s: at the end of the line, 100.4 m north, -0.1 m east, 160.5 m high
58.3 s: at the end of the orbit, 100.3 m north, -0.0 m east, 159.5 m high
```

If you pass a leg that the vehicle cannot fly—such as an orbit too tight for its speed—`follow` returns an error explaining
why instead of accepting the leg.

## Limits

- `follow` checks geometry against the vehicle's turn capability, not the wind. In a wind of a quarter of its airspeed, a
  fixed-wing aircraft needs 1.6 times the still-air turn radius.
- The choice of path law matters most for a fixed-wing aircraft, which reaches its leg by course alone. A multirotor holds
  its leg with position control, where the path law makes little difference.
- The `autopilot` example runs in simulation only.

## Next

- [Multirotor](multirotor.md): fly a multirotor along lines and an orbit.
- [Fixed-wing](fixed-wing.md): fly a fixed-wing aircraft where course-based path following matters.
- [How path following works](../../concepts/paths.md): line-of-sight geometry and the four `CourseLaw` options.
- [Flight settings](../../reference/flight-settings.md): vehicle and path-law settings.
