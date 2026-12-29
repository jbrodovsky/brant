# Plan a mission around obstacles

Generate a flyable mission file to a goal and back around forbidden fences and over or around hills.

## Before you start

Install `brant` by following [Getting started](../../learn/getting-started.md#install). Prepare a route TOML file describing the
vehicle, start, goal, fences and hills in metres from the start (use `examples/route.toml` or generate one with
[`brant setup route --guided`](setup.md)):

```toml
--8<-- "examples/route.toml"
```

## Steps

1. Run `brant plan` on the route file and write the mission with `-o`:

   ```bash
   brant plan examples/route.toml -o target/mission.toml
   ```

   An A* search finds a grid path and straightens legs that stay clear of fences and ground, respect the vehicle's climb
   and descent limits and give the vehicle enough distance to settle. Clearance from each fence includes two turn radii,
   1.5 s of flight and your configured `clearance_m` so the vehicle does not swing into a fence at corners. Hills higher
   than the vehicle can climb are bypassed rather than blocking the rest of the map.

2. Name the generated mission in a [`brant fly`](fly.md) config:

   ```toml
   [mission]
   file = "target/mission.toml"
   ```

   The waypoints count from where the vehicle is armed, and the corners of the fences from `[source.start]`. In a
   [local frame](navigation-frame.md#place-the-fences), the corners count from the origin of the frame instead. A plan with fences
   only fits there if the vehicle starts at the origin.

See the [command-line reference](../../reference/cli.md#brant-plan) for CLI options and the
[`plan` config reference](../../reference/config-plan.md) for all route keys, units and defaults.

## Check the result

`brant plan` prints the waypoint count and outbound distance:

```text
target/mission.toml: 3 waypoints, 3.93 km to the goal
```

If no flyable route exists, `brant plan` exits with an error naming what blocked the path and leaves any previous output
file untouched.

## Limits

- **Hills exist only in the planner.** The flight simulator's ground is flat, so terrain clearance is enforced during
  planning rather than simulated as 3D terrain during `brant fly`.

## Next

- [Fly the planned mission](fly.md) with `brant fly`.
- Look up route keys and the JSON schema in the [`plan` config reference](../../reference/config-plan.md) and CLI options
  in the [command-line reference](../../reference/cli.md#brant-plan).
