# Boats

Sail a simulated two-propeller boat through a mission in a current and a GNSS outage from a Rust program.

## Before you start

Have a source checkout with Rust installed and read [Robots on wheels](wheels.md).
To sail a boat from a config file without writing Rust, use [`brant sail`](../../guides/cli/sail.md).
For how differential-propeller steering and position holding in a current work, see
[How a two-propeller boat steers and holds position](../../concepts/boats.md).

## Steps

1. Assemble the boat's parts. The module `otter` has the numbers for the Otter of Maritime Robotics, a boat of 2 m:

    ```rust
    --8<-- "crates/brant-examples/examples/boat_mission.rs:pilot"
    ```

    | Part | For a boat |
    |---|---|
    | What turns forces into propeller speeds | `PropellerBoat` |
    | How it sails each part of a mission | `PropellerBoatPilot` |
    | What turns it to its heading and keeps its speed | `PidSteering` |
    | What steers it along a line | any `CourseLaw`; `IntegralLineOfSight` learns the current |

    For a boat of your own, begin with its size and propellers in `PropellerBoatProperties`
    (see [Flight settings](../../reference/flight-settings.md#boats)). A boat with a rudder needs a
    [`Vehicle` of its own](../../guides/extending/parts.md#vehicles-that-dont-fly).

2. Run the `boat_mission` example. The water flows to the north-east at 0.4 m/s, and GNSS is gone from 35 s to 90 s:

    ```bash
    cargo run --release -p brant-examples --example boat_mission
    ```

## Check the result

The boat stops its propellers and drifts when navigation becomes too uncertain, then resumes its mission once GNSS returns:

```text
  0.0 s: finds out where it is
 12.0 s: ready, so it is armed and let go
 12.0 s: takeoff
 12.0 s: mission
 56.9 s: descend, because the navigation is lost: the position is too uncertain
 90.0 s: mission
228.8 s: return
341.0 s: land
351.0 s: disarmed
4.2 m from where it started
```

![The boat leaves its line when it has no GNSS, stops, drifts with the current, and goes back to its line when the fixes come again](../../figures/boat_mission.svg)

The mode names are those of an aircraft: in `descend`, the boat drifts.

It was 28 m off its line when it stopped. The 10 m limit in `lost_limits` is a standard deviation, so the true error is
often larger; this is one of the worst of 24 runs with different noise. If there is no room for that, lower `position` in
`lost_limits`.

## Limits

- **It has only sailed in simulation.**
- **It sees nothing.** An aircraft flies over an island, and the boat runs aground. Plan its mission for the water, with
  [fences](../../concepts/missions.md#failsafes) around what it has to keep away from.
- **It needs a speed in reserve.** The Otter's missions are at 1.5 m/s, about half of what it can do. In a current from
  ahead, it needs the rest.
- **This one has to lie still until it is armed**, because its navigation begins then. In the simulator, `moored()` holds it. A boat that
  can't lie still [starts while it moves](../../guides/extending/alignment.md).
- **The waves only rock it.** In the simulation, they are too long and low to swamp or to capsize it, whatever you ask for.

## Next

- [Many vehicles](many.md): fly multiple independent vehicles in one process.
- [How a two-propeller boat steers and holds position](../../concepts/boats.md): mission mapping and holding a place in a current.
- [Sail without GNSS](../../guides/extending/outside.md#sail-without-gnss): navigate in a basin or a harbour from a pose that you assign.
- [Sail](../../guides/cli/sail.md): run a boat mission from a config file.
- [Flight settings](../../reference/flight-settings.md): `PropellerBoatProperties`, `PropellerBoatManoeuvres` and `otter`.
