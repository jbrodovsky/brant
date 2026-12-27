# Boats

A boat with a propeller on each side turns because one pushes harder than the other. It goes through whole [missions](missions.md) with the
same commander and navigation as an aircraft. [`brant sail`](../guides/cli/sail.md) does that from a config file. This page is about doing it in
your own program.

**It has only sailed in simulation.**

## The parts

| Part | For a boat |
|---|---|
| What turns forces into propeller speeds | `PropellerBoat` |
| How it sails each part of a mission | `PropellerBoatPilot` |
| What turns it to its heading and keeps its speed | `PidSteering` |
| What steers it along a line | any `CourseLaw`. `IntegralLineOfSight` learns the current |

The module `otter` has the numbers of each for the Otter of Maritime Robotics, a boat of 2 m:

```rust
--8<-- "crates/brant-examples/examples/boat_mission.rs:pilot"
```

For a boat of your own, begin with its size and its propellers, in `PropellerBoatProperties`. The docs of each function in `otter` say how
its numbers were found. A boat with a rudder needs a [`Vehicle` of its own](../guides/extending/parts.md#vehicles-that-dont-fly).

## Missions

**It takes the same mission as an aircraft, and leaves out the heights.**

| In the mission | What the boat does |
|---|---|
| Take-off | goes on at once |
| Waypoint, return | sails there in a straight line, and slows down before it |
| Loiter | holds its place for that time |
| Land | holds its place for 10 s, so that somebody can moor it, and is disarmed |

**When its navigation is lost, it stops its propellers and drifts.** If the navigation comes back within two minutes, it goes on. If not, it
is disarmed. It counts as lost when its position is uncertain by 10 m. An aircraft goes on until 50 m, because it can't just stop.

## How it holds its place

A boat with two propellers can't push sideways. So it lies as if at anchor, up to 4 m from its place. Within that distance it only tries not
to move. If the current carries it farther away, it points to its place and pulls back. So it soon lies along the current, where it can push
against it.

## Example

```bash
cargo run --release -p brant-examples --example boat_mission
```

The water flows to the north-east at 0.4 m/s. GNSS is gone from 35 s to 90 s:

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

![The boat leaves its line when it has no GNSS, stops, drifts with the current, and goes back to its line when the fixes come again](../figures/boat_mission.svg)

The names of the modes are those of an aircraft: in `descend`, the boat drifts.

It was 28 m off its line when it stopped. The 10 m are a standard deviation, so the true error is often larger. This is one of the worst of
24 runs with other noise. If there is no room for that, lower `position` in `lost_limits`.

## What to look out for

- **It sees nothing.** An aircraft flies over an island, and the boat runs aground. Plan its mission for the water, with
  [fences](missions.md#failsafes) around what it has to keep away from.
- **It needs a speed in reserve.** The Otter's missions are at 1.5 m/s, about half of what it can do. In a current from ahead, it needs the
  rest.
- **It has to lie still until it is armed,** as every vehicle does, because its navigation begins then. In the simulator, `moored()` holds it.
  On rough water at a loose rope, that is still untried.
- **The waves only rock it.** In the simulation, they are too long and low to swamp or to capsize it, whatever you ask for.
