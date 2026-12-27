# Concepts

Understand how Brant divides a vehicle into parts, what its measurements mean and what it does when something fails.
These explanations give the reasoning behind the [tutorials](../learn/index.md) and [task guides](../guides/index.md).

- [How the parts fit](parts.md): the loop, the interchangeable parts and the crates.
- [Frames and units](frames-and-units.md): coordinates, heights and measurement units.
- [When a part fails](failures.md): continuing the loop and reporting what stopped working.
- [Missions and failsafes](missions.md): mission layers, arming lifecycle, failsafe priorities and geofences.
- [How path following works](paths.md): line-of-sight steering and course laws.
- [How a multirotor flies](multirotor.md): position-to-rotor control, heading priority and landing detection.
- [How a fixed-wing aircraft flies](fixed-wing.md): course-to-bank, total energy control, airspeed fallback and flare.
- [How a robot on wheels navigates and holds position](wheels.md): sensor silence, arrival hysteresis and mission mapping.
- [How a two-propeller boat steers and holds position](boats.md): differential thrust and holding position in a current.
- [Mapping and loop closure](mapping.md): scan matching, loop closure and steering in the local frame.
- [Room routing](room-routing.md): fast marching travel times and dynamic window arc selection.
- [Car paths](car-paths.md): hybrid A* with Dubins curves and path shortening.
- [Position sources and ranking](position-sources.md): how incoming position messages are checked and which source leads.
- [Design decisions](../design.md): choices, tradeoffs and what belongs in the sibling crates.
