# When a part fails

An aircraft needs its actuators set whatever happens. So `Autopilot::step` never fails: it always returns settings, and its
`Status` says which part failed, why and since when.

## Explanation

### What goes on

| What fails | What goes on |
|---|---|
| One sensor event, while there is a state for the present time | everything |
| The path, or the vehicle with its command | the vehicle keeps the attitude and the thrust that it wanted last |
| The attitude law, or the mixing | the actuators stay as they were set last |
| There is no state for the present time | the last thrust, with no torque |
| The airspeed, for a vehicle that needs it | everything, with [some care](fixed-wing.md#flying-without-an-airspeed-sensor) |

**This bridges a short failure.** After a longer one, something else has to act. In a whole mission, that is the `Commander` with
its [failsafes](missions.md#failsafes). If you use an `Autopilot` alone, it is your program: look at `Status::state`.

### Why a clock drives the step

A step that only comes with an IMU sample doesn't come when the IMU falls silent. Then nobody notices, and the actuators stay as
they are. With a clock, the vehicle isn't turned any more until the next sample, and the status says since when there has been none.

[Handle timing and driver failures](../guides/extending/failures.md#call-step-from-a-clock) gives the procedure for
calling `step` from a clock, the simulated IMU dropout measurements and the timing rules for drivers.

### With several IMUs

[`RedundantIns`](https://github.com/jbrodovsky/strapdown-rs/tree/main/docs/navigation/several-imus.md) is an estimator that has one
for each IMU, and goes over to another one if an IMU stops or is wrong. The autopilot takes it in the place of an `Ins`. Such an
estimator goes by the clock: its state is that of the present, whichever sample came last. So the step comes when it always does,
also after the first IMU has failed. [`brant fly`](../guides/cli/multiple-imus.md) lets IMUs fail in simulation.

### Without an IMU

A robot with wheel encoders or motion capture may have no IMU. Then the clock alone drives control. If nothing has shown the motion
for a quarter of a second, there is no state, and [the robot stops](wheels.md#clock-driven-loop-and-sensor-silence).

## Limits

- Holding the last attitude, thrust or actuator settings only bridges a short failure; prolonged faults require
  `Commander` failsafes or application logic that watches `Status::state`.
- **A clock is no help if the IMU stops for good.** Without a torque, a vehicle goes on turning as fast as it did. In
  simulation, the first x500 turned over 0.33 s after the last sample. Surviving a permanent IMU failure requires a
  second IMU with `RedundantIns`.
- A wheel-encoder or motion-capture robot without an IMU stops once a quarter of a second passes with no motion update.

## Related pages

- [Handle timing and driver failures](../guides/extending/failures.md): call `step` from a clock and report timing gaps
  from a driver.
- [Missions and failsafes](missions.md): what a whole flight does about a failure, and what nothing notices.
- [Sources of positions](../guides/extending/outside.md): how a flight goes on without GNSS.
- [Design decisions](design.md): why a step never fails and why a clock drives it.
