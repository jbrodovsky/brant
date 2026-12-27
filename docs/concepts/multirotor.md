# How a multirotor flies

A multirotor can push only along its own up axis, so it moves horizontally by tilting. Understanding how Brant turns a
position error into four rotor speeds explains why heading is sacrificed before tilt when the motors saturate.

## Explanation

### From position error to rotor speeds

Brant breaks multirotor control into four steps:

1. **Position error to force.** Compute the force vector that brings the vehicle to its target `TrajectoryPoint`, carries
   its weight and holds against steady wind (which the controller learns over time).
2. **Force to attitude.** Align the up axis with that force vector and the nose with the wanted heading. The thrust is the
   component of the force along the up axis.
3. **Attitude to torque.** An `AttitudeLaw` (`AttitudeController` or `PidAttitude`) turns the attitude error into a body
   torque.
4. **Torque to motors.** Each rotor produces thrust $k\,w^2$ at speed $w$. Opposing pairs tilt the frame, and the drag of
   the two rotors spinning the same way yaws it. Four equations give the four rotor speeds.

Position control, attitude control and the weighted least-squares mixer that shares torque among the motors all come from
[regulate](https://jbrodovsky.github.io/regulate/).

### Saturation and heading priority

If the motors cannot deliver all the thrust and torque requested at once, something has to give. Brant gives up heading
first, because a multirotor flies well with its nose in any direction, but not upside down. When the actuators saturate,
the unfulfilled torque is reported back to the attitude law so its integral does not wind up.

### Landing detection

During landing, the multirotor descends quickly while the ground is far away and slowly near it, using the range finder or
the navigation estimate, whichever says the ground is closer. Once it stops sinking, it commands thrust equal to only a
fifth of its weight. In the air it would fall; if it stays where it is for half a second, it counts as standing on the
ground and sets the motors to idle.

## Limits

- `Multirotor` models four rotors in an X numbered as in PX4 (front right, back left, front left, back right). Other
  airframes require a custom `Vehicle`.
- Control accuracy cannot beat the navigation estimate: in the simulated x500 flight, navigation error is 0.8 m RMS, which
  sets the floor on path tracking.
- Landing detection and closed-loop flights have been tested in simulation only.

## Related pages

- [Multirotor](../learn/flight/multirotor.md): fly a simulated x500 through lines and an orbit.
- [Missions and failsafes](missions.md): how a `Commander` runs take-off, loiter, landing and failsafes.
- [Flight settings](../reference/flight-settings.md): `MultirotorProperties`, `MultirotorResponse` and `x500`.
- [Design decisions](../design.md): why heading is given up first.
