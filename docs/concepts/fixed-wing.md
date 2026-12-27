# How a fixed-wing aircraft flies

A fixed-wing aircraft gets everything from its airspeed: the wing carries it, and the control surfaces turn it, only as
long as it moves fast enough through the air. Airspeed therefore comes before everything else in Brant's fixed-wing
controller.

## Explanation

### Course to bank

An aircraft turns by leaning its lift to the side. With bank angle $\phi$ and ground speed $V_g$, the course turns at

$$
\dot\chi = \frac{g \tan\phi \, \cos(\chi - \psi)}{V_g} ,
$$

where $\chi - \psi$ is the angle between the course and the nose (non-zero in crosswind). A turn therefore needs room: in
still air the minimum turn radius is $V^2 / (g \tan\phi)$. Control torque goes to the ailerons, elevator and rudder, whose
effectiveness scales with dynamic pressure.

### Height and airspeed to pitch and thrust

What the propeller pulls beyond drag makes the aircraft climb, accelerate, or some of both. Written as specific power over
weight:

$$
\frac{(T - D)\,V}{W} = \dot h + \frac{V \dot V}{g} .
$$

Thrust sets the total energy rate (the sum), while pitch shares that energy between height and airspeed. This is total
energy control (TECS). If the motor does not have enough power for both, airspeed gets priority and climb gets what is
left.

### Flying without an airspeed sensor

If the airspeed sensor gives no reading, or a reading that no flight can have, `FixedWing` falls back to its cruise
airspeed, limits bank to at most 30°, and continues flying. `Status::airspeed` reports this fallback.

### Landing and flare

To land, the aircraft flies a circle beside the landing point to lose height, then a straight slope against the wind
(estimated from airspeed and ground speed). Just above the ground it cuts the motor and flares so that sink rate drops with
height:

$$
\text{sink rate} = \text{touchdown sink rate} + \frac{\text{height above the ground}}{\text{flare time}} .
$$

## Limits

- **A motor that stops.** Without thrust, the aircraft tries to hold height and slows below stall speed. A `Commander`
  notices the lost height after some 20 s and lets it glide down; lower down, the ground comes first.
- **An airspeed reading that is wrong but plausible.** The sensor check cannot reject a plausible but wrong value; the
  `Commander` watches height loss for that as well.
- All fixed-wing flights and landing spreads have been verified in simulation only.

## Related pages

- [Fixed-wing](../learn/flight/fixed-wing.md): launch, orbit through a GNSS outage, and land the simulated Aerosonde.
- [Missions and failsafes](missions.md): how lost height and lost navigation are handled.
- [When a part fails](failures.md): how sensor and airspeed failures propagate through the autopilot step.
- [Flight settings](../reference/flight-settings.md): `FixedWingProperties`, `FixedWingResponse` and `aerosonde`.
- [Design decisions](../design.md): why airspeed takes priority over climb.
