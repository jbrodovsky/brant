# Models of the vehicle

Model a rudder servo from elementary blocks and a boat from differential equations, then wire them into a zigzag test
diagram to measure overshoot and response time.

## Before you start

Complete [Sensors and filters](sensors.md). You need a source checkout of Brant with Rust installed to run the example with Cargo.

## Steps

### From elementary blocks

A controller needs something to control. On the desktop, that is a model, and it can be a block in the same diagram.

A servo turns a rudder. It is no faster than its motor and stops at its end. That is a loop like [the first one](first-loop.md):

```rust
--8<-- "crates/brant-examples/src/boat.rs:servo"
```

```mermaid
--8<-- "docs/figures/diagram_rudder_servo.mmd"
```

The end stop is a setting of the integrator: `Integrator::new(0.0).with_limit(...)`.

### From equations

For a boat, equations are easier than blocks. Write how its state changes, as a `Plant` of
[regulate](https://jbrodovsky.github.io/regulate/):

$$
\dot{\mathbf p} = U \begin{bmatrix} \cos\psi \\ \sin\psi \end{bmatrix} + \mathbf c, \qquad
\dot\psi = r, \qquad
T \dot r + r = K \delta
$$

Its speed through the water is $U$, the current $\mathbf c$, the heading $\psi$, the yaw rate $r$ and the rudder $\delta$. The last one is
Nomoto's model, with which ship steering is usually tuned.

```rust
--8<-- "crates/brant-examples/src/boat.rs:plant"
```

`Simulated` makes a block of any `Plant`. It integrates the equations with one Runge-Kutta step of fourth order for each step of the
diagram. It is a `state`: where the boat is now doesn't depend on the rudder of this moment. So it can close a loop.

`regulate` also has a few ready: `FirstOrderLag`, `MassSpringDamper`, `DoubleIntegrator` and `DcMotor`.

### Try the model alone

Shipyards test how a new ship steers with a zigzag: 10 degrees of rudder until the heading has changed by 10 degrees, then the same
to the other side. As a diagram, that is a `Relay`, a `Switch`, and the two models from above:

```rust
--8<-- "crates/brant-examples/examples/diagram_plant.rs:zigzag"
```

```mermaid
--8<-- "docs/figures/diagram_plant.mmd"
```

It has no `input`, so `step` gets `()`:

```rust
--8<-- "crates/brant-examples/examples/diagram_plant.rs:run"
```

Run the example from the repository root:

```bash
cargo run --release -p brant-examples --example diagram_plant
```

## Check the result

The example reports how long the boat takes to turn 10 degrees and how far the heading overshoots once the rudder reverses:

```text
10 degrees to the right after 3.6 s
it overshoots by 7.2 degrees
```

![The rudder goes from one side to the other each time the heading reaches 10 degrees, and the heading swings on to about 17 degrees.](../../figures/diagram_plant.svg)

With a real boat, you would now change `rudder_gain` and `time_constant` until the overshoot and the time agree with what it did.

## Limits

Nomoto's model is a simplified yaw-rate model for tuning steering on the desktop; it omits roll, waves and hydrodynamic
coupling, and integrates with one fixed fourth-order Runge-Kutta step per diagram step.

!!! note "Models of aircraft"
    The quadrotor and the aircraft that `brant fly` simulates come from `strapdown`, and aren't blocks. Their controllers
    [are](autopilot.md).

## Next

- [Estimation](estimation.md): estimate position and water current when a real boat does not report where it is.
- [Block diagram reference](../../reference/diagrams.md): `state` blocks and declarations.
