# Estimation

A boat has a compass, a log that measures its speed through the water, and a GNSS receiver with a fix every second. None of them measures
the current. But if the boat isn't where its compass and its log say, the water must have moved. A Kalman filter turns that into a number:

```rust
--8<-- "crates/brant-examples/src/boat.rs:navigation"
```

```mermaid
--8<-- "docs/figures/diagram_estimation.mmd"
```

`Estimator` makes a block of a filter of [estimate](https://jbrodovsky.github.io/estimate/), a model of the motion and a model of
the sensor. In each step, it predicts with `input`, and corrects with `measurement` if there is one.

The rest are functions: they take the state apart, and add the movement of the boat to that of the water. `parameter` is a setting that isn't
a block.

## The models

The state is the position and the current, $\mathbf x = (\mathbf p, \mathbf c)$. In a step of $\Delta t$, the water and the boat move it:

$$
\mathbf p_{k+1} = \mathbf p_k + (\mathbf c_k + \mathbf v_{\text{water}}) \Delta t, \qquad
\mathbf c_{k+1} = \mathbf c_k, \qquad
\mathbf z_k = \mathbf p_k
$$

```rust
--8<-- "crates/brant-examples/src/boat.rs:models"
```

## Measurements that come now and then

A fix is an `Option`: `Some` in a step with a fix, and `None` in all others. That also covers a receiver that fails:

```rust
--8<-- "crates/brant-examples/examples/diagram_estimation.rs:step"
```

```bash
cargo run --release -p brant-examples --example diagram_estimation
```

```text
error of the position from 30 to 90 s, RMS
  GNSS fixes: 1.96 m
  estimate:   0.60 m
after 60 s without GNSS: 1.42 m
the current alone moves the boat 48 m in that time
```

![The estimate stays closer to the truth than the fixes. Without GNSS from 90 to 150 s, its error grows slowly to 1.4 m. The estimated current settles within half a minute.](../figures/diagram_estimation.svg)

It is one run with simulated sensors, and with a current that never changes. The compass and the log are exact here.

## Several sensors, and how sure the filter is

A cart gets a fix once a second and the speed of its wheels five times a second. It should drive slower the less sure it is of its
position:

```rust
--8<-- "crates/brant-examples/examples/diagram_careful.rs:diagram"
```

```mermaid
--8<-- "docs/figures/diagram_careful.mmd"
```

- **`SensorFusion`** is an `Estimator` with two to four sensors. It has the ports `first`, `second` and so on, each with an `Option`,
  so each sensor has a rate of its own. The filter takes them in in that order.
- **`DetailedEstimator`** around either of the two puts the `covariance` on the wire beside the `state`, and the `innovation`: what each
  measurement said that the filter didn't expect. Look at that first when you tune a filter. `step_with_signals` logs it, too.
- **`keep`** is for a filter that runs at a slower rate than the measurements can come. It gets each once, with its age. Here,
  `without_age` takes the age off, because 20 ms don't matter to this cart. The wire has to carry an `Option` of something that is
  `Copy`, so take what the filter needs out of a `Vec` with a `function` first.

```rust
--8<-- "crates/brant-examples/examples/diagram_careful.rs:sensors"
```

```bash
cargo run --release -p brant-examples --example diagram_careful
```

```text
the filter took in 80 fixes
1.84 m/s with GNSS
0.66 m/s after 39 s without
1.84 m/s with it again
```

![The cart drives at 1.8 to 2 m/s with GNSS. Without it from 40 to 80 s, it slows down to 0.7 m/s, as the position gets less certain](../figures/diagram_careful.svg)

All 80 fixes came in a step in which the filter didn't run. With `sample`, it would have missed every one.

## What to look out for

- **Never bring a measurement through `hold`.** The filter would take in the same one in each step, and trust it far too much.
- **`sample` can miss a measurement**, and `keep` doesn't. If two come before the slow block runs, `keep` hands over the last one.
- **A filter takes a measurement for one of now.** Behind a `keep` it is older. If the vehicle moves far in that time, correct for the
  `age` first, or run the filter at the rate at which measurements can come, as the boat does.
- **The models are for one time step.** `Estimator` doesn't tell them how long it was, so make them for the rate of the block.
- **For a whole vehicle, take the autopilot's own navigation**, the `Ins` of `strapdown`. It takes many sensors, and late fixes.

Next: [Guidance](guidance.md), now that the boat knows where it is.
