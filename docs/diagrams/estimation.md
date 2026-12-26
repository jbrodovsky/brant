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

## What to look out for

- **Never bring a measurement through `hold`.** The filter would take in the same one in each step, and trust it far too much.
- **`sample` can miss one.** If the filter runs in every fifth step, it doesn't see a fix that comes between two of them. Run it at the
  rate at which measurements can come, as here ([issue #83](https://github.com/jbrodovsky/brant/issues/83)).
- **The models are for one time step.** `Estimator` doesn't tell them how long it was, so make them for the rate of the block.
- **One sensor for each filter.** Two that measure at the same moments can share a vector. Two with rates of their own don't fit into
  this block yet: [issue #81](https://github.com/jbrodovsky/brant/issues/81). The autopilot's own navigation is the `Ins` of `strapdown`, which takes many.
- **Only the state comes out.** Its covariance isn't on a wire: [issue #82](https://github.com/jbrodovsky/brant/issues/82).

Next: [Guidance](guidance.md), now that the boat knows where it is.
