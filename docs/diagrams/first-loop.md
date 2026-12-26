# A first loop

A boat should turn to a heading. The further there is still to go, the faster it turns. That takes three blocks:

```rust
--8<-- "crates/brant-examples/examples/diagram_first_loop.rs:loop"
```

```mermaid
--8<-- "docs/figures/diagram_first_loop.mmd"
```

- `input` and `output` are the ports.
- `block` and `state` are the blocks, each with a name and a type.
- `wire` connects them. `error` has two ports, `plus` and `minus`. A wire can pass through several blocks.

Their order doesn't matter. The macro finds out which block has to run first.

## Why one of them is a `state`

`angle` feeds `error`, which feeds `gain`, which feeds `angle`. Which one goes first? An integrator knows its output before it gets its
input: it is what it has added up so far. Such a block is a `state`, and **every loop needs one**. Its box has double sides in the
drawing.

Without one, the diagram doesn't compile, and the error names the loop:

```text
error: algebraic loop: error -> gain -> angle -> error.
       Each needs the output of the one before in the same step.
       Put a `state` block in the loop, such as `state previous: Delay<...>`
```

## Run it

The macro makes a type `Turn`, and `TurnBlocks` for the settings of its blocks. `step` runs it once, for a time step in seconds:

```rust
--8<-- "crates/brant-examples/examples/diagram_first_loop.rs:run"
```

This is the same loop by hand. In all 100 steps, both give the same bits:

```rust
--8<-- "crates/brant-examples/examples/diagram_first_loop.rs:by_hand"
```

## Change it

No boat turns at 48 degrees per second. One more block limits it, and one wire now passes through it:

```rust
--8<-- "crates/brant-examples/examples/diagram_first_loop.rs:limited"
```

```mermaid
--8<-- "docs/figures/diagram_limited_loop.mmd"
```

## Look inside

`step_with_signals` also returns what was on each wire, by the name of its block. Here, that is how fast it turns:

```rust
--8<-- "crates/brant-examples/examples/diagram_first_loop.rs:signals"
```

```bash
cargo run --release -p brant-examples --example diagram_first_loop
```

```text
within 5 % of the heading after
  without a limit: 3.6 s
  with 15 deg/s:   5.0 s
steps with the same bits as by hand: 100 of 100
```

![Both reach 60 degrees. The limited one turns at 15 degrees per second for the first 2.7 s, and then slows down.](../figures/diagram_first_loop.svg)

## If you forget a wire

The compiler finds it, and says which port is open. This is the error without the wire from `angle` to `error.minus`:

```text
error[E0063]: missing field `minus` in initializer of `DifferenceInput<f64>`
  |  block error: Difference<f64>;
  |        ^^^^^ missing `minus`
```

[The reference](reference.md#what-the-compiler-finds) has the other mistakes that it finds.

Next: [Controllers](control.md), with two rates and an integral that has to stop in time.
