# Block diagrams

Lookup reference for the `diagram!` macro, generated types, elementary blocks, Simulink equivalents and compiler diagnostics
from `brant-blocks`. For full API documentation with an example for each item, run
`cargo doc -p brant-blocks --all-features --no-deps --open`.

## Entries

### Declarations

| Declaration | What it is |
|---|---|
| `input name: Type;` | what the diagram reads |
| `output name: Type;` | what it writes |
| `block name: Type;` | a block whose output depends on its input of the same step |
| `state name: Type;` | a block whose output doesn't, so it can close a loop |
| `function name: path(port: Type, ...) -> Type;` | a call of a function that remembers nothing. It can return a `Result` |
| `constant name: Type = value;` | a value that never changes |
| `parameter name: Type;` | a setting, which `new` takes and `blocks_mut` changes |
| `rate name = every 5;` | a slower rate, for the blocks that end in `@ name` |
| `wire a -> b.port;` | a wire from an output to an input. It can go on: `a -> b -> c` |

A wire to a slower rate goes through `sample`, and one to a faster rate through `hold`: `a -> sample -> slow -> hold -> b`.
A measurement that comes now and then goes through `keep` instead of `sample`, so that none is missed without a word.

### What the macro makes

For `struct Turn`:

| Item | What it is |
|---|---|
| `Turn` | the diagram, with `new`, `step`, `step_with_signals`, `reset`, `blocks` and `blocks_mut` |
| `TurnBlocks` | its blocks and parameters, by name |
| `TurnInput`, `TurnOutput` | its ports. One alone has no struct, and is the signal itself |
| `TurnSignals` | what was on every wire |
| `TurnError` | why a step failed, with the block or the function that refused it |
| `Diagram`, which `Turn` implements | how it is wired, as data. With the feature `signals` of `brant-blocks`, also what was on every wire in the last step. A diagram with a signal that needs a bound after its `where` never shows any: `keeps_signals` says so, and the bound beside the parameter instead of after `where` helps |
| `Turn::MERMAID` | the drawing, as text for [Mermaid](https://mermaid.js.org). GitHub and this guide show it as a picture |

### Elementary blocks

| Block | Its output |
|---|---|
| `Sum`, `Difference` | `left + right`, `plus - minus` |
| `Gain` | the input times a number |
| `Limit`, `DeadZone` | the input between two values, and zero near zero |
| `Relay`, `Switch` | on or off, and one of two inputs |
| `TimeStep` | the time since the step before, for a function that needs it |
| `Delay`, a `state` | the input of the step before |
| `Integrator`, a `state` | the integral, which can have limits |

`Enabled` goes around a block that should only run now and then, and starts it afresh each time. `Atomic` goes around one that has to stay
as it was if a step fails.

The other blocks are on the pages about [controllers](../learn/diagrams/control.md#other-controllers),
[filters](../learn/diagrams/sensors.md#blocks-for-signals), [models](../learn/diagrams/plants.md#from-equations),
[estimation](../learn/diagrams/estimation.md) and [guidance](../learn/diagrams/guidance.md#other-laws).

### A block of your own

A function is enough for whatever remembers nothing. For the rest, implement `Block`, or `StateBlock` if the output doesn't depend on the
input of the same step. [Sensors and filters](../learn/diagrams/sensors.md#a-block-of-your-own) shows a complete example.

### What you know from Simulink

| Simulink | Here |
|---|---|
| Inport, Outport | `input`, `output` |
| Constant | `constant`, or `parameter` for a setting |
| Sum, Gain, Saturation, Dead Zone, Relay, Switch | `Sum` and `Difference`, `Gain`, `Limit`, `DeadZone`, `Relay`, `Switch` |
| Weighted Sample Time | `TimeStep` |
| Unit Delay, Discrete-Time Integrator | `Delay`, `Integrator`, both a `state` |
| PID Controller | `Pid` of [regulate](https://jbrodovsky.github.io/regulate/), and its other controllers and filters |
| 1-D Lookup Table | `Schedule` of regulate |
| Kalman Filter | `Estimator`, or `SensorFusion` for several sensors, with a filter of [estimate](https://jbrodovsky.github.io/estimate/) |
| MATLAB Function | a Rust function, declared with `function` |
| S-Function | a type that implements `Block` |
| Subsystem | another diagram |
| Variant or masked subsystem | a diagram with [type parameters](../learn/diagrams/guidance.md) |
| Enabled Subsystem | `Enabled` around a block or a diagram |
| Rate Transition | `hold`, `sample` or `keep` on the wire |
| Bus | a struct. `a.field` picks a part of it |
| Scope, signal logging | `step_with_signals` |
| Algebraic loop | an error that names the blocks |

### What the compiler finds

| Mistake | The error, at the wire or at the block |
|---|---|
| a wrong unit, frame or signal | ``expected `f64`, found `bool` `` |
| a port without a wire | ``missing field `minus` `` |
| a loop without a `state` | `algebraic loop: error -> gain -> angle -> error` |
| a change of rate that isn't written down | `` `error` runs every 5 and `gain` every 1 steps, so write `error -> hold -> gain` `` |

[`brant diagram`](../guides/cli/diagram.md) finds most of the last three without compiling.

## Limits

- **A `hold` repeats, and a `sample` can miss.** That matters for [measurements](../learn/diagrams/estimation.md#limits). A `keep` hands each over once.
- **The longest step is one in which all rates are due.** They run one after the other, and not in threads.
- **A step that fails stops halfway.** The blocks before the one that failed have made their step. `Atomic` is for where
  that matters.
- **All numbers are `f64`.** Blocks with `f32` don't fit in yet.
- **No graphical editor, `.slx` import or Stateflow.** A diagram is written as Rust code and drawn from it; write a chart as a
  `match` in a block of your own.
- **Units and frames are checked only where types carry them.** Signals from `strapdown` carry unit and frame types; the
  controllers of `regulate` take plain `f64` numbers.

## Related pages

- [Block diagrams course](../learn/diagrams/index.md): start with [A first loop](../learn/diagrams/first-loop.md) and build up to a whole vehicle.
- [Diagram](../guides/cli/diagram.md): preview diagrams and catch wiring errors in the browser with `brant diagram --watch`.
- [`brant-blocks` source](https://github.com/jbrodovsky/brant/tree/main/crates/brant-blocks): crate implementation and rustdoc.
