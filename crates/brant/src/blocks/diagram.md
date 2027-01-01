Wires blocks into a new type that is a [`Block`] itself.

# Declarations

| Declaration | What it is |
|---|---|
| `input name: Type;` | what the diagram reads |
| `output name: Type;` | what it writes |
| `block name: Type;` | a [`Block`]: its output depends on its input of the same step |
| `state name: Type;` | a [`StateBlock`]: its output doesn't, so it can close a loop |
| `function name: path(port: Type, ...) -> Type;` | a call of a function that remembers nothing. See below if it can fail |
| `constant name: Type = value;` | a value that never changes |
| `parameter name: Type;` | a setting. It stands among the blocks, so `new` takes it and `blocks_mut` changes it |
| `rate name = every 5;` | a slower rate, for the nodes that end in `@ name` |
| `wire a -> b.port -> ...;` | a wire. See below |

Their order doesn't matter: the diagram finds the order in which the blocks have to run.

# Wires

A wire goes from an output to an input. If a signal is a struct, `a.field` is a part of it. If a block has several ports,
its input is a struct, and `b.port` is one of them. In a longer wire, `a -> b -> c`, only the ends can name a part.

Both ends must have the same type. So a speed doesn't fit on a port for a length, if both are quantities with units:

```compile_fail,E0308
# use brant::blocks::elements::Gain;
# #[derive(Debug, Clone, Copy)] struct Meters(f64);
# #[derive(Debug, Clone, Copy)] struct MetersPerSecond(f64);
# impl core::ops::Mul<f64> for Meters { type Output = Self; fn mul(self, gain: f64) -> Self { Self(self.0 * gain) } }
brant::blocks::diagram! {
    struct Wrong {
        input speed: MetersPerSecond;
        output half: Meters;
        block gain: Gain<Meters>;
        wire speed -> gain -> half;
    }
}
```

Every port needs one wire:

```compile_fail,E0063
# use brant::blocks::elements::Difference;
brant::blocks::diagram! {
    struct Open {
        input wanted: f64;
        output y: f64;
        block error: Difference<f64>;
        wire wanted -> error.plus;
        wire error -> y;
    }
}
```

A `keep` is for a measurement that comes now and then, so its wire carries an `Option`:

```compile_fail,E0277
# use brant::blocks::elements::Gain;
brant::blocks::diagram! {
    struct Always {
        input u: f64;
        output y: f64;
        rate slow = every 5;
        block gain: Gain<f64>;
        block last: Gain<f64> @ slow;
        wire u -> gain -> keep -> last -> hold -> y;
    }
}
```

# Loops

Every loop needs a `state` block. Without one, each block would wait for the output of the one before, and the error names
them: ``algebraic loop: error -> gain -> error``.

```compile_fail
# use brant::blocks::elements::{Difference, Gain};
brant::blocks::diagram! {
    struct Loop {
        input wanted: f64;
        output y: f64;
        block error: Difference<f64>;
        block gain: Gain<f64>;
        wire wanted -> error.plus;
        wire gain -> error.minus;
        wire error -> gain -> y;
    }
}
```

A [`Delay`](crate::blocks::elements::Delay) is the simplest one. A block that needs its input at once can't be declared as a
`state`, so the word can't be wrong:

```compile_fail,E0277
# use brant::blocks::elements::Gain;
brant::blocks::diagram! {
    struct Wrong {
        input u: f64;
        output y: f64;
        state gain: Gain<f64>;
        wire u -> gain -> y;
    }
}
```

# Functions that can fail

If a function is declared with `-> Result<T, E>`, its wire carries the `T`, and an `E` stops the step like the error of a
block:

```
use brant::blocks::{Block, BlockError, diagram};

diagram! {
    struct Share {
        input part: f64;
        output share: f64;
        parameter whole: f64;
        function divided: divide(part: f64, whole: f64) -> Result<f64, BlockError>;
        wire part -> divided.part;
        wire whole -> divided.whole;
        wire divided -> share;
    }
}

fn divide(part: f64, whole: f64) -> Result<f64, BlockError> {
    let share = part / whole;
    if share.is_finite() { Ok(share) } else { Err(BlockError::NonFinite) }
}

let mut diagram = Share::new(ShareBlocks { whole: 4.0 });
assert_eq!(diagram.step(1.0, 0.01), Ok(0.25));
diagram.blocks_mut().whole = 0.0;
assert_eq!(diagram.step(1.0, 0.01), Err(ShareError::Divided(BlockError::NonFinite)));
```

# Type parameters

A diagram can have type parameters, so that one works with any controller or law:

```
use brant::blocks::control::Control;
use brant::regulate::pid::{Gains, Pid};
use brant::regulate::{Controller, OutputLimits};
use brant::blocks::{Block, diagram};

diagram! {
    struct Speed<C>
    where
        C: Controller<Scalar = f64, Setpoint = f64, Measurement = f64, Output = f64>,
    {
        input wanted: f64;
        input speed: f64;
        output force: f64;
        block controller: Control<C>;
        wire wanted -> controller.setpoint;
        wire speed -> controller.measurement;
        wire controller -> force;
    }
}

let pid = Pid::new(Gains::parallel(2.0, 0.0, 0.0)?, OutputLimits::symmetric(10.0)?);
let mut diagram = Speed::new(SpeedBlocks { controller: Control(pid) });
assert_eq!(diagram.step(SpeedInput { wanted: 3.0, speed: 1.0 }, 0.01)?, 4.0);
# Ok::<(), Box<dyn std::error::Error>>(())
```

- **Bounds go after `where`.** They are then on all that needs them, but not on `Speed` and `SpeedBlocks`, so a type of
  yours with a `Speed<C>` in it doesn't have to repeat them. If the compiler misses a bound on one of these two, as it does
  when a block at a slower rate has the parameter, write it between the angle brackets.
- Each type that the macro makes has only the parameters that it uses. Here, `SpeedInput` has none.
- `SpeedBlocks`, `SpeedInput` and `SpeedOutput` leave out a bound that names a parameter which they don't have, such as
  the `V` of `C: Law<V>`. `SpeedSignals` and `SpeedError` keep it. The error then has a hidden variant that nobody can make:
  a `match` on the error needs no arm for it, and one on a reference to the error needs a `_`.
- Every type parameter is `'static`, because the error of a block is.
- An associated type is written in full, `<V as Vehicle>::Command` and not `V::Command`.
- A number works, too: `struct Channels<const N: usize>`. A lifetime doesn't.

# Rates

A block with `@ name` only runs when that rate is due, and the first step is one of these. It gets the time since it last
ran as its `time_step`. Wherever a wire goes from one rate to another, it says so:

- `slow -> hold -> fast`: the fast block reads the last output of the slow one until there is a new one.
- `fast -> sample -> slow`: the slow block reads what the fast one says when it is due, and misses the rest.
- `fast -> keep -> slow`: for an `Option<T>`, such as a measurement that comes now and then. The slow block gets the last
  `Some` since it last ran, once. It comes as a [`Kept`](crate::blocks::Kept) with its age, in an `Option`.

```
use brant::blocks::elements::Gain;
use brant::blocks::{Block, diagram};

diagram! {
    struct TwoRates {
        rate slow = every 3;
        input u: f64;
        output y: f64;
        block outer: Gain<f64> @ slow;
        block inner: Gain<f64>;
        wire u -> sample -> outer -> hold -> inner -> y;
    }
}

let mut diagram = TwoRates::new(TwoRatesBlocks { outer: Gain::new(1.0), inner: Gain::new(10.0) });
let outputs = [1.0, 2.0, 3.0, 4.0, 5.0].map(|u| diagram.step(u, 0.01));
assert_eq!(outputs, [Ok(10.0), Ok(10.0), Ok(10.0), Ok(40.0), Ok(40.0)]);
```

A measurement in step 1 isn't lost, although the slow block only runs in steps 0 and 3:

```
use brant::blocks::{Block, Kept, diagram};

diagram! {
    struct Slow {
        rate slow = every 3;
        input fix: Option<f64>;
        output north: f64;
        function position: corrected(fix: Option<Kept<f64>>) -> f64 @ slow;
        wire fix -> keep -> position -> hold -> north;
    }
}

/// At 2 m/s, it has moved on since the fix.
fn corrected(fix: Option<Kept<f64>>) -> f64 {
    fix.map_or(0.0, |fix| fix.value + 2.0 * fix.age)
}

let mut diagram = Slow::new(SlowBlocks {});
let outputs = [None, Some(10.0), None, None].map(|fix| diagram.step(fix, 0.5));
assert_eq!(outputs[3], Ok(12.0));
```

A block that doesn't care for the age gets the measurement through [`without_age`](crate::blocks::without_age), as a `function`.

Nothing runs in another thread. All rates that are due run one after the other within the same step, so the longest step
is one in which all are due.

# What it makes

For `struct Name`, all with the visibility of `Name`:

| Item | What it is |
|---|---|
| `Name` | the diagram, with `new`, `blocks`, `blocks_mut` and `step_with_signals`, and the functions of [`Block`] |
| `NameBlocks` | its blocks and parameters, which `new` takes and `blocks_mut` lends for tuning |
| `NameInput`, `NameOutput` | its ports. One alone has no struct, and is the signal itself |
| `NameSignals` | what was on every wire, from `step_with_signals`, for a log or a test |
| `NameError` | why a step failed, with the block or the function that refused it |
| `Name::MERMAID` | the diagram as a [Mermaid](https://mermaid.js.org) flowchart, which GitHub shows as a picture |

A `#[derive(...)]` on `Name` also goes to `NameBlocks`, and documentation goes to where it is written.

# Errors

A step stops at the first block or function that fails. The blocks before it have made their step. The `state` blocks
are updated last, in the order of their declarations: if a `block` or a `function` fails, none of them is, and if a
`state` block refuses its input, those before it are. The rates don't go on, so the next step does the same again. If a
diagram has to stay as it was, put it into [`Atomic`](crate::blocks::Atomic).
