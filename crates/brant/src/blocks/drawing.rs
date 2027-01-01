//! What a viewer needs to show a diagram while it runs: how it is wired, and what is on its wires.

use core::fmt::Debug;

/// A diagram that can be shown. [`diagram!`](crate::blocks::diagram) implements it.
///
/// # Examples
///
/// ```
/// use brant::blocks::elements::Gain;
/// use brant::blocks::{Block, Diagram, diagram};
///
/// diagram! {
///     /// Twice the input.
///     struct Twice {
///         input number: f64;
///         output doubled: f64;
///         block double: Gain<f64>;
///         wire number -> double -> doubled;
///     }
/// }
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut twice = Twice::new(TwiceBlocks { double: Gain::new(2.0) });
/// assert_eq!(twice.drawing().wires[0].to, "double");
///
/// twice.step(3.0, 0.01)?;
/// let mut seen = Vec::new();
/// twice.each_signal(&mut |name, value| seen.push(format!("{name}: {value:?}")));
/// if cfg!(feature = "signals") {
///     assert_eq!(seen, ["number: 3.0", "double: 6.0"]);
/// }
/// # Ok(())
/// # }
/// ```
pub trait Diagram {
    /// How it is wired. This is the same in every step.
    fn drawing(&self) -> &'static Drawing;

    /// Shows `see` what was on each wire in the last step: the name of the node that it came out of, and the value.
    ///
    /// Constants and parameters aren't among them, since they don't change. There is nothing to see before the first step
    /// and after a reset. After a step that failed, these are the signals of the one before.
    ///
    /// A diagram for which [`Diagram::keeps_signals`] is `false` never shows any.
    ///
    /// **Without the feature `signals`, there is never anything to see**, and the diagram takes no memory for it.
    fn each_signal(&self, see: &mut dyn FnMut(&'static str, &dyn Debug));

    /// Whether [`Diagram::each_signal`] has something to show once the diagram has taken a step. This is the same in every step,
    /// so a viewer can tell a diagram that will never show anything from one that has yet to run.
    ///
    /// It is `false` without the feature `signals`. It is also `false` if a signal needs a bound that stands after the `where` of
    /// the diagram. Write that bound beside the parameter instead. Where that isn't possible, whoever has the diagram can keep what
    /// `step_with_signals` gives, and implement this trait with it.
    fn keeps_signals(&self) -> bool {
        cfg!(feature = "signals")
    }
}

/// How a diagram is wired.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Drawing {
    /// What the diagram is called.
    pub name: &'static str,
    /// The rates that are slower than the step.
    pub rates: &'static [DrawnRate],
    /// Everything that wires connect.
    pub nodes: &'static [DrawnNode],
    /// The wires, each from one node to one other.
    pub wires: &'static [DrawnWire],
}

/// A rate that is slower than the step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DrawnRate {
    /// What it is called.
    pub name: &'static str,
    /// How many steps there are from one run to the next.
    pub every: u32,
}

/// Something that wires start or end at.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DrawnNode {
    /// What wires call it. No other node of the diagram has this name.
    pub name: &'static str,
    /// What it is.
    pub kind: NodeKind,
    /// Its type, the value of a constant, or the function that is called.
    pub detail: &'static str,
    /// The name of its rate, if it doesn't run in every step.
    pub rate: Option<&'static str>,
}

/// What a node of a diagram is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NodeKind {
    /// An input of the diagram.
    Input,
    /// An output of the diagram.
    Output,
    /// A value that is written in the diagram.
    Constant,
    /// A setting that whoever makes the diagram gives.
    Parameter,
    /// A block whose output depends on its input of the same step.
    Block,
    /// A block whose output only depends on earlier steps.
    State,
    /// A function without a memory.
    Function,
}

/// A wire from one node to another.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DrawnWire {
    /// The node that it starts at.
    pub from: &'static str,
    /// The part of the signal that it takes, such as `heading`. Empty for all of it.
    pub part: &'static str,
    /// The node that it ends at.
    pub to: &'static str,
    /// The port that it ends at. Empty for a node with only one.
    pub port: &'static str,
    /// `hold`, `sample` or `keep`, if it goes from one rate to another.
    pub transition: Option<&'static str>,
}

/// What a diagram remembers of its last step for [`Diagram::each_signal`]: nothing without the feature `signals`.
///
/// It is no part of what the diagram does, so all of them are equal.
#[doc(hidden)]
#[derive(Debug, Clone, Copy)]
pub struct LastSignals<S> {
    #[cfg(feature = "signals")]
    signals: Option<S>,
    #[cfg(not(feature = "signals"))]
    signals: core::marker::PhantomData<fn() -> S>,
}

// The diagrams of a microcontroller don't grow by what only a viewer asks for.
#[cfg(not(feature = "signals"))]
const _: () = assert!(size_of::<LastSignals<[f64; 8]>>() == 0);

impl<S> LastSignals<S> {
    /// Before the first step.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            #[cfg(feature = "signals")]
            signals: None,
            #[cfg(not(feature = "signals"))]
            signals: core::marker::PhantomData,
        }
    }
}

#[cfg(feature = "signals")]
impl<S: Copy> LastSignals<S> {
    /// Remembers those of this step.
    pub const fn set(&mut self, signals: &S) {
        self.signals = Some(*signals);
    }

    /// Those of the last step.
    #[must_use]
    pub const fn get(&self) -> Option<&S> {
        self.signals.as_ref()
    }
}

#[cfg(not(feature = "signals"))]
impl<S: Copy> LastSignals<S> {
    /// Does nothing without the feature.
    pub const fn set(&mut self, _signals: &S) {}

    /// Nothing without the feature.
    #[must_use]
    pub const fn get(&self) -> Option<&S> {
        None
    }
}

impl<S> Default for LastSignals<S> {
    fn default() -> Self {
        Self::new()
    }
}

impl<S> PartialEq for LastSignals<S> {
    fn eq(&self, _other: &Self) -> bool {
        true
    }
}

impl<S> Eq for LastSignals<S> {}

impl<S> core::hash::Hash for LastSignals<S> {
    fn hash<H: core::hash::Hasher>(&self, _state: &mut H) {}
}
