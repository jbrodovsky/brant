//! The blocks of states that a program brings for `[estimator.blocks]`.

use std::fmt;

use serde::de::DeserializeOwned;
use serde_json::{Value, json};
use strapdown_cli::config::BlockRole;
use strapdown_cli::replay::{MakesOwnIns, Own, OwnBlock, OwnStates};
use toml::Table;

use super::Cause;

/// A kind of block of states of one's own, which a config can name under `[estimator.blocks]` like one of `strapdown`:
///
/// ```toml
/// [estimator.blocks.range_offset]
/// start_m = 0.5
/// ```
///
/// An [`Extension`](super::Extension) lists those that it brings. The states themselves are an [`OwnBlock`], and what shows them is
/// its measurement, which a [`Participant`](super::Participant) gives as a [`SensorSample::Custom`](strapdown::SensorSample::Custom).
///
/// The key `role` is that of every block, and the maker of the states doesn't see it. **A filter has room for one block of one's own**, which
/// can have up to six states. A config that names two is refused.
#[derive(Clone)]
pub struct BlockKind {
    key: &'static str,
    schema: Option<Value>,
    make: fn(Table) -> Result<OwnStates, Cause>,
}

impl BlockKind {
    /// A block whose settings are the fields of `P`. Give each a default, so that a config can name the block without a setting.
    ///
    /// The `key` is its name in a config, such as `range_offset`. It can't be that of a block of `strapdown`, such as `wind`.
    pub fn new<P, const COUNT: usize>(key: &'static str) -> Self
    where
        P: OwnBlock<COUNT> + DeserializeOwned,
        Own<P, COUNT>: MakesOwnIns,
    {
        Self {
            key,
            schema: None,
            make: |settings| Ok(OwnStates::new(settings.try_into::<P>()?)),
        }
    }

    /// Adds a JSON Schema of its settings, for a program that shows them. The `role` isn't one of them.
    #[must_use]
    pub fn with_schema(self, schema: Value) -> Self {
        Self {
            schema: Some(schema),
            ..self
        }
    }

    /// Its name under `[estimator.blocks]`.
    pub const fn key(&self) -> &'static str {
        self.key
    }

    /// The states with these `settings`, which can have a `role`.
    pub(crate) fn states(&self, mut settings: Table) -> Result<OwnStates, Cause> {
        let role = settings
            .remove("role")
            .map(toml::Value::try_into::<BlockRole>)
            .transpose()?;
        Ok((self.make)(settings)?.with_role(role.unwrap_or_default()))
    }

    /// What a program can ask about it: its key, its name in the list of states, the states with their units, and the schema of its
    /// settings. Without a default for each setting, the name and the states are `null`.
    pub(crate) fn describe(&self) -> Value {
        let known = self.states(Table::new()).ok().map(|own| own.states());
        let states = known.map(|known| {
            let of_one = |(name, unit): &(&str, &str)| json!({"name": name, "unit": unit});
            known.states.iter().map(of_one).collect::<Vec<_>>()
        });
        json!({"key": self.key, "block": known.map(|known| known.name), "states": states, "schema": self.schema})
    }
}

impl fmt::Debug for BlockKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("BlockKind")
            .field("key", &self.key)
            .finish_non_exhaustive()
    }
}
