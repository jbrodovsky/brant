//! A line on which bytes get broken.

use num_traits::ToPrimitive;
use rand_chacha::ChaCha12Rng;
use rand_core::SeedableRng;
use rand_distr::{Distribution, StandardUniform};
use strapdown::Micros;
use strapdown_physics::Seed;

use crate::devices::Sent;

/// Its number among the streams of random numbers of one seed. The lidar of `brant::world` has 100.
const LINE_STREAM: u64 = 101;

/// What goes wrong on a line. The default is a perfect one.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Faults {
    /// How many of all bytes get one wrong bit: 0.01 is one in a hundred.
    pub flipped: f64,
    /// How many of all bytes don't come.
    pub lost: f64,
    /// The longest that bytes are held back. USB adapters do that for up to 16 ms, to send more at once.
    pub longest_delay: Micros,
}

/// Flips bits, loses bytes and holds them back. The same seed breaks the same bytes.
#[derive(Clone, Debug)]
pub struct BadLine {
    faults: Faults,
    rng: ChaCha12Rng,
    /// When the last bytes came. Later ones can't overtake them.
    last_at: Micros,
}

impl BadLine {
    /// A line with these faults.
    pub fn new(faults: Faults, seed: Seed) -> Self {
        let mut rng = ChaCha12Rng::seed_from_u64(seed.run);
        rng.set_stream(u64::from(seed.vehicle.0) << 32 | LINE_STREAM);
        Self {
            faults,
            rng,
            last_at: Micros(0),
        }
    }

    /// What comes out of the line, and when.
    pub fn pass(&mut self, sent: &Sent) -> Sent {
        let delay = self.luck() * self.faults.longest_delay.0 as f64;
        let at = Micros(sent.at.0.saturating_add(delay.to_u64().unwrap_or(0)));
        self.last_at = self.last_at.max(at);
        Sent {
            at: self.last_at,
            bytes: sent.bytes.iter().filter_map(|byte| self.pass_byte(*byte)).collect(),
        }
    }

    fn pass_byte(&mut self, byte: u8) -> Option<u8> {
        let is_flipped = self.luck() < self.faults.flipped;
        let is_lost = self.luck() < self.faults.lost;
        let bit = (self.luck() * 8.0).to_u32().unwrap_or(0);
        let mask = if is_flipped { 1_u8.rotate_left(bit) } else { 0 };
        (!is_lost).then_some(byte ^ mask)
    }

    /// From 0 up to 1.
    fn luck(&mut self) -> f64 {
        StandardUniform.sample(&mut self.rng)
    }
}
