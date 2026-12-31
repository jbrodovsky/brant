//! Which source tells a disarmed vehicle where it is.
//!
//! The alignment takes its positions from one source at a time. This says which one: the best of the
//! [ranking](crate::ranking) that gives good positions, and that has done so for [`STEADY_TIME`]. So a better source that is
//! only glimpsed now and then doesn't keep the vehicle from being armed. Until one has been heard for that long, the best
//! one that is heard at all counts.

use strapdown::{Micros, PositionOrigin, SensorSample};

use crate::outside::{MOST_AIDS, OutsideLimits, deviation_along_ground};
use crate::ranking::{LARGEST_LEADING_DEVIATION, Rank};
use crate::{PositionSource, SourceRanking};

/// How long a source has to be heard until it is preferred to a worse one. After as long, an alignment has heard enough of
/// it.
const STEADY_TIME: Micros = Micros(5_000_000);

/// How long a source can be silent and still count as heard. The alignment forgives as much.
const LONGEST_SILENCE: Micros = Micros(5_500_000);

/// What was heard of one source.
#[derive(Debug, Clone, Copy)]
struct Heard {
    source: PositionSource,
    /// Since when it has been heard without a long silence.
    since: Micros,
    last_at: Micros,
    /// Whether its last position says that it is good.
    states_good: bool,
}

impl Heard {
    fn is_recent(&self, now: Micros) -> bool {
        now.since(self.last_at).is_none_or(|age| age <= LONGEST_SILENCE)
    }

    /// One that was heard once, and is silent since then, isn't.
    fn is_steady(&self) -> bool {
        self.last_at.since(self.since).is_some_and(|age| age >= STEADY_TIME)
    }
}

/// Keeps track of the sources that a disarmed vehicle hears.
#[derive(Debug, Clone, Default)]
pub(crate) struct StartSources {
    heard: [Option<Heard>; MOST_AIDS + 1],
}

impl StartSources {
    /// Notes what comes `now`, if it is a position. A fix of GNSS without a height isn't: nothing can start from it.
    pub(crate) fn hear(&mut self, now: Micros, sample: &SensorSample) {
        let (source, covariance) = match sample {
            SensorSample::Gnss(fix) if fix.has_height => (PositionSource::Gnss, &fix.position_covariance),
            SensorSample::Position(fix) => (PositionSource::Outside(fix.source), &fix.covariance),
            _ => return,
        };
        let known = self.heard.iter().flatten().find(|heard| heard.source == source);
        let since = known
            .filter(|heard| heard.is_recent(now))
            .map_or(now, |heard| heard.since);
        let heard = Heard {
            source,
            since,
            last_at: now,
            states_good: deviation_along_ground(covariance) <= LARGEST_LEADING_DEVIATION,
        };
        // Its own place, or else an empty one, or else that of the source that has been silent for the longest time.
        let place = self.heard.iter_mut().min_by_key(|place| match place {
            Some(own) if own.source == source => (0, own.last_at),
            None => (1, Micros(0)),
            Some(other) => (2, other.last_at),
        });
        if let Some(place) = place {
            *place = Some(heard);
        }
    }

    /// Whether any source that the `ranking` allows is heard `now`.
    pub(crate) fn hears_any(&self, now: Micros, ranking: &SourceRanking, limits: &OutsideLimits) -> bool {
        let mut recent = self.heard.iter().flatten().filter(|heard| heard.is_recent(now));
        recent.any(|heard| ranking.allows(limits.ranked(heard.source)))
    }

    /// The source to align with `now`. If none is heard, that is the first of the `ranking`, so that the vehicle says
    /// what it waits for. `None` if that names none either: then the alignment knows best what it needs.
    /// All receivers of the vehicle in the `limits` have the rank of GNSS, and the first of them comes before the others.
    pub(crate) fn best(&self, now: Micros, ranking: &SourceRanking, limits: &OutsideLimits) -> Option<PositionSource> {
        let order = |heard: &Heard| -> Option<(bool, bool, Rank, bool)> {
            let ranked = limits.ranked(heard.source);
            let rank = ranking.rank(ranked)?;
            let is_other_receiver = ranked != heard.source;
            Some((!heard.states_good, !heard.is_steady(), rank, is_other_receiver))
        };
        let recent = self.heard.iter().flatten().filter(|heard| heard.is_recent(now));
        recent
            .filter_map(|heard| Some((order(heard)?, heard.source)))
            .min_by_key(|(order, _)| *order)
            .map_or_else(|| ranking.first(), |(_, source)| Some(source))
    }
}

impl From<PositionSource> for PositionOrigin {
    fn from(source: PositionSource) -> Self {
        match source {
            PositionSource::Gnss => Self::Gnss,
            PositionSource::Outside(source) => Self::Other(source),
        }
    }
}

/// The source that `origin` names. `None` if it is a place that was only stated.
pub(crate) const fn source_of(origin: PositionOrigin) -> Option<PositionSource> {
    match origin {
        PositionOrigin::Gnss => Some(PositionSource::Gnss),
        PositionOrigin::Other(source) => Some(PositionSource::Outside(source)),
        PositionOrigin::Stated(_) => None,
    }
}

#[cfg(test)]
mod tests {
    use strapdown::uom::si::length;
    use strapdown::{Covariance, FixVelocity, GnssFix, PositionFix, SourceId, Vec3};

    use super::*;
    use crate::NavigationFrame;

    const FIRST: PositionSource = PositionSource::Outside(SourceId(1));
    const SECOND: PositionSource = PositionSource::Outside(SourceId(2));

    fn seconds(number: f64) -> Micros {
        Micros::from_seconds(number).unwrap()
    }

    /// A position from `source`, good to `deviation` in metres.
    fn position(source: PositionSource, deviation: f64) -> SensorSample {
        let PositionSource::Outside(source) = source else {
            panic!("GNSS has fixes of its own");
        };
        SensorSample::Position(PositionFix {
            source,
            position: Vec3::zeros(),
            covariance: Covariance::from_standard_deviations::<length::meter>([deviation; 3]),
            lever_arm: Vec3::zeros(),
            is_reference: false,
        })
    }

    /// The best one for a vehicle with a single receiver.
    fn best(sources: &StartSources, now: Micros, ranking: &SourceRanking) -> Option<PositionSource> {
        sources.best(now, ranking, &OutsideLimits::default())
    }

    /// Hears `source` once a second.
    fn hear(sources: &mut StartSources, source: PositionSource, during: core::ops::RangeInclusive<u32>) {
        for second in during {
            sources.hear(seconds(second.into()), &position(source, 1.0));
        }
    }

    fn ranking() -> SourceRanking {
        SourceRanking::new(&[FIRST, SECOND]).unwrap()
    }

    #[test]
    fn if_none_is_heard_it_waits_for_the_first() {
        let sources = StartSources::default();
        assert_eq!(best(&sources, seconds(1.0), &ranking()), Some(FIRST));
        assert_eq!(
            best(&sources, seconds(1.0), &SourceRanking::default()),
            Some(PositionSource::Gnss)
        );
    }

    /// Without GNSS, the default ranking names no source to wait for.
    #[test]
    fn in_a_local_frame_it_waits_for_no_gnss() {
        let sources = StartSources::default();
        let local = |ranking: SourceRanking| ranking.in_frame(NavigationFrame::Local);
        assert_eq!(best(&sources, seconds(1.0), &local(SourceRanking::default())), None);
        let ranking = SourceRanking::new(&[PositionSource::Gnss, SECOND]).unwrap();
        assert_eq!(best(&sources, seconds(1.0), &local(ranking)), Some(SECOND));
    }

    #[test]
    fn the_best_one_that_is_heard_counts() {
        let mut sources = StartSources::default();
        hear(&mut sources, SECOND, 0..=1);
        assert_eq!(best(&sources, seconds(1.0), &ranking()), Some(SECOND));
        // Neither has been heard for long.
        hear(&mut sources, FIRST, 2..=2);
        assert_eq!(best(&sources, seconds(2.0), &ranking()), Some(FIRST));
    }

    #[test]
    fn a_better_one_has_to_be_heard_for_a_while_if_another_has_been() {
        let mut sources = StartSources::default();
        hear(&mut sources, SECOND, 0..=20);
        hear(&mut sources, FIRST, 16..=20);
        assert_eq!(best(&sources, seconds(20.0), &ranking()), Some(SECOND));
        hear(&mut sources, FIRST, 21..=21);
        assert_eq!(best(&sources, seconds(21.0), &ranking()), Some(FIRST));
    }

    #[test]
    fn one_that_is_only_glimpsed_now_and_then_does_not_count() {
        let mut sources = StartSources::default();
        for second in 0..=60 {
            hear(&mut sources, SECOND, second..=second);
            if second % 6 == 0 {
                hear(&mut sources, FIRST, second..=second);
            }
            if second >= 5 {
                assert_eq!(
                    best(&sources, seconds(second.into()), &ranking()),
                    Some(SECOND),
                    "{second}"
                );
            }
        }
    }

    #[test]
    fn a_silent_one_makes_room() {
        let mut sources = StartSources::default();
        hear(&mut sources, FIRST, 0..=10);
        hear(&mut sources, SECOND, 0..=20);
        assert_eq!(best(&sources, seconds(15.0), &ranking()), Some(FIRST));
        assert_eq!(best(&sources, seconds(16.0), &ranking()), Some(SECOND));
    }

    /// Nothing can start from it, so a better rank doesn't help it.
    #[test]
    fn gnss_without_a_height_does_not_count() {
        let mut sources = StartSources::default();
        hear(&mut sources, SECOND, 0..=10);
        let ranking = SourceRanking::new(&[PositionSource::Gnss, SECOND]).unwrap();
        for (has_height, expected) in [(false, SECOND), (true, PositionSource::Gnss)] {
            for second in 0..=10 {
                let fix = GnssFix {
                    position: Vec3::zeros(),
                    position_covariance: Covariance::from_standard_deviations::<length::meter>([1.0; 3]),
                    has_height,
                    velocity: FixVelocity::None,
                };
                sources.hear(seconds(second.into()), &SensorSample::Gnss(fix));
            }
            assert_eq!(best(&sources, seconds(10.0), &ranking), Some(expected));
        }
    }

    /// The other receivers of the vehicle are GNSS in the ranking, and the alignment still has to know which one it is.
    #[test]
    fn a_second_receiver_ranks_as_gnss() {
        let limits = OutsideLimits {
            more_receivers: 1,
            ..OutsideLimits::default()
        };
        let only_gnss = SourceRanking::only(&[PositionSource::Gnss]).unwrap();
        let mut sources = StartSources::default();
        assert!(!sources.hears_any(seconds(0.0), &only_gnss, &limits));
        hear(&mut sources, FIRST, 0..=0);
        assert!(sources.hears_any(seconds(0.0), &only_gnss, &limits));
        hear(&mut sources, FIRST, 0..=10);
        hear(&mut sources, SECOND, 0..=10);
        assert_eq!(sources.best(seconds(10.0), &only_gnss, &limits), Some(FIRST));
    }

    #[test]
    fn one_that_says_that_it_is_bad_comes_last() {
        let mut sources = StartSources::default();
        hear(&mut sources, SECOND, 0..=10);
        for second in 0..=10 {
            sources.hear(seconds(second.into()), &position(FIRST, 11.0));
        }
        assert_eq!(best(&sources, seconds(10.0), &ranking()), Some(SECOND));
        assert_eq!(
            best(&sources, seconds(10.0), &SourceRanking::only(&[FIRST]).unwrap()),
            Some(FIRST)
        );
    }

    #[test]
    fn the_silent_ones_are_forgotten_if_there_are_too_many() {
        let mut sources = StartSources::default();
        for number in 0..=u8::MAX {
            let source = PositionSource::Outside(SourceId(number));
            sources.hear(seconds(number.into()), &position(source, 1.0));
        }
        let newest = PositionSource::Outside(SourceId(u8::MAX));
        assert_eq!(
            best(&sources, seconds(255.0), &SourceRanking::only(&[newest]).unwrap()),
            Some(newest)
        );
    }
}
