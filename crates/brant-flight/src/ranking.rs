//! Which source of positions goes first.
//!
//! A vehicle can learn its position from several sources: a GNSS receiver, motion capture, markers and a map. The
//! autopilot needs none in particular, and doesn't know which of them deserves trust. **Whoever builds the vehicle
//! does, and says so with a [`SourceRanking`]:** the best source first.
//!
//! What a source says of its own accuracy can't decide this. A receiver that is being deceived also says that it is
//! good. So that number only says whether a source is good enough to lead, and never moves it up.
//!
//! # One source leads
//!
//! A source **leads** while it gives good positions and none before it in the ranking does. A position is good if its
//! standard deviation to the north and to the east is at most [`LARGEST_LEADING_DEVIATION`], and it counts for
//! [`LONGEST_WITHOUT_LEADER`].
//!
//! - What comes from the leader and from any source before it is used.
//! - All that comes after it stays **in reserve**: it is only compared with the solution. That goes for velocities too.
//!   A source that gives nothing but velocities never leads and is never doubted: they are used while none before it leads.
//!   So name it after a source of positions that its velocities shouldn't be mixed with.
//! - If the leader stops, or says that it has become worse, the next one leads.
//!
//! An estimator that fuses two sources can't tell which one is wrong. In simulated flights, a source that drifted by
//! 0.3 m/s pulled an x500 32 m away in two minutes, although its GNSS was good all the time. In reserve it can't.
//!
//! # Where the vehicle starts from
//!
//! A [`Commander`](crate::Commander) that is disarmed takes its position from one source too. That is the best one that
//! has been heard for 5 s, or the best that is heard at all as long as there is none. After the arming it leads until a
//! better one fits.
//!
//! # In a local frame
//!
//! GNSS says nothing about a place in a frame that is [nowhere on the Earth](crate::NavigationFrame::Local). There, every ranking
//! is taken as if it left GNSS out.
//!
//! A vehicle can start at a pose there that somebody has assigned. Then no source has given its position, so all are new, and none
//! leads until one fits. The solution goes by how the vehicle moves until then.
//!
//! # A source that is doubted
//!
//! A source is doubted, and can't lead, until a position of it fits the solution:
//!
//! - **While none has fitted yet.** Whoever set it up may have the wrong map, or the wrong origin.
//! - **If it contradicts a better one.** So a receiver that is led astray while a better source leads doesn't take over as
//!   soon as that one stops.
//! - **If it leads, but hasn't fitted for [`LONGEST_DISAGREEMENT`].** So a source that jumps makes room for the next one.
//!
//! The last one holds for sources from [outside](crate::outside) only. GNSS that leads has no doubt to fear.
//!
//! # A source that comes back
//!
//! While the best source is away, another one can lead the solution astray, and so can the drift of the inertial sensors.
//! If the best one has fitted before and comes back, it is right and the solution is wrong: its positions go to the
//! estimator as a [reference](strapdown::PositionFix::is_reference) until they have fitted for [`SETTLING_TIME`]. A source that
//! jumps while it leads doesn't have this right any more, so the estimator rejects the jump.
//!
//! If they still don't fit after [`LONGEST_RETURN`], the source is doubted. One that isn't good enough to lead can't correct
//! the solution either. It counts as away, and so does one that the estimator doesn't use: both times start with its first
//! position that is good and used.
//!
//! **GNSS that comes back has no such right,** because a fix can't be a reference. If it is after no leader, it isn't even
//! compared. The estimator has to find back to it, as an [`Ins`](strapdown::Ins) does with its
//! [gate](strapdown::GateConfig#the-ways-back-for-a-reference). One that goes on rejecting it stays where it is, although
//! GNSS leads.
//!
//! **This is a plausibility check, and no proof.** Without a leader, the solution grows uncertain, and a doubted source fits
//! again once its error is no longer surprising. And if the first in the ranking is wrong in a believable way, the vehicle
//! goes along with it.
//!
//! # Changing it in flight
//!
//! Something that knows more, such as a monitor that watches the receiver, can give a new ranking at any time, with
//! [`Autopilot::rank_sources`](crate::Autopilot::rank_sources) or
//! [`Commander::rank_sources`](crate::Commander::rank_sources). With [`SourceRanking::only`], a source that isn't trusted any
//! more is left out.

use core::fmt;

use strapdown::{Micros, Outcome, SourceId};

use crate::outside::{LARGEST_DISTANCE, MOST_AIDS};
use crate::{ControlFault, NavigationFrame};

/// The largest standard deviation, in metres, with which a source can lead. It is that to the north or to the east.
///
/// A receiver that is jammed may go on for a while, with positions that it says are bad. The estimator then uses it
/// together with the next source.
pub const LARGEST_LEADING_DEVIATION: f64 = 10.0;

/// How long after its last good position a source still leads.
pub const LONGEST_WITHOUT_LEADER: Micros = Micros(3_000_000);

/// How long the positions of a leader may not fit the solution, without a break, until it is doubted.
pub const LONGEST_DISAGREEMENT: Micros = Micros(5_000_000);

/// The same for a source that comes back, which has to correct the solution first.
pub const LONGEST_RETURN: Micros = Micros(20_000_000);

/// How long the positions of a source that comes back have to fit, without a break, until it is like any other leader.
///
/// While the estimator corrects its position, its velocity can go wrong. A single position that fits is no sign that this
/// is over.
pub const SETTLING_TIME: Micros = Micros(10_000_000);

/// How many sources a [`SourceRanking`] can name: GNSS, and as many others as the autopilot keeps track of.
///
/// A source that gives both positions and velocities takes two of those places.
pub const MOST_RANKED: usize = MOST_AIDS + 1;

/// Where a position comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PositionSource {
    /// The vehicle's GNSS receiver.
    Gnss,
    /// A source [outside](crate::outside) of the autopilot, by its number.
    Outside(SourceId),
}

impl fmt::Display for PositionSource {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Gnss => write!(f, "GNSS"),
            Self::Outside(source) => write!(f, "source {}", source.0),
        }
    }
}

/// The sources of positions in the order in which they are trusted. The [module](self) says what follows from it.
///
/// By default, GNSS is first and the others follow by their number.
///
/// # Examples
///
/// A vehicle in a hall with motion capture. Outdoors it has GNSS, and there it may also use its markers:
///
/// ```
/// use brant_flight::strapdown::SourceId;
/// use brant_flight::{PositionSource, SourceRanking};
///
/// const MOTION_CAPTURE: PositionSource = PositionSource::Outside(SourceId(1));
/// const MARKERS: PositionSource = PositionSource::Outside(SourceId(2));
///
/// let ranking = SourceRanking::new(&[MOTION_CAPTURE, PositionSource::Gnss, MARKERS])?;
/// // The same without GNSS, and without any source that isn't named.
/// let without_gnss = SourceRanking::only(&[MOTION_CAPTURE, MARKERS])?;
/// # assert_ne!(ranking, without_gnss);
/// # Ok::<(), brant_flight::ControlFault>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SourceRanking {
    named: [Option<PositionSource>; MOST_RANKED],
    allows_others: bool,
    /// Whether GNSS counts at all.
    allows_gnss: bool,
}

impl Default for SourceRanking {
    fn default() -> Self {
        let mut named = [None; MOST_RANKED];
        named[0] = Some(PositionSource::Gnss);
        Self {
            named,
            allows_others: true,
            allows_gnss: true,
        }
    }
}

/// A place in a ranking: the smaller, the better.
pub(crate) type Rank = (usize, u16);

impl SourceRanking {
    /// The best source first. Those that aren't named come after them: first GNSS, then the others by their number.
    ///
    /// # Errors
    ///
    /// Returns a [`ControlFault::Setting`] if no source is named, if one is named twice, or if there are more than
    /// [`MOST_RANKED`].
    pub fn new(best_first: &[PositionSource]) -> Result<Self, ControlFault> {
        Self::with(best_first, true)
    }

    /// The best source first. **Nothing from any other source is used,** neither positions nor velocities. If GNSS isn't
    /// named, that holds for GNSS.
    ///
    /// # Errors
    ///
    /// Those of [`new`](Self::new).
    pub fn only(best_first: &[PositionSource]) -> Result<Self, ControlFault> {
        Self::with(best_first, false)
    }

    fn with(best_first: &[PositionSource], allows_others: bool) -> Result<Self, ControlFault> {
        if best_first.is_empty() {
            return Err(ControlFault::Setting("the ranking names no source"));
        }
        if best_first.len() > MOST_RANKED {
            return Err(ControlFault::Setting("the ranking names too many sources"));
        }
        let mut named = [None; MOST_RANKED];
        for (place, source) in named.iter_mut().zip(best_first) {
            *place = Some(*source);
        }
        let ranking = Self {
            named,
            allows_others,
            allows_gnss: true,
        };
        let is_first = |(place, source): (usize, &PositionSource)| ranking.place(*source) == Some(place);
        if !best_first.iter().enumerate().all(is_first) {
            return Err(ControlFault::Setting("the ranking names a source twice"));
        }
        Ok(ranking)
    }

    /// The sources that it names, the best first.
    pub fn named(&self) -> impl Iterator<Item = PositionSource> + '_ {
        self.named.iter().flatten().copied()
    }

    /// Whether a source that it doesn't name counts, after those that it names. `false` after [`only`](Self::only).
    #[must_use]
    pub const fn allows_others(&self) -> bool {
        self.allows_others
    }

    /// The same for a vehicle that navigates in `frame`. Without GNSS there, it is left out wherever it is named.
    pub(crate) const fn in_frame(self, frame: NavigationFrame) -> Self {
        Self {
            allows_gnss: self.allows_gnss && frame.has_gnss(),
            ..self
        }
    }

    /// The place of the first entry that names `source`.
    fn place(&self, source: PositionSource) -> Option<usize> {
        self.named.iter().position(|named| *named == Some(source))
    }

    /// `None` if `source` is left out.
    pub(crate) fn rank(&self, source: PositionSource) -> Option<Rank> {
        if source == PositionSource::Gnss && !self.allows_gnss {
            return None;
        }
        if let Some(place) = self.place(source) {
            return Some((place, 0));
        }
        let among_others = match source {
            PositionSource::Gnss => 0,
            PositionSource::Outside(SourceId(number)) => u16::from(number).saturating_add(1),
        };
        self.allows_others.then_some((MOST_RANKED, among_others))
    }

    /// The source that is trusted most. `None` if it names none that counts, as the default does in a local frame.
    pub(crate) fn first(&self) -> Option<PositionSource> {
        self.named.iter().copied().flatten().find(|source| self.allows(*source))
    }

    /// Whether anything from `source` may be used.
    pub(crate) fn allows(&self, source: PositionSource) -> bool {
        self.rank(source).is_some()
    }
}

/// Whether a source can lead.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Trust {
    /// Not yet, because nothing from it has fitted the solution so far.
    New,
    /// Not any more, until it fits again.
    Doubted,
    /// It has been away. It can lead, and correct the solution.
    ComingBack,
    Settled,
}

/// How the positions of one source are getting on.
#[derive(Debug, Clone, Copy)]
struct Standing {
    source: PositionSource,
    heard_at: Micros,
    /// Whether the last position says that it is good.
    states_good: bool,
    /// When the estimator had the last good one.
    good_at: Option<Micros>,
    trust: Trust,
    /// Whether the last position fitted the solution.
    fits: bool,
    /// Since when that is so without a break.
    since: Micros,
}

impl Standing {
    const fn new(source: PositionSource, now: Micros) -> Self {
        Self {
            source,
            heard_at: now,
            states_good: false,
            good_at: None,
            trust: Trust::New,
            fits: false,
            since: now,
        }
    }

    const fn can_lead(&self) -> bool {
        matches!(self.trust, Trust::ComingBack | Trust::Settled)
    }

    fn is_good(&self, now: Micros) -> bool {
        let is_recent = |good_at| now.since(good_at).is_none_or(|age| age <= LONGEST_WITHOUT_LEADER);
        self.can_lead() && self.good_at.is_some_and(is_recent)
    }

    /// Notes whether a position fits `now`. This starts the count again if that has changed, or with `afresh`.
    const fn note_fit(&mut self, now: Micros, fits: bool, afresh: bool) {
        if fits != self.fits || afresh {
            self.since = now;
        }
        self.fits = fits;
    }

    /// How much it is trusted from now on.
    fn next_trust(&self, now: Micros, is_after_better: bool) -> Trust {
        let has_lasted = |time| now.since(self.since).is_some_and(|lasted| lasted >= time);
        match (self.trust, self.fits) {
            (Trust::New | Trust::Doubted, true) => Trust::ComingBack,
            (Trust::ComingBack, true) if has_lasted(SETTLING_TIME) => Trust::Settled,
            (Trust::ComingBack | Trust::Settled, false) if is_after_better => Trust::Doubted,
            (Trust::ComingBack, false) if has_lasted(LONGEST_RETURN) => Trust::Doubted,
            (Trust::Settled, false) if has_lasted(LONGEST_DISAGREEMENT) => Trust::Doubted,
            (trust, _) => trust,
        }
    }
}

/// Keeps track of which source leads.
#[derive(Debug, Clone)]
pub(crate) struct Standings {
    ranking: SourceRanking,
    gnss: Standing,
    others: [Option<Standing>; MOST_AIDS],
}

impl Standings {
    /// Those at the time `start`. GNSS counts as good then if the estimator started with what it had said, unless
    /// [`start_from`](Self::start_from) says something else.
    pub(crate) fn new(start: Micros, had_gnss: bool) -> Self {
        let gnss = Standing {
            good_at: had_gnss.then_some(start),
            trust: Trust::Settled,
            ..Standing::new(PositionSource::Gnss, start)
        };
        Self {
            ranking: SourceRanking::default(),
            gnss,
            others: [None; MOST_AIDS],
        }
    }

    /// Notes that the estimator started at `start` with what `source` had said, so that this one counts as good then. All
    /// others are new.
    pub(crate) fn start_from(&mut self, start: Micros, source: PositionSource) {
        let good = Standing {
            good_at: Some(start),
            trust: Trust::Settled,
            ..Standing::new(source, start)
        };
        self.gnss = Standing::new(PositionSource::Gnss, start);
        self.others = [None; MOST_AIDS];
        let place = match source {
            PositionSource::Gnss => Some(&mut self.gnss),
            PositionSource::Outside(_) => self.others.first_mut().map(|place| place.insert(good)),
        };
        if let Some(place) = place {
            *place = good;
        }
    }

    /// Takes another ranking. What was doubted by the old one gets another chance. The same one again changes nothing.
    pub(crate) fn rank(&mut self, ranking: SourceRanking) {
        if ranking == self.ranking {
            return;
        }
        self.ranking = ranking;
        let all = core::iter::once(&mut self.gnss).chain(self.others.iter_mut().flatten());
        for standing in all.filter(|standing| standing.trust == Trust::Doubted) {
            standing.trust = Trust::ComingBack;
            standing.good_at = None;
        }
    }

    pub(crate) fn allows(&self, source: PositionSource) -> bool {
        self.ranking.allows(source)
    }

    fn all(&self) -> impl Iterator<Item = &Standing> {
        core::iter::once(&self.gnss).chain(self.others.iter().flatten())
    }

    fn get(&self, source: PositionSource) -> Option<&Standing> {
        self.all().find(|standing| standing.source == source)
    }

    fn get_mut(&mut self, source: PositionSource) -> Option<&mut Standing> {
        let others = self.others.iter_mut().flatten();
        core::iter::once(&mut self.gnss)
            .chain(others)
            .find(|standing| standing.source == source)
    }

    /// The source that leads `now`.
    pub(crate) fn leader(&self, now: Micros) -> Option<PositionSource> {
        let good = self.all().filter(|standing| standing.is_good(now));
        let ranked = good.filter_map(|standing| Some((self.ranking.rank(standing.source)?, standing.source)));
        ranked.min_by_key(|(rank, _)| *rank).map(|(_, source)| source)
    }

    /// Whether a better source than this one leads.
    pub(crate) fn is_after_leader(&self, now: Micros, source: PositionSource) -> bool {
        let leader = self.leader(now).and_then(|leader| self.ranking.rank(leader));
        leader
            .zip(self.ranking.rank(source))
            .is_some_and(|(leader, own)| leader < own)
    }

    /// Whether what comes from `source` is only compared.
    pub(crate) fn is_held_back(&self, now: Micros, source: PositionSource) -> bool {
        self.is_after_leader(now, source) || self.is_doubted(source)
    }

    /// Whether `source` can't lead at the moment, even if it is the best.
    pub(crate) fn is_doubted(&self, source: PositionSource) -> bool {
        self.get(source).is_some_and(|standing| !standing.can_lead())
    }

    /// Notes that `source` gives a position `now` with this standard deviation along the ground, in metres.
    pub(crate) fn hear(&mut self, now: Micros, source: PositionSource, deviation: f64) {
        if self.get(source).is_none() {
            // There are as many places as sources that the listener keeps track of. If all are taken, one has been
            // forgotten there.
            let place = self
                .others
                .iter_mut()
                .min_by_key(|place| place.map(|standing| standing.heard_at));
            if let Some(place) = place {
                *place = Some(Standing::new(source, now));
            }
        }
        if let Some(standing) = self.get_mut(source) {
            standing.heard_at = now;
            standing.states_good = deviation <= LARGEST_LEADING_DEVIATION;
        }
    }

    /// Doubts `source`, whether or not its positions fit.
    pub(crate) fn doubt(&mut self, source: PositionSource) {
        if let Some(standing) = self.get_mut(source) {
            standing.trust = Trust::Doubted;
        }
    }

    /// What made it doubt `source` is over: it counts as one that has been away.
    pub(crate) fn believe_again(&mut self, source: PositionSource) {
        if let Some(standing) = self.get_mut(source) {
            standing.trust = Trust::ComingBack;
            standing.good_at = None;
        }
    }

    /// Whether the last position of `source` may correct the solution.
    pub(crate) fn may_correct(&self, source: PositionSource) -> bool {
        self.get(source)
            .is_some_and(|standing| standing.trust == Trust::ComingBack && standing.states_good)
    }

    /// Notes how far a position is from the solution `now`: the squared distance over the uncertainty of both.
    /// `is_after_better` says whether a better source leads.
    pub(crate) fn note_comparison(
        &mut self,
        now: Micros,
        source: PositionSource,
        distance: f64,
        is_after_better: bool,
    ) {
        let Some(standing) = self.get_mut(source) else {
            return;
        };
        let was_away = !is_after_better && !standing.is_good(now);
        if was_away && standing.trust == Trust::Settled {
            standing.trust = Trust::ComingBack;
        }
        standing.note_fit(now, distance <= LARGEST_DISTANCE, was_away);
        standing.trust = standing.next_trust(now, is_after_better);
    }

    /// Notes what the estimator has done with a position `now`.
    ///
    /// A good one counts even if it was rejected. If the solution was led astray by a source further down, the first ones
    /// of a better source don't fit, and that source would go on proving them wrong.
    pub(crate) fn note_judgement(&mut self, now: Micros, source: PositionSource, outcome: Outcome) {
        if let Some(standing) = self.get_mut(source)
            && standing.states_good
            && outcome != Outcome::Unused
        {
            standing.good_at = Some(now);
        }
    }
}

#[cfg(test)]
mod tests {
    use std::string::ToString;

    use super::*;

    const GNSS: PositionSource = PositionSource::Gnss;
    const FIRST: PositionSource = PositionSource::Outside(SourceId(1));
    const SECOND: PositionSource = PositionSource::Outside(SourceId(2));

    #[test]
    fn the_source_that_the_estimator_started_from_leads_at_once() {
        let mut standings = Standings::new(Micros(0), true);
        standings.start_from(Micros(0), FIRST);
        assert_eq!(standings.leader(Micros(0)), Some(FIRST));
        assert!(standings.is_doubted(GNSS), "it has to fit once");
        standings.start_from(Micros(0), GNSS);
        assert_eq!(standings.leader(Micros(0)), Some(GNSS));
    }

    fn seconds(seconds: f64) -> Micros {
        Micros::from_seconds(seconds).unwrap()
    }

    /// A position of `source` that is good to 1 m came to the estimator.
    fn judged(standings: &mut Standings, now: f64, source: PositionSource, is_rejected: bool) {
        standings.hear(seconds(now), source, 1.0);
        let (distance, outcome) = if is_rejected {
            (100.0, Outcome::Rejected)
        } else {
            (3.0, Outcome::Accepted)
        };
        // Nobody compares a fix of GNSS that isn't kept back.
        if source != GNSS {
            standings.note_comparison(seconds(now), source, distance, false);
        }
        standings.note_judgement(seconds(now), source, outcome);
    }

    fn ranked(ranking: SourceRanking) -> Standings {
        let mut standings = Standings::new(Micros(0), true);
        standings.rank(ranking);
        standings
    }

    #[test]
    fn a_ranking_names_at_least_one_source_none_twice_and_not_too_many() {
        for empty in [SourceRanking::new(&[]), SourceRanking::only(&[])] {
            assert_eq!(empty.unwrap_err().to_string(), "setting: the ranking names no source");
        }
        let twice = SourceRanking::new(&[FIRST, GNSS, FIRST]);
        assert_eq!(
            twice.unwrap_err().to_string(),
            "setting: the ranking names a source twice"
        );
        let many = [1, 2, 3, 4, 5, 6, 7, 8].map(|number| PositionSource::Outside(SourceId(number)));
        assert!(SourceRanking::only(&many[..MOST_RANKED]).is_ok());
        let too_many = SourceRanking::only(&many);
        assert_eq!(
            too_many.unwrap_err().to_string(),
            "setting: the ranking names too many sources"
        );
    }

    #[test]
    fn sources_that_are_not_named_come_last_or_are_left_out() {
        let ranking = SourceRanking::new(&[SECOND]).unwrap();
        let ranks =
            [SECOND, GNSS, FIRST, PositionSource::Outside(SourceId(u8::MAX))].map(|source| ranking.rank(source));
        assert!(ranks.is_sorted() && ranks[0].is_some(), "{ranks:?}");
        let ranking = SourceRanking::only(&[SECOND]).unwrap();
        assert_eq!(
            [SECOND, GNSS, FIRST].map(|source| ranking.allows(source)),
            [true, false, false]
        );
    }

    #[test]
    fn gnss_is_first_by_default() {
        let mut standings = Standings::new(Micros(0), true);
        judged(&mut standings, 1.0, SECOND, false);
        judged(&mut standings, 1.0, FIRST, false);
        assert_eq!(standings.leader(seconds(3.0)), Some(GNSS));
        assert_eq!(standings.leader(seconds(3.5)), Some(FIRST));
        assert_eq!(standings.leader(seconds(4.1)), None);
    }

    #[test]
    fn gnss_does_not_lead_before_its_first_fix_if_the_estimator_started_without_it() {
        let mut standings = Standings::new(Micros(0), false);
        assert_eq!(standings.leader(Micros(0)), None);
        judged(&mut standings, 0.1, FIRST, false);
        assert_eq!(standings.leader(seconds(0.1)), Some(FIRST));
        judged(&mut standings, 1.0, GNSS, false);
        assert_eq!(standings.leader(seconds(1.0)), Some(GNSS));
    }

    #[test]
    fn the_best_source_with_good_positions_leads() {
        let mut standings = ranked(SourceRanking::new(&[FIRST, GNSS]).unwrap());
        assert_eq!(standings.leader(seconds(1.0)), Some(GNSS));
        judged(&mut standings, 1.0, FIRST, false);
        assert_eq!(standings.leader(seconds(1.0)), Some(FIRST));
        assert!(standings.is_after_leader(seconds(1.0), GNSS));
        assert!(!standings.is_after_leader(seconds(1.0), FIRST));
        judged(&mut standings, 4.0, GNSS, false);
        // It says that it has become worse.
        standings.hear(seconds(4.0), FIRST, 11.0);
        standings.note_judgement(seconds(4.0), FIRST, Outcome::Accepted);
        assert_eq!(standings.leader(seconds(4.1)), Some(GNSS));
        assert!(!standings.is_after_leader(seconds(4.1), FIRST));
    }

    #[test]
    fn a_source_that_is_left_out_never_leads() {
        let mut standings = ranked(SourceRanking::only(&[FIRST]).unwrap());
        assert_eq!(standings.leader(Micros(0)), None);
        judged(&mut standings, 1.0, GNSS, false);
        assert_eq!(standings.leader(seconds(1.0)), None);
    }

    #[test]
    fn a_source_that_contradicts_a_better_one_is_doubted_until_it_fits() {
        let mut standings = Standings::new(Micros(0), true);
        judged(&mut standings, 0.5, FIRST, false);
        standings.note_comparison(seconds(1.0), FIRST, 17.0, true);
        assert!(standings.is_doubted(FIRST));
        judged(&mut standings, 5.0, FIRST, true);
        assert_eq!(standings.leader(seconds(5.0)), None);
        judged(&mut standings, 6.0, FIRST, false);
        assert_eq!(standings.leader(seconds(6.0)), Some(FIRST));
    }

    #[test]
    fn a_new_source_is_doubted_until_it_fits() {
        let mut standings = ranked(SourceRanking::new(&[FIRST, GNSS]).unwrap());
        judged(&mut standings, 1.0, GNSS, false);
        judged(&mut standings, 1.0, FIRST, true);
        assert_eq!(standings.leader(seconds(1.0)), Some(GNSS));
        // Nor does a new ranking help it.
        standings.rank(SourceRanking::only(&[FIRST]).unwrap());
        assert!(standings.is_doubted(FIRST));
        judged(&mut standings, 2.0, FIRST, false);
        assert_eq!(standings.leader(seconds(2.0)), Some(FIRST));
    }

    #[test]
    fn only_a_source_that_was_away_may_correct_the_solution() {
        let mut standings = ranked(SourceRanking::new(&[FIRST]).unwrap());
        let mut may_correct = |now, is_rejected| {
            judged(&mut standings, now, FIRST, is_rejected);
            standings.may_correct(FIRST)
        };
        for second in 1..=10 {
            assert!(may_correct(f64::from(second), false), "{second}");
        }
        assert!(!may_correct(11.0, false));
        // It jumps while it leads.
        assert!(!may_correct(12.0, true));
        assert!(!may_correct(13.0, false));
        assert!(may_correct(17.0, true));
        for second in 18..=27 {
            assert!(may_correct(f64::from(second), false), "{second}");
        }
        assert!(!may_correct(28.0, false));
    }

    #[test]
    fn a_source_that_is_not_good_enough_to_lead_never_corrects_the_solution() {
        let mut standings = ranked(SourceRanking::new(&[FIRST]).unwrap());
        for (now, deviation, may_correct) in [(4.0, 10.1, false), (5.0, 10.0, true)] {
            standings.hear(seconds(now), FIRST, deviation);
            standings.note_comparison(seconds(now), FIRST, 3.0, false);
            standings.note_judgement(seconds(now), FIRST, Outcome::Accepted);
            assert_eq!(standings.may_correct(FIRST), may_correct, "{deviation}");
            assert_eq!(
                standings.leader(seconds(now)),
                may_correct.then_some(FIRST),
                "{deviation}"
            );
        }
        assert_eq!(standings.leader(seconds(8.0)), Some(FIRST));
        assert_eq!(standings.leader(Micros(8_000_001)), None);
    }

    /// So its time to correct the solution starts with its first good position.
    #[test]
    fn a_source_that_is_not_good_enough_to_lead_counts_as_away() {
        let mut standings = ranked(SourceRanking::new(&[FIRST]).unwrap());
        for second in 1..=60 {
            standings.hear(seconds(f64::from(second)), FIRST, 11.0);
            standings.note_comparison(seconds(f64::from(second)), FIRST, 3.0, false);
            standings.note_judgement(seconds(f64::from(second)), FIRST, Outcome::Accepted);
            assert!(
                !standings.may_correct(FIRST) && !standings.is_doubted(FIRST),
                "{second}"
            );
        }
        for second in 61..=80 {
            judged(&mut standings, f64::from(second), FIRST, true);
            assert!(standings.may_correct(FIRST), "{second}");
        }
        judged(&mut standings, 81.0, FIRST, true);
        assert!(standings.is_doubted(FIRST));
    }

    #[test]
    fn a_leader_that_does_not_fit_any_more_makes_room() {
        let mut standings = ranked(SourceRanking::new(&[FIRST, GNSS]).unwrap());
        for second in 1..=16 {
            let is_wrong = second > 11;
            judged(&mut standings, f64::from(second), GNSS, false);
            judged(&mut standings, f64::from(second), FIRST, is_wrong);
            assert_eq!(standings.leader(seconds(f64::from(second))), Some(FIRST));
        }
        judged(&mut standings, 17.0, FIRST, true);
        assert_eq!(standings.leader(seconds(17.0)), Some(GNSS));
        // The same ranking again changes nothing.
        standings.rank(SourceRanking::new(&[FIRST, GNSS]).unwrap());
        assert!(standings.is_doubted(FIRST));
        // Another one gives it another chance, and time to correct the solution.
        standings.rank(SourceRanking::new(&[FIRST]).unwrap());
        for second in 18..=37 {
            judged(&mut standings, f64::from(second), FIRST, true);
            assert_eq!(standings.leader(seconds(f64::from(second))), Some(FIRST), "{second}");
        }
        judged(&mut standings, 38.0, FIRST, true);
        assert!(standings.is_doubted(FIRST));
    }

    #[test]
    fn one_that_fits_in_between_starts_the_count_again() {
        let mut standings = ranked(SourceRanking::new(&[FIRST]).unwrap());
        for second in 1..=60 {
            judged(&mut standings, f64::from(second), FIRST, second > 12 && second % 4 != 0);
        }
        assert!(!standings.is_doubted(FIRST));
    }

    #[test]
    fn a_new_source_takes_the_place_of_the_one_that_was_heard_first() {
        let mut standings = Standings::new(Micros(0), true);
        for number in 1..=7 {
            judged(
                &mut standings,
                f64::from(number),
                PositionSource::Outside(SourceId(number)),
                false,
            );
        }
        let is_known = |source| standings.get(source).is_some();
        assert_eq!([GNSS, FIRST, SECOND].map(is_known), [true, false, true]);
    }
}
