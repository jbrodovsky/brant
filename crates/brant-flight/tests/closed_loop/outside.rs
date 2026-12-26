//! Positions and velocities from outside of the autopilot, while an x500 flies a whole mission.
//!
//! The source knows the truth and adds its errors to it. It isn't any real one: what counts is what the autopilot makes
//! of its messages. They usually come 150 ms late, as over a serial line after some work on a companion computer.

use std::collections::VecDeque;

use brant_flight::strapdown::nalgebra::{UnitQuaternion, Vector3};
use brant_flight::{
    Aid, Failsafe, GnssUse, MissionItem, Mode, OutsideLimits, OutsideTrouble, PositionSource, SourceRanking,
};
use rand_chacha::ChaCha12Rng;
use rand_chacha::rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal};
use strapdown::uom::si::f64::Angle;
use strapdown::uom::si::{angle, length, velocity};
use strapdown::{
    Covariance, Ltp, Micros, NavError, Ned, PositionFix, Rot, SensorEvent, SensorSample, SourceId, Vec3, VelocityFix,
};
use strapdown_physics::BodyState;

use crate::flight::SAMPLES_PER_SECOND;
use crate::multirotor_mission::{Knowledge, MOTION_CAPTURE, Moment, Receiver, STANDING, Trip, for_seeds, waypoint};
use crate::sensing::{meters, plane, seconds};

/// Every test flies these many seeds of the gusts, of the noise of the sensors and of that of the source.
const SEEDS: u64 = 20;
const SOURCE: SourceId = SourceId(7);
/// How long the vehicle hovers at its waypoint, in seconds. Without GNSS, its position is lost after 30 to 100 s.
const HOVER: f64 = 180.0;
const HEIGHT: f64 = 40.0;

/// A source of positions or velocities.
#[derive(Debug, Clone)]
pub(crate) struct Source {
    aid: Aid,
    /// The time from one message to the next.
    interval: Micros,
    /// The standard deviation of its noise along each axis, in m or m/s.
    noise: f64,
    /// The one that it states.
    stated: f64,
    /// What it is wrong by to the north, in m or m/s.
    wrong_by: f64,
    /// By how much that grows in a second.
    drift: f64,
    /// How long a message takes.
    late_by: Micros,
    /// From when on nothing comes any more.
    stops_at: Option<Micros>,
    /// Changes its messages at the last moment.
    damage: fn(&mut SensorEvent),
    random: ChaCha12Rng,
    next_at: Micros,
    on_the_way: VecDeque<SensorEvent>,
}

impl Source {
    fn new(aid: Aid, interval: Micros, noise: f64, seed: u64) -> Self {
        Self {
            aid,
            interval,
            noise,
            stated: noise,
            wrong_by: 0.0,
            drift: 0.0,
            late_by: Micros(150_000),
            stops_at: None,
            damage: |_| {},
            random: ChaCha12Rng::seed_from_u64(seed),
            next_at: Micros(0),
            on_the_way: VecDeque::new(),
        }
    }

    /// Twice a second, good to 1.5 m along each axis.
    fn positions(seed: u64) -> Self {
        Self::new(Aid::Position, Micros(500_000), 1.5, seed)
    }

    /// Ten times a second, good to 0.2 m/s along each axis.
    fn velocities(seed: u64) -> Self {
        Self::new(Aid::Velocity, Micros(100_000), 0.2, seed)
    }

    /// Measures if it is time to, and gives the messages that have arrived by `now`.
    pub(crate) fn listen(&mut self, now: Micros, truth: &BodyState) -> Vec<SensorEvent> {
        if now >= self.next_at {
            self.next_at = Micros(now.0.saturating_add(self.interval.0));
            let event = self.measure(now, truth);
            if self.stops_at.is_none_or(|end| now < end) {
                self.on_the_way.push_back(event);
            }
        }
        let mut arrived = Vec::new();
        while self.on_the_way.front().is_some_and(|event| event.available_at <= now) {
            arrived.extend(self.on_the_way.pop_front());
        }
        arrived
    }

    fn measure(&mut self, now: Micros, truth: &BodyState) -> SensorEvent {
        self.wrong_by += self.drift * self.interval.as_seconds();
        let noise = Vector3::from_fn(|_, _| StandardNormal.sample(&mut self.random));
        let error = noise * self.noise + Vector3::x() * self.wrong_by;
        let sample = match self.aid {
            Aid::Position => SensorSample::Position(PositionFix {
                source: SOURCE,
                position: truth.position + plane().axes() * Vec3::from_si(error),
                covariance: Covariance::from_standard_deviations::<length::meter>([self.stated; 3]),
                lever_arm: Vec3::zeros(),
                is_reference: false,
            }),
            Aid::Velocity => {
                // So near to the point where the plane touches the Earth, its axes are north, east and down.
                let to_ned: Rot<Ltp, Ned> = Rot::from_raw(UnitQuaternion::identity());
                let velocity = to_ned * (plane().axes().inverse() * truth.velocity);
                SensorSample::Velocity(VelocityFix {
                    source: SOURCE,
                    velocity: velocity + Vec3::from_si(error),
                    covariance: Covariance::from_standard_deviations::<velocity::meter_per_second>([self.stated; 3]),
                    lever_arm: Vec3::zeros(),
                })
            }
        };
        let mut event = SensorEvent {
            measured_at: now,
            available_at: Micros(now.0.saturating_add(self.late_by.0)),
            sample,
        };
        (self.damage)(&mut event);
        event
    }
}

/// To a place 100 m away, a long hover there, and back.
fn mission() -> [MissionItem; 5] {
    [
        MissionItem::TakeOff { height: meters(HEIGHT) },
        waypoint(100.0, 0.0, HEIGHT),
        MissionItem::Loiter {
            duration: seconds(HOVER),
            radius: meters(50.0),
        },
        MissionItem::Return,
        MissionItem::Land,
    ]
}

/// An x500 on its way to the place of its hover, with this source.
fn on_its_way(seed: u64, source: Option<Source>) -> Trip {
    let mut trip = Trip::armed(Knowledge::Estimated, seed, &mission());
    trip.source = source;
    trip.go_on_until(2, |moment| moment.is_in(Mode::Mission));
    trip
}

/// One that hovers, and has done so for 10 s.
fn hovering(seed: u64, source: Option<Source>) -> Trip {
    let mut trip = on_its_way(seed, source);
    trip.go_on_until(2, |moment| moment.place.x > 98.0);
    trip.go_on(10.0);
    trip
}

/// How far from its waypoint it truly is.
fn from_waypoint(moment: &Moment) -> f64 {
    (moment.place.x - 100.0).hypot(moment.place.y)
}

fn seconds_of(moments: usize) -> f64 {
    let moments = f64::from(u32::try_from(moments).unwrap());
    moments / f64::from(u32::try_from(SAMPLES_PER_SECOND).unwrap())
}

fn mean_and_worst(numbers: &[f64]) -> String {
    let count = f64::from(u32::try_from(numbers.len()).unwrap());
    let worst = numbers.iter().copied().fold(0.0, f64::max);
    format!(
        "{:.2} m on average, {worst:.2} m at worst",
        numbers.iter().sum::<f64>() / count
    )
}

/// How far from the start each flight lands whose hover, way back and landing have no GNSS.
fn distances_without_gnss(source: fn(u64) -> Source) -> Vec<f64> {
    let landings = for_seeds(SEEDS, |seed| {
        let mut trip = hovering(seed, Some(source(seed)));
        trip.receiver = Receiver::WithoutFix;
        let landing = trip.go_on_to_the_end();
        (landing, trip.moments)
    });
    let mut distances = Vec::new();
    for (seed, (landing, moments)) in (1..).zip(landings) {
        let context = format!("{seed}: {landing:.2?}");
        assert!(moments.iter().all(|moment| moment.failsafe.is_none()), "{context}");
        landing.check_down(&context);
        distances.push(landing.distance);
    }
    distances
}

#[test]
fn with_positions_from_outside_it_finishes_its_mission_without_gnss() {
    let distances = distances_without_gnss(Source::positions);
    println!("positions: lands {} from the start", mean_and_worst(&distances));
    assert!(distances.iter().all(|distance| *distance < 4.0), "{distances:?}");
}

/// They don't say where the vehicle is, so its position slowly gets worse.
#[test]
fn with_velocities_from_outside_it_finishes_its_mission_without_gnss() {
    let distances = distances_without_gnss(Source::velocities);
    println!("velocities: lands {} from the start", mean_and_worst(&distances));
    assert!(distances.iter().all(|distance| *distance < 8.0), "{distances:?}");
}

/// On its way back, the vehicle flies more than 8 m in the time that a message takes.
#[test]
fn positions_that_come_late_are_as_good() {
    let distances = distances_without_gnss(|seed| Source {
        late_by: Micros(900_000),
        ..Source::positions(seed)
    });
    println!("900 ms late: lands {} from the start", mean_and_worst(&distances));
    assert!(distances.iter().all(|distance| *distance < 4.0), "{distances:?}");
}

/// First GNSS is lost, and a minute later the source as well. Then the vehicle does what it does without a source.
#[test]
fn if_the_source_stops_too_the_navigation_is_lost_as_without_one() {
    let lasted = |minute_with_source: bool| {
        for_seeds(SEEDS, |seed| {
            let source = minute_with_source.then(|| Source::positions(seed));
            let mut trip = hovering(seed, source);
            trip.receiver = Receiver::WithoutFix;
            if let Some(source) = &mut trip.source {
                source.stops_at = Some(Micros(trip.moments.last().unwrap().time.0 + 60_000_000));
            }
            let begin = trip.moments.len();
            trip.go_on_until(5, |moment| moment.failsafe.is_some());
            let last = trip.last();
            assert!(
                matches!(last.failsafe, Some(Failsafe::NavigationLost(_))),
                "{seed}: {last:?}"
            );
            let trouble = last.outside.get(SOURCE, Aid::Position).map(|aid| aid.trouble);
            assert_eq!(trouble, minute_with_source.then_some(Some(OutsideTrouble::Silent)));
            let lasted = seconds_of(trip.moments.len() - begin);
            trip.go_on_until(5, |moment| moment.armed.is_none());
            lasted
        })
    };
    let shortest = |times: Vec<f64>| times.into_iter().fold(f64::MAX, f64::min);
    let alone = shortest(lasted(false));
    let with_source = shortest(lasted(true));
    println!(
        "the navigation lasts {alone:.0} s without GNSS, and {with_source:.0} s if a source goes on for 60 s of it"
    );
    assert!(with_source > alone + 50.0, "{alone} {with_source}");
}

/// Without GNSS, the vehicle can't know that its source is led astray. It goes along, and comes back with GNSS.
#[test]
fn a_source_that_drifts_is_given_up_when_gnss_is_back() {
    let ways = for_seeds(SEEDS, |seed| {
        let source = Source {
            drift: 0.3,
            ..Source::positions(seed)
        };
        let mut trip = on_its_way(seed, None);
        trip.go_on_until(2, |moment| moment.place.x > 98.0);
        trip.source = Some(source);
        trip.receiver = Receiver::WithoutFix;
        trip.go_on(100.0);
        let astray = from_waypoint(&trip.last());
        assert_eq!(trip.last().position_source, Some(FROM_SOURCE), "{seed}");
        trip.receiver = Receiver::Good;
        trip.go_on(30.0);
        let last = trip.last();
        assert_eq!(
            (last.position_source, last.gnss),
            (Some(PositionSource::Gnss), Some(GnssUse::InUse))
        );
        let aid = last.outside.get(SOURCE, Aid::Position).copied().unwrap();
        assert!(aid.is_in_reserve, "{seed}: {aid:?}");
        assert_eq!(aid.trouble, Some(OutsideTrouble::Rejected), "{seed}");
        (astray, from_waypoint(&last))
    });
    let (astray, back): (Vec<_>, Vec<_>) = ways.into_iter().unzip();
    println!("led astray by {}", mean_and_worst(&astray));
    println!("30 s after GNSS is back, off by {}", mean_and_worst(&back));
    assert!(back.iter().all(|distance| *distance < 4.0), "{back:?}");
}

/// A bad source, by its name, and the trouble that it is in at some time.
type BadSource = (&'static str, fn(Source) -> Source, OutsideTrouble);

/// Changes what a position says.
fn change(event: &mut SensorEvent, change: impl Fn(&mut PositionFix)) {
    if let SensorSample::Position(fix) = &mut event.sample {
        change(fix);
    }
}

fn damaged(source: Source, damage: fn(&mut SensorEvent)) -> Source {
    Source { damage, ..source }
}

const REFUSED_COVARIANCE: OutsideTrouble = OutsideTrouble::Refused(NavError::Invalid {
    what: "covariance of an outside message",
});
const REFUSED_NUMBERS: OutsideTrouble = OutsideTrouble::Refused(NavError::NonFinite {
    what: "outside message",
});

/// All that can be wrong with a source of positions.
const BAD_SOURCES: [BadSource; 12] = [
    (
        "30 m off",
        |source| Source {
            wrong_by: 30.0,
            ..source
        },
        OutsideTrouble::Rejected,
    ),
    (
        "drifts by 0.3 m/s",
        |source| Source { drift: 0.3, ..source },
        OutsideTrouble::Rejected,
    ),
    (
        "claims 1 cm",
        |source| Source { stated: 0.01, ..source },
        OutsideTrouble::Rejected,
    ),
    (
        "stops",
        |source| Source {
            stops_at: Some(Micros(60_000_000)),
            ..source
        },
        OutsideTrouble::Silent,
    ),
    (
        "2 s late",
        |source| Source {
            late_by: Micros(2_000_000),
            ..source
        },
        OutsideTrouble::TooOld,
    ),
    (
        "from the future",
        |source| damaged(source, |event| event.measured_at.0 += 10_000_000),
        OutsideTrouble::FromTheFuture,
    ),
    (
        "always the same stamp",
        |source| {
            damaged(source, |event| {
                event.measured_at = Micros(event.measured_at.0 / 3_000_000 * 3_000_000);
            })
        },
        OutsideTrouble::OutOfOrder,
    ),
    (
        "NaN",
        |source| {
            damaged(source, |event| {
                change(event, |fix| fix.position = fix.position * f64::NAN);
            })
        },
        REFUSED_NUMBERS,
    ),
    (
        "at the centre of the Earth",
        |source| damaged(source, |event| change(event, |fix| fix.position = Vec3::zeros())),
        OutsideTrouble::Rejected,
    ),
    (
        "infinite lever arm",
        |source| {
            damaged(source, |event| {
                change(event, |fix| {
                    fix.lever_arm = Vec3::forward_right_down::<length::meter>(f64::INFINITY, 0.0, 0.0);
                });
            })
        },
        REFUSED_NUMBERS,
    ),
    (
        "no uncertainty",
        |source| Source { stated: 0.0, ..source },
        REFUSED_COVARIANCE,
    ),
    (
        "uncertainty is NaN",
        |source| Source {
            stated: f64::NAN,
            ..source
        },
        REFUSED_COVARIANCE,
    ),
];

/// The whole of a short mission, with this source from the moment it is armed.
fn short_flight(seed: u64, source: Option<Source>) -> Vec<Moment> {
    let items = [
        MissionItem::TakeOff { height: meters(10.0) },
        waypoint(60.0, 0.0, 10.0),
        MissionItem::Return,
        MissionItem::Land,
    ];
    let mut trip = Trip::armed(Knowledge::Estimated, seed, &items);
    trip.source = source;
    trip.go_on_to_the_end();
    trip.moments
}

/// While GNSS works, no source changes anything: every flight is the same to the last bit as the one without a source.
#[test]
fn with_gnss_no_source_changes_the_flight() {
    let seed = 1;
    let alone = short_flight(seed, None);
    let good: [BadSource; 1] = [("good", |source| source, OutsideTrouble::Rejected)];
    let sources = [&good[..], &BAD_SOURCES].concat();
    let count = u64::try_from(sources.len()).unwrap();
    let flights = for_seeds(count, |number| {
        let (_, make, _) = sources[usize::try_from(number).unwrap() - 1];
        short_flight(seed, Some(make(Source::positions(seed))))
    });
    for ((name, _, trouble), flight) in sources.iter().zip(flights) {
        let truth = |moments: &[Moment]| -> Vec<_> {
            moments
                .iter()
                .map(|moment| (moment.place, moment.known_height, moment.off_by_sigmas))
                .collect()
        };
        assert!(truth(&flight) == truth(&alone), "{name}");
        let is_noted = flight.iter().any(|moment| {
            let aid = moment.outside.get(SOURCE, Aid::Position);
            aid.is_some_and(|aid| aid.trouble == Some(*trouble))
        });
        assert!(
            is_noted || *name == "good",
            "{name}: {:?}",
            flight[flight.len() / 2].outside
        );
        println!("{name}: {} moments, all the same", flight.len());
    }
}

/// Without GNSS, messages that can't be used are as good as none.
#[test]
fn without_gnss_a_useless_source_changes_nothing() {
    let fly = |source: Option<Source>| {
        let mut trip = hovering(1, source);
        trip.receiver = Receiver::WithoutFix;
        trip.go_on(60.0);
        trip.moments.iter().map(|moment| moment.place).collect::<Vec<_>>()
    };
    let useless: Vec<_> = BAD_SOURCES
        .into_iter()
        .filter(|(.., trouble)| {
            matches!(
                trouble,
                OutsideTrouble::Refused(_) | OutsideTrouble::TooOld | OutsideTrouble::FromTheFuture
            )
        })
        .collect();
    let count = u64::try_from(useless.len()).unwrap();
    let alone = fly(None);
    let flights = for_seeds(count, |number| {
        let (_, make, _) = useless[usize::try_from(number).unwrap() - 1];
        fly(Some(make(Source::positions(1))))
    });
    for ((name, ..), flight) in useless.iter().zip(flights) {
        assert!(flight == alone, "{name}");
    }
}

// ---- The ranking ----

const FROM_SOURCE: PositionSource = PositionSource::Outside(SOURCE);

fn source_first() -> SourceRanking {
    SourceRanking::new(&[FROM_SOURCE, PositionSource::Gnss]).unwrap()
}

/// A vehicle that has hovered for 100 s while its fixes were led away by 0.5 m/s, always saying that they are good. The
/// source is good. This also says how far the vehicle got from its waypoint.
fn deceived(seed: u64, ranking: SourceRanking) -> (f64, Trip) {
    let mut trip = on_its_way(seed, Some(Source::positions(seed)));
    trip.rank_sources(ranking);
    trip.go_on_until(2, |moment| moment.place.x > 98.0);
    trip.go_on(10.0);
    trip.gnss_drift = 0.5;
    let begin = trip.moments.len();
    trip.go_on(100.0);
    let farthest = trip.moments[begin..].iter().map(from_waypoint).fold(0.0, f64::max);
    (farthest, trip)
}

#[test]
fn gnss_that_is_led_astray_does_no_harm_after_a_better_source() {
    let distances = for_seeds(SEEDS, |seed| {
        let (farthest, trip) = deceived(seed, source_first());
        let last = trip.last();
        assert_eq!(last.position_source, Some(FROM_SOURCE));
        assert_eq!(last.gnss, Some(GnssUse::Doubted));
        assert!(last.failsafe.is_none());
        farthest
    });
    println!("the source first: off by {}", mean_and_worst(&distances));
    assert!(distances.iter().all(|distance| *distance < 5.0), "{distances:?}");
    let distances = for_seeds(SEEDS, |seed| deceived(seed, SourceRanking::default()).0);
    println!("GNSS first: off by {}", mean_and_worst(&distances));
    assert!(distances.iter().all(|distance| *distance > 30.0), "{distances:?}");
}

/// What is doubted doesn't take over at once when the better source stops.
#[test]
fn gnss_that_is_doubted_does_not_take_over_at_once() {
    let times = for_seeds(SEEDS, |seed| {
        let (_, mut trip) = deceived(seed, source_first());
        trip.source = None;
        let begin = trip.moments.len();
        trip.go_on_until(2, |moment| moment.gnss == Some(GnssUse::InUse));
        seconds_of(trip.moments.len() - begin)
    });
    let shortest = times.iter().copied().fold(f64::MAX, f64::min);
    let longest = times.iter().copied().fold(0.0, f64::max);
    println!("fixes that are 50 m off and more are used {shortest:.0} to {longest:.0} s after the last good position");
    assert!(shortest > 10.0, "{times:?}");
}

/// How far the vehicle is from its waypoint after it has followed fixes that were led away, and 30 s after its better
/// source has come back.
fn brought_back(come_back: impl Fn(&mut Trip) + Sync, ranking: SourceRanking, stops: bool) -> (Vec<f64>, Vec<f64>) {
    let distances = for_seeds(SEEDS, |seed| {
        let mut trip = on_its_way(seed, Some(Source::positions(seed)));
        trip.rank_sources(ranking);
        trip.go_on_until(2, |moment| moment.place.x > 98.0);
        let source = trip.source.take_if(|_| stops);
        trip.gnss_drift = 0.5;
        trip.go_on(60.0);
        let astray = from_waypoint(&trip.last());
        trip.source = trip.source.take().or(source);
        come_back(&mut trip);
        trip.go_on(30.0);
        let last = trip.last();
        assert_eq!(last.position_source, Some(FROM_SOURCE), "{seed}: {last:?}");
        assert!(trip.moments.iter().all(|moment| moment.failsafe.is_none()), "{seed}");
        (astray, from_waypoint(&last))
    });
    distances.into_iter().unzip()
}

#[test]
fn a_better_source_that_comes_back_corrects_the_solution() {
    let (astray, back) = brought_back(|_| {}, source_first(), true);
    println!("without its source, led astray by {}", mean_and_worst(&astray));
    println!("30 s after it is back, off by {}", mean_and_worst(&back));
    assert!(back.iter().all(|distance| *distance < 5.0), "{back:?}");
}

/// Something finds out in flight that the receiver is deceived, and says so with another ranking.
#[test]
fn a_new_ranking_in_flight_corrects_the_solution() {
    let come_back = |trip: &mut Trip| trip.rank_sources(SourceRanking::only(&[FROM_SOURCE]).unwrap());
    let (astray, back) = brought_back(come_back, SourceRanking::default(), false);
    println!("with GNSS first, led astray by {}", mean_and_worst(&astray));
    println!("30 s after the new ranking, off by {}", mean_and_worst(&back));
    assert!(back.iter().all(|distance| *distance < 5.0), "{back:?}");
}

/// The first in the ranking is far off, from its first message on or after a jump. Then GNSS leads.
#[test]
fn a_better_source_that_is_far_off_makes_room() {
    for (name, wrong_from_the_start) in [("from the start", true), ("after a jump", false)] {
        let landings = for_seeds(SEEDS, |seed| {
            let wrong_by = if wrong_from_the_start { 100.0 } else { 0.0 };
            let source = Source {
                wrong_by,
                ..Source::positions(seed)
            };
            let mut trip = on_its_way(seed, Some(source));
            trip.rank_sources(source_first());
            trip.go_on_until(2, |moment| moment.place.x > 98.0);
            trip.source.as_mut().unwrap().wrong_by = 100.0;
            let begin = trip.moments.len();
            trip.go_on(60.0);
            let farthest = trip.moments[begin..].iter().map(from_waypoint).fold(0.0, f64::max);
            let last = trip.last();
            assert_eq!(last.position_source, Some(PositionSource::Gnss), "{seed}: {last:?}");
            let landing = trip.go_on_to_the_end();
            assert!(trip.moments.iter().all(|moment| moment.failsafe.is_none()), "{seed}");
            (farthest, landing)
        });
        let distances: Vec<_> = landings.iter().map(|(farthest, _)| *farthest).collect();
        println!("100 m off {name}: the vehicle is off by {}", mean_and_worst(&distances));
        for (seed, (_, landing)) in (1..).zip(landings) {
            landing.check(&format!("{name}, {seed}: {landing:.2?}"));
        }
    }
}

/// Flies from the arming to the landing, with a source of positions that is there before the arming.
fn whole_mission(seed: u64, ranking: SourceRanking, change: fn(&mut Trip)) -> Trip {
    let items = [
        MissionItem::TakeOff { height: meters(10.0) },
        waypoint(60.0, 0.0, 10.0),
        MissionItem::Return,
        MissionItem::Land,
    ];
    let mut trip = Trip::disarmed(Knowledge::Estimated, seed, &items);
    trip.rank_sources(ranking);
    trip.source = Some(Source::positions(seed));
    change(&mut trip);
    trip.arm()
}

fn assert_flies_without_gnss(name: &str, ranking: SourceRanking, gnss: Option<GnssUse>, change: fn(&mut Trip)) {
    let landings = for_seeds(SEEDS, |seed| {
        let mut trip = whole_mission(seed, ranking, change);
        assert_eq!(trip.started_from, Some(FROM_SOURCE), "{seed}");
        let landing = trip.go_on_to_the_end();
        let flying = || trip.moments.iter().filter(|moment| moment.armed.is_some());
        assert!(
            flying().all(|moment| moment.gnss.is_none() || moment.gnss == gnss),
            "{seed}"
        );
        assert!(
            flying().all(|moment| moment.position_source == Some(FROM_SOURCE)),
            "{seed}"
        );
        assert!(flying().all(|moment| moment.failsafe.is_none()), "{seed}");
        landing
    });
    let distances: Vec<_> = landings.iter().map(|landing| landing.distance).collect();
    println!("{name}: lands {} from the start", mean_and_worst(&distances));
    for (seed, landing) in (1..).zip(landings) {
        assert!(landing.distance < 4.0, "{seed}: {landing:.2?}");
        landing.check_down(&format!("{seed}: {landing:.2?}"));
    }
}

#[test]
fn it_arms_and_flies_a_whole_mission_without_a_gnss_receiver() {
    let ranking = SourceRanking::default();
    assert_flies_without_gnss("no receiver", ranking, None, |trip| {
        trip.receiver = Receiver::WithoutFix;
    });
}

#[test]
fn it_arms_and_flies_a_whole_mission_with_gnss_that_is_wrong_from_the_start() {
    let deceive = |trip: &mut Trip| trip.gnss_wrong_by = 1_000.0;
    assert_flies_without_gnss("GNSS 1 km off", source_first(), Some(GnssUse::Doubted), deceive);
}

#[test]
fn it_arms_and_flies_a_whole_mission_with_gnss_left_out() {
    let deceive = |trip: &mut Trip| trip.gnss_wrong_by = 1_000.0;
    let ranking = SourceRanking::only(&[FROM_SOURCE]).unwrap();
    assert_flies_without_gnss("GNSS left out", ranking, Some(GnssUse::LeftOut), deceive);
}

/// How far off the height is that the vehicle knows, RMS from the take-off to the landing, in metres. It flies through a hall
/// with motion capture, which is good to 2 mm, and which it believes to be as good as `limits` say.
fn height_error_with_motion_capture(limits: OutsideLimits) -> f64 {
    let items = [
        MissionItem::TakeOff { height: meters(3.0) },
        waypoint(8.0, 0.0, 3.0),
        waypoint(0.0, 0.0, 3.0),
        MissionItem::Land,
    ];
    let errors = for_seeds(SEEDS, |seed| {
        let mut trip = Trip::disarmed(Knowledge::Estimated, seed, &items);
        trip.believe_sources(limits, &items);
        trip.receiver = Receiver::WithoutFix;
        trip.source = Some(Source {
            late_by: Micros(12_000),
            stated: 0.005,
            ..Source::new(Aid::Position, Micros(40_000), 0.002, seed)
        });
        let mut trip = trip.arm();
        trip.go_on_to_the_end().check_down(&format!("{seed}"));
        let flying = trip.moments.iter().filter(|moment| moment.armed.is_some());
        assert!(flying.clone().all(|moment| moment.failsafe.is_none()), "{seed}");
        // What it knows counts from where its centre of mass stood, and so is lower by that.
        let off: Vec<f64> = flying
            .map(|moment| moment.known_height + STANDING - moment.place.z)
            .collect();
        (off.iter().map(|off| off * off).sum::<f64>() / off.len() as f64).sqrt()
    });
    println!("{limits:?}: the height is off by {}", mean_and_worst(&errors));
    errors.into_iter().fold(0.0, f64::max)
}

#[test]
fn a_hall_with_motion_capture_is_worth_tighter_limits() {
    let usual = height_error_with_motion_capture(OutsideLimits::default());
    let tight = height_error_with_motion_capture(OutsideLimits {
        position: meters(0.01),
        ..OutsideLimits::default()
    });
    assert!(
        tight < 0.02 && tight < 0.5 * usual,
        "{tight:.4} m, and with the usual limits {usual:.4} m"
    );
}

/// Up to 3 m, 8 m through a hall and back, and down.
fn through_a_hall() -> [MissionItem; 4] {
    [
        MissionItem::TakeOff { height: meters(3.0) },
        waypoint(8.0, 0.0, 3.0),
        waypoint(0.0, 0.0, 3.0),
        MissionItem::Land,
    ]
}

/// The heading is only measured before the flight. Then the gyroscopes hold it.
#[test]
fn it_arms_and_flies_in_a_hall_with_neither_gnss_nor_a_magnetometer() {
    let landings = for_seeds(SEEDS, |seed| {
        let mut trip = Trip::in_a_hall(seed, &through_a_hall()).arm();
        let from_motion_capture = Some(PositionSource::Outside(MOTION_CAPTURE));
        assert_eq!(trip.started_from, from_motion_capture, "{seed}");
        let landing = trip.go_on_to_the_end();
        let mut flying = trip.moments.iter().filter(|moment| moment.armed.is_some());
        assert!(
            flying.all(|moment| moment.failsafe.is_none() && moment.position_source == from_motion_capture),
            "{seed}"
        );
        let beside = trip
            .moments
            .iter()
            .map(|moment| moment.place.y.abs())
            .fold(0.0, f64::max);
        (landing, beside)
    });
    let (landings, beside): (Vec<_>, Vec<_>) = landings.into_iter().unzip();
    let distances: Vec<_> = landings.iter().map(|landing| landing.distance).collect();
    println!("in a hall: lands {} from the start", mean_and_worst(&distances));
    println!("in a hall: beside its line by {}", mean_and_worst(&beside));
    for (seed, landing) in (1..).zip(landings) {
        landing.check_down(&format!("{seed}: {landing:.2?}"));
    }
    assert!(
        distances.iter().chain(&beside).all(|distance| *distance < 0.3),
        "{distances:?} {beside:?}"
    );
}

/// Changes what motion capture says. `false` loses the message.
type Fault = fn(&mut SensorSample) -> bool;

#[test]
fn a_heading_from_outside_that_is_missing_or_wrong_keeps_it_on_the_ground() {
    let cases: [(Fault, &str); 3] = [
        (
            |sample| !matches!(sample, SensorSample::Heading(_)),
            "no heading: nothing from heading source 3 in the last 5 s",
        ),
        (
            |sample| {
                if let SensorSample::Heading(fix) = sample {
                    fix.sigma = Angle::new::<angle::degree>(40.0);
                }
                true
            },
            "no heading: heading source 3 says that it is uncertain by 40 deg",
        ),
        (
            |sample| !matches!(sample, SensorSample::Position(_) | SensorSample::Heading(_)),
            "nothing from GNSS in the last 5 s; no heading: nothing from heading source 3 in the last 5 s",
        ),
    ];
    for (fault, expected) in cases {
        let mut trip = Trip::in_a_hall(1, &through_a_hall());
        trip.motion_capture = fault;
        let reasons = trip.not_ready_after(20.0);
        assert!(reasons.contains(expected), "{reasons}");
    }
    // One that stops makes the vehicle wait again, although it was ready.
    let mut trip = Trip::in_a_hall(1, &through_a_hall());
    trip.go_on(20.0);
    assert!(trip.is_ready());
    trip.motion_capture = |sample| !matches!(sample, SensorSample::Heading(_));
    let reasons = trip.not_ready_after(7.0);
    assert!(reasons.contains("nothing from heading source 3"), "{reasons}");
}
