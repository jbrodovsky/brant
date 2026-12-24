//! Positions and velocities from outside of the autopilot, while an x500 flies a whole mission.
//!
//! The source knows the truth and adds its errors to it. It isn't any real one: what counts is what the autopilot makes
//! of its messages. They usually come 150 ms late, as over a serial line after some work on a companion computer.

use std::collections::VecDeque;

use brant_flight::strapdown::nalgebra::{UnitQuaternion, Vector3};
use brant_flight::{Aid, Failsafe, MissionItem, Mode, OutsideTrouble};
use rand_chacha::ChaCha12Rng;
use rand_chacha::rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal};
use strapdown::uom::si::{length, velocity};
use strapdown::{
    Covariance, Ltp, Micros, NavError, Ned, PositionFix, Rot, SensorEvent, SensorSample, SourceId, Vec3, VelocityFix,
};
use strapdown_physics::BodyState;

use crate::flight::SAMPLES_PER_SECOND;
use crate::multirotor_mission::{Knowledge, Moment, Trip, for_seeds, waypoint};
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
        trip.gnss_fails = true;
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
            trip.gnss_fails = true;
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
        trip.gnss_fails = true;
        trip.go_on(100.0);
        let astray = from_waypoint(&trip.last());
        trip.gnss_fails = false;
        trip.go_on(30.0);
        let last = trip.last();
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
        trip.gnss_fails = true;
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
