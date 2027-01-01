//! How a flight went: how close the vehicle stayed to its legs, and how well the estimator knew where it was.

use std::fmt;

use brant_flight::{ControlFault, Failure, LegDistance, NavigationFrame, NoisyImu, Status};
use strapdown::nalgebra::{Matrix3, Vector3};
use strapdown::uom::si::f64::{Angle, Length, Velocity};
use strapdown::uom::si::{angle, length, velocity};
use strapdown::{ImuId, ImuTrouble, MeasurementKind, MeasurementReport, Micros, NavError};

use super::mission_total::{Medium, MissionSummary};
use super::navigation::Navigation;
use super::recorder::Moment;
use super::world::Outage;
use crate::extension::ExtensionSummary;
use crate::score::{Offsets, Score, ScoreTotal, normalize};
use crate::size::{Size, SizeTotal};
use strapdown_cli::OutcomeCounts;
use strapdown_cli::table::table;

/// How a flight went, up to the end of its last leg or its mission or to the moment when it ended badly.
///
/// Its `Display` is what `brant fly` prints, and `brant sail` for a trip on the water.
#[derive(Clone, Debug, PartialEq)]
pub struct FlightSummary {
    /// How long the flight took.
    pub duration: Micros,
    /// How close the vehicle was to each leg, in the order of the legs. A mission has none.
    pub legs: Vec<LegSummary>,
    /// How the mission went, if that is what was flown.
    pub mission: Option<MissionSummary>,
    /// How far the estimated position was from the true one.
    pub position_error: NavigationError<Length>,
    /// How far the estimated velocity was from the true one.
    pub velocity_error: NavigationError<Velocity>,
    /// How far the estimated attitude was turned from the true one.
    pub attitude_error: NavigationError<Angle>,
    /// How far the vehicle was wrong about its place while it had no GNSS, if there was such a time.
    pub outage: Option<OutageSummary>,
    /// The IMU that was noisier than stated, if one was. The estimator was told so before the take-off.
    pub noisy_imu: Option<NoisyImu>,
    /// When the solution went over from one IMU to another, if the vehicle has several.
    pub imu_switches: Vec<ImuSwitch>,
    /// When a GNSS receiver was left out because it contradicted the others or failed, if the estimator has a filter for each.
    pub receivers_left_out: Vec<ReceiverLeftOut>,
    /// What became of the measurements, for each kind that there was.
    pub measurements: Vec<MeasurementSummary>,
    /// The parts of the autopilot that failed, if any.
    pub failures: Vec<PartFailure>,
    /// How the estimator did over time. That is for a study of many flights, and isn't printed.
    pub score: Score,
    /// What the [extension](crate::extension) that took part says of the flight, with its name.
    pub extension: Option<(&'static str, ExtensionSummary)>,
}

/// How close the vehicle was to a leg. This is the true distance, not the one that the estimator believed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LegSummary {
    /// When the leg ended.
    pub end: Micros,
    /// The distance from the leg over the ground.
    pub distance: Size<Length>,
    /// The distance from the height of the leg.
    pub height: Size<Length>,
}

/// How far an estimate was from the truth.
///
/// Without GNSS, a boat navigates on a plane. Its height and how it rolls and pitches aren't estimated then, and don't count.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NavigationError<Q> {
    /// The length of the error in all three directions together.
    pub size: Size<Q>,
    /// The RMS of the error in each direction, in standard deviations that the estimator stated. It is about 1 if the
    /// estimator knows how wrong it is, and larger if it is too sure of itself.
    pub standard_deviations: f64,
}

/// How far an estimator was wrong while it had no GNSS.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OutageSummary {
    /// When it began.
    pub begin: Micros,
    /// When it was over.
    pub end: Micros,
    /// The largest error of the position, in all three directions together.
    pub position_error: Length,
    /// The largest error of the position to the north, to the east or down, in standard deviations that the estimator
    /// stated for that direction.
    pub standard_deviations: f64,
}

/// The solution went over from one IMU to another.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ImuSwitch {
    /// When.
    pub time: Micros,
    /// Which IMU it went by until then.
    pub from: ImuId,
    /// Which one it goes by from then on.
    pub to: ImuId,
    /// What was wrong with the old one. `None` if its estimator only fitted the measurements worse than another.
    pub trouble: Option<ImuTrouble>,
}

/// A GNSS receiver was left out of the solution, because it contradicted the others or its filter failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ReceiverLeftOut {
    /// Which one it was, counted from 0.
    pub receiver: u8,
    /// From when on.
    pub since: Micros,
    /// When it agreed with the others again. `None` if it didn't until the end.
    pub until: Option<Micros>,
}

/// What became of the measurements of one kind.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MeasurementSummary {
    /// The kind.
    pub kind: MeasurementKind,
    /// How many had each outcome.
    pub counts: OutcomeCounts,
}

/// A part of the autopilot that failed during the flight. The flight went on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PartFailure {
    /// The part.
    pub part: &'static str,
    /// When it failed first.
    pub first: Micros,
    /// How often it failed after it had worked.
    pub times: usize,
    /// Why it failed last.
    pub fault: ControlFault,
}

/// Adds up the distances of one leg.
#[derive(Clone, Copy, Debug, Default)]
struct LegTotal {
    end: Micros,
    distance: SizeTotal,
    height: SizeTotal,
}

/// Adds up the errors of one estimate.
#[derive(Clone, Copy, Debug, Default)]
struct ErrorTotal {
    size: SizeTotal,
    /// The errors in standard deviations.
    normalized: SizeTotal,
}

impl ErrorTotal {
    /// Adds an `error` that the estimator took to have this `covariance`, both in SI units.
    fn add(&mut self, error: &Vector3<f64>, covariance: &Matrix3<f64>) {
        let (error, normalized) = normalize(error, covariance);
        self.size.add(error.norm());
        self.normalized.add(normalized);
    }

    fn summary<Q>(&self, unit: impl Fn(f64) -> Q) -> NavigationError<Q> {
        NavigationError {
            size: self.size.size(unit),
            standard_deviations: self.normalized.rms(),
        }
    }
}

/// Finds the largest errors in a time without GNSS.
#[derive(Clone, Copy, Debug)]
struct OutageTotal {
    outage: Outage,
    /// `None` as long as the flight hasn't come to it.
    largest: Option<(f64, f64)>,
}

impl OutageTotal {
    /// Adds an `error` in metres to the north, to the east and down that the estimator took to have this `covariance`.
    fn add(&mut self, time: Micros, error: &Vector3<f64>, covariance: &Matrix3<f64>) {
        if self.outage.contains(time) {
            let deviations = covariance.diagonal().map(f64::sqrt);
            let (error, sigmas) = (error.norm(), error.component_div(&deviations).amax());
            let (largest_error, most_sigmas) = self.largest.unwrap_or_default();
            self.largest = Some((largest_error.max(error), most_sigmas.max(sigmas)));
        }
    }

    fn summary(&self) -> Option<OutageSummary> {
        let (error, standard_deviations) = self.largest?;
        Some(OutageSummary {
            begin: self.outage.begin,
            end: self.outage.end,
            position_error: Length::new::<length::meter>(error),
            standard_deviations,
        })
    }
}

/// Adds up everything that a [`FlightSummary`] says, step by step.
#[derive(Clone, Debug, Default)]
pub(super) struct FlightTotal {
    frame: NavigationFrame,
    begin: Micros,
    end: Micros,
    outage: Option<OutageTotal>,
    legs: Vec<LegTotal>,
    position: ErrorTotal,
    velocity: ErrorTotal,
    attitude: ErrorTotal,
    score: ScoreTotal,
    noisy_imu: Option<NoisyImu>,
    /// The IMU that the solution went by in the last step.
    imu: Option<ImuId>,
    imu_switches: Vec<ImuSwitch>,
    receivers_left_out: Vec<ReceiverLeftOut>,
    measurements: Vec<MeasurementSummary>,
    failures: Vec<PartFailure>,
    /// Since when each part has failed that failed in the last step.
    failing: [Option<Micros>; 7],
}

impl FlightTotal {
    /// Of a flight in this `frame`. The `outage` is that of GNSS.
    pub(super) fn new(frame: NavigationFrame, outage: Option<Outage>) -> Self {
        Self {
            frame,
            outage: outage.map(|outage| OutageTotal { outage, largest: None }),
            ..Self::default()
        }
    }

    /// The flight begins only now, and not at zero.
    pub(super) const fn begin(&mut self, time: Micros) {
        self.begin = time;
        self.end = time;
    }

    /// Adds how far the vehicle is from its leg at `moment`.
    pub(super) fn add_leg_distance(&mut self, moment: &Moment, from_leg: &LegDistance) {
        self.legs.resize(moment.leg, LegTotal::default());
        if let Some(leg) = self.legs.last_mut() {
            leg.end = moment.truth.time;
            leg.distance.add(from_leg.cross_track.get::<length::meter>());
            leg.height.add(from_leg.above.get::<length::meter>());
        }
    }

    /// Adds what is true at `moment`, and what the estimator took to be true.
    pub(super) fn add_moment(&mut self, moment: &Moment) -> Result<(), NavError> {
        self.end = moment.truth.time;
        let (truth, solution) = (&moment.truth.state, &moment.solution);
        let to_ned = self.frame.ned_to_ecef(&truth.position)?.inverse();
        let offsets = Offsets::new(&to_ned, truth, solution);
        self.position.add(&offsets.position, solution.position_covariance.si());
        if let Some(outage) = &mut self.outage {
            outage.add(self.end, &offsets.position, solution.position_covariance.si());
        }
        self.velocity.add(&offsets.velocity, solution.velocity_covariance.si());
        self.attitude.add(&offsets.attitude, solution.attitude_covariance.si());
        self.score.add(self.end, &offsets, solution);
        for (receiver, since) in (0..).zip(moment.sources.receivers_left_out_us) {
            self.add_receiver(receiver, since.map(Micros));
        }
        Ok(())
    }

    /// Notes `since` when the receiver has been left out, or that it is in use.
    fn add_receiver(&mut self, receiver: u8, since: Option<Micros>) {
        let mut newest_first = self.receivers_left_out.iter_mut().rev();
        let last = newest_first.find(|last| last.receiver == receiver && last.until.is_none());
        match (last, since) {
            (Some(last), None) => last.until = Some(self.end),
            (None, Some(since)) => self.receivers_left_out.push(ReceiverLeftOut {
                receiver,
                since,
                until: None,
            }),
            _ => {}
        }
    }

    /// Counts the measurement that `report` is about.
    pub(super) fn add_report(&mut self, report: &MeasurementReport) {
        self.score.add_report(report);
        let mut summaries = self.measurements.iter_mut();
        if let Some(of_this_kind) = summaries.find(|summary| summary.kind == report.kind) {
            of_this_kind.counts.add(report.outcome);
        } else {
            let mut counts = OutcomeCounts::default();
            counts.add(report.outcome);
            self.measurements.push(MeasurementSummary {
                kind: report.kind,
                counts,
            });
        }
    }

    /// Notes which parts have failed, by the `status` after a step.
    pub(super) fn add_status(&mut self, status: &Status) {
        let parts = [
            ("estimator", status.event),
            ("state", status.state),
            ("path law", status.path),
            ("command", status.command),
            ("attitude controller", status.attitude),
            ("allocation", status.allocation),
            ("airspeed", status.airspeed),
        ];
        for ((part, failure), failing) in parts.into_iter().zip(&mut self.failing) {
            let since = failure.map(|failure| failure.since);
            let is_new = *failing != since;
            *failing = since;
            if let Some(Failure { since, fault }) = failure {
                note_failure(&mut self.failures, part, since, is_new, fault);
            }
        }
    }

    /// Notes that an IMU is noisier than stated. The last word before the take-off counts.
    pub(super) const fn note_noise(&mut self, noisy: NoisyImu) {
        self.noisy_imu = Some(noisy);
    }

    /// Notes which IMU the `estimator` goes by after the step at `time`.
    pub(super) fn add_imus(&mut self, time: Micros, estimator: &Navigation) {
        let to = estimator.selected();
        if let Some(from) = self.imu.replace(to).filter(|from| *from != to) {
            let trouble = estimator.trouble(from);
            self.imu_switches.push(ImuSwitch {
                time,
                from,
                to,
                trouble,
            });
        }
    }

    /// How the flight went, with what is only known of a mission.
    pub(super) fn summary(&self, mission: Option<MissionSummary>) -> FlightSummary {
        let meters = |number| Length::new::<length::meter>(number);
        let legs = self.legs.iter().map(|leg| LegSummary {
            end: leg.end,
            distance: leg.distance.size(meters),
            height: leg.height.size(meters),
        });
        FlightSummary {
            duration: self.end.since(self.begin).unwrap_or_default(),
            legs: legs.collect(),
            mission,
            position_error: self.position.summary(meters),
            velocity_error: self.velocity.summary(Velocity::new::<velocity::meter_per_second>),
            attitude_error: self.attitude.summary(Angle::new::<angle::radian>),
            outage: self.outage.and_then(|outage| outage.summary()),
            noisy_imu: self.noisy_imu,
            imu_switches: self.imu_switches.clone(),
            receivers_left_out: self.receivers_left_out.clone(),
            measurements: self.measurements.clone(),
            failures: self.failures.clone(),
            score: self.score.score(),
            extension: None,
        }
    }
}

/// Adds a failure of `part` to `failures`: a new one, or one that goes on with this `fault`.
fn note_failure(failures: &mut Vec<PartFailure>, part: &'static str, since: Micros, is_new: bool, fault: ControlFault) {
    if let Some(failure) = failures.iter_mut().find(|failure| failure.part == part) {
        failure.fault = fault;
        failure.times = failure.times.saturating_add(usize::from(is_new));
    } else {
        failures.push(PartFailure {
            part,
            first: since,
            times: 1,
            fault,
        });
    }
}

impl fmt::Display for FlightSummary {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let is_a_trip = self
            .mission
            .as_ref()
            .is_some_and(|mission| mission.medium == Medium::Water);
        let what = if is_a_trip { "trip" } else { "flight" };
        if self.duration == Micros(0) {
            writeln!(f, "The {what} ended before its first step was over.")?;
        } else {
            writeln!(f, "The {what} took {:.1} s.\n", self.duration.as_seconds())?;
            match &self.mission {
                Some(mission) => writeln!(f, "{mission}\n")?,
                None => writeln!(f, "{}", self.legs_table())?,
            }
            writeln!(f, "{}", self.errors_table())?;
            write!(f, "{}", self.measurements_table())?;
        }
        if let Some(outage) = &self.outage {
            write!(f, "\n{outage}")?;
        }
        if let Some(noisy) = &self.noisy_imu {
            write!(
                f,
                "\nWarning: {noisy}. The estimator was told the noise that was measured before the take-off."
            )?;
        }
        for switch in &self.imu_switches {
            write!(f, "\n{switch}")?;
        }
        for left_out in &self.receivers_left_out {
            write!(f, "\n{left_out}")?;
        }
        for MeasurementSummary { kind, counts } in &self.measurements {
            // The airspeed is for the autopilot, unless `[estimator]` says that the estimator has a use for it, too.
            let is_for_others = *kind == MeasurementKind::Airspeed && counts.unused == counts.total();
            let (kind, unused, all) = (kind_name(*kind), counts.unused, counts.total());
            if unused > 0 && !is_for_others {
                write!(f, "\nThe estimator left {unused} of {all} {kind} measurements unused.")?;
            }
        }
        for failure in &self.failures {
            write!(f, "\n{failure}")?;
        }
        if self.failures.is_empty() {
            write!(f, "\nNo part of the autopilot failed.")?;
        }
        if let Some((_, said)) = &self.extension {
            write!(f, "\n\n{said}")?;
        }
        Ok(())
    }
}

impl fmt::Display for OutageSummary {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "Without GNSS from {:.1} s to {:.1} s, the position was up to {:.1} m off, or {:.1} standard deviations.",
            self.begin.as_seconds(),
            self.end.as_seconds(),
            self.position_error.get::<length::meter>(),
            self.standard_deviations
        )
    }
}

impl ImuSwitch {
    /// What was wrong with the IMU before, in a few words.
    pub(crate) const fn why(&self) -> &'static str {
        match self.trouble {
            Some(ImuTrouble::Silent) => "was silent",
            Some(ImuTrouble::Disagrees) => "disagreed with the others",
            _ => "didn't fit the measurements",
        }
    }
}

impl fmt::Display for ImuSwitch {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Self {
            time,
            from: ImuId(from),
            to: ImuId(to),
            ..
        } = self;
        let (time, why) = (time.as_seconds(), self.why());
        write!(f, "At {time:.2} s, IMU {to} took over from IMU {from}, which {why}.")
    }
}

impl fmt::Display for ReceiverLeftOut {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (receiver, since) = (self.receiver, self.since.as_seconds());
        write!(
            f,
            "GNSS receiver {receiver} contradicted the others or failed, and was left out from {since:.1} s "
        )?;
        match self.until {
            Some(until) => write!(f, "to {:.1} s.", until.as_seconds()),
            None => write!(f, "to the end."),
        }
    }
}

impl fmt::Display for PartFailure {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Self {
            part,
            first,
            times,
            fault,
        } = self;
        let first = first.as_seconds();
        if *times == 1 {
            write!(f, "The {part} failed at {first:.3} s: {fault}")
        } else {
            write!(
                f,
                "The {part} failed {times} times, first at {first:.3} s and last with: {fault}"
            )
        }
    }
}

impl FlightSummary {
    fn legs_table(&self) -> String {
        let meters = |distance: Length| format!("{:.2}", distance.get::<length::meter>());
        let rows: Vec<_> = self
            .legs
            .iter()
            .zip(1_usize..)
            .map(|(leg, number)| {
                [
                    number.to_string(),
                    format!("{:.1}", leg.end.as_seconds()),
                    meters(leg.distance.rms),
                    meters(leg.distance.largest),
                    meters(leg.height.rms),
                    meters(leg.height.largest),
                ]
            })
            .collect();
        let headings = [
            "leg",
            "until (s)",
            "off the leg, RMS (m)",
            "largest (m)",
            "off its height, RMS (m)",
            "largest (m)",
        ];
        table(headings, &rows)
    }

    fn errors_table(&self) -> String {
        fn row<Q: Copy>(name: &str, error: &NavigationError<Q>, number: impl Fn(Q) -> f64) -> [String; 4] {
            [
                name.to_owned(),
                format!("{:.3}", number(error.size.rms)),
                format!("{:.3}", number(error.size.largest)),
                format!("{:.2}", error.standard_deviations),
            ]
        }
        let rows = [
            row("position (m)", &self.position_error, |error| {
                error.get::<length::meter>()
            }),
            row("velocity (m/s)", &self.velocity_error, |error| {
                error.get::<velocity::meter_per_second>()
            }),
            row("attitude (degrees)", &self.attitude_error, |error| {
                error.get::<angle::degree>()
            }),
        ];
        let headings = ["navigation error", "RMS", "largest", "RMS in standard deviations"];
        table(headings, &rows)
    }

    fn measurements_table(&self) -> String {
        let rows: Vec<_> = self
            .measurements
            .iter()
            .map(|MeasurementSummary { kind, counts }| {
                [
                    kind_name(*kind).to_owned(),
                    counts.accepted.to_string(),
                    counts.forced.to_string(),
                    counts.rejected.to_string(),
                    counts.unused.to_string(),
                ]
            })
            .collect();
        table(["measurements", "accepted", "forced", "rejected", "unused"], &rows)
    }
}

pub(crate) const fn kind_name(kind: MeasurementKind) -> &'static str {
    match kind {
        MeasurementKind::GnssPosition => "GNSS position",
        MeasurementKind::GnssVelocity => "GNSS velocity",
        MeasurementKind::BaroHeight => "barometer",
        MeasurementKind::MagHeading => "magnetometer",
        MeasurementKind::Airspeed => "airspeed",
        MeasurementKind::Sideslip => "sideslip",
        MeasurementKind::Gravity => "gravity",
        MeasurementKind::Range => "range finder",
        MeasurementKind::Position(_) => "position",
        MeasurementKind::Heading(_) => "heading",
        MeasurementKind::Velocity(_) => "velocity",
        MeasurementKind::Odometry(_) => "odometry",
        _ => "other",
    }
}

#[cfg(test)]
mod tests {
    use strapdown::nalgebra::UnitQuaternion;
    use strapdown::{Covariance, Outcome, Rot, Vec3};

    use super::super::made_up::{moment, plane};
    use super::*;

    /// How many metres the vehicle is to the right of its leg and above it.
    fn from_leg(right: f64, above: f64) -> LegDistance {
        LegDistance {
            cross_track: Length::new::<length::meter>(right),
            above: Length::new::<length::meter>(above),
        }
    }

    /// Adds `count` measurements of `kind` with this `outcome`.
    fn add_reports(total: &mut FlightTotal, kind: MeasurementKind, outcome: Outcome, count: usize) {
        for _ in 0..count {
            total.add_report(&MeasurementReport {
                measured_at: Micros(0),
                kind,
                nis: None,
                degrees_of_freedom: 3,
                outcome,
            });
        }
    }

    /// A flight of three moments, two on the first leg and one on the second.
    #[test]
    fn the_summary_of_a_flight_that_can_be_worked_out_by_hand() {
        // To the north, to the east and down: in metres, m/s and degrees.
        let position_errors = [[2.0, 0.0, 0.0], [0.0, -4.0, 0.0], [0.0, 0.0, 4.0]];
        let velocity_errors = [[0.3, 0.0, 0.0], [0.0, 0.3, 0.0], [0.0, 0.0, -0.6]];
        let attitude_errors = [[1.0, 0.0, 0.0], [0.0, -2.0, 0.0], [0.0, 0.0, 2.0]];
        // To the right of the leg and above it, and which leg it is.
        let distances = [(3.0, 6.0, 1), (-4.0, -8.0, 1), (1.0, -2.0, 2)];

        let mut total = FlightTotal::default();
        let axes = plane().axes();
        for (index, (right, above, leg)) in distances.into_iter().enumerate() {
            let mut moment = moment(index as u64 + 1);
            moment.leg = leg;
            let solution = &mut moment.solution;
            let [north, east, down] = position_errors[index];
            solution.position = solution.position + axes * Vec3::north_east_down::<length::meter>(north, east, down);
            let [north, east, down] = velocity_errors[index];
            let error = Vec3::north_east_down::<velocity::meter_per_second>(north, east, down);
            solution.velocity = solution.velocity + axes * error;
            let turn = Vector3::from(attitude_errors[index]).map(f64::to_radians);
            let turn = UnitQuaternion::from_scaled_axis(axes.raw() * turn);
            solution.attitude = Rot::from_raw(turn * solution.attitude.raw());
            // The position is off by 2, 1 and 1 standard deviations, the velocity by 1.5, 1.5 and 3, and the attitude
            // by a half, 1 and 1.
            solution.position_covariance = Covariance::from_standard_deviations::<length::meter>([1.0, 4.0, 4.0]);
            solution.velocity_covariance = Covariance::from_standard_deviations::<velocity::meter_per_second>([0.2; 3]);
            solution.attitude_covariance = Covariance::from_standard_deviations::<angle::degree>([2.0; 3]);
            total.add_leg_distance(&moment, &from_leg(right, above));
            total.add_moment(&moment).unwrap();
        }
        add_reports(&mut total, MeasurementKind::GnssPosition, Outcome::Accepted, 12);
        add_reports(&mut total, MeasurementKind::GnssPosition, Outcome::Forced, 3);
        add_reports(&mut total, MeasurementKind::GnssPosition, Outcome::Rejected, 4);
        add_reports(&mut total, MeasurementKind::GnssPosition, Outcome::Unused, 1);
        add_reports(&mut total, MeasurementKind::BaroHeight, Outcome::Unused, 7);
        add_reports(&mut total, MeasurementKind::MagHeading, Outcome::Accepted, 5);
        // That no airspeed is used is in the table, and is no news.
        add_reports(&mut total, MeasurementKind::Airspeed, Outcome::Unused, 9);

        // The first leg has the roots of (9 + 16) / 2 and of (36 + 64) / 2. The errors have those of (4 + 16 + 16) / 3,
        // of (0.09 + 0.09 + 0.36) / 3 and of (1 + 4 + 4) / 3. In standard deviations and per direction, of which there
        // are three, they have those of (4 + 1 + 1) / 9, of (2.25 + 2.25 + 9) / 9 and of (0.25 + 1 + 1) / 9.
        let expected = "\
The flight took 3.0 s.

leg  until (s)  off the leg, RMS (m)  largest (m)  off its height, RMS (m)  largest (m)
1          2.0                  3.54         4.00                     7.07         8.00
2          3.0                  1.00         1.00                     2.00         2.00

navigation error      RMS  largest  RMS in standard deviations
position (m)        3.464    4.000                        0.82
velocity (m/s)      0.424    0.600                        1.22
attitude (degrees)  1.732    2.000                        0.50

measurements   accepted  forced  rejected  unused
GNSS position        12       3         4       1
barometer             0       0         0       7
magnetometer          5       0         0       0
airspeed              0       0         0       9

The estimator left 1 of 20 GNSS position measurements unused.
The estimator left 7 of 7 barometer measurements unused.
No part of the autopilot failed.";
        assert_eq!(total.summary(None).to_string(), expected);
    }

    /// The aircraft is wrong by 1 m more with each second, and more so down than to the side. Its deviations are 1 m.
    #[test]
    fn only_the_errors_in_an_outage_count_for_it() {
        let outage = Outage {
            begin: Micros(2_000_000),
            end: Micros(4_000_000),
        };
        let mut total = FlightTotal::new(NavigationFrame::Geodetic, Some(outage));
        for seconds in 0..=5_u32 {
            if seconds == 2 {
                assert_eq!(total.summary(None).outage, None);
            }
            let mut moment = moment(seconds.into());
            let (east, down) = (0.6 * f64::from(seconds), -0.8 * f64::from(seconds));
            let error = plane().axes() * Vec3::north_east_down::<length::meter>(0.0, east, down);
            moment.solution.position = moment.solution.position + error;
            total.add_moment(&moment).unwrap();
        }
        let summary = total.summary(None).outage.unwrap();
        assert_eq!((summary.begin, summary.end), (outage.begin, outage.end));
        assert!((summary.position_error.get::<length::meter>() - 3.0).abs() < 1e-6);
        assert!((summary.standard_deviations - 2.4).abs() < 1e-6);
        assert_eq!(
            summary.to_string(),
            "Without GNSS from 2.0 s to 4.0 s, the position was up to 3.0 m off, or 2.4 standard deviations."
        );
    }

    #[test]
    fn a_flight_without_a_moment_has_no_numbers() {
        let summary = FlightTotal::default().summary(None).to_string();
        assert_eq!(
            summary,
            "The flight ended before its first step was over.\n\nNo part of the autopilot failed."
        );
    }

    /// The status of a step in which the path law has failed since `since`, in seconds, or hasn't failed.
    fn status(since: Option<u64>, reason: &'static str) -> Status {
        Status {
            path: since.map(|seconds| Failure {
                since: Micros(seconds.saturating_mul(1_000_000)),
                fault: ControlFault::Path(reason),
            }),
            ..Status::default()
        }
    }

    /// A failure that lasts for several steps counts once.
    #[test]
    fn a_failed_part_is_named_with_its_first_time_and_how_often_it_failed() {
        let mut total = FlightTotal::default();
        total.add_status(&status(None, ""));
        assert!(
            total
                .summary(None)
                .to_string()
                .ends_with("No part of the autopilot failed.")
        );

        for _ in 0..3 {
            total.add_status(&status(Some(2), "too far"));
        }
        let summary = total.summary(None).to_string();
        assert!(
            summary.ends_with("The path law failed at 2.000 s: path: too far"),
            "{summary}"
        );

        total.add_status(&status(None, ""));
        total.add_status(&status(Some(5), "too close"));
        let summary = total.summary(None);
        let [failure] = &summary.failures[..] else {
            panic!("{summary}");
        };
        assert_eq!(
            (failure.part, failure.first, failure.times),
            ("path law", Micros(2_000_000), 2)
        );
        let summary = summary.to_string();
        assert!(
            summary.ends_with("The path law failed 2 times, first at 2.000 s and last with: path: too close"),
            "{summary}"
        );
    }
}
