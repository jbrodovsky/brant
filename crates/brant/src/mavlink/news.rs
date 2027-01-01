//! What a person at a ground station should read, when something changes.

use brant_msgs::message::{
    Aid, CommanderStatus, Disarmed, GnssUse, Obstacle, OutsideAid, OutsideStatus, OutsideTrouble, PositionSource,
    Status,
};
use mavlink::dialects::common::MavSeverity;
use strapdown::Micros;

use crate::mavlink::voice::{Lately, Output, Voice};

/// Texts about a source are repeated less often, and this is where their numbers begin. Those of MAVLink's messages end
/// before.
const SOURCES: u32 = 1 << 24;
/// The number of the warning about a noisy IMU.
const NOISY_IMU: u32 = u32::MAX;

/// Says what is new in `status`.
pub(super) fn tell_status(voice: &mut Voice, before: Option<&Status>, status: &Status, out: &mut impl FnMut(Output)) {
    let before = before.map(|before| &before.commander);
    match (before, &status.commander) {
        (Some(CommanderStatus::Armed(_)), CommanderStatus::Disarmed(disarmed)) => tell_end(voice, disarmed, out),
        (Some(CommanderStatus::Disarmed(before)), CommanderStatus::Disarmed(disarmed)) => {
            tell_readiness(voice, before, disarmed, out);
        }
        (before, CommanderStatus::Armed(armed)) => {
            let before = match before {
                Some(CommanderStatus::Armed(before)) => Some(before),
                _ => None,
            };
            let old_failsafe = before.and_then(|before| before.failsafe);
            match armed.failsafe {
                // The number of the fence or the time of the failure is no news.
                Some(failsafe) if old_failsafe.is_none_or(|old| is_another(&old, &failsafe)) => {
                    voice.tell(
                        MavSeverity::MAV_SEVERITY_CRITICAL,
                        format_args!("Failsafe: {failsafe}"),
                        out,
                    );
                }
                None if old_failsafe.is_some() => {
                    voice.tell(
                        MavSeverity::MAV_SEVERITY_NOTICE,
                        format_args!("The failsafe is over"),
                        out,
                    );
                }
                _ => {}
            }
            let had_refused = before.is_some_and(|before| before.refused_leg.is_some());
            if let Some(refused) = armed.refused_leg.filter(|_| !had_refused) {
                let words = format_args!("It can't follow the next leg: {}", refused.fault);
                voice.tell(MavSeverity::MAV_SEVERITY_WARNING, words, out);
            }
        }
        (None, CommanderStatus::Disarmed(_)) => {}
    }
}

fn is_another<Kind>(old: &Kind, new: &Kind) -> bool {
    core::mem::discriminant(old) != core::mem::discriminant(new)
}

/// Says why the vehicle has been disarmed.
fn tell_end(voice: &mut Voice, disarmed: &Disarmed, out: &mut impl FnMut(Output)) {
    if let Some(failure) = disarmed.failed {
        let words = format_args!("Switched off, because a part failed: {}", failure.fault);
        voice.tell(MavSeverity::MAV_SEVERITY_CRITICAL, words, out);
    } else if let Some(doubts) = disarmed.gave_up {
        let words = format_args!("The take-off was given up: {doubts}");
        voice.tell(MavSeverity::MAV_SEVERITY_WARNING, words, out);
    }
}

/// Says when the vehicle gets ready, and when it finds something wrong with its mission.
fn tell_readiness(voice: &mut Voice, before: &Disarmed, disarmed: &Disarmed, out: &mut impl FnMut(Output)) {
    if disarmed.ready.is_ok() && before.ready.is_err() {
        voice.tell(MavSeverity::MAV_SEVERITY_INFO, format_args!("Ready to be armed"), out);
    }
    let problem = about_the_mission(disarmed);
    if let Some(problem) = problem.filter(|_| about_the_mission(before) != problem) {
        voice.tell(
            MavSeverity::MAV_SEVERITY_WARNING,
            format_args!("Not ready: {problem}"),
            out,
        );
    }
}

/// Warns of a noisy IMU before a flight, again and again, because a ground station can connect at any time.
pub(super) fn tell_noisy_imu(
    voice: &mut Voice,
    lately: &mut Lately,
    now: Micros,
    disarmed: &Disarmed,
    out: &mut impl FnMut(Output),
) {
    if let Some(noisy) = disarmed.noisy_imu.filter(|_| lately.is_news(NOISY_IMU, now)) {
        voice.tell(MavSeverity::MAV_SEVERITY_WARNING, format_args!("{noisy}"), out);
    }
}

/// What is wrong with the mission, or with where it would begin, if anything is.
fn about_the_mission(disarmed: &Disarmed) -> Option<&Obstacle> {
    let reasons = disarmed.ready.as_ref().err()?;
    reasons
        .reasons()
        .find(|reason| !matches!(reason, Obstacle::Alignment(_) | Obstacle::NoMission))
}

/// Says what is new about the sources of positions.
pub(super) fn tell_sources(
    voice: &mut Voice,
    lately: &mut Lately,
    now: Micros,
    before: Option<&OutsideStatus>,
    status: &OutsideStatus,
    out: &mut impl FnMut(Output),
) {
    if let Some(before) = before.filter(|before| before.position_source != status.position_source) {
        tell_leader(voice, before.position_source, status.position_source, out);
    }
    let was_doubted = before.is_some_and(|before| before.gnss == Some(GnssUse::Doubted));
    if status.gnss == Some(GnssUse::Doubted) && !was_doubted {
        let words = format_args!("GNSS contradicts a better source, and isn't used");
        voice.tell(MavSeverity::MAV_SEVERITY_WARNING, words, out);
    }
    tell_receivers(voice, before, status, out);
    for aid in status.aids.iter().flatten() {
        let old = before.and_then(|before| {
            let mut aids = before.aids.iter().flatten();
            aids.find(|old| old.source == aid.source && old.aid == aid.aid)
        });
        let is_changed = old.is_none_or(|old| (old.trouble, old.is_in_reserve) != (aid.trouble, aid.is_in_reserve));
        if is_changed && lately.is_news(number_of(aid), now) {
            tell_aid(voice, aid, out);
        }
    }
}

/// Says which GNSS receivers of the vehicle have been left out, and which are in use again.
fn tell_receivers(
    voice: &mut Voice,
    before: Option<&OutsideStatus>,
    status: &OutsideStatus,
    out: &mut impl FnMut(Output),
) {
    let before = before.map_or_else(Default::default, |before| before.receivers_left_out_us);
    for (number, (was, is)) in before.iter().zip(&status.receivers_left_out_us).enumerate() {
        match (was, is) {
            // If another time is there, it was in use in between, and the status that said so got lost.
            (_, Some(_)) if was != is => {
                let words = format_args!("GNSS receiver {number} contradicts the others or failed, and is left out");
                voice.tell(MavSeverity::MAV_SEVERITY_WARNING, words, out);
            }
            (Some(_), None) => {
                let words = format_args!("GNSS receiver {number} agrees with the others again, and is in use");
                voice.tell(MavSeverity::MAV_SEVERITY_NOTICE, words, out);
            }
            _ => {}
        }
    }
}

fn tell_leader(
    voice: &mut Voice,
    before: Option<PositionSource>,
    leader: Option<PositionSource>,
    out: &mut impl FnMut(Output),
) {
    let (notice, warning) = (MavSeverity::MAV_SEVERITY_NOTICE, MavSeverity::MAV_SEVERITY_WARNING);
    match leader {
        Some(PositionSource::Gnss) if before.is_none() => {
            voice.tell(notice, format_args!("The position comes from GNSS"), out);
        }
        Some(PositionSource::Gnss) => voice.tell(notice, format_args!("The position comes from GNSS again"), out),
        Some(PositionSource::Outside(source)) => {
            voice.tell(notice, format_args!("The position comes from source {source}"), out);
        }
        None => voice.tell(warning, format_args!("No source gives good positions"), out),
    }
}

/// A number for each thing that can be said about each source.
fn number_of(aid: &OutsideAid) -> u32 {
    let state = match aid.trouble {
        Some(trouble) => trouble as u8,
        None if aid.is_in_reserve => 100,
        None => 101,
    };
    let kind = u8::from(aid.aid == Aid::Velocity);
    u32::from_be_bytes([0, aid.source, kind, state]).saturating_add(SOURCES)
}

fn tell_aid(voice: &mut Voice, aid: &OutsideAid, out: &mut impl FnMut(Output)) {
    let source = aid.source;
    let what = match aid.aid {
        Aid::Position => "position",
        Aid::Velocity => "velocity",
    };
    let Some(trouble) = aid.trouble else {
        let use_of_it = if aid.is_in_reserve { "only compared" } else { "in use" };
        let words = format_args!("The {what} of source {source} is {use_of_it}");
        return voice.tell(MavSeverity::MAV_SEVERITY_INFO, words, out);
    };
    let why = match trouble {
        OutsideTrouble::Silent => "nothing comes any more",
        OutsideTrouble::FromTheFuture => "it is from the future, so the clocks don't fit",
        OutsideTrouble::TooOld => "it came too late",
        OutsideTrouble::OutOfOrder => "it is no newer than the one before",
        OutsideTrouble::Refused => "it can't be true",
        OutsideTrouble::Rejected => "it doesn't fit what the vehicle knows",
        OutsideTrouble::Unused => "the estimator doesn't take it",
        OutsideTrouble::ContradictsImu => "it doesn't move as the IMU says",
        OutsideTrouble::LeftOut => "the vehicle's settings leave this source out",
    };
    let words = format_args!("The {what} of source {source} isn't used: {why}");
    voice.tell(MavSeverity::MAV_SEVERITY_WARNING, words, out);
}
