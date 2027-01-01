use std::io::{BufReader, Cursor, Read};
use std::net::UdpSocket;
use std::sync::mpsc::{Receiver, channel};
use std::thread;
use std::time::{Duration, Instant};

use brant::mavlink::mavlink::dialects::common::{MavFrame, MavMessage, ODOMETRY_DATA, TIMESYNC_DATA};
use brant::mavlink::mavlink::{MAVLinkV2MessageRaw, MavHeader, MavlinkVersion, Message as _};

use super::line::{Line, Pose, Problem, read};
use super::*;

/// What the vehicle's clock says when it begins to listen.
const VEHICLE_TIME: Duration = Duration::from_secs(30);

/// A vehicle that only tells its clock, and gives what it hears along with its time.
fn vehicle() -> (SocketAddr, Receiver<(u64, ODOMETRY_DATA)>) {
    let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
    socket.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
    let address = socket.local_addr().unwrap();
    let (to, from) = channel();
    let begun = Instant::now();
    thread::spawn(move || {
        let mut frame = MAVLinkV2MessageRaw::new();
        while let Ok((_, sender)) = socket.recv_from(frame.as_mut_slice()) {
            let now = VEHICLE_TIME.saturating_add(begun.elapsed());
            match MavMessage::parse(MavlinkVersion::V2, frame.message_id(), frame.payload()).unwrap() {
                MavMessage::TIMESYNC(question) => {
                    let mut answer = MAVLinkV2MessageRaw::new();
                    let message = TIMESYNC_DATA {
                        tc1: i64::try_from(now.as_nanos()).unwrap(),
                        ts1: question.ts1,
                        ..TIMESYNC_DATA::default()
                    };
                    answer.serialize_message(MavHeader::default(), &MavMessage::TIMESYNC(message));
                    socket.send_to(answer.raw_bytes(), sender).unwrap();
                }
                MavMessage::ODOMETRY(odometry) => {
                    let now = u64::try_from(now.as_micros()).unwrap();
                    if to.send((now, odometry)).is_err() {
                        break;
                    }
                }
                other => panic!("{other:?}"),
            }
        }
    });
    (address, from)
}

const fn config(vehicle: SocketAddr, timing: PoseTiming) -> PosesConfig {
    PosesConfig {
        vehicle,
        axes: PoseAxes::ZUp,
        source: 197,
        system_id: 1,
        timing,
    }
}

fn poses(times: &[f64]) -> String {
    let lines: Vec<_> = times
        .iter()
        .map(|time| format!("{time} 1.5 -2 0.25 0 0 0.6 0.8\n"))
        .collect();
    lines.concat()
}

#[test]
fn a_line_is_a_pose_a_reset_or_nothing() {
    let pose = Line::Pose(Pose {
        time_s: 1_520_530_308.25,
        position_m: [1.0, -2.0, 0.5],
        turn: [0.0, 0.0, 0.6, 0.8],
    });
    for line in [
        "1.52053030825e+09 1 -2 0.5 0 0 0.6 0.8",
        " 1520530308.25,1,-2,0.5, 0,0,0.6,0.8\r",
    ] {
        assert_eq!(read(line), Ok(Some(pose)), "{line}");
    }
    for nothing in ["", "  ", "# timestamp tx ty tz qx qy qz qw"] {
        assert_eq!(read(nothing), Ok(None));
    }
    assert_eq!(read("reset\n"), Ok(Some(Line::Reset)));
    assert_eq!(read("1 2 3"), Err(Problem::Count(3)));
    assert_eq!(read("1 2 3 4 0 0 0 one"), Err(Problem::Number));
    assert_eq!(read("1 2 NaN 4 0 0 0 1"), Err(Problem::Number));
    assert_eq!(read("1 2 3 4 0 0 0 0"), Err(Problem::Turn));
}

#[test]
fn a_recording_is_sent_as_fast_as_it_was_made() {
    let (address, heard) = vehicle();
    let text = poses(&[100.0, 100.1, 100.2, 100.3]);
    let mut told = Vec::new();
    let summary = send(
        &config(address, PoseTiming::Recording),
        Cursor::new(text + "nonsense\nmore\n"),
        |line| told.push(line.to_owned()),
    )
    .unwrap();
    let expected = PosesSummary {
        sent: 4,
        unreadable: 2,
        ..PosesSummary::default()
    };
    assert_eq!(summary, expected);
    assert!(matches!(&told[..], [line] if line.contains("line 5")), "{told:?}");
    let heard: Vec<_> = heard.iter().take(4).collect();
    let (_, first) = &heard[0];
    for (number, (now, odometry)) in (0_u64..).zip(&heard) {
        // The same steps as in the recording, on the vehicle's clock.
        let step = odometry.time_usec - first.time_usec;
        assert!(step.abs_diff(number * 100_000) <= 2, "{step}");
        assert!(
            now.abs_diff(odometry.time_usec) < 60_000,
            "{now} {}",
            odometry.time_usec
        );
        assert_eq!((odometry.x, odometry.y, odometry.z), (1.5, -2.0, 0.25));
        assert_eq!(odometry.q, [0.8, 0.0, 0.0, 0.6]);
        assert_eq!(odometry.frame_id, MavFrame::MAV_FRAME_LOCAL_FLU);
        assert!(odometry.vx.is_nan() && odometry.pose_covariance[0].is_nan());
    }
}

/// Lines that come at these times, in milliseconds.
struct Late {
    begun: Instant,
    lines: std::vec::IntoIter<(u64, f64)>,
}

impl Read for Late {
    fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        let Some((arrival, time)) = self.lines.next() else {
            return Ok(0);
        };
        thread::sleep(Duration::from_millis(arrival).saturating_sub(self.begun.elapsed()));
        let line = poses(&[time]);
        buffer[..line.len()].copy_from_slice(line.as_bytes());
        Ok(line.len())
    }
}

/// A pose that took longer to work out was still measured when its time says.
#[test]
fn a_live_pose_that_is_late_has_the_time_of_its_measurement() {
    let (address, heard) = vehicle();
    let lines = vec![(300, 0.0), (400, 0.1), (580, 0.2), (600, 0.3)];
    let late = Late {
        begun: Instant::now(),
        lines: lines.into_iter(),
    };
    let timing = PoseTiming::Live { delay_s: 0.05 };
    let summary = send(&config(address, timing), BufReader::new(late), |_| {}).unwrap();
    assert_eq!(summary.sent, 4);
    let heard: Vec<_> = heard.iter().take(4).collect();
    let ages: Vec<_> = heard
        .iter()
        .map(|(now, odometry)| now.saturating_sub(odometry.time_usec))
        .collect();
    assert!(ages[1].abs_diff(50_000) < 20_000, "{ages:?}");
    assert!(ages[2].abs_diff(130_000) < 20_000, "{ages:?}");
}

#[test]
fn a_program_that_begins_anew_changes_the_counter() {
    let (address, heard) = vehicle();
    let text = format!("{}reset\n{}", poses(&[5.0, 5.01, 5.005]), poses(&[5.02, 1.0]));
    let summary = send(&config(address, PoseTiming::Recording), Cursor::new(text), |_| {}).unwrap();
    let expected = PosesSummary {
        sent: 4,
        left_out: 1,
        resets: 2,
        ..PosesSummary::default()
    };
    assert_eq!(summary, expected);
    let counters: Vec<_> = heard
        .iter()
        .take(4)
        .map(|(_, odometry)| odometry.reset_counter)
        .collect();
    assert_eq!(counters, [0, 0, 1, 2]);
}

#[test]
fn without_a_vehicle_it_says_where_nobody_was() {
    let nobody = UdpSocket::bind("127.0.0.1:0").unwrap().local_addr().unwrap();
    // A recording waits for it once, and not for each pose.
    for timing in [PoseTiming::Live { delay_s: 0.0 }, PoseTiming::Recording] {
        let lines = Cursor::new(poses(&[1.0, 2.0, 3.0]));
        let error = send(&config(nobody, timing), lines, |_| {}).unwrap_err();
        assert!(error.to_string().contains(&nobody.to_string()), "{error}");
    }
    let never = PoseTiming::Live { delay_s: -1.0 };
    let error = send(&config(nobody, never), Cursor::new(""), |_| {}).unwrap_err();
    assert!(matches!(error, PosesError::Delay));
}
