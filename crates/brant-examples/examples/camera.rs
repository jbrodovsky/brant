//! Tries a USB camera: how steadily its pictures come, whether a slow program gets old ones, and which tags are in the last one, which
//! it saves as `camera.png`. Say which camera it is, and for how many milliseconds to expose each picture if you want that fixed:
//!
//! ```bash
//! cargo run --release -p brant-examples --example camera -- /dev/video0 2
//! ```

use std::io::{Write, stdout};

use brant_examples::ExampleResult;

#[cfg(not(target_os = "linux"))]
fn main() -> ExampleResult {
    writeln!(stdout(), "the driver for cameras is for Linux")?;
    Ok(())
}

#[cfg(target_os = "linux")]
fn main() -> ExampleResult {
    let mut arguments = std::env::args().skip(1);
    let Some(path) = arguments.next() else {
        writeln!(stdout(), "say which camera, such as /dev/video0")?;
        return Ok(());
    };
    let exposure = arguments.next().map(|time| time.parse()).transpose()?;
    linux::try_camera(&path, exposure)
}

#[cfg(target_os = "linux")]
mod linux {
    use std::io::{Write, stdout};
    use std::thread::sleep;
    use std::time::Duration;

    use brant::tags::{DetectorConfig, Picture, find_tags};
    use brant_drivers::camera::{Camera, Clock, Config, Shot};
    use brant_examples::ExampleResult;
    use strapdown::Micros;
    use strapdown::uom::si::f64::Time;
    use strapdown::uom::si::time::millisecond;

    /// The longest that a camera may take to start.
    const START: Duration = Duration::from_secs(5);

    pub(crate) fn try_camera(path: &str, exposure: Option<f64>) -> ExampleResult {
        // --8<-- [start:open]
        let clock = Clock::start();
        let config = Config {
            exposure: exposure.map(Time::new::<millisecond>),
            ..Config::default()
        };
        let camera = Camera::new(path, config, clock);
        // --8<-- [end:open]
        let Some(first) = camera.next_within(START) else {
            return Err(camera.problem().unwrap_or_else(|| "no picture came".to_owned()).into());
        };
        writeln!(stdout(), "{} times {} pixels", first.width, first.height)?;
        watch(&camera, &first)?;
        let last = be_slow(&camera, clock)?.unwrap_or(first);
        report_tags(&last)?;
        save(last)
    }

    /// Takes every picture for a while.
    fn watch(camera: &Camera, first: &Shot) -> ExampleResult {
        let mut times = vec![first.taken_at.0];
        while let Some(shot) = camera.next_within(Duration::from_secs(1)) {
            times.push(shot.taken_at.0);
            if times.len() > 100 {
                break;
            }
        }
        let gaps = || {
            times
                .windows(2)
                .filter_map(|pair| Some(pair.last()?.saturating_sub(*pair.first()?)))
        };
        let (shortest, longest) = (gaps().min().unwrap_or(0), gaps().max().unwrap_or(0));
        let count = gaps().count().max(1);
        let mean = gaps().sum::<u64>().checked_div(u64::try_from(count).unwrap_or(1));
        writeln!(
            stdout(),
            "{count} pictures, on average {} ms apart, and between {} and {} ms",
            milliseconds(mean.unwrap_or(0)),
            milliseconds(shortest),
            milliseconds(longest)
        )?;
        Ok(())
    }

    /// Takes a picture only once in a while, and says how old each is.
    fn be_slow(camera: &Camera, clock: Clock) -> std::io::Result<Option<Shot>> {
        let mut last = None;
        for _ in 0..5 {
            sleep(Duration::from_millis(500));
            // --8<-- [start:newest]
            if let Some(shot) = camera.newest() {
                let Micros(age) = Micros(clock.now().0.saturating_sub(shot.taken_at.0));
                writeln!(
                    stdout(),
                    "after a pause of 500 ms, a picture that is {} ms old",
                    milliseconds(age)
                )?;
                last = Some(shot);
            }
            // --8<-- [end:newest]
        }
        Ok(last)
    }

    fn report_tags(shot: &Shot) -> ExampleResult {
        // --8<-- [start:tags]
        let picture = Picture::new(&shot.pixels, shot.width, shot.height)?;
        let tags = find_tags(&picture, &DetectorConfig::default());
        // --8<-- [end:tags]
        let numbers: Vec<_> = tags.iter().map(|tag| tag.number).collect();
        writeln!(stdout(), "tags in the last picture: {numbers:?}")?;
        Ok(())
    }

    fn save(shot: Shot) -> ExampleResult {
        let (width, height) = (u32::try_from(shot.width)?, u32::try_from(shot.height)?);
        let picture = image::GrayImage::from_raw(width, height, shot.pixels).ok_or("the picture isn't whole")?;
        picture.save("camera.png")?;
        writeln!(stdout(), "saved it as camera.png")?;
        Ok(())
    }

    /// To a tenth.
    fn milliseconds(time: u64) -> String {
        format!("{:.1}", Micros(time).as_seconds() * 1_000.0)
    }
}
