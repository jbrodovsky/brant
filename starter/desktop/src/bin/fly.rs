//! `just fly`: one flight, with a log and a plot of it.

use std::error::Error;
use std::path::Path;
use std::process::ExitCode;

use desktop::fly_and_record;

fn main() -> ExitCode {
    if let Err(error) = run() {
        eprintln!("error: {error}");
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}

fn run() -> Result<(), Box<dyn Error>> {
    let folder = Path::new("target/flight");
    let summary = fly_and_record(1, folder)?;
    println!("landed after              {:.1} s", summary.duration_s);
    println!("off the lines, at most    {:.2} m", summary.off_the_lines_m);
    println!("off its start, landed     {:.2} m", summary.landed_off_m);
    println!("touched the ground with   {:.2} m/s", summary.touchdown_m_s);
    println!(
        "with a motor at its limit {:.1} % of the time",
        summary.at_the_limit_percent
    );
    if let Some(noisy) = summary.noisy_imu {
        println!("warning: {noisy}");
    }
    println!("the log and the plot are in {}", folder.display());
    Ok(())
}
