//! The program of PX4.

use std::fs::{self, File};
use std::io;
use std::path::Path;
use std::process::{Child, Command, Stdio};

use super::{Px4, Setting};
use crate::CompareError;

/// PX4 while it runs. It is stopped when this is dropped.
#[derive(Debug)]
pub(super) struct Process {
    child: Child,
}

impl Process {
    /// Starts PX4 with these `settings` and none from an earlier flight. Its files go into `folder`.
    pub(super) fn start(px4: &Px4, settings: &[Setting], folder: &Path) -> Result<Self, CompareError> {
        let problem = |path: &Path, cause: io::Error| CompareError::Px4 {
            path: path.to_owned(),
            problem: cause.to_string(),
        };
        // Otherwise PX4 would take over the parameters that it finds there.
        match fs::remove_dir_all(folder) {
            Err(cause) if cause.kind() != io::ErrorKind::NotFound => return Err(problem(folder, cause)),
            _ => {}
        }
        fs::create_dir_all(folder).map_err(|cause| problem(folder, cause))?;
        let folder = folder.canonicalize().map_err(|cause| problem(folder, cause))?;
        let build = px4.build.canonicalize().map_err(|cause| problem(&px4.build, cause))?;
        let output = File::create(folder.join("px4.txt")).map_err(|cause| problem(&folder, cause))?;
        let errors = output.try_clone().map_err(|cause| problem(&folder, cause))?;
        let program = build.join("bin/px4");
        let child = Command::new(&program)
            .args(["-d", "-i", &px4.instance.to_string(), "-w"])
            .arg(&folder)
            .arg(build.join("etc"))
            .current_dir(&folder)
            .env("PX4_SYS_AUTOSTART", super::settings::AIRFRAME)
            .env("PX4_SIMULATOR", "mavlink")
            .envs(
                settings
                    .iter()
                    .map(|setting| (format!("PX4_PARAM_{}", setting.name), &setting.value)),
            )
            .stdin(Stdio::null())
            .stdout(output)
            .stderr(errors)
            .spawn()
            .map_err(|cause| problem(&program, cause))?;
        Ok(Self { child })
    }

    /// Whether PX4 has stopped by itself.
    pub(super) fn has_stopped(&mut self) -> bool {
        self.child.try_wait().is_ok_and(|status| status.is_some())
    }
}

impl Drop for Process {
    fn drop(&mut self) {
        // An error is that it has stopped already.
        self.child.kill().ok();
        self.child.wait().ok();
    }
}
