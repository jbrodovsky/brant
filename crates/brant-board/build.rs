//! Links the bare-metal program: puts the memory of the chip where the linker looks, and names the linker script of cortex-m-rt.

use std::error::Error;
use std::path::PathBuf;
use std::{env, fs};

fn main() -> Result<(), Box<dyn Error>> {
    let mut out = std::io::stdout().lock();
    let mut tell = |line: &str| std::io::Write::write_all(&mut out, format!("cargo:{line}\n").as_bytes());
    tell("rerun-if-changed=memory")?;
    tell("rerun-if-changed=build.rs")?;
    if env::var("CARGO_CFG_TARGET_OS")? != "none" {
        return Ok(());
    }
    let folder = PathBuf::from(env::var("OUT_DIR")?);
    let chip = if env::var_os("CARGO_FEATURE_EMULATOR").is_some() {
        "memory/emulator.x"
    } else {
        "memory/stm32h743.x"
    };
    fs::copy(chip, folder.join("memory.x"))?;
    tell(&format!("rustc-link-search={}", folder.display()))?;
    tell("rustc-link-arg-bins=--nmagic")?;
    tell("rustc-link-arg-bins=-Tlink.x")?;
    Ok(())
}
