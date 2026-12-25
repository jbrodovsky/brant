//! Tells the linker where the memory of the chip is.

use std::error::Error;
use std::path::PathBuf;
use std::{env, fs};

fn main() -> Result<(), Box<dyn Error>> {
    println!("cargo::rerun-if-changed=build.rs");
    println!("cargo::rerun-if-changed=memory");
    if env::var("CARGO_CFG_TARGET_OS")? != "none" {
        return Ok(());
    }
    let chip = if env::var_os("CARGO_FEATURE_EMULATOR").is_some() {
        "memory/emulator.x"
    } else {
        "memory/stm32h743.x"
    };
    let folder = PathBuf::from(env::var("OUT_DIR")?);
    fs::copy(chip, folder.join("memory.x"))?;
    println!("cargo::rustc-link-search={}", folder.display());
    println!("cargo::rustc-link-arg-bins=--nmagic");
    println!("cargo::rustc-link-arg-bins=-Tlink.x");
    Ok(())
}
