//! Builds nothing. Cargo has to see a use of `mavlink-bindgen`, whose features are all that we want of it: `Cargo.toml`
//! says why.

#[cfg(feature = "mavlink")]
use mavlink_bindgen as _;

fn main() {
    // Without this, every change to the crate would run it again.
    println!("cargo::rerun-if-changed=build.rs");
}
