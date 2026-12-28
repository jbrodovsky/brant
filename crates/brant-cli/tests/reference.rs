//! The committed CLI reference and the hidden command that generates it.

#![cfg(test)]

use std::process::Command;

#[test]
fn reference_matches_the_committed_page() {
    let output = Command::new(env!("CARGO_BIN_EXE_brant"))
        .arg("reference")
        .output()
        .unwrap();
    assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
    let generated = String::from_utf8(output.stdout).unwrap();
    for expected in [
        "## `brant doctor`",
        "## `brant doctor check`",
        "## `brant doctor outage`",
        "## `brant doctor budget`",
        "## `brant doctor compare`",
    ] {
        assert!(generated.contains(expected), "missing {expected}");
    }
    for removed in [
        "## `brant budget`",
        "## `brant outage`",
        "## `brant replay`",
        "## `brant plan`",
        "## `brant tags`",
        "## `brant record`",
    ] {
        assert!(!generated.contains(removed), "unexpected {removed}");
    }
    assert_eq!(
        generated,
        include_str!("../../../docs/reference/cli.md"),
        "run `just docs-gen` and commit the generated reference"
    );
}

#[test]
fn generator_stays_out_of_help_and_the_reference() {
    for arguments in [vec!["--help"], vec!["reference"]] {
        let output = Command::new(env!("CARGO_BIN_EXE_brant"))
            .args(arguments)
            .output()
            .unwrap();
        assert!(output.status.success());
        let text = String::from_utf8(output.stdout).unwrap();
        assert!(!text.contains("## `brant reference`"), "{text}");
        assert!(
            !text.lines().any(|line| line.trim_start().starts_with("reference ")),
            "{text}"
        );
    }
}
