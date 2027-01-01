//! `brant source` names a commit only for a program that is made of its files.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

#[path = "../build/commit.rs"]
mod commit;

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

/// Runs `git` in this `folder`, as nobody in particular.
fn git(folder: &Path, arguments: &[&str]) {
    let who = [
        "-c",
        "user.name=test",
        "-c",
        "user.email=test@example.org",
        "-c",
        "commit.gpgsign=false",
    ];
    let done = Command::new("git")
        .current_dir(folder)
        .args(who)
        .args(arguments)
        .output()
        .unwrap();
    assert!(done.status.success(), "{done:?}");
}

/// A template is in the program without being its code. Cargo has to look at the commit again once it changes.
#[test]
fn a_changed_template_is_no_commit_and_a_changed_guide_still_is() {
    let root = Path::new(env!("CARGO_TARGET_TMPDIR")).join("commit");
    if root.exists() {
        fs::remove_dir_all(&root).unwrap();
    }
    let own = root.join("crates/brant-cli");
    let template = own.join("templates/flight.toml");
    let world = root.join("crates/brant-world/plans/office.toml");
    let others = [root.join("docs/index.md"), own.join("tests/fly.rs")];
    for file in [&template, &world, &others[0], &others[1]] {
        fs::create_dir_all(file.parent().unwrap()).unwrap();
        fs::write(file, "one\n").unwrap();
    }
    git(&root, &["init", "-q"]);
    git(&root, &["add", "."]);
    git(&root, &["commit", "-q", "-m", "One"]);
    assert_eq!(commit::commit(&own).unwrap().len(), 40);

    let is_watched = |file: &Path| {
        let file = file.canonicalize().unwrap();
        commit::files(&own)
            .iter()
            .any(|watched| watched.canonicalize().unwrap() == file)
    };
    for part in [&template, &world] {
        assert!(is_watched(part), "{}", part.display());
        fs::write(part, "two\n").unwrap();
        assert_eq!(commit::commit(&own), None, "{}", part.display());
        fs::write(part, "one\n").unwrap();
    }
    for other in &others {
        assert!(!is_watched(other), "{}", other.display());
        fs::write(other, "two\n").unwrap();
    }
    assert!(commit::commit(&own).is_some());
}

/// The source of a release, unpacked in the clone of something else. That one's commit says nothing of this program.
#[test]
fn the_commit_of_another_repository_around_it_does_not_count() {
    let other = Path::new(env!("CARGO_TARGET_TMPDIR")).join("other");
    if other.exists() {
        fs::remove_dir_all(&other).unwrap();
    }
    let own = other.join("brant/crates/brant-cli");
    fs::create_dir_all(own.join("src")).unwrap();
    for file in [other.join("README.md"), own.join("src/lib.rs")] {
        fs::write(file, "one\n").unwrap();
    }
    git(&other, &["init", "-q"]);
    git(&other, &["add", "."]);
    git(&other, &["commit", "-q", "-m", "One"]);
    assert_eq!(commit::commit(&own), None);
    assert_eq!(commit::files(&own), Vec::<PathBuf>::new());
}
