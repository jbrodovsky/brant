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

/// An empty folder for a test.
fn new_folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    if folder.exists() {
        fs::remove_dir_all(&folder).unwrap();
    }
    folder
}

fn write_one(files: &[PathBuf]) {
    for file in files {
        fs::create_dir_all(file.parent().unwrap()).unwrap();
        fs::write(file, "one\n").unwrap();
    }
}

/// Makes a repository of what is in the folder.
fn commit_all(folder: &Path) {
    git(folder, &["init", "-q"]);
    git(folder, &["add", "."]);
    git(folder, &["commit", "-q", "-m", "One"]);
}

/// A template is in the program without being its code. Cargo has to look at the commit again once it changes.
#[test]
fn a_changed_template_is_no_commit_and_a_changed_guide_still_is() {
    let root = new_folder("commit");
    let own = root.join("crates/brant-cli");
    let template = own.join("templates/flight.toml");
    let world = root.join("crates/brant-world/plans/office.toml");
    let others = [root.join("docs/index.md"), own.join("tests/fly.rs")];
    write_one(&[template.clone(), world.clone()]);
    write_one(&others);
    commit_all(&root);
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
    for (number, place) in ["brant/crates/brant-cli", "vendor/brant-cli", "deps/brant-cli-0.1.0"]
        .iter()
        .enumerate()
    {
        let other = new_folder(&format!("other-{number}"));
        let own = other.join(place);
        write_one(&[other.join("README.md"), own.join("src/lib.rs")]);
        commit_all(&other);
        assert_eq!(commit::commit(&own), None, "{place}");
        assert_eq!(commit::files(&own), Vec::<PathBuf>::new(), "{place}");
    }
}

/// It can also be in the very place where Brant has it, without being part of that repository.
#[test]
fn the_commit_of_a_repository_that_does_not_have_the_program_does_not_count() {
    let other = new_folder("untracked");
    write_one(&[other.join("README.md")]);
    commit_all(&other);
    let own = other.join("crates/brant-cli");
    write_one(&[own.join("src/lib.rs")]);
    assert_eq!(commit::commit(&own), None);
    assert_eq!(commit::files(&own), Vec::<PathBuf>::new());
}
