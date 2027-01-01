//! From which commit the program is built, and which files decide on that.

use std::path::{Path, PathBuf};
use std::process::Command;

/// What a program is made of, from the root of the repository. The rest, as the guide and the tests, isn't in it.
const PARTS: [&str; 7] = [
    ":(top)Cargo.toml",
    ":(top)Cargo.lock",
    ":(top).cargo",
    ":(top)crates",
    ":(top,exclude,glob)crates/*/tests/**",
    ":(top,exclude,glob)crates/*/examples/**",
    ":(top,exclude,glob)crates/*/benches/**",
];

/// What `git` says in this `folder`. `None` if it isn't in a clone, as that from crates.io, or if there is no `git`.
fn git(folder: &Path, arguments: &[&str]) -> Option<String> {
    let done = Command::new("git")
        .arg("-C")
        .arg(folder)
        .args(arguments)
        .output()
        .ok()?;
    let said = done.status.success().then_some(done.stdout)?;
    Some(String::from_utf8(said).ok()?.trim().to_owned())
}

/// Whether the clone in which `folder` is, that of a crate, is Brant's own. The source of a release can be unpacked in the clone of something else.
fn is_in_own_clone(folder: &Path) -> bool {
    let root = git(folder, &["rev-parse", "--show-toplevel"]).and_then(|root| Path::new(&root).canonicalize().ok());
    root.is_some() && root == folder.join("../..").canonicalize().ok()
}

/// The files whose change can make the [`commit`] another one: the parts of the program, and the history of the branch.
pub(crate) fn files(folder: &Path) -> Vec<PathBuf> {
    if !is_in_own_clone(folder) {
        return Vec::new();
    }
    let parts = git(folder, &[&["ls-files", "-z", "--"][..], &PARTS].concat()).unwrap_or_default();
    let parts = parts.split('\0').filter(|name| !name.is_empty());
    // Each commit, and each change of the branch, adds a line there.
    let history = git(
        folder,
        &["rev-parse", "--path-format=absolute", "--git-path", "logs/HEAD"],
    );
    let history = history.map(PathBuf::from).filter(|history| history.is_file());
    parts.map(|name| folder.join(name)).chain(history).collect()
}

/// The commit of the clone in which `folder` is. `None` if nobody knows, or if a part of the program was changed since.
pub(crate) fn commit(folder: &Path) -> Option<String> {
    if !is_in_own_clone(folder) {
        return None;
    }
    let status = ["status", "--porcelain", "--untracked-files=no", "--"];
    let changes = git(folder, &[&status[..], &PARTS].concat())?;
    git(folder, &["rev-parse", "HEAD"]).filter(|_| changes.is_empty())
}
