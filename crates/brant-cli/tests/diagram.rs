//! `brant diagram` as a command: its output, its exit codes and its page.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::TcpStream;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Output, Stdio};
use std::thread;
use std::time::{Duration, Instant};

const GOOD: &str =
    "diagram! {\n    struct Double {\n        input u: f64;\n        output y: f64;\n        block twice: Gain<f64>;
        wire u -> twice -> y;\n    }\n}\n";

/// A file with this text in a new folder.
fn file(name: &str, text: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("diagram").join(name);
    fs::create_dir_all(&folder).unwrap();
    let file = folder.join("controller.rs");
    fs::write(&file, text).unwrap();
    file
}

fn brant(file: &Path, arguments: &[&str]) -> Command {
    let mut command = Command::new(env!("CARGO_BIN_EXE_brant"));
    command
        .arg("diagram")
        .arg("controller.rs")
        .args(arguments)
        .current_dir(file.parent().unwrap());
    command
}

#[test]
fn a_good_diagram_ends_with_success() {
    let output = brant(&file("good", GOOD), &[]).output().unwrap();
    assert!(output.status.success());
    let text = String::from_utf8(output.stdout).unwrap();
    assert_eq!(text, "Double, line 1: no mistakes in the wires\n");
}

#[test]
fn a_mistake_is_printed_with_its_place_and_fails() {
    let text = GOOD.replace("twice -> y", "twice -> z");
    let output = brant(&file("mistake", &text), &[]).output().unwrap();
    assert_eq!(output.status.code(), Some(1));
    assert_eq!(
        String::from_utf8(output.stdout).unwrap(),
        "Double, line 1: 1 mistake\n  controller.rs:6:28: mistake: nothing in this diagram has the name `z`\n"
    );
}

#[test]
fn a_file_that_is_not_there_is_an_error() {
    let file = file("missing", GOOD);
    fs::remove_file(&file).unwrap();
    for arguments in [&[][..], &["--watch", "--no-open", "--port", "0"]] {
        let output = brant(&file, arguments).output().unwrap();
        assert_eq!(output.status.code(), Some(1));
        assert!(
            String::from_utf8(output.stderr)
                .unwrap()
                .starts_with("error: controller.rs: ")
        );
    }
}

#[test]
fn what_was_found_in_a_file_can_be_json() {
    let output = brant(&file("json", GOOD), &["--json"]).output().unwrap();
    assert!(output.status.success());
    let sheet: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    let diagram = &sheet["diagrams"][0];
    assert_eq!(diagram["name"], "Double");
    // Each part says where it is, so that a program can change it.
    let node = &diagram["parts"]["nodes"][0];
    let place = |end: &str| usize::try_from(node["name_place"][end].as_u64().unwrap()).unwrap();
    assert_eq!(GOOD.get(place("start")..place("end")), node["name"].as_str());
    assert_eq!(sheet["library"][0]["detail"], "Sum<f64>");
}

/// `brant diagram` for a config with this text.
fn config(name: &str, text: &str, arguments: &[&str]) -> Output {
    let path = file(name, GOOD).with_file_name("vehicle.toml");
    fs::write(&path, text).unwrap();
    let mut command = Command::new(env!("CARGO_BIN_EXE_brant"));
    command.arg("diagram").arg(path).args(arguments).output().unwrap()
}

#[test]
fn a_config_shows_the_loops_of_its_vehicle_even_if_the_rest_is_unfinished() {
    let text = "leg = 5\n[vehicle]\nkind = 'multirotor'\nmass = 'heavy'\n[controller]\nkind = 'pid'";
    let output = config("unfinished", text, &[]);
    let text = String::from_utf8(output.stdout).unwrap();
    let lines: Vec<_> = text.lines().collect();
    assert_eq!(lines.len(), 5, "{text}");
    assert!(
        lines[0].starts_with("path: `") && lines[0].ends_with(" wires"),
        "{text}"
    );
    assert_eq!(lines[4], "allocation: not a diagram");
}

#[test]
fn a_config_without_a_vehicle_or_a_controller_says_what_is_missing() {
    for (name, text, problem) in [
        (
            "no_vehicle",
            "[source]\nkind = 'simulator'",
            "[vehicle]: there is no `kind`",
        ),
        (
            "no_controller",
            "[vehicle]\nkind = 'fixed-wing'",
            "[controller]: there is no `kind`",
        ),
        (
            "zeppelin",
            "[vehicle]\nkind = 'zeppelin'",
            "expected `multirotor`, `fixed-wing`",
        ),
    ] {
        let output = config(name, text, &["--json"]);
        assert_eq!(output.status.code(), Some(1));
        let error = String::from_utf8(output.stderr).unwrap();
        assert!(error.starts_with("error: ") && error.contains(problem), "{error}");
    }
}

/// The same vehicle has control loops only while it is simulated: nobody steers a recording.
#[test]
fn a_vehicle_that_is_not_steered_has_no_loops() {
    let vehicle = "[vehicle]\nkind = 'multirotor'\n[controller]\nkind = 'pid'\n[source]\n";
    for kind in ["recording", "hardware"] {
        let output = config(kind, &format!("{vehicle}kind = '{kind}'"), &["--json"]);
        assert_eq!(output.status.code(), Some(1));
        assert_eq!(output.stdout.len(), 0);
        let error = String::from_utf8(output.stderr).unwrap();
        assert!(error.contains("[source]") && error.contains(kind), "{error}");
    }
    // A source that isn't finished yet is no reason to refuse.
    for unfinished in ["kind = 'simulator'", "seed = 'x'", "kind = 5"] {
        assert!(
            config("steered", &format!("{vehicle}{unfinished}"), &[])
                .status
                .success()
        );
    }
}

#[test]
fn a_config_has_no_page() {
    let output = config("no_page", "", &["--watch", "--no-open"]);
    assert_eq!(output.status.code(), Some(1));
    assert!(String::from_utf8(output.stderr).unwrap().contains("--watch"));
}

/// A viewer that ends with the test.
struct Running {
    program: Child,
    address: String,
}

impl Drop for Running {
    fn drop(&mut self) {
        self.program.kill().ok();
        self.program.wait().ok();
    }
}

impl Running {
    fn start(file: &Path) -> Self {
        let mut command = brant(file, &["--watch", "--no-open", "--port", "0"]);
        let mut program = command.stdout(Stdio::piped()).spawn().unwrap();
        let mut lines = BufReader::new(program.stdout.take().unwrap()).lines();
        let first = lines.next().unwrap().unwrap();
        // Keeps the pipe open, and empty.
        thread::spawn(move || lines.for_each(drop));
        let address = first.split(['/', ' ']).find(|part| part.starts_with("127.0.0.1:"));
        Self {
            address: address.unwrap().to_owned(),
            program,
        }
    }

    /// The head and the body of what is at `path`.
    fn get(&self, path: &str) -> (String, Vec<u8>) {
        let mut stream = TcpStream::connect(&self.address).unwrap();
        write!(stream, "GET {path} HTTP/1.1\r\nHost: {}\r\n\r\n", self.address).unwrap();
        let mut answer = Vec::new();
        stream.read_to_end(&mut answer).unwrap();
        let end = answer.windows(4).position(|four| four == b"\r\n\r\n").unwrap();
        let body = answer.split_off(end.saturating_add(4));
        (String::from_utf8(answer).unwrap(), body)
    }

    /// Asks for the diagrams until they have this text in them.
    fn wait_for(&self, text: &str) {
        let start = Instant::now();
        loop {
            let diagrams = String::from_utf8(self.get("/diagrams.json").1).unwrap();
            if diagrams.contains(text) {
                return;
            }
            assert!(start.elapsed() < Duration::from_secs(20), "{text} isn't in {diagrams}");
            thread::sleep(Duration::from_millis(50));
        }
    }
}

#[test]
fn the_page_follows_the_file() {
    let file = file("watch", GOOD);
    let viewer = Running::start(&file);
    viewer.wait_for(r#""problems":[]"#);
    fs::write(&file, GOOD.replace("twice -> y", "twice -> z")).unwrap();
    viewer.wait_for("nothing in this diagram has the name `z`");
    fs::remove_file(&file).unwrap();
    viewer.wait_for("the file can't be read");
    fs::write(&file, GOOD).unwrap();
    viewer.wait_for(r#""problems":[]"#);
}

#[test]
fn the_page_has_all_that_it_names() {
    let viewer = Running::start(&file("page", GOOD));
    let (head, page) = viewer.get("/");
    assert!(head.starts_with("HTTP/1.1 200 OK\r\n"), "{head}");
    let page = String::from_utf8(page).unwrap();
    for part in ["style.css", "viewer.js", "mermaid.js", "licenses.txt"] {
        assert!(page.contains(&format!("\"{part}\"")), "{part}");
        assert!(
            viewer.get(&format!("/{part}")).0.starts_with("HTTP/1.1 200 OK\r\n"),
            "{part}"
        );
    }
    assert!(viewer.get("/other").0.starts_with("HTTP/1.1 404 "));
}
