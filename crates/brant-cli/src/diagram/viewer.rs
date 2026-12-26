//! Shows the diagrams of a file in a browser, and again each time it is saved.
//!
//! This is a small web server for this computer only. The page asks it for the drawings a few times a second. All that it
//! needs is in the program, so it works without a network.

use std::convert::Infallible;
use std::fs;
use std::io::{self, Read, Write};
use std::net::{Ipv4Addr, SocketAddr, TcpListener, TcpStream};
use std::path::Path;
use std::sync::{Arc, Mutex, PoisonError};
use std::thread;
use std::time::Duration;

use super::{Problem, Severity, Sheet};

const PAGE: &str = include_str!("page/index.html");
const STYLE: &str = include_str!("page/style.css");
const SCRIPT: &str = include_str!("page/viewer.js");
const MERMAID: &[u8] = include_bytes!("page/mermaid.tiny.js.gz");
const LICENSES: &str = include_str!("page/mermaid-licenses.txt");

/// How long it takes at most until a saved file is noticed.
const PAUSE: Duration = Duration::from_millis(200);
/// How long a browser may take for its request. Some open connections that they never use.
const PATIENCE: Duration = Duration::from_secs(5);
/// More than any browser sends, in bytes.
const LONGEST_REQUEST: u64 = 16 * 1024;

/// Shows the diagrams of a file in a browser.
#[derive(Debug)]
pub struct Viewer {
    listener: TcpListener,
    address: SocketAddr,
}

impl Viewer {
    /// Opens a `port` on this computer, which others can't reach. Port 0 stands for any that is free.
    ///
    /// # Errors
    ///
    /// Returns the error of the operating system, for example if something else has the port.
    pub fn open(port: u16) -> io::Result<Self> {
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, port))?;
        let address = listener.local_addr()?;
        Ok(Self { listener, address })
    }

    /// Where a browser finds the page.
    pub fn url(&self) -> String {
        format!("http://{}/", self.address)
    }

    /// Shows the file at `path` until the program ends. `on_change` gets the diagrams at first and after each change.
    ///
    /// If the file can't be read for a while, the page says so and goes on once it can.
    ///
    /// # Errors
    ///
    /// Returns the error of `on_change`, or that of the operating system if it can't start a thread.
    pub fn show(self, path: &Path, mut on_change: impl FnMut(&Sheet) -> io::Result<()>) -> io::Result<Infallible> {
        let state = Arc::new(Mutex::new(String::new()));
        let mut last = None;
        let mut server = Some((self, Arc::clone(&state)));
        loop {
            let text = fs::read_to_string(path).map_err(|cause| cause.to_string());
            if last.as_ref() != Some(&text) {
                let sheet = read(&text);
                *state.lock().unwrap_or_else(PoisonError::into_inner) = json(path, &sheet)?;
                on_change(&sheet)?;
                last = Some(text);
            }
            // Only now is there something to show.
            if let Some((viewer, state)) = server.take() {
                thread::Builder::new().spawn(move || viewer.serve(&state))?;
            }
            thread::sleep(PAUSE);
        }
    }

    fn serve(&self, state: &Arc<Mutex<String>>) {
        for stream in self.listener.incoming() {
            let Ok(stream) = stream else {
                // Too many open files, for example.
                thread::sleep(PAUSE);
                continue;
            };
            let (state, port) = (Arc::clone(state), self.address.port());
            // A browser that gets no answer, or goes away before it has all of it, asks again.
            let _ = thread::Builder::new().spawn(move || answer(stream, &state, port));
        }
    }
}

fn read(text: &Result<String, String>) -> Sheet {
    match text {
        Ok(text) => {
            let sheet = Sheet::of(text);
            // Or else every version of the file would stay in memory. Nothing in the sheet points into it.
            proc_macro2::extra::invalidate_current_thread_spans();
            sheet
        }
        Err(cause) => Sheet::unreadable(Problem {
            line: 1,
            column: 1,
            severity: Severity::Mistake,
            message: format!("the file can't be read: {cause}"),
        }),
    }
}

fn json(path: &Path, sheet: &Sheet) -> io::Result<String> {
    let file = path.file_name().unwrap_or(path.as_os_str()).to_string_lossy();
    Ok(serde_json::to_string(
        &serde_json::json!({ "file": file, "sheet": sheet }),
    )?)
}

/// Reads one request and answers it.
fn answer(mut stream: TcpStream, state: &Mutex<String>, port: u16) -> io::Result<()> {
    stream.set_read_timeout(Some(PATIENCE))?;
    stream.set_write_timeout(Some(PATIENCE))?;
    let request = read_request(&stream)?;
    let html = "text/html; charset=utf-8";
    let javascript = "text/javascript; charset=utf-8";
    let plain = "text/plain; charset=utf-8";
    if !is_for_us(&request, port) {
        return respond(
            &mut stream,
            "403 Forbidden",
            plain,
            "",
            b"This page is only for this computer.\n",
        );
    }
    let mut good = |kind, encoding, body: &[u8]| respond(&mut stream, "200 OK", kind, encoding, body);
    match request.split(' ').nth(1).unwrap_or_default() {
        "/" => good(html, "", PAGE.as_bytes()),
        "/style.css" => good("text/css; charset=utf-8", "", STYLE.as_bytes()),
        "/viewer.js" => good(javascript, "", SCRIPT.as_bytes()),
        "/mermaid.js" => good(javascript, "Content-Encoding: gzip\r\n", MERMAID),
        "/licenses.txt" => good(plain, "", LICENSES.as_bytes()),
        "/diagrams.json" => {
            let body = state.lock().unwrap_or_else(PoisonError::into_inner).clone();
            good("application/json", "", body.as_bytes())
        }
        _ => respond(&mut stream, "404 Not Found", plain, "", b"There is nothing here.\n"),
    }
}

/// The request up to the empty line after its headers.
fn read_request(stream: &TcpStream) -> io::Result<String> {
    let mut request = Vec::new();
    for byte in io::BufReader::new(stream).take(LONGEST_REQUEST).bytes() {
        request.push(byte?);
        if request.ends_with(b"\r\n\r\n") {
            break;
        }
    }
    Ok(String::from_utf8_lossy(&request).into_owned())
}

/// Whether the browser asked for this address. A page from elsewhere could have a name that leads here, and would then read
/// the diagrams.
fn is_for_us(request: &str, port: u16) -> bool {
    let headers = request.lines().skip(1).filter_map(|line| line.split_once(':'));
    let mut hosts = headers.filter(|(name, _)| name.eq_ignore_ascii_case("host"));
    let host = hosts.next().map(|(_, host)| host.trim());
    request.starts_with("GET ")
        && [format!("127.0.0.1:{port}"), format!("localhost:{port}")]
            .iter()
            .any(|ours| host == Some(ours))
}

fn respond(stream: &mut TcpStream, status: &str, kind: &str, more: &str, body: &[u8]) -> io::Result<()> {
    // The drawings bring styles of their own. Nothing comes from another place.
    let policy =
        "default-src 'none'; script-src 'self'; style-src 'self' 'unsafe-inline'; connect-src 'self'; img-src data:";
    let length = body.len();
    let head = format!(
        "HTTP/1.1 {status}\r\nContent-Type: {kind}\r\nContent-Length: {length}\r\n{more}\
         Content-Security-Policy: {policy}\r\nX-Content-Type-Options: nosniff\r\nCache-Control: no-store\r\n\
         Connection: close\r\n\r\n"
    );
    stream.write_all(head.as_bytes())?;
    stream.write_all(body)?;
    stream.flush()
}

#[cfg(test)]
mod tests {
    use super::is_for_us;

    #[test]
    fn only_requests_for_this_computer_are_answered() {
        for host in ["127.0.0.1:80", "localhost:80"] {
            assert!(is_for_us(&format!("GET / HTTP/1.1\r\nhost: {host}\r\n\r\n"), 80));
        }
        for request in [
            "GET / HTTP/1.1\r\nHost: evil.example:80\r\n\r\n",
            "GET / HTTP/1.1\r\n\r\n",
            "POST / HTTP/1.1\r\nHost: localhost:80\r\n\r\n",
            "",
        ] {
            assert!(!is_for_us(request, 80), "{request}");
        }
    }
}
