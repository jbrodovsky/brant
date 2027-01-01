"""Runs the release scripts without credentials, without the network and with a made-up cargo."""

import json
import os
import shutil
import subprocess
import sys
import tarfile
import tempfile
import unittest
import zipfile
from pathlib import Path

GITHUB = Path(__file__).resolve().parents[1]
CRATES = ("brant", "brant-cli")
CARGO = """#!/usr/bin/env python3
import os, pathlib, sys
root = pathlib.Path(os.environ["FIXTURE"])
if sys.argv[1] == "metadata":
    print((root / "metadata.json").read_text())
    sys.exit()
with (root / "uploads").open("a") as output:
    output.write(" ".join(sys.argv[1:]) + "\\n")
answers = root / "answers"
lines = answers.read_text().splitlines() if answers.exists() else []
if lines:
    answers.write_text("\\n".join(lines[1:]))
    sys.exit(lines[0])
"""
CURL = """#!/usr/bin/env python3
import json, os, pathlib, sys
root = pathlib.Path(os.environ["FIXTURE"])
name = sys.argv[-1].rsplit("/", 1)[-1]
status, body = json.loads((root / "registry.json").read_text())[name]
pathlib.Path(sys.argv[sys.argv.index("--output") + 1]).write_text(body)
print(status, end="")
"""


class ReleaseScripts(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        for folder in (".github", "bin", "python"):
            (self.root / folder).mkdir()
        for name in ("check-release.sh", "publish-missing.sh"):
            shutil.copy(GITHUB / name, self.root / ".github" / name)
        for name, text in (("cargo", CARGO), ("curl", CURL)):
            (self.root / "bin" / name).write_text(text)
            (self.root / "bin" / name).chmod(0o755)
        self.packages = [{"name": name, "version": "0.1.0", "publish": None} for name in CRATES]
        self.packages.append({"name": "examples", "version": "0.1.0", "publish": []})
        self.write_metadata()
        self.registry({name: (404, "") for name in CRATES})
        self.write("CHANGELOG.md", "## [0.1.0] - 2027-01-01\n")
        self.write("python/pyproject.toml", '[project]\nversion = "0.1.0"\n')

    def write(self, name, text):
        (self.root / name).write_text(text)

    def write_metadata(self):
        self.write("metadata.json", json.dumps({"packages": self.packages}))

    def registry(self, answers):
        self.write("registry.json", json.dumps(answers))

    def run_script(self, name, *arguments):
        path = f"{self.root / 'bin'}:{os.environ['PATH']}"
        return subprocess.run(
            ["bash", self.root / ".github" / name, *arguments],
            env={**os.environ, "PATH": path, "FIXTURE": str(self.root), "WAIT_S": "0"},
            capture_output=True,
            text=True,
            check=False,
        )

    def uploads(self):
        path = self.root / "uploads"
        return path.read_text().splitlines() if path.exists() else []

    def assert_tag(self, is_right, *tag):
        result = self.run_script("check-release.sh", *tag)
        self.assertEqual(result.returncode == 0, is_right, result.stdout + result.stderr)

    def test_the_tag_is_that_of_every_version(self):
        self.assert_tag(True, "v0.1.0")
        for tag in ((), ("0.1.0",), ("v0.2.0",), ("v0x1.0",), ("v0.1.0", "more")):
            with self.subTest(tag=tag):
                self.assert_tag(False, *tag)

    def test_a_crate_of_another_version_is_found(self):
        self.packages[1]["version"] = "0.2.0"
        self.write_metadata()
        self.assert_tag(False, "v0.1.0")

    def test_a_release_without_crates_is_refused(self):
        self.packages = self.packages[-1:]
        self.write_metadata()
        self.assert_tag(False, "v0.1.0")

    def test_a_python_package_of_another_version_is_found(self):
        self.write("python/pyproject.toml", '[project]\nversion = "0.2.0"\n')
        self.assert_tag(False, "v0.1.0")

    def test_the_changelog_needs_a_date(self):
        for heading in ("## [0.1.0] - soon", "## [0.1.0] - ", "see ## [0.1.0] - 2027-01-01"):
            with self.subTest(heading=heading):
                self.write("CHANGELOG.md", heading + "\n")
                self.assert_tag(False, "v0.1.0")

    def test_new_crates_are_published_together(self):
        result = self.run_script("publish-missing.sh", "--dry-run")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(
            self.uploads(), ["publish --locked --no-verify --package brant --package brant-cli --dry-run"]
        )

    def test_what_is_published_is_left_out(self):
        self.registry({"brant": (200, '{"vers":"0.1.0","yanked":true}\n'), "brant-cli": (200, '{"vers":"0.0.1"}\n')})
        self.assertEqual(self.run_script("publish-missing.sh").returncode, 0)
        self.assertEqual(self.uploads(), ["publish --locked --no-verify --package brant-cli"])

    def test_nothing_is_uploaded_when_all_is_published(self):
        self.registry({name: (200, '{"vers":"0.1.0"}\n') for name in CRATES})
        self.assertEqual(self.run_script("publish-missing.sh").returncode, 0)
        self.assertEqual(self.uploads(), [])

    def test_it_goes_on_after_the_limit_for_new_crates(self):
        self.write("answers", "status 429 Too Many Requests: You have published too many new crates\n")
        result = self.run_script("publish-missing.sh")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(len(self.uploads()), 2)

    def test_it_stops_at_any_other_error(self):
        self.write("answers", "status 403 Forbidden\n")
        self.assertNotEqual(self.run_script("publish-missing.sh").returncode, 0)
        self.assertEqual(len(self.uploads()), 1)

    def test_it_uploads_nothing_if_it_cannot_ask(self):
        for answer in ((503, "unavailable"), (200, "not json")):
            with self.subTest(answer=answer):
                self.registry({"brant": answer, "brant-cli": (404, "")})
                self.assertNotEqual(self.run_script("publish-missing.sh").returncode, 0)
                self.assertEqual(self.uploads(), [])


class Archives(unittest.TestCase):
    def archive(self, program, system):
        """The archive that is made of a wheel with this program."""
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        wheel = Path(temporary.name) / "brant.whl"
        with zipfile.ZipFile(wheel, "w") as file:
            file.writestr(f"brant-0.1.0.data/scripts/{program}", "the program")
            file.writestr("brant-0.1.0.dist-info/licenses/THIRD-PARTY-LICENSES.txt", "notices")
        command = [sys.executable, GITHUB / "make-archive.py", wheel, system, temporary.name]
        return Path(subprocess.run(command, check=True, capture_output=True, text=True).stdout.strip())

    def test_an_archive_for_linux_has_the_program_and_what_it_needs(self):
        path = self.archive("brant", "linux-x86_64")
        self.assertEqual(path.name, "brant-0.1.0-linux-x86_64.tar.gz")
        with tarfile.open(path) as archive:
            folder = "brant-0.1.0-linux-x86_64"
            self.assertEqual(archive.extractfile(f"{folder}/brant").read(), b"the program")
            self.assertTrue(archive.getmember(f"{folder}/brant").mode & 0o100)
            names = archive.getnames()
        for name in ("LICENSE-MIT", "LICENSE-APACHE", "THIRD-PARTY-LICENSES.txt", "examples/demo/multirotor.toml"):
            self.assertIn(f"{folder}/{name}", names)
        self.assertFalse([name for name in names if "/own-" in name])

    def test_an_archive_for_windows_is_a_zip_file(self):
        path = self.archive("brant.exe", "windows-x86_64")
        with zipfile.ZipFile(path) as archive:
            self.assertIn("brant-0.1.0-windows-x86_64/brant.exe", archive.namelist())


if __name__ == "__main__":
    unittest.main()
