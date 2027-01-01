"""Makes the download for people without Python or Rust: the program of a wheel, with its licenses and the example configs.

It takes the program out of the wheel, so that the download has the one that the tests of the wheel have run.

Usage: python3 make-archive.py <wheel> <system> <folder for the archive>
"""

import io
import subprocess
import sys
import tarfile
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
# These are packages of their own, which need Rust.
LEFT_OUT = ("examples/own-block/", "examples/own-navigation/")
README = """Brant {version}, an autopilot in Rust that has flown in simulation only.

Fly the demo from this folder:

    {program} fly examples/demo/multirotor.toml

The guide: https://jbrodovsky.github.io/brant/
"""


def only(names, ends):
    """The one name with one of these ends."""
    [name] = [name for name in names if name.endswith(ends)]
    return name


def contents(wheel):
    """The version, and the name, the bytes and the mode of each file."""
    with zipfile.ZipFile(wheel) as archive:
        names = archive.namelist()
        program = only(names, ("/scripts/brant", "/scripts/brant.exe"))
        version = program.split("-")[1].removesuffix(".data/scripts/" + Path(program).name)
        name = Path(program).name
        files = [(name, archive.read(program), 0o755)]
        notices = archive.read(only(names, "/THIRD-PARTY-LICENSES.txt"))
    files.append(("THIRD-PARTY-LICENSES.txt", notices, 0o644))
    start = name if name.endswith(".exe") else f"./{name}"
    files.append(("README.txt", README.format(version=version, program=start).encode(), 0o644))
    listed = subprocess.run(["git", "ls-files", "-z", "examples"], cwd=ROOT, check=True, capture_output=True, text=True)
    examples = [path for path in listed.stdout.split("\0") if path and not path.startswith(LEFT_OUT)]
    files += [(path, (ROOT / path).read_bytes(), 0o644) for path in ["LICENSE-MIT", "LICENSE-APACHE", *examples]]
    return version, files


def write(path, folder, files):
    """Writes a zip file or a compressed tar file, with everything in one folder."""
    if path.suffix == ".zip":
        with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as archive:
            for name, data, _ in files:
                archive.writestr(f"{folder}/{name}", data)
        return
    with tarfile.open(path, "w:gz") as archive:
        for name, data, mode in files:
            entry = tarfile.TarInfo(f"{folder}/{name}")
            entry.size, entry.mode = len(data), mode
            archive.addfile(entry, io.BytesIO(data))


def main():
    """Makes the archive and prints its path."""
    wheel, system, output = sys.argv[1:]
    version, files = contents(wheel)
    folder = f"brant-{version}-{system}"
    path = Path(output) / (folder + (".zip" if system.startswith("windows") else ".tar.gz"))
    path.parent.mkdir(parents=True, exist_ok=True)
    write(path, folder, files)
    print(path)


if __name__ == "__main__":
    main()
