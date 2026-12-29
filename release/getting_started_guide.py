#!/usr/bin/env python3
"""Runs docs/GETTING_STARTED.md from top to bottom, as a newcomer would.

    python release/getting_started_guide.py [--work EMPTY_DIRECTORY]

It takes the commands from the guide itself: a new terminal for each block, bash on
Linux and macOS, Windows PowerShell on Windows. So it installs the released `rne_py`
from PyPI, and needs Rust for the controller. What the guide leaves to the reader (a
URDF, a room, files of the repository) comes from this checkout. "From source" and the
blocks that need a clone are skipped.
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

REPOSITORY = Path(__file__).resolve().parent.parent
GUIDE = REPOSITORY / "docs" / "GETTING_STARTED.md"
WINDOWS = os.name == "nt"

# Files the guide says to download from the repository.
REPOSITORY_FILES = ["assets/robots/so101", "assets/environments/openarm_lab", "examples/171_own_scene_rl"]

# What the reader fills in.
READER = {
    "path/to/robot.urdf": "assets/robots/so101/so101.urdf",
    " room.glb": " assets/environments/openarm_lab/lab.glb",
}

# The guide asks for this argument in its text, before it draws the recording.
RECORD = "python train.py my_sim/main.rne.scene.toml"

FENCE = re.compile(r"^```(\w+)\n(.*?)^```$", re.MULTILINE | re.DOTALL)
HEADING = re.compile(r"^##+ (.+)$", re.MULTILINE)


def blocks(guide: str) -> list[tuple[str, str, str]]:
    """The code blocks as (heading, language, code)."""
    found = []
    for fence in FENCE.finditer(guide):
        headings = HEADING.findall(guide, 0, fence.start())
        found.append((headings[-1], fence[1], fence[2]))
    return found


def replace_once(text: str, old: str, new: str) -> str:
    if text.count(old) != 1:
        raise SystemExit(f"expected {old!r} once in:\n{text}")
    return text.replace(old, new)


class Reader:
    """Follows the guide in `work`."""

    def __init__(self, work: Path) -> None:
        self.work = work
        self.activate = ""

    def shell(self, code: str) -> str:
        """Runs `code` in a new terminal with the environment active; stops at an error."""
        lines = [self.activate, *code.splitlines()]
        if any(line.rstrip().endswith(("\\", "`")) for line in lines):
            raise SystemExit(f"continued lines are not supported:\n{code}")
        print(f"\n$ {code.strip()}", flush=True)
        if WINDOWS:
            stop = "if (-not $?) { if ($LASTEXITCODE) { exit $LASTEXITCODE } exit 1 }"
            script = self.work.parent / "block.ps1"
            body = "\n".join(f"{line}\n{stop}" for line in lines if line.strip())
            script.write_text(body, encoding="utf-8")
            command = ["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", str(script)]
        else:
            command = ["bash", "-e", "-c", "\n".join(lines)]
        started = time.monotonic()
        # The guide's own environment, not the one this script runs in.
        environment = {k: v for k, v in os.environ.items() if k not in ("VIRTUAL_ENV", "PYTHONHOME")}
        result = subprocess.run(
            command,
            cwd=self.work,
            env=environment,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            encoding="utf-8",
            errors="replace",
            timeout=1800,
        )
        print(result.stdout, end="")
        print(f"[{time.monotonic() - started:.0f} s, exit {result.returncode}]", flush=True)
        if result.returncode != 0:
            raise SystemExit(f"this step of the guide failed:\n{code}")
        return result.stdout

    def bash(self, code: str) -> None:
        for old, new in READER.items():
            code = code.replace(old, new)
        if WINDOWS:
            code = re.sub(r"^curl ", "curl.exe ", code, flags=re.MULTILINE)
        if RECORD in code:
            code = replace_once(code, RECORD, f"{RECORD} --record reach.rne-recording")
        output = self.shell(code)

        for picture in re.findall(r" -o (\S+\.png)", code):
            if not (self.work / picture).read_bytes().startswith(b"\x89PNG\r\n\x1a\n"):
                raise SystemExit(f"{picture} is not a PNG")
        if "/train.py" in code or "train.py " in code:
            reached = re.search(r"after training: +(\d+)% of goals", output)
            if not reached or int(reached[1]) < 90:
                raise SystemExit("the guide promises at least 90% of goals reached")

    def controller(self, table: str) -> None:
        """Replaces `[controller]` up to `[output]` in the run file."""
        if WINDOWS:
            table = replace_once(table, "libmy_controller.so", "my_controller.dll")
        elif sys.platform == "darwin":
            table = replace_once(table, "libmy_controller.so", "libmy_controller.dylib")
        path = self.work / "my_sim" / "demo.rne.run.toml"
        run = path.read_text(encoding="utf-8")
        start, end = run.index("[controller]"), run.index("[output]")
        path.write_text(f"{run[:start]}{table}\n{run[end:]}", encoding="utf-8")

    def follow(self, guide: str) -> None:
        installed = False
        for heading, language, code in blocks(guide):
            if heading == "From source" or "pip install ./" in code:
                continue
            if heading == "1. Install":
                if (language == "powershell") != WINDOWS:
                    continue
                self.shell(code)
                self.activate = next(line for line in code.splitlines() if "ctivate" in line)
                installed = True
            elif language == "bash":
                self.bash(code)
            elif language == "toml":
                self.controller(code)
            elif language == "python":
                (self.work / "guide.py").write_text(code, encoding="utf-8")
                self.shell("python guide.py")
            else:
                raise SystemExit(f"unknown block under {heading!r}:\n{code}")
        if not installed:
            raise SystemExit("the guide has no install block for this system")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--work", type=Path, help="work here and keep the files")
    arguments = parser.parse_args()

    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as temporary:
        work = (arguments.work or Path(temporary) / "work").resolve()
        work.mkdir(parents=True, exist_ok=True)
        if any(work.iterdir()):
            raise SystemExit(f"{work} is not empty")
        for name in REPOSITORY_FILES:
            shutil.copytree(REPOSITORY / name, work / name)
        Reader(work).follow(GUIDE.read_text(encoding="utf-8"))
    print(f"\nthe guide works on {sys.platform}")


if __name__ == "__main__":
    main()
