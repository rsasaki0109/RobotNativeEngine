#!/usr/bin/env python3
"""Smoke test of the `rne-asset` command that a PyPI wheel of `rne_py` installs.

Run it with the Python of the environment the wheel is installed in. Wheels in the
release bundles and source installs have no command, so this is not for those.
"""

from __future__ import annotations

import os
import subprocess
import sys
import sysconfig
import tempfile
from importlib import metadata
from pathlib import Path

import rne_py


def main() -> None:
    name = "rne-asset.exe" if os.name == "nt" else "rne-asset"
    command = Path(sysconfig.get_path("scripts")) / name
    if not command.is_file():
        raise SystemExit(f"the wheel did not install {command}")

    with tempfile.TemporaryDirectory() as directory:

        def run(*arguments: str) -> str:
            result = subprocess.run(
                [str(command), *arguments],
                cwd=directory,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                encoding="utf-8",
                errors="replace",
                timeout=300,
            )
            if result.returncode != 0:
                raise SystemExit(
                    f"rne-asset {' '.join(arguments)} failed "
                    f"({result.returncode}):\n{result.stdout}"
                )
            return result.stdout

        version = run("--version").strip()
        if version != f"rne-asset {metadata.version('rne_py')}":
            raise SystemExit(f"unexpected command version: {version}")

        # The first steps of docs/GETTING_STARTED.md.
        run("new", "my_sim")
        run("run", "my_sim/demo.rne.run.toml")
        run("preview", "my_sim/demo.rne.run.toml", "-o", "starter.png")
        picture = (Path(directory) / "starter.png").read_bytes()
        if not picture.startswith(b"\x89PNG\r\n\x1a\n"):
            raise SystemExit("preview did not write a PNG")

        sim = rne_py.SceneSim(str(Path(directory) / "my_sim" / "main.rne.scene.toml"))
        wheels = {"left_wheel_joint": 8.0, "right_wheel_joint": 6.0}
        sim.step(velocities=wheels, steps=240)
        if min(sim.joint_positions) < 1.0:
            raise SystemExit(f"the starter robot did not drive: {sim.joint_positions}")

    print(f"{version} from the wheel smoke passed on {sys.platform}")


if __name__ == "__main__":
    main()
