#!/usr/bin/env python3
"""Fail when a release bundle needs a newer glibc than the supported Linux floor.

    python release/glibc_ceiling.py --max 2.35 artifacts/release/rne-0.4.2-x86_64-unknown-linux-gnu

Every ELF file under the given paths is checked, including shared libraries inside
wheels (.whl files are zip archives). An ELF file records the glibc symbol versions
it needs as strings such as ``GLIBC_2.35``; the highest one is the oldest glibc the
file can load on. A bundle built on a runner with a newer glibc picks up newer
versions silently, which made v0.4.1 unusable on Ubuntu 22.04 and 24.04.
"""
import argparse
import re
import sys
import zipfile
from pathlib import Path

ELF_MAGIC = b"\x7fELF"
VERSION = re.compile(rb"GLIBC_(\d+)\.(\d+)(?:\.(\d+))?")


def required_glibc(data):
    """Highest GLIBC_x.y[.z] symbol version named in an ELF image, or None."""
    if not data.startswith(ELF_MAGIC):
        return None
    versions = [tuple(int(part or 0) for part in match.groups()) for match in VERSION.finditer(data)]
    return max(versions, default=None)


def elf_images(path):
    """Yield (name, bytes) for every ELF file under path, looking inside wheels."""
    files = [path] if path.is_file() else sorted(p for p in path.rglob("*") if p.is_file())
    for file in files:
        if file.suffix == ".whl":
            with zipfile.ZipFile(file) as wheel:
                for member in sorted(wheel.namelist()):
                    data = wheel.read(member)
                    if data.startswith(ELF_MAGIC):
                        yield f"{file}!{member}", data
        else:
            with file.open("rb") as handle:
                if handle.read(4) != ELF_MAGIC:
                    continue
            yield str(file), file.read_bytes()


def check(paths, ceiling):
    """Return a list of (name, version) for ELF files that need more than the ceiling."""
    failures, checked = [], 0
    for path in paths:
        for name, data in elf_images(path):
            checked += 1
            version = required_glibc(data)
            if version is not None and version > ceiling:
                failures.append((name, version))
    return failures, checked


def parse_version(text):
    parts = tuple(int(part) for part in text.split("."))
    if not 2 <= len(parts) <= 3:
        raise argparse.ArgumentTypeError(f"expected a version such as 2.35, got {text!r}")
    return parts + (0,) * (3 - len(parts))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--max", type=parse_version, required=True, help="newest glibc the bundle may need")
    parser.add_argument("paths", type=Path, nargs="+")
    args = parser.parse_args(argv)
    failures, checked = check(args.paths, args.max)
    show = lambda version: ".".join(map(str, version)).removesuffix(".0")
    if not checked:
        print("no ELF files found", file=sys.stderr)
        return 1
    for name, version in failures:
        print(f"{name}: needs GLIBC {show(version)} (> {show(args.max)})", file=sys.stderr)
    if failures:
        return 1
    print(f"{checked} ELF files need at most GLIBC {show(args.max)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
