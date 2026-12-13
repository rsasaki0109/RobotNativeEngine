#!/usr/bin/env python3
"""Tests for the release glibc ceiling check."""

from __future__ import annotations

import tempfile
import unittest
import zipfile
from pathlib import Path

import glibc_ceiling as ceiling


def fake_elf(*versions: str) -> bytes:
    # A real ELF file lists the glibc versions it needs as plain strings in .gnu.version_r.
    return ceiling.ELF_MAGIC + b"\x02\x01\x01" + b"\0".join(v.encode() for v in versions) + b"\0"


class GlibcCeilingTests(unittest.TestCase):
    def test_highest_version_wins_and_non_elf_is_ignored(self) -> None:
        self.assertEqual(ceiling.required_glibc(fake_elf("GLIBC_2.2.5", "GLIBC_2.35", "GLIBC_2.17")), (2, 35, 0))
        self.assertIsNone(ceiling.required_glibc(b"#!/bin/sh\nGLIBC_2.43\n"))
        self.assertIsNone(ceiling.required_glibc(fake_elf("GLIBC_PRIVATE")))

    def test_bundle_and_wheel_members_are_checked(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "bin").mkdir()
            (root / "bin" / "ok").write_bytes(fake_elf("GLIBC_2.34"))
            (root / "README.md").write_text("mentions GLIBC_2.99 but is not an ELF file\n")
            with zipfile.ZipFile(root / "rne_py-0.0.0-cp39-abi3-linux_x86_64.whl", "w") as wheel:
                wheel.writestr("rne_py/__init__.py", "")
                wheel.writestr("rne_py/rne_py.abi3.so", fake_elf("GLIBC_2.43"))
            failures, checked = ceiling.check([root], (2, 35, 0))
            self.assertEqual(checked, 2)
            self.assertEqual(len(failures), 1)
            self.assertTrue(failures[0][0].endswith("!rne_py/rne_py.abi3.so"))
            self.assertEqual(failures[0][1], (2, 43, 0))
            self.assertEqual(ceiling.main(["--max", "2.43", str(root)]), 0)
            self.assertEqual(ceiling.main(["--max", "2.35", str(root)]), 1)

    def test_empty_input_fails_closed(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            self.assertEqual(ceiling.main(["--max", "2.35", directory]), 1)


if __name__ == "__main__":
    unittest.main()
