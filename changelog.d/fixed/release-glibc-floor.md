- The Linux release bundle and wheel are built on Ubuntu 22.04 again, and the wheel is
  tagged `manylinux_2_35`. Built on `ubuntu-latest`, v0.4.1's binaries and wheel needed
  glibc 2.43 and failed to load on Ubuntu 22.04 and 24.04. `release/glibc_ceiling.py`
  (run by the release workflow, tested by `release/test_glibc_ceiling.py`) fails the
  release when any ELF file in the bundle or a wheel needs a glibc newer than 2.35.
