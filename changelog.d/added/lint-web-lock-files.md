- `xtask ci-lint` fails when the `Cargo.lock` of a browser crate under `web/` is
  out of date, and names the command that updates it. Such a file used to be
  noticed only when the Pages deployment stopped.
