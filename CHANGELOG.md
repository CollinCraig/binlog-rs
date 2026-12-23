# Changelog

All notable changes to this project are listed here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and versions follow
[Semantic Versioning](https://semver.org/). The release workflow uses the
section of a version as the notes of its GitHub Release.

## [Unreleased]

### Added

- `binlog diff <baseline.bin> <candidate.bin>` compares two flights: core
  subsystem verdicts, vibration levels and spectrum peaks, EKF innovation
  peaks, battery resistance and sag, error, mode and event counts, and
  parameter changes. It exits 3 on a regression, and its JSON is the same
  bytes on every run.
- Two ArduCopter SITL logs in `examples/logs/`: a GUIDED hover on
  V4.8.0-dev, and a hover on V4.7.2 with the simulated GPS switched off for
  8 s (`SIM_GPS1_ENABLE` 0 from 52.1 s to 60.0 s), so every command can be
  tried on a real log right after cloning.
- `benchmarks/compare_pymavlink.py`: a reproducible timing of binlog
  against pymavlink 2.4.50 on a 100 MB log built from the tracked SITL
  flight, with the results in `benchmarks/pymavlink-100mb.json`.
- `--all-fields` and `--json` options for the `throughput` example.
- Eleven property tests (proptest) for the parser and every command.
- Integration tests that run `summary`, `health`, `diff` and `export` on the
  two sample logs (`crates/binlog-cli/tests/sample_logs.rs`).
- CI on Rust 1.85, the minimum supported version, and on
  `aarch64-unknown-linux-gnu` (Raspberry Pi 5) on an arm64 runner.
- crates.io metadata for `binlog-core` and `binlog-rs`, a `LICENSE` file in
  each crate, and `include` lists that keep the packages to sources and
  tests.
- Release workflow: a manual run builds and tests all four targets without
  creating a release; tagged runs check formatting, Clippy, the tag against
  the crate versions and `cargo package`, strip the binaries, link the
  Windows C runtime statically, add `README.md` to each archive, take the
  release notes from this file, and can publish both crates to crates.io
  (off until the repository variable `CRATES_PUBLISH` is `true`). A tag
  that already has a release fails instead of replacing its files, and all
  actions are pinned to full commit SHAs.
- A preview image of real `binlog` output and the benchmark at the top of
  the README, rendered by `docs/assets/render_preview.py`.

### Changed

- The README is now a short landing page. The command, health threshold,
  JSON, architecture, format specifier, verification and benchmark reference
  moved to `docs/REFERENCE.md`.
- The command line crate is now named `binlog-rs` (it was `binlog-cli`).
  The binary is still `binlog` and the library is still `binlog_cli`.
  Install it with
  `cargo install --git https://github.com/CollinCraig/binlog-rs --bin binlog`.
- `serde`, `serde_core` and `serde_derive` 1.0.229 in `Cargo.lock` were
  yanked; they are now 1.0.230.
- Text reports print log text and paths through one sanitizer, so control
  characters and bidirectional overrides show as visible escapes.
- CSV text cells that a spreadsheet would run as a formula get a leading
  `'`. JSON Lines keeps every string exact. `ExportOptions::raw_text` turns
  the guard off for library callers.
- Event lists in `summary` and the triage timeline list at most 10,000
  entries per kind; the rest are counted (`unlisted`, `events_unlisted`)
  and still graded. `diff` counts every `MODE`, `ERR` and `EV` record.

### Fixed

- A crafted spectrum made the peak search quadratic (a 24 MB log took
  76.7 s in `health`; it now takes 0.34 s). The FFT window is capped at
  65,536 points.
- Millions of tiny `ERR` or `XKF4` records took memory many times the file
  size.
- A clip counter at `u64::MAX` plus another IMU's clips wrapped to 0 and
  turned a failing log into a pass.
- One NaN or infinite accelerometer sample turned the AC RMS of its axis
  into NaN, which graded as a pass. NaN limits now grade as `no_data`.
- A string cut by the autopilot in the middle of a UTF-8 character decoded
  as bytes; its valid part is now returned.
- `UNIT` and `MULT` ids outside the byte range overwrote unrelated entries.
- A NaN in `CurrTot` or `Curr` read as zero in the battery check.
- `MODE`, `ERR` and `EV` records without a time column were stamped 0.
- CSV rows of a message type redefined with other columns were written
  under the first header. They are now left out and counted on standard
  error.
- An EKF ratio of 327.68 or more wraps to a negative number in the log and
  passed `health`. It is now unwrapped and fails.
- A clip counter that starts again (joined logs, a damaged record) hid the
  clips counted before. The rises are now added up.
- One bad current sample could halve the battery resistance and turn a
  failing pack into a pass. With only two estimates the higher one is graded,
  so a noisy pack can read a higher resistance than before.
- The CPU failsafe (`ERR` subsystem 19, code 1) was named
  `FAILED_TO_INITIALISE` and graded as a warning. It is now a failsafe.
- `health` passed vibration when every `VIBE` level was NaN. It now reports
  `no_data`.
- EKF ratios that were NaN in every record were reported as `0`, and `diff`
  compared that zero as a measurement. They are now `null` in the JSON, `n/a`
  in the text and `not_comparable` in `diff`. In the library, the fields of
  `Ratios` are now `Option<RatioStats>`.

## [0.2.0] - 2026-12-12

### Added

- Four flight triage checks in `binlog health`: compass and current
  correlation, an `ERR`/`EV`/EKF lane timeline, consecutive voltage dips,
  and copter `RCOU` saturation, with `reasons` and `thresholds` in JSON.
- `--strict` and the `combined` verdict: `binlog health --strict` exits 3
  when `combined` is `warn` or `fail`.
- `Reader::field_metadata` in `binlog-core`.
- A release workflow that builds four archives with `SHA256SUMS.txt` and
  creates a draft GitHub Release.

### Fixed

- `binlog export --output` refuses to overwrite its input log.

## [0.1.0] - 2026-12-08

### Added

- `binlog-core`: a zero-copy DataFlash parser with no dependencies,
  resynchronization after damage, and exact byte accounting.
- `binlog summary`, `binlog health` (vibration with a Welch FFT, EKF,
  battery) and `binlog export` (CSV and JSON Lines).

[Unreleased]: https://github.com/CollinCraig/binlog-rs/compare/v0.2.0...HEAD
[0.2.0]: https://github.com/CollinCraig/binlog-rs/compare/v0.1.0...v0.2.0
[0.1.0]: https://github.com/CollinCraig/binlog-rs/releases/tag/v0.1.0
