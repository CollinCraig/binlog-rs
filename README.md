# Rust Flight Log Parser (binlog-rs)

[![CI](https://github.com/CollinCraig/binlog-rs/actions/workflows/ci.yml/badge.svg)](https://github.com/CollinCraig/binlog-rs/actions/workflows/ci.yml)
[![MSRV 1.85](https://img.shields.io/badge/MSRV-1.85-blue)](https://github.com/CollinCraig/binlog-rs/blob/main/Cargo.toml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue)](https://github.com/CollinCraig/binlog-rs/blob/main/LICENSE)

`binlog` grades an ArduPilot DataFlash (`.bin`) log for vibration, EKF,
battery and flight triage in one pass, compares two flights, and exports
message types to CSV or JSON Lines, with exit codes made for CI. It is a
single binary with no Python or GUI runtime, built on `binlog-core`, a
zero-copy Rust parser with no dependencies and no unsafe code.

![binlog health and binlog diff on the bundled SITL logs, and binlog summary on a copy of the hover log cut mid-record](https://raw.githubusercontent.com/CollinCraig/binlog-rs/main/docs/assets/binlog-preview.png)

[Quickstart](#quickstart) | [Commands](#commands) | [Compared with pymavlink](#compared-with-pymavlink) | [Library](#library) | [Full reference](docs/REFERENCE.md)

Tested on synthetic logs and the two ArduCopter SITL logs in `examples/logs/`.
See [Limits](#limits) for what that covers.

## Quickstart

**Prebuilt binaries.** Each [GitHub Release](https://github.com/CollinCraig/binlog-rs/releases)
has archives for Linux x86_64 and aarch64 (static musl builds), macOS on
Apple silicon and Windows x86_64, with a `SHA256SUMS.txt`. The current
release, v0.2.0, predates `binlog diff`; install from Git to get it.

```sh
curl -LO https://github.com/CollinCraig/binlog-rs/releases/latest/download/binlog-x86_64-unknown-linux-musl.tar.gz
curl -LO https://github.com/CollinCraig/binlog-rs/releases/latest/download/SHA256SUMS.txt
sha256sum --check --ignore-missing SHA256SUMS.txt
tar xzf binlog-x86_64-unknown-linux-musl.tar.gz
./binlog --version
```

**From Git** (Rust 1.85 or newer):

```sh
cargo install --git https://github.com/CollinCraig/binlog-rs --bin binlog
```

**From crates.io:** the CLI crate is `binlog-rs` and the parser is
`binlog-core`. Neither is published yet; once they are, the commands are
`cargo install binlog-rs` and `cargo add binlog-core`.

**Try it on the bundled logs.** `examples/logs/` holds two ArduCopter SITL
flights: `sitl_hover.bin` (V4.8.0-dev, a GUIDED hover and landing) and
`sitl_hover_gps_dropout.bin` (V4.7.2, the same kind of hover with the
simulated GPS switched off from 52.1 s to 60.0 s, which trips an EKF
failsafe):

```sh
git clone https://github.com/CollinCraig/binlog-rs
cd binlog-rs
binlog summary examples/logs/sitl_hover.bin
binlog health examples/logs/sitl_hover.bin
binlog diff examples/logs/sitl_hover.bin examples/logs/sitl_hover_gps_dropout.bin
binlog export examples/logs/sitl_hover.bin --type BAT --format csv --output bat.csv
```

`binlog diff` exits `3` here: the EKF verdict goes from `pass` to `warn`,
with two lane switches and new errors from three subsystems (`EKFCHECK`,
`FAILSAFE_EKFINAV`, `EKF_PRIMARY`). The two logs come from different firmware versions, so the
parameter list differs as well; `diff` notes the firmware change.

## Commands

| Command | What you get |
|---|---|
| `binlog summary` | File size, parse and recovery statistics, record counts per message type, flight duration, mode transitions, errors, events, and parameters. |
| `binlog health` | Vibration (with a Welch FFT spectrum), EKF, battery, and flight-triage checks in one pass. Every check is graded `no_data`, `pass`, `warn`, or `fail`. |
| `binlog diff` | The `summary` and `health` analyses on two logs, side by side. A worse subsystem verdict, a graded metric past its allowance, or an error that occurs more often is a regression. |
| `binlog export` | One message type to CSV, or any number of types to JSON Lines in log order. |

```text
binlog summary <file.bin> [--json]
binlog health  <file.bin> [--battery <profile>] [--cells <N>] [--json] [--strict]
binlog diff    <baseline.bin> <candidate.bin> [--tolerance <PCT>]
               [--battery <profile>] [--cells <N>] [--json]
binlog export  <file.bin> --type <TYPE[,TYPE...]> --format <csv|jsonl> [--output <path>]
binlog --help | --version
```

Options accept both `--flag value` and `--flag=value`. `summary --json`,
`health --json` and `diff --json` each print one JSON object with
`schema_version: 1`.

Exit codes:

* `0`: success (including `pass` and `no_data` in `--strict` mode)
* `1`: input or output error
* `2`: invalid command line
* `3`: `combined` verdict (`overall` plus `triage`) is `warn` or `fail` when
  `--strict` is set
* `3`: `diff` found a regression (`diff` exits `0` when there is none)

Missing telemetry (`no_data`) and parse damage do not trigger exit `3` on
their own.

Before you wire it into CI:

* `overall` is the worst across the three core subsystems (`vibration`,
  `ekf`, `battery`). `combined` is the worst across `overall` and the four
  `triage` indicators (`compass`, `timeline`, `voltage_dips`, `saturation`),
  and is the verdict graded by `--strict`. `diff` compares the core
  subsystems; the `triage` checks and the `combined` verdict are not part of
  the comparison.
* Vibration (`30`/`60` m/s/s) and the EKF `1.0` rejection boundary follow
  ArduPilot documentation; the `0.5` EKF warning threshold and default battery
  and triage limits are author heuristics untuned across real hardware packs or
  airframes. If an airframe needs custom limits, inspect `--json` in CI.
* Without `--cells`, the cell count is detected from the highest pack
  voltage. A partially charged pack is ambiguous (21.0 V fits both a full 5S
  pack and a low 6S pack) and shifts every per-cell limit, so pass `--cells`
  explicitly in CI.

Every option, the thresholds and sample output are in the
[command reference](docs/REFERENCE.md#command-line) and
[health checks](docs/REFERENCE.md#health-checks).

## Compared with pymavlink

`pymavlink` (`DFReader`) is the reference DataFlash parser, so it is what
`binlog` is checked against:

* **Record counts:** `benchmarks/compare_pymavlink.py` builds a 100 MB log from
  the bundled hover, and both parsers must count the same records for every
  message type, or the run stops without a result.
* **Field values:** during v0.1.0, every field of one ArduCopter SITL log was
  compared value by value with no mismatches. That is one log from one
  simulator; real-aircraft logs and the four format characters that log
  didn't use are covered only by synthetic tests.
* **Speed:** the fair comparison is process to process (`binlog export`
  against `mavlogdump.py`), because it includes start-up and disk reads on
  both sides. The in-process comparison is not like for like: `binlog-core`
  decodes from a preloaded buffer, while each `pymavlink` run opens and
  indexes the file inside the timed loop and defers some field conversions.

Timings, machine details and the full table are in
[docs/BENCHMARKS.md](docs/BENCHMARKS.md).

## How it is built

* **Zero-copy parser:** `binlog-core` walks `&[u8]` without per-record heap
  allocation, borrowing payloads from the input slice and layouts from the
  reader.
* **Safe and self-contained:** `#![forbid(unsafe_code)]` is set across the
  workspace. `binlog-core` has zero external dependencies; the CLI crate
  (`binlog-rs`) depends on `binlog-core` plus `serde` and `serde_json` as its
  only direct external dependencies.
* **Truncated and damaged logs:** A log cut mid-write loses only the cut
  record, which is reported as truncated tail bytes rather than decoded from
  partial data. Mid-file garbage, unknown message types and malformed `FMT`
  records are skipped by resynchronizing rather than panicking. Every byte is
  accounted for in `ParseStats` as parsed, skipped or truncated, and recovery
  and property tests check that on logs cut at every byte offset.
* **Whole file in memory:** Logs are read into memory without memory mapping,
  so peak RAM is roughly the log file size plus any series collected by
  `binlog health`. That is comfortable for tens-of-megabytes flight logs on a
  multi-gigabyte companion computer, but not intended for multi-gigabyte logs
  on low-RAM boards.

## Library

```toml
[dependencies]
binlog-core = { git = "https://github.com/CollinCraig/binlog-rs" }
```

```rust
use binlog_core::Reader;

fn main() -> std::io::Result<()> {
    let data = std::fs::read("flight.bin")?;
    let mut reader = Reader::new(&data);
    while let Some(record) = reader.next_record() {
        if record.name() == "BAT" {
            if let Some(volt) = record.get("Volt").and_then(|v| v.as_f64()) {
                println!("{volt:.2} V");
            }
        }
    }
    let stats = reader.stats();
    println!("{} records, {} bytes skipped", stats.records_parsed, stats.resync_bytes_skipped);
    Ok(())
}
```

`Reader::next_record` is a lending iterator: each `Record` borrows the reader
until the next call, avoiding reference counting and per-record allocation.
Indexed accessors for hot loops and `FMTU`/`UNIT`/`MULT` metadata are in the
[library reference](docs/REFERENCE.md#library).

## Why this exists (and prior art)

* For interactive plotting, use [MAVExplorer](https://ardupilot.org/mavproxy/docs/analysis/mavexp.html)
  or [UAV Log Viewer](https://ardupilot.org/planner/docs/common-uavlogviewer.html), which also offers 3D flight replay.
* For full DataFlash format coverage in Python, use the official [pymavlink](https://github.com/ArduPilot/pymavlink/blob/master/DFReader.py) library (`DFReader`).
* For fast Rust indexing, `FMTU`/`UNIT`/`MULT` metadata, Parquet export, or Python and C bindings, see [Poholos/dflog](https://github.com/Poholos/dflog).
* For Foxglove MCAP conversion, use [arducap](https://github.com/swarmis-us/arducap).
* Pick `binlog-rs` when you want built-in pass/warn/fail flight health and
  triage verdicts with CI exit codes in a standalone binary (no unsafe code in
  this workspace's crates, and zero external dependencies in the parser crate).

## Limits

- Tested on synthetic logs and the two SITL logs in `examples/logs/`, not yet
  on logs from real aircraft.
- Field values were checked against `pymavlink` on one simulated log that is
  not in the repository, so that check can't be rerun from a clone.
- CI builds and tests on `aarch64-unknown-linux-gnu`; performance has not been
  measured on ARM yet.
- Triage flags anomalies. It points you at where to look, not at the cause.

## Reference

Everything else lives in [docs/REFERENCE.md](docs/REFERENCE.md):

| Section | What is there |
|---|---|
| [Build from source](docs/REFERENCE.md#build) | Workspace crates, MSRV, a basic workflow on your own logs |
| [Command line](docs/REFERENCE.md#command-line) | Every option, sample output, the `diff` regression rules and noise floors, export formats and CSV safety |
| [Health checks](docs/REFERENCE.md#health-checks) | Triage indicators, vibration and FFT method, EKF and battery thresholds |
| [JSON output](docs/REFERENCE.md#json-output) | Schemas for `summary`, `health` and `diff`, notes for consumers, calling it from Python |
| [Architecture](docs/REFERENCE.md#architecture) | Framing, recovery counters, handling of untrusted logs |
| [Format specifiers](docs/REFERENCE.md#format-specifiers) | All 21 format characters with widths and scaling |
| [Verification](docs/REFERENCE.md#verification) | The test suite, the property tests, the v0.1.0 cross-check against `pymavlink` |
| [Benchmarks](docs/REFERENCE.md#benchmarks) | Full tables, method, earlier v0.1.0 timings (headline numbers in [docs/BENCHMARKS.md](docs/BENCHMARKS.md)) |
| [Development and releases](docs/REFERENCE.md#development) | CI checks and the release workflow |

CI runs `cargo fmt --all --check`, `cargo clippy --workspace --all-targets -- -D warnings`,
`cargo test --workspace`, `cargo build --release` and `cargo doc` on Ubuntu,
and the tests again on Rust 1.85, on Windows, on macOS and on
`aarch64-unknown-linux-gnu`. Changes are listed in
[CHANGELOG.md](CHANGELOG.md).

## License

MIT. See [LICENSE](LICENSE).
