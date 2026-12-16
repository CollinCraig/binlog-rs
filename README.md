# binlog-rs

[![CI](https://github.com/CollinCraig/binlog-rs/actions/workflows/ci.yml/badge.svg)](https://github.com/CollinCraig/binlog-rs/actions/workflows/ci.yml)
[![MSRV 1.85](https://img.shields.io/badge/MSRV-1.85-blue)](https://github.com/CollinCraig/binlog-rs/blob/main/Cargo.toml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue)](https://github.com/CollinCraig/binlog-rs/blob/main/LICENSE)

`binlog` grades an ArduPilot DataFlash (`.bin`) log for vibration, EKF,
battery and flight triage in one pass, compares two flights, and exports
message types to CSV or JSON Lines, with exit codes made for CI. It is a
single binary with no Python or GUI runtime, built on `binlog-core`, a
zero-copy Rust parser with no dependencies and no unsafe code.

![binlog health and binlog diff on the bundled SITL logs, and binlog-rs against pymavlink on a 100 MB log](https://raw.githubusercontent.com/CollinCraig/binlog-rs/main/docs/assets/binlog-preview.png)

[Quickstart](#quickstart) | [Commands](#commands) | [Benchmark](#benchmark) | [Library](#library) | [Full reference](docs/REFERENCE.md)

**Status and limits:** Tests use synthetic logs and the two ArduCopter SITL
logs in `examples/logs/`. The project has not been tested on logs from real
aircraft yet. CI builds and tests on `aarch64-unknown-linux-gnu`, but
performance has not been measured on ARM. Triage flags anomalies; it does not
prove cause or flight safety.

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
with two lane switches and three new errors (`EKFCHECK`, `FAILSAFE_EKFINAV`,
`EKF_PRIMARY`). The two logs come from different firmware versions, so the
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

## Benchmark

On a 100.5 MB DataFlash log (2,172,429 records), median of 5 runs after one
warm-up:

| Task | binlog-rs | pymavlink 2.4.50 | Speedup |
|---|---|---|---|
| Decode every record, in process (`binlog-core` preloaded buffer vs `DFReader` open + index + `recv_msg`) | `binlog-core`: 125.4 ms, 801.6 MB/s | `DFReader` `recv_msg` loop: 14,775.9 ms, 6.8 MB/s | 118x |
| Export `IMU` to CSV (660,986 rows), process to process | `binlog export`: 461.1 ms, 218.1 MB/s | `mavlogdump.py`: 25,023.4 ms, 4.0 MB/s | 54.3x |

Machine: AMD Ryzen 9 5900X (12 cores), Windows 11 (10.0.26300), rustc
1.100.1, Python 3.12.13. Both parsers count the same records for every
message type. The log is the bundled SITL hover repeated to 100 MB.

The in-process row is not like for like: `binlog-core` decodes every field
from a preloaded buffer, while each `pymavlink` run opens, memory-maps and
indexes the file inside the timed loop, and `DFReader` defers some field
conversions until accessed. For an apples-to-apples comparison that includes
process start-up and reading from disk on both sides, use the
process-to-process export row (`54.3x`). Commands, the full table, peak
memory and the method are under [Benchmarks](docs/REFERENCE.md#benchmarks).

## How it is built

* **Zero-copy parser:** `binlog-core` walks `&[u8]` without per-record heap
  allocation, borrowing payloads from the input slice and layouts from the
  reader.
* **Safe and self-contained:** `#![forbid(unsafe_code)]` is set across the
  workspace. `binlog-core` has zero external dependencies; the CLI crate
  (`binlog-rs`) depends on `binlog-core` plus `serde` and `serde_json` as its
  only direct external dependencies.
* **Crash tolerant:** Truncated tails, mid-file garbage, unknown message types,
  and malformed `FMT` records are handled by resynchronizing rather than
  panicking (covered by recovery and randomized-input tests), with exact byte
  accounting in `ParseStats`.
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
  Triage flags anomalies without proving cause or flight safety.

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
| [Verification](docs/REFERENCE.md#verification) | The test suite, eleven property tests, the v0.1.0 cross-check against `pymavlink` |
| [Benchmarks](docs/REFERENCE.md#benchmarks) | Full tables, method, earlier v0.1.0 timings |
| [Development and releases](docs/REFERENCE.md#development) | CI checks and the release workflow |

CI runs `cargo fmt --all --check`, `cargo clippy --workspace --all-targets -- -D warnings`,
`cargo test --workspace` and `cargo build --release` on Ubuntu, and the tests
again on Rust 1.85 and on `aarch64-unknown-linux-gnu`. Changes are listed in
[CHANGELOG.md](CHANGELOG.md).

## License

MIT. See [LICENSE](LICENSE).
