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

On a 100.5 MB DataFlash log (2,172,429 records), median of 5 runs after one
warm-up:

| Task | binlog-rs | pymavlink 2.4.50 | Speedup |
|---|---|---|---|
| Decode every record, in process (`binlog-core` preloaded buffer vs `DFReader` open + index + `recv_msg`) | `binlog-core`: 125.4 ms, 801.6 MB/s | `DFReader` `recv_msg` loop: 14,775.9 ms, 6.8 MB/s | 118x |
| Export `IMU` to CSV (660,986 rows), process to process | `binlog export`: 461.1 ms, 218.1 MB/s | `mavlogdump.py`: 25,023.4 ms, 4.0 MB/s | 54.3x |

Machine: AMD Ryzen 9 5900X (12 cores), Windows 11 (10.0.26300), rustc
1.100.1, Python 3.12.13. Both parsers count the same records for every
message type. The log is the bundled SITL hover repeated to 100 MB. Commands,
the full table and peak memory are under [Benchmarks](#benchmarks).

**Status and limits:** Tests use synthetic logs and the two ArduCopter SITL
logs in `examples/logs/`. The project has not been tested on logs from real
aircraft yet. CI builds and tests on `aarch64-unknown-linux-gnu`, but
performance has not been measured on ARM. Triage flags anomalies; it does not
prove cause or flight safety.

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

## Contents

* [Quickstart](#quickstart)
* [Build from source](#build)
* [Command line](#command-line)
* [Health checks](#health-checks)
* [JSON output](#json-output)
* [Library](#library)
* [Architecture](#architecture)
* [Format specifiers](#format-specifiers)
* [Verification](#verification)
* [Benchmarks](#benchmarks)
* [Development and releases](#development)
* [License](#license)

<a id="build"></a>

## Build from source

```sh
cargo build --release
# binary: target/release/binlog (target/release/binlog.exe on Windows)
cargo test --workspace
```

The minimum supported Rust version is 1.85. CI builds and tests on stable and
on 1.85, for x86_64 and for `aarch64-unknown-linux-gnu` (the Raspberry Pi 5
target, on an arm64 runner).

Basic workflow on your own DataFlash logs (examples assume an installed
`binlog` on `PATH`, or run `./target/release/binlog` from a local build):

```sh
binlog summary flight.bin
binlog health flight.bin --battery lipo --cells 3
binlog health flight_4s.bin --battery lipo --cells 4 --strict --json
binlog export flight.bin --type BAT --format csv --output bat.csv
```

For example, on a minimal synthetic log with two consecutive `BAT` records at
`TimeUS` `0` and `100000` us dropping from 16.0 V to 14.4 V, `binlog health
flight_4s.bin --battery lipo --cells 4 --strict` prints this summary excerpt
(`Overall: NO_DATA` because battery health requires at least 10 valid samples)
and exits `3`:

```text
Compass/current: NO_DATA   Timeline: NO_DATA   Voltage dips: WARN   PWM saturation: NO_DATA
Overall:   NO_DATA
Combined:  WARN
  ! voltage_dips: 10.00% dip_time_us=100000
```

The workspace has two crates:

| Crate | Directory | Kind | Dependencies | Purpose |
|---|---|---|---|---|
| `binlog-core` | `crates/binlog-core` | library `binlog_core` | none | DataFlash framing, schema, zero-copy records, recovery |
| `binlog-rs` | `crates/binlog-cli` | binary `binlog`, library `binlog_cli` | `binlog-core`, `serde`, `serde_json` | `summary`, `health`, `diff`, `export` |

## Command line

```text
binlog summary <file.bin> [--json]
binlog health  <file.bin> [--battery <profile>] [--cells <N>] [--json] [--strict]
binlog diff    <baseline.bin> <candidate.bin> [--tolerance <PCT>]
               [--battery <profile>] [--cells <N>] [--json]
binlog export  <file.bin> --type <TYPE[,TYPE...]> --format <csv|jsonl> [--output <path>]
binlog --help | --version
```

Options accept both `--flag value` and `--flag=value`.

Exit codes:

* `0`: success (including `pass` and `no_data` in `--strict` mode)
* `1`: input or output error
* `2`: invalid command line
* `3`: `combined` verdict (`overall` plus `triage`) is `warn` or `fail` when
  `--strict` is set
* `3`: `diff` found a regression (`diff` exits `0` when there is none)

Missing telemetry (`no_data`) and parse damage do not trigger exit `3` on
their own. Note that `parse.clean` is `false` even for a benign power-off
truncated tail; CI scripts that want to catch mid-file corruption should check
`parse.resync_bytes_skipped`, `parse.unknown_type_skips`, and
`parse.invalid_fmt_count` in JSON.

### summary

File size, parse and recovery statistics, record counts per message type,
flight duration, mode transitions, errors, events, and parameters.

The sample outputs in this section come from a simulated ArduCopter SITL flight
(`flight.bin`, excluded from the repository).

```text
$ binlog summary flight.bin
File:      flight.bin
Size:      15179776 bytes (14.48 MiB)
Firmware:  ArduCopter V4.8.0-dev (44d4d68b)
Records:   339980 in 72 message types
Duration:  135.276 s (first to last TimeUS)
Parse:     15179763 bytes parsed, 0 skipped in resync, 13 truncated at the end
           0 unknown type skips, 0 invalid FMT records (truncated)
Params:    1453 PARM records, 1436 unique names

Mode transitions (4):
       0.000 s  GUIDED         ( 4)  GCS_COMMAND (2)
       0.001 s  GUIDED         ( 4)  GCS_COMMAND (2)
      76.191 s  LOITER         ( 5)  GCS_COMMAND (2)
      98.192 s  LAND           ( 9)  GCS_COMMAND (2)

Errors (0):

Events (8):
       0.364 s  AUTO_ARMED (15)
       2.001 s  MOTORS_INTERLOCK_ENABLED (57)
       3.311 s  NOT_LANDED (28)
     ...

Messages:
  name     id      count        bytes
  IMU     166     108222      5843988
  SIM2    252      54110      3192490
  ESC      87      54108      2164320
  ...
```

The parse status is `clean`, `truncated` (only the last record is cut off,
which is normal when power is removed before log close), or `damaged` (bytes
were skipped inside the file).

### health

Runs vibration, EKF, battery, and flight-triage checks in one pass over the
log, printing uppercase triage verdicts, `Overall:`, `Combined:`, and any
triggering triage diagnostic lines (`  ! <reason>`), as shown in
[Quickstart and build](#build).

The full subsystem layout below is a historical v0.1.0 excerpt from the same
simulated 3S ArduCopter SITL log (triage output is not shown because the
excluded SITL log was not re-run with v0.2.0):

```text
$ binlog health flight.bin --battery lipo
File:      flight.bin
Firmware:  ArduCopter V4.8.0-dev (44d4d68b)
Duration:  135.3 s   Records: 339980   Parse: truncated
Overall:   PASS

Vibration: PASS
  VIBE imu 0: peak x/y/z 1.05/1.05/1.95  mean 0.98/0.98/0.98 m/s/s  clips 0
  VIBE imu 1: peak x/y/z 1.05/1.06/1.97  mean 0.98/0.98/0.98 m/s/s  clips 0
  IMU 0: AC RMS x/y/z 0.247/0.112/0.218 m/s/s at 400.0 Hz (54111 samples)
  IMU 1: AC RMS x/y/z 0.249/0.113/0.219 m/s/s at 400.0 Hz (54111 samples)
  FFT IMU 0: 400.0 Hz sample rate, window 1024 (hann), 104 segments, 0.391 Hz per bin
    x peaks: 40.2 Hz (0.3259 m/s/s, PSD 9.031e-2)
    y peaks: 60.4 Hz (0.1432 m/s/s, PSD 1.352e-2), 139.2 Hz (0.0086 m/s/s, PSD 5.890e-5)
    z peaks: 90.6 Hz (0.0569 m/s/s, PSD 2.735e-3), 109.8 Hz (0.0054 m/s/s, PSD 2.493e-5)
    ...

EKF:       PASS
  XKF4 (primary_core, 1353 samples), lane switches 0
    SV velocity      peak 0.040  p95 0.020
    SP position      peak 0.010  p95 0.010
    SH height        peak 0.010  p95 0.000
    SM magnetometer  peak 0.030  p95 0.020
    FS (faults) 0x0  TS (timeouts) 0x30  SS (solution) last 0x1a33f

Battery:   PASS
  BAT instance 0, profile lipo (3 cells, detected)
    voltage start/end 12.60/12.60 V  min/max 12.19/12.60 V  min cell 4.063 V
    current peak 40.3 A  mean 26.9 A  used 1011 mAh
    sag 0.41 V (0.137 V per cell) from 12.60 V at rest (idle_before_takeoff)
    resistance dV/dI 10.0 mOhm (3.3 mOhm per cell, good), autopilot 8.4 mOhm
```

Options:

* `--battery lipo|liion|lipo-4s|liion-4s-21700` selects chemistry limits
  (default `lipo`). `lipo-4s` and `liion-4s-21700` reuse the `lipo` and `liion`
  per-cell limits with the cell count fixed at 4.
* `--cells N` overrides the cell count (CLI accepts `1` to `32`). Without
  `--cells` or a fixed-count profile, auto-detection computes
  `ceil(max_v / 4.25 - 1e-9)` from the highest valid pack voltage (`> 0.5 V`),
  clamped to `1..=64`; logs with fewer than 10 valid battery samples report
  `"verdict": "no_data"` and `"cells": null`. Because a partially charged pack
  is ambiguous (for example, 21.0 V fits both a full 5S pack and a low 6S
  pack) and shifts every per-cell limit, pass `--cells` explicitly in CI.
* `--json` prints the versioned JSON report described in
  [JSON output](#json-output).
* `--strict` prints the report normally and applies exit code `3` (see
  [Command line](#command-line)).

### diff

`diff` runs the `summary` and `health` analyses on two logs and sets the
results side by side. It is made for CI and for the field: fly, change a
tune or a part, fly again, and let the exit code say whether the airframe
got worse.

```text
$ binlog diff baseline.bin candidate.bin
Baseline:  baseline.bin (ArduCopter V4.6.0 (abcdef12), 300.0 s, overall PASS)
Candidate: candidate.bin (ArduCopter V4.6.0 (abcdef12), 300.0 s, overall FAIL)
Result:    REGRESSION (11 found, tolerance 25 %)
  ! vibration verdict: pass -> warn
  ! ekf verdict: pass -> warn
  ! battery verdict: pass -> fail
  ! vibration.max_vibe_ms2: 12 -> 41 m/s/s (+29, +241.67 %; allowed 3)
  ! vibration.max_accel_rms_ms2: 0.5643 -> 1.8339 m/s/s (+1.2696, +224.99 %; allowed 0.2)
  ! vibration.fft.dominant_amp_ms2: 0.8053 -> 2.6171 m/s/s (+1.8118, +225 %; allowed 0.2013)
  ! ekf.sv_peak: 0.25 -> 0.62 ratio (+0.37, +148 %; allowed 0.0625)
  ! battery.ir_per_cell_mohm: 5.5 -> 11.75 mOhm (+6.25, +113.64 %; allowed 1.375)
  ! battery.sag_v_per_cell: 0.289 -> 0.524 V (+0.235, +81.31 %; allowed 0.0722)
  ! battery.min_cell_v: 3.858 -> 3.621 V (-0.237, -6.14 %; allowed 0.15)
  ! error EKFCHECK (16) code 2 BAD_VARIANCE: 0 -> 1 occurrences

Verdicts:
  vibration     pass -> warn     worse
  ekf           pass -> warn     worse
  battery       pass -> fail     worse

Metrics:
  metric                            baseline  candidate      delta   percent  status
  flight.duration_s                 299.9975   299.9975          0         0  unchanged [s]
  vibration.max_vibe_ms2                  12         41        +29   +241.67  regressed [m/s/s]
  ...

Strongest spectrum peak per axis:
  x: 80.0 Hz at 0.8053 m/s/s -> 80.0 Hz at 2.6171 m/s/s
  ...

Parameters: 2 changed, 0 added, 0 removed, 2 unchanged
  ~ ATC_RAT_PIT_P    0.135 -> 0.18
  ~ ATC_RAT_RLL_P    0.135 -> 0.18

$ echo $?
3
```

(The two logs of this example are synthetic.)

A **regression** is one of three things:

1. A subsystem verdict that got worse: `pass` to `warn`, `warn` to `fail`.
2. A graded metric that moved in its bad direction by more than its
   allowance. The allowance is `--tolerance` percent of the baseline value
   (default 25), but never less than the noise floor of the metric.
3. An error (`ERR` record with a non-zero code) that occurs more often in the
   candidate than in the baseline. Code 0 means "error resolved" and never
   counts.

| Metric | Worse when | Noise floor |
|---|---|---|
| `vibration.max_vibe_ms2` | higher | 2 m/s/s |
| `vibration.max_accel_rms_ms2` | higher | 0.2 m/s/s |
| `vibration.clip_count` | higher | any new event |
| `vibration.fft.dominant_amp_ms2` | higher | 0.05 m/s/s |
| `ekf.sv_peak`, `sp_peak`, `sh_peak`, `sm_peak` | higher | 0.05 |
| `ekf.lane_switches` | higher | any new switch |
| `battery.ir_per_cell_mohm` | higher | 0.5 mOhm |
| `battery.sag_v_per_cell` | higher | 0.03 V |
| `battery.min_cell_v` | lower | fixed 0.15 V, no percentage |

Everything else is reported but never fails the comparison: the flight
duration, the frequency of the dominant spectrum peak, peak and mean
current, charge used, mode and event counts, and the parameters that were
changed, added or removed. If a subsystem has data in only one of the logs,
or the firmware differs, the report says so in `notes`.

* `--battery` and `--cells` apply to both logs, as in `health`.
* The report holds no clock time and nothing in random order: the same two
  files give the same bytes on every run.
* A file without a single DataFlash record is an input error (exit code 1),
  not a comparison that passes.
* Both logs are read with the two analyses running on separate threads.

### export

```text
$ binlog export flight.bin --type BAT --format csv | head -3
TimeUS,Inst,Volt,VoltR,Curr,CurrTot,EnrgTot,Temp,Res,RemPct,H,SH
44752925,0,12.6,0,0,0,0,0,0,100,1,0
44852885,0,12.6,0,0,0,0,0,0,100,1,0

$ binlog export flight.bin --type BAT --format jsonl | head -1
{"type":"BAT","TimeUS":44752925,"Inst":0,"Volt":12.6,"VoltR":0,"Curr":0,"CurrTot":0,"EnrgTot":0,"Temp":0,"Res":0,"RemPct":100,"H":1,"SH":0}

$ binlog export flight.bin --type IMU,VIBE --format jsonl --output imu_vibe.jsonl
```

* Output streams through a 256 KiB buffered writer to standard output or to
  `--output`. `--output` refuses to overwrite the input log file (input and
  output must be different files). Distinct existing output files are
  overwritten on Unix and Windows (other targets refuse existing files); on
  Windows, file export also fails if another process holds the input log open
  for writing.
* CSV requires exactly one message type because columns differ per type.
  `--type BAT,VIBE --format csv` exits with code `2`. JSON Lines accepts any
  number of comma-separated types and preserves log order.
* A CSV file has one header row. If the log redefines the message type with
  other columns (two logs joined into one file, or a damaged `FMT` record),
  the records of the other layout are left out and a warning on standard
  error says how many. JSON Lines names every column in every row and keeps
  them all.
* If a requested message type has zero records in the log, `binlog` prints a
  warning to standard error and exits `0`.
* 32-bit floats use shortest round-trip formatting (`12.6`, not
  `12.600000381469727`). Non-finite floats write as `NaN`, `inf`, or `-inf` in
  CSV and `null` in JSON Lines.
* Scaled fields (`c`, `C`, `e`, `E`, `L`) are exported in engineering units,
  matching `pymavlink`.
* `FILE.Data` is a 64-byte binary chunk that may contain NUL bytes. Both
  formats write all 64 bytes as 128 lowercase hex digits; the first `Length`
  bytes of each chunk are valid.
* CSV text cells (string columns and header names, never numeric columns)
  are made safe to open in a spreadsheet, since a log can carry any text.
  Control characters other than tab are written as visible escapes such as
  `\x1b`. A cell that starts with `=`, `+`, `-`, `@`, tab or carriage return,
  which Excel and LibreOffice would evaluate as a formula, gets a leading `'`
  and is quoted: `"'=HYPERLINK(...)"`. `FILE.FileName` paths such as
  `@SYS/uarts.txt` get the prefix too. JSON Lines keeps every string exact
  (in JSON escapes); library callers can turn the CSV guard off with
  `ExportOptions::raw_text`.

## Health checks

Every check produces one of four verdicts: `no_data`, `pass`, `warn`, or
`fail` (ordered by severity). `overall` is the worst across the three core
subsystems (`vibration`, `ekf`, `battery`). `combined` is the worst across
`overall` and the four `triage` indicators (`compass`, `timeline`,
`voltage_dips`, `saturation`), and is the verdict graded by `--strict`. The
numeric grading thresholds for each core subsystem and for `triage` are
included in the JSON report (sample-validity filters such as `Volt > 0.5 V`,
`Curr >= 0 A`, and `RCOU` `800..=2200` us are not serialized in `thresholds`).
Vibration (`30`/`60` m/s/s) and the EKF `1.0` rejection boundary follow
ArduPilot documentation; the `0.5` EKF warning threshold and default battery
and triage limits are author heuristics untuned across real hardware packs or
airframes. `--strict` evaluates these built-in thresholds; if an airframe needs
custom limits, inspect `--json` in CI.

### Flight triage

The four `triage` indicators are:

| Triage indicator | Sources and thresholds | Limitations |
|---|---|---|
| Compass interference (`compass`) | Pairs primary `MAG` (`I == 0`) field magnitude with the nearest non-negative (`>= 0 A`) primary `BAT` current (`CURR` fallback) within 250 ms. Needs at least 8 pairs, current std dev >= 1 A, and finite positive mean field magnitude (otherwise `no_data`; nonfinite calculations also yield `no_data`). Warns when absolute Pearson correlation >= 0.8 and magnetic field std dev >= 5% of mean. | Correlation alone cannot establish the source of interference; negative current samples are ignored. |
| Error and failsafe timeline (`timeline`) | Preserves `ERR` and `EV` codes, labels, and timestamps (`time_us`), plus independent chronological `XKF4` and `NKF4` primary lane (`PI`) changes (untimed `PI` observations are excluded from lane comparisons). Fails on `FAILSAFE_OCCURRED` (including any nonzero `FAILSAFE_FENCE` breach bitmask), `CRASH`, `LOSS_OF_CONTROL`, `EV` 51 (`PARACHUTE_RELEASED`), and `EV` 54 (`MOTORS_EMERGENCY_STOPPED`). Warns on lane changes, `MODE_CHANGE_FAILED` (including `FLIGHT_MODE` `ECode == 0`, since `ECode` is the mode number that failed to enter), `EV` 19 (`LOST_GPS`), `EV` 34 (`AUTOTUNE_FAILED`), `EV` 59 (`ROTOR_SPEED_BELOW_CRITICAL`), and other nonzero `ERR` codes. Other `ECode == 0` entries are treated as resolved and pass. `reasons` reports the first worst triggering event (with `(+N more)` if additional triggering events exist). | Only events logged in `ERR`, `EV`, `XKF4`, or `NKF4` are represented. |
| Voltage dips (`voltage_dips`) | Compares consecutive primary `BAT` (`CURR` fallback) voltage readings above 0.5 V strictly increasing in time and at most 1 s apart (samples <= 0.5 V are ignored as implausible, matching the battery check). Drops >= 10% warn; drops >= 20% fail (fractions within one `f32` epsilon of 10% or 20% snap to the threshold). | Pack voltage alone cannot confirm a flight-controller brownout. Because the 10%/20% thresholds are chemistry-agnostic, aggressive load steps on a Li-ion pack can pass `battery` sag limits while warning here. |
| Output saturation (`saturation`) | Graded only when the `MSG` firmware banner identifies `copter` (other or unknown vehicles report `no_data`). Inspects `RCOU` `C1` through `C4` values in `800..=2200` us, counting samples with any channel >= 1950 us (`ceiling_samples`) and tracking the largest simultaneous spread (`max_spread_us`). Any ceiling hit warns. | Candidate motor channels only; interpret against the copter's actual output mapping and endpoints. |

### Vibration

| Metric | Source | Warn | Fail |
|---|---|---|---|
| Vibration level, worst axis | `VIBE.VibeX/Y/Z` (m/s/s) | 30 | 60 |
| Accelerometer AC RMS, worst axis | `IMU`, `IMU2`, `IMU3`, `ACC` | 3 | 6 |
| Clipping events during the log | `VIBE.Clip` or `Clip0/1/2` | 1 | 100 |

Both the current `VIBE` layout (one record per IMU with an `IMU` column) and
the older single-record layout (`Clip0`, `Clip1`, `Clip2`) are supported. AC
RMS is computed after removing a centered 1 s moving average so slow
maneuvering does not count as vibration.

The accelerometer spectrum is a Welch estimate on the primary IMU (`AccX`,
`AccY`, `AccZ`):

* pure Rust radix-2 Cooley-Tukey FFT with no external FFT dependency,
* periodic Hann window, 50% overlap, linear detrend per segment,
* window size: power of two nearest to 2.56 s of data (1024 samples at 400 Hz),
  minimum 64 and maximum 65,536 samples (2.56 s up to about 36 kHz; the cap
  stops a log with microsecond timestamp steps from asking for a
  multi-million point window), falls back to a single-window periodogram if
  only one window fits; requires at least 32 samples,
* one-sided PSD `2 |X|^2 / (fs * sum(w^2))` in (m/s/s)^2/Hz and amplitude
  spectrum `2 |X| / sum(w)` in m/s/s,
* sample rate estimated from logged timestamps (mean of steps within 50% of the
  median step),
* top peaks per axis above 5 Hz (or above the first non-DC bin when
  Nyquist <= 10 Hz) by prominence, with log-parabolic interpolation between
  bins,
* band summary over 0-5, 5-20, 20-50, 50-100, 100-200, and 200-500 Hz (clipped
  at the Nyquist frequency) with power and RMS per axis.

The spectrum reaches half the logged IMU rate. ArduPilot logs `IMU` at loop
rate only when fast IMU logging is enabled in `LOG_BITMASK`; the report adds a
`note` when the logged rate is too low to resolve motor frequencies.

### EKF

`XKF4` (EKF3) is preferred, with `NKF4` (EKF2) as fallback. Only primary-core
rows are graded (`C == PI` when both columns are present, otherwise the first
core).

| Metric | Warn | Fail |
|---|---|---|
| Innovation test ratio `SV`, `SP`, `SH`, `SM` (peak) | 0.5 | 1.0 |
| Changes of the primary core (lane switches) | 1 | 3 |
| Fault status `FS` | any bit of `0x7c` | any bit of `0x03` |

A ratio of `1.0` is where the EKF rejects measurements. Bit 7 of `FS`
(filter not initialized) is expected at start-up and is reported without
affecting the verdict. The report includes peak, 95th percentile, mean, and
peak time for each ratio, bitwise OR of `FS` and `TS`, and last/AND/OR of
solution status `SS`.

### Battery

`BAT` instance 0 is preferred, with `CURR` as fallback (legacy integer
volt/amp fields are automatically scaled by 0.01).

| Limit | `lipo` | `liion` |
|---|---|---|
| Full cell voltage | 4.20 V | 4.20 V |
| Nominal cell voltage | 3.70 V | 3.60 V |
| Lowest loaded cell voltage, warn / fail | 3.50 / 3.30 V | 3.00 / 2.75 V |
| Internal resistance per cell, warn / fail | 8 / 15 mOhm | 30 / 45 mOhm |
| Harness allowance (leads, connector, power module), once per pack | 4 mOhm | 4 mOhm |
| Sag per cell, warn / fail | 0.30 / 0.50 V | 0.55 / 0.80 V |

Pack limits scale with cell count: a 4S LiPo warns at `4 * 8 + 4 = 36 mOhm`
and fails at `4 * 15 + 4 = 64 mOhm`; a 4S Li-ion pack warns at 124 mOhm and
fails at 184 mOhm.

Internal resistance is the median of up to three estimators:

1. least-squares fit of `V = V0 - R * I - k * Q` (where `k * Q` absorbs
   discharge slope),
2. median `dV / dI` across load steps of at least 2 A within 0.5 s,
3. slope of median voltage across eight current bins.

It is reported alongside the autopilot's `BAT.Res` only when current span
(97.5th minus 2.5th percentile) is at least 3 A, tagged with quality `good`,
`fair`, or `poor`.

## JSON output

`summary --json`, `health --json` and `diff --json` each print one JSON object with
`schema_version: 1`. `schema_version` increments only when a field is removed,
renamed, or changes meaning. New fields may be added without bumping it, so
consumers should ignore unknown keys.

Common envelope fields:

```json
{
  "schema_version": 1,
  "tool": { "name": "binlog", "version": "0.2.0" },
  "command": "health",
  "file": { "path": "flight.bin", "size_bytes": 15179776 },
  "parse": {
    "bytes_total": 15179776,
    "bytes_parsed": 15179763,
    "records_parsed": 339980,
    "truncated_tail_bytes": 13,
    "resync_bytes_skipped": 0,
    "unknown_type_skips": 0,
    "invalid_fmt_count": 0,
    "clean": false
  }
}
```

`bytes_total == bytes_parsed + resync_bytes_skipped + truncated_tail_bytes`
always holds.

### summary

| Key | Content |
|---|---|
| `total_records`, `message_type_count` | Totals (`FMT` included) |
| `messages[]` | `name`, `type_id`, `count`, `bytes`, sorted by count descending |
| `time` | `first_time_us`, `last_time_us`, `duration_s` |
| `vehicle`, `firmware` | From the first matching `MSG` banner (`copter`, `plane`, `rover`, `sub`) |
| `mode_transitions[]` | `time_us`, `time_s`, `mode`, `name`, `reason`, `reason_name` |
| `errors[]` | `time_us`, `time_s`, `subsystem`, `subsystem_name`, `code`, `code_name` |
| `events[]` | `time_us`, `time_s`, `id`, `name` |
| `unlisted` | `mode_transitions`, `errors`, `events`: records counted but left out of the lists above (only present when one is not zero) |
| `parameters` | `total`, `unique` |

`time_s` in `summary` is relative to the first timestamp in the log.

`mode_transitions`, `errors` and `events` list at most the first 10,000
records each, in log order. A real flight logs tens to hundreds; a crafted
log can repeat 5-byte `ERR` records millions of times, and listing all of
them would take memory many times the file size. Records past the limit
are counted in `unlisted`. `diff` does not use these lists: it counts every
`MODE`, `ERR` and `EV` record of both logs (see [diff](#diff-1)).

### health

Top-level keys: `schema_version`, `tool`, `command`, `file`, `parse`,
`flight`, `overall`, `combined`, `verdicts`, `vibration`, `ekf`, `battery`,
and `triage`.

Core subsystem example (values from the v0.1.0 SITL run; common `tool`, `file`,
and `parse` envelope fields shown above are elided, and v0.2.0's `combined`
and `triage` fields are shown in the synthetic example below):

```json
{
  "schema_version": 1,
  "tool": { "...": "..." },
  "command": "health",
  "file": { "...": "..." },
  "parse": { "...": "..." },
  "flight": {
    "first_time_us": 44676289, "last_time_us": 179952157, "duration_s": 135.275868,
    "vehicle": "copter", "firmware": "ArduCopter V4.8.0-dev (44d4d68b)"
  },
  "overall": "pass",
  "verdicts": { "vibration": "pass", "ekf": "pass", "battery": "pass" },
  "vibration": {
    "verdict": "pass", "reasons": [],
    "max_vibe_ms2": 1.9718, "max_accel_rms_ms2": 0.249, "clip_count": 0,
    "vibe": [ { "imu": 0, "samples": 1352, "x": { "mean": 0.9782, "rms": 1.0054, "peak": 1.054 }, "...": "..." } ],
    "accel": [ { "source": "IMU", "instance": 0, "samples": 54111, "sample_rate_hz": 400.0,
                 "x": { "mean": -0.3343, "ac_rms": 0.2466, "peak_abs": 3.7279 }, "...": "..." } ],
    "fft": {
      "source": "IMU", "instance": 0, "samples": 54111,
      "sample_rate_hz": 400.0, "nyquist_hz": 200.0,
      "method": "welch", "window": "hann", "window_size": 1024, "overlap": 0.5,
      "segments": 104, "resolution_hz": 0.39062, "detrend": "linear", "min_peak_hz": 5.0,
      "axes": {
        "x": { "peaks": [ { "freq_hz": 40.211, "psd": 0.09030927, "amp_ms2": 0.32594 } ], "total_rms_ms2": 0.27213 },
        "y": { "...": "..." }, "z": { "...": "..." }
      },
      "bands": [ { "lo_hz": 20.0, "hi_hz": 50.0,
                   "power": { "x": 0.06092957, "y": 7.86e-06, "z": 8.633e-05 },
                   "rms_ms2": { "x": 0.24684, "y": 0.0028, "z": 0.00929 } } ],
      "dominant": { "axis": "x", "freq_hz": 40.211, "psd": 0.09030927, "amp_ms2": 0.32594 },
      "note": null
    },
    "thresholds": { "vibe_level_ms2": { "warn": 30.0, "fail": 60.0 }, "...": "..." }
  },
  "ekf": {
    "verdict": "pass", "reasons": [], "source": "XKF4", "samples": 1353,
    "selection": "primary_core", "max_ratio": 0.04,
    "ratios": { "sv": { "peak": 0.04, "p95": 0.02, "mean": 0.0059, "t_peak_s": 172.852 }, "...": "..." },
    "flags": { "fault_status_or": 0, "fault_samples": 0, "timeout_status_or": 48,
               "solution_status_last": 107327, "solution_status_and": 107327, "solution_status_or": 113471 },
    "lane_switches": 0,
    "cores": [ { "core": 0, "samples": 1353, "...": "..." } ],
    "thresholds": { "innovation_ratio": { "warn": 0.5, "fail": 1.0 }, "...": "..." }
  },
  "battery": {
    "verdict": "pass", "reasons": [], "source": "BAT", "instance": 0,
    "profile": "lipo", "chemistry": "lipo", "cells": 3, "cells_source": "detected", "samples": 1353,
    "voltage": { "start_v": 12.6, "end_v": 12.6, "min_v": 12.189, "max_v": 12.6, "t_min_s": 48.652 },
    "min_cell_v": 4.063,
    "current": { "peak_a": 40.34, "mean_a": 26.89, "span_a": 34.58 },
    "consumed_mah": 1010.6,
    "sag": { "rest_v": 12.6, "rest_source": "idle_before_takeoff", "loaded_v": 12.252,
             "max_sag_v": 0.411, "max_sag_v_per_cell": 0.137, "sag_at_peak_v": 0.348, "sag_pct": 3.26 },
    "ir": { "estimated_mohm": 10.0, "per_cell_mohm": 3.33, "quality": "good",
            "methods_mohm": { "regression": 10.0, "load_steps": 9.99, "binned": 10.02 },
            "regression_r2": 0.9998, "load_steps_used": 157, "logged_res_mohm": 8.38 },
    "thresholds": { "cell_full_v": 4.2, "cell_nominal_v": 3.7,
                    "min_cell_v": { "warn": 3.5, "fail": 3.3 },
                    "pack_ir_mohm": { "warn": 28.0, "fail": 49.0 },
                    "ir_mohm_per_cell": { "warn": 8.0, "fail": 15.0 }, "harness_mohm": 4.0,
                    "sag_v": { "warn": 0.9, "fail": 1.5 },
                    "sag_v_per_cell": { "warn": 0.3, "fail": 0.5 } },
    "notes": []
  }
}
```

The `combined` and `triage` fields added in v0.2.0 have the following shape
(synthetic example showing field types):

```json
{
  "combined": "fail",
  "triage": {
    "compass": "warn",
    "correlation": 0.998,
    "paired_samples": 12,
    "timeline": "fail",
    "events": [
      {
        "time_us": 10,
        "source": "ERR",
        "verdict": "fail",
        "code": 1,
        "subsystem": 6,
        "previous_lane": null,
        "label": "FAILSAFE_OCCURRED"
      },
      {
        "time_us": 800000,
        "source": "XKF4",
        "verdict": "warn",
        "code": 1,
        "subsystem": null,
        "previous_lane": 0,
        "label": "PRIMARY_LANE_CHANGED"
      }
    ],
    "voltage_dips": "fail",
    "max_drop_fraction": 0.3125,
    "dip_time_us": 800000,
    "saturation": "warn",
    "ceiling_samples": 12,
    "max_spread_us": 480,
    "reasons": [
      "compass: correlation=0.9980 paired_samples=12",
      "timeline: ERR FAILSAFE_BATT subsystem=6 code=1 FAILSAFE_OCCURRED time_us=10 (+1 more)",
      "voltage_dips: 31.25% dip_time_us=800000",
      "saturation: ceiling_samples=12 max_spread_us=480"
    ],
    "thresholds": {
      "pair_window_us": 250000,
      "min_pairs": 8,
      "min_current_std_a": 1.0,
      "min_abs_correlation": 0.8,
      "min_field_std_fraction": 0.05,
      "dip_window_us": 1000000,
      "drop_warn": 0.1,
      "drop_fail": 0.2,
      "ceiling_us": 1950
    }
  }
}
```

Notes for consumers:

* Verdict strings are `pass`, `warn`, `fail`, and `no_data`. A subsystem
  without data reports `"verdict": "no_data"` with a reason, and uncomputed
  fields are `null`.
* `verdicts` holds `vibration`, `ekf`, and `battery`, and `overall` is the
  worst of those three core subsystems. `combined` is the worst of `overall`
  and `triage.{compass, timeline, voltage_dips, saturation}` (used by
  `--strict`), so `combined` can be `warn` or `fail` while `overall` and all
  three entries in `verdicts` are `pass`. Both `combined` and `triage` are
  present starting in v0.2.0 (`schema_version: 1`).
* `reasons` (on each core subsystem and on `triage`) lists what triggered a
  warning or failure. In `triage.events[]`, `code` holds `ERR.ECode`, `EV.Id`,
  or the new primary EKF lane (`PI`), depending on `source`.
* `triage.events[]` lists at most the first 10,000 events in arrival order,
  sorted by time. The rest are counted in `triage.events_unlisted` (only
  present when not zero) and still count towards `triage.timeline` and its
  reason, so a failure past the limit is not missed.
* `t_peak_s` and `t_min_s` are seconds since boot (`TimeUS / 1e6`).
  `triage.events[].time_us` and `triage.dip_time_us` are boot microseconds
  (`dip_time_us` is `null` unless the worst voltage drop reaches 10%).
* Legacy logs with `TimeMS` instead of `TimeUS` are converted to microseconds. A
  `MODE`, `ERR` or `EV` record without a time column of its own takes the
  time of the timestamped record before it.
* Non-finite samples (NaN, infinity) are left out of the vibration and
  battery statistics; a gap in the current or in the charge counter holds
  the last valid value.

### diff

```json
{
  "schema_version": 1,
  "tool": { "name": "binlog", "version": "0.2.0" },
  "command": "diff",
  "baseline": {
    "file": { "path": "baseline.bin", "size_bytes": 13300058 },
    "parse": { "...": "as in summary" },
    "duration_s": 299.9975,
    "vehicle": "copter",
    "firmware": "ArduCopter V4.6.0 (abcdef12)",
    "overall": "pass",
    "verdicts": { "vibration": "pass", "ekf": "pass", "battery": "pass" }
  },
  "candidate": { "...": "same layout as baseline" },
  "tolerance_pct": 25.0,
  "result": "regression",
  "regressions": ["vibration verdict: pass -> warn", "..."],
  "notes": [],
  "verdicts": [
    { "subsystem": "vibration", "baseline": "pass", "candidate": "warn", "change": "worse" }
  ],
  "metrics": [
    {
      "id": "vibration.max_vibe_ms2",
      "unit": "m/s/s",
      "direction": "higher_is_worse",
      "baseline": 12.0,
      "candidate": 41.0,
      "delta": 29.0,
      "delta_pct": 241.67,
      "allowed_delta": 3.0,
      "status": "regressed"
    }
  ],
  "fft_peaks": [
    {
      "axis": "x",
      "baseline": { "freq_hz": 79.995, "psd": 0.51860157, "amp_ms2": 0.80525 },
      "candidate": { "freq_hz": 79.995, "psd": 5.47772906, "amp_ms2": 2.61707 },
      "shift_hz": 0.0,
      "amp_delta_ms2": 1.81182
    }
  ],
  "errors": [
    { "subsystem": 16, "subsystem_name": "EKFCHECK", "code": 2, "code_name": "BAD_VARIANCE", "baseline": 0, "candidate": 1 }
  ],
  "modes": [{ "id": 5, "name": "LOITER", "baseline": 1, "candidate": 1 }],
  "events": [],
  "parameters": {
    "comparable": true,
    "baseline_count": 4,
    "candidate_count": 4,
    "unchanged": 2,
    "changed": [
      { "name": "ATC_RAT_PIT_P", "baseline": 0.135, "candidate": 0.18 },
      { "name": "ATC_RAT_RLL_P", "baseline": 0.135, "candidate": 0.18 }
    ],
    "added": [],
    "removed": []
  }
}
```

* `result` is `pass` or `regression`; it is `regression` exactly when
  `regressions` is not empty, and the exit code is then 3.
* `status` is `improved`, `unchanged`, `regressed`, `changed` (a neutral
  metric that moved by more than its allowance) or `not_comparable` (one of
  the logs does not have the metric; its value is then `null`).
* `diff` compares the core subsystems (`vibration`, `ekf`, `battery`). The
  `triage` checks and the `combined` verdict of `health` are not part of the
  comparison.
* `errors`, `modes` and `events` count every record of both logs, not just
  the first 10,000 that `summary` lists, so a new `CRASH` after any number
  of other errors is a regression. ArduPilot logs these ids as `uint8_t`,
  and every id in that range is counted by itself. Out-of-range ids, which
  only a crafted log has, are counted by themselves up to 10,000 distinct
  ones per kind; records of further ones are pooled, with a note, and more
  pooled errors (code not 0) in the candidate count as a regression.
* `change` is `same`, `better`, `worse`, `data_lost` or `data_gained`.
* Parameter values are the last value logged for each name.

### Using it from Python

To invoke `binlog` (v0.2.0+) from Python and inspect both `overall` and
`combined`:

```python
import json, subprocess

def binlog_health(path, battery="lipo", cells=None, strict=False):
    cmd = ["binlog", "health", path, "--battery", battery, "--json"]
    if cells is not None:
        cmd += ["--cells", str(cells)]
    if strict:
        cmd.append("--strict")
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode not in (0, 3 if strict else 0):
        raise RuntimeError(proc.stderr.strip() or f"binlog exited {proc.returncode}")
    report = json.loads(proc.stdout)
    if report["schema_version"] != 1 or "combined" not in report:
        raise RuntimeError("unsupported binlog schema (requires v0.2.0+)")
    return report

report = binlog_health("flight_4s.bin", battery="liion-4s-21700", strict=True)
ir = report["battery"]["ir"]
print(report["overall"], report["combined"], ir.get("estimated_mohm") if ir else None)
```

For raw time series, `binlog export flight.bin --type BAT --format jsonl`
streams records that load directly into a data frame.

## Library

Add `binlog-core` from Git in `Cargo.toml`:

```toml
[dependencies]
binlog-core = { git = "https://github.com/CollinCraig/binlog-rs" }
```

```rust
use binlog_core::Reader;

fn main() -> std::io::Result<()> {
    let data = std::fs::read("flight.bin")?;
    let mut reader = Reader::new(&data);
    let mut lowest: Option<f64> = None;
    while let Some(record) = reader.next_record() {
        if record.name() == "BAT" {
            if let Some(volt) = record
                .get("Volt")
                .and_then(|v| v.as_f64())
                .filter(|v| v.is_finite())
            {
                lowest = Some(lowest.map_or(volt, |min| min.min(volt)));
            }
        }
    }
    let stats = reader.stats();
    match lowest {
        Some(v) => println!(
            "lowest voltage {v:.2} V, {} records, {} bytes skipped",
            stats.records_parsed, stats.resync_bytes_skipped
        ),
        None => println!(
            "no finite BAT.Volt records, {} records, {} bytes skipped",
            stats.records_parsed, stats.resync_bytes_skipped
        ),
    }
    Ok(())
}
```

* `Reader::next_record` is a lending iterator: each `Record` borrows the reader
  until the next call, avoiding reference counting and per-record allocation.
* `Record::get(name)` resolves a column by name. In hot loops, look up column
  indices once with `FormatDef::field_index` and read via indexed accessors
  (`Record::f64`, `Record::i64`, `Record::u64`, `Record::str`,
  `Record::bytes`, `Record::i16_array`). `FormatDef::serial` increments only
  when a message type is redefined, so it works as a cheap layout cache key.
* `Reader::unit_label`, `Reader::multiplier`, `Reader::field_unit`,
  `Reader::field_multiplier`, and `Reader::field_metadata` expose `FMTU`,
  `UNIT`, and `MULT` metadata.
* `binlog_core::synth::LogBuilder` constructs DataFlash logs in memory for
  tests.

Measure the parser alone on a log file with:

```sh
cargo run --release -p binlog-core --example throughput -- flight.bin
```

## Architecture

```text
            &[u8] (whole file)
                  |
   +--------------v---------------+
   | binlog_core::Reader          |   sync 0xA3 0x95, type byte, length table
   |   FMT / FMTU / UNIT / MULT   |   schema learned from the log itself
   |   resync + ParseStats        |   tracks skipped bytes
   +--------------+---------------+
                  | Record<'a, '_>  (payload borrowed from the file,
                  |                  layout borrowed from the reader)
     +------------+-------------+----------------+
     |                          |                |
 summary                     health            export
 counts, modes,       VIBE / IMU FFT,       CSV / JSON Lines
 errors, events       EKF, battery, triage  through BufWriter
     |                          |
     +------------+-------------+
                  |
                diff   (both analyses on two logs, compared)
```

### Framing and schema

Every record is `0xA3 0x95 <type> <payload>`. Record length is defined by `FMT`
records (type 128, 89 bytes: 3-byte header plus 86-byte payload `Type`,
`Length`, `Name[4]`, `Format[16]`, `Columns[64]`). The reader starts with the
built-in `FMT` layout, learns all other layouts from the stream, and validates
every definition (known format characters, record length equal to the 3-byte
header plus the payload field-size sum, valid names, no redefining `FMT`).
Rejected `FMT` records increment `invalid_fmt_count`.

Field offsets are computed once per layout. Decoding a field is a
bounds-checked little-endian read at a fixed offset.

### Recovery

When bytes at the read cursor do not form a valid record, the reader scans
forward for the next `0xA3 0x95` sync marker followed by a known type whose
record is followed by another sync marker (or ends exactly at EOF). That
lookahead reduces false matches from stray `0xA3 0x95` byte pairs inside
payloads or garbage during resynchronization.

| Counter | Meaning |
|---|---|
| `bytes_total` | Size of the input |
| `bytes_parsed` | Bytes belonging to accepted records |
| `records_parsed` | Accepted records, `FMT` included |
| `truncated_tail_bytes` | Bytes of an incomplete final record |
| `resync_bytes_skipped` | Bytes skipped while searching for the next record |
| `unknown_type_skips` | Sync markers followed by a type with no known layout |
| `invalid_fmt_count` | Rejected `FMT` records |

Recovery tests truncate a log at every byte offset, corrupt sync and type
bytes, flip payload bits, insert garbage with decoy headers, redefine layouts
after damage, and feed random byte streams, asserting
`bytes_total == bytes_parsed + resync_bytes_skipped + truncated_tail_bytes`
throughout.

### No unsafe code

`#![forbid(unsafe_code)]` is enforced in every crate root and in the workspace
lint table, so it cannot be overridden with `#[allow]`. Log files are read into
memory without memory mapping (`std::fs::read` for `summary` and `health`,
`File::read_to_end` for `export`), so peak RAM is roughly the log file size
plus any series collected by `binlog health` (comfortable for
tens-of-megabytes flight logs on a multi-gigabyte companion computer, but not
intended for multi-gigabyte logs on low-RAM boards).

### Untrusted logs

A log is written by whoever made the file, and reports often run on logs
someone else shared (a forum post, an upload to a CI job). Beyond the
parser's bounds checks:

* Text reports pass log text (the `MSG` firmware banner, `PARM` names, and
  the `diff` notes that quote them) and file paths through one sanitizer:
  control characters other than tab, DEL, C1 controls and bidirectional
  overrides print as visible escapes (`\x1b`, `\u{202e}`), so a log cannot
  retitle the terminal, move the cursor or forge a verdict line. JSON output
  is unchanged; the serializer already escapes these.
* CSV export guards text cells against spreadsheet formulas (see
  [export](#export)).
* The spectrum's peak search computes every bin's prominence in one O(n)
  pass (a monotonic stack instead of a scan outwards from each peak), then
  sorts the peaks that pass the prominence floor by height, O(p log p) for
  p peaks (at most n/2). The FFT window is capped at 65,536 points, so a
  crafted spectrum cannot make `health` or `diff` run for minutes.
* Event lists in reports are capped at 10,000 entries per kind. `diff`
  still counts every `MODE`, `ERR` and `EV` record, by id: at most the 256
  ids ArduPilot can log per kind (65,536 `ERR` subsystem and code pairs)
  plus 10,000 out-of-range ones, whatever the size of the log. EKF
  samples are collected in fixed-size blocks, so memory stays bounded by the
  series `health` needs. A crafted log of millions of 7-byte `XKF4` records
  still costs about 15 times its size (80 bytes of exact state per sample);
  real `XKF4` records are about 44 bytes.
* Counters derived from log values (for example the clip count summed over
  IMUs) saturate instead of wrapping, so an absurd value cannot turn a
  failure into a pass.

## Format specifiers

Widths and scaling follow ArduPilot's `LogStructure.h` and were checked against
`pymavlink`'s `DFReader.py`.

| Char | Stored as | Bytes | Decoded value |
|---|---|---|---|
| `a` | `int16_t[32]` | 64 | array of 32 signed 16-bit integers |
| `b` | `int8_t` | 1 | integer |
| `B` | `uint8_t` | 1 | integer |
| `h` | `int16_t` | 2 | integer |
| `H` | `uint16_t` | 2 | integer |
| `i` | `int32_t` | 4 | integer |
| `I` | `uint32_t` | 4 | integer |
| `f` | `float` | 4 | 32-bit float |
| `d` | `double` | 8 | 64-bit float |
| `n` | `char[4]` | 4 | string, NUL padding removed |
| `N` | `char[16]` | 16 | string, NUL padding removed |
| `Z` | `char[64]` | 64 | string, NUL padding removed |
| `c` | `int16_t` | 2 | value / 100 |
| `C` | `uint16_t` | 2 | value / 100 |
| `e` | `int32_t` | 4 | value / 100 |
| `E` | `uint32_t` | 4 | value / 100 |
| `L` | `int32_t` | 4 | value / 1e7 (latitude or longitude in degrees) |
| `M` | `uint8_t` | 1 | flight mode number |
| `q` | `int64_t` | 8 | integer |
| `Q` | `uint64_t` | 8 | integer |
| `g` | half float | 2 | 16-bit float, widened to 32-bit |

Notes:

* All numeric fields are little-endian.
* `M` decodes as unsigned (matching ArduPilot). `pymavlink` unpacks it as a
  signed byte, which differs only for mode numbers above 127.
* Non-UTF-8 strings are returned as `Value::Bytes`; exporters write them as
  Latin-1.
* A text that fills its field and ends in the middle of a multi-byte UTF-8
  character was cut to the field width by the autopilot. It decodes as a
  string without the cut character.
* Strings stop at the first NUL byte, matching `pymavlink`. `Record::raw_field`
  returns the full untrimmed, unscaled bytes of any field (used for binary
  columns such as `FILE.Data`).
* Scaled fields decode to `f64` in engineering units; the raw integer bytes
  remain accessible via `Record::raw_field`.

## Verification

### Automated test suite

`cargo test --workspace` runs unit, integration, and doc tests. Four of them
(`crates/binlog-cli/tests/sample_logs.rs`) run `summary`, `health`, `diff`
and `export` on the two SITL logs in `examples/logs/`. The rest use synthetic
logs covering:

* all 21 format characters, `FMTU`/`UNIT`/`MULT` metadata, zero-copy buffer
  borrowing, and schema redefinition after mid-file damage,
* damage recovery (byte-by-byte truncation, corrupted sync/type bytes, decoy
  headers, malformed `FMT` records, randomized byte streams),
* Welch FFT peak recovery on known sinusoids, EKF innovation/fault/lane checks,
  and battery resistance estimators and chemistry profiles,
* flight-triage checks (compass/current correlation, timeline events including
  nonzero `FAILSAFE_FENCE` breach bitmasks, voltage dips, copter PWM ceiling
  hits, and `--strict` exit codes),
* the comparison rules, exit codes and deterministic JSON of `diff`,
* end-to-end `binlog` CLI commands (`summary`, `health`, `diff`, `export`
  including same-file `--output` protection, usage and I/O error handling),
* crafted hostile logs (`crates/binlog-cli/tests/security.rs`): a comb
  spectrum that made the peak search quadratic, millions of tiny `ERR` and
  `XKF4` records, a clip counter at `u64::MAX`, terminal escape sequences in
  the firmware banner and parameter names, and spreadsheet formulas in CSV
  text.

Eleven of the tests are property tests (`crates/binlog-cli/tests/properties.rs`,
[proptest](https://crates.io/crates/proptest) pinned to 1.6.0). They generate
arbitrary bytes, bytes salted with sync markers and `FMT` records, and well
formed logs with random layouts that are then truncated, bit-flipped,
spliced and padded, and check that:

* reading never panics, in the parser and in `summary`, `health`, `export`
  and `diff`, including on NaN, infinite and absurd sensor values;
* every byte is accounted for:
  `bytes_total == bytes_parsed + resync_bytes_skipped + truncated_tail_bytes`,
  with `bytes_parsed` equal to the sum of the records handed out;
* a log cut at any byte loses only the cut record, and garbage between two
  records costs no record;
* every report serialises to JSON that parses, and a log never regresses
  against itself.

They live in the CLI crate so that `binlog-core` keeps an empty dependency
list, dev-dependencies included; CI checks that with `cargo tree`. For a
longer soak: `PROPTEST_CASES=100000 cargo test --release --test properties`.

### Historical SITL cross-check (v0.1.0, unbundled log)

During v0.1.0 development, `binlog` was cross-checked against `pymavlink`
2.4.50 (`DFReader.DFReader_binary`) on one simulated flight log (ArduCopter
V4.8.0-dev `44d4d68b` in SITL: 15,179,776 bytes, 339,980 records, 72 message
types, 135.276 s, 400 Hz `IMU`, ending in a 13-byte truncated record):

* **Record counts:** identical across all 72 message types (339,980 records in
  both parsers), stopping at the same truncated tail.
* **Field values, whole log:** 3,806,181 values across all 72 message types,
  0 mismatches (accepting direct equality or numeric equality after float32
  conversion; `FILE.Data` compared as bytes). The log exercised 17 of the 21
  format characters (`b B h H i I f d n N Z c C e L M Q`); `a`, `E`, `q`, and
  `g` are covered by synthetic tests only.
* **Field values, per health message type:**

| Type | Records | Fields | Values compared | Matched | Mismatches |
|---|---|---|---|---|---|
| `IMU` | 108,222 | 15 | 1,623,330 | 1,623,330 | 0 |
| `VIBE` | 2,704 | 6 | 16,224 | 16,224 | 0 |
| `BAT` | 1,353 | 12 | 16,236 | 16,236 | 0 |
| `XKF4` | 2,705 | 15 | 40,575 | 40,575 | 0 |
| `MODE` | 4 | 4 | 16 | 16 | 0 |
| `PARM` | 1,453 | 4 | 5,812 | 5,812 | 0 |

The SITL `.bin` file and external comparison scripts are not committed to the
repository, so this historical field comparison cannot be independently
reproduced from the repository alone; reproducible checks here are limited to
`cargo test --workspace` (synthetic logs).

## Benchmarks

`benchmarks/compare_pymavlink.py` builds the release binaries, writes the
benchmark log, checks that `binlog` and `pymavlink` agree on the record count
of every message type, and times both. Everything in the table comes from that
run; the raw samples are in
[benchmarks/pymavlink-100mb.json](benchmarks/pymavlink-100mb.json).

```sh
python -m venv .venv
.venv/bin/python -m pip install pymavlink==2.4.50   # .venv\Scripts\python.exe on Windows
.venv/bin/python benchmarks/compare_pymavlink.py --out bench.json
```

Results on AMD Ryzen 9 5900X (12 cores), Windows 11 (10.0.26300), rustc 1.100.1, Python 3.12.13, pymavlink 2.4.50
(release profile: `opt-level = 3`, fat LTO, one codegen unit), with ordinary
desktop background load. Log: 100,535,537 bytes, 2,172,429
records, SHA-256 `588adc899ccc06c789ce76827d29bc43c04b83bcf9dcbe3aa6e35ff38f832716`.

| Task | Tool | Median | Min | Max | MB/s | Records/s | Peak memory |
|---|---|---|---|---|---|---|---|
| Decode every field from preloaded buffer (in process) | `binlog-core` | 125.4 ms | 117.7 ms | 134.4 ms | 801.6 | 17,321,481 | 102 MiB |
| Open, index and iterate every record (in process) | `pymavlink recv_msg loop` | 14,775.9 ms | 14,274.8 ms | 15,046.4 ms | 6.8 | 147,025 | 776 MiB |
| Export IMU to CSV (in process) | `pymavlink recv_match + csv.writer` | 18,976.5 ms | 18,749.5 ms | 19,535.0 ms | 5.3 | 114,480 | 775 MiB |
| Export IMU to CSV (process) | `binlog export --type IMU --format csv` | 461.1 ms | 456.8 ms | 489.2 ms | 218.1 | 4,711,891 | 102 MiB |
| Export IMU to CSV (process) | `mavlogdump --types IMU --format csv` | 25,023.4 ms | 23,213.6 ms | 25,317.5 ms | 4.0 | 86,816 | 244 MiB |
| Summary (process) | `binlog summary --json` | 69.7 ms | 67.1 ms | 71.4 ms | 1,443.1 | 31,184,116 | 102 MiB |
| Health report (process) | `binlog health --json` | 194.9 ms | 182.2 ms | 199.8 ms | 515.9 | 11,148,488 | 159 MiB |
| Start-up only (process) | `binlog --version` | 16.2 ms | 14.3 ms | 20.2 ms | n/a | n/a | n/a |
| Start-up only (process) | `python -c 'from pymavlink import DFReader'` | 162.2 ms | 153.2 ms | 178.0 ms | n/a | n/a | n/a |

Speedup (ratio of medians):

| Task | Against | Speedup |
|---|---|---|
| Decode every record (in process, preloaded buffer vs `DFReader` open + index + `recv_msg`) | `pymavlink` `recv_msg` loop | 118x |
| Export `IMU` to CSV | `pymavlink` `recv_match` and `csv.writer` in process, against the `binlog` process | 41.2x |
| Export `IMU` to CSV | `mavlogdump.py`, process to process | 54.3x |

Method:

* The log is `examples/logs/sitl_hover.bin` repeated until it passes 100 MB
  (167 copies). The first copy is the original file; later copies repeat
  its data records with `TimeUS` moved forward, so the result is one valid
  log. `FMT`, `FMTU`, `UNIT`, `MULT`, `PARM` and `MSG` records appear once.
  The file is the same bytes on every machine.
* One unmeasured warm-up run, then 5 measured runs per row, file in
  the page cache, wall-clock time from `time.perf_counter`. MB is 10^6 bytes;
  MB/s and records/s divide the whole log by the median time, also for the
  filtered exports.
* "In process" rows exclude process start-up. The `binlog-core` row is the
  `throughput` example with `--all-fields`, which decodes every field of
  every record from a preloaded `&[u8]` buffer (27,189,949 values per pass).
  Each `pymavlink` run opens, memory-maps and indexes a fresh
  `DFReader_binary` inside the timed loop, and `DFReader` defers some field
  conversions until accessed. For an apples-to-apples full-file comparison
  that includes process start-up and reading from disk on both sides, see the
  process-to-process `IMU` CSV export row (`54.3x`).
* "Process" rows time the whole command: start-up, reading the file, parsing
  and writing output (to the null device for `summary` and `health`, to a CSV
  file for the exports). `binlog summary` frames every record but decodes only
  the fields it reports.
* `binlog export` and `mavlogdump.py` write the same 660,986 `IMU` rows
  with different number formatting (`mavlogdump.py` adds a `timestamp`
  column).
* Peak memory is the peak working set on Windows (`ru_maxrss` on Linux and
  macOS). `binlog` reads the whole file into memory, so its peak includes the
  100 MB log.
* The Rust peer `Poholos/dflog` was not benchmarked.

### Earlier v0.1.0 timings (15 MB SITL log, WSL 2)

Recorded with v0.1.0 on the excluded 15.18 MB ArduCopter SITL log
(339,980 records, 72 message types). Raw samples and the input SHA-256 are in
[benchmarks/sitl-timings.json](benchmarks/sitl-timings.json). `binlog health`
has not been re-timed after v0.2.0 added the `triage` pass, and Rust peer
`Poholos/dflog` was not benchmarked.

| Task | Tool | Median | Min | Max | MB/s | Records/s |
|---|---|---|---|---|---|---|
| Summary (frame and count) | `binlog summary --json` | 20.38 ms | 16.77 ms | 27.41 ms | 744.9 | 16,683,639 |
| Full decode loop | pymavlink `recv_msg` loop | 2713.97 ms | 2529.29 ms | 2784.78 ms | 5.6 | 125,270 |
| Export `BAT` to CSV | `binlog export --type BAT --format csv` | 18.64 ms | 17.96 ms | 26.88 ms | 814.6 | 18,243,405 |
| Export `BAT` to CSV | pymavlink `recv_match(type="BAT")` and `csv.writer` | 126.09 ms | 87.57 ms | 130.06 ms | 120.4 | 2,696,298 |
| Export `BAT` to CSV | `mavlogdump.py --types BAT --format csv` | 381.51 ms | 361.93 ms | 433.58 ms | 39.8 | 891,136 |
| Health report (v0.1.0, pre-triage) | `binlog health --json` | 33.39 ms | 28.52 ms | 37.93 ms | 454.7 | 10,183,575 |

Speedup of `binlog` on comparable `BAT` CSV export tasks (ratio of medians):

| Task | Against | Speedup |
|---|---|---|
| Export `BAT` to CSV | pymavlink `recv_match`, in process | 6.8x |
| Export `BAT` to CSV | `mavlogdump.py`, process to process | 20.5x |

Methodology:

* Five measured runs per row after one unmeasured warm-up run, file in page
  cache, wall-clock time via `time.perf_counter`. MB is 10^6 bytes; MB/s and
  records/s divide the full log size and record count by median time (including
  for filtered export).
* `binlog` rows measure full processes: start-up, reading the file, parsing,
  and writing output (stdout to the null device for `summary` and `health`, a
  CSV file for `export`). Note that `binlog summary` frames all records and
  decodes only summary fields (timestamps, `MSG`, `MODE`, `ERR`, `EV`, `PARM`),
  whereas `pymavlink`'s `recv_msg` loop decodes every field of every record.
* `pymavlink` rows run inside an already-started Python interpreter with
  `pymavlink` imported, excluding ~169 ms of interpreter start-up and import
  time (favoring `pymavlink`). Each run opens a fresh `DFReader_binary`. The
  filtered export uses `recv_match(type="BAT")` to skip non-matching records and
  writes the same 1,353 rows.
* `mavlogdump.py` is the process-to-process comparison for CSV export.
* Machine: AMD Ryzen 9 5900X, Ubuntu 22.04 under WSL 2 (x86_64), Rust 1.100.1
  (release profile: `opt-level = 3`, fat LTO, single codegen unit), Python
  3.10.12, `pymavlink` 2.4.50, with ordinary desktop background load.

<a id="development"></a>

## Development and releases

CI (`.github/workflows/ci.yml`) runs these checks on Ubuntu:

```sh
cargo fmt --all --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
cargo build --release
```

Generated API documentation follows `#![warn(missing_docs)]` in both crates:

```sh
cargo doc --workspace --no-deps
```

The release workflow (`.github/workflows/release.yml`) runs on numeric
`vX.Y.Z` tags (`v[0-9]+.[0-9]+.[0-9]+`) and by hand (`workflow_dispatch`):

1. `check`: `cargo fmt`, Clippy with `-D warnings`, `cargo test`, the tag
   against the crate versions, the crate `LICENSE` copies against the root
   one, and `cargo package --workspace --locked`.
2. `build`: tests and builds `binlog` for `aarch64-unknown-linux-musl`,
   `x86_64-unknown-linux-musl`, `aarch64-apple-darwin` and
   `x86_64-pc-windows-msvc` (static C runtime), checks `binlog --version`,
   runs `binlog summary` on the bundled log, and archives the binary with
   `LICENSE` and `README.md`. A manual run stops here and keeps the archives
   as workflow artifacts.
3. `github-release` (tags only): refuses to run if the tag already has a
   release, writes `SHA256SUMS.txt` over the four archives, and creates a
   draft GitHub Release with that version's section of `CHANGELOG.md` as the
   notes. Publishing the draft is a separate, manual step.
4. `publish-crates` (tags only, after the three jobs above): off until the
   repository variable `CRATES_PUBLISH` is `true`. It publishes `binlog-core`
   first and then `binlog-rs`, which depends on it, using the
   `CARGO_REGISTRY_TOKEN` secret in the `crates-io` environment.

Every action in the workflow is pinned to a full commit SHA.

## License

MIT. See [LICENSE](LICENSE).
