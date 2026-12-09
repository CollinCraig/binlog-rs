# binlog-rs

[![CI](https://github.com/CollinCraig/binlog-rs/actions/workflows/ci.yml/badge.svg)](https://github.com/CollinCraig/binlog-rs/actions/workflows/ci.yml)

A fast, zero-copy parser for ArduPilot DataFlash (`.bin`) logs, and a command
line tool that turns a log into a flight-health report: vibration levels, an
accelerometer FFT, EKF innovation checks and battery internal resistance.

* **Zero-copy.** The parser walks a `&[u8]`. Records borrow their payload from
  the input and their schema from the reader. No heap allocation per record.
* **Summary timing.** On one 15.18 MB ArduCopter software-in-the-loop (SITL)
  log, the release CLI took 20.38 ms end to end. A pymavlink loop counting
  the same records took 2713.97 ms. See [Benchmarks](#benchmarks).
* **Safe.** Both crates are `#![forbid(unsafe_code)]`. The parser crate has no
  dependencies at all.
* **Crash tolerant.** Logs cut off by a power loss, garbage in the middle of
  the file, unknown message types and malformed `FMT` records are covered by
  recovery tests.
  The reader resynchronises and reports exactly how many bytes it skipped.
* **Verified.** Cross-checked against `pymavlink` on that SITL log:
  identical record counts for all 72 message types and all 3,806,181 field
  values matched the comparison criteria. See [Verification](#verification).

License: MIT.

## Why this exists (and prior art)

* For interactive plotting, use [MAVExplorer](https://ardupilot.org/mavproxy/docs/analysis/mavexp.html)
  or [UAV Log Viewer](https://ardupilot.org/planner/docs/common-uavlogviewer.html), which also offers 3D flight replay.
* For full DataFlash format coverage in Python, use the official [pymavlink](https://github.com/ArduPilot/pymavlink/blob/master/DFReader.py) library (`DFReader`).
* For fast Rust indexing, `FMTU`/`UNIT`/`MULT` metadata, Parquet export, or Python and C bindings, see [Poholos/dflog](https://github.com/Poholos/dflog).
* For Foxglove MCAP conversion, use [arducap](https://github.com/swarmis-us/arducap).
* `binlog-rs` is for headless post-flight triage on a companion computer (such as a Raspberry Pi 5) or in CI. It combines zero-copy `&[u8]` parsing and `binlog health --json` in one standalone `#![forbid(unsafe_code)]` binary with no Python or GUI runtime. The health checks cover vibration (Welch FFT), EKF innovation ratios (`XKF4`/`NKF4`), and battery internal resistance (including a least-squares estimate).

## Contents

* [Build](#build)
* [Command line](#command-line)
* [Health checks](#health-checks)
* [JSON output](#json-output)
* [Library](#library)
* [Architecture](#architecture)
* [Format specifiers](#format-specifiers)
* [Verification](#verification)
* [Benchmarks](#benchmarks)

## Build

```sh
cargo build --release
# the binary is target/release/binlog
cargo test --workspace
```

The workspace has two crates:

| Crate | Kind | Dependencies | Purpose |
|---|---|---|---|
| `crates/binlog-core` | library `binlog_core` | none | DataFlash framing, schema, zero-copy records, recovery |
| `crates/binlog-cli` | binary `binlog`, library `binlog_cli` | `serde`, `serde_json` | `summary`, `health`, `export` |

## Command line

```text
binlog summary <file.bin> [--json]
binlog health  <file.bin> [--battery <profile>] [--cells <N>] [--json]
binlog export  <file.bin> --type <TYPE[,TYPE...]> --format <csv|jsonl> [--output <path>]
```

Exit codes: `0` success, `1` input or output error, `2` invalid command line.

### summary

The command examples below use a simulated ArduCopter flight.

File size, parse and recovery statistics, record counts per message type,
flight duration, mode transitions, errors, events and parameters.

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
which is normal for a log that ends at power off) or `damaged` (bytes were
skipped inside the file).

### health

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

* `--battery lipo|liion|lipo-4s|liion-4s-21700` selects the chemistry limits
  (default `lipo`). The `-4s` profiles fix the cell count at four.
* `--cells N` overrides the cell count. Without it, and without a fixed
  profile, the count is detected from the highest voltage in the log.
* `--json` prints the versioned JSON report described below.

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

* Output goes through a 256 KiB buffered writer, to standard output or to
  `--output`.
* CSV takes exactly one message type, because every type has its own columns.
  `--type BAT,VIBE --format csv` is rejected with a clear message and exit
  code 2. JSON Lines takes any number of types and keeps the log order.
* A 32 bit float is printed with the shortest digits that read back as the
  same 32 bit float (`12.6`, not `12.600000381469727`). Non-finite values are
  `NaN`, `inf` or `-inf` in CSV and `null` in JSON Lines.
* Scaled fields (`c C e E L`) are exported in engineering units, exactly as
  pymavlink reports them.
* `FILE.Data` is binary: a 64 byte chunk of a file that the autopilot wrote
  into the log, which may contain NUL bytes. Both formats write it as 128
  lowercase hex digits. The first `Length` bytes of each chunk are valid.

## Health checks

Each subsystem gets a verdict: `pass`, `warn`, `fail` or `no_data`. The
overall verdict includes the additional checks in the JSON `triage` object.
Use `binlog health flight.bin --strict --json` to write the report and exit
3 for any warning or failure. Pass and no-data reports exit 0. I/O errors
exit 1 and invalid arguments exit 2.

| Triage indicator | Evidence and thresholds |
|---|---|
| Compass interference | Pair primary MAG field magnitude with the closest primary BAT current (CURR fallback) within 250 ms. At least eight pairs and 1 A current standard deviation are required. Warn when absolute Pearson correlation reaches 0.8 and field standard deviation reaches 5% of its mean. Correlation alone cannot establish the source of interference. |
| Error and failsafe timeline | Preserve ERR and EV codes, resolutions and timestamps. Report XKF4 and NKF4 primary index changes independently. Lane changes warn. Failsafe activation, crashes, parachute release and emergency motor stop fail. |
| Voltage dips | Compare consecutive primary pack readings at most one second apart. Drops of 10% warn and 20% fail. Pack voltage alone cannot confirm a flight-controller brownout. |
| Output saturation | Inspect RCOU C1 through C4 as candidate motor PWM channels, counting samples at or above 1950 us and reporting maximum simultaneous channel spread. Any ceiling hit warns. Interpret against the vehicle's actual output mapping and endpoints. |

### Vibration

| Metric | Source | Warn | Fail |
|---|---|---|---|
| Vibration level, worst axis | `VIBE.VibeX/Y/Z` (m/s/s) | 30 | 60 |
| Accelerometer AC RMS, worst axis | `IMU`, `IMU2`, `IMU3`, `ACC` | 3 | 6 |
| Clipping events during the log | `VIBE.Clip` or `Clip0/1/2` | 1 | 100 |

Both the current `VIBE` layout (one record per IMU with an `IMU` column) and
the older one (a single record with `Clip0`, `Clip1`, `Clip2`) are read.
AC RMS is the RMS that remains after a centred one second moving average is
removed, so slow manoeuvring does not count as vibration.

The spectrum is a Welch estimate on the primary IMU (`AccX`, `AccY`, `AccZ`):

* pure Rust radix-2 Cooley-Tukey FFT, no FFT dependency,
* periodic Hann window, 50 % overlap, linear detrend of every segment,
* window: the power of two nearest to 2.56 s of data (1024 points at 400 Hz),
  at least 64 points,
* one-sided power spectral density `2 |X|^2 / (fs * sum(w^2))` in (m/s/s)^2/Hz
  and amplitude spectrum `2 |X| / sum(w)` in m/s/s,
* sample rate from the logged timestamps (mean of the steps near the median),
* top peaks per axis by prominence, with log-parabolic interpolation of
  frequency and amplitude between bins,
* band summary (0-5, 5-20, 20-50, 50-100, 100-200, 200-500 Hz, cut at the
  Nyquist frequency) with power and RMS per axis.

The spectrum only reaches half the logged rate. ArduPilot logs `IMU` at the
loop rate only when fast IMU logging is enabled in `LOG_BITMASK`; the report
carries a note when the logged rate is too low to see motor frequencies.

### EKF

`XKF4` (EKF3) is preferred, `NKF4` (EKF2) is the fallback. Only rows of the
primary core are graded (`C == PI` where the log has both columns).

| Metric | Warn | Fail |
|---|---|---|
| Innovation test ratio `SV`, `SP`, `SH`, `SM` (peak) | 0.5 | 1.0 |
| Changes of the primary core (lane switches) | 1 | 3 |
| Fault status `FS` | any bit of `0x7c` | any bit of `0x03` |

A ratio of 1.0 is the point where the EKF rejects the measurement. The report
has peak, 95th percentile and mean of each ratio, the time of the peak, the
OR of `FS` and `TS`, and the last value, AND and OR of the solution status
`SS`.

### Battery

`BAT` instance 0 is preferred, the older `CURR` message is the fallback.

| Limit | `lipo` | `liion` |
|---|---|---|
| Full cell voltage | 4.20 V | 4.20 V |
| Nominal cell voltage | 3.70 V | 3.60 V |
| Lowest loaded cell voltage, warn / fail | 3.50 / 3.30 V | 3.00 / 2.75 V |
| Internal resistance per cell, warn / fail | 8 / 15 mOhm | 30 / 45 mOhm |
| Harness allowance (leads, connector, power module), once per pack | 4 mOhm | 4 mOhm |
| Sag per cell, warn / fail | 0.30 / 0.50 V | 0.55 / 0.80 V |

Pack limits scale with the cell count: a 4S LiPo warns above
`4 * 8 + 4 = 36 mOhm` and fails above `4 * 15 + 4 = 64 mOhm`; a 4S Li-ion
pack warns above 124 mOhm and fails above 184 mOhm.

Reported: start, end, minimum and maximum voltage, peak and mean current,
charge used (mAh), cell count and its source, lowest loaded cell voltage, sag
(resting voltage minus the lowest voltage under load), and the internal
resistance from dV/dI next to the value the autopilot logged in `BAT.Res`.

The resistance is the median of up to three estimators:

1. least squares fit of `V = V0 - R * I - k * Q` (the `k * Q` term absorbs
   the voltage drop from discharge),
2. median `dV / dI` over load steps of at least 2 A within 0.5 s,
3. slope of the median voltage over eight current bins.

It is reported only when the current varied by at least 3 A (97.5th minus
2.5th percentile), with a quality label of `good`, `fair` or `poor`.

## JSON output

`summary --json` and `health --json` print one JSON object. The layout is
versioned: `schema_version` is `1`, and it is raised whenever a field is
removed, renamed or changes meaning. New fields may appear without a bump, so
consumers should ignore keys they do not know.

Common to both reports:

```json
{
  "schema_version": 1,
  "tool": { "name": "binlog", "version": "0.1.0" },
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
| `total_records`, `message_type_count` | totals |
| `messages[]` | `name`, `type_id`, `count`, `bytes`, sorted by count |
| `time` | `first_time_us`, `last_time_us`, `duration_s` |
| `vehicle`, `firmware` | from the first `MSG` banner (`copter`, `plane`, `rover`, `sub`) |
| `mode_transitions[]` | `time_us`, `time_s`, `mode`, `name`, `reason`, `reason_name` |
| `errors[]` | `time_us`, `time_s`, `subsystem`, `subsystem_name`, `code`, `code_name` |
| `events[]` | `time_us`, `time_s`, `id`, `name` |
| `parameters` | `total`, `unique` |

`time_s` in the summary is relative to the first timestamp of the log.

### health

```json
{
  "schema_version": 1,
  "command": "health",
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

Notes for consumers:

* Verdict strings are `pass`, `warn`, `fail` and `no_data`. A subsystem
  without data has `"verdict": "no_data"` and a reason; sections that could
  not be computed are `null`.
* `reasons` lists what drew a warning or failure in plain text.
* `t_peak_s` and `t_min_s` in the health report are seconds since boot
  (`TimeUS / 1e6`), the time base of the log itself.
* Legacy logs that only have `TimeMS` are converted to microseconds.

### Using it from flight-time-machine

`flight-time-machine` grades flights from telemetry in Python. The `health`
report exposes the battery profile, cell count, thresholds and resistance
estimates as JSON for use in a Python workflow.

```python
import json, subprocess

def binlog_health(path, battery="lipo", cells=None):
    cmd = ["binlog", "health", path, "--battery", battery, "--json"]
    if cells:
        cmd += ["--cells", str(cells)]
    report = json.loads(subprocess.run(cmd, check=True, capture_output=True).stdout)
    if report["schema_version"] != 1:
        raise RuntimeError("unsupported binlog schema")
    return report

report = binlog_health("flight.bin", battery="liion-4s-21700")
print(report["overall"], report["battery"]["ir"]["estimated_mohm"])
```

For raw series, `binlog export --type BAT --format jsonl` streams records
that load straight into a data frame.

## Library

```rust
use binlog_core::Reader;

fn main() -> std::io::Result<()> {
    let data = std::fs::read("flight.bin")?;
    let mut reader = Reader::new(&data);
    let mut lowest = f64::INFINITY;
    while let Some(record) = reader.next_record() {
        if record.name() == "BAT" {
            if let Some(volt) = record.get("Volt").and_then(|v| v.as_f64()) {
                lowest = lowest.min(volt);
            }
        }
    }
    let stats = reader.stats();
    println!(
        "lowest voltage {lowest:.2} V, {} records, {} bytes skipped",
        stats.records_parsed, stats.resync_bytes_skipped
    );
    Ok(())
}
```

* `Reader::next_record` is a lending iterator: the record borrows the reader
  until the next call, which is what makes schema access free of reference
  counting and allocation.
* `Record::get(name)` looks a column up by name. For hot loops resolve the
  column once with `FormatDef::field_index` and use the indexed accessors
  (`Record::f64`, `Record::i64`, `Record::u64`, `Record::str`,
  `Record::bytes`, `Record::i16_array`). `FormatDef::serial` changes whenever
  a message type is redefined, so it is a cheap cache key.
* `Reader::unit_label`, `Reader::multiplier`, `Reader::field_unit` and
  `Reader::field_multiplier` expose the `FMTU`, `UNIT` and `MULT` metadata.
* `binlog_core::synth::LogBuilder` builds logs in memory for tests.

`cargo run --release -p binlog-core --example throughput -- flight.bin`
measures the parser alone.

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
 errors, events       EKF, battery          through BufWriter
```

### Framing and schema

Every record is `0xA3 0x95 <type> <payload>`. The payload length is not in the
record; it comes from the `FMT` record (type 128, 89 bytes) that defines the
type: `Type`, `Length`, `Name[4]`, `Format[16]`, `Columns[64]`. The reader
starts with the built-in layout of `FMT` itself, learns every other layout
from the stream, and validates each definition (known format characters,
length equal to the sum of the field sizes, sane names). A rejected `FMT` is
counted in `invalid_fmt_count`.

Field offsets are computed once per layout. Decoding a field is a bounds
checked read of little-endian bytes at a fixed offset.

### Recovery

When the bytes at the read position are not a valid record, the reader scans
forward for the next sync marker that is followed by a known type and whose
record is in turn followed by another sync marker (or ends exactly at the end
of the input). That second check keeps `0xA3 0x95` byte pairs inside garbage
or payloads from being taken for records.

| Counter | Meaning |
|---|---|
| `bytes_total` | size of the input |
| `bytes_parsed` | bytes that belong to accepted records |
| `records_parsed` | accepted records, `FMT` included |
| `truncated_tail_bytes` | bytes of a final record that is cut off |
| `resync_bytes_skipped` | bytes skipped while searching for the next record |
| `unknown_type_skips` | sync markers followed by a type with no known layout |
| `invalid_fmt_count` | rejected `FMT` records |

The tests truncate a log at every byte offset, corrupt sync and type bytes,
flip payload bits, insert garbage with decoy headers and feed random data.
The invariant `bytes_total == bytes_parsed + resync_bytes_skipped +
truncated_tail_bytes` is asserted throughout.

### No unsafe code

`#![forbid(unsafe_code)]` is set in every crate root and as a workspace lint,
so it cannot be overridden with `#[allow]`. The file is read into memory
with `std::fs::read`; there is no memory mapping.

## Format specifiers

Widths and scaling follow ArduPilot's `LogStructure.h` and were checked
against pymavlink's `DFReader.py`.

| Char | Stored as | Bytes | Decoded value |
|---|---|---|---|
| `a` | `int16_t[32]` | 64 | array of 32 signed 16 bit integers |
| `b` | `int8_t` | 1 | integer |
| `B` | `uint8_t` | 1 | integer |
| `h` | `int16_t` | 2 | integer |
| `H` | `uint16_t` | 2 | integer |
| `i` | `int32_t` | 4 | integer |
| `I` | `uint32_t` | 4 | integer |
| `f` | `float` | 4 | 32 bit float |
| `d` | `double` | 8 | 64 bit float |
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
| `g` | half float | 2 | 16 bit float, widened to 32 bit |

Notes:

* All values are little-endian.
* `M` is decoded as unsigned, as ArduPilot writes it. pymavlink unpacks it as
  a signed byte, which only differs for mode numbers above 127.
* Strings that are not valid UTF-8 are available as bytes; the exporters
  write them as Latin-1.
* Strings end at the first NUL byte, as in pymavlink. One column stores
  binary data in a string field: `FILE.Data` (`Z`). `Record::raw_field`
  returns the full stored bytes of any field, untrimmed and unscaled.
* Scaled fields decode to `f64` in engineering units. The stored integer is
  reachable through `Record::raw_field`.

## Verification

The test suite (`cargo test --workspace`, 120 tests) covers the parser on
synthetic logs with every format character, the recovery paths, FFT peak
recovery on known sines, the battery estimators and chemistry limits, and the
`binlog` binary end to end.

On top of that, the release binary was cross-validated against
pymavlink 2.4.50 (`DFReader.DFReader_binary`) on a SITL log:

* **Log:** ArduCopter V4.8.0-dev (44d4d68b) in SITL, a guided box flight with
  climbs, loiter and landing. 15,179,776 bytes, 339,980 records, 72 message
  types, 135.276 s, `IMU` logged at 400 Hz. The file ends in a record cut off
  after 13 bytes.
* **Record counts:** identical for all 72 message types, 339,980 records in
  both parsers. Both stop at the same truncated record.
* **Field values, whole log:** every field of every record of all 72 message
  types was compared with the pymavlink value: 3,806,181 values, 0 mismatches.
  The comparator accepted direct equality or numeric equality after conversion
  to float32. The log exercises the format characters
  `b B h H i I f d n N Z c C e L M Q`. (`FILE.Data` is compared as bytes,
  see [export](#export).)
* **Field values, per type:** the six message types the health report is
  built on:

| Type | Records | Fields | Values compared | Matched | Mismatches |
|---|---|---|---|---|---|
| `IMU` | 108,222 | 15 | 1,623,330 | 1,623,330 | 0 |
| `VIBE` | 2,704 | 6 | 16,224 | 16,224 | 0 |
| `BAT` | 1,353 | 12 | 16,236 | 16,236 | 0 |
| `XKF4` | 2,705 | 15 | 40,575 | 40,575 | 0 |
| `MODE` | 4 | 4 | 16 | 16 | 0 |
| `PARM` | 1,453 | 4 | 5,812 | 5,812 | 0 |

* **Health metrics:** 64 figures of the health report were recomputed with
  numpy from the pymavlink data (Welch PSD with the same definition, band
  RMS, AC RMS, `VIBE` levels, `XKF4` peaks and percentiles, battery voltage,
  current, charge and a least squares resistance fit). All 64 passed their
  respective comparison tolerances. The simulator was set to shake the
  airframe at 40, 60 and 90 Hz;
  a full-length transform of the logged data puts the tones at 40.28, 60.42
  and 90.64 Hz, and `binlog health` reports 40.21, 60.37 and 90.59 Hz with a
  bin width of 0.39 Hz.

## Benchmarks

Measured on the log described above (15.18 MB, 339,980 records, 72 message
types). The [timing samples](benchmarks/sitl-timings.json) include the input
SHA-256 and the five observations behind each CLI and Python median. The
log itself is excluded from the repository.

| Task | Tool | Median | Min | Max | MB/s | Records/s |
|---|---|---|---|---|---|---|
| Full parse | `binlog summary --json` | 20.38 ms | 16.77 ms | 27.41 ms | 744.9 | 16,683,639 |
| Full parse | pymavlink `recv_msg` loop | 2713.97 ms | 2529.29 ms | 2784.78 ms | 5.6 | 125,270 |
| Export `BAT` to CSV | `binlog export --type BAT --format csv` | 18.64 ms | 17.96 ms | 26.88 ms | 814.6 | 18,243,405 |
| Export `BAT` to CSV | pymavlink `recv_match(type="BAT")` and `csv.writer` | 126.09 ms | 87.57 ms | 130.06 ms | 120.4 | 2,696,298 |
| Export `BAT` to CSV | `mavlogdump.py --types BAT --format csv` | 381.51 ms | 361.93 ms | 433.58 ms | 39.8 | 891,136 |
| Health report | `binlog health --json` | 33.39 ms | 28.52 ms | 37.93 ms | 454.7 | 10,183,575 |
| Parser only, in process | `binlog-core` `throughput` example | 3.245 ms | 2.843 ms | 4.009 ms | 4,678 | 104,800,000 |

Speedup of `binlog` (ratio of the medians):

| Task | Against | Speedup |
|---|---|---|
| Full parse | pymavlink `recv_msg` loop, in process | 133.2x |
| Export `BAT` to CSV | pymavlink `recv_match`, in process | 6.8x |
| Export `BAT` to CSV | `mavlogdump.py`, process to process | 20.5x |

Methodology:

* Five measured runs per row after one unmeasured warm-up run, file in the
  page cache, wall clock time (`time.perf_counter` around each run).
  MB is 10^6 bytes. MB/s and records/s are the size and record count of the
  whole log divided by the median time, also for the filtered export.
* `binlog` rows are complete processes: start-up, reading the file, parsing,
  writing the output (standard output to the null device for `summary` and
  `health`, a CSV file for `export`).
* pymavlink rows run inside an already started Python interpreter with
  pymavlink imported, so they exclude about 169 ms of interpreter start-up
  and import time. That favours pymavlink. Each run creates a fresh
  `DFReader_binary`. The full parse counts records per type, like `summary`
  does. The filtered export uses pymavlink's type index (`recv_match` with
  `type=`), which skips other records without decoding them, and writes the
  same 1,353 rows.
* The `mavlogdump.py` row is the process to process comparison for the
  export.
* The last row is the parser alone: five passes over the log in memory,
  reading the first field of every record. This row comes from a separate
  five-pass run of the throughput example on the same SITL log.
* Machine: AMD Ryzen 9 5900X, Ubuntu 22.04 under WSL 2, Rust 1.100.1
  (release profile: `opt-level = 3`, fat LTO, one codegen unit),
  Python 3.10.12, pymavlink 2.4.50. Other processes were running on the
  machine, so the figures include ordinary desktop noise.

## License

MIT. See [LICENSE](LICENSE).
