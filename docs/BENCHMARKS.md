# binlog-rs benchmark numbers

The [README](../README.md#compared-with-pymavlink) explains how `binlog` is
compared with `pymavlink`. This page keeps the headline numbers. The full
table (min, max, records/s, peak memory), the method and the earlier v0.1.0
timings are in [REFERENCE.md: Benchmarks](REFERENCE.md#benchmarks); the raw
samples are in [benchmarks/pymavlink-100mb.json](../benchmarks/pymavlink-100mb.json).

## 100 MB log, binlog-rs against pymavlink 2.4.50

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
conversions until accessed. The process-to-process export row includes
start-up and reading from disk on both sides, so it is the fairer number.

To reproduce:

```sh
python -m venv .venv
.venv/bin/python -m pip install pymavlink==2.4.50   # .venv\Scripts\python.exe on Windows
.venv/bin/python benchmarks/compare_pymavlink.py --out bench.json
```

## v0.1.0 field cross-check

On one ArduCopter SITL log (V4.8.0-dev, 15.2 MB, 339,980 records, 72 message
types), 3,806,181 field values were compared with `pymavlink` with 0
mismatches. The log is not committed, so this check cannot be rerun from the
repository. Details: [REFERENCE.md: Historical SITL cross-check](REFERENCE.md#historical-sitl-cross-check-v010-unbundled-log).

## Property tests

`crates/binlog-cli/tests/properties.rs` holds eleven property tests. What
they check is listed under [REFERENCE.md: Automated test suite](REFERENCE.md#automated-test-suite).
