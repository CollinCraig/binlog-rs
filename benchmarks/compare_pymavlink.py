#!/usr/bin/env python3
"""Time binlog-rs against pymavlink on the same multi-megabyte DataFlash log.

Usage, from the repository root (needs Rust and a Python with pymavlink):

    python -m pip install pymavlink==2.4.50
    python benchmarks/compare_pymavlink.py --workdir target/bench --out bench.json

What it does:

1. Builds `binlog` and the `throughput` example in release mode (skip with
   `--skip-build`).
2. Writes a benchmark log by tiling the tracked SITL flight
   `examples/logs/sitl_hover.bin` until the file reaches `--target-mb`
   (default 100). The first tile is the original log byte for byte; every
   later tile repeats its data records with `TimeUS` moved forward, so time
   keeps increasing and the result is one valid DataFlash log. Format,
   unit, multiplier, parameter and text records appear once. The output is
   the same bytes on every machine; the SHA-256 is printed and stored.
3. Checks that binlog and pymavlink count the same records per message type,
   and stops without a result if they do not.
4. Times each task: one unmeasured warm-up run, then `--runs` measured runs
   (default 5), file in the page cache. Reports the median, min and max wall
   time, MB/s (10^6 bytes) and records/s over the whole log, and the peak
   memory of each process.

No numbers in this file are hard-coded: every figure comes from the run.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import os
import platform
import statistics
import struct
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
BASE_LOG = REPO / "examples" / "logs" / "sitl_hover.bin"
EXE = ".exe" if os.name == "nt" else ""
HEAD = b"\xa3\x95"
FMT_TYPE = 128
# Records that describe the log rather than the flight; written once.
ONCE = {"FMT", "FMTU", "UNIT", "MULT", "PARM", "MSG"}


# --------------------------------------------------------------------------
# Benchmark log
# --------------------------------------------------------------------------


def split_records(data: bytes):
    """Yields (name, start, end, has_time_us) for every record of a clean log."""
    lengths = {FMT_TYPE: 89}
    names = {FMT_TYPE: "FMT"}
    timed = {}
    pos = 0
    while pos < len(data):
        if data[pos : pos + 2] != HEAD or pos + 3 > len(data):
            raise ValueError(f"base log is not clean at byte {pos}")
        ty = data[pos + 2]
        if ty not in lengths:
            raise ValueError(f"unknown message type {ty} at byte {pos}")
        end = pos + lengths[ty]
        if end > len(data):
            raise ValueError("base log ends in a truncated record")
        if ty == FMT_TYPE:
            t, length, name, fmt, cols = struct.unpack_from("<BB4s16s64s", data, pos + 3)
            name = name.rstrip(b"\0").decode("ascii")
            fmt = fmt.rstrip(b"\0").decode("ascii")
            cols = cols.rstrip(b"\0").decode("ascii")
            lengths[t] = length
            names[t] = name
            timed[t] = fmt.startswith("Q") and cols.split(",")[0] == "TimeUS"
        yield names[ty], pos, end, timed.get(ty, False)
        pos = end


def make_log(base: Path, out: Path, target_bytes: int) -> dict:
    data = base.read_bytes()
    records = list(split_records(data))
    times = [
        struct.unpack_from("<Q", data, start + 3)[0]
        for _, start, _, timed in records
        if timed
    ]
    span = max(times) - min(times) + 1_000_000
    repeat = [r for r in records if r[0] not in ONCE]
    untimed = sorted({name for name, _, _, timed in repeat if not timed})
    if untimed:
        raise ValueError(f"records without a leading TimeUS cannot be tiled: {untimed}")
    out.parent.mkdir(parents=True, exist_ok=True)
    tiles = 1
    size = len(data)
    with out.open("wb") as f:
        f.write(data)
        while size < target_bytes:
            shift = tiles * span
            chunk = bytearray()
            for _, start, end, _ in repeat:
                rec = bytearray(data[start:end])
                (t,) = struct.unpack_from("<Q", rec, 3)
                struct.pack_into("<Q", rec, 3, t + shift)
                chunk += rec
            f.write(chunk)
            size += len(chunk)
            tiles += 1
    digest = hashlib.sha256(out.read_bytes()).hexdigest()
    return {"file": out.name, "bytes": size, "tiles": tiles, "sha256": digest,
            "base_sha256": hashlib.sha256(data).hexdigest()}


# --------------------------------------------------------------------------
# Measuring processes
# --------------------------------------------------------------------------


def run_process(cmd, stdout=subprocess.DEVNULL, env=None):
    """Runs cmd and returns (seconds, peak_memory_bytes)."""
    start = time.perf_counter()
    proc = subprocess.Popen(cmd, stdout=stdout, stderr=subprocess.PIPE, env=env)
    if os.name == "nt":
        _, err = proc.communicate()
        elapsed = time.perf_counter() - start
        # Popen keeps the process handle open after the child exits, and the
        # memory counters of an exited process stay readable through it.
        peak = windows_peak_memory(int(proc._handle))  # noqa: SLF001
    else:
        err = proc.stderr.read()
        _, status, usage = os.wait4(proc.pid, 0)
        elapsed = time.perf_counter() - start
        proc.returncode = os.waitstatus_to_exitcode(status)
        # ru_maxrss is KiB on Linux and bytes on macOS.
        peak = usage.ru_maxrss * (1 if sys.platform == "darwin" else 1024)
    if proc.returncode != 0:
        raise RuntimeError(f"{cmd} exited {proc.returncode}: {err.decode(errors='replace')}")
    return elapsed, peak


def windows_peak_memory(handle: int) -> int | None:
    """Peak working set of a process, read through a process handle."""
    import ctypes
    from ctypes import wintypes

    class Counters(ctypes.Structure):
        _fields_ = [("cb", wintypes.DWORD), ("PageFaultCount", wintypes.DWORD)] + [
            (n, ctypes.c_size_t)
            for n in ("PeakWorkingSetSize", "WorkingSetSize", "QuotaPeakPagedPoolUsage",
                      "QuotaPagedPoolUsage", "QuotaPeakNonPagedPoolUsage",
                      "QuotaNonPagedPoolUsage", "PagefileUsage", "PeakPagefileUsage")
        ]

    counters = Counters()
    counters.cb = ctypes.sizeof(counters)
    get_info = ctypes.windll.kernel32.K32GetProcessMemoryInfo
    get_info.argtypes = [wintypes.HANDLE, ctypes.POINTER(Counters), wintypes.DWORD]
    get_info.restype = wintypes.BOOL
    ok = get_info(handle, ctypes.byref(counters), counters.cb)
    return counters.PeakWorkingSetSize if ok else None


def time_process(cmd, runs, stdout_path=None, env=None):
    def once():
        if stdout_path is None:
            return run_process(cmd, env=env)
        with open(stdout_path, "wb") as f:
            return run_process(cmd, stdout=f, env=env)

    once()  # warm-up, not measured
    samples, peaks = [], []
    for _ in range(runs):
        seconds, peak = once()
        samples.append(seconds)
        peaks.append(peak)
    return samples, max((p for p in peaks if p is not None), default=None)


# --------------------------------------------------------------------------
# pymavlink side, run in its own interpreter
# --------------------------------------------------------------------------


def own_peak_memory() -> int | None:
    if os.name == "nt":
        import ctypes
        from ctypes import wintypes

        current = ctypes.windll.kernel32.GetCurrentProcess
        current.restype = wintypes.HANDLE
        return windows_peak_memory(current())
    import resource

    peak = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    return peak * (1 if sys.platform == "darwin" else 1024)


def pymavlink_worker(log: str, runs: int, task: str, out_csv: str | None) -> None:
    from pymavlink import DFReader

    def full_loop():
        reader = DFReader.DFReader_binary(log)
        counts = {}
        while True:
            m = reader.recv_msg()
            if m is None:
                break
            name = m.get_type()
            counts[name] = counts.get(name, 0) + 1
        return counts

    def full_loop_timed():
        reader = DFReader.DFReader_binary(log)
        n = 0
        while reader.recv_msg() is not None:
            n += 1
        return n

    def imu_csv():
        reader = DFReader.DFReader_binary(log)
        rows = 0
        with open(out_csv, "w", newline="") as f:
            writer = None
            while True:
                m = reader.recv_match(type="IMU")
                if m is None:
                    break
                if writer is None:
                    columns = m.get_fieldnames()
                    writer = csv.writer(f)
                    writer.writerow(columns)
                writer.writerow([getattr(m, c) for c in columns])
                rows += 1
        return rows

    result = {}
    if task == "decode":
        result["counts"] = full_loop()  # warm-up pass, also the record count check
        fn = full_loop_timed
    else:
        fn = imu_csv
        fn()  # warm-up
    samples = []
    for _ in range(runs):
        start = time.perf_counter()
        value = fn()
        samples.append(time.perf_counter() - start)
    result["samples_seconds"] = samples
    result["value"] = value
    result["peak_memory_bytes"] = own_peak_memory()
    print(json.dumps(result))


def python_command(python):
    """The interpreter to start, and its environment.

    On Windows, `python.exe` in a virtual environment is a small launcher
    that starts the real interpreter as a child process, which would hide
    the interpreter's memory from the measurement. Start the base
    interpreter instead, with the environment's packages on its path.
    """
    if os.name == "nt" and python == sys.executable and sys.prefix != sys.base_prefix:
        import sysconfig

        env = dict(os.environ, PYTHONPATH=sysconfig.get_paths()["purelib"])
        return sys._base_executable, env  # noqa: SLF001
    return python, None


def run_worker(python, log, runs, task, out_csv=None):
    python, env = python_command(python)
    cmd = [python, str(Path(__file__).resolve()), "--worker", task, "--log", str(log),
           "--runs", str(runs)]
    if out_csv:
        cmd += ["--worker-csv", str(out_csv)]
    out = subprocess.run(cmd, check=True, capture_output=True, text=True, env=env).stdout
    return json.loads(out)


# --------------------------------------------------------------------------
# Report
# --------------------------------------------------------------------------


def cpu_name() -> str:
    if os.name == "nt":
        import winreg

        key = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE,
                             r"HARDWARE\DESCRIPTION\System\CentralProcessor\0")
        return winreg.QueryValueEx(key, "ProcessorNameString")[0].strip()
    if sys.platform == "darwin":
        return subprocess.run(["sysctl", "-n", "machdep.cpu.brand_string"],
                              capture_output=True, text=True).stdout.strip()
    for line in Path("/proc/cpuinfo").read_text().splitlines():
        if line.startswith("model name"):
            return line.split(":", 1)[1].strip()
    return platform.processor()


def row(task, tool, samples, log_bytes, records, peak):
    med = statistics.median(samples)
    return {
        "task": task, "tool": tool, "samples_seconds": samples,
        "median_s": med, "min_s": min(samples), "max_s": max(samples),
        "mb_per_s": (log_bytes / 1e6 / med) if log_bytes is not None else None,
        "records_per_s": (records / med) if records is not None else None,
        "peak_memory_bytes": peak,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--workdir", type=Path, default=REPO / "target" / "bench")
    ap.add_argument("--target-mb", type=float, default=100.0)
    ap.add_argument("--runs", type=int, default=5)
    ap.add_argument("--python", default=sys.executable,
                    help="interpreter with pymavlink (default: this one)")
    ap.add_argument("--skip-build", action="store_true")
    ap.add_argument("--out", type=Path, help="write the full results as JSON")
    ap.add_argument("--worker", choices=["decode", "imu_csv"], help=argparse.SUPPRESS)
    ap.add_argument("--log", help=argparse.SUPPRESS)
    ap.add_argument("--worker-csv", help=argparse.SUPPRESS)
    args = ap.parse_args()

    if args.worker:
        pymavlink_worker(args.log, args.runs, args.worker, args.worker_csv)
        return 0

    target = REPO / "target" / "release"
    binlog = target / f"binlog{EXE}"
    throughput = target / "examples" / f"throughput{EXE}"
    if not args.skip_build:
        for extra in (["-p", "binlog-rs", "--bin", "binlog"],
                      ["-p", "binlog-core", "--example", "throughput"]):
            subprocess.run(["cargo", "build", "--release", "--locked", *extra], cwd=REPO,
                           check=True)

    work = args.workdir.resolve()
    work.mkdir(parents=True, exist_ok=True)
    log_path = work / f"bench_{int(args.target_mb)}mb.bin"
    print(f"writing {log_path} ...", file=sys.stderr)
    log = make_log(BASE_LOG, log_path, int(args.target_mb * 1e6))
    print(f"  {log['bytes']} bytes, {log['tiles']} tiles, sha256 {log['sha256']}",
          file=sys.stderr)

    summary = json.loads(subprocess.run([str(binlog), "summary", str(log_path), "--json"],
                                        check=True, capture_output=True, text=True).stdout)
    records = summary["total_records"]
    binlog_counts = {m["name"]: m["count"] for m in summary["messages"]}
    if not summary["parse"]["clean"]:
        raise SystemExit("benchmark log does not parse clean")

    print("pymavlink: decoding every record ...", file=sys.stderr)
    py_decode = run_worker(args.python, log_path, args.runs, "decode")
    counts_match = py_decode["counts"] == binlog_counts
    if not counts_match:
        diff = {k: (binlog_counts.get(k), py_decode["counts"].get(k))
                for k in set(binlog_counts) | set(py_decode["counts"])
                if binlog_counts.get(k) != py_decode["counts"].get(k)}
        raise SystemExit(f"record counts differ (binlog, pymavlink): {diff}")

    print("binlog-core: decoding every record ...", file=sys.stderr)
    rs_out = work / "throughput.json"
    with rs_out.open("wb") as f:
        _, rs_mem = run_process([str(throughput), str(log_path), str(args.runs), "--all-fields",
                                 "--json"], stdout=f)
    rs = json.loads(rs_out.read_text())

    print("process runs ...", file=sys.stderr)
    imu_rs_csv = work / "imu_binlog.csv"
    imu_py_csv = work / "imu_pymavlink.csv"
    imu_dump_csv = work / "imu_mavlogdump.csv"
    summary_s, summary_mem = time_process([str(binlog), "summary", str(log_path), "--json"],
                                          args.runs)
    health_s, health_mem = time_process([str(binlog), "health", str(log_path), "--json"],
                                        args.runs)
    export_s, export_mem = time_process([str(binlog), "export", str(log_path), "--type", "IMU",
                                         "--format", "csv", "--output", str(imu_rs_csv)],
                                        args.runs)
    py_imu = run_worker(args.python, log_path, args.runs, "imu_csv", imu_py_csv)
    python, python_env = python_command(args.python)
    dump_s, dump_mem = time_process([python, "-m", "pymavlink.tools.mavlogdump",
                                     "--types", "IMU", "--format", "csv", str(log_path)],
                                    args.runs, stdout_path=imu_dump_csv, env=python_env)
    start_rs, _ = time_process([str(binlog), "--version"], args.runs)
    start_py, _ = time_process([python, "-c", "from pymavlink import DFReader"], args.runs,
                               env=python_env)

    imu_rows = sum(1 for _ in imu_rs_csv.open()) - 1
    b = log["bytes"]
    rows = [
        row("Decode every field from preloaded buffer (in process)", "binlog-core",
            rs["samples_seconds_sorted"], b, records, rs_mem),
        row("Open, index and iterate every record (in process)", "pymavlink recv_msg loop",
            py_decode["samples_seconds"], b, records, py_decode["peak_memory_bytes"]),
        row("Export IMU to CSV (in process)", "pymavlink recv_match + csv.writer",
            py_imu["samples_seconds"], b, records, py_imu["peak_memory_bytes"]),
        row("Export IMU to CSV (process)", "binlog export --type IMU --format csv",
            export_s, b, records, export_mem),
        row("Export IMU to CSV (process)", "mavlogdump --types IMU --format csv",
            dump_s, b, records, dump_mem),
        row("Summary (process)", "binlog summary --json", summary_s, b, records, summary_mem),
        row("Health report (process)", "binlog health --json", health_s, b, records, health_mem),
        row("Start-up only (process)", "binlog --version", start_rs, None, None, None),
        row("Start-up only (process)", "python -c 'from pymavlink import DFReader'", start_py,
            None, None, None),
    ]

    def ver(cmd, env=None):
        try:
            return subprocess.run(cmd, capture_output=True, text=True, env=env).stdout.strip()
        except OSError:
            return None

    py_ver = ver([python, "-c", "import sys, importlib.metadata as m; "
                  "print(sys.version.split()[0], m.version('pymavlink'))"], python_env).split()
    env = {
        "cpu": cpu_name(), "os": platform.platform(), "machine": platform.machine(),
        "binlog": ver([str(binlog), "--version"]), "rustc": ver(["rustc", "--version"]),
        "python": py_ver[0], "pymavlink": py_ver[1], "runs": args.runs,
    }
    results = {
        "log": log, "records": records, "imu_rows": imu_rows,
        "fields_per_pass_binlog": rs["fields"], "record_counts_match": counts_match,
        "pymavlink_imu_rows": py_imu["value"], "environment": env, "rows": rows,
    }
    if args.out:
        args.out.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")

    print(f"\nLog: {b} bytes, {records} records, sha256 {log['sha256']}")
    print(f"Record counts per type match pymavlink: {counts_match}; IMU rows {imu_rows} "
          f"(pymavlink {py_imu['value']})")
    print(f"{env['cpu']}, {env['os']}, {env['binlog']}, {env['rustc']}, "
          f"Python {env['python']}, pymavlink {env['pymavlink']}\n")
    print("| Task | Tool | Median | Min | Max | MB/s | Records/s | Peak memory |")
    print("|---|---|---|---|---|---|---|---|")
    for r in rows:
        mem = f"{r['peak_memory_bytes'] / 2**20:.0f} MiB" if r["peak_memory_bytes"] else "n/a"
        startup = r["task"].startswith("Start-up")
        rate = "n/a | n/a" if startup else f"{r['mb_per_s']:.1f} | {r['records_per_s']:,.0f}"
        print(f"| {r['task']} | `{r['tool']}` | {r['median_s'] * 1e3:.1f} ms | "
              f"{r['min_s'] * 1e3:.1f} ms | {r['max_s'] * 1e3:.1f} ms | {rate} | {mem} |")
    by = {(r["task"], r["tool"]): r["median_s"] for r in rows}
    decode = by[(rows[1]["task"], rows[1]["tool"])] / by[(rows[0]["task"], rows[0]["tool"])]
    imu_proc = by[(rows[4]["task"], rows[4]["tool"])] / by[(rows[3]["task"], rows[3]["tool"])]
    imu_inproc = by[(rows[2]["task"], rows[2]["tool"])] / by[(rows[3]["task"], rows[3]["tool"])]
    print(f"\nSpeedup, full log parse (in process, preloaded buffer vs DFReader open + index + recv_msg): {decode:.0f}x")
    print(f"Speedup, IMU CSV export, binlog process vs pymavlink in process: {imu_inproc:.1f}x")
    print(f"Speedup, IMU CSV export, process to process vs mavlogdump: {imu_proc:.1f}x")
    return 0


if __name__ == "__main__":
    sys.exit(main())
