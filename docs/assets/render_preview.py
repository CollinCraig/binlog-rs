#!/usr/bin/env python3
"""Render docs/assets/binlog-preview.png from real binlog output.

Usage, from the repository root, after `cargo build --release`:

    python docs/assets/render_preview.py

What it does:

1. Runs the release `binlog` on the tracked sample logs in `examples/logs/`:
   `binlog health` on the hover and `binlog diff` of the hover against the
   GPS dropout flight. The text in the image is that output, with a marked
   `[...]` where lines are left out to fit.
2. Reads the benchmark results in `benchmarks/pymavlink-100mb.json`
   (written by `benchmarks/compare_pymavlink.py`) for the throughput bars.
3. Writes an HTML page to `target/preview/preview.html` and screenshots it
   with headless Microsoft Edge or Google Chrome at device scale 2.
4. If Pillow is installed, reduces the PNG to a 256-colour palette so the
   file stays small. Without Pillow the screenshot is kept as it is.

Nothing in the image is typed by hand except the titles and labels.
"""

from __future__ import annotations

import argparse
import html
import json
import re
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
EXE = ".exe" if os.name == "nt" else ""
HOVER = "examples/logs/sitl_hover.bin"
DROPOUT = "examples/logs/sitl_hover_gps_dropout.bin"
WIDTH, HEIGHT = 1240, 1180  # CSS pixels; the PNG is twice that

# Dark chart chrome and the first two categorical slots of the dataviz
# reference palette (validated on the #191919 surface).
SURFACE, PLANE = "#191919", "#0b0b0b"
INK, INK2, GRID, AXIS = "#efefef", "#9c9c9c", "#303030", "#474747"
BLUE, ORANGE = "#338ced", "#e76624"
GOOD, WARN, BAD = "#53c556", "#d28e05", "#eb6263"


def run(binlog: Path, *args: str) -> tuple[str, int]:
    proc = subprocess.run([str(binlog), *args], cwd=REPO, capture_output=True,
                          text=True, encoding="utf-8")
    if proc.returncode not in (0, 3):
        raise SystemExit(f"binlog {' '.join(args)} exited {proc.returncode}: {proc.stderr}")
    return proc.stdout, proc.returncode


def pick(lines: list[str], spans: list[tuple[int, int]]) -> list[str | None]:
    """Lines in the given [start, end) spans; None marks a gap."""
    out: list[str | None] = []
    for i, (start, end) in enumerate(spans):
        if i > 0 or start > 0:
            out.append(None)
        out.extend(lines[start:end])
    if spans[-1][1] < len(lines):
        out.append(None)
    return out


def find(lines: list[str], prefix: str) -> int:
    for i, line in enumerate(lines):
        if line.startswith(prefix):
            return i
    raise SystemExit(f"no line starts with {prefix!r}; did the output format change?")


STATUS = {"PASS": GOOD, "pass": GOOD, "WARN": WARN, "warn": WARN, "FAIL": BAD,
          "fail": BAD, "REGRESSION": BAD, "worse": BAD, "regressed": BAD}
# Whole words only, so FAILSAFE_EKFINAV keeps its plain colour.
STATUS_RE = re.compile(r"(?<![\w-])(?:" + "|".join(STATUS) + r")(?![\w-])")


def term(lines: list[str | None]) -> str:
    rows = []
    for line in lines:
        if line is None:
            rows.append(f'<span style="color:{INK2}">[...]</span>')
            continue
        text = STATUS_RE.sub(
            lambda m: f'<b style="color:{STATUS[m.group(0)]}">{m.group(0)}</b>',
            html.escape(line))
        if line.lstrip().startswith("!"):
            text = f'<span style="color:{INK}">{text}</span>'
        rows.append(text)
    return "\n".join(rows)


def bench_rows(results: dict) -> list[dict]:
    rows = {(r["task"], r["tool"]): r for r in results["rows"]}

    def get(task_start: str, tool_start: str) -> dict:
        for (task, tool), r in rows.items():
            if task.startswith(task_start) and tool.startswith(tool_start):
                return r
        raise SystemExit(f"benchmark row {task_start!r} / {tool_start!r} not found")

    return [
        {"title": "Full log parse, in process (preloaded vs DFReader)",
         "rs": ("binlog-core", get("Decode every field from preloaded", "binlog-core")),
         "py": ("pymavlink DFReader", get("Open, index and iterate", "pymavlink"))},
        {"title": "Export IMU to CSV, process to process",
         "rs": ("binlog export", get("Export IMU to CSV (process)", "binlog")),
         "py": ("mavlogdump", get("Export IMU to CSV (process)", "mavlogdump"))},
    ]


def rate(mb_per_s: float) -> str:
    return f"{mb_per_s:,.0f}" if mb_per_s >= 100 else f"{mb_per_s:.1f}"


def bars(groups: list[dict]) -> str:
    top = max(r["mb_per_s"] for g in groups for _, r in (g["rs"], g["py"]))
    out = []
    for g in groups:
        rs_name, rs = g["rs"]
        py_name, py = g["py"]
        speedup = py["median_s"] / rs["median_s"]
        out.append(f'<div class="group"><div class="gtitle">{html.escape(g["title"])}</div>')
        for name, r, color in ((rs_name, rs, BLUE), (py_name, py, ORANGE)):
            pct = max(r["mb_per_s"] / top * 100, 0.6)
            out.append(
                f'<div class="bar"><div class="lab"><span class="name">{html.escape(name)}'
                f'</span><span class="val">{rate(r["mb_per_s"])} MB/s'
                f'<span>{r["median_s"] * 1e3:,.0f} ms</span></span></div>'
                f'<div class="track"><div class="fill" style="width:{pct:.2f}%;'
                f'background:{color}"></div></div></div>')
        out.append(f'<div class="speed">{speedup:,.0f}x faster (median of 5 runs)</div></div>')
    return "\n".join(out)


def page(health: list[str | None], diff: list[str | None], results: dict) -> str:
    env = results["environment"]
    log = results["log"]
    mb = log["bytes"] / 1e6
    foot = (f'{mb:.1f} MB log built from examples/logs/sitl_hover.bin, '
            f'{results["records"]:,} records. {env["cpu"]}, {env["os"].split("-")[0]} '
            f'{env["os"].split("-")[1]}, {env["rustc"].split(" (")[0]}, '
            f'Python {env["python"]}, pymavlink {env["pymavlink"]}. '
            f'benchmarks/compare_pymavlink.py')
    return f"""<!DOCTYPE html>
<html><head><meta charset="utf-8"><style>
* {{ box-sizing: border-box; margin: 0; }}
html, body {{ width: {WIDTH}px; height: {HEIGHT}px; background: {PLANE}; overflow: hidden; }}
body {{ padding: 28px 32px; color: {INK};
  font-family: "Segoe UI", "Inter", system-ui, sans-serif; }}
h1 {{ font-size: 26px; font-weight: 650; letter-spacing: -0.01em; }}
h1 span {{ color: {INK2}; font-weight: 400; font-size: 17px; margin-left: 14px; }}
.panel {{ background: {SURFACE}; border: 1px solid rgba(255,255,255,0.10);
  border-radius: 10px; padding: 14px 18px 16px; }}
.cmd {{ font: 13px/1.5 "Cascadia Mono", Consolas, monospace; color: {INK2};
  margin-bottom: 6px; }}
.cmd b {{ color: {BLUE}; font-weight: 600; }}
pre {{ font: 12.6px/1.47 "Cascadia Mono", Consolas, monospace; color: #c9c9c9;
  white-space: pre; }}
.row {{ display: flex; gap: 18px; margin-top: 18px; }}
.ptitle {{ font-size: 14px; font-weight: 600; margin-bottom: 4px; }}
.sub {{ font-size: 12px; color: {INK2}; margin-bottom: 14px; }}
.group {{ margin-bottom: 14px; }}
.gtitle {{ font-size: 13px; color: {INK}; margin-bottom: 8px; }}
.bar {{ margin-bottom: 8px; }}
.lab {{ display: flex; justify-content: space-between; margin-bottom: 4px; }}
.name {{ font-size: 12.5px; color: {INK2}; }}
.track {{ height: 12px; border-left: 1px solid {AXIS}; }}
.fill {{ height: 12px; border-radius: 0 4px 4px 0; }}
.val {{ font: 12.5px "Cascadia Mono", Consolas, monospace; color: {INK}; }}
.val span {{ color: {INK2}; margin-left: 8px; }}
.speed {{ font-size: 12.5px; color: {INK}; margin-top: 2px; font-weight: 600; }}
.legend {{ display: flex; gap: 18px; font-size: 12px; color: {INK2}; margin-bottom: 12px; }}
.legend i {{ display: inline-block; width: 10px; height: 10px; border-radius: 2px;
  margin-right: 6px; vertical-align: -1px; }}
.foot {{ font-size: 11px; line-height: 1.45; color: {INK2}; border-top: 1px solid {GRID};
  padding-top: 10px; }}
</style></head><body>
<h1>binlog-rs<span>post-flight checks for ArduPilot DataFlash logs, real output on the bundled SITL logs</span></h1>
<div class="row">
 <div class="panel" style="flex:1">
  <div class="cmd">$ <b>binlog health</b> {HOVER}</div>
  <pre>{term(health)}</pre>
 </div>
</div>
<div class="row">
 <div class="panel" style="width:836px">
  <div class="cmd">$ <b>binlog diff</b> {HOVER} {DROPOUT}<span style="color:{INK2}; float:right">exit code 3</span></div>
  <pre>{term(diff)}</pre>
 </div>
 <div class="panel" style="flex:1; display:flex; flex-direction:column">
  <div class="ptitle">binlog-rs vs pymavlink 2.4.50</div>
  <div class="sub">Throughput in MB/s on the same {mb:.1f} MB log, longer is faster</div>
  <div class="legend"><span><i style="background:{BLUE}"></i>binlog-rs</span>
   <span><i style="background:{ORANGE}"></i>pymavlink</span></div>
  {bars(bench_rows(results))}
  <div style="flex:1"></div>
  <div class="foot">{html.escape(foot)}</div>
 </div>
</div>
</body></html>
"""


def browser(given: str | None) -> str:
    if given:
        return given
    candidates = [
        r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
        r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
        r"C:\Program Files\Google\Chrome\Application\chrome.exe",
        "/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge",
        "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
    ]
    for name in ("microsoft-edge", "google-chrome", "chromium", "chromium-browser"):
        found = shutil.which(name)
        if found:
            candidates.append(found)
    for c in candidates:
        if Path(c).exists():
            return c
    raise SystemExit("no Edge or Chrome found; pass --browser")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--binlog", type=Path, default=REPO / "target" / "release" / f"binlog{EXE}")
    ap.add_argument("--bench", type=Path, default=REPO / "benchmarks" / "pymavlink-100mb.json")
    ap.add_argument("--out", type=Path, default=REPO / "docs" / "assets" / "binlog-preview.png")
    ap.add_argument("--browser", help="path to msedge or chrome")
    args = ap.parse_args()

    health_text, _ = run(args.binlog, "health", HOVER)
    diff_text, code = run(args.binlog, "diff", HOVER, DROPOUT)
    if code != 3:
        raise SystemExit("expected binlog diff to report a regression (exit 3)")
    h = health_text.splitlines()
    d = diff_text.splitlines()
    # Health: the header and verdicts, the vibration section with the FFT,
    # and the first EKF lines. Diff: the result and the verdict table.
    health = pick(h, [(0, find(h, "EKF:") + 7)])
    diff = pick(d, [(0, find(d, "Metrics:") - 1)])
    results = json.loads(args.bench.read_text(encoding="utf-8"))

    work = REPO / "target" / "preview"
    work.mkdir(parents=True, exist_ok=True)
    page_path = work / "preview.html"
    page_path.write_text(page(health, diff, results), encoding="utf-8")
    raw = work / "preview-raw.png"
    raw.unlink(missing_ok=True)
    subprocess.run([browser(args.browser), "--headless=new", "--disable-gpu",
                    "--hide-scrollbars", "--force-device-scale-factor=2",
                    f"--window-size={WIDTH},{HEIGHT}", f"--screenshot={raw}",
                    f"--user-data-dir={work / 'profile'}", page_path.as_uri()],
                   check=True, capture_output=True)
    # Edge on Windows can hand the work to a browser process and return
    # before the file is written; wait for it.
    for _ in range(100):
        if raw.exists() and raw.stat().st_size > 0:
            break
        time.sleep(0.2)
    else:
        raise SystemExit("the browser wrote no screenshot")
    time.sleep(0.5)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    try:
        from PIL import Image
    except ImportError:
        shutil.copyfile(raw, args.out)
    else:
        with Image.open(raw) as img:
            img.convert("RGB").quantize(colors=256, method=Image.Quantize.MEDIANCUT,
                                        dither=Image.Dither.NONE).save(
                args.out, optimize=True)
    print(f"{args.out}: {args.out.stat().st_size} bytes")
    return 0


if __name__ == "__main__":
    sys.exit(main())
