//! End-to-end tests: the `binlog` binary on synthetic logs written to disk.

use std::f64::consts::PI;
use std::path::PathBuf;
use std::process::{Command, Output};
use std::sync::atomic::{AtomicU32, Ordering};

use binlog_core::synth::{LogBuilder, Val};
use serde_json::Value;

/// A file in the system temp directory that is removed when dropped.
struct TempFile(PathBuf);

impl TempFile {
    fn new(name: &str, contents: &[u8]) -> Self {
        static COUNTER: AtomicU32 = AtomicU32::new(0);
        let unique = format!(
            "binlog-cli-test-{}-{}-{name}",
            std::process::id(),
            COUNTER.fetch_add(1, Ordering::Relaxed)
        );
        let path = std::env::temp_dir().join(unique);
        std::fs::write(&path, contents).expect("write temp file");
        Self(path)
    }

    fn path(&self) -> &str {
        self.0.to_str().expect("temp path is UTF-8")
    }
}

impl Drop for TempFile {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

fn binlog(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_binlog"))
        .args(args)
        .output()
        .expect("run binlog")
}

fn stdout(output: &Output) -> String {
    String::from_utf8(output.stdout.clone()).expect("stdout is UTF-8")
}

fn stderr(output: &Output) -> String {
    String::from_utf8(output.stderr.clone()).expect("stderr is UTF-8")
}

fn json(output: &Output) -> Value {
    assert!(output.status.success(), "stderr: {}", stderr(output));
    serde_json::from_slice(&output.stdout).expect("stdout is JSON")
}

fn keys(value: &Value) -> Vec<&str> {
    value
        .as_object()
        .expect("object")
        .keys()
        .map(String::as_str)
        .collect()
}

/// A 20 s, 4S copter flight: 400 Hz IMU with a 50 Hz line on X, 10 Hz
/// VIBE, XKF4 and BAT, mode changes, events, one error and parameters.
fn flight_log() -> Vec<u8> {
    let mut log = LogBuilder::new();
    log.add_format(10, "MSG", "QZ", "TimeUS,Message").unwrap();
    log.add_format(11, "PARM", "QNff", "TimeUS,Name,Value,Default")
        .unwrap();
    log.add_format(12, "MODE", "QMBB", "TimeUS,Mode,ModeNum,Rsn")
        .unwrap();
    log.add_format(13, "EV", "QB", "TimeUS,Id").unwrap();
    log.add_format(14, "ERR", "QBB", "TimeUS,Subsys,ECode")
        .unwrap();
    log.add_format(
        15,
        "IMU",
        "QBffffffIIfBBHH",
        "TimeUS,I,GyrX,GyrY,GyrZ,AccX,AccY,AccZ,EG,EA,T,GH,AH,GHz,AHz",
    )
    .unwrap();
    log.add_format(16, "VIBE", "QBfffI", "TimeUS,IMU,VibeX,VibeY,VibeZ,Clip")
        .unwrap();
    log.add_format(
        17,
        "XKF4",
        "QBcccccfffHBIHb",
        "TimeUS,C,SV,SP,SH,SM,SVT,errRP,OFN,OFE,FS,TS,SS,GPS,PI",
    )
    .unwrap();
    log.add_format(
        18,
        "BAT",
        "QBfffffcfBBB",
        "TimeUS,Inst,Volt,VoltR,Curr,CurrTot,EnrgTot,Temp,Res,RemPct,H,SH",
    )
    .unwrap();

    let start = 5_000_000u64;
    log.add_record(
        10,
        &[Val::UInt(start), Val::Str("ArduCopter V4.6.0 (abcdef12)")],
    )
    .unwrap();
    for (i, name) in [
        "BATT_CAPACITY",
        "LOG_BITMASK",
        "INS_ACCEL_FILTER",
        "LOG_BITMASK",
    ]
    .iter()
    .enumerate()
    {
        log.add_record(
            11,
            &[
                Val::UInt(start),
                Val::Str(name),
                Val::Float(i as f64),
                Val::Float(0.0),
            ],
        )
        .unwrap();
    }
    let zero = Val::Float(0.0);
    let mut mah = 0.0;
    for i in 0..8000u64 {
        let t_us = start + i * 2500;
        let t = i as f64 / 400.0;
        match i {
            0 => {
                log.add_record(
                    12,
                    &[Val::UInt(t_us), Val::UInt(0), Val::UInt(0), Val::UInt(26)],
                )
                .unwrap();
            }
            400 => {
                log.add_record(13, &[Val::UInt(t_us), Val::UInt(10)])
                    .unwrap();
                log.add_record(
                    12,
                    &[Val::UInt(t_us), Val::UInt(5), Val::UInt(5), Val::UInt(1)],
                )
                .unwrap();
            }
            6000 => {
                log.add_record(14, &[Val::UInt(t_us), Val::UInt(6), Val::UInt(1)])
                    .unwrap();
                log.add_record(
                    12,
                    &[Val::UInt(t_us), Val::UInt(9), Val::UInt(9), Val::UInt(4)],
                )
                .unwrap();
            }
            7900 => {
                log.add_record(13, &[Val::UInt(t_us), Val::UInt(11)])
                    .unwrap();
            }
            _ => {}
        }
        log.add_record(
            15,
            &[
                Val::UInt(t_us),
                Val::UInt(0),
                zero,
                zero,
                zero,
                Val::Float(1.2 * (2.0 * PI * 50.0 * t).sin()),
                Val::Float(0.1),
                Val::Float(-9.81),
                Val::UInt(0),
                Val::UInt(0),
                Val::Float(40.0),
                Val::UInt(1),
                Val::UInt(1),
                Val::UInt(400),
                Val::UInt(400),
            ],
        )
        .unwrap();
        if i % 40 == 0 {
            let k = i / 40;
            log.add_record(
                16,
                &[
                    Val::UInt(t_us),
                    Val::UInt(0),
                    Val::Float(3.0),
                    Val::Float(4.0),
                    Val::Float(8.5),
                    Val::UInt(0),
                ],
            )
            .unwrap();
            log.add_record(
                17,
                &[
                    Val::UInt(t_us),
                    Val::UInt(0),
                    Val::Float(0.11),
                    Val::Float(0.06),
                    Val::Float(0.02),
                    Val::Float(0.21),
                    zero,
                    zero,
                    zero,
                    zero,
                    Val::UInt(0),
                    Val::UInt(0),
                    Val::UInt(0x1ff),
                    Val::UInt(0),
                    Val::Int(0),
                ],
            )
            .unwrap();
            let curr = if k < 20 {
                0.6
            } else if k % 50 < 10 {
                32.0
            } else {
                14.0
            };
            mah += curr * 0.1 / 3.6;
            let volt = 16.4 - 0.028 * curr - 0.0003 * mah;
            log.add_record(
                18,
                &[
                    Val::UInt(t_us),
                    Val::UInt(0),
                    Val::Float(volt),
                    Val::Float(volt + 0.028 * curr),
                    Val::Float(curr),
                    Val::Float(mah),
                    zero,
                    Val::Float(31.5),
                    Val::Float(0.026),
                    Val::UInt(90),
                    Val::UInt(1),
                    Val::UInt(100),
                ],
            )
            .unwrap();
        }
    }
    log.finish()
}

#[test]
fn summary_text_and_json() {
    let log = TempFile::new("flight.bin", &flight_log());
    let output = binlog(&["summary", log.path()]);
    assert!(output.status.success());
    let text = stdout(&output);
    for needle in [
        "ArduCopter V4.6.0 (abcdef12)",
        "Duration:  19.99",
        "LOITER",
        "RC_COMMAND (1)",
        "BATTERY_FAILSAFE (4)",
        "FAILSAFE_BATT (6)  code 1 FAILSAFE_OCCURRED",
        "ARMED (10)",
        "DISARMED (11)",
        "4 PARM records, 3 unique names",
    ] {
        assert!(text.contains(needle), "missing {needle:?} in:\n{text}");
    }
    assert!(stderr(&output).is_empty());

    let report = json(&binlog(&["summary", log.path(), "--json"]));
    assert_eq!(
        keys(&report),
        [
            "command",
            "errors",
            "events",
            "file",
            "firmware",
            "message_type_count",
            "messages",
            "mode_transitions",
            "parameters",
            "parse",
            "schema_version",
            "time",
            "tool",
            "total_records",
            "vehicle",
        ]
    );
    assert_eq!(report["schema_version"], 1);
    assert_eq!(report["command"], "summary");
    assert_eq!(report["tool"]["name"], "binlog");
    assert_eq!(report["file"]["path"], log.path());
    assert_eq!(report["file"]["size_bytes"], flight_log().len());
    assert_eq!(
        keys(&report["parse"]),
        [
            "bytes_parsed",
            "bytes_total",
            "clean",
            "invalid_fmt_count",
            "records_parsed",
            "resync_bytes_skipped",
            "truncated_tail_bytes",
            "unknown_type_skips",
        ]
    );
    assert_eq!(report["parse"]["clean"], true);
    assert_eq!(report["total_records"], 10 + 1 + 4 + 3 + 2 + 1 + 8000 + 600);
    assert_eq!(report["message_type_count"], 10);
    assert_eq!(report["messages"][0]["name"], "IMU");
    assert_eq!(report["messages"][0]["count"], 8000);
    assert_eq!(report["time"]["duration_s"], 19.9975);
    assert_eq!(report["vehicle"], "copter");
    assert_eq!(report["mode_transitions"].as_array().unwrap().len(), 3);
    assert_eq!(report["mode_transitions"][2]["name"], "LAND");
    assert_eq!(
        report["mode_transitions"][2]["reason_name"],
        "BATTERY_FAILSAFE"
    );
    assert_eq!(report["errors"][0]["subsystem_name"], "FAILSAFE_BATT");
    assert_eq!(report["events"][1]["name"], "DISARMED");
    assert_eq!(report["parameters"]["total"], 4);
    assert_eq!(report["parameters"]["unique"], 3);
}

#[test]
fn health_json_schema_and_chemistry_profiles() {
    let log = TempFile::new("flight.bin", &flight_log());
    let lipo = json(&binlog(&[
        "health",
        log.path(),
        "--battery",
        "lipo",
        "--json",
    ]));
    assert_eq!(
        keys(&lipo),
        [
            "battery",
            "combined",
            "command",
            "ekf",
            "file",
            "flight",
            "overall",
            "parse",
            "schema_version",
            "tool",
            "triage",
            "verdicts",
            "vibration",
        ]
    );
    assert_eq!(lipo["schema_version"], 1);
    assert_eq!(lipo["command"], "health");
    assert_eq!(keys(&lipo["verdicts"]), ["battery", "ekf", "vibration"]);
    assert_battery_failsafe(&lipo);
    assert_eq!(lipo["verdicts"]["vibration"], "pass");
    assert_eq!(lipo["verdicts"]["ekf"], "pass");
    assert_eq!(lipo["verdicts"]["battery"], "pass");
    assert_eq!(lipo["flight"]["duration_s"], 19.9975);

    // Vibration and FFT.
    let vibration = &lipo["vibration"];
    assert_eq!(vibration["max_vibe_ms2"], 8.5);
    assert_eq!(vibration["clip_count"], 0);
    assert_eq!(vibration["vibe"][0]["samples"], 200);
    assert_eq!(vibration["accel"][0]["samples"], 8000);
    let fft = &vibration["fft"];
    assert_eq!(fft["source"], "IMU");
    assert_eq!(fft["sample_rate_hz"], 400.0);
    assert_eq!(fft["window_size"], 1024);
    assert_eq!(fft["window"], "hann");
    assert_eq!(fft["method"], "welch");
    let peak = &fft["axes"]["x"]["peaks"][0];
    assert_eq!(peak["freq_hz"], 50.0);
    assert!((peak["amp_ms2"].as_f64().unwrap() - 1.2).abs() < 0.01);
    assert!(peak["psd"].as_f64().unwrap() > 1.0);
    assert_eq!(fft["dominant"]["axis"], "x");
    assert_eq!(fft["bands"].as_array().unwrap().len(), 5);

    // Estimator.
    let ekf = &lipo["ekf"];
    assert_eq!(ekf["source"], "XKF4");
    assert_eq!(ekf["max_ratio"], 0.21);
    assert_eq!(ekf["ratios"]["sv"]["peak"], 0.11);
    assert_eq!(ekf["ratios"]["sm"]["p95"], 0.21);
    assert_eq!(ekf["flags"]["fault_status_or"], 0);
    assert_eq!(ekf["flags"]["solution_status_last"], 0x1ff);

    // Battery, LiPo limits.
    let battery = &lipo["battery"];
    assert_eq!(battery["profile"], "lipo");
    assert_eq!(battery["chemistry"], "lipo");
    assert_eq!(battery["cells"], 4);
    assert_eq!(battery["cells_source"], "detected");
    assert_eq!(battery["source"], "BAT");
    assert!((battery["ir"]["estimated_mohm"].as_f64().unwrap() - 28.0).abs() < 1.5);
    assert_eq!(battery["ir"]["logged_res_mohm"], 26.0);
    assert_eq!(battery["current"]["peak_a"], 32.0);
    let limits = &battery["thresholds"];
    assert_eq!(limits["min_cell_v"]["warn"], 3.5);
    assert_eq!(limits["min_cell_v"]["fail"], 3.3);
    assert_eq!(limits["pack_ir_mohm"]["warn"], 36.0);
    assert_eq!(limits["pack_ir_mohm"]["fail"], 64.0);
    assert_eq!(limits["sag_v"]["warn"], 1.2);
    assert_eq!(limits["sag_v"]["fail"], 2.0);
    assert_eq!(limits["cell_nominal_v"], 3.7);

    // The same flight under the Li-ion profile: other limits, same data.
    let liion = json(&binlog(&[
        "health",
        log.path(),
        "--battery",
        "liion",
        "--json",
    ]));
    let limits = &liion["battery"]["thresholds"];
    assert_eq!(liion["battery"]["chemistry"], "liion");
    assert_eq!(limits["min_cell_v"]["warn"], 3.0);
    assert_eq!(limits["min_cell_v"]["fail"], 2.75);
    assert_eq!(limits["pack_ir_mohm"]["warn"], 124.0);
    assert_eq!(limits["pack_ir_mohm"]["fail"], 184.0);
    assert_eq!(limits["sag_v"]["warn"], 2.2);
    assert_eq!(limits["sag_v"]["fail"], 3.2);
    assert_eq!(limits["cell_nominal_v"], 3.6);
    assert_eq!(liion["battery"]["ir"], lipo["battery"]["ir"]);
    assert_eq!(liion["vibration"], lipo["vibration"]);

    // Named 4S profiles fix the cell count; --cells overrides everything.
    let named = json(&binlog(&[
        "health",
        log.path(),
        "--battery",
        "liion-4s-21700",
        "--json",
    ]));
    assert_eq!(named["battery"]["cells_source"], "profile");
    assert_eq!(named["battery"]["profile"], "liion-4s-21700");
    let forced = json(&binlog(&[
        "health",
        log.path(),
        "--battery=lipo-4s",
        "--cells=5",
        "--json",
    ]));
    assert_eq!(forced["battery"]["cells"], 5);
    assert_eq!(forced["battery"]["cells_source"], "override");
    assert_eq!(
        forced["battery"]["thresholds"]["pack_ir_mohm"]["warn"],
        44.0
    );
    // 16.4 V over five cells is 3.28 V per cell at rest: a LiPo failure.
    assert_eq!(forced["verdicts"]["battery"], "fail");
    assert_eq!(forced["overall"], "fail");
}

fn assert_battery_failsafe(report: &Value) {
    assert_eq!(report["overall"], "pass");
    assert_eq!(report["combined"], "fail");
    assert_eq!(report["triage"]["timeline"], "fail");
    let event = report["triage"]["events"]
        .as_array()
        .unwrap()
        .iter()
        .find(|e| {
            e["source"] == "ERR"
                && e["subsystem"] == 6
                && e["code"] == 1
                && e["time_us"] == 20_000_000
        })
        .expect("battery failsafe");
    assert_eq!(event["label"], "FAILSAFE_OCCURRED");
}

#[test]
fn health_text() {
    let log = TempFile::new("flight.bin", &flight_log());
    let output = binlog(&["health", log.path()]);
    assert!(output.status.success());
    let text = stdout(&output);
    for needle in [
        "Overall:   PASS",
        "Combined:  FAIL",
        "timeline: ERR FAILSAFE_BATT subsystem=6 code=1 FAILSAFE_OCCURRED time_us=20000000",
        "Vibration: PASS",
        "EKF:       PASS",
        "Battery:   PASS",
        "x peaks: 50.0 Hz",
        "profile lipo (4 cells, detected)",
    ] {
        assert!(text.contains(needle), "missing {needle:?} in:\n{text}");
    }
}

#[test]
fn export_csv_and_jsonl() {
    let log = TempFile::new("flight.bin", &flight_log());

    let output = binlog(&["export", log.path(), "--type", "BAT", "--format", "csv"]);
    assert!(output.status.success(), "{}", stderr(&output));
    let text = stdout(&output);
    let lines: Vec<&str> = text.lines().collect();
    assert_eq!(lines.len(), 201);
    assert_eq!(
        lines[0],
        "TimeUS,Inst,Volt,VoltR,Curr,CurrTot,EnrgTot,Temp,Res,RemPct,H,SH"
    );
    assert_eq!(
        lines[1],
        "5000000,0,16.383196,16.399996,0.6,0.016666668,0,31.5,0.026,90,1,100"
    );
    assert!(lines.iter().all(|line| line.split(',').count() == 12));

    let output = binlog(&["export", log.path(), "--type", "BAT", "--format", "jsonl"]);
    assert!(output.status.success());
    let text = stdout(&output);
    let rows: Vec<Value> = text
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    assert_eq!(rows.len(), 200);
    assert_eq!(rows[0]["type"], "BAT");
    assert_eq!(rows[0]["TimeUS"], 5_000_000);
    assert_eq!(rows[0]["Temp"], 31.5);
    assert!((rows[0]["Volt"].as_f64().unwrap() - 16.3832).abs() < 1e-4);
    assert_eq!(rows[199]["TimeUS"], 5_000_000 + 199 * 100_000);

    // Several types in one JSON Lines stream, in log order.
    let output = binlog(&[
        "export",
        log.path(),
        "--type",
        "MODE,EV,ERR",
        "--format",
        "jsonl",
    ]);
    assert!(output.status.success());
    let text = stdout(&output);
    let kinds: Vec<String> = text
        .lines()
        .map(|l| {
            serde_json::from_str::<Value>(l).unwrap()["type"]
                .as_str()
                .unwrap()
                .to_owned()
        })
        .collect();
    assert_eq!(kinds, ["MODE", "EV", "MODE", "ERR", "MODE", "EV"]);
}

#[test]
fn export_to_a_file() {
    let log = TempFile::new("flight.bin", &flight_log());
    let out = TempFile::new("vibe.csv", &vec![b'x'; 32_768]);
    let output = binlog(&[
        "export",
        log.path(),
        "--type",
        "VIBE",
        "--format",
        "csv",
        "--output",
        out.path(),
    ]);
    assert!(output.status.success());
    assert!(output.stdout.is_empty());
    assert!(stderr(&output).contains("wrote 200 records"));
    let text = std::fs::read_to_string(out.path()).unwrap();
    assert_eq!(text.lines().count(), 201);
    assert_eq!(
        text.lines().next(),
        Some("TimeUS,IMU,VibeX,VibeY,VibeZ,Clip")
    );
    assert_eq!(text.lines().nth(1), Some("5000000,0,3,4,8.5,0"));
}

fn assert_alias_rejected(input: &TempFile, alias: &std::path::Path, original: &[u8]) {
    for format in ["csv", "jsonl"] {
        let out = binlog(&[
            "export",
            input.path(),
            "--type",
            "BAT",
            "--format",
            format,
            "--output",
            alias.to_str().unwrap(),
        ]);
        assert_eq!(std::fs::read(input.path()).unwrap(), original);
        assert_eq!(std::fs::read(alias).unwrap(), original);
        assert_eq!(out.status.code(), Some(1));
        let message = stderr(&out);
        if cfg!(windows) && alias != input.0 {
            assert!(
                message.contains("cannot create")
                    || message.contains("input and output must be different files"),
                "{message}"
            );
        } else {
            assert!(
                message.contains("input and output must be different files"),
                "{message}"
            );
        }
    }
}

#[test]
fn export_rejects_input_and_aliases_before_truncation() {
    let original = flight_log();
    let input = TempFile::new("alias.bin", &original);
    assert_alias_rejected(&input, &input.0, &original);
    let dir = input.0.parent().unwrap();
    let name = input.0.file_name().unwrap();
    assert_alias_rejected(&input, &dir.join(".").join(name), &original);
    let upper = dir.join(name.to_str().unwrap().to_ascii_uppercase());
    if upper.exists() {
        assert_alias_rejected(&input, &upper, &original);
    }
    let hard = input.0.with_extension("hard");
    std::fs::hard_link(&input.0, &hard).unwrap();
    let hard = TempFile(hard);
    assert_alias_rejected(&input, &hard.0, &original);
}

#[cfg(any(windows, unix))]
#[test]
fn export_rejects_symlink_to_input() {
    let original = flight_log();
    let input = TempFile::new("link.bin", &original);
    let link = input.0.with_extension("sym");
    #[cfg(unix)]
    std::os::unix::fs::symlink(&input.0, &link).unwrap();
    #[cfg(windows)]
    if let Err(e) = std::os::windows::fs::symlink_file(&input.0, &link) {
        if e.raw_os_error() == Some(1314) {
            eprintln!("symlink privilege unavailable");
            return;
        }
        panic!("{e}");
    }
    let link = TempFile(link);
    assert_alias_rejected(&input, &link.0, &original);
    assert_alias_rejected(&link, &input.0, &original);
}

#[test]
fn export_errors_are_clear() {
    let log = TempFile::new("flight.bin", &flight_log());
    let output = binlog(&[
        "export",
        log.path(),
        "--type",
        "BAT,VIBE",
        "--format",
        "csv",
    ]);
    assert_eq!(output.status.code(), Some(2));
    assert!(output.stdout.is_empty());
    assert!(stderr(&output).contains("CSV export takes exactly one message type (2 given)"));

    let output = binlog(&["export", log.path(), "--type", "NOPE", "--format", "jsonl"]);
    assert_eq!(output.status.code(), Some(0));
    assert!(output.stdout.is_empty());
    assert!(stderr(&output).contains("warning: no NOPE records"));

    let output = binlog(&["export", log.path(), "--format", "csv"]);
    assert_eq!(output.status.code(), Some(2));
    let output = binlog(&["export", log.path(), "--type", "BAT", "--format", "parquet"]);
    assert_eq!(output.status.code(), Some(2));
    let output = binlog(&[
        "export",
        log.path(),
        "--type",
        "BAT",
        "--format",
        "csv",
        "--output",
        "/nonexistent-dir-for-binlog-test/out.csv",
    ]);
    assert_eq!(output.status.code(), Some(1));
    assert!(stderr(&output).contains("cannot create"));
}

#[test]
fn usage_errors_and_missing_files() {
    for args in [
        &["summary", "f.bin", "--strict"][..],
        &["health", "f.bin", "--strict=true"],
        &[
            "export", "f.bin", "--type", "BAT", "--format", "csv", "--strict",
        ],
    ] {
        assert_eq!(binlog(args).status.code(), Some(2));
    }
    let output = binlog(&[]);
    assert_eq!(output.status.code(), Some(2));
    assert!(stderr(&output).contains("USAGE:"));

    let output = binlog(&["--help"]);
    assert_eq!(output.status.code(), Some(0));
    assert!(stdout(&output).contains("binlog summary <file.bin> [--json]"));

    let output = binlog(&["--version"]);
    assert_eq!(output.status.code(), Some(0));
    assert_eq!(
        stdout(&output),
        format!("binlog {}\n", env!("CARGO_PKG_VERSION"))
    );

    let output = binlog(&["summary", "/nonexistent-dir-for-binlog-test/flight.bin"]);
    assert_eq!(output.status.code(), Some(1));
    assert!(stderr(&output).contains("cannot read"));

    let log = TempFile::new("flight.bin", &flight_log());
    let output = binlog(&["health", log.path(), "--battery", "nicd"]);
    assert_eq!(output.status.code(), Some(2));
    assert!(stderr(&output).contains("unknown battery profile 'nicd'"));
    let output = binlog(&["health", log.path(), "--cells", "0"]);
    assert_eq!(output.status.code(), Some(2));
}

/// An argument that is not valid Unicode, such as a file name in an old
/// encoding, used to panic with exit code 101.
#[cfg(any(windows, unix))]
#[test]
fn arguments_that_are_not_unicode_are_a_usage_error() {
    #[cfg(unix)]
    let name = {
        use std::os::unix::ffi::OsStringExt;
        std::ffi::OsString::from_vec(b"caf\xe9.bin".to_vec())
    };
    #[cfg(windows)]
    let name = {
        use std::os::windows::ffi::OsStringExt;
        std::ffi::OsString::from_wide(&[0x63, 0xd800, 0x2e])
    };
    let output = Command::new(env!("CARGO_BIN_EXE_binlog"))
        .arg("summary")
        .arg(name)
        .output()
        .expect("run binlog");
    assert_eq!(output.status.code(), Some(2), "{}", stderr(&output));
    assert!(output.stdout.is_empty());
    assert!(stderr(&output).contains("not valid Unicode"));
}

/// The null device has no file information on Windows, which failed the
/// export with "cannot create NUL".
#[cfg(any(windows, unix))]
#[test]
fn export_to_the_null_device() {
    let log = TempFile::new("null.bin", &flight_log());
    let null = if cfg!(windows) { "NUL" } else { "/dev/null" };
    let output = binlog(&[
        "export",
        log.path(),
        "--type",
        "BAT",
        "--format",
        "csv",
        "--output",
        null,
    ]);
    assert_eq!(output.status.code(), Some(0), "{}", stderr(&output));
    assert!(stderr(&output).contains("wrote 200 records"));
}

#[test]
fn crash_logs_are_reported_not_fatal() {
    let clean = flight_log();
    // Power loss: the file stops in the middle of a record. Then a burst of
    // garbage in the middle, as a failing card would leave.
    let mut damaged = clean[..clean.len() - 11].to_vec();
    let at = damaged.len() / 2;
    damaged.splice(
        at..at,
        [0xa3u8, 0x95, 0xee, 0x00, 0xff, 0x13, 0x37].repeat(40),
    );
    let log = TempFile::new("crash.bin", &damaged);

    let report = json(&binlog(&["summary", log.path(), "--json"]));
    let parse = &report["parse"];
    assert_eq!(parse["clean"], false);
    assert!(parse["truncated_tail_bytes"].as_u64().unwrap() > 0);
    assert!(parse["resync_bytes_skipped"].as_u64().unwrap() >= 280);
    // Some of the 40 bogus markers are swallowed by the record they landed in.
    assert!(parse["unknown_type_skips"].as_u64().unwrap() >= 25);
    let total = parse["bytes_parsed"].as_u64().unwrap()
        + parse["resync_bytes_skipped"].as_u64().unwrap()
        + parse["truncated_tail_bytes"].as_u64().unwrap();
    assert_eq!(total, damaged.len() as u64);
    // At most the record under the garbage and the cut-off one are lost.
    let records = report["total_records"].as_u64().unwrap();
    assert!((8619..=8621).contains(&records), "{records}");

    let health = json(&binlog(&["health", log.path(), "--json"]));
    assert_battery_failsafe(&health);
    assert_eq!(health["parse"]["clean"], false);
    assert!(stdout(&binlog(&["summary", log.path()])).contains("damaged"));

    let output = binlog(&["export", log.path(), "--type", "BAT", "--format", "csv"]);
    assert!(output.status.success());
    assert!(stdout(&output).lines().count() >= 200);
}

#[test]
fn garbage_and_empty_files_never_panic() {
    let mut seed = 0x9e37_79b9_7f4a_7c15u64;
    let mut random = vec![0u8; 200_000];
    for byte in random.iter_mut() {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        *byte = (seed >> 24) as u8;
    }
    // Make sure there are sync markers in it, including FMT headers.
    for at in (0..random.len() - 3).step_by(997) {
        random[at] = 0xa3;
        random[at + 1] = 0x95;
        if at % 2 == 0 {
            random[at + 2] = 0x80;
        }
    }
    for (name, contents) in [("random.bin", random.as_slice()), ("empty.bin", &[][..])] {
        let log = TempFile::new(name, contents);
        for args in [
            vec!["summary", log.path(), "--json"],
            vec!["summary", log.path()],
            vec!["health", log.path(), "--json"],
            vec!["health", log.path()],
            vec!["export", log.path(), "--type", "IMU", "--format", "csv"],
            vec![
                "export",
                log.path(),
                "--type",
                "IMU,BAT",
                "--format",
                "jsonl",
            ],
        ] {
            let output = binlog(&args);
            assert_eq!(
                output.status.code(),
                Some(0),
                "{args:?}: {}",
                stderr(&output)
            );
            assert!(!stderr(&output).contains("panicked"), "{args:?}");
        }
        let report = json(&binlog(&["summary", log.path(), "--json"]));
        let parse = &report["parse"];
        let total = parse["bytes_parsed"].as_u64().unwrap()
            + parse["resync_bytes_skipped"].as_u64().unwrap()
            + parse["truncated_tail_bytes"].as_u64().unwrap();
        assert_eq!(total, contents.len() as u64);
        let health = json(&binlog(&["health", log.path(), "--json"]));
        assert!(["no_data", "pass", "warn", "fail"].contains(&health["overall"].as_str().unwrap()));
    }
}

#[test]
fn triage_checks_and_strict_exit_codes() {
    for fault in [false, true] {
        use Val::{Float, UInt};
        let mut log = LogBuilder::new();
        for (id, name, fmt, fields) in [
            (1, "MAG", "Qfff", "TimeUS,MagX,MagY,MagZ"),
            (2, "BAT", "Qff", "TimeUS,Curr,Volt"),
            (3, "RCOU", "QHH", "TimeUS,C1,C2"),
            (4, "XKF4", "QBB", "TimeUS,C,PI"),
            (5, "ERR", "QBB", "TimeUS,Subsys,ECode"),
            (6, "EV", "QB", "TimeUS,Id"),
        ] {
            log.add_format(id, name, fmt, fields).unwrap();
        }
        add_banner(&mut log, "ArduCopter");
        for i in 0..12 {
            let t = i * 100_000;
            let amps = i as f64;
            log.add_record(
                1,
                &[
                    UInt(t + 1000),
                    Float(if fault { 300.0 + 20.0 * amps } else { 300.0 }),
                    Float(0.0),
                    Float(0.0),
                ],
            )
            .unwrap();
            log.add_record(
                2,
                &[
                    UInt(t),
                    Float(amps),
                    Float(if fault && i == 8 { 11.0 } else { 16.0 }),
                ],
            )
            .unwrap();
            log.add_record(
                3,
                &[UInt(t), UInt(1500), UInt(if fault { 1980 } else { 1550 })],
            )
            .unwrap();
            log.add_record(4, &[UInt(t), UInt(i % 2), UInt(u64::from(fault && i >= 8))])
                .unwrap();
        }
        log.add_record(5, &[UInt(10), UInt(6), UInt(u64::from(fault))])
            .unwrap();
        log.add_record(6, &[UInt(20), UInt(if fault { 54 } else { 10 })])
            .unwrap();
        let file = TempFile::new("triage.bin", &log.finish());
        let out = binlog(&["health", file.path(), "--cells", "4", "--json", "--strict"]);
        assert_eq!(out.status.code(), Some(if fault { 3 } else { 0 }));
        let report: Value = serde_json::from_slice(&out.stdout).unwrap();
        let triage = &report["triage"];
        for (check, bad) in [
            ("timeline", "fail"),
            ("saturation", "warn"),
            ("voltage_dips", "fail"),
            ("compass", "warn"),
        ] {
            assert_eq!(triage[check], if fault { bad } else { "pass" }, "{check}");
        }
        assert_eq!(triage["paired_samples"], 12);
        assert_eq!(
            triage["events"].as_array().unwrap().len(),
            if fault { 3 } else { 2 }
        );
        assert_eq!(triage["thresholds"]["ceiling_us"], 1950);
        assert_eq!(
            triage["reasons"].as_array().unwrap().len(),
            if fault { 4 } else { 0 }
        );
        if fault {
            let text = stdout(&binlog(&["health", file.path()]));
            for needle in [
                "time_us=10 (+2 more)",
                "correlation=1.0000 paired_samples=12",
                "31.25% dip_time_us=800000",
                "ceiling_samples=12 max_spread_us=480",
            ] {
                assert!(text.contains(needle), "{text}");
            }
            assert_eq!(triage["events"][2]["previous_lane"], 0);
        }
    }
    let mut log = LogBuilder::new();
    log.add_format(1, "RCOU", "H", "C1").unwrap();
    log.add_record(1, &[Val::UInt(1990)]).unwrap();
    add_banner(&mut log, "ArduCopter");
    let warn = TempFile::new("warn.bin", &log.finish());
    let text = binlog(&["health", warn.path(), "--strict"]);
    assert_eq!(text.status.code(), Some(3));
    assert!(stdout(&text).contains("PWM saturation: WARN"));
    assert!(binlog(&["health", warn.path()]).status.success());
    let empty = TempFile::new("empty.bin", &[]);
    assert!(binlog(&["health", empty.path(), "--strict"])
        .status
        .success());
}

#[test]
fn fence_breach_masks_and_resolution() {
    for code in [0, 1, 2, 3, 4, 8, 16, 128, 255] {
        let mut log = LogBuilder::new();
        log.add_format(14, "ERR", "QBB", "TimeUS,Subsys,ECode")
            .unwrap();
        log.add_record(14, &[Val::UInt(100), Val::UInt(9), Val::UInt(code)])
            .unwrap();
        let file = TempFile::new("fence.bin", &log.finish());
        let output = binlog(&["health", file.path(), "--strict", "--json"]);
        let report: Value = serde_json::from_slice(&output.stdout).unwrap();
        assert_eq!(
            report["triage"]["timeline"],
            if code == 0 { "pass" } else { "fail" }
        );
        let summary = json(&binlog(&["summary", file.path(), "--json"]));
        assert_eq!(
            summary["errors"][0]["code_name"],
            report["triage"]["events"][0]["label"]
        );
        assert_eq!(report["triage"]["events"][0]["code"], code);
        assert_eq!(
            report["triage"]["events"][0]["label"],
            if code == 0 {
                "FAILSAFE_RESOLVED"
            } else {
                "FAILSAFE_OCCURRED"
            }
        );
        assert_eq!(output.status.code(), Some(if code == 0 { 0 } else { 3 }));
    }
}

#[test]
fn voltage_dip_boundaries() {
    for (volts, elapsed, expected) in [
        (0.0, 100_000, "no_data"),
        (0.5, 100_000, "no_data"),
        (0.51, 100_000, "fail"),
        (10.81, 1_000_000, "pass"),
        (10.8, 1_000_000, "warn"),
        (9.61, 1_000_000, "warn"),
        (9.6, 1_000_000, "fail"),
        (9.0, 1_000_001, "no_data"),
    ] {
        let mut log = LogBuilder::new();
        log.add_format(2, "BAT", "Qf", "TimeUS,Volt").unwrap();
        log.add_record(2, &[Val::UInt(0), Val::Float(12.0)])
            .unwrap();
        log.add_record(2, &[Val::UInt(elapsed), Val::Float(volts)])
            .unwrap();
        let file = TempFile::new("dip.bin", &log.finish());
        let report = json(&binlog(&["health", file.path(), "--json"]));
        assert_eq!(report["triage"]["voltage_dips"], expected, "{volts}");
        assert_eq!(
            report["triage"]["dip_time_us"].is_number(),
            matches!(expected, "warn" | "fail")
        );
    }
}

fn add_banner(log: &mut LogBuilder, banner: &str) {
    log.add_format(90, "MSG", "Z", "Message").unwrap();
    log.add_record(90, &[Val::Str(banner)]).unwrap();
}

fn strict(log: LogBuilder, expected: &str) -> Value {
    let f = TempFile::new("strict.bin", &log.finish());
    let out = binlog(&["health", f.path(), "--strict", "--json"]);
    assert_eq!(
        out.status.code(),
        Some(if matches!(expected, "warn" | "fail") {
            3
        } else {
            0
        })
    );
    let report: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(report["combined"], expected);
    report
}

#[test]
fn saturation_requires_copter_banner() {
    for banner in ["ArduPlane", "ArduRover", "ArduSub", "unknown", ""] {
        let mut log = LogBuilder::new();
        log.add_format(1, "RCOU", "H", "C3").unwrap();
        log.add_record(1, &[Val::UInt(1950)]).unwrap();
        if !banner.is_empty() {
            add_banner(&mut log, banner);
        }
        let report = strict(log, "no_data");
        assert_eq!(report["triage"]["saturation"], "no_data");
        assert_eq!(report["triage"]["ceiling_samples"], 0);
    }
}

#[test]
fn isolated_timeline_grades() {
    for (sub, code, grade, label) in [
        (10, 0, "warn", "MODE_CHANGE_FAILED"),
        (12, 1, "fail", "CRASH"),
        (12, 2, "fail", "LOSS_OF_CONTROL"),
        (6, 1, "fail", "FAILSAFE_OCCURRED"),
        (6, 0, "pass", "FAILSAFE_RESOLVED"),
        (19, 1, "fail", "FAILSAFE_OCCURRED"),
        (19, 0, "pass", "FAILSAFE_RESOLVED"),
        (3, 4, "warn", "UNHEALTHY"),
        (0, 19, "warn", "LOST_GPS"),
        (0, 34, "warn", "AUTOTUNE_FAILED"),
        (0, 59, "warn", "ROTOR_SPEED_BELOW_CRITICAL"),
        (0, 51, "fail", "PARACHUTE_RELEASED"),
        (0, 54, "fail", "MOTORS_EMERGENCY_STOPPED"),
        (0, 10, "pass", "ARMED"),
    ] {
        let mut log = LogBuilder::new();
        if sub == 0 {
            log.add_format(1, "EV", "QB", "TimeUS,Id").unwrap();
            log.add_record(1, &[Val::UInt(20), Val::UInt(code)])
                .unwrap();
        } else {
            log.add_format(1, "ERR", "QBB", "TimeUS,Subsys,ECode")
                .unwrap();
            log.add_record(1, &[Val::UInt(20), Val::UInt(sub), Val::UInt(code)])
                .unwrap();
        }
        let r = strict(log, grade);
        assert_eq!(r["overall"], "no_data");
        assert_eq!(r["triage"]["timeline"], grade);
        assert_eq!(r["triage"]["events"][0]["label"], label);
        assert_eq!(r["triage"]["events"][0]["verdict"], grade);
    }
}

#[test]
fn timeline_prefers_timed_failures_and_counts_only_triggers() {
    use Val::UInt;
    let mut log = LogBuilder::new();
    log.add_format(1, "EV", "B", "Id").unwrap();
    log.add_record(1, &[UInt(54)]).unwrap();
    log.add_format(2, "ERR", "QBB", "TimeUS,Subsys,ECode")
        .unwrap();
    for (time, code) in [(30, 0), (20, 1), (10, 1)] {
        log.add_record(2, &[UInt(time), UInt(6), UInt(code)])
            .unwrap();
    }
    let report = strict(log, "fail");
    let triage = &report["triage"];
    assert_eq!(triage["events"].as_array().unwrap().len(), 4);
    assert_eq!(triage["events"][3]["source"], "EV");
    assert!(triage["events"][3]["time_us"].is_null());
    assert!(triage["reasons"][0]
        .as_str()
        .unwrap()
        .ends_with("time_us=10 (+2 more)"));
}

#[test]
fn untimed_lanes_cannot_create_switches() {
    use Val::UInt;
    for (lane, grade) in [(0, "pass"), (1, "warn")] {
        let mut log = LogBuilder::new();
        log.add_format(1, "XKF4", "QB", "TimeUS,PI").unwrap();
        log.add_record(1, &[UInt(100), UInt(0)]).unwrap();
        log.add_format(1, "XKF4", "B", "PI").unwrap();
        log.add_record(1, &[UInt(1)]).unwrap();
        log.add_format(1, "XKF4", "QB", "TimeUS,PI").unwrap();
        log.add_record(1, &[UInt(200), UInt(lane)]).unwrap();
        let report = strict(log, grade);
        let events = report["triage"]["events"].as_array().unwrap();
        assert_eq!(events.len() as u64, lane);
        if lane == 1 {
            assert_eq!(events[0]["time_us"], 200);
        }
    }
}

#[test]
fn compass_correlation_includes_both_thresholds() {
    use Val::{Float, UInt};
    for (last, expected) in [(57.000001, "pass"), (56.999999, "warn"), (57.0, "warn")] {
        for sign in [1.0, -1.0] {
            let mut log = LogBuilder::new();
            log.add_format(1, "MAG", "Qddd", "TimeUS,MagX,MagY,MagZ")
                .unwrap();
            log.add_format(2, "BAT", "Qd", "TimeUS,Curr").unwrap();
            for i in 0..8 {
                let field = [43.0, 49.0, 51.0, last][i % 4];
                let amps = 1.0 + sign * [-1.0, -1.0, 1.0, 1.0][i % 4];
                log.add_record(1, &[UInt(i as u64), Float(field), Float(0.0), Float(0.0)])
                    .unwrap();
                log.add_record(2, &[UInt(i as u64), Float(amps)]).unwrap();
            }
            let report = strict(log, expected);
            let triage = &report["triage"];
            assert_eq!(triage["compass"], expected);
            if last == 57.0 {
                assert_eq!(triage["correlation"], sign * 0.8);
            }
        }
    }
}

#[test]
fn compass_rejects_overflow_without_losing_finite_correlations() {
    use Val::{Float, UInt};
    for (scale, grade) in [
        (1.0, "warn"),
        (5e153, "warn"),
        (1e155, "no_data"),
        (1.5e308, "no_data"),
    ] {
        let mut log = LogBuilder::new();
        log.add_format(1, "MAG", "Qddd", "TimeUS,MagX,MagY,MagZ")
            .unwrap();
        log.add_format(2, "BAT", "Qd", "TimeUS,Curr").unwrap();
        for i in 0..8 {
            let x = scale * (0.5 + i as f64 / 16.0);
            log.add_record(1, &[UInt(i), Float(x), Float(x), Float(x)])
                .unwrap();
            log.add_record(2, &[UInt(i), Float(i as f64)]).unwrap();
        }
        let report = strict(log, grade);
        let triage = &report["triage"];
        assert_eq!(triage["compass"], grade);
        if grade == "warn" {
            assert!(triage["correlation"].as_f64().unwrap() > 0.999);
        } else {
            assert!(triage["correlation"].is_null());
        }
    }
}

#[test]
fn lane_switches_follow_time_per_family() {
    let mut log = LogBuilder::new();
    log.add_format(1, "XKF4", "QB", "TimeUS,PI").unwrap();
    log.add_format(2, "NKF4", "QB", "TimeUS,PI").unwrap();
    for (id, t, lane) in [
        (1, 100, 0),
        (2, 50, 2),
        (1, 300, 1),
        (1, 200, 0),
        (2, 250, 0),
    ] {
        log.add_record(id, &[Val::UInt(t), Val::UInt(lane)])
            .unwrap();
    }
    let r = strict(log, "warn");
    let events = r["triage"]["events"].as_array().unwrap();
    assert_eq!(events.len(), 2);
    for (e, source, time, prev, next) in [
        (&events[0], "NKF4", 250, 2, 0),
        (&events[1], "XKF4", 300, 0, 1),
    ] {
        assert_eq!(e["source"], source);
        assert_eq!(e["time_us"], time);
        assert_eq!(e["previous_lane"], prev);
        assert_eq!(e["code"], next);
    }
}

#[test]
fn legacy_compass_pairing_bounds() {
    use Val::{Int, UInt};
    for (count, delta, gap, expected, paired) in [
        (8, 200, 250_000, "warn", 8),
        (7, 200, 0, "no_data", 7),
        (8, 199, 0, "no_data", 8),
        (8, 200, 250_001, "no_data", 0),
        (8, -200, 0, "no_data", 4),
    ] {
        let mut log = LogBuilder::new();
        log.add_format(1, "CURR", "Qh", "TimeUS,Curr").unwrap();
        log.add_format(2, "MAG", "QBhhh", "TimeUS,I,MagX,MagY,MagZ")
            .unwrap();
        for i in 0..count {
            let t = i * 1_000_000;
            let high = (i % 2) as i64;
            log.add_record(1, &[UInt(t), Int(high * delta)]).unwrap();
            for instance in [0, 1] {
                log.add_record(
                    2,
                    &[
                        UInt(t + gap),
                        UInt(instance),
                        Int(300 + high * 100),
                        Int(0),
                        Int(0),
                    ],
                )
                .unwrap();
            }
        }
        let r = strict(log, expected);
        assert_eq!(r["triage"]["compass"], expected);
        assert_eq!(r["triage"]["paired_samples"], paired);
    }
}

#[test]
fn strict_uses_combined_for_core_and_triage_only_faults() {
    for (volts, core, dip, combined, exit) in [
        (vec![16.0, 14.4], "no_data", "warn", "warn", 3),
        (vec![12.0; 10], "fail", "pass", "fail", 3),
        (vec![16.0; 10], "pass", "pass", "pass", 0),
    ] {
        let mut log = LogBuilder::new();
        log.add_format(1, "BAT", "Qf", "TimeUS,Volt").unwrap();
        for (i, v) in volts.into_iter().enumerate() {
            log.add_record(1, &[Val::UInt(i as u64 * 100_000), Val::Float(v)])
                .unwrap();
        }
        let file = TempFile::new("four-cell.bin", &log.finish());
        let out = binlog(&[
            "health",
            file.path(),
            "--battery",
            "lipo",
            "--cells",
            "4",
            "--strict",
            "--json",
        ]);
        let report: Value = serde_json::from_slice(&out.stdout).unwrap();
        assert_eq!(report["overall"], core);
        assert_eq!(report["triage"]["voltage_dips"], dip);
        assert_eq!(report["combined"], combined);
        assert_eq!(out.status.code(), Some(exit));
    }
}

/// A short flight for `binlog diff`: 10 Hz VIBE with the given Z level,
/// parameters and errors.
fn diff_log(vibe_z: f64, gain: f64, errors: u64) -> Vec<u8> {
    let mut log = LogBuilder::new();
    log.add_format(10, "MSG", "QZ", "TimeUS,Message").unwrap();
    log.add_format(11, "PARM", "QNff", "TimeUS,Name,Value,Default")
        .unwrap();
    log.add_format(14, "ERR", "QBB", "TimeUS,Subsys,ECode")
        .unwrap();
    log.add_format(16, "VIBE", "QBfffI", "TimeUS,IMU,VibeX,VibeY,VibeZ,Clip")
        .unwrap();
    let banner = Val::Str("ArduCopter V4.6.0 (abcdef12)");
    log.add_record(10, &[Val::UInt(1_000_000), banner]).unwrap();
    for (name, value) in [("ATC_RAT_RLL_P", gain), ("LOG_BITMASK", 65535.0)] {
        let row = [
            Val::UInt(1_000_000),
            Val::Str(name),
            Val::Float(value),
            Val::Float(0.0),
        ];
        log.add_record(11, &row).unwrap();
    }
    for i in 0..errors {
        let row = [Val::UInt(2_000_000 + i), Val::UInt(16), Val::UInt(2)];
        log.add_record(14, &row).unwrap();
    }
    for i in 0..100u64 {
        let row = [
            Val::UInt(1_000_000 + i * 100_000),
            Val::UInt(0),
            Val::Float(2.0),
            Val::Float(3.0),
            Val::Float(vibe_z),
            Val::UInt(0),
        ];
        log.add_record(16, &row).unwrap();
    }
    log.finish()
}

#[test]
fn diff_exit_codes_and_json() {
    let baseline = TempFile::new("diff-base.bin", &diff_log(8.0, 0.135, 0));
    let same = TempFile::new("diff-same.bin", &diff_log(8.0, 0.135, 0));
    let worse = TempFile::new("diff-worse.bin", &diff_log(45.0, 0.2, 1));

    // No regression: exit 0, in text and in JSON.
    let output = binlog(&["diff", baseline.path(), same.path()]);
    assert_eq!(output.status.code(), Some(0), "{}", stderr(&output));
    let text = stdout(&output);
    assert!(text.contains("Result:    PASS (no regression, tolerance 25 %)"));
    assert!(text.contains("Parameters: 0 changed, 0 added, 0 removed, 2 unchanged"));
    assert!(stderr(&output).is_empty());
    let report = json(&binlog(&["diff", baseline.path(), same.path(), "--json"]));
    assert_eq!(report["result"], "pass");
    assert_eq!(report["regressions"].as_array().unwrap().len(), 0);

    // A regression: exit 3, the report still complete on standard output.
    let output = binlog(&["diff", baseline.path(), worse.path()]);
    assert_eq!(output.status.code(), Some(3), "{}", stderr(&output));
    let text = stdout(&output);
    assert!(
        text.contains("Result:    REGRESSION (3 found, tolerance 25 %)"),
        "{text}"
    );
    assert!(text.contains("  ! vibration verdict: pass -> warn"));
    assert!(text.contains("  ~ ATC_RAT_RLL_P    0.135 -> 0.2"));
    assert!(stderr(&output).is_empty());

    let output = binlog(&["diff", baseline.path(), worse.path(), "--json"]);
    assert_eq!(output.status.code(), Some(3));
    let report: Value = serde_json::from_slice(&output.stdout).expect("stdout is JSON");
    assert_eq!(
        keys(&report),
        [
            "baseline",
            "candidate",
            "command",
            "errors",
            "events",
            "fft_peaks",
            "metrics",
            "modes",
            "notes",
            "parameters",
            "regressions",
            "result",
            "schema_version",
            "tolerance_pct",
            "tool",
            "verdicts",
        ]
    );
    assert_eq!(report["schema_version"], 1);
    assert_eq!(report["command"], "diff");
    assert_eq!(report["result"], "regression");
    assert_eq!(report["baseline"]["file"]["path"], baseline.path());
    assert_eq!(report["candidate"]["overall"], "warn");
    assert_eq!(report["errors"][0]["candidate"], 1);
    assert_eq!(report["parameters"]["changed"][0]["candidate"], 0.2);
    let vibe = report["metrics"]
        .as_array()
        .unwrap()
        .iter()
        .find(|m| m["id"] == "vibration.max_vibe_ms2")
        .unwrap();
    assert_eq!(
        keys(vibe),
        [
            "allowed_delta",
            "baseline",
            "candidate",
            "delta",
            "delta_pct",
            "direction",
            "id",
            "status",
            "unit",
        ]
    );
    assert_eq!(
        (&vibe["baseline"], &vibe["candidate"]),
        (&8.0.into(), &45.0.into())
    );
    assert_eq!(vibe["status"], "regressed");

    // The same two files give the same bytes, run after run.
    let again = binlog(&["diff", baseline.path(), worse.path(), "--json"]);
    assert_eq!(output.stdout, again.stdout);

    // Loosening the tolerance does not hide a verdict or a new error.
    let output = binlog(&["diff", baseline.path(), worse.path(), "--tolerance", "1000"]);
    assert_eq!(output.status.code(), Some(3));
    assert!(stdout(&output).contains("REGRESSION (2 found"));
    // The improved direction passes.
    let output = binlog(&["diff", worse.path(), baseline.path()]);
    assert_eq!(output.status.code(), Some(0));
}

#[test]
fn diff_input_and_usage_errors() {
    let log = TempFile::new("diff-ok.bin", &diff_log(8.0, 0.135, 0));
    let empty = TempFile::new("diff-empty.bin", b"");
    let text = TempFile::new("diff-text.bin", b"this is not a DataFlash log\n");

    // Unreadable input: exit 1, whichever side it is.
    for args in [
        ["diff", log.path(), "/nonexistent/dir/missing.bin"],
        ["diff", "/nonexistent/dir/missing.bin", log.path()],
    ] {
        let output = binlog(&args);
        assert_eq!(output.status.code(), Some(1));
        assert!(output.stdout.is_empty());
        assert!(stderr(&output).contains("cannot read /nonexistent/dir/missing.bin"));
    }
    // A file without records is not a log: exit 1, not a silent pass.
    for other in [&empty, &text] {
        for args in [
            ["diff", log.path(), other.path(), "--json"],
            ["diff", other.path(), log.path(), "--json"],
        ] {
            let output = binlog(&args);
            assert_eq!(output.status.code(), Some(1), "{args:?}");
            assert!(output.stdout.is_empty());
            assert!(stderr(&output).contains("holds no DataFlash records"));
        }
    }
    // Usage errors: exit 2 with the help text.
    for args in [
        vec!["diff"],
        vec!["diff", log.path()],
        vec!["diff", log.path(), log.path(), log.path()],
        vec!["diff", log.path(), log.path(), "--tolerance", "lots"],
        vec!["diff", log.path(), log.path(), "--format", "csv"],
    ] {
        let output = binlog(&args);
        assert_eq!(output.status.code(), Some(2), "{args:?}");
        assert!(output.stdout.is_empty());
        assert!(stderr(&output).contains("USAGE:"));
    }
}

/// Ten seconds of `XKF4` with the four ratios at one constant value.
fn ekf_log(ratio: f64) -> Vec<u8> {
    let mut log = LogBuilder::new();
    log.add_format(17, "XKF4", "QBffffHBIb", "TimeUS,C,SV,SP,SH,SM,FS,TS,SS,PI")
        .unwrap();
    for i in 0..100u64 {
        let row = [
            Val::UInt(1_000_000 + i * 100_000),
            Val::UInt(0),
            Val::Float(ratio),
            Val::Float(ratio),
            Val::Float(ratio),
            Val::Float(ratio),
            Val::UInt(0),
            Val::UInt(0),
            Val::UInt(0x1ff),
            Val::Int(0),
        ];
        log.add_record(17, &row).unwrap();
    }
    log.finish()
}

/// Ratios that are NaN in every record were reported as zero, and `diff`
/// compared the zero: a dead estimator log looked better than a good one.
#[test]
fn ekf_ratios_that_are_all_nan_are_absent_and_not_compared() {
    let dead = TempFile::new("ekf-nan.bin", &ekf_log(f64::NAN));
    let good = TempFile::new("ekf-good.bin", &ekf_log(0.3));

    let ekf = &json(&binlog(&["health", dead.path(), "--json"]))["ekf"];
    assert_eq!(ekf["verdict"], "no_data");
    assert!(ekf["max_ratio"].is_null(), "{ekf}");
    assert!(ekf["ratios"].is_null(), "{ekf}");
    assert!(ekf["cores"][0]["ratios"]["sv"].is_null(), "{ekf}");
    assert_eq!(ekf["samples"], 100);
    let text = stdout(&binlog(&["health", dead.path()]));
    assert!(text.contains("SV velocity      n/a"), "{text}");
    assert!(!text.contains("peak 0.000"), "{text}");
    assert!(text.contains("SS (solution) last 0x1ff"), "{text}");

    for (a, b, absent) in [
        (&good, &dead, "candidate"),
        (&dead, &good, "baseline"),
        (&dead, &dead, "candidate"),
    ] {
        let output = binlog(&["diff", a.path(), b.path(), "--json"]);
        assert_eq!(output.status.code(), Some(0), "{}", stderr(&output));
        let report = json(&output);
        for id in ["ekf.sv_peak", "ekf.sp_peak", "ekf.sh_peak", "ekf.sm_peak"] {
            let metrics = report["metrics"].as_array().unwrap();
            let metric = metrics.iter().find(|m| m["id"] == id).unwrap();
            assert_eq!(metric["status"], "not_comparable", "{metric}");
            assert!(metric[absent].is_null(), "{metric}");
            assert!(metric["delta"].is_null(), "{metric}");
        }
    }
}
