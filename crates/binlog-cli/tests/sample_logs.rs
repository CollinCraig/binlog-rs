//! The `binlog` binary on the two ArduCopter SITL logs in `examples/logs/`,
//! so the commands shown in the README keep working on them.
//!
//! The logs live in the repository, not in the published crate; the tests
//! are skipped (with a note on standard error) when they are absent.

use std::path::PathBuf;
use std::process::{Command, Output};

use serde_json::Value;

fn sample(name: &str) -> Option<String> {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/logs")
        .join(name);
    if path.is_file() {
        Some(path.to_str().expect("path is UTF-8").to_owned())
    } else {
        eprintln!("skipped: {} not found", path.display());
        None
    }
}

fn binlog(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_binlog"))
        .args(args)
        .output()
        .expect("run binlog")
}

fn json(output: &Output) -> Value {
    serde_json::from_slice(&output.stdout).expect("stdout is JSON")
}

#[test]
fn sample_logs_parse_clean() {
    for name in ["sitl_hover.bin", "sitl_hover_gps_dropout.bin"] {
        let Some(log) = sample(name) else { return };
        let out = binlog(&["summary", &log, "--json"]);
        assert!(out.status.success(), "{name}");
        let report = json(&out);
        assert_eq!(report["parse"]["clean"], true, "{name}");
        assert!(report["total_records"].as_u64().unwrap() > 10_000, "{name}");
    }
}

#[test]
fn hover_passes_health_and_dropout_does_not() {
    let (Some(hover), Some(dropout)) = (
        sample("sitl_hover.bin"),
        sample("sitl_hover_gps_dropout.bin"),
    ) else {
        return;
    };
    let out = binlog(&["health", &hover, "--strict", "--json"]);
    assert_eq!(out.status.code(), Some(0));
    let report = json(&out);
    assert_eq!(report["overall"], "pass");
    assert_eq!(report["combined"], "pass");

    let out = binlog(&["health", &dropout, "--strict", "--json"]);
    assert_eq!(out.status.code(), Some(3));
    assert_eq!(json(&out)["ekf"]["verdict"], "warn");
}

#[test]
fn diff_of_the_sample_logs_is_a_regression() {
    let (Some(hover), Some(dropout)) = (
        sample("sitl_hover.bin"),
        sample("sitl_hover_gps_dropout.bin"),
    ) else {
        return;
    };
    let out = binlog(&["diff", &hover, &dropout, "--json"]);
    assert_eq!(out.status.code(), Some(3));
    let report = json(&out);
    assert_eq!(report["result"], "regression");
    let ekf = report["verdicts"]
        .as_array()
        .unwrap()
        .iter()
        .find(|v| v["subsystem"] == "ekf")
        .expect("ekf verdict");
    assert_eq!(ekf["change"], "worse");

    // A log against itself never regresses.
    let out = binlog(&["diff", &hover, &hover]);
    assert_eq!(out.status.code(), Some(0));
}

#[test]
fn export_of_a_sample_log_writes_csv() {
    let Some(hover) = sample("sitl_hover.bin") else {
        return;
    };
    let out = binlog(&["export", &hover, "--type", "BAT", "--format", "csv"]);
    assert!(out.status.success());
    let text = String::from_utf8(out.stdout).expect("CSV is UTF-8");
    let mut lines = text.lines();
    assert!(lines.next().unwrap().starts_with("TimeUS,Inst,Volt,"));
    assert_eq!(lines.count(), 791);
}
