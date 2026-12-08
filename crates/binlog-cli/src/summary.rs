//! `binlog summary`: what is in a log.

use std::collections::{BTreeMap, HashSet};
use std::fmt::Write as _;

use binlog_core::{FormatDef, Reader};
use serde::Serialize;

use crate::common::{
    round_to, FileInfo, ParseInfo, TimeField, TimeRange, ToolInfo, SCHEMA_VERSION,
};
use crate::names::{error_code_name, error_subsystem_name, event_name, mode_reason_name, Vehicle};

/// The complete `summary` report. Its JSON form is the stable output of
/// `binlog summary --json`.
#[derive(Debug, Clone, Serialize)]
pub struct SummaryReport {
    /// Version of this document layout.
    pub schema_version: u32,
    /// Program that wrote the report.
    pub tool: ToolInfo,
    /// Always `"summary"`.
    pub command: &'static str,
    /// Input file.
    pub file: FileInfo,
    /// Parse and recovery statistics.
    pub parse: ParseInfo,
    /// Number of records in the log, `FMT` records included.
    pub total_records: u64,
    /// Number of distinct message names that occur.
    pub message_type_count: usize,
    /// Record count per message name, most frequent first.
    pub messages: Vec<MessageCount>,
    /// Timestamps and duration.
    pub time: TimeInfo,
    /// Vehicle type from the firmware banner (`copter`, `plane`, ...).
    pub vehicle: Option<&'static str>,
    /// Firmware banner from the first matching `MSG` record.
    pub firmware: Option<String>,
    /// `MODE` records in log order.
    pub mode_transitions: Vec<ModeTransition>,
    /// `ERR` records in log order.
    pub errors: Vec<ErrorEvent>,
    /// `EV` records in log order.
    pub events: Vec<Event>,
    /// `PARM` statistics.
    pub parameters: ParameterInfo,
}

/// Record count of one message name.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct MessageCount {
    /// Message name.
    pub name: String,
    /// Message type id (the last one used, if the name was redefined).
    pub type_id: u8,
    /// Number of records.
    pub count: u64,
    /// Bytes taken by these records, headers included.
    pub bytes: u64,
}

/// Time span of a log.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct TimeInfo {
    /// Smallest `TimeUS` in the log, microseconds since boot.
    pub first_time_us: Option<u64>,
    /// Largest `TimeUS` in the log.
    pub last_time_us: Option<u64>,
    /// Seconds between the two.
    pub duration_s: Option<f64>,
}

/// One `MODE` record.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ModeTransition {
    /// Timestamp in microseconds since boot.
    pub time_us: u64,
    /// Seconds since the first timestamp of the log.
    pub time_s: f64,
    /// Mode number.
    pub mode: u64,
    /// Mode name, if the vehicle type is known and the number is in its table.
    pub name: Option<&'static str>,
    /// Reason number (`ModeReason`).
    pub reason: Option<u64>,
    /// Reason name.
    pub reason_name: Option<&'static str>,
}

/// One `ERR` record.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ErrorEvent {
    /// Timestamp in microseconds since boot.
    pub time_us: u64,
    /// Seconds since the first timestamp of the log.
    pub time_s: f64,
    /// Subsystem number (`LogErrorSubsystem`).
    pub subsystem: u64,
    /// Subsystem name.
    pub subsystem_name: Option<&'static str>,
    /// Error code.
    pub code: u64,
    /// Meaning of the code for this subsystem.
    pub code_name: Option<&'static str>,
}

/// One `EV` record.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Event {
    /// Timestamp in microseconds since boot.
    pub time_us: u64,
    /// Seconds since the first timestamp of the log.
    pub time_s: f64,
    /// Event id (`LogEvent`).
    pub id: u64,
    /// Event name.
    pub name: Option<&'static str>,
}

/// `PARM` statistics.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct ParameterInfo {
    /// Number of `PARM` records.
    pub total: u64,
    /// Number of distinct parameter names.
    pub unique: u64,
}

#[derive(Debug, Clone, Copy)]
enum Kind {
    Other,
    Mode { mode: usize, reason: Option<usize> },
    Err { subsystem: usize, code: usize },
    Ev { id: usize },
    Parm { name: usize },
    Msg { text: usize },
}

/// What to do with the records of one layout, resolved once per layout.
#[derive(Debug, Clone)]
struct Plan {
    name: String,
    type_id: u8,
    length: u64,
    count: u64,
    time: Option<TimeField>,
    kind: Kind,
}

impl Plan {
    fn new(format: &FormatDef) -> Self {
        let index = |name: &str| format.field_index(name);
        let kind = match format.name() {
            // `ModeNum` is the number; in old logs `Mode` held it.
            "MODE" => index("ModeNum").or(index("Mode")).map(|mode| Kind::Mode {
                mode,
                reason: index("Rsn"),
            }),
            "ERR" => index("Subsys")
                .zip(index("ECode"))
                .map(|(subsystem, code)| Kind::Err { subsystem, code }),
            "EV" => index("Id").map(|id| Kind::Ev { id }),
            "PARM" => index("Name").map(|name| Kind::Parm { name }),
            "MSG" => index("Message").map(|text| Kind::Msg { text }),
            _ => None,
        };
        Self {
            name: format.name().to_owned(),
            type_id: format.type_id(),
            length: format.length() as u64,
            count: 0,
            time: TimeField::find(format),
            kind: kind.unwrap_or(Kind::Other),
        }
    }
}

/// Reads a log image and builds its summary.
pub fn summarize(data: &[u8], path: &str) -> SummaryReport {
    let mut reader = Reader::new(data);
    let mut plans: Vec<Option<Plan>> = Vec::new();
    let mut time = TimeRange::default();
    let mut modes: Vec<(u64, u64, Option<u64>)> = Vec::new();
    let mut errors: Vec<(u64, u64, u64)> = Vec::new();
    let mut events: Vec<(u64, u64)> = Vec::new();
    let mut parm_total = 0u64;
    let mut parm_names: HashSet<&[u8]> = HashSet::new();
    let mut firmware: Option<String> = None;
    let mut vehicle: Option<Vehicle> = None;

    while let Some(record) = reader.next_record() {
        let format = record.format();
        let slot = format.serial() as usize;
        if slot >= plans.len() {
            plans.resize(slot + 1, None);
        }
        let plan = plans[slot].get_or_insert_with(|| Plan::new(format));
        plan.count += 1;
        let stamp = plan.time.and_then(|field| field.read(&record));
        if let Some(stamp) = stamp {
            time.add(stamp);
        }
        let stamp = stamp.unwrap_or(0);
        match plan.kind {
            Kind::Other => {}
            Kind::Mode { mode, reason } => {
                if let Some(number) = record.u64(mode) {
                    modes.push((stamp, number, reason.and_then(|r| record.u64(r))));
                }
            }
            Kind::Err { subsystem, code } => {
                if let (Some(subsystem), Some(code)) = (record.u64(subsystem), record.u64(code)) {
                    errors.push((stamp, subsystem, code));
                }
            }
            Kind::Ev { id } => {
                if let Some(id) = record.u64(id) {
                    events.push((stamp, id));
                }
            }
            Kind::Parm { name } => {
                parm_total += 1;
                // The name is a slice of the log buffer: nothing is copied.
                if let Some(name) = record.bytes(name) {
                    parm_names.insert(name);
                }
            }
            Kind::Msg { text } => {
                if vehicle.is_none() {
                    if let Some(text) = record.str(text) {
                        if let Some(found) = Vehicle::from_banner(text) {
                            vehicle = Some(found);
                            firmware = Some(text.trim().to_owned());
                        }
                    }
                }
            }
        }
    }
    let stats = reader.stats();

    let mut by_name: BTreeMap<String, MessageCount> = BTreeMap::new();
    for plan in plans.into_iter().flatten() {
        let entry = by_name.entry(plan.name.clone()).or_insert(MessageCount {
            name: plan.name,
            type_id: plan.type_id,
            count: 0,
            bytes: 0,
        });
        entry.type_id = plan.type_id;
        entry.count += plan.count;
        entry.bytes += plan.count * plan.length;
    }
    let mut messages: Vec<MessageCount> = by_name.into_values().collect();
    messages.sort_by(|a, b| b.count.cmp(&a.count).then_with(|| a.name.cmp(&b.name)));

    let since = |stamp: u64| round_to(time.since_start_s(stamp), 6);
    SummaryReport {
        schema_version: SCHEMA_VERSION,
        tool: ToolInfo::current(),
        command: "summary",
        file: FileInfo {
            path: path.to_owned(),
            size_bytes: data.len() as u64,
        },
        parse: stats.into(),
        total_records: stats.records_parsed,
        message_type_count: messages.len(),
        messages,
        time: TimeInfo {
            first_time_us: time.first(),
            last_time_us: time.last(),
            duration_s: time.duration_s().map(|d| round_to(d, 6)),
        },
        vehicle: vehicle.map(Vehicle::name),
        firmware,
        mode_transitions: modes
            .into_iter()
            .map(|(stamp, mode, reason)| ModeTransition {
                time_us: stamp,
                time_s: since(stamp),
                mode,
                name: vehicle.and_then(|v| v.mode_name(mode)),
                reason,
                reason_name: reason.and_then(mode_reason_name),
            })
            .collect(),
        errors: errors
            .into_iter()
            .map(|(stamp, subsystem, code)| ErrorEvent {
                time_us: stamp,
                time_s: since(stamp),
                subsystem,
                subsystem_name: error_subsystem_name(subsystem),
                code,
                code_name: error_code_name(subsystem, code),
            })
            .collect(),
        events: events
            .into_iter()
            .map(|(stamp, id)| Event {
                time_us: stamp,
                time_s: since(stamp),
                id,
                name: event_name(id),
            })
            .collect(),
        parameters: ParameterInfo {
            total: parm_total,
            unique: parm_names.len() as u64,
        },
    }
}

/// One word for the state of a log: `clean`, `truncated` (only an
/// incomplete record at the end, the usual result of a power loss) or
/// `damaged` (bytes were skipped or FMT records rejected).
pub fn parse_status(parse: &ParseInfo) -> &'static str {
    if parse.clean {
        "clean"
    } else if parse.resync_bytes_skipped == 0
        && parse.unknown_type_skips == 0
        && parse.invalid_fmt_count == 0
    {
        "truncated"
    } else {
        "damaged"
    }
}

/// Renders the report as plain text for a terminal.
pub fn render_text(report: &SummaryReport) -> String {
    let mut out = String::new();
    let p = &report.parse;
    let _ = writeln!(out, "File:      {}", report.file.path);
    let _ = writeln!(
        out,
        "Size:      {} bytes ({:.2} MiB)",
        report.file.size_bytes,
        report.file.size_bytes as f64 / (1024.0 * 1024.0)
    );
    if let Some(firmware) = &report.firmware {
        let _ = writeln!(out, "Firmware:  {firmware}");
    }
    let _ = writeln!(
        out,
        "Records:   {} in {} message types",
        report.total_records, report.message_type_count
    );
    match report.time.duration_s {
        Some(duration) => {
            let _ = writeln!(out, "Duration:  {duration:.3} s (first to last TimeUS)");
        }
        None => {
            let _ = writeln!(out, "Duration:  unknown (no timestamps)");
        }
    }
    let _ = writeln!(
        out,
        "Parse:     {} bytes parsed, {} skipped in resync, {} truncated at the end",
        p.bytes_parsed, p.resync_bytes_skipped, p.truncated_tail_bytes
    );
    let _ = writeln!(
        out,
        "           {} unknown type skips, {} invalid FMT records ({})",
        p.unknown_type_skips,
        p.invalid_fmt_count,
        parse_status(p)
    );
    let _ = writeln!(
        out,
        "Params:    {} PARM records, {} unique names",
        report.parameters.total, report.parameters.unique
    );

    let _ = writeln!(
        out,
        "\nMode transitions ({}):",
        report.mode_transitions.len()
    );
    for m in &report.mode_transitions {
        let reason = match (m.reason, m.reason_name) {
            (Some(code), Some(name)) => format!("{name} ({code})"),
            (Some(code), None) => format!("reason {code}"),
            (None, _) => String::from("no reason logged"),
        };
        let _ = writeln!(
            out,
            "  {:>10.3} s  {:<14} ({:>2})  {}",
            m.time_s,
            m.name.unwrap_or("?"),
            m.mode,
            reason
        );
    }

    let _ = writeln!(out, "\nErrors ({}):", report.errors.len());
    for e in &report.errors {
        let _ = writeln!(
            out,
            "  {:>10.3} s  {} ({})  code {} {}",
            e.time_s,
            e.subsystem_name.unwrap_or("?"),
            e.subsystem,
            e.code,
            e.code_name.unwrap_or("")
        );
    }

    let _ = writeln!(out, "\nEvents ({}):", report.events.len());
    for e in &report.events {
        let _ = writeln!(
            out,
            "  {:>10.3} s  {} ({})",
            e.time_s,
            e.name.unwrap_or("?"),
            e.id
        );
    }

    let _ = writeln!(out, "\nMessages:");
    let _ = writeln!(
        out,
        "  {:<6} {:>4} {:>10} {:>12}",
        "name", "id", "count", "bytes"
    );
    for m in &report.messages {
        let _ = writeln!(
            out,
            "  {:<6} {:>4} {:>10} {:>12}",
            m.name, m.type_id, m.count, m.bytes
        );
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use binlog_core::synth::{LogBuilder, Val};

    fn flight() -> Vec<u8> {
        let mut log = LogBuilder::new();
        log.add_format(10, "MSG", "QZ", "TimeUS,Message").unwrap();
        log.add_format(11, "MODE", "QMBB", "TimeUS,Mode,ModeNum,Rsn")
            .unwrap();
        log.add_format(12, "ERR", "QBB", "TimeUS,Subsys,ECode")
            .unwrap();
        log.add_format(13, "EV", "QB", "TimeUS,Id").unwrap();
        log.add_format(14, "PARM", "QNff", "TimeUS,Name,Value,Default")
            .unwrap();
        log.add_format(15, "IMU", "Qfff", "TimeUS,AccX,AccY,AccZ")
            .unwrap();
        log.add_record(10, &[Val::UInt(1_000_000), Val::Str("ChibiOS: 331fe75d")])
            .unwrap();
        log.add_record(
            10,
            &[
                Val::UInt(1_000_000),
                Val::Str("ArduCopter V4.6.0 (abcdef12)"),
            ],
        )
        .unwrap();
        for (i, name) in ["A", "B", "C", "A", "B"].iter().enumerate() {
            log.add_record(
                14,
                &[
                    Val::UInt(1_000_000),
                    Val::Str(name),
                    Val::Float(i as f64),
                    Val::Float(0.0),
                ],
            )
            .unwrap();
        }
        let mode = |log: &mut LogBuilder, t: u64, mode: u64, reason: u64| {
            log.add_record(
                11,
                &[
                    Val::UInt(t),
                    Val::UInt(mode),
                    Val::UInt(mode),
                    Val::UInt(reason),
                ],
            )
            .unwrap();
        };
        mode(&mut log, 1_000_000, 0, 26);
        log.add_record(13, &[Val::UInt(2_000_000), Val::UInt(10)])
            .unwrap();
        mode(&mut log, 2_500_000, 4, 2);
        for i in 0..100u64 {
            log.add_record(
                15,
                &[
                    Val::UInt(3_000_000 + i * 2500),
                    Val::Float(0.0),
                    Val::Float(0.0),
                    Val::Float(-9.8),
                ],
            )
            .unwrap();
        }
        log.add_record(12, &[Val::UInt(8_000_000), Val::UInt(6), Val::UInt(1)])
            .unwrap();
        mode(&mut log, 8_000_000, 9, 4);
        mode(&mut log, 8_500_000, 99, 200);
        log.add_record(13, &[Val::UInt(11_000_000), Val::UInt(18)])
            .unwrap();
        log.add_record(13, &[Val::UInt(11_500_000), Val::UInt(11)])
            .unwrap();
        log.add_record(13, &[Val::UInt(11_500_000), Val::UInt(250)])
            .unwrap();
        log.finish()
    }

    #[test]
    fn summary_of_a_synthetic_flight() {
        let bytes = flight();
        let report = summarize(&bytes, "flight.bin");
        assert_eq!(report.schema_version, 1);
        assert_eq!(report.command, "summary");
        assert_eq!(report.file.size_bytes, bytes.len() as u64);
        assert!(report.parse.clean);
        assert_eq!(report.total_records, 7 + 2 + 5 + 4 + 4 + 100 + 1);
        assert_eq!(report.message_type_count, 7);
        assert_eq!(report.messages[0].name, "IMU");
        assert_eq!(report.messages[0].count, 100);
        assert_eq!(report.messages[0].bytes, 100 * 23);
        let count = |name: &str| {
            report
                .messages
                .iter()
                .find(|m| m.name == name)
                .unwrap()
                .count
        };
        assert_eq!(count("FMT"), 7);
        assert_eq!(count("PARM"), 5);
        assert_eq!(count("MODE"), 4);
        assert_eq!(count("EV"), 4);
        let total: u64 = report.messages.iter().map(|m| m.count).sum();
        assert_eq!(total, report.total_records);
        let bytes_sum: u64 = report.messages.iter().map(|m| m.bytes).sum();
        assert_eq!(bytes_sum, report.parse.bytes_parsed);

        assert_eq!(report.time.first_time_us, Some(1_000_000));
        assert_eq!(report.time.last_time_us, Some(11_500_000));
        assert_eq!(report.time.duration_s, Some(10.5));
        assert_eq!(report.vehicle, Some("copter"));
        assert_eq!(
            report.firmware.as_deref(),
            Some("ArduCopter V4.6.0 (abcdef12)")
        );
        assert_eq!(
            report.parameters,
            ParameterInfo {
                total: 5,
                unique: 3
            }
        );

        let modes: Vec<_> = report
            .mode_transitions
            .iter()
            .map(|m| (m.time_s, m.mode, m.name, m.reason_name))
            .collect();
        assert_eq!(
            modes,
            [
                (0.0, 0, Some("STABILIZE"), Some("INITIALISED")),
                (1.5, 4, Some("GUIDED"), Some("GCS_COMMAND")),
                (7.0, 9, Some("LAND"), Some("BATTERY_FAILSAFE")),
                (7.5, 99, None, None),
            ]
        );
        assert_eq!(report.errors.len(), 1);
        assert_eq!(report.errors[0].subsystem_name, Some("FAILSAFE_BATT"));
        assert_eq!(report.errors[0].code_name, Some("FAILSAFE_OCCURRED"));
        assert_eq!(report.errors[0].time_s, 7.0);
        let events: Vec<_> = report.events.iter().map(|e| e.name).collect();
        assert_eq!(
            events,
            [Some("ARMED"), Some("LAND_COMPLETE"), Some("DISARMED"), None]
        );
    }

    #[test]
    fn text_and_json_renderings() {
        let report = summarize(&flight(), "flight.bin");
        let text = render_text(&report);
        for needle in [
            "flight.bin",
            "ArduCopter V4.6.0",
            "10.500 s",
            "GUIDED",
            "GCS_COMMAND (2)",
            "FAILSAFE_BATT (6)",
            "LAND_COMPLETE (18)",
            "5 PARM records, 3 unique names",
            "clean",
        ] {
            assert!(text.contains(needle), "missing {needle:?} in:\n{text}");
        }
        let json = serde_json::to_value(&report).unwrap();
        assert_eq!(json["schema_version"], 1);
        assert_eq!(json["tool"]["name"], "binlog");
        assert_eq!(json["parse"]["records_parsed"], 123);
        assert_eq!(json["mode_transitions"][1]["name"], "GUIDED");
        assert_eq!(json["mode_transitions"][3]["name"], serde_json::Value::Null);
        assert_eq!(json["parameters"]["unique"], 3);
    }

    #[test]
    fn empty_and_damaged_logs() {
        let report = summarize(&[], "empty.bin");
        assert_eq!(report.total_records, 0);
        assert_eq!(report.time.duration_s, None);
        assert_eq!(report.vehicle, None);
        assert!(report.messages.is_empty());
        assert!(render_text(&report).contains("unknown (no timestamps)"));

        let mut bytes = flight();
        bytes.truncate(bytes.len() - 5);
        bytes.splice(900..900, [0x55u8; 17]);
        let report = summarize(&bytes, "damaged.bin");
        assert!(!report.parse.clean);
        assert_eq!(report.parse.truncated_tail_bytes, 7);
        assert_eq!(report.parse.resync_bytes_skipped, 17);
        assert_eq!(report.total_records, 122);
        assert!(render_text(&report).contains("damaged"));

        let mut bytes = flight();
        bytes.truncate(bytes.len() - 5);
        let report = summarize(&bytes, "cut.bin");
        assert_eq!(parse_status(&report.parse), "truncated");
        assert_eq!(report.total_records, 122);
    }

    #[test]
    fn old_logs_with_millisecond_timestamps() {
        let mut log = LogBuilder::new();
        log.add_format(20, "MODE", "IMB", "TimeMS,Mode,ModeNum")
            .unwrap();
        log.add_record(20, &[Val::UInt(1000), Val::UInt(5), Val::UInt(5)])
            .unwrap();
        log.add_record(20, &[Val::UInt(4500), Val::UInt(6), Val::UInt(6)])
            .unwrap();
        let report = summarize(&log.finish(), "old.bin");
        assert_eq!(report.time.duration_s, Some(3.5));
        assert_eq!(report.mode_transitions.len(), 2);
        assert_eq!(report.mode_transitions[1].time_us, 4_500_000);
        assert_eq!(report.mode_transitions[1].reason, None);
        // No firmware banner, so mode numbers stay unnamed.
        assert_eq!(report.mode_transitions[1].name, None);
    }
}
