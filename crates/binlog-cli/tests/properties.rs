//! Property tests: whatever bytes a log holds, reading it never panics and
//! every byte is accounted for, in the parser and in every command built
//! on it.
//!
//! The inputs are arbitrary byte strings, byte strings salted with sync
//! markers and `FMT` records, and well formed logs with random layouts that
//! are then truncated, corrupted, spliced and padded.

use std::collections::BTreeSet;

use binlog_cli::diff::{self, DiffOptions};
use binlog_cli::export::{export, ExportFormat};
use binlog_cli::health::{self, HealthOptions};
use binlog_cli::summary;
use binlog_core::{
    FieldType, FormatDef, ParseStats, Reader, FMT_LENGTH, FMT_TYPE, HEAD1, HEAD2, HEADER_LEN,
};
use proptest::collection::vec;
use proptest::prelude::*;

/// `cases` runs per property, or the number in `PROPTEST_CASES` if that is
/// set: `PROPTEST_CASES=100000 cargo test --test properties` for a soak.
fn config(cases: u32) -> ProptestConfig {
    let cases = std::env::var("PROPTEST_CASES")
        .ok()
        .and_then(|text| text.parse().ok())
        .unwrap_or(cases);
    ProptestConfig {
        cases,
        // Failures print their seed; nothing is written next to the sources.
        failure_persistence: None,
        ..ProptestConfig::default()
    }
}

/// What a full read of a log image gave.
struct Drained {
    stats: ParseStats,
    /// Offset, length and type id of every record.
    records: Vec<(usize, usize, u8)>,
}

/// Reads everything, decodes every field of every record and checks the
/// invariants that hold for any input.
fn drain(bytes: &[u8]) -> Result<Drained, TestCaseError> {
    let mut reader = Reader::new(bytes);
    let mut records = Vec::new();
    let mut end_of_last = 0usize;
    while let Some(record) = reader.next_record() {
        let offset = record.offset();
        let length = record.format().length();
        // Records lie inside the input, in order, without overlap.
        prop_assert!(
            offset >= end_of_last,
            "record at {offset} overlaps the one before"
        );
        prop_assert!(offset + length <= bytes.len());
        prop_assert_eq!(
            &bytes[offset..offset + HEADER_LEN],
            &[HEAD1, HEAD2, record.type_id()]
        );
        prop_assert_eq!(
            record.payload(),
            &bytes[offset + HEADER_LEN..offset + length]
        );
        // Every field of a complete record decodes.
        for (index, (field, value)) in record.values().enumerate() {
            prop_assert!(
                value.is_some(),
                "field {} of {}",
                field.name(),
                record.name()
            );
            prop_assert_eq!(
                record.raw_field(index).map(<[u8]>::len),
                Some(field.ty().size())
            );
        }
        prop_assert!(record.value(record.len()).is_none());
        end_of_last = offset + length;
        records.push((offset, length, record.type_id()));
    }
    prop_assert!(reader.next_record().is_none(), "the end is sticky");
    let stats = reader.stats();
    prop_assert_eq!(reader.position(), bytes.len());
    prop_assert_eq!(stats.bytes_total, bytes.len() as u64);
    prop_assert_eq!(stats.records_parsed, records.len() as u64);
    // Exact byte accounting: parsed bytes are the records handed out, and
    // every other byte is either skipped or part of the truncated tail.
    let handed_out: usize = records.iter().map(|r| r.1).sum();
    prop_assert_eq!(stats.bytes_parsed, handed_out as u64);
    prop_assert_eq!(
        stats.bytes_total,
        stats.bytes_parsed + stats.resync_bytes_skipped + stats.truncated_tail_bytes,
        "{:?}",
        stats
    );
    prop_assert_eq!(
        stats.is_clean(),
        stats.bytes_parsed == stats.bytes_total
            && stats.unknown_type_skips == 0
            && stats.invalid_fmt_count == 0
    );
    Ok(Drained { stats, records })
}

/// The number of cells in every row of a CSV text, read as RFC 4180 has it:
/// commas and line breaks inside quotes belong to the cell.
fn csv_widths(text: &str) -> Vec<usize> {
    let mut widths = Vec::new();
    let (mut cells, mut quoted) = (1, false);
    for c in text.chars() {
        match c {
            '"' => quoted = !quoted,
            ',' if !quoted => cells += 1,
            '\n' if !quoted => {
                widths.push(cells);
                cells = 1;
            }
            _ => {}
        }
    }
    widths
}

/// Runs every command of the CLI library on a log image. None may panic,
/// and what they print has to be well formed.
fn run_commands(bytes: &[u8]) -> Result<(), TestCaseError> {
    let report = summary::summarize(bytes, "fuzz.bin");
    let parse = report.parse;
    prop_assert_eq!(
        parse.bytes_total,
        parse.bytes_parsed + parse.resync_bytes_skipped + parse.truncated_tail_bytes
    );
    prop_assert_eq!(
        report.messages.iter().map(|m| m.count).sum::<u64>(),
        report.total_records
    );
    prop_assert_eq!(
        report.messages.iter().map(|m| m.bytes).sum::<u64>(),
        parse.bytes_parsed
    );
    let json = serde_json::to_string(&report).expect("summary serialises");
    serde_json::from_str::<serde_json::Value>(&json).expect("summary JSON parses");
    let _ = summary::render_text(&report);

    let report = health::analyze(bytes, "fuzz.bin", &HealthOptions::default());
    prop_assert_eq!(report.parse, parse);
    let json = serde_json::to_string(&report).expect("health serialises");
    serde_json::from_str::<serde_json::Value>(&json).expect("health JSON parses");
    let _ = health::render_text(&report);

    // Export every message name that occurs, in both formats. The names
    // are taken from the records, not from the layouts known at the end: a
    // damaged FMT record can rename a type half way through the log.
    let mut reader = Reader::new(bytes);
    let mut names = BTreeSet::new();
    while let Some(record) = reader.next_record() {
        if !names.contains(record.name()) {
            names.insert(record.name().to_owned());
        }
    }
    let names: Vec<String> = names.into_iter().collect();
    if names.is_empty() {
        return Ok(());
    }
    let mut out = Vec::new();
    let outcome = export(bytes, &names, ExportFormat::Jsonl, &mut out).expect("jsonl export");
    prop_assert_eq!(outcome.total_rows(), parse.records_parsed);
    let text = String::from_utf8(out).expect("JSON Lines is UTF-8");
    prop_assert_eq!(text.lines().count() as u64, parse.records_parsed);
    for line in text.lines() {
        let row: serde_json::Value = serde_json::from_str(line)
            .map_err(|err| TestCaseError::fail(format!("{err}: {line}")))?;
        prop_assert!(row["type"].is_string());
    }
    for name in names.iter().take(4) {
        let mut out = Vec::new();
        let one = [name.clone()];
        let outcome = export(bytes, &one, ExportFormat::Csv, &mut out).expect("csv export");
        let text = String::from_utf8(out).expect("CSV is UTF-8");
        if outcome.total_rows() > 0 {
            prop_assert!(text.ends_with('\n'));
            // One header row, then one row per record, all equally wide.
            let widths = csv_widths(&text);
            prop_assert_eq!(widths.len() as u64, outcome.total_rows() + 1);
            prop_assert!(widths.iter().all(|w| *w == widths[0]), "{:?}", text);
        }
    }
    Ok(())
}

/// A record layout: type id, name, format characters.
#[derive(Debug, Clone)]
struct Layout {
    type_id: u8,
    name: String,
    format: String,
}

impl Layout {
    fn def(&self) -> FormatDef {
        let columns: Vec<String> = (0..self.format.len()).map(|i| format!("C{i}")).collect();
        FormatDef::new(self.type_id, &self.name, &self.format, &columns.join(","))
            .expect("generated layouts are valid")
    }
}

fn layouts() -> impl Strategy<Value = Vec<Layout>> {
    let chars: Vec<char> = FieldType::ALL.iter().map(|t| t.as_char()).collect();
    let format = vec(proptest::sample::select(chars), 0..=6)
        .prop_map(|chars| chars.into_iter().collect::<String>())
        .prop_filter("record length fits in a byte", |format: &String| {
            let payload: usize = format
                .bytes()
                .filter_map(FieldType::from_char)
                .map(FieldType::size)
                .sum();
            HEADER_LEN + payload <= 255
        });
    vec(format, 1..=5).prop_map(|formats| {
        formats
            .into_iter()
            .enumerate()
            .map(|(index, format)| Layout {
                // Distinct ids well away from FMT (128).
                type_id: 10 + index as u8,
                name: format!("T{index}"),
                format,
            })
            .collect()
    })
}

/// A well formed log and the offset at which every record starts, with the
/// total length as the last entry.
#[derive(Debug, Clone)]
struct Log {
    bytes: Vec<u8>,
    boundaries: Vec<usize>,
    /// Type id of every record, `FMT` records included.
    types: Vec<u8>,
}

/// Payload bytes stay below 0x80, so no payload holds a sync byte (0xA3)
/// and the exact outcome of a truncation or an insertion can be predicted.
fn logs() -> impl Strategy<Value = Log> {
    layouts()
        .prop_flat_map(|layouts| {
            let count = layouts.len();
            let records = vec((0..count, vec(0u8..0x80, 255)), 0..40);
            (Just(layouts), records)
        })
        .prop_map(|(layouts, records)| {
            let mut log = Log {
                bytes: Vec::new(),
                boundaries: Vec::new(),
                types: Vec::new(),
            };
            let mut push = |type_id: u8, payload: &[u8]| {
                log.boundaries.push(log.bytes.len());
                log.types.push(type_id);
                log.bytes.extend_from_slice(&[HEAD1, HEAD2, type_id]);
                log.bytes.extend_from_slice(payload);
            };
            push(FMT_TYPE, &FormatDef::fmt_of_fmt().to_fmt_payload());
            let defs: Vec<FormatDef> = layouts.iter().map(Layout::def).collect();
            for def in &defs {
                push(FMT_TYPE, &def.to_fmt_payload());
            }
            for (index, filler) in &records {
                let def = &defs[*index];
                push(def.type_id(), &filler[..def.payload_len()]);
            }
            log.boundaries.push(log.bytes.len());
            log
        })
}

/// The layouts the health checks read, as real firmware writes them (and
/// the pre-TimeUS `CURR` with integer volts and amps).
const FLIGHT_LAYOUTS: [(u8, &str, &str, &str); 13] = [
    (20, "MSG", "QZ", "TimeUS,Message"),
    (21, "PARM", "QNff", "TimeUS,Name,Value,Default"),
    (22, "MODE", "QMBB", "TimeUS,Mode,ModeNum,Rsn"),
    (23, "ERR", "QBB", "TimeUS,Subsys,ECode"),
    (24, "EV", "QB", "TimeUS,Id"),
    (
        25,
        "IMU",
        "QBffffff",
        "TimeUS,I,GyrX,GyrY,GyrZ,AccX,AccY,AccZ",
    ),
    (26, "VIBE", "QBfffI", "TimeUS,IMU,VibeX,VibeY,VibeZ,Clip"),
    (27, "XKF4", "QBccccHBIb", "TimeUS,C,SV,SP,SH,SM,FS,TS,SS,PI"),
    (
        28,
        "BAT",
        "QBfffff",
        "TimeUS,Inst,Volt,Curr,CurrTot,EnrgTot,Res",
    ),
    (
        29,
        "CURR",
        "IhhhHfh",
        "TimeMS,Thr,ThrInt,Volt,Curr,Vcc,CurrTot",
    ),
    (30, "MAG", "QBfff", "TimeUS,I,MagX,MagY,MagZ"),
    (31, "RCOU", "QHHHH", "TimeUS,C1,C2,C3,C4"),
    (32, "NKF4", "QBccccHBIb", "TimeUS,C,SV,SP,SH,SM,FS,TS,SS,PI"),
];

/// How the payload of a flight record is filled.
#[derive(Debug, Clone)]
enum Fill {
    /// Any bytes: NaN, infinity, subnormals, timestamps all over `u64`.
    Wild(Vec<u8>),
    /// Small values with a rising timestamp, so that series are long and
    /// regular enough to reach the FFT and the regressions.
    Tame(u16, Vec<u8>),
}

/// A log of the flight layouts whose records hold arbitrary values.
fn flight_logs() -> impl Strategy<Value = Vec<u8>> {
    let fill = prop_oneof![
        vec(any::<u8>(), 96).prop_map(Fill::Wild),
        (any::<u16>(), vec(any::<u8>(), 96)).prop_map(|(step, bytes)| Fill::Tame(step, bytes)),
    ];
    // Mostly one stream, so that it gets long enough to be analysed.
    let stream = prop_oneof![3 => 5usize..9, 1 => 0usize..FLIGHT_LAYOUTS.len()];
    vec((stream, fill), 0..400).prop_map(|records| {
        let mut bytes = vec![HEAD1, HEAD2, FMT_TYPE];
        bytes.extend_from_slice(&FormatDef::fmt_of_fmt().to_fmt_payload());
        let defs: Vec<FormatDef> = FLIGHT_LAYOUTS
            .iter()
            .map(|(id, name, format, columns)| {
                FormatDef::new(*id, name, format, columns).expect("flight layouts are valid")
            })
            .collect();
        for def in &defs {
            bytes.extend_from_slice(&[HEAD1, HEAD2, FMT_TYPE]);
            bytes.extend_from_slice(&def.to_fmt_payload());
        }
        let mut clock = 1_000_000u64;
        for (stream, fill) in &records {
            let def = &defs[*stream];
            bytes.extend_from_slice(&[HEAD1, HEAD2, def.type_id()]);
            let mut payload = match fill {
                Fill::Wild(raw) => raw[..def.payload_len()].to_vec(),
                Fill::Tame(step, raw) => {
                    clock += u64::from(*step);
                    let mut payload = clock.to_le_bytes().to_vec();
                    // The instance byte stays 0; floats come from a small
                    // set that includes the awkward ones.
                    payload.push(0);
                    let values = [
                        0.0f32,
                        1.5,
                        -9.81,
                        16.4,
                        40.0,
                        1e30,
                        f32::NAN,
                        f32::INFINITY,
                    ];
                    while payload.len() < def.payload_len() {
                        let pick = raw[payload.len() % raw.len()] as usize % values.len();
                        payload.extend_from_slice(&values[pick].to_le_bytes());
                    }
                    payload
                }
            };
            payload.truncate(def.payload_len());
            bytes.extend_from_slice(&payload);
        }
        bytes
    })
}

/// One way of damaging a log.
#[derive(Debug, Clone)]
enum Damage {
    Truncate(prop::sample::Index),
    Flip(prop::sample::Index, u8),
    Insert(prop::sample::Index, Vec<u8>),
    Delete(prop::sample::Index, u8),
    Duplicate(prop::sample::Index, u8),
}

fn damage() -> impl Strategy<Value = Damage> {
    let at = any::<prop::sample::Index>;
    prop_oneof![
        at().prop_map(Damage::Truncate),
        (at(), 1u8..=255).prop_map(|(at, mask)| Damage::Flip(at, mask)),
        (at(), vec(any::<u8>(), 1..40)).prop_map(|(at, bytes)| Damage::Insert(at, bytes)),
        (at(), 1u8..=200).prop_map(|(at, len)| Damage::Delete(at, len)),
        (at(), 1u8..=200).prop_map(|(at, len)| Damage::Duplicate(at, len)),
    ]
}

fn apply(bytes: &mut Vec<u8>, damage: &Damage) {
    match damage {
        Damage::Truncate(at) => bytes.truncate(at.index(bytes.len() + 1)),
        Damage::Flip(at, mask) => {
            if !bytes.is_empty() {
                let at = at.index(bytes.len());
                bytes[at] ^= mask;
            }
        }
        Damage::Insert(at, extra) => {
            let at = at.index(bytes.len() + 1);
            bytes.splice(at..at, extra.iter().copied());
        }
        Damage::Delete(at, len) => {
            let at = at.index(bytes.len() + 1);
            let end = (at + usize::from(*len)).min(bytes.len());
            bytes.drain(at..end);
        }
        Damage::Duplicate(at, len) => {
            let at = at.index(bytes.len() + 1);
            let end = (at + usize::from(*len)).min(bytes.len());
            let copy = bytes[at..end].to_vec();
            bytes.splice(end..end, copy);
        }
    }
}

/// Bytes with a high share of sync markers, `FMT` headers and format
/// characters, which reach far deeper into the reader than uniform noise.
fn salted_bytes() -> impl Strategy<Value = Vec<u8>> {
    let chunk = prop_oneof![
        4 => vec(any::<u8>(), 0..24),
        2 => Just(vec![HEAD1, HEAD2]),
        2 => Just(vec![HEAD1, HEAD2, FMT_TYPE]),
        1 => any::<u8>().prop_map(|ty| vec![HEAD1, HEAD2, ty]),
        1 => Just(vec![HEAD1]),
        1 => Just(vec![0u8; 16]),
        2 => vec(proptest::sample::select(b"QBHIfdnNZcCeELMqbhia,TimeUS".to_vec()), 0..20),
        // A syntactically valid FMT record for a random type and layout.
        2 => (any::<u8>(), 3u8..=40, vec(proptest::sample::select(b"BbHhIifQqcCeELMgn".to_vec()), 0..8))
            .prop_map(|(type_id, length, format)| {
                let mut record = vec![HEAD1, HEAD2, FMT_TYPE, type_id, length];
                record.extend_from_slice(b"XY\0\0");
                let mut field = [0u8; 16];
                field[..format.len()].copy_from_slice(&format);
                record.extend_from_slice(&field);
                record.extend_from_slice(&[0u8; 64]);
                debug_assert_eq!(record.len(), FMT_LENGTH);
                record
            }),
    ];
    vec(chunk, 0..40).prop_map(|chunks| chunks.concat())
}

proptest! {
    #![proptest_config(config(512))]

    #[test]
    fn arbitrary_bytes_never_panic_and_account_for_every_byte(
        bytes in vec(any::<u8>(), 0..2048)
    ) {
        drain(&bytes)?;
    }

    #[test]
    fn salted_bytes_never_panic_and_account_for_every_byte(bytes in salted_bytes()) {
        drain(&bytes)?;
    }

    #[test]
    fn well_formed_logs_read_back_exactly(log in logs()) {
        let drained = drain(&log.bytes)?;
        prop_assert!(drained.stats.is_clean(), "{:?}", drained.stats);
        prop_assert_eq!(drained.stats.bytes_parsed, log.bytes.len() as u64);
        let offsets: Vec<usize> = drained.records.iter().map(|r| r.0).collect();
        prop_assert_eq!(&offsets[..], &log.boundaries[..log.boundaries.len() - 1]);
        let types: Vec<u8> = drained.records.iter().map(|r| r.2).collect();
        prop_assert_eq!(types, log.types);
    }

    #[test]
    fn truncation_loses_only_the_cut_record(log in logs(), cut in any::<prop::sample::Index>()) {
        let cut = cut.index(log.bytes.len() + 1);
        let drained = drain(&log.bytes[..cut])?;
        // Every record that ends at or before the cut is read; the rest of
        // the input is the truncated tail, and nothing is "skipped".
        let complete = log.boundaries[1..].iter().filter(|end| **end <= cut).count();
        let tail = cut - log.boundaries[complete];
        prop_assert_eq!(drained.records.len(), complete);
        prop_assert_eq!(drained.stats.truncated_tail_bytes, tail as u64);
        prop_assert_eq!(drained.stats.resync_bytes_skipped, 0);
        prop_assert_eq!(drained.stats.unknown_type_skips, 0);
        prop_assert_eq!(drained.stats.invalid_fmt_count, 0);
    }

    #[test]
    fn garbage_between_records_costs_no_record(
        log in logs(),
        at in any::<prop::sample::Index>(),
        garbage in vec(0u8..0x80, 1..64),
    ) {
        // Garbage without a sync byte, placed on a record boundary.
        let boundary = log.boundaries[at.index(log.boundaries.len())];
        let mut bytes = log.bytes.clone();
        bytes.splice(boundary..boundary, garbage.iter().copied());
        let drained = drain(&bytes)?;
        prop_assert_eq!(drained.records.len(), log.types.len());
        prop_assert_eq!(drained.stats.resync_bytes_skipped, garbage.len() as u64);
        prop_assert_eq!(drained.stats.truncated_tail_bytes, 0);
        prop_assert_eq!(drained.stats.bytes_parsed, log.bytes.len() as u64);
    }

    #[test]
    fn damaged_logs_never_panic_and_account_for_every_byte(
        log in logs(),
        damages in vec(damage(), 1..6),
    ) {
        let mut bytes = log.bytes;
        for damage in &damages {
            apply(&mut bytes, damage);
        }
        let drained = drain(&bytes)?;
        // Damage never creates records out of nothing but FMT bytes: the
        // reader cannot hand out more bytes than it was given.
        prop_assert!(drained.stats.bytes_parsed <= bytes.len() as u64);
    }
}

proptest! {
    #![proptest_config(config(96))]

    #[test]
    fn commands_survive_arbitrary_bytes(bytes in vec(any::<u8>(), 0..1024)) {
        run_commands(&bytes)?;
    }

    #[test]
    fn commands_survive_salted_bytes(bytes in salted_bytes()) {
        run_commands(&bytes)?;
    }

    #[test]
    fn commands_survive_damaged_logs(log in logs(), damages in vec(damage(), 0..5)) {
        let mut bytes = log.bytes;
        for damage in &damages {
            apply(&mut bytes, damage);
        }
        run_commands(&bytes)?;
    }

    #[test]
    fn health_survives_arbitrary_sensor_values(log in flight_logs()) {
        run_commands(&log)?;
        // Verdicts stay consistent with each other whatever the values.
        let report = health::analyze(&log, "fuzz.bin", &HealthOptions::default());
        let v = report.verdicts;
        prop_assert_eq!(report.overall, v.vibration.max(v.ekf).max(v.battery));
        let t = &report.triage;
        let triage = t.compass.max(t.timeline).max(t.voltage_dips).max(t.saturation);
        prop_assert_eq!(report.combined, report.overall.max(triage));
        let own = diff::compare(&log, "a.bin", &log, "a.bin", &DiffOptions::default());
        prop_assert!(!own.is_regression(), "{:?}", own.regressions);
    }

    #[test]
    fn diff_survives_any_two_inputs_and_is_deterministic(
        baseline in salted_bytes(),
        candidate in logs(),
        damages in vec(damage(), 0..4),
        tolerance in prop_oneof![Just(f64::NAN), Just(f64::INFINITY), -10.0..2000.0f64],
    ) {
        let mut candidate = candidate.bytes;
        for damage in &damages {
            apply(&mut candidate, damage);
        }
        let options = DiffOptions { tolerance_pct: tolerance, ..DiffOptions::default() };
        let first = diff::compare(&baseline, "a.bin", &candidate, "b.bin", &options);
        let json = serde_json::to_string(&first).expect("diff serialises");
        serde_json::from_str::<serde_json::Value>(&json).expect("diff JSON parses");
        let _ = diff::render_text(&first);
        prop_assert!((0.0..=1000.0).contains(&first.tolerance_pct));
        prop_assert_eq!(first.is_regression(), !first.regressions.is_empty());
        let second = diff::compare(&baseline, "a.bin", &candidate, "b.bin", &options);
        prop_assert_eq!(json, serde_json::to_string(&second).expect("diff serialises"));
        // A log never regresses against itself.
        let own = diff::compare(&candidate, "b.bin", &candidate, "b.bin", &options);
        prop_assert!(!own.is_regression(), "{:?}", own.regressions);
    }
}
