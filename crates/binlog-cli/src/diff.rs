//! `binlog diff`: compares the health of two flights.
//!
//! Both logs go through the same analyses as `binlog summary` and
//! `binlog health`. The report sets their figures side by side: subsystem
//! verdicts, vibration levels and spectrum peaks, EKF innovation peaks,
//! battery resistance and sag, error, mode and event counts, and parameter
//! values.
//!
//! A *regression* is one of:
//!
//! * a subsystem verdict that got worse (`pass` to `warn`, `warn` to `fail`),
//! * a graded metric that moved in its bad direction by more than the
//!   allowance (see [`MetricDiff::allowed_delta`]),
//! * an error (`ERR` record that is not a "resolved" one, see
//!   [`is_error_resolved`]) that occurs more often in the candidate than in
//!   the baseline.
//!
//! Error, mode and event counts cover every record of both logs, not just
//! the entries `summary` lists (see [`summary::EventCounts`]).
//!
//! Everything else (parameters, modes, events, neutral metrics such as the
//! flight duration) is reported but never counts as a regression. The
//! report holds no clock time and no map with random order, so the same two
//! files always give the same bytes.

use std::collections::BTreeMap;
use std::fmt::Write as _;

use serde::Serialize;

use crate::common::{
    round_to, sanitize_text, FileInfo, ParseInfo, ToolInfo, Verdict, MAX_LISTED_EVENTS,
    SCHEMA_VERSION,
};
use crate::health::vibration::PeakReport;
use crate::health::{self, HealthOptions, HealthReport, Verdicts};
use crate::names::{error_code_name, error_subsystem_name, event_name, is_error_resolved, Vehicle};
use crate::summary::{self, EventCounts, Scan, Tally};

/// Relative change a metric may show between two flights before it counts,
/// in percent. Two flights of the same airframe never repeat exactly.
pub const DEFAULT_TOLERANCE_PCT: f64 = 25.0;
/// Largest value accepted for the tolerance.
pub const MAX_TOLERANCE_PCT: f64 = 1000.0;

/// Options of the diff command.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DiffOptions {
    /// Battery profile and cell count, applied to both logs.
    pub health: HealthOptions,
    /// Allowed relative change in percent, see [`DEFAULT_TOLERANCE_PCT`].
    pub tolerance_pct: f64,
}

impl Default for DiffOptions {
    fn default() -> Self {
        Self {
            health: HealthOptions::default(),
            tolerance_pct: DEFAULT_TOLERANCE_PCT,
        }
    }
}

/// Which way a metric gets worse.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Direction {
    /// Larger values are worse (vibration, innovations, resistance).
    HigherIsWorse,
    /// Smaller values are worse (lowest cell voltage).
    LowerIsWorse,
    /// Neither direction is worse (flight duration, charge used).
    Neutral,
}

/// How a metric of the candidate compares with the baseline.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Status {
    /// Moved in the good direction by more than the allowance.
    Improved,
    /// Within the allowance.
    Unchanged,
    /// Moved in the bad direction by more than the allowance.
    Regressed,
    /// A neutral metric that moved by more than the allowance.
    Changed,
    /// One of the logs does not have the metric.
    NotComparable,
}

impl Status {
    /// Lower case label, as used in JSON.
    pub fn label(self) -> &'static str {
        match self {
            Self::Improved => "improved",
            Self::Unchanged => "unchanged",
            Self::Regressed => "regressed",
            Self::Changed => "changed",
            Self::NotComparable => "not_comparable",
        }
    }
}

/// One metric of both flights.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct MetricDiff {
    /// Stable identifier, for example `vibration.max_vibe_ms2`.
    pub id: &'static str,
    /// Unit of the values.
    pub unit: &'static str,
    /// Which way the metric gets worse.
    pub direction: Direction,
    /// Value of the baseline, absent if the log does not have the metric.
    pub baseline: Option<f64>,
    /// Value of the candidate.
    pub candidate: Option<f64>,
    /// Candidate minus baseline.
    pub delta: Option<f64>,
    /// `delta` in percent of the baseline, absent for a baseline of zero.
    pub delta_pct: Option<f64>,
    /// Largest `delta` (as an absolute value) that still counts as
    /// unchanged: the tolerance applied to the baseline, but at least the
    /// noise floor of the metric. `battery.min_cell_v` has a fixed
    /// allowance of 0.15 V whatever the tolerance.
    pub allowed_delta: Option<f64>,
    /// The comparison.
    pub status: Status,
}

/// How a subsystem verdict moved.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum VerdictChange {
    /// Same verdict in both logs.
    Same,
    /// The candidate has the milder verdict.
    Better,
    /// The candidate has the more severe verdict: a regression.
    Worse,
    /// The baseline had data for the subsystem, the candidate has none.
    DataLost,
    /// The candidate has data for the subsystem, the baseline had none.
    DataGained,
}

impl VerdictChange {
    /// Lower case label, as used in JSON.
    pub fn label(self) -> &'static str {
        match self {
            Self::Same => "same",
            Self::Better => "better",
            Self::Worse => "worse",
            Self::DataLost => "data_lost",
            Self::DataGained => "data_gained",
        }
    }

    fn between(baseline: Verdict, candidate: Verdict) -> Self {
        if baseline == candidate {
            Self::Same
        } else if candidate == Verdict::NoData {
            Self::DataLost
        } else if baseline == Verdict::NoData {
            Self::DataGained
        } else if candidate > baseline {
            Self::Worse
        } else {
            Self::Better
        }
    }
}

/// The verdict of one subsystem in both flights.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct VerdictDiff {
    /// `"vibration"`, `"ekf"` or `"battery"`.
    pub subsystem: &'static str,
    /// Verdict of the baseline.
    pub baseline: Verdict,
    /// Verdict of the candidate.
    pub candidate: Verdict,
    /// How it moved.
    pub change: VerdictChange,
}

/// The strongest spectrum peak of one accelerometer axis in both flights.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct PeakDiff {
    /// Axis: `"x"`, `"y"` or `"z"`.
    pub axis: &'static str,
    /// Strongest peak of the baseline.
    pub baseline: Option<PeakReport>,
    /// Strongest peak of the candidate.
    pub candidate: Option<PeakReport>,
    /// Candidate frequency minus baseline frequency in Hz.
    pub shift_hz: Option<f64>,
    /// Candidate amplitude minus baseline amplitude in m/s/s.
    pub amp_delta_ms2: Option<f64>,
}

/// How often something occurs in both flights.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct CountDiff {
    /// Number (mode number or event id).
    pub id: u64,
    /// Name, if known.
    pub name: Option<&'static str>,
    /// Occurrences in the baseline.
    pub baseline: u64,
    /// Occurrences in the candidate.
    pub candidate: u64,
}

/// How often one error occurs in both flights.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct ErrorDiff {
    /// Subsystem number (`LogErrorSubsystem`).
    pub subsystem: u64,
    /// Subsystem name.
    pub subsystem_name: Option<&'static str>,
    /// Error code. Code 0 means "error resolved" and is never a regression,
    /// except for `FLIGHT_MODE` and `EKF_PRIMARY`, where it is the number of
    /// a mode or a core.
    pub code: u64,
    /// Meaning of the code for this subsystem.
    pub code_name: Option<&'static str>,
    /// `ERR` records in the baseline.
    pub baseline: u64,
    /// `ERR` records in the candidate.
    pub candidate: u64,
}

/// A parameter whose value differs, or that only one log has.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ParameterChange {
    /// Parameter name.
    pub name: String,
    /// Last value in the baseline, absent if it is not in that log (or its
    /// value is not a finite number).
    pub baseline: Option<f64>,
    /// Last value in the candidate.
    pub candidate: Option<f64>,
}

/// Parameter differences between the two logs.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ParameterDiff {
    /// False if one of the logs has no `PARM` records; the lists are then
    /// empty rather than naming every parameter of the other log.
    pub comparable: bool,
    /// Distinct parameters in the baseline.
    pub baseline_count: usize,
    /// Distinct parameters in the candidate.
    pub candidate_count: usize,
    /// Parameters with the same value in both logs.
    pub unchanged: usize,
    /// Parameters with different values, by name.
    pub changed: Vec<ParameterChange>,
    /// Parameters only the candidate has, by name.
    pub added: Vec<ParameterChange>,
    /// Parameters only the baseline has, by name.
    pub removed: Vec<ParameterChange>,
}

/// What the report says about one of the two logs.
#[derive(Debug, Clone, Serialize)]
pub struct SideInfo {
    /// Input file.
    pub file: FileInfo,
    /// Parse and recovery statistics.
    pub parse: ParseInfo,
    /// Seconds between the first and the last timestamp.
    pub duration_s: Option<f64>,
    /// Vehicle type from the firmware banner.
    pub vehicle: Option<&'static str>,
    /// Firmware banner.
    pub firmware: Option<String>,
    /// Worst subsystem verdict.
    pub overall: Verdict,
    /// Verdict per subsystem.
    pub verdicts: Verdicts,
}

/// The outcome of a comparison.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum DiffResult {
    /// Nothing got worse beyond the tolerance.
    Pass,
    /// At least one regression.
    Regression,
}

/// The complete `diff` report. Its JSON form is the stable output of
/// `binlog diff --json`.
#[derive(Debug, Clone, Serialize)]
pub struct DiffReport {
    /// Version of this document layout.
    pub schema_version: u32,
    /// Program that wrote the report.
    pub tool: ToolInfo,
    /// Always `"diff"`.
    pub command: &'static str,
    /// The flight to compare against.
    pub baseline: SideInfo,
    /// The flight under test.
    pub candidate: SideInfo,
    /// Allowed relative change in percent.
    pub tolerance_pct: f64,
    /// `regression` if `regressions` is not empty.
    pub result: DiffResult,
    /// One line per regression.
    pub regressions: Vec<String>,
    /// Differences that are worth a look but are not regressions.
    pub notes: Vec<String>,
    /// Subsystem verdicts.
    pub verdicts: Vec<VerdictDiff>,
    /// Health metrics.
    pub metrics: Vec<MetricDiff>,
    /// Strongest spectrum peak per accelerometer axis; empty if neither
    /// log has a spectrum.
    pub fft_peaks: Vec<PeakDiff>,
    /// `ERR` records by subsystem and code.
    pub errors: Vec<ErrorDiff>,
    /// `MODE` records by mode number.
    pub modes: Vec<CountDiff>,
    /// `EV` records by event id.
    pub events: Vec<CountDiff>,
    /// Parameter differences.
    pub parameters: ParameterDiff,
}

impl DiffReport {
    /// True if the candidate regressed.
    pub fn is_regression(&self) -> bool {
        self.result == DiffResult::Regression
    }
}

/// The analyses of one log.
#[derive(Debug, Clone)]
struct Side {
    parameters: BTreeMap<String, f64>,
    counts: EventCounts,
    vehicle: Option<Vehicle>,
    health: HealthReport,
}

fn analyze_side(data: &[u8], path: &str, options: &HealthOptions) -> Side {
    // The two passes are independent; run them side by side. Should the
    // thread fail, the pass simply runs here.
    let (scan, health) = std::thread::scope(|scope| {
        let handle = scope.spawn(|| health::analyze(data, path, options));
        let scan = summary::scan(data, path);
        let health = handle
            .join()
            .unwrap_or_else(|_| health::analyze(data, path, options));
        (scan, health)
    });
    // The report itself is not needed: its lists stop at
    // MAX_LISTED_EVENTS, and `counts` covers every record.
    let Scan {
        parameters,
        counts,
        vehicle,
        ..
    } = scan;
    Side {
        parameters,
        counts,
        vehicle,
        health,
    }
}

/// A metric: how to read it from a log and how to judge its change.
struct MetricDef {
    id: &'static str,
    unit: &'static str,
    direction: Direction,
    /// Changes up to this size are noise whatever the tolerance says.
    floor: f64,
    /// False for a metric whose allowance is the floor alone. A share of
    /// the baseline means nothing for a cell voltage: 25 % of 3.9 V is
    /// most of the usable range of the cell.
    relative: bool,
    read: fn(&Side) -> Option<f64>,
}

const METRICS: &[MetricDef] = &[
    MetricDef {
        id: "flight.duration_s",
        unit: "s",
        direction: Direction::Neutral,
        floor: 5.0,
        relative: true,
        read: |s| s.health.flight.duration_s,
    },
    MetricDef {
        id: "vibration.max_vibe_ms2",
        unit: "m/s/s",
        direction: Direction::HigherIsWorse,
        floor: 2.0,
        relative: true,
        read: |s| s.health.vibration.max_vibe_ms2,
    },
    MetricDef {
        id: "vibration.max_accel_rms_ms2",
        unit: "m/s/s",
        direction: Direction::HigherIsWorse,
        floor: 0.2,
        relative: true,
        read: |s| s.health.vibration.max_accel_rms_ms2,
    },
    MetricDef {
        id: "vibration.clip_count",
        unit: "events",
        direction: Direction::HigherIsWorse,
        floor: 0.5,
        relative: true,
        read: |s| {
            let v = &s.health.vibration;
            (!v.vibe.is_empty()).then_some(v.clip_count as f64)
        },
    },
    MetricDef {
        id: "vibration.fft.dominant_amp_ms2",
        unit: "m/s/s",
        direction: Direction::HigherIsWorse,
        floor: 0.05,
        relative: true,
        read: |s| {
            let fft = s.health.vibration.fft.as_ref()?;
            Some(fft.dominant.as_ref()?.amp_ms2)
        },
    },
    MetricDef {
        id: "vibration.fft.dominant_freq_hz",
        unit: "Hz",
        direction: Direction::Neutral,
        floor: 2.0,
        relative: true,
        read: |s| {
            let fft = s.health.vibration.fft.as_ref()?;
            Some(fft.dominant.as_ref()?.freq_hz)
        },
    },
    MetricDef {
        id: "ekf.sv_peak",
        unit: "ratio",
        direction: Direction::HigherIsWorse,
        floor: 0.05,
        relative: true,
        read: |s| Some(s.health.ekf.ratios?.sv?.peak),
    },
    MetricDef {
        id: "ekf.sp_peak",
        unit: "ratio",
        direction: Direction::HigherIsWorse,
        floor: 0.05,
        relative: true,
        read: |s| Some(s.health.ekf.ratios?.sp?.peak),
    },
    MetricDef {
        id: "ekf.sh_peak",
        unit: "ratio",
        direction: Direction::HigherIsWorse,
        floor: 0.05,
        relative: true,
        read: |s| Some(s.health.ekf.ratios?.sh?.peak),
    },
    MetricDef {
        id: "ekf.sm_peak",
        unit: "ratio",
        direction: Direction::HigherIsWorse,
        floor: 0.05,
        relative: true,
        read: |s| Some(s.health.ekf.ratios?.sm?.peak),
    },
    MetricDef {
        id: "ekf.lane_switches",
        unit: "switches",
        direction: Direction::HigherIsWorse,
        floor: 0.5,
        relative: true,
        read: |s| {
            let ekf = &s.health.ekf;
            ekf.source.map(|_| ekf.lane_switches as f64)
        },
    },
    MetricDef {
        id: "battery.ir_per_cell_mohm",
        unit: "mOhm",
        direction: Direction::HigherIsWorse,
        floor: 0.5,
        relative: true,
        read: |s| s.health.battery.ir.as_ref()?.per_cell_mohm,
    },
    MetricDef {
        id: "battery.sag_v_per_cell",
        unit: "V",
        direction: Direction::HigherIsWorse,
        floor: 0.03,
        relative: true,
        read: |s| Some(s.health.battery.sag.as_ref()?.max_sag_v_per_cell),
    },
    MetricDef {
        id: "battery.min_cell_v",
        unit: "V",
        direction: Direction::LowerIsWorse,
        floor: 0.15,
        relative: false,
        read: |s| s.health.battery.min_cell_v,
    },
    MetricDef {
        id: "battery.peak_a",
        unit: "A",
        direction: Direction::Neutral,
        floor: 1.0,
        relative: true,
        read: |s| Some(s.health.battery.current.as_ref()?.peak_a),
    },
    MetricDef {
        id: "battery.mean_a",
        unit: "A",
        direction: Direction::Neutral,
        floor: 1.0,
        relative: true,
        read: |s| Some(s.health.battery.current.as_ref()?.mean_a),
    },
    MetricDef {
        id: "battery.consumed_mah",
        unit: "mAh",
        direction: Direction::Neutral,
        floor: 50.0,
        relative: true,
        read: |s| s.health.battery.consumed_mah,
    },
];

/// Compares one metric. Values that are not finite count as absent.
///
/// The change may be as large as `tolerance_pct` percent of the baseline,
/// and at least `floor`, to count as unchanged. With a tolerance of `None`
/// the allowance is `floor` alone.
pub fn compare_metric(
    id: &'static str,
    unit: &'static str,
    direction: Direction,
    floor: f64,
    tolerance_pct: Option<f64>,
    baseline: Option<f64>,
    candidate: Option<f64>,
) -> MetricDiff {
    let baseline = baseline.filter(|v| v.is_finite());
    let candidate = candidate.filter(|v| v.is_finite());
    let mut out = MetricDiff {
        id,
        unit,
        direction,
        baseline,
        candidate,
        delta: None,
        delta_pct: None,
        allowed_delta: None,
        status: Status::NotComparable,
    };
    let (Some(b), Some(c)) = (baseline, candidate) else {
        return out;
    };
    let delta = c - b;
    let allowed = tolerance_pct.map_or(floor, |pct| (pct / 100.0 * b.abs()).max(floor));
    if !delta.is_finite() || !allowed.is_finite() {
        return out;
    }
    // Compared as reported. Unrounded, 0.2 - 0.15 is more than 0.05, and a
    // change of exactly the allowance would count.
    let (moved, allowed) = (round_to(delta, 6), round_to(allowed, 6));
    out.delta = Some(moved);
    out.delta_pct = (b != 0.0)
        .then(|| {
            // Preserve rounding for ordinary values, but avoid intermediate overflow.
            let scaled = 100.0 * delta;
            if scaled.is_finite() {
                scaled / b.abs()
            } else {
                delta / b.abs() * 100.0
            }
        })
        .filter(|pct| pct.is_finite())
        .map(|pct| round_to(pct, 2));
    out.allowed_delta = Some(allowed);
    out.status = if moved.abs() <= allowed {
        Status::Unchanged
    } else {
        match (direction, delta > 0.0) {
            (Direction::Neutral, _) => Status::Changed,
            (Direction::HigherIsWorse, true) | (Direction::LowerIsWorse, false) => {
                Status::Regressed
            }
            _ => Status::Improved,
        }
    };
    out
}

fn side_info(side: &Side) -> SideInfo {
    let health = &side.health;
    SideInfo {
        file: health.file.clone(),
        parse: health.parse,
        duration_s: health.flight.duration_s,
        vehicle: health.flight.vehicle,
        firmware: health.flight.firmware.clone(),
        overall: health.overall,
        verdicts: health.verdicts,
    }
}

fn strongest_peak(side: &Side, axis: usize) -> Option<PeakReport> {
    let axes = &side.health.vibration.fft.as_ref()?.axes;
    let axis = [&axes.x, &axes.y, &axes.z].get(axis).copied()?;
    axis.peaks.first().copied()
}

fn fft_peaks(baseline: &Side, candidate: &Side) -> Vec<PeakDiff> {
    if baseline.health.vibration.fft.is_none() && candidate.health.vibration.fft.is_none() {
        return Vec::new();
    }
    ["x", "y", "z"]
        .into_iter()
        .enumerate()
        .map(|(index, axis)| {
            let b = strongest_peak(baseline, index);
            let c = strongest_peak(candidate, index);
            let both = b.zip(c);
            PeakDiff {
                axis,
                baseline: b,
                candidate: c,
                shift_hz: both.map(|(b, c)| round_to(c.freq_hz - b.freq_hz, 3)),
                amp_delta_ms2: both.map(|(b, c)| round_to(c.amp_ms2 - b.amp_ms2, 5)),
            }
        })
        .collect()
}

/// Counts of both sides by key, in key order.
fn counts<K: Ord + Copy>(baseline: &Tally<K>, candidate: &Tally<K>) -> BTreeMap<K, (u64, u64)> {
    let mut out: BTreeMap<K, (u64, u64)> = BTreeMap::new();
    for (key, count) in baseline.iter() {
        out.entry(key).or_default().0 = count;
    }
    for (key, count) in candidate.iter() {
        out.entry(key).or_default().1 = count;
    }
    out
}

fn same_value(a: f64, b: f64) -> bool {
    a == b || (a.is_nan() && b.is_nan())
}

fn parameters(
    baseline: &BTreeMap<String, f64>,
    candidate: &BTreeMap<String, f64>,
) -> ParameterDiff {
    let mut out = ParameterDiff {
        comparable: !baseline.is_empty() && !candidate.is_empty(),
        baseline_count: baseline.len(),
        candidate_count: candidate.len(),
        unchanged: 0,
        changed: Vec::new(),
        added: Vec::new(),
        removed: Vec::new(),
    };
    if !out.comparable {
        return out;
    }
    let finite = |v: f64| Some(v).filter(|v| v.is_finite());
    for (name, &b) in baseline {
        match candidate.get(name) {
            Some(&c) if same_value(b, c) => out.unchanged += 1,
            Some(&c) => out.changed.push(ParameterChange {
                name: name.clone(),
                baseline: finite(b),
                candidate: finite(c),
            }),
            None => out.removed.push(ParameterChange {
                name: name.clone(),
                baseline: finite(b),
                candidate: None,
            }),
        }
    }
    for (name, &c) in candidate {
        if !baseline.contains_key(name) {
            out.added.push(ParameterChange {
                name: name.clone(),
                baseline: None,
                candidate: finite(c),
            });
        }
    }
    out
}

fn number(value: f64) -> String {
    // Up to four decimals, without trailing zeros.
    let text = format!("{value:.4}");
    let text = text.trim_end_matches('0').trim_end_matches('.');
    String::from(if text.is_empty() || text == "-" {
        "0"
    } else {
        text
    })
}

/// A parameter value, with every digit it has.
fn parameter(value: Option<f64>) -> String {
    value.map_or(String::from("n/a"), |v| format!("{v}"))
}

fn signed(value: f64) -> String {
    if value > 0.0 {
        format!("+{}", number(value))
    } else {
        number(value)
    }
}

/// Compares two log images.
///
/// `baseline_path` and `candidate_path` are only copied into the report.
pub fn compare(
    baseline: &[u8],
    baseline_path: &str,
    candidate: &[u8],
    candidate_path: &str,
    options: &DiffOptions,
) -> DiffReport {
    let health = &options.health;
    let (b, c) = std::thread::scope(|scope| {
        let handle = scope.spawn(|| analyze_side(candidate, candidate_path, health));
        let b = analyze_side(baseline, baseline_path, health);
        let c = handle
            .join()
            .unwrap_or_else(|_| analyze_side(candidate, candidate_path, health));
        (b, c)
    });
    build(&b, &c, options.tolerance_pct)
}

fn build(b: &Side, c: &Side, tolerance_pct: f64) -> DiffReport {
    let tolerance_pct = if tolerance_pct.is_finite() {
        tolerance_pct.clamp(0.0, MAX_TOLERANCE_PCT)
    } else {
        DEFAULT_TOLERANCE_PCT
    };
    let mut regressions = Vec::new();
    let mut notes = Vec::new();

    let verdicts: Vec<VerdictDiff> = [
        (
            "vibration",
            b.health.verdicts.vibration,
            c.health.verdicts.vibration,
        ),
        ("ekf", b.health.verdicts.ekf, c.health.verdicts.ekf),
        (
            "battery",
            b.health.verdicts.battery,
            c.health.verdicts.battery,
        ),
    ]
    .into_iter()
    .map(|(subsystem, baseline, candidate)| VerdictDiff {
        subsystem,
        baseline,
        candidate,
        change: VerdictChange::between(baseline, candidate),
    })
    .collect();
    for v in &verdicts {
        let (from, to) = (v.baseline.label(), v.candidate.label());
        match v.change {
            VerdictChange::Worse => {
                regressions.push(format!("{} verdict: {from} -> {to}", v.subsystem));
            }
            VerdictChange::DataLost => notes.push(format!(
                "{}: the candidate has no data (the baseline graded {from})",
                v.subsystem
            )),
            VerdictChange::DataGained => notes.push(format!(
                "{}: the baseline has no data (the candidate grades {to})",
                v.subsystem
            )),
            VerdictChange::Same | VerdictChange::Better => {}
        }
    }

    let metrics: Vec<MetricDiff> = METRICS
        .iter()
        .map(|def| {
            compare_metric(
                def.id,
                def.unit,
                def.direction,
                def.floor,
                def.relative.then_some(tolerance_pct),
                (def.read)(b),
                (def.read)(c),
            )
        })
        .collect();
    for m in &metrics {
        if m.status != Status::Regressed {
            continue;
        }
        if let (Some(from), Some(to), Some(delta), Some(allowed)) =
            (m.baseline, m.candidate, m.delta, m.allowed_delta)
        {
            let pct = m
                .delta_pct
                .map_or(String::new(), |pct| format!(", {} %", signed(pct)));
            regressions.push(format!(
                "{}: {} -> {} {} ({}{pct}; allowed {})",
                m.id,
                number(from),
                number(to),
                m.unit,
                signed(delta),
                number(allowed)
            ));
        }
    }

    // Complete counts over every ERR record, not the capped list: a new
    // CRASH after 10,000 resolved errors is still a regression.
    let errors: Vec<ErrorDiff> = counts(&b.counts.errors, &c.counts.errors)
        .into_iter()
        .map(|((subsystem, code), (baseline, candidate))| ErrorDiff {
            subsystem,
            subsystem_name: error_subsystem_name(subsystem),
            code,
            code_name: error_code_name(subsystem, code),
            baseline,
            candidate,
        })
        .collect();
    for e in &errors {
        if !is_error_resolved(e.subsystem, e.code) && e.candidate > e.baseline {
            let subsystem = e.subsystem_name.unwrap_or("subsystem");
            let code = e.code_name.map_or(String::new(), |name| format!(" {name}"));
            regressions.push(format!(
                "error {subsystem} ({}) code {}{code}: {} -> {} occurrences",
                e.subsystem, e.code, e.baseline, e.candidate
            ));
        }
    }
    // Errors a crafted log logged under more wide (non-ArduPilot) keys than
    // are counted one by one. They cannot be told apart, so more of them
    // in the candidate counts as one regression rather than none.
    let (bp, cp) = (b.counts.pooled_faults, c.counts.pooled_faults);
    if cp > bp {
        regressions.push(format!(
            "errors pooled past {MAX_LISTED_EVENTS} distinct out-of-range subsystem and code \
             pairs: {bp} -> {cp} occurrences"
        ));
    }

    // Mode names depend on the vehicle. Each side names the modes it
    // logged; the candidate's name wins, else the baseline's. Two different
    // vehicles are flagged below.
    let mode_name = |mode: u64| {
        let name = |side: &Side| {
            (side.counts.modes.get(&mode) > 0)
                .then(|| side.vehicle?.mode_name(mode))
                .flatten()
        };
        name(c).or_else(|| name(b))
    };
    let modes: Vec<CountDiff> = counts(&b.counts.modes, &c.counts.modes)
        .into_iter()
        .map(|(id, (baseline, candidate))| CountDiff {
            id,
            name: mode_name(id),
            baseline,
            candidate,
        })
        .collect();
    let events: Vec<CountDiff> = counts(&b.counts.events, &c.counts.events)
        .into_iter()
        .map(|(id, (baseline, candidate))| CountDiff {
            id,
            name: event_name(id),
            baseline,
            candidate,
        })
        .collect();

    let parameters = parameters(&b.parameters, &c.parameters);
    if !parameters.comparable {
        notes.push(String::from(
            "parameters are not compared: one of the logs has no PARM records",
        ));
    }
    let (bf, cf) = (&b.health.flight, &c.health.flight);
    if bf.vehicle != cf.vehicle {
        notes.push(format!(
            "vehicle differs: {} -> {}",
            bf.vehicle.unwrap_or("unknown"),
            cf.vehicle.unwrap_or("unknown")
        ));
    }
    if bf.firmware != cf.firmware {
        notes.push(format!(
            "firmware differs: {} -> {}",
            bf.firmware.as_deref().unwrap_or("unknown"),
            cf.firmware.as_deref().unwrap_or("unknown")
        ));
    }
    for (role, side) in [("baseline", b), ("candidate", c)] {
        let status = summary::parse_status(&side.health.parse);
        if status != "clean" {
            notes.push(format!(
                "the {role} log is {status}: its figures cover what could be read"
            ));
        }
        let counts = &side.counts;
        let pooled = counts.errors.pooled() + counts.modes.pooled() + counts.events.pooled();
        if pooled > 0 {
            notes.push(format!(
                "the {role} log has more than {MAX_LISTED_EVENTS} distinct out-of-range MODE, \
                 ERR or EV ids of one kind: {pooled} records with further such ids are counted \
                 together, not by id"
            ));
        }
    }

    DiffReport {
        schema_version: SCHEMA_VERSION,
        tool: ToolInfo::current(),
        command: "diff",
        baseline: side_info(b),
        candidate: side_info(c),
        tolerance_pct,
        result: if regressions.is_empty() {
            DiffResult::Pass
        } else {
            DiffResult::Regression
        },
        regressions,
        notes,
        verdicts,
        metrics,
        fft_peaks: fft_peaks(b, c),
        errors,
        modes,
        events,
        parameters,
    }
}

fn side_line(side: &SideInfo) -> String {
    let duration = side
        .duration_s
        .map_or(String::from("unknown duration"), |d| format!("{d:.1} s"));
    format!(
        "{} ({}, {duration}, overall {})",
        sanitize_text(&side.file.path),
        sanitize_text(side.firmware.as_deref().unwrap_or("unknown firmware")),
        side.overall.label().to_uppercase()
    )
}

fn cell(value: Option<f64>) -> String {
    value.map_or(String::from("n/a"), number)
}

/// Renders the report as plain text for a terminal. Text that comes from
/// the logs (firmware banners, parameter names, and the notes that quote
/// them) and the paths are passed through [`sanitize_text`], so control
/// characters in them cannot drive the terminal or forge a result line.
pub fn render_text(report: &DiffReport) -> String {
    let mut out = String::new();
    let _ = writeln!(out, "Baseline:  {}", side_line(&report.baseline));
    let _ = writeln!(out, "Candidate: {}", side_line(&report.candidate));
    let _ = match report.result {
        DiffResult::Pass => writeln!(
            out,
            "Result:    PASS (no regression, tolerance {} %)",
            number(report.tolerance_pct)
        ),
        DiffResult::Regression => writeln!(
            out,
            "Result:    REGRESSION ({} found, tolerance {} %)",
            report.regressions.len(),
            number(report.tolerance_pct)
        ),
    };
    for line in &report.regressions {
        let _ = writeln!(out, "  ! {}", sanitize_text(line));
    }
    for line in &report.notes {
        let _ = writeln!(out, "  note: {}", sanitize_text(line));
    }

    let _ = writeln!(out, "\nVerdicts:");
    for v in &report.verdicts {
        let _ = writeln!(
            out,
            "  {:<10} {:>7} -> {:<7}  {}",
            v.subsystem,
            v.baseline.label(),
            v.candidate.label(),
            v.change.label()
        );
    }

    let _ = writeln!(out, "\nMetrics:");
    let _ = writeln!(
        out,
        "  {:<31} {:>10} {:>10} {:>10} {:>9}  status",
        "metric", "baseline", "candidate", "delta", "percent"
    );
    for m in &report.metrics {
        let _ = writeln!(
            out,
            "  {:<31} {:>10} {:>10} {:>10} {:>9}  {} [{}]",
            m.id,
            cell(m.baseline),
            cell(m.candidate),
            m.delta.map_or(String::from("n/a"), signed),
            m.delta_pct.map_or(String::from("n/a"), signed),
            m.status.label(),
            m.unit
        );
    }

    if !report.fft_peaks.is_empty() {
        let _ = writeln!(out, "\nStrongest spectrum peak per axis:");
        let peak = |p: &Option<PeakReport>| {
            p.map_or(String::from("n/a"), |p| {
                format!("{:.1} Hz at {:.4} m/s/s", p.freq_hz, p.amp_ms2)
            })
        };
        for p in &report.fft_peaks {
            let _ = writeln!(
                out,
                "  {}: {} -> {}",
                p.axis,
                peak(&p.baseline),
                peak(&p.candidate)
            );
        }
    }

    let _ = writeln!(out, "\nErrors ({}):", report.errors.len());
    for e in &report.errors {
        let _ = writeln!(
            out,
            "  {} ({}) code {} {}: {} -> {}",
            e.subsystem_name.unwrap_or("?"),
            e.subsystem,
            e.code,
            e.code_name.unwrap_or(""),
            e.baseline,
            e.candidate
        );
    }
    let _ = writeln!(out, "\nMode changes ({}):", report.modes.len());
    for m in &report.modes {
        let _ = writeln!(
            out,
            "  {:<14} ({:>2}): {} -> {}",
            m.name.unwrap_or("?"),
            m.id,
            m.baseline,
            m.candidate
        );
    }
    let changed_events: Vec<&CountDiff> = report
        .events
        .iter()
        .filter(|e| e.baseline != e.candidate)
        .collect();
    let _ = writeln!(
        out,
        "\nEvents with a different count ({} of {}):",
        changed_events.len(),
        report.events.len()
    );
    for e in changed_events {
        let _ = writeln!(
            out,
            "  {} ({}): {} -> {}",
            e.name.unwrap_or("?"),
            e.id,
            e.baseline,
            e.candidate
        );
    }

    let p = &report.parameters;
    if p.comparable {
        let _ = writeln!(
            out,
            "\nParameters: {} changed, {} added, {} removed, {} unchanged",
            p.changed.len(),
            p.added.len(),
            p.removed.len(),
            p.unchanged
        );
        for change in &p.changed {
            let _ = writeln!(
                out,
                "  ~ {:<16} {} -> {}",
                sanitize_text(&change.name),
                parameter(change.baseline),
                parameter(change.candidate)
            );
        }
        for change in &p.added {
            let _ = writeln!(
                out,
                "  + {:<16} {}",
                sanitize_text(&change.name),
                parameter(change.candidate)
            );
        }
        for change in &p.removed {
            let _ = writeln!(
                out,
                "  - {:<16} {}",
                sanitize_text(&change.name),
                parameter(change.baseline)
            );
        }
    } else {
        let _ = writeln!(
            out,
            "\nParameters: not compared ({} in the baseline, {} in the candidate)",
            p.baseline_count, p.candidate_count
        );
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use binlog_core::synth::{LogBuilder, Val};
    use std::f64::consts::PI;

    /// What varies between the synthetic flights.
    #[derive(Debug, Clone)]
    struct Flight {
        /// `VIBE` level on Z in m/s/s.
        vibe_z: f64,
        /// Amplitude of the 80 Hz line on the X accelerometer in m/s/s.
        tone: f64,
        /// Peak of the velocity innovation ratio.
        ekf_peak: f64,
        /// Pack resistance in ohm.
        resistance: f64,
        /// `ERR` records as (subsystem, code).
        errors: Vec<(u64, u64)>,
        /// Parameters as (name, value).
        params: Vec<(&'static str, f64)>,
        /// Leave the `BAT` records out.
        battery: bool,
    }

    impl Default for Flight {
        fn default() -> Self {
            Self {
                vibe_z: 8.0,
                tone: 0.5,
                ekf_peak: 0.2,
                resistance: 0.020,
                errors: Vec::new(),
                params: vec![("ATC_RAT_RLL_P", 0.135), ("INS_GYRO_FILTER", 20.0)],
                battery: true,
            }
        }
    }

    /// A 20 s, 4S copter flight with a 400 Hz IMU.
    fn log(flight: &Flight) -> Vec<u8> {
        let mut log = LogBuilder::new();
        log.add_format(10, "MSG", "QZ", "TimeUS,Message").unwrap();
        log.add_format(11, "PARM", "QNff", "TimeUS,Name,Value,Default")
            .unwrap();
        log.add_format(12, "MODE", "QMBB", "TimeUS,Mode,ModeNum,Rsn")
            .unwrap();
        log.add_format(13, "EV", "QB", "TimeUS,Id").unwrap();
        log.add_format(14, "ERR", "QBB", "TimeUS,Subsys,ECode")
            .unwrap();
        log.add_format(15, "IMU", "QBfff", "TimeUS,I,AccX,AccY,AccZ")
            .unwrap();
        log.add_format(16, "VIBE", "QBfffI", "TimeUS,IMU,VibeX,VibeY,VibeZ,Clip")
            .unwrap();
        log.add_format(17, "XKF4", "QBccccHBIb", "TimeUS,C,SV,SP,SH,SM,FS,TS,SS,PI")
            .unwrap();
        log.add_format(18, "BAT", "QBfff", "TimeUS,Inst,Volt,Curr,CurrTot")
            .unwrap();

        let start = 1_000_000u64;
        let banner = Val::Str("ArduCopter V4.6.0 (abcdef12)");
        log.add_record(10, &[Val::UInt(start), banner]).unwrap();
        for (name, value) in &flight.params {
            let row = [
                Val::UInt(start),
                Val::Str(name),
                Val::Float(*value),
                Val::Float(0.0),
            ];
            log.add_record(11, &row).unwrap();
        }
        for (mode, at) in [(0u64, 0u64), (5, 2_000_000), (6, 18_000_000)] {
            let row = [
                Val::UInt(start + at),
                Val::UInt(mode),
                Val::UInt(mode),
                Val::UInt(1),
            ];
            log.add_record(12, &row).unwrap();
        }
        log.add_record(13, &[Val::UInt(start), Val::UInt(10)])
            .unwrap();
        for (subsystem, code) in &flight.errors {
            let row = [
                Val::UInt(start + 5_000_000),
                Val::UInt(*subsystem),
                Val::UInt(*code),
            ];
            log.add_record(14, &row).unwrap();
        }

        let mut mah = 0.0;
        for i in 0..8000u64 {
            let t_us = start + i * 2500;
            let t = i as f64 / 400.0;
            let row = [
                Val::UInt(t_us),
                Val::UInt(0),
                Val::Float(flight.tone * (2.0 * PI * 80.0 * t).sin()),
                Val::Float(0.2 * (2.0 * PI * 40.0 * t).sin()),
                Val::Float(-9.81 + 0.2 * (2.0 * PI * 120.0 * t).sin()),
            ];
            log.add_record(15, &row).unwrap();
            if i % 40 != 0 {
                continue;
            }
            // 10 Hz streams.
            let k = i / 40;
            let row = [
                Val::UInt(t_us),
                Val::UInt(0),
                Val::Float(2.0),
                Val::Float(3.0),
                Val::Float(flight.vibe_z),
                Val::UInt(0),
            ];
            log.add_record(16, &row).unwrap();
            let sv = if k == 100 { flight.ekf_peak } else { 0.1 };
            let row = [
                Val::UInt(t_us),
                Val::UInt(0),
                Val::Float(sv),
                Val::Float(0.1),
                Val::Float(0.1),
                Val::Float(0.1),
                Val::UInt(0),
                Val::UInt(0),
                Val::UInt(0),
                Val::Int(0),
            ];
            log.add_record(17, &row).unwrap();
            if flight.battery {
                let curr = match k % 40 {
                    _ if k < 5 => 0.4,
                    0..=9 => 38.0,
                    10..=14 => 9.0,
                    _ => 18.0,
                };
                mah += curr * 0.1 / 3.6;
                let volt = 16.4 - flight.resistance * curr - 0.0002 * mah;
                let row = [
                    Val::UInt(t_us),
                    Val::UInt(0),
                    Val::Float(volt),
                    Val::Float(curr),
                    Val::Float(mah),
                ];
                log.add_record(18, &row).unwrap();
            }
        }
        log.finish()
    }

    fn diff(baseline: &Flight, candidate: &Flight) -> DiffReport {
        compare(
            &log(baseline),
            "a.bin",
            &log(candidate),
            "b.bin",
            &DiffOptions::default(),
        )
    }

    fn status(report: &DiffReport, id: &str) -> Status {
        report
            .metrics
            .iter()
            .find(|m| m.id == id)
            .unwrap_or_else(|| panic!("no metric {id}"))
            .status
    }

    #[test]
    fn metric_comparison_rules() {
        let high = |b, c| compare_metric("m", "u", Direction::HigherIsWorse, 2.0, Some(25.0), b, c);
        // The allowance is 25 % of the baseline, but at least the floor.
        let m = high(Some(20.0), Some(25.0));
        assert_eq!(m.status, Status::Unchanged);
        assert_eq!(
            (m.delta, m.delta_pct, m.allowed_delta),
            (Some(5.0), Some(25.0), Some(5.0))
        );
        assert_eq!(high(Some(20.0), Some(25.01)).status, Status::Regressed);
        assert_eq!(high(Some(20.0), Some(14.9)).status, Status::Improved);
        assert_eq!(high(Some(1.0), Some(3.0)).status, Status::Unchanged);
        assert_eq!(high(Some(1.0), Some(3.1)).status, Status::Regressed);
        // A baseline of zero has no percentage; the floor still applies.
        let m = high(Some(0.0), Some(4.0));
        assert_eq!((m.status, m.delta_pct), (Status::Regressed, None));
        // Negative baselines: the percentage is of the magnitude.
        let m = high(Some(-10.0), Some(-20.0));
        assert_eq!((m.status, m.delta_pct), (Status::Improved, Some(-100.0)));

        // Scaling the delta by 100 first would overflow even for a doubling.
        let m = high(Some(f64::MAX / 2.0), Some(f64::MAX));
        assert_eq!((m.status, m.delta_pct), (Status::Regressed, Some(100.0)));

        let low = |b, c| compare_metric("m", "u", Direction::LowerIsWorse, 0.05, None, b, c);
        // No tolerance: the floor alone decides.
        assert_eq!(low(Some(3.7), Some(3.6)).status, Status::Regressed);
        assert_eq!(low(Some(3.7), Some(3.66)).status, Status::Unchanged);
        assert_eq!(low(Some(3.7), Some(3.66)).allowed_delta, Some(0.05));
        assert_eq!(low(Some(2.7), Some(3.7)).status, Status::Improved);
        let neutral = |b, c| compare_metric("m", "u", Direction::Neutral, 1.0, Some(25.0), b, c);
        assert_eq!(neutral(Some(10.0), Some(20.0)).status, Status::Changed);
        assert_eq!(neutral(Some(10.0), Some(5.0)).status, Status::Changed);
        assert_eq!(neutral(Some(10.0), Some(11.0)).status, Status::Unchanged);

        // Missing or non-finite values are not compared, and never NaN out.
        for (b, c) in [
            (None, Some(1.0)),
            (Some(1.0), None),
            (None, None),
            (Some(f64::NAN), Some(1.0)),
            (Some(1.0), Some(f64::INFINITY)),
        ] {
            let m = high(b, c);
            assert_eq!(m.status, Status::NotComparable, "{b:?} {c:?}");
            assert_eq!((m.delta, m.delta_pct, m.allowed_delta), (None, None, None));
        }
        let m = high(Some(f64::MAX), Some(-f64::MAX));
        assert_eq!(m.status, Status::NotComparable);
        // A tolerance of zero leaves only the floor.
        let m = compare_metric(
            "m",
            "u",
            Direction::HigherIsWorse,
            0.5,
            Some(0.0),
            Some(100.0),
            Some(100.6),
        );
        assert_eq!(m.status, Status::Regressed);
    }

    /// A change of exactly the allowance is unchanged. Binary fractions put
    /// some of these a hair above it, and `diff` exited with 3.
    #[test]
    fn a_change_of_exactly_the_allowance_is_unchanged() {
        use Direction::{HigherIsWorse, LowerIsWorse};
        for (direction, floor, tolerance, b, c) in [
            (HigherIsWorse, 0.05, Some(25.0), 0.15, 0.2),
            (HigherIsWorse, 0.05, Some(25.0), 1.2, 1.5),
            (LowerIsWorse, 0.15, None, 3.7, 3.55),
        ] {
            let compare =
                |c| compare_metric("m", "u", direction, floor, tolerance, Some(b), Some(c));
            assert_eq!(compare(c).status, Status::Unchanged, "{b} {c}");
            let past = c + (c - b).signum() * 0.001;
            assert_eq!(compare(past).status, Status::Regressed, "{b} {past}");
        }
    }

    /// The code of a `FLIGHT_MODE` error is a mode number, so code 0 is a
    /// failure to enter mode 0 and not a resolved error.
    #[test]
    fn a_failed_change_to_mode_zero_is_a_regression() {
        let candidate = Flight {
            errors: vec![(10, 0), (6, 0)],
            ..Flight::default()
        };
        let report = diff(&Flight::default(), &candidate);
        assert_eq!(
            report.regressions,
            ["error FLIGHT_MODE (10) code 0 MODE_CHANGE_FAILED: 0 -> 1 occurrences"]
        );
    }

    #[test]
    fn verdict_changes() {
        use Verdict::{Fail, NoData, Pass, Warn};
        let change = VerdictChange::between;
        assert_eq!(change(Pass, Pass), VerdictChange::Same);
        assert_eq!(change(NoData, NoData), VerdictChange::Same);
        assert_eq!(change(Pass, Warn), VerdictChange::Worse);
        assert_eq!(change(Warn, Fail), VerdictChange::Worse);
        assert_eq!(change(Fail, Pass), VerdictChange::Better);
        assert_eq!(change(Fail, NoData), VerdictChange::DataLost);
        assert_eq!(change(NoData, Fail), VerdictChange::DataGained);
        assert_eq!(
            serde_json::to_string(&VerdictChange::DataLost).unwrap(),
            "\"data_lost\""
        );
        assert_eq!(
            serde_json::to_string(&Status::NotComparable).unwrap(),
            "\"not_comparable\""
        );
        assert_eq!(
            serde_json::to_string(&Direction::HigherIsWorse).unwrap(),
            "\"higher_is_worse\""
        );
    }

    #[test]
    fn a_flight_does_not_regress_against_itself() {
        let flight = Flight::default();
        let report = diff(&flight, &flight);
        assert_eq!(report.result, DiffResult::Pass);
        assert!(!report.is_regression());
        assert!(report.regressions.is_empty(), "{:?}", report.regressions);
        assert!(report.notes.is_empty(), "{:?}", report.notes);
        for m in &report.metrics {
            assert_eq!(m.status, Status::Unchanged, "{}", m.id);
            assert_eq!(m.delta, Some(0.0), "{}", m.id);
        }
        assert!(report
            .verdicts
            .iter()
            .all(|v| v.change == VerdictChange::Same));
        assert_eq!(report.verdicts.len(), 3);
        assert_eq!(report.fft_peaks.len(), 3);
        assert_eq!(report.fft_peaks[0].shift_hz, Some(0.0));
        let p = &report.parameters;
        assert!(p.comparable);
        assert_eq!(
            (p.unchanged, p.changed.len(), p.added.len(), p.removed.len()),
            (2, 0, 0, 0)
        );
        assert_eq!(report.modes.len(), 3);
        assert_eq!(report.modes[1].name, Some("LOITER"));
        assert_eq!(
            (report.modes[1].baseline, report.modes[1].candidate),
            (1, 1)
        );
        assert_eq!(report.events.len(), 1);
        assert_eq!(report.command, "diff");
        assert_eq!(report.baseline.file.path, "a.bin");
        assert_eq!(report.candidate.file.path, "b.bin");
    }

    #[test]
    fn regressions_are_found_in_every_subsystem() {
        let baseline = Flight {
            errors: vec![(5, 1), (5, 0)],
            ..Flight::default()
        };
        let candidate = Flight {
            vibe_z: 45.0,
            tone: 5.0,
            ekf_peak: 0.8,
            resistance: 0.060,
            errors: vec![(5, 1), (5, 0), (5, 0), (16, 2)],
            params: vec![("ATC_RAT_RLL_P", 0.2), ("NEW_PARAM", 1.0)],
            battery: true,
        };
        let report = diff(&baseline, &candidate);
        assert!(report.is_regression());
        for id in [
            "vibration.max_vibe_ms2",
            "vibration.max_accel_rms_ms2",
            "vibration.fft.dominant_amp_ms2",
            "ekf.sv_peak",
            "battery.ir_per_cell_mohm",
            "battery.sag_v_per_cell",
            "battery.min_cell_v",
        ] {
            assert_eq!(status(&report, id), Status::Regressed, "{id}");
            assert!(
                report.regressions.iter().any(|line| line.starts_with(id)),
                "{id}: {:?}",
                report.regressions
            );
        }
        for id in ["ekf.sp_peak", "vibration.clip_count", "flight.duration_s"] {
            assert_eq!(status(&report, id), Status::Unchanged, "{id}");
        }
        let verdict = |name: &str| {
            let v = report
                .verdicts
                .iter()
                .find(|v| v.subsystem == name)
                .unwrap();
            (v.baseline, v.candidate, v.change)
        };
        assert_eq!(
            verdict("vibration"),
            (Verdict::Pass, Verdict::Warn, VerdictChange::Worse)
        );
        assert_eq!(
            verdict("ekf"),
            (Verdict::Pass, Verdict::Warn, VerdictChange::Worse)
        );
        assert!(report
            .regressions
            .contains(&String::from("vibration verdict: pass -> warn")));

        // The new error regresses; one more "resolved" (code 0) does not.
        let errors: Vec<(u64, u64, u64, u64)> = report
            .errors
            .iter()
            .map(|e| (e.subsystem, e.code, e.baseline, e.candidate))
            .collect();
        assert_eq!(errors, [(5, 0, 1, 2), (5, 1, 1, 1), (16, 2, 0, 1)]);
        let error_lines: Vec<&String> = report
            .regressions
            .iter()
            .filter(|line| line.starts_with("error "))
            .collect();
        assert_eq!(error_lines.len(), 1, "{error_lines:?}");
        assert!(error_lines[0].contains("(16) code 2") && error_lines[0].contains("0 -> 1"));

        let p = &report.parameters;
        assert_eq!(p.unchanged, 0);
        assert_eq!(
            p.changed,
            [ParameterChange {
                name: String::from("ATC_RAT_RLL_P"),
                baseline: Some(0.135),
                candidate: Some(0.2),
            }]
        );
        assert_eq!(p.added[0].name, "NEW_PARAM");
        assert_eq!(p.removed[0].name, "INS_GYRO_FILTER");
        assert_eq!(
            (p.removed[0].baseline, p.removed[0].candidate),
            (Some(20.0), None)
        );

        let peak = &report.fft_peaks[0];
        assert_eq!(peak.axis, "x");
        assert!(peak.shift_hz.unwrap().abs() < 0.5);
        assert!((peak.amp_delta_ms2.unwrap() - 4.5).abs() < 0.2, "{peak:?}");

        let text = render_text(&report);
        for needle in [
            "Baseline:  a.bin (ArduCopter V4.6.0 (abcdef12), 20.0 s, overall PASS)",
            "Result:    REGRESSION (",
            "  ! vibration verdict: pass -> warn",
            "  ! vibration.max_vibe_ms2: 8 -> 45 m/s/s (+37, +462.5 %; allowed 2)",
            "vibration     pass -> warn     worse",
            "  ~ ATC_RAT_RLL_P    0.135 -> 0.2",
            "  + NEW_PARAM        1",
            "  - INS_GYRO_FILTER  20",
            "Parameters: 1 changed, 1 added, 1 removed, 0 unchanged",
        ] {
            assert!(text.contains(needle), "missing {needle:?} in:\n{text}");
        }
        assert!(text.is_ascii());

        // The other way round everything improved and nothing regressed.
        let reverse = diff(&candidate, &baseline);
        assert_eq!(
            reverse.result,
            DiffResult::Pass,
            "{:?}",
            reverse.regressions
        );
        assert_eq!(status(&reverse, "vibration.max_vibe_ms2"), Status::Improved);
        assert_eq!(status(&reverse, "battery.min_cell_v"), Status::Improved);
        assert!(render_text(&reverse).contains("Result:    PASS (no regression, tolerance 25 %)"));
    }

    #[test]
    fn tolerance_decides_what_counts() {
        let baseline = Flight::default();
        let candidate = Flight {
            vibe_z: 11.0,
            ..Flight::default()
        };
        let run = |tolerance_pct: f64| {
            let options = DiffOptions {
                tolerance_pct,
                ..DiffOptions::default()
            };
            compare(&log(&baseline), "a", &log(&candidate), "b", &options)
        };
        // 8 -> 11 m/s/s is +37.5 %.
        assert!(run(25.0).is_regression());
        assert!(!run(40.0).is_regression());
        assert_eq!(run(40.0).tolerance_pct, 40.0);
        // Out of range values fall back rather than disable the check.
        assert_eq!(run(f64::NAN).tolerance_pct, DEFAULT_TOLERANCE_PCT);
        assert_eq!(run(-5.0).tolerance_pct, 0.0);
        assert_eq!(run(1e9).tolerance_pct, MAX_TOLERANCE_PCT);
    }

    #[test]
    fn missing_data_is_a_note_not_a_regression() {
        let baseline = Flight::default();
        let candidate = Flight {
            battery: false,
            params: Vec::new(),
            ..Flight::default()
        };
        let report = diff(&baseline, &candidate);
        assert_eq!(report.result, DiffResult::Pass, "{:?}", report.regressions);
        assert_eq!(status(&report, "battery.min_cell_v"), Status::NotComparable);
        assert_eq!(
            status(&report, "battery.ir_per_cell_mohm"),
            Status::NotComparable
        );
        let battery = report
            .verdicts
            .iter()
            .find(|v| v.subsystem == "battery")
            .unwrap();
        assert_eq!(battery.change, VerdictChange::DataLost);
        assert!(report
            .notes
            .iter()
            .any(|n| n.starts_with("battery: the candidate has no data")));
        assert!(!report.parameters.comparable);
        assert!(report.parameters.removed.is_empty());
        assert_eq!(
            (
                report.parameters.baseline_count,
                report.parameters.candidate_count
            ),
            (2, 0)
        );
        assert!(render_text(&report)
            .contains("Parameters: not compared (2 in the baseline, 0 in the candidate)"));

        // Logs without anything to analyse compare without a regression.
        let empty = compare(&[], "a", &[1, 2, 3], "b", &DiffOptions::default());
        assert_eq!(empty.result, DiffResult::Pass);
        assert!(empty.fft_peaks.is_empty());
        assert!(empty
            .metrics
            .iter()
            .all(|m| m.status == Status::NotComparable));
        assert!(empty
            .notes
            .iter()
            .any(|n| n.contains("candidate log is damaged")));
    }

    #[test]
    fn json_is_deterministic_and_has_no_nulls_in_numbers() {
        let baseline = Flight::default();
        let candidate = Flight {
            vibe_z: 45.0,
            params: vec![("ATC_RAT_RLL_P", f64::NAN), ("INS_GYRO_FILTER", 20.0)],
            ..Flight::default()
        };
        let first = serde_json::to_string_pretty(&diff(&baseline, &candidate)).unwrap();
        let second = serde_json::to_string_pretty(&diff(&baseline, &candidate)).unwrap();
        assert_eq!(first, second);
        let value: serde_json::Value = serde_json::from_str(&first).unwrap();
        assert_eq!(value["schema_version"], 1);
        assert_eq!(value["command"], "diff");
        assert_eq!(value["result"], "regression");
        assert_eq!(value["tolerance_pct"], 25.0);
        assert_eq!(value["metrics"][1]["id"], "vibration.max_vibe_ms2");
        assert_eq!(value["metrics"][1]["status"], "regressed");
        assert_eq!(value["metrics"][1]["direction"], "higher_is_worse");
        // A NaN parameter differs from a number and shows as absent.
        let changed = &value["parameters"]["changed"][0];
        assert_eq!(changed["name"], "ATC_RAT_RLL_P");
        assert_eq!(changed["baseline"], 0.135);
        assert!(changed["candidate"].is_null());
        // NaN equals NaN: the same broken parameter in both logs is unchanged.
        let both = diff(&candidate, &candidate);
        assert_eq!(both.parameters.unchanged, 2);
    }
}
