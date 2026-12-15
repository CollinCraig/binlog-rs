//! Pieces shared by the reports: verdicts, limits, parse statistics and
//! small numeric helpers.

use binlog_core::{FormatDef, ParseStats, Record};
use serde::Serialize;

/// Version of the JSON documents written by `summary --json`,
/// `health --json` and `diff --json`. It changes only when a field is removed or changes
/// meaning; new fields may appear without a bump.
pub const SCHEMA_VERSION: u32 = 1;

/// Outcome of a health check. The order is by severity, so the worst of
/// several verdicts is their maximum.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Verdict {
    /// The log does not contain what the check needs.
    NoData,
    /// Within limits.
    Pass,
    /// Past the warning limit.
    Warn,
    /// Past the failure limit.
    Fail,
}

impl Verdict {
    /// Lower case label, as used in JSON.
    pub fn label(self) -> &'static str {
        match self {
            Self::NoData => "no_data",
            Self::Pass => "pass",
            Self::Warn => "warn",
            Self::Fail => "fail",
        }
    }
}

/// A warning and a failure limit for one metric.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Limit {
    /// Value at which the metric draws a warning.
    pub warn: f64,
    /// Value at which the metric fails.
    pub fail: f64,
}

impl Limit {
    /// Creates a limit pair.
    pub const fn new(warn: f64, fail: f64) -> Self {
        Self { warn, fail }
    }

    /// Grades a metric where larger values are worse. NaN is not a
    /// measurement and grades as [`Verdict::NoData`], never as a pass.
    pub fn grade_high(&self, value: f64) -> Verdict {
        if value.is_nan() {
            Verdict::NoData
        } else if value >= self.fail {
            Verdict::Fail
        } else if value >= self.warn {
            Verdict::Warn
        } else {
            Verdict::Pass
        }
    }

    /// Grades a metric where smaller values are worse. NaN grades as
    /// [`Verdict::NoData`].
    pub fn grade_low(&self, value: f64) -> Verdict {
        if value.is_nan() {
            Verdict::NoData
        } else if value < self.fail {
            Verdict::Fail
        } else if value < self.warn {
            Verdict::Warn
        } else {
            Verdict::Pass
        }
    }
}

/// Name and version of the program that wrote a report.
#[derive(Debug, Clone, Serialize)]
pub struct ToolInfo {
    /// Always `"binlog"`.
    pub name: &'static str,
    /// Crate version.
    pub version: &'static str,
}

impl ToolInfo {
    /// This build.
    pub fn current() -> Self {
        Self {
            name: "binlog",
            version: env!("CARGO_PKG_VERSION"),
        }
    }
}

/// The input file of a report.
#[derive(Debug, Clone, Serialize)]
pub struct FileInfo {
    /// Path as given on the command line.
    pub path: String,
    /// Size in bytes.
    pub size_bytes: u64,
}

/// Parse and recovery statistics, mirroring `binlog_core::ParseStats`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct ParseInfo {
    /// Size of the input in bytes.
    pub bytes_total: u64,
    /// Bytes that belong to parsed records.
    pub bytes_parsed: u64,
    /// Number of parsed records.
    pub records_parsed: u64,
    /// Bytes of an incomplete record at the end of the file.
    pub truncated_tail_bytes: u64,
    /// Bytes skipped while resynchronising.
    pub resync_bytes_skipped: u64,
    /// Sync markers followed by an unknown message type.
    pub unknown_type_skips: u64,
    /// Rejected `FMT` records.
    pub invalid_fmt_count: u64,
    /// True if nothing was skipped, truncated or rejected.
    pub clean: bool,
}

impl From<ParseStats> for ParseInfo {
    fn from(stats: ParseStats) -> Self {
        Self {
            bytes_total: stats.bytes_total,
            bytes_parsed: stats.bytes_parsed,
            records_parsed: stats.records_parsed,
            truncated_tail_bytes: stats.truncated_tail_bytes,
            resync_bytes_skipped: stats.resync_bytes_skipped,
            unknown_type_skips: stats.unknown_type_skips,
            invalid_fmt_count: stats.invalid_fmt_count,
            clean: stats.is_clean(),
        }
    }
}

/// First and last timestamp seen in a log.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct TimeRange {
    first: Option<u64>,
    last: Option<u64>,
}

impl TimeRange {
    /// Widens the range to include `time_us`.
    #[inline]
    pub fn add(&mut self, time_us: u64) {
        self.first = Some(self.first.map_or(time_us, |t| t.min(time_us)));
        self.last = Some(self.last.map_or(time_us, |t| t.max(time_us)));
    }

    /// Earliest timestamp in microseconds.
    pub fn first(&self) -> Option<u64> {
        self.first
    }

    /// Latest timestamp in microseconds.
    pub fn last(&self) -> Option<u64> {
        self.last
    }

    /// Seconds between the earliest and the latest timestamp.
    pub fn duration_s(&self) -> Option<f64> {
        Some((self.last? - self.first?) as f64 / 1e6)
    }

    /// Seconds from the earliest timestamp to `time_us`.
    pub fn since_start_s(&self, time_us: u64) -> f64 {
        let first = self.first.unwrap_or(time_us);
        (time_us as f64 - first as f64) / 1e6
    }
}

/// Where the timestamp of a message type lives.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TimeField {
    index: usize,
    /// Microseconds per unit: 1 for `TimeUS`, 1000 for the `TimeMS` of old logs.
    scale: u64,
}

impl TimeField {
    /// Finds the timestamp column of a layout.
    pub fn find(format: &FormatDef) -> Option<Self> {
        if let Some(index) = format.field_index("TimeUS") {
            return Some(Self { index, scale: 1 });
        }
        format
            .field_index("TimeMS")
            .map(|index| Self { index, scale: 1000 })
    }

    /// Reads the timestamp of a record in microseconds.
    #[inline]
    pub fn read(&self, record: &Record<'_, '_>) -> Option<u64> {
        record.u64(self.index).map(|t| t.saturating_mul(self.scale))
    }
}

/// Rounds to `digits` decimal places. Reports round their numbers so the
/// JSON stays readable and stable; non-finite values pass through.
pub fn round_to(value: f64, digits: i32) -> f64 {
    if !value.is_finite() {
        return value;
    }
    let factor = 10f64.powi(digits);
    let rounded = (value * factor).round() / factor;
    // Avoid "-0.0" in the output.
    if rounded == 0.0 {
        0.0
    } else {
        rounded
    }
}

/// Rounds an optional value, dropping non-finite numbers.
pub fn round_opt(value: Option<f64>, digits: i32) -> Option<f64> {
    value.filter(|v| v.is_finite()).map(|v| round_to(v, digits))
}

/// Percentile with linear interpolation between order statistics, the
/// default of numpy's `percentile`. `q` is in percent. The slice is sorted
/// in place. Returns `None` for an empty slice.
pub fn percentile(values: &mut [f64], q: f64) -> Option<f64> {
    if values.is_empty() {
        return None;
    }
    values.sort_unstable_by(f64::total_cmp);
    let rank = (q.clamp(0.0, 100.0) / 100.0) * (values.len() - 1) as f64;
    let below = rank.floor() as usize;
    let above = (below + 1).min(values.len() - 1);
    let fraction = rank - below as f64;
    Some(values[below] + (values[above] - values[below]) * fraction)
}

/// Median of a slice, which is sorted in place.
pub fn median(values: &mut [f64]) -> Option<f64> {
    percentile(values, 50.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn verdict_order_is_severity() {
        assert!(Verdict::Fail > Verdict::Warn);
        assert!(Verdict::Warn > Verdict::Pass);
        assert!(Verdict::Pass > Verdict::NoData);
        let worst = [Verdict::Pass, Verdict::Warn, Verdict::NoData]
            .into_iter()
            .max();
        assert_eq!(worst, Some(Verdict::Warn));
        assert_eq!(Verdict::NoData.label(), "no_data");
        assert_eq!(
            serde_json::to_string(&Verdict::NoData).unwrap(),
            "\"no_data\""
        );
        assert_eq!(serde_json::to_string(&Verdict::Fail).unwrap(), "\"fail\"");
    }

    #[test]
    fn limits_grade_both_directions() {
        let high = Limit::new(30.0, 60.0);
        assert_eq!(high.grade_high(29.9), Verdict::Pass);
        assert_eq!(high.grade_high(30.0), Verdict::Warn);
        assert_eq!(high.grade_high(59.9), Verdict::Warn);
        assert_eq!(high.grade_high(60.0), Verdict::Fail);
        let low = Limit::new(3.5, 3.3);
        assert_eq!(low.grade_low(3.5), Verdict::Pass);
        assert_eq!(low.grade_low(3.49), Verdict::Warn);
        assert_eq!(low.grade_low(3.3), Verdict::Warn);
        assert_eq!(low.grade_low(3.29), Verdict::Fail);
        // NaN compares false with everything, which used to read as a pass.
        assert_eq!(high.grade_high(f64::NAN), Verdict::NoData);
        assert_eq!(low.grade_low(f64::NAN), Verdict::NoData);
        assert_eq!(high.grade_high(f64::INFINITY), Verdict::Fail);
        assert_eq!(low.grade_low(f64::NEG_INFINITY), Verdict::Fail);
    }

    #[test]
    fn percentiles_match_numpy() {
        // numpy.percentile([1, 2, 3, 4], [0, 25, 50, 95, 100])
        let mut v = [4.0, 1.0, 3.0, 2.0];
        assert_eq!(percentile(&mut v, 0.0), Some(1.0));
        assert_eq!(percentile(&mut v, 25.0), Some(1.75));
        assert_eq!(percentile(&mut v, 50.0), Some(2.5));
        assert!((percentile(&mut v, 95.0).unwrap() - 3.85).abs() < 1e-12);
        assert_eq!(percentile(&mut v, 100.0), Some(4.0));
        assert_eq!(median(&mut [5.0]), Some(5.0));
        assert_eq!(median(&mut []), None);
    }

    #[test]
    fn rounding() {
        assert_eq!(round_to(1.23456, 2), 1.23);
        assert_eq!(round_to(-0.0001, 2), 0.0);
        assert!(round_to(-0.0001, 2).is_sign_positive());
        assert!(round_to(f64::NAN, 2).is_nan());
        assert_eq!(round_opt(Some(f64::INFINITY), 2), None);
        assert_eq!(round_opt(Some(2.005), 1), Some(2.0));
        assert_eq!(round_opt(None, 1), None);
    }

    #[test]
    fn time_range() {
        let mut range = TimeRange::default();
        assert_eq!(range.duration_s(), None);
        range.add(5_000_000);
        range.add(2_000_000);
        range.add(9_500_000);
        assert_eq!(range.first(), Some(2_000_000));
        assert_eq!(range.last(), Some(9_500_000));
        assert_eq!(range.duration_s(), Some(7.5));
        assert_eq!(range.since_start_s(3_000_000), 1.0);
    }
}
