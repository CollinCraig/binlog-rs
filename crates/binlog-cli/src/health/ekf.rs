//! Estimator health from `XKF4` (EKF3) or `NKF4` (EKF2): innovation test
//! ratios, fault and solution status flags, lane switches.

use std::collections::BTreeMap;

use serde::Serialize;

use super::FlightClock;
use crate::common::{percentile, round_to, Limit, Verdict};

/// Innovation test ratio. 1.0 is the point where the EKF rejects the
/// measurement; 0.5 is where ground stations turn the indicator amber.
pub const INNOVATION_LIMIT: Limit = Limit::new(0.5, 1.0);
/// Changes of the primary EKF core during the log.
pub const LANE_SWITCH_LIMIT: Limit = Limit::new(1.0, 3.0);
/// Fault status bits that mean the filter state itself is invalid
/// (quaternion or velocity is NaN).
pub const FAULT_FAIL_MASK: u64 = 0x03;
/// Fault status bits for badly conditioned fusion steps (magnetometer X, Y,
/// Z, airspeed, sideslip). Bit 7 ("filter not initialised") is expected at
/// start-up and is reported but not graded.
pub const FAULT_WARN_MASK: u64 = 0x7c;

/// The EKF generation a log's innovations came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum EkfFamily {
    /// EKF2, `NKF4` records.
    Nkf,
    /// EKF3, `XKF4` records. Preferred when both are logged.
    Xkf,
}

impl EkfFamily {
    /// The message name the samples come from.
    pub fn message(self) -> &'static str {
        match self {
            Self::Nkf => "NKF4",
            Self::Xkf => "XKF4",
        }
    }
}

/// One `XKF4`/`NKF4` record.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EkfSample {
    /// Timestamp in microseconds.
    pub t_us: u64,
    /// Velocity innovation test ratio (`SV`).
    pub sv: f64,
    /// Position innovation test ratio (`SP`).
    pub sp: f64,
    /// Height innovation test ratio (`SH`).
    pub sh: f64,
    /// Magnetometer innovation test ratio (`SM`).
    pub sm: f64,
    /// Filter fault status bits (`FS`).
    pub fs: u64,
    /// Timeout status bits (`TS`).
    pub ts: u64,
    /// Solution status bits (`SS`).
    pub ss: u64,
    /// Index of the primary core (`PI`), if logged.
    pub pi: Option<i64>,
}

/// Samples per EKF core.
pub type EkfCores = BTreeMap<u8, Vec<EkfSample>>;

/// Samples per block of a [`SampleBlocks`]: 65,536 samples, 5 MiB.
const BLOCK_SAMPLES: usize = 1 << 16;

/// The samples of one core as `health` collects them, in blocks of at
/// most [`BLOCK_SAMPLES`].
///
/// A `Vec` doubles its capacity as it grows and copies itself each time,
/// so while a log of millions of tiny `XKF4` records was read the samples
/// took up to three times their size. Blocks are never copied and waste at
/// most one block. The first block starts small, so a short log stays
/// small.
#[derive(Debug, Default)]
pub(crate) struct SampleBlocks {
    blocks: Vec<Vec<EkfSample>>,
}

impl SampleBlocks {
    /// Appends one sample.
    pub(crate) fn push(&mut self, sample: EkfSample) {
        match self.blocks.last_mut() {
            Some(block) if block.len() < BLOCK_SAMPLES => block.push(sample),
            last => {
                let mut block = if last.is_none() {
                    Vec::new()
                } else {
                    Vec::with_capacity(BLOCK_SAMPLES)
                };
                block.push(sample);
                self.blocks.push(block);
            }
        }
    }

    /// True if no sample was collected.
    pub(crate) fn is_empty(&self) -> bool {
        self.blocks.is_empty()
    }
}

/// One core's samples as consecutive blocks; a plain `Vec` is one block.
type Blocks<'a> = &'a [Vec<EkfSample>];

/// Number of samples in a core's blocks.
fn sample_count(blocks: Blocks<'_>) -> usize {
    blocks.iter().map(Vec::len).sum()
}

/// Statistics of one innovation test ratio.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct RatioStats {
    /// Highest value.
    pub peak: f64,
    /// 95th percentile (linear interpolation).
    pub p95: f64,
    /// Mean value.
    pub mean: f64,
    /// Seconds since boot at the highest value.
    pub t_peak_s: f64,
}

/// The four innovation test ratios. A ratio without a single finite value is
/// `None`: nothing was measured, which is not the same as a ratio of zero.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Ratios {
    /// Velocity (`SV`).
    pub sv: Option<RatioStats>,
    /// Position (`SP`).
    pub sp: Option<RatioStats>,
    /// Height (`SH`).
    pub sh: Option<RatioStats>,
    /// Magnetometer (`SM`).
    pub sm: Option<RatioStats>,
}

impl Ratios {
    /// Highest value of the four ratios, `None` if none was measured.
    fn max_peak(&self) -> Option<f64> {
        [self.sv, self.sp, self.sh, self.sm]
            .into_iter()
            .flatten()
            .map(|stats| stats.peak)
            .reduce(f64::max)
    }
}

/// Status flags over a set of samples.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct StatusFlags {
    /// Bitwise OR of every `FS` value: any fault that ever occurred.
    pub fault_status_or: u64,
    /// Samples with a non-zero `FS`.
    pub fault_samples: u64,
    /// Bitwise OR of every `TS` value: any timeout that ever occurred.
    pub timeout_status_or: u64,
    /// Last `SS` value.
    pub solution_status_last: u64,
    /// Bitwise AND of every `SS` value: flags that were always set.
    pub solution_status_and: u64,
    /// Bitwise OR of every `SS` value: flags that were ever set.
    pub solution_status_or: u64,
}

/// Figures of one EKF core.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct CoreReport {
    /// Core index (`C`).
    pub core: u8,
    /// Number of records.
    pub samples: usize,
    /// Innovation test ratios.
    pub ratios: Ratios,
    /// Status flags.
    pub flags: StatusFlags,
}

/// Limits used to grade the estimator.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct EkfThresholds {
    /// Innovation test ratio (peak).
    pub innovation_ratio: Limit,
    /// Primary core changes.
    pub lane_switches: Limit,
    /// `FS` bits that fail the check.
    pub fault_fail_mask: u64,
    /// `FS` bits that draw a warning.
    pub fault_warn_mask: u64,
}

/// The estimator section of the health report.
#[derive(Debug, Clone, Serialize)]
pub struct EkfReport {
    /// Worst verdict of the graded metrics.
    pub verdict: Verdict,
    /// What drew a warning or a failure, or why there is no data.
    pub reasons: Vec<String>,
    /// Message the samples came from: `"XKF4"` or `"NKF4"`.
    pub source: Option<&'static str>,
    /// Records of the primary core that were graded.
    pub samples: usize,
    /// How the graded samples were chosen: `"primary_core"` (records where
    /// the core equals `PI`) or `"first_core"`.
    pub selection: Option<&'static str>,
    /// Highest innovation test ratio of the graded samples, absent if none
    /// of them holds a finite ratio.
    pub max_ratio: Option<f64>,
    /// Innovation test ratios of the graded samples, absent if none of them
    /// holds a finite ratio.
    pub ratios: Option<Ratios>,
    /// Status flags of the graded samples.
    pub flags: Option<StatusFlags>,
    /// Changes of the primary core.
    pub lane_switches: u64,
    /// Figures per core.
    pub cores: Vec<CoreReport>,
    /// Limits used for grading.
    pub thresholds: EkfThresholds,
}

/// Undoes the sign of an innovation ratio that overflowed its log field.
///
/// The ratio is a square root, so it is never negative. ArduPilot logs it
/// as `(int16_t)(100 * ratio)`, and a ratio from 327.68 up wraps: 400
/// reads as -255.36. Adding the range of the field gives the value back
/// (up to 655.35; past that the field holds only the remainder). A value
/// below that range is damage and counts as the smallest ratio that wraps.
/// Either way it is far past the failure limit, where the negative number
/// would have graded as a pass.
fn unwrap_ratio(value: f64) -> f64 {
    if value < 0.0 && value.is_finite() {
        (value + 655.36).max(327.68)
    } else {
        value
    }
}

/// Statistics of one ratio, `None` without a finite value. `values` is scratch space for the percentile,
/// shared by the four ratios so that it is allocated once.
fn ratio_stats<'a>(
    samples: impl Iterator<Item = &'a EkfSample>,
    values: &mut Vec<f64>,
    pick: impl Fn(&EkfSample) -> f64,
) -> Option<RatioStats> {
    values.clear();
    let mut peak = f64::NEG_INFINITY;
    let mut t_peak = 0u64;
    let mut sum = 0.0;
    for sample in samples {
        let v = unwrap_ratio(pick(sample));
        if !v.is_finite() {
            continue;
        }
        if v > peak {
            peak = v;
            t_peak = sample.t_us;
        }
        sum += v;
        values.push(v);
    }
    if values.is_empty() {
        return None;
    }
    let mean = sum / values.len() as f64;
    Some(RatioStats {
        peak: round_to(peak, 4),
        p95: round_to(percentile(values, 95.0).unwrap_or(peak), 4),
        mean: round_to(mean, 4),
        t_peak_s: round_to(t_peak as f64 / 1e6, 3),
    })
}

/// The ratios of `len` samples. The samples are borrowed, never copied: a
/// crafted log can hold millions of tiny `XKF4` records.
fn ratios<'a, I>(samples: I, len: usize) -> Ratios
where
    I: Iterator<Item = &'a EkfSample> + Clone,
{
    let mut values = Vec::with_capacity(len);
    Ratios {
        sv: ratio_stats(samples.clone(), &mut values, |s| s.sv),
        sp: ratio_stats(samples.clone(), &mut values, |s| s.sp),
        sh: ratio_stats(samples.clone(), &mut values, |s| s.sh),
        sm: ratio_stats(samples, &mut values, |s| s.sm),
    }
}

fn flags<'a>(samples: impl Iterator<Item = &'a EkfSample>) -> StatusFlags {
    let mut empty = true;
    let mut out = StatusFlags {
        fault_status_or: 0,
        fault_samples: 0,
        timeout_status_or: 0,
        solution_status_last: 0,
        solution_status_and: u64::MAX,
        solution_status_or: 0,
    };
    for sample in samples {
        empty = false;
        out.fault_status_or |= sample.fs;
        out.fault_samples += u64::from(sample.fs != 0);
        out.timeout_status_or |= sample.ts;
        out.solution_status_last = sample.ss;
        out.solution_status_and &= sample.ss;
        out.solution_status_or |= sample.ss;
    }
    if empty {
        out.solution_status_and = 0;
    }
    out
}

/// Changes of the primary core, from the `PI` of every record.
///
/// The records of the primary core alone are not enough: when the core that
/// takes over is not in the log, they just stop. Records are compared within
/// one flight, so two joined flights on different lanes are not a change.
fn lane_switches(cores: &[(u8, Blocks<'_>)]) -> u64 {
    let mut lanes: Vec<(u32, u64, i64)> = Vec::new();
    for (_, blocks) in cores {
        let mut clock = FlightClock::default();
        for sample in blocks.iter().flatten() {
            let flight = clock.flight_at(sample.t_us);
            if let Some(lane) = sample.pi.filter(|lane| *lane >= 0) {
                lanes.push((flight, sample.t_us, lane));
            }
        }
    }
    lanes.sort_by_key(|row| (row.0, row.1));
    lanes
        .windows(2)
        .filter(|w| w[0].0 == w[1].0 && w[0].2 != w[1].2)
        .count() as u64
}

/// Builds the estimator section from the collected samples.
pub fn analyze(family: Option<EkfFamily>, cores: &EkfCores) -> EkfReport {
    let cores: Vec<(u8, Blocks<'_>)> = cores
        .iter()
        .map(|(&core, samples)| (core, std::slice::from_ref(samples)))
        .collect();
    analyze_blocks(family, &cores)
}

/// [`analyze`] on the blocks `health` collects.
pub(crate) fn analyze_collected(
    family: Option<EkfFamily>,
    cores: &BTreeMap<u8, SampleBlocks>,
) -> EkfReport {
    let cores: Vec<(u8, Blocks<'_>)> = cores
        .iter()
        .map(|(&core, samples)| (core, samples.blocks.as_slice()))
        .collect();
    analyze_blocks(family, &cores)
}

/// The analysis, on each core's samples in blocks, cores in ascending order.
fn analyze_blocks(family: Option<EkfFamily>, cores: &[(u8, Blocks<'_>)]) -> EkfReport {
    let thresholds = EkfThresholds {
        innovation_ratio: INNOVATION_LIMIT,
        lane_switches: LANE_SWITCH_LIMIT,
        fault_fail_mask: FAULT_FAIL_MASK,
        fault_warn_mask: FAULT_WARN_MASK,
    };
    let total: usize = cores.iter().map(|(_, blocks)| sample_count(blocks)).sum();
    let Some(family) = family.filter(|_| total > 0) else {
        return EkfReport {
            verdict: Verdict::NoData,
            reasons: vec![String::from("no XKF4 or NKF4 records in the log")],
            source: None,
            samples: 0,
            selection: None,
            max_ratio: None,
            ratios: None,
            flags: None,
            lane_switches: 0,
            cores: Vec::new(),
            thresholds,
        };
    };

    let core_reports: Vec<CoreReport> = cores
        .iter()
        .map(|&(core, blocks)| (core, blocks, sample_count(blocks)))
        .filter(|&(_, _, len)| len > 0)
        .map(|(core, blocks, len)| CoreReport {
            core,
            samples: len,
            ratios: ratios(blocks.iter().flatten(), len),
            flags: flags(blocks.iter().flatten()),
        })
        .collect();

    let lane_switches = lane_switches(cores);

    // Grade the records written by whichever core was primary at the time.
    // References, not copies: 8 bytes per sample instead of 80.
    let mut primary: Vec<&EkfSample> = cores
        .iter()
        .flat_map(|&(core, blocks)| {
            blocks
                .iter()
                .flatten()
                .filter(move |s| s.pi == Some(i64::from(core)))
        })
        .collect();
    let selection = if primary.is_empty() {
        primary = cores
            .iter()
            .find(|(_, blocks)| sample_count(blocks) > 0)
            .map(|(_, blocks)| blocks.iter().flatten().collect())
            .unwrap_or_default();
        "first_core"
    } else {
        primary.sort_by_key(|s| s.t_us);
        "primary_core"
    };

    let graded = ratios(primary.iter().copied(), primary.len());
    let graded_flags = flags(primary.iter().copied());
    let named = [
        ("velocity (SV)", graded.sv),
        ("position (SP)", graded.sp),
        ("height (SH)", graded.sh),
        ("magnetometer (SM)", graded.sm),
    ];
    let max_ratio = graded.max_peak();

    let mut verdict = Verdict::Pass;
    let mut reasons = Vec::new();
    for (label, stats) in named {
        let Some(stats) = stats else { continue };
        let v = INNOVATION_LIMIT.grade_high(stats.peak);
        if v > Verdict::Pass {
            reasons.push(format!(
                "{label} innovation ratio peaked at {:.2} at {:.1} s (warn at {}, fail at {})",
                stats.peak, stats.t_peak_s, INNOVATION_LIMIT.warn, INNOVATION_LIMIT.fail
            ));
        }
        verdict = verdict.max(v);
    }
    let faults = graded_flags.fault_status_or;
    if faults & FAULT_FAIL_MASK != 0 {
        reasons.push(format!(
            "filter fault status 0x{faults:02x}: the filter state was invalid"
        ));
        verdict = verdict.max(Verdict::Fail);
    } else if faults & FAULT_WARN_MASK != 0 {
        reasons.push(format!(
            "filter fault status 0x{faults:02x}: badly conditioned fusion"
        ));
        verdict = verdict.max(Verdict::Warn);
    }
    let v = LANE_SWITCH_LIMIT.grade_high(lane_switches as f64);
    if v > Verdict::Pass {
        reasons.push(format!(
            "{lane_switches} primary core changes (warn at {}, fail at {})",
            LANE_SWITCH_LIMIT.warn, LANE_SWITCH_LIMIT.fail
        ));
    }
    verdict = verdict.max(v);

    if verdict == Verdict::Pass && max_ratio.is_none() {
        verdict = Verdict::NoData;
        reasons.push(String::from("no finite innovation ratio in the records"));
    }

    EkfReport {
        verdict,
        reasons,
        source: Some(family.message()),
        samples: primary.len(),
        selection: Some(selection),
        max_ratio,
        ratios: max_ratio.map(|_| graded),
        flags: Some(graded_flags),
        lane_switches,
        cores: core_reports,
        thresholds,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(t: u64, ratio: f64, pi: Option<i64>) -> EkfSample {
        EkfSample {
            t_us: t * 100_000,
            sv: ratio,
            sp: ratio * 0.5,
            sh: ratio * 0.25,
            sm: ratio * 0.1,
            fs: 0,
            ts: 0,
            ss: 0x1ff,
            pi,
        }
    }

    fn cores(per_core: &[(u8, Vec<EkfSample>)]) -> EkfCores {
        per_core.iter().cloned().collect()
    }

    /// BL-2: `health` collects into blocks instead of one `Vec` per core.
    /// The report must not change, across block edges, primary core
    /// switches and repeated timestamps.
    #[test]
    fn blocks_give_the_same_report_as_vecs() {
        let mut seed = 0x9e37_79b9_7f4a_7c15u64;
        let mut next = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        let per_core = BLOCK_SAMPLES + BLOCK_SAMPLES / 2 + 7;
        let mut vecs = EkfCores::new();
        let mut blocks: BTreeMap<u8, SampleBlocks> = BTreeMap::new();
        for i in 0..per_core as u64 {
            // The primary core changes every 1000 records.
            let primary = (i / 1000 % 3) as i64;
            for core in 0..3u8 {
                let r = next();
                let s = EkfSample {
                    // Pairs of records share a timestamp.
                    t_us: i / 2 * 10_000,
                    sv: (r % 1000) as f64 * 0.001,
                    sp: (r >> 10 & 0xfff) as f64 * 0.0005,
                    sh: if r % 97 == 0 {
                        f64::NAN
                    } else {
                        (r >> 22 & 0xff) as f64 * 0.01
                    },
                    sm: (r >> 30 & 0x3ff) as f64 * 0.002,
                    fs: u64::from(r % 5000 == 0) << 2,
                    ts: r >> 40 & 0x3,
                    ss: r >> 50 & 0x3ff,
                    pi: (r % 11 != 0).then_some(primary),
                };
                vecs.entry(core).or_default().push(s);
                blocks.entry(core).or_default().push(s);
            }
        }
        // No block grows past its size: nothing doubles or copies.
        for samples in blocks.values() {
            assert_eq!(samples.blocks.len(), 2);
            assert!(samples.blocks.iter().all(|b| b.capacity() <= BLOCK_SAMPLES));
        }
        let json = |r: &EkfReport| serde_json::to_string(r).unwrap();
        let from_vecs = analyze(Some(EkfFamily::Xkf), &vecs);
        let from_blocks = analyze_collected(Some(EkfFamily::Xkf), &blocks);
        assert_eq!(json(&from_vecs), json(&from_blocks));
        assert_eq!(from_blocks.selection, Some("primary_core"));
        assert!(from_blocks.lane_switches > 0);

        // The first core fallback, without a primary core index.
        for samples in vecs.values_mut() {
            samples.iter_mut().for_each(|s| s.pi = None);
        }
        let mut blocks: BTreeMap<u8, SampleBlocks> = BTreeMap::new();
        for (&core, samples) in &vecs {
            samples
                .iter()
                .for_each(|s| blocks.entry(core).or_default().push(*s));
        }
        let from_vecs = analyze(Some(EkfFamily::Nkf), &vecs);
        let from_blocks = analyze_collected(Some(EkfFamily::Nkf), &blocks);
        assert_eq!(json(&from_vecs), json(&from_blocks));
        assert_eq!(from_blocks.selection, Some("first_core"));
    }

    #[test]
    fn no_data() {
        let report = analyze(None, &EkfCores::new());
        assert_eq!(report.verdict, Verdict::NoData);
        assert_eq!(report.source, None);
        let report = analyze(Some(EkfFamily::Xkf), &EkfCores::new());
        assert_eq!(report.verdict, Verdict::NoData);
    }

    #[test]
    fn healthy_filter_passes_with_p95_and_peak() {
        // Ratios 0.00, 0.01, ..., 0.40 on the primary core.
        let primary: Vec<_> = (0..=40)
            .map(|i| sample(i, i as f64 * 0.01, Some(0)))
            .collect();
        let other: Vec<_> = (0..=40).map(|i| sample(i, 0.9, Some(0))).collect();
        let report = analyze(Some(EkfFamily::Xkf), &cores(&[(0, primary), (1, other)]));
        assert_eq!(report.verdict, Verdict::Pass, "{:?}", report.reasons);
        assert_eq!(report.source, Some("XKF4"));
        assert_eq!(report.selection, Some("primary_core"));
        assert_eq!(report.samples, 41);
        assert_eq!(report.max_ratio, Some(0.4));
        let r = report.ratios.unwrap();
        // numpy.percentile(arange(41) / 100, 95) == 0.38
        let (sv, sp) = (r.sv.unwrap(), r.sp.unwrap());
        assert_eq!((sv.peak, sv.p95, sv.mean), (0.4, 0.38, 0.2));
        assert_eq!((sp.peak, sp.p95), (0.2, 0.19));
        assert_eq!((r.sh.unwrap().peak, r.sm.unwrap().peak), (0.1, 0.04));
        assert_eq!(sv.t_peak_s, 4.0);
        let f = report.flags.unwrap();
        assert_eq!(f.fault_status_or, 0);
        assert_eq!(
            (f.solution_status_last, f.solution_status_and),
            (0x1ff, 0x1ff)
        );
        // The other core is reported but not graded.
        assert_eq!(report.cores.len(), 2);
        assert_eq!(report.cores[1].ratios.sv.unwrap().peak, 0.9);
        assert_eq!(report.lane_switches, 0);
    }

    #[test]
    fn innovation_limits() {
        let run = |ratio: f64| {
            let mut samples: Vec<_> = (0..50).map(|i| sample(i, 0.1, Some(0))).collect();
            samples[25].sm = ratio;
            analyze(Some(EkfFamily::Xkf), &cores(&[(0, samples)]))
        };
        assert_eq!(run(0.49).verdict, Verdict::Pass);
        let report = run(0.5);
        assert_eq!(report.verdict, Verdict::Warn);
        assert!(report.reasons[0].contains("magnetometer (SM)"));
        assert!(report.reasons[0].contains("2.5 s"));
        assert_eq!(run(0.99).verdict, Verdict::Warn);
        assert_eq!(run(1.0).verdict, Verdict::Fail);
        assert_eq!(run(3.7).max_ratio, Some(3.7));
    }

    /// A ratio of 327.68 or more wraps in the int16 log field and reads as
    /// a negative number, which used to grade as a pass.
    #[test]
    fn a_ratio_that_overflowed_its_log_field_fails() {
        for (logged, ratio) in [(-255.36, 400.0), (-327.68, 327.68), (-0.01, 655.35)] {
            let mut samples: Vec<_> = (0..50).map(|i| sample(i, 0.1, Some(0))).collect();
            samples[25].sp = logged;
            let report = analyze(Some(EkfFamily::Xkf), &cores(&[(0, samples)]));
            assert_eq!(report.verdict, Verdict::Fail, "{logged}");
            assert_eq!(report.max_ratio, Some(ratio));
        }
        // Not a value an int16 field can hold: damage, never a pass.
        assert_eq!(unwrap_ratio(-1e30), 327.68);
        assert!(unwrap_ratio(f64::NAN).is_nan());
        assert_eq!(unwrap_ratio(0.0), 0.0);
    }

    #[test]
    fn fault_bits() {
        let run = |fs: u64| {
            let mut samples: Vec<_> = (0..20).map(|i| sample(i, 0.1, Some(0))).collect();
            samples[3].fs = fs;
            samples[4].fs = fs;
            analyze(Some(EkfFamily::Xkf), &cores(&[(0, samples)]))
        };
        // Bit 7, "not initialised", is reported but not graded.
        let report = run(0x80);
        assert_eq!(report.verdict, Verdict::Pass);
        let f = report.flags.unwrap();
        assert_eq!((f.fault_status_or, f.fault_samples), (0x80, 2));
        // Badly conditioned magnetometer fusion warns.
        let report = run(0x04);
        assert_eq!(report.verdict, Verdict::Warn);
        assert!(report.reasons[0].contains("0x04"));
        // NaN states fail.
        assert_eq!(run(0x01).verdict, Verdict::Fail);
        assert_eq!(run(0x02).verdict, Verdict::Fail);
    }

    #[test]
    fn lane_switches_follow_the_primary_core() {
        // Core 0 is primary for the first half, core 1 for the second.
        let pi = |i: u64| Some(if i < 10 { 0 } else { 1 });
        let core0: Vec<_> = (0..20).map(|i| sample(i, 0.1, pi(i))).collect();
        let core1: Vec<_> = (0..20).map(|i| sample(i, 0.3, pi(i))).collect();
        let report = analyze(Some(EkfFamily::Xkf), &cores(&[(0, core0), (1, core1)]));
        assert_eq!(report.lane_switches, 1);
        assert_eq!(report.verdict, Verdict::Warn);
        assert_eq!(report.samples, 20);
        // Graded: ten samples at 0.1 from core 0, then ten at 0.3 from core 1.
        assert_eq!(report.ratios.unwrap().sv.unwrap().peak, 0.3);
        assert!(report.reasons[0].contains("1 primary core changes"));
    }

    /// Only the records of the primary core used to be compared, so a switch
    /// to a core that is not in the log was no switch at all.
    #[test]
    fn a_switch_to_a_core_without_records_counts() {
        let samples: Vec<_> = (0..40)
            .map(|i| sample(i, 0.1, Some((i / 10 % 2) as i64)))
            .collect();
        let report = analyze(Some(EkfFamily::Nkf), &cores(&[(0, samples)]));
        assert_eq!(report.lane_switches, 3);
        assert_eq!(report.verdict, Verdict::Fail);
    }

    /// Sorted by time alone, two joined flights on different lanes took
    /// turns and counted a switch at nearly every record.
    #[test]
    fn joined_flights_on_different_lanes_are_no_switch() {
        let flights = || {
            [0, 1]
                .into_iter()
                .flat_map(|lane| (0..80).map(move |i| sample(i, 0.1, Some(lane))))
                .collect::<Vec<_>>()
        };
        let report = analyze(
            Some(EkfFamily::Xkf),
            &cores(&[(0, flights()), (1, flights())]),
        );
        assert_eq!(report.lane_switches, 0);
        assert_eq!(report.verdict, Verdict::Pass, "{:?}", report.reasons);
    }

    #[test]
    fn ratios_that_are_all_nan_are_not_a_pass() {
        let samples = (0..50).map(|i| sample(i, f64::NAN, Some(0))).collect();
        let report = analyze(Some(EkfFamily::Xkf), &cores(&[(0, samples)]));
        assert_eq!(report.verdict, Verdict::NoData);
        // Nothing was measured, so there is no number to show or compare.
        let json = serde_json::to_value(&report).unwrap();
        assert!(json["max_ratio"].is_null(), "{json}");
        assert!(json["ratios"].is_null(), "{json}");
        for name in ["sv", "sp", "sh", "sm"] {
            let core = &json["cores"][0]["ratios"];
            assert!(core[name].is_null(), "{name}: {core}");
        }
        // The records themselves and their flags are still reported.
        assert_eq!((report.samples, report.cores[0].samples), (50, 50));
        assert_eq!(report.flags.unwrap().solution_status_last, 0x1ff);
    }

    /// One dead ratio must not read as zero beside three measured ones, and
    /// a measured zero is still a measurement.
    #[test]
    fn a_single_ratio_that_is_all_nan_is_absent() {
        let samples = (0..50)
            .map(|i| EkfSample {
                sh: f64::NAN,
                sm: 0.0,
                ..sample(i, 0.2, Some(0))
            })
            .collect();
        let report = analyze(Some(EkfFamily::Xkf), &cores(&[(0, samples)]));
        assert_eq!(report.verdict, Verdict::Pass);
        assert_eq!(report.max_ratio, Some(0.2));
        let json = serde_json::to_value(&report).unwrap();
        assert!(json["ratios"]["sh"].is_null(), "{json}");
        assert_eq!(json["ratios"]["sm"]["peak"], 0.0);
        assert_eq!(json["ratios"]["sv"]["peak"], 0.2);
    }

    #[test]
    fn logs_without_a_primary_index_use_the_first_core() {
        let samples: Vec<_> = (0..10).map(|i| sample(i, 0.2, None)).collect();
        let report = analyze(Some(EkfFamily::Nkf), &cores(&[(0, samples)]));
        assert_eq!(report.source, Some("NKF4"));
        assert_eq!(report.selection, Some("first_core"));
        assert_eq!(report.samples, 10);
        assert_eq!(report.verdict, Verdict::Pass);
    }
}
