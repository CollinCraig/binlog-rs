//! Battery health: internal resistance from dV/dI, voltage sag, loaded cell
//! voltage and charge used.
//!
//! Default chemistry profiles, limits, and estimators for LiPo and Li-ion packs.

use std::collections::BTreeMap;
use std::fmt::Write as _;

use serde::Serialize;

use super::flights::{FlightClock, Flights};
use crate::common::{median, percentile, round_opt, round_to, Limit, Verdict};

/// Below this spread of current (97.5th minus 2.5th percentile, in A) the
/// resistance estimate is not trustworthy and is not reported.
pub const MIN_CURRENT_SPAN_A: f64 = 3.0;

/// A flight with fewer valid samples is not graded.
const MIN_SAMPLES: usize = 10;
/// A current is checked against the voltage if it is this far, in A, and
/// this many times above the next lower one.
const OUTLIER_GAP_A: f64 = 5.0;
const OUTLIER_FACTOR: f64 = 1.5;
/// No battery monitor measures more than this, in A.
const MAX_CURRENT_A: f64 = 10_000.0;
/// No pack has less resistance than this per volt, in ohm: 1 mOhm for 4S.
const MIN_OHM_PER_VOLT: f64 = 6e-5;

/// Cell chemistry of a battery profile.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Chemistry {
    /// Lithium polymer pouch cells.
    Lipo,
    /// Lithium ion cylindrical cells (21700 class).
    Liion,
}

/// A battery chemistry profile with its limits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryProfile {
    /// Profile name as given to `--battery`.
    pub name: &'static str,
    /// Cell chemistry.
    pub chemistry: Chemistry,
    /// Cell count fixed by the profile, or `None` to detect it.
    pub cells: Option<u32>,
    /// Voltage of a full cell.
    pub cell_full_v: f64,
    /// Nominal cell voltage.
    pub cell_nominal_v: f64,
    /// Lowest loaded cell voltage before a warning.
    pub cell_warn_v: f64,
    /// Loaded cell voltage that fails the check.
    pub cell_fail_v: f64,
    /// Internal resistance per cell that draws a warning, in milliohm.
    pub ir_warn_mohm_per_cell: f64,
    /// Internal resistance per cell that fails the check, in milliohm.
    pub ir_fail_mohm_per_cell: f64,
    /// Leads, connector and power module, added once per pack, in milliohm.
    pub harness_mohm: f64,
    /// Sag per cell that draws a warning, in V.
    pub sag_warn_v_per_cell: f64,
    /// Sag per cell that fails the check, in V.
    pub sag_fail_v_per_cell: f64,
}

/// Generic LiPo limits, cell count detected from the log.
pub const LIPO: BatteryProfile = BatteryProfile {
    name: "lipo",
    chemistry: Chemistry::Lipo,
    cells: None,
    cell_full_v: 4.20,
    cell_nominal_v: 3.70,
    cell_warn_v: 3.50,
    cell_fail_v: 3.30,
    ir_warn_mohm_per_cell: 8.0,
    ir_fail_mohm_per_cell: 15.0,
    harness_mohm: 4.0,
    sag_warn_v_per_cell: 0.30,
    sag_fail_v_per_cell: 0.50,
};

/// Generic 21700 class Li-ion limits, cell count detected from the log.
pub const LIION: BatteryProfile = BatteryProfile {
    name: "liion",
    chemistry: Chemistry::Liion,
    cells: None,
    cell_full_v: 4.20,
    cell_nominal_v: 3.60,
    cell_warn_v: 3.00,
    cell_fail_v: 2.75,
    ir_warn_mohm_per_cell: 30.0,
    ir_fail_mohm_per_cell: 45.0,
    harness_mohm: 4.0,
    sag_warn_v_per_cell: 0.55,
    sag_fail_v_per_cell: 0.80,
};

/// Names accepted by `--battery`.
pub const PROFILE_NAMES: [&str; 4] = ["lipo", "liion", "lipo-4s", "liion-4s-21700"];

impl BatteryProfile {
    /// Looks a profile up by name.
    pub fn by_name(name: &str) -> Option<Self> {
        match name {
            "lipo" => Some(LIPO),
            "liion" => Some(LIION),
            "lipo-4s" => Some(Self {
                name: "lipo-4s",
                cells: Some(4),
                ..LIPO
            }),
            "liion-4s-21700" => Some(Self {
                name: "liion-4s-21700",
                cells: Some(4),
                ..LIION
            }),
            _ => None,
        }
    }

    /// The same profile with a fixed cell count.
    pub fn with_cells(self, cells: u32) -> Self {
        Self {
            cells: Some(cells),
            ..self
        }
    }

    /// Cell count: the profile's own, or the smallest count that explains
    /// the highest voltage seen (with 50 mV per cell of headroom).
    pub fn resolve_cells(&self, max_voltage: f64) -> u32 {
        if let Some(cells) = self.cells {
            return cells;
        }
        if !max_voltage.is_finite() || max_voltage <= 0.0 {
            return 4;
        }
        let cells = (max_voltage / (self.cell_full_v + 0.05) - 1e-9).ceil();
        cells.clamp(1.0, 64.0) as u32
    }

    /// Pack level limits for a cell count.
    pub fn thresholds(&self, cells: u32) -> BatteryThresholds {
        let n = f64::from(cells);
        BatteryThresholds {
            cell_full_v: self.cell_full_v,
            cell_nominal_v: self.cell_nominal_v,
            min_cell_v: Limit::new(self.cell_warn_v, self.cell_fail_v),
            pack_ir_mohm: Limit::new(
                round_to(n * self.ir_warn_mohm_per_cell + self.harness_mohm, 1),
                round_to(n * self.ir_fail_mohm_per_cell + self.harness_mohm, 1),
            ),
            ir_mohm_per_cell: Limit::new(self.ir_warn_mohm_per_cell, self.ir_fail_mohm_per_cell),
            harness_mohm: self.harness_mohm,
            sag_v: Limit::new(
                round_to(n * self.sag_warn_v_per_cell, 2),
                round_to(n * self.sag_fail_v_per_cell, 2),
            ),
            sag_v_per_cell: Limit::new(self.sag_warn_v_per_cell, self.sag_fail_v_per_cell),
        }
    }
}

/// The limits a pack is graded against.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct BatteryThresholds {
    /// Voltage of a full cell.
    pub cell_full_v: f64,
    /// Nominal cell voltage.
    pub cell_nominal_v: f64,
    /// Lowest loaded cell voltage (lower is worse).
    pub min_cell_v: Limit,
    /// Pack resistance: cells times the per-cell limit plus the harness.
    pub pack_ir_mohm: Limit,
    /// Per-cell resistance limits the pack limit is built from.
    pub ir_mohm_per_cell: Limit,
    /// Harness allowance included in the pack limit.
    pub harness_mohm: f64,
    /// Pack sag: cells times the per-cell limit.
    pub sag_v: Limit,
    /// Per-cell sag limits.
    pub sag_v_per_cell: Limit,
}

/// Battery samples collected from `BAT` (or `CURR`) records.
#[derive(Debug, Clone, Default)]
pub struct BatterySeries {
    /// Seconds since boot.
    pub t: Vec<f64>,
    /// Pack voltage in V.
    pub volt: Vec<f64>,
    /// Current in A, NaN where not logged.
    pub curr: Vec<f64>,
    /// Consumed charge in mAh, NaN where not logged.
    pub mah: Vec<f64>,
    /// Resistance estimated by the autopilot in ohm, NaN where not logged.
    pub res: Vec<f64>,
}

impl BatterySeries {
    /// Appends one sample.
    pub fn push(&mut self, t: f64, volt: f64, curr: f64, mah: f64, res: f64) {
        self.t.push(t);
        self.volt.push(volt);
        self.curr.push(curr);
        self.mah.push(mah);
        self.res.push(res);
    }

    /// Number of samples.
    pub fn len(&self) -> usize {
        self.t.len()
    }

    /// True if there are no samples.
    pub fn is_empty(&self) -> bool {
        self.t.is_empty()
    }
}

/// The samples `health` collects from `BAT` or `CURR` records.
#[derive(Debug, Default)]
pub(crate) struct BatteryLog {
    series: BatterySeries,
    /// Flight of every sample, its segment until [`BatteryLog::settle`].
    flights: Vec<u32>,
}

impl BatteryLog {
    /// Appends one sample.
    pub(crate) fn push(&mut self, flight: u32, t: f64, volt: f64, curr: f64, mah: f64, res: f64) {
        self.flights.push(flight);
        self.series.push(t, volt, curr, mah, res);
    }

    /// Replaces the segment of every sample with its flight.
    pub(crate) fn settle(&mut self, flights: &Flights) {
        for (segment, t) in self.flights.iter_mut().zip(&mut self.series.t) {
            let (flight, time_us) = flights.place(*segment);
            *segment = flight;
            *t = time_us.map_or(*t, |us| us as f64 / 1e6);
        }
    }
}

/// Voltage figures of a flight.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct VoltageStats {
    /// First valid sample.
    pub start_v: f64,
    /// Last valid sample.
    pub end_v: f64,
    /// Lowest sample.
    pub min_v: f64,
    /// Highest sample.
    pub max_v: f64,
    /// Seconds since boot at the lowest sample.
    pub t_min_s: f64,
}

/// Current figures of a flight.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct CurrentStats {
    /// Highest current in A.
    pub peak_a: f64,
    /// Mean current in A.
    pub mean_a: f64,
    /// Spread between the 2.5th and 97.5th percentile in A.
    pub span_a: f64,
}

/// Voltage sag figures.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct SagStats {
    /// Resting (no load) voltage the sag is measured from.
    pub rest_v: f64,
    /// `"idle_before_takeoff"` if measured in the first seconds at idle
    /// current, `"extrapolated_to_zero_current"` if computed from the
    /// resistance, `"highest_voltage"` if there is no resistance estimate.
    pub rest_source: &'static str,
    /// Mean voltage over the top 5 % of current samples.
    pub loaded_v: f64,
    /// Resting voltage minus the lowest voltage of the flight.
    pub max_sag_v: f64,
    /// `max_sag_v` divided by the cell count.
    pub max_sag_v_per_cell: f64,
    /// Resting voltage minus the voltage at peak load.
    pub sag_at_peak_v: f64,
    /// `max_sag_v` as a percentage of the resting voltage.
    pub sag_pct: Option<f64>,
}

/// The three resistance estimators, in milliohm.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct IrMethods {
    /// Least squares fit of `V = V0 - R I - k Q`.
    pub regression: Option<f64>,
    /// Median of `-dV/dI` over load steps.
    pub load_steps: Option<f64>,
    /// Slope of the mean voltage against the mean current over current bins.
    pub binned: Option<f64>,
}

/// Internal resistance figures.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct IrStats {
    /// Pack resistance in milliohm: the median of the valid estimators, or
    /// the higher one if only two are valid.
    /// `None` if the current did not vary enough.
    pub estimated_mohm: Option<f64>,
    /// `estimated_mohm` divided by the cell count.
    pub per_cell_mohm: Option<f64>,
    /// `"good"`, `"fair"` or `"poor"` agreement between the estimators, or
    /// the reason why there is no estimate.
    pub quality: String,
    /// The individual estimators.
    pub methods_mohm: IrMethods,
    /// Coefficient of determination of the regression.
    pub regression_r2: f64,
    /// Load steps that entered the step estimator.
    pub load_steps_used: usize,
    /// Resistance logged by the autopilot (`BAT.Res`): median of the second
    /// half of its non-zero values, in milliohm.
    pub logged_res_mohm: Option<f64>,
}

/// The battery section of the health report.
#[derive(Debug, Clone, Serialize)]
pub struct BatteryReport {
    /// Worst verdict of the graded metrics.
    pub verdict: Verdict,
    /// What drew a warning or a failure, or why there is no data.
    pub reasons: Vec<String>,
    /// Message the samples came from: `"BAT"` or `"CURR"`.
    pub source: Option<&'static str>,
    /// Battery instance analysed.
    pub instance: Option<u64>,
    /// Profile name.
    pub profile: &'static str,
    /// Cell chemistry.
    pub chemistry: Chemistry,
    /// Cell count used for the per-cell figures.
    pub cells: Option<u32>,
    /// `"override"` (`--cells`), `"profile"` or `"detected"` (from the
    /// highest voltage).
    pub cells_source: Option<&'static str>,
    /// Valid samples.
    pub samples: usize,
    /// Voltage figures.
    pub voltage: Option<VoltageStats>,
    /// Lowest voltage divided by the cell count.
    pub min_cell_v: Option<f64>,
    /// Current figures, absent without a current sensor.
    pub current: Option<CurrentStats>,
    /// Charge used during the log in mAh (`CurrTot` last minus first, or
    /// integrated current if `CurrTot` is not logged).
    pub consumed_mah: Option<f64>,
    /// Sag figures, absent without a current sensor.
    pub sag: Option<SagStats>,
    /// Resistance figures, absent without a current sensor.
    pub ir: Option<IrStats>,
    /// Limits used for grading.
    pub thresholds: Option<BatteryThresholds>,
    /// Remarks, for example a cell count that does not fit the voltage.
    pub notes: Vec<String>,
}

impl BatteryReport {
    fn no_data(profile: &BatteryProfile, reason: &str) -> Self {
        Self {
            verdict: Verdict::NoData,
            reasons: vec![reason.to_owned()],
            source: None,
            instance: None,
            profile: profile.name,
            chemistry: profile.chemistry,
            cells: None,
            cells_source: None,
            samples: 0,
            voltage: None,
            min_cell_v: None,
            current: None,
            consumed_mah: None,
            sag: None,
            ir: None,
            thresholds: None,
            notes: Vec::new(),
        }
    }

    /// How close the worst graded figure is to its failure limit (1.0 is at
    /// the limit). Picks between flights with the same verdict.
    fn severity(&self) -> f64 {
        let Some(limits) = &self.thresholds else {
            return 0.0;
        };
        let cell = self.min_cell_v.map(|v| {
            (limits.cell_full_v - v) / (limits.cell_full_v - limits.min_cell_v.fail).max(1e-9)
        });
        let ir = self.ir.as_ref().and_then(|ir| ir.estimated_mohm);
        let ir = ir.map(|ir| ir / limits.pack_ir_mohm.fail);
        let sag = self.sag.as_ref().map(|s| s.max_sag_v / limits.sag_v.fail);
        [cell, ir, sag].into_iter().flatten().fold(0.0, f64::max)
    }
}

/// Result of [`resistance_regression`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Regression {
    /// Resistance in ohm.
    pub resistance: f64,
    /// Voltage at zero current and zero charge used.
    pub v0: f64,
    /// Fall of the resting voltage per mAh used, in V.
    pub soc_slope: f64,
    /// Coefficient of determination.
    pub r2: f64,
}

/// Fits `V = V0 - R I - k Q` by least squares.
///
/// The charge term `Q` takes out the slow fall of the resting voltage with
/// state of charge, which would otherwise be mistaken for resistance in a
/// flight that climbs first and hovers later. If the charge does not vary
/// the fit drops that term.
pub fn resistance_regression(volt: &[f64], curr: &[f64], mah: &[f64]) -> Option<Regression> {
    let n = volt.len();
    if n < 3 || curr.len() != n || mah.len() != n {
        return None;
    }
    let nf = n as f64;
    let mean = |v: &[f64]| v.iter().sum::<f64>() / nf;
    let (mv, mi, mq) = (mean(volt), mean(curr), mean(mah));
    // Centred sums of squares and products.
    let (mut sii, mut sqq, mut siq, mut siv, mut sqv, mut svv) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    for ((&v, &i), &q) in volt.iter().zip(curr).zip(mah) {
        let (dv, di, dq) = (v - mv, i - mi, q - mq);
        sii += di * di;
        sqq += dq * dq;
        siq += di * dq;
        siv += di * dv;
        sqv += dq * dv;
        svv += dv * dv;
    }
    // No spread of current, or a NaN sum (a non-finite sample): no fit.
    if sii.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
        return None;
    }
    let det = sii * sqq - siq * siq;
    // Slopes of V against I and Q. Fall back to I alone when Q is constant
    // or collinear with I.
    let (bi, bq) = if sqq > 0.0 && det > 1e-12 * sii * sqq {
        ((siv * sqq - sqv * siq) / det, (sqv * sii - siv * siq) / det)
    } else {
        (siv / sii, 0.0)
    };
    let v0 = mv - bi * mi - bq * mq;
    let ss_res: f64 = volt
        .iter()
        .zip(curr)
        .zip(mah)
        .map(|((&v, &i), &q)| {
            let fitted = v0 + bi * i + bq * q;
            (v - fitted) * (v - fitted)
        })
        .sum();
    let r2 = if svv > 0.0 { 1.0 - ss_res / svv } else { 0.0 };
    // Samples large enough to overflow the sums give a fit of NaN or
    // infinity, which is no fit at all.
    let finite = bi.is_finite() && bq.is_finite() && v0.is_finite() && r2.is_finite();
    finite.then_some(Regression {
        resistance: -bi,
        v0,
        soc_slope: -bq,
        r2,
    })
}

/// Bridges gaps in a series: every non-finite sample takes the last finite
/// value before it, and a gap at the start takes the first finite value.
/// A series without any finite sample becomes all zero.
///
/// A sensor glitch must not read as a step to zero: for the current that
/// would be a load step that never happened, for the charge counter a
/// reset.
fn fill_gaps(values: &[f64]) -> Vec<f64> {
    let mut last = values
        .iter()
        .copied()
        .find(|v| v.is_finite())
        .unwrap_or(0.0);
    values
        .iter()
        .map(|&v| {
            if v.is_finite() {
                last = v;
            }
            last
        })
        .collect()
}

/// Median of `-dV/dI` over load steps: pairs of samples `lag_s` apart whose
/// current differs by at least `min_step_a`. Returns the resistance in ohm
/// (if at least three steps are usable) and the number of steps used.
pub fn resistance_steps(
    t: &[f64],
    volt: &[f64],
    curr: &[f64],
    lag_s: f64,
    min_step_a: f64,
) -> (Option<f64>, usize) {
    let n = t.len();
    if n < 4 || volt.len() != n || curr.len() != n {
        return (None, 0);
    }
    let mut dts: Vec<f64> = t.windows(2).map(|w| w[1] - w[0]).collect();
    let dt = median(&mut dts).unwrap_or(0.0);
    let lag = if dt > 0.0 {
        ((lag_s / dt).round() as usize).max(1)
    } else {
        1
    };
    if lag >= n {
        return (None, 0);
    }
    let mut ratios: Vec<f64> = Vec::new();
    let mut steps = 0usize;
    for i in lag..n {
        let di = curr[i] - curr[i - lag];
        if di.abs() < min_step_a {
            continue;
        }
        steps += 1;
        let ratio = -(volt[i] - volt[i - lag]) / di;
        if ratio.is_finite() && ratio > 0.0 && ratio < 2.0 {
            ratios.push(ratio);
        }
    }
    if steps < 3 || ratios.len() < 3 {
        let used = if steps < 3 { steps } else { ratios.len() };
        return (None, used);
    }
    let used = ratios.len();
    (median(&mut ratios), used)
}

/// Slope of the mean voltage against the mean current over `bins` equal
/// width current bins, in ohm.
///
/// Every bin counts once, so a long hover does not outweigh the brief high
/// current moments. `soc_slope` (V per mAh, from the regression) takes the
/// state of charge trend out first.
pub fn resistance_binned(
    volt: &[f64],
    curr: &[f64],
    mah: &[f64],
    soc_slope: f64,
    bins: usize,
) -> Option<f64> {
    let n = volt.len();
    if n == 0 || curr.len() != n || mah.len() != n || bins == 0 {
        return None;
    }
    let lo = curr.iter().copied().fold(f64::INFINITY, f64::min);
    let hi = curr.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let span = hi - lo;
    if span.is_nan() || span < MIN_CURRENT_SPAN_A {
        return None;
    }
    let width = (hi - lo) / bins as f64;
    let mut sum_i = vec![0.0f64; bins];
    let mut sum_v = vec![0.0f64; bins];
    let mut count = vec![0usize; bins];
    for ((&v, &i), &q) in volt.iter().zip(curr).zip(mah) {
        let bin = (((i - lo) / width) as usize).min(bins - 1);
        sum_i[bin] += i;
        sum_v[bin] += v + soc_slope * q;
        count[bin] += 1;
    }
    let points: Vec<(f64, f64)> = (0..bins)
        .filter(|&b| count[b] >= 3)
        .map(|b| (sum_i[b] / count[b] as f64, sum_v[b] / count[b] as f64))
        .collect();
    if points.len() < 3 {
        return None;
    }
    let m = points.len() as f64;
    let mean_x = points.iter().map(|p| p.0).sum::<f64>() / m;
    let mean_y = points.iter().map(|p| p.1).sum::<f64>() / m;
    let sxx: f64 = points.iter().map(|p| (p.0 - mean_x) * (p.0 - mean_x)).sum();
    let sxy: f64 = points.iter().map(|p| (p.0 - mean_x) * (p.1 - mean_y)).sum();
    if sxx > 0.0 {
        Some(-sxy / sxx)
    } else {
        None
    }
}

/// Which currents are corrupt.
#[derive(Debug)]
struct CurrentCheck {
    corrupt: Vec<bool>,
    /// The voltage confirms that a few samples are far above the others.
    burst: bool,
}

/// Finds currents that the voltage contradicts.
///
/// A load pulls the voltage down, a corrupt reading does not. So currents
/// far above all lower ones only count if the voltage falls when they start
/// and recovers when they end, by about as much as it does for the other
/// load steps. Negative currents, from charging, have to raise it. A single
/// real burst passes this check, and several corrupt samples do not.
fn check_currents(volt: &[f64], curr: &[f64]) -> CurrentCheck {
    let mut check = CurrentCheck {
        corrupt: curr.iter().map(|c| c.abs() > MAX_CURRENT_A).collect(),
        burst: false,
    };
    // Negative ones first: next to a real burst, a corrupt one would make
    // the load step look larger than the voltage says.
    for sign in [-1.0, 1.0] {
        let mut order: Vec<usize> = (0..curr.len())
            .filter(|&i| curr[i].is_finite() && !check.corrupt[i])
            .collect();
        order.sort_by(|a, b| (sign * curr[*a]).total_cmp(&(sign * curr[*b])));
        // From the most extreme gap to the middle. The factor and the
        // highest current allow about 20 gaps, whatever the log contains.
        for k in (order.len() / 2 + 1..order.len()).rev() {
            let (lower, upper) = (sign * curr[order[k - 1]], sign * curr[order[k]]);
            let gap =
                upper > 0.0 && upper - lower >= OUTLIER_GAP_A && upper > OUTLIER_FACTOR * lower;
            if gap && confirm_outliers(volt, curr, sign, upper, &mut check.corrupt) {
                check.burst |= sign > 0.0;
                break;
            }
        }
    }
    check
}

/// Checks the samples whose current times `sign` is at least `limit`, one
/// uninterrupted run at a time, and marks the runs that the voltage
/// contradicts. True if it confirms at least one.
fn confirm_outliers(
    volt: &[f64],
    curr: &[f64],
    sign: f64,
    limit: f64,
    corrupt: &mut [bool],
) -> bool {
    let known: Vec<usize> = (0..curr.len())
        .filter(|&i| curr[i].is_finite() && !corrupt[i])
        .collect();
    let is_outlier = |i: usize| sign * curr[i] >= limit;
    // Resistance from the load steps between the other samples. Neighbours
    // have the same charge, so its slow fall does not matter.
    let mut others = known.iter().copied().filter(|&i| !is_outlier(i));
    let mut before = others.next();
    let mut steps: Vec<f64> = Vec::new();
    for i in others {
        if let Some(j) = before.replace(i) {
            let step = curr[i] - curr[j];
            if step.abs() >= MIN_CURRENT_SPAN_A {
                steps.push((volt[j] - volt[i]) / step);
            }
        }
    }
    // A run that starts or ends together with another load step shows half
    // of the resistance.
    let usual = 0.4 * median(&mut steps).unwrap_or(0.0);

    let mut confirmed = false;
    let mut start = 0;
    for run in known.chunk_by(|a, b| is_outlier(*a) == is_outlier(*b)) {
        let end = start + run.len();
        if is_outlier(run[0]) {
            let before = start.checked_sub(1).map(|at| (known[at], run[0]));
            let after = known.get(end).map(|&next| (next, run[run.len() - 1]));
            let (mut drop, mut step) = (0.0, 0.0);
            for (other, outlier) in before.into_iter().chain(after) {
                drop += volt[other] - volt[outlier];
                step += curr[outlier] - curr[other];
            }
            // A step of zero means that there is nothing to compare with.
            let floor = usual.max(MIN_OHM_PER_VOLT * volt[run[0]]);
            if step == 0.0 || drop / step >= floor {
                confirmed = true;
            } else {
                for &i in run {
                    corrupt[i] = true;
                }
            }
        }
        start = end;
    }
    confirmed
}

/// Grades a battery series against a profile.
///
/// `cells_override` is the `--cells` option. `source` and `instance` name
/// where the samples came from. If the clock of the series starts again, the
/// flights are graded one by one and the report is that of the worst.
pub fn analyze(
    series: &BatterySeries,
    profile: &BatteryProfile,
    cells_override: Option<u32>,
    source: &'static str,
    instance: u64,
) -> BatteryReport {
    let mut clock = FlightClock::default();
    let segments = series.t.iter().map(|t| clock.segment_at((t * 1e6) as u64));
    let mut log = BatteryLog {
        flights: segments.collect(),
        series: series.clone(),
    };
    log.settle(&clock.resolve());
    analyze_flights(&[(source, &log)], profile, cells_override, instance)
}

/// [`analyze`] on what `health` collected. `BAT` is preferred within a
/// flight, so a joined flight that only logged `CURR` is graded as well.
pub(crate) fn analyze_collected(
    bat: &BatteryLog,
    curr: &BatteryLog,
    profile: &BatteryProfile,
    cells_override: Option<u32>,
) -> BatteryReport {
    let sources = [("BAT", bat), ("CURR", curr)];
    analyze_flights(&sources, profile, cells_override, 0)
}

/// Grades every flight on its own and returns the worst report. `sources`
/// are the messages that carry battery samples, in order of preference.
fn analyze_flights(
    sources: &[(&'static str, &BatteryLog)],
    profile: &BatteryProfile,
    cells_override: Option<u32>,
    instance: u64,
) -> BatteryReport {
    if sources.iter().all(|(_, log)| log.series.is_empty()) {
        return BatteryReport::no_data(profile, "no BAT or CURR records in the log");
    }
    // The samples with a plausible voltage, per flight and source.
    let mut valid: BTreeMap<u32, Vec<Vec<usize>>> = BTreeMap::new();
    for (slot, (_, log)) in sources.iter().enumerate() {
        for (i, (&flight, volt)) in log.flights.iter().zip(&log.series.volt).enumerate() {
            if volt.is_finite() && *volt > 0.5 {
                let of_flight = valid.entry(flight).or_default();
                of_flight.resize(sources.len(), Vec::new());
                of_flight[slot].push(i);
            }
        }
    }

    let flights = valid.len();
    let mut worst: Option<(BatteryReport, f64)> = None;
    let mut worst_start = 0.0;
    let mut graded = 0usize;
    for of_flight in valid.into_values() {
        let mut candidates = sources.iter().zip(&of_flight);
        let Some(((source, log), keep)) = candidates.find(|(_, keep)| keep.len() >= MIN_SAMPLES)
        else {
            continue;
        };
        graded += 1;
        let series = &log.series;
        let report = analyze_flight(source, series, keep, profile, cells_override, instance);
        let severity = report.severity();
        let replaces = worst.as_ref().is_none_or(|(other, other_severity)| {
            report.verdict > other.verdict
                || (report.verdict == other.verdict && severity > *other_severity)
        });
        if replaces {
            worst = Some((report, severity));
            worst_start = series.t[keep[0]];
        }
    }
    let Some((mut report, _)) = worst else {
        return BatteryReport::no_data(profile, "fewer than 10 valid battery samples");
    };
    if flights > 1 {
        let mut note = format!(
            "the clock starts again in this log, which holds {flights} flights: \
             these are the figures of the worst one, whose battery records start at \
             {worst_start:.1} s"
        );
        if graded < flights {
            let _ = write!(
                note,
                " ({} not graded: fewer than {MIN_SAMPLES} valid battery samples)",
                flights - graded
            );
        }
        report.notes.push(note);
    }
    report
}

/// Grades the samples `keep` of one flight.
fn analyze_flight(
    source: &'static str,
    series: &BatterySeries,
    keep: &[usize],
    profile: &BatteryProfile,
    cells_override: Option<u32>,
    instance: u64,
) -> BatteryReport {
    let pick = |v: &[f64]| -> Vec<f64> { keep.iter().map(|&i| v[i]).collect() };
    let t = pick(&series.t);
    let volt = pick(&series.volt);
    let curr_raw = pick(&series.curr);
    let mah_raw = pick(&series.mah);
    let res_raw = pick(&series.res);
    let n = volt.len();

    let finite_curr = curr_raw.iter().filter(|c| c.is_finite()).count();
    let highest = |values: &[f64]| {
        let finite = values.iter().copied().filter(|c| c.is_finite());
        finite.fold(f64::NEG_INFINITY, f64::max)
    };
    // As logged, corrupt or not. Nothing is computed from it.
    let logged_peak = highest(&curr_raw);
    // A corrupt current is a gap; its voltage still counts.
    let CurrentCheck { corrupt, burst } = check_currents(&volt, &curr_raw);
    let curr = {
        let mut known = curr_raw;
        for (value, _) in known.iter_mut().zip(&corrupt).filter(|(_, bad)| **bad) {
            *value = f64::NAN;
        }
        fill_gaps(&known)
    };
    let peak_curr = highest(&curr);
    let has_current = finite_curr > n / 2 && peak_curr > 0.2;

    // Charge used: the logged counter if it is there, else integrated current.
    let finite_mah = mah_raw.iter().filter(|q| q.is_finite()).count();
    let mah: Vec<f64> = if finite_mah > n / 2 {
        let clean = fill_gaps(&mah_raw);
        let first = clean[0];
        clean.iter().map(|q| q - first).collect()
    } else {
        let mut total = 0.0;
        let mut out = Vec::with_capacity(n);
        for i in 0..n {
            total += curr[i] * (t[i] - t[i.saturating_sub(1)]) / 3.6;
            out.push(total);
        }
        out
    };

    let (min_index, min_v) = volt
        .iter()
        .copied()
        .enumerate()
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap_or((0, volt[0]));
    let max_v = volt.iter().copied().fold(f64::NEG_INFINITY, f64::max);

    let profile = match cells_override {
        Some(cells) => profile.with_cells(cells),
        None => *profile,
    };
    let cells = profile.resolve_cells(max_v);
    let cells_source = if cells_override.is_some() {
        "override"
    } else if profile.cells.is_some() {
        "profile"
    } else {
        "detected"
    };
    let cells_f = f64::from(cells);
    let thresholds = profile.thresholds(cells);
    let min_cell_v = min_v / cells_f;

    let mut notes = Vec::new();
    let expected_full = cells_f * profile.cell_full_v;
    if profile.cells.is_some() && max_v > expected_full + 0.3 {
        notes.push(format!(
            "highest voltage {max_v:.2} V is above a full {cells}S pack ({expected_full:.1} V): \
             check --cells or the battery profile"
        ));
    } else if profile.cells.is_some() && max_v < (cells_f - 1.0) * profile.cell_full_v + 0.2 {
        notes.push(format!(
            "highest voltage {max_v:.2} V looks like fewer than {cells} cells: \
             check --cells or the battery profile"
        ));
    }

    let mut verdict = Verdict::Pass;
    let mut reasons = Vec::new();
    let mut grade = |v: Verdict, text: String| {
        if v > Verdict::Pass {
            reasons.push(text);
        }
        verdict = verdict.max(v);
    };
    grade(
        thresholds.min_cell_v.grade_low(min_cell_v),
        format!(
            "lowest loaded cell voltage {min_cell_v:.3} V (warn below {} V, fail below {} V)",
            thresholds.min_cell_v.warn, thresholds.min_cell_v.fail
        ),
    );

    let voltage = VoltageStats {
        start_v: round_to(volt[0], 3),
        end_v: round_to(volt[n - 1], 3),
        min_v: round_to(min_v, 3),
        max_v: round_to(max_v, 3),
        t_min_s: round_to(t[min_index], 3),
    };

    let mut report = BatteryReport {
        verdict: Verdict::Pass,
        reasons: Vec::new(),
        source: Some(source),
        instance: Some(instance),
        profile: profile.name,
        chemistry: profile.chemistry,
        cells: Some(cells),
        cells_source: Some(cells_source),
        samples: n,
        voltage: Some(voltage),
        min_cell_v: Some(round_to(min_cell_v, 3)),
        current: None,
        consumed_mah: None,
        sag: None,
        ir: None,
        thresholds: Some(thresholds),
        notes: Vec::new(),
    };

    if !has_current {
        notes.push(String::from(
            "no current sensor data: resistance and sag are not available",
        ));
    } else {
        let span = {
            let mut sorted = curr.clone();
            let hi = percentile(&mut sorted, 97.5).unwrap_or(0.0);
            let lo = percentile(&mut sorted, 2.5).unwrap_or(0.0);
            // The percentiles miss a burst of one sample.
            if burst && hi - lo < MIN_CURRENT_SPAN_A {
                peak_curr - sorted[0]
            } else {
                hi - lo
            }
        };
        let mean_curr = curr.iter().sum::<f64>() / n as f64;
        report.current = Some(CurrentStats {
            peak_a: round_to(logged_peak, 2),
            mean_a: round_to(mean_curr, 2),
            span_a: round_to(span, 2),
        });
        report.consumed_mah = Some(round_to(mah[n - 1], 1));

        // The value held over a corrupt current does not belong to its voltage.
        let measured =
            |v: &[f64]| -> Vec<f64> { (0..n).filter(|i| !corrupt[*i]).map(|i| v[i]).collect() };
        let (fit_t, fit_volt) = (measured(&t), measured(&volt));
        let (fit_curr, fit_mah) = (measured(&curr), measured(&mah));
        let regression = resistance_regression(&fit_volt, &fit_curr, &fit_mah);
        let (r_step, steps_used) = resistance_steps(&fit_t, &fit_volt, &fit_curr, 0.5, 2.0);
        let soc_slope = regression.map_or(0.0, |r| r.soc_slope);
        let r_bin = resistance_binned(&fit_volt, &fit_curr, &fit_mah, soc_slope, 8);
        let r_reg = regression.map(|r| r.resistance);
        let plausible = |r: &f64| r.is_finite() && *r > 0.0 && *r < 2.0;
        let mut valid: Vec<f64> = [r_reg, r_step, r_bin]
            .into_iter()
            .flatten()
            .filter(plausible)
            .collect();
        let r2 = regression.map_or(0.0, |r| r.r2);
        let to_mohm = |r: Option<f64>| round_opt(r.map(|r| r * 1000.0), 2);

        let (estimated, quality) = if span < MIN_CURRENT_SPAN_A {
            (
                None,
                format!(
                    "current only varied by {span:.1} A: not enough load change to measure resistance"
                ),
            )
        } else if valid.is_empty() {
            (
                None,
                String::from("the voltage does not fall with the current: no plausible resistance"),
            )
        } else {
            let lowest = valid.iter().copied().fold(f64::INFINITY, f64::min);
            let highest = valid.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            // The median of three shrugs off one bad estimator. The median
            // of two is their mean: one corrupt current sample flattens the
            // regression, and the mean would halve the resistance of a
            // failing pack. Take the worse of two instead.
            let mid = if valid.len() == 2 {
                highest
            } else {
                median(&mut valid).unwrap_or(0.0)
            };
            let spread = (highest - lowest) / mid.max(1e-9);
            let quality = if spread < 0.25 && r2 > 0.8 {
                "good"
            } else if spread < 0.6 {
                "fair"
            } else {
                "poor"
            };
            (Some(mid * 1000.0), quality.to_owned())
        };

        let logged = {
            let usable: Vec<f64> = res_raw
                .iter()
                .copied()
                .filter(|r| r.is_finite() && *r > 0.0)
                .collect();
            let mut second_half = usable[usable.len() / 2..].to_vec();
            median(&mut second_half).map(|r| r * 1000.0)
        };

        if let Some(ir) = estimated {
            grade(
                thresholds.pack_ir_mohm.grade_high(ir),
                format!(
                    "pack resistance {ir:.1} mOhm (warn at {} mOhm, fail at {} mOhm for {cells} cells)",
                    thresholds.pack_ir_mohm.warn, thresholds.pack_ir_mohm.fail
                ),
            );
        }
        report.ir = Some(IrStats {
            estimated_mohm: round_opt(estimated, 2),
            per_cell_mohm: round_opt(estimated.map(|ir| ir / cells_f), 2),
            quality,
            methods_mohm: IrMethods {
                regression: to_mohm(r_reg),
                load_steps: to_mohm(r_step),
                binned: to_mohm(r_bin),
            },
            regression_r2: round_to(r2, 4),
            load_steps_used: steps_used,
            logged_res_mohm: round_opt(logged, 2),
        });

        // Sag: resting voltage against the lowest voltage under load.
        let idle_limit = (0.05 * peak_curr).max(1.0);
        let early = (0..n).filter(|&i| (t[i] - t[0]).abs() <= 5.0 && !corrupt[i]);
        let mut early_idle: Vec<f64> = early
            .clone()
            .filter(|&i| curr[i] <= idle_limit)
            .map(|i| volt[i])
            .collect();
        // The fit reaches zero current only as well as it measures the
        // resistance. Over a small spread of current, or with a slope the
        // other estimators contradict, it lands volts away from the pack.
        // Then the graded resistance is added back to the first samples.
        let fit = regression.filter(|fit| {
            plausible(&fit.resistance)
                && estimated.is_some_and(|mohm| fit.resistance * 1000.0 >= 0.5 * mohm)
        });
        let (rest_v, rest_source) = if early_idle.len() >= 3 {
            (
                median(&mut early_idle).unwrap_or(volt[0]),
                "idle_before_takeoff",
            )
        } else if let Some(fit) = fit {
            (fit.v0, "extrapolated_to_zero_current")
        } else if let Some(mohm) = estimated {
            let mut unloaded: Vec<f64> = early.map(|i| volt[i] + mohm / 1000.0 * curr[i]).collect();
            (
                median(&mut unloaded).unwrap_or(max_v),
                "extrapolated_to_zero_current",
            )
        } else {
            (max_v, "highest_voltage")
        };
        let heavy_limit = {
            let mut sorted = curr.clone();
            percentile(&mut sorted, 95.0).unwrap_or(peak_curr)
        };
        let heavy: Vec<f64> = (0..n)
            .filter(|&i| curr[i] >= heavy_limit && !corrupt[i])
            .map(|i| volt[i])
            .collect();
        let loaded_v = if heavy.is_empty() {
            min_v
        } else {
            heavy.iter().sum::<f64>() / heavy.len() as f64
        };
        let sag = rest_v - min_v;
        grade(
            thresholds.sag_v.grade_high(sag),
            format!(
                "voltage sag {sag:.2} V (warn at {} V, fail at {} V for {cells} cells)",
                thresholds.sag_v.warn, thresholds.sag_v.fail
            ),
        );
        report.sag = Some(SagStats {
            rest_v: round_to(rest_v, 3),
            rest_source,
            loaded_v: round_to(loaded_v, 3),
            max_sag_v: round_to(sag, 3),
            max_sag_v_per_cell: round_to(sag / cells_f, 3),
            sag_at_peak_v: round_to(rest_v - loaded_v, 3),
            sag_pct: (rest_v > 0.0).then(|| round_to(100.0 * sag / rest_v, 2)),
        });
    }

    report.verdict = verdict;
    report.reasons = reasons;
    report.notes = notes;
    report
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Deterministic noise in [-1, 1).
    struct Noise(u64);

    impl Noise {
        fn next(&mut self) -> f64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            (self.0 >> 11) as f64 / (1u64 << 52) as f64 - 1.0
        }
    }

    /// A 10 Hz flight: idle, then a hover with throttle punches. The pack
    /// has `cells` cells at `cell_v` resting voltage, resistance `r_ohm`
    /// and loses `k` V per mAh.
    fn flight(cells: u32, cell_v: f64, r_ohm: f64, k: f64, noise_v: f64) -> BatterySeries {
        let mut noise = Noise(0x2545_f491_4f6c_dd1d);
        let mut series = BatterySeries::default();
        let v0 = f64::from(cells) * cell_v;
        let mut mah = 0.0;
        for i in 0..3000 {
            let t = 100.0 + i as f64 * 0.1;
            let phase = i % 200;
            let curr = if i < 30 {
                0.4
            } else if phase < 40 {
                38.0
            } else if phase < 60 {
                9.0
            } else {
                18.0 + 2.0 * ((i as f64) * 0.05).sin()
            };
            mah += curr * 0.1 / 3.6;
            let volt = v0 - r_ohm * curr - k * mah + noise_v * noise.next();
            series.push(t, volt, curr, mah, r_ohm * 0.9);
        }
        series
    }

    #[test]
    fn gaps_in_current_and_charge_are_bridged() {
        assert_eq!(
            fill_gaps(&[f64::NAN, 2.0, f64::INFINITY, 3.0, f64::NAN]),
            [2.0, 2.0, 2.0, 3.0, 3.0]
        );
        assert_eq!(fill_gaps(&[f64::NAN, f64::NAN]), [0.0, 0.0]);
        assert!(fill_gaps(&[]).is_empty());

        let clean = flight(4, 4.1, 0.040, 0.0002, 0.0);
        let base = analyze(&clean, &lipo(), None, "BAT", 0);
        let mut gappy = clean.clone();
        let n = gappy.len();
        for i in (500..n).step_by(97) {
            gappy.curr[i] = f64::NAN;
            gappy.mah[i] = f64::NAN;
        }
        // The last sample used to decide the charge used: NaN read as a
        // counter of zero, so the flight seemed to have used nothing.
        gappy.curr[n - 1] = f64::INFINITY;
        gappy.mah[n - 1] = f64::NAN;
        let report = analyze(&gappy, &lipo(), None, "BAT", 0);
        let used = report.consumed_mah.unwrap();
        let expected = base.consumed_mah.unwrap();
        assert!(expected > 1000.0, "{expected}");
        assert!((used - expected).abs() < 0.01 * expected, "{used}");
        let ir = report.ir.unwrap().estimated_mohm.unwrap();
        let expected = base.ir.unwrap().estimated_mohm.unwrap();
        assert!((ir - expected).abs() < 0.05 * expected, "{ir} {expected}");
        assert_eq!(report.verdict, base.verdict);
    }

    #[test]
    fn regression_rejects_fits_that_are_not_finite() {
        // Squares of 1e200 overflow: R2 used to come out as NaN, which
        // serialises as null in a field documented as a number.
        let volt = [1e200, -1e200, 1e200, 0.0];
        let curr = [1.0, 2.0, 3.0, 4.0];
        let mah = [0.0; 4];
        assert_eq!(resistance_regression(&volt, &curr, &mah), None);
        let volt = [16.0, f64::NAN, 15.0, 14.5];
        assert_eq!(resistance_regression(&volt, &curr, &mah), None);
        let curr = [1.0, f64::NAN, 3.0, 4.0];
        assert_eq!(
            resistance_regression(&[16.0, 15.5, 15.0, 14.5], &curr, &mah),
            None
        );
    }

    fn lipo() -> BatteryProfile {
        BatteryProfile::by_name("lipo").unwrap()
    }

    fn liion() -> BatteryProfile {
        BatteryProfile::by_name("liion").unwrap()
    }

    #[test]
    fn profiles_carry_the_documented_limits() {
        let p = lipo();
        assert_eq!(p.chemistry, Chemistry::Lipo);
        assert_eq!((p.cell_full_v, p.cell_nominal_v), (4.20, 3.70));
        assert_eq!((p.cell_warn_v, p.cell_fail_v), (3.50, 3.30));
        assert_eq!(
            (p.ir_warn_mohm_per_cell, p.ir_fail_mohm_per_cell),
            (8.0, 15.0)
        );
        assert_eq!(p.harness_mohm, 4.0);
        assert_eq!((p.sag_warn_v_per_cell, p.sag_fail_v_per_cell), (0.30, 0.50));
        assert_eq!(p.cells, None);

        let p = liion();
        assert_eq!(p.chemistry, Chemistry::Liion);
        assert_eq!((p.cell_full_v, p.cell_nominal_v), (4.20, 3.60));
        assert_eq!((p.cell_warn_v, p.cell_fail_v), (3.00, 2.75));
        assert_eq!(
            (p.ir_warn_mohm_per_cell, p.ir_fail_mohm_per_cell),
            (30.0, 45.0)
        );
        assert_eq!(p.harness_mohm, 4.0);
        assert_eq!((p.sag_warn_v_per_cell, p.sag_fail_v_per_cell), (0.55, 0.80));

        let p = BatteryProfile::by_name("lipo-4s").unwrap();
        assert_eq!(
            (p.name, p.cells, p.chemistry),
            ("lipo-4s", Some(4), Chemistry::Lipo)
        );
        let p = BatteryProfile::by_name("liion-4s-21700").unwrap();
        assert_eq!(
            (p.name, p.cells, p.chemistry),
            ("liion-4s-21700", Some(4), Chemistry::Liion)
        );
        assert!(BatteryProfile::by_name("nimh").is_none());
        for name in PROFILE_NAMES {
            assert_eq!(BatteryProfile::by_name(name).unwrap().name, name);
        }
    }

    #[test]
    fn pack_thresholds_scale_with_cells() {
        let t = lipo().thresholds(4);
        assert_eq!(t.pack_ir_mohm, Limit::new(36.0, 64.0));
        assert_eq!(t.sag_v, Limit::new(1.2, 2.0));
        assert_eq!(t.min_cell_v, Limit::new(3.5, 3.3));
        let t = lipo().thresholds(6);
        assert_eq!(t.pack_ir_mohm, Limit::new(52.0, 94.0));
        assert_eq!(t.sag_v, Limit::new(1.8, 3.0));
        let t = liion().thresholds(4);
        assert_eq!(t.pack_ir_mohm, Limit::new(124.0, 184.0));
        assert_eq!(t.sag_v, Limit::new(2.2, 3.2));
        assert_eq!(t.min_cell_v, Limit::new(3.0, 2.75));
        let t = liion().thresholds(3);
        assert_eq!(t.pack_ir_mohm, Limit::new(94.0, 139.0));
        assert_eq!(t.sag_v, Limit::new(1.65, 2.4));
    }

    #[test]
    fn cell_count_detection() {
        let p = lipo();
        for (volts, cells) in [
            (4.2, 1),
            (8.4, 2),
            (12.6, 3),
            (12.3, 3),
            (16.8, 4),
            (16.0, 4),
            (17.0, 4),
            (17.1, 5),
            (25.2, 6),
            (50.4, 12),
        ] {
            assert_eq!(p.resolve_cells(volts), cells, "{volts} V");
        }
        assert_eq!(p.resolve_cells(f64::NAN), 4);
        assert_eq!(p.resolve_cells(0.0), 4);
        assert_eq!(p.with_cells(6).resolve_cells(12.6), 6);
        assert_eq!(
            BatteryProfile::by_name("lipo-4s")
                .unwrap()
                .resolve_cells(25.0),
            4
        );
    }

    #[test]
    fn regression_recovers_resistance_and_soc_slope() {
        let series = flight(4, 4.15, 0.024, 0.0004, 0.0);
        let fit = resistance_regression(&series.volt, &series.curr, &series.mah).unwrap();
        assert!((fit.resistance - 0.024).abs() < 1e-9, "{fit:?}");
        assert!((fit.soc_slope - 0.0004).abs() < 1e-9);
        assert!((fit.v0 - 16.6).abs() < 1e-6);
        assert!(fit.r2 > 0.999_999);

        // Without the charge term the same resistance comes out of a flat pack.
        let flat = flight(4, 4.15, 0.024, 0.0, 0.0);
        let zeros = vec![0.0; flat.len()];
        let fit = resistance_regression(&flat.volt, &flat.curr, &zeros).unwrap();
        assert!((fit.resistance - 0.024).abs() < 1e-9);
        assert_eq!(fit.soc_slope, 0.0);

        assert!(resistance_regression(&[1.0, 2.0], &[1.0, 2.0], &[0.0, 0.0]).is_none());
        // Constant current: no slope to fit.
        assert!(resistance_regression(&[3.0; 5], &[2.0; 5], &[0.0; 5]).is_none());
    }

    #[test]
    fn step_and_bin_estimators_recover_resistance() {
        let series = flight(4, 4.15, 0.030, 0.0004, 0.0);
        let (r, used) = resistance_steps(&series.t, &series.volt, &series.curr, 0.5, 2.0);
        assert!(used > 50, "{used} steps");
        // The charge used during a half second step biases the estimate a little.
        assert!((r.unwrap() - 0.030).abs() < 0.001, "{r:?}");

        let r = resistance_binned(&series.volt, &series.curr, &series.mah, 0.0004, 8).unwrap();
        assert!((r - 0.030).abs() < 1e-6, "{r}");

        // Too little load change.
        let calm = BatterySeries {
            t: (0..100).map(|i| i as f64 * 0.1).collect(),
            volt: vec![16.0; 100],
            curr: (0..100).map(|i| 10.0 + (i % 3) as f64 * 0.1).collect(),
            mah: vec![0.0; 100],
            res: vec![f64::NAN; 100],
        };
        assert_eq!(
            resistance_steps(&calm.t, &calm.volt, &calm.curr, 0.5, 2.0),
            (None, 0)
        );
        assert!(resistance_binned(&calm.volt, &calm.curr, &calm.mah, 0.0, 8).is_none());
        assert_eq!(
            resistance_steps(&[0.0, 0.1], &[1.0, 1.0], &[1.0, 5.0], 0.5, 2.0),
            (None, 0)
        );
    }

    #[test]
    fn healthy_lipo_passes() {
        // 4S, 5 mOhm per cell plus 4 mOhm harness = 24 mOhm.
        let series = flight(4, 4.15, 0.024, 0.0001, 0.004);
        let report = analyze(&series, &lipo(), None, "BAT", 0);
        assert_eq!(report.verdict, Verdict::Pass, "{:?}", report.reasons);
        assert!(report.reasons.is_empty());
        assert_eq!(report.cells, Some(4));
        assert_eq!(report.cells_source, Some("detected"));
        assert_eq!(report.samples, 3000);
        assert_eq!(report.source, Some("BAT"));
        let ir = report.ir.as_ref().unwrap();
        let estimate = ir.estimated_mohm.unwrap();
        assert!((estimate - 24.0).abs() < 1.0, "{estimate} mOhm");
        assert!((ir.per_cell_mohm.unwrap() - 6.0).abs() < 0.25);
        assert_eq!(ir.quality, "good");
        assert_eq!(ir.logged_res_mohm, Some(21.6));
        assert!(ir.load_steps_used > 50);
        let current = report.current.as_ref().unwrap();
        assert_eq!(current.peak_a, 38.0);
        assert!(current.span_a > 25.0);
        let sag = report.sag.as_ref().unwrap();
        assert_eq!(sag.rest_source, "idle_before_takeoff");
        assert!((sag.rest_v - 16.59).abs() < 0.02, "{}", sag.rest_v);
        assert!(
            sag.max_sag_v > 0.9 && sag.max_sag_v < 1.2,
            "{}",
            sag.max_sag_v
        );
        let consumed = report.consumed_mah.unwrap();
        assert!(consumed > 1500.0 && consumed < 1800.0, "{consumed}");
        let t = report.thresholds.unwrap();
        assert_eq!(t.pack_ir_mohm, Limit::new(36.0, 64.0));
    }

    #[test]
    fn one_current_spike_does_not_hide_a_bad_pack() {
        // 4S at 68 mOhm: past the 64 mOhm failure limit.
        let mut series = flight(4, 4.15, 0.068, 0.0001, 0.004);
        let ir = |s: &BatterySeries| {
            let report = analyze(s, &lipo(), Some(4), "BAT", 0);
            report.ir.unwrap().estimated_mohm.unwrap()
        };
        assert!((ir(&series) - 68.0).abs() < 1.0);
        series.curr[1500] = 5000.0;
        let estimate = ir(&series);
        assert!((estimate - 68.0).abs() < 2.0, "{estimate} mOhm");
    }

    /// A log that starts in flight with too little load change for a
    /// resistance. The current follows the voltage of the pack, so the fit
    /// put the resting voltage at 0 V, and 1.8 V of sag read as -14.6 V.
    #[test]
    fn a_fit_without_load_changes_is_no_resting_voltage() {
        let mut series = BatterySeries::default();
        for i in 0..600 {
            let volt = 16.4 - 1.8 * f64::from(i) / 600.0;
            let curr = 14.0 * volt / 16.4;
            series.push(100.0 + f64::from(i) * 0.1, volt, curr, f64::NAN, f64::NAN);
        }
        let report = analyze(&series, &lipo(), Some(4), "BAT", 0);
        assert_eq!(report.ir.as_ref().unwrap().estimated_mohm, None);
        let sag = report.sag.as_ref().unwrap();
        assert_eq!((sag.rest_v, sag.rest_source), (16.4, "highest_voltage"));
        assert!((sag.max_sag_v - 1.797).abs() < 1e-9, "{sag:?}");
        assert_eq!(report.verdict, Verdict::Warn);
    }

    /// One corrupt current sample raised the idle limit past the hover
    /// current, or without idle samples flattened the fit. Either way the
    /// resting voltage came out loaded, and the sag passed.
    #[test]
    fn one_current_spike_does_not_hide_the_sag() {
        for idle in [15, 0] {
            let mut series = BatterySeries::default();
            for i in 0..600 {
                let curr = if i < idle {
                    0.4
                } else if i % 200 >= 160 {
                    38.0
                } else {
                    18.0
                };
                let volt = 16.6 - 0.035 * curr;
                series.push(f64::from(i) * 0.1, volt, curr, f64::NAN, f64::NAN);
            }
            let sag = |s: &BatterySeries| {
                let report = analyze(s, &lipo(), Some(4), "BAT", 0);
                (report.sag.unwrap().max_sag_v, report.reasons)
            };
            let (clean, _) = sag(&series);
            assert!((clean - 1.33).abs() < 0.02, "{clean}");
            series.curr[300] = 5000.0;
            let (spiked, reasons) = sag(&series);
            assert!((spiked - clean).abs() < 0.002, "{spiked} {clean}");
            assert!(reasons.iter().any(|r| r.contains("sag")), "{reasons:?}");
        }
    }

    /// With 20 samples or fewer the 97.5th percentile lies between the two
    /// highest currents, so one corrupt sample still raised the idle limit.
    #[test]
    fn one_current_spike_does_not_hide_the_sag_of_a_short_log() {
        for n in [10, 20, 40] {
            for spike in [100.0, 5000.0] {
                for at in 0..n {
                    let mut series = BatterySeries::default();
                    for i in 0..n {
                        let curr = if i % 10 < 7 { 18.0 } else { 38.0 };
                        let volt = 16.6 - 0.035 * curr;
                        let logged = if i == at { spike } else { curr };
                        series.push(i as f64 * 0.1, volt, logged, f64::NAN, f64::NAN);
                    }
                    let report = analyze(&series, &lipo(), Some(4), "BAT", 0);
                    let sag = report.sag.unwrap();
                    assert!(
                        report.verdict >= Verdict::Warn && sag.max_sag_v > 1.2,
                        "{n} samples, {spike} A at {at}: {sag:?}"
                    );
                }
            }
        }
    }

    /// A 10 Hz series of `n` samples from a pack of 4.15 V cells, with the
    /// current of every sample and some of them logged wrong.
    fn burst(
        n: usize,
        ohm: f64,
        amps: impl Fn(usize) -> f64,
        wrong: &[(usize, f64)],
    ) -> BatteryReport {
        let mut series = BatterySeries::default();
        for i in 0..n {
            let logged = wrong.iter().find(|w| w.0 == i).map_or(amps(i), |w| w.1);
            let volt = 16.6 - ohm * amps(i);
            series.push(i as f64 * 0.1, volt, logged, f64::NAN, f64::NAN);
        }
        analyze(&series, &lipo(), Some(4), "BAT", 0)
    }

    /// The limit for idle came from the corrupt sample: 3.8 A instead of
    /// 1.9 A, and the 3 A at the start of the log were a resting pack.
    #[test]
    fn a_corrupt_current_does_not_raise_the_idle_limit() {
        for n in [10, 20, 40] {
            let amps = |i: usize| if i % 10 < 7 { 3.0 } else { 38.0 };
            let clean = burst(n, 0.033, amps, &[]);
            let corrupt = burst(n, 0.033, amps, &[(4, 5000.0)]);
            for report in [clean, corrupt] {
                assert_eq!(report.verdict, Verdict::Warn, "{n}: {report:?}");
                assert_eq!(report.sag.unwrap().max_sag_v, 1.254);
            }
        }
    }

    /// One sample of real load was dropped as corrupt, and with it all
    /// there was to measure the resistance and the sag from.
    #[test]
    fn a_burst_of_one_sample_is_measured() {
        for n in [10, 20, 40, 600] {
            for at in [0, 4, n - 1] {
                let amps = |i: usize| if i == at { 38.0 } else { 18.0 };
                let report = burst(n, 0.035, amps, &[]);
                assert_eq!(report.verdict, Verdict::Warn, "{n} {at}: {report:?}");
                assert_eq!(report.ir.unwrap().estimated_mohm, Some(35.0));
                assert_eq!(report.sag.unwrap().max_sag_v, 1.33);
                assert!(report.current.unwrap().span_a >= MIN_CURRENT_SPAN_A);
            }
        }
    }

    /// Two corrupt samples hid each other, and a negative one took charge
    /// away.
    #[test]
    fn several_or_negative_corrupt_currents_change_nothing() {
        let wrong: [&[f64]; 6] = [
            &[5000.0, 5000.0],
            &[-5000.0],
            &[5000.0, -5000.0],
            &[5000.0, 70_000.0],
            &[-5000.0, -20.0],
            &[100.0, 100.0],
        ];
        for n in [10, 20, 40] {
            let amps = |i: usize| if i % 10 < 7 { 18.0 } else { 38.0 };
            let clean = burst(n, 0.035, amps, &[]);
            let clean_mah = clean.consumed_mah.unwrap();
            for values in wrong {
                for at in 0..=n - values.len() {
                    let at: Vec<(usize, f64)> = (at..).zip(values.iter().copied()).collect();
                    let report = burst(n, 0.035, amps, &at);
                    let what = format!("{n} {at:?}: {report:?}");
                    assert_eq!(report.verdict, clean.verdict, "{what}");
                    assert_eq!(report.ir.unwrap().estimated_mohm, Some(35.0), "{what}");
                    assert_eq!(report.sag.unwrap().max_sag_v, 1.33, "{what}");
                    // At most the difference of 20 A for each of them.
                    let off = (report.consumed_mah.unwrap() - clean_mah).abs();
                    assert!(off <= 1.2, "{what}");
                }
            }
        }
    }

    /// Charging makes the current negative and raises the voltage.
    #[test]
    fn a_charging_current_is_not_corrupt() {
        let amps = |i: usize| if i % 10 < 7 { 5.0 } else { -20.0 };
        let report = burst(40, 0.035, amps, &[]);
        assert_eq!(report.ir.unwrap().estimated_mohm, Some(35.0));
        assert_eq!(report.current.unwrap().mean_a, -2.5);
    }

    /// The time to a timestamp in the far future counted as flight time at
    /// 10 A: 1,388,891.5 mAh instead of 5.4 mAh.
    #[test]
    fn a_damaged_timestamp_adds_no_charge() {
        for stamp in [None, Some(1_000_000.0), Some(0.0), Some(1e13)] {
            let mut series = BatterySeries::default();
            for i in 0..20 {
                let (t, curr) = match i {
                    10 => (stamp.unwrap_or(2.0), 15.0),
                    _ => (1.0 + f64::from(i) * 0.1, 10.0),
                };
                series.push(t, 16.4, curr, f64::NAN, f64::NAN);
            }
            let report = analyze(&series, &lipo(), Some(4), "BAT", 0);
            assert_eq!(report.consumed_mah, Some(5.4), "{stamp:?}");
        }
    }

    /// A pack that collapses at the end of a log, at a steady 10 A. `time` is
    /// the time of a sample, and `damaged` replaces the times from `at` on.
    fn collapse(time: impl Fn(usize) -> f64, at: usize, damaged: &[f64]) -> BatteryReport {
        let mut series = BatterySeries::default();
        for i in 0..20usize {
            let t = i.checked_sub(at).and_then(|k| damaged.get(k));
            let volt = 16.4 - (i as f64 - 15.0).max(0.0);
            let t = t.copied().unwrap_or_else(|| time(i));
            series.push(t, volt, 10.0, f64::NAN, f64::NAN);
        }
        analyze(&series, &lipo(), Some(4), "BAT", 0)
    }

    /// Three damaged timestamps that advance, or four equal ones, split the
    /// flight. The end of it was too short to grade, and passed.
    #[test]
    fn a_run_of_damaged_timestamps_does_not_split_a_flight() {
        let fast = |i: usize| 1.0 + 0.1 * i as f64;
        let slow = |i: usize| 1.0 + i as f64;
        let advancing = collapse(fast, 10, &[1e6, 1e6 + 0.1, 1e6 + 0.2]);
        let equal = collapse(slow, 10, &[1e6; 4]);
        for (report, clean, mah) in [
            (advancing, collapse(fast, 0, &[]), 5.3),
            (equal, collapse(slow, 0, &[]), 52.8),
        ] {
            assert_eq!(clean.verdict, Verdict::Fail);
            assert_eq!(clean.consumed_mah, Some(mah));
            assert_eq!(report.verdict, Verdict::Fail, "{report:?}");
            assert_eq!(report.consumed_mah, Some(mah));
            assert_eq!(report.samples, 20);
        }
    }

    /// A timestamp of 0 right before a gap of 1.3 s in the log was taken for
    /// a clock that starts again.
    #[test]
    fn a_damaged_timestamp_beside_a_gap_does_not_split_a_flight() {
        let time = |i: usize| 10.0 + 0.1 * i as f64 + if i < 12 { 0.0 } else { 1.1 };
        for damaged in [&[][..], &[0.0]] {
            let report = collapse(time, 11, damaged);
            assert_eq!(report.verdict, Verdict::Fail, "{report:?}");
            assert_eq!(report.consumed_mah, Some(8.3));
            assert_eq!(report.samples, 20);
        }
    }

    /// The clock of the second flight starts again, so all of it, landed on
    /// a used pack included, was within 5 s of the first sample.
    #[test]
    fn a_joined_flight_does_not_lower_the_resting_voltage() {
        let mut series = BatterySeries::default();
        let mut add = |start: f64| {
            for i in 0..600 {
                let (rest, curr) = match i {
                    0..30 => (16.6, 0.4),
                    30..300 => (16.6 - 0.0025 * f64::from(i - 30), 38.0),
                    _ => (15.4, 0.4),
                };
                let t = start + f64::from(i) * 0.1;
                series.push(t, rest - 0.03 * curr, curr, f64::NAN, f64::NAN);
            }
        };
        add(100.0);
        add(5.0);
        let report = analyze(&series, &lipo(), Some(4), "BAT", 0);
        let sag = report.sag.as_ref().unwrap();
        assert_eq!(sag.rest_source, "idle_before_takeoff");
        assert!((sag.rest_v - 16.588).abs() < 1e-9, "{sag:?}");
        assert!(report.reasons.iter().any(|r| r.contains("sag")));
    }

    #[test]
    fn a_voltage_that_ignores_the_load_is_named_as_the_reason() {
        let mut series = BatterySeries::default();
        for i in 0..600 {
            let curr = if i % 40 < 20 { 33.0 } else { 18.0 };
            series.push(f64::from(i) * 0.1, 16.5, curr, f64::NAN, f64::NAN);
        }
        let ir = analyze(&series, &lipo(), Some(4), "BAT", 0).ir.unwrap();
        assert_eq!(ir.estimated_mohm, None);
        assert!(ir.quality.contains("no plausible resistance"), "{ir:?}");
    }

    #[test]
    fn resistance_limits_differ_by_chemistry() {
        // 4S at 100 mOhm: far past the LiPo failure limit (64 mOhm), inside
        // the Li-ion warning limit (124 mOhm).
        let series = flight(4, 4.15, 0.100, 0.0002, 0.002);
        let report = analyze(&series, &lipo(), None, "BAT", 0);
        assert_eq!(report.verdict, Verdict::Fail);
        assert!(report.reasons.iter().any(|r| r.contains("pack resistance")));
        assert!(
            report.reasons.iter().any(|r| r.contains("sag")),
            "{:?}",
            report.reasons
        );

        let report = analyze(&series, &liion(), None, "BAT", 0);
        let ir = report.ir.as_ref().unwrap().estimated_mohm.unwrap();
        assert!((ir - 100.0).abs() < 3.0, "{ir}");
        assert!(report
            .reasons
            .iter()
            .all(|r| !r.contains("pack resistance")));
        // 3.8 V of sag is over the Li-ion limit of 3.2 V for four cells.
        assert_eq!(report.verdict, Verdict::Fail);

        // 4S at 140 mOhm with a light load: a Li-ion warning on resistance.
        let mut light = flight(4, 4.15, 0.140, 0.0002, 0.002);
        for i in 0..light.len() {
            let scaled = light.curr[i] * 0.3;
            light.volt[i] += 0.140 * (light.curr[i] - scaled);
            light.curr[i] = scaled;
        }
        let report = analyze(&light, &liion(), None, "BAT", 0);
        assert_eq!(report.verdict, Verdict::Warn, "{:?}", report.reasons);
        assert_eq!(report.reasons.len(), 1);
        assert!(report.reasons[0].contains("pack resistance"));
    }

    #[test]
    fn cell_voltage_limits_differ_by_chemistry() {
        // 3.45 V per cell resting, light sag: LiPo warns, Li-ion passes.
        let series = flight(4, 3.45, 0.004, 0.0, 0.0);
        let report = analyze(&series, &lipo(), Some(4), "BAT", 0);
        assert_eq!(report.verdict, Verdict::Warn);
        assert_eq!(report.cells_source, Some("override"));
        assert!(report.reasons[0].contains("cell voltage"));
        let report = analyze(&series, &liion(), Some(4), "BAT", 0);
        assert_eq!(report.verdict, Verdict::Pass);

        // 3.2 V per cell: LiPo fails, Li-ion still passes.
        let series = flight(4, 3.2, 0.004, 0.0, 0.0);
        assert_eq!(
            analyze(&series, &lipo(), Some(4), "BAT", 0).verdict,
            Verdict::Fail
        );
        assert_eq!(
            analyze(&series, &liion(), Some(4), "BAT", 0).verdict,
            Verdict::Pass
        );

        // 2.9 V per cell warns on Li-ion, 2.7 V fails.
        let series = flight(4, 2.9, 0.004, 0.0, 0.0);
        assert_eq!(
            analyze(&series, &liion(), Some(4), "BAT", 0).verdict,
            Verdict::Warn
        );
        let series = flight(4, 2.7, 0.004, 0.0, 0.0);
        assert_eq!(
            analyze(&series, &liion(), Some(4), "BAT", 0).verdict,
            Verdict::Fail
        );
    }

    #[test]
    fn sag_limits_differ_by_chemistry() {
        // 4S, 40 mOhm, 38 A peak: about 1.5 V of sag (0.38 V per cell).
        // LiPo warns at 1.2 V; resistance (36 mOhm) warns too. Li-ion
        // allows 2.2 V and 124 mOhm.
        let series = flight(4, 4.15, 0.040, 0.0, 0.0);
        let report = analyze(&series, &lipo(), None, "BAT", 0);
        assert_eq!(report.verdict, Verdict::Warn);
        assert!(report.reasons.iter().any(|r| r.contains("sag")));
        let sag = report.sag.as_ref().unwrap();
        assert!((sag.max_sag_v - 1.504).abs() < 0.01, "{}", sag.max_sag_v);
        assert!((sag.max_sag_v_per_cell - 0.376).abs() < 0.003);
        assert!((sag.sag_at_peak_v - 1.504).abs() < 0.01);
        let report = analyze(&series, &liion(), None, "BAT", 0);
        assert_eq!(report.verdict, Verdict::Pass, "{:?}", report.reasons);
    }

    #[test]
    fn profile_cell_count_and_notes() {
        let series = flight(3, 4.2, 0.02, 0.0, 0.0);
        let profile = BatteryProfile::by_name("lipo-4s").unwrap();
        let report = analyze(&series, &profile, None, "BAT", 0);
        assert_eq!(report.cells, Some(4));
        assert_eq!(report.cells_source, Some("profile"));
        assert!(
            report.notes[0].contains("fewer than 4 cells"),
            "{:?}",
            report.notes
        );
        // 12.6 V over four cells is 3.15 V per cell: a failure for LiPo.
        assert_eq!(report.verdict, Verdict::Fail);

        let series = flight(6, 4.2, 0.03, 0.0, 0.0);
        let report = analyze(&series, &profile, None, "BAT", 0);
        assert!(report.notes[0].contains("above a full 4S pack"));
    }

    #[test]
    fn missing_or_thin_data() {
        let empty = BatterySeries::default();
        let report = analyze(&empty, &lipo(), None, "BAT", 0);
        assert_eq!(report.verdict, Verdict::NoData);
        assert!(report.voltage.is_none());

        let mut few = BatterySeries::default();
        for i in 0..5 {
            few.push(i as f64, 12.0, 1.0, 0.0, f64::NAN);
        }
        assert_eq!(
            analyze(&few, &lipo(), None, "BAT", 0).verdict,
            Verdict::NoData
        );

        // Voltage only: graded on cell voltage, no resistance or sag.
        let mut volts_only = BatterySeries::default();
        for i in 0..100 {
            volts_only.push(i as f64 * 0.1, 15.9, f64::NAN, f64::NAN, f64::NAN);
        }
        let report = analyze(&volts_only, &lipo(), None, "CURR", 0);
        assert_eq!(report.verdict, Verdict::Pass);
        assert!(report.current.is_none() && report.ir.is_none() && report.sag.is_none());
        assert!(report.notes[0].contains("no current sensor"));
        assert_eq!(report.source, Some("CURR"));

        // Steady current: voltage and sag are graded, resistance is not.
        let mut steady = BatterySeries::default();
        for i in 0..200 {
            steady.push(
                i as f64 * 0.1,
                16.0 - i as f64 * 0.001,
                12.0,
                f64::NAN,
                f64::NAN,
            );
        }
        let report = analyze(&steady, &lipo(), None, "BAT", 0);
        let ir = report.ir.as_ref().unwrap();
        assert_eq!(ir.estimated_mohm, None);
        assert!(ir.quality.contains("not enough load change"));
        // Integrated: 12 A for 19.9 s.
        assert_eq!(report.consumed_mah, Some(66.3));
    }
}
