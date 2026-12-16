//! Additional post-flight triage indicators. All timestamps are boot microseconds.
use super::integer_scale;
use crate::common::MAX_LISTED_EVENTS;
use crate::names::{error_code_name, error_subsystem_name, event_name, Vehicle};
use crate::Verdict;
use binlog_core::Record;
use serde::Serialize;
use std::fmt::Write as _;

#[derive(Debug, Clone, Copy, Serialize)]
struct Thresholds {
    pair_window_us: u64,
    min_pairs: usize,
    min_current_std_a: f64,
    min_abs_correlation: f64,
    min_field_std_fraction: f64,
    dip_window_us: u64,
    drop_warn: f64,
    drop_fail: f64,
    ceiling_us: u64,
}

const LIMITS: Thresholds = Thresholds {
    pair_window_us: 250_000,
    min_pairs: 8,
    min_current_std_a: 1.0,
    min_abs_correlation: 0.8,
    min_field_std_fraction: 0.05,
    dip_window_us: 1_000_000,
    drop_warn: 0.10,
    drop_fail: 0.20,
    ceiling_us: 1950,
};

/// Time-ordered evidence for an error, vehicle event, or primary lane change.
#[derive(Debug, Clone, Copy, Serialize)]
pub struct Event {
    time_us: Option<u64>,
    source: &'static str,
    verdict: Verdict,
    code: i64,
    subsystem: Option<u64>,
    previous_lane: Option<i64>,
    label: Option<&'static str>,
}

/// Post-flight triage indicators, reasons, and thresholds (folded into `combined`).
#[derive(Debug, Clone, Serialize)]
pub struct Report {
    /// Field-strength versus current correlation.
    pub compass: Verdict,
    correlation: Option<f64>,
    paired_samples: usize,
    /// Worst recorded event or primary lane change.
    pub timeline: Verdict,
    events: Vec<Event>,
    /// Events left out of `events` past [`MAX_LISTED_EVENTS`]. They still
    /// count towards `timeline` and its reason. Only in the JSON when
    /// something was left out.
    #[serde(skip_serializing_if = "is_zero")]
    events_unlisted: u64,
    /// Abrupt pack voltage loss.
    pub voltage_dips: Verdict,
    max_drop_fraction: Option<f64>,
    dip_time_us: Option<u64>,
    /// High PWM on one of the first four outputs.
    pub saturation: Verdict,
    ceiling_samples: usize,
    max_spread_us: Option<u64>,
    pub(super) reasons: Vec<String>,
    thresholds: Thresholds,
}
impl Report {
    pub(super) fn worst(&self) -> Verdict {
        self.compass
            .max(self.timeline)
            .max(self.voltage_dips)
            .max(self.saturation)
    }
}

fn is_zero(value: &u64) -> bool {
    *value == 0
}

/// The timeline evidence: the first [`MAX_LISTED_EVENTS`] events in
/// arrival order, plus what grading needs from all of them. Keeping every
/// event would let a log of millions of five byte `ERR` records take
/// memory many times its size.
#[derive(Default, Debug)]
struct Events {
    listed: Vec<Event>,
    unlisted: u64,
    /// Events at warn or worse, listed or not.
    warnings: usize,
    /// The event that sets the timeline verdict: the worst verdict, then
    /// the earliest time (untimed last), then the first to arrive. That is
    /// the first worst event of the list sorted by time.
    worst: Option<Event>,
}

impl Events {
    fn push(&mut self, event: Event) {
        let order = |e: &Event| (e.time_us.is_none(), e.time_us);
        if event.verdict >= Verdict::Warn {
            self.warnings += 1;
        }
        let replaces = self.worst.as_ref().is_none_or(|worst| {
            event.verdict > worst.verdict
                || (event.verdict == worst.verdict && order(&event) < order(worst))
        });
        if replaces {
            self.worst = Some(event);
        }
        if self.listed.len() < MAX_LISTED_EVENTS {
            self.listed.push(event);
        } else {
            self.unlisted += 1;
        }
    }
}

#[derive(Default, Debug)]
pub(super) struct Collector {
    mag: Vec<(u64, f64)>,
    current: [Vec<(u64, f64)>; 2],
    voltage: [Vec<(u64, f64)>; 2],
    lanes: [Vec<(u64, i64)>; 2],
    events: Events,
    spread: Option<u64>,
    ceiling: usize,
}
impl Collector {
    pub(super) fn observe(&mut self, r: &Record<'_, '_>, time: Option<u64>) {
        let unsigned = |name| r.get(name)?.as_u64();
        let number = |name| r.get(name)?.as_f64().filter(|v| v.is_finite());
        match r.name() {
            "ERR" => {
                if let (Some(sub), Some(code)) = (unsigned("Subsys"), unsigned("ECode")) {
                    let label = error_code_name(sub, code);
                    let grade = match label {
                        Some("FAILSAFE_OCCURRED" | "CRASH" | "LOSS_OF_CONTROL") => Verdict::Fail,
                        Some("MODE_CHANGE_FAILED") => Verdict::Warn,
                        _ if code == 0 => Verdict::Pass,
                        _ => Verdict::Warn,
                    };
                    self.events.push(Event {
                        time_us: time,
                        source: "ERR",
                        verdict: grade,
                        code: code as i64,
                        subsystem: Some(sub),
                        previous_lane: None,
                        label,
                    });
                }
            }
            "EV" => {
                if let Some(code) = unsigned("Id") {
                    let grade = match code {
                        51 | 54 => Verdict::Fail,
                        19 | 34 | 59 => Verdict::Warn,
                        _ => Verdict::Pass,
                    };
                    self.events.push(Event {
                        time_us: time,
                        source: "EV",
                        verdict: grade,
                        code: code as i64,
                        subsystem: None,
                        previous_lane: None,
                        label: event_name(code),
                    });
                }
            }
            "XKF4" | "NKF4" => {
                if let (Some(time), Some(lane)) = (
                    time,
                    r.get("PI").and_then(|v| v.as_i64()).filter(|v| *v >= 0),
                ) {
                    let slot = usize::from(r.name() == "NKF4");
                    self.lanes[slot].push((time, lane));
                }
            }
            "MAG" if unsigned("I").unwrap_or(0) == 0 => {
                if let (Some(t), Some(x), Some(y), Some(z)) =
                    (time, number("MagX"), number("MagY"), number("MagZ"))
                {
                    let field = x.hypot(y).hypot(z);
                    if field.is_finite() {
                        self.mag.push((t, field));
                    }
                }
            }
            "BAT" | "CURR"
                if ["Inst", "Instance", "I"]
                    .iter()
                    .find_map(|n| unsigned(n))
                    .unwrap_or(0)
                    == 0 =>
            {
                if let Some(t) = time {
                    let source = usize::from(r.name() == "CURR");
                    let scaled = |name| {
                        Some(
                            number(name)?
                                * integer_scale(r.format(), r.format().field_index(name)?),
                        )
                    };
                    if let Some(v) = scaled("Volt").filter(|v| *v > 0.5) {
                        self.voltage[source].push((t, v));
                    }
                    if let Some(i) = scaled("Curr").filter(|v| *v >= 0.0) {
                        self.current[source].push((t, i));
                    }
                }
            }
            "RCOU" => {
                let mut values = ["C1", "C2", "C3", "C4"]
                    .into_iter()
                    .filter_map(unsigned)
                    .filter(|v| (800..=2200).contains(v));
                if let Some(first) = values.next() {
                    let (lo, hi) =
                        values.fold((first, first), |(lo, hi), v| (lo.min(v), hi.max(v)));
                    self.spread = Some(self.spread.unwrap_or(0).max(hi - lo));
                    self.ceiling += usize::from(hi >= LIMITS.ceiling_us);
                }
            }
            _ => {}
        }
    }

    pub(super) fn finish(mut self, vehicle: Option<Vehicle>) -> Report {
        if vehicle != Some(Vehicle::Copter) {
            self.spread = None;
            self.ceiling = 0;
        }
        let mut timeline = Verdict::NoData;
        for (source, lanes) in ["XKF4", "NKF4"].into_iter().zip(&mut self.lanes) {
            if lanes.is_empty() {
                continue;
            }
            timeline = Verdict::Pass;
            lanes.sort_by_key(|row| row.0);
            for pair in lanes.windows(2) {
                let (time_us, code) = pair[1];
                let previous = pair[0].1;
                if code != previous {
                    self.events.push(Event {
                        time_us: Some(time_us),
                        source,
                        verdict: Verdict::Warn,
                        code,
                        subsystem: None,
                        previous_lane: Some(previous),
                        label: Some("PRIMARY_LANE_CHANGED"),
                    });
                }
            }
        }
        let current = primary(&mut self.current);
        let mut pairs = Vec::new();
        for (t, field) in self.mag {
            let j = current.partition_point(|(stamp, _)| *stamp < t);
            let nearest = [j.checked_sub(1), Some(j)]
                .into_iter()
                .flatten()
                .filter_map(|i| current.get(i))
                .min_by_key(|(s, _)| s.abs_diff(t));
            if let Some(&(_, amps)) =
                nearest.filter(|(s, _)| s.abs_diff(t) <= LIMITS.pair_window_us)
            {
                pairs.push((amps, field));
            }
        }
        let (compass, correlation) = interference(&pairs);
        let voltage = primary(&mut self.voltage);
        let dip = voltage
            .windows(2)
            .filter_map(|pair| {
                let [(a, v), (b, w)] = [pair[0], pair[1]];
                (b > a && b - a <= LIMITS.dip_window_us).then(|| {
                    let drop = ((v - w) / v).max(0.0);
                    let fraction = [LIMITS.drop_warn, LIMITS.drop_fail]
                        .into_iter()
                        .find(|limit| (drop - limit).abs() <= f64::from(f32::EPSILON))
                        .unwrap_or(drop);
                    (fraction, b)
                })
            })
            .max_by(|x, y| x.0.total_cmp(&y.0));
        self.events
            .listed
            .sort_by_key(|e| (e.time_us.is_none(), e.time_us));
        let mut reasons = Vec::new();
        if let Some(r) = correlation.filter(|_| compass >= Verdict::Warn) {
            reasons.push(format!(
                "compass: correlation={r:.4} paired_samples={}",
                pairs.len()
            ));
        }
        if let Some(event) = self.events.worst {
            timeline = event.verdict;
            if timeline >= Verdict::Warn {
                let mut reason = format!("timeline: {}", event.source);
                if let Some(id) = event.subsystem {
                    let _ = write!(
                        reason,
                        " {} subsystem={id}",
                        error_subsystem_name(id).unwrap_or("?")
                    );
                }
                if let Some(lane) = event.previous_lane {
                    let _ = write!(reason, " previous_lane={lane}");
                }
                let _ = write!(
                    reason,
                    " code={} {}",
                    event.code,
                    event.label.unwrap_or("?")
                );
                if let Some(t) = event.time_us {
                    let _ = write!(reason, " time_us={t}");
                }
                let extra = self.events.warnings - 1;
                if extra > 0 {
                    let _ = write!(reason, " (+{extra} more)");
                }
                reasons.push(reason);
            }
        }
        if let Some((fraction, t)) = dip.filter(|d| d.0 >= LIMITS.drop_warn) {
            reasons.push(format!(
                "voltage_dips: {:.2}% dip_time_us={t}",
                fraction * 100.0
            ));
        }
        if self.ceiling > 0 {
            reasons.push(format!(
                "saturation: ceiling_samples={} max_spread_us={}",
                self.ceiling,
                self.spread.unwrap_or_default()
            ));
        }
        Report {
            compass,
            correlation,
            paired_samples: pairs.len(),
            timeline,
            reasons,
            thresholds: LIMITS,
            events: self.events.listed,
            events_unlisted: self.events.unlisted,
            voltage_dips: dip.map_or(Verdict::NoData, |(drop, _)| {
                if drop >= LIMITS.drop_fail {
                    Verdict::Fail
                } else if drop >= LIMITS.drop_warn {
                    Verdict::Warn
                } else {
                    Verdict::Pass
                }
            }),
            max_drop_fraction: dip.map(|d| d.0),
            dip_time_us: dip.filter(|d| d.0 >= LIMITS.drop_warn).map(|d| d.1),
            saturation: if self.ceiling > 0 {
                Verdict::Warn
            } else if self.spread.is_some() {
                Verdict::Pass
            } else {
                Verdict::NoData
            },
            ceiling_samples: self.ceiling,
            max_spread_us: self.spread,
        }
    }
}
fn primary(series: &mut [Vec<(u64, f64)>; 2]) -> &[(u64, f64)] {
    let index = usize::from(series[0].is_empty());
    series[index].sort_by_key(|v| v.0);
    &series[index]
}
fn interference(pairs: &[(f64, f64)]) -> (Verdict, Option<f64>) {
    if pairs.len() < LIMITS.min_pairs {
        return (Verdict::NoData, None);
    }
    let n = pairs.len() as f64;
    let mean_i = pairs.iter().map(|p| p.0).sum::<f64>() / n;
    let mean_b = pairs.iter().map(|p| p.1).sum::<f64>() / n;
    let (mut ii, mut bb, mut ib) = (0.0, 0.0, 0.0);
    for &(i, b) in pairs {
        let (i, b) = (i - mean_i, b - mean_b);
        ii += i * i;
        bb += b * b;
        ib += i * b;
    }
    if ![mean_i, mean_b, ii, bb, ib].into_iter().all(f64::is_finite)
        || (ii / n).sqrt() < LIMITS.min_current_std_a
        || mean_b <= 0.0
    {
        return (Verdict::NoData, None);
    }
    if bb == 0.0 {
        return (Verdict::Pass, None);
    }
    let product = ii * bb;
    let r = if product.is_normal() {
        ib / product.sqrt()
    } else {
        ib / ii.sqrt() / bb.sqrt()
    };
    if !r.is_finite() {
        return (Verdict::NoData, None);
    }
    let r = r.clamp(-1.0, 1.0);
    let grade = if r.abs() >= LIMITS.min_abs_correlation
        && (bb / n).sqrt() >= LIMITS.min_field_std_fraction * mean_b
    {
        Verdict::Warn
    } else {
        Verdict::Pass
    };
    (grade, Some(r))
}
