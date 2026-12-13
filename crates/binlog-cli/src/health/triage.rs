//! Additional flight-test indicators. All timestamps are boot microseconds.
use super::integer_scale;
use crate::names::{error_code_name, event_name};
use crate::Verdict;
use binlog_core::Record;
use serde::Serialize;

/// Time-ordered evidence for an error, vehicle event, or primary lane change.
#[derive(Debug, Clone, Serialize)]
pub struct Event {
    time_us: Option<u64>,
    source: String,
    code: i64,
    subsystem: Option<u64>,
    previous_lane: Option<i64>,
    label: Option<&'static str>,
}

/// Indicators and measurements used by strict mode.
#[derive(Debug, Clone, Serialize)]
pub struct Report {
    /// Field-strength versus current correlation.
    pub compass: Verdict,
    correlation: Option<f64>,
    paired_samples: usize,
    /// Worst recorded event or primary lane change.
    pub timeline: Verdict,
    events: Vec<Event>,
    /// Abrupt pack voltage loss.
    pub voltage_dips: Verdict,
    max_drop_fraction: Option<f64>,
    dip_time_us: Option<u64>,
    /// High PWM on one of the first four outputs.
    pub saturation: Verdict,
    ceiling_samples: usize,
    max_spread_us: Option<u64>,
}
impl Report {
    pub(super) fn worst(&self) -> Verdict {
        self.compass
            .max(self.timeline)
            .max(self.voltage_dips)
            .max(self.saturation)
    }
}

#[derive(Default, Debug)]
pub(super) struct Collector {
    mag: Vec<(u64, f64)>,
    current: [Vec<(u64, f64)>; 2],
    voltage: [Vec<(u64, f64)>; 2],
    lanes: [Option<i64>; 2],
    events: Vec<Event>,
    event_grade: Option<Verdict>,
    spread: Option<u64>,
    ceiling: usize,
}
impl Collector {
    pub(super) fn observe(&mut self, r: &Record<'_, '_>, time: Option<u64>) {
        let unsigned = |name| r.get(name)?.as_u64();
        let number = |name| r.get(name)?.as_f64().filter(|v| v.is_finite());
        let mut event = |grade, code, subsystem, previous_lane, label| {
            self.event_grade = Some(self.event_grade.unwrap_or(Verdict::NoData).max(grade));
            self.events.push(Event {
                time_us: time,
                source: r.name().to_owned(),
                code,
                subsystem,
                previous_lane,
                label,
            });
        };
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
                    event(grade, code as i64, Some(sub), None, label);
                }
            }
            "EV" => {
                if let Some(code) = unsigned("Id") {
                    let grade = match code {
                        51 | 54 => Verdict::Fail,
                        19 | 34 | 59 => Verdict::Warn,
                        _ => Verdict::Pass,
                    };
                    event(grade, code as i64, None, None, event_name(code));
                }
            }
            "XKF4" | "NKF4" => {
                if let Some(lane) = r.get("PI").and_then(|v| v.as_i64()).filter(|v| *v >= 0) {
                    let slot = usize::from(r.name() == "NKF4");
                    if let Some(previous) = self.lanes[slot].replace(lane).filter(|v| *v != lane) {
                        event(
                            Verdict::Warn,
                            lane,
                            None,
                            Some(previous),
                            Some("PRIMARY_LANE_CHANGED"),
                        );
                    }
                }
            }
            "MAG" if unsigned("I").unwrap_or(0) == 0 => {
                if let (Some(t), Some(x), Some(y), Some(z)) =
                    (time, number("MagX"), number("MagY"), number("MagZ"))
                {
                    self.mag.push((t, x.hypot(y).hypot(z)));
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
                    if let Some(v) = scaled("Volt").filter(|v| *v >= 0.0) {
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
                    self.ceiling += usize::from(hi >= 1950);
                }
            }
            _ => {}
        }
    }

    pub(super) fn finish(mut self) -> Report {
        let current = primary(&mut self.current);
        let mut pairs = Vec::new();
        for (t, field) in self.mag {
            let j = current.partition_point(|(stamp, _)| *stamp < t);
            let nearest = [j.checked_sub(1), Some(j)]
                .into_iter()
                .flatten()
                .filter_map(|i| current.get(i))
                .min_by_key(|(s, _)| s.abs_diff(t));
            if let Some(&(_, amps)) = nearest.filter(|(s, _)| s.abs_diff(t) <= 250_000) {
                pairs.push((amps, field));
            }
        }
        let (compass, correlation) = interference(&pairs);
        let voltage = primary(&mut self.voltage);
        let dip = voltage
            .windows(2)
            .filter_map(|pair| {
                let [(a, v), (b, w)] = [pair[0], pair[1]];
                (v > 0.0 && b > a && b - a <= 1_000_000).then(|| {
                    let drop = ((v - w) / v).max(0.0);
                    let fraction = [0.10, 0.20]
                        .into_iter()
                        .find(|limit| (drop - limit).abs() <= f64::from(f32::EPSILON))
                        .unwrap_or(drop);
                    (fraction, b)
                })
            })
            .max_by(|x, y| x.0.total_cmp(&y.0));
        self.events.sort_by_key(|e| e.time_us);
        Report {
            compass,
            correlation,
            paired_samples: pairs.len(),
            timeline: self
                .event_grade
                .unwrap_or(if self.lanes.iter().any(Option::is_some) {
                    Verdict::Pass
                } else {
                    Verdict::NoData
                }),
            events: self.events,
            voltage_dips: dip.map_or(Verdict::NoData, |(drop, _)| {
                if drop >= 0.20 {
                    Verdict::Fail
                } else if drop >= 0.10 {
                    Verdict::Warn
                } else {
                    Verdict::Pass
                }
            }),
            max_drop_fraction: dip.map(|d| d.0),
            dip_time_us: dip.filter(|d| d.0 >= 0.10).map(|d| d.1),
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
    if pairs.len() < 8 {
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
    if ii / n < 1.0 || mean_b <= 0.0 {
        return (Verdict::NoData, None);
    }
    if bb == 0.0 {
        return (Verdict::Pass, None);
    }
    let r = (ib / (ii * bb).sqrt()).clamp(-1.0, 1.0);
    let grade = if r.abs() >= 0.8 && (bb / n).sqrt() >= 0.05 * mean_b {
        Verdict::Warn
    } else {
        Verdict::Pass
    };
    (grade, Some(r))
}
