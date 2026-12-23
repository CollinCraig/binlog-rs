//! Additional post-flight triage indicators. All timestamps are boot microseconds.
use super::ekf::{lane_changes, EkfFamily, Lane};
use super::flights::Flights;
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

/// One reading: flight (its segment until [`Collector::settle`]), boot
/// microseconds, value.
type Reading = (u32, u64, f64);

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
    mag: Vec<Reading>,
    /// From `BAT` and from `CURR`.
    current: [Vec<Reading>; 2],
    voltage: [Vec<Reading>; 2],
    events: Events,
    spread: Option<u64>,
    ceiling: usize,
}
impl Collector {
    pub(super) fn observe(&mut self, r: &Record<'_, '_>, time: Option<u64>, flight: u32) {
        let unsigned = |name| r.get(name)?.as_u64();
        let number = |name| r.get(name)?.as_f64().filter(|v| v.is_finite());
        match r.name() {
            "ERR" => {
                if let (Some(sub), Some(code)) = (unsigned("Subsys"), unsigned("ECode")) {
                    let label = error_code_name(sub, code);
                    let grade = match label {
                        Some("FAILSAFE_OCCURRED" | "CRASH" | "LOSS_OF_CONTROL") => Verdict::Fail,
                        // Their code is a mode or a lane, so 0 is not "resolved".
                        Some("MODE_CHANGE_FAILED" | "PRIMARY_LANE_CHANGED") => Verdict::Warn,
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
            "MAG" if unsigned("I").unwrap_or(0) == 0 => {
                if let (Some(t), Some(x), Some(y), Some(z)) =
                    (time, number("MagX"), number("MagY"), number("MagZ"))
                {
                    let field = x.hypot(y).hypot(z);
                    if field.is_finite() {
                        self.mag.push((flight, t, field));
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
                        self.voltage[source].push((flight, t, v));
                    }
                    if let Some(i) = scaled("Curr").filter(|v| *v >= 0.0) {
                        self.current[source].push((flight, t, i));
                    }
                }
            }
            "RCOU" => {
                // Copter 3.3 and older name the columns `Ch1` to `Ch4`.
                let mut values = [("C1", "Ch1"), ("C2", "Ch2"), ("C3", "Ch3"), ("C4", "Ch4")]
                    .into_iter()
                    .filter_map(|(name, old)| unsigned(name).or_else(|| unsigned(old)))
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

    /// Replaces the segment of every reading with its flight.
    pub(super) fn settle(&mut self, flights: &Flights) {
        let sources = self.current.iter_mut().chain(&mut self.voltage);
        for row in sources.chain([&mut self.mag]).flatten() {
            let (flight, time_us) = flights.place(row.0);
            *row = (flight, time_us.unwrap_or(row.1), row.2);
        }
    }

    /// Grades what was observed. `lanes` names the primary core in the `XKF4`
    /// and in the `NKF4` records, as [`lane_changes`] takes them.
    pub(super) fn finish(mut self, vehicle: Option<Vehicle>, lanes: [&mut [Lane]; 2]) -> Report {
        if vehicle != Some(Vehicle::Copter) {
            self.spread = None;
            self.ceiling = 0;
        }
        let mut timeline = Verdict::NoData;
        for (family, lanes) in [EkfFamily::Xkf, EkfFamily::Nkf].into_iter().zip(lanes) {
            // A record without a time cannot be put on the timeline.
            if lanes.iter().any(|row| row.time_us.is_some()) {
                timeline = Verdict::Pass;
            }
            for (before, after) in lane_changes(lanes) {
                if before.time_us.is_some() && after.time_us.is_some() {
                    self.events.push(Event {
                        time_us: after.time_us,
                        source: family.message(),
                        verdict: Verdict::Warn,
                        code: after.lane,
                        subsystem: None,
                        previous_lane: Some(before.lane),
                        label: Some("PRIMARY_LANE_CHANGED"),
                    });
                }
            }
        }
        let current = preferred(self.current);
        self.mag.sort_by_key(|row| row.0);
        let mut compass = Interference::default();
        // The pairs of one flight. Two flights can have fields that answer
        // the current in opposite ways, or simply differ.
        let mut pairs = Vec::new();
        let mut pairs_flight = 0;
        for (flight, t, field) in self.mag {
            if flight != pairs_flight {
                compass = compass.worse(interference(&pairs));
                pairs.clear();
                pairs_flight = flight;
            }
            let j = current.partition_point(|row| (row.0, row.1) < (flight, t));
            let nearest = [j.checked_sub(1), Some(j)]
                .into_iter()
                .flatten()
                .filter_map(|i| current.get(i))
                .filter(|row| row.0 == flight)
                .min_by_key(|row| row.1.abs_diff(t));
            if let Some(&(_, _, amps)) =
                nearest.filter(|row| row.1.abs_diff(t) <= LIMITS.pair_window_us)
            {
                pairs.push((amps, field));
            }
        }
        let compass = compass.worse(interference(&pairs));
        let voltage = preferred(self.voltage);
        let dip = voltage
            .windows(2)
            .filter_map(|pair| {
                let [(before, a, v), (flight, b, w)] = [pair[0], pair[1]];
                (flight == before && b > a && b - a <= LIMITS.dip_window_us).then(|| {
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
        if let Some(r) = compass
            .correlation
            .filter(|_| compass.verdict >= Verdict::Warn)
        {
            reasons.push(format!(
                "compass: correlation={r:.4} paired_samples={}",
                compass.pairs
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
            compass: compass.verdict,
            correlation: compass.correlation,
            paired_samples: compass.pairs,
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
/// The `BAT` readings of every flight that has some, and the `CURR` readings
/// of the others, sorted by flight and time.
fn preferred([mut readings, mut fallback]: [Vec<Reading>; 2]) -> Vec<Reading> {
    let key = |row: &Reading| (row.0, row.1);
    readings.sort_by_key(key);
    fallback.retain(|row| readings.binary_search_by_key(&row.0, |r| r.0).is_err());
    if !fallback.is_empty() {
        readings.append(&mut fallback);
        readings.sort_by_key(key);
    }
    readings
}

/// Compass interference in one flight.
#[derive(Debug, Clone, Copy)]
struct Interference {
    verdict: Verdict,
    correlation: Option<f64>,
    pairs: usize,
}

impl Default for Interference {
    fn default() -> Self {
        Self {
            verdict: Verdict::NoData,
            correlation: None,
            pairs: 0,
        }
    }
}

impl Interference {
    /// The flight with the worse verdict, then with the stronger
    /// correlation, then with more pairs.
    fn worse(self, other: Self) -> Self {
        let strength = |i: &Self| i.correlation.map_or(-1.0, f64::abs);
        let order = other
            .verdict
            .cmp(&self.verdict)
            .then(strength(&other).total_cmp(&strength(&self)))
            .then(other.pairs.cmp(&self.pairs));
        if order.is_gt() {
            other
        } else {
            self
        }
    }
}

fn interference(pairs: &[(f64, f64)]) -> Interference {
    let (verdict, correlation) = correlate(pairs);
    Interference {
        verdict,
        correlation,
        pairs: pairs.len(),
    }
}

fn correlate(pairs: &[(f64, f64)]) -> (Verdict, Option<f64>) {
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::health::{analyze, HealthOptions};
    use binlog_core::synth::{LogBuilder, Val};

    /// One 10 Hz tick of a flight.
    #[derive(Clone, Copy)]
    struct Tick {
        time_us: u64,
        volts: f64,
        amps: f64,
        field: f64,
        lane: u64,
    }

    /// Two flights of 8 s. The clock of the second starts again.
    fn joined(change: impl Fn(usize, u64, &mut Tick)) -> Vec<Tick> {
        let mut ticks = Vec::new();
        for flight in 0..2 {
            for i in 0..80 {
                let mut tick = Tick {
                    time_us: 1_000_000 + i * 100_000,
                    volts: 16.5,
                    amps: 10.0,
                    field: 400.0,
                    lane: 0,
                };
                change(flight, i, &mut tick);
                ticks.push(tick);
            }
        }
        ticks
    }

    fn triage(ticks: &[Tick]) -> Report {
        let mut log = LogBuilder::new();
        log.add_format(1, "BAT", "Qff", "TimeUS,Volt,Curr").unwrap();
        log.add_format(2, "MAG", "Qfff", "TimeUS,MagX,MagY,MagZ")
            .unwrap();
        log.add_format(3, "XKF4", "QB", "TimeUS,PI").unwrap();
        for tick in ticks {
            let time = Val::UInt(tick.time_us);
            let zero = Val::Float(0.0);
            log.add_record(1, &[time, Val::Float(tick.volts), Val::Float(tick.amps)])
                .unwrap();
            log.add_record(2, &[time, Val::Float(tick.field), zero, zero])
                .unwrap();
            log.add_record(3, &[time, Val::UInt(tick.lane)]).unwrap();
        }
        analyze(&log.finish(), "f.bin", &HealthOptions::default()).triage
    }

    /// The reading before the dip sorted next to one of the other flight
    /// with the same time, and the dip itself next to an equal time.
    #[test]
    fn a_dip_in_either_of_two_joined_flights_is_found() {
        for bad in 0..2 {
            let report = triage(&joined(|flight, i, tick| {
                if (flight, i) == (bad, 40) {
                    tick.volts = 12.4;
                }
            }));
            assert_eq!(report.voltage_dips, Verdict::Fail, "flight {bad}");
            assert_eq!(report.dip_time_us, Some(5_000_000));
        }
        // Two packs with different charge are no dip.
        let report = triage(&joined(|flight, _, tick| {
            tick.volts -= 4.0 * flight as f64;
        }));
        assert_eq!(report.voltage_dips, Verdict::Pass);
        assert_eq!(report.max_drop_fraction, Some(0.0));
    }

    /// Neither a damaged timestamp just before the dip nor readings that
    /// swapped places end the flight.
    #[test]
    fn damaged_and_swapped_timestamps_do_not_hide_a_dip() {
        for stamp in [0, u64::MAX] {
            let mut log = LogBuilder::new();
            log.add_format(1, "BAT", "Qf", "TimeUS,Volt").unwrap();
            for i in 0..80 {
                let time = if i == 39 {
                    stamp
                } else {
                    1_000_000 + i * 100_000
                };
                let volts = if i < 40 { 16.5 } else { 12.4 };
                log.add_record(1, &[Val::UInt(time), Val::Float(volts)])
                    .unwrap();
            }
            let report = analyze(&log.finish(), "f.bin", &HealthOptions::default()).triage;
            assert_eq!(report.voltage_dips, Verdict::Fail, "{stamp}");
        }
        let mut ticks = joined(|_, i, tick| {
            if i == 40 {
                tick.volts = 12.4;
            }
        });
        ticks.swap(39, 40);
        assert_eq!(triage(&ticks).voltage_dips, Verdict::Fail);
    }

    #[test]
    fn joined_flights_on_different_lanes_are_no_lane_change() {
        let report = triage(&joined(|flight, _, tick| tick.lane = flight as u64));
        assert_eq!(report.timeline, Verdict::Pass);
        assert!(report.events.is_empty(), "{:?}", report.events);
        // A change within a flight is still one.
        let report = triage(&joined(|flight, i, tick| {
            tick.lane = u64::from(flight == 1 && i >= 40);
        }));
        assert_eq!(report.timeline, Verdict::Warn);
        assert_eq!(report.events.len(), 1);
        assert_eq!(report.events[0].time_us, Some(5_000_000));
    }

    /// The field follows the current in both flights, but at the same time
    /// of the clock their currents are opposite.
    #[test]
    fn compass_readings_pair_with_the_current_of_their_flight() {
        let report = triage(&joined(|flight, i, tick| {
            tick.amps = 10.0 + 10.0 * ((i + flight as u64) % 2) as f64;
            tick.field = 300.0 + 10.0 * tick.amps;
        }));
        assert_eq!(report.paired_samples, 80);
        assert_eq!(report.compass, Verdict::Warn, "{:?}", report.correlation);
        assert!(report.correlation.unwrap() > 0.999);
    }

    /// Fields that answer the current in opposite ways cancelled out over
    /// two flights, and two unrelated flights could look correlated.
    #[test]
    fn compass_interference_is_judged_within_one_flight() {
        let report = triage(&joined(|flight, i, tick| {
            tick.amps = 10.0 + 10.0 * (i % 2) as f64;
            tick.field = if (i % 2 == 0) == (flight == 0) {
                300.0
            } else {
                500.0
            };
        }));
        assert_eq!(report.compass, Verdict::Warn);
        assert_eq!(report.paired_samples, 80);
        assert!(report.correlation.unwrap().abs() > 0.999);
        // More current and a stronger field in the second flight, with no
        // relation between the two in either.
        let report = triage(&joined(|flight, i, tick| {
            tick.amps = 10.0 + 20.0 * flight as f64 + 3.0 * (i % 2) as f64;
            tick.field = 400.0 + 200.0 * flight as f64 + 5.0 * (i / 2 % 2) as f64;
        }));
        assert_eq!(report.compass, Verdict::Pass, "{:?}", report.correlation);
    }

    /// The second core of old firmware has its own message. When it takes
    /// over, only its records may name the new lane.
    #[test]
    fn lanes_named_by_the_second_core_of_old_firmware_count() {
        for (first, second) in [("NKF4", "NKF9"), ("XKF4", "XKF9")] {
            let mut log = LogBuilder::new();
            log.add_format(1, first, "Qb", "TimeUS,PI").unwrap();
            log.add_format(2, second, "Qb", "TimeUS,PI").unwrap();
            for i in 0..40 {
                let (id, lane) = if i < 20 { (1, 0) } else { (2, 1) };
                log.add_record(id, &[Val::UInt(i * 100_000), Val::Int(lane)])
                    .unwrap();
            }
            let report = analyze(&log.finish(), "f.bin", &HealthOptions::default()).triage;
            assert_eq!(report.timeline, Verdict::Warn, "{second}");
            assert_eq!(report.events.len(), 1);
            assert_eq!(report.events[0].source, first);
            assert_eq!(report.events[0].time_us, Some(2_000_000));
        }
    }

    /// `ERR` 24 carries the new lane, so code 0 is a change back to lane 0.
    /// It used to read as a resolved error.
    #[test]
    fn a_change_back_to_lane_0_is_not_a_resolved_error() {
        for (subsystem, verdict) in [(24, Verdict::Warn), (3, Verdict::Pass)] {
            let mut log = LogBuilder::new();
            log.add_format(1, "ERR", "QBB", "TimeUS,Subsys,ECode")
                .unwrap();
            log.add_record(1, &[Val::UInt(5), Val::UInt(subsystem), Val::UInt(0)])
                .unwrap();
            let report = analyze(&log.finish(), "f.bin", &HealthOptions::default());
            assert_eq!(report.triage.timeline, verdict, "{subsystem}");
        }
    }

    #[test]
    fn old_output_columns_are_checked_for_saturation() {
        let mut log = LogBuilder::new();
        log.add_format(1, "MSG", "Z", "Message").unwrap();
        log.add_format(2, "RCOU", "Ihhhh", "TimeMS,Ch1,Ch2,Ch3,Ch4")
            .unwrap();
        log.add_record(1, &[Val::Str("APM:Copter V3.3-dev (ae3192b8)")])
            .unwrap();
        let row = [100, 1990, 1500, 1500, 1500].map(Val::Int);
        log.add_record(2, &row).unwrap();
        let report = analyze(&log.finish(), "f.bin", &HealthOptions::default());
        assert_eq!(report.triage.saturation, Verdict::Warn);
        assert_eq!(report.triage.max_spread_us, Some(490));
    }
}
