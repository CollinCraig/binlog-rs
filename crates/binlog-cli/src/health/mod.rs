//! `binlog health`: vibration, estimator and battery checks with a verdict
//! per subsystem.
//!
//! The log is read once. Records of interest are copied into compact
//! series (the only allocations, and they are per message stream, not per
//! record); the three analyses then run on those series.

pub mod battery;
pub mod ekf;
mod flights;
pub mod triage;
pub mod vibration;

use std::collections::BTreeMap;
use std::fmt::Write as _;

use binlog_core::{FieldType, FormatDef, Reader, Record, FMT_TYPE};
use serde::Serialize;

use crate::common::{
    round_to, sanitize_text, FileInfo, ParseInfo, TimeField, TimeRange, ToolInfo, Verdict,
    SCHEMA_VERSION,
};
use crate::names::Vehicle;

use battery::{BatteryLog, BatteryProfile, BatteryReport};
use ekf::{EkfFamily, EkfLog, EkfReport, EkfSample, Lane};
use flights::FlightClock;
use vibration::{AccelSeries, VibeAcc, VibrationReport};

/// Options of the health command.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HealthOptions {
    /// Battery chemistry profile.
    pub profile: BatteryProfile,
    /// Cell count from `--cells`, overriding detection and the profile.
    pub cells: Option<u32>,
}

impl Default for HealthOptions {
    fn default() -> Self {
        Self {
            profile: battery::LIPO,
            cells: None,
        }
    }
}

/// Time span and firmware of the flight.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct FlightInfo {
    /// Smallest `TimeUS` in the log, microseconds since boot.
    pub first_time_us: Option<u64>,
    /// Largest `TimeUS` in the log.
    pub last_time_us: Option<u64>,
    /// Seconds between the two.
    pub duration_s: Option<f64>,
    /// Vehicle type from the firmware banner.
    pub vehicle: Option<&'static str>,
    /// Firmware banner.
    pub firmware: Option<String>,
}

/// The verdict of every subsystem.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct Verdicts {
    /// Vibration and clipping.
    pub vibration: Verdict,
    /// Estimator innovations and faults.
    pub ekf: Verdict,
    /// Battery voltage, resistance and sag.
    pub battery: Verdict,
}

/// The complete `health` report. Its JSON form is the stable output of
/// `binlog health --json`.
#[derive(Debug, Clone, Serialize)]
pub struct HealthReport {
    /// Version of this document layout.
    pub schema_version: u32,
    /// Program that wrote the report.
    pub tool: ToolInfo,
    /// Always `"health"`.
    pub command: &'static str,
    /// Input file.
    pub file: FileInfo,
    /// Parse and recovery statistics.
    pub parse: ParseInfo,
    /// Time span and firmware.
    pub flight: FlightInfo,
    /// Worst core subsystem verdict (`vibration`, `ekf`, `battery`); `no_data` if none had data.
    pub overall: Verdict,
    /// Worst verdict across core `overall` and the four `triage` checks; used by `--strict`.
    pub combined: Verdict,
    /// Verdict per subsystem.
    pub verdicts: Verdicts,
    /// Vibration section.
    pub vibration: VibrationReport,
    /// Estimator section.
    pub ekf: EkfReport,
    /// Battery section.
    pub battery: BatteryReport,
    /// Additional post-flight triage checks and supporting measurements.
    pub triage: triage::Report,
}

/// Holds a finite value within the range of an `f32`, the type ArduPilot
/// logs. A larger one is only possible in a double column of a crafted log.
/// It overflowed the sums into infinity (null in the JSON), and as an
/// accelerometer sample it became an infinity that was left out.
fn within_f32(value: f64) -> f64 {
    if value.is_finite() {
        value.clamp(f64::from(f32::MIN), f64::from(f32::MAX))
    } else {
        value
    }
}

#[derive(Debug, Clone, Copy)]
enum Instance {
    Field(usize),
    Fixed(u8),
}

impl Instance {
    #[inline]
    fn read(self, record: &Record<'_, '_>) -> u8 {
        match self {
            Self::Field(index) => record.u64(index).map_or(0, |v| v.min(255) as u8),
            Self::Fixed(instance) => instance,
        }
    }
}

#[derive(Debug, Clone, Copy)]
enum Clip {
    None,
    /// One counter for the IMU named in the record.
    Single(usize),
    /// Old layout: one record carries the counters of three IMUs.
    PerImu([usize; 3]),
}

#[derive(Debug, Clone, Copy)]
enum Kind {
    Other,
    Msg {
        text: usize,
    },
    Vibe {
        imu: Instance,
        axes: [usize; 3],
        clip: Clip,
    },
    Accel {
        source: &'static str,
        instance: Instance,
        sample_time: Option<usize>,
        axes: [usize; 3],
    },
    Ekf {
        family: EkfFamily,
        core: Instance,
        ratios: [usize; 4],
        fs: Option<usize>,
        ts: Option<usize>,
        ss: Option<usize>,
        pi: Option<usize>,
    },
    Bat {
        is_bat: bool,
        instance: Instance,
        volt: usize,
        curr: Option<usize>,
        mah: Option<usize>,
        res: Option<usize>,
        volt_scale: f64,
        curr_scale: f64,
    },
}

#[derive(Debug, Clone, Copy)]
struct Plan {
    time: Option<TimeField>,
    kind: Kind,
    /// The column that names the primary EKF core.
    lane: Option<(EkfFamily, usize)>,
    /// The timestamps drive the [`FlightClock`].
    clocked: bool,
}

/// Old logs store volts and amps as integers in hundredths.
fn integer_scale(format: &FormatDef, index: usize) -> f64 {
    match format.fields().get(index).map(|f| f.ty()) {
        Some(FieldType::I16 | FieldType::U16 | FieldType::I32 | FieldType::U32) => 0.01,
        _ => 1.0,
    }
}

impl Plan {
    fn new(format: &FormatDef) -> Self {
        let index = |name: &str| format.field_index(name);
        let three = |a: &str, b: &str, c: &str| Some([index(a)?, index(b)?, index(c)?]);
        let instance = |names: &[&str], fixed: u8| {
            names
                .iter()
                .find_map(|name| index(name))
                .map_or(Instance::Fixed(fixed), Instance::Field)
        };
        let accel = |source: &'static str, fixed: u8| {
            three("AccX", "AccY", "AccZ").map(|axes| Kind::Accel {
                source,
                instance: instance(&["I"], fixed),
                sample_time: index("SampleUS"),
                axes,
            })
        };
        let ekf = |family: EkfFamily, fixed: u8| {
            Some(Kind::Ekf {
                family,
                core: instance(&["C"], fixed),
                ratios: [index("SV")?, index("SP")?, index("SH")?, index("SM")?],
                fs: index("FS"),
                ts: index("TS"),
                ss: index("SS"),
                pi: index("PI"),
            })
        };
        let bat = |is_bat: bool, fixed: u8| {
            let volt = index("Volt")?;
            let curr = index("Curr");
            Some(Kind::Bat {
                is_bat,
                instance: instance(&["Inst", "Instance", "I"], fixed),
                volt,
                curr,
                mah: index("CurrTot"),
                res: index("Res"),
                volt_scale: integer_scale(format, volt),
                curr_scale: curr.map_or(1.0, |c| integer_scale(format, c)),
            })
        };
        let kind = match format.name() {
            "MSG" => index("Message").map(|text| Kind::Msg { text }),
            "VIBE" => three("VibeX", "VibeY", "VibeZ").map(|axes| Kind::Vibe {
                imu: instance(&["IMU"], 0),
                axes,
                clip: match (index("Clip"), three("Clip0", "Clip1", "Clip2")) {
                    (Some(single), _) => Clip::Single(single),
                    (None, Some(per_imu)) => Clip::PerImu(per_imu),
                    (None, None) => Clip::None,
                },
            }),
            "IMU" => accel("IMU", 0),
            "IMU2" => accel("IMU", 1),
            "IMU3" => accel("IMU", 2),
            "ACC" | "ACC1" => accel("ACC", 0),
            "ACC2" => accel("ACC", 1),
            "ACC3" => accel("ACC", 2),
            "XKF4" => ekf(EkfFamily::Xkf, 0),
            "NKF4" => ekf(EkfFamily::Nkf, 0),
            // Before the `C` column, the second core had its own message.
            "XKF9" => ekf(EkfFamily::Xkf, 1),
            "NKF9" => ekf(EkfFamily::Nkf, 1),
            "BAT" => bat(true, 0),
            "BAT2" => bat(true, 1),
            "CURR" => bat(false, 0),
            "CUR2" => bat(false, 1),
            _ => None,
        };
        let family = match format.name() {
            "XKF4" | "XKF9" => Some(EkfFamily::Xkf),
            "NKF4" | "NKF9" => Some(EkfFamily::Nkf),
            _ => None,
        };
        let lane = family.zip(index("PI"));
        let kind = kind.unwrap_or(Kind::Other);
        Self {
            time: TimeField::find(format),
            kind,
            lane,
            clocked: lane.is_some()
                || format.name() == "MAG"
                || !matches!(kind, Kind::Other | Kind::Msg { .. }),
        }
    }
}

/// Everything the health analyses need, collected in one pass.
#[derive(Debug, Default)]
struct Collected {
    time: TimeRange,
    vehicle: Option<Vehicle>,
    firmware: Option<String>,
    vibe: BTreeMap<u8, VibeAcc>,
    accel: BTreeMap<(&'static str, u8), AccelSeries>,
    clock: FlightClock,
    xkf: EkfLog,
    nkf: EkfLog,
    bat: BatteryLog,
    curr: BatteryLog,
    triage: triage::Collector,
}

fn collect(reader: &mut Reader<'_>) -> Collected {
    let mut out = Collected::default();
    let mut plans: Vec<Option<Plan>> = Vec::new();
    while let Some(record) = reader.next_record() {
        let format = record.format();
        if format.type_id() == FMT_TYPE && record.u64(0) == Some(u64::from(FMT_TYPE)) {
            out.clock.log_starts();
        }
        let slot = format.serial() as usize;
        if slot >= plans.len() {
            plans.resize(slot + 1, None);
        }
        let plan = *plans[slot].get_or_insert_with(|| Plan::new(format));
        let stamp = plan.time.and_then(|field| field.read(&record));
        if let Some(stamp) = stamp {
            out.time.add(stamp);
        }
        // The segment stands in for the flight until the end of the log.
        let flight = match stamp {
            Some(stamp) if plan.clocked => out.clock.segment_at(stamp),
            _ => out.clock.segment(),
        };
        out.triage.observe(&record, stamp, flight);
        if let Some((family, index)) = plan.lane {
            if let Some(lane) = record.i64(index).filter(|lane| *lane >= 0) {
                let log = match family {
                    EkfFamily::Xkf => &mut out.xkf,
                    EkfFamily::Nkf => &mut out.nkf,
                };
                log.lanes.push(Lane {
                    flight,
                    time_us: stamp,
                    lane,
                });
            }
        }
        let stamp = stamp.unwrap_or(0);
        let float = |index: usize| record.f64(index).map_or(f64::NAN, within_f32);
        let optional = |index: Option<usize>| index.map_or(f64::NAN, float);
        match plan.kind {
            Kind::Other => {}
            Kind::Msg { text } => {
                if out.vehicle.is_none() {
                    if let Some(text) = record.str(text) {
                        if let Some(vehicle) = Vehicle::from_banner(text) {
                            out.vehicle = Some(vehicle);
                            out.firmware = Some(text.trim().to_owned());
                        }
                    }
                }
            }
            Kind::Accel {
                source,
                instance,
                sample_time,
                axes,
            } => {
                let t = sample_time.and_then(|i| record.u64(i)).unwrap_or(stamp);
                out.accel
                    .entry((source, instance.read(&record)))
                    .or_default()
                    .push(
                        t,
                        float(axes[0]) as f32,
                        float(axes[1]) as f32,
                        float(axes[2]) as f32,
                    );
            }
            Kind::Vibe { imu, axes, clip } => {
                let levels = [float(axes[0]), float(axes[1]), float(axes[2])];
                match clip {
                    Clip::PerImu(columns) => {
                        for (imu, column) in columns.into_iter().enumerate() {
                            out.vibe
                                .entry(imu as u8)
                                .or_default()
                                .add(levels, record.f64(column));
                        }
                    }
                    Clip::Single(column) => out
                        .vibe
                        .entry(imu.read(&record))
                        .or_default()
                        .add(levels, record.f64(column)),
                    Clip::None => out
                        .vibe
                        .entry(imu.read(&record))
                        .or_default()
                        .add(levels, None),
                }
            }
            Kind::Ekf {
                family,
                core,
                ratios,
                fs,
                ts,
                ss,
                pi,
            } => {
                let bits = |index: Option<usize>| index.and_then(|i| record.u64(i)).unwrap_or(0);
                let sample = EkfSample {
                    t_us: stamp,
                    sv: float(ratios[0]),
                    sp: float(ratios[1]),
                    sh: float(ratios[2]),
                    sm: float(ratios[3]),
                    fs: bits(fs),
                    ts: bits(ts),
                    ss: bits(ss),
                    pi: pi.and_then(|i| record.i64(i)),
                };
                let log = match family {
                    EkfFamily::Xkf => &mut out.xkf,
                    EkfFamily::Nkf => &mut out.nkf,
                };
                log.cores
                    .entry(core.read(&record))
                    .or_default()
                    .push(flight, sample);
            }
            Kind::Bat {
                is_bat,
                instance,
                volt,
                curr,
                mah,
                res,
                volt_scale,
                curr_scale,
            } => {
                if instance.read(&record) == 0 {
                    let log = if is_bat { &mut out.bat } else { &mut out.curr };
                    log.push(
                        flight,
                        stamp as f64 / 1e6,
                        float(volt) * volt_scale,
                        optional(curr) * curr_scale,
                        optional(mah),
                        optional(res),
                    );
                }
            }
        }
    }
    let flights = out.clock.resolve();
    out.xkf.settle(&flights);
    out.nkf.settle(&flights);
    out.bat.settle(&flights);
    out.curr.settle(&flights);
    out.triage.settle(&flights);
    out
}

/// Reads a log image and builds its health report.
pub fn analyze(data: &[u8], path: &str, options: &HealthOptions) -> HealthReport {
    let mut reader = Reader::new(data);
    let mut collected = collect(&mut reader);
    let stats = reader.stats();

    let vibration = vibration::analyze(&collected.vibe, &collected.accel);
    let ekf = ekf::analyze_collected(&mut collected.xkf, &mut collected.nkf);
    let battery = battery::analyze_collected(
        &collected.bat,
        &collected.curr,
        &options.profile,
        options.cells,
    );

    let triage = collected.triage.finish(
        collected.vehicle,
        [&mut collected.xkf.lanes, &mut collected.nkf.lanes],
    );
    let verdicts = Verdicts {
        vibration: vibration.verdict,
        ekf: ekf.verdict,
        battery: battery.verdict,
    };
    let overall = verdicts.vibration.max(verdicts.ekf).max(verdicts.battery);
    HealthReport {
        schema_version: SCHEMA_VERSION,
        tool: ToolInfo::current(),
        command: "health",
        file: FileInfo {
            path: path.to_owned(),
            size_bytes: data.len() as u64,
        },
        parse: stats.into(),
        flight: FlightInfo {
            first_time_us: collected.time.first(),
            last_time_us: collected.time.last(),
            duration_s: collected.time.duration_s().map(|d| round_to(d, 6)),
            vehicle: collected.vehicle.map(Vehicle::name),
            firmware: collected.firmware,
        },
        overall,
        combined: overall.max(triage.worst()),
        triage,
        verdicts,
        vibration,
        ekf,
        battery,
    }
}

fn opt(value: Option<f64>, digits: usize, unit: &str) -> String {
    match value {
        Some(v) => format!("{v:.digits$}{unit}"),
        None => String::from("n/a"),
    }
}

/// Renders the report as plain text for a terminal. Text that comes from
/// the log (the firmware banner) and the path are passed through
/// [`sanitize_text`], so control characters in them cannot drive the
/// terminal or forge a verdict line.
pub fn render_text(report: &HealthReport) -> String {
    let mut out = String::new();
    let label = |v: Verdict| v.label().to_uppercase();
    let _ = writeln!(out, "File:      {}", sanitize_text(&report.file.path));
    if let Some(firmware) = &report.flight.firmware {
        let _ = writeln!(out, "Firmware:  {}", sanitize_text(firmware));
    }
    let _ = writeln!(
        out,
        "Duration:  {}   Records: {}   Parse: {}",
        opt(report.flight.duration_s, 1, " s"),
        report.parse.records_parsed,
        crate::summary::parse_status(&report.parse)
    );
    let _ = writeln!(
        out,
        "Compass/current: {}   Timeline: {}   Voltage dips: {}   PWM saturation: {}",
        label(report.triage.compass),
        label(report.triage.timeline),
        label(report.triage.voltage_dips),
        label(report.triage.saturation)
    );
    let _ = writeln!(out, "Overall:   {}", label(report.overall));
    let _ = writeln!(out, "Combined:  {}", label(report.combined));
    for reason in &report.triage.reasons {
        let _ = writeln!(out, "  ! {reason}");
    }

    let v = &report.vibration;
    let _ = writeln!(out, "\nVibration: {}", label(v.verdict));
    for reason in &v.reasons {
        let _ = writeln!(out, "  ! {reason}");
    }
    for vibe in &v.vibe {
        let _ = writeln!(
            out,
            "  VIBE imu {}: peak x/y/z {:.2}/{:.2}/{:.2}  mean {:.2}/{:.2}/{:.2} m/s/s  clips {}",
            vibe.imu,
            vibe.x.peak,
            vibe.y.peak,
            vibe.z.peak,
            vibe.x.mean,
            vibe.y.mean,
            vibe.z.mean,
            vibe.clip_count
        );
    }
    for accel in &v.accel {
        let _ = writeln!(
            out,
            "  {} {}: AC RMS x/y/z {:.3}/{:.3}/{:.3} m/s/s at {} ({} samples)",
            accel.source,
            accel.instance,
            accel.x.ac_rms,
            accel.y.ac_rms,
            accel.z.ac_rms,
            opt(accel.sample_rate_hz, 1, " Hz"),
            accel.samples
        );
    }
    if let Some(fft) = &v.fft {
        let _ = writeln!(
            out,
            "  FFT {} {}: {:.1} Hz sample rate, window {} ({}), {} segments, {:.3} Hz per bin",
            fft.source,
            fft.instance,
            fft.sample_rate_hz,
            fft.window_size,
            fft.window,
            fft.segments,
            fft.resolution_hz
        );
        for (name, axis) in [("x", &fft.axes.x), ("y", &fft.axes.y), ("z", &fft.axes.z)] {
            let peaks: Vec<String> = axis
                .peaks
                .iter()
                .map(|p| {
                    format!(
                        "{:.1} Hz ({:.4} m/s/s, PSD {:.3e})",
                        p.freq_hz, p.amp_ms2, p.psd
                    )
                })
                .collect();
            let _ = writeln!(out, "    {name} peaks: {}", peaks.join(", "));
        }
        for band in &fft.bands {
            let _ = writeln!(
                out,
                "    band {:>5.1}-{:<5.1} Hz  RMS x/y/z {:.4}/{:.4}/{:.4} m/s/s",
                band.lo_hz, band.hi_hz, band.rms_ms2.x, band.rms_ms2.y, band.rms_ms2.z
            );
        }
        if let Some(note) = &fft.note {
            let _ = writeln!(out, "    note: {note}");
        }
    }

    let e = &report.ekf;
    let _ = writeln!(out, "\nEKF:       {}", label(e.verdict));
    for reason in &e.reasons {
        let _ = writeln!(out, "  ! {reason}");
    }
    if let (Some(source), Some(flags)) = (e.source, &e.flags) {
        let _ = writeln!(
            out,
            "  {source} ({}, {} samples), lane switches {}",
            e.selection.unwrap_or("?"),
            e.samples,
            e.lane_switches
        );
        for (name, r) in [
            ("SV velocity", e.ratios.and_then(|r| r.sv)),
            ("SP position", e.ratios.and_then(|r| r.sp)),
            ("SH height", e.ratios.and_then(|r| r.sh)),
            ("SM magnetometer", e.ratios.and_then(|r| r.sm)),
        ] {
            let _ = match r {
                Some(r) => writeln!(out, "    {name:<16} peak {:.3}  p95 {:.3}", r.peak, r.p95),
                None => writeln!(out, "    {name:<16} n/a (no finite value)"),
            };
        }
        let _ = writeln!(
            out,
            "    FS (faults) 0x{:x}  TS (timeouts) 0x{:x}  SS (solution) last 0x{:x}",
            flags.fault_status_or, flags.timeout_status_or, flags.solution_status_last
        );
    }

    let b = &report.battery;
    let _ = writeln!(out, "\nBattery:   {}", label(b.verdict));
    for reason in &b.reasons {
        let _ = writeln!(out, "  ! {reason}");
    }
    if let (Some(source), Some(cells), Some(voltage)) = (b.source, b.cells, &b.voltage) {
        let _ = writeln!(
            out,
            "  {source} instance {}, profile {} ({} cells, {})",
            b.instance.unwrap_or(0),
            b.profile,
            cells,
            b.cells_source.unwrap_or("?")
        );
        let _ = writeln!(
            out,
            "    voltage start/end {:.2}/{:.2} V  min/max {:.2}/{:.2} V  min cell {}",
            voltage.start_v,
            voltage.end_v,
            voltage.min_v,
            voltage.max_v,
            opt(b.min_cell_v, 3, " V")
        );
        if let Some(current) = &b.current {
            let _ = writeln!(
                out,
                "    current peak {:.1} A  mean {:.1} A  used {}",
                current.peak_a,
                current.mean_a,
                opt(b.consumed_mah, 0, " mAh")
            );
        }
        if let Some(sag) = &b.sag {
            let _ = writeln!(
                out,
                "    sag {:.2} V ({:.3} V per cell) from {:.2} V at rest ({})",
                sag.max_sag_v, sag.max_sag_v_per_cell, sag.rest_v, sag.rest_source
            );
        }
        if let Some(ir) = &b.ir {
            let _ = writeln!(
                out,
                "    resistance dV/dI {} ({} per cell, {}), autopilot {}",
                opt(ir.estimated_mohm, 1, " mOhm"),
                opt(ir.per_cell_mohm, 1, " mOhm"),
                ir.quality,
                opt(ir.logged_res_mohm, 1, " mOhm")
            );
        }
    }
    for note in &b.notes {
        let _ = writeln!(out, "    note: {note}");
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use binlog_core::synth::{LogBuilder, Val};
    use std::f64::consts::PI;

    /// Builds a 60 s, 4S flight with a 400 Hz IMU carrying a tone per axis.
    fn flight(vibe_z: f64, ekf_peak: f64, cell_v: f64) -> Vec<u8> {
        let mut log = LogBuilder::new();
        log.add_format(10, "MSG", "QZ", "TimeUS,Message").unwrap();
        log.add_format(
            11,
            "IMU",
            "QBffffffIIfBBHH",
            "TimeUS,I,GyrX,GyrY,GyrZ,AccX,AccY,AccZ,EG,EA,T,GH,AH,GHz,AHz",
        )
        .unwrap();
        log.add_format(12, "VIBE", "QBfffI", "TimeUS,IMU,VibeX,VibeY,VibeZ,Clip")
            .unwrap();
        log.add_format(
            13,
            "XKF4",
            "QBcccccfffHBIHb",
            "TimeUS,C,SV,SP,SH,SM,SVT,errRP,OFN,OFE,FS,TS,SS,GPS,PI",
        )
        .unwrap();
        log.add_format(
            14,
            "BAT",
            "QBfffffcfBBB",
            "TimeUS,Inst,Volt,VoltR,Curr,CurrTot,EnrgTot,Temp,Res,RemPct,H,SH",
        )
        .unwrap();
        log.add_record(
            10,
            &[
                Val::UInt(1_000_000),
                Val::Str("ArduCopter V4.6.0 (abcdef12)"),
            ],
        )
        .unwrap();
        let zero = Val::Float(0.0);
        let mut mah = 0.0;
        for i in 0..24_000u64 {
            let t_us = 1_000_000 + i * 2500;
            let t = i as f64 / 400.0;
            let tone = |freq: f64, amp: f64| Val::Float(amp * (2.0 * PI * freq * t).sin());
            for imu in 0..2u64 {
                log.add_record(
                    11,
                    &[
                        Val::UInt(t_us),
                        Val::UInt(imu),
                        zero,
                        zero,
                        zero,
                        tone(40.0, 0.8),
                        tone(60.0, 0.4),
                        Val::Float(-9.81 + 0.2 * (2.0 * PI * 90.0 * t).sin()),
                        Val::UInt(0),
                        Val::UInt(0),
                        Val::Float(35.0),
                        Val::UInt(1),
                        Val::UInt(1),
                        Val::UInt(400),
                        Val::UInt(400),
                    ],
                )
                .unwrap();
            }
            if i % 40 == 0 {
                // 10 Hz streams.
                let k = i / 40;
                for imu in 0..2u64 {
                    log.add_record(
                        12,
                        &[
                            Val::UInt(t_us),
                            Val::UInt(imu),
                            Val::Float(2.0),
                            Val::Float(3.0),
                            Val::Float(if k == 300 { vibe_z } else { 4.0 }),
                            Val::UInt(0),
                        ],
                    )
                    .unwrap();
                }
                for core in 0..2u64 {
                    let ratio = if k == 200 && core == 0 {
                        ekf_peak
                    } else {
                        0.08
                    };
                    log.add_record(
                        13,
                        &[
                            Val::UInt(t_us),
                            Val::UInt(core),
                            Val::Float(ratio),
                            Val::Float(0.05),
                            Val::Float(0.03),
                            Val::Float(0.12),
                            zero,
                            zero,
                            zero,
                            zero,
                            Val::UInt(0),
                            Val::UInt(0),
                            Val::UInt(0x1ff),
                            Val::UInt(0),
                            Val::Int(0),
                        ],
                    )
                    .unwrap();
                }
                let curr = if k < 30 {
                    0.5
                } else if k % 100 < 20 {
                    35.0
                } else {
                    15.0
                };
                mah += curr * 0.1 / 3.6;
                let volt = 4.0 * cell_v - 0.024 * curr - 0.0004 * mah;
                for inst in 0..2u64 {
                    log.add_record(
                        14,
                        &[
                            Val::UInt(t_us),
                            Val::UInt(inst),
                            // The second battery is a decoy that must be ignored.
                            Val::Float(if inst == 0 { volt } else { 3.0 }),
                            Val::Float(volt + 0.024 * curr),
                            Val::Float(curr),
                            Val::Float(mah),
                            zero,
                            Val::Float(30.0),
                            Val::Float(0.022),
                            Val::UInt(80),
                            Val::UInt(1),
                            Val::UInt(100),
                        ],
                    )
                    .unwrap();
                }
            }
        }
        log.finish()
    }

    #[test]
    fn healthy_flight_passes_everything() {
        let bytes = flight(4.0, 0.08, 4.15);
        let report = analyze(&bytes, "flight.bin", &HealthOptions::default());
        assert_eq!(report.schema_version, 1);
        assert_eq!(report.command, "health");
        assert!(report.parse.clean);
        assert_eq!(report.overall, Verdict::Pass, "{report:#?}");
        assert_eq!(
            report.verdicts,
            Verdicts {
                vibration: Verdict::Pass,
                ekf: Verdict::Pass,
                battery: Verdict::Pass
            }
        );
        assert_eq!(report.flight.vehicle, Some("copter"));
        assert!((report.flight.duration_s.unwrap() - 59.9975).abs() < 1e-6);

        let v = &report.vibration;
        assert_eq!(v.vibe.len(), 2);
        assert_eq!(v.vibe[0].samples, 600);
        assert_eq!(v.max_vibe_ms2, Some(4.0));
        assert_eq!(v.accel.len(), 2);
        assert_eq!(v.accel[0].samples, 24_000);
        assert_eq!(v.accel[0].sample_rate_hz, Some(400.0));
        let fft = v.fft.as_ref().unwrap();
        assert_eq!(
            (fft.source, fft.instance, fft.window_size),
            ("IMU", 0, 1024)
        );
        assert!((fft.axes.x.peaks[0].freq_hz - 40.0).abs() < 0.05);
        assert!((fft.axes.y.peaks[0].freq_hz - 60.0).abs() < 0.05);
        assert!((fft.axes.z.peaks[0].freq_hz - 90.0).abs() < 0.05);
        assert!((fft.axes.x.peaks[0].amp_ms2 - 0.8).abs() < 0.03);

        let e = &report.ekf;
        assert_eq!(e.source, Some("XKF4"));
        assert_eq!(e.samples, 600);
        assert_eq!(e.cores.len(), 2);
        assert_eq!(e.max_ratio, Some(0.12));

        let b = &report.battery;
        assert_eq!(
            (b.source, b.instance, b.cells),
            (Some("BAT"), Some(0), Some(4))
        );
        assert_eq!(b.samples, 600);
        let ir = b.ir.as_ref().unwrap();
        assert!((ir.estimated_mohm.unwrap() - 24.0).abs() < 1.0, "{ir:?}");
        assert_eq!(ir.logged_res_mohm, Some(22.0));
        assert!(b.voltage.as_ref().unwrap().max_v > 16.5);
    }

    #[test]
    fn each_subsystem_can_fail_on_its_own() {
        let options = HealthOptions::default();
        let report = analyze(&flight(75.0, 0.08, 4.15), "f.bin", &options);
        assert_eq!(report.verdicts.vibration, Verdict::Fail);
        assert_eq!(report.verdicts.ekf, Verdict::Pass);
        assert_eq!(report.verdicts.battery, Verdict::Pass);
        assert_eq!(report.overall, Verdict::Fail);

        let report = analyze(&flight(4.0, 0.7, 4.15), "f.bin", &options);
        assert_eq!(report.verdicts.vibration, Verdict::Pass);
        assert_eq!(report.verdicts.ekf, Verdict::Warn);
        assert_eq!(report.overall, Verdict::Warn);
        assert!(report.ekf.reasons[0].contains("velocity (SV)"));

        // 3.4 V per cell at rest: below the LiPo failure limit under load,
        // fine for Li-ion.
        let low = flight(4.0, 0.08, 3.4);
        let report = analyze(
            &low,
            "f.bin",
            &HealthOptions {
                cells: Some(4),
                ..options
            },
        );
        assert_eq!(report.verdicts.battery, Verdict::Fail);
        assert_eq!(report.overall, Verdict::Fail);
        let liion = HealthOptions {
            profile: BatteryProfile::by_name("liion").unwrap(),
            cells: Some(4),
        };
        let report = analyze(&low, "f.bin", &liion);
        assert_eq!(
            report.verdicts.battery,
            Verdict::Pass,
            "{:?}",
            report.battery.reasons
        );
        assert_eq!(report.battery.profile, "liion");
    }

    #[test]
    fn empty_log_has_no_data_everywhere() {
        let report = analyze(&[], "empty.bin", &HealthOptions::default());
        assert_eq!(report.overall, Verdict::NoData);
        assert_eq!(report.verdicts.vibration, Verdict::NoData);
        assert_eq!(report.verdicts.ekf, Verdict::NoData);
        assert_eq!(report.verdicts.battery, Verdict::NoData);
        let text = render_text(&report);
        assert!(text.contains("Overall:   NO_DATA"));
        let json = serde_json::to_value(&report).unwrap();
        assert_eq!(json["overall"], "no_data");
        assert_eq!(json["battery"]["voltage"], serde_json::Value::Null);
    }

    #[test]
    fn legacy_layouts_are_understood() {
        let mut log = LogBuilder::new();
        // VIBE with three clip counters, IMU/IMU2 as separate messages,
        // NKF4 without a core column, CURR with integer centivolts.
        log.add_format(
            20,
            "VIBE",
            "QfffIII",
            "TimeUS,VibeX,VibeY,VibeZ,Clip0,Clip1,Clip2",
        )
        .unwrap();
        log.add_format(21, "IMU", "Qffffff", "TimeUS,GyrX,GyrY,GyrZ,AccX,AccY,AccZ")
            .unwrap();
        log.add_format(
            22,
            "IMU2",
            "Qffffff",
            "TimeUS,GyrX,GyrY,GyrZ,AccX,AccY,AccZ",
        )
        .unwrap();
        log.add_format(
            23,
            "NKF4",
            "QcccccfbbHBIHb",
            "TimeUS,SV,SP,SH,SM,SVT,errRP,OFN,OFE,FS,TS,SS,GPS,PI",
        )
        .unwrap();
        log.add_format(
            24,
            "CURR",
            "IhIhhhf",
            "TimeMS,ThrOut,ThrInt,Volt,Curr,Vcc,CurrTot",
        )
        .unwrap();
        let zero = Val::Float(0.0);
        for i in 0..500u64 {
            let t_us = i * 20_000;
            log.add_record(
                20,
                &[
                    Val::UInt(t_us),
                    Val::Float(1.0),
                    Val::Float(2.0),
                    Val::Float(3.0),
                    Val::UInt(5),
                    Val::UInt(5 + i / 100),
                    Val::UInt(0),
                ],
            )
            .unwrap();
            for ty in [21, 22] {
                log.add_record(
                    ty,
                    &[
                        Val::UInt(t_us),
                        zero,
                        zero,
                        zero,
                        zero,
                        zero,
                        Val::Float(-9.8),
                    ],
                )
                .unwrap();
            }
            log.add_record(
                23,
                &[
                    Val::UInt(t_us),
                    Val::Float(0.2),
                    Val::Float(0.1),
                    Val::Float(0.1),
                    Val::Float(0.3),
                    zero,
                    zero,
                    Val::Int(0),
                    Val::Int(0),
                    Val::UInt(0),
                    Val::UInt(0),
                    Val::UInt(0xa7),
                    Val::UInt(0),
                    Val::Int(0),
                ],
            )
            .unwrap();
            log.add_record(
                24,
                &[
                    Val::UInt(i * 20),
                    Val::Int(500),
                    Val::UInt(0),
                    Val::Int(1180 - (i as i64 % 50)),
                    Val::Int(if i % 50 < 10 { 2500 } else { 800 }),
                    Val::Int(500),
                    Val::Float(i as f64),
                ],
            )
            .unwrap();
        }
        let report = analyze(&log.finish(), "old.bin", &HealthOptions::default());
        let v = &report.vibration;
        assert_eq!(v.vibe.len(), 3);
        assert_eq!(v.vibe[0].clip_count, 0);
        assert_eq!(v.vibe[1].clip_count, 4);
        assert_eq!(v.vibe[1].clip_total, 9);
        assert_eq!(v.clip_count, 4);
        assert_eq!(v.verdict, Verdict::Warn);
        let instances: Vec<_> = v.accel.iter().map(|a| (a.source, a.instance)).collect();
        assert_eq!(instances, [("IMU", 0), ("IMU", 1)]);
        assert_eq!(v.accel[0].sample_rate_hz, Some(50.0));

        let e = &report.ekf;
        assert_eq!(e.source, Some("NKF4"));
        assert_eq!(e.selection, Some("primary_core"));
        assert_eq!(e.max_ratio, Some(0.3));
        assert_eq!(e.flags.unwrap().solution_status_last, 0xa7);

        let b = &report.battery;
        assert_eq!(b.source, Some("CURR"));
        assert_eq!(b.cells, Some(3));
        let voltage = b.voltage.as_ref().unwrap();
        assert_eq!(voltage.max_v, 11.8);
        assert_eq!(voltage.min_v, 11.31);
        assert_eq!(b.current.as_ref().unwrap().peak_a, 25.0);
        assert_eq!(b.consumed_mah, Some(499.0));
        // Timestamps in milliseconds were converted.
        assert!((report.flight.duration_s.unwrap() - 9.98).abs() < 1e-9);
    }

    /// Until the `C` column, firmware wrote the second core as `NKF9` and
    /// `XKF9`. A failing primary core 1 passed, because core 0 was graded.
    #[test]
    fn the_second_core_of_old_firmware_is_graded() {
        for (first, second) in [("NKF4", "NKF9"), ("XKF4", "XKF9")] {
            let mut log = LogBuilder::new();
            for (id, name) in [(1, first), (2, second)] {
                log.add_format(id, name, "QccccHBHb", "TimeUS,SV,SP,SH,SM,FS,TS,SS,PI")
                    .unwrap();
            }
            for i in 0..50u64 {
                for (id, sv) in [(1, 0.1), (2, 3.0)] {
                    let mut row = vec![Val::UInt(i * 100_000), Val::Float(sv)];
                    row.extend([Val::Float(0.1); 3]);
                    row.extend([Val::UInt(0), Val::UInt(0), Val::UInt(1), Val::Int(1)]);
                    log.add_record(id, &row).unwrap();
                }
            }
            let ekf = analyze(&log.finish(), "old.bin", &HealthOptions::default()).ekf;
            assert_eq!(ekf.verdict, Verdict::Fail, "{second}");
            assert_eq!(ekf.source, Some(first));
            assert_eq!(ekf.selection, Some("primary_core"));
            assert_eq!(ekf.max_ratio, Some(3.0));
            assert_eq!(ekf.cores.len(), 2);
        }
    }

    /// A log with the layouts of [`joined`] and nothing else.
    fn joined_log() -> LogBuilder {
        let mut log = LogBuilder::new();
        for (id, name, format, columns) in [
            (1, "XKF4", "QBccccHBHb", "TimeUS,C,SV,SP,SH,SM,FS,TS,SS,PI"),
            (2, "NKF4", "QccccHBHb", "TimeUS,SV,SP,SH,SM,FS,TS,SS,PI"),
            (3, "BAT", "Qff", "TimeUS,Volt,Curr"),
            (4, "CURR", "Qff", "TimeUS,Volt,Curr"),
        ] {
            log.add_format(id, name, format, columns).unwrap();
        }
        log
    }

    /// Adds the records of one tick: its number and time.
    type Tick<'a> = &'a dyn Fn(&mut LogBuilder, u64, Val<'static>);

    /// The verdict of flights on their own and joined into one log. Each
    /// flight adds the records of 80 ticks at 10 Hz from 1 s on.
    fn joined(flights: &[Tick<'_>]) -> (Vec<HealthReport>, HealthReport) {
        let write = |flights: &[Tick<'_>]| {
            let mut log = joined_log();
            for flight in flights {
                for i in 0..80 {
                    flight(&mut log, i, Val::UInt(1_000_000 + i * 100_000));
                }
            }
            analyze(&log.finish(), "f.bin", &HealthOptions::default())
        };
        (
            flights.iter().map(|flight| write(&[*flight])).collect(),
            write(flights),
        )
    }

    fn ekf_row(log: &mut LogBuilder, id: u8, time: Val<'static>, core: u64, sv: f64, lane: i64) {
        let mut row = vec![time];
        if id == 1 {
            row.push(Val::UInt(core));
        }
        row.extend([sv, 0.1, 0.1, 0.1].map(Val::Float));
        row.extend([Val::UInt(0), Val::UInt(0), Val::UInt(1), Val::Int(lane)]);
        log.add_record(id, &row).unwrap();
    }

    /// Each core used to number the flights by itself: core 1 was first
    /// seen in the second flight and took part in the first.
    #[test]
    fn joined_flights_with_different_cores_are_no_lane_change() {
        let (alone, both) = joined(&[
            &|log, _, time| ekf_row(log, 1, time, 0, 0.1, 0),
            &|log, _, time| {
                ekf_row(log, 1, time, 0, 0.1, 1);
                ekf_row(log, 1, time, 1, 0.1, 1);
            },
        ]);
        assert!(alone.iter().all(|r| r.ekf.verdict == Verdict::Pass));
        assert_eq!(both.ekf.lane_switches, 0);
        assert_eq!(both.ekf.verdict, Verdict::Pass, "{:?}", both.ekf.reasons);
        assert_eq!(both.triage.timeline, Verdict::Pass);
        assert_eq!(both.ekf.samples, 160);
    }

    /// EKF3 records in one flight used to hide the EKF2 records of another,
    /// and a primary core in one flight the only core of another.
    #[test]
    fn a_joined_flight_does_not_hide_the_ekf_of_another() {
        let (alone, both) = joined(&[
            &|log, _, time| ekf_row(log, 1, time, 0, 0.1, 0),
            &|log, _, time| ekf_row(log, 2, time, 0, 1.5, 0),
        ]);
        assert_eq!(alone[0].ekf.verdict, Verdict::Pass);
        assert_eq!(both.ekf.verdict, Verdict::Fail);
        assert_eq!(both.ekf.source, Some("NKF4"));
        assert_eq!(both.ekf.samples, 80);

        let (alone, both) = joined(&[
            &|log, _, time| ekf_row(log, 1, time, 0, 0.1, 0),
            // The primary core 1 is not in the log.
            &|log, _, time| ekf_row(log, 1, time, 0, 1.5, 1),
        ]);
        assert_eq!(alone[1].ekf.verdict, Verdict::Fail);
        assert_eq!(both.ekf.verdict, Verdict::Fail);
    }

    fn battery_row(log: &mut LogBuilder, id: u8, time: Val<'static>, volt: f64, curr: f64) {
        log.add_record(id, &[time, Val::Float(volt), Val::Float(curr)])
            .unwrap();
    }

    /// The resting voltage came from the first flight, so the sag of the
    /// second was measured from a pack that was already down.
    #[test]
    fn sag_is_measured_within_one_flight() {
        let amps = |i: u64| if i < 15 { 0.4 } else { 2.0 };
        let (alone, both) = joined(&[
            &|log, i, time| battery_row(log, 3, time, 15.2, amps(i)),
            &|log, i, time| {
                battery_row(log, 3, time, if i < 15 { 16.6 } else { 15.1 }, amps(i));
            },
        ]);
        assert_eq!(alone[0].battery.verdict, Verdict::Pass);
        assert_eq!(alone[1].battery.verdict, Verdict::Warn);
        assert_eq!(both.battery.verdict, Verdict::Warn);
        assert_eq!(both.battery.sag, alone[1].battery.sag);
        // Without `CurrTot` the current is integrated, and going back in
        // time used to take charge away.
        assert_eq!(both.battery.consumed_mah, alone[1].battery.consumed_mah);
        assert!(both.battery.consumed_mah.unwrap() > 0.0);
        assert!(both.battery.notes[0].contains("holds 2 flights"));
    }

    /// `BAT` records in one flight used to hide the `CURR` records of
    /// another, from the battery check and from the triage.
    #[test]
    fn a_flight_with_bat_does_not_hide_one_with_curr() {
        let healthy = |log: &mut LogBuilder, _: u64, time: Val<'static>| {
            battery_row(log, 3, time, 16.5, 10.0);
        };
        let older = |log: &mut LogBuilder, i: u64, time: Val<'static>| {
            battery_row(log, 4, time, if i < 40 { 16.5 } else { 12.3 }, 10.0);
        };
        for flights in [[&healthy as _, &older as _], [&older as _, &healthy as _]] {
            let (_, both) = joined(&flights);
            assert_eq!(both.battery.verdict, Verdict::Fail);
            assert_eq!(both.battery.source, Some("CURR"));
            assert_eq!(both.triage.voltage_dips, Verdict::Fail);
        }
        // Within one flight `BAT` is still the one that counts.
        let (alone, _) = joined(&[&|log, i, time| {
            healthy(log, i, time);
            older(log, i, time);
        }]);
        assert_eq!(alone[0].battery.verdict, Verdict::Pass);
        assert_eq!(alone[0].triage.voltage_dips, Verdict::Pass);
    }

    /// The verdict of flights on their own, and joined in either order. A
    /// flight adds its records to the log.
    fn in_both_orders(flights: [&dyn Fn(&mut LogBuilder); 2]) -> [HealthReport; 4] {
        let [a, b] = flights;
        [vec![a], vec![b], vec![a, b], vec![b, a]].map(|flights| {
            let mut log = joined_log();
            flights.iter().for_each(|flight| flight(&mut log));
            analyze(&log.finish(), "f.bin", &HealthOptions::default())
        })
    }

    /// Records 2 s apart are the normal pace of a sparse log. The clock kept
    /// going back to the first flight, with a lane change every time.
    #[test]
    fn sparse_joined_flights_are_no_lane_change() {
        let lane = |start: u64, lane: i64| {
            move |log: &mut LogBuilder| {
                for i in 0..10 {
                    let time = Val::UInt((start + 2 * i) * 1_000_000);
                    ekf_row(log, 1, time, 0, 0.1, lane);
                }
            }
        };
        for report in in_both_orders([&lane(0, 0), &lane(10, 1)]) {
            assert_eq!(report.ekf.lane_switches, 0);
            assert_eq!(report.ekf.verdict, Verdict::Pass);
            assert_eq!(report.triage.timeline, Verdict::Pass);
        }
    }

    /// A flight with fewer than ten `NKF4` records, or fewer than ten from a
    /// core that is not the primary one, was taken for damage.
    #[test]
    fn a_few_ekf_records_of_a_joined_flight_are_graded() {
        let healthy = |log: &mut LogBuilder| {
            for i in 0..20 {
                ekf_row(log, 1, Val::UInt(i * 1_000_000), 0, 0.1, 0);
            }
        };
        for (id, lane) in [(2, 0), (1, 1)] {
            let short = |log: &mut LogBuilder| {
                for i in 0..20 {
                    let time = Val::UInt(i * 1_000_000);
                    battery_row(log, 3, time, 16.4, 10.0);
                    if i % 3 == 0 {
                        ekf_row(log, id, time, 0, 2.0, lane);
                    }
                }
            };
            let reports = in_both_orders([&healthy, &short]);
            let verdicts = reports.map(|report| report.ekf.verdict);
            let [pass, fail] = [Verdict::Pass, Verdict::Fail];
            assert_eq!(verdicts, [pass, fail, fail, fail], "{id}");
        }
    }

    /// The second flight logs two records, then nothing for 18 s, and goes on
    /// where the clock of the first one ended. The two records were taken for
    /// damage, and the rest for the end of the first flight.
    #[test]
    fn an_early_gap_does_not_hide_a_joined_flight() {
        let flight = |id: u8, sv: f64, seconds: &[u64]| {
            let mut log = joined_log();
            for s in seconds {
                ekf_row(&mut log, id, Val::UInt(s * 1_000_000), 0, sv, 0);
            }
            log.finish()
        };
        let xkf = flight(1, 0.1, &(0..20).collect::<Vec<_>>());
        let nkf = flight(
            2,
            2.0,
            &[0, 1].into_iter().chain(19..39).collect::<Vec<_>>(),
        );
        let ekf = |bytes: &[u8]| analyze(bytes, "f.bin", &HealthOptions::default()).ekf;
        assert_eq!(ekf(&xkf).verdict, Verdict::Pass);
        for bytes in [
            nkf.clone(),
            [&xkf[..], &nkf[..]].concat(),
            [&nkf[..], &xkf[..]].concat(),
        ] {
            let report = ekf(&bytes);
            assert_eq!(report.verdict, Verdict::Fail);
            assert_eq!((report.source, report.samples), (Some("NKF4"), 22));
        }
    }

    /// Three records after a gap of 6 s were taken for damage, because the
    /// clock of the second flight starts just after the gap did.
    #[test]
    fn a_gap_before_a_restart_does_not_hide_a_joined_flight() {
        let mut log = joined_log();
        for s in (0..20).chain(25..28) {
            ekf_row(&mut log, 1, Val::UInt(s * 1_000_000), 0, 0.1, 0);
        }
        for s in 20..42 {
            ekf_row(&mut log, 2, Val::UInt(s * 1_000_000), 0, 2.0, 0);
        }
        let ekf = analyze(&log.finish(), "f.bin", &HealthOptions::default()).ekf;
        assert_eq!(ekf.verdict, Verdict::Fail);
        assert_eq!((ekf.source, ekf.samples), (Some("NKF4"), 22));
    }

    /// Any message type that was defined again counted as the start of a
    /// log, so next to a damaged timestamp it split the flight.
    #[test]
    fn a_repeated_definition_does_not_split_a_flight() {
        for damaged in [false, true] {
            let mut log = joined_log();
            for i in 0..20u64 {
                let hit = damaged && i == 10;
                let time = if hit { 0 } else { 1_000_000 + i * 100_000 };
                let volt = 16.4 - i.saturating_sub(15) as f64;
                battery_row(&mut log, 3, Val::UInt(time), volt, 10.0);
                if hit {
                    let columns = "TimeUS,C,SV,SP,SH,SM,FS,TS,SS,PI";
                    log.add_format(1, "XKF4", "QBccccHBHb", columns).unwrap();
                }
            }
            let battery = analyze(&log.finish(), "f.bin", &HealthOptions::default()).battery;
            assert_eq!(battery.verdict, Verdict::Fail, "{battery:?}");
            assert_eq!(battery.samples, 20);
            assert_eq!(battery.consumed_mah, Some(5.3));
        }
    }

    /// Of two flights with the same verdict the EKF3 one was reported, even
    /// if the EKF2 one was further past the limits.
    #[test]
    fn the_worse_ekf_generation_is_reported() {
        for (sv, lanes, source) in [(4.0, 1, "NKF4"), (1.1, 6, "NKF4"), (1.1, 1, "XKF4")] {
            let xkf = |log: &mut LogBuilder| {
                for i in 0..40 {
                    ekf_row(log, 1, Val::UInt(i * 100_000), 0, 1.2, 0);
                }
            };
            let nkf = |log: &mut LogBuilder| {
                for i in 0..40 {
                    let lane = (i / 6 % lanes.min(2)) as i64;
                    ekf_row(log, 2, Val::UInt(i * 100_000), 0, sv, lane);
                }
            };
            for report in &in_both_orders([&xkf, &nkf])[2..] {
                assert_eq!(report.ekf.verdict, Verdict::Fail);
                assert_eq!(report.ekf.source, Some(source), "{sv} {lanes}");
            }
        }
    }

    /// Seven battery records are too few to grade. They were added to the
    /// other flight, which then failed on the voltage of a different pack.
    #[test]
    fn a_few_battery_records_stay_in_their_flight() {
        let flight = |count: u64, volt: f64| {
            move |log: &mut LogBuilder| {
                for i in 0..200 {
                    let time = Val::UInt(i * 100_000);
                    ekf_row(log, 1, time, 0, 0.1, 0);
                    if i % 10 == 0 && i / 10 < count {
                        battery_row(log, 3, time, volt, 10.0);
                    }
                }
            }
        };
        let reports = in_both_orders([&flight(20, 16.4), &flight(7, 12.3)]);
        let verdicts = reports.each_ref().map(|report| report.battery.verdict);
        let [pass, no_data] = [Verdict::Pass, Verdict::NoData];
        assert_eq!(verdicts, [pass, no_data, pass, pass]);
        for report in &reports[2..] {
            assert_eq!(report.battery.samples, 20);
            let note = &report.battery.notes[0];
            assert!(note.contains("holds 2 flights"), "{note}");
            assert!(note.contains("1 not graded"), "{note}");
        }
    }

    /// Doubles past the range of an `f32` were infinite as accelerometer
    /// samples and left out, a pass, and overflowed the `VIBE` RMS.
    #[test]
    fn doubles_past_the_f32_range_are_graded() {
        let mut log = LogBuilder::new();
        log.add_format(1, "IMU", "Qddd", "TimeUS,AccX,AccY,AccZ")
            .unwrap();
        log.add_format(2, "VIBE", "Qddd", "TimeUS,VibeX,VibeY,VibeZ")
            .unwrap();
        for i in 0..4000u64 {
            let x = if i % 2 == 0 { 1e39 } else { -1e39 };
            let row = [x, 0.0, -9.8].map(Val::Float);
            log.add_record(1, &[&[Val::UInt(i * 2500)][..], &row[..]].concat())
                .unwrap();
        }
        let imu_only = log.clone().finish();
        let report = analyze(&imu_only, "f.bin", &HealthOptions::default());
        assert_eq!(report.verdicts.vibration, Verdict::Fail);

        for i in 0..20u64 {
            let row = [1.7e308, 1.0, 1.0].map(Val::Float);
            log.add_record(2, &[&[Val::UInt(i * 100_000)][..], &row[..]].concat())
                .unwrap();
        }
        let report = analyze(&log.finish(), "f.bin", &HealthOptions::default());
        assert_eq!(report.verdicts.vibration, Verdict::Fail);
        let x = report.vibration.vibe[0].x;
        assert!(
            x.mean.is_finite() && x.rms.is_finite() && x.peak.is_finite(),
            "{x:?}"
        );
    }

    #[test]
    fn text_rendering_mentions_the_key_numbers() {
        let report = analyze(
            &flight(4.0, 0.08, 4.15),
            "flight.bin",
            &HealthOptions::default(),
        );
        let text = render_text(&report);
        for needle in [
            "Overall:   PASS",
            "Vibration: PASS",
            "EKF:       PASS",
            "Battery:   PASS",
            "FFT IMU 0: 400.0 Hz sample rate, window 1024 (hann)",
            "x peaks: 40.0 Hz",
            "XKF4 (primary_core, 600 samples)",
            "profile lipo (4 cells, detected)",
            "resistance dV/dI",
        ] {
            assert!(text.contains(needle), "missing {needle:?} in:\n{text}");
        }
    }
}
