//! Property tests on verdicts: a failure that is in the log is reported,
//! whatever else is in it.
//!
//! `properties.rs` checks that damage never breaks a command. These tests
//! check that it never turns a bad flight into a good one. Each case writes a
//! healthy synthetic flight, plants one fault, and then damages the log in a
//! way that leaves the records of the fault readable: junk between records,
//! records full of NaN, a bad timestamp on the fault itself, a cut after the
//! fault, or a second flight joined on with its clock starting again. Two
//! joined flights of different aircraft setups and log rates grade as the
//! worse of the two.

use binlog_cli::health::{self, HealthOptions, HealthReport};
use binlog_cli::Verdict;
use binlog_core::synth::{LogBuilder, Val};
use proptest::collection::vec;
use proptest::prelude::*;
use proptest::sample::Index;

const MSG: u8 = 20;
const ERR: u8 = 23;
const EV: u8 = 24;
const IMU: u8 = 25;
const VIBE: u8 = 26;
const XKF4: u8 = 27;
const BAT: u8 = 28;
const MAG: u8 = 29;
const RCOU: u8 = 30;
const CURR: u8 = 31;
const NKF4: u8 = 32;

const LAYOUTS: [(u8, &str, &str, &str); 11] = [
    (MSG, "MSG", "QZ", "TimeUS,Message"),
    (ERR, "ERR", "QBB", "TimeUS,Subsys,ECode"),
    (EV, "EV", "QB", "TimeUS,Id"),
    (
        IMU,
        "IMU",
        "QBffffff",
        "TimeUS,I,GyrX,GyrY,GyrZ,AccX,AccY,AccZ",
    ),
    (VIBE, "VIBE", "QBfffI", "TimeUS,IMU,VibeX,VibeY,VibeZ,Clip"),
    (
        XKF4,
        "XKF4",
        "QBccccHBIb",
        "TimeUS,C,SV,SP,SH,SM,FS,TS,SS,PI",
    ),
    (BAT, "BAT", "QBfff", "TimeUS,Inst,Volt,Curr,CurrTot"),
    (MAG, "MAG", "QBhhh", "TimeUS,I,MagX,MagY,MagZ"),
    (RCOU, "RCOU", "QHHHH", "TimeUS,C1,C2,C3,C4"),
    (CURR, "CURR", "QBfff", "TimeUS,Inst,Volt,Curr,CurrTot"),
    (
        NKF4,
        "NKF4",
        "QBccccHBIb",
        "TimeUS,C,SV,SP,SH,SM,FS,TS,SS,PI",
    ),
];

/// `cases` runs per property, or `PROPTEST_CASES` if that is set.
fn config(cases: u32) -> ProptestConfig {
    let cases = std::env::var("PROPTEST_CASES")
        .ok()
        .and_then(|text| text.parse().ok())
        .unwrap_or(cases);
    ProptestConfig {
        cases,
        failure_persistence: None,
        ..ProptestConfig::default()
    }
}

/// Ticks of the 10 Hz streams in one flight; `IMU` runs at 100 Hz.
const TICKS: usize = 80;

/// One fault, at a tick of the flight.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Fault {
    VibeLevel,
    Clipping,
    EkfRatio,
    EkfStatus,
    LowCell,
    VoltageDip,
    Crash,
    EmergencyStop,
    Saturation,
}

const FAULTS: [Fault; 9] = [
    Fault::VibeLevel,
    Fault::Clipping,
    Fault::EkfRatio,
    Fault::EkfStatus,
    Fault::LowCell,
    Fault::VoltageDip,
    Fault::Crash,
    Fault::EmergencyStop,
    Fault::Saturation,
];

impl Fault {
    /// The check that has to see the fault, and the verdict it has to give.
    fn graded(self, report: &HealthReport) -> (Verdict, Verdict) {
        let verdicts = &report.verdicts;
        match self {
            Self::VibeLevel | Self::Clipping => (verdicts.vibration, Verdict::Fail),
            Self::EkfRatio | Self::EkfStatus => (verdicts.ekf, Verdict::Fail),
            Self::LowCell => (verdicts.battery, Verdict::Fail),
            Self::VoltageDip => (report.triage.voltage_dips, Verdict::Fail),
            Self::Crash | Self::EmergencyStop => (report.triage.timeline, Verdict::Fail),
            Self::Saturation => (report.triage.saturation, Verdict::Warn),
        }
    }
}

/// What the records that carry the fault look like otherwise.
#[derive(Debug, Clone, Copy)]
struct Carrier {
    /// The other float columns of the record are NaN.
    nan_beside: bool,
    /// The time of the record instead of the real one.
    time_us: Option<u64>,
}

const PLAIN: Carrier = Carrier {
    nan_beside: false,
    time_us: None,
};

/// What differs between two healthy flights.
#[derive(Debug, Clone, Copy)]
struct Setup {
    /// Boot time of the first record.
    start_us: u64,
    /// Time from tick to tick.
    tick_us: u64,
    /// `IMU` and `VIBE`, the EKF, the battery and the compass are logged on
    /// every tick, or on one in so many.
    every: [usize; 4],
    /// The EKF generations in the log: `XKF4`, `NKF4` or both.
    ekf: &'static [u8],
    /// EKF cores in the log, and the one that is primary.
    cores: u64,
    primary: u64,
    /// The battery message: `BAT`, or `CURR` as in old logs.
    battery: u8,
    /// Resting voltage of the pack.
    rest_v: f64,
    /// Idle at the start instead of flying from the first record.
    idle: bool,
    /// Change of the X field between low and high current. The field has 200
    /// to 202 there, so 100 is interference.
    field_swing: i64,
}

const HOVER: Setup = Setup {
    start_us: 1_000_000,
    tick_us: 100_000,
    every: [1; 4],
    ekf: &[XKF4],
    cores: 1,
    primary: 0,
    battery: BAT,
    rest_v: 16.6,
    idle: false,
    field_swing: 0,
};

fn setups() -> impl Strategy<Value = Setup> {
    let pace = (
        // Every flight lasts at least 8 s, so the clock of the second steps
        // back.
        0u64..5_000_000,
        proptest::sample::select(vec![100_000, 500_000, 2_000_000]),
        proptest::array::uniform4(proptest::sample::select(vec![1, 1, 3, 12])),
    );
    let ekf = (
        proptest::sample::select(vec![&[XKF4][..], &[NKF4], &[XKF4, NKF4]]),
        1u64..=3,
        any::<Index>(),
    );
    let load = (
        any::<bool>(),
        proptest::sample::select(vec![15.6, 16.0, 16.6]),
        any::<bool>(),
        proptest::sample::select(vec![0, 100, -100]),
    );
    (pace, ekf, load).prop_map(|(pace, ekf, load)| Setup {
        start_us: pace.0,
        tick_us: pace.1,
        every: pace.2,
        ekf: ekf.0,
        cores: ekf.1,
        primary: ekf.2.index(ekf.1 as usize) as u64,
        battery: if load.0 { CURR } else { BAT },
        rest_v: load.1,
        idle: load.2,
        field_swing: load.3,
    })
}

/// A log and the offsets at which its records start, end included.
struct Flight {
    bytes: Vec<u8>,
    boundaries: Vec<usize>,
    /// Where the last record of the fault ends.
    fault_end: usize,
}

/// A healthy 8 s copter hover, with `fault` planted at a tick. With
/// `nan_ticks`, records whose floats are all NaN sit next to the good ones.
fn flight(fault: Option<(Fault, usize, Carrier)>, nan_ticks: &[usize]) -> Flight {
    flight_of(HOVER, fault, nan_ticks)
}

fn flight_of(setup: Setup, fault: Option<(Fault, usize, Carrier)>, nan_ticks: &[usize]) -> Flight {
    let mut log = LogBuilder::new();
    for (id, name, format, columns) in LAYOUTS {
        log.add_format(id, name, format, columns).unwrap();
    }
    let mut boundaries = Vec::new();
    let mut fault_end = 0;
    let mut add = |log: &mut LogBuilder, id: u8, values: &[Val<'_>]| {
        boundaries.push(log.len());
        log.add_record(id, values).unwrap();
    };
    let (u, i, f) = (Val::UInt, Val::Int, Val::Float);
    add(
        &mut log,
        MSG,
        &[u(setup.start_us), Val::Str("ArduCopter V4.6.0 (abcdef12)")],
    );
    for tick in 0..TICKS {
        let time = setup.start_us + tick as u64 * setup.tick_us;
        let [imu, ekf, battery, compass] = setup.every.map(|every| tick % every == 0);
        let here = |kind: Fault, ticks: usize| {
            fault
                .filter(|(which, at, _)| *which == kind && (*at..at + ticks).contains(&tick))
                .map(|(_, _, carrier)| carrier)
        };
        // The time and the other floats of a record that may carry a fault.
        let stamp = |carrier: Option<Carrier>| u(carrier.and_then(|c| c.time_us).unwrap_or(time));
        let beside = |carrier: Option<Carrier>, value: f64| match carrier {
            Some(c) if c.nan_beside => f(f64::NAN),
            _ => f(value),
        };

        for step in 0..if imu { 10u64 } else { 0 } {
            let t = (tick as u64 * 10 + step) as f64 / 100.0;
            let shake = 0.3 * (std::f64::consts::TAU * 20.0 * t).sin();
            let mut row = vec![u(time + step * setup.tick_us / 10), u(0)];
            row.extend([0.0, 0.0, 0.0, shake, shake, shake - 9.81].map(f));
            add(&mut log, IMU, &row);
        }

        let level = here(Fault::VibeLevel, 1);
        let clip = here(Fault::Clipping, TICKS);
        let carrier = level.or(clip);
        let row = [
            stamp(carrier),
            u(0),
            f(if level.is_some() { 75.0 } else { 2.0 }),
            beside(carrier, 2.0),
            beside(carrier, 3.0),
            u(if clip.is_some() { 150 } else { 0 }),
        ];
        if imu {
            add(&mut log, VIBE, &row);
        }

        let ratio = here(Fault::EkfRatio, 1);
        let status = here(Fault::EkfStatus, 1);
        let ids = if ekf { setup.ekf } else { &[] };
        for (id, core) in ids
            .iter()
            .flat_map(|id| (0..setup.cores).map(move |core| (*id, core)))
        {
            // The other cores do badly, which must not be graded.
            let primary = core == setup.primary;
            add(
                &mut log,
                id,
                &[
                    stamp(ratio.or(status)),
                    u(core),
                    i(if primary { 10 } else { 300 }),
                    i(if ratio.is_some() { 140 } else { 10 }),
                    i(10),
                    i(10),
                    u(u64::from(status.is_some())),
                    u(0),
                    u(831),
                    i(setup.primary as i64),
                ],
            );
        }

        // A 4S pack with 20 mOhm, stepping between 2 A and 22 A.
        let high = (tick / 10) % 2 == 1;
        let amps = match (setup.idle && tick < 10, high) {
            (true, _) => 0.4,
            (_, false) => 2.0,
            (_, true) => 22.0,
        };
        let low = here(Fault::LowCell, 5);
        let dip = here(Fault::VoltageDip, 1);
        let volts = match (low, dip) {
            (Some(_), _) => 12.8,
            (_, Some(_)) => 12.4,
            _ => setup.rest_v - 0.02 * amps,
        };
        let carrier = low.or(dip);
        let row = [
            stamp(carrier),
            u(0),
            f(volts),
            beside(carrier, amps),
            beside(carrier, tick as f64),
        ];
        if battery {
            add(&mut log, setup.battery, &row);
        }

        let wobble = (tick % 3) as i64 + i64::from(high) * setup.field_swing;
        if compass {
            add(
                &mut log,
                MAG,
                &[u(time), u(0), i(200 + wobble), i(50), i(-400)],
            );
        }

        let ceiling = here(Fault::Saturation, 1);
        add(
            &mut log,
            RCOU,
            &[
                stamp(ceiling),
                u(if ceiling.is_some() { 1980 } else { 1500 }),
                u(1510),
                u(1490),
                u(1500),
            ],
        );

        if let Some(c) = here(Fault::Crash, 1) {
            add(&mut log, ERR, &[stamp(Some(c)), u(12), u(1)]);
        }
        if let Some(c) = here(Fault::EmergencyStop, 1) {
            add(&mut log, EV, &[stamp(Some(c)), u(54)]);
        }
        if fault
            .is_some_and(|(which, at, _)| tick == at + if which == Fault::LowCell { 4 } else { 0 })
        {
            fault_end = log.len();
        }

        if nan_ticks.contains(&tick) {
            let nan = f(f64::NAN);
            add(&mut log, VIBE, &[u(time), u(0), nan, nan, nan, u(0)]);
            add(&mut log, setup.battery, &[u(time), u(0), nan, nan, nan]);
            let mut row = vec![u(time), u(0)];
            row.extend([f64::NAN; 6].map(f));
            add(&mut log, IMU, &row);
        }
    }
    boundaries.push(log.len());
    Flight {
        bytes: log.finish(),
        boundaries,
        fault_end,
    }
}

fn check(bytes: &[u8]) -> HealthReport {
    health::analyze(bytes, "flight.bin", &HealthOptions::default())
}

/// The report without the parts that describe the file itself.
fn findings(report: &HealthReport) -> serde_json::Value {
    let mut json = serde_json::to_value(report).expect("health serialises");
    let object = json.as_object_mut().expect("the report is an object");
    object.remove("file");
    object.remove("parse");
    json
}

fn assert_seen(fault: Fault, bytes: &[u8]) -> Result<(), TestCaseError> {
    let report = check(bytes);
    let (verdict, expected) = fault.graded(&report);
    prop_assert!(
        verdict >= expected && report.combined >= expected,
        "{fault:?} graded {verdict:?}, combined {:?}",
        report.combined
    );
    Ok(())
}

/// No fault, or one at any tick.
fn planted() -> impl Strategy<Value = Option<(Fault, usize, Carrier)>> {
    let fault = (proptest::sample::select(FAULTS.to_vec()), 1..TICKS - 5);
    proptest::option::of(fault.prop_map(|(fault, tick)| (fault, tick, PLAIN)))
}

/// Bytes without a sync marker, for a record boundary.
fn junk() -> impl Strategy<Value = Vec<(Index, Vec<u8>)>> {
    vec((any::<Index>(), vec(0u8..0x80, 1..64)), 1..6)
}

fn insert_junk(flight: &Flight, junk: &[(Index, Vec<u8>)]) -> Vec<u8> {
    let mut spots: Vec<(usize, &[u8])> = junk
        .iter()
        .map(|(at, bytes)| (at.index(flight.boundaries.len()), &bytes[..]))
        .collect();
    spots.sort_by_key(|spot| spot.0);
    // After junk the reader only trusts a record that another one follows,
    // so a record alone between two runs of junk is skipped with them.
    spots.dedup_by(|next, kept| next.0 - kept.0 < 2);
    let mut bytes = flight.bytes.clone();
    for (index, extra) in spots.into_iter().rev() {
        let at = flight.boundaries[index];
        bytes.splice(at..at, extra.iter().copied());
    }
    bytes
}

/// Without this, every property below could hold for the wrong reason.
#[test]
fn the_healthy_flight_passes_every_check() {
    let report = check(&flight(None, &[]).bytes);
    let triage = &report.triage;
    for verdict in [
        report.verdicts.vibration,
        report.verdicts.ekf,
        report.verdicts.battery,
        triage.compass,
        triage.timeline,
        triage.voltage_dips,
        triage.saturation,
        report.combined,
    ] {
        assert_eq!(verdict, Verdict::Pass, "{}", health::render_text(&report));
    }
}

proptest! {
    #![proptest_config(config(48))]

    #[test]
    fn a_fault_survives_nan_neighbours_and_bad_timestamps(
        fault in proptest::sample::select(FAULTS.to_vec()),
        tick in 1usize..TICKS - 5,
        nan_beside in any::<bool>(),
        time_us in prop_oneof![
            2 => Just(None),
            1 => Just(Some(0)),
            1 => Just(Some(u64::MAX)),
            1 => any::<u64>().prop_map(Some),
        ],
        nan_ticks in vec(0..TICKS, 0..20),
    ) {
        let carrier = Carrier { nan_beside, time_us };
        assert_seen(fault, &flight(Some((fault, tick, carrier)), &nan_ticks).bytes)?;
    }

    #[test]
    fn a_fault_survives_a_later_cut_and_a_joined_flight(
        fault in proptest::sample::select(FAULTS.to_vec()),
        tick in 1usize..TICKS - 5,
        cut in any::<Index>(),
        fault_first in any::<bool>(),
    ) {
        let bad = flight(Some((fault, tick, PLAIN)), &[]);
        let cut = bad.fault_end + cut.index(bad.bytes.len() - bad.fault_end + 1);
        // The battery check needs ten samples before it grades anything.
        if fault != Fault::LowCell || tick >= 10 {
            assert_seen(fault, &bad.bytes[..cut])?;
        }
        // Two flights in one file: the clock of the second starts again.
        let good = flight(None, &[]);
        let joined = if fault_first {
            [&bad.bytes[..], &good.bytes[..]].concat()
        } else {
            [&good.bytes[..], &bad.bytes[..]].concat()
        };
        assert_seen(fault, &joined)?;
    }

    #[test]
    fn joined_flights_grade_as_the_worse_of_the_two(
        setups in (setups(), setups()),
        faults in (planted(), planted()),
    ) {
        let first = flight_of(setups.0, faults.0, &[]).bytes;
        let second = flight_of(setups.1, faults.1, &[]).bytes;
        let grades = |bytes: &[u8]| {
            let report = check(bytes);
            let (core, triage) = (report.verdicts, &report.triage);
            [
                ("vibration", core.vibration),
                ("ekf", core.ekf),
                ("battery", core.battery),
                ("compass", triage.compass),
                ("timeline", triage.timeline),
                ("voltage_dips", triage.voltage_dips),
                ("saturation", triage.saturation),
            ]
        };
        let worse = grades(&first).into_iter().zip(grades(&second)).map(|(a, b)| (a.0, a.1.max(b.1)));
        let joined = grades(&[&first[..], &second[..]].concat());
        prop_assert_eq!(joined.to_vec(), worse.collect::<Vec<_>>());
    }

    #[test]
    fn junk_between_records_changes_no_finding(
        fault in proptest::option::of(proptest::sample::select(FAULTS.to_vec())),
        tick in 1usize..TICKS - 5,
        junk in junk(),
    ) {
        let clean = flight(fault.map(|fault| (fault, tick, PLAIN)), &[]);
        let dirty = check(&insert_junk(&clean, &junk));
        prop_assert!(dirty.parse.resync_bytes_skipped > 0);
        prop_assert_eq!(findings(&dirty), findings(&check(&clean.bytes)));
    }
}
