//! Decoding tests on synthetic logs: every format character, metadata
//! records, zero-copy guarantees.

use binlog_core::synth::{LogBuilder, Val};
use binlog_core::{ParseStats, Reader, Record, Value, FMT_TYPE};

/// Reads a whole log and returns copies of the records of one message type.
fn collect<'a>(bytes: &'a [u8], name: &str) -> (Vec<Vec<Option<Value<'a>>>>, ParseStats) {
    let mut reader = Reader::new(bytes);
    let mut rows = Vec::new();
    while let Some(record) = reader.next_record() {
        if record.name() == name {
            rows.push(record.values().map(|(_, value)| value).collect());
        }
    }
    (rows, reader.stats())
}

#[test]
fn integer_and_float_types() {
    let mut log = LogBuilder::new();
    log.add_format(1, "NUM", "bBhHiIfdqQMg", "b,B,h,H,i,I,f,d,q,Q,M,g")
        .unwrap();
    log.add_record(
        1,
        &[
            Val::Int(i64::from(i8::MIN)),
            Val::UInt(u64::from(u8::MAX)),
            Val::Int(i64::from(i16::MIN)),
            Val::UInt(u64::from(u16::MAX)),
            Val::Int(i64::from(i32::MIN)),
            Val::UInt(u64::from(u32::MAX)),
            Val::Float(-1.5),
            Val::Float(std::f64::consts::PI),
            Val::Int(i64::MIN),
            Val::UInt(u64::MAX),
            Val::UInt(200),
            Val::Float(0.25),
        ],
    )
    .unwrap();
    log.add_record(
        1,
        &[
            Val::Int(127),
            Val::UInt(0),
            Val::Int(32767),
            Val::UInt(0),
            Val::Int(2_147_483_647),
            Val::UInt(0),
            Val::Float(3.25),
            Val::Float(-0.0),
            Val::Int(i64::MAX),
            Val::UInt(0),
            Val::UInt(5),
            Val::Float(-1024.0),
        ],
    )
    .unwrap();
    let bytes = log.finish();
    assert_eq!(bytes.len(), 89 * 2 + 2 * (3 + 45));

    let (rows, stats) = collect(&bytes, "NUM");
    assert!(stats.is_clean());
    assert_eq!(stats.records_parsed, 4);
    assert_eq!(stats.bytes_parsed, bytes.len() as u64);
    assert_eq!(
        rows[0],
        [
            Some(Value::Int(-128)),
            Some(Value::UInt(255)),
            Some(Value::Int(-32768)),
            Some(Value::UInt(65535)),
            Some(Value::Int(-2_147_483_648)),
            Some(Value::UInt(4_294_967_295)),
            Some(Value::F32(-1.5)),
            Some(Value::F64(std::f64::consts::PI)),
            Some(Value::Int(i64::MIN)),
            Some(Value::UInt(u64::MAX)),
            Some(Value::UInt(200)),
            Some(Value::F32(0.25)),
        ]
    );
    assert_eq!(
        rows[1],
        [
            Some(Value::Int(127)),
            Some(Value::UInt(0)),
            Some(Value::Int(32767)),
            Some(Value::UInt(0)),
            Some(Value::Int(2_147_483_647)),
            Some(Value::UInt(0)),
            Some(Value::F32(3.25)),
            Some(Value::F64(-0.0)),
            Some(Value::Int(i64::MAX)),
            Some(Value::UInt(0)),
            Some(Value::UInt(5)),
            Some(Value::F32(-1024.0)),
        ]
    );
}

#[test]
fn scaled_types_use_physical_units() {
    let mut log = LogBuilder::new();
    log.add_format(2, "SCL", "cCeEL", "c,C,e,E,L").unwrap();
    // Raw integers, to pin the scale factors exactly.
    log.add_record(
        2,
        &[
            Val::Int(-12345),
            Val::UInt(65535),
            Val::Int(-2_147_483_648),
            Val::UInt(4_294_967_295),
            Val::Int(-353_632_610),
        ],
    )
    .unwrap();
    // Physical values, rounded to the stored resolution.
    log.add_record(
        2,
        &[
            Val::Float(12.34),
            Val::Float(0.07),
            Val::Float(-1234.56),
            Val::Float(98765.43),
            Val::Float(149.165_23),
        ],
    )
    .unwrap();
    let bytes = log.finish();
    let (rows, stats) = collect(&bytes, "SCL");
    assert!(stats.is_clean());
    assert_eq!(
        rows[0],
        [
            Some(Value::F64(-123.45)),
            Some(Value::F64(655.35)),
            Some(Value::F64(-21_474_836.48)),
            Some(Value::F64(42_949_672.95)),
            Some(Value::F64(-35.363_261)),
        ]
    );
    assert_eq!(
        rows[1],
        [
            Some(Value::F64(12.34)),
            Some(Value::F64(0.07)),
            Some(Value::F64(-1234.56)),
            Some(Value::F64(98765.43)),
            Some(Value::F64(149.165_23)),
        ]
    );
}

#[test]
fn strings_and_arrays() {
    let mut log = LogBuilder::new();
    log.add_format(3, "STR", "nNZ", "n,N,Z").unwrap();
    log.add_format(4, "ARR", "Qa", "TimeUS,Data").unwrap();
    let long = "x".repeat(80);
    log.add_record(
        3,
        &[
            Val::Str("ab"),
            Val::Str("ArduCopter"),
            Val::Str("hello, world"),
        ],
    )
    .unwrap();
    log.add_record(3, &[Val::Str("abcdef"), Val::Str(""), Val::Str(&long)])
        .unwrap();
    log.add_record(
        3,
        &[
            Val::Bytes(b"\xff\xfe"),
            Val::Bytes(b"caf\xe9"),
            Val::Str("ok\0hidden"),
        ],
    )
    .unwrap();
    let ramp: Vec<i16> = (0..32).map(|i| i * 1000 - 16000).collect();
    log.add_record(4, &[Val::UInt(42), Val::Array(&ramp)])
        .unwrap();
    log.add_record(4, &[Val::UInt(43), Val::Array(&[7, -7])])
        .unwrap();
    let bytes = log.finish();

    let (rows, stats) = collect(&bytes, "STR");
    assert!(stats.is_clean());
    assert_eq!(
        rows[0],
        [
            Some(Value::Str("ab")),
            Some(Value::Str("ArduCopter")),
            Some(Value::Str("hello, world")),
        ]
    );
    // Strings that fill the field have no terminator.
    assert_eq!(rows[1][0], Some(Value::Str("abcd")));
    assert_eq!(rows[1][1], Some(Value::Str("")));
    assert_eq!(rows[1][2], Some(Value::Str(&long[..64])));
    // Invalid UTF-8 is handed out as bytes, text stops at the first NUL.
    assert_eq!(rows[2][0], Some(Value::Bytes(b"\xff\xfe")));
    assert_eq!(rows[2][1], Some(Value::Bytes(b"caf\xe9")));
    assert_eq!(rows[2][2], Some(Value::Str("ok")));

    let (rows, _) = collect(&bytes, "ARR");
    let Some(Value::I16Array(array)) = rows[0][1] else {
        panic!("expected an array");
    };
    assert_eq!(array.len(), 32);
    assert!(!array.is_empty());
    assert_eq!(array.iter().collect::<Vec<_>>(), ramp);
    assert_eq!(array.get(0), Some(-16000));
    assert_eq!(array.get(31), Some(15000));
    assert_eq!(array.get(32), None);
    assert_eq!(array.as_bytes().len(), 64);
    let Some(Value::I16Array(array)) = rows[1][1] else {
        panic!("expected an array");
    };
    assert_eq!(array.iter().take(3).collect::<Vec<_>>(), [7, -7, 0]);
}

#[test]
fn typed_accessors_by_index_and_name() {
    let mut log = LogBuilder::new();
    log.add_format(5, "BAT", "QBfcNa", "TimeUS,Inst,Volt,Temp,Label,Cells")
        .unwrap();
    log.add_record(
        5,
        &[
            Val::UInt(123_456_789),
            Val::UInt(1),
            Val::Float(16.5),
            Val::Float(31.25),
            Val::Str("main"),
            Val::Array(&[4100, 4090]),
        ],
    )
    .unwrap();
    let bytes = log.finish();
    let mut reader = Reader::new(&bytes);
    let mut checked = false;
    while let Some(record) = reader.next_record() {
        if record.type_id() != 5 {
            continue;
        }
        let format = record.format();
        let volt = format.field_index("Volt").unwrap();
        assert_eq!(record.u64(0), Some(123_456_789));
        assert_eq!(record.i64(0), Some(123_456_789));
        assert_eq!(record.f64(0), Some(123_456_789.0));
        assert_eq!(record.f64(volt), Some(16.5));
        assert_eq!(record.u64(volt), None);
        assert_eq!(record.f64(3), Some(31.25));
        assert_eq!(record.str(4), Some("main"));
        assert_eq!(record.bytes(4), Some(&b"main"[..]));
        assert_eq!(record.f64(4), None);
        assert_eq!(record.str(0), None);
        assert_eq!(record.i16_array(5).unwrap().get(1), Some(4090));
        assert!(record.i16_array(0).is_none());
        assert_eq!(record.get("Inst"), Some(Value::UInt(1)));
        assert_eq!(record.get("Nope"), None);
        assert_eq!(record.value(6), None);
        assert_eq!(record.len(), 6);
        assert_eq!(record.payload().len(), format.payload_len());
        assert_eq!(record.offset(), 89 * 2);
        assert_eq!(format.name(), "BAT");
        assert_eq!(format.format(), "QBfcNa");
        assert_eq!(format.columns(), "TimeUS,Inst,Volt,Temp,Label,Cells");
        let names: Vec<_> = record.values().map(|(field, _)| field.name()).collect();
        assert_eq!(names, ["TimeUS", "Inst", "Volt", "Temp", "Label", "Cells"]);
        checked = true;
    }
    assert!(checked);
}

#[test]
fn fmt_records_are_handed_out() {
    let mut log = LogBuilder::new();
    log.add_format(9, "GPS", "QBL", "TimeUS,Status,Lat")
        .unwrap();
    let bytes = log.finish();
    let mut reader = Reader::new(&bytes);
    let mut seen = Vec::new();
    while let Some(record) = reader.next_record() {
        assert_eq!(record.type_id(), FMT_TYPE);
        assert_eq!(record.name(), "FMT");
        seen.push((
            record.u64(0).unwrap(),
            record.u64(1).unwrap(),
            record.str(2).unwrap(),
            record.str(3).unwrap(),
            record.str(4).unwrap(),
        ));
    }
    assert_eq!(
        seen,
        [
            (128, 89, "FMT", "BBnNZ", "Type,Length,Name,Format,Columns"),
            (9, 16, "GPS", "QBL", "TimeUS,Status,Lat"),
        ]
    );
    assert_eq!(reader.format_by_name("GPS").unwrap().type_id(), 9);
    assert!(reader.format_by_name("IMU").is_none());
    assert!(reader.format(10).is_none());
    let names: Vec<_> = reader.formats().map(|f| f.name()).collect();
    assert_eq!(names, ["GPS", "FMT"]);
}

#[test]
fn unit_and_multiplier_metadata() {
    let mut log = LogBuilder::new();
    log.add_format(10, "UNIT", "QbZ", "TimeUS,Id,Label")
        .unwrap();
    log.add_format(11, "FMTU", "QBNN", "TimeUS,FmtType,UnitIds,MultIds")
        .unwrap();
    log.add_format(12, "MULT", "Qbd", "TimeUS,Id,Mult").unwrap();
    log.add_format(20, "BAT", "QBfc", "TimeUS,Inst,Volt,Temp")
        .unwrap();
    for (id, label) in [
        ('s', "s"),
        ('v', "V"),
        ('O', "degC"),
        ('#', "instance"),
        ('-', ""),
    ] {
        log.add_record(10, &[Val::UInt(1), Val::Int(id as i64), Val::Str(label)])
            .unwrap();
    }
    for (id, mult) in [('F', 1e-6), ('0', 1.0), ('-', 0.0), ('?', 1.0)] {
        log.add_record(12, &[Val::UInt(1), Val::Int(id as i64), Val::Float(mult)])
            .unwrap();
    }
    log.add_record(
        11,
        &[
            Val::UInt(1),
            Val::UInt(20),
            Val::Str("s#vO"),
            Val::Str("F-0?"),
        ],
    )
    .unwrap();
    // An FMTU for a message type that was never defined is ignored.
    log.add_record(
        11,
        &[Val::UInt(1), Val::UInt(99), Val::Str("s"), Val::Str("F")],
    )
    .unwrap();
    let bytes = log.finish();

    let mut reader = Reader::new(&bytes);
    let mut names = Vec::new();
    while let Some(record) = reader.next_record() {
        names.push(record.name().to_owned());
    }
    assert!(reader.stats().is_clean());
    assert_eq!(names.iter().filter(|n| *n == "UNIT").count(), 5);
    assert_eq!(names.iter().filter(|n| *n == "MULT").count(), 4);
    assert_eq!(names.iter().filter(|n| *n == "FMTU").count(), 2);

    assert_eq!(reader.unit_label('v'), Some("V"));
    assert_eq!(reader.unit_label('O'), Some("degC"));
    assert_eq!(reader.unit_label('Z'), None);
    assert_eq!(reader.unit_label('\u{20ac}'), None);
    assert_eq!(reader.multiplier('F'), Some(1e-6));
    assert_eq!(reader.multiplier('Z'), None);
    assert_eq!(reader.units().count(), 5);
    assert_eq!(reader.multipliers().count(), 4);

    assert_eq!(
        reader.field_metadata(20, "Volt"),
        Some((Some("V"), Some(1.0)))
    );
    assert_eq!(reader.field_metadata(20, "Missing"), None);
    let bat = reader.format(20).unwrap();
    assert_eq!(bat.unit_ids(), Some("s#vO"));
    assert_eq!(bat.mult_ids(), Some("F-0?"));
    assert_eq!(reader.field_unit(bat, 0), Some("s"));
    assert_eq!(reader.field_unit(bat, 1), Some("instance"));
    assert_eq!(reader.field_unit(bat, 2), Some("V"));
    assert_eq!(reader.field_unit(bat, 3), Some("degC"));
    assert_eq!(reader.field_unit(bat, 4), None);
    assert_eq!(reader.field_multiplier(bat, 0), Some(1e-6));
    assert_eq!(reader.field_multiplier(bat, 2), Some(1.0));
    assert_eq!(reader.field_multiplier(bat, 9), None);

    let unit = reader.format(10).unwrap();
    assert_eq!(unit.unit_ids(), None);
    assert_eq!(reader.field_unit(unit, 0), None);
}

#[test]
fn records_borrow_from_the_input_buffer() {
    let mut log = LogBuilder::new();
    log.add_format(30, "PARM", "QNf", "TimeUS,Name,Value")
        .unwrap();
    for (i, name) in ["ACRO_RP_RATE", "BATT_MONITOR", "LOG_BITMASK"]
        .iter()
        .enumerate()
    {
        log.add_record(
            30,
            &[Val::UInt(i as u64), Val::Str(name), Val::Float(i as f64)],
        )
        .unwrap();
    }
    let bytes = log.finish();
    let range = bytes.as_ptr_range();

    // Strings and payloads outlive the record and the reader: they point
    // into `bytes`, nothing was copied.
    let mut names: Vec<&str> = Vec::new();
    let mut payloads: Vec<&[u8]> = Vec::new();
    {
        let mut reader = Reader::new(&bytes);
        while let Some(record) = reader.next_record() {
            if record.name() == "PARM" {
                names.push(record.str(1).unwrap());
                payloads.push(record.payload());
            }
        }
    }
    assert_eq!(names, ["ACRO_RP_RATE", "BATT_MONITOR", "LOG_BITMASK"]);
    for name in &names {
        assert!(range.contains(&name.as_ptr()));
    }
    for payload in &payloads {
        assert!(range.contains(&payload.as_ptr()));
        assert_eq!(payload.len(), 8 + 16 + 4);
    }
}

#[test]
fn raw_field_keeps_binary_data() {
    let mut log = LogBuilder::new();
    log.add_format(20, "FILE", "NIBZ", "FileName,Offset,Length,Data")
        .unwrap();
    let chunk = b"ab\0\0cd\xff\0e";
    log.add_record(
        20,
        &[
            Val::Str("@SYS/x.bin"),
            Val::UInt(128),
            Val::UInt(9),
            Val::Bytes(chunk),
        ],
    )
    .unwrap();
    let bytes = log.finish();
    let mut reader = Reader::new(&bytes);
    let mut seen = 0;
    while let Some(record) = reader.next_record() {
        if record.name() != "FILE" {
            continue;
        }
        seen += 1;
        // The string view stops at the first NUL byte, as pymavlink's does.
        assert_eq!(record.str(3), Some("ab"));
        // The raw view is the whole field.
        let raw = record.raw_field(3).unwrap();
        assert_eq!(raw.len(), 64);
        let length = record.u64(2).unwrap() as usize;
        assert_eq!(&raw[..length], chunk);
        assert!(raw[length..].iter().all(|b| *b == 0));
        // It works for every field type and stays inside the payload.
        assert_eq!(record.raw_field(0).unwrap().len(), 16);
        assert_eq!(record.raw_field(1), Some(&128u32.to_le_bytes()[..]));
        assert_eq!(record.raw_field(2), Some(&[9u8][..]));
        assert_eq!(record.raw_field(4), None);
        // Zero-copy: the slice points into the log buffer.
        let start = raw.as_ptr() as usize - bytes.as_ptr() as usize;
        assert_eq!(&bytes[start..start + 64], raw);
    }
    assert_eq!(seen, 1);
}

#[test]
fn for_each_visits_every_record() {
    let mut log = LogBuilder::new();
    log.add_format(40, "EV", "QB", "TimeUS,Id").unwrap();
    for id in 0..25u64 {
        log.add_record(40, &[Val::UInt(id * 1000), Val::UInt(id)])
            .unwrap();
    }
    let bytes = log.finish();
    let mut reader = Reader::new(&bytes);
    assert_eq!(reader.position(), 0);
    assert_eq!(reader.data().len(), bytes.len());
    let mut sum = 0;
    let stats = reader.for_each(|record: &Record| {
        if record.name() == "EV" {
            sum += record.u64(1).unwrap();
        }
    });
    assert_eq!(sum, (0..25).sum::<u64>());
    assert_eq!(stats.records_parsed, 27);
    assert_eq!(reader.position(), bytes.len());
    assert_eq!(stats, reader.stats());
}

#[test]
fn redefinition_after_damage_preserves_decoded_values() {
    let mut log = LogBuilder::new();
    log.add_format(7, "OLD", "aq", "Axis,Count").unwrap();
    log.add_record(7, &[Val::Array(&[-32768, 32767]), Val::Int(i64::MIN)])
        .unwrap();
    log.raw(&[1, 2, 3, 4]);
    log.add_format(7, "NEW", "Eg", "Scale,Half").unwrap();
    log.add_record(7, &[Val::UInt(u32::MAX.into()), Val::Float(-2.0)])
        .unwrap();
    let bytes = log.finish();
    let mut reader = Reader::new(&bytes);
    let mut seen = Vec::new();
    while let Some(r) = reader.next_record() {
        if r.type_id() == 7 {
            seen.push((
                r.format().serial(),
                r.value(0).unwrap(),
                r.value(1).unwrap(),
            ));
        }
    }
    assert_eq!(reader.stats().resync_bytes_skipped, 4);
    let [(first, Value::I16Array(axis), Value::Int(i64::MIN)), (second, Value::F64(scale), Value::F32(-2.0))] =
        seen.as_slice()
    else {
        panic!("{seen:?}")
    };
    assert_ne!(first, second);
    assert_eq!((axis.get(0), axis.get(1)), (Some(-32768), Some(32767)));
    assert!((scale - 42949672.95).abs() < 1e-8);
}
