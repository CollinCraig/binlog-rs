//! Damage recovery: truncated tails, corrupted headers, garbage, unknown
//! message types, malformed FMT records and randomised fuzzing. None of
//! these may panic, and the byte accounting has to add up every time.

use binlog_core::synth::{LogBuilder, Val};
use binlog_core::{FormatDef, ParseStats, Reader, FMT_TYPE, HEAD1, HEAD2};

const IMU: u8 = 21;
const BAT: u8 = 22;
const MSG: u8 = 23;
const IMU_LEN: usize = 3 + 8 + 12;
const BAT_LEN: usize = 3 + 8 + 1 + 4 + 2;

/// Reads everything, decodes every field and checks the accounting.
fn drain(bytes: &[u8]) -> (ParseStats, Vec<String>) {
    let mut reader = Reader::new(bytes);
    let mut names = Vec::new();
    let mut last_offset = None;
    while let Some(record) = reader.next_record() {
        for (field, value) in record.values() {
            assert!(value.is_some(), "field {} did not decode", field.name());
        }
        assert_eq!(record.payload().len(), record.format().payload_len());
        assert!(last_offset < Some(record.offset()), "offsets must increase");
        last_offset = Some(record.offset());
        assert_eq!(bytes[record.offset()], HEAD1);
        assert_eq!(bytes[record.offset() + 1], HEAD2);
        assert_eq!(bytes[record.offset() + 2], record.type_id());
        names.push(record.name().to_owned());
    }
    assert!(reader.next_record().is_none(), "the end is sticky");
    let stats = reader.stats();
    assert_eq!(stats.bytes_total, bytes.len() as u64);
    assert_eq!(
        stats.bytes_total,
        stats.bytes_parsed + stats.resync_bytes_skipped + stats.truncated_tail_bytes,
        "byte accounting: {stats:?}"
    );
    assert_eq!(stats.records_parsed, names.len() as u64);
    assert_eq!(reader.position(), bytes.len());
    (stats, names)
}

/// Three formats, then `rounds` groups of (IMU, IMU, BAT).
fn sample_log(rounds: u64) -> (Vec<u8>, Vec<usize>) {
    let mut log = LogBuilder::new();
    let mut boundaries = vec![0];
    let mut mark = |log: &LogBuilder| boundaries.push(log.len());
    mark(&log);
    log.add_format(IMU, "IMU", "Qfff", "TimeUS,AccX,AccY,AccZ")
        .unwrap();
    mark(&log);
    log.add_format(BAT, "BAT", "QBfc", "TimeUS,Inst,Volt,Temp")
        .unwrap();
    mark(&log);
    log.add_format(MSG, "MSG", "QZ", "TimeUS,Message").unwrap();
    mark(&log);
    for i in 0..rounds {
        let t = i * 2500;
        for k in 0..2 {
            let acc = i as f64 * 0.01 + k as f64;
            log.add_record(
                IMU,
                &[
                    Val::UInt(t + k),
                    Val::Float(acc),
                    Val::Float(-acc),
                    Val::Float(-9.81),
                ],
            )
            .unwrap();
            mark(&log);
        }
        log.add_record(
            BAT,
            &[
                Val::UInt(t),
                Val::UInt(0),
                Val::Float(16.8 - i as f64 * 0.01),
                Val::Float(25.5),
            ],
        )
        .unwrap();
        mark(&log);
    }
    (log.finish(), boundaries)
}

/// Small deterministic generator (xorshift64*), so failures reproduce.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    fn below(&mut self, n: usize) -> usize {
        (self.next() % n.max(1) as u64) as usize
    }

    fn byte(&mut self) -> u8 {
        (self.next() >> 32) as u8
    }
}

#[test]
fn clean_log_has_clean_stats() {
    let (bytes, boundaries) = sample_log(20);
    let (stats, names) = drain(&bytes);
    assert!(stats.is_clean());
    assert_eq!(names.len(), boundaries.len() - 1);
    assert_eq!(names.iter().filter(|n| *n == "IMU").count(), 40);
    assert_eq!(names.iter().filter(|n| *n == "BAT").count(), 20);
    assert_eq!(names.iter().filter(|n| *n == "FMT").count(), 4);
}

#[test]
fn truncation_at_every_byte() {
    let (bytes, boundaries) = sample_log(6);
    for cut in 0..=bytes.len() {
        let (stats, names) = drain(&bytes[..cut]);
        let complete = boundaries.iter().filter(|&&b| b <= cut).count() - 1;
        let last = boundaries[complete];
        assert_eq!(names.len(), complete, "cut at {cut}");
        assert_eq!(stats.bytes_parsed, last as u64, "cut at {cut}");
        assert_eq!(
            stats.truncated_tail_bytes,
            (cut - last) as u64,
            "cut at {cut}"
        );
        assert_eq!(stats.resync_bytes_skipped, 0, "cut at {cut}");
        assert_eq!(stats.unknown_type_skips, 0, "cut at {cut}");
        assert_eq!(stats.invalid_fmt_count, 0, "cut at {cut}");
    }
}

#[test]
fn corrupted_sync_bytes_lose_one_record() {
    let (bytes, boundaries) = sample_log(10);
    let total = boundaries.len() - 1;
    // Damage each sync byte of a data record in the middle of the log.
    for target in [8, 9, 10, 20] {
        for which in 0..2 {
            let mut damaged = bytes.clone();
            let start = boundaries[target];
            damaged[start + which] ^= 0x40;
            let (stats, names) = drain(&damaged);
            let lost = boundaries[target + 1] - start;
            assert_eq!(names.len(), total - 1, "record {target}, sync byte {which}");
            assert_eq!(stats.resync_bytes_skipped, lost as u64);
            assert_eq!(stats.truncated_tail_bytes, 0);
            assert_eq!(stats.invalid_fmt_count, 0);
        }
    }
}

#[test]
fn corrupted_type_byte_is_skipped() {
    let (bytes, boundaries) = sample_log(10);
    let total = boundaries.len() - 1;
    let start = boundaries[13];
    let lost = boundaries[14] - start;

    // An id with no layout: counted as an unknown type, then resynced.
    let mut damaged = bytes.clone();
    damaged[start + 2] = 0x33;
    let (stats, names) = drain(&damaged);
    assert_eq!(names.len(), total - 1);
    assert_eq!(stats.unknown_type_skips, 1);
    assert_eq!(stats.resync_bytes_skipped, lost as u64);

    // An id of another known type with a different length: the frame is
    // read with the wrong length and the stream recovers on a later record.
    let mut damaged = bytes;
    assert_eq!(damaged[start + 2], IMU);
    damaged[start + 2] = BAT;
    let (stats, names) = drain(&damaged);
    assert_eq!(
        names.len(),
        total,
        "the mistyped record still counts as one"
    );
    assert_eq!(stats.resync_bytes_skipped, (IMU_LEN - BAT_LEN) as u64);
    assert_eq!(names[13], "BAT");
}

#[test]
fn flipped_payload_bytes_do_not_break_framing() {
    let (bytes, boundaries) = sample_log(10);
    let mut damaged = bytes;
    // Payload damage, even bytes that look like a sync marker, changes
    // values but not the framing.
    let start = boundaries[15];
    damaged[start + 5] = HEAD1;
    damaged[start + 6] = HEAD2;
    damaged[start + 7] = IMU;
    let (stats, names) = drain(&damaged);
    assert!(stats.is_clean());
    assert_eq!(names.len(), boundaries.len() - 1);
}

#[test]
fn garbage_between_records_is_skipped() {
    let (bytes, boundaries) = sample_log(8);
    let total = boundaries.len() - 1;
    let mut rng = Rng(0x1234_5678_9abc_def1);
    for round in 0..200 {
        let at = boundaries[4 + rng.below(total - 4)];
        let len = 1 + rng.below(300);
        let mut garbage: Vec<u8> = (0..len).map(|_| rng.byte()).collect();
        // Plant decoys: sync markers with a known type that are not followed
        // by another record.
        for _ in 0..3 {
            if garbage.len() >= 4 {
                let p = rng.below(garbage.len() - 3);
                garbage[p] = HEAD1;
                garbage[p + 1] = HEAD2;
                garbage[p + 2] = [IMU, BAT, MSG][rng.below(3)];
            }
        }
        // The last garbage byte must not form a sync marker with real data.
        if let Some(last) = garbage.last_mut() {
            *last = 0;
        }
        let mut damaged = bytes[..at].to_vec();
        damaged.extend_from_slice(&garbage);
        damaged.extend_from_slice(&bytes[at..]);
        let (stats, names) = drain(&damaged);
        // A decoy passes the look-ahead only if a sync marker happens to
        // sit exactly one record length behind it (the next real record or
        // another decoy). With framing as the only evidence such a decoy is
        // indistinguishable from a record. The longest one (MSG, 75 bytes)
        // can cover at most four real records. Everything else has to come
        // back, and all other garbage has to be counted as skipped.
        assert!(
            names.len() + 4 >= total,
            "round {round}: {} of {total}",
            names.len()
        );
        assert!(
            stats.bytes_parsed + 75 >= bytes.len() as u64,
            "round {round}"
        );
        assert!(
            stats.resync_bytes_skipped + 3 * 75 >= len as u64,
            "round {round}"
        );
        assert_eq!(stats.truncated_tail_bytes, 0, "round {round}");
        assert_eq!(stats.invalid_fmt_count, 0, "round {round}");
    }
}

#[test]
fn garbage_exactly_recovers_all_records() {
    let (bytes, boundaries) = sample_log(8);
    let total = boundaries.len() - 1;
    let at = boundaries[9];
    let garbage = [
        0x00, 0xff, HEAD1, 0x00, HEAD1, HEAD2, 0xee, 0x11, HEAD2, HEAD1, 0x55,
    ];
    let mut damaged = bytes[..at].to_vec();
    damaged.extend_from_slice(&garbage);
    damaged.extend_from_slice(&bytes[at..]);
    let (stats, names) = drain(&damaged);
    assert_eq!(names.len(), total);
    assert_eq!(stats.resync_bytes_skipped, garbage.len() as u64);
    // 0xA3 0x95 0xEE is a sync marker with an unknown type.
    assert_eq!(stats.unknown_type_skips, 1);
    assert_eq!(stats.truncated_tail_bytes, 0);
}

#[test]
fn decoy_header_near_the_end_does_not_swallow_the_tail() {
    let (bytes, boundaries) = sample_log(8);
    let total = boundaries.len() - 1;
    // A sync marker with the longest known type, three records before the
    // end: taken at face value it would run past the end of the file.
    let at = boundaries[total - 3];
    let garbage = [0x10, HEAD1, HEAD2, MSG, 0x20, 0x30];
    let mut damaged = bytes[..at].to_vec();
    damaged.extend_from_slice(&garbage);
    damaged.extend_from_slice(&bytes[at..]);
    let (stats, names) = drain(&damaged);
    assert_eq!(names.len(), total);
    assert_eq!(stats.resync_bytes_skipped, garbage.len() as u64);
    assert_eq!(stats.truncated_tail_bytes, 0);

    // The same header with nothing complete behind it is the truncated tail.
    let mut damaged = bytes.clone();
    damaged.extend_from_slice(&[0x10, HEAD1, HEAD2, MSG, 0x20, 0x30]);
    let (stats, names) = drain(&damaged);
    assert_eq!(names.len(), total);
    assert_eq!(stats.resync_bytes_skipped, 1);
    assert_eq!(stats.truncated_tail_bytes, 5);
}

#[test]
fn padding_before_and_after_the_log() {
    let (bytes, boundaries) = sample_log(5);
    let total = boundaries.len() - 1;
    let mut padded = vec![0xffu8; 700];
    padded.extend_from_slice(&bytes);
    padded.extend_from_slice(&[0u8; 249]);
    let (stats, names) = drain(&padded);
    assert_eq!(names.len(), total);
    assert_eq!(stats.resync_bytes_skipped, 949);
    assert_eq!(stats.truncated_tail_bytes, 0);
    assert_eq!(stats.unknown_type_skips, 0);
}

#[test]
fn tail_variants() {
    let (bytes, boundaries) = sample_log(3);
    let total = boundaries.len() - 1;

    // A lone first sync byte, then both sync bytes: an incomplete header.
    for tail in [&[HEAD1][..], &[HEAD1, HEAD2][..]] {
        let mut log = bytes.clone();
        log.extend_from_slice(tail);
        let (stats, names) = drain(&log);
        assert_eq!(names.len(), total);
        assert_eq!(stats.truncated_tail_bytes, tail.len() as u64);
        assert_eq!(stats.resync_bytes_skipped, 0);
    }

    // Stray bytes that are not a header prefix count as skipped garbage.
    for tail in [&[0x42][..], &[HEAD1, 0x42][..], &[0x42, 0x43][..]] {
        let mut log = bytes.clone();
        log.extend_from_slice(tail);
        let (stats, names) = drain(&log);
        assert_eq!(names.len(), total);
        assert_eq!(stats.truncated_tail_bytes, 0);
        assert_eq!(stats.resync_bytes_skipped, tail.len() as u64);
    }

    // Garbage, then a header cut off by the end of the file.
    let mut log = bytes.clone();
    log.extend_from_slice(&[0x01, 0x02, 0x03, HEAD1, HEAD2]);
    let (stats, names) = drain(&log);
    assert_eq!(names.len(), total);
    assert_eq!(stats.resync_bytes_skipped, 3);
    assert_eq!(stats.truncated_tail_bytes, 2);

    // A complete header of an unknown type at the very end.
    let mut log = bytes;
    log.extend_from_slice(&[HEAD1, HEAD2, 0x77]);
    let (stats, names) = drain(&log);
    assert_eq!(names.len(), total);
    assert_eq!(stats.unknown_type_skips, 1);
    assert_eq!(stats.resync_bytes_skipped, 3);
}

#[test]
fn records_without_a_format_are_skipped() {
    let mut log = LogBuilder::new();
    log.add_format(IMU, "IMU", "Qfff", "TimeUS,AccX,AccY,AccZ")
        .unwrap();
    let imu = [
        Val::UInt(1),
        Val::Float(0.0),
        Val::Float(0.0),
        Val::Float(-9.8),
    ];
    log.add_record(IMU, &imu).unwrap();
    // Three records of a type whose FMT never made it into the log.
    for _ in 0..3 {
        log.raw(&[HEAD1, HEAD2, 0x44, 1, 2, 3, 4, 5, 6, 7]);
    }
    log.add_record(IMU, &imu).unwrap();
    log.raw(&[HEAD1, HEAD2, 0x44, 1, 2, 3, 4, 5, 6, 7]);
    log.add_record(IMU, &imu).unwrap();
    let bytes = log.finish();
    let (stats, names) = drain(&bytes);
    assert_eq!(names.iter().filter(|n| *n == "IMU").count(), 3);
    assert_eq!(stats.unknown_type_skips, 4);
    assert_eq!(stats.resync_bytes_skipped, 40);
    assert_eq!(stats.invalid_fmt_count, 0);
}

#[test]
fn malformed_fmt_records_are_counted_not_fatal() {
    let good = FormatDef::new(50, "GOOD", "QB", "TimeUS,Id")
        .unwrap()
        .to_fmt_payload();
    let mut log = LogBuilder::new();
    let add_fmt = |log: &mut LogBuilder, payload: &[u8]| {
        log.raw(&[HEAD1, HEAD2, FMT_TYPE]);
        log.raw(payload);
    };

    // Unknown format character.
    let mut bad = good;
    bad[0] = 51;
    bad[7] = b'x';
    add_fmt(&mut log, &bad);
    // Length that does not match the fields.
    let mut bad = good;
    bad[0] = 52;
    bad[1] = 200;
    add_fmt(&mut log, &bad);
    // Length shorter than a header.
    let mut bad = good;
    bad[0] = 53;
    bad[1] = 0;
    add_fmt(&mut log, &bad);
    // Name with binary junk.
    let mut bad = good;
    bad[0] = 54;
    bad[2..6].copy_from_slice(&[0xde, 0xad, 0xbe, 0xef]);
    add_fmt(&mut log, &bad);
    // Entirely random payload.
    let mut rng = Rng(77);
    let random: Vec<u8> = (0..86).map(|_| rng.byte()).collect();
    add_fmt(&mut log, &random);
    // All zero payload.
    add_fmt(&mut log, &[0u8; 86]);
    // And one valid definition with records, to prove the stream survived.
    add_fmt(&mut log, &good);
    log.raw(&[HEAD1, HEAD2, 50, 1, 0, 0, 0, 0, 0, 0, 0, 9]);
    // A record of the type whose FMT was rejected: skipped as unknown.
    log.raw(&[HEAD1, HEAD2, 51, 1, 0, 0, 0, 0, 0, 0, 0, 9]);
    log.raw(&[HEAD1, HEAD2, 50, 2, 0, 0, 0, 0, 0, 0, 0, 8]);
    let bytes = log.finish();

    let (stats, names) = drain(&bytes);
    assert_eq!(stats.invalid_fmt_count, 6);
    assert_eq!(names.iter().filter(|n| *n == "FMT").count(), 8);
    assert_eq!(names.iter().filter(|n| *n == "GOOD").count(), 2);
    assert_eq!(stats.unknown_type_skips, 1);
    assert_eq!(stats.resync_bytes_skipped, 12);

    let mut reader = Reader::new(&bytes);
    while reader.next_record().is_some() {}
    for id in 51..=54 {
        assert!(reader.format(id).is_none(), "type {id} must stay undefined");
    }
    assert!(reader.format(50).is_some());
}

#[test]
fn fuzz_random_bytes_never_panic() {
    let mut rng = Rng(0xdead_beef_cafe_f00d);
    for _ in 0..3000 {
        let len = rng.below(600);
        let mut data: Vec<u8> = (0..len).map(|_| rng.byte()).collect();
        // Random bytes rarely contain sync markers, so plant headers,
        // including FMT headers that define arbitrary layouts.
        for _ in 0..rng.below(12) {
            if data.len() < 4 {
                break;
            }
            let p = rng.below(data.len() - 3);
            data[p] = HEAD1;
            data[p + 1] = HEAD2;
            data[p + 2] = if rng.below(3) == 0 {
                FMT_TYPE
            } else {
                rng.byte()
            };
        }
        drain(&data);
    }
}

#[test]
fn fuzz_mutated_logs_never_panic() {
    let (bytes, _) = sample_log(12);
    let (clean, _) = drain(&bytes);
    let mut rng = Rng(0x0bad_c0de_1234_5678);
    for _ in 0..4000 {
        let mut data = bytes.clone();
        for _ in 0..1 + rng.below(6) {
            if data.is_empty() {
                break;
            }
            let at = rng.below(data.len());
            match rng.below(6) {
                0 => data[at] = rng.byte(),
                1 => data[at] ^= 1 << rng.below(8),
                2 => {
                    let n = rng.below(40).min(data.len() - at);
                    data.drain(at..at + n);
                }
                3 => {
                    let n = rng.below(40);
                    let junk: Vec<u8> = (0..n).map(|_| rng.byte()).collect();
                    data.splice(at..at, junk);
                }
                4 => data.truncate(at),
                _ => {
                    // Duplicate a slice, which repeats whole or partial records.
                    let n = rng.below(120).min(data.len() - at);
                    let copy = data[at..at + n].to_vec();
                    data.splice(at..at, copy);
                }
            }
        }
        let (stats, _) = drain(&data);
        assert!(stats.records_parsed * 3 <= data.len() as u64);
        assert!(clean.is_clean());
    }
}

#[test]
fn fuzz_fmt_payloads_never_panic() {
    // Valid framing, hostile FMT contents: every FMT payload byte is random
    // but biased towards plausible format characters, so many definitions
    // are accepted and then used to frame the rest of the data.
    let chars = b"abBhHiIfdnNZcCeELMqQg\0\0\0xyz";
    let mut rng = Rng(0x5eed_5eed_5eed_5eed);
    for _ in 0..1500 {
        let mut log = LogBuilder::empty();
        for _ in 0..1 + rng.below(8) {
            let mut payload = [0u8; 86];
            payload[0] = rng.byte();
            let nfields = rng.below(17);
            let mut size = 3;
            for slot in payload[6..6 + nfields.min(16)].iter_mut() {
                *slot = chars[rng.below(chars.len())];
            }
            for &c in &payload[6..22] {
                if c == 0 {
                    break;
                }
                size += binlog_core::FieldType::from_char(c).map_or(0, |t| t.size());
            }
            // Mostly the right length, sometimes a wrong one.
            payload[1] = if rng.below(5) == 0 {
                rng.byte()
            } else {
                size as u8
            };
            for slot in payload[2..6].iter_mut() {
                *slot = b"ABCXYZ09_\0\xff"[rng.below(11)];
            }
            for slot in payload[22..].iter_mut() {
                *slot = b"TimeUS,AccX,Volt,\0\xc3"[rng.below(19)];
            }
            log.raw(&[HEAD1, HEAD2, FMT_TYPE]);
            log.raw(&payload);
        }
        for _ in 0..rng.below(40) {
            let n = rng.below(70);
            let body: Vec<u8> = (0..n).map(|_| rng.byte()).collect();
            log.raw(&[HEAD1, HEAD2, rng.byte()]);
            log.raw(&body);
        }
        let bytes = log.finish();
        let mut reader = Reader::new(&bytes);
        while let Some(record) = reader.next_record() {
            // Fields decode or return None; they never panic.
            for (_, value) in record.values() {
                let _ = value;
            }
        }
        let stats = reader.stats();
        assert_eq!(
            stats.bytes_total,
            stats.bytes_parsed + stats.resync_bytes_skipped + stats.truncated_tail_bytes
        );
    }
}
