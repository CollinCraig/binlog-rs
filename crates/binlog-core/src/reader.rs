//! The streaming reader: framing, schema tracking and damage recovery.

use std::collections::BTreeMap;

use crate::format::{FormatDef, FMT_TYPE, HEAD1, HEAD2, HEADER_LEN};
use crate::record::Record;

/// Counters that describe how a log was read and what had to be skipped.
///
/// Once the reader has reached the end of the input,
/// `bytes_total == bytes_parsed + resync_bytes_skipped + truncated_tail_bytes`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ParseStats {
    /// Size of the input in bytes.
    pub bytes_total: u64,
    /// Bytes that belong to records handed out by the reader.
    pub bytes_parsed: u64,
    /// Number of records handed out by the reader.
    pub records_parsed: u64,
    /// Bytes of an incomplete record at the end of the input. A log that
    /// stops in the middle of a record is the normal result of a power loss.
    pub truncated_tail_bytes: u64,
    /// Bytes skipped while searching for the next record after the stream
    /// went out of sync (garbage, a damaged header or an unknown message type).
    pub resync_bytes_skipped: u64,
    /// Sync markers that were followed by a message type with no known
    /// layout. Each one is skipped and the reader resynchronises.
    pub unknown_type_skips: u64,
    /// `FMT` records that were rejected (unknown format character, length
    /// that does not match the fields, bad name, attempt to redefine `FMT`).
    pub invalid_fmt_count: u64,
}

impl ParseStats {
    /// True if nothing was skipped, truncated or rejected.
    pub fn is_clean(&self) -> bool {
        self.truncated_tail_bytes == 0
            && self.resync_bytes_skipped == 0
            && self.unknown_type_skips == 0
            && self.invalid_fmt_count == 0
    }
}

/// What the reader has to do with a record besides handing it out.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Meta {
    None,
    Fmt,
    Fmtu,
    Unit,
    Mult,
}

/// Reads records from a DataFlash log held in memory.
///
/// The reader never copies the log and never panics on damaged input. See
/// the [crate documentation](crate) for an example.
#[derive(Debug, Clone)]
pub struct Reader<'a> {
    data: &'a [u8],
    pos: usize,
    /// Record length per message type, 0 for types without a layout.
    lengths: [u8; 256],
    meta: [Meta; 256],
    formats: Vec<Option<FormatDef>>,
    units: BTreeMap<u8, String>,
    mults: BTreeMap<u8, f64>,
    next_serial: u32,
    stats: ParseStats,
}

impl<'a> Reader<'a> {
    /// Creates a reader over a complete log image.
    pub fn new(data: &'a [u8]) -> Self {
        let fmt = FormatDef::fmt_of_fmt();
        let mut lengths = [0u8; 256];
        let mut meta = [Meta::None; 256];
        lengths[usize::from(FMT_TYPE)] = fmt.length() as u8;
        meta[usize::from(FMT_TYPE)] = Meta::Fmt;
        let mut formats: Vec<Option<FormatDef>> = (0..256).map(|_| None).collect();
        formats[usize::from(FMT_TYPE)] = Some(fmt);
        Self {
            data,
            pos: 0,
            lengths,
            meta,
            formats,
            units: BTreeMap::new(),
            mults: BTreeMap::new(),
            next_serial: 1,
            stats: ParseStats {
                bytes_total: data.len() as u64,
                ..ParseStats::default()
            },
        }
    }

    /// Returns the next record, or `None` at the end of the input.
    ///
    /// `FMT`, `FMTU`, `UNIT` and `MULT` records update the schema and are
    /// handed out like any other record. The returned record borrows its
    /// layout from the reader, so it has to be dropped before the next call.
    /// Strings and payload slices taken from it borrow from the log buffer
    /// only and can be kept.
    #[inline]
    pub fn next_record(&mut self) -> Option<Record<'a, '_>> {
        let data = self.data;
        let (ty, start, len) = loop {
            let pos = self.pos;
            let rest = data.get(pos..)?;
            if let &[HEAD1, HEAD2, ty, ..] = rest {
                let len = usize::from(self.lengths[usize::from(ty)]);
                if len != 0 {
                    if rest.len() >= len {
                        break (ty, pos, len);
                    }
                    // A known record that runs past the end of the input:
                    // the truncated tail, unless a complete record follows.
                    self.resync(pos, pos + 1, Some(pos));
                } else {
                    self.stats.unknown_type_skips += 1;
                    self.resync(pos, pos + 1, None);
                }
            } else if rest.is_empty() {
                return None;
            } else if rest.len() < HEADER_LEN {
                self.resync(pos, pos, None);
            } else {
                self.resync(pos, pos + 1, None);
            }
        };

        let end = start + len;
        let payload = data.get(start + HEADER_LEN..end)?;
        self.pos = end;
        self.stats.records_parsed += 1;
        self.stats.bytes_parsed += len as u64;
        let meta = self.meta[usize::from(ty)];
        if meta != Meta::None {
            self.update_schema(meta, ty, payload);
        }
        let format = self.formats.get(usize::from(ty))?.as_ref()?;
        Some(Record::new(payload, format, start))
    }

    /// Calls `f` for every remaining record and returns the final statistics.
    pub fn for_each(&mut self, mut f: impl FnMut(&Record<'a, '_>)) -> ParseStats {
        while let Some(record) = self.next_record() {
            f(&record);
        }
        self.stats
    }

    /// Statistics for the part of the log read so far.
    pub fn stats(&self) -> ParseStats {
        self.stats
    }

    /// Byte offset of the next record to be read.
    pub fn position(&self) -> usize {
        self.pos
    }

    /// The log image this reader was created with.
    pub fn data(&self) -> &'a [u8] {
        self.data
    }

    /// The layout currently registered for a message type.
    pub fn format(&self, type_id: u8) -> Option<&FormatDef> {
        self.formats.get(usize::from(type_id))?.as_ref()
    }

    /// The layout currently registered under a message name.
    pub fn format_by_name(&self, name: &str) -> Option<&FormatDef> {
        self.formats().find(|f| f.name() == name)
    }

    /// All layouts seen so far, ordered by message type id.
    pub fn formats(&self) -> impl Iterator<Item = &FormatDef> {
        self.formats.iter().flatten()
    }

    /// The label of a unit id, from the `UNIT` records read so far.
    pub fn unit_label(&self, id: char) -> Option<&str> {
        let id = u8::try_from(id).ok()?;
        self.units.get(&id).map(String::as_str)
    }

    /// The factor of a multiplier id, from the `MULT` records read so far.
    pub fn multiplier(&self, id: char) -> Option<f64> {
        let id = u8::try_from(id).ok()?;
        self.mults.get(&id).copied()
    }

    /// Resolves a named field in the current layout to its unit and raw
    /// FMTU multiplier. Either dictionary entry may still be missing. See
    /// [`field_multiplier`](Self::field_multiplier) before applying the factor.
    pub fn field_metadata(&self, type_id: u8, name: &str) -> Option<(Option<&str>, Option<f64>)> {
        let format = self.format(type_id)?;
        let index = format.field_index(name)?;
        Some((
            self.field_unit(format, index),
            self.field_multiplier(format, index),
        ))
    }

    /// All unit ids and labels read so far.
    pub fn units(&self) -> impl Iterator<Item = (char, &str)> {
        self.units
            .iter()
            .map(|(id, label)| (char::from(*id), label.as_str()))
    }

    /// All multiplier ids and factors read so far.
    pub fn multipliers(&self) -> impl Iterator<Item = (char, f64)> + '_ {
        self.mults.iter().map(|(id, mult)| (char::from(*id), *mult))
    }

    /// The unit label of one field, resolved through `FMTU` and `UNIT`.
    ///
    /// Returns `None` if the log carries no unit for the field. The id `-`
    /// means "no unit" and resolves to an empty label in ArduPilot logs.
    pub fn field_unit(&self, format: &FormatDef, field: usize) -> Option<&str> {
        let id = *format.unit_ids()?.as_bytes().get(field)?;
        self.units.get(&id).map(String::as_str)
    }

    /// The multiplier of one field, resolved through `FMTU` and `MULT`.
    ///
    /// The multiplier converts the stored number to the base unit. For the
    /// scaled format characters (`c`, `C`, `e`, `E`, `L`) ArduPilot normally
    /// logs the scale itself as the multiplier, for example 1e-7 for
    /// `GPS.Lat`. The field accessors have applied that scale already, so do
    /// not multiply their result by this factor again.
    ///
    /// The factor is returned as logged. ArduPilot logs the id `-` ("no
    /// multiplier") with a factor of 0, which is not meant to be applied.
    pub fn field_multiplier(&self, format: &FormatDef, field: usize) -> Option<f64> {
        let id = *format.mult_ids()?.as_bytes().get(field)?;
        self.mults.get(&id).copied()
    }

    /// Finds the next plausible record at or after `scan_from` and accounts
    /// for the bytes between `lost_at` and that record.
    ///
    /// A candidate needs the two sync bytes and a message type with a known
    /// layout, and it has to be followed by another sync marker or end
    /// exactly at the end of the input. That keeps stray `0xA3 0x95` pairs
    /// inside payload data from being taken for a record.
    ///
    /// A header whose record would run past the end of the input is only a
    /// candidate for the truncated tail: scanning goes on, and the first
    /// such header (`tail`, which the caller may preset) becomes the tail
    /// if no complete record follows it.
    #[cold]
    fn resync(&mut self, lost_at: usize, scan_from: usize, mut tail: Option<usize>) {
        let data = self.data;
        let total = data.len();
        let mut p = scan_from;
        while let Some(found) = data
            .get(p..)
            .and_then(|rest| rest.iter().position(|&b| b == HEAD1))
        {
            p += found;
            match data.get(p + 1..) {
                Some(&[HEAD2, ty, ..]) => {
                    let len = usize::from(self.lengths[usize::from(ty)]);
                    if len == 0 {
                        self.stats.unknown_type_skips += 1;
                    } else if p + len > total {
                        tail = tail.or(Some(p));
                    } else if self.followed_by_sync(p + len) {
                        self.stats.resync_bytes_skipped += (p - lost_at) as u64;
                        self.pos = p;
                        return;
                    }
                }
                // A header cut off by the end of the input.
                Some(&[]) | Some(&[HEAD2]) => tail = tail.or(Some(p)),
                _ => {}
            }
            p += 1;
        }
        let cut = tail.unwrap_or(total);
        self.stats.resync_bytes_skipped += (cut - lost_at) as u64;
        self.stats.truncated_tail_bytes += (total - cut) as u64;
        self.pos = total;
    }

    /// True if a record ending at `end` is followed by the start of another
    /// record, or ends exactly at the end of the input.
    fn followed_by_sync(&self, end: usize) -> bool {
        matches!(
            self.data.get(end..),
            Some(&[]) | Some(&[HEAD1]) | Some(&[HEAD1, HEAD2, ..])
        )
    }

    #[cold]
    fn update_schema(&mut self, meta: Meta, ty: u8, payload: &[u8]) {
        match meta {
            Meta::None => {}
            Meta::Fmt => self.define_format(payload),
            Meta::Fmtu => {
                let Some(format) = self.format(ty) else {
                    return;
                };
                let record = Record::new(payload, format, 0);
                let target = record.get("FmtType").and_then(|v| v.as_u64());
                let units = record.get("UnitIds").and_then(|v| v.as_str());
                let mults = record.get("MultIds").and_then(|v| v.as_str());
                let units = units.map(str::to_owned);
                let mults = mults.map(str::to_owned);
                let target = target.and_then(|t| usize::try_from(t).ok());
                if let Some(Some(format)) = target.and_then(|t| self.formats.get_mut(t)) {
                    format.unit_ids = units;
                    format.mult_ids = mults;
                }
            }
            Meta::Unit => {
                let Some(format) = self.format(ty) else {
                    return;
                };
                let record = Record::new(payload, format, 0);
                let id = record.get("Id").and_then(|v| v.as_i64());
                let label = record.get("Label").and_then(|v| v.as_str());
                if let (Some(id), Some(label)) = (id.and_then(id_char), label) {
                    self.units.insert(id, label.to_owned());
                }
            }
            Meta::Mult => {
                let Some(format) = self.format(ty) else {
                    return;
                };
                let record = Record::new(payload, format, 0);
                let id = record.get("Id").and_then(|v| v.as_i64());
                let mult = record.get("Mult").and_then(|v| v.as_f64());
                if let (Some(id), Some(mult)) = (id.and_then(id_char), mult) {
                    self.mults.insert(id, mult);
                }
            }
        }
    }

    fn define_format(&mut self, payload: &[u8]) {
        let mut format = match FormatDef::from_fmt_payload(payload) {
            Ok(format) => format,
            Err(_) => {
                self.stats.invalid_fmt_count += 1;
                return;
            }
        };
        let slot = usize::from(format.type_id());
        if format.type_id() == FMT_TYPE {
            // The FMT layout is fixed. Logs repeat it as their first record;
            // anything else would break the framing of every later FMT.
            let builtin = self.formats.get(slot).and_then(Option::as_ref);
            if !builtin.is_some_and(|b| b.same_layout(&format)) {
                self.stats.invalid_fmt_count += 1;
            }
            return;
        }
        let Some(entry) = self.formats.get_mut(slot) else {
            return;
        };
        if entry.as_ref().is_some_and(|old| old.same_layout(&format)) {
            return;
        }
        format.set_serial(self.next_serial);
        self.next_serial = self.next_serial.wrapping_add(1);
        self.lengths[slot] = format.length() as u8;
        self.meta[slot] = match format.name() {
            "FMTU" => Meta::Fmtu,
            "UNIT" => Meta::Unit,
            "MULT" => Meta::Mult,
            _ => Meta::None,
        };
        *entry = Some(format);
    }
}

/// The character of a `UNIT` or `MULT` id.
///
/// The id is a character stored in a signed byte, so -128..=255 covers both
/// ways of reading it. A value outside that range comes from a damaged or
/// foreign layout; wrapping it into a byte would file the entry under the
/// id of an unrelated unit.
fn id_char(id: i64) -> Option<u8> {
    match id {
        0..=255 => u8::try_from(id).ok(),
        -128..=-1 => i8::try_from(id).ok().map(|b| b as u8),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synth::{LogBuilder, Val};

    #[test]
    fn unit_and_mult_ids_out_of_range_are_ignored() {
        assert_eq!(id_char(i64::from(b'm')), Some(b'm'));
        assert_eq!(id_char(-1), Some(0xff));
        assert_eq!(id_char(-128), Some(0x80));
        assert_eq!(id_char(255), Some(0xff));
        assert_eq!(id_char(256), None);
        assert_eq!(id_char(-129), None);

        // A layout that stores the id in 16 bits: 0x016d used to wrap to
        // 0x6d and overwrite the label of unit 'm'.
        let mut log = LogBuilder::new();
        log.add_format(20, "UNIT", "QhN", "TimeUS,Id,Label")
            .unwrap();
        log.add_format(21, "MULT", "Qhd", "TimeUS,Id,Mult").unwrap();
        let id = |v: i64| Val::Int(v);
        log.add_record(20, &[Val::UInt(0), id(109), Val::Str("m")])
            .unwrap();
        log.add_record(20, &[Val::UInt(0), id(0x016d), Val::Str("bogus")])
            .unwrap();
        log.add_record(21, &[Val::UInt(0), id(66), Val::Float(1e-2)])
            .unwrap();
        log.add_record(21, &[Val::UInt(0), id(0x0142), Val::Float(7.0)])
            .unwrap();
        let bytes = log.finish();
        let mut reader = Reader::new(&bytes);
        while reader.next_record().is_some() {}
        assert_eq!(reader.unit_label('m'), Some("m"));
        assert_eq!(reader.units().count(), 1);
        assert_eq!(reader.multiplier('B'), Some(1e-2));
        assert_eq!(reader.multipliers().count(), 1);
    }

    #[test]
    fn empty_input() {
        let mut reader = Reader::new(&[]);
        assert!(reader.next_record().is_none());
        assert!(reader.next_record().is_none());
        assert_eq!(reader.stats(), ParseStats::default());
        assert!(reader.stats().is_clean());
    }

    #[test]
    fn serial_changes_only_on_redefinition() {
        let mut log = LogBuilder::new();
        log.add_format(10, "AAA", "B", "X").unwrap();
        log.add_format(10, "AAA", "B", "X").unwrap();
        log.add_record(10, &[Val::UInt(1)]).unwrap();
        log.add_format(10, "AAA", "H", "X").unwrap();
        log.add_record(10, &[Val::UInt(513)]).unwrap();
        log.add_format(11, "BBB", "B", "Y").unwrap();
        let bytes = log.finish();

        let mut reader = Reader::new(&bytes);
        let mut seen = Vec::new();
        while let Some(record) = reader.next_record() {
            if record.name() == "AAA" {
                seen.push((record.format().serial(), record.u64(0).unwrap()));
            }
        }
        assert_eq!(seen, [(1, 1), (2, 513)]);
        assert_eq!(reader.format(11).unwrap().serial(), 3);
        assert_eq!(reader.format(FMT_TYPE).unwrap().serial(), 0);
        assert!(reader.stats().is_clean());
    }

    #[test]
    fn redefining_fmt_is_refused() {
        let mut log = LogBuilder::new();
        // Claims that FMT records are 26 bytes long with a different layout.
        let mut payload = FormatDef::new(0x80, "FMT", "BBnNZ", "Type,Length,Name,Format,Columns")
            .unwrap()
            .to_fmt_payload();
        payload[1] = 26;
        payload[6..11].copy_from_slice(b"BBnNB");
        log.raw(&[HEAD1, HEAD2, FMT_TYPE]);
        log.raw(&payload);
        log.add_format(10, "AAA", "B", "X").unwrap();
        log.add_record(10, &[Val::UInt(7)]).unwrap();
        let bytes = log.finish();

        let mut reader = Reader::new(&bytes);
        let mut count = 0;
        while reader.next_record().is_some() {
            count += 1;
        }
        // FMT of FMT, the refused FMT, FMT of AAA, AAA.
        assert_eq!(count, 4);
        assert_eq!(reader.stats().invalid_fmt_count, 1);
        assert_eq!(reader.format(FMT_TYPE).unwrap().length(), 89);
    }
}
