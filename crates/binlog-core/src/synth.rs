//! A small DataFlash writer for tests, fixtures and examples.
//!
//! [`LogBuilder`] produces byte-exact DataFlash records in memory. It is how
//! this workspace builds its test logs, and it is handy for anyone who needs
//! a fixture without shipping a real `.bin` file.

use std::fmt;

use crate::format::{FieldType, FmtError, FormatDef, FMT_TYPE, HEAD1, HEAD2};

/// A value to encode into one field of a synthetic record.
///
/// An integer that is too large for its field keeps only its low bytes, as
/// a C cast in the autopilot does: 400.0 in a `c` field reads back as -255.36.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Val<'v> {
    /// Signed integer. For scaled fields this is the raw stored integer.
    Int(i64),
    /// Unsigned integer. For scaled fields this is the raw stored integer.
    UInt(u64),
    /// Float. For scaled fields (`c`, `C`, `e`, `E`, `L`) this is the
    /// physical value, which is divided by the scale and rounded.
    Float(f64),
    /// String, truncated or NUL padded to the field width.
    Str(&'v str),
    /// Raw bytes for a string field, truncated or NUL padded.
    Bytes(&'v [u8]),
    /// Elements of an `a` field, truncated or zero padded to 32 values.
    Array(&'v [i16]),
}

/// Why a synthetic record could not be encoded.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SynthError {
    /// No format was added for this message type.
    UnknownType(u8),
    /// The number of values does not match the number of fields.
    FieldCount {
        /// Fields in the message layout.
        expected: usize,
        /// Values passed in.
        got: usize,
    },
    /// The value at this index is of the wrong kind for its field type, for
    /// example a string for a number. A number out of range is not an error.
    TypeMismatch(usize),
}

impl fmt::Display for SynthError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnknownType(ty) => write!(f, "no format added for message type {ty}"),
            Self::FieldCount { expected, got } => {
                write!(f, "message has {expected} fields, {got} values given")
            }
            Self::TypeMismatch(index) => write!(f, "value {index} does not fit its field type"),
        }
    }
}

impl std::error::Error for SynthError {}

/// Builds a DataFlash log in memory.
#[derive(Debug, Clone)]
pub struct LogBuilder {
    buf: Vec<u8>,
    formats: Vec<Option<FormatDef>>,
}

impl Default for LogBuilder {
    fn default() -> Self {
        Self::new()
    }
}

impl LogBuilder {
    /// Starts a log with the `FMT` record that describes `FMT` itself, as
    /// real logs do.
    pub fn new() -> Self {
        let mut builder = Self::empty();
        let fmt = FormatDef::fmt_of_fmt();
        builder.write_fmt(&fmt);
        builder
    }

    /// Starts a log with no records at all.
    pub fn empty() -> Self {
        let mut formats: Vec<Option<FormatDef>> = (0..256).map(|_| None).collect();
        formats[usize::from(FMT_TYPE)] = Some(FormatDef::fmt_of_fmt());
        Self {
            buf: Vec::new(),
            formats,
        }
    }

    /// Writes an `FMT` record and registers the layout for
    /// [`add_record`](Self::add_record).
    pub fn add_format(
        &mut self,
        type_id: u8,
        name: &str,
        format: &str,
        columns: &str,
    ) -> Result<(), FmtError> {
        if type_id == FMT_TYPE {
            return Err(FmtError::RedefinesFmt);
        }
        let def = FormatDef::new(type_id, name, format, columns)?;
        self.write_fmt(&def);
        self.formats[usize::from(type_id)] = Some(def);
        Ok(())
    }

    fn write_fmt(&mut self, def: &FormatDef) {
        self.buf.extend_from_slice(&[HEAD1, HEAD2, FMT_TYPE]);
        self.buf.extend_from_slice(&def.to_fmt_payload());
    }

    /// Writes one record of a previously added message type.
    pub fn add_record(&mut self, type_id: u8, values: &[Val<'_>]) -> Result<(), SynthError> {
        let def = self.formats[usize::from(type_id)]
            .as_ref()
            .ok_or(SynthError::UnknownType(type_id))?;
        if def.fields().len() != values.len() {
            return Err(SynthError::FieldCount {
                expected: def.fields().len(),
                got: values.len(),
            });
        }
        let start = self.buf.len();
        self.buf.extend_from_slice(&[HEAD1, HEAD2, type_id]);
        for (index, (field, value)) in def.fields().iter().zip(values).enumerate() {
            if encode(&mut self.buf, field.ty(), *value).is_none() {
                self.buf.truncate(start);
                return Err(SynthError::TypeMismatch(index));
            }
        }
        Ok(())
    }

    /// Appends raw bytes, for example garbage or a hand made record.
    pub fn raw(&mut self, bytes: &[u8]) -> &mut Self {
        self.buf.extend_from_slice(bytes);
        self
    }

    /// Number of bytes written so far.
    pub fn len(&self) -> usize {
        self.buf.len()
    }

    /// True if nothing has been written.
    pub fn is_empty(&self) -> bool {
        self.buf.is_empty()
    }

    /// The bytes written so far.
    pub fn as_bytes(&self) -> &[u8] {
        &self.buf
    }

    /// Returns the finished log image.
    pub fn finish(self) -> Vec<u8> {
        self.buf
    }
}

fn encode(buf: &mut Vec<u8>, ty: FieldType, value: Val<'_>) -> Option<()> {
    match ty {
        FieldType::I16Array => {
            let Val::Array(items) = value else {
                return None;
            };
            for index in 0..32 {
                let item = items.get(index).copied().unwrap_or(0);
                buf.extend_from_slice(&item.to_le_bytes());
            }
        }
        FieldType::Str4 | FieldType::Str16 | FieldType::Str64 => {
            let bytes = match value {
                Val::Str(s) => s.as_bytes(),
                Val::Bytes(b) => b,
                _ => return None,
            };
            let width = ty.size();
            let used = bytes.len().min(width);
            buf.extend_from_slice(&bytes[..used]);
            buf.resize(buf.len() + (width - used), 0);
        }
        FieldType::F32 => buf.extend_from_slice(&(float(value)? as f32).to_le_bytes()),
        FieldType::F64 => buf.extend_from_slice(&float(value)?.to_le_bytes()),
        FieldType::F16 => buf.extend_from_slice(&f32_to_half(float(value)? as f32).to_le_bytes()),
        _ => {
            let raw = match (value, ty.scale()) {
                (Val::Int(v), _) => v,
                (Val::UInt(v), _) => v as i64,
                (Val::Float(v), Some(scale)) => (v / scale).round() as i64,
                (Val::Float(v), None) => v.round() as i64,
                _ => return None,
            };
            let bytes = raw.to_le_bytes();
            buf.extend_from_slice(&bytes[..ty.size()]);
        }
    }
    Some(())
}

fn float(value: Val<'_>) -> Option<f64> {
    match value {
        Val::Float(v) => Some(v),
        Val::Int(v) => Some(v as f64),
        Val::UInt(v) => Some(v as f64),
        _ => None,
    }
}

/// Converts `f32` to the nearest IEEE 754 half precision bit pattern
/// (round to nearest, ties to even).
fn f32_to_half(value: f32) -> u16 {
    let bits = value.to_bits();
    let sign = ((bits >> 16) & 0x8000) as u16;
    let exponent = ((bits >> 23) & 0xff) as i32;
    let fraction = bits & 0x007f_ffff;
    if exponent == 0xff {
        let nan = if fraction != 0 { 0x0200 } else { 0 };
        return sign | 0x7c00 | nan;
    }
    let unbiased = exponent - 127;
    if unbiased > 15 {
        return sign | 0x7c00;
    }
    if unbiased >= -14 {
        let mut half = (((unbiased + 15) as u32) << 10) | (fraction >> 13);
        let dropped = fraction & 0x1fff;
        if dropped > 0x1000 || (dropped == 0x1000 && half & 1 == 1) {
            half += 1;
        }
        return sign | half as u16;
    }
    if unbiased < -25 {
        return sign;
    }
    // Subnormal result.
    let mantissa = fraction | 0x0080_0000;
    let shift = (-unbiased - 1) as u32;
    let mut half = mantissa >> shift;
    let dropped = mantissa & ((1 << shift) - 1);
    let halfway = 1 << (shift - 1);
    if dropped > halfway || (dropped == halfway && half & 1 == 1) {
        half += 1;
    }
    sign | half as u16
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Reader, Value};

    #[test]
    fn half_encoding() {
        assert_eq!(f32_to_half(0.0), 0x0000);
        assert_eq!(f32_to_half(-0.0), 0x8000);
        assert_eq!(f32_to_half(1.0), 0x3c00);
        assert_eq!(f32_to_half(-2.0), 0xc000);
        assert_eq!(f32_to_half(65504.0), 0x7bff);
        assert_eq!(f32_to_half(1.0e6), 0x7c00);
        assert_eq!(f32_to_half(f32::NEG_INFINITY), 0xfc00);
        assert_eq!(f32_to_half(6.103_515_6e-5), 0x0400);
        assert_eq!(f32_to_half(5.960_464_5e-8), 0x0001);
        assert_eq!(f32_to_half(1.0e-10), 0x0000);
        assert_eq!(f32_to_half(f32::NAN) & 0x7c00, 0x7c00);
        assert_ne!(f32_to_half(f32::NAN) & 0x03ff, 0);
    }

    #[test]
    fn rejects_wrong_values() {
        let mut log = LogBuilder::new();
        assert_eq!(
            log.add_record(9, &[Val::UInt(1)]).unwrap_err(),
            SynthError::UnknownType(9)
        );
        log.add_format(9, "T", "BN", "A,B").unwrap();
        assert_eq!(
            log.add_record(9, &[Val::UInt(1)]).unwrap_err(),
            SynthError::FieldCount {
                expected: 2,
                got: 1
            }
        );
        let before = log.len();
        assert_eq!(
            log.add_record(9, &[Val::UInt(1), Val::UInt(2)])
                .unwrap_err(),
            SynthError::TypeMismatch(1)
        );
        assert_eq!(log.len(), before, "a failed record leaves no bytes behind");
        assert_eq!(
            log.add_format(0x80, "FMT", "B", "A").unwrap_err(),
            FmtError::RedefinesFmt
        );
        assert!(SynthError::TypeMismatch(1).to_string().contains('1'));
    }

    #[test]
    fn builder_output_reads_back() {
        let mut log = LogBuilder::new();
        log.add_format(9, "T", "cLn", "A,B,C").unwrap();
        log.add_record(
            9,
            &[
                Val::Float(-1.25),
                Val::Float(47.123_456_7),
                Val::Str("toolong"),
            ],
        )
        .unwrap();
        assert!(!log.is_empty());
        assert_eq!(log.as_bytes().len(), log.len());
        let bytes = log.finish();
        let mut reader = Reader::new(&bytes);
        let mut last = None;
        while let Some(record) = reader.next_record() {
            if record.name() == "T" {
                last = Some((record.value(0), record.value(1), record.value(2)));
            }
        }
        let (a, b, c) = last.unwrap();
        assert_eq!(a, Some(Value::F64(-1.25)));
        assert_eq!(b, Some(Value::F64(47.123_456_7)));
        assert_eq!(c, Some(Value::Str("tool")));
    }
}
