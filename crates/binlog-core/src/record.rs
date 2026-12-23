//! Borrowed records and field decoding.

use crate::format::{trim_nul, FieldDef, FieldType, FormatDef};

/// One decoded field value.
///
/// Strings and arrays borrow from the log buffer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Value<'a> {
    /// Signed integer (`b`, `h`, `i`, `q`).
    Int(i64),
    /// Unsigned integer (`B`, `H`, `I`, `Q`, `M`).
    UInt(u64),
    /// Single precision float (`f`, `g`).
    F32(f32),
    /// Double precision float (`d`) or a scaled integer (`c`, `C`, `e`, `E`, `L`).
    F64(f64),
    /// String (`n`, `N`, `Z`), cut at the first NUL byte.
    ///
    /// A text that ends in the middle of a multi-byte UTF-8 character is cut
    /// before that character: the autopilot truncates long texts to the
    /// field width without regard for character boundaries.
    Str(&'a str),
    /// String field whose bytes are not valid UTF-8, cut at the first NUL byte.
    Bytes(&'a [u8]),
    /// Array of 32 `i16` values (`a`).
    I16Array(I16Array<'a>),
}

impl<'a> Value<'a> {
    /// The value as `f64`, for every numeric type.
    pub fn as_f64(&self) -> Option<f64> {
        match *self {
            Value::Int(v) => Some(v as f64),
            Value::UInt(v) => Some(v as f64),
            Value::F32(v) => Some(f64::from(v)),
            Value::F64(v) => Some(v),
            _ => None,
        }
    }

    /// The value as `i64`, for integer types that fit.
    pub fn as_i64(&self) -> Option<i64> {
        match *self {
            Value::Int(v) => Some(v),
            Value::UInt(v) => i64::try_from(v).ok(),
            _ => None,
        }
    }

    /// The value as `u64`, for integer types that are not negative.
    pub fn as_u64(&self) -> Option<u64> {
        match *self {
            Value::Int(v) => u64::try_from(v).ok(),
            Value::UInt(v) => Some(v),
            _ => None,
        }
    }

    /// The string, if the field is a string with valid UTF-8 content.
    pub fn as_str(&self) -> Option<&'a str> {
        match *self {
            Value::Str(s) => Some(s),
            _ => None,
        }
    }

    /// The bytes of a string value, cut at the first NUL byte.
    ///
    /// A [`Str`](Self::Str) that was cut in the middle of a character no
    /// longer holds the bytes of that character;
    /// [`Record::bytes`](crate::Record::bytes) returns them too.
    pub fn as_bytes(&self) -> Option<&'a [u8]> {
        match *self {
            Value::Str(s) => Some(s.as_bytes()),
            Value::Bytes(b) => Some(b),
            _ => None,
        }
    }
}

/// A borrowed array of 32 little endian `i16` values (format character `a`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct I16Array<'a>(&'a [u8]);

impl<'a> I16Array<'a> {
    /// Number of elements, always 32 for a well formed field.
    pub fn len(&self) -> usize {
        self.0.len() / 2
    }

    /// True if the array holds no elements.
    pub fn is_empty(&self) -> bool {
        self.0.len() < 2
    }

    /// Element `index`, or `None` past the end.
    pub fn get(&self, index: usize) -> Option<i16> {
        let start = index.checked_mul(2)?;
        read(self.0, start).map(i16::from_le_bytes)
    }

    /// Iterates over the elements.
    pub fn iter(&self) -> impl Iterator<Item = i16> + 'a {
        let array = *self;
        (0..array.len()).filter_map(move |index| array.get(index))
    }

    /// The underlying 64 bytes.
    pub fn as_bytes(&self) -> &'a [u8] {
        self.0
    }
}

/// One record of the log.
///
/// The payload borrows from the log buffer (`'a`) and the layout borrows
/// from the [`Reader`](crate::Reader) that produced the record (`'f`). A
/// record is two pointers and an offset; it is `Copy` and owns nothing.
#[derive(Debug, Clone, Copy)]
pub struct Record<'a, 'f> {
    payload: &'a [u8],
    format: &'f FormatDef,
    offset: usize,
}

impl<'a, 'f> Record<'a, 'f> {
    /// Pairs a payload with its layout.
    ///
    /// `payload` is the record without its three header bytes and `offset`
    /// is the position of the record in the log. Field access returns `None`
    /// if the payload is shorter than the layout expects.
    pub fn new(payload: &'a [u8], format: &'f FormatDef, offset: usize) -> Self {
        Self {
            payload,
            format,
            offset,
        }
    }

    /// The layout of this record.
    pub fn format(&self) -> &'f FormatDef {
        self.format
    }

    /// Message type id.
    pub fn type_id(&self) -> u8 {
        self.format.type_id()
    }

    /// Message name, for example `"IMU"`.
    pub fn name(&self) -> &'f str {
        self.format.name()
    }

    /// The raw payload bytes (the record without its header).
    pub fn payload(&self) -> &'a [u8] {
        self.payload
    }

    /// Byte offset of the record (its first sync byte) in the log.
    pub fn offset(&self) -> usize {
        self.offset
    }

    /// Number of fields.
    pub fn len(&self) -> usize {
        self.format.fields().len()
    }

    /// True if the message has no fields.
    pub fn is_empty(&self) -> bool {
        self.format.fields().is_empty()
    }

    /// Decodes field `index`.
    #[inline]
    pub fn value(&self, index: usize) -> Option<Value<'a>> {
        let field = self.format.fields().get(index)?;
        decode(self.payload, field.ty(), field.offset())
    }

    /// Decodes the field with the given column name.
    ///
    /// This searches the column names. In a hot loop resolve the index once
    /// with [`FormatDef::field_index`] and call [`value`](Self::value).
    pub fn get(&self, name: &str) -> Option<Value<'a>> {
        self.value(self.format.field_index(name)?)
    }

    /// Field `index` as `f64`. Scaled types are returned in physical units.
    #[inline]
    pub fn f64(&self, index: usize) -> Option<f64> {
        self.value(index)?.as_f64()
    }

    /// Field `index` as `i64`, for integer fields.
    #[inline]
    pub fn i64(&self, index: usize) -> Option<i64> {
        self.value(index)?.as_i64()
    }

    /// Field `index` as `u64`, for integer fields that are not negative.
    #[inline]
    pub fn u64(&self, index: usize) -> Option<u64> {
        self.value(index)?.as_u64()
    }

    /// Field `index` as a string slice into the log buffer.
    #[inline]
    pub fn str(&self, index: usize) -> Option<&'a str> {
        self.value(index)?.as_str()
    }

    /// Field `index` as the raw bytes of a string field, cut at the first
    /// NUL byte. Unlike [`str`](Self::str) this keeps the bytes of a
    /// character that the field width cut in two.
    #[inline]
    pub fn bytes(&self, index: usize) -> Option<&'a [u8]> {
        if !self.format.fields().get(index)?.ty().is_string() {
            return None;
        }
        self.raw_field(index).map(trim_nul)
    }

    /// The stored bytes of field `index`, exactly as they are in the log:
    /// the full fixed width, no NUL trimming, no scaling.
    ///
    /// This is the way to read binary data that ArduPilot stores in string
    /// fields. The `Data` column of the `FILE` message (format character
    /// `Z`) holds a 64 byte chunk of a logged file, of which the first
    /// `Length` bytes are valid; it may contain NUL bytes, so the string
    /// accessors would cut it short.
    pub fn raw_field(&self, index: usize) -> Option<&'a [u8]> {
        let field = self.format.fields().get(index)?;
        let end = field.offset().checked_add(field.ty().size())?;
        self.payload.get(field.offset()..end)
    }

    /// Field `index` as an `i16` array.
    pub fn i16_array(&self, index: usize) -> Option<I16Array<'a>> {
        match self.value(index)? {
            Value::I16Array(array) => Some(array),
            _ => None,
        }
    }

    /// Iterates over all fields with their decoded values.
    pub fn values(&self) -> impl Iterator<Item = (&'f FieldDef, Option<Value<'a>>)> {
        let payload = self.payload;
        self.format
            .fields()
            .iter()
            .map(move |field| (field, decode(payload, field.ty(), field.offset())))
    }
}

#[inline]
fn read<const N: usize>(payload: &[u8], offset: usize) -> Option<[u8; N]> {
    payload.get(offset..offset.checked_add(N)?)?.try_into().ok()
}

#[inline]
fn decode(payload: &[u8], ty: FieldType, offset: usize) -> Option<Value<'_>> {
    Some(match ty {
        FieldType::I8 => Value::Int(i64::from(i8::from_le_bytes(read(payload, offset)?))),
        FieldType::U8 | FieldType::Mode => {
            Value::UInt(u64::from(u8::from_le_bytes(read(payload, offset)?)))
        }
        FieldType::I16 => Value::Int(i64::from(i16::from_le_bytes(read(payload, offset)?))),
        FieldType::U16 => Value::UInt(u64::from(u16::from_le_bytes(read(payload, offset)?))),
        FieldType::I32 => Value::Int(i64::from(i32::from_le_bytes(read(payload, offset)?))),
        FieldType::U32 => Value::UInt(u64::from(u32::from_le_bytes(read(payload, offset)?))),
        FieldType::I64 => Value::Int(i64::from_le_bytes(read(payload, offset)?)),
        FieldType::U64 => Value::UInt(u64::from_le_bytes(read(payload, offset)?)),
        FieldType::F32 => Value::F32(f32::from_le_bytes(read(payload, offset)?)),
        FieldType::F64 => Value::F64(f64::from_le_bytes(read(payload, offset)?)),
        FieldType::F16 => Value::F32(half_to_f32(u16::from_le_bytes(read(payload, offset)?))),
        // Dividing by 100 or 1e7 is more accurate than multiplying by 0.01
        // or 1e-7, and it is what pymavlink does.
        FieldType::CentiI16 => {
            Value::F64(f64::from(i16::from_le_bytes(read(payload, offset)?)) / 100.0)
        }
        FieldType::CentiU16 => {
            Value::F64(f64::from(u16::from_le_bytes(read(payload, offset)?)) / 100.0)
        }
        FieldType::CentiI32 => {
            Value::F64(f64::from(i32::from_le_bytes(read(payload, offset)?)) / 100.0)
        }
        FieldType::CentiU32 => {
            Value::F64(f64::from(u32::from_le_bytes(read(payload, offset)?)) / 100.0)
        }
        FieldType::LatLon => {
            Value::F64(f64::from(i32::from_le_bytes(read(payload, offset)?)) / 1e7)
        }
        FieldType::Str4 | FieldType::Str16 | FieldType::Str64 => {
            let raw = payload.get(offset..offset.checked_add(ty.size())?)?;
            decode_text(raw)
        }
        FieldType::I16Array => {
            Value::I16Array(I16Array(payload.get(offset..offset.checked_add(64)?)?))
        }
    })
}

/// Decodes a string field from its full width `raw` bytes.
///
/// The text ends at the first NUL byte. A text that fills the whole field
/// and is valid UTF-8 except for an incomplete character at its very end
/// was truncated to the field width; its valid part is returned. Anything
/// else that is not UTF-8 is returned as bytes: a NUL padded text that
/// ends in a lone lead byte is more likely ISO 8859-1 than a cut.
fn decode_text(raw: &[u8]) -> Value<'_> {
    let text = trim_nul(raw);
    let err = match std::str::from_utf8(text) {
        Ok(s) => return Value::Str(s),
        Err(err) => err,
    };
    let truncated = text.len() == raw.len() && err.error_len().is_none();
    match text.get(..err.valid_up_to()).map(std::str::from_utf8) {
        Some(Ok(s)) if truncated => Value::Str(s),
        _ => Value::Bytes(text),
    }
}

/// Converts an IEEE 754 half precision bit pattern to `f32`.
fn half_to_f32(bits: u16) -> f32 {
    let sign = u32::from(bits >> 15) << 31;
    let exponent = u32::from(bits >> 10) & 0x1f;
    let fraction = u32::from(bits) & 0x3ff;
    let out = match (exponent, fraction) {
        (0, 0) => sign,
        (0, _) => {
            // Subnormal: shift the fraction up until its top bit is set.
            let shift = fraction.leading_zeros() - 21;
            let fraction = (fraction << shift) & 0x3ff;
            let exponent = 113 - shift;
            sign | (exponent << 23) | (fraction << 13)
        }
        (0x1f, _) => sign | 0x7f80_0000 | (fraction << 13),
        _ => sign | ((exponent + 112) << 23) | (fraction << 13),
    };
    f32::from_bits(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn half_floats() {
        assert_eq!(half_to_f32(0x0000), 0.0);
        assert!(half_to_f32(0x8000).is_sign_negative());
        assert_eq!(half_to_f32(0x3c00), 1.0);
        assert_eq!(half_to_f32(0xc000), -2.0);
        assert_eq!(half_to_f32(0x3555), 0.333_251_95);
        assert_eq!(half_to_f32(0x7bff), 65504.0);
        assert_eq!(half_to_f32(0x0400), 6.103_515_6e-5);
        assert_eq!(half_to_f32(0x0001), 5.960_464_5e-8);
        assert_eq!(half_to_f32(0x03ff), 1023.0 / 16_777_216.0);
        assert_eq!(half_to_f32(0x7c00), f32::INFINITY);
        assert_eq!(half_to_f32(0xfc00), f32::NEG_INFINITY);
        assert!(half_to_f32(0x7e00).is_nan());
    }

    #[test]
    fn short_payload_yields_none() {
        let def = FormatDef::new(5, "T", "QfN", "A,B,C").unwrap();
        let payload = [0u8; 10];
        let record = Record::new(&payload, &def, 0);
        assert_eq!(record.value(0), Some(Value::UInt(0)));
        assert_eq!(record.value(1), None);
        assert_eq!(record.value(2), None);
        assert_eq!(record.value(3), None);
        assert_eq!(record.get("Missing"), None);
        assert_eq!(record.len(), 3);
        assert!(!record.is_empty());
    }

    #[test]
    fn truncated_multibyte_text_keeps_its_valid_part() {
        // "é" is 0xC3 0xA9 and "€" is 0xE2 0x82 0xAC. A field filled to
        // its width and cut inside either one used to decode as bytes, so
        // `as_str` lost all of it.
        assert_eq!(decode_text(b"caf\xc3"), Value::Str("caf"));
        assert_eq!(decode_text(b"5 \xe2\x82"), Value::Str("5 "));
        assert_eq!(decode_text(b"5 \xe2"), Value::Str("5 "));
        assert_eq!(decode_text(b"\xf0\x9f\x9a"), Value::Str(""));
        assert_eq!(decode_text("café €".as_bytes()), Value::Str("café €"));
        assert_eq!(decode_text("café\0\0".as_bytes()), Value::Str("café"));
        assert_eq!(decode_text(b""), Value::Str(""));
        assert_eq!(decode_text(b"\0\0"), Value::Str(""));
        // Not a cut: the text ends before the field does (ISO 8859-1 "é"),
        // or the invalid byte is not at the end.
        assert_eq!(decode_text(b"caf\xe9\0"), Value::Bytes(b"caf\xe9"));
        assert_eq!(decode_text(b"\xc3(abc"), Value::Bytes(b"\xc3(abc"));
        assert_eq!(decode_text(b"\xffabc\xc3"), Value::Bytes(b"\xffabc\xc3"));

        // A full width field: 62 ASCII bytes and "é" fit, 63 and "é" do not.
        let def = FormatDef::new(5, "MSG", "Z", "Message").unwrap();
        let mut payload = [b'x'; 64];
        payload[62..].copy_from_slice("é".as_bytes());
        let record = Record::new(&payload, &def, 0);
        assert_eq!(record.str(0).map(str::len), Some(64));
        payload[62] = b'x';
        payload[63] = 0xc3;
        let record = Record::new(&payload, &def, 0);
        assert_eq!(record.str(0).map(str::len), Some(63));
        assert_eq!(record.raw_field(0).map(<[u8]>::len), Some(64));
    }

    #[test]
    fn bytes_keep_a_character_cut_by_the_field_width() {
        // `bytes` used to go through the text decoder, which drops the cut
        // character, so names that differ only in its bytes became equal.
        let def = FormatDef::new(5, "T", "nnB", "A,B,C").unwrap();
        let record = Record::new(b"caf\xc3caf\xe2\x07", &def, 0);
        assert_eq!(record.str(0), Some("caf"));
        assert_eq!(record.bytes(0), Some(&b"caf\xc3"[..]));
        assert_eq!(record.bytes(1), Some(&b"caf\xe2"[..]));
        // Not a string field, and past the last field.
        assert_eq!(record.bytes(2), None);
        assert_eq!(record.bytes(3), None);
        // The text still ends at the first NUL byte, and a field the
        // payload does not fully hold has no bytes.
        let record = Record::new(b"a\0b\0caf", &def, 0);
        assert_eq!(record.bytes(0), Some(&b"a"[..]));
        assert_eq!(record.bytes(1), None);
    }

    #[test]
    fn value_conversions() {
        assert_eq!(Value::Int(-3).as_f64(), Some(-3.0));
        assert_eq!(Value::Int(-3).as_u64(), None);
        assert_eq!(Value::Int(3).as_u64(), Some(3));
        assert_eq!(Value::UInt(u64::MAX).as_i64(), None);
        assert_eq!(Value::UInt(7).as_i64(), Some(7));
        assert_eq!(Value::F32(1.5).as_f64(), Some(1.5));
        assert_eq!(Value::F64(2.5).as_i64(), None);
        assert_eq!(Value::Str("x").as_f64(), None);
        assert_eq!(Value::Str("x").as_str(), Some("x"));
        assert_eq!(Value::Str("x").as_bytes(), Some(&b"x"[..]));
        assert_eq!(Value::Bytes(b"\xff").as_str(), None);
        assert_eq!(Value::Bytes(b"\xff").as_bytes(), Some(&b"\xff"[..]));
    }
}
