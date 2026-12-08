//! Message layouts: field types and `FMT` record decoding.

use std::fmt;

/// First sync byte of every record.
pub const HEAD1: u8 = 0xA3;
/// Second sync byte of every record.
pub const HEAD2: u8 = 0x95;
/// Bytes in a record header: two sync bytes and the message type.
pub const HEADER_LEN: usize = 3;
/// Message type of the `FMT` record that defines other message types.
pub const FMT_TYPE: u8 = 0x80;
/// Total length of an `FMT` record, header included.
pub const FMT_LENGTH: usize = 89;
/// Length of an `FMT` payload: `Type`, `Length`, `Name[4]`, `Format[16]`, `Columns[64]`.
pub const FMT_PAYLOAD_LEN: usize = FMT_LENGTH - HEADER_LEN;
/// Most fields one message can have (the `Format` string is 16 bytes).
pub const MAX_FIELDS: usize = 16;

const NAME_LEN: usize = 4;
const FORMAT_LEN: usize = 16;
const COLUMNS_LEN: usize = 64;

/// The type of one field, as given by a format character in an `FMT` record.
///
/// Widths and scale factors match ArduPilot's `AP_Logger` and pymavlink's
/// `DFReader`. All values are little endian.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FieldType {
    /// `a`: `[i16; 32]`, 64 bytes.
    I16Array,
    /// `b`: `i8`, 1 byte.
    I8,
    /// `B`: `u8`, 1 byte.
    U8,
    /// `h`: `i16`, 2 bytes.
    I16,
    /// `H`: `u16`, 2 bytes.
    U16,
    /// `i`: `i32`, 4 bytes.
    I32,
    /// `I`: `u32`, 4 bytes.
    U32,
    /// `f`: `f32`, 4 bytes.
    F32,
    /// `d`: `f64`, 8 bytes.
    F64,
    /// `n`: string of up to 4 bytes, NUL padded.
    Str4,
    /// `N`: string of up to 16 bytes, NUL padded.
    Str16,
    /// `Z`: string of up to 64 bytes, NUL padded.
    Str64,
    /// `c`: `i16` scaled by 0.01, 2 bytes.
    CentiI16,
    /// `C`: `u16` scaled by 0.01, 2 bytes.
    CentiU16,
    /// `e`: `i32` scaled by 0.01, 4 bytes.
    CentiI32,
    /// `E`: `u32` scaled by 0.01, 4 bytes.
    CentiU32,
    /// `L`: `i32` latitude or longitude scaled by 1e-7, 4 bytes.
    LatLon,
    /// `M`: `u8` flight mode number, 1 byte.
    Mode,
    /// `q`: `i64`, 8 bytes.
    I64,
    /// `Q`: `u64`, 8 bytes.
    U64,
    /// `g`: IEEE 754 half precision float, 2 bytes.
    F16,
}

impl FieldType {
    /// Every supported field type.
    pub const ALL: [FieldType; 21] = [
        Self::I16Array,
        Self::I8,
        Self::U8,
        Self::I16,
        Self::U16,
        Self::I32,
        Self::U32,
        Self::F32,
        Self::F64,
        Self::Str4,
        Self::Str16,
        Self::Str64,
        Self::CentiI16,
        Self::CentiU16,
        Self::CentiI32,
        Self::CentiU32,
        Self::LatLon,
        Self::Mode,
        Self::I64,
        Self::U64,
        Self::F16,
    ];

    /// The field type for a format character, or `None` if it is not one.
    pub const fn from_char(c: u8) -> Option<Self> {
        Some(match c {
            b'a' => Self::I16Array,
            b'b' => Self::I8,
            b'B' => Self::U8,
            b'h' => Self::I16,
            b'H' => Self::U16,
            b'i' => Self::I32,
            b'I' => Self::U32,
            b'f' => Self::F32,
            b'd' => Self::F64,
            b'n' => Self::Str4,
            b'N' => Self::Str16,
            b'Z' => Self::Str64,
            b'c' => Self::CentiI16,
            b'C' => Self::CentiU16,
            b'e' => Self::CentiI32,
            b'E' => Self::CentiU32,
            b'L' => Self::LatLon,
            b'M' => Self::Mode,
            b'q' => Self::I64,
            b'Q' => Self::U64,
            b'g' => Self::F16,
            _ => return None,
        })
    }

    /// The format character of this field type.
    pub const fn as_char(self) -> char {
        match self {
            Self::I16Array => 'a',
            Self::I8 => 'b',
            Self::U8 => 'B',
            Self::I16 => 'h',
            Self::U16 => 'H',
            Self::I32 => 'i',
            Self::U32 => 'I',
            Self::F32 => 'f',
            Self::F64 => 'd',
            Self::Str4 => 'n',
            Self::Str16 => 'N',
            Self::Str64 => 'Z',
            Self::CentiI16 => 'c',
            Self::CentiU16 => 'C',
            Self::CentiI32 => 'e',
            Self::CentiU32 => 'E',
            Self::LatLon => 'L',
            Self::Mode => 'M',
            Self::I64 => 'q',
            Self::U64 => 'Q',
            Self::F16 => 'g',
        }
    }

    /// Encoded size in bytes.
    pub const fn size(self) -> usize {
        match self {
            Self::I8 | Self::U8 | Self::Mode => 1,
            Self::I16 | Self::U16 | Self::CentiI16 | Self::CentiU16 | Self::F16 => 2,
            Self::I32
            | Self::U32
            | Self::F32
            | Self::CentiI32
            | Self::CentiU32
            | Self::LatLon
            | Self::Str4 => 4,
            Self::F64 | Self::I64 | Self::U64 => 8,
            Self::Str16 => 16,
            Self::I16Array | Self::Str64 => 64,
        }
    }

    /// The factor applied to the stored integer, for the scaled types.
    ///
    /// `c`, `C`, `e` and `E` return `0.01`, `L` returns `1e-7`. Other types
    /// return `None`.
    pub const fn scale(self) -> Option<f64> {
        match self {
            Self::CentiI16 | Self::CentiU16 | Self::CentiI32 | Self::CentiU32 => Some(0.01),
            Self::LatLon => Some(1e-7),
            _ => None,
        }
    }

    /// True for the NUL padded string types `n`, `N` and `Z`.
    pub const fn is_string(self) -> bool {
        matches!(self, Self::Str4 | Self::Str16 | Self::Str64)
    }
}

/// Why an `FMT` record was rejected.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FmtError {
    /// The payload is not [`FMT_PAYLOAD_LEN`] bytes long.
    PayloadSize(usize),
    /// The message name is empty or holds bytes other than ASCII letters,
    /// digits and underscores.
    BadName,
    /// The format string holds a character that is not a known field type.
    UnknownFormatChar(u8),
    /// The format string has more than [`MAX_FIELDS`] characters.
    TooManyFields(usize),
    /// The declared record length does not match the sizes of the fields.
    LengthMismatch {
        /// Record length declared in the `FMT` record.
        declared: usize,
        /// Record length computed from the format string, header included.
        computed: usize,
    },
    /// The column list is not valid UTF-8 or is longer than 64 bytes.
    BadColumns,
    /// The record redefines the `FMT` message type itself with a different layout.
    RedefinesFmt,
}

impl fmt::Display for FmtError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::PayloadSize(n) => {
                write!(f, "FMT payload is {n} bytes, expected {FMT_PAYLOAD_LEN}")
            }
            Self::BadName => f.write_str("message name is empty or not ASCII alphanumeric"),
            Self::UnknownFormatChar(c) => write!(f, "unknown format character 0x{c:02x}"),
            Self::TooManyFields(n) => write!(f, "{n} fields, at most {MAX_FIELDS} are allowed"),
            Self::LengthMismatch { declared, computed } => write!(
                f,
                "declared record length {declared} does not match the fields ({computed} bytes)"
            ),
            Self::BadColumns => f.write_str("column list is not valid UTF-8 or too long"),
            Self::RedefinesFmt => f.write_str("record redefines the FMT message type"),
        }
    }
}

impl std::error::Error for FmtError {}

/// One field of a message: its column name, type and position in the payload.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FieldDef {
    name: String,
    ty: FieldType,
    offset: usize,
}

impl FieldDef {
    /// Column name. Empty if the `FMT` record listed fewer names than fields.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Field type.
    pub fn ty(&self) -> FieldType {
        self.ty
    }

    /// Byte offset of the field inside the record payload.
    pub fn offset(&self) -> usize {
        self.offset
    }
}

/// The layout of one message type, built from an `FMT` record.
#[derive(Debug, Clone)]
pub struct FormatDef {
    type_id: u8,
    length: u8,
    name: String,
    format: String,
    columns: String,
    fields: Vec<FieldDef>,
    serial: u32,
    pub(crate) unit_ids: Option<String>,
    pub(crate) mult_ids: Option<String>,
}

impl FormatDef {
    /// Builds a layout from its parts and computes the record length.
    ///
    /// `format` is a string of format characters (see [`FieldType`]) and
    /// `columns` is the comma separated list of column names.
    pub fn new(type_id: u8, name: &str, format: &str, columns: &str) -> Result<Self, FmtError> {
        let types = parse_format(format.as_bytes())?;
        let computed = HEADER_LEN + types.iter().map(|t| t.size()).sum::<usize>();
        let Ok(length) = u8::try_from(computed) else {
            return Err(FmtError::LengthMismatch {
                declared: usize::from(u8::MAX),
                computed,
            });
        };
        check_name(name.as_bytes())?;
        if columns.len() > COLUMNS_LEN {
            return Err(FmtError::BadColumns);
        }
        Ok(Self::build(type_id, length, name, &types, columns))
    }

    /// Decodes the payload of an `FMT` record (the 86 bytes after the header).
    ///
    /// The record is rejected if the name is not ASCII, a format character is
    /// unknown, or the declared length does not match the format string.
    pub fn from_fmt_payload(payload: &[u8]) -> Result<Self, FmtError> {
        if payload.len() != FMT_PAYLOAD_LEN {
            return Err(FmtError::PayloadSize(payload.len()));
        }
        let (head, rest) = payload.split_at(2);
        let (name_raw, rest) = rest.split_at(NAME_LEN);
        let (format_raw, columns_raw) = rest.split_at(FORMAT_LEN);
        let type_id = head[0];
        let declared = head[1];

        let name = trim_nul(name_raw);
        check_name(name)?;
        let types = parse_format(trim_nul(format_raw))?;
        let computed = HEADER_LEN + types.iter().map(|t| t.size()).sum::<usize>();
        if computed != usize::from(declared) {
            return Err(FmtError::LengthMismatch {
                declared: usize::from(declared),
                computed,
            });
        }
        let columns =
            std::str::from_utf8(trim_nul(columns_raw)).map_err(|_| FmtError::BadColumns)?;
        // check_name accepted only ASCII, so this cannot fail.
        let name = std::str::from_utf8(name).map_err(|_| FmtError::BadName)?;
        Ok(Self::build(type_id, declared, name, &types, columns))
    }

    /// The built-in layout of the `FMT` record itself.
    pub fn fmt_of_fmt() -> Self {
        Self::build(
            FMT_TYPE,
            FMT_LENGTH as u8,
            "FMT",
            &[
                FieldType::U8,
                FieldType::U8,
                FieldType::Str4,
                FieldType::Str16,
                FieldType::Str64,
            ],
            "Type,Length,Name,Format,Columns",
        )
    }

    fn build(type_id: u8, length: u8, name: &str, types: &[FieldType], columns: &str) -> Self {
        let mut names = columns.split(',');
        let mut offset = 0;
        let fields = types
            .iter()
            .map(|&ty| {
                let field = FieldDef {
                    name: names.next().unwrap_or("").trim().to_owned(),
                    ty,
                    offset,
                };
                offset += ty.size();
                field
            })
            .collect();
        Self {
            type_id,
            length,
            name: name.to_owned(),
            format: types.iter().map(|t| t.as_char()).collect(),
            columns: columns.to_owned(),
            fields,
            serial: 0,
            unit_ids: None,
            mult_ids: None,
        }
    }

    /// Message type id (the third byte of every record of this type).
    pub fn type_id(&self) -> u8 {
        self.type_id
    }

    /// Total record length in bytes, header included.
    pub fn length(&self) -> usize {
        usize::from(self.length)
    }

    /// Payload length in bytes (record length without the header).
    pub fn payload_len(&self) -> usize {
        usize::from(self.length) - HEADER_LEN
    }

    /// Message name, for example `"IMU"`.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Format string, one character per field.
    pub fn format(&self) -> &str {
        &self.format
    }

    /// Comma separated column names, as written in the log.
    pub fn columns(&self) -> &str {
        &self.columns
    }

    /// The fields in payload order.
    pub fn fields(&self) -> &[FieldDef] {
        &self.fields
    }

    /// Index of the field with the given column name.
    pub fn field_index(&self, name: &str) -> Option<usize> {
        self.fields.iter().position(|f| f.name == name)
    }

    /// A number that identifies this definition within one [`Reader`](crate::Reader).
    ///
    /// Every time a message type is defined or redefined with a different
    /// layout the reader hands out a new serial, so cached column indices can
    /// be keyed on it. A repeated identical `FMT` record keeps the serial.
    /// Layouts built outside a reader have serial 0, as does the built-in
    /// `FMT` layout.
    pub fn serial(&self) -> u32 {
        self.serial
    }

    /// Unit ids from the matching `FMTU` record, one character per field.
    pub fn unit_ids(&self) -> Option<&str> {
        self.unit_ids.as_deref()
    }

    /// Multiplier ids from the matching `FMTU` record, one character per field.
    pub fn mult_ids(&self) -> Option<&str> {
        self.mult_ids.as_deref()
    }

    /// True if both definitions describe the same message layout.
    pub fn same_layout(&self, other: &FormatDef) -> bool {
        self.type_id == other.type_id
            && self.length == other.length
            && self.name == other.name
            && self.format == other.format
            && self.columns == other.columns
    }

    pub(crate) fn set_serial(&mut self, serial: u32) {
        self.serial = serial;
    }

    /// Encodes this layout as an `FMT` payload (the inverse of
    /// [`from_fmt_payload`](Self::from_fmt_payload)).
    pub fn to_fmt_payload(&self) -> [u8; FMT_PAYLOAD_LEN] {
        let mut out = [0u8; FMT_PAYLOAD_LEN];
        out[0] = self.type_id;
        out[1] = self.length;
        copy_padded(&mut out[2..2 + NAME_LEN], self.name.as_bytes());
        copy_padded(&mut out[6..6 + FORMAT_LEN], self.format.as_bytes());
        copy_padded(&mut out[22..22 + COLUMNS_LEN], self.columns.as_bytes());
        out
    }
}

fn copy_padded(dst: &mut [u8], src: &[u8]) {
    let n = dst.len().min(src.len());
    dst[..n].copy_from_slice(&src[..n]);
}

fn parse_format(format: &[u8]) -> Result<Vec<FieldType>, FmtError> {
    if format.len() > MAX_FIELDS {
        return Err(FmtError::TooManyFields(format.len()));
    }
    format
        .iter()
        .map(|&c| FieldType::from_char(c).ok_or(FmtError::UnknownFormatChar(c)))
        .collect()
}

fn check_name(name: &[u8]) -> Result<(), FmtError> {
    let ok = !name.is_empty()
        && name.len() <= NAME_LEN
        && name.iter().all(|b| b.is_ascii_alphanumeric() || *b == b'_');
    if ok {
        Ok(())
    } else {
        Err(FmtError::BadName)
    }
}

/// Cuts a byte string at its first NUL byte.
pub(crate) fn trim_nul(bytes: &[u8]) -> &[u8] {
    match bytes.iter().position(|&b| b == 0) {
        Some(end) => &bytes[..end],
        None => bytes,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn widths_match_ardupilot() {
        let expected = [
            ('a', 64),
            ('b', 1),
            ('B', 1),
            ('h', 2),
            ('H', 2),
            ('i', 4),
            ('I', 4),
            ('f', 4),
            ('d', 8),
            ('n', 4),
            ('N', 16),
            ('Z', 64),
            ('c', 2),
            ('C', 2),
            ('e', 4),
            ('E', 4),
            ('L', 4),
            ('M', 1),
            ('q', 8),
            ('Q', 8),
            ('g', 2),
        ];
        assert_eq!(expected.len(), FieldType::ALL.len());
        for (c, size) in expected {
            let ty = FieldType::from_char(c as u8).unwrap();
            assert_eq!(ty.size(), size, "size of {c}");
            assert_eq!(ty.as_char(), c);
        }
        for ty in FieldType::ALL {
            assert_eq!(FieldType::from_char(ty.as_char() as u8), Some(ty));
        }
    }

    #[test]
    fn scale_factors() {
        for c in ['c', 'C', 'e', 'E'] {
            assert_eq!(FieldType::from_char(c as u8).unwrap().scale(), Some(0.01));
        }
        assert_eq!(FieldType::LatLon.scale(), Some(1e-7));
        assert_eq!(FieldType::F32.scale(), None);
        assert_eq!(FieldType::Mode.scale(), None);
    }

    #[test]
    fn unknown_chars_are_rejected() {
        for c in [b'x', b'z', b'0', b' ', b'A', 0xff] {
            assert_eq!(FieldType::from_char(c), None);
        }
    }

    #[test]
    fn fmt_of_fmt_round_trips() {
        let fmt = FormatDef::fmt_of_fmt();
        assert_eq!(fmt.length(), FMT_LENGTH);
        assert_eq!(fmt.payload_len(), FMT_PAYLOAD_LEN);
        assert_eq!(fmt.format(), "BBnNZ");
        let again = FormatDef::from_fmt_payload(&fmt.to_fmt_payload()).unwrap();
        assert!(again.same_layout(&fmt));
        assert_eq!(again.fields(), fmt.fields());
    }

    #[test]
    fn offsets_follow_field_sizes() {
        let def = FormatDef::new(
            7,
            "IMU",
            "QBffffffIIfBBHH",
            "TimeUS,I,GyrX,GyrY,GyrZ,AccX,AccY,AccZ,EG,EA,T,GH,AH,GHz,AHz",
        )
        .unwrap();
        assert_eq!(def.length(), 3 + 8 + 1 + 24 + 8 + 4 + 2 + 4);
        assert_eq!(def.field_index("AccX"), Some(5));
        assert_eq!(def.fields()[5].offset(), 8 + 1 + 12);
        assert_eq!(def.fields()[14].name(), "AHz");
        assert_eq!(def.field_index("Nope"), None);
    }

    #[test]
    fn missing_column_names_become_empty() {
        let def = FormatDef::new(9, "X", "BBB", "A,B").unwrap();
        assert_eq!(def.fields().len(), 3);
        assert_eq!(def.fields()[2].name(), "");
        let def = FormatDef::new(9, "X", "B", "A,B,C").unwrap();
        assert_eq!(def.fields().len(), 1);
    }

    #[test]
    fn malformed_fmt_payloads_are_rejected() {
        let good = FormatDef::new(20, "BAT", "QBf", "TimeUS,Inst,Volt")
            .unwrap()
            .to_fmt_payload();
        assert!(FormatDef::from_fmt_payload(&good).is_ok());

        assert_eq!(
            FormatDef::from_fmt_payload(&good[..50]).unwrap_err(),
            FmtError::PayloadSize(50)
        );

        let mut bad = good;
        bad[1] = 99;
        assert_eq!(
            FormatDef::from_fmt_payload(&bad).unwrap_err(),
            FmtError::LengthMismatch {
                declared: 99,
                computed: 16
            }
        );

        let mut bad = good;
        bad[7] = b'x';
        assert_eq!(
            FormatDef::from_fmt_payload(&bad).unwrap_err(),
            FmtError::UnknownFormatChar(b'x')
        );

        let mut bad = good;
        bad[2] = 0;
        assert_eq!(
            FormatDef::from_fmt_payload(&bad).unwrap_err(),
            FmtError::BadName
        );

        let mut bad = good;
        bad[3] = 0xfe;
        assert_eq!(
            FormatDef::from_fmt_payload(&bad).unwrap_err(),
            FmtError::BadName
        );

        let mut bad = good;
        bad[30] = 0xff;
        assert_eq!(
            FormatDef::from_fmt_payload(&bad).unwrap_err(),
            FmtError::BadColumns
        );
    }

    #[test]
    fn new_rejects_oversized_layouts() {
        assert!(matches!(
            FormatDef::new(1, "BIG", "ZZZZ", "A,B,C,D"),
            Err(FmtError::LengthMismatch { .. })
        ));
        assert!(matches!(
            FormatDef::new(1, "TOOLONG", "B", "A"),
            Err(FmtError::BadName)
        ));
        assert!(matches!(
            FormatDef::new(1, "X", "BBBBBBBBBBBBBBBBB", ""),
            Err(FmtError::TooManyFields(17))
        ));
    }

    #[test]
    fn error_display_is_plain_text() {
        let text = FmtError::LengthMismatch {
            declared: 9,
            computed: 12,
        }
        .to_string();
        assert!(text.contains('9') && text.contains("12"));
        assert!(FmtError::UnknownFormatChar(b'x').to_string().contains("78"));
    }
}
