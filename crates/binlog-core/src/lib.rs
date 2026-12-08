//! Zero-copy parser for ArduPilot DataFlash (`.bin`) logs.
//!
//! A DataFlash log is a flat stream of records. Every record starts with the
//! two sync bytes `0xA3 0x95` and a one-byte message type. The layout of each
//! message type is described in the log itself by `FMT` records (type 128),
//! so the parser learns the schema while it reads.
//!
//! This crate reads such a log from a `&[u8]` without copying it:
//!
//! * [`Reader`] walks the byte slice and hands out one [`Record`] at a time.
//! * A [`Record`] borrows its payload from the input slice and its schema
//!   ([`FormatDef`]) from the reader. Field access decodes straight from the
//!   payload bytes. No heap allocation happens per record.
//! * Damaged logs are expected. A record cut off by a power loss, garbage in
//!   the middle of the file, an unknown message type or a malformed `FMT`
//!   record never panics. The reader resynchronises on the next plausible
//!   record and counts what it skipped in [`ParseStats`].
//!
//! The crate has no dependencies and contains no `unsafe` code.
//!
//! # Example
//!
//! ```
//! use binlog_core::synth::{LogBuilder, Val};
//! use binlog_core::Reader;
//!
//! // Build a tiny log in memory. Real code would read a `.bin` file instead.
//! let mut log = LogBuilder::new();
//! log.add_format(10, "BAT", "QBff", "TimeUS,Inst,Volt,Curr").unwrap();
//! log.add_record(10, &[Val::UInt(1_000_000), Val::UInt(0), Val::Float(12.5), Val::Float(8.0)])
//!     .unwrap();
//! let bytes = log.finish();
//!
//! let mut reader = Reader::new(&bytes);
//! let mut volts = Vec::new();
//! while let Some(record) = reader.next_record() {
//!     if record.name() == "BAT" {
//!         volts.push(record.get("Volt").and_then(|v| v.as_f64()).unwrap());
//!     }
//! }
//! assert_eq!(volts, [12.5]);
//! assert_eq!(reader.stats().records_parsed, 3); // FMT of FMT, FMT of BAT, BAT
//! ```
//!
//! For hot loops resolve the column index once with
//! [`FormatDef::field_index`] and use the indexed accessors
//! ([`Record::f64`], [`Record::u64`], ...). [`FormatDef::serial`] changes
//! whenever a message type is redefined, which makes it a cheap cache key.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod format;
mod reader;
mod record;
pub mod synth;

pub use format::{
    FieldDef, FieldType, FmtError, FormatDef, FMT_LENGTH, FMT_PAYLOAD_LEN, FMT_TYPE, HEAD1, HEAD2,
    HEADER_LEN, MAX_FIELDS,
};
pub use reader::{ParseStats, Reader};
pub use record::{I16Array, Record, Value};
