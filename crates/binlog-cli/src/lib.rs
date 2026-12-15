//! The `binlog` command line tool and its analytics engine.
//!
//! * [`summary`]: what is in a log (counts, duration, modes, errors, events).
//! * [`health`]: vibration, estimator and battery checks with verdicts.
//! * [`diff`]: the health of two flights side by side, with regressions.
//! * [`export`]: streaming CSV and JSON Lines export.
//! * [`fft`]: the radix-2 FFT and Welch estimator behind the vibration
//!   spectrum.
//!
//! Parsing is done by the `binlog_core` crate. Everything here works on a
//! log image in memory and is usable as a library; [`cli::run`] is the
//! entry point of the binary.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub mod cli;
pub mod common;
pub mod diff;
pub mod export;
pub mod fft;
pub mod health;
pub mod names;
pub mod summary;

pub use common::{Verdict, SCHEMA_VERSION};
