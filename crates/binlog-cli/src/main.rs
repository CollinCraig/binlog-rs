//! `binlog`: summary, flight-health and export for ArduPilot DataFlash logs.

#![forbid(unsafe_code)]

use std::io;
use std::process::ExitCode;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut stdout = io::stdout().lock();
    let mut stderr = io::stderr().lock();
    ExitCode::from(binlog_cli::cli::run(&args, &mut stdout, &mut stderr))
}
