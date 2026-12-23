//! `binlog`: summary, flight-health and export for ArduPilot DataFlash logs.

#![forbid(unsafe_code)]

use std::io::{self, Write};
use std::process::ExitCode;

fn main() -> ExitCode {
    let mut stdout = io::stdout().lock();
    let mut stderr = io::stderr().lock();
    // `std::env::args` panics on an argument that is not valid Unicode,
    // which a file name can be on every platform.
    let mut args: Vec<String> = Vec::new();
    for arg in std::env::args_os().skip(1) {
        match arg.into_string() {
            Ok(arg) => args.push(arg),
            Err(arg) => {
                let _ = writeln!(
                    stderr,
                    "binlog: argument is not valid Unicode: '{}'",
                    binlog_cli::common::sanitize_text(&arg.to_string_lossy())
                );
                return ExitCode::from(binlog_cli::cli::EXIT_USAGE);
            }
        }
    }
    ExitCode::from(binlog_cli::cli::run(&args, &mut stdout, &mut stderr))
}
