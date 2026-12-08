//! Parses a log several times in process and prints the parser throughput.
//!
//! ```text
//! cargo run --release -p binlog-core --example throughput -- flight.bin [runs]
//! ```
//!
//! Every pass walks all records and reads the first field of each one, so
//! the figure covers framing, schema handling and a field decode, without
//! process start-up or file reading.

use std::process::ExitCode;
use std::time::Instant;

use binlog_core::Reader;

fn main() -> ExitCode {
    let mut args = std::env::args().skip(1);
    let Some(path) = args.next() else {
        eprintln!("usage: throughput <file.bin> [runs]");
        return ExitCode::from(2);
    };
    let runs = args
        .next()
        .and_then(|n| n.parse().ok())
        .unwrap_or(5usize)
        .max(1);
    let data = match std::fs::read(&path) {
        Ok(data) => data,
        Err(err) => {
            eprintln!("cannot read {path}: {err}");
            return ExitCode::FAILURE;
        }
    };

    let mut seconds = Vec::with_capacity(runs);
    let mut records = 0u64;
    let mut checksum = 0u64;
    // One extra pass first: it warms the caches and is not measured.
    for pass in 0..=runs {
        let start = Instant::now();
        let mut reader = Reader::new(&data);
        let mut sum = 0u64;
        while let Some(record) = reader.next_record() {
            sum = sum.wrapping_add(record.u64(0).unwrap_or(0));
        }
        let elapsed = start.elapsed().as_secs_f64();
        records = reader.stats().records_parsed;
        checksum = sum;
        if pass > 0 {
            seconds.push(elapsed);
        }
    }
    seconds.sort_by(f64::total_cmp);
    let median = seconds[seconds.len() / 2];
    let megabytes = data.len() as f64 / 1e6;
    println!(
        "{} bytes, {records} records, {runs} runs (first field checksum {checksum:#x})",
        data.len()
    );
    println!(
        "median {:.3} ms  min {:.3} ms  max {:.3} ms",
        median * 1e3,
        seconds[0] * 1e3,
        seconds[seconds.len() - 1] * 1e3
    );
    println!(
        "{:.0} MB/s  {:.1} million records/s",
        megabytes / median,
        records as f64 / median / 1e6
    );
    ExitCode::SUCCESS
}
