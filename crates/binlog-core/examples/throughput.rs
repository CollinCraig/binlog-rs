//! Parses a log several times in process and prints the parser throughput.
//!
//! ```text
//! cargo run --release -p binlog-core --example throughput -- flight.bin [runs] [--all-fields] [--json]
//! ```
//!
//! By default every pass walks all records and reads the first field of each
//! one, so the figure covers framing, schema handling and a field decode.
//! With `--all-fields` every pass decodes every field of every record
//! (numbers, scaled numbers, strings with their UTF-8 check, arrays), which
//! is the work `pymavlink`'s `recv_msg` loop does. Neither mode includes
//! process start-up or reading the file. `--json` prints one JSON object
//! instead of text, for `benchmarks/compare_pymavlink.py`.

use std::hint::black_box;
use std::process::ExitCode;
use std::time::Instant;

use binlog_core::{Reader, Value};

fn main() -> ExitCode {
    let mut path = None;
    let mut runs = 5usize;
    let mut all_fields = false;
    let mut json = false;
    for arg in std::env::args().skip(1) {
        match arg.as_str() {
            "--all-fields" => all_fields = true,
            "--json" => json = true,
            _ if path.is_none() => path = Some(arg),
            _ => match arg.parse::<usize>() {
                Ok(n) => runs = n.max(1),
                Err(_) => {
                    eprintln!("usage: throughput <file.bin> [runs] [--all-fields] [--json]");
                    return ExitCode::from(2);
                }
            },
        }
    }
    let Some(path) = path else {
        eprintln!("usage: throughput <file.bin> [runs] [--all-fields] [--json]");
        return ExitCode::from(2);
    };
    let data = match std::fs::read(&path) {
        Ok(data) => data,
        Err(err) => {
            eprintln!("cannot read {path}: {err}");
            return ExitCode::FAILURE;
        }
    };

    let mut seconds = Vec::with_capacity(runs);
    let mut records = 0u64;
    let mut fields = 0u64;
    let mut checksum = 0u64;
    // One extra pass first: it warms the caches and is not measured.
    for pass in 0..=runs {
        let start = Instant::now();
        let mut reader = Reader::new(&data);
        let mut sum = 0u64;
        let mut decoded = 0u64;
        while let Some(record) = reader.next_record() {
            if all_fields {
                for (_, value) in record.values() {
                    decoded += 1;
                    sum = sum.wrapping_add(fold(value));
                }
            } else {
                decoded += 1;
                sum = sum.wrapping_add(record.u64(0).unwrap_or(0));
            }
        }
        let elapsed = start.elapsed().as_secs_f64();
        records = reader.stats().records_parsed;
        fields = black_box(decoded);
        checksum = black_box(sum);
        if pass > 0 {
            seconds.push(elapsed);
        }
    }
    seconds.sort_by(f64::total_cmp);
    let median = seconds[seconds.len() / 2];
    let megabytes = data.len() as f64 / 1e6;
    if json {
        let samples: Vec<String> = seconds.iter().map(|s| format!("{s:.9}")).collect();
        println!(
            "{{\"bytes\":{},\"records\":{records},\"fields\":{fields},\"all_fields\":{all_fields},\
             \"checksum\":{checksum},\"samples_seconds_sorted\":[{}]}}",
            data.len(),
            samples.join(",")
        );
        return ExitCode::SUCCESS;
    }
    let mode = if all_fields {
        "all fields"
    } else {
        "first field"
    };
    println!(
        "{} bytes, {records} records, {fields} fields decoded per pass ({mode}), {runs} runs \
         (checksum {checksum:#x})",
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

/// Folds a decoded value into the checksum, so the decode cannot be
/// optimized away.
fn fold(value: Option<Value<'_>>) -> u64 {
    match value {
        None => 0,
        Some(Value::Int(v)) => v as u64,
        Some(Value::UInt(v)) => v,
        Some(Value::F32(v)) => u64::from(v.to_bits()),
        Some(Value::F64(v)) => v.to_bits(),
        Some(Value::Str(s)) => s.len() as u64,
        Some(Value::Bytes(b)) => b.len() as u64,
        Some(Value::I16Array(a)) => a.iter().map(|x| x as u64).fold(0, u64::wrapping_add),
    }
}
