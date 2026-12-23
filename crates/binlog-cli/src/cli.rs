//! Command line parsing and the four commands.

use std::fmt;
use std::fs::File;
use std::io::{self, BufWriter, Read, Write};

use crate::common::sanitize_text;
use crate::diff::{self, DiffOptions, DEFAULT_TOLERANCE_PCT, MAX_TOLERANCE_PCT};
use crate::export::{export, ExportError, ExportFormat};
use crate::health::battery::{BatteryProfile, PROFILE_NAMES};
use crate::health::{self, HealthOptions};
use crate::summary;

/// Exit code for success.
pub const EXIT_OK: u8 = 0;
/// Exit code when the input could not be read or the output not written.
pub const EXIT_FAILURE: u8 = 1;
/// Exit code for a command line that could not be understood.
pub const EXIT_USAGE: u8 = 2;
/// Exit code when `--strict` sees a `combined` warning or failure.
pub const EXIT_STRICT: u8 = 3;
/// Exit code of `binlog diff` when the candidate regressed.
pub const EXIT_REGRESSION: u8 = 3;

/// Buffer size of the export writer.
const OUTPUT_BUFFER: usize = 256 * 1024;

/// The help text printed by `binlog --help`.
pub const USAGE: &str = "\
binlog: fast reader for ArduPilot DataFlash (.bin) logs

USAGE:
    binlog summary <file.bin> [--json]
    binlog health  <file.bin> [--battery <profile>] [--cells <N>] [--json] [--strict]
    binlog diff    <baseline.bin> <candidate.bin> [--tolerance <PCT>]
                   [--battery <profile>] [--cells <N>] [--json]
    binlog export  <file.bin> --type <TYPE[,TYPE...]> --format <csv|jsonl> [--output <path>]

COMMANDS:
    summary   File size, parse and recovery statistics, record counts per message
              type, flight duration, mode transitions, errors, events, parameters.
    health    Vibration (VIBE, IMU, accelerometer FFT), EKF (XKF4/NKF4), battery
              (BAT/CURR), and triage (compass, timeline, dips, PWM) verdicts.
    diff      Health of two flights side by side: verdicts, vibration and FFT
              peaks, EKF innovations, battery resistance and sag, error, mode
              and event counts, parameter changes. Exits with 3 if the
              candidate regressed against the baseline.
    export    Records of one or more message types as CSV or JSON Lines.

OPTIONS:
    --json               Print the report as JSON (summary, health, diff).
    --strict             Exit 3 if the combined verdict (core + triage) warns or fails.
    --tolerance <PCT>    diff: relative change a metric may show before it
                         counts, in percent (0 to 1000). Default: 25.
    --battery <profile>  Battery limits: lipo, liion, lipo-4s, liion-4s-21700.
                         Default: lipo.
    --cells <N>          Cell count. Default: from the profile, else detected from
                         the highest voltage in the log.
    --type <TYPES>       Message types to export, comma separated (for example
                         BAT or IMU,VIBE). CSV takes exactly one type.
    --format <FORMAT>    csv or jsonl.
    --output <path>      Write the export to a file instead of standard output
                         (must be a different file from the input log).
    -h, --help           Print this help.
    -V, --version        Print the version.

EXIT CODES:
    0  success (diff: no regression)    1  input or output error
    2  invalid command line
    3  strict combined warning/failure, or diff: the candidate regressed
";

/// A parsed command line.
#[derive(Debug, Clone, PartialEq)]
pub enum Command {
    /// `binlog summary`.
    Summary {
        /// Log file.
        file: String,
        /// Print JSON instead of text.
        json: bool,
    },
    /// `binlog health`.
    Health {
        /// Log file.
        file: String,
        /// Battery profile and cell count.
        options: HealthOptions,
        /// Return exit code 3 when `combined` warns or fails.
        strict: bool,
        /// Print JSON instead of text.
        json: bool,
    },
    /// `binlog diff`.
    Diff {
        /// Log of the flight to compare against.
        baseline: String,
        /// Log of the flight under test.
        candidate: String,
        /// Tolerance, battery profile and cell count.
        options: DiffOptions,
        /// Print JSON instead of text.
        json: bool,
    },
    /// `binlog export`.
    Export {
        /// Log file.
        file: String,
        /// Message types to export.
        types: Vec<String>,
        /// Output format.
        format: ExportFormat,
        /// Output file, standard output if absent.
        output: Option<String>,
    },
    /// `--help`.
    Help,
    /// `--version`.
    Version,
}

/// A command line that could not be understood.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UsageError(pub String);

impl fmt::Display for UsageError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for UsageError {}

fn usage<T>(message: impl Into<String>) -> Result<T, UsageError> {
    Err(UsageError(message.into()))
}

/// Parses the arguments after the program name.
pub fn parse(args: &[String]) -> Result<Command, UsageError> {
    let Some(command) = args.first() else {
        return usage("no command given");
    };
    match command.as_str() {
        "-h" | "--help" | "help" => return Ok(Command::Help),
        "-V" | "--version" => return Ok(Command::Version),
        "summary" | "health" | "diff" | "export" => {}
        other => return usage(format!("unknown command '{other}'")),
    }

    let mut files: Vec<String> = Vec::new();
    let mut strict = false;
    let mut json = false;
    let mut tolerance: Option<String> = None;
    let mut battery: Option<String> = None;
    let mut cells: Option<String> = None;
    let mut types: Option<String> = None;
    let mut format: Option<String> = None;
    let mut output: Option<String> = None;

    let mut rest = args[1..].iter();
    while let Some(arg) = rest.next() {
        // Accept both "--flag value" and "--flag=value".
        let (flag, inline) = match arg.split_once('=') {
            Some((flag, value)) if flag.starts_with("--") => (flag, Some(value.to_owned())),
            _ => (arg.as_str(), None),
        };
        let allowed: &[&str] = match command.as_str() {
            "summary" => &["--json"],
            "health" => &["--strict", "--json", "--battery", "--cells"],
            "diff" => &["--json", "--battery", "--cells", "--tolerance"],
            _ => &["--type", "--format", "--output"],
        };
        match flag {
            "-h" | "--help" => return Ok(Command::Help),
            _ if flag.starts_with('-') && flag.len() > 1 && !allowed.contains(&flag) => {
                return usage(format!("unknown option '{flag}' for '{command}'"));
            }
            "--strict" if inline.is_none() => strict = true,
            "--strict" => return usage("--strict takes no value"),
            "--json" => {
                if inline.is_some() {
                    return usage("--json takes no value");
                }
                json = true;
            }
            "--battery" | "--cells" | "--tolerance" | "--type" | "--format" | "--output" => {
                let value = match inline.or_else(|| rest.next().cloned()) {
                    Some(value) => value,
                    None => return usage(format!("{flag} needs a value")),
                };
                let slot = match flag {
                    "--battery" => &mut battery,
                    "--cells" => &mut cells,
                    "--tolerance" => &mut tolerance,
                    "--type" => &mut types,
                    "--format" => &mut format,
                    _ => &mut output,
                };
                if slot.replace(value).is_some() {
                    return usage(format!("{flag} given more than once"));
                }
            }
            _ => {
                let wanted = if command == "diff" { 2 } else { 1 };
                if files.len() == wanted {
                    return usage(format!("unexpected argument '{arg}'"));
                }
                files.push(arg.clone());
            }
        }
    }
    let mut files = files.into_iter();
    let Some(file) = files.next() else {
        return usage(match command.as_str() {
            "diff" => String::from("'diff' needs two log files: <baseline.bin> <candidate.bin>"),
            _ => format!("'{command}' needs a log file"),
        });
    };

    let health_options = |battery: Option<String>, cells: Option<String>| {
        let name = battery.as_deref().unwrap_or("lipo");
        let Some(profile) = BatteryProfile::by_name(name) else {
            return usage(format!(
                "unknown battery profile '{name}': choose from {}",
                PROFILE_NAMES.join(", ")
            ));
        };
        let cells = match cells {
            None => None,
            Some(text) => match text.parse::<u32>() {
                Ok(n) if (1..=32).contains(&n) => Some(n),
                _ => {
                    return usage(format!(
                        "--cells must be a number from 1 to 32, got '{text}'"
                    ))
                }
            },
        };
        Ok(HealthOptions { profile, cells })
    };

    match command.as_str() {
        "summary" => Ok(Command::Summary { file, json }),
        "health" => Ok(Command::Health {
            file,
            options: health_options(battery, cells)?,
            strict,
            json,
        }),
        "diff" => {
            let Some(candidate) = files.next() else {
                return usage("'diff' needs two log files: <baseline.bin> <candidate.bin>");
            };
            let tolerance_pct = match tolerance {
                None => DEFAULT_TOLERANCE_PCT,
                Some(text) => match text.trim_end_matches('%').parse::<f64>() {
                    Ok(pct) if (0.0..=MAX_TOLERANCE_PCT).contains(&pct) => pct,
                    _ => {
                        return usage(format!(
                            "--tolerance must be a percentage from 0 to {MAX_TOLERANCE_PCT}, \
                             got '{text}'"
                        ))
                    }
                },
            };
            Ok(Command::Diff {
                baseline: file,
                candidate,
                options: DiffOptions {
                    health: health_options(battery, cells)?,
                    tolerance_pct,
                },
                json,
            })
        }
        _ => {
            let Some(types) = types else {
                return usage("export needs --type <TYPE[,TYPE...]>");
            };
            // A type given twice is one type. Its second entry would match
            // no records and draw a false "no records" warning.
            let mut unique: Vec<String> = Vec::new();
            for name in types.split(',').map(str::trim) {
                if !name.is_empty() && !unique.iter().any(|t| t == name) {
                    unique.push(name.to_owned());
                }
            }
            let types = unique;
            if types.is_empty() {
                return usage("--type needs at least one message type");
            }
            let Some(format) = format else {
                return usage("export needs --format <csv|jsonl>");
            };
            let Some(format) = ExportFormat::from_name(&format) else {
                return usage(format!("unknown format '{format}': choose csv or jsonl"));
            };
            if format == ExportFormat::Csv && types.len() != 1 {
                return usage(ExportError::CsvNeedsOneType(types.len()).to_string());
            }
            Ok(Command::Export {
                file,
                types,
                format,
                output,
            })
        }
    }
}

// Diagnostics pass paths, type names and other text taken from the command
// line through `sanitize_text`, like the text reports: a file name can hold
// escape sequences too.

fn read_log(path: &str, stderr: &mut dyn Write) -> Option<Vec<u8>> {
    match std::fs::read(path) {
        Ok(data) => Some(data),
        Err(err) => {
            let path = sanitize_text(path);
            let _ = writeln!(stderr, "binlog: cannot read {path}: {err}");
            None
        }
    }
}

fn read_export_input(path: &str, _to_file: bool) -> io::Result<(File, Vec<u8>)> {
    let mut options = File::options();
    options.read(true);
    #[cfg(windows)]
    if _to_file {
        use std::os::windows::fs::OpenOptionsExt;
        // FILE_SHARE_READ only. Keep this handle alive while opening the
        // destination so Windows rejects writes through any alias.
        options.share_mode(1);
    }
    let mut input = options.open(path)?;
    let mut data = Vec::new();
    input.read_to_end(&mut data)?;
    Ok((input, data))
}

// None denotes a confirmed input alias.
fn open_export_output(_input: &File, path: &str) -> io::Result<Option<File>> {
    #[cfg(not(any(unix, windows)))]
    return File::create_new(path).map(Some);

    #[cfg(any(unix, windows))]
    {
        // Check and truncate the same open handle, never reopen by name.
        let output = File::options()
            .write(true)
            .create(true)
            .truncate(false)
            .open(path)?;
        let dest = output.metadata();
        // ERROR_INVALID_FUNCTION: a device such as NUL, which has no file
        // information and nothing to truncate.
        #[cfg(windows)]
        if matches!(&dest, Err(err) if err.raw_os_error() == Some(1)) {
            return Ok(Some(output));
        }
        let dest = dest?;
        #[cfg(unix)]
        {
            use std::os::unix::fs::MetadataExt;
            let src = _input.metadata()?;
            if (src.dev(), src.ino()) == (dest.dev(), dest.ino()) {
                return Ok(None);
            }
        }
        if dest.is_file() {
            output.set_len(0)?;
        }
        Ok(Some(output))
    }
}

/// Writes to standard output. A closed pipe (`binlog ... | head`) is a
/// normal way for the reader to stop and counts as success.
fn finish(result: io::Result<()>, stderr: &mut dyn Write) -> u8 {
    match result {
        Ok(()) => EXIT_OK,
        Err(err) if err.kind() == io::ErrorKind::BrokenPipe => EXIT_OK,
        Err(err) => {
            let _ = writeln!(stderr, "binlog: write failed: {err}");
            EXIT_FAILURE
        }
    }
}

fn print_json<T: serde::Serialize>(report: &T, stdout: &mut dyn Write) -> io::Result<()> {
    // Buffered: a locked standard output flushes at every line break, and
    // pretty JSON breaks the line after every field, which made a large
    // report one system call per line.
    let mut writer = BufWriter::with_capacity(OUTPUT_BUFFER, stdout);
    serde_json::to_writer_pretty(&mut writer, report).map_err(io::Error::from)?;
    writer.write_all(b"\n")?;
    writer.flush()
}

/// Runs a command line and returns the process exit code.
///
/// `args` are the arguments after the program name. Reports go to `stdout`,
/// diagnostics to `stderr`.
pub fn run(args: &[String], stdout: &mut dyn Write, stderr: &mut dyn Write) -> u8 {
    let command = match parse(args) {
        Ok(command) => command,
        Err(err) => {
            let err = err.to_string();
            let _ = writeln!(stderr, "binlog: {}\n\n{USAGE}", sanitize_text(&err));
            return EXIT_USAGE;
        }
    };
    match command {
        // Flushed here, like every report, so that a write error is seen
        // and turned into an exit code instead of being lost at exit.
        Command::Help => finish(
            stdout
                .write_all(USAGE.as_bytes())
                .and_then(|()| stdout.flush()),
            stderr,
        ),
        Command::Version => finish(
            writeln!(stdout, "binlog {}", env!("CARGO_PKG_VERSION")).and_then(|()| stdout.flush()),
            stderr,
        ),
        Command::Summary { file, json } => {
            let Some(data) = read_log(&file, stderr) else {
                return EXIT_FAILURE;
            };
            let report = summary::summarize(&data, &file);
            let result = if json {
                print_json(&report, stdout)
            } else {
                stdout
                    .write_all(summary::render_text(&report).as_bytes())
                    .and_then(|()| stdout.flush())
            };
            finish(result, stderr)
        }
        Command::Health {
            file,
            options,
            strict,
            json,
        } => {
            let Some(data) = read_log(&file, stderr) else {
                return EXIT_FAILURE;
            };
            let report = health::analyze(&data, &file, &options);
            let result = if json {
                print_json(&report, stdout)
            } else {
                stdout
                    .write_all(health::render_text(&report).as_bytes())
                    .and_then(|()| stdout.flush())
            };
            let status = finish(result, stderr);
            if status == EXIT_OK && strict && report.combined >= crate::Verdict::Warn {
                EXIT_STRICT
            } else {
                status
            }
        }
        Command::Diff {
            baseline,
            candidate,
            options,
            json,
        } => {
            let Some(baseline_data) = read_log(&baseline, stderr) else {
                return EXIT_FAILURE;
            };
            let Some(candidate_data) = read_log(&candidate, stderr) else {
                return EXIT_FAILURE;
            };
            let report = diff::compare(
                &baseline_data,
                &baseline,
                &candidate_data,
                &candidate,
                &options,
            );
            // A file without a single record is not a log. Comparing it
            // would find "no regression" in nothing, so it is an input
            // error rather than a pass.
            for side in [&report.baseline, &report.candidate] {
                if side.parse.records_parsed == 0 {
                    let _ = writeln!(
                        stderr,
                        "binlog: {} holds no DataFlash records: nothing to compare",
                        sanitize_text(&side.file.path)
                    );
                    return EXIT_FAILURE;
                }
            }
            let result = if json {
                print_json(&report, stdout)
            } else {
                stdout
                    .write_all(diff::render_text(&report).as_bytes())
                    .and_then(|()| stdout.flush())
            };
            match finish(result, stderr) {
                EXIT_OK if report.is_regression() => EXIT_REGRESSION,
                code => code,
            }
        }
        Command::Export {
            file,
            types,
            format,
            output,
        } => {
            let (input, data) = match read_export_input(&file, output.is_some()) {
                Ok(pair) => pair,
                Err(err) => {
                    let file = sanitize_text(&file);
                    let _ = writeln!(stderr, "binlog: cannot read {file}: {err}");
                    return EXIT_FAILURE;
                }
            };
            let result = match &output {
                Some(path) => match open_export_output(&input, path) {
                    Ok(Some(handle)) => {
                        let mut writer = BufWriter::with_capacity(OUTPUT_BUFFER, handle);
                        export(&data, &types, format, &mut writer)
                    }
                    failure => {
                        // Canonical names refine diagnostics only. On Windows a
                        // sharing violation can also mean an unrelated lock.
                        let same = failure.is_ok()
                            || matches!(
                                (std::fs::canonicalize(&file), std::fs::canonicalize(path)),
                                (Ok(src), Ok(dst)) if src == dst
                            );
                        if same {
                            let _ = writeln!(stderr, "binlog: --output path points to the input file; input and output must be different files");
                        } else if let Err(err) = failure {
                            let path = sanitize_text(path);
                            let _ = writeln!(stderr, "binlog: cannot create {path}: {err}");
                        }
                        return EXIT_FAILURE;
                    }
                },
                None => {
                    let mut writer = BufWriter::with_capacity(OUTPUT_BUFFER, &mut *stdout);
                    export(&data, &types, format, &mut writer)
                }
            };
            match result {
                Ok(outcome) => {
                    for (name, rows) in &outcome.rows {
                        if *rows == 0 {
                            let _ = writeln!(
                                stderr,
                                "binlog: warning: no {} records in {}",
                                sanitize_text(name),
                                sanitize_text(&file)
                            );
                        }
                    }
                    if outcome.layout_mismatch_rows > 0 {
                        let _ = writeln!(
                            stderr,
                            "binlog: warning: left out {} records whose columns differ from \
                             the CSV header (the log redefines the message type); \
                             --format jsonl keeps them",
                            outcome.layout_mismatch_rows
                        );
                    }
                    if let Some(path) = &output {
                        let _ = writeln!(
                            stderr,
                            "binlog: wrote {} records to {}",
                            outcome.total_rows(),
                            sanitize_text(path)
                        );
                    }
                    EXIT_OK
                }
                Err(ExportError::Io(err)) => finish(Err(err), stderr),
                Err(err) => {
                    let _ = writeln!(stderr, "binlog: {err}");
                    EXIT_USAGE
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::health::battery::Chemistry;

    fn args(line: &str) -> Vec<String> {
        line.split_whitespace().map(str::to_owned).collect()
    }

    fn parse_line(line: &str) -> Result<Command, UsageError> {
        parse(&args(line))
    }

    /// BL-2: a report of millions of events used to be written one line
    /// per system call (a locked stdout flushes at every line break), 40 s
    /// for a 50 MB log. The JSON now goes out in buffer sized writes.
    #[test]
    fn json_reports_are_written_in_large_chunks() {
        struct Counting {
            writes: usize,
            flushes: usize,
            bytes: Vec<u8>,
        }
        impl Write for Counting {
            fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
                self.writes += 1;
                self.bytes.extend_from_slice(buf);
                Ok(buf.len())
            }
            fn flush(&mut self) -> io::Result<()> {
                self.flushes += 1;
                Ok(())
            }
        }
        let report: Vec<(u64, &str)> = (0..20_000).map(|i| (i, "ERR")).collect();
        let mut out = Counting {
            writes: 0,
            flushes: 0,
            bytes: Vec::new(),
        };
        print_json(&report, &mut out).unwrap();
        let text = String::from_utf8(out.bytes).unwrap();
        assert!(text.len() > 400_000, "{}", text.len());
        assert!(text.ends_with("]\n"));
        let parsed: Vec<(u64, String)> = serde_json::from_str(&text).unwrap();
        assert_eq!(parsed.len(), 20_000);
        // About 2 writes per 256 KiB, against several per line unbuffered.
        assert!(out.writes <= 8, "{} writes", out.writes);
        assert!(out.flushes >= 1);
    }

    #[test]
    fn summary_command() {
        assert_eq!(
            parse_line("summary flight.bin"),
            Ok(Command::Summary {
                file: "flight.bin".into(),
                json: false
            })
        );
        assert_eq!(
            parse_line("summary --json flight.bin"),
            Ok(Command::Summary {
                file: "flight.bin".into(),
                json: true
            })
        );
        assert!(parse_line("summary")
            .unwrap_err()
            .0
            .contains("needs a log file"));
        assert!(parse_line("summary a.bin b.bin")
            .unwrap_err()
            .0
            .contains("unexpected argument"));
        assert!(parse_line("summary a.bin --cells 4")
            .unwrap_err()
            .0
            .contains("unknown option"));
        assert!(parse_line("summary a.bin --json=1")
            .unwrap_err()
            .0
            .contains("takes no value"));
    }

    #[test]
    fn health_command() {
        let Ok(Command::Health {
            file,
            options,
            strict,
            json,
        }) = parse_line("health f.bin")
        else {
            panic!("expected a health command");
        };
        assert!(!strict);
        assert_eq!((file.as_str(), json), ("f.bin", false));
        assert_eq!(options.profile.name, "lipo");
        assert_eq!(options.cells, None);
        assert_eq!(options, HealthOptions::default());

        let Ok(Command::Health { options, json, .. }) =
            parse_line("health f.bin --battery liion-4s-21700 --cells 6 --json")
        else {
            panic!("expected a health command");
        };
        assert!(json);
        assert_eq!(options.profile.chemistry, Chemistry::Liion);
        assert_eq!(options.profile.cells, Some(4));
        assert_eq!(options.cells, Some(6));

        let Ok(Command::Health { options, .. }) =
            parse_line("health --battery=liion --cells=3 f.bin")
        else {
            panic!("expected a health command");
        };
        assert_eq!((options.profile.name, options.cells), ("liion", Some(3)));

        for name in PROFILE_NAMES {
            assert!(parse_line(&format!("health f.bin --battery {name}")).is_ok());
        }
        let err = parse_line("health f.bin --battery nimh").unwrap_err();
        assert!(
            err.0.contains("lipo, liion, lipo-4s, liion-4s-21700"),
            "{err}"
        );
        assert!(parse_line("health f.bin --cells 0").is_err());
        assert!(parse_line("health f.bin --cells four").is_err());
        assert!(parse_line("health f.bin --cells")
            .unwrap_err()
            .0
            .contains("needs a value"));
        assert!(parse_line("health f.bin --cells 3 --cells 4")
            .unwrap_err()
            .0
            .contains("more than once"));
        assert!(parse_line("health f.bin --type BAT").is_err());
    }

    #[test]
    fn export_command() {
        assert_eq!(
            parse_line("export f.bin --type BAT --format csv"),
            Ok(Command::Export {
                file: "f.bin".into(),
                types: vec!["BAT".into()],
                format: ExportFormat::Csv,
                output: None
            })
        );
        assert_eq!(
            parse_line("export --format=jsonl --type=IMU,VIBE,,BAT --output out.jsonl f.bin"),
            Ok(Command::Export {
                file: "f.bin".into(),
                types: vec!["IMU".into(), "VIBE".into(), "BAT".into()],
                format: ExportFormat::Jsonl,
                output: Some("out.jsonl".into())
            })
        );
        // A repeated type counts once, also for the one type of a CSV.
        let Ok(Command::Export { types, .. }) =
            parse_line("export f.bin --type BAT,IMU,BAT --format jsonl")
        else {
            panic!("expected an export command");
        };
        assert_eq!(types, ["BAT", "IMU"]);
        assert!(parse_line("export f.bin --type BAT,BAT --format csv").is_ok());
        let err = parse_line("export f.bin --type IMU,BAT --format csv").unwrap_err();
        assert!(err.0.contains("exactly one message type"), "{err}");
        assert!(parse_line("export f.bin --format csv")
            .unwrap_err()
            .0
            .contains("--type"));
        assert!(parse_line("export f.bin --type BAT")
            .unwrap_err()
            .0
            .contains("--format"));
        assert!(parse_line("export f.bin --type BAT --format xml")
            .unwrap_err()
            .0
            .contains("csv or jsonl"));
        assert!(parse_line("export f.bin --type , --format csv").is_err());
        assert!(parse_line("export f.bin --type BAT --format csv --json").is_err());
    }

    #[test]
    fn diff_command() {
        let Ok(Command::Diff {
            baseline,
            candidate,
            options,
            json,
        }) = parse_line("diff a.bin b.bin")
        else {
            panic!("expected a diff command");
        };
        assert_eq!((baseline.as_str(), candidate.as_str()), ("a.bin", "b.bin"));
        assert!(!json);
        assert_eq!(options, DiffOptions::default());
        assert_eq!(options.tolerance_pct, 25.0);

        let Ok(Command::Diff {
            baseline,
            candidate,
            options,
            json,
        }) = parse_line("diff --json a.bin --tolerance=10% --battery liion b.bin --cells 6")
        else {
            panic!("expected a diff command");
        };
        assert_eq!((baseline.as_str(), candidate.as_str()), ("a.bin", "b.bin"));
        assert!(json);
        assert_eq!(options.tolerance_pct, 10.0);
        assert_eq!(
            (options.health.profile.name, options.health.cells),
            ("liion", Some(6))
        );
        let Ok(Command::Diff { options, .. }) = parse_line("diff a b --tolerance 0") else {
            panic!("expected a diff command");
        };
        assert_eq!(options.tolerance_pct, 0.0);

        for line in ["diff", "diff a.bin"] {
            let err = parse_line(line).unwrap_err();
            assert!(err.0.contains("needs two log files"), "{line}: {err}");
        }
        assert!(parse_line("diff a b c")
            .unwrap_err()
            .0
            .contains("unexpected argument 'c'"));
        for bad in ["-1", "1001", "nan", "inf", "ten", ""] {
            let err = parse(&[
                "diff".into(),
                "a".into(),
                "b".into(),
                "--tolerance".into(),
                bad.into(),
            ])
            .unwrap_err();
            assert!(err.0.contains("--tolerance must be"), "{bad}: {err}");
        }
        assert!(parse_line("diff a b --battery nimh").is_err());
        assert!(parse_line("diff a b --cells 0").is_err());
        assert!(parse_line("diff a b --type BAT").is_err());
        assert!(parse_line("summary a.bin --tolerance 5").is_err());
        assert!(parse_line("health a.bin --tolerance 5").is_err());
    }

    #[test]
    fn help_version_and_errors() {
        assert_eq!(parse_line("--help"), Ok(Command::Help));
        assert_eq!(parse_line("-h"), Ok(Command::Help));
        assert_eq!(parse_line("help"), Ok(Command::Help));
        assert_eq!(parse_line("health --help"), Ok(Command::Help));
        assert_eq!(parse_line("--version"), Ok(Command::Version));
        assert_eq!(parse_line("-V"), Ok(Command::Version));
        assert!(parse_line("").unwrap_err().0.contains("no command"));
        assert!(parse_line("frobnicate f.bin")
            .unwrap_err()
            .0
            .contains("unknown command"));
    }

    #[test]
    fn run_reports_usage_and_missing_files() {
        let mut out = Vec::new();
        let mut err = Vec::new();
        assert_eq!(run(&args("--help"), &mut out, &mut err), EXIT_OK);
        assert!(String::from_utf8_lossy(&out).contains("USAGE:"));
        assert!(err.is_empty());

        let mut out = Vec::new();
        assert_eq!(run(&args("--version"), &mut out, &mut err), EXIT_OK);
        assert_eq!(
            String::from_utf8_lossy(&out),
            format!("binlog {}\n", env!("CARGO_PKG_VERSION"))
        );

        let mut out = Vec::new();
        let mut err = Vec::new();
        assert_eq!(run(&args("bogus"), &mut out, &mut err), EXIT_USAGE);
        assert!(out.is_empty());
        let text = String::from_utf8_lossy(&err);
        assert!(text.contains("unknown command 'bogus'") && text.contains("USAGE:"));

        let mut err = Vec::new();
        let code = run(
            &args("summary /nonexistent/dir/missing.bin"),
            &mut out,
            &mut err,
        );
        assert_eq!(code, EXIT_FAILURE);
        assert!(String::from_utf8_lossy(&err).contains("cannot read /nonexistent/dir/missing.bin"));
    }

    #[test]
    fn usage_text_is_ascii_and_documents_every_command() {
        assert!(USAGE.is_ascii());
        for needle in [
            "summary",
            "health",
            "diff",
            "export",
            "--tolerance",
            "diff: the candidate regressed",
            "--battery",
            "--cells",
            "--type",
            "--format",
            "--output",
            "must be a different file from the input log",
            "--json",
            "--strict",
        ] {
            assert!(USAGE.contains(needle), "{needle}");
        }
    }
}
