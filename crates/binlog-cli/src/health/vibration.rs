//! Vibration: autopilot vibration levels and clipping (`VIBE`),
//! accelerometer AC RMS (`IMU`, `ACC`) and the accelerometer spectrum.

use std::borrow::Cow;
use std::collections::BTreeMap;

use serde::Serialize;

use crate::common::{median, round_to, Limit, Verdict};
use crate::fft::{floor_pow2, top_peaks, welch};

/// Vibration level (`VIBE.VibeX/Y/Z`, m/s/s), worst axis. ArduPilot's
/// guidance: below 30 is fine, above 60 nearly always causes problems.
pub const VIBE_LEVEL_LIMIT: Limit = Limit::new(30.0, 60.0);
/// AC RMS of the logged accelerometer (m/s/s), worst axis.
pub const ACCEL_RMS_LIMIT: Limit = Limit::new(3.0, 6.0);
/// Accelerometer clipping events during the log.
pub const CLIP_LIMIT: Limit = Limit::new(1.0, 100.0);
/// Peaks below this frequency are flight dynamics, not vibration.
pub const MIN_PEAK_HZ: f64 = 5.0;
/// Fewest samples for a spectrum.
pub const MIN_FFT_SAMPLES: usize = 32;
/// Edges of the PSD band summary in Hz. The band that reaches the Nyquist
/// frequency is the last one and ends there.
pub const BAND_EDGES_HZ: [f64; 7] = [0.0, 5.0, 20.0, 50.0, 100.0, 200.0, 500.0];

/// Running statistics of one `VIBE` axis.
#[derive(Debug, Clone, Copy, Default)]
struct AxisAcc {
    n: u64,
    sum: f64,
    sum_sq: f64,
    peak: f64,
}

impl AxisAcc {
    fn add(&mut self, v: f64) {
        if v.is_finite() {
            self.n += 1;
            self.sum += v;
            self.sum_sq += v * v;
            self.peak = if self.n == 1 { v } else { self.peak.max(v) };
        }
    }

    fn stats(&self) -> AxisLevel {
        let n = self.n.max(1) as f64;
        AxisLevel {
            mean: round_to(self.sum / n, 4),
            rms: round_to((self.sum_sq / n).sqrt(), 4),
            peak: round_to(self.peak, 4),
        }
    }
}

/// Collected `VIBE` data of one IMU.
#[derive(Debug, Clone, Default)]
pub struct VibeAcc {
    samples: u64,
    axes: [AxisAcc; 3],
    clip_last: Option<f64>,
    /// Sum of every rise of the clip counter.
    clip_events: f64,
}

impl VibeAcc {
    /// Adds one `VIBE` record: the three levels and the clip counter.
    pub fn add(&mut self, vibe: [f64; 3], clip: Option<f64>) {
        self.samples += 1;
        for (axis, v) in self.axes.iter_mut().zip(vibe) {
            axis.add(v);
        }
        if let Some(clip) = clip.filter(|c| c.is_finite()) {
            // The counter only falls when it starts again (a reboot, in a
            // log joined from two) or when a record is damaged or out of
            // order. Last minus first would then hide the events before.
            self.clip_events += (clip - self.clip_last.unwrap_or(clip)).max(0.0);
            self.clip_last = Some(clip);
        }
    }
}

/// Accelerometer samples of one sensor instance.
#[derive(Debug, Clone, Default)]
pub struct AccelSeries {
    /// Sample times in microseconds.
    pub t_us: Vec<u64>,
    /// X axis in m/s/s.
    pub x: Vec<f32>,
    /// Y axis in m/s/s.
    pub y: Vec<f32>,
    /// Z axis in m/s/s.
    pub z: Vec<f32>,
}

impl AccelSeries {
    /// Appends one sample.
    #[inline]
    pub fn push(&mut self, t_us: u64, x: f32, y: f32, z: f32) {
        self.t_us.push(t_us);
        self.x.push(x);
        self.y.push(y);
        self.z.push(z);
    }

    /// Number of samples.
    pub fn len(&self) -> usize {
        self.t_us.len()
    }

    /// True if there are no samples.
    pub fn is_empty(&self) -> bool {
        self.t_us.is_empty()
    }

    /// Sample rate in Hz.
    ///
    /// The median time step picks the typical spacing, which ignores gaps
    /// and repeated timestamps. Timestamps are whole microseconds, so the
    /// median alone is quantised (2499 or 2500 for a 400 Hz stream); the
    /// result is the mean of the steps within 50 % of the median. If the
    /// median falls between two groups of steps with none near it, it is the
    /// median itself.
    pub fn sample_rate(&self) -> Option<f64> {
        let mut steps: Vec<f64> = self
            .t_us
            .windows(2)
            .filter(|w| w[1] > w[0])
            .map(|w| (w[1] - w[0]) as f64)
            .collect();
        let typical = median(&mut steps)?;
        let (sum, count) = steps
            .iter()
            .filter(|step| **step > 0.5 * typical && **step < 1.5 * typical)
            .fold((0.0, 0usize), |(sum, count), step| (sum + step, count + 1));
        Some(if count > 0 {
            1e6 * count as f64 / sum
        } else {
            1e6 / typical
        })
    }
}

/// Statistics of one vibration axis.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct AxisLevel {
    /// Mean level.
    pub mean: f64,
    /// Root mean square of the samples.
    pub rms: f64,
    /// Highest sample.
    pub peak: f64,
}

/// `VIBE` figures of one IMU.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct VibeReport {
    /// IMU instance.
    pub imu: u8,
    /// Number of `VIBE` records.
    pub samples: u64,
    /// X axis vibration level in m/s/s.
    pub x: AxisLevel,
    /// Y axis vibration level in m/s/s.
    pub y: AxisLevel,
    /// Z axis vibration level in m/s/s.
    pub z: AxisLevel,
    /// Clipping events during the log (sum of the rises of the counter).
    pub clip_count: u64,
    /// Clip counter at the end of the log (events since boot).
    pub clip_total: u64,
}

/// Mean and AC RMS of one accelerometer axis.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct AccelAxis {
    /// Mean acceleration in m/s/s.
    pub mean: f64,
    /// RMS after removing a one second moving average, in m/s/s.
    pub ac_rms: f64,
    /// Largest absolute sample in m/s/s.
    pub peak_abs: f64,
}

/// Accelerometer figures of one sensor instance.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct AccelReport {
    /// Message the samples came from: `"IMU"` or `"ACC"`.
    pub source: &'static str,
    /// Sensor instance.
    pub instance: u8,
    /// Number of samples.
    pub samples: usize,
    /// Estimated sample rate in Hz.
    pub sample_rate_hz: Option<f64>,
    /// X axis.
    pub x: AccelAxis,
    /// Y axis.
    pub y: AccelAxis,
    /// Z axis.
    pub z: AccelAxis,
}

/// One spectral peak.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct PeakReport {
    /// Frequency in Hz (interpolated between bins).
    pub freq_hz: f64,
    /// Power spectral density at the peak bin in (m/s/s)^2 per Hz.
    pub psd: f64,
    /// Amplitude at the peak bin in m/s/s (a sine of amplitude A reads A).
    pub amp_ms2: f64,
}

/// Spectrum figures of one axis.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct AxisSpectrum {
    /// Strongest peaks at or above `min_peak_hz`, strongest first.
    pub peaks: Vec<PeakReport>,
    /// RMS over the whole spectrum in m/s/s.
    pub total_rms_ms2: f64,
}

/// The three axes of something.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Xyz<T> {
    /// X axis.
    pub x: T,
    /// Y axis.
    pub y: T,
    /// Z axis.
    pub z: T,
}

/// Power in one frequency band.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct BandReport {
    /// Lower edge in Hz (inclusive).
    pub lo_hz: f64,
    /// Upper edge in Hz (exclusive; the last band ends at Nyquist).
    pub hi_hz: f64,
    /// Band power per axis in (m/s/s)^2.
    pub power: Xyz<f64>,
    /// Band RMS per axis in m/s/s.
    pub rms_ms2: Xyz<f64>,
}

/// The strongest peak over all axes.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct DominantPeak {
    /// Axis: `"x"`, `"y"` or `"z"`.
    pub axis: &'static str,
    /// Frequency in Hz.
    pub freq_hz: f64,
    /// Power spectral density in (m/s/s)^2 per Hz.
    pub psd: f64,
    /// Amplitude in m/s/s.
    pub amp_ms2: f64,
}

/// The accelerometer spectrum of the primary IMU.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct FftReport {
    /// Message the samples came from: `"IMU"` or `"ACC"`.
    pub source: &'static str,
    /// Sensor instance.
    pub instance: u8,
    /// Samples available.
    pub samples: usize,
    /// Estimated sample rate in Hz.
    pub sample_rate_hz: f64,
    /// Highest frequency the spectrum reaches.
    pub nyquist_hz: f64,
    /// Estimator: `"welch"`, or `"periodogram"` when only one window fits.
    pub method: &'static str,
    /// Window function, always `"hann"`.
    pub window: &'static str,
    /// FFT window size in samples (a power of two).
    pub window_size: usize,
    /// Fraction of a window shared with the next one.
    pub overlap: f64,
    /// Number of averaged windows.
    pub segments: usize,
    /// Bin spacing in Hz.
    pub resolution_hz: f64,
    /// Detrending applied to every window, always `"linear"`.
    pub detrend: &'static str,
    /// Lowest frequency considered for peaks.
    pub min_peak_hz: f64,
    /// Peaks per axis.
    pub axes: Xyz<AxisSpectrum>,
    /// PSD band summary.
    pub bands: Vec<BandReport>,
    /// Strongest peak over all axes.
    pub dominant: Option<DominantPeak>,
    /// Remark, for example when the log rate is too low for motor lines.
    pub note: Option<String>,
}

/// Limits used to grade vibration.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct VibrationThresholds {
    /// `VIBE` level, worst axis, m/s/s.
    pub vibe_level_ms2: Limit,
    /// Accelerometer AC RMS, worst axis, m/s/s.
    pub accel_rms_ms2: Limit,
    /// Clipping events.
    pub clip_count: Limit,
}

/// The vibration section of the health report.
#[derive(Debug, Clone, Serialize)]
pub struct VibrationReport {
    /// Worst verdict of the graded metrics.
    pub verdict: Verdict,
    /// What drew a warning or a failure, or why there is no data.
    pub reasons: Vec<String>,
    /// Highest `VIBE` level over all IMUs and axes.
    pub max_vibe_ms2: Option<f64>,
    /// Highest accelerometer AC RMS over all sensors and axes.
    pub max_accel_rms_ms2: Option<f64>,
    /// Clipping events over all IMUs.
    pub clip_count: u64,
    /// `VIBE` figures per IMU.
    pub vibe: Vec<VibeReport>,
    /// Accelerometer figures per sensor instance.
    pub accel: Vec<AccelReport>,
    /// Spectrum of the primary accelerometer.
    pub fft: Option<FftReport>,
    /// Limits used for grading.
    pub thresholds: VibrationThresholds,
}

/// RMS after removing slow motion with a centred moving average of about
/// one second. Samples within half a window of either end are left out.
pub fn ac_rms(values: &[f32], sample_rate: f64) -> Option<f64> {
    let n = values.len();
    if n < 4 {
        return None;
    }
    let width = (sample_rate.round().max(3.0) as usize) | 1;
    if width >= n {
        // Too short for the moving average: plain standard deviation.
        let mean = values.iter().map(|v| f64::from(*v)).sum::<f64>() / n as f64;
        let var = values
            .iter()
            .map(|v| (f64::from(*v) - mean).powi(2))
            .sum::<f64>()
            / n as f64;
        return Some(var.sqrt());
    }
    let half = width / 2;
    let mut window: f64 = values[..width].iter().map(|v| f64::from(*v)).sum();
    let mut sum_sq = 0.0;
    let mut count = 0usize;
    for centre in half..n - half {
        if centre > half {
            window += f64::from(values[centre + half]) - f64::from(values[centre - half - 1]);
        }
        let residual = f64::from(values[centre]) - window / width as f64;
        sum_sq += residual * residual;
        count += 1;
    }
    Some((sum_sq / count as f64).sqrt())
}

/// The finite samples of an axis. A failing sensor logs NaN or infinity;
/// one such sample would otherwise turn every sum after it into NaN.
fn finite_samples(values: &[f32]) -> Cow<'_, [f32]> {
    if values.iter().all(|v| v.is_finite()) {
        Cow::Borrowed(values)
    } else {
        Cow::Owned(values.iter().copied().filter(|v| v.is_finite()).collect())
    }
}

/// Figures of one axis, and whether its AC RMS could be computed (and so
/// may be graded). Non-finite samples are left out.
fn accel_axis(values: &[f32], sample_rate: Option<f64>) -> (AccelAxis, bool) {
    let values = finite_samples(values);
    let n = values.len().max(1) as f64;
    let mean = values.iter().map(|v| f64::from(*v)).sum::<f64>() / n;
    let peak = values
        .iter()
        .map(|v| f64::from(v.abs()))
        .fold(0.0, f64::max);
    let rms = sample_rate
        .and_then(|fs| ac_rms(&values, fs))
        .filter(|rms| rms.is_finite());
    let axis = AccelAxis {
        mean: round_to(mean, 4),
        ac_rms: round_to(rms.unwrap_or(0.0), 4),
        peak_abs: round_to(peak, 4),
    };
    (axis, rms.is_some())
}

/// Largest FFT window, as a power of two exponent: 65,536 points. That is
/// 2.56 s of data up to about 36 kHz, well past any accelerometer log
/// rate. The sample rate comes from the log's timestamps, so without a cap
/// a log with 1 microsecond steps would ask for a window of millions of
/// points.
pub const MAX_WINDOW_EXPONENT: f64 = 16.0;

/// FFT window for a sample rate and signal length: the power of two
/// nearest to 2.56 s of data (1024 points at 400 Hz), at least 64, at most
/// 65,536 and at most the signal. Nearest, not rounded down, so that a
/// rate estimate of 399.99 Hz picks the same window as 400.00 Hz.
pub fn window_size(sample_rate: f64, samples: usize) -> usize {
    let exponent = (sample_rate * 2.56)
        .max(64.0)
        .log2()
        .round()
        .clamp(6.0, MAX_WINDOW_EXPONENT);
    let target = 1usize << exponent as u32;
    target.min(floor_pow2(samples))
}

/// The finite samples of an axis as `f64`, the input of the spectrum.
fn spectrum_input(values: &[f32]) -> Vec<f64> {
    values
        .iter()
        .map(|v| f64::from(*v))
        .filter(|v| v.is_finite())
        .collect()
}

/// Computes the spectrum report of one accelerometer.
pub fn fft_report(source: &'static str, instance: u8, series: &AccelSeries) -> Option<FftReport> {
    let sample_rate = series.sample_rate()?;
    if series.len() < MIN_FFT_SAMPLES {
        return None;
    }
    // One window for all three axes, sized for the axis with the fewest
    // finite samples, so the bins of the three spectra line up.
    let inputs = [
        spectrum_input(&series.x),
        spectrum_input(&series.y),
        spectrum_input(&series.z),
    ];
    let shortest = inputs.iter().map(Vec::len).min()?;
    if shortest < MIN_FFT_SAMPLES {
        return None;
    }
    let window = window_size(sample_rate, shortest);
    let spectra = [
        welch(&inputs[0], sample_rate, window)?,
        welch(&inputs[1], sample_rate, window)?,
        welch(&inputs[2], sample_rate, window)?,
    ];
    let nyquist = sample_rate / 2.0;
    // With a low log rate everything is "flight dynamics"; look at all
    // bins above DC rather than report nothing.
    let min_peak = if nyquist > 2.0 * MIN_PEAK_HZ {
        MIN_PEAK_HZ
    } else {
        spectra[0].resolution()
    };

    let names = ["x", "y", "z"];
    let mut dominant: Option<DominantPeak> = None;
    let mut axes = Vec::with_capacity(3);
    for (name, spectrum) in names.into_iter().zip(&spectra) {
        let peaks: Vec<PeakReport> = top_peaks(spectrum, min_peak, 3)
            .into_iter()
            .map(|p| PeakReport {
                freq_hz: round_to(p.frequency, 3),
                psd: round_to(p.psd, 8),
                amp_ms2: round_to(p.amplitude, 5),
            })
            .collect();
        if let Some(best) = peaks.first() {
            if dominant.as_ref().is_none_or(|d| best.amp_ms2 > d.amp_ms2) {
                dominant = Some(DominantPeak {
                    axis: name,
                    freq_hz: best.freq_hz,
                    psd: best.psd,
                    amp_ms2: best.amp_ms2,
                });
            }
        }
        axes.push(AxisSpectrum {
            peaks,
            total_rms_ms2: round_to(spectrum.total_power().sqrt(), 5),
        });
    }
    let mut axes = axes.into_iter();
    let axes = Xyz {
        x: axes.next()?,
        y: axes.next()?,
        z: axes.next()?,
    };

    let mut bands = Vec::new();
    for (i, &lo) in BAND_EDGES_HZ.iter().enumerate() {
        let edge = BAND_EDGES_HZ.get(i + 1).copied().unwrap_or(f64::INFINITY);
        // The band that reaches the Nyquist frequency is the last one. An
        // edge within 5 % of Nyquist counts as reaching it, so a 400.2 Hz
        // stream does not get a 0.1 Hz wide band of its own.
        let last = edge >= 0.95 * nyquist;
        let (hi, shown_hi) = if last {
            (f64::INFINITY, nyquist)
        } else {
            (edge, edge)
        };
        let power: Vec<f64> = spectra.iter().map(|s| s.band_power(lo, hi)).collect();
        bands.push(BandReport {
            lo_hz: lo,
            hi_hz: round_to(shown_hi, 3),
            power: Xyz {
                x: round_to(power[0], 8),
                y: round_to(power[1], 8),
                z: round_to(power[2], 8),
            },
            rms_ms2: Xyz {
                x: round_to(power[0].sqrt(), 5),
                y: round_to(power[1].sqrt(), 5),
                z: round_to(power[2].sqrt(), 5),
            },
        });
        if last {
            break;
        }
    }

    let note = (sample_rate < 100.0).then(|| {
        format!(
            "{source} is logged at {sample_rate:.0} Hz, so the spectrum only reaches {nyquist:.0} Hz. \
             Log the fast or raw IMU stream to see motor and propeller lines."
        )
    });
    let segments = spectra[0].segments;
    Some(FftReport {
        source,
        instance,
        samples: series.len(),
        sample_rate_hz: round_to(sample_rate, 3),
        nyquist_hz: round_to(nyquist, 3),
        method: if segments > 1 { "welch" } else { "periodogram" },
        window: "hann",
        window_size: spectra[0].window_size,
        overlap: 0.5,
        segments,
        resolution_hz: round_to(spectra[0].resolution(), 5),
        detrend: "linear",
        min_peak_hz: round_to(min_peak, 5),
        axes,
        bands,
        dominant,
        note,
    })
}

/// Builds the vibration section from the collected data.
///
/// `accel` is keyed by (source, instance) where the source is `"IMU"` or
/// `"ACC"`. The spectrum uses instance 0 of whichever source has the higher
/// sample rate, or the lowest instance present if there is no instance 0.
pub fn analyze(
    vibe: &BTreeMap<u8, VibeAcc>,
    accel: &BTreeMap<(&'static str, u8), AccelSeries>,
) -> VibrationReport {
    let thresholds = VibrationThresholds {
        vibe_level_ms2: VIBE_LEVEL_LIMIT,
        accel_rms_ms2: ACCEL_RMS_LIMIT,
        clip_count: CLIP_LIMIT,
    };

    let mut vibe_reports = Vec::new();
    let mut clip_count = 0u64;
    let mut max_vibe: Option<f64> = None;
    for (&imu, acc) in vibe {
        if acc.samples == 0 {
            continue;
        }
        // The float to integer cast saturates, so one absurd counter reads
        // u64::MAX. The sum saturates too: a wrapping sum could turn such a
        // log into a small count that passes, and it panics in builds with
        // overflow checks.
        let clips = acc.clip_events as u64;
        clip_count = clip_count.saturating_add(clips);
        let [x, y, z] = [
            acc.axes[0].stats(),
            acc.axes[1].stats(),
            acc.axes[2].stats(),
        ];
        // An axis without a single finite sample has no level to grade.
        for (level, axis) in [x, y, z].into_iter().zip(&acc.axes) {
            if axis.n > 0 {
                max_vibe = Some(max_vibe.map_or(level.peak, |m: f64| m.max(level.peak)));
            }
        }
        vibe_reports.push(VibeReport {
            imu,
            samples: acc.samples,
            x,
            y,
            z,
            clip_count: clips,
            clip_total: acc.clip_last.unwrap_or(0.0).max(0.0) as u64,
        });
    }

    let mut accel_reports = Vec::new();
    let mut max_rms: Option<f64> = None;
    for (&(source, instance), series) in accel {
        if series.is_empty() {
            continue;
        }
        let rate = series.sample_rate();
        let axes = [
            accel_axis(&series.x, rate),
            accel_axis(&series.y, rate),
            accel_axis(&series.z, rate),
        ];
        for (axis, graded) in axes {
            if graded {
                max_rms = Some(max_rms.map_or(axis.ac_rms, |m: f64| m.max(axis.ac_rms)));
            }
        }
        accel_reports.push(AccelReport {
            source,
            instance,
            samples: series.len(),
            sample_rate_hz: rate.map(|r| round_to(r, 3)),
            x: axes[0].0,
            y: axes[1].0,
            z: axes[2].0,
        });
    }

    // Primary accelerometer for the spectrum: the first instance of each
    // source, then the source with the higher sample rate.
    let primary = ["IMU", "ACC"]
        .into_iter()
        .filter_map(|source| {
            accel
                .iter()
                .find(|((s, _), series)| *s == source && series.len() >= MIN_FFT_SAMPLES)
                .and_then(|(&(s, instance), series)| {
                    series.sample_rate().map(|rate| (rate, s, instance, series))
                })
        })
        .max_by(|a, b| a.0.total_cmp(&b.0));
    let fft =
        primary.and_then(|(_, source, instance, series)| fft_report(source, instance, series));

    let mut verdict = Verdict::NoData;
    let mut reasons = Vec::new();
    let mut grade = |v: Verdict, text: String| {
        if v > Verdict::Pass {
            reasons.push(text);
        }
        verdict = verdict.max(v);
    };
    if let Some(level) = max_vibe {
        grade(
            VIBE_LEVEL_LIMIT.grade_high(level),
            format!(
                "vibration level {level:.1} m/s/s (warn at {}, fail at {})",
                VIBE_LEVEL_LIMIT.warn, VIBE_LEVEL_LIMIT.fail
            ),
        );
    }
    if !vibe_reports.is_empty() {
        grade(
            CLIP_LIMIT.grade_high(clip_count as f64),
            format!(
                "{clip_count} accelerometer clipping events (warn at {}, fail at {})",
                CLIP_LIMIT.warn, CLIP_LIMIT.fail
            ),
        );
    }
    if let Some(rms) = max_rms {
        grade(
            ACCEL_RMS_LIMIT.grade_high(rms),
            format!(
                "accelerometer AC RMS {rms:.2} m/s/s (warn at {}, fail at {})",
                ACCEL_RMS_LIMIT.warn, ACCEL_RMS_LIMIT.fail
            ),
        );
    }
    if verdict == Verdict::NoData {
        reasons.push(String::from("no VIBE, IMU or ACC records in the log"));
    } else if verdict == Verdict::Pass && max_vibe.is_none() && max_rms.is_none() {
        // A clip counter at rest is no evidence of low vibration.
        verdict = Verdict::NoData;
        reasons.push(String::from(
            "no finite vibration level or acceleration in the VIBE, IMU and ACC records",
        ));
    }

    VibrationReport {
        verdict,
        reasons,
        max_vibe_ms2: max_vibe.map(|v| round_to(v, 4)),
        max_accel_rms_ms2: max_rms.map(|v| round_to(v, 4)),
        clip_count,
        vibe: vibe_reports,
        accel: accel_reports,
        fft,
        thresholds,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn series(fs: f64, n: usize, tones: [(f64, f64); 3]) -> AccelSeries {
        let mut out = AccelSeries::default();
        for i in 0..n {
            let t = i as f64 / fs;
            let v = |(freq, amp): (f64, f64)| (amp * (2.0 * PI * freq * t).sin()) as f32;
            out.push(
                (t * 1e6).round() as u64,
                v(tones[0]),
                v(tones[1]),
                -9.81 + v(tones[2]),
            );
        }
        out
    }

    #[test]
    fn sample_rate_from_median_step() {
        let s = series(400.0, 1000, [(0.0, 0.0); 3]);
        assert!((s.sample_rate().unwrap() - 400.0).abs() < 1e-6);
        let mut gappy = series(50.0, 200, [(0.0, 0.0); 3]);
        // A long gap and a repeated timestamp do not move the median.
        gappy.t_us[150] += 3_000_000;
        gappy.t_us[20] = gappy.t_us[19];
        assert!((gappy.sample_rate().unwrap() - 50.0).abs() < 1e-6);
        // Whole microsecond timestamps: 3 kHz is a step of 333.33 us, which
        // the median alone would turn into 333 us (3003 Hz).
        let fast = series(3000.0, 9000, [(0.0, 0.0); 3]);
        assert!((fast.sample_rate().unwrap() - 3000.0).abs() < 0.01);
        assert_eq!(AccelSeries::default().sample_rate(), None);
        assert!(AccelSeries::default().is_empty());
    }

    /// Steps of 1 ms and 4 ms in turn: with as many of one as of the other
    /// the median is 2.5 ms, no step is near it, and there was no rate. The
    /// samples then went ungraded.
    #[test]
    fn a_median_between_two_steps_is_still_a_rate() {
        let mut s = AccelSeries::default();
        let mut t = 0;
        for i in 0..4001 {
            s.push(t, 20.0 * (i as f32 * 0.9).sin(), 0.0, -9.8);
            t += if i % 2 == 0 { 4000 } else { 1000 };
        }
        assert_eq!(s.sample_rate(), Some(400.0));
        let accel = BTreeMap::from([(("IMU", 0u8), s)]);
        let report = analyze(&BTreeMap::new(), &accel);
        assert_eq!(report.verdict, Verdict::Fail, "{:?}", report.reasons);
        assert!(report.accel[0].x.ac_rms > 10.0);
    }

    #[test]
    fn window_size_rule() {
        assert_eq!(window_size(400.0, 100_000), 1024);
        assert_eq!(window_size(399.99, 100_000), 1024);
        assert_eq!(window_size(400.2, 100_000), 1024);
        assert_eq!(window_size(1e12, 100_000), 65_536);
        assert_eq!(window_size(0.0, 100_000), 64);
        assert_eq!(window_size(1000.0, 100_000), 2048);
        assert_eq!(window_size(25.0, 5000), 64);
        assert_eq!(window_size(50.0, 5000), 128);
        assert_eq!(window_size(400.0, 700), 512);
        assert_eq!(window_size(25.0, 40), 32);
        // BL-1: the rate comes from the log's timestamps; 1 us steps are
        // 1 MHz, which used to ask for a 2^21 point window.
        assert_eq!(window_size(1e6, 1 << 21), 65_536);
        assert_eq!(window_size(30_000.0, 1 << 21), 65_536);
        assert_eq!(window_size(8_000.0, 1 << 21), 16_384);
    }

    #[test]
    fn ac_rms_ignores_slow_motion() {
        let fs = 400.0;
        // A 60 Hz vibration of amplitude 2 on top of a slow 0.1 Hz swing.
        let values: Vec<f32> = (0..8000)
            .map(|i| {
                let t = i as f64 / fs;
                (2.0 * (2.0 * PI * 60.0 * t).sin() + 5.0 * (2.0 * PI * 0.1 * t).sin() - 9.81) as f32
            })
            .collect();
        let rms = ac_rms(&values, fs).unwrap();
        assert!((rms - 2.0 / 2f64.sqrt()).abs() < 0.03, "{rms}");
        assert_eq!(ac_rms(&[1.0, 2.0], fs), None);
        // Shorter than the averaging window: standard deviation.
        let short = ac_rms(&[1.0, -1.0, 1.0, -1.0], fs).unwrap();
        assert!((short - 1.0).abs() < 1e-9);
        assert_eq!(ac_rms(&[3.0; 500], 100.0), Some(0.0));
    }

    #[test]
    fn fft_report_finds_the_tone_of_each_axis() {
        let s = series(400.0, 20_000, [(40.0, 1.0), (60.0, 0.5), (90.0, 0.25)]);
        let report = fft_report("IMU", 0, &s).unwrap();
        assert_eq!(report.sample_rate_hz, 400.0);
        assert_eq!(report.nyquist_hz, 200.0);
        assert_eq!(report.window_size, 1024);
        assert_eq!(report.method, "welch");
        assert_eq!(report.segments, 38);
        assert_eq!(report.min_peak_hz, 5.0);
        assert!((report.resolution_hz - 0.39063).abs() < 1e-9);
        let top = |axis: &AxisSpectrum| (axis.peaks[0].freq_hz, axis.peaks[0].amp_ms2);
        let (fx, ax) = top(&report.axes.x);
        let (fy, ay) = top(&report.axes.y);
        let (fz, az) = top(&report.axes.z);
        // None of the tones sits on a bin (0.39 Hz apart); interpolation
        // recovers the frequency closely and the amplitude within 4 %.
        assert!(
            (fx - 40.0).abs() < 0.05 && (ax - 1.0).abs() < 0.04,
            "{fx} {ax}"
        );
        assert!(
            (fy - 60.0).abs() < 0.05 && (ay - 0.5).abs() < 0.02,
            "{fy} {ay}"
        );
        assert!(
            (fz - 90.0).abs() < 0.05 && (az - 0.25).abs() < 0.01,
            "{fz} {az}"
        );
        assert!((report.axes.x.total_rms_ms2 - 1.0 / 2f64.sqrt()).abs() < 0.01);
        let dominant = report.dominant.as_ref().unwrap();
        assert_eq!(dominant.axis, "x");
        assert!((dominant.freq_hz - 40.0).abs() < 0.05);
        assert!(report.note.is_none());

        // Bands: 0-5, 5-20, 20-50, 50-100, 100-200 for a 200 Hz Nyquist.
        let edges: Vec<(f64, f64)> = report.bands.iter().map(|b| (b.lo_hz, b.hi_hz)).collect();
        assert_eq!(
            edges,
            [
                (0.0, 5.0),
                (5.0, 20.0),
                (20.0, 50.0),
                (50.0, 100.0),
                (100.0, 200.0)
            ]
        );
        // The 40 Hz tone of X sits in the 20-50 band, 60 Hz of Y in 50-100.
        assert!((report.bands[2].rms_ms2.x - std::f64::consts::FRAC_1_SQRT_2).abs() < 0.01);
        assert!(report.bands[3].rms_ms2.x < 0.01);
        assert!((report.bands[3].rms_ms2.y - 0.3536).abs() < 0.01);
        assert!((report.bands[3].rms_ms2.z - 0.1768).abs() < 0.01);
        assert!(report.bands[4].rms_ms2.z < 0.01);
    }

    #[test]
    fn band_edges_follow_the_nyquist_frequency() {
        let edges = |fs: f64| -> Vec<(f64, f64)> {
            let s = series(fs, 30_000, [(30.0, 1.0); 3]);
            let report = fft_report("IMU", 0, &s).unwrap();
            report.bands.iter().map(|b| (b.lo_hz, b.hi_hz)).collect()
        };
        // Just above 400 Hz: the 100-200 band absorbs the last sliver.
        assert_eq!(edges(400.2).last(), Some(&(100.0, 200.1)));
        assert_eq!(edges(400.2).len(), 5);
        assert_eq!(edges(1000.0).last(), Some(&(200.0, 500.0)));
        assert_eq!(edges(2000.0).last(), Some(&(500.0, 1000.0)));
        assert_eq!(edges(2000.0).len(), 7);
        assert_eq!(edges(150.0).last(), Some(&(50.0, 75.0)));
    }

    #[test]
    fn low_rate_logs_get_a_note_and_all_bins() {
        let s = series(25.0, 2000, [(3.0, 1.0), (8.0, 1.0), (11.0, 1.0)]);
        let report = fft_report("IMU", 0, &s).unwrap();
        assert_eq!(report.window_size, 64);
        assert_eq!(report.nyquist_hz, 12.5);
        assert!(report.note.as_ref().unwrap().contains("25 Hz"));
        // Peaks are searched from 5 Hz up: the 8 and 11 Hz tones are found,
        // the 3 Hz tone on X is not.
        assert_eq!(report.min_peak_hz, 5.0);
        assert!((report.axes.y.peaks[0].freq_hz - 8.0).abs() < 0.1);
        assert!((report.axes.z.peaks[0].freq_hz - 11.0).abs() < 0.1);
        assert!(report.axes.x.peaks.iter().all(|p| p.freq_hz >= 5.0));
        assert_eq!(report.bands.len(), 2);
        assert_eq!(report.bands[1].hi_hz, 12.5);

        // With a Nyquist frequency under 10 Hz the 5 Hz floor would leave
        // almost nothing, so every bin above DC is searched.
        let s = series(16.0, 2000, [(3.0, 1.0), (6.0, 1.0), (7.0, 1.0)]);
        let report = fft_report("IMU", 0, &s).unwrap();
        assert_eq!(report.nyquist_hz, 8.0);
        assert_eq!(report.min_peak_hz, 0.25);
        assert!((report.axes.x.peaks[0].freq_hz - 3.0).abs() < 0.05);

        let short = series(25.0, 20, [(3.0, 1.0); 3]);
        assert!(fft_report("IMU", 0, &short).is_none());
    }

    fn vibe(levels: [f64; 3], clips: &[f64]) -> VibeAcc {
        let mut acc = VibeAcc::default();
        for clip in clips {
            acc.add(levels, Some(*clip));
        }
        acc
    }

    #[test]
    fn verdicts_follow_the_limits() {
        let no_accel = BTreeMap::new();
        let run = |levels: [f64; 3], clips: &[f64]| {
            let mut map = BTreeMap::new();
            map.insert(0u8, vibe(levels, clips));
            analyze(&map, &no_accel)
        };
        let report = run([5.0, 6.0, 12.0], &[0.0, 0.0, 0.0]);
        assert_eq!(report.verdict, Verdict::Pass);
        assert!(report.reasons.is_empty());
        assert_eq!(report.max_vibe_ms2, Some(12.0));
        assert_eq!(
            report.vibe[0].z,
            AxisLevel {
                mean: 12.0,
                rms: 12.0,
                peak: 12.0
            }
        );

        assert_eq!(run([5.0, 31.0, 12.0], &[0.0, 0.0]).verdict, Verdict::Warn);
        assert_eq!(run([5.0, 31.0, 61.0], &[0.0, 0.0]).verdict, Verdict::Fail);

        // Clipping: the counter is cumulative since boot, so the events of
        // this log are its rises.
        let report = run([5.0, 5.0, 5.0], &[40.0, 40.0, 43.0]);
        assert_eq!(report.verdict, Verdict::Warn);
        assert_eq!(report.clip_count, 3);
        assert_eq!(report.vibe[0].clip_total, 43);
        assert!(report.reasons[0].contains("3 accelerometer clipping events"));
        assert_eq!(run([5.0, 5.0, 5.0], &[0.0, 150.0]).verdict, Verdict::Fail);
        assert_eq!(run([5.0, 5.0, 5.0], &[7.0, 7.0]).verdict, Verdict::Pass);

        // A counter that starts again (two joined logs), a damaged first
        // record and a last record out of order used to hide every event.
        for clips in [
            &[0.0, 90.0, 200.0, 0.0, 0.0][..],
            &[1024.0, 0.0, 90.0, 200.0],
            &[0.0, 90.0, 200.0, 0.0],
        ] {
            let report = run([5.0, 5.0, 5.0], clips);
            assert_eq!(report.clip_count, 200, "{clips:?}");
            assert_eq!(report.verdict, Verdict::Fail);
        }
    }

    /// BL-3: one IMU's counter at u64::MAX (the cast saturates) plus a
    /// second IMU's single clip wrapped the sum to 0 in release builds, a
    /// pass under `--strict`, and panicked with overflow checks on.
    #[test]
    fn clip_sum_saturates_instead_of_wrapping() {
        let no_accel = BTreeMap::new();
        let mut map = BTreeMap::new();
        map.insert(0u8, vibe([5.0, 5.0, 5.0], &[0.0, u64::MAX as f64]));
        map.insert(1u8, vibe([5.0, 5.0, 5.0], &[0.0, 1.0]));
        let report = analyze(&map, &no_accel);
        assert_eq!(report.vibe[0].clip_count, u64::MAX);
        assert_eq!(report.vibe[1].clip_count, 1);
        assert_eq!(report.clip_count, u64::MAX);
        assert_eq!(report.verdict, Verdict::Fail);
        assert!(report.reasons[0].starts_with("18446744073709551615 accelerometer clipping"));

        // A counter past u64::MAX, and infinity, which is never collected.
        map.insert(0u8, vibe([5.0, 5.0, 5.0], &[0.0, 1e30]));
        map.insert(2u8, vibe([5.0, 5.0, 5.0], &[0.0, f64::INFINITY, 2.0]));
        let report = analyze(&map, &no_accel);
        assert_eq!(report.clip_count, u64::MAX);
        assert_eq!(report.vibe[2].clip_count, 2);
        assert_eq!(report.verdict, Verdict::Fail);
    }

    #[test]
    fn accel_rms_is_graded_and_no_data_is_reported() {
        let empty_vibe = BTreeMap::new();
        let report = analyze(&empty_vibe, &BTreeMap::new());
        assert_eq!(report.verdict, Verdict::NoData);
        assert!(report.fft.is_none());
        assert_eq!(report.max_vibe_ms2, None);

        let mut accel = BTreeMap::new();
        accel.insert(
            ("IMU", 0u8),
            series(400.0, 8000, [(40.0, 1.0), (60.0, 1.0), (90.0, 1.0)]),
        );
        accel.insert(
            ("IMU", 1u8),
            series(400.0, 8000, [(40.0, 5.0), (60.0, 1.0), (90.0, 1.0)]),
        );
        let report = analyze(&empty_vibe, &accel);
        // Amplitude 5 is 3.54 m/s/s RMS on the second IMU: a warning.
        assert_eq!(report.verdict, Verdict::Warn);
        assert!((report.max_accel_rms_ms2.unwrap() - 3.536).abs() < 0.05);
        assert_eq!(report.accel.len(), 2);
        assert!((report.accel[0].z.mean + 9.81).abs() < 0.01);
        assert!((report.accel[0].x.ac_rms - 0.707).abs() < 0.02);
        // The spectrum comes from instance 0.
        let fft = report.fft.unwrap();
        assert_eq!((fft.source, fft.instance), ("IMU", 0));

        // A faster ACC stream takes over the spectrum.
        accel.insert(("ACC", 0u8), series(1000.0, 8000, [(150.0, 1.0); 3]));
        let report = analyze(&empty_vibe, &accel);
        let fft = report.fft.unwrap();
        assert_eq!((fft.source, fft.instance), ("ACC", 0));
        assert_eq!(fft.window_size, 2048);
        assert!((fft.axes.x.peaks[0].freq_hz - 150.0).abs() < 0.1);

        accel.insert(
            ("IMU", 1u8),
            series(400.0, 8000, [(40.0, 9.0), (60.0, 1.0), (90.0, 1.0)]),
        );
        assert_eq!(analyze(&empty_vibe, &accel).verdict, Verdict::Fail);
    }

    #[test]
    fn non_finite_accel_samples_do_not_hide_vibration() {
        // 6 m/s/s at 60 Hz on every axis is an AC RMS of 4.24: a warning.
        // One NaN or infinite sample per axis used to turn the moving
        // average, and with it the RMS, into NaN, which graded as a pass.
        let mut s = series(400.0, 8000, [(60.0, 6.0); 3]);
        s.x[100] = f32::NAN;
        s.y[200] = f32::INFINITY;
        s.z[300] = f32::NEG_INFINITY;
        let mut accel = BTreeMap::new();
        accel.insert(("IMU", 0u8), s);
        let report = analyze(&BTreeMap::new(), &accel);
        assert_eq!(report.verdict, Verdict::Warn, "{:?}", report.reasons);
        let a = &report.accel[0];
        for axis in [a.x, a.y, a.z] {
            assert!(axis.mean.is_finite() && axis.peak_abs.is_finite());
            assert!((axis.ac_rms - 6.0 / 2f64.sqrt()).abs() < 0.05, "{axis:?}");
        }
        let rms = report.max_accel_rms_ms2.unwrap();
        assert!((rms - 6.0 / 2f64.sqrt()).abs() < 0.05, "{rms}");
        // The spectrum still finds the line, with one window for all axes.
        let fft = report.fft.unwrap();
        assert_eq!(fft.window_size, 1024);
        assert!((fft.dominant.unwrap().freq_hz - 60.0).abs() < 0.5);
        let text = serde_json::to_string(&report.accel).unwrap();
        assert!(!text.contains("null"), "{text}");
    }

    #[test]
    fn axes_without_finite_samples_are_not_graded() {
        let mut s = series(400.0, 2000, [(60.0, 1.0); 3]);
        s.x.iter_mut().for_each(|v| *v = f32::NAN);
        let mut accel = BTreeMap::new();
        accel.insert(("IMU", 0u8), s);
        let report = analyze(&BTreeMap::new(), &accel);
        // Y and Z are graded, the dead X axis is not, and there is no
        // spectrum without three usable axes.
        assert_eq!(report.verdict, Verdict::Pass);
        assert_eq!(report.accel[0].x.ac_rms, 0.0);
        assert!(report.fft.is_none());

        // VIBE records whose levels are all NaN carry no level to grade,
        // but their clip counter still counts.
        let mut acc = VibeAcc::default();
        acc.add([f64::NAN; 3], Some(0.0));
        acc.add([f64::NAN; 3], Some(250.0));
        let mut vibe = BTreeMap::new();
        vibe.insert(0u8, acc);
        let report = analyze(&vibe, &BTreeMap::new());
        assert_eq!(report.max_vibe_ms2, None);
        assert_eq!(report.clip_count, 250);
        assert_eq!(report.verdict, Verdict::Fail);

        // With the counter at rest nothing was measured: not a pass.
        vibe.insert(0u8, self::vibe([f64::NAN; 3], &[0.0, 0.0]));
        let report = analyze(&vibe, &BTreeMap::new());
        assert_eq!(report.verdict, Verdict::NoData);
        assert!(report.reasons[0].contains("no finite vibration level"));
    }
}
