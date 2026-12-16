//! Radix-2 FFT and Welch spectral estimation.
//!
//! [`Fft`] is an in-place iterative Cooley-Tukey transform for power of two
//! sizes. [`welch`] averages Hann windowed, linearly detrended, half
//! overlapping segments into a one-sided power spectral density, the same
//! estimate as `scipy.signal.welch(window="hann", detrend="linear")`.

use std::f64::consts::PI;

/// A planned radix-2 FFT of a fixed power of two size.
#[derive(Debug, Clone)]
pub struct Fft {
    n: usize,
    /// Bit reversed index of every position.
    reversed: Vec<u32>,
    /// `cos(2 pi k / n)` for `k < n / 2`.
    cos: Vec<f64>,
    /// `sin(2 pi k / n)` for `k < n / 2`.
    sin: Vec<f64>,
}

impl Fft {
    /// Plans a transform of `n` points. `n` must be a power of two and at
    /// least 2, otherwise `None` is returned.
    pub fn new(n: usize) -> Option<Self> {
        if n < 2 || !n.is_power_of_two() || n > (1 << 30) {
            return None;
        }
        let bits = n.trailing_zeros();
        let reversed = (0..n as u32)
            .map(|i| i.reverse_bits() >> (32 - bits))
            .collect();
        let half = n / 2;
        let step = 2.0 * PI / n as f64;
        let cos = (0..half).map(|k| (step * k as f64).cos()).collect();
        let sin = (0..half).map(|k| (step * k as f64).sin()).collect();
        Some(Self {
            n,
            reversed,
            cos,
            sin,
        })
    }

    /// Transform size.
    pub fn len(&self) -> usize {
        self.n
    }

    /// Always false: a plan has at least two points.
    pub fn is_empty(&self) -> bool {
        false
    }

    /// Forward transform in place: `X[k] = sum x[j] exp(-2 pi i j k / n)`.
    ///
    /// `re` and `im` hold the real and imaginary parts. Both must have
    /// exactly [`len`](Self::len) elements; other lengths are left untouched
    /// and `false` is returned.
    pub fn forward(&self, re: &mut [f64], im: &mut [f64]) -> bool {
        let n = self.n;
        if re.len() != n || im.len() != n {
            return false;
        }
        for (i, &j) in self.reversed.iter().enumerate() {
            let j = j as usize;
            if i < j {
                re.swap(i, j);
                im.swap(i, j);
            }
        }
        let mut size = 2;
        while size <= n {
            let half = size / 2;
            let stride = n / size;
            for (re_block, im_block) in re.chunks_exact_mut(size).zip(im.chunks_exact_mut(size)) {
                let (re_lo, re_hi) = re_block.split_at_mut(half);
                let (im_lo, im_hi) = im_block.split_at_mut(half);
                for k in 0..half {
                    let wr = self.cos[k * stride];
                    let wi = -self.sin[k * stride];
                    let tr = re_hi[k] * wr - im_hi[k] * wi;
                    let ti = re_hi[k] * wi + im_hi[k] * wr;
                    re_hi[k] = re_lo[k] - tr;
                    im_hi[k] = im_lo[k] - ti;
                    re_lo[k] += tr;
                    im_lo[k] += ti;
                }
            }
            size *= 2;
        }
        true
    }
}

/// The largest power of two that is not larger than `n` (0 for 0).
pub fn floor_pow2(n: usize) -> usize {
    if n == 0 {
        0
    } else {
        1 << (usize::BITS - 1 - n.leading_zeros())
    }
}

/// A one-sided spectrum estimate.
#[derive(Debug, Clone, PartialEq)]
pub struct Spectrum {
    /// Sample rate in Hz.
    pub sample_rate: f64,
    /// Window (segment) size in samples.
    pub window_size: usize,
    /// Number of averaged segments.
    pub segments: usize,
    /// Power spectral density per bin, in signal units squared per Hz.
    /// `window_size / 2 + 1` bins from 0 Hz to the Nyquist frequency.
    pub psd: Vec<f64>,
    /// Amplitude spectrum per bin, in signal units: a sine of amplitude `A`
    /// centred on a bin shows a peak of height `A`.
    pub amplitude: Vec<f64>,
}

impl Spectrum {
    /// Frequency spacing of the bins in Hz.
    pub fn resolution(&self) -> f64 {
        self.sample_rate / self.window_size as f64
    }

    /// Centre frequency of bin `k` in Hz.
    pub fn frequency(&self, k: usize) -> f64 {
        k as f64 * self.resolution()
    }

    /// Power in the band `lo <= f < hi`, in signal units squared. The last
    /// bin (Nyquist) is included if `hi` is infinite or past it.
    pub fn band_power(&self, lo: f64, hi: f64) -> f64 {
        let df = self.resolution();
        self.psd
            .iter()
            .enumerate()
            .filter(|(k, _)| {
                let f = *k as f64 * df;
                f >= lo && f < hi
            })
            .map(|(_, p)| p * df)
            .sum()
    }

    /// Total power over all bins, which approximates the variance of the
    /// detrended signal.
    pub fn total_power(&self) -> f64 {
        self.band_power(0.0, f64::INFINITY)
    }
}

/// Welch estimate with a periodic Hann window, 50 % overlap and linear
/// detrending of every segment.
///
/// `window_size` must be a power of two, at least 4 and not larger than the
/// signal. Returns `None` otherwise, or if the sample rate is not positive.
pub fn welch(samples: &[f64], sample_rate: f64, window_size: usize) -> Option<Spectrum> {
    if window_size < 4
        || window_size > samples.len()
        || !sample_rate.is_finite()
        || sample_rate <= 0.0
    {
        return None;
    }
    let fft = Fft::new(window_size)?;
    let n = window_size;
    let window: Vec<f64> = (0..n)
        .map(|i| 0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos())
        .collect();
    let window_sum: f64 = window.iter().sum();
    let window_power: f64 = window.iter().map(|w| w * w).sum();

    let bins = n / 2 + 1;
    let mut power = vec![0.0f64; bins];
    let mut re = vec![0.0f64; n];
    let mut im = vec![0.0f64; n];
    let hop = n / 2;
    let mut segments = 0usize;
    let mut start = 0;
    while start + n <= samples.len() {
        let segment = &samples[start..start + n];
        let (slope, intercept) = linear_fit(segment);
        for (i, ((r, m), (&x, &w))) in re
            .iter_mut()
            .zip(im.iter_mut())
            .zip(segment.iter().zip(&window))
            .enumerate()
        {
            *r = (x - (intercept + slope * i as f64)) * w;
            *m = 0.0;
        }
        fft.forward(&mut re, &mut im);
        for (p, (r, m)) in power.iter_mut().zip(re.iter().zip(&im)) {
            *p += r * r + m * m;
        }
        segments += 1;
        start += hop;
    }
    if segments == 0 {
        return None;
    }

    let mut psd = Vec::with_capacity(bins);
    let mut amplitude = Vec::with_capacity(bins);
    for (k, total) in power.iter().enumerate() {
        let mean = total / segments as f64;
        // One-sided: every bin except DC and Nyquist carries the power of
        // its negative frequency twin as well.
        let sides = if k == 0 || k == n / 2 { 1.0 } else { 2.0 };
        psd.push(sides * mean / (sample_rate * window_power));
        let spectrum = sides * mean / (window_sum * window_sum);
        amplitude.push((2.0 * spectrum).sqrt());
    }
    Some(Spectrum {
        sample_rate,
        window_size,
        segments,
        psd,
        amplitude,
    })
}

/// Least squares line through `y[i]` at `x = i`. Returns (slope, intercept).
fn linear_fit(y: &[f64]) -> (f64, f64) {
    let n = y.len() as f64;
    if y.len() < 2 {
        return (0.0, y.first().copied().unwrap_or(0.0));
    }
    let mean_x = (n - 1.0) / 2.0;
    let mean_y = y.iter().sum::<f64>() / n;
    let mut sxy = 0.0;
    let mut sxx = 0.0;
    for (i, &v) in y.iter().enumerate() {
        let dx = i as f64 - mean_x;
        sxy += dx * (v - mean_y);
        sxx += dx * dx;
    }
    let slope = if sxx > 0.0 { sxy / sxx } else { 0.0 };
    (slope, mean_y - slope * mean_x)
}

/// A spectral peak.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Peak {
    /// Bin index of the local maximum.
    pub bin: usize,
    /// Frequency in Hz, refined by parabolic interpolation around the bin.
    pub frequency: f64,
    /// Power spectral density at the bin.
    pub psd: f64,
    /// Amplitude of the peak, interpolated between bins the same way as
    /// the frequency. Without interpolation a tone that falls between two
    /// bins would read up to 15 % low under a Hann window; with it the
    /// error stays within about 4 %.
    pub amplitude: f64,
}

/// The `count` strongest peaks at or above `min_frequency`, strongest first.
///
/// A peak is a local maximum of the amplitude spectrum whose prominence
/// (height above the higher of the two valleys that separate it from a
/// taller peak) is at least 5 % of the largest amplitude in range. If
/// nothing qualifies the single largest bin is returned.
pub fn top_peaks(spectrum: &Spectrum, min_frequency: f64, count: usize) -> Vec<Peak> {
    let amp = &spectrum.amplitude;
    let first = (0..amp.len())
        .find(|&k| k > 0 && spectrum.frequency(k) >= min_frequency)
        .unwrap_or(amp.len());
    let range = &amp[first.min(amp.len())..];
    if range.len() < 3 || count == 0 {
        return Vec::new();
    }
    let highest = range.iter().copied().fold(0.0f64, f64::max);
    if highest.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
        return Vec::new();
    }
    let floor = (highest * 0.05).max(1e-300);

    let prominences = prominences(range);
    let mut found: Vec<usize> = (1..range.len() - 1)
        .filter(|&i| range[i] > range[i - 1] && range[i] >= range[i + 1])
        .filter(|&i| prominences[i] >= floor)
        .collect();
    if found.is_empty() {
        let best = range
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .map(|(i, _)| i)
            .unwrap_or(0);
        found.push(best);
    }
    found.sort_unstable_by(|&a, &b| range[b].total_cmp(&range[a]));
    found.truncate(count);
    found
        .into_iter()
        .map(|i| {
            let bin = first + i;
            let (offset, gain) = parabolic_peak(amp, bin);
            Peak {
                bin,
                frequency: (bin as f64 + offset) * spectrum.resolution(),
                psd: spectrum.psd[bin],
                amplitude: amp[bin] * gain,
            }
        })
        .collect()
}

/// Height of every bin above the higher of its two bases, in O(n).
///
/// The base on one side is the lowest value between the bin and the
/// nearest strictly higher bin on that side (or the edge of the range),
/// the bin itself included. Scanning outwards from every local maximum
/// finds the same bases, but takes quadratic time on a crafted spectrum
/// (a comb of peaks rising with frequency); a stack of falling values
/// finds every base in one pass per side.
///
/// NaN bins are neither a barrier nor a base, as in the scan. A NaN bin
/// gets NaN, which never passes the prominence floor.
fn prominences(values: &[f64]) -> Vec<f64> {
    /// Pushes the next bin and returns its base on the side already seen.
    /// The stack holds (height, lowest value since the entry below), with
    /// heights strictly falling from the bottom to the top.
    fn base(stack: &mut Vec<(f64, f64)>, height: f64) -> f64 {
        let mut low = height;
        while let Some(&(top, top_low)) = stack.last() {
            if top > height {
                break;
            }
            low = low.min(top_low);
            stack.pop();
        }
        stack.push((height, low));
        low
    }

    let mut out = vec![f64::NAN; values.len()];
    let mut stack: Vec<(f64, f64)> = Vec::new();
    // Left bases first, kept in `out`.
    for (slot, &height) in out.iter_mut().zip(values) {
        if !height.is_nan() {
            *slot = base(&mut stack, height);
        }
    }
    stack.clear();
    for (slot, &height) in out.iter_mut().zip(values).rev() {
        if !height.is_nan() {
            let right = base(&mut stack, height);
            *slot = height - (*slot).max(right);
        }
    }
    out
}

/// Fits a parabola through the logarithms of a peak bin and its two
/// neighbours. Returns the offset of the vertex from the bin (in bins,
/// within plus or minus one half) and the factor by which the vertex is
/// higher than the bin.
fn parabolic_peak(amp: &[f64], bin: usize) -> (f64, f64) {
    if bin == 0 || bin + 1 >= amp.len() {
        return (0.0, 1.0);
    }
    let (a, b, c) = (amp[bin - 1], amp[bin], amp[bin + 1]);
    if a <= 0.0 || b <= 0.0 || c <= 0.0 {
        return (0.0, 1.0);
    }
    let (la, lb, lc) = (a.ln(), b.ln(), c.ln());
    let curvature = la - 2.0 * lb + lc;
    if curvature >= 0.0 {
        return (0.0, 1.0);
    }
    let offset = (0.5 * (la - lc) / curvature).clamp(-0.5, 0.5);
    (offset, (-0.25 * (la - lc) * offset).exp())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sine(n: usize, fs: f64, freq: f64, amplitude: f64, offset: f64) -> Vec<f64> {
        (0..n)
            .map(|i| offset + amplitude * (2.0 * PI * freq * i as f64 / fs).sin())
            .collect()
    }

    /// Reference O(n^2) discrete Fourier transform.
    fn dft(x: &[f64]) -> (Vec<f64>, Vec<f64>) {
        let n = x.len();
        let mut re = vec![0.0; n];
        let mut im = vec![0.0; n];
        for k in 0..n {
            for (j, &v) in x.iter().enumerate() {
                let angle = -2.0 * PI * (j * k % n) as f64 / n as f64;
                re[k] += v * angle.cos();
                im[k] += v * angle.sin();
            }
        }
        (re, im)
    }

    #[test]
    fn plan_requires_a_power_of_two() {
        for n in [0, 1, 3, 6, 100, 1000] {
            assert!(Fft::new(n).is_none(), "{n}");
        }
        for n in [2, 4, 8, 1024, 65536] {
            let fft = Fft::new(n).unwrap();
            assert_eq!(fft.len(), n);
            assert!(!fft.is_empty());
        }
        let fft = Fft::new(8).unwrap();
        assert!(!fft.forward(&mut [0.0; 4], &mut [0.0; 8]));
    }

    #[test]
    fn fft_matches_the_reference_dft() {
        let mut seed = 0x9e37_79b9_7f4a_7c15u64;
        let mut noise = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64 - 0.5
        };
        for n in [2, 4, 8, 16, 64, 256] {
            let x: Vec<f64> = (0..n).map(|_| noise()).collect();
            let (want_re, want_im) = dft(&x);
            let mut re = x.clone();
            let mut im = vec![0.0; n];
            assert!(Fft::new(n).unwrap().forward(&mut re, &mut im));
            for k in 0..n {
                assert!((re[k] - want_re[k]).abs() < 1e-9, "n={n} k={k}");
                assert!((im[k] - want_im[k]).abs() < 1e-9, "n={n} k={k}");
            }
        }
    }

    #[test]
    fn fft_of_an_impulse_and_a_constant() {
        let fft = Fft::new(16).unwrap();
        let mut re = vec![0.0; 16];
        let mut im = vec![0.0; 16];
        re[0] = 1.0;
        fft.forward(&mut re, &mut im);
        assert!(re.iter().all(|v| (v - 1.0).abs() < 1e-12));
        assert!(im.iter().all(|v| v.abs() < 1e-12));

        let mut re = vec![2.5; 16];
        let mut im = vec![0.0; 16];
        fft.forward(&mut re, &mut im);
        assert!((re[0] - 40.0).abs() < 1e-12);
        assert!(re[1..].iter().all(|v| v.abs() < 1e-12));
    }

    #[test]
    fn parseval_holds() {
        let x = sine(512, 512.0, 37.0, 1.0, 0.25);
        let mut re = x.clone();
        let mut im = vec![0.0; 512];
        Fft::new(512).unwrap().forward(&mut re, &mut im);
        let time: f64 = x.iter().map(|v| v * v).sum();
        let freq: f64 = re.iter().zip(&im).map(|(r, i)| r * r + i * i).sum::<f64>() / 512.0;
        assert!((time - freq).abs() < 1e-9 * time);
    }

    #[test]
    fn floor_pow2_values() {
        assert_eq!(floor_pow2(0), 0);
        assert_eq!(floor_pow2(1), 1);
        assert_eq!(floor_pow2(2), 2);
        assert_eq!(floor_pow2(3), 2);
        assert_eq!(floor_pow2(1023), 512);
        assert_eq!(floor_pow2(1024), 1024);
        assert_eq!(floor_pow2(1025), 1024);
    }

    #[test]
    fn sine_peak_is_recovered_on_a_bin() {
        // 50 Hz at 400 Hz with a 1024 point window: bin 128 exactly.
        let fs = 400.0;
        let x = sine(8192, fs, 50.0, 2.0, -9.81);
        let spectrum = welch(&x, fs, 1024).unwrap();
        assert_eq!(spectrum.psd.len(), 513);
        assert_eq!(spectrum.segments, 15);
        let peaks = top_peaks(&spectrum, 5.0, 3);
        assert_eq!(peaks.len(), 1, "a pure tone has one peak: {peaks:?}");
        assert_eq!(peaks[0].bin, 128);
        // Linear detrending takes a sliver of an integer-period sine with
        // it, hence the tolerances.
        assert!((peaks[0].frequency - 50.0).abs() < 1e-3);
        assert!(
            (peaks[0].amplitude - 2.0).abs() < 2e-3,
            "{}",
            peaks[0].amplitude
        );
        assert!((spectrum.amplitude[128] - 2.0).abs() < 2e-3);
        // The tone's power is A^2 / 2; the constant offset is removed.
        assert!((spectrum.total_power() - 2.0).abs() < 2e-3);
        assert!((spectrum.band_power(40.0, 60.0) - 2.0).abs() < 2e-3);
        assert!(spectrum.band_power(100.0, f64::INFINITY) < 1e-6);
    }

    #[test]
    fn sine_peaks_off_bin_are_interpolated() {
        let fs = 1000.0;
        for &freq in &[17.3, 61.7, 123.45, 249.9, 433.33] {
            let x = sine(16384, fs, freq, 0.7, 1.0);
            let spectrum = welch(&x, fs, 2048).unwrap();
            let peaks = top_peaks(&spectrum, 5.0, 3);
            let best = peaks[0];
            // Bins are 0.49 Hz apart; interpolation gets well inside that.
            assert!(
                (best.frequency - freq).abs() < 0.05,
                "{freq} Hz -> {}",
                best.frequency
            );
            // The raw bin reads up to 15 % low (scalloping); the
            // interpolated amplitude is within 4 %.
            let raw = spectrum.amplitude[best.bin];
            assert!(raw <= 0.7 + 1e-3 && raw > 0.59, "{freq}: {raw}");
            assert!(
                (best.amplitude / 0.7 - 1.0).abs() < 0.04,
                "{freq}: {}",
                best.amplitude
            );
            assert!((spectrum.total_power() - 0.245).abs() < 0.003, "{freq}");
        }
    }

    #[test]
    fn several_tones_are_ranked_by_strength() {
        // 2048 point windows at 800 Hz put 50, 125 and 250 Hz on bins.
        let fs = 800.0;
        let n = 16384;
        let mut x = sine(n, fs, 50.0, 0.5, 0.0);
        for (i, v) in sine(n, fs, 125.0, 2.0, 0.0).into_iter().enumerate() {
            x[i] += v;
        }
        for (i, v) in sine(n, fs, 250.0, 1.0, 0.0).into_iter().enumerate() {
            x[i] += v;
        }
        // A slow, large swing below the minimum peak frequency is ignored.
        for (i, v) in sine(n, fs, 1.0, 5.0, 0.0).into_iter().enumerate() {
            x[i] += v;
        }
        let spectrum = welch(&x, fs, 2048).unwrap();
        let peaks = top_peaks(&spectrum, 5.0, 3);
        let freqs: Vec<f64> = peaks.iter().map(|p| p.frequency.round()).collect();
        assert_eq!(freqs, [125.0, 250.0, 50.0]);
        let amps: Vec<f64> = peaks
            .iter()
            .map(|p| (p.amplitude * 100.0).round() / 100.0)
            .collect();
        assert_eq!(amps, [2.0, 1.0, 0.5]);
        assert_eq!(top_peaks(&spectrum, 5.0, 1).len(), 1);
        assert!(top_peaks(&spectrum, 5.0, 0).is_empty());
    }

    #[test]
    fn linear_trend_is_removed() {
        let fs = 200.0;
        let x: Vec<f64> = (0..4096)
            .map(|i| 3.0 + 0.01 * i as f64 + (2.0 * PI * 25.0 * i as f64 / fs).sin())
            .collect();
        let spectrum = welch(&x, fs, 512).unwrap();
        assert!((spectrum.total_power() - 0.5).abs() < 1e-3);
        assert_eq!(top_peaks(&spectrum, 5.0, 1)[0].bin, 64);
    }

    #[test]
    fn white_noise_density_is_flat() {
        // Uniform noise in [-0.5, 0.5) has variance 1/12, spread evenly
        // from 0 to fs/2: density = (1/12) / (fs/2).
        let mut seed = 0x1234_5678_9abc_def0u64;
        let x: Vec<f64> = (0..1 << 17)
            .map(|_| {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                (seed >> 11) as f64 / (1u64 << 53) as f64 - 0.5
            })
            .collect();
        let fs = 100.0;
        let spectrum = welch(&x, fs, 256).unwrap();
        let expected = (1.0 / 12.0) / (fs / 2.0);
        let mean = spectrum.psd[1..128].iter().sum::<f64>() / 127.0;
        assert!((mean / expected - 1.0).abs() < 0.02, "{mean} vs {expected}");
        assert!((spectrum.total_power() * 12.0 - 1.0).abs() < 0.02);
    }

    /// The direct scan `prominences` replaced (quadratic on a comb).
    fn prominence_by_scan(values: &[f64], i: usize) -> f64 {
        let height = values[i];
        let mut left_min = height;
        for &v in values[..i].iter().rev() {
            if v > height {
                break;
            }
            left_min = left_min.min(v);
        }
        let mut right_min = height;
        for &v in &values[i + 1..] {
            if v > height {
                break;
            }
            right_min = right_min.min(v);
        }
        height - left_min.max(right_min)
    }

    #[test]
    fn prominences_match_the_direct_scan() {
        // Small integers make ties and plateaus common; NaN, infinities and
        // zeros are mixed in.
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        let mut next = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        for case in 0..2000 {
            let len = (next() % 64) as usize;
            let values: Vec<f64> = (0..len)
                .map(|_| match next() % 23 {
                    0 => f64::NAN,
                    1 => f64::INFINITY,
                    2 => 0.0,
                    r => (r % 7) as f64 + if case % 2 == 0 { 0.0 } else { 0.5 },
                })
                .collect();
            let fast = prominences(&values);
            assert_eq!(fast.len(), values.len());
            for (i, &v) in values.iter().enumerate() {
                if v.is_nan() {
                    assert!(fast[i].is_nan(), "case {case} bin {i}");
                    continue;
                }
                let slow = prominence_by_scan(&values, i);
                assert!(
                    fast[i] == slow || (fast[i].is_nan() && slow.is_nan()),
                    "case {case} bin {i}: {} vs {slow} in {values:?}",
                    fast[i]
                );
            }
        }
    }

    /// BL-1: a comb of peaks rising with frequency made every peak's scan
    /// run back to the start of the spectrum. 131,072 peaks over 524,289
    /// bins took minutes; the stack takes milliseconds.
    #[test]
    fn comb_spectrum_peaks_take_linear_time() {
        let bins = (1usize << 19) + 1;
        let amplitude: Vec<f64> = (0..bins)
            .map(|k| {
                if k >= 8 && k % 4 == 0 {
                    1.0 + k as f64 / bins as f64
                } else {
                    1e-3
                }
            })
            .collect();
        let spectrum = Spectrum {
            sample_rate: 1e6,
            window_size: (bins - 1) * 2,
            segments: 1,
            psd: amplitude.clone(),
            amplitude,
        };
        let started = std::time::Instant::now();
        let peaks = top_peaks(&spectrum, 5.0, 3);
        let elapsed = started.elapsed();
        assert!(
            elapsed < std::time::Duration::from_secs(5),
            "top_peaks took {elapsed:?} on a {bins} bin comb"
        );
        let found: Vec<usize> = peaks.iter().map(|p| p.bin).collect();
        // The edge bins are never local maxima: the last comb peak inside.
        let last = (bins - 2) / 4 * 4;
        assert_eq!(found, [last, last - 4, last - 8]);
    }

    #[test]
    fn welch_rejects_bad_input() {
        let x = vec![0.0; 100];
        assert!(welch(&x, 100.0, 128).is_none());
        assert!(welch(&x, 100.0, 48).is_none());
        assert!(welch(&x, 0.0, 64).is_none());
        assert!(welch(&x, f64::NAN, 64).is_none());
        assert!(welch(&x, 100.0, 2).is_none());
        // A silent signal has a spectrum of zeros and no peaks.
        let spectrum = welch(&x, 100.0, 64).unwrap();
        assert!(spectrum.psd.iter().all(|p| *p == 0.0));
        assert!(top_peaks(&spectrum, 5.0, 3).is_empty());
    }
}
