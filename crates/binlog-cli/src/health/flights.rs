//! Tells the flights of a log apart by their clock.
//!
//! Timestamps count from boot, so in a file joined from two flights they
//! start again. Sorted by time alone the flights interleave, and a sample is
//! compared with one from the other flight. A damaged timestamp looks much
//! the same for a moment: the clock jumps, and then it is back.
//!
//! What a jump means shows only in the records after it. So the log is cut
//! into [`Segment`]s while it is read, at every jump of the clock, and each
//! collected sample keeps the number of its segment. At the end
//! [`FlightClock::resolve`] gives every segment its flight, and the segments
//! with damaged timestamps a time that fits their neighbours.

/// Timestamps this close together belong to one segment, in either order.
const JUMP_US: i128 = 1_000_000;
/// A clock that is back within this many records was damaged in between.
const MAX_DAMAGED: usize = 8;
/// A step this many times longer than the usual one is out of the ordinary.
const ABNORMAL: i128 = 4;
/// One or two records this far from the rest of their flight have a damaged
/// timestamp: 60 s.
const STRAY_US: i128 = 60_000_000;

/// Records in log order without a jump of the clock between them.
#[derive(Debug, Clone, Copy)]
struct Segment {
    first: u64,
    last: u64,
    records: usize,
    /// Records later than the one before them.
    advances: usize,
    /// Another log starts between the segment before this one and here.
    joined: bool,
}

impl Segment {
    /// The mean step, or 0 for a clock that stands still.
    fn cadence(&self) -> i128 {
        step(self.first, self.last).max(0) / self.advances.max(1) as i128
    }
}

fn step(from: u64, to: u64) -> i128 {
    i128::from(to) - i128::from(from)
}

/// The second largest step, which one long gap does not change.
fn second_largest(steps: impl Iterator<Item = i128>) -> i128 {
    let (mut first, mut second) = (0, 0);
    for step in steps {
        if step > first {
            (first, second) = (step, first);
        } else {
            second = second.max(step);
        }
    }
    second
}

/// Follows the clock while a log is read.
#[derive(Debug, Default)]
pub(crate) struct FlightClock {
    segments: Vec<Segment>,
    /// A log started since the latest record.
    joined: bool,
}

impl FlightClock {
    /// Notes the definition of `FMT` itself. Every log starts with it, so
    /// further on it is where a file was joined, and a clock that jumps there
    /// is not damaged.
    pub(crate) fn log_starts(&mut self) {
        self.joined = true;
    }

    /// The segment of a record with this timestamp. Call it once per record,
    /// in log order.
    pub(crate) fn segment_at(&mut self, time_us: u64) -> u32 {
        let joined = std::mem::take(&mut self.joined);
        match self.segments.last_mut() {
            Some(open) if step(open.last, time_us).abs() <= JUMP_US => {
                open.advances += usize::from(time_us > open.last);
                open.records += 1;
                open.last = time_us;
            }
            _ => self.segments.push(Segment {
                first: time_us,
                last: time_us,
                records: 1,
                advances: 0,
                joined,
            }),
        }
        self.segment()
    }

    /// The segment of a record without a timestamp.
    pub(crate) fn segment(&self) -> u32 {
        self.segments.len().saturating_sub(1) as u32
    }

    /// Finds the flights.
    pub(crate) fn resolve(&self) -> Flights {
        let segments = &self.segments[..];
        let mut places: Vec<Place> = Vec::with_capacity(segments.len());
        // The flight so far: its number, first segment, last good timestamp,
        // records and advances, and its latest steps from segment to segment.
        let mut flight = 0;
        let mut start = 0;
        let mut established = Vec::new();
        let mut usual = Usual::default();
        let mut last = 0;
        let mut i = 0;
        while let Some(segment) = segments.get(i) {
            if i > start {
                let entry = step(last, segment.first);
                if let Some(count) = self.excursion(i, last, usual.cadence()) {
                    let back = step(last, segments[i + count].first);
                    for k in 1..=count as i128 {
                        let share = (back * k / (count as i128 + 1)).max(0);
                        places.push(Place::moved(flight, last.saturating_add(share as u64)));
                    }
                    i += count;
                    usual.add_step(back);
                    usual.add_segment(&segments[i]);
                } else if entry < 0 {
                    established.push(usual.is_flight());
                    flight += 1;
                    start = i;
                    usual = Usual::default();
                    continue;
                } else if self.is_stray_end(i, entry, usual.cadence()) {
                    places.push(Place::moved(flight, last));
                    i += 1;
                    continue;
                } else {
                    if self.is_stray_start(start, i, entry) {
                        places[start].time_us = Some(segment.first);
                    }
                    usual.add_step(entry);
                    usual.add_segment(segment);
                }
            } else {
                usual.add_segment(segment);
            }
            places.push(Place {
                flight,
                time_us: None,
            });
            last = segments[i].last;
            i += 1;
        }
        established.push(usual.is_flight());
        self.absorb_fragments(&mut places, &established);
        Flights { places }
    }

    /// The number of segments from `i` on with damaged timestamps, if the
    /// clock is soon back at `last` as if nothing had happened.
    ///
    /// A clock that starts again can also pass its old time, so both the way
    /// out and the way back have to be out of the ordinary, and the records
    /// in between must not run on like a flight, unless they are far in the
    /// future. Nor does a clock come back from another log.
    fn excursion(&self, i: usize, last: u64, usual: i128) -> Option<usize> {
        let mut records = 0;
        let mut advances = 0;
        for count in 1..=MAX_DAMAGED {
            let end = i + count;
            let back = self.segments.get(end)?;
            let run = &self.segments[i..end];
            let tail = run[count - 1];
            if back.joined || tail.joined {
                return None;
            }
            records += tail.records;
            advances += tail.advances;
            let runs_on = tail.advances >= 2 && step(last, tail.first) <= STRAY_US;
            if runs_on || (records > MAX_DAMAGED && advances > 0) {
                return None;
            }
            let usual = usual.max(regular_cadence(run)).max(self.cadence_after(end));
            let abnormal = |step: i128| step < 0 || step > JUMP_US.max(ABNORMAL * usual);
            let gap = step(last, back.first);
            let missing = records.min(MAX_DAMAGED) as i128 + 1;
            // One early record can also sit next to a gap in the log. Then
            // the clock is still far closer to its old time than to that one.
            let way_back = step(tail.last, back.first);
            let isolated = count == 1 && records <= 2 && advances == 0 && way_back > 0;
            let resumes = gap >= -JUMP_US
                && (gap <= JUMP_US.max(missing * 2 * usual)
                    || (isolated && gap <= STRAY_US.min(way_back / ABNORMAL)));
            if resumes && abnormal(step(last, run[0].first)) && abnormal(way_back) {
                return Some(count);
            }
        }
        None
    }

    /// The usual step between the segments that follow `i`. Steps next to a
    /// step back can belong to a damaged timestamp and do not count.
    fn cadence_after(&self, i: usize) -> i128 {
        let ahead = &self.segments[i..self.segments.len().min(i + MAX_DAMAGED + 1)];
        let gap = |k: usize| Some(step(ahead.get(k)?.last, ahead.get(k + 1)?.first));
        let back = |k: Option<usize>| k.and_then(gap).is_some_and(|step| step < 0);
        second_largest((0..ahead.len()).filter_map(|k| {
            let beside_back = back(k.checked_sub(1)) || back(Some(k + 1));
            gap(k).filter(|step| *step > 0 && !beside_back)
        }))
    }

    /// True if the flight ends with one or two records far in the future.
    fn is_stray_end(&self, i: usize, entry: i128, usual: i128) -> bool {
        let segment = &self.segments[i];
        let ends = self
            .segments
            .get(i + 1)
            .is_none_or(|next| next.first < segment.last);
        ends && segment.records <= 2 && entry > STRAY_US.max(ABNORMAL * usual)
    }

    /// True if the flight starts with one or two records long before the
    /// others.
    fn is_stray_start(&self, start: usize, i: usize, entry: i128) -> bool {
        let usual = self.cadence_after(i).max(self.segments[i].cadence());
        start + 1 == i
            && self.segments[start].records <= 2
            && entry > STRAY_US.max(ABNORMAL * usual)
    }

    /// Records whose clock does not run are no flight. They count towards
    /// the flight before them, or else the next one.
    fn absorb_fragments(&self, places: &mut [Place], established: &[bool]) {
        let is_flight = |flight: u32| established.get(flight as usize) == Some(&true);
        let mut before: Option<(u32, u64)> = None;
        for (place, segment) in places.iter_mut().zip(&self.segments) {
            if is_flight(place.flight) {
                before = Some((place.flight, place.time_us.unwrap_or(segment.last)));
            } else if let Some((flight, time_us)) = before {
                *place = Place::moved(flight, time_us);
            }
        }
        let mut after: Option<(u32, u64)> = None;
        for (place, segment) in places.iter_mut().zip(&self.segments).rev() {
            if is_flight(place.flight) {
                after = Some((place.flight, place.time_us.unwrap_or(segment.first)));
            } else if let Some((flight, time_us)) = after {
                *place = Place::moved(flight, time_us);
            }
        }
    }
}

/// The step of a run of segments that goes forward evenly, or 0.
fn regular_cadence(run: &[Segment]) -> i128 {
    let steps = || run.windows(2).map(|pair| step(pair[0].last, pair[1].first));
    let longest = steps().max().unwrap_or(0);
    let shortest = steps().min().unwrap_or(0);
    if shortest > 0 && longest <= ABNORMAL * shortest {
        longest
    } else {
        0
    }
}

/// How the clock of the current flight usually moves.
#[derive(Debug, Default)]
struct Usual {
    records: usize,
    advances: usize,
    /// Mean step within the latest segment.
    within: i128,
    /// The latest steps from segment to segment.
    between: std::collections::VecDeque<i128>,
}

impl Usual {
    fn add_segment(&mut self, segment: &Segment) {
        self.records += segment.records;
        self.advances += segment.advances;
        self.within = segment.cadence();
    }

    fn add_step(&mut self, step: i128) {
        self.advances += usize::from(step > 0);
        if step > JUMP_US {
            if self.between.len() == MAX_DAMAGED {
                self.between.pop_front();
            }
            self.between.push_back(step);
        }
    }

    /// The usual step. A single gap is only taken for one in a flight of a
    /// few records.
    fn cadence(&self) -> i128 {
        let between = match self.between.len() {
            1 if self.records < 10 => self.between[0],
            _ => second_largest(self.between.iter().copied()),
        };
        self.within.max(between)
    }

    /// True if the clock ran on for at least three records.
    fn is_flight(&self) -> bool {
        self.advances >= 2 || (self.advances == 1 && self.records >= 10)
    }
}

/// Where the records of a segment belong.
#[derive(Debug, Clone, Copy)]
struct Place {
    flight: u32,
    /// The time to use instead of a damaged timestamp.
    time_us: Option<u64>,
}

impl Place {
    fn moved(flight: u32, time_us: u64) -> Self {
        Self {
            flight,
            time_us: Some(time_us),
        }
    }
}

/// The flight of every segment. Later flights have higher numbers.
#[derive(Debug, Default)]
pub(crate) struct Flights {
    places: Vec<Place>,
}

impl Flights {
    /// The flight of a segment, and the time of its records if their own is
    /// damaged.
    pub(crate) fn place(&self, segment: u32) -> (u32, Option<u64>) {
        self.places
            .get(segment as usize)
            .map_or((0, None), |place| (place.flight, place.time_us))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const S: u64 = 1_000_000;

    /// Flight and time of every stamp.
    fn resolve(stamps: &[u64]) -> Vec<(u32, u64)> {
        let mut clock = FlightClock::default();
        let segments: Vec<u32> = stamps.iter().map(|t| clock.segment_at(*t)).collect();
        let flights = clock.resolve();
        segments
            .iter()
            .zip(stamps)
            .map(|(segment, stamp)| {
                let (flight, time) = flights.place(*segment);
                (flight, time.unwrap_or(*stamp))
            })
            .collect()
    }

    fn flights(stamps: &[u64]) -> Vec<u32> {
        resolve(stamps).into_iter().map(|row| row.0).collect()
    }

    fn series(start: u64, step: u64, count: u64) -> Vec<u64> {
        (0..count).map(|i| start + i * step).collect()
    }

    #[test]
    fn disorder_and_gaps_are_one_flight() {
        assert!(flights(&[]).is_empty());
        assert_eq!(flights(&[5 * S, 5 * S + 9, 5 * S, 4 * S, 90 * S]), [0; 5]);
        let gap = [series(S, S / 10, 50), series(100 * S, S / 10, 50)].concat();
        assert_eq!(flights(&gap), [0; 100]);
    }

    /// Whatever the pace of the two flights, and wherever in the time of the
    /// first one the second starts.
    #[test]
    fn a_clock_that_starts_again_is_a_new_flight() {
        for first in [S / 10, S / 2, S, 2 * S, 5 * S] {
            for second in [S / 10, S / 2, S, 2 * S, 5 * S] {
                for count in [4, 10, 20] {
                    let before = series(0, first, count);
                    let end = before[before.len() - 1];
                    for start in (0..end.saturating_sub(S)).step_by(S as usize / 4) {
                        let stamps = [before.clone(), series(start, second, count)].concat();
                        let expected = [vec![0; count as usize], vec![1; count as usize]].concat();
                        assert_eq!(flights(&stamps), expected, "{stamps:?}");
                    }
                }
            }
        }
    }

    #[test]
    fn damaged_timestamps_stay_in_their_flight() {
        for pace in [S / 10, S, 2 * S] {
            let clean = series(100 * S, pace, 40);
            for run in 1..=3 {
                for damage in [
                    [0; 3],
                    [u64::MAX; 3],
                    [0, u64::MAX, 3 * S],
                    [7_000 * S, 5, 9 * S],
                ] {
                    for at in 0..=clean.len() - run {
                        let mut stamps = clean.clone();
                        stamps[at..at + run].copy_from_slice(&damage[..run]);
                        let rows = resolve(&stamps);
                        assert!(rows.iter().all(|row| row.0 == rows[0].0), "{stamps:?}");
                        if at > 2 && at + run < clean.len() {
                            // The damaged ones are back where they were. Equal
                            // stamps in a row share one place.
                            let off = (run as u64 - 1) * pace + 1;
                            for (row, time) in rows.iter().zip(&clean) {
                                assert!(row.1.abs_diff(*time) <= off, "{stamps:?}");
                            }
                        }
                    }
                }
            }
        }
    }
}
