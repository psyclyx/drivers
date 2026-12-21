//! Cadence and coded packet measurements for memory-backed streams.
//! Linux `mfc_qos.c` keeps separate windows for timestamps and sizes.
//! Timestamps may be out of order. The interval for a newly inserted
//! timestamp is the smaller distance to its two current neighbours.

use crate::{Invalid, Result};
use video::Rate;

const SAMPLES: usize = 15;
const MAX_INTERVAL_US: u32 = 2_000_000;

/// High-resolution frame rate and measured compressed data rate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Measurement {
    /// Effective operating rate, in thousandths of a frame per second.
    pub milli_fps: u64,
    /// Average coded Kibit/s before codec-specific scaling.
    pub kibps: u64,
}

/// Select one of the reference cadence buckets using the interval in
/// microseconds. Zero and gaps over two seconds have no usable rate.
#[must_use]
pub const fn cadence(microseconds: u32) -> u32 {
    match microseconds {
        40_001..=2_000_000 => 24_000,
        25_001..=40_000 => 30_000,
        12_501..=25_000 => 60_000,
        6_941..=12_500 => 120_000,
        4_861..=6_940 => 180_000,
        3_126..=4_860 => 240_000,
        1..=3_125 => 480_000,
        _ => 0,
    }
}

pub(super) fn milli(rate: Rate) -> Result<u32> {
    let value = u64::from(rate.frames()) * 1000 / u64::from(rate.seconds());
    if !(1000..=480_000).contains(&value) {
        return Err(Invalid::Frequency.into());
    }
    Ok(value as u32)
}

/// One rolling measurement history per stream. Keep this separate
/// from the controller so a platform can use fixed rates instead.
pub struct History {
    times: [u64; SAMPLES],
    intervals: [u32; SAMPLES],
    timestamps: usize,
    time_index: usize,
    packets: [u32; SAMPLES],
    count: usize,
    packet_index: usize,
    current: u64,
    last: u64,
    operating: Option<u64>,
    ratio: u32,
    realtime: bool,
}

impl History {
    /// Start with a configured rate. An explicit operating rate takes
    /// priority over the estimator. A ratio of 100 preserves cadence.
    pub fn new(rate: Rate, operating: Option<Rate>, ratio: u32, realtime: bool) -> Result<Self> {
        if !(20..=i32::MAX as u32).contains(&ratio) {
            return Err(Invalid::Frequency.into());
        }
        Ok(Self {
            times: [0; SAMPLES],
            intervals: [0; SAMPLES],
            timestamps: 0,
            time_index: 0,
            packets: [0; SAMPLES],
            count: 0,
            packet_index: 0,
            current: u64::from(milli(rate)?),
            last: 0,
            operating: operating.map(milli).transpose()?.map(u64::from),
            ratio,
            realtime,
        })
    }
    /// Number of distinct timestamps currently retained.
    #[must_use]
    pub const fn samples(&self) -> usize {
        self.timestamps
    }
    /// Most recent estimated rate in thousandths of a frame per second.
    #[must_use]
    pub const fn estimated(&self) -> u64 {
        self.last
    }
    /// Record the source PTS for encode or the returned picture PTS
    /// for decode. The input unit is nanoseconds. The driver preserves
    /// the configured cadence until the fifteen-sample window fills.
    pub fn timestamp(&mut self, ns: u64) {
        let first = self.timestamps == 0;
        if !self.times[..self.timestamps].contains(&ns) {
            // Comparing against all retained values is equivalent to
            // finding the nearest predecessor and successor by PTS.
            let nearest = self.times[..self.timestamps]
                .iter()
                .enumerate()
                .filter(|(i, _)| *i != self.time_index)
                .map(|(_, v)| ns.abs_diff(*v) / 1000)
                .min()
                .unwrap_or(u64::MAX)
                .min(u64::from(MAX_INTERVAL_US));
            self.times[self.time_index] = ns;
            self.intervals[self.time_index] = nearest as u32;
            self.time_index = (self.time_index + 1) % SAMPLES;
            self.timestamps = (self.timestamps + 1).min(SAMPLES);
        }
        let rate = if first {
            0
        } else if self.timestamps < SAMPLES {
            self.current
        } else {
            let mut sorted = self.intervals;
            sorted.sort_unstable();
            u64::from(cadence(sorted[SAMPLES / 2]))
        };
        self.last = rate.min(480_000) * u64::from(self.ratio) / 100;
    }

    /// Record a coded input for decode or a produced bitstream chunk
    /// for encode. The vendor floors average bits per frame to Kibit
    /// before multiplying by the measured whole-frame rate.
    #[must_use]
    pub fn packet(&mut self, bytes: u32) -> Measurement {
        self.packets[self.packet_index] = bytes;
        self.packet_index = (self.packet_index + 1) % SAMPLES;
        self.count = (self.count + 1).min(SAMPLES);
        let sum = self.packets.iter().copied().map(u64::from).sum::<u64>();
        let kibps = (sum * 8 / self.count as u64 / 1024) * (self.last / 1000);
        if let Some(target) = self.operating {
            if self.timestamps == SAMPLES || target > self.current {
                self.current = target;
            }
        } else if !self.realtime {
            self.current = self.current.max(240_000);
        } else if self.last != 0 {
            self.current = self.last;
        }
        Measurement {
            milli_fps: self.current,
            kibps,
        }
    }
}
