//! MFC core frequency and bus reservations. Linux `mfc.c` builds a
//! bitrate table. `mfc_core_qos.c` combines per-context block rates,
//! firmware overhead, codec complexity and bus profiles. The caller
//! supplies the calibration tables for its hardware and firmware.
//!
//! Parse the session header, obtain [`crate::Instance::workload`] and
//! retain one [`Workload`] per active session. Apply [`Workload::observe`]
//! to each decoder report. Optionally update rates using [`History`].
//! Recalculate [`Policy::plan`] when any input or the active set changes.
//! Use [`Governor`] to drive the platform in order and preserve
//! cancellation state. Quiesce the codec before lowering its clocks
//! and give [`crate::Controller::set_frequency`] the actual clock in
//! kHz for the firmware watchdog.

use crate::{Invalid, Result, wire::frame_timeout};
use interconnect::Traffic;
use video::{Codec, Mode};

mod history;
#[cfg(kani)]
mod proofs;
pub use history::{History, Measurement, cadence};
mod workload;
pub use workload::{Tools, Weights, Workload};
mod vote;
pub use vote::{Clock, Governor, Resources, Step, Vote};

/// Memory model used to calibrate one UHD frame's bandwidth.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Compression {
    /// Ordinary uncompressed raw images.
    Linear,
    /// Block-compressed raw input or decoder output.
    Sbwc,
    /// Block compression only on private encoder references.
    References,
}

/// Normalized index for a memory throughput calibration entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Key {
    /// AVC includes MVC, HEVC includes BPG and MPEG-4 includes legacy formats.
    pub mode: Mode,
    /// Separate depth profiles for HEVC, VP9 and AV1.
    pub ten_bit: bool,
    /// Which image buffers use block compression.
    pub compression: Compression,
}

impl Workload {
    /// Map this stream to the vendor's bandwidth profile family.
    #[must_use]
    pub const fn key(self) -> Key {
        let codec = match self.mode.codec {
            Codec::H264 | Codec::H264Mvc => Codec::H264,
            Codec::Hevc | Codec::Bpg => Codec::Hevc,
            Codec::Vp8 => Codec::Vp8,
            Codec::Vp9 => Codec::Vp9,
            Codec::Av1 => Codec::Av1,
            _ => Codec::Mpeg4,
        };
        let ten_bit = matches!(codec, Codec::Hevc | Codec::Vp9 | Codec::Av1)
            && self.tools.contains(Tools::TEN_BIT);
        let compression = if self.pixel.sbwc() {
            Compression::Sbwc
        } else if !self.mode.decoding()
            && self.tools.contains(Tools::COMPRESSED_REFS)
            && matches!(codec, Codec::H264 | Codec::Hevc | Codec::Vp9)
        {
            Compression::References
        } else {
            Compression::Linear
        };
        Key {
            mode: Mode {
                codec,
                direction: self.mode.direction,
            },
            ten_bit,
            compression,
        }
    }
}

/// Per-UHD-frame BTS coefficients, in decimal kB/s at one frame/s.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reference {
    /// Surface, codec and direction.
    pub key: Key,
    /// Peak throughput.
    pub peak: u32,
    /// Average reads.
    pub read: u32,
    /// Average writes.
    pub write: u32,
}

impl Reference {
    /// Apply the `mfc_core_qos.h` UHD ceiling, RGB correction and
    /// nonzero per-component floor, then convert to bytes per second.
    pub fn traffic(self, work: Workload) -> Result<Traffic> {
        const UHD: u64 = 32_400;
        if self.key != work.key() {
            return Err(Invalid::Qos.into());
        }
        let count = work.blocks()?.min(UHD * 120);
        let extra = u128::from((work.pixel.rgb_bytes() * 8).saturating_sub(12) / 8)
            * u128::from(work.size.pixels())
            * u128::from(work.milli_fps / 1000)
            / 1024;
        let scale = |value: u32| {
            let base = (u64::from(value) * count) / UHD;
            u32::try_from((u128::from(base) + extra).max(1)).map_err(|_| Invalid::Overflow)
        };
        Ok(Traffic::kbps(
            scale(self.read)?,
            scale(self.write)?,
            scale(self.peak)?,
            0,
        ))
    }
}

/// One platform QoS step. Different rows can use the same codec
/// frequency while requiring different memory or interconnect rates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Row {
    /// Select this row only above this weighted blocks/s threshold.
    pub threshold: u32,
    /// Codec clock minimum in kHz.
    pub mfc: u32,
    /// Internal interconnect clock minimum in kHz.
    pub internal: u32,
    /// Memory interface clock minimum in kHz.
    pub memory: u32,
    /// Firmware time per picture in microseconds at this step.
    pub firmware_us: u32,
    /// Optional bound BTS scenario.
    pub scenario: Option<usize>,
}

/// Data supplied by the platform. Frequencies are in kHz and coded
/// stream rates are in Kibit/s, matching the reference bitrate table.
#[derive(Clone, Copy)]
pub struct Calibration<'a> {
    /// Per-codec throughput divisors.
    pub weights: Weights,
    /// Core macroblock processing capacity per second.
    pub maximum: u32,
    /// Increasing threshold table for any decoder or mixed workloads.
    pub mixed: &'a [Row],
    /// Increasing threshold table for encoder-only workloads.
    pub encoding: &'a [Row],
    /// Increasing codec clock levels used for bitrate-based selection.
    pub frequencies: &'a [u32],
    /// Peak AVC/HEVC bitrate followed by the peak for other codecs.
    pub kibps: [u32; 2],
    /// BTS entries, or `None` when the platform has no bandwidth port.
    pub references: Option<&'a [Reference]>,
}

/// Checked calibration borrowed for one core.
#[derive(Clone, Copy)]
pub struct Policy<'a>(Calibration<'a>);

/// Work accumulated over a set of simultaneously running sessions.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Demand {
    /// Whether any decoder is active.
    pub decoding: bool,
    /// Sum of whole frame rates.
    pub fps: u64,
    /// Raw 16 by 16 macroblocks per second.
    pub raw: u64,
    /// Macroblocks per second after complexity weighting.
    pub weighted: u64,
    /// Coded Kibit/s after scaling measured low-throughput formats.
    pub kibps: u64,
    /// Total BTS traffic, adding the peak from each active stream.
    pub traffic: Traffic,
}

impl Demand {
    /// Checked aggregation for simultaneous streams.
    pub fn combine(self, other: Self) -> Result<Self> {
        let add = |a: u64, b: u64| a.checked_add(b).ok_or(Invalid::Overflow);
        Ok(Self {
            decoding: self.decoding || other.decoding,
            fps: add(self.fps, other.fps)?,
            raw: add(self.raw, other.raw)?,
            weighted: add(self.weighted, other.weighted)?,
            kibps: add(self.kibps, other.kibps)?,
            traffic: self
                .traffic
                .checked_add(other.traffic)
                .ok_or(Invalid::Overflow)?,
        })
    }
}

/// Selection result, including sufficient information to diagnose
/// overload and decide whether to admit another stream.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Plan {
    /// Aggregated load before host and firmware overhead.
    pub demand: Demand,
    /// Row in the mixed or encoder-only table, absent for an idle core.
    pub row: Option<usize>,
    /// Weighted blocks/s after accounting for software overhead.
    pub blocks: u64,
    /// Codec kHz required by the aggregate bitrate alone.
    pub bitrate_floor: u32,
    /// Processing demand or coded bitrate exceeds the calibration.
    pub overloaded: bool,
    /// Effective platform resource requests.
    pub vote: Vote,
}

impl<'a> Policy<'a> {
    /// Validate every divisor and table ordering before any vote.
    pub fn new(data: Calibration<'a>) -> Result<Self> {
        let [fast, slow] = data.kibps;
        if data.maximum == 0
            || !data.weights.valid()
            || slow == 0
            || fast < slow
            || data.frequencies.first().is_none_or(|&v| v == 0)
            || data.frequencies.windows(2).any(|v| v[0] >= v[1])
        {
            return Err(Invalid::Qos.into());
        }
        for &rate in data.frequencies {
            frame_timeout(rate)?;
        }
        for table in [data.mixed, data.encoding] {
            if table.first().is_none_or(|v| v.threshold != 0)
                || table.windows(2).any(|v| v[0].threshold >= v[1].threshold)
            {
                return Err(Invalid::Qos.into());
            }
            for row in table {
                if row.mfc == 0 {
                    return Err(Invalid::Qos.into());
                }
                frame_timeout(row.mfc)?;
            }
        }
        if let Some(entries) = data.references {
            for (i, entry) in entries.iter().enumerate() {
                if entries[..i].iter().any(|e| e.key == entry.key) {
                    return Err(Invalid::Qos.into());
                }
            }
        }
        Ok(Self(data))
    }
    /// Coded throughput lowers the available per-picture budget on
    /// slower codecs. Apply the reference ratio after averaging.
    pub fn demand(self, work: Workload) -> Result<Demand> {
        let raw = work.blocks()?;
        let weighted = self.0.weights.weighted(work, raw)?;
        let [fast, slow] = self.0.kibps;
        let ratio = if work.measured && !work.high_performance() {
            fast / slow
        } else {
            1
        };
        let kibps = work
            .kibps
            .checked_mul(u64::from(ratio))
            .ok_or(Invalid::Overflow)?;
        let traffic = if let Some(entries) = self.0.references {
            entries
                .iter()
                .find(|entry| entry.key == work.key())
                .ok_or(Invalid::Qos)?
                .traffic(work)?
        } else {
            Traffic::OFF
        };
        Ok(Demand {
            decoding: work.mode.decoding(),
            fps: work.milli_fps / 1000,
            raw,
            weighted,
            kibps,
            traffic,
        })
    }
    /// Smallest MFC frequency covering the measured bitrate. The
    /// reference rounds down the percentage before scaling the ceiling.
    #[must_use]
    pub fn bitrate_floor(self, kibps: u64) -> u32 {
        let table = self.0.frequencies;
        let last = table[table.len() - 1];
        table
            .iter()
            .copied()
            .find(|&f| {
                let percent = u64::from(f) * 100 / u64::from(last);
                kibps <= u64::from(self.0.kibps[0]) * percent / 100
            })
            .unwrap_or(last)
    }
    /// Sum streams and scan from the highest step to the first row
    /// whose threshold is strictly exceeded. An empty set releases all
    /// resources. A missing bandwidth calibration fails the request.
    pub fn plan(self, streams: impl IntoIterator<Item = Workload>) -> Result<Plan> {
        let mut active = false;
        let mut demand = Demand::default();
        for stream in streams {
            demand = demand.combine(self.demand(stream)?)?;
            active = true;
        }
        if !active {
            return Ok(Plan::default());
        }
        let table = if demand.decoding {
            self.0.mixed
        } else {
            self.0.encoding
        };
        let maximum = u64::from(self.0.maximum);
        for (index, row) in table.iter().enumerate().rev() {
            let (blocks, saturated) =
                adjust(demand.weighted, demand.fps, row.firmware_us, maximum)?;
            if index == 0 || blocks > u64::from(row.threshold) {
                let bitrate_floor = self.bitrate_floor(demand.kibps);
                return Ok(Plan {
                    demand,
                    row: Some(index),
                    blocks,
                    bitrate_floor,
                    overloaded: saturated
                        || blocks > maximum
                        || demand.kibps > u64::from(self.0.kibps[0]),
                    vote: Vote {
                        mfc: row.mfc.max(bitrate_floor),
                        internal: row.internal,
                        memory: row.memory,
                        traffic: demand.traffic,
                        scenario: row.scenario,
                    },
                });
            }
        }
        Err(Invalid::Qos.into())
    }
}

pub(crate) fn adjust(
    weighted: u64,
    fps: u64,
    firmware_us: u32,
    maximum: u64,
) -> Result<(u64, bool)> {
    // Linux mfc_core_qos.h MFC_DRV_TIME is a load-model coefficient.
    // This is time spent per frame, never a polling or settling delay.
    let overhead = u128::from(fps) * (500 + u128::from(firmware_us));
    if overhead >= 1_000_000 {
        return Ok((maximum, true));
    }
    let blocks = u128::from(weighted) * 1_000_000 / (1_000_000 - overhead);
    Ok((u64::try_from(blocks).map_err(|_| Invalid::Overflow)?, false))
}
