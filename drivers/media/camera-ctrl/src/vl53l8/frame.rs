//! Borrowed public ULD results in SPI byte order. See ST
//! `vl53l8cx_api.h` block headers, `vl53l8cx_start_ranging` output
//! sizes, `vl53l8cx_get_ranging_data` and `VL53L8CX_SwapBuffer`.

use super::ready;
use crate::{Fault, Invalid, Result, Unsupported};

/// Sensor grid in native zone order. Rotation belongs to the caller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Grid {
    /// Sixteen zones.
    Four = 16,
    /// Sixty-four zones.
    Eight = 64,
}

hw::flags! {
    /// Optional blocks in the public ULD 2.0 output list. The bit
    /// positions match the first output enable word. The layout also
    /// requires metadata, common data, counts, distances and status.
    pub struct Fields(u16) {
        /// Ambient rate per SPAD, by zone.
        AMBIENT=3,"AMBIENT_RATE";
        /// Enabled detector count by zone.
        SPADS=4,"SPAD_COUNT";
        /// Signal rate per SPAD, by target.
        SIGNAL=6,"SIGNAL_RATE";
        /// Range uncertainty by target.
        SIGMA=7,"RANGE_SIGMA_MM";
        /// Estimated reflectance by target.
        REFLECTANCE=9,"REFLECTANCE";
        /// ULD motion indicator block, returned as raw wire bytes.
        MOTION=11,"MOTION_DETECT";
    }
}
impl Fields {
    /// Enable all six optional blocks.
    pub const FULL: Self = Self::AMBIENT
        .with(Self::SPADS)
        .with(Self::SIGNAL)
        .with(Self::SIGMA)
        .with(Self::REFLECTANCE)
        .with(Self::MOTION);
}

/// Exact public result layout. No table writes or format detection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    grid: Grid,
    targets: u8,
    fields: Fields,
}

#[derive(Clone, Copy)]
struct Block {
    index: u16,
    count: u16,
    width: u8,
}
impl Block {
    const fn new(index: u16, count: u16, width: u8) -> Self {
        Self {
            index,
            count,
            width,
        }
    }
    fn header(self) -> u32 {
        (u32::from(self.index) << 16) | (u32::from(self.count) << 4) | u32::from(self.width)
    }
    fn bytes(self) -> usize {
        usize::from(self.count) * usize::from(self.width.max(1))
    }
}

impl Layout {
    /// Choose one through four targets per zone and the exact optional
    /// blocks enabled by the external configuration.
    pub fn new(grid: Grid, targets: u8, fields: Fields) -> Result<Self> {
        if !(1..=4).contains(&targets) || !Fields::FULL.contains(fields) {
            return Err(Invalid::Mode.into());
        }
        Ok(Self {
            grid,
            targets,
            fields,
        })
    }
    /// Total number of zones.
    #[must_use]
    pub const fn zones(self) -> usize {
        self.grid as usize
    }
    /// Capacity per zone, including unused target slots.
    #[must_use]
    pub const fn targets(self) -> u8 {
        self.targets
    }
    /// Supplementary output blocks.
    #[must_use]
    pub const fn fields(self) -> Fields {
        self.fields
    }

    fn blocks(self) -> [Option<Block>; 11] {
        let zones = self.grid as u16;
        let slots = zones * u16::from(self.targets);
        let index = |single, multi| if self.targets == 1 { single } else { multi };
        let enabled = |field| self.fields.contains(field);
        [
            Some(Block::new(0x54b4, 12, 0)),
            Some(Block::new(0x54c0, 4, 0)),
            enabled(Fields::AMBIENT).then_some(Block::new(0x54d0, zones, 4)),
            enabled(Fields::SPADS).then_some(Block::new(0x55d0, zones, 4)),
            Some(Block::new(index(0xdb84, 0x57d0), zones, 1)),
            enabled(Fields::SIGNAL).then_some(Block::new(index(0xdbc4, 0x5890), slots, 4)),
            enabled(Fields::SIGMA).then_some(Block::new(index(0xdec4, 0x6490), slots, 2)),
            Some(Block::new(index(0xdf44, 0x6690), slots, 2)),
            enabled(Fields::REFLECTANCE).then_some(Block::new(index(0xe044, 0x6a90), slots, 1)),
            Some(Block::new(index(0xe084, 0x6b90), slots, 1)),
            enabled(Fields::MOTION).then_some(Block::new(index(0xd858, 0xcc50), 140, 0)),
        ]
    }

    /// Exact wire length, including the envelope, start block and footer.
    #[must_use]
    pub fn bytes(self) -> usize {
        24 + 4
            + self
                .blocks()
                .into_iter()
                .flatten()
                .map(|b| 4 + b.bytes())
                .sum::<usize>()
    }
}

/// Per-zone results. Rates retain eleven fractional bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Zone {
    /// Number of reported targets. Check each target's status before use.
    pub count: u8,
    /// Ambient rate per SPAD, kcps × 2048.
    pub ambient_q11: Option<u32>,
    /// Raw enabled SPAD count field.
    pub spads: Option<u32>,
}

/// One reported target. Signed distances and fractional bits are preserved.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hit {
    /// Firmware status, including rejected returns. See [TargetStatus::from_raw].
    pub status: u8,
    /// Range in quarter millimetres.
    pub distance_q2: i16,
    /// Standard deviation in 1/128 millimetre units.
    pub sigma_q7: Option<u16>,
    /// Signal rate per SPAD, kcps × 2048.
    pub signal_q11: Option<u32>,
    /// Estimated reflectance in half-percent units.
    pub reflectance_q1: Option<u8>,
}

/// Meanings specified in ST UM3109 table 4. Selection and confidence
/// thresholds belong to the consumer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum TargetStatus {
    /// No fresh measurement.
    Unchanged = 0,
    /// Array signal below threshold.
    WeakArray = 1,
    /// Target phase error.
    Phase = 2,
    /// Estimated uncertainty too large.
    Sigma = 3,
    /// Target consistency check failed.
    Inconsistent = 4,
    /// Valid range.
    Valid = 5,
    /// Wrap check unavailable, often at startup.
    WrapUnchecked = 6,
    /// Signal rate consistency check failed.
    Rate = 7,
    /// Insufficient signal from this target.
    WeakTarget = 8,
    /// Range with a wide return pulse, possibly merged.
    WidePulse = 9,
    /// Valid range after a missing return.
    NewlyDetected = 10,
    /// Measurement consistency check failed.
    Measurement = 11,
    /// Sharpening blurred a target.
    Blurred = 12,
    /// Detected target with inconsistent data.
    Uncertain = 13,
    /// No detection.
    Empty = 255,
}

impl TargetStatus {
    /// Interpret a firmware status. Unknown codes remain available
    /// through the raw [Hit::status] field.
    #[must_use]
    pub const fn from_raw(raw: u8) -> Option<Self> {
        Some(match raw {
            0 => Self::Unchanged,
            1 => Self::WeakArray,
            2 => Self::Phase,
            3 => Self::Sigma,
            4 => Self::Inconsistent,
            5 => Self::Valid,
            6 => Self::WrapUnchecked,
            7 => Self::Rate,
            8 => Self::WeakTarget,
            9 => Self::WidePulse,
            10 => Self::NewlyDetected,
            11 => Self::Measurement,
            12 => Self::Blurred,
            13 => Self::Uncertain,
            255 => Self::Empty,
            _ => return None,
        })
    }
}

/// Optional motion indicator data from `VL53L8CX_ResultsData`.
/// The caller supplies the mapping from aggregates to zones.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Motion<'a>(pub(super) &'a [u8; 140]);

impl<'a> Motion<'a> {
    /// Original SPI payload.
    #[must_use]
    pub const fn wire(&self) -> &'a [u8; 140] {
        self.0
    }

    /// Two global indicator words, without scaling.
    #[must_use]
    pub fn global(&self) -> [u32; 2] {
        [word(self.0, 0), word(self.0, 1)]
    }
    /// Motion algorithm status code.
    #[must_use]
    pub fn status(&self) -> u8 {
        byte(self.0, 8)
    }
    /// Number of aggregates reporting motion.
    #[must_use]
    pub fn detected(&self) -> u8 {
        byte(self.0, 9)
    }
    /// Reported aggregate count.
    #[must_use]
    pub fn aggregates(&self) -> u8 {
        byte(self.0, 10)
    }
    /// One of the 32 raw array entries. Divide by 65535 for the
    /// ULD's integer scale. Only interpret active aggregates.
    #[must_use]
    pub fn level(&self, i: usize) -> Option<u32> {
        (i < 32).then(|| word(self.0, 3 + i))
    }
}

/// Complete result referencing the caller's original wire bytes.
#[derive(Debug)]
pub struct Frame<'a> {
    layout: Layout,
    count: u8,
    id: u16,
    temperature: i8,
    ambient: &'a [u8],
    spads: &'a [u8],
    counts: &'a [u8],
    signal: &'a [u8],
    sigma: &'a [u8],
    distances: &'a [u8],
    reflectance: &'a [u8],
    statuses: &'a [u8],
    motion: &'a [u8],
}

// Each group of four bytes is a BE word containing a little-endian
// packed array. Select the byte or halfword in reverse lane order.
// All blocks have whole words. Indices come from validated geometry.
fn byte(data: &[u8], i: usize) -> u8 {
    data[i ^ 3]
}
fn half(data: &[u8], i: usize) -> [u8; 2] {
    let at = (i * 2) ^ 2;
    [data[at], data[at + 1]]
}
fn word(data: &[u8], i: usize) -> u32 {
    let at = i * 4;
    u32::from_be_bytes([data[at], data[at + 1], data[at + 2], data[at + 3]])
}
fn optional_word(data: &[u8], i: usize) -> Option<u32> {
    (!data.is_empty()).then(|| word(data, i))
}

impl<'a> Frame<'a> {
    /// Parse exactly one ULD frame from a SPI read of result offset zero.
    /// The frame must be ready, have matching IDs and contain every
    /// requested block in order, with the exact element type and length.
    /// For independent captures, compare [Self::stream_count] with the
    /// preceding sample to suppress duplicates.
    pub fn parse(layout: Layout, raw: &'a [u8]) -> Result<Self> {
        let n = raw.len();
        if n != layout.bytes() {
            return Err(Invalid::Length(n).into());
        }
        let count = ready(word(raw, 0), None)?.ok_or(Fault::RangeFrame)?;
        let id = u16::from_be_bytes([raw[11], raw[10]]);
        if id != u16::from_be_bytes([raw[n - 1], raw[n - 2]]) {
            return Err(Fault::RangeFrame.into());
        }

        // The ULD starts walking at byte 16 and counts 40 bytes up to
        // and including the metadata and common blocks. Derive lengths
        // only from the selected layout, never from unchecked wire data.
        let mut offset = 16;
        let mut data = [&raw[0..0]; 11];
        for (slot, expected) in data.iter_mut().zip(layout.blocks()) {
            let Some(block) = expected else { continue };
            let header = word(raw, offset / 4);
            if header != block.header() {
                return Err(Unsupported::RangeBlock { offset, header }.into());
            }
            offset += 4;
            *slot = &raw[offset..offset + block.bytes()];
            offset += block.bytes();
        }
        let [
            meta,
            _,
            ambient,
            spads,
            counts,
            signal,
            sigma,
            distances,
            reflectance,
            statuses,
            motion,
        ] = data;
        for zone in 0..layout.zones() {
            let count = byte(counts, zone);
            if count > layout.targets {
                return Err(Fault::RangeCount { zone, count }.into());
            }
        }
        Ok(Self {
            layout,
            count,
            id,
            temperature: i8::from_ne_bytes([byte(meta, 8)]),
            ambient,
            spads,
            counts,
            signal,
            sigma,
            distances,
            reflectance,
            statuses,
            motion,
        })
    }

    /// Verified output layout.
    #[must_use]
    pub const fn layout(&self) -> Layout {
        self.layout
    }
    /// Firmware stream count in the range 0 to 254.
    #[must_use]
    pub const fn stream_count(&self) -> u8 {
        self.count
    }
    /// Matching header and footer ID.
    #[must_use]
    pub const fn id(&self) -> u16 {
        self.id
    }
    /// Signed silicon temperature in degrees Celsius.
    #[must_use]
    pub const fn temperature(&self) -> i8 {
        self.temperature
    }
    /// Optional motion indicator block.
    #[must_use]
    pub fn motion(&self) -> Option<Motion<'a>> {
        self.motion.try_into().ok().map(Motion)
    }
    /// Results for a zero-based zone in device order.
    #[must_use]
    pub fn zone(&self, i: usize) -> Option<Zone> {
        (i < self.layout.zones()).then(|| Zone {
            count: byte(self.counts, i),
            ambient_q11: optional_word(self.ambient, i),
            spads: optional_word(self.spads, i),
        })
    }
    /// Reported target at a zero-based position in one zone. Unused
    /// slots never produce a hit, regardless of residual data.
    #[must_use]
    pub fn hit(&self, zone: usize, slot: usize) -> Option<Hit> {
        if slot >= usize::from(self.zone(zone)?.count) {
            return None;
        }
        let i = zone * usize::from(self.layout.targets) + slot;
        Some(Hit {
            status: byte(self.statuses, i),
            distance_q2: i16::from_be_bytes(half(self.distances, i)),
            sigma_q7: (!self.sigma.is_empty()).then(|| u16::from_be_bytes(half(self.sigma, i))),
            signal_q11: optional_word(self.signal, i),
            reflectance_q1: (!self.reflectance.is_empty()).then(|| byte(self.reflectance, i)),
        })
    }
}
