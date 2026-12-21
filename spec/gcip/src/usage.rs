//! Checked KCI usage-statistics reports.
//!
//! linux: gcip-usage-stats.h, gcip_usage_stats_process_buffer.
//! Firmware may return fewer records than fit the DMA buffer. Newer
//! strides and unknown metric types remain readable by older hosts.
use crate::{Error, Result};
use hw::ByteSource;

/// Bytes in the version-two header.
pub const HEADER: usize = 12;
/// Smallest supported record.
pub const RECORD: usize = 24;

/// Per-application time spent at one operating point.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Core {
    /// Application UID.
    pub uid: i32,
    /// Frequency in kHz.
    pub frequency: u32,
    /// Microseconds of utilization.
    pub duration: u32,
    /// Core or cluster index according to the firmware version.
    pub component: u8,
}

/// A utilization sample.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Utilization {
    /// Component type.
    pub kind: u32,
    /// Reported utilization.
    pub value: i32,
    /// Reporting subcomponent in v3 and later.
    pub component: u8,
}

/// A counter increment or watermark.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Sample {
    /// Metric identifier.
    pub kind: u32,
    /// Reported value.
    pub value: u64,
    /// Reporting component.
    pub component: u8,
}

/// One metric. The caller checks component and counter indices
/// against hardware capabilities before accumulating samples.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Metric<'a> {
    /// Time spent computing.
    Core(Core),
    /// Component or subcomponent utilization.
    Utilization(Utilization),
    /// Accumulate successive deltas.
    Counter(Sample),
    /// Thread identifier and maximum stack use in bytes.
    Stack(u32, u32),
    /// Maximum observed value.
    Watermark(Sample),
    /// Available frequency.
    Frequency(u32),
    /// Unrecognized type and payload including extensions.
    Other(u32, &'a [u8]),
}
impl<'a> Metric<'a> {
    fn decode(raw: &'a [u8], version: u16) -> Self {
        let bytes = &raw[8..];
        let kind = bytes.u32_at(0);
        let sample = || Sample {
            kind,
            value: bytes.u64_at(4),
            component: bytes[12],
        };
        match raw.u32_at(0) {
            1 => Self::Core(Core {
                uid: i32::from_le_bytes(bytes.array_at(0)),
                frequency: bytes.u32_at(4),
                duration: bytes.u32_at(8),
                component: if version >= 3 && bytes[13] != 0 {
                    bytes[13]
                } else {
                    bytes[12]
                },
            }),
            2 => Self::Utilization(Utilization {
                kind,
                value: i32::from_le_bytes(bytes.array_at(4)),
                component: if version >= 3 { bytes[8] } else { 0 },
            }),
            3 => Self::Counter(sample()),
            4 => Self::Stack(kind, bytes.u32_at(4)),
            5 => Self::Watermark(sample()),
            6 => Self::Frequency(kind),
            n => Self::Other(n, bytes),
        }
    }
}
/// Validated report with a bounded stride and record count.
#[derive(Clone, Copy, Debug)]
pub struct Report<'a> {
    data: &'a [u8],
    version: u16,
    stride: usize,
}
impl<'a> Report<'a> {
    /// Parse a usage DMA buffer. Version 1 lacks the required fields.
    pub fn parse(data: &'a [u8]) -> Result<Self> {
        let h = data.first_chunk::<HEADER>().ok_or(Error::Length)?;
        let header = usize::from(h.u16_at(0));
        let version = h.u16_at(2);
        let count = h.u32_at(4) as usize;
        let stride = h.u32_at(8) as usize;
        if version < 2 || header < HEADER || stride < RECORD {
            return Err(Error::Header);
        }
        let end = count
            .checked_mul(stride)
            .and_then(|v| v.checked_add(header))
            .ok_or(Error::Length)?;
        let data = data.get(header..end).ok_or(Error::Length)?;
        Ok(Self {
            data,
            version,
            stride,
        })
    }
    /// Version reported by firmware.
    #[inline]
    pub const fn version(self) -> u16 {
        self.version
    }
    /// Iterate over exactly the received records in order.
    #[inline]
    pub fn metrics(self) -> impl ExactSizeIterator<Item = Metric<'a>> + 'a {
        self.data
            .chunks_exact(self.stride)
            .map(move |b| Metric::decode(b, self.version))
    }
}
