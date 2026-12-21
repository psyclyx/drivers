//! DSP system monitor power residency in a shared SMEM item.
//!
//! linux: drivers/soc/qcom/sysmon_subsystem_stats.c
//! sysmon_stats_query_power_residency and
//! include/linux/soc/qcom/sysmon_subsystem_stats.h.
use crate::{Error, Invalid, Result, Unsupported, Wait, error::STATS};
use hw::{Bound, ByteSource, DmaBuffer, DmaBytes, Fence, Hal, wait::Paced};
/// System monitor SMEM item in the selected remote partition.
pub const ITEM: u16 = 634;
/// Number of clock residency entries.
pub const CLOCKS: usize = 8;
/// Power block size including the feature header.
pub const BYTES: usize = 4 + 8 * CLOCKS + 8;
/// Power statistics feature.
pub const FEATURE: u8 = 3;
/// Packed feature header. The length includes the header itself.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// High four bits.
    pub feature: u8,
    /// Size in bytes.
    pub size: u16,
    /// Low 16 bits, including the feature revision.
    pub version: u16,
}
impl Header {
    /// Decode the feature, byte count and revision.
    pub const fn parse(word: u32) -> Self {
        Self {
            feature: (word >> 28) as u8,
            size: ((word >> 16) & 0xfff) as u16,
            version: word as u16,
        }
    }
    pub(crate) fn end(self, start: usize, len: usize) -> Result<usize> {
        if self.size < 4 {
            return Err(STATS);
        }
        start
            .checked_add(usize::from(self.size))
            .filter(|&end| end <= len)
            .ok_or(STATS)
    }
}
/// One complete system monitor power snapshot in firmware units.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Power {
    /// Advertised power feature revision.
    pub version: u16,
    /// Clock values by slot.
    pub clocks: [u32; CLOCKS],
    /// Active residency by clock slot.
    pub active: [u32; CLOCKS],
    /// Power collapse residency.
    pub collapse: u32,
    /// Low-power island residency.
    pub island: u32,
}
impl Power {
    /// Find the power block, skipping complete unrelated feature records.
    /// Newer revisions may append data after the fixed prefix.
    pub fn find(bytes: &(impl ByteSource + ?Sized)) -> Result<Self> {
        let mut at = 0;
        while bytes.len().saturating_sub(at) >= 4 {
            let word = bytes.u32_at(at);
            if word == 0 {
                break;
            }
            let header = Header::parse(word);
            let end = header.end(at, bytes.len())?;
            if header.feature == FEATURE {
                if usize::from(header.size) < BYTES {
                    return Err(STATS);
                }
                return Ok(Self {
                    version: header.version,
                    clocks: core::array::from_fn(|i| bytes.u32_at(at + 4 + i * 4)),
                    active: core::array::from_fn(|i| bytes.u32_at(at + 36 + i * 4)),
                    collapse: bytes.u32_at(at + 68),
                    island: bytes.u32_at(at + 72),
                });
            }
            at = end;
        }
        Err(Error::Unsupported(Unsupported::Stats))
    }
}
/// Acquire the SMEM item twice until the complete power feature agrees.
pub async fn read(
    h: &(impl Hal + ?Sized),
    item: &(impl DmaBuffer + ?Sized),
    bound: Bound,
) -> Result<Power> {
    if item.len() < 4 {
        return Err(Error::Invalid(Invalid::Space));
    }
    let sample = || {
        item.sync_for_cpu(0, item.len());
        h.fence(Fence::DmaRead);
        Power::find(&DmaBytes(item))
    };
    let mut wait = Paced::start(h, Wait::Stats, bound);
    let mut previous = sample()?;
    loop {
        let current = sample()?;
        if current == previous {
            return wait.ready(Ok(current));
        }
        previous = current;
        wait.not_yet_unread().await?;
    }
}
