//! Tail reservations in AoC DRAM. Linux aoc.c, aoc_create_dma_buf_heaps,
//! aoc_dram_translate_to_aoc and aoc_pass_fw_information.
//!
//! Reserve one layout on the controller before staging or adopting an
//! image. Its prefix alone can contain firmware, boot parameters, the
//! service directory and ordinary service payloads. A heap describes
//! address translation and bounds. Use [crate::control::Client] to manage
//! dynamic grants or supply an external allocator for the whole reservation.
use crate::{Error, Invalid, Parameter, Result, directory};
use hw::{BusAddr, Segment};

const BAD: Error = Error::Invalid(Invalid::Memory);
/// Minimum granule for mapping a heap independently.
pub const PAGE: u32 = 4096;

/// Contiguous heap lengths in bytes.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Sizes {
    /// Sensor direct-report memory.
    pub sensor: u32,
    /// AAudio playback.
    pub playback: u32,
    /// AAudio capture.
    pub capture: u32,
}
impl Sizes {
    /// Standard sizes from aoc.h.
    pub const LINUX: Self = Self {
        sensor: 4 << 20,
        playback: 16 << 10,
        capture: 64 << 10,
    };
}

/// Selection of a dedicated heap.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Area {
    /// Sensor direct-report memory.
    Sensor,
    /// AAudio playback.
    Playback,
    /// AAudio capture.
    Capture,
}

/// Geometry only. Never use a DMA address as a physical address without
/// an independent mapping guarantee.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Window {
    /// Offset in the original DRAM carveout.
    pub offset: usize,
    /// Segment in the host buffer's DMA address space.
    pub buffer: Segment,
    /// Base as seen by AoC.
    pub address: u32,
}

/// Checked, disjoint tail reservations.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Layout {
    base: BusAddr,
    remote: u32,
    prefix: usize,
    sizes: Sizes,
}
impl Layout {
    /// Plan the layout without changing memory or issuing a command.
    /// `remote` is AoC's address for the first byte of the carveout.
    pub fn new(base: BusAddr, len: usize, remote: u32, sizes: Sizes) -> Result<Self> {
        if !base.is_aligned(u64::from(PAGE))
            || !remote.is_multiple_of(PAGE)
            || !len.is_multiple_of(PAGE as usize)
            || base.0.checked_add(len as u64).is_none()
            || len as u64 > (1u64 << 32) - u64::from(remote)
        {
            return Err(BAD);
        }
        let mut prefix = len;
        for bytes in [sizes.sensor, sizes.playback, sizes.capture] {
            if bytes == 0 || !bytes.is_multiple_of(PAGE) {
                return Err(BAD);
            }
            prefix = prefix.checked_sub(bytes as usize).ok_or(BAD)?;
        }
        if prefix < directory::CONTROL {
            return Err(BAD);
        }
        Ok(Self {
            base,
            remote,
            prefix,
            sizes,
        })
    }
    /// Bytes available to the image and service area.
    pub const fn prefix(self) -> usize {
        self.prefix
    }
    /// Obtain one of the disjoint windows. The constructor has checked
    /// both address spaces through the final byte.
    pub const fn window(self, area: Area) -> Window {
        let sizes = self.sizes;
        let playback = self.prefix + sizes.capture as usize;
        let (offset, len) = match area {
            Area::Capture => (self.prefix, sizes.capture),
            Area::Playback => (playback, sizes.playback),
            Area::Sensor => (playback + sizes.playback as usize, sizes.sensor),
        };
        Window {
            offset,
            buffer: Segment::new(BusAddr(self.base.0 + offset as u64), len),
            address: self.remote + offset as u32,
        }
    }
    /// Translate a checked offset relative to the beginning of DRAM.
    pub(crate) fn address(self, offset: usize) -> Result<u32> {
        let end = self.window(Area::Sensor).buffer.end() - self.base.0;
        if offset as u64 >= end {
            return Err(BAD);
        }
        self.remote
            .checked_add(u32::try_from(offset).map_err(|_| BAD)?)
            .ok_or(BAD)
    }
    /// Include these six parameters exactly once in the boot request.
    /// No board-specific parameters are added.
    pub const fn parameters(self) -> [Parameter; 6] {
        let sensor = self.window(Area::Sensor);
        let out = self.window(Area::Playback);
        let input = self.window(Area::Capture);
        [
            Parameter {
                key: 0x1007,
                value: sensor.address,
            },
            Parameter {
                key: 0x1008,
                value: sensor.buffer.len,
            },
            Parameter {
                key: 0x100c,
                value: out.address,
            },
            Parameter {
                key: 0x100d,
                value: out.buffer.len,
            },
            Parameter {
                key: 0x100e,
                value: input.address,
            },
            Parameter {
                key: 0x100f,
                value: input.buffer.len,
            },
        ]
    }
    pub(crate) fn check(self, params: &[Parameter]) -> Result<()> {
        for required in self.parameters() {
            let mut matches = params.iter().filter(|p| p.key == required.key);
            if matches.next() != Some(&required) || matches.next().is_some() {
                return Err(Error::Invalid(Invalid::Parameters));
            }
        }
        Ok(())
    }
}
