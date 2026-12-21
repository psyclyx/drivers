//! MVM physical tables, shared windows and calibration registrations.
use super::{Target, opcode as op};
use crate::{
    Error, Result,
    memory::{PAGE, Region},
    wire::{Writer, get32, get64},
};
fn region(r: Region, w: &mut Writer<'_>) -> Result<()> {
    if r.bytes == 0 || r.address.checked_add(u64::from(r.bytes)).is_none() {
        return Err(Error::Address);
    }
    w.u64(r.address)?;
    w.u32(r.bytes)
}
/// CVD permissions on a mapped block, from the DSP's perspective.
/// The descriptor remains separately readable for the mapping command.
///
/// linux: q6voice.h vss_imemory_cmd_map_physical_t.access_mask.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Access {
    /// CVD may read the data.
    Read = 1,
    /// CVD may write the data.
    Write = 2,
    /// CVD may read and write the data, as in voice_map_memory_physical_cmd.
    ReadWrite = 3,
}
impl Access {
    /// Check the complete requested permission set.
    pub const fn permits(self, request: Self) -> bool {
        (self as u32) & (request as u32) == request as u32
    }
    /// Access needed for a host PCM tap.
    pub const fn pcm(direction: super::Transfer) -> Self {
        match direction {
            super::Transfer::Capture => Self::Write,
            super::Transfer::Playback => Self::Read,
            super::Transfer::Both => Self::ReadWrite,
        }
    }
}
/// One MVM physical table and its single contiguous block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Map {
    /// DMA address of the cache-line aligned descriptor.
    pub table: u64,
    /// Page-aligned memory range granted to MVM.
    pub block: Region,
}

impl Map {
    /// Bytes in a null next-table descriptor and one block.
    pub const SIZE: usize = 24;
    /// Reject invalid ranges including descriptor aliasing the block.
    pub fn check(self) -> Result<()> {
        self.block.check()?;
        if !self.table.is_multiple_of(128) {
            return Err(Error::Alignment);
        }
        let end = self
            .table
            .checked_add(Self::SIZE as u64)
            .ok_or(Error::Address)?;
        if end > self.block.address && self.table < self.block.address + u64::from(self.block.bytes)
        {
            return Err(Error::Address);
        }
        Ok(())
    }
    /// Write the descriptor into its separate DMA allocation.
    pub fn descriptor(self, dst: &mut [u8]) -> Result<()> {
        self.check()?;
        let mut w = Writer::new(dst);
        w.zero(12)?;
        region(self.block, &mut w)
    }
    /// Decode a single unchained table at its DMA address.
    pub fn parse(table: u64, bytes: &[u8]) -> Result<Self> {
        if get64(bytes, 0)? != 0 || get32(bytes, 8)? != 0 {
            return Err(Error::Field);
        }
        let block = Region {
            address: get64(bytes, 12)?,
            bytes: get32(bytes, 20)?,
        };
        let m = Self { table, block };
        m.check()?;
        Ok(m)
    }
    pub(super) fn write(self, w: &mut Writer<'_>, access: Access) -> Result<()> {
        self.check()?;
        w.u64(self.table)?;
        w.u32(Self::SIZE as u32)?;
        w.bytes(&[1])?;
        w.u16(128)?;
        w.u32(access as u32)?;
        w.u32(PAGE)?;
        w.bytes(&[8, 64])
    }
}
/// A CVD memory handle and one subrange.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Area {
    /// Handle returned by MVM.
    pub handle: u32,
    /// Active range, possibly smaller than a page.
    pub data: Region,
}

impl Area {
    pub(super) fn write(self, w: &mut Writer<'_>) -> Result<()> {
        if self.handle == 0 {
            return Err(Error::Handle);
        }
        w.u32(self.handle)?;
        region(self.data, w)
    }
}
/// Two whole-page vocoder buffers in one MVM mapping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Exchange {
    /// MVM mapping handle.
    pub handle: u32,
    /// DSP writes encoded packets here.
    pub encoder: u64,
    /// Host writes decoded-side packets here.
    pub decoder: u64,
}

impl Exchange {
    /// The Linux layout places the decoder before the encoder.
    pub fn new(handle: u32, buffer: Region) -> Result<Self> {
        buffer.check()?;
        if handle == 0 {
            return Err(Error::Handle);
        }
        if buffer.bytes < PAGE * 2 {
            return Err(Error::Length);
        }
        Ok(Self {
            handle,
            decoder: buffer.address,
            encoder: buffer.address + u64::from(PAGE),
        })
    }
    /// Descriptor for one side of the exchange.
    pub const fn page(self, encoder: bool) -> Region {
        Region {
            address: if encoder { self.encoder } else { self.decoder },
            bytes: PAGE,
        }
    }
    pub(super) fn write(self, w: &mut Writer<'_>) -> Result<()> {
        if self.handle == 0 {
            return Err(Error::Handle);
        }
        if self.encoder == self.decoder {
            return Err(Error::Address);
        }
        w.u32(self.handle)?;
        for r in [self.page(true), self.page(false)] {
            r.check()?;
            region(r, w)?;
        }
        Ok(())
    }
}
/// Calibration registration type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Calibration {
    /// Legacy CVS table.
    Stream,
    /// CVS static table.
    StreamStatic,
    /// CVP device configuration without column descriptors.
    Device,
    /// Legacy CVP graph table.
    Processor,
    /// Legacy CVP volume table.
    Volume,
    /// CVP static graph table.
    Static,
    /// CVP dynamic volume table.
    Dynamic,
}

impl Calibration {
    /// Service and corresponding registration or deregistration opcode.
    pub const fn route(self, add: bool) -> (Target, u32) {
        let (target, register, unregister) = match self {
            Self::Stream => (Target::Stream, op::STREAM_CAL, op::DROP_STREAM_CAL),
            Self::StreamStatic => (Target::Stream, op::STREAM_STATIC, op::DROP_STREAM_STATIC),
            Self::Device => (Target::Processor, op::DEVICE_CONFIG, op::DROP_DEVICE_CONFIG),
            Self::Processor => (Target::Processor, op::PROCESSOR_CAL, op::DROP_PROCESSOR_CAL),
            Self::Volume => (Target::Processor, op::VOLUME_CAL, op::DROP_VOLUME_CAL),
            Self::Static => (
                Target::Processor,
                op::PROCESSOR_STATIC,
                op::DROP_PROCESSOR_STATIC,
            ),
            Self::Dynamic => (
                Target::Processor,
                op::PROCESSOR_DYNAMIC,
                op::DROP_PROCESSOR_DYNAMIC,
            ),
        };
        (target, if add { register } else { unregister })
    }
}
/// Mapped firmware-specific calibration and its column metadata.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Registration<'a> {
    /// Registration type.
    pub kind: Calibration,
    /// Calibration window.
    pub area: Area,
    /// Packed column descriptors, empty for device configuration.
    pub columns: &'a [u8],
}

impl Registration<'_> {
    /// Fixed metadata field in the stream, graph and volume commands.
    pub const COLUMNS: usize = 324;
    pub(super) fn write(self, w: &mut Writer<'_>) -> Result<()> {
        self.area.write(w)?;
        if self.kind == Calibration::Device {
            if !self.columns.is_empty() {
                return Err(Error::Length);
            }
            return Ok(());
        }
        if self.columns.len() >= Self::COLUMNS {
            return Err(Error::Length);
        }
        w.bytes(self.columns)?;
        w.zero(Self::COLUMNS - self.columns.len())
    }
}
