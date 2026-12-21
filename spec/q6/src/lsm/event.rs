//! Listen detection and look-ahead completion payloads.
use super::opcode as op;
use crate::{
    Error, Result, Service,
    memory::External,
    wire::{get16, get32, get64},
};

/// Firmware detection result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// Detection engine is running.
    Running,
    /// Keyword or activity detected.
    Detected,
    /// End of speech.
    EndSpeech,
    /// Detection rejected.
    Rejected,
    /// Module-defined state.
    Other(u16),
}
impl From<u16> for Status {
    fn from(value: u16) -> Self {
        match value {
            1 => Self::Running,
            2 => Self::Detected,
            3 => Self::EndSpeech,
            4 => Self::Rejected,
            v => Self::Other(v),
        }
    }
}
/// Detection event with the exact module payload, excluding padding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detection<'a> {
    /// Detection state.
    pub status: Status,
    /// DSP timestamp from a V3 event.
    pub timestamp: Option<u64>,
    /// True for the generic detection-engine format.
    pub generic: bool,
    /// Opaque keyword, score or module metadata.
    pub data: &'a [u8],
}
impl<'a> Detection<'a> {
    /// Read one of the four event formats.
    pub fn parse(opcode: u32, b: &'a [u8]) -> Result<Self> {
        let (offset, status, size, timestamp) = match opcode {
            op::DETECTION if b.len() >= 4 => (4, u16::from(b[0]), u16::from(b[2]), None),
            op::DETECTION_V2 if b.len() >= 2 => (2, u16::from(b[0]), u16::from(b[1]), None),
            op::DETECTION_V3 if b.len() >= 10 => {
                (10, u16::from(b[8]), u16::from(b[9]), Some(get64(b, 0)?))
            }
            op::GENERIC => (4, get16(b, 0)?, get16(b, 2)?, None),
            op::DETECTION | op::DETECTION_V2 | op::DETECTION_V3 => return Err(Error::Length),
            _ => return Err(Error::Opcode),
        };
        let data = b[offset..].get(..usize::from(size)).ok_or(Error::Length)?;
        Ok(Self {
            status: status.into(),
            timestamp,
            generic: opcode == op::GENERIC,
            data,
        })
    }
}
/// A completed look-ahead buffer transfer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ReadDone {
    /// DSP status.
    pub status: u32,
    /// Base address from READ.
    pub address: u64,
    /// Mapping identifier from READ.
    pub handle: u32,
    /// Bytes of audio returned.
    pub bytes: u32,
    /// Start of audio relative to the base address.
    pub offset: u32,
    /// Raw timestamp word when the optional extension is present.
    pub timestamp: Option<u64>,
    /// Extension flags including firmware-specific timestamp validity.
    pub flags: u32,
}
impl ReadDone {
    /// Decode a short or timestamped completion.
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        let (timestamp, flags) = match bytes.len() {
            24 => (None, 0),
            36 => (Some(get64(bytes, 24)?), get32(bytes, 32)?),
            _ => return Err(Error::Length),
        };
        Ok(Self {
            status: get32(bytes, 0)?,
            address: get64(bytes, 4)?,
            handle: get32(bytes, 12)?,
            bytes: get32(bytes, 16)?,
            offset: get32(bytes, 20)?,
            timestamp,
            flags,
        })
    }
    /// Check identity and returned range before CPU access.
    pub const fn check(self, requested: External) -> Result<()> {
        if !matches!(requested.handle.service(), Service::Lsm)
            || self.handle != requested.handle.get()
        {
            return Err(Error::Handle);
        }
        if self.address != requested.data.address
            || self
                .address
                .checked_add(requested.data.bytes as u64)
                .is_none()
        {
            return Err(Error::Address);
        }
        if self.offset > requested.data.bytes || self.bytes > requested.data.bytes - self.offset {
            return Err(Error::Length);
        }
        Ok(())
    }
}
/// Asynchronous LSM notification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event<'a> {
    /// A detection, rejection or engine state.
    Detection(Detection<'a>),
    /// A look-ahead read completed.
    Read(ReadDone),
    /// Stream status notification.
    Status(&'a [u8]),
}
impl<'a> Event<'a> {
    /// Decode a known event and leave unknown opcodes for the caller.
    pub fn parse(opcode: u32, bytes: &'a [u8]) -> Result<Option<Self>> {
        Ok(Some(match opcode {
            op::READ_DONE => Self::Read(ReadDone::parse(bytes)?),
            op::STATUS => Self::Status(bytes),
            op::GENERIC | op::DETECTION | op::DETECTION_V2 | op::DETECTION_V3 => {
                Self::Detection(Detection::parse(opcode, bytes)?)
            }
            _ => return Ok(None),
        }))
    }
}
