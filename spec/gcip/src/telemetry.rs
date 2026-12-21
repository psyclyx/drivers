//! Firmware log and trace rings.
//!
//! linux: gcip-telemetry.h, gcip_telemetry_fw_log and copy_with_wrap.
//! The header occupies two cache lines. Firmware owns the producer
//! cursor, drop counter and payload. Only the host advances the consumer.
//! Take a snapshot after synchronizing for the CPU, then publish its
//! updated head after copying all consumed data.
use crate::{Error, Result, ring::Ring};
use hw::ByteSource;

/// Bytes preceding queue data.
pub const HEADER: usize = 128;
/// Packed entry prefix including timestamp and CRC.
pub const ENTRY: usize = 14;
/// Offset of the firmware producer pointer.
pub const TAIL: usize = 64;

/// Firmware log level.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i16)]
pub enum Level {
    /// Fatal error.
    Fatal = -3,
    /// Error.
    Error = -2,
    /// Warning.
    Warn = -1,
    /// Informational.
    Info = 0,
    /// Debug output.
    Debug = 1,
    /// Verbose trace.
    Verbose = 2,
}
impl Level {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: i16) -> Option<Self> {
        Some(match value {
            -3 => Self::Fatal,
            -2 => Self::Error,
            -1 => Self::Warn,
            0 => Self::Info,
            1 => Self::Debug,
            2 => Self::Verbose,
            _ => return None,
        })
    }
}

/// Metadata preceding the copied log bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Record {
    /// Raw severity, including extension values.
    pub code: i16,
    /// Copied payload bytes.
    pub length: u16,
    /// Firmware timestamp.
    pub timestamp: u64,
    /// Reported CRC word, passed through without validation.
    pub crc: u16,
}

/// Validated snapshot with a local consumer cursor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Snapshot {
    ring: Ring,
    head: u32,
    tail: u32,
    dropped: u32,
    available: u32,
}

fn geometry(size: u32) -> Result<Ring> {
    let bytes = size.checked_sub(HEADER as u32).ok_or(Error::Size)?;
    Ring::new(bytes, size)
}
/// Initial descriptor for a power-of-two region including the header.
#[inline]
pub fn header(size: u32) -> Result<[u8; HEADER]> {
    geometry(size)?;
    let mut b = [0; HEADER];
    b[4..8].copy_from_slice(&size.to_le_bytes());
    Ok(b)
}

impl Snapshot {
    /// Read each header word once and validate both cursors against
    /// the exact extent supplied by the host.
    #[inline]
    pub fn parse(data: &(impl ByteSource + ?Sized)) -> Result<Self> {
        if data.len() < HEADER {
            return Err(Error::Length);
        }
        let size = data.u32_at(4);
        if size as usize != data.len() {
            return Err(Error::Size);
        }
        let ring = geometry(size)?;
        let head = data.u32_at(0);
        let tail = data.u32_at(TAIL);
        let dropped = data.u32_at(TAIL + 4);
        let available = ring.count(head, tail)?;
        Ok(Self {
            ring,
            head,
            tail,
            dropped,
            available,
        })
    }
    /// Bytes available as of the captured producer cursor.
    #[inline]
    pub const fn available(self) -> u32 {
        self.available
    }
    /// Current consumer cursor to publish.
    #[inline]
    pub const fn head(self) -> u32 {
        self.head
    }
    /// Captured producer cursor.
    #[inline]
    pub const fn tail(self) -> u32 {
        self.tail
    }
    /// Number of firmware entries lost to a full queue.
    #[inline]
    pub const fn dropped(self) -> u32 {
        self.dropped
    }
    /// Discard all remaining bytes in this snapshot. This can recover
    /// from a malformed entry once the host has reported the error.
    #[inline]
    pub fn discard(&mut self) {
        self.head = self.tail;
        self.available = 0;
    }
    /// Copy exactly the requested raw trace bytes, including a wrap.
    /// Errors leave the cursor and output unchanged.
    #[inline]
    pub fn read(&mut self, data: &(impl ByteSource + ?Sized), dst: &mut [u8]) -> Result<()> {
        if data.len() != self.ring.wrap() as usize || dst.len() > self.available as usize {
            return Err(Error::Length);
        }
        let offset = HEADER + self.ring.index(self.head)? as usize;
        let next = self.ring.advance(self.head, dst.len() as u32)?;
        let first = dst.len().min(data.len() - offset);
        data.read_into(offset, &mut dst[..first]);
        if first < dst.len() {
            data.read_into(HEADER, &mut dst[first..]);
        }
        self.head = next;
        self.available -= dst.len() as u32;
        Ok(())
    }
    /// Copy one complete log entry and return its metadata.
    /// On insufficient space the entry remains available for retry.
    pub fn log(
        &mut self,
        data: &(impl ByteSource + ?Sized),
        dst: &mut [u8],
    ) -> Result<Option<Record>> {
        if self.available == 0 {
            return Ok(None);
        }
        let mut next = *self;
        let mut entry = [0; ENTRY];
        next.read(data, &mut entry)?;
        let length = entry.u16_at(2);
        if length == 0 || u32::from(length) > next.available {
            return Err(Error::Length);
        }
        let out = dst.get_mut(..usize::from(length)).ok_or(Error::Space)?;
        next.read(data, out)?;
        *self = next;
        Ok(Some(Record {
            code: i16::from_le_bytes(entry.array_at(0)),
            length,
            timestamp: entry.u64_at(4),
            crc: entry.u16_at(12),
        }))
    }
}
