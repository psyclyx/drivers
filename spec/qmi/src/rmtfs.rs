//! Qualcomm Remote Filesystem Service v01.
//! Reference: linux-msm/rmtfs qmi_rmtfs.qmi and qmi_rmtfs.c.
//! Names are opaque byte strings. An I/O vector carries a physical
//! byte address in the 32-bit field called phys_offset. The current
//! allocation and backing sector bounds are the server's responsibility.

use crate::{
    Builder, Header, Kind, Message, RESPONSE, ServiceError, ServiceResult, Status,
    packed::{Array, Reader, Record, Words},
    service::{boolean, expect, response},
};

/// QRTR service number.
pub const SERVICE: u32 = 14;
/// Protocol version.
pub const VERSION: u8 = 1;
/// Default service instance.
pub const INSTANCE: u32 = 0;
/// Acquire a caller ID.
pub const OPEN: u16 = 1;
/// Release a caller ID.
pub const CLOSE: u16 = 2;
/// Transfer a vector of sectors.
pub const IO: u16 = 3;
/// Query the address of a shared buffer.
pub const ALLOCATE: u16 = 4;
/// Query device status.
pub const DEVICE_ERROR: u16 = 5;
/// Ask callers to synchronize.
pub const FORCE_SYNC: u16 = 6;
/// Internal failure in this service's result namespace.
pub const INTERNAL: Status = Status::failure(1);
/// Malformed request in this service's result namespace.
pub const MALFORMED: Status = Status::failure(2);
/// Storage sector size in bytes.
pub const SECTOR: usize = 512;
/// Maximum name bytes before the local C terminator.
pub const MAX_NAME: usize = 255;
/// Maximum wire count of 12-byte vector entries.
pub const MAX_ENTRIES: u16 = 255;
/// Maximum caller count in a force-sync indication.
pub const MAX_SYNC: u16 = 10;
/// Largest defined request, including the QMI header.
pub const MAX_REQUEST: usize = crate::HEADER + 7 + 4 + 4 + MAX_ENTRIES as usize * 12 + 4;
/// Largest defined reply.
pub const MAX_RESPONSE: usize = crate::HEADER + 7 + 11;
/// Largest force-sync indication.
pub const MAX_INDICATION: usize = crate::HEADER + 4 + MAX_SYNC as usize * 4;

/// Validate an exact-match identifier. No embedded terminators.
pub fn valid_name(name: &[u8]) -> bool {
    !name.is_empty() && name.len() <= MAX_NAME && !name.contains(&0)
}

/// Direction relative to the backing device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Direction {
    /// Read sectors into shared memory.
    Read = 0,
    /// Write sectors from shared memory.
    Write = 1,
}
impl Direction {
    fn parse(v: u8) -> ServiceResult<Self> {
        match v {
            0 => Ok(Self::Read),
            1 => Ok(Self::Write),
            _ => Err(ServiceError::Value(2)),
        }
    }
}

/// One contiguous extent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Entry {
    /// First sector, relative to the selected storage object.
    pub sector: u32,
    /// Physical byte address in the advertised buffer.
    pub address: u32,
    /// Number of sectors.
    pub count: u32,
}
impl Record<12> for Entry {
    fn read(b: &[u8; 12], tag: u8) -> ServiceResult<Self> {
        let mut r = Reader::new(b, tag);
        Ok(Self {
            sector: r.u32()?,
            address: r.u32()?,
            count: r.u32()?,
        })
    }
    fn write(&self, b: &mut [u8; 12], _: u8) -> ServiceResult<()> {
        b[..4].copy_from_slice(&self.sector.to_le_bytes());
        b[4..8].copy_from_slice(&self.address.to_le_bytes());
        b[8..].copy_from_slice(&self.count.to_le_bytes());
        Ok(())
    }
}
/// Counted request vector, in transfer order.
pub type Vector<'a> = Array<'a, Entry, 12>;

/// One v01 request.
#[derive(Debug, Clone, Copy)]
pub enum Request<'a> {
    /// Bind an exact storage identifier.
    Open(&'a [u8]),
    /// Release a caller ID.
    Close(u32),
    /// Read or write the given extents.
    Transfer {
        /// Caller ID returned by OPEN.
        caller: u32,
        /// Storage operation.
        direction: Direction,
        /// Extents in order. Zero extents permit a synchronization request.
        entries: Vector<'a>,
        /// Request synchronous completion.
        force: bool,
    },
    /// Obtain the physical buffer address.
    Allocate {
        /// Caller ID.
        caller: u32,
        /// Requested capacity in bytes.
        bytes: u32,
    },
    /// Read the backing device error code.
    DeviceError(u32),
}
impl<'a> Request<'a> {
    /// Message number.
    pub const fn id(self) -> u16 {
        match self {
            Self::Open(_) => OPEN,
            Self::Close(_) => CLOSE,
            Self::Transfer { .. } => IO,
            Self::Allocate { .. } => ALLOCATE,
            Self::DeviceError(_) => DEVICE_ERROR,
        }
    }
    /// Decode the complete singleton schema.
    pub fn parse(m: Message<'a>) -> ServiceResult<Self> {
        if m.header.kind != Kind::Request {
            return Err(ServiceError::Unexpected(m.header));
        }
        match m.header.id {
            OPEN => {
                m.validate(&[1], &[])?;
                let name = m.bytes(1)?;
                if !valid_name(name) {
                    return Err(ServiceError::Value(1));
                }
                Ok(Self::Open(name))
            }
            CLOSE | DEVICE_ERROR => {
                m.validate(&[1], &[])?;
                let id = m.u32(1)?;
                Ok(if m.header.id == CLOSE {
                    Self::Close(id)
                } else {
                    Self::DeviceError(id)
                })
            }
            ALLOCATE => {
                m.validate(&[1, 2], &[])?;
                Ok(Self::Allocate {
                    caller: m.u32(1)?,
                    bytes: m.u32(2)?,
                })
            }
            IO => {
                m.validate(&[1, 2, 3, 4], &[])?;
                Ok(Self::Transfer {
                    caller: m.u32(1)?,
                    direction: Direction::parse(m.u8(2)?)?,
                    entries: Vector::parse(m.bytes(3)?, 3, MAX_ENTRIES)?,
                    force: boolean(m.u8(4)?, 4)?,
                })
            }
            _ => Err(ServiceError::Unexpected(m.header)),
        }
    }
    /// Encode in a caller-provided datagram.
    pub fn encode(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, self.id()))?;
        match self {
            Self::Open(name) => {
                if !valid_name(name) {
                    return Err(ServiceError::Value(1));
                }
                w.bytes(1, name)?;
            }
            Self::Close(id) | Self::DeviceError(id) => w.u32(1, id)?,
            Self::Transfer {
                caller,
                direction,
                entries,
                force,
            } => {
                w.u32(1, caller)?;
                w.u8(2, direction as u8)?;
                entries.write(&mut w, 3, MAX_ENTRIES)?;
                w.u8(4, u8::from(force))?;
            }
            Self::Allocate { caller, bytes } => {
                w.u32(1, caller)?;
                w.u32(2, bytes)?;
            }
        }
        Ok(w.finish()?)
    }
}

/// Acknowledged operation or explicit refusal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Response {
    /// Assigned caller ID.
    Opened(u32),
    /// CLOSE or RW_IOVEC succeeded.
    Done,
    /// Physical address of shared memory.
    Buffer(u64),
    /// Storage-specific status byte.
    Device(u8),
    /// Unsuccessful QMI result.
    Refused(Status),
}
impl Response {
    /// Common response status.
    pub const fn status(self) -> Status {
        if let Self::Refused(s) = self {
            s
        } else {
            Status::OK
        }
    }
    /// Decode a response after checking sender and transaction.
    pub fn parse(m: Message<'_>) -> ServiceResult<Self> {
        if m.header.kind != Kind::Response {
            return Err(ServiceError::Unexpected(m.header));
        }
        m.validate(&[RESPONSE], &[0x10])?;
        let status = m.status()?;
        if !status.is_ok() {
            return Ok(Self::Refused(status));
        }
        match m.header.id {
            OPEN => Ok(Self::Opened(m.u32(0x10)?)),
            ALLOCATE => Ok(Self::Buffer(m.u64(0x10)?)),
            DEVICE_ERROR => Ok(Self::Device(m.u8(0x10)?)),
            IO | CLOSE => Ok(Self::Done),
            _ => Err(ServiceError::Unexpected(m.header)),
        }
    }
    /// Encode against the original request header. Refusals may also
    /// respond to unknown message IDs.
    pub fn encode(self, dst: &mut [u8], request: Header) -> ServiceResult<usize> {
        let mut w = response(dst, request, request.id, self.status())?;
        match (request.id, self) {
            (OPEN, Self::Opened(id)) => w.u32(0x10, id)?,
            (ALLOCATE, Self::Buffer(address)) => w.u64(0x10, address)?,
            (DEVICE_ERROR, Self::Device(code)) => w.u8(0x10, code)?,
            (IO | CLOSE, Self::Done) => (),
            (_, Self::Refused(s)) if !s.is_ok() => (),
            _ => return Err(ServiceError::Unexpected(request)),
        }
        Ok(w.finish()?)
    }
}

/// Emit a list of caller IDs for the modem to synchronize.
pub fn force_sync(dst: &mut [u8], transaction: u16, callers: &[u32]) -> ServiceResult<usize> {
    let mut w = Builder::new(
        dst,
        Header {
            kind: Kind::Indication,
            transaction,
            id: FORCE_SYNC,
        },
    )?;
    Words::new(callers).write(&mut w, 1, MAX_SYNC)?;
    Ok(w.finish()?)
}
/// Decode a force-sync indication.
pub fn sync_callers(m: Message<'_>) -> ServiceResult<Words<'_>> {
    expect(m, Kind::Indication, FORCE_SYNC)?;
    m.validate(&[1], &[])?;
    Words::parse(m.bytes(1)?, 1, MAX_SYNC)
}

#[cfg(kani)]
mod proofs {
    use super::{Direction, Entry, Record};
    #[kani::proof]
    fn entry_roundtrip() {
        let e = Entry {
            sector: kani::any(),
            address: kani::any(),
            count: kani::any(),
        };
        let mut wire = [0; 12];
        e.write(&mut wire, 3).unwrap();
        assert_eq!(Entry::read(&wire, 3).unwrap(), e);
    }
    #[kani::proof]
    fn direction_field() {
        let raw: u8 = kani::any();
        if let Ok(direction) = Direction::parse(raw) {
            assert_eq!(direction as u8, raw);
        } else {
            assert!(raw > 1);
        }
    }
}
