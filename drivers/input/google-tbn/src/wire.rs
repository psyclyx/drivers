//! Packed TbnEvent, TbnEventResponse and TbnLptwEvent.
//! linux: touch/common/touch_bus_negotiator.h.
use crate::{Error, Fault, Result, error::Unsupported};
use hw::ByteSource;
/// AoC service queue for AP ownership requests.
pub const SERVICE: &str = "com.google.tbn_service";
/// Maximum packed event size accepted by the kernel.
pub const MAX_EVENT: usize = 64;

/// Physical owner of the shared interface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Owner {
    /// Application processor.
    Host,
    /// Always-on coprocessor.
    Hub,
}

impl Owner {
    /// Ownership request opcode.
    pub const fn operation(self) -> u32 {
        match self {
            Self::Host => 2,
            Self::Hub => 1,
        }
    }
    fn from_operation(op: u32) -> Result<Self> {
        match op {
            2 => Ok(Self::Host),
            1 => Ok(Self::Hub),
            _ => Err(Error::Unsupported(Unsupported::Operation(op))),
        }
    }
    /// Logical value of either handshake line, before polarity inversion.
    pub const fn level(self) -> bool {
        matches!(self, Self::Hub)
    }
}
/// Outbound TbnEvent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Sequence number, including zero on wrap.
    pub id: u32,
    /// Requested bus destination.
    pub owner: Owner,
}

impl Request {
    /// Encode an eight-byte request.
    pub fn encode(self) -> [u8; 8] {
        let mut out = [0; 8];
        out[..4].copy_from_slice(&self.id.to_le_bytes());
        out[4..].copy_from_slice(&self.owner.operation().to_le_bytes());
        out
    }
    /// Validate an outbound command.
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        if bytes.len() != 8 {
            return Err(length(bytes));
        }
        Ok(Self {
            id: bytes.u32_at(0),
            owner: Owner::from_operation(bytes.u32_at(4))?,
        })
    }
}
/// Acknowledgement of one ownership command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Response {
    /// Echoed command.
    pub request: Request,
    /// Signed service result, zero on success.
    pub status: i32,
    /// Low-power touch wake was triggered.
    pub woke: bool,
}

/// Low-power touch wake notification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gesture {
    /// Event identifier.
    pub id: u32,
    /// Signed event status.
    pub status: i32,
    /// Raw X coordinate.
    pub x: u16,
    /// Raw Y coordinate.
    pub y: u16,
    /// Major axis.
    pub major: u16,
    /// Minor axis.
    pub minor: u16,
    /// Signed orientation.
    pub angle: i16,
}

/// One inbound service message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// Ownership response.
    Response(Response),
    /// Firmware restart identifier and status.
    Reset(u32, i32),
    /// Wake contact.
    Gesture(Gesture),
}

fn length(bytes: &[u8]) -> Error {
    Error::Device(Fault::Length(bytes.len()))
}
impl Event {
    /// Parse a complete event. A reset can include additional header data.
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        if !(12..=MAX_EVENT).contains(&bytes.len()) {
            return Err(length(bytes));
        }
        let id = bytes.u32_at(0);
        let status = bytes.u32_at(4).cast_signed();
        match bytes.u32_at(8) {
            3 => Ok(Self::Reset(id, status)),
            4 => {
                if bytes.len() != 22 {
                    return Err(length(bytes));
                }
                Ok(Self::Gesture(Gesture {
                    id,
                    status,
                    x: bytes.u16_at(12),
                    y: bytes.u16_at(14),
                    major: bytes.u16_at(16),
                    minor: bytes.u16_at(18),
                    angle: bytes.u16_at(20).cast_signed(),
                }))
            }
            op => {
                let owner = Owner::from_operation(op)?;
                if bytes.len() != 13 {
                    return Err(length(bytes));
                }
                if bytes[12] > 1 {
                    return Err(Error::Device(Fault::Flag(bytes[12])));
                }
                Ok(Self::Response(Response {
                    request: Request { id, owner },
                    status,
                    woke: bytes[12] != 0,
                }))
            }
        }
    }
    /// Encode a minimal service message into a fixed event workspace.
    pub fn encode(self, out: &mut [u8; MAX_EVENT]) -> usize {
        let (id, status, op, n) = match self {
            Self::Response(r) => {
                out[12] = u8::from(r.woke);
                (r.request.id, r.status, r.request.owner.operation(), 13)
            }
            Self::Reset(id, status) => (id, status, 3, 12),
            Self::Gesture(g) => {
                out[12..14].copy_from_slice(&g.x.to_le_bytes());
                out[14..16].copy_from_slice(&g.y.to_le_bytes());
                out[16..18].copy_from_slice(&g.major.to_le_bytes());
                out[18..20].copy_from_slice(&g.minor.to_le_bytes());
                out[20..22].copy_from_slice(&g.angle.to_le_bytes());
                (g.id, g.status, 4, 22)
            }
        };
        out[..4].copy_from_slice(&id.to_le_bytes());
        out[4..8].copy_from_slice(&status.to_le_bytes());
        out[8..12].copy_from_slice(&op.to_le_bytes());
        n
    }
}
