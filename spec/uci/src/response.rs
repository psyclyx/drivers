//! Core, session and Android responses and notifications.
//!
//! AOSP `uci_packets.pdl` CoreResponse, SessionConfigResponse,
//! SessionControlResponse and the corresponding notification groups.
use crate::{Cursor, Error, Id, Kind, Message, Result, Tlv, ranging::Report};

/// Prevalidated, counted list of type-length-value records.
#[derive(Clone, PartialEq, Eq)]
pub struct Tlvs<'a> {
    bytes: &'a [u8],
    left: u8,
}

impl core::fmt::Debug for Tlvs<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Tlvs")
            .field("count", &self.left)
            .finish_non_exhaustive()
    }
}
fn tlv<'a>(c: &mut Cursor<'a>) -> Result<Tlv<'a>> {
    let id = c.u8()?;
    let n = usize::from(c.u8()?);
    Ok(Tlv {
        id,
        value: c.take(n)?,
    })
}
impl<'a> Tlvs<'a> {
    /// Parse count, then exactly that many records.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let mut c = Cursor(bytes);
        let left = c.u8()?;
        let values = Self { left, bytes: c.0 };
        for _ in 0..left {
            tlv(&mut c)?;
        }
        c.finish()?;
        Ok(values)
    }
}
impl<'a> Iterator for Tlvs<'a> {
    type Item = Tlv<'a>;
    fn next(&mut self) -> Option<Self::Item> {
        let mut c = Cursor(self.bytes);
        let value = tlv(&mut c).ok()?;
        self.bytes = c.0;
        self.left -= 1;
        Some(value)
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = usize::from(self.left);
        (n, Some(n))
    }
}
impl ExactSizeIterator for Tlvs<'_> {}
impl core::iter::FusedIterator for Tlvs<'_> {}

/// Device versions and vendor-specific bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DeviceInfo<'a> {
    /// UCI revision.
    pub uci: u16,
    /// MAC revision.
    pub mac: u16,
    /// PHY revision.
    pub phy: u16,
    /// Test command revision.
    pub test: u16,
    /// Vendor data.
    pub vendor: &'a [u8],
}
/// Android cumulative power statistics.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Power {
    /// Milliseconds idle.
    pub idle: u32,
    /// Milliseconds transmitting.
    pub tx: u32,
    /// Milliseconds receiving.
    pub rx: u32,
    /// Total wake events.
    pub wakes: u32,
}
/// Successfully completed response.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Reply<'a> {
    /// Status-only success.
    Ack,
    /// Revision information.
    Device(DeviceInfo<'a>),
    /// Capability or configuration records.
    Values(Tlvs<'a>),
    /// Per-setting status entries `[id,status]`.
    Settings(&'a [[u8; 2]]),
    /// Controller timestamp.
    Timestamp(u64),
    /// A v2 session handle or `None` for a v1 response.
    Session(Option<u32>),
    /// Active and idle session count.
    Count(u8),
    /// Session state.
    State(u8),
    /// Multicast status entries `[address_le,status]`.
    Multicast(&'a [[u8; 3]]),
    /// Ranging rounds in the tag update response.
    Rounds(&'a [u8]),
    /// Maximum data size for the specified session.
    DataSize {
        /// Session token.
        token: u32,
        /// Maximum bytes.
        bytes: u16,
    },
    /// Session ranging count.
    RangingCount(u32),
    /// Android power statistics.
    Power(Power),
    /// Extension-specific data following the status.
    Raw(&'a [u8]),
}
fn counted<const N: usize>(raw: &[u8]) -> Result<&[[u8; N]]> {
    let (&n, rest) = raw.split_first().ok_or(Error::Short)?;
    let (items, tail) = rest.as_chunks::<N>();
    if !tail.is_empty() || items.len() != usize::from(n) {
        return Err(Error::Length);
    }
    Ok(items)
}

/// Correlated response. The original command is identified by GID and
/// OID only. Serialize identical commands until the reply is settled.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Response<'a> {
    request: Id,
    /// Controller status. Zero is success and 10 requests a retry.
    pub status: u8,
    /// Bytes after the status, including any per-parameter failures.
    pub body: &'a [u8],
    token: Option<u32>,
}

impl core::fmt::Debug for Response<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Response")
            .field("request", &self.request)
            .field("status", &self.status)
            .field("len", &self.body.len())
            .finish_non_exhaustive()
    }
}
impl<'a> Response<'a> {
    /// Parse a response for a specific command.
    pub fn parse(message: Message<'a>, request: Id) -> Result<Self> {
        request.validate()?;
        if !message.id.matches(request) {
            return Err(Error::Mismatch);
        }
        let mut c = Cursor(message.payload);
        let token = if (request.group, request.opcode) == (1, 11) {
            Some(c.u32()?)
        } else {
            None
        };
        let status = c.u8()?;
        Ok(Self {
            request,
            status,
            body: c.0,
            token,
        })
    }
    /// Decode per-setting results even if the overall request failed.
    pub fn settings(self) -> Result<&'a [[u8; 2]]> {
        if !matches!((self.request.group, self.request.opcode), (0, 4) | (1, 3)) {
            return Err(Error::Mismatch);
        }
        counted(self.body)
    }
    /// Ranging round indices, including rejected entries on error.
    pub fn rounds(self) -> Result<&'a [u8]> {
        if (self.request.group, self.request.opcode) != (1, 9) {
            return Err(Error::Mismatch);
        }
        let (&count, bytes) = self.body.split_first().ok_or(Error::Short)?;
        if usize::from(count) != bytes.len() {
            return Err(Error::Length);
        }
        Ok(bytes)
    }
    /// Decode a successful response or return the remote status.
    pub fn success(self) -> Result<Reply<'a>> {
        if self.status != 0 {
            return Err(Error::Status(self.status));
        }
        let mut c = Cursor(self.body);
        let reply = match (self.request.group, self.request.opcode) {
            (0, 0) | (1 | 12, 1) | (2, 0 | 1) | (1, 12..=14) => Reply::Ack,
            (0, 2) => {
                let (uci, mac, phy, test) = (c.u16()?, c.u16()?, c.u16()?, c.u16()?);
                let n = usize::from(c.u8()?);
                Reply::Device(DeviceInfo {
                    uci,
                    mac,
                    phy,
                    test,
                    vendor: c.take(n)?,
                })
            }
            (0, 3 | 5) | (1, 4) => return Tlvs::parse(c.0).map(Reply::Values),
            (0, 4) | (1, 3) => return self.settings().map(Reply::Settings),
            (0, 8) => Reply::Timestamp(c.u64()?),
            (1, 0) => Reply::Session(if c.0.is_empty() { None } else { Some(c.u32()?) }),
            (1, 5) => Reply::Count(c.u8()?),
            (1, 6) => Reply::State(c.u8()?),
            (1, 7) if c.0.is_empty() => Reply::Multicast(&[]),
            (1, 7) => return counted(c.0).map(Reply::Multicast),
            (1, 9) => return self.rounds().map(Reply::Rounds),
            (1, 11) => Reply::DataSize {
                token: self.token.ok_or(Error::Field)?,
                bytes: c.u16()?,
            },
            (2, 3) => Reply::RangingCount(c.u32()?),
            (12, 0) => Reply::Power(Power {
                idle: c.u32()?,
                tx: c.u32()?,
                rx: c.u32()?,
                wakes: c.u32()?,
            }),
            _ => return Ok(Reply::Raw(c.0)),
        };
        c.finish()?;
        Ok(reply)
    }
}

/// Asynchronous controller notification.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Notice<'a> {
    /// Device state.
    Device(u8),
    /// Core generic error.
    Error(u8),
    /// Session state and reason.
    Session {
        /// Session token.
        token: u32,
        /// State code.
        state: u8,
        /// Transition reason.
        reason: u8,
    },
    /// Ranging report.
    Ranging(Report<'a>),
    /// Per-frame ranging diagnostics.
    Diagnostics(crate::diagnostic::Report<'a>),
    /// Data transfer phase setup completion.
    Allocation {
        /// Session token.
        token: u32,
        /// Completion status.
        status: u8,
    },
    /// Data credit.
    Credit {
        /// Session token.
        token: u32,
        /// Whether a send credit is available.
        available: bool,
    },
    /// Completion of a data transmission.
    Transfer {
        /// Session token.
        token: u32,
        /// Sent sequence.
        sequence: u16,
        /// Data transfer event status.
        status: u8,
        /// Number of transmissions.
        count: u8,
    },
    /// Other notification. Includes vendor events.
    Raw(Message<'a>),
}
impl<'a> Notice<'a> {
    /// Decode one complete notification.
    pub fn parse(message: Message<'a>) -> Result<Self> {
        if message.id.kind != Kind::Notification {
            return Err(Error::Mismatch);
        }
        message.id.validate()?;
        let mut c = Cursor(message.payload);
        let n = match (message.id.group, message.id.opcode) {
            (0, 1) => Self::Device(c.u8()?),
            (0, 7) => Self::Error(c.u8()?),
            (1, 2) => Self::Session {
                token: c.u32()?,
                state: c.u8()?,
                reason: c.u8()?,
            },
            (1, 14) => Self::Allocation {
                token: c.u32()?,
                status: c.u8()?,
            },
            (12, 2) => return crate::diagnostic::Report::parse(c.0).map(Self::Diagnostics),
            (2, 0) => return Report::parse(c.0).map(Self::Ranging),
            (2, 4) => Self::Credit {
                token: c.u32()?,
                available: match c.u8()? {
                    0 => false,
                    1 => true,
                    _ => return Err(Error::Field),
                },
            },
            (2, 5) => Self::Transfer {
                token: c.u32()?,
                sequence: c.u16()?,
                status: c.u8()?,
                count: c.u8()?,
            },
            _ => return Ok(Self::Raw(message)),
        };
        c.finish()?;
        Ok(n)
    }
}
