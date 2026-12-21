//! Device and session commands.
//!
//! AOSP `uci_packets.pdl` CoreCommand, SessionConfigCommand,
//! SessionControlCommand and AndroidCommand.
use crate::{Error, HEADER, Id, Message, Result};

/// Configuration TLV.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Tlv<'a> {
    /// Configuration ID.
    pub id: u8,
    /// Field-specific bytes, little endian for integers.
    pub value: &'a [u8],
}

impl core::fmt::Debug for Tlv<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Tlv")
            .field("id", &self.id)
            .field("len", &self.value.len())
            .finish_non_exhaustive()
    }
}
/// Short-address multicast entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Peer {
    /// Short MAC address.
    pub address: u16,
    /// Sub-session identifier.
    pub subsession: u32,
}
/// Device or application configuration namespace.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scope {
    /// Controller settings.
    Device,
    /// Ranging or data session token.
    Session(u32),
}
impl Scope {
    const fn prefix(self) -> usize {
        match self {
            Self::Device => 0,
            Self::Session(_) => 4,
        }
    }
    fn write(self, dst: &mut [u8]) -> &mut [u8] {
        if let Self::Session(token) = self {
            dst[..4].copy_from_slice(&token.to_le_bytes());
        }
        &mut dst[self.prefix()..]
    }
}
/// Core, session and Android requests. Session parameters accept the
/// session ID for UCI v1 and the returned session handle for v2.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command<'a> {
    /// Reset the controller.
    Reset,
    /// Query version numbers and vendor fields.
    DeviceInfo,
    /// Capability TLVs.
    Capabilities,
    /// Apply one set of device or application parameters.
    Set(Scope, &'a [Tlv<'a>]),
    /// Read a list of device or application parameters.
    Get(Scope, &'a [u8]),
    /// Read controller timestamp.
    Timestamp,
    /// Allocate a session with a host-selected ID and session type.
    Init {
        /// Host ID.
        id: u32,
        /// UCI session type.
        session_type: u8,
    },
    /// Release a session.
    Deinit(u32),
    /// Number of allocated sessions.
    Count,
    /// Query the session state.
    State(u32),
    /// Add or remove multicast peers.
    Multicast {
        /// Session token.
        token: u32,
        /// Remove the named entries when true.
        remove: bool,
        /// Entries in request order.
        peers: &'a [Peer],
    },
    /// Ranging rounds, hybrid or data transfer phases.
    Schedule(u32, crate::session::Schedule<'a>),
    /// Query the maximum payload size in ranging.
    DataSize(u32),
    /// Start ranging or data transfer.
    Start(u32),
    /// Stop ranging or data transfer.
    Stop(u32),
    /// Query completed ranging count.
    RangingCount(u32),
    /// Android power statistics.
    Power,
    /// Android country code supplied by the regulatory host.
    Country([u8; 2]),
}
impl Command<'_> {
    /// Group and opcode to match with the response.
    pub const fn id(self) -> Id {
        let (g, o) = match self {
            Self::Reset => (0, 0),
            Self::DeviceInfo => (0, 2),
            Self::Capabilities => (0, 3),
            Self::Set(Scope::Device, _) => (0, 4),
            Self::Get(Scope::Device, _) => (0, 5),
            Self::Timestamp => (0, 8),
            Self::Init { .. } => (1, 0),
            Self::Deinit(_) => (1, 1),
            Self::Set(Scope::Session(_), _) => (1, 3),
            Self::Get(Scope::Session(_), _) => (1, 4),
            Self::Count => (1, 5),
            Self::State(_) => (1, 6),
            Self::Multicast { .. } => (1, 7),
            Self::Schedule(_, list) => (1, list.opcode()),
            Self::DataSize(_) => (1, 11),
            Self::Start(_) => (2, 0),
            Self::Stop(_) => (2, 1),
            Self::RangingCount(_) => (2, 3),
            Self::Power => (12, 0),
            Self::Country(_) => (12, 1),
        };
        Id::command(g, o)
    }
    /// Validate field widths and count the bytes excluding the packet header.
    pub fn payload_len(self) -> Result<usize> {
        let count = |n: usize| u8::try_from(n).map(usize::from).map_err(|_| Error::Length);
        Ok(match self {
            Self::DeviceInfo | Self::Capabilities | Self::Timestamp | Self::Count | Self::Power => {
                0
            }
            Self::Reset => 1,
            Self::Init { .. } => 5,
            Self::Country(_) => 2,
            Self::Deinit(_)
            | Self::State(_)
            | Self::DataSize(_)
            | Self::Start(_)
            | Self::Stop(_)
            | Self::RangingCount(_) => 4,
            Self::Set(scope, params) => {
                count(params.len())?;
                let mut n = scope.prefix() + 1;
                for t in params {
                    n += 2 + count(t.value.len())?;
                }
                n
            }
            Self::Get(scope, ids) => scope.prefix() + 1 + count(ids.len())?,
            Self::Schedule(_, list) => 4 + list.size()?,
            Self::Multicast { peers, .. } => 6 + count(peers.len())? * 6,
        })
    }
    fn write(self, dst: &mut [u8]) {
        match self {
            Self::DeviceInfo | Self::Capabilities | Self::Timestamp | Self::Count | Self::Power => {
            }
            Self::Reset => dst[0] = 0,
            Self::Country(cc) => dst.copy_from_slice(&cc),
            Self::Init { id, session_type } => {
                dst[..4].copy_from_slice(&id.to_le_bytes());
                dst[4] = session_type;
            }
            Self::Deinit(n)
            | Self::State(n)
            | Self::DataSize(n)
            | Self::Start(n)
            | Self::Stop(n)
            | Self::RangingCount(n) => dst.copy_from_slice(&n.to_le_bytes()),
            Self::Schedule(token, list) => {
                dst[..4].copy_from_slice(&token.to_le_bytes());
                list.write(&mut dst[4..]);
            }
            Self::Multicast {
                token,
                remove,
                peers,
            } => {
                dst[..4].copy_from_slice(&token.to_le_bytes());
                dst[4] = u8::from(remove);
                dst[5] = peers.len() as u8;
                for (p, b) in peers.iter().zip(dst[6..].as_chunks_mut::<6>().0.iter_mut()) {
                    b[..2].copy_from_slice(&p.address.to_le_bytes());
                    b[2..].copy_from_slice(&p.subsession.to_le_bytes());
                }
            }
            Self::Set(scope, params) => {
                let data = scope.write(dst);
                data[0] = params.len() as u8;
                let mut i = 1;
                for p in params {
                    data[i] = p.id;
                    data[i + 1] = p.value.len() as u8;
                    let end = i + 2 + p.value.len();
                    data[i + 2..end].copy_from_slice(p.value);
                    i = end;
                }
            }
            Self::Get(scope, ids) => {
                let data = scope.write(dst);
                data[0] = ids.len() as u8;
                data[1..].copy_from_slice(ids);
            }
        }
    }
    /// Build a logical message, ready for fragmentation.
    pub fn message(self, dst: &mut [u8]) -> Result<Message<'_>> {
        let payload = dst.get_mut(..self.payload_len()?).ok_or(Error::Short)?;
        self.write(payload);
        Ok(Message {
            id: self.id(),
            payload,
        })
    }
    /// Encode directly to one wire packet. Larger commands use
    /// [`Self::message`] and [`Message::fragments`].
    pub fn encode(self, dst: &mut [u8]) -> Result<usize> {
        let id = self.id();
        let n = self.payload_len()?;
        if n > id.kind.limit() {
            return Err(Error::Length);
        }
        let out = dst.get_mut(..HEADER + n).ok_or(Error::Short)?;
        out[..HEADER].copy_from_slice(&[0x20 | id.group, id.opcode, 0, n as u8]);
        self.write(&mut out[HEADER..]);
        Ok(out.len())
    }
}
