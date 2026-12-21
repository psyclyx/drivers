//! Trusty IPC message and control wire formats.
//!
//! linux: trusty/drivers/trusty/trusty-ipc.c, tipc_msg_hdr, tipc_shm,
//! tipc_ctrl_msg and tipc_dev_config. Offsets and lengths are bytes.
//! Memory handles follow the user payload inside the declared length.
#![no_std]
#![forbid(unsafe_code)]
#[cfg(kani)]
mod proofs;
/// Trusty's legacy virtio device ID.
pub const DEVICE_ID: u32 = 13;
/// Destination of control messages in both directions.
pub const CTRL: u32 = 53;
/// First dynamically allocated host address.
pub const MIN_LOCAL: u32 = 1024;
/// Reserved wildcard address.
pub const ANY: u32 = u32::MAX;
/// Size of the fixed message prefix.
pub const HEADER: usize = 16;
/// Shared object trailer size.
pub const OBJECT: usize = 24;
/// Space for the service name, including termination.
pub const NAME: usize = 256;
/// Largest control payload including its prefix.
pub const MAX_CONTROL: usize = 8 + NAME;
/// Largest TIPC frame representable by the header.
pub const MAX_FRAME: usize = HEADER + u16::MAX as usize;
/// Device configuration structure length.
pub const CONFIG: usize = 40;
#[inline]
fn word(b: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}
#[inline]
fn put(b: &mut [u8], off: usize, v: u32) {
    b[off..off + 4].copy_from_slice(&v.to_le_bytes());
}
#[inline]
fn wide(b: &[u8], off: usize) -> u64 {
    u64::from(word(b, off)) | (u64::from(word(b, off + 4)) << 32)
}
/// Device configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Maximum message buffer size.
    pub size: u32,
    /// Advertised alignment.
    pub alignment: u32,
    /// Device name bytes.
    pub name: [u8; 32],
}

impl Config {
    /// The kernel uses one page when there is no complete config record.
    pub const fn empty(page: u32) -> Self {
        Self {
            size: page,
            alignment: page,
            name: [0; 32],
        }
    }
    /// Read the fixed-size prefix of the vendor configuration.
    pub fn read(b: &[u8; CONFIG]) -> Self {
        let mut name = [0; 32];
        name.copy_from_slice(&b[8..]);
        Self {
            size: word(b, 0),
            alignment: word(b, 4),
            name,
        }
    }
}
/// Message header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Sender endpoint.
    pub src: u32,
    /// Destination endpoint.
    pub dst: u32,
    /// Payload and attachments combined.
    pub len: u16,
    /// Number of trailing shared objects.
    pub count: u16,
    /// Protocol flags.
    pub flags: u16,
}

impl Header {
    /// Checked lengths, reserving space for all attachments.
    #[inline]
    pub const fn new(src: u32, dst: u32, bytes: usize, count: usize) -> Option<Self> {
        if bytes > u16::MAX as usize || count > (u16::MAX as usize - bytes) / OBJECT {
            return None;
        }
        Some(Self {
            src,
            dst,
            len: (bytes + count * OBJECT) as u16,
            count: count as u16,
            flags: 0,
        })
    }
    /// Exact total byte count.
    #[inline]
    pub const fn size(self) -> usize {
        HEADER + self.len as usize
    }
    /// Bytes before the first shared object.
    #[inline]
    pub const fn payload(self) -> Option<usize> {
        (self.len as usize).checked_sub(self.count as usize * OBJECT)
    }
    /// The reserved word is zero. linux: fill_msg_hdr.
    #[inline]
    pub fn bytes(self) -> [u8; HEADER] {
        let mut b = [0; HEADER];
        put(&mut b, 0, self.src);
        put(&mut b, 4, self.dst);
        put(&mut b, 8, u32::from(self.count) << 16);
        put(
            &mut b,
            12,
            u32::from(self.len) | (u32::from(self.flags) << 16),
        );
        b
    }
    /// Decode only if the completion length and trailer layout agree.
    #[inline]
    pub fn read(b: &[u8; HEADER], actual: usize) -> Option<Self> {
        let h = Self {
            src: word(b, 0),
            dst: word(b, 4),
            count: (word(b, 8) >> 16) as u16,
            len: word(b, 12) as u16,
            flags: (word(b, 12) >> 16) as u16,
        };
        (h.size() == actual && h.payload().is_some() && word(b, 8) as u16 == 0).then_some(h)
    }
}
/// A shared object passed with a message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Object {
    /// Trusted memory ID.
    pub id: u64,
    /// Object size in bytes.
    pub size: u64,
    /// FF-A sharing tag.
    pub tag: u64,
}

impl Object {
    /// Decode one trailer.
    #[inline]
    pub fn read(b: &[u8; OBJECT]) -> Self {
        Self {
            id: wide(b, 0),
            size: wide(b, 8),
            tag: wide(b, 16),
        }
    }
    /// Write one trailer.
    #[inline]
    pub fn bytes(self) -> [u8; OBJECT] {
        let mut b = [0; OBJECT];
        b[..8].copy_from_slice(&self.id.to_le_bytes());
        b[8..16].copy_from_slice(&self.size.to_le_bytes());
        b[16..].copy_from_slice(&self.tag.to_le_bytes());
        b
    }
}
/// Connection response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Response {
    /// Local channel address.
    pub target: u32,
    /// Zero for success.
    pub status: u32,
    /// Secure channel address.
    pub remote: u32,
    /// Maximum data message.
    pub max_size: u32,
    /// Channel capacity.
    pub max_count: u32,
}

/// Body of a control packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Control<'a> {
    /// Device accepts connection attempts.
    Online,
    /// Invalidate all existing channels.
    Offline,
    /// Service name excluding the terminating byte.
    Connect(&'a [u8]),
    /// Result of a connection attempt.
    Response(Response),
    /// Target endpoint.
    Disconnect(u32),
    /// Object released by the peer.
    Release(u64),
}
impl<'a> Control<'a> {
    /// Message type and body size, excluding the control prefix.
    pub const fn layout(self) -> (u32, usize) {
        match self {
            Self::Online => (1, 0),
            Self::Offline => (2, 0),
            Self::Connect(_) => (3, NAME),
            Self::Response(_) => (4, 20),
            Self::Disconnect(_) => (5, 4),
            Self::Release(_) => (6, 8),
        }
    }
    /// Encode exactly one control payload. Reject names which would
    /// truncate or alias another service after a C string conversion.
    pub fn write(self, dst: &mut [u8]) -> Option<usize> {
        let (ty, size) = self.layout();
        if let Self::Connect(name) = self
            && (name.is_empty() || name.len() >= NAME || name.contains(&0))
        {
            return None;
        }
        let b = dst.get_mut(..8 + size)?;
        put(b, 0, ty);
        put(b, 4, size as u32);
        match self {
            Self::Online | Self::Offline => {}
            Self::Connect(name) => {
                b[8..].fill(0);
                b[8..8 + name.len()].copy_from_slice(name);
            }
            Self::Response(r) => {
                put(b, 8, r.target);
                put(b, 12, r.status);
                put(b, 16, r.remote);
                put(b, 20, r.max_size);
                put(b, 24, r.max_count);
            }
            Self::Disconnect(dest) => put(b, 8, dest),
            Self::Release(id) => b[8..].copy_from_slice(&id.to_le_bytes()),
        }
        Some(b.len())
    }
    /// Accept the exact defined body shape for each control operation.
    pub fn read(b: &'a [u8]) -> Option<Self> {
        let body = b.get(8..)?;
        if word(b, 4) as usize != body.len() {
            return None;
        }
        Some(match (word(b, 0), body.len()) {
            (1, 0) => Self::Online,
            (2, 0) => Self::Offline,
            (3, NAME) => {
                let len = body.iter().position(|&c| c == 0)?;
                if len == 0 {
                    return None;
                }
                Self::Connect(&body[..len])
            }
            (4, 20) => Self::Response(Response {
                target: word(body, 0),
                status: word(body, 4),
                remote: word(body, 8),
                max_size: word(body, 12),
                max_count: word(body, 16),
            }),
            (5, 4) => Self::Disconnect(word(body, 0)),
            (6, 8) => Self::Release(wide(body, 0)),
            _ => return None,
        })
    }
}
