//! Qualcomm IPC Router wire format. All multibyte fields are little
//! endian. A frame includes any extended header and has a word-padded
//! payload. [Frame] borrows both without copying.
//!
//! linux: include/uapi/linux/qrtr.h, net/qrtr/qrtr.c
//! (qrtr_peek_pkt_size, qrtr_endpoint_post and qrtr_node_enqueue),
//! net/qrtr/ns.c and drivers/soc/qcom/qmi_interface.c.
#![no_std]
#![forbid(unsafe_code)]
mod ctrl;
mod frame;
#[cfg(kani)]
mod proofs;
pub use ctrl::{CONTROL_SIZE, Command};
pub use frame::{Frame, Header, Version, padded, peek_size};
/// Qualcomm RPMsg edge for the router.
pub const CHANNEL: &[u8] = b"IPCRTR";
/// All nodes on an edge.
pub const BROADCAST: u32 = u32::MAX;
/// Router name service and control traffic.
pub const CONTROL: u32 = 0xffff_fffe;
/// Older representation of the control port.
pub const LEGACY: u32 = 0xffff;
/// Format error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Incomplete frame or insufficient output buffer.
    Short,
    /// Invalid size or padding.
    Length,
    /// Unknown wire version.
    Version,
    /// Unrecognized packet type or control command.
    Kind,
    /// Address cannot be represented or is invalid for the packet type.
    Address,
    /// Header, command and body disagree.
    Command,
    /// Bad processor removal checksum.
    Checksum,
}

/// Codec result.
pub type Result<T> = core::result::Result<T, Error>;
/// QRTR node and port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Address {
    /// Router node.
    pub node: u32,
    /// Socket ID.
    pub port: u32,
}

impl Address {
    /// Application or control endpoint.
    pub const fn new(node: u32, port: u32) -> Self {
        Self { node, port }
    }
    /// Name service at the given node.
    pub const fn control(node: u32) -> Self {
        Self::new(node, CONTROL)
    }
    /// Concrete data endpoint excluding null, broadcast and control ports.
    pub const fn is_data(self) -> bool {
        self.node != BROADCAST && self.port != 0 && self.port < CONTROL && self.port != LEGACY
    }
}
/// Service number and packed instance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Service {
    /// Service number.
    pub id: u32,
    /// Protocol-dependent instance word.
    pub instance: u32,
}

impl Service {
    /// QMI puts the version in the lowest byte.
    pub const fn qmi(id: u32, version: u8, instance: u32) -> Option<Self> {
        if instance > 0xff_ffff {
            return None;
        }
        Some(Self {
            id,
            instance: instance << 8 | version as u32,
        })
    }
    /// Return the QMI version and instance.
    pub const fn qmi_parts(self) -> (u8, u32) {
        ((self.instance & 0xff) as u8, self.instance >> 8)
    }
    /// A zero service or instance in a lookup is a wildcard.
    pub const fn matches(self, server: Self) -> bool {
        (self.id == 0 || self.id == server.id)
            && (self.instance == 0 || self.instance == server.instance)
    }
}
/// Name service record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Server {
    /// Registered service.
    pub service: Service,
    /// Data endpoint.
    pub address: Address,
}

/// Packet types shared by both header versions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    /// Application packet.
    Data = 1,
    /// Edge announcement.
    Hello = 2,
    /// Node shutdown.
    Bye = 3,
    /// Service registration.
    NewServer = 4,
    /// Service removal.
    DelServer = 5,
    /// Socket release.
    DelClient = 6,
    /// Receive confirmation.
    ResumeTx = 7,
    /// Exit.
    Exit = 8,
    /// Keepalive.
    Ping = 9,
    /// Local lookup.
    NewLookup = 10,
    /// Remove a local lookup.
    DelLookup = 11,
    /// Forwarded processor removal.
    DelProc = 13,
}

impl TryFrom<u32> for Kind {
    type Error = Error;
    fn try_from(raw: u32) -> Result<Self> {
        Ok(match raw {
            1 => Self::Data,
            2 => Self::Hello,
            3 => Self::Bye,
            4 => Self::NewServer,
            5 => Self::DelServer,
            6 => Self::DelClient,
            7 => Self::ResumeTx,
            8 => Self::Exit,
            9 => Self::Ping,
            10 => Self::NewLookup,
            11 => Self::DelLookup,
            13 => Self::DelProc,
            _ => return Err(Error::Kind),
        })
    }
}
fn word(bytes: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
}
fn write(bytes: &mut [u8], off: usize, value: u32) {
    bytes[off..off + 4].copy_from_slice(&value.to_le_bytes());
}
