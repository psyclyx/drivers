//! Packed aoc_channel_message and aocc_channel_control_msg.
use crate::{
    Error, Fault, Result,
    error::{ENVELOPE, LENGTH},
};
use hw::ByteSource;
/// Maximum complete packet, including the channel header.
pub const MAX_PACKET: usize = 1024;
/// Maximum logical channel payload in one packet.
pub const MAX_PAYLOAD: usize = MAX_PACKET - 4;
/// Last channel ID allocated by Linux. The wire reserves 31 bits.
pub const MAX_INDEX: u32 = (1 << 30) - 1;
/// Shared-memory notification service.
pub const DOORBELL: &str = "usf_sh_mem_doorbell";
const NON_WAKE: u32 = 1 << 31;
/// Service families supported by the Linux channel transport.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Service {
    /// Sensor framework.
    Usf = 0,
    /// Context hub.
    Chre = 1,
    /// Bluetooth service.
    Bluetooth = 2,
}

pub use aoc_command::Lane;
/// One physical packet service.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Endpoint {
    /// Queue family.
    pub service: Service,
    /// Wake policy.
    pub lane: Lane,
}

impl Endpoint {
    /// Primary sensor service for AP power transitions.
    pub const USF: Self = Self {
        service: Service::Usf,
        lane: Lane::Wake,
    };
    /// Firmware queue name.
    pub const fn name(self) -> &'static str {
        match (self.service, self.lane) {
            (Service::Usf, Lane::Wake) => "com.google.usf",
            (Service::Usf, Lane::NonWake) => "com.google.usf.non_wake_up",
            (Service::Chre, Lane::Wake) => "com.google.chre",
            (Service::Chre, Lane::NonWake) => "com.google.chre.non_wake_up",
            (Service::Bluetooth, Lane::Wake) => "com.google.bt",
            (Service::Bluetooth, Lane::NonWake) => "com.google.bt.non_wake_up",
        }
    }
    /// Other physical queue in this service family.
    pub const fn sibling(self) -> Self {
        Self {
            service: self.service,
            lane: match self.lane {
                Lane::Wake => Lane::NonWake,
                Lane::NonWake => Lane::Wake,
            },
        }
    }
    /// Unique position in a six-entry service array.
    pub const fn index(self) -> usize {
        self.service as usize * 2 + self.lane as usize
    }
}
/// Nonzero channel ID. The top bit belongs to the non-wake flag.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Id(u32);
impl Id {
    /// Accept an unflagged wire identifier.
    pub const fn new(raw: u32) -> Option<Self> {
        if raw == 0 || raw & NON_WAKE != 0 {
            None
        } else {
            Some(Self(raw))
        }
    }
    /// Raw identifier.
    pub const fn get(self) -> u32 {
        self.0
    }
}
/// One channel-zero request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Control {
    /// Create a host channel.
    Open(Id),
    /// Close an active or stale channel.
    Close(Id),
    /// Pause the remote sender.
    Block(Id),
    /// Resume the remote sender.
    Unblock(Id),
    /// Prepare the sensor framework for host suspend.
    Suspend,
    /// Notify the framework of completed wakeup.
    Resume,
}

impl Control {
    /// Serialize the fixed three-word command.
    pub fn encode(self) -> [u8; 12] {
        let (op, id): (u32, u32) = match self {
            Self::Open(id) => (0, id.0),
            Self::Close(id) => (1, id.0),
            Self::Block(id) => (2, id.0),
            Self::Unblock(id) => (3, id.0),
            Self::Suspend => (4, 0),
            Self::Resume => (5, 0),
        };
        let mut out = [0; 12];
        out[4..8].copy_from_slice(&op.to_le_bytes());
        out[8..].copy_from_slice(&id.to_le_bytes());
        out
    }
    /// Decode exactly one control packet.
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        if bytes.len() != 12 {
            return Err(Error::Device(Fault::Length(bytes.len())));
        }
        if bytes.u32_at(0) != 0 {
            return Err(ENVELOPE);
        }
        let raw = bytes.u32_at(8);
        let command = match bytes.u32_at(4) {
            0 => Self::Open(Id::new(raw).ok_or(ENVELOPE)?),
            1 => Self::Close(Id::new(raw).ok_or(ENVELOPE)?),
            2 => Self::Block(Id::new(raw).ok_or(ENVELOPE)?),
            3 => Self::Unblock(Id::new(raw).ok_or(ENVELOPE)?),
            4 if raw == 0 => Self::Suspend,
            5 if raw == 0 => Self::Resume,
            op => return Err(Error::Device(Fault::Control(op))),
        };
        Ok(command)
    }
}
/// One logical packet with delivery metadata.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Message<'a> {
    /// Host channel.
    pub id: Id,
    /// Suppress wake on a wake-capable lane.
    pub non_wake: bool,
    /// Datagrams can be empty.
    pub payload: &'a [u8],
}

impl<'a> Message<'a> {
    /// Decode one complete non-control message.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        if !(4..=MAX_PACKET).contains(&bytes.len()) {
            return Err(Error::Device(Fault::Length(bytes.len())));
        }
        let header = bytes.u32_at(0);
        let id = Id::new(header & !NON_WAKE).ok_or(ENVELOPE)?;
        Ok(Self {
            id,
            non_wake: header & NON_WAKE != 0,
            payload: &bytes[4..],
        })
    }
    /// Encode a complete packet and return its length.
    pub fn encode(self, dst: &mut [u8]) -> Result<usize> {
        if self.payload.len() > MAX_PAYLOAD {
            return Err(LENGTH);
        }
        let n = 4 + self.payload.len();
        let out = dst.get_mut(..n).ok_or(LENGTH)?;
        let header = self.id.0 | if self.non_wake { NON_WAKE } else { 0 };
        out[..4].copy_from_slice(&header.to_le_bytes());
        out[4..].copy_from_slice(self.payload);
        Ok(n)
    }
}
