//! linux: hwmgr-ipc.h, gsa_mbox.h and gsa_{aoc,tpu,dsp}.h.
//! Numeric states differ across the three manager service ports.
use crate::{Fault, Invalid, Result};

const RESPONSE: u32 = 1 << 31;
const STATE: u32 = 1;
const UNLOAD: u32 = 2;

/// Recipient and corresponding GSA mailbox load command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(kani, derive(kani::Arbitrary))]
#[repr(u32)]
pub enum Image {
    /// Tensor processing unit.
    Tpu = 50,
    /// Always-on coprocessor.
    Aoc = 90,
    /// DSP firmware set.
    Dsp = 240,
}

impl Image {
    /// Trusty hardware manager endpoint name.
    #[inline]
    pub const fn port(self) -> &'static str {
        match self {
            Self::Dsp => "com.android.trusty.gsa.hwmgr.dsp",
            Self::Tpu => "com.android.trusty.gsa.hwmgr.tpu",
            Self::Aoc => "com.android.trusty.gsa.hwmgr.aoc",
        }
    }
}

/// Nested operation of a hardware manager state request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(kani, derive(kani::Arbitrary))]
#[repr(u32)]
pub enum Command {
    /// Return the current state.
    Get = 0,
    /// Release reset and start execution.
    Start = 1,
    /// Request a suspended DSP or TPU.
    Suspend = 2,
    /// Resume a suspended DSP or TPU.
    Resume = 3,
    /// Reset the processor and retain the authenticated image.
    Shutdown = 4,
    /// Release the always-on A32 from reset.
    ReleaseReset = 5,
    /// Assert always-on processor reset.
    Reset = 6,
}
impl Command {
    /// Whether the selected service defines this command.
    #[inline]
    pub const fn valid(self, image: Image) -> bool {
        match self {
            Self::Suspend | Self::Resume => !matches!(image, Image::Aoc),
            Self::ReleaseReset | Self::Reset => matches!(image, Image::Aoc),
            Self::Get | Self::Start | Self::Shutdown => true,
        }
    }
}

/// Firmware state, mapped from the recipient-specific response.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    /// No authenticated image.
    Inactive,
    /// A subset of the DSP images is present.
    Loading,
    /// Authenticated and held in reset.
    Loaded,
    /// Executing.
    Running,
    /// Execution suspended with context retained.
    Suspended,
}
impl Status {
    /// Decode a state word from the selected hardware manager.
    #[inline]
    pub const fn decode(image: Image, raw: u32) -> Option<Self> {
        use Image::{Aoc, Dsp, Tpu};
        Some(match (image, raw) {
            (_, 0) => Self::Inactive,
            (Dsp, 1) => Self::Loading,
            (Aoc | Tpu, 1) | (Dsp, 2) => Self::Loaded,
            (Aoc | Tpu, 2) | (Dsp, 3) => Self::Running,
            (Tpu, 3) | (Dsp, 4) => Self::Suspended,
            _ => return None,
        })
    }
}

/// A complete request on one bound service.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(kani, derive(kani::Arbitrary))]
pub enum Request {
    /// State query or transition.
    State(Command),
    /// Unload every image and relinquish ownership.
    Unload,
}
/// Matched successful response.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reply {
    /// State after the requested operation.
    State(Status),
    /// The manager returned image ownership.
    Unloaded,
}
/// Encoded request with room for a single argument.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Message {
    bytes: [u8; 8],
    len: usize,
}
impl Message {
    /// Complete packet to send.
    #[inline]
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
}
impl Request {
    const fn code(self) -> u32 {
        match self {
            Self::State(_) => STATE,
            Self::Unload => UNLOAD,
        }
    }
    /// Encode exactly four or eight little-endian bytes.
    #[inline]
    pub fn encode(self, image: Image) -> Result<Message> {
        let mut bytes = [0; 8];
        bytes[..4].copy_from_slice(&self.code().to_le_bytes());
        let len = if let Self::State(cmd) = self {
            if !cmd.valid(image) {
                return Err(Invalid::Command.into());
            }
            bytes[4..].copy_from_slice(&(cmd as u32).to_le_bytes());
            8
        } else {
            4
        };
        Ok(Message { bytes, len })
    }

    /// Require the response bit and matching outer opcode. Successful
    /// state replies carry a full word. A remote error may return just
    /// its header. No status or state is inferred from a short packet.
    #[inline]
    pub fn decode(self, image: Image, packet: &[u8]) -> Result<Reply> {
        if let Self::State(cmd) = self
            && !cmd.valid(image)
        {
            return Err(Invalid::Command.into());
        }
        let Some((header, data)) = packet.split_first_chunk::<8>() else {
            return Err(Fault::Reply.into());
        };
        let [tag0, tag1, tag2, tag3, err0, err1, err2, err3] = *header;
        let kind = u32::from_le_bytes([tag0, tag1, tag2, tag3]);
        let status = u32::from_le_bytes([err0, err1, err2, err3]);
        if kind != self.code() | RESPONSE
            || (!data.is_empty() && (data.len() != 4 || self == Self::Unload))
        {
            return Err(Fault::Reply.into());
        }
        if status != 0 {
            return Err(Fault::Status(status).into());
        }
        match self {
            Self::Unload => Ok(Reply::Unloaded),
            Self::State(_) => {
                let raw = u32::from_le_bytes(data.try_into().map_err(|_| Fault::Reply)?);
                Ok(Reply::State(
                    Status::decode(image, raw).ok_or(Fault::Reply)?,
                ))
            }
        }
    }
}
