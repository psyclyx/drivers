//! Session creation, packet exchange, network rates and timing.
use super::id;
use crate::{
    Error, Result,
    wire::{Writer, get32, length32},
};
/// Media IDs and network for a bidirectional vocoder.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Codec {
    /// TX codec.
    pub encoder: u32,
    /// RX codec.
    pub decoder: u32,
    /// Network identifier.
    pub network: u32,
}

impl Codec {
    /// Both directions use the same codec on the voice-over-IP network.
    pub const fn voip(media: u32) -> Self {
        Self {
            encoder: media,
            decoder: media,
            network: id::NETWORK_VOIP,
        }
    }
}
/// Voice manager and stream session selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Control<'a> {
    /// Shared session with a modem. Both creations use this name.
    Passive(&'a [u8]),
    /// Private session with manager name, stream name and media.
    Full(&'a [u8], &'a [u8], Codec),
}

impl Control<'static> {
    /// Default circuit switched modem session.
    pub const MODEM: Self = Self::Passive(b"default modem voice");
    /// Default voice over LTE session.
    pub const VOLTE: Self = Self::Passive(b"default volte voice");
    /// Standard bidirectional voice-over-IP stream.
    pub const fn voip(codec: Codec) -> Self {
        Self::Full(b"default voip", b"default q6 voice", codec)
    }
}
impl Control<'_> {
    /// Whether the application must attach the stream to the MVM explicitly.
    pub const fn full(self) -> bool {
        matches!(self, Self::Full(..))
    }
    pub(super) fn write(self, stream: bool, w: &mut Writer<'_>) -> Result<()> {
        let name = match self {
            Self::Passive(name) => name,
            Self::Full(manager, name, media) => {
                if stream {
                    w.u16(2)?;
                    w.u32(media.encoder)?;
                    w.u32(media.decoder)?;
                    w.u32(media.network)?;
                    name
                } else {
                    manager
                }
            }
        };
        if name.is_empty() || name.len() >= 20 || name.contains(&0) {
            return Err(Error::Field);
        }
        w.bytes(name)?;
        w.zero(20 - name.len())
    }
}
/// Frame reference offsets in microseconds, all below 20000.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Use hardware frame reference.
    pub hard: bool,
    /// TX delivery.
    pub encoder: u16,
    /// RX packet request.
    pub request: u16,
    /// RX delivery deadline.
    pub deadline: u16,
}

impl Timing {
    /// Unsynchronized CVD voice-over-IP timing.
    pub const LINUX: Self = Self {
        hard: false,
        encoder: 8000,
        request: 3300,
        deadline: 8300,
    };
    pub(super) fn write(self, w: &mut Writer<'_>) -> Result<()> {
        w.u16(u16::from(self.hard))?;
        for t in [self.encoder, self.request, self.deadline] {
            if t >= 20_000 {
                return Err(Error::Field);
            }
            w.u16(t)?;
        }
        Ok(())
    }
}
/// Encoder rate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rate {
    /// AMR mode index 0 through 7.
    Amr(u8),
    /// AMR-WB mode index 0 through 8.
    Wideband(u8),
    /// CDMA minimum and maximum rate, blank (0) through full (4).
    Cdma(u16, u16),
}

impl Rate {
    pub(super) fn write(self, w: &mut Writer<'_>) -> Result<()> {
        match self {
            Self::Amr(v @ 0..=7) | Self::Wideband(v @ 0..=8) => w.u32(u32::from(v)),
            Self::Cdma(min, max) if min <= max && max <= 4 => {
                w.u16(min)?;
                w.u16(max)
            }
            _ => Err(Error::Field),
        }
    }
}
/// In-call stream recording taps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Recording {
    /// Transmit only.
    Uplink,
    /// Receive only.
    Downlink,
    /// Mix both paths on this port.
    Mixed(u16),
    /// Separate channels on this port.
    Stereo(u16),
}

impl Recording {
    pub(super) fn write(self, w: &mut Writer<'_>) -> Result<()> {
        w.u32(if self == Self::Uplink {
            id::NO_TAP
        } else {
            id::STREAM_END
        })?;
        w.u32(if self == Self::Downlink {
            id::NO_TAP
        } else {
            id::STREAM_END
        })?;
        let (port, mode) = match self {
            Self::Uplink | Self::Downlink => (u16::MAX, 0),
            Self::Mixed(port) => (port, id::MIXING),
            Self::Stereo(port) => (port, id::STEREO),
        };
        w.u16(port)?;
        w.u32(mode)
    }
}
/// A single in-band encoded or decoded frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame<'a> {
    /// Vocoder ID.
    pub media: u32,
    /// Compressed payload, possibly empty.
    pub bytes: &'a [u8],
}

impl<'a> Frame<'a> {
    /// Maximum in-band vocoder bytes in VSS.
    pub const MAX: usize = 642;
    /// Check payload size and expose the complete frame.
    pub fn parse(data: &'a [u8]) -> Result<Self> {
        if data.len() > 4 + Self::MAX {
            return Err(Error::Length);
        }
        let media = get32(data, 0)?;
        Ok(Self {
            media,
            bytes: &data[4..],
        })
    }
    pub(super) fn write(self, w: &mut Writer<'_>) -> Result<()> {
        if self.bytes.len() > Self::MAX {
            return Err(Error::Length);
        }
        w.u32(self.media)?;
        w.bytes(self.bytes)
    }
}
/// One frame in an out-of-band shared buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Packet<'a> {
    /// Timestamp word supplied by the producer.
    pub timestamp: u32,
    /// Media and payload.
    pub frame: Frame<'a>,
}

impl<'a> Packet<'a> {
    /// Twelve-byte timestamp, media and byte count prefix.
    pub const HEADER: usize = 12;
    /// Consume exactly the declared byte count. Ignore unused capacity.
    pub fn parse(data: &'a [u8]) -> Result<Self> {
        let timestamp = get32(data, 0)?;
        let media = get32(data, 4)?;
        let size = get32(data, 8)? as usize;
        let bytes = data[Self::HEADER..].get(..size).ok_or(Error::Length)?;
        Ok(Self {
            timestamp,
            frame: Frame { media, bytes },
        })
    }
    /// Encode the header and payload. Returns the occupied size.
    pub fn write(self, dst: &mut [u8]) -> Result<usize> {
        let mut w = Writer::new(dst);
        w.u32(self.timestamp)?;
        w.u32(self.frame.media)?;
        w.u32(length32(self.frame.bytes.len())?)?;
        w.bytes(self.frame.bytes)?;
        Ok(w.len())
    }
}
