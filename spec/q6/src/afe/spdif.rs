//! S/PDIF v2 interface, IEC 60958 channel status and format notices.
//! linux: msm-dai-q6-v2.c msm_dai_q6_spdif_hw_params and
//! q6afe.c afe_spdif_port_start, afe_send_spdif_ch_status_cfg.
use super::{Data, Interface, Kind, Media, Port};
use crate::{
    Command, Direction, Encoded, Error, Layout, Result,
    wire::{Writer, get16, get32},
};

/// Combined interface and status parameter.
pub const CONFIG: u32 = 0x0001_0244;
/// IEC 60958 channel status.
pub const CHANNEL_STATUS: u32 = 0x0001_0245;
/// Deprecated S/PDIF clock parameter, also used by downstream status commands.
pub const CLOCK: u32 = 0x0001_0246;

/// Receiver mux.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Input {
    /// Optical input.
    Optical = 0,
    /// External audio return channel.
    ExternalArc = 1,
    /// Coaxial input.
    Coaxial = 2,
    /// Video audio return channel.
    VideoArc = 3,
}

/// IEC 60958 channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Channel {
    /// Channel A.
    A = 1,
    /// Channel B.
    B = 2,
}

/// Status parameter variant. Select the one understood by the firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Dialect {
    /// Channel-status parameter with minor version one.
    Standard,
    /// Clock parameter number with minor version zero as sent by q6afe.c.
    Downstream,
}

impl Dialect {
    /// Parameter used for a separate channel-status update.
    pub const fn parameter(self) -> u32 {
        match self {
            Self::Standard => CHANNEL_STATUS,
            Self::Downstream => CLOCK,
        }
    }
}
/// IEC 60958 data for one 192-frame block in wire byte order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Channel to update.
    pub channel: Channel,
    /// Status bits.
    pub bits: [u8; 24],
    /// One for every bit to update.
    pub mask: [u8; 24],
    /// Command encoding.
    pub dialect: Dialect,
}

impl Status {
    /// Downstream mixer control for channel A. Only bit 2 of byte zero
    /// is selected. The remaining bytes are carried unmodified.
    pub const fn linux(bits: [u8; 24]) -> Self {
        let mut mask = [0; 24];
        mask[0] = 4;
        Self {
            channel: Channel::A,
            bits,
            mask,
            dialect: Dialect::Downstream,
        }
    }
    fn write(&self, w: &mut Writer<'_>) -> Result<()> {
        w.u32(u32::from(self.dialect == Dialect::Standard))?;
        w.u32(self.channel as u32)?;
        w.bytes(&self.bits)?;
        w.bytes(&self.mask)
    }
}
/// Hardware port direction and configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode<'a> {
    /// Playback with explicit channel status.
    Output(&'a Status),
    /// Capture from a selected source.
    Input(Input),
}

impl Mode<'_> {
    /// Flow relative to the application processor.
    pub const fn direction(self) -> Direction {
        match self {
            Self::Output(_) => Direction::Playback,
            Self::Input(_) => Direction::Capture,
        }
    }
}

pub(super) const fn rate(n: u32) -> bool {
    matches!(
        n,
        32_000 | 44_100 | 48_000 | 88_200 | 96_000 | 176_400 | 192_000
    )
}
pub(super) fn validate(media: Media, source: u32) -> Result<()> {
    if !(rate(media.rate) || media.rate == 22_050)
        || !matches!(media.bits, 16 | 24)
        || !(1..=2).contains(&media.channels)
        || source > 3
    {
        return Err(Error::Format);
    }
    match media.data {
        Data::Pcm => Ok(()),
        Data::NonLinear if media.channels == 2 => Ok(()),
        _ => Err(Error::Format),
    }
}

/// Downstream combined 76-byte S/PDIF port parameter. A playback port also requires [`Update`] before starting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Setup<'a> {
    /// Physical S/PDIF endpoint.
    pub port: Port,
    /// Negotiated parameter header.
    pub layout: Layout,
    /// DAI sample format.
    pub media: Media,
    /// Direction-specific settings.
    pub mode: Mode<'a>,
}

impl Setup<'_> {
    /// LPASS core and optional output NPL votes. Supply the hardware
    /// receiver core frequency for capture and None for playback. The
    /// output votes follow the biphase clock. linux: msm_spdif_set_clk.
    pub fn clocks(&self, receiver_hz: Option<u32>) -> Result<(super::Clock, Option<super::Clock>)> {
        let biphase = self.clock()?;
        let block = u32::from((self.port.id() - 0x5000) / 2);
        match (self.mode, receiver_hz) {
            (Mode::Output(_), None) => Ok((
                super::Clock::internal(0x500 + block, biphase),
                Some(super::Clock::internal(0x504 + block, biphase)),
            )),
            (Mode::Input(_), Some(hz)) if hz > 0 => {
                Ok((super::Clock::internal(0x502 + block, hz), None))
            }
            _ => Err(Error::Field),
        }
    }

    /// Biphase clock rate in hertz, including both 32-bit subframes.
    pub fn clock(&self) -> Result<u32> {
        if self.port.kind() != Kind::Spdif || self.port.direction() != self.mode.direction() {
            return Err(Error::Port);
        }
        if !rate(self.media.rate) {
            return Err(Error::Format);
        }
        validate(self.media, 0)?;
        Ok(self.media.rate * 128)
    }
}
impl Command for Setup<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        self.clock()?;
        let source = match self.mode {
            Mode::Input(s) => s as u32,
            Mode::Output(_) => 0,
        };
        self.port.one(self.layout, dst, CONFIG, |w| {
            Interface::Spdif(source).write(self.media, w)?;
            match self.mode {
                Mode::Output(status) => status.write(w),
                Mode::Input(_) => w.zero(56),
            }
        })
    }
}

/// Separate channel-status update at setup or during playback.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Update<'a> {
    /// Playback endpoint.
    pub port: Port,
    /// Negotiated parameter header.
    pub layout: Layout,
    /// Status and bit mask.
    pub status: &'a Status,
}

impl Command for Update<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        if self.port.kind() != Kind::Spdif || self.port.direction() != Direction::Playback {
            return Err(Error::Port);
        }
        self.port
            .one(self.layout, dst, self.status.dialect.parameter(), |w| {
                self.status.write(w)
            })
    }
}
/// Detected receiver state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum State {
    /// No signal.
    Absent = 0,
    /// Audio present.
    Active = 1,
    /// End of stream.
    End = 2,
}

/// Detected S/PDIF signal in an AFE module event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Signal {
    /// Receiver status.
    pub state: State,
    /// Detected sample rate in hertz.
    pub rate: u32,
    /// PCM or non-linear data.
    pub data: Data,
    /// First six IEC 60958 channel-status bytes.
    pub status: [u8; 6],
}

impl Signal {
    /// Pre-emphasis code in the consumer-status header.
    pub const fn pre_emphasis(self) -> u8 {
        (self.status[0] >> 3) & 7
    }
    pub(super) fn parse(b: &[u8]) -> Result<Self> {
        if b.len() != 20 {
            return Err(Error::Length);
        }
        if get32(b, 0)? != 1 {
            return Err(Error::Version);
        }
        let state = match get32(b, 4)? {
            0 => State::Absent,
            1 => State::Active,
            2 => State::End,
            _ => return Err(Error::Field),
        };
        let hz = get32(b, 8)?;
        if !rate(hz) && (hz != 0 || state == State::Active) {
            return Err(Error::Format);
        }
        let data = match get16(b, 12)? {
            0 => Data::Pcm,
            1 => Data::NonLinear,
            _ => return Err(Error::Format),
        };
        let mut status = [0; 6];
        status.copy_from_slice(&b[14..]);
        Ok(Self {
            state,
            rate: hz,
            data,
            status,
        })
    }
}
