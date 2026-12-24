//! DAI constraints, fixed silicon port numbers and caller-provided
//! shared channels.
//!
//! linux: btfm_slim_codec.c btfmslim_dai and
//! btfm_slim.c btfm_slim_alloc_port, btfm_slim_enable_ch and
//! btfm_slim_is_sb_reset_needed.
use crate::{Invalid, Result};
use slimbus::{Data, Disconnect, Elemental, Flow, Format, Timing};

/// Ported generic device and interface device. Both are required.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Addresses {
    /// Function owning the stream ports.
    pub pgd: Elemental,
    /// Vendor register function.
    pub ifd: Elemental,
}
impl Addresses {
    pub(crate) fn validate(self) -> Result<()> {
        if self.pgd == self.ifd || self.pgd.0 == [0; 6] || self.ifd.0 == [0; 6] {
            return Err(Invalid::Address.into());
        }
        Ok(())
    }
}
/// Shared channel identifiers supplied by the host and also used
/// by the DSP audio front end.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channels {
    /// SCO/A2DP and split A2DP.
    pub rx: [u8; 2],
    /// SCO, FM first and FM second channels.
    pub tx: [u8; 3],
}
impl Channels {
    /// Require unique shared channels.
    pub fn validate(self) -> Result<()> {
        let channels = [self.rx[0], self.rx[1], self.tx[0], self.tx[1], self.tx[2]];
        for (i, &value) in channels.iter().enumerate() {
            if value < 128 || channels[..i].contains(&value) {
                return Err(Invalid::Channel.into());
            }
        }
        Ok(())
    }
    /// Channel list in sample order. FM always opens its stereo group.
    #[must_use]
    pub fn for_dai(&self, dai: Dai) -> &[u8] {
        match dai {
            Dai::FmTx => &self.tx[1..],
            Dai::ScoTx => &self.tx[..1],
            Dai::ScoA2dpRx => &self.rx[..1],
            Dai::SplitA2dpRx => &self.rx[1..],
        }
    }
}
/// Physical port numbers in the PGD.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Port {
    /// Bluetooth capture.
    ScoTx = 0,
    /// FM channel one before Cherokee 3.
    FmOne = 1,
    /// FM channel two before Cherokee 3.
    FmTwo = 2,
    /// Cherokee 3 second FM channel.
    CherokeeTwo = 4,
    /// Cherokee 3 first FM channel.
    CherokeeOne = 5,
    /// SCO or A2DP playback.
    ScoRx = 16,
    /// Split A2DP playback.
    SplitRx = 17,
}
/// Silicon-dependent routing and timing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Variant {
    /// Original port assignment.
    Standard,
    /// Cherokee 3 FM ports 5 and 4.
    Cherokee3,
    /// Apache A2DP and feedback reopen delay.
    Apache,
}
impl Variant {
    /// Choose using the SoC ID returned by HCI version discovery.
    #[must_use]
    pub const fn for_soc(soc: u32) -> Self {
        match soc {
            0x4001_0310..=0x4001_4320 => Self::Cherokee3,
            0x4002_0120 | 0x4002_0130 | 0x4002_0140 | 0x4002_0150 => Self::Apache,
            _ => Self::Standard,
        }
    }
    /// Physical PGD ports, in the same order as [`Channels::for_dai`].
    #[must_use]
    pub const fn ports(self, dai: Dai) -> &'static [Port] {
        match (self, dai) {
            (Self::Cherokee3, Dai::FmTx) => &[Port::CherokeeOne, Port::CherokeeTwo],
            (_, Dai::FmTx) => &[Port::FmOne, Port::FmTwo],
            (_, Dai::ScoTx) => &[Port::ScoTx],
            (_, Dai::ScoA2dpRx) => &[Port::ScoRx],
            (_, Dai::SplitA2dpRx) => &[Port::SplitRx],
        }
    }
    pub(crate) fn delay(self, p: Params) -> bool {
        self == Self::Apache && (p.feedback || (p.dai.flow() == Flow::Sink && p.fractional()))
    }
}

/// Codec data interfaces in Linux DAI order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Dai {
    /// FM stereo capture.
    FmTx = 0,
    /// Bluetooth capture.
    ScoTx = 1,
    /// SCO / A2DP playback.
    ScoA2dpRx = 2,
    /// Split A2DP playback.
    SplitA2dpRx = 3,
}
impl Dai {
    /// Stable traversal order.
    pub const ALL: [Self; 4] = [Self::FmTx, Self::ScoTx, Self::ScoA2dpRx, Self::SplitA2dpRx];
    /// Relative to the peripheral port.
    #[must_use]
    pub const fn flow(self) -> Flow {
        match self {
            Self::FmTx | Self::ScoTx => Flow::Source,
            Self::ScoA2dpRx | Self::SplitA2dpRx => Flow::Sink,
        }
    }
    /// Linux codec sample-rate constraints.
    #[must_use]
    pub const fn supports(self, rate: u32) -> bool {
        match self {
            Self::FmTx | Self::SplitA2dpRx => rate == 48_000,
            Self::ScoTx | Self::ScoA2dpRx => {
                matches!(rate, 8000 | 16_000 | 44_100 | 48_000 | 88_200 | 96_000)
            }
        }
    }
}
/// One 16-bit channel, or two for FM.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Params {
    /// Data interface.
    pub dai: Dai,
    /// Sample rate in hertz.
    pub rate: u32,
    /// Use the 8 kHz SCO TX path for A2DP feedback.
    pub feedback: bool,
}
impl Params {
    /// Ordinary stream.
    #[must_use]
    pub const fn new(dai: Dai, rate: u32) -> Self {
        Self {
            dai,
            rate,
            feedback: false,
        }
    }
    /// A2DP feedback.
    pub const FEEDBACK: Self = Self {
        dai: Dai::ScoTx,
        rate: 8000,
        feedback: true,
    };
    /// 44.1 or 88.2 kHz.
    #[must_use]
    pub const fn fractional(self) -> bool {
        matches!(self.rate, 44_100 | 88_200)
    }
    /// Build the SLIMbus format. The radio expects an undefined data
    /// field even for 16-bit PCM samples.
    pub fn format(self) -> Result<Format> {
        if !self.dai.supports(self.rate) || self.feedback && self != Self::FEEDBACK {
            return Err(Invalid::Format.into());
        }
        let timing = match (self.fractional(), self.dai.flow()) {
            (false, _) => Timing::Auto,
            (true, Flow::Sink) => Timing::Pushed,
            (true, Flow::Source) => Timing::Pulled,
        };
        Ok(Format {
            timing,
            data: Data::Undefined,
            ..Format::pcm(self.rate, 16)
        })
    }
    /// Fractional playback requires port disconnect before removal.
    #[must_use]
    pub fn disconnect(self) -> Disconnect {
        if self.fractional() && self.dai.flow() == Flow::Sink {
            Disconnect::First
        } else {
            Disconnect::Implied
        }
    }
}
