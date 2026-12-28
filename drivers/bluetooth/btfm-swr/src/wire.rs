//! Radio identities, data ports, formats and link rates.
//!
//! linux: btfm_swr_slave.{c,h} and btfm_swr_hw_interface.c.
use crate::{Invalid, Result, Unsupported};
use soundwire::{Direction, Id, Port};

/// Port layout generation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Variant {
    /// SoC family 0x4020, with FM.
    Evros,
    /// SoC families 0x4021, 0x4026 and 0x4029.
    Ganges,
}
impl Variant {
    /// Layout for a SoC ID read over HCI. Unlisted IDs return none. The
    /// vendor driver takes them for Ganges. linux: btfm_get_bt_soc_index.
    #[must_use]
    pub const fn for_soc(soc: u32) -> Option<Self> {
        match soc {
            0x4020_0100..=0x4020_0105 | 0x4020_0200 => Some(Self::Evros),
            0x4021_0100 | 0x4021_0200 | 0x4026_2100 | 0x4029_2100 => Some(Self::Ganges),
            _ => None,
        }
    }
    /// Enumeration address as the device tree and the vendor driver write
    /// it, lowest device register first. linux: EVROS_EA, GANGES_EA.
    #[must_use]
    pub const fn address(self) -> u64 {
        match self {
            Self::Evros => 0x01_0817_0220,
            Self::Ganges => 0x02_0817_0220,
        }
    }
    /// The same address decoded.
    #[must_use]
    pub const fn id(self) -> Id {
        let r = self.address().to_le_bytes();
        Id::decode([r[0], r[1], r[2], r[3], r[4], r[5]])
    }
    /// Data port behind one interface. linux: slave_port.
    #[must_use]
    pub const fn port(self, dai: Dai) -> Option<Port> {
        let n = match (self, dai) {
            (_, Dai::Playback) => 1,
            (_, Dai::Playback2) => 2,
            (Self::Evros, Dai::Capture) => 3,
            (Self::Evros, Dai::Capture2) | (Self::Ganges, Dai::Capture) => 4,
            (Self::Evros, Dai::Fm) | (Self::Ganges, Dai::Capture2) => 5,
            (Self::Ganges, Dai::Fm) => return None,
        };
        Port::new(n)
    }
}

/// Audio interfaces of the radio.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Dai {
    /// FM radio. linux: FMAUDIO_TX.
    Fm = 0,
    /// Voice uplink. linux: BTAUDIO_TX.
    Capture = 1,
    /// Voice downlink or music. linux: BTAUDIO_RX.
    Playback = 2,
    /// Second playback port. linux: BTAUDIO_RX2.
    Playback2 = 3,
    /// Second capture port. linux: BTAUDIO_TX2.
    Capture2 = 4,
}
impl Dai {
    /// All interfaces in index order.
    pub const ALL: [Self; 5] = [
        Self::Fm,
        Self::Capture,
        Self::Playback,
        Self::Playback2,
        Self::Capture2,
    ];
    /// Position in [`Self::ALL`].
    #[must_use]
    pub const fn index(self) -> usize {
        self as usize
    }
    /// Direction seen from the SoC.
    #[must_use]
    pub const fn direction(self) -> Direction {
        match self {
            Self::Playback | Self::Playback2 => Direction::Playback,
            Self::Fm | Self::Capture | Self::Capture2 => Direction::Capture,
        }
    }
    /// Key into the manager's channel map, the port type of the device
    /// tree property `qcom,swr-port-mapping`.
    /// linux: BT_AUDIO_RX1 through FM_AUDIO_TX1.
    #[must_use]
    pub const fn target(self) -> u8 {
        match self {
            Self::Playback => 0x65,
            Self::Capture => 0x66,
            Self::Playback2 => 0x67,
            Self::Capture2 => 0x68,
            Self::Fm => 0x6b,
        }
    }
    /// Index of the DSP interface. linux: btfm_swr_dai_get_configs.
    #[must_use]
    pub const fn interface(self) -> u8 {
        match self {
            Self::Playback2 | Self::Capture2 => 2,
            Self::Fm | Self::Capture | Self::Playback => 1,
        }
    }
}

/// Compressed formats that change the rate on the link.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Codec {
    /// Everything else. The link runs at the stream rate.
    Plain,
    /// LDAC, aptX Adaptive and LHDC.
    Double,
    /// LC3, LC3 voice, aptX Adaptive speech, aptX Adaptive R4 and RVP.
    Fixed96,
    /// aptX Adaptive QLEA.
    Fixed192,
}
impl Codec {
    /// Rate on the link for a stream rate.
    /// linux: btfm_get_sampling_rate.
    #[must_use]
    pub const fn link_rate(self, hz: u32) -> u32 {
        match (self, hz) {
            (Self::Double, 44_100 | 48_000) => hz * 2,
            (Self::Plain | Self::Double, _) => hz,
            (Self::Fixed96, _) => 96_000,
            (Self::Fixed192, _) => 192_000,
        }
    }
}

/// Format of one stream. Samples have 16 bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Params {
    /// Stream rate before the codec rule.
    pub hz: u32,
    /// Channels on the port.
    pub channels: u8,
    /// Codec rule.
    pub codec: Codec,
}
impl Params {
    /// Check against the interface. FM carries one or two channels at
    /// 48 kHz, Bluetooth one channel at 8 to 192 kHz.
    /// linux: btfmswr_dai_driver.
    pub const fn check(self, dai: Dai) -> Result<()> {
        let ok = match dai {
            Dai::Fm => {
                self.hz == 48_000
                    && matches!(self.channels, 1 | 2)
                    && matches!(self.codec, Codec::Plain)
            }
            _ => {
                self.channels == 1
                    && matches!(
                        self.hz,
                        8_000
                            | 11_025
                            | 16_000
                            | 22_050
                            | 32_000
                            | 44_100
                            | 48_000
                            | 64_000
                            | 88_200
                            | 96_000
                            | 176_400
                            | 192_000
                    )
            }
        };
        if ok {
            Ok(())
        } else {
            Err(crate::Error::Invalid(Invalid::Format))
        }
    }
    /// Channel mask on the port. linux: ONE_CHANNEL_MASK,
    /// TWO_CHANNEL_MASK.
    #[must_use]
    pub const fn mask(self) -> u8 {
        if self.channels == 2 { 3 } else { 1 }
    }
}

/// Port of an interface, or the reason there is none.
pub(crate) fn port(variant: Variant, dai: Dai) -> Result<Port> {
    variant.port(dai).ok_or(Unsupported::Port.into())
}
