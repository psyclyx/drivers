//! DisplayPort Alt Mode VDOs carried by USB Power Delivery.
//! linux: `include/linux/usb/typec_dp.h`.
use crate::Lanes;
/// Standard DisplayPort SVID.
pub const SVID: u16 = 0xff01;
/// Structured VDM command for a DP Status update.
pub const STATUS_UPDATE: u8 = 16;
/// Structured VDM command for DP Configure.
pub const CONFIGURE: u8 = 17;

/// C through F are the assignments supported by a conventional
/// four-lane DP source or a source sharing a pair with USB 3.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Pin {
    /// Four DP lanes.
    C = 1 << 2,
    /// Two DP lanes and USB 3.
    D = 1 << 3,
    /// Four DP lanes using the alternate map.
    E = 1 << 4,
    /// Two DP lanes and USB 3 using the legacy alternate map.
    F = 1 << 5,
}
impl Pin {
    /// Decode a single pin-assignment bit.
    #[must_use]
    pub const fn parse(mask: u8) -> Option<Self> {
        match mask {
            4 => Some(Self::C),
            8 => Some(Self::D),
            16 => Some(Self::E),
            32 => Some(Self::F),
            _ => None,
        }
    }
    /// Maximum lanes physically allocated to DP.
    #[must_use]
    pub const fn lanes(self) -> Lanes {
        match self {
            Self::C | Self::E => Lanes::Four,
            Self::D | Self::F => Lanes::Two,
        }
    }
    /// Configure the UFP_U as a DP sink using legacy signalling up to HBR3.
    #[must_use]
    pub const fn configure_sink(self) -> u32 {
        2 | (1 << 2) | ((self as u32) << 8)
    }
}

/// Discover Modes VDO.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capability(pub u32);
impl Capability {
    /// Pin assignments usable when this partner is a DP sink. The
    /// assignment bytes swap roles for a plug.
    #[must_use]
    pub const fn sink_pins(self) -> u8 {
        if self.0 & 5 != 5 {
            return 0;
        }
        let [_, dfp, ufp, _] = self.0.to_le_bytes();
        let pins = if self.0 & 64 != 0 { ufp } else { dfp };
        pins & 0x3c
    }
    /// HBR3-capable DFP_D assignments, accounting for a plug's reversed
    /// assignment fields. Only accept signalling compatible with
    /// [`Pin::configure_sink`].
    #[must_use]
    pub const fn source_pins(self) -> u8 {
        if self.0 & 6 != 6 {
            return 0;
        }
        let [_, dfp, ufp, _] = self.0.to_le_bytes();
        let pins = if self.0 & 64 != 0 { dfp } else { ufp };
        pins & 0x3c
    }
    /// Supported pins through an active cable toward a DP sink.
    /// linux: dp_altmode_configure uses the cable's UFP_D byte directly.
    #[must_use]
    pub const fn cable_pins(self) -> u8 {
        if self.0 & 4 == 0 {
            return 0;
        }
        (self.0 >> 16) as u8 & 0x3c
    }
    /// Select the first advertised common pin in the caller's preference
    /// order. Omit legacy assignments from the slice to disallow them.
    #[must_use]
    pub fn select(self, preference: &[Pin]) -> Option<Pin> {
        let pins = self.sink_pins();
        preference.iter().copied().find(|&p| p as u8 & pins != 0)
    }
}

/// DP Status or Attention VDO.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Attention(pub u32);
impl Attention {
    /// UFP_D attached.
    #[must_use]
    pub const fn sink(self) -> bool {
        self.0 & 2 != 0
    }
    /// The partner requests a lower power mode.
    #[must_use]
    pub const fn low_power(self) -> bool {
        self.0 & 4 != 0
    }
    /// The partner reports its local DP function enabled.
    #[must_use]
    pub const fn enabled(self) -> bool {
        self.0 & 8 != 0
    }
    /// The partner prefers simultaneous USB and DP operation.
    #[must_use]
    pub const fn multifunction(self) -> bool {
        self.0 & 16 != 0
    }
    /// The partner requests a return to USB.
    #[must_use]
    pub const fn usb(self) -> bool {
        self.0 & 32 != 0
    }
    /// The partner requests exit from DP mode.
    #[must_use]
    pub const fn exit(self) -> bool {
        self.0 & 64 != 0
    }
    /// Hot plug detect level.
    #[must_use]
    pub const fn hpd(self) -> bool {
        self.0 & 128 != 0
    }
    /// An interrupt pulse is valid while HPD remains asserted.
    #[must_use]
    pub const fn irq(self) -> bool {
        self.hpd() && self.0 & 256 != 0
    }
}
