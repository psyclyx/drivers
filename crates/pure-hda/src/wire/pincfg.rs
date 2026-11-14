//! The pin default configuration (HDA 1.0a §7.3.3.31; Linux `AC_DEFCFG_*`,
//! `get_defcfg_*()` in `hda_local.h`, `snd_hda_get_input_pin_attr()`).
//!
//! The BIOS programs one 32-bit word per pin complex describing the jack
//! behind it. The generic parser turns these into the output/input
//! configuration of the codec.

use pure_hw::bitfield;

bitfield! {
    /// Configuration Default (`GET_CONFIG_DEFAULT` response).
    pub struct PinConfig(u32) {
        /// Sequence within the association (`AC_DEFCFG_SEQUENCE`).
        SEQUENCE: [0..4],
        /// Default association: pins with the same non-zero value form one
        /// multi-channel group (`AC_DEFCFG_DEF_ASSOC`).
        DEF_ASSOC: [4..8],
        /// Misc bits; bit 0 is "jack detect override" (`AC_DEFCFG_MISC_NO_PRESENCE`).
        MISC: [8..12],
        /// Jack color (`AC_DEFCFG_COLOR`).
        COLOR: [12..16],
        /// Connection type (`AC_DEFCFG_CONN_TYPE`).
        CONN_TYPE: [16..20],
        /// Default device (`AC_DEFCFG_DEVICE`).
        DEVICE: [20..24],
        /// Location: bits 3..0 fine, 5..4 gross (`AC_DEFCFG_LOCATION`).
        LOCATION: [24..30],
        /// Port connectivity (`AC_DEFCFG_PORT_CONN`).
        PORT_CONN: [30..32],
    }
}

/// Default device types (`AC_JACK_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum JackDevice {
    /// Line out.
    LineOut = 0,
    /// Speaker.
    Speaker = 1,
    /// Headphone out.
    HpOut = 2,
    /// CD.
    Cd = 3,
    /// S/PDIF out.
    SpdifOut = 4,
    /// Other digital out.
    DigOtherOut = 5,
    /// Modem line side.
    ModemLineSide = 6,
    /// Modem handset side.
    ModemHandSide = 7,
    /// Line in.
    LineIn = 8,
    /// AUX.
    Aux = 9,
    /// Microphone in.
    MicIn = 10,
    /// Telephony.
    Telephony = 11,
    /// S/PDIF in.
    SpdifIn = 12,
    /// Other digital in.
    DigOtherIn = 13,
    /// Reserved (14).
    Reserved = 14,
    /// Other.
    Other = 15,
}

impl JackDevice {
    /// From the 4-bit code.
    #[inline]
    #[must_use]
    pub const fn from_code(c: u8) -> Self {
        match c & 0xf {
            0 => Self::LineOut,
            1 => Self::Speaker,
            2 => Self::HpOut,
            3 => Self::Cd,
            4 => Self::SpdifOut,
            5 => Self::DigOtherOut,
            6 => Self::ModemLineSide,
            7 => Self::ModemHandSide,
            8 => Self::LineIn,
            9 => Self::Aux,
            10 => Self::MicIn,
            11 => Self::Telephony,
            12 => Self::SpdifIn,
            13 => Self::DigOtherIn,
            14 => Self::Reserved,
            _ => Self::Other,
        }
    }
    /// Is this an output device (`check_pincap_validity` tests `PINCAP_OUT`
    /// for these, `PINCAP_IN` for everything else)?
    #[inline]
    #[must_use]
    pub const fn is_output(self) -> bool {
        matches!(
            self,
            Self::LineOut | Self::Speaker | Self::HpOut | Self::SpdifOut | Self::DigOtherOut
        )
    }
}

/// Connection types (`AC_JACK_CONN_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum JackConnType {
    /// Unknown.
    Unknown = 0,
    /// 1/8" stereo/mono.
    Jack1_8 = 1,
    /// 1/4" stereo/mono.
    Jack1_4 = 2,
    /// ATAPI internal.
    Atapi = 3,
    /// RCA.
    Rca = 4,
    /// Optical.
    Optical = 5,
    /// Other digital.
    OtherDigital = 6,
    /// Other analog.
    OtherAnalog = 7,
    /// Multichannel analog (DIN).
    Din = 8,
    /// XLR.
    Xlr = 9,
    /// RJ-11.
    Rj11 = 10,
    /// Combination.
    Comb = 11,
    /// Other (and the reserved 12..14).
    Other = 15,
}

impl JackConnType {
    /// From the 4-bit code.
    #[inline]
    #[must_use]
    pub const fn from_code(c: u8) -> Self {
        match c & 0xf {
            0 => Self::Unknown,
            1 => Self::Jack1_8,
            2 => Self::Jack1_4,
            3 => Self::Atapi,
            4 => Self::Rca,
            5 => Self::Optical,
            6 => Self::OtherDigital,
            7 => Self::OtherAnalog,
            8 => Self::Din,
            9 => Self::Xlr,
            10 => Self::Rj11,
            11 => Self::Comb,
            _ => Self::Other,
        }
    }
}

/// Jack colors (`AC_JACK_COLOR_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum JackColor {
    /// Unknown.
    Unknown = 0,
    /// Black.
    Black = 1,
    /// Grey.
    Grey = 2,
    /// Blue.
    Blue = 3,
    /// Green.
    Green = 4,
    /// Red.
    Red = 5,
    /// Orange.
    Orange = 6,
    /// Yellow.
    Yellow = 7,
    /// Purple.
    Purple = 8,
    /// Pink.
    Pink = 9,
    /// Reserved (10..13).
    Reserved = 10,
    /// White.
    White = 14,
    /// Other.
    Other = 15,
}

impl JackColor {
    /// From the 4-bit code.
    #[inline]
    #[must_use]
    pub const fn from_code(c: u8) -> Self {
        match c & 0xf {
            0 => Self::Unknown,
            1 => Self::Black,
            2 => Self::Grey,
            3 => Self::Blue,
            4 => Self::Green,
            5 => Self::Red,
            6 => Self::Orange,
            7 => Self::Yellow,
            8 => Self::Purple,
            9 => Self::Pink,
            14 => Self::White,
            15 => Self::Other,
            _ => Self::Reserved,
        }
    }
}

/// Port connectivity (`AC_JACK_PORT_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PortConnectivity {
    /// A jack (`AC_JACK_PORT_COMPLEX`).
    Complex = 0,
    /// Nothing connected (`AC_JACK_PORT_NONE`).
    None = 1,
    /// A fixed-function device such as an internal speaker (`AC_JACK_PORT_FIXED`).
    Fixed = 2,
    /// Both a jack and a fixed device (`AC_JACK_PORT_BOTH`).
    Both = 3,
}

/// Location, gross part (`AC_JACK_LOC_EXTERNAL..OTHER`, bits 5..4 of the field).
pub mod location {
    /// External on the primary chassis.
    pub const EXTERNAL: u8 = 0x00;
    /// Internal.
    pub const INTERNAL: u8 = 0x10;
    /// Separate chassis (dock).
    pub const SEPARATE: u8 = 0x20;
    /// Other.
    pub const OTHER: u8 = 0x30;
    /// Fine locations (`AC_JACK_LOC_*`).
    pub const NONE: u8 = 0;
    /// Rear.
    pub const REAR: u8 = 1;
    /// Front.
    pub const FRONT: u8 = 2;
    /// Left.
    pub const LEFT: u8 = 3;
    /// Right.
    pub const RIGHT: u8 = 4;
    /// Top.
    pub const TOP: u8 = 5;
    /// Bottom.
    pub const BOTTOM: u8 = 6;
    /// Rear panel (external special).
    pub const REAR_PANEL: u8 = 0x07;
    /// Drive bay.
    pub const DRIVE_BAY: u8 = 0x08;
    /// Riser (internal special).
    pub const RISER: u8 = 0x17;
    /// HDMI (internal special) — selects `HDA_PCM_TYPE_HDMI` for digital pins.
    pub const HDMI: u8 = 0x18;
    /// ATAPI.
    pub const ATAPI: u8 = 0x19;
    /// Mobile in.
    pub const MOBILE_IN: u8 = 0x37;
    /// Mobile out.
    pub const MOBILE_OUT: u8 = 0x38;
}

/// `snd_hda_get_input_pin_attr`: where an input jack is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum InputPinAttr {
    /// Pin not connected.
    Unused,
    /// Internal mic / line-in.
    Internal,
    /// Docking station.
    Dock,
    /// A jack somewhere unspecified.
    Normal,
    /// Rear jack.
    Rear,
    /// Front jack.
    Front,
}

impl PinConfig {
    /// `get_defcfg_sequence`.
    #[inline]
    #[must_use]
    pub const fn sequence(self) -> u8 {
        (self.0 & 0xf) as u8
    }
    /// `get_defcfg_association`.
    #[inline]
    #[must_use]
    pub const fn association(self) -> u8 {
        ((self.0 >> 4) & 0xf) as u8
    }
    /// `get_defcfg_misc`.
    #[inline]
    #[must_use]
    pub const fn misc(self) -> u8 {
        ((self.0 >> 8) & 0xf) as u8
    }
    /// Jack detect override (`AC_DEFCFG_MISC_NO_PRESENCE`): presence detect
    /// is not to be trusted.
    #[inline]
    #[must_use]
    pub const fn no_presence(self) -> bool {
        self.misc() & 1 != 0
    }
    /// `get_defcfg_connect`.
    #[inline]
    #[must_use]
    pub const fn connectivity(self) -> PortConnectivity {
        match (self.0 >> 30) & 3 {
            0 => PortConnectivity::Complex,
            1 => PortConnectivity::None,
            2 => PortConnectivity::Fixed,
            _ => PortConnectivity::Both,
        }
    }
    /// `get_defcfg_location`: the 6-bit field (gross in bits 5..4, fine in 3..0).
    #[inline]
    #[must_use]
    pub const fn location(self) -> u8 {
        ((self.0 >> 24) & 0x3f) as u8
    }
    /// `get_defcfg_device`.
    #[inline]
    #[must_use]
    pub const fn device(self) -> JackDevice {
        JackDevice::from_code(((self.0 >> 20) & 0xf) as u8)
    }
    /// The connection type.
    #[inline]
    #[must_use]
    pub const fn conn_type(self) -> JackConnType {
        JackConnType::from_code(((self.0 >> 16) & 0xf) as u8)
    }
    /// The color.
    #[inline]
    #[must_use]
    pub const fn color(self) -> JackColor {
        JackColor::from_code(((self.0 >> 12) & 0xf) as u8)
    }
    /// `snd_hda_get_input_pin_attr`.
    #[must_use]
    pub const fn input_pin_attr(self) -> InputPinAttr {
        let loc = self.location();
        match self.connectivity() {
            PortConnectivity::None => return InputPinAttr::Unused,
            // "Windows may claim the internal mic to be BOTH, too"
            PortConnectivity::Fixed | PortConnectivity::Both => return InputPinAttr::Internal,
            PortConnectivity::Complex => {}
        }
        if loc & 0x30 == location::INTERNAL {
            return InputPinAttr::Internal;
        }
        if loc & 0x30 == location::SEPARATE {
            return InputPinAttr::Dock;
        }
        if loc == location::REAR {
            return InputPinAttr::Rear;
        }
        if loc == location::FRONT {
            return InputPinAttr::Front;
        }
        InputPinAttr::Normal
    }
    /// Compose a configuration word (for fixup tables and models).
    #[inline]
    #[allow(clippy::too_many_arguments)]
    #[must_use]
    pub const fn compose(
        conn: PortConnectivity,
        location: u8,
        device: JackDevice,
        conn_type: JackConnType,
        color: JackColor,
        misc: u8,
        assoc: u8,
        seq: u8,
    ) -> Self {
        Self(
            ((conn as u32) << 30)
                | (((location & 0x3f) as u32) << 24)
                | ((device as u32) << 20)
                | ((conn_type as u32) << 16)
                | ((color as u32) << 12)
                | (((misc & 0xf) as u32) << 8)
                | (((assoc & 0xf) as u32) << 4)
                | (seq & 0xf) as u32,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn qemu_and_realtek_configs() {
        // QEMU duplex line-out: COMPLEX, LINE_OUT, CONN_UNKNOWN, GREEN, 0x10
        let out = PinConfig(0x0000_4010);
        assert_eq!(out.connectivity(), PortConnectivity::Complex);
        assert_eq!(out.device(), JackDevice::LineOut);
        assert_eq!(out.color(), JackColor::Green);
        assert_eq!(out.association(), 1);
        assert_eq!(out.sequence(), 0);
        assert!(out.device().is_output());
        // QEMU line-in: LINE_IN, RED, 0x20
        let inp = PinConfig(0x0080_5020);
        assert_eq!(inp.device(), JackDevice::LineIn);
        assert_eq!(inp.color(), JackColor::Red);
        assert_eq!(inp.association(), 2);
        assert_eq!(inp.input_pin_attr(), InputPinAttr::Normal);
        // Realtek ALC269 "Acer AC700" fixup pins.
        let int_mic = PinConfig(0x99a3_092f);
        assert_eq!(int_mic.device(), JackDevice::MicIn);
        assert_eq!(int_mic.connectivity(), PortConnectivity::Fixed);
        assert!(int_mic.no_presence());
        assert_eq!(int_mic.input_pin_attr(), InputPinAttr::Internal);
        let spk = PinConfig(0x9913_0110);
        assert_eq!(spk.device(), JackDevice::Speaker);
        assert_eq!(spk.location() & 0x30, location::INTERNAL);
        let mic = PinConfig(0x03a1_1c20);
        assert_eq!(mic.device(), JackDevice::MicIn);
        assert_eq!(mic.conn_type(), JackConnType::Jack1_8);
        assert_eq!(mic.color(), JackColor::Black);
        assert_eq!(mic.input_pin_attr(), InputPinAttr::Normal);
        let hp = PinConfig(0x0321_101f);
        assert_eq!(hp.device(), JackDevice::HpOut);
        assert_eq!(hp.sequence(), 0xf);
        assert_eq!(hp.location(), location::LEFT);
        assert_eq!(
            PinConfig(0x4000_0000).connectivity(),
            PortConnectivity::None
        );
        assert_eq!(
            PinConfig(0x4000_0000).input_pin_attr(),
            InputPinAttr::Unused
        );
        assert_eq!(PinConfig(0x0100_0000).input_pin_attr(), InputPinAttr::Rear);
        assert_eq!(PinConfig(0x0200_0000).input_pin_attr(), InputPinAttr::Front);
        assert_eq!(PinConfig(0x2000_0000).input_pin_attr(), InputPinAttr::Dock);
        assert_eq!(
            PinConfig::compose(
                PortConnectivity::Complex,
                0,
                JackDevice::LineOut,
                JackConnType::Unknown,
                JackColor::Green,
                0,
                1,
                0
            ),
            out
        );
    }

    proptest! {
        #[test]
        fn compose_decomposes(conn in 0u8..4, loc in 0u8..64, dev in 0u8..16, ct in 0u8..16, col in 0u8..16, misc in 0u8..16, assoc in 0u8..16, seq in 0u8..16) {
            let c = match conn { 0 => PortConnectivity::Complex, 1 => PortConnectivity::None, 2 => PortConnectivity::Fixed, _ => PortConnectivity::Both };
            let p = PinConfig::compose(c, loc, JackDevice::from_code(dev), JackConnType::from_code(ct), JackColor::from_code(col), misc, assoc, seq);
            prop_assert_eq!(p.connectivity(), c);
            prop_assert_eq!(p.location(), loc);
            prop_assert_eq!(p.device(), JackDevice::from_code(dev));
            prop_assert_eq!(p.misc(), misc);
            prop_assert_eq!(p.association(), assoc);
            prop_assert_eq!(p.sequence(), seq);
            prop_assert_eq!(p.get(PinConfig::DEVICE), u32::from(JackDevice::from_code(dev) as u8));
        }
    }
}
