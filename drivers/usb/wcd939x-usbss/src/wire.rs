//! Cables, requested modes and the ordered register programs.
use crate::regs::{self as r, Reg};

/// How the plug sits in the connector.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Orientation {
    /// AUXP on SBU1.
    Cc1,
    /// AUXP on SBU2.
    Cc2,
}
impl Orientation {
    /// Position of the two AUX switches.
    #[must_use]
    pub const fn select(self) -> u8 {
        match self {
            Self::Cc1 => 0x40,
            Self::Cc2 => 0x80,
        }
    }
    /// What [`r::SWITCH_STATUS1`] reports once they are closed.
    #[must_use]
    pub const fn status(self) -> u8 {
        match self {
            Self::Cc1 => 0x48,
            Self::Cc2 => 0x84,
        }
    }
}

/// What is plugged in (`enum wcd_usbss_cable_types`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cable {
    /// USB data on D+/D-, with the equalizer.
    Usb,
    /// Proprietary charger on D+/D-.
    Charger,
    /// DisplayPort AUX on the SBU pins.
    Aux(Orientation),
    /// USB-C analog headset (`AATC`).
    Headset,
    /// 3.5 mm headset jack behind the switch (`HSJ`).
    Jack,
}

/// State requested through the shared cell by the charger firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Nothing attached: D+/D- open, switch in standby.
    Standby,
    /// Liquid detection: pulldowns off so that they do not disturb it.
    Lpd,
    /// USB: D+/D- closed, pulldowns on.
    Usb,
    /// Liquid detection with USB.
    LpdUsb,
    /// Continuous liquid detection: only the SBU pulldowns off.
    LpdContinuous,
}
impl Mode {
    /// Decode the low three bits of the `usb_mode` cell. Values 4 and 6
    /// have no meaning. linux: `wcd_usbss_sdam_handle_events_update`.
    #[must_use]
    pub const fn from_cell(cell: u8) -> Option<Self> {
        match cell & 7 {
            0 => Some(Self::Standby),
            1 => Some(Self::Lpd),
            2 => Some(Self::Usb),
            3 => Some(Self::LpdUsb),
            5 | 7 => Some(Self::LpdContinuous),
            _ => None,
        }
    }
}

/// Protection threshold on D+/D-.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Threshold {
    /// The recommended fuse settings.
    Recommended,
    /// 4.2 V (`oplus,wcd_usbss_ovp_config`).
    V4_2,
}

/// Headset power (`wcd_usbss_audio_config`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Power {
    /// Accessory detection and buttons.
    Detect,
    /// Playback. The vendor always chooses its high-fidelity mode.
    Playback,
}

/// One masked update. `force` writes even when nothing changes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Step {
    /// Register.
    pub reg: Reg,
    /// Bits to change.
    pub mask: u8,
    /// Their new value.
    pub value: u8,
    /// Write an unchanged value too.
    pub force: bool,
}
impl Step {
    /// The register after this step.
    #[must_use]
    pub const fn apply(self, old: u8) -> u8 {
        (old & !self.mask) | (self.value & self.mask)
    }
}
/// A masked update.
#[must_use]
pub const fn set(reg: Reg, mask: u8, value: u8) -> Step {
    Step {
        reg,
        mask,
        value,
        force: false,
    }
}
/// A whole register.
#[must_use]
pub const fn put(reg: Reg, value: u8) -> Step {
    set(reg, 0xff, value)
}
const STROBE: Step = Step {
    force: true,
    ..set(Reg::AudioFsmStart, 1, 1)
};

/// Protection, common mode and sequencer setup.
/// linux: `wcd_usbss_probe`, `wcd_usbss_update_reg_init`.
pub(crate) const SETUP: &[Step] = &[
    set(Reg::AuxpCtl, 0x07, 0x01),
    set(Reg::AuxpThresh, 0xe0, 0xe0),
    set(Reg::AuxmThresh, 0xe0, 0xe0),
    set(Reg::Mg1En, 0x0c, 0x0c),
    set(Reg::Mg2En, 0x0c, 0x0c),
    put(Reg::Mg1Bias, 0xcf),
    put(Reg::Mg2Bias, 0xcf),
    put(Reg::ExtSwCtrl1, 0),
    put(Reg::TapGndL, 0),
    put(Reg::TapGndR, 0),
    // Bit 2 and the manual sequencer mode.
    put(Reg::FunctionEnable, 0x05),
    set(Reg::DpDnMisc1, 0x09, 0x09),
    set(Reg::Mg1Misc, 0x24, 0x24),
    set(Reg::Mg2Misc, 0x24, 0x24),
    set(Reg::Equalizer1, r::EQ_EN, 0),
    put(Reg::CpldoCtl2, r::SENTINEL),
    put(Reg::DpBias, 0xcf),
    put(Reg::DnBias, 0xcf),
];
/// linux: `wcd_usbss_switch_update_defaults`.
pub(crate) const DEFAULTS: &[Step] = &[
    set(Reg::SwitchEnable, r::EN_HEADSET, 0),
    set(Reg::SwitchSelect1, 0x01, 0),
    set(Reg::SwitchSelect0, 0x03, 0),
    set(Reg::Mg1Bias, r::BOOST, r::BOOST),
    set(Reg::Mg2Bias, r::BOOST, r::BOOST),
    STROBE,
    set(Reg::SwitchSelect0, r::SEL_DATA, r::SEL_USB),
    set(Reg::SsCntl, r::MODE, 5),
    put(Reg::PmpEn, 0),
    put(Reg::ExtSwCtrl1, 0),
    put(Reg::ExtLinEn, 0),
    put(Reg::PmpClk, 0x10),
    put(Reg::SwLinCtrl1, 0),
    put(Reg::DcTrim2, 0),
    put(Reg::DcTrim3, 0),
];
/// Linearizer power common to both headset kinds.
pub(crate) const AUDIO_POWER: &[Step] = &[
    set(Reg::SsCntl, r::MODE, 1),
    put(Reg::PmpEn, 0x0f),
    put(Reg::ExtSwCtrl1, 0),
    put(Reg::ExtLinEn, 0xc4),
    put(Reg::SwLinCtrl1, 0x01),
    put(Reg::DcTrim2, 0x3c),
    put(Reg::DcTrim3, 0x0f),
];
/// linux: `WCD_USBSS_AATC` in `wcd_usbss_switch_update`, `coeff_init`.
pub(crate) const HEADSET: &[Step] = &[
    set(Reg::SwitchEnable, r::EN_ALL, 0),
    STROBE,
    // Left, right, sense on SBU2, microphone on SBU1.
    set(Reg::SwitchSelect0, 0x3f, 0x02),
    set(Reg::Mg2Bias, r::BOOST, 0),
    set(Reg::SwitchEnable, 0x06, 0x06),
    set(Reg::SwitchSelect1, 0x01, 0x01),
    set(Reg::SwitchEnable, 0x01, 0x01),
    set(Reg::SwitchEnable, r::EN_DATA, r::EN_DATA),
    put(Reg::DelayL, 0x02),
    put(Reg::DelayR, 0x02),
    put(Reg::DelayMic, 0x01),
    STROBE,
    put(Reg::AudCoefLK5, 0x39),
    put(Reg::AudCoefRK5, 0x39),
    put(Reg::GndCoefLK2, 0xe8),
    put(Reg::GndCoefLK4, 0x73),
    put(Reg::GndCoefRK2, 0xe8),
    put(Reg::GndCoefRK4, 0x73),
    put(Reg::RatioL, 0),
    put(Reg::RatioR, 0),
];
/// Restart the oscillator.
pub(crate) const RESTART: &[Step] = &[
    set(Reg::SsCntl, r::RCO_EN, 0),
    set(Reg::SsCntl, r::RCO_EN, r::RCO_EN),
];
/// linux: `WCD_USBSS_GND_MIC_SWAP_AATC`.
pub(crate) const HEADSET_SWAP: &[Step] = &[
    set(Reg::SsCntl, r::MODE, 1),
    put(Reg::PmpEn, 0x0f),
    set(Reg::SwitchEnable, 0x02, 0),
    set(Reg::Mg1Bias, r::BOOST, 0),
    set(Reg::SwitchSelect1, 0x01, 0),
    set(Reg::SwitchSelect0, 0x3f, 0x01),
    set(Reg::SwitchEnable, 0x02, 0x02),
];
/// linux: `WCD_USBSS_HSJ_CONNECT`.
pub(crate) const JACK: &[Step] = &[
    set(Reg::SwitchSelect0, 0x03, 0x01),
    set(Reg::SwitchSelect1, 0x01, 0),
    set(Reg::Mg1Bias, r::BOOST, 0),
    set(Reg::SwitchEnable, r::EN_HEADSET, r::EN_HEADSET),
];
/// linux: `WCD_USBSS_GND_MIC_SWAP_HSJ`.
pub(crate) const JACK_SWAP: &[Step] = &[
    set(Reg::SwitchEnable, r::EN_HEADSET, 0),
    set(Reg::SwitchSelect0, 0x03, 0x02),
    set(Reg::SwitchSelect1, 0x01, 0x01),
    set(Reg::SwitchEnable, r::EN_HEADSET, r::EN_HEADSET),
];
/// linux: `wcd_usbss_audio_config`, mode 1.
pub(crate) const DETECT: &[Step] = &[
    put(Reg::PmpEn, 0x0f),
    put(Reg::ExtLinEn, 0xc4),
    set(Reg::SsCntl, r::MODE, 1),
    put(Reg::PmpClk, 0x10),
];
/// linux: `wcd_usbss_audio_config`, mode 4.
pub(crate) const PLAYBACK: &[Step] = &[
    put(Reg::PmpClk, 0x10),
    set(Reg::SsCntl, r::MODE, 4),
    put(Reg::PmpEn, 0),
    put(Reg::ExtLinEn, 0),
];

/// Move D+/D- between the PHY and the charger with the switches open.
/// linux: `WCD_USBSS_CHARGER` in `wcd_usbss_switch_update`.
#[must_use]
pub const fn data_route(position: u8) -> [Step; 3] {
    [
        set(Reg::SwitchEnable, r::EN_DATA, 0),
        set(Reg::SwitchSelect0, r::SEL_DATA, position),
        set(Reg::SwitchEnable, r::EN_DATA, r::EN_DATA),
    ]
}
/// Route AUX with the switches open.
/// linux: `wcd_usbss_display_port_switch_update`.
#[must_use]
pub const fn aux_route(o: Orientation) -> [Step; 5] {
    [
        set(Reg::AuxpCtl, 0x07, 0x01),
        set(Reg::AuxpThresh, 0xe0, 0xe0),
        set(Reg::SwitchEnable, r::EN_AUX, 0),
        set(Reg::SwitchSelect0, r::SEL_AUX, o.select()),
        set(Reg::SwitchEnable, r::EN_AUX, r::EN_AUX),
    ]
}
/// Open AUX. The vendor clears the position first; opening the switches
/// first keeps AUXP and AUXM from meeting on SBU1.
pub(crate) const AUX_OFF: &[Step] = &[
    set(Reg::SwitchEnable, r::EN_AUX, 0),
    set(Reg::SwitchSelect0, r::SEL_AUX, 0),
];
/// Close or open D+/D-, with the equalizer for high speed.
/// linux: `wcd_usbss_dpdm_switch_update`.
#[must_use]
pub const fn data(on: bool, eq: bool) -> [Step; 2] {
    [
        set(
            Reg::SwitchEnable,
            r::EN_DATA,
            if on { r::EN_DATA } else { 0 },
        ),
        set(Reg::Equalizer1, r::EQ_EN, if eq { r::EQ_EN } else { 0 }),
    ]
}
/// D+/D- protection. linux: `wcd_usbss_probe`.
#[must_use]
pub const fn threshold(t: Threshold) -> [Step; 3] {
    let (fuse, level) = match t {
        Threshold::Recommended => (0x77, 0x08),
        Threshold::V4_2 => (0x7f, 0x0c),
    };
    [
        set(Reg::FsmOverride, fuse, fuse),
        set(Reg::DpEn, 0x0e, level),
        set(Reg::DnEn, 0x0e, level),
    ]
}
/// Pulldowns on D+/D- and on the SBU pins. Bit 5 of the pump register
/// follows liquid detection, which wants at least the SBU ones off.
/// linux: `wcd_usbss_pd_pu_enable`, `wcd_usbss_sdam_handle_events_locked`.
#[must_use]
pub const fn pulldowns(detecting: bool, data: bool, sbu: bool) -> [Step; 6] {
    let data_bit = if data { r::PULLDOWN } else { 0 };
    let sbu_bit = if sbu { r::PULLDOWN } else { 0 };
    [
        set(Reg::PmpOut1, 0x20, if detecting { 0x20 } else { 0 }),
        set(Reg::BiasTop, 0x20, if data { 0 } else { 0x20 }),
        set(Reg::DpBias, r::PULLDOWN, data_bit),
        set(Reg::DnBias, r::PULLDOWN, data_bit),
        set(Reg::Mg1Bias, r::PULLDOWN, sbu_bit),
        set(Reg::Mg2Bias, r::PULLDOWN, sbu_bit),
    ]
}
