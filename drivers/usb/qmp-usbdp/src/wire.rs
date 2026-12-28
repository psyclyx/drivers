//! Register words for QMP v3 power, orientation and DP link training.
use crate::{Layout, regs as r};
use core::time::Duration;
use hw::Reg;

/// One platform-specific USB tuning operation. The program is a slice
/// and has no terminator. linux: `configure_phy_regs`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Write {
    /// A naturally aligned dword offset in the USB tuning banks.
    pub reg: Reg<u32>,
    /// Value to write.
    pub value: u32,
    /// Delay after this write.
    pub delay: Duration,
}

impl Write {
    /// One pair of `qcom,qmp-phy-init-seq`, which carries no delays.
    #[must_use]
    pub const fn new(offset: usize, value: u32) -> Self {
        Self {
            reg: Reg::new(offset),
            value,
            delay: Duration::ZERO,
        }
    }

    /// Check the v3 tuning banks. The USB lifecycle, wake registers and
    /// common DP/USB controls remain exclusively owned by the driver.
    #[inline]
    pub const fn valid(self) -> bool {
        Layout::V3.accepts(&self)
    }
}

/// SuperSpeed lane assignment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Orientation {
    /// Software selects port A.
    Normal,
    /// Software selects port B.
    Reverse,
}

impl Orientation {
    /// Port select value with the software mux enabled.
    #[inline]
    pub const fn port(self) -> u32 {
        r::SW_PORTSELECT_MX
            | match self {
                Self::Normal => 0,
                Self::Reverse => 1,
            }
    }
}

/// Ownership of the high-speed lane pairs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// USB 3 only.
    Usb,
    /// USB 3 with the vendor's combo mux setting. Leave the DP banks
    /// untouched when there is no local DP consumer.
    UsbCombo,
    /// USB 3 and up to two DP lanes.
    UsbDp,
    /// One, two or four DP lanes. USB 2 may still use PIPE.
    Dp,
    /// USB 3 while another owner controls DP and the common mux.
    ExternalDp,
}

impl Mode {
    /// Common mode register. linux: `qmp_combo_com_init`.
    #[inline]
    pub const fn bits(self) -> u32 {
        match self {
            Self::Usb => r::USB3_MODE,
            Self::Dp => r::DP_MODE,
            Self::UsbCombo | Self::UsbDp | Self::ExternalDp => r::USB3_MODE | r::DP_MODE,
        }
    }
    /// Reset overrides to leave asserted for unused PCS blocks.
    #[inline]
    pub const fn held(self) -> u32 {
        match self {
            Self::Usb => r::SW_DPPHY_RESET | r::SW_DPPHY_RESET_MUX,
            Self::Dp => r::SW_USB3PHY_RESET | r::SW_USB3PHY_RESET_MUX,
            _ => 0,
        }
    }
    /// USB 3 PCS is active.
    #[inline]
    pub const fn usb(self) -> bool {
        self.bits() & r::USB3_MODE != 0
    }
    /// Lane budget owned by this driver for DP.
    #[inline]
    pub const fn dp_lanes(self) -> usize {
        match self {
            Self::Dp => 4,
            Self::UsbDp => 2,
            _ => 0,
        }
    }
}

/// Connector configuration chosen by the caller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Route {
    /// Client selection.
    pub mode: Mode,
    /// Cable polarity.
    pub orientation: Orientation,
}

/// USB bus suspend mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wake {
    /// Detect receiver termination and low-frequency periodic signalling.
    SuperSpeed,
    /// Wake on receiver state changes, e.g. a High Speed partner.
    Receiver,
    /// No cable, but keep host rail votes.
    HostIdle,
}
impl Wake {
    /// Replace only the three wake selection bits.
    /// linux: `msm_ssusb_qmp_enable_autonomous`.
    #[inline]
    pub const fn autonomous(self, old: u32) -> u32 {
        let flags = match self {
            Self::SuperSpeed => r::ARCVR_DTCT_EN | r::ALFPS_DTCT_EN,
            Self::Receiver => r::ARCVR_DTCT_EN | r::ARCVR_DTCT_EVENT_SEL,
            Self::HostIdle => 0,
        };
        (old & !(r::ARCVR_DTCT_EN | r::ALFPS_DTCT_EN | r::ARCVR_DTCT_EVENT_SEL)) | flags
    }
}

/// DisplayPort lane signalling rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rate {
    /// 1.62 Gb/s.
    Rbr,
    /// 2.7 Gb/s.
    Hbr,
    /// 5.4 Gb/s.
    Hbr2,
    /// 8.1 Gb/s.
    Hbr3,
}

/// QMP v3 output clocks at one DP signalling rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Clocks {
    /// Link symbol clock, Hz.
    pub link: u32,
    /// Pixel clock source, Hz.
    pub pixel: u32,
    /// VCO divider register code.
    pub div: u8,
}
impl Rate {
    /// linux: `qmp_v3_configure_dp_clocks`.
    #[inline]
    pub const fn clocks(self) -> Clocks {
        match self {
            Self::Rbr => Clocks {
                link: 162_000_000,
                pixel: 810_000_000,
                div: 1,
            },
            Self::Hbr => Clocks {
                link: 270_000_000,
                pixel: 1_350_000_000,
                div: 1,
            },
            Self::Hbr2 => Clocks {
                link: 540_000_000,
                pixel: 1_350_000_000,
                div: 2,
            },
            Self::Hbr3 => Clocks {
                link: 810_000_000,
                pixel: 1_350_000_000,
                div: 0,
            },
        }
    }
}

/// The active DP transmitter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Link {
    /// Link rate.
    pub rate: Rate,
    /// Number of active lanes.
    pub lanes: u8,
}
impl Link {
    /// Enabled lanes and mux word. linux: `qmp_combo_configure_dp_mode`.
    #[inline]
    pub const fn mux(self, orientation: Orientation) -> (u32, u32) {
        let reverse = matches!(orientation, Orientation::Reverse);
        let pairs = match (self.lanes, reverse) {
            (4, _) => 0x18,
            (_, true) => 0x08,
            (_, false) => 0x10,
        };
        (0x65 | pairs, if reverse { 0x4c } else { 0x5c })
    }
}

/// Training request for one lane.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Level {
    /// DPCD voltage swing level, 0–3.
    pub swing: u8,
    /// DPCD pre-emphasis level, 0–3.
    pub pre: u8,
}

/// Codes shared by all active transmitters. Both include the software
/// override bit (bit 5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Drive {
    /// TX_DRV_LVL.
    pub voltage: u8,
    /// TX_EMP_POST1_LVL.
    pub emphasis: u8,
}

impl Drive {
    /// Take the maximum voltage and pre-emphasis across the active lanes.
    /// The pair of maxima must be realizable even when the individual
    /// levels are. linux: `qmp_combo_configure_dp_swing`, `qmp_dp_v3_*`.
    #[inline]
    pub fn for_lanes(rate: Rate, levels: &[Level]) -> Option<Self> {
        if !matches!(levels.len(), 1 | 2 | 4) {
            return None;
        }
        let mut swing = 0u8;
        let mut pre = 0u8;
        for level in levels {
            swing = swing.max(level.swing);
            pre = pre.max(level.pre);
        }
        if swing > 3 || pre > 3 - swing {
            return None;
        }
        // Rows are swing levels. Columns are pre-emphasis. Zero padding
        // is unreachable due to the triangular constraint above.
        let table = if matches!(rate, Rate::Rbr | Rate::Hbr) {
            [
                [(8, 0), (15, 12), (22, 20), (31, 25)],
                [(17, 0), (30, 11), (31, 18), (0, 0)],
                [(25, 0), (31, 11), (0, 0), (0, 0)],
                [(31, 4), (0, 0), (0, 0), (0, 0)],
            ]
        } else {
            [
                [(2, 0), (18, 12), (22, 21), (26, 26)],
                [(9, 2), (25, 14), (31, 22), (0, 0)],
                [(16, 2), (31, 17), (0, 0), (0, 0)],
                [(31, 4), (0, 0), (0, 0), (0, 0)],
            ]
        };
        let (voltage, emphasis) = table[usize::from(swing)][usize::from(pre)];
        Some(Self {
            voltage: voltage | 0x20,
            emphasis: emphasis | 0x20,
        })
    }
}
