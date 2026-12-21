//! Analogue trim, init words and sleep polarity independent of MMIO.
use crate::regs;
use hw::Reg;

/// One caller-supplied analogue initialization write.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Write {
    /// PHY-relative dword register.
    pub reg: Reg<u32>,
    /// Value to program.
    pub value: u32,
}

impl Write {
    /// A write from the caller's ordered program.
    #[must_use]
    pub const fn new(reg: Reg<u32>, value: u32) -> Self {
        Self { reg, value }
    }

    /// The entire write lies in the v2 window and is naturally aligned.
    #[inline]
    pub const fn valid(self) -> bool {
        self.reg.offset < regs::SIZE
            && self.reg.offset.is_multiple_of(4)
            && self.reg.offset != regs::STAT5.offset
            && self.reg.offset != regs::PLL_COMMON_STATUS_ONE.offset
    }
}

/// HSTX trim in the upper nibble of TUNE1. Zero is a programmed value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Trim(u8);

impl Trim {
    /// Extract a one- to four-bit field contained in the eFuse word.
    /// linux: `qusb_phy_get_tune1_param`.
    #[inline]
    pub const fn from_efuse(raw: u32, shift: u8, width: u8) -> Option<Self> {
        if width == 0 || width > 4 || shift > 32 - width {
            return None;
        }
        Some(Self(((raw >> shift) & ((1 << width) - 1)) as u8))
    }

    /// Program only HSTX trim, preserving the pre-emphasis bits.
    #[inline]
    pub const fn apply(self, tune1: u8) -> u8 {
        (tune1 & 0xf) | self.0 << 4
    }
}

/// The transceiver's line state on bus suspend.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Line {
    /// Neither line pulled up, e.g. a companion port.
    Idle,
    /// D− high.
    LowSpeed,
    /// D+ high.
    FullOrHighSpeed,
}

impl Line {
    /// Arm both level comparators for the opposite polarity.
    /// linux: `qusb_phy_get_linestate`, `qusb_phy_set_suspend`.
    #[inline]
    pub const fn wake_mask(self) -> u32 {
        regs::DPSE_INTR_EN
            | regs::DMSE_INTR_EN
            | match self {
                Self::Idle => regs::DPSE_INTR_HIGH_SEL | regs::DMSE_INTR_HIGH_SEL,
                Self::LowSpeed => regs::DPSE_INTR_HIGH_SEL,
                Self::FullOrHighSpeed => regs::DMSE_INTR_HIGH_SEL,
            }
    }
}
