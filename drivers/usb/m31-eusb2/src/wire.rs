//! Register sequences and board data, independent of MMIO.
use crate::{Result, Unsupported, regs as r};
use hw::Reg;

/// One masked write from a vendor sequence.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Step {
    /// PHY register.
    pub reg: Reg<u32>,
    /// Bits the step owns.
    pub mask: u32,
    /// Their value, already in position.
    pub value: u32,
}

impl Step {
    const fn new(reg: Reg<u32>, mask: u32, value: u32) -> Self {
        Self { reg, mask, value }
    }

    /// The register's new value. Only the step's own bits change.
    /// linux: `msm_m31_eusb2_write_readback`.
    #[inline]
    #[must_use]
    pub const fn apply(self, old: u32) -> u32 {
        (old & !self.mask) | (self.value & self.mask)
    }
}

/// Hold the PHY in reset and take over its controls.
/// linux: `m31_eusb_phy_tbl`.
pub const INIT: [Step; 4] = [
    Step::new(r::CFG0, r::CMN_CTRL_OVERRIDE_EN, r::CMN_CTRL_OVERRIDE_EN),
    Step::new(r::UTMI_CTRL5, r::POR, r::POR),
    Step::new(r::HS_PHY_CTRL_COMMON0, r::PHY_ENABLE, r::PHY_ENABLE),
    Step::new(r::FSEL_SEL, r::FSEL_FROM_REGISTER, r::FSEL_FROM_REGISTER),
];

/// The vendor's analogue settings. linux: `m31_eusb_phy_override_tbl`.
pub const TUNING: [Step; 5] = [
    Step::new(r::XCFGI_159_152, r::SE0_TIMEOUT_EN, r::SE0_TIMEOUT_EN),
    Step::new(r::XCFGI_39_32, 0xc, 0),
    Step::new(r::XCFGI_71_64, 0xf, 7),
    Step::new(r::XCFGI_31_24, 7, 0),
    Step::new(r::XCFGI_7_0, 3, 0),
];

/// Wake the PHY, release its reset and return its controls.
/// linux: `m31_eusb_phy_reset_tbl`.
pub const RELEASE: [Step; 8] = [
    Step::new(
        r::HS_PHY_CTRL2,
        r::USB2_SUSPEND_N_SEL,
        r::USB2_SUSPEND_N_SEL,
    ),
    Step::new(r::HS_PHY_CTRL2, r::USB2_SUSPEND_N, r::USB2_SUSPEND_N),
    Step::new(r::UTMI_CTRL0, r::SLEEPM, r::SLEEPM),
    Step::new(r::HS_PHY_CTRL_COMMON0, r::SIDDQ_SEL, r::SIDDQ_SEL),
    Step::new(r::HS_PHY_CTRL_COMMON0, r::SIDDQ, 0),
    Step::new(r::UTMI_CTRL5, r::POR, 0),
    Step::new(r::HS_PHY_CTRL2, r::USB2_SUSPEND_N_SEL, 0),
    Step::new(r::CFG0, r::CMN_CTRL_OVERRIDE_EN, 0),
];

/// Reference clock of the PLL.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reference {
    /// 19.2 MHz.
    Mhz19_2,
    /// 38.4 MHz.
    Mhz38_4,
}

impl Reference {
    /// Match the rate of `ref_clk_src`.
    /// linux: `msm_m31_eusb2_ref_clk_init`, which logs other rates and
    /// carries on with the reset value.
    pub const fn from_hz(hz: u32) -> Result<Self> {
        match hz {
            19_200_000 => Ok(Self::Mhz19_2),
            38_400_000 => Ok(Self::Mhz38_4),
            _ => Err(crate::Error::Unsupported(Unsupported::Reference(hz))),
        }
    }

    /// The write that selects this rate.
    #[must_use]
    pub const fn step(self) -> Step {
        let select = match self {
            Self::Mhz19_2 => 4,
            Self::Mhz38_4 => 6,
        };
        Step::new(r::HS_PHY_CTRL_COMMON0, r::FSEL, select << 4)
    }
}

/// One whole-register board write.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Write {
    /// Value to program.
    pub value: u32,
    /// Offset in the PHY window.
    pub offset: usize,
}

impl Write {
    /// A pair from `qcom,param-override-seq`, in device tree order.
    /// linux: `eusb2_phy_write_seq`.
    #[must_use]
    pub const fn new(value: u32, offset: usize) -> Self {
        Self { value, offset }
    }

    /// The write is aligned and lies in the window.
    #[inline]
    #[must_use]
    pub const fn valid(self) -> bool {
        self.offset < r::SIZE && self.offset.is_multiple_of(4)
    }
}
