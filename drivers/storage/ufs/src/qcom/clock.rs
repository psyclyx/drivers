//! Core and UniPro clock encodings. The two clocks need not run at
//! the same rate. Consult the controller revision, not UFSHCI VER, to
//! choose the UniPro timer field.

use super::regs::{CORE_CLK_DIV_EN, DME_HW_CGC_EN};
use crate::{Invalid, Result, Unsupported};

/// Silicon revision decoded from `REG_UFS_HW_VERSION`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Revision {
    /// Vendor IP generation.
    pub major: u8,
    /// Minor revision (12 bits).
    pub minor: u16,
    /// Stepping.
    pub step: u16,
}

impl Revision {
    /// linux: `ufs_qcom_get_controller_revision()`. Every PHY here
    /// requires QUniPro (v2 or later).
    pub fn decode(v: u32) -> Result<Self> {
        let major = (v >> 28) as u8;
        if major < 2 {
            return Err(Unsupported::Revision(v).into());
        }
        Ok(Self {
            major,
            minor: ((v >> 16) & 0xfff) as u16,
            step: v as u16,
        })
    }
}

/// Input rates at one operating point (Hz). For a rate change the
/// associated clock provider must be able to set both rates exactly.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rates {
    /// UTP core clock.
    pub core: u32,
    /// QUniPro core clock.
    pub unipro: u32,
}

/// Timer fields for one operating point.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timers {
    /// System clock cycles per microsecond.
    pub sys1clk: u32,
    /// Value for the DME clock field, shifted into position.
    pub cycles: u32,
    /// Field mask including the divider bit, which must be cleared.
    pub mask: u32,
    /// Additional PA timer on v4.
    pub cycles_40ns: Option<u32>,
    /// Controllers with working DME clock gating.
    pub dme_gating: bool,
}

impl Timers {
    /// linux: `__ufs_qcom_cfg_timers()`,
    /// `ufs_qcom_set_core_clk_ctrl()`, `ufs_qcom_set_clk_40ns_cycles()`
    /// and `ufs_qcom_enable_hw_clk_gating()`. The 40 ns values come
    /// from hardware's frequency table. The 1 µs field moved on v4,
    /// while the divider and gating bits stayed put.
    pub fn for_rates(rev: Revision, r: Rates) -> Result<Self> {
        if r.core == 0 {
            return Err(Invalid::Clock(r.core).into());
        }
        let cycles_40ns = match r.unipro {
            37_500_000 => 2,
            75_000_000 => 3,
            100_000_000 => 4,
            150_000_000 => 6,
            201_500_000 => 8,
            300_000_000 => 12,
            403_000_000 => 16,
            _ => return Err(Invalid::Clock(r.unipro).into()),
        };
        let (bits, shift) = match rev.major {
            2 | 3 => (0xff, 0),
            4.. => (0xfff, 16),
            _ => return Err(Unsupported::Revision(u32::from(rev.major)).into()),
        };
        let cycles = r.unipro.div_ceil(1_000_000);
        if cycles > bits {
            return Err(Invalid::Clock(r.unipro).into());
        }
        Ok(Self {
            sys1clk: (r.core / 1_000_000).max(1),
            cycles: cycles << shift,
            mask: (bits << shift) | CORE_CLK_DIV_EN,
            cycles_40ns: (shift != 0).then_some(cycles_40ns),
            dme_gating: rev.major >= 3 && (rev.major, rev.minor, rev.step) != (4, 0, 0),
        })
    }

    /// Replace only the counter and divider bits. The DME clock
    /// gating bit is preserved on revision 4.0.0.
    pub const fn core_clock(self, old: u32) -> u32 {
        (old & !self.mask) | self.cycles | if self.dme_gating { DME_HW_CGC_EN } else { 0 }
    }
}
