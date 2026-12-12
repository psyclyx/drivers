//! Power sequences as data and their interpreter (Linux `main.h`
//! `struct rtw_pwr_seq_cmd`, `mac.c` `rtw_pwr_seq_parser()`,
//! `rtw_sub_pwr_seq_parser()`, `rtw_pwr_cmd_polling()`), and `Env`: the
//! effects, bounds and chip facts every control-path helper runs with.
//!
//! A chip's power-on is a list of sub-sequences (`trans_carddis_to_cardemu`,
//! `trans_cardemu_to_act`, ..), each a list of byte-register commands
//! filtered by cut and interface. [`crate::seq`] holds Linux's tables with
//! the PCIe rows kept; [`PwrCmd::applies`] filters by cut
//! (`cut_version_to_mask()`), and `Env::run_power_seq` executes them:
//! read-modify-write, a labelled poll (retried once after toggling
//! `PFM_WOWL`, as Linux does on PCIe), or a delay.

use hw::bits::Field;
use hw::mmio::Reg;
use hw::time::{ms, us};
use hw::{Diag, Mmio, Sleep, wait};

use crate::chip::ChipInfo;
use crate::ctrl::Timeouts;
use crate::error::{Error, Wait};
use crate::regs::{self, bits::BIT_PFM_WOWL};

/// `RTW_PWR_CMD_*`, with the operands each takes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PwrOp {
    /// `RTW_PWR_CMD_WRITE`: `(read8 & ~mask) | (value & mask)`.
    Write {
        /// Bits changed.
        mask: u8,
        /// Their value.
        value: u8,
    },
    /// `RTW_PWR_CMD_POLLING`: until `read8 & mask == value & mask`.
    Poll {
        /// Bits compared.
        mask: u8,
        /// Their wanted value.
        value: u8,
    },
    /// `RTW_PWR_CMD_DELAY` in microseconds.
    DelayUs(u16),
    /// `RTW_PWR_CMD_DELAY` in milliseconds.
    DelayMs(u16),
    /// `RTW_PWR_CMD_READ`: nothing.
    Read,
}

/// One row of a power sequence (PCIe rows only).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PwrCmd {
    /// The byte register (MAC space).
    pub offset: u16,
    /// `RTW_PWR_CUT_*_MSK`: the cuts the row applies to.
    pub cut_mask: u8,
    /// What to do.
    pub op: PwrOp,
}

/// `cut_version_to_mask()`: `BIT(cut + 1)` (`RTW_PWR_CUT_A_MSK` is bit 1);
/// 0 for a cut the mask cannot name.
#[inline]
#[must_use]
pub const fn cut_mask(cut: u8) -> u8 {
    if cut < 7 { 1 << (cut + 1) } else { 0 }
}

impl PwrCmd {
    /// A row.
    #[must_use]
    pub const fn new(offset: u16, cut_mask: u8, op: PwrOp) -> Self {
        Self {
            offset,
            cut_mask,
            op,
        }
    }

    /// Does the row run on this cut (`cur_cmd->cut_mask & cut_mask`)?
    #[inline]
    #[must_use]
    pub const fn applies(&self, cut: u8) -> bool {
        self.cut_mask & cut_mask(cut) != 0
    }
}

/// The environment a control-path helper runs in: the effects, the bounds,
/// the chip row and the cut.
pub(crate) struct Env<'a, H: ?Sized, M> {
    pub hal: &'a H,
    pub regs: &'a M,
    pub t: &'a Timeouts,
    pub chip: &'static ChipInfo,
    pub cut: u8,
}

impl<H: Sleep + Diag + ?Sized, M: Mmio> Env<'_, H, M> {
    /// `rtw_pwr_seq_parser()`: every sub-sequence in order; the first
    /// failed poll ends it.
    pub(crate) async fn run_power_seq(&self, seq: &[&[PwrCmd]]) -> Result<(), Error> {
        for sub in seq {
            for c in sub.iter().filter(|c| c.applies(self.cut)) {
                self.step(*c).await?;
            }
        }
        Ok(())
    }

    async fn step(&self, c: PwrCmd) -> Result<(), Error> {
        let r = self.regs;
        let at = usize::from(c.offset);
        match c.op {
            PwrOp::Write { mask, value } => {
                let v = r.read8(at);
                r.write8(at, (v & !mask) | (value & mask));
            }
            PwrOp::Poll { mask, value } => self.poll(c.offset, mask, value).await?,
            PwrOp::DelayUs(n) => self.hal.sleep(us(u64::from(n))).await,
            PwrOp::DelayMs(n) => self.hal.sleep(ms(u64::from(n))).await,
            PwrOp::Read => {}
        }
        Ok(())
    }

    /// `rtw_pwr_cmd_polling()`: poll; on PCIe, if that times out, toggle
    /// `PFM_WOWL` (RTL8723D clears it first and sets it last) and poll again.
    async fn poll(&self, offset: u16, mask: u8, value: u8) -> Result<(), Error> {
        match self.poll_once(offset, mask, value).await {
            Err(Error::Timeout { .. }) => {}
            r => return r,
        }
        let r = self.regs;
        let pw = regs::SYS_PW_CTRL.offset;
        let v = r.read8(pw);
        if self.chip.pfm_wowl_twice {
            r.write8(pw, v & !BIT_PFM_WOWL);
        }
        r.write8(pw, v | BIT_PFM_WOWL);
        r.write8(pw, v & !BIT_PFM_WOWL);
        if self.chip.pfm_wowl_twice {
            r.write8(pw, v | BIT_PFM_WOWL);
        }
        self.poll_once(offset, mask, value).await
    }

    /// `do_pwr_poll_cmd()`: `(read8 & mask) == (target & mask)` within the bound.
    async fn poll_once(&self, offset: u16, mask: u8, value: u8) -> Result<(), Error> {
        let f = field_of(mask);
        let want = (value & mask) >> f.shift;
        wait::field(
            self.hal,
            Wait::PowerPoll(offset),
            self.regs,
            Reg::<u8>::new(usize::from(offset)),
            f,
            want,
            self.t.pwr_poll,
        )
        .await?;
        Ok(())
    }
}

/// The field covering `mask` from its lowest to its highest set bit. A
/// non-contiguous mask compares its holes too; every Linux poll mask is
/// contiguous (`tests::poll_masks_are_fields`), so the comparison is
/// exactly Linux's `(val & mask) == target`.
#[inline]
#[must_use]
pub const fn field_of(mask: u8) -> Field<u8> {
    let shift = mask.trailing_zeros();
    let width = if mask == 0 {
        1
    } else {
        8 - mask.leading_zeros() - shift
    };
    Field::new(shift, width)
}

/// Is `mask` one run of ones?
#[inline]
#[must_use]
pub const fn contiguous(mask: u8) -> bool {
    mask != 0 && {
        let s = mask >> mask.trailing_zeros();
        s & s.wrapping_add(1) == 0
    }
}

/// [`contiguous`] for a 32-bit mask.
#[inline]
#[must_use]
pub const fn contiguous32(mask: u32) -> bool {
    mask != 0 && {
        let s = mask >> mask.trailing_zeros();
        s & s.wrapping_add(1) == 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::chip::CHIPS;

    #[test]
    fn poll_masks_are_fields() {
        for c in CHIPS {
            for sub in c.pwr_on.iter().chain(c.pwr_off) {
                for r in *sub {
                    if let PwrOp::Poll { mask, .. } = r.op {
                        assert!(
                            contiguous(mask),
                            "{} poll {:#x} mask {mask:#x}",
                            c.name,
                            r.offset
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn cut_masks() {
        assert_eq!(cut_mask(0), 1 << 1);
        assert_eq!(cut_mask(2), 1 << 3);
        assert_eq!(cut_mask(7), 0);
        let row = PwrCmd::new(0x10a8, 0x08, PwrOp::Read);
        assert!(row.applies(2) && !row.applies(1));
        assert_eq!(field_of(0x1c).shift, 2);
        assert_eq!(field_of(0x1c).width, 3);
        assert!(contiguous(0xff) && !contiguous(0x98));
    }
}
