//! Register programs: the power-on/off sequences and the PCIe pre-init
//! steps as `const` tables of [`Op`]s, and the one interpreter that runs
//! them.
//!
//! Linux has two forms for the same knowledge. RTL8852A keeps Linux's
//! original `struct rtw89_pwr_cfg` table (`PWR_CMD_WRITE`/`POLL`/`DELAY`
//! rows filtered by cut and interface mask, run by `rtw89_mac_pwr_seq()`);
//! the later chips write a C function per chip (`rtw8852b_pwr_on_func()`,
//! ...) of `rtw89_write32_set()`, `read_poll_timeout()`,
//! `rtw89_mac_write_xtal_si()` calls with a few `if`s on the cut, the RFE
//! type and the e-fuse. Here both are rows of one [`Op`] vocabulary, and
//! the `if`s are [`Op::If`] rows over a [`Cond`] evaluated against the
//! attach-time facts in [`Facts`]. Every poll is labelled
//! ([`Wait::PowerPoll`] with the register, [`Wait::XtalSi`], [`Wait::Mdio`])
//! and bounded by [`Timeouts`].

use hw::bits::Field;
use hw::mmio::Reg;
use hw::{Diag, Mmio, Sleep, log, wait};

use crate::ctrl::Timeouts;
use crate::error::{Error, Wait};
use crate::regs::{
    FILTER_MODEL_ADDR, INDIR_ACCESS_ENTRY, MDIO_CFG, MDIO_RDATA, MDIO_WDATA, WLAN_XTAL_SI_CTRL,
    bits::{
        B_AX_MDIO_ADDR_MASK, B_AX_MDIO_PHY_ADDR_MASK, B_AX_MDIO_RFLAG, B_AX_MDIO_WFLAG,
        B_AX_WL_XTAL_SI_BITMASK_SHIFT, B_AX_WL_XTAL_SI_CMD_POLL, B_AX_WL_XTAL_SI_DATA_SHIFT,
        B_AX_WL_XTAL_SI_MODE_SHIFT, XTAL_SI_NORMAL_WRITE,
    },
};

/// `enum rtw89_pcie_phy`: which PHY page an MDIO access goes to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhyGen {
    /// `PCIE_PHY_GEN1`.
    Gen1,
    /// `PCIE_PHY_GEN2`.
    Gen2,
}

/// Which bound an [`Op::PollEq`] waits under (Linux's `read_poll_timeout()`
/// arguments differ by function).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PollBound {
    /// [`Timeouts::pwr_func_poll`]: an AX power function's `(1000, 20000)`.
    Func,
    /// [`Timeouts::pwr_func_poll_be`]: `rtw8922a_pwr_on_func()`'s `(1000, 3000000)`.
    FuncBe,
    /// [`Timeouts::pwr_state_be`]: `rtw89_mac_reset_pwr_state_be()`'s `(1000, 2000000)`.
    StateBe,
    /// [`Timeouts::pcie_ser_clear`]: `rtw89_pci_ser_setting_be()`'s
    /// `read_poll_timeout_atomic(.., 1, 1000)`, whose timeout Linux only
    /// warns about ([`hw::ignore`] with [`Wait::PcieSerClear`]).
    SerClear,
}

/// What a program's `if`s test. Evaluated against [`Facts`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cond {
    /// `PWR_CV_MSK_*`: the cut is in this mask (`BIT(hal.cv) & mask`).
    Cv(u8),
    /// `hal.cv != cv`.
    NotCv(u8),
    /// The cut is not in this mask (a `switch (hal->cv)`'s `default:` arm).
    CvNotIn(u8),
    /// `efuse.valid && !efuse.power_k_valid` (the voltage trim the
    /// e-fuse did not supply, `rtw8852b_pwr_on_func()`).
    PowerK,
    /// [`Cond::PowerK`] on this cut.
    PowerKCv(u8),
    /// `efuse.rfe_type == n`.
    Rfe(u8),
    /// `efuse.rfe_type != n`.
    NotRfe(u8),
}

/// The attach-time facts a [`Cond`] reads: the cut (`R_AX_SYS_CFG1`) and
/// what the caller's e-fuse parser found (e-fuse parsing is not this
/// crate's; [`Efuse::UNREAD`] behaves as Linux does with an invalid map).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Facts {
    /// `hal.cv` (`CHIP_CAV` = 0, `CHIP_CBV` = 1, ...).
    pub cv: u8,
    /// The e-fuse facts.
    pub efuse: Efuse,
}

/// What the e-fuse said, as far as the power sequences care.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Efuse {
    /// `efuse.valid`.
    pub valid: bool,
    /// `efuse.power_k_valid`.
    pub power_k_valid: bool,
    /// `efuse.rfe_type`.
    pub rfe_type: u8,
}

impl Efuse {
    /// No e-fuse read: `valid = false`, so the trim block is skipped as
    /// Linux skips it for an invalid map.
    pub const UNREAD: Self = Self {
        valid: false,
        power_k_valid: false,
        rfe_type: 0,
    };
}

impl Cond {
    /// Does the condition hold?
    #[must_use]
    pub const fn holds(self, f: &Facts) -> bool {
        let power_k = f.efuse.valid && !f.efuse.power_k_valid;
        match self {
            Self::Cv(mask) => f.cv < 8 && (1u8 << f.cv) & mask != 0,
            Self::NotCv(cv) => f.cv != cv,
            Self::CvNotIn(mask) => f.cv >= 8 || (1u8 << f.cv) & mask == 0,
            Self::PowerK => power_k,
            Self::PowerKCv(cv) => power_k && f.cv == cv,
            Self::Rfe(n) => f.efuse.rfe_type == n,
            Self::NotRfe(n) => f.efuse.rfe_type != n,
        }
    }
}

/// One step of a register program. Offsets are bytes into the BAR; a
/// `Mask*` value is the field value, shifted into the mask as Linux's
/// `rtw89_write32_mask()` does (`__ffs(mask)`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Op {
    /// `PWR_CMD_WRITE`: `rtw89_write8(addr, (read8 & ~msk) | (val & msk))`.
    W8 {
        /// Byte address.
        addr: u32,
        /// Bits to change.
        msk: u8,
        /// Their new value.
        val: u8,
    },
    /// `PWR_CMD_POLL` (`pwr_cmd_poll()`): until `(read8 ^ val) & msk == 0`.
    Poll8 {
        /// Byte address.
        addr: u32,
        /// Bits compared.
        msk: u8,
        /// Their wanted value.
        val: u8,
    },
    /// `rtw89_write8_set()`.
    Set8(u32, u8),
    /// `rtw89_write8_clr()`.
    Clr8(u32, u8),
    /// `rtw89_write16()`.
    W16(u32, u16),
    /// `rtw89_write16_mask()`.
    Mask16(u32, u16, u16),
    /// `rtw89_write16_clr()`.
    Clr16(u32, u16),
    /// `rtw89_write32()`.
    W32(u32, u32),
    /// `rtw89_write32_set()`.
    Set32(u32, u32),
    /// `rtw89_write32_clr()`.
    Clr32(u32, u32),
    /// `rtw89_write32_mask()`.
    Mask32(u32, u32, u32),
    /// A power function's `read_poll_timeout(rtw89_read32, v, v & mask
    /// [== 0 | != 0], 1000, 20000)`.
    Poll32 {
        /// Register.
        addr: u32,
        /// The (contiguous) bits polled.
        mask: u32,
        /// Wait for them set (`true`) or clear.
        set: bool,
    },
    /// `fsleep(us)` / `udelay(us)` / `PWR_CMD_DELAY`.
    Delay(u32),
    /// `rtw89_mac_write_xtal_si(offset, val, mask)`.
    XtalSi {
        /// The XTAL SI register.
        offset: u8,
        /// Value.
        val: u8,
        /// Bits written.
        mask: u8,
    },
    /// `rtw89_write16_mdio_clr(addr, mask, gen)`.
    MdioClr {
        /// PHY register.
        addr: u8,
        /// Bits cleared.
        mask: u16,
        /// PHY page.
        phy: PhyGen,
    },
    /// `rtw89_write16_mdio_mask(addr, mask, val, gen)`.
    MdioMask {
        /// PHY register.
        addr: u8,
        /// Field.
        mask: u16,
        /// Field value.
        val: u16,
        /// PHY page.
        phy: PhyGen,
    },
    /// `rtw89_mac_mem_write()`: an indirect write (`FILTER_MODEL_ADDR`,
    /// then `INDIR_ACCESS_ENTRY`).
    MemW32(u32, u32),
    /// `rtw89_mac_mem_read()` then `rtw89_mac_mem_write()` of `(v | set) & !clr`.
    MemRmw {
        /// Indirect address (base + offset).
        addr: u32,
        /// Bits set.
        set: u32,
        /// Bits cleared.
        clr: u32,
    },
    /// `rtw89_write32(addr, (rtw89_read32(addr) & ~clr) | set)`: one
    /// read-modify-write of bits that are not one field.
    Rmw32 {
        /// Register.
        addr: u32,
        /// Bits cleared.
        clr: u32,
        /// Bits set (after the clear).
        set: u32,
    },
    /// `read_poll_timeout(rtw89_read32, v, (v & mask) == val, ..)` under
    /// the bound `bound` names.
    PollEq {
        /// Register.
        addr: u32,
        /// The (contiguous) bits compared.
        mask: u32,
        /// Their wanted value, in place (`val & !mask == 0`).
        val: u32,
        /// Which [`Timeouts`] bound, and whether a timeout is ignored.
        bound: PollBound,
    },
    /// The rows run only when the condition holds. Rows inside are not
    /// themselves `If`s (one level, as Linux's functions nest).
    If(Cond, &'static [Op]),
    /// The rows run only when `(read32(addr) & mask) == val`: Linux's
    /// `if`s on a register (`rtw8852c_pwr_on_func()`'s pad select, the
    /// `switch` on `R_BE_IC_PWR_STATE` in `rtw89_mac_reset_pwr_state_be()`).
    /// The register is read when the row is reached.
    IfReg {
        /// Register.
        addr: u32,
        /// Bits compared.
        mask: u32,
        /// Their value, in place.
        val: u32,
        /// The rows.
        then: &'static [Op],
    },
}

/// The contiguous field covering `mask`.
#[inline]
pub(crate) const fn field_of(mask: u32) -> Field<u32> {
    let shift = mask.trailing_zeros();
    let width = if mask == 0 {
        1
    } else {
        32 - mask.leading_zeros() - shift
    };
    Field::new(shift, width)
}

/// Is `mask` one run of ones (what [`Op::Poll32`] and [`Op::Poll8`] need)?
#[inline]
#[must_use]
pub const fn contiguous(mask: u32) -> bool {
    mask != 0 && {
        let s = mask >> mask.trailing_zeros();
        s & (s.wrapping_add(1)) == 0
    }
}

#[inline]
const fn shifted(mask: u32, val: u32) -> u32 {
    (val << mask.trailing_zeros()) & mask
}

/// The environment a program (and every control-path helper) runs in:
/// the effects, the bounds, the chip row and the attach-time facts.
pub(crate) struct Env<'a, H: ?Sized, M> {
    pub hal: &'a H,
    pub regs: &'a M,
    pub t: &'a Timeouts,
    pub facts: Facts,
    pub chip: &'static crate::chip::ChipInfo,
}

impl<H: Sleep + Diag + ?Sized, M: Mmio> Env<'_, H, M> {
    /// Run `ops` in order; the first failed poll ends the program.
    pub(crate) async fn run(&self, ops: &[Op]) -> Result<(), Error> {
        for op in ops {
            if let Op::If(c, inner) = *op {
                if c.holds(&self.facts) {
                    for op in inner {
                        self.step(*op).await?;
                    }
                }
            } else if let Op::IfReg {
                addr,
                mask,
                val,
                then,
            } = *op
            {
                let v = self.regs.read32(addr as usize);
                if v == u32::MAX {
                    return Err(Error::Gone);
                }
                if v & mask == val {
                    for op in then {
                        self.step(*op).await?;
                    }
                }
            } else {
                self.step(*op).await?;
            }
        }
        Ok(())
    }

    async fn step(&self, op: Op) -> Result<(), Error> {
        let r = self.regs;
        match op {
            Op::W8 { addr, msk, val } => {
                let a = addr as usize;
                r.write8(a, (r.read8(a) & !msk) | (val & msk));
            }
            Op::Poll8 { addr, msk, val } => {
                let f = field_of(u32::from(msk));
                let want = (u32::from(val & msk) >> f.shift) as u8;
                let f8 = Field::<u8>::new(f.shift, f.width);
                wait::field(
                    self.hal,
                    Wait::PowerPoll(addr as u16),
                    r,
                    Reg::<u8>::new(addr as usize),
                    f8,
                    want,
                    self.t.pwr_cmd_poll,
                )
                .await?;
            }
            Op::Set8(a, b) => r.write8(a as usize, r.read8(a as usize) | b),
            Op::Clr8(a, b) => r.write8(a as usize, r.read8(a as usize) & !b),
            Op::W16(a, v) => r.write16(a as usize, v),
            Op::Mask16(a, m, v) => {
                let cur = r.read16(a as usize);
                r.write16(a as usize, (cur & !m) | ((v << m.trailing_zeros()) & m));
            }
            Op::Clr16(a, b) => r.write16(a as usize, r.read16(a as usize) & !b),
            Op::W32(a, v) => r.write32(a as usize, v),
            Op::Set32(a, b) => r.write32(a as usize, r.read32(a as usize) | b),
            Op::Clr32(a, b) => r.write32(a as usize, r.read32(a as usize) & !b),
            Op::Mask32(a, m, v) => {
                let cur = r.read32(a as usize);
                r.write32(a as usize, (cur & !m) | shifted(m, v));
            }
            Op::Poll32 { addr, mask, set } => {
                let f = field_of(mask);
                let want = if set { f.max() } else { 0 };
                wait::field(
                    self.hal,
                    Wait::PowerPoll(addr as u16),
                    r,
                    Reg::<u32>::new(addr as usize),
                    f,
                    want,
                    self.t.pwr_func_poll,
                )
                .await?;
            }
            Op::Delay(us) => self.hal.sleep(hw::time::us(u64::from(us))).await,
            Op::XtalSi { offset, val, mask } => self.xtal_si(offset, val, mask).await?,
            Op::MdioClr { addr, mask, phy } => {
                let v = self.mdio_read(addr, phy).await?;
                self.mdio_write(addr, v & !mask, phy).await?;
            }
            Op::MdioMask {
                addr,
                mask,
                val,
                phy,
            } => {
                let v = self.mdio_read(addr, phy).await?;
                let v = (v & !mask) | ((val << mask.trailing_zeros()) & mask);
                self.mdio_write(addr, v, phy).await?;
            }
            Op::MemW32(addr, v) => {
                r.write(FILTER_MODEL_ADDR, addr);
                r.write(INDIR_ACCESS_ENTRY, v);
            }
            Op::MemRmw { addr, set, clr } => {
                r.write(FILTER_MODEL_ADDR, addr);
                let v = r.read(INDIR_ACCESS_ENTRY);
                r.write(FILTER_MODEL_ADDR, addr);
                r.write(INDIR_ACCESS_ENTRY, (v | set) & !clr);
            }
            Op::Rmw32 { addr, clr, set } => {
                let a = addr as usize;
                r.write32(a, (r.read32(a) & !clr) | set);
            }
            Op::PollEq {
                addr,
                mask,
                val,
                bound,
            } => {
                let f = field_of(mask);
                let want = (val & mask) >> f.shift;
                let b = match bound {
                    PollBound::Func => self.t.pwr_func_poll,
                    PollBound::FuncBe => self.t.pwr_func_poll_be,
                    PollBound::StateBe => self.t.pwr_state_be,
                    PollBound::SerClear => self.t.pcie_ser_clear,
                };
                let reg = Reg::<u32>::new(addr as usize);
                if bound == PollBound::SerClear {
                    // linux: rtw89_pci_ser_setting_be() warns and goes on
                    let r = wait::field(self.hal, Wait::PcieSerClear, r, reg, f, want, b)
                        .await
                        .map_err(Error::from);
                    if let Err(Error::Gone) = r {
                        return Err(Error::Gone);
                    }
                    hw::ignore(self.hal, Wait::PcieSerClear, r);
                } else {
                    wait::field(self.hal, Wait::PowerPoll(addr as u16), r, reg, f, want, b).await?;
                }
            }
            Op::If(..) | Op::IfReg { .. } => debug_assert!(false, "nested Op::If"),
        }
        Ok(())
    }

    /// `rtw89_mac_write_xtal_si_ax()`: one command through the crystal
    /// serial interface, waited on; a read-back mismatch is a warning, as
    /// in Linux.
    async fn xtal_si(&self, offset: u8, val: u8, mask: u8) -> Result<(), Error> {
        let cmd = u32::from(offset)
            | (u32::from(val) << B_AX_WL_XTAL_SI_DATA_SHIFT)
            | (u32::from(mask) << B_AX_WL_XTAL_SI_BITMASK_SHIFT)
            | (XTAL_SI_NORMAL_WRITE << B_AX_WL_XTAL_SI_MODE_SHIFT)
            | B_AX_WL_XTAL_SI_CMD_POLL;
        self.regs.write(WLAN_XTAL_SI_CTRL, cmd);
        let done = wait::field(
            self.hal,
            Wait::XtalSi,
            self.regs,
            WLAN_XTAL_SI_CTRL,
            field_of(B_AX_WL_XTAL_SI_CMD_POLL),
            0,
            self.t.xtal_si,
        )
        .await?;
        if done & 0xff != u32::from(offset) || (done >> 8) & 0xff != u32::from(val) {
            log!(
                self.hal,
                Warn,
                "xtal si write: offset={offset:x} val={val:x} poll={done:x}"
            );
        }
        Ok(())
    }

    /// `rtw89_pci_check_mdio()`: address the PHY register on `gen`'s page,
    /// raise `flag` and wait for the PHY to drop it.
    async fn mdio_cmd(&self, addr: u8, phy: PhyGen, flag: u16) -> Result<(), Error> {
        let r = self.regs;
        r.write8(MDIO_CFG.offset, addr & B_AX_MDIO_ADDR_MASK as u8);
        let page: u16 = match (phy, addr < 0x20) {
            (PhyGen::Gen1, true) => 0,
            (PhyGen::Gen1, false) => 1,
            (PhyGen::Gen2, true) => 2,
            (PhyGen::Gen2, false) => 3,
        };
        let v = (r.read(MDIO_CFG) & !B_AX_MDIO_PHY_ADDR_MASK) | (page << 12);
        r.write(MDIO_CFG, v);
        r.write(MDIO_CFG, r.read(MDIO_CFG) | flag);
        let f = Field::<u16>::new(flag.trailing_zeros(), 1);
        wait::field(self.hal, Wait::Mdio, r, MDIO_CFG, f, 0, self.t.mdio).await?;
        Ok(())
    }

    /// `rtw89_read16_mdio()`.
    async fn mdio_read(&self, addr: u8, phy: PhyGen) -> Result<u16, Error> {
        self.mdio_cmd(addr, phy, B_AX_MDIO_RFLAG).await?;
        Ok(self.regs.read(MDIO_RDATA))
    }

    /// `rtw89_write16_mdio()`.
    async fn mdio_write(&self, addr: u8, data: u16, phy: PhyGen) -> Result<(), Error> {
        self.regs.write(MDIO_WDATA, data);
        self.mdio_cmd(addr, phy, B_AX_MDIO_WFLAG).await
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn conditions() {
        let f = Facts {
            cv: 1,
            efuse: Efuse {
                valid: true,
                power_k_valid: false,
                rfe_type: 5,
            },
        };
        assert!(Cond::Cv(0b10).holds(&f));
        assert!(!Cond::Cv(0b01).holds(&f));
        assert!(Cond::PowerK.holds(&f) && Cond::PowerKCv(1).holds(&f));
        assert!(Cond::Rfe(5).holds(&f) && !Cond::NotRfe(5).holds(&f));
        let u = Facts {
            cv: 9,
            efuse: Efuse::UNREAD,
        };
        assert!(!Cond::PowerK.holds(&u));
        assert!(!Cond::Cv(0xff).holds(&u));
    }

    #[test]
    fn masks() {
        assert!(contiguous(1 << 17) && contiguous(0xf0) && !contiguous(0b101) && !contiguous(0));
        assert_eq!(field_of(1 << 17).shift, 17);
        assert_eq!(field_of(0x3 << 4).width, 2);
        assert_eq!(shifted(0x3 << 4, 2), 0x20);
    }
}
