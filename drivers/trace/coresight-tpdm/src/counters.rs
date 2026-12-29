//! Serialized APB counter reads, software events and CMB samples.
use crate::{
    Bank, Controller, Datasets, Fault, Invalid, Overflow, Part, Result, Selector, Unsupported,
    error::access,
    regs::{
        APB, CAPTURE, RESET, TPDM_BC_CNTENCLR, TPDM_BC_CNTENSET, TPDM_BC_CNTR_HI, TPDM_BC_CNTR_LO,
        TPDM_BC_CR, TPDM_BC_OVSR, TPDM_BC_SELR, TPDM_BC_SHADOW_HI, TPDM_BC_SHADOW_LO,
        TPDM_BC_SWINC, TPDM_CMB_MARKR, TPDM_CMB_READCTL, TPDM_CMB_READVAL, TPDM_TC_CNTENCLR,
        TPDM_TC_CNTENSET, TPDM_TC_CNTR_HI, TPDM_TC_CNTR_LO, TPDM_TC_CR, TPDM_TC_OVSR_GP,
        TPDM_TC_OVSR_IMPL, TPDM_TC_SELR, TPDM_TC_SHADOW_HI, TPDM_TC_SHADOW_LO, TPDM_TC_SWINC,
    },
    wire,
};
use coresight::{checked, read};
use hw::{Barrier, Mmio, Reg};

struct Registers {
    ctrl: Reg<u32>,
    select: Reg<u32>,
    set: Reg<u32>,
    clear: Reg<u32>,
    lo: Reg<u32>,
    hi: Reg<u32>,
    shadow_lo: Reg<u32>,
    shadow_hi: Reg<u32>,
    increment: Reg<u32>,
}
impl Bank {
    const fn regs(self) -> Registers {
        match self {
            Self::Basic => Registers {
                ctrl: TPDM_BC_CR,
                select: TPDM_BC_SELR,
                set: TPDM_BC_CNTENSET,
                clear: TPDM_BC_CNTENCLR,
                lo: TPDM_BC_CNTR_LO,
                hi: TPDM_BC_CNTR_HI,
                shadow_lo: TPDM_BC_SHADOW_LO,
                shadow_hi: TPDM_BC_SHADOW_HI,
                increment: TPDM_BC_SWINC,
            },
            Self::Tenure => Registers {
                ctrl: TPDM_TC_CR,
                select: TPDM_TC_SELR,
                set: TPDM_TC_CNTENSET,
                clear: TPDM_TC_CNTENCLR,
                lo: TPDM_TC_CNTR_LO,
                hi: TPDM_TC_CNTR_HI,
                shadow_lo: TPDM_TC_SHADOW_LO,
                shadow_hi: TPDM_TC_SHADOW_HI,
                increment: TPDM_TC_SWINC,
            },
        }
    }
}

impl<M: Mmio> Controller<M> {
    // The marker and readback registers of the second part are not published.
    fn published(&self) -> Result<()> {
        if self.active(Datasets::CMB | Datasets::MCMB)?.part == Part::Second {
            return Err(Unsupported::Register.into());
        }
        Ok(())
    }
    /// Read the selected counter with a high-low-high consistency check.
    /// One rollover is handled locally. Retry after an unstable sample.
    pub fn counter(&mut self, h: &(impl Barrier + ?Sized), sel: Selector) -> Result<u64> {
        let caps = self.active(Datasets::BC | Datasets::TC)?;
        let (bank, _, value) = sel.encode(caps)?;
        self.active(bank.dataset())?;
        let regs = bank.regs();
        let g = self.block.access(h).map_err(access)?;
        let m = g.regs();
        checked(m, regs.select, value, u32::MAX).map_err(access)?;
        let mut high = m.read(regs.hi);
        for _ in 0..2 {
            let low = m.read(regs.lo);
            let next = m.read(regs.hi);
            if next == high {
                g.verify().map_err(access)?;
                return Ok(pair(low, high));
            }
            high = next;
        }
        g.verify().map_err(access)?;
        Err(Fault::Unstable.into())
    }
    /// Write a disabled counter. linux: bc_count_val_lo_store,
    /// tc_count_val_hi_store. Zero is a valid counter value.
    pub fn set_counter(
        &mut self,
        h: &(impl Barrier + ?Sized),
        sel: Selector,
        count: u64,
    ) -> Result<()> {
        let caps = self.active(Datasets::BC | Datasets::TC)?;
        let (bank, unit, value) = sel.encode(caps)?;
        self.active(bank.dataset())?;
        let regs = bank.regs();
        let g = self.block.access(h).map_err(access)?;
        let m = g.regs();
        checked(m, regs.select, value, u32::MAX).map_err(access)?;
        let enabled = m.read(regs.set);
        g.verify().map_err(access)?;
        if enabled & (1 << unit) != 0 {
            return Err(Invalid::Running.into());
        }
        m.write(regs.lo, count as u32);
        m.write(regs.hi, (count >> 32) as u32);
        g.verify().map_err(access)
    }
    /// Enable or disable the indicated count units, preserving unrelated units.
    pub fn enable(
        &mut self,
        h: &(impl Barrier + ?Sized),
        bank: Bank,
        mask: u32,
        on: bool,
    ) -> Result<()> {
        let caps = self.active(bank.dataset())?;
        if mask == 0 || mask & !caps.mask(bank) != 0 {
            return Err(Invalid::Counter.into());
        }
        let r = bank.regs();
        let g = self.block.access(h).map_err(access)?;
        let m = g.regs();
        m.write(if on { r.set } else { r.clear }, mask);
        let actual = m.read(r.set);
        g.verify().map_err(access)?;
        if actual & mask != if on { mask } else { 0 } {
            return Err(Fault::Component(coresight::Fault::Write(r.set.offset).into()).into());
        }
        Ok(())
    }
    /// Inject a software increment into enabled units. linux: bc_sw_inc_store.
    pub fn increment(&mut self, h: &(impl Barrier + ?Sized), bank: Bank, mask: u32) -> Result<()> {
        let caps = self.active(bank.dataset())?;
        if mask == 0 || mask & !caps.mask(bank) != 0 {
            return Err(Invalid::Counter.into());
        }
        let g = self.block.access(h).map_err(access)?;
        g.regs().write(bank.regs().increment, mask);
        g.verify().map_err(access)
    }
    /// Reset all counters in one active bank.
    pub fn reset(&mut self, h: &(impl Barrier + ?Sized), bank: Bank) -> Result<()> {
        self.command(h, bank, RESET)
    }
    /// Request a shadow capture for APB retrieval.
    pub fn capture(&mut self, h: &(impl Barrier + ?Sized), bank: Bank) -> Result<()> {
        self.command(h, bank, CAPTURE)
    }
    fn command(&mut self, h: &(impl Barrier + ?Sized), bank: Bank, bit: u32) -> Result<()> {
        self.active(bank.dataset())?;
        let g = self.block.access(h).map_err(access)?;
        let m = g.regs();
        let reg = bank.regs().ctrl;
        let value = read(m, reg).map_err(access)?;
        if bit == CAPTURE && value & APB == 0 {
            return Err(Invalid::Retrieval.into());
        }
        m.write(reg, value | bit);
        g.verify().map_err(access)
    }
    /// Read one captured value. Tenure hardware exposes 44 shadow
    /// slots, independent of the four programmable count units.
    pub fn shadow(&mut self, h: &(impl Barrier + ?Sized), bank: Bank, index: u8) -> Result<u64> {
        let caps = self.active(bank.dataset())?;
        if index
            >= match bank {
                Bank::Basic => caps.basic,
                Bank::Tenure => 44,
            }
        {
            return Err(Invalid::Counter.into());
        }
        let r = bank.regs();
        let g = self.block.access(h).map_err(access)?;
        let m = g.regs();
        if read(m, r.ctrl).map_err(access)? & APB == 0 {
            return Err(Invalid::Retrieval.into());
        }
        let slot = usize::from(index);
        let value = pair(
            m.read(r.shadow_lo.at(slot, 4)),
            m.read(r.shadow_hi.at(slot, 4)),
        );
        g.verify().map_err(access)?;
        Ok(value)
    }
    /// Sample the overflow words. Optionally clear only observed bits.
    pub fn overflow(&mut self, h: &(impl Barrier + ?Sized), ack: bool) -> Result<Overflow> {
        self.active(Datasets::BC | Datasets::TC)?;
        let active = self.datasets();
        let g = self.block.access(h).map_err(access)?;
        let m = g.regs();
        let mut result = Overflow::default();
        if active.contains(Datasets::BC) {
            result.basic = m.read(TPDM_BC_OVSR);
        }
        if active.contains(Datasets::TC) {
            result.tenure = m.read(TPDM_TC_OVSR_GP);
            result.implementation = m.read(TPDM_TC_OVSR_IMPL);
        }
        g.verify().map_err(access)?;
        if ack {
            for (reg, v) in [
                (TPDM_BC_OVSR, result.basic),
                (TPDM_TC_OVSR_GP, result.tenure),
                (TPDM_TC_OVSR_IMPL, result.implementation),
            ] {
                if v != 0 {
                    m.write(reg, v);
                }
            }
            g.verify().map_err(access)?;
        }
        Ok(result)
    }
    /// Select and read one CMB or MCMB word. linux: cmb_read_ctl_reg_store.
    pub fn sample(&mut self, h: &(impl Barrier + ?Sized), lane: u8, high: bool) -> Result<u32> {
        self.published()?;
        let sel = wire::cmb_selector(self.datasets().contains(Datasets::MCMB), lane, high)?;
        let g = self.block.access(h).map_err(access)?;
        let m = g.regs();
        checked(m, TPDM_CMB_READCTL, sel, 15).map_err(access)?;
        let value = m.read(TPDM_CMB_READVAL);
        g.verify().map_err(access)?;
        Ok(value)
    }
    /// Emit a caller-supplied CMB marker.
    pub fn mark(&mut self, h: &(impl Barrier + ?Sized), value: u32) -> Result<()> {
        self.published()?;
        let g = self.block.access(h).map_err(access)?;
        g.regs().write(TPDM_CMB_MARKR, value);
        g.verify().map_err(access)
    }
}

const fn pair(lo: u32, hi: u32) -> u64 {
    lo as u64 | ((hi as u64) << 32)
}
