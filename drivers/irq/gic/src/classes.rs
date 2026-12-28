//! Shared delivery of an SPI to the CPUs of a class.
//!
//! With `GICD_IROUTER.IRM` any CPU can take an SPI. A GIC-600, a GIC-700 or
//! the virtual GIC of Qualcomm's hypervisor can limit that to one of two
//! classes, such as the CPUs of one cluster. Which CPU is in which class is
//! up to secure firmware.
//!
//! linux: vendor drivers/soc/qcom/gic_intr_routing.c
use hw::Mmio;

use crate::regs::{GicdTyper, GicrCtlr, Irouter, bank, gicd, gicr};
use crate::wire::intid::cfg_reg;
use crate::{Distributor, Error, Invalid, Range, Redistributor, Result, Unsupported};

/// The CPUs that may take a shared SPI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Class {
    /// Those of class 0.
    Zero,
    /// Those of class 1.
    One,
    /// All of them.
    Both,
}

/// How a distributor takes the class of an SPI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClassRegs {
    /// `GICD_ICLAR<n>` of GIC-600 and GIC-700, two bits for each SPI.
    Bits,
    /// `GICD_SETCLASSR` of the virtual GIC, one write for each SPI.
    Set,
}
impl ClassRegs {
    /// By `GICD_IIDR` (`gic_quirks[]`).
    #[must_use]
    pub const fn for_iidr(iidr: u32) -> Option<Self> {
        match iidr & 0xff00_0fff {
            0x0200_043b | 0x0400_043b => Some(Self::Bits),
            0x4700_0070 => Some(Self::Set),
            _ => None,
        }
    }
}

/// `gic_do_class_update_physical`: a set bit keeps a class out.
pub(crate) const fn class_bits(class: Class) -> u32 {
    match class {
        Class::Zero => 0b10,
        Class::One => 0b01,
        Class::Both => 0b00,
    }
}
/// `gic_do_class_update_virtual`.
pub(crate) const fn set_value(intid: u32, class: Class) -> u32 {
    let class = match class {
        Class::Zero => 1 << 30,
        Class::One => 1 << 31,
        Class::Both => 3 << 30,
    };
    intid & 0x1fff | class
}

impl<M: Mmio> Distributor<M> {
    /// How this distributor takes classes, if it shares SPIs at all.
    pub fn classes(&self) -> Option<ClassRegs> {
        if self.typer().is_set(GicdTyper::NO1N) {
            return None;
        }
        ClassRegs::for_iidr(self.iidr().0)
    }
    /// Limit a shared SPI to a class. [`Distributor::route`] it to
    /// `Irouter::IRM` before: the class does nothing without that, and is
    /// refused. 16 SPIs share a register, so serialize this for all of
    /// them.
    pub fn set_class(&self, intid: u32, class: Class) -> Result<()> {
        let regs = self.classes().ok_or(Unsupported::Classes)?;
        if Range::of(intid) != Some(Range::Spi) {
            return Err(Invalid::NotRoutable { intid }.into());
        }
        if !Irouter(self.routing(intid)?).is_set(Irouter::IRM) {
            return Err(Invalid::NotShared { intid }.into());
        }
        match regs {
            ClassRegs::Set => {
                let v = set_value(intid, class);
                self.regs().write(gicd::SETCLASSR, v);
            }
            ClassRegs::Bits => {
                // Two bits for each interrupt, as in ICFGR.
                let (offset, _) = cfg_reg(bank::ICFGR, intid);
                let at = offset - bank::ICFGR + gicd::ICLAR.offset;
                let shift = intid % 16 * 2;
                let v = self.regs().read32(at);
                if v == u32::MAX && self.regs().read(gicd::CTLR).is_all_ones() {
                    return Err(Error::Gone);
                }
                let v = v & !(0b11 << shift) | class_bits(class) << shift;
                self.regs().write32(at, v);
            }
        }
        Ok(())
    }
}

impl<M: Mmio> Redistributor<M> {
    /// Let this CPU take shared SPIs, or not, as before it goes offline
    /// (`GICR_CTLR.DPG1NS`). For a physical GIC only.
    pub fn take_shared(&self, on: bool) -> Result<()> {
        let v = self.regs().read(gicr::CTLR);
        if v.is_all_ones() {
            return Err(Error::Gone);
        }
        let v = v.with(GicrCtlr::DPG1NS, (!on).into());
        self.regs().write(gicr::CTLR, v);
        Ok(())
    }
}
