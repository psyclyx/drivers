//! The local APIC's two register interfaces behind one trait.
//!
//! The xAPIC is a 4 KiB MMIO page; the x2APIC is the same register file
//! as MSRs `0x800 + (offset >> 4)`, with a 64-bit `ICR`, a 32-bit ID, a
//! `SELF_IPI` register and no `DFR`, `ICR2` or delivery-status bit. Linux
//! switches between `native_apic_mem_*` and `native_apic_msr_*` through
//! `struct apic`; here [`LocalApic`](crate::LocalApic) is generic over a
//! [`Transport`] whose methods are plain accesses, and a new interface
//! is a new implementation of the trait and nothing else.
//!
//! Registers are named by their xAPIC offset in both modes (`apic_read(reg)`).

use pure_hw::Mmio;
use pure_hw::bits::Register;
use pure_hw::mmio::Reg;

use crate::msr::Msr;
use crate::regs::{
    APIC_DFR, APIC_EOI, APIC_EOI_ACK, APIC_ICR, APIC_ICR2, APIC_ID, APIC_LDR, APIC_LVR, Icr,
    x2apic_msr,
};
use crate::wire::icr::Ipi;

/// One local APIC's register interface.
pub trait Transport {
    /// x2APIC mode (32-bit IDs, MSR access, no ICR busy bit).
    fn is_x2apic(&self) -> bool;
    /// `apic_read(reg)`.
    fn read32(&self, reg: usize) -> u32;
    /// `apic_write(reg, v)`.
    fn write32(&self, reg: usize, value: u32);
    /// `apic_icr_write`: send `ipi`. `false` when the destination does not
    /// fit the interface (an APIC ID above 255 on an xAPIC).
    fn write_icr(&self, ipi: Ipi) -> bool;
    /// `apic_icr_read`: the low word and the destination (an APIC or
    /// logical ID, `ICR2 >> 24` on an xAPIC).
    fn read_icr(&self) -> (Icr, u32);
    /// `apic_eoi()`.
    #[inline(always)]
    fn eoi(&self) {
        self.write32(APIC_EOI.offset, APIC_EOI_ACK);
    }
    /// The APIC ID (`read_apic_id`: `physflat_get_apic_id` takes bits 31:24
    /// of an xAPIC's register, `x2apic_get_apic_id` all of it).
    #[inline]
    fn apic_id(&self) -> u32 {
        let v = self.read32(APIC_ID.offset);
        if self.is_x2apic() { v } else { v >> 24 }
    }
    /// Read a typed register.
    #[inline(always)]
    fn get<T: Register<Raw = u32>>(&self, reg: Reg<T>) -> T
    where
        Self: Sized,
    {
        T::from_raw(self.read32(reg.offset))
    }
    /// Write a typed register.
    #[inline(always)]
    fn set<T: Register<Raw = u32>>(&self, reg: Reg<T>, v: T)
    where
        Self: Sized,
    {
        self.write32(reg.offset, v.raw());
    }
}

impl<X: Transport + ?Sized> Transport for &X {
    #[inline(always)]
    fn is_x2apic(&self) -> bool {
        (**self).is_x2apic()
    }
    #[inline(always)]
    fn read32(&self, reg: usize) -> u32 {
        (**self).read32(reg)
    }
    #[inline(always)]
    fn write32(&self, reg: usize, value: u32) {
        (**self).write32(reg, value);
    }
    #[inline(always)]
    fn write_icr(&self, ipi: Ipi) -> bool {
        (**self).write_icr(ipi)
    }
    #[inline(always)]
    fn read_icr(&self) -> (Icr, u32) {
        (**self).read_icr()
    }
    #[inline(always)]
    fn eoi(&self) {
        (**self).eoi();
    }
    #[inline(always)]
    fn apic_id(&self) -> u32 {
        (**self).apic_id()
    }
}

/// The xAPIC MMIO page (`native_apic_mem_*`, "physical flat").
#[derive(Debug, Clone, Copy)]
pub struct XApic<M>(pub M);

impl<M: Mmio> Transport for XApic<M> {
    #[inline(always)]
    fn is_x2apic(&self) -> bool {
        false
    }
    #[inline(always)]
    fn read32(&self, reg: usize) -> u32 {
        self.0.read32(reg)
    }
    #[inline(always)]
    fn write32(&self, reg: usize, value: u32) {
        self.0.write32(reg, value);
    }
    /// `__default_send_IPI_dest_field` (`ICR2`, then `ICR`) or, for a
    /// shorthand, `__default_send_IPI_shortcut` (`ICR` only: "The
    /// destination field is ignored for short hand IPIs").
    #[inline]
    fn write_icr(&self, ipi: Ipi) -> bool {
        let Some((low, high)) = ipi.xapic() else {
            return false;
        };
        if ipi.dest.shorthand() == 0 {
            self.0.write32(APIC_ICR2.offset, high);
        }
        self.0.write32(APIC_ICR.offset, low);
        true
    }
    /// `native_apic_icr_read`: `ICR2` first, then `ICR`.
    #[inline]
    fn read_icr(&self) -> (Icr, u32) {
        let hi = self.0.read32(APIC_ICR2.offset);
        (Icr(self.0.read32(APIC_ICR.offset)), hi >> 24)
    }
}

/// The x2APIC MSR interface (`native_apic_msr_*`, "physical x2apic").
#[derive(Debug, Clone, Copy)]
pub struct X2Apic<R>(pub R);

impl<R: Msr> Transport for X2Apic<R> {
    #[inline(always)]
    fn is_x2apic(&self) -> bool {
        true
    }
    /// `native_apic_msr_read`: `APIC_DFR` does not exist and reads as all
    /// ones.
    #[inline(always)]
    fn read32(&self, reg: usize) -> u32 {
        if reg == APIC_DFR.offset {
            return u32::MAX;
        }
        self.0.rdmsr(x2apic_msr(reg)) as u32
    }
    /// `native_apic_msr_write`: `DFR`, `ID`, `LDR` and `LVR` are read-only
    /// (a write would fault) and are skipped.
    #[inline(always)]
    fn write32(&self, reg: usize, value: u32) {
        if reg == APIC_DFR.offset
            || reg == APIC_ID.offset
            || reg == APIC_LDR.offset
            || reg == APIC_LVR.offset
        {
            return;
        }
        self.0.wrmsr(x2apic_msr(reg), u64::from(value));
    }
    /// `weak_wrmsr_fence()` then one 64-bit `ICR` write
    /// (`x2apic_send_IPI`, `native_x2apic_icr_write`).
    #[inline(always)]
    fn write_icr(&self, ipi: Ipi) -> bool {
        self.0.wrmsr_fence();
        self.0.wrmsr(x2apic_msr(APIC_ICR.offset), ipi.x2apic());
        true
    }
    #[inline]
    fn read_icr(&self) -> (Icr, u32) {
        let v = self.0.rdmsr(x2apic_msr(APIC_ICR.offset));
        (Icr(v as u32), (v >> 32) as u32)
    }
    /// `native_apic_msr_eoi`.
    #[inline(always)]
    fn eoi(&self) {
        self.0
            .wrmsr(x2apic_msr(APIC_EOI.offset), u64::from(APIC_EOI_ACK));
    }
}
