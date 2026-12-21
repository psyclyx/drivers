//! Split interrupt service. All response DMA stays on the owner.
use crate::{
    Controller, Invalid, Result,
    ctrl::read,
    regs::{callisto as d, rio as t},
};
use gcip::image::Target;
use hw::{DmaBuffer, Mmio};

/// Captured interrupt sources.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Irq {
    target: Target,
    bits: u32,
}
impl Irq {
    /// An interrupt signalled new responses.
    #[inline]
    pub const fn responses(self) -> bool {
        self.bits & 1 != 0
    }
    /// Additional DSP source bits, excluding the response indication.
    #[inline]
    pub const fn auxiliary(self) -> u32 {
        self.bits & !1
    }
    /// Unmodified register contents.
    pub const fn bits(self) -> u32 {
        self.bits
    }
}

/// A clone of the register view without DMA or queue ownership.
pub struct IrqHandle<M> {
    regs: M,
    target: Target,
}
impl<M: Mmio> IrqHandle<M> {
    /// Read and acknowledge exactly the captured interrupt bits.
    /// linux: gxp_mailbox_chip_irq_handler and edgetpu_mailbox_irq_handler.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        take(&self.regs, self.target)
    }
}
#[inline]
pub(crate) fn take(m: &impl Mmio, target: Target) -> Result<Option<Irq>> {
    let (status, clear) = match target {
        Target::Dsp => (d::INTMSR1, d::INTCR1),
        Target::Tpu => (t::RESPONSE_STATUS, t::RESPONSE_CLEAR),
    };
    let bits = read(m, status)?;
    if bits == 0 {
        return Ok(None);
    }
    m.write(clear, if target == Target::Dsp { bits } else { 1 });
    read(m, status)?;
    Ok(Some(Irq { target, bits }))
}

impl<M: Mmio, D: DmaBuffer, const N: usize> Controller<M, D, N> {
    /// Create a top half for this window. Use only while powered.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
            target: self.cfg.port.target(),
        }
    }
    /// Record additional sources and indicate whether to drain replies.
    #[inline]
    pub fn on_irq(&mut self, irq: Irq) -> Result<bool> {
        self.running()?;
        if irq.target != self.cfg.port.target() {
            return Err(Invalid::Identity.into());
        }
        self.auxiliary |= irq.auxiliary();
        Ok(irq.responses())
    }
    /// Take pending DSP sources, coalescing repeated bits.
    #[inline]
    pub fn take_auxiliary(&mut self) -> u32 {
        core::mem::take(&mut self.auxiliary)
    }
}
