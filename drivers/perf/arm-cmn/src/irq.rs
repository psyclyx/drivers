//! Overflow acknowledgement. linux: arm_cmn_handle_irq().
use crate::{
    Invalid, Result,
    mesh::Domain,
    regs::{DOMAINS, DT_PMOVSR, DT_PMOVSR_CLR, OVERFLOWS, read},
};
use hw::Mmio;
/// Per-domain raw overflow bits. Counters 0 through 7 and cycles in bit 8.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Irq {
    /// Captured before write-one-to-clear acknowledgement.
    pub overflow: [u16; DOMAINS],
}
impl Irq {
    /// No overflow belongs to this PMU.
    #[inline]
    #[must_use]
    pub fn empty(self) -> bool {
        self.overflow.iter().all(|s| *s == 0)
    }
    pub(crate) fn pending(self, global: [u8; DOMAINS]) -> bool {
        global
            .iter()
            .zip(self.overflow)
            .any(|(&n, v)| n <= 8 && v & (1 << n) != 0)
    }
}
/// Independent register handle for a shared or per-domain interrupt.
#[derive(Clone)]
pub struct IrqHandle<M> {
    m: M,
    base: [u32; DOMAINS],
    count: u8,
}
impl<M: Mmio> IrqHandle<M> {
    pub(crate) fn new(m: M, domains: &[Domain]) -> Self {
        let mut base = [0; DOMAINS];
        for (d, offset) in domains.iter().zip(&mut base) {
            *offset = d.base;
        }
        Self {
            m,
            base,
            count: domains.len() as u8,
        }
    }
    #[inline]
    fn acknowledge(&self, i: usize) -> Result<u16> {
        let b = self.base[i] as usize;
        let status = read(&self.m, DT_PMOVSR.at(b, 1))? & OVERFLOWS;
        if status != 0 {
            self.m.write(DT_PMOVSR_CLR.at(b, 1), status);
        }
        Ok(status as u16)
    }
    /// Dedicated line. Leave other domains untouched.
    #[inline]
    pub fn take_domain(&self, domain: u8) -> Result<Irq> {
        if domain >= self.count {
            return Err(Invalid::Domain.into());
        }
        let mut irq = Irq::default();
        irq.overflow[domain as usize] = self.acknowledge(domain as usize)?;
        Ok(irq)
    }
    /// Shared line. Capture and acknowledge all attached DTCs.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        let mut irq = Irq::default();
        for (i, slot) in irq.overflow[..self.count as usize].iter_mut().enumerate() {
            *slot = self.acknowledge(i)?;
        }
        Ok(irq)
    }
}
