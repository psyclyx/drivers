//! Interrupt snapshots. `cam_csiphy_status_dmp` stages one W1C word
//! per status bank and `cam_csiphy_irq` pulses the global clear command.
use crate::{Controller, Error, Result, State, regs as r};
use hw::Mmio;

/// Raw link diagnostics. Consecutive snapshots are merged with OR.
#[derive(Default, Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// One byte per hardware status bank.
    pub status: [u8; 11],
}
impl Irq {
    /// No pending status.
    pub const EMPTY: Self = Self { status: [0; 11] };
    /// No bit was asserted.
    #[inline]
    #[must_use]
    pub fn is_empty(self) -> bool {
        self == Self::EMPTY
    }
    /// Fold in a second snapshot without losing earlier events.
    #[inline]
    pub fn merge(&mut self, other: Self) {
        for (bank, bits) in self.status.iter_mut().zip(other.status) {
            *bank |= bits;
        }
    }
}

pub(crate) fn masks<M: Mmio>(m: &M, mask: [u8; 11]) {
    for (i, bits) in mask.into_iter().enumerate() {
        m.write(r::IRQ_MASK.at(i, 4), u32::from(bits & r::MASK[i]));
    }
}

#[inline]
pub(crate) fn take<M: Mmio>(m: &M) -> Result<Irq> {
    let mut irq = Irq::EMPTY;
    for (i, v) in irq.status.iter_mut().enumerate() {
        let status = m.read(r::IRQ_STATUS.at(i, 4));
        if status == u32::MAX {
            return Err(Error::Gone);
        }
        *v = status as u8;
    }
    if !irq.is_empty() {
        for (i, v) in irq.status.into_iter().enumerate() {
            m.write(r::IRQ_CLEAR.at(i, 4), u32::from(v));
        }
        m.write(r::GLOBAL_IRQ_CMD, 1);
        m.write(r::GLOBAL_IRQ_CMD, 0);
    }
    Ok(irq)
}

/// Minimal mapping for the dedicated interrupt line.
#[derive(Debug, Clone)]
pub struct IrqHandle<M>(M);
impl<M: Mmio> IrqHandle<M> {
    /// Read and acknowledge every latched bank in bounded time.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        take(&self.0)
    }
}

impl<M: Mmio> Controller<M> {
    /// Return a clone of the mapping for interrupt context.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle(self.regs.clone())
    }

    /// Consume one acknowledged snapshot. A nonempty status is a
    /// diagnostic to be correlated with decoder errors.
    #[inline]
    pub fn on_irq(&mut self, snapshot: Result<Irq>) -> Result<bool> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        match snapshot {
            Err(Error::Gone) => {
                self.state = State::Gone;
                Err(Error::Gone)
            }
            Err(e) => Err(e),
            Ok(irq) => {
                self.pending.merge(irq);
                Ok(!irq.is_empty())
            }
        }
    }

    /// Service an unshared, polled status bank.
    #[inline]
    pub fn poll(&mut self) -> Result<bool> {
        match self.state {
            State::Ready | State::Running => self.on_irq(take(&self.regs)),
            State::Gone => Err(Error::Gone),
            _ => Err(crate::Invalid::State.into()),
        }
    }
    /// Return and clear all observed status since the previous call.
    #[inline]
    #[must_use]
    pub fn take_events(&mut self) -> Irq {
        core::mem::take(&mut self.pending)
    }
}
