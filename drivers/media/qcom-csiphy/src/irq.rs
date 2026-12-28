//! Interrupt snapshots. `cam_csiphy_status_dmp` stages one W1C word
//! per status bank and `cam_csiphy_irq` pulses the global clear command.
use crate::{Controller, Error, Result, State, regs as r};
use hw::{Mmio, Reg};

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

/// Where a revision keeps its status banks.
#[derive(Debug)]
pub(crate) struct Banks {
    pub(crate) mask: Reg<u32>,
    pub(crate) clear: Reg<u32>,
    pub(crate) status: Reg<u32>,
    pub(crate) command: Reg<u32>,
}
/// CSIPHY 1.2.5.
pub(crate) const BANKS: Banks = Banks {
    mask: r::IRQ_MASK,
    clear: r::IRQ_CLEAR,
    status: r::IRQ_STATUS,
    command: r::GLOBAL_IRQ_CMD,
};

pub(crate) fn masks<M: Mmio>(m: &M, b: &Banks, mask: [u8; 11]) {
    for (i, bits) in mask.into_iter().enumerate() {
        m.write(b.mask.at(i, 4), u32::from(bits & r::MASK[i]));
    }
}

#[inline]
pub(crate) fn take<M: Mmio>(m: &M, b: &Banks) -> Result<Irq> {
    let mut irq = Irq::EMPTY;
    for (i, v) in irq.status.iter_mut().enumerate() {
        let status = m.read(b.status.at(i, 4));
        if status == u32::MAX {
            return Err(Error::Gone);
        }
        *v = status as u8;
    }
    if !irq.is_empty() {
        for (i, v) in irq.status.into_iter().enumerate() {
            m.write(b.clear.at(i, 4), u32::from(v));
        }
        m.write(b.command, 1);
        m.write(b.command, 0);
    }
    Ok(irq)
}

/// Fold a snapshot into the owner's pending status.
#[inline]
pub(crate) fn accept(state: &mut State, pending: &mut Irq, snapshot: Result<Irq>) -> Result<bool> {
    if *state == State::Gone {
        return Err(Error::Gone);
    }
    match snapshot {
        Err(Error::Gone) => {
            *state = State::Gone;
            Err(Error::Gone)
        }
        Err(e) => Err(e),
        Ok(irq) => {
            pending.merge(irq);
            Ok(!irq.is_empty())
        }
    }
}

/// Minimal mapping for the dedicated interrupt line.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    banks: &'static Banks,
}
impl<M: Mmio> IrqHandle<M> {
    pub(crate) const fn new(regs: M, banks: &'static Banks) -> Self {
        Self { regs, banks }
    }
    /// Read and acknowledge every latched bank in bounded time.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        take(&self.regs, self.banks)
    }
}

impl<M: Mmio> Controller<M> {
    /// Return a clone of the mapping for interrupt context.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle::new(self.regs.clone(), &BANKS)
    }

    /// Consume one acknowledged snapshot. A nonempty status is a
    /// diagnostic to be correlated with decoder errors.
    #[inline]
    pub fn on_irq(&mut self, snapshot: Result<Irq>) -> Result<bool> {
        accept(&mut self.state, &mut self.pending, snapshot)
    }

    /// Service an unshared, polled status bank.
    #[inline]
    pub fn poll(&mut self) -> Result<bool> {
        match self.state {
            State::Ready | State::Running => self.on_irq(take(&self.regs, &BANKS)),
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
