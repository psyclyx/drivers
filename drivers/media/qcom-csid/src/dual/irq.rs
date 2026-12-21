//! Pair the IPP error domain while retaining independent raw event banks.
//! Linux `cam_tfe_csid_irq` and `cam_tfe_hw_mgr_handle_hw_sof`.
use super::Controller;
use crate::{Error, Events, Fault, Invalid, Path, Result, State, irq};
use hw::{Diag, Mmio};

/// One acknowledgement pass over the left and right CSIDs.
#[derive(Debug)]
pub struct Irq {
    epoch: u64,
    sides: [Result<irq::Irq>; 2],
}
impl Irq {
    /// Raw statuses, including removal errors, in left, right order.
    #[must_use]
    pub const fn sides(&self) -> &[Result<irq::Irq>; 2] {
        &self.sides
    }
    fn claim(self, epoch: u64) -> Result<[Result<irq::Irq>; 2]> {
        if self.epoch != epoch {
            return Err(Invalid::State.into());
        }
        Ok(self.sides)
    }
    /// Neither side has a pending event or removal.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.sides
            .iter()
            .all(|s| s.as_ref().is_ok_and(irq::Irq::is_empty))
    }
}

/// Capture both sides from a serialized handler for either receiver IRQ.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    epoch: u64,
    pair: [irq::IrqHandle<M>; 2],
}
impl<M: Mmio> IrqHandle<M> {
    /// Acknowledge both latches without sleeping. Deliver nonempty
    /// snapshots to the owner, including errors on either side.
    #[inline]
    #[must_use]
    pub fn take_irq(&self) -> Irq {
        Irq {
            epoch: self.epoch,
            sides: self.pair.each_ref().map(irq::IrqHandle::take_irq),
        }
    }
}

impl<M: Mmio> Controller<M> {
    /// Bind a fresh IRQ reader to the current streaming interval.
    pub fn irq_handle(&self) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        self.require(State::Running)?;
        Ok(IrqHandle {
            epoch: self.epoch,
            pair: self.pair.each_ref().map(crate::Controller::irq_handle),
        })
    }
    /// Handle independently delivered packet and path statuses. SOF and
    /// EOF can arrive in separate snapshots. The left path supplies the
    /// reference clock. A dropped or corrupt stripe fails the full pair.
    #[inline]
    pub fn on_irq(&mut self, h: &(impl Diag + ?Sized), snapshot: Irq) -> Result<[Events; 2]> {
        self.require(State::Running)?;
        let [a, b] = snapshot.claim(self.epoch)?;
        let left = self.pair[0].on_irq(h, a);
        let right = self.pair[1].on_irq(h, b);
        if left == Err(Error::Gone) || right == Err(Error::Gone) {
            return Err(self.fail(h, Error::Gone));
        }
        let events = [
            left.map_err(|e| self.fail(h, e))?,
            right.map_err(|e| self.fail(h, e))?,
        ];
        let path = Path::Ipp;
        if events.iter().any(|e| {
            !e.errors.is_empty() || !e.halted.is_empty() || e.irq.path[path as usize].dropped(path)
        }) {
            let [left, right] = events.map(|e| e.irq.path[path as usize].0);
            return Err(self.fail(h, Fault::Stripe { left, right }.into()));
        }
        Ok(events)
    }

    /// Acknowledge both receivers on the polling owner.
    #[inline]
    pub fn poll(&mut self, h: &(impl Diag + ?Sized)) -> Result<[Events; 2]> {
        self.require(State::Running)?;
        let sides = self.pair.each_ref().map(|c| irq::take(&c.regs, true));
        self.on_irq(
            h,
            Irq {
                epoch: self.epoch,
                sides,
            },
        )
    }
}
