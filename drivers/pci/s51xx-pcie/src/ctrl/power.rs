//! Endpoint power transitions and host-link notifications.
use super::{Controller, REQUIRED, State};
use crate::{Error, Fault, Invalid, Result, error::snapshot};
use hw::{Diag, Kind, Mmio, PciConfig, lifecycle::enter};

/// Transition requested from the PCI bus owner. The owner also
/// disables PME wake and enforces the bus-specific settling time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DState {
    /// D0 after root link recovery.
    D0,
    /// D3hot before the root link can sleep.
    D3Hot,
}
/// linux: s51xx_pcie_restore_state boot_on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Restore {
    /// Replay the first configuration at modem boot.
    Boot,
    /// Replay the last sleep configuration.
    Runtime,
}
/// Host link event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    /// Unexpected link outage.
    LinkDown,
    /// Outstanding PCIe access timed out.
    CompletionTimeout,
    /// Hardware recovery failed.
    RecoveryFailed,
}
/// Action for the serialized host power manager.
#[must_use]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Recovery {
    /// Endpoint was already inactive.
    Ignore,
    /// Reestablish the link and call [`Controller::resume`].
    Retry,
    /// Contain DMA and interrupts before reset or removal.
    Isolate,
}

fn power(err: Kind) -> Error {
    if err == Kind::Gone {
        Error::Gone
    } else {
        Fault::Power(err).into()
    }
}
impl<M: Mmio> Controller<M> {
    /// Save live function state and disable MSI, decoding and DMA.
    /// Stop new traffic, drain pending work, inhibit L1 substates and
    /// synchronize host interrupt delivery first. Retry a failed
    /// disable without overwriting the last good snapshot.
    pub fn save(&mut self, h: &(impl Diag + ?Sized), c: &(impl PciConfig + ?Sized)) -> Result<()> {
        if self.state != State::Saving {
            self.available()?;
            let (saved, _) = self.capture(c)?;
            if saved.command() & REQUIRED != REQUIRED {
                return Err(Fault::Command(saved.command()).into());
            }
            self.latest = Some(saved);
            self.invalidate();
            enter(h, &mut self.state, State::Saving);
        }
        self.latest
            .ok_or(Invalid::State)?
            .quiesce(c)
            .map_err(snapshot)?;
        self.failures = [0; 2];
        enter(h, &mut self.state, State::Saved);
        Ok(())
    }
    /// Save and request D3hot. The power callback must be bounded and
    /// idempotent. Retry from `Saved` after cancellation in that callback.
    pub async fn suspend(
        &mut self,
        h: &(impl Diag + ?Sized),
        c: &(impl PciConfig + ?Sized),
        set: &mut impl AsyncFnMut(DState) -> Result<(), Kind>,
    ) -> Result<()> {
        if self.state != State::Saved {
            self.save(h, c)?;
        }
        set(DState::D3Hot).await.map_err(power)?;
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }
    /// Restore after successful D0 entry. Reinstate host mappings and
    /// keep all interrupts masked before calling this. Retry a failed
    /// readback in `Restoring` without issuing any doorbells.
    pub fn restore(
        &mut self,
        h: &(impl Diag + ?Sized),
        c: &(impl PciConfig + ?Sized),
        which: Restore,
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Saved | State::Suspended | State::Lost | State::Restoring
        ) {
            return Err(Invalid::State.into());
        }
        let saved = match which {
            Restore::Boot => self.first,
            Restore::Runtime => self.latest,
        }
        .ok_or(Invalid::State)?;
        enter(h, &mut self.state, State::Restoring);
        saved.restore(c).map_err(snapshot)?;
        self.irq = Some(self.validate(&saved)?);
        self.latest = Some(saved);
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Request D0 then restore the selected snapshot. Link and MSI
    /// routing must be ready. Power callback requirements are the
    /// same as [`Self::suspend`].
    pub async fn resume(
        &mut self,
        h: &(impl Diag + ?Sized),
        c: &(impl PciConfig + ?Sized),
        which: Restore,
        set: &mut impl AsyncFnMut(DState) -> Result<(), Kind>,
    ) -> Result<()> {
        match self.state {
            State::Restoring => {}
            State::Suspended | State::Saved | State::Lost => {
                set(DState::D0).await.map_err(power)?;
            }
            _ => return Err(Invalid::State.into()),
        }
        self.restore(h, c, which)
    }
    /// Observe a host recovery event without touching the failed link.
    /// A successful intentional sleep renews both independent budgets.
    ///
    /// linux: s51xx_pcie_event_cb, s5100_poweroff_pcie.
    pub fn event(&mut self, h: &(impl Diag + ?Sized), event: Event) -> Recovery {
        match self.state {
            State::Stopped | State::New | State::Saved | State::Suspended => {
                return Recovery::Ignore;
            }
            State::Failed => return Recovery::Isolate,
            _ => {}
        }
        self.invalidate();
        let budget = match event {
            Event::LinkDown => Some((0, self.cfg.retries.link)),
            Event::CompletionTimeout => Some((1, self.cfg.retries.completion)),
            Event::RecoveryFailed => None,
        };
        if let Some((index, max)) = budget
            && self.latest.is_some()
            && self.failures[index] < max
        {
            self.failures[index] += 1;
            enter(h, &mut self.state, State::Lost);
            return Recovery::Retry;
        }
        enter(h, &mut self.state, State::Failed);
        Recovery::Isolate
    }
    fn detach(&mut self, h: &(impl Diag + ?Sized)) {
        self.invalidate();
        self.first = None;
        self.latest = None;
        self.failures = [0; 2];
        self.pending = None;
        enter(h, &mut self.state, State::Stopped);
    }
    /// Quiesce and release the endpoint. From `Starting` the host
    /// still owns the initial PCI setup and must undo it on abort.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized), c: &(impl PciConfig + ?Sized)) -> Result<()> {
        match self.state {
            State::Running | State::Saving => self.save(h, c)?,
            State::Lost | State::Failed | State::Restoring => return Err(Invalid::State.into()),
            _ => {}
        }
        self.detach(h);
        Ok(())
    }
    /// Forget all session state after the host has contained DMA,
    /// discarded messages, synchronized interrupts and isolated or
    /// removed the function. No PCI or BAR access.
    pub fn release_removed(&mut self, h: &(impl Diag + ?Sized)) {
        self.detach(h);
    }
}
