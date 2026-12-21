//! Exclusive modem function owner.
mod power;
pub use power::{DState, Event, Recovery, Restore};

use crate::{
    Doorbell, Error, Fault, Invalid, Irq, IrqHandle, Result, Source, Unsupported, Wait,
    error::snapshot, regs::DOORBELL, wire,
};
use core::time::Duration;
use hw::{
    Barrier, Bound, Diag, Fence, Hal, Mmio, PciConfig, PciKey, Sleep, Window,
    lifecycle::enter,
    pci::{PCI_COMMAND, SavedFunction, vendor},
    time::{ms, us},
    wait,
};

/// Memory decode and bus mastering. linux: pci_regs.h.
const REQUIRED: u16 = 6;

/// Configuration retry pace and posted-write backoff.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Repairing the command register after link recovery.
    pub command: Bound,
    /// Backoff before a confirmed unaccepted write can be issued again.
    pub doorbell: Duration,
}
impl Timeouts {
    /// linux: s51xx_pcie_send_doorbell_int. Linux retries the command
    /// immediately. The async path adds a short cooperative delay.
    pub const LINUX: Self = Self {
        command: Bound::new(ms(1), us(10)),
        doorbell: ms(1),
    };
}
/// Maximum attempts for one notification and one awake interval.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// PCI configuration writes per repair.
    pub command: u8,
    /// Doorbell writes, including the initial attempt.
    pub doorbell: u8,
    /// Unexpected link outages before isolating the device.
    pub link: u8,
    /// Completion timeouts before isolating the device.
    pub completion: u8,
}
impl Retries {
    /// linux: s51xx_pcie_send_doorbell_int, s51xx_pcie_event_cb.
    pub const LINUX: Self = Self {
        command: 10,
        doorbell: 100,
        link: 10,
        completion: 10,
    };
}
/// Immutable endpoint settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Exact key supplied by the host after enumeration.
    pub key: PciKey,
    /// BAR0 and notification address.
    pub doorbell: Doorbell,
    /// Conventional MSI vectors, independent of any dedicated queues.
    pub vectors: u8,
    /// Configuration polling limits.
    pub timeouts: Timeouts,
    /// Retry limits.
    pub retries: Retries,
}
impl Config {
    /// For a host-identified modem. A vendor match alone cannot
    /// distinguish a modem from other Samsung devices.
    ///
    /// linux: s51xx_pcie_init, request_pcie_int.
    pub const fn for_pci(key: PciKey, doorbell: Doorbell) -> Option<Self> {
        if key.id.vendor != vendor::SAMSUNG {
            return None;
        }
        Some(Self {
            key,
            doorbell,
            vectors: 4,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        })
    }
    fn check(&self) -> Result<()> {
        if self.key.id.vendor != vendor::SAMSUNG {
            return Err(Unsupported::Function.into());
        }
        if !wire::vectors(self.vectors) {
            return Err(Invalid::Vectors.into());
        }
        if self.retries.command == 0
            || self.retries.doorbell == 0
            || self.timeouts.command.poll.is_zero()
        {
            return Err(Invalid::Policy.into());
        }
        Ok(())
    }
}
/// Current function and notification state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Configured in software only.
    New,
    /// Initial identity, MSI and command checks.
    Starting,
    /// Configured and accepting notifications.
    Running,
    /// Runtime snapshot saved, disable still needs verification.
    Saving,
    /// Quiescent. May proceed to D3 or restore in D0.
    Saved,
    /// D3hot accepted by the bus.
    Suspended,
    /// Replaying a saved function in D0.
    Restoring,
    /// Unexpected link loss. Restore only after host recovery.
    Lost,
    /// Host isolation required.
    Failed,
    /// Detached.
    Stopped,
}
hw::staged! {State{New=>Attached,Starting=>Configured,Running=>Running,Saving=>Running,Saved=>Stopped,Suspended=>Stopped,Restoring=>Configured,Lost=>Failed,Failed=>Failed,Stopped=>Stopped}}

/// PCIe endpoint and its mapped BAR0.
#[must_use]
pub struct Controller<M> {
    db: Window<M>,
    cfg: Config,
    state: State,
    first: Option<SavedFunction>,
    latest: Option<SavedFunction>,
    irq: Option<IrqHandle>,
    epoch: u64,
    pending: Option<(u16, u8)>,
    failures: [u8; 2],
}
impl<M: Mmio> Controller<M> {
    /// Validate policy and bind a full BAR0 mapping. No I/O.
    pub fn new(bar: M, cfg: Config) -> Result<Self> {
        cfg.check()?;
        Ok(Self {
            db: Window::new(bar, cfg.doorbell.offset() as usize),
            cfg,
            state: State::New,
            first: None,
            latest: None,
            irq: None,
            epoch: 0,
            pending: None,
            failures: [0; 2],
        })
    }
    /// Current state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Fixed host settings.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The notification awaiting host reconciliation, and the
    /// number of writes issued so far.
    pub const fn pending(&self) -> Option<(u16, u8)> {
        self.pending
    }
    fn available(&self) -> Result<()> {
        match self.state {
            State::Running if self.pending.is_none() => Ok(()),
            State::Running => Err(Invalid::Pending.into()),
            State::Lost | State::Failed => Err(Fault::Link.into()),
            _ => Err(Invalid::State.into()),
        }
    }
    fn validate(&self, saved: &SavedFunction) -> Result<IrqHandle> {
        if saved.key() != self.cfg.key {
            return Err(Unsupported::Function.into());
        }
        if !self.cfg.doorbell.matches(
            saved.bar(0).ok_or(Fault::Bar)?,
            saved.bar(1).ok_or(Fault::Bar)?,
        ) {
            return Err(Fault::Bar.into());
        }
        IrqHandle::new(saved.msi(), self.cfg.vectors, self.epoch)
    }
    fn capture(&self, c: &(impl PciConfig + ?Sized)) -> Result<(SavedFunction, IrqHandle)> {
        let saved = SavedFunction::capture(c).map_err(snapshot)?;
        let irq = self.validate(&saved)?;
        Ok((saved, irq))
    }
    fn command(c: &(impl PciConfig + ?Sized)) -> Result<u16> {
        match c.read16(PCI_COMMAND) {
            u16::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }
    // linux: s51xx_pcie_send_doorbell_int. Never restore decode and
    // bus mastering for an unverified assignment. Clear the *write*
    // half of the adjacent W1C status register.
    async fn repair(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        c: &(impl PciConfig + ?Sized),
    ) -> Result<()> {
        let mut p = wait::Paced::start(h, Wait::Command, self.cfg.timeouts.command);
        for attempt in 1..=self.cfg.retries.command {
            let cmd = self.capture(c)?.0.command();
            if cmd & REQUIRED == REQUIRED {
                return p.ready(Ok(()));
            }
            c.write32(PCI_COMMAND, u32::from(cmd | REQUIRED));
            let value = Self::command(c)?;
            if value & REQUIRED == REQUIRED {
                return p.ready(Ok(()));
            }
            if attempt == self.cfg.retries.command {
                return Err(Fault::Command(value).into());
            }
            p.not_yet(value).await?;
        }
        Err(Invalid::Policy.into())
    }
    /// Verify BAR0 and MSI, enable memory and mastering if needed and
    /// record the first snapshot. Cancellation in `Starting` is resumable.
    /// The host must establish all DMA mappings before calling this.
    pub async fn start(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        c: &(impl PciConfig + ?Sized),
    ) -> Result<()> {
        if !matches!(self.state, State::New | State::Starting | State::Stopped) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Starting);
        let (mut saved, mut irq) = self.capture(c)?;
        if saved.command() & REQUIRED != REQUIRED {
            self.repair(h, c).await?;
            (saved, irq) = self.capture(c)?;
            if saved.command() & REQUIRED != REQUIRED {
                return Err(Fault::Command(saved.command()).into());
            }
        }
        self.first = Some(saved);
        self.latest = Some(saved);
        self.irq = Some(irq);
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// The currently active interrupt routing.
    pub fn irq_handle(&self) -> Result<IrqHandle> {
        self.irq.ok_or_else(|| Invalid::State.into())
    }
    /// Deliver a routed notification on the serialized owner. Old
    /// handles expire at quiesce, link loss and detach.
    pub fn on_irq(&self, irq: Irq) -> Result<Source> {
        if self.irq.is_some_and(|h| irq.belongs(h)) {
            Ok(irq.source())
        } else {
            Err(Invalid::Stale.into())
        }
    }
    fn invalidate(&mut self) {
        self.irq = None;
        self.epoch = self.epoch.wrapping_add(1);
    }
    fn post(&mut self, h: &(impl Barrier + ?Sized), number: u16, tries: u8) -> Result<()> {
        h.fence(Fence::DmaWrite);
        self.db.write(DOORBELL, wire::encode(number));
        if self.db.read(DOORBELL).0 == u32::MAX {
            self.pending = Some((number, tries));
            return Err(Error::Gone);
        }
        self.pending = None;
        Ok(())
    }
    /// Synchronously notify after publishing shared data. Requires a
    /// live host link and the original serialized configuration handle.
    /// A failed posted-write flush might follow a successful write.
    pub fn ring(
        &mut self,
        h: &(impl Barrier + ?Sized),
        c: &(impl PciConfig + ?Sized),
        number: u16,
    ) -> Result<()> {
        self.available()?;
        let cmd = Self::command(c)?;
        if cmd & REQUIRED != REQUIRED {
            return Err(Fault::Command(cmd).into());
        }
        self.post(h, number, 1)
    }
    /// As [`Self::ring`], repairing a disabled command word first.
    /// Cancellation during repair leaves the notification unsent.
    pub async fn send(
        &mut self,
        h: &(impl Hal + ?Sized),
        c: &(impl PciConfig + ?Sized),
        number: u16,
    ) -> Result<()> {
        match self.ring(h, c, number) {
            Err(Error::Device(Fault::Command(_))) => {
                self.repair(h, c).await?;
                self.ring(h, c, number)
            }
            result => result,
        }
    }
    /// Release an uncertain notification after external confirmation
    /// of acceptance, or after the host discards the entire CP session.
    pub fn reconcile(&mut self, number: u16) -> Result<()> {
        if self.pending.map(|(n, _)| n) != Some(number) {
            return Err(Invalid::Pending.into());
        }
        self.pending = None;
        Ok(())
    }
    /// Retry only after the peer or bus **positively** confirms that
    /// the posted write did not arrive and the link is live again.
    /// Cancellation before the next write preserves the same pending item.
    pub async fn retry_unaccepted(
        &mut self,
        h: &(impl Hal + ?Sized),
        c: &(impl PciConfig + ?Sized),
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let (number, tries) = self.pending.ok_or(Invalid::Pending)?;
        if tries >= self.cfg.retries.doorbell {
            return Err(Fault::Exhausted.into());
        }
        wait::delay(h, self.cfg.timeouts.doorbell).await;
        self.repair(h, c).await?;
        self.post(h, number, tries + 1)
    }
}
