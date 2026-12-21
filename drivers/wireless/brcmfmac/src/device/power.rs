//! Mailboxes, optional in-band wake and PCI D3 handshake.
//! linux: `dhd_pcie.c` dhdpcie_send_mb_data, dhdpcie_handle_mb_data,
//! dhdpcie_bus_suspend and dhdpcie_bus_resume.
use super::{Completion, Device, Poll, Ring};
use crate::{
    Error, Fault, Features, Invalid, Result, State, Unsupported, Wait, Wake,
    wire::message::Submission,
};
use hw::{Barrier, Diag, DmaBuffer, Mmio, Sleep, lifecycle::enter, wait::Paced};

hw::flags! {
    /// Device-to-host mailbox indications.
    pub struct Mailbox(u32){
        /// Firmware is ready for PCI D3.
        D3_ACK=0,"d3-ack";
        /// Device requests deep sleep.
        SLEEP=1,"ds-enter";
        /// Device has left deep sleep.
        AWAKE=2,"ds-exit";
        /// Device reports host sleep exit.
        D0_ACK=3,"host-sleep-exit";
        /// Firmware halted.
        HALT=28,"fw-halt";
        /// A trap record follows.
        EXTENDED=29,"extended-trap";
    }
}

/// Runtime deep sleep and PCI suspend are independent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Power {
    /// No sleep outstanding.
    Active,
    /// Host deasserted in-band device wake.
    Released,
    /// A device sleep request awaits a host answer.
    Requested,
    /// Device sleep granted.
    Asleep,
    /// Device wake asserted, waiting for the exit note.
    Waking,
    /// D3 confirmed.
    D3,
    /// Fatal firmware error.
    Halted,
}
impl Power {
    pub(super) const fn allows_data(self) -> bool {
        matches!(self, Self::Active)
    }
}
const D3: u32 = 1;
const ACK: u32 = 2;
const NAK: u32 = 4;
const RELEASE: u32 = 0x20;
const ASSERT: u32 = 0x40;

impl<M: Mmio, B: DmaBuffer> Device<'_, M, B> {
    /// Current mailbox state.
    pub const fn power(&self) -> Power {
        self.power
    }
    pub(super) fn received(&mut self, message: Mailbox) -> Result<()> {
        if message.contains(Mailbox::HALT) {
            self.power = Power::Halted;
            return Err(Fault::Halt.into());
        }
        if message.contains(Mailbox::AWAKE) {
            self.power = Power::Active;
        }
        if message.contains(Mailbox::SLEEP) && matches!(self.power, Power::Active | Power::Released)
        {
            self.power = Power::Requested;
        }
        if message.contains(Mailbox::D3_ACK) && self.ctrl.state == State::Suspending {
            self.power = Power::D3;
        }
        Ok(())
    }
    /// Consume a legacy shared-memory mailbox if present. In-band
    /// mailboxes arrive as [`Completion::Mailbox`] on the control ring.
    pub fn take_mailbox(&mut self) -> Result<Mailbox> {
        self.poll_ready()?;
        let s = &self.layout()?.shared;
        if !s.features.contains(Features::MAILBOX) {
            return Ok(Mailbox::NONE);
        }
        let addr = s.mailbox[1];
        let bits = self.ctrl.tcm.read32((addr - self.ctrl.window()) as usize);
        if bits == u32::MAX {
            return Err(Error::Gone);
        }
        let message = Mailbox(bits);
        if bits != 0 {
            self.ctrl.put32(addr, 0);
            self.confirm_mailbox()?;
            self.received(message)?;
        }
        Ok(message)
    }
    // A posted notification cannot be rolled back if the final
    // read fails. Retain all mappings, and forbid subsequent submissions.
    fn confirm_mailbox(&mut self) -> Result<()> {
        let result = self.ctrl.presence();
        if result.is_err() {
            self.power = Power::Halted;
            self.pending = 0;
        }
        result
    }
    async fn send(&mut self, h: &(impl Barrier + Sleep + Diag + ?Sized), bits: u32) -> Result<()> {
        let shared = &self.layout()?.shared;
        if !shared.features.contains(Features::MAILBOX) {
            self.check_retained()?;
            self.submit(h, 0, Submission::mailbox(bits))?;
            return self.confirm_mailbox();
        }
        let addr = shared.mailbox[0];
        self.check_trap(h)?;
        let mut wait = Paced::start(h, Wait::Mailbox, self.ctrl.cfg.timeouts.mailbox);
        loop {
            let previous = self.ctrl.tcm.read32((addr - self.ctrl.window()) as usize);
            if previous == u32::MAX {
                return Err(Error::Gone);
            }
            if previous == 0 {
                wait.ready(());
                break;
            }
            wait.not_yet(previous).await?;
        }
        self.check_retained()?;
        self.ctrl.put32(addr, bits);
        self.ctrl.ready(h);
        self.confirm_mailbox()
    }

    fn idle(&self) -> bool {
        self.art.is_none()
            && !self.art_busy
            && !self.direct.pending()
            && self.ranging.is_none()
            && self.ioctl.is_none()
            && self.batches.iter().all(Option::is_none)
            && !self.flows.iter().any(super::Flow::busy)
    }

    /// Release external device wake while idle. A failure after releasing
    /// the domain leaves [`Power::Asleep`] and can be recovered with
    /// [`Self::wake_external`]. Park polling before calling.
    pub fn allow_external_sleep<P: Copy>(
        &mut self,
        signals: &crate::Signals<P>,
        g: &mut (impl gpio::Gpio<Pin = P, Error: hw::error::BusError> + ?Sized),
    ) -> Result<()> {
        if self.active()?.wake != Wake::External || signals.device.is_none() {
            return Err(Unsupported::Wake.into());
        }
        if !self.idle() {
            return Err(Invalid::Busy.into());
        }
        self.check_retained()?;
        self.power = Power::Asleep;
        self.ctrl.release_domain()?;
        signals.device_wake(g, false)
    }

    /// Assert external wake and acquire the backplane before allowing
    /// further submissions. Repeating this is safe after cancellation.
    pub async fn wake_external<P: Copy>(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        signals: &crate::Signals<P>,
        g: &mut (impl gpio::Gpio<Pin = P, Error: hw::error::BusError> + ?Sized),
    ) -> Result<()> {
        if self.ctrl.state != State::Running
            || self.layout()?.wake != Wake::External
            || !matches!(self.power, Power::Asleep | Power::Waking)
        {
            return Err(Invalid::State.into());
        }
        self.power = Power::Waking;
        signals.device_wake(g, true)?;
        self.ctrl.domain(h).await?;
        self.check_retained()?;
        self.power = Power::Active;
        Ok(())
    }

    /// Let firmware initiate deep sleep. Wait for a device request
    /// before granting it via [`Self::answer_sleep`].
    pub async fn allow_sleep(&mut self, h: &(impl Barrier + Sleep + Diag + ?Sized)) -> Result<()> {
        if self.active()?.wake != Wake::InBand {
            return Err(Unsupported::Ipc.into());
        }
        if !self.idle() {
            return Err(Invalid::Busy.into());
        }
        self.send(h, RELEASE).await?;
        self.power = Power::Released;
        Ok(())
    }
    /// Answer an unsolicited or requested deep sleep indication.
    /// Rejecting it is valid even with active traffic.
    pub async fn answer_sleep(
        &mut self,
        h: &(impl Barrier + Sleep + Diag + ?Sized),
        accept: bool,
    ) -> Result<()> {
        if self.power != Power::Requested || self.ctrl.state != State::Running {
            return Err(Invalid::State.into());
        }
        if accept {
            if self.layout()?.wake != Wake::InBand {
                return Err(Unsupported::Ipc.into());
            }
            if !self.idle() {
                return Err(Invalid::Busy.into());
            }
        }
        self.send(h, if accept { ACK } else { NAK }).await?;
        self.power = if accept { Power::Asleep } else { Power::Active };
        if accept {
            self.ctrl.release_domain()?;
        }
        Ok(())
    }
    // Hand every control completion to the owner even while waiting
    // for a power transition. Keep one deadline across all messages.
    async fn wait_power(
        &mut self,
        h: &(impl Barrier + Sleep + Diag + ?Sized),
        want: Power,
        mut notify: impl FnMut(Completion),
    ) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Sleep, self.ctrl.cfg.timeouts.sleep);
        loop {
            let bits = self.take_mailbox()?;
            if !bits.is_empty() {
                notify(Completion::Mailbox(bits));
            }
            if self.power == want {
                wait.ready(());
                return Ok(());
            }
            if let Poll::Item(item) = self.poll(h, Ring::Control)? {
                notify(item);
            }
            if self.power == want {
                wait.ready(());
                return Ok(());
            }
            if self.power == Power::Requested {
                self.send(h, NAK).await?;
                self.power = Power::Active;
            }
            self.ctrl.presence()?;
            wait.not_yet_unread().await?;
        }
    }
    /// Assert in-band wake. A granted sleep requires an exit note.
    /// Deliver unrelated control completions to `notify` in order.
    pub async fn wake(
        &mut self,
        h: &(impl Barrier + Sleep + Diag + ?Sized),
        notify: impl FnMut(Completion),
    ) -> Result<()> {
        if self.ctrl.state != State::Running || self.layout()?.wake != Wake::InBand {
            return Err(Invalid::State.into());
        }
        match self.power {
            Power::Requested => return self.answer_sleep(h, false).await,
            Power::Released => {
                self.send(h, ASSERT).await?;
                self.power = Power::Active;
                return Ok(());
            }
            Power::Asleep => {
                self.ctrl.domain(h).await?;
                self.send(h, ASSERT).await?;
                self.power = Power::Waking;
            }
            Power::Waking => {}
            Power::Active => return Ok(()),
            Power::D3 | Power::Halted => return Err(Invalid::State.into()),
        }
        self.wait_power(h, Power::Active, notify).await
    }
    // A D3 acknowledgement has no transaction ID. Drain old control
    // traffic while D3_ACK is still advisory, before posting a new
    // request. Bound work to one ring, leaving a partially published
    // or continuously refilling ring for the owner's normal poll path.
    fn drain_control(
        &mut self,
        h: &(impl Barrier + ?Sized),
        notify: &mut impl FnMut(Completion),
    ) -> Result<()> {
        self.check_retained()?;
        self.check_trap(h)?;
        let bits = self.take_mailbox()?;
        if !bits.is_empty() {
            notify(Completion::Mailbox(bits));
        }
        for _ in 0..self.layout()?.arena.sizes[Ring::Control as usize] {
            match self.poll(h, Ring::Control)? {
                Poll::Item(item) => notify(item),
                Poll::Empty => return Ok(()),
                Poll::Pending => break,
            }
        }
        Err(Invalid::Busy.into())
    }

    /// Quiesce before platform PCI suspend. Keep all DMA mappings live.
    /// Resume through the same controller after restoring PCI state.
    /// On cancellation or timeout stop and reinitialize the device.
    /// If control traffic is pending (`Invalid::Busy`), poll and
    /// settle sleep requests before retrying.
    pub async fn suspend(
        &mut self,
        h: &(impl Barrier + Sleep + Diag + ?Sized),
        mut notify: impl FnMut(Completion),
    ) -> Result<()> {
        self.active()?;
        if !self.idle() {
            return Err(Invalid::Busy.into());
        }
        self.drain_control(h, &mut notify)?;
        if self.power == Power::Requested {
            self.answer_sleep(h, false).await?;
        }
        self.send(h, D3).await?;
        enter(h, &mut self.ctrl.state, State::Suspending);
        self.wait_power(h, Power::D3, notify).await?;
        self.ctrl.mailbox_mask(0)?;
        self.ctrl.release_domain()?;
        enter(h, &mut self.ctrl.state, State::Suspended);
        Ok(())
    }
    /// Save the active windows, type 0 function and conventional MSI
    /// configuration after the firmware D3 acknowledgment. Mask host
    /// interrupts beforehand. The host can now select D3hot and drop
    /// the root link. On error inspect [`crate::Controller::pci_saved`]
    /// and retry without losing the original settings.
    /// linux: dhd_pcie_linux.c dhdpcie_suspend_dev.
    pub fn save_pci(&mut self, p: &impl hw::PciConfig) -> Result<()> {
        self.ctrl.save_pci(p)
    }
    /// Restore the same function in D0 after the host has re-established
    /// its mappings. Retryable. Keep MSI delivery masked until [`Self::resume`].
    pub fn restore_pci(&mut self, p: &impl hw::PciConfig) -> Result<()> {
        self.ctrl.restore_pci(p)
    }
    /// Reassert backplane power and signal host ready. The caller
    /// restores the PCI function, interrupt route and external wake.
    pub async fn resume(&mut self, h: &(impl Barrier + Sleep + Diag + ?Sized)) -> Result<()> {
        if self.ctrl.state != State::Suspended || self.ctrl.pci_saved() {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.ctrl.state, State::Resuming);
        self.ctrl.domain(h).await?;
        self.check_trap(h)?;
        self.check_retained()?;
        self.ctrl.mailbox_mask(u16::MAX)?;
        if self.layout()?.shared.features.contains(Features::READY) {
            self.ctrl.ready(h);
            self.ctrl.presence()?;
        }
        self.power = Power::Active;
        enter(h, &mut self.ctrl.state, State::Running);
        Ok(())
    }
}
