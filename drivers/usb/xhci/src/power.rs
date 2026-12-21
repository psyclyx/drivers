//! Controller save/restore, root port suspend and USB 2 resume signalling.
//!
//! [`SavedState`] and [`SuspendedPorts`] are caller-owned. Serialize the
//! whole sequence with command submission, transfer submission and IRQ
//! servicing. Keep all buffers including scratchpads pinned. Stop device
//! endpoints before [`Controller::suspend_ports`]. Gate clocks only after
//! [`Controller::suspend`] and restore them before [`Controller::resume`].
//! A retained resume keeps slot state. Resume ports and restart endpoints
//! on links that still retain a slot. Check [`Portsc::retains_slot`]
//! first. After a controller reset rebuild rings, slots and hubs.

use crate::{
    CommandRing, Controller, Error, Fault, Invalid, LinkState, Port, Portsc, Quirks, Result, Wait,
    regs::{
        CONFIG, CRCR, Config, DCBAAP, DNCTRL, Erdp, Iman, Imod, InterrupterRegs as Ir, USBCMD,
        USBSTS, Usbcmd, Usbsts,
    },
};
use hw::{Diag, DmaBuffer, Fence, Hal, Mmio, Sleep, wait};

/// Result of restoring controller power.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Resume {
    /// Controller running again. Link wake may already be pending.
    Retained,
    /// Controller reset and halted. Recreate software state before
    /// programming, re-enumerating and submitting new work.
    Reset,
}

#[derive(Debug, Clone, Copy)]
struct InterrupterImage {
    size: u32,
    base: u64,
    dequeue: Erdp,
    iman: Iman,
    imod: Imod,
}

/// A single-use suspend image of the operational registers and
/// interrupters `0..N`. Choose `N` to include every programmed interrupter.
#[derive(Debug)]
pub struct SavedState<const N: usize = 1> {
    command: Usbcmd,
    notify: u32,
    dcbaa: u64,
    config: Config,
    crcr: u64,
    interrupters: [InterrupterImage; N],
    valid: bool,
    reset: bool,
}

impl<const N: usize> SavedState<N> {
    /// Space for one snapshot. Keep this with the controller owner.
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            command: Usbcmd(0),
            notify: 0,
            dcbaa: 0,
            config: Config(0),
            crcr: 0,
            interrupters: [InterrupterImage {
                size: 0,
                base: 0,
                dequeue: Erdp(0),
                iman: Iman(0),
                imod: Imod(0),
            }; N],
            valid: false,
            reset: false,
        }
    }
    /// A completed save can be consumed by [`Controller::resume`].
    #[must_use]
    pub const fn saved(&self) -> bool {
        self.valid
    }

    /// The host has a known save problem or a reset-on-resume quirk.
    #[must_use]
    pub const fn needs_reset(&self) -> bool {
        self.valid && self.reset
    }
}

impl<M: Mmio> Controller<M> {
    // linux: xhci.c xhci_save_registers(). Preserve pending interrupts
    // by masking write-one-to-clear bits on restore.
    fn snapshot<const N: usize>(&self, image: &mut SavedState<N>) -> Result<()> {
        let op = self.op();
        image.command = op.read(USBCMD);
        image.notify = op.read(DNCTRL);
        image.dcbaa = op.read(DCBAAP);
        image.config = op.read(CONFIG);
        for (n, ir) in image.interrupters.iter_mut().enumerate() {
            let regs = self.interrupter_window(self.mmio(), n as u16);
            ir.size = regs.read(Ir::ERSTSZ);
            ir.base = regs.read(Ir::ERSTBA);
            ir.dequeue = regs.read(Ir::ERDP).without(Erdp::EHB);
            ir.iman = regs.read(Ir::IMAN).without(Iman::IP);
            ir.imod = regs.read(Ir::IMOD);
        }
        let status = self.checked_status()?;
        if status.is_set(Usbsts::HCE) || status.is_set(Usbsts::HSE) {
            return Err(Fault::ControllerError.into());
        }
        Ok(())
    }

    // linux: xhci.c xhci_restore_registers(), xhci_set_cmd_ring_deq().
    fn restore<const N: usize>(&self, image: &SavedState<N>) {
        let op = self.op();
        op.write(USBCMD, image.command);
        op.write(DNCTRL, image.notify);
        self.write64(DCBAAP.offset, image.dcbaa);
        op.write(CONFIG, image.config);
        for (n, ir) in image.interrupters.iter().enumerate() {
            let regs = self.interrupter_window(self.mmio(), n as u16);
            regs.write(Ir::ERSTSZ, ir.size);
            if self.quirks().contains(Quirks::WRITE_64_HI_LO) {
                regs.write32(Ir::ERSTBA.offset + 4, (ir.base >> 32) as u32);
                regs.write32(Ir::ERSTBA.offset, ir.base as u32);
            } else {
                regs.write(Ir::ERSTBA, ir.base);
            }
            regs.write(Ir::ERDP, ir.dequeue);
            regs.write(Ir::IMAN, ir.iman);
            regs.write(Ir::IMOD, ir.imod);
        }
        self.write64(CRCR.offset, image.crcr);
    }

    /// Halt, reset the empty command ring, snapshot visible registers
    /// and save hidden controller state via CSS. Requires suspended root
    /// hubs and a masked external interrupt source. A failed or cancelled
    /// save after clearing Run/Stop requires host recovery before reuse.
    /// linux: `xhci.c xhci_suspend` and `xhci_clear_command_ring`.
    pub async fn suspend<D: DmaBuffer, const N: usize>(
        &self,
        h: &(impl Hal + ?Sized),
        commands: &mut CommandRing<D>,
        image: &mut SavedState<N>,
    ) -> Result<()> {
        if N == 0 || N > usize::from(self.capabilities().max_interrupters()) || image.valid {
            return Err(Invalid::SuspendImage.into());
        }
        if commands.outstanding() != 0 || commands.is_stopped() {
            return Err(Invalid::Busy.into());
        }
        let q = self.quirks();
        let t = self.timeouts();
        if q.contains(Quirks::SUSPEND_DELAY) {
            wait::delay(h, t.suspend_delay).await;
        }
        let command = self.usbcmd();
        if command.0 == u32::MAX {
            return Err(Error::Gone);
        }
        if !command.is_set(Usbcmd::RS) {
            return Err(Invalid::Halted.into());
        }
        self.op().write(USBCMD, command.without(Usbcmd::RS));
        let halt = if q.contains(Quirks::SLOW_SUSPEND) {
            t.slow_suspend_halt
        } else {
            t.suspend_halt
        };
        self.handshake(h, Wait::Halted, USBSTS, Usbsts::HCH, true, halt)
            .await?;
        commands.reset();
        image.crcr = commands.crcr_value();
        h.fence(Fence::DmaWrite);
        self.write64(CRCR.offset, image.crcr);
        self.snapshot(image)?;
        self.op().write(USBCMD, image.command.with(Usbcmd::CSS, 1));
        let saved = self
            .handshake(h, Wait::Save, USBSTS, Usbsts::SSS, false, t.save)
            .await;
        let status = self.checked_status()?;
        if status.is_set(Usbsts::HCE) || status.is_set(Usbsts::HSE) {
            return Err(Fault::ControllerError.into());
        }
        let sre = status.is_set(Usbsts::SRE);
        image.reset = match saved {
            Ok(_) => sre || q.contains(Quirks::RESET_ON_RESUME),
            Err(Error::Timeout { .. }) if !sre && q.contains(Quirks::SNPS_BROKEN_SUSPEND) => true,
            Err(e) => return Err(e),
        };
        image.valid = true;
        Ok(())
    }

    async fn lost_power(&self, h: &(impl Hal + ?Sized)) -> Result<Resume> {
        self.halt(h).await?;
        if self.quirks().contains(Quirks::ZERO_64B_REGS) {
            self.zero_64b_regs(h).await;
        }
        self.reset(h).await?;
        Ok(Resume::Reset)
    }

    /// Consume this controller's image after power and clock restoration.
    /// When the context was lost, reset the host and return [`Resume::Reset`].
    /// Do not reuse a partially restored image after an error or cancellation.
    /// linux: `xhci.c xhci_resume`.
    pub async fn resume<const N: usize>(
        &self,
        h: &(impl Hal + ?Sized),
        image: &mut SavedState<N>,
        power_lost: bool,
    ) -> Result<Resume> {
        if !image.valid || N > usize::from(self.capabilities().max_interrupters()) {
            return Err(Invalid::SuspendImage.into());
        }
        image.valid = false;
        if power_lost || image.reset {
            return self.lost_power(h).await;
        }
        let t = self.timeouts();
        let status = self.wait_ready(h).await?;
        if !status.is_set(Usbsts::HCH) {
            return Err(Invalid::NotHalted.into());
        }
        h.fence(Fence::DmaWrite);
        self.restore(image);
        self.op().write(USBCMD, image.command.with(Usbcmd::CRS, 1));
        let status = self
            .handshake(h, Wait::Restore, USBSTS, Usbsts::RSS, false, t.restore)
            .await?;
        if status.is_set(Usbsts::SRE) || status.is_set(Usbsts::HCE) || status.is_set(Usbsts::HSE) {
            return self.lost_power(h).await;
        }
        self.op().write(USBCMD, image.command.with(Usbcmd::RS, 1));
        self.handshake(h, Wait::Running, USBSTS, Usbsts::HCH, false, t.resume)
            .await?;
        Ok(Resume::Retained)
    }
}

/// Physical root port IDs from 1 to 255. USB 2 and USB 3 share this space.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PortSet([u64; 4]);
impl PortSet {
    /// Bit for a physical port.
    #[must_use]
    pub fn contains(&self, port: u8) -> bool {
        self.0[usize::from(port >> 6)] & (1_u64 << (port & 63)) != 0
    }
    /// All bits clear.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.0 == [0; 4]
    }
    pub(crate) fn insert(&mut self, port: u8) {
        self.0[usize::from(port >> 6)] |= 1_u64 << (port & 63);
    }
}

/// Tracks partially suspended buses for unwind. Also remembers an
/// interrupted USB 2 resume with the primary interrupter disabled.
#[derive(Debug, Default)]
pub struct SuspendedPorts {
    touched: PortSet,
    suspended: PortSet,
    masked: bool,
}
impl SuspendedPorts {
    /// Links put into U3 by this suspend operation.
    #[must_use]
    pub const fn suspended(&self) -> PortSet {
        self.suspended
    }
    /// At least one port has changed and needs resume processing.
    #[must_use]
    pub fn pending(&self) -> bool {
        !self.touched.is_empty()
    }
}

/// Select link-change wake polarity while preserving unrelated flags.
/// linux: `xhci-hub.c xhci_bus_suspend`.
#[must_use]
pub fn wake_bits(v: Portsc, enabled: bool) -> Portsc {
    let connected = v.is_set(Portsc::CCS);
    v.neutral()
        .with(Portsc::WCE, u32::from(enabled && !connected))
        .with(Portsc::WDE, u32::from(enabled && connected))
        .with(Portsc::WOE, u32::from(enabled))
}

impl<M: Mmio> Port<'_, M> {
    /// Read PORTSC, reporting removal separately from a live port.
    pub fn checked(&self) -> Result<Portsc> {
        let v = self.read();
        if v.0 == u32::MAX {
            Err(Error::Gone)
        } else {
            Ok(v)
        }
    }
    fn idle(v: Portsc, wake: bool) -> Result<bool> {
        if v.is_set(Portsc::OCA)
            || v.resetting()
            || wake && v.is_set(Portsc::CSC)
            || matches!(v.link_state(), LinkState::Resume | LinkState::Recovery)
        {
            return Err(Invalid::Busy.into());
        }
        Ok(v.is_enabled()
            && matches!(
                v.link_state(),
                LinkState::U0 | LinkState::U1 | LinkState::U2
            ))
    }

    pub(crate) async fn wait_active(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<Portsc> {
        wait::until(
            h,
            Wait::U0,
            self.ctrl.timeouts().link_resume,
            || match self.checked() {
                Ok(v) if v.is_enabled() && v.link_state() != LinkState::U0 => None,
                other => Some(other),
            },
        )
        .await?
    }

    // linux: xhci_bus_resume(). In USB 2 the host first drives Resume
    // for USB_RESUME_TIMEOUT, then strobes U0 and consumes only PLC.
    async fn resume_link(&self, h: &(impl Sleep + Diag + ?Sized), suspended: bool) -> Result<bool> {
        let v = self.checked()?;
        let mut next = wake_bits(v, false);
        // linux: xhci_port_missing_cas_quirk(). Polling or Compliance
        // with no presence indication needs a warm reset on these hosts.
        if !v.resetting()
            && self.ctrl.quirks().contains(Quirks::MISSING_CAS)
            && self.is_usb3()
            && !v.is_set(Portsc::CCS)
            && !v.is_set(Portsc::CAS)
            && matches!(
                v.link_state(),
                LinkState::Polling | LinkState::ComplianceMode
            )
        {
            self.write(next.with(Portsc::WPR, 1));
            self.checked()?;
            return Ok(false);
        }
        if !suspended || !v.is_enabled() {
            self.write(next);
            self.checked()?;
            return Ok(false);
        }
        let usb2 = !self.is_usb3();
        let resume = matches!(v.link_state(), LinkState::U3 | LinkState::Resume);
        if resume && (v.link_state() == LinkState::U3 || !usb2) {
            let state = if usb2 {
                LinkState::Resume
            } else {
                LinkState::U0
            };
            next = next
                .with(Portsc::PLS, u32::from(state.bits()))
                .with(Portsc::LWS, 1);
        }
        self.write(next);
        if resume && usb2 {
            wait::delay(h, self.ctrl.timeouts().resume_signal).await;
            let v = self.checked()?;
            if !v.is_enabled() {
                return Ok(false);
            }
            self.write(
                v.neutral()
                    .with(Portsc::PLC, 1)
                    .with(Portsc::PLS, 0)
                    .with(Portsc::LWS, 1),
            );
        }
        let v = self.wait_active(h).await?;
        if v.is_set(Portsc::PLC) {
            self.write(v.neutral().with(Portsc::PLC, 1));
        }
        Ok(self.checked()?.is_enabled())
    }
}

impl<M: Mmio> Controller<M> {
    /// Suspend both root hubs after stopping active endpoints. Supply the
    /// allowed wake mask per port, including any platform exceptions.
    /// A failed partial operation can be unwound with [`Self::resume_ports`].
    /// linux: `xhci-hub.c xhci_bus_suspend`.
    pub async fn suspend_ports(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        ports: &mut SuspendedPorts,
        mut wake: impl FnMut(u8) -> bool,
    ) -> Result<()> {
        if ports.pending() {
            return Err(Invalid::Busy.into());
        }
        let ids = 1..=self.capabilities().max_ports();
        let mut enabled = PortSet::default();
        for id in ids.clone().rev() {
            let p = self.port(id);
            if wake(id) {
                enabled.insert(id);
            }
            let v = if p.is_usb3() {
                p.wait_link_trained(h).await?
            } else {
                p.checked()?
            };
            Port::<M>::idle(v, enabled.contains(id))?;
        }
        for id in ids.clone().rev() {
            let p = self.port(id);
            let v = p.checked()?;
            let mut next = wake_bits(v, enabled.contains(id));
            if Port::<M>::idle(v, enabled.contains(id))? {
                next = next
                    .with(Portsc::PLS, u32::from(LinkState::U3.bits()))
                    .with(Portsc::LWS, 1);
                ports.suspended.insert(id);
            }
            ports.touched.insert(id);
            p.write(next);
            let got = p.checked()?;
            let mask = Portsc::WCE.mask() | Portsc::WDE.mask() | Portsc::WOE.mask();
            if (next.0 ^ got.0) & mask != 0 {
                return Err(Fault::LinkPower.into());
            }
        }
        if !ports.suspended.is_empty() {
            wait::delay(h, self.timeouts().suspend_settle).await;
            for id in ids.filter(|&id| ports.suspended.contains(id)) {
                let p = self.port(id);
                wait::until(h, Wait::U3, self.timeouts().link_resume, || {
                    match p.checked() {
                        Ok(v) if !v.is_enabled() || v.link_state() == LinkState::Resume => {
                            Some(Err(Invalid::Busy.into()))
                        }
                        Ok(v) if v.link_state() != LinkState::U3 => None,
                        Ok(_) => Some(Ok(())),
                        Err(e) => Some(Err(e)),
                    }
                })
                .await??;
            }
        }
        Ok(())
    }

    /// Check for a pending wake, including a USB 2 Resume link state.
    /// linux: `xhci.c xhci_pending_portevent`.
    pub fn pending_port_event(&self) -> Result<bool> {
        if self.checked_status()?.is_set(Usbsts::PCD) {
            return Ok(true);
        }
        for id in 1..=self.capabilities().max_ports() {
            let v = self.port(id).checked()?;
            if v.0 & Portsc::CHANGE_MASK != 0
                || v.link_state() == LinkState::Resume
                || v.is_set(Portsc::CAS)
            {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Wait for a delayed SuperSpeed wake after runtime resume.
    pub async fn wait_port_event(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        wait::until(h, Wait::Wake, self.timeouts().wake_event, || {
            match self.pending_port_event() {
                Ok(true) => Some(Ok(())),
                Ok(false) => None,
                Err(e) => Some(Err(e)),
            }
        })
        .await?
    }

    async fn resume_links(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        ports: &SuspendedPorts,
    ) -> Result<PortSet> {
        let mut active = PortSet::default();
        for id in (1..=self.capabilities().max_ports()).rev() {
            if ports.touched.contains(id)
                && self
                    .port(id)
                    .resume_link(h, ports.suspended.contains(id))
                    .await?
            {
                active.insert(id);
            }
        }
        Ok(active)
    }

    /// Clear wake enables, finish USB 2 resume signalling and return the
    /// enabled links that left U3. A different device may have trained
    /// on the same port. Check [`Portsc::retains_slot`] before ringing
    /// endpoints belonging to a retained slot.
    /// linux: `xhci-hub.c xhci_bus_resume`.
    pub async fn resume_ports(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        ports: &mut SuspendedPorts,
    ) -> Result<PortSet> {
        let regs = self.interrupter_window(self.mmio(), 0);
        if !ports.masked
            && (1..=self.capabilities().max_ports())
                .any(|id| ports.suspended.contains(id) && !self.port(id).is_usb3())
        {
            let iman = regs.read(Ir::IMAN);
            if iman.0 == u32::MAX {
                return Err(Error::Gone);
            }
            if iman.is_set(Iman::IE) {
                ports.masked = true;
                regs.write(Ir::IMAN, iman.without(Iman::IE).without(Iman::IP));
            }
        }
        let result = self.resume_links(h, ports).await;
        if ports.masked {
            let iman = regs.read(Ir::IMAN);
            if iman.0 == u32::MAX {
                return Err(Error::Gone);
            }
            regs.write(Ir::IMAN, iman.with(Iman::IE, 1).without(Iman::IP));
            ports.masked = false;
            self.checked_status()?;
        }
        let active = result?;
        *ports = SuspendedPorts::default();
        Ok(active)
    }
}
