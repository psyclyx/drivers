//! Dual-role transitions. No consumer sees a role until reset, clock
//! synchronization and the DMA or host handoff are complete.
//! linux: core.c __dwc3_set_mode, dwc3_set_prtcap,
//! dwc3_suspend_common and dwc3_resume_common.
use super::{
    Controller, DrMode, Error, EventBuffer, GCTL, GCTL_PRTCAP_DEVICE, GUSB2PHYCFG, Gctl,
    Gusb2phycfg, HwMode, Invalid, Quirks, Result, Role, RoleChange, State, Unsupported, Wait,
    apply_susphy, begin_reset, check_susphy, finish_reset,
};
use crate::{
    Fault,
    regs::{DCTL, DSTS, Dctl, Dsts, GCTL_PRTCAP_HOST, GCTL_PRTCAP_OTG},
};
use hw::{Diag, DmaBuffer, Mmio, Sleep, lifecycle, wait};

/// The only asynchronous points in a core lifecycle operation. Retrying
/// waits for an issued reset or restarts a minimum delay. It never pulses
/// a second reset over an in-progress operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Progress {
    Idle,
    Init,
    Core(Role),
    Device,
    Suspend,
}

impl<M: Mmio> Controller<M> {
    /// Target of an interrupted OTG switch. Retry [`Self::set_role`]
    /// with that target and keep the event DMA mapping pinned.
    #[must_use]
    pub const fn switching_to(&self) -> Option<Role> {
        match self.progress {
            Progress::Core(role) => Some(role),
            Progress::Device => Some(Role::Device),
            _ => None,
        }
    }

    /// A retained host suspend is in its clock settling delay. Keep the
    /// clocks on and retry [`Self::suspend_host`] before removing power.
    #[must_use]
    pub const fn suspending_host(&self) -> bool {
        matches!(self.progress, Progress::Suspend)
    }

    /// Software acknowledgement after an external reset has halted both
    /// blocks and invalidated their register state. The owner first
    /// isolates DMA and retires all gadget and xHCI rings. Reinitialize
    /// with the same hardware and clocks using [`Self::init`].
    pub fn after_reset(&mut self, hal: &(impl Diag + ?Sized)) {
        self.progress = Progress::Idle;
        self.role = None;
        lifecycle::enter(hal, &mut self.state, State::New);
    }

    fn idle(&self) -> Result<bool> {
        match self.role {
            Some(Role::Device) => {
                let command = self.regs.read(DCTL);
                let status = self.regs.read(DSTS);
                if command.is_all_ones() || status.is_all_ones() {
                    return Err(Error::Gone);
                }
                if command.is_set(Dctl::RUN_STOP)
                    || command.is_set(Dctl::CSFTRST)
                    || !status.is_set(Dsts::DEVCTRLHLT)
                {
                    return Ok(false);
                }
                // EP0 commands precede Run/Stop, including the first
                // Start Transfer that hands the SETUP buffer to DMA.
                let enabled = self.regs.read(crate::regs::DALEPENA);
                if enabled == u32::MAX && self.regs.read(crate::regs::GSNPSID) == u32::MAX {
                    return Err(Error::Gone);
                }
                if enabled & 3 != 0 {
                    return Ok(false);
                }
                for i in 0..2 {
                    let cmd = self.regs.read(crate::regs::DEPCMD.at(i, 0x10));
                    if cmd.is_all_ones() {
                        return Err(Error::Gone);
                    }
                    if cmd.is_set(crate::regs::Depcmd::CMDACT) {
                        return Ok(false);
                    }
                }
                Ok(true)
            }
            Some(Role::Host) => self.host_idle(),
            None => Ok(true),
        }
    }
    pub(super) fn require_idle(&mut self, hal: &(impl Diag + ?Sized)) -> Result<()> {
        match self.idle() {
            Ok(true) => Ok(()),
            Ok(false) => Err(Invalid::TransferInFlight.into()),
            Err(e) => {
                self.fail(hal);
                Err(e)
            }
        }
    }

    fn gctl(&self) -> Result<Gctl> {
        let g = self.regs.read(GCTL);
        if g.is_all_ones() {
            Err(Error::Gone)
        } else {
            Ok(g)
        }
    }
    fn set_core_reset(&self, asserted: bool) -> Result<()> {
        let g = self.gctl()?;
        self.regs
            .write(GCTL, g.with(Gctl::CORESOFTRESET, u32::from(asserted)));
        if self.gctl()?.is_set(Gctl::CORESOFTRESET) != asserted {
            return Err(Fault::Protocol.into());
        }
        Ok(())
    }

    // Return the posted-write readback and whether this mode change
    // also cleared SUSPHY. All ones terminates the sequence immediately.
    fn select_mode(&self, mode: u32, ignore_susphy: bool) -> (Gctl, bool) {
        let g = self.regs.read(GCTL);
        if g.is_all_ones() {
            return (g, false);
        }
        let suspend = self.detected.hwparams.mode() == HwMode::Drd
            && !ignore_susphy
            && g.get(Gctl::PRTCAPDIR) != mode;
        if suspend && !self.write_susphy(false) {
            return (Gctl(u32::MAX), false);
        }
        self.regs.write(GCTL, g.with(Gctl::PRTCAPDIR, mode));
        (self.regs.read(GCTL), suspend)
    }
    fn write_susphy(&self, enable: bool) -> bool {
        apply_susphy(
            &self.regs,
            self.q(),
            self.detected.usb2_ports,
            self.detected.usb3_ports,
            enable,
        )
    }
    fn verify_susphy(&self, enable: bool) -> Result<()> {
        check_susphy(
            &self.regs,
            self.q(),
            self.detected.usb2_ports,
            self.detected.usb3_ports,
            enable,
        )
    }
    fn susphy(&self, enable: bool) -> Result<()> {
        if !self.write_susphy(enable) {
            return Err(Error::Gone);
        }
        self.verify_susphy(enable)
    }

    /// `dwc3_set_prtcap()` for low-level callers. Skips an unfinished
    /// transition. For removal and readback errors use
    /// [`Self::set_prtcap_checked`]. Neither method hands over a role.
    pub fn set_prtcap(&mut self, mode: u32, ignore_susphy: bool) {
        if self.progress == Progress::Idle {
            self.select_mode(mode, ignore_susphy);
        }
    }

    /// Change `GCTL.PRTCAPDIR` while both roles are quiescent, clearing
    /// PHY suspend enables before a DRD mode change unless suppressed.
    pub fn set_prtcap_checked(&mut self, mode: u32, ignore_susphy: bool) -> Result<()> {
        if self.progress != Progress::Idle {
            return Err(Invalid::WrongRole.into());
        }
        self.mode_checked(mode, ignore_susphy)
    }

    fn mode_checked(&self, mode: u32, ignore_susphy: bool) -> Result<()> {
        if !matches!(
            mode,
            GCTL_PRTCAP_HOST | GCTL_PRTCAP_DEVICE | GCTL_PRTCAP_OTG
        ) {
            return Err(Invalid::WrongRole.into());
        }
        let (g, cleared) = self.select_mode(mode, ignore_susphy);
        if g.is_all_ones() {
            return Err(Error::Gone);
        }
        if g.get(Gctl::PRTCAPDIR) != mode {
            return Err(Fault::Protocol.into());
        }
        if cleared {
            self.verify_susphy(false)?;
        }
        Ok(())
    }

    fn commit(
        &mut self,
        hal: &(impl Diag + ?Sized),
        result: Result<RoleChange>,
    ) -> Result<RoleChange> {
        self.progress = Progress::Idle;
        let (role, state) = match result {
            Ok(RoleChange::Host(_)) => (Some(Role::Host), State::Host),
            Ok(RoleChange::Device) => (Some(Role::Device), State::Device),
            Ok(RoleChange::Unchanged) => return result,
            Err(_) => (None, State::Failed),
        };
        self.role = role;
        lifecycle::enter(hal, &mut self.state, state);
        result
    }

    /// `dwc3_core_init_mode()`. A fixed role changes `PRTCAPDIR` directly.
    /// A role switch or cable notifier enters its default via
    /// [`Self::set_role`]. Retry an interrupted default switch with this
    /// method or [`Self::set_role`]. The internal ID-pin state machine is
    /// unsupported.
    pub async fn start<H, M2, D>(
        &mut self,
        hal: &H,
        ev: &mut EventBuffer<M2, D>,
    ) -> Result<RoleChange>
    where
        H: Sleep + Diag + ?Sized,
        M2: Mmio,
        D: DmaBuffer,
    {
        if self.state != State::Ready && self.switching_to().is_none() {
            return Err(Invalid::WrongRole.into());
        }
        let target = match self.detected.dr_mode {
            DrMode::Peripheral => Role::Device,
            DrMode::Host => Role::Host,
            DrMode::Otg | DrMode::Unknown => {
                if !(self.has(Quirks::USB_ROLE_SWITCH) || self.has(Quirks::EXTCON)) {
                    return Err(Unsupported::OtgBlock.into());
                }
                let role = if self.cfg.props.role_switch_default == DrMode::Host {
                    Role::Host
                } else {
                    Role::Device
                };
                return self.set_role(hal, role, ev).await;
            }
        };
        let result = self
            .mode_checked(target.prtcap(), false)
            .and_then(|()| match target {
                Role::Host => self.host_init().map(RoleChange::Host),
                Role::Device => Ok(RoleChange::Device),
            });
        self.commit(hal, result)
    }

    /// `__dwc3_set_mode()`. Stop the old gadget or xHCI owner first.
    /// A running device is rejected before detaching its event buffer.
    /// Older cores need `GCTL.CORESOFTRESET` held for the mode-switch
    /// delay. On cancellation the controller records the pending target
    /// and exposes no role until completion. Retry the same transition.
    /// On a hardware failure isolate DMA and reset the block.
    pub async fn set_role<H, M2, D>(
        &mut self,
        hal: &H,
        role: Role,
        ev: &mut EventBuffer<M2, D>,
    ) -> Result<RoleChange>
    where
        H: Sleep + Diag + ?Sized,
        M2: Mmio,
        D: DmaBuffer,
    {
        if self.detected.dr_mode != DrMode::Otg {
            return Err(Unsupported::Role.into());
        }
        let fresh = self.progress == Progress::Idle;
        if fresh {
            if !matches!(self.state, State::Ready | State::Host | State::Device) {
                return Err(Invalid::WrongRole.into());
            }
            if self.role == Some(role) {
                return Ok(RoleChange::Unchanged);
            }
        } else if self.switching_to() != Some(role) || self.state != State::Initializing {
            return Err(Invalid::WrongRole.into());
        }
        if role == Role::Device {
            ev.validate(&self.detected.hwparams)?;
        }
        if fresh {
            self.require_idle(hal)?;
            if self.role == Some(Role::Host) && !self.cfg.timeouts.host_exit.is_zero() {
                // Nothing has changed yet: a dropped wait starts over.
                wait::delay(hal, self.cfg.timeouts.host_exit).await;
            }
        }
        let old = self.role.take();
        if fresh {
            lifecycle::enter(hal, &mut self.state, State::Initializing);
        }
        let result = self.switch(hal, old, role, ev).await;
        self.commit(hal, result)
    }

    async fn switch<H, M2, D>(
        &mut self,
        hal: &H,
        old: Option<Role>,
        role: Role,
        ev: &mut EventBuffer<M2, D>,
    ) -> Result<RoleChange>
    where
        H: Sleep + Diag + ?Sized,
        M2: Mmio,
        D: DmaBuffer,
    {
        if self.progress == Progress::Idle {
            match old {
                Some(Role::Host) => self.susphy(true)?,
                Some(Role::Device) => ev.cleanup()?,
                None => {}
            }
            if old.is_some() && self.detected.version.role_switch_core_reset() {
                self.set_core_reset(true)?;
                self.progress = Progress::Core(role);
            }
        }
        if matches!(self.progress, Progress::Core(_)) {
            // linux: __dwc3_set_mode, wait for clock synchronization.
            wait::delay(hal, self.cfg.timeouts.mode_switch).await;
            self.set_core_reset(false)?;
        }
        if self.progress != Progress::Device {
            self.mode_checked(role.prtcap(), false)?;
            if role == Role::Host {
                return self.host_init().map(RoleChange::Host);
            }
            begin_reset(&self.regs)?;
            self.progress = Progress::Device;
        }
        finish_reset(hal, &self.regs, &self.detected.version, &self.cfg.timeouts).await?;
        ev.program()?;
        Ok(RoleChange::Device)
    }

    /// `dwc3_xhci_plat_start()` after the host has started. For checked
    /// readbacks use [`Self::host_started_checked`].
    pub fn host_started(&self) {
        if self.state == State::Host {
            self.write_susphy(true);
        }
    }

    /// Allow PHY suspend after xHCI has started and verify both PHY
    /// policies. Do not use during a pending sleep transition.
    pub fn host_started_checked(&self) -> Result<()> {
        if self.state != State::Host {
            return Err(Invalid::WrongRole.into());
        }
        self.susphy(true)
    }

    /// Runtime host suspend, after quiescing xHCI. A wrapper handling
    /// its own L2 handshake can skip this operation. Keep clocks on
    /// across a cancellation and retry the call.
    /// linux: dwc3_suspend_common.
    pub async fn suspend_host<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if self.state != State::Host && !self.suspending_host() {
            return Err(Invalid::WrongRole.into());
        }
        let force = self.has(Quirks::DIS_U2_SUSPHY) || self.has(Quirks::DIS_ENBLSLPM);
        if !self.suspending_host() {
            self.progress = Progress::Suspend;
            lifecycle::enter(hal, &mut self.state, State::Initializing);
            if let Err(e) = self.host_sleep(force, false) {
                return self.finish_state(hal, Err(e), State::HostSuspended);
            }
        }
        if force {
            wait::delay(hal, self.cfg.timeouts.host_suspend).await;
        }
        self.finish_state(hal, self.gctl().map(drop), State::HostSuspended)
    }

    /// Restore the USB 2 sleep policy after enabling the clocks and
    /// before resuming xHCI. linux: dwc3_resume_common.
    pub fn resume_host<H: Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if self.state != State::HostSuspended {
            return Err(Invalid::WrongRole.into());
        }
        self.finish_state(hal, self.host_sleep(false, true), State::Host)
    }

    fn finish_state(
        &mut self,
        hal: &(impl Diag + ?Sized),
        result: Result<()>,
        state: State,
    ) -> Result<()> {
        self.progress = Progress::Idle;
        if result.is_err() {
            self.role = None;
        }
        lifecycle::enter(
            hal,
            &mut self.state,
            if result.is_ok() { state } else { State::Failed },
        );
        result
    }

    fn host_sleep(&self, force: bool, resume: bool) -> Result<()> {
        for i in 0..usize::from(self.detected.usb2_ports) {
            let reg = GUSB2PHYCFG.at(i, 4);
            let mut v = self.regs.read(reg);
            if v.is_all_ones() {
                return Err(Error::Gone);
            }
            if force {
                v = v
                    .with(Gusb2phycfg::SUSPHY, 1)
                    .with(Gusb2phycfg::ENBLSLPM, 1);
            }
            if resume {
                if self.has(Quirks::DIS_U2_SUSPHY) {
                    v = v.without(Gusb2phycfg::SUSPHY);
                }
                if self.has(Quirks::DIS_ENBLSLPM) {
                    v = v.without(Gusb2phycfg::ENBLSLPM);
                }
            }
            if force || resume {
                self.regs.write(reg, v);
                let back = self.regs.read(reg);
                if back.is_all_ones() {
                    return Err(Error::Gone);
                }
                if [Gusb2phycfg::SUSPHY, Gusb2phycfg::ENBLSLPM]
                    .into_iter()
                    .any(|bit| v.get(bit) != back.get(bit))
                {
                    return Err(Fault::Protocol.into());
                }
            }
        }
        Ok(())
    }

    /// `dwc3_core_exit_mode()`. Drop the role by switching to device
    /// mode without changing PHY suspend bits. Check [`Self::state`]
    /// afterwards or use [`Self::exit_checked`] for a typed error.
    pub fn exit<H: Diag + ?Sized>(&mut self, hal: &H) {
        // linux: dwc3_core_exit_mode has no return value.
        hw::ignore(hal, Wait::ModeSwitch, self.exit_checked(hal));
    }

    /// Release a quiescent role, rejecting an incomplete transition.
    pub fn exit_checked<H: Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if self.progress != Progress::Idle {
            return Err(Invalid::WrongRole.into());
        }
        self.require_idle(hal)?;
        let r = self.mode_checked(GCTL_PRTCAP_DEVICE, true);
        self.finish_state(hal, r, State::Stopped)?;
        self.role = None;
        Ok(())
    }
}
