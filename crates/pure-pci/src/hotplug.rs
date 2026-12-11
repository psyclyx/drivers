//! The register half of native PCIe hotplug (`hotplug/pciehp_hpc.c` and
//! the slot operations of `pciehp_ctrl.c`): a [`SlotPort`] is a downstream
//! port with slot registers. It writes `SLTCTL` with the
//! command-completed handshake (`pcie_write_cmd()`), powers the slot,
//! drives the indicators, acknowledges events (`pciehp_isr()`) and checks
//! the link after power-on (`pciehp_check_link_status()`).
//!
//! The decisions (button timer, which events power the slot on or off)
//! are the pure state machine [`crate::wire::hotplug::Slot`]; the caller
//! feeds it what [`SlotPort::poll_events`] returns and carries out its
//! [`Action`](crate::wire::hotplug::Action)s with the methods here. After
//! [`enable_slot`](SlotPort::enable_slot) succeeds the caller scans the
//! port's secondary bus ([`crate::enumerate::rescan_bridge`]) and assigns
//! the new functions ([`crate::assign::assign_below`]).

use pure_hw::{Hal, PciConfig, log};

use crate::caps::PcieCap;
use crate::ctrl::Timeouts;
use crate::error::{Error, Unsupported, Wait};
use crate::regs::{
    PCI_EXP_LNKCAP, PCI_EXP_LNKCAP_DLLLARC, PCI_EXP_LNKCTL, PCI_EXP_LNKCTL_LD, PCI_EXP_LNKSTA,
    PCI_EXP_LNKSTA_DLLLA, PCI_EXP_LNKSTA_LT, PCI_EXP_LNKSTA_NLW, PCI_EXP_SLTCAP, PCI_EXP_SLTCTL,
    PCI_EXP_SLTCTL_AIC, PCI_EXP_SLTCTL_PCC, PCI_EXP_SLTCTL_PIC, PCI_EXP_SLTCTL_PWR_OFF,
    PCI_EXP_SLTCTL_PWR_ON, PCI_EXP_SLTSTA, PCI_EXP_SLTSTA_CC, PCI_EXP_SLTSTA_EVENTS,
    PCI_EXP_SLTSTA_MRLSS, PCI_EXP_SLTSTA_PDS, PCI_EXP_SLTSTA_PFD,
};
use crate::wire::hotplug::{Indicator, IsrOutcome, SlotCaps, isr, notification_cmd};

/// A downstream port's slot (`struct controller` without the IRQ thread,
/// workqueue and locks). Holds the one piece of state the register
/// protocol needs: whether a slot command is outstanding.
#[derive(Debug, Clone, Copy)]
pub struct SlotPort<C> {
    cfg: C,
    exp: PcieCap,
    caps: SlotCaps,
    link_active_reporting: bool,
    cmd_busy: bool,
    timeouts: Timeouts,
}

impl<C: PciConfig> SlotPort<C> {
    /// The slot of the port behind `cfg` (`pcie_init()`'s reads). Refused
    /// unless the PCIe capability says the port implements a slot.
    pub fn new(cfg: C, exp: PcieCap, timeouts: Timeouts) -> Result<Self, Error> {
        if !exp.info.slot_implemented || !exp.port_type().is_downstream_port() {
            return Err(Error::Unsupported(Unsupported::Slot));
        }
        let sltcap = exp.read32(&cfg, PCI_EXP_SLTCAP);
        if sltcap == u32::MAX {
            return Err(Error::ControllerGone);
        }
        let lnkcap = exp.read32(&cfg, PCI_EXP_LNKCAP);
        Ok(Self {
            cfg,
            exp,
            caps: SlotCaps::decode(sltcap),
            link_active_reporting: lnkcap & PCI_EXP_LNKCAP_DLLLARC != 0,
            cmd_busy: false,
            timeouts,
        })
    }
    /// `PCI_EXP_SLTCAP` decoded.
    pub const fn caps(&self) -> SlotCaps {
        self.caps
    }
    /// The port's configuration space.
    pub const fn config(&self) -> &C {
        &self.cfg
    }
    /// A slot command is outstanding (`ctrl->cmd_busy`).
    pub const fn command_pending(&self) -> bool {
        self.cmd_busy
    }

    fn sltsta(&self) -> u16 {
        self.exp.read16(&self.cfg, PCI_EXP_SLTSTA)
    }

    /// `pcie_init()`'s last step: clear every latched event, so the first
    /// interrupt reports only what happens from now on. Returns whether
    /// the slot is occupied (`PDS`) for [`Slot::new`](crate::wire::hotplug::Slot::new).
    pub fn init(&mut self) -> bool {
        self.exp
            .write16(&self.cfg, PCI_EXP_SLTSTA, PCI_EXP_SLTSTA_EVENTS);
        self.card_present()
    }

    /// `pcie_wait_cmd()`: if a command is outstanding (and the slot
    /// reports completion at all), poll `SLTSTA.CC` and clear it.
    pub async fn wait_command<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        if self.caps.no_command_completed || !self.cmd_busy {
            self.cmd_busy = false;
            return Ok(());
        }
        let r = pure_hw::wait_for(
            hal,
            self.timeouts.slot_command,
            self.timeouts.slot_command_poll,
            || {
                let s = self.sltsta();
                if s == u16::MAX {
                    return Some(Err(Error::ControllerGone));
                }
                (s & PCI_EXP_SLTSTA_CC != 0).then_some(Ok(()))
            },
        )
        .await;
        self.cmd_busy = false;
        match r {
            Ok(Ok(())) => {
                self.exp
                    .write16(&self.cfg, PCI_EXP_SLTSTA, PCI_EXP_SLTSTA_CC);
                Ok(())
            }
            Ok(Err(e)) => Err(e),
            Err(t) => {
                log!(hal, Info, "pci: slot: Timeout on hotplug command");
                Err(Error::timed_out(Wait::CommandCompleted, t))
            }
        }
    }

    /// `pcie_do_write_cmd()`: wait out the previous command, replace the
    /// `mask` bits of `SLTCTL` with `cmd`, and (if `wait`) wait for this
    /// one. (Linux's `broken_cmd_compl` relaxation for the Intel CF118
    /// erratum is not applied: such ports time out here.)
    pub async fn write_cmd<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        cmd: u16,
        mask: u16,
        wait: bool,
    ) -> Result<(), Error> {
        self.wait_command(hal).await?;
        let orig = self.exp.read16(&self.cfg, PCI_EXP_SLTCTL);
        if orig == u16::MAX {
            log!(hal, Info, "pci: slot: no response from device");
            return Err(Error::NoResponse);
        }
        let new = (orig & !mask) | (cmd & mask);
        self.exp.write16(&self.cfg, PCI_EXP_SLTCTL, new);
        self.cmd_busy = !self.caps.no_command_completed;
        if wait {
            self.wait_command(hal).await?;
        }
        Ok(())
    }

    /// `pcie_enable_notification()`: link and presence (or button) events,
    /// plus the hotplug and command-completed interrupts unless the caller
    /// polls.
    pub async fn enable_notification<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        poll_mode: bool,
    ) -> Result<(), Error> {
        let (cmd, mask) = notification_cmd(self.caps, poll_mode);
        self.write_cmd(hal, cmd, mask, false).await
    }

    /// `pcie_disable_notification()`.
    pub async fn disable_notification<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        let (_, mask) = notification_cmd(self.caps, false);
        self.write_cmd(hal, 0, mask, false).await
    }

    /// `pciehp_set_indicators()`: `None` leaves an indicator alone; an
    /// indicator the slot lacks is skipped.
    pub async fn set_indicators<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        power: Option<Indicator>,
        attention: Option<Indicator>,
    ) -> Result<(), Error> {
        let mut cmd = 0;
        let mut mask = 0;
        if let Some(p) = power.filter(|_| self.caps.power_indicator) {
            cmd |= p.power_bits();
            mask |= PCI_EXP_SLTCTL_PIC;
        }
        if let Some(a) = attention.filter(|_| self.caps.attention_indicator) {
            cmd |= a.attention_bits();
            mask |= PCI_EXP_SLTCTL_AIC;
        }
        if mask == 0 {
            return Ok(());
        }
        self.write_cmd(hal, cmd, mask, false).await
    }

    /// `pciehp_card_present()`: `SLTSTA.PDS`.
    pub fn card_present(&self) -> bool {
        let s = self.sltsta();
        s != u16::MAX && s & PCI_EXP_SLTSTA_PDS != 0
    }
    /// `pciehp_check_link_active()`: `LNKSTA.DLLLA`.
    pub fn link_active(&self) -> bool {
        let s = self.exp.read16(&self.cfg, PCI_EXP_LNKSTA);
        s != u16::MAX && s & PCI_EXP_LNKSTA_DLLLA != 0
    }
    /// `pciehp_get_latch_status()`: the MRL is open (only with an MRL
    /// sensor).
    pub fn latch_open(&self) -> bool {
        self.caps.mrl_sensor && self.sltsta() & PCI_EXP_SLTSTA_MRLSS != 0
    }
    /// `pciehp_get_power_status()`: slot power on (`SLTCTL.PCC` clear).
    pub fn powered(&self) -> bool {
        self.exp.read16(&self.cfg, PCI_EXP_SLTCTL) & PCI_EXP_SLTCTL_PCC == 0
    }

    /// `pciehp_isr()` in poll mode: read `SLTSTA`, decide with
    /// [`isr`], acknowledge the events (RW1C). A completed command clears
    /// the outstanding-command flag. `None` if the port has gone.
    pub fn poll_events(&mut self, power_fault_detected: &mut bool) -> Option<IsrOutcome> {
        let s = self.sltsta();
        if s == u16::MAX {
            return None;
        }
        let out = isr(s, power_fault_detected);
        if out.ack != 0 {
            self.exp.write16(&self.cfg, PCI_EXP_SLTSTA, out.ack);
        }
        if out.command_completed {
            self.cmd_busy = false;
        }
        Some(out)
    }

    /// `pciehp_power_on_slot()`: clear a stale power fault, power on, and
    /// make sure the link is not disabled (`pciehp_link_enable()`).
    pub async fn power_on<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        if self.sltsta() & PCI_EXP_SLTSTA_PFD != 0 {
            self.exp
                .write16(&self.cfg, PCI_EXP_SLTSTA, PCI_EXP_SLTSTA_PFD);
        }
        self.write_cmd(hal, PCI_EXP_SLTCTL_PWR_ON, PCI_EXP_SLTCTL_PCC, true)
            .await?;
        self.exp
            .clear16(&self.cfg, PCI_EXP_LNKCTL, PCI_EXP_LNKCTL_LD);
        Ok(())
    }

    /// `pciehp_power_off_slot()`.
    pub async fn power_off<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        self.write_cmd(hal, PCI_EXP_SLTCTL_PWR_OFF, PCI_EXP_SLTCTL_PCC, true)
            .await
    }

    /// `pciehp_check_link_status()` up to the device check: wait for the
    /// link (`pcie_wait_for_link()`: `DLLLA`, then
    /// [`Timeouts::link_settle`]; without link-active reporting, the
    /// whole [`Timeouts::link`] plus the settle time), wait for presence,
    /// and refuse an untrained link.
    pub async fn check_link<H: Hal + ?Sized>(&self, hal: &H) -> Result<(), Error> {
        if self.link_active_reporting {
            let r = pure_hw::wait_for(hal, self.timeouts.link, self.timeouts.link_poll, || {
                let s = self.exp.read16(&self.cfg, PCI_EXP_LNKSTA);
                (s != u16::MAX && s & PCI_EXP_LNKSTA_DLLLA != 0).then_some(())
            })
            .await;
            if r.is_err() {
                log!(hal, Info, "pci: slot: No link");
                return Err(Error::LinkDown);
            }
            hal.sleep(self.timeouts.link_settle).await;
        } else {
            hal.sleep(self.timeouts.link + self.timeouts.link_settle)
                .await;
        }
        let _ = pure_hw::wait_for(
            hal,
            self.timeouts.presence,
            self.timeouts.presence_poll,
            || self.card_present().then_some(()),
        )
        .await;
        let lnk = self.exp.read16(&self.cfg, PCI_EXP_LNKSTA);
        if lnk & PCI_EXP_LNKSTA_LT != 0 || lnk & PCI_EXP_LNKSTA_NLW == 0 {
            log!(hal, Info, "pci: slot: Cannot train link: status {lnk:#06x}");
            return Err(Error::LinkDown);
        }
        Ok(())
    }

    /// `__pciehp_enable_slot()` + `board_added()` up to configuring the
    /// device: refuse with the latch open, power on, blink, wait for the
    /// link, refuse after a power fault. On failure the slot is turned off
    /// again (`set_slot_off()`). The caller then checks function 0 answers,
    /// scans and configures the bus, and sets the indicators with
    /// [`Slot::board_added_indicators`](crate::wire::hotplug::Slot::board_added_indicators).
    pub async fn enable_slot<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        power_fault_detected: &mut bool,
    ) -> Result<(), Error> {
        if self.latch_open() {
            log!(hal, Info, "pci: slot: Latch open");
            return Err(Error::LatchOpen);
        }
        if self.caps.power_controller {
            *power_fault_detected = false;
            self.power_on(hal).await?;
        }
        self.set_indicators(hal, Some(Indicator::Blink), None)
            .await?;
        let r = match self.check_link(hal).await {
            Ok(()) if *power_fault_detected || self.sltsta() & PCI_EXP_SLTSTA_PFD != 0 => {
                log!(hal, Error, "pci: slot: Power fault");
                Err(Error::PowerFault)
            }
            r => r,
        };
        if r.is_err() {
            self.set_slot_off(hal).await?;
        }
        r
    }

    /// `set_slot_off()`: power off (then wait [`Timeouts::slot_power_off`])
    /// and the power indicator off, attention on.
    async fn set_slot_off<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        if self.caps.power_controller {
            self.power_off(hal).await?;
            hal.sleep(self.timeouts.slot_power_off).await;
        }
        self.set_indicators(hal, Some(Indicator::Off), Some(Indicator::On))
            .await
    }

    /// `remove_board()` after the caller has unconfigured the functions:
    /// power off, wait, power indicator off.
    pub async fn disable_slot<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        if self.caps.power_controller {
            self.power_off(hal).await?;
            hal.sleep(self.timeouts.slot_power_off).await;
        }
        self.set_indicators(hal, Some(Indicator::Off), None).await
    }
}
