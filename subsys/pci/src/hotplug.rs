//! The register half of native PCIe hotplug (`hotplug/pciehp_hpc.c` and
//! the slot operations of `pciehp_ctrl.c`): a [`SlotPort`] is a downstream
//! port with slot registers. It writes `SLTCTL` with the
//! command-completed handshake (`pcie_write_cmd()`), powers the slot,
//! drives the indicators, acknowledges events (`pciehp_isr()`) and checks
//! the link after power-on (`pciehp_check_link_status()`).
//!
//! The decisions (button timer, which events power the slot on or off)
//! are the pure state machine [`crate::wire::hotplug::Slot`]; the caller
//! feeds it what [`SlotPort::take_irq`] (or a [`SlotIrq`] in another
//! context) returns and carries out its
//! [`Action`](crate::wire::hotplug::Action)s with the methods here. After
//! [`enable_slot`](SlotPort::enable_slot) succeeds the caller scans the
//! port's secondary bus ([`crate::enumerate::rescan_bridge`]) and assigns
//! the new functions ([`crate::assign::assign_below`]).

use hw::pci::ConfigMmio;
use hw::wait::Waited;
use hw::{Diag, Field, PciConfig, Reg, Sleep, wait};

use crate::caps::PcieCap;
use crate::ctrl::Timeouts;
use crate::error::{Error, Fault, Unsupported, Wait};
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

/// The slot's interrupt context ([`SlotPort::irq_handle`]): the port's
/// configuration space and nothing else, so it can acknowledge slot
/// events while a long slot operation holds the [`SlotPort`].
#[derive(Debug, Clone, Copy)]
pub struct SlotIrq<C> {
    cfg: C,
    exp: PcieCap,
}

impl<C: PciConfig> SlotIrq<C> {
    /// `pciehp_isr()`: read `SLTSTA`, decide with [`isr`] and acknowledge
    /// the events (RW1C). `power_fault_detected` is the interrupt
    /// context's sticky flag (Linux's `ctrl->power_fault_detected`); the
    /// caller clears it when it powers the slot on again. `None` if the
    /// port has gone. `SLTSTA.CC` is left for
    /// [`SlotPort::wait_command`], which polls it.
    pub fn take_irq(&self, power_fault_detected: &mut bool) -> Option<IsrOutcome> {
        let s = self.exp.read16(&self.cfg, PCI_EXP_SLTSTA);
        if s == u16::MAX {
            return None;
        }
        let out = isr(s & !PCI_EXP_SLTSTA_CC, power_fault_detected);
        if out.ack != 0 {
            self.exp.write16(&self.cfg, PCI_EXP_SLTSTA, out.ack);
        }
        Some(out)
    }
}

impl<C: PciConfig> SlotPort<C> {
    /// The slot of the port behind `cfg` (`pcie_init()`'s reads). Refused
    /// unless the PCIe capability says the port implements a slot.
    pub fn new(cfg: C, exp: PcieCap, timeouts: Timeouts) -> Result<Self, Error> {
        if !exp.info.slot_implemented || !exp.port_type().is_downstream_port() {
            return Err(Unsupported::Slot.into());
        }
        let sltcap = exp.read32(&cfg, PCI_EXP_SLTCAP);
        if sltcap == u32::MAX {
            return Err(Error::Gone);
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
    /// A handle for the interrupt context.
    pub fn irq_handle(&self) -> SlotIrq<C>
    where
        C: Clone,
    {
        SlotIrq {
            cfg: self.cfg.clone(),
            exp: self.exp,
        }
    }
    /// [`SlotIrq::take_irq`] from the context that owns the slot.
    pub fn take_irq(&self, power_fault_detected: &mut bool) -> Option<IsrOutcome> {
        SlotIrq {
            cfg: &self.cfg,
            exp: self.exp,
        }
        .take_irq(power_fault_detected)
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
    /// reports completion at all), poll `SLTSTA.CC` under
    /// [`Timeouts::slot_command`] and clear it.
    pub async fn wait_command<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        if self.caps.no_command_completed || !self.cmd_busy {
            self.cmd_busy = false;
            return Ok(());
        }
        // SlotPort::new checked the slot registers are implemented, so the
        // raw read is pcie_capability_read_word()'s; all ones is Gone.
        let sltsta: Reg<u16> = Reg::new(usize::from(self.exp.at(PCI_EXP_SLTSTA)));
        let cc = Field::bit(PCI_EXP_SLTSTA_CC.trailing_zeros());
        let r = wait::bit(
            hal,
            Wait::CommandCompleted,
            &ConfigMmio::new(&self.cfg),
            sltsta,
            cc,
            true,
            self.timeouts.slot_command,
        )
        .await;
        self.cmd_busy = false;
        r?;
        self.exp
            .write16(&self.cfg, PCI_EXP_SLTSTA, PCI_EXP_SLTSTA_CC);
        Ok(())
    }

    /// `pcie_do_write_cmd()`: wait out the previous command, replace the
    /// `mask` bits of `SLTCTL` with `cmd`, and (if `wait`) wait for this
    /// one. (Linux's `broken_cmd_compl` relaxation for the Intel CF118
    /// erratum is not applied: such ports time out here.) `Gone` if
    /// `SLTCTL` reads all ones ("no response from device").
    pub async fn write_cmd<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        cmd: u16,
        mask: u16,
        wait: bool,
    ) -> Result<(), Error> {
        self.wait_command(hal).await?;
        let orig = self.exp.read16(&self.cfg, PCI_EXP_SLTCTL);
        if orig == u16::MAX {
            return Err(Error::Gone);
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
    /// plus the hotplug interrupt unless the caller polls
    /// ([`notification_cmd`]).
    pub async fn enable_notification<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        poll_mode: bool,
    ) -> Result<(), Error> {
        let (cmd, mask) = notification_cmd(self.caps, poll_mode);
        self.write_cmd(hal, cmd, mask, false).await
    }

    /// `pcie_disable_notification()`.
    pub async fn disable_notification<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<(), Error> {
        let (_, mask) = notification_cmd(self.caps, false);
        self.write_cmd(hal, 0, mask, false).await
    }

    /// `pciehp_set_indicators()`: `None` leaves an indicator alone; an
    /// indicator the slot lacks is skipped.
    pub async fn set_indicators<H: Sleep + Diag + ?Sized>(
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

    /// `pciehp_power_on_slot()`: clear a stale power fault, power on, and
    /// make sure the link is not disabled (`pciehp_link_enable()`).
    pub async fn power_on<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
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
    pub async fn power_off<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        self.write_cmd(hal, PCI_EXP_SLTCTL_PWR_OFF, PCI_EXP_SLTCTL_PCC, true)
            .await
    }

    /// `pciehp_check_link_status()` up to the device check: wait for the
    /// link (`pcie_wait_for_link()`: `DLLLA`, then
    /// [`Timeouts::link_settle`]; without link-active reporting, the
    /// whole [`Timeouts::link`] limit plus the settle time), wait for
    /// presence (whose timeout Linux ignores), and refuse an untrained
    /// link ([`Fault::LinkDown`]). A port whose `LNKSTA` or `SLTSTA` reads
    /// all ones has left the bus: [`Error::Gone`] at once, not a link that
    /// never trained after the whole bound.
    pub async fn check_link<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<(), Error> {
        let regs = ConfigMmio::new(&self.cfg);
        let lnksta: Reg<u16> = Reg::new(usize::from(self.exp.at(PCI_EXP_LNKSTA)));
        if self.link_active_reporting {
            let dllla = Field::bit(PCI_EXP_LNKSTA_DLLLA.trailing_zeros());
            let up = wait::bit(
                hal,
                Wait::LinkActive { active: true },
                &regs,
                lnksta,
                dllla,
                true,
                self.timeouts.link,
            )
            .await;
            match up {
                Ok(_) => {}
                Err(Waited::Gone { .. }) => return Err(Error::Gone),
                Err(Waited::TimedOut { .. }) => return Err(Fault::LinkDown.into()),
            }
            hal.sleep(self.timeouts.link_settle).await;
        } else {
            hal.sleep(self.timeouts.link.limit + self.timeouts.link_settle)
                .await;
        }
        let sltsta: Reg<u16> = Reg::new(usize::from(self.exp.at(PCI_EXP_SLTSTA)));
        let pds = Field::bit(PCI_EXP_SLTSTA_PDS.trailing_zeros());
        let present = wait::bit(
            hal,
            Wait::Presence,
            &regs,
            sltsta,
            pds,
            true,
            self.timeouts.presence,
        )
        .await;
        if let Err(Waited::Gone { .. }) = present {
            return Err(Error::Gone);
        }
        // linux: pcie_wait_for_presence() returns nothing.
        hw::ignore(hal, Wait::Presence, present);
        let lnk = self.exp.read16(&self.cfg, PCI_EXP_LNKSTA);
        if lnk == u16::MAX {
            return Err(Error::Gone);
        }
        if lnk & PCI_EXP_LNKSTA_LT != 0 || lnk & PCI_EXP_LNKSTA_NLW == 0 {
            return Err(Fault::LinkDown.into());
        }
        Ok(())
    }

    /// `__pciehp_enable_slot()` + `board_added()` up to configuring the
    /// device: refuse with the latch open, power on, blink, wait for the
    /// link, refuse after a power fault. On failure the slot is turned off
    /// again (`set_slot_off()`). The caller then checks function 0 answers,
    /// scans and configures the bus, and sets the indicators with
    /// [`Slot::board_added_indicators`](crate::wire::hotplug::Slot::board_added_indicators).
    pub async fn enable_slot<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        power_fault_detected: &mut bool,
    ) -> Result<(), Error> {
        if self.latch_open() {
            return Err(Fault::LatchOpen.into());
        }
        if self.caps.power_controller {
            *power_fault_detected = false;
            self.power_on(hal).await?;
        }
        self.set_indicators(hal, Some(Indicator::Blink), None)
            .await?;
        let r = match self.check_link(hal).await {
            Ok(()) if *power_fault_detected || self.sltsta() & PCI_EXP_SLTSTA_PFD != 0 => {
                Err(Fault::PowerFault.into())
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
    async fn set_slot_off<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        if self.caps.power_controller {
            self.power_off(hal).await?;
            hal.sleep(self.timeouts.slot_power_off).await;
        }
        self.set_indicators(hal, Some(Indicator::Off), Some(Indicator::On))
            .await
    }

    /// `remove_board()` after the caller has unconfigured the functions:
    /// power off, wait, power indicator off.
    pub async fn disable_slot<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        if self.caps.power_controller {
            self.power_off(hal).await?;
            hal.sleep(self.timeouts.slot_power_off).await;
        }
        self.set_indicators(hal, Some(Indicator::Off), None).await
    }
}
