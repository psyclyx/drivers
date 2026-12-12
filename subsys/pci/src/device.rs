//! What Linux does to one function's configuration space after
//! enumeration, as methods on [`Device`]: the command register
//! (`pci_enable_device()`, `pci_set_master()`, `pci_intx()`), resets
//! (`pcie_flr()`, `pci_af_flr()`, `pci_pm_reset()`, `pci_dev_wait()`),
//! power states (`pci_set_power_state()`), the link as seen from a
//! downstream port (`pcie_wait_for_link()`, `pcie_retrain_link()`),
//! Max_Payload_Size / Max_Read_Request_Size, AER (`pci_aer_init()`,
//! `aer_get_device_error_info()`, the root port's `aer_enable_rootport()`
//! and `aer_isr()`), ACS, ARI forwarding and PTM. MSI and MSI-X are in
//! [`crate::msi`].
//!
//! A `Device` is a handle: the function's [`PciConfig`], the capability
//! positions enumeration found, its quirks and the [`Timeouts`]. It holds
//! no state of its own, so a caller may make one whenever it needs one.

use hw::pci::ConfigMmio;
use hw::{Diag, Field, PciConfig, Reg, Sleep, log, wait};

use crate::bus::Bdf;
use crate::caps::{ExtCapability, PcieCap};
use crate::ctrl::Timeouts;
use crate::error::{Error, Fault, Invalid, Reset, Unsupported, Wait};
use crate::quirks::Quirks;
use crate::regs::{
    PCI_ACS_CAP, PCI_ACS_CTRL, PCI_AF_CAP, PCI_AF_CAP_FLR, PCI_AF_CAP_TP, PCI_AF_CTRL,
    PCI_AF_CTRL_FLR, PCI_AF_STATUS, PCI_AF_STATUS_TP, PCI_COMMAND, PCI_COMMAND_INTX_DISABLE,
    PCI_COMMAND_IO, PCI_COMMAND_MASTER, PCI_COMMAND_MEMORY, PCI_ERR_CAP, PCI_ERR_COR_MASK,
    PCI_ERR_COR_STATUS, PCI_ERR_HEADER_LOG, PCI_ERR_ROOT_COMMAND, PCI_ERR_ROOT_ERR_SRC,
    PCI_ERR_ROOT_STATUS, PCI_ERR_UNCOR_MASK, PCI_ERR_UNCOR_SEVER, PCI_ERR_UNCOR_STATUS,
    PCI_ERROR_RESPONSE, PCI_EXP_AER_FLAGS, PCI_EXP_DEVCAP, PCI_EXP_DEVCAP_FLR, PCI_EXP_DEVCAP2,
    PCI_EXP_DEVCAP2_ARI, PCI_EXP_DEVCTL, PCI_EXP_DEVCTL_BCR_FLR, PCI_EXP_DEVCTL_PAYLOAD,
    PCI_EXP_DEVCTL_READRQ, PCI_EXP_DEVCTL2, PCI_EXP_DEVCTL2_ARI, PCI_EXP_DEVSTA,
    PCI_EXP_DEVSTA_TRPND, PCI_EXP_LNKCTL, PCI_EXP_LNKCTL_RL, PCI_EXP_LNKSTA, PCI_EXP_LNKSTA_DLLLA,
    PCI_EXP_LNKSTA_LBMS, PCI_EXP_LNKSTA_LT, PCI_EXP_RTCTL, PCI_EXP_RTCTL_SECEE,
    PCI_EXP_RTCTL_SEFEE, PCI_EXP_RTCTL_SENFEE, PCI_PM_CTRL, PCI_PM_CTRL_NO_SOFT_RESET,
    PCI_PM_CTRL_PME_ENABLE, PCI_PM_CTRL_PME_STATUS, PCI_PM_CTRL_STATE_MASK, PCI_PM_PMC,
    PCI_PTM_CAP, PCI_PTM_CTRL, ROOT_PORT_INTR_ON_MESG_MASK,
};
use crate::topology::{CapPositions, Function};
use crate::wire::aer::{Report, RootError, Severity, TlpLog, root_errors, tlp_header_logged};
use crate::wire::misc::{PtmCap, ptm_ctrl_enable, ptm_role_allowed, std_acs_ctrl};
use crate::wire::pcie::{LinkStatus, PortType, mps_bytes, mps_code};
use crate::wire::pm::{PmInfo, PowerState, TransitionError, validate_low_power};

/// One function's configuration-space services. `C` is the function's
/// [`PciConfig`] ([`FunctionConfig`](crate::bus::FunctionConfig) from a
/// [`Controller`](crate::ctrl::Controller), or a driver's own).
#[derive(Debug, Clone, Copy)]
pub struct Device<C> {
    cfg: C,
    bdf: Bdf,
    pcie: Option<PcieCap>,
    caps: CapPositions,
    quirks: Quirks,
    timeouts: Timeouts,
}

impl<C: PciConfig> Device<C> {
    /// Services for `f` (as enumeration found it) through `cfg`. Touches
    /// nothing.
    pub fn new(cfg: C, f: &Function, timeouts: Timeouts) -> Self {
        Self {
            cfg,
            bdf: f.bdf,
            pcie: f.pcie,
            caps: f.caps,
            quirks: f.quirks,
            timeouts,
        }
    }
    /// The configuration space.
    pub const fn config(&self) -> &C {
        &self.cfg
    }
    /// Which function.
    pub const fn bdf(&self) -> Bdf {
        self.bdf
    }
    /// The PCI Express capability.
    pub const fn pcie(&self) -> Option<PcieCap> {
        self.pcie
    }
    /// Capability positions.
    pub const fn caps(&self) -> &CapPositions {
        &self.caps
    }
    /// Quirks.
    pub const fn quirks(&self) -> Quirks {
        self.quirks
    }
    /// Bounds.
    pub const fn timeouts(&self) -> &Timeouts {
        &self.timeouts
    }
    /// `dev->d3hot_delay`: [`Timeouts::d3hot`], none for
    /// [`Quirks::NO_D3HOT_DELAY`] (`quirk_remove_d3hot_delay()`),
    /// [`Timeouts::d3hot_quirk`] for [`Quirks::D3HOT_DELAY_20MS`]
    /// (`quirk_ryzen_xhci_d3hot()`; `quirk_d3hot_delay()` only lengthens).
    #[must_use]
    pub fn d3hot_delay(&self) -> core::time::Duration {
        if self.quirks.contains(Quirks::D3HOT_DELAY_20MS) {
            self.timeouts.d3hot.max(self.timeouts.d3hot_quirk)
        } else if self.quirks.contains(Quirks::NO_D3HOT_DELAY) {
            core::time::Duration::ZERO
        } else {
            self.timeouts.d3hot
        }
    }
    /// `pci_intx_mask_supported()` without its probe: `false` for a
    /// function whose `PCI_COMMAND_INTX_DISABLE` does not mask
    /// ([`Quirks::BROKEN_INTX_MASKING`]), so a caller sharing the line
    /// must not rely on masking it.
    #[must_use]
    pub const fn intx_mask_supported(&self) -> bool {
        !self.quirks.contains(Quirks::BROKEN_INTX_MASKING)
    }
    /// `pci_msi_supported()`'s quirk half: `false` when a quirk on the
    /// function, a bridge above it or the chipset rules MSI out
    /// ([`Quirks::NO_MSI`]).
    #[must_use]
    pub const fn msi_allowed(&self) -> bool {
        !self.quirks.contains(Quirks::NO_MSI)
    }

    fn exp(&self) -> Result<PcieCap, Error> {
        self.pcie.ok_or(Error::Unsupported(Unsupported::NotPcie))
    }
    fn ext(pos: Option<u16>, missing: Unsupported) -> Result<ExtCapability, Error> {
        let offset = pos.ok_or(Error::Unsupported(missing))?;
        Ok(ExtCapability {
            offset,
            id: 0,
            version: 0,
            next: 0,
        })
    }
    /// `pci_dev_is_disconnected()` the hardware way: does the command
    /// register read all ones?
    pub fn is_gone(&self) -> bool {
        self.cfg.read32(PCI_COMMAND) == PCI_ERROR_RESPONSE
    }

    // -- command register -------------------------------------------------

    /// Read-modify-write of `PCI_COMMAND`, writing only if `f` changes it.
    /// Bits 15:11 are reserved, so all ones is a function that left the
    /// bus (`PCI_POSSIBLE_ERROR()`): nothing is written and the caller
    /// gets [`Error::Gone`] (writing all ones back would turn on every
    /// decode and SERR# on a function that answers again).
    fn update_command(&self, f: impl FnOnce(u16) -> u16) -> Result<u16, Error> {
        let cmd = self.cfg.read16(PCI_COMMAND);
        if cmd == u16::MAX {
            return Err(Error::Gone);
        }
        let new = f(cmd);
        if new != cmd {
            self.cfg.write16(PCI_COMMAND, new);
        }
        Ok(new)
    }

    /// `pci_enable_device_flags()` → `pcibios_enable_device()`: turn on
    /// memory and/or I/O decoding, then the `DECLARE_PCI_FIXUP_ENABLE`
    /// fixups ([`Quirks::MRRS_2048`]). Returns the command word written.
    pub fn enable(&self, mem: bool, io: bool) -> Result<u16, Error> {
        let cmd = self.enable_decode(mem, io)?;
        // linux: quirk_brcm_5719_limit_mrrs()
        if self.quirks.contains(Quirks::MRRS_2048) && self.readrq()? > 2048 {
            self.set_readrq(2048)?;
        }
        Ok(cmd)
    }
    fn enable_decode(&self, mem: bool, io: bool) -> Result<u16, Error> {
        self.update_command(|cmd| {
            let mut new = cmd;
            if mem {
                new |= PCI_COMMAND_MEMORY;
            }
            if io {
                new |= PCI_COMMAND_IO;
            }
            new
        })
    }
    /// `pci_set_master()` / `pci_clear_master()`.
    pub fn set_master(&self, on: bool) -> Result<(), Error> {
        self.update_command(|cmd| {
            if on {
                cmd | PCI_COMMAND_MASTER
            } else {
                cmd & !PCI_COMMAND_MASTER
            }
        })?;
        Ok(())
    }
    /// `pci_intx()`: allow (`true`) or forbid INTx assertion.
    pub fn intx(&self, enable: bool) -> Result<(), Error> {
        self.update_command(|cmd| {
            if enable {
                cmd & !PCI_COMMAND_INTX_DISABLE
            } else {
                cmd | PCI_COMMAND_INTX_DISABLE
            }
        })?;
        Ok(())
    }
    /// `do_pci_disable_device()`: stop bus mastering.
    pub fn disable(&self) -> Result<(), Error> {
        self.set_master(false)
    }

    /// `pcie_capability_clear_and_set_word()` on a register whose all-ones
    /// value is reserved (`DEVCTL`'s MPS/MRRS code 7, `DEVCTL2`'s
    /// completion-timeout code 15, `LNKCTL` bit 2, `RTCTL` 15:5): a read
    /// of all ones is [`Error::Gone`] and nothing is written. An
    /// unimplemented register is left alone, as in Linux.
    fn exp_update16(&self, p: PcieCap, reg: u16, clear: u16, set: u16) -> Result<(), Error> {
        if !p.implements(reg) {
            return Ok(());
        }
        let v = p.read16(&self.cfg, reg);
        if v == u16::MAX {
            return Err(Error::Gone);
        }
        p.write16(&self.cfg, reg, (v & !clear) | set);
        Ok(())
    }

    /// A dword of an extended capability whose all-ones value is reserved
    /// (`PCI_PTM_CTRL` 7:2, `PCI_ERR_ROOT_STATUS` 26:7,
    /// `PCI_ERR_ROOT_COMMAND` 31:3), read for a
    /// read-modify-write: all ones is [`Error::Gone`].
    fn ext_read32(&self, cap: ExtCapability, reg: u16) -> Result<u32, Error> {
        let v = cap.read32(&self.cfg, reg);
        if v == PCI_ERROR_RESPONSE {
            return Err(Error::Gone);
        }
        Ok(v)
    }

    // -- reset ------------------------------------------------------------

    /// `pcie_reset_flr(dev, PCI_RESET_PROBE)`: FLR advertised and not
    /// quirked off.
    pub fn has_flr(&self) -> bool {
        !self.quirks.contains(Quirks::NO_FLR_RESET)
            && self
                .pcie
                .is_some_and(|p| p.read32(&self.cfg, PCI_EXP_DEVCAP) & PCI_EXP_DEVCAP_FLR != 0)
    }

    /// `pci_wait_for_pending()` over `DEVSTA.TRPND` (or `AF_STATUS.TP`):
    /// look, then sleep and look again under [`Timeouts::pending`]
    /// (Linux: four looks over 700 ms). `true` once clear, `false` on
    /// timeout (a function reading all ones never clears, as in Linux).
    async fn wait_pending<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        what: Wait,
        pos: u16,
        mask: u16,
    ) -> bool {
        wait::backoff(hal, what, self.timeouts.pending, || {
            (self.cfg.read16(pos) & mask == 0).then_some(())
        })
        .await
        .is_ok()
    }

    /// `pci_wait_for_pending_transaction()`.
    pub async fn wait_for_pending_transaction<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> bool {
        match self.pcie {
            None => true,
            Some(p) => {
                self.wait_pending(
                    hal,
                    Wait::TransactionsPending,
                    p.at(PCI_EXP_DEVSTA),
                    PCI_EXP_DEVSTA_TRPND,
                )
                .await
            }
        }
    }

    /// `pci_dev_wait()`: poll the command register (all ones until the
    /// function answers) under [`Timeouts::reset_ready`] (doubling
    /// sleeps). Configuration RRS made visible (`config_rrs_sv`) reads as
    /// a vendor id of `0x0001` and is waited out the same way. Times out
    /// as [`Wait::Ready`]`(after)`.
    pub async fn wait_ready<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        after: Reset,
    ) -> Result<(), Error> {
        wait::backoff(hal, Wait::Ready(after), self.timeouts.reset_ready, || {
            let id = self.cfg.read32(crate::regs::PCI_VENDOR_ID);
            let cmd = self.cfg.read32(PCI_COMMAND);
            (!crate::header::is_rrs(id) && cmd != PCI_ERROR_RESPONSE).then_some(())
        })
        .await?;
        Ok(())
    }

    /// `pcie_flr()`: wait for pending transactions (and go on anyway),
    /// set `BCR_FLR`, wait [`Timeouts::flr`], then [`wait_ready`](Self::wait_ready).
    /// A function with [`Quirks::FLR_DELAY_250MS`] then gets
    /// [`Timeouts::flr_quirk`] more (`delay_250ms_after_flr()`); one with
    /// [`Quirks::NVME_DISABLE_BEFORE_FLR`] must have been disabled by its
    /// NVMe driver first (`nvme_disable_and_flr()`).
    /// The caller saves and restores state around it (Linux's
    /// `pci_save_state()`/`pci_restore_state()`): FLR returns every
    /// register to its default.
    pub async fn flr<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<(), Error> {
        if !self.has_flr() {
            return Err(Error::Unsupported(Unsupported::Flr));
        }
        let p = self.exp()?;
        if self.is_gone() {
            return Err(Error::Gone);
        }
        if !self.wait_for_pending_transaction(hal).await {
            log!(
                hal,
                Error,
                "{}: timed out waiting for pending transaction; performing function level reset anyway",
                self.bdf
            );
        }
        self.exp_update16(p, PCI_EXP_DEVCTL, 0, PCI_EXP_DEVCTL_BCR_FLR)?;
        hal.sleep(self.timeouts.flr).await;
        self.wait_ready(hal, Reset::Flr).await?;
        // linux: delay_250ms_after_flr()
        if self.quirks.contains(Quirks::FLR_DELAY_250MS) {
            hal.sleep(self.timeouts.flr_quirk).await;
        }
        Ok(())
    }

    /// `pci_af_flr()`: FLR through the Advanced Features capability of a
    /// conventional PCI function.
    pub async fn af_flr<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<(), Error> {
        let pos = u16::from(self.caps.af.ok_or(Error::Unsupported(Unsupported::Flr))?);
        let cap = self.cfg.read8(pos + PCI_AF_CAP);
        if cap & PCI_AF_CAP_TP == 0
            || cap & PCI_AF_CAP_FLR == 0
            || self.quirks.contains(Quirks::NO_FLR_RESET)
        {
            return Err(Error::Unsupported(Unsupported::Flr));
        }
        // "Wait for Transaction Pending bit to clear": the status byte's
        // TP bit is at bit 0; read it as the low byte of a word.
        if !self
            .wait_pending(
                hal,
                Wait::AfTransactionPending,
                pos + PCI_AF_STATUS - 1,
                u16::from(PCI_AF_STATUS_TP) << 8,
            )
            .await
        {
            log!(
                hal,
                Error,
                "{}: timed out waiting for pending transaction; performing AF function level reset anyway",
                self.bdf
            );
        }
        self.cfg.write8(pos + PCI_AF_CTRL, PCI_AF_CTRL_FLR);
        hal.sleep(self.timeouts.flr).await;
        self.wait_ready(hal, Reset::AfFlr).await
    }

    // -- power management -------------------------------------------------

    fn pm(&self) -> Result<(u16, PmInfo), Error> {
        let pos = u16::from(
            self.caps
                .pm
                .ok_or(Error::Unsupported(Unsupported::PowerManagement))?,
        );
        let pmc = self.cfg.read16(pos + PCI_PM_PMC);
        if pmc == u16::MAX {
            return Err(Error::Gone);
        }
        let info = PmInfo::decode(pmc);
        if !info.is_supported() {
            return Err(Error::Unsupported(Unsupported::PowerManagement));
        }
        Ok((pos, info))
    }

    /// The D-state `PCI_PM_CTRL` reports.
    pub fn power_state(&self) -> Result<PowerState, Error> {
        let (pos, _) = self.pm()?;
        let pmcsr = self.cfg.read16(pos + PCI_PM_CTRL);
        if pmcsr == u16::MAX {
            return Err(Error::Gone);
        }
        Ok(PowerState::from_pmcsr(pmcsr))
    }

    /// `pci_set_power_state()` for D0, D1, D2 and D3hot through the PM
    /// capability (D3cold is the platform's): `pci_set_low_power_state()`'s
    /// checks, the mandatory delay after the write (`PCI_PM_D3HOT_WAIT`
    /// to or from D3hot, `PCI_PM_D2_DELAY` to or from D2), and a read-back
    /// that must show the new state. Leaving D3hot for D0 resets a
    /// function without `NO_SOFT_RESET`; the caller restores its state.
    pub async fn set_power_state<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        target: PowerState,
    ) -> Result<(), Error> {
        let (pos, info) = self.pm()?;
        let pmcsr = self.cfg.read16(pos + PCI_PM_CTRL);
        if pmcsr == u16::MAX {
            return Err(Error::Gone);
        }
        let current = PowerState::from_pmcsr(pmcsr);
        if target == PowerState::D3hot && self.quirks.contains(Quirks::NO_D3) {
            return Err(Error::Unsupported(Unsupported::PowerState(target)));
        }
        let delay = |from: PowerState, to: PowerState| {
            if from == PowerState::D3hot || to == PowerState::D3hot {
                Some(self.d3hot_delay())
            } else if from == PowerState::D2 || to == PowerState::D2 {
                Some(self.timeouts.d2)
            } else {
                None
            }
        };
        if target == PowerState::D0 {
            // pci_power_up()
            if current == PowerState::D0 {
                return Ok(());
            }
            self.cfg
                .write16(pos + PCI_PM_CTRL, pmcsr & !PCI_PM_CTRL_STATE_MASK);
            if let Some(d) = delay(current, target) {
                hal.sleep(d).await;
            }
            if current == PowerState::D3hot {
                self.wait_ready(hal, Reset::PowerUp).await?;
            }
        } else {
            match validate_low_power(&info, current, target) {
                Ok(false) => return Ok(()),
                Ok(true) => {}
                Err(TransitionError::Invalid) => {
                    return Err(Error::Invalid(Invalid::PowerTransition {
                        from: current,
                        to: target,
                    }));
                }
                Err(TransitionError::Unsupported) => {
                    return Err(Error::Unsupported(Unsupported::PowerState(target)));
                }
            }
            let v = (pmcsr & !(PCI_PM_CTRL_STATE_MASK | PCI_PM_CTRL_PME_STATUS)) | target.code();
            self.cfg.write16(pos + PCI_PM_CTRL, v);
            if let Some(d) = delay(current, target) {
                hal.sleep(d).await;
            }
        }
        let actual = PowerState::from_pmcsr(self.cfg.read16(pos + PCI_PM_CTRL));
        if actual != target {
            return Err(Fault::PowerStateRefused {
                wanted: target,
                actual,
            }
            .into());
        }
        Ok(())
    }

    /// `pci_pm_reset()`: D0 → D3hot → D0, for a function whose D3hot→D0
    /// transition resets it (`NO_SOFT_RESET` clear) and that is in D0.
    pub async fn pm_reset<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<(), Error> {
        let (pos, _) = self.pm()?;
        let pmcsr = self.cfg.read16(pos + PCI_PM_CTRL);
        if pmcsr == u16::MAX {
            return Err(Error::Gone);
        }
        if pmcsr & PCI_PM_CTRL_NO_SOFT_RESET != 0 || self.quirks.contains(Quirks::NO_PM_RESET) {
            return Err(Error::Unsupported(Unsupported::PmReset));
        }
        if PowerState::from_pmcsr(pmcsr) != PowerState::D0 {
            return Err(Error::Invalid(Invalid::PowerTransition {
                from: PowerState::from_pmcsr(pmcsr),
                to: PowerState::D3hot,
            }));
        }
        let base = pmcsr & !(PCI_PM_CTRL_STATE_MASK | PCI_PM_CTRL_PME_STATUS);
        self.cfg
            .write16(pos + PCI_PM_CTRL, base | PowerState::D3hot.code());
        hal.sleep(self.d3hot_delay()).await;
        self.cfg.write16(pos + PCI_PM_CTRL, base);
        hal.sleep(self.d3hot_delay()).await;
        self.wait_ready(hal, Reset::PmD3hotToD0).await
    }

    /// `__pci_pme_active()`: set or clear `PME_En`, clearing a pending
    /// `PME_Status` (RW1C) in the same write.
    pub fn pme_enable(&self, enable: bool) -> Result<(), Error> {
        let (pos, _) = self.pm()?;
        let pmcsr = self.cfg.read16(pos + PCI_PM_CTRL);
        if pmcsr == u16::MAX {
            return Err(Error::Gone);
        }
        let mut v = pmcsr | PCI_PM_CTRL_PME_STATUS;
        if enable {
            v |= PCI_PM_CTRL_PME_ENABLE;
        } else {
            v &= !PCI_PM_CTRL_PME_ENABLE;
        }
        self.cfg.write16(pos + PCI_PM_CTRL, v);
        Ok(())
    }

    // -- link (on a downstream port) --------------------------------------

    /// `PCI_EXP_LNKSTA` decoded.
    pub fn link_status(&self) -> Result<LinkStatus, Error> {
        let p = self.exp()?;
        let v = p.read16(&self.cfg, PCI_EXP_LNKSTA);
        if v == u16::MAX {
            return Err(Error::Gone);
        }
        Ok(LinkStatus::decode(v))
    }

    /// `pcie_wait_for_link_status()`'s loop: `LNKSTA` bit `bit` reads
    /// `active` within [`Timeouts::link`]. A port that left the bus reads
    /// all ones and is [`Error::Gone`] at once, not after the bound.
    async fn wait_lnksta<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        bit: u16,
        active: bool,
        what: Wait,
    ) -> Result<(), Error> {
        let p = self.exp()?;
        if !p.implements(PCI_EXP_LNKSTA) {
            // pcie_capability_read_word() reads it as zero: decided already.
            wait::until(hal, what, self.timeouts.link, || (!active).then_some(())).await?;
            return Ok(());
        }
        let lnksta: Reg<u16> = Reg::new(usize::from(p.at(PCI_EXP_LNKSTA)));
        let bit = Field::bit(bit.trailing_zeros());
        let regs = ConfigMmio::new(&self.cfg);
        wait::bit(hal, what, &regs, lnksta, bit, active, self.timeouts.link).await?;
        Ok(())
    }

    /// `pcie_wait_for_link_status(.., use_lt = false, active)`: wait for
    /// `DLLLA` to read `active` (needs Data Link Layer Link Active
    /// Reporting on the port).
    pub async fn wait_for_link<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        active: bool,
    ) -> Result<(), Error> {
        self.wait_lnksta(
            hal,
            PCI_EXP_LNKSTA_DLLLA,
            active,
            Wait::LinkActive { active },
        )
        .await
    }

    /// `pcie_retrain_link()`: wait out a training in progress, set
    /// `LNKCTL.RL`, wait for `LT` to clear again, and clear `LBMS`.
    pub async fn retrain_link<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<(), Error> {
        let p = self.exp()?;
        if !p.port_type().is_downstream_port() {
            return Err(Error::Unsupported(Unsupported::NotBridge));
        }
        self.wait_lnksta(hal, PCI_EXP_LNKSTA_LT, false, Wait::LinkTraining)
            .await?;
        self.exp_update16(p, PCI_EXP_LNKCTL, 0, PCI_EXP_LNKCTL_RL)?;
        // linux: pcie_retrain_link(): "clear_retrain_link" bridges need RL
        // cleared again for the retrain to finish.
        if self.quirks.contains(Quirks::CLEAR_RETRAIN_LINK) {
            self.exp_update16(p, PCI_EXP_LNKCTL, PCI_EXP_LNKCTL_RL, 0)?;
        }
        self.wait_lnksta(hal, PCI_EXP_LNKSTA_LT, false, Wait::LinkTraining)
            .await?;
        // pcie_reset_lbms(): LBMS is RW1C.
        p.write16(&self.cfg, PCI_EXP_LNKSTA, PCI_EXP_LNKSTA_LBMS);
        Ok(())
    }

    /// `pci_bridge_wait_for_secondary_bus()` for a PCIe downstream port:
    /// after a reset of the link below (secondary bus reset, DPC,
    /// slot power-on), wait for the link (when the port reports it),
    /// then [`Timeouts::link_settle`], then for `child` to answer.
    pub async fn wait_for_secondary_bus<H: Sleep + Diag + ?Sized, D: PciConfig>(
        &self,
        hal: &H,
        child: &Device<D>,
        reason: Reset,
    ) -> Result<(), Error> {
        let p = self.exp()?;
        let dllla = p.read32(&self.cfg, crate::regs::PCI_EXP_LNKCAP)
            & crate::regs::PCI_EXP_LNKCAP_DLLLARC
            != 0;
        if dllla {
            self.wait_for_link(hal, true).await?;
        }
        hal.sleep(self.timeouts.link_settle).await;
        child.wait_ready(hal, reason).await
    }

    /// `pci_bridge_secondary_bus_reset()` on this bridge: pulse
    /// `BUS_RESET` for [`Timeouts::bus_reset`]. Follow with
    /// [`wait_for_secondary_bus`](Self::wait_for_secondary_bus).
    pub async fn secondary_bus_reset<H: Sleep + Diag + ?Sized>(&self, hal: &H) {
        crate::bridge::reset_secondary_bus(hal, &self.cfg, self.timeouts.bus_reset).await;
    }

    // -- MPS / MRRS -------------------------------------------------------

    /// `pcie_get_mps()`: Max_Payload_Size in bytes.
    pub fn mps(&self) -> Result<u32, Error> {
        let p = self.exp()?;
        let ctl = p.read16(&self.cfg, PCI_EXP_DEVCTL);
        Ok(mps_bytes(((ctl & PCI_EXP_DEVCTL_PAYLOAD) >> 5) as u8))
    }
    /// `pcie_set_mps()`: a power of two in 128..=4096 the device supports
    /// (`DEVCAP.PAYLOAD`).
    pub fn set_mps(&self, bytes: u32) -> Result<(), Error> {
        let p = self.exp()?;
        let code = mps_code(bytes).ok_or(Error::Invalid(Invalid::Mps(bytes)))?;
        let mpss = (p.read32(&self.cfg, PCI_EXP_DEVCAP) & 7) as u8;
        if code > mpss {
            return Err(Error::Invalid(Invalid::Mps(bytes)));
        }
        self.exp_update16(
            p,
            PCI_EXP_DEVCTL,
            PCI_EXP_DEVCTL_PAYLOAD,
            u16::from(code) << 5,
        )
    }
    /// `pcie_get_readrq()`.
    pub fn readrq(&self) -> Result<u32, Error> {
        let p = self.exp()?;
        let ctl = p.read16(&self.cfg, PCI_EXP_DEVCTL);
        Ok(mps_bytes(((ctl & PCI_EXP_DEVCTL_READRQ) >> 12) as u8))
    }
    /// `pcie_set_readrq()` (without the performance-mode clamp, which is
    /// [`clamp_readrq`](crate::wire::pcie::clamp_readrq)).
    pub fn set_readrq(&self, bytes: u32) -> Result<(), Error> {
        let p = self.exp()?;
        let code = mps_code(bytes).ok_or(Error::Invalid(Invalid::Mps(bytes)))?;
        self.exp_update16(
            p,
            PCI_EXP_DEVCTL,
            PCI_EXP_DEVCTL_READRQ,
            u16::from(code) << 12,
        )
    }

    // -- AER --------------------------------------------------------------

    /// `pci_aer_init()` → `pci_enable_pcie_error_reporting()`: clear
    /// stale status and let the function send ERR_COR/NONFATAL/FATAL.
    pub fn aer_enable_reporting(&self) -> Result<(), Error> {
        let p = self.exp()?;
        let aer = Self::ext(self.caps.aer, Unsupported::Aer)?;
        // pci_aer_clear_status(): write back what is set (RW1C).
        // All ones is a function that left the bus (reserved bits in
        // both status registers and in DEVCTL bit 15's read-as-zero
        // BCR/FLR), not errors to clear: report it, as `aer_report` does.
        let cor = aer.read32(&self.cfg, PCI_ERR_COR_STATUS);
        if cor == PCI_ERROR_RESPONSE {
            return Err(Error::Gone);
        }
        aer.write32(&self.cfg, PCI_ERR_COR_STATUS, cor);
        let unc = aer.read32(&self.cfg, PCI_ERR_UNCOR_STATUS);
        if unc == PCI_ERROR_RESPONSE {
            return Err(Error::Gone);
        }
        aer.write32(&self.cfg, PCI_ERR_UNCOR_STATUS, unc);
        let devctl = p.read16(&self.cfg, PCI_EXP_DEVCTL);
        if devctl == u16::MAX {
            return Err(Error::Gone);
        }
        p.write16(&self.cfg, PCI_EXP_DEVCTL, devctl | PCI_EXP_AER_FLAGS);
        Ok(())
    }

    /// `aer_get_device_error_info()` for `severity`: the status and mask,
    /// the first error pointer and the TLP header log when one was
    /// captured. A correctable read leaves `first_error`/`tlp` empty.
    pub fn aer_report(&self, severity: Severity) -> Result<Report, Error> {
        let aer = Self::ext(self.caps.aer, Unsupported::Aer)?;
        if severity == Severity::Correctable {
            let status = aer.read32(&self.cfg, PCI_ERR_COR_STATUS);
            if status == PCI_ERROR_RESPONSE {
                return Err(Error::Gone);
            }
            return Ok(Report {
                severity,
                status,
                mask: aer.read32(&self.cfg, PCI_ERR_COR_MASK),
                first_error: None,
                tlp: None,
                anfe_status: 0,
            });
        }
        let status = aer.read32(&self.cfg, PCI_ERR_UNCOR_STATUS);
        if status == PCI_ERROR_RESPONSE {
            return Err(Error::Gone);
        }
        let mask = aer.read32(&self.cfg, PCI_ERR_UNCOR_MASK);
        let capctl = aer.read32(&self.cfg, PCI_ERR_CAP);
        let tlp = tlp_header_logged(status, capctl).then(|| {
            let mut log = TlpLog::default();
            for (i, d) in log.dw.iter_mut().enumerate() {
                *d = aer.read32(&self.cfg, PCI_ERR_HEADER_LOG + 4 * i as u16);
            }
            log
        });
        Ok(Report {
            severity,
            status,
            mask,
            first_error: Some(crate::wire::aer::first_error_pointer(capctl)),
            tlp,
            anfe_status: 0,
        })
    }

    /// `PCI_ERR_UNCOR_SEVER`: which uncorrectable errors are fatal.
    pub fn aer_severity(&self) -> Result<u32, Error> {
        let aer = Self::ext(self.caps.aer, Unsupported::Aer)?;
        Ok(aer.read32(&self.cfg, PCI_ERR_UNCOR_SEVER))
    }

    /// `pci_aer_clear_*_status()`: acknowledge what `report` saw (RW1C).
    pub fn aer_clear(&self, report: &Report) -> Result<(), Error> {
        let aer = Self::ext(self.caps.aer, Unsupported::Aer)?;
        let reg = if report.severity == Severity::Correctable {
            PCI_ERR_COR_STATUS
        } else {
            PCI_ERR_UNCOR_STATUS
        };
        aer.write32(&self.cfg, reg, report.status);
        Ok(())
    }

    fn root_aer(&self) -> Result<(PcieCap, ExtCapability), Error> {
        let p = self.exp()?;
        if !matches!(
            p.port_type(),
            PortType::RootPort | PortType::RcEventCollector
        ) {
            return Err(Error::Unsupported(Unsupported::NotRootPort));
        }
        Ok((p, Self::ext(self.caps.aer, Unsupported::Aer)?))
    }

    /// `aer_enable_rootport()`: system-error generation off (AER signals
    /// by interrupt instead), clear stale root status, enable reporting on
    /// the port itself, then the root error interrupts.
    pub fn aer_root_enable(&self) -> Result<(), Error> {
        let (p, aer) = self.root_aer()?;
        self.exp_update16(
            p,
            PCI_EXP_RTCTL,
            PCI_EXP_RTCTL_SECEE | PCI_EXP_RTCTL_SENFEE | PCI_EXP_RTCTL_SEFEE,
            0,
        )?;
        let st = self.ext_read32(aer, PCI_ERR_ROOT_STATUS)?;
        aer.write32(&self.cfg, PCI_ERR_ROOT_STATUS, st);
        self.aer_enable_reporting()?;
        let cmd = self.ext_read32(aer, PCI_ERR_ROOT_COMMAND)?;
        aer.write32(
            &self.cfg,
            PCI_ERR_ROOT_COMMAND,
            cmd | ROOT_PORT_INTR_ON_MESG_MASK,
        );
        Ok(())
    }

    /// `aer_irq()`: read and acknowledge the root status, returning the
    /// errors it names (correctable first), or `None` if nothing was
    /// received.
    pub fn take_aer_irq(&self) -> Result<Option<[Option<RootError>; 2]>, Error> {
        let (_, aer) = self.root_aer()?;
        let status = aer.read32(&self.cfg, PCI_ERR_ROOT_STATUS);
        if status == PCI_ERROR_RESPONSE {
            return Err(Error::Gone);
        }
        let errs = root_errors(status, aer.read32(&self.cfg, PCI_ERR_ROOT_ERR_SRC));
        if errs[0].is_none() {
            return Ok(None);
        }
        aer.write32(&self.cfg, PCI_ERR_ROOT_STATUS, status);
        Ok(Some(errs))
    }

    // -- ACS / ARI / PTM ---------------------------------------------------

    /// `pci_std_enable_acs()`: Source Validation, Request/Completion
    /// Redirect, Upstream Forwarding (and Translation Blocking if asked).
    /// Returns the control word written.
    pub fn enable_acs(&self, translation_blocking: bool) -> Result<u16, Error> {
        let acs = Self::ext(self.caps.acs, Unsupported::NotBridge)?;
        let cap = acs.read16(&self.cfg, PCI_ACS_CAP);
        let ctrl = acs.read16(&self.cfg, PCI_ACS_CTRL);
        if ctrl == u16::MAX {
            return Err(Error::Gone);
        }
        let new = std_acs_ctrl(cap, ctrl, translation_blocking);
        acs.write16(&self.cfg, PCI_ACS_CTRL, new);
        Ok(new)
    }

    /// `pci_configure_ari()` on a downstream port whose child has ARI:
    /// set `DEVCTL2.ARI` (ARI Forwarding Enable) when `DEVCAP2.ARI`.
    /// Returns whether it is now enabled.
    pub fn set_ari_forwarding(&self, enable: bool) -> Result<bool, Error> {
        let p = self.exp()?;
        if p.read32(&self.cfg, PCI_EXP_DEVCAP2) & PCI_EXP_DEVCAP2_ARI == 0 {
            return Ok(false);
        }
        let (clear, set) = if enable {
            (0, PCI_EXP_DEVCTL2_ARI)
        } else {
            (PCI_EXP_DEVCTL2_ARI, 0)
        };
        self.exp_update16(p, PCI_EXP_DEVCTL2, clear, set)?;
        Ok(enable)
    }

    /// The PTM capability decoded.
    pub fn ptm_cap(&self) -> Result<PtmCap, Error> {
        let ptm = Self::ext(self.caps.ptm, Unsupported::Ptm)?;
        Ok(PtmCap::decode(ptm.read32(&self.cfg, PCI_PTM_CAP)))
    }

    /// `__pci_enable_ptm()`: enable PTM with `granularity` (from
    /// [`effective_granularity`](crate::wire::misc::effective_granularity)
    /// over the path), as the PTM root if `is_root`. Refused for a role
    /// the port type may not take.
    pub fn enable_ptm(&self, granularity: u8, is_root: bool) -> Result<(), Error> {
        let p = self.exp()?;
        let ptm = Self::ext(self.caps.ptm, Unsupported::Ptm)?;
        let cap = PtmCap::decode(ptm.read32(&self.cfg, PCI_PTM_CAP));
        if !ptm_role_allowed(p.port_type(), cap, is_root && cap.root) {
            return Err(Error::Unsupported(Unsupported::Ptm));
        }
        let ctrl = self.ext_read32(ptm, PCI_PTM_CTRL)?;
        ptm.write32(
            &self.cfg,
            PCI_PTM_CTRL,
            ptm_ctrl_enable(ctrl, granularity, is_root && cap.root),
        );
        Ok(())
    }

    /// `pci_disable_ptm()`.
    pub fn disable_ptm(&self) -> Result<(), Error> {
        let ptm = Self::ext(self.caps.ptm, Unsupported::Ptm)?;
        let ctrl = self.ext_read32(ptm, PCI_PTM_CTRL)?;
        ptm.write32(
            &self.cfg,
            PCI_PTM_CTRL,
            crate::wire::misc::ptm_ctrl_disable(ctrl),
        );
        Ok(())
    }

    /// The extended capability at `pos` (from [`caps`](Self::caps)), for
    /// the modules that own one ([`crate::dpc`], [`crate::sriov`],
    /// [`crate::aspm`]).
    pub(crate) fn ext_at(
        &self,
        pick: impl FnOnce(&CapPositions) -> Option<u16>,
        missing: Unsupported,
    ) -> Result<ExtCapability, Error> {
        Self::ext(pick(&self.caps), missing)
    }
    pub(crate) fn exp_cap(&self) -> Result<PcieCap, Error> {
        self.exp()
    }
}
