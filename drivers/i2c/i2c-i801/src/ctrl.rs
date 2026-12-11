//! Attach, probe-time configuration, Host Notify and detach: the parts of
//! `i801_probe`, `i801_remove`, `i801_enable_host_notify` and
//! `i801_host_notify_isr` that are about the hardware.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Config::for_pci`] | `i801_ids[]` + `disable_features` + the BLOCK_PROC rule |
//! | [`SmbusBar::read_from`] | `pci_resource_start(dev, SMBBAR)` check, the BAR 0 MMIO preference |
//! | [`Controller::new`] | (attach: reads the status register, writes nothing) |
//! | [`Controller::init_pci`] | `i801_setup_hstcfg`, the SMI#/SPD_WD checks, clearing `SMBAUXCTL`, saving `SMBHSTCNT`/`SMBSLVCMD` |
//! | [`Controller::enable_host_notify`] / [`disable_host_notify`](Controller::disable_host_notify) | `i801_enable_host_notify` / `i801_disable_host_notify` |
//! | [`IrqHandle::take_irq`] / [`Controller::take_irq`] | `i801_host_notify_isr` |
//! | [`Controller::restore`] | `i801_remove`/`i801_shutdown`: `i801_disable_host_notify` + `i801_restore_regs` |
//!
//! The transaction engine (`i801_access`) is in [`crate::xfer`].

use hw::time::{ms, us};
use hw::{Bound, Diag, Mmio, PciConfig, PciId, PciKey, log};
use i2c::{Addr, Func};

use crate::error::{Error, Result, Unsupported};
use crate::quirks::{self, Features};
use crate::regs::pci::{HstCfg, SMBBAR, SMBBAR_MMIO, SMBHSTCFG, bar_offset};
use crate::regs::{
    AuxCtl, HstCnt, SMBAUXCTL, SMBHSTCNT, SMBNTFDADD, SMBNTFDDAT_HIGH, SMBNTFDDAT_LOW, SMBSLVCMD,
    SMBSLVSTS, SlvCmd, SlvSts,
};

/// Every bounded wait the driver performs, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Each wait for completion, `BYTE_DONE` or the kill: `adapter.timeout`
    /// (`HZ / 5`, 200 ms), polled as `i801_wait_intr`/`i801_wait_byte_done`
    /// do (`usleep_range(250, 500)`). The limit also bounds
    /// `__i2c_smbus_xfer`'s retries; the poll is also the settle before
    /// the first status read.
    pub transaction: Bound,
}

impl Timeouts {
    /// Linux's values.
    pub const LINUX: Self = Self {
        transaction: Bound::new(ms(200), us(250)),
    };
}

/// How often Linux tries again.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// `adapter.retries` in `i801_probe` (3): attempts after a lost
    /// arbitration, each within `Timeouts::transaction` of the first
    /// (`__i2c_smbus_xfer`).
    pub arbitration: u8,
}

impl Retries {
    /// Linux's values.
    pub const LINUX: Self = Self { arbitration: 3 };
}

/// The caller's choices and Linux's defaults for one controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The function's id (for logs and the `Debug` of a probe).
    pub pci_id: PciId,
    /// The feature set: the table row less `disable_features`.
    pub features: Features,
    /// Is an interrupt line connected (`dev->irq != IRQ_NOTCONNECTED`)?
    /// Without one Linux drops `FEATURE_IRQ` and with it Host Notify.
    /// Transactions are polled either way (see the crate docs).
    pub irq_connected: bool,
    /// Retry counts.
    pub retries: Retries,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's defaults for the function `key` (`Config::for_pci(PciKey::read_from(cfg))`),
    /// or `None` if `i2c-i801` does not bind it.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        quirks::quirks_for(key).map(|features| Self::for_features(key.id, features))
    }

    /// A configuration for an explicit feature set (a chip outside the
    /// table, a test).
    #[must_use]
    pub const fn for_features(pci_id: PciId, features: Features) -> Self {
        Self {
            pci_id,
            features: quirks::apply_disable(features, Features::NONE),
            irq_connected: true,
            retries: Retries::LINUX,
            timeouts: Timeouts::LINUX,
        }
    }

    /// The `disable_features` module parameter: clear these (only the
    /// first six bits count), then re-apply the BLOCK_PROC rule.
    #[must_use]
    pub const fn with_disabled(self, disable: Features) -> Self {
        Self {
            features: quirks::apply_disable(self.features, disable),
            ..self
        }
    }

    /// With or without an interrupt line.
    #[must_use]
    pub const fn with_irq(self, irq_connected: bool) -> Self {
        Self {
            irq_connected,
            ..self
        }
    }

    /// With other bounds.
    #[must_use]
    pub const fn with_timeouts(self, timeouts: Timeouts) -> Self {
        Self { timeouts, ..self }
    }
}

/// Where the register block is (`i801_probe`'s BAR choice).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SmbusBar {
    /// The I/O block at `SMBBAR` (BAR 4): map it as a
    /// `hw::PortWindow` at this port.
    Io(u16),
    /// The memory block at BAR 0 (`SMBBAR_MMIO`, newer PCHs), preferred by
    /// Linux when present: map it as a memory window at this address.
    Mem(u64),
}

impl SmbusBar {
    /// Read the BARs: `SMBBAR` must be assigned ("SMBus base address
    /// uninitialized, upgrade BIOS"); if BAR 0 is a memory BAR, it is the
    /// one to use.
    pub fn read_from<C: PciConfig + ?Sized>(pci: &C) -> Result<Self> {
        let io = pci.read32(bar_offset(SMBBAR));
        let io_base = io & !0x3;
        if io_base == 0 {
            return Err(Unsupported::NoBaseAddress.into());
        }
        let b0 = pci.read32(bar_offset(SMBBAR_MMIO));
        if b0 & 1 == 0 && b0 & !0xf != 0 {
            let hi = if b0 & 0x6 == 0x4 {
                u64::from(pci.read32(bar_offset(SMBBAR_MMIO) + 4)) << 32
            } else {
                0
            };
            return Ok(SmbusBar::Mem(hi | u64::from(b0 & !0xf)));
        }
        // An I/O BAR beyond the 16-bit port space cannot be reached with
        // `in`/`out`; treat it as unassigned rather than truncate it.
        match u16::try_from(io_base) {
            Ok(port) if io & 1 == 1 => Ok(SmbusBar::Io(port)),
            _ => Err(Unsupported::NoBaseAddress.into()),
        }
    }
}

/// What `init_pci` found and saved: the firmware's settings, which are
/// also what the driver learned about the platform (completion routed to
/// SMI#, SPD write disable) after attach.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Saved {
    /// `original_hstcfg`.
    pub hstcfg: u8,
    /// `original_hstcnt` (KILL cleared).
    pub hstcnt: u8,
    /// `original_slvcmd` (read only with Host Notify).
    pub slvcmd: u8,
}

impl Saved {
    /// `SMBHSTCFG_SMB_SMI_EN`: completion goes to SMI#, so no interrupt.
    #[inline]
    #[must_use]
    pub const fn smi(&self) -> bool {
        HstCfg(self.hstcfg).is_set(HstCfg::SMB_SMI_EN)
    }
}

/// A Host Notify message: a target asking for attention
/// (`i2c_handle_smbus_host_notify(adapter, addr)`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HostNotify {
    /// The device that sent it.
    pub addr: Addr,
    /// `SMBNTFDDAT` (Linux reads 0 on every platform tested and ignores it).
    pub data: u16,
}

/// What one interrupt brought: the i801 interrupts only for Host Notify
/// here (transactions are polled), so this is the message, if one arrived.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Irq {
    /// The Host Notify message read and acknowledged, if any.
    pub host_notify: Option<HostNotify>,
}

/// The interrupt context's handle (`i801_host_notify_isr`): the register
/// block and whether Host Notify is on, nothing else. Sync, never waits,
/// no `hal`; build it with [`Controller::irq_handle`] after
/// [`init_pci`](Controller::init_pci), which settles whether the platform
/// gives the controller an interrupt at all.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    host_notify: bool,
}

impl<M: Mmio> IrqHandle<M> {
    /// Read and acknowledge the interrupt cause.
    #[inline]
    pub fn take_irq(&self) -> Irq {
        take_irq(&self.regs, self.host_notify)
    }
}

/// `i801_host_notify_isr`: if a Host Notify arrived, read who sent it and
/// acknowledge it.
#[inline]
fn take_irq<M: Mmio>(regs: &M, host_notify: bool) -> Irq {
    if !host_notify {
        return Irq::default();
    }
    let sts = regs.read(SMBSLVSTS);
    if sts.0 == 0xff || !sts.is_set(SlvSts::HST_NTFY_STS) {
        return Irq::default();
    }
    let addr = regs.read(SMBNTFDADD) >> 1;
    let data = u16::from_le_bytes([regs.read(SMBNTFDDAT_LOW), regs.read(SMBNTFDDAT_HIGH)]);
    regs.write(SMBSLVSTS, SlvSts(0).with(SlvSts::HST_NTFY_STS, 1));
    Irq {
        host_notify: Some(HostNotify {
            addr: Addr::new(addr),
            data,
        }),
    }
}

/// One i801 SMBus host controller: its register block `M`, its PCI
/// configuration space `C` (the driver touches `SMBHSTCFG` per I2C block
/// write, not only at probe), the configuration and what probe saved.
/// One transaction at a time; every method that touches the hardware
/// takes `&mut self`.
#[derive(Debug)]
pub struct Controller<M, C> {
    pub(crate) regs: M,
    pub(crate) pci: C,
    pub(crate) cfg: Config,
    /// The features resolved at attach (the table row, the user's
    /// `disable_features`, the interrupt line); never changed after.
    pub(crate) resolved: Features,
    pub(crate) saved: Option<Saved>,
}

impl<M: Mmio, C: PciConfig> Controller<M, C> {
    /// Attach: check that something answers at `regs` (a status register
    /// that is not all ones). Writes nothing; call
    /// [`init_pci`](Self::init_pci) before the first transfer.
    pub fn new(regs: M, pci: C, cfg: Config) -> Result<Self> {
        // SMBHSTCNT, not SMBHSTSTS: reading the status register takes the
        // INUSE_STS semaphore. START reads as zero on a live controller, so
        // all ones means nothing answers.
        if regs.read(SMBHSTCNT).0 == 0xff {
            return Err(Error::Gone);
        }
        Ok(Self {
            regs,
            pci,
            cfg,
            resolved: quirks::apply_probe(cfg.features, false, cfg.irq_connected),
            saved: None,
        })
    }

    /// The register block.
    #[inline]
    pub const fn regs(&self) -> &M {
        &self.regs
    }
    /// The configuration space handle.
    #[inline]
    pub const fn pci(&self) -> &C {
        &self.pci
    }
    /// The configuration.
    #[inline]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The bounds in use.
    #[inline]
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// The feature set in force: the one resolved at attach, less the
    /// interrupt (and with it Host Notify) if `init_pci` found completion
    /// routed to SMI#.
    #[inline]
    pub const fn features(&self) -> Features {
        let smi = match &self.saved {
            Some(s) => s.smi(),
            None => false,
        };
        quirks::apply_probe(self.resolved, smi, self.cfg.irq_connected)
    }
    /// What `init_pci` saved, once it has run.
    #[inline]
    pub const fn saved(&self) -> Option<&Saved> {
        self.saved.as_ref()
    }
    /// Is SPD write disable set (`SMBHSTCFG_SPD_WD`, Lynx Point and
    /// later)? Then EEPROMs at `0x50..=0x57` are read-only and I2C block
    /// reads carry the read bit.
    #[inline]
    pub const fn spd_write_disabled(&self) -> bool {
        match &self.saved {
            Some(s) => HstCfg(s.hstcfg).is_set(HstCfg::SPD_WD),
            None => false,
        }
    }

    /// `i801_func`: what the adapter offers.
    #[must_use]
    pub const fn func(&self) -> Func {
        let f = self.features();
        let mut x = Func::SMBUS_QUICK.0
            | Func::SMBUS_BYTE.0
            | Func::SMBUS_BYTE_DATA.0
            | Func::SMBUS_WORD_DATA.0
            | Func::SMBUS_PROC_CALL.0
            | Func::SMBUS_BLOCK_DATA.0
            | Func::SMBUS_WRITE_I2C_BLOCK.0;
        if f.contains(Features::SMBUS_PEC) {
            x |= Func::SMBUS_PEC.0;
        }
        if f.contains(Features::BLOCK_PROC) {
            x |= Func::SMBUS_BLOCK_PROC_CALL.0;
        }
        if f.contains(Features::I2C_BLOCK_READ) {
            x |= Func::SMBUS_READ_I2C_BLOCK.0;
        }
        if f.contains(Features::HOST_NOTIFY) {
            x |= Func::SMBUS_HOST_NOTIFY.0;
        }
        Func(x)
    }

    /// The probe-time hardware setup of `i801_probe`: enable the host in
    /// `SMBHSTCFG` with SMBus timing (`i801_setup_hstcfg`), note whether
    /// completion goes to SMI# (then no interrupt), clear `SMBAUXCTL`'s
    /// CRC and E32B, and save `SMBHSTCNT` (and `SMBSLVCMD` with Host
    /// Notify) for [`restore`](Self::restore). Sync: it only logs.
    pub fn init_pci<H: Diag + ?Sized>(&mut self, hal: &H) -> Result<Saved> {
        if self.regs.read(SMBHSTCNT).0 == 0xff {
            return Err(Error::Gone);
        }
        let orig = HstCfg(self.pci.read8(SMBHSTCFG));
        self.write_hstcfg(orig.without(HstCfg::I2C_EN).with(HstCfg::HST_EN, 1).0);
        if !orig.is_set(HstCfg::HST_EN) {
            log!(hal, Info, "enabling SMBus device");
        }
        let smi = orig.is_set(HstCfg::SMB_SMI_EN);
        if smi {
            log!(hal, Debug, "SMBus using interrupt SMI#");
        }
        if orig.is_set(HstCfg::SPD_WD) {
            log!(hal, Info, "SPD Write Disable is set");
        }
        if self
            .resolved
            .intersects(Features::SMBUS_PEC.with(Features::BLOCK_BUFFER))
        {
            self.regs
                .modify(SMBAUXCTL, |a| a.without(AuxCtl::CRC).without(AuxCtl::E32B));
        }
        let host_notify = quirks::apply_probe(self.resolved, smi, self.cfg.irq_connected)
            .contains(Features::HOST_NOTIFY);
        let saved = Saved {
            hstcfg: orig.0,
            hstcnt: self.regs.read(SMBHSTCNT).without(HstCnt::KILL).0,
            slvcmd: if host_notify {
                self.regs.read(SMBSLVCMD).0
            } else {
                0
            },
        };
        self.saved = Some(saved);
        let f = self.features();
        log!(
            hal,
            Info,
            "SMBus {} {} features {:?}",
            if f.contains(Features::IDF) {
                "I801 IDF"
            } else {
                "I801"
            },
            self.cfg.pci_id,
            f
        );
        Ok(saved)
    }

    pub(crate) fn write_hstcfg(&self, v: u8) {
        self.pci.write8(SMBHSTCFG, v);
    }

    /// `i801_enable_host_notify`: interrupt on Host Notify, none from
    /// SMBALERT#, and clear a pending notification. Does nothing without
    /// `FEATURE_HOST_NOTIFY`; returns whether it was enabled.
    pub fn enable_host_notify(&mut self) -> bool {
        if !self.features().contains(Features::HOST_NOTIFY) {
            return false;
        }
        let orig = self.saved.map_or(0, |s| s.slvcmd);
        self.regs.write(
            SMBSLVCMD,
            SlvCmd(orig)
                .with(SlvCmd::HST_NTFY_INTREN, 1)
                .with(SlvCmd::SMBALERT_DISABLE, 1),
        );
        self.regs
            .write(SMBSLVSTS, SlvSts(0).with(SlvSts::HST_NTFY_STS, 1));
        true
    }

    /// `i801_disable_host_notify`: put `SMBSLVCMD` back.
    pub fn disable_host_notify(&mut self) {
        if self.features().contains(Features::HOST_NOTIFY) {
            self.regs
                .write(SMBSLVCMD, SlvCmd(self.saved.map_or(0, |s| s.slvcmd)));
        }
    }

    /// The interrupt entry for a caller that keeps the controller in its
    /// interrupt context: read and acknowledge a Host Notify
    /// (`i801_host_notify_isr`). Sync, never waits.
    #[inline]
    pub fn take_irq(&self) -> Irq {
        take_irq(&self.regs, self.features().contains(Features::HOST_NOTIFY))
    }

    /// A handle for the interrupt context, separate from the controller a
    /// control path may be holding across a transaction.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
            host_notify: self.features().contains(Features::HOST_NOTIFY),
        }
    }

    /// `i801_remove` / `i801_shutdown`: disable Host Notify and put
    /// `SMBHSTCNT` and `SMBHSTCFG` back as firmware left them. A no-op
    /// before `init_pci`.
    pub fn restore(&mut self) {
        let host_notify = self.features().contains(Features::HOST_NOTIFY);
        let Some(s) = self.saved.take() else {
            return;
        };
        if host_notify {
            self.regs.write(SMBSLVCMD, SlvCmd(s.slvcmd));
        }
        self.regs.write(SMBHSTCNT, HstCnt(s.hstcnt));
        self.write_hstcfg(s.hstcfg);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Bars([u32; 6]);
    impl PciConfig for Bars {
        fn read32(&self, offset: u16) -> u32 {
            self.0
                .get(usize::from(offset.wrapping_sub(0x10) / 4))
                .copied()
                .unwrap_or(0)
        }
        fn write32(&self, _: u16, _: u32) {}
    }

    #[test]
    fn bar_choice() {
        assert_eq!(
            SmbusBar::read_from(&Bars([0, 0, 0, 0, 0xb101, 0])),
            Ok(SmbusBar::Io(0xb100))
        );
        assert_eq!(
            SmbusBar::read_from(&Bars([0xfe01_0004, 0x1, 0, 0, 0xb101, 0])),
            Ok(SmbusBar::Mem(0x1_fe01_0000))
        );
        // Unassigned, or (found by Kani) beyond the 16-bit port space.
        for io in [0, 1, 0x1_0001] {
            assert_eq!(
                SmbusBar::read_from(&Bars([0, 0, 0, 0, io, 0])),
                Err(Unsupported::NoBaseAddress.into())
            );
        }
    }
}
