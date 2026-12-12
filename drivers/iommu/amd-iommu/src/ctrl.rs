//! The control path: attach, PCI capability and errata, firmware handoff,
//! enable (device table, command buffer, flush of every cache, event log)
//! and disable, the interrupt status.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `init_iommu_one()`'s register reads, `early_iommu_features_init()`, `init_translation_status()` |
//! | [`Controller::init_pci`] | `iommu_init_pci()`: the capability header, `amd_iommu_erratum_746_workaround()`, `amd_iommu_ats_write_check_workaround()` |
//! | [`Controller::handoff`] | `init_iommu_one_late()`: "Translation was enabled ... but we are not in kdump mode", `iommu_disable()` |
//! | [`Controller::disable`] | `iommu_disable()` |
//! | [`Controller::enable`] | `early_enable_iommu()` (`iommu_init_flags()`, `iommu_set_device_table()`, `iommu_enable_command_buffer()`, `iommu_enable()`, `amd_iommu_flush_all_caches()`), `iommu_enable_event_buffer()` |
//! | [`Controller::reset_cmd_buffer`] | `amd_iommu_reset_cmd_buffer()` |
//! | [`Controller::restart_event_log`] | `amd_iommu_restart_event_logging()` |
//! | [`IrqHandle::take_irq`] | `amd_iommu_handle_irq()`'s status read and acknowledgement |

use hw::time::{ms, s, us};
use hw::{Barrier, Bound, Diag, DmaBuffer, Mmio, PciConfig, PciKey, Sleep, lifecycle, log, wait};

use crate::cmdbuf::CmdBuffer;
use crate::error::{Error, Invalid, Result, Wait};
use crate::evtlog::EventLog;
use crate::quirks::{self, Cpu, Quirks};
use crate::regs::{
    CTRL_INV_TO_1S, Control, MMIO_CMD_BUF_OFFSET, MMIO_CMD_HEAD_OFFSET, MMIO_CMD_TAIL_OFFSET,
    MMIO_CONTROL_OFFSET, MMIO_DEV_TABLE_OFFSET, MMIO_EVT_BUF_OFFSET, MMIO_EVT_HEAD_OFFSET,
    MMIO_EVT_TAIL_OFFSET, MMIO_EXT_FEATURES, MMIO_STATUS_OFFSET, Status,
};
use crate::table::DeviceTable;
use crate::wire::features::{CapHeader, CapMisc, Features, IOMMU_CAP_ID, PciCaps};
use crate::wire::ivrs::{
    IVHD_FLAG_HT_TUN_EN, IVHD_FLAG_ISOC_EN, IVHD_FLAG_PASSPW_EN, IVHD_FLAG_RESPASSPW_EN, Ivhd,
    Ivrs, IvrsError,
};

/// Every bounded wait, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// A completion wait's store: Linux `wait_on_sem()` polls every
    /// microsecond `LOOP_TIMEOUT` (100000) times, then "Completion-Wait
    /// loop timed out".
    pub completion: Bound,
    /// Room in the command buffer: `__iommu_queue_command_sync()`, the
    /// same 100 ms, then "Command buffer timeout".
    pub command_space: Bound,
    /// `CmdBufRun`/`EventLogRun` clearing after disable. Linux does not
    /// wait; this uses its `MMIO_STATUS_TIMEOUT` loop (2000000 polls 10 µs
    /// apart, `iommu_ga_log_enable()`), so a dead IOMMU ends in an error.
    pub stop: Bound,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        completion: Bound::new(ms(100), us(1)),
        command_space: Bound::new(ms(100), us(1)),
        stop: Bound::new(s(20), us(10)),
    };
}

/// Caller-supplied configuration: what the IVRS table and the CPU say.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The IVHD block's feature enables (`iommu->acpi_flags`).
    pub ivhd_flags: u8,
    /// The IVHD type 11h/40h EFR image, when `IVinfo.EFRSup` makes it valid
    /// (Linux prefers it to the MMIO register).
    pub ivhd_efr: Option<u64>,
    /// The IVHD says host translation is off (`HATDis`).
    pub host_translation_disabled: bool,
    /// `IVinfo`'s virtual address size (0 = not reported).
    pub va_size: u8,
    /// The highest requester id of the segment (sizes the device table).
    pub last_devid: u16,
    /// Quirks ([`quirks::quirks_for`]).
    pub quirks: Quirks,
    /// Raise the event log interrupt (`CONTROL_EVT_INT_EN`, which Linux
    /// sets once its MSI is set up); polled embedders leave it off.
    pub event_interrupt: bool,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
}

impl Config {
    /// No IVRS information, no quirks, Linux's bounds; every device id.
    pub const LINUX: Self = Self {
        ivhd_flags: 0,
        ivhd_efr: None,
        host_translation_disabled: false,
        va_size: 0,
        last_devid: 0xffff,
        quirks: Quirks::NONE,
        event_interrupt: false,
        timeouts: Timeouts::LINUX,
    };

    /// Linux's configuration for the IOMMU PCI function `key` (class
    /// 0806h, "IOMMU") on `cpu`; `None` for any other function. Fill in
    /// the IVRS facts with [`with_ivrs`](Self::with_ivrs).
    #[must_use]
    pub fn for_pci(key: PciKey, cpu: Cpu) -> Option<Self> {
        (key.class >> 8 == 0x0806).then(|| Self {
            quirks: quirks::quirks_for(key, cpu),
            ..Self::LINUX
        })
    }

    /// The facts the IVRS table gives about `unit` (one of `ivrs.units()`).
    pub fn with_ivrs(self, ivrs: &Ivrs<'_>, unit: &Ivhd<'_>) -> Result<Self, IvrsError> {
        Ok(Self {
            ivhd_flags: unit.flags,
            ivhd_efr: unit.efr.filter(|_| ivrs.efr_supported()),
            host_translation_disabled: unit.host_translation_disabled(),
            va_size: ivrs.va_size(),
            last_devid: ivrs.last_devid(unit.segment)?.unwrap_or(0),
            ..self
        })
    }
}

/// Where the IOMMU is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed; the registers have only been read.
    New,
    /// Off: translation, command buffer and logs disabled.
    Disabled,
    /// Translating (`CONTROL.IOMMU_EN`), the command buffer and event log
    /// running.
    Running,
    /// A wait timed out or the IOMMU vanished; [`handoff`](Controller::handoff)
    /// again.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Disabled => Reset,
        Running => Running,
        Failed => Failed,
    }
}

/// What the driver found (Linux `init_translation_status()`,
/// `late_iommu_features_init()`, `iommu_init_pci()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Detected {
    /// Firmware (or a previous kernel) left translation on.
    pub translation_was_enabled: bool,
    /// The MMIO EFR, as read at attach.
    pub mmio_efr: u64,
    /// The IVHD's EFR image disagrees with the MMIO register (Linux warns
    /// "EFR mismatch" and uses the IVHD's).
    pub efr_mismatch: bool,
    /// The PCI capability block, once [`init_pci`](Controller::init_pci) read it.
    pub pci: Option<PciCaps>,
}

/// What table, domain and command-buffer code needs to know about the
/// IOMMU: plain data from [`Controller::unit`], so they never need the
/// controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Unit {
    /// The extended features in effect.
    pub features: Features,
    /// The IOMMU caches not-present entries (PCI capability `NpCache`):
    /// maps owe flushes, ranges are flushed in aligned pieces.
    pub np_cache: bool,
    /// The highest requester id.
    pub last_devid: u16,
    /// IOVA bits a host table may use (`amd_iommu_hpt_vasize`); `None`
    /// without host translation.
    pub va_bits: Option<u8>,
}

/// What [`Controller::on_irq`] asks of the owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Escalation {
    /// Nothing beyond draining the event log.
    None,
    /// The event log overflowed: drain it, then
    /// [`restart_event_log`](Controller::restart_event_log)
    /// (`amd_iommu_restart_event_logging()`).
    RestartEventLog,
    /// The IOMMU is gone; the controller is [`State::Failed`].
    Gone,
}

/// One IOMMU's registers and global state.
///
/// Generic over the caller's register handle `M` (the IVHD's MMIO window).
/// Holds no memory: the device table, command buffer, event log and
/// domains are values of their own. See the [crate docs](crate).
pub struct Controller<M> {
    regs: M,
    cfg: Config,
    features: Features,
    state: State,
    detected: Detected,
}

impl<M: Mmio> Controller<M> {
    /// Attach: read `CONTROL` and the EFR and decide the features (the
    /// IVHD's EFR image when there is one, else the register). Writes
    /// nothing.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let control: Control = regs.read(MMIO_CONTROL_OFFSET);
        let efr: u64 = regs.read(MMIO_EXT_FEATURES).0;
        // A removal between two halves leaves one all ones; both registers
        // have reserved bits in each half.
        let torn = |v: u64| v as u32 == u32::MAX || (v >> 32) as u32 == u32::MAX;
        if torn(control.0) || torn(efr) {
            return Err(Error::Gone);
        }
        let features = Features::new(cfg.ivhd_efr.unwrap_or(efr));
        Ok(Self {
            regs,
            cfg,
            features,
            state: State::New,
            detected: Detected {
                translation_was_enabled: control.is_set(Control::IOMMU_EN),
                mmio_efr: efr,
                efr_mismatch: cfg.ivhd_efr.is_some_and(|e| e != efr),
                pci: None,
            },
        })
    }

    /// The features in effect.
    #[must_use]
    pub const fn features(&self) -> Features {
        self.features
    }
    /// The configuration, as given to [`new`](Self::new).
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Current state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// What the driver found.
    #[must_use]
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The register handle.
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// The IOMMU as table, domain and command-buffer code need it.
    #[must_use]
    pub fn unit(&self) -> Unit {
        let va = if self.cfg.host_translation_disabled {
            None
        } else {
            self.features.host_va_bits(self.cfg.va_size)
        };
        Unit {
            features: self.features,
            np_cache: self.detected.pci.is_some_and(|p| p.header.np_cache()),
            last_devid: if self.cfg.quirks.contains(Quirks::FORCE_MAX_DEV_TABLE) {
                0xffff
            } else {
                self.cfg.last_devid
            },
            va_bits: va,
        }
    }
    /// Does the device table get every id ([`Quirks::FORCE_MAX_DEV_TABLE`])?
    #[must_use]
    pub fn force_max_dev_table(&self) -> bool {
        self.cfg.quirks.contains(Quirks::FORCE_MAX_DEV_TABLE)
    }
    /// Read `STATUS`.
    #[must_use]
    pub fn status(&self) -> Status {
        self.regs.read(MMIO_STATUS_OFFSET)
    }
    /// Read `CONTROL`.
    #[must_use]
    pub fn control(&self) -> Control {
        self.regs.read(MMIO_CONTROL_OFFSET)
    }

    fn fail<H: Diag + ?Sized>(&mut self, hal: &H, e: Error) -> Error {
        lifecycle::enter(hal, &mut self.state, State::Failed);
        e
    }

    fn require(&self, ok: bool) -> Result<()> {
        if ok {
            Ok(())
        } else {
            Err(Invalid::State { state: self.state }.into())
        }
    }

    /// Linux `iommu_feature_set()`: read `CONTROL`, change it, write it
    /// back, ordered after every earlier write to table and buffer memory.
    fn modify_control<B: Barrier + ?Sized>(
        &self,
        b: &B,
        f: impl FnOnce(Control) -> Control,
    ) -> Result<()> {
        let c: Control = self.regs.read(MMIO_CONTROL_OFFSET);
        if c.0 as u32 == u32::MAX || (c.0 >> 32) as u32 == u32::MAX {
            return Err(Error::Gone);
        }
        b.fence(hw::Fence::DmaWrite);
        self.regs.write(MMIO_CONTROL_OFFSET, f(c));
        Ok(())
    }

    /// Linux `iommu_init_pci()`'s part that is this IOMMU's: read the
    /// capability block at `cap_ptr` (the IVHD's) in the IOMMU function's
    /// configuration space `cfg` (not-present caching, device IOTLB, EFR
    /// valid) and apply the CPU errata the quirks name. Optional: without
    /// it the driver assumes no not-present caching.
    pub fn init_pci<H: Diag + ?Sized>(
        &mut self,
        hal: &H,
        cfg: &impl PciConfig,
        cap_ptr: u16,
    ) -> Result<PciCaps> {
        let header = CapHeader(cfg.read32(cap_ptr));
        if header.0 == u32::MAX {
            return Err(Error::Gone);
        }
        if header.id() != IOMMU_CAP_ID {
            return Err(Invalid::Capability { id: header.id() }.into());
        }
        let caps = PciCaps {
            header,
            range: cfg.read32(cap_ptr + 0x0c),
            misc: CapMisc(cfg.read32(cap_ptr + 0x10)),
        };
        if header.np_cache() {
            log!(hal, Info, "Using strict mode due to virtualization");
        }
        if self.cfg.quirks.contains(Quirks::ERRATUM_746) {
            // linux: amd_iommu_erratum_746_workaround(): NB indirect 0x90 bit 2.
            cfg.write32(0xf0, 0x90);
            let v = cfg.read32(0xf4);
            if v & (1 << 2) == 0 {
                cfg.write32(0xf0, 0x90 | (1 << 8));
                cfg.write32(0xf4, v | (1 << 2));
                cfg.write32(0xf0, 0x90);
                log!(hal, Info, "Applying erratum 746 workaround");
            }
        }
        if self.cfg.quirks.contains(Quirks::ATS_WRITE_CHECK) {
            // linux: amd_iommu_ats_write_check_workaround(): L2_DEBUG_3 (0x47) bit 0.
            cfg.write32(0xf0, 0x47);
            let v = cfg.read32(0xf4);
            if v & 1 == 0 {
                cfg.write32(0xf0, 0x47 | (1 << 8));
                cfg.write32(0xf4, v | 1);
                log!(hal, Info, "Applying ATS write check workaround");
            }
        }
        self.detected.pci = Some(caps);
        Ok(caps)
    }

    /// Take the IOMMU over from firmware (or a previous kernel): if
    /// translation was on, say so as Linux does ("Translation was enabled
    /// ... but we are not in kdump mode"); then [`disable`](Self::disable)
    /// everything. Also the recovery path from [`State::Failed`].
    pub async fn handoff<H: Sleep + Barrier + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let c = self.control();
        if c.0 as u32 == u32::MAX {
            return Err(self.fail(hal, Error::Gone));
        }
        if c.is_set(Control::IOMMU_EN) {
            log!(
                hal,
                Warn,
                "Translation was enabled but we are not in kdump mode; disabling it"
            );
        }
        if self.detected.efr_mismatch {
            log!(
                hal,
                Warn,
                "EFR mismatch. Use IVHD EFR ({:#x}), MMIO EFR {:#x}",
                self.features.raw(),
                self.detected.mmio_efr
            );
        }
        self.disable(hal).await
    }

    /// Linux `iommu_disable()`: command buffer off, then the event, PPR
    /// and GA logs and their interrupts, then translation (and the
    /// interrupt-table cache disable); then wait for `CmdBufRun` and
    /// `EventLogRun` to clear (the specification's handshake; Linux does
    /// not wait), bounded by [`Timeouts::stop`].
    pub async fn disable<H: Sleep + Barrier + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let r = self.disable_inner(hal).await;
        match r {
            Ok(()) => {
                lifecycle::enter(hal, &mut self.state, State::Disabled);
                Ok(())
            }
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    async fn disable_inner<H: Sleep + Barrier + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.modify_control(hal, |c| c.with(Control::CMDBUF_EN, 0))?;
        self.modify_control(hal, |c| {
            c.with(Control::EVT_INT_EN, 0)
                .with(Control::EVT_LOG_EN, 0)
                .with(Control::GALOG_EN, 0)
                .with(Control::GAINT_EN, 0)
                .with(Control::PPRLOG_EN, 0)
                .with(Control::PPRINT_EN, 0)
        })?;
        self.modify_control(hal, |c| {
            c.with(Control::IOMMU_EN, 0).with(Control::IRTCACHEDIS, 0)
        })?;
        let bound = self.cfg.timeouts.stop;
        wait::bit(
            hal,
            Wait::CommandBufferStop,
            &self.regs,
            MMIO_STATUS_OFFSET,
            Status::CMDBUF_RUN,
            false,
            bound,
        )
        .await?;
        wait::bit(
            hal,
            Wait::EventLogStop,
            &self.regs,
            MMIO_STATUS_OFFSET,
            Status::EVT_RUN,
            false,
            bound,
        )
        .await?;
        Ok(())
    }

    /// Turn the IOMMU on (Linux `early_enable_iommu()` and
    /// `iommu_enable_event_buffer()`): the IVHD's feature enables, coherent
    /// walks and a 1 s device-IOTLB time-out (`iommu_init_flags()`); the
    /// device table base; the command buffer base with head and tail 0 and
    /// `CmdBufEn` (`amd_iommu_reset_cmd_buffer()`); `IOMMU_EN`; every cache
    /// flushed (`amd_iommu_flush_all_caches()`); the event log base with
    /// head and tail 0 and `EventLogEn` (and its interrupt if configured).
    ///
    /// Valid after [`handoff`](Self::handoff) or [`disable`](Self::disable).
    /// From here every device whose entry is valid is translated as its
    /// entry says.
    pub async fn enable<H, M2, M3, D, D2, D3>(
        &mut self,
        hal: &H,
        table: &DeviceTable<D>,
        cmd: &mut CmdBuffer<M2, D2>,
        log: &mut EventLog<M3, D3>,
    ) -> Result<()>
    where
        H: Sleep + Barrier + Diag + ?Sized,
        M2: Mmio,
        M3: Mmio,
        D: DmaBuffer,
        D2: DmaBuffer,
        D3: DmaBuffer,
    {
        self.require(self.state == State::Disabled)?;
        match self.enable_inner(hal, table, cmd, log).await {
            Ok(()) => {
                lifecycle::enter(hal, &mut self.state, State::Running);
                Ok(())
            }
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    async fn enable_inner<H, M2, M3, D, D2, D3>(
        &mut self,
        hal: &H,
        table: &DeviceTable<D>,
        cmd: &mut CmdBuffer<M2, D2>,
        log: &mut EventLog<M3, D3>,
    ) -> Result<()>
    where
        H: Sleep + Barrier + Diag + ?Sized,
        M2: Mmio,
        M3: Mmio,
        D: DmaBuffer,
        D2: DmaBuffer,
        D3: DmaBuffer,
    {
        let flags = self.cfg.ivhd_flags;
        let eph = self.features.enhanced_ppr();
        self.modify_control(hal, |c| init_flags(c, flags, eph))?;
        hal.fence(hw::Fence::DmaWrite);
        self.regs
            .write(MMIO_DEV_TABLE_OFFSET, table.base_register());
        self.regs.write(MMIO_CMD_BUF_OFFSET, cmd.base_register());
        self.reset_cmd_buffer(hal, cmd)?;
        self.modify_control(hal, |c| c.with(Control::IOMMU_EN, 1))?;
        let unit = Unit {
            last_devid: table.last_devid(),
            ..self.unit()
        };
        cmd.flush_all(hal, &unit).await?;
        self.regs.write(MMIO_EVT_BUF_OFFSET, log.base_register());
        self.regs.write(MMIO_EVT_HEAD_OFFSET, 0);
        self.regs.write(MMIO_EVT_TAIL_OFFSET, 0);
        log.reset();
        let int = self.cfg.event_interrupt;
        self.modify_control(hal, |c| {
            c.with(Control::EVT_LOG_EN, 1)
                .with(Control::EVT_INT_EN, u64::from(int))
        })?;
        Ok(())
    }

    /// Linux `amd_iommu_reset_cmd_buffer()`: `CmdBufEn` off, head and tail
    /// 0, `CmdBufEn` on, the buffer's indices back to 0. The way back from
    /// [`Fault::CommandBufferStopped`](crate::Fault::CommandBufferStopped);
    /// what was queued and not fetched is lost (the event log names the
    /// command that stopped it).
    pub fn reset_cmd_buffer<B: Barrier + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        b: &B,
        cmd: &mut CmdBuffer<M2, D2>,
    ) -> Result<()> {
        self.modify_control(b, |c| c.with(Control::CMDBUF_EN, 0))?;
        self.regs.write(MMIO_CMD_HEAD_OFFSET, 0);
        self.regs.write(MMIO_CMD_TAIL_OFFSET, 0);
        cmd.reset();
        self.modify_control(b, |c| c.with(Control::CMDBUF_EN, 1))
    }

    /// Linux `amd_iommu_restart_event_logging()`, after the owner drained
    /// the log of an overflow: if `EventLogRun` is clear, log off, its
    /// interrupt off, the overflow acknowledged, both back on. `Ok(false)`
    /// if the log was still running (nothing done).
    pub fn restart_event_log<B: Barrier + Diag + ?Sized>(&mut self, b: &B) -> Result<bool> {
        let s = self.status();
        if s.is_all_ones() {
            return Err(Error::Gone);
        }
        if s.is_set(Status::EVT_RUN) {
            return Ok(false);
        }
        log!(b, Info, "IOMMU Event log restarting");
        self.modify_control(b, |c| c.with(Control::EVT_LOG_EN, 0))?;
        self.modify_control(b, |c| c.with(Control::EVT_INT_EN, 0))?;
        self.regs
            .write(MMIO_STATUS_OFFSET, Status(0).with(Status::EVT_OVERFLOW, 1));
        let int = self.cfg.event_interrupt;
        self.modify_control(b, |c| c.with(Control::EVT_INT_EN, u64::from(int)))?;
        self.modify_control(b, |c| c.with(Control::EVT_LOG_EN, 1))?;
        Ok(true)
    }

    /// Apply what an interrupt (or a poll) found: an overflowed event log
    /// asks for a restart once drained; a vanished IOMMU fails the
    /// controller.
    pub fn on_irq<H: Diag + ?Sized>(&mut self, hal: &H, irq: Irq) -> Escalation {
        if irq.is_gone() {
            lifecycle::enter(hal, &mut self.state, State::Failed);
            return Escalation::Gone;
        }
        if irq.overflowed() {
            return Escalation::RestartEventLog;
        }
        Escalation::None
    }

    /// A handle for the IOMMU's interrupt: the register handle only. Lives
    /// in the IRQ context.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
        }
    }

    /// Read and acknowledge the status now, from the control context (an
    /// [`IrqHandle::take_irq`] for a caller that polls).
    pub fn take_irq(&self) -> Irq {
        IrqHandle { regs: &self.regs }.take_irq()
    }
}

/// Linux `iommu_init_flags()` as a function of `CONTROL`: the IVHD's
/// HyperTransport tunnel, pass-posted-write, response-pass-posted-write
/// and isochronous enables, coherent table walks, a 1 s device-IOTLB
/// time-out, and enhanced PPR handling when the IOMMU has it.
#[must_use]
pub fn init_flags(c: Control, ivhd_flags: u8, enhanced_ppr: bool) -> Control {
    let on = |f: u8| u64::from(ivhd_flags & f != 0);
    let c = c
        .with(Control::HT_TUN_EN, on(IVHD_FLAG_HT_TUN_EN))
        .with(Control::PASSPW_EN, on(IVHD_FLAG_PASSPW_EN))
        .with(Control::RESPASSPW_EN, on(IVHD_FLAG_RESPASSPW_EN))
        .with(Control::ISOC_EN, on(IVHD_FLAG_ISOC_EN))
        .with(Control::COHERENT_EN, 1)
        .with(Control::INV_TIMEOUT, CTRL_INV_TO_1S);
    if enhanced_ppr {
        c.with(Control::EPH_EN, 1)
    } else {
        c
    }
}

/// The IOMMU's interrupt handle: the register handle (`Clone`, no `hal`).
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
}

/// What one interrupt found: `STATUS` before and after acknowledging.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// `STATUS` as read.
    pub status: Status,
    /// `STATUS` read again after the acknowledgement (hardware bug
    /// ERBT1312: the IOMMU may set an interrupt bit again as it is
    /// cleared, so Linux re-reads and loops).
    pub after: Status,
}

impl Irq {
    /// Did `STATUS` read all ones (the IOMMU is gone)?
    #[must_use]
    pub fn is_gone(&self) -> bool {
        self.status.is_all_ones()
    }
    /// Events were logged: drain the [`EventLog`].
    #[must_use]
    pub fn events(&self) -> bool {
        !self.is_gone() && self.status.is_set(Status::EVT_INT)
    }
    /// The event log overflowed and stopped.
    #[must_use]
    pub fn overflowed(&self) -> bool {
        !self.is_gone() && self.status.is_set(Status::EVT_OVERFLOW)
    }
    /// A completion wait with the interrupt flag finished.
    #[must_use]
    pub fn completion(&self) -> bool {
        !self.is_gone() && self.status.is_set(Status::COM_WAIT_INT)
    }
    /// Interrupt bits are set again after the acknowledgement: take the
    /// interrupt again (Linux's `while (status & mask)` loop).
    #[must_use]
    pub fn still_pending(&self) -> bool {
        !self.after.is_all_ones() && self.after.0 & Status::ACK != 0
    }
}

impl<M: Mmio> IrqHandle<M> {
    /// Linux `amd_iommu_handle_irq()`'s register work: read `STATUS`,
    /// write back the interrupt and overflow bits that are set (write 1
    /// to clear), read it again. The owner drains the event log for
    /// [`Irq::events`] and hands the result to
    /// [`Controller::on_irq`].
    pub fn take_irq(&self) -> Irq {
        let status: Status = self.regs.read(MMIO_STATUS_OFFSET);
        if status.is_all_ones() {
            return Irq {
                status,
                after: status,
            };
        }
        let ack = status.0 & Status::ACK;
        if ack == 0 {
            return Irq {
                status,
                after: status,
            };
        }
        self.regs.write(MMIO_STATUS_OFFSET, Status(ack));
        Irq {
            status,
            after: self.regs.read(MMIO_STATUS_OFFSET),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_init_flags() {
        let c = init_flags(
            Control(0).with(Control::HT_TUN_EN, 1),
            IVHD_FLAG_PASSPW_EN,
            false,
        );
        assert!(!c.is_set(Control::HT_TUN_EN));
        assert!(c.is_set(Control::PASSPW_EN) && c.is_set(Control::COHERENT_EN));
        assert_eq!(c.get(Control::INV_TIMEOUT), 4);
        assert!(init_flags(Control(0), 0, true).is_set(Control::EPH_EN));
    }
}
