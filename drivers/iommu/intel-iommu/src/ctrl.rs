//! The control path: firmware handoff, the root table pointer, queued
//! invalidation on and off, translation on and off, protected memory,
//! write-buffer and register-based invalidation, the fault event.
//!
//! Every `async fn` yields only through [`Sleep::sleep`] inside a labelled
//! [`hw::wait`]. Linux spins on these with `IOMMU_WAIT_OP` and panics after
//! `DMAR_OPERATION_TIMEOUT` ("DMAR hardware is malfunctioning"); here the
//! same bound ends in [`Error::Timeout`] and the controller is
//! [`State::Failed`].
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `alloc_iommu()`'s register reads, `iommu_calculate_agaw()` |
//! | [`Controller::handoff`] | `intel_iommu_init_qi()` (`dmar_fault(-1)`, `dmar_disable_qi()`), `init_translation_status()` + `iommu_disable_translation()` |
//! | [`Controller::set_root_table`] | `iommu_flush_write_buffer()` + `iommu_set_root_entry()` |
//! | [`Controller::enable_queue`] / [`disable_queue`](Controller::disable_queue) | `__dmar_enable_qi()` / `dmar_disable_qi()` |
//! | [`Controller::enable_translation`] | `iommu_enable_translation()` + `iommu_disable_protect_mem_regions()` |
//! | [`Controller::disable_translation`] | `iommu_disable_translation()` |
//! | [`Controller::flush_write_buffer`] | `iommu_flush_write_buffer()` |
//! | [`Controller::invalidate`] | `__iommu_flush_context()`, `__iommu_flush_iotlb()` |
//! | [`IrqHandle::take_irq`] | `dmar_fault()` |
//! | [`Controller::set_fault_msi`], [`mask_fault_irq`](Controller::mask_fault_irq) | `dmar_msi_write()`, `dmar_msi_mask()`/`unmask()` |

use hw::time::{s, us};
use hw::{
    Barrier, Bound, Diag, DmaBuffer, Fence, Mmio, MsiMsg, PciKey, Sleep, lifecycle, log, wait,
};

use crate::error::{Error, Invalid, Result, Unsupported, Wait};
use crate::qi::InvQueue;
use crate::quirks::{self, Quirks};
use crate::regs::{
    Ccmd, DMAR_CAP_REG, DMAR_CCMD_REG, DMAR_ECAP_REG, DMAR_FEADDR_REG, DMAR_FECTL_REG,
    DMAR_FEDATA_REG, DMAR_FEUADDR_REG, DMAR_FSTS_REG, DMAR_GCMD_REG, DMAR_GSTS_REG, DMAR_IQA_REG,
    DMAR_IQH_REG, DMAR_IQT_REG, DMAR_PMEN_REG, DMAR_RTADDR_REG, DMAR_VER_REG, Fectl, Fsts, Gcmd,
    Gsts, Iotlb, Pmen, Rtaddr, Ver, frcd_reg, iotlb_reg, iva_reg,
};
use crate::table::RootTable;
use crate::wire::caps::{Agaw, Caps};
use crate::wire::fault::{DMA_FRCD_F, FaultRecord};
use crate::wire::inv::{Drain, Flush};

/// Every bounded wait, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// A `GSTS`, `CCMD`, `IOTLB` or `PMEN` handshake: Linux's
    /// `DMAR_OPERATION_TIMEOUT` (`tsc_khz * 10 * 1000` cycles: 10 s), after
    /// which `IOMMU_WAIT_OP` panics. Linux spins with `cpu_relax()`; the
    /// poll here only bounds the latency of a sleeping embedder.
    pub operation: Bound,
    /// An invalidation wait descriptor's status write. Linux
    /// `qi_submit_sync()` spins with no bound (checking `FSTS` each pass);
    /// this uses `DMAR_OPERATION_TIMEOUT` so a dead unit ends in an error.
    pub invalidation: Bound,
    /// `IQH` reaching `IQT` before the queue is disabled
    /// (`dmar_disable_qi()`, which then proceeds regardless).
    pub drain: Bound,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        operation: Bound::new(s(10), us(10)),
        invalidation: Bound::new(s(10), us(10)),
        drain: Bound::new(s(10), us(10)),
    };
}

/// Caller-supplied configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Platform quirks ([`quirks::platform_quirks`] over every PCI function).
    pub quirks: Quirks,
    /// This unit serves only the integrated graphics device (its DRHD
    /// scope is that one endpoint; Linux `drhd->gfx_dedicated`).
    pub gfx_dedicated: bool,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
}

impl Config {
    /// No quirks, Linux's bounds.
    pub const LINUX: Self = Self {
        quirks: Quirks::NONE,
        gfx_dedicated: false,
        timeouts: Timeouts::LINUX,
    };

    /// Linux's configuration for a platform whose PCI functions are `keys`
    /// (the fixups of `iommu.c` folded in).
    #[must_use]
    pub fn for_platform(keys: impl IntoIterator<Item = PciKey>) -> Self {
        Self {
            quirks: quirks::platform_quirks(keys),
            ..Self::LINUX
        }
    }
}

/// Where the unit is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed; the registers have only been read.
    New,
    /// Handed off from firmware: faults cleared, queued invalidation and
    /// translation off.
    Disabled,
    /// A root table is programmed (`GSTS.RTPS`); translation is off.
    RootSet,
    /// Translation is on (`GSTS.TES`).
    Translating,
    /// A handshake timed out or the unit vanished. Linux would have
    /// panicked; the caller may [`handoff`](Controller::handoff) again.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Disabled => Reset,
        RootSet => Configured,
        Translating => Running,
        Failed => Failed,
    }
}

/// What the driver found at handoff (Linux `init_translation_status()`
/// and the first `dmar_fault()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Detected {
    /// Firmware (or a previous kernel) left translation on.
    pub translation_was_enabled: bool,
    /// Firmware left queued invalidation on.
    pub queue_was_enabled: bool,
    /// Fault records pending at handoff, cleared then.
    pub stale_faults: u16,
}

/// What table code needs to know about the unit it programs: its
/// capabilities and whether table changes need a write-buffer flush
/// (`CAP.RWBF` or [`Quirks::RWBF`]). Plain data, from
/// [`Controller::unit`]; [`RootTable`] and [`Domain`](crate::domain::Domain)
/// take it so they never need the controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Unit {
    /// The capability registers.
    pub caps: Caps,
    /// Table changes need `GCMD.WBF`.
    pub rwbf: bool,
}

impl Unit {
    /// From capabilities and quirks.
    #[must_use]
    pub fn new(caps: Caps, quirks: Quirks) -> Self {
        Self {
            caps,
            rwbf: caps.rwbf() || quirks.contains(Quirks::RWBF),
        }
    }
}

/// One remapping unit's registers and global state.
///
/// Generic over the caller's register handle `M` (the DRHD's register
/// page). Holds no memory: the root table, the invalidation queue and the
/// domains are values of their own ([`RootTable`], [`InvQueue`],
/// [`Domain`](crate::domain::Domain)). See the [crate docs](crate).
pub struct Controller<M> {
    regs: M,
    caps: Caps,
    agaw: Agaw,
    cfg: Config,
    /// The persistent `GCMD` bits (`iommu->gcmd`: `TE`, `QIE`).
    gcmd: Gcmd,
    state: State,
    detected: Detected,
}

impl<M: Mmio> Controller<M> {
    /// Attach: read `GSTS`, `VER`, `CAP`, `ECAP` and validate them. Writes
    /// nothing.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let gsts: Gsts = regs.read(DMAR_GSTS_REG);
        if gsts.is_gone() {
            return Err(Error::Gone);
        }
        let ver: Ver = regs.read(DMAR_VER_REG);
        let cap = regs.read(DMAR_CAP_REG);
        let ecap = regs.read(DMAR_ECAP_REG);
        // A removal between the two halves of a 64-bit read leaves one half
        // all ones; both registers have reserved bits in each half.
        let torn = |v: u64| v as u32 == u32::MAX || (v >> 32) as u32 == u32::MAX;
        if ver.0 == u32::MAX || torn(cap.0) || torn(ecap.0) {
            return Err(Error::Gone);
        }
        let caps = Caps::new(ver, cap, ecap);
        let (major, minor) = caps.version();
        if major == 0 {
            return Err(Unsupported::Version { major, minor }.into());
        }
        let agaw = caps.agaw().ok_or(Unsupported::AddressWidth {
            sagaw: caps.sagaw(),
        })?;
        Ok(Self {
            regs,
            caps,
            agaw,
            cfg,
            gcmd: Gcmd(0),
            state: State::New,
            detected: Detected {
                translation_was_enabled: gsts.is_set(Gsts::TES),
                queue_was_enabled: gsts.is_set(Gsts::QIES),
                stale_faults: 0,
            },
        })
    }

    /// The capability registers.
    #[must_use]
    pub const fn caps(&self) -> &Caps {
        &self.caps
    }
    /// The page-table depth Linux would give a domain on this unit
    /// (`iommu->agaw`).
    #[must_use]
    pub const fn agaw(&self) -> Agaw {
        self.agaw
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
    /// What handoff found.
    #[must_use]
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The register handle.
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// Is queued invalidation on?
    #[must_use]
    pub fn queue_enabled(&self) -> bool {
        self.gcmd.is_set(Gcmd::QIE)
    }
    /// Is translation on?
    #[must_use]
    pub fn translating(&self) -> bool {
        self.gcmd.is_set(Gcmd::TE)
    }
    /// Must table changes be followed by a write-buffer flush
    /// (`rwbf_required()`: `CAP.RWBF` or the chipset quirk)?
    #[must_use]
    pub fn rwbf_required(&self) -> bool {
        self.caps.rwbf() || self.cfg.quirks.contains(Quirks::RWBF)
    }
    /// The unit as table code needs it.
    #[must_use]
    pub fn unit(&self) -> Unit {
        Unit::new(self.caps, self.cfg.quirks)
    }
    /// The drain flags IOTLB invalidations carry on this unit.
    #[must_use]
    pub fn drain(&self) -> Drain {
        Drain::of(&self.caps)
    }

    /// Read `GSTS`.
    #[must_use]
    pub fn gsts(&self) -> Gsts {
        self.regs.read(DMAR_GSTS_REG)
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

    /// Write `GCMD` = the persistent bits plus `oneshot`, ordered after
    /// every earlier write to table memory (Linux `writel()`).
    fn write_gcmd<B: Barrier + ?Sized>(&self, b: &B, oneshot: Gcmd) {
        b.fence(Fence::DmaWrite);
        self.regs
            .write(DMAR_GCMD_REG, Gcmd(self.gcmd.0 | oneshot.0));
    }

    /// Wait for a `GSTS` bit; any failure leaves the unit [`State::Failed`].
    async fn wait_gsts<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        what: Wait,
        bit: hw::Field<u32>,
        want: bool,
    ) -> Result<()> {
        let bound = self.cfg.timeouts.operation;
        match wait::bit(hal, what, &self.regs, DMAR_GSTS_REG, bit, want, bound).await {
            Ok(_) => Ok(()),
            Err(w) => Err(self.fail(hal, w.into())),
        }
    }

    // ------------------------------------------------------------------
    // Lifecycle
    // ------------------------------------------------------------------

    /// Take the unit over from firmware (or a previous kernel), as Linux
    /// `init_dmars()` does before building its own tables: clear and log
    /// pending faults (`dmar_fault(-1)`), turn queued invalidation off if
    /// it was on (`dmar_disable_qi()`), and turn translation off if it was
    /// on ("Translation was enabled ... but we are not in kdump mode").
    /// Also the recovery path from [`State::Failed`].
    pub async fn handoff<H: Sleep + Barrier + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let gsts = self.gsts();
        if gsts.is_gone() {
            return Err(self.fail(hal, Error::Gone));
        }
        // The hardware is the truth now, not a shadow from before a failure.
        self.gcmd = Gcmd(0)
            .with(Gcmd::TE, gsts.get(Gsts::TES))
            .with(Gcmd::QIE, gsts.get(Gsts::QIES));

        let handle = self.fault_reader();
        let irq = handle.take_irq();
        if irq.is_gone() {
            return Err(self.fail(hal, Error::Gone));
        }
        let mut stale = 0u16;
        for f in irq.faults() {
            log!(hal, Warn, "stale fault: {f}");
            stale = stale.saturating_add(1);
        }
        self.detected.stale_faults = stale.saturating_add(irq.dropped);

        if gsts.is_set(Gsts::QIES) {
            self.disable_queue(hal).await?;
        }
        if gsts.is_set(Gsts::TES) {
            log!(
                hal,
                Warn,
                "translation was enabled by firmware; disabling it"
            );
            self.gcmd = self.gcmd.with(Gcmd::TE, 0);
            self.write_gcmd(hal, Gcmd(0));
            self.wait_gsts(hal, Wait::TranslationDisable, Gsts::TES, false)
                .await?;
        }
        lifecycle::enter(hal, &mut self.state, State::Disabled);
        Ok(())
    }

    /// Program `root` as the root table (Linux `init_dmars()`:
    /// `iommu_flush_write_buffer()` then `iommu_set_root_entry()`):
    /// `RTADDR`, `GCMD.SRTP`, wait for `GSTS.RTPS`. Returns the
    /// invalidation the new root owes (global context cache and IOTLB,
    /// none with `CAP.ESRTPS`), to apply through
    /// [`invalidate`](Self::invalidate) or the queue.
    ///
    /// Valid after [`handoff`](Self::handoff) with translation off (Linux
    /// never swaps the root under live translation).
    pub async fn set_root_table<H, D>(&mut self, hal: &H, root: &RootTable<D>) -> Result<Flush>
    where
        H: Sleep + Barrier + Diag + ?Sized,
        D: DmaBuffer,
    {
        self.require(matches!(self.state, State::Disabled | State::RootSet))?;
        self.flush_write_buffer(hal).await?;
        hal.fence(Fence::DmaWrite);
        self.regs.write(
            DMAR_RTADDR_REG,
            Rtaddr(0).with(Rtaddr::RTA, root.bus_addr().0 >> 12),
        );
        self.write_gcmd(hal, Gcmd(0).with(Gcmd::SRTP, 1));
        self.wait_gsts(hal, Wait::RootTablePointer, Gsts::RTPS, true)
            .await?;
        lifecycle::enter(hal, &mut self.state, State::RootSet);
        Ok(Flush::root_table(&self.caps))
    }

    /// Turn queued invalidation on with `queue` (Linux `__dmar_enable_qi()`):
    /// `IQT` = 0, `IQA`, `GCMD.QIE`, wait for `GSTS.QIES`. The queue's
    /// indices restart at 0. Register-based invalidation is unavailable
    /// while it is on.
    pub async fn enable_queue<H, M2, D>(
        &mut self,
        hal: &H,
        queue: &mut InvQueue<M2, D>,
    ) -> Result<()>
    where
        H: Sleep + Barrier + Diag + ?Sized,
        M2: Mmio,
        D: DmaBuffer,
    {
        if !self.caps.queued_invalidation() {
            return Err(Unsupported::QueuedInvalidation.into());
        }
        self.require(!matches!(self.state, State::New | State::Failed))?;
        if self.queue_enabled() {
            self.disable_queue(hal).await?;
        }
        queue.reset();
        hal.fence(Fence::DmaWrite);
        self.regs.write(DMAR_IQT_REG, 0);
        self.regs.write(DMAR_IQA_REG, queue.iqa());
        self.gcmd = self.gcmd.with(Gcmd::QIE, 1);
        self.write_gcmd(hal, Gcmd(0));
        self.wait_gsts(hal, Wait::QueueEnable, Gsts::QIES, true)
            .await
    }

    /// Turn queued invalidation off (Linux `dmar_disable_qi()`): give the
    /// unit [`Timeouts::drain`] to fetch everything queued (`IQH == IQT`;
    /// Linux proceeds regardless, and so does this, reporting an
    /// [`Event::Ignored`](hw::Event)), clear `GCMD.QIE`, wait for
    /// `GSTS.QIES` to clear.
    pub async fn disable_queue<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<()> {
        if !self.caps.queued_invalidation() {
            return Ok(());
        }
        let gsts = self.gsts();
        if gsts.is_gone() {
            return Err(self.fail(hal, Error::Gone));
        }
        if !gsts.is_set(Gsts::QIES) {
            self.gcmd = self.gcmd.with(Gcmd::QIE, 0);
            return Ok(());
        }
        let regs = &self.regs;
        let drained = wait::until(hal, Wait::QueueDrain, self.cfg.timeouts.drain, || {
            let (h, t): (u32, u32) = (regs.read(DMAR_IQH_REG), regs.read(DMAR_IQT_REG));
            (h == t || h == u32::MAX).then_some(())
        })
        .await;
        // linux: dmar_disable_qi() stops waiting after DMAR_OPERATION_TIMEOUT
        // and disables the queue anyway.
        hw::ignore(hal, Wait::QueueDrain, drained.map_err(Error::from));
        self.gcmd = self.gcmd.with(Gcmd::QIE, 0);
        self.write_gcmd(hal, Gcmd(0));
        self.wait_gsts(hal, Wait::QueueDisable, Gsts::QIES, false)
            .await
    }

    /// Turn translation on (Linux `iommu_enable_translation()`), then
    /// release the protected memory regions (`iommu_disable_protect_mem_regions()`,
    /// which Linux does after enabling). Every device without a present
    /// context entry is blocked from here on.
    pub async fn enable_translation<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<()> {
        self.require(matches!(self.state, State::RootSet | State::Translating))?;
        self.gcmd = self.gcmd.with(Gcmd::TE, 1);
        self.write_gcmd(hal, Gcmd(0));
        self.wait_gsts(hal, Wait::TranslationEnable, Gsts::TES, true)
            .await?;
        self.disable_protected_memory(hal).await?;
        lifecycle::enter(hal, &mut self.state, State::Translating);
        Ok(())
    }

    /// Turn translation off (Linux `iommu_disable_translation()`); DMA
    /// passes through untranslated afterwards. On a graphics-dedicated unit
    /// of a platform with [`Quirks::SKIP_TE_DISABLE`] whose unit drains,
    /// Linux leaves translation on, and so does this (returning `Ok`).
    pub async fn disable_translation<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<()> {
        if self.cfg.quirks.contains(Quirks::SKIP_TE_DISABLE)
            && self.cfg.gfx_dedicated
            && (self.caps.read_drain() || self.caps.write_drain())
        {
            return Ok(());
        }
        self.gcmd = self.gcmd.with(Gcmd::TE, 0);
        self.write_gcmd(hal, Gcmd(0));
        self.wait_gsts(hal, Wait::TranslationDisable, Gsts::TES, false)
            .await?;
        if self.state == State::Translating {
            lifecycle::enter(hal, &mut self.state, State::RootSet);
        }
        Ok(())
    }

    /// Clear `PMEN.EPM` and wait for `PMEN.PRS` to clear, on units with
    /// protected memory regions (Linux `iommu_disable_protect_mem_regions()`).
    pub async fn disable_protected_memory<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<()> {
        if !self.caps.has_pmr() {
            return Ok(());
        }
        let pmen: Pmen = self.regs.read(DMAR_PMEN_REG);
        self.regs.write(DMAR_PMEN_REG, pmen.with(Pmen::EPM, 0));
        let bound = self.cfg.timeouts.operation;
        match wait::bit(
            hal,
            Wait::ProtectedMemory,
            &self.regs,
            DMAR_PMEN_REG,
            Pmen::PRS,
            false,
            bound,
        )
        .await
        {
            Ok(_) => Ok(()),
            Err(w) => Err(self.fail(hal, w.into())),
        }
    }

    /// `GCMD.WBF` and wait for `GSTS.WBFS` to clear, on units that need it
    /// (Linux `iommu_flush_write_buffer()`); a no-op elsewhere.
    pub async fn flush_write_buffer<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<()> {
        if !self.rwbf_required() {
            return Ok(());
        }
        self.write_gcmd(hal, Gcmd(0).with(Gcmd::WBF, 1));
        self.wait_gsts(hal, Wait::WriteBufferFlush, Gsts::WBFS, false)
            .await
    }

    /// Apply `flush` through the registers (Linux's register-based
    /// `iommu->flush` pair): write buffer, then `CCMD` (wait for `ICC` to
    /// clear), then `IVA`/`IOTLB` (wait for `IVT` to clear). Not available
    /// while queued invalidation is on (VT-d §6.5.2: software must use the
    /// queue then); use [`invalidate_queued`](Self::invalidate_queued).
    pub async fn invalidate<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        hal: &H,
        flush: Flush,
    ) -> Result<()> {
        if self.queue_enabled() && (flush.context.is_some() || flush.iotlb.is_some()) {
            return Err(Invalid::State { state: self.state }.into());
        }
        if flush.write_buffer {
            self.flush_write_buffer(hal).await?;
        }
        let bound = self.cfg.timeouts.operation;
        if let Some(c) = flush.context {
            hal.fence(Fence::DmaWrite);
            self.regs.write(DMAR_CCMD_REG, c.ccmd());
            let r = wait::bit(
                hal,
                Wait::ContextInvalidation,
                &self.regs,
                DMAR_CCMD_REG,
                Ccmd::ICC,
                false,
                bound,
            )
            .await;
            if let Err(w) = r {
                return Err(self.fail(hal, w.into()));
            }
        }
        if let Some(i) = flush.iotlb {
            let iro = self.caps.iotlb_reg_offset();
            let (iva, iotlb) = i.regs(self.drain());
            hal.fence(Fence::DmaWrite);
            if let Some(iva) = iva {
                self.regs.write(iva_reg(iro), iva);
            }
            self.regs.write(iotlb_reg(iro), iotlb);
            let r = wait::bit(
                hal,
                Wait::IotlbInvalidation,
                &self.regs,
                iotlb_reg(iro),
                Iotlb::IVT,
                false,
                bound,
            )
            .await;
            match r {
                Ok(done) if done.get(Iotlb::IAIG) == 0 => {
                    // linux: __iommu_flush_iotlb(): pr_err("Flush IOTLB failed"), and carries on.
                    log!(hal, Error, "Flush IOTLB failed ({:#x})", done.0);
                }
                Ok(_) => {}
                Err(w) => return Err(self.fail(hal, w.into())),
            }
        }
        Ok(())
    }

    /// Apply `flush` with queued invalidation on: the write-buffer flush by
    /// register (it has no descriptor), the rest through `queue`
    /// ([`InvQueue::invalidate`]).
    pub async fn invalidate_queued<H, M2, D>(
        &mut self,
        hal: &H,
        queue: &mut InvQueue<M2, D>,
        flush: Flush,
    ) -> Result<()>
    where
        H: Sleep + Barrier + Diag + ?Sized,
        M2: Mmio,
        D: DmaBuffer,
    {
        if flush.write_buffer {
            self.flush_write_buffer(hal).await?;
        }
        let rest = Flush {
            write_buffer: false,
            ..flush
        };
        if rest.is_none() {
            return Ok(());
        }
        queue.invalidate(hal, rest).await
    }

    // ------------------------------------------------------------------
    // Fault event
    // ------------------------------------------------------------------

    /// Program the fault event interrupt message (Linux `dmar_msi_write()`).
    pub fn set_fault_msi(&self, msg: MsiMsg) {
        self.regs.write(DMAR_FEDATA_REG, msg.data);
        self.regs.write(DMAR_FEADDR_REG, msg.address as u32);
        self.regs
            .write(DMAR_FEUADDR_REG, (msg.address >> 32) as u32);
    }
    /// Mask the fault event interrupt (`dmar_msi_mask()`: `FECTL.IM`).
    pub fn mask_fault_irq(&self) {
        self.regs.write(DMAR_FECTL_REG, Fectl(0).with(Fectl::IM, 1));
    }
    /// Unmask the fault event interrupt (`dmar_msi_unmask()`).
    pub fn unmask_fault_irq(&self) {
        self.regs.write(DMAR_FECTL_REG, Fectl(0));
    }

    fn fault_reader(&self) -> IrqHandle<&M> {
        IrqHandle {
            regs: &self.regs,
            fro: self.caps.fault_reg_offset(),
            nfr: self.caps.num_fault_regs(),
        }
    }

    /// Read and clear pending faults now, from the control context (the
    /// same as an [`IrqHandle`]'s [`take_irq`](IrqHandle::take_irq), for a
    /// caller that polls).
    pub fn take_faults(&self) -> Irq {
        self.fault_reader().take_irq()
    }

    /// A handle for the fault interrupt: the register handle plus where the
    /// fault records are. Lives in the IRQ context.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
            fro: self.caps.fault_reg_offset(),
            nfr: self.caps.num_fault_regs(),
        }
    }
}

/// How many fault records one [`Irq`] carries; more are cleared and
/// counted in [`Irq::dropped`] (Linux rate-limits its printing the same
/// way and clears them regardless).
pub const IRQ_FAULTS: usize = 8;

/// The fault interrupt's register handle (`Clone`, no `hal`).
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    fro: usize,
    nfr: u16,
}

/// What one fault interrupt found: `FSTS` as read, and the primary fault
/// records it cleared, oldest first.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// `FSTS` before acknowledging.
    pub status: Fsts,
    records: [Option<FaultRecord>; IRQ_FAULTS],
    /// Records cleared beyond [`IRQ_FAULTS`].
    pub dropped: u16,
}

impl Irq {
    /// The fault records read, oldest first.
    pub fn faults(&self) -> impl Iterator<Item = &FaultRecord> {
        self.records.iter().flatten()
    }
    /// Did `FSTS` read all ones (the unit is gone)?
    #[must_use]
    pub fn is_gone(&self) -> bool {
        self.status.is_gone()
    }
    /// Is an invalidation queue error, time-out or completion error
    /// pending? The [`InvQueue`] that owns the submission deals with it.
    #[must_use]
    pub fn queue_error(&self) -> bool {
        !self.is_gone()
            && (self.status.is_set(Fsts::IQE)
                || self.status.is_set(Fsts::ITE)
                || self.status.is_set(Fsts::ICE))
    }
}

impl<M: Mmio> IrqHandle<M> {
    /// Linux `dmar_fault()`: read `FSTS`; if a primary fault is pending,
    /// read and clear each fault recording register from `FSTS.FRI` on
    /// (wrapping, at most `CAP.NFR + 1` of them) until one has `F` clear,
    /// then acknowledge `PFO | PPF | PRO`. Queue errors in `FSTS` are left
    /// for the queue.
    pub fn take_irq(&self) -> Irq {
        let status: Fsts = self.regs.read(DMAR_FSTS_REG);
        let mut irq = Irq {
            status,
            records: [None; IRQ_FAULTS],
            dropped: 0,
        };
        if status.is_gone() || !status.is_set(Fsts::PPF) {
            return irq;
        }
        let nfr = usize::from(self.nfr);
        let mut index = status.get(Fsts::FRI) as usize % nfr.max(1);
        let mut n = 0usize;
        for _ in 0..nfr {
            let top: u32 = self.regs.read(frcd_reg(self.fro, index, 3));
            if top & DMA_FRCD_F == 0 || top == u32::MAX {
                break;
            }
            let dwords = [
                self.regs.read(frcd_reg(self.fro, index, 0)),
                self.regs.read(frcd_reg(self.fro, index, 1)),
                self.regs.read(frcd_reg(self.fro, index, 2)),
                top,
            ];
            // linux: "clear the fault": write F (write 1 to clear).
            self.regs.write(frcd_reg(self.fro, index, 3), DMA_FRCD_F);
            if let Some(rec) = FaultRecord::decode(dwords) {
                if n < IRQ_FAULTS {
                    irq.records[n] = Some(rec);
                    n += 1;
                } else {
                    irq.dropped = irq.dropped.saturating_add(1);
                }
            }
            index += 1;
            if index >= nfr {
                index = 0;
            }
        }
        self.regs.write(
            DMAR_FSTS_REG,
            Fsts(0)
                .with(Fsts::PFO, 1)
                .with(Fsts::PPF, 1)
                .with(Fsts::PRO, 1),
        );
        irq
    }
}
