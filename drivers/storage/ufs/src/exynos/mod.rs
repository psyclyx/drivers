//! Samsung Exynos embedded UFSHCI with the GS UniPro 1.8 controller.
//!
//! Provide four independent mappings. Use the standard UFSHCI region
//! for the controller and both DMA lists. The other three form
//! [`Windows`]. The task list needs a second handle to the vendor HCI
//! region for per-task nexus selection. Attach with
//! [`Controller::new_exynos`] and start with [`Controller::bring_up`].
//!
//! linux: `drivers/ufs/ufs-exynos.c` in the GS kernel modules,
//! `ufs-vs-regs.h`, `zuma/ufs-cal-if.c` and `zuma/ufs-cal.h`.

use crate::platform::{Host, Limits, Platform, Sealed, read, update};
use crate::wire::{desc::ref_clk, uic::PaLayerAttr};
use crate::{
    Board, Controller, DevQuirks, Fault, LinkState, Quirks, Result, State, Unsupported, Wait,
};
use core::time::Duration;
use hw::{
    Bound, Fence, Field, Hal, Mmio, Reg,
    time::{ms, us},
    wait,
};

pub mod fmp;
mod iocc;
pub use iocc::Iocc;
pub mod maintenance;
pub mod phy;
pub mod regs;
use phy::{Phase, Timings};
use regs as r;

pub use crate::platform::Resources;

/// Vendor apertures. Each origin is independent of UFSHCI.
pub struct Windows<V> {
    /// Host vendor registers.
    pub hci: V,
    /// Direct UniPro and banked PCS registers.
    pub unipro: V,
    /// Analogue M-PHY block.
    pub pma: V,
}

/// M-PHY clock strap in the embedded calibration table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reference {
    /// 26 MHz.
    Mhz26,
    /// 38.4 MHz.
    Mhz38_4,
}

impl Reference {
    const fn pcs(self) -> u32 {
        match self {
            Self::Mhz26 => 0x12,
            Self::Mhz38_4 => 0x22,
        }
    }
    const fn device(self) -> u32 {
        match self {
            Self::Mhz26 => ref_clk::MHZ_26,
            Self::Mhz38_4 => ref_clk::MHZ_38_4,
        }
    }
}

/// Variant properties outside the UFSHCI capability register.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DescriptorMode {
    /// Standard 16-byte PRDT entries.
    Standard,
    /// 128-byte FMP PRDT with external keyslots. Requires the provider
    /// to set up and verify the KDN and restore provisioned keys.
    Kdn,
}

/// Platform calls. The provider owns any PMU, system controller and
/// secure-service handles. A failed power or coherence operation must
/// leave that resource unchanged. [fmp::Provider] supplies KDN handling
/// and blocks startup on any secure configuration failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// Enable (true) or clear the PHY isolation bypass.
    PhyPower(bool),
    /// Program the host's I/O coherence setting. [`Iocc`] performs
    /// this update on a caller-supplied system register.
    Coherent(bool),
    /// Select KDN with PRDT-based IVs, configure the FMP and SMU and
    /// validate the control monitor. Runs once per power cycle.
    ConfigureKdn,
    /// Restore caller-provisioned slots after HCE, before I/O.
    RestoreSlots,
}

/// Host reset and M-PHY timing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Both HCI_SW_RST bits must clear.
    pub reset: Bound,
    /// Minimum device reset pulse.
    pub device_reset: Duration,
    /// Time before the first CAL_DONE sample of a lane.
    pub settle: Duration,
    /// Per-lane calibration bound after settling.
    pub calibration: Bound,
    /// M-PHY recovery before enabling the receivers on Hibern8 exit.
    pub wake: Duration,
}

impl Timeouts {
    /// linux: `exynos_ufs_init_host()`, `exynos_ufs_dev_hw_reset()`,
    /// `ufs30_cal_done_wait()` and `pre_h8_exit[]`. The 1 ms host
    /// reset deadline is sampled every 1 µs.
    pub const LINUX: Self = Self {
        reset: Bound::new(ms(1), us(1)),
        device_reset: us(5),
        settle: us(40),
        calibration: Bound::new(us(99 * 40), us(40)),
        wake: us(10),
    };
}

/// Clocks, wiring and the hardware properties which cannot be probed.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Common UFS policy. This integration uses the legacy doorbell.
    pub host: crate::Config,
    /// UniPro MCLK rate in Hz.
    pub mclk: u32,
    /// Frequency driving M-PHY calibration.
    pub reference: Reference,
    /// Change bRefClkFreq to the reference frequency before HS.
    pub program_reference: bool,
    /// Platform constraints, up to two lanes and HS-G4.
    pub limits: Limits,
    /// Implements standard PRDT units, request clears, OCS and IA reset.
    pub fixed_prdt: bool,
    /// Request I/O coherence in the system controller.
    pub coherent: bool,
    /// Format the caller will arrange for the DMA engine.
    pub descriptor: DescriptorMode,
    /// Additional reset and calibration waits.
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux embedded host defaults. The caller selects the measured
    /// clocks, link limits and request-list revision.
    pub const fn embedded(
        mclk: u32,
        reference: Reference,
        limits: Limits,
        fixed_prdt: bool,
    ) -> Self {
        let mut host = crate::Config::for_board(Board {
            name: "exynos-ufs",
            ..Board::GENERIC
        });
        host.use_mcq = false;
        Self {
            host,
            mclk,
            reference,
            limits,
            fixed_prdt,
            program_reference: false,
            coherent: false,
            descriptor: DescriptorMode::Standard,
            timeouts: Timeouts::LINUX,
        }
    }

    /// linux: `exynos_ufs_set_features()`, `pixel_ufs_crypto_init_hw_keys_mode()`.
    fn quirks(self) -> Quirks {
        let mut q = self.host.quirks
            | Quirks::EXYNOS
            | Quirks::BROKEN_AUTO_HIBERN8
            | Quirks::SKIP_MANUAL_WB_FLUSH_CTRL
            | Quirks::SKIP_DEF_UNIPRO_TIMEOUT_SETTING;
        if !self.fixed_prdt {
            q = q
                | Quirks::PRDT_BYTE_GRAN
                | Quirks::SKIP_RESET_INTR_AGGR
                | Quirks::BROKEN_REQ_LIST_CLR
                | Quirks::BROKEN_OCS_FATAL_ERROR;
        }
        if self.descriptor == DescriptorMode::Kdn {
            q = q | Quirks::CUSTOM_CRYPTO_PROFILE | Quirks::BROKEN_CRYPTO_ENABLE | Quirks::FMP_PRDT;
        }
        q
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Supply {
    Isolated,
    Powered,
    Configured,
}

/// State owned by the control task. The I/O path only needs the immutable
/// quirks and a separate handle to the task nexus register.
pub struct Exynos<V, R> {
    windows: Windows<V>,
    resources: crate::platform::Effects<Action, R>,
    timings: Timings,
    timeouts: Timeouts,
    reference: Reference,
    program_reference: bool,
    limits: Limits,
    coherent: bool,
    supply: Supply,
    kdn: bool,
    available: u8,
    connected: u8,
    gear: u8,
}

impl<V, R> Exynos<V, R> {
    /// Vendor mappings.
    pub const fn windows(&self) -> &Windows<V> {
        &self.windows
    }
    /// Clock-derived timing fields.
    pub const fn timings(&self) -> Timings {
        self.timings
    }
    /// Number of physical lanes read after HCE, zero before detection.
    pub const fn available(&self) -> u8 {
        self.available
    }
    /// Number of connected lanes read at link startup.
    pub const fn connected(&self) -> u8 {
        self.connected
    }
    /// A dropped provider operation awaiting repair.
    pub const fn pending_resource(&self) -> Option<Action> {
        self.resources.pending
    }
    /// Return the mappings and provider after shutdown.
    pub fn into_parts(self) -> (Windows<V>, R) {
        (self.windows, self.resources.provider)
    }
}

impl<M: Mmio> Controller<M> {
    /// Attach an embedded Exynos UFS host. The caller has enabled both
    /// input clocks and host supplies. Vendor mappings are first used
    /// by [`Controller::enable`].
    pub fn new_exynos<V: Mmio, R: Resources<Action>>(
        mmio: M,
        windows: Windows<V>,
        resources: R,
        cfg: Config,
    ) -> Result<Controller<M, Exynos<V, R>>> {
        if cfg.descriptor != DescriptorMode::Kdn && cfg.host.quirks.contains(Quirks::FMP_PRDT) {
            return Err(crate::Invalid::DescriptorMode.into());
        }
        cfg.limits.validate(4)?;
        let mut host = cfg.host;
        host.quirks = cfg.quirks();
        host.use_mcq = false;
        // A two-lane controller may have only one connected lane.
        host.lanes_per_direction = 0;
        let platform = Exynos {
            windows,
            resources: crate::platform::Effects::new(resources),
            timings: Timings::for_mclk(cfg.mclk)?,
            timeouts: cfg.timeouts,
            reference: cfg.reference,
            program_reference: cfg.program_reference,
            limits: cfg.limits,
            coherent: cfg.coherent,
            supply: Supply::Isolated,
            kdn: cfg.descriptor == DescriptorMode::Kdn,
            available: 0,
            connected: 0,
            gear: cfg.limits.hs_gear,
        };
        Controller::attach(mmio, &host, platform, None)
    }
}

impl<V, R> Sealed for Exynos<V, R> {}
impl<V, R> Host for Exynos<V, R> {
    fn limits(&self) -> Option<Limits> {
        Some(Limits {
            hs_gear: self.limits.hs_gear.min(self.gear),
            lanes: self.limits.lanes.min(self.connected),
            ..self.limits
        })
    }
    fn reference(&self) -> Option<u32> {
        self.program_reference.then(|| self.reference.device())
    }
    fn fixups(&self, _: u16, _: &[u8], q: DevQuirks) -> DevQuirks {
        // linux: __fixup_dev_quirks().
        q.without(DevQuirks::RECOVERY_FROM_DL_NAC_ERRORS)
    }
}

impl<V: Mmio, R> Exynos<V, R> {
    fn lane_count(&self, rx: Reg<u32>, tx: Reg<u32>) -> Result<u8> {
        let rx = read(&self.windows.unipro, rx)?;
        let tx = read(&self.windows.unipro, tx)?;
        if rx != tx || !(1..=2).contains(&rx) {
            return Err(Unsupported::Lanes { rx, tx }.into());
        }
        Ok(rx as u8)
    }

    fn debug_mode(&self) {
        // Keep PHY context across a link-startup failure and select
        // UniPro 1.8 behavior. linux: exynos_ufs_config_host().
        self.windows
            .unipro
            .write(r::UNIP_PA_DBG_OPTION_SUITE_1, 0x9091_3c1c);
        self.windows
            .unipro
            .write(r::UNIP_PA_DBG_OPTION_SUITE_2, 0xe01c_115f);
    }

    async fn reset<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        // linux: exynos_ufs_init_host(), exynos_ufs_config_host().
        self.available = 0;
        self.connected = 0;
        let m = &self.windows.hci;
        m.write(r::HCI_SW_RST, 3);
        wait::field(
            h,
            Wait::HostReset,
            m,
            r::HCI_SW_RST,
            Field::range(0, 1),
            0,
            self.timeouts.reset,
        )
        .await?;
        update(m, r::HCI_FORCE_HCS, r::HCI_CORECLK_STOP_EN, 0)?;
        update(m, r::HCI_UFSHCI_V2P1_CTRL, 1 << 16, 1 << 16)?;
        m.write(r::HCI_1US_TO_CNT_VAL, self.timings.cycles_us);
        m.write(r::HCI_DATA_REORDER, 0xa);
        m.write(r::HCI_TXPRDT_ENTRY_SIZE, (1 << 31) | 0xc);
        m.write(r::HCI_RXPRDT_ENTRY_SIZE, 12);
        // Linux switches the corresponding bit on each submission.
        // TransferList always reserves 0 for management and 1.. for SCSI.
        m.write(r::HCI_UTRL_NEXUS_TYPE, !1);
        m.write(r::HCI_UTMRL_NEXUS_TYPE, u32::MAX);
        m.write(r::HCI_AXIDMA_RWDATA_BURST_LEN, (1 << 31) | (3 << 27) | 3);
        update(m, r::HCI_IOP_ACG_DISABLE, 1, 0)?;
        self.debug_mode();
        h.fence(Fence::Full);
        // linux: exynos_ufs_dev_hw_reset().
        update(m, r::HCI_GPIO_OUT, 1, 0)?;
        wait::delay(h, self.timeouts.device_reset).await;
        update(m, r::HCI_GPIO_OUT, 1, 1)?;
        h.fence(Fence::Full);
        Ok(())
    }

    fn gate<H: hw::Barrier + ?Sized>(&self, h: &H, gated: bool) -> Result<()> {
        update(
            &self.windows.hci,
            r::HCI_CLKSTOP_CTRL,
            r::CLK_STOP_ALL,
            if gated { r::CLK_STOP_ALL } else { 0 },
        )?;
        h.fence(Fence::Full);
        Ok(())
    }
}

impl<V: Mmio, R: Resources<Action>> Exynos<V, R> {
    async fn external(&mut self) -> Result<()> {
        // linux: exynos_ufs_config_externals().
        if self.supply == Supply::Isolated {
            self.resources.apply(Action::PhyPower(true)).await?;
            self.supply = Supply::Powered;
        }
        if self.supply == Supply::Powered {
            self.resources
                .apply(Action::Coherent(self.coherent))
                .await?;
            if self.kdn {
                self.resources.apply(Action::ConfigureKdn).await?;
            }
            self.supply = Supply::Configured;
        }
        Ok(())
    }
    async fn isolate(&mut self) -> Result<()> {
        if self.supply != Supply::Isolated {
            self.resources.apply(Action::PhyPower(false)).await?;
            self.supply = Supply::Isolated;
        }
        Ok(())
    }
}

impl<V: Mmio, R: Resources<Action>, H: Hal + ?Sized> Platform<H> for Exynos<V, R> {
    async fn recover_resources(&mut self, _h: &H) -> Result<()> {
        self.resources.recover().await
    }
    async fn prepare<M: Mmio>(c: &mut Controller<M, Self>, h: &H) -> Result<()> {
        let e = &mut c.platform;
        if let Err(err) = e.external().await {
            if e.resources.pending.is_none() {
                hw::ignore(h, Wait::ClockCleanup, e.isolate().await);
            }
            return Err(err);
        }
        e.reset(h).await
    }

    async fn enabled<M: Mmio>(c: &mut Controller<M, Self>, h: &H) -> Result<()> {
        let e = &mut c.platform;
        let all = r::CLK_STOP_CTRL_EN_ALL;
        update(&e.windows.hci, r::HCI_FORCE_HCS, all, all)?;
        e.gate(h, false)?;
        e.available = e.lane_count(r::UNIP_PA_AVAILRXDATALENS, r::UNIP_PA_AVAILTXDATALENS)?;
        if e.kdn {
            e.resources.apply(Action::RestoreSlots).await?;
        }
        Ok(())
    }

    async fn train<M: Mmio>(c: &mut Controller<M, Self>, h: &H) -> Result<()> {
        // linux: exynos_ufs_link_startup_notify(), DFES_DEF_*_ERRS.
        let e = &c.platform;
        let m = &e.windows.hci;
        m.write(r::HCI_ERROR_EN_DL_LAYER, (1 << 31) | 0x2020);
        m.write(r::HCI_ERROR_EN_N_LAYER, (1 << 31) | 7);
        m.write(r::HCI_ERROR_EN_T_LAYER, (1 << 31) | 0x17);
        e.debug_mode();
        e.calibrate(h, Phase::Train).await
    }

    async fn linked<M: Mmio>(c: &mut Controller<M, Self>, h: &H) -> Result<()> {
        let e = &mut c.platform;
        let count = e.lane_count(
            r::UNIP_PA_CONNECTEDRXDATALANES,
            r::UNIP_PA_CONNECTEDTXDATALANES,
        )?;
        if count > e.available {
            return Err(Fault::LinkBroken.into());
        }
        e.connected = count;
        let gear = read(&e.windows.unipro, r::UNIP_PA_MAXRXHSGEAR)?;
        if !(1..=4).contains(&gear) {
            return Err(Unsupported::Gear.into());
        }
        e.gear = gear as u8;
        e.calibrate(h, Phase::Linked).await
    }

    async fn tune<M: Mmio>(c: &mut Controller<M, Self>, h: &H) -> Result<()> {
        c.tune_activation(h).await?;
        // linux: __apply_dev_quirks().
        if c.dev_quirks().contains(DevQuirks::HOST_PA_TACTIVATE) {
            let u = &c.platform.windows.unipro;
            let old = read(u, r::UNIP_PA_HIBERN8TIME)?;
            let value = old
                .checked_add(1)
                .filter(|n| *n <= 0xff)
                .ok_or(Fault::Timing)?;
            u.write(r::UNIP_PA_HIBERN8TIME, value);
            h.fence(Fence::Full);
        }
        Ok(())
    }

    async fn prepare_mode<M: Mmio>(
        c: &mut Controller<M, Self>,
        h: &H,
        mode: PaLayerAttr,
    ) -> Result<()> {
        c.platform
            .calibrate(
                h,
                Phase::Change {
                    hs: mode.any_fast(),
                },
            )
            .await
    }
    async fn finish_mode<M: Mmio>(
        c: &mut Controller<M, Self>,
        h: &H,
        mode: PaLayerAttr,
    ) -> Result<()> {
        c.platform
            .calibrate(
                h,
                Phase::Changed {
                    lanes: mode.lane_rx as u8,
                },
            )
            .await
    }
    async fn sleep<M: Mmio>(c: &mut Controller<M, Self>, h: &H) -> Result<()> {
        c.platform.calibrate(h, Phase::Sleep).await?;
        c.platform.gate(h, true)
    }
    async fn wake<M: Mmio>(c: &mut Controller<M, Self>, h: &H) -> Result<()> {
        c.platform.gate(h, false)?;
        c.platform.calibrate(h, Phase::Wake).await
    }
}

impl<M: Mmio, V: Mmio, R: Resources<Action>> Controller<M, Exynos<V, R>> {
    /// Power down a drained host. The caller blocks submissions, then
    /// releases the input clocks and supplies on success. A later
    /// [`Controller::bring_up`] repeats calibration after power returns.
    pub async fn power_off<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.recover_resources(h).await?;
        self.idle_lists()?;
        if self.link() == LinkState::Active {
            self.hibern8_enter(h).await?;
        }
        self.stop(h).await?;
        update(&self.platform.windows.hci, r::HCI_GPIO_OUT, 1, 0)?;
        h.fence(Fence::Full);
        self.platform.isolate().await?;
        self.enter(h, State::Reset);
        Ok(())
    }
}

/// Classify an individual task (set bit), a task set or a logical-unit
/// reset (clear bit). Unknown functions and invalid slots change nothing.
/// linux: `exynos_ufs_set_nexus_t_task_mgmt()`.
#[inline]
#[must_use]
pub const fn task_nexus(old: u32, slot: u8, function: u8) -> u32 {
    use crate::wire::upiu::tm_function as tm;
    if slot >= 8 {
        return old;
    }
    let bit = 1u32 << slot;
    match function {
        tm::ABORT_TASK | tm::QUERY_TASK => old | bit,
        tm::ABORT_TASK_SET | tm::CLEAR_TASK_SET | tm::LOGICAL_RESET | tm::QUERY_TASK_SET => {
            old & !bit
        }
        _ => old,
    }
}

impl<V: Mmio, R: Resources<Action>, H: Hal + ?Sized> crate::pm::Embedded<H> for Exynos<V, R> {
    // The ordinary Hibern8 notifications already stop and restore PMA clocks.
    async fn shutdown<M: Mmio>(c: &mut Controller<M, Self>, h: &H) -> Result<()> {
        c.power_off(h).await
    }
}
