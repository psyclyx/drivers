//! Power, bring-up, halt. Each public step is one rung of a ladder and ends
//! in something the hardware or its firmware said.
use crate::chip::{Pipe, SECURE_BASE, SECURE_SIZE, TRAP_BASE, Ubwc};
use crate::config::Config;
use crate::fault::{Block, Capture, Position, Progress, SmmuFault};
use crate::gmu::{Gmu, Tcm};
use crate::hfi::{self, Ack, Incoming, Message, Queues, id};
use crate::irq::{
    AO_TAKEN, Awake, GMU_TAKEN, IrqHandle, SCHEDULED_GMU_TAKEN, SCHEDULED_TAKEN, TAKEN, aperture,
};
use crate::queue::{Doorbell, Queue, RB_CNTL, Table};
use crate::regs::{
    self, AoIntr, CpGlobalInt, CpPipeInt, CxBusyStatus, FenceStatus, FwInitResult, GbifHalt,
    HangIntCntl, HostIntr, P2sStatus, ProtectCntl, RbbmInt0, ReinitDone, RscStatus0, RsccControl,
    SqeCntl, SwFuse, TcsStatus,
};
use crate::rings::{Rings, Switch};
use crate::rpmh::Tables;
use crate::sched::{Bell, Context, Provider, Scheduler};
use crate::{Error, Fault, Invalid, Result, Wait, pm4};
use core::future::Future;
use gpu::Point;
use hw::{Diag, DmaBuffer, Fence, Hal, Mmio, Reg, Sleep, lifecycle, wait};

/// Where the GPU is in its life. A step that fails or is cancelled leaves
/// [`Unsettled`](Self::Unsettled).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// CX is off, or on with nothing done yet.
    Asleep,
    /// The slices are known and the resource controller is awake.
    Prepared,
    /// The GMU's firmware is in place.
    Loaded,
    /// It runs and has taken the message queues.
    Listening,
    /// It has the power tables and controls the core.
    Managed,
    /// The core has power and is held on.
    Awake,
    /// Static registers are set.
    Configured,
    /// The microcode runs.
    Booted,
    /// It has left secure mode.
    Open,
    /// Submissions run. The core comes and goes as the GMU likes.
    Running,
    /// Idle for good.
    Quiet,
    /// The core was stopped wherever it was.
    Aborted,
    /// The GMU is in reset and nothing reaches memory any more.
    Suspended,
    /// The caller cuts the rest.
    Off,
    /// A step is in progress or did not end well.
    Unsettled,
}

hw::staged! {
    State {
        Asleep => Attached,
        Prepared => Handoff,
        Loaded => Reset,
        Listening => Reset,
        Managed => Reset,
        Awake => Reset,
        Configured => Configured,
        Booted => Configured,
        Open => Configured,
        Running => Running,
        Quiet => Stopped,
        Aborted => Failed,
        Suspended => Stopped,
        Off => Stopped,
        Unsettled => Failed,
    }
}

/// The caller's statement that no page fault holds a transaction: it has
/// called the SMMU driver's `terminate_stall` (or uses no stalling). A held
/// transaction would keep the bus from draining.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StallsTerminated;

mod sealed {
    pub trait Sealed {}
}

/// What the controller has to stop when it stops: a [`Queue`] or a
/// [`Scheduler`].
pub trait Work: sealed::Sealed {
    /// Something has not ended, or a context is still closing.
    #[doc(hidden)]
    fn is_busy(&self) -> bool;
    /// Take no more.
    #[doc(hidden)]
    fn quiesce(&mut self);
    /// The power has gone.
    #[doc(hidden)]
    fn unplug(&mut self);
}

impl<D, const N: usize, const S: usize> sealed::Sealed for Queue<D, N, S> {}
impl<D: DmaBuffer, const N: usize, const S: usize> Work for Queue<D, N, S> {
    fn is_busy(&self) -> bool {
        self.outstanding() > 0
    }
    fn quiesce(&mut self) {
        self.live = false;
    }
    fn unplug(&mut self) {
        Self::unplug(self);
    }
}

impl<D, const R: usize, const N: usize, const S: usize> sealed::Sealed for Rings<D, R, N, S> {}
impl<D: DmaBuffer, const R: usize, const N: usize, const S: usize> Work for Rings<D, R, N, S> {
    fn is_busy(&self) -> bool {
        self.outstanding() > 0 || self.is_changing()
    }
    fn quiesce(&mut self) {
        self.set_live(false);
    }
    fn unplug(&mut self) {
        Self::unplug(self);
    }
}

impl<D, const C: usize, const N: usize, const S: usize> sealed::Sealed for Scheduler<D, C, N, S> {}
impl<D: DmaBuffer, const C: usize, const N: usize, const S: usize> Work for Scheduler<D, C, N, S> {
    fn is_busy(&self) -> bool {
        self.outstanding() > 0 || self.is_closing()
    }
    fn quiesce(&mut self) {
        self.live = false;
    }
    fn unplug(&mut self) {
        self.power_lost();
    }
}

/// What [`Controller::suspend`] found of the core's power.
///
/// If [`is_on`](Self::is_on), whoever owns the GX power switch turns it off
/// (`kgsl_pwrctrl_enable_gx_gdsc()`, `kgsl_pwrctrl_disable_gx_gdsc()`): the
/// GMU no longer can. Then pass this on to [`Controller::sleep`].
#[derive(Debug, PartialEq, Eq)]
#[must_use = "have the owner of the GX switch turn it off, then call sleep"]
pub struct CorePower {
    on: bool,
}

impl CorePower {
    /// Does the switch have to be turned off?
    #[must_use]
    pub const fn is_on(&self) -> bool {
        self.on
    }
}

/// How to leave secure mode. The platform decides; one is not a fallback
/// for the other.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SecureExit {
    /// The signed zap image is loaded and will clean up when asked.
    ZapLoaded,
    /// There is no zap image, and the register is open to the host.
    TrustRegister,
}

/// The rest of the system said no.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Refused;

/// What [`Controller::start`] needs of the rest of the system, at the point
/// in the ladder where it needs it.
pub trait Platform {
    /// Have the secure world set its registers of the limiters
    /// (`kgsl_scm_gpu_init_regs()`), with [`LIMITS_ALWAYS`] and its
    /// neighbours. `Ok(false)` if the firmware does not have the call: the
    /// limiters then stay off. Once per power-up.
    fn init_registers(
        &mut self,
        what: u32,
    ) -> impl Future<Output = core::result::Result<bool, Refused>>;

    /// The system counter, 19.2 MHz, now.
    fn ticks(&mut self) -> u64;

    /// Hold the lowest memory bandwidth, so that the GMU can start before
    /// it votes by itself (`gen8_gmu_first_boot()`).
    fn vote_memory(&mut self) -> impl Future<Output = core::result::Result<(), Refused>>;

    /// Let the command processor write the streams' context bank
    /// (`kgsl_set_smmu_aperture()`). Try twice if the call says busy. Once
    /// per power-up.
    fn open_aperture(&mut self) -> impl Future<Output = core::result::Result<(), Refused>>;

    /// Load, authenticate and start the zap image, PAS id [`ZAP_PAS`]. The
    /// image stays resident, so once per boot of the phone is enough.
    /// Called only after the microcode runs.
    fn load_zap(&mut self) -> impl Future<Output = core::result::Result<SecureExit, Refused>>;
}

/// `GPU_ALWAYS_EN_REQ`.
pub const LIMITS_ALWAYS: u32 = 1 << 0;
/// `GPU_BCL_EN_REQ`.
pub const LIMITS_BATTERY: u32 = 1 << 1;
/// `GPU_CLX_EN_REQ`.
pub const LIMITS_CURRENT: u32 = 1 << 2;
/// `GPU_TSENSE_EN_REQ`.
pub const LIMITS_TEMPERATURE: u32 = 1 << 3;
/// Peripheral id of the zap image (`GPU_PAS_ID`).
pub const ZAP_PAS: u32 = 13;

/// What the first fence stores. Any value but 0.
const PROBE: u32 = 0x0840_0001;
/// `gmu_core_oob_type_mask`: ask for the core, its answer, and let go
/// (`gen8_gmu_oob_set()`, `gen8_gmu_oob_clear()`, `oob_gpu`).
const HOLD: u32 = 1 << 30;
const HELD: HostIntr = HostIntr(1 << 31);
const RELEASE: u32 = 1 << 31;

/// An operating point: indices into [`Power`](crate::rpmh::Power).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Level {
    /// Of the core.
    pub core: u8,
    /// Of memory. Not 0, which is off.
    pub memory: u8,
}

/// The four register windows, from the GPU's base.
#[derive(Debug, Clone)]
pub struct Windows<M> {
    /// [`regs::CORE_LEN`] bytes from the start.
    pub core: M,
    /// [`regs::GMU_LEN`] bytes from [`regs::GMU_BASE`].
    pub gmu: M,
    /// [`regs::MISC_LEN`] bytes from [`regs::MISC_BASE`].
    pub misc: M,
    /// [`regs::RSCC_LEN`] bytes from [`regs::RSCC_BASE`].
    pub rscc: M,
}

/// The GPU's registers.
#[derive(Debug)]
pub struct Controller<M> {
    io: Windows<M>,
    cfg: Config,
    state: State,
    /// Slices this part has, one bit each.
    slices: u32,
    /// The resource controller was put to sleep.
    slept: bool,
    /// The GMU has run since the last time it was.
    ran: bool,
    /// The secure world has done its half of the limiters.
    limits: bool,
    /// The GMU votes for average bandwidth. Asked once.
    averages: Option<bool>,
    /// The firmware schedules the work.
    scheduled: bool,
    /// Where the firmware's log goes on.
    log_index: u32,
    level: Level,
}

/// Registers that have lost power, or a device that is gone, read as ones.
/// None of the registers read through this can hold that value.
const fn present(v: u32) -> Result<u32> {
    if v == u32::MAX {
        Err(Error::Gone)
    } else {
        Ok(v)
    }
}

impl<M: Mmio> Controller<M> {
    /// Touches nothing. `level` is where the GPU starts and what the GMU is
    /// told to come back to.
    pub const fn new(io: Windows<M>, cfg: Config, level: Level) -> Self {
        Self {
            io,
            cfg,
            state: State::Asleep,
            slices: 0,
            slept: false,
            ran: false,
            limits: false,
            averages: None,
            scheduled: false,
            log_index: 0,
            level,
        }
    }

    /// Give the register windows back.
    pub fn into_parts(self) -> Windows<M> {
        self.io
    }

    /// Where it is in its life.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }

    /// The slices this part has, one bit each. 0 before
    /// [`prepare`](Self::prepare). User space has to know how many.
    #[must_use]
    pub const fn slices(&self) -> u32 {
        self.slices
    }

    /// For the interrupt handlers.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            core: self.io.core.clone(),
            gmu: self.io.gmu.clone(),
            misc: self.io.misc.clone(),
            causes: TAKEN,
            host: GMU_TAKEN,
        }
    }

    /// The same for a [`Scheduler`]. The firmware takes most causes of the
    /// core for itself, and its own interrupt also says that work has ended.
    #[must_use]
    pub fn scheduler_irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            causes: SCHEDULED_TAKEN,
            host: SCHEDULED_GMU_TAKEN,
            ..self.irq_handle()
        }
    }

    /// For the context that submits to a [`Scheduler`].
    #[must_use]
    pub fn bell(&self) -> Bell<M>
    where
        M: Clone,
    {
        Bell {
            gmu: self.io.gmu.clone(),
        }
    }

    /// For the context that submits.
    #[must_use]
    pub fn doorbell(&self) -> Doorbell<M>
    where
        M: Clone,
    {
        Doorbell {
            core: self.io.core.clone(),
            gmu: self.io.gmu.clone(),
            bound: self.cfg.timeouts.doorbell,
        }
    }

    /// For the context that submits to [`Rings`].
    #[must_use]
    pub fn switch(&self) -> Switch<M>
    where
        M: Clone,
    {
        Switch {
            bell: self.doorbell(),
            awake: self.cfg.timeouts.gmu,
        }
    }

    /// Start a step that is allowed in `from`. Until it succeeds the state
    /// is unsettled, however it ends.
    fn begin<H: Diag + ?Sized>(&mut self, hal: &H, from: State) -> Result<()> {
        if self.state != from {
            return Err(Invalid::State.into());
        }
        lifecycle::enter(hal, &mut self.state, State::Unsettled);
        Ok(())
    }

    fn enter<H: Diag + ?Sized>(&mut self, hal: &H, state: State) {
        lifecycle::enter(hal, &mut self.state, state);
    }

    const fn powered(&self) -> Result<()> {
        match self.state {
            State::Asleep | State::Off => Err(Error::Invalid(Invalid::Asleep)),
            _ => Ok(()),
        }
    }

    // ---- the ladder ------------------------------------------------------

    /// All rungs. The caller has turned on CX and the clocks, and has
    /// started the SMMU with [`Gmu::mappings`] in the GMU's context bank and
    /// `kernel` in the streams'.
    pub async fn start<H, D, E, P, const R: usize, const N: usize, const S: usize>(
        &mut self,
        hal: &H,
        gmu: &mut Gmu<'_, D, R>,
        queue: &mut Queue<E, N, S>,
        kernel: Table,
        platform: &mut P,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        E: DmaBuffer,
        P: Platform,
        M: Clone,
    {
        self.climb(hal, gmu, platform).await?;
        self.boot(hal, queue, kernel).await?;
        let exit = platform.load_zap().await.map_err(|_| Fault::Zap)?;
        self.leave_secure(hal, queue, exit).await?;
        self.first_fence(hal, queue).await
    }

    /// All rungs for [`Rings`], as [`start`](Self::start) for a [`Queue`].
    /// Every space has to map [`Rings::globals`].
    pub async fn start_rings<
        H,
        D,
        E,
        P,
        const G: usize,
        const R: usize,
        const N: usize,
        const S: usize,
    >(
        &mut self,
        hal: &H,
        gmu: &mut Gmu<'_, D, G>,
        rings: &mut Rings<E, R, N, S>,
        kernel: Table,
        platform: &mut P,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        E: DmaBuffer,
        P: Platform,
        M: Clone,
    {
        self.climb(hal, gmu, platform).await?;
        self.boot_rings(hal, rings, kernel).await?;
        let exit = platform.load_zap().await.map_err(|_| Fault::Zap)?;
        self.leave_secure(hal, rings.first(), exit).await?;
        self.first_fence_rings(hal, rings).await
    }

    /// Up to the ring.
    async fn climb<H, D, P, const R: usize>(
        &mut self,
        hal: &H,
        gmu: &mut Gmu<'_, D, R>,
        platform: &mut P,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        P: Platform,
    {
        if self.state != State::Asleep {
            return Err(Invalid::State.into());
        }
        let limits = platform
            .init_registers(self.limits_wanted())
            .await
            .map_err(|_| Fault::SecureRegisters)?;
        self.prepare(hal, platform.ticks()).await?;
        self.load(hal, gmu, limits)?;
        platform.vote_memory().await.map_err(|_| Fault::Bandwidth)?;
        self.start_gmu(hal, gmu).await?;
        self.announce(hal, gmu).await?;
        platform
            .open_aperture()
            .await
            .map_err(|_| Fault::Aperture)?;
        self.wake(hal, gmu).await?;
        self.configure(hal)
    }

    /// What to ask [`Platform::init_registers`] for.
    #[must_use]
    pub const fn limits_wanted(&self) -> u32 {
        let f = &self.cfg.features;
        LIMITS_ALWAYS
            | LIMITS_TEMPERATURE
            | if f.battery_limit { LIMITS_BATTERY } else { 0 }
            | if f.current_limit { LIMITS_CURRENT } else { 0 }
    }

    /// Rung 1: the fuses name the slices, and the resource controller is
    /// awake. `ticks` is the system counter: the GPU's own follows it from
    /// here on, late by the time between the two.
    pub async fn prepare<H: Sleep + Diag + ?Sized>(&mut self, hal: &H, ticks: u64) -> Result<()> {
        self.begin(hal, State::Asleep)?;
        let Windows {
            gmu, misc, rscc, ..
        } = &self.io;
        let chip = self.cfg.chip;
        let mask = present(misc.read(regs::GPU_CX_MISC_SLICE_ENABLE_FINAL))?;
        self.slices = mask & ((1 << chip.slices) - 1);
        if self.slices == 0 {
            return Err(Fault::Slices { mask }.into());
        }
        // Accesses that hang end before the interconnect gives up
        // (ADRENO_AHB_CNTL_DEFAULT).
        let limit = 1 << 12 | 1 << 11 | 1 << 9 | 1 << 8 | chip.ahb_timeout();
        for port in [
            regs::GPU_CX_MISC_CX_AHB_AON_CNTL,
            regs::GPU_CX_MISC_CX_AHB_GMU_CNTL,
            regs::GPU_CX_MISC_CX_AHB_CP_CNTL,
            regs::GPU_CX_MISC_CX_AHB_VBIF_SMMU_CNTL,
            regs::GPU_CX_MISC_CX_AHB_HOST_CNTL,
        ] {
            misc.write(port, limit);
        }
        misc.write(regs::GPU_CX_MISC_AO_COUNTER_LO, ticks as u32);
        misc.write(regs::GPU_CX_MISC_AO_COUNTER_HI, (ticks >> 32) as u32);
        if self.slept {
            // linux: gen8_rscc_wakeup_sequence()
            let wake = RsccControl(0).with(RsccControl::WAKE, 1);
            gmu.write(regs::GMUAO_RSCC_CONTROL_REQ, wake);
            let ack = regs::GMUAO_RSCC_CONTROL_ACK;
            let bound = self.cfg.timeouts.gmu;
            wait::bit(
                hal,
                Wait::RsccWake,
                gmu,
                ack,
                RsccControl::WAKE,
                true,
                bound,
            )
            .await?;
            let quiet = || match present(rscc.read(regs::RSCC_SEQ_BUSY_DRV0)) {
                Ok(busy) => (busy == 0).then_some(Ok(())),
                Err(e) => Some(Err(e)),
            };
            wait::until(hal, Wait::RsccSequence, bound, quiet).await??;
            gmu.write(regs::GMUAO_RSCC_CONTROL_REQ, RsccControl(0));
            self.slept = false;
        }
        self.enter(hal, State::Prepared);
        Ok(())
    }

    /// Rung 2: the firmware and its settings are in place
    /// (`gen8_gmu_load_fw()`, `gen8_gmu_register_config()`). `limits` is what
    /// [`Platform::init_registers`] said.
    ///
    /// The GMU's interrupts may come from here on.
    pub fn load<H, D, const R: usize>(
        &mut self,
        hal: &H,
        gmu: &mut Gmu<'_, D, R>,
        limits: bool,
    ) -> Result<()>
    where
        H: Diag + ?Sized,
        D: DmaBuffer,
    {
        self.begin(hal, State::Prepared)?;
        self.scheduled = false;
        self.limits = limits;
        let chip = self.cfg.chip;
        let io = &self.io.gmu;
        gmu.load(|which, word, value| {
            let base = match which {
                Tcm::Instructions => regs::GMU_CM3_ITCM_START,
                Tcm::Data => regs::GMU_CM3_DTCM_START,
            };
            io.write(base.at(word, 4), value);
        });
        io.write(regs::GMUCX_RPMH_POWER_STATE, regs::IDLE_SLUMBER);
        io.write(regs::GMUCX_CX_FALNEXT_INTF, 1);
        io.write(regs::GMUCX_CX_FAL_INTF, 1);
        // Or an old answer would pass for a new one.
        io.write(regs::GMUCX_CM3_FW_INIT_RESULT, FwInitResult(0));
        io.write(regs::GMUCX_CM3_BOOT_CONFIG, 2);
        io.write(regs::GMUCX_HFI_QTBL_ADDR, gmu.queues_va());
        io.write(regs::GMUCX_HFI_QTBL_INFO, 1);
        // The registers whose writes wake the core, 0x33 of them from
        // `CP_CONTEXT_SWITCH_CNTL`.
        io.write(regs::GMUAO_AHB_FENCE_RANGE_0, 1 << 31 | 0x32 << 18 | 0x8c0);
        // A capture may have left the NMI bit set.
        io.write(regs::GMUCX_CM3_CFG, 0x4052);
        for w in chip.gbif {
            self.io.core.write(Reg::<u32>::new(w.offset), w.value);
        }
        io.write(regs::GMUCX_MRC_GBIF_QOS_CTRL, chip.mrc_qos);
        // A halt outlives a warm start.
        let open = GbifHalt(0).with(GbifHalt::BIT3, 1);
        self.io.core.write(regs::GBIF_HALT, open);
        io.write(regs::GMUCX_GENERAL_9, self.log_index);
        io.write(regs::GMUCX_GENERAL_10, chip.gmu_revision);
        let pages = crate::gmu::LOG_BYTES as u32 / 4096 - 1;
        io.write(regs::GMUCX_GENERAL_8, gmu.log_va() | pages);
        for cache in [
            regs::GMUCX_SYS_BUS_CONFIG,
            regs::GMUCX_ICACHE_CONFIG,
            regs::GMUCX_DCACHE_CONFIG,
        ] {
            io.write(cache, 1);
        }
        if self.battery_limit() {
            // Counters 1 to 3 count 25, 58 and 75 percent throttling.
            io.modify(regs::GMUCX_POWER_COUNTER_SELECT_XOCLK_0, |v| {
                v & 0xff | 0x19 << 24 | 0x17 << 16 | 0x13 << 8
            });
        }
        self.silence_gmu(false);
        // None of the writes above would have noticed a device that left.
        present(io.read(regs::GMUCX_CM3_BOOT_CONFIG))?;
        self.enter(hal, State::Loaded);
        Ok(())
    }

    const fn battery_limit(&self) -> bool {
        self.limits && self.cfg.features.battery_limit
    }

    /// `gen8_gmu_irq_enable()`, `gen8_gmu_irq_disable()`.
    fn silence_gmu(&self, all: bool) {
        let Windows { gmu, misc, .. } = &self.io;
        let (host, always_on, glue) = if all {
            (u32::MAX, u32::MAX, u32::MAX)
        } else {
            // GEN8_CX_MISC_INT_MASK
            (!GMU_TAKEN.0, !AO_TAKEN.0, 1 << 31)
        };
        gmu.write(regs::GMUCX_GMU2HOST_INTR_MASK, HostIntr(host));
        gmu.write(regs::GMUAO_AO_HOST_INTERRUPT_MASK, AoIntr(always_on));
        gmu.write(regs::GMUCX_GMU2HOST_INTR_CLR, HostIntr(u32::MAX));
        gmu.write(regs::GMUAO_AO_HOST_INTERRUPT_CLR, AoIntr(u32::MAX));
        misc.write(regs::GPU_CX_MISC_INT_0_MASK, glue);
        misc.write(regs::GPU_CX_MISC_INT_CLEAR_CMD, u32::MAX);
    }

    /// Rung 3: the firmware says that it runs, and has taken the queues
    /// (`gen8_gmu_device_start()`, `gen8_gmu_hfi_start()`). Proves the
    /// image, the GMU's context bank and its mappings.
    pub async fn start_gmu<H, D, const R: usize>(
        &mut self,
        hal: &H,
        _: &mut Gmu<'_, D, R>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        self.begin(hal, State::Loaded)?;
        let io = &self.io.gmu;
        let bound = self.cfg.timeouts.gmu;
        // The firmware and the queues before the processor that reads them.
        hal.fence(Fence::DmaWrite);
        self.ran = true;
        io.write(regs::GMUCX_CM3_SYSRESET, 0);
        let up = || match self.firmware() {
            Ok(r) => (r.get(FwInitResult::RESULT) == 0x100).then_some(Ok(())),
            Err(e) => Some(Err(e)),
        };
        wait::until(hal, Wait::GmuBoot, bound, up).await??;
        io.write(regs::GMUCX_HFI_CTRL_INIT, 1);
        let taken = || match present(io.read(regs::GMUCX_HFI_CTRL_STATUS)) {
            Ok(status) => (status & 1 != 0).then_some(Ok(())),
            Err(e) => Some(Err(e)),
        };
        wait::until(hal, Wait::HfiInit, bound, taken).await??;
        self.enter(hal, State::Listening);
        Ok(())
    }

    /// The firmware's word on itself. An error once it has failed.
    fn firmware(&self) -> Result<FwInitResult> {
        let result = self.io.gmu.read(regs::GMUCX_CM3_FW_INIT_RESULT);
        let status = present(result.0)?;
        if result.get(FwInitResult::RESET_STATUS) != 0 {
            return Err(Fault::GmuReset { status }.into());
        }
        Ok(result)
    }

    /// Send a message. The header names its answer. Apart from the wait, so
    /// that no future has to hold a message.
    fn post<H: Hal + ?Sized, D: DmaBuffer>(
        &self,
        hal: &H,
        queues: &mut Queues<D>,
        message: &Message,
    ) -> Result<u32> {
        let header = queues.send(hal, message)?;
        self.io.gmu.write(regs::GMUCX_HOST2GMU_INTR_SET, 1);
        Ok(header)
    }

    /// Wait for the answer to the message with this header
    /// (`gen8_hfi_send_cmd_wait_inline()`). An answer to an earlier message,
    /// whose sender was cancelled, is dropped.
    async fn answer<H, D>(&self, hal: &H, queues: &mut Queues<D>, header: u32) -> Result<Ack>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        let io = &self.io.gmu;
        let mut waiting = wait::Paced::start(hal, Wait::Ack, self.cfg.timeouts.message);
        loop {
            let info = io.read(regs::GMUCX_GMU2HOST_INTR_INFO);
            present(info.0)?;
            if info.is_set(HostIntr::MSGQ) {
                let answer = HostIntr(0).with(HostIntr::MSGQ, 1);
                io.write(regs::GMUCX_GMU2HOST_INTR_CLR, answer);
                // Cleared before the queue is read, or an answer in between
                // would lose its bit.
                hal.fence(Fence::Full);
            }
            while let Some(m) = queues.receive(hal)? {
                match m {
                    Incoming::Ack(ack) if ack.answers(header) => return Ok(waiting.ready(ack)),
                    Incoming::Error { code } => return Err(Fault::GmuError { code }.into()),
                    // For the scheduler, which looks later.
                    Incoming::Ack(ack)
                        if matches!(ack.request as u8, id::UNREGISTER | id::SIGNAL) =>
                    {
                        queues.keep(m);
                    }
                    Incoming::Bad(bad) => {
                        queues.keep(m);
                        // Then nothing is answered any more.
                        if bad.is_fatal() {
                            return Err(Fault::Context { error: bad.error }.into());
                        }
                    }
                    Incoming::Platform { .. } | Incoming::Question { .. } => queues.keep(m),
                    _ => {}
                }
            }
            self.firmware()?;
            waiting.not_yet(info.0).await?;
        }
    }

    /// Rung 4: the firmware has the power tables and knows what it may do by
    /// itself (`gen8_hfi_start()`), and has made its first vote.
    pub async fn announce<H, D, const R: usize>(
        &mut self,
        hal: &H,
        gmu: &mut Gmu<'_, D, R>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        let Level { core, memory } = self.level;
        self.vote(&gmu.tables, Some(core), Some(memory), None)?;
        self.begin(hal, State::Listening)?;
        self.tell(hal, gmu, None).await?;
        self.first_votes(hal, gmu).await?;
        self.enter(hal, State::Managed);
        Ok(())
    }

    /// The tables, and what the firmware may do. It takes no more of these
    /// once it has the message that the core's firmware starts.
    async fn tell<H, D, const R: usize>(
        &self,
        hal: &H,
        gmu: &mut Gmu<'_, D, R>,
        scheduled: Option<&mut bool>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        let minor = gmu.versions().hfi_minor();
        let Gmu { queues, tables, .. } = gmu;
        let q = queues;
        let chip = self.cfg.chip;
        let features = self.cfg.features;
        let sent = self.post(hal, q, &tables.perf)?;
        self.answer(hal, q, sent).await?.done()?;
        let sent = self.post(hal, q, &tables.bus)?;
        self.answer(hal, q, sent).await?.done()?;
        if let (true, Some(acd)) = (features.adaptive_clock, &tables.acd) {
            let sent = self.post(hal, q, &Message::feature(hfi::FEATURE_ACD, 0))?;
            self.answer(hal, q, sent).await?.value(minor)?;
            let sent = self.post(hal, q, acd)?;
            self.answer(hal, q, sent).await?.done()?;
            // EVENT_PWR_ACD_THROTTLE_PROF. Only for the log, so Linux does
            // not look at the result either.
            let sent = self.post(hal, q, &Message::set_value(hfi::VALUE_LOG_EVENT_ON, 44, 0))?;
            self.answer(hal, q, sent).await?;
        }
        if self.battery_limit() {
            let sent = self.post(hal, q, &Message::feature(hfi::FEATURE_BCL, chip.bcl))?;
            self.answer(hal, q, sent).await?.value(minor)?;
        }
        if let (true, Some(_)) = (features.min_bandwidth, features.collapse) {
            // HFI_MINBW_DEFAULT
            let data = 0x1e00 | 1 << 16;
            let sent = self.post(hal, q, &Message::feature(hfi::FEATURE_MINBW, data))?;
            self.answer(hal, q, sent).await?.value(minor)?;
        }
        if self.limits && features.current_limit {
            let sent = self.post(hal, q, &Message::feature(hfi::FEATURE_CLX, 0))?;
            self.answer(hal, q, sent).await?.value(minor)?;
            let sent = self.post(hal, q, &Message::current_limits(&chip.clx))?;
            self.answer(hal, q, sent).await?.done()?;
            let sent = self.post(hal, q, &Message::feature(hfi::FEATURE_IFF_PCLX, 0))?;
            self.answer(hal, q, sent).await?.value(minor)?;
            let sent = self.post(hal, q, &Message::mitigations(chip.mitigations))?;
            self.answer(hal, q, sent).await?.done()?;
        }
        if let Some(after) = features.collapse {
            let after = u32::from(after);
            let sent = self.post(hal, q, &Message::feature(hfi::FEATURE_IFPC, after))?;
            self.answer(hal, q, sent).await?.value(minor)?;
        }
        if scheduled.is_some() {
            // linux: gen8_hwsched_feature_ctrl()
            let sent = self.post(hal, q, &Message::feature(hfi::FEATURE_SCHEDULER, 0))?;
            self.answer(hal, q, sent).await?.value(minor)?;
            if self.cfg.scheduling.long_streams {
                let sent = self.post(hal, q, &Message::feature(hfi::FEATURE_LONG_STREAMS, 0))?;
                self.answer(hal, q, sent).await?.value(minor)?;
            }
        }
        let sent = self.post(hal, q, &Message::new(id::CORE_START).with(&[0]))?;
        self.answer(hal, q, sent).await?.done()?;
        let Some(fences) = scheduled else {
            return Ok(());
        };
        if *fences {
            // linux: gen8_hfi_send_hw_fence_feature_ctrl()
            let sent = self.post(hal, q, &Message::feature(hfi::FEATURE_FENCES, 0))?;
            match self.answer(hal, q, sent).await?.value(minor) {
                Err(Error::Unsupported(_)) => *fences = false,
                other => drop(other?),
            }
        }
        if let Some(p) = self.cfg.scheduling.preemption {
            // linux: enable_preemption()
            let how = Message::feature(hfi::FEATURE_PREEMPTION, p.data());
            let sent = self.post(hal, q, &how)?;
            self.answer(hal, q, sent).await?.value(minor)?;
            // Bits 0 to 3 say for which rings, all four.
            let limit = p.timeout_ms << 4 | 0xf;
            let limit = Message::set_value(hfi::VALUE_BIN_TIME, 1, limit);
            let sent = self.post(hal, q, &limit)?;
            self.answer(hal, q, sent).await?.done()?;
        }
        Ok(())
    }

    /// The level to start with.
    async fn first_votes<H, D, const R: usize>(
        &mut self,
        hal: &H,
        gmu: &mut Gmu<'_, D, R>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        let Level { core, memory } = self.level;
        let minor = gmu.versions().hfi_minor();
        let Gmu { queues, tables, .. } = gmu;
        let q = queues;
        if self.averages.is_none() {
            // linux: gen8_gmu_first_boot(). A firmware that does not know
            // the question does not do it.
            let question = Message::get_value(hfi::VALUE_AB_VOTE);
            let sent = self.post(hal, q, &question)?;
            let answer = self.answer(hal, q, sent).await?.value(minor);
            self.averages = Some(matches!(answer, Ok(1)));
        }
        let first = &self.vote(tables, Some(core), Some(memory), None)?;
        let sent = self.post(hal, q, first)?;
        self.answer(hal, q, sent).await?.done()?;
        Ok(())
    }

    /// Check levels and build the vote (`gen8_gmu_dcvs_set()`).
    fn vote(
        &self,
        t: &Tables,
        core: Option<u8>,
        memory: Option<u8>,
        average: Option<u32>,
    ) -> Result<Message> {
        let core = match core {
            None => hfi::KEEP,
            // Index 0 of the table is off.
            Some(l) if l < t.levels => u32::from(l) + 1,
            Some(l) => return Err(Invalid::Level(l).into()),
        };
        let memory = match memory {
            None => hfi::KEEP,
            Some(l) if l != 0 && l < t.bus_levels => u32::from(l),
            Some(l) => return Err(Invalid::Level(l).into()),
        };
        let average = match average {
            Some(mbps) if self.averages == Some(true) => t.average(mbps),
            _ => hfi::KEEP_AVERAGE,
        };
        Ok(Message::vote(core, memory | average))
    }

    /// Change the core's clock, the memory's, or both, and wait until it is
    /// so. `average` is a bandwidth in MB/s; see
    /// [`votes_averages`](Self::votes_averages). `None` leaves a value as it
    /// is.
    ///
    /// If this fails or times out the GMU is stuck: recover. One that is
    /// cancelled may or may not have happened.
    pub async fn set_level<H, D, const R: usize>(
        &mut self,
        hal: &H,
        gmu: &mut Gmu<'_, D, R>,
        core: Option<u8>,
        memory: Option<u8>,
        average: Option<u32>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let vote = &self.vote(&gmu.tables, core, memory, average)?;
        let q = &mut gmu.queues;
        let sent = self.post(hal, q, vote)?;
        self.answer(hal, q, sent).await?.done()?;
        self.level.core = core.unwrap_or(self.level.core);
        self.level.memory = memory.unwrap_or(self.level.memory);
        Ok(())
    }

    /// Does the firmware vote for average bandwidth? If not, `average` does
    /// nothing in [`set_level`](Self::set_level), and the caller votes on the
    /// interconnect.
    #[must_use]
    pub fn votes_averages(&self) -> bool {
        self.averages == Some(true)
    }

    /// Rung 5: the core has power and stays on (`gen8_gmu_oob_set()`,
    /// `gen8_gmu_hfi_start_msg()`). Vendor and upstream both send the start
    /// message only now.
    pub async fn wake<H, D, const R: usize>(
        &mut self,
        hal: &H,
        gmu: &mut Gmu<'_, D, R>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        if self.scheduled {
            return Err(Invalid::State.into());
        }
        self.begin(hal, State::Managed)?;
        self.power(hal).await?;
        let q = &mut gmu.queues;
        let sent = self.post(hal, q, &Message::new(id::START))?;
        self.answer(hal, q, sent).await?.done()?;
        self.enter(hal, State::Awake);
        Ok(())
    }

    /// [`hold`](Self::hold), and see that it is so.
    async fn power<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        self.hold(hal).await?;
        let power = self.io.gmu.read(regs::GMUCX_GFX_PWR_CLK_STATUS);
        let status = present(power.0)?;
        if !power.is_on() {
            return Err(Fault::CoreOff { status }.into());
        }
        Ok(())
    }

    /// Have the GMU turn the core on and leave it on.
    async fn hold<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        let io = &self.io.gmu;
        io.write(regs::GMUCX_HOST2GMU_INTR_SET, HOLD);
        let held = || {
            let info = io.read(regs::GMUCX_GMU2HOST_INTR_INFO);
            match present(info.0).and_then(|_| self.firmware()) {
                Ok(_) => (info.0 & HELD.0 != 0).then_some(Ok(())),
                Err(e) => Some(Err(e)),
            }
        };
        wait::until(hal, Wait::Oob, self.cfg.timeouts.gmu, held).await??;
        io.write(regs::GMUCX_GMU2HOST_INTR_CLR, HELD);
        Ok(())
    }

    /// The GMU may collapse it again.
    fn release(&self) {
        self.io.gmu.write(regs::GMUCX_HOST2GMU_INTR_SET, RELEASE);
    }

    // ---- registers of the core -------------------------------------------

    const fn first_slice(&self) -> u32 {
        // Of no slices none is asked for.
        self.slices.trailing_zeros() & 7
    }

    /// Address `pipe` with the banked registers. [`Pipe::None`] puts things
    /// back.
    fn point_at(&self, pipe: Pipe) {
        let to = aperture(pipe, self.first_slice());
        self.io.core.write(regs::CP_APERTURE_CNTL_HOST, to);
    }

    /// Write one banked register for each of `pipes`.
    fn put_banked<T>(&self, reg: Reg<T>, pipes: &[Pipe], value: impl Fn(Pipe) -> u32) {
        for &pipe in pipes {
            // For a write Linux names slice 0 but does not select it.
            let to = aperture(pipe, 0);
            self.io.core.write(regs::CP_APERTURE_CNTL_HOST, to);
            self.io.core.write(Reg::<u32>::new(reg.offset), value(pipe));
        }
        self.point_at(Pipe::None);
    }

    fn put_wide(&self, lo: Reg<u32>, hi: Reg<u32>, value: u64) {
        self.io.core.write(lo, value as u32);
        self.io.core.write(hi, (value >> 32) as u32);
    }

    /// Rung 6: static registers (`gen8_start()`). Ends in no
    /// acknowledgement, because registers may leave bits unimplemented.
    pub fn configure<H: Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let bit = self.cfg.memory.highest_bank_bit;
        if !(13..=20).contains(&bit) {
            return Err(Invalid::BankBit(bit).into());
        }
        self.begin(hal, State::Awake)?;
        let chip = self.cfg.chip;
        let Windows {
            core, gmu, misc, ..
        } = &self.io;
        core.write(regs::RBBM_INT_0_MASK, RbbmInt0(0));
        self.point_at(Pipe::None);
        core.write(regs::RBBM_PERFCTR_GPU_BUSY_MASKED, u32::MAX);
        let fuses = misc.read(regs::GPU_CX_MISC_SW_FUSE_VALUE);
        present(fuses.0)?;
        // Not driven, but what is there has to know where on-chip memory is.
        let compute = fuses.is_set(SwFuse::LPAC);
        let (lo, hi) = (
            regs::UCHE_CCHE_GC_GMEM_RANGE_MIN_LO,
            regs::UCHE_CCHE_GC_GMEM_RANGE_MIN_HI,
        );
        self.put_wide(lo, hi, chip.gmem_base);
        let (lo, hi) = (
            regs::SP_HLSQ_GC_GMEM_RANGE_MIN_LO,
            regs::SP_HLSQ_GC_GMEM_RANGE_MIN_HI,
        );
        self.put_wide(lo, hi, chip.gmem_base);
        if compute {
            let (lo, hi) = (
                regs::UCHE_CCHE_LPAC_GMEM_RANGE_MIN_LO,
                regs::UCHE_CCHE_LPAC_GMEM_RANGE_MIN_HI,
            );
            self.put_wide(lo, hi, chip.gmem_base);
            let (lo, hi) = (
                regs::SP_HLSQ_LPAC_GMEM_RANGE_MIN_LO,
                regs::SP_HLSQ_LPAC_GMEM_RANGE_MIN_HI,
            );
            self.put_wide(lo, hi, chip.gmem_base);
        }
        // The write-through base at the trap base: nothing bypasses the
        // cache.
        for (lo, hi) in [
            (regs::UCHE_TRAP_BASE_LO, regs::UCHE_TRAP_BASE_HI),
            (regs::UCHE_WRITE_THRU_BASE_LO, regs::UCHE_WRITE_THRU_BASE_HI),
            (regs::UCHE_CCHE_TRAP_BASE_LO, regs::UCHE_CCHE_TRAP_BASE_HI),
            (
                regs::UCHE_CCHE_WRITE_THRU_BASE_LO,
                regs::UCHE_CCHE_WRITE_THRU_BASE_HI,
            ),
        ] {
            self.put_wide(lo, hi, TRAP_BASE);
        }
        // Counter 4 counts collapses, counter 5 battery throttling.
        let counters = if self.battery_limit() { 0x2604 } else { 4 };
        gmu.write(regs::GMUCX_POWER_COUNTER_SELECT_XOCLK_1, counters);
        self.lay_out_memory();
        for (i, weight) in chip.bicubic.iter().enumerate() {
            let table = regs::TPL1_BICUBIC_WEIGHTS_TABLE_0;
            core.write(table.at(i + 1, 4), *weight);
        }
        core.write(regs::UCHE_CLIENT_PF, 1 << 7);
        for pipe in Pipe::ALL {
            // As `put_banked()`, for a list.
            core.write(regs::CP_APERTURE_CNTL_HOST, aperture(pipe, 0));
            for w in chip.statics.iter().filter(|w| w.pipes & pipe.bit() != 0) {
                core.write(Reg::<u32>::new(w.offset), w.value);
            }
        }
        self.point_at(Pipe::None);
        let hang = HangIntCntl(0).with(HangIntCntl::ENABLE, 1);
        core.write(
            regs::RBBM_INTERFACE_HANG_INT_CNTL,
            hang.with(HangIntCntl::THRESHOLD, chip.hang_cycles),
        );
        core.write(regs::RBBM_SLICE_INTERFACE_HANG_INT_CNTL, hang);
        if self.scheduled && self.cfg.scheduling.preemption.is_some() {
            self.save_gmem();
        }
        // Counter 0 counts the time in which anything is busy.
        gmu.write(regs::GMUAO_GPU_CX_BUSY_MASK, 0xff00_0000);
        gmu.modify(regs::GMUCX_POWER_COUNTER_SELECT_XOCLK_0, |v| {
            v & !0xff | 0x20
        });
        gmu.write(regs::GMUCX_POWER_COUNTER_ENABLE, 1);
        self.protect(compute);
        if let Some(id) = self.cfg.cache_slice {
            // linux: _llc_configure_gpu_scid()
            let id = u32::from(id) & 0x3f;
            let all = id | id << 6 | id << 12 | id << 18 | id << 24;
            core.write(regs::GBIF_SCACHE_CNTL1, all);
            let walks = id << 10 | id << 16 | id << 22 | 1 << 8;
            core.write(regs::GBIF_SCACHE_CNTL0, walks);
        }
        // Ring packets run with privilege, streams without
        // (GEN8_BR_APRIV_DEFAULT, GEN8_APRIV_DEFAULT).
        let threads = Pipe::threads();
        self.put_banked(regs::CP_APRIV_CNTL_PIPE, threads, |pipe| match pipe {
            Pipe::Br => 0x6f,
            _ => 0x0f,
        });
        self.put_banked(regs::CP_INTERRUPT_STATUS_MASK_PIPE, threads, |_| REFUSALS.0);
        self.put_banked(regs::CP_HW_FAULT_STATUS_MASK_PIPE, threads, |_| 0x77f);
        let every = CpGlobalInt(0)
            .with(CpGlobalInt::HW_FAULT, 0x7f)
            .with(CpGlobalInt::SW_FAULT, 0x7f);
        core.write(regs::CP_INTERRUPT_STATUS_MASK_GLOBAL, every);
        core.write(regs::RBBM_SECVID_TSB_CNTL, 0);
        let (lo, hi) = (
            regs::RBBM_SECVID_TSB_TRUSTED_BASE_LO,
            regs::RBBM_SECVID_TSB_TRUSTED_BASE_HI,
        );
        self.put_wide(lo, hi, SECURE_BASE);
        core.write(regs::RBBM_SECVID_TSB_TRUSTED_SIZE, SECURE_SIZE);
        // None of the writes above would have noticed a device that left.
        present(core.read(regs::RBBM_STATUS))?;
        self.enter(hal, State::Configured);
        Ok(())
    }

    /// How surfaces lie in memory (`gen8_start()`, the UBWC part).
    fn lay_out_memory(&self) {
        let m = &self.cfg.memory;
        let core = &self.io.core;
        let bank = u32::from(m.highest_bank_bit) - 13;
        let (lo, hi) = (bank & 3, bank >> 2 & 1);
        let burst = u32::from(m.burst_64);
        // Mode, no flag swap for YUV, lossless RGBA8888, no compression of
        // FP16, RGB565 prediction, AMSBC.
        let (mode, yuv, rgba, fp16, rgb565, amsbc) = match m.ubwc {
            Ubwc::V3 => (1, 0, 0, 0, 0, 1),
            Ubwc::V4 => (2, 0, 1, 1, 1, 1),
            Ubwc::V5 => (4, 0, 0, 0, 1, 1),
            Ubwc::V6 => (5, 1, 0, 0, 0, 0),
        };
        let raster = [Pipe::Bv, Pipe::Br];
        self.put_banked(regs::GRAS_NC_MODE_CNTL, &raster, |_| bank << 5);
        self.put_banked(regs::RB_CCU_NC_MODE_CNTL, &[Pipe::Br], |_| {
            yuv << 6 | hi << 3 | lo << 1
        });
        self.put_banked(regs::RB_CMP_NC_MODE_CNTL, &[Pipe::Br], |_| {
            mode << 15 | yuv << 6 | rgba << 4 | fp16 << 3 | rgb565 << 2 | amsbc << 1 | burst
        });
        let shader = hi << 10 | 2 << 4 | burst << 3 | lo << 1;
        core.write(regs::SP_NC_MODE_CNTL, shader);
        let texture = hi << 4 | burst << 3 | lo << 1;
        core.write(regs::TPL1_NC_MODE_CNTL, texture);
    }

    /// `gen8_protect_init()`.
    fn protect(&self, compute: bool) {
        let pipes = &[Pipe::Br, Pipe::Bv, Pipe::Lpac][..if compute { 3 } else { 2 }];
        // GEN8_CP_PROTECT_DEFAULT
        let control = ProtectCntl(0)
            .with(ProtectCntl::ACCESS_PROT_EN, 1)
            .with(ProtectCntl::ACCESS_FAULT_ON_VIOL_EN, 1)
            .with(ProtectCntl::LAST_SPAN_INF_RANGE, 1)
            .with(ProtectCntl::HALT_SQE_RANGE, 0xffff);
        self.put_banked(regs::CP_PROTECT_CNTL_PIPE, pipes, |_| control.0);
        let mut last = 0;
        for span in self.cfg.chip.protect {
            let value = span.encode().expect("a test encodes every row");
            let slot = regs::CP_PROTECT_REG_GLOBAL.at(usize::from(span.slot), 4);
            self.io.core.write(slot, value);
            last = value.0;
        }
        // That it reaches to the end holds only for the last one of a pipe.
        self.put_banked(regs::CP_PROTECT_REG_PIPE.at(15, 4), pipes, |_| last);
    }

    /// Rung 7: the microcode starts, runs `CP_ME_INIT` and goes idle
    /// (`gen8_rb_start()`, `gen8_send_cp_init()`). Proves the SMMU, the
    /// kernel's mappings and the microcode.
    pub async fn boot<H, D, const N: usize, const S: usize>(
        &mut self,
        hal: &H,
        queue: &mut Queue<D, N, S>,
        kernel: Table,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        M: Clone,
    {
        if self.state != State::Configured || self.scheduled {
            return Err(Invalid::State.into());
        }
        queue.restart(kernel)?;
        self.begin(hal, State::Configured)?;
        let core = &self.io.core;
        core.write(regs::RBBM_INT_CLEAR_CMD, RbbmInt0(u32::MAX));
        let [br, bv] = queue.read_va();
        let (lo, hi) = (regs::CP_RB_RPTR_ADDR_LO_BR, regs::CP_RB_RPTR_ADDR_HI_BR);
        self.put_wide(lo, hi, br);
        let (lo, hi) = (regs::CP_RB_RPTR_ADDR_LO_BV, regs::CP_RB_RPTR_ADDR_HI_BV);
        self.put_wide(lo, hi, bv);
        core.write(regs::CP_RB_CNTL_GC, RB_CNTL);
        let (lo, hi) = (regs::CP_RB_BASE_LO_GC, regs::CP_RB_BASE_HI_GC);
        self.put_wide(lo, hi, queue.ring_va());
        let (lo, hi) = (regs::CP_SQE_INSTR_BASE_LO, regs::CP_SQE_INSTR_BASE_HI);
        self.put_wide(lo, hi, queue.microcode_va());
        // The microcode and the cleared pages before the engine that reads
        // and writes them.
        hal.fence(Fence::DmaWrite);
        core.write(regs::CP_SQE_CNTL, SqeCntl(0).with(SqeCntl::ENABLE, 1));
        let init = pm4::me_init(queue.restore_va());
        self.command(hal, queue, Wait::Boot, init).await?;
        self.enter(hal, State::Booted);
        Ok(())
    }

    /// Rung 7 for [`Rings`]: [`boot`](Self::boot), with everything the GPU
    /// needs to change between them (`gen8_preemption_start()`).
    pub async fn boot_rings<H, D, const R: usize, const N: usize, const S: usize>(
        &mut self,
        hal: &H,
        rings: &mut Rings<D, R, N, S>,
        kernel: Table,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        M: Clone,
    {
        if self.state != State::Configured || self.scheduled {
            return Err(Invalid::State.into());
        }
        rings.restart(kernel)?;
        self.save_gmem();
        let (lo, hi) = (
            regs::CP_CONTEXT_SWITCH_SMMU_INFO_LO,
            regs::CP_CONTEXT_SWITCH_SMMU_INFO_HI,
        );
        self.put_wide(lo, hi, rings.info_va());
        self.boot(hal, rings.first(), kernel).await
    }
    /// On-chip memory is saved with the rest (`gen8_start()`).
    fn save_gmem(&self) {
        self.put_banked(
            regs::RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE,
            &[Pipe::Br],
            |_| 1,
        );
    }

    /// Run kernel packets and wait until they are consumed and nothing is
    /// busy (`adreno_spin_idle()`, `gen8_hw_isidle()`). An error the command
    /// processor reports ends the wait early.
    async fn command<H, D, const N: usize, const S: usize>(
        &self,
        hal: &H,
        queue: &mut Queue<D, N, S>,
        what: Wait,
        packets: impl IntoIterator<Item = u32>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        M: Clone,
    {
        let bell = self.doorbell();
        if !queue.command(hal, &bell, packets)? {
            queue.flush(hal, &bell).await?;
        }
        let look = || match self.quiet() {
            Ok(quiet) => (queue.drained(hal) && quiet).then_some(Ok(())),
            Err(e) => Some(Err(e)),
        };
        wait::until(hal, what, self.cfg.timeouts.command, look).await?
    }

    /// Nothing busy, and no error of the command processor's. The core is
    /// held on.
    fn quiet(&self) -> Result<bool> {
        let core = &self.io.core;
        let causes = core.read(regs::RBBM_INT_0_STATUS);
        present(causes.0)?;
        if causes.is_set(RbbmInt0::CP_HW_ERROR) {
            let status = present(core.read(regs::CP_INTERRUPT_STATUS_GLOBAL).0)?;
            return Err(Fault::Microcode { status }.into());
        }
        let busy = self.io.gmu.read(regs::GMUAO_GPU_CX_BUSY_STATUS);
        present(busy.0)?;
        Ok(!busy.is_set(CxBusyStatus::GPU_BUSY_IGN_AHB))
    }

    /// Rung 8: ordinary memory is accessible, the registers to restore are
    /// recorded, and clocks gate themselves (`gen8_rb_start()`,
    /// `gen8_hwcg_set()`). The zap image, if the platform has one, must have
    /// been loaded after [`boot`](Self::boot).
    pub async fn leave_secure<H, D, const N: usize, const S: usize>(
        &mut self,
        hal: &H,
        queue: &mut Queue<D, N, S>,
        exit: SecureExit,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        M: Clone,
    {
        if self.scheduled {
            return Err(Invalid::State.into());
        }
        self.begin(hal, State::Booted)?;
        match exit {
            SecureExit::ZapLoaded => {
                let leave = pm4::leave_secure();
                self.command(hal, queue, Wait::Secure, leave).await?;
            }
            SecureExit::TrustRegister => {
                self.io.core.write(regs::RBBM_SECVID_TRUST_CNTL, 0);
            }
        }
        self.guard_memory();
        queue.remember(self.recorder());
        self.point_at(Pipe::None);
        self.gate_clocks(hal).await?;
        self.enter(hal, State::Open);
        Ok(())
    }

    /// Lost while the GPU was secure.
    fn guard_memory(&self) {
        let whole = self.cfg.chip.statics.iter();
        let guard = regs::RB_GC_GMEM_PROTECT;
        if let Some(w) = whole.clone().find(|w| w.offset == guard.offset) {
            self.put_banked(guard, &[Pipe::Br], |_| w.value);
        }
    }

    /// Reads registers by pipe and number. Leaves the aperture where the last
    /// one was.
    fn recorder(&self) -> impl FnMut(Pipe, u32) -> u32 + '_ {
        let mut at = Pipe::None;
        move |pipe, reg| {
            if pipe != at {
                self.point_at(pipe);
                at = pipe;
            }
            self.io.core.read(Reg::<u32>::new(reg as usize * 4))
        }
    }

    /// `gen8_hwcg_set()`.
    async fn gate_clocks<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        let Windows { core, gmu, .. } = &self.io;
        let [mode, delay, hysteresis] = self.cfg.chip.gating;
        gmu.write(regs::GMUAO_CGC_MODE_CNTL, mode);
        gmu.write(regs::GMUAO_CGC_DELAY_CNTL, delay);
        gmu.write(regs::GMUAO_CGC_HYST_CNTL, hysteresis);
        core.write(regs::RBBM_CLOCK_CNTL_GLOBAL, 1);
        core.write(regs::RBBM_CGC_GLOBAL_LOAD_CMD, 1);
        core.write(regs::RBBM_CGC_P2S_TRIG_CMD, 1);
        let (reg, sent) = (regs::RBBM_CGC_P2S_STATUS, P2sStatus::TXDONE);
        let bound = self.cfg.timeouts.gating;
        wait::bit(hal, Wait::Gating, core, reg, sent, true, bound).await?;
        core.write(regs::RBBM_CLOCK_CNTL_GLOBAL, 0);
        Ok(())
    }

    /// Rung 9: a cache clean stores a value and raises the interrupt line.
    /// Then the GMU may collapse the core, and submissions are accepted.
    pub async fn first_fence<H, D, const N: usize, const S: usize>(
        &mut self,
        hal: &H,
        queue: &mut Queue<D, N, S>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        M: Clone,
    {
        self.begin(hal, State::Open)?;
        // Until now the ladder read the causes itself.
        self.io.core.write(regs::RBBM_INT_0_MASK, TAKEN);
        // CP_ME_INIT left the threads one after the other.
        let [control, both] = pm4::threads(pm4::BOTH);
        let [marker, idle] = pm4::marker(pm4::MARK_IDLE);
        let [back, br] = pm4::threads(pm4::BR);
        let fence = pm4::fence(queue.probe_va(), PROBE, true);
        let around = [control, both, marker, idle, back, br];
        let packets = fence.into_iter().chain(around);
        self.command(hal, queue, Wait::Fence, packets).await?;
        let done = || (queue.probe() == PROBE).then_some(());
        wait::until(hal, Wait::Fence, self.cfg.timeouts.command, done).await?;
        self.release();
        queue.live = true;
        self.enter(hal, State::Running);
        Ok(())
    }

    /// Rung 9 for [`Rings`]: the GPU knows where to put the first ring aside,
    /// and [`first_fence`](Self::first_fence).
    pub async fn first_fence_rings<H, D, const R: usize, const N: usize, const S: usize>(
        &mut self,
        hal: &H,
        rings: &mut Rings<D, R, N, S>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        M: Clone,
    {
        self.begin(hal, State::Open)?;
        let queue = rings.first();
        let packets = queue.introduction();
        self.command(hal, queue, Wait::Fence, packets).await?;
        self.enter(hal, State::Open);
        self.first_fence(hal, rings.first()).await?;
        rings.set_live(true);
        Ok(())
    }

    // ---- the ladder with the firmware's scheduler ----------------------------

    /// All rungs for a [`Scheduler`], as [`start`](Self::start) for a
    /// [`Queue`]. The GMU's context bank has to map
    /// [`Scheduler::mappings`] too, and `kernel` and every other space
    /// [`Scheduler::globals`]. `memory` finds what the firmware asks for.
    ///
    /// Afterwards [`resume`](Self::resume) if there was work.
    pub async fn start_scheduled<
        H,
        D,
        E,
        P,
        F,
        const R: usize,
        const C: usize,
        const N: usize,
        const S: usize,
    >(
        &mut self,
        hal: &H,
        gmu: &mut Gmu<'_, D, R>,
        work: &mut Scheduler<E, C, N, S>,
        platform: &mut P,
        memory: &mut F,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        E: DmaBuffer,
        P: Platform,
        F: Provider<E>,
        M: Clone,
    {
        if self.state != State::Asleep {
            return Err(Invalid::State.into());
        }
        let limits = platform
            .init_registers(self.limits_wanted())
            .await
            .map_err(|_| Fault::SecureRegisters)?;
        self.prepare(hal, platform.ticks()).await?;
        self.load_scheduled(hal, gmu, work, limits)?;
        platform.vote_memory().await.map_err(|_| Fault::Bandwidth)?;
        self.start_gmu(hal, gmu).await?;
        self.announce_scheduled(hal, gmu, work, memory).await?;
        platform
            .open_aperture()
            .await
            .map_err(|_| Fault::Aperture)?;
        self.wake_scheduled(hal).await?;
        self.configure(hal)?;
        self.boot_scheduled(hal, gmu, work).await?;
        let exit = platform.load_zap().await.map_err(|_| Fault::Zap)?;
        self.leave_secure_scheduled(hal, gmu, work, exit).await?;
        self.accept(hal, work)
    }

    /// Rung 2: [`load`](Self::load), and where the firmware finds the
    /// scheduler's parameters.
    pub fn load_scheduled<H, D, E, const R: usize, const C: usize, const N: usize, const S: usize>(
        &mut self,
        hal: &H,
        gmu: &mut Gmu<'_, D, R>,
        work: &mut Scheduler<E, C, N, S>,
        limits: bool,
    ) -> Result<()>
    where
        H: Diag + ?Sized,
        D: DmaBuffer,
        E: DmaBuffer,
    {
        self.load(hal, gmu, limits)?;
        self.scheduled = true;
        let chip = self.cfg.chip;
        // linux: gen8_get_gmem_size()
        work.prepare(chip.gmem / u32::from(chip.slices) * self.slices.count_ones());
        work.preempts = self.cfg.scheduling.preemption.is_some();
        // linux: gen8_hwsched_gmu_first_boot()
        work.fences_on = work.wants_fences() && gmu.versions().hfi_minor() >= 7;
        let va = work.parameters_va();
        self.io.gmu.write(regs::GMUCX_GENERAL_11, va);
        Ok(())
    }

    /// Rung 4: [`announce`](Self::announce), and the firmware has the memory
    /// it wants (`gen8_hwsched_hfi_start()`). Proves that `memory` maps
    /// things for the GMU.
    pub async fn announce_scheduled<
        H,
        D,
        E,
        F,
        const R: usize,
        const C: usize,
        const N: usize,
        const S: usize,
    >(
        &mut self,
        hal: &H,
        gmu: &mut Gmu<'_, D, R>,
        work: &mut Scheduler<E, C, N, S>,
        memory: &mut F,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        E: DmaBuffer,
        F: Provider<E>,
    {
        if !self.scheduled {
            return Err(Invalid::State.into());
        }
        let Level { core, memory: bus } = self.level;
        self.vote(&gmu.tables, Some(core), Some(bus), None)?;
        self.begin(hal, State::Listening)?;
        self.tell(hal, gmu, Some(&mut work.fences_on)).await?;
        self.settle_in(hal, gmu, work, memory).await?;
        // linux: gen8_hwsched_enable_async_hfi()
        let mask = HostIntr(!SCHEDULED_GMU_TAKEN.0);
        self.io.gmu.write(regs::GMUCX_GMU2HOST_INTR_MASK, mask);
        self.first_votes(hal, gmu).await?;
        self.enter(hal, State::Managed);
        Ok(())
    }

    /// Send the start message and serve the firmware until it answers
    /// (`send_start_msg()`).
    async fn settle_in<H, D, E, F, const R: usize, const C: usize, const N: usize, const S: usize>(
        &self,
        hal: &H,
        gmu: &mut Gmu<'_, D, R>,
        work: &mut Scheduler<E, C, N, S>,
        memory: &mut F,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        E: DmaBuffer,
        F: Provider<E>,
    {
        let io = &self.io.gmu;
        let q = &mut gmu.queues;
        let start = self.post(hal, q, &Message::new(id::START))?;
        // As often as Linux has room for, and then some counters.
        for _ in 0..crate::sched::REQUESTS * 8 {
            let bound = self.cfg.timeouts.message;
            let mut waiting = wait::Paced::start(hal, Wait::Start, bound);
            let message = loop {
                let info = io.read(regs::GMUCX_GMU2HOST_INTR_INFO);
                present(info.0)?;
                if info.is_set(HostIntr::MSGQ) {
                    let answer = HostIntr(0).with(HostIntr::MSGQ, 1);
                    io.write(regs::GMUCX_GMU2HOST_INTR_CLR, answer);
                    hal.fence(Fence::Full);
                }
                if let Some(m) = q.receive(hal)? {
                    break waiting.ready(m);
                }
                self.firmware()?;
                waiting.not_yet(info.0).await?;
            };
            let reply = match message {
                Incoming::Ack(ack) if ack.answers(start) => return ack.done().map(|_| ()),
                Incoming::Memory(request) => work.grant(&request, memory).await?,
                Incoming::Counter {
                    header,
                    group,
                    countable,
                } => Message::no_counter(header, group, countable),
                Incoming::Error { code } => return Err(Fault::GmuError { code }.into()),
                Incoming::Bad(bad) if bad.is_fatal() => {
                    return Err(Fault::Context { error: bad.error }.into());
                }
                Incoming::Platform { .. } => {
                    q.keep(message);
                    continue;
                }
                // An answer to a message whose sender was cancelled, the
                // trace buffer, and what is only worth a look later.
                _ => continue,
            };
            // What the firmware will find there before the answer.
            hal.fence(Fence::DmaWrite);
            self.post(hal, q, &reply)?;
        }
        Err(Fault::Demands.into())
    }

    /// Rung 5: the core has power and stays on. The start message has gone
    /// before.
    pub async fn wake_scheduled<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if !self.scheduled {
            return Err(Invalid::State.into());
        }
        self.begin(hal, State::Managed)?;
        self.power(hal).await?;
        self.enter(hal, State::Awake);
        Ok(())
    }

    /// Rung 7: the firmware starts the microcode, which runs `CP_ME_INIT`
    /// (`gen8_hwsched_cp_init()`). Proves the SMMU, the globals and the
    /// microcode.
    pub async fn boot_scheduled<
        H,
        D,
        E,
        const R: usize,
        const C: usize,
        const N: usize,
        const S: usize,
    >(
        &mut self,
        hal: &H,
        gmu: &mut Gmu<'_, D, R>,
        work: &Scheduler<E, C, N, S>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        E: DmaBuffer,
    {
        if !self.scheduled {
            return Err(Invalid::State.into());
        }
        self.begin(hal, State::Configured)?;
        let core = &self.io.core;
        core.write(regs::RBBM_INT_CLEAR_CMD, RbbmInt0(u32::MAX));
        core.write(regs::RBBM_INT_0_MASK, SCHEDULED_TAKEN);
        let (lo, hi) = (regs::CP_SQE_INSTR_BASE_LO, regs::CP_SQE_INSTR_BASE_HI);
        self.put_wide(lo, hi, work.microcode_va());
        let init = pm4::me_init(work.restore_va());
        self.packets(hal, gmu, Wait::Boot, &init).await?;
        self.enter(hal, State::Booted);
        Ok(())
    }

    /// Have the firmware run kernel packets, and wait until nothing is busy
    /// (`submit_raw_cmds()`).
    async fn packets<H, D, const R: usize>(
        &self,
        hal: &H,
        gmu: &mut Gmu<'_, D, R>,
        what: Wait,
        packets: &[u32],
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        let q = &mut gmu.queues;
        let sent = self.post(hal, q, &Message::new(id::PACKETS).with(packets))?;
        self.answer(hal, q, sent).await?.done()?;
        let look = || match self.quiet() {
            Ok(quiet) => quiet.then_some(Ok(())),
            Err(e) => Some(Err(e)),
        };
        wait::until(hal, what, self.cfg.timeouts.command, look).await?
    }

    /// Rung 8, as [`leave_secure`](Self::leave_secure).
    pub async fn leave_secure_scheduled<
        H,
        D,
        E,
        const R: usize,
        const C: usize,
        const N: usize,
        const S: usize,
    >(
        &mut self,
        hal: &H,
        gmu: &mut Gmu<'_, D, R>,
        work: &mut Scheduler<E, C, N, S>,
        exit: SecureExit,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        E: DmaBuffer,
    {
        if !self.scheduled {
            return Err(Invalid::State.into());
        }
        self.begin(hal, State::Booted)?;
        match exit {
            SecureExit::ZapLoaded => {
                let leave = pm4::leave_secure();
                self.packets(hal, gmu, Wait::Secure, &leave).await?;
            }
            SecureExit::TrustRegister => {
                self.io.core.write(regs::RBBM_SECVID_TRUST_CNTL, 0);
            }
        }
        self.guard_memory();
        work.remember(self.recorder());
        self.point_at(Pipe::None);
        // The list before the core may collapse and need it.
        hal.fence(Fence::DmaWrite);
        self.gate_clocks(hal).await?;
        self.enter(hal, State::Open);
        Ok(())
    }

    /// Rung 9: let the core go. From here on the firmware wakes it for work.
    pub fn accept<H, E, const C: usize, const N: usize, const S: usize>(
        &mut self,
        hal: &H,
        work: &mut Scheduler<E, C, N, S>,
    ) -> Result<()>
    where
        H: Diag + ?Sized,
        E: DmaBuffer,
    {
        if !self.scheduled {
            return Err(Invalid::State.into());
        }
        self.begin(hal, State::Open)?;
        self.release();
        work.live = true;
        self.enter(hal, State::Running);
        Ok(())
    }

    /// Make a context known to the firmware, so that it takes work. Needed
    /// after [`Scheduler::open`], and again after each power-up unless
    /// [`resume`](Self::resume) has done it. Does nothing if it is known.
    ///
    /// If this fails or times out the GMU is stuck: recover.
    pub async fn register<H, D, E, const R: usize, const C: usize, const N: usize, const S: usize>(
        &self,
        hal: &H,
        gmu: &mut Gmu<'_, D, R>,
        work: &mut Scheduler<E, C, N, S>,
        context: Context,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        E: DmaBuffer,
    {
        if self.state != State::Running || !self.scheduled {
            return Err(Invalid::State.into());
        }
        let q = &mut gmu.queues;
        for i in 0..2 {
            let Some(messages) = work.introduce(context)? else {
                return Ok(());
            };
            let sent = self.post(hal, q, &messages[i])?;
            self.answer(hal, q, sent).await?.done()?;
        }
        work.introduced(context);
        Ok(())
    }

    /// Hand over what [`Scheduler::settle`] left, in the old order and under
    /// the old numbers. Work that `keep` refuses is dropped: refuse that of
    /// contexts whose work must not run any more, and close them. Contexts
    /// without work wait for [`register`](Self::register).
    ///
    /// If it fails or is cancelled, call it again or recover.
    pub async fn resume<H, D, E, const R: usize, const C: usize, const N: usize, const S: usize>(
        &self,
        hal: &H,
        gmu: &mut Gmu<'_, D, R>,
        work: &mut Scheduler<E, C, N, S>,
        keep: impl FnMut(Context, Point) -> bool,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        E: DmaBuffer,
        M: Clone,
    {
        if self.state != State::Running || !self.scheduled {
            return Err(Invalid::State.into());
        }
        work.sort_out(keep);
        while let Some(context) = work.unregistered() {
            self.register(hal, gmu, work, context).await?;
        }
        let bell = self.bell();
        work.hand_over(hal, &bell);
        // Behind the work, as Linux has it (`gen8_hwsched_reset_replay()`).
        work.hand_over_signals(hal, gmu, &bell, hal.now())
    }

    // ---- down ------------------------------------------------------------

    /// The orderly way down, step 1: accept no more work and wait for the
    /// core to go idle. Refused while submissions are outstanding.
    ///
    /// Then [`slumber`](Self::slumber), cut the power, and
    /// [`power_lost`](Self::power_lost). If either step fails, go on with
    /// [`abort`](Self::abort).
    pub async fn stop<H, W>(&mut self, hal: &H, work: &mut W) -> Result<()>
    where
        H: Sleep + Diag + ?Sized,
        W: Work,
    {
        if self.state == State::Running && work.is_busy() {
            return Err(Invalid::Busy.into());
        }
        self.begin(hal, State::Running)?;
        work.quiesce();
        // The last words of the ring come after its last fence.
        self.hold(hal).await?;
        let look = || match self.quiet() {
            Ok(quiet) => quiet.then_some(Ok(())),
            Err(e) => Some(Err(e)),
        };
        wait::until(hal, Wait::Drain, self.cfg.timeouts.command, look).await??;
        self.io.core.write(regs::RBBM_INT_0_MASK, RbbmInt0(0));
        self.release();
        self.enter(hal, State::Quiet);
        Ok(())
    }

    /// Step 2: the GMU takes back its votes and stops, and nothing reaches
    /// memory any more (`gen8_gmu_power_off()`). The caller then stops the
    /// clocks, cuts CX, and calls [`power_lost`](Self::power_lost).
    pub async fn slumber<H, D, const R: usize>(
        &mut self,
        hal: &H,
        gmu: &mut Gmu<'_, D, R>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        self.begin(hal, State::Quiet)?;
        let io = &self.io.gmu;
        let bound = self.cfg.timeouts.gmu;
        let features = &self.cfg.features;
        let lowest = match (features.collapse, features.min_bandwidth) {
            (None, _) => regs::IDLE_ACTIVE,
            (Some(_), false) => regs::IDLE_IFPC,
            (Some(_), true) => regs::IDLE_MINBW,
        };
        let settled = || {
            let level = io.read(regs::GMUCX_RPMH_POWER_STATE);
            let power = io.read(regs::GMUCX_GFX_PWR_CLK_STATUS);
            if let Err(e) = present(level).and_then(|_| present(power.0)) {
                return Some(Err(e));
            }
            let off = lowest == regs::IDLE_ACTIVE || !power.is_on();
            (level == lowest && off).then_some(Ok(()))
        };
        // linux: gen8_gmu_wait_for_lowest_idle()
        wait::until(hal, Wait::LowestIdle, bound, settled).await??;
        self.votes(hal, false).await?;
        // Or the GMU would be busy counting.
        io.write(regs::GMUCX_POWER_COUNTER_ENABLE, 0);
        let average = if self.votes_averages() {
            gmu.tables.average(0)
        } else {
            hfi::KEEP_AVERAGE
        };
        let level = u32::from(self.level.core) + 1;
        let bus = u32::from(self.level.memory) | average;
        let q = &mut gmu.queues;
        let sent = self.post(hal, q, &Message::slumber(level, bus))?;
        self.answer(hal, q, sent).await?.done()?;
        io.write(regs::GMUAO_AHB_FENCE_CTRL, 0);
        // The way down must not be cut short by the memory network going to
        // sleep (`gen8_gmu_notify_slumber()`).
        io.write(regs::GMUCX_CX_FALNEXT_INTF, 1);
        let (reg, busy) = (
            regs::GMUAO_GPU_CX_BUSY_STATUS,
            CxBusyStatus::CX_GX_CP_BUSY_IGN_AHB,
        );
        wait::bit(hal, Wait::GmuIdle, io, reg, busy, false, bound).await?;
        self.sleep_controller(hal).await?;
        // linux: gen8_halt_gbif()
        self.halt(hal, Wait::ClientHalt, false).await?;
        self.halt(hal, Wait::ArbHalt, false).await?;
        self.io.core.write(regs::GBIF_HALT, GbifHalt(0));
        self.silence_gmu(true);
        self.enter(hal, State::Off);
        Ok(())
    }

    /// Every set of votes has arrived (`gen8_complete_rpmh_votes()`).
    async fn votes<H: Sleep + Diag + ?Sized>(&self, hal: &H, forced: bool) -> Result<()> {
        for i in 0..regs::TCS_COUNT {
            let reg = regs::RSCC_TCS_DRV0_STATUS.at(i, regs::TCS_STRIDE);
            let bound = self.cfg.timeouts.votes;
            let idle = TcsStatus::IDLE;
            let sent = wait::bit(hal, Wait::Votes, &self.io.rscc, reg, idle, true, bound).await;
            check(hal, Wait::Votes, forced, sent)?;
        }
        Ok(())
    }

    /// One half of closing the bus. The registers are in CX.
    async fn halt<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        what: Wait,
        forced: bool,
    ) -> Result<()> {
        let core = &self.io.core;
        let bit = match what {
            Wait::ClientHalt => GbifHalt::CLIENT_HALT,
            _ => GbifHalt::ARB_HALT,
        };
        core.write(regs::GBIF_HALT, GbifHalt(0).with(bit, 1));
        let (ack, bound) = (regs::GBIF_HALT_ACK, self.cfg.timeouts.halt);
        let done = wait::bit(hal, what, core, ack, bit, true, bound).await;
        check(hal, what, forced, done)
    }

    /// The GMU goes into reset, and the resource controller takes back all
    /// it voted for (`gen8_rscc_sleep_sequence()`).
    async fn sleep_controller<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if !self.ran || self.slept {
            return Ok(());
        }
        let Windows { gmu, rscc, .. } = &self.io;
        gmu.write(regs::GMUCX_CM3_SYSRESET, 1);
        self.log_index = present(gmu.read(regs::GMUCX_GENERAL_9))?;
        let sleep = RsccControl(0).with(RsccControl::SLEEP, 1);
        gmu.write(regs::GMUAO_RSCC_CONTROL_REQ, sleep);
        let (reg, asleep) = (regs::RSCC_RSC_STATUS0_DRV0, RscStatus0::ASLEEP);
        let bound = self.cfg.timeouts.gmu;
        wait::bit(hal, Wait::RsccSleep, rscc, reg, asleep, true, bound).await?;
        gmu.write(regs::GMUAO_RSCC_CONTROL_REQ, RsccControl(0));
        self.slept = true;
        self.ran = false;
        Ok(())
    }

    /// Recovery, step 1: stop the microcode where it is and note where that
    /// was (`a8xx_recover()`). Allowed whenever CX has power, also after a
    /// step that failed or was cancelled. `None` if the core is off, and
    /// there is nothing to see.
    ///
    /// Then: terminate a stalled page fault in the SMMU,
    /// [`suspend`](Self::suspend), have GX turned off if asked,
    /// [`sleep`](Self::sleep), cut CX, [`power_lost`](Self::power_lost),
    /// [`Queue::settle`], power up, [`start`](Self::start),
    /// [`Queue::replay`].
    pub fn abort<H, W>(&mut self, hal: &H, work: &mut W) -> Result<Option<Capture>>
    where
        H: Diag + ?Sized,
        W: Work,
    {
        self.powered()?;
        work.quiesce();
        self.enter(hal, State::Unsettled);
        let core = &self.io.core;
        let capture = match Awake::hold(&self.io.gmu)? {
            None => None,
            Some(_awake) => {
                core.write(regs::RBBM_INT_0_MASK, RbbmInt0(0));
                let halt = SqeCntl(0).with(SqeCntl::ENABLE, 1).with(SqeCntl::HALT, 1);
                core.write(regs::CP_SQE_CNTL, halt);
                Some(Capture {
                    ring: (
                        core.read(regs::CP_RB_RPTR_BR),
                        core.read(regs::CP_RB_RPTR_BV),
                        core.read(regs::CP_RB_WPTR_GC),
                    ),
                    base: u64::from(core.read(regs::CP_RB_BASE_HI_GC)) << 32
                        | u64::from(core.read(regs::CP_RB_BASE_LO_GC)),
                    progress: self.streams(),
                    // Last: it answers for the reads before it.
                    status: present(core.read(regs::RBBM_STATUS))?,
                })
            }
        };
        self.enter(hal, State::Aborted);
        Ok(capture)
    }

    /// Step 2: the GMU goes into reset and the bus is closed
    /// (`gen8_gmu_pwrctrl_suspend()`). A part that times out is noted and
    /// the next one tried: the power goes in any case.
    pub async fn suspend<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        _: StallsTerminated,
    ) -> Result<CorePower> {
        self.begin(hal, State::Aborted)?;
        let Windows { core, gmu, .. } = &self.io;
        gmu.write(regs::GMUCX_CX_FALNEXT_INTF, 1);
        self.votes(hal, true).await?;
        gmu.write(regs::GMUAO_AHB_FENCE_STATUS_CLR, FenceStatus(7));
        gmu.write(regs::GMUAO_AHB_FENCE_CTRL, 0);
        gmu.write(regs::GMUCX_CM3_SYSRESET, 1);
        core.write(regs::GBIF_REINIT_ENABLE, 1);
        core.write(regs::GBIF_REINIT_DONE, ReinitDone(0));
        let (reg, bound) = (regs::GBIF_REINIT_DONE, self.cfg.timeouts.halt);
        let idle = ReinitDone::GX_IDLE;
        let done = wait::bit(hal, Wait::Reinit, core, reg, idle, true, bound).await;
        check(hal, Wait::Reinit, true, done)?;
        self.halt(hal, Wait::ArbHalt, true).await?;
        let power = gmu.read(regs::GMUCX_GFX_PWR_CLK_STATUS);
        present(power.0)?;
        self.enter(hal, State::Suspended);
        Ok(CorePower { on: power.is_on() })
    }

    /// Step 3: the resource controller takes back the GMU's votes. The
    /// caller then stops the clocks, cuts CX, and calls
    /// [`power_lost`](Self::power_lost).
    pub async fn sleep<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        // By value: what it says is good for one power-down.
        _: CorePower,
    ) -> Result<()> {
        self.begin(hal, State::Suspended)?;
        match self.sleep_controller(hal).await {
            // linux: gen8_gmu_pwrctrl_suspend() goes on after a timeout.
            Err(e @ Error::Timeout { .. }) => hw::ignore(hal, Wait::RsccSleep, Err::<(), _>(e)),
            other => other?,
        }
        self.silence_gmu(true);
        self.enter(hal, State::Off);
        Ok(())
    }

    /// CX is off, whoever took it and whatever was going on. This is the
    /// only way back to [`start`](Self::start).
    ///
    /// Address spaces that no outstanding submission needs may be retired
    /// from here on.
    pub fn power_lost<H, W>(&mut self, hal: &H, work: &mut W)
    where
        H: Diag + ?Sized,
        W: Work,
    {
        work.unplug();
        self.enter(hal, State::Asleep);
    }

    // ---- looking ---------------------------------------------------------

    /// Ticks of 19.2 MHz in which the core was busy, since the GMU started.
    /// Read it twice, with a clock, for a governor.
    pub fn busy_ticks(&self) -> Result<u64> {
        self.powered()?;
        wide(
            &self.io.gmu,
            regs::GMUCX_POWER_COUNTER_XOCLK_L_0,
            regs::GMUCX_POWER_COUNTER_XOCLK_H_0,
        )
    }

    /// Where the command processor is, for the
    /// [`Watchdog`](crate::Watchdog). All zeros while the core is collapsed.
    ///
    /// Not at the same time as [`IrqHandle::take_irq`]: that has the reason.
    pub fn progress(&self) -> Result<Progress> {
        self.powered()?;
        let Some(_awake) = Awake::hold(&self.io.gmu)? else {
            return Ok(Progress::default());
        };
        let progress = self.streams();
        // Last: it answers for the reads before it. What streams can write
        // does not decide whether the device is there.
        present(self.io.core.read(regs::RBBM_STATUS))?;
        Ok(progress)
    }

    /// The addresses are whatever a stream asked for.
    fn streams(&self) -> Progress {
        let r = |reg| self.io.core.read::<u32>(reg);
        let base = |lo, hi| u64::from(r(hi)) << 32 | u64::from(r(lo));
        let thread = |pipe| {
            self.point_at(pipe);
            Position {
                ib1: base(regs::CP_IB1_BASE_LO_PIPE, regs::CP_IB1_BASE_HI_PIPE),
                ib1_left: r(regs::CP_IB1_REM_SIZE_PIPE),
                ib2: base(regs::CP_IB2_BASE_LO_PIPE, regs::CP_IB2_BASE_HI_PIPE),
                ib2_left: r(regs::CP_IB2_REM_SIZE_PIPE),
            }
        };
        let (br, bv) = (thread(Pipe::Br), thread(Pipe::Bv));
        self.point_at(Pipe::None);
        Progress { br, bv }
    }

    /// Which unit caused a page fault. Ask while the fault is fresh, and not
    /// at the same time as [`IrqHandle::take_irq`].
    pub fn blame(&self, fault: &SmmuFault) -> Result<Block> {
        if !fault.is_cache() {
            return Ok(fault.block(0));
        }
        self.powered()?;
        let Some(_awake) = Awake::hold(&self.io.gmu)? else {
            return Ok(Block::Unknown);
        };
        let client = self.io.core.read(regs::UCHE_CLIENT_PF);
        present(self.io.core.read(regs::RBBM_STATUS))?;
        Ok(fault.block(client))
    }
}

/// `CP_SW_FAULT_STATUS_MASK_PIPE`.
const REFUSALS: CpPipeInt = CpPipeInt(0x07e8_3f7f);

/// Pass a wait's result on, or only note a timeout if `forced`.
#[allow(clippy::needless_pass_by_value)] // the value is spent here
fn check<H: Diag + ?Sized, T>(
    hal: &H,
    what: Wait,
    forced: bool,
    result: core::result::Result<T, wait::Waited<Wait>>,
) -> Result<()> {
    match result {
        // linux: gen8_gmu_pwrctrl_suspend(), which logs each and goes on.
        Err(e @ wait::Waited::TimedOut { .. }) if forced => {
            hw::ignore(hal, what, Err::<(), _>(e));
            Ok(())
        }
        Err(e) => Err(e.into()),
        Ok(_) => Ok(()),
    }
}

/// A 64-bit counter behind two registers.
fn wide<M: Mmio>(mmio: &M, lo: Reg<u32>, hi: Reg<u32>) -> Result<u64> {
    let mut high = present(mmio.read(hi))?;
    loop {
        let low = mmio.read(lo);
        let again = present(mmio.read(hi))?;
        if again == high {
            return Ok(u64::from(high) << 32 | u64::from(low));
        }
        high = again;
    }
}
