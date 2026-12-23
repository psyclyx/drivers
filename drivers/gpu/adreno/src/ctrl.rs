//! Power, bring-up, halt. Each public step is one rung of a ladder and ends
//! in something the hardware said.
use crate::chip::Write;
use crate::config::Config;
use crate::dvfs::{Sample, XO_HZ};
use crate::fault::{Block, Capture, Progress, SmmuFault};
use crate::irq::IrqHandle;
use crate::queue::{Doorbell, Queue, RB_CNTL};
use crate::regs::{
    self, GbifHalt, Gdscr, Gpr0Cntl, RbbmInt0, RbbmStatus, SPTPRAC_POWER_OFF, SPTPRAC_POWER_ON,
    SptpracClockControl, SptpracPwrClkStatus, SqeCntl, VbifGxResetStatus,
};
use crate::space::Table;
use crate::{Error, Fault, Invalid, Result, Wait, pm4};
use core::future::Future;
use hw::{Diag, DmaBuffer, Hal, Mmio, Reg, Sleep, lifecycle, wait};

/// Where the GPU is in its life. A step that fails or is cancelled leaves
/// [`Unsettled`](Self::Unsettled).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Power is off, or on with nothing done yet.
    Asleep,
    /// Registers answer and the clock runs.
    Identified,
    /// The shader core has power.
    Powered,
    /// Static registers are set.
    Configured,
    /// The microcode runs.
    Booted,
    /// It has left secure mode.
    Open,
    /// Submissions run.
    Running,
    /// Idle for good. The bus may be halted.
    Quiet,
    /// The microcode was stopped wherever it was.
    Aborted,
    /// Nothing reaches memory any more.
    Halted,
    /// The shader core is off. The caller cuts the rest.
    Off,
    /// A step is in progress or did not end well.
    Unsettled,
}

hw::staged! {
    State {
        Asleep => Attached,
        Identified => Handoff,
        Powered => Reset,
        Configured => Configured,
        Booted => Configured,
        Open => Configured,
        Running => Running,
        Quiet => Stopped,
        Aborted => Failed,
        Halted => Stopped,
        Off => Stopped,
        Unsettled => Failed,
    }
}

/// The caller's statement that no page fault holds a transaction: it has
/// called the SMMU driver's `terminate_stall` (or uses no stalling), after
/// the submissions ended or were aborted. A held transaction would keep the
/// bus from draining, and a reset would then cut off memory traffic.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StallsTerminated;

/// The next step belongs to whoever owns the GX power switch: set
/// [`BIT`](Self::BIT) in `GPU_CC_GX_GDSCR`, then pass this on to
/// [`Controller::power_off`].
#[derive(Debug, PartialEq, Eq)]
#[must_use = "have the owner of GX_GDSCR set the bit, then call power_off"]
pub struct RetainGx {
    /// The way down began with an abort: go on whatever happens.
    forced: bool,
}

impl RetainGx {
    /// `RETAIN_FF_ENABLE`: GX keeps its register contents when the shader
    /// core goes (`a6xx_gmu_sptprac_disable()`).
    pub const BIT: Gdscr = Gdscr(0).with(Gdscr::RETAIN_FF_ENABLE, 1);
}

/// How to leave secure mode. The platform decides; one is not a fallback
/// for the other.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SecureExit {
    /// The signed zap image is loaded and will clean up when asked.
    ZapLoaded,
    /// The secure firmware has no zap support and leaves the register open.
    /// Where that is wrong the write is ignored, and the first access to
    /// ordinary memory faults.
    TrustRegister,
}

/// The secure world said no.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Refused;

/// What [`Controller::start`] needs of the secure world, at the point in
/// the ladder where it needs it.
pub trait SecureWorld {
    /// Let the command processor write context bank 0
    /// (`kgsl_program_smmu_aperture()`): SIP service `0x0c`, command
    /// `0x1b`, arguments [`APERTURE`]. Once per power-up.
    fn open_aperture(&mut self) -> impl Future<Output = core::result::Result<(), Refused>>;

    /// Load, authenticate and start the zap image, PAS id [`ZAP_PAS`]. The
    /// image stays resident, so once per boot of the phone is enough.
    /// Called only after the microcode runs.
    fn load_zap(&mut self) -> impl Future<Output = core::result::Result<SecureExit, Refused>>;
}

/// Arguments of the aperture call for context bank 0.
pub const APERTURE: [u32; 4] = [0xffff_0000, u32::MAX, u32::MAX, u32::MAX];
/// Peripheral id of the zap image.
pub const ZAP_PAS: u32 = 13;

/// What the first fence stores. Any value but 0.
const PROBE: u32 = 0x0619_0001;

/// The GPU's registers.
#[derive(Debug)]
pub struct Controller<M> {
    core: M,
    wrapper: M,
    cfg: Config,
    state: State,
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
    /// Touches nothing. `core` is the first [`CORE_LEN`](regs::CORE_LEN)
    /// bytes of the GPU, `wrapper` the [`WRAPPER_LEN`](regs::WRAPPER_LEN)
    /// bytes from [`WRAPPER_BASE`](regs::WRAPPER_BASE), which end where the
    /// GPU clock controller begins.
    pub const fn new(core: M, wrapper: M, cfg: Config) -> Self {
        Self {
            core,
            wrapper,
            cfg,
            state: State::Asleep,
        }
    }

    /// Give the register windows back.
    pub fn into_parts(self) -> (M, M) {
        (self.core, self.wrapper)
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

    /// For the interrupt handler.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            core: self.core.clone(),
            taken: self.cfg.chip.interrupts,
        }
    }

    /// For the context that submits.
    #[must_use]
    pub fn doorbell(&self) -> Doorbell<M>
    where
        M: Clone,
    {
        Doorbell(self.core.clone())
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

    const fn powered(&self) -> Result<()> {
        match self.state {
            State::Asleep | State::Off => Err(Error::Invalid(Invalid::Asleep)),
            _ => Ok(()),
        }
    }

    // ---- the ladder ------------------------------------------------------

    /// All rungs. The caller has turned on the rails, both GDSCs, the
    /// clocks and the bus vote, and has started the SMMU with `kernel` in
    /// context bank 0.
    pub async fn start<H, D, W, const N: usize, const S: usize>(
        &mut self,
        hal: &H,
        queue: &mut Queue<D, N, S>,
        kernel: Table,
        world: &mut W,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        W: SecureWorld,
        M: Clone,
    {
        self.identify(hal).await?;
        self.power_on(hal).await?;
        self.configure(hal)?;
        world.open_aperture().await.map_err(|_| Fault::Aperture)?;
        self.boot(hal, queue, kernel).await?;
        let exit = world.load_zap().await.map_err(|_| Fault::Zap)?;
        self.leave_secure(hal, queue, exit).await?;
        self.first_fence(hal, queue).await
    }

    /// Rung 1: the always-on counter runs at 19.2 MHz. Proves the register
    /// clock, the GX domain and the timer clock.
    pub async fn identify<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.begin(hal, State::Asleep)?;
        // Clock reads on both sides of each counter read, so that being
        // descheduled in between cannot look like a wrong rate.
        let read = || Ok::<_, Error>((hal.now(), self.always_on()?, hal.now()));
        let (before, first, after) = read()?;
        wait::delay(hal, self.cfg.timeouts.measure).await;
        let (then, second, now) = read()?;
        let ticks = second.wrapping_sub(first);
        let expect = |d: core::time::Duration| d.as_nanos() * u128::from(XO_HZ) / 1_000_000_000;
        let (least, most) = (expect(then.since(after)), expect(now.since(before)));
        // A tenth either way, and one tick of rounding at each end.
        let t = u128::from(ticks);
        if t + 2 < least * 9 / 10 || t > most * 11 / 10 + 2 {
            let micros = now.since(before).as_micros() as u64;
            return Err(Fault::Counter { ticks, micros }.into());
        }
        lifecycle::enter(hal, &mut self.state, State::Identified);
        Ok(())
    }

    /// Rung 2: the shader core reports power
    /// (`a6xx_holi_gmu_sptprac_enable()`). Upstream ignores a timeout here;
    /// the writes that follow would then go nowhere.
    pub async fn power_on<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.begin(hal, State::Identified)?;
        self.wrapper
            .write(regs::GMU_GX_SPTPRAC_POWER_CONTROL, SPTPRAC_POWER_ON);
        let on = SptpracPwrClkStatus::SPTPRAC_GDSC_POWER_ON;
        self.shader(hal, Wait::ShaderOn, on, false).await?;
        lifecycle::enter(hal, &mut self.state, State::Powered);
        Ok(())
    }

    async fn shader<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        what: Wait,
        bit: hw::bits::Field<u32>,
        forced: bool,
    ) -> Result<()> {
        let status = regs::GMU_SPTPRAC_PWR_CLK_STATUS;
        let bound = self.cfg.timeouts.shader;
        let done = wait::bit(hal, what, &self.wrapper, status, bit, true, bound);
        check(hal, what, forced, done.await)
    }

    /// Rung 3: static registers (`a6xx_start()`). Ends in no
    /// acknowledgement, because registers may leave bits unimplemented; see
    /// [`mismatches`](Self::mismatches).
    pub fn configure<H: Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.begin(hal, State::Powered)?;
        let core = &self.core;
        // The last halt is still in force after a warm start.
        core.write(regs::GBIF_HALT, GbifHalt(0));
        core.write(regs::RBBM_GPR0_CNTL, Gpr0Cntl(0));
        present(core.read(regs::GBIF_HALT).0)?;
        core.write(regs::RBBM_INT_0_MASK, RbbmInt0(0));
        self.put(self.cfg.chip.statics);
        self.count_busy();
        for (i, span) in self.cfg.chip.protect.iter().enumerate() {
            if i == 0 {
                core.write(
                    regs::CP_PROTECT_CNTL,
                    regs::CpProtectCntl(0)
                        .with(regs::CpProtectCntl::ACCESS_PROT_EN, 1)
                        .with(regs::CpProtectCntl::ACCESS_FAULT_ON_VIOL_EN, 1)
                        .with(regs::CpProtectCntl::LAST_SPAN_INF_RANGE, 1),
                );
            }
            let value = span.encode().expect("checked when the table was built");
            core.write(regs::CP_PROTECT_REG.at(i, 4), value);
        }
        self.gate_clocks();
        // None of the writes above would have noticed a device that left.
        present(core.read(regs::RBBM_CLOCK_CNTL))?;
        lifecycle::enter(hal, &mut self.state, State::Configured);
        Ok(())
    }

    fn put(&self, writes: &[Write]) {
        for w in writes {
            self.core.write(Reg::<u32>::new(w.offset), w.value);
        }
    }

    /// Count the time in which any block is busy (`a6xx_start()`, with the
    /// field cleared before it is set, which the vendor gets wrong).
    fn count_busy(&self) {
        let w = &self.wrapper;
        w.write(regs::GPU_GMU_AO_GPU_CX_BUSY_MASK, 0xff00_0000);
        w.modify(regs::GMU_CX_GMU_POWER_COUNTER_SELECT_0, |v| {
            v & !0xff | 0x20
        });
        w.write(regs::GMU_CX_GMU_POWER_COUNTER_ENABLE, 1);
    }

    /// `a6xx_hwcg_set()`. The SP clock must stand still while its gating
    /// changes.
    fn gate_clocks(&self) {
        let sp_clock = |on: u32| {
            self.wrapper
                .modify(regs::GPU_GMU_GX_SPTPRAC_CLOCK_CONTROL, |v| {
                    v.with(SptpracClockControl::SP_CLOCK_ON, on)
                });
        };
        sp_clock(0);
        self.put(self.cfg.chip.gating);
        // Gating of the bus side of the L2. The mask and the value do not
        // overlap in the vendor's source; this is what that amounts to.
        self.core
            .modify(regs::UCHE_GBIF_GX_CONFIG, |v| v & !0x7_0000 | 2);
        sp_clock(1);
        self.core
            .write(regs::RBBM_CLOCK_CNTL, self.cfg.chip.gating_on);
    }

    /// Compare the static registers with what [`configure`](Self::configure)
    /// wrote, for a first run on silicon. A difference is not an error:
    /// chips leave bits unimplemented.
    pub fn mismatches(&self, mut report: impl FnMut(Write, u32)) -> Result<()> {
        self.powered()?;
        for w in self.cfg.chip.statics.iter().chain(self.cfg.chip.gating) {
            let read = self.core.read(Reg::<u32>::new(w.offset));
            if read != w.value {
                report(*w, read);
            }
        }
        Ok(())
    }

    /// Rung 4: the microcode starts, runs `CP_ME_INIT` and goes idle
    /// (`a6xx_rb_start()`, `a6xx_cp_init()`). Proves the SMMU, the kernel's
    /// mappings and the microcode.
    ///
    /// The aperture of context bank 0 should be open by now, though only the
    /// first switch to another space needs it.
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
        if self.state != State::Configured {
            return Err(Invalid::State.into());
        }
        queue.restart(kernel)?;
        self.begin(hal, State::Configured)?;
        let core = &self.core;
        core.write(regs::RBBM_INT_CLEAR_CMD, RbbmInt0(u32::MAX));
        for (lo, hi, va) in [
            (
                regs::CP_SQE_INSTR_BASE_LO,
                regs::CP_SQE_INSTR_BASE_HI,
                queue.microcode_va(),
            ),
            (regs::CP_RB_BASE, regs::CP_RB_BASE_HI, queue.ring_va()),
            (
                regs::CP_RB_RPTR_ADDR_LO,
                regs::CP_RB_RPTR_ADDR_HI,
                queue.shadow_va(),
            ),
        ] {
            core.write(lo, va as u32);
            core.write(hi, (va >> 32) as u32);
        }
        core.write(regs::CP_RB_CNTL, regs::CpRbCntl(RB_CNTL));
        // The microcode and the cleared shadow before the engine that reads
        // and writes them.
        hal.fence(hw::Fence::DmaWrite);
        core.write(regs::CP_RB_WPTR, 0);
        core.write(regs::CP_SQE_CNTL, SqeCntl(0).with(SqeCntl::ENABLE, 1));
        queue.command(hal, &self.doorbell(), pm4::me_init());
        self.idle(hal, queue, Wait::Boot).await?;
        lifecycle::enter(hal, &mut self.state, State::Booted);
        Ok(())
    }

    /// Rung 5: ordinary memory is accessible. The zap image, if the platform
    /// has one, must have been loaded after [`boot`](Self::boot).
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
        self.begin(hal, State::Booted)?;
        let bell = self.doorbell();
        let [on, yes] = pm4::protected_mode(true);
        match exit {
            SecureExit::ZapLoaded => {
                let [leave, zero] = pm4::leave_secure();
                queue.command(hal, &bell, [leave, zero, on, yes]);
            }
            SecureExit::TrustRegister => {
                self.core.write(regs::RBBM_SECVID_TRUST_CNTL, 0);
                queue.command(hal, &bell, [on, yes]);
            }
        }
        self.idle(hal, queue, Wait::Secure).await?;
        lifecycle::enter(hal, &mut self.state, State::Open);
        Ok(())
    }

    /// Rung 6: a cache flush stores a value and raises the interrupt line.
    /// Submissions are accepted from here on.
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
        self.core
            .write(regs::RBBM_INT_0_MASK, self.cfg.chip.interrupts);
        let fence = pm4::fence(queue.probe_va(), PROBE, true);
        queue.command(hal, &self.doorbell(), fence);
        // The registers first: memory does not say that the device has left.
        self.idle(hal, queue, Wait::Fence).await?;
        let done = || (queue.probe() == PROBE).then_some(());
        wait::until(hal, Wait::Fence, self.cfg.timeouts.command, done).await?;
        queue.live = true;
        lifecycle::enter(hal, &mut self.state, State::Running);
        Ok(())
    }

    /// Wait until the kernel's packets are consumed and nothing is busy
    /// (`a6xx_rb_start()`, `a619_holi_hw_isidle()`). An error the command
    /// processor reports ends the wait early.
    async fn idle<H, D, const N: usize, const S: usize>(
        &self,
        hal: &H,
        queue: &mut Queue<D, N, S>,
        what: Wait,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        let look = || match self.quiet() {
            Ok(quiet) => (queue.drained(hal) && quiet).then_some(Ok(())),
            Err(e) => Some(Err(e)),
        };
        wait::until(hal, what, self.cfg.timeouts.command, look).await?
    }

    /// Nothing busy and no hang reported.
    fn quiet(&self) -> Result<bool> {
        let causes = RbbmInt0(present(self.core.read(regs::RBBM_INT_0_STATUS).0)?);
        if causes.is_set(RbbmInt0::CP_HW_ERROR) {
            let status = present(self.core.read(regs::CP_INTERRUPT_STATUS).0)?;
            return Err(Fault::Microcode { status }.into());
        }
        let status = self.status()?;
        // This very read keeps the first bit set.
        let busy = status.without(RbbmStatus::CP_AHB_BUSY_CX_MASTER).0 != 0;
        Ok(!busy && !causes.is_set(RbbmInt0::RBBM_HANG_DETECT))
    }

    // ---- down ------------------------------------------------------------

    /// The orderly way down, step 1: accept no more work and wait for the
    /// core to go idle. Refused while submissions are outstanding.
    ///
    /// Then: [`halt`](Self::halt), [`power_off`](Self::power_off), cut the
    /// power, [`power_lost`](Self::power_lost).
    pub async fn stop<H, D, const N: usize, const S: usize>(
        &mut self,
        hal: &H,
        queue: &mut Queue<D, N, S>,
    ) -> Result<()>
    where
        H: Sleep + Diag + ?Sized,
        D: DmaBuffer,
    {
        if self.state == State::Running && queue.outstanding() > 0 {
            return Err(Invalid::Busy.into());
        }
        self.begin(hal, State::Running)?;
        queue.live = false;
        let look = || match self.quiet() {
            Ok(quiet) => quiet.then_some(Ok(())),
            Err(e) => Some(Err(e)),
        };
        wait::until(hal, Wait::Drain, self.cfg.timeouts.drain, look).await??;
        self.core.write(regs::RBBM_INT_0_MASK, RbbmInt0(0));
        lifecycle::enter(hal, &mut self.state, State::Quiet);
        Ok(())
    }

    /// Recovery, step 1: stop the microcode where it is and note where that
    /// was (`a6xx_recover()`). Allowed whenever the registers have power,
    /// also after a step that failed or was cancelled.
    ///
    /// Then: terminate a stalled page fault in the SMMU,
    /// [`halt`](Self::halt), [`power_off`](Self::power_off), cut the power,
    /// [`power_lost`](Self::power_lost), [`Queue::settle`], power up,
    /// [`start`](Self::start), [`Queue::replay`].
    pub fn abort<H, D, const N: usize, const S: usize>(
        &mut self,
        hal: &H,
        queue: &mut Queue<D, N, S>,
    ) -> Result<Capture>
    where
        H: Diag + ?Sized,
        D: DmaBuffer,
    {
        self.powered()?;
        queue.live = false;
        lifecycle::enter(hal, &mut self.state, State::Unsettled);
        let core = &self.core;
        core.write(regs::RBBM_INT_0_MASK, RbbmInt0(0));
        core.write(
            regs::CP_SQE_CNTL,
            SqeCntl(0).with(SqeCntl::ENABLE, 1).with(SqeCntl::HALT, 1),
        );
        let capture = Capture {
            status3: core.read(regs::RBBM_STATUS3),
            ring: (core.read(regs::CP_RB_RPTR), core.read(regs::CP_RB_WPTR)),
            announced: core.read(regs::CP_SCRATCH_REG.at(2, 4)),
            progress: self.streams(),
            // Last: it answers for the reads before it.
            status: self.status()?.0,
        };
        lifecycle::enter(hal, &mut self.state, State::Aborted);
        Ok(capture)
    }

    /// Step 2 of both ways down: drain and close the bus
    /// (`a6xx_clear_pending_transactions()`). It stays closed until the
    /// next [`configure`](Self::configure).
    ///
    /// After [`abort`](Self::abort) a part that times out is noted and the
    /// next one tried: the power goes in any case. After
    /// [`stop`](Self::stop) it is an error.
    pub async fn halt<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        _: StallsTerminated,
    ) -> Result<RetainGx> {
        let forced = self.state == State::Aborted;
        let from = if forced { State::Aborted } else { State::Quiet };
        self.begin(hal, from)?;
        let core = &self.core;
        let bound = self.cfg.timeouts.halt;
        // Not `RBBM_GBIF_HALT`: on this chip nothing answers it.
        core.write(regs::RBBM_GPR0_CNTL, Gpr0Cntl(0).with(Gpr0Cntl::HALT, 0xf));
        let gx = wait::field(
            hal,
            Wait::GxHalt,
            core,
            regs::RBBM_VBIF_GX_RESET_STATUS,
            VbifGxResetStatus::HALT_ACK,
            0xf,
            bound,
        );
        check(hal, Wait::GxHalt, forced, gx.await)?;
        for (what, bit) in [
            (Wait::ClientHalt, GbifHalt::CLIENT_HALT),
            (Wait::ArbHalt, GbifHalt::ARB_HALT),
        ] {
            core.write(regs::GBIF_HALT, GbifHalt(0).with(bit, 1));
            let ack = wait::bit(hal, what, core, regs::GBIF_HALT_ACK, bit, true, bound);
            check(hal, what, forced, ack.await)?;
        }
        lifecycle::enter(hal, &mut self.state, State::Halted);
        Ok(RetainGx { forced })
    }

    /// Step 3 of both ways down: the shader core goes off. The caller then
    /// drops the bus vote, stops the clocks and cuts GX, and after an
    /// [`abort`](Self::abort) CX as well, and says so with
    /// [`power_lost`](Self::power_lost).
    ///
    /// As in [`halt`](Self::halt), a timeout is only noted after an abort:
    /// cutting GX takes the shader core with it. After an orderly stop it is
    /// an error, and the way on is an abort.
    pub async fn power_off<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        // By value: the promise is good for one power-down.
        retain: RetainGx,
    ) -> Result<()> {
        self.begin(hal, State::Halted)?;
        self.wrapper
            .write(regs::GMU_GX_SPTPRAC_POWER_CONTROL, SPTPRAC_POWER_OFF);
        let off = SptpracPwrClkStatus::SPTPRAC_GDSC_POWER_OFF;
        self.shader(hal, Wait::ShaderOff, off, retain.forced)
            .await?;
        lifecycle::enter(hal, &mut self.state, State::Off);
        Ok(())
    }

    /// The power is gone, whoever took it and whatever was going on. This is
    /// the only way back to [`start`](Self::start), because the command
    /// processor needs a reset between two boots.
    ///
    /// Address spaces that no outstanding submission needs may be retired
    /// from here on.
    pub fn power_lost<H, D, const N: usize, const S: usize>(
        &mut self,
        hal: &H,
        queue: &mut Queue<D, N, S>,
    ) where
        H: Diag + ?Sized,
        D: DmaBuffer,
    {
        queue.unplug();
        lifecycle::enter(hal, &mut self.state, State::Asleep);
    }

    // ---- looking ---------------------------------------------------------

    /// `CP_ALWAYS_ON_COUNTER`. The GMU's counter does not run on this chip.
    fn always_on(&self) -> Result<u64> {
        wide(
            &self.core,
            regs::CP_ALWAYS_ON_COUNTER_LO,
            regs::CP_ALWAYS_ON_COUNTER_HI,
        )
    }

    /// Busy and total time, for [`dvfs`](crate::dvfs).
    pub fn sample(&self) -> Result<Sample> {
        self.powered()?;
        Ok(Sample {
            busy: wide(
                &self.wrapper,
                regs::GMU_CX_GMU_POWER_COUNTER_XOCLK_0_L,
                regs::GMU_CX_GMU_POWER_COUNTER_XOCLK_0_H,
            )?,
            total: self.always_on()?,
        })
    }

    /// Where the command processor is, for the
    /// [`Watchdog`](crate::Watchdog).
    pub fn progress(&self) -> Result<Progress> {
        self.powered()?;
        let progress = self.streams();
        // Last: it answers for the reads before it.
        self.status()?;
        Ok(progress)
    }

    /// Whether the device is there is decided here and not from registers
    /// that a user stream has a say in: it can put all ones in those.
    fn status(&self) -> Result<RbbmStatus> {
        present(self.core.read(regs::RBBM_STATUS).0).map(RbbmStatus)
    }

    /// `a6xx_progress()`. The addresses are whatever a stream asked for, in
    /// the case of the second level unchecked.
    fn streams(&self) -> Progress {
        let r = |reg| self.core.read::<u32>(reg);
        let base = |lo, hi| u64::from(r(hi)) << 32 | u64::from(r(lo));
        let queued = self.core.read(regs::CP_ROQ_AVAIL_IB1);
        Progress {
            ib1: base(regs::CP_IB1_BASE, regs::CP_IB1_BASE_HI),
            // Words already fetched have still to run.
            ib1_left: r(regs::CP_IB1_REM_SIZE).wrapping_add(queued.get(regs::RoqAvail::REM)),
            ib2: base(regs::CP_IB2_BASE, regs::CP_IB2_BASE_HI),
            ib2_left: r(regs::CP_IB2_REM_SIZE),
        }
    }

    /// Which unit caused a page fault. Ask while the fault is fresh.
    pub fn blame(&self, fault: &SmmuFault) -> Result<Block> {
        let client = if fault.is_cache() {
            self.powered()?;
            let client = self.core.read(regs::UCHE_CLIENT_PF);
            // Streams can write that register.
            self.status()?;
            client
        } else {
            0
        };
        Ok(fault.block(client))
    }
}

/// Pass a wait's result on, or only note a timeout if `forced`.
#[allow(clippy::needless_pass_by_value)] // the value is spent here
fn check<H: Diag + ?Sized, T>(
    hal: &H,
    what: Wait,
    forced: bool,
    result: core::result::Result<T, wait::Waited<Wait>>,
) -> Result<()> {
    match result {
        // linux: a6xx_clear_pending_transactions(), whose callers go on to
        // reset the GPU after a timeout, and a6xx_sptprac_disable(), which
        // only logs one.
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
