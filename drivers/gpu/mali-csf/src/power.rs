//! [`Gpu`]: reset, L2 power and the one cache-flush channel.
//!
//! # The flush channel
//!
//! The GPU runs one flush at a time and signals its end in one bit, so the
//! channel has one owner, and the interrupt handler leaves that bit alone.
//! A flush only counts for data that was already in the caches when it
//! started. That is what a [`Mark`] records: "what stopped before now".
//! There is one kind of flush, write back and drop L2 and the load/store
//! caches, because it serves every purpose here: saved state must reach
//! memory, and no stale line may survive into the next use of a page.

use crate::chip::Chip;
use crate::config::Config;
use crate::error::{Error, Fault, Invalid, Result, Wait};
use crate::regs::{self, GpuIrq, GpuStatus, JobIrq, L2Config, L2MmuConfig, MmuIrq, command};
use hw::{Diag, Mmio, Sleep, wait};

/// What the driver may do with the registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Power {
    /// Nothing. An access could hang the bus.
    Off,
    /// The rails are up. Nothing else is known.
    Rails,
    /// Reset and configured. L2 is off.
    Reset,
    /// L2 is on: caches, MMU and MCU work.
    L2,
}

/// How a reset ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use = "if the rails must be cycled, nothing works until they are"]
pub enum Escalation {
    /// It worked.
    Done,
    /// Neither kind of reset worked. Turn both rails off and on, call
    /// `power_lost`, and try again. If that fails too, the GPU is lost.
    CycleRails,
}

/// A moment in the life of the caches.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Mark {
    flushes: u64,
    resets: u32,
}

/// A running flush.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use = "poll it to its end"]
pub(crate) struct Flushing(u64);

/// Configuration registers as the reset left them, with this driver's
/// changes. Captured once and written after every reset.
///
/// linux: kbase `kbase_pm_hw_issues_detect()`
#[derive(Debug, Clone, Copy)]
struct Defaults {
    csf: u32,
    shader: u32,
    tiler: u32,
    l2_mmu: L2MmuConfig,
}

/// The interrupts enabled while nothing else is going on. Core power
/// belongs to the MCU, so its transitions are nobody's news here.
pub(crate) const RESTING: GpuIrq = GpuIrq(1 << 0 | 1 << 1);
const CLEANED: GpuIrq = GpuIrq(1 << 17);

/// Reset, L2 and caches.
#[derive(Debug)]
pub(crate) struct Gpu<M> {
    pub(crate) regs: M,
    cfg: Config,
    power: Power,
    chip: Option<Chip>,
    defaults: Option<Defaults>,
    /// Flushes started and finished.
    started: u64,
    finished: u64,
    running: bool,
    resets: u32,
    /// See [`busy`](Self::busy).
    busy: bool,
}

impl<M: Mmio> Gpu<M> {
    /// Touches nothing.
    pub(crate) const fn new(regs: M, cfg: &Config) -> Self {
        Self {
            regs,
            cfg: *cfg,
            power: Power::Off,
            chip: None,
            defaults: None,
            started: 0,
            finished: 0,
            running: false,
            resets: 0,
            busy: false,
        }
    }

    /// What may be touched.
    #[must_use]
    pub(crate) const fn power(&self) -> Power {
        self.power
    }
    /// May the GPU still use memory it was ever told of? From the moment the
    /// firmware is about to start until a reset was seen to finish, or the
    /// power was lost. Being on the way to either does not count: that is
    /// when a dropped future leaves everybody guessing.
    #[must_use]
    pub(crate) const fn busy(&self) -> bool {
        self.busy
    }
    /// The firmware is about to start.
    pub(crate) const fn engage(&mut self) {
        self.busy = true;
    }
    /// What `identify` found.
    #[must_use]
    pub(crate) const fn chip(&self) -> Option<&Chip> {
        self.chip.as_ref()
    }

    /// The caller has turned the rails on. Registers may be used.
    pub(crate) const fn powered(&mut self) {
        if matches!(self.power, Power::Off) {
            self.power = Power::Rails;
        }
    }
    /// Back from a rest during which the rails stayed on: the configuration
    /// is in place and L2 is off. So are the firmware's page tables in slot
    /// 0, which L2 will bring back to life.
    pub(crate) const fn still_configured(&mut self) {
        if matches!(self.power, Power::Rails) {
            self.power = Power::Reset;
            self.busy = true;
        }
    }
    /// The rails are off, or are about to be: no register is touched until
    /// [`powered`](Self::powered). What the caches held is gone.
    pub(crate) const fn power_lost(&mut self) {
        self.power = Power::Off;
        self.busy = false;
        self.caches_gone();
    }

    const fn caches_gone(&mut self) {
        self.running = false;
        self.resets = self.resets.wrapping_add(1);
    }

    pub(crate) fn need(&self, power: Power) -> Result<()> {
        if self.power == Power::Off {
            Err(Invalid::Asleep.into())
        } else if self.power < power {
            Err(Invalid::State.into())
        } else {
            Ok(())
        }
    }

    /// Read who the GPU is. Changes nothing on it.
    pub(crate) fn identify(&mut self) -> Result<Chip> {
        self.need(Power::Rails)?;
        let chip = Chip::read(&self.regs)?;
        self.chip = Some(chip);
        Ok(chip)
    }

    // ---- reset -------------------------------------------------------------

    /// Mask and clear every interrupt.
    pub(crate) fn mask_irqs(&self) {
        self.regs.write(regs::JOB_IRQ_MASK, JobIrq(0));
        self.regs.write(regs::MMU_IRQ_MASK, MmuIrq(0));
        self.regs.write(regs::GPU_IRQ_MASK, GpuIrq(0));
        self.regs.write(regs::JOB_IRQ_CLEAR, JobIrq(!0));
        self.regs.write(regs::MMU_IRQ_CLEAR, MmuIrq(!0));
        self.regs.write(regs::GPU_IRQ_CLEAR, GpuIrq(!0));
    }

    /// Reset the GPU and configure it. Everything on it stops, every cache
    /// is lost, L2 is off afterwards and all interrupts are masked.
    ///
    /// A soft reset finishes bus traffic first. Should it hang, a hard one
    /// does not wait for that, and after that only the rails are left,
    /// which are the caller's.
    ///
    /// linux: kbase `kbase_pm_do_reset()`, `kbase_pm_init_hw()`;
    /// `panthor_gpu_soft_reset()` stops at the first step.
    pub(crate) async fn reset<H: Sleep + Diag>(&mut self, hal: &H) -> Result<Escalation> {
        self.need(Power::Rails)?;
        // Whatever comes of this, L2 and its contents no longer count.
        self.power = Power::Rails;
        self.caches_gone();
        self.mask_irqs();
        let soft = self.try_reset(hal, Wait::Reset, command::SOFT_RESET).await;
        match soft {
            Ok(()) => {}
            Err(Error::Timeout { .. }) => {
                // linux: kbase tries the hard reset after any soft timeout
                hw::ignore(hal, Wait::Reset, soft);
                let hard = self
                    .try_reset(hal, Wait::HardReset, command::HARD_RESET)
                    .await;
                match hard {
                    Ok(()) => {}
                    Err(Error::Timeout { .. }) => {
                        // linux: kbase gpu_pm_hw_reset() cycles the rails
                        hw::ignore(hal, Wait::HardReset, hard);
                        return Ok(Escalation::CycleRails);
                    }
                    Err(e) => return Err(e),
                }
            }
            Err(e) => return Err(e),
        }
        self.busy = false;
        self.regs.write(regs::GPU_IRQ_MASK, GpuIrq(0));
        self.regs.write(regs::GPU_IRQ_CLEAR, GpuIrq(!0));
        self.configure()?;
        self.power = Power::Reset;
        Ok(Escalation::Done)
    }

    async fn try_reset<H: Sleep + Diag>(
        &self,
        hal: &H,
        what: Wait,
        how: regs::GpuCmd,
    ) -> Result<()> {
        // The interrupt must be enabled before the command, or its end is
        // never seen and a good reset looks like a failed one.
        // linux: kbase kbase_pm_do_reset(), b/290409680
        let done = GpuIrq(0).with(GpuIrq::RESET_COMPLETED, 1);
        self.regs.write(regs::GPU_IRQ_CLEAR, done);
        self.regs.write(regs::GPU_IRQ_MASK, done);
        self.regs.write(regs::GPU_CMD, how);
        wait::bit(
            hal,
            what,
            &self.regs,
            regs::GPU_IRQ_RAWSTAT,
            GpuIrq::RESET_COMPLETED,
            true,
            self.cfg.timeouts.reset,
        )
        .await?;
        Ok(())
    }

    /// linux: kbase `kbase_pm_hw_issues_apply()`,
    /// `kbase_cache_set_coherency_mode()`, `kbase_pm_init_hw()`
    fn configure(&mut self) -> Result<()> {
        if self
            .regs
            .read(regs::GPU_STATUS)
            .is_set(GpuStatus::PROTM_ACTIVE)
        {
            return Err(if self.regs.read(regs::GPU_ID).is_all_ones() {
                Error::Gone
            } else {
                Fault::ProtectedMode.into()
            });
        }
        let m = &self.regs;
        let d = *self.defaults.get_or_insert_with(|| Defaults {
            csf: m.read(regs::CSF_CONFIG),
            shader: m.read(regs::SHADER_CONFIG),
            tiler: m.read(regs::TILER_CONFIG),
            l2_mmu: m
                .read(regs::L2_MMU_CONFIG)
                .without(L2MmuConfig::LIMIT_EXTERNAL_READS)
                .without(L2MmuConfig::LIMIT_EXTERNAL_WRITES),
        });
        m.write(regs::CSF_CONFIG, d.csf);
        m.write(regs::SHADER_CONFIG, d.shader);
        m.write(regs::TILER_CONFIG, d.tiler);
        m.write(regs::L2_MMU_CONFIG, d.l2_mmu);
        // Nothing on this chip is coherent with the CPU.
        m.write(regs::GPU_COHERENCY_PROTOCOL, regs::coherency::NONE);
        Ok(())
    }

    // ---- L2 ----------------------------------------------------------------

    /// Turn on every L2 group. The slice hash is latched as it comes on and
    /// lost with every reset, so it is written each time.
    ///
    /// linux: kbase `kbase_pm_l2_config_override()`;
    /// `panthor_gpu_l2_config_set()`, `panthor_gpu_l2_power_on()`
    pub(crate) async fn l2_on<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        self.need(Power::Reset)?;
        if self.power == Power::L2 {
            return Ok(());
        }
        let present = self.chip.ok_or(Invalid::State)?.l2;
        for (i, hash) in self.cfg.asn_hash.iter().enumerate() {
            self.regs.write(regs::GPU_ASN_HASH.at(i, 4), *hash);
        }
        self.regs.modify(regs::GPU_L2_CONFIG, |c| {
            c.with(L2Config::ASN_HASH_ENABLE, 1)
        });
        self.regs.write(regs::L2_PWRON, present);
        let regs = &self.regs;
        wait::until(hal, Wait::L2On, self.cfg.timeouts.l2, || {
            let (ready, moving) = (regs.read(regs::L2_READY), regs.read(regs::L2_PWRTRANS));
            if ready == u64::MAX && moving == u64::MAX {
                return Some(Err(Error::Gone));
            }
            (ready & present == present && moving & present == 0).then_some(Ok(()))
        })
        .await??;
        self.power = Power::L2;
        Ok(())
    }

    /// Turn L2 off. Flush first: this does not promise that what the caches
    /// hold survives. A failure needs a reset.
    ///
    /// linux: `panthor_gpu_l2_power_off()`; kbase `wait_for_l2_power_off()`
    pub(crate) async fn l2_off<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        self.need(Power::Reset)?;
        if self.power == Power::Reset {
            return Ok(());
        }
        let present = self.chip.ok_or(Invalid::State)?.l2;
        // From here until it is known to be off, nothing may rely on it, not
        // even to flush it. Whoever drops this needs a reset.
        self.power = Power::Rails;
        self.regs.write(regs::L2_PWROFF, present);
        let regs = &self.regs;
        wait::until(hal, Wait::L2Off, self.cfg.timeouts.l2, || {
            let busy = regs.read(regs::L2_READY) | regs.read(regs::L2_PWRTRANS);
            if busy == u64::MAX {
                return Some(Err(Error::Gone));
            }
            (busy == 0).then_some(Ok(()))
        })
        .await??;
        self.power = Power::Reset;
        self.caches_gone();
        Ok(())
    }

    // ---- flushes -----------------------------------------------------------

    /// Remember now. Data the GPU wrote before is [`saved`](Self::saved)
    /// once a later flush has finished.
    #[must_use]
    pub(crate) const fn mark(&self) -> Mark {
        Mark {
            flushes: self.started,
            resets: self.resets,
        }
    }
    /// Has everything written before `mark` reached memory?
    #[must_use]
    pub(crate) const fn saved(&self, mark: Mark) -> bool {
        self.resets == mark.resets && self.finished > mark.flushes
    }

    /// Start a flush, or `None` while an earlier one still runs.
    ///
    /// linux: `panthor_gpu_flush_caches()`
    pub(crate) fn flush_submit(&mut self) -> Result<Option<Flushing>> {
        self.need(Power::L2)?;
        if self.running && !self.flush_collect()? {
            return Ok(None);
        }
        self.regs.write(regs::GPU_IRQ_CLEAR, CLEANED);
        self.regs
            .write(regs::GPU_IRQ_MASK, GpuIrq(RESTING.0 | CLEANED.0));
        self.regs
            .write(regs::GPU_CMD, command::CACHE_CLN_INV_L2_LSC);
        self.running = true;
        self.started += 1;
        Ok(Some(Flushing(self.started)))
    }

    /// Has it finished? The interrupt is a hint to look.
    pub(crate) fn flush_poll(&mut self, flush: Flushing) -> Result<bool> {
        self.need(Power::L2)?;
        if self.running {
            self.flush_collect()?;
        }
        Ok(self.finished >= flush.0)
    }

    fn flush_collect(&mut self) -> Result<bool> {
        let raw = self.regs.read(regs::GPU_IRQ_RAWSTAT);
        if raw.is_all_ones() {
            return Err(Error::Gone);
        }
        if raw.is_set(GpuIrq::CLEAN_CACHES_COMPLETED) {
            self.regs.write(regs::GPU_IRQ_CLEAR, CLEANED);
            self.regs.write(regs::GPU_IRQ_MASK, RESTING);
            self.running = false;
            self.finished = self.started;
        }
        Ok(!self.running)
    }

    /// Flush, start to end. With L2 off there is nothing to flush. A
    /// timeout means the channel is stuck and needs a reset.
    pub(crate) async fn flush<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        self.need(Power::Rails)?;
        if self.power < Power::L2 {
            return Ok(());
        }
        let bound = self.cfg.timeouts.flush;
        // One left running by a dropped future started too early to count.
        let mine =
            wait::until(hal, Wait::Flush, bound, || self.flush_submit().transpose()).await??;
        wait::until(hal, Wait::Flush, bound, || match self.flush_poll(mine) {
            Ok(done) => done.then_some(Ok(())),
            Err(e) => Some(Err(e)),
        })
        .await?
    }

    /// Wait until no shader core changes its power state, which a flush of
    /// the page tables must not meet (GPU2019_3901).
    ///
    /// linux: kbase `apply_hw_issue_GPU2019_3901_wa()`
    pub(crate) async fn cores_settled<H: Sleep + Diag>(&self, hal: &H) -> Result<()> {
        self.need(Power::L2)?;
        let regs = &self.regs;
        wait::until(
            hal,
            Wait::CoreTransition,
            self.cfg.timeouts.cores,
            || match regs.read(regs::SHADER_PWRTRANS) {
                0 => Some(Ok(())),
                u64::MAX => Some(Err(Error::Gone)),
                _ => None,
            },
        )
        .await?
    }

    /// See [`Controller::latest_flush`](crate::Controller::latest_flush).
    #[inline]
    #[must_use]
    pub(crate) fn latest_flush(&self) -> u32 {
        if self.power < Power::L2 {
            return 0;
        }
        match self.regs.read(regs::CSF_GPU_LATEST_FLUSH_ID) {
            u32::MAX => 0,
            id => id,
        }
    }

    /// Clear the fault registers. linux: kbase `kbase_gpu_interrupt()`
    pub(crate) fn clear_fault(&self) {
        self.regs.write(regs::GPU_CMD, command::CLEAR_FAULT);
    }

    /// Let interrupts through. linux: `panthor_gpu_resume()`
    pub(crate) fn unmask(&self) {
        self.regs.write(regs::GPU_IRQ_MASK, RESTING);
    }

    pub(crate) const fn config(&self) -> &Config {
        &self.cfg
    }
}
