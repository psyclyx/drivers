//! [`Controller`]: the order in which the parts are brought up, put down
//! and recovered.

use crate::chip::Chip;
use crate::config::Config;
use crate::error::{Error, Fault, Invalid, Result, Wait};
use crate::fw::{Firmware, Layout};
use crate::mmu::{Attributes, Mmu, Space};
use crate::power::{Escalation, Gpu, Power};
use crate::regs::{self, JobIrq};
use crate::sched::{Groups, Scheduler};
use crate::wire::image::Image;
use hw::{Diag, DmaBuffer, Hal, Mmio, lifecycle::enter};
use iommu::arm::tree::Extent;

/// Lifecycle of the GPU.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Nothing touched.
    New,
    /// The registers answered and the chip is known.
    Identified,
    /// Reset and configured.
    Reset,
    /// L2 is on.
    Powered,
    /// The firmware runs and its interface was accepted.
    Booted,
    /// Groups can run.
    Running,
    /// Put down in good order. The rails may go off.
    Asleep,
    /// Between two states. Seen only if a future was dropped midway, and
    /// left through [`Controller::recover`].
    Interrupted,
    /// Needs [`Controller::recover`].
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Identified => Attached,
        Reset => Reset,
        Powered => Reset,
        Booted => Configured,
        Running => Running,
        Asleep => Stopped,
        Interrupted => Failed,
        Failed => Failed,
    }
}

/// What became of the rails while the GPU was asleep.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rails {
    /// They stayed on: the registers still hold what they did.
    Kept,
    /// They were off, or nobody knows.
    Lost,
}

/// The whole GPU: up to `N` groups at once, of up to `Q` queues each.
///
/// One control context owns it. Interrupt handlers hold the three handles
/// instead, and groups, spaces and heaps are values of the caller.
#[derive(Debug)]
pub struct Controller<M, D, const N: usize, const Q: usize> {
    pub(crate) gpu: Gpu<M>,
    pub(crate) mmu: Mmu<M>,
    pub(crate) fw: Firmware<M, D, N, Q>,
    pub(crate) sched: Scheduler<N>,
    pub(crate) state: State,
}

impl<M: Mmio + Clone, D: DmaBuffer, const N: usize, const Q: usize> Controller<M, D, N, Q> {
    /// Touches nothing.
    ///
    /// `memory` receives the firmware: at least
    /// [`Image::footprint`] bytes, page aligned. `tables` holds the page
    /// tables of the firmware's address space, one page per 2 MiB it uses
    /// and a few above: 16 pages do for any known image and a dozen groups.
    pub fn new(regs: M, memory: D, tables: D, cfg: &Config) -> Self {
        Self {
            gpu: Gpu::new(regs.clone(), cfg),
            mmu: Mmu::new(regs.clone(), &cfg.timeouts),
            fw: Firmware::new(regs, cfg, memory, tables),
            sched: Scheduler::new(),
            state: State::New,
        }
    }
}

impl<M: Mmio, D: DmaBuffer, const N: usize, const Q: usize> Controller<M, D, N, Q> {
    /// Where the GPU is in its lifecycle.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// What [`identify`](Self::identify) found.
    #[must_use]
    pub const fn chip(&self) -> Option<&Chip> {
        self.gpu.chip()
    }
    /// The firmware's interface, once it has come up.
    #[must_use]
    pub const fn interface(&self) -> Option<&Layout<N, Q>> {
        self.fw.layout()
    }
    /// How many address spaces can have groups on slots at once.
    #[must_use]
    pub const fn space_slots(&self) -> u32 {
        self.mmu.count()
    }
    /// The number of the latest flush, for a job's `flush_id`. Read it after
    /// the CPU's last write to what the job uses. While it cannot be read
    /// this is 0, which always flushes.
    #[inline]
    #[must_use]
    pub fn latest_flush(&self) -> u32 {
        self.gpu.latest_flush()
    }

    /// Running, or the reason why not.
    pub(crate) fn running(&self) -> Result<()> {
        match self.state {
            State::Running => Ok(()),
            State::Asleep => Err(Invalid::Asleep.into()),
            State::Interrupted | State::Failed => Err(Invalid::Failed.into()),
            _ => Err(Invalid::State.into()),
        }
    }
    /// A call failed. If the device is to blame, it needs recovery.
    pub(crate) fn fail<H: Diag>(&mut self, hal: &H, e: Error) -> Error {
        if !matches!(e, Error::Invalid(_) | Error::Unsupported(_)) {
            hw::log!(hal, Error, "recovery needed: {e}");
            if self.state != State::Failed {
                enter(hal, &mut self.state, State::Failed);
            }
        }
        e
    }

    // ---- the ladder ----------------------------------------------------------

    /// Read who the GPU is. The rails must be on, see the crate's
    /// documentation for what else.
    pub fn identify<H: Diag>(&mut self, hal: &H) -> Result<Chip> {
        if !matches!(self.state, State::New | State::Identified) {
            return Err(Invalid::State.into());
        }
        self.gpu.powered();
        let chip = self.gpu.identify().map_err(|e| self.fail(hal, e))?;
        self.mmu.adopt(&chip)?;
        enter(hal, &mut self.state, State::Identified);
        Ok(chip)
    }

    /// Reset it and write the base configuration.
    pub async fn reset<H: Hal>(&mut self, hal: &H) -> Result<Escalation> {
        if !matches!(self.state, State::Identified | State::Reset) {
            return Err(Invalid::State.into());
        }
        let r = self.gpu.reset(hal).await;
        match r {
            Ok(Escalation::Done) => enter(hal, &mut self.state, State::Reset),
            Ok(Escalation::CycleRails) => enter(hal, &mut self.state, State::Failed),
            Err(e) => return Err(self.fail(hal, e)),
        }
        r
    }

    /// Turn L2 on.
    pub async fn power_l2<H: Hal>(&mut self, hal: &H) -> Result<()> {
        if self.state != State::Reset {
            return Err(Invalid::State.into());
        }
        let r = self.gpu.l2_on(hal).await;
        r.map_err(|e| self.fail(hal, e))?;
        enter(hal, &mut self.state, State::Powered);
        Ok(())
    }

    /// Load the firmware and start it.
    pub async fn boot<H: Hal>(&mut self, hal: &H, image: &Image<'_>) -> Result<()> {
        if self.state != State::Powered {
            return Err(Invalid::State.into());
        }
        let Self { gpu, mmu, fw, .. } = self;
        fw.load(hal, gpu, mmu, image).await?;
        enter(hal, &mut self.state, State::Interrupted);
        let r = self.fw.boot(hal, &mut self.gpu, &mut self.mmu).await;
        r.map_err(|e| self.up_failed(hal, e))?;
        enter(hal, &mut self.state, State::Booted);
        Ok(())
    }

    /// Give the firmware its configuration, check that it answers, and let
    /// interrupts through.
    pub async fn init_global<H: Hal>(&mut self, hal: &H) -> Result<()> {
        if self.state != State::Booted {
            return Err(Invalid::State.into());
        }
        let r = self.configure(hal).await;
        r.map_err(|e| self.up_failed(hal, e))?;
        enter(hal, &mut self.state, State::Running);
        Ok(())
    }

    /// A failed start leaves a running or half-started core behind, so even
    /// a refusal needs a reset before the next attempt.
    fn up_failed<H: Diag>(&mut self, hal: &H, e: Error) -> Error {
        if self.state != State::Failed {
            enter(hal, &mut self.state, State::Failed);
        }
        self.fail(hal, e)
    }

    async fn configure<H: Hal>(&mut self, hal: &H) -> Result<()> {
        let cores = self.gpu.chip().ok_or(Invalid::State)?.cores;
        self.fw.init_global(hal, cores).await?;
        self.fw.ping(hal).await?;
        self.gpu.regs.write(regs::JOB_IRQ_MASK, JobIrq(!0));
        self.mmu.rearm();
        self.gpu.unmask();
        self.sched.restarted(hal.now(), self.gpu.config());
        Ok(())
    }

    /// The whole ladder. Rails on. Not for a GPU that has failed:
    /// [`recover`](Self::recover) also settles what becomes of the groups.
    pub async fn start<H: Hal>(&mut self, hal: &H, image: &Image<'_>) -> Result<Escalation> {
        match self.state {
            State::Running | State::Asleep => return Err(Invalid::State.into()),
            State::Interrupted | State::Failed => return Err(Invalid::Failed.into()),
            _ => {}
        }
        let r = self.subdue(hal).await;
        self.climb(hal, image, r).await
    }

    /// The way back to a GPU that does nothing, whatever it does now. It is
    /// [`Interrupted`](State::Interrupted) until the reset has finished: only
    /// then are the slots empty and the memory the driver's.
    async fn subdue<H: Hal>(&mut self, hal: &H) -> Result<Escalation> {
        if self.gpu.busy() && self.state != State::Failed {
            enter(hal, &mut self.state, State::Interrupted);
        }
        self.gpu.powered();
        let chip = self.gpu.identify()?;
        self.mmu.adopt(&chip)?;
        let r = self.gpu.reset(hal).await;
        // Finished or not, the slots start from nothing: no page table changes
        // before a reset has finished.
        self.mmu.forget();
        r
    }

    /// The ladder from what [`subdue`](Self::subdue) said.
    async fn climb<H: Hal>(
        &mut self,
        hal: &H,
        image: &Image<'_>,
        subdued: Result<Escalation>,
    ) -> Result<Escalation> {
        if subdued.map_err(|e| self.fail(hal, e))? == Escalation::CycleRails {
            enter(hal, &mut self.state, State::Failed);
            return Ok(Escalation::CycleRails);
        }
        enter(hal, &mut self.state, State::Reset);
        self.power_l2(hal).await?;
        self.boot(hal, image).await?;
        self.init_global(hal).await?;
        Ok(Escalation::Done)
    }

    // ---- down and up again ------------------------------------------------------

    /// Take every group off its slot, save everything and put the GPU to
    /// rest. Afterwards the caller may turn the rails off. Nothing touches a
    /// register until [`resume`](Self::resume).
    ///
    /// The MCU's switch comes last, after L2: the other way round is what
    /// TITANHW_2922 is about.
    ///
    /// linux: `panthor_device_suspend()`; kbase
    /// `kbase_pm_l2_update_state()`
    pub async fn suspend<H: Hal, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
    ) -> Result<()> {
        self.running()?;
        enter(hal, &mut self.state, State::Interrupted);
        let r = self.put_down(hal, groups).await;
        r.map_err(|e| self.up_failed(hal, e))?;
        enter(hal, &mut self.state, State::Asleep);
        Ok(())
    }
    async fn put_down<H: Hal, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
    ) -> Result<()> {
        self.mmu.stop_faulted(hal, &mut self.gpu).await?;
        self.clear_slots(hal, groups).await?;
        self.fw.halt(hal).await?;
        self.mmu.shut(hal).await?;
        // After the halt, so that it covers the firmware's own data too.
        self.gpu.flush(hal).await?;
        self.seal(groups);
        self.gpu.l2_off(hal).await?;
        self.fw.stop(hal).await?;
        self.gpu.mask_irqs();
        self.mmu.forget();
        self.gpu.power_lost();
        Ok(())
    }

    /// Continue after [`suspend`](Self::suspend). Rails on. The firmware's
    /// memory and saved groups are as they were.
    ///
    /// linux: `panthor_device_resume()`, `panthor_fw_post_reset()` with
    /// `reset.fast`
    pub async fn resume<H: Hal>(&mut self, hal: &H, rails: Rails) -> Result<Escalation> {
        if self.state != State::Asleep {
            return Err(Invalid::State.into());
        }
        enter(hal, &mut self.state, State::Interrupted);
        match self.wake_up(hal, rails).await {
            Ok(Escalation::Done) => {
                enter(hal, &mut self.state, State::Running);
                Ok(Escalation::Done)
            }
            Ok(e) => {
                enter(hal, &mut self.state, State::Failed);
                Ok(e)
            }
            Err(e) => Err(self.up_failed(hal, e)),
        }
    }
    async fn wake_up<H: Hal>(&mut self, hal: &H, rails: Rails) -> Result<Escalation> {
        self.gpu.powered();
        match rails {
            Rails::Lost => {
                if self.gpu.reset(hal).await? == Escalation::CycleRails {
                    return Ok(Escalation::CycleRails);
                }
            }
            Rails::Kept => self.gpu.still_configured(),
        }
        self.gpu.l2_on(hal).await?;
        self.fw.set_halt(false)?;
        self.fw.boot(hal, &mut self.gpu, &mut self.mmu).await?;
        self.configure(hal).await?;
        Ok(Escalation::Done)
    }

    /// The rails went off, or are about to, without
    /// [`suspend`](Self::suspend). Whatever groups had not saved to memory
    /// is lost. [`recover`](Self::recover) once they are on again.
    ///
    /// This is also the way out for a GPU that is beyond repair: with the
    /// rails off, groups can be detached, ranges unmapped and all memory
    /// taken back.
    pub fn power_lost<H: Diag, const G: usize>(&mut self, hal: &H, groups: &mut Groups<D, Q, G>) {
        self.seal(groups);
        self.abandon_slots(groups);
        self.gpu.power_lost();
        self.mmu.forget();
        if !matches!(self.state, State::New | State::Asleep | State::Failed) {
            enter(hal, &mut self.state, State::Failed);
        }
    }

    /// Bring a failed GPU back. Rails on.
    ///
    /// Groups that can still be saved are, and continue afterwards. One that
    /// does not leave its slot although the firmware answers ends with
    /// [`gpu::Cause::Hang`]: whoever gets that again and again is the one
    /// that forces resets. If nobody could be saved, because the firmware is
    /// silent or a reset came in between, all of them end with
    /// [`gpu::Cause::Collateral`], except those whose own fault was known
    /// before. The firmware is loaded again as a whole.
    ///
    /// [`Escalation::CycleRails`] asks the caller to turn both rails off and
    /// on, with [`power_lost`](Self::power_lost) in between, and to call
    /// this again. If it is asked for twice, the GPU is beyond repair.
    ///
    /// linux: `panthor_device_reset_work()`; kbase
    /// `kbase_csf_reset_gpu_now()`
    pub async fn recover<H: Hal, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
        image: &Image<'_>,
    ) -> Result<Escalation> {
        if matches!(self.state, State::Running | State::Asleep) {
            return Err(Invalid::State.into());
        }
        // Even with every slot empty: what groups saved earlier may still be
        // in the caches.
        if self.gpu.power() == Power::L2 {
            let r = self.evacuate(hal, groups).await;
            // linux: panthor_sched_suspend() carries on whatever happened
            hw::ignore(hal, Wait::GroupState, r);
        }
        self.seal(groups);
        let r = self.subdue(hal).await;
        // Not a moment earlier: until the reset is over, groups run in their
        // slots and use their memory.
        if !self.gpu.busy() {
            self.abandon_slots(groups);
        }
        self.climb(hal, image, r).await
    }

    /// Fail the GPU on purpose: the caller's own watchdog decided that
    /// nothing moves. Follow with [`recover`](Self::recover).
    pub fn give_up<H: Diag>(&mut self, hal: &H) {
        if self.state != State::New && self.state != State::Asleep {
            enter(hal, &mut self.state, State::Failed);
        }
    }

    // ---- address spaces -----------------------------------------------------------

    /// An empty address space whose tables start in `chunk`: one page or
    /// more, page aligned. It comes back if it is unsuitable or the chip has
    /// not been identified.
    pub fn new_space<T: DmaBuffer, const C: usize>(
        &mut self,
        chunk: T,
    ) -> core::result::Result<Space<T, C>, (Error, T)> {
        match self.gpu.chip() {
            Some(chip) => self.mmu.create(chunk, chip),
            None => Err((Invalid::State.into(), chunk)),
        }
    }

    /// Map `backing`, in order, from `va`. Nothing changes if any of the
    /// range is mapped already or table pages run short.
    ///
    /// If the device failed or the future was dropped, the range may be mapped
    /// or not. [`unmap`](Self::unmap) tolerates both.
    #[allow(clippy::too_many_arguments)]
    pub async fn map<H: Hal, T: DmaBuffer, const C: usize>(
        &mut self,
        hal: &H,
        space: &mut Space<T, C>,
        va: u64,
        backing: impl Iterator<Item = Extent> + Clone,
        attributes: Attributes,
    ) -> Result<()> {
        self.editable()?;
        let r = self
            .mmu
            .map(hal, &mut self.gpu, space, va, backing, attributes)
            .await;
        r.map_err(|e| self.fail(hal, e))
    }

    /// Unmap whatever `va..va + len` maps. After `Ok` the GPU has written
    /// back what it had cached of the pages and does not touch them again:
    /// they may be reused. After an error, or if the future is dropped, they
    /// may not. Call it again, after a recovery if need be.
    pub async fn unmap<H: Hal, T: DmaBuffer, const C: usize>(
        &mut self,
        hal: &H,
        space: &mut Space<T, C>,
        va: u64,
        len: u64,
    ) -> Result<()> {
        self.editable()?;
        let r = self.mmu.unmap(hal, &mut self.gpu, space, va, len).await;
        r.map_err(|e| self.fail(hal, e))
    }

    /// Take a space off the hardware for good. Then
    /// [`Space::into_chunks`] gives its tables back. Every group in it must
    /// have been detached and removed.
    pub async fn release_space<H: Hal, T: DmaBuffer, const C: usize, const G: usize>(
        &mut self,
        hal: &H,
        groups: &Groups<D, Q, G>,
        space: &mut Space<T, C>,
    ) -> Result<()> {
        self.editable()?;
        if groups.uses_space(space.id()) {
            return Err(Invalid::SpaceBusy.into());
        }
        let r = self.mmu.release(hal, &mut self.gpu, space).await;
        r.map_err(|e| self.fail(hal, e))
    }

    /// Page tables can change while the GPU works, and while it does nothing
    /// at all, when nothing caches them. In between nobody knows what it still
    /// does.
    fn editable(&self) -> Result<()> {
        match self.state {
            _ if !self.gpu.busy() => Ok(()),
            State::Interrupted | State::Failed => Err(Invalid::Failed.into()),
            _ => Ok(()),
        }
    }

    /// Donate page table pages for the firmware's address space, which
    /// grows with the number of groups. An unsuitable chunk comes back.
    pub fn give_tables(&mut self, chunk: D) -> core::result::Result<(), D> {
        self.fw.give_tables(chunk)
    }

    /// Everything the driver was given: firmware memory and table pages.
    /// Only while the GPU cannot use it: before the firmware has started,
    /// asleep, once a reset has finished, or after
    /// [`power_lost`](Self::power_lost).
    #[allow(clippy::result_large_err)]
    pub fn into_buffers(self) -> core::result::Result<(D, [Option<D>; 4]), Self> {
        if self.gpu.busy() {
            Err(self)
        } else {
            Ok(self.fw.into_buffers())
        }
    }

    pub(crate) const fn protected() -> Error {
        Error::Device(Fault::ProtectedMode)
    }
}
