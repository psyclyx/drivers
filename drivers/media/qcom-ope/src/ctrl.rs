//! OPE power-up and reset. Linux `cam_ope_top_init`,
//! `cam_ope_bus_rd_init` and `cam_ope_bus_wr_init`.
use crate::{
    Error, Fault, Invalid, Irq, Job, Layout, ReadIrq, Result, TopIrq, Unsupported, Wait, WriteIrq,
    irq, regs as r,
};
use hw::{
    Bound, Diag, DmaBuffer, Field, Mmio, Reg, Sleep, dma::memory::Memory, lifecycle::enter,
    time::ms, wait,
};

/// Bounded waits. Synchronize the external IRQ consumer before resetting.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// TOP software reset.
    pub top: Bound,
    /// Fetch engine software reset.
    pub read: Bound,
    /// Direct one-stripe transfer.
    pub stripe: Bound,
}
impl Timeouts {
    /// Linux reset limits and the real-time request timeout.
    pub const LINUX: Self = Self {
        top: Bound::new(ms(60), ms(1)),
        read: Bound::new(ms(30_000), ms(1)),
        stripe: Bound::new(ms(200), ms(1)),
    };
}
/// Runtime policy for a single engine.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Reset and direct transfer deadlines.
    pub timeouts: Timeouts,
    /// Optional camera-relative Base command for a shared dispatcher.
    /// Leave unset for the dedicated OPE dispatcher.
    pub cdm_base: Option<u32>,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            timeouts: Timeouts::LINUX,
            cdm_base: None,
        }
    }
}

/// Identification registers. The TOP version selects the register map.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Versions {
    /// TOP core.
    pub top: u32,
    /// Input bus.
    pub read: u32,
    /// Output bus.
    pub write: u32,
}

/// Engine lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No register access.
    Attached,
    /// Waiting for TOP reset.
    TopReset,
    /// Waiting for fetch engine reset.
    ReadReset,
    /// Ready for processing.
    Running,
    /// Stopped with interrupts masked.
    Stopped,
    /// Quiesce the dispatcher, then reset before reuse.
    Failed,
    /// Hardware removed.
    Gone,
}
hw::staged! {State{
    Attached=>Attached,TopReset=>Reset,ReadReset=>Reset,Running=>Running,Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
}}

/// One serialized processing engine with exclusive input and output arenas.
pub struct Controller<M, D, O = D> {
    pub(crate) regs: M,
    pub(crate) input: D,
    pub(crate) output: O,
    pub(crate) layout: Layout,
    pub(crate) cfg: Config,
    pub(crate) state: State,
    versions: Option<Versions>,
    pub(crate) last: Option<Irq>,
    pub(crate) job: Option<Job>,
    pub(crate) serial: u64,
    pub(crate) direct: u32,
    pub(crate) dispatching: bool,
    pub(crate) done: bool,
}

#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

impl<M: Mmio, D: DmaBuffer, O: DmaBuffer> Controller<M, D, O> {
    /// Validate watchdogs and DMA ranges without touching the hardware.
    pub fn new(regs: M, input: D, output: O, cfg: Config) -> Result<Self> {
        let layout = Self::validate(&input, &output, cfg)?;
        Ok(Self::bind(regs, input, output, cfg, layout))
    }
}

impl<M: Mmio, D: Memory, O: Memory> Controller<M, D, O> {
    /// Bind camera-authorized physical input and output leases. The caller
    /// has already established the secure domain for all participating
    /// masters. A refusal returns both buffers without issuing MMIO.
    pub fn secure(
        regs: M,
        input: D,
        output: O,
        cfg: Config,
    ) -> core::result::Result<Self, (Error, D, O)> {
        if !input.is_protected() || !output.is_protected() {
            return Err((Invalid::Protection.into(), input, output));
        }
        match Self::validate(&input, &output, cfg) {
            Ok(layout) => Ok(Self::bind(regs, input, output, cfg, layout.secure())),
            Err(e) => Err((e, input, output)),
        }
    }

    fn validate(input: &D, output: &O, cfg: Config) -> Result<Layout> {
        for b in [cfg.timeouts.top, cfg.timeouts.read, cfg.timeouts.stripe] {
            if b.poll.is_zero() && !b.limit.is_zero() {
                return Err(Invalid::Interval.into());
            }
        }
        Layout::new(
            input.iova().0,
            input.bytes(),
            output.iova().0,
            output.bytes(),
        )
    }

    fn bind(regs: M, input: D, output: O, cfg: Config, layout: Layout) -> Self {
        Self {
            regs,
            input,
            output,
            layout,
            cfg,
            state: State::Attached,
            versions: None,
            last: None,
            job: None,
            serial: 0,
            direct: 0,
            dispatching: false,
            done: false,
        }
    }

    /// Current stage.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Power and submission parameters.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// DMA bounds for [`crate::Work::words`].
    #[must_use]
    pub const fn layout(&self) -> Layout {
        self.layout
    }
    /// Identity at last successful probe.
    #[must_use]
    pub const fn versions(&self) -> Option<Versions> {
        self.versions
    }
    /// Last fatal interrupt with diagnostics retained across recovery.
    #[must_use]
    pub const fn last_fault(&self) -> Option<&Irq> {
        self.last.as_ref()
    }
    /// Return input and output buffers. Quiesce both engines and drain
    /// their interrupts first, or revoke the device mappings externally.
    pub fn into_buffers(self) -> (D, O) {
        (self.input, self.output)
    }

    #[inline]
    pub(crate) fn ready(&self) -> Result<()> {
        match self.state {
            State::Running => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }

    pub(crate) fn mask(&self) {
        self.regs.write(r::TOP_MASK, 0);
        self.regs.write(r::RD_MASK, 0);
        self.regs.write(r::WR_MASK, 0);
        self.regs.write(r::WR_MASK.at(1, 4), 0);
    }

    pub(crate) fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        if e == Error::Gone {
            enter(h, &mut self.state, State::Gone);
        } else {
            if self.versions.is_some() {
                self.mask();
            }
            enter(h, &mut self.state, State::Failed);
        }
        e
    }

    fn enable(&self, reg: Reg<u32>, mask: u32) -> Result<()> {
        self.regs.write(reg, mask);
        let v = read(&self.regs, reg)?;
        if v & mask != mask {
            return Err(Fault::Mask(v).into());
        }
        Ok(())
    }

    async fn reset<H: Sleep + Diag + ?Sized>(&mut self, h: &H, run: bool) -> Result<()> {
        self.versions = None;
        let top = read(&self.regs, r::TOP_VERSION)?;
        if !matches!(top, r::V100 | r::V110) {
            return Err(Unsupported::Version(top).into());
        }
        self.versions = Some(Versions {
            top,
            read: read(&self.regs, r::RD_VERSION)?,
            write: read(&self.regs, r::WR_VERSION)?,
        });
        self.mask();
        irq::take(&self.regs)?;
        enter(h, &mut self.state, State::TopReset);
        self.regs.write(r::TOP_MASK, TopIrq::MASK);
        self.regs.write(r::TOP_RESET, 2);
        wait::bit(
            h,
            Wait::Top,
            &self.regs,
            r::TOP_STATUS,
            Field::bit(0),
            true,
            self.cfg.timeouts.top,
        )
        .await?;
        self.regs.write(r::TOP_DEBUG_CFG, 1);
        irq::take(&self.regs)?;
        enter(h, &mut self.state, State::ReadReset);
        self.regs.write(r::RD_MASK, ReadIrq::MASK);
        self.regs.write(r::RD_RESET, 1);
        wait::bit(
            h,
            Wait::Read,
            &self.regs,
            r::RD_STATUS,
            Field::bit(0),
            true,
            self.cfg.timeouts.read,
        )
        .await?;
        self.mask();
        irq::take(&self.regs)?;
        self.job = None;
        self.direct = 0;
        self.done = false;
        if run {
            self.enable(r::TOP_MASK, TopIrq::MASK)?;
            self.enable(r::RD_MASK, ReadIrq::MASK)?;
            self.enable(r::WR_MASK, WriteIrq::ERRORS)?;
            enter(h, &mut self.state, State::Running);
        } else {
            enter(h, &mut self.state, State::Stopped);
        }
        Ok(())
    }

    /// Reset TOP and the fetch engine, then arm the bus interrupts.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Attached | State::Stopped => {}
            _ => return Err(Invalid::State.into()),
        }
        self.reset(h, true).await.map_err(|e| self.fail(h, e))
    }

    /// Abort a direct transfer or reset a faulted engine. Stop a pending
    /// external dispatcher and call [`Self::abort_cdm`] first.
    pub async fn recover<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.dispatching {
            return Err(Invalid::Dispatch.into());
        }
        self.reset(h, true).await.map_err(|e| self.fail(h, e))
    }

    /// Reset to a quiescent state. A cancelled transition is retryable.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.dispatching {
            return Err(Invalid::Dispatch.into());
        }
        if matches!(self.state, State::Attached | State::Stopped) || self.versions.is_none() {
            enter(h, &mut self.state, State::Stopped);
            return Ok(());
        }
        self.reset(h, false).await.map_err(|e| self.fail(h, e))
    }

    /// Poll one directly submitted stripe. A timeout preserves DMA ownership
    /// for another wait or reset. For CDM submissions use [`Self::finish_cdm`].
    pub async fn wait<H: Sleep + Diag + ?Sized>(&mut self, h: &H, job: Job) -> Result<()> {
        if self.completed(job)? {
            return Ok(());
        }
        if self.dispatching {
            return Err(Invalid::Dispatch.into());
        }
        wait::until(h, Wait::Stripe, self.cfg.timeouts.stripe, || {
            match self.poll(h).and_then(|_| self.completed(job)) {
                Ok(true) => Some(Ok(())),
                Ok(false) => None,
                Err(e) => Some(Err(e)),
            }
        })
        .await?
    }
}
