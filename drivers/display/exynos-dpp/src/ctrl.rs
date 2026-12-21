//! Channel lifecycle and interrupt service.
use crate::{
    Channel, Error, Fault, Frame, Invalid, Plan, Result, Wait, read,
    regs::{
        DPP_CFG_ERROR_IRQ, DPP_COM_CFG_ERROR_STATUS, DPP_COM_IRQ_CON, DPP_COM_IRQ_MASK,
        DPP_COM_IRQ_STATUS, DPP_COM_SWRST_CON, IDMA_DEADLOCK_IRQ, IDMA_FRAME_DONE_IRQ,
        IDMA_INST_OFF_DONE, IDMA_RECOVERY_TRG_IRQ, IDMA_SRESET, RDMA_BASEADDR_P0,
        RDMA_DYNAMIC_GATING_EN, RDMA_ENABLE, RDMA_IN_CTRL_0, RDMA_IRQ, RDMA_QOS_LUT_HIGH,
        RDMA_QOS_LUT_LOW,
    },
    update,
};
use hw::{
    Barrier, Bound, Diag, Fence, Field, Hal, Mmio, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Resources supplied.
    Attached,
    /// Existing channel found.
    Handoff,
    /// Reset in progress or complete.
    Reset,
    /// Accepting shadow registers.
    Ready,
    /// Submitted frame awaiting DMA completion.
    Running,
    /// Interrupts masked and channel idle.
    Stopped,
    /// Fault requires recovery.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Handoff => Handoff,
        Reset => Reset,
        Ready => Configured,
        Running => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Bounds for DMA and core operations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Software reset.
    pub reset: Bound,
    /// One DMA frame.
    pub frame: Bound,
    /// Drain after the output stops.
    pub idle: Bound,
}

impl Timeouts {
    /// CAL polls each reset for up to two milliseconds.
    pub const LINUX: Self = Self {
        reset: Bound::new(ms(2), us(10)),
        frame: Bound::new(ms(100), us(50)),
        idle: Bound::new(ms(50), us(20)),
    };
}
/// Resources and service policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Channel capabilities.
    pub channel: Channel,
    /// Display frequency in kHz or maximum retry budget.
    pub recovery: u32,
    /// Bus service levels.
    pub qos: [u32; 2],
    /// Maximum outstanding requests.
    pub outstanding: u8,
    /// Polling bounds.
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux service classes with the devfreq fallback retry count.
    #[must_use]
    pub const fn new(channel: Channel) -> Self {
        Self {
            channel,
            recovery: 0x7fff_ffff,
            qos: [0x4444_4444; 2],
            outstanding: 0x40,
            timeouts: Timeouts::LINUX,
        }
    }
}
/// Additional register windows present on this channel.
#[derive(Clone, Debug)]
pub enum Path<M> {
    /// Ordinary RDMA followed by a DPP.
    Read {
        /// Preprocessor.
        dpp: M,
        /// Shared coefficient memory, starting at bank zero.
        coef: M,
        /// Line-store allocation.
        sram: M,
        /// HDR interface.
        common: M,
        /// Color pipeline.
        hdr: M,
    },
    /// Writeback DPP feeding WDMA.
    Writeback(M),
    /// Corner DMA bypasses the DPP.
    Corner,
}
/// Independently mapped register windows.
#[derive(Clone, Debug)]
pub struct Registers<M> {
    /// DMA registers.
    pub dma: M,
    /// Processing stages.
    pub path: Path<M>,
}
impl<M> Registers<M> {
    pub(crate) fn core(&self) -> Option<&M> {
        match &self.path {
            Path::Read { dpp, .. } | Path::Writeback(dpp) => Some(dpp),
            Path::Corner => None,
        }
    }
}
/// Acknowledged interrupts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Irq {
    /// Raw DMA status in the upper halfword.
    pub dma: u32,
    /// Preprocessor status.
    pub core: u32,
    /// DPP configuration error fields.
    pub detail: u32,
}

impl Irq {
    /// A DMA frame has completed.
    #[must_use]
    pub const fn done(self) -> bool {
        self.dma & IDMA_FRAME_DONE_IRQ != 0
    }
    /// Compression recovery without a terminal error.
    #[must_use]
    pub const fn recovered(self) -> bool {
        self.dma & IDMA_RECOVERY_TRG_IRQ != 0
    }
    fn check(self) -> Result<()> {
        if self.core & DPP_CFG_ERROR_IRQ != 0 {
            return Err(Error::Device(Fault::Core(self.detail)));
        }
        if self.dma & !(IDMA_FRAME_DONE_IRQ | IDMA_INST_OFF_DONE | IDMA_RECOVERY_TRG_IRQ) != 0 {
            return Err(Error::Device(Fault::Dma(self.dma)));
        }
        Ok(())
    }
}
/// Interrupt-side view, containing no submission state.
#[derive(Clone, Debug)]
pub struct IrqHandle<M> {
    dma: M,
    core: Option<M>,
    mask: u32,
}
impl<M: Mmio> IrqHandle<M> {
    /// Snapshot and acknowledge both W1C status words, preserving DMA masks.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        let value = read(&self.dma, RDMA_IRQ)?;
        let dma = value & self.mask;
        let mut core = 0;
        let mut detail = 0;
        if let Some(m) = &self.core {
            core = read(m, DPP_COM_IRQ_STATUS)? & 3;
            if core & DPP_CFG_ERROR_IRQ != 0 {
                detail = read(m, DPP_COM_CFG_ERROR_STATUS)?;
            }
            if core != 0 {
                m.write(DPP_COM_IRQ_STATUS, core);
            }
        }
        if dma != 0 {
            self.dma.write(RDMA_IRQ, dma | (value & 0xffff));
        }
        Ok(Irq { dma, core, detail })
    }
}
/// One display DMA channel.
pub struct Controller<M> {
    pub(crate) regs: Registers<M>,
    pub(crate) unresolved: bool,
    cfg: Config,
    state: State,
}
impl<M: Mmio> Controller<M> {
    /// Bind resources without touching hardware.
    pub fn new(regs: Registers<M>, cfg: Config) -> Result<Self> {
        let path = matches!(
            (&regs.path, cfg.channel),
            (Path::Read { .. }, Channel::Graphics(_) | Channel::Video(_))
                | (Path::Writeback(_), Channel::Writeback)
                | (Path::Corner, Channel::Corner)
        );
        let t = cfg.timeouts;
        if !path
            || cfg.channel.bank().is_some_and(|v| v >= 4)
            || cfg.outstanding == 0
            || !(1..=0x7fff_ffff).contains(&cfg.recovery)
            || [t.reset, t.frame, t.idle].iter().any(|v| v.poll.is_zero())
        {
            return Err(Error::Invalid(Invalid::Config));
        }
        Ok(Self {
            regs,
            cfg,
            state: State::Attached,
            unresolved: false,
        })
    }
    /// Current owner state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Static channel configuration.
    #[must_use]
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Give the mapped resources back to the caller.
    #[must_use]
    pub fn into_registers(self) -> Registers<M> {
        self.regs
    }
    /// Independent interrupt view.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            dma: self.regs.dma.clone(),
            core: self.regs.core().cloned(),
            mask: self.cfg.channel.mask(),
        }
    }
    fn take(&self) -> Result<Irq> {
        IrqHandle {
            dma: &self.regs.dma,
            core: self.regs.core(),
            mask: self.cfg.channel.mask(),
        }
        .take_irq()
    }
    /// Inspect a bootloader channel without resetting it. Returns the
    /// first plane's programmed base, which may include a header offset.
    pub fn adopt(&mut self, h: &impl Diag) -> Result<u32> {
        if self.state != State::Attached {
            return Err(Error::Invalid(Invalid::State));
        }
        let m = &self.regs.dma;
        let base = m.read(RDMA_BASEADDR_P0);
        read(m, RDMA_ENABLE)?;
        enter(h, &mut self.state, State::Handoff);
        Ok(base)
    }
    fn interrupts(&self, enable: bool) -> Result<()> {
        let mask = self.cfg.channel.mask();
        read(&self.regs.dma, RDMA_IRQ)?;
        self.regs
            .dma
            .write(RDMA_IRQ, mask | if enable { 1 } else { mask >> 15 });
        if let Some(d) = self.regs.core() {
            read(d, DPP_COM_IRQ_STATUS)?;
            d.write(DPP_COM_IRQ_STATUS, 3);
            d.write(DPP_COM_IRQ_MASK, if enable { 0 } else { 3 });
            d.write(DPP_COM_IRQ_CON, u32::from(enable));
        }
        Ok(())
    }
    async fn reset_hw(&self, h: &(impl Sleep + Diag)) -> Result<()> {
        self.interrupts(false)?;
        let m = &self.regs.dma;
        update(m, RDMA_ENABLE, IDMA_SRESET, IDMA_SRESET)?;
        if let Some(d) = self.regs.core() {
            update(d, DPP_COM_SWRST_CON, 1, 1)?;
        }
        let bound = self.cfg.timeouts.reset;
        wait::bit(
            h,
            Wait::DmaReset,
            m,
            RDMA_ENABLE,
            Field::<u32>::bit(8),
            false,
            bound,
        )
        .await?;
        if let Some(d) = self.regs.core() {
            wait::bit(
                h,
                Wait::CoreReset,
                d,
                DPP_COM_SWRST_CON,
                Field::<u32>::bit(0),
                false,
                bound,
            )
            .await?;
        }
        Ok(())
    }
    /// Abort the current transaction with the upstream trigger disabled.
    pub async fn reset(&mut self, h: &impl Hal) -> Result<()> {
        enter(h, &mut self.state, State::Reset);
        let r = self.reset_hw(h).await;
        if r.is_err() {
            enter(h, &mut self.state, State::Failed);
        } else if self.cfg.channel.writes() {
            h.fence(Fence::DmaRead);
        }
        r
    }
    /// Install QoS and interrupt defaults. A previous deadlock forces reset.
    /// linux: dpp_reg_init.
    pub async fn configure(&mut self, h: &impl Hal) -> Result<()> {
        if !matches!(
            self.state,
            State::Attached | State::Handoff | State::Stopped | State::Reset
        ) {
            return Err(Error::Invalid(Invalid::State));
        }
        if read(&self.regs.dma, RDMA_IRQ)? & IDMA_DEADLOCK_IRQ != 0 {
            self.reset(h).await?;
        }
        let m = &self.regs.dma;
        let outstanding = u32::from(self.cfg.outstanding);
        m.write(RDMA_QOS_LUT_LOW, self.cfg.qos[0]);
        m.write(RDMA_QOS_LUT_HIGH, self.cfg.qos[1]);
        m.write(RDMA_DYNAMIC_GATING_EN, 0);
        let alpha = if self.cfg.channel == Channel::Corner {
            0
        } else {
            0xff00_0000
        };
        update(
            m,
            RDMA_IN_CTRL_0,
            alpha | 0xff_0000,
            alpha | (outstanding << 16),
        )?;
        if self.cfg.channel.bank().is_some() {
            update(m, RDMA_ENABLE, 0xff00_0000, outstanding << 24)?;
        }
        self.interrupts(true)?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// Program the next transaction. The display controller owns the trigger.
    #[inline]
    pub fn submit(&mut self, h: &(impl Barrier + Diag), frame: &Frame<'_>) -> Result<()> {
        if self.state != State::Ready || self.unresolved {
            return Err(Error::Invalid(Invalid::State));
        }
        let plan = Plan::calculate(self.cfg.channel, frame)?;
        let result = self.arm(h, frame, &plan);
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    fn arm(&self, h: &impl Barrier, frame: &Frame<'_>, plan: &Plan) -> Result<()> {
        self.take()?.check()?;
        h.fence(Fence::DmaWrite);
        self.regs
            .program(frame, plan, self.cfg.channel.bank(), self.cfg.recovery)?;
        read(&self.regs.dma, RDMA_ENABLE)?;
        Ok(())
    }
    /// Consume a split IRQ snapshot. For writeback the read fence follows
    /// successful ownership transfer from WDMA.
    #[inline]
    pub fn on_irq(&mut self, h: &(impl Barrier + Diag), irq: Irq) -> Result<bool> {
        if let Err(e) = irq.check() {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        if self.state != State::Running || !irq.done() {
            return Ok(false);
        }
        if self.cfg.channel.writes() {
            h.fence(Fence::DmaRead);
        }
        enter(h, &mut self.state, State::Ready);
        Ok(true)
    }
    /// Poll once for DMA completion.
    #[inline]
    pub fn poll(&mut self, h: &(impl Barrier + Diag)) -> Result<bool> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        let irq = self.take()?;
        self.on_irq(h, irq)
    }
    /// Wait for the frame after DECON has triggered it.
    pub async fn finish(&mut self, h: &impl Hal) -> Result<()> {
        let r = wait::until(h, Wait::Frame, self.cfg.timeouts.frame, || {
            match self.poll(h) {
                Ok(false) => None,
                Ok(true) => Some(Ok(())),
                Err(e) => Some(Err(e)),
            }
        })
        .await;
        match r {
            Ok(r) => r,
            Err(e) => {
                enter(h, &mut self.state, State::Failed);
                Err(e.into())
            }
        }
    }
    /// Drain after disabling the window, then mask both interrupt sources.
    pub async fn stop(&mut self, h: &impl Hal) -> Result<()> {
        if !matches!(self.state, State::Handoff | State::Ready | State::Running) {
            return Err(Error::Invalid(Invalid::State));
        }
        wait::bit(
            h,
            Wait::Idle,
            &self.regs.dma,
            RDMA_ENABLE,
            Field::<u32>::bit(2),
            false,
            self.cfg.timeouts.idle,
        )
        .await?;
        self.interrupts(false)?;
        if self.cfg.channel.writes() {
            h.fence(Fence::DmaRead);
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Force both engines to idle and reinstall channel policy.
    pub async fn recover(&mut self, h: &impl Hal) -> Result<()> {
        self.reset(h).await?;
        self.configure(h).await
    }
}
