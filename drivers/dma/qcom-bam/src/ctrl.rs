//! System-mode BAM control and paired DMA service.
//!
//! linux: bam_dma.c bam_reset, bam_chan_init_hw, bam_pause,
//! bam_resume and bam_terminate_all. Remote handoff, pipe grants,
//! lock group and address extension follow sps/bam.c bam_check,
//! bam_pipe_init and bam_pipe_exit.
use crate::{
    Buffer, Error, Fault, Invalid, Irq, IrqHandle, Layout, Result, Unsupported, Wait, irq,
    queue::{Cursor, Queue, overlaps},
    regs::{self, Control, Count, Halt, PipeControl, PipeIrq, Revision, read, v14},
};
use dma::bam::{Completion, Descriptor, Engine, Pipe};
use hw::{
    Barrier, Bound, Diag, DmaBuffer, Fence, Hal, Mmio,
    lifecycle::enter,
    time::{ms, us},
    wait,
};

/// Global BAM ownership and access permissions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Owner {
    /// Exclusive owner. This path resets the global block.
    Local,
    /// Firmware owns the global block. Check CTRL.EN.
    Remote,
    /// Enhanced per-EE security. Only PIPE_ATTR_EE is used to verify
    /// enable and pipe grants, avoiding protected global control reads.
    Granted,
}
/// Assignment and scheduling of one pipe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel {
    /// Hardware pipe index.
    pub id: u8,
    /// Command descriptor lock group.
    pub group: u8,
    /// Event generation threshold.
    pub threshold: u16,
    /// Set P_SYS_STRM.
    pub streaming: bool,
}
impl Channel {
    /// Single system-memory FIFO, no streaming.
    #[must_use]
    pub const fn new(id: u8) -> Self {
        Self {
            id,
            group: 0,
            threshold: 1,
            streaming: false,
        }
    }
}
/// Bounded hardware handoff. None of these delays runs in submit or poll.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Controller and per-pipe enable, reset and pause handshakes.
    pub state: Bound,
    /// Reaching the end of a submitted batch.
    pub drain: Bound,
}
impl Timeouts {
    /// Conservative readback bounds for the synchronous BAM sequences
    /// and the SPS clients' one second transfer deadline.
    pub const LINUX: Self = Self {
        state: Bound::new(ms(10), us(1)),
        drain: Bound::new(ms(1000), us(10)),
    };
}
/// Platform-selected layouts, resources and policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// MMIO register generation.
    pub layout: Layout,
    /// Global block handoff.
    pub owner: Owner,
    /// Local execution environment.
    pub ee: u8,
    /// Consumer then producer.
    pub channels: [Channel; 2],
    /// Maximum mapped address size, 32 or 36 bits.
    pub dma_bits: u8,
    /// Local descriptor summing threshold.
    pub threshold: u16,
    /// Enable local clock gating during an exclusive reset.
    pub clock_gating: bool,
    /// Allow command elements when enabled by the controller.
    pub commands: bool,
    /// Readback and drain deadlines.
    pub timeouts: Timeouts,
}
impl Config {
    /// DMAengine defaults, standard 32-bit aperture.
    #[must_use]
    pub const fn local(layout: Layout, ee: u8, consumer: u8, producer: u8) -> Self {
        Self {
            layout,
            owner: Owner::Local,
            ee,
            channels: [Channel::new(consumer), Channel::new(producer)],
            dma_bits: 32,
            threshold: 4,
            clock_gating: true,
            commands: true,
            timeouts: Timeouts::LINUX,
        }
    }
    /// Remote handoff. Select [`Owner::Granted`] for the enhanced pipe
    /// bitmap. Enable commands explicitly only for trusted clients.
    #[must_use]
    pub const fn remote(layout: Layout, ee: u8, consumer: u8, producer: u8) -> Self {
        Self {
            owner: Owner::Remote,
            commands: false,
            ..Self::local(layout, ee, consumer, producer)
        }
    }
    fn validate(self) -> Result<()> {
        if self.ee >= self.layout.environments()
            || self.channels[0].id == self.channels[1].id
            || self
                .channels
                .iter()
                .any(|ch| usize::from(ch.id) >= regs::PIPES || ch.group >= 32)
        {
            return Err(Invalid::Pipe.into());
        }
        if !matches!(self.dma_bits, 32 | 36)
            || self.threshold == 0
            || self.channels.iter().any(|ch| ch.threshold == 0)
            || self.timeouts.state.poll.is_zero()
            || self.timeouts.drain.poll.is_zero()
        {
            return Err(Invalid::Config.into());
        }
        Ok(())
    }
    pub(crate) fn mask(self) -> u32 {
        (1 << self.channels[0].id) | (1 << self.channels[1].id)
    }
    const fn limit(self) -> u64 {
        1u64 << self.dma_bits
    }
}
/// Identity and negotiated capabilities.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Identity {
    /// BAM hardware revision code.
    pub revision: u8,
    /// Total pipe count.
    pub pipes: u8,
    /// Execution environment count.
    pub environments: u8,
    /// Hardware has address extensions.
    pub extended: bool,
    /// Commands enabled by both local policy and hardware.
    pub commands: bool,
}
/// Global visible lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Passive attachment.
    New,
    /// Waiting for global handoff or acquiring the assigned pipes.
    Starting,
    /// Both rings programmed.
    Running,
    /// Halt request pending.
    Pausing,
    /// Halt controls asserted. All DMA allocations remain pinned.
    Paused,
    /// Resuming halted processing.
    Resuming,
    /// Resetting pipes and relinquishing ownership.
    Stopping,
    /// Rings detached.
    Stopped,
    /// A control transition failed. Call stop or confirm external reset.
    Failed,
}
hw::staged! {
    State{
        New=>Attached,Starting=>Handoff,Running=>Running,Pausing=>Handoff,
        Paused=>Configured,Resuming=>Handoff,Stopping=>Handoff,Stopped=>Stopped,Failed=>Failed,
    }
}
/// Two FIFO contexts in a single BAM execution environment.
pub struct Controller<'a, M, D> {
    m: M,
    cfg: Config,
    queues: [Queue<'a, D>; 2],
    state: State,
    identity: Option<Identity>,
    fault: Option<Error>,
    acquired: bool,
    global: bool,
    generation: u64,
}
impl<'a, M: Mmio, D: DmaBuffer> Controller<'a, M, D> {
    /// Validate geometry without touching MMIO. Buffers are ordered
    /// consumer, producer. Both must remain mapped while active.
    pub fn new(m: M, buffers: [Buffer<'a, D>; 2], cfg: Config) -> Result<Self> {
        cfg.validate()?;
        let [consumer, producer] = buffers;
        let queue = |buf, pipe: Pipe| {
            Queue::new(
                buf,
                pipe,
                cfg.layout.channel(cfg.channels[pipe.index()].id),
                cfg.limit(),
            )
        };
        let queues = [
            queue(consumer, Pipe::Consumer)?,
            queue(producer, Pipe::Producer)?,
        ];
        if overlaps(queues[0].range, queues[1].range) {
            return Err(Invalid::Ring.into());
        }
        Ok(Self {
            m,
            cfg,
            queues,
            state: State::New,
            identity: None,
            fault: None,
            acquired: false,
            global: false,
            generation: 0,
        })
    }
    /// Fixed software policy.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Current phase.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last successful probe.
    pub const fn identity(&self) -> Option<Identity> {
        self.identity
    }
    /// Terminal failure retained on the synchronous path.
    pub const fn fault(&self) -> Option<Error> {
        self.fault
    }
    /// Host offsets and occupancy.
    pub const fn cursor(&self, pipe: Pipe) -> Cursor {
        self.queues[pipe.index()].cursor
    }
    /// Extract FIFO and shadow memory after a successful stop or reset.
    pub fn into_buffers(self) -> [Buffer<'a, D>; 2] {
        self.queues.map(|q| q.buffer)
    }
    /// Clone the interrupt-only view after [`Self::start`]. Unroute the
    /// old handle before stop and create a fresh one on restart.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            m: self.m.clone(),
            cfg: self.cfg,
            generation: self.generation,
        }
    }
    fn inspect(&self) -> Result<Identity> {
        let env = self.cfg.layout.environment(self.cfg.ee);
        let rev = read(&self.m, env.revision)?;
        let count = read(&self.m, env.count)?;
        let revision = rev.get(Revision::VERSION) as u8;
        let pipes = count.get(Count::NUM_PIPES) as u8;
        let environments = rev.get(Revision::NUM_EES) as u8;
        let extended = count.is_set(Count::DATA_ADDR_BUS_WIDTH);
        if !(2..=0x2f).contains(&revision) {
            return Err(Unsupported::Revision(revision).into());
        }
        if self.cfg.ee >= environments || self.cfg.channels.iter().any(|ch| ch.id >= pipes) {
            return Err(Invalid::Pipe.into());
        }
        if self.cfg.dma_bits > 32 && !extended {
            return Err(Unsupported::Width.into());
        }
        Ok(Identity {
            revision,
            pipes,
            environments,
            extended,
            commands: self.cfg.commands && rev.is_set(Revision::CMD_DESC_EN),
        })
    }
    fn reset(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        let ctrl = read(&self.m, v14::CTRL)?;
        let clear = ctrl.without(Control::EN).without(Control::SW_RST);
        self.global = true;
        self.m.write(v14::CTRL, clear.with(Control::SW_RST, 1));
        h.fence(Fence::Full);
        self.m.write(v14::CTRL, clear);
        h.fence(Fence::Full);
        self.m.write(
            v14::CTRL,
            clear
                .without(Control::CACHE_MISS_ERR_RESP_EN)
                .with(Control::LOCAL_CLK_GATING, u32::from(self.cfg.clock_gating))
                .with(Control::EN, 1),
        );
        self.m
            .write(v14::DESC_CNT_TRSHLD, u32::from(self.cfg.threshold));
        // linux: BAM_CNFG_BITS_DEFAULT. BAM_FULL_PIPE remains clear.
        self.m.write(v14::CNFG_BITS, 0x0fff_f004);
        self.m.write(v14::IRQ_CLR, 0x1e);
        self.m.write(v14::IRQ_EN, 6);
        Ok(())
    }
    async fn handoff<H: Hal + ?Sized>(&mut self, h: &H, id: &mut Identity) -> Result<()> {
        let env = self.cfg.layout.environment(self.cfg.ee);
        let bound = self.cfg.timeouts.state;
        if self.cfg.owner == Owner::Granted {
            let attr = wait::until(h, Wait::Enabled, bound, || {
                match env.bitmap(&self.m, env.attr) {
                    Ok(value) if value >> 31 == 0 => None,
                    other => Some(other),
                }
            })
            .await??;
            if attr & self.cfg.mask() != self.cfg.mask() {
                return Err(Fault::Denied.into());
            }
        } else {
            if self.cfg.owner == Owner::Local {
                self.reset(h)?;
            }
            wait::bit(
                h,
                Wait::Enabled,
                &self.m,
                v14::CTRL,
                Control::EN,
                true,
                bound,
            )
            .await?;
            if self.global
                && (read(&self.m, v14::IRQ_EN)? & 0x1e != 6
                    || read(&self.m, v14::DESC_CNT_TRSHLD)? & 0xffff
                        != u32::from(self.cfg.threshold))
            {
                return Err(Fault::Configuration.into());
            }
            if self.cfg.commands {
                id.commands &= env.bitmap(&self.m, v14::CNFG_BITS)? & (1 << 27) != 0;
            }
        }
        for q in &self.queues {
            if read(&self.m, q.regs.ctrl)?.is_set(PipeControl::EN) {
                return Err(Fault::Busy.into());
            }
        }
        self.acquired = true;
        Ok(())
    }
    fn interrupts(&self, enable: bool) -> Result<()> {
        let env = self.cfg.layout.environment(self.cfg.ee);
        let mut requested = self.cfg.mask();
        if self.global {
            requested |= 1 << 31;
        }
        let mask = env.bitmap(&self.m, env.mask)?;
        let next = if enable {
            mask | requested
        } else {
            mask & !requested
        };
        if next != mask {
            self.m.write(env.mask, next);
            // Other bits belong to independent pipes in the same EE.
            if env.bitmap(&self.m, env.mask)? & requested != next & requested {
                return Err(Fault::Configuration.into());
            }
        }
        Ok(())
    }
    fn pulse(&self, h: &(impl Barrier + ?Sized), regs: regs::Channel) {
        self.m.write(regs.rst, 1);
        h.fence(Fence::Full);
        self.m.write(regs.rst, 0);
        h.fence(Fence::Full);
    }
    async fn program<H: Hal + ?Sized>(&self, h: &H, pipe: Pipe, id: Identity) -> Result<()> {
        let ch = self.cfg.channels[pipe.index()];
        let q = &self.queues[pipe.index()];
        let r = q.regs;
        self.pulse(h, r);
        let ctrl = PipeControl(0)
            .with(PipeControl::SYS_MODE, 1)
            .with(PipeControl::DIRECTION, pipe.index() as u32)
            .with(PipeControl::LOCK_GROUP, u32::from(ch.group))
            .with(PipeControl::SYS_STRM, u32::from(ch.streaming));
        self.m.write(r.ctrl, ctrl);
        self.m.write(r.base, q.range.addr.0 as u32);
        if id.extended {
            self.m.write(r.high, (q.range.addr.0 >> 32) as u32);
        }
        self.m.write(r.sizes, q.range.len);
        self.m.write(r.threshold, u32::from(ch.threshold));
        self.m.write(r.clear, PipeIrq(0xff));
        let irq = if self.cfg.layout == Layout::V1_4 {
            0x31
        } else {
            0xf1
        };
        self.m.write(r.enable, PipeIrq(irq));
        // linux: print_bam_pipe_selected_reg reads both FIFO address words.
        // Never set P_CTRL.EN with stale geometry from a previous owner.
        if read(&self.m, r.base)? != q.range.addr.0 as u32
            || (id.extended && read(&self.m, r.high)? & 15 != (q.range.addr.0 >> 32) as u32)
            || read(&self.m, r.enable)?.0 & 0xff != irq
            || read(&self.m, r.threshold)? & 0xffff != u32::from(ch.threshold)
            || read(&self.m, r.sizes)? & 0xffff != q.range.len
            || read(&self.m, r.cursor)?.get(regs::Offset::DESC) != 0
        {
            return Err(Fault::Configuration.into());
        }
        h.fence(Fence::Full);
        self.m.write(r.ctrl, ctrl.with(PipeControl::EN, 1));
        let active = wait::bit(
            h,
            Wait::Pipe,
            &self.m,
            r.ctrl,
            PipeControl::EN,
            true,
            self.cfg.timeouts.state,
        )
        .await?;
        if active.without(PipeControl::EN).0 & 0x1f_0038 != ctrl.0 {
            return Err(Fault::Configuration.into());
        }
        Ok(())
    }
    async fn acquire<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        let mut id = self.inspect()?;
        self.handoff(h, &mut id).await?;
        self.interrupts(false)?;
        self.program(h, Pipe::Consumer, id).await?;
        self.program(h, Pipe::Producer, id).await?;
        self.interrupts(true)?;
        self.identity = Some(id);
        Ok(())
    }
    /// Acquire both channels. Stop after an interrupted or failed start.
    pub async fn start<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.generation = self.generation.checked_add(1).ok_or(Invalid::State)?;
        self.fault = None;
        enter(h, &mut self.state, State::Starting);
        let result = self.acquire(h).await;
        self.finish(h, result, State::Running)
    }
    fn finish(
        &mut self,
        h: &(impl Diag + ?Sized),
        result: Result<()>,
        success: State,
    ) -> Result<()> {
        if let Err(error) = result {
            self.fault = Some(error);
            enter(h, &mut self.state, State::Failed);
        } else {
            enter(h, &mut self.state, success);
        }
        result
    }
    fn running(&self) -> Result<()> {
        if let Some(e) = self.fault {
            return Err(e);
        }
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    fn latch<T>(&mut self, result: Result<T>) -> Result<T> {
        if let Err(e) = result {
            self.fault = Some(e);
        }
        result
    }
    /// Latch asynchronous faults and report whether service is needed.
    pub fn on_irq(&mut self, irq: Irq) -> Result<bool> {
        if !self.acquired {
            return Err(Invalid::State.into());
        }
        if irq.source != irq::Source::new(&self.cfg, self.generation) {
            return Err(Invalid::Stale.into());
        }
        self.latch(irq.check(&self.cfg))?;
        Ok(irq.any())
    }
    fn service(&mut self) -> Result<()> {
        let result = irq::take(&self.m, &self.cfg).and_then(|irq| irq.check(&self.cfg));
        self.latch(result)
    }
    /// Remaining posting capacity, excluding the permanent empty slot.
    pub fn free(&self, pipe: Pipe) -> usize {
        if self.running().is_ok() {
            self.cursor(pipe).free()
        } else {
            0
        }
    }
    /// Preflight a complete scatter list and publish through one doorbell.
    pub fn submit<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        pipe: Pipe,
        batch: &[Descriptor],
    ) -> Result<()> {
        self.running()?;
        let commands = self.identity.ok_or(Invalid::State)?.commands;
        let i = pipe.index();
        let locked = self.queues[i].preflight(
            batch,
            self.cfg.limit(),
            commands,
            self.queues[1 - i].range,
        )?;
        self.service()?;
        self.queues[i].publish(b, &self.m, batch, locked)
    }
    /// Reclaim one descriptor, verifying every producer writeback.
    pub fn poll<B: Barrier + ?Sized>(&mut self, b: &B, pipe: Pipe) -> Result<Option<Completion>> {
        self.running()?;
        self.service()?;
        let result = self.queues[pipe.index()].poll(b, &self.m);
        self.latch(result)
    }
    /// Wait until hardware has consumed every descriptor submitted to
    /// the selected pipe. Completions remain available through poll.
    pub async fn drain<H: Hal + ?Sized>(&mut self, h: &H, pipe: Pipe) -> Result<()> {
        self.running()?;
        let q = &self.queues[pipe.index()];
        let result = wait::until(h, Wait::Drain, self.cfg.timeouts.drain, || {
            let count = irq::take(&self.m, &self.cfg)
                .and_then(|irq| irq.check(&self.cfg))
                .and_then(|()| q.completed(&self.m));
            match count {
                Ok(n) if n != q.cursor.pending() => None,
                Ok(_) => Some(Ok(())),
                Err(e) => Some(Err(e)),
            }
        })
        .await?;
        self.latch(result)?;
        h.fence(Fence::DmaRead);
        Ok(())
    }
    async fn halt<H: Hal + ?Sized>(&self, h: &H, paused: bool) -> Result<()> {
        irq::accessible(&self.m, &self.cfg)?;
        for q in &self.queues {
            self.m.write(q.regs.halt, Halt(u32::from(paused)));
            wait::bit(
                h,
                Wait::Halt,
                &self.m,
                q.regs.halt,
                Halt::HALT,
                paused,
                self.cfg.timeouts.state,
            )
            .await?;
        }
        Ok(())
    }
    /// Assert halt controls. In-flight DMA may still finish.
    pub async fn pause<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.running()?;
        enter(h, &mut self.state, State::Pausing);
        let result = self.halt(h, true).await;
        self.finish(h, result, State::Paused)
    }
    /// Resume queued descriptors without resetting either cursor.
    pub async fn resume<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::Paused {
            return Err(Invalid::State.into());
        }
        if let Some(error) = self.fault {
            return Err(error);
        }
        enter(h, &mut self.state, State::Resuming);
        let result = self.halt(h, false).await;
        self.finish(h, result, State::Running)
    }
    async fn release<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.acquired {
            irq::accessible(&self.m, &self.cfg)?;
            self.interrupts(false)?;
            for q in &self.queues {
                let r = q.regs;
                self.m.write(r.enable, PipeIrq(0));
                self.m
                    .write(r.ctrl, read(&self.m, r.ctrl)?.without(PipeControl::EN));
                self.pulse(h, r);
                wait::bit(
                    h,
                    Wait::Pipe,
                    &self.m,
                    r.ctrl,
                    PipeControl::EN,
                    false,
                    self.cfg.timeouts.state,
                )
                .await?;
                if read(&self.m, r.enable)?.0 & 0xff != 0 {
                    return Err(Fault::Configuration.into());
                }
                self.m.write(r.clear, PipeIrq(0xff));
            }
            self.acquired = false;
        }
        if self.global {
            self.m.write(v14::IRQ_EN, 0);
            if read(&self.m, v14::IRQ_EN)? & 0x1e != 0 {
                return Err(Fault::Configuration.into());
            }
            let ctrl = read(&self.m, v14::CTRL)?.without(Control::EN);
            self.m.write(v14::CTRL, ctrl);
            wait::bit(
                h,
                Wait::Enabled,
                &self.m,
                v14::CTRL,
                Control::EN,
                false,
                self.cfg.timeouts.state,
            )
            .await?;
            self.global = false;
        }
        h.fence(Fence::Full);
        self.clear();
        Ok(())
    }
    fn clear(&mut self) {
        for q in &mut self.queues {
            q.reset();
        }
        self.fault = None;
        self.identity = None;
        self.global = false;
        self.acquired = false;
    }
    /// Reclaim the pair. No payload or FIFO may be freed after an
    /// error until a successful retry or confirmed external isolation.
    pub async fn stop<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        enter(h, &mut self.state, State::Stopping);
        let result = self.release(h).await;
        self.finish(h, result, State::Stopped)
    }
    /// Acknowledge external DMA isolation and reset, e.g. after remote
    /// subsystem failure. No register access is performed.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.clear();
        enter(h, &mut self.state, State::Stopped);
    }
}
impl<M: Mmio, D: DmaBuffer> Engine for Controller<'_, M, D> {
    type Error = Error;
    fn start<H: Hal + ?Sized>(&mut self, h: &H) -> impl Future<Output = Result<()>> {
        Self::start(self, h)
    }
    fn free(&self, pipe: Pipe) -> usize {
        Self::free(self, pipe)
    }
    fn submit<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        pipe: Pipe,
        descriptors: &[Descriptor],
    ) -> Result<()> {
        Self::submit(self, b, pipe, descriptors)
    }
    fn poll<B: Barrier + ?Sized>(&mut self, b: &B, pipe: Pipe) -> Result<Option<Completion>> {
        Self::poll(self, b, pipe)
    }
    fn stop<H: Hal + ?Sized>(&mut self, h: &H) -> impl Future<Output = Result<()>> {
        Self::stop(self, h)
    }
}
