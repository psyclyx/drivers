//! One GPI instance. linux: gpi_config, gpi_send_cmd,
//! gpi_alloc_ev_chan, gpi_alloc_chan and gpi_free_chan_resources.
use crate::{
    Buffers, Error, Fault, Invalid, Irq, IrqHandle, Queues, Result, Wait,
    regs::{
        CH_CMD, CH_CNTXT_0, CH_DOORBELL_1, CH_QOS, CH_R_LENGTH, CH_RING_BASE_LSB, CH_RING_BASE_MSB,
        CH_SCRATCH_0, CH_SCRATCH_1, CH_SCRATCH_2, CH_SCRATCH_3, CNTXT_GLOB_IRQ_CLR,
        CNTXT_GLOB_IRQ_EN, CNTXT_GPII_IRQ_CLR, CNTXT_GPII_IRQ_EN, CNTXT_INTSET, CNTXT_MSI_BASE_LSB,
        CNTXT_MSI_BASE_MSB, CNTXT_SCRATCH_0, CNTXT_SCRATCH_1, CNTXT_SRC_CH_IRQ_CLR,
        CNTXT_SRC_CH_IRQ_MSK, CNTXT_SRC_EV_CH_IRQ_CLR, CNTXT_SRC_EV_CH_IRQ_MSK,
        CNTXT_SRC_IEOB_IRQ_CLR, CNTXT_SRC_IEOB_IRQ_MSK, CNTXT_TYPE_IRQ, CNTXT_TYPE_IRQ_MSK,
        ERROR_LOG, EV_CH_CMD, EV_CH_DOORBELL_0, EV_CH_DOORBELL_1, EV_CNTXT_0, EV_R_LENGTH,
        EV_RING_BASE_LSB, EV_RING_BASE_MSB, EV_RING_INT_MOD, EV_RING_INTVEC, EV_RING_MSI_LSB,
        EV_RING_MSI_MSB, EV_RING_RP_UPDATE_LSB, EV_RING_RP_UPDATE_MSB,
    },
    regs::{
        CH_CONFIG, CNTXT_SRC_EV_CH_IRQ, CNTXT_SRC_GPII_CH_IRQ, EV_CONFIG, checked, fields, read,
    },
};
use dma::gpi::{Completion, Engine, Progress, Protocol, Request};
use hw::{
    Barrier, Bound, Diag, DmaBuffer, Fence, Hal, Mmio, Reg, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
/// Control path deadlines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Context state transition.
    pub command: Bound,
    /// One serial transfer in execute.
    pub transaction: Bound,
}

impl Timeouts {
    /// CMD_TIMEOUT_MS and SPI_XFER_TIMEOUT_MS.
    pub const LINUX: Self = Self {
        command: Bound::new(ms(250), us(10)),
        transaction: Bound::new(ms(250), us(4)),
    };
}
/// Instance assignment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// QUP serial engine index.
    pub engine: u8,
    /// Loaded serial firmware.
    pub protocol: Protocol,
    /// Control path limits.
    pub timeouts: Timeouts,
}

impl Config {
    /// Assign a caller-selected engine.
    pub const fn new(engine: u8, protocol: Protocol) -> Self {
        Self {
            engine,
            protocol,
            timeouts: Timeouts::LINUX,
        }
    }
}
/// RX channel UART sideband command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum UartCommand {
    /// Force a software stale event.
    Stale = 32,
    /// Assert ready for receive.
    Ready = 33,
    /// Deassert ready for receive.
    NotReady = 34,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Instance supplied.
    New,
    /// Acquiring the event and transfer rings.
    Acquiring,
    /// Rings programmed.
    Configured,
    /// Both channels active.
    Running,
    /// Halting transfers.
    Pausing,
    /// Channels stopped, configuration retained.
    Paused,
    /// Draining and resetting channels.
    Stopping,
    /// All contexts released.
    Stopped,
    /// Command failed, keep mappings until stop succeeds.
    Failed,
}
hw::staged! {
    State {
        New => Attached,
        Acquiring => Handoff,
        Configured => Configured,
        Running => Running,
        Pausing => Handoff,
        Paused => Configured,
        Stopping => Handoff,
        Stopped => Stopped,
        Failed => Failed,
    }
}
#[derive(Clone, Copy, Debug)]
struct Command {
    channel: usize,
    op: u8,
}
impl Command {
    const fn new(channel: usize, op: u8) -> Self {
        Self { channel, op }
    }
    const fn event(self) -> bool {
        self.channel == 2
    }
    const fn word(self) -> u32 {
        (self.op as u32) << 24 | if self.event() { 0 } else { self.channel as u32 }
    }
    const fn expected(self) -> Option<u8> {
        match self.op {
            0 | 9 => Some(1),
            1 => Some(2),
            2 => Some(3),
            10 => Some(0),
            _ => None,
        }
    }
    fn context(self) -> Reg<u32> {
        if self.event() {
            EV_CNTXT_0
        } else {
            CH_CNTXT_0.at(self.channel, 128)
        }
    }
    fn completed(self, irq: Irq) -> bool {
        if self.event() {
            irq.event
        } else {
            irq.channels & (1 << self.channel) != 0
        }
    }
}
/// Controller for a pair of DMA channels and their event queue.
#[derive(Debug)]
pub struct Controller<M, D> {
    m: M,
    cfg: Config,
    queues: Queues<D>,
    state: State,
    channels: [u8; 3],
    command: Option<Command>,
    fault: Option<Error>,
    generation: u64,
}
impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Validate buffers and engine identity without touching hardware.
    pub fn new(m: M, buffers: Buffers<D>, cfg: Config) -> Result<Self> {
        if cfg.engine > 7 {
            return Err(Invalid::Engine.into());
        }
        Ok(Self {
            m,
            cfg,
            queues: Queues::new(buffers)?,
            state: State::New,
            channels: [0; 3],
            command: None,
            fault: None,
            generation: 0,
        })
    }
    /// Current controller phase.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Retained failure on the synchronous data path.
    pub const fn fault(&self) -> Option<Error> {
        self.fault
    }
    /// View submission progress.
    pub const fn queues(&self) -> &Queues<D> {
        &self.queues
    }
    /// Reclaim the three DMA allocations after successful shutdown.
    pub fn into_buffers(self) -> Buffers<D> {
        self.queues.into_buffers()
    }
    fn running(&self) -> Result<()> {
        if self.state != State::Running || self.command.is_some() {
            return Err(Invalid::State.into());
        }
        if let Some(e) = self.fault {
            return Err(e);
        }
        Ok(())
    }
    fn interrupts(&self, enable: bool) -> Result<()> {
        let m = &self.m;
        read(m, CNTXT_TYPE_IRQ)?;
        checked(m, CNTXT_TYPE_IRQ_MSK, 0)?;
        for (r, v) in [
            (CNTXT_SRC_IEOB_IRQ_MSK, 1),
            (CNTXT_SRC_CH_IRQ_MSK, 3),
            (CNTXT_SRC_EV_CH_IRQ_MSK, 1),
            (CNTXT_GLOB_IRQ_EN, 1),
            (CNTXT_GPII_IRQ_EN, 15),
        ] {
            checked(m, r, if enable { v } else { 0 })?;
        }
        if enable {
            for r in [
                CNTXT_MSI_BASE_LSB,
                CNTXT_MSI_BASE_MSB,
                CNTXT_SCRATCH_0,
                CNTXT_SCRATCH_1,
                ERROR_LOG,
            ] {
                m.write(r, 0);
            }
            checked(m, CNTXT_INTSET, 1)?;
            m.write(CNTXT_SRC_CH_IRQ_CLR, 3);
            m.write(CNTXT_SRC_EV_CH_IRQ_CLR, 1);
            m.write(CNTXT_SRC_IEOB_IRQ_CLR, 1);
            m.write(CNTXT_GLOB_IRQ_CLR, 15);
            m.write(CNTXT_GPII_IRQ_CLR, 15);
            checked(m, CNTXT_TYPE_IRQ_MSK, 0x4f)?;
        }
        read(m, CNTXT_TYPE_IRQ)?;
        Ok(())
    }
    fn step_cmd(&mut self, cmd: Command) -> Result<bool> {
        let irq = IrqHandle(&self.m, self.generation).take_irq()?;
        if !cmd.completed(irq) {
            irq.check()?;
            return Ok(false);
        }
        // linux: a deallocated context may be unreadable. The command
        // interrupt itself establishes completion for this operation.
        let state = if cmd.op == 10 {
            0
        } else {
            ((read(&self.m, cmd.context())? >> 20) & 15) as u8
        };
        self.channels[cmd.channel] = state;
        if state == 4 {
            return Ok(false);
        }
        // The channel interrupt identifies the channel, not the opcode.
        // Reap a repeated edge or retry a dropped W1C before allowing
        // the next command to consume this same completion.
        let (source, bit) = if cmd.event() {
            (CNTXT_SRC_EV_CH_IRQ, 1)
        } else {
            (CNTXT_SRC_GPII_CH_IRQ, 1 << cmd.channel)
        };
        if read(&self.m, source)? & bit != 0 {
            irq.check()?;
            return Ok(false);
        }
        self.command = None;
        irq.check()?;
        if state == 15 || cmd.expected().is_some_and(|v| v != state) {
            return Err(Fault::State(state).into());
        }
        Ok(true)
    }
    async fn finish_cmd<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let Some(cmd) = self.command else {
            return Ok(());
        };
        let label = if cmd.event() {
            Wait::Event
        } else {
            Wait::Channel
        };
        wait::until(h, label, self.cfg.timeouts.command, || {
            match self.step_cmd(cmd) {
                Ok(false) => None,
                Ok(true) => Some(Ok(())),
                Err(e) => Some(Err(e)),
            }
        })
        .await?
    }
    async fn send<H: Hal + ?Sized>(&mut self, h: &H, channel: usize, op: u8) -> Result<()> {
        if self.command.is_some() {
            return Err(Invalid::Pending.into());
        }
        let cmd = Command::new(channel, op);
        self.command = Some(cmd);
        h.fence(Fence::DmaWrite);
        self.m
            .write(if cmd.event() { EV_CH_CMD } else { CH_CMD }, cmd.word());
        self.finish_cmd(h).await
    }
    fn setup_event(&self, b: &(impl Barrier + ?Sized)) -> Result<()> {
        let events = &self.queues.events;
        let bus = events.bus_addr().0;
        let m = &self.m;
        fields(m, EV_CNTXT_0, 0x1001_0002, EV_CONFIG)?;
        checked(m, EV_R_LENGTH, events.len() as u32)?;
        checked(m, EV_RING_BASE_LSB, bus as u32)?;
        checked(m, EV_RING_BASE_MSB, (bus >> 32) as u32)?;
        m.write(EV_CH_DOORBELL_1, (bus >> 32) as u32);
        for r in [
            EV_RING_INT_MOD,
            EV_RING_INTVEC,
            EV_RING_MSI_LSB,
            EV_RING_MSI_MSB,
            EV_RING_RP_UPDATE_LSB,
            EV_RING_RP_UPDATE_MSB,
        ] {
            m.write(r, 0);
        }
        b.fence(Fence::DmaWrite);
        m.write(EV_CH_DOORBELL_0, self.queues.recycled().0 as u32);
        Ok(())
    }
    fn setup_channel(&self, i: usize) -> Result<()> {
        let ring = if i == 0 {
            &self.queues.tx
        } else {
            &self.queues.rx
        };
        let bus = ring.bus_addr().0;
        let pair = u32::from(i == 0);
        let scratch = pair << 16 | (self.cfg.protocol as u32) << 4 | u32::from(self.cfg.engine);
        fields(
            &self.m,
            CH_CNTXT_0.at(i, 128),
            0x1000_0002 | pair << 3,
            CH_CONFIG,
        )?;
        for (r, v) in [
            (CH_R_LENGTH, ring.len_bytes() as u32),
            (CH_RING_BASE_LSB, bus as u32),
            (CH_RING_BASE_MSB, (bus >> 32) as u32),
            (CH_SCRATCH_0, scratch),
        ] {
            checked(&self.m, r.at(i, 128), v)?;
        }
        for (r, v) in [
            (CH_SCRATCH_1, 0),
            (CH_SCRATCH_2, 0),
            (CH_SCRATCH_3, 0),
            (CH_QOS, 1),
        ] {
            self.m.write(r.at(i, 128), v);
        }
        self.m.write(CH_DOORBELL_1.at(i, 8), (bus >> 32) as u32);
        Ok(())
    }
    async fn run<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        for i in 0..2 {
            self.send(h, i, 1).await?;
        }
        Ok(())
    }
    fn end(&mut self, h: &(impl Diag + ?Sized), result: Result<()>, next: State) -> Result<()> {
        enter(
            h,
            &mut self.state,
            if result.is_ok() { next } else { State::Failed },
        );
        result
    }
    /// Allocate and program the event ring, then acquire and start
    /// both empty transfer channels. The caller supplies an unowned instance.
    pub async fn start<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.generation = self.generation.checked_add(1).ok_or(Invalid::State)?;
        enter(h, &mut self.state, State::Acquiring);
        let result = async {
            self.interrupts(true)?;
            self.queues.reset();
            self.send(h, 2, 0).await?;
            self.setup_event(h)?;
            for i in 0..2 {
                self.send(h, i, 0).await?;
                self.setup_channel(i)?;
            }
            enter(h, &mut self.state, State::Configured);
            self.run(h).await
        }
        .await;
        self.end(h, result, State::Running)
    }
    /// Stop idle channels while retaining ring cursors. Complete pending
    /// work and release any shared sequencer lock first.
    pub async fn pause<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.running()?;
        if self.queues.pending() || self.queues.locked() {
            return Err(Invalid::Pending.into());
        }
        enter(h, &mut self.state, State::Pausing);
        let result = self.halt(h).await;
        self.end(h, result, State::Paused)
    }
    /// Restart from retained context and cursors.
    pub async fn resume<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::Paused {
            return Err(Invalid::State.into());
        }
        self.generation = self.generation.checked_add(1).ok_or(Invalid::State)?;
        enter(h, &mut self.state, State::Configured);
        let result = self.run(h).await;
        self.end(h, result, State::Running)
    }
    async fn halt<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        for i in 0..2 {
            if self.channels[i] == 2 {
                self.send(h, i, 2).await?;
            }
        }
        Ok(())
    }
    /// Issue a UART-specific RX sideband command.
    pub async fn uart<H: Hal + ?Sized>(&mut self, h: &H, cmd: UartCommand) -> Result<()> {
        self.running()?;
        if self.cfg.protocol != Protocol::Uart {
            return Err(Invalid::Protocol.into());
        }
        let result = self.send(h, 1, cmd as u8).await;
        self.end(h, result, State::Running)
    }
    /// Complete any cancelled command, halt transfers and deallocate
    /// the three contexts. Retry after a late command completion.
    pub async fn stop<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        if matches!(self.state, State::New | State::Stopped) {
            return Ok(());
        }
        enter(h, &mut self.state, State::Stopping);
        let result = async {
            let interrupted = self.command;
            self.finish_cmd(h).await?;
            self.halt(h).await?;
            for i in 0..2 {
                if self.channels[i] != 0 {
                    if !interrupted.is_some_and(|cmd| cmd.op == 9 && cmd.channel == i) {
                        self.send(h, i, 9).await?;
                    }
                    self.send(h, i, 10).await?;
                }
            }
            if self.channels[2] != 0 {
                self.send(h, 2, 10).await?;
            }
            self.interrupts(false)?;
            h.fence(Fence::Full);
            self.fault = None;
            self.queues.reset();
            Ok(())
        }
        .await;
        self.end(h, result, State::Stopped)
    }
    /// Clone the IRQ top half. Retire it before channel commands.
    /// Obtain a fresh handle after resume or a new allocation.
    pub fn irq_handle(&self) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        self.running()?;
        Ok(IrqHandle(self.m.clone(), self.generation))
    }
    /// Latch a controller fault or return whether to drain the event queue.
    /// Pass a record from [`IrqHandle::take_irq`] for this run.
    #[inline]
    pub fn on_irq(&mut self, irq: Irq) -> Result<bool> {
        self.running()?;
        if irq.generation != self.generation {
            return Err(Invalid::Stale.into());
        }
        let result = irq.check().and_then(|()| {
            for i in 0..2 {
                if irq.channels & (1 << i) != 0 {
                    let state = ((read(&self.m, CH_CNTXT_0.at(i, 128))? >> 20) & 15) as u8;
                    self.channels[i] = state;
                    if state != 2 {
                        return Err(Fault::State(state).into());
                    }
                }
            }
            Ok(irq.available)
        });
        if let Err(e) = result {
            self.fault = Some(e);
        }
        result
    }
    /// Submit one transaction. All parameters are checked before publishing either channel.
    #[inline]
    pub fn submit<B: Barrier + ?Sized>(&mut self, b: &B, req: Request) -> Result<()> {
        self.running()?;
        self.queues.submit(b, &self.m, self.cfg.protocol, req)
    }
    /// Service faults and consume at most one completion.
    #[inline]
    pub fn poll<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Progress> {
        self.running()?;
        let irq = IrqHandle(&self.m, self.generation).take_irq()?;
        self.on_irq(irq)?;
        let result = self.queues.poll(b, &self.m);
        if let Err(e) = result {
            self.fault = Some(e);
        }
        result
    }
    /// Submit and wait for both completions. Use the explicit poll API
    /// if unsolicited firmware events need separate handling.
    pub async fn execute<H: Hal + ?Sized>(&mut self, h: &H, req: Request) -> Result<Completion> {
        self.submit(h, req)?;
        wait::until(
            h,
            Wait::Transaction,
            self.cfg.timeouts.transaction,
            || match self.poll(h) {
                Ok(Progress::Pending) => None,
                Ok(Progress::Notify(e)) if e.status == 0 => None,
                Ok(Progress::Notify(e)) => Some(Err(Fault::Notification(e.status).into())),
                Ok(Progress::Done(c)) if c.unexpected || c.status != 0 => {
                    Some(Err(Fault::Transfer(c.status).into()))
                }
                Ok(Progress::Done(c)) => Some(Ok(c)),
                Err(e) => Some(Err(e)),
            },
        )
        .await?
    }
}
impl<M: Mmio, D: DmaBuffer> Engine for Controller<M, D> {
    type Error = Error;
    fn protocol(&self) -> Protocol {
        self.cfg.protocol
    }
    async fn start<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        Self::start(self, h).await
    }
    fn submit<B: Barrier + ?Sized>(&mut self, b: &B, req: Request) -> Result<()> {
        Self::submit(self, b, req)
    }
    fn poll<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Progress> {
        Self::poll(self, b)
    }
    async fn stop<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        Self::stop(self, h).await
    }
}
