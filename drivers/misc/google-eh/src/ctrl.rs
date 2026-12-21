//! Clocked controller and bounded lifecycle transitions.
//! linux: eh_hw_init, eh_compr_fifo_init, eh_suspend and eh_resume.
use crate::{
    Command, Completion, Error, Fault, Invalid, Irq, IrqHandle, Layout, Outcome, PAGE, Queue,
    Result, Source, Ticket, Unsupported, Wait,
    command::Commands,
    queue::overlaps,
    regs::status,
    regs::{
        CDESC_CTRL, CDESC_LOC, ENABLED, ERROR, FIFO_RESET, GCTRL, HALTED, HWFEATURES, HWFEATURES2,
        HWID, INTRP_MASK_CMP, INTRP_MASK_DCMP, INTRP_MASK_ERROR, SIZE_LIMIT,
    },
    wire::{self, MAX_COMMANDS},
};
use hw::{
    Bound, Diag, DmaBuffer, Fence, Field, Hal, Mmio, Segment,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
hw::flags! {
    /// Silicon integration workarounds.
    pub struct Quirks(u8){
        /// Global control reset must be performed by the platform.
        IGNORE_GCTRL_RESET = 0, "EH_QUIRK_IGNORE_GCTRL_RESET";
    }
}
/// Control and page completion deadlines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Global reset.
    pub global: Bound,
    /// FIFO reset.
    pub fifo: Bound,
    /// Disable and drain.
    pub idle: Bound,
    /// Next compression result.
    pub compress: Bound,
    /// Decompression result.
    pub decompress: Bound,
}

impl Timeouts {
    /// The Linux 100 by 10 µs reset budget and 500 ms command
    /// timeout, with finite budgets on FIFO reset and drain as well.
    pub const LINUX: Self = Self {
        global: Bound::new(ms(1), us(10)),
        fifo: Bound::new(ms(1), us(1)),
        idle: Bound::new(ms(500), us(10)),
        compress: Bound::new(ms(500), us(5)),
        decompress: Bound::new(ms(500), us(1)),
    };
}
/// FIFO and independent command allocation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Physical descriptor count, a power of two in 2..=32768.
    pub depth: u32,
    /// Number of command banks to own.
    pub commands: u8,
    /// Block layout per output page.
    pub layout: Layout,
    /// Reset wiring.
    pub quirks: Quirks,
    /// Polling policy.
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux compression depth and upper command count.
    pub const LINUX: Self = Self {
        depth: 512,
        commands: MAX_COMMANDS,
        layout: Layout::Page,
        quirks: Quirks::NONE,
        timeouts: Timeouts::LINUX,
    };
}
/// Reported hardware features.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Vendor identifier.
    pub vendor: u16,
    /// Device identifier.
    pub device: u16,
    /// Raw HWFEATURES.
    pub features: u64,
    /// Raw HWFEATURES2.
    pub features2: u64,
    /// Number of decompression command banks.
    pub commands: u8,
    /// Supports status writeback.
    pub result: bool,
}

impl Detected {
    /// Validate the type-zero descriptor ABI and requested command banks.
    pub fn decode(
        id: u64,
        features: u64,
        features2: u64,
        commands: u8,
        result: bool,
    ) -> Result<Self> {
        let format = ((features2 >> 5) & 7) as u8;
        if format != 0 {
            return Err(Error::Unsupported(Unsupported::Descriptor(format)));
        }
        let n = (features2 >> 8) as u8;
        if commands > n {
            return Err(Error::Unsupported(Unsupported::Commands(n)));
        }
        let writeback = features2 & (1 << 23) != 0;
        if result && !writeback {
            return Err(Error::Unsupported(Unsupported::Result));
        }
        Ok(Self {
            vendor: (id >> 16) as u16,
            device: id as u16,
            features,
            features2,
            commands: n,
            result: writeback,
        })
    }
}
/// DMA storage. Each allocation must occupy a separate physical range.
/// Align page pools to 4096 bytes and the other two buffers to 64 bytes.
pub struct Buffers<D> {
    /// One 64-byte type-zero descriptor per FIFO entry.
    pub fifo: D,
    /// One compressed output page per entry.
    pub outputs: D,
    /// One staging page per command.
    pub bounce: D,
    /// Optional 64-byte cache line per command for result writeback.
    pub results: Option<D>,
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// DMA layout checked.
    Attached,
    /// Checking hardware capabilities.
    Probing,
    /// Global or FIFO reset underway.
    Resetting,
    /// Programming queue base and limits.
    Enabling,
    /// Page operations allowed.
    Running,
    /// Draining the engine.
    Disabling,
    /// Safe to gate clocks.
    Suspended,
    /// Engine stopped.
    Stopped,
    /// Reset or power recovery required.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Probing => Handoff,
        Resetting => Reset,
        Enabling => Configured,
        Running => Running,
        Disabling => Configured,
        Suspended => Stopped,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Exclusive owner of one Emerald Hill engine.
pub struct Controller<M, D> {
    m: M,
    cfg: Config,
    state: State,
    detected: Option<Detected>,
    fifo: Queue<D>,
    commands: Commands<D>,
}
impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Validate all memory extents and timeouts before MMIO.
    pub fn new(m: M, b: Buffers<D>, cfg: Config) -> Result<Self> {
        let t = cfg.timeouts;
        if [t.global, t.fifo, t.idle, t.compress, t.decompress]
            .iter()
            .any(|w| w.poll.is_zero())
        {
            return Err(Error::Invalid(Invalid::Timing));
        }
        let fifo = Queue::new(b.fifo, b.outputs, cfg.depth, cfg.layout)?;
        let commands = Commands::new(b.bounce, b.results, cfg.commands)?;
        let regions = commands.regions();
        for (i, r) in regions.iter().enumerate() {
            if let Some(a) = r
                && fifo
                    .regions()
                    .into_iter()
                    .chain(regions[..i].iter().copied().flatten())
                    .any(|s| overlaps(*a, s))
            {
                return Err(Error::Invalid(Invalid::Buffer));
            }
        }
        Ok(Self {
            m,
            cfg,
            fifo,
            commands,
            detected: None,
            state: State::Attached,
        })
    }
    /// Current lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last verified hardware identification.
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// Access FIFO progress without mutating the ring.
    pub const fn queue(&self) -> &Queue<D> {
        &self.fifo
    }
    /// How many decompression slots are still reserved.
    pub fn active_commands(&self) -> u32 {
        self.commands.count()
    }
    /// Return all DMA allocations. Confirm the engine is stopped first,
    /// or remove bus access and drain all activity externally.
    pub fn into_buffers(self) -> Buffers<D> {
        let (fifo, outputs) = self.fifo.into_buffers();
        Buffers {
            fifo,
            outputs,
            bounce: self.commands.bounce,
            results: self.commands.results,
        }
    }
    fn running(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(Error::Invalid(Invalid::State))
        }
    }
    fn identify(&self) -> Result<Detected> {
        let m = &self.m;
        let id = status(m, HWID)?;
        let features = m.read(HWFEATURES);
        let features2 = status(m, HWFEATURES2)?;
        Detected::decode(
            id,
            features,
            features2,
            self.cfg.commands,
            self.commands.results.is_some(),
        )
    }
    fn mask(&self) {
        for r in [INTRP_MASK_ERROR, INTRP_MASK_CMP, INTRP_MASK_DCMP] {
            self.m.write(r, u64::MAX);
        }
    }
    async fn initialize(&mut self, h: &(impl Hal + ?Sized), reset: bool) -> Result<Detected> {
        let info = self.identify()?;
        self.detected = Some(info);
        self.commands.result_supported = info.result;
        self.mask();
        enter(h, &mut self.state, State::Resetting);
        if reset && !self.cfg.quirks.contains(Quirks::IGNORE_GCTRL_RESET) {
            self.m.write(GCTRL, u64::MAX);
            wait::bit(
                h,
                Wait::Global,
                &self.m,
                GCTRL,
                Field::bit(0),
                false,
                self.cfg.timeouts.global,
            )
            .await?;
        }
        // linux: eh_compr_fifo_init. A FIFO reset owns the previous queue.
        h.fence(Fence::DmaWrite);
        self.m.write(CDESC_CTRL, FIFO_RESET);
        wait::bit(
            h,
            Wait::Fifo,
            &self.m,
            CDESC_CTRL,
            Field::bit(16),
            false,
            self.cfg.timeouts.fifo,
        )
        .await?;
        h.fence(Fence::DmaRead);
        self.fifo.reset();
        self.commands.reset();
        enter(h, &mut self.state, State::Enabling);
        self.m.write(CDESC_LOC, self.fifo.location());
        h.fence(Fence::DmaWrite);
        self.m.write(CDESC_CTRL, SIZE_LIMIT | ENABLED);
        let ctrl = status(&self.m, CDESC_CTRL)?;
        if ctrl & (ENABLED | HALTED | ERROR) != ENABLED
            || ctrl as u16 != 0
            || status(&self.m, CDESC_LOC)? != self.fifo.location()
        {
            return Err(Error::Device(Fault::Enable));
        }
        // Error IRQ only. Per-operation interrupt request bits stay clear.
        self.m.write(INTRP_MASK_ERROR, 0);
        status(&self.m, HWFEATURES2)?;
        Ok(info)
    }
    async fn boot(&mut self, h: &(impl Hal + ?Sized), reset: bool) -> Result<Detected> {
        enter(h, &mut self.state, State::Probing);
        let result = self.initialize(h, reset).await;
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
    /// Probe features and bring up an empty queue.
    pub async fn start(&mut self, h: &(impl Hal + ?Sized)) -> Result<Detected> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        self.boot(h, true).await
    }
    /// Discard outstanding operations only after a successful reset.
    /// With IGNORE_GCTRL_RESET an outstanding DCMD needs a platform reset.
    pub async fn recover(&mut self, h: &(impl Hal + ?Sized)) -> Result<Detected> {
        if self.commands.count() != 0 && self.cfg.quirks.contains(Quirks::IGNORE_GCTRL_RESET) {
            return Err(Error::Unsupported(Unsupported::Reset));
        }
        self.boot(h, true).await
    }
    /// Rebuild the empty FIFO after the caller reset the entire engine
    /// and drained all outstanding DMA. Invalidates every old command.
    pub async fn after_reset(&mut self, h: &(impl Hal + ?Sized)) -> Result<Detected> {
        self.boot(h, false).await
    }

    /// Restart a suspended engine after enabling power and clocks.
    pub async fn resume(&mut self, h: &(impl Hal + ?Sized)) -> Result<Detected> {
        if self.state != State::Suspended {
            return Err(Error::Invalid(Invalid::State));
        }
        self.boot(h, false).await
    }
    async fn disable(&mut self, h: &(impl Hal + ?Sized), stopped: State) -> Result<()> {
        self.running()?;
        if self.fifo.outstanding() != 0 || self.commands.count() != 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        enter(h, &mut self.state, State::Disabling);
        let result = async {
            let ctrl = status(&self.m, CDESC_CTRL)?;
            self.mask();
            h.fence(Fence::DmaWrite);
            self.m.write(CDESC_CTRL, ctrl & !ENABLED);
            let state = wait::bit(
                h,
                Wait::Disable,
                &self.m,
                CDESC_CTRL,
                Field::bit(17),
                false,
                self.cfg.timeouts.idle,
            )
            .await?;
            if state & ENABLED != 0 {
                return Err(Error::Device(Fault::Enable));
            }
            h.fence(Fence::DmaRead);
            Ok(())
        }
        .await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                stopped
            } else {
                State::Failed
            },
        );
        result
    }
    /// Refuse suspend until the caller has retired all requests.
    pub async fn suspend(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        self.disable(h, State::Suspended).await
    }
    /// Mask interrupts and halt the empty compression FIFO.
    pub async fn stop(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        self.disable(h, State::Stopped).await
    }
    /// Lend error interrupt registers independently of the worker.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle(self.m.clone())
    }
    /// Take an interrupt without cloning the MMIO mapping.
    pub fn take_irq(&self) -> Result<Irq> {
        IrqHandle(&self.m).take_irq()
    }
    /// Escalate fatal events. The caller retains the detailed snapshot.
    pub fn on_irq(&mut self, h: &(impl Diag + ?Sized), irq: Irq) -> Result<()> {
        self.running()?;
        if irq.fatal() {
            enter(h, &mut self.state, State::Failed);
            return Err(Error::Device(Fault::Engine(irq.condition)));
        }
        Ok(())
    }
    fn external(&self, s: Segment) -> Result<()> {
        if !wire::address(s.addr, u64::from(s.len)) {
            return Err(Error::Invalid(Invalid::Address));
        }
        if self
            .fifo
            .regions()
            .into_iter()
            .chain(self.commands.regions().into_iter().flatten())
            .any(|r| overlaps(r, s))
        {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        Ok(())
    }
    /// Publish one mapped, synchronized input page. None is backpressure.
    /// Retain the original page to handle an incompressible abort.
    pub fn submit(&mut self, h: &(impl Hal + ?Sized), page: Segment) -> Result<Option<Ticket>> {
        self.running()?;
        if !wire::page(page) {
            return Err(Error::Invalid(Invalid::Page));
        }
        self.external(page)?;
        if self.commands.destination_overlaps(page) {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        self.fifo.submit(&self.m, h, page)
    }
    /// Number of completed descriptors awaiting consumption.
    pub fn ready(&self) -> Result<u32> {
        self.running()?;
        self.fifo.ready(&self.m)
    }
    /// Wait until at least one ticket is complete. A timeout does not
    /// remove the input or free its slot.
    pub async fn wait_ready(&self, h: &(impl Hal + ?Sized)) -> Result<u32> {
        self.running()?;
        if self.fifo.outstanding() == 0 {
            return Err(Error::Invalid(Invalid::State));
        }
        wait::until(
            h,
            Wait::Compress,
            self.cfg.timeouts.compress,
            || match self.ready() {
                Ok(0) => None,
                result => Some(result),
            },
        )
        .await?
    }
    /// Retire one descriptor in order. Copy the output before releasing
    /// the borrow. A malformed completion requires recovery.
    pub fn poll(&mut self, h: &(impl Hal + ?Sized)) -> Result<Option<Completion<'_, D>>> {
        match self.ready() {
            Ok(0) => return Ok(None),
            Err(e @ Error::Device(_)) => {
                enter(h, &mut self.state, State::Failed);
                return Err(e);
            }
            Err(e) => return Err(e),
            Ok(_) => (),
        }
        let result = self.fifo.retire(h);
        if result
            .as_ref()
            .ok()
            .is_none_or(|r| r.outcome == Outcome::Halted)
        {
            enter(h, &mut self.state, State::Failed);
        }
        result.map(Some)
    }
    /// Launch one decompression to an exclusively mapped destination page.
    /// Hash validation is optional. None denotes all slots busy.
    pub fn decompress(
        &mut self,
        h: &(impl Hal + ?Sized),
        src: Source<'_>,
        dst: Segment,
        hash: Option<u32>,
    ) -> Result<Option<Command>> {
        self.running()?;
        self.external(dst)?;
        if let Source::Mapped(s) = src {
            if s.len == 0 || s.len as usize > PAGE {
                return Err(Error::Invalid(Invalid::Source));
            }
            self.external(Segment::new(s.addr, s.len.next_power_of_two().max(64)))?;
        }
        self.commands.submit(&self.m, h, src, dst, hash)
    }
    /// Check and retire a DCMD completion. The caller synchronizes the
    /// payload page for the CPU before using it. Only status one is success.
    pub fn poll_command(&mut self, h: &(impl Hal + ?Sized), tag: Command) -> Result<bool> {
        self.running()?;
        let result = self.commands.poll(&self.m, h, tag);
        if matches!(result,Err(Error::Device(Fault::Decompression(v))) if v!=4&&v!=6) {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
    /// Await a submitted DCMD. On timeout or cancellation the tag remains
    /// valid, the mappings stay live and a later poll can still succeed.
    pub async fn wait_command(&mut self, h: &(impl Hal + ?Sized), tag: Command) -> Result<()> {
        self.running()?;
        wait::until(
            h,
            Wait::Decompress,
            self.cfg.timeouts.decompress,
            || match self.poll_command(h, tag) {
                Ok(false) => None,
                Ok(true) => Some(Ok(())),
                Err(e) => Some(Err(e)),
            },
        )
        .await?
    }
}
