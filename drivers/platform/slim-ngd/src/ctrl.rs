//! NGD startup, retained power and client transactions.
//!
//! linux: drivers/slimbus/slim-msm-ngd.c ngd_slim_probe,
//! ngd_slim_setup, ngd_slim_power_up, ngd_slim_rx_msgq_thread,
//! ngd_slim_runtime_suspend, ngd_slim_resume, ngd_get_laddr and
//! ngd_allocbw.
use crate::{
    Dialect, Error, Fault, Frame, Identity, Invalid, Irq, IrqHandle, Mailbox, Power, Queues,
    Result, Suspend, Wait, irq,
    queue::Write,
    regs::{self, Control, Interrupt, RxConfig, Status, read},
    transaction::Exchange,
    wire::{self, Expected},
};
use core::time::Duration;
use dma::bam::Engine;
use hw::{
    Barrier, Bound, Diag, DmaBuffer, Fence, Hal, Mmio,
    lifecycle::enter,
    mmio::Window,
    time::{ms, us},
    wait::{self, Paced},
};
use ipc::Packet;
use slimbus::{Access, Bus, Command, Elemental, Framer, Logical, Manager};

/// Service, capability and message deadlines.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// One service exchange.
    pub qmi: Bound,
    /// One wait for the master's capability or a logical address.
    pub capability: Bound,
    /// One outgoing message.
    pub tx: Bound,
    /// Reply after transmit completion.
    pub reply: Bound,
    /// Backoff between capability reports.
    pub retry: Duration,
}
impl Timeouts {
    /// Linux HZ completion bounds and DEF_RETRY_MS.
    pub const LINUX: Self = Self {
        qmi: Bound::new(ms(1000), us(100)),
        capability: Bound::new(ms(1000), us(100)),
        tx: Bound::new(ms(1000), us(10)),
        reply: Bound::new(ms(1000), us(10)),
        retry: ms(10),
    };
}
/// Retries after the initial attempt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Rejected initial power votes.
    pub power: u8,
    /// Missing capability broadcasts.
    pub capability: u8,
    /// Hardware NACK of the satellite report.
    pub report: u8,
}
impl Retries {
    /// INIT_MX_RETRIES in slim-msm-ngd.c.
    pub const LINUX: Self = Self {
        power: 3,
        capability: 3,
        report: 3,
    };
}
/// Platform-selected satellite number, clock and remote protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Low bit selects the NGD, remaining bits select the QMI instance.
    pub id: u8,
    /// Root clock.
    pub framer: Framer,
    /// Channel-definition dialect.
    pub dialect: Dialect,
    /// Blocking bounds.
    pub timeouts: Timeouts,
    /// Finite startup retries.
    pub retries: Retries,
}
impl Config {
    /// Android manager dialect and standard completion bounds.
    #[must_use]
    pub const fn new(id: u8, framer: Framer) -> Self {
        Self {
            id,
            framer,
            dialect: Dialect::Sps,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
}

/// Satellite lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed without device access.
    New,
    /// Power and capability acquisition.
    Starting,
    /// Port and channel commands allowed.
    Running,
    /// Releasing the active vote.
    Suspending,
    /// Resources retained, MMIO unavailable.
    Asleep,
    /// Restoring vote or controller state.
    Resuming,
    /// Cancelling DMA and releasing the vote.
    Stopping,
    /// Detached.
    Stopped,
    /// Retry shutdown or confirm external reset.
    Failed,
}
hw::staged! {
    State{
        New=>Attached,Starting=>Handoff,Running=>Running,Suspending=>Handoff,
        Asleep=>Configured,Resuming=>Handoff,Stopping=>Handoff,Stopped=>Stopped,Failed=>Failed,
    }
}
/// Result of a successful wake.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Resume {
    /// Registration, message queues and interrupt enables survived.
    Retained,
    /// Re-enumerate clients and recreate their streams.
    Reinitialized,
}

/// One DSP-managed SLIMbus satellite.
#[must_use]
pub struct Controller<M, Q> {
    m: M,
    q: Q,
    config: Config,
    power: Power,
    state: State,
    identity: Option<Identity>,
    armed: bool,
    exchange: Exchange,
    generation: u64,
}
impl<M: Mmio, Q: Mailbox> Controller<M, Q> {
    /// Bind the component region and message backend. No I/O.
    pub fn new(m: M, q: Q, config: Config) -> Result<Self> {
        Self::with_power(m, q, config, Power::new(config.id, config.timeouts.qmi)?)
    }
    /// Adopt a service session, e.g. after probing the assigned BAM pair.
    pub fn with_power(m: M, q: Q, config: Config, power: Power) -> Result<Self> {
        let t = config.timeouts;
        if power.id() != config.id
            || power.bound() != t.qmi
            || [t.qmi, t.capability, t.tx, t.reply]
                .iter()
                .any(|b| b.poll.is_zero())
        {
            return Err(Invalid::Config.into());
        }
        Ok(Self {
            m,
            q,
            config,
            power,
            state: State::New,
            identity: None,
            armed: false,
            exchange: Exchange::default(),
            generation: 0,
        })
    }
    /// Current lifecycle phase.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Configuration supplied at construction.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.config
    }
    /// Most recent successful discovery.
    #[must_use]
    pub const fn identity(&self) -> Option<Identity> {
        self.identity
    }
    /// Current QMI vote and pending request.
    #[must_use]
    pub const fn power(&self) -> &Power {
        &self.power
    }
    /// Reclaim resources after a successful stop. The retained power
    /// session can be reused on the same service endpoint.
    pub fn into_parts(self) -> (M, Q, Power) {
        (self.m, self.q, self.power)
    }
    /// After external reset and DMA isolation, reclaim resources without
    /// device access. Reinitialize the BAM engine separately before reuse.
    pub fn after_reset(mut self, h: &(impl Diag + ?Sized)) -> (M, Q, Power) {
        self.power.after_reset(h);
        enter(h, &mut self.state, State::Stopped);
        self.into_parts()
    }
    fn running(&self) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    fn base(&self) -> Result<usize> {
        Ok(self.identity.ok_or(Invalid::State)?.base)
    }
    fn window(&self) -> Result<Window<&M>> {
        Ok(self.m.window(self.base()?))
    }
    fn finish<T>(&mut self, h: &(impl Diag + ?Sized), ok: State, result: Result<T>) -> Result<T> {
        enter(
            h,
            &mut self.state,
            if result.is_ok() { ok } else { State::Failed },
        );
        result
    }
    fn new_epoch(&mut self) -> Result<()> {
        self.generation = self.generation.checked_add(1).ok_or(Invalid::State)?;
        Ok(())
    }

    /// Acquire power, identify the component, initialize queues and join
    /// the remote manager. Call [`Self::stop`] after failed startup.
    pub async fn start<H: Hal + ?Sized, P: Packet + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.new_epoch()?;
        enter(h, &mut self.state, State::Starting);
        let result = self.start_inner(p, h).await;
        self.finish(h, State::Running, result)
    }
    async fn start_inner<H: Hal + ?Sized, P: Packet + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        let mut retries = self.config.retries.power;
        loop {
            match self.power.acquire(p, h).await {
                Err(Error::Device(Fault::Status(_))) if retries != 0 => {
                    retries -= 1;
                    wait::delay(h, self.config.timeouts.retry).await;
                }
                other => {
                    other?;
                    break;
                }
            }
        }
        let id = Identity::read(&self.m, self.config.id)?;
        self.activate(h, id).await
    }
    fn mask(&self) -> Interrupt {
        // RX is delivered by the BAM interrupt when the producer is enabled.
        Interrupt(if self.q.bits() & 2 == 0 {
            irq::SOURCES
        } else {
            irq::SOURCES & !(1 << 30)
        })
    }
    async fn activate<H: Hal + ?Sized>(&mut self, h: &H, id: Identity) -> Result<()> {
        self.identity = Some(id);
        self.exchange.clear();
        let m = self.m.window(id.base);
        m.write(regs::INT_EN, Interrupt(0));
        m.write(regs::CFG, Control(0));
        m.write(regs::INT_CLR, Interrupt(irq::SOURCES));
        h.fence(Fence::Full);
        if read(&m, regs::CFG)?.0 & 7 != 0 {
            return Err(Fault::Configuration.into());
        }
        self.armed = true;
        self.q.start(h, id).await?;
        let timeout = read(&m, regs::RX_MSGQ_CFG)?;
        m.write(regs::RX_MSGQ_CFG, RxConfig(timeout.0 | 0x1_0000));
        m.write(regs::INT_EN, self.mask());
        let cfg = Control(1 | self.q.bits());
        h.fence(Fence::DmaWrite);
        m.write(regs::CFG, cfg);
        h.fence(Fence::Full);
        if read(&m, regs::CFG)?.0 & 7 != cfg.0 || read(&m, regs::INT_EN)? != self.mask() {
            return Err(Fault::Configuration.into());
        }
        if !id.assigned() || !read(&m, regs::STATUS)?.is_set(Status::LADDR) {
            self.await_capability(h).await?;
            self.report(h).await?;
        }
        Ok(())
    }
    async fn await_capability<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        let m = self.m.window(self.base()?);
        let mut retries = self.config.retries.capability;
        loop {
            let mut delay = Paced::start(h, Wait::Capability, self.config.timeouts.capability);
            loop {
                let irq = self.exchange.step(&m, &mut self.q, h)?;
                if self.exchange.capability {
                    return delay.ready(Ok(()));
                }
                if let Err(e) = delay.not_yet(irq.status.0).await {
                    if retries == 0 {
                        return Err(e.into());
                    }
                    retries -= 1;
                    // A remote owner may have dropped NGD_CFG while waking.
                    let cfg = read(&m, regs::CFG)?;
                    if cfg.0 & 7 != (1 | self.q.bits()) {
                        h.fence(Fence::DmaWrite);
                        m.write(regs::CFG, Control(1 | self.q.bits()));
                    }
                    break;
                }
            }
        }
    }
    async fn report<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        let mut left = self.config.retries.report;
        self.exchange.capability = false;
        loop {
            match self.execute(h, Frame::report()?, Expected::Sent).await {
                Err(Error::Device(Fault::Interrupt(status)))
                    if status & (1 << 25) != 0 && left != 0 =>
                {
                    left -= 1;
                    wait::delay(h, self.config.timeouts.retry).await;
                }
                other => {
                    other?;
                    break;
                }
            }
        }
        let status = wait::bit(
            h,
            Wait::Address,
            &self.window()?,
            regs::STATUS,
            Status::LADDR,
            true,
            self.config.timeouts.capability,
        )
        .await?;
        if let Some(id) = &mut self.identity {
            id.status = status;
        }
        Ok(())
    }
    /// Ask the DSP whether its active framer can serve requests.
    pub async fn check_framer<H: Hal + ?Sized, P: Packet + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        self.running()?;
        self.power.check_framer(p, h).await
    }
    /// Release the active vote while retaining queue and mapping ownership.
    /// Call only once streams and interrupts are externally quiescent.
    pub async fn suspend<H: Hal + ?Sized, P: Packet + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        mode: Suspend,
    ) -> Result<()> {
        self.running()?;
        if self.pending() {
            return Err(Invalid::Pending.into());
        }
        enter(h, &mut self.state, State::Suspending);
        let result = self.power.release(p, h, mode).await;
        self.finish(h, State::Asleep, result)
    }
    /// Reacquire the vote and verify the retained register and queue state.
    pub async fn resume<H: Hal + ?Sized, P: Packet + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<Resume> {
        if self.state != State::Asleep {
            return Err(Invalid::State.into());
        }
        self.new_epoch()?;
        enter(h, &mut self.state, State::Resuming);
        let result = self.resume_inner(p, h).await;
        self.finish(h, State::Running, result)
    }
    async fn resume_inner<H: Hal + ?Sized, P: Packet + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<Resume> {
        self.power.acquire(p, h).await?;
        let id = Identity::read(&self.m, self.config.id)?;
        let old = self.identity.ok_or(Invalid::State)?;
        if old.base != id.base || old.revision != id.revision || old.pipes()? != id.pipes()? {
            return Err(Fault::Restart.into());
        }
        let m = self.m.window(id.base);
        if id.assigned()
            && read(&m, regs::CFG)?.0 & 7 == (1 | self.q.bits())
            && read(&m, regs::INT_EN)? == self.mask()
        {
            self.identity = Some(id);
            return Ok(Resume::Retained);
        }
        self.disable(h).await?;
        self.activate(h, id).await?;
        Ok(Resume::Reinitialized)
    }
    async fn disable<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.armed {
            let m = self.window()?;
            m.write(regs::INT_EN, Interrupt(0));
            m.write(regs::CFG, Control(0));
            h.fence(Fence::Full);
            if read(&m, regs::CFG)?.0 & 7 != 0 {
                return Err(Fault::Configuration.into());
            }
            m.write(regs::INT_CLR, Interrupt(irq::SOURCES));
            read(&m, regs::STATUS)?;
            self.q.stop(h).await?;
            self.armed = false;
        }
        self.exchange.clear();
        self.identity = None;
        Ok(())
    }
    /// Disable the satellite before releasing DMA and the power vote.
    /// Safe to retry. On error preserve every live mapping.
    pub async fn stop<H: Hal + ?Sized, P: Packet + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Stopping);
        let result = async {
            if self.power.queued() {
                self.power.cancel_queued(h)?;
            }
            if self.armed {
                self.power.acquire(p, h).await?;
            }
            self.disable(h).await?;
            self.power.release(p, h, Suspend::Runtime).await
        }
        .await;
        self.finish(h, State::Stopped, result)
    }
    /// Create the idle top half. Never capture concurrently with an
    /// owner-driven message operation. Recreate after a power vote
    /// or a new master negotiation.
    pub fn irq_handle(&self) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        self.running()?;
        Ok(IrqHandle {
            m: self.m.clone(),
            base: self.base()?,
            generation: self.generation,
        })
    }
    /// Capture an interrupt with the owner.
    pub fn take_irq(&self) -> Result<Irq> {
        self.running()?;
        irq::take(&self.window()?, self.generation)
    }
    /// Deliver an interrupt to the owner and retire at most one incoming
    /// frame. Use this after every separate top-half capture.
    pub fn on_irq<B: Barrier + ?Sized>(&mut self, b: &B, irq: Irq) -> Result<()> {
        self.running()?;
        if irq.generation != self.generation {
            return Err(Invalid::Stale.into());
        }
        self.exchange.on_irq(&mut self.q, b, irq)
    }
    /// Poll and service one interrupt snapshot including any queued DMA.
    /// The returned snapshot is for inspection only. Replaying it via
    /// [`Self::on_irq`] returns [`Invalid::Stale`].
    pub fn poll<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Irq> {
        self.running()?;
        self.exchange
            .step(&self.m.window(self.base()?), &mut self.q, b)
    }
    /// The master sent a new capability packet. Quiesce clients and
    /// report again before re-enumerating them.
    #[must_use]
    pub const fn needs_report(&self) -> bool {
        self.exchange.capability
    }
    /// Answer an unsolicited master capability.
    pub async fn renegotiate<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.running()?;
        if !self.needs_report() {
            return Err(Invalid::State.into());
        }
        if self.pending() {
            return Err(Invalid::Pending.into());
        }
        self.new_epoch()?;
        enter(h, &mut self.state, State::Resuming);
        let result = self.report(h).await;
        self.finish(h, State::Running, result)
    }
    /// Unsolicited message or late response. Stores up to eight in order.
    pub fn notice(&mut self) -> Option<Frame> {
        self.exchange.notice()
    }
    /// Notices dropped since setup.
    #[must_use]
    pub const fn lost(&self) -> u32 {
        self.exchange.lost
    }
    /// An issued request still owns the transmit slot or awaits a reply.
    #[must_use]
    pub const fn pending(&self) -> bool {
        self.exchange.pending()
    }
    /// Finish a cancelled or timed-out operation, returning its matching
    /// response if applicable. This never replays a transfer.
    pub async fn drain<H: Hal + ?Sized>(&mut self, h: &H) -> Result<Option<Frame>> {
        self.running()?;
        self.wait_response(h).await
    }
    /// Forget an outstanding reply only after transmission has completed.
    /// The operation may already have taken effect. Do not let late replies
    /// survive transaction ID wrap.
    pub fn discard_reply(&mut self) -> Result<()> {
        self.running()?;
        self.exchange.discard()
    }

    fn ready(&self) -> Result<()> {
        self.running()?;
        if self.pending() {
            return Err(Invalid::Pending.into());
        }
        if self.needs_report() || !read(&self.window()?, regs::STATUS)?.is_set(Status::LADDR) {
            return Err(Fault::Restart.into());
        }
        Ok(())
    }
    async fn wait_response<H: Hal + ?Sized>(&mut self, h: &H) -> Result<Option<Frame>> {
        self.exchange
            .finish(
                &self.m.window(self.base()?),
                &mut self.q,
                h,
                self.config.timeouts,
            )
            .await
    }
    async fn execute<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        frame: Frame,
        expected: Expected,
    ) -> Result<Option<Frame>> {
        let m = self.m.window(self.base()?);
        self.exchange.begin(expected)?;
        if let Err(e) = self.q.submit(&m, h, &frame) {
            // A producer failure may occur after ringing the doorbell.
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        self.wait_response(h).await
    }
    /// Vendor repeated register write.
    pub async fn repeat<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        device: Logical,
        offset: u16,
        data: &[u8],
    ) -> Result<()> {
        let frame = Frame::repeat(device, offset, data)?;
        self.ready()?;
        self.execute(h, frame, Expected::Sent).await?;
        Ok(())
    }
    async fn control<H: Hal + ?Sized>(&mut self, h: &H, c: Command<'_>) -> Result<()> {
        self.ready()?;
        let tid = self.exchange.tid();
        let frame = Frame::control(self.config.dialect, self.config.framer, c, tid)?;
        self.execute(h, frame, Expected::Ack(tid)).await?;
        Ok(())
    }
}

impl<M: Mmio, E: Engine, D: DmaBuffer> Controller<M, Queues<E, D>> {
    /// Send a list of value writes to one peripheral with a single BAM
    /// descriptor. Validate the complete list before publication. On
    /// hardware failure a prefix may have taken effect.
    pub async fn bulk<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        device: Logical,
        writes: &[Write<'_>],
    ) -> Result<()> {
        self.ready()?;
        if let Err(e) = self.q.batch(h, device, writes) {
            if !matches!(e, Error::Invalid(_)) {
                enter(h, &mut self.state, State::Failed);
            }
            return Err(e);
        }
        self.exchange.begin(Expected::Sent)?;
        self.wait_response(h).await?;
        Ok(())
    }
}

impl<M: Mmio, Q: Mailbox> Bus for Controller<M, Q> {
    type Error = Error;
    async fn resolve<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        address: Elemental,
    ) -> Result<Option<Logical>> {
        self.ready()?;
        let tid = self.exchange.tid();
        let frame = Frame::query(address, tid)?;
        let reply = self
            .execute(h, frame, Expected::Address { address, tid })
            .await?
            .ok_or(Fault::Reply)?;
        let data = reply.payload();
        if data[1..7] == [0; 6] || data[7] == slimbus::wire::MANAGER {
            return Ok(None);
        }
        Logical::new(data[7])
            .map(Some)
            .map_err(|_| Fault::Reply.into())
    }
    async fn transfer<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        device: Logical,
        mut access: Access<'_>,
    ) -> Result<()> {
        self.ready()?;
        let expected = access
            .operation()
            .reply()
            .map_or(Expected::Sent, |code| Expected::Data {
                code,
                bytes: access.element().bytes(),
                tid: self.exchange.tid(),
            });
        let tid = if let Expected::Data { tid, .. } = expected {
            tid
        } else {
            0
        };
        let frame = Frame::element(device, &access, tid)?;
        let reply = self.execute(h, frame, expected).await?;
        if let Some(dst) = access.response() {
            let data = reply.as_ref().ok_or(Fault::Reply)?.payload();
            dst.copy_from_slice(&data[1..]);
        }
        Ok(())
    }
}
impl<M: Mmio, Q: Mailbox> Manager for Controller<M, Q> {
    fn framer(&self) -> Framer {
        self.config.framer
    }
    async fn command<H: Hal + ?Sized>(&mut self, h: &H, c: Command<'_>) -> Result<()> {
        c.validate(self.config.framer)
            .map_err(|_| Invalid::Message)?;
        match c {
            Command::Define {
                owner,
                channels,
                schedule,
                activate,
            } => {
                for channels in channels.chunks(wire::DEFINE_MAX) {
                    self.control(
                        h,
                        Command::Define {
                            owner,
                            channels,
                            schedule,
                            activate,
                        },
                    )
                    .await?;
                }
            }
            Command::Manage {
                owner,
                channels,
                action,
            } => {
                for channels in channels.chunks(wire::MANAGE_MAX) {
                    self.control(
                        h,
                        Command::Manage {
                            owner,
                            channels,
                            action,
                        },
                    )
                    .await?;
                }
            }
            _ => self.control(h, c).await?,
        }
        Ok(())
    }
}
