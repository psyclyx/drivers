//! One QCE context on a BAM pair. linux: qce_open, qce_sps_init,
//! _qce_sps_transfer, _sps_producer_callback and qce_sps_exit.
use crate::{
    Engines, Error, Fault, Invalid, Result, Unsupported, Wait,
    error::bus,
    regs as r,
    request::{Authenc, Job, Operation, Tag},
    transfer::{self, Requirements},
    wire::{self, Report},
};
use dma::bam::{Descriptor, Engine, Pipe};
use hw::{
    Barrier, Bound, Diag, DmaBuffer, DmaBytes, Fence, Hal, Mmio, Reg,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
/// Engine register programming. Select command mode for shared engines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Port {
    /// Use a BAM lock group and native command list.
    Bam {
        /// Authorized physical base of the engine aperture.
        base: u32,
    },
    /// Exclusive access with direct register writes.
    Direct,
}
/// Operation bounds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Wait for payload and dump.
    pub transfer: Bound,
    /// Wait for exclusive idle.
    pub idle: Bound,
}

impl Timeouts {
    /// Conservative bounds for linux: qce_multireq_timeout and idle.
    pub const LINUX: Self = Self {
        transfer: Bound::new(ms(1000), us(10)),
        idle: Bound::new(ms(10), us(1)),
    };
}
/// Pair ownership and policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Assigned BAM pair and lock group.
    pub pair: u8,
    /// Command mechanism.
    pub port: Port,
    /// The core selects pipe keys through a table, as
    /// `qcom,use-key-index` says. Requests here use its first slot.
    pub key_index: bool,
    /// Permit use of the separately authorized hardware key aperture.
    pub hardware_key: bool,
    /// Wait policy.
    pub timeouts: Timeouts,
}

impl Config {
    /// The kernel's pair on the SM8850.
    pub const SM8850: Self = Self {
        key_index: true,
        ..Self::bam(2, 0x01de_0000)
    };
    /// Default policy for an assigned command-capable pair.
    pub const fn bam(pair: u8, base: u32) -> Self {
        Self {
            pair,
            port: Port::Bam { base },
            key_index: false,
            hardware_key: false,
            timeouts: Timeouts::LINUX,
        }
    }
    /// Default policy with exclusive ownership.
    pub const fn direct(pair: u8) -> Self {
        Self {
            port: Port::Direct,
            ..Self::bam(pair, 0)
        }
    }
}
/// Discovered hardware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Raw major, minor and step.
    pub version: u32,
    /// Implemented algorithms.
    pub engines: Engines,
}

impl Detected {
    /// QCE 5.3.0 returns the CCM status on the following transaction.
    pub const fn delayed_mac(self) -> bool {
        self.version == 0x0503_0000
    }
    /// The core gates its own clocks. linux: qce_enable_clock_gating.
    pub const fn auto_shutdown(self) -> bool {
        self.version >> 16 >= 0x0509
    }
    /// Bits of a register address that a command element carries.
    /// linux: _probe_ce_engine, bam_phy_reg_mask.
    pub const fn command_mask(self) -> u32 {
        if self.version >> 24 > 5 {
            0x0003_ffff
        } else {
            0x00ff_ffff
        }
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Before discovery.
    New,
    /// BAM startup entered.
    Starting,
    /// Pair accepts one request at a time.
    Running,
    /// Stopping DMA.
    Stopping,
    /// Pair quiesced.
    Stopped,
    /// DMA stopped with ambiguous core state.
    NeedsReset,
}
hw::staged! {
    State {
        New => Attached,
        Starting => Handoff,
        Running => Running,
        Stopping => Configured,
        Stopped => Stopped,
        NeedsReset => Failed,
    }
}
#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

struct Pending {
    remaining: [usize; 2],
    req: Requirements,
    ccm: bool,
    verify: Option<[u8; 32]>,
    poisoned: bool,
}
impl Pending {
    fn new(job: Job<'_>, req: Requirements) -> Self {
        let verify = if let Operation::Authenc(Authenc {
            tag: Tag::Verify(expected),
            ..
        }) = job.operation
        {
            let mut tag = [0; 32];
            tag[..expected.len()].copy_from_slice(expected);
            Some(tag)
        } else {
            None
        };
        Self {
            remaining: [req.consumer, req.producer],
            req,
            ccm: job.operation.ccm_decrypt(),
            verify,
            poisoned: true,
        }
    }
    fn advance(&mut self, b: &(impl Barrier + ?Sized), e: &mut impl Engine) -> Result<bool> {
        if self.poisoned {
            return Err(Invalid::State.into());
        }
        for pipe in Pipe::BOTH {
            let n = &mut self.remaining[pipe.index()];
            while *n != 0 {
                let Some(item) = e.poll(b, pipe).map_err(bus)? else {
                    break;
                };
                if u32::from(item.bytes) != item.descriptor.segment.len {
                    return Err(Fault::Short.into());
                }
                *n -= 1;
            }
        }
        Ok(self.remaining == [0; 2])
    }
    fn result(&self, m: &impl Mmio, d: &impl DmaBuffer, port: Port) -> Result<Report> {
        read(m, r::CRYPTO_VERSION_REG)?;
        let bytes = DmaBytes(d);
        let result = Report::parse(&bytes, wire::RESULT, self.req.layout.digest)?;
        if self.ccm {
            let status = if self.req.delayed {
                Report::parse(&bytes, wire::NULL_RESULT, 0)?.status
            } else if port == Port::Direct {
                read(m, r::CRYPTO_STATUS_REG)?
            } else {
                result.status
            };
            if status & r::CRYPTO_MAC_FAILED != 0 {
                return Err(Fault::Authentication.into());
            }
        }
        if let Some(expected) = &self.verify {
            // Compare the whole requested tag, including a partial last word.
            let different = result
                .digest()
                .iter()
                .zip(expected)
                .fold(0u8, |diff, (a, b)| diff | (a ^ b));
            if different != 0 {
                return Err(Fault::Authentication.into());
            }
        }
        Ok(result)
    }
}
/// A BAM pair and a private command/result workspace. Slot
/// ownership remains with the controller across cancellation.
pub struct Controller<M, E, D> {
    m: M,
    engine: E,
    d: D,
    cfg: Config,
    detected: Option<Detected>,
    state: State,
    pending: Option<Pending>,
}
impl<M: Mmio, E: Engine, D: DmaBuffer> Controller<M, E, D> {
    /// Check fixed resources without touching the device.
    pub fn new(m: M, engine: E, d: D, cfg: Config) -> Result<Self> {
        if wire::pipes(cfg.pair).is_none() {
            return Err(Invalid::Pipe(cfg.pair).into());
        }
        if let Port::Bam { base } = cfg.port
            && (base & 3 != 0
                || base.checked_add(0x1ffff).is_none()
                || base & 0x00ff_ffff > 0x00fe_0000)
        {
            return Err(Invalid::Address.into());
        }
        transfer::check_buffer(&d, wire::WORKSPACE)?;
        Ok(Self {
            m,
            engine,
            d,
            cfg,
            detected: None,
            state: State::New,
            pending: None,
        })
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Configuration and resource ownership.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Engine revision and algorithm availability after startup.
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// A request or part of a request still owns the buffers.
    pub const fn busy(&self) -> bool {
        self.pending.is_some()
    }
    /// Return the engine and workspace after stop or confirmed reset.
    pub fn into_buffers(self) -> (E, D) {
        (self.engine, self.d)
    }
    async fn idle(&self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.cfg.port == Port::Direct {
            wait::until(h, Wait::Idle, self.cfg.timeouts.idle, || {
                match read(&self.m, r::CRYPTO_STATUS_REG) {
                    Ok(v) if v & r::CRYPTO_BUSY != 0 => None,
                    v => Some(v),
                }
            })
            .await??;
        }
        Ok(())
    }
    /// Discover the engine and start the paired queues.
    pub async fn start(&mut self, h: &(impl Hal + ?Sized)) -> Result<Detected> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let version = read(&self.m, r::CRYPTO_VERSION_REG)?;
        if !matches!(version >> 16, 0x0503..=0x06ff) {
            return Err(Unsupported::Revision(version).into());
        }
        let engines = Engines(read(&self.m, r::CRYPTO_ENGINES_AVAIL)?);
        let id = Detected { version, engines };
        if let Port::Bam { base } = self.cfg.port
            && (base & id.command_mask()) + 0x1ffff > id.command_mask()
        {
            return Err(Invalid::Address.into());
        }
        self.idle(h).await?;
        enter(h, &mut self.state, State::Starting);
        self.engine.start(h).await.map_err(bus)?;
        if id.auto_shutdown() {
            self.m.write(r::CRYPTO_PWR_CTRL, r::CRYPTO_AUTO_SHUTDOWN_EN);
        }
        self.detected = Some(id);
        enter(h, &mut self.state, State::Running);
        Ok(id)
    }
    fn scrub(&mut self, n: usize) {
        self.d.zero(0, n);
        self.d.sync_for_device(0, n);
    }
    /// Publish one operation after validating the whole request. Payload
    /// mappings and the two BAM rings must be disjoint from the workspace.
    /// A provider error with [`Self::busy`] set requires stop and reset.
    #[inline]
    pub fn submit(
        &mut self,
        b: &(impl Barrier + ?Sized),
        job: Job<'_>,
        scratch: &mut [Descriptor],
    ) -> Result<()> {
        if self.state != State::Running || self.busy() {
            return Err(Invalid::State.into());
        }
        let id = self.detected.ok_or(Invalid::State)?;
        let req = job.requirements(&self.cfg, id)?;
        job.check_workspace(&self.d, req.layout.workspace)?;
        transfer::space(&self.engine, req)?;
        if scratch.len() < req.descriptors() {
            return Err(Invalid::Capacity.into());
        }
        read(&self.m, r::CRYPTO_VERSION_REG)?;
        if let Err(e) = transfer::build(&mut self.d, &self.cfg, id, job, req, scratch) {
            self.scrub(req.layout.workspace);
            return Err(e);
        }
        self.pending = Some(Pending::new(job, req));
        let (input, output) = scratch[..req.descriptors()].split_at(req.consumer);
        self.engine.submit(b, Pipe::Producer, output).map_err(bus)?;
        if self.cfg.port == Port::Direct {
            transfer::direct(&self.m, b, &self.cfg, job, req.layout)?;
        }
        self.engine.submit(b, Pipe::Consumer, input).map_err(bus)?;
        if let Some(p) = &mut self.pending {
            p.poisoned = false;
        }
        Ok(())
    }
    /// Reap all available descriptors. Read the dump only when both
    /// queues have completed. An authentication error invalidates the
    /// whole destination even though its DMA has finished.
    #[inline]
    pub fn poll(&mut self, b: &(impl Barrier + ?Sized)) -> Result<Option<Report>> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let pending = self.pending.as_mut().ok_or(Invalid::State)?;
        match pending.advance(b, &mut self.engine) {
            Ok(false) => return Ok(None),
            Ok(true) => {}
            Err(e) => {
                pending.poisoned = true;
                return Err(e);
            }
        }
        b.fence(Fence::DmaRead);
        let n = pending.req.layout.workspace;
        self.d.sync_for_cpu(0, n);
        let result = pending.result(&self.m, &self.d, self.cfg.port);
        self.pending = None;
        self.scrub(n);
        result.map(Some)
    }
    /// Wait for a previously submitted request. A timeout retains
    /// ownership of every mapping and can be followed by another wait.
    pub async fn complete(&mut self, h: &(impl Hal + ?Sized)) -> Result<Report> {
        wait::until(h, Wait::Transfer, self.cfg.timeouts.transfer, || {
            self.poll(h).transpose()
        })
        .await?
    }
    /// Submit and wait for one request.
    pub async fn execute(
        &mut self,
        h: &(impl Hal + ?Sized),
        job: Job<'_>,
        scratch: &mut [Descriptor],
    ) -> Result<Report> {
        self.submit(h, job, scratch)?;
        self.complete(h).await
    }
    /// Stop DMA before scrubbing the workspace. If stopping interrupts
    /// an active operation the caller must reset the core and pair
    /// before reusing them. The state then reads [`State::NeedsReset`].
    pub async fn stop(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if matches!(self.state, State::Stopped | State::New | State::NeedsReset) {
            return Ok(());
        }
        enter(h, &mut self.state, State::Stopping);
        self.engine.stop(h).await.map_err(bus)?;
        if let Some(p) = self.pending.take() {
            let n = p.req.layout.workspace;
            self.d.sync_for_cpu(0, n);
            self.scrub(n);
            enter(h, &mut self.state, State::NeedsReset);
        } else {
            self.idle(h).await?;
            enter(h, &mut self.state, State::Stopped);
        }
        self.detected = None;
        Ok(())
    }
    /// Confirm external isolation and reset of the core and both pipes.
    /// Return the provider for its own reset acknowledgement before reuse.
    pub fn after_reset(mut self, h: &(impl Diag + ?Sized)) -> (E, D) {
        if let Some(p) = self.pending.take() {
            let n = p.req.layout.workspace;
            self.d.sync_for_cpu(0, n);
            self.scrub(n);
        }
        enter(h, &mut self.state, State::Stopped);
        self.into_buffers()
    }
}
