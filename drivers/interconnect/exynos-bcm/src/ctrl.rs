//! Firmware and DMA ownership. linux: exynos-bcm_dbg.c, early_init,
//! run_ctrl, period_ctrl, str_ctrl, exynos_bcm_dbg_pd_sync.
use crate::{
    Error, Fault, Field, Group, Invalid, Mode, Profile, Result, Samples, Target, Value, WORDS,
    dump::{HEADER, stride},
    error::bus,
    wire::{self, EVENT, MAX_IP, ON, SET, VERSION},
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, Sleep, lifecycle::enter};
use ipc::Rpc;
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Buffer retained locally.
    Attached,
    /// Uploading a new monitoring program.
    Configuring,
    /// Program installed.
    Ready,
    /// Firmware can write counters.
    Running,
    /// Firmware sampling suspended.
    Suspended,
    /// Final transfer complete.
    Stopped,
    /// Ownership requires reconciliation.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Configuring => Handoff,
        Ready => Configured,
        Running => Running,
        Suspended => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Monitor geometry and initial state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Number of monitor instances.
    pub monitors: u8,
    /// Initial IP enable bits.
    pub enabled: u128,
    /// Measurement period in microseconds.
    pub period: u32,
    /// Sample format.
    pub mode: Mode,
    /// Common event and filter configuration.
    pub profile: Profile,
}

impl Config {
    /// Linux accumulator mode with a one-millisecond period. Select
    /// individual monitors and counters using [Controller::group].
    #[must_use]
    pub const fn perf(monitors: u8) -> Self {
        Self {
            monitors,
            enabled: 0,
            period: 1000,
            mode: Mode::Accumulator,
            profile: Profile::new([0xff; 8]),
        }
    }
    /// Valid bitmap for this deployment.
    pub const fn mask(self) -> Option<u128> {
        if self.monitors == 0 || self.monitors > MAX_IP {
            None
        } else {
            Some(u128::MAX >> (MAX_IP - self.monitors))
        }
    }
    /// Minimum size for one complete monitor set and host timestamp.
    #[must_use]
    pub const fn required(self) -> usize {
        HEADER + stride(self.mode) * self.monitors as usize
    }
    fn check(self) -> Result<()> {
        let mask = self.mask().ok_or(Invalid::Config)?;
        if self.enabled & !mask != 0 || !wire::period_valid(self.period) {
            return Err(Invalid::Config.into());
        }
        for value in self.profile.settings() {
            value.set(Target::All, self.monitors)?;
        }
        Ok(())
    }
}
/// Current firmware configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Hardware sampling.
    pub running: bool,
    /// Suspend request active.
    pub suspended: bool,
    /// Period in microseconds.
    pub period: u32,
    /// Sampling mode.
    pub mode: Mode,
}

/// PPMU version nibbles.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Version {
    /// Major revision.
    pub major: u8,
    /// Minor revision.
    pub minor: u8,
    /// Patch revision.
    pub patch: u8,
    /// Hardware RTL revision.
    pub rtl: u8,
}

impl Version {
    /// Zero denotes a monitor without version data.
    #[must_use]
    pub const fn parse(raw: u32) -> Option<Self> {
        if raw == 0 {
            None
        } else {
            Some(Self {
                major: ((raw >> 16) & 15) as u8,
                minor: ((raw >> 12) & 15) as u8,
                patch: ((raw >> 8) & 15) as u8,
                rtl: (raw & 15) as u8,
            })
        }
    }
}
pub(crate) const fn valid_area(pa: u64, len: usize, required: usize) -> bool {
    pa != 0
        && pa.is_multiple_of(8)
        && pa <= u32::MAX as u64
        && len >= required
        && len as u64 <= (1u64 << 32) - pa
}
/// One BCM service and dedicated output memory.
pub struct Controller<D> {
    buffer: D,
    cfg: Config,
    state: State,
    pending: Option<[u32; WORDS]>,
    enabled: u128,
    resume: State,
}
impl<D: DmaBuffer> Controller<D> {
    /// Validate without touching firmware or modifying memory. Supply a
    /// physically contiguous buffer below 4 GiB visible at its bus address.
    pub fn new(buffer: D, cfg: Config) -> Result<Self> {
        cfg.check()?;
        if !valid_area(buffer.bus_addr().0, buffer.len(), cfg.required()) {
            return Err(Invalid::Buffer.into());
        }
        Ok(Self {
            buffer,
            cfg,
            state: State::Attached,
            pending: None,
            enabled: 0,
            resume: State::Attached,
        })
    }
    /// Last lifecycle boundary.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Program installed on the next configure.
    #[must_use]
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Confirmed IP enable bits under host ownership.
    #[must_use]
    pub const fn enabled(&self) -> u128 {
        self.enabled
    }
    /// Request needing transport-level recovery after cancellation or
    /// an ambiguous service exchange.
    #[must_use]
    pub const fn pending(&self) -> Option<[u32; WORDS]> {
        self.pending
    }
    /// Recover storage after stopping the monitor and closing its channel
    /// or externally confirming a firmware reset.
    pub fn into_buffer(self) -> D {
        self.buffer
    }
    /// Change program while stopped. The next configuration overwrites
    /// selectors, filters, peaks and IP gates, then rebinds the same memory.
    /// To change user bits, follow configuration with [Self::set].
    pub fn replace(&mut self, h: &(impl Diag + ?Sized), cfg: Config) -> Result<()> {
        if self.pending.is_some()
            || !matches!(self.state, State::Stopped | State::Ready | State::Attached)
        {
            return Err(Invalid::State.into());
        }
        cfg.check()?;
        if self.buffer.len() < cfg.required() {
            return Err(Invalid::Buffer.into());
        }
        self.cfg = cfg;
        self.enabled = 0;
        enter(h, &mut self.state, State::Attached);
        Ok(())
    }
    async fn exchange(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        port: &mut (impl Rpc<WORDS> + ?Sized),
        words: [u32; WORDS],
    ) -> Result<[u32; WORDS]> {
        if self.pending.is_some() {
            return Err(Invalid::State.into());
        }
        self.pending = Some(words);
        let reply = match port.call(h, words).await {
            Ok(r) => r,
            Err(e) => {
                enter(h, &mut self.state, State::Failed);
                return Err(bus(e));
            }
        };
        if let Err(e) = wire::validate(words[0], reply) {
            if matches!(e, Error::Device(Fault::Service(_))) {
                self.pending = None;
            } else {
                enter(h, &mut self.state, State::Failed);
            }
            return Err(e);
        }
        self.pending = None;
        Ok(reply)
    }
    fn known(&self) -> Result<()> {
        if self.pending.is_some() || matches!(self.state, State::Failed | State::Configuring) {
            Err(Invalid::State.into())
        } else {
            Ok(())
        }
    }
    async fn global(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        port: &mut (impl Rpc<WORDS> + ?Sized),
        field: u32,
    ) -> Result<[u32; WORDS]> {
        let r = self.exchange(h, port, [EVENT, field, 0, 0, 0]).await?;
        if r[1] & 31 != field {
            return Err(Fault::Reply.into());
        }
        Ok(r)
    }
    /// Query without taking over a running producer.
    pub async fn status(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        port: &mut (impl Rpc<WORDS> + ?Sized),
    ) -> Result<Status> {
        self.known()?;
        let running = self.global(h, port, wire::RUN).await?[1] & ON != 0;
        let suspended = self.global(h, port, wire::STR).await?[1] & ON != 0;
        let period = self.global(h, port, wire::PERIOD).await?[2] & 0xf_ffff;
        let mode = Mode::parse((self.global(h, port, wire::MODE).await?[1] >> 7) & 7)
            .ok_or(Fault::Reply)?;
        Ok(Status {
            running,
            suspended,
            period,
            mode,
        })
    }
    /// Read the implementation version of one online monitor.
    pub async fn version(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        port: &mut (impl Rpc<WORDS> + ?Sized),
        ip: u8,
    ) -> Result<Option<Version>> {
        self.known()?;
        if ip >= self.cfg.monitors {
            return Err(Invalid::Index.into());
        }
        let r = self
            .exchange(h, port, [VERSION, u32::from(ip), 0, 0, 0])
            .await?;
        Ok(Version::parse(r[1]))
    }
    fn prepare(&self, h: &(impl Barrier + ?Sized)) {
        self.buffer.sync_for_device(0, self.buffer.len());
        h.fence(Fence::DmaWrite);
    }
    fn complete(&self, h: &(impl Barrier + ?Sized)) {
        h.fence(Fence::DmaRead);
        self.buffer.sync_for_cpu(0, self.buffer.len());
    }
    /// Install the initial selectors and publish the physical region.
    /// Leave existing sampling under its owner's control.
    pub async fn configure(
        &mut self,
        h: &(impl Hal + ?Sized),
        port: &mut (impl Rpc<WORDS> + ?Sized),
    ) -> Result<()> {
        self.known()?;
        if !matches!(self.state, State::Attached | State::Ready | State::Stopped)
            || self.global(h, port, wire::RUN).await?[1] & ON != 0
            || self.global(h, port, wire::STR).await?[1] & ON != 0
        {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Configuring);
        let result = self.program(h, port).await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Ready
            } else {
                State::Failed
            },
        );
        result
    }
    async fn program(
        &mut self,
        h: &(impl Hal + ?Sized),
        port: &mut (impl Rpc<WORDS> + ?Sized),
    ) -> Result<()> {
        let cfg = self.cfg;
        for v in cfg.profile.settings() {
            self.exchange(h, port, v.set(Target::All, cfg.monitors)?)
                .await?;
        }
        self.exchange(h, port, [EVENT, wire::PERIOD | SET, cfg.period, 0, 0])
            .await?;
        self.exchange(
            h,
            port,
            [EVENT, wire::MODE | SET | ((cfg.mode as u32) << 7), 0, 0, 0],
        )
        .await?;
        for i in 0..cfg.monitors {
            let value = Value::Enabled(cfg.enabled & (1u128 << i) != 0);
            self.exchange(h, port, value.set(Target::Ip(i), cfg.monitors)?)
                .await?;
        }
        self.prepare(h);
        self.exchange(
            h,
            port,
            [
                EVENT,
                wire::ADDRESS | SET,
                self.buffer.bus_addr().0 as u32,
                self.buffer.len() as u32,
                0,
            ],
        )
        .await?;
        self.enabled = cfg.enabled;
        Ok(())
    }
    /// Start a fresh capture. Invalidate stale headers before firmware
    /// can write the first sample.
    pub async fn start(
        &mut self,
        h: &(impl Hal + ?Sized),
        port: &mut (impl Rpc<WORDS> + ?Sized),
    ) -> Result<()> {
        self.known()?;
        if !matches!(self.state, State::Ready | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.buffer.write_u64_le(0, 0);
        let width = stride(self.cfg.mode);
        for i in 0..(self.buffer.len() - HEADER) / width {
            self.buffer.write_u32_le(HEADER + i * width, 0);
        }
        self.prepare(h);
        self.exchange(h, port, wire::run(true, 0)).await?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Query a per-monitor control.
    pub async fn get(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        port: &mut (impl Rpc<WORDS> + ?Sized),
        ip: u8,
        field: Field,
    ) -> Result<Value> {
        self.known()?;
        let query = field.get(ip, self.cfg.monitors)?;
        field.value(self.exchange(h, port, query).await?)
    }
    /// Set a control with the same live-update restrictions as Linux.
    pub async fn set(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        port: &mut (impl Rpc<WORDS> + ?Sized),
        target: Target,
        value: Value,
    ) -> Result<()> {
        self.known()?;
        if !(matches!(self.state, State::Ready | State::Stopped)
            || self.state == State::Running && value.live())
        {
            return Err(Invalid::State.into());
        }
        let frame = value.set(target, self.cfg.monitors)?;
        self.exchange(h, port, frame).await?;
        if let Value::Enabled(on) = value {
            let mask = match target {
                Target::Ip(i) => 1u128 << i,
                Target::All => self.cfg.mask().ok_or(Invalid::Config)?,
            };
            self.enabled = (self.enabled & !mask) | if on { mask } else { 0 };
        }
        Ok(())
    }
    /// Replace one complete set while quiescing that monitor. A rejected
    /// update leaves its gate off. Reapply the group before enabling it.
    pub async fn group(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        port: &mut (impl Rpc<WORDS> + ?Sized),
        ip: u8,
        group: &Group,
    ) -> Result<()> {
        if self.cfg.mode != Mode::Accumulator || ip >= self.cfg.monitors {
            return Err(Invalid::Config.into());
        }
        let target = Target::Ip(ip);
        if self.enabled & (1u128 << ip) != 0 {
            self.set(h, port, target, Value::Enabled(false)).await?;
        }
        let (events, sample) = group.settings();
        self.set(h, port, target, Value::Peaks(sample)).await?;
        self.set(h, port, target, Value::Events(events)).await?;
        self.set(h, port, target, Value::Enabled(group.active()))
            .await
    }
    /// Notify the power state of a domain, using the firmware ordinal.
    pub async fn power(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        port: &mut (impl Rpc<WORDS> + ?Sized),
        domain: u8,
        on: bool,
    ) -> Result<()> {
        self.known()?;
        self.exchange(h, port, wire::power(domain, on)?).await?;
        Ok(())
    }
    /// Capture all accumulators with one synchronous firmware command.
    pub async fn snapshot(
        &mut self,
        h: &(impl Hal + ?Sized),
        port: &mut (impl Rpc<WORDS> + ?Sized),
    ) -> Result<Samples<'_, D>> {
        self.known()?;
        if self.cfg.mode != Mode::Accumulator
            || !matches!(self.state, State::Running | State::Stopped)
        {
            return Err(Invalid::State.into());
        }
        self.prepare(h);
        self.exchange(h, port, [EVENT, wire::SNAPSHOT | SET, 0, 0, 0])
            .await?;
        self.complete(h);
        Ok(self.samples())
    }
    fn samples(&self) -> Samples<'_, D> {
        Samples {
            buffer: &self.buffer,
            mode: self.cfg.mode,
            monitors: self.cfg.monitors,
        }
    }
    /// Inspect a completed interval trace. Accumulators require [Self::snapshot].
    pub fn trace(&self) -> Result<Samples<'_, D>> {
        if self.state != State::Stopped
            || self.cfg.mode == Mode::Accumulator
            || self.pending.is_some()
        {
            return Err(Invalid::State.into());
        }
        Ok(self.samples())
    }
    /// Pause on system sleep.
    pub async fn suspend(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        port: &mut (impl Rpc<WORDS> + ?Sized),
    ) -> Result<()> {
        self.known()?;
        if !matches!(self.state, State::Running | State::Ready | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.exchange(h, port, [EVENT, wire::STR | SET | ON, 0, 0, 0])
            .await?;
        self.resume = self.state;
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }
    /// Resume the previous monitoring policy.
    pub async fn resume(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        port: &mut (impl Rpc<WORDS> + ?Sized),
    ) -> Result<()> {
        self.known()?;
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        self.exchange(h, port, [EVENT, wire::STR | SET, 0, 0, 0])
            .await?;
        enter(h, &mut self.state, self.resume);
        Ok(())
    }
    /// Stop and receive the final sample set with a host time marker.
    pub async fn stop(
        &mut self,
        h: &(impl Hal + ?Sized),
        port: &mut (impl Rpc<WORDS> + ?Sized),
    ) -> Result<()> {
        self.known()?;
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.exchange(h, port, wire::run(false, h.now().as_nanos()))
            .await?;
        self.complete(h);
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Use after a failed or cancelled operation, once the transport is
    /// quiescent. Wake and stop a producer that may still own the memory.
    /// Call [Self::configure] to restore the desired program.
    pub async fn recover(
        &mut self,
        h: &(impl Hal + ?Sized),
        port: &mut (impl Rpc<WORDS> + ?Sized),
    ) -> Result<()> {
        enter(h, &mut self.state, State::Failed);
        self.pending = None;
        if self.global(h, port, wire::STR).await?[1] & ON != 0 {
            self.exchange(h, port, [EVENT, wire::STR | SET, 0, 0, 0])
                .await?;
        }
        if self.global(h, port, wire::RUN).await?[1] & ON != 0 {
            self.exchange(h, port, wire::run(false, h.now().as_nanos()))
                .await?;
        }
        self.complete(h);
        self.enabled = 0;
        enter(h, &mut self.state, State::Attached);
        Ok(())
    }
}
