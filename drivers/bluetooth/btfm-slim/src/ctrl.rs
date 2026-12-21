//! DAI lifetime and interleaved vendor-port and SLIMbus setup.
//!
//! linux: btfm_slim.c btfm_slim_enable_ch, btfm_slim_disable_ch
//! and btfm_slim_codec.c btfm_slim_dai_prepare, btfm_slim_dai_shutdown.
use crate::{
    Addresses, Binding, Channels, Dai, Interrupts, Invalid, Params, Port, Result, Variant,
    stream_error,
};
use core::time::Duration;
use hw::{Bound, Diag, Hal, lifecycle::enter, time::ms, wait};
use slimbus::{Bus, Framer, Manager, Route, Schedule, Stream};

/// Peripheral timing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Bound on polling for an unassigned function.
    pub present: Bound,
    /// Minimum spacing between register attempts.
    pub retry: Duration,
    /// Apache reset interval before reopening affected paths.
    pub reopen: Duration,
}
impl Timeouts {
    /// Linux SLIM_SLAVE_PRESENT_TIMEOUT and DELAY_FOR_PORT_OPEN_MS.
    pub const LINUX: Self = Self {
        present: Bound::new(ms(100), ms(1)),
        retry: ms(5),
        reopen: ms(200),
    };
}
/// Retries after the initial request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Only ordinary register accesses are repeatable.
    pub register: u8,
}
impl Retries {
    /// Linux SLIM_SLAVE_RW_MAX_TRIES is three attempts.
    pub const LINUX: Self = Self { register: 2 };
}
/// Host binding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Ported and interface functions.
    pub addresses: Addresses,
    /// Silicon routing.
    pub variant: Variant,
    /// Shared channel assignments.
    pub channels: Channels,
    /// Timing.
    pub timeouts: Timeouts,
    /// Retry limits.
    pub retries: Retries,
}
impl Config {
    /// Use standard peripheral timings.
    #[must_use]
    pub const fn new(addresses: Addresses, variant: Variant, channels: Channels) -> Self {
        Self {
            addresses,
            variant,
            channels,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
    fn validate(self) -> Result<()> {
        self.addresses.validate()?;
        self.channels.validate()?;
        if self.timeouts.present.poll.is_zero() {
            return Err(Invalid::Timing.into());
        }
        Ok(())
    }
}

/// Binding and power phase. Channel transitions have separate per-path
/// states, visible through [`Controller::path`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed.
    New,
    /// Looking up both functions.
    Resolving,
    /// Ready for stream control.
    Running,
    /// Pausing active streams.
    Suspending,
    /// Paused with reservations retained.
    Suspended,
    /// Restoring streams on a retained manager.
    Waking,
    /// Disconnecting paths.
    Stopping,
    /// No outstanding path or vendor port.
    Stopped,
    /// Stop or confirm external reset before reuse.
    Failed,
}
hw::staged! {
    State{
        New=>Attached,Resolving=>Handoff,Running=>Running,Suspending=>Handoff,
        Suspended=>Configured,Waking=>Handoff,Stopping=>Handoff,Stopped=>Stopped,Failed=>Failed,
    }
}

#[derive(Debug)]
struct Session {
    params: Params,
    stream: Stream<2>,
    enabled: u8,
}
impl Session {
    fn new(config: &Config, binding: Binding, framer: Framer, params: Params) -> Result<Self> {
        let schedule = Schedule::new(framer, params.dai.flow(), params.format()?)
            .map_err(|_| Invalid::Format)?;
        let ports = config.variant.ports(params.dai);
        let channels = config.channels.for_dai(params.dai);
        let mut routes = [Route {
            port: 0,
            channel: 0,
        }; 2];
        for (i, port) in ports.iter().enumerate() {
            routes[i] = Route {
                port: *port as u8,
                channel: channels[i],
            };
        }
        let stream = Stream::new(
            binding.pgd,
            schedule,
            &routes[..ports.len()],
            params.disconnect(),
        )
        .map_err(|_| Invalid::Channel)?;
        Ok(Self {
            params,
            stream,
            enabled: 0,
        })
    }
    async fn open<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        cfg: &Config,
        binding: Binding,
    ) -> Result<()> {
        for (i, port) in cfg.variant.ports(self.params.dai).iter().enumerate() {
            let setup = port.setup(self.params);
            if let Some(w) = setup.multi {
                cfg.write(m, h, binding.ifd, w).await?;
            }
            if let Some(w) = setup.recovery {
                cfg.write(m, h, binding.ifd, w).await?;
            }
            // A lost or cancelled response may follow an actual enable.
            self.enabled |= 1 << i;
            cfg.write(m, h, binding.ifd, setup.enable).await?;
            self.stream.connect_next(m, h).await.map_err(stream_error)?;
        }
        self.stream.activate(m, h).await.map_err(stream_error)
    }
    async fn close<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        cfg: &Config,
        binding: Binding,
    ) -> Result<()> {
        if self.stream.state() != slimbus::State::Stopped {
            self.stream.stop(m, h).await.map_err(stream_error)?;
        }
        for (i, port) in cfg.variant.ports(self.params.dai).iter().enumerate() {
            if self.enabled & (1 << i) != 0 {
                cfg.write(m, h, binding.ifd, port.setup(self.params).disable)
                    .await?;
                self.enabled &= !(1 << i);
            }
        }
        Ok(())
    }
}

/// Single owner of the radio's PGD and IFD functions. No drop-time I/O.
#[must_use]
pub struct Controller {
    config: Config,
    binding: Option<Binding>,
    sessions: [Option<Session>; 4],
    dirty: Option<Dai>,
    resume_mask: u8,
    reopen: bool,
    state: State,
}
impl Controller {
    /// Check routing and timing without bus activity.
    pub fn new(config: Config) -> Result<Self> {
        config.validate()?;
        Ok(Self {
            config,
            binding: None,
            sessions: [const { None }; 4],
            dirty: None,
            resume_mask: 0,
            reopen: false,
            state: State::New,
        })
    }
    /// Immutable host configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.config
    }
    /// Controller power phase.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Current enumeration.
    #[must_use]
    pub const fn binding(&self) -> Option<Binding> {
        self.binding
    }
    /// Interrupted path to close first. Only observable after cancellation
    /// or an operation error.
    #[must_use]
    pub const fn pending(&self) -> Option<Dai> {
        self.dirty
    }
    /// Parameters and channel phase of one open path.
    #[must_use]
    pub fn path(&self, dai: Dai) -> Option<(Params, slimbus::State)> {
        let session = self.sessions[dai as usize].as_ref()?;
        Some((session.params, session.stream.state()))
    }
    fn running(&self) -> Result<Binding> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if self.dirty.is_some() {
            return Err(Invalid::Pending.into());
        }
        self.binding.ok_or_else(|| Invalid::State.into())
    }
    fn finish<T>(&mut self, h: &(impl Diag + ?Sized), ok: State, r: Result<T>) -> Result<T> {
        enter(
            h,
            &mut self.state,
            if r.is_ok() { ok } else { State::Failed },
        );
        r
    }
    /// Resolve both addresses and read silicon revision. No channel is
    /// enabled until [`Self::open`].
    pub async fn start<B: Bus + ?Sized, H: Hal + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Binding> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Resolving);
        let result = self.config.bind(b, h).await;
        if let Ok(binding) = result {
            self.binding = Some(binding);
        }
        self.finish(h, State::Running, result)
    }
    /// Read latched peripheral events on the bus owner's worker.
    pub async fn interrupts<B: Bus + ?Sized, H: Hal + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Interrupts> {
        self.config.snapshot(b, h, self.running()?.ifd).await
    }
    /// Clear exactly the indicated event bits. Refresh the snapshot
    /// after any transport failure.
    pub async fn acknowledge<B: Bus + ?Sized, H: Hal + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        events: Interrupts,
    ) -> Result<()> {
        events.clear(b, h, self.running()?.ifd).await
    }
    /// Read one physical port's hardware status.
    pub async fn port_status<B: Bus + ?Sized, H: Hal + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        port: Port,
    ) -> Result<u8> {
        self.config
            .read(b, h, self.running()?.ifd, port.status())
            .await
    }
    /// Program and connect ports in sample order, then activate the group.
    /// On failure [`Self::pending`] identifies any required cleanup.
    pub async fn open<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        params: Params,
    ) -> Result<()> {
        let binding = self.running()?;
        let target = &mut self.sessions[params.dai as usize];
        if target.is_some() {
            return Err(Invalid::State.into());
        }
        let session = target.insert(Session::new(&self.config, binding, m.framer(), params)?);
        self.dirty = Some(params.dai);
        if self.reopen && self.config.variant.delay(params) {
            wait::delay(h, self.config.timeouts.reopen).await;
            self.reopen = false;
        }
        session.open(m, h, &self.config, binding).await?;
        self.dirty = None;
        Ok(())
    }
    async fn change<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        dai: Dai,
        pause: bool,
    ) -> Result<()> {
        let session = self.sessions[dai as usize].as_mut().ok_or(Invalid::State)?;
        let prior = if pause {
            slimbus::State::Active
        } else {
            slimbus::State::Paused
        };
        if session.stream.state() != prior {
            return Err(Invalid::State.into());
        }
        self.dirty = Some(dai);
        let r = if pause {
            session.stream.pause(m, h).await
        } else {
            session.stream.resume(m, h).await
        };
        r.map_err(stream_error)?;
        self.dirty = None;
        Ok(())
    }
    /// Stop samples on one path, retaining the reservation.
    pub async fn pause<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        dai: Dai,
    ) -> Result<()> {
        self.running()?;
        self.change(m, h, dai, true).await
    }
    /// Resume a paused path.
    pub async fn resume<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        dai: Dai,
    ) -> Result<()> {
        self.running()?;
        self.change(m, h, dai, false).await
    }
    /// Pause every currently active path before manager retention.
    pub async fn suspend<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
    ) -> Result<()> {
        self.running()?;
        enter(h, &mut self.state, State::Suspending);
        let result = async {
            self.resume_mask = 0;
            for dai in Dai::ALL {
                if matches!(self.path(dai), Some((_, slimbus::State::Active))) {
                    self.change(m, h, dai, true).await?;
                    self.resume_mask |= 1 << dai as u8;
                }
            }
            Ok(())
        }
        .await;
        self.finish(h, State::Suspended, result)
    }
    /// Restore the active paths on an externally resumed, retained bus.
    pub async fn wake<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Waking);
        let result = async {
            for dai in Dai::ALL {
                if self.resume_mask & (1 << dai as u8) != 0 {
                    self.change(m, h, dai, false).await?;
                    self.resume_mask &= !(1 << dai as u8);
                }
            }
            Ok(())
        }
        .await;
        self.finish(h, State::Running, result)
    }
    /// Release reservations, disconnect ports and disable the hardware
    /// path. Safe to retry after transport recovery.
    pub async fn close<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        dai: Dai,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if self.dirty.is_some_and(|d| d != dai) {
            return Err(Invalid::Pending.into());
        }
        self.close_inner(m, h, dai).await
    }
    async fn close_inner<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        dai: Dai,
    ) -> Result<()> {
        let slot = &mut self.sessions[dai as usize];
        if let Some(session) = slot {
            let binding = self.binding.ok_or(Invalid::State)?;
            self.dirty = Some(dai);
            session.close(m, h, &self.config, binding).await?;
            *slot = None;
            self.dirty = None;
            self.reopen = true;
        }
        Ok(())
    }
    /// Release every DAI. The host keeps both the radio and bus active
    /// until this operation succeeds.
    pub async fn stop<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Stopping);
        let result = async {
            if let Some(dai) = self.dirty {
                self.close_inner(m, h, dai).await?;
            }
            for dai in Dai::ALL {
                self.close_inner(m, h, dai).await?;
            }
            self.binding = None;
            self.resume_mask = 0;
            Ok(())
        }
        .await;
        self.finish(h, State::Stopped, result)
    }
    /// Forget ownership after external radio and bus reset cleared all
    /// ports and reservations. No bus access.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) {
        for session in self.sessions.iter_mut().flatten() {
            session.stream.after_reset(h);
        }
        self.sessions = [const { None }; 4];
        self.binding = None;
        self.resume_mask = 0;
        self.dirty = None;
        self.reopen = false;
        enter(h, &mut self.state, State::Stopped);
    }
}
