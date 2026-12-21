//! Controller lifecycle and confirmed per-session state.
use crate::{
    Client, Config, Event, Module, Result, Slot, Window,
    command::Pending,
    error::{BUSY, SPACE, STATE},
    memory,
};
use hw::{Barrier, Diag, DmaBuffer, dma::HostDma, lifecycle};
use q6::lsm::Session;
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Storage and policy validated.
    Attached,
    /// Accepting LSM commands and events.
    Running,
    /// All sessions and mappings closed.
    Stopped,
    /// Link or protocol failure, reset required.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Acknowledged state of one LSM session.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stream {
    /// Number of stages, zero if closed.
    pub stages: u8,
    /// Original wakeup application.
    pub legacy: bool,
    /// Registered sound models including ordinary per-stage models.
    pub models: u8,
    /// Detection engine started.
    pub active: bool,
    /// Enabled look-ahead modules indexed by stage.
    pub lab: [Option<Module>; 2],
    /// A detection has opened the look-ahead window.
    pub buffering: bool,
}

impl Stream {
    pub(crate) const CLOSED: Self = Self {
        stages: 0,
        legacy: false,
        models: 0,
        active: false,
        lab: [None; 2],
        buffering: false,
    };
    /// Whether the transmit session is open.
    pub const fn open(self) -> bool {
        self.stages != 0
    }
    /// At least one stage captures audio.
    pub const fn lookahead(self) -> bool {
        self.lab[0].is_some() || self.lab[1].is_some()
    }
}
/// Serialized owner of a complete LSM APR service endpoint.
#[must_use]
pub struct Controller<'a, D = HostDma<[u8; 0]>> {
    boot: ipc::Binding,
    pub(crate) config: Config,
    pub(crate) state: State,
    streams: [Stream; Session::COUNT as usize],
    pub(crate) windows: &'a mut [Window<D>],
    pub(crate) slots: &'a mut [Slot],
    pub(crate) scratch: &'a mut [u8],
    pub(crate) next: u64,
    pub(crate) pending: Option<Pending>,
}
impl<'a, D: DmaBuffer> Controller<'a, D> {
    /// Validate nonoverlapping page windows, vacant tickets and packet
    /// storage. Size `scratch` for the largest incoming or outgoing APR
    /// datagram, including its header and any detection metadata.
    pub fn new(
        config: Config,
        windows: &'a mut [Window<D>],
        slots: &'a mut [Slot],
        scratch: &'a mut [u8],
    ) -> Result<Self> {
        if config.batch == 0
            || scratch.len() < apr::HEADER + 8
            || slots.len() >= usize::from(u16::MAX)
        {
            return Err(SPACE);
        }
        if slots.iter().any(Slot::busy) {
            return Err(BUSY);
        }
        memory::validate(config.quantum, windows)?;
        Ok(Self {
            config,
            state: State::Attached,
            boot: ipc::Binding::new(),
            streams: [Stream::CLOSED; Session::COUNT as usize],
            windows,
            slots,
            scratch,
            next: 1,
            pending: None,
        })
    }
    /// Activate after binding the LSM service on the APR transport.
    pub fn start<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        lifecycle::enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Stop after releasing every stream, window and read ticket.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.available()?;
        if self.streams.iter().any(|s| s.open())
            || self.windows.iter().any(Window::assigned)
            || self.slots.iter().any(Slot::busy)
        {
            return Err(BUSY);
        }
        lifecycle::enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Recover only after the remote processor cannot perform DMA and its
    /// old receive queues have been drained. Invalidates all read tickets.
    pub fn after_reset<H: Barrier + Diag + ?Sized>(&mut self, h: &H) {
        self.boot.reset();
        self.scratch.fill(0);
        Self::reset_storage(h, self.windows, self.slots);
        self.streams.fill(Stream::CLOSED);
        self.pending = None;
        lifecycle::enter(h, &mut self.state, State::Stopped);
    }
    /// Recover storage after dropping a controller with live resources.
    /// Ensure the remote processor has been reset and its queues drained
    /// before calling this method. Discard any old tickets.
    pub fn reset_storage<H: Barrier + ?Sized>(
        h: &H,
        windows: &mut [Window<D>],
        slots: &mut [Slot],
    ) {
        for w in windows {
            w.reclaim(h);
        }
        slots.fill(Slot::new());
    }
    /// Temporarily bind an APR service port and inline event consumer.
    pub fn bind<'b, P: ipc::Packet + ?Sized, E: FnMut(Event<'_>)>(
        &'b mut self,
        port: &'b mut P,
        events: E,
    ) -> Client<'b, 'a, D, P, E> {
        Client {
            c: self,
            port,
            events,
        }
    }
    /// Lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Immutable policy.
    pub const fn config(&self) -> Config {
        self.config
    }
    /// Confirmed session state.
    pub const fn stream(&self, s: Session) -> Stream {
        self.streams[s.id() as usize - 1]
    }
    pub(crate) fn stream_mut(&mut self, s: Session) -> &mut Stream {
        &mut self.streams[s.id() as usize - 1]
    }
    /// Pending control request, including after timeout or cancellation.
    pub fn pending(&self) -> Option<apr::Header> {
        self.pending.map(|p| p.header)
    }
    pub(crate) fn available(&self) -> Result<()> {
        if self.state != State::Running {
            return Err(STATE);
        }
        if self.pending.is_some() {
            return Err(BUSY);
        }
        Ok(())
    }
    /// Invalidate the service immediately on subsystem or APR withdrawal.
    /// Transmission and receive failures enter the same state. Outstanding
    /// requests remain visible through [Self::pending] and the last
    /// acknowledged state is available for diagnosis only. Keep all DMA
    /// resources pinned until [Self::after_reset].
    pub fn lost<H: Diag + ?Sized>(&mut self, h: &H) {
        if self.state != State::Failed {
            self.scratch.fill(0);
            lifecycle::enter(h, &mut self.state, State::Failed);
        }
    }
    pub(crate) const fn accepts(&self, generation: Option<u64>) -> bool {
        self.boot.accepts(generation)
    }
    pub(crate) fn verify(
        &mut self,
        h: &(impl Diag + ?Sized),
        generation: Option<u64>,
    ) -> Result<()> {
        if self.boot.bind(generation) {
            Ok(())
        } else {
            self.lost(h);
            Err(crate::Error::Gone)
        }
    }
    pub(crate) fn token(&self, s: Session, memory: bool) -> Result<(u64, u32)> {
        // The low word keeps the Linux session convention. Skip any live
        // read token after a sequence wrap.
        for step in 0..=self.slots.len() {
            let seq = self.next.wrapping_add(step as u64);
            let token = s.token(seq as u16, memory);
            if !self.slots.iter().any(|r| r.token() == Some(token)) {
                return Ok((seq, token));
            }
        }
        Err(BUSY)
    }
}

impl<'a> Controller<'a> {
    /// Start with no DMA windows for detection engines with no mapped
    /// parameters, host-supplied models or buffered capture.
    pub fn control_only(config: Config, scratch: &'a mut [u8]) -> Result<Self> {
        Self::new(config, &mut [], &mut [], scratch)
    }
}
