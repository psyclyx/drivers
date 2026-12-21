//! APR port ownership and acknowledged session state.
use crate::{
    Client, Config, Result, Window,
    data::Transfers,
    error::{BUSY, SPACE, STATE, request},
    memory,
    session::Pending,
};
use hw::{Barrier, Diag, DmaBuffer, dma::HostDma, lifecycle};
use ipc::Packet;
use q6::voice::{
    Calibration, Command, Control, Device, Event, Exchange, Service, State as Call, Version,
};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Packet and DMA storage validated.
    Attached,
    /// MVM interface discovery.
    Starting,
    /// Accepting CVD commands.
    Running,
    /// All handles and mappings released.
    Stopped,
    /// Link or protocol fault. Reset the DSP before reuse.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Confirmed firmware state. No field changes on an explicit rejection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Session {
    /// Negotiated CVD interface.
    pub version: Version,
    /// MVM handle.
    pub manager: Option<u16>,
    /// CVS handle.
    pub stream: Option<u16>,
    /// CVP handle.
    pub processor: Option<u16>,
    /// Modem control enabled.
    pub dual: bool,
    /// Explicit stream attachment.
    pub stream_bound: bool,
    /// Processor attached to MVM.
    pub processor_bound: bool,
    /// Endpoints of the current voice processor.
    pub device: Option<Device>,
    /// Topology ready for activation.
    pub committed: bool,
    /// Voice processor enabled.
    pub enabled: bool,
    /// Voice state requested from MVM.
    pub call: Call,
    /// In-call playback.
    pub playback: bool,
    /// In-call recording.
    pub recording: bool,
    /// Received tone detection.
    pub dtmf: bool,
    /// Microphone break notifications.
    pub activity: bool,
    /// HD voice enabled.
    pub hd: bool,
    /// Out-of-band packet mode selected.
    pub shared: bool,
    /// Active shared vocoder pages.
    pub exchange: Option<Exchange>,
}

impl Session {
    pub(crate) const fn empty(version: Version) -> Self {
        Self {
            version,
            manager: None,
            stream: None,
            processor: None,
            dual: false,
            stream_bound: false,
            processor_bound: false,
            device: None,
            committed: false,
            enabled: false,
            call: Call::Stopped,
            playback: false,
            recording: false,
            dtmf: false,
            activity: false,
            hd: false,
            shared: false,
            exchange: None,
        }
    }
    /// Dynamic APR session port.
    pub const fn handle(&self, s: Service) -> Option<u16> {
        match s {
            Service::Manager => self.manager,
            Service::Stream => self.stream,
            Service::Processor => self.processor,
        }
    }
    /// All mandatory paths are present and can start processing.
    pub const fn ready(&self) -> bool {
        self.manager.is_some()
            && self.stream.is_some()
            && self.processor.is_some()
            && (self.dual || self.stream_bound)
            && self.processor_bound
            && self.enabled
            && self.committed
            && (!self.shared || self.exchange.is_some())
    }
}
/// A single application voice port. Share the underlying remote link by
/// routing each host port to a distinct controller.
pub struct Controller<'a, D = HostDma<[u8; 0]>> {
    boot: ipc::Binding,
    pub(crate) state: State,
    pub(crate) config: Config,
    pub(crate) port: u16,
    pub(crate) control: Control<'a>,
    pub(crate) scratch: &'a mut [u8],
    pub(crate) table: Option<&'a mut D>,
    pub(crate) windows: &'a mut [Window<D>],
    pub(crate) session: Session,
    pub(crate) registrations: [Option<(Calibration, u32)>; 4],
    pub(crate) data: Transfers,
    pub(crate) pending: Option<Pending>,
    pub(crate) next: u32,
}
impl<'a> Controller<'a> {
    /// Create a session without shared memory. In-band packets are available.
    pub fn control_only(
        port: u16,
        control: Control<'a>,
        config: Config,
        scratch: &'a mut [u8],
    ) -> Result<Self> {
        Self::new(port, control, config, scratch, None, &mut [])
    }
}
impl<'a, D: DmaBuffer> Controller<'a, D> {
    /// Validate command buffers and all allocations. No remote access.
    pub fn new(
        port: u16,
        control: Control<'a>,
        config: Config,
        scratch: &'a mut [u8],
        table: Option<&'a mut D>,
        windows: &'a mut [Window<D>],
    ) -> Result<Self> {
        if config.batch == 0 || scratch.len() < apr::HEADER + 44 {
            return Err(SPACE);
        }
        memory::validate(table.as_deref(), windows)?;
        Command::Manager(control).write(scratch).map_err(request)?;
        Command::Stream(control).write(scratch).map_err(request)?;
        Ok(Self {
            state: State::Attached,
            boot: ipc::Binding::new(),
            config,
            port,
            control,
            scratch,
            table,
            windows,
            session: Session::empty(Version::Legacy),
            registrations: [None; 4],
            data: Transfers::default(),
            pending: None,
            next: 1,
        })
    }
    /// Bind a transport and a synchronous event consumer. Releasing this
    /// borrow preserves in-flight commands and shared buffer ownership.
    pub fn bind<'b, P, E>(&'b mut self, port: &'b mut P, events: E) -> Client<'b, 'a, D, P, E>
    where
        P: Packet + ?Sized,
        E: FnMut(Event<'_>),
    {
        Client {
            c: self,
            port,
            events,
        }
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Application port.
    pub const fn port(&self) -> u16 {
        self.port
    }
    /// Session state including partial setup and teardown.
    pub const fn session(&self) -> &Session {
        &self.session
    }
    /// Current calibration tables with MVM handles.
    pub fn registrations(&self) -> impl Iterator<Item = (Calibration, u32)> + '_ {
        self.registrations.iter().flatten().copied()
    }
    /// Header of the single outstanding command.
    pub fn pending(&self) -> Option<apr::Header> {
        self.pending.map(|v| v.header)
    }
    /// The caller has reset ADSP, discarded its pending link messages and
    /// made further DMA impossible. Reclaim even uncertain mappings.
    pub fn after_reset<H: Barrier + Diag + ?Sized>(&mut self, h: &H) {
        self.boot.reset();
        self.scratch.fill(0);
        let table = if self.pending.is_some_and(Pending::maps) {
            self.table.as_deref()
        } else {
            None
        };
        Self::reset_storage(h, table, self.windows);
        self.registrations.fill(None);
        self.data = Transfers::default();
        self.pending = None;
        self.session = Session::empty(Version::Legacy);
        lifecycle::enter(h, &mut self.state, State::Attached);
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
    pub(crate) fn live(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(STATE)
        }
    }
    pub(crate) fn idle(&self) -> Result<()> {
        if self.pending.is_none() {
            Ok(())
        } else {
            Err(BUSY)
        }
    }
}
