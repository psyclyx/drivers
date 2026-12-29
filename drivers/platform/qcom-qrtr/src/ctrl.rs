//! Edge startup, local name service and endpoint dispatch.
//! linux: net/qrtr/qrtr.c (qrtr_endpoint_register, qrtr_node_rx_work,
//! qrtr_send_resume_tx) and net/qrtr/ns.c (ctrl_cmd_*).
use crate::{
    Endpoint, Error, Fault, Invalid, Result, Wait,
    error::{frame, link},
    flow::{self, Flow},
};
use hw::{Bound, Diag, Sleep, lifecycle::enter, time::ms, wait};
use ipc::Packet;
use qrtr::{Address, BROADCAST, CONTROL, Command, Frame, Header, Kind, Server, Service, Version};
const BAD: Error = Error::Invalid(Invalid::State);
const ENDPOINT: Error = Error::Invalid(Invalid::Endpoint);
const ROUTE: Error = Error::Device(Fault::Route);
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Storage bound, no I/O.
    Attached,
    /// Exchanging router HELLO packets.
    Handshake,
    /// Peer discovered and ports active.
    Online,
    /// Draining service withdrawals.
    Closing,
    /// Link quiesced.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Handshake => Handoff,
        Online => Running,
        Closing => Configured,
        Stopped => Stopped,
    }
}
/// Bounds for optional blocking operations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Initial HELLO.
    pub hello: Bound,
    /// Service discovery.
    pub service: Bound,
    /// Shutdown announcements.
    pub stop: Bound,
}

impl Timeouts {
    /// Host budgets for operations Linux can also drive asynchronously.
    pub const LINUX: Self = Self {
        hello: Bound::new(ms(5000), ms(1)),
        service: Bound::new(ms(10000), ms(1)),
        stop: Bound::new(ms(5000), ms(1)),
    };
}
/// Local edge identity and defaults.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Host node ID.
    pub local: u32,
    /// Initial remote control node or BROADCAST for automatic discovery.
    pub remote: u32,
    /// TX format, both formats accepted on RX.
    pub version: Version,
    /// Wait bounds.
    pub timeouts: Timeouts,
}

impl Config {
    /// Start with a v1 broadcast HELLO and learn the remote node.
    pub const fn new(local: u32) -> Self {
        Self {
            local,
            remote: BROADCAST,
            version: Version::V1,
            timeouts: Timeouts::LINUX,
        }
    }
}
/// Result of servicing the edge once.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// No work pending.
    Idle,
    /// Transport lacks room for a control message.
    Blocked,
    /// Outbound control packet accepted.
    Sent(Command),
    /// Inbound control packet applied.
    Received(Command),
    /// One packet queued for this endpoint index.
    Data(usize),
    /// Drain a packet from this endpoint to resume dispatch.
    Full(usize),
    /// Packet for another socket or node.
    Ignored,
}

/// One edge, up to S remote service records and F active flow windows.
/// Scratch buffers must accommodate the transport header as well as the
/// payload. Use at least 52 bytes for router announcements.
pub struct Controller<'a, const S: usize, const F: usize> {
    cfg: Config,
    boot: ipc::Binding,
    state: State,
    remote: u32,
    endpoints: &'a mut [Endpoint<'a>],
    directory: [Option<Server>; S],
    flows: [Flow; F],
    rx: &'a mut [u8],
    tx: &'a mut [u8],
    retained: usize,
    cursor: usize,
    hello: bool,
    closing_ports: bool,
}
impl<'a, const S: usize, const F: usize> Controller<'a, S, F> {
    /// Validate the configuration without touching the transport.
    pub fn new(
        endpoints: &'a mut [Endpoint<'a>],
        rx: &'a mut [u8],
        tx: &'a mut [u8],
        cfg: Config,
    ) -> Result<Self> {
        if cfg.local == BROADCAST
            || cfg.remote == cfg.local
            || rx.len() < 52
            || tx.len() < 52
            || S == 0
            || F == 0
            || [cfg.timeouts.hello, cfg.timeouts.service, cfg.timeouts.stop]
                .iter()
                .any(|b| b.poll.is_zero())
            || (cfg.version == Version::V2
                && (cfg.local >= 0xffff || (cfg.remote != BROADCAST && cfg.remote >= 0xffff)))
        {
            return Err(Error::Invalid(Invalid::Config));
        }
        for (i, endpoint) in endpoints.iter().enumerate() {
            if !endpoint.valid()
                || endpoints[..i].iter().any(|ep| ep.port == endpoint.port)
                || (cfg.version == Version::V2 && endpoint.port >= 0xfffe)
            {
                return Err(ENDPOINT);
            }
        }
        Ok(Self {
            cfg,
            boot: ipc::Binding::new(),
            state: State::Attached,
            remote: cfg.remote,
            endpoints,
            directory: [None; S],
            flows: [Flow::EMPTY; F],
            rx,
            tx,
            retained: 0,
            cursor: 0,
            hello: false,
            closing_ports: false,
        })
    }
    /// Current lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Active peer node.
    pub const fn remote(&self) -> Option<u32> {
        if self.remote == BROADCAST {
            None
        } else {
            Some(self.remote)
        }
    }
    /// Inspect the queue and binding.
    pub fn endpoint(&self, index: usize) -> Result<&Endpoint<'a>> {
        self.endpoints.get(index).ok_or(ENDPOINT)
    }
    /// Query the local directory populated by NEW_SERVER. A zero number
    /// or packed instance matches all servers in that field.
    pub fn lookup(&self, service: Service) -> Option<Address> {
        self.servers()
            .find(|s| service.matches(s.service))
            .map(|s| s.address)
    }
    /// Remote service records on this transport.
    pub fn servers(&self) -> impl Iterator<Item = Server> + '_ {
        self.directory.iter().flatten().copied()
    }
    /// Number of packets sent to an address since its last confirmation.
    pub fn outstanding(&self, addr: Address) -> u8 {
        self.flows
            .iter()
            .find(|f| f.address == Some(addr))
            .map_or(0, |f| f.pending)
    }
    pub(crate) fn verify(&mut self, p: &(impl Packet + ?Sized)) -> Result<()> {
        if self.boot.bind(p.generation()) {
            Ok(())
        } else {
            Err(Error::Gone)
        }
    }
    fn clear(&mut self) {
        self.boot.reset();
        self.directory.fill(None);
        self.flows.fill(Flow::EMPTY);
        for ep in &mut *self.endpoints {
            ep.clear();
        }
        self.remote = self.cfg.remote;
        self.retained = 0;
        self.cursor = 0;
        self.hello = false;
        self.closing_ports = false;
    }
    /// Discard all identities after the host has reset the underlying edge.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.clear();
        enter(h, &mut self.state, State::Stopped);
    }
    /// Start a HELLO exchange. Subsequent calls to [Controller::pump]
    /// advance the handshake.
    pub fn begin(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(BAD);
        }
        self.clear();
        enter(h, &mut self.state, State::Handshake);
        Ok(())
    }
    /// Start the handshake and wait for the peer, including initial
    /// service announcements from the local node.
    pub async fn start(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        p: &mut (impl Packet + ?Sized),
    ) -> Result<()> {
        self.begin(h)?;
        wait::until(h, Wait::Hello, self.cfg.timeouts.hello, || {
            if let Err(e) = self.pump(h, p) {
                return Some(Err(e));
            }
            (self.state == State::Online && self.cursor == self.endpoints.len()).then_some(Ok(()))
        })
        .await?
    }
    /// Restrict a local client to one peer. An existing connection can
    /// only be changed after a peer departure or a new handshake.
    pub fn bind(&mut self, index: usize, peer: Address) -> Result<()> {
        if self.state != State::Online {
            return Err(BAD);
        }
        if !peer.is_data()
            || peer.node == self.cfg.local
            || (self.cfg.version == Version::V2 && (peer.node >= 0xffff || peer.port >= 0xfffe))
        {
            return Err(Error::Invalid(Invalid::Address));
        }
        let ep = self.endpoints.get_mut(index).ok_or(ENDPOINT)?;
        if ep.peer == Some(peer) {
            return Ok(());
        }
        if ep.service.is_some() || ep.peer.is_some() || ep.pending() != 0 || ep.confirm.is_some() {
            return Err(Error::Invalid(Invalid::Busy));
        }
        ep.departed = false;
        ep.peer = Some(peer);
        Ok(())
    }
    /// Wait for the first matching service, then bind a client to its address.
    pub async fn connect(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        p: &mut (impl Packet + ?Sized),
        index: usize,
        service: Service,
    ) -> Result<Address> {
        if self.state != State::Online {
            return Err(BAD);
        }
        if self.endpoint(index)?.service.is_some() {
            return Err(ENDPOINT);
        }
        self.verify(p)?;
        let addr = wait::until(h, Wait::Service, self.cfg.timeouts.service, || {
            if let Some(addr) = self.lookup(service) {
                return Some(Ok(addr));
            }
            if let Err(e) = self.pump(h, p) {
                return Some(Err(e));
            }
            if self.state != State::Online {
                return Some(Err(Error::Gone));
            }
            self.lookup(service).map(Ok)
        })
        .await??;
        self.bind(index, addr)?;
        Ok(addr)
    }
    /// Begin withdrawing all local services, then clients and the node.
    pub fn request_stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Online {
            return Err(BAD);
        }
        self.cursor = 0;
        enter(h, &mut self.state, State::Closing);
        Ok(())
    }
    /// Send withdrawals in order, retrying only packets the link declined.
    pub async fn stop(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        p: &mut (impl Packet + ?Sized),
    ) -> Result<()> {
        self.request_stop(h)?;
        wait::until(h, Wait::Shutdown, self.cfg.timeouts.stop, || {
            if let Err(e) = self.pump(h, p) {
                return Some(Err(e));
            }
            (self.state == State::Stopped).then_some(Ok(()))
        })
        .await?
    }
    fn transmit(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        mut header: Header,
        bytes: &[u8],
    ) -> Result<bool> {
        header.version = self.cfg.version;
        let n = header.encode(self.tx, bytes).map_err(|e| {
            Error::Invalid(if e == qrtr::Error::Address {
                Invalid::Address
            } else {
                Invalid::Length
            })
        })?;
        p.try_send(&self.tx[..n]).map_err(link)
    }
    fn announce(&mut self, p: &mut (impl Packet + ?Sized), cmd: Command) -> Result<Event> {
        let source = if let Command::DelClient(a) = cmd {
            a
        } else {
            Address::control(self.cfg.local)
        };
        let h = Header::new(cmd.kind(), source, Address::control(self.remote));
        Ok(if self.transmit(p, h, &cmd.bytes())? {
            Event::Sent(cmd)
        } else {
            Event::Blocked
        })
    }
    fn ctrl_tx(
        &mut self,
        h: &(impl Diag + ?Sized),
        p: &mut (impl Packet + ?Sized),
    ) -> Result<Option<Event>> {
        if !self.hello {
            let event = self.announce(p, Command::Hello)?;
            self.hello = event != Event::Blocked;
            return Ok(Some(event));
        }
        if self.state == State::Handshake {
            return Ok(None);
        }
        for i in 0..self.endpoints.len() {
            if let Some(peer) = self.endpoints[i].confirm {
                let a = Address::new(self.cfg.local, self.endpoints[i].port);
                let cmd = Command::ResumeTx(a);
                let header = Header::new(Kind::ResumeTx, a, peer);
                if !self.transmit(p, header, &cmd.bytes())? {
                    return Ok(Some(Event::Blocked));
                }
                self.endpoints[i].confirm = None;
                return Ok(Some(Event::Sent(cmd)));
            }
        }
        loop {
            if self.cursor == self.endpoints.len() {
                if self.state != State::Closing {
                    return Ok(None);
                }
                if self.closing_ports || self.endpoints.is_empty() {
                    break;
                }
                self.closing_ports = true;
                self.cursor = 0;
            }
            let ep = &self.endpoints[self.cursor];
            let address = Address::new(self.cfg.local, ep.port);
            let cmd = if self.closing_ports {
                Command::DelClient(address)
            } else if let Some(service) = ep.service {
                let s = Server { service, address };
                if self.state == State::Closing {
                    Command::DelServer(s)
                } else {
                    Command::NewServer(s)
                }
            } else {
                self.cursor += 1;
                continue;
            };
            let event = self.announce(p, cmd)?;
            if event != Event::Blocked {
                self.cursor += 1;
            }
            return Ok(Some(event));
        }
        let event = self.announce(p, Command::Bye)?;
        if event != Event::Blocked {
            self.after_reset(h);
        }
        Ok(Some(event))
    }

    fn remove(&mut self, dead: impl Fn(Address) -> bool) {
        for record in &mut self.directory {
            if record.is_some_and(|s| dead(s.address)) {
                *record = None;
            }
        }
        for f in &mut self.flows {
            if f.address.is_some_and(&dead) {
                *f = Flow::EMPTY;
            }
        }
        for ep in &mut *self.endpoints {
            ep.remove(&dead);
        }
    }
    fn control(&mut self, h: &(impl Diag + ?Sized), header: Header, cmd: Command) -> Result<Event> {
        let node = header.source.node;
        if matches!(cmd, Command::Hello) {
            if node == BROADCAST
                || node == self.cfg.local
                || header.source.port != CONTROL
                || (self.remote != BROADCAST && self.remote != node)
                || (self.cfg.version == Version::V2 && node >= 0xffff)
            {
                return Err(ROUTE);
            }
            self.remote = node;
            self.cursor = 0;
            if self.state == State::Handshake {
                enter(h, &mut self.state, State::Online);
            }
            return Ok(Event::Received(cmd));
        }
        if self.state != State::Online || node == BROADCAST || node == self.cfg.local {
            return Err(ROUTE);
        }
        match cmd {
            Command::NewServer(s) | Command::DelServer(s) => {
                // A remote processor can bridge others, and announces their
                // servers from its own node.
                // linux: ctrl_cmd_new_server, qrtr_endpoint_post in 6.12
                let far = s.address.node;
                if s.service.id == 0
                    || !s.address.is_data()
                    || far == BROADCAST
                    || far == self.cfg.local
                {
                    return Err(ROUTE);
                }
                if let Command::NewServer(_) = cmd {
                    let existing = self
                        .directory
                        .iter()
                        .flatten()
                        .find(|old| old.address == s.address)
                        .copied();
                    if existing != Some(s) {
                        if existing.is_some() {
                            self.remove(|a| a == s.address);
                        }
                        let dst = self
                            .directory
                            .iter_mut()
                            .find(|slot| slot.is_none())
                            .ok_or(Error::Device(Fault::Directory))?;
                        *dst = Some(s);
                    }
                } else {
                    self.remove(|a| a == s.address);
                }
            }
            Command::DelClient(a) => {
                if !a.is_data() || a.node != node {
                    return Err(ROUTE);
                }
                self.remove(|old| old == a);
            }
            Command::ResumeTx(a) => {
                if !a.is_data()
                    || a.node != node
                    || (header.source.port != CONTROL && header.source != a)
                {
                    return Err(ROUTE);
                }
                if let Some(f) = self.flows.iter_mut().find(|f| f.address == Some(a)) {
                    *f = Flow::EMPTY;
                }
            }
            Command::Bye | Command::DelProc(_) => {
                let gone = if let Command::DelProc(n) = cmd {
                    n
                } else {
                    node
                };
                if gone == BROADCAST || gone == self.cfg.local {
                    return Err(ROUTE);
                }
                if gone == self.remote {
                    self.after_reset(h);
                } else {
                    self.remove(|a| a.node == gone);
                }
            }
            Command::NewLookup(_) | Command::DelLookup(_) => return Ok(Event::Ignored),
            Command::Hello | Command::Ping | Command::Exit => {}
        }
        Ok(Event::Received(cmd))
    }
    fn receive(
        &mut self,
        h: &(impl Diag + ?Sized),
        p: &mut (impl Packet + ?Sized),
    ) -> Result<Event> {
        let received = if self.retained != 0 {
            core::mem::take(&mut self.retained)
        } else if let Some(received) = p.try_recv(self.rx).map_err(link)? {
            received
        } else {
            return Ok(Event::Idle);
        };
        let bytes = self
            .rx
            .get(..received)
            .ok_or(Error::Device(Fault::Length))?;
        let Frame {
            header, payload, ..
        } = Frame::parse(bytes).map_err(frame)?;
        let dst = header.destination;
        if dst.node != self.cfg.local && dst.node != BROADCAST {
            return Ok(Event::Ignored);
        }
        if header.kind != Kind::Data {
            let cmd = Command::parse(header.kind, payload).map_err(frame)?;
            return self.control(h, header, cmd);
        }
        if self.state != State::Online
            || dst.node != self.cfg.local
            || !header.source.is_data()
            || header.source.node == self.cfg.local
        {
            return Err(ROUTE);
        }
        let Some(i) = self.endpoints.iter().position(|ep| ep.port == dst.port) else {
            return Ok(Event::Ignored);
        };
        let ep = &mut self.endpoints[i];
        if ep.departed || ep.peer.is_some_and(|a| a != header.source) {
            return Ok(Event::Ignored);
        }
        match ep.push(header, payload) {
            Ok(true) => Ok(Event::Data(i)),
            Ok(false) => {
                self.retained = received;
                Ok(Event::Full(i))
            }
            Err(e) => {
                if header.confirm {
                    ep.confirm = Some(header.source);
                }
                Err(e)
            }
        }
    }
    /// Service one inbound frame or one pending control message. A blocked
    /// control transmit still allows receive progress. A full queue keeps
    /// the undelivered frame in the RX workspace.
    #[inline]
    pub fn pump(
        &mut self,
        h: &(impl Diag + ?Sized),
        p: &mut (impl Packet + ?Sized),
    ) -> Result<Event> {
        if matches!(self.state, State::Attached | State::Stopped) {
            return Err(BAD);
        }
        self.verify(p)?;
        match self.ctrl_tx(h, p)? {
            Some(Event::Blocked)
                if self.state == State::Online
                    && !self.endpoints.iter().any(|e| e.confirm.is_some()) =>
            {
                match self.receive(h, p)? {
                    Event::Idle => Ok(Event::Blocked),
                    e => Ok(e),
                }
            }
            Some(e) => Ok(e),
            None => self.receive(h, p),
        }
    }
    /// Submit a datagram to any remote socket on this edge. Flow control
    /// is shared across all local ports sending to the same destination.
    #[inline]
    pub fn send_to(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        index: usize,
        destination: Address,
        b: &[u8],
    ) -> Result<bool> {
        if self.state != State::Online {
            return Err(BAD);
        }
        self.verify(p)?;
        let ep = self.endpoint(index)?;
        if ep.departed {
            return Err(Error::Gone);
        }
        if !destination.is_data()
            || destination.node == self.cfg.local
            || ep.peer.is_some_and(|a| a != destination)
        {
            return Err(Error::Invalid(Invalid::Address));
        }
        let mut header = Header::new(
            Kind::Data,
            Address::new(self.cfg.local, ep.port),
            destination,
        );
        let Some(i) = flow::find(&self.flows, destination) else {
            // linux: qrtr_tx_wait asks for a confirmation if it cannot
            // allocate a tracking entry.
            header.confirm = true;
            return self.transmit(p, header, b);
        };
        let Some((pending, confirm)) = flow::next(self.flows[i].pending) else {
            return Ok(false);
        };
        header.confirm = confirm;
        if !self.transmit(p, header, b)? {
            return Ok(false);
        }
        self.flows[i] = Flow {
            address: Some(destination),
            pending,
        };
        Ok(true)
    }
    /// Consume one queued datagram. The next pump will acknowledge a
    /// confirmed datagram only after the application took delivery.
    #[inline]
    pub fn recv_from(&mut self, index: usize, b: &mut [u8]) -> Result<Option<(Address, usize)>> {
        if self.state != State::Online {
            return Err(BAD);
        }
        self.endpoints.get_mut(index).ok_or(ENDPOINT)?.pop(b)
    }
}
