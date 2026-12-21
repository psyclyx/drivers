//! UAUDIO service lifecycle. linux: usb_audio_qmi_svc.c
//! handle_uaudio_stream_req, uaudio_disconnect_cb and
//! uaudio_qmi_disconnect_work.
use crate::{
    Error, Fault, Invalid, Reject, Request, Resources, Result, Token, Wait, Window,
    error::{STATE, WINDOW, device, transport, wire as codec},
    mapping::{Mapping, Plan},
    wire,
};
use core::future::Future;
use hw::{
    Bound, Diag, Fence, Hal, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::Paced,
};
use iommu::{Domain, Invalidate, Prot, inv};
use ipc::{BusError, Datagram};
use qmi::{Header, Kind, Message, Transactions};
use qrtr::Address;

/// Server control bounds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Backpressure on the server socket.
    pub reply: Bound,
    /// Device release after disconnect.
    pub release: Bound,
}

impl Timeouts {
    /// Linux waits up to ten seconds for a release. Bound local
    /// backpressure as well to allow recovery on lost peers.
    pub const LINUX: Self = Self {
        reply: Bound::new(ms(500), us(100)),
        release: Bound::new(ms(10_000), ms(1)),
    };
}
/// One coprocessor peer and one host interrupt domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Authorized QRTR peer.
    pub peer: Address,
    /// Reserved DSP aperture.
    pub window: Window,
    /// Host controller number if available.
    pub controller: Option<u8>,
    /// Secondary interrupter.
    pub interrupter: u8,
    /// Permit coherent DSP mappings.
    pub coherent: bool,
    /// Server deadlines.
    pub timeouts: Timeouts,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No live streams.
    Attached,
    /// Serving requests.
    Running,
    /// A USB or DMA transition is in progress.
    Changing,
    /// All resources released.
    Stopped,
    /// Isolate the peer and recover.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Changing => Handoff,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Disposition of a completed request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// Stream resources lent.
    Enabled(Token),
    /// Stream resources returned.
    Disabled(Token),
    /// Service-level error returned.
    Rejected(Reject),
    /// QMI protocol failure returned.
    Protocol(u16),
    /// Duplicate request answered from cache.
    Replayed,
}

/// USB host control boundary. The service owns the exclusive token
/// lease and all DSP mappings. The host retains ownership of the
/// physical pages, its USB audio driver and the xHCI rings.
pub trait Platform {
    /// Open a matching USB audio altsetting, program the sample rate,
    /// lend the isochronous endpoints and supply a coherent buffer of
    /// exactly `bytes` bytes. Start the secondary event ring for
    /// `first`, reusing that ring for subsequent streams. Publish
    /// initialized DMA buffers before returning. On error leave no
    /// resources acquired. A cancelled call is recovered by `quiesce`.
    fn prepare<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        request: Request,
        bytes: u32,
        first: bool,
    ) -> impl Future<Output = core::result::Result<Resources, Reject>>;
    /// Stop and reclaim endpoints before unmapping. If this is the
    /// final lease, also stop the secondary event ring. Retain all
    /// backing until `release`. Must tolerate a partially prepared token
    /// and retry after a cancelled transition.
    fn quiesce<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        token: Token,
        last: bool,
    ) -> impl Future<Output = core::result::Result<(), hw::Kind>>;
    /// Complete cache synchronization, close the alternate setting
    /// and release backing after successful DSP IOTLB invalidation.
    /// Observe the same retry rules as `quiesce`.
    fn release<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        token: Token,
        last: bool,
    ) -> impl Future<Output = core::result::Result<(), hw::Kind>>;
}

/// Dedicated translation context and its invalidation channel.
pub struct Bus<'a, D, I> {
    /// DSP address space.
    pub domain: &'a mut D,
    /// Matching translation invalidator.
    pub invalidator: &'a mut I,
}

/// Storage for one stream. Caller-supplied, without heap allocation.
pub struct Slot {
    token: Option<Token>,
    device_slot_id: u8,
    interface: u8,
    data: u8,
    feedback: Option<u8>,
    plan: Option<Plan>,
    mapped: u8,
    halted: Option<bool>,
}
impl Slot {
    /// Ready for allocation.
    pub const EMPTY: Self = Self {
        token: None,
        device_slot_id: 0,
        interface: 0,
        data: 0,
        feedback: None,
        plan: None,
        mapped: 0,
        halted: None,
    };
    /// Leased token, including an acquisition or release in progress.
    pub const fn token(&self) -> Option<Token> {
        self.token
    }
    fn conflict(&self, token: Token, r: &Resources, plan: &Plan) -> bool {
        let Some(other) = self.token else {
            return false;
        };
        if self.plan.as_ref().is_none_or(|old| !old.compatible(plan)) {
            return true;
        }
        if (token.card == other.card) != (r.slot == self.device_slot_id) {
            return true;
        }
        if self.device_slot_id != r.slot {
            return false;
        }
        let used = |ep| self.data == ep || self.feedback == Some(ep);
        self.interface == r.descriptors.interface.interface_number
            || used(r.descriptors.data.descriptor.address)
            || r.descriptors
                .feedback
                .is_some_and(|e| used(e.descriptor.address))
    }
}
/// One authorized QMI client with any number of concurrent stream
/// leases. A pending reply and any incomplete invalidation remain
/// owned here across transport backpressure or cancellation.
pub struct Controller<'a, D: Domain, I> {
    cfg: Config,
    state: State,
    boot: ipc::Binding,
    slots: &'a mut [Slot],
    bus: Bus<'a, D, I>,
    event: Option<Mapping>,
    flush: Option<D::Flush>,
    packet: [u8; wire::RESPONSE],
    len: usize,
    pending: Option<Outcome>,
    last: Option<(u16, Request)>,
    transactions: Transactions,
    draining: Option<u16>,
}
impl<'a, D: Domain, I: Invalidate<D::Flush>> Controller<'a, D, I>
where
    D::Error: BusError,
    I::Error: BusError,
{
    /// Check the service peer and aperture. No platform calls.
    pub fn new(slots: &'a mut [Slot], bus: Bus<'a, D, I>, cfg: Config) -> Result<Self> {
        if !cfg.peer.is_data() {
            return Err(Error::Invalid(Invalid::Peer));
        }
        if slots.is_empty() || slots.iter().any(|s| s.token.is_some()) {
            return Err(Error::Invalid(Invalid::Slots));
        }
        let end = cfg.window.end(slots.len())?;
        let bits = bus.domain.iova_bits().min(32);
        let page = u64::from(cfg.window.page);
        if cfg.interrupter == 0
            || end > 1u64 << bits
            || bus
                .domain
                .page_sizes()
                .granule()
                .is_none_or(|n| !page.is_multiple_of(n))
        {
            return Err(WINDOW);
        }
        Ok(Self {
            cfg,
            state: State::Attached,
            boot: ipc::Binding::new(),
            slots,
            bus,
            event: None,
            flush: None,
            packet: [0; wire::RESPONSE],
            len: 0,
            pending: None,
            last: None,
            transactions: Transactions::new(),
            draining: None,
        })
    }
    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Borrow the attached domain and invalidation channel for interrupt
    /// service or recovery. Preserve this exact domain across a channel
    /// restart. Keep the peer isolated through any forced shutdown.
    pub fn transport(&mut self) -> (&D, &mut I) {
        (self.bus.domain, self.bus.invalidator)
    }
    /// Outstanding sessions, including those awaiting cleanup.
    pub fn leases(&self) -> usize {
        self.slots.iter().filter(|s| s.token.is_some()).count()
    }
    /// Is there a reply to transmit before reading another request?
    pub const fn pending(&self) -> bool {
        self.pending.is_some()
    }
    /// Enable processing after registering [`wire::SERVICE`] at the router.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Stop all message processing after QRTR peer loss. Keep rings, DMA
    /// pages, invalidations and the pending reply pinned. Isolate the DSP
    /// before [Self::shutdown] and rebind only after shutdown succeeds.
    pub fn lost(&mut self, h: &(impl Diag + ?Sized)) {
        if matches!(self.state, State::Running | State::Changing) {
            enter(h, &mut self.state, State::Failed);
        }
    }
    /// Select a newly authorized peer after all old leases were released.
    pub fn rebind(&mut self, peer: Address) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        if !peer.is_data() {
            return Err(Error::Invalid(Invalid::Peer));
        }
        self.cfg.peer = peer;
        Ok(())
    }
    fn verify(&mut self, h: &(impl Diag + ?Sized), generation: Option<u64>) -> Result<()> {
        if self.boot.bind(generation) {
            Ok(())
        } else {
            self.lost(h);
            Err(Error::Gone)
        }
    }
    fn failure(&mut self, h: &(impl Diag + ?Sized), e: Error) -> Error {
        if matches!(e, Error::Gone) {
            self.lost(h);
        }
        e
    }
    fn install(&mut self, h: &(impl hw::Barrier + ?Sized), entry: Mapping) -> Result<()> {
        let prot = if self.cfg.coherent {
            Prot::RW.with(Prot::CACHE)
        } else {
            Prot::RW
        };
        self.flush = self
            .bus
            .domain
            .map(
                h,
                u64::from(entry.iova),
                entry.backing.physical,
                u64::from(entry.backing.bus.len),
                prot,
            )
            .map_err(|e| Error::Device(Fault::Map(e.bus_kind())))?;
        Ok(())
    }
    fn remove(&mut self, entry: Mapping) -> Result<()> {
        let flush = self
            .bus
            .domain
            .unmap(u64::from(entry.iova), u64::from(entry.backing.bus.len))
            .map_err(|e| device(e, Fault::Unmap))?;
        self.flush = Some(flush);
        Ok(())
    }
    async fn sync<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        inv::complete(h, self.bus.domain, self.bus.invalidator, &mut self.flush)
            .await
            .map_err(|e| device(e, Fault::Invalidate))
    }
    async fn release<P: Platform + ?Sized, H: Hal + ?Sized>(
        &mut self,
        host: &mut P,
        h: &H,
        index: usize,
    ) -> Result<()> {
        let token = self.slots[index].token.ok_or(STATE)?;
        let last = self.leases() == 1;
        if self.slots[index].halted != Some(last) {
            host.quiesce(h, token, last)
                .await
                .map_err(|e| device(e, Fault::Host))?;
            self.slots[index].halted = Some(last);
        }
        self.sync(h).await?;
        while self.slots[index].mapped != 0 {
            let n = self.slots[index].mapped - 1;
            let entry = self.slots[index].plan.as_ref().ok_or(STATE)?.get(n);
            self.remove(entry)?;
            self.slots[index].mapped = n;
            self.sync(h).await?;
        }
        if last && let Some(event) = self.event {
            self.remove(event)?;
            self.event = None;
            self.sync(h).await?;
        }
        h.fence(Fence::DmaRead);
        host.release(h, token, last)
            .await
            .map_err(|e| device(e, Fault::Host))?;
        self.slots[index] = Slot::EMPTY;
        Ok(())
    }
    async fn map_stream<H: Hal + ?Sized>(&mut self, h: &H, index: usize) -> Result<()> {
        let plan = self.slots[index].plan.as_ref().ok_or(STATE)?;
        let event = plan.event;
        let count = plan.count();
        if self.event.is_none() {
            self.install(h, event)?;
            self.event = Some(event);
            self.sync(h).await?;
        }
        for n in 0..count {
            let entry = self.slots[index].plan.as_ref().ok_or(STATE)?.get(n);
            self.install(h, entry)?;
            self.slots[index].mapped = n + 1;
            self.sync(h).await?;
        }
        Ok(())
    }
    fn granted(&mut self, req: Header, token: Token, index: usize, r: &Resources) -> Result<()> {
        let mut b = wire::reply(&mut self.packet, req, token.encode(), None, Some(r.slot))?;
        r.descriptors.emit(&mut b)?;
        self.slots[index]
            .plan
            .as_ref()
            .ok_or(STATE)?
            .emit(self.cfg.window.sid, &mut b)?;
        b.u8(0x1b, self.cfg.interrupter).map_err(codec)?;
        b.u32(0x1c, wire::speed_code(r.speed)).map_err(codec)?;
        if let Some(n) = self.cfg.controller {
            b.u8(0x1d, n).map_err(codec)?;
        }
        self.len = b.finish().map_err(codec)?;
        Ok(())
    }
    fn reject(&mut self, req: Header, token: u32, reason: Reject) -> Result<Outcome> {
        self.len = wire::reply(&mut self.packet, req, token, Some(reason), None)?
            .finish()
            .map_err(codec)?;
        Ok(Outcome::Rejected(reason))
    }
    async fn enable<P: Platform + ?Sized, H: Hal + ?Sized>(
        &mut self,
        host: &mut P,
        h: &H,
        header: Header,
        request: Request,
    ) -> Result<Outcome> {
        let token = request.token;
        let Some(index) = self.slots.iter().position(|s| s.token.is_none()) else {
            return self.reject(header, token.encode(), Reject::Busy);
        };
        let bytes = self.cfg.window.buffer_bytes(request.buffer_bytes)?;
        let first = self.leases() == 0;
        self.slots[index].token = Some(token);
        let r = match host.prepare(h, request, bytes, first).await {
            Ok(r) => r,
            Err(reason) => {
                self.slots[index] = Slot::EMPTY;
                return self.reject(header, token.encode(), reason);
            }
        };
        let Ok(plan) = self.cfg.window.plan(index, request, &r) else {
            self.release(host, h, index).await?;
            return self.reject(header, token.encode(), Reject::Invalid);
        };
        if self
            .slots
            .iter()
            .enumerate()
            .any(|(n, s)| n != index && s.conflict(token, &r, &plan))
        {
            self.release(host, h, index).await?;
            return self.reject(header, token.encode(), Reject::Busy);
        }
        let slot = &mut self.slots[index];
        slot.device_slot_id = r.slot;
        slot.interface = r.descriptors.interface.interface_number;
        slot.data = r.descriptors.data.descriptor.address;
        slot.feedback = r.descriptors.feedback.map(|f| f.descriptor.address);
        slot.plan = Some(plan);
        match self.map_stream(h, index).await {
            Ok(()) => {}
            Err(Error::Device(Fault::Map(k))) => {
                self.release(host, h, index).await?;
                if k == hw::Kind::Gone {
                    return Err(Error::Gone);
                }
                return self.reject(header, token.encode(), Reject::Memory);
            }
            Err(e) => return Err(e),
        }
        self.granted(header, token, index, &r)?;
        h.fence(Fence::DmaWrite);
        Ok(Outcome::Enabled(token))
    }
    async fn change<P: Platform + ?Sized, H: Hal + ?Sized>(
        &mut self,
        host: &mut P,
        h: &H,
        header: Header,
        request: Request,
    ) -> Result<Outcome> {
        let token = request.token;
        let index = self.slots.iter().position(|s| s.token == Some(token));
        if request.enable {
            if index.is_some() || self.draining == Some(token.card) {
                return self.reject(header, token.encode(), Reject::Busy);
            }
            return self.enable(host, h, header, request).await;
        }
        let Some(index) = index else {
            return self.reject(header, token.encode(), Reject::NotFound);
        };
        self.release(host, h, index).await?;
        self.len = wire::reply(&mut self.packet, header, token.encode(), None, None)?
            .finish()
            .map_err(codec)?;
        Ok(Outcome::Disabled(token))
    }
    async fn dispatch<P: Platform + ?Sized, H: Hal + ?Sized>(
        &mut self,
        host: &mut P,
        h: &H,
        bytes: &[u8],
    ) -> Result<Outcome> {
        let (header, _) = Header::parse(bytes).map_err(codec)?;
        if header.kind != Kind::Request {
            return Err(Error::Invalid(Invalid::Message));
        }
        if header.id != wire::STREAM {
            self.last = None;
            self.len = wire::failed(&mut self.packet, header, qmi::code::INVALID_ID)?;
            return Ok(Outcome::Protocol(qmi::code::INVALID_ID));
        }
        let Ok(msg) = Message::parse(bytes) else {
            self.last = None;
            self.len = wire::failed(&mut self.packet, header, qmi::code::MALFORMED_MSG)?;
            return Ok(Outcome::Protocol(qmi::code::MALFORMED_MSG));
        };
        let Ok(request) = Request::parse(msg) else {
            self.last = None;
            return self.reject(header, msg.u32(2).unwrap_or_default(), Reject::Invalid);
        };
        if self.last == Some((header.transaction, request)) {
            return Ok(Outcome::Replayed);
        }
        self.last = None;
        enter(h, &mut self.state, State::Changing);
        let result = self.change(host, h, header, request).await;
        if result.is_ok() {
            self.last = Some((header.transaction, request));
            enter(h, &mut self.state, State::Running);
        } else {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
    async fn send<Q: Datagram<Address = Address> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        port: &mut Q,
        h: &H,
        bytes: &[u8],
    ) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Reply, self.cfg.timeouts.reply);
        loop {
            if !self.boot.accepts(port.generation()) {
                return Err(Error::Gone);
            }
            if port.try_send_to(self.cfg.peer, bytes).map_err(transport)? {
                return wait.ready(Ok(()));
            }
            wait.not_yet_unread().await?;
        }
    }
    /// Serve one request or retry a pending reply. None means the
    /// socket was empty. Provide enough scratch for the router's maximum
    /// payload, at least [`wire::REQUEST`] bytes. The response remains
    /// queued locally on send timeout. Retrying never reopens endpoints.
    pub async fn service<
        P: Platform + ?Sized,
        Q: Datagram<Address = Address> + ?Sized,
        H: Hal + ?Sized,
    >(
        &mut self,
        host: &mut P,
        port: &mut Q,
        h: &H,
        scratch: &mut [u8],
    ) -> Result<Option<Outcome>> {
        if self.state != State::Running {
            return Err(STATE);
        }
        self.verify(h, port.generation())?;
        if self.pending.is_none() {
            if scratch.len() < wire::REQUEST {
                return Err(Error::Invalid(Invalid::Space));
            }
            let Some((sender, n)) = port
                .try_recv_from(scratch)
                .map_err(|e| self.failure(h, transport(e)))?
            else {
                return Ok(None);
            };
            if sender != self.cfg.peer {
                return Err(Error::Invalid(Invalid::Peer));
            }
            let bytes = scratch.get(..n).ok_or(Error::Device(Fault::Length))?;
            self.pending = Some(self.dispatch(host, h, bytes).await?);
        }
        self.send(port, h, &self.packet[..self.len])
            .await
            .map_err(|e| self.failure(h, e))?;
        Ok(self.pending.take())
    }
    fn card_slot(&self, card: u16) -> Option<u8> {
        self.slots
            .iter()
            .find(|s| s.token.is_some_and(|t| t.card == card))
            .map(|s| s.device_slot_id)
    }
    /// Report a device event for all streams on one sound card.
    pub async fn indicate<Q: Datagram<Address = Address> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        port: &mut Q,
        h: &H,
        card: u16,
        event: wire::Event,
    ) -> Result<()> {
        if self.state != State::Running || self.pending.is_some() {
            return Err(STATE);
        }
        self.verify(h, port.generation())?;
        let slot = self.card_slot(card).ok_or(Error::Invalid(Invalid::Token))?;
        let mut b = [0; 32];
        let id = self.transactions.indication(wire::STREAM).transaction;
        let n = wire::indication(&mut b, id, event, slot, self.cfg.controller)?;
        self.send(port, h, &b[..n])
            .await
            .map_err(|e| self.failure(h, e))
    }
    /// Ask the peer to relinquish a device. Continue serving QMI
    /// commands while waiting for its disable requests. On timeout
    /// keep outstanding mappings until release or hardware isolation.
    pub async fn disconnect<
        P: Platform + ?Sized,
        Q: Datagram<Address = Address> + ?Sized,
        H: Hal + ?Sized,
    >(
        &mut self,
        host: &mut P,
        port: &mut Q,
        h: &H,
        scratch: &mut [u8],
        card: u16,
    ) -> Result<()> {
        if self.state != State::Running || self.draining.is_some_and(|other| other != card) {
            return Err(STATE);
        }
        self.verify(h, port.generation())?;
        if self.pending.is_some() {
            self.service(host, port, h, scratch).await?;
        }
        if self.card_slot(card).is_none() {
            self.draining = None;
            return Ok(());
        }
        self.draining = Some(card);
        self.last = None;
        self.indicate(port, h, card, wire::Event::Disconnect)
            .await?;
        let mut wait = Paced::start(h, Wait::Release, self.cfg.timeouts.release);
        while self.card_slot(card).is_some() {
            self.service(host, port, h, scratch).await?;
            if self.card_slot(card).is_some() {
                wait.not_yet(self.leases() as u64).await?;
            }
        }
        self.draining = None;
        wait.ready(Ok(()))
    }
    /// Retire the server. Before forcing active leases closed, isolate
    /// the remote DMA master. Complete pending invalidations before
    /// reusing pages. Retry on failure with the same platform state.
    pub async fn shutdown<P: Platform + ?Sized, H: Hal + ?Sized>(
        &mut self,
        host: &mut P,
        h: &H,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Changing);
        for index in 0..self.slots.len() {
            if self.slots[index].token.is_some()
                && let Err(e) = self.release(host, h, index).await
            {
                enter(h, &mut self.state, State::Failed);
                return Err(e);
            }
        }
        self.pending = None;
        self.last = None;
        self.draining = None;
        self.packet.fill(0);
        self.len = 0;
        self.boot.reset();
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
