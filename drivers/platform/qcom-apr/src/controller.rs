//! Receive dispatch and bound packet ports.
use crate::{
    Endpoint, Error, Fault, Invalid, Result, Wait,
    error::{ENDPOINT, STATE, STORAGE},
};
use apr::{Address, Header, Packet as Message, domain};
use hw::{Bound, Diag, Kind, Sleep, lifecycle::enter, wait::Paced};
use ipc::{BusError, Packet};

/// Remote side of one APR transport.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Remote {
    /// Applications DSP audio services.
    Audio = domain::ADSP,
    /// Modem DSP voice services.
    Modem = domain::MODEM,
}
/// Router lifecycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Storage attached with no live port.
    Attached,
    /// Transport online.
    Online,
    /// Clients detached and queues drained.
    Stopped,
    /// Transport removed or reset.
    Failed,
}
hw::staged! {
    State{
        Attached=>Attached,
        Online=>Running,
        Stopped=>Stopped,
        Failed=>Failed,
    }
}
/// One receive attempt. Malformed, foreign and unbound datagrams are consumed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// No packet available.
    Idle,
    /// Packet saved in an endpoint slot.
    Queued(usize),
    /// Preserved in scratch. Drain this port before polling for further data.
    Blocked(usize),
    /// No endpoint owns the destination service and port.
    Unbound(Header),
    /// Source or destination domain mismatch.
    Foreign(Header),
    /// Invalid message.
    Malformed(apr::Error),
    /// Peer reset. All queued packets and handles are invalid.
    Reset(Header),
}
#[derive(Clone, Copy)]
struct Held {
    endpoint: usize,
    header: Header,
    len: usize,
}
/// One router per packet transport.
#[must_use]
pub struct Controller<'a> {
    remote: Remote,
    endpoints: &'a mut [Endpoint<'a>],
    scratch: &'a mut [u8],
    held: Option<Held>,
    state: State,
    boot: ipc::Binding,
}
impl<'a> Controller<'a> {
    /// Validate the entire route table before exposing a port.
    pub fn new(
        remote: Remote,
        endpoints: &'a mut [Endpoint<'a>],
        scratch: &'a mut [u8],
    ) -> Result<Self> {
        if scratch.len() < apr::HEADER {
            return Err(STORAGE);
        }
        if endpoints.is_empty()
            || endpoints
                .iter()
                .enumerate()
                .any(|(i, e)| !e.valid() || endpoints[..i].iter().any(|prior| e.overlaps(prior)))
        {
            return Err(Error::Invalid(Invalid::Binding));
        }
        Ok(Self {
            remote,
            endpoints,
            scratch,
            held: None,
            state: State::Attached,
            boot: ipc::Binding::new(),
        })
    }
    /// Current state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Transport domain.
    pub const fn remote(&self) -> Remote {
        self.remote
    }
    /// Inspect selectors and queue occupancy.
    pub fn endpoint(&self, index: usize) -> Result<&Endpoint<'a>> {
        self.endpoints.get(index).ok_or(ENDPOINT)
    }
    /// Find the endpoint for one application address.
    pub fn route(&self, address: Address) -> Option<usize> {
        self.endpoints.iter().position(|e| e.accepts(address))
    }
    /// Endpoint holding up the channel, if any.
    pub fn blocked(&self) -> Option<usize> {
        self.held.map(|v| v.endpoint)
    }
    /// Header and byte count of the next packet for an endpoint.
    pub fn peek(&self, index: usize) -> Result<Option<(Header, usize)>> {
        let queued = self.endpoint(index)?.peek();
        Ok(queued.or_else(|| {
            self.held
                .filter(|h| h.endpoint == index)
                .map(|h| (h.header, h.len))
        }))
    }
    fn check(&self) -> Result<()> {
        match self.state {
            State::Online => Ok(()),
            State::Failed => Err(Error::Gone),
            _ => Err(STATE),
        }
    }
    fn verify(&mut self, h: &(impl Diag + ?Sized), p: &(impl Packet + ?Sized)) -> Result<()> {
        if self.boot.bind(p.generation()) {
            Ok(())
        } else {
            self.lost(h);
            Err(Error::Gone)
        }
    }
    fn clear(&mut self) {
        self.boot.reset();
        self.held = None;
        self.scratch.fill(0);
        for endpoint in &mut *self.endpoints {
            endpoint.clear();
        }
    }
    /// Activate fresh transport bindings. Reopen a removed or reset channel first.
    pub fn start<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Online {
            return Err(STATE);
        }
        self.clear();
        enter(h, &mut self.state, State::Online);
        Ok(())
    }
    /// Stop a quiesced channel. Pending data must be delivered first.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.check()?;
        if self.held.is_some() || self.endpoints.iter().any(|e| e.pending() != 0) {
            return Err(STATE);
        }
        self.clear();
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Revoke all ports and discard stale data after transport removal.
    pub fn lost<H: Diag + ?Sized>(&mut self, h: &H) {
        self.clear();
        enter(h, &mut self.state, State::Failed);
    }
    fn transport<H: Diag + ?Sized>(&mut self, h: &H, e: impl BusError) -> Error {
        match e.bus_kind() {
            Kind::Gone => {
                self.lost(h);
                Error::Gone
            }
            Kind::Invalid => STORAGE,
            k => Error::Device(Fault::Transport(k)),
        }
    }
    fn queue(&mut self, v: Held) -> Step {
        if self.endpoints[v.endpoint].push(v.header, &self.scratch[..v.len]) {
            self.scratch[..v.len].fill(0);
            self.held = None;
            Step::Queued(v.endpoint)
        } else {
            self.held = Some(v);
            Step::Blocked(v.endpoint)
        }
    }
    /// Route one received packet. A blocked packet is retried before touching the link.
    pub fn pump<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        h: &H,
        link: &mut P,
    ) -> Result<Step> {
        self.check()?;
        self.verify(h, link)?;
        if let Some(v) = self.held {
            return Ok(self.queue(v));
        }
        let Some(len) = link
            .try_recv(self.scratch)
            .map_err(|e| self.transport(h, e))?
        else {
            return Ok(Step::Idle);
        };
        let bytes = self
            .scratch
            .get(..len)
            .ok_or(Error::Device(Fault::Length))?;
        let step = match Message::parse(bytes) {
            Err(e) => Step::Malformed(e),
            Ok(msg) => {
                let header = msg.header;
                if header.source.domain != self.remote as u8
                    || header.destination.domain != domain::APPS
                {
                    Step::Foreign(header)
                } else if header.opcode == apr::RESET_EVENTS && header.kind == apr::Kind::Event {
                    self.lost(h);
                    return Ok(Step::Reset(header));
                } else if let Some(endpoint) = self.route(header.destination) {
                    return Ok(self.queue(Held {
                        endpoint,
                        header,
                        len,
                    }));
                } else {
                    Step::Unbound(header)
                }
            }
        };
        self.scratch[..len].fill(0);
        Ok(step)
    }
    /// Wait until a packet is consumed or an endpoint needs service.
    pub async fn wait<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        link: &mut P,
        bound: Bound,
    ) -> Result<Step> {
        let mut wait = Paced::start(h, Wait::Receive, bound);
        loop {
            let result = self.pump(h, link)?;
            if result != Step::Idle {
                return wait.ready(Ok(result));
            }
            wait.not_yet(0u8).await?;
        }
    }
    /// Consume the next saved packet without polling the transport.
    /// Insufficient output space leaves the packet available for retry.
    pub fn receive(&mut self, index: usize, out: &mut [u8]) -> Result<Option<usize>> {
        self.check()?;
        if let Some(n) = self.endpoints.get_mut(index).ok_or(ENDPOINT)?.pop(out)? {
            return Ok(Some(n));
        }
        let Some(v) = self.held.filter(|h| h.endpoint == index) else {
            return Ok(None);
        };
        out.get_mut(..v.len)
            .ok_or(STORAGE)?
            .copy_from_slice(&self.scratch[..v.len]);
        self.scratch[..v.len].fill(0);
        self.held = None;
        Ok(Some(v.len))
    }
    /// Lease a bound endpoint as an independent packet interface.
    pub fn port<'b, P: Packet + ?Sized, H: Diag + ?Sized>(
        &'b mut self,
        h: &'b H,
        link: &'b mut P,
        index: usize,
    ) -> Result<Port<'b, 'a, H, P>> {
        self.check()?;
        self.endpoint(index)?;
        self.verify(h, link)?;
        Ok(Port {
            router: self,
            h,
            link,
            index,
        })
    }
}
/// Temporary exclusive access to one bound endpoint.
pub struct Port<'b, 'a, H: ?Sized, P: ?Sized> {
    router: &'b mut Controller<'a>,
    h: &'b H,
    link: &'b mut P,
    index: usize,
}
impl<H: Diag + ?Sized, P: Packet + ?Sized> Packet for Port<'_, '_, H, P> {
    type Error = Error;
    fn generation(&self) -> Option<u64> {
        self.link.generation()
    }
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool> {
        self.router.check()?;
        let message = Message::parse(bytes).map_err(|e| Error::Invalid(Invalid::Packet(e)))?;
        let header = message.header;
        if !self.router.endpoints[self.index].accepts(header.source)
            || header.destination.domain != self.router.remote as u8
            || header.destination.service != header.source.service
        {
            return Err(Error::Invalid(Invalid::Route));
        }
        self.link
            .try_send(bytes)
            .map_err(|e| self.router.transport(self.h, e))
    }
    fn try_recv(&mut self, out: &mut [u8]) -> Result<Option<usize>> {
        if let Some(n) = self.router.receive(self.index, out)? {
            return Ok(Some(n));
        }
        let (what, why) = match self.router.pump(self.h, self.link)? {
            Step::Queued(i) | Step::Blocked(i) if i == self.index => {
                return self.router.receive(i, out);
            }
            Step::Reset(_) => return Err(Error::Gone),
            Step::Malformed(e) => (Wait::Framing, Fault::Packet(e)),
            Step::Foreign(_) => (Wait::Domain, Fault::Route),
            Step::Unbound(_) => (Wait::Unbound, Fault::Route),
            _ => return Ok(None),
        };
        hw::ignore(self.h, what, Err::<(), _>(Error::Device(why)));
        Ok(None)
    }
}
