//! Channel namespace, dispatch and temporary packet adapter.
//! linux: aocc_open, aocc_demux_kthread, aocc_send_cmd_msg,
//! aocc_read, aocc_write, aocc_release, aocc_prepare and aocc_complete.
use crate::{
    Channel, Control, Endpoint, Error, Fault, Id, Info, Invalid, MAX_PACKET, MAX_PAYLOAD,
    Readiness, Result, Wait,
    error::{BUSY, ID, SLOT, STATE, STORAGE, transport},
    wire::{MAX_INDEX, Message},
};
use core::time::Duration;
use hw::{Bound, Diag, Sleep, lifecycle::enter, time::ms, wait::Paced};
use ipc::Packet;

/// Bounded publication policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Open, close and power commands.
    pub management: Bound,
    /// Pending backpressure commands.
    pub flow: Bound,
}

impl Timeouts {
    /// Linux control writes are nonblocking. For the optional waiting
    /// APIs, retry lack of queue space at 1 ms intervals for 200 ms.
    pub const LINUX: Self = Self {
        management: Bound::new(ms(200), ms(1)),
        flow: Bound::new(ms(200), ms(1)),
    };
}
/// Controller policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Outgoing queue bounds.
    pub timeouts: Timeouts,
    /// Suggested wake source hold.
    pub wake: Duration,
}

impl Config {
    /// Linux host wake hold, starting at receipt on a wake service.
    pub const LINUX: Self = Self {
        timeouts: Timeouts::LINUX,
        wake: ms(200),
    };
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Storage checked.
    Attached,
    /// Multiplexer operational.
    Running,
    /// No active channels.
    Stopped,
    /// Transport failure or service removal.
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

/// Result of one nonblocking service operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// No queued work.
    Idle,
    /// Pending control message could not be published.
    Blocked,
    /// Published a control message.
    Published(Control),
    /// Dispatched a datagram.
    Received(Info),
    /// Dropped a packet due to private queue limits.
    Dropped(Id),
    /// Scheduled close for an unknown destination.
    Unknown(Id),
}

/// Per-AoC channel namespace. Channel IDs are allocated monotonically
/// across opens and service resets. Retain the controller while old
/// handles or stale peer traffic can exist.
#[must_use]
pub struct Controller<'c, 's, const N: usize = MAX_PAYLOAD> {
    config: Config,
    boot: ipc::Binding,
    state: State,
    scratch: &'c mut [u8; MAX_PACKET],
    channels: &'c mut [Channel<'s, N>],
    next: u32,
    stale: [Option<Id>; 6],
    suspended: bool,
    doorbells: u32,
    wakes: u32,
}
impl<'c, 's, const N: usize> Controller<'c, 's, N> {
    /// Attach an exclusive channel table and one full physical packet.
    /// No transport or device operations are performed.
    pub fn new(
        config: Config,
        scratch: &'c mut [u8; MAX_PACKET],
        channels: &'c mut [Channel<'s, N>],
    ) -> Result<Self> {
        if channels.is_empty() {
            return Err(STORAGE);
        }
        if channels.iter().any(|c| c.binding().is_some()) {
            return Err(BUSY);
        }
        Ok(Self {
            config,
            boot: ipc::Binding::new(),
            state: State::Attached,
            scratch,
            channels,
            next: 2,
            stale: [None; 6],
            suspended: false,
            doorbells: 0,
            wakes: 0,
        })
    }
    /// Start dispatch after the host has discovered the AoC services.
    pub fn start<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Has the sensor framework been notified of host suspend?
    pub const fn suspended(&self) -> bool {
        self.suspended
    }
    /// Suggested host wake lock interval after an eligible delivery.
    pub const fn wake_duration(&self) -> Duration {
        self.config.wake
    }
    /// Drain the count of newly requested host wake events. Includes
    /// wake-eligible packets pumped by temporary ports.
    pub fn take_wakes(&mut self) -> u32 {
        core::mem::take(&mut self.wakes)
    }
    /// Inspect physical channel storage by slot.
    pub fn channel(&self, index: usize) -> Result<&Channel<'s, N>> {
        self.channels.get(index).ok_or(SLOT)
    }
    /// Find the current channel slot for an ID.
    pub fn find(&self, id: Id) -> Option<usize> {
        self.channels
            .iter()
            .position(|c| c.binding().is_some_and(|(i, _)| i == id))
    }
    fn active(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(STATE)
        }
    }
    fn lookup(&self, id: Id) -> Result<(usize, Endpoint)> {
        self.active()?;
        let slot = self.find(id).ok_or(ID)?;
        let (_, endpoint) = self.channels[slot].binding().ok_or(ID)?;
        Ok((slot, endpoint))
    }
    /// Stop after resuming, closing all channels and flushing stale closes.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.active()?;
        if self.suspended
            || self.channels.iter().any(|c| c.binding().is_some())
            || self.stale.iter().any(Option::is_some)
        {
            return Err(BUSY);
        }
        self.boot.reset();
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Invalidate all bindings after peer reset and transport teardown.
    /// Flush stale incoming traffic before starting again.
    pub fn after_reset<H: Diag + ?Sized>(&mut self, h: &H) {
        for c in &mut *self.channels {
            c.clear();
        }
        self.boot.reset();
        self.stale.fill(None);
        self.suspended = false;
        self.doorbells = 0;
        self.wakes = 0;
        enter(h, &mut self.state, State::Attached);
    }
    fn failure<H: Diag + ?Sized>(&mut self, h: &H, e: impl ipc::BusError) -> Error {
        enter(h, &mut self.state, State::Failed);
        transport(e)
    }
    fn verify<P: Packet + ?Sized, H: Diag + ?Sized>(&mut self, p: &P, h: &H) -> Result<()> {
        if self.boot.bind(p.generation()) {
            Ok(())
        } else {
            Err(self.failure(h, hw::Kind::Gone))
        }
    }
    fn publish<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        cmd: Control,
    ) -> Result<bool> {
        self.verify(p, h)?;
        p.try_send(&cmd.encode()).map_err(|e| self.failure(h, e))
    }
    fn allocation(&self, index: usize) -> Result<Id> {
        self.active()?;
        if self.channel(index)?.binding().is_some() {
            return Err(BUSY);
        }
        // A late packet may have scheduled a CLOSE for an ID that
        // would otherwise be allocated next. Never let that close
        // invalidate a newly opened channel on a sibling queue.
        for offset in 0..=6 {
            let Some(id) = self
                .next
                .checked_add(offset)
                .filter(|&n| n <= MAX_INDEX)
                .and_then(Id::new)
            else {
                break;
            };
            if !self.stale.contains(&Some(id)) {
                return Ok(id);
            }
        }
        Err(Error::Invalid(Invalid::Exhausted))
    }
    /// Publish OPEN on the provided physical endpoint. Return None if no
    /// message fit. Only a successful publication consumes an ID.
    pub fn try_open<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        endpoint: Endpoint,
        index: usize,
    ) -> Result<Option<Id>> {
        let id = self.allocation(index)?;
        if !self.publish(p, h, Control::Open(id))? {
            return Ok(None);
        }
        self.next = id.get() + 1;
        self.channels[index].bind(id, endpoint);
        Ok(Some(id))
    }
    /// Wait for OPEN publication and bind a free channel slot.
    pub async fn open<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        endpoint: Endpoint,
        index: usize,
    ) -> Result<Id> {
        let mut wait = Paced::start(h, Wait::Open, self.config.timeouts.management);
        loop {
            if let Some(id) = self.try_open(p, h, endpoint, index)? {
                return wait.ready(Ok(id));
            }
            wait.not_yet_unread().await?;
        }
    }
    /// Publish CLOSE through the original opening service, discarding
    /// any unread packets only on success. Return false on backpressure.
    pub fn try_close<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        id: Id,
    ) -> Result<bool> {
        let (slot, _) = self.lookup(id)?;
        if !self.publish(p, h, Control::Close(id))? {
            return Ok(false);
        }
        self.channels[slot].clear();
        Ok(true)
    }
    /// Close the channel through its opening service.
    pub async fn close<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        id: Id,
    ) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Close, self.config.timeouts.management);
        loop {
            if self.try_close(p, h, id)? {
                return wait.ready(Ok(()));
            }
            wait.not_yet(id.get()).await?;
        }
    }
    /// Notify the primary USF service of host suspend or completed wake.
    pub fn try_power<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        suspend: bool,
    ) -> Result<bool> {
        self.active()?;
        self.verify(p, h)?;
        if self.suspended == suspend {
            return Ok(true);
        }
        let cmd = if suspend {
            Control::Suspend
        } else {
            Control::Resume
        };
        if !self.publish(p, h, cmd)? {
            return Ok(false);
        }
        self.suspended = suspend;
        Ok(true)
    }
    /// Bounded version of [`Self::try_power`]. The packet service must be
    /// [`Endpoint::USF`].
    pub async fn power<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        suspend: bool,
    ) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Power, self.config.timeouts.management);
        loop {
            if self.try_power(p, h, suspend)? {
                return wait.ready(Ok(()));
            }
            wait.not_yet_unread().await?;
        }
    }
    /// Subscribe a USF channel to shared-memory wakeup notifications.
    /// The caller must separately enable and acknowledge the service IRQ.
    pub fn subscribe(&mut self, id: Id, on: bool) -> Result<()> {
        let (slot, _) = self.lookup(id)?;
        self.channels[slot].watch(on, self.doorbells)
    }
    /// Record a shared-memory notification for every current subscriber.
    pub fn doorbell(&mut self) -> Result<()> {
        self.active()?;
        self.doorbells = self.doorbells.wrapping_add(1);
        Ok(())
    }
    /// Inspect a channel, consuming only its doorbell counter delta.
    pub fn poll(&mut self, id: Id) -> Result<Readiness> {
        let (slot, _) = self.lookup(id)?;
        Ok(self.channels[slot].poll(self.doorbells))
    }
    /// Next control message for a physical service, if any.
    pub fn pending(&self, endpoint: Endpoint) -> Option<Control> {
        if let Some(id) = self.stale[endpoint.index()] {
            return Some(Control::Close(id));
        }
        self.channels.iter().find_map(|c| {
            c.control()
                .filter(|&(ep, _)| ep == endpoint)
                .map(|(_, cmd)| cmd)
        })
    }
    /// Publish at most one deferred close or backpressure command.
    pub fn service<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        endpoint: Endpoint,
    ) -> Result<Step> {
        self.active()?;
        self.verify(p, h)?;
        let Some(cmd) = self.pending(endpoint) else {
            return Ok(Step::Idle);
        };
        if !self.publish(p, h, cmd)? {
            return Ok(Step::Blocked);
        }
        match cmd {
            Control::Close(_) => self.stale[endpoint.index()] = None,
            Control::Block(id) | Control::Unblock(id) => {
                let slot = self.find(id).ok_or(ID)?;
                self.channels[slot].sent(cmd);
            }
            _ => return Err(STATE),
        }
        Ok(Step::Published(cmd))
    }
    /// Drain deferred commands on one physical service. Use after
    /// consuming packets even if no new receive interrupts are expected.
    pub async fn flush<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        endpoint: Endpoint,
    ) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Control, self.config.timeouts.flow);
        loop {
            match self.service(p, h, endpoint)? {
                Step::Idle => return wait.ready(Ok(())),
                Step::Published(_) => {}
                _ => wait.not_yet_unread().await?,
            }
        }
    }
    /// Perform one unit of work on the selected physical service.
    /// Deferred controls have priority. A full private inbox reports
    /// a drop and does not displace any previously queued message.
    pub fn pump<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        endpoint: Endpoint,
    ) -> Result<Step> {
        let control = self.service(p, h, endpoint)?;
        if control != Step::Idle {
            return Ok(control);
        }
        let Some(n) = p.try_recv(self.scratch).map_err(|e| self.failure(h, e))? else {
            return Ok(Step::Idle);
        };
        let bytes = self
            .scratch
            .get(..n)
            .ok_or(Error::Device(Fault::Length(n)))?;
        let m = Message::parse(bytes)?;
        let slot = self.find(m.id).filter(|&i| {
            self.channels[i]
                .binding()
                .is_some_and(|(_, home)| home.service == endpoint.service)
        });
        let Some(slot) = slot else {
            self.stale[endpoint.index()] = Some(m.id);
            return Ok(Step::Unknown(m.id));
        };
        if endpoint.lane == crate::Lane::Wake && !m.non_wake {
            self.wakes = self.wakes.saturating_add(1);
        }
        if let Some(info) = self.channels[slot].push(endpoint, m) {
            Ok(Step::Received(info))
        } else {
            Ok(Step::Dropped(m.id))
        }
    }
    /// Read one already demultiplexed message. An undersized destination
    /// leaves the packet queued. Any unreported drops are returned once
    /// as [`Fault::Loss`] before the next packet is exposed.
    pub fn receive(&mut self, id: Id, dst: &mut [u8]) -> Result<Option<Info>> {
        let (slot, _) = self.lookup(id)?;
        self.channels[slot].receive(dst)
    }
    /// Borrow the opening physical service as one logical packet channel.
    /// Poll other lanes separately to catch non-wake delivery.
    pub fn port<'a, H: Diag + ?Sized, P: Packet + ?Sized>(
        &'a mut self,
        p: &'a mut P,
        h: &'a H,
        id: Id,
    ) -> Result<Port<'a, 'c, 's, H, P, N>> {
        let (slot, endpoint) = self.lookup(id)?;
        self.verify(p, h)?;
        Ok(Port {
            ctrl: self,
            p,
            h,
            id,
            slot,
            endpoint,
        })
    }
}
/// Short-lived logical packet service. Progress is bounded to at most
/// one underlying transport operation per call.
pub struct Port<'a, 'c, 's, H: ?Sized, P: ?Sized, const N: usize = MAX_PAYLOAD> {
    ctrl: &'a mut Controller<'c, 's, N>,
    p: &'a mut P,
    h: &'a H,
    id: Id,
    slot: usize,
    endpoint: Endpoint,
}
impl<H: Diag + ?Sized, P: Packet + ?Sized, const N: usize> Port<'_, '_, '_, H, P, N> {
    /// Nonblocking receive with lane and wake metadata.
    pub fn try_message(&mut self, dst: &mut [u8]) -> Result<Option<Info>> {
        self.ctrl.active()?;
        let c = &self.ctrl.channels[self.slot];
        if c.queued() == 0 && c.lost() == 0 {
            self.ctrl.pump(self.p, self.h, self.endpoint)?;
        }
        self.ctrl.channels[self.slot].receive(dst)
    }
    /// Channel ID on the physical queue.
    pub const fn id(&self) -> Id {
        self.id
    }
}
impl<H: Diag + ?Sized, P: Packet + ?Sized, const N: usize> Packet for Port<'_, '_, '_, H, P, N> {
    type Error = Error;
    fn generation(&self) -> Option<u64> {
        self.p.generation()
    }
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool> {
        self.ctrl.active()?;
        if bytes.len() > MAX_PAYLOAD {
            return Err(crate::error::LENGTH);
        }
        if self.ctrl.service(self.p, self.h, self.endpoint)? != Step::Idle {
            return Ok(false);
        }
        let message = Message {
            id: self.id,
            non_wake: false,
            payload: bytes,
        };
        let n = message.encode(self.ctrl.scratch)?;
        self.p
            .try_send(&self.ctrl.scratch[..n])
            .map_err(|e| self.ctrl.failure(self.h, e))
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>> {
        Ok(self.try_message(dst)?.map(|info| info.bytes))
    }
}
