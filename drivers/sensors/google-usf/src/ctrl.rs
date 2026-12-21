//! Bounded USF transactions on one or two ordered packet ports.
use crate::{
    Answer, Command, Error, Fault, Invalid, Lane, Notice, Result, Slot, Subscription, Wait,
    dispatch::{Effect, Pending, Receiver, Saved},
    error::{BUSY, STATE, STORAGE, transport},
    wire::{Assembly, Fragment, Key, MTU, Reply},
};
use hw::{Bound, Diag, Sleep, lifecycle::enter, time::ms, wait::Paced};
use ipc::Packet;

/// Bounds on host requests.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Combined transmission and response budget.
    pub transaction: Bound,
}

impl Timeouts {
    /// USF's five second synchronous request timeout, paced at 1 ms.
    pub const LINUX: Self = Self {
        transaction: Bound::new(ms(5000), ms(1)),
    };
}
/// Transport and dispatch policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Largest datagram without fragmentation.
    pub mtu: usize,
    /// Maximum frames visited per datagram, including batch containers.
    pub budget: u16,
    /// Synchronous wait policy.
    pub timeouts: Timeouts,
}

impl Config {
    /// Standard USF transport and wait limits. The host traversal limit
    /// bounds work even for malicious batches with repeated references.
    pub const LINUX: Self = Self {
        mtu: MTU,
        budget: 256,
        timeouts: Timeouts::LINUX,
    };
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Buffers validated.
    Attached,
    /// Dispatch enabled with no request pending.
    Running,
    /// Outgoing request retained for publication.
    Sending,
    /// Awaiting matching response.
    Waiting,
    /// Completed transaction retained for the caller.
    Replied,
    /// No subscriptions or pending requests.
    Stopped,
    /// Transport lost or reporter ownership uncertain.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Sending => Running,
        Waiting => Running,
        Replied => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Result of a nonblocking advance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// No incoming data.
    Idle,
    /// Transmit queue full and no incoming data.
    Blocked,
    /// Published one datagram.
    Sent,
    /// Processed one inbound datagram.
    Received,
    /// Matched a reply available through complete.
    Ready,
}

/// Publication progress for a pending request. Byte counts exclude
/// fragment wrappers. They measure the encoded message, not the payload
/// length supplied by the caller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Publication {
    /// Correlation key for the logical request.
    pub key: Key,
    /// Channel selected for its entire lifetime.
    pub lane: Lane,
    /// Bytes the transport confirmed it accepted. A failed send can
    /// have an unknown effect beyond this boundary.
    pub sent: usize,
    /// Total bytes in this encoding.
    pub total: usize,
}

/// Exclusive caller storage for one USF connection.
pub struct Buffers<'a> {
    /// Outgoing logical request, including envelope and payload.
    pub request: &'a mut [u8],
    /// One physical datagram, at least the configured MTU.
    pub packet: &'a mut [u8],
    /// Largest accepted inbound fragmented message.
    pub assembly: &'a mut [u8],
    /// Largest response payload that the application needs to retain.
    pub reply: &'a mut [u8],
    /// One entry per simultaneous sampling subscription.
    pub slots: &'a mut [Slot],
}
/// One instance per connection or paired logical channels. Preserve its
/// backing storage while subscriptions or unpublished replies exist.
#[must_use]
pub struct Controller<'a> {
    config: Config,
    boot: ipc::Binding,
    instance: u64,
    next: u32,
    state: State,
    slots: &'a mut [Slot],
    tx: &'a mut [u8],
    frame: &'a mut [u8],
    assembly: Assembly<'a>,
    secondary: Option<Assembly<'a>>,
    reply: &'a mut [u8],
    pending: Option<Pending>,
    saved: Option<Saved>,
}
impl<'a> Controller<'a> {
    /// Attach buffers and an instance identifier unique among controllers
    /// whose subscription tokens may coexist.
    pub fn new(
        config: Config,
        instance: u64,
        Buffers {
            slots,
            request,
            packet,
            assembly,
            reply,
        }: Buffers<'a>,
    ) -> Result<Self> {
        if config.budget == 0
            || Fragment::capacity(config.mtu) == 0
            || config.mtu > flatbuffers::MAX_BYTES
            || packet.len() < config.mtu
            || request.is_empty()
        {
            return Err(STORAGE);
        }
        if slots.iter().any(|s| s.active().is_some()) {
            return Err(BUSY);
        }
        Ok(Self {
            config,
            boot: ipc::Binding::new(),
            instance,
            next: 1,
            state: State::Attached,
            slots,
            tx: request,
            frame: &mut packet[..config.mtu],
            assembly: Assembly::new(assembly),
            secondary: None,
            reply,
            pending: None,
            saved: None,
        })
    }
    /// Bind both logical USF connections to a shared reporter directory
    /// and request ID space. Supply a separate reassembly buffer for
    /// fragments arriving on the non-wake channel.
    pub fn paired(
        config: Config,
        instance: u64,
        buffers: Buffers<'a>,
        non_wake: &'a mut [u8],
    ) -> Result<Self> {
        if non_wake.is_empty() {
            return Err(STORAGE);
        }
        let mut client = Self::new(config, instance, buffers)?;
        client.secondary = Some(Assembly::new(non_wake));
        Ok(client)
    }
    /// Logical channel required for the next request step, if any.
    pub fn pending_lane(&self) -> Option<Lane> {
        self.pending.map(|p| p.lane)
    }
    /// Number of bytes retained by an incomplete fragmented message
    /// on the chosen logical channel.
    pub fn buffered_on(&self, lane: Lane) -> Result<usize> {
        match lane {
            Lane::Wake => Ok(self.assembly.buffered()),
            Lane::NonWake => self
                .secondary
                .as_ref()
                .map(Assembly::buffered)
                .ok_or(Error::Invalid(Invalid::Lane)),
        }
    }
    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Current transaction key, including a retained completion.
    pub fn pending(&self) -> Option<Key> {
        self.pending.map(|p| p.key)
    }
    /// Retained request identity and publication progress, including
    /// after transport loss. Inspect before [Self::after_reset].
    pub fn publication(&self) -> Option<Publication> {
        self.pending.map(|p| Publication {
            key: p.key,
            lane: p.lane,
            sent: p.sent,
            total: p.size,
        })
    }
    /// Number of inbound fragment bytes awaiting a continuation.
    pub const fn buffered(&self) -> usize {
        self.assembly.buffered()
    }
    /// Enumerate currently owned reporters, including acknowledged changes
    /// within a batch that followed a matched response. See
    /// [Self::quarantined] after an uncertain transition.
    pub fn subscriptions(&self) -> impl Iterator<Item = Subscription> + '_ {
        self.slots
            .iter()
            .filter_map(Slot::active)
            .filter(|_| self.state != State::Failed)
    }
    /// Previously acknowledged subscriptions quarantined on loss or
    /// an ambiguous update. Kept until [Self::after_reset] and unusable
    /// for new requests in this state.
    pub fn quarantined(&self) -> impl Iterator<Item = Subscription> + '_ {
        self.slots
            .iter()
            .filter_map(Slot::active)
            .filter(|_| self.state == State::Failed)
    }
    /// Activate after opening the packet channel.
    pub fn start<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Shut down only after acknowledged stops and collected completions.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.pending.is_some() || self.subscriptions().next().is_some() {
            return Err(BUSY);
        }
        if self.state != State::Running {
            return Err(STATE);
        }
        self.boot.reset();
        self.assembly.clear();
        if let Some(assembly) = &mut self.secondary {
            assembly.clear();
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    fn revoke(&mut self) {
        self.assembly.discard();
        if let Some(a) = &mut self.secondary {
            a.discard();
        }
        self.tx.fill(0);
        self.frame.fill(0);
        self.reply.fill(0);
        self.saved = None;
    }
    /// Quarantine reporters and discard partial replies immediately on
    /// peer loss. The same transition occurs on a transport failure or
    /// an uncertain reporter command. Retain all storage until reset.
    pub fn lost<H: Diag + ?Sized>(&mut self, h: &H) {
        self.revoke();
        enter(h, &mut self.state, State::Failed);
    }
    /// Invalidate all subscriptions and in-flight data only after the
    /// caller has independently confirmed peer reset and queue teardown.
    /// Request numbers are preserved across restarts.
    pub fn after_reset<H: Diag + ?Sized>(&mut self, h: &H) {
        self.revoke();
        self.boot.reset();
        self.slots.fill(Slot::new());
        self.pending = None;
        enter(h, &mut self.state, State::Attached);
    }
    /// Validate the command and retain its complete encoding without any
    /// transport access. A failed encoding consumes no request ID.
    pub fn begin<H: Diag + ?Sized>(&mut self, h: &H, cmd: Command<'_>) -> Result<Key> {
        let lane = if self.secondary.is_some() {
            cmd.lane()
        } else {
            Lane::Wake
        };
        self.begin_on(h, lane, cmd)
    }
    /// Select the logical channel explicitly. Once queued, fragments
    /// stay on this channel until completion or reset.
    pub fn begin_on<H: Diag + ?Sized>(
        &mut self,
        h: &H,
        lane: Lane,
        cmd: Command<'_>,
    ) -> Result<Key> {
        if lane == Lane::NonWake && self.secondary.is_none() {
            return Err(Error::Invalid(Invalid::Lane));
        }
        if self.pending.is_some() {
            return Err(BUSY);
        }
        if self.state != State::Running {
            return Err(STATE);
        }
        if self.next == 0 {
            return Err(Error::Invalid(Invalid::Exhausted));
        }
        let effect = Effect::new(cmd, self.slots)?;
        let size = cmd.encode(self.next, self.tx)?;
        let key = Key {
            opcode: cmd.opcode(),
            request: self.next,
        };
        self.next = self.next.wrapping_add(1);
        self.pending = Some(Pending {
            lane,
            key,
            server: cmd.server(),
            effect,
            size,
            sent: 0,
        });
        enter(h, &mut self.state, State::Sending);
        Ok(key)
    }
    /// Cancel only if the peer has received no part of the request.
    pub fn cancel_unsent<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::Sending {
            return Err(STATE);
        }
        if self.pending.ok_or(STATE)?.sent != 0 {
            return Err(BUSY);
        }
        self.pending = None;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    fn fail<H: Diag + ?Sized>(&mut self, h: &H, error: Error) -> Error {
        self.lost(h);
        error
    }
    /// Send a single-datagram response to an inbound host request. This
    /// is permitted while waiting for a server response. On backpressure
    /// no part was sent and the caller retains the message for retry.
    pub fn try_reply<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        r: Reply<'_>,
    ) -> Result<bool> {
        if !matches!(self.state, State::Running | State::Waiting | State::Replied) {
            return Err(STATE);
        }
        self.verify(p, h)?;
        let n = r.encode(self.frame)?;
        p.try_send(&self.frame[..n])
            .map_err(|e| self.fail(h, transport(e)))
    }
    fn verify(&mut self, p: &(impl Packet + ?Sized), h: &(impl Diag + ?Sized)) -> Result<()> {
        if !self.boot.bind(p.generation()) {
            return Err(self.fail(h, Error::Gone));
        }
        Ok(())
    }
    fn publish<P: Packet + ?Sized, H: Diag + ?Sized>(&mut self, p: &mut P, h: &H) -> Result<bool> {
        let pending = self.pending.ok_or(STATE)?;
        let message = &self.tx[..pending.size];
        let (packet, count) = if pending.size <= self.config.mtu {
            (message, message.len())
        } else {
            let part = Fragment::next(message, pending.sent, self.config.mtu)?;
            let size = part.encode(self.frame)?;
            (&self.frame[..size], part.bytes.len())
        };
        if !p.try_send(packet).map_err(|e| self.fail(h, transport(e)))? {
            return Ok(false);
        }
        let current = self.pending.as_mut().ok_or(STATE)?;
        current.sent += count;
        if current.sent == current.size {
            enter(h, &mut self.state, State::Waiting);
        }
        Ok(true)
    }
    /// Publish at most one datagram. When blocked, waiting, or idle, also
    /// try one receive. Dispatch asynchronous traffic in order even in a
    /// batch containing a correlated response. A malformed suffix does
    /// not roll back previously delivered notifications or a saved reply.
    pub fn advance<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        notices: &mut impl FnMut(Notice<'_>),
    ) -> Result<Step> {
        let lane = self.pending_lane().unwrap_or(Lane::Wake);
        self.advance_on(p, h, lane, notices)
    }
    /// One bounded step on the selected logical channel. The caller may
    /// alternate between short-lived port leases. A step on the inactive
    /// lane can drain events but cannot publish or consume a transaction
    /// belonging to its sibling.
    pub fn advance_on<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        lane: Lane,
        notices: &mut impl FnMut(Notice<'_>),
    ) -> Result<Step> {
        if lane == Lane::NonWake && self.secondary.is_none() {
            return Err(Error::Invalid(Invalid::Lane));
        }
        let selected = self.pending_lane() == Some(lane);
        match self.state {
            State::Sending if selected => {
                self.verify(p, h)?;
                if self.publish(p, h)? {
                    return Ok(Step::Sent);
                }
            }
            State::Running | State::Waiting | State::Sending => self.verify(p, h)?,
            State::Replied => {
                self.verify(p, h)?;
                return Ok(Step::Ready);
            }
            _ => return Err(STATE),
        }
        let Some(n) = p
            .try_recv(self.frame)
            .map_err(|e| self.fail(h, transport(e)))?
        else {
            return Ok(if self.state == State::Sending && selected {
                Step::Blocked
            } else {
                Step::Idle
            });
        };
        let Some(packet) = self.frame.get(..n) else {
            return Err(self.fail(h, Error::Device(Fault::Length(n))));
        };
        let mut rx = Receiver {
            instance: self.instance,
            pending: self
                .pending
                .filter(|_| self.state == State::Waiting && selected),
            slots: self.slots,
            destination: self.reply,
            saved: &mut self.saved,
            notices,
            uncertain: false,
        };
        let assembly = match lane {
            Lane::Wake => &mut self.assembly,
            Lane::NonWake => self
                .secondary
                .as_mut()
                .ok_or(Error::Invalid(Invalid::Lane))?,
        };
        let result = rx.receive(assembly, packet, self.config.budget);
        if rx.uncertain {
            self.lost(h);
        } else if self.saved.is_some() {
            enter(h, &mut self.state, State::Replied);
        }
        result?;
        Ok(if self.state == State::Replied {
            Step::Ready
        } else {
            Step::Received
        })
    }
    /// Consume a correlated reply. Returned slices borrow reply storage.
    pub fn complete<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Answer<'_>> {
        if self.state != State::Replied {
            return Err(STATE);
        }
        let pending = self.pending.take().ok_or(STATE)?;
        let saved = self.saved.take().ok_or(STATE)?;
        enter(h, &mut self.state, State::Running);
        saved.answer(pending, self.reply)
    }
    /// Wait for the existing request and consume its reply. Cancellation
    /// and timeout preserve publication progress. Resume with this method.
    /// On a paired connection, lend the port selected by [`Self::pending_lane`].
    pub async fn finish<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        notices: &mut impl FnMut(Notice<'_>),
    ) -> Result<Answer<'_>> {
        if self.pending.is_none() {
            return Err(STATE);
        }
        let mut wait = Paced::start(h, Wait::Transaction, self.config.timeouts.transaction);
        loop {
            if self.advance(p, h, notices)? == Step::Ready {
                return wait.ready(self.complete(h));
            }
            wait.not_yet_unread().await?;
        }
    }
    /// Submit and wait for one command, delivering intervening notifications.
    /// On a paired connection, lend the port selected by [`Command::lane`].
    pub async fn execute<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        cmd: Command<'_>,
        notices: &mut impl FnMut(Notice<'_>),
    ) -> Result<Answer<'_>> {
        self.begin(h, cmd)?;
        self.finish(p, h, notices).await
    }
}
