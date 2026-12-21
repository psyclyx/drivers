//! RPM request serialization, matching replies and buffered sleep votes.
use crate::{Ack, Error, Fault, Invalid, Rejection, Result, Version, Wait, error::transport, wire};
use hw::{Bound, Diag, Sleep, lifecycle::enter, time::ms, wait};
use ipc::Packet;
use rpm::{Fields, Resource, Rpm, Set, Vote};
const BUSY: Error = Error::Invalid(Invalid::Busy);
const STATE: Error = Error::Invalid(Invalid::State);
/// Independent budgets for sending and waiting for a reply.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Transport backpressure.
    pub send: Bound,
    /// Response budget including stale messages.
    pub reply: Bound,
}

impl Timeouts {
    /// linux: RPM_REQUEST_TIMEOUT in drivers/soc/qcom/smd-rpm.c.
    pub const LINUX: Self = Self {
        send: Bound::new(ms(5000), ms(1)),
        reply: Bound::new(ms(5000), ms(1)),
    };
}
/// Firmware and power state handling.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Firmware protocol.
    pub version: Version,
    /// Coalesce sleep votes in the caller's table until flush.
    pub defer_sleep: bool,
    /// Link and acknowledgement bounds.
    pub timeouts: Timeouts,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Waiting for a connected endpoint.
    Attached,
    /// Channel accepts resource requests.
    Ready,
    /// Endpoint can be released.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Ready => Running,
        Stopped => Stopped,
    }
}
/// Coalesced sleep parameters for a single resource.
#[derive(Debug, Clone, Copy)]
pub struct SleepSlot<const K: usize> {
    resource: Option<Resource>,
    values: Fields<K>,
}
impl<const K: usize> SleepSlot<K> {
    /// Vacant entry.
    pub const EMPTY: Self = Self {
        resource: None,
        values: Fields::new(),
    };
}
#[derive(Clone, Copy)]
struct Pending {
    id: u32,
    bytes: usize,
    sent: bool,
    sleep: Option<usize>,
}
/// Single-owner firmware session. The transport can be borrowed for
/// just the time needed by one client operation.
pub struct Controller<'a, const K: usize> {
    cfg: Config,
    state: State,
    last: u32,
    boot: ipc::Binding,
    retired: bool,
    scratch: &'a mut [u8],
    sleep: &'a mut [SleepSlot<K>],
    pending: Option<Pending>,
}
impl<'a, const K: usize> Controller<'a, K> {
    /// Bind the shared scratch space and optional sleep slots. The same
    /// packet buffer is reused for acknowledgements after sending.
    pub fn new(cfg: Config, scratch: &'a mut [u8], sleep: &'a mut [SleepSlot<K>]) -> Result<Self> {
        if scratch.len() < wire::ACK_BYTES {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        if cfg.defer_sleep && (K == 0 || sleep.is_empty()) {
            return Err(Error::Invalid(Invalid::Sleep));
        }
        sleep.fill(SleepSlot::EMPTY);
        Ok(Self {
            cfg,
            state: State::Attached,
            last: 1,
            boot: ipc::Binding::new(),
            retired: false,
            scratch,
            sleep,
            pending: None,
        })
    }
    /// Mark a freshly opened service ready.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state == State::Ready {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Sequence ID retained across cancellation.
    pub fn outstanding(&self) -> Option<u32> {
        self.pending.map(|x| x.id)
    }
    /// Number of sleeping resources to flush.
    pub fn deferred(&self) -> usize {
        self.sleep.iter().filter(|s| s.resource.is_some()).count()
    }
    /// A different transport boot or a lost endpoint requires
    /// [Self::after_reset] before any more requests are sent.
    pub const fn retired(&self) -> bool {
        self.retired
    }

    fn observe(&mut self, p: &(impl Packet + ?Sized)) {
        if self.state == State::Ready && !self.retired {
            self.retired = !self.boot.bind(p.generation());
        }
    }
    fn active(&self) -> Result<()> {
        if self.state != State::Ready {
            return Err(STATE);
        }
        if self.retired {
            return Err(Error::Gone);
        }
        Ok(())
    }

    /// Check the transport boot before starting work. This happens
    /// automatically when borrowing a bus or exchanging a packet. For
    /// split requests, call this before the first [Self::begin] if the
    /// lease may change before [Self::submit].
    pub fn bind(&mut self, p: &(impl Packet + ?Sized)) -> Result<()> {
        self.observe(p);
        self.active()
    }
    fn failure(&mut self, e: impl ipc::BusError) -> Error {
        let err = transport(e);
        if matches!(err, Error::Gone) {
            self.retired = true;
        }
        err
    }
    fn available(&self) -> Result<()> {
        self.active()?;
        if self.pending.is_some() {
            return Err(BUSY);
        }
        Ok(())
    }
    /// Prepare a direct request without touching the channel. `submit`
    /// may then be retried as space becomes available.
    pub fn begin(&mut self, set: Set, resource: Resource, values: &[Vote]) -> Result<u32> {
        self.available()?;
        if set == Set::Sleep && self.sleep.iter().any(|s| s.resource == Some(resource)) {
            return Err(BUSY);
        }
        let id = wire::next(self.last);
        let bytes = wire::encode(self.cfg.version, id, set, resource, values, self.scratch)?;
        self.last = id;
        self.pending = Some(Pending {
            id,
            bytes,
            sent: false,
            sleep: None,
        });
        Ok(id)
    }
    /// Try to publish once. Repeating after acceptance never resends.
    pub fn submit<P: Packet + ?Sized>(&mut self, p: &mut P) -> Result<bool> {
        let pending = self.pending.ok_or(STATE)?;
        self.bind(p)?;
        if pending.sent {
            return Ok(true);
        }
        let sent = p
            .try_send(&self.scratch[..pending.bytes])
            .map_err(|e| self.failure(e))?;
        self.pending = Some(Pending { sent, ..pending });
        Ok(sent)
    }
    fn read_ack<P: Packet + ?Sized>(&mut self, p: &mut P) -> Result<Option<Ack>> {
        self.bind(p)?;
        let Some(n) = p.try_recv(self.scratch).map_err(|e| self.failure(e))? else {
            return Ok(None);
        };
        let data = self.scratch.get(..n).ok_or(Error::Device(Fault::Reply))?;
        Ack::decode(self.cfg.version, data).map(Some)
    }
    /// Consume at most one response. `false` means no reply or a late
    /// acknowledgement for an earlier nonblocking sleep flush.
    pub fn poll<P: Packet + ?Sized>(&mut self, p: &mut P) -> Result<bool> {
        let q = self.pending.ok_or(STATE)?;
        if !q.sent {
            return Err(STATE);
        }
        let Some(ack) = self.read_ack(p)? else {
            return Ok(false);
        };
        if ack.id != q.id {
            return Ok(false);
        }
        self.pending = None;
        match ack.rejection {
            Some(Rejection::Missing) => return Err(Error::Device(Fault::Missing)),
            Some(Rejection::Code(c)) => return Err(Error::Device(Fault::Rejected(c))),
            Some(Rejection::Other) => return Err(Error::Device(Fault::Rejected(0))),
            None => (),
        }
        if let Some(i) = q.sleep {
            self.sleep[i] = SleepSlot::EMPTY;
        }
        Ok(true)
    }
    /// Consume one late reply when there is no synchronous request.
    pub fn drain<P: Packet + ?Sized>(&mut self, p: &mut P) -> Result<Option<Ack>> {
        self.available()?;
        self.read_ack(p)
    }
    /// Remove a prepared request only if the endpoint has not accepted it.
    pub fn cancel_unsent(&mut self) -> Result<()> {
        if self.pending.ok_or(STATE)?.sent {
            return Err(BUSY);
        }
        self.pending = None;
        Ok(())
    }
    /// Finish an outstanding transaction, including one left by cancellation.
    /// A timeout preserves ownership. Retry completion or use `after_reset`
    /// once the endpoint has been reset.
    pub async fn complete<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        if !self.pending.ok_or(STATE)?.sent {
            wait::until(h, Wait::Send, self.cfg.timeouts.send, || {
                match self.submit(p) {
                    Ok(false) => None,
                    other => Some(other),
                }
            })
            .await??;
        }
        wait::until(h, Wait::Reply, self.cfg.timeouts.reply, || {
            match self.poll(p) {
                Ok(false) => None,
                other => Some(other),
            }
        })
        .await??;
        Ok(())
    }
    fn enqueue(&mut self, r: Resource, values: &[Vote]) -> Result<()> {
        self.available()?;
        wire::size(self.cfg.version, r, values)?;
        let i = self
            .sleep
            .iter()
            .position(|s| s.resource == Some(r))
            .or_else(|| self.sleep.iter().position(|s| s.resource.is_none()))
            .ok_or(Error::Invalid(Invalid::Sleep))?;
        let mut updated = self.sleep[i].values;
        if !updated.merge(values) {
            return Err(Error::Invalid(Invalid::Sleep));
        }
        if wire::size(self.cfg.version, r, updated.votes())? > self.scratch.len() {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        self.sleep[i] = SleepSlot {
            resource: Some(r),
            values: updated,
        };
        Ok(())
    }
    /// Submit one aggregated value set. Deferred sleep votes are copied
    /// into caller-owned slots, replacing earlier values for the same keys.
    pub async fn write<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        set: Set,
        r: Resource,
        values: &[Vote],
    ) -> Result<()> {
        self.bind(p)?;
        if set == Set::Sleep && self.cfg.defer_sleep {
            return self.enqueue(r, values);
        }
        self.begin(set, r, values)?;
        self.complete(p, h).await
    }
    fn prepare_sleep(&mut self, i: usize) -> Result<()> {
        let s = &self.sleep[i];
        let id = wire::next(self.last);
        let bytes = wire::encode(
            self.cfg.version,
            id,
            Set::Sleep,
            s.resource.ok_or(STATE)?,
            s.values.votes(),
            self.scratch,
        )?;
        self.last = id;
        self.pending = Some(Pending {
            id,
            bytes,
            sent: false,
            sleep: Some(i),
        });
        Ok(())
    }
    /// Publish and acknowledge every deferred sleep request in table order.
    /// On a NACK this and all later entries remain available for a retry.
    pub async fn flush<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        self.bind(p)?;
        self.available()?;
        for i in 0..self.sleep.len() {
            if self.sleep[i].resource.is_some() {
                self.prepare_sleep(i)?;
                self.complete(p, h).await?;
            }
        }
        Ok(())
    }
    /// No-sleep path for late suspend with interrupts masked. Queue up to
    /// `budget` messages and return the number still deferred. Accepted
    /// requests may have late ACKs. Call `drain` on resume to inspect them.
    /// linux: msm_rpm_flush_requests.
    pub fn try_flush<P: Packet + ?Sized>(&mut self, p: &mut P, mut budget: usize) -> Result<usize> {
        self.bind(p)?;
        self.available()?;
        for i in 0..self.sleep.len() {
            if budget == 0 {
                break;
            }
            if self.sleep[i].resource.is_none() {
                continue;
            }
            self.prepare_sleep(i)?;
            let r = self.submit(p);
            self.pending = None;
            if !r? {
                break;
            }
            self.sleep[i] = SleepSlot::EMPTY;
            budget -= 1;
        }
        Ok(self.deferred())
    }
    /// Borrow the bound resource interface for a service client.
    pub fn bus<'s, P: Packet + ?Sized>(&'s mut self, p: &'s mut P) -> Bus<'s, 'a, P, K> {
        // A coordinator can inspect availability without submitting a
        // packet. Pin that first lease as well, even with no dirty votes.
        self.observe(p);
        Bus { c: self, p }
    }
    /// Release only a fully drained controller.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.available()?;
        if self.deferred() != 0 {
            return Err(BUSY);
        }
        self.boot.reset();
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Forget a dead endpoint. Call only after invalidating all client
    /// caches. A reconnected service may safely receive a full replay.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.sleep.fill(SleepSlot::EMPTY);
        self.pending = None;
        self.retired = false;
        self.boot.reset();
        enter(h, &mut self.state, State::Stopped);
    }
}
/// An RPM controller borrowed together with its transport.
pub struct Bus<'s, 'a, P: ?Sized, const K: usize> {
    c: &'s mut Controller<'a, K>,
    p: &'s mut P,
}
impl<P: Packet + ?Sized, const K: usize> Rpm for Bus<'_, '_, P, K> {
    type Error = Error;
    fn vote<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        set: Set,
        r: Resource,
        values: &[Vote],
    ) -> impl core::future::Future<Output = Result<()>> {
        self.c.write(self.p, h, set, r, values)
    }
}

impl<P: Packet + ?Sized, const K: usize> rpm::sleep::Votes for Bus<'_, '_, P, K> {
    type Error = Error;
    fn available(&self) -> bool {
        self.c.available().is_ok()
    }
    fn dirty(&self) -> bool {
        self.c.deferred() != 0
    }
    fn flush(&mut self, budget: usize) -> Result<usize> {
        self.c.try_flush(self.p, budget)
    }
}
