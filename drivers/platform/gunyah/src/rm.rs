//! The client of the resource manager.
//! linux: gh_rm_iface.c, and hh_rm_core.c of the 5.4 kernel for the
//! transport.
use crate::{Error, Fault, Hypervisor, Invalid, Receiver, Result, Sender, Wait};
use gunyah_rm::{
    Vmid, Writer,
    event::Event,
    irq,
    mem::{self, Accept, Accepted, MAX_RANGES, Parcel, Range, Transfer},
    rpc::{self, Header, Kind, MESSAGE},
    vm::{self, Image, Resources, Status, StopReason},
};
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};

/// Client lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Not started.
    Attached,
    /// Calls work.
    Running,
    /// No more calls.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Stopped => Stopped,
    }
}
/// Waits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// For room in the queue.
    pub room: Bound,
    /// For a reply.
    pub reply: Bound,
}
impl Timeouts {
    /// Linux has no limit in either wait. These are of this driver, wide
    /// enough for wiping lent memory.
    pub const DEFAULT: Self = Self {
        room: Bound::new(ms(1000), us(100)),
        reply: Bound::new(ms(10_000), us(100)),
    };
}
/// Memory for messages in several parts.
#[derive(Debug)]
pub struct Buffers<'b> {
    /// Requests. A parcel with 512 ranges needs about 8300 bytes.
    pub request: &'b mut [u8],
    /// Replies, at least [`rpc::PART`] bytes.
    pub reply: &'b mut [u8],
    /// Events, at least [`rpc::PART`] bytes.
    pub event: &'b mut [u8],
}
/// Messages without a use.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counters {
    /// Replies to calls that nobody waits for any more.
    pub stale: u32,
    /// Broken messages, and events longer than their buffer.
    pub dropped: u32,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum To {
    Reply,
    Event,
    Skip,
}
// A message in several parts that has not ended.
#[derive(Clone, Copy, Debug)]
struct Series {
    to: To,
    id: u32,
    more: u8,
    left: u8,
    len: usize,
}
// A request, and the part that goes out next.
#[derive(Clone, Copy, Debug)]
struct Outgoing {
    id: u32,
    sequence: u16,
    len: usize,
    next: u8,
}
/// The client. `F` gets all events. It can not call the client, so it
/// usually queues them.
pub struct Rm<'b, H, F> {
    tx: Sender<H>,
    rx: Receiver<H>,
    buf: Buffers<'b>,
    timeouts: Timeouts,
    on: F,
    state: State,
    vmid: Vmid,
    sequence: u16,
    outgoing: Option<Outgoing>,
    waiting: Option<(u32, u16)>,
    code: u32,
    result: Option<Result<usize>>,
    series: Option<Series>,
    counters: Counters,
}
impl<'b, H: Hypervisor, F: FnMut(Event<'_>)> Rm<'b, H, F> {
    /// A client with the queues to and from the resource manager. Nothing
    /// is sent.
    pub fn new(
        tx: Sender<H>,
        rx: Receiver<H>,
        buf: Buffers<'b>,
        timeouts: Timeouts,
        on: F,
    ) -> Result<Self> {
        if !timeouts.room.is_paced() || !timeouts.reply.is_paced() {
            return Err(Invalid::Timing.into());
        }
        if buf.reply.len() < rpc::PART || buf.event.len() < rpc::PART {
            return Err(Invalid::Buffer.into());
        }
        Ok(Self {
            tx,
            rx,
            buf,
            timeouts,
            on,
            state: State::Attached,
            vmid: 0,
            sequence: 0,
            outgoing: None,
            waiting: None,
            code: 0,
            result: None,
            series: None,
            counters: Counters::default(),
        })
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Number of this machine. Zero before [`Rm::start`].
    pub const fn vmid(&self) -> Vmid {
        self.vmid
    }
    /// Messages without a use.
    pub const fn counters(&self) -> Counters {
        self.counters
    }
    /// Ask for the number of this machine, which shows that the resource
    /// manager answers.
    pub async fn start<S: Sleep + Diag>(&mut self, hal: &S) -> Result<Vmid> {
        if self.state == State::Running {
            return Err(Invalid::State.into());
        }
        let r = self.exchange(hal, vm::GET_VMID, |_| ()).await?;
        self.vmid = mem::handle(r).ok_or(Fault::Reply)? as u16;
        enter(hal, &mut self.state, State::Running);
        Ok(self.vmid)
    }
    /// No more calls. Memory that was given away stays away.
    pub fn stop(&mut self, hal: &(impl Diag + ?Sized)) -> Result<()> {
        self.running()?;
        enter(hal, &mut self.state, State::Stopped);
        Ok(())
    }
    fn running(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    /// Handle one message, after the receive interrupt. Returns false when
    /// there is none.
    pub fn poll(&mut self) -> Result<bool> {
        let mut message = [0; MESSAGE];
        let Some(n) = self.rx.receive(&mut message)? else {
            return Ok(false);
        };
        match Header::unpack(&message[..n]) {
            Some((h, body)) => self.message(h, body),
            None => self.drop_one(),
        }
        Ok(true)
    }
    const fn drop_one(&mut self) {
        self.counters.dropped = self.counters.dropped.wrapping_add(1);
    }
    fn message(&mut self, h: Header, body: &[u8]) {
        let begin = |to| Series {
            to,
            id: h.id,
            more: h.more,
            left: h.more,
            len: 0,
        };
        let old = self.series.take();
        match (h.kind, old) {
            (Kind::More, Some(mut s)) if s.id == h.id && s.more == h.more => {
                // A series without parts left is never stored.
                s.left -= 1;
                self.part(s, body);
            }
            (Kind::More | Kind::Request, old) => {
                self.abort(old);
                self.drop_one();
            }
            (Kind::Event, old) => {
                self.abort(old);
                self.part(begin(To::Event), body);
            }
            (Kind::Reply, old) => {
                self.abort(old);
                if self.waiting != Some((h.id, h.sequence)) {
                    self.counters.stale = self.counters.stale.wrapping_add(1);
                    self.part(begin(To::Skip), body);
                } else if let Some((code, body)) = body.split_first_chunk() {
                    self.code = u32::from_le_bytes(*code);
                    self.part(begin(To::Reply), body);
                } else {
                    self.finish(Err(Fault::Reply.into()));
                }
            }
        }
    }
    // The end of a series is missing.
    fn abort(&mut self, series: Option<Series>) {
        match series.map(|s| s.to) {
            Some(To::Reply) => self.finish(Err(Fault::Reply.into())),
            Some(To::Event) => self.drop_one(),
            Some(To::Skip) | None => (),
        }
    }
    fn finish(&mut self, r: Result<usize>) {
        self.waiting = None;
        self.result = Some(r);
    }
    fn part(&mut self, mut s: Series, body: &[u8]) {
        let buf = match s.to {
            To::Reply => &mut *self.buf.reply,
            _ => &mut *self.buf.event,
        };
        let to = buf.get_mut(s.len..).and_then(|b| b.get_mut(..body.len()));
        match (s.to, to) {
            (To::Skip, _) => (),
            (_, Some(to)) => {
                to.copy_from_slice(body);
                s.len += body.len();
            }
            (To::Reply, None) => {
                self.finish(Err(Fault::Long.into()));
                s.to = To::Skip;
            }
            (To::Event, None) => {
                self.drop_one();
                s.to = To::Skip;
            }
        }
        if s.left > 0 {
            self.series = Some(s);
            return;
        }
        match s.to {
            To::Skip => (),
            To::Reply => self.finish(match self.code {
                0 => Ok(s.len),
                code => Err(Fault::Refused(code).into()),
            }),
            To::Event => match Event::parse(s.id, &self.buf.event[..s.len]) {
                Some(event) => (self.on)(event),
                None => self.drop_one(),
            },
        }
    }
    /// Make this any state that messages can lead to: all that
    /// [`Self::is_valid`] allows.
    #[cfg(kani)]
    pub(crate) fn any_state(&mut self) {
        self.waiting = kani::any();
        self.code = kani::any();
        self.result = match kani::any() {
            0u8 => None,
            1 => Some(Ok(kani::any())),
            _ => Some(Err(Fault::Reply.into())),
        };
        self.series = kani::any::<bool>().then(|| Series {
            to: match kani::any() {
                0u8 => To::Reply,
                1 => To::Event,
                _ => To::Skip,
            },
            id: kani::any(),
            more: kani::any(),
            left: kani::any(),
            len: kani::any(),
        });
        kani::assume(self.is_valid());
    }
    /// What holds after each message: a series has parts left, and all
    /// lengths are of bytes that were written to a buffer.
    #[cfg(kani)]
    pub(crate) fn is_valid(&self) -> bool {
        let reply = self.buf.reply.len();
        let series = self.series.is_none_or(|s| {
            s.left > 0
                && match s.to {
                    To::Reply => s.len <= reply,
                    To::Event => s.len <= self.buf.event.len(),
                    To::Skip => true,
                }
        });
        series && !matches!(self.result, Some(Ok(n)) if n > reply)
    }
    // Handle what is there. The limit keeps a busy sender from holding this
    // machine in one look.
    fn drain(&mut self) -> Result<()> {
        for _ in 0..64 {
            if self.result.is_some() || !self.poll()? {
                break;
            }
        }
        Ok(())
    }
    // Send the parts that are left of a request.
    async fn push<S: Sleep + Diag>(&mut self, hal: &S) -> Result<()> {
        let room = self.timeouts.room;
        while let Some(o) = self.outgoing {
            let mut message = [0; MESSAGE];
            let request = self.buf.request.get(..o.len).unwrap_or_default();
            let whole = (o.id, o.sequence);
            let Some(n) = rpc::part(&mut message, whole, request, o.next) else {
                self.outgoing = None;
                break;
            };
            let last = rpc::parts(o.len) == Some(o.next);
            let look = || match self.tx.send(&message[..n], last) {
                Ok(true) => Some(Ok(())),
                // The resource manager may wait for room in the other queue.
                Ok(false) => self.drain().err().map(Err),
                Err(e) => Some(Err(e)),
            };
            wait::until(hal, Wait::Room, room, look).await??;
            self.outgoing = (!last).then_some(Outgoing {
                next: o.next + 1,
                ..o
            });
        }
        Ok(())
    }
    // One call. The reply is in its buffer.
    //
    // When the future is dropped between two parts, the next call sends the
    // rest first, so the resource manager never sees half of a request. The
    // reply that nobody waits for is dropped.
    async fn exchange<S: Sleep + Diag>(
        &mut self,
        hal: &S,
        id: u32,
        write: impl FnOnce(&mut Writer<'_>),
    ) -> Result<&[u8]> {
        self.waiting = None;
        self.result = None;
        if let Some(s) = self.series.as_mut().filter(|s| s.to == To::Reply) {
            s.to = To::Skip;
        }
        self.push(hal).await?;
        let mut w = Writer::new(self.buf.request);
        write(&mut w);
        let len = w.finish().ok_or(Invalid::Request)?;
        rpc::parts(len).ok_or(Invalid::Request)?;
        let sequence = self.sequence;
        self.sequence = sequence.wrapping_add(1);
        self.outgoing = Some(Outgoing {
            id,
            sequence,
            len,
            next: 0,
        });
        self.waiting = Some((id, sequence));
        self.push(hal).await?;
        let bound = self.timeouts.reply;
        let look = || match self.drain() {
            Ok(()) => self.result.take(),
            Err(e) => Some(Err(e)),
        };
        let r = wait::until(hal, Wait::Reply, bound, look).await;
        self.waiting = None;
        let len = r??;
        Ok(&self.buf.reply[..len])
    }
    async fn ask<S: Sleep + Diag>(
        &mut self,
        hal: &S,
        id: u32,
        write: impl FnOnce(&mut Writer<'_>),
    ) -> Result<&[u8]> {
        self.running()?;
        self.exchange(hal, id, write).await
    }
    // A call whose reply is one number.
    async fn number<S: Sleep + Diag>(
        &mut self,
        hal: &S,
        id: u32,
        write: impl FnOnce(&mut Writer<'_>),
    ) -> Result<u32> {
        let r = self.ask(hal, id, write).await?;
        Ok(mem::handle(r).ok_or(Fault::Reply)?)
    }

    /// Give memory to other machines and return its handle. `clear` wipes
    /// it first. The receivers learn of it from [`Rm::notify`].
    ///
    /// After [`Error::Timeout`], [`Error::Gone`] or a dropped future the
    /// memory may be given away without a handle, so do not use it again.
    // linux: gh_rm_mem_share_lend_helper().
    pub async fn give<S: Sleep + Diag>(
        &mut self,
        hal: &S,
        how: Transfer,
        parcel: &Parcel<'_>,
        clear: bool,
    ) -> Result<u32> {
        if !parcel.valid(how) {
            return Err(Invalid::Parcel.into());
        }
        let handle = self
            .number(hal, how.call(), |w| parcel.give(w, clear))
            .await?;
        let mut rest = parcel.ranges.get(MAX_RANGES..).unwrap_or_default();
        while !rest.is_empty() {
            let (now, later) = rest.split_at(rest.len().min(MAX_RANGES));
            let write = |w: &mut Writer<'_>| mem::append(w, handle, now, later.is_empty());
            if let Err(e) = self.ask(hal, mem::APPEND, write).await.map(|_| ()) {
                return match self.reclaim(hal, handle, false).await {
                    Ok(()) => Err(e),
                    Err(Error::Gone) => Err(Error::Gone),
                    Err(_) => Err(Fault::Lost(handle).into()),
                };
            }
            rest = later;
        }
        Ok(handle)
    }
    /// Take memory back after all receivers have released it.
    pub async fn reclaim<S: Sleep + Diag>(
        &mut self,
        hal: &S,
        handle: u32,
        clear: bool,
    ) -> Result<()> {
        let write = |w: &mut Writer<'_>| mem::end(w, handle, clear);
        self.ask(hal, mem::RECLAIM, write).await.map(|_| ())
    }
    /// Map memory of another machine. Fills `ranges` with the places where
    /// it is and returns how many there are. That is zero when `accept`
    /// already names them.
    // linux: gh_rm_mem_accept().
    pub async fn accept<S: Sleep + Diag>(
        &mut self,
        hal: &S,
        accept: &Accept<'_>,
        ranges: &mut [Range],
    ) -> Result<usize> {
        if accept.ranges.len() > MAX_RANGES {
            return Err(Invalid::Parcel.into());
        }
        let several = accept.piecemeal();
        let mut n = 0;
        let mut begun = false;
        let r = loop {
            let write = |w: &mut Writer<'_>| accept.write(w, !several);
            let reply = match self.ask(hal, mem::ACCEPT, write).await {
                Ok(r) => r,
                Err(e) => break Err(e),
            };
            begun = true;
            if !accept.ranges.is_empty() {
                break match reply {
                    [] => Ok(0),
                    _ => Err(Fault::Reply.into()),
                };
            }
            let Some(part) = Accepted::parse(reply) else {
                break Err(Fault::Reply.into());
            };
            let mut room = true;
            let before = n;
            for range in part.ranges() {
                match ranges.get_mut(n) {
                    Some(to) => {
                        *to = range;
                        n += 1;
                    }
                    None => room = false,
                }
            }
            if !room {
                break Err(Invalid::Ranges(ranges.len()).into());
            }
            if part.more && n == before {
                // Would never end.
                break Err(Fault::Reply.into());
            }
            if part.more && several {
                continue;
            }
            if !several {
                break Ok(n);
            }
            let write = |w: &mut Writer<'_>| accept.write(w, true);
            break self.ask(hal, mem::ACCEPT, write).await.map(|_| n);
        };
        if let (Err(e), true) = (&r, begun)
            && *e != Error::Gone
        {
            self.release(hal, accept.handle, false).await?;
        }
        r
    }
    /// Unmap memory of another machine.
    pub async fn release<S: Sleep + Diag>(
        &mut self,
        hal: &S,
        handle: u32,
        clear: bool,
    ) -> Result<()> {
        let write = |w: &mut Writer<'_>| mem::end(w, handle, clear);
        self.ask(hal, mem::RELEASE, write).await.map(|_| ())
    }
    /// Tell the other machines about memory.
    pub async fn notify<S: Sleep + Diag>(
        &mut self,
        hal: &S,
        handle: u32,
        tell: mem::Tell<'_>,
        tag: u32,
    ) -> Result<()> {
        let write = |w: &mut Writer<'_>| mem::notify(w, handle, tell, tag);
        self.ask(hal, mem::NOTIFY, write).await.map(|_| ())
    }
    /// Find the handle of memory that the secure world gave away. At most
    /// 512 ranges.
    // linux: gh_rm_mem_qcom_lookup_sgl().
    pub async fn lookup<S: Sleep + Diag>(&mut self, hal: &S, parcel: &Parcel<'_>) -> Result<u32> {
        if !parcel.valid(Transfer::Lend) || parcel.ranges.len() > MAX_RANGES {
            return Err(Invalid::Parcel.into());
        }
        self.number(hal, mem::LOOKUP, |w| parcel.lookup(w)).await
    }

    /// Let another machine use an interrupt. Returns its handle.
    pub async fn lend_irq<S: Sleep + Diag>(
        &mut self,
        hal: &S,
        to: Vmid,
        virq: u32,
        label: u32,
    ) -> Result<u32> {
        let write = |w: &mut Writer<'_>| irq::lend(w, to, virq, label);
        self.number(hal, irq::LEND, write).await
    }
    /// Use an interrupt of another machine, with this number or a new one.
    pub async fn accept_irq<S: Sleep + Diag>(
        &mut self,
        hal: &S,
        handle: u32,
        virq: Option<u32>,
    ) -> Result<u32> {
        let write = |w: &mut Writer<'_>| irq::accept(w, handle, virq);
        match virq {
            Some(virq) => self.ask(hal, irq::ACCEPT, write).await.map(|_| virq),
            None => self.number(hal, irq::ACCEPT, write).await,
        }
    }
    /// Give an interrupt of another machine back.
    pub async fn release_irq<S: Sleep + Diag>(&mut self, hal: &S, handle: u32) -> Result<()> {
        self.word(hal, irq::RELEASE, handle).await
    }
    /// Take an interrupt back after its release.
    pub async fn reclaim_irq<S: Sleep + Diag>(&mut self, hal: &S, handle: u32) -> Result<()> {
        self.word(hal, irq::RECLAIM, handle).await
    }
    /// Tell the other machines about an interrupt.
    pub async fn notify_irq<S: Sleep + Diag>(
        &mut self,
        hal: &S,
        handle: u32,
        tell: irq::Tell<'_>,
    ) -> Result<()> {
        let write = |w: &mut Writer<'_>| irq::notify(w, handle, tell);
        self.ask(hal, irq::NOTIFY, write).await.map(|_| ())
    }
    async fn word<S: Sleep + Diag>(&mut self, hal: &S, id: u32, v: u32) -> Result<()> {
        let write = |w: &mut Writer<'_>| _ = w.word(v);
        self.ask(hal, id, write).await.map(|_| ())
    }

    /// State of a machine.
    pub async fn status<S: Sleep + Diag>(&mut self, hal: &S, vmid: Vmid) -> Result<Status> {
        let r = self.ask(hal, vm::GET_STATE, |w| vm::only(w, vmid)).await?;
        Ok(Status::parse(r).ok_or(Fault::Reply)?)
    }
    /// Doorbells, queues and other objects between a machine and this one.
    pub async fn resources<S: Sleep + Diag>(
        &mut self,
        hal: &S,
        vmid: Vmid,
    ) -> Result<Resources<'_>> {
        let write = |w: &mut Writer<'_>| vm::only(w, vmid);
        let r = self.ask(hal, vm::GET_RESOURCES, write).await?;
        Ok(Resources::parse(r).ok_or(Fault::Reply)?)
    }
    /// Set the state of this machine that others can read.
    pub async fn set_status<S: Sleep + Diag>(
        &mut self,
        hal: &S,
        system: u8,
        application: u16,
    ) -> Result<()> {
        // The first byte is for the resource manager itself and stays.
        // linux: gh_rm_vm_set_os_status().
        let vmid = self.vmid;
        let r = self.ask(hal, vm::GET_STATE, |w| vm::only(w, vmid)).await?;
        let [stage, ..] = *r else {
            return Err(Fault::Reply.into());
        };
        let write = |w: &mut Writer<'_>| _ = w.bytes(&[stage, system]).half(application);
        self.ask(hal, vm::SET_STATUS, write).await.map(|_| ())
    }
    /// Reserve a machine. Zero lets the resource manager choose. Returns
    /// its number.
    pub async fn allocate<S: Sleep + Diag>(&mut self, hal: &S, vmid: Vmid) -> Result<Vmid> {
        let r = self.ask(hal, vm::ALLOCATE, |w| vm::only(w, vmid)).await?;
        match r {
            [] => Ok(vmid),
            r => Ok(mem::handle(r).ok_or(Fault::Reply)? as u16),
        }
    }
    /// Say where the image of a machine is.
    pub async fn configure<S: Sleep + Diag>(
        &mut self,
        hal: &S,
        vmid: Vmid,
        image: &Image,
    ) -> Result<()> {
        let write = |w: &mut Writer<'_>| vm::config_image(w, vmid, image);
        self.ask(hal, vm::CONFIG_IMAGE, write).await.map(|_| ())
    }
    /// Check the image, for the peripheral id of the secure world.
    pub async fn authenticate<S: Sleep + Diag>(
        &mut self,
        hal: &S,
        vmid: Vmid,
        peripheral: u32,
    ) -> Result<()> {
        let write = |w: &mut Writer<'_>| vm::auth_image(w, vmid, peripheral);
        self.ask(hal, vm::AUTH_IMAGE, write).await.map(|_| ())
    }
    /// [`vm::INIT`], [`vm::START`], [`vm::RESET`] or [`vm::DEALLOCATE`] a
    /// machine. An event tells when a start or a reset is done.
    pub async fn control<S: Sleep + Diag>(&mut self, hal: &S, call: u32, vmid: Vmid) -> Result<()> {
        if !matches!(call, vm::INIT | vm::START | vm::RESET | vm::DEALLOCATE) {
            return Err(Invalid::Request.into());
        }
        self.ask(hal, call, |w| vm::only(w, vmid)).await.map(|_| ())
    }
    /// Stop a machine. `force` does not ask it.
    pub async fn halt<S: Sleep + Diag>(
        &mut self,
        hal: &S,
        vmid: Vmid,
        why: StopReason,
        force: bool,
    ) -> Result<()> {
        let write = |w: &mut Writer<'_>| vm::stop(w, vmid, why, force);
        self.ask(hal, vm::STOP, write).await.map(|_| ())
    }
}
