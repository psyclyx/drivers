//! One GPR audio channel. linux: spf_core_is_apm_ready,
//! spf_core_apm_close_all, prm_gpr_send_pkt and q6apm_send_cmd_sync.
use crate::{
    Config, Error, Fault, Invalid, Notice, Result, Ticket, Wait,
    error::{BUSY, PEER, SPACE, STATE, envelope, header, payload, request, status, transport},
    protocol::{Disposition, classify},
};
use audioreach::{Command, Reply, apm, prm};
use core::ops::Range;
use hw::{Bound, Diag, Ring, Sleep, lifecycle, wait::Paced};
use ipc::Packet;
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Transport storage reserved.
    Attached,
    /// Waiting for the process manager.
    Starting,
    /// Accepting audio commands.
    Running,
    /// No typed resources left.
    Stopped,
    /// Remote ownership uncertain until subsystem reset.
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
/// Per-channel state across transport leases. The event ring leaves one
/// empty slot. Allow space for all outstanding data completions plus
/// asynchronous notices generated during a command.
pub struct Controller<'a> {
    boot: ipc::Binding,
    state: State,
    config: Config,
    generation: u64,
    next: u32,
    owned: u32,
    votes: u32,
    pending: Option<Ticket>,
    scratch: &'a mut [u8],
    events: &'a mut [Option<Notice>],
    queue: Ring,
}
impl<'a> Controller<'a> {
    /// Attach without touching the DSP. Size `scratch` for the largest
    /// complete GPR message, including its header. The largest
    /// command is the open of a graph. Keep the same controller across restarts.
    pub fn new(
        config: Config,
        scratch: &'a mut [u8],
        events: &'a mut [Option<Notice>],
    ) -> Result<Self> {
        let size = u32::try_from(events.len()).map_err(|_| SPACE)?;
        if size < 2 || scratch.len() < gpr::HEADER + 8 || config.batch == 0 {
            return Err(SPACE);
        }
        events.fill(None);
        Ok(Self {
            state: State::Attached,
            boot: ipc::Binding::new(),
            config,
            generation: 1,
            next: 1,
            owned: 0,
            votes: 0,
            pending: None,
            scratch,
            events,
            queue: Ring::new(size),
        })
    }
    /// Lease one complete GPR channel.
    pub fn bind<'b, P: Packet + ?Sized>(&'b mut self, port: &'b mut P) -> Client<'b, 'a, P> {
        Client {
            controller: self,
            port,
        }
    }
    /// Channel state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Channel configuration.
    pub const fn config(&self) -> Config {
        self.config
    }
    /// Current resource generation.
    pub const fn generation(&self) -> u64 {
        self.generation
    }
    /// Open graphs and mapped regions.
    pub const fn owned(&self) -> u32 {
        self.owned
    }
    /// Clock, core and sleep votes that the DSP holds for this host.
    pub const fn votes(&self) -> u32 {
        self.votes
    }
    /// Number of notices ready for dispatch.
    pub const fn queued(&self) -> u32 {
        self.queue.len()
    }
    /// Pop one queued notice without reading from the transport.
    pub fn pop(&mut self) -> Option<Notice> {
        let i = self.queue.pop()?.0 as usize;
        self.events[i].take()
    }
    /// Pending split-phase command that can still be completed.
    pub const fn pending(&self) -> Option<Ticket> {
        if matches!(self.state, State::Failed) {
            return None;
        }
        self.pending
    }
    /// Published control command left without a definitive response at
    /// failure or cancellation. A transport error may have occurred
    /// during send. This ticket cannot be completed or replayed.
    pub const fn interrupted(&self) -> Option<Ticket> {
        if !matches!(self.state, State::Failed) {
            return None;
        }
        self.pending
    }
    /// Stop after all typed resources and extension commands have been
    /// released. The transport and DSP remain under caller control.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::Running {
            return Err(STATE);
        }
        if self.pending.is_some() || self.owned != 0 || self.votes != 0 {
            return Err(BUSY);
        }
        lifecycle::enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Invalidate the old generation. Call only after the DSP has been
    /// reset, old DMA is impossible and stale transport data is discarded.
    pub fn after_reset<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.generation = self
            .generation
            .checked_add(1)
            .ok_or(Error::Invalid(Invalid::Epoch))?;
        self.boot.reset();
        self.owned = 0;
        self.pending = None;
        self.votes = 0;
        self.queue.reset();
        self.events.fill(None);
        self.scratch.fill(0);
        lifecycle::enter(h, &mut self.state, State::Attached);
        Ok(())
    }
    /// Block access on service withdrawal or remote shutdown. Outstanding
    /// DMA remains pinned. Inspect [Self::interrupted] and queued notices
    /// only for diagnosis. After a confirmed reset and draining the old
    /// transport call [Self::after_reset] before reclaiming any memory.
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
    fn prepare(&mut self, cmd: &impl Command) -> Result<(Ticket, usize)> {
        let encoded = cmd
            .encode(&mut self.scratch[gpr::HEADER..])
            .map_err(request)?;
        let hdr = gpr::Header::adsp(
            source(encoded.destination),
            encoded.destination,
            self.next,
            encoded.opcode,
        );
        let len = hdr.write(self.scratch, encoded.len).map_err(header)?;
        let ticket = Ticket {
            generation: self.generation,
            header: hdr,
            reply: encoded.reply,
        };
        Ok((ticket, len))
    }
    fn sent(&mut self) {
        self.next = self.next.wrapping_add(1).max(1);
    }
    fn receive<P: Packet + ?Sized>(&mut self, port: &mut P) -> Result<Step> {
        if self.queue.is_full() {
            return Ok(Step::Full);
        }
        let Some(n) = port.try_recv(self.scratch).map_err(transport)? else {
            return Ok(Step::Empty);
        };
        let bytes = self.scratch.get(..n).ok_or(Error::Device(Fault::Length))?;
        let packet = gpr::Packet::parse(bytes).map_err(envelope)?;
        match classify(&packet, self.pending)? {
            Disposition::Skip | Disposition::Accepted => {}
            Disposition::Notify(payload) => {
                let i = self.queue.push().ok_or(SPACE)?.0 as usize;
                self.events[i] = Some(Notice {
                    generation: self.generation,
                    header: packet.header,
                    payload,
                });
            }
            Disposition::Complete => {
                let t = self.pending.take().ok_or(STATE)?;
                let offset = if t.reply == Reply::Basic {
                    n
                } else {
                    n - packet.payload.len()
                };
                return Ok(Step::Ready(offset..n));
            }
            Disposition::Reject(code) => {
                self.pending = None;
                return Err(status(code));
            }
        }
        Ok(Step::More)
    }
}
enum Step {
    Empty,
    Full,
    More,
    Ready(Range<usize>),
}
/// A temporary binding between the channel controller and its packet
/// endpoint. Dropping this binding performs no I/O.
pub struct Client<'a, 'b, P: ?Sized> {
    controller: &'a mut Controller<'b>,
    port: &'a mut P,
}
impl<P: Packet + ?Sized> Client<'_, '_, P> {
    /// Controller observations while the channel is leased.
    pub const fn channel(&self) -> &Controller<'_> {
        self.controller
    }
    /// Channel configuration.
    pub const fn config(&self) -> Config {
        self.controller.config
    }
    /// Check this lease before using a channel-only DMA or status
    /// operation. A transport generation change revokes the controller
    /// even when the replacement has identical ports.
    pub fn checked<H: Diag + ?Sized>(&mut self, h: &H) -> Result<&Controller<'_>> {
        self.running()?;
        self.controller.verify(h, self.port.generation())?;
        Ok(self.controller)
    }
    /// Current reset generation.
    pub const fn generation(&self) -> u64 {
        self.controller.generation
    }
    /// Remove an already queued notice, including during split-phase control.
    pub fn pop(&mut self) -> Option<Notice> {
        if !self.controller.boot.accepts(self.port.generation()) {
            return None;
        }
        self.controller.pop()
    }
    pub(crate) fn running(&self) -> Result<()> {
        if self.controller.state == State::Running {
            Ok(())
        } else {
            Err(STATE)
        }
    }
    pub(crate) fn belongs(&self, generation: u64) -> Result<()> {
        if generation != self.generation() {
            return Err(PEER);
        }
        self.running()
    }
    pub(crate) fn available(&self) -> Result<()> {
        self.running()?;
        if self.controller.owned == u32::MAX {
            return Err(BUSY);
        }
        Ok(())
    }
    pub(crate) fn claim(&mut self) -> u64 {
        self.controller.owned += 1;
        self.generation()
    }
    pub(crate) fn release(&mut self) -> Result<()> {
        self.controller.owned = self.controller.owned.checked_sub(1).ok_or(PEER)?;
        Ok(())
    }
    pub(crate) fn fail<H: Diag + ?Sized>(&mut self, h: &H) {
        self.controller.lost(h);
    }
    pub(crate) fn validate(&mut self, cmd: &impl Command) -> Result<Ticket> {
        self.running()?;
        self.prepare(cmd).map(|(ticket, _)| ticket)
    }
    pub(crate) fn resource<T, H: Diag + ?Sized>(
        &mut self,
        h: &H,
        r: audioreach::Result<T>,
    ) -> Result<T> {
        r.map_err(|e| {
            self.fail(h);
            payload(e)
        })
    }
    fn prepare(&mut self, cmd: &impl Command) -> Result<(Ticket, usize)> {
        if self.controller.pending.is_some() {
            return Err(BUSY);
        }
        if self.controller.queue.is_full() {
            return Err(Error::Invalid(Invalid::Full));
        }
        self.controller.prepare(cmd)
    }
    fn send<H: Diag + ?Sized>(
        &mut self,
        h: &H,
        ticket: Ticket,
        len: usize,
        control: bool,
    ) -> Result<bool> {
        self.controller.verify(h, self.port.generation())?;
        match self.port.try_send(&self.controller.scratch[..len]) {
            Ok(false) => Ok(false),
            Ok(true) => {
                self.controller.sent();
                if control {
                    self.controller.pending = Some(ticket);
                }
                Ok(true)
            }
            Err(e) => {
                self.controller.sent();
                if control {
                    self.controller.pending = Some(ticket);
                }
                self.fail(h);
                Err(transport(e))
            }
        }
    }
    /// Publish a split-phase command. None means backpressure and no
    /// publication. Once accepted, poll with [`Self::try_finish`].
    /// The caller owns the deadline for split-phase commands.
    pub fn try_submit<H: Diag + ?Sized>(
        &mut self,
        h: &H,
        cmd: &impl Command,
    ) -> Result<Option<Ticket>> {
        self.checked(h)?;
        let (ticket, len) = self.prepare(cmd)?;
        Ok(self.send(h, ticket, len, true)?.then_some(ticket))
    }
    pub(crate) fn try_data<H: Diag + ?Sized>(
        &mut self,
        h: &H,
        cmd: &impl Command,
    ) -> Result<Option<Ticket>> {
        self.checked(h)?;
        if self.controller.queue.is_full() {
            return Ok(None);
        }
        let (ticket, len) = self.controller.prepare(cmd)?;
        Ok(self.send(h, ticket, len, false)?.then_some(ticket))
    }
    /// Consume at most one datagram. None means still pending. If the
    /// queue is full, pop and dispatch notices before polling again.
    /// A basic success returns an empty payload. Service-specific status
    /// words are part of the returned payload and must be checked.
    pub fn try_finish<H: Diag + ?Sized>(&mut self, h: &H, ticket: Ticket) -> Result<Option<&[u8]>> {
        self.checked(h)?;
        if self.controller.pending != Some(ticket) {
            return Err(Error::Invalid(Invalid::Ticket));
        }
        match self.controller.receive(self.port) {
            Ok(Step::Empty | Step::More) => Ok(None),
            Ok(Step::Full) => Err(Error::Invalid(Invalid::Full)),
            Ok(Step::Ready(range)) => Ok(Some(&self.controller.scratch[range])),
            Err(e) => {
                if self.controller.pending.is_some() {
                    self.fail(h);
                }
                Err(e)
            }
        }
    }
    /// Poll one notice with no command in progress. This reads at most
    /// one datagram and returns None for an empty queue or skipped packet.
    pub fn receive<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Option<Notice>> {
        self.checked(h)?;
        if let Some(notice) = self.pop() {
            return Ok(Some(notice));
        }
        if self.controller.pending.is_some() {
            return Err(BUSY);
        }
        if let Err(e) = self.controller.receive(self.port) {
            self.fail(h);
            return Err(e);
        }
        Ok(self.pop())
    }
    /// Exchange one command without retransmitting after publication.
    /// The reply borrows the packet workspace until the next operation.
    /// Service-specific payloads include their own status words. A
    /// cancelled or timed-out published command requires subsystem reset.
    pub async fn command<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        cmd: &impl Command,
    ) -> Result<&[u8]> {
        self.running()?;
        self.exchange(h, cmd, Budget::Reply).await
    }
    async fn exchange<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        cmd: &impl Command,
        budget: Budget,
    ) -> Result<&[u8]> {
        let (ticket, len) = self.prepare(cmd)?;
        let t = self.controller.config.timeouts;
        let (what, bound, forget) = match budget {
            Budget::Reply => (Wait::Reply, t.reply, false),
            Budget::Probe => (Wait::Reply, t.state, true),
            Budget::Vote(forget) => (Wait::Vote, t.vote, forget),
            Budget::Render => (Wait::Rendered, t.render, false),
        };
        let mut send = Paced::start(h, Wait::Space, t.send);
        loop {
            if self.send(h, ticket, len, true)? {
                break send.ready(());
            }
            send.not_yet(ticket.header.opcode).await?;
        }
        let range = Published {
            ctrl: self.controller,
            h,
        }
        .wait(self.port, what, bound, forget)
        .await?;
        Ok(&self.controller.scratch[range])
    }
    /// Wait for the process manager. Queries are idempotent and use a new
    /// token on each attempt.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !matches!(self.controller.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        lifecycle::enter(h, &mut self.controller.state, State::Starting);
        match self.await_ready(h).await {
            Ok(()) => {
                lifecycle::enter(h, &mut self.controller.state, State::Running);
                Ok(())
            }
            Err(e) => {
                self.fail(h);
                Err(e)
            }
        }
    }
    async fn await_ready<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Ready, self.config().timeouts.ready);
        loop {
            let ready = match self.exchange(h, &apm::State, Budget::Probe).await {
                Ok(bytes) => apm::State::parse(bytes).map_err(payload)?,
                // The framework answers nothing or an error while it loads.
                Err(Error::Timeout { .. } | Error::Device(Fault::Status(_))) => false,
                Err(e) => return Err(e),
            };
            if ready {
                return wait.ready(Ok(()));
            }
            wait.not_yet(0u8).await?;
        }
    }
    /// Close every graph on the DSP, including those of other clients of
    /// the channel. The vendor kernel does this when the user-space audio
    /// service exits. Refused while a graph or mapping of this controller
    /// is live. Votes stay.
    pub async fn close_all<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.running()?;
        if self.controller.owned != 0 {
            return Err(BUSY);
        }
        self.command(h, &apm::CloseAll).await?;
        Ok(())
    }
    /// Send end of stream to a write endpoint and wait until the DSP has
    /// rendered it. Write completions stay queued for dispatch.
    pub(crate) async fn render<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        instance: u32,
    ) -> Result<()> {
        self.running()?;
        let end = Rendered(audioreach::data::End(instance));
        let bytes = self.exchange(h, &end, Budget::Render).await?;
        match crate::protocol::word(bytes, 4) {
            Some(0) => Ok(()),
            Some(code) => Err(status(code)),
            None => Err(payload(audioreach::Error::Short)),
        }
    }
    /// Request or release one resource without accounting. Prefer
    /// [`Votes`](crate::Votes). A request that gets no answer is released
    /// again, as the vendor clock driver does, and reports the timeout.
    /// If the release is not answered either, the channel fails.
    pub(crate) async fn vote<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        vote: prm::Vote,
    ) -> Result<()> {
        self.running()?;
        match self.poll_vote(h, vote, vote.enable).await {
            Err(e @ Error::Timeout { .. })
                if vote.enable && self.controller.state == State::Running =>
            {
                let undo = prm::Vote {
                    enable: false,
                    ..vote
                };
                // The DSP may never have seen the request and reject this.
                match self.poll_vote(h, undo, false).await {
                    Ok(()) | Err(Error::Device(Fault::Status(_))) => Err(e),
                    Err(worse) => Err(worse),
                }
            }
            other => other,
        }
    }
    async fn poll_vote<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        vote: prm::Vote,
        forget: bool,
    ) -> Result<()> {
        let bytes = self.exchange(h, &vote, Budget::Vote(forget)).await?;
        let outcome = prm::Outcome::parse(bytes).map_err(payload)?;
        if outcome.status != 0 {
            return Err(status(outcome.status));
        }
        if outcome.key != vote.resource.key() {
            return Err(Error::Device(Fault::Mismatch));
        }
        Ok(())
    }
    pub(crate) fn voted(&mut self) -> u64 {
        self.controller.votes += 1;
        self.generation()
    }
    pub(crate) fn unvoted(&mut self) -> Result<()> {
        self.controller.votes = self.controller.votes.checked_sub(1).ok_or(PEER)?;
        Ok(())
    }
}
/// Host port of a request. The vendor kernel registers one service for the
/// process manager and one for the resource manager.
const fn source(destination: u32) -> u32 {
    if destination == audioreach::module::PRM {
        gpr::service::PRM
    } else {
        gpr::service::CORE
    }
}
/// Wait policy of one exchange. A forgotten request leaves the channel
/// usable after a timeout, because its token cannot match a later one.
#[derive(Clone, Copy)]
enum Budget {
    Reply,
    Probe,
    Vote(bool),
    Render,
}
struct Rendered(audioreach::data::End);
impl Command for Rendered {
    fn encode(&self, out: &mut [u8]) -> audioreach::Result<audioreach::Encoded> {
        self.0.encode(out).map(|e| audioreach::Encoded {
            reply: Reply::Specific(audioreach::data::DATA_CMD_RSP_WR_SH_MEM_EP_EOS_RENDERED),
            ..e
        })
    }
}
/// A timed-out, interrupted or cancelled request can still take
/// effect. Never permit a new command to observe ambiguous ownership.
struct Published<'a, 'b, H: Diag + ?Sized> {
    ctrl: &'a mut Controller<'b>,
    h: &'a H,
}
impl<H: Diag + ?Sized> Drop for Published<'_, '_, H> {
    fn drop(&mut self) {
        if self.ctrl.pending.is_some() {
            self.ctrl.lost(self.h);
        }
    }
}
impl<H: Sleep + Diag + ?Sized> Published<'_, '_, H> {
    async fn wait<P: Packet + ?Sized>(
        self,
        p: &mut P,
        what: Wait,
        bound: Bound,
        forget: bool,
    ) -> Result<Range<usize>> {
        let mut wait = Paced::start(self.h, what, bound);
        loop {
            for _ in 0..self.ctrl.config.batch {
                match self.ctrl.receive(p)? {
                    Step::Ready(range) => return Ok(wait.ready(range)),
                    Step::Empty => break,
                    Step::More => {}
                    Step::Full => return Err(Error::Device(Fault::Saturated)),
                }
            }
            let token = self.ctrl.pending.ok_or(STATE)?.header.token;
            if let Err(e) = wait.not_yet(token).await {
                if forget {
                    self.ctrl.pending = None;
                }
                return Err(e.into());
            }
        }
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(6)]
fn published_tokens_and_epochs() {
    let mut buf = [0; 40];
    let mut events = [None; 3];
    let mut ctrl = Controller::new(Config::LINUX, &mut buf, &mut events).unwrap();
    let token: u32 = kani::any();
    kani::assume(token != 0);
    ctrl.next = token;
    ctrl.sent();
    assert_ne!(ctrl.next, 0);
    assert_ne!(ctrl.next, token);
    let generation: u64 = kani::any();
    ctrl.generation = generation;
    ctrl.owned = kani::any();
    let ticket = Ticket {
        generation,
        header: gpr::Header::adsp(gpr::service::CORE, 1, token, 7),
        reply: Reply::Basic,
    };
    ctrl.pending = Some(ticket);
    let pinned = ctrl.owned;
    ctrl.lost(&hw::NopHal);
    assert_eq!(ctrl.owned(), pinned);
    assert_eq!(ctrl.pending(), None);
    assert_eq!(ctrl.interrupted(), Some(ticket));
    let reset = ctrl.after_reset(&hw::NopHal);
    if reset.is_ok() {
        assert_eq!(ctrl.interrupted(), None);
        assert!(ctrl.generation > generation && ctrl.owned == 0 && ctrl.pending().is_none());
    } else {
        assert_eq!(generation, u64::MAX);
        assert_eq!(ctrl.generation, generation);
    }
}
