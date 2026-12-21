//! One APR audio channel. linux: q6core_is_adsp_ready,
//! q6core_get_service_version, q6afe_callback and q6asm_callback.
use crate::{
    Config, Error, Fault, Firmware, Invalid, Notice, Result, Ticket, Wait,
    error::{BUSY, PEER, SPACE, STATE, envelope, header, payload, request, status, transport},
    protocol::{Disposition, classify},
};
use core::ops::Range;
use hw::{Bound, Diag, Ring, Sleep, lifecycle, wait::Paced};
use ipc::Packet;
use q6::{Command, Reply, avcs::Query};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Transport storage reserved.
    Attached,
    /// Discovering firmware services.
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
    firmware: Firmware,
    pending: Option<Ticket>,
    scratch: &'a mut [u8],
    events: &'a mut [Option<Notice>],
    queue: Ring,
}
impl<'a> Controller<'a> {
    /// Attach without touching the DSP. Size `scratch` for the largest
    /// complete APR message, including its header. The full AVCS service
    /// list takes 340 bytes. Keep the same controller across restarts.
    pub fn new(
        config: Config,
        scratch: &'a mut [u8],
        events: &'a mut [Option<Notice>],
    ) -> Result<Self> {
        let size = u32::try_from(events.len()).map_err(|_| SPACE)?;
        if size < 2 || scratch.len() < apr::HEADER + 8 || config.batch == 0 {
            return Err(SPACE);
        }
        if config.ready_state == Some(0) {
            return Err(STATE);
        }
        events.fill(None);
        Ok(Self {
            state: State::Attached,
            boot: ipc::Binding::new(),
            config,
            generation: 1,
            next: 1,
            owned: 0,
            firmware: Firmware::default(),
            pending: None,
            scratch,
            events,
            queue: Ring::new(size),
        })
    }
    /// Lease one complete APR channel.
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
    /// Firmware APIs, populated by start.
    pub const fn firmware(&self) -> Firmware {
        self.firmware
    }
    /// Current resource generation.
    pub const fn generation(&self) -> u64 {
        self.generation
    }
    /// Count of outstanding typed resource leases.
    pub const fn owned(&self) -> u32 {
        self.owned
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
        if self.pending.is_some() || self.owned != 0 {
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
        self.firmware = Firmware::default();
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
            .encode(&mut self.scratch[apr::HEADER..])
            .map_err(request)?;
        let hdr = apr::Header::adsp(
            encoded.service.id(),
            encoded.source,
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
        let packet = apr::Packet::parse(bytes).map_err(envelope)?;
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
    /// Program the global codec register and SlimBus enumeration profile.
    /// The packet limit includes the APR header. Use the smaller of the
    /// local and remote GLINK intent capacities. All fields are validated
    /// before publication. Repeat after a DSP restart, before enabling
    /// hardware detection. A service failure may leave a partial profile.
    ///
    /// linux: q6afe.c, afe_set_config and afe_send_codec_reg_config.
    pub async fn slim_codec<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        profile: q6::afe::slimbus::Profile<'_>,
        packet_limit: usize,
    ) -> Result<()> {
        self.running()?;
        let capacity = packet_limit
            .min(self.controller.scratch.len())
            .min(usize::from(u16::MAX))
            .checked_sub(apr::HEADER)
            .ok_or(SPACE)?;
        let commands = profile
            .commands(self.config().layout, capacity)
            .map_err(request)?;
        for command in commands.clone() {
            self.validate(&command)?;
        }
        for command in commands {
            self.command(h, &command).await?;
        }
        Ok(())
    }
    /// Check this lease before using a channel-only DMA or status
    /// operation. A transport generation change revokes the controller
    /// even when the replacement has identical APR routes.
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
    pub(crate) fn resource<T, H: Diag + ?Sized>(&mut self, h: &H, r: q6::Result<T>) -> Result<T> {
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
        self.exchange(h, cmd, false).await
    }
    async fn exchange<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        cmd: &impl Command,
        probe: bool,
    ) -> Result<&[u8]> {
        let (ticket, len) = self.prepare(cmd)?;
        let t = self.controller.config.timeouts;
        let mut send = Paced::start(h, Wait::Space, if probe { t.state } else { t.send });
        loop {
            if self.send(h, ticket, len, true)? {
                break send.ready(());
            }
            send.not_yet(ticket.header.opcode).await?;
        }
        let (what, bound) = if probe {
            (Wait::Reply, t.state)
        } else if matches!(ticket.reply, Reply::Event(_)) {
            (Wait::Rendered, t.render)
        } else {
            (Wait::Reply, t.reply)
        };
        let range = Published {
            ctrl: self.controller,
            h,
        }
        .wait(self.port, what, bound, probe)
        .await?;
        Ok(&self.controller.scratch[range])
    }
    pub(crate) async fn await_state<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        ready: Option<u32>,
    ) -> Result<()> {
        let config = self.config();
        let mut wait = Paced::start(h, Wait::Ready, config.timeouts.ready);
        loop {
            let state = match self.exchange(h, &Query::State, true).await {
                Ok(bytes) => {
                    let b = bytes
                        .first_chunk::<4>()
                        .ok_or(Error::Device(Fault::Length))?;
                    u32::from_le_bytes(*b)
                }
                Err(Error::Timeout { .. } | Error::Device(Fault::Status(10 | 12))) => 0,
                Err(e) => return Err(e),
            };
            if ready.map_or(state != 0, |expected| expected == state) {
                return wait.ready(Ok(()));
            }
            wait.not_yet(state).await?;
        }
    }
    async fn discover<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<Firmware> {
        self.await_state(h, self.config().ready_state).await?;
        let fallback = self.config().legacy_fallback;
        match self.exchange(h, &Query::Version, false).await {
            Ok(bytes) => Firmware::parse(bytes),
            Err(Error::Device(Fault::Status(3))) if fallback => Ok(Firmware::default()),
            Err(e) => Err(e),
        }
    }
    /// Wait for AVCS readiness and discover service APIs. Readiness
    /// queries are idempotent and use a new token on each attempt.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<Firmware> {
        if !matches!(self.controller.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        lifecycle::enter(h, &mut self.controller.state, State::Starting);
        match self.discover(h).await {
            Ok(fw) => {
                self.controller.firmware = fw;
                lifecycle::enter(h, &mut self.controller.state, State::Running);
                Ok(fw)
            }
            Err(e) => {
                self.fail(h);
                Err(e)
            }
        }
    }
    /// Retrieve a single named parameter. The caller must consume the
    /// returned bytes before reusing the channel.
    pub async fn get<H: Sleep + Diag + ?Sized>(&mut self, h: &H, get: q6::Get) -> Result<&[u8]> {
        let data = self.command(h, &get).await?;
        get.response(data).map_err(payload)?.map_err(status)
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
        probe: bool,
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
                if probe {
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
        header: apr::Header::adsp(apr::service::CORE, 0, 0, token, 7),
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
