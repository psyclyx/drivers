//! Bounded request and reply exchange. linux: aoc_alsa_hw.c
//! aoc_audio_control. The command ID and per-link counter distinguish
//! a late reply from the current transaction.
use crate::{
    Command, Error, Fault, Invalid, Result, Service, Wait,
    command::output,
    error::{LENGTH, envelope, transport},
};
use aoc_command::{HEADER, Header, Kind, Packet as Message};
use core::time::Duration;
use hw::{
    Bound, Diag, Sleep,
    time::{ms, us},
    wait::Paced,
};
use ipc::Packet;
mod sequence;
pub use sequence::Pending;
use sequence::Sequence;
/// Service lifetime of a stateful command client. The logical sequence
/// also distinguishes explicit recovery on a legacy transport.
#[derive(Clone, Copy, Eq, PartialEq)]
pub(crate) struct Owner {
    sequence: u64,
    boot: Option<u64>,
}
impl Owner {
    pub(crate) const EMPTY: Self = Self {
        sequence: 0,
        boot: None,
    };
    pub(crate) fn binding(self) -> ipc::Binding {
        let mut b = ipc::Binding::new();
        if self.sequence != 0 {
            b.bind(self.boot);
        }
        b
    }
    pub(crate) fn mapped(self, io: &(impl ipc::Cyclic + ?Sized)) -> Result<ipc::cyclic::Snapshot> {
        let snapshot = io.snapshot().map_err(transport)?;
        if self.boot.is_some_and(|g| snapshot.generation != g) {
            return Err(Error::Gone);
        }
        Ok(snapshot)
    }
}

/// Queue bounds and offload settling time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Queue space or draining stale messages.
    pub send: Bound,
    /// Ordinary response.
    pub reply: Bound,
    /// DSP mode change response.
    pub mode: Bound,
    /// Decoder gain reset delay.
    pub reset_gain: Duration,
    /// Decoder gain mute delay.
    pub mute: Duration,
}

impl Timeouts {
    /// Linux uses 500 ms for commands and 700 ms for DSP mode changes.
    /// Use the ordinary command budget for backpressure and yield between
    /// polls. linux: aoc_alsa_hw.c and aoc_alsa.h.
    pub const LINUX: Self = Self {
        send: Bound::new(ms(500), us(100)),
        reply: Bound::new(ms(500), us(100)),
        mode: Bound::new(ms(700), us(100)),
        reset_gain: ms(150),
        mute: ms(100),
    };
}
/// Caller-owned receiver for unrelated traffic on a control service.
pub type Sink<'a> = dyn FnMut(&[u8]) + Send + 'a;
/// Per-service state. Keep it across individual queue leases.
pub struct Link {
    service: Service,
    timeouts: Timeouts,
    sequence: Sequence,
    boot: ipc::Binding,
    serial: u64,
    revoked: bool,
}
impl Link {
    /// New counter namespace on a newly available service.
    pub const fn new(service: Service, timeouts: Timeouts) -> Self {
        Self {
            service,
            timeouts,
            sequence: Sequence::new(),
            boot: ipc::Binding::new(),
            serial: 1,
            revoked: false,
        }
    }
    /// Observed transport generation when the endpoint reports one.
    pub const fn generation(&self) -> Option<u64> {
        self.boot.generation()
    }
    /// Service withdrawn or endpoint generation changed. The old command
    /// identity remains available until confirmed recovery.
    pub const fn disconnected(&self) -> bool {
        self.revoked
    }
    /// Latest command with possible remote effects and no definitive
    /// reply. Use [Client::wait_reply] before initiating another exchange.
    pub const fn pending(&self) -> Option<Pending> {
        self.sequence.pending
    }
    /// Number of withheld counters, including the latest pending command.
    pub fn outstanding(&self) -> u16 {
        self.sequence.count()
    }
    /// Revoke all leases after a watchdog or out-of-band service loss.
    pub fn lost(&mut self) {
        self.revoked = true;
    }
    /// Recover only after the old service and DMA traffic are quiescent.
    /// Supply the new endpoint's transport generation. A reporting
    /// transport must advance, legacy endpoints may pass `None`.
    /// Recreate stream handles and sessions, even on identical rings.
    pub fn after_reset(&mut self, generation: Option<u64>) -> Result<()> {
        if self
            .generation()
            .is_some_and(|old| generation.is_none_or(|new| new <= old))
        {
            return Err(crate::error::STATE);
        }
        self.serial = self
            .serial
            .checked_add(1)
            .ok_or(Error::Invalid(Invalid::Count))?;
        self.boot.reset();
        self.boot.bind(generation);
        self.sequence = Sequence::new();
        self.revoked = false;
        Ok(())
    }
    fn failure(&mut self, e: impl ipc::BusError) -> Error {
        let err = transport(e);
        if matches!(err, Error::Gone) {
            self.lost();
        }
        err
    }
    /// First candidate for the next sequence number. Counters without
    /// definitive replies are skipped during selection.
    pub const fn counter(&self) -> u8 {
        self.sequence.next
    }
    /// Bind the service packet queue and packet workspace. Size the
    /// workspace for the largest received queue payload. Linux uses 1024.
    pub fn bind<'a, P: Packet + ?Sized>(
        &'a mut self,
        queue: &'a mut P,
        bytes: &'a mut [u8],
    ) -> Result<Client<'a, P>> {
        if bytes.len() < HEADER {
            return Err(Error::Invalid(Invalid::Workspace));
        }
        if self.revoked || !self.boot.bind(queue.generation()) {
            self.lost();
            return Err(Error::Gone);
        }
        Ok(Client {
            link: self,
            queue,
            bytes,
            sink: None,
        })
    }
    /// Bind with a caller-supplied sink for unsolicited events and
    /// stale replies encountered by any command during this lease.
    /// The sink runs synchronously before the packet workspace is reused.
    pub fn listen<'a, P: Packet + ?Sized>(
        &'a mut self,
        queue: &'a mut P,
        bytes: &'a mut [u8],
        sink: &'a mut Sink<'a>,
    ) -> Result<Client<'a, P>> {
        let mut lease = self.bind(queue, bytes)?;
        lease.sink = Some(sink);
        Ok(lease)
    }
}
/// Borrowed control queue. The stream state is independent of the queue lease.
pub struct Client<'a, P: ?Sized> {
    link: &'a mut Link,
    queue: &'a mut P,
    bytes: &'a mut [u8],
    sink: Option<&'a mut Sink<'a>>,
}
impl<P: Packet + ?Sized> Client<'_, P> {
    /// Bound service.
    pub const fn service(&self) -> Service {
        self.link.service
    }
    /// Control wait configuration.
    pub const fn timeouts(&self) -> Timeouts {
        self.link.timeouts
    }
    /// Pending transmission on this service, if any.
    pub const fn pending(&self) -> Option<Pending> {
        self.link.pending()
    }
    pub(crate) const fn owner(&self) -> Owner {
        Owner {
            sequence: self.link.serial,
            boot: self.link.generation(),
        }
    }
    pub(crate) fn owns(&self, owner: Owner, service: Service) -> Result<()> {
        self.check(service)?;
        if owner != Owner::EMPTY && owner != self.owner() {
            return Err(Error::Gone);
        }
        Ok(())
    }
    fn receive(&mut self) -> Result<Option<usize>> {
        if self.link.revoked {
            return Err(Error::Gone);
        }
        self.queue
            .try_recv(self.bytes)
            .map_err(|e| self.link.failure(e))
    }
    pub(crate) fn check(&self, service: Service) -> Result<()> {
        if self.link.revoked {
            return Err(Error::Gone);
        }
        if service == self.link.service {
            Ok(())
        } else {
            Err(Error::Invalid(Invalid::Service))
        }
    }
    /// Receive one packet without waiting. Useful for asynchronous events
    /// on an idle link. A bound sink only sees packets taken by commands.
    pub fn try_message(&mut self) -> Result<Option<&[u8]>> {
        let Some(n) = self.receive()? else {
            return Ok(None);
        };
        let bytes = self.bytes.get(..n).ok_or(LENGTH)?;
        self.link.sequence.drained(bytes);
        Ok(Some(bytes))
    }
    /// Exchange a command. The reply borrows the packet workspace.
    /// No command is retried after the queue accepts it. Use [`Link::listen`]
    /// to preserve unsolicited traffic during higher-level operations.
    pub async fn command<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        cmd: Command,
        payload: &[u8],
    ) -> Result<Message<'_>> {
        self.exchange(h, cmd, payload, |_| {}).await
    }
    /// As [`Client::command`], delivering stale replies and notifications
    /// to the sink before reusing the packet buffer.
    pub async fn exchange<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        cmd: Command,
        payload: &[u8],
        other: impl FnMut(&[u8]),
    ) -> Result<Message<'_>> {
        if payload.len() != usize::from(cmd.size) {
            return Err(Error::Invalid(Invalid::Length));
        }
        self.filled(h, cmd, |out| out.copy_from_slice(payload), other)
            .await
    }
    // Let large requests (e.g. MEL history) initialize the workspace in
    // place instead of keeping a second copy in the control future.
    pub(crate) async fn filled<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        cmd: Command,
        fill: impl FnOnce(&mut [u8]),
        mut other: impl FnMut(&[u8]),
    ) -> Result<Message<'_>> {
        self.check(cmd.service)?;
        let mut request = Header::command(self.link.counter(), cmd.id, usize::from(cmd.size))
            .map_err(|_| Error::Invalid(Invalid::Length))?;
        if self.bytes.len() < usize::from(request.len) {
            return Err(Error::Invalid(Invalid::Workspace));
        }
        // Flush before counting a new command, including after counter wrap.
        let mut send = Paced::start(h, Wait::Send, self.link.timeouts.send);
        while let Some(n) = self.receive()? {
            let bytes = self.bytes.get(..n).ok_or(LENGTH)?;
            self.link.sequence.drained(bytes);
            other(bytes);
            if let Some(sink) = self.sink.as_deref_mut() {
                sink(bytes);
            }
            send.not_yet(n as u64).await?;
        }
        request.counter = self
            .link
            .sequence
            .available()
            .ok_or(Error::Invalid(Invalid::Exhausted))?;
        let len = request.write(self.bytes).map_err(envelope)?;
        fill(&mut self.bytes[HEADER..len]);
        loop {
            self.link.sequence.sending(request);
            if self
                .queue
                .try_send(&self.bytes[..len])
                .map_err(|e| self.link.failure(e))?
            {
                self.link.sequence.pending = Some(Pending::Waiting(request));
                break;
            }
            self.link.sequence.resolve();
            send.not_yet_unread().await?;
        }
        send.ready(());
        self.response(h, request, other).await
    }
    /// Continue waiting after a cancelled future, receive error or timeout.
    /// This never sends a packet. The caller must reconcile higher-level
    /// stream state separately. A bound sink receives unrelated traffic.
    pub async fn wait_reply<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<Message<'_>> {
        self.check(self.service())?;
        let pending = self.pending().ok_or(crate::error::STATE)?;
        self.response(h, pending.request(), |_| {}).await
    }
    async fn response<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        request: Header,
        mut other: impl FnMut(&[u8]),
    ) -> Result<Message<'_>> {
        let bound = if self.service() == Service::Output && request.id == output::DSP_MODE_SET.id {
            self.link.timeouts.mode
        } else {
            self.link.timeouts.reply
        };
        let mut recv = Paced::start(h, Wait::Reply, bound);
        let n = loop {
            let Some(n) = self.receive()? else {
                recv.not_yet_unread().await?;
                continue;
            };
            let bytes = self.bytes.get(..n).ok_or(LENGTH)?;
            if let Ok(err) = <[u8; 4]>::try_from(bytes) {
                let code = i32::from_le_bytes(err);
                if self.link.outstanding() != 1 {
                    return Err(Error::Device(Fault::Ambiguous(code)));
                }
                self.link.sequence.resolve();
                return Err(Error::Device(Fault::Short(code)));
            }
            if bytes.first() == Some(&(Kind::Command as u8)) {
                let packet = Message::parse(bytes).map_err(envelope)?;
                if packet.header.matches(request) {
                    self.link.sequence.resolve();
                    if packet.header.reply < 0 {
                        return Err(Error::Device(Fault::Status(packet.header.reply)));
                    }
                    break recv.ready(n);
                }
            } else {
                let prefix = aoc_command::Container::parse(bytes).map_err(envelope)?;
                if prefix.len as usize != n {
                    return Err(LENGTH);
                }
            }
            if let Some(sink) = self.sink.as_deref_mut() {
                sink(bytes);
            }
            other(bytes);
            recv.not_yet(n as u64).await?;
        };
        Message::parse(&self.bytes[..n]).map_err(envelope)
    }
    /// Issue one control update and check its acknowledgement.
    pub async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        cmd: Command,
        data: &[u8],
    ) -> Result<()> {
        self.command(h, cmd, data).await?;
        Ok(())
    }
    /// Issue a header-only command.
    pub async fn simple<H: Sleep + Diag + ?Sized>(&mut self, h: &H, cmd: Command) -> Result<()> {
        self.set(h, cmd, &[]).await
    }
    /// Request and verify a fixed-size response with the same body
    /// size as the request.
    pub async fn query<H: Sleep + Diag + ?Sized, const N: usize>(
        &mut self,
        h: &H,
        cmd: Command,
        data: [u8; N],
    ) -> Result<[u8; N]> {
        self.command(h, cmd, &data)
            .await?
            .payload
            .try_into()
            .map_err(|_| LENGTH)
    }
}
