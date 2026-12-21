//! Serialized KCI requests and independently arriving reverse commands.
use crate::{Controller, Error, Event, Fault, Invalid, Port, Result, Unsupported, Wait};
use gcip::{
    image::Target,
    kci::{self, Assignment, Command, Notice, Opcode, Request, Response},
    usage::Report,
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, Mmio, Segment, wait};

/// Outstanding control request. Waiting never resubmits the request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pending {
    /// Submitted operation.
    pub opcode: Opcode,
    /// Assigned host sequence.
    pub sequence: u64,
}
impl Port {
    fn accepts(self, request: Request<'_>) -> bool {
        match request {
            Request::Map(kci::Buffer::HardwareTrace, _)
            | Request::Open(..)
            | Request::Close(_)
            | Request::BlockBus(_)
            | Request::Tracing(_)
            | Request::Mitigation(_)
            | Request::Allocate {
                assignment: Assignment::Tpu { .. },
                ..
            } => self == Self::TpuKci,
            Request::Offload { .. }
            | Request::Allocate {
                assignment: Assignment::Dsp { .. },
                ..
            } => self == Self::DspKci,
            _ => self.control(),
        }
    }
    /// Acknowledgment contract from gxp_reverse_kci_handle_response
    /// and edgetpu_soc_handle_reverse_kci. Crashes, lockups and unknown
    /// requests must not receive generic acknowledgments.
    #[inline]
    pub fn acknowledges(self, r: Response) -> bool {
        match r.notice() {
            Some(Notice::QosAndScenario) => self.control(),
            Some(Notice::CoherentQos | Notice::Telemetry | Notice::ClientFatal) => {
                self == Self::DspKci
            }
            _ => false,
        }
    }
}
impl<M: Mmio, D: DmaBuffer, const N: usize> Controller<M, D, N> {
    /// Outstanding KCI transaction, including one retained on timeout.
    pub const fn pending(&self) -> Option<Pending> {
        self.active
    }
    /// A reverse message is awaiting service or command capacity.
    pub const fn reverse_pending(&self) -> bool {
        self.reverse.is_some() || self.ack.is_some()
    }

    /// Submit without waiting. The persistent telemetry mapping in a
    /// `Map` request must remain pinned until firmware shutdown.
    #[inline]
    pub fn issue<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        request: Request<'_>,
    ) -> Result<Pending> {
        self.running()?;
        if !self.cfg.port.accepts(request) {
            return Err(Unsupported::Port.into());
        }
        if self.active.is_some() || self.reverse.is_some() {
            return Err(Invalid::Busy.into());
        }
        if !self.flush_ack(h)? {
            return Err(Invalid::Full.into());
        }
        let sequence = self.next()?;
        let offset = self.layout.workspace;
        let mut params = [0; kci::PARAMETERS];
        let scratch = Segment::new(self.dma.bus_addr_at(offset), kci::USAGE as u32);
        let command = request
            .compile(scratch, &mut params)
            .map_err(Invalid::Command)?;
        if let Request::Map(_, s) = request {
            let limit = if self.cfg.port.target() == Target::Dsp {
                1 << 32
            } else {
                1 << 36
            };
            let arena = self.mapping();
            if s.end() > limit || s.addr.0 < arena.end() && arena.addr.0 < s.end() {
                return Err(Invalid::Mapping.into());
            }
        }
        let raw = command.encode(sequence).map_err(Invalid::Command)?;
        self.room(h)?;
        let input = request.input();
        let output = request.output();
        if input != 0 {
            self.dma.write_bytes(offset, &params[..input]);
        } else if output != 0 {
            self.dma.zero(offset, output);
        }
        if input | output != 0 {
            self.dma.sync_for_device(offset, input.max(output));
        }
        let pending = Pending {
            opcode: command.opcode,
            sequence,
        };
        self.counter = sequence;
        self.active = Some(pending);
        self.output = None;
        self.publish(h, &raw)?;
        Ok(pending)
    }

    #[inline]
    pub(crate) fn control_event(&mut self, r: Response) -> Result<Event> {
        if r.reverse() {
            self.reverse = Some(r);
            return Ok(Event::Reverse(r));
        }
        let pending = self.active.ok_or(Fault::Response)?;
        if r.sequence != pending.sequence {
            return Err(Fault::Response.into());
        }
        self.active = None;
        self.output = (r.code == 0).then_some(pending.opcode);
        Ok(Event::Control(r))
    }
    /// Mark a reverse operation handled exactly once and try to send
    /// any required acknowledgment. When the queue is full, subsequent
    /// polls finish the ACK without calling the handler a second time.
    #[inline]
    pub fn complete_reverse<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        sequence: u64,
    ) -> Result<()> {
        self.running()?;
        let r = self.reverse.ok_or(Invalid::State)?;
        if r.sequence != sequence {
            return Err(Invalid::Identity.into());
        }
        self.reverse = None;
        if self.cfg.port.acknowledges(r) {
            self.ack = Some(r);
            self.flush_ack(h)?;
        }
        Ok(())
    }
    #[inline]
    pub(crate) fn flush_ack<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<bool> {
        if let Some(r) = self.ack {
            if self.free(h)? == 0 {
                return Ok(false);
            }
            self.publish(h, &Command::acknowledge(r).map_err(Invalid::Command)?)?;
            self.ack = None;
        }
        Ok(true)
    }

    /// Service one queued reverse command, including deferred ACKs.
    /// Returns true when it processed a new request. Only use when
    /// there is no ordinary command pending.
    #[inline]
    pub fn service<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        mut notify: impl FnMut(Response),
    ) -> Result<bool> {
        if !self.cfg.port.control() {
            return Err(Unsupported::Port.into());
        }
        if self.active.is_some() {
            return Err(Invalid::Busy.into());
        }
        match self.poll(h)? {
            Some(Event::Reverse(r)) => {
                notify(r);
                self.complete_reverse(h, r.sequence)?;
                Ok(true)
            }
            Some(_) => Err(self.fail(h, Fault::Response.into())),
            None => Ok(false),
        }
    }
    /// Wait for an already submitted operation. The callback handles
    /// each reverse command before acknowledgment. To defer handling
    /// across an async boundary use [Self::wait] and [Self::complete_reverse].
    pub async fn finish_control<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        mut notify: impl FnMut(Response),
    ) -> Result<Response> {
        self.running()?;
        if self.active.is_none() {
            return Err(Invalid::State.into());
        }
        wait::until(
            h,
            Wait::Response,
            self.cfg.timeouts.response,
            || match self.poll(h) {
                Ok(Some(Event::Control(r))) => Some(Ok(r)),
                Ok(Some(Event::Reverse(r))) => {
                    notify(r);
                    self.complete_reverse(h, r.sequence).err().map(Err)
                }
                Ok(Some(_)) => Some(Err(self.fail(h, Fault::Response.into()))),
                Ok(None) => None,
                Err(e) => Some(Err(e)),
            },
        )
        .await?
    }

    /// Submit and await a KCI response. On timeout [Self::pending] tells
    /// whether the request was published. Firmware status stays in the
    /// response so the caller can negotiate optional capabilities.
    pub async fn control<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        request: Request<'_>,
        notify: impl FnMut(Response),
    ) -> Result<Response> {
        wait::until(h, Wait::Space, self.cfg.timeouts.space, || {
            match self.issue(h, request) {
                Err(Error::Invalid(Invalid::Full)) => None,
                r => Some(r),
            }
        })
        .await??;
        self.finish_control(h, notify).await
    }
    fn copy<H: Barrier + ?Sized>(&self, h: &H, opcode: Opcode, dst: &mut [u8]) -> Result<()> {
        self.running()?;
        if self.output != Some(opcode) {
            return Err(Invalid::State.into());
        }
        let pos = self.layout.workspace;
        h.fence(Fence::DmaRead);
        self.dma.sync_for_cpu(pos, dst.len());
        self.dma.read_bytes(pos, dst);
        Ok(())
    }
    /// Read build information after a successful exchange and before
    /// the next request reuses the shared workspace.
    pub fn firmware_info<H: Barrier + ?Sized>(&self, h: &H) -> Result<kci::Info> {
        let mut b = [0; kci::INFO];
        self.copy(h, Opcode::Exchange, &mut b)?;
        kci::Info::parse(&b).map_err(|e| Fault::Data(e).into())
    }
    /// Copy and validate a completed usage report before the next KCI.
    pub fn usage<'a, H: Barrier + ?Sized>(&self, h: &H, dst: &'a mut [u8]) -> Result<Report<'a>> {
        let dst = dst.get_mut(..kci::USAGE).ok_or(Invalid::Space)?;
        self.copy(h, Opcode::Usage, dst)?;
        Report::parse(dst).map_err(|e| Fault::Data(e).into())
    }
}

/// Return the value of a successful response or retain the complete
/// firmware status as a typed error. This does not fault the mailbox.
#[inline]
pub fn success(r: Response) -> Result<u32> {
    if r.reverse() {
        return Err(Invalid::Identity.into());
    }
    if r.code == 0 {
        Ok(r.value)
    } else {
        Err(Fault::Status(r.code).into())
    }
}
