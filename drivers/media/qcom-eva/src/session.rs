//! One client session: its memory, the ranges the engine uses, and the
//! commands of its lifecycle.
use crate::{
    Controller, Error, Invalid, Result,
    boot::debug_config,
    packet::{
        DESCRIPTOR, Descriptor, FIRST_JOB, HEADER, Job, Kind, MAX_CONCURRENCY, SCRATCH_BYTES,
        header, id, layout,
    },
    transport::Batch,
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Mmio};
use video::{Arena, Span};

const PAGE: u32 = 4096;
// linux: iris_hfi_session_init, the first number of its table.
const FIRST_SESSION: u32 = 0x7fff_0000;

/// Session number, also used by the firmware. Never reused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Id(pub(crate) u32);
impl Id {
    pub(crate) const fn new(index: u32) -> Self {
        Self(FIRST_SESSION + index)
    }
    /// Number in the firmware messages.
    pub const fn raw(self) -> u32 {
        self.0
    }
}

/// Session settings sent when it opens.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Setup {
    /// Functions the session may use, all by default. The bit order belongs
    /// to the firmware interface of the client.
    pub functions: u32,
    /// Scheduling priority, zero by default.
    pub priority: u32,
    /// Frames the firmware may work on in parallel, up to
    /// [`MAX_CONCURRENCY`].
    pub concurrency: u8,
}
impl Default for Setup {
    /// linux: `msm_cvp_session_init`.
    fn default() -> Self {
        Self {
            functions: u32::MAX,
            priority: 0,
            concurrency: 1,
        }
    }
}
impl Setup {
    /// Bytes of [`Storage::scratch`]. linux: `cvp_allocate_arp_bufs`.
    pub const fn scratch_bytes(&self) -> Result<u32> {
        if self.concurrency == 0 || self.concurrency > MAX_CONCURRENCY {
            return Err(Error::Invalid(Invalid::Config));
        }
        Ok(SCRATCH_BYTES.next_multiple_of(PAGE) * self.concurrency as u32)
    }
}
/// Memory of one session.
pub struct Storage<D> {
    /// At least [`Setup::scratch_bytes`], page aligned, for the firmware
    /// alone.
    pub scratch: D,
    /// Client data. Every buffer of a packet is a range of it.
    pub data: D,
}

/// Session lifetime.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Unknown to the firmware.
    Attached,
    /// Open command sent.
    Opening,
    /// Accepting configuration.
    Open,
    /// Accepting frames too.
    Started,
    /// The firmware gave up. Only [`Operation::Abort`] and a core stop
    /// return the buffers.
    Failed,
    /// Forgotten by the firmware.
    Closed,
}
/// Command that the firmware answers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Operation {
    /// Create the session and hand over its scratch memory.
    Open,
    /// Accept frames.
    Start,
    /// Accept no more frames.
    Stop,
    /// Cancel queued frames. Each still answers.
    Flush,
    /// Take back the scratch memory and forget a stopped session. This ends
    /// all buffers.
    Close,
    /// Forget the session whatever it does. This ends all buffers.
    Abort,
}
/// What the engine does with a buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Access {
    /// Only read it. The client may read it too, and other packets may.
    Read,
    /// Write it, and perhaps read it.
    Write,
}
/// Range of [`Storage::data`] for one packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Buffer {
    /// Range in bytes, not empty.
    pub span: Span,
    /// Use by the engine.
    pub access: Access,
}
/// Client packet. The payload follows the interface of the firmware
/// function. The driver writes the header and the buffer descriptions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request<'a> {
    /// Function and purpose.
    pub kind: Kind,
    /// Stream number, returned in the reply.
    pub stream: u32,
    /// Client number, returned in the reply.
    pub transaction: u64,
    /// Words after the header.
    pub payload: &'a [u32],
    /// Buffers of the packet in order, `None` for an unused description.
    pub buffers: &'a [Option<Buffer>],
    /// Payload index of the first description. The others follow, twelve
    /// words each. The payload there is overwritten.
    pub at: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Lease {
    // `None` stays until the session ends.
    job: Option<Job>,
    span: Span,
    write: bool,
}
/// Lifecycle command under way.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Pending {
    pub(crate) op: Operation,
    /// Message that moves it on.
    pub(crate) reply: u32,
    /// The next command still has to find room in the queue.
    pub(crate) unsent: Option<Stage>,
}
/// Second half of a two-part operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Stage {
    /// Hand over the scratch memory after the session exists.
    Memory,
    /// End the session after its scratch memory came back.
    End,
}

/// One session with room for `N` buffers in use by the engine.
pub struct Instance<D, const N: usize> {
    pub(crate) id: Id,
    setup: Setup,
    storage: Storage<D>,
    scratch: Arena,
    data: Arena,
    pub(crate) phase: Phase,
    pub(crate) pending: Option<Pending>,
    pub(crate) error: Option<Error>,
    leases: [Option<Lease>; N],
}
impl<D: DmaBuffer, const N: usize> Instance<D, N> {
    /// Check settings and memory.
    pub fn new(storage: Storage<D>, setup: Setup) -> Result<Self> {
        let need = setup.scratch_bytes()?;
        let [scratch, data] = [&storage.scratch, &storage.data].map(|d| Arena::of(d));
        let (scratch, data) = (
            scratch.map_err(|_| Invalid::Mapping)?,
            data.map_err(|_| Invalid::Mapping)?,
        );
        if scratch.base() == 0
            || data.base() == 0
            || !scratch.segment().addr.is_aligned(PAGE.into())
        {
            return Err(Invalid::Mapping.into());
        }
        if scratch.bytes() < need {
            return Err(Invalid::Workspace.into());
        }
        if scratch.overlaps(data) {
            return Err(Invalid::Overlap.into());
        }
        Ok(Self {
            id: Id(0),
            setup,
            storage,
            scratch,
            data,
            phase: Phase::Attached,
            pending: None,
            error: None,
            leases: [None; N],
        })
    }
    /// Session number after [`Controller::register`].
    pub const fn id(&self) -> Id {
        self.id
    }
    /// Settings.
    pub const fn setup(&self) -> &Setup {
        &self.setup
    }
    /// Lifetime.
    pub const fn phase(&self) -> Phase {
        self.phase
    }
    /// Why the session failed.
    pub const fn error(&self) -> Option<Error> {
        self.error
    }
    /// Buffers the engine uses.
    pub fn in_use(&self) -> usize {
        self.leases.iter().flatten().count()
    }
    /// Is this submission still using buffers?
    pub fn outstanding(&self, job: Job) -> bool {
        self.leases.iter().flatten().any(|l| l.job == Some(job))
    }
    /// Take back the memory of a session outside the controller.
    pub fn into_storage(self) -> Storage<D> {
        self.storage
    }
    pub(crate) const fn areas(&self) -> [Arena; 2] {
        [self.scratch, self.data]
    }
    pub(crate) fn reset(&mut self, phase: Phase) {
        self.phase = phase;
        self.pending = None;
        self.leases = [None; N];
    }
    pub(crate) fn finish(&mut self, job: Job) {
        for slot in &mut self.leases {
            if slot.is_some_and(|l| l.job == Some(job)) {
                *slot = None;
            }
        }
    }
    // A range the engine writes belongs to it alone.
    fn conflicts(&self, span: Span, write: bool) -> bool {
        self.leases
            .iter()
            .flatten()
            .any(|l| (write || l.write) && l.span.overlaps(span))
    }
    // Check the buffers of one packet and describe them.
    fn describe(&self, buffers: &[Option<Buffer>], out: &mut [u32]) -> Result<()> {
        if self.in_use() + buffers.iter().flatten().count() > N {
            return Err(Invalid::Capacity.into());
        }
        for (words, buffer) in out.as_chunks_mut::<DESCRIPTOR>().0.iter_mut().zip(buffers) {
            let mut d = Descriptor::default();
            if let Some(b) = buffer {
                if b.span.len == 0 {
                    return Err(Invalid::Range.into());
                }
                let segment = self.data.resolve(b.span).map_err(|_| Invalid::Range)?;
                if self.conflicts(b.span, b.access == Access::Write) {
                    return Err(Invalid::Busy.into());
                }
                d.address = segment.addr.0 as u32;
                d.bytes = segment.len;
            }
            *words = d.words();
        }
        Ok(())
    }
    // `describe` made sure that there is room.
    fn lease(&mut self, buffers: &[Option<Buffer>], job: Option<Job>) {
        let free = self.leases.iter_mut().filter(|l| l.is_none());
        for (slot, b) in free.zip(buffers.iter().flatten()) {
            self.storage
                .data
                .sync_for_device(b.span.offset as usize, b.span.len as usize);
            *slot = Some(Lease {
                job,
                span: b.span,
                write: b.access == Access::Write,
            });
        }
    }
    /// Write client data. Refused while the engine uses any of it.
    pub fn write<B: Barrier + ?Sized>(&mut self, b: &B, offset: u32, src: &[u8]) -> Result<()> {
        let span = self.range(offset, src.len())?;
        if self.conflicts(span, true) {
            return Err(Invalid::Busy.into());
        }
        if !src.is_empty() {
            self.storage.data.write_bytes(offset as usize, src);
            self.storage
                .data
                .sync_for_device(offset as usize, src.len());
            b.fence(Fence::DmaWrite);
        }
        Ok(())
    }
    /// Read client data. Refused while the engine may write any of it.
    pub fn read<B: Barrier + ?Sized>(&self, b: &B, offset: u32, dst: &mut [u8]) -> Result<()> {
        let span = self.range(offset, dst.len())?;
        if self.conflicts(span, false) {
            return Err(Invalid::Busy.into());
        }
        if !dst.is_empty() {
            b.fence(Fence::DmaRead);
            self.storage.data.sync_for_cpu(offset as usize, dst.len());
            self.storage.data.read_bytes(offset as usize, dst);
        }
        Ok(())
    }
    fn range(&self, offset: u32, len: usize) -> Result<Span> {
        let span = Span::new(offset, u32::try_from(len).map_err(|_| Invalid::Range)?);
        if !span.fits(self.data.bytes()) {
            return Err(Invalid::Range.into());
        }
        Ok(span)
    }
    /// linux: `cvp_create_pkt_cmd_session_set_buffers` and
    /// `cvp_create_pkt_cmd_sys_session_end` through its generic form.
    pub(crate) fn advance<B: Barrier + ?Sized>(
        &self,
        batch: &mut Batch<'_, D, B>,
        stage: Stage,
    ) -> Result<u32> {
        match stage {
            Stage::Memory => {
                let mut words = [0; 24];
                words[..3].copy_from_slice(&[96, id::SET_BUFFERS, self.id.0]);
                words[13] = self.scratch.base();
                words[14] = self.setup.scratch_bytes()?;
                batch.send(&words)?;
                Ok(id::MSG_SET_BUFFERS)
            }
            Stage::End => {
                batch.send(&[12, id::SYS_SESSION_END, self.id.0])?;
                Ok(id::MSG_SESSION_END_DONE)
            }
        }
    }
}

impl<M: Mmio, D: DmaBuffer, const S: usize, const N: usize> Controller<'_, M, D, S, N> {
    fn number(&mut self) -> Job {
        // A 64-bit counter does not wrap.
        let job = Job(FIRST_JOB + self.jobs);
        self.jobs += 1;
        job
    }
    /// Send the first command of an operation. [`crate::Event::Complete`]
    /// reports the end. One operation at a time.
    pub fn issue<B: Barrier + Diag + ?Sized>(
        &mut self,
        h: &B,
        id: Id,
        op: Operation,
    ) -> Result<()> {
        self.running()?;
        let index = self.index(id)?;
        let i = self.instances[index].as_ref().ok_or(Invalid::Session)?;
        // An abort also ends an operation that never finished.
        if i.pending.is_some() && op != Operation::Abort {
            return Err(Invalid::Busy.into());
        }
        let allowed = match op {
            Operation::Open => matches!(i.phase, Phase::Attached | Phase::Closed),
            Operation::Start | Operation::Close => i.phase == Phase::Open,
            Operation::Stop => i.phase == Phase::Started,
            Operation::Flush => matches!(i.phase, Phase::Open | Phase::Started),
            Operation::Abort => {
                matches!(
                    i.phase,
                    Phase::Opening | Phase::Open | Phase::Started | Phase::Failed
                ) && i.pending.is_none_or(|p| p.op != Operation::Abort)
            }
        };
        if !allowed {
            return Err(Invalid::State.into());
        }
        let setup = i.setup;
        let job = self.number();
        let log = self.cfg.log;
        let mut batch = self
            .transport
            .batch(h)
            .map_err(|e| fatal(e, h, &mut self.state))?;
        let plain = |code| header(code, id.0, HEADER, job.0, 0, 0);
        let reply = match op {
            Operation::Open => {
                // linux: iris_hfi_session_init repeats both settings.
                batch.send(&debug_config(log))?;
                batch.send(&[
                    20,
                    id::SYS_SET_PROPERTY,
                    1,
                    id::POWER_PLANE,
                    u32::from(self.cfg.collapse),
                ])?;
                batch.send(&[
                    32,
                    id::SYS_SESSION_INIT,
                    id.0,
                    1,
                    setup.functions,
                    setup.priority,
                    0,
                    0,
                ])?;
                id::MSG_SESSION_INIT_DONE
            }
            Operation::Start => {
                batch.send(&plain(id::START))?;
                id::MSG_START
            }
            Operation::Stop => {
                batch.send(&plain(id::STOP))?;
                id::MSG_STOP
            }
            Operation::Flush => {
                batch.send(&plain(id::FLUSH))?;
                id::MSG_FLUSH
            }
            Operation::Close => {
                let mut words = [0; 17];
                words[..3].copy_from_slice(&[68, id::RELEASE_BUFFERS, id.0]);
                // One buffer stands for all of them.
                words[15] = 1;
                batch.send(&words)?;
                id::MSG_RELEASE_BUFFERS
            }
            Operation::Abort => {
                batch.send(&[12, id::SYS_SESSION_ABORT, id.0])?;
                id::MSG_SESSION_ABORT_DONE
            }
        };
        batch.commit(&self.regs);
        let i = self.instances[index].as_mut().ok_or(Invalid::Session)?;
        i.pending = Some(Pending {
            op,
            reply,
            unsent: None,
        });
        if op == Operation::Open {
            i.phase = Phase::Opening;
            i.error = None;
        }
        Ok(())
    }
    /// Send one client packet. Its buffers belong to the engine until the
    /// reply with this handle, those of [`Kind::Persist`] until the session
    /// ends. A refused packet leaves nothing behind.
    /// linux: `msm_cvp_session_process_hfi`.
    pub fn submit<B: Barrier + Diag + ?Sized>(
        &mut self,
        h: &B,
        id: Id,
        request: Request<'_>,
    ) -> Result<Job> {
        self.running()?;
        let index = self.index(id)?;
        let Self {
            instances,
            transport,
            state,
            ..
        } = self;
        let i = instances[index].as_mut().ok_or(Invalid::Session)?;
        let frame = matches!(request.kind, Kind::Frame(_));
        if !(i.phase == Phase::Started || (i.phase == Phase::Open && !frame)) {
            return Err(Invalid::State.into());
        }
        // Nothing may overtake a stop or a close.
        if i.pending.is_some() {
            return Err(Invalid::Busy.into());
        }
        let total = layout(request.payload.len(), request.at, request.buffers.len())?;
        let job = Job(FIRST_JOB + self.jobs);
        let head = header(
            request.kind.code(),
            id.0,
            total,
            job.0,
            request.transaction,
            request.stream,
        );
        let mut described = Ok(());
        let mut batch = transport.batch(h).map_err(|e| fatal(e, h, state))?;
        batch.build(&head, request.payload, |payload| {
            let len = request.buffers.len() * DESCRIPTOR;
            if let Some(out) = payload.get_mut(request.at..request.at + len) {
                described = i.describe(request.buffers, out);
            }
        })?;
        described?;
        i.lease(
            request.buffers,
            (request.kind != Kind::Persist).then_some(job),
        );
        batch.commit(&self.regs);
        self.jobs += 1;
        Ok(job)
    }
}
// A damaged queue is the end of the core, a full one is not.
fn fatal<H: Diag + ?Sized>(e: Error, h: &H, state: &mut crate::State) -> Error {
    if !matches!(e, Error::Invalid(_)) {
        hw::lifecycle::enter(h, state, crate::State::Failed);
    }
    e
}
