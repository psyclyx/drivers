//! Session ownership, queue views and state transitions.
use crate::{
    Demand, Fault, Invalid, Memory, Pixel, Quantizers, Result, Settings, Setup, Work, Workspace,
};
use hw::{Barrier, DmaBuffer, Fence};
use vidc_hfi::{Action, Flush, MessageId, Region, Sequence, extra};
use video::{Arena, Client, Mode, Ownership, Port, Queue, QueueState, Session, Span, Ticket};

/// A monotonically allocated firmware session ID.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Id(pub(crate) u32);
impl Id {
    /// Firmware ID for tracing or correlating external work.
    pub const fn raw(self) -> u32 {
        self.0
    }
}
/// Distinguishes successive control commands for one instance.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Token {
    pub(crate) id: Id,
    pub(crate) sequence: u64,
}
impl Token {
    /// Target session.
    pub const fn id(self) -> Id {
        self.id
    }
    /// Monotonic number allocated by the controller.
    pub const fn sequence(self) -> u64 {
        self.sequence
    }
}
/// Stable session state. An in-flight operation is reported separately.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// Registered locally.
    Attached,
    /// Firmware has accepted the session ID.
    Open,
    /// Initial properties accepted and buffers planned.
    Ready,
    /// Resources loaded and private memory registered.
    Loaded,
    /// Input and output submissions enabled.
    Running,
    /// Session suspended.
    Paused,
    /// New sequence requires output reconfiguration.
    Changed,
    /// Destinations drained after a sequence change.
    Flushed,
    /// Ready to send SESSION_CONTINUE. An unchanged stream can reach
    /// this state when the command ring is full.
    Prepared,
    /// Firmware has stopped processing.
    Stopped,
    /// Codec resources released.
    Released,
    /// Firmware has closed or aborted the session.
    Closed,
    /// The instance requires abort or core reset.
    Failed,
}
/// Response-bearing control command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Operation {
    /// Create the firmware context.
    Open,
    /// Program initial properties and retrieve requirements.
    Configure,
    /// Publish private memory and allocate codec resources.
    Load,
    /// Start processing.
    Start,
    /// Suspend a running session.
    Pause,
    /// Resume the suspended session.
    Resume,
    /// Flush a subset of the queues.
    Flush(Flush),
    /// Replace output parameters and query new requirements after output flush.
    Refresh,
    /// Stop processing.
    Stop,
    /// Release firmware resources.
    Release,
    /// Withdraw internal memory and close the session.
    End,
    /// Force session closure.
    Abort,
}
impl Operation {
    pub(crate) const fn expected(self) -> MessageId {
        match self {
            Self::Open => MessageId::Open,
            Self::Configure | Self::Refresh => MessageId::Get,
            Self::Load => MessageId::Load,
            Self::Start => MessageId::Start,
            Self::Pause => MessageId::Suspend,
            Self::Resume => MessageId::Resume,
            Self::Flush(_) => MessageId::Flush,
            Self::Stop => MessageId::Stop,
            Self::Release => MessageId::Release,
            Self::End => MessageId::End,
            Self::Abort => MessageId::Abort,
        }
    }
    pub(crate) const fn action(self) -> Option<Action> {
        Some(match self {
            Self::Load => Action::Load,
            Self::Start => Action::Start,
            Self::Pause => Action::Suspend,
            Self::Resume => Action::Resume,
            Self::Stop => Action::Stop,
            Self::Release => Action::Release,
            Self::End => Action::End,
            Self::Abort => Action::Abort,
            _ => return None,
        })
    }
    /// Validate a stable-state transition. Replies can still fail.
    pub const fn permits(self, p: Phase) -> bool {
        use Phase as P;
        match self {
            Self::Open => matches!(p, P::Attached),
            Self::Configure => matches!(p, P::Open),
            Self::Load => matches!(p, P::Ready),
            Self::Start | Self::Release => matches!(p, P::Loaded | P::Stopped),
            Self::Pause | Self::Flush(Flush::Input) => matches!(p, P::Running),
            Self::Resume => matches!(p, P::Paused),
            Self::Flush(Flush::Output | Flush::All) => matches!(p, P::Running | P::Changed),
            Self::Refresh => matches!(p, P::Flushed),
            Self::Stop => matches!(p, P::Running | P::Paused | P::Changed | P::Flushed),
            Self::End => matches!(p, P::Open | P::Ready | P::Released),
            Self::Abort => !matches!(p, P::Attached | P::Closed),
        }
    }
}
/// Live encoder controls. A new command is ordered before its next frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Change {
    /// Generate a random access picture.
    KeyFrame,
    /// New target bits per second.
    Bitrate(u32),
    /// Override quantizers for all layers.
    Quantizers(Quantizers),
    /// Mark a long-term reference index.
    Mark(u8),
    /// Select long-term reference indices by mask.
    Use(u8),
}
/// One source frame. Set EOS for the final packet or an empty drain marker.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Input {
    /// Previously reserved input slot.
    pub ticket: Ticket,
    /// Payload range within the slot.
    pub data: Span,
    /// Buffer flags.
    pub flags: vidc_hfi::Flags,
}

/// One or both queue operations committed under a single write index.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Request {
    /// Source packet or raw picture.
    pub input: Option<Input>,
    /// Destination to enqueue first.
    pub output: Option<Ticket>,
}

/// Session-private DMA allocations.
pub struct Storage<D, F = D> {
    /// Firmware scratch, references and metadata.
    pub private: D,
    /// Client input arena.
    pub input: F,
    /// Client destination arena.
    pub output: F,
    /// Allocator guarantees physical contiguity in addition to contiguous IOVAs.
    pub contiguous: bool,
}
impl<D, F> Storage<D, F> {
    /// Supply three distinct nonzero page-aligned DMA mappings.
    pub const fn new(private: D, input: F, output: F) -> Self {
        Self {
            private,
            input,
            output,
            contiguous: false,
        }
    }
    /// Change the client allocation representation, for example to
    /// [`video::Allocation`] for a core shared by both security modes.
    #[must_use]
    pub fn map_frames<T>(self, mut f: impl FnMut(F) -> T) -> Storage<D, T> {
        Storage {
            private: self.private,
            input: f(self.input),
            output: f(self.output),
            contiguous: self.contiguous,
        }
    }
}
#[derive(Debug, Clone, Copy)]
pub(crate) struct Pending {
    pub(crate) token: Token,
    pub(crate) op: Operation,
    pub(crate) releases: u16,
    pub(crate) consumed: u16,
}
/// Owner of the next CONTINUE. A firmware event can cross a pending
/// command or arrive during a pause. Retain its disposition across both.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum SequenceAction {
    None,
    Continue,
    Reconfigure,
}

/// Linux msm_vidc.c initializes progressive BT.601. Partial sequence
/// reports preserve the last signaled picture structure and gamut.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) struct Signal {
    interlaced: bool,
    bt2020: bool,
}
impl Signal {
    pub(crate) fn updated(self, codec: video::Codec, report: &Sequence) -> Self {
        // HFI publishes MSM_VIDC_BT2020 as color space 9. Only HEVC
        // switches the port configuration on entering or leaving it.
        Self {
            interlaced: report.progressive.map_or(self.interlaced, |v| !v),
            bt2020: codec == video::Codec::Hevc && report.colour.map_or(self.bt2020, |c| c == 9),
        }
    }
}

/// Video context owning both frame queues and all codec-private DMA.
pub struct Instance<D, const N: usize = 16, F = D> {
    pub(crate) id: Id,
    pub(crate) setup: Setup,
    pub(crate) phase: Phase,
    pub(crate) pending: Option<Pending>,
    pub(crate) input: Queue<F, N>,
    pub(crate) output: Queue<F, N>,
    pub(crate) private: D,
    pub(crate) areas: [Arena; 3],
    protected: Option<(Work<F>, Work<Arena>)>,
    pub(crate) contiguous: bool,
    pub(crate) memory: Option<Memory>,
    pub(crate) sequence: Option<Sequence>,
    pub(crate) sequence_action: SequenceAction,
    pub(crate) signal: Signal,
    pub(crate) retired: crate::retained::Retired,
    pub(crate) references: u64,
    pub(crate) prepared: [u64; N],
    pub(crate) returned: [u64; N],
    pub(crate) recent: u32,
    pub(crate) eos: bool,
    /// The packet that says no more than that.
    pub(crate) end: Option<Ticket>,
}
impl<D: DmaBuffer, const N: usize> Instance<D, N> {
    /// Return ordinary storage after shutdown or a confirmed session end.
    pub fn into_storage(self) -> Storage<D> {
        self.into_parts().0
    }
}
impl<D: DmaBuffer, const N: usize, F: video::Memory> Instance<D, N, F> {
    /// Bind storage without accessing hardware or modifying memory.
    pub fn new(storage: Storage<D, F>, setup: Setup) -> Result<Self> {
        Self::build(storage, None, setup)
    }
    /// Attach a protected session. The two frame arenas and all three
    /// private arenas must be device-only leases. `storage.private`
    /// holds normal metadata. Keep the platform's assignment handles
    /// available for cleanup on failure, e.g. by borrowing each lease.
    pub fn protected(storage: Storage<D, F>, work: Work<F>, setup: Setup) -> Result<Self> {
        Self::build(storage, Some(work), setup)
    }
    fn build(storage: Storage<D, F>, work: Option<Work<F>>, setup: Setup) -> Result<Self> {
        let windows = work.as_ref().map(Work::windows).transpose()?;
        if storage.input.is_protected() != work.is_some()
            || storage.output.is_protected() != work.is_some()
        {
            return Err(Invalid::Protection.into());
        }
        if work.is_some() {
            setup.check_protected()?;
        } else {
            setup.check()?;
        }
        if !(1..=64).contains(&N) || N < usize::from(setup.input_count.max(setup.output_count)) {
            return Err(Invalid::Capacity.into());
        }
        let private = Arena::of(&storage.private).map_err(Invalid::Video)?;
        let input = Queue::new(storage.input, 4096).map_err(Invalid::Video)?;
        let output = Queue::new(storage.output, 4096).map_err(Invalid::Video)?;
        let areas = [private, input.state().arena(), output.state().arena()];
        crate::security::validate(
            areas
                .into_iter()
                .chain(windows.into_iter().flat_map(Work::areas)),
        )?;
        Ok(Self {
            protected: work.zip(windows),
            id: Id(0),
            setup,
            phase: Phase::Attached,
            pending: None,
            input,
            output,
            private: storage.private,
            areas,
            contiguous: storage.contiguous,
            memory: None,
            sequence: None,
            sequence_action: SequenceAction::None,
            signal: Signal::default(),
            retired: crate::retained::Retired::default(),
            references: 0,
            prepared: [0; N],
            returned: [0; N],
            recent: 0,
            eos: false,
            end: None,
        })
    }
    /// Return the allocations. Keep live mappings pinned until the
    /// firmware is stopped or the session has explicitly ended.
    pub fn into_parts(self) -> (Storage<D, F>, Option<Work<F>>) {
        (
            Storage {
                private: self.private,
                input: self.input.into_buffer(),
                output: self.output.into_buffer(),
                contiguous: self.contiguous,
            },
            self.protected.map(|(w, _)| w),
        )
    }
    /// Whether this session has protected payloads.
    #[must_use]
    pub const fn is_protected(&self) -> bool {
        self.protected.is_some()
    }
    /// Private allocation bounds, excluding client input and output.
    pub fn workspace(&self) -> Workspace {
        Workspace {
            private: self.areas[0],
            protected: self.protected.as_ref().map(|(_, v)| *v),
        }
    }
    pub(crate) fn areas(&self) -> impl Iterator<Item = Arena> {
        self.areas
            .into_iter()
            .chain(self.workspace().protected.into_iter().flat_map(Work::areas))
    }
    /// Stable session state.
    pub const fn phase(&self) -> Phase {
        self.phase
    }
    /// Outstanding operation and token, if any.
    pub fn pending(&self) -> Option<(Operation, Token)> {
        self.pending.map(|p| (p.op, p.token))
    }
    /// Current codec settings.
    pub const fn setup(&self) -> &Setup {
        &self.setup
    }
    /// Negotiated requirements after a successful configuration.
    pub const fn memory(&self) -> Option<&Memory> {
        self.memory.as_ref()
    }
    /// Most recent stream-change report.
    pub const fn sequence(&self) -> Option<&Sequence> {
        self.sequence.as_ref()
    }
    /// Primary compressed reference slots currently owned by firmware.
    pub const fn references(&self) -> u64 {
        self.references
    }
    /// Outstanding reference pictures from previous VP9 pool generations.
    pub fn retired(&self) -> u32 {
        self.retired.count()
    }
    /// Input was closed by an EOS submission.
    pub const fn draining(&self) -> bool {
        self.eos
    }
    /// Read-only lease and buffer inspection.
    pub fn queue(&self, p: Port) -> &QueueState<N> {
        match p {
            Port::Input => self.input.state(),
            Port::Output => self.output.state(),
        }
    }
    /// Performance estimate using the recent decoder high-water mark.
    pub fn demand(&self) -> Result<Demand> {
        Demand::stream(self.setup, self.recent)
    }
    pub(crate) fn group(&self, p: Port, t: Ticket) -> Result<Region> {
        Ok(self
            .memory()
            .ok_or(Invalid::State)?
            .port(p)
            .metadata
            .region(t.index())
            .unwrap_or_default())
    }
    pub(crate) fn reset<B: Barrier + ?Sized>(&mut self, b: &B, phase: Phase) {
        self.input.reset(b);
        self.output.reset(b);
        b.fence(Fence::DmaRead);
        self.private.sync_for_cpu(0, self.private.len());
        self.pending = None;
        self.phase = phase;
        self.memory = None;
        self.sequence = None;
        self.sequence_action = SequenceAction::None;
        self.signal = Signal::default();
        self.retired = crate::retained::Retired::default();
        self.references = 0;
        self.recent = 0;
        self.eos = false;
        self.end = None;
        self.prepared.fill(0);
        self.returned.fill(0);
    }
}
/// Restricted mutable access. Device ownership changes remain with the controller.
pub struct SessionView<'s, D, const N: usize, F = D>(pub(crate) &'s mut Instance<D, N, F>);
impl<D: DmaBuffer, const N: usize, F: video::Memory> Session<N> for SessionView<'_, D, N, F> {
    type Buffer = F;
    fn mode(&self) -> Mode {
        self.0.setup.mode()
    }
    fn frames(&mut self, p: Port) -> Client<'_, F, N> {
        match p {
            Port::Input => self.0.input.client(),
            Port::Output => self.0.output.client(),
        }
    }
}

impl<D: DmaBuffer, const N: usize, F: video::Memory> SessionView<'_, D, N, F> {
    /// Adapt output format and reservation count after flushing an
    /// insufficient sequence. Release old output views before calling.
    pub fn adapt(&mut self, pixel: Pixel, count: u8) -> Result<()> {
        let i = &mut *self.0;
        if i.phase != Phase::Flushed || i.pending.is_some() {
            return Err(Invalid::State.into());
        }
        if i.output.state().occupied() != 0 {
            return Err(Invalid::Busy.into());
        }
        let seq = i.sequence.ok_or(Invalid::State)?;
        let mut next = i.setup;
        if let Some([w, h]) = seq.size {
            next.size = video::Size::new(w, h).map_err(Invalid::Video)?;
        }
        next.pixel = pixel;
        next.output_count = count;
        next.profile = crate::Profile::default();
        if i.is_protected() {
            next.check_protected()?;
        } else {
            next.check()?;
        }
        if count as usize > N {
            return Err(Invalid::Capacity.into());
        }
        check_sequence(next, &seq)?;
        i.setup = next;
        Ok(())
    }
    /// Prepare a complete, terminated metadata list for a staged encoder input.
    pub fn write_extra<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        t: Ticket,
        bytes: &[u8],
    ) -> Result<()> {
        self.write_extra_with_roi(b, t, bytes, extra::RoiHeader::Delta)
    }
    /// Like [`Self::write_extra`] with an explicit firmware ROI header variant.
    /// A list may omit fields on individual frames. It must end with a
    /// terminator even on an empty EOS submission.
    pub fn write_extra_with_roi<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        t: Ticket,
        bytes: &[u8],
        mode: extra::RoiHeader,
    ) -> Result<()> {
        let i = &mut *self.0;
        i.input.staged(t).map_err(Invalid::Video)?;
        let r = i.group(Port::Input, t)?;
        if !r.valid() || bytes.len() > r.len as usize {
            return Err(Invalid::Metadata.into());
        }
        i.setup.validate_extra(bytes, mode)?;
        let offset = i.areas[0].offset(r.addr).ok_or(Invalid::Mapping)? as usize;
        i.private.zero(offset, r.len as usize);
        i.private.write_bytes(offset, bytes);
        i.private.sync_for_device(offset, r.len as usize);
        b.fence(Fence::DmaWrite);
        i.prepared[t.index()] = t.generation();
        Ok(())
    }
    /// Copy a completed output's metadata area, including any trailing
    /// padding. Parse with [`vidc_hfi::extra::records`].
    pub fn read_extra<B: Barrier + ?Sized>(
        &self,
        b: &B,
        t: Ticket,
        dst: &mut [u8],
    ) -> Result<usize> {
        let i = &*self.0;
        let frame = i.output.state().frame(t).map_err(Invalid::Video)?;
        if !matches!(frame.ownership, Ownership::Ready { .. })
            || i.returned[t.index()] != t.generation()
        {
            return Err(Invalid::Metadata.into());
        }
        let region = i.group(Port::Output, t)?;
        if !region.valid() {
            return Err(Invalid::Metadata.into());
        }
        let offset = i.areas[0].offset(region.addr).ok_or(Invalid::Mapping)? as usize;
        let count = (region.len as usize).min(dst.len());
        b.fence(Fence::DmaRead);
        i.private.sync_for_cpu(offset, count);
        i.private.read_bytes(offset, &mut dst[..count]);
        Ok(count)
    }
}
// hfi_response_handler.c maps both 9-bit and 10-bit components
// to a 10-bit container and selects the greater component depth.
pub(crate) const fn depth_fits(pixel: Pixel, [luma, chroma]: [u8; 2]) -> bool {
    pixel.ten_bit() == (luma > 8 || chroma > 8)
}
pub(crate) fn check_sequence(s: Setup, seq: &Sequence) -> Result<()> {
    if let Some(size) = seq.size
        && size != [u32::from(s.size.width), u32::from(s.size.height)]
    {
        return Err(Invalid::Geometry.into());
    }
    if let Some(depth) = seq.depth
        && !depth_fits(s.pixel, depth)
    {
        return Err(Invalid::Parameters.into());
    }
    if let Some(dpb) = seq.dpb
        && dpb.minimum > u32::from(s.output_count)
    {
        return Err(Invalid::Capacity.into());
    }
    if !matches!(s.settings, Settings::Decode(_)) {
        return Err(Fault::State.into());
    }
    Ok(())
}
