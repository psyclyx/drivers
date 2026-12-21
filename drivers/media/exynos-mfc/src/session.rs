//! Firmware contexts and CPU access to the two frame queues.
//!
//! One context owns every mapping potentially referenced by its
//! outstanding commands and its decoded or reconstructed pictures.

use crate::{
    Cache, Changes, Command, Decoded, Decoder, Encoded, Encoder, Fault, Features, Feed, Format,
    Invalid, Options, Reason, Result, Sequence, Status, Stream, Surface, Workspace, params, wire,
};
use hw::{Barrier, DmaBuffer, Fence};
use video::Memory;
use video::{
    Arena, Client, Codec, Direction, Mode, Port, Queue, QueueState, Session, Span, Tag, Ticket,
};

/// Registration identity. Distinct from the reusable firmware instance number.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Id {
    pub(crate) slot: usize,
    pub(crate) generation: u64,
}
impl Id {
    /// Position in the controller's session table.
    pub const fn slot(self) -> usize {
        self.slot
    }
    /// Monotone registration number.
    pub const fn generation(self) -> u64 {
        self.generation
    }
}

/// Driver command identity for both direct and queued work.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Token(pub(crate) u64);
impl Token {
    /// Monotone command number for tracing.
    pub const fn number(self) -> u64 {
        self.0
    }
}

/// Firmware session phase.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// No firmware instance. Safe to detach.
    Attached,
    /// Firmware instance allocated, no sequence active.
    Open,
    /// Sequence known. Choose an output surface and initialize buffers.
    Parsed,
    /// Frames accepted.
    Streaming,
    /// Last-frame processing in progress.
    Draining,
    /// Resolution change. Drain old display pictures then parse again.
    Changing,
    /// Inter-frame memory change. Reconfigure before the next frame.
    Resizing,
    /// All pictures drained.
    Drained,
    /// Partial encoder transaction, issue abort.
    Partial,
    /// Firmware declined the job. Close the session or recover the core.
    Failed,
}

/// Encoder or decoder setup, stored once in the instance.
#[allow(
    clippy::large_enum_variant,
    reason = "one allocation-free encoder setup per session"
)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Setup {
    /// Parse to the preferred surface. The client may revise the choice
    /// in the parsed phase if firmware reports a different bit depth.
    Decode {
        /// Stream syntax.
        codec: Codec,
        /// Initial output surface choice.
        format: Format,
        /// Decoder behavior.
        controls: Decoder,
    },
    /// Encode frames using a fixed input geometry and coding parameters.
    Encode(Encoder),
}
impl Setup {
    /// Decoder with standard settings.
    pub fn decoder(codec: Codec, format: Format) -> Self {
        Self::Decode {
            codec,
            format,
            controls: Decoder::default(),
        }
    }
    /// Stream direction and codec.
    pub const fn mode(&self) -> Mode {
        match self {
            Self::Decode { codec, .. } => Mode::decoder(*codec),
            Self::Encode(e) => Mode::encoder(e.coding.codec()),
        }
    }
    /// Input surface for encode or output surface for decode.
    pub const fn format(&self) -> Format {
        match self {
            Self::Decode { format, .. } => *format,
            Self::Encode(e) => e.format,
        }
    }
    /// External synchronization, if any.
    pub const fn feed(&self) -> Feed {
        match self {
            Self::Decode { .. } => Feed::Memory,
            Self::Encode(e) => e.feed,
        }
    }
    /// Verify parameters against the active firmware capabilities.
    pub fn check(&self, features: Features) -> Result<()> {
        match self {
            Self::Decode {
                codec,
                format,
                controls,
            } => {
                controls.check(*codec, features)?;
                format.check(Direction::Decode)?;
                format.pixel.word(features, false)?;
                if format.pixel.words() {
                    params::need(features, Features::P010)?;
                }
            }
            Self::Encode(enc) => {
                enc.check(features)?;
                if enc.feed.streamed()
                    && (enc.gop.b != 0 || enc.format.pixel.split() || enc.format.pixel.sbwc())
                {
                    return Err(Invalid::Parameters.into());
                }
            }
        }
        Ok(())
    }
}

/// Caller-provided frame, instance and working storage. All buffers must
/// be disjoint 32-bit DMA mappings, including across instances.
pub struct Storage<D> {
    /// Firmware context, aligned to 4 KiB.
    pub context: D,
    /// Codec scratch, motion vectors, references and post-filter images.
    pub workspace: D,
    /// Source queue.
    pub input: D,
    /// Destination queue.
    pub output: D,
    /// Optional raw SEI area for a decoder.
    pub metadata: Option<D>,
}

impl<D> Storage<D> {
    /// Context with no separate raw metadata buffer.
    pub const fn new(context: D, workspace: D, input: D, output: D) -> Self {
        Self {
            context,
            workspace,
            input,
            output,
            metadata: None,
        }
    }
}

pub(crate) fn mapping(d: &impl Memory, align: u32, min: u32) -> Result<Arena> {
    let area = Arena::of(d).map_err(Invalid::Video)?;
    if area.base() == 0 || !area.base().is_multiple_of(align) || area.bytes() < min {
        return Err(Invalid::Buffer.into());
    }
    Ok(area)
}
pub(crate) fn separate(list: &[Option<Arena>]) -> Result<()> {
    for (n, a) in list.iter().enumerate() {
        if let Some(a) = a
            && list[..n].iter().flatten().any(|&b| a.overlaps(b))
        {
            return Err(Invalid::Overlap.into());
        }
    }
    Ok(())
}

/// One memory layout derived from a parsed header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    /// Raw input or output extent.
    pub surface: Surface,
    /// Firmware scratch and reference memory.
    pub workspace: Workspace,
}

/// Opaque per-session state. Use the [`video::Session`] interface to
/// access the CPU side of the queues. A borrowed instance cannot be
/// detached or have its storage moved out from under the controller.
pub struct Instance<D, const N: usize = 16> {
    pub(crate) generation: u64,
    pub(crate) phase: Phase,
    pub(crate) number: Option<u16>,
    pub(crate) setup: Setup,
    pub(crate) cache: Cache,
    pub(crate) sbwc: params::SbwcLimits,
    pub(crate) context: D,
    pub(crate) workspace: D,
    pub(crate) input: Queue<D, N>,
    pub(crate) output: Queue<D, N>,
    pub(crate) metadata: Option<D>,
    pub(crate) areas: [Option<Arena>; 5],
    pub(crate) sequence: Option<Sequence>,
    pub(crate) layout: Option<Layout>,
    pub(crate) decoded: Option<Decoded>,
    pub(crate) encoded: Option<Encoded>,
    pub(crate) tags: [Tag; N],
    pub(crate) delayed: u64,
    pub(crate) hidden: u64,
    pub(crate) resize: bool,
    pub(crate) direct_only: bool,
    pub(crate) active: u8,
}
impl<D: Memory, const N: usize> Session<N> for Instance<D, N> {
    type Buffer = D;
    fn mode(&self) -> Mode {
        self.setup.mode()
    }
    fn frames(&mut self, port: Port) -> Client<'_, D, N> {
        match port {
            Port::Input => self.input.client(),
            Port::Output => self.output.client(),
        }
    }
}

impl<D: Memory, const N: usize> Instance<D, N> {
    /// Validate mappings and allocate the two software queues. Alignment
    /// also controls slot extents. Choose at least the DMA cache-line size.
    pub fn new(storage: Storage<D>, setup: Setup, alignment: u32) -> Result<Self> {
        let secure = storage.context.is_protected();
        if secure && (storage.metadata.is_some() || setup.feed() != Feed::Memory)
            || [&storage.workspace, &storage.input, &storage.output]
                .iter()
                .any(|d| d.is_protected() != secure)
            || storage.metadata.as_ref().is_some_and(Memory::is_protected)
        {
            return Err(Invalid::Security.into());
        }
        if alignment < 16 || !alignment.is_power_of_two() {
            return Err(Invalid::Buffer.into());
        }
        setup.check(Features(u32::MAX))?;
        let areas = [
            Some(mapping(
                &storage.context,
                4096,
                wire::context_bytes(setup.mode())?,
            )?),
            Some(mapping(&storage.workspace, 256, 256)?),
            Some(mapping(&storage.input, alignment, alignment)?),
            Some(mapping(&storage.output, alignment, alignment)?),
            storage
                .metadata
                .as_ref()
                .map(|d| mapping(d, 256, params::METADATA_BYTES))
                .transpose()?,
        ];
        separate(&areas)?;
        if matches!(&setup,Setup::Decode{controls,..} if controls.raw_hdr)
            != storage.metadata.is_some()
        {
            return Err(Invalid::Metadata.into());
        }
        Ok(Self {
            generation: 0,
            phase: Phase::Attached,
            number: None,
            setup,
            cache: Cache::default(),
            sbwc: params::SbwcLimits::default(),
            context: storage.context,
            workspace: storage.workspace,
            input: Queue::new(storage.input, alignment).map_err(Invalid::Video)?,
            output: Queue::new(storage.output, alignment).map_err(Invalid::Video)?,
            metadata: storage.metadata,
            areas,
            sequence: None,
            layout: None,
            decoded: None,
            encoded: None,
            tags: [Tag::default(); N],
            delayed: 0,
            hidden: 0,
            resize: false,
            direct_only: false,
            active: 0,
        })
    }

    /// SLC policy to apply at buffer initialization. The corresponding
    /// partition and signal routes must remain active until close.
    pub fn with_cache(mut self, cache: Cache) -> Self {
        self.cache = cache;
        self
    }
    /// Restrict SBWC output during decoder negotiation. Set the limits on
    /// each decoder before registration. Encoder compression is independent.
    pub fn with_sbwc_limits(mut self, limits: params::SbwcLimits) -> Self {
        self.sbwc = limits;
        self
    }
    /// Access the storage of an unregistered instance.
    pub fn into_storage(self) -> Storage<D> {
        Storage {
            context: self.context,
            workspace: self.workspace,
            input: self.input.into_buffer(),
            output: self.output.into_buffer(),
            metadata: self.metadata,
        }
    }
    /// Sequence state. Check [`Instance::active`] for in-flight commands.
    pub const fn phase(&self) -> Phase {
        self.phase
    }
    /// Commands published and still waiting for a reply.
    pub const fn active(&self) -> u8 {
        self.active
    }
    /// Firmware number returned by OPEN_INSTANCE.
    pub const fn number(&self) -> Option<u16> {
        self.number
    }
    /// Active sequence parameters.
    pub const fn setup(&self) -> &Setup {
        &self.setup
    }
    /// Last successfully parsed header.
    pub const fn sequence(&self) -> Option<Sequence> {
        self.sequence
    }
    /// Current initialized layout.
    pub const fn layout(&self) -> Option<Layout> {
        self.layout
    }
    /// Most recent decoder report, until superseded by another frame.
    pub const fn decoded(&self) -> Option<&Decoded> {
        self.decoded.as_ref()
    }
    /// Most recent encoder report.
    pub const fn encoded(&self) -> Option<Encoded> {
        self.encoded
    }
    /// Immutable queue state for ownership inspection.
    pub fn queue(&self, port: Port) -> &QueueState<N> {
        match port {
            Port::Input => self.input.state(),
            Port::Output => self.output.state(),
        }
    }

    /// Calculate the layout for the current sequence and a surface choice.
    /// Capacity is checked at initialization so clients may use this to
    /// size a replacement workspace.
    pub fn plan(&self, format: Format, features: Features) -> Result<Layout> {
        let sequence = self.sequence.ok_or(Invalid::State)?;
        let mode = self.setup.mode();
        let (surface, options) = match &self.setup {
            Setup::Decode { controls, .. } => {
                Setup::Decode {
                    codec: mode.codec,
                    controls: *controls,
                    format,
                }
                .check(features)?;
                if sequence.luma_bits > 8 || sequence.chroma_bits > 8 {
                    params::need(features, Features::TEN_BIT)?;
                }
                if usize::from(sequence.pictures) > N {
                    return Err(Invalid::Capacity.into());
                }
                (
                    sequence.decoded(format, controls.dither)?,
                    Options {
                        loop_filter: controls.loop_filter,
                        compressed: false,
                    },
                )
            }
            Setup::Encode(e) => {
                if format != e.format {
                    return Err(Invalid::Format.into());
                }
                (
                    e.check(features)?,
                    Options {
                        loop_filter: false,
                        compressed: e.compressed,
                    },
                )
            }
        };
        self.cache.words(surface.size())?;
        let workspace = Workspace::new(mode, sequence, surface, options)?;
        Ok(Layout { surface, workspace })
    }

    /// Copy the most recent raw SEI record, including its type and size
    /// fields. No new commands may be active on this context.
    pub fn read_metadata<B: Barrier + ?Sized>(&self, b: &B, dst: &mut [u8]) -> Result<usize>
    where
        D: DmaBuffer,
    {
        if self.active != 0 {
            return Err(Invalid::Busy.into());
        }
        let (addr, len) = self
            .decoded
            .as_ref()
            .and_then(|d| d.metadata)
            .ok_or(Invalid::Metadata)?;
        let area = self.areas[4].ok_or(Invalid::Metadata)?;
        let d = self.metadata.as_ref().ok_or(Invalid::Metadata)?;
        let span = crate::hdr::record(area, addr, len)?;
        let out = dst.get_mut(..span.len as usize).ok_or(Invalid::Buffer)?;
        b.fence(Fence::DmaRead);
        d.sync_for_cpu(span.offset as usize, out.len());
        d.read_bytes(span.offset as usize, out);
        crate::hdr::payload(out)?;
        Ok(out.len())
    }

    pub(crate) fn reset<B: Barrier + ?Sized>(&mut self, b: &B) {
        self.input.reset(b);
        self.output.reset(b);
        for d in [
            Some(&self.context),
            Some(&self.workspace),
            self.metadata.as_ref(),
        ]
        .into_iter()
        .flatten()
        {
            d.invalidate(0, d.bytes());
        }
        self.phase = Phase::Attached;
        self.number = None;
        self.sequence = None;
        self.layout = None;
        self.decoded = None;
        self.encoded = None;
        self.delayed = 0;
        self.hidden = 0;
        self.active = 0;
        self.resize = false;
        self.direct_only = false;
    }
}

/// Direct operation or queueable frame. Frame arguments are relative
/// to leases from the corresponding [`video::Session`] port.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Request<'a> {
    /// Allocate the firmware instance.
    Open,
    /// Parse a decoder header from `Input`.
    Parse {
        /// Compressed input ticket.
        input: Ticket,
        /// Compressed bytes in this input allocation.
        data: Span,
    },
    /// Emit the encoder header to `Output`. A transport mux uses `None`.
    Header {
        /// Stream destination.
        output: Option<Ticket>,
        /// Byte offset in the destination.
        offset: u32,
    },
    /// Initialize codec memory. Supply a different decoder format to
    /// accommodate the bit depth and chroma of the parsed stream.
    Init(Option<Format>),
    /// Submit a compressed access unit and one dynamic picture slot.
    Decode {
        /// Compressed input ticket.
        input: Ticket,
        /// Input byte range relative to the ticket.
        data: Span,
        /// Newly writable decoded picture slot.
        output: Ticket,
    },
    /// Submit an input surface.
    Encode {
        /// Source picture, optionally followed by a region map.
        input: Ticket,
        /// Stream ticket, or `None` for a hardware transport mux.
        output: Option<Ticket>,
        /// Byte offset in the destination.
        offset: u32,
        /// Per-picture controls copied during submission.
        changes: Option<&'a Changes>,
    },
    /// Drain reordered pictures. A decoder supplies a writable picture
    /// slot. Hardware transport mux drains use `None`. Repeat until the
    /// phase changes to drained or open.
    Drain {
        /// Encoder stream or decoder picture ticket.
        output: Option<Ticket>,
        /// Byte offset in the destination.
        offset: u32,
    },
    /// Flush the decoder reference and display queues.
    Flush,
    /// Abort a partial encode transaction.
    Abort,
    /// Release the firmware instance and invalidate all frame tickets.
    Close,
}

impl Request<'_> {
    /// Corresponding firmware operation.
    pub const fn command(self) -> Command {
        match self {
            Self::Open => Command::Open,
            Self::Parse { .. } | Self::Header { .. } => Command::Header,
            Self::Init(_) => Command::InitBuffers,
            Self::Encode { .. } | Self::Decode { .. } => Command::Frame,
            Self::Drain { .. } => Command::Last,
            Self::Flush => Command::FlushPictures,
            Self::Abort => Command::Abort,
            Self::Close => Command::Close,
        }
    }
}

/// One completion. Returned tickets are CPU-readable. An undisplayed
/// picture remains device-owned. Unused tickets become staged again.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// Driver sequence.
    pub token: Token,
    /// Session, absent for core commands.
    pub id: Option<Id>,
    /// Submitted firmware operation.
    pub command: Command,
    /// Firmware response, or queue completion.
    pub reason: Reason,
    /// Raw firmware error and warning. Fatal codes also fail the core.
    pub status: Status,
    /// Retired input. Reordering can retire an earlier source.
    pub input: Option<Ticket>,
    /// Delivered frame or stream chunk.
    pub output: Option<Ticket>,
    /// Compressed bytes consumed or produced.
    pub bytes: u32,
    /// Output reference slots released by this report.
    pub released: u64,
    /// Read lease already held by the client for a repeated picture.
    /// Release that ticket only once.
    pub shared: bool,
}

#[derive(Clone, Copy)]
pub(crate) struct Pending {
    pub token: Token,
    pub id: Option<Id>,
    pub command: Command,
    pub input: Option<Ticket>,
    pub output: Option<Ticket>,
    pub stream: Option<Stream>,
}
impl Pending {
    pub(crate) fn new(token: Token, id: Option<Id>, command: Command) -> Self {
        Self {
            token,
            id,
            command,
            input: None,
            output: None,
            stream: None,
        }
    }
    pub(crate) fn result(self, reason: Reason, status: Status) -> Completion {
        Completion {
            token: self.token,
            id: self.id,
            command: self.command,
            reason,
            status,
            input: None,
            output: None,
            bytes: 0,
            released: 0,
            shared: false,
        }
    }
}

pub(crate) fn hardware(instance: Option<u16>) -> Result<u32> {
    Ok(u32::from(instance.ok_or(Fault::Instance(u32::MAX))?))
}
