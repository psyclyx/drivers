//! One codec session: its memory, its two queues and where it stands
//! between the settings changes the firmware announces.
use crate::{
    Error, Invalid, Pixel, Plan, Result, Setup, Unsupported, params::visible, sizes::Kind,
};
use hw::{Barrier, DmaBuffer, Segment};
use vidc_hfi::gen2::{self, Sequence};
use video::{Arena, Client, Crop, Mode, Port, Queue, Size};

/// Session number, also used by the firmware. Never reused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Id(pub(crate) u32);
impl Id {
    /// Number in the firmware messages.
    pub const fn raw(self) -> u32 {
        self.0
    }
}

/// Memory of one session.
pub struct Storage<D> {
    /// At least [`Plan::bytes`], page aligned, for the firmware alone.
    pub work: D,
    /// Input buffers.
    pub input: D,
    /// Output buffers.
    pub output: D,
}

/// Session lifetime.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Unknown to the firmware.
    Attached,
    /// Open command sent.
    Opening,
    /// Accepting operations.
    Open,
    /// The firmware gave up. Only [`Operation::Close`] and a core stop
    /// return the buffers.
    Failed,
    /// Forgotten by the firmware.
    Closed,
}
/// Command that the firmware answers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Operation {
    /// Create the session.
    Open,
    /// Send the settings of one queue and start it.
    Start(Port),
    /// Stop one queue and get all its buffers back.
    Stop(Port),
    /// Finish everything queued so far. The last output follows as an
    /// event.
    Drain,
    /// Continue after a settings change or a drain with the same buffers.
    Resume,
    /// Forget the session.
    Close,
}

// Where the firmware stands in a settings change or drain.
// linux: enum msm_vidc_sub_state
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Flow {
    /// First header seen, no output configured yet.
    pub(crate) first: bool,
    /// Settings change announced while the output ran.
    pub(crate) change: bool,
    /// Last picture of the old settings delivered.
    pub(crate) change_last: bool,
    pub(crate) drain: bool,
    pub(crate) drain_last: bool,
    /// The firmware stopped taking input or output.
    pub(crate) input_held: bool,
    pub(crate) output_held: bool,
}
impl Flow {
    pub(crate) const fn changed(self) -> bool {
        self.change && self.change_last
    }
    pub(crate) const fn drained(self) -> bool {
        self.drain && self.drain_last
    }
    // linux: msm_vidc_process_streamon_output, msm_vidc_process_resume
    pub(crate) const fn settle(mut self) -> Self {
        if self.changed() {
            (self.change, self.change_last) = (false, false);
        } else if self.drained() {
            (self.drain, self.drain_last) = (false, false);
        }
        self.first = false;
        self.input_held = false;
        self.output_held = false;
        self
    }
}

/// Outstanding command and the replies it still needs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Pending {
    pub(crate) op: Operation,
    pub(crate) replies: [Option<(u32, gen2::Port)>; 2],
}
impl Pending {
    pub(crate) const fn new(op: Operation, code: u32, port: gen2::Port) -> Self {
        Self {
            op,
            replies: [Some((code, port)), None],
        }
    }
    pub(crate) const fn and(mut self, code: u32, port: gen2::Port) -> Self {
        self.replies[1] = Some((code, port));
        self
    }
    /// Cross off one reply. `None` when nobody waits for it.
    pub(crate) fn answer(&mut self, code: u32, port: gen2::Port) -> Option<bool> {
        let slot = self
            .replies
            .iter_mut()
            .find(|r| **r == Some((code, port)))?;
        *slot = None;
        Some(self.replies.iter().all(Option::is_none))
    }
}

/// Announced decoder output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Format {
    /// Coded size.
    pub size: Size,
    /// Displayed part.
    pub crop: Crop,
    /// Layout of the output buffers.
    pub pixel: Pixel,
    /// Smallest output buffer.
    pub bytes: u32,
    /// Smallest number of output buffers.
    pub pictures: u32,
}

/// A session with `N` buffers per queue at most.
pub struct Instance<D, const N: usize> {
    pub(crate) id: Id,
    pub(crate) setup: Setup,
    pub(crate) plan: Plan,
    pub(crate) pipes: u8,
    pub(crate) work: D,
    pub(crate) base: u32,
    pub(crate) input: Queue<D, N>,
    pub(crate) output: Queue<D, N>,
    pub(crate) phase: Phase,
    pub(crate) streaming: [bool; 2],
    // Settings-change subscription sent, once per port and session.
    pub(crate) announced: [bool; 2],
    pub(crate) flow: Flow,
    pub(crate) pending: Option<Pending>,
    // Work buffers the firmware holds, one bit per buffer and kind.
    pub(crate) queued: [u32; Kind::ALL.len()],
    pub(crate) sequence: Sequence,
    // Why the output cannot start with the announced settings.
    pub(crate) refusal: Option<Error>,
    pub(crate) format: Option<Format>,
    // Pictures for which the host asked the firmware to drop a reference.
    pub(crate) retiring: u64,
    pub(crate) error: Option<Error>,
}

/// Queues of one session as its client sees them.
pub struct SessionView<'a, D, const N: usize>(pub(crate) &'a mut Instance<D, N>);
impl<D: DmaBuffer, const N: usize> video::Session<N> for SessionView<'_, D, N> {
    type Buffer = D;
    fn mode(&self) -> Mode {
        self.0.setup.mode()
    }
    fn frames(&mut self, port: Port) -> Client<'_, D, N> {
        match port {
            Port::Input => self.0.input.client(),
            Port::Output => self.0.output.client(),
        }
    }
}

impl<D: DmaBuffer, const N: usize> Instance<D, N> {
    /// Check settings and memory. `pipes` is the number in the controller
    /// configuration.
    pub fn new(storage: Storage<D>, setup: Setup, pipes: u8) -> Result<Self> {
        setup.codec()?;
        let plan = setup.plan(pipes)?;
        // The host writes no work memory, but dirty lines from an earlier
        // use must not land on it later.
        let work = Arena::of(&storage.work).map_err(Invalid::Video)?;
        if work.base() == 0
            || !work.base().is_multiple_of(Plan::ALIGN)
            || work.bytes() < plan.bytes()
        {
            return Err(Invalid::Workspace.into());
        }
        let input = Queue::new(storage.input, Plan::ALIGN).map_err(Invalid::Video)?;
        let output = Queue::new(storage.output, Plan::ALIGN).map_err(Invalid::Video)?;
        let instance = Self {
            id: Id(0),
            sequence: match &setup {
                Setup::Decode(d) => d.initial(),
                Setup::Encode(_) => Sequence::default(),
            },
            setup,
            plan,
            pipes,
            work: storage.work,
            base: work.base(),
            input,
            output,
            phase: Phase::Attached,
            streaming: [false; 2],
            announced: [false; 2],
            flow: Flow::default(),
            pending: None,
            queued: [0; Kind::ALL.len()],
            refusal: None,
            format: None,
            retiring: 0,
            error: None,
        };
        let [a, b, c] = instance.areas();
        if a.overlaps(b) || a.overlaps(c) || b.overlaps(c) {
            return Err(Invalid::Overlap.into());
        }
        Ok(instance)
    }
    pub(crate) fn areas(&self) -> [Arena; 3] {
        let work = Arena::new(Segment::new(
            hw::BusAddr(u64::from(self.base)),
            self.work.len() as u32,
        ));
        let input = self.input.state().arena();
        [work.unwrap_or(input), input, self.output.state().arena()]
    }
    /// Session number.
    pub const fn id(&self) -> Id {
        self.id
    }
    /// Settings.
    pub const fn setup(&self) -> &Setup {
        &self.setup
    }
    /// Memory layout and buffer sizes.
    pub const fn plan(&self) -> &Plan {
        &self.plan
    }
    /// Lifetime.
    pub const fn phase(&self) -> Phase {
        self.phase
    }
    /// The queue takes buffers.
    pub const fn streaming(&self, port: Port) -> bool {
        self.streaming[port as usize]
    }
    /// Command without a reply yet.
    pub fn pending(&self) -> Option<Operation> {
        self.pending.map(|p| p.op)
    }
    /// Decoder output of the latest announced settings.
    pub const fn format(&self) -> Option<Format> {
        self.format
    }
    /// Stream properties of the latest announcement.
    pub const fn sequence(&self) -> &Sequence {
        &self.sequence
    }
    /// Why the session failed.
    pub const fn error(&self) -> Option<Error> {
        self.error
    }
    /// Take the memory back from an unregistered session.
    pub fn into_storage(self) -> Storage<D> {
        Storage {
            work: self.work,
            input: self.input.into_buffer(),
            output: self.output.into_buffer(),
        }
    }

    pub(crate) fn wire(&self, port: Port) -> gen2::Port {
        match (self.setup.mode().decoding(), port) {
            (true, Port::Input) | (false, Port::Output) => gen2::Port::Bitstream,
            _ => gen2::Port::Raw,
        }
    }
    pub(crate) fn host(&self, port: gen2::Port) -> Option<Port> {
        [Port::Input, Port::Output]
            .into_iter()
            .find(|p| self.wire(*p) == port)
    }
    /// Take the new settings and decide whether this session can follow.
    pub(crate) fn follow(&mut self) -> Result<Format> {
        let result = self.examine();
        self.refusal = result.err();
        self.format = result.ok();
        result
    }
    fn examine(&self) -> Result<Format> {
        let Setup::Decode(d) = &self.setup else {
            return Err(Invalid::State.into());
        };
        let s = &self.sequence;
        if s.luma != s.chroma
            || !matches!(s.luma, 8 | 10)
            || (s.luma > 8 && d.codec == video::Codec::H264)
        {
            return Err(Unsupported::Format.into());
        }
        let decode = d.decode(s, self.pipes)?;
        // linux: msm_vdec_streamon_output refuses rows for field pictures.
        if decode.interlaced && d.linear {
            return Err(Unsupported::Format.into());
        }
        self.plan.admits(decode)?;
        let size = Size {
            width: s.width,
            height: s.height,
        };
        let pixel = Pixel::new(d.linear, decode.deep);
        Ok(Format {
            size,
            crop: visible(s)?,
            pixel,
            bytes: pixel.bytes(size)?,
            pictures: s.outputs,
        })
    }
    /// Revoke every lease after the firmware can no longer reach them.
    pub(crate) fn reset<B: Barrier + ?Sized>(&mut self, b: &B, phase: Phase) {
        self.input.reset(b);
        self.output.reset(b);
        self.streaming = [false; 2];
        self.announced = [false; 2];
        self.flow = Flow::default();
        self.pending = None;
        self.queued = [0; Kind::ALL.len()];
        self.refusal = None;
        self.format = None;
        self.retiring = 0;
        if let Setup::Decode(d) = &self.setup {
            self.sequence = d.initial();
        }
        self.phase = phase;
    }
}
