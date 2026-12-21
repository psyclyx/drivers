//! Page-backed downlink. linux: ipa_dp.c handle_page_completion,
//! handle_skb_completion and GSI_CHAN_EVT_EOB.
use super::{Buffer, Data, Delivery, Frame, Phase};
use crate::{Direction, Fault, Invalid, Pipe, Result};
use core::mem;
use hw::{Barrier, ByteSource, DmaBuffer, Mmio};
use qcom_gsi::{Code, QueueState, Queues};

/// GSI virtual receiver queues 0..3 and the default queue.
pub const VECTORS: usize = 5;
/// Receive completion policy, selected independently for each lane.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Mode {
    /// Each successful event is a complete LAN buffer.
    Lan,
    /// Drop an ordinary WAN transfer split across buffers, through EOT.
    Single,
    /// Assemble WAN pages through EOT independently per virtual channel.
    Pages {
        /// Posted bytes in each page.
        bytes: u16,
        /// Maximum logical aggregate, including transport overhead.
        limit: u32,
    },
}
impl Mode {
    fn check(self, pipe: Pipe) -> Result<()> {
        let Direction::Receive(rx) = pipe.local()?.direction else {
            return Err(Invalid::Direction.into());
        };
        if let Self::Pages { bytes, limit } = self {
            if bytes == 0 || limit < u32::from(bytes) {
                return Err(Invalid::Capacity.into());
            }
            if let Some(a) = rx.aggregation
                && u32::from(a.capacity().ok_or(Invalid::Aggregation)?) > limit
            {
                return Err(Invalid::Aggregation.into());
            }
        }
        Ok(())
    }
    fn terminal(self, code: Code) -> bool {
        self == Self::Lan || code != Code::Buffer
    }
}

/// Reason the logical transfer must be discarded.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum DropReason {
    /// GSI reported a terminal error.
    Completion(Code),
    /// Missing byte count. Unreported DMA bytes remain inaccessible.
    Empty,
    /// Split transfer in single-buffer mode.
    Split,
    /// Aggregate exceeds its byte budget.
    Oversize,
    /// Another page is required but all pool slots are held.
    Exhausted,
    /// Trailing fragment of a previously discarded transfer.
    Trailing,
}
/// One logical transfer or discarded prefix. An indication stays
/// current until [`Pages::release`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Message {
    /// Last event in this indication.
    pub last: Delivery,
    /// Number of slots to recycle.
    pub pages: usize,
    /// Valid bytes, zero for a discarded transfer.
    pub bytes: usize,
    /// The host must drop the entire indication when set.
    pub dropped: Option<DropReason>,
}
/// Progress from one consumed GSI event.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Step {
    /// One more page queued for this channel and vector.
    More(Delivery),
    /// Complete packet, aggregate or rejected prefix.
    Ready(Message),
}

#[derive(Clone, Copy, Debug, Default)]
struct Chain {
    first: usize,
    last: usize,
    count: usize,
    bytes: usize,
    skip: bool,
}
impl Chain {
    fn reason(&self, d: Delivery, mode: Mode, full: bool) -> Option<DropReason> {
        if self.skip {
            return Some(DropReason::Trailing);
        }
        if !d.code.success() {
            return Some(DropReason::Completion(d.code));
        }
        if d.length == 0 {
            return Some(DropReason::Empty);
        }
        if d.code == Code::Buffer && mode == Mode::Single {
            return Some(DropReason::Split);
        }
        if let Mode::Pages { limit, .. } = mode
            && self
                .bytes
                .checked_add(usize::from(d.length))
                .is_none_or(|n| n > limit as usize)
        {
            return Some(DropReason::Oversize);
        }
        if full && !mode.terminal(d.code) {
            return Some(DropReason::Exhausted);
        }
        None
    }
}
/// Receive engine retaining each fragment through end of transfer.
/// Its bounded per-lane cursors never contain packet bytes.
#[must_use]
pub struct Pages<'a, 'b, M, D, const N: usize = 1> {
    data: Data<'a, 'b, M, D, N>,
    modes: [Mode; N],
    pending: [[Chain; VECTORS]; N],
    ready: Option<(Message, usize)>,
    held: usize,
}
impl<'a, 'b, M: Mmio, D: DmaBuffer, const N: usize> Pages<'a, 'b, M, D, N> {
    /// Validate all channels and take independent receive buffers.
    /// Reserve enough slots and event credits for all interleaved flows.
    pub fn new(
        queue: Queues<'a, M, D, N>,
        pipes: [Pipe; N],
        buffers: &'b mut [Buffer<D>],
        modes: [Mode; N],
    ) -> Result<Self> {
        for (mode, pipe) in modes.into_iter().zip(pipes) {
            mode.check(pipe)?;
        }
        Ok(Self {
            data: Data::new(queue, pipes, buffers)?,
            modes,
            pending: [[Chain::default(); VECTORS]; N],
            ready: None,
            held: 0,
        })
    }
    /// Queue setup, retention, reset or release. Use this owner exclusively
    /// for transfer submission, completions and cancellation.
    pub fn queue_mut(&mut self) -> &mut Queues<'a, M, D, N> {
        self.data.queue_mut()
    }
    /// Count completed slots waiting for a terminal event or release.
    pub const fn held(&self) -> usize {
        self.held
    }
    /// A slot is available only when neither GSI nor a message owns it.
    pub fn available(&self, slot: usize) -> bool {
        self.data.available(slot)
    }
    /// Publish a page or one complete receive allocation.
    pub fn post(&mut self, h: &impl Barrier, lane: usize, slot: usize) -> Result<()> {
        if let Mode::Pages { bytes, limit } = *self.modes.get(lane).ok_or(Invalid::Channel)? {
            self.data
                .stage_packet(lane, slot, usize::from(bytes), true, None, Some(limit))?;
            self.data.publish(h, lane)?;
            return Ok(());
        }
        self.data.post(h, lane, slot)
    }
    /// Poll one event. Continue after [`Step::More`] even when other
    /// vectors are active. Release a [`Step::Ready`] indication before
    /// polling again, including discarded and failed indications.
    pub fn poll(&mut self, h: &impl Barrier) -> Result<Option<Step>> {
        if self.ready.is_some() {
            return Err(Invalid::Busy.into());
        }
        let Some(d) = self.data.poll(h)? else {
            return Ok(None);
        };
        let mode = self.modes[d.lane];
        let index = d.vector.map_or(VECTORS - 1, usize::from);
        let path = self.pending[d.lane].get_mut(index).ok_or(Fault::Mismatch)?;
        self.held += 1;
        let reason = path.reason(d, mode, self.held == self.data.buffers.len());
        if path.count == 0 {
            path.first = d.slot;
        } else {
            let Phase::Page { next, .. } = &mut self.data.buffers[path.last].phase else {
                return Err(Fault::Mismatch.into());
            };
            *next = d.slot;
        }
        self.data.buffers[d.slot].phase = Phase::Page {
            length: d.length,
            next: d.slot,
        };
        path.last = d.slot;
        path.count += 1;
        if reason.is_none() {
            path.bytes += usize::from(d.length);
            if !mode.terminal(d.code) {
                return Ok(Some(Step::More(d)));
            }
        }
        let chain = mem::take(path);
        path.skip = !mode.terminal(d.code);
        let msg = Message {
            last: d,
            pages: chain.count,
            bytes: if reason.is_some() { 0 } else { chain.bytes },
            dropped: reason,
        };
        self.ready = Some((msg, chain.first));
        Ok(Some(Step::Ready(msg)))
    }
    /// Current indication.
    pub const fn ready(&self) -> Option<Message> {
        match self.ready {
            Some((msg, _)) => Some(msg),
            None => None,
        }
    }
    /// Borrow a complete, successful message across DMA pages.
    pub fn packet(&self) -> Result<Packet<'_, D>> {
        let (msg, first) = self.ready.ok_or(Invalid::State)?;
        if msg.dropped.is_some() {
            return Err(Invalid::Slot.into());
        }
        Ok(Packet {
            buffers: self.data.buffers,
            first,
            pages: msg.pages,
            bytes: msg.bytes,
        })
    }
    /// Release every slot in wire order, returning its index to the host.
    /// Repost only after this call returns. Out-of-order GCI events may
    /// delay descriptor reuse beyond completion of a particular slot.
    pub fn release(&mut self, mut recycle: impl FnMut(usize)) -> Result<()> {
        let (msg, mut at) = self.ready.ok_or(Invalid::State)?;
        for _ in 0..msg.pages {
            let Phase::Page { next, .. } = self.data.buffers[at].phase else {
                return Err(Fault::Mismatch.into());
            };
            self.data.buffers[at].phase = Phase::Free;
            recycle(at);
            at = next;
        }
        self.held -= msg.pages;
        self.ready = None;
        Ok(())
    }
    /// After GSI reset or release, discard unfinished chains, unconsumed
    /// messages and abandoned descriptors. Recycle every owned slot once.
    pub fn discard(&mut self, mut recycle: impl FnMut(usize)) -> Result<()> {
        if !matches!(
            self.data.queue().state(),
            QueueState::Released | QueueState::Ready
        ) {
            return Err(Invalid::State.into());
        }
        while let Some(slot) = self.data.cancelled()? {
            recycle(slot);
        }
        for (slot, b) in self.data.buffers.iter_mut().enumerate() {
            if matches!(b.phase, Phase::Page { .. }) {
                b.phase = Phase::Free;
                recycle(slot);
            }
        }
        self.pending = [[Chain::default(); VECTORS]; N];
        self.held = 0;
        self.ready = None;
        Ok(())
    }
    /// Recover the queue and buffers after confirmed release and discard.
    pub fn into_buffers(self) -> (Queues<'a, M, D, N>, &'b mut [Buffer<D>]) {
        self.data.into_buffers()
    }
}

mod packet;
pub use packet::{Packet, Parts};
#[cfg(kani)]
#[kani::proof]
fn page_budget() {
    let path = Chain {
        bytes: kani::any(),
        skip: kani::any(),
        ..Chain::default()
    };
    let limit = kani::any();
    let mode = Mode::Pages { bytes: 512, limit };
    let d = Delivery {
        lane: 0,
        endpoint: 0,
        fragments: 1,
        slot: 0,
        length: kani::any(),
        vector: None,
        code: if kani::any() { Code::Buffer } else { Code::End },
    };
    let full = kani::any();
    if path.reason(d, mode, full).is_none() {
        assert!(!path.skip && d.length > 0);
        assert!(path.bytes + usize::from(d.length) <= limit as usize);
        if full {
            assert!(mode.terminal(d.code));
        }
    }
}
