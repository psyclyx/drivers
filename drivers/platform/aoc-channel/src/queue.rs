//! Fixed-capacity private inbox and peer backpressure.
//! linux: aocc_demux_kthread, aocc_read and aocc_poll.
use crate::{
    Control, Endpoint, Error, Fault, Id, Invalid, Lane, MAX_PAYLOAD, Result, Service, Unsupported,
    error::{ID, LENGTH, STORAGE},
    wire::Message,
};
use hw::Ring;
/// Receive queue hysteresis in complete messages.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Flow {
    /// Send BLOCK at or above this count.
    pub pause: u32,
    /// Send UNBLOCK at or below this count.
    pub resume: u32,
}

impl Flow {
    /// Translate the Linux strict greater-than and less-than comparisons.
    pub const fn linux(threshold: u32) -> Option<Self> {
        if threshold == 0 || threshold == u32::MAX {
            return None;
        }
        Some(Self {
            pause: threshold + 1,
            resume: threshold - 1,
        })
    }
    /// Both thresholds must be reachable in the usable portion of the ring.
    pub const fn valid(self, capacity: u32) -> bool {
        self.resume < self.pause && self.pause <= capacity
    }
}
/// Metadata retained for one datagram.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Info {
    /// Destination.
    pub id: Id,
    /// Queue on which the message arrived.
    pub endpoint: Endpoint,
    /// Explicit wake suppression bit.
    pub non_wake: bool,
    /// Payload length.
    pub bytes: usize,
}

impl Info {
    /// Ask the host to hold a wake lock only on an eligible queue.
    pub const fn wakes(self) -> bool {
        !self.non_wake && matches!(self.endpoint.lane, Lane::Wake)
    }
}
/// Per-channel observations since the last poll.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Readiness {
    /// Complete packets queued.
    pub pending: u32,
    /// Unreported drops.
    pub lost: u32,
    /// Shared-memory notification count delta.
    pub doorbells: u32,
}

/// One complete receive packet. Slot width may be reduced when the
/// protocol guarantees smaller messages.
#[derive(Clone, Copy)]
pub struct Slot<const N: usize = MAX_PAYLOAD> {
    bytes: [u8; N],
    info: Option<Info>,
}
impl<const N: usize> Slot<N> {
    /// Storage initializer.
    pub const EMPTY: Self = Self {
        bytes: [0; N],
        info: None,
    };
}
/// One reusable logical channel. The ring leaves one empty slot.
/// Closing can discard queued messages. Reopening gets a fresh ID.
pub struct Channel<'a, const N: usize = MAX_PAYLOAD> {
    slots: &'a mut [Slot<N>],
    queue: Ring,
    flow: Flow,
    binding: Option<(Id, Endpoint)>,
    blocked: bool,
    pending: Option<(Endpoint, Control)>,
    lost: u32,
    doorbells: Option<u32>,
}
impl<'a, const N: usize> Channel<'a, N> {
    /// Attach an inactive channel to caller-owned packet storage.
    pub fn new(slots: &'a mut [Slot<N>], flow: Flow) -> Result<Self> {
        let len = u32::try_from(slots.len()).map_err(|_| STORAGE)?;
        if len < 2 || !(1..=MAX_PAYLOAD).contains(&N) {
            return Err(STORAGE);
        }
        if !flow.valid(len - 1) {
            return Err(Error::Invalid(Invalid::Flow));
        }
        Ok(Self {
            slots,
            queue: Ring::new(len),
            flow,
            binding: None,
            blocked: false,
            pending: None,
            lost: 0,
            doorbells: None,
        })
    }
    /// Current ID and physical endpoint used at open.
    pub const fn binding(&self) -> Option<(Id, Endpoint)> {
        self.binding
    }
    /// Number of queued packets, excluding reported drops.
    pub const fn queued(&self) -> u32 {
        self.queue.len()
    }
    /// Number of packets dropped since the previous loss report.
    pub const fn lost(&self) -> u32 {
        self.lost
    }
    /// Has a BLOCK been published without a corresponding UNBLOCK?
    pub const fn blocked(&self) -> bool {
        self.blocked
    }
    /// Deferred flow-control command, including the physical queue.
    pub const fn control(&self) -> Option<(Endpoint, Control)> {
        self.pending
    }
    /// Oldest unread packet. Leaves both data and loss reports queued.
    pub fn peek(&self) -> Option<Info> {
        if self.queue.is_empty() {
            return None;
        }
        self.slots[self.queue.head().0 as usize].info
    }
    pub(crate) fn bind(&mut self, id: Id, endpoint: Endpoint) {
        self.clear();
        self.binding = Some((id, endpoint));
    }
    pub(crate) fn clear(&mut self) {
        self.binding = None;
        self.queue.reset();
        self.blocked = false;
        self.pending = None;
        self.lost = 0;
        self.doorbells = None;
    }
    pub(crate) fn sent(&mut self, command: Control) {
        self.pending = None;
        self.blocked = matches!(command, Control::Block(_));
    }
    fn update(&mut self, source: Endpoint) {
        let Some((id, home)) = self.binding else {
            return;
        };
        let n = self.queue.len();
        if n >= self.flow.pause {
            // The Linux demultiplexer blocks on the ingress service.
            if self.blocked {
                self.pending = None;
            } else if self.pending.is_none() {
                self.pending = Some((source, Control::Block(id)));
            }
        } else if n <= self.flow.resume {
            // The read side unblocks via the originally opened service.
            self.pending = self.blocked.then_some((home, Control::Unblock(id)));
        }
    }
    pub(crate) fn push(&mut self, source: Endpoint, m: Message<'_>) -> Option<Info> {
        if m.payload.len() <= N
            && let Some(slot) = self.queue.push()
        {
            let dst = &mut self.slots[slot.0 as usize];
            let info = Info {
                id: m.id,
                endpoint: source,
                non_wake: m.non_wake,
                bytes: m.payload.len(),
            };
            dst.bytes[..info.bytes].copy_from_slice(m.payload);
            dst.info = Some(info);
            self.update(source);
            return Some(info);
        }
        self.lost = self.lost.saturating_add(1);
        None
    }
    pub(crate) fn receive(&mut self, dst: &mut [u8]) -> Result<Option<Info>> {
        if self.lost != 0 {
            return Err(Error::Device(Fault::Loss(core::mem::take(&mut self.lost))));
        }
        let Some(info) = self.peek() else {
            return Ok(None);
        };
        let output = dst.get_mut(..info.bytes).ok_or(LENGTH)?;
        let slot = self.queue.pop().ok_or(ID)?;
        let src = &mut self.slots[slot.0 as usize];
        output.copy_from_slice(&src.bytes[..info.bytes]);
        src.info = None;
        self.update(info.endpoint);
        Ok(Some(info))
    }
    pub(crate) fn watch(&mut self, on: bool, count: u32) -> Result<()> {
        let (_, ep) = self.binding.ok_or(ID)?;
        if ep.service != Service::Usf {
            return Err(Error::Unsupported(Unsupported::Doorbell));
        }
        self.doorbells = on.then_some(count);
        Ok(())
    }
    pub(crate) fn poll(&mut self, count: u32) -> Readiness {
        let delta = if let Some(previous) = self.doorbells {
            self.doorbells = Some(count);
            count.wrapping_sub(previous)
        } else {
            0
        };
        Readiness {
            pending: self.queued(),
            lost: self.lost,
            doorbells: delta,
        }
    }
}
