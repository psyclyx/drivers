//! Shared memory between host and firmware: the queue table, three queues
//! and the failure reason region.
//!
//! The queues themselves are [`vidc_hfi::queue`].
//!
//! linux: `__interface_queues_init` in `cvp_hfi.c`.
use crate::{
    Error, Fault, Invalid, Result,
    packet::{MESSAGE_BYTES, Message, PACKET_WORDS},
    regs as r,
};
use hw::{Barrier, DmaBuffer, Fence, Mmio};
use vidc_hfi::queue::{self, Exchange, Queue};
use video::Arena;

const MIB: usize = 1 << 20;
const PAGE: usize = 4096;
/// Size of the failure reason region.
pub const SFR_BYTES: usize = MIB;
/// Size of the shared region, `ALIGNED_SFR_SIZE`, `ALIGNED_QDSS_SIZE` and the
/// queues rounded to whole mebibytes.
pub const SHARED: usize = (queue::BYTES + SFR_BYTES + PAGE).next_multiple_of(MIB);
/// Failure reason region.
pub const SFR: usize = SHARED - SFR_BYTES;
const MESSAGE_WORDS: usize = MESSAGE_BYTES / 4;
/// Host words for one outgoing and one incoming packet.
pub const SCRATCH_WORDS: usize = PACKET_WORDS + MESSAGE_WORDS;

/// Memory of the transport.
pub struct Buffers<'a, D> {
    /// Region of [`SHARED`] bytes, aligned to 1 MiB.
    pub shared: D,
    /// At least [`SCRATCH_WORDS`] host words. The device never sees them.
    pub scratch: &'a mut [u32],
}
pub(crate) struct Transport<'a, D> {
    queues: Exchange<D>,
    scratch: &'a mut [u32],
    pub(crate) arena: Arena,
    // Words of the message held in the receive part of the scratch.
    held: usize,
}

#[inline]
fn ring_doorbell<B: Barrier + ?Sized>(b: &B, regs: &impl Mmio) {
    b.fence(Fence::DmaWrite);
    // linux: call_iris_op(device, raise_interrupt, device)
    regs.write(r::SOFT_INT, 1);
}
const fn received(e: vidc_hfi::Error) -> Error {
    Error::Device(match e {
        vidc_hfi::Error::Ring => Fault::Ring,
        e => Fault::Packet(e),
    })
}

impl<'a, D: DmaBuffer> Transport<'a, D> {
    pub(crate) fn new(buffers: Buffers<'a, D>) -> Result<Self> {
        let arena = Arena::of(&buffers.shared).map_err(|_| Invalid::Mapping)?;
        if arena.base() == 0
            || arena.bytes() < SHARED as u32
            || !arena.segment().addr.is_aligned(MIB as u64)
            || buffers.scratch.len() < SCRATCH_WORDS
        {
            return Err(Invalid::Mapping.into());
        }
        Ok(Self {
            queues: Exchange::new(buffers.shared, arena.base()).map_err(|_| Invalid::Mapping)?,
            scratch: buffers.scratch,
            arena,
            held: 0,
        })
    }
    pub(crate) fn into_buffers(self) -> Buffers<'a, D> {
        Buffers {
            shared: self.queues.into_memory(),
            scratch: self.scratch,
        }
    }
    pub(crate) fn initialize<B: Barrier + ?Sized>(&mut self, b: &B) {
        self.held = 0;
        self.queues.initialize(b"msm_cvp");
        let d = self.queues.memory_mut();
        d.zero(SFR, PAGE);
        d.write_u32_le(SFR, SFR_BYTES as u32);
        d.sync_for_device(SFR, PAGE);
        b.fence(Fence::DmaWrite);
    }
    pub(crate) fn failure<B: Barrier + ?Sized>(&self, b: &B, dst: &mut [u8]) -> usize {
        let d = self.queues.memory();
        let n = dst.len().min(SFR_BYTES - 4);
        b.fence(Fence::DmaRead);
        if n != 0 {
            d.sync_for_cpu(SFR + 4, n);
        }
        d.read_bytes(SFR + 4, &mut dst[..n]);
        dst[..n].iter().position(|v| *v == 0).unwrap_or(n)
    }
    pub(crate) fn batch<'b, B: Barrier + ?Sized>(
        &'b mut self,
        b: &'b B,
    ) -> Result<Batch<'b, D, B>> {
        Ok(Batch {
            queue: self.queues.batch(b).map_err(received)?,
            scratch: &mut self.scratch[..PACKET_WORDS],
            b,
        })
    }
    fn fetch<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        regs: &impl Mmio,
        q: Queue,
    ) -> Result<Option<usize>> {
        self.held = 0;
        let half = &mut self.scratch[PACKET_WORDS..SCRATCH_WORDS];
        let Some(fetched) = self.queues.fetch(b, q, half).map_err(received)? else {
            return Ok(None);
        };
        if fetched.doorbell {
            ring_doorbell(b, regs);
        }
        Ok(Some(fetched.words))
    }
    /// Hold the next message, replacing the one before.
    pub(crate) fn receive<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        regs: &impl Mmio,
    ) -> Result<Option<Message<'_>>> {
        let Some(words) = self.fetch(b, regs, Queue::Message)? else {
            return Ok(None);
        };
        self.held = words;
        Ok(Some(Message::parse(self.message())?))
    }
    /// The words of the message held since the last [`Self::receive`].
    pub(crate) fn message(&self) -> &[u32] {
        &self.scratch[PACKET_WORDS..PACKET_WORDS + self.held]
    }
    /// Copy one log line and return its full length. This drops the held
    /// message. linux: `__flush_debug_queue`.
    pub(crate) fn log<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        regs: &impl Mmio,
        dst: &mut [u8],
    ) -> Result<Option<usize>> {
        // Header with size, type, level, length and a time stamp.
        const LINE: usize = 6;
        let Some(words) = self.fetch(b, regs, Queue::Debug)? else {
            return Ok(None);
        };
        let line = &self.scratch[PACKET_WORDS..PACKET_WORDS + words];
        Ok(Some(queue::text(line.get(LINE..).unwrap_or(&[]), dst)))
    }
}

/// Packets published together, so a batch that does not fit leaves no trace.
pub(crate) struct Batch<'a, D, B: ?Sized> {
    queue: queue::Batch<'a, D, B>,
    scratch: &'a mut [u32],
    b: &'a B,
}
impl<D: DmaBuffer, B: Barrier + ?Sized> Batch<'_, D, B> {
    /// Add one packet of up to [`PACKET_WORDS`] built from parts. `edit` may
    /// change what comes after the first part.
    #[inline]
    pub(crate) fn build(
        &mut self,
        head: &[u32],
        tail: &[u32],
        edit: impl FnOnce(&mut [u32]),
    ) -> Result<()> {
        let (first, rest) = self
            .scratch
            .split_at_mut_checked(head.len())
            .ok_or(Invalid::Packet)?;
        let second = rest.get_mut(..tail.len()).ok_or(Invalid::Packet)?;
        first.copy_from_slice(head);
        second.copy_from_slice(tail);
        edit(second);
        let words = &self.scratch[..head.len() + tail.len()];
        self.queue.push(words).map_err(|e| match e {
            vidc_hfi::Error::Ring => Error::Device(Fault::Ring),
            vidc_hfi::Error::Space => Error::Invalid(Invalid::Full),
            _ => Error::Invalid(Invalid::Packet),
        })
    }
    pub(crate) fn send(&mut self, words: &[u32]) -> Result<()> {
        self.build(words, &[], |_| {})
    }
    #[inline]
    pub(crate) fn commit(self, regs: &impl Mmio) {
        if self.queue.commit() {
            ring_doorbell(self.b, regs);
        }
    }
}
