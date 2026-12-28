//! Shared memory between host and firmware: the queue table, three queues,
//! the register window table and the failure reason page.
//!
//! The queues themselves are [`vidc_hfi::queue`]. This module adds the
//! messages of the second generation and the two pages behind the queues.
//!
//! linux: `venus_hfi_queue.c`.
use crate::{Error, Fault, Invalid, Result, regs as r};
use hw::{Barrier, DmaBuffer, Fence, Mmio};
use vidc_hfi::{
    gen2::{MESSAGE_BYTES, Message, Request, Writer},
    queue::{self, Exchange, Queue},
};
use video::Arena;

/// Size of each auxiliary page.
pub const PAGE: usize = 4096;
/// Size of the shared region, `SHARED_QSIZE`.
pub const SHARED: usize = (queue::BYTES + 2 * PAGE).next_multiple_of(1 << 20);
/// Register window table.
pub const WINDOWS: usize = SHARED - 2 * PAGE;
/// Failure reason page.
pub const SFR: usize = SHARED - PAGE;
const MESSAGE_WORDS: usize = MESSAGE_BYTES as usize / 4;
/// Host words for one outgoing and one incoming message.
pub const SCRATCH_WORDS: usize = 2 * MESSAGE_WORDS;

/// Register range the caller mapped into the firmware address space.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Window {
    /// Which registers.
    pub kind: WindowKind,
    /// Device address of the mapping.
    pub address: u32,
    /// Mapped bytes.
    pub bytes: u32,
}
/// Register ranges the firmware reads directly. The value is the word index
/// in the window table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum WindowKind {
    /// Always-on power registers.
    AlwaysOn = 11,
    /// Inter-processor fence registers.
    Fence = 19,
    /// Global timer.
    Timer = 21,
}

/// Memory of the transport.
pub struct Buffers<'a, D> {
    /// Region of [`SHARED`] bytes, page aligned.
    pub shared: D,
    /// At least [`SCRATCH_WORDS`] host words. The device never sees them.
    pub scratch: &'a mut [u32],
}
pub(crate) struct Transport<'a, D> {
    queues: Exchange<D>,
    scratch: &'a mut [u32],
    pub(crate) arena: Arena,
    // Numbers of the next message and packet.
    next: [u32; 2],
    // Words of the message held in the receive half of the scratch.
    held: usize,
}

#[inline]
fn ring_doorbell<B: Barrier + ?Sized>(b: &B, regs: &impl Mmio) {
    b.fence(Fence::DmaWrite);
    // linux: __raise_interrupt_iris4
    regs.write(r::SOFT_INT, 1);
}
const fn received(e: vidc_hfi::Error) -> Error {
    Error::Device(match e {
        vidc_hfi::Error::Ring => Fault::Ring,
        e => Fault::Packet(e),
    })
}
const fn refused(e: vidc_hfi::Error) -> Error {
    match e {
        vidc_hfi::Error::Ring => Error::Device(Fault::Ring),
        vidc_hfi::Error::Space => Error::Invalid(Invalid::Full),
        e => Error::Invalid(Invalid::Command(e)),
    }
}

impl<'a, D: DmaBuffer> Transport<'a, D> {
    pub(crate) fn new(buffers: Buffers<'a, D>, windows: &[Window]) -> Result<Self> {
        let arena = Arena::of(&buffers.shared).map_err(Invalid::Video)?;
        if arena.base() == 0
            || arena.bytes() < SHARED as u32
            || !arena.segment().addr.is_aligned(PAGE as u64)
            || buffers.scratch.len() < SCRATCH_WORDS
        {
            return Err(Invalid::Mapping.into());
        }
        if windows.iter().enumerate().any(|(i, w)| {
            w.address == 0 || w.bytes == 0 || windows[..i].iter().any(|v| v.kind == w.kind)
        }) {
            return Err(Invalid::Config.into());
        }
        Ok(Self {
            queues: Exchange::new(buffers.shared, arena.base()).map_err(|_| Invalid::Mapping)?,
            scratch: buffers.scratch,
            arena,
            next: [0; 2],
            held: 0,
        })
    }
    pub(crate) fn into_buffers(self) -> Buffers<'a, D> {
        Buffers {
            shared: self.queues.into_memory(),
            scratch: self.scratch,
        }
    }
    /// linux: `venus_hfi_queue_init`.
    pub(crate) fn initialize<B: Barrier + ?Sized>(&mut self, b: &B, windows: &[Window]) {
        self.held = 0;
        self.queues.initialize(b"msm_v4l2_vidc");
        let d = self.queues.memory_mut();
        d.zero(WINDOWS, 2 * PAGE);
        // Version of the window table.
        d.write_u32_le(WINDOWS, 1);
        for w in windows {
            let at = WINDOWS + 4 * w.kind as usize;
            d.write_u32_le(at, w.address);
            d.write_u32_le(at + 4, w.bytes);
        }
        d.write_u32_le(SFR, PAGE as u32);
        d.sync_for_device(WINDOWS, 2 * PAGE);
        b.fence(Fence::DmaWrite);
    }
    pub(crate) fn failure<B: Barrier + ?Sized>(&self, b: &B, dst: &mut [u8]) -> Result<usize> {
        let d = self.queues.memory();
        b.fence(Fence::DmaRead);
        d.sync_for_cpu(SFR, PAGE);
        let len = d.read_u32_le(SFR) as usize;
        if !(4..=PAGE).contains(&len) {
            return Err(Fault::Ring.into());
        }
        let n = dst.len().min(len - 4);
        d.read_bytes(SFR + 4, &mut dst[..n]);
        Ok(dst[..n].iter().position(|v| *v == 0).unwrap_or(n))
    }
    pub(crate) fn batch<'b, B: Barrier + ?Sized>(
        &'b mut self,
        b: &'b B,
    ) -> Result<Batch<'b, D, B>> {
        Ok(Batch {
            queue: self.queues.batch(b).map_err(received)?,
            scratch: &mut self.scratch[..MESSAGE_WORDS],
            ids: &mut self.next,
            b,
        })
    }
    // Copy the next entry of a firmware queue into one half of the scratch.
    fn fetch<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        regs: &impl Mmio,
        q: Queue,
        half: usize,
    ) -> Result<Option<usize>> {
        let half = &mut self.scratch[half..half + MESSAGE_WORDS];
        let Some(fetched) = self.queues.fetch(b, q, half).map_err(received)? else {
            return Ok(None);
        };
        if fetched.doorbell {
            ring_doorbell(b, regs);
        }
        Ok(Some(fetched.words))
    }
    /// Hold the next message, replacing the one before.
    pub(crate) fn receive<B: Barrier + ?Sized>(&mut self, b: &B, regs: &impl Mmio) -> Result<bool> {
        self.held = 0;
        let Some(words) = self.fetch(b, regs, Queue::Message, MESSAGE_WORDS)? else {
            return Ok(false);
        };
        self.held = words;
        self.message().map_err(Fault::Packet)?;
        Ok(true)
    }
    /// The message held since the last successful [`Self::receive`].
    pub(crate) fn message(&self) -> vidc_hfi::Result<Message<'_>> {
        Message::parse(&self.scratch[MESSAGE_WORDS..MESSAGE_WORDS + self.held])
    }
    /// Copy one log line and return its full length.
    /// linux: `__flush_debug_queue`.
    pub(crate) fn log<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        regs: &impl Mmio,
        dst: &mut [u8],
    ) -> Result<Option<usize>> {
        // Header with the size, a level and two reserved words.
        const LINE: usize = 4;
        let Some(words) = self.fetch(b, regs, Queue::Debug, 0)? else {
            return Ok(None);
        };
        Ok(Some(queue::text(
            self.scratch[..words].get(LINE..).unwrap_or(&[]),
            dst,
        )))
    }
}

/// Messages published together, so a batch that does not fit leaves no
/// trace.
pub(crate) struct Batch<'a, D, B: ?Sized> {
    queue: queue::Batch<'a, D, B>,
    scratch: &'a mut [u32],
    ids: &'a mut [u32; 2],
    b: &'a B,
}
impl<D: DmaBuffer, B: Barrier + ?Sized> Batch<'_, D, B> {
    /// One message with one packet, as the vendor driver sends everything
    /// but the system initialization.
    #[inline]
    pub(crate) fn send(&mut self, session: u32, request: Request<'_>) -> Result<()> {
        self.message(session, &[request])
    }
    pub(crate) fn message(&mut self, session: u32, requests: &[Request<'_>]) -> Result<()> {
        let [id, packet] = *self.ids;
        let mut w = Writer::new(self.scratch, session, id, packet).map_err(Invalid::Command)?;
        for request in requests {
            w.push(*request).map_err(Invalid::Command)?;
        }
        let next = w.next();
        self.queue.push(w.words()).map_err(refused)?;
        *self.ids = [id.wrapping_add(1), next];
        Ok(())
    }
    #[inline]
    pub(crate) fn commit(self, regs: &impl Mmio) {
        if self.queue.commit() {
            ring_doorbell(self.b, regs);
        }
    }
}
