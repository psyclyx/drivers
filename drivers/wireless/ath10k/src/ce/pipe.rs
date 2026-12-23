//! Single-direction descriptor queue.
use super::{Classifier, Descriptor, Transfer, check, r, read};
use crate::{
    Engine, Fault, Invalid, Profile, Result,
    error::{BUSY, FRAME},
};
use hw::{
    Barrier, ByteSource, ConstShift, DescRing, DmaBuffer, DmaBytes, Fence, Mmio, Segment, Slot,
};

/// Queue position at an ownership handoff. Every API publishes whole
/// transfers before returning, so the tail is also the last doorbell.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PipeState {
    /// Engine, hence direction and staging stride.
    pub engine: Engine,
    /// Descriptor count, including the unused slot.
    pub entries: u16,
    /// First outstanding descriptor.
    pub head: u32,
    /// First unused descriptor.
    pub tail: u32,
}

/// One CE ring. The descriptor array occupies the start of the DMA
/// buffer, followed by equal-size slots in the same order.
pub struct Pipe<D> {
    id: Engine,
    ring: DescRing<D, ConstShift<4>>,
}
impl<D: DmaBuffer> Pipe<D> {
    /// Construct an empty pipe without MMIO or memory traffic.
    pub fn new(buffer: D, id: Engine, entries: u16) -> Result<Self> {
        if entries < 2 || !entries.is_power_of_two() || (id == Engine::Transmit && entries < 4) {
            return Err(Invalid::Ring.into());
        }
        let bytes = usize::from(entries) * (Descriptor::SIZE + id.capacity());
        check(&buffer, bytes, 8)?;
        let ring =
            DescRing::new(buffer, u32::from(entries), ConstShift, 8).map_err(|_| Invalid::Ring)?;
        Ok(Self { id, ring })
    }
    /// Recover a live queue from a matching buffer and position.
    pub fn from_parts(buffer: D, s: PipeState) -> Result<Self> {
        let mut pipe = Self::new(buffer, s.engine, s.entries)?;
        if !pipe.ring.restore(s.head, s.tail, s.tail) {
            return Err(Invalid::Ring.into());
        }
        Ok(pipe)
    }
    /// Current indices without hardware access.
    pub const fn state(&self) -> PipeState {
        PipeState {
            engine: self.id,
            entries: self.ring.size() as u16,
            head: self.ring.head().0,
            tail: self.ring.tail().0,
        }
    }
    pub(super) fn mapping(&self) -> Segment {
        let bytes = self.ring.size() * (Descriptor::SIZE + self.id.capacity()) as u32;
        Segment::new(self.ring.bus_addr(), bytes)
    }
    /// Return all DMA storage. The mapping must stay pinned while the
    /// hardware retains access, including across a software handoff.
    pub fn into_buffer(self) -> D {
        self.ring.into_buffer()
    }
    /// Engine number and direction.
    pub const fn engine(&self) -> Engine {
        self.id
    }
    /// Number of unused source descriptors.
    pub const fn free(&self) -> u32 {
        self.ring.free()
    }
    /// Posted buffers or source descriptors awaiting reclamation.
    pub const fn outstanding(&self) -> u32 {
        self.ring.len()
    }

    // linux: ath10k_ce_init_src_ring and ath10k_ce_init_dest_ring.
    pub(super) fn adopt(&mut self, m: &impl Mmio) -> Result<()> {
        let (rr, wr) = if self.id.source() {
            (r::CURRENT_SRRI, r::SR_WR_INDEX)
        } else {
            (r::CURRENT_DRRI, r::DR_WR_INDEX)
        };
        let head = read(m, rr.at(self.id as usize, r::STRIDE))?;
        let tail = read(m, wr.at(self.id as usize, r::STRIDE))?;
        if head != tail {
            return Err(Fault::Pending(self.id as u8).into());
        }
        if !self.ring.restore(head, head, head) {
            return Err(Fault::Index(self.id as u8, head).into());
        }
        self.ring.zero();
        Ok(())
    }
    pub(super) fn program(&self, m: &impl Mmio) -> Result<()> {
        super::program(
            m,
            self.id as usize,
            self.ring.bus_addr().0,
            self.ring.size(),
            self.id.source().then_some(self.id.capacity() as u32),
        )
    }

    #[inline]
    fn staging(&self, slot: Slot) -> usize {
        self.ring.len_bytes() + slot.offset(self.id.capacity())
    }

    /// Publish a source transfer. Insufficient capacity and bad segments
    /// leave both indices and every descriptor unchanged.
    ///
    /// linux: ath10k_snoc_hif_tx_sg and _ath10k_ce_send_nolock_64.
    #[inline]
    pub fn submit(
        &mut self,
        m: &impl Mmio,
        h: &(impl Barrier + ?Sized),
        tx: Transfer<'_>,
    ) -> Result<()> {
        self.submit_for(m, h, tx, Profile::Ath10k, None)
    }
    #[inline]
    pub(super) fn submit_for(
        &mut self,
        m: &impl Mmio,
        h: &(impl Barrier + ?Sized),
        tx: Transfer<'_>,
        profile: Profile,
        class: Option<Classifier>,
    ) -> Result<()> {
        if !self.id.source() {
            return Err(Invalid::Route.into());
        }
        if self.free() < tx.descriptors() {
            return Err(BUSY);
        }
        let len = tx.header.len().saturating_add(tx.body.len());
        let total = len.saturating_add(tx.prefetch.map_or(0, |s| s.len as usize));
        if len == 0 || total > self.id.capacity() {
            return Err(FRAME);
        }
        let off = self.staging(self.ring.tail());
        let first = Segment::new(self.ring.buffer().bus_addr_at(off), len as u32);
        let first = Descriptor::source(first, tx.metadata, tx.prefetch.is_some())?;
        let last = tx
            .prefetch
            .map(|segment| Descriptor::source(segment, tx.metadata, false))
            .transpose()?;
        let b = self.ring.buffer_mut();
        if !tx.header.is_empty() {
            b.write_bytes(off, tx.header);
        }
        if !tx.body.is_empty() {
            b.write_bytes(off + tx.header.len(), tx.body);
        }
        b.sync_for_device(off, len);
        self.ring
            .push(&first.encode_for(profile, class))
            .ok_or(BUSY)?;
        if let Some(d) = last {
            self.ring.push(&d.encode_for(profile, class)).ok_or(BUSY)?;
        }
        self.ring
            .ring_doorbell(h, m, r::SHADOW_SR_WR_INDEX.at(self.id as usize, 4));
        Ok(())
    }

    pub(super) fn scrub(&mut self, index: u32, len: usize) {
        let off = self.staging(Slot(index));
        let b = self.ring.buffer_mut();
        b.zero(off, len);
        b.sync_for_device(off, len);
    }
    /// Reclaim completed source slots. Only CE4 reads the DDR table.
    /// The HTT packet referenced by a gather remains mapped until the
    /// separate HTT completion.
    ///
    /// linux: ath10k_ce_src_ring_read_index_get.
    #[inline]
    pub fn reclaim(
        &mut self,
        m: &impl Mmio,
        h: &(impl Barrier + ?Sized),
        indices: &impl DmaBuffer,
    ) -> Result<u32> {
        if !self.id.source() {
            return Err(Invalid::Route.into());
        }
        if self.ring.is_empty() {
            return Ok(0);
        }
        let head = if self.id == Engine::Transmit {
            check(indices, super::INDEX_BYTES, 4)?;
            let off = self.id as usize * 4;
            indices.sync_for_cpu(off, 4);
            DmaBytes(indices).u32_at(off) & 0xffff
        } else {
            read(m, r::CURRENT_SRRI.at(self.id as usize, r::STRIDE))?
        };
        let old = self.ring.head().0;
        if head >= self.ring.size() || self.ring.ring().distance(old, head) > self.outstanding() {
            return Err(Fault::Index(self.id as u8, head).into());
        }
        let done = self.ring.ring().distance(old, head);
        if done != 0 {
            h.fence(Fence::DmaRead);
            if !self.ring.set_head(head) {
                return Err(Invalid::Ring.into());
            }
        }
        Ok(done)
    }

    // linux: __ath10k_ce_rx_post_buf_64. Batch the initially vacant slots.
    #[inline]
    pub(super) fn refill(
        &mut self,
        m: &impl Mmio,
        h: &(impl Barrier + ?Sized),
        profile: Profile,
    ) -> Result<()> {
        while !self.ring.is_full() {
            let off = self.staging(self.ring.tail());
            let buffer = self.ring.buffer();
            let d = Descriptor::destination(buffer.bus_addr_at(off))?;
            buffer.sync_for_device(off, self.id.capacity());
            self.ring.push(&d.encode()).ok_or(BUSY)?;
        }
        if self.ring.needs_doorbell() {
            // linux: ce_main.c shadow_dst_wr_ind_addr. The native
            // write index is still used when adopting an idle ring.
            let tail = match profile {
                Profile::Ath10k => r::DR_WR_INDEX.at(self.id as usize, r::STRIDE),
                Profile::Adrastea { .. } => r::SHADOW_DR_WR_INDEX.at(self.id as usize, 4),
            };
            self.ring.ring_doorbell(h, m, tail);
        }
        Ok(())
    }

    // Read the hardware-owned completion length without advancing the
    // ring. A posted destination with a clear length is still in use.
    #[inline]
    pub(super) fn completed(&self, h: &(impl Barrier + ?Sized)) -> Result<Option<u16>> {
        if self.id.source() {
            return Err(Invalid::Route.into());
        }
        if self.ring.is_empty() {
            return Ok(None);
        }
        let off = self.ring.offset(self.ring.head());
        let b = self.ring.buffer();
        // A buffer may read byte by byte, and the target writes meanwhile.
        // Once a part of its length is there, all of it is.
        let length = || {
            b.sync_for_cpu(off, Descriptor::SIZE);
            DmaBytes(b).u16_at(off + 8)
        };
        if length() == 0 {
            return Ok(None);
        }
        h.fence(Fence::DmaRead);
        let bytes = length();
        if usize::from(bytes) > self.id.capacity() {
            return Err(Fault::Transfer(self.id as u8, bytes).into());
        }
        Ok((bytes != 0).then_some(bytes))
    }

    /// Copy at most one completed message and repost a slot. A short
    /// destination leaves the completion available for a retry. An
    /// oversized device report is a transport fault. The device cannot
    /// select the CPU read address by modifying a descriptor.
    ///
    /// linux: _ath10k_ce_completed_recv_next_nolock_64.
    #[inline]
    pub fn receive(
        &mut self,
        m: &impl Mmio,
        h: &(impl Barrier + ?Sized),
        dst: &mut [u8],
    ) -> Result<Option<usize>> {
        self.receive_for(m, h, dst, Profile::Ath10k)
    }

    #[inline]
    pub(super) fn receive_for(
        &mut self,
        m: &impl Mmio,
        h: &(impl Barrier + ?Sized),
        dst: &mut [u8],
        profile: Profile,
    ) -> Result<Option<usize>> {
        let Some(bytes) = self.completed(h)? else {
            return Ok(None);
        };
        h.fence(Fence::DmaRead);
        let n = usize::from(bytes);
        let b = self.ring.buffer();
        let head = self.ring.head();
        let dst = dst.get_mut(..n).ok_or(Invalid::Space)?;
        let off = self.staging(head);
        b.sync_for_cpu(off, n);
        b.read_bytes(off, dst);
        self.ring.pop().ok_or(Invalid::Ring)?;
        self.refill(m, h, profile)?;
        Ok(Some(n))
    }
}
