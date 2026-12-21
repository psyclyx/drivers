//! Chained transmit data. linux: ipa3_tx_dp and ipa3_send.
use super::{Buffer, Data, Phase};
use crate::{Fault, Invalid, Result, error::engine};
use hw::{Barrier, DmaBuffer, Mmio, Segment};
use qcom_gsi::{Part, Pending, Prefetch};

/// One contiguous range from a packet-pool slot. Each fragment of a
/// packet holds an exclusive lease on a distinct slot until completion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fragment {
    /// Index in the supplied packet pool.
    pub slot: usize,
    /// First byte to transmit.
    pub offset: usize,
    /// Nonzero byte count.
    pub length: u16,
}
impl Fragment {
    /// Construct a fragment starting at a byte offset within a slot.
    pub const fn new(slot: usize, offset: usize, length: u16) -> Self {
        Self {
            slot,
            offset,
            length,
        }
    }
    fn bounds(self, capacity: usize, used: u16) -> Option<u16> {
        if self.length == 0
            || self.offset > capacity
            || usize::from(self.length) > capacity - self.offset
        {
            return None;
        }
        used.checked_add(self.length)
    }
    fn next(self, tail: &[Self]) -> usize {
        tail.first().map_or(self.slot, |x| x.slot)
    }
}

const fn limit(tlvs: u8, prefetch: Prefetch, threshold: u8) -> u8 {
    let available = match prefetch {
        Prefetch::Smart | Prefetch::Free => tlvs.saturating_sub(threshold),
        Prefetch::Escape | Prefetch::Normal => tlvs,
    };
    // ipa3_tx_dp reserves two extra descriptors before deciding to
    // linearize. A single ordinary data descriptor remains usable.
    if available < 3 { 1 } else { available - 2 }
}
impl<M: Mmio, D: DmaBuffer, const N: usize> Data<'_, '_, M, D, N> {
    /// Linux uplink limit including the first fragment. Smart and free
    /// prefetch reserve their threshold in addition to the two spare TREs.
    pub fn fragment_limit(&self, lane: usize) -> Result<u8> {
        if !self.pipe(lane)?.transmit() {
            return Err(Invalid::Direction.into());
        }
        let c = self.queue.channel(lane).ok_or(Invalid::Channel)?;
        Ok(limit(c.tlvs, c.prefetch, c.threshold))
    }
    fn gather_parts(&self, lane: usize, fragments: &[Fragment], parts: &mut [Part]) -> Result<()> {
        if fragments.is_empty() || fragments.len() > usize::from(self.fragment_limit(lane)?) {
            return Err(Invalid::Capacity.into());
        }
        let mut total = 0;
        for (i, (&f, part)) in fragments.iter().zip(parts.iter_mut()).enumerate() {
            let b = self.buffers.get(f.slot).ok_or(Invalid::Slot)?;
            if b.submitted() || fragments[..i].iter().any(|g| g.slot == f.slot) {
                return Err(Invalid::Busy.into());
            }
            total = f.bounds(b.dma.len(), total).ok_or(Invalid::Capacity)?;
            *part = Part::Data(Segment::new(
                b.dma.bus_addr_at(f.offset),
                u32::from(f.length),
            ));
        }
        self.queue.validate(lane, parts).map_err(engine)
    }
    /// Stage one nonempty packet across previously filled slots. The sum
    /// of fragment lengths must fit in the 16-bit IPA packet length. Supply
    /// one scratch entry per fragment. No descriptor or ownership changes
    /// on admission failure. Publish independently to batch packets.
    pub fn stage_gather(
        &mut self,
        lane: usize,
        fragments: &[Fragment],
        scratch: &mut [Part],
        interrupt: bool,
    ) -> Result<()> {
        let parts = scratch
            .get_mut(..fragments.len())
            .ok_or(Invalid::Capacity)?;
        self.gather_parts(lane, fragments, parts)?;
        for f in fragments {
            self.buffers[f.slot]
                .dma
                .sync_for_device(f.offset, usize::from(f.length));
        }
        self.queue
            .stage(lane, parts, fragments[0].slot as u64, interrupt)
            .map_err(engine)?;
        for (i, &f) in fragments.iter().enumerate() {
            self.buffers[f.slot].phase = Phase::Submitted {
                lane,
                length: f.length,
                next: f.next(&fragments[i + 1..]),
            };
        }
        Ok(())
    }
    /// Publish a gathered packet with one GSI transaction, completion and
    /// interrupt. The returned slot on completion or cancellation identifies
    /// the first fragment. All other slots are released with it.
    pub fn send_gather(
        &mut self,
        b: &impl Barrier,
        lane: usize,
        fragments: &[Fragment],
        scratch: &mut [Part],
    ) -> Result<()> {
        self.stage_gather(lane, fragments, scratch, true)?;
        self.publish(b, lane)?;
        Ok(())
    }
    pub(super) fn release(&mut self, tx: Pending) -> Result<(usize, usize)> {
        let head = usize::try_from(tx.tag).map_err(|_| Fault::Mismatch)?;
        let (lane, _, _) = lease(self.buffers, head)?;
        let pipe = self.pipes[lane];
        if tx.channel != pipe.channel || tx.entries == 0 || !pipe.transmit() && tx.entries != 1 {
            return Err(Fault::Mismatch.into());
        }
        // Check the complete chain before freeing even its first slot.
        let mut slot = head;
        let mut total = 0;
        for i in 0..tx.entries {
            let (owner, bytes, next) = lease(self.buffers, slot)?;
            if lane != owner || (i + 1 == tx.entries) != (slot == next) {
                return Err(Fault::Mismatch.into());
            }
            total += u32::from(bytes);
            slot = next;
        }
        if tx.bytes != total {
            return Err(Fault::Mismatch.into());
        }
        if !pipe.transmit() {
            self.buffers[head].dma.sync_for_cpu(0, total as usize);
        }
        slot = head;
        for _ in 0..tx.entries {
            let (_, _, next) = lease(self.buffers, slot)?;
            self.buffers[slot].phase = Phase::Free;
            slot = next;
        }
        Ok((lane, head))
    }
}
fn lease<D>(buffers: &[Buffer<D>], slot: usize) -> Result<(usize, u16, usize)> {
    let Phase::Submitted { lane, length, next } = buffers.get(slot).ok_or(Fault::Mismatch)?.phase
    else {
        return Err(Fault::Mismatch.into());
    };
    Ok((lane, length, next))
}

#[cfg(kani)]
#[kani::proof]
fn fragments() {
    let f = Fragment::new(0, kani::any(), kani::any());
    let capacity = kani::any();
    let used = kani::any();
    if let Some(total) = f.bounds(capacity, used) {
        assert!(f.offset + usize::from(f.length) <= capacity && total > used);
        assert_eq!(total - used, f.length);
    }
}
#[cfg(kani)]
#[kani::proof]
fn descriptor_limit() {
    let n: u8 = kani::any();
    let reserve: u8 = kani::any();
    let threshold = limit(n, Prefetch::Smart, reserve);
    if threshold > 1 {
        assert_eq!(threshold + reserve + 2, n);
    }
    assert!(limit(n, Prefetch::Normal, reserve) >= threshold);
}
