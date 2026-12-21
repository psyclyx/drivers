//! Validate a complete DMA item while all packet slots still belong
//! to it. A continuation has no header and may be in slot zero.
//! linux: dhd_prot_txstatus_process_aggr_wi, dhd_prot_process_msgbuf_rxcpl.
use super::{Buffer, Device, Poll, Ring, bad};
use crate::{
    Invalid, Result,
    wire::{
        aggregate::{Batch, Header, MAX_TX},
        message::{Cursor, Response},
    },
};
use hw::{Barrier, DmaBuffer, Fence, Mmio};

#[derive(Clone, Copy)]
pub(in crate::device) struct Pending {
    entries: Batch,
    next: Cursor,
}
impl Ring {
    pub(super) const fn batch_slot(self) -> Option<usize> {
        match self {
            Self::Control => None,
            Self::Transmit => Some(0),
            Self::Receive => Some(1),
        }
    }
}
impl<M: Mmio, B: DmaBuffer> Device<'_, M, B> {
    fn check_batch(&self, ring: Ring, mut entries: Batch) -> Result<()> {
        let interfaces = self.layout()?.shared.interfaces();
        let mut ids = [0; MAX_TX as usize];
        let n = entries.count();
        for index in 0..usize::from(n) {
            let r = entries.take().ok_or(Invalid::State)?;
            if (interfaces != 0 && u16::from(r.interface()) >= interfaces)
                || ids[..index].contains(&r.id())
            {
                return Err(bad(&r).into());
            }
            ids[index] = r.id();
            match ring {
                Ring::Transmit => {
                    let (_, id, _) = self.tx_packet(&r)?;
                    let flow = self.flow(id).ok_or_else(|| bad(&r))?;
                    if flow.inflight() < u16::from(n)
                        || flow.key().is_none_or(|k| k.interface != r.interface())
                    {
                        return Err(bad(&r).into());
                    }
                }
                Ring::Receive => {
                    self.inspect_post(&r, Buffer::Receive)?;
                }
                Ring::Control => return Err(Invalid::State.into()),
            }
        }
        Ok(())
    }
    pub(super) fn aggregate(
        &mut self,
        h: &(impl Barrier + ?Sized),
        ring: Ring,
        producer: u16,
        head: &Response,
    ) -> Result<Poll> {
        let setup = self.layout()?;
        let header = Header::parse(setup.limits, head)?;
        let id = ring as u16;
        let (base, depth, length) = setup.arena.ring(id).ok_or(Invalid::State)?;
        let mut next = self.common[id as usize].next(depth);
        let mut tail = Response([0; 40]);
        if header.extended() {
            if next.index == producer {
                return Ok(Poll::Pending);
            }
            let at = base + usize::from(next.index) * length;
            self.dma.sync_for_cpu(at, length);
            self.dma.read_bytes(at, &mut tail.0[..length]);
            h.fence(Fence::DmaRead);
            next = next.next(depth);
        }
        let entries = Batch::new(header, &tail);
        self.check_batch(ring, entries)?;
        self.next_completion(h, ring, Pending { entries, next })
    }
    pub(super) fn next_completion(
        &mut self,
        h: &(impl Barrier + ?Sized),
        ring: Ring,
        mut batch: Pending,
    ) -> Result<Poll> {
        let slot = ring.batch_slot().ok_or(Invalid::State)?;
        let r = batch.entries.take().ok_or(Invalid::State)?;
        let item = match ring {
            Ring::Transmit => self.tx_done(&r)?,
            Ring::Receive => self.post_done(&r, Buffer::Receive)?,
            Ring::Control => return Err(Invalid::State.into()),
        };
        if batch.entries.empty() {
            self.batches[slot] = None;
            let id = ring as u16;
            self.common[id as usize] = batch.next;
            self.publish(h, id, false, batch.next.index)?;
        } else {
            self.batches[slot] = Some(batch);
        }
        Ok(Poll::Item(item))
    }
}
