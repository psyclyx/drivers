//! Snapshot one complete padded frame before returning its storage.
use super::{Lane, advance};
use crate::{Controller, Fault, Invalid, Pair, Result};
use cpif::{Header, frame::MAX_HEADER};
use hw::{Barrier, DmaBuffer, Fence};
use ipc::spans;

impl<D: DmaBuffer> Controller<D> {
    fn read(&self, b: &(impl Barrier + ?Sized), p: Pair, off: u32, dst: &mut [u8]) -> Result<()> {
        let mut done = 0;
        for r in spans(p.rx as usize, off as usize, dst.len()).ok_or(Invalid::Layout)? {
            if r.is_empty() {
                continue;
            }
            let start = (p.buffers + p.tx) as usize + r.start;
            self.mem.ipc.sync_for_cpu(start, r.len());
            b.fence(Fence::DmaRead);
            self.mem
                .ipc
                .read_bytes(start, &mut dst[done..done + r.len()]);
            done += r.len();
        }
        Ok(())
    }
    fn respond(&mut self, lane: Lane) {
        if self.data.requested.contains(lane.request()) {
            self.data.requested = self.data.requested.without(lane.request());
            self.data_notice(lane.response());
        }
    }
    /// Inspect the next frame while keeping its entire payload in the
    /// ring. A malformed length or header leaves ownership unchanged.
    /// Empty queues answer pending ACK requests.
    pub fn peek(&mut self, b: &(impl Barrier + ?Sized), lane: Lane) -> Result<Option<Header>> {
        let avail = self.occupancy(b, lane)?.received as usize;
        if avail == 0 {
            self.respond(lane);
            return Ok(None);
        }
        let p = self.pair(lane)?;
        let mut header = [0; MAX_HEADER];
        let bytes = &mut header[..avail.min(MAX_HEADER)];
        self.read(b, p, self.data.cursors[lane as usize].rx, bytes)?;
        let h = Header::parse(self.cfg.rx, &*bytes).map_err(Fault::Wire)?;
        if h.wire_len() > avail {
            return Err(Fault::Wire(cpif::Error::Length).into());
        }
        if self.class(h.channel()).is_none() {
            return Err(Fault::Channel(h.channel()).into());
        }
        Ok(Some(h))
    }
    pub(crate) fn copy_body(
        &self,
        b: &(impl Barrier + ?Sized),
        lane: Lane,
        h: Header,
        dst: &mut [u8],
    ) -> Result<()> {
        let body = dst
            .get_mut(..h.payload_len())
            .ok_or(Invalid::Buffer(h.payload_len()))?;
        let p = self.pair(lane)?;
        let off = advance(p.rx, self.data.cursors[lane as usize].rx, h.size() as u32);
        self.read(b, p, off, body)
    }
    pub(crate) fn release(
        &mut self,
        b: &(impl Barrier + ?Sized),
        lane: Lane,
        count: u32,
    ) -> Result<()> {
        let p = self.pair(lane)?;
        let start = self.data.cursors[lane as usize].rx;
        let off = advance(p.rx, start, count);
        // Return ownership only after the last CPU read in this slot.
        for r in spans(p.rx as usize, start as usize, count as usize).ok_or(Invalid::Layout)? {
            if !r.is_empty() {
                self.mem
                    .ipc
                    .sync_for_device((p.buffers + p.tx) as usize + r.start, r.len());
            }
        }
        b.fence(Fence::Full);
        self.commit(b, p.cursors + 12, off);
        self.data.cursors[lane as usize].rx = off;
        self.respond(lane);
        Ok(())
    }
    /// Consume one frame and copy only its body. A short output
    /// preserves the frame, including any wrapped header.
    pub fn receive_frame(
        &mut self,
        b: &(impl Barrier + ?Sized),
        lane: Lane,
        dst: &mut [u8],
    ) -> Result<Option<Header>> {
        let Some(h) = self.peek(b, lane)? else {
            return Ok(None);
        };
        self.copy_body(b, lane, h, dst)?;
        self.release(b, lane, h.wire_len() as u32)?;
        Ok(Some(h))
    }
    /// Drop a valid frame without copying it.
    pub fn discard_frame(
        &mut self,
        b: &(impl Barrier + ?Sized),
        lane: Lane,
    ) -> Result<Option<Header>> {
        let Some(h) = self.peek(b, lane)? else {
            return Ok(None);
        };
        self.release(b, lane, h.wire_len() as u32)?;
        Ok(Some(h))
    }
    /// Explicitly resynchronize after a malformed frame by dropping
    /// everything through the sampled CP head. Discard any corresponding
    /// partial message slots as well.
    pub fn discard_queue(&mut self, b: &(impl Barrier + ?Sized), lane: Lane) -> Result<u32> {
        let available = self.occupancy(b, lane)?.received;
        self.release(b, lane, available)?;
        Ok(available)
    }
}
