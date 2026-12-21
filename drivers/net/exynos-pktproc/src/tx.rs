//! Uplink staging and commit.
//!
//! linux: pktproc_send_pkt_to_cp, pktproc_ul_update_fore_ptr,
//! pktproc_tx_timer_func and net_io_device.c is_tcp_ack.
use crate::{
    Controller, Fault, Geometry, Invalid, Result, Uplink,
    wire::{advance, distance},
};
use cpif::pktproc::{FORE, REAR, Tx};
use hw::{Barrier, DmaBuffer, Segment};

/// Occupancy snapshot. One ring entry remains empty at all times.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Space {
    /// Slots ready to fill.
    pub free: u32,
    /// Prepared but not yet published.
    pub staged: u32,
    /// Published and not yet consumed.
    pub pending: u32,
}
#[derive(Clone, Copy, Default)]
pub(crate) struct TxState {
    pub(crate) rear: u32,
    pub(crate) published: u32,
    pub(crate) done: u32,
}
impl TxState {
    pub(crate) fn observe(&mut self, rear: u32, count: u32) -> Result<Space> {
        if distance(self.rear, rear, count) > distance(self.rear, self.published, count) {
            return Err(Fault::Cursor(rear).into());
        }
        self.rear = rear;
        Ok(Space {
            free: count - 1 - distance(rear, self.done, count),
            staged: distance(self.published, self.done, count),
            pending: distance(rear, self.published, count),
        })
    }
}
impl<D: DmaBuffer> Controller<D> {
    fn uplink(&self, index: u8) -> Result<(Uplink, Geometry)> {
        self.running()?;
        self.config
            .tx
            .zip(self.layout.tx(index))
            .ok_or_else(|| Invalid::Queue(index).into())
    }
    /// Choose the normal queue or the high-priority pure TCP ACK queue.
    /// A two-queue interface without ACK restriction uses queue 1 by
    /// default. Call [`Self::stage`] directly to request another class.
    pub fn select_tx(&self, packet: &[u8]) -> Result<u8> {
        let (tx, _) = self.uplink(0)?;
        Ok(u8::from(
            tx.queues > 1 && !(tx.ack_only && raw_ip::is_tcp_ack(packet)),
        ))
    }
    /// Observe the modem cursor and reject movement into unpublished slots.
    pub fn tx_space(&mut self, b: &(impl Barrier + ?Sized), index: u8) -> Result<Space> {
        let (_, q) = self.uplink(index)?;
        let rear = self.observe(b, q.info as usize + REAR, q.count)?;
        self.up[usize::from(index)].observe(rear, q.count)
    }
    /// Next caller-fillable slot. The segment excludes negotiated padding.
    /// Use [`Self::stage_slot`] with a length no greater than this capacity.
    pub fn tx_slot(&mut self, b: &(impl Barrier + ?Sized), index: u8) -> Result<Option<Segment>> {
        let (_, q) = self.uplink(index)?;
        if self.tx_space(b, index)?.free == 0 {
            return Ok(None);
        }
        let state = self.up[usize::from(index)];
        Ok(Some(Segment::new(
            self.mem.bus_addr_at(q.buffer(state.done)),
            u32::from(q.limit),
        )))
    }
    fn check_tx(&self, index: u8, channel: u8, len: usize) -> Result<(Uplink, Geometry)> {
        let (tx, q) = self.uplink(index)?;
        if !self.config.accepts(channel) {
            return Err(Invalid::Channel(channel).into());
        }
        if len == 0 || len > usize::from(q.limit) {
            return Err(Invalid::Length(len).into());
        }
        Ok((tx, q))
    }
    fn describe(
        &mut self,
        tx: Uplink,
        q: Geometry,
        index: u8,
        channel: u8,
        len: usize,
    ) -> Result<()> {
        let cursor = &mut self.up[usize::from(index)];
        let off = q.buffer(cursor.done);
        let desc = Tx::single(self.config.base + off as u64, channel, len, tx.padding)
            .map_err(Fault::Wire)?;
        let encoded = desc.encode().map_err(Fault::Wire)?;
        // CP_PADDING is included in the hardware size. Never expose
        // stale bytes from an earlier occupant of the same slot.
        if tx.padding {
            self.mem.zero(off + len, tx.extra() as usize);
        }
        self.mem.sync_for_device(off, desc.length as usize);
        let address = q.descriptor(cursor.done);
        self.mem.write_bytes(address, &encoded);
        self.mem.sync_for_device(address, encoded.len());
        cursor.done = advance(cursor.done, 1, q.count);
        Ok(())
    }
    /// Queue an already-filled shared slot. Use the segment returned by
    /// [`Self::tx_slot`] with the number of actual payload bytes.
    pub fn stage_slot(
        &mut self,
        b: &(impl Barrier + ?Sized),
        index: u8,
        channel: u8,
        packet: Segment,
    ) -> Result<()> {
        let (tx, q) = self.check_tx(index, channel, packet.len as usize)?;
        let slot = self.tx_slot(b, index)?.ok_or(Invalid::Segment)?;
        if slot.addr != packet.addr {
            return Err(Invalid::Segment.into());
        }
        self.describe(tx, q, index, channel, packet.len as usize)
    }
    /// Copy one payload to the next fixed slot. False means a full ring
    /// without any partial insertion.
    pub fn stage(
        &mut self,
        b: &(impl Barrier + ?Sized),
        index: u8,
        channel: u8,
        bytes: &[u8],
    ) -> Result<bool> {
        let (tx, q) = self.check_tx(index, channel, bytes.len())?;
        if self.tx_space(b, index)?.free == 0 {
            return Ok(false);
        }
        let done = self.up[usize::from(index)].done;
        self.mem.write_bytes(q.buffer(done), bytes);
        self.describe(tx, q, index, channel, bytes.len())?;
        Ok(true)
    }
    /// Publish all staged entries with the negotiated end markers. Return
    /// the number made visible. Notify the IPC owner after one or more
    /// nonempty publications.
    pub fn publish(&mut self, b: &(impl Barrier + ?Sized), index: u8) -> Result<u32> {
        let (_, q) = self.uplink(index)?;
        let end = self.end.ok_or(Invalid::State)?;
        let cursor = &mut self.up[usize::from(index)];
        let n = distance(cursor.published, cursor.done, q.count);
        if n != 0 {
            for i in 0..n {
                if end.mark(i, n) {
                    let pos = advance(cursor.published, i, q.count);
                    let off = q.descriptor(pos) + Tx::END;
                    self.mem.write_u32_le(off, 1);
                    self.mem.sync_for_device(off, 4);
                }
            }
            let target = cursor.done;
            cursor.published = target;
            self.commit(b, q.info as usize + FORE, target);
            self.notify = true;
        }
        Ok(n)
    }
    /// Stage and publish a single packet, flushing any earlier staged
    /// entries on the same queue.
    pub fn send(&mut self, b: &(impl Barrier + ?Sized), channel: u8, bytes: &[u8]) -> Result<bool> {
        let index = self.select_tx(bytes)?;
        if !self.stage(b, index, channel, bytes)? {
            return Ok(false);
        }
        self.publish(b, index)?;
        Ok(true)
    }
    /// Has any queue staged or published work outstanding?
    pub fn tx_pending(&mut self, b: &(impl Barrier + ?Sized)) -> Result<bool> {
        self.running()?;
        if let Some(tx) = self.config.tx {
            for index in 0..tx.queues {
                let space = self.tx_space(b, index)?;
                if space.pending != 0 || space.staged != 0 {
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }
}
