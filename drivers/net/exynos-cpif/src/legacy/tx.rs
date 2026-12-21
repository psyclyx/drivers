//! Atomic message publication and split transfers.
use super::{Lane, advance};
use crate::{Capabilities, Controller, Invalid, Pair, Result, State};
use cpif::{Frame, Kind, Layout, Mode, Plan, Sequence, frame::MAX_HEADER};
use hw::{Barrier, DmaBuffer};
use ipc::spans;

/// Resumable message larger than one queue. Keep it until all frames
/// are published or explicitly abandon the group with
/// [`Controller::discard_partial`]. Dropping an unstarted transfer is safe.
#[must_use]
pub struct Transfer<'a> {
    epoch: u64,
    serial: u64,
    lane: Lane,
    channel: u8,
    before: Sequence,
    payload: &'a [u8],
    plan: Plan,
    next: u16,
}
impl Transfer<'_> {
    /// Designated lane.
    pub const fn lane(&self) -> Lane {
        self.lane
    }
    /// Number of fragments published.
    pub const fn sent(&self) -> u16 {
        self.next
    }
    /// Total fragment count.
    pub const fn frames(&self) -> u16 {
        self.plan.count()
    }
    /// All fragments were published.
    pub const fn complete(&self) -> bool {
        self.next == self.plan.count()
    }
}
impl<D: DmaBuffer> Controller<D> {
    fn route(&self, ch: u8, priority: bool) -> Result<Lane> {
        if !matches!(self.state, State::Online | State::Boot | State::Dump) {
            return Err(Invalid::State.into());
        }
        let class = self.class(ch).ok_or(Invalid::Channel(ch))?;
        if class == Kind::Packet && Capabilities(self.cfg.caps[0]).contains(Capabilities::UPLINK) {
            return Err(Invalid::Channel(ch).into());
        }
        if class.formatted() {
            return Ok(Lane::Formatted);
        }
        if priority && !class.bootdump() {
            self.pair(Lane::Priority)?;
            return Ok(Lane::Priority);
        }
        Ok(Lane::Raw)
    }
    fn plan(&self, ch: u8, len: usize, limit: Option<u16>) -> Result<Plan> {
        let before = self.data.sequence[ch as usize];
        let alignment = match self.mode {
            Mode::Boot => self.cfg.boot,
            Mode::Dump if self.partial_dump => self.cfg.boot,
            Mode::Dump => self.cfg.dump,
            _ => self.cfg.tx,
        };
        let layout = Layout {
            alignment,
            ..self.cfg.rx
        };
        // linux: bootdump_write uses one link frame per supplied payload.
        if self.mode != Mode::Ipc {
            if limit.is_some_and(|x| x != 0) {
                return Err(Invalid::Field.into());
            }
            return Plan::new(layout, ch, before, len, 0).map_err(|e| Invalid::Frame(e).into());
        }
        match limit {
            Some(n) => Plan::new(layout, ch, before, len, n),
            None => Plan::ipc(layout, ch, before, len),
        }
        .map_err(|e| Invalid::Frame(e).into())
    }
    fn write(&mut self, p: Pair, mut cursor: u32, src: &[u8]) -> Result<u32> {
        let mut read = 0;
        for r in spans(p.tx as usize, cursor as usize, src.len()).ok_or(Invalid::Layout)? {
            if r.is_empty() {
                continue;
            }
            let off = p.buffers as usize + r.start;
            self.mem.ipc.write_bytes(off, &src[read..read + r.len()]);
            self.mem.ipc.sync_for_device(off, r.len());
            read += r.len();
        }
        cursor = advance(p.tx, cursor, src.len() as u32);
        Ok(cursor)
    }
    fn write_frame(&mut self, p: Pair, cursor: u32, frame: Frame<'_>) -> Result<u32> {
        let h = frame.header();
        let mut bytes = [0; MAX_HEADER];
        let count = h.write(&mut bytes).map_err(Invalid::Frame)?;
        let cursor = self.write(p, cursor, &bytes[..count])?;
        let cursor = self.write(p, cursor, frame.body())?;
        self.write(p, cursor, &[0; 7][..h.padding()])
    }
    fn publish_head(&mut self, b: &(impl Barrier + ?Sized), lane: Lane, p: Pair, cursor: u32) {
        self.commit(b, p.cursors, cursor);
        self.data.cursors[lane as usize].tx = cursor;
        // Boot and dump consumers poll the raw queue directly.
        if self.mode == Mode::Ipc {
            self.data_notice(lane.send());
        }
    }
    fn blocked(
        &mut self,
        b: &(impl Barrier + ?Sized),
        lane: Lane,
        ch: u8,
        size: usize,
    ) -> Result<bool> {
        if self.data.paused && self.class(ch) == Some(Kind::Packet) && lane != Lane::Priority {
            return Ok(true);
        }
        let space = self.occupancy(b, lane)?.space as usize;
        if size > space {
            if self.mode == Mode::Ipc {
                self.data_notice(lane.request());
            }
            return Ok(true);
        }
        // Complete the tail observation before reusing bytes from CP.
        b.fence(hw::Fence::Full);
        Ok(false)
    }
    fn occupied(&self, lane: Lane, ch: u8) -> bool {
        self.data.partial[lane as usize].is_some()
            || self.data.partial.iter().flatten().any(|&(_, c)| c == ch)
    }
    /// Atomically publish all frames for a message with Linux IPC limits.
    /// False indicates pressure and preserves the sender queue.
    pub fn send(&mut self, b: &(impl Barrier + ?Sized), ch: u8, src: &[u8]) -> Result<bool> {
        self.send_with(b, ch, src, false, None)
    }
    /// Send one boot or dump message, waiting for the CP to consume
    /// previously published raw bytes. Cancellation before acceptance
    /// leaves this message unqueued.
    pub async fn write_boot(
        &mut self,
        h: &(impl hw::Hal + ?Sized),
        ch: u8,
        src: &[u8],
    ) -> Result<()> {
        if !matches!(self.state, State::Boot | State::Dump) {
            return Err(Invalid::State.into());
        }
        let mut p = hw::wait::Paced::start(h, crate::Wait::Space, self.cfg.timeouts.boot_space);
        loop {
            if self.send(h, ch, src)? {
                return p.ready(Ok(()));
            }
            p.not_yet_unread().await?;
        }
    }
    /// As [`Self::send`], with an optional high-priority lane and
    /// per-channel maximum frame size. Zero disables splitting.
    pub fn send_with(
        &mut self,
        b: &(impl Barrier + ?Sized),
        ch: u8,
        src: &[u8],
        priority: bool,
        limit: Option<u16>,
    ) -> Result<bool> {
        let lane = self.route(ch, priority)?;
        let p = self.pair(lane)?;
        let plan = self.plan(ch, src.len(), limit)?;
        if plan.wire_len() >= p.tx as usize {
            return Err(Invalid::Length(plan.wire_len()).into());
        }
        if self.occupied(lane, ch) || self.blocked(b, lane, ch, plan.wire_len())? {
            return Ok(false);
        }
        let mut cursor = self.data.cursors[lane as usize].tx;
        for i in 0..plan.count() {
            let frame = plan.frame(i, src).map_err(Invalid::Frame)?;
            cursor = self.write_frame(p, cursor, frame)?;
        }
        self.publish_head(b, lane, p, cursor);
        self.data.sequence[ch as usize] = plan.after();
        Ok(true)
    }
    /// Prepare a resumable series. This reserves no queue space and
    /// writes no data. Sequence changes before [`Self::advance`] are
    /// detected as stale plans.
    pub fn transfer<'a>(
        &mut self,
        ch: u8,
        payload: &'a [u8],
        priority: bool,
        limit: Option<u16>,
    ) -> Result<Transfer<'a>> {
        let lane = self.route(ch, priority)?;
        let p = self.pair(lane)?;
        let plan = self.plan(ch, payload.len(), limit)?;
        let max = plan.header(0).map_err(Invalid::Frame)?.wire_len();
        if max >= p.tx as usize {
            return Err(Invalid::Length(max).into());
        }
        self.data.serial = self.data.serial.wrapping_add(1);
        Ok(Transfer {
            epoch: self.epoch,
            serial: self.data.serial,
            lane,
            channel: ch,
            before: self.data.sequence[ch as usize],
            payload,
            plan,
            next: 0,
        })
    }
    /// Publish up to `budget` whole fragments. Notify after each batch.
    /// A partial batch has exclusive use of this lane and channel.
    pub fn advance(
        &mut self,
        b: &(impl Barrier + ?Sized),
        tx: &mut Transfer<'_>,
        budget: u16,
    ) -> Result<u16> {
        if tx.epoch != self.epoch || tx.complete() {
            return Err(Invalid::Stale.into());
        }
        let ch = tx.channel;
        let lane = self.route(ch, tx.lane == Lane::Priority)?;
        let index = lane as usize;
        if tx.next == 0 {
            if self.data.sequence[ch as usize] != tx.before {
                return Err(Invalid::Stale.into());
            }
            if self.occupied(lane, ch) {
                return Ok(0);
            }
        } else if self.data.partial[index] != Some((tx.serial, ch)) {
            return Err(Invalid::Stale.into());
        }
        let p = self.pair(lane)?;
        let start = tx.next;
        while !tx.complete() && tx.next - start < budget {
            let frame = tx.plan.frame(tx.next, tx.payload).map_err(Invalid::Frame)?;
            if self.blocked(b, lane, ch, frame.header().wire_len())? {
                break;
            }
            let cursor = self.write_frame(p, self.data.cursors[index].tx, frame)?;
            self.publish_head(b, lane, p, cursor);
            if tx.next == 0 {
                self.data.partial[index] = Some((tx.serial, ch));
                self.data.sequence[ch as usize] = tx.plan.after();
            }
            tx.next += 1;
        }
        if tx.complete() {
            self.data.partial[index] = None;
        }
        Ok(tx.next - start)
    }
    /// Channel with a partially published message.
    pub fn partial(&self, lane: Lane) -> Option<u8> {
        self.data.partial[lane as usize].map(|(_, ch)| ch)
    }
    /// Abandon a partial group after the host has reconciled the peer.
    /// Committed sequence numbers are never reused by this operation.
    pub fn discard_partial(&mut self, lane: Lane) -> Option<u8> {
        self.data.partial[lane as usize].take().map(|(_, ch)| ch)
    }
}
