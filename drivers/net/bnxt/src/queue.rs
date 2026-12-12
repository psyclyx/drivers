//! What the data-path queues share: a host-produced BD ring with its raw
//! producer index (whose wrap bit is the P7 epoch), the doorbell store,
//! and the notification queue (`bnxt.c` `bnxt_db_write()`,
//! `bnxt_poll_p5()`, `bnxt_hwrm_handler()`).

use hw::{Barrier, ConstShift, DescRing, DmaBuffer, Mmio, Slot};

use crate::error::{Fault, Invalid};
use crate::ring::{CmplRing, RingMem, check, check_log, layout};
use crate::wire::bd::{BD_SHIFT, BD_SIZE};
use crate::wire::cmpl::{AsyncCmpl, NqCn, cmp_type, entry_type};
use crate::wire::db::{DbFormat, DbOp, DbValue, Doorbell};
use crate::wire::event::AsyncEvent;

/// Store `db`'s value for raw index `raw` and `op` (`bnxt_db_write()`,
/// `bnxt_writeq()`): one 32-bit store before P5 (two on chips that need
/// `BNXT_FLAG_DOUBLE_DB`), one 64-bit store after. The caller has
/// fenced.
#[inline(always)]
pub(crate) fn store<M: Mmio>(bar1: &M, db: &Doorbell, raw: u32, op: DbOp) {
    match db.value(raw, op) {
        DbValue::Narrow(v) => {
            bar1.write32(db.offset, v);
            if let DbFormat::Legacy { double: true } = db.format {
                bar1.write32(db.offset, v);
            }
        }
        DbValue::Wide(v) => bar1.write64(db.offset, v),
    }
}

/// A host-produced ring of 16-byte BDs with a raw producer index.
#[derive(Debug)]
pub(crate) struct BdRing<D> {
    pub(crate) ring: DescRing<D, ConstShift<BD_SHIFT>>,
    log: u8,
    /// Raw producer index: the tail plus `size` times the wraps.
    raw: u32,
    /// Raw producer index at the last doorbell.
    rung_raw: u32,
}

/// Indices of a BD ring, to move it between contexts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct BdState {
    /// Oldest slot not yet completed.
    pub head: u32,
    /// Raw producer index.
    pub raw: u32,
    /// Raw producer index at the last doorbell.
    pub rung_raw: u32,
}

impl<D: DmaBuffer> BdRing<D> {
    pub(crate) const fn bytes(log: u8) -> usize {
        crate::ring::mem_bytes(BD_SIZE << log)
    }

    pub(crate) fn new(buf: D, log: u8) -> Result<Self, Invalid> {
        check_log(log, 1)?;
        check(&buf, BD_SIZE << log)?;
        let mut ring = DescRing::new(buf, 1 << log, ConstShift, crate::ring::PAGE as u64)?;
        ring.zero();
        Ok(Self {
            ring,
            log,
            raw: 0,
            rung_raw: 0,
        })
    }

    pub(crate) fn restore(buf: D, log: u8, st: BdState) -> Result<Self, Invalid> {
        let mut r = Self::new_untouched(buf, log)?;
        let mask = (1u32 << log) - 1;
        if !r.ring.restore(st.head, st.rung_raw & mask, st.raw & mask)
            || st.raw.wrapping_sub(st.rung_raw) > mask
        {
            return Err(Invalid::RingSize { log, max: log });
        }
        r.raw = st.raw;
        r.rung_raw = st.rung_raw;
        Ok(r)
    }

    fn new_untouched(buf: D, log: u8) -> Result<Self, Invalid> {
        check_log(log, 1)?;
        check(&buf, BD_SIZE << log)?;
        let ring = DescRing::new(buf, 1 << log, ConstShift, crate::ring::PAGE as u64)?;
        Ok(Self {
            ring,
            log,
            raw: 0,
            rung_raw: 0,
        })
    }

    pub(crate) fn state(&self) -> BdState {
        BdState {
            head: self.ring.head().0,
            raw: self.raw,
            rung_raw: self.rung_raw,
        }
    }

    pub(crate) fn reset(&mut self) {
        self.ring.reset();
        self.ring.zero();
        self.raw = 0;
        self.rung_raw = 0;
    }

    pub(crate) const fn log(&self) -> u8 {
        self.log
    }

    pub(crate) const fn mask(&self) -> u32 {
        (1 << self.log) - 1
    }

    pub(crate) fn mem(&mut self, p5: bool) -> RingMem {
        layout(self.ring.buffer_mut(), BD_SIZE << self.log, p5)
    }

    /// Claim and write one BD at the tail.
    #[inline(always)]
    pub(crate) fn push(&mut self, bd: &[u8; BD_SIZE]) -> Option<Slot> {
        let s = self.ring.push(bd)?;
        self.raw = self.raw.wrapping_add(1);
        Some(s)
    }

    #[inline(always)]
    pub(crate) const fn needs_doorbell(&self) -> bool {
        self.raw != self.rung_raw
    }

    /// `wmb()` + the producer doorbell.
    #[inline(always)]
    pub(crate) fn ring_doorbell<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        bar1: &M,
        db: &Doorbell,
    ) {
        let raw = self.raw;
        self.ring
            .ring_doorbell_with(b, || store(bar1, db, raw, DbOp::Produce));
        self.rung_raw = raw;
    }
}

/// What a notification queue delivered.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Notice {
    /// A completion ring has work (`NQ_CN_TYPE_CQ_NOTIFICATION`): the CQ
    /// allocated with `handle`; give `toggle` to its owner
    /// ([`TxQueue::note_toggle`](crate::tx::TxQueue::note_toggle)) before it re-arms.
    Cq {
        /// The CQ's handle.
        handle: u64,
        /// Its toggle (P7).
        toggle: u8,
    },
    /// A firmware async event: hand it to
    /// [`Controller::on_event`](crate::ctrl::Controller::on_event).
    Event(AsyncEvent),
    /// An entry of another type (HWRM done or forwarded request, which
    /// this driver does not ask for).
    Other {
        /// Its type.
        kind: u8,
    },
}

/// The firmware's names for a notification queue and its doorbell.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NqIds {
    /// Firmware ring id.
    pub ring: u16,
    /// Its doorbell.
    pub db: Doorbell,
}

/// A notification queue: on P5 and later an NQ, which carries CQ
/// notifications and async events for one MSI-X vector; before P5 a
/// completion ring the driver uses for async events only. Owned by
/// whoever handles its vector.
#[derive(Debug)]
pub struct Nq<M, D> {
    bar1: M,
    ring: CmplRing<D>,
    ids: Option<NqIds>,
}

impl<M: Mmio, D: DmaBuffer> Nq<M, D> {
    /// Bytes a queue of `1 << log` entries needs.
    #[must_use]
    pub const fn bytes(log: u8) -> usize {
        CmplRing::<D>::bytes(log)
    }

    /// A queue of `1 << log` entries over `buf` (4 KiB aligned), with
    /// `bar1` for its doorbell. Touches no register.
    pub fn new(buf: D, bar1: M, log: u8) -> Result<Self, Invalid> {
        Ok(Self {
            bar1,
            ring: CmplRing::new(buf, log)?,
            ids: None,
        })
    }

    /// The firmware's names, once allocated.
    #[must_use]
    pub const fn ids(&self) -> Option<NqIds> {
        self.ids
    }
    /// The firmware ring id, once allocated.
    #[must_use]
    pub fn ring_id(&self) -> Option<u16> {
        self.ids.map(|i| i.ring)
    }
    /// `log2` of the entry count.
    #[must_use]
    pub const fn log_size(&self) -> u8 {
        self.ring.log_size()
    }
    /// The raw consumer index.
    #[must_use]
    pub const fn raw(&self) -> u32 {
        self.ring.raw()
    }

    pub(crate) fn mem(&mut self, p5: bool) -> RingMem {
        self.ring.mem(p5)
    }
    pub(crate) fn activate(&mut self, ids: NqIds) {
        self.ids = Some(ids);
    }
    pub(crate) fn deactivate(&mut self) {
        self.ids = None;
        self.ring.reset();
    }

    /// The next notice, if the device wrote one. Never waits.
    #[inline]
    pub fn poll<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<Notice> {
        let e = self.ring.next(b)?;
        Some(match entry_type(&e) {
            cmp_type::CQ_NOTIFICATION => {
                let n = NqCn::decode(&e);
                Notice::Cq {
                    handle: n.handle,
                    toggle: n.toggle,
                }
            }
            cmp_type::HWRM_ASYNC_EVENT => Notice::Event(AsyncEvent::decode(&AsyncCmpl::decode(&e))),
            kind => Notice::Other { kind },
        })
    }

    /// Tell the device how far the queue was consumed, interrupts still
    /// off (`BNXT_DB_NQ_P5`, `BNXT_DB_CQ`).
    #[inline]
    pub fn update<B: Barrier + ?Sized>(&self, b: &B) {
        if let Some(ids) = self.ids {
            b.fence(hw::Fence::DmaWrite);
            store(&self.bar1, &ids.db, self.ring.raw(), DbOp::Update);
        }
    }

    /// Consumer index and re-arm the vector (`BNXT_DB_NQ_ARM_P5`,
    /// `BNXT_DB_CQ_ARM`).
    #[inline]
    pub fn arm<B: Barrier + ?Sized>(&self, b: &B) {
        if let Some(ids) = self.ids {
            b.fence(hw::Fence::DmaWrite);
            store(
                &self.bar1,
                &ids.db,
                self.ring.raw(),
                DbOp::Arm { toggle: 0 },
            );
        }
    }

    /// Give back the memory.
    pub fn into_buffer(self) -> D {
        self.ring.into_buffer()
    }
}

/// A completion that names nothing the ring carries.
pub(crate) const fn unexpected(kind: u8) -> Fault {
    Fault::CompletionType { kind }
}
