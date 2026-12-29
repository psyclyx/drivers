//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p halos-nvme`. Each harness states a property over
//! *all* inputs of the given width, so where the proptests sample, these
//! exhaust. The codec harnesses (SQE, CQE, status, features, admin and NVM
//! commands, descriptors) moved to `halos-nvme-spec` with the codecs.

use hw::BusAddr;

use crate::prp::{NoList, PageSize, PrpBuilder, Segment};
use crate::regs::{cq_head_doorbell, sq_tail_doorbell};
use crate::wire::admin::{CreateCq, CreateSq, DeleteQueue, QueuePriority};

/// Doorbell offsets: SQ and CQ doorbells of the same queue are one stride
/// apart, consecutive queues two strides apart, and all start at DBS.
#[kani::proof]
fn doorbell_offsets() {
    let qid: u16 = kani::any();
    let dstrd: u32 = kani::any();
    kani::assume(dstrd <= 15);
    let stride = 4usize << dstrd;
    let sq = sq_tail_doorbell(qid, dstrd).offset;
    let cq = cq_head_doorbell(qid, dstrd).offset;
    assert_eq!(cq, sq + stride);
    assert_eq!(sq, 0x1000 + 2 * (qid as usize) * stride);
    assert_eq!(sq % 4, 0);
    if qid < u16::MAX {
        assert_eq!(sq_tail_doorbell(qid + 1, dstrd).offset, sq + 2 * stride);
    }
}

/// `prp_entries` is at least 1 for a non-empty transfer and never more
/// than `len / page + 2`.
#[kani::proof]
fn prp_entry_count_bounds() {
    let shift: u8 = kani::any();
    kani::assume(shift >= 12 && shift <= 27);
    let page = PageSize::from_shift(shift).unwrap();
    let addr: u64 = kani::any();
    let len: u64 = kani::any();
    kani::assume(len >= 1 && len <= 1 << 40);
    let n = page.prp_entries(addr, len);
    assert!(n >= 1);
    assert!(n <= len / page.bytes() + 2);
    assert_eq!(n == 1, len <= page.bytes() - page.offset_of(addr));
}

/// For any transfer of at most two pages, the PRP pair is: PRP1 = start,
/// PRP2 = 0 if it fits the first page else the next page boundary.
#[kani::proof]
#[kani::unwind(4)]
fn prps_for_two_pages() {
    let shift: u8 = kani::any();
    kani::assume(shift >= 12 && shift <= 16);
    let page = PageSize::from_shift(shift).unwrap();
    let addr: u64 = kani::any();
    kani::assume(addr < 1 << 48);
    let len: u32 = kani::any();
    kani::assume(len >= 1);
    let first = page.bytes() - page.offset_of(addr);
    kani::assume((len as u64) <= first + page.bytes());
    let mut b = PrpBuilder::new(page, NoList).unwrap();
    b.push(Segment::new(BusAddr(addr), len)).unwrap();
    let p = b.finish().unwrap();
    assert_eq!(p.prp1, addr);
    assert_eq!(p.list_bytes, 0);
    if (len as u64) <= first {
        assert_eq!(p.prp2, 0);
    } else {
        assert_eq!(p.prp2, (addr & !page.mask()) + page.bytes());
    }
}

/// The PCIe-only queue management encoders are inverted by their decoders.
#[kani::proof]
fn queue_admin_roundtrip() {
    let qid: u16 = kani::any();
    let size: u16 = kani::any();
    kani::assume(size >= 1);
    let addr: u64 = kani::any();
    let vector: u16 = kani::any();
    let ien: bool = kani::any();
    let c = CreateCq {
        qid,
        size,
        addr,
        irq_enabled: ien,
        vector,
    };
    assert_eq!(CreateCq::decode(&c.encode()), Some(c));
    let prio: u16 = kani::any();
    let s = CreateSq {
        qid,
        size,
        addr,
        cqid: vector,
        priority: QueuePriority::from_bits(prio),
    };
    assert_eq!(CreateSq::decode(&s.encode()), Some(s));
    assert_eq!(
        DeleteQueue::decode(&DeleteQueue::sq(qid)),
        Some(DeleteQueue { qid })
    );
}

/// Admin command ids: for every admin queue depth the spec allows (AQA is
/// 12 bits, depth 2..=4096) and every id the counter can hold, the next id
/// stays below the depth and never equals the AER's reserved id.
#[kani::proof]
fn admin_cids_never_reach_the_aer() {
    let depth: u32 = kani::any();
    kani::assume((2..=4096).contains(&depth));
    let cid: u16 = kani::any();
    kani::assume(u32::from(cid) + 1 < depth); // any id the counter produced
    let next = crate::ctrl::next_admin_cid(cid, depth);
    assert!(u32::from(next) + 1 < depth);
    assert_ne!(next, crate::ctrl::aer_cid(depth));
}

/// The ready and shutdown bounds: `ready_timeout` is `ceil(TO / 2)` seconds
/// for every `CAP.TO`/`CRTO.CRWMT` value, and the shutdown bound always
/// lies in `shutdown_default..=shutdown_max` (Linux's clamp).
#[kani::proof]
fn ready_and_shutdown_bounds() {
    let to: u32 = kani::any();
    kani::assume(to <= u32::from(u16::MAX));
    let t = crate::ctrl::ready_timeout(to);
    assert_eq!(t.as_secs(), u64::from(to.div_ceil(2)));
    assert_eq!(t.subsec_nanos(), 0);
    let rtd3e: u32 = kani::any();
    let lim = crate::ctrl::Timeouts::LINUX;
    let s = lim.shutdown(rtd3e);
    assert!(s >= lim.shutdown_default && s <= lim.shutdown_max);
}

/// Submission-queue state restore: for every depth the spec allows and
/// every index triple, `ring_distance` is the modular distance and stays
/// below the depth, and `sq_indices_valid` accepts exactly the triples
/// whose rung tail lies on the way from the head to the tail.
#[kani::proof]
fn sq_index_restore_is_consistent() {
    let size: u32 = kani::any();
    kani::assume((2..=65536).contains(&size));
    let (h, r, t): (u32, u32, u32) = (kani::any(), kani::any(), kani::any());
    kani::assume(h < size && r < size && t < size);
    let d = crate::queue::ring_distance(size, h, t);
    assert!(d < size);
    assert_eq!(d, (t + size - h) % size);
    let ok = crate::queue::sq_indices_valid(size, h, r, t);
    assert_eq!(ok, (r + size - h) % size <= (t + size - h) % size);
    // Out-of-range indices are always rejected.
    let bad: u32 = kani::any();
    kani::assume(bad >= size);
    assert!(!crate::queue::sq_indices_valid(size, bad, r, t));
    assert!(!crate::queue::sq_indices_valid(size, h, bad, t));
    assert!(!crate::queue::sq_indices_valid(size, h, r, bad));
}
