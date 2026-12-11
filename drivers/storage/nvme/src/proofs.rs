//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p pure-nvme`. Each harness states a property over
//! *all* inputs of the given width, so where the proptests sample, these
//! exhaust.

use hw::BusAddr;

use crate::prp::{NoList, PageSize, PrpBuilder, Segment};
use crate::regs::{cq_head_doorbell, sq_tail_doorbell};
use crate::wire::admin::{Abort, CreateCq, CreateSq, Identify};
use crate::wire::features::NumberOfQueues;
use crate::wire::identify::Lbaf;
use crate::wire::nvm::{DsmRange, ReadWrite};
use crate::wire::sgl::{SglDescriptor, SglType};
use crate::wire::{Cqe, Sqe, Status};

/// Setting the command id touches exactly bytes 2..4 and reads back.
#[kani::proof]
#[kani::unwind(65)]
fn sqe_cid_roundtrip_preserves_other_bytes() {
    let raw: [u8; 64] = kani::any();
    let cid: u16 = kani::any();
    let s = Sqe(raw).with_cid(cid);
    assert_eq!(s.cid(), cid);
    let mut i = 0;
    while i < 64 {
        if i != 2 && i != 3 {
            assert_eq!(s.0[i], raw[i]);
        }
        i += 1;
    }
}

/// Every CQE field decodes to what was encoded, for all values.
#[kani::proof]
fn cqe_roundtrip() {
    let cid: u16 = kani::any();
    let sq_id: u16 = kani::any();
    let sq_head: u16 = kani::any();
    let st: u16 = kani::any();
    kani::assume(st < 0x8000);
    let phase: bool = kani::any();
    let result: u64 = kani::any();
    let c = Cqe::new(cid, sq_id, sq_head, Status(st), phase, result);
    assert_eq!(c.cid(), cid);
    assert_eq!(c.sq_id(), sq_id);
    assert_eq!(c.sq_head(), sq_head);
    assert_eq!(c.status(), Status(st));
    assert_eq!(c.phase(), phase);
    assert_eq!(c.result_u64(), result);
}

/// The status word round-trips through the phase-tagged encoding and the
/// SCT/SC/CRD accessors partition the bits.
#[kani::proof]
fn status_word_roundtrip() {
    let word: u16 = kani::any();
    let s = Status::from_cqe_word(word);
    assert_eq!(s.to_cqe_word(Cqe::phase_of(word)), word);
    assert_eq!(s.sct_raw(), ((word >> 9) & 7) as u8);
    assert_eq!(s.sc(), ((word >> 1) & 0xff) as u8);
    assert!(s.crd() <= 3);
    assert_eq!(s.with_crd(s.crd()), s);
    assert!(!s.is_success() || s.sc() == 0);
}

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

/// Number of Queues round-trips for every pair of counts.
#[kani::proof]
fn number_of_queues_roundtrip() {
    let nsq: u16 = kani::any();
    let ncq: u16 = kani::any();
    kani::assume(nsq >= 1 && ncq >= 1);
    let q = NumberOfQueues { nsq, ncq };
    assert_eq!(NumberOfQueues::from_dword(q.to_dword()), q);
    assert!(q.usable_pairs() <= nsq && q.usable_pairs() <= ncq);
}

/// Admin command encoders are inverted by their decoders.
#[kani::proof]
fn admin_encoders_roundtrip() {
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
        priority: crate::wire::admin::QueuePriority::from_bits(prio),
    };
    assert_eq!(CreateSq::decode(&s.encode()), Some(s));
    let a = Abort {
        sqid: qid,
        cid: vector,
    };
    assert_eq!(Abort::decode(&a.encode()), Some(a));
    let cns: u8 = kani::any();
    let nsid: u32 = kani::any();
    let csi: u8 = kani::any();
    let i = Identify {
        cns,
        nsid,
        cntid: qid,
        csi,
    };
    assert_eq!(Identify::decode(&i.encode()), Some(i));
}

/// Read/Write encoding is inverted by decoding for every field value.
#[kani::proof]
fn rw_roundtrip() {
    let nsid: u32 = kani::any();
    let slba: u64 = kani::any();
    let nlb: u32 = kani::any();
    kani::assume(nlb >= 1 && nlb <= 65536);
    let control: u16 = kani::any();
    let dsm: u8 = kani::any();
    let dspec: u16 = kani::any();
    let reftag: u32 = kani::any();
    let lbat: u16 = kani::any();
    let lbatm: u16 = kani::any();
    let rw = ReadWrite {
        nsid,
        slba,
        nlb,
        control,
        dsm,
        dspec,
        reftag,
        lbat,
        lbatm,
    };
    let s = rw.read().unwrap();
    assert_eq!(ReadWrite::decode(&s), Some(rw));
    assert_eq!(s.cdw12() & 0xffff, nlb - 1);
}

/// Fixed-size descriptor encodings are bijective.
#[kani::proof]
fn descriptor_roundtrips() {
    let addr: u64 = kani::any();
    let length: u32 = kani::any();
    let t: u8 = kani::any();
    kani::assume(t <= 5);
    let d = SglDescriptor {
        addr,
        length,
        kind: SglType::from_nibble(t),
    };
    assert_eq!(SglDescriptor::from_bytes(d.to_bytes()), d);
    let cattr: u32 = kani::any();
    let r = DsmRange {
        cattr,
        nlb: length,
        slba: addr,
    };
    assert_eq!(DsmRange::from_bytes(r.to_bytes()), r);
    let ms: u16 = kani::any();
    let ds: u8 = kani::any();
    let rp: u8 = kani::any();
    kani::assume(rp <= 3);
    let l = Lbaf { ms, ds, rp };
    assert_eq!(Lbaf::from_bytes(l.to_bytes()), l);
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
