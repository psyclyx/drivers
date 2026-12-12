//! Kani harnesses for the pure functions: queue depth arithmetic, ring
//! indices, descriptors, SGL capacities, host index encodings, event
//! masks, the 4 GiB window check and the escalation ladder.

use crate::ctrl::{Escalation, RecoveryState, next_escalation};
use crate::queue::{Choice, Geometry, depths, next, same_4gb};
use crate::quirks::{Board, MpiVersion, Quirks};
use crate::regs::IocState;
use crate::wire::desc::{ReplyDescriptor, RequestDescriptor};
use crate::wire::event::{TopoReason, unmask, unmasked};
use crate::wire::ioc::IocFacts;
use crate::wire::sgl::{IEEE_SGE_BYTES, MPI_SGE_BYTES, SGL_OFFSET, SgeFormat, SglShape};

/// `_base_allocate_memory_pools()`'s depths: the post queue is a multiple
/// of 16 within the IOC's maximum, the free queue is the requests plus 64,
/// and uncapped the post queue holds every request and reply frame.
#[kani::proof]
fn depths_invariants() {
    let hba: u16 = kani::any();
    let max: u16 = kani::any();
    kani::assume(hba >= 1 && hba <= 30_000);
    kani::assume(max >= 16);
    let (free, post, fitted) = depths(hba, max);
    assert!(post % 16 == 0);
    assert!(post <= max);
    assert!(fitted <= hba);
    assert!(u32::from(free) == u32::from(fitted) + 64);
    if fitted == hba {
        assert!(u32::from(post) >= u32::from(hba) + u32::from(free) + 1);
    }
}

/// A ring index stays inside the ring and advances by one or wraps.
#[kani::proof]
fn next_in_ring() {
    let depth: u16 = kani::any();
    let i: u16 = kani::any();
    kani::assume(depth >= 1 && i < depth);
    let n = next(i, depth);
    assert!(n < depth);
    assert!(n == i + 1 || (n == 0 && u32::from(i) + 1 == u32::from(depth)));
}

/// Every request descriptor decodes to itself.
#[kani::proof]
fn request_descriptor_round_trip() {
    let msix: u8 = kani::any();
    let smid: u16 = kani::any();
    let h: u16 = kani::any();
    let d = match kani::any::<u8>() % 4 {
        0 => RequestDescriptor::ScsiIo {
            msix,
            smid,
            dev_handle: h,
        },
        1 => RequestDescriptor::FastPath {
            msix,
            smid,
            dev_handle: h,
        },
        2 => RequestDescriptor::HighPriority { msix, smid },
        _ => RequestDescriptor::Default { msix, smid },
    };
    assert!(RequestDescriptor::decode(d.encode()) == Some(d));
}

/// A reply descriptor with either dword all ones is unused; an address
/// reply round trips otherwise.
#[kani::proof]
fn reply_descriptor_rules() {
    let w: u64 = kani::any();
    if (w as u32) == u32::MAX || (w >> 32) as u32 == u32::MAX {
        assert!(ReplyDescriptor::decode(w) == ReplyDescriptor::Unused);
    }
    let msix: u8 = kani::any();
    let smid: u16 = kani::any();
    let frame: u32 = kani::any();
    kani::assume(frame != u32::MAX);
    let d = ReplyDescriptor::Address { msix, smid, frame };
    assert!(ReplyDescriptor::decode(d.encode()) == d);
}

/// A valid SGL shape's elements fit: the frame's simple elements and its
/// chain element end inside the request frame, a chain segment's simple
/// elements and chain element end inside the segment, and the shape
/// takes at least one segment.
#[kani::proof]
fn sgl_shape_fits() {
    let format = if kani::any() {
        SgeFormat::Ieee
    } else {
        SgeFormat::Mpi
    };
    let rq: usize = kani::any();
    let cb: usize = kani::any();
    let chains: usize = kani::any();
    kani::assume(rq <= 1024 && cb <= 2048 && chains <= 64);
    let sh = SglShape {
        format,
        request_bytes: rq,
        chain_bytes: cb,
        chains,
    };
    if sh.is_valid() {
        let s = format.size();
        assert!(SGL_OFFSET + sh.in_main() * s <= rq);
        assert!(SGL_OFFSET + (sh.before_chain() + 1) * s <= rq);
        if chains > 0 {
            assert!((sh.in_chain() + 1) * s <= cb);
        }
        assert!(sh.max_segments() >= 1);
        assert!(sh.max_segments() >= sh.in_main());
        assert!(s == MPI_SGE_BYTES || s == IEEE_SGE_BYTES);
    }
}

/// The reply post host index value carries the index and the vector (or
/// its low three bits, in the supplemental register of `vector / 8`).
#[kani::proof]
fn post_host_index_encoding() {
    let combined: bool = kani::any();
    let vectors: u8 = kani::any();
    kani::assume(vectors >= 9 && vectors <= 16);
    let facts = IocFacts {
        msg_version: 0x0206,
        request_credit: 128,
        high_priority_credit: 8,
        max_chain_depth: 4,
        max_msix_vectors: 16,
        ioc_request_frame_size: 32,
        reply_frame_size: 32,
        max_reply_descriptor_post_queue_depth: 0x1000,
        ..IocFacts::default()
    };
    let board = Board {
        version: MpiVersion::Mpi26,
        quirks: if combined {
            Quirks::COMBINED_REPLY_QUEUE
        } else {
            Quirks::NONE
        },
    };
    let g = Geometry::new(
        &facts,
        &board,
        Choice {
            slots: 8,
            msix_vectors: vectors,
            chains: 1,
        },
    )
    .unwrap();
    let q: u8 = kani::any();
    let index: u16 = kani::any();
    kani::assume(q < vectors);
    let (reg, v) = g.post_host_index(q, index);
    assert!(v & 0x00ff_ffff == u32::from(index));
    if combined {
        assert!(reg == 0x30c + usize::from(q / 8) * 0x10);
        assert!(v >> 24 == u32::from(q & 7));
    } else {
        assert!(reg == 0x6c);
        assert!(v >> 24 == u32::from(q));
    }
}

/// The IOC state nibble round trips.
#[kani::proof]
fn ioc_state_round_trip() {
    let n: u8 = kani::any();
    kani::assume(n < 16);
    assert!(IocState::from_nibble(n).nibble() == n);
    let r: u8 = kani::any();
    kani::assume(r < 16);
    assert!(TopoReason::from_raw(r).raw() == r);
}

/// Unmasking an event clears exactly its bit.
#[kani::proof]
fn unmask_one_event() {
    let m: [u32; 4] = kani::any();
    let e: u16 = kani::any();
    let other: u16 = kani::any();
    kani::assume(e < 128 && other < 128 && other != e);
    let u = unmask(m, e);
    assert!(unmasked(&u, e));
    assert!(unmasked(&u, other) == unmasked(&m, other));
}

/// The 4 GiB window check is sound: a buffer it accepts has its first
/// and last byte under the same upper half.
#[kani::proof]
fn same_window_is_sound() {
    let addr: u64 = kani::any();
    let len: usize = kani::any();
    kani::assume(len >= 1 && len <= 1 << 40);
    if let Some(hi) = same_4gb(addr, len) {
        let last = addr + (len as u64 - 1);
        assert!((addr >> 32) as u32 == hi && (last >> 32) as u32 == hi);
    }
}

fn rank(e: Option<Escalation>) -> u8 {
    match e {
        None | Some(Escalation::Done) => 0,
        Some(Escalation::AbortTask) => 1,
        Some(Escalation::LogicalUnitReset) => 2,
        Some(Escalation::TargetReset) => 3,
        Some(Escalation::HostReset) => 4,
        Some(Escalation::Offline) => 5,
    }
}

/// The ladder only climbs: every next rung ranks above the one that
/// failed (until Offline), so recovery ends within five rungs.
#[kani::proof]
fn escalation_climbs() {
    let last = match kani::any::<u8>() % 7 {
        0 => None,
        1 => Some(Escalation::Done),
        2 => Some(Escalation::AbortTask),
        3 => Some(Escalation::LogicalUnitReset),
        4 => Some(Escalation::TargetReset),
        5 => Some(Escalation::HostReset),
        _ => Some(Escalation::Offline),
    };
    let ioc = IocState::from_nibble(kani::any::<u8>() & 0xf);
    let s = RecoveryState {
        last,
        ioc,
        doorbell_used: kani::any(),
    };
    let n = next_escalation(s);
    assert!(n != Escalation::Done);
    if last != Some(Escalation::Offline) {
        assert!(rank(Some(n)) > rank(last));
    } else {
        assert!(n == Escalation::Offline);
    }
}
