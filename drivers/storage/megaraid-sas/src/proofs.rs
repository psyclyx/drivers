//! Kani harnesses for the pure functions: frame counts, CDB parsing,
//! reply queue index math, the post encodings, the status decoders and
//! the escalation ladder.

use crate::ctrl::{Escalation, RecoveryState, next_escalation};
use crate::io::{MAX_SLOTS, QueueState, next_index, restore_tags};
use crate::quirks::{Chip, ChipInfo};
use crate::regs::{FwState, FwStatus};
use crate::wire::dcmd::TargetSet;
use crate::wire::frame::{FrameKind, MfiStatus, Outcome, SgeFormat, frame_count, ld_io};
use scsi::cdb::Cdb;

fn any_fmt() -> SgeFormat {
    match kani::any::<u8>() % 3 {
        0 => SgeFormat::Sge32,
        1 => SgeFormat::Sge64,
        _ => SgeFormat::Skinny,
    }
}

/// `megasas_get_frame_count()` is always 1..=8, never below what the SGL
/// past the main frame needs (unless capped), and monotonic in the count.
#[kani::proof]
fn frame_count_bounds() {
    let fmt = any_fmt();
    let kind = if kani::any() {
        FrameKind::Io
    } else {
        FrameKind::Pthru
    };
    let n: u8 = kani::any();
    let c = frame_count(fmt, n, kind);
    assert!((1..=8).contains(&c));
    if n < u8::MAX {
        assert!(frame_count(fmt, n + 1, kind) >= c);
    }
    // One entry always fits the main frame.
    if n <= 1 {
        assert_eq!(c, 1);
    }
    // The frames cover every entry unless capped at 8.
    if c < 8 {
        assert!(usize::from(c) * 64 + 3 * fmt.size() >= usize::from(n) * fmt.size());
    }
}

/// The consumer index stays inside the queue.
#[kani::proof]
fn next_index_in_range() {
    let entries: u32 = kani::any();
    kani::assume(entries > 0 && entries <= 65536);
    let i: u32 = kani::any();
    kani::assume(i < entries);
    let n = next_index(i, entries);
    assert!(n < entries);
    assert!(n == i + 1 || (n == 0 && i + 1 == entries));
}

/// 10-byte READ/WRITE: the LBA and count are the CDB's big-endian fields.
#[kani::proof]
fn ld_io_10() {
    let lba: u32 = kani::any();
    let n: u16 = kani::any();
    let w: bool = kani::any();
    let mut b = [0u8; 16];
    b[0] = if w { 0x2a } else { 0x28 };
    b[1] = kani::any();
    b[2..6].copy_from_slice(&lba.to_be_bytes());
    b[7..9].copy_from_slice(&n.to_be_bytes());
    let io = ld_io(&Cdb { bytes: b, len: 10 }).unwrap();
    assert_eq!(io.write, w);
    assert_eq!(io.lba, u64::from(lba));
    assert_eq!(io.blocks, u32::from(n));
    assert_eq!(io.access_byte, b[1]);
}

/// 6-byte READ/WRITE: a 21-bit LBA, the count byte, no access byte.
#[kani::proof]
fn ld_io_6() {
    let b: [u8; 6] = kani::any();
    let mut bytes = [0u8; 16];
    bytes[..6].copy_from_slice(&b);
    bytes[0] = if kani::any() { 0x08 } else { 0x0a };
    let io = ld_io(&Cdb { bytes, len: 6 }).unwrap();
    assert!(io.lba < 1 << 21);
    assert_eq!(io.blocks, u32::from(b[4]));
    assert_eq!(io.access_byte, 0);
}

/// The gen2/ppc post word keeps the 256-aligned address and carries the
/// extra frame count in bits 1..=3 with bit 0 set; skinny splits the
/// address exactly.
#[kani::proof]
fn fire_words() {
    let addr: u64 = kani::any();
    kani::assume(addr % 256 == 0);
    let extra: u8 = kani::any();
    kani::assume(extra < 8);
    let gen2 = ChipInfo::of(Chip::Gen2).unwrap();
    let (_, lo) = gen2.fire_words(addr, extra);
    assert_eq!(lo & !0xff, addr as u32 & !0xff);
    assert_eq!((lo >> 1) & 7, u32::from(extra));
    assert_eq!(lo & 1, 1);
    let skinny = ChipInfo::of(Chip::Skinny).unwrap();
    let (hi, lo) = skinny.fire_words(addr, extra);
    assert_eq!((u64::from(hi) << 32) | u64::from(lo & !0xf), addr);
    // Fusion's MFA descriptor: the address, MFA << 1 in the low byte.
    let fusion = ChipInfo::of(Chip::Fusion).unwrap();
    let (hi, lo) = fusion.fire_words(addr, extra);
    assert_eq!(lo & 0xff, 2);
    assert_eq!((u64::from(hi) << 32) | u64::from(lo & !0xff), addr);
}

/// Every status nibble decodes and encodes back.
#[kani::proof]
fn fw_state_roundtrip() {
    let v: u32 = kani::any();
    let s = FwStatus(v);
    assert_eq!(u32::from(s.state().nibble()), v >> 28);
}

/// `megasas_complete_cmd()`: OK is the only GOOD outcome without sense,
/// and sense is only offered with CHECK CONDITION.
#[kani::proof]
fn outcome_rules() {
    let st: u8 = kani::any();
    let scsi_status: u8 = kani::any();
    let o = Outcome::decide(MfiStatus(st), scsi_status);
    if st == 0 {
        assert!(o.is_good());
    }
    if let Outcome::Done { status, sense } = o {
        assert!(st == 0 || st == 0x2d);
        if sense {
            assert_eq!(status, scsi::Status::CheckCondition);
        }
    }
}

/// The ladder never resets past the attempt limit or with OCR disabled,
/// and only reports done with nothing outstanding and no fault.
#[kani::proof]
fn escalation_ladder() {
    let s = RecoveryState {
        outstanding: kani::any(),
        fw: FwState::from_nibble(kani::any()),
        ocr_disabled: kani::any(),
        resettable: kani::any(),
        attempts: kani::any(),
        max_attempts: kani::any(),
    };
    match next_escalation(s) {
        Escalation::Done => assert!(!s.outstanding && s.fw != FwState::Fault),
        Escalation::AdapterReset => {
            assert!(!s.ocr_disabled && s.attempts < s.max_attempts);
            assert!(s.fw != FwState::Fault || s.resettable);
        }
        Escalation::KillAdapter => {
            assert!(
                s.ocr_disabled
                    || s.attempts >= s.max_attempts
                    || (s.fw == FwState::Fault && !s.resettable)
            );
            assert!(s.outstanding || s.fw == FwState::Fault);
        }
    }
}

/// `TargetSet` holds exactly what was inserted.
#[kani::proof]
fn target_set() {
    let a: u8 = kani::any();
    let b: u8 = kani::any();
    let mut s = TargetSet::EMPTY;
    s.insert(a);
    assert!(s.contains(a));
    assert_eq!(s.contains(b), a == b);
    assert_eq!(s.len(), 1);
}

/// A state `IoQueue::from_parts` accepts rebuilds exactly that queue: the
/// consumer inside the reply queue, the outstanding tags reserved and
/// every reserved tag a slot (`reserved ⊆ usable`, so `submit` never
/// hands out a tag past the frame pool).
#[kani::proof]
#[kani::unwind(66)]
fn queue_state_round_trips() {
    let slots: u32 = kani::any();
    kani::assume(slots >= 1 && slots <= MAX_SLOTS);
    let entries: u32 = kani::any();
    kani::assume(entries >= 1 && entries <= 65536);
    let s = QueueState {
        consumer: kani::any(),
        outstanding: kani::any(),
        desynced: kani::any(),
    };
    let tags = restore_tags(slots, s.outstanding);
    assert_eq!(tags.reserved(), s.outstanding & tags.usable());
    assert_eq!(tags.usable().count_ones(), slots);
    if s.fits(entries, slots) {
        assert!(s.consumer < entries);
        assert_eq!(tags.reserved(), s.outstanding);
        assert!(next_index(s.consumer, entries) < entries);
    }
}

// ---------------------------------------------------------------------------
// Fusion
// ---------------------------------------------------------------------------

use crate::fusion::{FusionQueueState, first_smid};
use crate::wire::mpt::{
    CHAIN_FRAME_BYTES, MAX_NUM_SGE, MAX_SGE_IN_MAIN, host_index_write, next_reply_index,
    reply_q_depth, request, request_kind, sgl_split,
};
use mpi2::desc::{ReplyDescriptor, RequestWord};
use mpi2::sge::IEEE_SGE_BYTES;

/// `reply_q_depth` is a multiple of 32 holding twice the commands plus
/// one, and the reply index stays inside it.
#[kani::proof]
fn reply_ring_index_in_range() {
    let cmds: u16 = kani::any();
    let depth = reply_q_depth(cmds);
    assert!(depth % 32 == 0);
    assert!(depth >= 2 * (u32::from(cmds) + 1));
    assert!(depth <= 2 * (u32::from(cmds) + 16));
    let i: u32 = kani::any();
    kani::assume(i < depth);
    let n = next_reply_index(i, depth);
    assert!(n < depth);
    assert!(n == i + 1 || (n == 0 && i + 1 == depth));
}

/// The reply post host index write names the queue and keeps the index:
/// combined mode picks register `msix / 8` and carries `msix % 8`.
#[kani::proof]
fn host_index_encoding() {
    let msix: u8 = kani::any();
    let index: u32 = kani::any();
    kani::assume(index < 1 << 24);
    let (reg, v) = host_index_write(msix, index, true);
    let r = reg.unwrap();
    assert!(r < 32);
    assert_eq!(r * 8 + (v >> 24) as usize, usize::from(msix));
    assert_eq!(v & 0xff_ffff, index);
    let (reg, v) = host_index_write(msix, index, false);
    assert!(reg.is_none());
    assert_eq!(v >> 24, u32::from(msix));
    assert_eq!(v & 0xff_ffff, index);
}

/// Request descriptors round-trip; reply descriptors the firmware wrote
/// decode, the host's all-ones never does.
#[kani::proof]
fn descriptors_roundtrip() {
    let kind: u8 = kani::any();
    kani::assume(kind < 8);
    let d = request(kind, kani::any(), kani::any(), kani::any());
    assert_eq!(RequestWord::decode(d.encode()), d);
    assert_eq!(request_kind(d), kind);
    assert_eq!(d.low(), d.encode() as u32);
    assert!(ReplyDescriptor::decode(u64::MAX).posted().is_none());
    let msix: u8 = kani::any();
    let smid: u16 = kani::any();
    let r = ReplyDescriptor::decode(ReplyDescriptor::Success { msix, smid }.encode());
    assert_eq!(r.posted(), Some((msix, smid)));
}

/// A queue's frames sit at its first SMID's slot, after the control
/// SMIDs, and its last SMID is one the firmware takes.
#[kani::proof]
fn smid_placement() {
    let base: u64 = kani::any();
    let frames: u64 = kani::any();
    let slots: u32 = kani::any();
    kani::assume(slots <= 64);
    let max: u16 = kani::any();
    if let Some(s) = first_smid(base, frames, slots, max) {
        assert!(s >= 2);
        assert!(slots >= 1);
        assert!(u32::from(s) + slots - 1 <= u32::from(max));
        assert_eq!(base + u64::from(s) * 256, frames);
    }
}

/// The SGL split keeps every entry, never overfills the main frame, and
/// fits the chain frame for any command `submit` takes.
#[kani::proof]
fn sgl_split_fits() {
    let n: usize = kani::any();
    kani::assume(n <= MAX_NUM_SGE);
    let (main, chain) = sgl_split(n);
    assert_eq!(main + chain, n);
    assert!(main <= MAX_SGE_IN_MAIN);
    assert!(chain * IEEE_SGE_BYTES <= CHAIN_FRAME_BYTES);
    assert!(chain == 0 || main == MAX_SGE_IN_MAIN - 1);
}

/// A Fusion queue state that fits keeps its index inside the ring.
#[kani::proof]
#[kani::unwind(66)]
fn fusion_queue_state_fits() {
    let slots: u32 = kani::any();
    kani::assume(slots >= 1 && slots <= MAX_SLOTS);
    let cmds: u16 = kani::any();
    let depth = reply_q_depth(cmds);
    let s = FusionQueueState {
        index: kani::any(),
        outstanding: kani::any(),
        atomic: kani::any(),
    };
    if s.fits(depth, slots) {
        assert!(s.index < depth);
        assert!(next_reply_index(s.index, depth) < depth);
        let tags = restore_tags(slots, s.outstanding);
        assert_eq!(tags.reserved(), s.outstanding);
    }
}

/// Fusion's `map_cmd_status()` is MFI's decision plus the configuration
/// sequence mismatch retry.
#[kani::proof]
fn fusion_outcome_rules() {
    let st: u8 = kani::any();
    let ex: u8 = kani::any();
    let o = Outcome::decide_fusion(MfiStatus(st), ex);
    if st == 0x67 {
        assert_eq!(o, Outcome::Retry);
    } else {
        assert_eq!(o, Outcome::decide(MfiStatus(st), ex));
    }
}
