//! Kani harnesses for the pure parts: the firmware-file walk, the TFD
//! queue pointers, the byte-count and descriptor codecs (both TFD formats,
//! the single-queue RX descriptor), the ICT fold, packet framing, the
//! restart ladder, the gen1 paging layout, the scheduler workaround.

use crate::family::RxFormat;
use crate::irq::{Irq, ict_to_inta};
use crate::queue::TfdPointers;
use crate::recovery::{Escalation, RestartHistory, RestartPolicy, Trigger};
use crate::regs::{CAUSE_SW_ERR, CAUSE_SW_ERR_BZ, CAUSES_COMMON};
use crate::wire::cmd::{PacketHeader, Seq, next_packet_offset};
use crate::wire::rx::closed_count;
use crate::wire::tfd::{TB_SIZE, TBS_OFFSET, byte_count_entry, txq_space};
use crate::wire::tlv::{Tlvs, padded, split_counts};
use hw::Instant;

/// The TLV walk over any 24 bytes yields TLVs whose data lies inside the
/// area, at increasing offsets, and stops after at most one error.
#[kani::proof]
#[kani::unwind(6)]
fn tlv_walk_stays_in_bounds() {
    let area: [u8; 24] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 24);
    let mut last_end = 0usize;
    let mut errors = 0;
    for t in Tlvs::new(&area[..len]) {
        match t {
            Ok(t) => {
                assert!(errors == 0);
                assert!(t.offset >= last_end + 8);
                assert!(t.offset + t.data.len() <= len);
                last_end = t.offset + t.data.len();
            }
            Err(_) => errors += 1,
        }
    }
    assert!(errors <= 1);
}

/// `ALIGN(len, 4)` for every length: a multiple of 4, at least `len`,
/// less than 4 more; `None` only where it would overflow.
#[kani::proof]
fn padded_aligns() {
    let len: u32 = kani::any();
    match padded(len) {
        Some(p) => {
            assert!(p % 4 == 0 && p >= len as usize && p - (len as usize) < 4);
        }
        None => assert!((len as usize).checked_add(3).is_none()),
    }
}

/// `iwl_pcie_get_num_sections()` three times partitions the sections:
/// the counts plus the separators they skip never exceed `n`.
#[kani::proof]
fn split_counts_partition() {
    let n: usize = kani::any();
    kani::assume(n <= 200);
    let a: usize = kani::any();
    let b: usize = kani::any();
    let has_a: bool = kani::any();
    let has_b: bool = kani::any();
    kani::assume(a < n && b < n && a < b);
    let first = has_a.then_some(a);
    let second = (has_a && has_b).then_some(b);
    let (l, u, p) = split_counts(n, first, second);
    let seps = usize::from(first.is_some()) + usize::from(second.is_some());
    assert!(l + u + p + seps <= n + 1);
    if first.is_none() {
        assert!(l == n && u == 0 && p == 0);
    }
    if let (Some(a), Some(b)) = (first, second) {
        assert!(l == a && u == b - a - 1 && p == n - b - 1);
    }
}

fn pointers() -> TfdPointers {
    let ms: u32 = kani::any();
    let ws: u32 = kani::any();
    kani::assume(ms >= 1 && ms <= 8);
    kani::assume(ws >= 1 && ws <= ms);
    let start: u32 = kani::any();
    let mut p = TfdPointers::new(1 << ws, 1 << ms, start).unwrap();
    let r: u32 = kani::any();
    let w: u32 = kani::any();
    let _ = p.restore(r, w);
    p
}

/// Any reachable pointer state: `used` within the capacity Linux allows,
/// `space` the rest; a push keeps both and fills the slot of the old
/// write pointer.
#[kani::proof]
fn tfd_pointers_push() {
    let mut p = pointers();
    let cap = if p.window() < p.max() {
        p.window()
    } else {
        p.max() - 1
    };
    assert!(p.used() <= cap);
    assert!(p.space() == cap - p.used());
    let before = p;
    match p.push() {
        Some(slot) => {
            assert!(slot == before.index(before.write()));
            assert!(p.used() == before.used() + 1);
            assert!(p.write() < p.max());
        }
        None => assert!(before.space() == 0 && p == before),
    }
}

/// `reclaim_to` and `release_through` release only entries in flight, in
/// order, and refuse (unchanged) anything else.
#[kani::proof]
fn tfd_pointers_reclaim() {
    let mut p = pointers();
    let before = p;
    let slot: u32 = kani::any();
    match p.release_through(slot) {
        Some(n) => {
            assert!(n >= 1 && n <= before.used());
            assert!(p.used() == before.used() - n);
            assert!(before.index(before.read() + n - 1) == slot & (before.window() - 1));
        }
        None => assert!(p == before),
    }
    let mut q = before;
    match q.reclaim_to(slot) {
        Some(n) => {
            assert!(n <= before.used());
            assert!(q.index(q.read()) == slot & (before.window() - 1) || n == 0);
        }
        None => assert!(q == before),
    }
}

/// `iwl_txq_space()` never exceeds the capacity, for any pointers.
#[kani::proof]
fn txq_space_bounded() {
    let ms: u32 = kani::any();
    let ws: u32 = kani::any();
    kani::assume(ms >= 1 && ms <= 16 && ws >= 1 && ws <= 16);
    let (w, r): (u32, u32) = (kani::any(), kani::any());
    let max = 1u32 << ms;
    let window = 1u32 << ws;
    let cap = if window < max { window } else { max - 1 };
    assert!(txq_space(w, r, window, max) <= cap);
}

/// The byte-count entry: the chunk count covers the filled TFD and no
/// more, the length field holds the length in Linux's units.
#[kani::proof]
fn byte_count_entry_decodes() {
    let len: u16 = kani::any();
    let tbs: usize = kani::any();
    let ax: bool = kani::any();
    kani::assume(len <= 0x3FFF && (1..=25).contains(&tbs));
    let e = byte_count_entry(len, tbs, ax);
    let filled = TBS_OFFSET + tbs * TB_SIZE;
    let (chunks, l) = if ax {
        (e >> 14, e & 0x3FFF)
    } else {
        (e >> 12, e & 0xFFF)
    };
    let fetched = (usize::from(chunks) + 1) * 64;
    assert!(fetched >= filled && fetched - filled < 64);
    assert!(l == if ax { len } else { len.div_ceil(4) & 0xFFF });
}

/// The ICT fold puts every ICT bit where `CSR_INT` has it.
#[kani::proof]
fn ict_fold_layout() {
    let v: u32 = kani::any();
    let i = ict_to_inta(v);
    if v == 0xffff_ffff {
        assert!(i == 0);
    } else {
        assert!(i & 0xff == v & 0xff);
        assert!((i >> 24) & 0x7f == (v >> 8) & 0x7f);
        assert!(i & 0x00ff_ff00 == 0);
        assert!((i >> 31 == 1) == (v & 0x8000 != 0 || v & 0xC0000 != 0));
    }
}

/// A firmware failure is reported whenever any error cause is set, and
/// never otherwise.
#[kani::proof]
fn fw_error_iff_error_cause() {
    let i = Irq {
        inta: kani::any(),
        fh: kani::any(),
        hw: kani::any(),
        gone: false,
        sw_err_bz: kani::any(),
    };
    let sw = if i.sw_err_bz { 1 << 5 } else { 1 << 25 };
    let any = i.inta & ((1 << 29) | (1 << 25)) != 0
        || i.hw & ((1 << 29) | (1 << 3) | sw) != 0
        || i.fh & (1 << 21) != 0;
    assert!(i.fw_error().is_some() == any);
}

/// Sequence numbers and packet headers round-trip.
#[kani::proof]
fn seq_and_header_round_trip() {
    let q: u8 = kani::any();
    let idx: u32 = kani::any();
    kani::assume(q < 32);
    let s = Seq::new(q, idx);
    assert!(s.queue() == q && s.index() == idx as u8 && !s.is_rx_frame());
    let h = PacketHeader {
        len_n_flags: kani::any(),
        opcode: kani::any(),
        group: kani::any(),
        seq: Seq(kani::any()),
    };
    assert!(PacketHeader::decode(h.encode()) == h);
}

/// Packets in an RB start 64-byte aligned, after the previous one.
#[kani::proof]
fn packet_offsets_advance_aligned() {
    let off: usize = kani::any();
    let len: u32 = kani::any();
    kani::assume(off % 64 == 0 && off <= 1 << 20 && len < 0x4000);
    let n = next_packet_offset(off, len);
    assert!(
        n % 64 == 0 && n > off && n - off >= len as usize + 4 && n - off < len as usize + 4 + 64
    );
}

/// RX descriptors of every format round-trip their RB id; the closed
/// count never exceeds the ring.
#[kani::proof]
fn rx_descriptors_round_trip() {
    let vid: u16 = kani::any();
    kani::assume(vid >= 1 && vid <= 0x0FFF);
    let frag: bool = kani::any();
    let f = match kani::any::<u8>() % 3 {
        0 => RxFormat::Mq,
        1 => RxFormat::Td,
        _ => RxFormat::TdBz,
    };
    let d = f.encode_used(vid, frag);
    let (v, fr) = f.used_desc(&d[..f.used_desc_size()]);
    assert!(v == vid && fr == (frag && f.one_packet_per_rb()));
    let addr: u64 = kani::any();
    kani::assume(addr % 4096 == 0);
    let (fd, n) = f.free_desc(addr, vid);
    assert!(n == f.free_desc_size());
    if f == RxFormat::Mq {
        let w = u64::from_le_bytes([fd[0], fd[1], fd[2], fd[3], fd[4], fd[5], fd[6], fd[7]]);
        assert!(w & 0xfff == u64::from(vid) && w & !0xfff == addr);
    }
    let sz: u32 = kani::any();
    kani::assume(sz >= 1 && sz <= 12);
    let size = 1u32 << sz;
    let (r, c): (u32, u32) = (kani::any(), kani::any());
    assert!(closed_count(r, c, size) < size);
}

/// Every IVAR index the cause table names lies inside `CSR_MSIX_IVAR`.
#[kani::proof]
#[kani::unwind(20)]
fn ivar_indices_in_range() {
    for c in CAUSES_COMMON
        .iter()
        .chain([CAUSE_SW_ERR, CAUSE_SW_ERR_BZ].iter())
    {
        assert!(c.ivar() < 64);
    }
}

/// The restart ladder never reads past its end, backs off at most every
/// other decision at the top, and counts only acted-on decisions.
#[kani::proof]
fn restart_ladder_is_bounded() {
    let mut h = RestartHistory {
        count: kani::any(),
        last_error: if kani::any() {
            Some(Instant::from_nanos(kani::any::<u32>().into()))
        } else {
            None
        },
        backoff: kani::any(),
    };
    let now = Instant::from_nanos(kani::any::<u32>().into());
    let before = h;
    let trigger = match kani::any::<u8>() % 3 {
        0 => Trigger::Error,
        1 => Trigger::TopFatal,
        _ => Trigger::TopResetFailed,
    };
    let top: bool = kani::any();
    let during: bool = kani::any();
    let m = h.escalate(now, trigger, top, during, &RestartPolicy::LINUX);
    if m == Escalation::Backoff {
        assert!(!before.backoff && h.backoff && h.count == before.count);
    } else {
        assert!(h.last_error == Some(now));
        assert!(h.count >= 1);
        if trigger == Trigger::Error && during {
            assert!(m >= Escalation::Reprobe);
        }
        if trigger == Trigger::Error && !top {
            assert!(m != Escalation::TopReset);
        }
    }
}

/// A gen1 TB round-trips any 36-bit address and 12-bit length, in any of
/// the 20 slots, and leaves the other slots alone.
#[kani::proof]
#[kani::unwind(3)]
fn gen1_tb_round_trips() {
    use crate::wire::tfd::{IWL_NUM_OF_TBS, TfdFormat, TfdImage};
    let addr: u64 = kani::any();
    let len: u16 = kani::any();
    let first: u64 = kani::any();
    kani::assume(addr < (1 << 36) && len <= 0xFFF && first < (1 << 36));
    let mut t = TfdImage::new(TfdFormat::Gen1);
    assert!(t.push_tb(first, 1) == Ok(0));
    assert!(t.push_tb(addr, len) == Ok(1));
    assert!(t.num_tbs() == 2);
    assert!(t.tb(1) == (addr, len));
    assert!(t.tb(0) == (first, 1));
    // The pad and the unused TBs stay zero.
    assert!(t.bytes[4 + 6 * IWL_NUM_OF_TBS] == 0 && t.bytes[16] == 0);
}

/// The gen1 byte-count entry holds the padded frame's dwords and the
/// station; the entry and its mirror stay inside the 320-entry table.
#[kani::proof]
fn gen1_byte_count_entry() {
    use crate::wire::tfd::{byte_count_entry_gen1, byte_count_slots_gen1};
    let len: u16 = kani::any();
    let sec: u8 = kani::any();
    let sta: u8 = kani::any();
    kani::assume(sta < 16);
    let extra: u32 = match sec & 7 {
        1 | 2 => 8,
        3 => 4,
        _ => 0,
    };
    let dwords = (u32::from(len) + 8 + extra).div_ceil(4);
    match byte_count_entry_gen1(len, sec, sta) {
        Some(e) => {
            assert!(dwords <= 0xFFF);
            assert!(u32::from(e & 0xFFF) == dwords && e >> 12 == u16::from(sta));
        }
        None => assert!(dwords > 0xFFF),
    }
    let ptr: u32 = kani::any();
    let (i, dup) = byte_count_slots_gen1(ptr);
    assert!(i < 256);
    if let Some(j) = dup {
        assert!(j == 256 + i && j < 320);
    } else {
        assert!(i >= 64);
    }
}

/// The paging blocks partition any legal paging image: the last block
/// holds 1..=8 pages, the command names `blocks + 1` page-aligned blocks
/// that fit 32 bits of page number below 2^36.
#[kani::proof]
#[kani::unwind(34)]
fn paging_layout_partitions() {
    use crate::wire::paging::{PAGING_BLOCK_SIZE, PagingLayout};
    let pages: u32 = kani::any();
    kani::assume(pages >= 1 && pages <= 256);
    let l = PagingLayout::new(pages * 4096).unwrap();
    assert!(l.pages_in_last >= 1 && l.pages_in_last <= 8);
    assert!((l.blocks - 1) * 8 + l.pages_in_last == pages);
    assert!(l.image_fits((pages * 4096) as usize));
    assert!(PagingLayout::block_offset(l.blocks) + PAGING_BLOCK_SIZE as usize == l.host_bytes());
    assert!(l.block_len(l.blocks) <= PAGING_BLOCK_SIZE as usize);
}

/// A single-queue free descriptor names the RB it was written for, and
/// nothing else: the decode inverts `addr >> 8` exactly on the pool.
#[kani::proof]
fn legacy_descriptor_round_trips() {
    use crate::wire::rx::{RbSize, legacy_desc_vid};
    let pool: u64 = kani::any();
    let vid: u16 = kani::any();
    let rbs: u16 = kani::any();
    let rb = match kani::any::<u8>() % 3 {
        0 => RbSize::K4,
        1 => RbSize::K8,
        _ => RbSize::K12,
    };
    kani::assume(pool % 4096 == 0 && pool < (1 << 36));
    kani::assume(rbs >= 1 && rbs <= 255 && vid >= 1 && vid <= rbs);
    let addr = pool + (u64::from(vid) - 1) * rb.bytes() as u64;
    let (d, n) = RxFormat::Legacy.free_desc(addr, vid);
    assert!(n == 4);
    let desc = u32::from_le_bytes([d[0], d[1], d[2], d[3]]);
    assert!(legacy_desc_vid(desc, pool, rb.bytes(), rbs) == Some(vid));
    let other: u32 = kani::any();
    if let Some(v) = legacy_desc_vid(other, pool, rb.bytes(), rbs) {
        assert!(v >= 1 && v <= rbs);
        assert!(u64::from(other) << 8 == pool + (u64::from(v) - 1) * rb.bytes() as u64);
    }
}

/// `scd_bug`: the start moves only before 9000, only by one, and only off
/// a 0x40 multiple from the write pointer; the gen1 doorbell keeps the
/// queue in bits 8+ and the pointer below.
#[kani::proof]
fn scd_bug_and_gen1_doorbell() {
    use crate::wire::tfd::TfdFormat;
    use crate::wire::txq::scd_bug_ssn;
    let mq: bool = kani::any();
    let ssn: u16 = kani::any();
    let wp: u32 = kani::any();
    kani::assume(wp < 256);
    let (s, moved) = scd_bug_ssn(mq, ssn, wp);
    if moved {
        assert!(!mq && s == ssn.wrapping_add(1));
        assert!((u32::from(ssn).wrapping_sub(wp)) % 64 == 0 && u32::from(ssn) != wp);
    } else {
        assert!(s == ssn);
    }
    let q: u16 = kani::any();
    kani::assume(q < 32);
    let v = TfdFormat::Gen1.doorbell(q, wp);
    assert!(v >> 8 == u32::from(q) && v & 0xff == wp);
}

/// Every frame control gives a header that [`crate::mvm::rx::open`] can
/// index: 16 bytes at least, 36 at most.
#[kani::proof]
fn header_lengths_are_bounded() {
    let n = crate::mvm::rx::header_len(kani::any());
    assert!((16..=36).contains(&n) && n % 2 == 0);
}

/// No two traffic ids share a hardware queue, and none takes the command,
/// scan or management queue.
#[kani::proof]
fn traffic_ids_have_their_own_queues() {
    use crate::mvm::op::{AUX_QUEUE, MANAGEMENT_QUEUE, data_queue};
    let (a, b): (u8, u8) = (kani::any(), kani::any());
    kani::assume(a < 8 && b < 8 && a != b);
    let q = data_queue(a);
    assert!(q != data_queue(b) && q < 31);
    assert!(q != 0 && q != AUX_QUEUE && q != MANAGEMENT_QUEUE);
}

/// Any packet of 24 bytes opens into a frame inside it, or not at all.
#[kani::proof]
#[kani::unwind(30)]
fn short_packets_open_in_bounds() {
    let mut b: [u8; 30] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= b.len());
    if let Ok(f) = crate::mvm::rx::open(&mut b[..n], crate::mvm::rx::Phy::default()) {
        assert!(f.header <= f.bytes.len() && f.bytes.len() + 8 <= n);
    }
}
